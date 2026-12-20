/** *****************************************************************************
 * @file    uart_bridge.cpp
 * @brief   3x UART <-> WiFi TCP / Bluetooth Classic bridge
 *
 * See the doc comment in uart_bridge.h. Assumes WiFi (access point and/or
 * station, see wifi_config.h) has already been brought up by
 * setupWifi() before setupUartBridge() runs.
 *
 * @license This project is released under the GNU Public License GPL-3.0
 **************************************************************************/

#include "uart_bridge.h"
#include <WiFi.h>
#include <BluetoothSerial.h>
#include <freertos/ringbuf.h>
#include <errno.h>
#include <lwip/sockets.h>

#define NUM_COM   3
#define UART_RX_BUFFER_SIZE 4096

// COM[0]/Serial is also the USB/programmer debug console (see the doc
// comment below `COM[0]->write` further down) - 115200, not 38400 like
// the other two real UART<->WiFi bridges, to match a typical serial
// monitor's default. wlan_link.ino's own Serial.begin() at boot must be
// kept in sync with this value - see its doc comment.
#define UART_BAUD0      115200
#define SERIAL_PARAM0   SERIAL_8N1
#define SERIAL0_RXPIN   21
#define SERIAL0_TXPIN    1
#define SERIAL0_TCP_PORT 8882

#define UART_BAUD1      38400
#define SERIAL_PARAM1   SERIAL_8N1
#define SERIAL1_RXPIN   16
#define SERIAL1_TXPIN   17
#define SERIAL1_TCP_PORT 8881

#define UART_BAUD2      38400
#define SERIAL_PARAM2   SERIAL_8N1
#define SERIAL2_RXPIN   15
#define SERIAL2_TXPIN    4
#define SERIAL2_TCP_PORT 8880

#define BUFFER_SIZE      1024
#define MAX_NMEA_CLIENTS    4

// Bounds how long a write()/read() to one NMEA client can block this
// function for - handleUartBridge() runs on the same single-threaded
// loop() as handleWebServerClient(), so a client that stops ACKing
// (e.g. an Android phone's WiFi power-save briefly pausing delivery)
// would otherwise stall the web server and the accept() loop below for
// every other client/port too, not just this one.
#define NMEA_CLIENT_TIMEOUT_MS  400

static HardwareSerial Serial_one (1);
static HardwareSerial Serial_two (2);
static HardwareSerial *COM[NUM_COM] = { &Serial, &Serial_one, &Serial_two };

static WiFiServer server_0 (SERIAL0_TCP_PORT);
static WiFiServer server_1 (SERIAL1_TCP_PORT);
static WiFiServer server_2 (SERIAL2_TCP_PORT);
static WiFiServer *tcpServer[NUM_COM] = { &server_0, &server_1, &server_2 };
static WiFiClient tcpClient[NUM_COM][MAX_NMEA_CLIENTS];
//!< a client that took no data for this long is dropped
#define NMEA_CLIENT_EVICT_MS   2000u
#define NMEA_CLIENT_STALL_MS   5000u
static unsigned long clientProgressMs[NUM_COM][MAX_NMEA_CLIENTS];
static bool clientBlocked[NUM_COM][MAX_NMEA_CLIENTS]; //!< took nothing at the last send
static bool clientCut[NUM_COM][MAX_NMEA_CLIENTS];     //!< data was lost, resume at a whole line
static bool clientMidLine[NUM_COM][MAX_NMEA_CLIENTS]; //!< last byte sent was no line end
static bool portMidLine[NUM_COM];  //!< the next block starts inside a line
static unsigned long uartFirstMs[NUM_COM]; //!< when the pending data began
//!< TCP data is collected this long and sent in whole lines: lwIP holds only 16
//!< unacknowledged segments, a few bytes each would be lost at any slow ACK
#define UART_COLLECT_MS        40u
//!< data without line ends (binary) is sent as it is after this time
#define UART_NO_LINE_MS       200u

static uint8_t uartToNetBuf[NUM_COM][BUFFER_SIZE];
static uint16_t uartToNetLen[NUM_COM];

static uint8_t netToUartBuf[BUFFER_SIZE];

//!< retry interval after a failed SerialBT.begin()
#define BT_START_RETRY_MS     30000u
//!< UART -> Bluetooth buffer, drained by btTxTask
#define BT_TX_RINGBUF_SIZE     4096
#define BT_TX_TASK_STACK_SIZE  3072

static BluetoothSerial SerialBT;
static bool btRequested = false;    //!< startBluetoothBridge() was called
static volatile bool btRunning = false; //!< SerialBT.begin() succeeded
static unsigned long btLastStartAttemptMs = 0;
static char btDeviceName[33];

// Static, so creating them can't fail at runtime (heap exhaustion or
// fragmentation) - only SerialBT.begin() needs a retry.
static uint8_t btTxRingbufStorage[BT_TX_RINGBUF_SIZE];
static StaticRingbuffer_t btTxRingbufStruct;
static RingbufHandle_t btTxRingbuf = nullptr;
static StackType_t btTxTaskStack[BT_TX_TASK_STACK_SIZE];
static StaticTask_t btTxTaskTcb;

void setupUartBridge (void)
{
  COM[0]->begin (UART_BAUD0, SERIAL_PARAM0, SERIAL0_RXPIN, SERIAL0_TXPIN);
  // The default 256 byte buffer overflows while loop() is busy with a web
  // request (about 70 ms of data at 38400 baud).
  COM[1]->setRxBufferSize (UART_RX_BUFFER_SIZE);
  COM[2]->setRxBufferSize (UART_RX_BUFFER_SIZE);
  COM[1]->setTxBufferSize (BUFFER_SIZE);
  COM[2]->setTxBufferSize (BUFFER_SIZE);
  COM[1]->begin (UART_BAUD1, SERIAL_PARAM1, SERIAL1_RXPIN, SERIAL1_TXPIN);
  COM[2]->begin (UART_BAUD2, SERIAL_PARAM2, SERIAL2_RXPIN, SERIAL2_TXPIN);

  COM[0]->println ("Starting TCP Server 1");
  tcpServer[0]->begin ();
  tcpServer[0]->setNoDelay (true);
  COM[1]->println ("Starting TCP Server 2");
  tcpServer[1]->begin ();
  tcpServer[1]->setNoDelay (true);
  tcpServer[2]->begin ();
  tcpServer[2]->setNoDelay (true);
}

//!< SerialBT.write() blocks up to ~1s per packet while a peer doesn't drain
//!< its data - done here instead of in loop(), so a stalled peer only
//!< drops Bluetooth data and never delays the UART/RS232 forwarding.
static void btTxTask (void *)
{
  for (;;)
    {
      size_t len = 0;
      uint8_t *data = (uint8_t *) xRingbufferReceiveUpTo (btTxRingbuf, &len, portMAX_DELAY, BUFFER_SIZE);
      if (data == nullptr)
        continue;
      if (btRunning && SerialBT.hasClient ())
        SerialBT.write (data, len);
      vRingbufferReturnItem (btTxRingbuf, data);
    }
}

static void tryStartBluetooth (void)
{
  btLastStartAttemptMs = millis ();
  btRunning = static_cast<bool> (SerialBT.begin (btDeviceName));
  if (! btRunning)
    SerialBT.end (); // release a half-initialized stack before the next attempt
  Serial.print ("Bluetooth: ");
  Serial.print (btRunning ? "started as " : "failed to start as ");
  Serial.println (btDeviceName);
}

void startBluetoothBridge (const char *deviceName)
{
  for (int num = 0; num < NUM_COM; ++num)
    for (int slot = 0; slot < MAX_NMEA_CLIENTS; ++slot)
      if (tcpClient[num][slot])
        tcpClient[num][slot].stop ();

  strncpy (btDeviceName, deviceName, sizeof(btDeviceName) - 1);
  btDeviceName[sizeof(btDeviceName) - 1] = 0;
  btRequested = true;

  btTxRingbuf = xRingbufferCreateStatic (BT_TX_RINGBUF_SIZE, RINGBUF_TYPE_BYTEBUF,
                                         btTxRingbufStorage, &btTxRingbufStruct);
  xTaskCreateStatic (btTxTask, "bt_tx", BT_TX_TASK_STACK_SIZE, nullptr, 1,
                     btTxTaskStack, &btTxTaskTcb);

  tryStartBluetooth ();
}

bool bluetoothBridgeActive (void)
{
  return btRequested;
}

//!< Same data paths as the pre-WLAN-link sketch: Bluetooth -> UARTs, and
//!< every UART -> Bluetooth.
static void handleBluetoothBridge (void)
{
  if (! btRunning && (millis () - btLastStartAttemptMs >= BT_START_RETRY_MS))
    tryStartBluetooth ();

  if (btRunning && SerialBT.hasClient ())
    {
      uint16_t n = 0;
      while (SerialBT.available () && (n < BUFFER_SIZE - 1))
        netToUartBuf[n++] = SerialBT.read ();
      // not to COM[0], the debug console - see the RS232 echo comment below
      COM[1]->write (netToUartBuf, n);
      COM[2]->write (netToUartBuf, n);
    }

  for (int num = 0; num < NUM_COM; ++num)
    {
      if (! COM[num]->available ())
        continue;
      uartToNetLen[num] = 0;
      while (COM[num]->available () && (uartToNetLen[num] < BUFFER_SIZE - 1))
        uartToNetBuf[num][uartToNetLen[num]++] = COM[num]->read ();

      // also for data from RS232 itself: installations use the box to pass them on
      COM[1]->write (uartToNetBuf[num], uartToNetLen[num]); // echo to RS232 output
      // non-blocking: if btTxTask is behind (stalled peer), drop this chunk
      if (btRunning && SerialBT.hasClient ())
        xRingbufferSend (btTxRingbuf, uartToNetBuf[num], uartToNetLen[num], 0);
    }
}

//!< a phone that left without closing its connection is noticed also on a port
//!< that has nothing to send
static void keepAlive (int fd)
{
  int on = 1, idle = 10, interval = 5, count = 3; // seconds
  if (fd < 0)
    return;
  setsockopt (fd, SOL_SOCKET, SO_KEEPALIVE, &on, sizeof (on));
  setsockopt (fd, IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof (idle));
  setsockopt (fd, IPPROTO_TCP, TCP_KEEPINTVL, &interval, sizeof (interval));
  setsockopt (fd, IPPROTO_TCP, TCP_KEEPCNT, &count, sizeof (count));
}

//!< Never blocks: WiFiClient::write() waits up to 10 x 1 s for a full send
//!< buffer and would stall loop() for everybody. What does not fit now is lost
//!< for this client; a client that takes nothing for a while is dropped.
static void sendToClient (int num, int slot, const uint8_t *data, size_t length)
{
  int fd = tcpClient[num][slot].fd ();
  if (fd < 0)
    return;

  int sent = 0;
  // never join the head of one sentence and the tail of another: end a broken
  // line, drop the rest of the one the block starts in. Never wait for a line
  // end, binary data has none.
  if (clientCut[num][slot])
    {
      if (clientMidLine[num][slot])
        {
          sent = ::send (fd, "\r\n", 2, MSG_DONTWAIT);
          if (sent == 2)
            clientMidLine[num][slot] = false;
        }
      if (! clientMidLine[num][slot])
        {
          clientCut[num][slot] = false;
          const uint8_t *line_end = (const uint8_t *) memchr (data, '\n', length);
          if (portMidLine[num] && (line_end != nullptr))
            {
              length -= (line_end + 1) - data;
              data = line_end + 1;
              sent = 2; // nothing left to send also counts as progress
            }
        }
    }

  if (! clientCut[num][slot] && (length != 0))
    {
      sent = ::send (fd, data, length, MSG_DONTWAIT);
      if (sent > 0)
        clientMidLine[num][slot] = data[sent - 1] != '\n';
      if ((sent < 0) || ((size_t) sent < length))
        clientCut[num][slot] = true;
    }

  clientBlocked[num][slot] = sent <= 0;
  if (sent > 0)
    clientProgressMs[num][slot] = millis ();
  else if (((sent < 0) && (errno != EAGAIN) && (errno != EWOULDBLOCK))
           || (millis () - clientProgressMs[num][slot] > NMEA_CLIENT_STALL_MS))
    tcpClient[num][slot].stop ();
}

void handleUartBridge (void)
{
  if (btRequested)
    {
      handleBluetoothBridge ();
      return;
    }
  // A client that closed keeps its socket until stop(). lwIP has 16 for all
  // ports and the web server: with none left the web page is dead until reboot.
  for (int num = 0; num < NUM_COM; ++num)
    for (int slot = 0; slot < MAX_NMEA_CLIENTS; ++slot)
      if ((tcpClient[num][slot].fd () >= 0) && ! tcpClient[num][slot].connected ())
        tcpClient[num][slot].stop ();

  // accept new TCP clients, replacing any disconnected slot
  for (int num = 0; num < NUM_COM; ++num)
    {
      if (tcpServer[num]->hasClient ())
        {
          // A phone that left the network without closing its connection looks
          // connected until the next failed send, and with no data to send
          // forever. If all slots are taken, the newcomer therefore replaces
          // the client that has taken no data for the longest time - but not
          // a healthy one: then the newcomer is refused.
          int use = 0;
          for (int slot = 0; slot < MAX_NMEA_CLIENTS; ++slot)
            {
              if ((! tcpClient[num][slot]) || (! tcpClient[num][slot].connected ()))
                {
                  use = slot;
                  break;
                }
              if ((clientBlocked[num][slot] && ! clientBlocked[num][use])
                  || ((clientBlocked[num][slot] == clientBlocked[num][use])
                      && (millis () - clientProgressMs[num][slot] > millis () - clientProgressMs[num][use])))
                use = slot;
            }
          // on a port without data nobody takes any: only a client that
          // refused data counts as stale, dead ones are found by keep-alive
          if (tcpClient[num][use] && tcpClient[num][use].connected ()
              && (! clientBlocked[num][use] || (millis () - clientProgressMs[num][use] < NMEA_CLIENT_EVICT_MS)))
            {
              WiFiClient rejected = tcpServer[num]->accept ();
              rejected.stop ();
            }
          else
            {
              if (tcpClient[num][use])
                tcpClient[num][use].stop ();
              tcpClient[num][use] = tcpServer[num]->accept ();
              tcpClient[num][use].setTimeout (NMEA_CLIENT_TIMEOUT_MS);
              clientProgressMs[num][use] = millis ();
              clientBlocked[num][use] = false;
              clientCut[num][use] = false;
              clientMidLine[num][use] = false;
              keepAlive (tcpClient[num][use].fd ());
            }
        }
    }

  for (int num = 0; num < NUM_COM; ++num)
    {
      // TCP -> UART
      // start with another client each time, one flooding the port must not
      // take all the room the UART offers
      static unsigned firstSlot[NUM_COM];
      firstSlot[num] = (firstSlot[num] + 1) % MAX_NMEA_CLIENTS;
      for (int turn = 0; turn < MAX_NMEA_CLIENTS; ++turn)
        {
          int slot = (firstSlot[num] + turn) % MAX_NMEA_CLIENTS;
          if (tcpClient[num][slot])
            {
              uint16_t n = 0;
              // only what the UART takes at once: write() would block loop(),
              // and a flooding client then lets received NMEA data overflow
              int room = COM[num]->availableForWrite ();
              if (room < 82) // longest NMEA sentence: do not cut lines needlessly
                continue;
              while (tcpClient[num][slot].available () && (n < BUFFER_SIZE - 1) && (n < room))
                netToUartBuf[n++] = tcpClient[num][slot].read ();
              COM[num]->write (netToUartBuf, n);
            }
        }

      // UART -> TCP + RS232 echo
      // bounded the same way as the TCP -> UART loop above - a continuously
      // streaming UART could otherwise keep this loop spinning and starve
      // loop() of the handleWebServerClient() calls the web UI needs
      uint16_t had = uartToNetLen[num];
      while (COM[num]->available () && (uartToNetLen[num] < BUFFER_SIZE - 1))
        uartToNetBuf[num][uartToNetLen[num]++] = COM[num]->read ();

      if (uartToNetLen[num] > had)
        {
          if (had == 0)
            uartFirstMs[num] = millis ();
          // Deliberately NOT echoed to COM[0] (the USB/programmer serial
          // debug console) - that would mix live NMEA/telemetry traffic
          // into the debug log output. The TCP path below carries this data
          // to the network; COM[1] (RS232) still gets it since that's a real
          // hardware output some external device may depend on - also for data
          // from RS232 itself, installations use the box to pass them on.
          COM[1]->write (uartToNetBuf[num] + had, uartToNetLen[num] - had);
        }

      uint16_t length = uartToNetLen[num];
      bool full = length >= BUFFER_SIZE - 1;
      if ((length == 0) || (! full && (millis () - uartFirstMs[num] < UART_COLLECT_MS)))
        continue;
      while ((length > 0) && (uartToNetBuf[num][length - 1] != '\n'))
        --length;
      if (length == 0)
        {
          if (! full && (millis () - uartFirstMs[num] < UART_NO_LINE_MS))
            continue;
          length = uartToNetLen[num];
        }

      for (int slot = 0; slot < MAX_NMEA_CLIENTS; ++slot)
        if (tcpClient[num][slot])
          sendToClient (num, slot, uartToNetBuf[num], length);
      portMidLine[num] = uartToNetBuf[num][length - 1] != '\n';

      uartToNetLen[num] -= length;
      memmove (uartToNetBuf[num], uartToNetBuf[num] + length, uartToNetLen[num]);
      uartFirstMs[num] = millis ();
    }
}
