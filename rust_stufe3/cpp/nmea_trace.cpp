// Treiber 5: die UNVERAENDERTE uart_bridge.cpp (NMEA 8880-8882, Bluetooth) mit simulierten Sockets/UARTs/BT.
#include "pre.h"
#include "mock.h"
#include "WiFi.h"
#include "BluetoothSerial.h"
#include "freertos/ringbuf.h"
#include "uart_bridge.h"
#include <stdarg.h>
#include <errno.h>
void shim_set_trace (FILE *f);
void shim_trace (const char *fmt, ...);
std::vector<Sock> g_socks; std::map<int,int> g_pend;
HardwareSerial *g_uarts[3];
HardwareSerial g_serial0 (0);
void ktrace (const char *fmt, ...) { va_list ap, ap2; va_start (ap, fmt); va_copy (ap2, ap); int n = vsnprintf (nullptr, 0, fmt, ap); va_end (ap); std::vector<char> b ((size_t) n + 1); vsnprintf (b.data (), b.size (), fmt, ap2); va_end (ap2); shim_trace ("K %s", b.data ()); }
static std::string hexs (const void *p, size_t n) { static const char *d = "0123456789abcdef"; std::string o; for (size_t i = 0; i < n; ++i) { uint8_t b = ((const uint8_t *) p)[i]; o += d[b >> 4]; o += d[b & 15]; } return o.empty () ? "-" : o; }
bool WiFiClient::connected () { if (fd () < 0) return false; bool c = g_socks[id].conn; ktrace ("connected %d %d", id, c); return c; }
void WiFiClient::stop () { if (fd () < 0) { id = -1; return; } ktrace ("stop %d", id); g_socks[id].stopped = true; id = -1; }
int WiFiClient::available () { if (fd () < 0) return 0; int n = (int) g_socks[id].rx.size (); ktrace ("available %d %d", id, n); return n; }
int WiFiClient::read () { if (fd () < 0 || g_socks[id].rx.empty ()) return -1; int b = g_socks[id].rx.front (); g_socks[id].rx.pop_front (); ktrace ("read %d %d", id, b); return b; }
bool WiFiServer::hasClient () { bool h = g_pend[port] > 0; ktrace ("hasClient %d %d", port, h); return h; }
WiFiClient WiFiServer::accept () { WiFiClient c; if (g_pend[port] > 0) { --g_pend[port]; g_socks.emplace_back (); c.id = (int) g_socks.size () - 1; } ktrace ("accept %d %d", port, c.id); return c; }
ssize_t sim_send (int fd, const void *buf, size_t len, int flags)
{
  Sock &s = g_socks[fd]; ssize_t r; int e = 0;
  switch (s.send_mode) { case 0: r = (ssize_t) len; break; case 1: r = (ssize_t) std::min (len, s.partial); break; case 2: r = -1; e = EAGAIN; break; case 3: r = -1; e = EPIPE; break; case 4: r = -1; e = ECONNRESET; break; case 5: r = -1; e = ENOTCONN; break; case 6: r = -1; e = EIO; break; default: r = 0; break; }
  if (r > 0) s.txlog.insert (s.txlog.end (), (const uint8_t *) buf, (const uint8_t *) buf + r);
  const char *en = e == 0 ? "0" : e == EAGAIN ? "EAGAIN" : e == EPIPE ? "EPIPE" : e == ECONNRESET ? "ECONNRESET" : e == ENOTCONN ? "ENOTCONN" : "OTHER";
  ktrace ("send %d %zu %s %zd %s", fd, len, hexs (buf, len).c_str (), r, en); errno = e; return r;
}
int sim_setsockopt (int fd, int level, int opt, const void *v, socklen_t l) { ktrace ("sso %d %d", fd, *(const int *) v); return 0; }
// UART
int HardwareSerial::available () { int n = (int) rx.size (); ktrace ("uavail %d %d", id, n); return n; }
int HardwareSerial::read () { if (rx.empty ()) return -1; int b = rx.front (); rx.pop_front (); ktrace ("uread %d %d", id, b); return b; }
size_t HardwareSerial::write (const uint8_t *d, size_t n) { ktrace ("uwrite %d %zu %s", id, n, hexs (d, n).c_str ()); return n; }
int HardwareSerial::availableForWrite () { ktrace ("uroom %d %d", id, room); return room; }
// Bluetooth
static bool g_bt_client = false, g_bt_begin_ok = true; static std::deque<uint8_t> g_bt_rx;
bool BluetoothSerial::begin (const char *name) { ktrace ("btbegin %s %d", name, g_bt_begin_ok); return g_bt_begin_ok; }
void BluetoothSerial::end () { ktrace ("btend"); }
bool BluetoothSerial::hasClient () { ktrace ("bthas %d", g_bt_client); return g_bt_client; }
int BluetoothSerial::available () { int n = (int) g_bt_rx.size (); ktrace ("btavail %d", n); return n; }
int BluetoothSerial::read () { if (g_bt_rx.empty ()) return -1; int b = g_bt_rx.front (); g_bt_rx.pop_front (); ktrace ("btread %d", b); return b; }
size_t BluetoothSerial::write (const uint8_t *d, size_t n) { ktrace ("btwrite %zu %s", n, hexs (d, n).c_str ()); return n; }
// FreeRTOS-Ersatz: Ringpuffer (Byte-Puffer, exakte Kapazitaet) und ein Task, der schrittweise laeuft
struct TaskYield {};
static std::deque<uint8_t> g_ring; static size_t g_ring_cap = 0; static TaskFunction_t g_task = nullptr; static int g_task_budget = 0; static std::vector<uint8_t> g_rx_item;
RingbufHandle_t xRingbufferCreateStatic (size_t size, int, uint8_t *, StaticRingbuffer_t *s) { g_ring.clear (); g_ring_cap = size; return s; }
BaseType_t xRingbufferSend (RingbufHandle_t, const void *d, size_t len, uint32_t) { if (g_ring.size () + len > g_ring_cap) return 0; g_ring.insert (g_ring.end (), (const uint8_t *) d, (const uint8_t *) d + len); return 1; }
void *xRingbufferReceiveUpTo (RingbufHandle_t, size_t *len, uint32_t, size_t maxlen)
{
  if (g_ring.empty () || g_task_budget <= 0) throw TaskYield ();
  --g_task_budget; size_t n = std::min (maxlen, g_ring.size ()); g_rx_item.assign (g_ring.begin (), g_ring.begin () + n); g_ring.erase (g_ring.begin (), g_ring.begin () + n); *len = n; return g_rx_item.data ();
}
void vRingbufferReturnItem (RingbufHandle_t, void *) {}
TaskHandle_t xTaskCreateStatic (TaskFunction_t fn, const char *, uint32_t, void *, unsigned, StackType_t *, StaticTask_t *) { g_task = fn; return nullptr; }

struct Rng2 { uint64_t s; uint64_t next () { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return s; } uint32_t below (uint32_t n) { return (uint32_t) (next () % n); } bool chance (double p) { return (next () % 1000000) < p * 1000000; } };
static void gen_uart (Rng2 &r, std::deque<uint8_t> &q)
{
  uint32_t k = r.below (10);
  if (k < 6) { unsigned lines = 1 + r.below (4); for (unsigned i = 0; i < lines; ++i) { char b[120]; int n = snprintf (b, sizeof b, "$GPGGA,%06u,%u,N*%02X", (unsigned) r.below (235959), (unsigned) r.below (99999), (unsigned) r.below (256)); for (int j = 0; j < n; ++j) q.push_back ((uint8_t) b[j]); if (r.chance (0.9)) { q.push_back ('\r'); q.push_back ('\n'); } else if (r.chance (0.5)) q.push_back ('\n'); } }
  else if (k < 8) { unsigned n = r.below (30); for (unsigned i = 0; i < n; ++i) q.push_back ((uint8_t) ('A' + r.below (26))); }
  else if (k < 9) { unsigned n = r.below (60); for (unsigned i = 0; i < n; ++i) q.push_back ((uint8_t) r.below (256)); }
  else if (k < 10 && r.chance (0.5)) { unsigned n = 1000 + r.below (200); for (unsigned i = 0; i < n; ++i) q.push_back ((uint8_t) ('a' + r.below (26))); }
  else { unsigned n = 900 + r.below (400); for (unsigned i = 0; i < n; ++i) q.push_back (r.chance (0.03) ? '\n' : (uint8_t) ('a' + r.below (26))); }
}
int main (int argc, char **argv)
{
  uint64_t seed = argc > 1 ? strtoull (argv[1], 0, 10) : 1;
  int nops = argc > 2 ? atoi (argv[2]) : 200;
  Rng2 r{seed * 2654435761ull + 17}; for (int i = 0; i < 5; ++i) r.next ();
  Mock m; m.init (seed, 0); g_mock = &m;
  shim_set_trace (stdout);
  printf ("SEED %llu\n", (unsigned long long) seed);
  static const int ports[3] = {8882, 8881, 8880};
  double stepp = r.chance (0.5) ? 0.7 : 0.08; bool bt_started = false; int bt_at = r.chance (0.5) ? (int) (nops / 3 + r.below (nops / 3)) : -1;
  double sendp = r.chance (0.5) ? 0.05 : 0.2;
  for (int op = 0; op < nops; ++op)
    {
      uint32_t k = r.below (10);
      static const unsigned bnd[] = {40, 200, 2000, 5000, 30000};
      if (r.chance (0.15)) g_clock_us += 1000ull * bnd[r.below (5)]; else
      g_clock_us += k < 5 ? 1000ull * r.below (30) : k < 8 ? 1000ull * (30 + r.below (400)) : k < 9 ? 1000ull * (1500 + r.below (4000)) : 1000ull * r.below (9000);
      for (int p = 0; p < 3; ++p) if (r.chance (0.07)) ++g_pend[ports[p]];
      for (size_t i = 0; i < g_socks.size (); ++i)
        {
          Sock &s = g_socks[i]; if (s.stopped) continue;
          if (r.chance (0.25)) { std::deque<uint8_t> t; gen_uart (r, t); for (uint8_t b : t) s.rx.push_back (b); }
          if (r.chance (0.02)) s.peer_closed = true;
          if (r.chance (0.02)) s.conn = false;
          if (r.chance (sendp)) { s.send_mode = r.chance (0.4) ? 0 : (r.chance (0.5) ? 2 : (int) r.below (8)); s.partial = r.below (200); }
        }
      for (int n = 0; n < 3; ++n) { if (r.chance (0.5)) gen_uart (r, g_uarts[n]->rx); g_uarts[n]->room = r.chance (0.2) ? (int) r.below (100) : 82 + (int) r.below (1000); }
      if (r.chance (0.05)) g_bt_client = ! g_bt_client;
      if (g_bt_client && r.chance (0.3)) { unsigned n = r.below (50); for (unsigned i = 0; i < n; ++i) g_bt_rx.push_back ((uint8_t) r.below (256)); }
      g_bt_begin_ok = ! r.chance (0.3);
      if (op == bt_at && ! bt_started)
        {
          bt_started = true;
          std::string nm = r.chance (0.3) ? std::string (40, 'N') : "Larus_AB12";
          printf ("CALL btstart %llu %s\n", (unsigned long long) g_clock_us, nm.c_str ()); fflush (stdout);
          startBluetoothBridge (nm.c_str ());
          printf ("RET\n");
          continue;
        }
      printf ("CALL tick %llu\n", (unsigned long long) g_clock_us); fflush (stdout);
      handleUartBridge ();
      printf ("RET\n");
      if (bt_started && r.chance (stepp))
        {
          g_task_budget = 1 + (int) r.below (3);
          printf ("CALL btstep %d\n", g_task_budget); fflush (stdout);
          try { if (g_task) g_task (nullptr); } catch (TaskYield &) {}
          printf ("RET\n");
        }
    }
  shim_trace ("END");
  return 0;
}
