#pragma once
// Wird mit -include vor uart_bridge.cpp geladen: macht aus `Serial` einen HardwareSerial.
#define Serial g_ardu_unused
#include "Arduino.h"
#undef Serial
#include <deque>
#include <vector>
#include <string>
#include <stdint.h>
#define SERIAL_8N1 0x800001c
#include <sys/socket.h>
void ktrace (const char *fmt, ...);
class HardwareSerial
{
public:
  int id; std::deque<uint8_t> rx; int room = 1024;
  HardwareSerial (int i = 0);
  void begin (int, uint32_t = 0, int = -1, int = -1) {}
  void setRxBufferSize (size_t) {}
  void setTxBufferSize (size_t) {}
  void print (const char *) {}
  void println (const char *) {}
  int available ();
  int read ();
  size_t write (const uint8_t *d, size_t n);
  int availableForWrite ();
};
extern HardwareSerial g_serial0;
#define Serial g_serial0
extern HardwareSerial *g_uarts[3];
inline HardwareSerial::HardwareSerial (int i) : id (i) { g_uarts[i] = this; }
