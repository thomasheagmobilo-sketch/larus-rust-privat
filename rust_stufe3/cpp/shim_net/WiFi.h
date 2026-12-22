#pragma once
#include "Arduino.h"
#include <deque>
#include <vector>
#include <errno.h>
// Simulierte Sockets fuer can_bridge.cpp / uart_bridge.cpp
struct Sock { std::deque<uint8_t> rx; bool peer_closed = false; bool conn = true; int send_mode = 0; size_t partial = 0; bool stopped = false; std::vector<uint8_t> txlog; };
extern std::vector<Sock> g_socks; extern int g_pending;
void ktrace (const char *fmt, ...);
class WiFiClient
{
public:
  int id = -1;
  int fd () const { return (id >= 0 && ! g_socks[id].stopped) ? id : -1; }
  bool connected ();
  void stop ();
  int available ();
  int read ();
  void setNoDelay (bool) {}
  void setTimeout (int) {}
  operator bool () { return connected (); }
};
class WiFiServer
{
public:
  WiFiServer (int) {}
  void begin () {}
  void setNoDelay (bool) {}
  bool hasClient ();
  WiFiClient accept ();
};
