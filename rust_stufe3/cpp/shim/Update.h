#pragma once
#include "Arduino.h"
#include "websim.h"
#define UPDATE_SIZE_UNKNOWN 0xFFFFFFFFu
struct UpdateShim
{
  bool begin (size_t) { g_web.fx.push_back ("ub"); return g_web.ufail != 1; }
  size_t write (uint8_t *, size_t n) { g_web.fx.push_back ("uw" + std::to_string (n)); ++g_web.uwrites; if (g_web.ufail == 2 && g_web.uwrites >= 2) return 0; return n; }
  bool end (bool) { g_web.fx.push_back ("ue"); return g_web.ufail != 3; }
  void abort () { g_web.fx.push_back ("ua"); }
  String errorString () { return String (g_web.ufail == 1 ? "begin failed" : g_web.ufail == 2 ? "write failed" : "end failed"); }
};
extern UpdateShim Update;
struct EspShim { void restart () { g_web.fx.push_back ("restart"); } };
extern EspShim ESP;
