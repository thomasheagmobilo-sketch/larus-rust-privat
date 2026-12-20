#pragma once
#include "WiFi.h"
struct Preferences
{
  std::string ns;
  bool begin (const char *n, bool ro = false);
  String getString (const char *k, const String &d);
  bool getBool (const char *k, bool d);
  size_t putString (const char *k, const String &v);
  size_t putBool (const char *k, bool v);
  void end () { wtrace ("A nvs_end"); }
};
