// Host-Shim fuer die unveraenderte ESP32-Arduino-Quelle (Stufe 3). Kein Teil der Firmware.
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
#include <string>
#include <algorithm>
#include <ctype.h>

#define HIGH 1
#define LOW 0
#define OUTPUT 1
#define INPUT 0
#define INPUT_PULLDOWN 2
#define PROGMEM
#define IRAM_ATTR

// ---- virtuelle Zeit + Spur (shim_core.cpp) ----
extern uint64_t g_clock_us;
void shim_trace (const char *fmt, ...);
void shim_trace_flush_ready (void);
uint32_t millis (void);
void delay (uint32_t ms);
void delayMicroseconds (uint32_t us);
void yield (void);
void pinMode (int, int);
void digitalWrite (int pin, int v);
int digitalRead (int pin);
uint32_t esp_random (void);

struct SerialShim
{
  void begin (int) {}
  void printf (const char *, ...) {}
  void print (const char *) {}
  void print (int) {}
  template <class T> void print (const T &) {}
  void println (const char *) {}
  template <class T> void println (const T &) {}
  void println () {}
};
extern SerialShim Serial;

// ---- Arduino String (die benutzten Methoden) ----
class String
{
public:
  std::string s;
  String () {}
  String (const char *c) : s (c ? c : "") {}
  String (const std::string &x) : s (x) {}
  String (int v) : s (std::to_string (v)) {}
  String (unsigned v) : s (std::to_string (v)) {}
  String (long v) : s (std::to_string (v)) {}
  String (unsigned long v) : s (std::to_string (v)) {}
  String (unsigned long long v) : s (std::to_string (v)) {}
  String (uint8_t v) : s (std::to_string ((unsigned) v)) {}
  String (uint16_t v) : s (std::to_string ((unsigned) v)) {}
  String (float v, unsigned decimals = 2) { char b[48]; snprintf (b, sizeof b, "%.*f", (int) decimals, (double) v); s = b; }
  String (double v, unsigned decimals = 2) { char b[48]; snprintf (b, sizeof b, "%.*f", (int) decimals, v); s = b; }
  unsigned length () const { return (unsigned) s.size (); }
  const char *c_str () const { return s.c_str (); }
  char operator[] (int i) const { return s[(size_t) i]; }
  String &operator+= (const String &o) { s += o.s; return *this; }
  String &operator+= (const char *o) { s += o; return *this; }
  String &operator+= (char c) { s += c; return *this; }
  void reserve (unsigned) {}
  bool operator== (const String &o) const { return s == o.s; }
  bool operator!= (const String &o) const { return s != o.s; }
  bool operator== (const char *o) const { return s == o; }
  bool operator!= (const char *o) const { return s != o; }
  int lastIndexOf (char c) const { size_t p = s.rfind (c); return p == std::string::npos ? -1 : (int) p; }
  int indexOf (char c) const { size_t p = s.find (c); return p == std::string::npos ? -1 : (int) p; }
  int indexOf (const char *c) const { size_t p = s.find (c); return p == std::string::npos ? -1 : (int) p; }
  String substring (unsigned a) const { return String (s.substr (a)); }
  String substring (unsigned a, unsigned b) const { return String (s.substr (a, b - a)); }
  void toLowerCase () { for (auto &c : s) c = (char) tolower ((unsigned char) c); }
  bool endsWith (const char *x) const { size_t n = strlen (x); return s.size () >= n && s.compare (s.size () - n, n, x) == 0; }
  void remove (unsigned i) { s.erase (i); }
  void remove (unsigned i, unsigned n) { s.erase (i, n); }
  void replace (const char *a, const char *b) { size_t p = 0, la = strlen (a), lb = strlen (b); while ((p = s.find (a, p)) != std::string::npos) { s.replace (p, la, b); p += lb; } }
};
inline String operator+ (const String &a, const String &b) { return String (a.s + b.s); }
inline String operator+ (const char *a, const String &b) { return String (std::string (a) + b.s); }
inline String operator+ (const String &a, const char *b) { return String (a.s + b); }

struct IPAddress
{
  IPAddress () {}
  IPAddress (int, int, int, int) {}
  // wie arduino-esp32 IPAddress::fromString4: Ziffern und Punkte, genau 3 Punkte, jeder Teil <= 255, leere Teile = 0
  bool fromString (const String &x)
  {
    unsigned acc = 0, dots = 0; const char *a = x.c_str ();
    while (*a) { char c = *a++; if (c >= '0' && c <= '9') { acc = acc * 10 + (unsigned) (c - '0'); if (acc > 255) return false; } else if (c == '.') { if (dots == 3) return false; ++dots; acc = 0; } else return false; }
    return dots == 3;
  }
  String toString () const { return String ("0.0.0.0"); }
};
