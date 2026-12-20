#pragma once
#include "Arduino.h"
#include "websim.h"
struct WiFiShim
{
  struct Ip { std::string s; String toString () const { return String (s); } };
  Ip localIP () const { return {g_web.ip_sta}; }
  Ip softAPIP () const { return {g_web.ip_ap}; }
};
extern WiFiShim WiFi;
