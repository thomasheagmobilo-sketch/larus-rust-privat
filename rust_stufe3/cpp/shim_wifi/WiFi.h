#pragma once
#include "Arduino.h"
enum wifi_mode_t { WIFI_OFF = 0, WIFI_STA = 1, WIFI_AP = 2, WIFI_AP_STA = 3 };
#define WL_CONNECTED 3
#define WL_DISCONNECTED 6
typedef int wl_status_t;
typedef int WiFiEvent_t;
#define ARDUINO_EVENT_WIFI_AP_STACONNECTED 14
enum wifi_power_t { WIFI_POWER_19_5dBm = 78, WIFI_POWER_13dBm = 52 };
struct WifiEnv
{
  int mode = 0; bool connecting = false; uint64_t connect_at_us = 0; bool net_up = true; int stations = 0; int64_t next_connect_ms = 0; bool nvs_ok = true;
  void (*cb) (int) = nullptr;
};
extern WifiEnv g_env;
void wtrace (const char *fmt, ...);
struct WiFiClass
{
  bool mode (wifi_mode_t m);
  bool softAP (const char *s, const char *p);
  bool softAPConfig (IPAddress, IPAddress, IPAddress);
  bool setTxPower (wifi_power_t p);
  void setHostname (const char *h);
  bool softAPdisconnect (bool wifioff = false);
  bool disconnect (bool wifioff = false, bool eraseap = false);
  int begin (const char *s, const char *p);
  wl_status_t status ();
  uint8_t softAPgetStationNum ();
  IPAddress localIP () { return IPAddress (); }
  void onEvent (void (*f) (WiFiEvent_t)) { g_env.cb = f; }
};
extern WiFiClass WiFi;
struct EspShim2 { void restart (); };
extern EspShim2 ESP;
