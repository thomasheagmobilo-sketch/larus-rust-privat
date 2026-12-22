// Treiber 3: die UNVERAENDERTE wifi_config.cpp (AP/STA-Zustandsmaschine) gegen eine Netzumgebung.
#include "Arduino.h"
#include "mock.h"
#include "wifi_config.h"
#include "WiFi.h"
#include "Preferences.h"
#include "ESPmDNS.h"
#include "esp_netif.h"
#include "esp_netif_net_stack.h"
extern "C" {
#include "lwip/etharp.h"
}
#include <stdarg.h>
#include <map>
void shim_set_trace (FILE *f);
WifiEnv g_env; WiFiClass WiFi; MdnsShim MDNS;
static FILE *g_out = stdout;
void wtrace (const char *fmt, ...) { fprintf (g_out, "t%llu ", (unsigned long long) g_clock_us); va_list ap; va_start (ap, fmt); vfprintf (g_out, fmt, ap); va_end (ap); fputc ('\n', g_out); }
static std::string hexs (const std::string &s) { static const char *d = "0123456789abcdef"; std::string o; for (unsigned char b : s) { o += d[b >> 4]; o += d[b & 15]; } return o.empty () ? "-" : o; }
static std::map<std::string, std::string> g_nvs;
bool WiFiClass::mode (wifi_mode_t m) { wtrace ("A mode %d", (int) m); g_env.mode = m; return true; }
bool WiFiClass::softAP (const char *s, const char *p) { wtrace ("A softAP %s %s", hexs (s).c_str (), hexs (p).c_str ()); return true; }
bool WiFiClass::softAPConfig (IPAddress, IPAddress, IPAddress) { wtrace ("A softAPConfig"); return true; }
bool WiFiClass::setTxPower (wifi_power_t p) { wtrace ("A txpower %d", (int) p); return true; }
void WiFiClass::setHostname (const char *h) { wtrace ("A hostname %s", h); }
bool WiFiClass::softAPdisconnect (bool w) { wtrace ("A softAPdisconnect %d", w); return true; }
bool WiFiClass::disconnect (bool w, bool) { wtrace ("A disconnect %d", w); g_env.connecting = false; return true; }
int WiFiClass::begin (const char *s, const char *p) { wtrace ("A begin %s %s", hexs (s).c_str (), hexs (p).c_str ()); g_env.connecting = true; g_env.connect_at_us = g_env.next_connect_ms < 0 ? ~0ull : g_clock_us + (uint64_t) g_env.next_connect_ms * 1000u; return 0; }
wl_status_t WiFiClass::status () { bool c = (g_env.mode & WIFI_STA) && g_env.connecting && g_env.net_up && g_clock_us >= g_env.connect_at_us; wtrace ("Q status %d", c); return c ? WL_CONNECTED : WL_DISCONNECTED; }
uint8_t WiFiClass::softAPgetStationNum () { int n = (g_env.mode & WIFI_AP) ? g_env.stations : 0; wtrace ("Q stations %d", n); return (uint8_t) n; }
bool Preferences::begin (const char *n, bool ro) { ns = n; wtrace ("A nvs_begin %s %d", n, ro); wtrace ("Q nvs_ok %d", g_env.nvs_ok); return g_env.nvs_ok; }
String Preferences::getString (const char *k, const String &d) { auto it = g_nvs.find (ns + "/" + k); std::string v = it == g_nvs.end () ? d.s : it->second; wtrace ("Q nvs_getString %s %s", k, hexs (v).c_str ()); return String (v); }
bool Preferences::getBool (const char *k, bool d) { auto it = g_nvs.find (ns + "/" + k); bool v = it == g_nvs.end () ? d : it->second == "1"; wtrace ("Q nvs_getBool %s %d", k, v); return v; }
size_t Preferences::putString (const char *k, const String &v) { wtrace ("A nvs_putString %s %s", k, hexs (v.s).c_str ()); if (g_env.nvs_ok) g_nvs[ns + "/" + k] = v.s; return v.s.size (); }
size_t Preferences::putBool (const char *k, bool v) { wtrace ("A nvs_putBool %s %d", k, v); if (g_env.nvs_ok) g_nvs[ns + "/" + k] = v ? "1" : "0"; wtrace ("Q nvs_put_ok %d", g_env.nvs_ok); return g_env.nvs_ok ? 1 : 0; }
esp_netif_t *esp_netif_get_handle_from_ifkey (const char *k) { static int x; bool have = (g_clock_us / 1000) % 3 != 0; wtrace ("Q netif %d", have); return have ? (esp_netif_t *) &x : nullptr; }
void *esp_netif_get_netif_impl (esp_netif_t *) { static struct netif n; bool have = (g_clock_us / 1000) % 5 != 0; wtrace ("Q netif_impl %d", have); return have ? &n : nullptr; }
void etharp_gratuitous (struct netif *) { wtrace ("A etharp"); }
EspShim2 ESP; void EspShim2::restart () { wtrace ("A restart"); }
uint64_t g_clock_us = 0; SerialShim Serial;
uint32_t millis (void) { return (uint32_t) (g_clock_us / 1000u); }
void delay (uint32_t ms) { wtrace ("A delay %u", ms); g_clock_us += (uint64_t) ms * 1000u; }
void delayMicroseconds (uint32_t us) { g_clock_us += us; }
void yield (void) {}
void pinMode (int, int) {} void digitalWrite (int, int) {} int digitalRead (int) { return 0; } uint32_t esp_random (void) { return 0; }
static void report ()
{
  printf ("RET %d %d %s %d\n", (int) wifiConfigCurrentMode (), (int) wifiConfigStaConfigured (), hexs (wifiConfigStaSsid ().s).c_str (), (int) wifiConfigAlwaysOn ());
}
int main (int argc, char **argv)
{
  uint64_t seed = argc > 1 ? strtoull (argv[1], 0, 10) : 1;
  int nops = argc > 2 ? atoi (argv[2]) : 100;
  Rng r{seed * 6700417 + 5}; for (int i = 0; i < 5; ++i) r.next ();
  g_env.net_up = r.chance (0.8); g_env.stations = r.below (3);
  auto cm = [&] () { static const int64_t v[] = {0, 300, 5000, 14000, 16000, 30000, -1}; return v[r.below (7)]; };
  g_env.next_connect_ms = cm (); g_env.nvs_ok = ! r.chance (0.1);
  if (r.chance (0.6)) { g_nvs["wificfg/ssid"] = "Heimnetz" + std::to_string (r.below (9)); g_nvs["wificfg/password"] = "geheim" + std::to_string (r.below (99)); }
  if (r.chance (0.3)) g_nvs["wificfg/wifialwayson"] = "1";
  std::string apssid = "Larus_" + std::to_string (1000 + r.below (8999)), appw = "ABCDEFGH23456789";
  printf ("SEED %llu\nCALL setup %s %s %d %lld\n", (unsigned long long) seed, hexs (apssid).c_str (), hexs (appw).c_str (), g_env.net_up, (long long) g_env.next_connect_ms);
  g_clock_us = 1000ull * r.below (3000);
  printf ("CLOCK %llu\n", (unsigned long long) g_clock_us);
  setupWifi (apssid.c_str (), appw.c_str ()); report ();
  for (int op = 0; op < nops; ++op)
    {
      uint32_t k = r.below (20);
      if (k < 14)
        { static const unsigned bnd[] = {1, 8000, 10000, 15000, 60000, 300000, 299999}; uint64_t dt = r.chance (0.2) ? 1000ull * bnd[r.below (7)] : r.chance (0.1) ? 1000ull * r.below (400000) : (r.chance (0.3) ? 1000ull * r.below (70000) : 1000ull * r.below (3000));
          if (r.chance (0.1)) g_env.net_up = ! g_env.net_up;
          if (r.chance (0.3)) g_env.stations = r.below (3);
          if (r.chance (0.3)) g_env.next_connect_ms = cm ();
          g_clock_us += dt;
          printf ("CALL tick %llu %d %d %lld\n", (unsigned long long) dt, g_env.net_up, g_env.stations, (long long) g_env.next_connect_ms);
          handleWifiLoop (); report (); }
      else if (k < 16) { bool v = r.chance (0.5); if (r.chance (0.1)) g_env.nvs_ok = ! g_env.nvs_ok; printf ("CALL alwayson %d %d\n", v, g_env.nvs_ok); bool ok = saveWifiAlwaysOn (v); printf ("OK %d\n", ok); report (); }
      else if (k == 16) { if (g_env.cb) { printf ("CALL event %d\n", 0); g_env.cb (ARDUINO_EVENT_WIFI_AP_STACONNECTED); report (); } }
      else if (k == 17) { printf ("CALL event %d\n", 1); if (g_env.cb) g_env.cb (3); report (); }
      else if (k == 18 && r.chance (0.3)) { std::string s = "Net" + std::to_string (r.below (50)), p = r.chance (0.3) ? "" : "passwort" + std::to_string (r.below (50)); printf ("CALL saveconfig %s %s\n", hexs (s).c_str (), hexs (p).c_str ()); saveWifiConfigAndRestart (s.c_str (), p.c_str ()); report (); }
    }
  printf ("END\n");
  return 0;
}
