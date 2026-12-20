// Treiber 2: die UNVERAENDERTE web_server.cpp (15 Routen) + wlan_link_client.cpp gegen den nachgebildeten STM32.
#include "Arduino.h"
#include "mock.h"
#include "WebServer.h"
#include "WiFi.h"
#include "Update.h"
#include "wifi_config.h"
#include "web_server.h"
#include "wlan_link_client.h"
#include "git-commit-version.h"
#include <vector>
#define PR(...) (shim_trace_flush_ready (), printf (__VA_ARGS__))
void shim_trace_flush_ready (void);
void shim_set_trace (FILE *f);
void shim_trace (const char *fmt, ...);
WebSim g_web; WiFiShim WiFi; UpdateShim Update; EspShim ESP;
extern WebServer *g_server_ptr;
size_t WiFiClient::write (const uint8_t *d, size_t n)
{
  if (g_web.disconnected) return 0;
  if (g_web.cfail >= 0 && g_web.written + (long) n > g_web.cfail) return 0;
  g_web.body.append ((const char *) d, n); g_web.written += (long) n; ++g_web.writes; return n;
}
bool WiFiClient::connected () const { if (g_web.disc_after >= 0 && g_web.writes >= g_web.disc_after) return false; return ! g_web.disconnected; }
void WiFiClient::stop () { g_web.stopped = true; g_web.disconnected = true; }
void handleUartBridge (void) {}
void startBluetoothBridge (const char *) {}
bool bluetoothBridgeActive (void) { return false; }
wifi_config_mode_t wifiConfigCurrentMode (void) { return g_web.sta ? WIFI_CONFIG_MODE_STA : WIFI_CONFIG_MODE_AP; }
bool wifiConfigStaConfigured (void) { return g_web.sta_cfg; }
String wifiConfigStaSsid (void) { return String (g_web.sta_ssid); }
bool wifiConfigAlwaysOn (void) { return g_web.always_on; }
void saveWifiConfigAndRestart (const char *s, const char *p);
bool saveWifiAlwaysOn (bool e) { g_web.fx.push_back (std::string ("always") + (e ? "1" : "0")); return g_web.save_ok; }
static std::string hexs (const void *p, size_t n) { static const char *d = "0123456789abcdef"; std::string o; for (size_t i = 0; i < n; ++i) { uint8_t b = ((const uint8_t *) p)[i]; o += d[b >> 4]; o += d[b & 15]; } return o.empty () ? "-" : o; }
static std::string hx (const std::string &s) { return hexs (s.data (), s.size ()); }
void saveWifiConfigAndRestart (const char *s, const char *p) { g_web.fx.push_back ("wifi(" + hx (s) + "," + hx (p) + ")"); g_web.fx.push_back ("restart"); }
static uint64_t fnv (const std::string &s) { uint64_t h = 1469598103934665603ull; for (unsigned char c : s) { h ^= c; h *= 1099511628211ull; } return h; }
extern void setup_server_for_test (void);
extern WebServer *the_server (void);

static std::string digest ()
{
  std::string hd; for (auto &h : g_web.headers) hd += hx (h.first) + ":" + hx (h.second) + ",";
  std::string fx; for (auto &f : g_web.fx) fx += f + ";";
  std::string scs; for (size_t n : g_web.sc) scs += std::to_string (n) + ","; if (scs.empty ()) scs = "-";
  char b[200];
  snprintf (b, sizeof b, "%016llx", (unsigned long long) fnv (g_web.body));
  return "status=" + std::to_string (g_web.status) + " ctype=" + hx (g_web.ctype) + " cl=" + g_web.cl + " hdrs=" + (hd.empty () ? "-" : hd) + " body=" + std::to_string (g_web.body.size ()) + ":" + b + " sc=" + scs + " stopped=" + (g_web.stopped ? "1" : "0") + " fx=" + (fx.empty () ? "-" : fx);
}

int main (int argc, char **argv)
{
  uint64_t seed = argc > 1 ? strtoull (argv[1], 0, 10) : 1;
  int nops = argc > 2 ? atoi (argv[2]) : 100;
  Mock m; Rng r{seed * 104729 + 7}; for (int i = 0; i < 5; ++i) r.next ();
  double prof[] = {0, 0, 0, 0.02, 0.08, 0.2};
  m.init (seed, prof[r.below (6)]); g_mock = &m;
  shim_set_trace (stdout);
  PR ("SEED %llu fault_p %.2f\n", (unsigned long long) seed, m.fault_p);
  PR ("GIT %s\n", GIT_TAG_INFO);
  PR ("CALL begin\n"); wlanLink.begin (); PR ("RET\n");
  setupWebServer ();
  WebServer *srv = the_server ();
  struct R_ { const char *p; HTTPMethod m; int w; };
  static const R_ routes[] = { {"/", HTTP_GET, 2}, {"/status", HTTP_GET, 6}, {"/audio", HTTP_GET, 1}, {"/debug", HTTP_GET, 1}, {"/microphone", HTTP_GET, 4}, {"/files", HTTP_GET, 8}, {"/files/download", HTTP_GET, 10}, {"/files/delete", HTTP_POST, 5}, {"/format", HTTP_POST, 3}, {"/logging/stop", HTTP_POST, 2}, {"/logging/start", HTTP_POST, 2}, {"/update", HTTP_POST, 8}, {"/update_esp32", HTTP_POST, 6}, {"/wifi/config", HTTP_POST, 6}, {"/wifi/always_on", HTTP_POST, 3} };
  int wsum = 0; for (auto &x : routes) wsum += x.w;
  static const char *hosts[] = {"192.168.4.1", "larus.local", "192.168.4.1:80", "evil.com", "LARUS.LOCAL.", "my.fritz.box", "1..2.3", "999.1.1.1", "256.0.0.1", "255.255.255.255", "", "a.b", "10.0.0.5:8080", "x.home.arpa", "host.internal", "larus", "foo.localdomain", "1.2.3", "1.2.3.4.5", "Speedport.IP", "example.com.", "10.1.2.3", "a:b:c", "x.lan:9"};
  for (int op = 0; op < nops; ++op)
    {
      int pick = (int) r.below (wsum); const R_ *rt = &routes[0]; for (auto &x : routes) { if (pick < x.w) { rt = &x; break; } pick -= x.w; }
      g_web.reset (); g_web.args.clear ();
      g_web.method = rt->m == HTTP_GET ? "GET" : "POST"; g_web.path = rt->p;
      g_web.host = r.below (10) ? (r.below (3) ? "192.168.4.1" : hosts[r.below (sizeof hosts / sizeof *hosts)]) : hosts[r.below (sizeof hosts / sizeof *hosts)];
      g_web.has_origin = r.chance (0.5);
      if (g_web.has_origin) { uint32_t o = r.below (6); g_web.origin = o == 0 ? "" : o == 1 ? "null" : o == 2 ? "http://other.example" : "http://" + g_web.host; }
      else g_web.origin.clear ();
      auto name = [&] () { uint32_t k = r.below (8); std::string s;
        if (k < 4 && ! m.files.empty ()) return m.files[r.below ((uint32_t) m.files.size ())].name;
        if (k == 4 && ! m.rootfiles.empty ()) return m.rootfiles[r.below ((uint32_t) m.rootfiles.size ())].name;
        if (k == 5) return std::string ("we\"ird\x01na\x1fme.lrsx");
        if (k == 6) return std::string ();
        unsigned n = r.below (60); for (unsigned i = 0; i < n; ++i) s += (char) ('a' + r.below (26)); return s; };
      std::string p = rt->p;
      if (p == "/files") { uint32_t k = r.below (4); if (k == 0) g_web.args.push_back ({"root", "1"}); else if (k == 1) g_web.args.push_back ({"root", "0"}); else if (k == 2) g_web.args.push_back ({"root", "11"}); }
      else if (p == "/files/download" || p == "/files/delete") { if (r.below (12)) g_web.args.push_back ({"name", name ()}); if (r.chance (0.2)) g_web.args.push_back ({"root", "1"}); if (r.chance (0.05)) g_web.args.push_back ({"name", "second"}); }
      else if (p == "/format") { uint32_t k = r.below (4); if (k < 2) g_web.args.push_back ({"confirm", "YES_FORMAT"}); else if (k == 2) g_web.args.push_back ({"confirm", "yes_format"}); }
      else if (p == "/wifi/config")
        { auto s = [&] (unsigned lo, unsigned hi) { std::string x; unsigned n = lo + r.below (hi - lo + 1); for (unsigned i = 0; i < n; ++i) x += (char) ('A' + r.below (50)); return x; };
          uint32_t k = r.below (10);
          if (k != 0) g_web.args.push_back ({"ssid", r.chance (0.15) ? "" : s (1, 36)});
          if (k != 1) g_web.args.push_back ({"password", r.chance (0.15) ? "" : (r.chance (0.5) ? s (0, 10) : s (60, 66))}); }
      else if (p == "/wifi/always_on") { uint32_t k = r.below (5); if (k == 0) g_web.args.push_back ({"enabled", "0"}); else if (k == 1 || k == 2) g_web.args.push_back ({"enabled", "1"}); else if (k == 3) g_web.args.push_back ({"enabled", "2"}); }
      g_web.cfail = r.chance (0.15) ? (long) r.below (20000) : -1;
      g_web.disc_after = r.chance (0.1) ? (long) r.below (8) : -1;
      g_web.ufail = r.chance (0.2) ? 1 + (int) r.below (3) : 0;
      g_web.sta = r.chance (0.5); g_web.sta_cfg = r.chance (0.6); g_web.always_on = r.chance (0.5); g_web.save_ok = ! r.chance (0.1);
      g_web.sta_ssid = r.chance (0.2) ? "" : (r.chance (0.2) ? std::string ("ne\"t\\wo\x02rk") : "HomeNet" + std::to_string (r.below (100)));
      g_web.ip_sta = "10." + std::to_string (r.below (256)) + ".1.7";
      // optionale Aenderung des STM32-Zustands
      if (r.chance (0.05)) m.logging_active = ! m.logging_active;
      // Upload
      int upmode = 0; std::string upname; std::vector<uint8_t> updata; uint32_t chunkseed = 1;
      if (p == "/update" || p == "/update_esp32")
        { uint32_t k = r.below (10); upmode = k < 7 ? 1 : (k < 9 ? 2 : 0);
          uint32_t sz = r.below (6) == 0 ? 0 : (r.chance (0.4) ? 4096u * (1 + r.below (3)) + (r.chance (0.5) ? 0 : r.below (7)) : r.below (30000)); if (r.chance (0.02)) sz = 70000;
          updata.resize (sz); for (auto &b : updata) b = (uint8_t) r.next ();
          upname = r.chance (0.1) ? "" : (r.chance (0.1) ? std::string (60, 'q') : "larus_sensor_" + std::to_string (r.below (99)) + ".bin"); chunkseed = r.next () | 1; }
      PR ("CALL http %s %s %s %s %zu", g_web.method.c_str (), g_web.path.c_str (), hx (g_web.host).c_str (), g_web.has_origin ? hx (g_web.origin).c_str () : "~", g_web.args.size ());
      for (auto &a : g_web.args) PR (" %s %s", hx (a.first).c_str (), hx (a.second).c_str ());
      PR (" %d %s %zu %u %s %ld %ld %d %d %d %s %d %d %s\n", upmode, hx (upname).c_str (), updata.size (), chunkseed, hexs (updata.data (), updata.size ()).c_str (), g_web.cfail, g_web.disc_after, g_web.ufail, g_web.sta, g_web.sta_cfg, hx (g_web.sta_ssid).c_str (), g_web.always_on, g_web.save_ok, g_web.ip_sta.c_str ());
      // Ausfuehren
      WebServer::Route *route = nullptr; for (auto &x : srv->routes) if (x.path == rt->p && x.m == rt->m) route = &x;
      bool call_handler = true;
      if (route->up && upmode != 0)
        { srv->up.filename = String (upname); srv->up.name = String ("f"); srv->up.type = String ("application/octet-stream");
          srv->up.status = UPLOAD_FILE_START; srv->up.totalSize = 0; srv->up.currentSize = 0; srv->up.buf = nullptr; route->up ();
          uint32_t st = chunkseed; size_t off = 0; unsigned pi = 0; static const size_t pat[] = {4095, 1, 4097, 4096, 2}; size_t limit = upmode == 2 ? updata.size () / 2 : updata.size ();
          while (off < limit) { st = st * 1664525u + 1013904223u; size_t n = 1 + (st >> 8) % 1500; if ((chunkseed & 7) == 0) n = pat[pi++ % 5]; if (off + n > limit) n = limit - off;
            srv->up.status = UPLOAD_FILE_WRITE; srv->up.buf = updata.data () + off; srv->up.currentSize = n; srv->up.totalSize = off + n; route->up (); off += n; }
          if (upmode == 1) { srv->up.status = UPLOAD_FILE_END; srv->up.totalSize = updata.size (); srv->up.currentSize = 0; route->up (); }
          else { srv->up.status = UPLOAD_FILE_ABORTED; route->up (); call_handler = false; } }
      if (call_handler) route->h ();
      PR ("RET %s\n", digest ().c_str ());
    }
  shim_trace ("END");
  return 0;
}
