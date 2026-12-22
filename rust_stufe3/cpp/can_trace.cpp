// Treiber 4: die UNVERAENDERTE can_bridge.cpp (SLCAN, TCP 3333) mit simulierten Sockets und dem STM32-Mock.
#include "Arduino.h"
#include "mock.h"
#include "WiFi.h"
#include "can_bridge.h"
#include "wlan_link_client.h"
#include <stdarg.h>
void shim_set_trace (FILE *f);
void shim_trace (const char *fmt, ...);
void shim_trace_flush_ready (void);
std::vector<Sock> g_socks; int g_pending = 0;
void ktrace (const char *fmt, ...) { va_list ap, ap2; va_start (ap, fmt); va_copy (ap2, ap); int n = vsnprintf (nullptr, 0, fmt, ap); va_end (ap); std::vector<char> b ((size_t) n + 1); vsnprintf (b.data (), b.size (), fmt, ap2); va_end (ap2); shim_trace ("K %s", b.data ()); }
static std::string hexs (const void *p, size_t n) { static const char *d = "0123456789abcdef"; std::string o; for (size_t i = 0; i < n; ++i) { uint8_t b = ((const uint8_t *) p)[i]; o += d[b >> 4]; o += d[b & 15]; } return o.empty () ? "-" : o; }
bool WiFiClient::connected () { if (fd () < 0) return false; bool c = g_socks[id].conn; ktrace ("connected %d %d", id, c); return c; }
void WiFiClient::stop () { if (fd () < 0) { id = -1; return; } ktrace ("stop %d", id); g_socks[id].stopped = true; id = -1; }
int WiFiClient::available () { if (fd () < 0) return 0; int n = (int) g_socks[id].rx.size (); ktrace ("available %d %d", id, n); return n; }
int WiFiClient::read () { if (fd () < 0 || g_socks[id].rx.empty ()) return -1; int b = g_socks[id].rx.front (); g_socks[id].rx.pop_front (); ktrace ("read %d %d", id, b); return b; }
bool WiFiServer::hasClient () { bool h = g_pending > 0; ktrace ("hasClient %d", h); return h; }
WiFiClient WiFiServer::accept () { WiFiClient c; if (g_pending > 0) { --g_pending; g_socks.emplace_back (); c.id = (int) g_socks.size () - 1; } ktrace ("accept %d", c.id); return c; }
ssize_t sim_send (int fd, const void *buf, size_t len, int flags)
{
  Sock &s = g_socks[fd]; ssize_t r; int e = 0;
  switch (s.send_mode) { case 0: r = (ssize_t) len; break; case 1: r = (ssize_t) std::min (len, s.partial); break; case 2: r = -1; e = EAGAIN; break; case 3: r = -1; e = EPIPE; break; case 4: r = -1; e = ECONNRESET; break; case 5: r = -1; e = ENOTCONN; break; case 6: r = -1; e = EIO; break; default: r = 0; break; }
  if (r > 0) s.txlog.insert (s.txlog.end (), (const uint8_t *) buf, (const uint8_t *) buf + r);
  errno = e; const char *en = e == 0 ? "0" : e == EAGAIN ? "EAGAIN" : e == EPIPE ? "EPIPE" : e == ECONNRESET ? "ECONNRESET" : e == ENOTCONN ? "ENOTCONN" : "OTHER"; ktrace ("send %d %zu %s %zd %s", fd, len, hexs (buf, len).c_str (), r, en); errno = e; return r;
}
ssize_t sim_recv (int fd, void *buf, size_t len, int flags)
{
  Sock &s = g_socks[fd]; ssize_t r; int e = 0;
  if (s.peer_closed && s.rx.empty ()) r = 0; else if (! s.rx.empty ()) r = 1; else { r = -1; e = EAGAIN; }
  ktrace ("peek %d %zd", fd, r); errno = e; return r;
}
int main (int argc, char **argv)
{
  uint64_t seed = argc > 1 ? strtoull (argv[1], 0, 10) : 1;
  int nops = argc > 2 ? atoi (argv[2]) : 200;
  Mock m; Rng r{seed * 2654435761ull + 11}; for (int i = 0; i < 5; ++i) r.next ();
  double prof[] = {0, 0, 0.03, 0.1, 0.3};
  m.init (seed, prof[r.below (5)]); m.can_supported = ! r.chance (0.1); g_mock = &m;
  shim_set_trace (stdout);
  printf ("SEED %llu fault_p %.2f\n", (unsigned long long) seed, m.fault_p);
  #define PR(...) (shim_trace_flush_ready (), printf (__VA_ARGS__))
  PR ("CALL begin\n"); wlanLink.begin (); PR ("RET\n");
  PR ("CALL setup\n"); setupCanBridge (); PR ("RET\n");
  auto gen_cmd = [&] (std::string &o)
    {
      uint32_t k = r.below (24);
      static const char *fixed[] = {"S8", "S4", "O", "L", "C", "Z1", "Z0", "Z", "M00000000", "m00000000", "V", "N", "F", "", "X", "T1234567881122334455667788", "r1230", "t7FF8", "t0000"};
      if (k < 8) { o = fixed[r.below (sizeof fixed / sizeof *fixed)]; return; }
      if (k < 17) { unsigned dlc = r.below (10); char b[64]; snprintf (b, sizeof b, "t%03X%u", (unsigned) r.below (0x800), dlc); o = b; unsigned n = r.chance (0.9) ? dlc : r.below (10); for (unsigned i = 0; i < n; ++i) { snprintf (b, sizeof b, "%02X", (unsigned) r.below (256)); o += b; } if (r.chance (0.05)) o[r.below ((uint32_t) o.size ())] = 'G'; return; }
      if (k < 20) { unsigned n = 28 + r.below (10); o.clear (); for (unsigned i = 0; i < n; ++i) o += (char) ('A' + r.below (26)); return; }
      o.clear (); unsigned n = r.below (6); for (unsigned i = 0; i < n; ++i) o += (char) r.below (256);
    };
  size_t known_before = 0;
  double sendp = r.chance (0.5) ? 0.02 : 0.15;
  for (int op = 0; op < nops; ++op)
    {
      { static const unsigned bnd[] = {10, 1000, 5000, 4999}; if (r.chance (0.2)) g_clock_us += 1000ull * bnd[r.below (4)]; else g_clock_us += r.chance (0.1) ? 1000ull * r.below (7000) : 1000ull * r.below (30); }
      if (r.chance (0.08)) { ++g_pending; }
      size_t known_prev = known_before; known_before = g_socks.size ();
      for (size_t i = 0; i < g_socks.size (); ++i)
        {
          Sock &s = g_socks[i]; if (s.stopped) continue;
          if (i >= known_prev) { if (r.chance (0.6)) { s.rx.push_back ('O'); s.rx.push_back ('\r'); } if (r.chance (0.3)) { s.rx.push_back ('Z'); s.rx.push_back ('1'); s.rx.push_back ('\r'); } }
          if (r.chance (0.03)) { for (unsigned j = 0; j < 190; ++j) { const char *t = "t1232AABB\r"; for (const char *q = t; *q; ++q) s.rx.push_back ((uint8_t) *q); } }
          if (r.chance (0.35)) { unsigned n = r.below (4); for (unsigned j = 0; j < n; ++j) { std::string c; gen_cmd (c); for (char ch : c) s.rx.push_back ((uint8_t) ch); if (r.chance (0.9)) s.rx.push_back ('\r'); if (r.chance (0.1)) s.rx.push_back ('\n'); } }
          if (r.chance (0.02)) { for (unsigned j = 0; j < 4500; ++j) s.rx.push_back ('t'); }
          if (r.chance (0.04)) s.peer_closed = true;
          if (r.chance (0.02)) s.conn = false;
          if (r.chance (sendp)) { s.send_mode = r.chance (0.4) ? 0 : (r.chance (0.5) ? 2 : (int) r.below (8)); s.partial = r.below (100); }
        }
      PR ("CALL tick %llu %d\n", (unsigned long long) g_clock_us, g_pending);
      handleCanBridge ();
      PR ("RET\n");
    }
  shim_trace ("END");
  return 0;
}
