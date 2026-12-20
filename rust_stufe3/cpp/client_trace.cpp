// Treiber 1: die UNVERAENDERTE wlan_link_client.cpp gegen den nachgebildeten STM32.
// Schreibt eine Spur (CALL/Ereignisse/RET), die der Rust-Nachspieler Zeile fuer Zeile prueft.
#include "Arduino.h"
#include "mock.h"
#include "wlan_link_client.h"
#include <vector>
#define PR(...) (shim_trace_flush_ready (), printf (__VA_ARGS__))
void shim_trace_flush_ready (void);
void shim_set_trace (FILE *f);
void shim_trace (const char *fmt, ...);
static std::string hexs (const void *p, size_t n) { static const char *d = "0123456789abcdef"; std::string o; for (size_t i = 0; i < n; ++i) { uint8_t b = ((const uint8_t *) p)[i]; o += d[b >> 4]; o += d[b & 15]; } return o.empty () ? "-" : o; }
static std::string nm (const std::string &s) { return hexs (s.data (), s.size ()); }
int main (int argc, char **argv)
{
  uint64_t seed = argc > 1 ? strtoull (argv[1], 0, 10) : 1;
  int nops = argc > 2 ? atoi (argv[2]) : 200;
  Mock m; Rng r{seed * 7919 + 13}; for (int i = 0; i < 5; ++i) r.next ();
  double prof[] = {0, 0, 0.03, 0.1, 0.3, 0.6};
  m.init (seed, prof[r.below (6)]); g_mock = &m;
  shim_set_trace (stdout);
  PR ("SEED %llu fault_p %.2f\n", (unsigned long long) seed, m.fault_p);
  PR ("CALL begin\n"); wlanLink.begin (); PR ("RET\n");
  static uint8_t buf[5000];
  for (int op = 0; op < nops; ++op)
    {
      uint32_t k = r.below (24);
      auto fname = [&] () { std::string s; if (r.chance (0.7) && ! m.files.empty ()) s = m.files[r.below ((uint32_t) m.files.size ())].name; else { unsigned n = r.below (60); for (unsigned i = 0; i < n; ++i) s += (char) ('a' + r.below (26)); } return s; };
      wlan_link_nack_reason_t nr = (wlan_link_nack_reason_t) 0xEE;
      if (k == 0) { uint32_t to = r.below (3) ? 3000 : r.below (200); PR ("CALL wait %u\n", to); bool ok = wlanLink.waitForLinkReady (to); PR ("RET %d\n", ok); }
      else if (k <= 2) { bool single = r.chance (0.5); PR ("CALL status %d\n", single); wlan_link_status_payload_t o; memset (&o, 0x77, sizeof o); bool ok = wlanLink.statusRequest (o, single); PR ("RET %d %s\n", ok, ok ? hexs (&o, sizeof o).c_str () : "-"); }
      else if (k <= 5) { uint32_t idx = r.below (35); bool root = r.chance (0.2); PR ("CALL list %u %d\n", idx, root); wlan_link_list_response_payload_t o; memset (&o, 0x77, sizeof o); bool ok = wlanLink.listRequest (idx, o, root); PR ("RET %d %s\n", ok, ok ? hexs (&o, sizeof o).c_str () : "-"); }
      else if (k == 6) { std::string n = fname (); uint32_t t = r.next (); PR ("CALL upbegin %s %u\n", nm (n).c_str (), t); bool ok = wlanLink.uploadBegin (n.c_str (), t, nr); PR ("RET %d %u\n", ok, nr); }
      else if (k <= 9) { uint32_t idx = r.chance (0.7) ? 0 : r.below (4); uint32_t len = r.chance (0.5) ? 4096 : r.below (4097); for (uint32_t i = 0; i < len; ++i) buf[i] = (uint8_t) r.next (); PR ("CALL upchunk %u %s\n", idx, hexs (buf, len).c_str ()); bool ok = wlanLink.uploadChunk (idx, buf, len, nr); PR ("RET %d %u\n", ok, nr); }
      else if (k == 10) { uint32_t c = r.next (); PR ("CALL upend %u\n", c); bool ok = wlanLink.uploadEnd (c, nr); PR ("RET %d %u\n", ok, nr); }
      else if (k == 11) { PR ("CALL upabort\n"); wlanLink.uploadAbort (); PR ("RET\n"); }
      else if (k == 12) { std::string n = fname (); bool root = r.chance (0.2); uint32_t sz = 0xDEAD; PR ("CALL dlbegin %s %d\n", nm (n).c_str (), root); bool ok = wlanLink.downloadBegin (n.c_str (), sz, nr, root); PR ("RET %d %u %u\n", ok, ok ? sz : 0, nr); }
      else if (k <= 15) { uint32_t idx = r.chance (0.6) ? m.dl_expected : r.below (4); uint32_t vb = 0xBEEF; memset (buf, 0x55, 4096); PR ("CALL dlchunk %u\n", idx); bool ok = wlanLink.downloadChunk (idx, buf, vb, nr); PR ("RET %d %u %u %s\n", ok, ok ? vb : 0, nr, ok ? hexs (buf, vb).c_str () : "-"); }
      else if (k == 16) { PR ("CALL dlend\n"); wlanLink.downloadEnd (); PR ("RET\n"); }
      else if (k == 17) { std::string n = fname (); bool root = r.chance (0.2); PR ("CALL del %s %d\n", nm (n).c_str (), root); bool ok = wlanLink.deleteFile (n.c_str (), nr, root); PR ("RET %d %u\n", ok, nr); }
      else if (k == 18) { if (r.chance (0.5)) continue; PR ("CALL format\n"); bool ok = wlanLink.formatSdCard (nr); PR ("RET %d %u\n", ok, nr); }
      else if (k == 19) { bool st = r.chance (0.5); PR ("CALL %s\n", st ? "stoplog" : "startlog"); bool ok = st ? wlanLink.stopLogging () : wlanLink.startLogging (); PR ("RET %d\n", ok); }
      else if (k == 20) { PR ("CALL mic\n"); wlan_link_microphone_payload_t o; bool sup = true; bool ok = wlanLink.microphoneRequest (o, sup); PR ("RET %d %d %s\n", ok, sup, hexs (&o, sizeof o).c_str ()); }
      else if (k <= 22) { unsigned n = r.chance (0.1) ? 81 : r.below (5) == 0 ? r.below (81) : r.below (3); static wlan_link_can_frame_t tx[100], cap[200]; memset (tx, 0, sizeof tx); for (unsigned i = 0; i < n; ++i) { tx[i].id = r.below (0x800); tx[i].dlc = r.chance (0.1) ? r.below (16) : r.below (9); for (int j = 0; j < 8; ++j) tx[i].data[j] = (uint8_t) r.next (); }
        PR ("CALL can %u %s\n", n, hexs (tx, n * sizeof (wlan_link_can_frame_t)).c_str ()); wlan_link_can_exchange_response_t resp; memset (&resp, 0x66, sizeof resp); bool sup = true; memset (cap, 0, sizeof cap);
        bool ok = wlanLink.canExchange (tx, (uint16_t) n, resp, cap, sup); PR ("RET %d %d %s %s\n", ok, sup, ok && sup ? hexs (&resp, sizeof resp).c_str () : "-", ok && sup ? hexs (cap, resp.frame_count * 20u).c_str () : "-"); }
      else { uint32_t n = r.below (200) * 4; if (r.chance (0.5)) n = r.below (800); for (uint32_t i = 0; i < n; ++i) buf[i] = (uint8_t) r.next ();
        uint32_t crc = wlan_link_crc32_init (); uint16_t c16 = wlan_link_crc16_ccitt (buf, n);
        PR ("CALL crc %s\n", hexs (buf, n).c_str ()); crc = wlan_link_crc32_update (crc, buf, n & ~3u); PR ("RET %u %u\n", crc, c16); }
    }
  shim_trace ("END");
  return 0;
}
