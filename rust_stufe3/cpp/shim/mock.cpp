#include "Arduino.h"
#include "mock.h"
#include "wlan_link_protocol.h"
extern uint64_t g_clock_us;

static void le32 (std::vector<uint8_t> &v, uint32_t x) { for (int i = 0; i < 4; ++i) v.push_back ((uint8_t) (x >> (8 * i))); }
static void le16 (std::vector<uint8_t> &v, uint16_t x) { v.push_back ((uint8_t) x); v.push_back ((uint8_t) (x >> 8)); }
static void le64 (std::vector<uint8_t> &v, uint64_t x) { for (int i = 0; i < 8; ++i) v.push_back ((uint8_t) (x >> (8 * i))); }
static uint32_t rd32 (const uint8_t *p) { return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t) p[3] << 24); }

uint32_t mock_file_byte (const std::string &name, uint32_t i)
{
  uint32_t h = 2166136261u;
  for (char c : name) { h ^= (uint8_t) c; h *= 16777619u; }
  return (h + i * 7u + (i >> 8) * 13u) & 0xFF;
}
static uint32_t crc_padded (const uint8_t *d, size_t n, uint32_t crc)
{
  size_t a = n & ~(size_t) 3;
  crc = wlan_link_crc32_update (crc, d, a);
  if (a != n) { uint8_t p[4] = {0, 0, 0, 0}; memcpy (p, d + a, n - a); crc = wlan_link_crc32_update (crc, p, 4); }
  return crc;
}
static std::string cname (const uint8_t *p) { char b[49]; memcpy (b, p, 48); b[48] = 0; return std::string (b); }

void Mock::init (uint64_t seed, double fp)
{
  rng.s = seed * 0x9E3779B97F4A7C15ull + 88172645463325252ull;
  for (int i = 0; i < 8; ++i) rng.next ();
  fault_p = fp;
  unsigned n = rng.below (30);
  for (unsigned i = 0; i < n; ++i)
    {
      char b[64]; snprintf (b, sizeof b, "260%03u_%06u.lrsx", (unsigned) rng.below (999), (unsigned) rng.below (999999));
      uint32_t sz = rng.chance (0.1) ? rng.below (5) : (rng.chance (0.3) ? 4096u * (1 + rng.below (3)) : rng.below (40000));
      files.push_back ({b, sz});
    }
  if (rng.chance (0.4)) files.push_back ({"log with space.lrsx", rng.below (9000)});
  if (rng.chance (0.4)) files.push_back ({"\xc3\xbc" "bung_\xff.lrsx", rng.below (9000)});
  if (rng.chance (0.5)) files.push_back ({"a_name_that_is_longer_than_forty_seven_chars_xyz.lrsx", rng.below (9000)});
  if (rng.chance (0.3)) files.push_back ({"we\"ird.lrsx", rng.below (9000)});
  if (rng.chance (0.2)) files.push_back ({"ctl\x01name.lrsx", rng.below (9000)});
  dl_torture = rng.chance (0.2);
  if (dl_torture) for (auto &f : files) if (rng.chance (0.5)) f.size = 20000 + rng.below (60000);
  if (rng.chance (0.3))
    { // JSON-Listenlaenge gezielt auf 1023/1024/1025 Byte bringen (Grenze des Stromstarts im Web-Server)
      auto dig = [] (uint32_t v) { unsigned d = 1; while (v >= 10) { v /= 10; ++d; } return d; };
      unsigned T = 1023 + rng.below (3); std::vector<MockFile> cr; unsigned cum = 1; bool ok = false;
      for (unsigned idx = 0; idx < 40 && ! ok; ++idx)
        {
          uint32_t sz = rng.chance (0.3) ? rng.below (10) : rng.below (900000); uint32_t d = 0x5A21 + (idx & 31), t = 0x6000 + idx;
          int fixed = (idx > 0) + 41 + dig (sz) + dig (d) + dig (t); int avail = (int) T - (int) cum - fixed;
          int L;
          if (avail >= 1 && avail <= 47) { L = avail; ok = true; }
          else if (avail > 47) { int fn = 1 + 41 + 6 + 5 + 5; L = std::min (47, avail - fn - 1); if (L < 1) break; }
          else break;
          std::string nm = "f" + std::to_string (idx) + "_"; while ((int) nm.size () < L) nm += 'a'; nm.resize (L);
          cr.push_back ({nm, sz}); cum += fixed + L;
        }
      if (ok) { files = cr; if (rng.chance (0.7)) files.push_back ({"tail.lrsx", 5}); }
    }
  n = rng.below (6);
  for (unsigned i = 0; i < n; ++i) { char b[32]; snprintf (b, sizeof b, "ROOT%02u.TXT", i); rootfiles.push_back ({b, rng.below (9000)}); }
  logging_active = rng.chance (0.3); airborne = rng.chance (0.1); sd_present = ! rng.chance (0.08);
  can_supported = ! rng.chance (0.2); mic_supported = ! rng.chance (0.2);
  stage = 0; ready_wait = rng.below (3);
}

bool Mock::ready ()
{
  if (stage != 0 && (g_clock_us - stage_since_us) > 5000000ull) { stage = 0; req.clear (); ready_wait = 0; }
  if (ready_wait < 0) return false;
  if (ready_wait > 0) { --ready_wait; return false; }
  return true;
}

void Mock::cs_change (bool asserted)
{
  cs = asserted;
  if (asserted) return;
  if (stage == 0 && req.size () >= 16) process_header ();
  else if (stage == 1 && req.size () >= 16 + cur_len + (cur_trailer ? 4 : 0)) { build_response (); }
  else if (stage == 2) { stage = 0; stage_since_us = g_clock_us; req.clear (); ready_wait = rng.below (3); }
}

bool Mock::spi (const uint8_t *tx, uint8_t *rx, size_t len)
{
  ++spi_calls;
  if (spi_err_at >= 0 && spi_calls > spi_err_at) { spi_err_at = -1; return false; }
  if (stage == 2)
    {
      for (size_t i = 0; i < len; ++i) rx[i] = resp_pos < resp.size () ? resp[resp_pos++] : 0;
      return true;
    }
  if (tx) req.insert (req.end (), tx, tx + len);
  return true;
}

static std::vector<uint8_t> frame (uint8_t type, uint32_t seq, const std::vector<uint8_t> &payload)
{
  std::vector<uint8_t> h (16, 0);
  h[0] = type; h[4] = (uint8_t) seq; h[5] = (uint8_t) (seq >> 8); h[6] = (uint8_t) (seq >> 16); h[7] = (uint8_t) (seq >> 24);
  uint32_t l = (uint32_t) payload.size ();
  for (int i = 0; i < 4; ++i) h[8 + i] = (uint8_t) (l >> (8 * i));
  uint16_t c = wlan_link_crc16_ccitt (h.data (), 12); h[12] = (uint8_t) c; h[13] = (uint8_t) (c >> 8);
  h.insert (h.end (), payload.begin (), payload.end ());
  return h;
}
static void add_trailer (std::vector<uint8_t> &f, uint32_t crc) { le32 (f, crc); }

void Mock::process_header ()
{
  const uint8_t *h = req.data ();
  stage_since_us = g_clock_us;
  fault = 0; spi_err_at = -1;
  if (rng.chance (fault_p)) fault = 1 + (int) rng.below (14);
  cur_type = h[0]; cur_seq = rd32 (h + 4); cur_len = rd32 (h + 8);
  uint16_t hc = (uint16_t) (h[12] | (h[13] << 8));
  if (cur_type == WLAN_FRAME_DOWNLOAD_CHUNK_REQUEST && rng.chance (fault_p)) fault = 13 + (int) rng.below (2);
  if (cur_type == WLAN_FRAME_DOWNLOAD_CHUNK_REQUEST && dl_torture && rng.chance (0.3)) fault = 4;
  cur_trailer = (cur_type == WLAN_FRAME_UPLOAD_CHUNK || cur_type == WLAN_FRAME_CAN_EXCHANGE);
  bool bad = (wlan_link_crc16_ccitt (h, 12) != hc);
  if (fault == 11) bad = true;
  if (fault == 8) spi_err_at = spi_calls + (int) rng.below (5);
  if (bad)
    {
      std::vector<uint8_t> p; le32 (p, cur_seq); p.push_back (WLAN_NACK_HEADER_CRC);
      resp = frame (WLAN_FRAME_NACK, cur_seq, p); add_trailer (resp, crc_padded (p.data (), p.size (), 0xFFFFFFFFu));
      resp_pos = 0; stage = 2; ready_wait = rng.below (3); stage_since_us = g_clock_us; return;
    }
  if ((cur_len > 0 || cur_trailer) && cur_len <= 0x2000)
    {
      stage = 1; ready_wait = (fault == 9) ? -1 : (int) rng.below (3); return;
    }
  build_response ();
}

void Mock::build_response ()
{
  const uint8_t *pl = req.data () + 16;
  std::vector<uint8_t> p; uint8_t type = WLAN_FRAME_ACK; uint32_t seq = cur_seq;
  bool chunk_trailer = false; uint32_t chunk_crc = 0;
  auto nack = [&] (uint8_t reason) { p.clear (); le32 (p, cur_seq); p.push_back (reason); type = WLAN_FRAME_NACK; };
  auto ack = [&] () { p.clear (); le32 (p, cur_seq); type = WLAN_FRAME_ACK; };
  bool trailer_bad = false;
  if (cur_trailer && req.size () >= 16 + cur_len + 4)
    {
      uint32_t got = rd32 (req.data () + 16 + cur_len);
      if (crc_padded (pl, cur_len, 0xFFFFFFFFu) != got) trailer_bad = true;
    }
  std::vector<MockFile> &dir = files;
  switch (cur_type)
    {
    case WLAN_FRAME_STATUS_REQUEST:
      type = WLAN_FRAME_DATA; p.push_back (sd_present); le64 (p, sd_present && ! logging_active ? 3000000000ull : 0); le64 (p, sd_present && ! logging_active ? 8000000000ull : 0);
      p.push_back (airborne); p.push_back (logging_active); p.push_back (paused); le32 (p, 0x00070600u);
      { char t[32] = {0}; snprintf (t, sizeof t, "0.7.6-%u-gabc1234", (unsigned) rng.below (500)); p.insert (p.end (), t, t + 32); }
      p.push_back (26); p.push_back (1 + rng.below (12)); p.push_back (1 + rng.below (28)); p.push_back (rng.below (24)); p.push_back (rng.below (60)); p.push_back (rng.below (60));
      if (! rng.chance (0.15)) p.push_back (sd_full);
      break;
    case WLAN_FRAME_ROOT_LIST_REQUEST: dir = rootfiles; /* fallthrough */
    case WLAN_FRAME_LIST_REQUEST:
      if (cur_len != 4) { nack (WLAN_NACK_BAD_REQUEST); break; }
      if (! sd_present) { nack (WLAN_NACK_NO_SD_CARD); break; }
      if (logging_active) { nack (WLAN_NACK_LOGGING_ACTIVE); break; }
      {
        uint32_t idx = rd32 (pl); type = WLAN_FRAME_DATA;
        bool has = idx < dir.size (); p.push_back (has); p.push_back (0); p.push_back (0); p.push_back (0);
        le32 (p, has ? dir[idx].size : 0); le16 (p, has ? 0x5A21 + (idx & 31) : 0); le16 (p, has ? 0x6000 + idx : 0);
        char nm[48] = {0}; if (has) strncpy (nm, dir[idx].name.c_str (), 47); p.insert (p.end (), nm, nm + 48);
      }
      break;
    case WLAN_FRAME_ROOT_DOWNLOAD_BEGIN: dir = rootfiles; /* fallthrough */
    case WLAN_FRAME_DOWNLOAD_BEGIN:
      if (cur_len != 48) { nack (WLAN_NACK_BAD_REQUEST); break; }
      if (! sd_present) { nack (WLAN_NACK_NO_SD_CARD); break; }
      if (logging_active) { nack (WLAN_NACK_LOGGING_ACTIVE); break; }
      { std::string n = cname (pl); bool f = false; for (auto &e : dir) if (e.name.substr (0, 47) == n) { dl_name = e.name; dl_size = e.size; f = true; }
        if (! f) { nack (WLAN_NACK_FILE_NOT_FOUND); break; }
        dl_open = true; dl_expected = 0; type = WLAN_FRAME_DATA; le32 (p, rng.chance (fault_p) ? dl_size + 1 + rng.below (9000) : dl_size); }
      break;
    case WLAN_FRAME_DOWNLOAD_CHUNK_REQUEST:
      if (! dl_open) { nack (WLAN_NACK_INTERNAL_ERROR); break; }
      { uint32_t idx = rd32 (pl);
        if (idx != dl_expected) { nack (WLAN_NACK_OUT_OF_SEQUENCE); break; }
        uint64_t off = (uint64_t) idx * 4096; uint32_t valid = off >= dl_size ? 0 : (uint32_t) std::min<uint64_t> (4096, dl_size - off);
        if (fault == 14) valid = 4097 + rng.below (4);
        type = WLAN_FRAME_DATA; le32 (p, fault == 13 ? idx + 1 : idx); le32 (p, valid);
        std::vector<uint8_t> d (valid); for (uint32_t i = 0; i < valid; ++i) d[i] = (uint8_t) mock_file_byte (dl_name, (uint32_t) off + i);
        p.insert (p.end (), d.begin (), d.end ()); chunk_trailer = true; chunk_crc = crc_padded (d.data (), d.size (), 0xFFFFFFFFu);
        ++dl_expected; }
      break;
    case WLAN_FRAME_DOWNLOAD_END: dl_open = false; ack (); break;
    case WLAN_FRAME_ROOT_DELETE_REQUEST: dir = rootfiles; /* fallthrough */
    case WLAN_FRAME_DELETE_REQUEST:
      if (cur_len != 48) { nack (WLAN_NACK_BAD_REQUEST); break; }
      if (logging_active) { nack (WLAN_NACK_LOGGING_ACTIVE); break; }
      { std::string n = cname (pl); bool f = false; for (size_t i = 0; i < dir.size (); ++i) if (dir[i].name.substr (0, 47) == n) { f = true; (cur_type == WLAN_FRAME_DELETE_REQUEST ? files : rootfiles).erase ((cur_type == WLAN_FRAME_DELETE_REQUEST ? files : rootfiles).begin () + i); break; }
        if (f) ack (); else nack (n.empty () ? WLAN_NACK_BAD_FILENAME : WLAN_NACK_FILE_NOT_FOUND); }
      break;
    case WLAN_FRAME_FORMAT_REQUEST:
      if (cur_len != 4 || rd32 (pl) != WLAN_LINK_FORMAT_CONFIRMATION_TOKEN) { nack (WLAN_NACK_BAD_FORMAT_TOKEN); break; }
      if (logging_active) { nack (WLAN_NACK_LOGGING_ACTIVE); break; }
      files.clear (); ack (); break;
    case WLAN_FRAME_STOP_LOGGING_REQUEST: logging_active = false; paused = true; ack (); break;
    case WLAN_FRAME_START_LOGGING_REQUEST: logging_active = true; paused = false; ack (); break;
    case WLAN_FRAME_MICROPHONE_REQUEST:
      if (! mic_supported) { nack (WLAN_NACK_NOT_IMPLEMENTED); break; }
      type = WLAN_FRAME_DATA; p.push_back (rng.below (2)); p.push_back (rng.below (5)); p.push_back (0); p.push_back (0);
      le32 (p, rng.below (100000)); le32 (p, rng.below (80)); le32 (p, rng.below (3) | (rng.below (9) << 16));
      for (int i = 0; i < 3 + 21; ++i) { float f = -((float) rng.below (900)) / 10.0f; uint8_t b[4]; memcpy (b, &f, 4); p.insert (p.end (), b, b + 4); }
      break;
    case WLAN_FRAME_CAN_EXCHANGE:
      if (! can_supported) { nack (WLAN_NACK_NOT_IMPLEMENTED); break; }
      if (fault == 12 && crc_nack_left == 0) crc_nack_left = 1 + (int) rng.below (4);
      if (crc_nack_left > 0) { --crc_nack_left; nack (WLAN_NACK_PAYLOAD_CRC); break; }
      if (trailer_bad) { nack (WLAN_NACK_PAYLOAD_CRC); break; }
      if (cur_len < 4 || cur_len != 4 + 20u * (uint32_t) (pl[0] | (pl[1] << 8))) { nack (WLAN_NACK_BAD_REQUEST); break; }
      { unsigned n = rng.below (6) == 0 ? rng.below (129) : (rng.below (5) == 0 ? 100 + rng.below (29) : rng.below (4)); le16 (p, (uint16_t) n); { static const uint8_t sts[] = {0, 0, 0, 1, 4, 5, 8, 0x10, 0x20, 0x0D}; p.push_back (rng.below (4) == 0 ? sts[rng.below (sizeof sts)] : 0); } p.push_back (0);
        le32 (p, rng.below (3)); { unsigned sent_n = pl[0] | (pl[1] << 8); le16 (p, sent_n); le16 (p, rng.below (sent_n + 3)); }
        for (unsigned i = 0; i < n; ++i) { le32 (p, rng.next ()); le32 (p, rng.below (0x900)); p.push_back (rng.below (9)); p.push_back (rng.below (2)); p.push_back (0); p.push_back (0); for (int k = 0; k < 8; ++k) p.push_back (rng.below (256)); }
        type = WLAN_FRAME_DATA; }
      break;
    case WLAN_FRAME_UPLOAD_BEGIN:
      if (cur_len != 52) { nack (WLAN_NACK_BAD_REQUEST); break; }
      if (logging_active) { nack (WLAN_NACK_LOGGING_ACTIVE); break; }
      if (cname (pl + 4).empty ()) { nack (WLAN_NACK_BAD_FILENAME); break; }
      up_open = true; up_expected = 0; up_crc = 0xFFFFFFFFu; ack (); break;
    case WLAN_FRAME_UPLOAD_CHUNK:
      if (trailer_bad) { nack (WLAN_NACK_PAYLOAD_CRC); break; }
      if (! up_open || cur_seq != up_expected) { nack (WLAN_NACK_OUT_OF_SEQUENCE); break; }
      if (rng.chance (0.02)) { nack (WLAN_NACK_SD_CARD_FULL); break; }
      up_crc = crc_padded (pl, cur_len, up_crc); ++up_expected; ack (); break;
    case WLAN_FRAME_UPLOAD_END:
      if (! up_open) { nack (WLAN_NACK_OUT_OF_SEQUENCE); break; }
      up_open = false;
      if (cur_len == 4 && rd32 (pl) == up_crc) ack (); else nack (WLAN_NACK_PAYLOAD_CRC);
      break;
    case WLAN_FRAME_UPLOAD_ABORT: up_open = false; ack (); break;
    default: nack (WLAN_NACK_NOT_IMPLEMENTED); break;
    }
  if (fault == 7) nack ((uint8_t) (1 + rng.below (16)));
  if (fault == 5) seq = cur_seq + 1 + rng.below (3);
  std::vector<uint8_t> f = frame (type, seq, p);
  if (fault == 6) { uint32_t big = rng.chance (0.3) ? 0xFFFFFFFCu + rng.below (4) : 5000 + rng.below (9000); for (int i = 0; i < 4; ++i) f[8 + i] = (uint8_t) (big >> (8 * i)); uint16_t c = wlan_link_crc16_ccitt (f.data (), 12); f[12] = (uint8_t) c; f[13] = (uint8_t) (c >> 8); }
  add_trailer (f, chunk_trailer ? chunk_crc : crc_padded (p.data (), p.size (), 0xFFFFFFFFu));
  if (fault == 2) f[rng.below (16)] ^= (uint8_t) (1u << rng.below (8));
  if (fault == 3 && f.size () > 16 + 4) f[16 + rng.below ((uint32_t) f.size () - 20)] ^= (uint8_t) (1u << rng.below (8));
  if (fault == 4) f[f.size () - 1 - rng.below (4)] ^= (uint8_t) (1u << rng.below (8));
  if (fault == 10) for (size_t i = 20; i < f.size (); ++i) f[i] = 0;
  resp = f; resp_pos = 0; stage = 2; stage_since_us = g_clock_us;
  ready_wait = (fault == 1) ? -1 : (int) rng.below (4);
  if (cur_type == WLAN_FRAME_FORMAT_REQUEST && fault == 0) ready_wait = 200;
}
