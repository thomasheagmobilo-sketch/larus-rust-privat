// Fuettert die echte NMEA_listener.cpp (dazu my_atof und NMEA_checksum) mit Hand- und Zufallseingaben
// Zeilen: "I <hex>" Bytes, "O <id> <dlc> <hex>" Rahmen nach dem letzten Byte, "T" Empfang ohne Byte,
//         "A <hex> <bits>" my_atof, "C <hex> <0|1>" NMEA_checksum
#include <stdio.h>
#include <string.h>
#include <string>
#include "generic_CAN_driver.h"
#include "ascii_support.h"
#include "NMEA_format.h"

void NMEA_listener_task_runnable (void *);

static uint64_t seed = 999;
static uint32_t rnd (uint32_t n)
{
  seed = seed * 6364136223846793005ull + 1442695040888963407ull;
  return (uint32_t) (seed >> 33) % n;
}

static void hex (const std::string &s)
{
  if (s.empty ()) printf ("-");
  for (unsigned char c : s) printf ("%02x", c);
}

static std::string sentence (const std::string &body)
{
  unsigned sum = 0;
  for (unsigned char c : body) sum ^= c;
  char tail[8];
  snprintf (tail, sizeof(tail), "*%02X\r\n", sum);
  return "$" + body + tail;
}

static std::string number (void)
{
  static const char *special[] = { "", "-", ".", "+.5", "-0", "0e99", "1e999", "-1e999", "1e-999", "1e38", "1e39", "1e-38", "1e-45",
      "3.4028235e38", "3.4028236e38", "870", "1100", "869.99999", "1100.0001", "1013.25", "50", "51", "-5", " 1", "abc", "nan", "inf" };
  std::string s;
  if (! rnd (3)) return special[rnd (sizeof(special) / sizeof(char *))];
  if (! rnd (3)) s += rnd (2) ? "-" : "+";
  for (unsigned k = rnd (5); k; --k) s += (char) ('0' + rnd (10));
  if (rnd (2)) { s += "."; for (unsigned k = rnd (10); k; --k) s += (char) ('0' + rnd (10)); }
  if (! rnd (5)) { s += rnd (2) ? "e" : "E"; if (rnd (2)) s += rnd (2) ? "-" : "+"; for (unsigned k = rnd (4); k; --k) s += (char) ('0' + rnd (10)); }
  return s;
}

static std::string piece_soup (void)
{
  static const char *pieces[] = { "$", "*", "PLARS,H,", "MC,", "BAL,", "BUGS,", "QNH,", "CIR,", "g,s0", "g,s1", "e", "-", ".", "9",
      "0", "1", ",", "\r\n", "A", "F" };
  std::string s;
  for (unsigned k = rnd (16); k; --k)
    {
      unsigned n = rnd (22);
      if (n < 20) s += pieces[n]; else s += (char) (n == 20 ? 0 : 0xff);
    }
  return s;
}

static std::string make_input (void)
{
  static const char *heads[] = { "PLARS,H,MC,", "PLARS,H,BAL,", "PLARS,H,BUGS,", "PLARS,H,QNH,", "PLARS,H,CIR,", "g,s", "PLARS,H,XX,",
      "GPGGA,", "" };
  std::string body = heads[rnd (sizeof(heads) / sizeof(char *))];
  if (body == "PLARS,H,CIR," || body == "g,s") body += (char) ('0' + rnd (3)); else body += number ();
  if (! rnd (10)) body += piece_soup ();
  if (! rnd (20)) body += std::string (rnd (40), '0');
  std::string s = sentence (body);
  switch (rnd (20))
    {
    case 0: s.resize (rnd (s.size ())); break; // abgeschnitten
    case 1: s[rnd (s.size ())] = (char) rnd (256); break;
    case 2: s.insert (rnd (s.size ()), 1, "*$\0"[rnd (3)]); break;
    case 3: s = piece_soup (); break;
    case 4: for (auto &c : s) c = tolower (c); break;
    default: break;
    }
  return s;
}

static std::string stream, pending;
static size_t position;
static unsigned sentences;
struct done {};

static void flush (void)
{
  if (pending.empty ()) return;
  printf ("I "); hex (pending); printf ("\n");
  pending.clear ();
}

bool UART1_Receive (uint8_t *byte, uint32_t)
{
  if (position >= stream.size ())
    {
      if (sentences++ == 100000) { flush (); throw done (); }
      stream = make_input ();
      position = 0;
      if (! rnd (100)) { flush (); printf ("T\n"); return false; }
      if (stream.empty ()) stream = "\n";
    }
  *byte = (uint8_t) stream[position++];
  pending += (char) *byte;
  return true;
}

bool CAN_enqueue (const CANpacket &p, uint32_t)
{
  flush ();
  printf ("O %u %u ", p.id, p.dlc);
  for (int i = 0; i < 8; ++i) printf ("%02x", p.data_b[i]);
  printf ("\n");
  return true;
}

int main (void)
{
  for (unsigned n = 0; n < 100000; ++n)
    {
      std::string s = rnd (10) ? number () : piece_soup ();
      float f = my_atof (s.c_str ());
      uint32_t u;
      memcpy (&u, &f, 4);
      printf ("A "); hex (s); printf (" %08x\n", u);
      std::string line = make_input ();
      while (! line.empty () && (line.back () == '\n' || line.back () == '\r') && rnd (8)) line.pop_back ();
      printf ("C "); hex (line); printf (" %d\n", NMEA_checksum (line.c_str ()) ? 1 : 0);
    }
  try { NMEA_listener_task_runnable (0); } catch (done &) {}
  return 0;
}
