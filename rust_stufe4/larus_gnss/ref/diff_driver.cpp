// Vergleichstreiber: fuettert das ORIGINALE Drivers/Custom/GNSS.cpp mit Zufalls- und Handrahmen und schreibt je Fall
// Eingabe und Ergebnis in eine Datei, die tests/diff.rs gegen den Rust-Code prueft. Start: ref/run_diff.sh
// Satz: u8 Art (1..4 = GNSS_configration_t, 16 = zweiter Empfaenger) | 72 Koordinaten vorher | 172 Puffer |
//       72 Koordinaten nachher | u8 Ergebnis | u8 neue Daten | u64 FAT_time | u32 Ereignis (0 = keines)
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "FreeRTOS_wrapper.h"
#include "GNSS.h"
#include "GNSS_driver.h"

uint32_t system_state;
static uint32_t logged;
void signal_logger_event (uint32_t e) { logged = e; }
D_GNSS_coordinates_t coordinates;
GNSS_type GNSS (coordinates);

static_assert (sizeof (D_GNSS_coordinates_t) == 72, "layout");
static_assert (sizeof (uBlox_pvt) == 92 && sizeof (uBlox_relpos_NED) == 64 && sizeof (uBlox_DAHEADING) == 60, "frames");

static uint64_t x = 0x243f6a8885a308d3ull;
static uint64_t rnd (void) { x ^= x << 13; x ^= x >> 7; x ^= x << 17; return x; }
static unsigned below (unsigned n) { return rnd () % n; }

static int32_t value (void)
{
  static const int32_t edge[] = { 0, 1, -1, INT32_MAX, INT32_MIN, 16777216, 16777217, -16777217, 9000000, 36000000,
				  3276700, 3276800, -3276900, 127, -128 };
  switch (below (5))
    {
    case 0: return edge[below (sizeof edge / sizeof *edge)];
    case 1: return (int32_t) below (2001) - 1000;
    case 2: return (int32_t) below (4000001) - 2000000;
    default: return (int32_t) rnd ();
    }
}

static unsigned frame (uint8_t *f, uint8_t id, unsigned length)
{
  uint8_t head[6] = { 0xb5, 0x62, 0x01, id, (uint8_t) length, 0 };
  memcpy (f, head, 6);
  uint8_t *p = f + 6;
  for (unsigned i = 0; i < length; i += 4)
    {
      uint32_t v = value ();
      memcpy (p + i, &v, 4);
    }
  if (id == 0x07)
    {
      if (below (4)) p[20] = 3; else p[20] = below (6);
      if (below (4)) p[21] |= 1;
    }
  else if (id == 0x3c)
    {
      if (below (2))
	{
	  uint32_t flags = (below (2) ? 0x137 : 0x337) ^ (below (3) ? 0 : 1u << below (10));
	  memcpy (p + 60, &flags, 4);
	}
    }
  uint8_t fault = below (24);
  if (fault == 0) f[4] = below (256); // wrong length, checksum still right
  if (fault == 1) f[5] = 1 + below (255);
  uint8_t a = 0, b = 0;
  for (unsigned i = 2; i < length + 6; ++i)
    {
      a += f[i];
      b += a;
    }
  f[length + 6] = a;
  f[length + 7] = b;
  if (fault == 2) f[below (length + 8)] ^= 1 << below (8);
  if (fault == 3) f[below (4)] ^= 1 << below (8);
  if (fault == 4) f[length + 6 + below (2)] += 1;
  return length + 8;
}

static uint32_t buffer[43]; // aligned like USART_3_RX_buffer

int main (int argc, char **argv)
{
  FILE *out = fopen (argv[1], "wb");
  unsigned cases = argc > 2 ? atoi (argv[2]) : 200000;
  if (! out)
    return 1;
  for (unsigned n = 0; n < cases; ++n)
    {
      uint8_t kind = (const uint8_t[]) { 1, 2, 3, 4, 16 }[n % 5];
      uint8_t *data = (uint8_t *) buffer;
      for (unsigned i = 0; i < sizeof buffer; ++i)
	data[i] = rnd ();
      uint8_t before[72];
      for (unsigned i = 0; i < 72; ++i)
	before[i] = rnd ();

      bool heading_first = below (2);
      uint8_t id = kind == 4 ? 0x45 : 0x3c;
      unsigned length = kind == 4 ? 60 : 64;
      if (kind == 16)
	frame (data, 0x3c, 64);
      else if (kind == 1 || kind == 3)
	frame (data, 0x07, 92);
      else if (heading_first)
	{
	  unsigned o = frame (data, id, length);
	  frame (data + o, 0x07, 92);
	}
      else
	{
	  unsigned o = frame (data, 0x07, 92);
	  frame (data + o, id, length);
	}
      if (below (50) == 0) // shifted reception
	{
	  unsigned shift = 1 + below (16);
	  memmove (data, data + shift, sizeof buffer - shift);
	}

      memcpy (&coordinates, before, 72);
      FAT_time = 0x5555555555555555ull;
      logged = 0;
      (void) GNSS_new_data_ready.test_and_reset ();
      GNSS_Result result;
      uint8_t ready = 0;
      if (kind == 16)
	result = GNSS.update_delta_F9x (data);
      else
	{
	  GNSS_configration_t gnss = (GNSS_configration_t) kind;
	  result = (kind == 1 || kind == 3) ? GNSS.update (data) : GNSS.update_combined (data, gnss);
	  bool by_parser = GNSS_new_data_ready.test_and_reset (); // report_dead_GNSS()
	  ready = GNSS_PVT_data_updated (result, gnss, data);
	  if (by_parser && ! ready)
	    {
	      fprintf (stderr, "case %u: data ready set although PVT not updated\n", n);
	      return 2;
	    }
	}
      uint8_t res = result;
      uint64_t fat = FAT_time;
      fwrite (&kind, 1, 1, out);
      fwrite (before, 72, 1, out);
      fwrite (data, 172, 1, out);
      fwrite (&coordinates, 72, 1, out);
      fwrite (&res, 1, 1, out);
      fwrite (&ready, 1, 1, out);
      fwrite (&fat, 8, 1, out);
      fwrite (&logged, 4, 1, out);
    }
  fclose (out);
  return 0;
}
