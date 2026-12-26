// Referenz fuer larus_mic: ORIGINAL microphone_analysis.cpp auf dem PC.
// Ausgabe: "K ..." Filter-Koeffizienten, je Fall "F art p amp n neustart", darunter je Datensatz "R" mit 27 Worten (hex).
// Die Eingabe-Erzeugung ist rein ganzzahlig und steht gleich in larus_mic/src/tests.rs.
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#define private public // nur fuer die Koeffizienten
#include "microphone_analysis.h"
#undef private

// Argumente der log10f-Aufrufe (-Wl,--wrap=log10f): die PC-libm rundet anders als die libm der Firmware
static float args[64];
static unsigned arg_count;
extern "C" float __real_log10f (float);
extern "C" float __wrap_log10f (float x)
{
  if (arg_count < 64)
    args[arg_count++] = x;
  return __real_log10f (x);
}

static uint32_t phase, rng;

static int32_t sine (uint32_t step, int32_t amp)
{
  int64_t x = (int32_t) phase;
  phase += step;
  int64_t y = (x * ((int64_t) 0x80000000LL - (x < 0 ? -x : x))) >> 29;
  if (y > INT32_MAX)
    y = INT32_MAX;
  return (int32_t) ((uint32_t) ((y * amp) >> 16) & 0xffffff00u);
}

static int32_t noise (unsigned shift)
{
  rng ^= rng << 13;
  rng ^= rng >> 17;
  rng ^= rng << 5;
  return (int32_t) ((uint32_t) (((int32_t) rng) >> shift) & 0xffffff00u);
}

// art: 0 Konstante p, 1 Sinus p Hz, 2 Rechteck Vollausschlag Periode p, 3 Rauschen um p Bit kleiner,
//      4 Sinus mit haengender Leitung in der Mitte, 5 Gleitton ab p Hz mit Rauschen
static int32_t input (int art, int32_t p, int32_t amp, uint32_t i)
{
  uint32_t step = (uint32_t) (((uint64_t) p << 32) / 8000);
  switch (art)
    {
    case 0: return p;
    case 1: return sine (step, amp);
    case 2: return (i / (p / 2)) & 1 ? INT32_MIN : INT32_MAX;
    case 3: return noise (p);
    case 4:
      {
	int32_t v = sine (step, amp);
	return (i >= 7000 && i < 12000) ? 0x00123400 : v;
      }
    default:
      return sine (step + i * 100000u, amp) + noise (12);
    }
}

static void word (float f)
{
  uint32_t u;
  memcpy (&u, &f, 4);
  printf (" %08x", u);
}

static void biquad (const mic_biquad_t &b)
{
  word (b.b0); word (b.b1); word (b.b2); word (b.a1); word (b.a2);
}

static void run (int art, int32_t p, int32_t amp, uint32_t n, uint32_t restart)
{
  microphone_analysis_t a;
  phase = 0;
  rng = 2463534242u;
  printf ("F %d %d %d %u %u\n", art, p, amp, n, restart);
  for (uint32_t i = 0; i < n; ++i)
    {
      if (restart && i == restart)
	a.reset ();
      arg_count = 0;
      if (a.update (input (art, p, amp, i)))
	{
	  uint32_t w[27];
	  static_assert (sizeof(microphone_record_t) == sizeof(w), "record size");
	  memcpy (w, &a.get_record (), sizeof(w));
	  printf ("R");
	  for (unsigned k = 0; k < 27; ++k)
	    printf (" %x", w[k]);
	  printf ("\nL"); // Reihenfolge wie Worte 3..26
	  for (unsigned k = 0; k < arg_count; ++k)
	    word (args[k]);
	  printf ("\n");
	}
    }
}

int main (void)
{
  static microphone_analysis_t a;
  printf ("K");
  for (unsigned i = 0; i < 2; ++i)
    biquad (a.ENL_stage[i]);
  for (unsigned o = 0; o < MIC_OCTAVES - 1; ++o)
    for (unsigned m = 0; m < MIC_DECIMATOR_SECTIONS; ++m)
      biquad (a.decimator[o][m]);
  for (unsigned i = 0; i < MIC_BANDS; ++i)
    {
      for (unsigned k = 0; k < MIC_BAND_SECTIONS; ++k)
	word (a.band[i].a1[k]);
      for (unsigned k = 0; k < MIC_BAND_SECTIONS; ++k)
	word (a.band[i].a2[k]);
      word (a.band[i].gain_squared);
    }
  printf ("\n");

  const uint32_t R4 = 4000 + 4 * 2000;
  run (0, 0, 0, R4, 0); // kein Mikrofon: lauter Nullen
  run (0, 0x12345600, 0, R4, 0); // haengende Leitung
  const int32_t tones[] = { 25, 40, 100, 150, 200, 630, 1000, 2000, 2500, 3900 };
  for (unsigned i = 0; i < sizeof(tones) / sizeof(tones[0]); ++i)
    run (1, tones[i], 3277, R4, 0); // -26 dBFS
  run (1, 150, 65536, R4 + 8000, 0); // Vollausschlag: ENL an der Grenze 999
  run (1, 1000, 65536, R4, 0);
  run (1, 150, 1, R4, 0); // fast nichts
  run (2, 54, 0, R4, 0); // uebersteuertes Rechteck
  run (2, 2, 0, R4, 0); // Vollausschlag bei fs/2
  run (3, 0, 0, R4 + 8000, 0); // Rauschen voll
  run (3, 14, 0, R4, 0); // Rauschen leise
  run (3, 23, 0, R4, 0); // nur das letzte Bit des Mikrofons
  run (4, 150, 6000, 4000 + 10 * 2000, 0); // Leitung haengt und kommt wieder
  run (1, 200, 20000, 4000 + 10 * 2000, 9300); // Neubeginn nach einer Luecke
  run (5, 20, 8000, 4000 + 16 * 2000, 0); // Gleitton
  return 0;
}
