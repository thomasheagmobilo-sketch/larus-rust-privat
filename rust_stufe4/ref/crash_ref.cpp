// Aufruf: crash_ref AUSGABE FIRMWARE-KENNUNG
// Referenz fuer den Absturzbericht: Textaufbau wie write_pending_crash_report/report_header (uSD_helpers.cpp) mit den ORIGINAL ascii_support-Funktionen
#include <stdio.h>
#include <string.h>
#include "ascii_support.h"
static void line(char *&n, const char *label, uint32_t v) { append_string(n, (char *)label); utox(n, v); newline(n); }
int main(int argc, char **argv) {
  if (argc < 3) return 2;
  char buf[1024]; char *next = buf;
  append_string(next, (char *)"Firmware: "); append_string(next, argv[2]); newline(next);
  append_string(next, (char *)"Time:     "); append_string(next, (char *)"GNSS"); newline(next);
  append_string(next, (char *)"Hardware: "); utox(next, 0xA1B2C3D4, 8); newline(next);
  append_string(next, (char *)"src/storage.rs"); append_string(next, (char *)" Line: "); next = my_itoa(next, 42); newline(next);
  append_string(next, (char *)"Task:     "); append_string(next, (char *)"main"); newline(next);
  line(next, "IPSR:     ", 3); line(next, "PC:       ", 0x08002468); line(next, "LR:       ", 0x08001235);
  line(next, "BusFA:    ", 0xE0000000); line(next, "MemA:     ", 0x20001234); line(next, "MemFS:    ", 0x82);
  line(next, "FPU_S:    ", 0); line(next, "UsgFS:    ", 0x0001); line(next, "HardFS:   ", 0x40000000);
  FILE *f = fopen(argv[1], "wb"); fwrite(buf, 1, next - buf, f); fclose(f);
}
