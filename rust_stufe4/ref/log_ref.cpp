// Aufruf: log_ref AUSGABE FIRMWARE-KENNUNG
// Referenz: ORIGINAL flexible_log_file_t::append_record (Host) erzeugt dieselbe Satzfolge wie fw4/src/sdlog.rs::selftest
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <vector>
#include "flexible_log_file.h"
#include "GNSS.h"
#define GNSS_WORDS (sizeof(GNSS_coordinates_t) / sizeof(uint32_t))
static_assert(sizeof(D_GNSS_coordinates_t) == 18 * 4, "D_GNSS_DATA: 18 Worte in fw4");
static FILE *out;
bool write_block(uint32_t *begin, uint32_t size_words) { fwrite(begin, 4, size_words, out); return true; }
struct F : flexible_log_file_t {
  uint32_t buf[4];
  F() : flexible_log_file_t(buf, 4) {}
  bool open(char *) { return true; }
  bool close() { return true; }
};
static uint32_t w(uint32_t c, uint32_t k) { return c * 0x9E3779B1u ^ k * 0x85EBCA6Bu ^ 0x1234; }
int main(int argc, char **argv) {
  if (argc < 3 || strlen(argv[2]) > 31) return 2;
  out = fopen(argv[1], "wb"); F f;
  uint32_t one = 1; f.append_record(FILE_FORMAT_VERSION, &one, 1);
  uint8_t desc[80]; memset(desc, 0, sizeof desc);
  strcpy((char *)desc, argv[2]);
  uint32_t uid[4] = {0x11111111, 0x22222222, 0x33333333, 0x44444444};
  memcpy(desc + 32, uid, 16);
  for (int i = 0; i < 32; i++) desc[48 + i] = (uint8_t)(i * 7 + 1);
  f.append_record(LARUS_DESCRIPTION, (uint32_t *)desc, 20);
  uint32_t ee[8]; for (int i = 0; i < 8; i++) ee[i] = w(0, i);
  f.append_record(EEPROM_FILE, ee, 8);
  uint32_t st = 0x299; f.append_record(SENSOR_STATUS, &st, 1);
  for (uint32_t c = 1; c <= 60; c++) {
    uint32_t b[13]; for (int k = 0; k < 13; k++) b[k] = w(c, k);
    f.append_record(BASIC_SENSOR_DATA, b, 13);
    if (c % 10 == 0) { uint32_t g[GNSS_WORDS]; for (unsigned k = 0; k < GNSS_WORDS; k++) g[k] = w(c, 100 + k); f.append_record(GNSS_DATA, g, GNSS_WORDS); }
    if (c % 20 == 0) { uint32_t g[18]; for (int k = 0; k < 18; k++) g[k] = w(c, 200 + k); f.append_record(D_GNSS_DATA, g, 18); }
    if (c % 25 == 0) { uint32_t e = w(c, 300); f.append_record(FLIGHT_EVENT, &e, 1); }
    if (c == 30) { uint32_t big[300]; for (int k = 0; k < 300; k++) big[k] = w(c, 400 + k); f.append_record(FLASH_DUMP_SECTION, big, 300); }
    if (c == 40) { uint32_t s2 = 0x219; f.append_record(SENSOR_STATUS, &s2, 1); }
  }
  fclose(out);
}
