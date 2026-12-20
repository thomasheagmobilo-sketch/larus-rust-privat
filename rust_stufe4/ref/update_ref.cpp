// Referenz: ORIGINAL-Pruefroutinen der Firmware fuer das Update-Abbild (Zwischenablage 0x08060000) auf dem Host.
// Aufruf: update_ref DATEI... ; je Datei eine Zeile (gleiches Format wie host update_cmp verify).
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <stddef.h>
#include <vector>

// STM32-CRC-Einheit als Software-Modell (Polynom 0x04C11DB7, Start 0xFFFFFFFF, wortweise)
struct CrcReg { uint32_t crc = 0xffffffff; };
static CrcReg crc_state;
struct DrProxy {
  DrProxy & operator=( uint32_t w) { uint32_t c = crc_state.crc ^ w; for( int i = 0; i < 32; ++i) c = (c & 0x80000000) ? (c << 1) ^ 0x04c11db7 : (c << 1); crc_state.crc = c; return *this; }
  operator uint32_t() const { return crc_state.crc; }
};
struct CrcPeriph { struct CrBits { CrBits & operator=( uint32_t) { crc_state.crc = 0xffffffff; return *this; } } CR; DrProxy DR; };
static CrcPeriph crc_periph;
#define CRC (&crc_periph)
#define CRC_CR_RESET 1
#define __HAL_RCC_CRC_CLK_ENABLE()

#include "hwcrc.inc"
#include "staged_crc.inc"
#include "is_image.inc"

int main( int argc, char ** argv)
{
  std::vector<uint8_t> staged( 0x60000);
  for( int a = 1; a < argc; ++a)
    {
      FILE * f = fopen( argv[a], "rb");
      if( not f) { printf( "%s open failed\n", argv[a]); continue; }
      memset( staged.data(), 0xff, staged.size());
      size_t n = fread( staged.data(), 1, staged.size(), f); fclose( f);
      bool hdr = is_sensor_firmware_image( staged.data());
      uint32_t sw = firmware_image_sw_version( staged.data());
      bool crc = staged_image_crc_is_valid( staged.data());
      // Vorpruefung wie jump_to_pending_flash_update_if_any (nur die Bedingungen, ohne Wiederholungsmerker)
      uint32_t running[2] = { 0, 0xffffffffu};
      bool jump[2];
      for( int k = 0; k < 2; ++k)
	jump[k] = hdr && (sw > running[k]) && crc;
      printf( "%s n=%zu hdr=%d sw=%08x crc=%d jump0=%d jumpF=%d\n", strrchr( argv[a], 0x2f) ? strrchr( argv[a], 0x2f) + 1 : argv[a], n, hdr, sw, crc, jump[0], jump[1]);
    }
  return 0;
}
