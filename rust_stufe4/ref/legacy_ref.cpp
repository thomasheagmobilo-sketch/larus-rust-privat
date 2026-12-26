// Pruefsummen von EEPROM_convert (Original, Leserichtung) fuer larus_eeprom/src/legacy_ref.txt. Bau: letzte Zeile
#include "system_configuration.h"
#include "embedded_math.h"
#include "persistent_data.h"
#include <cstdio>
#include <cstring>
bool read_EEPROM_value( EEPROM_PARAMETER_ID, float &) { return true; }
bool write_EEPROM_value( EEPROM_PARAMETER_ID, float) { return false; }
int main() {
  for( unsigned id = 0; id < 64; ++id) {
    uint64_t h = 0xcbf29ce484222325ull;
    for( unsigned raw = 0; raw < 65536; ++raw) {
      EEPROM_data_t d; d.u16 = (uint16_t)raw; float v; uint32_t bits = 0xdeadbeef;
      if( ! EEPROM_convert( (EEPROM_PARAMETER_ID)id, d, v, true)) memcpy( &bits, &v, 4);
      for( int k = 0; k < 4; ++k) h = (h ^ ((bits >> (8 * k)) & 255)) * 0x100000001b3ull;
    }
    printf( "%u %016llx\n", id, (unsigned long long)h);
  }
}
// g++ -O0 mit lib/tests/stubs (UNIX 0, ASSERT leer) zusammen mit lib/Persistent_Data/persistent_data.cpp; Ausgabe nach larus_eeprom/src/legacy_ref.txt
