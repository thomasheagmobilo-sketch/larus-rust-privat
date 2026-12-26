// Referenz: ORIGINAL format_sensor_dump (sensor_dump.cpp) und write_EEPROM_dump (uSD_helpers.cpp) auf dem Host.
// Eingaben: dump_faelle.txt (dieselbe Datei liest der Rust-Test host/tests/dump_text.rs).
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <sys/mman.h>
#include <string>
#include <map>
#include <vector>
#include "embedded_math.h"
#include "ascii_support.h"
#include "NMEA_format.h"
#include "sensor_dump.h"
#include "persistent_data.h"
#include "SHA256.h"

uint32_t UNIQUE_ID[4];

typedef int FRESULT; typedef unsigned UINT; struct FIL { int x; };
#define FR_OK 0
#define FA_CREATE_ALWAYS 8
#define FA_WRITE 2
#define HAL_OK 0
static std::string written;
static FRESULT f_open( FIL *, const char *, int) { written.clear(); return FR_OK; }
static FRESULT f_write( FIL *, const void *p, UINT n, UINT *done) { written.append( (const char *)p, n); *done = n; return FR_OK; }
static FRESULT f_close( FIL *) { return FR_OK; }
static std::map<int, std::vector<uint32_t> > eeprom;
static struct { bool retrieve_data( int id, unsigned n, void *target)
  { if( eeprom.count( id) == 0 || eeprom[id].size() != n) return false; memcpy( target, eeprom[id].data(), 4 * n); return true; } } permanent_data_file;
bool read_EEPROM_value( EEPROM_PARAMETER_ID id, float &value) { return ! permanent_data_file.retrieve_data( id, 1, &value); }
static uint8_t firmware_SHA256_digest[32];

#include "dump_original.inc"

static const char *word() { char *t = strtok( 0, " \r\n"); if( !t) { fprintf( stderr, "Zeile zu kurz\n"); exit( 1); } return t; }
static float num() { return strtof( word(), 0); }
static float3vector vec() { float3vector v; for( int i = 0; i < 3; ++i) v[i] = num(); return v; }
static uint32_t hex() { return (uint32_t)strtoul( word(), 0, 16); }
static void block( const char *tag, int id, unsigned n)
{
  const char *t = word();
  if( strcmp( t, "-") == 0) return;
  if( strcmp( t, tag) != 0) { fprintf( stderr, "erwartet %s\n", tag); exit( 1); }
  for( unsigned i = 0; i < n; ++i) eeprom[id].push_back( hex());
}

int main()
{
  if( mmap( (void *)0x1fffc000, 4096, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED, -1, 0) == MAP_FAILED) { perror( "mmap"); return 1; }
  static char line[4096];
  static string_buffer_t buf;
  unsigned number = 0;
  uint32_t uid[3] = { 0x00350042, 0x3137510d, 0x38393336 };
  UNIQUE_ID[0] = uid[0] ^ uid[1] ^ uid[2]; UNIQUE_ID[1] = uid[0]; UNIQUE_ID[2] = uid[1]; UNIQUE_ID[3] = uid[2];
  while( fgets( line, sizeof line, stdin))
    {
      char *cmd = strtok( line, " \r\n");
      if( !cmd || cmd[0] == '#') continue;
      if( cmd[0] == 'D') // n Messungen mitteln
	{
	  unsigned n = atoi( word());
	  float p = num(), jitter = num();
	  measurement_data_t m; state_vector_t x;
	  m.supply_voltage = num(); x.euler.yaw = num(); x.nav_induction = vec();
	  for( unsigned i = 0; i < n; ++i)
	    {
	      m.static_pressure = p + jitter * (float)((int)(i % 5) - 2);
	      decimate_sensor_observations( m, x);
	    }
	}
      else if( cmd[0] == 'F') // ein Textblock
	{
	  measurement_data_t m; state_vector_t x; D_GNSS_coordinates_t c;
	  m.acc = vec(); m.gyro = vec(); m.mag = vec(); m.pitot_pressure = num(); m.static_sensor_temperature = num();
	  c.SATS_number = atoi( word()); c.speed_acc = num(); c.hour = atoi( word()); c.minute = atoi( word()); c.second = atoi( word());
	  c.sat_fix_type = atoi( word()); c.relPosNED = vec(); c.relPosHeading = num();
	  x.nav_induction = vec(); x.magnetic_disturbance = num();
	  format_sensor_dump( m, c, x, buf);
	  printf( "== F%u\n", ++number); fwrite( buf.string, 1, buf.length, stdout);
	}
      else if( cmd[0] == 'E') // ein EEPROM-Auszug
	{
	  unsigned seed = atoi( word());
	  *(uint16_t *)0x1fffc000 = hex();
	  for( unsigned i = 0; i < 32; ++i) firmware_SHA256_digest[i] = (uint8_t)(i * 7 + seed);
	  eeprom.clear();
	  for( unsigned i = 0; i < PERSISTENT_DATA_ENTRIES; ++i)
	    {
	      const char *t = word();
	      if( strcmp( t, "-") != 0) eeprom[PERSISTENT_DATA[i].id].push_back( (uint32_t)strtoul( t, 0, 16));
	    }
	  block( "M", MAG_SENSOR_XFER_MATRIX, 12);
	  block( "X", EXT_MAG_SENSOR_XFER_MATRIX, 12);
	  block( "A", ACCELEROMETER_CALIBRATION, 6);
	  if( ! write_EEPROM_dump( "eeprom/261226_101112")) return 1;
	  printf( "== E%u\n", ++number); fwrite( written.data(), 1, written.size(), stdout);
	}
    }
  return 0;
}
