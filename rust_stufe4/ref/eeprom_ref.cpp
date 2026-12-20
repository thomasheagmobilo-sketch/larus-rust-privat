// Referenz: ORIGINAL EEPROM_file_system + Seitentausch + Start-Wiederherstellung der C++-Firmware auf dem Host.
// Befehle (stdin), je Befehl eine Ausgabezeile - identisch zum Rust-Treiber (host/src/bin/eeprom_cmp.rs).
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <vector>
#include <string>
#include "persistent_data.h"
#include "persistent_data_file.h"

static uint32_t flash_mem[0x10000];
#define PAGE_0_HEAD ((uint32_t *)flash_mem)
#define PAGE_1_HEAD ((uint32_t *)(flash_mem + 0x8000))
#define PAGE_SIZE_BYTES 0x20000
#define PAGE_SIZE_WORDS (PAGE_SIZE_BYTES / 4)
#define FLASH_BYTES (2 * PAGE_SIZE_BYTES)
#define ASSERT(x) do { if( !(x)) { printf( "ASSERT line %d\n", __LINE__); exit(1); } } while(0)

struct power_cut {};
static long operations, cut_at = -1;
static unsigned erase_style;
static uint32_t rng_state = 1;
static uint32_t rnd32() { uint32_t x = rng_state; x ^= x << 13; x ^= x >> 17; x ^= x << 5; rng_state = x; return x; }
static unsigned legacy_calls;

void FLASH_write( uint32_t * dest, uint32_t * source, unsigned n_words, bool)
{
  while( n_words--)
    {
      if( operations++ == cut_at) throw power_cut();
      *dest++ &= *source++;
    }
}

bool erase_sector( unsigned sector)
{
  uint32_t * page = sector ? PAGE_1_HEAD : PAGE_0_HEAD;
  bool is_erased = true;
  for( unsigned i = 0; i < PAGE_SIZE_WORDS; ++i) if( page[i] != 0xffffffff) is_erased = false;
  if( is_erased) return true;
  if( operations++ == cut_at)
    {
      if( erase_style == 1) memset( page, 0xff, PAGE_SIZE_BYTES / 2);
      else if( erase_style == 2)
	for( unsigned i = 0; i < PAGE_SIZE_WORDS; ++i)
	  if( page[i] != 0xffffffff) page[i] |= rnd32();
      throw power_cut();
    }
  memset( page, 0xff, PAGE_SIZE_BYTES);
  return true;
}

static EEPROM_file_system <LOWEST_UNUSED_EEPROM_ID> permanent_data_file;
static bool import_legacy_EEPROM_data( uint32_t *, unsigned) { ++legacy_calls; return true; }

#include "page_swap.inc"
#include "startup.inc"

static uint64_t flash_hash()
{
  uint64_t h = 1469598103934665603ULL;
  const uint8_t * p = (const uint8_t *)flash_mem;
  for( unsigned i = 0; i < FLASH_BYTES; ++i) { h ^= p[i]; h *= 1099511628211ULL; }
  return h;
}

static void status( const char * tag, int ret)
{
  long head = -1, rem = -1;
  if( permanent_data_file.in_use())
    {
      head = (uint32_t *)permanent_data_file.get_head() - flash_mem;
      rem = permanent_data_file.get_remaining_space_words();
    }
  printf( "%s ret=%d rem=%ld head=%ld leg=%u hash=%016llx\n", tag, ret, rem, head, legacy_calls, (unsigned long long)flash_hash());
}

int main()
{
  setvbuf( stdout, NULL, _IOLBF, 0);
  std::vector<uint32_t> saved[2] = { std::vector<uint32_t>( 0x10000), std::vector<uint32_t>( 0x10000)};
  char line[100000];
  memset( flash_mem, 0xff, sizeof flash_mem);
  while( fgets( line, sizeof line, stdin))
    {
      char cmd[16]; char * rest = line;
      int off = 0;
      if( sscanf( line, "%15s%n", cmd, &off) < 1) continue;
      rest += off;
      auto next = [&]() -> unsigned long { char * e; unsigned long v = strtoul( rest, &e, 0); rest = e; return v; };
      std::string c = cmd;
      try
	{
	  if( c == "V") { unsigned p = next(); uint32_t * b = p ? PAGE_1_HEAD : PAGE_0_HEAD; memset( flash_mem, 0xff, sizeof flash_mem); permanent_data_file = EEPROM_file_system<LOWEST_UNUSED_EEPROM_ID>(); permanent_data_file.set_memory_virgin( b, b + PAGE_SIZE_WORDS); status( "V", 0); }
	  else if( c == "I") { unsigned p = next(); uint32_t * b = p ? PAGE_1_HEAD : PAGE_0_HEAD; bool r = permanent_data_file.set_memory_to_existing_data( b, b + PAGE_SIZE_WORDS); status( "I", r); }
	  else if( c == "S")
	    {
	      unsigned id = next(), n = next(); std::vector<uint32_t> v( n);
	      for( unsigned i = 0; i < n; ++i) v[i] = next();
	      bool r = permanent_data_file.store_data( id, n, v.data()) != 0; status( "S", r);
	    }
	  else if( c == "B") { unsigned id = next(), v = next(); bool r = permanent_data_file.store_data( id, (const uint8_t)v); status( "B", r); }
	  else if( c == "P") { bool r = file_system_page_swap(); status( "P", r); }
	  else if( c == "R") { permanent_data_file = EEPROM_file_system<LOWEST_UNUSED_EEPROM_ID>(); recover_and_initialize_flash(); status( "R", 0); }
	  else if( c == "C") { long n = next(); erase_style = next(); rng_state = next(); operations = 0; cut_at = n; status( "C", 0); }
	  else if( c == "X") { cut_at = -1; status( "X", 0); }
	  else if( c == "W") { unsigned i = next(); uint32_t v = next(); flash_mem[i] = v; status( "W", 0); }
	  else if( c == "E") { unsigned p = next(); memset( p ? PAGE_1_HEAD : PAGE_0_HEAD, 0xff, PAGE_SIZE_BYTES); status( "E", 0); }
	  else if( c == "K") { unsigned k = next(); memcpy( saved[k].data(), flash_mem, FLASH_BYTES); status( "K", 0); }
	  else if( c == "L") { unsigned k = next(); memcpy( flash_mem, saved[k].data(), FLASH_BYTES); status( "L", 0); }
	  else if( c == "Q")
	    {
	      unsigned id = next(), n = next(); std::vector<uint32_t> v( n + 1);
	      bool r = permanent_data_file.retrieve_data( id, n, v.data());
	      printf( "Q id=%u ret=%d", id, r); if( r) for( unsigned i = 0; i < n; ++i) printf( " %08x", v[i]); printf( "\n");
	    }
	  else if( c == "Y")
	    {
	      unsigned id = next(); uint8_t v = 0; bool r = permanent_data_file.retrieve_data( id, v) != 0;
	      printf( "Y id=%u ret=%d v=%u\n", id, r, r ? v : 0);
	    }
	  else if( c == "A")
	    {
	      printf( "A");
	      for( unsigned id = 1; id < LOWEST_UNUSED_EEPROM_ID; ++id)
		{ EEPROM_file_system_node * n = permanent_data_file.in_use() ? permanent_data_file.find_datum( id) : 0;
		  if( n) printf( " %u:%ld", id, (long)((uint32_t *)n - flash_mem)); }
	      printf( "\n");
	    }
	  else if( c == "Z") { printf( "Z consistent=%d count=%u\n", permanent_data_file.in_use() ? permanent_data_file.is_consistent() : -1, permanent_data_file.in_use() ? permanent_data_file.count_valid_entries() : 0); }
	  else { printf( "unknown %s\n", cmd); return 1; }
	}
      catch( power_cut &) { cut_at = -1; status( "CUT", 0); }
    }
  return 0;
}
