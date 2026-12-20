// C++-Referenz Persistent_Data: Originalheader/-quellen (CRC16_table.cpp, flexible_log_file.cpp werden mitkompiliert).
#include <stdint.h>
#include <string.h>
#include "embedded_math.h"
#define LOWEST_UNUSED_EEPROM_ID 32
#include "CRC16.h"
#include "flexible_log_file.h"
#include "persistent_data_file.h"

static uint32_t g_out[2048]; static unsigned g_n=0;
bool write_block( uint32_t * begin, uint32_t size_words) { for(uint32_t i=0;i<size_words;i++) g_out[g_n++]=begin[i]; return true; }
__attribute__((weak)) void FLASH_write( uint32_t * dest, uint32_t * source, unsigned n_words, bool) { for(unsigned i=0;i<n_words;i++) dest[i]=source[i]; }

struct test_log_file : public flexible_log_file_t {
  test_log_file() : flexible_log_file_t(0,0) {}
  bool open(char*) { return true; } bool close(void) { return true; }
};

extern "C" {
uint16_t p_crc16(uint16_t in, uint16_t crc){ return CRC16(in, crc); }
uint16_t p_crc_bytes(const uint8_t*p, unsigned n){ return CRC16_blockcheck_bytes(p,n); }
uint16_t p_crc_halves(const uint16_t*p, unsigned n){ return CRC16_blockcheck(p,n); }
unsigned p_append(uint32_t type, uint32_t*data, uint32_t n, uint32_t*out){
  g_n=0; test_log_file f; f.append_record((flexible_log_file_record_type)type, data, n);
  for(unsigned i=0;i<g_n;i++) out[i]=g_out[i]; return g_n; }
uint32_t p_verify(uint32_t b){ return flexible_log_file_t::verify_record_get_size(b); }
uint32_t p_verify_ext(uint32_t r,uint32_t i,uint32_t s){ return flexible_log_file_t::verify_extended_record_get_size(r,i,s); }

typedef EEPROM_file_system<32> FS;
static uint32_t xs(uint32_t &s){ s^=s<<13; s^=s>>17; s^=s<<5; return s; }

// ops: 4 Woerter je Operation. img0: 128 Woerter + 300 Reserve (0xffffffff), img3: 64 + 300.
unsigned p_eeprom(const uint32_t*ops, unsigned nops, uint32_t*res, uint32_t*img0, uint32_t*img3){
  unsigned nr=0;
  for(int i=128;i<128+300;i++) img0[i]=0xffffffffu;
  for(int i=64;i<64+300;i++) img3[i]=0xffffffffu;
  FS fsx[2];
  fsx[0].initialize_memory_area(img0, img0+64);
  fsx[1].initialize_memory_area(img0+64, img0+128);
  for(unsigned k=0;k<nops;k++){
    uint32_t op=ops[4*k], a=ops[4*k+1], b=ops[4*k+2], c=ops[4*k+3];
    unsigned sel=a&1; FS &fs=fsx[sel]; uint32_t *base= sel? img0+64 : img0;
    switch(op){
    case 0: { unsigned id=1+(b%31); EEPROM_file_system_node* n=0; (void)n; bool r=fs.store_data((EEPROM_file_system_node::ID_t)id,(uint8_t)(c&0xff)); res[nr++]=r?1:0; break; }
    case 1: { unsigned id=1+(b%31); unsigned n=1+((c>>24)%6); uint32_t s=c|1u; uint32_t d[8]; for(unsigned i=0;i<n;i++) d[i]=xs(s);
      EEPROM_file_system_node* node=fs.store_data((EEPROM_file_system_node::ID_t)id,n,d); res[nr++]=node?1:0; res[nr++]=node?(uint32_t)((uint32_t*)node-base):0xffffffffu; break; }
    case 2: { unsigned id=1+(b%31); uint8_t v=0; EEPROM_file_system_node* node=fs.retrieve_data((EEPROM_file_system_node::ID_t)id,v); res[nr++]=node?1:0; res[nr++]=v; break; }
    case 3: { unsigned id=1+(b%31); unsigned n=1+((c>>24)%6); uint32_t t[8]={0,0,0,0,0,0,0,0}; bool ok=fs.retrieve_data((EEPROM_file_system_node::ID_t)id,n,t); res[nr++]=ok?1:0; for(unsigned i=0;i<n;i++) res[nr++]=t[i]; break; }
    case 4: { img0[(a>>1)%128] ^= b; break; }
    case 5: { fsx[sel]=FS(); res[nr++]=fsx[sel].set_memory_to_existing_data(base, base+64)?1:0; break; }
    case 6: { res[nr++]=fs.is_consistent()?1:0; res[nr++]=fs.count_valid_entries(); res[nr++]=fs.get_remaining_space_words(); res[nr++]=fs.get_size(); break; }
    case 7: { static uint32_t tmp[64+300]; for(int i=0;i<64;i++) tmp[i]=base[i]; for(int i=64;i<64+300;i++) tmp[i]=0xffffffffu;
      FS S; S.set_memory_to_existing_data(tmp,tmp+64); FS T; T.initialize_memory_area(img3,img3+64); T.import_all_data(S);
      res[nr++]=T.get_size(); res[nr++]=T.is_consistent()?1:0; break; }
    case 8: { res[nr++]=FS::page_to_discard(img0, img0+64, 64); break; }
    case 9: { fs.initialize_memory_area(base, base+64); break; }
    }
  }
  return nr;
}
}
