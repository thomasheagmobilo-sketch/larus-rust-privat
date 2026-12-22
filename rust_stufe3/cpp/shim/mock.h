// Nachgebildeter STM32 (SPI-Slave) fuer die Spur-Vergleiche. Zufaellig fehlerhaft, deterministisch je Seed.
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <vector>
#include <string>
struct Rng { uint64_t s; uint32_t next () { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return (uint32_t) (s >> 11); } uint32_t below (uint32_t n) { return n ? next () % n : 0; } bool chance (double p) { return (next () & 0xFFFFF) < p * 1048576.0; } };
struct MockFile { std::string name; uint32_t size; };
struct Mock
{
  Rng rng;
  double fault_p = 0;       // Fehlerwahrscheinlichkeit je Anfrage
  std::vector<MockFile> files, rootfiles;
  bool logging_active = false, paused = false, airborne = false, sd_present = true, can_supported = true, mic_supported = true;
  uint8_t sd_full = 0;
  // Zustandsmaschine
  int stage = 0;            // 0 Kopf, 1 Nutzlast, 2 Antwort
  uint64_t stage_since_us = 0;
  int ready_wait = 0;       // Abfragen, bis READY hoch geht (-1: nie)
  bool cs = false;
  std::vector<uint8_t> req;     // empfangene Bytes dieser Anfrage
  std::vector<uint8_t> resp; size_t resp_pos = 0;
  uint8_t cur_type = 0; uint32_t cur_seq = 0, cur_len = 0; bool cur_trailer = false;
  bool dl_torture = false;
  int fault = 0; int crc_nack_left = 0; int spi_calls = 0, spi_err_at = -1;
  uint32_t up_expected = 0; bool up_open = false; uint32_t up_total = 0, up_crc = 0;
  std::string dl_name; bool dl_open = false; uint32_t dl_size = 0, dl_expected = 0;
  void init (uint64_t seed, double fp);
  bool ready ();
  void cs_change (bool asserted);
  bool spi (const uint8_t *tx, uint8_t *rx, size_t len);
  void process_header ();
  void build_response ();
  void finish_request ();
};
extern Mock *g_mock;
uint32_t mock_file_byte (const std::string &name, uint32_t i);
