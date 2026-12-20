#!/usr/bin/env python3
"""Schneidet page_swap.inc / startup.inc aus dem ORIGINAL-Treiber der Firmware (wie CMakeLists des C++-Pruefstands)
und ersetzt die festen Flash-Adressen durch Zeiger ins Host-Abbild."""
import sys
src = open(sys.argv[1]).read()
def cut(a, b):
    i = src.index(a); j = src.index(b)
    return src[i:j]
swap = cut("bool file_system_page_swap( void)", "bool write_EEPROM_value (")
start = cut("void recover_and_initialize_flash( void)", "static void EEPROM_writing_runnable(")
start = start.replace("(uint16_t *)0x080F8000", "(uint16_t *)(PAGE_0_HEAD + 0xE000)")
start = start.replace("(uint32_t *)0x080F8000", "(PAGE_0_HEAD + 0xE000)")
start = start.replace("(int64_t *)0x080E0000", "(int64_t *)PAGE_1_HEAD")
assert "0x080" not in start, "feste Adresse uebrig"
open(sys.argv[2] + "/page_swap.inc", "w").write(swap)
open(sys.argv[2] + "/startup.inc", "w").write(start)
