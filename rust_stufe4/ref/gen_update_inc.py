#!/usr/bin/env python3
"""Schneidet die Pruefroutinen fuer das Update-Abbild aus dem ORIGINAL der C++-Firmware."""
import sys
H = open(sys.argv[1]).read()      # uSD_helpers.cpp
U = open(sys.argv[2]).read()      # uSD_handler.cpp
W = open(sys.argv[3]).read()      # wlan_link_protocol.cpp
out = sys.argv[4]
def cut(src, a, b):
    i = src.index(a); j = src.index(b, i); return src[i:j]
open(out + "/is_image.inc", "w").write(cut(H, "static bool is_sensor_firmware_image", "//!< Caller must hold fatfs_lock()"))
open(out + "/staged_crc.inc", "w").write(cut(U, "bool staged_image_crc_is_valid", "//!< Set by read_software_update()"))
open(out + "/hwcrc.inc", "w").write(cut(W, "uint32_t wlan_link_crc32_hw_compute", "\n}\n") + "\n}\n")
