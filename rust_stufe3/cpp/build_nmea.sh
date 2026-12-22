#!/bin/bash
set -e
cd "$(dirname "$0")"
W=${LARUS_WLAN:-${LARUS_BAU:-.}/larus/larus-fixes/sw_sensor_esp32/sw_esp32/wlan_link}
mkdir -p out
F="-std=c++17 -O1 -g -w -Ishim_nmea -Ishim -I$W -include stddef.h"
${CXX:-clang++} $F -c -include shim_nmea/pre.h -o out/n_uart.o $W/uart_bridge.cpp
${CXX:-clang++} $F -c -o out/n_trace.o nmea_trace.cpp
${CXX:-clang++} $F -c -o out/n_core.o shim/shim_core.cpp
${CXX:-clang++} $F -c -o out/n_mock.o shim/mock.cpp
${CXX:-clang++} $F -c -o out/n_proto.o $W/wlan_link_protocol.cpp
${CXX:-clang++} -o out/nmea_trace out/n_uart.o out/n_trace.o out/n_core.o out/n_mock.o out/n_proto.o
