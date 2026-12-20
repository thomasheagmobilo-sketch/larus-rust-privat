#!/bin/bash
set -e
cd "$(dirname "$0")"
W=${LARUS_WLAN:-/Volumes/Arbeit/bau/larus/larus-fixes/sw_sensor_esp32/sw_esp32/wlan_link}
mkdir -p out
${CXX:-clang++} -std=c++17 -O1 -g -w -Ishim_wifi -Ishim -I$W -include stddef.h -include stdio.h -o out/wifi_trace wifi_trace.cpp $W/wifi_config.cpp 2>&1
