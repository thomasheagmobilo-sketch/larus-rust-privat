#!/bin/bash
set -e
cd "$(dirname "$0")"
W=${LARUS_WLAN:-/Volumes/Arbeit/bau/larus/larus-fixes/sw_sensor_esp32/sw_esp32/wlan_link}
mkdir -p out
${CXX:-clang++} -std=c++17 -O1 -g -w -Ishim -I$W -include stddef.h -o out/web_trace web_trace.cpp web_wrap.cpp shim/shim_core.cpp shim/mock.cpp $W/wlan_link_client.cpp $W/wlan_link_protocol.cpp
