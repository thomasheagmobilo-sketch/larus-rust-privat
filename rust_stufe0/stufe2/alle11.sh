#!/bin/zsh
cd /Volumes/Arbeit/bau/renode_sim/larus_s2
D=$PWD/firmware; export PROBE_DBG=1
# D-GNSS-Fehlersuche: reine C++-Firmware, F9P-Einspeisung, 60 s
START=0 zsh ./run_rp.sh F9_cpp $D/cppR.elf 60 fluege_sensor/real_welle_sensoren.csv gnss/fluege/real_welle.csv f9p sd/sdkarte_dgnss.img
# Kalibrierung: Ereigniscode von calculate
export START=280
zsh ./run_rp.sh TH_nav_ev $D/navR.elf 270 fluege_sensor/synth_thermik_sensoren.csv gnss/fluege/synthetisch.csv
echo FERTIG > laeufe/alle11.fertig
