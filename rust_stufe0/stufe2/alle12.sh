#!/bin/zsh
cd /Volumes/Arbeit/bau/renode_sim/larus_s2
D=$PWD/firmware; export PROBE_DBG=1
START=0 zsh ./run_rp.sh F9_cpp2 $D/cppR.elf 30 fluege_sensor/real_welle_sensoren.csv gnss/fluege/real_welle.csv f9p sd/sdkarte_dgnss.img
export START=280
zsh ./run_rp.sh TH_cpp_ev $D/cppR.elf 270 fluege_sensor/synth_thermik_sensoren.csv gnss/fluege/synthetisch.csv
echo FERTIG > laeufe/alle12.fertig
