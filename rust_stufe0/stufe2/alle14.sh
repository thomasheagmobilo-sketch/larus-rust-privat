#!/bin/zsh
cd /Volumes/Arbeit/bau/renode_sim/larus_s2
D=$PWD/firmware; export START=0 GNSS_ROM=2 PROBE_CAL=1
export REPLAY_FILE=$PWD/laeufe/f9p_cpp.rec.keep REPLAY_MODE=play
zsh ./run_rp.sh F9_nav2_play $D/navR2.elf 60 fluege_sensor/real_welle_sensoren.csv gnss/fluege/real_welle.csv f9p
export REPLAY_FILE=$PWD/laeufe/real_cpp.rec.keep; unset GNSS_ROM
zsh ./run_rp.sh R_nav2_play $D/navR2.elf 150 fluege_sensor/real_welle_sensoren.csv gnss/fluege/real_welle.csv
echo FERTIG > laeufe/alle14.fertig
