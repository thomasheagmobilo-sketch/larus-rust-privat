#!/bin/zsh
cd /Volumes/Arbeit/bau/renode_sim/larus_s2
D=$PWD/firmware; export START=0 GNSS_ROM=2
export REPLAY_FILE=$PWD/laeufe/f9p_cpp.rec
REPLAY_MODE=rec zsh ./run_rp.sh F9_cpp_rec $D/cppR.elf 60 fluege_sensor/real_welle_sensoren.csv gnss/fluege/real_welle.csv f9p
cp laeufe/f9p_cpp.rec laeufe/f9p_cpp.rec.keep
export REPLAY_FILE=$PWD/laeufe/f9p_cpp.rec.keep
REPLAY_MODE=play zsh ./run_rp.sh F9_nav_play $D/navR.elf 60 fluege_sensor/real_welle_sensoren.csv gnss/fluege/real_welle.csv f9p
echo FERTIG > laeufe/alle13.fertig
