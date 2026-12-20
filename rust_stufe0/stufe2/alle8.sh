#!/bin/zsh
cd /Volumes/Arbeit/bau/renode_sim/larus_s2
D=$PWD/firmware; RS=fluege_sensor/real_welle_sensoren
export REPLAY_FILE=$PWD/laeufe/real_cpp.rec
REPLAY_MODE=rec zsh ./run_rp.sh RP_cpp_rec $D/cppR.elf 150 $RS.csv gnss/fluege/real_welle.csv
cp laeufe/real_cpp.rec laeufe/real_cpp.rec.keep
REPLAY_MODE=play zsh ./run_rp.sh RP_nav_play $D/navR.elf 150 $RS.csv gnss/fluege/real_welle.csv
REPLAY_MODE=play zsh ./run_rp.sh RP_cpp_play $D/cppR.elf 150 $RS.csv gnss/fluege/real_welle.csv
echo FERTIG > laeufe/alle8.fertig
