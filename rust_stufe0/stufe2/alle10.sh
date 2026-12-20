#!/bin/zsh
cd /Volumes/Arbeit/bau/renode_sim/larus_s2
D=$PWD/firmware; export START=280
export REPLAY_FILE=$PWD/laeufe/thermik_cpp.rec
REPLAY_MODE=rec zsh ./run_rp.sh TH_cpp_rec $D/cppR.elf 270 fluege_sensor/synth_thermik_sensoren.csv gnss/fluege/synthetisch.csv
cp laeufe/thermik_cpp.rec laeufe/thermik_cpp.rec.keep
export REPLAY_FILE=$PWD/laeufe/thermik_cpp.rec.keep
REPLAY_MODE=play zsh ./run_rp.sh TH_nav_play $D/navR.elf 270 fluege_sensor/synth_thermik_sensoren.csv gnss/fluege/synthetisch.csv
unset REPLAY_MODE
zsh ./run_rp.sh TH_nav_zeit $D/navR.elf 270 fluege_sensor/synth_thermik_sensoren.csv gnss/fluege/synthetisch.csv
echo FERTIG > laeufe/alle10.fertig
