#!/bin/zsh
cd /Volumes/Arbeit/bau/renode_sim/larus_s2
D=$PWD/firmware
zsh ./run_s2.sh S2_navbig $D/navbig.elf 150
zsh ./run_real.sh R_navbig $D/navbig.elf 150
echo FERTIG > laeufe/alle2.fertig
