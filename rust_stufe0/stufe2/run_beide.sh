#!/bin/zsh
cd /Volumes/Arbeit/bau/renode_sim/larus_s2
zsh ./run_s2.sh S2_cpp  /Volumes/Arbeit/bau/renode_sim/larus_s2/firmware/cpp.elf  330
zsh ./run_s2.sh S2_mixed /Volumes/Arbeit/bau/renode_sim/larus_s2/firmware/mixed.elf 330
echo ALLES_FERTIG > laeufe/beide.fertig
