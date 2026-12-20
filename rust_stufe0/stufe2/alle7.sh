#!/bin/zsh
cd /Volumes/Arbeit/bau/renode_sim/larus_s2
D=$PWD/firmware; RS=fluege_sensor/real_welle_sensoren
for ms in 1 2 10 20; do zsh ./run_gen.sh R_cppO0_p${ms} $D/cppO0.elf 150 ${RS}_p${ms}ms.csv gnss/fluege/real_welle.csv; done
echo FERTIG > laeufe/alle7.fertig
