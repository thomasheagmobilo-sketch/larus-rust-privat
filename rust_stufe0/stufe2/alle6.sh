#!/bin/zsh
cd /Volumes/Arbeit/bau/renode_sim/larus_s2
while [[ ! -f laeufe/alle5.fertig ]]; do sleep 10; done
D=$PWD/firmware; RS=fluege_sensor/real_welle_sensoren
zsh ./run_gen.sh R_cppO0 $D/cppO0.elf 150 $RS.csv gnss/fluege/real_welle.csv
zsh ./run_gen.sh R_navO0 $D/navO0.elf 150 $RS.csv gnss/fluege/real_welle.csv
zsh ./run_gen.sh R_cppO0_p4 $D/cppO0.elf 150 ${RS}_p4ms.csv gnss/fluege/real_welle.csv
zsh ./run_gen.sh R_cppO0_p4b $D/cppO0.elf 150 ${RS}_p4ms.csv gnss/fluege/real_welle.csv
echo FERTIG > laeufe/alle6.fertig
