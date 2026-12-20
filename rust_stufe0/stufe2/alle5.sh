#!/bin/zsh
cd /Volumes/Arbeit/bau/renode_sim/larus_s2
D=$PWD/firmware; RS=fluege_sensor/real_welle_sensoren; SS=fluege_sensor/synthetisch_sensoren
zsh ./run_gen.sh R_cppO0_f9p $D/cppO0.elf 150 $RS.csv gnss/fluege/real_welle.csv f9p sd/sdkarte_dgnss.img
zsh ./run_gen.sh R_navO0_f9p $D/navO0.elf 150 $RS.csv gnss/fluege/real_welle.csv f9p sd/sdkarte_dgnss.img
zsh ./run_gen.sh R_cppO0_f9p_p4 $D/cppO0.elf 150 ${RS}_p4ms.csv gnss/fluege/real_welle.csv f9p sd/sdkarte_dgnss.img
zsh ./run_gen.sh S2_cppO0 $D/cppO0.elf 150 $SS.csv
zsh ./run_gen.sh S2_navO0 $D/navO0.elf 150 $SS.csv
zsh ./run_gen.sh S2_cppO0_p4 $D/cppO0.elf 150 ${SS}_p4ms.csv
echo FERTIG > laeufe/alle5.fertig
