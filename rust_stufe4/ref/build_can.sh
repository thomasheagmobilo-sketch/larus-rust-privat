#!/bin/zsh
cd $(dirname $0); S=${LARUS_SW:-$PWD/../../ref/sw_stm32}; mkdir -p build
FL=(-std=gnu++14 -w "-D__REV(x)=__builtin_bswap32(x)" -Ican_stubs -I$S/lib/tests/stubs -I$S/lib/Output_Formatter -I$S/lib/NAV_Algorithms -I$S/lib/Generic_Algorithms -I$S/lib/Persistent_Data -I$S/lib/ARM_math -x c++)
# Original arm_atan2_f32.c wie auf dem Geraet (gcc: fp-contract=fast, VFMA) uebersetzt; CAN_output.cpp ohne Kontraktion
[[ $(uname -m) == x86_64 ]] && FL=(-mfma "${(@)FL:#-D__REV*}")
clang++ "${FL[@]}" -O1 -ffp-contract=fast -c $S/Math_functions/arm_atan2_f32.c -x c++ -o build/atan2.o 2>&1 | grep error
clang++ "${FL[@]}" -O1 -ffp-contract=off -x none can_ref.cpp $S/lib/Output_Formatter/CAN_output.cpp build/atan2.o -o build/can_ref
