#!/bin/zsh
set -e -o pipefail
cd $(dirname $0); S=${LARUS_SW:-$PWD/../../ref/sw_stm32}; mkdir -p build
FL=(-std=gnu++14 -w "-D__REV(x)=__builtin_bswap32(x)" -Ican_stubs -I$S/lib/tests/stubs -I$S/lib/Output_Formatter -I$S/lib/NAV_Algorithms -I$S/lib/Generic_Algorithms -I$S/lib/Persistent_Data -I$S/lib/ARM_math -x c++)
# Original arm_atan2_f32.c wie auf dem Geraet (Math_functions: -O3, fp-contract=fast, VFMA) uebersetzt; CAN_output.cpp ohne Kontraktion.
# -O3 ist noetig: GCC bildet FMA erst ab -O2 (arm-none-eabi-gcc 14.3 -O1: 0 vfma, -O3: 54 vfma in arm_atan2_f32). Mit -O1 rechnete die
# x86-Referenz (g++) atan2 ohne FMA und wich in 74 Rahmen 0x124/0x125 um 1 ULP vom Geraet (und von Rust) ab; clang fusioniert auch bei -O1.
CXXB=clang++
# Linux/x86: g++ (dort nimmt cmsis_gcc.h __builtin_bswap32; die eigene __REV-Definition entfaellt)
if [[ $(uname -m) == x86_64 ]]; then CXXB=g++; FL=(-mfma "${(@)FL:#-D__REV*}"); fi
rm -f build/atan2.o build/can_ref   # sonst liefe bei einem Baufehler die alte Referenz weiter
"$CXXB" "${FL[@]}" -O3 -ffp-contract=fast -c $S/Math_functions/arm_atan2_f32.c -x c++ -o build/atan2.o
"$CXXB" "${FL[@]}" -O1 -ffp-contract=off -x none can_ref.cpp $S/lib/Output_Formatter/CAN_output.cpp build/atan2.o -o build/can_ref
