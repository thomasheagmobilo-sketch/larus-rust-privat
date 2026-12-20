#!/bin/zsh
# Gleiche Sensorwerte in C++-Firmware und Rust-Firmware, danach observations vergleichen (bitgleich?)
cd $(dirname $0)
SEK=${1:-05}
export EXTRA="sensoren AccX 0.5
sensoren AccY -0.7
sensoren AccZ 9.7
sensoren GyroX 0.01
sensoren GyroY -0.02
sensoren GyroZ 0.03
sensoren SetHeading 123
sensoren StaticPressurePa 87654
sensoren TemperatureC 8.0
sensoren DynamicPressurePa 345"
./lauf_rust.sh cpp_vgl $SEK /Volumes/Arbeit/bau/renode_sim/larus/firmware/larus.elf
./lauf_rust.sh rs_vgl $SEK
python3 - <<PY
import re,struct
def lade(n):
    t=open("laeufe/%s.log"%n).read().split("obs")[-1]
    w=[int(x,16) for x in re.findall(r"0x([0-9A-Fa-f]{8})",t)][:13]
    return w
a,b=lade("cpp_vgl"),lade("rs_vgl")
names=["acc0","acc1","acc2","gyr0","gyr1","gyr2","mag0","mag1","mag2","pitot","p_stat","T","U"]
f=lambda x:struct.unpack("<f",struct.pack("<I",x))[0]
for n,x,y in zip(names,a,b):
    print("%-6s C++ %08x %14.6f   Rust %08x %14.6f  %s"%(n,x,f(x),y,f(y),"gleich" if x==y else "ABWEICHUNG"))
PY
