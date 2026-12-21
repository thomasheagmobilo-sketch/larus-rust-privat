import struct,sys
a=open(sys.argv[1]).read().split("\n"); b=open(sys.argv[2]).read().split("\n")
assert len(a)==len(b)
exact=ulp1=bad=0
for x,y in zip(a,b):
    if x==y: exact+=1; continue
    px,py=x.split(),y.split()
    if px[0]=="126" and px[0]==py[0] and px[2][8:]==py[2][8:]:
        u=struct.unpack("<I",bytes.fromhex(px[2][:8]))[0]; v=struct.unpack("<I",bytes.fromhex(py[2][:8]))[0]
        if abs(u-v)<=4: ulp1+=1; continue
    bad+=1; print("ABW",x,y)
print("gleich",exact,"0x126 um hoechstens 4 ULP (powf macOS-libm gegen newlib)",ulp1,"echte Abweichungen",bad)
sys.exit(1 if bad else 0)
