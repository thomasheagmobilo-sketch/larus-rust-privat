// C++-Referenz fuer die restlichen Generic_Algorithms (Originalheader unveraendert).
// Eintrag: 64 Floats [id, p0, p1, p2, 60 Werte], Ausgabe 128 Floats. Gleiche Datei laeuft auf dem Host
// (g++ -ffp-contract=off) und im Geraete-Orakel (arm-none-eabi-g++ -O3, FMA-Kontraktion wie die Firmware).
#include <stdint.h>
#include <string.h>
#include "embedded_math.h"
#ifndef LEAST_SQUARE_FIT_MIN_X_AC_POWER
#define LEAST_SQUARE_FIT_MIN_X_AC_POWER 1  // lib/NAV_Algorithms/NAV_tuning_parameters.h
#endif
#include "ringbuffer.h"
#include "pt2.h"
#include "HP_LP_fusion.h"
#include "boxcar_averager.h"
#include "delay_line.h"
#include "differentiator.h"
#include "integrator.h"
#include "slope_limiter.h"
#include "accumulating_averager.h"
#include "trigger.h"
#include "mean_and_variance_finder.h"
#include "RMS_rectifier.h"
#include "Linear_Least_Square_Fit.h"
#include "ascii_support.h"
#include <stdlib.h>
#include "NMEA_format.h"
void angle_format( double angle, char posc, char negc, char * &p, bool force_5_digits);
void format_RMC (const D_GNSS_coordinates_t &coordinates, float ground_speed, float ground_track, char * &p);
void format_GGA( const D_GNSS_coordinates_t &coordinates, char * &p);
void format_PLARD ( float density, char type, char * &p);
void format_PLARB ( float voltage, char * &p);
void format_PLARA ( float roll, float pitch, float yaw, char * &p, bool attitude_valid);
void format_PLARW ( float wind_north, float wind_east, char windtype, char * &p);
void format_PLARV ( float variometer, float avg_variometer, float pressure_altitude, float TAS, float G_load, char * &p);
static void emit(const char*b, float*out){ for(int i=0;b[i]&&i<127;i++) out[i]=(float)(unsigned char)b[i]; }
char* itoa( int value, char* result, int base); // in ascii_support.cpp definiert, nicht im Header deklariert

#define NS 60
static unsigned ui(float f){ return f>=0.0f && f<1000.0f ? (unsigned)f : 0u; }

extern "C" void f_run(const float*rec, float*out)
{
  int id=(int)rec[0]; float p0=rec[1],p1=rec[2],p2=rec[3]; const float*x=rec+4;
  for(int i=0;i<128;i++) out[i]=0.0f;
  switch(id){
  case 0: { // pt2: Konstruktor tune(p0); bei Schritt p1 tune(p2); settle bei (p1+17)%60
    pt2<float,float> p(p0); unsigned ts=ui(p1)%NS, ss=(ts+17)%NS;
    for(int i=0;i<NS;i++){ if((unsigned)i==ts) p.tune(p2); if((unsigned)i==ss) p.settle(x[i]); out[i]=p.respond(x[i]); }
    out[60]=p.get_output(); out[61]=p.get_last_input(); break; }
  case 1: { // HP_LP_fusion
    HP_LP_fusion<float,float> h(p0); unsigned rs=ui(p1)%30;
    for(int i=0;i<30;i++){ if((unsigned)i==rs) h.reset(); h.respond(x[2*i],x[2*i+1]); out[i]=h.get_value(); } break; }
  case 2: { // RingBuffer<float,7>: Tripel (op,arg,wert)
    RingBuffer<float,7> r(p0);
    for(int i=0;i<20;i++){ unsigned op=ui(x[3*i])%5, a=ui(x[3*i+1])%7; float v=x[3*i+2];
      switch(op){ case 0: r.pushValue(v); out[i]=r.getValueAt(0); break; case 1: out[i]=r.getValueAt(a); break;
        case 2: out[i]=r.getPreviousAt(a); break; case 3: r.setAllValues(v); out[i]=r[3]; break; default: out[i]=r[a]; } } break; }
  case 3: { boxcar_averager<float,8> b; for(int i=0;i<NS;i++) out[i]=b.respond(x[i]); break; }
  case 4: { delay_line<float,8> d; unsigned ls=ui(p0)%NS; d.initialize(p2);
    for(int i=0;i<NS;i++){ if((unsigned)i==ls) d.set_used_length(ui(p1)); out[i]=d.respond(x[i]); } break; }
  case 5: { differentiator<float,float> d(p0,p1,p2); for(int i=0;i<NS;i++){ if(i==37) d.initialize(x[i]); out[i]=d.respond(x[i]); } out[60]=d.get_value(); break; }
  case 6: { integrator<float,float> g(p0,p1,p2); for(int i=0;i<NS;i++){ float v=x[i]; out[i]=g.response(v); } out[60]=g.get_value(); break; }
  case 7: { slope_limiter<float> s; unsigned st=ui(p0)%30; for(int i=0;i<30;i++){ if((unsigned)i==st) s.set(p1); out[i]=s.respond(x[2*i],x[2*i+1]); } break; }
  case 8: { accumulating_averager<float> a; unsigned rs=ui(p0)%NS;
    for(int i=0;i<NS;i++){ if((unsigned)i==rs) a.reset(p1, ui(p2)); a.update(x[i]); out[i]=a.get_average(); } break; }
  case 9: { trigger t(p0); unsigned is=ui(p1)%NS; for(int i=0;i<NS;i++){ if((unsigned)i==is) t.initialize(p2, (i&1)==0); out[i]=t.process(x[i])?1.0f:0.0f; } break; }
  case 10:{ mean_and_variance_finder_t<float> m; unsigned rs=ui(p0)%30;
    for(int i=0;i<30;i++){ if((unsigned)i==rs) m.reset(); m.feed(x[i]); out[2*i]=m.get_mean(); out[2*i+1]=m.get_variance(); } break; }
  case 11:{ RMS_rectifier<float> r(p0); for(int i=0;i<NS;i++){ r.feed(x[i]); out[i]=r.get_output(); } break; }
  case 12:{ linear_least_square_fit<float,float> f; unsigned fs=ui(p0)%15, rs=ui(p1)%15;
    for(int i=0;i<15;i++){ if((unsigned)i==fs) f.forget_older_data(); if((unsigned)i==rs) f.reset(); f.add_value(x[2*i],x[2*i+1]);
      float a=0,b=0,va=0,vb=0; bool ok=f.evaluate(a,b,va,vb); out[5*i]=ok?1.0f:0.0f; out[5*i+1]=a; out[5*i+2]=b; out[5*i+3]=va; out[5*i+4]=vb; }
    out[75]=(float)f.get_count(); out[76]=f.get_mean_x(); out[77]=f.get_mean_y(); break; }
  case 13:{ char b[160]; char*s=b; to_ascii_n_decimals(p0, ui(p1)%12, s); *s=0; for(int i=0;b[i]&&i<127;i++) out[i]=(float)(unsigned char)b[i]; break; }
  case 14:{ char b[160]; my_ftoa(b,p0); for(int i=0;b[i]&&i<127;i++) out[i]=(float)(unsigned char)b[i]; break; }
  case 15:{ char b[160]; int32_t v; memcpy(&v,&p0,4); if(v==(int32_t)0x80000000) v=0; my_itoa(b,v); for(int i=0;b[i]&&i<127;i++) out[i]=(float)(unsigned char)b[i]; break; }
  case 16:{ char b[160]; char*s=b; int32_t v; memcpy(&v,&p0,4); format_integer(s,v); *s=0; for(int i=0;b[i]&&i<127;i++) out[i]=(float)(unsigned char)b[i]; break; }
  case 17:{ char b[160]; char*s=b; uint32_t v; memcpy(&v,&p0,4); utox(s,v,(uint8_t)(ui(p1)%9)); *s=0; for(int i=0;b[i]&&i<127;i++) out[i]=(float)(unsigned char)b[i]; break; }
  case 18:{ char b[100]; int n=0; for(;n<60&&x[n]!=0.0f;n++) b[n]=(char)(int)x[n]; b[n]=0; out[0]=my_atof(b); break; }
  case 19:{ char b[160]; char*s=b; uint32_t v; memcpy(&v,&p0,4); format_2_digits(s,v); *s=0; for(int i=0;b[i]&&i<127;i++) out[i]=(float)(unsigned char)b[i]; break; }
  case 21:{ char b[200]; memset(b,0,sizeof b); char*p=b; format_PLARD(p0,(char)('A'+ui(p1)%26),p); emit(b,out); break; }
  case 22:{ char b[200]; memset(b,0,sizeof b); char*p=b; format_PLARB(p0,p); emit(b,out); break; }
  case 23:{ char b[200]; memset(b,0,sizeof b); char*p=b; format_PLARA(p0,p2,x[1],p,x[0]>0.5f); emit(b,out); break; }
  case 24:{ char b[200]; memset(b,0,sizeof b); char*p=b; format_PLARW(p0,p2,(char)('A'+ui(p1)%5),p); emit(b,out); break; }
  case 25:{ char b[200]; memset(b,0,sizeof b); char*p=b; format_PLARV(p0,p2,x[2],x[0],x[1],p); emit(b,out); break; }
  case 26:{ char b[200]; memset(b,0,sizeof b); char*p=b; format_PLARS(p0,(parameter_type)(ui(p1)%5),p); emit(b,out); break; }
  case 27:{ char b[200]; memset(b,0,sizeof b); char*p=b; angle_format((double)p0+(double)p2*1e-7,'N','S',p,(ui(p1)&1)!=0); emit(b,out); break; }
  case 28: case 29:{ char b[300]; memset(b,0,sizeof b); char*p=b; D_GNSS_coordinates_t c{};
    c.latitude=(double)x[0]+(double)x[11]*1e-7; c.longitude=(double)x[1]+(double)x[12]*1e-7; c.GNSS_MSL_altitude=x[2];
    c.year=(uint8_t)ui(x[3]); c.month=(uint8_t)ui(x[4]); c.day=(uint8_t)ui(x[5]); c.hour=(uint8_t)ui(x[6]); c.minute=(uint8_t)ui(x[7]); c.second=(uint8_t)ui(x[8]);
    c.SATS_number=(uint8_t)ui(x[9]); c.sat_fix_type=(uint8_t)ui(x[10]); int32_t nb; memcpy(&nb,&x[13],4); c.nano=nb; int32_t gb; memcpy(&gb,&x[14],4); c.geo_sep_dm=(int16_t)gb;
    if(id==28) format_RMC(c,x[15],x[16],p); else format_GGA(c,p); emit(b,out); break; }
  case 30:{ char b[100]; int n=0; for(;n<60&&x[n]!=0.0f;n++) b[n]=(char)(int)x[n]; b[n]=0; out[0]=NMEA_checksum(b)?1.0f:0.0f; break; }
  case 20:{ char b[160]; int32_t v; memcpy(&v,&p0,4); itoa(v,b,(int)(ui(p1)%40)); for(int i=0;b[i]&&i<127;i++) out[i]=(float)(unsigned char)b[i]; break; }
  }
}
