// C++-Referenz: Original-Header aus sw_stm32/lib/Generic_Algorithms, unveraendert eingebunden.
#include "quaternion.h"
typedef quaternion<float> Q;
typedef vector<float,3> V3;
typedef vector<float,4> V4;
typedef matrix<float,3> M3;

static Q mk(const float *p){ Q q; for(int i=0;i<4;i++) q[i]=p[i]; return q; }
static void out(const Q&q, float*o){ for(int i=0;i<4;i++) o[i]=q[i]; }
static V3 v3(const float*p){ return V3(p); }
static void ov3(const V3&v,float*o){ for(int i=0;i<3;i++) o[i]=v[i]; }
static M3 m3(const float*p){ return M3(p); }

extern "C" {
void r_q_normalize(const float*q,float*o){ Q a=mk(q); a.normalize(); out(a,o); }
void r_q_to_euler(const float*q,float*o){ Q a=mk(q); eulerangle<float> e=a; o[0]=e.roll;o[1]=e.pitch;o[2]=e.yaw; }
float r_q_north(const float*q){ return mk(q).get_north(); }
float r_q_east(const float*q){ return mk(q).get_east(); }
float r_q_down(const float*q){ return mk(q).get_down(); }
float r_q_heading(const float*q){ return mk(q).get_heading(); }
void r_q_rotate(const float*q,float p,float qq,float r,float*o){ Q a=mk(q); a.rotate(p,qq,r); out(a,o); }
void r_q_from_rotvec(const float*r,float*o){ Q a; V3 v=v3(r); a.from_rotation_vector(v); out(a,o); }
void r_q_from_euler(float p,float q,float r,float*o){ Q a; a.from_euler(p,q,r); out(a,o); }
void r_q_rotmat(const float*q,float*m){ Q a=mk(q); M3 mm; a.get_rotation_matrix(mm); for(int i=0;i<3;i++)for(int k=0;k<3;k++) m[3*i+k]=mm.e[i][k]; }
void r_q_mul(const float*a,const float*b,float*o){ Q x=mk(a),y=mk(b); Q z=x*y; out(z,o); }
void r_q_from_matrix(const float*m,float*o){ M3 mm=m3(m); Q a; a.from_rotation_matrix(mm); out(a,o); }
void r_q_inverse(const float*q,float*o){ Q a=mk(q); Q b=a.inverse(); out(b,o); }

float r_v_abs(const float*a){ return v3(a).abs(); }
float r_v_dot(const float*a,const float*b){ V3 x=v3(a),y=v3(b); return x.scalar_multiply(y); }
void  r_v_cross(const float*a,const float*b,float*o){ V3 x=v3(a),y=v3(b); ov3(x.vector_multiply(y),o); }
void  r_v_elem(const float*a,const float*b,float*o){ V3 x=v3(a),y=v3(b); ov3(x.element_wise_multiply(y),o); }
void  r_v_normalize(const float*a,float*o){ V3 x=v3(a); x.normalize(); ov3(x,o); }
void  r_v_scale(const float*a,float s,float*o){ V3 x=v3(a); ov3(x*s,o); }
void  r_v_add(const float*a,const float*b,float*o){ V3 x=v3(a),y=v3(b); ov3(x+y,o); }
void  r_v_sub(const float*a,const float*b,float*o){ V3 x=v3(a),y=v3(b); ov3(x-y,o); }
float r_v4_abs(const float*a){ V4 x(a); return x.abs(); }
void  r_m_mulvec(const float*m,const float*v,float*o){ M3 mm=m3(m); V3 x=v3(v); ov3(mm*x,o); }
void  r_m_revmap(const float*m,const float*v,float*o){ M3 mm=m3(m); V3 x=v3(v); ov3(mm.reverse_map(x),o); }
void  r_m_transpose(const float*m,float*o){ M3 mm=m3(m); mm.transpose(); for(int i=0;i<3;i++)for(int k=0;k<3;k++) o[3*i+k]=mm.e[i][k]; }
}
