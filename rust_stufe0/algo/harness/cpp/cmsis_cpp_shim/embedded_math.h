// Platform math for building the library outside the sensor firmware (CI).
// The firmware uses CMSIS-DSP functions here; the standard library is used instead.
#ifndef INC_EMBEDDED_MATH_H_
#define INC_EMBEDDED_MATH_H_

#include <math.h>
#include <stdint.h>
#include <float.h>
#include <assert.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define ftype float
typedef float float32_t;

#define ZERO 0.0f
#define ONE 1.0f
#define TWO 2.0f
#define HALF 0.5f
#define QUARTER 0.25f
#define M_PI_F 3.14159265358979323846f
#define EPSILON 1e-12f

#define SQR(x) ((x)*(x))
#define SQRT(x) sqrtf(x)  /* Firmware: vsqrt.f32 (IEEE, bitgleich) */
#define COS(x) arm_cos_f32(x)
#define SIN(x) arm_sin_f32(x)
#define ASIN(x) my_asinf(x)


extern "C" {
float arm_sin_f32(float x);
float arm_cos_f32(float x);
int arm_atan2_f32(float y, float x, float *result);
}
float my_asinf(float);
// ATAN2 wie in Core/Inc/embedded_math.h; result mit 0 vorbelegt (Original: uninitialisiert)
inline float ATAN2( float y, float x)
{
  if( (FP_ZERO == fpclassify( x)) && (FP_ZERO == fpclassify( y)) )
    return ZERO;
  float result = 0.0f;
  (void)arm_atan2_f32( y, x, &result);
  return result;
}

template <typename type> type CLIP( type x, type min, type max)
{
  return x < min ? min : x > max ? max : x;
}

#endif /* INC_EMBEDDED_MATH_H_ */
