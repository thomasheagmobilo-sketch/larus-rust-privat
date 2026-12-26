// wie Core/Inc/embedded_math.h; vsqrt.f32 = sqrtf
#pragma once
#include <math.h>
#include <stdint.h>
#include "embedded_memory.h"
#include "arm_math_types.h"
#define M_PI_F 3.14159265358979323846f
#ifndef PI
#define PI 3.1415926535897932384626433832795f
#endif
#define ZERO 0.0f
#define ONE 1.0f
#define TWO 2.0f
#define HALF 0.5f
#define QUARTER 0.25f
#define EPSILON 1e-12f
#define SQR(x) ((x)*(x))
#define SQRT(x) sqrtf(x)
extern "C" float32_t arm_sin_f32( float32_t x);
extern "C" float32_t arm_cos_f32( float32_t x);
extern "C" arm_status arm_atan2_f32( float32_t y, float32_t x, float32_t *result);
#define COS(x) arm_cos_f32(x)
#define SIN(x) arm_sin_f32(x)
inline float ATAN2( float y, float x)
{
  if( fpclassify( x) == FP_ZERO && fpclassify( y) == FP_ZERO) return ZERO;
  float result = 0.0f;
  (void)arm_atan2_f32( y, x, &result);
  return result;
}
