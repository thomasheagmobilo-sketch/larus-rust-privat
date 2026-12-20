#include "fast_math_functions.h"
float my_asinf(float);
extern "C" {
float r_arm_sin(float x){ return arm_sin_f32(x); }
float r_arm_cos(float x){ return arm_cos_f32(x); }
// Rueckgabe: Status (0 = ok, -4 = NaN/Inf); result nur bei Status 0 gueltig
int r_arm_atan2(float y, float x, float *res){ return (int)arm_atan2_f32(y, x, res); }
float r_my_asinf(float x){ return my_asinf(x); }
}
