/* Shim fuer das Uebersetzen der CMSIS-Dateien auf dem Host (ersetzt Core/Inc/embedded_math.h). */
#ifndef INC_EMBEDDED_MATH_H_
#define INC_EMBEDDED_MATH_H_
#include <math.h>
#include <stdint.h>
#include "arm_math_types.h"
#include "fast_math_functions.h"
#define SQRT(x) sqrtf(x)
#endif
