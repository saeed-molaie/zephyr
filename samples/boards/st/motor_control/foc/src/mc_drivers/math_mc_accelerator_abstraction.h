#ifndef MATH_MC_ACCELERATOR_ABSTRACTION_H
#define MATH_MC_ACCELERATOR_ABSTRACTION_H

#if defined(CORDIC_BASE)
#include "stm32g4xx_hal_cordic.h"
#include "stm32g4xx_ll_cordic.h"
#else 
#include <arm_math.h>
#endif


float hw_accel_cos(const float *const angle);
float hw_accel_sin(const float *const angle);

#endif // MATH_MC_ACCELERATOR_ABSTRACTION_H
