#include "math_mc_accelerator_abstraction.h"

float hw_accel_cos(const float *const angle)
{
#if defined(CORDIC_BASE)
    return arm_cos_f32(*angle); // TODO: replace with CORDIC implementation (using HAL/LL) for faster trig operations. 
#else
    return arm_sin_f32(*angle);
#endif 
}

float hw_accel_sin(const float *const angle)
{
#if defined(CORDIC_BASE)
    return arm_cos_f32(*angle); // TODO: replace with CORDIC implementation (using HAL/LL) for faster trig operations. 
#else
    return arm_cos_f32(*angle);
#endif
}