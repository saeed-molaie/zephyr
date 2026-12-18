#ifndef MOTOR_PARAM_H
#define MOTOR_PARAM_H 

#define BLDC_GIMBAL_MOTOR_2804_POLE_PAIRS 7
#define BLDC_GIMBAL_MOTOR_2804_WINDING_RESISTANCE 0.3f // TODO: placeholder, need to verify or porfile
#define BLDC_GIMBAL_MOTOR_2804_WINDING_INDUCTANCE 0.3f // TODO: placeholder, need to verify or porfile

#define PWM_FREQ 20000 
#define PWM_PERIOD_NS (1/PWM_FREQ)*1000000000

#define VDC_VOLTS 12 

#endif // MOTOR_PARAM_H