#ifndef FOC_H
#define FOC_H

#include "gpio_mc_inverterCtrl.h"
#include "math_mc_accelerator_abstraction.h"
#include "adc_mc_sensing.h"
#include "mc_param.h"
#include "timer_mc_PWM.h"
#include "i2c_mc_encoder.h"

#define SQRT_3_LOOKUP_VAL 1.73205f
#define SQRT_3_DIV_2_LOOKUP_VAL 0.866025f

struct dq_frame_parameters
{
    float id;
    float iq;
    float vd;
    float vq;
};

struct alpha_beta_frame_parameters
{
    float valpha;
    float vbeta;
};

void get_idq_clarke_park_transformation(const float *const angle, 
                                        const struct motor_3phase_current_measured* const uwv_frame, 
                                        struct dq_frame_parameters* const dq_frame);

void get_valpha_vbeta_inverse_park_transformation(const float *const angle, 
                                                  const struct dq_frame_parameters* const dq_frame, 
                                                  struct alpha_beta_frame_parameters* const alpBet_frame);

int8_t get_svm_hexagon_sector_num(const struct alpha_beta_frame_parameters* const alpBet_frame);

int8_t space_vector_modulation_pwm(const struct device* timer1, 
                                   const struct alpha_beta_frame_parameters* const alpBet_frame);

int8_t foc_algorithm_loop(const struct device* timer1, const struct device* i2c_encoder, 
                          const struct device* adc1, struct adc_param* adc_config_param);

void dq_frame_PI_control_system(struct dq_frame_parameters* dq_frame, 
                                 float kp, float ki, float* iq_ref , float* id_ref);

#endif // FOC_H