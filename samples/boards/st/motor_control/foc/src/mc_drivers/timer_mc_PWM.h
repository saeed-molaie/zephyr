#ifndef TIMER_MC_PWM_H_
#define TIMER_MC_PWM_H_

#include <zephyr/drivers/pwm.h>
#include <stm32_ll_tim.h>

#define CALIBRATION_PWM_PERIOD 31247.0f
#define CALIBRATION_PWM_DUTY (CALIBRATION_PWM_PERIOD/2)

struct three_phase_pwm_param
{
    float periodCh1PhaseU;
    float periodCh2PhaseV;
    float periodCh3PhaseW;
    float periodCh4_ADCTrigger;
    float pulseCh1PhaseU;
    float pulseCh2PhaseV; 
    float pulseCh3PhaseW;
    float pulseCh4_ADCTrigger;
};

int32_t config_mc_pwm_timer1_stm32_LL(const struct device *tim1);
int32_t three_phase_motor_pwm_set(const struct device* dev, const struct three_phase_pwm_param* pwm, bool inverter_enable);

#endif // TIMER_MC_H_