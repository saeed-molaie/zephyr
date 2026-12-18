#include "timer_mc_PWM.h"
#include "gpio_mc_inverterCtrl.h"

int32_t three_phase_motor_pwm_set(const struct device* dev, const struct three_phase_pwm_param* pwm, bool inverter_enable)
{
    int32_t ret;

    config_mc_inverter(inverter_enable);

    ret = pwm_set(dev, 1, pwm->periodCh1PhaseU_ns, pwm->pulseCh1PhaseU_ns, PWM_POLARITY_NORMAL);
    if(ret < 0)
    {
        return -1;
    }
    
    ret = pwm_set(dev, 2, pwm->periodCh2PhaseV_ns, pwm->pulseCh2PhaseV_ns, PWM_POLARITY_NORMAL);
    if(ret < 0)
    {
        return -1;
    }
    
    ret = pwm_set(dev, 3, pwm->periodCh3PhaseW_ns, pwm->pulseCh3PhaseW_ns, PWM_POLARITY_NORMAL);
    if(ret < 0)
    {
        return -1;
    }

    return 0;
}

int32_t config_mc_pwm_timer1_stm32_LL(const struct device *tim1)
{
    int32_t err;
	uint64_t period_cycles;
	uint64_t cycles_per_sec;
	uint64_t pulse_cycles;

    /* Counter settings */
    TIM1->RCR = 1; /* Repetition counter 1 means UE occurs 2 PWM periods (1 full PWM cycle for center aligned mode 1) */
    TIM1->CR1 &= ~TIM_CR1_CKD; /* Reset CKD */
    TIM1->CR1 |= TIM_CLOCKDIVISION_DIV2; /* Configure internal clock divison for slowing clock down for break sensitvity */

    /* Break input config */
    TIM1->BDTR |= (3U << TIM_BDTR_BKF_Pos);  /* BKF = 3 */
    TIM1->BDTR |= TIM_BDTR_BKP;; /* Break polarity HIGH */
    TIM1->BDTR &= ~TIM_BDTR_BKBID; /* BKBID = 0. Break source is external digital input BKIN */
    TIM1->BDTR &= ~TIM_BDTR_BKDSRM; /* BKDSRM = 0. No bidirectional disarming mode */
    //TIM1->BDTR |= TIM_BDTR_BKE; /* Enable BRK1 */      /////////////////NOTE: disabled until pin PA6 is held low externally.
    TIM1->BDTR |= TIM_BDTR_MOE; /* Ensure outputs enabled */

    /* PWM generation channel configuration */
    TIM1->CCMR1 |= TIM_CCMR1_OC1PE; /* Enable output compare preload (shadow register) for channel 1 */
    TIM1->CCMR1 |= TIM_CCMR1_OC2PE; /* Enable output compare preload (shadow register) for channel 2 */
    TIM1->CCMR2 |= TIM_CCMR2_OC3PE; /* Enable output compare preload (shadow register) for channel 3 */
    TIM1->CCMR2 |= TIM_CCMR2_OC4PE; /* Enable output compare preload (shadow register) for channel 4 */
    
    TIM1->CCMR1 &= ~(TIM_CCMR1_OC1FE | TIM_CCMR1_OC2FE); /* Disable fast mode for ch 1 and 2*/
    TIM1->CCMR2 &= ~(TIM_CCMR2_OC3FE | TIM_CCMR2_OC4FE); /* Disable fast mode for ch3 and ch4 */
    TIM1->CR2 &= ~(TIM_CR2_OIS1 | TIM_CR2_OIS2 |TIM_CR2_OIS3 | TIM_CR2_OIS4); /* idle state is reset */

    /* TRGO setup for triggering ADC1 during each PWM cycle */
    LL_TIM_OC_SetMode(TIM1, LL_TIM_CHANNEL_CH4, LL_TIM_OCMODE_PWM2);

    err = pwm_get_cycles_per_sec(tim1, 4, &cycles_per_sec);
	if (err < 0) {
		return err;
	}
    
    pulse_cycles = (CALIBRATION_PWM_DUTY * cycles_per_sec) / NSEC_PER_SEC;
	if (pulse_cycles > UINT32_MAX) {
		return -ENOTSUP;
	}

    LL_TIM_OC_SetCompareCH4(TIM1, pulse_cycles/2);
    LL_TIM_SetTriggerOutput(TIM1, LL_TIM_TRGO_OC4REF);
    LL_TIM_GenerateEvent_UPDATE(TIM1);
    LL_TIM_CC_EnableChannel(TIM1, LL_TIM_CHANNEL_CH4);
}