#include "adc_mc_sensing.h"
#include "timer_mc_pwm.h"
#include "gpio_mc_inverterCtrl.h"

int8_t calibrate_adc_phase_current_startup(const struct device* adc1, 
                                        const struct device* tim1,
                                        struct adc_sequence* adc1_inj_seq,
                                        uint16_t* adc1_buffer_inj,  
                                        struct adc_current_meas_offset* adc_offset)
{
    struct three_phase_pwm_param pwm_for_curr_measure_calib;
    pwm_for_curr_measure_calib.periodCh1PhaseU_ns = CALIBRATION_PWM_PERIOD;
    pwm_for_curr_measure_calib.periodCh2PhaseV_ns = CALIBRATION_PWM_PERIOD;
    pwm_for_curr_measure_calib.periodCh3PhaseW_ns = CALIBRATION_PWM_PERIOD;
    pwm_for_curr_measure_calib.pulseCh1PhaseU_ns = CALIBRATION_PWM_DUTY;
    pwm_for_curr_measure_calib.pulseCh2PhaseV_ns = CALIBRATION_PWM_DUTY;
    pwm_for_curr_measure_calib.pulseCh3PhaseW_ns = CALIBRATION_PWM_DUTY;

    if(three_phase_motor_pwm_set(tim1, &pwm_for_curr_measure_calib, false) < 0)
    {
        printf("3-phase Motor pwm set failed.\n");
        return -1;
    }

    if(adc_read(adc1, adc1_inj_seq) != 0)
    {
        return -1;
    }
    adc_offset->adc_phase_u = adc1_buffer_inj[0];
    adc_offset->adc_phase_v = adc1_buffer_inj[1];
    return 0;
}

int8_t config_mc_sensing(const struct device* adc1, const struct device* tim1, struct adc_param* param)
{
    struct adc_sequence_options adc_ops;
    
    param->adc1_ch1_cfg = (struct adc_channel_cfg)ADC_CHANNEL_CFG_DT(DT_NODELABEL(adc1_ch1));
    param->adc1_ch2_cfg = (struct adc_channel_cfg)ADC_CHANNEL_CFG_DT(DT_NODELABEL(adc1_ch2));
    param->adc1_ch7_cfg = (struct adc_channel_cfg)ADC_CHANNEL_CFG_DT(DT_NODELABEL(adc1_ch7));
    param->adc1_ch8_cfg = (struct adc_channel_cfg)ADC_CHANNEL_CFG_DT(DT_NODELABEL(adc1_ch8));

    // Injected conversion for phase current
    param->adc1_inj_seq.channels = BIT(1) | BIT(7);
    param->adc1_inj_seq.buffer = param->adc1_buffer_inj;
    param->adc1_inj_seq.buffer_size = sizeof(param->adc1_buffer_inj);
    param->adc1_inj_seq.resolution = DT_PROP(DT_NODELABEL(adc1_ch1), zephyr_resolution);
    param->adc1_inj_seq.priority = STM32_INJ_SEQ_PRIORITY; // higher priority because we need injected conv done first.

    // Regular conversion for VBUS and temprature sensor
    param->adc1_reg_seq.channels = BIT(2) | BIT(8);
    param->adc1_reg_seq.buffer = param->adc1_buffer_reg;
    param->adc1_reg_seq.buffer_size = sizeof(param->adc1_buffer_reg);
    param->adc1_reg_seq.resolution = DT_PROP(DT_NODELABEL(adc1_ch2), zephyr_resolution);
    param->adc1_reg_seq.priority = STM32_REG_SEQ_PRIORITY; 

    if(adc_channel_setup(adc1, &(param->adc1_ch1_cfg)) != 0 || adc_channel_setup(adc1, &(param->adc1_ch2_cfg)) != 0 || 
       adc_channel_setup(adc1, &(param->adc1_ch7_cfg)) != 0 || adc_channel_setup(adc1, &(param->adc1_ch8_cfg)) != 0)
    {
        return -1;
    }

#if 1 // debuging why TIM1 trigger not occuring
    /* Get phase voltage when the motor is not energized */
    calibrate_adc_phase_current_startup(adc1, 
                                        tim1,
                                        &(param->adc1_inj_seq),
                                        param->adc1_buffer_inj, 
                                        &(param->adc_offset));

#endif       

    return 0;
}

int8_t get_motor_3phase_current(const struct device* adc1, 
                             struct adc_param* adc_config_param, 
                             struct motor_3phase_current_measured* iuvw)
{
    float vPhase_u = 0, vPhase_v = 0;
    float iu = 0, iv = 0, iw = 0;

    if(adc_read(adc1, &(adc_config_param->adc1_inj_seq)) != 0)
    {
        return -1;
    }

    vPhase_u = ((int32_t)adc_config_param->adc1_buffer_inj[0] - (int32_t)adc_config_param->adc_offset.adc_phase_u)*(STM32_NUCLEO_BOARD_EXTERNAL_VDDREFP)*(1/ADC_RES_12B);
    vPhase_v = ((int32_t)adc_config_param->adc1_buffer_inj[1] - (int32_t)adc_config_param->adc_offset.adc_phase_v)*(STM32_NUCLEO_BOARD_EXTERNAL_VDDREFP)*(1/ADC_RES_12B);

    iuvw->iu = vPhase_u / (IHM07M1_RESISTANCE_PHASE_U * IHM07M1_EXTERNAL_OPAMP_GAIN);
    iuvw->iv = vPhase_v / (IHM07M1_RESISTANCE_PHASE_V * IHM07M1_EXTERNAL_OPAMP_GAIN);
    iuvw->iw = -1*(iuvw->iu + iuvw->iv); 

    return 0;
}

int8_t get_inverter_vbus_and_temp(const struct device* adc1,
                               struct adc_param* adc_config_param,  
                               struct inverter_vbus_temp_measured* vBusTemp)
{
    uint16_t ntc_10K_r19 = 0;
    float vtemp = 0;
    float32_t ln_ratio = 0; 
    float32_t resistance_ratio = 0;

    if(adc_read(adc1, &(adc_config_param->adc1_reg_seq)) != 0)
    {
        return -1;
    }

    vBusTemp->vbus = ((adc_config_param->adc1_buffer_reg[0])*(STM32_NUCLEO_BOARD_EXTERNAL_VDDREFP)*(1/ADC_RES_12B))/IHM07M1_VBUS_VOLTAGE_DIVIDER;

    /* Calculate temp from voltage measured around the thermistor - voltage divider as seen on the IHM07M1 schematic on ST.com */
    vtemp = (adc_config_param->adc1_buffer_reg[1])*(STM32_NUCLEO_BOARD_EXTERNAL_VDDREFP)*(1/ADC_RES_12B);

    /* Convert resistance to temperature */
    ntc_10K_r19 = IHM07M1_TEMPERATURE_FEEDBACK_R20 *((IHM07M1_TEMPERATURE_FEEDBACK_VOLTAGE / vtemp) - 1.0f);
    resistance_ratio = ntc_10K_r19/IHM07M1_NTC_RESISTANCE;
    arm_vlog_f32(&resistance_ratio, &ln_ratio, 1);
    vBusTemp->temp_celsius  = (1.0f / (1.0f/IHM07M1_NTC_STANDARD_TEMPERATURE + (ln_ratio)/IHM07M1_NTC_RESISTANCE_BETA_COEFFCIENT)) - 273.15f;

    return 0;
}