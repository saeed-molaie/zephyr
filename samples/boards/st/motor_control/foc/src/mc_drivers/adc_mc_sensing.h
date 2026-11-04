#ifndef ADC_MC_SENSING_H_
#define ADC_MC_SENSING_H_

#include <zephyr/drivers/adc.h>
#include <arm_math.h>

#define STM32_NUCLEO_BOARD_EXTERNAL_VDDREFP 3.25f
#define ADC_RES_12B 4095.0f
#define IHM07M1_VBUS_VOLTAGE_DIVIDER 0.0522f 
#define IHM07M1_TEMPERATURE_FEEDBACK_R20 4700 //OHMS
#define IHM07M1_TEMPERATURE_FEEDBACK_VOLTAGE 3.3f
#define IHM07M1_RESISTANCE_PHASE_U 0.33f //OHMS
#define IHM07M1_RESISTANCE_PHASE_V 0.33f //OHMS
#define IHM07M1_EXTERNAL_OPAMP_GAIN 1.53 // Calculate external OPAMP gain - see IHM07M1 schematic on ST.com.

#define IHM07M1_NTC_STANDARD_TEMPERATURE 298.15f // Unit Kelvin (25 deg)
#define IHM07M1_NTC_RESISTANCE 10000.0f // OHMS
#define IHM07M1_NTC_RESISTANCE_BETA_COEFFCIENT 3950.0f

// TODO: make this def global so it can be used by other source files
#define STM32_REG_SEQ_PRIORITY	0U // same as adc_stm32.c defs.  
#define STM32_INJ_SEQ_PRIORITY	1U // same as adc_stm32.c defs.

struct motor_3phase_current_measured 
{
    float iu;
    float iv;
    float iw;
};

struct adc_current_meas_offset
{
    uint32_t adc_phase_u;
    uint32_t adc_phase_v;
};

struct adc_param
{
    struct adc_channel_cfg adc1_ch1_cfg;
    struct adc_channel_cfg adc1_ch2_cfg;
    struct adc_channel_cfg adc1_ch7_cfg;
    struct adc_channel_cfg adc1_ch8_cfg;
    struct adc_sequence adc1_inj_seq;
    struct adc_sequence adc1_reg_seq;
    struct adc_current_meas_offset adc_offset;
    uint16_t adc1_buffer_inj[2];
    uint16_t adc1_buffer_reg[2];
};

struct inverter_vbus_temp_measured
{
    float vbus;
    float temp_celsius;
};

int32_t config_mc_sensing(const struct device* adc1, const struct device* tim1, struct adc_param* param);

int32_t calibrate_adc_phase_current_startup(const struct device* adc1, 
                                        const struct device* tim1,
                                        struct adc_sequence* adc1_inj_seq,
                                        uint16_t* adc1_buffer_inj,  
                                        struct adc_current_meas_offset* adc_offset);

int32_t get_motor_3phase_current(const struct device* adc1, 
                             struct adc_param* adc_config_param, 
                             struct motor_3phase_current_measured* iuvw);

int32_t get_inverter_vbus_and_temp(const struct device* adc1,
                               struct adc_param* adc_config_param,  
                               struct inverter_vbus_temp_measured* vBusTemp);

#endif // ADC_SENSING_H_