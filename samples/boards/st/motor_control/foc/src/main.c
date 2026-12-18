#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>

#include "mc_drivers/foc.h"

int main(void)
{
    int ret = 0;
    struct adc_param adc_config_param = {0};
   
    const struct device* adc1 = DEVICE_DT_GET(DT_NODELABEL(adc1));
    if(!device_is_ready(adc1))
    {
        return -1;
    }

    const struct device* tim1 = DEVICE_DT_GET(DT_NODELABEL(tim1_pwm));
    if(!device_is_ready(tim1))
    {
        return -1;
    }

    const struct device* i2c_encoder = DEVICE_DT_GET(DT_NODELABEL(encoder_as5600));
    if(!device_is_ready(i2c_encoder))
    {
        return -1;
    }

#if 0
    const struct device* i2c_bus = DEVICE_DT_GET(DT_NODELABEL(i2c1));
    if(!device_is_ready(i2c_bus))
    {
        return -1;
    }
#endif

     config_mc_pwm_timer1_stm32_LL(tim1);

     if(config_mc_sensing(adc1, tim1, &adc_config_param) < 0)
     {
        return -1;
     }

#if 1 // NOT testing

    ret = foc_algorithm_loop(tim1, i2c_encoder, adc1, &adc_config_param);
    if(ret < 0)
    {
        printk("FOC loop failed.\n");
        return -1;
    }
#else 

#if 1
    struct rotor_position_angle rotor_angles = {0};
    struct three_phase_pwm_param test_pwm = {0};
    
    float vbus = 0, vtemp = 0;
    struct motor_3phase_current_measured iuvw = {0};
    struct inverter_vbus_temp_measured vBusTemp = {0};

    get_rotor_angles(i2c_encoder, &rotor_angles);

#else
    read_as5600_encoder(i2c_bus);
#endif

    if(get_inverter_vbus_and_temp(adc1, &adc_config_param, &vBusTemp) < 0)
    {
        return -1;
    }

#if 1 // debuging why TIM1 trigger not occuring
    get_motor_3phase_current(adc1, &adc_config_param, &iuvw);
#endif

    test_pwm.periodCh1PhaseU_ns = CALIBRATION_PWM_PERIOD;
    test_pwm.periodCh2PhaseV_ns = CALIBRATION_PWM_PERIOD;
    test_pwm.periodCh3PhaseW_ns = CALIBRATION_PWM_PERIOD;
    test_pwm.pulseCh1PhaseU_ns = CALIBRATION_PWM_DUTY;
    test_pwm.pulseCh2PhaseV_ns = CALIBRATION_PWM_DUTY;
    test_pwm.pulseCh3PhaseW_ns = CALIBRATION_PWM_DUTY;
    
    ret = three_phase_motor_pwm_set(tim1, &test_pwm, true);
    if(ret < 0)
    {
        printf("3-phase Motor pwm set failed.\n");
        return -1;
    }

#endif 

    while(1)
    {
        k_sleep(K_SECONDS(1));
    }

    return 0;
}






