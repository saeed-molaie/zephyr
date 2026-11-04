#include "gpio_mc_inverterCtrl.h"

void config_mc_inverter(bool inverter_enable)
{
    struct gpio_dt_spec pwr;
    struct gpio_dt_spec en1;
    struct gpio_dt_spec en2;
    struct gpio_dt_spec en3;

    pwr = (struct gpio_dt_spec)GPIO_DT_SPEC_GET(DT_NODELABEL(inverter_enable_pwr), gpios);
    en1 = (struct gpio_dt_spec)GPIO_DT_SPEC_GET(DT_NODELABEL(inverter_enable1), gpios);
    en2 = (struct gpio_dt_spec)GPIO_DT_SPEC_GET(DT_NODELABEL(inverter_enable2), gpios);
    en3 = (struct gpio_dt_spec)GPIO_DT_SPEC_GET(DT_NODELABEL(inverter_enable3), gpios);

    gpio_pin_configure_dt(&(pwr), GPIO_OUTPUT_INACTIVE);
    gpio_pin_configure_dt(&(en1), GPIO_OUTPUT_INACTIVE);
    gpio_pin_configure_dt(&(en2), GPIO_OUTPUT_INACTIVE);
    gpio_pin_configure_dt(&(en3), GPIO_OUTPUT_INACTIVE);

    if(inverter_enable)
    {
        /* Enable the L6230 inverter and all the phases */
        gpio_pin_set_dt(&(pwr), 1);
        gpio_pin_set_dt(&(en1), 1);
        gpio_pin_set_dt(&(en2), 1);
        gpio_pin_set_dt(&(en3), 1);
    } else 
    {
        /* Disable the L6230 inverter and all the phases */
        gpio_pin_set_dt(&(pwr), 0);
        gpio_pin_set_dt(&(en1), 0);
        gpio_pin_set_dt(&(en2), 0);
        gpio_pin_set_dt(&(en3), 0);
    }
}