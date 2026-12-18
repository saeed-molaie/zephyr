cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(my_app)

target_sources(app PRIVATE 
                src/main.c
                src/mc_drivers/timer_mc_PWM.c
                src/mc_drivers/gpio_mc_inverterCtrl.c
                src/mc_drivers/adc_mc_sensing.c
                src/mc_drivers/i2c_mc_encoder.c
                src/mc_drivers/foc.c
                src/mc_drivers/math_mc_accelerator_abstraction.c)
