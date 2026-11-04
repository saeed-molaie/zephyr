#include <zephyr/drivers/i2c.h>

/** AS5600 I2C Encoder constants */
#define AS5600_SLAVE_ADDR               0x36
#define AS5600_ANGLE_REGISTER_H         0x0E
#define AS5600_PULSES_PER_REVOLUTION    4096.0f
#define AS5600_READING_MASK             0xFFF
#define LOW_SPEED_LOOP_DOWNSAMPLING     50

uint16_t read_as5600_encoder(const struct device* i2c_bus);
