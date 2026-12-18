#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/sensor.h>
#include <math.h>
#include "mc_param.h"

/** AS5600 I2C Encoder constants */
#define AS5600_SLAVE_ADDR               0x36
#define AS5600_ANGLE_REGISTER_H         0x0E
#define AS5600_PULSES_PER_REVOLUTION    4096.0f
#define AS5600_READING_MASK             0xFFF
#define LOW_SPEED_LOOP_DOWNSAMPLING     50

#define DEG_TO_RAD_CONVERSION_FACTOR 0.017453f
#define PI_CONSTANT_APPROX 3.141592f

struct rotor_position_angle
{
    float angle_mech_deg; /* Rotor mechanical angle relative to initial offset (offset arbitrarly chosen), in degrees */
    float angle_mech_rad; /* Rotor mechanical angle relative to initial offset (offset arbitrarly chosen), in radians */
    float angle_magFlux_rad; /* Rotor electrical angle for finding direction of rotor magnetic flux, in radians */
};

uint16_t read_as5600_encoder(const struct device* i2c_bus);
int32_t get_rotor_angles(const struct device* i2c_encoder, struct rotor_position_angle* angles);

