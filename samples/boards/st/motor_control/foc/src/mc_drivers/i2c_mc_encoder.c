#include "i2c_mc_encoder.h"

uint16_t read_as5600_encoder(const struct device* i2c_bus)
{
	uint16_t raw;
	uint8_t read_data[2] = {0, 0};
	uint8_t angle_reg = AS5600_ANGLE_REGISTER_H;
    uint8_t status;
    uint8_t agc;

    i2c_reg_read_byte(i2c_bus, 0x36, 0x1A, &agc);

    printk("AGC = %u\n", agc);

    i2c_reg_read_byte(i2c_bus, 0x36, 0x0B, &status);

    printk("status = 0x%02X\n", status);

	/* gets the raw position from encoder */
	int32_t err = i2c_write_read(i2c_bus,
							AS5600_SLAVE_ADDR,
							&angle_reg,
							1,
							&read_data,
							sizeof(read_data));

	if (err) {
		return 0xFFFF;
	}

	raw = ((uint16_t)read_data[0] << 8) | read_data[1];

	/* wrap to its maximum value */
	if (raw > (uint16_t)(AS5600_PULSES_PER_REVOLUTION - 1)) {
		raw = (uint16_t)(AS5600_PULSES_PER_REVOLUTION - 1);
	}

	return raw;
}

int32_t get_rotor_angles(const struct device* i2c_encoder, struct rotor_position_angle* rotor)
{
	int ret = 0;
	float angle_deg = 0;
	struct sensor_value angle_raw = {0};

    ret = sensor_sample_fetch(i2c_encoder);
    if (ret < 0) {
        printk("sample fetch failed: %d\n", ret);
        return ret;
    }
        
    if(sensor_channel_get(i2c_encoder, SENSOR_CHAN_ROTATION, &angle_raw) < 0)
    {
        return -1;
    }
	rotor->angle_mech_deg = sensor_value_to_float(&angle_raw);
	rotor->angle_mech_rad = rotor->angle_mech_deg*DEG_TO_RAD_CONVERSION_FACTOR;
	rotor->angle_magFlux_rad = fmodf((rotor->angle_mech_rad*BLDC_GIMBAL_MOTOR_2804_POLE_PAIRS), 2.0f * PI_CONSTANT_APPROX); // float modulus operator Keeps angle between 0-2pi (one electrical rev)
	return 0;
}