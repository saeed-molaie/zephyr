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