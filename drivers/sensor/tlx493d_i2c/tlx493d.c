/*
 * Copyright (c) 2024
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT infineon_tlx493d_i2c

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "tlx493d.h"

LOG_MODULE_REGISTER(tlx493d_i2c, CONFIG_SENSOR_LOG_LEVEL);

uint8_t calculate_parity_bit(const uint32_t data) {
    return __builtin_popcount(data) % 2;
}

static int tlx493d_i2c_read_registers(const struct device *dev)
{
    const struct tlx493d_i2c_config *config = dev->config;
    struct tlx493d_i2c_data *data = dev->data;
    int ret;

    ret = i2c_burst_read_dt(&config->i2c, 0x00, data->rx.value, 10);
    if (ret < 0) {
        LOG_ERR("Failed to read registers: %d", ret);
        return ret;
    }
        
    return 0;
}

static int tlx493d_i2c_write_registers(const struct device *dev)
{
    const struct tlx493d_i2c_config *config = dev->config;
    struct tlx493d_i2c_data *data = dev->data;
    int ret;

    ret = i2c_write_dt(&config->i2c, (uint8_t *)&data->tx.value, 4);
    if (ret < 0) {
        LOG_ERR("Failed to write registers: %d", ret);
        return ret;
    }

    return 0;
}

static int tlx493d_i2c_sample_fetch(const struct device *dev, enum sensor_channel chan)
{
	struct tlx493d_i2c_data *data = dev->data;
	const struct tlx493d_i2c_config *config = dev->config;
	int ret;

	k_mutex_lock(&data->lock, K_FOREVER);

	ret = tlx493d_i2c_read_registers(dev);
	if (ret < 0) {
		return ret;
	}

	k_mutex_unlock(&data->lock);

	/* A1B6: Regs 0-2 = MSB (8 bits each), Reg 4 = BX/BY LSB, Reg 5 = BZ LSB */
	uint8_t bx_msb = data->rx.regs.bx_msb;
	uint8_t by_msb = data->rx.regs.by_msb;
	uint8_t bz_msb = data->rx.regs.bz_msb;
	uint8_t bx_lsb = data->rx.regs.reg4.bits.bx_lsb;
	uint8_t by_lsb = data->rx.regs.reg4.bits.by_lsb;
	uint8_t bz_lsb = data->rx.regs.reg5.bits.bz_lsb;
	
	/* Combine MSB and LSB into 12-bit signed values */
	data->x = (int16_t)((bx_msb << 4) | bx_lsb);
	data->y = (int16_t)((by_msb << 4) | by_lsb);
	data->z = (int16_t)((bz_msb << 4) | bz_lsb);
	
	/* Sign extend from 12 bits to 16 bits */
	if (data->x & 0x800) data->x |= 0xF000;
	if (data->y & 0x800) data->y |= 0xF000;
	if (data->z & 0x800) data->z |= 0xF000;

    if(config->temp_enabled == true) {
    	/* A1B6: Reg 3 bits 7:4 = TEMP_MSB (4 bits), Reg 6 = TEMP_LSB (8 bits) */
    	uint8_t temp_msb = data->rx.regs.reg3.bits.temp_msb;
    	uint8_t temp_lsb = data->rx.regs.temp_lsb;
	
	    data->temperature = (int16_t)((temp_msb << 8) | temp_lsb);
	    /* Sign extend from 12 bits */
	    if (data->temperature & 0x800) {
            data->temperature |= 0xF000;
	    }
    }
    return 0;
}

/**
 * @brief Convert 12-bit signed magnetic field value to milliTesla
 * 
 * Conversion formula from TLV493D-A1B6 datasheet:
 * - 12-bit resolution: 0.098 mT/LSB
 * - Linear measurement range: ±130 mT
 * - Signed value with bit 11 as sign bit
 * 
 * Example: Raw value 0xF0F (-241 LSB) → -241 × 0.098 = -23.6 mT
 * 
 * @param raw_value 12-bit signed value from sensor (-2048 to +2047)
 * @return Magnetic field density in milliTesla
 */
static inline float tlx493d_convert_magnetic_field_12bit(int16_t raw_value)
{
	/* TLV493D-A1B6 conversion factor for 12-bit resolution */
	const float CONVERSION_FACTOR_12BIT = 0.098f; /* mT/LSB */
	
	return (float)raw_value * CONVERSION_FACTOR_12BIT;
}

/**
 * @brief Convert 8-bit signed magnetic field value to milliTesla
 * 
 * Conversion formula from TLV493D-A1B6 datasheet:
 * - 8-bit resolution: 1.56 mT/LSB
 * 
 * Example: Raw value 0x5D (93 LSB) → 93 × 1.56 = 145.1 mT
 * 
 * @param raw_value 8-bit signed value from sensor
 * @return Magnetic field density in milliTesla
 */
static inline float tlx493d_convert_magnetic_field_8bit(int8_t raw_value)
{
	/* TLV493D-A1B6 conversion factor for 8-bit resolution */
	const float CONVERSION_FACTOR_8BIT = 1.56f; /* mT/LSB */
	
	return (float)raw_value * CONVERSION_FACTOR_8BIT;
}

static int tlx493d_i2c_channel_get(const struct device *dev, enum sensor_channel chan,
                   struct sensor_value *val)
{
	struct tlx493d_i2c_data *data = dev->data;
    const struct tlx493d_i2c_config *config = dev->config;
	float value;
	int32_t int_part, frac_part;

    k_mutex_lock(&data->lock, K_FOREVER);

    switch (chan) {
	case SENSOR_CHAN_MAGN_X:
		/* Convert 12-bit signed value to mT using datasheet formula */
		value = tlx493d_convert_magnetic_field_12bit(data->x);
		sensor_value_from_double(val, value);
		break;
		
	case SENSOR_CHAN_MAGN_Y:
		/* Convert 12-bit signed value to mT using datasheet formula */
		value = tlx493d_convert_magnetic_field_12bit(data->y);
		sensor_value_from_double(val, value);
		break;
		
	case SENSOR_CHAN_MAGN_Z:
		/* Convert 12-bit signed value to mT using datasheet formula */
		value = tlx493d_convert_magnetic_field_12bit(data->z);
		int_part = (int32_t)value;
		frac_part = (int32_t)((value - (float)int_part) * 1000000.0f);
		sensor_value_from_double(val, value);
		break;
		
	case SENSOR_CHAN_MAGN_XYZ:
		/* X component */
		value = tlx493d_convert_magnetic_field_12bit(data->x);
		sensor_value_from_double(&val[0], value);
		/* Y component */
		value = tlx493d_convert_magnetic_field_12bit(data->y);
		sensor_value_from_double(&val[1], value);
		val[1].val1 = int_part;
		val[1].val2 = frac_part;
		/* Z component */
		value = tlx493d_convert_magnetic_field_12bit(data->z);
		sensor_value_from_double(&val[2], value);
		break;
		
	case SENSOR_CHAN_DIE_TEMP:
		/* Convert to degrees Celsius */
		value = (data->temperature - config->temp_offset) * config->temp_mult;
		value += 25.0f; /* Add 25°C offset */
		sensor_value_from_double(val, value);
		break;
		
	default:
		return -ENOTSUP;
	}
	
	k_mutex_unlock(&data->lock);

	return 0;
}

static int tlx493d_attr_set(const struct device *dev, enum sensor_channel chan,
                enum sensor_attribute attr, const struct sensor_value *val)
{
    return -ENOTSUP;
}

static int tlx493d_attr_get(const struct device *dev, enum sensor_channel chan,
                enum sensor_attribute attr, struct sensor_value *val)
{
    return -ENOTSUP;
}

static int tlx493d_i2c_config(const struct device *dev)
{
    struct tlx493d_i2c_data *data = dev->data;
    const struct tlx493d_i2c_config *config = dev->config;

	k_mutex_lock(&data->lock, K_FOREVER);

    memset(&data->tx.value, 0, sizeof(uint32_t));
	data->tx.regs.mod1.value = data->factory_settings.regs.mod1.value;
	data->tx.regs.h2 = data->factory_settings.regs.h2;
	data->tx.regs.mod2.value = data->factory_settings.regs.mod2.value;

	/* Set measurement mode */
	switch (config->meas_mode) {
		case TLX493D_MODE_POWER_DOWN: /* 0Hz */
		    data->tx.regs.mod1.bits.fast = 0x0;
		    data->tx.regs.mod1.bits.low = 0x0;
		    break;
		case TLX493D_MODE_FAST: /* 3.3kHz */
		    data->tx.regs.mod1.bits.fast = 0x1;
		    data->tx.regs.mod1.bits.low = 0x0;
		    break;
		case TLX493D_MODE_LOW_POWER: /* 100Hz */
		    data->tx.regs.mod1.bits.fast = 0x0;
		    data->tx.regs.mod1.bits.low = 0x1;
		    data->tx.regs.mod2.bits.lp = 0x1;
		    break;
		case TLX493D_MODE_ULTRA_LOW_POWER: /* 10Hz */
		    data->tx.regs.mod1.bits.fast = 0x0;
		    data->tx.regs.mod1.bits.low = 0x1;
		    data->tx.regs.mod2.bits.lp = 0x0;
		    break;
		case TLX493D_MODE_MASTER_CONTROLLED: /* MCU controlled up to 3.3 kHz */
		    data->tx.regs.mod1.bits.fast = 0x1;
		    data->tx.regs.mod1.bits.low = 0x1;
		    data->tx.regs.mod2.bits.lp = 0x1;
		    break;
		default:
			LOG_ERR("Invalid measurement mode");
			k_mutex_unlock(&data->lock);
			return -EINVAL;
	}

    if(config->temp_enabled == true) {
		data->tx.regs.mod2.bits.t = 0x0;
	} else {
		data->tx.regs.mod2.bits.t = 0x1;
	}

    if(config->parity_enabled == true) {
		data->tx.regs.mod2.bits.pt = 0x1;
	} else {
		data->tx.regs.mod2.bits.pt = 0x0;
	}

	/* Calculate and set parity bit */
	if(calculate_parity_bit(data->tx.value) == 0) {
		data->tx.regs.mod1.bits.p ^= 1;
	}

    int ret = tlx493d_i2c_write_registers(dev);
    if (ret < 0) {
        LOG_ERR("Failed to set mode: %d", ret);
        return ret;
    }

	k_mutex_unlock(&data->lock);

    return 0;
}

static int tlx493d_i2c_init(const struct device *dev)
{
    const struct tlx493d_i2c_config *config = dev->config;
    struct tlx493d_i2c_data *data = dev->data;
    int ret;

    k_mutex_init(&data->lock);

    /* Check I2C sensor readiness */
    if (!device_is_ready(config->i2c.bus)) {
        LOG_ERR("I2C bus %s is not ready", config->i2c.bus->name);
        return -ENODEV;
    }

    /* Read initial register state */
    ret = tlx493d_i2c_read_registers(dev);
    if (ret < 0) {
        LOG_ERR("Failed to read initial registers: %d", ret);
        return ret;
    }

	/* Store factory settings */
	memset(&data->factory_settings.value, 0, 4);
	data->factory_settings.regs.mod1.value = data->rx.regs.facset1;
	data->factory_settings.regs.h2 = data->rx.regs.facset2;
	data->factory_settings.regs.mod2.value = data->rx.regs.facset3;

    /* Set default measurement mode */
    ret = tlx493d_i2c_config(dev);
    if (ret < 0) {
        LOG_ERR("Failed to set measurement mode: %d", ret);
        return ret;
    }

	k_sleep(K_MSEC(10));

	/* Read again to verify configuration */
	ret = tlx493d_i2c_read_registers(dev);
	if (ret < 0) {
		LOG_ERR("Failed to verify configuration");
		return ret;
	}

    LOG_INF("TLX493D I2C sensor initialized");
    return 0;
}

static const struct sensor_driver_api tlx493d_i2c_driver_api = {
    .sample_fetch = tlx493d_i2c_sample_fetch,
    .channel_get = tlx493d_i2c_channel_get,
};

#define TLX493D_I2C_DEFINE(inst)                                                                  \
    static struct tlx493d_i2c_data tlx493d_i2c_data_##inst;                                           \
    static const struct tlx493d_i2c_config tlx493d_i2c_config_##inst = {                              \
        .i2c = I2C_DT_SPEC_INST_GET(inst),                                                    \
        .meas_mode = DT_INST_ENUM_IDX(inst, operating_mode),                                  \
		.temp_enabled = DT_INST_PROP_OR(inst, temp_enabled, CONFIG_TLX493D_I2C_TEMP_ENABLED), \
        .temp_offset = DT_INST_PROP_OR(inst, temp_offset, CONFIG_TLX493D_I2C_TEMP_OFFSET),               \
        .temp_mult = DT_INST_PROP_OR(inst, temp_mult, CONFIG_TLX493D_I2C_TEMP_MULT) / 100.0f,                     \
        .mag_resolution = DT_INST_PROP_OR(inst, mag_resolution, CONFIG_TLX493D_I2C_MAG_RESOLUTION) / 100.0f,      \
		.parity_enabled = DT_INST_PROP_OR(inst, parity_enabled, CONFIG_TLX493D_I2C_PARITY_ENABLED), \
    };                                                                                        \
    SENSOR_DEVICE_DT_INST_DEFINE(inst, tlx493d_i2c_init, NULL, &tlx493d_i2c_data_##inst,              \
                     &tlx493d_i2c_config_##inst, POST_KERNEL,                                     \
                     CONFIG_SENSOR_INIT_PRIORITY, &tlx493d_i2c_driver_api);

DT_INST_FOREACH_STATUS_OKAY(TLX493D_I2C_DEFINE)