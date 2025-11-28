/*
 * Copyright (c) 2024
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_DRIVERS_SENSOR_TLX493D_TLX493D_H_
#define ZEPHYR_DRIVERS_SENSOR_TLX493D_TLX493D_H_

#include <zephyr/device.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/gpio.h>

#define TLV493D_WRITE_BUFFER_SIZE 4

/* Helper macros for bit manipulation */
#define TLX493D_I2C_GET_BITS(val, mask, shift) (((val) & (mask)) >> (shift))
#define TLX493D_I2C_SET_BITS(val, mask, shift, data) \
	(((val) & ~(mask)) | (((data) << (shift)) & (mask)))


typedef union {
    uint8_t value;
    struct {
        uint8_t low        : 1;  /* bit 0 */
        uint8_t fast       : 1;  /* bit 1 */
        uint8_t int_en     : 1;  /* bit 2 */
        uint8_t reserved1  : 2;  /* bit 3-4 */
        uint8_t iic_addr   : 2;  /* bit 5-6 */
        uint8_t p          : 1;  /* bit 7 */
    } bits;
} tlx493d_i2c_mod1_t;

typedef union {
    uint8_t value;
    struct {
        uint8_t reserved2  : 5;  /* bit 0-4 */
        uint8_t pt         : 1;  /* bit 5 */
        uint8_t lp         : 1;  /* bit 6 */
        uint8_t t          : 1;  /* bit 7 enable temperature sensor */
    } bits;
} tlx493d_i2c_mod2_t;

typedef union {
    uint32_t value;
    struct {
        uint8_t h0;
        tlx493d_i2c_mod1_t mod1;
        uint8_t h2;
        tlx493d_i2c_mod2_t mod2;
    } regs;
} tlx493d_i2c_write_regs_t;

/* TLX493D Operation Modes */
enum tlx493d_operation_mode {
    TLX493D_MODE_POWER_DOWN = 0x00,
    TLX493D_MODE_FAST = 0x01,
    TLX493D_MODE_LOW_POWER = 0x02,
    TLX493D_MODE_ULTRA_LOW_POWER = 0x03,
    TLX493D_MODE_MASTER_CONTROLLED = 0x04,
};

typedef union  {
    uint8_t value;
    struct {
        uint8_t ch       : 2;  /* bit 0-1 channel */
        uint8_t frm      : 2;  /* bit 2-3 frame */
        uint8_t temp_msb : 4;  /* bit 4-7 temperature */
    } bits;
} tlx493d_i2c_3h_t;

typedef union {
    uint8_t value;
    struct {
        uint8_t bx_lsb : 4;  /* bit 0-3 */
        uint8_t by_lsb : 4;  /* bit 4-7 */
    } bits;
} tlx493d_i2c_4h_t;

typedef union {
    uint8_t value;
    struct {
        uint8_t bz_lsb : 4;  /* bit 0-3 */
        uint8_t pd     : 1;  /* bit 4 */
        uint8_t ff     : 1;  /* bit 5 */
        uint8_t t      : 1;  /* bit 6 testmode */
        uint8_t res    : 1;  /* bit 7 */
    } bits;
} tlx493d_i2c_5h_t;

typedef union  {
    uint8_t value[10];
    struct {
        uint8_t bx_msb;
        uint8_t by_msb;
        uint8_t bz_msb;
        tlx493d_i2c_3h_t reg3;
        tlx493d_i2c_4h_t reg4;
        tlx493d_i2c_5h_t reg5;
        uint8_t temp_lsb;
        uint8_t facset1;
        uint8_t facset2;
        uint8_t facset3;
    } regs;
} tlx493d_i2c_read_regs_t;

struct tlx493d_i2c_config {
    struct i2c_dt_spec i2c;
    enum tlx493d_operation_mode meas_mode;
    bool temp_enabled;
    int temp_offset;
    float temp_mult;
    float mag_resolution;
#ifdef CONFIG_TLX493D_I2C_TRIGGER
    struct gpio_dt_spec int_gpio;
#endif
};

struct tlx493d_i2c_data {
    tlx493d_i2c_read_regs_t rx;
    tlx493d_i2c_write_regs_t tx;
    tlx493d_i2c_write_regs_t factory_settings;
    int16_t x;
    int16_t y;
    int16_t z;
    int16_t temperature;
    struct k_mutex lock;
#ifdef CONFIG_TLX493D_I2C_TRIGGER
    const struct device *dev;
    struct gpio_callback gpio_cb;
    sensor_trigger_handler_t data_ready_handler;
    const struct sensor_trigger *data_ready_trigger;
    struct k_work work;
#if defined(CONFIG_TLX493D_I2C_TRIGGER_OWN_THREAD)
    K_KERNEL_STACK_MEMBER(thread_stack, CONFIG_TLX493D_I2C_THREAD_STACK_SIZE);
    struct k_sem gpio_sem;
    struct k_thread thread;
#elif defined(CONFIG_TLX493D_I2C_TRIGGER_GLOBAL_THREAD)
    struct k_work work;
#endif
#endif /* CONFIG_TLX493D_I2C_TRIGGER */
};

#ifdef CONFIG_TLX493D_I2C_TRIGGER
int tlx493d_i2c_trigger_set(const struct device *dev,
                            const struct sensor_trigger *trig,
                            sensor_trigger_handler_t handler);

int tlx493d_i2c_init_interrupt(const struct device *dev);
#endif

#endif /* ZEPHYR_DRIVERS_SENSOR_TLX493D_TLX493D_H_ */