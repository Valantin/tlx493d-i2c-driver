/*
 * Copyright (c) 2024
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT infineon_tlx493d_i2c

#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log.h>

#include "tlx493d.h"

LOG_MODULE_DECLARE(tlx493d_i2c, CONFIG_SENSOR_LOG_LEVEL);

static void tlx493d_i2c_gpio_callback(const struct device *dev,
                                       struct gpio_callback *cb,
                                       uint32_t pins)
{
    struct tlx493d_i2c_data *data = CONTAINER_OF(cb, struct tlx493d_i2c_data, gpio_cb);

#if defined(CONFIG_TLX493D_I2C_TRIGGER_OWN_THREAD)
    k_sem_give(&data->gpio_sem);
#elif defined(CONFIG_TLX493D_I2C_TRIGGER_GLOBAL_THREAD)
    k_work_submit(&data->work);
#endif
}

static void tlx493d_i2c_handle_interrupt(const struct device *dev)
{
    struct tlx493d_i2c_data *data = dev->data;

    if (data->data_ready_handler != NULL) {
        data->data_ready_handler(dev, data->data_ready_trigger);
    }
}

#if defined(CONFIG_TLX493D_I2C_TRIGGER_OWN_THREAD)
static void tlx493d_i2c_thread(void *p1, void *p2, void *p3)
{
    ARG_UNUSED(p2);
    ARG_UNUSED(p3);

    struct tlx493d_i2c_data *data = p1;
    const struct device *dev = data->dev;

    while (1) {
        k_sem_take(&data->gpio_sem, K_FOREVER);
        tlx493d_i2c_handle_interrupt(dev);
    }
}
#elif defined(CONFIG_TLX493D_I2C_TRIGGER_GLOBAL_THREAD)
static void tlx493d_i2c_work_cb(struct k_work *work)
{
    struct tlx493d_i2c_data *data = CONTAINER_OF(work, struct tlx493d_i2c_data, work);

    tlx493d_i2c_handle_interrupt(data->dev);
}
#endif

int tlx493d_i2c_trigger_set(const struct device *dev,
                            const struct sensor_trigger *trig,
                            sensor_trigger_handler_t handler)
{
    struct tlx493d_i2c_data *data = dev->data;
    const struct tlx493d_i2c_config *config = dev->config;

    if (!config->int_gpio.port) {
        LOG_ERR("Interrupt GPIO not configured");
        return -ENOTSUP;
    }

    if (trig->type != SENSOR_TRIG_DATA_READY) {
        return -ENOTSUP;
    }

    k_mutex_lock(&data->lock, K_FOREVER);

    data->data_ready_handler = handler;
    data->data_ready_trigger = trig;

    k_mutex_unlock(&data->lock);

    return 0;
}

int tlx493d_i2c_init_interrupt(const struct device *dev)
{
    struct tlx493d_i2c_data *data = dev->data;
    const struct tlx493d_i2c_config *config = dev->config;
    int ret;

    if (!config->int_gpio.port) {
        LOG_DBG("Interrupt GPIO not configured, trigger support disabled");
        return 0;
    }

    data->dev = dev;

    /* 
     * NOTE: TLX493D shares the interrupt signal with the SDA line.
     * The int_gpio should be configured to the SAME pin as I2C SDA.
     * The sensor pulls SDA low when data is ready.
     * Make sure the pin supports both I2C and GPIO interrupt modes.
     */

    /* Configure interrupt GPIO */
    if (!gpio_is_ready_dt(&config->int_gpio)) {
        LOG_ERR("Interrupt GPIO device not ready");
        return -ENODEV;
    }

    ret = gpio_pin_configure_dt(&config->int_gpio, GPIO_INPUT);
    if (ret < 0) {
        LOG_ERR("Failed to configure interrupt GPIO: %d", ret);
        return ret;
    }

    gpio_init_callback(&data->gpio_cb,
                       tlx493d_i2c_gpio_callback,
                       BIT(config->int_gpio.pin));

    ret = gpio_add_callback(config->int_gpio.port, &data->gpio_cb);
    if (ret < 0) {
        LOG_ERR("Failed to set GPIO callback: %d", ret);
        return ret;
    }

    ret = gpio_pin_interrupt_configure_dt(&config->int_gpio, GPIO_INT_EDGE_TO_ACTIVE);
    if (ret < 0) {
        LOG_ERR("Failed to configure interrupt: %d", ret);
        return ret;
    }

#if defined(CONFIG_TLX493D_I2C_TRIGGER_OWN_THREAD)
    k_sem_init(&data->gpio_sem, 0, K_SEM_MAX_LIMIT);

    k_thread_create(&data->thread, data->thread_stack,
                    CONFIG_TLX493D_I2C_THREAD_STACK_SIZE,
                    tlx493d_i2c_thread, data, NULL, NULL,
                    K_PRIO_COOP(CONFIG_TLX493D_I2C_THREAD_PRIORITY),
                    0, K_NO_WAIT);
    k_thread_name_set(&data->thread, "tlx493d_i2c");
#elif defined(CONFIG_TLX493D_I2C_TRIGGER_GLOBAL_THREAD)
    k_work_init(&data->work, tlx493d_i2c_work_cb);
#endif

    /* Enable interrupt in sensor */
    k_mutex_lock(&data->lock, K_FOREVER);
    data->tx.regs.mod1.bits.int_en = 1;
    
    /* Calculate and set parity bit */
    if(calculate_parity_bit(data->tx.value) == 0) {
        data->tx.regs.mod1.bits.p ^= 1;
    }

    ret = tlx493d_i2c_write_registers(dev);
    k_mutex_unlock(&data->lock);
    
    if (ret < 0) {
        LOG_ERR("Failed to enable interrupt in sensor: %d", ret);
        return ret;
    }

    LOG_INF("Interrupt configured successfully");
    return 0;
}
