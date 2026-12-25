/**
 * @file bsp_tof.c
 * @brief 实现 GP2AP04VT I2C1、菊花链控制脚和固定地址访问。
 */
#include "bsp_tof.h"

#include "bsp_i2c.h"
#include "driver/gpio.h"
#include "od2_board.h"

enum {
    TOF_I2C_ADDRESS            = 0x29,
    TOF_TRANSACTION_TIMEOUT_MS = 100U,
    TOF_READ_CAPACITY          = 16U,
};

static bool s_chain_configured;

bool bsp_tof_init(void)
{
    const i2c_resource_cfg_t config = {
        .sda_gpio                 = OD2_TOF_I2C_SDA_GPIO,
        .scl_gpio                 = OD2_TOF_I2C_SCL_GPIO,
        .clk_frequency_hz         = 100000U,
        .internal_pullups_enabled = true,
    };
    return bsp_i2c_init(BSP_I2C_PORT_I2C1, &config);
}

void bsp_tof_deinit(void)
{
    bsp_i2c_deinit(BSP_I2C_PORT_I2C1);
    s_chain_configured = false;
}

uint8_t bsp_tof_broadcast_addr(void)
{
    return TOF_I2C_ADDRESS;
}

bool bsp_tof_write(const uint8_t *data, size_t size)
{
    return bsp_tof_write_addr(TOF_I2C_ADDRESS, data, size);
}

bool bsp_tof_write_addr(uint8_t address, const uint8_t *data, size_t size)
{
    return bsp_i2c_write(BSP_I2C_PORT_I2C1, address, data, size, TOF_TRANSACTION_TIMEOUT_MS);
}

bool bsp_tof_transaction(const bsp_tof_transaction_t *transaction)
{
    return transaction != NULL && transaction->read_size <= TOF_READ_CAPACITY &&
           bsp_i2c_write_read(
               BSP_I2C_PORT_I2C1, transaction->address, transaction->write_data, transaction->write_size,
               transaction->read_data, transaction->read_size, TOF_TRANSACTION_TIMEOUT_MS);
}

bool bsp_tof_chain_set(bool high)
{
    if (!s_chain_configured) {
        const gpio_config_t config = {
            .pin_bit_mask = 1ULL << OD2_TOF_CHAIN_GPIO,
            .mode         = GPIO_MODE_OUTPUT,
            .pull_up_en   = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type    = GPIO_INTR_DISABLE,
        };
        if (gpio_config(&config) != ESP_OK) {
            return false;
        }
        s_chain_configured = true;
    }
    return gpio_set_level(OD2_TOF_CHAIN_GPIO, high ? 1 : 0) == ESP_OK;
}
