/**
 * @file bsp_i2c.c
 * @brief 固定 I2C 资源的安装、删除、原始传输和失败清理重试。
 */

#include "bsp_i2c.h"

#include "bsp_resource_state.h"

#ifdef ESP_PLATFORM
#include "driver/gpio.h"
#include "driver/i2c.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"

#include "app_log.h"
#endif /* ESP_PLATFORM */

#ifdef ESP_PLATFORM

/** 日志 TAG，仅本文件使用。 */
static const char tag_[] = "bsp_i2c";

/** I2C0 资源状态，仅本文件访问。 */
static bsp_resource_state_t i2c0_state_ = BSP_RESOURCE_STATE_IDLE;

/** I2C1 资源状态，仅本文件访问。 */
static bsp_resource_state_t i2c1_state_ = BSP_RESOURCE_STATE_IDLE;

/**
 * @brief 将固定资源编号映射到 I2C 端口号与状态成员。
 *
 * @param port 固定 I2C master 资源。
 * @param i2c_port 输出：ESP-IDF I2C 端口号。
 * @param state 输出：对应资源状态成员地址。
 * @retval true 映射成功，输出已更新。
 * @retval false 输出指针为空或资源编号不支持。
 */
static bool sel_i2c_resource(bsp_i2c_port_t port, i2c_port_t *i2c_port, bsp_resource_state_t **state)
{
    if (i2c_port == NULL || state == NULL) {
        return false;
    }

    switch (port) {
    case BSP_I2C_PORT_I2C0:
        *i2c_port = I2C_NUM_0;
        *state    = &i2c0_state_;
        return true;
    case BSP_I2C_PORT_I2C1:
        *i2c_port = I2C_NUM_1;
        *state    = &i2c1_state_;
        return true;
    default:
        return false;
    }
}

/**
 * @brief 删除 I2C master 驱动。
 *
 * @param i2c_port ESP-IDF I2C 端口号。
 * @retval true 删除成功。
 * @retval false 删除失败，调用方应保持 CleanupPending。
 */
static bool shutdown_i2c(i2c_port_t i2c_port)
{
    const esp_err_t err = i2c_driver_delete(i2c_port);
    if (err != ESP_OK) {
        APP_LOGE(tag_, "I2C driver delete failed: %s", esp_err_to_name(err));
        return false;
    }
    return true;
}

/**
 * @brief 按线路配置安装 I2C master 驱动。
 *
 * @param cfg SDA/SCL、时钟和内部上拉配置。
 * @param i2c_port ESP-IDF I2C 端口号。
 * @retval true 安装成功。
 * @retval false 参数配置或驱动安装失败。
 */
static bool install_i2c(const i2c_resource_cfg_t *cfg, i2c_port_t i2c_port)
{
    i2c_config_t i2c_cfg     = { 0 };
    i2c_cfg.mode             = I2C_MODE_MASTER;
    i2c_cfg.sda_io_num       = (gpio_num_t)cfg->sda_gpio;
    i2c_cfg.scl_io_num       = (gpio_num_t)cfg->scl_gpio;
    i2c_cfg.sda_pullup_en    = cfg->internal_pullups_enabled ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE;
    i2c_cfg.scl_pullup_en    = cfg->internal_pullups_enabled ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE;
    i2c_cfg.master.clk_speed = cfg->clk_frequency_hz;

    if (i2c_param_config(i2c_port, &i2c_cfg) != ESP_OK) {
        APP_LOGE(tag_, "I2C param config failed");
        return false;
    }
    if (i2c_driver_install(i2c_port, i2c_cfg.mode, 0, 0, 0) != ESP_OK) {
        APP_LOGE(tag_, "I2C driver install failed");
        return false;
    }
    return true;
}

/** 各端口最近一次失败事务的 esp_err；同一错误码连续出现只打印一次，
 * 事务成功后复位，避免持续故障期刷爆日志。
 */
static esp_err_t last_transaction_err_[2] = { ESP_OK, ESP_OK };

/**
 * @brief 记录 I2C 事务结果并返回是否成功。
 * @param i2c_port I2C 端口。
 * @param addr 从设备地址。
 * @param err ESP-IDF 事务结果。
 * @return 事务成功时返回 true。
 */
static bool transaction_succeeded_(i2c_port_t i2c_port, uint8_t addr, esp_err_t err)
{
    if (err == ESP_OK) {
        last_transaction_err_[i2c_port] = ESP_OK;
        return true;
    }
    if (last_transaction_err_[i2c_port] != err) {
        APP_LOGE(tag_, "I2C%d transaction to 0x%02X failed: %s", (int)i2c_port, addr, esp_err_to_name(err));
        last_transaction_err_[i2c_port] = err;
    }
    return false;
}
#endif /* ESP_PLATFORM */

bool bsp_i2c_init(bsp_i2c_port_t port, const i2c_resource_cfg_t *cfg)
{
#ifdef ESP_PLATFORM
    i2c_port_t            i2c_port = 0;
    bsp_resource_state_t *state    = NULL;
    if (!sel_i2c_resource(port, &i2c_port, &state)) {
        return false;
    }
    if (*state == BSP_RESOURCE_STATE_RDY) {
        APP_LOGE(tag_, "I2C%d is already owned", (int)i2c_port);
        return false;
    }
    if (*state == BSP_RESOURCE_STATE_CLEANUP_PENDING) {
        if (!shutdown_i2c(i2c_port)) {
            return false;
        }
        *state = BSP_RESOURCE_STATE_IDLE;
    }
    if (!install_i2c(cfg, i2c_port)) {
        return false;
    }
    *state = BSP_RESOURCE_STATE_RDY;
#else
    (void)port;
    (void)cfg;
#endif /* ESP_PLATFORM */
    return true;
}

void bsp_i2c_deinit(bsp_i2c_port_t port)
{
#ifdef ESP_PLATFORM
    i2c_port_t            i2c_port = 0;
    bsp_resource_state_t *state    = NULL;
    if (!sel_i2c_resource(port, &i2c_port, &state) || *state == BSP_RESOURCE_STATE_IDLE) {
        return;
    }
    if (!shutdown_i2c(i2c_port)) {
        *state = BSP_RESOURCE_STATE_CLEANUP_PENDING;
        return;
    }
    *state = BSP_RESOURCE_STATE_IDLE;
#else
    (void)port;
#endif /* ESP_PLATFORM */
}

bool bsp_i2c_write(bsp_i2c_port_t port, uint8_t addr, const uint8_t *dat, size_t size, uint32_t tout_ms)
{
    if (dat == NULL) {
        return false;
    }
#ifdef ESP_PLATFORM
    i2c_port_t            i2c_port = 0;
    bsp_resource_state_t *state    = NULL;
    if (!sel_i2c_resource(port, &i2c_port, &state) || *state != BSP_RESOURCE_STATE_RDY) {
        return false;
    }
    const esp_err_t err = i2c_master_write_to_device(i2c_port, addr, dat, size, pdMS_TO_TICKS(tout_ms));
    return transaction_succeeded_(i2c_port, addr, err);
#else
    (void)port;
    (void)addr;
    (void)size;
    (void)tout_ms;
    return true;
#endif /* ESP_PLATFORM */
}

bool bsp_i2c_read(bsp_i2c_port_t port, uint8_t addr, uint8_t *dat, size_t size, uint32_t tout_ms)
{
    if (dat == NULL) {
        return false;
    }
#ifdef ESP_PLATFORM
    i2c_port_t            i2c_port = 0;
    bsp_resource_state_t *state    = NULL;
    if (!sel_i2c_resource(port, &i2c_port, &state) || *state != BSP_RESOURCE_STATE_RDY) {
        return false;
    }
    const esp_err_t err = i2c_master_read_from_device(i2c_port, addr, dat, size, pdMS_TO_TICKS(tout_ms));
    return transaction_succeeded_(i2c_port, addr, err);
#else
    (void)port;
    (void)addr;
    (void)size;
    (void)tout_ms;
    return true;
#endif /* ESP_PLATFORM */
}

bool bsp_i2c_write_read(
    bsp_i2c_port_t port, uint8_t addr, const uint8_t *write_dat, size_t write_sz, uint8_t *read_dat, size_t read_sz,
    uint32_t tout_ms)
{
    if (write_dat == NULL || read_dat == NULL) {
        return false;
    }
#ifdef ESP_PLATFORM
    i2c_port_t            i2c_port = 0;
    bsp_resource_state_t *state    = NULL;
    if (!sel_i2c_resource(port, &i2c_port, &state) || *state != BSP_RESOURCE_STATE_RDY) {
        return false;
    }
    const esp_err_t err =
        i2c_master_write_read_device(i2c_port, addr, write_dat, write_sz, read_dat, read_sz, pdMS_TO_TICKS(tout_ms));
    return transaction_succeeded_(i2c_port, addr, err);
#else
    (void)port;
    (void)addr;
    (void)write_sz;
    (void)read_sz;
    (void)tout_ms;
    return true;
#endif /* ESP_PLATFORM */
}
