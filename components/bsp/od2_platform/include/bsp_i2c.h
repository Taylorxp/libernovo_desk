/**
 * @file bsp_i2c.h
 * @brief 固定 I2C 资源的私有原始传输接口。
 */

#ifndef OD2_PLATFORM_BSP_I2C_H
#define OD2_PLATFORM_BSP_I2C_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/** BSP 管理的固定 I2C master 资源编号。 */
typedef enum bsp_i2c_port {
    BSP_I2C_PORT_I2C0 = 0, /**< ESP32 I2C0 master 资源。 */
    BSP_I2C_PORT_I2C1 = 1, /**< ESP32 I2C1 master 资源。 */
} bsp_i2c_port_t;

/** I2C master 资源的线路配置。 */
typedef struct i2c_resource_cfg {
    int      sda_gpio;                 /**< SDA GPIO 编号。 */
    int      scl_gpio;                 /**< SCL GPIO 编号。 */
    uint32_t clk_frequency_hz;         /**< SCL 时钟频率，单位 Hz。 */
    bool     internal_pullups_enabled; /**< 是否启用 SDA/SCL 内部上拉。 */
} i2c_resource_cfg_t;

/**
 * @brief 安装指定固定 I2C master 资源。
 *
 * @param port 固定 I2C master 资源。
 * @param cfg SDA/SCL、时钟和内部上拉配置。
 * @retval true I2C 已进入 Ready。
 * @retval false 端口不支持、已被占用、待清理重试失败或安装失败。
 * @note 由设备初始化上下文调用，不得在 ISR 中调用。
 */
bool bsp_i2c_init(bsp_i2c_port_t port, const i2c_resource_cfg_t *cfg);

/**
 * @brief 幂等删除指定 I2C master 驱动。
 *
 * @param port 固定 I2C master 资源。
 * @note 删除失败时状态保留为 CleanupPending；由 task 上下文调用，不得在 ISR 中调用。
 */
void bsp_i2c_deinit(bsp_i2c_port_t port);

/**
 * @brief 向一个 7-bit I2C 从机地址写入原始字节。
 *
 * @param port 固定 I2C master 资源。
 * @param addr 7-bit I2C 从机地址。
 * @param dat 待写字节缓冲。
 * @param size 待写字节数，单位 bytes。
 * @param tout_ms 事务最大等待时长，单位 ms。
 * @retval true I2C 写事务成功。
 * @retval false 参数为空、资源未 Ready 或事务失败。
 * @note 由 task 上下文调用，不得在 ISR 中调用。
 */
bool bsp_i2c_write(bsp_i2c_port_t port, uint8_t addr, const uint8_t *dat, size_t size, uint32_t tout_ms);

/**
 * @brief 从一个 7-bit I2C 从机地址直接读取原始字节。
 *
 * @param port 固定 I2C master 资源。
 * @param addr 7-bit I2C 从机地址。
 * @param dat 读接收缓冲。
 * @param size 请求读取字节数，单位 bytes。
 * @param tout_ms 事务最大等待时长，单位 ms。
 * @retval true I2C 读事务成功。
 * @retval false 参数为空、资源未 Ready 或事务失败。
 * @note 由 task 上下文调用，不得在 ISR 中调用。
 */
bool bsp_i2c_read(bsp_i2c_port_t port, uint8_t addr, uint8_t *dat, size_t size, uint32_t tout_ms);

/**
 * @brief 对一个 7-bit I2C 从机执行原始 write-read 组合事务。
 *
 * @param port 固定 I2C master 资源。
 * @param addr 7-bit I2C 从机地址。
 * @param write_dat 写事务字节缓冲。
 * @param write_sz 写事务字节数，单位 bytes。
 * @param read_dat 读事务接收缓冲。
 * @param read_sz 请求读取字节数，单位 bytes。
 * @param tout_ms 组合事务最大等待时长，单位 ms。
 * @retval true I2C 组合事务成功。
 * @retval false 参数为空、资源未 Ready 或事务失败。
 * @note 由 task 上下文调用，不得在 ISR 中调用。
 */
bool bsp_i2c_write_read(
    bsp_i2c_port_t port, uint8_t addr, const uint8_t *write_dat, size_t write_sz, uint8_t *read_dat, size_t read_sz,
    uint32_t tout_ms);

#endif /* !OD2_PLATFORM_BSP_I2C_H */
