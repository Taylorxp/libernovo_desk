/**
 * @file drv_gp2ap04vt_porting.c
 * @brief GP2AP04VT vendor api 的 ESP-IDF 移植层：系统延时与 I2C 寄存器事务。
 *
 * vendor api（gp2ap04vt_api/ 目录）通过 HAL_Delay()、gp2ap_i2c_read()、
 * gp2ap_i2c_write() 三个外部符号对接平台；本文件把它们映射到
 * FreeRTOS 延时与 bsp_tof 地址参数化原始字节接口（多传感器时 vendor api
 * 在广播地址与动态地址间切换 target_addr，移植层按每笔事务路由），
 * 并做事务级重试与错误锁存。
 */

#include "drv_gp2ap04vt_internal.h"

#include "bsp_tof.h"

#if defined(ESP_PLATFORM)
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#else
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#endif /* ESP_PLATFORM */

#include <string.h>

#if defined(ESP_PLATFORM)
/* 驱动互斥锁：校准命令（控制任务）与逐槽轮询（tof 任务）共享驱动簿记
 * （错误锁存、校准状态、样本缓存），静态创建、优先级继承防反转。
 * 创建时机为 drv_gp2ap04vt_init（启动早期单线程阶段），此后只取/放。 */
static StaticSemaphore_t driver_mutex_storage_;
static SemaphoreHandle_t driver_mutex_;
#endif /* ESP_PLATFORM */

void drv_gp2ap04vt_porting_mutex_create(void)
{
#if defined(ESP_PLATFORM)
    if (driver_mutex_ == NULL) {
        driver_mutex_ = xSemaphoreCreateMutexStatic(&driver_mutex_storage_);
    }
#endif /* ESP_PLATFORM */
}

void drv_gp2ap04vt_porting_lock(void)
{
#if defined(ESP_PLATFORM)
    if (driver_mutex_ != NULL) {
        (void)xSemaphoreTake(driver_mutex_, portMAX_DELAY);
    }
#endif /* ESP_PLATFORM */
}

void drv_gp2ap04vt_porting_unlock(void)
{
#if defined(ESP_PLATFORM)
    if (driver_mutex_ != NULL) {
        (void)xSemaphoreGive(driver_mutex_);
    }
#endif /* ESP_PLATFORM */
}

static bool                    transaction_failed_;
static drv_gp2ap04vt_i2c_err_t last_err_;
static uint32_t                ok_transactions_;

void drv_gp2ap04vt_porting_clear_err(void)
{
    transaction_failed_ = false;
    last_err_           = (drv_gp2ap04vt_i2c_err_t){ 0 };
    ok_transactions_    = 0U;
}

bool drv_gp2ap04vt_porting_failed(void)
{
    return transaction_failed_;
}

const drv_gp2ap04vt_i2c_err_t *drv_gp2ap04vt_porting_last_err(void)
{
    return &last_err_;
}

/**
 * @brief 记录 GP2AP04VT I2C 操作失败的诊断信息。
 * @param operation 操作类型。
 * @param reg 起始寄存器。
 * @param len 数据长度。
 * @param attempts 已尝试次数。
 */
static void record_err_(drv_gp2ap04vt_i2c_operation_t operation, uint8_t reg, uint8_t len, uint8_t attempts)
{
    if (!transaction_failed_) {
        last_err_ = (drv_gp2ap04vt_i2c_err_t){
            .operation       = operation,
            .reg             = reg,
            .len             = len,
            .attempts        = attempts,
            .ok_transactions = ok_transactions_,
        };
    }
    transaction_failed_ = true;
}

/* sdkconfig.defaults CONFIG_FREERTOS_HZ=1000 → 1 tick = 1ms。 */
void HAL_Delay(uint32_t per_ms)
{
    vTaskDelay((int)per_ms);
}

void gp2ap_i2c_write(struct gp2ap04vt_sensor *sensor, uint8_t reg, uint8_t *dat, uint8_t len)
{
    if (dat == NULL || len == 0U || len > GP2AP04VT_MAX_WRITE_PAYLOAD) {
        record_err_(DRV_GP2AP04VT_OP_WRITE, reg, len, 0U);
        return;
    }

    uint8_t buf[1U + GP2AP04VT_MAX_WRITE_PAYLOAD];
    buf[0] = reg;
    memcpy(&buf[1], dat, len);
    for (uint8_t attempt = 1U; attempt <= GP2AP04VT_I2C_RETRIES; ++attempt) {
        if (bsp_tof_write_addr(sensor->target_addr, buf, (size_t)len + 1U)) {
            ++ok_transactions_;
            return;
        }
        if (attempt == GP2AP04VT_I2C_RETRIES) {
            record_err_(DRV_GP2AP04VT_OP_WRITE, reg, len, attempt);
        }
    }
}

void gp2ap_i2c_read(struct gp2ap04vt_sensor *sensor, uint8_t reg, uint8_t *dat, uint8_t len)
{
    if (dat == NULL || len == 0U) {
        record_err_(DRV_GP2AP04VT_OP_READ, reg, len, 0U);
        return;
    }

    for (uint8_t attempt = 1U; attempt <= GP2AP04VT_I2C_RETRIES; ++attempt) {
        const bsp_tof_transaction_t transaction = {
            .address    = sensor->target_addr,
            .write_data = &reg,
            .write_size = 1U,
            .read_data  = dat,
            .read_size  = len,
        };
        if (bsp_tof_transaction(&transaction)) {
            ++ok_transactions_;
            return;
        }
        if (attempt == GP2AP04VT_I2C_RETRIES) {
            memset(dat, 0xFF, len);
            record_err_(DRV_GP2AP04VT_OP_READ, reg, len, attempt);
        }
    }
}
