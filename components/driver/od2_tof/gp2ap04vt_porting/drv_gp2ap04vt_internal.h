/**
 * @file drv_gp2ap04vt_internal.h
 * @brief GP2AP04VT 驱动内部共享声明。
 *
 * 仅本组件源文件可包含；公共接口见 drv_gp2ap04vt.h。
 */

#ifndef OD2_DRV_GP2AP04VT_INTERNAL_H
#define OD2_DRV_GP2AP04VT_INTERNAL_H

#include <stdbool.h>
#include <stdint.h>

#include "drv_gp2ap04vt.h"
#include "gp2ap04vt_api.h"
#include "gp2ap04vt_logic.h"

/** vendor api I2C 事务重试次数。 */
#define GP2AP04VT_I2C_RETRIES 3U

/** 单次写事务最大 payload（vendor 固件下载按 16 字节分页）。 */
#define GP2AP04VT_MAX_WRITE_PAYLOAD 16U

/** @brief GP2AP04VT I2C 事务类型。 */
typedef enum {
    DRV_GP2AP04VT_OP_NONE = 0, /**< 无 I2C 操作。 */
    DRV_GP2AP04VT_OP_READ,     /**< I2C 读操作。 */
    DRV_GP2AP04VT_OP_WRITE,    /**< I2C 写操作。 */
} drv_gp2ap04vt_i2c_operation_t;

/** I2C 事务最近错误记录（仅日志诊断用，首个错误锁存至显式清除）。 */
typedef struct {
    drv_gp2ap04vt_i2c_operation_t operation;       /**< 最近一次事务类型。 */
    uint8_t                       reg;             /**< 最近一次事务的寄存器地址。 */
    uint8_t                       len;             /**< 最近一次事务的数据长度，单位字节。 */
    uint8_t                       attempts;        /**< 最近一次事务已尝试次数。 */
    uint32_t                      ok_transactions; /**< 首个失败前自上次清除起成功完成的事务数。 */
} drv_gp2ap04vt_i2c_err_t;

/** 单槽驱动状态（vendor 传感器对象 + 校准/恢复簿记）。 */
typedef struct {
    struct gp2ap04vt_sensor      dev;                /**< vendor api 传感器对象（含 target_addr 路由）。 */
    bool                         restored_valid;     /**< init 前待恢复的持久化偏移有效。 */
    int32_t                      restored_offs_user; /**< init 前待恢复的持久化偏移。 */
    bool                         calibrating;        /**< 偏移校准进行中（poll 由 read_slot 驱动）。 */
    uint32_t                     cal_started_ms;     /**< 校准启动时刻（esp_timer 毫秒）。 */
    int32_t                      prev_offs_user;     /**< 校准前 offset（失败恢复用）。 */
    uint8_t                      prev_sensor_sts;    /**< 校准前状态（失败恢复用）。 */
    bool                         cal_completed;      /**< 完成事件待消费（一次性）。 */
    gp2ap04vt_logic_range_filt_t range_filt;         /**< 原始距离三点中值滤波状态。 */
} drv_gp2ap04vt_slot_t;

/**
 * @brief 驱动槽位数组（drv_gp2ap04vt_init.c 持有，长度 sensor_count）。
 *
 * @return 槽位数组指针。
 */
drv_gp2ap04vt_slot_t *drv_gp2ap04vt_slots(void);

/**
 * @brief 测距运行标志（drv_gp2ap04vt_init.c 持有）。
 *
 * @return 测距运行中为 true。
 */
bool drv_gp2ap04vt_ranging_active(void);

/**
 * @brief 设置测距运行标志。
 *
 * @param active 是否运行测距。
 */
void drv_gp2ap04vt_set_ranging_active(bool active);

/**
 * @brief 按槽配置寄存器并启动测距（含恢复偏移下发）。
 *
 * @retval true 该槽配置与测距启动成功。
 * @retval false I2C 事务失败（错误已锁存，原因见日志）。
 *
 * @param slot 槽位索引。
 */
bool drv_gp2ap04vt_configure_and_start_ranging(drv_gp2ap04vt_slot_t *slot);

/**
 * @brief 清除 I2C 事务错误锁存。
 */
void drv_gp2ap04vt_porting_clear_err(void);

/**
 * @retval true 自上次清除以来发生过 I2C 事务失败。
 */
bool drv_gp2ap04vt_porting_failed(void);

/**
 * @brief 读取锁存的最近 I2C 错误（drv_gp2ap04vt_porting.c 持有）。
 *
 * @return 最近 I2C 错误记录指针（恒非空）。
 */
const drv_gp2ap04vt_i2c_err_t *drv_gp2ap04vt_porting_last_err(void);

/**
 * @brief 创建驱动互斥锁（drv_gp2ap04vt_init 在启动早期单线程上下文调用）。
 *
 * 目标侧为 FreeRTOS 静态互斥锁（优先级继承），幂等；host 构建为空桩。
 * 校准命令（控制任务）与逐槽轮询（tof 任务）跨任务并发访问驱动簿记
 * （错误锁存/校准状态/样本缓存），必须经 lock/unlock 串行化。
 */
void drv_gp2ap04vt_porting_mutex_create(void);

/**
 * @brief 获取驱动互斥锁（目标侧阻塞至可用；host 空桩）。
 * @note 不得在 ISR 中调用；锁内不嵌套调用会再次取锁的驱动入口。
 */
void drv_gp2ap04vt_porting_lock(void);

/**
 * @brief 释放驱动互斥锁（host 空桩）。
 */
void drv_gp2ap04vt_porting_unlock(void);

/**
 * @brief 重置逐槽最新样本缓存为默认值（drv_gp2ap04vt_init 调用）。
 */
void drv_gp2ap04vt_rst_latest_samples(void);

#endif /* !OD2_DRV_GP2AP04VT_INTERNAL_H */
