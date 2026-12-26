/**
 * @file od2_ble_unpair.h
 * @brief Direct 配对清理的事务契约，不暴露 Host 或 SDK 资源。
 */
#pragma once
#include "od2_status.h"
#include <stdbool.h>
#include <stdint.h>

/** @brief 提交或合并解绑请求；Host 未启动时拒绝。 */
od2_status_t od2_ble_host_request_unpair(void);
/** 临界区保护阶段与代次，协议任务推进通知，Host 执行断线和删除。 */
typedef enum od2_ble_unpair_phase {
    OD2_BLE_UNPAIR_IDLE,
    OD2_BLE_UNPAIR_PREPARING,
    OD2_BLE_UNPAIR_READY,
    OD2_BLE_UNPAIR_DRAINING,
    OD2_BLE_UNPAIR_CLEARING,
    OD2_BLE_UNPAIR_SETTLING,
} od2_ble_unpair_phase_t;
/** 原子读取阶段与可选代次输出，generation 可为 NULL。 */
od2_ble_unpair_phase_t od2_ble_unpair_phase(uint32_t *generation);
/** 统一事务诊断：deadline_armed 为 false 表示当前没有计时器，reason 为静态只读文本。 */
typedef struct od2_ble_unpair_status {
    uint32_t               generation;
    od2_ble_unpair_phase_t phase;
    const char            *reason;
    uint32_t               deadline_ms;
    bool                   deadline_armed;
} od2_ble_unpair_status_t;
typedef struct od2_ble_unpair_work {
    uint32_t generation;
    uint32_t notice_session;
    bool     started;
    bool     send_notice;
} od2_ble_unpair_work_t;

/** @brief 无阻塞推进维护，调用者只执行产品侧的通知编码和 OTA 中止。 */
od2_ble_unpair_work_t od2_ble_unpair_poll(uint32_t now_ms);
/** @brief 回报此代通知的最终结果；入槽失败也需回报，迟到结果不推进新事务。 */
void od2_ble_unpair_notice_result(uint32_t generation, bool sent, uint32_t now_ms);
/** @brief 原子复制状态；时间为单调毫秒，不是绝对日期。 */
void od2_ble_unpair_status(od2_ble_unpair_status_t *out);
/** 由手控器原子消费一次本地密钥删除成功提示。 */
uint32_t od2_ble_host_take_unpair_success(void);
