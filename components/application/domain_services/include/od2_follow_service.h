/**
 * @file od2_follow_service.h
 * @brief 声明桌高变化随动状态机接口。
 */
#ifndef OD2_FOLLOW_SERVICE_H
#define OD2_FOLLOW_SERVICE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "od2_contracts.h"
#include "od2_status.h"

/** 随动状态机当前所需的调度频率。 */
typedef enum od2_follow_schedule_mode {
    OD2_FOLLOW_SCHEDULE_OFF = 0,          /**< 随动关闭。 */
    OD2_FOLLOW_SCHEDULE_WAIT_DESK_SAMPLE, /**< 等待新的桌高反馈样本。 */
    OD2_FOLLOW_SCHEDULE_ACTIVE,           /**< 随动周期正在执行。 */
} od2_follow_schedule_mode_t;

#define OD2_FOLLOW_ACTIVE_TICK_MS 50U /**< 随动执行阶段调度周期，单位 ms。 */

/** 桌高变化随动的完整运行状态。 */
typedef struct od2_follow_status {
    od2_follow_state_t state;
    bool               follow_enabled;
    uint8_t            follow_safe_distance_mm;
    /* 触发随动的桌高变化阈值，单位毫米。 */
    uint16_t follow_height_delta_mm;
    /* 当前是否存在正在执行的自动内收或外伸周期。 */
    bool         cycle_active;
    bool         completion_success;
    uint32_t     completion_sequence;
    od2_status_t completion_error;
    uint32_t     completion_os_error;
} od2_follow_status_t;

od2_status_t od2_follow_service_start(void);
void         od2_follow_service_stop(void);
od2_status_t od2_follow_service_set_enabled(bool follow_enabled);
od2_status_t od2_follow_service_set_safe_distance(uint8_t distance_mm);
/** @brief 设置触发随动的桌高变化阈值，单位毫米。 */
od2_status_t od2_follow_service_set_height_delta(uint16_t height_delta_mm);
/** @brief 取消当前自动周期并保持随动模式开关状态。 */
void od2_follow_service_cancel_cycle(void);
void od2_follow_service_abandon_cycle(bool canceled_by_stop);
/** @brief 获取当前随动调度阶段。 */
od2_follow_schedule_mode_t od2_follow_service_schedule_mode(void);
/** @brief 判断是否存在需要立即处理的开关或配置变化。 */
bool od2_follow_service_has_immediate_update(void);
void od2_follow_service_set_tof_count(size_t count);
void od2_follow_service_set_tof(const od2_tof_slot_t *slot, size_t index);
void od2_follow_service_update(
    const od2_desk_snapshot_t *desk, const od2_keyboard_snapshot_t *keyboard, uint32_t now_ms);
bool od2_follow_service_get_state(od2_follow_state_t *state);
bool od2_follow_service_get_status(od2_follow_status_t *status);

#endif /* !OD2_FOLLOW_SERVICE_H */
