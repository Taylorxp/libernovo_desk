/**
 * @file follow_service.h
 * @brief 声明桌高变化随动状态机接口。
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "app_observation.h"
#include "app_status.h"
#include "keyboard_device_contract.h"

/** 随动状态机当前所需的调度频率。 */
typedef enum follow_schedule_mode {
    APP_FOLLOW_SCHEDULE_OFF = 0,          /**< 随动关闭。 */
    APP_FOLLOW_SCHEDULE_WAIT_DESK_SAMPLE, /**< 等待新的桌高反馈样本。 */
    APP_FOLLOW_SCHEDULE_ACTIVE,           /**< 随动周期正在执行。 */
} follow_schedule_mode_t;

#define APP_FOLLOW_ACTIVE_TICK_MS 50U /**< 随动执行阶段调度周期，单位 ms。 */

app_status_t follow_service_start(void);
void         follow_service_stop(void);
app_status_t follow_service_set_enabled(bool follow_enabled);
app_status_t follow_service_set_safe_distance(uint8_t distance_mm);
/** @brief 设置触发随动的桌高变化阈值，单位毫米。 */
app_status_t follow_service_set_height_delta(uint16_t height_delta_mm);
/** @brief 取消当前自动周期并保持随动模式开关状态。 */
void follow_service_cancel_cycle(void);
void follow_service_abandon_cycle(bool canceled_by_stop);
/** @brief 获取当前随动调度阶段。 */
follow_schedule_mode_t follow_service_schedule_mode(void);
/** @brief 判断是否存在需要立即处理的开关或配置变化。 */
bool follow_service_has_immediate_update(void);
void follow_service_set_tof_count(size_t count);
void follow_service_set_tof(const tof_slot_t *slot, size_t index);
void follow_service_update(const desk_snapshot_t *desk, const keyboard_service_snapshot_t *keyboard, uint32_t now_ms);
bool follow_service_get_state(follow_state_t *state);
bool follow_service_get_status(follow_service_status_t *status);
