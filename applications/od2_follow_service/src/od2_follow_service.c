/**
 * @file od2_follow_service.c
 * @brief 实现基于距离快照和键盘组件接口的随动状态机。
 */
#include "od2_follow_service.h"

#include <math.h>
#include <string.h>

#include "app_log.h"
#include "od2_keyboard.h"

enum {
    FOLLOW_SAFE_DISTANCE_MM = 20,
    FOLLOW_FAR_TRIGGER_MM = 100,
    FOLLOW_FAR_CLEAR_MM = 90,
    FOLLOW_NEAR_STOP_MM = 8,
    FOLLOW_STABLE_MS = 1000U,
    FOLLOW_DESK_STABLE_MS = 500U,
    FOLLOW_SAMPLE_MAX_AGE_MS = 1000U,
    FOLLOW_DEADBAND_MM = 4,
    FOLLOW_REACQUIRE_MIN_MM = FOLLOW_SAFE_DISTANCE_MM + FOLLOW_DEADBAND_MM,
};

static const char *TAG = "od2_follow";
static const float s_follow_step_mm = 20.0F;
static bool s_started;
static bool s_follow_enabled;
static bool s_coordination_enabled;
static od2_follow_state_t s_state;
static od2_tof_slot_t s_tof[3];
static size_t s_tof_count;
static uint32_t s_last_desk_move_ms;
static uint32_t s_far_started_ms;
static float s_last_target_mm;
static bool s_target_present;

/* 判断 TOF 槽样本是否仍可用于自动运动。 */
static bool slot_sample_is_fresh(const od2_tof_slot_t *slot, uint32_t now_ms)
{
    return slot != NULL && slot->sample_present &&
           now_ms - slot->sampled_ms <= FOLLOW_SAMPLE_MAX_AGE_MS;
}

/* 返回三路新鲜有效样本中的最近距离；无有效样本时停止自动运动。 */
static bool follow_distance_valid(float *distance_mm, uint32_t now_ms)
{
    if (distance_mm == NULL) {
        return false;
    }
    bool found = false;
    float nearest_mm = 0.0F;
    for (size_t index = 0U; index < s_tof_count; ++index) {
        const od2_tof_slot_t *slot = &s_tof[index];
        if (slot_sample_is_fresh(slot, now_ms) && slot->ready && slot->distance_valid &&
            !slot->too_close && isfinite(slot->distance_mm) &&
            (!found || slot->distance_mm < nearest_mm)) {
            nearest_mm = slot->distance_mm;
            found = true;
        }
    }
    *distance_mm = nearest_mm;
    return found;
}

/* 联动伸出只要求中间 TOF 新鲜且驱动就绪，距离有效性由近障联锁处理。 */
static bool linked_tof_healthy(uint32_t now_ms)
{
    const size_t linked_index = s_tof_count > 1U ? 1U : 0U;
    return slot_sample_is_fresh(&s_tof[linked_index], now_ms) && s_tof[linked_index].ready;
}

/* 检查三路 TOF 中是否存在新鲜近障。 */
static bool any_too_close(uint32_t now_ms)
{
    for (size_t index = 0U; index < s_tof_count; ++index) {
        const od2_tof_slot_t *slot = &s_tof[index];
        if (slot_sample_is_fresh(slot, now_ms) && (slot->too_close ||
            (slot->distance_valid && slot->distance_mm <= FOLLOW_NEAR_STOP_MM))) {
            return true;
        }
    }
    return false;
}

/* 执行一次有限目标移动，目标始终由键盘组件接口钳制。 */
static void move_toward(float delta_mm)
{
    float target_mm = s_last_target_mm + delta_mm;
    const float maximum_mm = od2_keyboard_command_max_mm();
    if (maximum_mm <= 0.0F) {
        return;
    }
    if (target_mm < 1.0F) {
        target_mm = 1.0F;
    }
    if (target_mm > maximum_mm) {
        target_mm = maximum_mm;
    }
    if (od2_keyboard_set_target_mm(target_mm) == ESP_OK) {
        s_last_target_mm = target_mm;
    }
}

esp_err_t od2_follow_service_start(void)
{
    if (s_started) {
        return ESP_OK;
    }
    memset(s_tof, 0, sizeof(s_tof));
    s_tof_count = 0U;
    s_state = OD2_FOLLOW_DISABLED;
    s_last_target_mm = 1.0F;
    s_target_present = false;
    s_started = true;
    return ESP_OK;
}

void od2_follow_service_stop(void)
{
    if (s_started) {
        (void)od2_keyboard_stop_motion();
    }
    s_started = false;
    s_state = OD2_FOLLOW_DISABLED;
}

esp_err_t od2_follow_service_set_enabled(bool follow_enabled, bool coordination_enabled)
{
    if (!s_started) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!follow_enabled) {
        (void)od2_keyboard_stop_motion();
    }
    const bool settings_changed =
        follow_enabled != s_follow_enabled || coordination_enabled != s_coordination_enabled;
    s_follow_enabled = follow_enabled;
    s_coordination_enabled = coordination_enabled;
    s_state = (follow_enabled || coordination_enabled) ? OD2_FOLLOW_PRECHECK : OD2_FOLLOW_DISABLED;
    s_far_started_ms = 0U;
    if (!follow_enabled || settings_changed) {
        s_target_present = false;
    }
    return ESP_OK;
}

void od2_follow_service_set_tof(const od2_tof_slot_t *slot, size_t index)
{
    if (slot != NULL && index < 3U) {
        s_tof[index] = *slot;
    }
}

void od2_follow_service_set_tof_count(size_t count)
{
    s_tof_count = count > 3U ? 3U : count;
}

void od2_follow_service_update(const od2_desk_snapshot_t *desk,
                               const od2_keyboard_snapshot_t *keyboard,
                               uint32_t now_ms)
{
    if (!s_started || (!s_follow_enabled && !s_coordination_enabled) || desk == NULL ||
        keyboard == NULL) {
        return;
    }
    s_last_target_mm = keyboard->position_mm >= 0.0F ? keyboard->position_mm : s_last_target_mm;
    if (!keyboard->origin_valid || keyboard->fault || keyboard->outer_limit_reached) {
        s_state = keyboard->outer_limit_reached ? OD2_FOLLOW_STOPPING : OD2_FOLLOW_FAULT;
        s_target_present = false;
        (void)od2_keyboard_stop_motion();
        return;
    }
    if (any_too_close(now_ms)) {
        s_state = OD2_FOLLOW_STOPPING;
        (void)od2_keyboard_emergency_stop();
        s_far_started_ms = 0U;
        s_target_present = false;
        return;
    }
    if (desk->moving || !desk->height_valid) {
        s_last_desk_move_ms = now_ms;
        s_state = OD2_FOLLOW_STOPPING;
        (void)od2_keyboard_stop_motion();
        s_far_started_ms = 0U;
        return;
    }
    if (s_coordination_enabled && now_ms - s_last_desk_move_ms < FOLLOW_DESK_STABLE_MS) {
        s_state = OD2_FOLLOW_WAIT_DESK_STABLE;
        return;
    }
    if (keyboard->moving) {
        return;
    }
    if (s_coordination_enabled && !s_follow_enabled) {
        s_state = OD2_FOLLOW_WAIT_DESK_ACTIVITY;
        return;
    }
    if (s_coordination_enabled) {
        if (!linked_tof_healthy(now_ms)) {
            s_state = OD2_FOLLOW_PRECHECK;
            (void)od2_keyboard_stop_motion();
            return;
        }
        s_state = OD2_FOLLOW_EXTENDING;
        if (keyboard->position_mm < 224.0F) {
            move_toward(s_follow_step_mm);
        } else {
            s_state = OD2_FOLLOW_ACTIVE;
        }
        return;
    }
    float distance_mm = 0.0F;
    if (!follow_distance_valid(&distance_mm, now_ms)) {
        s_target_present = false;
        s_state = OD2_FOLLOW_PRECHECK;
        (void)od2_keyboard_stop_motion();
        return;
    }
    const bool target_reacquired = !s_target_present;
    s_target_present = true;
    if (target_reacquired) {
        s_far_started_ms = 0U;
        APP_LOGI(TAG, "Follow target acquired distance=%.1f mm", distance_mm);
    }
    if (distance_mm < FOLLOW_SAFE_DISTANCE_MM - FOLLOW_DEADBAND_MM) {
        s_state = OD2_FOLLOW_RETRACTING;
        move_toward(-s_follow_step_mm);
        return;
    }
    if (target_reacquired && distance_mm > FOLLOW_REACQUIRE_MIN_MM) {
        s_state = OD2_FOLLOW_EXTENDING;
        move_toward(s_follow_step_mm);
        return;
    }
    if (s_far_started_ms != 0U && distance_mm < FOLLOW_FAR_CLEAR_MM) {
        s_far_started_ms = 0U;
    }
    if (distance_mm > FOLLOW_FAR_TRIGGER_MM) {
        if (s_far_started_ms == 0U) {
            s_far_started_ms = now_ms;
        }
        if (now_ms - s_far_started_ms >= FOLLOW_STABLE_MS) {
            s_state = OD2_FOLLOW_EXTENDING;
            move_toward(s_follow_step_mm);
            s_far_started_ms = 0U;
        }
        return;
    }
    s_state = OD2_FOLLOW_ACTIVE;
}

bool od2_follow_service_get_state(od2_follow_state_t *state)
{
    if (state == NULL || !s_started) {
        return false;
    }
    *state = s_state;
    return true;
}

bool od2_follow_service_get_status(od2_follow_status_t *status)
{
    if (status == NULL || !s_started) {
        return false;
    }
    status->state = s_state;
    status->follow_enabled = s_follow_enabled;
    status->coordination_enabled = s_coordination_enabled;
    return true;
}
