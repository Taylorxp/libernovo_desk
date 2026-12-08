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
    FOLLOW_TARGET_DEADBAND_MM = 1,
    FOLLOW_OUTER_COMPLETE_TOLERANCE_MM = 2,
    FOLLOW_NO_TARGET_CONFIRM_MS = 500U,
    FOLLOW_TIMEOUT_MS = 140000U,
    FOLLOW_TARGET_UPDATE_MS = 50U,
    FOLLOW_FAR_TRIGGER_MM = 100,
    FOLLOW_FAR_CLEAR_MM = 90,
    FOLLOW_NEAR_STOP_MM = 8,
    FOLLOW_STABLE_MS = 1000U,
    FOLLOW_DESK_STABLE_MS = 500U,
    FOLLOW_SAMPLE_MAX_AGE_MS = 1000U,
    FOLLOW_DEADBAND_MM = 4,
};

static const char *TAG = "od2_follow";
static const float s_follow_step_mm = 20.0F;
static bool s_started;
static bool s_follow_enabled;
static bool s_coordination_enabled;
static uint8_t s_follow_safe_distance_mm = OD2_KEYBOARD_FOLLOW_SAFE_DISTANCE_DEFAULT_MM;
static od2_follow_state_t s_state;
static od2_tof_slot_t s_tof[3];
static size_t s_tof_count;
static uint32_t s_last_desk_move_ms;
static uint32_t s_far_started_ms;
static float s_last_target_mm;
static bool s_target_present;
static bool s_follow_target_seen;
static bool s_follow_no_target_timing;
static uint32_t s_follow_started_ms;
static uint32_t s_follow_no_target_since_ms;
static uint32_t s_last_follow_target_ms;
static float s_last_position_mm;
static bool s_follow_outer_target;
static uint32_t s_completion_sequence;
static esp_err_t s_completion_error;
static uint32_t s_completion_os_error;
static bool s_completion_success;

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

/* 返回新鲜距离；近距离样本也参与一次性随动目标判断。 */
static bool follow_target_distance(float *distance_mm, uint32_t now_ms)
{
    if (distance_mm == NULL) {
        return false;
    }
    bool found = false;
    float nearest_mm = 0.0F;
    for (size_t index = 0U; index < s_tof_count; ++index) {
        const od2_tof_slot_t *slot = &s_tof[index];
        if (slot_sample_is_fresh(slot, now_ms) && slot->ready && slot->distance_valid &&
            isfinite(slot->distance_mm) && (!found || slot->distance_mm < nearest_mm)) {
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

/* 设置一次性随动目标，目标始终由键盘组件接口钳制。 */
static bool set_follow_target(float target_mm)
{
    const float maximum_mm = od2_keyboard_command_max_mm();
    if (maximum_mm <= 0.0F) {
        return false;
    }
    if (target_mm < 0.0F) {
        target_mm = 0.0F;
    }
    if (target_mm > maximum_mm) {
        target_mm = maximum_mm;
    }
    if (od2_keyboard_set_target_mm(target_mm) == ESP_OK) {
        s_last_target_mm = target_mm;
        return true;
    }
    return false;
}

/* 结束一次性随动并发布最终结果。 */
static void complete_follow(bool success, esp_err_t error, uint32_t os_error)
{
    if (!s_follow_enabled) {
        return;
    }
    s_follow_enabled = false;
    s_state = success ? OD2_FOLLOW_COMPLETED : OD2_FOLLOW_FAULT;
    s_completion_success = success;
    s_completion_error = error;
    s_completion_os_error = os_error;
    ++s_completion_sequence;
    APP_LOGI(TAG, "Follow completed success=%u distance_target_mm=%d position_mm=%.1f target_mm=%.1f",
             (unsigned int)success, (int)s_follow_safe_distance_mm, (double)s_last_position_mm,
             (double)s_last_target_mm);
}

/* 判断是否存在新鲜目标已经进入 20 mm 跟随距离。 */
static bool follow_target_reached(uint32_t now_ms)
{
    for (size_t index = 0U; index < s_tof_count; ++index) {
        const od2_tof_slot_t *slot = &s_tof[index];
        if (!slot_sample_is_fresh(slot, now_ms) || !slot->ready) {
            continue;
        }
        if (slot->too_close ||
            (slot->distance_valid && isfinite(slot->distance_mm) &&
             slot->distance_mm <= (float)s_follow_safe_distance_mm)) {
            return true;
        }
    }
    return false;
}

/* 推进一次性随动，距离大于 20 mm 时持续向外伸出。 */
static void update_one_shot_follow(const od2_desk_snapshot_t *desk,
                                   const od2_keyboard_snapshot_t *keyboard,
                                   uint32_t now_ms)
{
    if (!keyboard->origin_valid || keyboard->fault) {
        complete_follow(false, ESP_ERR_INVALID_STATE, OD2_ERROR_KEYBOARD_NOT_HOMED);
        return;
    }
    const float maximum_mm = od2_keyboard_command_max_mm();
    if (maximum_mm <= 0.0F) {
        complete_follow(false, ESP_ERR_INVALID_STATE, OD2_ERROR_POSITION_NOT_REACHED);
        return;
    }
    if (keyboard->outer_limit_reached) {
        if (s_follow_outer_target) {
            if (keyboard->moving) {
                (void)od2_keyboard_stop_motion();
            }
            complete_follow(true, ESP_OK, OD2_ERROR_NONE);
        } else {
            complete_follow(false, ESP_ERR_INVALID_STATE, OD2_ERROR_KEYBOARD_OUTER_STALL);
        }
        return;
    }
    if (s_follow_started_ms == 0U) {
        s_follow_started_ms = now_ms;
    }
    if (now_ms - s_follow_started_ms >= FOLLOW_TIMEOUT_MS) {
        (void)od2_keyboard_stop_motion();
        complete_follow(false, ESP_ERR_TIMEOUT, OD2_ERROR_TIMEOUT);
        return;
    }
    if (desk->moving || !desk->height_valid) {
        s_state = OD2_FOLLOW_WAIT_DESK_STABLE;
        (void)od2_keyboard_stop_motion();
        return;
    }
    if (s_follow_outer_target &&
        keyboard->position_mm >= maximum_mm - FOLLOW_OUTER_COMPLETE_TOLERANCE_MM) {
        if (keyboard->moving) {
            (void)od2_keyboard_stop_motion();
        }
        complete_follow(true, ESP_OK, OD2_ERROR_NONE);
        return;
    }
    if (follow_target_reached(now_ms)) {
        if (keyboard->moving) {
            (void)od2_keyboard_stop_motion();
        }
        complete_follow(true, ESP_OK, OD2_ERROR_NONE);
        return;
    }
    float distance_mm = 0.0F;
    const bool target_valid = follow_target_distance(&distance_mm, now_ms);
    if (target_valid) {
        s_follow_no_target_timing = false;
        if (!s_follow_target_seen) {
            s_follow_target_seen = true;
            APP_LOGI(TAG, "One-shot follow target acquired distance=%.1f mm", (double)distance_mm);
        }
        float current_mm = keyboard->position_mm >= 0.0F ? keyboard->position_mm : s_last_target_mm;
        float target_mm = current_mm + distance_mm - (float)s_follow_safe_distance_mm;
        if (target_mm < s_last_target_mm) {
            target_mm = s_last_target_mm;
        }
        if (now_ms - s_last_follow_target_ms >= FOLLOW_TARGET_UPDATE_MS &&
            (!keyboard->moving || target_mm > s_last_target_mm + FOLLOW_TARGET_DEADBAND_MM)) {
            s_last_follow_target_ms = now_ms;
            s_state = OD2_FOLLOW_EXTENDING;
            if (set_follow_target(target_mm) && target_mm >= maximum_mm) {
                s_follow_outer_target = true;
            }
        }
        return;
    }
    if (!s_follow_no_target_timing) {
        s_follow_no_target_timing = true;
        s_follow_no_target_since_ms = now_ms;
        s_state = OD2_FOLLOW_PRECHECK;
        return;
    }
    if (now_ms - s_follow_no_target_since_ms < FOLLOW_NO_TARGET_CONFIRM_MS) {
        return;
    }
    s_state = OD2_FOLLOW_EXTENDING;
    s_follow_outer_target = true;
    if (keyboard->position_mm >= maximum_mm - FOLLOW_OUTER_COMPLETE_TOLERANCE_MM) {
        if (keyboard->moving) {
            (void)od2_keyboard_stop_motion();
        }
        complete_follow(true, ESP_OK, OD2_ERROR_NONE);
        return;
    }
    if (now_ms - s_last_follow_target_ms >= FOLLOW_TARGET_UPDATE_MS) {
        s_last_follow_target_ms = now_ms;
        (void)set_follow_target(maximum_mm);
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
    s_follow_target_seen = false;
    s_follow_no_target_timing = false;
    s_follow_started_ms = 0U;
    s_follow_no_target_since_ms = 0U;
    s_last_follow_target_ms = 0U;
    s_last_position_mm = 1.0F;
    s_follow_outer_target = false;
    s_completion_sequence = 0U;
    s_completion_error = ESP_OK;
    s_completion_os_error = OD2_ERROR_NONE;
    s_completion_success = false;
    s_started = true;
    return ESP_OK;
}

void od2_follow_service_stop(void)
{
    if (s_started) {
        (void)od2_keyboard_stop_motion();
    }
    s_follow_enabled = false;
    s_coordination_enabled = false;
    s_follow_safe_distance_mm = OD2_KEYBOARD_FOLLOW_SAFE_DISTANCE_DEFAULT_MM;
    s_started = false;
    s_state = OD2_FOLLOW_DISABLED;
}

esp_err_t od2_follow_service_set_enabled(bool follow_enabled, bool coordination_enabled)
{
    if (!s_started) {
        return ESP_ERR_INVALID_STATE;
    }
    if (follow_enabled && s_follow_enabled) {
        s_coordination_enabled = coordination_enabled;
        return ESP_OK;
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
    if (follow_enabled) {
        s_follow_target_seen = false;
        s_follow_no_target_timing = false;
        s_follow_started_ms = 0U;
        s_follow_no_target_since_ms = 0U;
        s_last_follow_target_ms = 0U;
        s_follow_outer_target = false;
        s_completion_success = false;
        s_completion_error = ESP_OK;
        s_completion_os_error = OD2_ERROR_NONE;
    }
    if (!follow_enabled || settings_changed) {
        s_target_present = false;
    }
    return ESP_OK;
}

esp_err_t od2_follow_service_set_safe_distance(uint8_t distance_mm)
{
    if (!s_started) {
        return ESP_ERR_INVALID_STATE;
    }
    if (distance_mm < OD2_KEYBOARD_FOLLOW_SAFE_DISTANCE_MIN_MM ||
        distance_mm > OD2_KEYBOARD_FOLLOW_SAFE_DISTANCE_MAX_MM) {
        return ESP_ERR_INVALID_ARG;
    }
    s_follow_safe_distance_mm = distance_mm;
    APP_LOGI(TAG, "Follow safe distance set: %u mm", (unsigned)distance_mm);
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
    s_last_position_mm = s_last_target_mm;
    if (s_follow_enabled) {
        update_one_shot_follow(desk, keyboard, now_ms);
        return;
    }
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
    if (distance_mm < (float)s_follow_safe_distance_mm - FOLLOW_DEADBAND_MM) {
        s_state = OD2_FOLLOW_RETRACTING;
        move_toward(-s_follow_step_mm);
        return;
    }
    if (target_reacquired &&
        distance_mm > (float)(s_follow_safe_distance_mm + FOLLOW_DEADBAND_MM)) {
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
    status->follow_safe_distance_mm = s_follow_safe_distance_mm;
    status->completion_success = s_completion_success;
    status->completion_sequence = s_completion_sequence;
    status->completion_error = s_completion_error;
    status->completion_os_error = s_completion_os_error;
    return true;
}
