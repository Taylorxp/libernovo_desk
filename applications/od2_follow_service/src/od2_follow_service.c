/**
 * @file od2_follow_service.c
 * @brief 实现桌高变化监控、自动内收、TOF 跟随外伸和升降联动。
 */
#include "od2_follow_service.h"

#include <math.h>
#include <string.h>

#include "app_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "od2_keyboard.h"

enum {
    FOLLOW_TARGET_DEADBAND_MM = 1,
    FOLLOW_OUTER_COMPLETE_TOLERANCE_MM = 2,
    FOLLOW_NO_TARGET_CONFIRM_MS = 200U,
    FOLLOW_TARGET_UPDATE_MS = 50U,
    FOLLOW_RETRACT_RETRY_MS = 500U,
    FOLLOW_TRIGGER_RETRY_MS = 500U,
    FOLLOW_DESK_STABLE_MS = 150U,
    FOLLOW_COORDINATION_STABLE_MS = 500U,
    FOLLOW_DESK_SAMPLE_MAX_AGE_MS = 300U,
    FOLLOW_ARRIVAL_STABLE_MS = 200U,
    FOLLOW_LOOP_RESTORE_TIMEOUT_MS = 500U,
    FOLLOW_DISTANCE_HISTORY_FRAMES = 3U,
    FOLLOW_SAMPLE_MAX_AGE_MS = 1000U,
    FOLLOW_RETRACT_COMPLETE_TOLERANCE_MM = 1,
    FOLLOW_FAR_TRIGGER_MM = 100,
    FOLLOW_FAR_CLEAR_MM = 90,
    FOLLOW_NEAR_STOP_MM = 8,
    FOLLOW_STABLE_MS = 1000U,
    FOLLOW_DEADBAND_MM = 4,
};

static const char *TAG = "od2_follow";
static const float s_follow_step_mm = 20.0F;
static bool s_started;
static bool s_follow_enabled;
static bool s_coordination_enabled;
static uint8_t s_follow_safe_distance_mm = OD2_KEYBOARD_FOLLOW_SAFE_DISTANCE_DEFAULT_MM;
static uint16_t s_follow_height_delta_mm = OD2_KEYBOARD_FOLLOW_HEIGHT_DELTA_DEFAULT_MM;
static od2_follow_state_t s_state;
static od2_tof_slot_t s_tof[3];
static size_t s_tof_count;
static uint32_t s_last_desk_move_ms;
static uint32_t s_far_started_ms;
static float s_last_target_mm;
static bool s_target_present;
static float s_last_position_mm;
static int32_t s_height_baseline_mm;
static bool s_height_baseline_valid;
static bool s_cycle_active;
static bool s_cycle_outer_target;
static uint32_t s_last_follow_target_ms;
static float s_distance_history_mm[FOLLOW_DISTANCE_HISTORY_FRAMES];
static size_t s_distance_history_count;
static uint32_t s_distance_history_sample_ms;
static bool s_no_target_timing;
static uint32_t s_no_target_since_ms;
static uint32_t s_desk_stable_since_ms;
static int32_t s_last_desk_height_mm;
static uint32_t s_arrival_since_ms;
static uint32_t s_loop_restore_started_ms;
static bool s_loop_restore_requested;
static uint32_t s_completion_sequence;
static esp_err_t s_completion_error;
static uint32_t s_completion_os_error;
static bool s_completion_success;
static bool s_immediate_update_requested;
static uint32_t s_trigger_retry_after_ms;
static od2_follow_status_t s_published_status;
static portMUX_TYPE s_status_lock = portMUX_INITIALIZER_UNLOCKED;

/* 发布可供手控、BLE 和诊断任务读取的原子状态快照。 */
static void prv_publish_status(void)
{
    od2_follow_status_t next = {
        .state = s_state,
        .follow_enabled = s_follow_enabled,
        .coordination_enabled = s_coordination_enabled,
        .follow_safe_distance_mm = s_follow_safe_distance_mm,
        .follow_height_delta_mm = s_follow_height_delta_mm,
        .cycle_active = s_cycle_active,
        .completion_success = s_completion_success,
        .completion_sequence = s_completion_sequence,
        .completion_error = s_completion_error,
        .completion_os_error = s_completion_os_error,
    };
    portENTER_CRITICAL(&s_status_lock);
    s_published_status = next;
    portEXIT_CRITICAL(&s_status_lock);
}

/* 仅在运行状态发生变化时发布状态，避免控制节拍反复写入。 */
static void prv_set_state(od2_follow_state_t state)
{
    if (state == OD2_FOLLOW_EXTENDING && s_state != OD2_FOLLOW_EXTENDING) {
        s_arrival_since_ms = 0U;
        s_loop_restore_requested = false;
    }
    if (s_state != state) {
        s_state = state;
        prv_publish_status();
    }
}

/* 判断 TOF 槽样本是否仍可用于自动运动。 */
static bool slot_sample_is_fresh(const od2_tof_slot_t *slot, uint32_t now_ms)
{
    return slot != NULL && slot->sample_present &&
           now_ms - slot->sampled_ms <= FOLLOW_SAMPLE_MAX_AGE_MS;
}

/* 返回全部新鲜样本中的最近距离、采样时刻和过近标记。 */
static bool nearest_tof_distance(float *distance_mm, bool *is_too_close,
                                 uint32_t *sample_ms, uint32_t now_ms)
{
    if (distance_mm == NULL || is_too_close == NULL || sample_ms == NULL) {
        return false;
    }
    bool found = false;
    float nearest_mm = 0.0F;
    bool nearest_too_close = false;
    uint32_t nearest_sample_ms = 0U;
    for (size_t index = 0U; index < s_tof_count; ++index) {
        const od2_tof_slot_t *slot = &s_tof[index];
        if (slot_sample_is_fresh(slot, now_ms) && slot->ready && slot->distance_valid &&
            isfinite(slot->distance_mm) && (!found || slot->distance_mm < nearest_mm)) {
            nearest_mm = slot->distance_mm;
            nearest_too_close = slot->too_close;
            nearest_sample_ms = slot->sampled_ms;
            found = true;
        }
    }
    *distance_mm = nearest_mm;
    *is_too_close = nearest_too_close;
    *sample_ms = nearest_sample_ms;
    return found;
}

/* 返回三帧中值滤波后的最近距离，降低单帧跳变对目标位置的影响。 */
static bool filtered_tof_distance(float *distance_mm, bool *is_too_close, uint32_t now_ms)
{
    float nearest_mm = 0.0F;
    bool nearest_too_close = false;
    uint32_t sample_ms = 0U;
    if (!nearest_tof_distance(&nearest_mm, &nearest_too_close, &sample_ms, now_ms)) {
        s_distance_history_count = 0U;
        s_distance_history_sample_ms = 0U;
        return false;
    }
    if (s_distance_history_count == 0U || sample_ms != s_distance_history_sample_ms) {
        if (s_distance_history_count < FOLLOW_DISTANCE_HISTORY_FRAMES) {
            ++s_distance_history_count;
        }
        for (size_t index = s_distance_history_count - 1U; index > 0U; --index) {
            s_distance_history_mm[index] = s_distance_history_mm[index - 1U];
        }
        s_distance_history_mm[0] = nearest_mm;
        s_distance_history_sample_ms = sample_ms;
    }
    float sorted[FOLLOW_DISTANCE_HISTORY_FRAMES];
    for (size_t index = 0U; index < s_distance_history_count; ++index) {
        sorted[index] = s_distance_history_mm[index];
    }
    for (size_t left = 0U; left + 1U < s_distance_history_count; ++left) {
        for (size_t right = left + 1U; right < s_distance_history_count; ++right) {
            if (sorted[right] < sorted[left]) {
                const float temporary = sorted[left];
                sorted[left] = sorted[right];
                sorted[right] = temporary;
            }
        }
    }
    *distance_mm = sorted[s_distance_history_count / 2U];
    *is_too_close = nearest_too_close;
    return true;
}

/* 联动伸出只要求主 TOF 新鲜且驱动就绪，距离有效性由近障联锁处理。 */
static bool linked_tof_healthy(uint32_t now_ms)
{
    const size_t linked_index = s_tof_count > 1U ? 1U : 0U;
    return slot_sample_is_fresh(&s_tof[linked_index], now_ms) && s_tof[linked_index].ready;
}

/* 检查全部 TOF 中是否存在新鲜近障。 */
static bool any_too_close(uint32_t now_ms)
{
    for (size_t index = 0U; index < s_tof_count; ++index) {
        const od2_tof_slot_t *slot = &s_tof[index];
        if (slot_sample_is_fresh(slot, now_ms) &&
            (slot->too_close ||
             (slot->distance_valid && slot->distance_mm <= FOLLOW_NEAR_STOP_MM))) {
            return true;
        }
    }
    return false;
}

/* 执行一次升降联动的小步移动。 */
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

/* 将目标钳制到注册驱动声明的普通行程内。 */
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
    if (s_last_target_mm > 0.0F &&
        fabsf(target_mm - s_last_target_mm) < 0.5F) {
        return true;
    }
    if (od2_keyboard_set_target_mm(target_mm) == ESP_OK) {
        s_last_target_mm = target_mm;
        s_arrival_since_ms = 0U;
        s_last_follow_target_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
        APP_LOGI(TAG, "Follow target updated target_mm=%.1f position_mm=%.1f",
                 (double)target_mm, (double)s_last_position_mm);
        return true;
    }
    return false;
}

/* 判断桌面停止并保持同一高度超过稳定窗口。 */
static bool desk_is_stable(const od2_desk_snapshot_t *desk, uint32_t now_ms)
{
    if (desk == NULL || desk->moving || !desk->height_valid ||
        now_ms - desk->sampled_ms > FOLLOW_DESK_SAMPLE_MAX_AGE_MS) {
        s_desk_stable_since_ms = now_ms;
        s_last_desk_height_mm = desk != NULL ? desk->height_mm : 0;
        return false;
    }
    if (s_last_desk_height_mm != desk->height_mm) {
        s_last_desk_height_mm = desk->height_mm;
        s_desk_stable_since_ms = now_ms;
        return false;
    }
    if (s_desk_stable_since_ms == 0U) {
        s_desk_stable_since_ms = now_ms;
    }
    return s_desk_stable_since_ms != 0U &&
           now_ms - s_desk_stable_since_ms >= FOLLOW_DESK_STABLE_MS;
}

/* 记录周期成功并回到等待下一次桌高变化。 */
static void complete_cycle(const od2_desk_snapshot_t *desk)
{
    s_cycle_active = false;
    s_cycle_outer_target = false;
    s_no_target_timing = false;
    s_distance_history_count = 0U;
    s_distance_history_sample_ms = 0U;
    s_arrival_since_ms = 0U;
    s_loop_restore_requested = false;
    s_trigger_retry_after_ms = 0U;
    s_completion_success = true;
    s_completion_error = ESP_OK;
    s_completion_os_error = OD2_ERROR_NONE;
    ++s_completion_sequence;
    if (desk != NULL && desk->height_valid) {
        s_height_baseline_mm = desk->height_mm;
        s_height_baseline_valid = true;
    } else {
        s_height_baseline_valid = false;
    }
    prv_set_state(OD2_FOLLOW_WAIT_DESK_ACTIVITY);
    prv_publish_status();
    APP_LOGI(TAG, "Follow cycle completed desk_height_mm=%ld keyboard_mm=%.1f",
             (long)(desk != NULL ? desk->height_mm : 0),
             (double)s_last_position_mm);
}

/* 终止当前自动周期，但保持随动模式可继续接收新的桌高变化。 */
static void fail_cycle(esp_err_t error, uint32_t os_error)
{
    if (s_cycle_active) {
        (void)od2_keyboard_stop_motion();
    }
    s_cycle_active = false;
    s_cycle_outer_target = false;
    s_no_target_timing = false;
    s_distance_history_count = 0U;
    s_distance_history_sample_ms = 0U;
    s_arrival_since_ms = 0U;
    s_loop_restore_requested = false;
    s_trigger_retry_after_ms =
        (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS) + FOLLOW_TRIGGER_RETRY_MS;
    s_completion_success = false;
    s_completion_error = error;
    s_completion_os_error = os_error;
    prv_set_state(OD2_FOLLOW_FAULT);
    prv_publish_status();
    APP_LOGW(TAG, "Follow cycle stopped error=%s os_error=0x%08lx",
             esp_err_to_name(error), (unsigned long)os_error);
}

/* 开启一个桌高变化周期，先使用绝对位置 0 mm 内收并保留机械原点。 */
static bool start_cycle(const od2_desk_snapshot_t *desk,
                        const od2_keyboard_snapshot_t *keyboard,
                        uint32_t now_ms)
{
    (void)now_ms;
    if (desk == NULL || keyboard == NULL || !keyboard->origin_valid || keyboard->fault) {
        return false;
    }
    if (od2_keyboard_set_target_mm(0.0F) != ESP_OK) {
        return false;
    }
    s_cycle_active = true;
    s_cycle_outer_target = false;
    s_no_target_timing = false;
    s_last_follow_target_ms = 0U;
    s_distance_history_count = 0U;
    s_distance_history_sample_ms = 0U;
    s_arrival_since_ms = 0U;
    s_loop_restore_requested = false;
    s_trigger_retry_after_ms = 0U;
    s_last_target_mm = 0.0F;
    prv_set_state(OD2_FOLLOW_RETRACTING);
    const int32_t height_delta_mm = desk->height_mm - s_height_baseline_mm;
    APP_LOGI(TAG, "Follow cycle started direction=%s baseline_mm=%ld current_mm=%ld "
                  "height_delta_mm=%ld threshold_mm=%u",
             height_delta_mm >= 0 ? "up" : "down",
             (long)s_height_baseline_mm, (long)desk->height_mm,
             (long)height_delta_mm,
             (unsigned)s_follow_height_delta_mm);
    return true;
}

/* 按实时小桌板位置计算 TOF 安全目标，无有效目标时使用普通行程上限。 */
static bool command_safe_follow_target(const od2_keyboard_snapshot_t *keyboard,
                                       uint32_t now_ms)
{
    const float maximum_mm = od2_keyboard_command_max_mm();
    if (maximum_mm <= 0.0F || keyboard == NULL || keyboard->position_mm < 0.0F) {
        return false;
    }
    if (now_ms - keyboard->sampled_ms > FOLLOW_SAMPLE_MAX_AGE_MS) {
        return false;
    }
    float distance_mm = 0.0F;
    bool too_close = false;
    const bool target_valid = filtered_tof_distance(&distance_mm, &too_close, now_ms);
    if (!target_valid || too_close ||
        distance_mm <= (float)s_follow_safe_distance_mm + FOLLOW_TARGET_DEADBAND_MM) {
        s_cycle_outer_target = true;
        return set_follow_target(maximum_mm);
    }
    float target_mm = keyboard->position_mm + distance_mm -
                      (float)s_follow_safe_distance_mm;
    if (target_mm <= keyboard->position_mm + FOLLOW_TARGET_DEADBAND_MM) {
        s_cycle_outer_target = true;
        return set_follow_target(maximum_mm);
    }
    if (target_mm >= maximum_mm - FOLLOW_OUTER_COMPLETE_TOLERANCE_MM) {
        s_cycle_outer_target = true;
        return set_follow_target(maximum_mm);
    }
    s_cycle_outer_target = false;
    if (s_last_target_mm > 0.0F &&
        fabsf(target_mm - s_last_target_mm) < FOLLOW_TARGET_DEADBAND_MM) {
        return true;
    }
    return set_follow_target(target_mm);
}

/* 到位后无条件停止速度环并等待驱动确认电流环恢复。 */
static void begin_follow_stop(uint32_t now_ms)
{
    if (!s_loop_restore_requested) {
        (void)od2_keyboard_stop_motion();
        s_loop_restore_requested = true;
        s_loop_restore_started_ms = now_ms;
        APP_LOGI(TAG, "Follow target reached; waiting for current loop restore");
    }
    prv_set_state(OD2_FOLLOW_STOPPING);
}

/* 等待电流环确认；超时则保持故障，避免静默停留在速度环。 */
static void update_follow_stop(const od2_desk_snapshot_t *desk,
                               const od2_keyboard_snapshot_t *keyboard,
                               uint32_t now_ms)
{
    if (keyboard->current_loop_active && !keyboard->moving) {
        complete_cycle(desk);
        return;
    }
    if (now_ms - s_loop_restore_started_ms >= FOLLOW_LOOP_RESTORE_TIMEOUT_MS) {
        fail_cycle(ESP_ERR_TIMEOUT, OD2_ERROR_TIMEOUT);
        return;
    }
    if (now_ms - s_loop_restore_started_ms >= 200U &&
        now_ms - s_last_follow_target_ms >= 200U) {
        (void)od2_keyboard_stop_motion();
        s_last_follow_target_ms = now_ms;
    }
}

/* 推进外伸并判断普通目标或最外端是否完成。 */
static void update_follow_output(const od2_desk_snapshot_t *desk,
                                 const od2_keyboard_snapshot_t *keyboard,
                                 uint32_t now_ms)
{
    const float maximum_mm = od2_keyboard_command_max_mm();
    if (maximum_mm <= 0.0F || keyboard->position_mm < 0.0F) {
        fail_cycle(ESP_ERR_INVALID_STATE, OD2_ERROR_POSITION_NOT_REACHED);
        return;
    }
    if (keyboard->outer_limit_reached) {
        if (s_cycle_outer_target) {
            begin_follow_stop(now_ms);
        } else {
            fail_cycle(ESP_ERR_INVALID_STATE, OD2_ERROR_KEYBOARD_OUTER_STALL);
        }
        return;
    }
    if (s_cycle_outer_target &&
        keyboard->position_mm >= maximum_mm - FOLLOW_OUTER_COMPLETE_TOLERANCE_MM) {
        begin_follow_stop(now_ms);
        return;
    }
    const bool target_reached =
        !keyboard->moving &&
        fabsf(keyboard->position_mm - s_last_target_mm) <=
            FOLLOW_OUTER_COMPLETE_TOLERANCE_MM;
    if (target_reached) {
        if (s_arrival_since_ms == 0U) {
            s_arrival_since_ms = now_ms;
        } else if (now_ms - s_arrival_since_ms >= FOLLOW_ARRIVAL_STABLE_MS) {
            begin_follow_stop(now_ms);
            return;
        }
    } else {
        s_arrival_since_ms = 0U;
    }
    float distance_mm = 0.0F;
    bool too_close = false;
    const bool has_target = filtered_tof_distance(&distance_mm, &too_close, now_ms);
    if (has_target && !too_close) {
        s_no_target_timing = false;
        if (now_ms - s_last_follow_target_ms >= FOLLOW_TARGET_UPDATE_MS) {
            (void)command_safe_follow_target(keyboard, now_ms);
        }
        return;
    }
    if (!s_no_target_timing) {
        s_no_target_timing = true;
        s_no_target_since_ms = now_ms;
        return;
    }
    if (now_ms - s_no_target_since_ms < FOLLOW_NO_TARGET_CONFIRM_MS) {
        return;
    }
    s_cycle_outer_target = true;
    if (keyboard->position_mm >= maximum_mm - FOLLOW_OUTER_COMPLETE_TOLERANCE_MM) {
        begin_follow_stop(now_ms);
        return;
    }
    if (now_ms - s_last_follow_target_ms >= FOLLOW_TARGET_UPDATE_MS) {
        (void)set_follow_target(maximum_mm);
    }
}

/* 推进桌高变化监控周期；内收途中桌面停止时直接转为跟随外伸。 */
static void update_height_follow(const od2_desk_snapshot_t *desk,
                                 const od2_keyboard_snapshot_t *keyboard,
                                 uint32_t now_ms)
{
    if (keyboard->fault) {
        if (s_cycle_active) {
            fail_cycle(ESP_ERR_INVALID_STATE, OD2_ERROR_KEYBOARD_FAULT);
        } else {
            prv_set_state(OD2_FOLLOW_FAULT);
        }
        return;
    }
    if (!keyboard->origin_valid) {
        if (s_cycle_active) {
            fail_cycle(ESP_ERR_INVALID_STATE, OD2_ERROR_KEYBOARD_NOT_HOMED);
        } else {
            prv_set_state(OD2_FOLLOW_PRECHECK);
        }
        return;
    }
    if (!desk->height_valid) {
        prv_set_state(OD2_FOLLOW_PRECHECK);
        return;
    }
    if (s_state == OD2_FOLLOW_STOPPING) {
        update_follow_stop(desk, keyboard, now_ms);
        return;
    }
    const bool desk_stable = desk_is_stable(desk, now_ms);
    if (!s_cycle_active) {
        if ((int32_t)(now_ms - s_trigger_retry_after_ms) < 0) {
            prv_set_state(OD2_FOLLOW_PRECHECK);
            return;
        }
        if (!s_height_baseline_valid) {
            s_height_baseline_mm = desk->height_mm;
            s_height_baseline_valid = true;
            APP_LOGI(TAG, "Follow baseline set height_mm=%ld delta_mm=%u",
                     (long)s_height_baseline_mm, (unsigned)s_follow_height_delta_mm);
        }
        const int32_t height_delta_mm = desk->height_mm - s_height_baseline_mm;
        const uint32_t absolute_delta_mm =
            (uint32_t)(height_delta_mm >= 0 ? height_delta_mm : -height_delta_mm);
        if (absolute_delta_mm >= s_follow_height_delta_mm) {
            APP_LOGI(TAG, "Follow height trigger direction=%s baseline_mm=%ld current_mm=%ld "
                          "height_delta_mm=%ld threshold_mm=%u",
                     height_delta_mm >= 0 ? "up" : "down",
                     (long)s_height_baseline_mm, (long)desk->height_mm,
                     (long)height_delta_mm, (unsigned)s_follow_height_delta_mm);
            if (!start_cycle(desk, keyboard, now_ms)) {
                fail_cycle(ESP_ERR_INVALID_STATE, OD2_ERROR_KEYBOARD_NOT_HOMED);
            }
        } else {
            prv_set_state(OD2_FOLLOW_WAIT_DESK_ACTIVITY);
        }
        return;
    }
    if (s_state == OD2_FOLLOW_RETRACTING) {
        const bool retract_reached =
            !keyboard->moving && keyboard->position_mm <= FOLLOW_RETRACT_COMPLETE_TOLERANCE_MM;
        if (retract_reached) {
            if (desk_stable) {
                prv_set_state(OD2_FOLLOW_EXTENDING);
                (void)command_safe_follow_target(keyboard, now_ms);
            } else {
                (void)od2_keyboard_stop_motion();
                prv_set_state(OD2_FOLLOW_WAIT_DESK_STABLE);
            }
            return;
        }
        if (desk_stable) {
            prv_set_state(OD2_FOLLOW_EXTENDING);
            (void)command_safe_follow_target(keyboard, now_ms);
            return;
        }
        if (!keyboard->moving &&
            now_ms - s_last_follow_target_ms >= FOLLOW_RETRACT_RETRY_MS) {
            (void)set_follow_target(0.0F);
        }
        return;
    }
    if (s_state == OD2_FOLLOW_WAIT_DESK_STABLE) {
        if (desk_stable) {
            prv_set_state(OD2_FOLLOW_EXTENDING);
            (void)command_safe_follow_target(keyboard, now_ms);
        }
        return;
    }
    if (!desk_stable) {
        if (keyboard->moving) {
            (void)od2_keyboard_stop_motion();
        }
        prv_set_state(OD2_FOLLOW_WAIT_DESK_STABLE);
        return;
    }
    update_follow_output(desk, keyboard, now_ms);
}

/* 随动关闭时保留原有升降联动逻辑。 */
static void update_coordination(const od2_desk_snapshot_t *desk,
                                const od2_keyboard_snapshot_t *keyboard,
                                uint32_t now_ms)
{
    if (!s_coordination_enabled) {
        return;
    }
    if (!keyboard->origin_valid || keyboard->fault || keyboard->outer_limit_reached) {
        prv_set_state(keyboard->outer_limit_reached ? OD2_FOLLOW_STOPPING
                                                    : OD2_FOLLOW_FAULT);
        s_target_present = false;
        (void)od2_keyboard_stop_motion();
        return;
    }
    if (any_too_close(now_ms)) {
        prv_set_state(OD2_FOLLOW_STOPPING);
        (void)od2_keyboard_emergency_stop();
        s_far_started_ms = 0U;
        s_target_present = false;
        return;
    }
    if (desk->moving || !desk->height_valid) {
        s_last_desk_move_ms = now_ms;
        prv_set_state(OD2_FOLLOW_STOPPING);
        (void)od2_keyboard_stop_motion();
        s_far_started_ms = 0U;
        return;
    }
    if (now_ms - s_last_desk_move_ms < FOLLOW_COORDINATION_STABLE_MS) {
        prv_set_state(OD2_FOLLOW_WAIT_DESK_STABLE);
        return;
    }
    if (keyboard->moving) {
        return;
    }
    if (!linked_tof_healthy(now_ms)) {
        prv_set_state(OD2_FOLLOW_PRECHECK);
        (void)od2_keyboard_stop_motion();
        return;
    }
    prv_set_state(OD2_FOLLOW_EXTENDING);
    if (keyboard->position_mm < od2_keyboard_command_max_mm() -
                                  FOLLOW_OUTER_COMPLETE_TOLERANCE_MM) {
        move_toward(s_follow_step_mm);
    } else {
        prv_set_state(OD2_FOLLOW_ACTIVE);
    }
}

esp_err_t od2_follow_service_start(void)
{
    if (s_started) {
        return ESP_OK;
    }
    memset(s_tof, 0, sizeof(s_tof));
    s_tof_count = 0U;
    s_follow_enabled = false;
    s_coordination_enabled = false;
    s_follow_safe_distance_mm = OD2_KEYBOARD_FOLLOW_SAFE_DISTANCE_DEFAULT_MM;
    s_follow_height_delta_mm = OD2_KEYBOARD_FOLLOW_HEIGHT_DELTA_DEFAULT_MM;
    s_state = OD2_FOLLOW_DISABLED;
    s_last_desk_move_ms = 0U;
    s_far_started_ms = 0U;
    s_last_target_mm = 1.0F;
    s_target_present = false;
    s_last_position_mm = 1.0F;
    s_height_baseline_valid = false;
    s_cycle_active = false;
    s_cycle_outer_target = false;
    s_last_follow_target_ms = 0U;
    s_distance_history_count = 0U;
    s_distance_history_sample_ms = 0U;
    s_no_target_timing = false;
    s_no_target_since_ms = 0U;
    s_desk_stable_since_ms = 0U;
    s_last_desk_height_mm = 0;
    s_arrival_since_ms = 0U;
    s_loop_restore_started_ms = 0U;
    s_loop_restore_requested = false;
    s_completion_sequence = 0U;
    s_completion_error = ESP_OK;
    s_completion_os_error = OD2_ERROR_NONE;
    s_completion_success = false;
    s_immediate_update_requested = false;
    s_trigger_retry_after_ms = 0U;
    s_started = true;
    prv_publish_status();
    return ESP_OK;
}

void od2_follow_service_stop(void)
{
    if (s_started) {
        (void)od2_keyboard_stop_motion();
    }
    s_follow_enabled = false;
    s_coordination_enabled = false;
    s_cycle_active = false;
    s_started = false;
    s_state = OD2_FOLLOW_DISABLED;
    s_immediate_update_requested = false;
    prv_publish_status();
}

esp_err_t od2_follow_service_set_enabled(bool follow_enabled, bool coordination_enabled)
{
    if (!s_started) {
        return ESP_ERR_INVALID_STATE;
    }
    if (follow_enabled && s_follow_enabled) {
        s_coordination_enabled = coordination_enabled;
        s_immediate_update_requested = true;
        prv_publish_status();
        return ESP_OK;
    }
    if (!follow_enabled && s_cycle_active) {
        (void)od2_keyboard_stop_motion();
    }
    s_follow_enabled = follow_enabled;
    s_coordination_enabled = coordination_enabled;
    s_cycle_active = false;
    s_cycle_outer_target = false;
    s_height_baseline_valid = false;
    s_no_target_timing = false;
    s_arrival_since_ms = 0U;
    s_loop_restore_requested = false;
    s_trigger_retry_after_ms = 0U;
    s_far_started_ms = 0U;
    s_target_present = false;
    s_state = follow_enabled ? OD2_FOLLOW_WAIT_DESK_ACTIVITY
                             : (coordination_enabled ? OD2_FOLLOW_PRECHECK
                                                     : OD2_FOLLOW_DISABLED);
    s_immediate_update_requested = follow_enabled || coordination_enabled;
    prv_publish_status();
    APP_LOGI(TAG, "Follow mode changed enabled=%u coordination=%u",
             (unsigned)follow_enabled, (unsigned)coordination_enabled);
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
    s_immediate_update_requested = true;
    prv_publish_status();
    APP_LOGI(TAG, "Follow safe distance set: %u mm", (unsigned)distance_mm);
    return ESP_OK;
}

esp_err_t od2_follow_service_set_height_delta(uint16_t height_delta_mm)
{
    if (!s_started) {
        return ESP_ERR_INVALID_STATE;
    }
    if (height_delta_mm < OD2_KEYBOARD_FOLLOW_HEIGHT_DELTA_MIN_MM ||
        height_delta_mm > OD2_KEYBOARD_FOLLOW_HEIGHT_DELTA_MAX_MM) {
        return ESP_ERR_INVALID_ARG;
    }
    s_follow_height_delta_mm = height_delta_mm;
    if (s_follow_enabled && !s_cycle_active) {
        s_height_baseline_valid = false;
        s_trigger_retry_after_ms = 0U;
        prv_set_state(OD2_FOLLOW_WAIT_DESK_ACTIVITY);
    }
    s_immediate_update_requested = true;
    prv_publish_status();
    APP_LOGI(TAG, "Follow height delta set: %u mm", (unsigned)height_delta_mm);
    return ESP_OK;
}

void od2_follow_service_cancel_cycle(void)
{
    if (!s_started) {
        return;
    }
    if (s_cycle_active) {
        (void)od2_keyboard_stop_motion();
    }
    s_cycle_active = false;
    s_cycle_outer_target = false;
    s_no_target_timing = false;
    s_height_baseline_valid = false;
    s_arrival_since_ms = 0U;
    s_loop_restore_requested = false;
    s_trigger_retry_after_ms = 0U;
    if (s_follow_enabled) {
        prv_set_state(OD2_FOLLOW_WAIT_DESK_ACTIVITY);
    }
    s_immediate_update_requested = s_follow_enabled || s_coordination_enabled;
    prv_publish_status();
}

od2_follow_schedule_mode_t od2_follow_service_schedule_mode(void)
{
    if (!s_started || (!s_follow_enabled && !s_coordination_enabled)) {
        return OD2_FOLLOW_SCHEDULE_OFF;
    }
    if (s_cycle_active || s_coordination_enabled) {
        return OD2_FOLLOW_SCHEDULE_ACTIVE;
    }
    return OD2_FOLLOW_SCHEDULE_WAIT_DESK_SAMPLE;
}

bool od2_follow_service_has_immediate_update(void)
{
    return s_started && s_immediate_update_requested;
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
    if (!s_started || (!s_follow_enabled && !s_coordination_enabled) ||
        desk == NULL || keyboard == NULL) {
        return;
    }
    s_immediate_update_requested = false;
    s_last_position_mm =
        keyboard->position_mm >= 0.0F ? keyboard->position_mm : s_last_position_mm;
    if (s_follow_enabled) {
        update_height_follow(desk, keyboard, now_ms);
    } else {
        s_last_target_mm = s_last_position_mm;
        update_coordination(desk, keyboard, now_ms);
    }
}

bool od2_follow_service_get_state(od2_follow_state_t *state)
{
    if (state == NULL || !s_started) {
        return false;
    }
    portENTER_CRITICAL(&s_status_lock);
    *state = s_published_status.state;
    portEXIT_CRITICAL(&s_status_lock);
    return true;
}

bool od2_follow_service_get_status(od2_follow_status_t *status)
{
    if (status == NULL || !s_started) {
        return false;
    }
    portENTER_CRITICAL(&s_status_lock);
    *status = s_published_status;
    portEXIT_CRITICAL(&s_status_lock);
    return true;
}
