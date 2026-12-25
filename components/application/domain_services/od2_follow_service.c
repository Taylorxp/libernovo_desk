/**
 * @file od2_follow_service.c
 * @brief 实现桌高变化监控、自动内收和 TOF 跟随外伸。
 */
#include "od2_follow_service.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "app_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "od2_keyboard.h"

enum {
    /* 距离落入 ±2 mm 后按安全区停车，减小人体附近单帧距离波动引起的停走。 */
    FOLLOW_DISTANCE_STOP_TOLERANCE_MM = 2,
    /* 超出安全区 2 mm 才反向，避免停车前后一次样本抖动立即触发相反目标。 */
    FOLLOW_DISTANCE_REVERSE_THRESHOLD_MM = 2,
    FOLLOW_NO_TARGET_CONFIRM_MS          = 200U,
    FOLLOW_TARGET_UPDATE_MS              = 40U,
    FOLLOW_DESK_STABLE_MS                = 150U,
    FOLLOW_DESK_STABLE_TOLERANCE_MM      = 5,
    FOLLOW_DESK_SAMPLE_MAX_AGE_MS        = 1200U,
    FOLLOW_ARRIVAL_STABLE_MS             = 50U,
    FOLLOW_LOOP_RESTORE_TIMEOUT_MS       = 300U,
    FOLLOW_DISTANCE_HISTORY_FRAMES       = 3U,
    FOLLOW_SAMPLE_MAX_AGE_MS             = 200U,
    FOLLOW_POSITION_MAX_AGE_MS           = 300U,
    FOLLOW_CYCLE_TIMEOUT_MS              = 140000U,
    FOLLOW_DECELERATION_UM               = 40000U,
};

static const char        *TAG = "od2_follow";
static bool               s_started;
static bool               s_follow_enabled;
static uint8_t            s_follow_safe_distance_mm = OD2_KEYBOARD_FOLLOW_SAFE_DISTANCE_DEFAULT_MM;
static uint16_t           s_follow_height_delta_mm  = OD2_KEYBOARD_FOLLOW_HEIGHT_DELTA_DEFAULT_MM;
static od2_follow_state_t s_state;
static od2_tof_slot_t     s_tof[3];
static size_t             s_tof_count;
static float              s_last_target_mm;
static float              s_last_position_mm;
static int32_t            s_height_baseline_mm;
static bool               s_height_baseline_valid;
static bool               s_wait_stable_baseline;
static bool               s_cycle_active;
static uint32_t           s_motion_cycle_id;
static uint32_t           s_cycle_started_ms;
static uint32_t           s_last_follow_target_ms;
static uint32_t           s_last_target_log_ms;
static float              s_distance_history_mm[FOLLOW_DISTANCE_HISTORY_FRAMES];
static size_t             s_distance_history_count;
static uint32_t           s_distance_history_sample_ms;
/* 反向运动需要连续两帧确认，避免单次异常距离把运动方向立刻翻转。 */
static uint32_t            s_reverse_distance_start_sequence;
static uint32_t            s_reverse_distance_last_sequence;
static bool                s_no_target_timing;
static uint32_t            s_no_target_since_ms;
static uint32_t            s_desk_stable_since_ms;
static int32_t             s_desk_stable_reference_mm;
static bool                s_desk_sample_stale_logged;
static int32_t             s_last_logged_height_delta_mm;
static uint32_t            s_arrival_since_ms;
static uint32_t            s_loop_restore_started_ms;
static bool                s_loop_restore_requested;
static bool                s_stop_for_distance;
static uint32_t            s_completion_sequence;
static esp_err_t           s_completion_error;
static uint32_t            s_completion_os_error;
static bool                s_completion_success;
static bool                s_immediate_update_requested;
static od2_follow_status_t s_published_status;
static portMUX_TYPE        s_status_lock = portMUX_INITIALIZER_UNLOCKED;

/** 一次有效 TOF 测量，too_close 表示近障存在而非目标丢失。 */
typedef struct follow_distance_sample {
    float    distance_mm;
    bool     too_close;
    uint32_t sampled_ms;
    uint32_t sample_sequence;
} follow_distance_sample_t;

/* 在短临界区发布状态，供其他任务读取一致快照。 */
static void prv_publish_status(void)
{
    od2_follow_status_t next = {
        .state                   = s_state,
        .follow_enabled          = s_follow_enabled,
        .follow_safe_distance_mm = s_follow_safe_distance_mm,
        .follow_height_delta_mm  = s_follow_height_delta_mm,
        .cycle_active            = s_cycle_active,
        .completion_success      = s_completion_success,
        .completion_sequence     = s_completion_sequence,
        .completion_error        = s_completion_error,
        .completion_os_error     = s_completion_os_error,
    };
    portENTER_CRITICAL(&s_status_lock);
    s_published_status = next;
    portEXIT_CRITICAL(&s_status_lock);
}

/* 更新阶段并使恢复外伸时重新确认停车条件。 */
static void prv_set_state(od2_follow_state_t state)
{
    if (state == OD2_FOLLOW_EXTENDING && s_state != OD2_FOLLOW_EXTENDING) {
        s_arrival_since_ms       = 0U;
        s_loop_restore_requested = false;
    }
    if (s_state != state) {
        s_state = state;
        prv_publish_status();
    }
}

/* 最近的有效目标优先；明确近障没有可靠毫米值时按 0 mm 下界处理。 */
static bool nearest_tof_distance(follow_distance_sample_t *sample, uint32_t now_ms)
{
    bool found = false;
    for (size_t index = 0U; index < s_tof_count; ++index) {
        const od2_tof_slot_t *slot = &s_tof[index];
        if (!slot->sample_present || !slot->ready || now_ms - slot->sampled_ms > FOLLOW_SAMPLE_MAX_AGE_MS) {
            continue;
        }
        if (slot->too_close) {
            *sample = (follow_distance_sample_t){
                .too_close       = true,
                .sampled_ms      = slot->sampled_ms,
                .sample_sequence = slot->sample_sequence,
            };
            return true;
        }
        if (slot->distance_valid && isfinite(slot->distance_mm) &&
            (!found || slot->distance_mm < sample->distance_mm)) {
            *sample = (follow_distance_sample_t){
                .distance_mm     = slot->distance_mm,
                .sampled_ms      = slot->sampled_ms,
                .sample_sequence = slot->sample_sequence,
            };
            found = true;
        }
    }
    return found;
}

/* 仅在新样本到达时推进三帧中值；近障立即生效，丢失后清除旧历史。 */
static bool filtered_tof_distance(follow_distance_sample_t *sample, uint32_t now_ms)
{
    if (!nearest_tof_distance(sample, now_ms)) {
        s_distance_history_count     = 0U;
        s_distance_history_sample_ms = 0U;
        return false;
    }
    if (sample->too_close) {
        s_distance_history_count     = 0U;
        s_distance_history_sample_ms = 0U;
        return true;
    }
    if (s_distance_history_count == 0U || sample->sampled_ms != s_distance_history_sample_ms) {
        if (s_distance_history_count < FOLLOW_DISTANCE_HISTORY_FRAMES) {
            ++s_distance_history_count;
        }
        for (size_t index = s_distance_history_count - 1U; index > 0U; --index) {
            s_distance_history_mm[index] = s_distance_history_mm[index - 1U];
        }
        s_distance_history_mm[0]     = sample->distance_mm;
        s_distance_history_sample_ms = sample->sampled_ms;
    }
    if (s_distance_history_count < FOLLOW_DISTANCE_HISTORY_FRAMES) {
        return false;
    }
    float sorted[FOLLOW_DISTANCE_HISTORY_FRAMES];
    for (size_t index = 0U; index < s_distance_history_count; ++index) {
        sorted[index] = s_distance_history_mm[index];
    }
    for (size_t left = 0U; left + 1U < s_distance_history_count; ++left) {
        for (size_t right = left + 1U; right < s_distance_history_count; ++right) {
            if (sorted[right] < sorted[left]) {
                const float temporary = sorted[left];
                sorted[left]          = sorted[right];
                sorted[right]         = temporary;
            }
        }
    }
    sample->distance_mm = sorted[s_distance_history_count / 2U];
    return true;
}

/* 清除本轮目标和传感器历史，下一轮首次命令不受旧目标去重影响。 */
static void prv_clear_cycle_target(void)
{
    s_last_target_mm                  = NAN;
    s_distance_history_count          = 0U;
    s_distance_history_sample_ms      = 0U;
    s_reverse_distance_start_sequence = 0U;
    s_reverse_distance_last_sequence  = 0U;
    s_no_target_timing                = false;
    s_arrival_since_ms                = 0U;
    s_loop_restore_requested          = false;
    s_stop_for_distance               = false;
    s_last_follow_target_ms           = 0U;
}

/* 整体提交本轮目标；只在驱动仍执行同周期同目标时跳过去重。 */
static bool set_follow_target(const od2_keyboard_snapshot_t *keyboard, float target_mm, uint32_t now_ms)
{
    const float maximum_mm = od2_keyboard_command_max_mm();
    if (maximum_mm <= 0.0F || !isfinite(target_mm)) {
        return false;
    }
    target_mm = fminf(maximum_mm, fmaxf(0.0F, target_mm));
    if (isfinite(s_last_target_mm) && fabsf(target_mm - s_last_target_mm) < 0.5F && keyboard->moving &&
        keyboard->motion_cycle_id == s_motion_cycle_id && keyboard->motion_failure == OD2_KEYBOARD_MOTION_OK) {
        return true;
    }
    const od2_keyboard_motion_request_t request = {
        .target_um          = (int32_t)lroundf(target_mm * 1000.0F),
        .deceleration_um    = s_state == OD2_FOLLOW_RETRACTING ? 0U : FOLLOW_DECELERATION_UM,
        .cycle_id           = s_motion_cycle_id,
        .settle_ms          = FOLLOW_ARRIVAL_STABLE_MS,
        .seek_retract_limit = s_state == OD2_FOLLOW_RETRACTING,
    };
    if (od2_keyboard_set_motion(&request) != ESP_OK) {
        return false;
    }
    s_last_target_mm        = target_mm;
    s_last_follow_target_ms = now_ms;
    if (s_last_target_log_ms == 0U || now_ms - s_last_target_log_ms >= 200U) {
        s_last_target_log_ms = now_ms;
        APP_LOGI(
            TAG, "Follow target cycle=%lu target_mm=%.2f position_mm=%.2f decel_mm=%lu",
            (unsigned long)s_motion_cycle_id, (double)target_mm, (double)keyboard->position_mm,
            (unsigned long)(request.deceleration_um / 1000U));
    }
    return true;
}

/* 桌面停止且高度在稳定窗口内的波动小于容差。 */
static bool desk_is_stable(const od2_desk_snapshot_t *desk, uint32_t now_ms)
{
    if (desk == NULL || desk->moving || !desk->height_valid) {
        s_desk_stable_since_ms     = now_ms;
        s_desk_stable_reference_mm = desk != NULL ? desk->height_mm : 0;
        s_desk_sample_stale_logged = false;
        return false;
    }
    const uint32_t sample_age_ms = now_ms - desk->sampled_ms;
    if (sample_age_ms > FOLLOW_DESK_SAMPLE_MAX_AGE_MS) {
        if (!s_desk_sample_stale_logged) {
            s_desk_sample_stale_logged = true;
            APP_LOGW(
                TAG, "Desk height sample stale: age_ms=%lu height_mm=%ld", (unsigned long)sample_age_ms,
                (long)desk->height_mm);
        }
        s_desk_stable_since_ms     = now_ms;
        s_desk_stable_reference_mm = desk->height_mm;
        return false;
    }
    s_desk_sample_stale_logged      = false;
    const int32_t  height_delta_mm  = desk->height_mm - s_desk_stable_reference_mm;
    const uint32_t height_change_mm = (uint32_t)(height_delta_mm >= 0 ? height_delta_mm : -height_delta_mm);
    if (height_change_mm >= FOLLOW_DESK_STABLE_TOLERANCE_MM) {
        APP_LOGI(
            TAG, "Desk stability reset: reference_mm=%ld current_mm=%ld change_mm=%lu",
            (long)s_desk_stable_reference_mm, (long)desk->height_mm, (unsigned long)height_change_mm);
        s_desk_stable_reference_mm = desk->height_mm;
        s_desk_stable_since_ms     = now_ms;
        return false;
    }
    if (s_desk_stable_since_ms == 0U) {
        s_desk_stable_since_ms     = now_ms;
        s_desk_stable_reference_mm = desk->height_mm;
    }
    return s_desk_stable_since_ms != 0U && now_ms - s_desk_stable_since_ms >= FOLLOW_DESK_STABLE_MS;
}

/* 先发停车，再等待电流环确认；成功到位还需短时间内保持距离条件。 */
static void begin_follow_stop(uint32_t now_ms)
{
    if (!s_loop_restore_requested) {
        (void)od2_keyboard_stop_motion();
        s_loop_restore_requested  = true;
        s_loop_restore_started_ms = now_ms;
        s_arrival_since_ms        = 0U;
        APP_LOGI(
            TAG, "Follow stopping cycle=%lu error=%s os_error=0x%08lx", (unsigned long)s_motion_cycle_id,
            esp_err_to_name(s_completion_error), (unsigned long)s_completion_os_error);
    }
    prv_set_state(OD2_FOLLOW_STOPPING);
}

/* 本轮失败后不再发送位置目标；失败终态在停车确认后发布。 */
static void fail_cycle(esp_err_t error, uint32_t os_error)
{
    s_completion_error     = error;
    s_completion_os_error  = os_error;
    s_completion_success   = false;
    s_stop_for_distance    = false;
    s_wait_stable_baseline = true;
    begin_follow_stop((uint32_t)(esp_timer_get_time() / 1000));
}

/* 为成功、失败或取消生成独立终态序号，控制层不会漏掉相邻事件。 */
static void prv_mark_cycle_completed(bool success)
{
    s_cycle_active        = false;
    s_completion_success  = success;
    s_completion_error    = success ? ESP_OK : s_completion_error;
    s_completion_os_error = success ? OD2_ERROR_NONE : s_completion_os_error;
    ++s_completion_sequence;
}

/* 无论成功失败都清除目标并保留 ON；失败等待稳定桌高重新建立基准。 */
static void complete_cycle(const od2_desk_snapshot_t *desk)
{
    prv_mark_cycle_completed(s_completion_error == ESP_OK);
    prv_clear_cycle_target();
    s_height_baseline_valid = desk->height_valid;
    if (s_height_baseline_valid) {
        /* 成功保留当前稳定高度；失败先稳定再建立新基准。 */
        s_height_baseline_mm          = desk->height_mm;
        s_last_logged_height_delta_mm = 0;
        s_wait_stable_baseline        = s_completion_success ? false : true;
    }
    prv_set_state(OD2_FOLLOW_WAIT_DESK_ACTIVITY);
    prv_publish_status();
    APP_LOGI(
        TAG, "Follow cycle completed cycle=%lu success=%u desk_height_mm=%ld keyboard_mm=%.2f",
        (unsigned long)s_motion_cycle_id, (unsigned)s_completion_success, (long)desk->height_mm,
        (double)s_last_position_mm);
}

/* 等待真实停车；距离在确认期间改变时，电流环恢复后再按新距离调整。 */
static void
update_follow_stop(const od2_desk_snapshot_t *desk, const od2_keyboard_snapshot_t *keyboard, uint32_t now_ms)
{
    /* 停止标志可早于物理停车，必须收到停车请求之后的新鲜零速反馈。 */
    if (s_completion_error == ESP_OK &&
        (!keyboard->online || keyboard->fault || keyboard->mode_failed ||
         (keyboard->motion_cycle_id == s_motion_cycle_id && keyboard->motion_failure != OD2_KEYBOARD_MOTION_OK))) {
        s_completion_error     = ESP_FAIL;
        s_completion_os_error  = keyboard->motion_failure == OD2_KEYBOARD_MOTION_OUTER_BLOCKED
                                     ? OD2_ERROR_KEYBOARD_OUTER_STALL
                                     : OD2_ERROR_KEYBOARD_FAULT;
        s_wait_stable_baseline = true;
    }
    const bool stopped = keyboard->online && keyboard->current_loop_active && !keyboard->moving &&
                         fabsf(keyboard->velocity_rpm) < 0.05F &&
                         now_ms - keyboard->velocity_sampled_ms < FOLLOW_POSITION_MAX_AGE_MS &&
                         now_ms - keyboard->position_sampled_ms < FOLLOW_POSITION_MAX_AGE_MS &&
                         (int32_t)(keyboard->velocity_sampled_ms - s_loop_restore_started_ms) >= 0;
    if (stopped) {
        follow_distance_sample_t sample     = { 0 };
        const bool               has_target = filtered_tof_distance(&sample, now_ms);
        /* 丢失前已捕获目标后持续无样本才报告 TOF 不可用；初始丢目标仍伸到上限。 */
        if (s_completion_error == ESP_OK && s_stop_for_distance && !has_target) {
            s_completion_error    = ESP_FAIL;
            s_completion_os_error = OD2_ERROR_TOF_UNAVAILABLE;
        }
        if (s_completion_error == ESP_OK && s_stop_for_distance &&
            (!has_target || sample.too_close ||
             fabsf(sample.distance_mm - s_follow_safe_distance_mm) > FOLLOW_DISTANCE_STOP_TOLERANCE_MM)) {
            s_last_target_mm = NAN;
            prv_set_state(OD2_FOLLOW_EXTENDING);
            return;
        }
        if (s_arrival_since_ms == 0U) {
            s_arrival_since_ms = now_ms;
        }
        if (s_completion_error != ESP_OK || now_ms - s_arrival_since_ms >= FOLLOW_ARRIVAL_STABLE_MS) {
            complete_cycle(desk);
        }
        return;
    }
    s_arrival_since_ms = 0U;
    if (now_ms - s_loop_restore_started_ms >= FOLLOW_LOOP_RESTORE_TIMEOUT_MS) {
        if (s_completion_error == ESP_OK) {
            s_completion_error    = ESP_ERR_TIMEOUT;
            s_completion_os_error = OD2_ERROR_TIMEOUT;
        }
        s_wait_stable_baseline = true;
        APP_LOGW(TAG, "Follow stop confirmation timeout cycle=%lu", (unsigned long)s_motion_cycle_id);
        (void)od2_keyboard_stop_motion();
        complete_cycle(desk);
        return;
    }
    if (now_ms - s_last_follow_target_ms >= 200U) {
        (void)od2_keyboard_stop_motion();
        s_last_follow_target_ms = now_ms;
    }
}

/* 新触发建立新的周期标识并执行内收，本轮绝不继承上次目标。 */
static bool start_cycle(const od2_desk_snapshot_t *desk, const od2_keyboard_snapshot_t *keyboard, uint32_t now_ms)
{
    prv_clear_cycle_target();
    ++s_motion_cycle_id;
    if (s_motion_cycle_id == 0U) {
        ++s_motion_cycle_id;
    }
    s_cycle_active         = true;
    s_cycle_started_ms     = now_ms;
    s_completion_error     = ESP_OK;
    s_completion_os_error  = OD2_ERROR_NONE;
    s_completion_success   = false;
    s_wait_stable_baseline = false;
    prv_set_state(OD2_FOLLOW_RETRACTING);
    APP_LOGI(
        TAG, "Follow cycle started cycle=%lu baseline_mm=%ld current_mm=%ld threshold_mm=%u",
        (unsigned long)s_motion_cycle_id, (long)s_height_baseline_mm, (long)desk->height_mm,
        (unsigned)s_follow_height_delta_mm);
    return set_follow_target(keyboard, 0.0F, now_ms);
}

/* 按实时剩余位移计算双向目标；明确近障后退，目标丢失则伸到普通行程上限。 */
static void command_safe_follow_target(const od2_keyboard_snapshot_t *keyboard, uint32_t now_ms)
{
    follow_distance_sample_t sample     = { 0 };
    const bool               has_target = filtered_tof_distance(&sample, now_ms);
    const float              maximum_mm = od2_keyboard_command_max_mm();
    /* 有效样本尚未积满三帧属于滤波预热，不能按目标丢失向外运动。 */
    if (!has_target && sample.sampled_ms != 0U) {
        if (isfinite(s_last_target_mm)) {
            (void)od2_keyboard_stop_motion();
            s_last_target_mm = NAN;
            APP_LOGI(TAG, "Follow waiting for median cycle=%lu", (unsigned long)s_motion_cycle_id);
        }
        s_no_target_timing = false;
        return;
    }
    if (!has_target && !s_no_target_timing) {
        s_no_target_timing   = true;
        s_no_target_since_ms = now_ms;
        (void)od2_keyboard_stop_motion();
        s_last_target_mm = NAN;
        APP_LOGI(TAG, "Follow target unavailable cycle=%lu", (unsigned long)s_motion_cycle_id);
    }
    if (!has_target && now_ms - s_no_target_since_ms < FOLLOW_NO_TARGET_CONFIRM_MS) {
        return;
    }
    if (has_target) {
        s_no_target_timing = false;
    }
    const float remaining_mm =
        has_target ? sample.distance_mm - s_follow_safe_distance_mm : maximum_mm - keyboard->position_mm;

    /* 绝对目标按整数微米计算，避免 0.9 mm 浮点截断后被误认为已到安全距离。 */
    const int64_t target_um         = (int64_t)llround((double)(keyboard->position_mm + remaining_mm) * 1000.0);
    const int64_t maximum_um        = (int64_t)llround((double)maximum_mm * 1000.0);
    const int64_t clamped_target_um = target_um < 0 ? 0 : (target_um > maximum_um ? maximum_um : target_um);
    const float   target_mm         = (float)clamped_target_um / 1000.0F;
    const bool    distance_reached =
        has_target && !sample.too_close && fabsf(remaining_mm) <= FOLLOW_DISTANCE_STOP_TOLERANCE_MM;
    const bool outer_reached = clamped_target_um == maximum_um &&
                               keyboard->position_mm >= maximum_mm - FOLLOW_DISTANCE_STOP_TOLERANCE_MM &&
                               (!has_target || remaining_mm > FOLLOW_DISTANCE_STOP_TOLERANCE_MM);
    const bool reverse_required =
        has_target && !sample.too_close && remaining_mm < -FOLLOW_DISTANCE_REVERSE_THRESHOLD_MM;
    /* 只有两个新 TOF 帧越界才反向；同一帧重复轮询不会推进确认。 */
    if (!reverse_required) {
        s_reverse_distance_start_sequence = 0U;
        s_reverse_distance_last_sequence  = 0U;
    } else if (sample.sample_sequence != s_reverse_distance_last_sequence) {
        if (s_reverse_distance_start_sequence == 0U) {
            s_reverse_distance_start_sequence = sample.sample_sequence;
        }
        s_reverse_distance_last_sequence = sample.sample_sequence;
    }
    /* 用两个实际新帧序号确认，同一帧重复轮询不会满足条件。 */
    const bool reverse_confirmed =
        sample.too_close || (s_reverse_distance_start_sequence != 0U &&
                             s_reverse_distance_last_sequence != s_reverse_distance_start_sequence);
    if (reverse_confirmed) {
        s_reverse_distance_start_sequence = 0U;
        s_reverse_distance_last_sequence  = 0U;
    }
    const bool inner_unreachable = keyboard->position_mm <= FOLLOW_DISTANCE_STOP_TOLERANCE_MM && reverse_confirmed;
    if (inner_unreachable) {
        fail_cycle(ESP_ERR_INVALID_STATE, OD2_ERROR_POSITION_NOT_REACHED);
        return;
    }
    if (distance_reached || outer_reached) {
        s_stop_for_distance = distance_reached;
        begin_follow_stop(now_ms);
        return;
    }
    if (reverse_required && !reverse_confirmed) {
        return;
    }
    if (now_ms - s_last_follow_target_ms >= FOLLOW_TARGET_UPDATE_MS &&
        !set_follow_target(keyboard, target_mm, now_ms)) {
        fail_cycle(ESP_ERR_INVALID_STATE, OD2_ERROR_POSITION_NOT_REACHED);
    }
}

/* 任意运动阶段先检查本周期驱动终态，避免覆盖堵转结果或受理失败。 */
static bool prv_cycle_feedback_failed(const od2_keyboard_snapshot_t *keyboard, uint32_t now_ms)
{
    if (now_ms - keyboard->position_sampled_ms >= FOLLOW_POSITION_MAX_AGE_MS ||
        now_ms - s_cycle_started_ms >= FOLLOW_CYCLE_TIMEOUT_MS) {
        fail_cycle(ESP_ERR_TIMEOUT, OD2_ERROR_TIMEOUT);
        return true;
    }
    if (!keyboard->online || keyboard->fault || keyboard->mode_failed || !keyboard->origin_valid) {
        fail_cycle(ESP_ERR_INVALID_STATE, OD2_ERROR_KEYBOARD_FAULT);
        return true;
    }
    if (keyboard->motion_cycle_id == s_motion_cycle_id && keyboard->motion_failure != OD2_KEYBOARD_MOTION_OK) {
        const uint32_t error = keyboard->motion_failure == OD2_KEYBOARD_MOTION_OUTER_BLOCKED
                                   ? OD2_ERROR_KEYBOARD_OUTER_STALL
                                   : OD2_ERROR_POSITION_NOT_REACHED;
        fail_cycle(ESP_ERR_INVALID_STATE, error);
        return true;
    }
    return false;
}

/* 没有活动周期时仅追踪桌高；失败后等待稳定基准，禁止按旧高度差自动重试。 */
static void
prv_wait_height_trigger(const od2_desk_snapshot_t *desk, const od2_keyboard_snapshot_t *keyboard, uint32_t now_ms)
{
    if (!keyboard->online || keyboard->fault || keyboard->mode_failed || !keyboard->origin_valid ||
        !desk->height_valid || now_ms - desk->sampled_ms > FOLLOW_DESK_SAMPLE_MAX_AGE_MS) {
        prv_set_state(OD2_FOLLOW_PRECHECK);
        return;
    }
    if (s_wait_stable_baseline) {
        if (!desk_is_stable(desk, now_ms)) {
            prv_set_state(OD2_FOLLOW_WAIT_DESK_ACTIVITY);
            return;
        }
        s_wait_stable_baseline  = false;
        s_height_baseline_valid = false;
    }
    if (!s_height_baseline_valid) {
        s_height_baseline_mm          = desk->height_mm;
        s_height_baseline_valid       = true;
        s_wait_stable_baseline        = false;
        s_last_logged_height_delta_mm = 0;
        APP_LOGI(
            TAG, "Follow baseline set height_mm=%ld delta_mm=%u", (long)s_height_baseline_mm,
            (unsigned)s_follow_height_delta_mm);
    }
    const int32_t delta_mm = desk->height_mm - s_height_baseline_mm;
    if (delta_mm != s_last_logged_height_delta_mm) {
        s_last_logged_height_delta_mm = delta_mm;
        APP_LOGI(
            TAG,
            "Follow height tracked: baseline_mm=%ld current_mm=%ld height_delta_mm=%ld "
            "threshold_mm=%u sample_age_ms=%lu moving=%u",
            (long)s_height_baseline_mm, (long)desk->height_mm, (long)delta_mm, (unsigned)s_follow_height_delta_mm,
            (unsigned long)(now_ms - desk->sampled_ms), (unsigned)desk->moving);
    }
    if (abs(delta_mm) >= s_follow_height_delta_mm) {
        if (!start_cycle(desk, keyboard, now_ms)) {
            fail_cycle(ESP_ERR_INVALID_STATE, OD2_ERROR_POSITION_NOT_REACHED);
        }
        return;
    }
    prv_set_state(OD2_FOLLOW_WAIT_DESK_ACTIVITY);
}

/* 桌高触发后先内收；桌面停止稳定后由实时 TOF 双向跟随接管。 */
static void
update_height_follow(const od2_desk_snapshot_t *desk, const od2_keyboard_snapshot_t *keyboard, uint32_t now_ms)
{
    if (s_state == OD2_FOLLOW_STOPPING) {
        update_follow_stop(desk, keyboard, now_ms);
        return;
    }
    if (!s_cycle_active) {
        prv_wait_height_trigger(desk, keyboard, now_ms);
        return;
    }
    if (prv_cycle_feedback_failed(keyboard, now_ms)) {
        return;
    }
    if (!desk->height_valid || now_ms - desk->sampled_ms > FOLLOW_DESK_SAMPLE_MAX_AGE_MS) {
        fail_cycle(ESP_ERR_TIMEOUT, OD2_ERROR_TIMEOUT);
        return;
    }
    const bool desk_stable = desk_is_stable(desk, now_ms);
    if (s_state == OD2_FOLLOW_RETRACTING) {
        /* 桌稳后必须停止旧内收，等三帧中值就绪再下发 TOF 绝对目标。 */
        if (!keyboard->moving && keyboard->position_mm <= FOLLOW_DISTANCE_STOP_TOLERANCE_MM) {
            s_last_target_mm = NAN;
        }
        if (desk_stable) {
            /* TOF 预热时先停掉内收，不能在没有三帧距离时继承运动。 */
            (void)od2_keyboard_stop_motion();
            s_last_target_mm = NAN;
            prv_set_state(OD2_FOLLOW_EXTENDING);
            command_safe_follow_target(keyboard, now_ms);
        } else if (!keyboard->moving && keyboard->position_mm <= FOLLOW_DISTANCE_STOP_TOLERANCE_MM) {
            (void)od2_keyboard_stop_motion();
            s_last_target_mm = NAN;
            prv_set_state(OD2_FOLLOW_WAIT_DESK_STABLE);
        }
        return;
    }
    if (!desk_stable) {
        if (s_state != OD2_FOLLOW_WAIT_DESK_STABLE) {
            (void)od2_keyboard_stop_motion();
            s_last_target_mm = NAN;
            APP_LOGI(TAG, "Follow paused for desk stability cycle=%lu", (unsigned long)s_motion_cycle_id);
        }
        prv_set_state(OD2_FOLLOW_WAIT_DESK_STABLE);
        return;
    }
    if (s_state == OD2_FOLLOW_WAIT_DESK_STABLE) {
        s_last_target_mm = NAN;
        prv_set_state(OD2_FOLLOW_EXTENDING);
    }
    command_safe_follow_target(keyboard, now_ms);
}

/* 初始化随动状态；周期标识保留，重复启动不引用旧目标。 */
esp_err_t od2_follow_service_start(void)
{
    if (s_started) {
        return ESP_OK;
    }
    memset(s_tof, 0, sizeof(s_tof));
    s_tof_count               = 0U;
    s_follow_enabled          = false;
    s_follow_safe_distance_mm = OD2_KEYBOARD_FOLLOW_SAFE_DISTANCE_DEFAULT_MM;
    s_follow_height_delta_mm  = OD2_KEYBOARD_FOLLOW_HEIGHT_DELTA_DEFAULT_MM;
    s_state                   = OD2_FOLLOW_DISABLED;
    prv_clear_cycle_target();
    s_wait_stable_baseline        = false;
    s_last_position_mm            = 1.0F;
    s_height_baseline_valid       = false;
    s_cycle_active                = false;
    s_last_follow_target_ms       = 0U;
    s_distance_history_count      = 0U;
    s_distance_history_sample_ms  = 0U;
    s_no_target_timing            = false;
    s_no_target_since_ms          = 0U;
    s_desk_stable_since_ms        = 0U;
    s_desk_stable_reference_mm    = 0;
    s_desk_sample_stale_logged    = false;
    s_last_logged_height_delta_mm = INT32_MIN;
    s_arrival_since_ms            = 0U;
    s_loop_restore_started_ms     = 0U;
    s_loop_restore_requested      = false;
    /* 序号与周期标识跨重复启动保留，避免旧反馈与新一轮碰撞。 */
    s_completion_error           = ESP_OK;
    s_completion_os_error        = OD2_ERROR_NONE;
    s_completion_success         = false;
    s_immediate_update_requested = false;
    s_started                    = true;
    prv_publish_status();
    APP_LOGI(TAG, "Follow service started cycle=%lu", (unsigned long)s_motion_cycle_id);
    return ESP_OK;
}

/* 停止服务并取消活动周期，清除本轮缓存。 */
void od2_follow_service_stop(void)
{
    if (s_started) {
        (void)od2_keyboard_stop_motion();
    }
    od2_follow_service_cancel_cycle();
    s_follow_enabled             = false;
    s_cycle_active               = false;
    s_started                    = false;
    s_state                      = OD2_FOLLOW_DISABLED;
    s_immediate_update_requested = false;
    s_desk_sample_stale_logged   = false;
    prv_clear_cycle_target();
    prv_publish_status();
    APP_LOGI(TAG, "Follow service stopped");
}

/* 切换 ON 状态；重复打开不重置活动周期。 */
esp_err_t od2_follow_service_set_enabled(bool follow_enabled)
{
    if (!s_started) {
        return ESP_ERR_INVALID_STATE;
    }
    if (follow_enabled && s_follow_enabled) {
        s_immediate_update_requested = true;
        prv_publish_status();
        return ESP_OK;
    }
    if (!follow_enabled && !s_follow_enabled) {
        return ESP_OK;
    }
    if (!follow_enabled) {
        od2_follow_service_cancel_cycle();
    }
    prv_clear_cycle_target();
    s_wait_stable_baseline        = false;
    s_follow_enabled              = follow_enabled;
    s_cycle_active                = false;
    s_height_baseline_valid       = false;
    s_last_logged_height_delta_mm = INT32_MIN;
    s_no_target_timing            = false;
    s_arrival_since_ms            = 0U;
    s_loop_restore_requested      = false;
    s_state                       = follow_enabled ? OD2_FOLLOW_WAIT_DESK_ACTIVITY : OD2_FOLLOW_DISABLED;
    s_immediate_update_requested  = follow_enabled;
    prv_publish_status();
    APP_LOGI(TAG, "Follow mode changed enabled=%u", (unsigned)follow_enabled);
    return ESP_OK;
}

/* 校验并更新安全距离，活动周期下一拍立即使用。 */
esp_err_t od2_follow_service_set_safe_distance(uint8_t distance_mm)
{
    if (!s_started) {
        return ESP_ERR_INVALID_STATE;
    }
    if (distance_mm < OD2_KEYBOARD_FOLLOW_SAFE_DISTANCE_MIN_MM ||
        distance_mm > OD2_KEYBOARD_FOLLOW_SAFE_DISTANCE_MAX_MM) {
        return ESP_ERR_INVALID_ARG;
    }
    s_follow_safe_distance_mm    = distance_mm;
    s_immediate_update_requested = true;
    prv_publish_status();
    APP_LOGI(TAG, "Follow safe distance set: %u mm", (unsigned)distance_mm);
    return ESP_OK;
}

/* 更新桌高触发阈值，空闲时重建基准。 */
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
        s_height_baseline_valid       = false;
        s_last_logged_height_delta_mm = INT32_MIN;
        prv_set_state(OD2_FOLLOW_WAIT_DESK_ACTIVITY);
    }
    s_immediate_update_requested = true;
    prv_publish_status();
    APP_LOGI(TAG, "Follow height delta set: %u mm", (unsigned)height_delta_mm);
    return ESP_OK;
}

/* 结束当前随动周期；停止输出由外部取消或新命令提交方决定。 */
static void prv_finish_cycle(bool should_stop_motion, bool canceled_by_stop)
{
    if (!s_started) {
        return;
    }
    if (s_cycle_active) {
        if (should_stop_motion) {
            (void)od2_keyboard_stop_motion();
        }
        /* 先写取消原因再生成序号，终态快照才能携带 SUPERSEDED。 */
        s_completion_error    = ESP_ERR_INVALID_STATE;
        s_completion_os_error = canceled_by_stop ? OD2_ERROR_CANCELED_BY_STOP : OD2_ERROR_SUPERSEDED;
        prv_mark_cycle_completed(false);
    }
    s_cycle_active = false;
    prv_clear_cycle_target();
    s_height_baseline_valid       = false;
    s_wait_stable_baseline        = true;
    s_desk_stable_since_ms        = 0U;
    s_last_logged_height_delta_mm = INT32_MIN;
    prv_set_state(s_follow_enabled ? OD2_FOLLOW_WAIT_DESK_ACTIVITY : OD2_FOLLOW_DISABLED);
    s_immediate_update_requested = s_follow_enabled;
    prv_publish_status();
    APP_LOGI(
        TAG, "Follow cycle cancelled cycle=%lu enabled=%u", (unsigned long)s_motion_cycle_id,
        (unsigned)s_follow_enabled);
}

/* 显式取消随动周期时停止小桌板。 */
void od2_follow_service_cancel_cycle(void)
{
    prv_finish_cycle(true, true);
}

/* 新控制命令已经接管输出时只结束旧周期，避免停止新目标。 */
void od2_follow_service_abandon_cycle(bool canceled_by_stop)
{
    prv_finish_cycle(false, canceled_by_stop);
}

/* 按是否存在活动周期选择控制任务调度频率。 */
od2_follow_schedule_mode_t od2_follow_service_schedule_mode(void)
{
    if (!s_started || !s_follow_enabled) {
        return OD2_FOLLOW_SCHEDULE_OFF;
    }
    if (s_cycle_active) {
        return OD2_FOLLOW_SCHEDULE_ACTIVE;
    }
    return OD2_FOLLOW_SCHEDULE_WAIT_DESK_SAMPLE;
}

/* 报告开关或配置引起的即时调度需求。 */
bool od2_follow_service_has_immediate_update(void)
{
    return s_started && s_immediate_update_requested;
}

/* 复制指定槽的测量结果，由控制任务串行调用。 */
void od2_follow_service_set_tof(const od2_tof_slot_t *slot, size_t index)
{
    if (slot != NULL && index < 3U) {
        s_tof[index] = *slot;
    }
}

/* 限制 TOF 槽数，避免遍历越界。 */
void od2_follow_service_set_tof_count(size_t count)
{
    s_tof_count = count > 3U ? 3U : count;
}

/* 按控制任务时间戳推进一次随动状态机。 */
void od2_follow_service_update(
    const od2_desk_snapshot_t *desk, const od2_keyboard_snapshot_t *keyboard, uint32_t now_ms)
{
    if (!s_started || !s_follow_enabled || desk == NULL || keyboard == NULL) {
        return;
    }
    s_immediate_update_requested = false;
    s_last_position_mm           = keyboard->position_mm >= 0.0F ? keyboard->position_mm : s_last_position_mm;
    update_height_follow(desk, keyboard, now_ms);
}

/* 读取已发布的阶段快照。 */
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

/* 读取包含完成序号及终态的一致快照。 */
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
