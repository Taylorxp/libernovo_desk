/**
 * @file follow_service.c
 * @brief 实现桌高变化监控、自动内收和 TOF 跟随外伸。
 */
#include "follow_service.h"
#include "osal_api.h"
#include "tof_filter.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "app_log.h"
#include "keyboard_service.h"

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
    FOLLOW_STOP_VERIFY_TIMEOUT_MS        = 300U,
    FOLLOW_SAMPLE_MAX_AGE_MS             = 200U,
    FOLLOW_POSITION_MAX_AGE_MS           = 300U,
    FOLLOW_CYCLE_TIMEOUT_MS              = 140000U,
    FOLLOW_DECELERATION_UM               = 40000U,
};

static const char *const TAG = "follow";
/** @brief Control 独占的跟随启动、开关与业务设置。 */
typedef struct follow_config_context {
    follow_state_t state;
    uint16_t       follow_height_delta_mm;
    uint8_t        follow_safe_distance_mm;
    bool           started;
    bool           follow_enabled;
} follow_config_context_t;

static follow_config_context_t follow_config_ = {
    .follow_height_delta_mm  = APP_KEYBOARD_FOLLOW_HEIGHT_DELTA_DEFAULT_MM,
    .follow_safe_distance_mm = APP_KEYBOARD_FOLLOW_SAFE_DISTANCE_DEFAULT_MM,
};
/** @brief TOF 输入快照、滤波历史及反向确认序号。 */
typedef struct follow_sensor_context {
    tof_slot_t   tof[3];
    tof_filter_t follow_filter;
    size_t       tof_count;
    /* 反向运动需要连续两帧确认，避免单次异常距离把运动方向立刻翻转。 */
    uint32_t reverse_distance_start_sequence;
    uint32_t reverse_distance_last_sequence;
} follow_sensor_context_t;

static follow_sensor_context_t follow_sensor_ = {
    .follow_filter = { .max_age_ms = FOLLOW_SAMPLE_MAX_AGE_MS },
};
/** @brief 最近跟随目标、位置及发令/无目标计时。 */
typedef struct follow_motion_target {
    float    last_target_mm;
    float    last_position_mm;
    uint32_t last_follow_target_ms;
    uint32_t last_target_log_ms;
    uint32_t no_target_since_ms;
    bool     no_target_timing;
} follow_motion_target_t;

/** @brief 单次跟随运动/停止验证事务状态。 */
typedef struct follow_motion_cycle {
    uint32_t motion_cycle_id;
    uint32_t cycle_started_ms;
    uint32_t arrival_since_ms;
    uint32_t stop_verify_started_ms;
    bool     cycle_active;
    bool     stop_verify_requested;
    bool     stop_for_distance;
    bool     immediate_update_requested;
} follow_motion_cycle_t;

/** @brief 跟随目标与当前运动周期；由 Control 单写。 */
typedef struct follow_motion_context {
    follow_motion_target_t target;
    follow_motion_cycle_t  cycle;
} follow_motion_context_t;

static follow_motion_context_t follow_motion_;
/** @brief 桌高稳定基线与相关诊断节流。 */
typedef struct follow_baseline_context {
    int32_t  height_baseline_mm;
    uint32_t desk_stable_since_ms;
    int32_t  desk_stable_reference_mm;
    int32_t  last_logged_height_delta_mm;
    bool     height_baseline_valid;
    bool     wait_stable_baseline;
    bool     desk_sample_stale_logged;
} follow_baseline_context_t;

static follow_baseline_context_t follow_baseline_;
/** @brief 完成证据及只读投影；原 status_lock 仅保护发布副本。 */
typedef struct follow_publication_context {
    follow_service_status_t published_status;
    osal_critical_t         status_lock;
    uint32_t                completion_sequence;
    app_status_t            completion_error;
    uint32_t                completion_os_error;
    bool                    completion_success;
} follow_publication_context_t;

static follow_publication_context_t follow_publication_ = {
    .status_lock = OSAL_CRITICAL_INITIALIZER,
};

/** 一次有效 TOF 测量，too_close 表示近障存在而非目标丢失。 */

/* 在短临界区发布状态，供其他任务读取一致快照。 */
static void prv_publish_status(void)
{
    follow_service_status_t next = {
        .state                   = follow_config_.state,
        .follow_enabled          = follow_config_.follow_enabled,
        .follow_safe_distance_mm = follow_config_.follow_safe_distance_mm,
        .follow_height_delta_mm  = follow_config_.follow_height_delta_mm,
        .cycle_active            = follow_motion_.cycle.cycle_active,
        .completion_success      = follow_publication_.completion_success,
        .completion_sequence     = follow_publication_.completion_sequence,
        .completion_error        = follow_publication_.completion_error,
        .completion_os_error     = follow_publication_.completion_os_error,
    };
    osal_critical_enter(&follow_publication_.status_lock);
    follow_publication_.published_status = next;
    osal_critical_exit(&follow_publication_.status_lock);
}

/* 更新阶段并使恢复外伸时重新确认停车条件。 */
static void prv_set_state(follow_state_t state)
{
    if (state == APP_FOLLOW_EXTENDING && follow_config_.state != APP_FOLLOW_EXTENDING) {
        follow_motion_.cycle.arrival_since_ms      = 0U;
        follow_motion_.cycle.stop_verify_requested = false;
    }
    if (follow_config_.state != state) {
        follow_config_.state = state;
        prv_publish_status();
    }
}

/* 最近的有效目标优先；明确近障没有可靠毫米值时按 0 mm 下界处理。 */
/** @brief 随动独占滤波历史，但共享最近距离与新鲜度纯算法。 */
static bool filtered_tof_distance(app_distance_sample_t *sample, uint32_t now_ms)
{
    const tof_filter_input_t input = { .slots      = follow_sensor_.tof,
                                       .slot_count = follow_sensor_.tof_count,
                                       .now_ms     = now_ms };
    return tof_filter_sample(&follow_sensor_.follow_filter, &input, sample);
}

/* 清除本轮目标和传感器历史，下一轮首次命令不受旧目标去重影响。 */
static void prv_clear_cycle_target(void)
{
    follow_motion_.target.last_target_mm = NAN;
    tof_filter_reset(&follow_sensor_.follow_filter);
    follow_sensor_.reverse_distance_start_sequence = 0U;
    follow_sensor_.reverse_distance_last_sequence  = 0U;
    follow_motion_.target.no_target_timing         = false;
    follow_motion_.cycle.arrival_since_ms          = 0U;
    follow_motion_.cycle.stop_verify_requested     = false;
    follow_motion_.cycle.stop_for_distance         = false;
    follow_motion_.target.last_follow_target_ms    = 0U;
}

/* 整体提交本轮目标；只在驱动仍执行同周期同目标时跳过去重。 */
static bool set_follow_target(const keyboard_service_snapshot_t *keyboard, float target_mm, uint32_t now_ms)
{
    const float maximum_mm = keyboard_service_command_max_mm();
    if (maximum_mm <= 0.0F || !isfinite(target_mm)) {
        return false;
    }
    target_mm = fminf(maximum_mm, fmaxf(0.0F, target_mm));
    if (isfinite(follow_motion_.target.last_target_mm) &&
        fabsf(target_mm - follow_motion_.target.last_target_mm) < 0.5F && keyboard->moving &&
        keyboard->motion_cycle_id == follow_motion_.cycle.motion_cycle_id &&
        keyboard->motion_failure == APP_KEYBOARD_MOTION_OK) {
        return true;
    }
    const keyboard_service_motion_request_t request = {
        .target_um          = (int32_t)lroundf(target_mm * 1000.0F),
        .deceleration_um    = follow_config_.state == APP_FOLLOW_RETRACTING ? 0U : FOLLOW_DECELERATION_UM,
        .cycle_id           = follow_motion_.cycle.motion_cycle_id,
        .settle_ms          = FOLLOW_ARRIVAL_STABLE_MS,
        .seek_retract_limit = follow_config_.state == APP_FOLLOW_RETRACTING,
    };
    if (keyboard_service_set_motion(&request) != APP_OK) {
        return false;
    }
    follow_motion_.target.last_target_mm        = target_mm;
    follow_motion_.target.last_follow_target_ms = now_ms;
    if (follow_motion_.target.last_target_log_ms == 0U || now_ms - follow_motion_.target.last_target_log_ms >= 200U) {
        follow_motion_.target.last_target_log_ms = now_ms;
        APP_LOGI(
            TAG, "Follow target cycle=%lu target_mm=%.2f position_mm=%.2f decel_mm=%lu",
            (unsigned long)follow_motion_.cycle.motion_cycle_id, (double)target_mm, (double)keyboard->position_mm,
            (unsigned long)(request.deceleration_um / 1000U));
    }
    return true;
}

/* 桌面停止且高度在稳定窗口内的波动小于容差。 */
static bool desk_is_stable(const desk_snapshot_t *desk, uint32_t now_ms)
{
    if (desk == NULL || desk->moving || !desk->height_valid) {
        follow_baseline_.desk_stable_since_ms     = now_ms;
        follow_baseline_.desk_stable_reference_mm = desk != NULL ? desk->height_mm : 0;
        follow_baseline_.desk_sample_stale_logged = false;
        return false;
    }
    const uint32_t sample_age_ms = now_ms - desk->sampled_ms;
    if (sample_age_ms > FOLLOW_DESK_SAMPLE_MAX_AGE_MS) {
        if (!follow_baseline_.desk_sample_stale_logged) {
            follow_baseline_.desk_sample_stale_logged = true;
            APP_LOGW(
                TAG, "Desk height sample stale: age_ms=%lu height_mm=%ld", (unsigned long)sample_age_ms,
                (long)desk->height_mm);
        }
        follow_baseline_.desk_stable_since_ms     = now_ms;
        follow_baseline_.desk_stable_reference_mm = desk->height_mm;
        return false;
    }
    follow_baseline_.desk_sample_stale_logged = false;
    const int32_t  height_delta_mm            = desk->height_mm - follow_baseline_.desk_stable_reference_mm;
    const uint32_t height_change_mm           = (uint32_t)(height_delta_mm >= 0 ? height_delta_mm : -height_delta_mm);
    if (height_change_mm >= FOLLOW_DESK_STABLE_TOLERANCE_MM) {
        APP_LOGI(
            TAG, "Desk stability reset: reference_mm=%ld current_mm=%ld change_mm=%lu",
            (long)follow_baseline_.desk_stable_reference_mm, (long)desk->height_mm, (unsigned long)height_change_mm);
        follow_baseline_.desk_stable_reference_mm = desk->height_mm;
        follow_baseline_.desk_stable_since_ms     = now_ms;
        return false;
    }
    if (follow_baseline_.desk_stable_since_ms == 0U) {
        follow_baseline_.desk_stable_since_ms     = now_ms;
        follow_baseline_.desk_stable_reference_mm = desk->height_mm;
    }
    return follow_baseline_.desk_stable_since_ms != 0U &&
           now_ms - follow_baseline_.desk_stable_since_ms >= FOLLOW_DESK_STABLE_MS;
}

/* 先发停车，再等待设备确认静止工作模式；成功到位还需短时间内保持距离条件。 */
static void begin_follow_stop(uint32_t now_ms)
{
    if (!follow_motion_.cycle.stop_verify_requested) {
        (void)keyboard_service_stop_motion();
        follow_motion_.cycle.stop_verify_requested  = true;
        follow_motion_.cycle.stop_verify_started_ms = now_ms;
        follow_motion_.cycle.arrival_since_ms       = 0U;
        APP_LOGI(
            TAG, "Follow stopping cycle=%lu error=%s os_error=0x%08lx",
            (unsigned long)follow_motion_.cycle.motion_cycle_id, app_status_name(follow_publication_.completion_error),
            (unsigned long)follow_publication_.completion_os_error);
    }
    prv_set_state(APP_FOLLOW_STOPPING);
}

/* 本轮失败后不再发送位置目标；失败终态在停车确认后发布。 */
static void fail_cycle(app_status_t error, uint32_t os_error)
{
    follow_publication_.completion_error    = error;
    follow_publication_.completion_os_error = os_error;
    follow_publication_.completion_success  = false;
    follow_motion_.cycle.stop_for_distance  = false;
    follow_baseline_.wait_stable_baseline   = true;
    begin_follow_stop((uint32_t)(osal_now_us() / 1000));
}

/* 为成功、失败或取消生成独立终态序号，控制层不会漏掉相邻事件。 */
static void prv_mark_cycle_completed(bool success)
{
    follow_motion_.cycle.cycle_active       = false;
    follow_publication_.completion_success  = success;
    follow_publication_.completion_error    = success ? APP_OK : follow_publication_.completion_error;
    follow_publication_.completion_os_error = success ? APP_ERROR_NONE : follow_publication_.completion_os_error;
    ++follow_publication_.completion_sequence;
}

/* 无论成功失败都清除目标并保留 ON；失败等待稳定桌高重新建立基准。 */
static void complete_cycle(const desk_snapshot_t *desk)
{
    prv_mark_cycle_completed(follow_publication_.completion_error == APP_OK);
    prv_clear_cycle_target();
    follow_baseline_.height_baseline_valid = desk->height_valid;
    if (follow_baseline_.height_baseline_valid) {
        /* 成功保留当前稳定高度；失败先稳定再建立新基准。 */
        follow_baseline_.height_baseline_mm          = desk->height_mm;
        follow_baseline_.last_logged_height_delta_mm = 0;
        follow_baseline_.wait_stable_baseline        = follow_publication_.completion_success ? false : true;
    }
    prv_set_state(APP_FOLLOW_WAIT_DESK_ACTIVITY);
    prv_publish_status();
    APP_LOGI(
        TAG, "Follow cycle completed cycle=%lu success=%u desk_height_mm=%ld keyboard_mm=%.2f",
        (unsigned long)follow_motion_.cycle.motion_cycle_id, (unsigned)follow_publication_.completion_success,
        (long)desk->height_mm, (double)follow_motion_.target.last_position_mm);
}

/* 等待真实停车；距离在确认期间改变时，静止工作模式确认后再按新距离调整。 */
static void
update_follow_stop(const desk_snapshot_t *desk, const keyboard_service_snapshot_t *keyboard, uint32_t now_ms)
{
    /* 停止标志可早于物理停车，必须收到停车请求之后的新鲜零速反馈。 */
    if (follow_publication_.completion_error == APP_OK &&
        (!keyboard->online || keyboard->fault || keyboard->mode_failed ||
         (keyboard->motion_cycle_id == follow_motion_.cycle.motion_cycle_id &&
          keyboard->motion_failure != APP_KEYBOARD_MOTION_OK))) {
        follow_publication_.completion_error    = APP_FAIL;
        follow_publication_.completion_os_error = keyboard->motion_failure == APP_KEYBOARD_MOTION_OUTER_BLOCKED
                                                      ? APP_ERROR_KEYBOARD_OUTER_STALL
                                                      : APP_ERROR_KEYBOARD_FAULT;
        follow_baseline_.wait_stable_baseline   = true;
    }
    const bool stopped = keyboard->online && keyboard->idle_mode_verified && !keyboard->moving &&
                         fabsf(keyboard->velocity_rpm) < 0.05F &&
                         now_ms - keyboard->velocity_sampled_ms < FOLLOW_POSITION_MAX_AGE_MS &&
                         now_ms - keyboard->position_sampled_ms < FOLLOW_POSITION_MAX_AGE_MS &&
                         (int32_t)(keyboard->velocity_sampled_ms - follow_motion_.cycle.stop_verify_started_ms) >= 0;
    if (stopped) {
        app_distance_sample_t sample     = { 0 };
        const bool            has_target = filtered_tof_distance(&sample, now_ms);
        /* 丢失前已捕获目标后持续无样本才报告 TOF 不可用；初始丢目标仍伸到上限。 */
        if (follow_publication_.completion_error == APP_OK && follow_motion_.cycle.stop_for_distance && !has_target) {
            follow_publication_.completion_error    = APP_FAIL;
            follow_publication_.completion_os_error = APP_ERROR_TOF_UNAVAILABLE;
        }
        if (follow_publication_.completion_error == APP_OK && follow_motion_.cycle.stop_for_distance &&
            (!has_target || sample.too_close ||
             fabsf(sample.distance_mm - follow_config_.follow_safe_distance_mm) > FOLLOW_DISTANCE_STOP_TOLERANCE_MM)) {
            follow_motion_.target.last_target_mm = NAN;
            prv_set_state(APP_FOLLOW_EXTENDING);
            return;
        }
        if (follow_motion_.cycle.arrival_since_ms == 0U) {
            follow_motion_.cycle.arrival_since_ms = now_ms;
        }
        if (follow_publication_.completion_error != APP_OK ||
            now_ms - follow_motion_.cycle.arrival_since_ms >= FOLLOW_ARRIVAL_STABLE_MS) {
            complete_cycle(desk);
        }
        return;
    }
    follow_motion_.cycle.arrival_since_ms = 0U;
    if (now_ms - follow_motion_.cycle.stop_verify_started_ms >= FOLLOW_STOP_VERIFY_TIMEOUT_MS) {
        if (follow_publication_.completion_error == APP_OK) {
            follow_publication_.completion_error    = APP_ERR_TIMEOUT;
            follow_publication_.completion_os_error = APP_ERROR_TIMEOUT;
        }
        follow_baseline_.wait_stable_baseline = true;
        APP_LOGW(
            TAG, "Follow stop confirmation timeout cycle=%lu", (unsigned long)follow_motion_.cycle.motion_cycle_id);
        (void)keyboard_service_stop_motion();
        complete_cycle(desk);
        return;
    }
    if (now_ms - follow_motion_.target.last_follow_target_ms >= 200U) {
        (void)keyboard_service_stop_motion();
        follow_motion_.target.last_follow_target_ms = now_ms;
    }
}

/* 新触发建立新的周期标识并执行内收，本轮绝不继承上次目标。 */
static bool start_cycle(const desk_snapshot_t *desk, const keyboard_service_snapshot_t *keyboard, uint32_t now_ms)
{
    prv_clear_cycle_target();
    ++follow_motion_.cycle.motion_cycle_id;
    if (follow_motion_.cycle.motion_cycle_id == 0U) {
        ++follow_motion_.cycle.motion_cycle_id;
    }
    follow_motion_.cycle.cycle_active       = true;
    follow_motion_.cycle.cycle_started_ms   = now_ms;
    follow_publication_.completion_error    = APP_OK;
    follow_publication_.completion_os_error = APP_ERROR_NONE;
    follow_publication_.completion_success  = false;
    follow_baseline_.wait_stable_baseline   = false;
    prv_set_state(APP_FOLLOW_RETRACTING);
    APP_LOGI(
        TAG, "Follow cycle started cycle=%lu baseline_mm=%ld current_mm=%ld threshold_mm=%u",
        (unsigned long)follow_motion_.cycle.motion_cycle_id, (long)follow_baseline_.height_baseline_mm,
        (long)desk->height_mm, (unsigned)follow_config_.follow_height_delta_mm);
    return set_follow_target(keyboard, 0.0F, now_ms);
}

/* 按实时剩余位移计算双向目标；明确近障后退，目标丢失则伸到普通行程上限。 */
static void command_safe_follow_target(const keyboard_service_snapshot_t *keyboard, uint32_t now_ms)
{
    app_distance_sample_t sample     = { 0 };
    const bool            has_target = filtered_tof_distance(&sample, now_ms);
    const float           maximum_mm = keyboard_service_command_max_mm();
    /* 有效样本尚未积满三帧属于滤波预热，不能按目标丢失向外运动。 */
    if (!has_target && sample.sampled_ms != 0U) {
        if (isfinite(follow_motion_.target.last_target_mm)) {
            (void)keyboard_service_stop_motion();
            follow_motion_.target.last_target_mm = NAN;
            APP_LOGI(TAG, "Follow waiting for median cycle=%lu", (unsigned long)follow_motion_.cycle.motion_cycle_id);
        }
        follow_motion_.target.no_target_timing = false;
        return;
    }
    if (!has_target && !follow_motion_.target.no_target_timing) {
        follow_motion_.target.no_target_timing   = true;
        follow_motion_.target.no_target_since_ms = now_ms;
        (void)keyboard_service_stop_motion();
        follow_motion_.target.last_target_mm = NAN;
        APP_LOGI(TAG, "Follow target unavailable cycle=%lu", (unsigned long)follow_motion_.cycle.motion_cycle_id);
    }
    if (!has_target && now_ms - follow_motion_.target.no_target_since_ms < FOLLOW_NO_TARGET_CONFIRM_MS) {
        return;
    }
    if (has_target) {
        follow_motion_.target.no_target_timing = false;
    }
    const float remaining_mm =
        has_target ? sample.distance_mm - follow_config_.follow_safe_distance_mm : maximum_mm - keyboard->position_mm;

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
        follow_sensor_.reverse_distance_start_sequence = 0U;
        follow_sensor_.reverse_distance_last_sequence  = 0U;
    } else if (sample.sample_sequence != follow_sensor_.reverse_distance_last_sequence) {
        if (follow_sensor_.reverse_distance_start_sequence == 0U) {
            follow_sensor_.reverse_distance_start_sequence = sample.sample_sequence;
        }
        follow_sensor_.reverse_distance_last_sequence = sample.sample_sequence;
    }
    /* 用两个实际新帧序号确认，同一帧重复轮询不会满足条件。 */
    const bool reverse_confirmed = sample.too_close || (follow_sensor_.reverse_distance_start_sequence != 0U &&
                                                        follow_sensor_.reverse_distance_last_sequence !=
                                                            follow_sensor_.reverse_distance_start_sequence);
    if (reverse_confirmed) {
        follow_sensor_.reverse_distance_start_sequence = 0U;
        follow_sensor_.reverse_distance_last_sequence  = 0U;
    }
    const bool inner_unreachable = keyboard->position_mm <= FOLLOW_DISTANCE_STOP_TOLERANCE_MM && reverse_confirmed;
    if (inner_unreachable) {
        fail_cycle(APP_ERR_INVALID_STATE, APP_ERROR_POSITION_NOT_REACHED);
        return;
    }
    if (distance_reached || outer_reached) {
        follow_motion_.cycle.stop_for_distance = distance_reached;
        begin_follow_stop(now_ms);
        return;
    }
    if (reverse_required && !reverse_confirmed) {
        return;
    }
    if (now_ms - follow_motion_.target.last_follow_target_ms >= FOLLOW_TARGET_UPDATE_MS &&
        !set_follow_target(keyboard, target_mm, now_ms)) {
        fail_cycle(APP_ERR_INVALID_STATE, APP_ERROR_POSITION_NOT_REACHED);
    }
}

/* 任意运动阶段先检查本周期驱动终态，避免覆盖堵转结果或受理失败。 */
static bool prv_cycle_feedback_failed(const keyboard_service_snapshot_t *keyboard, uint32_t now_ms)
{
    if (now_ms - keyboard->position_sampled_ms >= FOLLOW_POSITION_MAX_AGE_MS ||
        now_ms - follow_motion_.cycle.cycle_started_ms >= FOLLOW_CYCLE_TIMEOUT_MS) {
        fail_cycle(APP_ERR_TIMEOUT, APP_ERROR_TIMEOUT);
        return true;
    }
    if (!keyboard->online || keyboard->fault || keyboard->mode_failed || !keyboard->origin_valid) {
        fail_cycle(APP_ERR_INVALID_STATE, APP_ERROR_KEYBOARD_FAULT);
        return true;
    }
    if (keyboard->motion_cycle_id == follow_motion_.cycle.motion_cycle_id &&
        keyboard->motion_failure != APP_KEYBOARD_MOTION_OK) {
        const uint32_t error = keyboard->motion_failure == APP_KEYBOARD_MOTION_OUTER_BLOCKED
                                   ? APP_ERROR_KEYBOARD_OUTER_STALL
                                   : APP_ERROR_POSITION_NOT_REACHED;
        fail_cycle(APP_ERR_INVALID_STATE, error);
        return true;
    }
    return false;
}

/* 没有活动周期时仅追踪桌高；失败后等待稳定基准，禁止按旧高度差自动重试。 */
static void
prv_wait_height_trigger(const desk_snapshot_t *desk, const keyboard_service_snapshot_t *keyboard, uint32_t now_ms)
{
    if (!keyboard->online || keyboard->fault || keyboard->mode_failed || !keyboard->origin_valid ||
        !desk->height_valid || now_ms - desk->sampled_ms > FOLLOW_DESK_SAMPLE_MAX_AGE_MS) {
        prv_set_state(APP_FOLLOW_PRECHECK);
        return;
    }
    if (follow_baseline_.wait_stable_baseline) {
        if (!desk_is_stable(desk, now_ms)) {
            prv_set_state(APP_FOLLOW_WAIT_DESK_ACTIVITY);
            return;
        }
        follow_baseline_.wait_stable_baseline  = false;
        follow_baseline_.height_baseline_valid = false;
    }
    if (!follow_baseline_.height_baseline_valid) {
        follow_baseline_.height_baseline_mm          = desk->height_mm;
        follow_baseline_.height_baseline_valid       = true;
        follow_baseline_.wait_stable_baseline        = false;
        follow_baseline_.last_logged_height_delta_mm = 0;
        APP_LOGI(
            TAG, "Follow baseline set height_mm=%ld delta_mm=%u", (long)follow_baseline_.height_baseline_mm,
            (unsigned)follow_config_.follow_height_delta_mm);
    }
    const int32_t delta_mm = desk->height_mm - follow_baseline_.height_baseline_mm;
    if (delta_mm != follow_baseline_.last_logged_height_delta_mm) {
        follow_baseline_.last_logged_height_delta_mm = delta_mm;
        APP_LOGI(
            TAG,
            "Follow height tracked: baseline_mm=%ld current_mm=%ld height_delta_mm=%ld "
            "threshold_mm=%u sample_age_ms=%lu moving=%u",
            (long)follow_baseline_.height_baseline_mm, (long)desk->height_mm, (long)delta_mm,
            (unsigned)follow_config_.follow_height_delta_mm, (unsigned long)(now_ms - desk->sampled_ms),
            (unsigned)desk->moving);
    }
    if (abs(delta_mm) >= follow_config_.follow_height_delta_mm) {
        if (!start_cycle(desk, keyboard, now_ms)) {
            fail_cycle(APP_ERR_INVALID_STATE, APP_ERROR_POSITION_NOT_REACHED);
        }
        return;
    }
    prv_set_state(APP_FOLLOW_WAIT_DESK_ACTIVITY);
}

/* 桌高触发后先内收；桌面停止稳定后由实时 TOF 双向跟随接管。 */
static void
update_height_follow(const desk_snapshot_t *desk, const keyboard_service_snapshot_t *keyboard, uint32_t now_ms)
{
    if (follow_config_.state == APP_FOLLOW_STOPPING) {
        update_follow_stop(desk, keyboard, now_ms);
        return;
    }
    if (!follow_motion_.cycle.cycle_active) {
        prv_wait_height_trigger(desk, keyboard, now_ms);
        return;
    }
    if (prv_cycle_feedback_failed(keyboard, now_ms)) {
        return;
    }
    if (!desk->height_valid || now_ms - desk->sampled_ms > FOLLOW_DESK_SAMPLE_MAX_AGE_MS) {
        fail_cycle(APP_ERR_TIMEOUT, APP_ERROR_TIMEOUT);
        return;
    }
    const bool desk_stable = desk_is_stable(desk, now_ms);
    if (follow_config_.state == APP_FOLLOW_RETRACTING) {
        /* 桌稳后必须停止旧内收，等三帧中值就绪再下发 TOF 绝对目标。 */
        if (!keyboard->moving && keyboard->position_mm <= FOLLOW_DISTANCE_STOP_TOLERANCE_MM) {
            follow_motion_.target.last_target_mm = NAN;
        }
        if (desk_stable) {
            /* TOF 预热时先停掉内收，不能在没有三帧距离时继承运动。 */
            (void)keyboard_service_stop_motion();
            follow_motion_.target.last_target_mm = NAN;
            prv_set_state(APP_FOLLOW_EXTENDING);
            command_safe_follow_target(keyboard, now_ms);
        } else if (!keyboard->moving && keyboard->position_mm <= FOLLOW_DISTANCE_STOP_TOLERANCE_MM) {
            (void)keyboard_service_stop_motion();
            follow_motion_.target.last_target_mm = NAN;
            prv_set_state(APP_FOLLOW_WAIT_DESK_STABLE);
        }
        return;
    }
    if (!desk_stable) {
        if (follow_config_.state != APP_FOLLOW_WAIT_DESK_STABLE) {
            (void)keyboard_service_stop_motion();
            follow_motion_.target.last_target_mm = NAN;
            APP_LOGI(
                TAG, "Follow paused for desk stability cycle=%lu", (unsigned long)follow_motion_.cycle.motion_cycle_id);
        }
        prv_set_state(APP_FOLLOW_WAIT_DESK_STABLE);
        return;
    }
    if (follow_config_.state == APP_FOLLOW_WAIT_DESK_STABLE) {
        follow_motion_.target.last_target_mm = NAN;
        prv_set_state(APP_FOLLOW_EXTENDING);
    }
    command_safe_follow_target(keyboard, now_ms);
}

/* 初始化随动状态；周期标识保留，重复启动不引用旧目标。 */
app_status_t follow_service_start(void)
{
    if (follow_config_.started) {
        return APP_OK;
    }
    memset(follow_sensor_.tof, 0, sizeof(follow_sensor_.tof));
    follow_sensor_.tof_count               = 0U;
    follow_config_.follow_enabled          = false;
    follow_config_.follow_safe_distance_mm = APP_KEYBOARD_FOLLOW_SAFE_DISTANCE_DEFAULT_MM;
    follow_config_.follow_height_delta_mm  = APP_KEYBOARD_FOLLOW_HEIGHT_DELTA_DEFAULT_MM;
    follow_config_.state                   = APP_FOLLOW_DISABLED;
    prv_clear_cycle_target();
    follow_baseline_.wait_stable_baseline       = false;
    follow_motion_.target.last_position_mm      = 1.0F;
    follow_baseline_.height_baseline_valid      = false;
    follow_motion_.cycle.cycle_active           = false;
    follow_motion_.target.last_follow_target_ms = 0U;
    tof_filter_reset(&follow_sensor_.follow_filter);
    follow_motion_.target.no_target_timing       = false;
    follow_motion_.target.no_target_since_ms     = 0U;
    follow_baseline_.desk_stable_since_ms        = 0U;
    follow_baseline_.desk_stable_reference_mm    = 0;
    follow_baseline_.desk_sample_stale_logged    = false;
    follow_baseline_.last_logged_height_delta_mm = INT32_MIN;
    follow_motion_.cycle.arrival_since_ms        = 0U;
    follow_motion_.cycle.stop_verify_started_ms  = 0U;
    follow_motion_.cycle.stop_verify_requested   = false;
    /* 序号与周期标识跨重复启动保留，避免旧反馈与新一轮碰撞。 */
    follow_publication_.completion_error            = APP_OK;
    follow_publication_.completion_os_error         = APP_ERROR_NONE;
    follow_publication_.completion_success          = false;
    follow_motion_.cycle.immediate_update_requested = false;
    follow_config_.started                          = true;
    prv_publish_status();
    APP_LOGI(TAG, "Follow service started cycle=%lu", (unsigned long)follow_motion_.cycle.motion_cycle_id);
    return APP_OK;
}

/* 停止服务并取消活动周期，清除本轮缓存。 */
void follow_service_stop(void)
{
    if (follow_config_.started) {
        (void)keyboard_service_stop_motion();
    }
    follow_service_cancel_cycle();
    follow_config_.follow_enabled                   = false;
    follow_motion_.cycle.cycle_active               = false;
    follow_config_.started                          = false;
    follow_config_.state                            = APP_FOLLOW_DISABLED;
    follow_motion_.cycle.immediate_update_requested = false;
    follow_baseline_.desk_sample_stale_logged       = false;
    prv_clear_cycle_target();
    prv_publish_status();
    APP_LOGI(TAG, "Follow service stopped");
}

/* 切换 ON 状态；重复打开不重置活动周期。 */
app_status_t follow_service_set_enabled(bool follow_enabled)
{
    if (!follow_config_.started) {
        return APP_ERR_INVALID_STATE;
    }
    if (follow_enabled && follow_config_.follow_enabled) {
        follow_motion_.cycle.immediate_update_requested = true;
        prv_publish_status();
        return APP_OK;
    }
    if (!follow_enabled && !follow_config_.follow_enabled) {
        return APP_OK;
    }
    if (!follow_enabled) {
        follow_service_cancel_cycle();
    }
    prv_clear_cycle_target();
    follow_baseline_.wait_stable_baseline        = false;
    follow_config_.follow_enabled                = follow_enabled;
    follow_motion_.cycle.cycle_active            = false;
    follow_baseline_.height_baseline_valid       = false;
    follow_baseline_.last_logged_height_delta_mm = INT32_MIN;
    follow_motion_.target.no_target_timing       = false;
    follow_motion_.cycle.arrival_since_ms        = 0U;
    follow_motion_.cycle.stop_verify_requested   = false;
    follow_config_.state                         = follow_enabled ? APP_FOLLOW_WAIT_DESK_ACTIVITY : APP_FOLLOW_DISABLED;
    follow_motion_.cycle.immediate_update_requested = follow_enabled;
    prv_publish_status();
    APP_LOGI(TAG, "Follow mode changed enabled=%u", (unsigned)follow_enabled);
    return APP_OK;
}

/* 校验并更新安全距离，活动周期下一拍立即使用。 */
app_status_t follow_service_set_safe_distance(uint8_t distance_mm)
{
    if (!follow_config_.started) {
        return APP_ERR_INVALID_STATE;
    }
    if (distance_mm < APP_KEYBOARD_FOLLOW_SAFE_DISTANCE_MIN_MM ||
        distance_mm > APP_KEYBOARD_FOLLOW_SAFE_DISTANCE_MAX_MM) {
        return APP_ERR_INVALID_ARG;
    }
    follow_config_.follow_safe_distance_mm          = distance_mm;
    follow_motion_.cycle.immediate_update_requested = true;
    prv_publish_status();
    APP_LOGI(TAG, "Follow safe distance set: %u mm", (unsigned)distance_mm);
    return APP_OK;
}

/* 更新桌高触发阈值，空闲时重建基准。 */
app_status_t follow_service_set_height_delta(uint16_t height_delta_mm)
{
    if (!follow_config_.started) {
        return APP_ERR_INVALID_STATE;
    }
    if (height_delta_mm < APP_KEYBOARD_FOLLOW_HEIGHT_DELTA_MIN_MM ||
        height_delta_mm > APP_KEYBOARD_FOLLOW_HEIGHT_DELTA_MAX_MM) {
        return APP_ERR_INVALID_ARG;
    }
    follow_config_.follow_height_delta_mm = height_delta_mm;
    if (follow_config_.follow_enabled && !follow_motion_.cycle.cycle_active) {
        follow_baseline_.height_baseline_valid       = false;
        follow_baseline_.last_logged_height_delta_mm = INT32_MIN;
        prv_set_state(APP_FOLLOW_WAIT_DESK_ACTIVITY);
    }
    follow_motion_.cycle.immediate_update_requested = true;
    prv_publish_status();
    APP_LOGI(TAG, "Follow height delta set: %u mm", (unsigned)height_delta_mm);
    return APP_OK;
}

/* 结束当前随动周期；停止输出由外部取消或新命令提交方决定。 */
static void prv_finish_cycle(bool should_stop_motion, bool canceled_by_stop)
{
    if (!follow_config_.started) {
        return;
    }
    if (follow_motion_.cycle.cycle_active) {
        if (should_stop_motion) {
            (void)keyboard_service_stop_motion();
        }
        /* 先写取消原因再生成序号，终态快照才能携带 SUPERSEDED。 */
        follow_publication_.completion_error    = APP_ERR_INVALID_STATE;
        follow_publication_.completion_os_error = canceled_by_stop ? APP_ERROR_CANCELED_BY_STOP : APP_ERROR_SUPERSEDED;
        prv_mark_cycle_completed(false);
    }
    follow_motion_.cycle.cycle_active = false;
    prv_clear_cycle_target();
    follow_baseline_.height_baseline_valid       = false;
    follow_baseline_.wait_stable_baseline        = true;
    follow_baseline_.desk_stable_since_ms        = 0U;
    follow_baseline_.last_logged_height_delta_mm = INT32_MIN;
    prv_set_state(follow_config_.follow_enabled ? APP_FOLLOW_WAIT_DESK_ACTIVITY : APP_FOLLOW_DISABLED);
    follow_motion_.cycle.immediate_update_requested = follow_config_.follow_enabled;
    prv_publish_status();
    APP_LOGI(
        TAG, "Follow cycle cancelled cycle=%lu enabled=%u", (unsigned long)follow_motion_.cycle.motion_cycle_id,
        (unsigned)follow_config_.follow_enabled);
}

/* 显式取消随动周期时停止小桌板。 */
void follow_service_cancel_cycle(void)
{
    prv_finish_cycle(true, true);
}

/* 新控制命令已经接管输出时只结束旧周期，避免停止新目标。 */
void follow_service_abandon_cycle(bool canceled_by_stop)
{
    prv_finish_cycle(false, canceled_by_stop);
}

/* 按是否存在活动周期选择控制任务调度频率。 */
follow_schedule_mode_t follow_service_schedule_mode(void)
{
    if (!follow_config_.started || !follow_config_.follow_enabled) {
        return APP_FOLLOW_SCHEDULE_OFF;
    }
    if (follow_motion_.cycle.cycle_active) {
        return APP_FOLLOW_SCHEDULE_ACTIVE;
    }
    return APP_FOLLOW_SCHEDULE_WAIT_DESK_SAMPLE;
}

/* 报告开关或配置引起的即时调度需求。 */
bool follow_service_has_immediate_update(void)
{
    return follow_config_.started && follow_motion_.cycle.immediate_update_requested;
}

/* 复制指定槽的测量结果，由控制任务串行调用。 */
void follow_service_set_tof(const tof_slot_t *slot, size_t index)
{
    if (slot != NULL && index < 3U) {
        follow_sensor_.tof[index] = *slot;
    }
}

/* 限制 TOF 槽数，避免遍历越界。 */
void follow_service_set_tof_count(size_t count)
{
    follow_sensor_.tof_count = count > 3U ? 3U : count;
}

/* 按控制任务时间戳推进一次随动状态机。 */
void follow_service_update(const desk_snapshot_t *desk, const keyboard_service_snapshot_t *keyboard, uint32_t now_ms)
{
    if (!follow_config_.started || !follow_config_.follow_enabled || desk == NULL || keyboard == NULL) {
        return;
    }
    follow_motion_.cycle.immediate_update_requested = false;
    follow_motion_.target.last_position_mm =
        keyboard->position_mm >= 0.0F ? keyboard->position_mm : follow_motion_.target.last_position_mm;
    update_height_follow(desk, keyboard, now_ms);
}

/* 读取已发布的阶段快照。 */
bool follow_service_get_state(follow_state_t *state)
{
    if (state == NULL || !follow_config_.started) {
        return false;
    }
    osal_critical_enter(&follow_publication_.status_lock);
    *state = follow_publication_.published_status.state;
    osal_critical_exit(&follow_publication_.status_lock);
    return true;
}

/* 读取包含完成序号及终态的一致快照。 */
bool follow_service_get_status(follow_service_status_t *status)
{
    if (status == NULL || !follow_config_.started) {
        return false;
    }
    osal_critical_enter(&follow_publication_.status_lock);
    *status = follow_publication_.published_status;
    osal_critical_exit(&follow_publication_.status_lock);
    return true;
}
