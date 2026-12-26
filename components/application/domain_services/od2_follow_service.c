/**
 * @file od2_follow_service.c
 * @brief 实现桌高变化监控、自动内收和 TOF 跟随外伸。
 */
#include "od2_follow_service.h"
#include "osal_api.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "app_log.h"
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
static bool               started_;
static bool               follow_enabled_;
static uint8_t            follow_safe_distance_mm_ = OD2_KEYBOARD_FOLLOW_SAFE_DISTANCE_DEFAULT_MM;
static uint16_t           follow_height_delta_mm_  = OD2_KEYBOARD_FOLLOW_HEIGHT_DELTA_DEFAULT_MM;
static od2_follow_state_t state_;
static od2_tof_slot_t     tof_[3];
static size_t             tof_count_;
static float              last_target_mm_;
static float              last_position_mm_;
static int32_t            height_baseline_mm_;
static bool               height_baseline_valid_;
static bool               wait_stable_baseline_;
static bool               cycle_active_;
static uint32_t           motion_cycle_id_;
static uint32_t           cycle_started_ms_;
static uint32_t           last_follow_target_ms_;
static uint32_t           last_target_log_ms_;
static float              distance_history_mm_[FOLLOW_DISTANCE_HISTORY_FRAMES];
static size_t             distance_history_count_;
static uint32_t           distance_history_sample_ms_;
/* 反向运动需要连续两帧确认，避免单次异常距离把运动方向立刻翻转。 */
static uint32_t            reverse_distance_start_sequence_;
static uint32_t            reverse_distance_last_sequence_;
static bool                no_target_timing_;
static uint32_t            no_target_since_ms_;
static uint32_t            desk_stable_since_ms_;
static int32_t             desk_stable_reference_mm_;
static bool                desk_sample_stale_logged_;
static int32_t             last_logged_height_delta_mm_;
static uint32_t            arrival_since_ms_;
static uint32_t            loop_restore_started_ms_;
static bool                loop_restore_requested_;
static bool                stop_for_distance_;
static uint32_t            completion_sequence_;
static od2_status_t        completion_error_;
static uint32_t            completion_os_error_;
static bool                completion_success_;
static bool                immediate_update_requested_;
static od2_follow_status_t published_status_;
static osal_critical_t     status_lock_ = OSAL_CRITICAL_INITIALIZER;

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
        .state                   = state_,
        .follow_enabled          = follow_enabled_,
        .follow_safe_distance_mm = follow_safe_distance_mm_,
        .follow_height_delta_mm  = follow_height_delta_mm_,
        .cycle_active            = cycle_active_,
        .completion_success      = completion_success_,
        .completion_sequence     = completion_sequence_,
        .completion_error        = completion_error_,
        .completion_os_error     = completion_os_error_,
    };
    osal_critical_enter(&status_lock_);
    published_status_ = next;
    osal_critical_exit(&status_lock_);
}

/* 更新阶段并使恢复外伸时重新确认停车条件。 */
static void prv_set_state(od2_follow_state_t state)
{
    if (state == OD2_FOLLOW_EXTENDING && state_ != OD2_FOLLOW_EXTENDING) {
        arrival_since_ms_       = 0U;
        loop_restore_requested_ = false;
    }
    if (state_ != state) {
        state_ = state;
        prv_publish_status();
    }
}

/* 最近的有效目标优先；明确近障没有可靠毫米值时按 0 mm 下界处理。 */
static bool nearest_tof_distance(follow_distance_sample_t *sample, uint32_t now_ms)
{
    bool found = false;
    for (size_t index = 0U; index < tof_count_; ++index) {
        const od2_tof_slot_t *slot = &tof_[index];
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
        distance_history_count_     = 0U;
        distance_history_sample_ms_ = 0U;
        return false;
    }
    if (sample->too_close) {
        distance_history_count_     = 0U;
        distance_history_sample_ms_ = 0U;
        return true;
    }
    if (distance_history_count_ == 0U || sample->sampled_ms != distance_history_sample_ms_) {
        if (distance_history_count_ < FOLLOW_DISTANCE_HISTORY_FRAMES) {
            ++distance_history_count_;
        }
        for (size_t index = distance_history_count_ - 1U; index > 0U; --index) {
            distance_history_mm_[index] = distance_history_mm_[index - 1U];
        }
        distance_history_mm_[0]     = sample->distance_mm;
        distance_history_sample_ms_ = sample->sampled_ms;
    }
    if (distance_history_count_ < FOLLOW_DISTANCE_HISTORY_FRAMES) {
        return false;
    }
    float sorted[FOLLOW_DISTANCE_HISTORY_FRAMES];
    for (size_t index = 0U; index < distance_history_count_; ++index) {
        sorted[index] = distance_history_mm_[index];
    }
    for (size_t left = 0U; left + 1U < distance_history_count_; ++left) {
        for (size_t right = left + 1U; right < distance_history_count_; ++right) {
            if (sorted[right] < sorted[left]) {
                const float temporary = sorted[left];
                sorted[left]          = sorted[right];
                sorted[right]         = temporary;
            }
        }
    }
    sample->distance_mm = sorted[distance_history_count_ / 2U];
    return true;
}

/* 清除本轮目标和传感器历史，下一轮首次命令不受旧目标去重影响。 */
static void prv_clear_cycle_target(void)
{
    last_target_mm_                  = NAN;
    distance_history_count_          = 0U;
    distance_history_sample_ms_      = 0U;
    reverse_distance_start_sequence_ = 0U;
    reverse_distance_last_sequence_  = 0U;
    no_target_timing_                = false;
    arrival_since_ms_                = 0U;
    loop_restore_requested_          = false;
    stop_for_distance_               = false;
    last_follow_target_ms_           = 0U;
}

/* 整体提交本轮目标；只在驱动仍执行同周期同目标时跳过去重。 */
static bool set_follow_target(const od2_keyboard_snapshot_t *keyboard, float target_mm, uint32_t now_ms)
{
    const float maximum_mm = od2_keyboard_command_max_mm();
    if (maximum_mm <= 0.0F || !isfinite(target_mm)) {
        return false;
    }
    target_mm = fminf(maximum_mm, fmaxf(0.0F, target_mm));
    if (isfinite(last_target_mm_) && fabsf(target_mm - last_target_mm_) < 0.5F && keyboard->moving &&
        keyboard->motion_cycle_id == motion_cycle_id_ && keyboard->motion_failure == OD2_KEYBOARD_MOTION_OK) {
        return true;
    }
    const od2_keyboard_motion_request_t request = {
        .target_um          = (int32_t)lroundf(target_mm * 1000.0F),
        .deceleration_um    = state_ == OD2_FOLLOW_RETRACTING ? 0U : FOLLOW_DECELERATION_UM,
        .cycle_id           = motion_cycle_id_,
        .settle_ms          = FOLLOW_ARRIVAL_STABLE_MS,
        .seek_retract_limit = state_ == OD2_FOLLOW_RETRACTING,
    };
    if (od2_keyboard_set_motion(&request) != OD2_OK) {
        return false;
    }
    last_target_mm_        = target_mm;
    last_follow_target_ms_ = now_ms;
    if (last_target_log_ms_ == 0U || now_ms - last_target_log_ms_ >= 200U) {
        last_target_log_ms_ = now_ms;
        APP_LOGI(
            TAG, "Follow target cycle=%lu target_mm=%.2f position_mm=%.2f decel_mm=%lu",
            (unsigned long)motion_cycle_id_, (double)target_mm, (double)keyboard->position_mm,
            (unsigned long)(request.deceleration_um / 1000U));
    }
    return true;
}

/* 桌面停止且高度在稳定窗口内的波动小于容差。 */
static bool desk_is_stable(const od2_desk_snapshot_t *desk, uint32_t now_ms)
{
    if (desk == NULL || desk->moving || !desk->height_valid) {
        desk_stable_since_ms_     = now_ms;
        desk_stable_reference_mm_ = desk != NULL ? desk->height_mm : 0;
        desk_sample_stale_logged_ = false;
        return false;
    }
    const uint32_t sample_age_ms = now_ms - desk->sampled_ms;
    if (sample_age_ms > FOLLOW_DESK_SAMPLE_MAX_AGE_MS) {
        if (!desk_sample_stale_logged_) {
            desk_sample_stale_logged_ = true;
            APP_LOGW(
                TAG, "Desk height sample stale: age_ms=%lu height_mm=%ld", (unsigned long)sample_age_ms,
                (long)desk->height_mm);
        }
        desk_stable_since_ms_     = now_ms;
        desk_stable_reference_mm_ = desk->height_mm;
        return false;
    }
    desk_sample_stale_logged_       = false;
    const int32_t  height_delta_mm  = desk->height_mm - desk_stable_reference_mm_;
    const uint32_t height_change_mm = (uint32_t)(height_delta_mm >= 0 ? height_delta_mm : -height_delta_mm);
    if (height_change_mm >= FOLLOW_DESK_STABLE_TOLERANCE_MM) {
        APP_LOGI(
            TAG, "Desk stability reset: reference_mm=%ld current_mm=%ld change_mm=%lu", (long)desk_stable_reference_mm_,
            (long)desk->height_mm, (unsigned long)height_change_mm);
        desk_stable_reference_mm_ = desk->height_mm;
        desk_stable_since_ms_     = now_ms;
        return false;
    }
    if (desk_stable_since_ms_ == 0U) {
        desk_stable_since_ms_     = now_ms;
        desk_stable_reference_mm_ = desk->height_mm;
    }
    return desk_stable_since_ms_ != 0U && now_ms - desk_stable_since_ms_ >= FOLLOW_DESK_STABLE_MS;
}

/* 先发停车，再等待电流环确认；成功到位还需短时间内保持距离条件。 */
static void begin_follow_stop(uint32_t now_ms)
{
    if (!loop_restore_requested_) {
        (void)od2_keyboard_stop_motion();
        loop_restore_requested_  = true;
        loop_restore_started_ms_ = now_ms;
        arrival_since_ms_        = 0U;
        APP_LOGI(
            TAG, "Follow stopping cycle=%lu error=%s os_error=0x%08lx", (unsigned long)motion_cycle_id_,
            od2_status_name(completion_error_), (unsigned long)completion_os_error_);
    }
    prv_set_state(OD2_FOLLOW_STOPPING);
}

/* 本轮失败后不再发送位置目标；失败终态在停车确认后发布。 */
static void fail_cycle(od2_status_t error, uint32_t os_error)
{
    completion_error_     = error;
    completion_os_error_  = os_error;
    completion_success_   = false;
    stop_for_distance_    = false;
    wait_stable_baseline_ = true;
    begin_follow_stop((uint32_t)(osal_now_us() / 1000));
}

/* 为成功、失败或取消生成独立终态序号，控制层不会漏掉相邻事件。 */
static void prv_mark_cycle_completed(bool success)
{
    cycle_active_        = false;
    completion_success_  = success;
    completion_error_    = success ? OD2_OK : completion_error_;
    completion_os_error_ = success ? OD2_ERROR_NONE : completion_os_error_;
    ++completion_sequence_;
}

/* 无论成功失败都清除目标并保留 ON；失败等待稳定桌高重新建立基准。 */
static void complete_cycle(const od2_desk_snapshot_t *desk)
{
    prv_mark_cycle_completed(completion_error_ == OD2_OK);
    prv_clear_cycle_target();
    height_baseline_valid_ = desk->height_valid;
    if (height_baseline_valid_) {
        /* 成功保留当前稳定高度；失败先稳定再建立新基准。 */
        height_baseline_mm_          = desk->height_mm;
        last_logged_height_delta_mm_ = 0;
        wait_stable_baseline_        = completion_success_ ? false : true;
    }
    prv_set_state(OD2_FOLLOW_WAIT_DESK_ACTIVITY);
    prv_publish_status();
    APP_LOGI(
        TAG, "Follow cycle completed cycle=%lu success=%u desk_height_mm=%ld keyboard_mm=%.2f",
        (unsigned long)motion_cycle_id_, (unsigned)completion_success_, (long)desk->height_mm,
        (double)last_position_mm_);
}

/* 等待真实停车；距离在确认期间改变时，电流环恢复后再按新距离调整。 */
static void
update_follow_stop(const od2_desk_snapshot_t *desk, const od2_keyboard_snapshot_t *keyboard, uint32_t now_ms)
{
    /* 停止标志可早于物理停车，必须收到停车请求之后的新鲜零速反馈。 */
    if (completion_error_ == OD2_OK &&
        (!keyboard->online || keyboard->fault || keyboard->mode_failed ||
         (keyboard->motion_cycle_id == motion_cycle_id_ && keyboard->motion_failure != OD2_KEYBOARD_MOTION_OK))) {
        completion_error_     = OD2_FAIL;
        completion_os_error_  = keyboard->motion_failure == OD2_KEYBOARD_MOTION_OUTER_BLOCKED
                                    ? OD2_ERROR_KEYBOARD_OUTER_STALL
                                    : OD2_ERROR_KEYBOARD_FAULT;
        wait_stable_baseline_ = true;
    }
    const bool stopped = keyboard->online && keyboard->current_loop_active && !keyboard->moving &&
                         fabsf(keyboard->velocity_rpm) < 0.05F &&
                         now_ms - keyboard->velocity_sampled_ms < FOLLOW_POSITION_MAX_AGE_MS &&
                         now_ms - keyboard->position_sampled_ms < FOLLOW_POSITION_MAX_AGE_MS &&
                         (int32_t)(keyboard->velocity_sampled_ms - loop_restore_started_ms_) >= 0;
    if (stopped) {
        follow_distance_sample_t sample     = { 0 };
        const bool               has_target = filtered_tof_distance(&sample, now_ms);
        /* 丢失前已捕获目标后持续无样本才报告 TOF 不可用；初始丢目标仍伸到上限。 */
        if (completion_error_ == OD2_OK && stop_for_distance_ && !has_target) {
            completion_error_    = OD2_FAIL;
            completion_os_error_ = OD2_ERROR_TOF_UNAVAILABLE;
        }
        if (completion_error_ == OD2_OK && stop_for_distance_ &&
            (!has_target || sample.too_close ||
             fabsf(sample.distance_mm - follow_safe_distance_mm_) > FOLLOW_DISTANCE_STOP_TOLERANCE_MM)) {
            last_target_mm_ = NAN;
            prv_set_state(OD2_FOLLOW_EXTENDING);
            return;
        }
        if (arrival_since_ms_ == 0U) {
            arrival_since_ms_ = now_ms;
        }
        if (completion_error_ != OD2_OK || now_ms - arrival_since_ms_ >= FOLLOW_ARRIVAL_STABLE_MS) {
            complete_cycle(desk);
        }
        return;
    }
    arrival_since_ms_ = 0U;
    if (now_ms - loop_restore_started_ms_ >= FOLLOW_LOOP_RESTORE_TIMEOUT_MS) {
        if (completion_error_ == OD2_OK) {
            completion_error_    = OD2_ERR_TIMEOUT;
            completion_os_error_ = OD2_ERROR_TIMEOUT;
        }
        wait_stable_baseline_ = true;
        APP_LOGW(TAG, "Follow stop confirmation timeout cycle=%lu", (unsigned long)motion_cycle_id_);
        (void)od2_keyboard_stop_motion();
        complete_cycle(desk);
        return;
    }
    if (now_ms - last_follow_target_ms_ >= 200U) {
        (void)od2_keyboard_stop_motion();
        last_follow_target_ms_ = now_ms;
    }
}

/* 新触发建立新的周期标识并执行内收，本轮绝不继承上次目标。 */
static bool start_cycle(const od2_desk_snapshot_t *desk, const od2_keyboard_snapshot_t *keyboard, uint32_t now_ms)
{
    prv_clear_cycle_target();
    ++motion_cycle_id_;
    if (motion_cycle_id_ == 0U) {
        ++motion_cycle_id_;
    }
    cycle_active_         = true;
    cycle_started_ms_     = now_ms;
    completion_error_     = OD2_OK;
    completion_os_error_  = OD2_ERROR_NONE;
    completion_success_   = false;
    wait_stable_baseline_ = false;
    prv_set_state(OD2_FOLLOW_RETRACTING);
    APP_LOGI(
        TAG, "Follow cycle started cycle=%lu baseline_mm=%ld current_mm=%ld threshold_mm=%u",
        (unsigned long)motion_cycle_id_, (long)height_baseline_mm_, (long)desk->height_mm,
        (unsigned)follow_height_delta_mm_);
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
        if (isfinite(last_target_mm_)) {
            (void)od2_keyboard_stop_motion();
            last_target_mm_ = NAN;
            APP_LOGI(TAG, "Follow waiting for median cycle=%lu", (unsigned long)motion_cycle_id_);
        }
        no_target_timing_ = false;
        return;
    }
    if (!has_target && !no_target_timing_) {
        no_target_timing_   = true;
        no_target_since_ms_ = now_ms;
        (void)od2_keyboard_stop_motion();
        last_target_mm_ = NAN;
        APP_LOGI(TAG, "Follow target unavailable cycle=%lu", (unsigned long)motion_cycle_id_);
    }
    if (!has_target && now_ms - no_target_since_ms_ < FOLLOW_NO_TARGET_CONFIRM_MS) {
        return;
    }
    if (has_target) {
        no_target_timing_ = false;
    }
    const float remaining_mm =
        has_target ? sample.distance_mm - follow_safe_distance_mm_ : maximum_mm - keyboard->position_mm;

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
        reverse_distance_start_sequence_ = 0U;
        reverse_distance_last_sequence_  = 0U;
    } else if (sample.sample_sequence != reverse_distance_last_sequence_) {
        if (reverse_distance_start_sequence_ == 0U) {
            reverse_distance_start_sequence_ = sample.sample_sequence;
        }
        reverse_distance_last_sequence_ = sample.sample_sequence;
    }
    /* 用两个实际新帧序号确认，同一帧重复轮询不会满足条件。 */
    const bool reverse_confirmed =
        sample.too_close ||
        (reverse_distance_start_sequence_ != 0U && reverse_distance_last_sequence_ != reverse_distance_start_sequence_);
    if (reverse_confirmed) {
        reverse_distance_start_sequence_ = 0U;
        reverse_distance_last_sequence_  = 0U;
    }
    const bool inner_unreachable = keyboard->position_mm <= FOLLOW_DISTANCE_STOP_TOLERANCE_MM && reverse_confirmed;
    if (inner_unreachable) {
        fail_cycle(OD2_ERR_INVALID_STATE, OD2_ERROR_POSITION_NOT_REACHED);
        return;
    }
    if (distance_reached || outer_reached) {
        stop_for_distance_ = distance_reached;
        begin_follow_stop(now_ms);
        return;
    }
    if (reverse_required && !reverse_confirmed) {
        return;
    }
    if (now_ms - last_follow_target_ms_ >= FOLLOW_TARGET_UPDATE_MS && !set_follow_target(keyboard, target_mm, now_ms)) {
        fail_cycle(OD2_ERR_INVALID_STATE, OD2_ERROR_POSITION_NOT_REACHED);
    }
}

/* 任意运动阶段先检查本周期驱动终态，避免覆盖堵转结果或受理失败。 */
static bool prv_cycle_feedback_failed(const od2_keyboard_snapshot_t *keyboard, uint32_t now_ms)
{
    if (now_ms - keyboard->position_sampled_ms >= FOLLOW_POSITION_MAX_AGE_MS ||
        now_ms - cycle_started_ms_ >= FOLLOW_CYCLE_TIMEOUT_MS) {
        fail_cycle(OD2_ERR_TIMEOUT, OD2_ERROR_TIMEOUT);
        return true;
    }
    if (!keyboard->online || keyboard->fault || keyboard->mode_failed || !keyboard->origin_valid) {
        fail_cycle(OD2_ERR_INVALID_STATE, OD2_ERROR_KEYBOARD_FAULT);
        return true;
    }
    if (keyboard->motion_cycle_id == motion_cycle_id_ && keyboard->motion_failure != OD2_KEYBOARD_MOTION_OK) {
        const uint32_t error = keyboard->motion_failure == OD2_KEYBOARD_MOTION_OUTER_BLOCKED
                                   ? OD2_ERROR_KEYBOARD_OUTER_STALL
                                   : OD2_ERROR_POSITION_NOT_REACHED;
        fail_cycle(OD2_ERR_INVALID_STATE, error);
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
    if (wait_stable_baseline_) {
        if (!desk_is_stable(desk, now_ms)) {
            prv_set_state(OD2_FOLLOW_WAIT_DESK_ACTIVITY);
            return;
        }
        wait_stable_baseline_  = false;
        height_baseline_valid_ = false;
    }
    if (!height_baseline_valid_) {
        height_baseline_mm_          = desk->height_mm;
        height_baseline_valid_       = true;
        wait_stable_baseline_        = false;
        last_logged_height_delta_mm_ = 0;
        APP_LOGI(
            TAG, "Follow baseline set height_mm=%ld delta_mm=%u", (long)height_baseline_mm_,
            (unsigned)follow_height_delta_mm_);
    }
    const int32_t delta_mm = desk->height_mm - height_baseline_mm_;
    if (delta_mm != last_logged_height_delta_mm_) {
        last_logged_height_delta_mm_ = delta_mm;
        APP_LOGI(
            TAG,
            "Follow height tracked: baseline_mm=%ld current_mm=%ld height_delta_mm=%ld "
            "threshold_mm=%u sample_age_ms=%lu moving=%u",
            (long)height_baseline_mm_, (long)desk->height_mm, (long)delta_mm, (unsigned)follow_height_delta_mm_,
            (unsigned long)(now_ms - desk->sampled_ms), (unsigned)desk->moving);
    }
    if (abs(delta_mm) >= follow_height_delta_mm_) {
        if (!start_cycle(desk, keyboard, now_ms)) {
            fail_cycle(OD2_ERR_INVALID_STATE, OD2_ERROR_POSITION_NOT_REACHED);
        }
        return;
    }
    prv_set_state(OD2_FOLLOW_WAIT_DESK_ACTIVITY);
}

/* 桌高触发后先内收；桌面停止稳定后由实时 TOF 双向跟随接管。 */
static void
update_height_follow(const od2_desk_snapshot_t *desk, const od2_keyboard_snapshot_t *keyboard, uint32_t now_ms)
{
    if (state_ == OD2_FOLLOW_STOPPING) {
        update_follow_stop(desk, keyboard, now_ms);
        return;
    }
    if (!cycle_active_) {
        prv_wait_height_trigger(desk, keyboard, now_ms);
        return;
    }
    if (prv_cycle_feedback_failed(keyboard, now_ms)) {
        return;
    }
    if (!desk->height_valid || now_ms - desk->sampled_ms > FOLLOW_DESK_SAMPLE_MAX_AGE_MS) {
        fail_cycle(OD2_ERR_TIMEOUT, OD2_ERROR_TIMEOUT);
        return;
    }
    const bool desk_stable = desk_is_stable(desk, now_ms);
    if (state_ == OD2_FOLLOW_RETRACTING) {
        /* 桌稳后必须停止旧内收，等三帧中值就绪再下发 TOF 绝对目标。 */
        if (!keyboard->moving && keyboard->position_mm <= FOLLOW_DISTANCE_STOP_TOLERANCE_MM) {
            last_target_mm_ = NAN;
        }
        if (desk_stable) {
            /* TOF 预热时先停掉内收，不能在没有三帧距离时继承运动。 */
            (void)od2_keyboard_stop_motion();
            last_target_mm_ = NAN;
            prv_set_state(OD2_FOLLOW_EXTENDING);
            command_safe_follow_target(keyboard, now_ms);
        } else if (!keyboard->moving && keyboard->position_mm <= FOLLOW_DISTANCE_STOP_TOLERANCE_MM) {
            (void)od2_keyboard_stop_motion();
            last_target_mm_ = NAN;
            prv_set_state(OD2_FOLLOW_WAIT_DESK_STABLE);
        }
        return;
    }
    if (!desk_stable) {
        if (state_ != OD2_FOLLOW_WAIT_DESK_STABLE) {
            (void)od2_keyboard_stop_motion();
            last_target_mm_ = NAN;
            APP_LOGI(TAG, "Follow paused for desk stability cycle=%lu", (unsigned long)motion_cycle_id_);
        }
        prv_set_state(OD2_FOLLOW_WAIT_DESK_STABLE);
        return;
    }
    if (state_ == OD2_FOLLOW_WAIT_DESK_STABLE) {
        last_target_mm_ = NAN;
        prv_set_state(OD2_FOLLOW_EXTENDING);
    }
    command_safe_follow_target(keyboard, now_ms);
}

/* 初始化随动状态；周期标识保留，重复启动不引用旧目标。 */
od2_status_t od2_follow_service_start(void)
{
    if (started_) {
        return OD2_OK;
    }
    memset(tof_, 0, sizeof(tof_));
    tof_count_               = 0U;
    follow_enabled_          = false;
    follow_safe_distance_mm_ = OD2_KEYBOARD_FOLLOW_SAFE_DISTANCE_DEFAULT_MM;
    follow_height_delta_mm_  = OD2_KEYBOARD_FOLLOW_HEIGHT_DELTA_DEFAULT_MM;
    state_                   = OD2_FOLLOW_DISABLED;
    prv_clear_cycle_target();
    wait_stable_baseline_        = false;
    last_position_mm_            = 1.0F;
    height_baseline_valid_       = false;
    cycle_active_                = false;
    last_follow_target_ms_       = 0U;
    distance_history_count_      = 0U;
    distance_history_sample_ms_  = 0U;
    no_target_timing_            = false;
    no_target_since_ms_          = 0U;
    desk_stable_since_ms_        = 0U;
    desk_stable_reference_mm_    = 0;
    desk_sample_stale_logged_    = false;
    last_logged_height_delta_mm_ = INT32_MIN;
    arrival_since_ms_            = 0U;
    loop_restore_started_ms_     = 0U;
    loop_restore_requested_      = false;
    /* 序号与周期标识跨重复启动保留，避免旧反馈与新一轮碰撞。 */
    completion_error_           = OD2_OK;
    completion_os_error_        = OD2_ERROR_NONE;
    completion_success_         = false;
    immediate_update_requested_ = false;
    started_                    = true;
    prv_publish_status();
    APP_LOGI(TAG, "Follow service started cycle=%lu", (unsigned long)motion_cycle_id_);
    return OD2_OK;
}

/* 停止服务并取消活动周期，清除本轮缓存。 */
void od2_follow_service_stop(void)
{
    if (started_) {
        (void)od2_keyboard_stop_motion();
    }
    od2_follow_service_cancel_cycle();
    follow_enabled_             = false;
    cycle_active_               = false;
    started_                    = false;
    state_                      = OD2_FOLLOW_DISABLED;
    immediate_update_requested_ = false;
    desk_sample_stale_logged_   = false;
    prv_clear_cycle_target();
    prv_publish_status();
    APP_LOGI(TAG, "Follow service stopped");
}

/* 切换 ON 状态；重复打开不重置活动周期。 */
od2_status_t od2_follow_service_set_enabled(bool follow_enabled)
{
    if (!started_) {
        return OD2_ERR_INVALID_STATE;
    }
    if (follow_enabled && follow_enabled_) {
        immediate_update_requested_ = true;
        prv_publish_status();
        return OD2_OK;
    }
    if (!follow_enabled && !follow_enabled_) {
        return OD2_OK;
    }
    if (!follow_enabled) {
        od2_follow_service_cancel_cycle();
    }
    prv_clear_cycle_target();
    wait_stable_baseline_        = false;
    follow_enabled_              = follow_enabled;
    cycle_active_                = false;
    height_baseline_valid_       = false;
    last_logged_height_delta_mm_ = INT32_MIN;
    no_target_timing_            = false;
    arrival_since_ms_            = 0U;
    loop_restore_requested_      = false;
    state_                       = follow_enabled ? OD2_FOLLOW_WAIT_DESK_ACTIVITY : OD2_FOLLOW_DISABLED;
    immediate_update_requested_  = follow_enabled;
    prv_publish_status();
    APP_LOGI(TAG, "Follow mode changed enabled=%u", (unsigned)follow_enabled);
    return OD2_OK;
}

/* 校验并更新安全距离，活动周期下一拍立即使用。 */
od2_status_t od2_follow_service_set_safe_distance(uint8_t distance_mm)
{
    if (!started_) {
        return OD2_ERR_INVALID_STATE;
    }
    if (distance_mm < OD2_KEYBOARD_FOLLOW_SAFE_DISTANCE_MIN_MM ||
        distance_mm > OD2_KEYBOARD_FOLLOW_SAFE_DISTANCE_MAX_MM) {
        return OD2_ERR_INVALID_ARG;
    }
    follow_safe_distance_mm_    = distance_mm;
    immediate_update_requested_ = true;
    prv_publish_status();
    APP_LOGI(TAG, "Follow safe distance set: %u mm", (unsigned)distance_mm);
    return OD2_OK;
}

/* 更新桌高触发阈值，空闲时重建基准。 */
od2_status_t od2_follow_service_set_height_delta(uint16_t height_delta_mm)
{
    if (!started_) {
        return OD2_ERR_INVALID_STATE;
    }
    if (height_delta_mm < OD2_KEYBOARD_FOLLOW_HEIGHT_DELTA_MIN_MM ||
        height_delta_mm > OD2_KEYBOARD_FOLLOW_HEIGHT_DELTA_MAX_MM) {
        return OD2_ERR_INVALID_ARG;
    }
    follow_height_delta_mm_ = height_delta_mm;
    if (follow_enabled_ && !cycle_active_) {
        height_baseline_valid_       = false;
        last_logged_height_delta_mm_ = INT32_MIN;
        prv_set_state(OD2_FOLLOW_WAIT_DESK_ACTIVITY);
    }
    immediate_update_requested_ = true;
    prv_publish_status();
    APP_LOGI(TAG, "Follow height delta set: %u mm", (unsigned)height_delta_mm);
    return OD2_OK;
}

/* 结束当前随动周期；停止输出由外部取消或新命令提交方决定。 */
static void prv_finish_cycle(bool should_stop_motion, bool canceled_by_stop)
{
    if (!started_) {
        return;
    }
    if (cycle_active_) {
        if (should_stop_motion) {
            (void)od2_keyboard_stop_motion();
        }
        /* 先写取消原因再生成序号，终态快照才能携带 SUPERSEDED。 */
        completion_error_    = OD2_ERR_INVALID_STATE;
        completion_os_error_ = canceled_by_stop ? OD2_ERROR_CANCELED_BY_STOP : OD2_ERROR_SUPERSEDED;
        prv_mark_cycle_completed(false);
    }
    cycle_active_ = false;
    prv_clear_cycle_target();
    height_baseline_valid_       = false;
    wait_stable_baseline_        = true;
    desk_stable_since_ms_        = 0U;
    last_logged_height_delta_mm_ = INT32_MIN;
    prv_set_state(follow_enabled_ ? OD2_FOLLOW_WAIT_DESK_ACTIVITY : OD2_FOLLOW_DISABLED);
    immediate_update_requested_ = follow_enabled_;
    prv_publish_status();
    APP_LOGI(
        TAG, "Follow cycle cancelled cycle=%lu enabled=%u", (unsigned long)motion_cycle_id_, (unsigned)follow_enabled_);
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
    if (!started_ || !follow_enabled_) {
        return OD2_FOLLOW_SCHEDULE_OFF;
    }
    if (cycle_active_) {
        return OD2_FOLLOW_SCHEDULE_ACTIVE;
    }
    return OD2_FOLLOW_SCHEDULE_WAIT_DESK_SAMPLE;
}

/* 报告开关或配置引起的即时调度需求。 */
bool od2_follow_service_has_immediate_update(void)
{
    return started_ && immediate_update_requested_;
}

/* 复制指定槽的测量结果，由控制任务串行调用。 */
void od2_follow_service_set_tof(const od2_tof_slot_t *slot, size_t index)
{
    if (slot != NULL && index < 3U) {
        tof_[index] = *slot;
    }
}

/* 限制 TOF 槽数，避免遍历越界。 */
void od2_follow_service_set_tof_count(size_t count)
{
    tof_count_ = count > 3U ? 3U : count;
}

/* 按控制任务时间戳推进一次随动状态机。 */
void od2_follow_service_update(
    const od2_desk_snapshot_t *desk, const od2_keyboard_snapshot_t *keyboard, uint32_t now_ms)
{
    if (!started_ || !follow_enabled_ || desk == NULL || keyboard == NULL) {
        return;
    }
    immediate_update_requested_ = false;
    last_position_mm_           = keyboard->position_mm >= 0.0F ? keyboard->position_mm : last_position_mm_;
    update_height_follow(desk, keyboard, now_ms);
}

/* 读取已发布的阶段快照。 */
bool od2_follow_service_get_state(od2_follow_state_t *state)
{
    if (state == NULL || !started_) {
        return false;
    }
    osal_critical_enter(&status_lock_);
    *state = published_status_.state;
    osal_critical_exit(&status_lock_);
    return true;
}

/* 读取包含完成序号及终态的一致快照。 */
bool od2_follow_service_get_status(od2_follow_status_t *status)
{
    if (status == NULL || !started_) {
        return false;
    }
    osal_critical_enter(&status_lock_);
    *status = published_status_;
    osal_critical_exit(&status_lock_);
    return true;
}
