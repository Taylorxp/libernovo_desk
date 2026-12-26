/**
 * @file od2_m0603_link.c
 * @brief 用独立任务串行访问旧 M0603B223 驱动并维护高频遥测快照。
 */
#include "od2_m0603_link.h"
#include "m0603_config_jobs.h"
#include "m0603_link_mailbox.h"
#include "osal_api.h"
#include <stdatomic.h>

#include <math.h>
#include <stddef.h>

#include "app_log.h"
#include "drv_m0603b223_motor.h"
#include "od2_mechanics.h"

enum {
    /* 母线遇阻只看电流本身，连续 2 个新鲜母线样本超阈值即确认，缩短触发延迟。 */
    BUS_STALL_CONFIRM_SAMPLES = 2U,
    /* 普通定位最后 20 mm 进入减速区，仍需确认位置是否真的停滞。 */
    PROGRESS_STALL_DECEL_MARGIN_MM = 20,
    PROGRESS_STALL_CONFIRM_MS      = 120U,
    /* 启动宽限需覆盖静摩擦挣扎期（实测 130~200ms）加反馈帧延迟，真实硬堵转仍由母线判据兜底。 */
    PROGRESS_STALL_START_GRACE_MS = 400U,
    /* 普通定位近目标仍要触发看门狗，缩短确认时间避免持续外顶。 */
    NEAR_TARGET_PROGRESS_STALL_CONFIRM_MS = 300U,
    FOLLOW_PROGRESS_STALL_CONFIRM_MS      = 700U,
    PROGRESS_MOTION_MIN_TICKS             = 16,
    /* 外端锁存期间位置上报日志限频间隔，避免手动推拉时刷屏。 */
    OUTER_LIMIT_REPORT_LOG_INTERVAL_MS = 1000U,
};

static const char *TAG = "m0603_link";
static void (*wake_)(void);
static osal_critical_t      lock_ = OSAL_CRITICAL_INITIALIZER;
static m0603_link_mailbox_t mailbox_;
static od2_m0603_snapshot_t snapshot_;
static od2_m0603_config_t   config_snapshot_;
static atomic_bool          started_;
/* 主动查询独立于运动邮箱，仅由通信任务消费，访问时使用 lock_。 */
static bool  status_query_pending_;
static float last_command_target_mm_;
/* 仅随动减速阶段延长推进观察窗，避免最低 0.1 rpm 被误判停滞。 */
static uint32_t motion_deceleration_um_;
static float    stall_reference_mm_;
static uint32_t stall_started_ms_;
static bool     stall_tracking_;
/* 母线遇阻判据按新鲜母线样本计数，不依赖速度变化。 */
static uint8_t  bus_stall_sample_count_;
static uint32_t bus_stall_sequence_;
static bool     progress_tracking_;
static bool     progress_seen_motion_;
static bool     progress_raw_tracking_;
static bool     speed_recovery_requested_;
static float    progress_reference_mm_;
static int64_t  progress_reference_ticks_;
static uint32_t progress_since_ms_;
static bool     config_save_pending_;
static bool     config_save_auto_;
static bool     config_store_gate_; /**< 持 link lock：存储在途时禁止新普通电机命令，STOP 永远放行。 */
static uint32_t config_save_retry_ms_;
/* 记录外端锁存期间实时位置上报日志的上次时刻。 */
static uint32_t outer_limit_report_log_ms_;

static const float progress_motion_threshold_mm_ = 0.05F;
/* 近目标位置推进需达到 0.5 mm 才重置停滞计时，防止微小爬行无限续命。 */
static const float near_target_progress_threshold_mm_ = 0.5F;

/* 按电机反馈的 4 A / 32767 满量程把原始电流转换为 mA。 */
static double raw_current_to_ma(int16_t current_raw)
{
    return (double)current_raw * 4000.0 / 32767.0;
}

/* 把驱动原始遥测转换为与具体电机无关的应用快照。 */
static void update_snapshot(void)
{
    drv_m0603b223_telemetry_t telemetry = { 0 };
    od2_m0603_config_t        config    = { 0 };
    if (!drv_m0603b223_motor_get_telemetry(&telemetry)) {
        return;
    }
    (void)drv_m0603b223_motor_get_config(&config);
    od2_m0603_snapshot_t snapshot = {
        .online              = telemetry.online,
        .origin_valid        = telemetry.origin_valid,
        .limit_active        = telemetry.limit_active,
        .moving              = telemetry.moving,
        .fault               = telemetry.fault_code != 0U || telemetry.homing_failed || telemetry.fault_latched,
        .fault_latched       = telemetry.fault_latched,
        .mode_failed         = telemetry.mode_failed,
        .homing_failed       = telemetry.homing_failed,
        .outer_limit_reached = false,
        .iq_current_valid    = telemetry.iq_current_valid,
        /* 母线有效性和序号透传到快照，供双向母线遇阻判据使用。 */
        .bus_current_valid                = telemetry.bus_current_valid,
        .speed_loop_active                = telemetry.speed_loop_active,
        .current_loop_active              = telemetry.current_loop_active,
        .homing_active                    = telemetry.homing_active,
        .position_mm                      = telemetry.position_um >= 0 ? (float)telemetry.position_um / 1000.0F : -1.0F,
        .raw_position_ticks               = telemetry.raw_position_ticks,
        .raw_position_valid               = telemetry.raw_position_valid,
        .target_mm                        = last_command_target_mm_,
        .velocity_rpm                     = (float)telemetry.speed_raw / 10.0F,
        .current_ma                       = telemetry.bus_current_ma,
        .iq_current_raw                   = telemetry.iq_current_raw,
        .bus_current_raw                  = telemetry.bus_current_raw,
        .speed_loop_stall_bus_current_raw = config.speed_loop_stall_bus_current_raw,
        .iq_current_sampled_ms            = telemetry.iq_current_sampled_ms,
        .iq_current_sequence              = telemetry.iq_current_sequence,
        .bus_current_sequence             = telemetry.bus_current_sequence,
        .acceleration_ms_per_rpm          = config.acceleration_ms_per_rpm,
        .fault_code                       = telemetry.fault_code,
        .homing_phase                     = telemetry.origin_valid ? 2U : 1U,
        .sampled_ms                       = (uint32_t)(osal_now_us() / 1000),
    };
    osal_critical_enter(&lock_);
    const bool outer_limit = snapshot_.outer_limit_reached;
    /* 周期失败持久保存，快照刷新和普通停车不能抹掉遇阻终态。 */
    snapshot.position_sampled_ms  = telemetry.position_sampled_ms;
    snapshot.velocity_sampled_ms  = telemetry.velocity_sampled_ms;
    snapshot.motion_cycle_id      = snapshot_.motion_cycle_id;
    snapshot.motion_failure       = snapshot_.motion_failure;
    bool log_outer_limit_position = false;
    if (outer_limit) {
        /* 外端锁存期间位置与目标保持真实值，供上位机实时刷新。 */
        snapshot.outer_limit_reached = true;
        snapshot.fault               = false;
        /* 手动推拉使位置变化达到 1 mm 时按 1 s 限频记录，便于核对实时上报。 */
        if (fabsf(snapshot.position_mm - snapshot_.position_mm) >= 1.0F &&
            snapshot.sampled_ms - outer_limit_report_log_ms_ >= OUTER_LIMIT_REPORT_LOG_INTERVAL_MS) {
            outer_limit_report_log_ms_ = snapshot.sampled_ms;
            log_outer_limit_position   = true;
        }
    }
    snapshot_        = snapshot;
    config_snapshot_ = config;
    osal_critical_exit(&lock_);
    if (log_outer_limit_position) {
        APP_LOGI(
            TAG, "Outer limit live report: position_mm=%.3f target_mm=%.3f", (double)snapshot.position_mm,
            (double)snapshot.target_mm);
    }
}

/* 在通信任务内记录当前周期终态；普通定位与随动共用，失败后同周期请求不再执行。 */
static void prv_record_motion_failure(od2_m0603_motion_failure_t failure)
{
    osal_critical_enter(&lock_);
    const uint32_t cycle_id = snapshot_.motion_cycle_id;
    const bool     changed  = snapshot_.motion_failure == OD2_M0603_MOTION_OK;
    if (changed) {
        snapshot_.motion_failure = failure;
    }
    osal_critical_exit(&lock_);
    if (changed) {
        APP_LOGW(TAG, "Motion failed cycle=%lu reason=%u", (unsigned long)cycle_id, (unsigned)failure);
    }
}

/* 清空母线遇阻样本计数，供新命令、停止和条件失效时复用。 */
static void reset_bus_stall_tracking(void)
{
    bus_stall_sample_count_ = 0U;
    bus_stall_sequence_     = 0U;
}

/**
 * @brief 用连续新鲜母线电流样本判断运动受阻，外伸和收回方向共用。
 *
 * @retval true 本样本确认母线超阈值，且连续样本数满足要求。
 * @note 母线只反映阻力大小，不参与方向判断；速度变化不作为本判据前提条件。
 */
static bool detect_bus_stall(void)
{
    od2_m0603_snapshot_t snapshot;
    uint16_t             threshold_raw;
    osal_critical_enter(&lock_);
    snapshot      = snapshot_;
    threshold_raw = config_snapshot_.speed_loop_stall_bus_current_raw;
    osal_critical_exit(&lock_);
    if (threshold_raw == 0U) {
        reset_bus_stall_tracking();
        return false;
    }
    if (!snapshot.speed_loop_active || !snapshot.moving || !snapshot.origin_valid || snapshot.homing_active ||
        snapshot.fault || snapshot.outer_limit_reached || !snapshot.bus_current_valid || snapshot.position_mm < 0.0F ||
        fabsf(snapshot.target_mm - snapshot.position_mm) <= 0.5F) {
        reset_bus_stall_tracking();
        return false;
    }
    if (snapshot.bus_current_sequence == bus_stall_sequence_) {
        return false;
    }
    /* 只对新到达的母线反馈样本计数，重复状态帧不能重复累计。 */
    bus_stall_sequence_ = snapshot.bus_current_sequence;
    const int32_t magnitude =
        snapshot.bus_current_raw < 0 ? -(int32_t)snapshot.bus_current_raw : (int32_t)snapshot.bus_current_raw;
    if (magnitude < (int32_t)threshold_raw) {
        bus_stall_sample_count_ = 0U;
        return false;
    }
    if (bus_stall_sample_count_ < UINT8_MAX) {
        ++bus_stall_sample_count_;
    }
    if (bus_stall_sample_count_ < BUS_STALL_CONFIRM_SAMPLES) {
        return false;
    }
    bus_stall_sample_count_ = 0U;
    APP_LOGW(
        TAG,
        "Bus stall detected: bus_raw=%d bus_ma=%.1f threshold_raw=%u iq_raw=%d "
        "position_mm=%.3f target_mm=%.3f speed_rpm=%.1f confirm_samples=%u",
        snapshot.bus_current_raw, raw_current_to_ma(snapshot.bus_current_raw), (unsigned int)threshold_raw,
        snapshot.iq_current_raw, (double)snapshot.position_mm, (double)snapshot.target_mm,
        (double)snapshot.velocity_rpm, (unsigned int)BUS_STALL_CONFIRM_SAMPLES);
    return true;
}

/* 外伸方向确认母线超限或电机堵转故障后立即停车并锁存结构上限。 */
static void update_outward_stall(uint32_t now_ms, bool bus_stall_detected)
{
    if (speed_recovery_requested_) {
        stall_tracking_ = false;
        return;
    }
    od2_m0603_snapshot_t snapshot;
    od2_m0603_config_t   config;
    osal_critical_enter(&lock_);
    snapshot = snapshot_;
    config   = config_snapshot_;
    osal_critical_exit(&lock_);
    const bool motor_stall = (snapshot.fault_code & 0x08U) != 0U;
    const bool target_near = fabsf(snapshot.target_mm - snapshot.position_mm) <= 1.0F;
    const bool outward     = snapshot.origin_valid && !snapshot.homing_active &&
                         (snapshot.speed_loop_active || motor_stall) && !target_near &&
                         snapshot.target_mm > snapshot.position_mm + 0.5F;
    if (!outward || (!bus_stall_detected && !motor_stall)) {
        stall_tracking_ = false;
        return;
    }
    /* 母线确认后立即停车；仅电机故障位时保留位置稳定确认，避免瞬时负载误判。 */
    if (!bus_stall_detected) {
        if (!stall_tracking_) {
            stall_tracking_     = true;
            stall_reference_mm_ = snapshot.position_mm;
            stall_started_ms_   = now_ms;
            return;
        }
        const bool position_stable =
            fabsf(snapshot.position_mm - stall_reference_mm_) <= (float)config.outward_stall_position_um / 1000.0F;
        if (!position_stable || now_ms - stall_started_ms_ < config.outward_stall_confirm_ms) {
            return;
        }
    }
    /* 母线触发时用母线停车原因，电机故障位仍保留外端极限原因。 */
    const drv_m0603b223_speed_loop_stop_reason_t stop_reason =
        bus_stall_detected ? DRV_M0603B223_SPEED_LOOP_STOP_BUS_CURRENT : DRV_M0603B223_SPEED_LOOP_STOP_OUTWARD_LIMIT;
    if (!drv_m0603b223_motor_speed_loop_stall_stop(stop_reason)) {
        APP_LOGE(
            TAG, "Outward stall stop rejected: iq_raw=%d iq_ma=%.1f total_raw=%d total_ma=%.1f",
            snapshot.iq_current_raw, raw_current_to_ma(snapshot.iq_current_raw), snapshot.bus_current_raw,
            raw_current_to_ma(snapshot.bus_current_raw));
        return;
    }
    prv_record_motion_failure(OD2_M0603_MOTION_OUTER_BLOCKED);
    stall_tracking_           = false;
    speed_recovery_requested_ = true;
    osal_critical_enter(&lock_);
    /* 仅锁存外伸限制，位置和目标保留真实值，后续由快照持续刷新。 */
    snapshot_.outer_limit_reached = true;
    snapshot_.fault               = false;
    osal_critical_exit(&lock_);
    APP_LOGW(
        TAG,
        "Outward stall classified as structural limit 230 mm: trigger=%s iq_raw=%d iq_ma=%.1f "
        "total_raw=%d total_ma=%.1f",
        bus_stall_detected ? "bus" : "motor_fault", snapshot.iq_current_raw, raw_current_to_ma(snapshot.iq_current_raw),
        snapshot.bus_current_raw, raw_current_to_ma(snapshot.bus_current_raw));
}

/* 检查速度环在非外伸场景是否仍有目标推进需求。 */
static bool speed_loop_motion_expected(const od2_m0603_snapshot_t *snapshot)
{
    if (snapshot == NULL || snapshot->fault || snapshot->outer_limit_reached) {
        return false;
    }
    if (snapshot->homing_active) {
        /* 只在真实寻位运动时跟踪原始位置，握手和限位停稳阶段不计入停滞。 */
        return snapshot->moving && !snapshot->limit_active;
    }
    if (!snapshot->origin_valid) {
        return false;
    }
    return snapshot->position_mm >= 0.0F && fabsf(snapshot->target_mm - snapshot->position_mm) > 0.5F;
}

/* 非外伸速度环确认母线遇阻后停车并切回电流环。 */
static void update_generic_speed_loop_stall(bool bus_stall_detected)
{
    if (speed_recovery_requested_ || !bus_stall_detected) {
        return;
    }
    od2_m0603_snapshot_t snapshot;
    osal_critical_enter(&lock_);
    snapshot = snapshot_;
    osal_critical_exit(&lock_);
    const bool outward_normal_motion =
        snapshot.origin_valid && !snapshot.homing_active && snapshot.target_mm > snapshot.position_mm + 0.5F;
    /* 母线触发只要求母线反馈新鲜，不再依赖 Iq 有效性。 */
    if (!snapshot.speed_loop_active || !snapshot.bus_current_valid || snapshot.fault || snapshot.homing_active ||
        snapshot.outer_limit_reached || outward_normal_motion || !speed_loop_motion_expected(&snapshot)) {
        return;
    }
    if (!drv_m0603b223_motor_speed_loop_stall_stop(DRV_M0603B223_SPEED_LOOP_STOP_BUS_CURRENT)) {
        APP_LOGE(
            TAG, "Speed-loop stall stop rejected: iq_raw=%d iq_ma=%.1f total_raw=%d total_ma=%.1f",
            snapshot.iq_current_raw, raw_current_to_ma(snapshot.iq_current_raw), snapshot.bus_current_raw,
            raw_current_to_ma(snapshot.bus_current_raw));
        return;
    }
    prv_record_motion_failure(OD2_M0603_MOTION_BLOCKED);
    speed_recovery_requested_ = true;
    APP_LOGW(
        TAG,
        "Speed-loop stall detected: trigger=bus iq_raw=%d iq_ma=%.1f iq_valid=%u "
        "total_raw=%d total_ma=%.1f bus_valid=%u position_mm=%.3f homing=%u",
        snapshot.iq_current_raw, raw_current_to_ma(snapshot.iq_current_raw), (unsigned int)snapshot.iq_current_valid,
        snapshot.bus_current_raw, raw_current_to_ma(snapshot.bus_current_raw), (unsigned int)snapshot.bus_current_valid,
        (double)snapshot.position_mm, (unsigned int)snapshot.homing_active);
}

/* 清理位置进度看门狗，供新目标、停止和模式变化复用。 */
static void reset_progress_tracking(void)
{
    progress_tracking_     = false;
    progress_seen_motion_  = false;
    progress_raw_tracking_ = false;
}

/* 在母线判据未触发时，用目标未推进超时兜底切回电流环。 */
static void update_speed_loop_progress_stall(uint32_t now_ms)
{
    od2_m0603_snapshot_t snapshot;
    osal_critical_enter(&lock_);
    snapshot = snapshot_;
    osal_critical_exit(&lock_);
    if (speed_recovery_requested_) {
        reset_progress_tracking();
        if (snapshot.current_loop_active || !snapshot.speed_loop_active) {
            speed_recovery_requested_ = false;
        }
        return;
    }
    /* 回零尚无逻辑坐标，必须跳过普通目标容差并走后面的原始编码器分支。 */
    if (!snapshot.homing_active && fabsf(snapshot.target_mm - snapshot.position_mm) <= 1.0F) {
        reset_progress_tracking();
        return;
    }
    if (!snapshot.speed_loop_active || !speed_loop_motion_expected(&snapshot)) {
        reset_progress_tracking();
        return;
    }
    const bool use_raw_position = snapshot.homing_active;
    if (use_raw_position && !snapshot.raw_position_valid) {
        reset_progress_tracking();
        return;
    }
    if (progress_tracking_ && progress_raw_tracking_ != use_raw_position) {
        reset_progress_tracking();
    }
    if (!progress_tracking_) {
        progress_tracking_     = true;
        progress_seen_motion_  = false;
        progress_raw_tracking_ = use_raw_position;
        if (use_raw_position) {
            progress_reference_ticks_ = snapshot.raw_position_ticks;
            APP_LOGD(TAG, "Homing progress tracking started: raw_ticks=%lld", (long long)snapshot.raw_position_ticks);
        } else {
            progress_reference_mm_ = snapshot.position_mm;
        }
        progress_since_ms_ = now_ms;
        return;
    }
    /* 最低 0.1 rpm 时推进 0.05 mm 约需 263 ms；随动减速 700 ms 覆盖两倍推进时间与余量。 */
    const float remaining_mm = fabsf(snapshot.target_mm - snapshot.position_mm);
    const float decel_margin_mm =
        motion_deceleration_um_ > 0U ? (float)motion_deceleration_um_ / 1000.0F : (float)PROGRESS_STALL_DECEL_MARGIN_MM;
    const bool  near_target = !use_raw_position && motion_deceleration_um_ == 0U && remaining_mm <= decel_margin_mm;
    const float progress_threshold_mm =
        (near_target && progress_seen_motion_) ? near_target_progress_threshold_mm_ : progress_motion_threshold_mm_;
    bool position_advanced = false;
    if (use_raw_position) {
        int64_t movement = snapshot.raw_position_ticks - progress_reference_ticks_;
        if (movement < 0) {
            movement = -movement;
        }
        position_advanced = movement >= PROGRESS_MOTION_MIN_TICKS;
        if (position_advanced) {
            progress_reference_ticks_ = snapshot.raw_position_ticks;
        }
    } else {
        position_advanced = fabsf(snapshot.position_mm - progress_reference_mm_) > progress_threshold_mm;
        if (position_advanced) {
            progress_reference_mm_ = snapshot.position_mm;
        }
    }
    if (position_advanced) {
        progress_since_ms_    = now_ms;
        progress_seen_motion_ = true;
    }
    /* 普通定位近目标缩短确认窗口；随动减速窗口仍需保持 700 ms。 */
    uint32_t confirm_ms;
    if (motion_deceleration_um_ > 0U) {
        confirm_ms = FOLLOW_PROGRESS_STALL_CONFIRM_MS;
    } else if (near_target) {
        confirm_ms = progress_seen_motion_ ? NEAR_TARGET_PROGRESS_STALL_CONFIRM_MS : PROGRESS_STALL_START_GRACE_MS;
    } else {
        confirm_ms = progress_seen_motion_ ? PROGRESS_STALL_CONFIRM_MS : PROGRESS_STALL_START_GRACE_MS;
    }
    if (now_ms - progress_since_ms_ < confirm_ms) {
        return;
    }
    if (!drv_m0603b223_motor_speed_loop_stall_stop(DRV_M0603B223_SPEED_LOOP_STOP_PROGRESS)) {
        progress_since_ms_ = now_ms;
        return;
    }
    const bool outward_stall = !snapshot.homing_active && snapshot.target_mm > snapshot.position_mm;
    /* 进度停滞只按受阻失败上报，不锁存外端结构极限，避免低速近目标误报 0x1003。 */
    prv_record_motion_failure(OD2_M0603_MOTION_BLOCKED);
    APP_LOGW(
        TAG, "Progress stall classified as blocked: cycle=%lu outward=%u near_target=%u",
        (unsigned long)snapshot.motion_cycle_id, (unsigned int)outward_stall, (unsigned int)near_target);
    reset_progress_tracking();
    speed_recovery_requested_ = true;
    APP_LOGW(
        TAG,
        "Speed-loop progress stall: target_mm=%.3f position_mm=%.3f "
        "raw_ticks=%lld velocity_rpm=%.1f bus_raw=%d bus_valid=%u outward=%u homing=%u "
        "near_target=%u",
        (double)snapshot.target_mm, (double)snapshot.position_mm, (long long)snapshot.raw_position_ticks,
        (double)snapshot.velocity_rpm, snapshot.bus_current_raw, (unsigned int)snapshot.bus_current_valid,
        (unsigned int)outward_stall, (unsigned int)snapshot.homing_active, (unsigned int)near_target);
}

/* 整体受理一轮随动目标；外端锁存按真实驱动位置判断方向。 */
static void prv_execute_motion(const od2_m0603_motion_request_t *request)
{
    osal_critical_enter(&lock_);
    const bool same_cycle_failed =
        snapshot_.motion_cycle_id == request->cycle_id && snapshot_.motion_failure != OD2_M0603_MOTION_OK;
    const bool outer_limit = snapshot_.outer_limit_reached;
    if (!same_cycle_failed) {
        snapshot_.motion_cycle_id = request->cycle_id;
        snapshot_.motion_failure  = OD2_M0603_MOTION_OK;
    }
    osal_critical_exit(&lock_);
    if (same_cycle_failed) {
        return;
    }
    drv_m0603b223_telemetry_t telemetry = { 0 };
    if (!drv_m0603b223_motor_get_telemetry(&telemetry)) {
        prv_record_motion_failure(OD2_M0603_MOTION_REJECTED);
        return;
    }
    const drv_m0603b223_motion_request_t motion = {
        .target_um          = request->target_um,
        .deceleration_um    = request->deceleration_um,
        .settle_ms          = request->settle_ms,
        .seek_retract_limit = request->seek_retract_limit,
    };
    if (!drv_m0603b223_motor_set_motion(&motion)) {
        prv_record_motion_failure(OD2_M0603_MOTION_REJECTED);
        return;
    }
    osal_critical_enter(&lock_);
    /* 新随动周期受理后解除外端锁存，遇阻只终止上一周期。 */
    snapshot_.outer_limit_reached = false;
    osal_critical_exit(&lock_);
    if (outer_limit) {
        APP_LOGI(TAG, "Outer limit cleared by follow target: target_um=%ld", (long)request->target_um);
    }
    last_command_target_mm_ = (float)request->target_um / 1000.0F;
    motion_deceleration_um_ = request->deceleration_um;
    /* 连续随动目标刷新很密集，不能在这里清空母线计数，否则永远无法累计确认。 */
    if (!progress_tracking_) {
        progress_tracking_     = true;
        progress_seen_motion_  = false;
        progress_raw_tracking_ = false;
        progress_reference_mm_ = (float)telemetry.position_um / 1000.0F;
        progress_since_ms_     = (uint32_t)(osal_now_us() / 1000);
    }
    speed_recovery_requested_ = false;
    APP_LOGD(
        TAG, "Follow motion accepted cycle=%lu target_um=%ld", (unsigned long)request->cycle_id,
        (long)request->target_um);
}

/* 在通信任务中执行一条最新值命令。 */
/** @brief P7 只复制满足原静止和参数确认条件的完整配置；慢池写 NVS。 */
static bool queue_config_save(bool automatic)
{
    od2_m0603_config_t snapshot;
    if (!drv_m0603b223_motor_save_snapshot(&snapshot))
        return false;
    osal_critical_enter(&lock_);
    const bool allowed = !config_store_gate_ && mailbox_.normal.type == LINK_COMMAND_NONE &&
                         mailbox_.urgent.type == LINK_COMMAND_NONE && !mailbox_.stop_active;
    if (allowed)
        config_store_gate_ = true;
    osal_critical_exit(&lock_);
    if (!allowed)
        return false;
    if (!m0603_config_jobs_submit(&snapshot)) {
        osal_critical_enter(&lock_);
        config_store_gate_ = false;
        osal_critical_exit(&lock_);
        return false;
    }
    config_save_auto_ = automatic;
    return true;
}

/** @brief 每拍消费实际写入结果；自动持久化失败限频再申请最新安全快照。 */
static void service_config_save(uint32_t now_ms)
{
    od2_status_t result;
    if (m0603_config_jobs_take(&result)) {
        osal_critical_enter(&lock_);
        config_store_gate_ = false;
        osal_critical_exit(&lock_);
        if (result == OD2_OK) {
            APP_LOGI(TAG, "Motor config saved to NVS");
        } else {
            APP_LOGW(TAG, "Motor config save failed: %s", od2_status_name(result));
            if (config_save_auto_) {
                config_save_pending_  = true;
                config_save_retry_ms_ = now_ms + 1000U;
            }
        }
        config_save_auto_ = false;
    }
    if (config_save_pending_ && (int32_t)(now_ms - config_save_retry_ms_) >= 0 && queue_config_save(true))
        config_save_pending_ = false;
}

static void execute_command(const link_command_t *command)
{
    if (command == NULL || command->type == LINK_COMMAND_NONE) {
        return;
    }
    switch (command->type) {
    case LINK_COMMAND_MOTION:
        prv_execute_motion(&command->motion);
        break;
    case LINK_COMMAND_TARGET: {
        float target_mm = command->value;
        if (target_mm > OD2_TRAY_COMMAND_MAX_MM) {
            target_mm = OD2_TRAY_COMMAND_MAX_MM;
        }
        bool  outer_limit         = false;
        float current_position_mm = 0.0F;
        osal_critical_enter(&lock_);
        outer_limit         = snapshot_.outer_limit_reached;
        current_position_mm = snapshot_.position_mm;
        osal_critical_exit(&lock_);
        /* 新位置命令允许任意方向，驱动受理后解除外端锁存并重新控制。 */
        if (drv_m0603b223_motor_set_target((int32_t)(target_mm * 1000.0F))) {
            osal_critical_enter(&lock_);
            snapshot_.outer_limit_reached = false;
            snapshot_.motion_cycle_id     = 0U;
            snapshot_.motion_failure      = OD2_M0603_MOTION_OK;
            osal_critical_exit(&lock_);
            if (outer_limit) {
                APP_LOGI(
                    TAG, "Outer limit cleared by position target: target_mm=%.3f position_mm=%.3f", (double)target_mm,
                    (double)current_position_mm);
            }
            last_command_target_mm_ = target_mm;
            motion_deceleration_um_ = 0U;
            stall_tracking_         = false;
            const uint32_t now_ms   = (uint32_t)(osal_now_us() / 1000);
            if (!progress_tracking_) {
                progress_tracking_     = true;
                progress_seen_motion_  = false;
                progress_raw_tracking_ = false;
                progress_reference_mm_ = current_position_mm;
                progress_since_ms_     = now_ms;
            }
            speed_recovery_requested_ = false;
        } else {
            osal_critical_enter(&lock_);
            snapshot_.motion_cycle_id = 0U;
            snapshot_.motion_failure  = OD2_M0603_MOTION_REJECTED;
            osal_critical_exit(&lock_);
        }
        break;
    }
    case LINK_COMMAND_SPEED:
        (void)drv_m0603b223_motor_set_speed_limit_rpm((uint16_t)command->value);
        break;
    case LINK_COMMAND_HOME:
        /* 显式回零建立独立运动身份，不能继承随动失败。 */
        motion_deceleration_um_ = 0U;
        osal_critical_enter(&lock_);
        snapshot_.outer_limit_reached = false;
        snapshot_.motion_cycle_id     = 0U;
        snapshot_.motion_failure      = OD2_M0603_MOTION_OK;
        osal_critical_exit(&lock_);
        stall_tracking_ = false;
        reset_bus_stall_tracking();
        reset_progress_tracking();
        speed_recovery_requested_ = false;
        if (!drv_m0603b223_motor_start_homing())
            prv_record_motion_failure(OD2_M0603_MOTION_REJECTED);
        break;
    case LINK_COMMAND_STOP:
        osal_critical_enter(&lock_);
        last_command_target_mm_ = snapshot_.position_mm;
        osal_critical_exit(&lock_);
        reset_progress_tracking();
        reset_bus_stall_tracking();
        speed_recovery_requested_ = false;
        stall_tracking_           = false;
        (void)drv_m0603b223_motor_stop();
        break;
    case LINK_COMMAND_EMERGENCY_STOP:
        osal_critical_enter(&lock_);
        last_command_target_mm_ = snapshot_.position_mm;
        osal_critical_exit(&lock_);
        reset_progress_tracking();
        reset_bus_stall_tracking();
        speed_recovery_requested_ = false;
        stall_tracking_           = false;
        (void)drv_m0603b223_motor_stop();
        break;
    case LINK_COMMAND_CLEAR_FAULT:
        if (!drv_m0603b223_motor_clear_fault()) {
            APP_LOGW(TAG, "Motor fault clear rejected");
        }
        break;
    case LINK_COMMAND_SPEED_PI_SET:
        if (!drv_m0603b223_motor_set_speed_pi(command->index, command->flag, command->unsigned_value)) {
            APP_LOGW(TAG, "Speed PI write rejected");
        }
        break;
    case LINK_COMMAND_SPEED_PI_RESET:
        if (!drv_m0603b223_motor_reset_speed_pi()) {
            APP_LOGW(TAG, "Speed PI reset rejected");
        }
        break;
    case LINK_COMMAND_CONFIG_SET:
        if (!drv_m0603b223_motor_set_config_param((od2_m0603_config_param_t)command->index, command->signed_value)) {
            APP_LOGW(TAG, "Motor config set rejected: param=%u", (unsigned int)command->index);
        } else if (command->flag) {
            config_save_retry_ms_ = (uint32_t)(osal_now_us() / 1000);
            config_save_pending_  = true;
        }
        break;
    case LINK_COMMAND_CONFIG_RESET:
        if (!drv_m0603b223_motor_reset_config()) {
            APP_LOGW(TAG, "Motor config reset rejected");
        }
        break;
    case LINK_COMMAND_CONFIG_SAVE:
        if (!queue_config_save(false)) {
            APP_LOGW(TAG, "Motor config save rejected");
        }
        break;
    default:
        break;
    }
}

/** @brief 一次通信推进：领取邮箱、轮询电机、发布快照及更新保护；不调度线程。 */
bool od2_m0603_link_step(void)
{
    if (!started_)
        return false;
    /* 命令领取在线性化锁内进行；同一轮先停后轮询，不执行后续普通命令。 */
    osal_critical_enter(&lock_);
    const link_command_t command              = m0603_link_mailbox_take(&mailbox_, false);
    const bool           status_query_pending = status_query_pending_;
    status_query_pending_                     = false;
    osal_critical_exit(&lock_);

    execute_command(&command);
    /* 普通命令处理期间到达的 STOP 必须在本轮 UART poll 前再次检查。 */
    osal_critical_enter(&lock_);
    const link_command_t stop = m0603_link_mailbox_take(&mailbox_, true);
    osal_critical_exit(&lock_);
    execute_command(&stop);
    if (status_query_pending) {
        (void)drv_m0603b223_motor_query_status();
    }
    drv_m0603b223_motor_poll();
    update_snapshot();
    osal_critical_enter(&lock_);
    m0603_link_mailbox_finish_stop(&mailbox_);
    osal_critical_exit(&lock_);
    const uint32_t now_ms = (uint32_t)(osal_now_us() / 1000);
    service_config_save(now_ms);
    /* 遇阻只由母线电流判据、位置进度看门狗和电机故障位负责。 */
    const bool bus_stall = detect_bus_stall();
    update_outward_stall(now_ms, bus_stall);
    update_generic_speed_loop_stall(bus_stall);
    update_speed_loop_progress_stall(now_ms);
    return true;
}

/** @brief 只确认邮箱准入，满载或停止屏障显式拒绝；不宣称设备已经执行。 */
static od2_status_t submit_command(const link_command_t *command, bool urgent)
{
    if (command == NULL)
        return OD2_ERR_INVALID_ARG;
    osal_critical_enter(&lock_);
    const od2_status_t result =
        started_ ? (!urgent && config_store_gate_ ? OD2_ERR_NOT_FINISHED
                                                  : m0603_link_mailbox_submit(&mailbox_, command, urgent))
                 : OD2_ERR_INVALID_STATE;
    osal_critical_exit(&lock_);
    if (result == OD2_OK)
        wake_();
    return result;
}

od2_status_t od2_m0603_link_prepare(void (*wake)(void))
{
    if (!wake || (wake_ && wake_ != wake))
        return OD2_ERR_INVALID_ARG;
    if (!wake_)
        wake_ = wake;
    if (started_) {
        return OD2_OK;
    }
    if (!drv_m0603b223_motor_init()) {
        return OD2_FAIL;
    }
    config_save_pending_  = false;
    config_save_auto_     = false;
    config_save_retry_ms_ = (uint32_t)(osal_now_us() / 1000);
    started_              = true;
    /* 每次启动从空查询标志开始，初始化失败时不留下待处理请求。 */
    osal_critical_enter(&lock_);
    status_query_pending_ = false;
    mailbox_              = (m0603_link_mailbox_t){ 0 };
    config_store_gate_    = false;
    snapshot_             = (od2_m0603_snapshot_t){ .position_mm = -1.0F };
    osal_critical_exit(&lock_);
    reset_progress_tracking();
    reset_bus_stall_tracking();
    speed_recovery_requested_ = false;
    stall_tracking_           = false;
    last_command_target_mm_   = 0.0F;
    motion_deceleration_um_   = 0U;
    APP_LOGI(TAG, "Motion mailbox reset on start");
    return OD2_OK;
}

void od2_m0603_link_request_stop(void)
{
    if (!started_) {
        return;
    }
    started_ = false;
    wake_();
}

void od2_m0603_link_release(void)
{
    /* 通信任务已退出，丢弃尚未发送的查询，避免下次启动误发。 */
    osal_critical_enter(&lock_);
    status_query_pending_     = false;
    mailbox_                  = (m0603_link_mailbox_t){ 0 };
    config_store_gate_        = false;
    snapshot_.motion_cycle_id = 0U;
    snapshot_.motion_failure  = OD2_M0603_MOTION_OK;
    osal_critical_exit(&lock_);
    reset_bus_stall_tracking();
    APP_LOGI(TAG, "Motion mailbox cleared on stop");
    config_save_pending_ = false;
    config_save_auto_    = false;
    drv_m0603b223_motor_deinit();
}

od2_status_t od2_m0603_link_set_target_mm(float target_mm)
{
    const link_command_t command = { .type = LINK_COMMAND_TARGET, .value = target_mm };
    return submit_command(&command, false);
}

/* 随动位置与曲线只写一次邮箱，不借助全局速度配置实现减速。 */
od2_status_t od2_m0603_link_set_motion(const od2_m0603_motion_request_t *request)
{
    if (request == NULL || request->cycle_id == 0U || request->target_um < 0 ||
        request->target_um > (int32_t)(OD2_TRAY_COMMAND_MAX_MM * 1000.0F) || request->settle_ms == 0U) {
        APP_LOGW(TAG, "Follow mailbox request rejected: invalid profile");
        return OD2_ERR_INVALID_ARG;
    }
    const link_command_t command = { .type = LINK_COMMAND_MOTION, .motion = *request };
    return submit_command(&command, false);
}

od2_status_t od2_m0603_link_set_speed_rpm(uint16_t speed_rpm)
{
    const link_command_t command = { .type = LINK_COMMAND_SPEED, .value = (float)speed_rpm };
    return submit_command(&command, false);
}

od2_status_t od2_m0603_link_set_acceleration_ms_per_rpm(uint8_t acceleration_ms_per_rpm)
{
    const link_command_t command = {
        .type         = LINK_COMMAND_CONFIG_SET,
        .signed_value = acceleration_ms_per_rpm,
        .index        = (uint8_t)OD2_M0603_PARAM_ACCELERATION,
        .flag         = true,
    };
    return submit_command(&command, false);
}

od2_status_t od2_m0603_link_set_speed_loop_stall_bus_current_raw(uint16_t current_raw)
{
    const link_command_t command = {
        .type         = LINK_COMMAND_CONFIG_SET,
        .signed_value = current_raw,
        /* 遇阻阈值统一写母线电流参数，Iq 阈值仅保留历史配置兼容。 */
        .index = (uint8_t)OD2_M0603_PARAM_SPEED_LOOP_STALL_BUS_CURRENT_RAW,
        .flag  = true,
    };
    return submit_command(&command, false);
}

od2_status_t od2_m0603_link_home(void)
{
    const link_command_t command = { .type = LINK_COMMAND_HOME };
    return submit_command(&command, false);
}

od2_status_t od2_m0603_link_stop_motion(void)
{
    const link_command_t command = { .type = LINK_COMMAND_STOP };
    return submit_command(&command, true);
}

od2_status_t od2_m0603_link_emergency_stop(void)
{
    const link_command_t command = { .type = LINK_COMMAND_EMERGENCY_STOP };
    return submit_command(&command, true);
}

od2_status_t od2_m0603_link_clear_fault(void)
{
    const link_command_t command = { .type = LINK_COMMAND_CLEAR_FAULT };
    return submit_command(&command, false);
}

/* 仅提交独立查询标志，UART 队列仍只由通信任务访问。 */
od2_status_t od2_m0603_link_query_status(void)
{
    if (!started_) {
        APP_LOGW(TAG, "Motor status query rejected: link is not started");
        return OD2_ERR_INVALID_STATE;
    }
    osal_critical_enter(&lock_);
    status_query_pending_ = true;
    osal_critical_exit(&lock_);
    wake_();
    APP_LOGI(TAG, "Motor status query submitted: command=0x%02X", 0x75U);
    return OD2_OK;
}

bool od2_m0603_link_get_snapshot(od2_m0603_snapshot_t *snapshot)
{
    if (snapshot == NULL || !started_) {
        return false;
    }
    osal_critical_enter(&lock_);
    *snapshot = snapshot_;
    osal_critical_exit(&lock_);
    return true;
}

bool od2_m0603_link_set_uart_log_enabled(bool enabled)
{
    return drv_m0603b223_motor_set_uart_log_enabled(enabled);
}

bool od2_m0603_link_get_uart_log_enabled(void)
{
    return drv_m0603b223_motor_get_uart_log_enabled();
}

od2_status_t od2_m0603_link_set_speed_pi(uint8_t segment, bool integral, uint32_t value)
{
    const link_command_t command = {
        .type           = LINK_COMMAND_SPEED_PI_SET,
        .unsigned_value = value,
        .index          = segment,
        .flag           = integral,
    };
    return submit_command(&command, false);
}

od2_status_t od2_m0603_link_reset_speed_pi(void)
{
    const link_command_t command = { .type = LINK_COMMAND_SPEED_PI_RESET };
    return submit_command(&command, false);
}

od2_status_t od2_m0603_link_set_config_param(od2_m0603_config_param_t param, int32_t value)
{
    const link_command_t command = {
        .type         = LINK_COMMAND_CONFIG_SET,
        .signed_value = value,
        .index        = (uint8_t)param,
    };
    return submit_command(&command, false);
}

od2_status_t od2_m0603_link_reset_config(void)
{
    const link_command_t command = { .type = LINK_COMMAND_CONFIG_RESET };
    return submit_command(&command, false);
}

od2_status_t od2_m0603_link_save_config(void)
{
    const link_command_t command = { .type = LINK_COMMAND_CONFIG_SAVE };
    return submit_command(&command, false);
}

bool od2_m0603_link_get_config(od2_m0603_config_t *config)
{
    if (config == NULL || !started_) {
        return false;
    }
    osal_critical_enter(&lock_);
    *config = config_snapshot_;
    osal_critical_exit(&lock_);
    return true;
}

bool od2_m0603_link_store_start(void (*wake)(void))
{
    return m0603_config_jobs_start(wake);
}

void od2_m0603_link_store_stop(void)
{
    m0603_config_jobs_stop();
}

void od2_m0603_link_store_step(uint32_t now_ms)
{
    m0603_config_jobs_step(now_ms);
}
