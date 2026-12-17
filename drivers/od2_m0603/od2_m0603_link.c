/**
 * @file od2_m0603_link.c
 * @brief 用独立任务串行访问旧 M0603B223 驱动并维护高频遥测快照。
 */
#include "od2_m0603_link.h"

#include <math.h>
#include <stddef.h>

#include "app_log.h"
#include "drv_m0603b223_motor.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "od2_board.h"

enum {
    LINK_TASK_STACK_BYTES = 4096U,
    LINK_TASK_PRIORITY = 7U,
    LINK_POLL_MS = 10U,
};

enum {
    /* Iq 突变窗口样本数约等于 30 ms 控制反馈；连续命中两次才确认撞停。 */
    IQ_JUMP_WINDOW_SAMPLES = 3U,
    IQ_JUMP_CONFIRM_HITS = 2U,
    /* 慢速顶住时电流爬升，连续 3 个新鲜样本超阈值后才做速度确认。 */
    IQ_STALL_CONFIRM_SAMPLES = 3U,
    /* 近目标正常减速会降速，需连续更久且位置不推进才确认外伸遇阻。 */
    IQ_STALL_NEAR_TARGET_CONFIRM_SAMPLES = 10U,
    /* 绝对电流判据要求速度确实被拖低：下降至少 8 rpm，或已低于 5 rpm。 */
    IQ_STALL_SPEED_DROP_RPM = 8,
    IQ_STALL_SPEED_NEAR_ZERO_RPM = 5,
    /* 普通定位最后 20 mm 进入减速区，仍需确认位置是否真的停滞。 */
    IQ_STALL_DECEL_MARGIN_MM = 20,
    PROGRESS_STALL_CONFIRM_MS = 120U,
    PROGRESS_STALL_START_GRACE_MS = 200U,
    /* 普通定位近目标仍要触发看门狗，缩短确认时间避免持续外顶。 */
    NEAR_TARGET_PROGRESS_STALL_CONFIRM_MS = 300U,
    FOLLOW_PROGRESS_STALL_CONFIRM_MS = 700U,
    PROGRESS_MOTION_MIN_TICKS = 16,
    /* 外端锁存期间位置上报日志限频间隔，避免手动推拉时刷屏。 */
    OUTER_LIMIT_REPORT_LOG_INTERVAL_MS = 1000U,
};

typedef enum link_command_type {
    LINK_COMMAND_NONE = 0,
    LINK_COMMAND_TARGET,
    LINK_COMMAND_MOTION,
    LINK_COMMAND_SPEED,
    LINK_COMMAND_HOME,
    LINK_COMMAND_STOP,
    LINK_COMMAND_EMERGENCY_STOP,
    LINK_COMMAND_CLEAR_FAULT,
    LINK_COMMAND_SPEED_PI_SET,
    LINK_COMMAND_SPEED_PI_RESET,
    LINK_COMMAND_CONFIG_SET,
    LINK_COMMAND_CONFIG_RESET,
    LINK_COMMAND_CONFIG_SAVE,
} link_command_type_t;

typedef struct link_command {
    link_command_type_t type;
    float value;
    uint32_t unsigned_value;
    int32_t signed_value;
    uint8_t index;
    bool flag;
    od2_m0603_motion_request_t motion; /**< 目标和减速曲线整体复制，生命周期属于邮箱。 */
} link_command_t;

static const char *TAG = "m0603_link";
static StaticTask_t s_task_control;
static StackType_t s_task_stack[LINK_TASK_STACK_BYTES / sizeof(StackType_t)];
static TaskHandle_t s_task;
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static link_command_t s_pending_command;
static link_command_t s_urgent_command;
static od2_m0603_snapshot_t s_snapshot;
static od2_m0603_config_t s_config_snapshot;
static bool s_started;
/* 主动查询独立于运动邮箱，仅由通信任务消费，访问时使用 s_lock。 */
static bool s_status_query_pending;
static float s_last_command_target_mm;
/* 仅随动减速阶段延长推进观察窗，避免最低 0.1 rpm 被误判停滞。 */
static uint32_t s_motion_deceleration_um;
static float s_stall_reference_mm;
static uint32_t s_stall_started_ms;
static bool s_stall_tracking;
/* Iq 突变窗口保存最近几个新鲜样本；用窗口跳变量识别撞击瞬间，而不是绝对电流。 */
static int16_t s_iq_jump_window_raw[IQ_JUMP_WINDOW_SAMPLES];
static uint8_t s_iq_jump_window_index;
static uint8_t s_iq_jump_window_count;
static uint8_t s_iq_jump_hit_count;
static uint32_t s_iq_jump_sequence;
/* 绝对电流判据的连续样本计数；慢速顶住时电流是爬升而不是突变。 */
static uint8_t s_iq_stall_sample_count;
static uint32_t s_iq_stall_sequence;
/* 连续超阈值窗口起点的速度，用于区分负载变大和真正被拖停。 */
static float s_iq_stall_speed_reference_rpm;
/* 连续超阈值窗口起点的位置，用于区分正常近目标减速与遇阻停滞。 */
static float s_iq_stall_position_reference_mm;
static bool s_progress_tracking;
static bool s_progress_seen_motion;
static bool s_progress_raw_tracking;
static bool s_speed_recovery_requested;
static float s_progress_reference_mm;
static int64_t s_progress_reference_ticks;
static uint32_t s_progress_since_ms;
static bool s_config_save_pending;
/* 记录外端锁存期间实时位置上报日志的上次时刻。 */
static uint32_t s_outer_limit_report_log_ms;

static const float s_progress_motion_threshold_mm = 0.05F;
/* 近目标位置推进需达到 0.5 mm 才重置停滞计时，防止微小爬行无限续命。 */
static const float s_near_target_progress_threshold_mm = 0.5F;

/* 按电机反馈的 4 A / 32767 满量程把原始电流转换为 mA。 */
static double raw_current_to_ma(int16_t current_raw)
{
    return (double)current_raw * 4000.0 / 32767.0;
}

/* 把驱动原始遥测转换为与具体电机无关的应用快照。 */
static void update_snapshot(void)
{
    drv_m0603b223_telemetry_t telemetry = { 0 };
    od2_m0603_config_t config = { 0 };
    if (!drv_m0603b223_motor_get_telemetry(&telemetry)) {
        return;
    }
    (void)drv_m0603b223_motor_get_config(&config);
    od2_m0603_snapshot_t snapshot = {
        .online = telemetry.online,
        .origin_valid = telemetry.origin_valid,
        .limit_active = telemetry.limit_active,
        .moving = telemetry.moving,
        .fault = telemetry.fault_code != 0U || telemetry.homing_failed || telemetry.fault_latched,
        .fault_latched = telemetry.fault_latched,
        .mode_failed = telemetry.mode_failed,
        .homing_failed = telemetry.homing_failed,
        .outer_limit_reached = false,
        .iq_current_valid = telemetry.iq_current_valid,
        .speed_loop_active = telemetry.speed_loop_active,
        .current_loop_active = telemetry.current_loop_active,
        .homing_active = telemetry.homing_active,
        .position_mm = telemetry.position_um >= 0 ? (float)telemetry.position_um / 1000.0F : -1.0F,
        .raw_position_ticks = telemetry.raw_position_ticks,
        .raw_position_valid = telemetry.raw_position_valid,
        .target_mm = s_last_command_target_mm,
        .velocity_rpm = (float)telemetry.speed_raw / 10.0F,
        .current_ma = telemetry.bus_current_ma,
        .iq_current_raw = telemetry.iq_current_raw,
        .bus_current_raw = telemetry.bus_current_raw,
        .speed_loop_stall_current_raw = config.speed_loop_stall_current_raw,
        .iq_current_sampled_ms = telemetry.iq_current_sampled_ms,
        .iq_current_sequence = telemetry.iq_current_sequence,
        .acceleration_ms_per_rpm = config.acceleration_ms_per_rpm,
        .fault_code = telemetry.fault_code,
        .homing_phase = telemetry.origin_valid ? 2U : 1U,
        .sampled_ms = (uint32_t)(esp_timer_get_time() / 1000),
    };
    portENTER_CRITICAL(&s_lock);
    const bool outer_limit = s_snapshot.outer_limit_reached;
    /* 周期失败持久保存，快照刷新和普通停车不能抹掉遇阻终态。 */
    snapshot.position_sampled_ms = telemetry.position_sampled_ms;
    snapshot.velocity_sampled_ms = telemetry.velocity_sampled_ms;
    snapshot.motion_cycle_id = s_snapshot.motion_cycle_id;
    snapshot.motion_failure = s_snapshot.motion_failure;
    bool log_outer_limit_position = false;
    if (outer_limit) {
        /* 外端锁存期间位置与目标保持真实值，供上位机实时刷新。 */
        snapshot.outer_limit_reached = true;
        snapshot.fault = false;
        /* 手动推拉使位置变化达到 1 mm 时按 1 s 限频记录，便于核对实时上报。 */
        if (fabsf(snapshot.position_mm - s_snapshot.position_mm) >= 1.0F &&
            snapshot.sampled_ms - s_outer_limit_report_log_ms >= OUTER_LIMIT_REPORT_LOG_INTERVAL_MS) {
            s_outer_limit_report_log_ms = snapshot.sampled_ms;
            log_outer_limit_position = true;
        }
    }
    s_snapshot = snapshot;
    s_config_snapshot = config;
    portEXIT_CRITICAL(&s_lock);
    if (log_outer_limit_position) {
        APP_LOGI(TAG, "Outer limit live report: position_mm=%.3f target_mm=%.3f",
                 (double)snapshot.position_mm, (double)snapshot.target_mm);
    }
}

/* 在通信任务内记录当前周期终态；失败后同周期请求不再执行。 */
static void prv_record_motion_failure(od2_m0603_motion_failure_t failure)
{
    portENTER_CRITICAL(&s_lock);
    const uint32_t cycle_id = s_snapshot.motion_cycle_id;
    const bool changed = cycle_id != 0U && s_snapshot.motion_failure == OD2_M0603_MOTION_OK;
    if (changed) {
        s_snapshot.motion_failure = failure;
    }
    portEXIT_CRITICAL(&s_lock);
    if (changed) {
        APP_LOGW(TAG, "Follow motion failed cycle=%lu reason=%u", (unsigned long)cycle_id, (unsigned)failure);
    }
}

/* 清空 Iq 突变窗口；新目标、停车、回零和判定条件失效时复用。 */
static void reset_iq_jump_tracking(void)
{
    s_iq_jump_window_index = 0U;
    s_iq_jump_window_count = 0U;
    s_iq_jump_hit_count    = 0U;
    s_iq_jump_sequence     = 0U;
}

/* 清空绝对电流连续样本计数；与突变窗口一起在新命令和条件失效时复用。 */
static void reset_iq_absolute_tracking(void)
{
    s_iq_stall_sample_count        = 0U;
    s_iq_stall_sequence            = 0U;
    s_iq_stall_speed_reference_rpm = 0.0F;
    s_iq_stall_position_reference_mm = 0.0F;
}

/* 同时清空突变窗口和绝对电流计数。 */
static void reset_iq_stall_tracking(void)
{
    reset_iq_jump_tracking();
    reset_iq_absolute_tracking();
}

/* 突变和绝对电流判定共用门禁：只有速度环真实运动且反馈新鲜时才累计样本。 */
static bool iq_stall_sample_ready(const od2_m0603_snapshot_t *snapshot)
{
    return snapshot->speed_loop_active && snapshot->moving && !snapshot->homing_active &&
           !snapshot->fault && !snapshot->outer_limit_reached && snapshot->iq_current_valid &&
           snapshot->position_mm >= 0.0F;
}

/**
 * @brief 用相邻新鲜 Iq 样本的窗口跳变量判断是否发生瞬时撞停。
 *
 * @retval true 本样本确认突变量达到阈值，且连续命中次数满足要求。
 * @note 仅由通信任务调用；判定条件失效或收到新命令时清空窗口。
 */
static bool detect_iq_jump(void)
{
    od2_m0603_snapshot_t snapshot;
    uint16_t             threshold_raw;
    portENTER_CRITICAL(&s_lock);
    snapshot      = s_snapshot;
    threshold_raw = s_config_snapshot.speed_loop_stall_current_raw;
    portEXIT_CRITICAL(&s_lock);
    if (threshold_raw == 0U) {
        reset_iq_jump_tracking();
        return false;
    }
    if (!iq_stall_sample_ready(&snapshot)) {
        reset_iq_jump_tracking();
        return false;
    }
    if (snapshot.iq_current_sequence == s_iq_jump_sequence) {
        return false;
    }
    s_iq_jump_sequence = snapshot.iq_current_sequence;
    if (s_iq_jump_window_count < IQ_JUMP_WINDOW_SAMPLES) {
        s_iq_jump_window_raw[s_iq_jump_window_index] = snapshot.iq_current_raw;
        s_iq_jump_window_index = (uint8_t)((s_iq_jump_window_index + 1U) % IQ_JUMP_WINDOW_SAMPLES);
        ++s_iq_jump_window_count;
        return false;
    }
    const int16_t previous_raw   = s_iq_jump_window_raw[s_iq_jump_window_index];
    const int32_t jump_raw       = (int32_t)snapshot.iq_current_raw - (int32_t)previous_raw;
    const int32_t jump_magnitude = jump_raw < 0 ? -jump_raw : jump_raw;
    const int32_t previous_magnitude = previous_raw < 0 ? -(int32_t)previous_raw : previous_raw;
    const int32_t current_magnitude =
        snapshot.iq_current_raw < 0 ? -(int32_t)snapshot.iq_current_raw : snapshot.iq_current_raw;
    /* 用新样本覆盖最老样本，使每次比较都保持固定窗口宽度。 */
    s_iq_jump_window_raw[s_iq_jump_window_index] = snapshot.iq_current_raw;
    s_iq_jump_window_index = (uint8_t)((s_iq_jump_window_index + 1U) % IQ_JUMP_WINDOW_SAMPLES);
    /* 只认电流幅值突增；停车减速和释放负载造成的电流回落不能当成撞停。 */
    if (current_magnitude <= previous_magnitude || jump_magnitude < (int32_t)threshold_raw) {
        s_iq_jump_hit_count = 0U;
        return false;
    }
    if (s_iq_jump_hit_count < UINT8_MAX) {
        ++s_iq_jump_hit_count;
    }
    if (s_iq_jump_hit_count < IQ_JUMP_CONFIRM_HITS) {
        return false;
    }
    APP_LOGW(TAG, "Iq jump detected: prev_raw=%d now_raw=%d jump_raw=%ld threshold_raw=%u",
             previous_raw, snapshot.iq_current_raw, (long)jump_magnitude, (unsigned int)threshold_raw);
    reset_iq_jump_tracking();
    return true;
}

/**
 * @brief 用连续新鲜 Iq 样本的绝对幅值判断慢速顶住造成的堵转。
 *
 * @retval true 连续新鲜样本达到绝对阈值，近目标还需确认位置停滞。
 * @note 人手或障碍缓慢顶住时电流是爬升，突变判据可能漏检；近目标正常减速需排除。
 */
static bool detect_iq_absolute_stall(void)
{
    od2_m0603_snapshot_t snapshot;
    uint16_t             threshold_raw;
    uint16_t             position_limit_um;
    portENTER_CRITICAL(&s_lock);
    snapshot          = s_snapshot;
    threshold_raw     = s_config_snapshot.speed_loop_stall_current_raw;
    position_limit_um = s_config_snapshot.outward_stall_position_um;
    portEXIT_CRITICAL(&s_lock);
    if (threshold_raw == 0U) {
        reset_iq_absolute_tracking();
        return false;
    }
    if (!iq_stall_sample_ready(&snapshot)) {
        reset_iq_absolute_tracking();
        return false;
    }
    /* 绝对电流判据只用于外伸方向；内收加速电流本身可能超过阈值，不能据此停车。 */
    if (snapshot.target_mm <= snapshot.position_mm + 0.5F) {
        reset_iq_absolute_tracking();
        return false;
    }
    /* 随动减速窗口仍豁免；普通定位近目标改用更严格的位置停滞确认。 */
    const float remaining_mm = snapshot.target_mm - snapshot.position_mm;
    const float decel_margin_mm = s_motion_deceleration_um > 0U
                                      ? (float)s_motion_deceleration_um / 1000.0F
                                      : (float)IQ_STALL_DECEL_MARGIN_MM;
    const bool near_target = remaining_mm <= decel_margin_mm;
    if (s_motion_deceleration_um > 0U && near_target) {
        reset_iq_absolute_tracking();
        return false;
    }
    if (snapshot.iq_current_sequence == s_iq_stall_sequence) {
        return false;
    }
    s_iq_stall_sequence = snapshot.iq_current_sequence;
    const int32_t magnitude =
        snapshot.iq_current_raw < 0 ? -(int32_t)snapshot.iq_current_raw : snapshot.iq_current_raw;
    if (magnitude < (int32_t)threshold_raw) {
        s_iq_stall_sample_count        = 0U;
        s_iq_stall_speed_reference_rpm = 0.0F;
        s_iq_stall_position_reference_mm = 0.0F;
        return false;
    }
    const float speed_rpm = fabsf(snapshot.velocity_rpm);
    if (s_iq_stall_sample_count == 0U) {
        /* 记录连续超阈值窗口起点的速度与位置，后续样本必须看到降速或停滞。 */
        s_iq_stall_speed_reference_rpm   = speed_rpm;
        s_iq_stall_position_reference_mm = snapshot.position_mm;
        s_iq_stall_sample_count          = 1U;
        return false;
    }
    if (s_iq_stall_sample_count < UINT8_MAX) {
        ++s_iq_stall_sample_count;
    }
    const uint8_t confirm_samples =
        near_target ? IQ_STALL_NEAR_TARGET_CONFIRM_SAMPLES : IQ_STALL_CONFIRM_SAMPLES;
    if (s_iq_stall_sample_count < confirm_samples) {
        return false;
    }
    /* 负载变大但仍在加速或匀速时不停车；必须看到速度下降或接近停转。 */
    const bool speed_dropped =
        speed_rpm + (float)IQ_STALL_SPEED_DROP_RPM <= s_iq_stall_speed_reference_rpm;
    const bool speed_near_zero = speed_rpm <= (float)IQ_STALL_SPEED_NEAR_ZERO_RPM;
    if (!speed_dropped && !speed_near_zero) {
        /* 负载变大但速度仍然稳定：保留窗口继续等速度下降，不能重复计数或清零。 */
        return false;
    }
    const float position_delta_mm = fabsf(snapshot.position_mm - s_iq_stall_position_reference_mm);
    const float position_limit_mm = position_limit_um > 0U
                                       ? (float)position_limit_um / 1000.0F : 0.5F;
    if (near_target && position_delta_mm > position_limit_mm) {
        /* 近目标位置仍在推进，按正常减速或负载变化处理，重新累计窗口。 */
        reset_iq_absolute_tracking();
        return false;
    }
    const float speed_reference_rpm = s_iq_stall_speed_reference_rpm;
    s_iq_stall_sample_count          = 0U;
    s_iq_stall_speed_reference_rpm   = 0.0F;
    s_iq_stall_position_reference_mm = 0.0F;
    APP_LOGW(TAG, "Iq outward absolute stall detected: iq_raw=%d threshold_raw=%u position_mm=%.3f "
                   "speed_ref_rpm=%.1f speed_now_rpm=%.1f near_target=%u position_delta_mm=%.3f",
             snapshot.iq_current_raw, (unsigned int)threshold_raw, (double)snapshot.position_mm,
             (double)speed_reference_rpm, (double)speed_rpm,
             (unsigned int)near_target, (double)position_delta_mm);
    return true;
}

/* 外伸方向确认 Iq 突变、绝对电流超限或电机堵转故障后立即停车并锁存结构上限。 */
static void update_outward_stall(uint32_t now_ms, bool iq_stall_detected)
{
    if (s_speed_recovery_requested) {
        s_stall_tracking = false;
        return;
    }
    od2_m0603_snapshot_t snapshot;
    od2_m0603_config_t config;
    portENTER_CRITICAL(&s_lock);
    snapshot = s_snapshot;
    config = s_config_snapshot;
    portEXIT_CRITICAL(&s_lock);
    const bool motor_stall = (snapshot.fault_code & 0x08U) != 0U;
    const bool target_near = fabsf(snapshot.target_mm - snapshot.position_mm) <= 1.0F;
    const bool outward = snapshot.origin_valid && !snapshot.homing_active &&
                         (snapshot.speed_loop_active || motor_stall) && !target_near &&
                         snapshot.target_mm > snapshot.position_mm + 0.5F;
    if (!outward || (!iq_stall_detected && !motor_stall)) {
        s_stall_tracking = false;
        return;
    }
    /* Iq 判据确认后立即停车；仅电机故障位时保留位置稳定确认，避免瞬时负载误判。 */
    if (!iq_stall_detected) {
        if (!s_stall_tracking) {
            s_stall_tracking = true;
            s_stall_reference_mm = snapshot.position_mm;
            s_stall_started_ms = now_ms;
            return;
        }
        const bool position_stable = fabsf(snapshot.position_mm - s_stall_reference_mm) <=
                                     (float)config.outward_stall_position_um / 1000.0F;
        if (!position_stable ||
            now_ms - s_stall_started_ms < config.outward_stall_confirm_ms) {
            return;
        }
    }
    if (!drv_m0603b223_motor_speed_loop_stall_stop(DRV_M0603B223_SPEED_LOOP_STOP_OUTWARD_LIMIT)) {
        APP_LOGE(TAG, "Outward stall stop rejected: iq_raw=%d iq_ma=%.1f total_raw=%d total_ma=%.1f",
                 snapshot.iq_current_raw, raw_current_to_ma(snapshot.iq_current_raw),
                 snapshot.bus_current_raw, raw_current_to_ma(snapshot.bus_current_raw));
        return;
    }
    prv_record_motion_failure(OD2_M0603_MOTION_OUTER_BLOCKED);
    s_stall_tracking = false;
    s_speed_recovery_requested = true;
    portENTER_CRITICAL(&s_lock);
    /* 仅锁存外伸限制，位置和目标保留真实值，后续由快照持续刷新。 */
    s_snapshot.outer_limit_reached = true;
    s_snapshot.fault = false;
    portEXIT_CRITICAL(&s_lock);
    APP_LOGW(TAG,
             "Outward stall classified as structural limit 230 mm: iq_raw=%d iq_ma=%.1f "
             "total_raw=%d total_ma=%.1f",
             snapshot.iq_current_raw, raw_current_to_ma(snapshot.iq_current_raw),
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
    return snapshot->position_mm >= 0.0F &&
           fabsf(snapshot->target_mm - snapshot->position_mm) > 0.5F;
}

/* 非外伸速度环确认 Iq 突变或绝对电流超限后停车并切回电流环。 */
static void update_generic_speed_loop_stall(bool iq_stall_detected)
{
    if (s_speed_recovery_requested || !iq_stall_detected) {
        return;
    }
    od2_m0603_snapshot_t snapshot;
    portENTER_CRITICAL(&s_lock);
    snapshot = s_snapshot;
    portEXIT_CRITICAL(&s_lock);
    const bool outward_normal_motion =
        snapshot.origin_valid && !snapshot.homing_active &&
        snapshot.target_mm > snapshot.position_mm + 0.5F;
    if (!snapshot.speed_loop_active || !snapshot.iq_current_valid || snapshot.fault ||
        snapshot.homing_active || snapshot.outer_limit_reached || outward_normal_motion ||
        !speed_loop_motion_expected(&snapshot)) {
        return;
    }
    if (!drv_m0603b223_motor_speed_loop_stall_stop(DRV_M0603B223_SPEED_LOOP_STOP_IQ_CURRENT)) {
        APP_LOGE(TAG, "Speed-loop stall stop rejected: iq_raw=%d iq_ma=%.1f total_raw=%d total_ma=%.1f",
                 snapshot.iq_current_raw, raw_current_to_ma(snapshot.iq_current_raw),
                 snapshot.bus_current_raw, raw_current_to_ma(snapshot.bus_current_raw));
        return;
    }
    prv_record_motion_failure(OD2_M0603_MOTION_BLOCKED);
    s_speed_recovery_requested = true;
    APP_LOGW(TAG,
             "Speed-loop stall detected: iq_raw=%d iq_ma=%.1f total_raw=%d total_ma=%.1f "
             "position_mm=%.3f homing=%u",
             snapshot.iq_current_raw, raw_current_to_ma(snapshot.iq_current_raw),
             snapshot.bus_current_raw, raw_current_to_ma(snapshot.bus_current_raw),
             (double)snapshot.position_mm, (unsigned int)snapshot.homing_active);
}

/* 清理位置进度看门狗，供新目标、停止和模式变化复用。 */
static void reset_progress_tracking(void)
{
    s_progress_tracking = false;
    s_progress_seen_motion = false;
    s_progress_raw_tracking = false;
}

/* 在 Iq 缺失或阈值未触发时，用目标未推进超时兜底切回电流环。 */
static void update_speed_loop_progress_stall(uint32_t now_ms)
{
    od2_m0603_snapshot_t snapshot;
    portENTER_CRITICAL(&s_lock);
    snapshot = s_snapshot;
    portEXIT_CRITICAL(&s_lock);
    if (s_speed_recovery_requested) {
        reset_progress_tracking();
        if (snapshot.current_loop_active || !snapshot.speed_loop_active) {
            s_speed_recovery_requested = false;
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
    if (s_progress_tracking && s_progress_raw_tracking != use_raw_position) {
        reset_progress_tracking();
    }
    if (!s_progress_tracking) {
        s_progress_tracking = true;
        s_progress_seen_motion = false;
        s_progress_raw_tracking = use_raw_position;
        if (use_raw_position) {
            s_progress_reference_ticks = snapshot.raw_position_ticks;
            APP_LOGD(TAG, "Homing progress tracking started: raw_ticks=%lld",
                     (long long)snapshot.raw_position_ticks);
        } else {
            s_progress_reference_mm = snapshot.position_mm;
        }
        s_progress_since_ms = now_ms;
        return;
    }
    /* 最低 0.1 rpm 时推进 0.05 mm 约需 263 ms；随动减速 700 ms 覆盖两倍推进时间与余量。 */
    const float remaining_mm = fabsf(snapshot.target_mm - snapshot.position_mm);
    const float decel_margin_mm = s_motion_deceleration_um > 0U
                                      ? (float)s_motion_deceleration_um / 1000.0F
                                      : (float)IQ_STALL_DECEL_MARGIN_MM;
    const bool near_target = !use_raw_position && s_motion_deceleration_um == 0U &&
                             remaining_mm <= decel_margin_mm;
    const float progress_threshold_mm = (near_target && s_progress_seen_motion)
                                            ? s_near_target_progress_threshold_mm
                                            : s_progress_motion_threshold_mm;
    bool position_advanced = false;
    if (use_raw_position) {
        int64_t movement = snapshot.raw_position_ticks - s_progress_reference_ticks;
        if (movement < 0) {
            movement = -movement;
        }
        position_advanced = movement >= PROGRESS_MOTION_MIN_TICKS;
        if (position_advanced) {
            s_progress_reference_ticks = snapshot.raw_position_ticks;
        }
    } else {
        position_advanced = fabsf(snapshot.position_mm - s_progress_reference_mm) >
                            progress_threshold_mm;
        if (position_advanced) {
            s_progress_reference_mm = snapshot.position_mm;
        }
    }
    if (position_advanced) {
        s_progress_since_ms = now_ms;
        s_progress_seen_motion = true;
    }
    /* 普通定位近目标缩短确认窗口；随动减速窗口仍需保持 700 ms。 */
    uint32_t confirm_ms;
    if (s_motion_deceleration_um > 0U) {
        confirm_ms = FOLLOW_PROGRESS_STALL_CONFIRM_MS;
    } else if (near_target) {
        confirm_ms = s_progress_seen_motion ? NEAR_TARGET_PROGRESS_STALL_CONFIRM_MS
                                            : PROGRESS_STALL_START_GRACE_MS;
    } else {
        confirm_ms = s_progress_seen_motion ? PROGRESS_STALL_CONFIRM_MS : PROGRESS_STALL_START_GRACE_MS;
    }
    if (now_ms - s_progress_since_ms < confirm_ms) {
        return;
    }
    if (!drv_m0603b223_motor_speed_loop_stall_stop(DRV_M0603B223_SPEED_LOOP_STOP_PROGRESS)) {
        s_progress_since_ms = now_ms;
        return;
    }
    const bool outward_stall =
        !snapshot.homing_active && snapshot.target_mm > snapshot.position_mm;
    prv_record_motion_failure(outward_stall ? OD2_M0603_MOTION_OUTER_BLOCKED : OD2_M0603_MOTION_BLOCKED);
    reset_progress_tracking();
    s_speed_recovery_requested = true;
    if (outward_stall) {
        portENTER_CRITICAL(&s_lock);
        /* 仅锁存外伸限制，位置和目标保留真实值，后续由快照持续刷新。 */
        s_snapshot.outer_limit_reached = true;
        s_snapshot.fault = false;
        portEXIT_CRITICAL(&s_lock);
    }
    APP_LOGW(TAG,
             "Speed-loop progress stall: target_mm=%.3f position_mm=%.3f "
             "raw_ticks=%lld velocity_rpm=%.1f iq_raw=%d iq_valid=%u outward=%u homing=%u "
             "near_target=%u",
             (double)snapshot.target_mm, (double)snapshot.position_mm,
             (long long)snapshot.raw_position_ticks, (double)snapshot.velocity_rpm,
             snapshot.iq_current_raw, (unsigned int)snapshot.iq_current_valid,
             (unsigned int)outward_stall, (unsigned int)snapshot.homing_active,
             (unsigned int)near_target);
}

/* 整体受理一轮随动目标；外端锁存按真实驱动位置判断方向。 */
static void prv_execute_motion(const od2_m0603_motion_request_t *request)
{
    portENTER_CRITICAL(&s_lock);
    const bool same_cycle_failed = s_snapshot.motion_cycle_id == request->cycle_id &&
                                  s_snapshot.motion_failure != OD2_M0603_MOTION_OK;
    const bool outer_limit = s_snapshot.outer_limit_reached;
    if (!same_cycle_failed) {
        s_snapshot.motion_cycle_id = request->cycle_id;
        s_snapshot.motion_failure = OD2_M0603_MOTION_OK;
    }
    portEXIT_CRITICAL(&s_lock);
    if (same_cycle_failed) {
        return;
    }
    drv_m0603b223_telemetry_t telemetry = { 0 };
    if (!drv_m0603b223_motor_get_telemetry(&telemetry)) {
        prv_record_motion_failure(OD2_M0603_MOTION_REJECTED);
        return;
    }
    const drv_m0603b223_motion_request_t motion = {
        .target_um = request->target_um,
        .deceleration_um = request->deceleration_um,
        .settle_ms = request->settle_ms,
        .seek_retract_limit = request->seek_retract_limit,
    };
    if (!drv_m0603b223_motor_set_motion(&motion)) {
        prv_record_motion_failure(OD2_M0603_MOTION_REJECTED);
        return;
    }
    portENTER_CRITICAL(&s_lock);
    /* 新随动周期受理后解除外端锁存，遇阻只终止上一周期。 */
    s_snapshot.outer_limit_reached = false;
    portEXIT_CRITICAL(&s_lock);
    if (outer_limit) {
        APP_LOGI(TAG, "Outer limit cleared by follow target: target_um=%ld",
                 (long)request->target_um);
    }
    s_last_command_target_mm = (float)request->target_um / 1000.0F;
    s_motion_deceleration_um = request->deceleration_um;
    /* 连续随动目标刷新很密集，不能在这里清空突变窗口，否则永远无法累计确认。 */
    if (!s_progress_tracking) {
        s_progress_tracking = true;
        s_progress_seen_motion = false;
        s_progress_raw_tracking = false;
        s_progress_reference_mm = (float)telemetry.position_um / 1000.0F;
        s_progress_since_ms = (uint32_t)(esp_timer_get_time() / 1000);
    }
    s_speed_recovery_requested = false;
    APP_LOGD(TAG, "Follow motion accepted cycle=%lu target_um=%ld",
             (unsigned long)request->cycle_id, (long)request->target_um);
}

/* 在通信任务中执行一条最新值命令。 */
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
        bool outer_limit = false;
        float current_position_mm = 0.0F;
        portENTER_CRITICAL(&s_lock);
        outer_limit = s_snapshot.outer_limit_reached;
        current_position_mm = s_snapshot.position_mm;
        portEXIT_CRITICAL(&s_lock);
        /* 新位置命令允许任意方向，驱动受理后解除外端锁存并重新控制。 */
        if (drv_m0603b223_motor_set_target((int32_t)(target_mm * 1000.0F))) {
            portENTER_CRITICAL(&s_lock);
            s_snapshot.outer_limit_reached = false;
            s_snapshot.motion_cycle_id = 0U;
            s_snapshot.motion_failure = OD2_M0603_MOTION_OK;
            portEXIT_CRITICAL(&s_lock);
            if (outer_limit) {
                APP_LOGI(TAG, "Outer limit cleared by position target: target_mm=%.3f position_mm=%.3f",
                         (double)target_mm, (double)current_position_mm);
            }
            s_last_command_target_mm = target_mm;
            s_motion_deceleration_um = 0U;
            s_stall_tracking = false;
            const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
            if (!s_progress_tracking) {
                s_progress_tracking = true;
                s_progress_seen_motion = false;
                s_progress_raw_tracking = false;
                s_progress_reference_mm = current_position_mm;
                s_progress_since_ms = now_ms;
            }
            s_speed_recovery_requested = false;
        }
        break;
    }
    case LINK_COMMAND_SPEED:
        (void)drv_m0603b223_motor_set_speed_limit_rpm((uint16_t)command->value);
        break;
    case LINK_COMMAND_HOME:
        /* 显式回零建立独立运动身份，不能继承随动失败。 */
        s_motion_deceleration_um = 0U;
        portENTER_CRITICAL(&s_lock);
        s_snapshot.outer_limit_reached = false;
        s_snapshot.motion_cycle_id = 0U;
        s_snapshot.motion_failure = OD2_M0603_MOTION_OK;
        portEXIT_CRITICAL(&s_lock);
        s_stall_tracking = false;
        reset_iq_stall_tracking();
        reset_progress_tracking();
        s_speed_recovery_requested = false;
        (void)drv_m0603b223_motor_start_homing();
        break;
    case LINK_COMMAND_STOP:
        portENTER_CRITICAL(&s_lock);
        s_last_command_target_mm = s_snapshot.position_mm;
        portEXIT_CRITICAL(&s_lock);
        reset_progress_tracking();
        reset_iq_stall_tracking();
        s_speed_recovery_requested = false;
        s_stall_tracking = false;
        (void)drv_m0603b223_motor_stop();
        break;
    case LINK_COMMAND_EMERGENCY_STOP:
        portENTER_CRITICAL(&s_lock);
        s_last_command_target_mm = s_snapshot.position_mm;
        portEXIT_CRITICAL(&s_lock);
        reset_progress_tracking();
        reset_iq_stall_tracking();
        s_speed_recovery_requested = false;
        s_stall_tracking = false;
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
        if (!drv_m0603b223_motor_set_config_param((od2_m0603_config_param_t)command->index,
                                                 command->signed_value)) {
            APP_LOGW(TAG, "Motor config set rejected: param=%u", (unsigned int)command->index);
        } else if (command->flag) {
            s_config_save_pending = true;
        }
        break;
    case LINK_COMMAND_CONFIG_RESET:
        if (!drv_m0603b223_motor_reset_config()) {
            APP_LOGW(TAG, "Motor config reset rejected");
        }
        break;
    case LINK_COMMAND_CONFIG_SAVE:
        if (!drv_m0603b223_motor_save_config()) {
            APP_LOGW(TAG, "Motor config save rejected");
        }
        break;
    default:
        break;
    }
}

/* 通信任务按 10 ms 节拍运行旧驱动并处理邮箱。 */
static void link_task(void *context)
{
    (void)context;
    uint32_t last_resource_ms = 0U;
    while (s_started) {
        link_command_t urgent = { 0 };
        link_command_t normal = { 0 };
        /* 在同一临界区取出查询标志，不覆盖普通或紧急运动命令。 */
        bool status_query_pending = false;
        portENTER_CRITICAL(&s_lock);
        urgent = s_urgent_command;
        s_urgent_command = (link_command_t){ 0 };
        normal = s_pending_command;
        s_pending_command = (link_command_t){ 0 };
        status_query_pending = s_status_query_pending;
        s_status_query_pending = false;
        portEXIT_CRITICAL(&s_lock);

        execute_command(&urgent);
        execute_command(&normal);
        if (status_query_pending) {
            (void)drv_m0603b223_motor_query_status();
        }
        drv_m0603b223_motor_poll();
        update_snapshot();
        if (s_config_save_pending && drv_m0603b223_motor_save_config()) {
            s_config_save_pending = false;
        }
        const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
        /* 绝对电流只用于外伸；突变判据两个方向都可用。 */
        const bool jump_detected     = detect_iq_jump();
        const bool outward_absolute  = detect_iq_absolute_stall();
        const bool outward_stall     = jump_detected || outward_absolute;
        update_outward_stall(now_ms, outward_stall);
        update_generic_speed_loop_stall(jump_detected);
        update_speed_loop_progress_stall(now_ms);
        /* 新增快照和邮箱字段后保留内部堆与通信任务栈余量证据。 */
        if (last_resource_ms == 0U || now_ms - last_resource_ms >= 30000U) {
            last_resource_ms = now_ms;
            APP_LOGD(TAG, "Resource heap=%lu min_heap=%lu stack_hwm=%u",
                     (unsigned long)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                     (unsigned long)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL),
                     (unsigned)uxTaskGetStackHighWaterMark(NULL));
        }
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(LINK_POLL_MS));
    }
    vTaskSuspend(NULL);
}

/* 提交最新普通命令，停止类命令覆盖普通邮箱。 */
static esp_err_t submit_command(const link_command_t *command, bool urgent)
{
    if (!s_started || command == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    portENTER_CRITICAL(&s_lock);
    if (urgent) {
        s_urgent_command = *command;
        s_pending_command = (link_command_t){ 0 };
    } else {
        s_pending_command = *command;
    }
    portEXIT_CRITICAL(&s_lock);
    if (s_task != NULL) {
        xTaskNotifyGive(s_task);
    }
    return ESP_OK;
}

esp_err_t od2_m0603_link_start(void)
{
    if (s_started) {
        return ESP_OK;
    }
    if (!drv_m0603b223_motor_init()) {
        return ESP_FAIL;
    }
    s_config_save_pending = false;
    s_started = true;
    /* 每次启动从空查询标志开始，初始化失败时不留下待处理请求。 */
    portENTER_CRITICAL(&s_lock);
    s_status_query_pending = false;
    s_pending_command = (link_command_t){ 0 };
    s_urgent_command = (link_command_t){ 0 };
    s_snapshot = (od2_m0603_snapshot_t){ .position_mm = -1.0F };
    portEXIT_CRITICAL(&s_lock);
    reset_progress_tracking();
    reset_iq_stall_tracking();
    s_speed_recovery_requested = false;
    s_stall_tracking = false;
    s_last_command_target_mm = 0.0F;
    s_motion_deceleration_um = 0U;
    APP_LOGI(TAG, "Motion mailbox reset on start");
    s_task = xTaskCreateStatic(link_task, "m0603_link", LINK_TASK_STACK_BYTES / sizeof(StackType_t), NULL,
                               LINK_TASK_PRIORITY, s_task_stack, &s_task_control);
    if (s_task == NULL) {
        s_started = false;
        drv_m0603b223_motor_deinit();
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

void od2_m0603_link_stop(void)
{
    if (!s_started) {
        return;
    }
    s_started = false;
    if (s_task != NULL) {
        xTaskNotifyGive(s_task);
        vTaskDelay(pdMS_TO_TICKS(30));
        vTaskDelete(s_task);
        s_task = NULL;
    }
    /* 通信任务已退出，丢弃尚未发送的查询，避免下次启动误发。 */
    portENTER_CRITICAL(&s_lock);
    s_status_query_pending = false;
    s_pending_command = (link_command_t){ 0 };
    s_urgent_command = (link_command_t){ 0 };
    s_snapshot.motion_cycle_id = 0U;
    s_snapshot.motion_failure = OD2_M0603_MOTION_OK;
    portEXIT_CRITICAL(&s_lock);
    reset_iq_stall_tracking();
    APP_LOGI(TAG, "Motion mailbox cleared on stop");
    s_config_save_pending = false;
    drv_m0603b223_motor_deinit();
}

esp_err_t od2_m0603_link_set_target_mm(float target_mm)
{
    const link_command_t command = { .type = LINK_COMMAND_TARGET, .value = target_mm };
    return submit_command(&command, false);
}

/* 随动位置与曲线只写一次邮箱，不借助全局速度配置实现减速。 */
esp_err_t od2_m0603_link_set_motion(const od2_m0603_motion_request_t *request)
{
    if (request == NULL || request->cycle_id == 0U || request->target_um < 0 ||
        request->target_um > (int32_t)(OD2_TRAY_COMMAND_MAX_MM * 1000.0F) || request->settle_ms == 0U) {
        APP_LOGW(TAG, "Follow mailbox request rejected: invalid profile");
        return ESP_ERR_INVALID_ARG;
    }
    const link_command_t command = { .type = LINK_COMMAND_MOTION, .motion = *request };
    return submit_command(&command, false);
}

esp_err_t od2_m0603_link_set_speed_rpm(uint16_t speed_rpm)
{
    const link_command_t command = { .type = LINK_COMMAND_SPEED, .value = (float)speed_rpm };
    return submit_command(&command, false);
}

esp_err_t od2_m0603_link_set_acceleration_ms_per_rpm(uint8_t acceleration_ms_per_rpm)
{
    const link_command_t command = {
        .type = LINK_COMMAND_CONFIG_SET,
        .signed_value = acceleration_ms_per_rpm,
        .index = (uint8_t)OD2_M0603_PARAM_ACCELERATION,
        .flag = true,
    };
    return submit_command(&command, false);
}

esp_err_t od2_m0603_link_set_speed_loop_stall_current_raw(uint16_t current_raw)
{
    const link_command_t command = {
        .type = LINK_COMMAND_CONFIG_SET,
        .signed_value = current_raw,
        .index = (uint8_t)OD2_M0603_PARAM_SPEED_LOOP_STALL_CURRENT_RAW,
        .flag = true,
    };
    return submit_command(&command, false);
}

esp_err_t od2_m0603_link_home(void)
{
    const link_command_t command = { .type = LINK_COMMAND_HOME };
    return submit_command(&command, false);
}

esp_err_t od2_m0603_link_stop_motion(void)
{
    const link_command_t command = { .type = LINK_COMMAND_STOP };
    return submit_command(&command, true);
}

esp_err_t od2_m0603_link_emergency_stop(void)
{
    const link_command_t command = { .type = LINK_COMMAND_EMERGENCY_STOP };
    return submit_command(&command, true);
}

esp_err_t od2_m0603_link_clear_fault(void)
{
    const link_command_t command = { .type = LINK_COMMAND_CLEAR_FAULT };
    return submit_command(&command, true);
}

/* 仅提交独立查询标志，UART 队列仍只由通信任务访问。 */
esp_err_t od2_m0603_link_query_status(void)
{
    if (!s_started) {
        APP_LOGW(TAG, "Motor status query rejected: link is not started");
        return ESP_ERR_INVALID_STATE;
    }
    portENTER_CRITICAL(&s_lock);
    s_status_query_pending = true;
    portEXIT_CRITICAL(&s_lock);
    if (s_task != NULL) {
        xTaskNotifyGive(s_task);
    }
    APP_LOGI(TAG, "Motor status query submitted: command=0x%02X", 0x75U);
    return ESP_OK;
}

bool od2_m0603_link_get_snapshot(od2_m0603_snapshot_t *snapshot)
{
    if (snapshot == NULL || !s_started) {
        return false;
    }
    portENTER_CRITICAL(&s_lock);
    *snapshot = s_snapshot;
    portEXIT_CRITICAL(&s_lock);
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

esp_err_t od2_m0603_link_set_speed_pi(uint8_t segment, bool integral, uint32_t value)
{
    const link_command_t command = {
        .type = LINK_COMMAND_SPEED_PI_SET,
        .unsigned_value = value,
        .index = segment,
        .flag = integral,
    };
    return submit_command(&command, false);
}

esp_err_t od2_m0603_link_reset_speed_pi(void)
{
    const link_command_t command = { .type = LINK_COMMAND_SPEED_PI_RESET };
    return submit_command(&command, false);
}

esp_err_t od2_m0603_link_set_config_param(od2_m0603_config_param_t param, int32_t value)
{
    const link_command_t command = {
        .type = LINK_COMMAND_CONFIG_SET,
        .signed_value = value,
        .index = (uint8_t)param,
    };
    return submit_command(&command, false);
}

esp_err_t od2_m0603_link_reset_config(void)
{
    const link_command_t command = { .type = LINK_COMMAND_CONFIG_RESET };
    return submit_command(&command, false);
}

esp_err_t od2_m0603_link_save_config(void)
{
    const link_command_t command = { .type = LINK_COMMAND_CONFIG_SAVE };
    return submit_command(&command, false);
}

bool od2_m0603_link_get_config(od2_m0603_config_t *config)
{
    if (config == NULL || !s_started) {
        return false;
    }
    portENTER_CRITICAL(&s_lock);
    *config = s_config_snapshot;
    portEXIT_CRITICAL(&s_lock);
    return true;
}
