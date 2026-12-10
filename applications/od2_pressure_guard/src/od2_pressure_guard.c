/**
 * @file od2_pressure_guard.c
 * @brief 实现压力膜双路采样、空载基准、越限判定和急停回升保护。
 */
#include "od2_pressure_guard.h"

#include <math.h>
#include <stdint.h>

#include "app_log.h"
#include "bsp_pressure_film.h"
#include "od2_board.h"

/** 压力膜保护参数；delta 沿用参考工程默认值，最终值需实机标定。 */
enum {
    PRESSURE_FILM_SAMPLE_PERIOD_MS = 20,              /**< 控制任务实际采样周期，单位 ms。 */
    PRESSURE_FILM_REPORT_PERIOD_MS = 1000,            /**< 诊断日志周期，单位 ms。 */
    PRESSURE_FILM_FILTER_SCALE = 256,                 /**< Q8 一阶低通定点缩放。 */
    PRESSURE_FILM_CALIBRATION_SAMPLES = 10,           /**< 空载候选连续样本数。 */
    PRESSURE_FILM_CALIBRATION_RETAINED = 8,           /**< 去一高一低后保留的样本数。 */
    PRESSURE_FILM_CALIBRATION_SPAN_A_RAW = 128,       /**< A 路候选窗口允许极差。 */
    PRESSURE_FILM_CALIBRATION_SPAN_B_RAW = 256,       /**< B 路候选窗口允许极差。 */
    PRESSURE_FILM_RAW_MAX = 4095,                     /**< 12-bit ADC 满量程计数。 */
    PRESSURE_FILM_DELTA_RAW = 400,                    /**< 默认触发绝对偏差，单位 ADC 计数。 */
    PRESSURE_FILM_SAMPLE_TIMEOUT_MS = 500,            /**< 保护采样允许最大年龄。 */
    PRESSURE_FILM_FEEDBACK_TIMEOUT_MS = 500,          /**< 位置反馈允许最大年龄。 */
    PRESSURE_FILM_STATIC_DESK_TIMEOUT_MS = 6000,      /**< 桌面静止时允许的桌高帧年龄，单位 ms。 */
    PRESSURE_FILM_FAILED_RETRY_MS = 1000,             /**< 失败态恢复条件检查周期，单位 ms。 */
    PRESSURE_FILM_CALIBRATION_DESK_TIMEOUT_MS = 6000, /**< 候选累计允许桌高年龄。 */
    PRESSURE_FILM_STOP_STABLE_MS = 300,               /**< 小桌板停稳确认时间。 */
    PRESSURE_FILM_STOP_TIMEOUT_MS = 3000,             /**< 小桌板停车超时。 */
    PRESSURE_FILM_STOP_RETRY_MS = 500,                /**< 急停输出重发周期。 */
    PRESSURE_FILM_RAISE_TIMEOUT_MS = 5000,            /**< 桌面回升总时限。 */
    PRESSURE_FILM_RAISE_RETRY_MS = 200,               /**< 回升目标续发周期。 */
    PRESSURE_FILM_RAISE_START_GRACE_MS = 2000,        /**< 回升启动后等待首帧桌高的宽限，单位 ms。 */
    PRESSURE_FILM_RAISE_MM = 80,                      /**< 触发后桌面回升高度。 */
    PRESSURE_FILM_HEIGHT_TOLERANCE_MM = 3,            /**< 回升到位允许误差。 */
    PRESSURE_FILM_REARM_DESK_MASK = 1U << 0,          /**< 桌面重新准入屏蔽位。 */
    PRESSURE_FILM_REARM_TRAY_MASK = 1U << 1,          /**< 小桌板重新准入屏蔽位。 */
};

/** 小桌板伸出判定和停稳位置容差，单位 mm。 */
static const float s_tray_extended_mm = 1.0F;
static const float s_tray_still_mm = 0.1F;

static const char *TAG = "pressure_guard";

/** 压力保护事务阶段。 */
typedef enum pressure_film_phase {
    PRESSURE_FILM_PHASE_IDLE = 0,      /**< 未触发保护。 */
    PRESSURE_FILM_PHASE_STOPPING_BOTH, /**< 双轴急停，下一拍生成回升目标。 */
    PRESSURE_FILM_PHASE_STOPPING_TRAY, /**< 仅急停小桌板并等待停稳。 */
    PRESSURE_FILM_PHASE_RAISING,       /**< 执行固定目标回升。 */
    PRESSURE_FILM_PHASE_FAILED,        /**< 保护无法完成，保持急停并锁存。 */
} pressure_film_phase_t;

/** 单路空载基准和稳定候选窗口，单位 ADC 原始计数。 */
typedef struct pressure_film_calibration {
    uint32_t stable_sampled_ms; /**< 最近完整候选窗口结束时刻。 */
    uint32_t sum_raw;           /**< 当前窗口累计计数。 */
    uint16_t baseline_raw;      /**< 已确认空载基准。 */
    uint16_t min_raw;           /**< 当前窗口最小值。 */
    uint16_t max_raw;           /**< 当前窗口最大值。 */
    uint16_t stable_raw;        /**< 最近完整候选均值。 */
    uint8_t sample_count;       /**< 连续稳定样本数。 */
    bool ready;                 /**< 空载基准已建立。 */
    bool stable_ready;          /**< 最近候选仍可消费且未饱和。 */
} pressure_film_calibration_t;

/** 压力膜保护组件的静态状态。 */
typedef struct pressure_film_guard_state {
    pressure_film_calibration_t calibration_a; /**< A 路基准与候选。 */
    pressure_film_calibration_t calibration_b; /**< B 路基准与候选。 */
    int32_t filtered_a_q8;                     /**< A 路 Q8 滤波值，-1 无效。 */
    int32_t filtered_b_q8;                     /**< B 路 Q8 滤波值，-1 无效。 */
    int32_t raw_a;                             /**< 最近 A 路计数，-1 无效。 */
    int32_t raw_b;                             /**< 最近 B 路计数，-1 无效。 */
    uint32_t sampled_ms;                       /**< 最近采样时刻。 */
    uint32_t last_sample_try_ms;               /**< 最近一次采样尝试时刻。 */
    uint32_t report_ms;                        /**< 最近诊断日志时刻。 */
    uint32_t trigger_ms;                       /**< 触发或结束边界时刻。 */
    uint32_t phase_started_ms;                 /**< 当前阶段起点时刻。 */
    uint32_t last_emit_ms;                     /**< 最近回升目标输出时刻。 */
    uint32_t last_stop_emit_ms;                /**< 最近急停输出时刻。 */
    uint32_t last_recover_check_ms;            /**< 失败态最近一次恢复条件检查时刻。 */
    uint32_t trend_sampled_ms;                 /**< 最近参与趋势计算的桌高帧时刻。 */
    uint32_t tray_still_since_ms;              /**< 小桌板停稳窗口起点。 */
    uint32_t tray_still_sampled_ms;            /**< 小桌板停稳窗口最近帧时刻。 */
    int32_t trend_height_mm;                   /**< 趋势计算中的上一有效桌高。 */
    int32_t raise_target_mm;                   /**< 固定回升目标，单位 mm。 */
    float tray_still_pos_mm;                   /**< 停稳窗口起点位置，单位 mm。 */
    uint16_t delta_raw;                        /**< 本路触发绝对偏差。 */
    pressure_film_phase_t phase;               /**< 当前保护阶段。 */
    uint8_t trigger_mask;                      /**< 触发通道位，位 0 为 A、位 1 为 B。 */
    uint8_t rearm_mask;                        /**< 结束后等待新运动的轴屏蔽位。 */
    bool trend_valid;                          /**< 已有可用于趋势比较的桌高。 */
    bool trend_descending;                     /**< 最近两帧真实桌高下降。 */
    bool tray_still_valid;                     /**< 已建立小桌板停稳窗口。 */
    bool stop_desk;                            /**< 本次事务同时停止桌面。 */
    bool force_stop_requested;                 /**< 停止命令请求取消回升。 */
} pressure_film_guard_state_t;

static pressure_film_guard_state_t s_guard;
static bool s_is_started;

/* 判断原始计数是否为本轮有效采样；饱和值仍保留用于保护和显示。 */
static bool prv_raw_is_present(int32_t raw)
{
    return raw >= 0 && raw <= PRESSURE_FILM_RAW_MAX;
}

/* 返回保护使用的整数滤波值；未取得时为 -1。 */
static int32_t prv_filtered_raw(uint8_t channel_index)
{
    const int32_t filtered_q8 = channel_index == 0U ? s_guard.filtered_a_q8 : s_guard.filtered_b_q8;
    return filtered_q8 < 0 ? -1 : (filtered_q8 + PRESSURE_FILM_FILTER_SCALE / 2) / PRESSURE_FILM_FILTER_SCALE;
}

/* 更新单路 Q8 一阶低通；首值直接建立状态，失败立即失效。 */
static int32_t prv_update_filter(int32_t previous_q8, int32_t raw)
{
    if (!prv_raw_is_present(raw)) {
        return -1;
    }
    const int32_t next_q8 = raw * PRESSURE_FILM_FILTER_SCALE;
    return previous_q8 < 0 ? next_q8 : previous_q8 + (next_q8 - previous_q8) / 2;
}

/* 清空单路候选窗口，但保留已经确认的空载基准。 */
static void prv_reset_calibration(pressure_film_calibration_t *calibration)
{
    const uint16_t baseline_raw = calibration->baseline_raw;
    const bool ready = calibration->ready;

    *calibration = (pressure_film_calibration_t){ .baseline_raw = baseline_raw, .ready = ready };
}

/* 判断桌高帧是否真实有效、处于产品范围且不超过给定年龄。 */
static bool prv_desk_feedback_is_fresh(const od2_desk_snapshot_t *desk,
                                       uint32_t now_ms,
                                       uint32_t max_age_ms)
{
    if (desk == NULL || !desk->online || !desk->height_valid) {
        return false;
    }
    if (desk->height_mm < OD2_DESK_HEIGHT_MIN_MM || desk->height_mm > OD2_DESK_HEIGHT_MAX_MM) {
        return false;
    }
    /* 静止时桌高不变，放宽帧龄以避免与桌面服务 5 s 轮询周期冲突。 */
    const uint32_t allowed_age_ms = desk->moving ? max_age_ms : PRESSURE_FILM_STATIC_DESK_TIMEOUT_MS;
    return now_ms - desk->sampled_ms <= allowed_age_ms;
}

/* 判断小桌板位置帧是否可用于停稳确认。 */
static bool prv_keyboard_feedback_is_fresh(const od2_keyboard_snapshot_t *keyboard, uint32_t now_ms)
{
    if (keyboard == NULL || !keyboard->online || !keyboard->origin_valid) {
        return false;
    }
    if (!isfinite(keyboard->position_mm)) {
        return false;
    }
    return now_ms - keyboard->sampled_ms <= PRESSURE_FILM_FEEDBACK_TIMEOUT_MS;
}

/* 判断触发通道的原始采样仍在时限内。 */
static bool prv_pressure_sample_is_fresh(uint32_t now_ms)
{
    uint8_t present_mask = 0U;

    if (prv_raw_is_present(s_guard.raw_a)) {
        present_mask |= BSP_PRESSURE_FILM_CHANNEL_A_MASK;
    }
    if (prv_raw_is_present(s_guard.raw_b)) {
        present_mask |= BSP_PRESSURE_FILM_CHANNEL_B_MASK;
    }
    if (present_mask == 0U || now_ms - s_guard.sampled_ms > PRESSURE_FILM_SAMPLE_TIMEOUT_MS) {
        return false;
    }
    return (present_mask & s_guard.trigger_mask) == s_guard.trigger_mask;
}

/* 比较两路滤波值与各自基准，返回严格超过 delta 的通道位。 */
static uint8_t prv_obstacle_channel_mask(void)
{
    const int32_t filtered_a = prv_filtered_raw(0U);
    const int32_t filtered_b = prv_filtered_raw(1U);
    const int32_t delta_raw = (int32_t)s_guard.delta_raw;
    uint8_t mask = 0U;

    if (filtered_a >= 0 && s_guard.calibration_a.ready) {
        const int32_t deviation = filtered_a - (int32_t)s_guard.calibration_a.baseline_raw;
        if (deviation > delta_raw || deviation < -delta_raw) {
            mask |= BSP_PRESSURE_FILM_CHANNEL_A_MASK;
        }
    }
    if (filtered_b >= 0 && s_guard.calibration_b.ready) {
        const int32_t deviation = filtered_b - (int32_t)s_guard.calibration_b.baseline_raw;
        if (deviation > delta_raw || deviation < -delta_raw) {
            mask |= BSP_PRESSURE_FILM_CHANNEL_B_MASK;
        }
    }
    return mask;
}

/* 累积单路 10 点稳定窗口并生成去一高一低的均值候选。 */
static bool prv_update_calibration(uint8_t channel_index, uint32_t now_ms)
{
    pressure_film_calibration_t *calibration =
        channel_index == 0U ? &s_guard.calibration_a : &s_guard.calibration_b;
    const int32_t raw = channel_index == 0U ? s_guard.raw_a : s_guard.raw_b;
    const int32_t max_span_raw = channel_index == 0U ? PRESSURE_FILM_CALIBRATION_SPAN_A_RAW
                                                     : PRESSURE_FILM_CALIBRATION_SPAN_B_RAW;

    if (!prv_raw_is_present(raw)) {
        prv_reset_calibration(calibration);
        return false;
    }
    const uint16_t raw_value = (uint16_t)raw;
    if (raw_value == PRESSURE_FILM_RAW_MAX) {
        calibration->stable_ready = false;
    }
    if (calibration->stable_ready &&
        (raw > (int32_t)calibration->stable_raw + max_span_raw ||
         raw + max_span_raw < (int32_t)calibration->stable_raw)) {
        prv_reset_calibration(calibration);
    }
    if (calibration->sample_count == 0U) {
        calibration->min_raw = raw_value;
        calibration->max_raw = raw_value;
    }
    if (raw_value < calibration->min_raw) {
        calibration->min_raw = raw_value;
    }
    if (raw_value > calibration->max_raw) {
        calibration->max_raw = raw_value;
    }
    const uint32_t span_raw = (uint32_t)calibration->max_raw - calibration->min_raw;
    if (span_raw > (uint32_t)max_span_raw) {
        prv_reset_calibration(calibration);
        calibration->min_raw = raw_value;
        calibration->max_raw = raw_value;
    }
    calibration->sum_raw += raw_value;
    ++calibration->sample_count;
    if (calibration->sample_count < PRESSURE_FILM_CALIBRATION_SAMPLES) {
        return false;
    }
    const uint16_t candidate_raw =
        (uint16_t)((calibration->sum_raw - calibration->min_raw - calibration->max_raw +
                    PRESSURE_FILM_CALIBRATION_RETAINED / 2U) /
                   PRESSURE_FILM_CALIBRATION_RETAINED);
    const bool candidate_unsaturated = calibration->max_raw < PRESSURE_FILM_RAW_MAX;

    prv_reset_calibration(calibration);
    calibration->stable_sampled_ms = now_ms;
    calibration->stable_raw = candidate_raw;
    calibration->stable_ready = candidate_unsaturated;
    return true;
}

/* 自动基准只做首次建立或上调，不跟随持续低值下调；饱和候选不提交。 */
static void prv_commit_automatic_calibration(pressure_film_calibration_t *calibration)
{
    if (!calibration->stable_ready) {
        return;
    }
    if (calibration->ready && calibration->stable_raw <= calibration->baseline_raw) {
        return;
    }
    const uint16_t previous_raw = calibration->baseline_raw;

    calibration->baseline_raw = calibration->stable_raw;
    calibration->ready = true;
    APP_LOGI(TAG, "Pressure baseline updated previous=%u current=%u", (unsigned)previous_raw,
             (unsigned)calibration->stable_raw);
}

/* 从新桌高帧更新真实高度方向，供下降判定使用。 */
static void prv_update_height_trend(const od2_pressure_guard_view_t *view)
{
    const od2_desk_snapshot_t *desk = view->desk;

    if (!prv_desk_feedback_is_fresh(desk, view->now_ms, PRESSURE_FILM_FEEDBACK_TIMEOUT_MS)) {
        return;
    }
    if (desk->sampled_ms == s_guard.trend_sampled_ms) {
        return;
    }
    s_guard.trend_descending = s_guard.trend_valid && desk->height_mm < s_guard.trend_height_mm;
    s_guard.trend_sampled_ms = desk->sampled_ms;
    s_guard.trend_height_mm = desk->height_mm;
    s_guard.trend_valid = true;
}

/* 只用结束边界之后的新鲜停止反馈解除对应轴的重新准入屏蔽。 */
static void prv_rearm_stopped_axes(const od2_pressure_guard_view_t *view)
{
    const od2_desk_snapshot_t *desk = view->desk;
    const od2_keyboard_snapshot_t *keyboard = view->keyboard;

    if ((s_guard.rearm_mask & PRESSURE_FILM_REARM_DESK_MASK) != 0U &&
        (int32_t)(desk->sampled_ms - s_guard.trigger_ms) > 0 &&
        prv_desk_feedback_is_fresh(desk, view->now_ms, PRESSURE_FILM_FEEDBACK_TIMEOUT_MS) && !desk->moving) {
        s_guard.rearm_mask &= (uint8_t)~PRESSURE_FILM_REARM_DESK_MASK;
        APP_LOGI(TAG, "Desk axis rearmed after confirmed stop");
    }
    if ((s_guard.rearm_mask & PRESSURE_FILM_REARM_TRAY_MASK) != 0U &&
        (int32_t)(keyboard->sampled_ms - s_guard.trigger_ms) > 0 &&
        prv_keyboard_feedback_is_fresh(keyboard, view->now_ms) && !keyboard->moving) {
        s_guard.rearm_mask &= (uint8_t)~PRESSURE_FILM_REARM_TRAY_MASK;
        APP_LOGI(TAG, "Tray axis rearmed after confirmed stop");
    }
}

/* 静止且控制空闲时累积候选；自动提交另要求反馈可信、无故障且当前无越限。 */
static void prv_calibrate_stationary(const od2_pressure_guard_view_t *view)
{
    const od2_desk_snapshot_t *desk = view->desk;
    const od2_keyboard_snapshot_t *keyboard = view->keyboard;

    if (!prv_desk_feedback_is_fresh(desk, view->now_ms, PRESSURE_FILM_CALIBRATION_DESK_TIMEOUT_MS) ||
        desk->moving || keyboard->moving || !view->controls_idle) {
        prv_reset_calibration(&s_guard.calibration_a);
        prv_reset_calibration(&s_guard.calibration_b);
        return;
    }
    const bool automatic_allowed =
        keyboard->online && view->now_ms - keyboard->sampled_ms <= PRESSURE_FILM_FEEDBACK_TIMEOUT_MS &&
        !keyboard->fault && !(desk->error_valid && desk->error_code != 0U) &&
        prv_obstacle_channel_mask() == 0U;
    const bool a_completed = prv_update_calibration(0U, view->now_ms);
    const bool b_completed = prv_update_calibration(1U, view->now_ms);

    if (!automatic_allowed) {
        return;
    }
    if (a_completed) {
        prv_commit_automatic_calibration(&s_guard.calibration_a);
    }
    if (b_completed) {
        prv_commit_automatic_calibration(&s_guard.calibration_b);
    }
}

/* 采集一拍双路原始计数，并在采样缺口时清空滤波和候选。 */
static void prv_sample_once(uint32_t now_ms)
{
    bsp_pressure_film_sample_t sample = { .raw_a = -1, .raw_b = -1 };

    (void)bsp_pressure_film_read(&sample);
    const uint32_t gap_ms = now_ms - s_guard.sampled_ms;

    if (s_guard.sampled_ms != 0U && (gap_ms == 0U || gap_ms > PRESSURE_FILM_SAMPLE_TIMEOUT_MS)) {
        prv_reset_calibration(&s_guard.calibration_a);
        prv_reset_calibration(&s_guard.calibration_b);
        s_guard.filtered_a_q8 = -1;
        s_guard.filtered_b_q8 = -1;
    }
    s_guard.raw_a = sample.raw_a;
    s_guard.raw_b = sample.raw_b;
    s_guard.filtered_a_q8 = prv_update_filter(s_guard.filtered_a_q8, sample.raw_a);
    s_guard.filtered_b_q8 = prv_update_filter(s_guard.filtered_b_q8, sample.raw_b);
    s_guard.sampled_ms = now_ms;
}

/* 返回当前保护阶段名称。 */
static const char *prv_phase_name(pressure_film_phase_t phase)
{
    switch (phase) {
        case PRESSURE_FILM_PHASE_IDLE:
            return "idle";
        case PRESSURE_FILM_PHASE_STOPPING_BOTH:
            return "stopping_both";
        case PRESSURE_FILM_PHASE_STOPPING_TRAY:
            return "stopping_tray";
        case PRESSURE_FILM_PHASE_RAISING:
            return "raising";
        case PRESSURE_FILM_PHASE_FAILED:
            return "failed";
        default:
            return "unknown";
    }
}

/* 周期输出原始值、滤波值、基准和阶段，便于实机标定与验收。 */
static void prv_log_status(uint32_t now_ms)
{
    if (now_ms - s_guard.report_ms < PRESSURE_FILM_REPORT_PERIOD_MS) {
        return;
    }
    s_guard.report_ms = now_ms;
    const int32_t baseline_a = s_guard.calibration_a.ready ? (int32_t)s_guard.calibration_a.baseline_raw : -1;
    const int32_t baseline_b = s_guard.calibration_b.ready ? (int32_t)s_guard.calibration_b.baseline_raw : -1;

    APP_LOGI(TAG, "Pressure raw_a=%ld raw_b=%ld filtered_a=%ld filtered_b=%ld base_a=%ld base_b=%ld delta=%u phase=%s",
             (long)s_guard.raw_a, (long)s_guard.raw_b, (long)prv_filtered_raw(0U),
             (long)prv_filtered_raw(1U), (long)baseline_a, (long)baseline_b, (unsigned)s_guard.delta_raw,
             prv_phase_name(s_guard.phase));
}

/* 触发保护并输出首个急停；下一拍才生成回升目标。 */
static void prv_start_transaction(const od2_pressure_guard_view_t *view,
                                  uint8_t trigger_mask,
                                  bool stop_both,
                                  od2_pressure_guard_action_t *action)
{
    prv_reset_calibration(&s_guard.calibration_a);
    prv_reset_calibration(&s_guard.calibration_b);
    s_guard.phase = stop_both ? PRESSURE_FILM_PHASE_STOPPING_BOTH : PRESSURE_FILM_PHASE_STOPPING_TRAY;
    s_guard.trigger_ms = view->now_ms;
    s_guard.phase_started_ms = view->now_ms;
    s_guard.last_emit_ms = view->now_ms;
    s_guard.last_stop_emit_ms = view->now_ms;
    s_guard.stop_desk = stop_both;
    s_guard.raise_target_mm = 0;
    s_guard.trigger_mask = trigger_mask;
    s_guard.tray_still_valid = false;
    action->takeover = true;
    action->active = true;
    action->stop_desk = stop_both;
    action->stop_keyboard = true;
    APP_LOGW(TAG, "Pressure protection triggered mask=%u stop_both=%u", (unsigned)trigger_mask,
             (unsigned)stop_both);
}

/* 结束保护事务，记录停止边界并按实际停止轴设置重新准入屏蔽。 */
static void prv_finish_transaction(uint32_t now_ms)
{
    const uint8_t stopped_axes = s_guard.stop_desk
                                     ? (uint8_t)(PRESSURE_FILM_REARM_DESK_MASK | PRESSURE_FILM_REARM_TRAY_MASK)
                                     : (uint8_t)PRESSURE_FILM_REARM_TRAY_MASK;

    s_guard.rearm_mask |= stopped_axes;
    s_guard.phase = PRESSURE_FILM_PHASE_IDLE;
    s_guard.trigger_ms = now_ms;
    s_guard.stop_desk = false;
    s_guard.raise_target_mm = 0;
    s_guard.trigger_mask = 0U;
    s_guard.tray_still_valid = false;
    s_guard.trend_valid = false;
    s_guard.trend_descending = false;
}

/* 保护无法完成时保持急停，进入可恢复失败态并记录恢复检查起点。 */
static void prv_fail_transaction(uint32_t now_ms,
                                 od2_pressure_guard_action_t *action,
                                 const char *reason)
{
    s_guard.phase = PRESSURE_FILM_PHASE_FAILED;
    /* 失败态每秒重查一次恢复条件，不再依赖应用重启。 */
    s_guard.phase_started_ms = now_ms;
    s_guard.last_recover_check_ms = now_ms;
    s_guard.last_stop_emit_ms = now_ms;
    action->stop_desk = s_guard.stop_desk;
    action->stop_keyboard = true;
    action->active = true;
    APP_LOGE(TAG, "Pressure protection failed: %s", reason);
}

/* 双轴急停后立即生成一次固定回升目标，不等待初始停车确认。 */
static void prv_handle_stopping_both(const od2_pressure_guard_view_t *view,
                                     od2_pressure_guard_action_t *action)
{
    const od2_desk_snapshot_t *desk = view->desk;

    if (!prv_desk_feedback_is_fresh(desk, view->now_ms, PRESSURE_FILM_FEEDBACK_TIMEOUT_MS)) {
        prv_fail_transaction(view->now_ms, action, "desk feedback unavailable before raise");
        return;
    }
    if (desk->error_valid && desk->error_code != 0U) {
        prv_fail_transaction(view->now_ms, action, "desk fault before raise");
        return;
    }
    int32_t target_mm = desk->height_mm + PRESSURE_FILM_RAISE_MM;

    if (target_mm > OD2_DESK_HEIGHT_MAX_MM) {
        target_mm = OD2_DESK_HEIGHT_MAX_MM;
    }
    if (target_mm < OD2_DESK_HEIGHT_MIN_MM) {
        target_mm = OD2_DESK_HEIGHT_MIN_MM;
    }
    s_guard.raise_target_mm = target_mm;
    s_guard.phase = PRESSURE_FILM_PHASE_RAISING;
    s_guard.phase_started_ms = view->now_ms;
    s_guard.last_emit_ms = view->now_ms;
    action->raise_valid = true;
    action->raise_target_mm = target_mm;
    APP_LOGI(TAG, "Pressure protection raising desk current=%ld target=%ld", (long)desk->height_mm,
             (long)target_mm);
}

/* 每 200 ms 续发同一目标；到位、五秒到期或反馈异常时停止并结束。 */
static void prv_handle_raising(const od2_pressure_guard_view_t *view, od2_pressure_guard_action_t *action)
{
    const od2_desk_snapshot_t *desk = view->desk;

    if (!prv_pressure_sample_is_fresh(view->now_ms)) {
        prv_fail_transaction(view->now_ms, action, "pressure sample unavailable during raise");
        return;
    }
    if (!prv_desk_feedback_is_fresh(desk, view->now_ms, PRESSURE_FILM_FEEDBACK_TIMEOUT_MS)) {
        /* 回升刚启动时桌面首帧尚未返回，宽限期内继续续发目标而不判失败。 */
        if (view->now_ms - s_guard.phase_started_ms >= PRESSURE_FILM_RAISE_START_GRACE_MS) {
            prv_fail_transaction(view->now_ms, action, "desk feedback unavailable during raise");
            return;
        }
        APP_LOGD(TAG, "Pressure raise waiting first desk frame");
    }
    if (desk->error_valid && desk->error_code != 0U) {
        prv_fail_transaction(view->now_ms, action, "desk fault during raise");
        return;
    }
    const bool target_reached = desk->height_mm >= s_guard.raise_target_mm - PRESSURE_FILM_HEIGHT_TOLERANCE_MM;
    const bool timed_out = view->now_ms - s_guard.phase_started_ms >= PRESSURE_FILM_RAISE_TIMEOUT_MS;

    if (target_reached || timed_out) {
        APP_LOGI(TAG, "Pressure protection raise finished reason=%s height=%ld target=%ld",
                 target_reached ? "target_reached" : "raise_timeout", (long)desk->height_mm,
                 (long)s_guard.raise_target_mm);
        action->stop_desk = true;
        action->stop_keyboard = true;
        prv_finish_transaction(view->now_ms);
        action->active = false;
        return;
    }
    if (view->now_ms - s_guard.last_emit_ms >= PRESSURE_FILM_RAISE_RETRY_MS) {
        s_guard.last_emit_ms = view->now_ms;
        action->raise_valid = true;
        action->raise_target_mm = s_guard.raise_target_mm;
    }
}

/* 仅桌板保护：周期急停并等待真实位置稳定 300 ms，三秒超时进入失败锁存。 */
static void prv_handle_stopping_tray(const od2_pressure_guard_view_t *view, od2_pressure_guard_action_t *action)
{
    const od2_keyboard_snapshot_t *keyboard = view->keyboard;

    if (view->now_ms - s_guard.last_stop_emit_ms >= PRESSURE_FILM_STOP_RETRY_MS) {
        s_guard.last_stop_emit_ms = view->now_ms;
        action->stop_keyboard = true;
    }
    const bool after_stop = (int32_t)(keyboard->sampled_ms - s_guard.trigger_ms) > 0;

    if (!prv_keyboard_feedback_is_fresh(keyboard, view->now_ms) || !after_stop || keyboard->moving) {
        s_guard.tray_still_valid = false;
    } else {
        const bool regressed = s_guard.tray_still_valid &&
                               (int32_t)(keyboard->sampled_ms - s_guard.tray_still_sampled_ms) < 0;
        if (!s_guard.tray_still_valid || regressed ||
            fabsf(keyboard->position_mm - s_guard.tray_still_pos_mm) > s_tray_still_mm) {
            s_guard.tray_still_since_ms = keyboard->sampled_ms;
            s_guard.tray_still_pos_mm = keyboard->position_mm;
            s_guard.tray_still_valid = true;
        }
        s_guard.tray_still_sampled_ms = keyboard->sampled_ms;
        if (keyboard->sampled_ms - s_guard.tray_still_since_ms >= PRESSURE_FILM_STOP_STABLE_MS) {
            if (keyboard->fault) {
                prv_fail_transaction(view->now_ms, action, "keyboard fault after stop");
                return;
            }
            APP_LOGI(TAG, "Pressure protection tray stopped position=%.1f", (double)keyboard->position_mm);
            prv_finish_transaction(view->now_ms);
            action->active = false;
            return;
        }
    }
    if (view->now_ms - s_guard.phase_started_ms >= PRESSURE_FILM_STOP_TIMEOUT_MS) {
        prv_fail_transaction(view->now_ms, action, "tray stop timeout");
    }
}

/* 失败态持续急停并每秒检查恢复条件；满足后回到空闲且不自动回升。 */
static void prv_handle_failed(const od2_pressure_guard_view_t *view,
                              od2_pressure_guard_action_t *action)
{
    const uint32_t now_ms = view->now_ms;

    /* 恢复等待期间继续重发急停，避免两轴重新启动。 */
    if (now_ms - s_guard.last_stop_emit_ms >= PRESSURE_FILM_STOP_RETRY_MS) {
        s_guard.last_stop_emit_ms = now_ms;
        action->stop_desk = s_guard.stop_desk;
        action->stop_keyboard = true;
        APP_LOGD(TAG, "Pressure protection retry stop in failed state");
    }
    if (now_ms - s_guard.last_recover_check_ms < PRESSURE_FILM_FAILED_RETRY_MS) {
        return;
    }
    s_guard.last_recover_check_ms = now_ms;
    const od2_desk_snapshot_t *desk = view->desk;
    const od2_keyboard_snapshot_t *keyboard = view->keyboard;
    const bool pressure_ok = prv_pressure_sample_is_fresh(now_ms);
    const bool desk_ok = prv_desk_feedback_is_fresh(desk, now_ms, PRESSURE_FILM_FEEDBACK_TIMEOUT_MS);
    const bool keyboard_ok = prv_keyboard_feedback_is_fresh(keyboard, now_ms);
    const bool fault_free = !(desk->error_valid && desk->error_code != 0U) && !keyboard->fault;

    /* 采样、反馈、故障和两轴静止同时恢复才解除，避免在异常反馈下继续动作。 */
    if (pressure_ok && desk_ok && keyboard_ok && fault_free && !desk->moving && !keyboard->moving) {
        action->stop_desk = s_guard.stop_desk;
        action->stop_keyboard = true;
        prv_finish_transaction(now_ms);
        action->active = false;
        APP_LOGI(TAG, "Pressure protection recovered from failed state");
        return;
    }
    APP_LOGD(TAG, "Failed recovery waiting pressure=%u desk=%u keyboard=%u fault_free=%u",
             (unsigned)pressure_ok, (unsigned)desk_ok, (unsigned)keyboard_ok, (unsigned)fault_free);
}

/* 判断命令是否会启动运动或解除运动故障。 */
static bool prv_command_is_motion(const od2_command_t *command)
{
    switch (command->type) {
        case OD2_CMD_DESK_UP:
        case OD2_CMD_DESK_DOWN:
            return command->bool_value;
        case OD2_CMD_DESK_HEIGHT:
        case OD2_CMD_DESK_MEMORY_RUN:
        case OD2_CMD_DESK_GEAR_RUN:
        case OD2_CMD_KEYBOARD_POSITION:
        case OD2_CMD_KEYBOARD_HOME:
        case OD2_CMD_KEYBOARD_CLEAR_FAULT:
            return true;
        case OD2_CMD_FOLLOW_SET:
        case OD2_CMD_LIFT_COORDINATION_SET:
            return command->bool_value;
        default:
            return false;
    }
}

/* 判断命令是否为用户停止或取消动作；布尔上升/下降为 false 时也是停止。 */
static bool prv_command_is_stop(const od2_command_t *command)
{
    switch (command->type) {
        case OD2_CMD_DESK_STOP:
        case OD2_CMD_DESK_EMERGENCY_STOP:
        case OD2_CMD_KEYBOARD_STOP:
        case OD2_CMD_KEYBOARD_EMERGENCY_STOP:
        case OD2_CMD_DESK_GEAR_CANCEL:
            return true;
        case OD2_CMD_DESK_UP:
        case OD2_CMD_DESK_DOWN:
            return !command->bool_value;
        default:
            return false;
    }
}

/* 在保护期间记录需要取消回升的停止命令，或拒绝新的运动命令。 */
bool od2_pressure_guard_blocks_command(const od2_command_t *command)
{
    if (!s_is_started || command == NULL) {
        return false;
    }
    if (s_guard.phase == PRESSURE_FILM_PHASE_IDLE) {
        if (prv_command_is_motion(command)) {
            prv_reset_calibration(&s_guard.calibration_a);
            prv_reset_calibration(&s_guard.calibration_b);
        }
        return false;
    }
    if (prv_command_is_stop(command)) {
        s_guard.force_stop_requested = true;
        APP_LOGD(TAG, "Stop command requested pressure raise cancellation");
        return false;
    }
    const bool blocked = prv_command_is_motion(command);

    if (blocked) {
        APP_LOGW(TAG, "Command blocked by pressure protection type=%u phase=%s", (unsigned)command->type,
                 prv_phase_name(s_guard.phase));
    }
    return blocked;
}

/* 新受理运动命令解除对应轴屏蔽；配置、查询和停止命令不解除。 */
void od2_pressure_guard_note_motion(const od2_command_t *command, const od2_desk_snapshot_t *desk)
{
    if (!s_is_started || command == NULL || s_guard.phase != PRESSURE_FILM_PHASE_IDLE) {
        return;
    }
    const uint8_t previous_mask = s_guard.rearm_mask;

    switch (command->type) {
        case OD2_CMD_DESK_DOWN:
            if (command->bool_value) {
                s_guard.rearm_mask &= (uint8_t)~PRESSURE_FILM_REARM_DESK_MASK;
            }
            break;
        case OD2_CMD_DESK_HEIGHT:
            if (desk == NULL || !desk->height_valid || command->int_value < desk->height_mm) {
                s_guard.rearm_mask &= (uint8_t)~PRESSURE_FILM_REARM_DESK_MASK;
            }
            break;
        case OD2_CMD_DESK_MEMORY_RUN:
            s_guard.rearm_mask &= (uint8_t)~PRESSURE_FILM_REARM_DESK_MASK;
            break;
        case OD2_CMD_KEYBOARD_POSITION:
        case OD2_CMD_KEYBOARD_HOME:
            s_guard.rearm_mask &= (uint8_t)~PRESSURE_FILM_REARM_TRAY_MASK;
            break;
        case OD2_CMD_FOLLOW_SET:
        case OD2_CMD_LIFT_COORDINATION_SET:
            if (command->bool_value) {
                s_guard.rearm_mask &= (uint8_t)~PRESSURE_FILM_REARM_TRAY_MASK;
            }
            break;
        default:
            break;
    }
    if (s_guard.rearm_mask != previous_mask) {
        APP_LOGD(TAG, "Axis rearmed by new motion type=%u mask=%u", (unsigned)command->type,
                 (unsigned)s_guard.rearm_mask);
    }
}

/* 推进一次采样和保护状态机；控制任务每 10 ms 调用，内部按 20 ms 采样。 */
void od2_pressure_guard_tick(const od2_pressure_guard_view_t *view,
                             od2_pressure_guard_action_t *action)
{
    if (action == NULL) {
        return;
    }
    *action = (od2_pressure_guard_action_t){ 0 };
    if (!s_is_started || view == NULL || view->desk == NULL || view->keyboard == NULL) {
        return;
    }
    const uint32_t now_ms = view->now_ms;
    bool sample_updated = false;

    if (s_guard.last_sample_try_ms == 0U ||
        now_ms - s_guard.last_sample_try_ms >= PRESSURE_FILM_SAMPLE_PERIOD_MS) {
        s_guard.last_sample_try_ms = now_ms;
        prv_sample_once(now_ms);
        sample_updated = true;
    }
    prv_log_status(now_ms);

    if (s_guard.phase == PRESSURE_FILM_PHASE_IDLE) {
        prv_rearm_stopped_axes(view);
        prv_update_height_trend(view);
        const uint8_t trigger_mask = prv_obstacle_channel_mask();
        const bool descending = (s_guard.rearm_mask & PRESSURE_FILM_REARM_DESK_MASK) == 0U &&
                                view->desk->moving &&
                                (view->desk->moving_down || s_guard.trend_descending);
        const bool extended = isfinite(view->keyboard->position_mm) &&
                              view->keyboard->position_mm > s_tray_extended_mm;
        const bool stop_both = descending && extended;
        const bool tray_moving = (s_guard.rearm_mask & PRESSURE_FILM_REARM_TRAY_MASK) == 0U &&
                                 view->keyboard->moving && view->keyboard->origin_valid;

        if (trigger_mask != 0U && (tray_moving || stop_both)) {
            prv_start_transaction(view, trigger_mask, stop_both, action);
            return;
        }
        /* 候选窗口每个实际采样点只累计一次，避免 10 ms 控制拍重复计数。 */
        if (sample_updated) {
            prv_calibrate_stationary(view);
        }
        return;
    }
    if (s_guard.force_stop_requested) {
        s_guard.force_stop_requested = false;
        /* 失败态也接受停止命令立即解除，避免只能断电重启。 */
        if (s_guard.phase == PRESSURE_FILM_PHASE_FAILED) {
            action->stop_desk = s_guard.stop_desk;
            action->stop_keyboard = true;
            prv_finish_transaction(now_ms);
            action->active = false;
            APP_LOGI(TAG, "Pressure protection failed state cleared by stop command");
            return;
        }
        if (s_guard.stop_desk) {
            action->stop_desk = true;
            action->stop_keyboard = true;
            prv_finish_transaction(now_ms);
            APP_LOGI(TAG, "Pressure protection canceled by stop command");
            return;
        }
    }
    action->active = true;
    switch (s_guard.phase) {
        case PRESSURE_FILM_PHASE_STOPPING_BOTH:
            prv_handle_stopping_both(view, action);
            break;
        case PRESSURE_FILM_PHASE_STOPPING_TRAY:
            prv_handle_stopping_tray(view, action);
            break;
        case PRESSURE_FILM_PHASE_RAISING:
            prv_handle_raising(view, action);
            break;
        case PRESSURE_FILM_PHASE_FAILED:
            prv_handle_failed(view, action);
            break;
        case PRESSURE_FILM_PHASE_IDLE:
        default:
            break;
    }
}

/* 启动保护组件；仅清空静态状态，不创建任何资源。 */
esp_err_t od2_pressure_guard_start(void)
{
    if (s_is_started) {
        return ESP_OK;
    }
    s_guard = (pressure_film_guard_state_t){
        .filtered_a_q8 = -1,
        .filtered_b_q8 = -1,
        .raw_a = -1,
        .raw_b = -1,
        .delta_raw = PRESSURE_FILM_DELTA_RAW,
        .phase = PRESSURE_FILM_PHASE_IDLE,
    };
    s_is_started = true;
    APP_LOGI(TAG, "Pressure guard started delta=%u", (unsigned)s_guard.delta_raw);
    return ESP_OK;
}

/* 停止保护组件并丢弃基准、候选、滤波和事务状态。 */
void od2_pressure_guard_stop(void)
{
    s_guard = (pressure_film_guard_state_t){ 0 };
    s_is_started = false;
}
