/**
 * @file pressure_guard.c
 * @brief 实现压力膜双路采样、空载基准、越限判定、急停与原生遇阻回退保护。
 */
#include "pressure_guard.h"
#include "osal_api.h"
#include "pressure_calibration.h"
#include "pressure_signal.h"
#include "pressure_transaction.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>

#include "app_log.h"
#include "app_mechanics.h"

/** 压力膜保护参数；delta 沿用参考工程默认值，最终值需实机标定。 */
enum {
    PRESSURE_FILM_SAMPLE_PERIOD_MS            = 10,   /**< 控制任务实际采样周期，单位 ms；与 10 ms 控制拍对齐。 */
    PRESSURE_FILM_REPORT_PERIOD_MS            = 1000, /**< 诊断日志周期，单位 ms。 */
    PRESSURE_FILM_TRIGGER_CONFIRM_SAMPLES     = 3,    /**< 连续越限确认采样点数，约 30 ms，用于剔除短脉冲毛刺。 */
    PRESSURE_FILM_TRIGGER_LIMIT_MIN_RAW       = 5,    /**< 触发上下限最小有效阈值，避开 ADC 0 饱和边界。 */
    PRESSURE_FILM_TRIGGER_LIMIT_MAX_RAW       = 4085, /**< 触发上下限最大有效阈值，避开 ADC 4095 饱和边界。 */
    PRESSURE_FILM_DELTA_RAW                   = 400,  /**< 默认触发绝对偏差，单位 ADC 计数。 */
    PRESSURE_FILM_SAMPLE_TIMEOUT_MS           = 500,  /**< 保护采样允许最大年龄。 */
    PRESSURE_FILM_CALIBRATION_DESK_TIMEOUT_MS = 6000, /**< 候选累计允许桌高年龄。 */
    PRESSURE_FILM_AUTO_CONVERGE_DELAY_MS      = 5000, /**< 静止空闲允许越限自动收敛的延时，单位 ms。 */
    PRESSURE_FILM_TRAY_EXTENDED_MM            = 50,   /**< 小桌板伸出判定阈值：超过该值视为伸出，单位 mm。 */
};

/* 压力膜防撞档位的 NVS 持久化：独立命名空间只保存触发偏差原始值。 */

/** 小桌板停稳位置容差，单位 mm。 */

/** @brief 压力读端口及保护模块生命周期。 */
typedef struct pressure_runtime_context {
    pressure_read_t pressure_read;
    bool            is_started;
} pressure_runtime_context_t;

static pressure_runtime_context_t pressure_runtime_;
static const char *const          TAG = "pressure_guard";

/** 压力保护事务阶段。 */

/** 单路空载基准和稳定候选窗口，单位 ADC 原始计数。 */

/** 压力膜保护组件的静态状态。 */
typedef struct pressure_film_guard_state {
    pressure_transaction_t             transaction;
    pressure_film_calibration_t        calibration_a; /**< A 路基准与候选。 */
    pressure_film_calibration_t        calibration_b; /**< B 路基准与候选。 */
    pressure_film_manual_calibration_t manual_a;      /**< A 路手动校准状态。 */
    pressure_film_manual_calibration_t manual_b;      /**< B 路手动校准状态。 */
    pressure_signal_t                  signal_a;
    pressure_signal_t                  signal_b;
    uint32_t                           sampled_ms;         /**< 最近采样时刻。 */
    uint32_t                           last_sample_try_ms; /**< 最近一次采样尝试时刻。 */
    uint32_t stationary_idle_since_ms;                     /**< 连续静止且控制空闲的起点，用于越限自动收敛计时。 */
    uint16_t delta_raw;                                    /**< 本路触发绝对偏差。 */
    uint8_t  trigger_candidate_mask;                       /**< 当前连续越限的候选通道位。 */
    uint8_t  trigger_confirm_count;                        /**< 候选通道已连续越限的采样点数。 */
    bool     stationary_idle_valid;                        /**< 已建立连续静止空闲计时，允许越限自动收敛判定。 */
    bool     protection_enabled;                           /**< 越限保护开关，关闭时仅屏蔽触发保护。 */
} pressure_film_guard_state_t;

static pressure_film_guard_state_t guard_;
/** @brief 校准与阈值诊断节流状态；与保护判据独立。 */
typedef struct pressure_log_context {
    uint32_t report_ms;              /**< 最近诊断日志时刻。 */
    uint32_t last_stationary_log_ms; /**< 最近一次因运动或控制非空闲清零静止计时的日志时刻。 */
    uint32_t last_feedback_log_ms;   /**< 最近一次因反馈无效清零静止计时的日志时刻。 */
    /* 记录候选窗口重置与越限门控日志的上次打印时刻，用于限频避免刷屏。 */
    uint32_t calibration_reset_log_ms;
    uint32_t calibration_gate_log_ms;
    /* 记录触发阈值发生钳位时的上次日志时刻，避免高频重复打印。 */
    uint32_t trigger_limit_clamp_log_ms;
    /* 记录桌面故障期间继续校准是否已打印，避免每次采样重复输出。 */
    bool desk_fault_calibration_logged;
} pressure_log_context_t;

static pressure_log_context_t pressure_log_;

/** @brief 压力遥测只读发布和原跨任务短锁。 */
typedef struct pressure_view_context {
    /* 遥测快照：控制任务写入、协议任务读取，用自旋锁保证跨任务一致性；
     * 静态初值按“尚未取得/未建立”初始化，避免组件未启动时上报出 0 计数。 */
    pressure_guard_snapshot_t telemetry;
    osal_critical_t           telemetry_lock;
} pressure_view_context_t;

static pressure_view_context_t pressure_view_ = {
    .telemetry = {
    .raw_a          = -1,
    .raw_b          = -1,
    .filtered_a_raw = -1,
    .filtered_b_raw = -1,
    .baseline_a_raw = -1,
    .baseline_b_raw = -1,
    .diagnostic     = { .sample_age_ms = UINT32_MAX },
},
    .telemetry_lock = OSAL_CRITICAL_INITIALIZER,
};

/* 返回保护使用的整数滤波值；未取得时为 -1。 */
static int32_t prv_filtered_raw(uint8_t channel_index)
{
    return pressure_signal_filtered(channel_index == 0U ? &guard_.signal_a : &guard_.signal_b);
}

/* 通道索引对应的日志名称。 */
static const char *prv_channel_name(uint8_t channel_index)
{
    return channel_index == 0U ? "a" : "b";
}

/* 取通道对应的空载基准与候选窗口。 */
static pressure_film_calibration_t *prv_calibration_state(uint8_t channel_index)
{
    return channel_index == 0U ? &guard_.calibration_a : &guard_.calibration_b;
}

/* 取通道对应的手动校准状态。 */
static pressure_film_manual_calibration_t *prv_manual_calibration_state(uint8_t channel_index)
{
    return channel_index == 0U ? &guard_.manual_a : &guard_.manual_b;
}

/* 判断桌高帧是否真实有效、处于产品范围且不超过给定年龄。 */

/* 判断小桌板位置帧是否可用于停稳确认；按带符号差值容忍另一任务晚 1~2 ms 写入的未来时间戳。 */

/* 判断触发通道的原始采样仍在时限内。 */
static uint8_t prv_present_mask(void)
{
    uint8_t present_mask = 0U;

    if (pressure_raw_present(guard_.signal_a.raw)) {
        present_mask |= APP_PRESSURE_CHANNEL_A_MASK;
    }
    if (pressure_raw_present(guard_.signal_b.raw)) {
        present_mask |= APP_PRESSURE_CHANNEL_B_MASK;
    }
    return present_mask;
}

static bool prv_pressure_sample_is_fresh(uint32_t now_ms)
{
    const uint8_t present_mask = prv_present_mask();

    if (present_mask == 0U || now_ms - guard_.sampled_ms > PRESSURE_FILM_SAMPLE_TIMEOUT_MS) {
        return false;
    }
    return (present_mask & guard_.transaction.trigger_mask) == guard_.transaction.trigger_mask;
}

/* 把单路触发阈值钳位到 5..4085，避免阈值压到 ADC 饱和边界后无法触发。 */
static uint32_t prv_trigger_limit_clamp(int32_t limit_raw)
{
    if (limit_raw < PRESSURE_FILM_TRIGGER_LIMIT_MIN_RAW) {
        return PRESSURE_FILM_TRIGGER_LIMIT_MIN_RAW;
    }
    if (limit_raw > PRESSURE_FILM_TRIGGER_LIMIT_MAX_RAW) {
        return PRESSURE_FILM_TRIGGER_LIMIT_MAX_RAW;
    }
    return (uint32_t)limit_raw;
}

/* 按钳位后的上下限判断单路越限；阈值发生钳位时限频记录基线、偏差与有效阈值。 */
static bool prv_channel_over_limit(uint8_t channel_index, int32_t filtered)
{
    const pressure_film_calibration_t *calibration = prv_calibration_state(channel_index);
    if (filtered < 0 || !calibration->ready) {
        return false;
    }
    const int32_t baseline_raw = (int32_t)calibration->baseline_raw;
    const int32_t delta_raw    = (int32_t)guard_.delta_raw;
    const int32_t raw_lower    = baseline_raw - delta_raw;
    const int32_t raw_upper    = baseline_raw + delta_raw;
    const int32_t lower        = (int32_t)prv_trigger_limit_clamp(raw_lower);
    const int32_t upper        = (int32_t)prv_trigger_limit_clamp(raw_upper);
    const bool    over_limit   = filtered < lower || filtered > upper;

    if ((raw_lower != lower || raw_upper != upper) &&
        (pressure_log_.trigger_limit_clamp_log_ms == 0U ||
         guard_.sampled_ms - pressure_log_.trigger_limit_clamp_log_ms >= 1000U)) {
        pressure_log_.trigger_limit_clamp_log_ms = guard_.sampled_ms;
        APP_LOGI(
            TAG,
            "Pressure trigger limit clamped channel=%s baseline=%ld delta=%u raw_lower=%ld raw_upper=%ld "
            "lower=%ld upper=%ld filtered=%ld over_limit=%u",
            prv_channel_name(channel_index), (long)baseline_raw, (unsigned)guard_.delta_raw, (long)raw_lower,
            (long)raw_upper, (long)lower, (long)upper, (long)filtered, (unsigned)over_limit);
    }
    return over_limit;
}

/* 比较两路滤波值与各自钳位后的上下限，返回越限通道位。 */
static uint8_t prv_obstacle_channel_mask(void)
{
    uint8_t mask = 0U;

    if (prv_channel_over_limit(0U, prv_filtered_raw(0U))) {
        mask |= APP_PRESSURE_CHANNEL_A_MASK;
    }
    if (prv_channel_over_limit(1U, prv_filtered_raw(1U))) {
        mask |= APP_PRESSURE_CHANNEL_B_MASK;
    }
    return mask;
}

/* 按 10 ms 采样点累计连续越限帧数；通道组合变化或恢复未越限时重新计数。 */
static uint8_t prv_confirm_trigger_mask(uint8_t raw_mask, bool sample_updated)
{
    if (!sample_updated) {
        return guard_.trigger_confirm_count >= PRESSURE_FILM_TRIGGER_CONFIRM_SAMPLES ? guard_.trigger_candidate_mask
                                                                                     : 0U;
    }
    if (raw_mask == 0U) {
        guard_.trigger_candidate_mask = 0U;
        guard_.trigger_confirm_count  = 0U;
        return 0U;
    }
    if (raw_mask != guard_.trigger_candidate_mask) {
        guard_.trigger_candidate_mask = raw_mask;
        guard_.trigger_confirm_count  = 1U;
        APP_LOGD(TAG, "Pressure trigger candidate mask=%u", (unsigned)raw_mask);
        return 0U;
    }
    if (guard_.trigger_confirm_count < PRESSURE_FILM_TRIGGER_CONFIRM_SAMPLES) {
        ++guard_.trigger_confirm_count;
    }
    return guard_.trigger_confirm_count >= PRESSURE_FILM_TRIGGER_CONFIRM_SAMPLES ? guard_.trigger_candidate_mask : 0U;
}

/* 累积单路 10 点稳定窗口并生成去一高一低的均值候选；新膜满量程空载也允许形成候选。 */
static bool prv_update_calibration(uint8_t channel_index, uint32_t now_ms)
{
    pressure_film_calibration_t *calibration = prv_calibration_state(channel_index);
    const int32_t                raw         = channel_index == 0U ? guard_.signal_a.raw : guard_.signal_b.raw;
    const int32_t                span =
        channel_index == 0U ? PRESSURE_FILM_CALIBRATION_SPAN_A_RAW : PRESSURE_FILM_CALIBRATION_SPAN_B_RAW;
    return pressure_calibration_update(
        calibration, raw, span, now_ms, prv_channel_name(channel_index), &pressure_log_.calibration_reset_log_ms);
}

/* 自动基准支持双向更新：未越限即时跟踪，越限需连续静止空闲满 5 s 收敛；
 * 满量程空载是正常状态，低基准允许被稳定满量程候选恢复到 4095。 */

/* 从新桌高帧更新真实高度方向，同时供下降与上升判定使用。 */

/* 只用结束边界之后的新鲜停止反馈解除对应轴的重新准入屏蔽。 */

/* 手动校准失败：清除校准状态，保留旧基准和 ready 状态不变。 */
static void prv_fail_manual_calibration(uint8_t channel_index, const char *reason)
{
    pressure_calibration_fail(
        prv_calibration_state(channel_index), prv_manual_calibration_state(channel_index),
        prv_channel_name(channel_index), reason);
}

/* 推进单路手动校准：完成后允许高/低替换旧基准，饱和或超时失败并保留旧基准。 */
static void prv_update_manual_calibration(uint8_t channel_index, bool completed, uint32_t now_ms)
{
    pressure_calibration_manual_step(
        prv_calibration_state(channel_index), prv_manual_calibration_state(channel_index),
        prv_channel_name(channel_index), completed, now_ms);
}

/* 判断两路候选窗口的静止前提是否成立。 */
static bool prv_calibration_is_stationary(const pressure_guard_view_t *view)
{
    const desk_snapshot_t *desk = view->desk;

    if (!pressure_desk_feedback_fresh(desk, view->now_ms, PRESSURE_FILM_CALIBRATION_DESK_TIMEOUT_MS) || desk->moving ||
        view->keyboard->moving || !view->controls_idle) {
        return false;
    }
    return true;
}

/* 判断校准窗口内的反馈可信且无故障；压力膜基准更新独立于桌面控制器故障，手动校准不依赖是否越限。 */
static bool prv_calibration_feedback_is_valid(const pressure_guard_view_t *view)
{
    const keyboard_service_snapshot_t *keyboard        = view->keyboard;
    const int32_t                      keyboard_age_ms = (int32_t)(view->now_ms - keyboard->sampled_ms);
    /* 跨任务写快照可能比控制任务 now_ms 新 1~2 ms，负年龄按刚刷新处理。 */
    const bool keyboard_online =
        keyboard->online && (keyboard_age_ms < 0 || keyboard_age_ms <= (int32_t)PRESSURE_FILM_FEEDBACK_TIMEOUT_MS);

    return keyboard_online && !keyboard->fault;
}

/* 静止且控制空闲时累积候选；反馈可信无故障时未越限立即提交，越限需连续静止空闲满 5 s。 */
static void prv_calibrate_stationary(const pressure_guard_view_t *view)
{
    if (!prv_calibration_is_stationary(view)) {
        /* 诊断日志：限频记录静止前提失败的具体原因与跨任务时间戳，定位收敛计时被反复清零的问题。 */
        if (pressure_log_.last_stationary_log_ms == 0U ||
            view->now_ms - pressure_log_.last_stationary_log_ms >= 1000U) {
            pressure_log_.last_stationary_log_ms        = view->now_ms;
            const desk_snapshot_t             *desk     = view->desk;
            const keyboard_service_snapshot_t *keyboard = view->keyboard;
            const bool                         desk_fresh =
                pressure_desk_feedback_fresh(desk, view->now_ms, PRESSURE_FILM_CALIBRATION_DESK_TIMEOUT_MS);
            const int32_t desk_age_ms     = (int32_t)(view->now_ms - desk->sampled_ms);
            const int32_t keyboard_age_ms = (int32_t)(view->now_ms - keyboard->sampled_ms);
            APP_LOGI(
                TAG,
                "Pressure stationary failed desk_fresh=%u desk_moving=%u keyboard_moving=%u controls_idle=%u "
                "desk_online=%u desk_height_valid=%u desk_age_ms=%ld keyboard_age_ms=%ld now_ms=%lu "
                "keyboard_sampled_ms=%lu",
                (unsigned)desk_fresh, (unsigned)desk->moving, (unsigned)keyboard->moving, (unsigned)view->controls_idle,
                (unsigned)desk->online, (unsigned)desk->height_valid, (long)desk_age_ms, (long)keyboard_age_ms,
                (unsigned long)view->now_ms, (unsigned long)keyboard->sampled_ms);
        }
        /* 运动或控制非空闲会中断越限自动收敛计时，避免沿用旧起点立即收敛。 */
        if (guard_.stationary_idle_valid) {
            guard_.stationary_idle_valid = false;
            APP_LOGD(TAG, "Stationary idle timer cleared by motion or busy controls");
        }
        prv_fail_manual_calibration(0U, "not stationary");
        prv_fail_manual_calibration(1U, "not stationary");
        pressure_calibration_reset(&guard_.calibration_a);
        pressure_calibration_reset(&guard_.calibration_b);
        return;
    }
    const bool feedback_valid = prv_calibration_feedback_is_valid(view);
    /* 桌面控制器故障不影响压力膜采样与空载基准，仅在首次遇到时提示校准继续执行。 */
    const bool desk_fault = view->desk->error_valid && view->desk->error_code != 0U;
    if (desk_fault && feedback_valid && !pressure_log_.desk_fault_calibration_logged) {
        pressure_log_.desk_fault_calibration_logged = true;
        APP_LOGI(TAG, "Pressure calibration continues during desk fault code=%u", (unsigned)view->desk->error_code);
    } else if (!desk_fault) {
        pressure_log_.desk_fault_calibration_logged = false;
    }
    if (!feedback_valid) {
        /* 诊断日志：限频记录反馈失效的具体原因与跨任务时间戳，确认是否存在未来时间戳导致无符号下溢。 */
        if (pressure_log_.last_feedback_log_ms == 0U || view->now_ms - pressure_log_.last_feedback_log_ms >= 1000U) {
            pressure_log_.last_feedback_log_ms                 = view->now_ms;
            const desk_snapshot_t             *desk            = view->desk;
            const keyboard_service_snapshot_t *keyboard        = view->keyboard;
            const int32_t                      keyboard_age_ms = (int32_t)(view->now_ms - keyboard->sampled_ms);
            APP_LOGI(
                TAG,
                "Pressure feedback invalid keyboard_online=%u keyboard_age_ms=%ld keyboard_fault=%u "
                "now_ms=%lu keyboard_sampled_ms=%lu desk_error_valid=%u desk_error_code=%u",
                (unsigned)keyboard->online, (long)keyboard_age_ms, (unsigned)keyboard->fault,
                (unsigned long)view->now_ms, (unsigned long)keyboard->sampled_ms, (unsigned)desk->error_valid,
                (unsigned)desk->error_code);
        }
        /* 反馈失效同样清零静止计时，恢复后需重新累计 5 s。 */
        if (guard_.stationary_idle_valid) {
            guard_.stationary_idle_valid = false;
            APP_LOGD(TAG, "Stationary idle timer cleared by invalid feedback");
        }
        prv_fail_manual_calibration(0U, "feedback unavailable");
        prv_fail_manual_calibration(1U, "feedback unavailable");
    } else if (!guard_.stationary_idle_valid) {
        /* 仅在反馈有效且静止空闲时启动计时，避免失效期间反复启停刷日志。 */
        guard_.stationary_idle_valid    = true;
        guard_.stationary_idle_since_ms = view->now_ms;
        APP_LOGD(TAG, "Stationary idle timer started at=%lu", (unsigned long)view->now_ms);
    }
    /* 越限候选在连续静止空闲满 5 s 后也允许自动收敛，未越限时保持即时跟踪。 */
    const bool converge_ready = guard_.stationary_idle_valid &&
                                view->now_ms - guard_.stationary_idle_since_ms >= PRESSURE_FILM_AUTO_CONVERGE_DELAY_MS;
    /* 越限门控按通道独立判断，避免某一路越限时阻止另一路正常跟踪基线。 */
    const uint8_t obstacle_mask = prv_obstacle_channel_mask();
    const bool    automatic_allowed_a =
        feedback_valid && (((obstacle_mask & APP_PRESSURE_CHANNEL_A_MASK) == 0U) || converge_ready);
    const bool automatic_allowed_b =
        feedback_valid && (((obstacle_mask & APP_PRESSURE_CHANNEL_B_MASK) == 0U) || converge_ready);
    if ((!automatic_allowed_a || !automatic_allowed_b) &&
        (pressure_log_.calibration_gate_log_ms == 0U ||
         view->now_ms - pressure_log_.calibration_gate_log_ms >= 1000U)) {
        /* 诊断日志：限频输出越限门控状态、静止计时进度与 A/B 候选窗口，定位 B 路长期不提交原因。 */
        pressure_log_.calibration_gate_log_ms = view->now_ms;
        const uint32_t idle_elapsed_ms =
            guard_.stationary_idle_valid ? view->now_ms - guard_.stationary_idle_since_ms : 0U;
        APP_LOGI(
            TAG,
            "Pressure auto calibration gated mask=%u delta=%u converge_ready=%u feedback_valid=%u "
            "stationary_valid=%u idle_elapsed_ms=%lu allow_a=%u allow_b=%u cand_a_count=%u "
            "cand_b_count=%u cand_a_span=%u cand_b_span=%u",
            (unsigned)obstacle_mask, (unsigned)guard_.delta_raw, (unsigned)converge_ready, (unsigned)feedback_valid,
            (unsigned)guard_.stationary_idle_valid, (unsigned long)idle_elapsed_ms, (unsigned)automatic_allowed_a,
            (unsigned)automatic_allowed_b, (unsigned)guard_.calibration_a.sample_count,
            (unsigned)guard_.calibration_b.sample_count,
            (unsigned)(guard_.calibration_a.sample_count != 0U
                           ? guard_.calibration_a.max_raw - guard_.calibration_a.min_raw
                           : 0U),
            (unsigned)(guard_.calibration_b.sample_count != 0U
                           ? guard_.calibration_b.max_raw - guard_.calibration_b.min_raw
                           : 0U));
    }
    const bool a_completed = prv_update_calibration(0U, view->now_ms);
    const bool b_completed = prv_update_calibration(1U, view->now_ms);

    prv_update_manual_calibration(0U, a_completed, view->now_ms);
    prv_update_manual_calibration(1U, b_completed, view->now_ms);
    if (a_completed && automatic_allowed_a) {
        pressure_calibration_commit(&guard_.calibration_a);
    }
    if (b_completed && automatic_allowed_b) {
        pressure_calibration_commit(&guard_.calibration_b);
    }
}

/* 采集一拍双路原始计数，并在采样缺口时清空滤波和候选。 */
static void prv_sample_once(uint32_t now_ms)
{
    pressure_sample_t sample = { .raw_a = -1, .raw_b = -1 };

    (void)pressure_runtime_.pressure_read(&sample);
    const uint32_t gap_ms = now_ms - guard_.sampled_ms;

    if (guard_.sampled_ms != 0U && (gap_ms == 0U || gap_ms > PRESSURE_FILM_SAMPLE_TIMEOUT_MS)) {
        pressure_calibration_reset(&guard_.calibration_a);
        pressure_calibration_reset(&guard_.calibration_b);
        pressure_signal_reset(&guard_.signal_a);
        pressure_signal_reset(&guard_.signal_b);
    }
    pressure_signal_update(&guard_.signal_a, sample.raw_a);
    pressure_signal_update(&guard_.signal_b, sample.raw_b);
    guard_.sampled_ms = now_ms;
}

/* 返回当前保护阶段名称。 */
static const char *prv_phase_name(pressure_phase_t phase)
{
    switch (phase) {
    case APP_PRESSURE_PHASE_IDLE:
        return "idle";
    case APP_PRESSURE_PHASE_RETRACTING:
        return "retracting";
    case APP_PRESSURE_PHASE_STOPPING_TRAY:
        return "stopping_tray";
    case APP_PRESSURE_PHASE_FAILED:
        return "failed";
    default:
        return "unknown";
    }
}

/** @brief 仅在 Control 上下文读取保护/手动校准事务状态。 */
bool pressure_guard_maintenance_safe(void)
{
    return pressure_runtime_.is_started && guard_.transaction.phase == APP_PRESSURE_PHASE_IDLE &&
           !guard_.manual_a.active && !guard_.manual_b.active;
}

/* 周期输出原始值、滤波值、基准和阶段，便于实机标定与验收。 */
static void prv_log_status(uint32_t now_ms)
{
    if (now_ms - pressure_log_.report_ms < PRESSURE_FILM_REPORT_PERIOD_MS) {
        return;
    }
    pressure_log_.report_ms  = now_ms;
    const int32_t baseline_a = guard_.calibration_a.ready ? (int32_t)guard_.calibration_a.baseline_raw : -1;
    const int32_t baseline_b = guard_.calibration_b.ready ? (int32_t)guard_.calibration_b.baseline_raw : -1;

    APP_LOGI(
        TAG, "Pressure raw_a=%ld raw_b=%ld filtered_a=%ld filtered_b=%ld base_a=%ld base_b=%ld delta=%u phase=%s",
        (long)guard_.signal_a.raw, (long)guard_.signal_b.raw, (long)prv_filtered_raw(0U), (long)prv_filtered_raw(1U),
        (long)baseline_a, (long)baseline_b, (unsigned)guard_.delta_raw, prv_phase_name(guard_.transaction.phase));
}

/* 触发保护：双轴场景下发原生遇阻回退，桌板单独场景只急停小桌板；回落记录触发方向供回退生效判定。 */
static void prv_start_transaction(
    const pressure_guard_view_t *view, uint8_t trigger_mask, bool stop_both, pressure_guard_action_t *action)
{
    prv_fail_manual_calibration(0U, "protection triggered");
    prv_fail_manual_calibration(1U, "protection triggered");
    pressure_calibration_reset(&guard_.calibration_a);
    pressure_calibration_reset(&guard_.calibration_b);
    guard_.stationary_idle_valid = false;
    pressure_transaction_start(
        &guard_.transaction,
        &(pressure_transaction_request_t){ .view = view, .trigger_mask = trigger_mask, .stop_both = stop_both },
        action);
}

/* 结束保护事务，记录停止边界并按实际停止轴设置重新准入屏蔽。 */

/* 保护无法完成时保持急停，进入可恢复失败态并记录恢复检查起点。 */

/* 双轴保护改为原生遇阻回退：确认回退生效后等待桌高稳定，再结束事务。 */

/* 仅桌板保护：周期急停并等待真实位置稳定 300 ms，三秒超时进入失败锁存。 */

/* 失败态持续急停并每秒检查恢复条件；满足后回到空闲且不自动回升。 */

/* 判断命令是否会启动运动或解除运动故障。 */
static bool prv_command_is_motion(const app_command_t *command)
{
    switch (command->type) {
    case APP_CMD_DESK_UP:
    case APP_CMD_DESK_DOWN:
        return command->bool_value;
    case APP_CMD_DESK_HEIGHT:
    case APP_CMD_DESK_MEMORY_RUN:
    case APP_CMD_DESK_GEAR_RUN:
    case APP_CMD_KEYBOARD_POSITION:
    case APP_CMD_KEYBOARD_HOME:
    case APP_CMD_KEYBOARD_CLEAR_FAULT:
        return true;
    /* 升降联动命令已从主线移除，此处只保留随动开关。 */
    case APP_CMD_FOLLOW_SET:
        return command->bool_value;
    default:
        return false;
    }
}

/* 判断命令是否为用户停止或取消动作；布尔上升/下降为 false 时也是停止。 */
static bool prv_command_is_stop(const app_command_t *command)
{
    switch (command->type) {
    case APP_CMD_DESK_STOP:
    case APP_CMD_DESK_EMERGENCY_STOP:
    case APP_CMD_KEYBOARD_STOP:
    case APP_CMD_KEYBOARD_EMERGENCY_STOP:
    case APP_CMD_DESK_GEAR_CANCEL:
        return true;
    case APP_CMD_DESK_UP:
    case APP_CMD_DESK_DOWN:
        return !command->bool_value;
    default:
        return false;
    }
}

/* 在保护期间记录需要取消回升的停止命令，或拒绝新的运动命令。 */
bool pressure_guard_blocks_command(const app_command_t *command)
{
    if (!pressure_runtime_.is_started || command == NULL) {
        return false;
    }
    if (guard_.transaction.phase == APP_PRESSURE_PHASE_IDLE) {
        if (prv_command_is_motion(command)) {
            pressure_calibration_reset(&guard_.calibration_a);
            pressure_calibration_reset(&guard_.calibration_b);
        }
        return false;
    }
    if (prv_command_is_stop(command)) {
        guard_.transaction.force_stop_requested = true;
        APP_LOGD(TAG, "Stop command requested pressure raise cancellation");
        return false;
    }
    const bool blocked = prv_command_is_motion(command);

    if (blocked) {
        APP_LOGW(
            TAG, "Command blocked by pressure protection type=%u phase=%s", (unsigned)command->type,
            prv_phase_name(guard_.transaction.phase));
    }
    return blocked;
}

/* 新受理运动命令解除对应轴屏蔽；配置、查询和停止命令不解除。 */
void pressure_guard_note_motion(const app_command_t *command, const desk_snapshot_t *desk)
{
    (void)desk;
    if (pressure_runtime_.is_started)
        pressure_transaction_note_motion(&guard_.transaction, command);
}

/* 仅切换越限保护开关，采样、滤波、遥测和基准校准不受影响，已进入的保护事务继续完成。 */
void pressure_guard_set_protection_enabled(bool protection_enabled)
{
    if (!pressure_runtime_.is_started || guard_.protection_enabled == protection_enabled) {
        return;
    }
    guard_.protection_enabled = protection_enabled;
    /* 恢复前清空连续越限候选，确保恢复后重新累计确认采样。 */
    guard_.trigger_candidate_mask = 0U;
    guard_.trigger_confirm_count  = 0U;
    APP_LOGI(TAG, "Pressure protection temporary switch enabled=%u", (unsigned)protection_enabled);
}

/* 波形取值保持在原采样拍内位置，推进保护/校准后再与事务证据一次发布。 */
static pressure_guard_snapshot_t prv_capture_waveform(void)
{
    const int32_t             filtered_a = prv_filtered_raw(0U);
    const int32_t             filtered_b = prv_filtered_raw(1U);
    pressure_guard_snapshot_t telemetry  = {
         .raw_a          = pressure_raw_present(guard_.signal_a.raw) ? (int16_t)guard_.signal_a.raw : -1,
         .raw_b          = pressure_raw_present(guard_.signal_b.raw) ? (int16_t)guard_.signal_b.raw : -1,
         .filtered_a_raw = filtered_a >= 0 ? (int16_t)filtered_a : -1,
         .filtered_b_raw = filtered_b >= 0 ? (int16_t)filtered_b : -1,
         .baseline_a_raw =
            !guard_.manual_a.active && guard_.calibration_a.ready ? (int16_t)guard_.calibration_a.baseline_raw : -1,
         .baseline_b_raw =
            !guard_.manual_b.active && guard_.calibration_b.ready ? (int16_t)guard_.calibration_b.baseline_raw : -1,
         .delta_raw = guard_.delta_raw,
    };

    return telemetry;
}

/* 证据取自本拍已推进完成的状态，而不是推测的下一阶段。 */
static void prv_publish_telemetry(pressure_guard_snapshot_t *telemetry, uint32_t now_ms)
{
    telemetry->diagnostic = (pressure_diagnostic_t){
        .phase                     = guard_.transaction.phase,
        .last_failure              = guard_.transaction.last_failure,
        .last_failure_ms           = guard_.transaction.last_failure_ms,
        .last_failure_trigger_mask = guard_.transaction.last_failure_trigger_mask,
        .sample_age_ms             = now_ms - guard_.sampled_ms,
        .trigger_mask              = guard_.transaction.trigger_mask,
        .rearm_mask                = guard_.transaction.rearm_mask,
        .candidate_mask            = guard_.trigger_candidate_mask,
        .confirm_count             = guard_.trigger_confirm_count,
        .calibrating_mask          = (uint8_t)((guard_.manual_a.active ? APP_PRESSURE_CHANNEL_A_MASK : 0U) |
                                      (guard_.manual_b.active ? APP_PRESSURE_CHANNEL_B_MASK : 0U)),
        .baseline_ready_mask       = (uint8_t)((guard_.calibration_a.ready ? APP_PRESSURE_CHANNEL_A_MASK : 0U) |
                                         (guard_.calibration_b.ready ? APP_PRESSURE_CHANNEL_B_MASK : 0U)),
        .sample_present_mask       = prv_present_mask(),
        .started                   = true,
        .protection_enabled        = guard_.protection_enabled,
        .sample_fresh              = prv_pressure_sample_is_fresh(now_ms),
    };

    osal_critical_enter(&pressure_view_.telemetry_lock);
    pressure_view_.telemetry = *telemetry;
    osal_critical_exit(&pressure_view_.telemetry_lock);
}

/* 从 NVS 加载触发偏差；无记录或越界值回退到默认档位并记录原因。 */
static uint16_t prv_restore_delta(uint16_t stored_raw, app_status_t error)
{
    if (error != APP_OK || stored_raw < APP_PRESSURE_DELTA_MIN_RAW || stored_raw > APP_PRESSURE_DELTA_MAX_RAW) {
        APP_LOGW(
            TAG, "Pressure delta in NVS invalid error=%d stored=%u, fallback to default", (int)error,
            (unsigned)stored_raw);
        return PRESSURE_FILM_DELTA_RAW;
    }
    return stored_raw;
}

/* 档位换算为触发偏差后立即写 NVS；保存失败时保持旧偏差并返回错误。 */
app_status_t pressure_guard_prepare_level(uint8_t level, uint16_t *delta)
{
    if (delta == NULL) {
        return APP_ERR_INVALID_ARG;
    }
    *delta = pressure_level_delta_raw(level);
    if (*delta == 0U) {
        return APP_ERR_INVALID_ARG;
    }
    return pressure_runtime_.is_started ? APP_OK : APP_ERR_INVALID_STATE;
}

void pressure_guard_apply_saved_level(uint16_t delta)
{
    /* 只从 Control 的 durable-success continuation 调用；失败不改变保护阈值。 */
    guard_.delta_raw = delta;
    APP_LOGI(TAG, "Persisted pressure delta applied delta=%u", (unsigned)delta);
}

/* 受理单路手动空载校准；只在空闲且该路未校准时接受，结果由 tick 推进并写入遥测。 */
app_status_t pressure_guard_calibrate(uint8_t channel_index)
{
    if (channel_index > 1U) {
        return APP_ERR_INVALID_ARG;
    }
    if (!pressure_runtime_.is_started || guard_.transaction.phase != APP_PRESSURE_PHASE_IDLE) {
        return APP_ERR_INVALID_STATE;
    }
    pressure_film_manual_calibration_t *manual = prv_manual_calibration_state(channel_index);

    if (manual->active) {
        return APP_ERR_INVALID_STATE;
    }
    pressure_calibration_reset(prv_calibration_state(channel_index));
    *manual = (pressure_film_manual_calibration_t){ .active = true };
    APP_LOGI(TAG, "Pressure calibration requested channel=%s", prv_channel_name(channel_index));
    return APP_OK;
}

/* 读取遥测快照；自旋锁拷贝保证协议任务读到一组一致的波形数据。 */
void pressure_guard_snapshot(pressure_guard_snapshot_t *snapshot)
{
    if (snapshot == NULL) {
        return;
    }
    osal_critical_enter(&pressure_view_.telemetry_lock);
    *snapshot = pressure_view_.telemetry;
    osal_critical_exit(&pressure_view_.telemetry_lock);
}

/* 推进保护、触发确认及校准；本函数返回后再发布同一拍观测。 */
static void prv_step_guard(const pressure_guard_view_t *view, bool sample_updated, pressure_guard_action_t *action)
{
    const uint32_t now_ms = view->now_ms;
    if (guard_.transaction.phase == APP_PRESSURE_PHASE_IDLE) {
        pressure_transaction_observe_idle(&guard_.transaction, view);
        const uint8_t raw_trigger_mask = prv_obstacle_channel_mask();
        /* 临时关闭期间只屏蔽越限触发确认，采样、滤波、遥测和基准校准继续运行。 */
        const uint8_t trigger_mask =
            guard_.protection_enabled ? prv_confirm_trigger_mask(raw_trigger_mask, sample_updated) : 0U;
        const bool desk_moving_allowed =
            (guard_.transaction.rearm_mask & PRESSURE_FILM_REARM_DESK_MASK) == 0U && view->desk->moving;
        /* 手动升降用受理方向立即判定，定高与记忆位由真实高度趋势补足方向。 */
        const bool descending =
            desk_moving_allowed &&
            (view->desk->moving_down || (!view->desk->moving_up && guard_.transaction.trend_descending));
        const bool ascending =
            desk_moving_allowed &&
            (view->desk->moving_up || (!view->desk->moving_down && guard_.transaction.trend_ascending));
        /* 伸出阈值改为枚举常量，超过 50 mm 才判定为小桌板伸出。 */
        const bool extended = isfinite(view->keyboard->position_mm) &&
                              view->keyboard->position_mm > (float)PRESSURE_FILM_TRAY_EXTENDED_MM;
        /* 下降与上顶采用完全一致的规则：桌面在运动且小桌板伸出即双轴回退。 */
        const bool stop_both   = (descending || ascending) && extended;
        const bool tray_moving = (guard_.transaction.rearm_mask & PRESSURE_FILM_REARM_TRAY_MASK) == 0U &&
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
    /* 非空闲阶段不累计触发确认，避免保护结束后沿用旧计数立即再次触发。 */
    guard_.trigger_candidate_mask            = 0U;
    guard_.trigger_confirm_count             = 0U;
    const pressure_transaction_input_t input = { .view = view, .pressure_fresh = prv_pressure_sample_is_fresh(now_ms) };
    pressure_transaction_step(&guard_.transaction, &input, action);
}

/* 推进一次采样和保护状态机；控制任务每 10 ms 调用，内部按 10 ms 采样。 */
void pressure_guard_tick(const pressure_guard_view_t *view, pressure_guard_action_t *action)
{
    if (action == NULL) {
        return;
    }
    *action = (pressure_guard_action_t){ 0 };
    if (!pressure_runtime_.is_started || view == NULL || view->desk == NULL || view->keyboard == NULL) {
        return;
    }
    const uint32_t now_ms         = view->now_ms;
    bool           sample_updated = false;

    if (guard_.last_sample_try_ms == 0U || now_ms - guard_.last_sample_try_ms >= PRESSURE_FILM_SAMPLE_PERIOD_MS) {
        guard_.last_sample_try_ms = now_ms;
        prv_sample_once(now_ms);
        sample_updated = true;
    }
    prv_log_status(now_ms);
    pressure_guard_snapshot_t telemetry = prv_capture_waveform();

    prv_step_guard(view, sample_updated, action);
    prv_publish_telemetry(&telemetry, now_ms);
}

/* 启动保护组件；从 NVS 恢复触发偏差，仅初始化静态状态，不创建任何资源。 */
app_status_t pressure_guard_start(pressure_read_t read, uint16_t stored_raw, app_status_t restore_error)
{
    if (pressure_runtime_.is_started) {
        return APP_OK;
    }
    if (!read) {
        return APP_ERR_INVALID_ARG;
    }
    pressure_runtime_.pressure_read = read;
    guard_                          = (pressure_film_guard_state_t){
                                 .signal_a           = { .filtered_q8 = -1, .history = { -1, -1, -1, -1 }, .raw = -1 },
                                 .signal_b           = { .filtered_q8 = -1, .history = { -1, -1, -1, -1 }, .raw = -1 },
                                 .delta_raw          = prv_restore_delta(stored_raw, restore_error),
                                 .transaction        = { .phase = APP_PRESSURE_PHASE_IDLE },
                                 .protection_enabled = true,
    };
    pressure_log_.report_ms              = 0U;
    pressure_log_.last_stationary_log_ms = 0U;
    pressure_log_.last_feedback_log_ms   = 0U;
    osal_critical_enter(&pressure_view_.telemetry_lock);
    pressure_view_.telemetry = (pressure_guard_snapshot_t){
        .raw_a          = -1,
        .raw_b          = -1,
        .filtered_a_raw = -1,
        .filtered_b_raw = -1,
        .baseline_a_raw = -1,
        .baseline_b_raw = -1,
        .delta_raw      = guard_.delta_raw,
        .diagnostic     = { .sample_age_ms = UINT32_MAX, .started = true, .protection_enabled = true },
    };
    osal_critical_exit(&pressure_view_.telemetry_lock);
    pressure_runtime_.is_started = true;
    /* 启动日志带出采样周期和基准候选窗口时长，便于现场确认频率配置。 */
    APP_LOGI(
        TAG, "Pressure guard started delta=%u level=%u sample_ms=%u baseline_window_ms=%u", (unsigned)guard_.delta_raw,
        (unsigned)pressure_level_from_delta_raw(guard_.delta_raw), (unsigned)PRESSURE_FILM_SAMPLE_PERIOD_MS,
        (unsigned)(PRESSURE_FILM_SAMPLE_PERIOD_MS * PRESSURE_FILM_CALIBRATION_SAMPLES));
    return APP_OK;
}

/* 停止保护组件并丢弃基准、候选、滤波和事务状态；NVS 中的档位保留。 */
void pressure_guard_stop(void)
{
    guard_                               = (pressure_film_guard_state_t){ 0 };
    pressure_log_.report_ms              = 0U;
    pressure_log_.last_stationary_log_ms = 0U;
    pressure_log_.last_feedback_log_ms   = 0U;
    pressure_runtime_.is_started         = false;
    /* 生命周期结束后旧波形字段保持原行为，仅将诊断标记为已停机。 */
    osal_critical_enter(&pressure_view_.telemetry_lock);
    pressure_view_.telemetry.diagnostic = (pressure_diagnostic_t){ .sample_age_ms = UINT32_MAX };
    osal_critical_exit(&pressure_view_.telemetry_lock);
}
