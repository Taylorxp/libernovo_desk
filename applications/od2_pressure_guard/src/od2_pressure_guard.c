/**
 * @file od2_pressure_guard.c
 * @brief 实现压力膜双路采样、空载基准、越限判定、急停与原生遇阻回退保护。
 */
#include "od2_pressure_guard.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>

#include "app_log.h"
#include "bsp_pressure_film.h"
#include "freertos/FreeRTOS.h"
#include "nvs.h"
#include "od2_board.h"

/** 压力膜保护参数；delta 沿用参考工程默认值，最终值需实机标定。 */
enum {
    PRESSURE_FILM_SAMPLE_PERIOD_MS = 10,              /**< 控制任务实际采样周期，单位 ms；与 10 ms 控制拍对齐。 */
    PRESSURE_FILM_REPORT_PERIOD_MS = 1000,            /**< 诊断日志周期，单位 ms。 */
    PRESSURE_FILM_FILTER_SCALE = 256,                 /**< Q8 一阶低通定点缩放。 */
    PRESSURE_FILM_FILTER_DIVISOR = 2,                 /**< 一阶低通分频系数，对应 alpha=0.5。 */
    PRESSURE_FILM_MEDIAN_HISTORY_COUNT = 6,           /**< 7 帧中值滤波保存的历史帧数，可剔除连续 3 帧毛刺。 */
    PRESSURE_FILM_TRIGGER_CONFIRM_SAMPLES = 3,        /**< 连续越限确认采样点数，约 30 ms，用于剔除短脉冲毛刺。 */
    PRESSURE_FILM_CALIBRATION_SAMPLES = 10,           /**< 空载候选连续样本数。 */
    PRESSURE_FILM_CALIBRATION_RETAINED = 8,           /**< 去一高一低后保留的样本数。 */
    PRESSURE_FILM_CALIBRATION_SPAN_A_RAW = 128,       /**< A 路候选窗口允许极差。 */
    PRESSURE_FILM_CALIBRATION_SPAN_B_RAW = 256,       /**< B 路候选窗口允许极差。 */
    PRESSURE_FILM_RAW_MAX = 4095,                     /**< 12-bit ADC 满量程计数。 */
    PRESSURE_FILM_TRIGGER_LIMIT_MIN_RAW = 5,          /**< 触发上下限最小有效阈值，避开 ADC 0 饱和边界。 */
    PRESSURE_FILM_TRIGGER_LIMIT_MAX_RAW = 4085,       /**< 触发上下限最大有效阈值，避开 ADC 4095 饱和边界。 */
    PRESSURE_FILM_DELTA_RAW = 400,                    /**< 默认触发绝对偏差，单位 ADC 计数。 */
    PRESSURE_FILM_SAMPLE_TIMEOUT_MS = 500,            /**< 保护采样允许最大年龄。 */
    PRESSURE_FILM_FEEDBACK_TIMEOUT_MS = 500,          /**< 位置反馈允许最大年龄。 */
    PRESSURE_FILM_STATIC_DESK_TIMEOUT_MS = 6000,      /**< 桌面静止时允许的桌高帧年龄，单位 ms。 */
    PRESSURE_FILM_FAILED_RETRY_MS = 1000,             /**< 失败态恢复条件检查周期，单位 ms。 */
    PRESSURE_FILM_CALIBRATION_DESK_TIMEOUT_MS = 6000, /**< 候选累计允许桌高年龄。 */
    PRESSURE_FILM_AUTO_CONVERGE_DELAY_MS = 5000,      /**< 静止空闲允许越限自动收敛的延时，单位 ms。 */
    PRESSURE_FILM_MANUAL_CALIBRATION_TIMEOUT_MS = 2000, /**< 单路手动校准超时，单位 ms。 */
    PRESSURE_FILM_STOP_STABLE_MS = 300,               /**< 小桌板停稳确认时间。 */
    PRESSURE_FILM_STOP_TIMEOUT_MS = 3000,             /**< 小桌板停车超时。 */
    PRESSURE_FILM_STOP_RETRY_MS = 500,                /**< 急停输出重发周期。 */
    PRESSURE_FILM_RETRACT_TIMEOUT_MS = 6000,          /**< 原生遇阻回退总时限，单位 ms。 */
    PRESSURE_FILM_RETRACT_START_WINDOW_MS = 2500,     /**< 回退生效观察窗口，超时判定指令未生效。 */
    PRESSURE_FILM_RETRACT_STABLE_MS = 300,            /**< 回退后桌高稳定确认时间，单位 ms。 */
    PRESSURE_FILM_RETRACT_STILL_MM = 1,               /**< 桌高变化不超过该值视为静止，单位 mm。 */
    PRESSURE_FILM_TRAY_EXTENDED_MM = 50,              /**< 小桌板伸出判定阈值：超过该值视为伸出，单位 mm。 */
    PRESSURE_FILM_REARM_DESK_MASK = 1U << 0,          /**< 桌面重新准入屏蔽位。 */
    PRESSURE_FILM_REARM_TRAY_MASK = 1U << 1,          /**< 小桌板重新准入屏蔽位。 */
};

/* 压力膜防撞档位的 NVS 持久化：独立命名空间只保存触发偏差原始值。 */
#define PRESSURE_FILM_NVS_NAMESPACE "od2_press"
#define PRESSURE_FILM_NVS_KEY_DELTA  "delta"

/** 小桌板停稳位置容差，单位 mm。 */
static const float s_tray_still_mm = 0.1F;

static const char *TAG = "pressure_guard";

/** 压力保护事务阶段。 */
typedef enum pressure_film_phase {
    PRESSURE_FILM_PHASE_IDLE = 0,        /**< 未触发保护。 */
    PRESSURE_FILM_PHASE_RETRACTING,      /**< 已下发原生遇阻回退，等待控制器回退并停稳。 */
    PRESSURE_FILM_PHASE_STOPPING_TRAY,   /**< 仅急停小桌板并等待停稳。 */
    PRESSURE_FILM_PHASE_FAILED,          /**< 保护无法完成，保持急停并锁存。 */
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
    bool stable_ready;          /**< 最近完整候选可消费，饱和候选是否提交由基准状态决定。 */
} pressure_film_calibration_t;

/** 单路手动空载校准状态，与自动基准候选窗口并行。 */
typedef struct pressure_film_manual_calibration {
    uint32_t started_ms; /**< 校准窗口起点，0 表示等待首个控制拍。 */
    bool active;         /**< 手动校准进行中。 */
} pressure_film_manual_calibration_t;

/** 压力膜保护组件的静态状态。 */
typedef struct pressure_film_guard_state {
    pressure_film_calibration_t calibration_a; /**< A 路基准与候选。 */
    pressure_film_calibration_t calibration_b; /**< B 路基准与候选。 */
    pressure_film_manual_calibration_t manual_a; /**< A 路手动校准状态。 */
    pressure_film_manual_calibration_t manual_b; /**< B 路手动校准状态。 */
    int32_t filtered_a_q8;                     /**< A 路 Q8 滤波值，-1 无效。 */
    int32_t filtered_b_q8;                     /**< B 路 Q8 滤波值，-1 无效。 */
    int32_t median_a_history[PRESSURE_FILM_MEDIAN_HISTORY_COUNT]; /**< A 路中值历史原始计数，-1 无效。 */
    int32_t median_b_history[PRESSURE_FILM_MEDIAN_HISTORY_COUNT]; /**< B 路中值历史原始计数，-1 无效。 */
    int32_t raw_a;                             /**< 最近 A 路计数，-1 无效。 */
    int32_t raw_b;                             /**< 最近 B 路计数，-1 无效。 */
    uint32_t sampled_ms;                       /**< 最近采样时刻。 */
    uint32_t last_sample_try_ms;               /**< 最近一次采样尝试时刻。 */
    uint32_t report_ms;                        /**< 最近诊断日志时刻。 */
    uint32_t trigger_ms;                       /**< 触发或结束边界时刻。 */
    uint32_t phase_started_ms;                 /**< 当前阶段起点时刻。 */
    uint32_t last_stop_emit_ms;                /**< 最近急停输出时刻。 */
    uint32_t last_recover_check_ms;            /**< 失败态最近一次恢复条件检查时刻。 */
    uint32_t trend_sampled_ms;                 /**< 最近参与趋势计算的桌高帧时刻。 */
    uint32_t tray_still_since_ms;              /**< 小桌板停稳窗口起点。 */
    uint32_t tray_still_sampled_ms;            /**< 小桌板停稳窗口最近帧时刻。 */
    uint32_t desk_still_since_ms;              /**< 回退后桌高稳定窗口起点。 */
    uint32_t stationary_idle_since_ms;         /**< 连续静止且控制空闲的起点，用于越限自动收敛计时。 */
    int32_t trend_height_mm;                   /**< 趋势计算中的上一有效桌高。 */
    int32_t retract_start_mm;                  /**< 触发瞬间桌高，用于判定回退是否生效。 */
    int32_t desk_still_height_mm;              /**< 回退阶段稳定窗口参考桌高，单位 mm。 */
    float tray_still_pos_mm;                   /**< 停稳窗口起点位置，单位 mm。 */
    uint16_t delta_raw;                        /**< 本路触发绝对偏差。 */
    pressure_film_phase_t phase;               /**< 当前保护阶段。 */
    uint8_t trigger_mask;                      /**< 触发通道位，位 0 为 A、位 1 为 B。 */
    uint8_t trigger_candidate_mask;            /**< 当前连续越限的候选通道位。 */
    uint8_t trigger_confirm_count;             /**< 候选通道已连续越限的采样点数。 */
    uint8_t rearm_mask;                        /**< 结束后等待新运动的轴屏蔽位。 */
    bool trend_valid;                          /**< 已有可用于趋势比较的桌高。 */
    bool trend_descending;                     /**< 最近两帧真实桌高下降。 */
    bool trend_ascending;                      /**< 最近两帧真实桌高上升，用于上顶判定。 */
    bool retract_expected_down;                /**< 本次回退由上升触发，期待桌高反向下降。 */
    bool stationary_idle_valid;                /**< 已建立连续静止空闲计时，允许越限自动收敛判定。 */
    bool tray_still_valid;                     /**< 已建立小桌板停稳窗口。 */
    bool desk_still_valid;                     /**< 已建立回退后桌高稳定窗口。 */
    bool retract_start_valid;                  /**< 触发瞬间桌高有效，可用作回退基准。 */
    bool stop_desk;                            /**< 本次事务同时停止桌面。 */
    bool force_stop_requested;                 /**< 停止命令请求取消回升。 */
    bool protection_enabled;                   /**< 越限保护开关，关闭时仅屏蔽触发保护。 */
    uint32_t last_stationary_log_ms;           /**< 最近一次因运动或控制非空闲清零静止计时的日志时刻。 */
    uint32_t last_feedback_log_ms;             /**< 最近一次因反馈无效清零静止计时的日志时刻。 */
} pressure_film_guard_state_t;

static pressure_film_guard_state_t s_guard;
static bool s_is_started;
/* 记录候选窗口重置与越限门控日志的上次打印时刻，用于限频避免刷屏。 */
static uint32_t s_calibration_reset_log_ms;
static uint32_t s_calibration_gate_log_ms;
/* 记录触发阈值发生钳位时的上次日志时刻，避免高频重复打印。 */
static uint32_t s_trigger_limit_clamp_log_ms;
/* 记录桌面故障期间继续校准是否已打印，避免每次采样重复输出。 */
static bool s_desk_fault_calibration_logged;

/* 遥测快照：控制任务写入、协议任务读取，用自旋锁保证跨任务一致性；
 * 静态初值按“尚未取得/未建立”初始化，避免组件未启动时上报出 0 计数。 */
static od2_pressure_guard_snapshot_t s_telemetry = {
    .raw_a = -1,
    .raw_b = -1,
    .filtered_a_raw = -1,
    .filtered_b_raw = -1,
    .baseline_a_raw = -1,
    .baseline_b_raw = -1,
};
static portMUX_TYPE s_telemetry_lock = portMUX_INITIALIZER_UNLOCKED;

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

/* 返回 6 帧历史与当前帧共 7 个有效原始计数的中值，用于剔除连续 3 帧以内的脉冲毛刺。 */
static int32_t prv_median7(const int32_t *history, int32_t raw)
{
    int32_t values[PRESSURE_FILM_MEDIAN_HISTORY_COUNT + 1U];
    for (size_t i = 0U; i < PRESSURE_FILM_MEDIAN_HISTORY_COUNT; ++i) {
        values[i] = history[i];
    }
    values[PRESSURE_FILM_MEDIAN_HISTORY_COUNT] = raw;
    for (size_t i = 1U; i <= PRESSURE_FILM_MEDIAN_HISTORY_COUNT; ++i) {
        const int32_t current = values[i];
        size_t j = i;
        while (j > 0U && values[j - 1U] > current) {
            values[j] = values[j - 1U];
            --j;
        }
        values[j] = current;
    }
    return values[PRESSURE_FILM_MEDIAN_HISTORY_COUNT / 2U];
}

/* 更新单路 7 帧中值窗口；采样无效或窗口未填满时直接透传当前值。 */
static int32_t prv_update_median(int32_t *history, int32_t raw)
{
    bool window_ready = prv_raw_is_present(raw);
    for (size_t i = 0U; i < PRESSURE_FILM_MEDIAN_HISTORY_COUNT; ++i) {
        if (!prv_raw_is_present(history[i])) {
            window_ready = false;
        }
    }
    if (!window_ready) {
        for (size_t i = 0U; i < PRESSURE_FILM_MEDIAN_HISTORY_COUNT; ++i) {
            history[i] = raw;
        }
        return raw;
    }
    const int32_t median_raw = prv_median7(history, raw);
    for (size_t i = 0U; i + 1U < PRESSURE_FILM_MEDIAN_HISTORY_COUNT; ++i) {
        history[i] = history[i + 1U];
    }
    history[PRESSURE_FILM_MEDIAN_HISTORY_COUNT - 1U] = raw;
    return median_raw;
}

/* 更新单路 Q8 一阶低通（alpha=0.5）；首值直接建立状态，失败立即失效。 */
static int32_t prv_update_filter(int32_t previous_q8, int32_t raw)
{
    if (!prv_raw_is_present(raw)) {
        return -1;
    }
    const int32_t next_q8 = raw * PRESSURE_FILM_FILTER_SCALE;
    return previous_q8 < 0 ? next_q8
                           : previous_q8 + (next_q8 - previous_q8) / PRESSURE_FILM_FILTER_DIVISOR;
}

/* 清空单路候选窗口，但保留已经确认的空载基准。 */
static void prv_reset_calibration(pressure_film_calibration_t *calibration)
{
    const uint16_t baseline_raw = calibration->baseline_raw;
    const bool ready = calibration->ready;

    *calibration = (pressure_film_calibration_t){ .baseline_raw = baseline_raw, .ready = ready };
}

/* 通道索引对应的日志名称。 */
static const char *prv_channel_name(uint8_t channel_index)
{
    return channel_index == 0U ? "a" : "b";
}

/* 取通道对应的空载基准与候选窗口。 */
static pressure_film_calibration_t *prv_calibration_state(uint8_t channel_index)
{
    return channel_index == 0U ? &s_guard.calibration_a : &s_guard.calibration_b;
}

/* 取通道对应的手动校准状态。 */
static pressure_film_manual_calibration_t *prv_manual_calibration_state(uint8_t channel_index)
{
    return channel_index == 0U ? &s_guard.manual_a : &s_guard.manual_b;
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

/* 判断小桌板位置帧是否可用于停稳确认；按带符号差值容忍另一任务晚 1~2 ms 写入的未来时间戳。 */
static bool prv_keyboard_feedback_is_fresh(const od2_keyboard_snapshot_t *keyboard, uint32_t now_ms)
{
    if (keyboard == NULL || !keyboard->online || !keyboard->origin_valid) {
        return false;
    }
    if (!isfinite(keyboard->position_mm)) {
        return false;
    }
    const int32_t age_ms = (int32_t)(now_ms - keyboard->sampled_ms);
    /* 未来时间戳说明快照刚被另一任务刷新，按 0 年龄处理，避免无符号下溢误判断线。 */
    return age_ms < 0 || age_ms <= (int32_t)PRESSURE_FILM_FEEDBACK_TIMEOUT_MS;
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
    const int32_t delta_raw = (int32_t)s_guard.delta_raw;
    const int32_t raw_lower = baseline_raw - delta_raw;
    const int32_t raw_upper = baseline_raw + delta_raw;
    const int32_t lower = (int32_t)prv_trigger_limit_clamp(raw_lower);
    const int32_t upper = (int32_t)prv_trigger_limit_clamp(raw_upper);
    const bool over_limit = filtered < lower || filtered > upper;

    if ((raw_lower != lower || raw_upper != upper) &&
        (s_trigger_limit_clamp_log_ms == 0U || s_guard.sampled_ms - s_trigger_limit_clamp_log_ms >= 1000U)) {
        s_trigger_limit_clamp_log_ms = s_guard.sampled_ms;
        APP_LOGI(TAG,
                 "Pressure trigger limit clamped channel=%s baseline=%ld delta=%u raw_lower=%ld raw_upper=%ld "
                 "lower=%ld upper=%ld filtered=%ld over_limit=%u",
                 prv_channel_name(channel_index), (long)baseline_raw, (unsigned)s_guard.delta_raw,
                 (long)raw_lower, (long)raw_upper, (long)lower, (long)upper, (long)filtered,
                 (unsigned)over_limit);
    }
    return over_limit;
}

/* 比较两路滤波值与各自钳位后的上下限，返回越限通道位。 */
static uint8_t prv_obstacle_channel_mask(void)
{
    uint8_t mask = 0U;

    if (prv_channel_over_limit(0U, prv_filtered_raw(0U))) {
        mask |= BSP_PRESSURE_FILM_CHANNEL_A_MASK;
    }
    if (prv_channel_over_limit(1U, prv_filtered_raw(1U))) {
        mask |= BSP_PRESSURE_FILM_CHANNEL_B_MASK;
    }
    return mask;
}

/* 按 10 ms 采样点累计连续越限帧数；通道组合变化或恢复未越限时重新计数。 */
static uint8_t prv_confirm_trigger_mask(uint8_t raw_mask, bool sample_updated)
{
    if (!sample_updated) {
        return s_guard.trigger_confirm_count >= PRESSURE_FILM_TRIGGER_CONFIRM_SAMPLES
                   ? s_guard.trigger_candidate_mask
                   : 0U;
    }
    if (raw_mask == 0U) {
        s_guard.trigger_candidate_mask = 0U;
        s_guard.trigger_confirm_count = 0U;
        return 0U;
    }
    if (raw_mask != s_guard.trigger_candidate_mask) {
        s_guard.trigger_candidate_mask = raw_mask;
        s_guard.trigger_confirm_count = 1U;
        APP_LOGD(TAG, "Pressure trigger candidate mask=%u", (unsigned)raw_mask);
        return 0U;
    }
    if (s_guard.trigger_confirm_count < PRESSURE_FILM_TRIGGER_CONFIRM_SAMPLES) {
        ++s_guard.trigger_confirm_count;
    }
    return s_guard.trigger_confirm_count >= PRESSURE_FILM_TRIGGER_CONFIRM_SAMPLES
               ? s_guard.trigger_candidate_mask
               : 0U;
}

/* 累积单路 10 点稳定窗口并生成去一高一低的均值候选；新膜满量程空载也允许形成候选。 */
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
        /* 窗口极差超限时重置并限频记录原因，便于排查候选长期无法完成导致的基线不更新。 */
        if (s_calibration_reset_log_ms == 0U || now_ms - s_calibration_reset_log_ms >= 1000U) {
            s_calibration_reset_log_ms = now_ms;
            /* 诊断日志：提升到 INFO 以确认候选窗口是否因极差超限被重置。 */
            APP_LOGI(TAG, "Pressure calibration window reset channel=%s reason=span span=%lu max_span=%ld raw=%ld",
                     prv_channel_name(channel_index), (unsigned long)span_raw, (long)max_span_raw, (long)raw);
        }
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

    prv_reset_calibration(calibration);
    calibration->stable_sampled_ms = now_ms;
    calibration->stable_raw = candidate_raw;
    calibration->stable_ready = true;
    return true;
}

/* 自动基准支持双向更新：未越限即时跟踪，越限需连续静止空闲满 5 s 收敛；
 * 满量程空载是正常状态，低基准允许被稳定满量程候选恢复到 4095。 */
static void prv_commit_automatic_calibration(pressure_film_calibration_t *calibration)
{
    if (!calibration->stable_ready) {
        return;
    }
    if (calibration->ready && calibration->stable_raw == calibration->baseline_raw) {
        return;
    }
    const uint16_t previous_raw = calibration->baseline_raw;
    const bool recovered_from_low = calibration->ready && previous_raw < PRESSURE_FILM_RAW_MAX &&
                                    calibration->stable_raw == PRESSURE_FILM_RAW_MAX;

    calibration->baseline_raw = calibration->stable_raw;
    calibration->ready = true;
    APP_LOGI(TAG, "Pressure baseline updated previous=%u current=%u saturated=%u", (unsigned)previous_raw,
             (unsigned)calibration->stable_raw,
             (unsigned)(calibration->stable_raw == PRESSURE_FILM_RAW_MAX));
    if (recovered_from_low) {
        /* 低基准恢复满量程时单独打印日志，确认空载状态已自动解除低基准锁死。 */
        APP_LOGI(TAG, "Pressure baseline recovered from low value previous=%u current=%u", (unsigned)previous_raw,
                 (unsigned)calibration->stable_raw);
    }
}

/* 从新桌高帧更新真实高度方向，同时供下降与上升判定使用。 */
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
    s_guard.trend_ascending = s_guard.trend_valid && desk->height_mm > s_guard.trend_height_mm;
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

/* 手动校准失败：清除校准状态，保留旧基准和 ready 状态不变。 */
static void prv_fail_manual_calibration(uint8_t channel_index, const char *reason)
{
    pressure_film_manual_calibration_t *manual = prv_manual_calibration_state(channel_index);
    pressure_film_calibration_t *calibration = prv_calibration_state(channel_index);

    if (!manual->active) {
        return;
    }
    manual->active = false;
    manual->started_ms = 0U;
    prv_reset_calibration(calibration);
    APP_LOGW(TAG, "Pressure calibration failed channel=%s reason=%s baseline=%d", prv_channel_name(channel_index),
             reason, calibration->ready ? (int)calibration->baseline_raw : -1);
}

/* 推进单路手动校准：完成后允许高/低替换旧基准，饱和或超时失败并保留旧基准。 */
static void prv_update_manual_calibration(uint8_t channel_index, bool completed, uint32_t now_ms)
{
    pressure_film_manual_calibration_t *manual = prv_manual_calibration_state(channel_index);
    pressure_film_calibration_t *calibration = prv_calibration_state(channel_index);

    if (!manual->active) {
        return;
    }
    if (manual->started_ms == 0U) {
        manual->started_ms = now_ms;
    }
    if (completed) {
        if (!calibration->stable_ready) {
            prv_fail_manual_calibration(channel_index, "saturated");
            return;
        }
        const uint16_t previous_raw = calibration->baseline_raw;
        const bool previous_ready = calibration->ready;

        calibration->baseline_raw = calibration->stable_raw;
        calibration->ready = true;
        manual->active = false;
        manual->started_ms = 0U;
        APP_LOGI(TAG, "Pressure calibration done channel=%s previous=%d current=%u",
                 prv_channel_name(channel_index), previous_ready ? (int)previous_raw : -1,
                 (unsigned)calibration->stable_raw);
        return;
    }
    if (now_ms - manual->started_ms >= PRESSURE_FILM_MANUAL_CALIBRATION_TIMEOUT_MS) {
        prv_fail_manual_calibration(channel_index, "timeout");
    }
}

/* 判断两路候选窗口的静止前提是否成立。 */
static bool prv_calibration_is_stationary(const od2_pressure_guard_view_t *view)
{
    const od2_desk_snapshot_t *desk = view->desk;

    if (!prv_desk_feedback_is_fresh(desk, view->now_ms, PRESSURE_FILM_CALIBRATION_DESK_TIMEOUT_MS) ||
        desk->moving || view->keyboard->moving || !view->controls_idle) {
        return false;
    }
    return true;
}

/* 判断校准窗口内的反馈可信且无故障；压力膜基准更新独立于桌面控制器故障，手动校准不依赖是否越限。 */
static bool prv_calibration_feedback_is_valid(const od2_pressure_guard_view_t *view)
{
    const od2_keyboard_snapshot_t *keyboard = view->keyboard;
    const int32_t keyboard_age_ms = (int32_t)(view->now_ms - keyboard->sampled_ms);
    /* 跨任务写快照可能比控制任务 now_ms 新 1~2 ms，负年龄按刚刷新处理。 */
    const bool keyboard_online =
        keyboard->online && (keyboard_age_ms < 0 || keyboard_age_ms <= (int32_t)PRESSURE_FILM_FEEDBACK_TIMEOUT_MS);

    return keyboard_online && !keyboard->fault;
}

/* 静止且控制空闲时累积候选；反馈可信无故障时未越限立即提交，越限需连续静止空闲满 5 s。 */
static void prv_calibrate_stationary(const od2_pressure_guard_view_t *view)
{
    if (!prv_calibration_is_stationary(view)) {
        /* 诊断日志：限频记录静止前提失败的具体原因与跨任务时间戳，定位收敛计时被反复清零的问题。 */
        if (s_guard.last_stationary_log_ms == 0U || view->now_ms - s_guard.last_stationary_log_ms >= 1000U) {
            s_guard.last_stationary_log_ms = view->now_ms;
            const od2_desk_snapshot_t *desk = view->desk;
            const od2_keyboard_snapshot_t *keyboard = view->keyboard;
            const bool desk_fresh =
                prv_desk_feedback_is_fresh(desk, view->now_ms, PRESSURE_FILM_CALIBRATION_DESK_TIMEOUT_MS);
            const int32_t desk_age_ms = (int32_t)(view->now_ms - desk->sampled_ms);
            const int32_t keyboard_age_ms = (int32_t)(view->now_ms - keyboard->sampled_ms);
            APP_LOGI(TAG,
                     "Pressure stationary failed desk_fresh=%u desk_moving=%u keyboard_moving=%u controls_idle=%u "
                     "desk_online=%u desk_height_valid=%u desk_age_ms=%ld keyboard_age_ms=%ld now_ms=%lu "
                     "keyboard_sampled_ms=%lu",
                     (unsigned)desk_fresh, (unsigned)desk->moving, (unsigned)keyboard->moving,
                     (unsigned)view->controls_idle, (unsigned)desk->online, (unsigned)desk->height_valid,
                     (long)desk_age_ms, (long)keyboard_age_ms, (unsigned long)view->now_ms,
                     (unsigned long)keyboard->sampled_ms);
        }
        /* 运动或控制非空闲会中断越限自动收敛计时，避免沿用旧起点立即收敛。 */
        if (s_guard.stationary_idle_valid) {
            s_guard.stationary_idle_valid = false;
            APP_LOGD(TAG, "Stationary idle timer cleared by motion or busy controls");
        }
        prv_fail_manual_calibration(0U, "not stationary");
        prv_fail_manual_calibration(1U, "not stationary");
        prv_reset_calibration(&s_guard.calibration_a);
        prv_reset_calibration(&s_guard.calibration_b);
        return;
    }
    const bool feedback_valid = prv_calibration_feedback_is_valid(view);
    /* 桌面控制器故障不影响压力膜采样与空载基准，仅在首次遇到时提示校准继续执行。 */
    const bool desk_fault = view->desk->error_valid && view->desk->error_code != 0U;
    if (desk_fault && feedback_valid && !s_desk_fault_calibration_logged) {
        s_desk_fault_calibration_logged = true;
        APP_LOGI(TAG, "Pressure calibration continues during desk fault code=%u", (unsigned)view->desk->error_code);
    } else if (!desk_fault) {
        s_desk_fault_calibration_logged = false;
    }
    if (!feedback_valid) {
        /* 诊断日志：限频记录反馈失效的具体原因与跨任务时间戳，确认是否存在未来时间戳导致无符号下溢。 */
        if (s_guard.last_feedback_log_ms == 0U || view->now_ms - s_guard.last_feedback_log_ms >= 1000U) {
            s_guard.last_feedback_log_ms = view->now_ms;
            const od2_desk_snapshot_t *desk = view->desk;
            const od2_keyboard_snapshot_t *keyboard = view->keyboard;
            const int32_t keyboard_age_ms = (int32_t)(view->now_ms - keyboard->sampled_ms);
            APP_LOGI(TAG,
                     "Pressure feedback invalid keyboard_online=%u keyboard_age_ms=%ld keyboard_fault=%u "
                     "now_ms=%lu keyboard_sampled_ms=%lu desk_error_valid=%u desk_error_code=%u",
                     (unsigned)keyboard->online, (long)keyboard_age_ms, (unsigned)keyboard->fault,
                     (unsigned long)view->now_ms, (unsigned long)keyboard->sampled_ms,
                     (unsigned)desk->error_valid, (unsigned)desk->error_code);
        }
        /* 反馈失效同样清零静止计时，恢复后需重新累计 5 s。 */
        if (s_guard.stationary_idle_valid) {
            s_guard.stationary_idle_valid = false;
            APP_LOGD(TAG, "Stationary idle timer cleared by invalid feedback");
        }
        prv_fail_manual_calibration(0U, "feedback unavailable");
        prv_fail_manual_calibration(1U, "feedback unavailable");
    } else if (!s_guard.stationary_idle_valid) {
        /* 仅在反馈有效且静止空闲时启动计时，避免失效期间反复启停刷日志。 */
        s_guard.stationary_idle_valid = true;
        s_guard.stationary_idle_since_ms = view->now_ms;
        APP_LOGD(TAG, "Stationary idle timer started at=%lu", (unsigned long)view->now_ms);
    }
    /* 越限候选在连续静止空闲满 5 s 后也允许自动收敛，未越限时保持即时跟踪。 */
    const bool converge_ready = s_guard.stationary_idle_valid &&
                                view->now_ms - s_guard.stationary_idle_since_ms >=
                                    PRESSURE_FILM_AUTO_CONVERGE_DELAY_MS;
    /* 越限门控按通道独立判断，避免某一路越限时阻止另一路正常跟踪基线。 */
    const uint8_t obstacle_mask = prv_obstacle_channel_mask();
    const bool automatic_allowed_a =
        feedback_valid && (((obstacle_mask & BSP_PRESSURE_FILM_CHANNEL_A_MASK) == 0U) || converge_ready);
    const bool automatic_allowed_b =
        feedback_valid && (((obstacle_mask & BSP_PRESSURE_FILM_CHANNEL_B_MASK) == 0U) || converge_ready);
    if ((!automatic_allowed_a || !automatic_allowed_b) &&
        (s_calibration_gate_log_ms == 0U || view->now_ms - s_calibration_gate_log_ms >= 1000U)) {
        /* 诊断日志：限频输出越限门控状态、静止计时进度与 A/B 候选窗口，定位 B 路长期不提交原因。 */
        s_calibration_gate_log_ms = view->now_ms;
        const uint32_t idle_elapsed_ms =
            s_guard.stationary_idle_valid ? view->now_ms - s_guard.stationary_idle_since_ms : 0U;
        APP_LOGI(TAG,
                 "Pressure auto calibration gated mask=%u delta=%u converge_ready=%u feedback_valid=%u "
                 "stationary_valid=%u idle_elapsed_ms=%lu allow_a=%u allow_b=%u cand_a_count=%u "
                 "cand_b_count=%u cand_a_span=%u cand_b_span=%u",
                 (unsigned)obstacle_mask, (unsigned)s_guard.delta_raw, (unsigned)converge_ready,
                 (unsigned)feedback_valid, (unsigned)s_guard.stationary_idle_valid,
                 (unsigned long)idle_elapsed_ms, (unsigned)automatic_allowed_a, (unsigned)automatic_allowed_b,
                 (unsigned)s_guard.calibration_a.sample_count, (unsigned)s_guard.calibration_b.sample_count,
                 (unsigned)(s_guard.calibration_a.sample_count != 0U
                                ? s_guard.calibration_a.max_raw - s_guard.calibration_a.min_raw
                                : 0U),
                 (unsigned)(s_guard.calibration_b.sample_count != 0U
                                ? s_guard.calibration_b.max_raw - s_guard.calibration_b.min_raw
                                : 0U));
    }
    const bool a_completed = prv_update_calibration(0U, view->now_ms);
    const bool b_completed = prv_update_calibration(1U, view->now_ms);

    prv_update_manual_calibration(0U, a_completed, view->now_ms);
    prv_update_manual_calibration(1U, b_completed, view->now_ms);
    if (a_completed && automatic_allowed_a) {
        prv_commit_automatic_calibration(&s_guard.calibration_a);
    }
    if (b_completed && automatic_allowed_b) {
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
        for (size_t i = 0U; i < PRESSURE_FILM_MEDIAN_HISTORY_COUNT; ++i) {
            s_guard.median_a_history[i] = -1;
            s_guard.median_b_history[i] = -1;
        }
    }
    s_guard.raw_a = sample.raw_a;
    s_guard.raw_b = sample.raw_b;
    const int32_t median_a = prv_update_median(s_guard.median_a_history, sample.raw_a);
    const int32_t median_b = prv_update_median(s_guard.median_b_history, sample.raw_b);
    s_guard.filtered_a_q8 = prv_update_filter(s_guard.filtered_a_q8, median_a);
    s_guard.filtered_b_q8 = prv_update_filter(s_guard.filtered_b_q8, median_b);
    s_guard.sampled_ms = now_ms;
}

/* 返回当前保护阶段名称。 */
static const char *prv_phase_name(pressure_film_phase_t phase)
{
    switch (phase) {
        case PRESSURE_FILM_PHASE_IDLE:
            return "idle";
        case PRESSURE_FILM_PHASE_RETRACTING:
            return "retracting";
        case PRESSURE_FILM_PHASE_STOPPING_TRAY:
            return "stopping_tray";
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

/* 触发保护：双轴场景下发原生遇阻回退，桌板单独场景只急停小桌板；回落记录触发方向供回退生效判定。 */
static void prv_start_transaction(const od2_pressure_guard_view_t *view,
                                  uint8_t trigger_mask,
                                  bool stop_both,
                                  od2_pressure_guard_action_t *action)
{
    /* 触发拍桌面方向决定控制器回退方向：上升触发期待高度下降，其余按下降触发处理。 */
    const bool triggered_up = (s_guard.rearm_mask & PRESSURE_FILM_REARM_DESK_MASK) == 0U &&
                              view->desk->moving &&
                              (view->desk->moving_up || (!view->desk->moving_down && s_guard.trend_ascending));
    prv_fail_manual_calibration(0U, "protection triggered");
    prv_fail_manual_calibration(1U, "protection triggered");
    prv_reset_calibration(&s_guard.calibration_a);
    prv_reset_calibration(&s_guard.calibration_b);
    s_guard.phase = stop_both ? PRESSURE_FILM_PHASE_RETRACTING : PRESSURE_FILM_PHASE_STOPPING_TRAY;
    s_guard.trigger_ms = view->now_ms;
    s_guard.phase_started_ms = view->now_ms;
    s_guard.last_stop_emit_ms = view->now_ms;
    s_guard.stop_desk = stop_both;
    s_guard.retract_expected_down = triggered_up;
    s_guard.trigger_mask = trigger_mask;
    /* 触发保护事务时清零静止空闲计时，结束后重新累计 5 s。 */
    s_guard.stationary_idle_valid = false;
    s_guard.tray_still_valid = false;
    s_guard.desk_still_valid = false;
    /* 记录触发瞬间桌高，后续用于确认控制器确实执行了反向回退。 */
    s_guard.retract_start_valid = view->desk->height_valid;
    s_guard.retract_start_mm = view->desk->height_mm;
    s_guard.desk_still_height_mm = view->desk->height_mm;
    action->takeover = true;
    action->active = true;
    /* 双轴场景不再先急停再抬升，改用控制盒原生遇阻回退。 */
    action->stop_desk = false;
    action->stop_keyboard = true;
    action->retract_desk = stop_both;
    APP_LOGW(TAG, "Pressure protection triggered mask=%u stop_both=%u ascending=%u", (unsigned)trigger_mask,
             (unsigned)stop_both, (unsigned)triggered_up);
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
    s_guard.trigger_mask = 0U;
    s_guard.tray_still_valid = false;
    s_guard.desk_still_valid = false;
    s_guard.trend_valid = false;
    s_guard.trend_descending = false;
    s_guard.trend_ascending = false;
    s_guard.retract_expected_down = false;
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

/* 双轴保护改为原生遇阻回退：确认回退生效后等待桌高稳定，再结束事务。 */
static void prv_handle_retracting(const od2_pressure_guard_view_t *view,
                                  od2_pressure_guard_action_t *action)
{
    const od2_desk_snapshot_t *desk = view->desk;
    const uint32_t elapsed_ms = view->now_ms - s_guard.phase_started_ms;

    if (!prv_pressure_sample_is_fresh(view->now_ms)) {
        prv_fail_transaction(view->now_ms, action, "pressure sample unavailable during retract");
        return;
    }
    if (desk->error_valid && desk->error_code != 0U) {
        prv_fail_transaction(view->now_ms, action, "desk fault during retract");
        return;
    }
    if (elapsed_ms >= PRESSURE_FILM_RETRACT_TIMEOUT_MS) {
        prv_fail_transaction(view->now_ms, action, "retract timeout");
        return;
    }
    if (!prv_desk_feedback_is_fresh(desk, view->now_ms, PRESSURE_FILM_FEEDBACK_TIMEOUT_MS)) {
        /* 回退刚下发时桌面首帧尚未返回；观察窗口内继续等待，超时才判失败。 */
        if (elapsed_ms >= PRESSURE_FILM_RETRACT_START_WINDOW_MS) {
            prv_fail_transaction(view->now_ms, action, "desk feedback unavailable during retract");
        }
        return;
    }
    /* 回退生效按触发方向反向确认：上升触发期待桌高下降，下降触发期待桌高回升；无有效起点时退回停稳判定。 */
    const bool retract_height_ok =
        s_guard.retract_start_valid &&
        (s_guard.retract_expected_down ? desk->height_mm < s_guard.retract_start_mm
                                       : desk->height_mm > s_guard.retract_start_mm);
    const bool retract_seen = retract_height_ok || (!s_guard.retract_start_valid && !desk->moving);

    if (!retract_seen) {
        if (elapsed_ms >= PRESSURE_FILM_RETRACT_START_WINDOW_MS) {
            prv_fail_transaction(view->now_ms, action, "retract command not effective");
        }
        return;
    }
    if (desk->moving) {
        s_guard.desk_still_valid = false;
        return;
    }
    const int32_t moved_mm = desk->height_mm - s_guard.desk_still_height_mm;
    if (!s_guard.desk_still_valid || moved_mm > PRESSURE_FILM_RETRACT_STILL_MM ||
        moved_mm < -PRESSURE_FILM_RETRACT_STILL_MM) {
        s_guard.desk_still_since_ms = view->now_ms;
        s_guard.desk_still_height_mm = desk->height_mm;
        s_guard.desk_still_valid = true;
        return;
    }
    if (view->now_ms - s_guard.desk_still_since_ms < PRESSURE_FILM_RETRACT_STABLE_MS) {
        return;
    }
    APP_LOGI(TAG, "Pressure protection retract finished height=%ld descending=%u", (long)desk->height_mm,
             (unsigned)s_guard.retract_expected_down);
    action->stop_keyboard = true;
    prv_finish_transaction(view->now_ms);
    action->active = false;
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
        /* 升降联动命令已从主线移除，此处只保留随动开关。 */
        case OD2_CMD_FOLLOW_SET:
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

    /* 定高方向改由真实高度趋势判定，桌面高度快照不再参与解除屏蔽。 */
    (void)desk;
    switch (command->type) {
        case OD2_CMD_DESK_UP:
        case OD2_CMD_DESK_DOWN:
            if (command->bool_value) {
                s_guard.rearm_mask &= (uint8_t)~PRESSURE_FILM_REARM_DESK_MASK;
            }
            break;
        /* 定高方向由真实高度趋势判定，受理即视为新的桌面运动，与手动升降对称。 */
        case OD2_CMD_DESK_HEIGHT:
            s_guard.rearm_mask &= (uint8_t)~PRESSURE_FILM_REARM_DESK_MASK;
            break;
        case OD2_CMD_DESK_MEMORY_RUN:
            s_guard.rearm_mask &= (uint8_t)~PRESSURE_FILM_REARM_DESK_MASK;
            break;
        case OD2_CMD_KEYBOARD_POSITION:
        case OD2_CMD_KEYBOARD_HOME:
            s_guard.rearm_mask &= (uint8_t)~PRESSURE_FILM_REARM_TRAY_MASK;
            break;
        /* 升降联动命令已从主线移除，随动开启仍视为小桌板运动。 */
        case OD2_CMD_FOLLOW_SET:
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

/* 仅切换越限保护开关，采样、滤波、遥测和基准校准不受影响，已进入的保护事务继续完成。 */
void od2_pressure_guard_set_protection_enabled(bool protection_enabled)
{
    if (!s_is_started || s_guard.protection_enabled == protection_enabled) {
        return;
    }
    s_guard.protection_enabled = protection_enabled;
    /* 恢复前清空连续越限候选，确保恢复后重新累计确认采样。 */
    s_guard.trigger_candidate_mask = 0U;
    s_guard.trigger_confirm_count = 0U;
    APP_LOGI(TAG, "Pressure protection temporary switch enabled=%u", (unsigned)protection_enabled);
}

/* 控制任务每拍末尾把滤波值、基准和触发偏差发布到自旋锁保护的遥测快照。 */
static void prv_publish_telemetry(void)
{
    const int32_t filtered_a = prv_filtered_raw(0U);
    const int32_t filtered_b = prv_filtered_raw(1U);
    od2_pressure_guard_snapshot_t telemetry = {
        .raw_a = prv_raw_is_present(s_guard.raw_a) ? (int16_t)s_guard.raw_a : -1,
        .raw_b = prv_raw_is_present(s_guard.raw_b) ? (int16_t)s_guard.raw_b : -1,
        .filtered_a_raw = filtered_a >= 0 ? (int16_t)filtered_a : -1,
        .filtered_b_raw = filtered_b >= 0 ? (int16_t)filtered_b : -1,
        .baseline_a_raw = !s_guard.manual_a.active && s_guard.calibration_a.ready
                              ? (int16_t)s_guard.calibration_a.baseline_raw
                              : -1,
        .baseline_b_raw = !s_guard.manual_b.active && s_guard.calibration_b.ready
                              ? (int16_t)s_guard.calibration_b.baseline_raw
                              : -1,
        .delta_raw = s_guard.delta_raw,
    };

    portENTER_CRITICAL(&s_telemetry_lock);
    s_telemetry = telemetry;
    portEXIT_CRITICAL(&s_telemetry_lock);
}

/* 从 NVS 加载触发偏差；无记录或越界值回退到默认档位并记录原因。 */
static uint16_t prv_load_delta_from_nvs(void)
{
    nvs_handle_t handle = 0;

    if (nvs_open(PRESSURE_FILM_NVS_NAMESPACE, NVS_READONLY, &handle) != ESP_OK) {
        /* 首次上电无命名空间属正常情况，静默使用默认档位。 */
        return PRESSURE_FILM_DELTA_RAW;
    }
    uint16_t stored_raw = 0;
    const esp_err_t error = nvs_get_u16(handle, PRESSURE_FILM_NVS_KEY_DELTA, &stored_raw);
    nvs_close(handle);
    if (error != ESP_OK || stored_raw < OD2_PRESSURE_DELTA_MIN_RAW ||
        stored_raw > OD2_PRESSURE_DELTA_MAX_RAW) {
        APP_LOGW(TAG, "Pressure delta in NVS invalid error=%d stored=%u, fallback to default",
                 (int)error, (unsigned)stored_raw);
        return PRESSURE_FILM_DELTA_RAW;
    }
    return stored_raw;
}

/* 档位换算为触发偏差后立即写 NVS；保存失败时保持旧偏差并返回错误。 */
esp_err_t od2_pressure_guard_set_level(uint8_t level)
{
    const uint16_t delta_raw = od2_pressure_level_delta_raw(level);

    if (delta_raw == 0U) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_is_started) {
        return ESP_ERR_INVALID_STATE;
    }
    nvs_handle_t handle = 0;
    esp_err_t error = nvs_open(PRESSURE_FILM_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (error == ESP_OK) {
        error = nvs_set_u16(handle, PRESSURE_FILM_NVS_KEY_DELTA, delta_raw);
        if (error == ESP_OK) {
            error = nvs_commit(handle);
        }
        nvs_close(handle);
    }
    if (error != ESP_OK) {
        APP_LOGE(TAG, "Pressure level save failed level=%u error=%d", (unsigned)level, (int)error);
        return error;
    }
    /* 与 tick 同为控制任务上下文串行执行，直接更新保护判定使用的偏差。 */
    s_guard.delta_raw = delta_raw;
    APP_LOGI(TAG, "Pressure level set level=%u delta=%u", (unsigned)level, (unsigned)delta_raw);
    return ESP_OK;
}

/* 受理单路手动空载校准；只在空闲且该路未校准时接受，结果由 tick 推进并写入遥测。 */
esp_err_t od2_pressure_guard_calibrate(uint8_t channel_index)
{
    if (channel_index > 1U) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_is_started || s_guard.phase != PRESSURE_FILM_PHASE_IDLE) {
        return ESP_ERR_INVALID_STATE;
    }
    pressure_film_manual_calibration_t *manual = prv_manual_calibration_state(channel_index);

    if (manual->active) {
        return ESP_ERR_INVALID_STATE;
    }
    prv_reset_calibration(prv_calibration_state(channel_index));
    *manual = (pressure_film_manual_calibration_t){ .active = true };
    APP_LOGI(TAG, "Pressure calibration requested channel=%s", prv_channel_name(channel_index));
    return ESP_OK;
}

/* 读取遥测快照；自旋锁拷贝保证协议任务读到一组一致的波形数据。 */
void od2_pressure_guard_snapshot(od2_pressure_guard_snapshot_t *snapshot)
{
    if (snapshot == NULL) {
        return;
    }
    portENTER_CRITICAL(&s_telemetry_lock);
    *snapshot = s_telemetry;
    portEXIT_CRITICAL(&s_telemetry_lock);
}

/* 推进一次采样和保护状态机；控制任务每 10 ms 调用，内部按 10 ms 采样。 */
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
    /* 每拍发布一次遥测快照；协议任务按 10 ms 读取，滞后一拍基准不影响波形。 */
    prv_publish_telemetry();

    if (s_guard.phase == PRESSURE_FILM_PHASE_IDLE) {
        prv_rearm_stopped_axes(view);
        prv_update_height_trend(view);
        const uint8_t raw_trigger_mask = prv_obstacle_channel_mask();
        /* 临时关闭期间只屏蔽越限触发确认，采样、滤波、遥测和基准校准继续运行。 */
        const uint8_t trigger_mask = s_guard.protection_enabled
                                         ? prv_confirm_trigger_mask(raw_trigger_mask, sample_updated)
                                         : 0U;
        const bool desk_moving_allowed = (s_guard.rearm_mask & PRESSURE_FILM_REARM_DESK_MASK) == 0U &&
                                         view->desk->moving;
        /* 手动升降用受理方向立即判定，定高与记忆位由真实高度趋势补足方向。 */
        const bool descending = desk_moving_allowed &&
                                (view->desk->moving_down ||
                                 (!view->desk->moving_up && s_guard.trend_descending));
        const bool ascending = desk_moving_allowed &&
                               (view->desk->moving_up ||
                                (!view->desk->moving_down && s_guard.trend_ascending));
        /* 伸出阈值改为枚举常量，超过 50 mm 才判定为小桌板伸出。 */
        const bool extended = isfinite(view->keyboard->position_mm) &&
                              view->keyboard->position_mm > (float)PRESSURE_FILM_TRAY_EXTENDED_MM;
        /* 下降与上顶采用完全一致的规则：桌面在运动且小桌板伸出即双轴回退。 */
        const bool stop_both = (descending || ascending) && extended;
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
    /* 非空闲阶段不累计触发确认，避免保护结束后沿用旧计数立即再次触发。 */
    s_guard.trigger_candidate_mask = 0U;
    s_guard.trigger_confirm_count = 0U;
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
        if (s_guard.stop_desk || s_guard.phase == PRESSURE_FILM_PHASE_RETRACTING) {
            /* 原生回退同样由停止命令取消，并补发急停确保两轴停止。 */
            action->stop_desk = true;
            action->stop_keyboard = true;
            prv_finish_transaction(now_ms);
            action->active = false;
            APP_LOGI(TAG, "Pressure protection canceled by stop command");
            return;
        }
    }
    action->active = true;
    switch (s_guard.phase) {
        case PRESSURE_FILM_PHASE_RETRACTING:
            prv_handle_retracting(view, action);
            break;
        case PRESSURE_FILM_PHASE_STOPPING_TRAY:
            prv_handle_stopping_tray(view, action);
            break;
        case PRESSURE_FILM_PHASE_FAILED:
            prv_handle_failed(view, action);
            break;
        case PRESSURE_FILM_PHASE_IDLE:
        default:
            break;
    }
}

/* 启动保护组件；从 NVS 恢复触发偏差，仅初始化静态状态，不创建任何资源。 */
esp_err_t od2_pressure_guard_start(void)
{
    if (s_is_started) {
        return ESP_OK;
    }
    s_guard = (pressure_film_guard_state_t){
        .filtered_a_q8 = -1,
        .filtered_b_q8 = -1,
        .median_a_history = { -1, -1, -1, -1 },
        .median_b_history = { -1, -1, -1, -1 },
        .raw_a = -1,
        .raw_b = -1,
        .delta_raw = prv_load_delta_from_nvs(),
        .phase = PRESSURE_FILM_PHASE_IDLE,
        .protection_enabled = true,
    };
    portENTER_CRITICAL(&s_telemetry_lock);
    s_telemetry = (od2_pressure_guard_snapshot_t){
        .raw_a = -1,
        .raw_b = -1,
        .filtered_a_raw = -1,
        .filtered_b_raw = -1,
        .baseline_a_raw = -1,
        .baseline_b_raw = -1,
        .delta_raw = s_guard.delta_raw,
    };
    portEXIT_CRITICAL(&s_telemetry_lock);
    s_is_started = true;
    /* 启动日志带出采样周期和基准候选窗口时长，便于现场确认频率配置。 */
    APP_LOGI(TAG, "Pressure guard started delta=%u level=%u sample_ms=%u baseline_window_ms=%u",
             (unsigned)s_guard.delta_raw, (unsigned)od2_pressure_level_from_delta_raw(s_guard.delta_raw),
             (unsigned)PRESSURE_FILM_SAMPLE_PERIOD_MS,
             (unsigned)(PRESSURE_FILM_SAMPLE_PERIOD_MS * PRESSURE_FILM_CALIBRATION_SAMPLES));
    return ESP_OK;
}

/* 停止保护组件并丢弃基准、候选、滤波和事务状态；NVS 中的档位保留。 */
void od2_pressure_guard_stop(void)
{
    s_guard = (pressure_film_guard_state_t){ 0 };
    s_is_started = false;
}
