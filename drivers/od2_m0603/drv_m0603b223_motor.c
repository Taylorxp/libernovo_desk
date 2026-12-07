/** @file drv_m0603b223_motor.c @brief 新电机 UART 启动、原始位置反馈及目标控制。 */
#include "drv_m0603b223_motor.h"

#include <stddef.h>
#include <string.h>

#include "esp_timer.h"

#include "app_contracts.h"
#include "app_log.h"
#include "bsp_tray.h"
#include "m0603b223_proto.h"

#define MOTOR_ID                     1U
#define FRAME_INTERVAL_MS            10U
#define POSITION_QUERY_MS            20U
#define MODE_QUERY_MS                1000U
#define VERSION_QUERY_MS             5000U
#define CURRENT_SAMPLE_MS            20U
#define ONLINE_TIMEOUT_MS            1500U
#define POSITION_TIMEOUT_MS          300U
#define CONTROL_RETRY_MS             300U
#define UART_TX_TIMEOUT_MS           50U
#define TX_QUEUE_CAPACITY            8U
#define RX_BUFFER_CAPACITY           64U
#define POSITION_TOLERANCE_UM        800
#define POSITION_FEEDBACK_MAX_GAP_MS 120U
#define MOTOR_SPEED_RAW_PER_MINUTE   600LL
#define TRAVEL_UM                    APP_TRAY_M0603B223_STROKE_UM
#define MICROMETERS_PER_REVOLUTION   APP_TRAY_M0603B223_UM_PER_REV
#define POSITION_SCALE               APP_TRAY_M0603B223_POSITION_TICKS_PER_REV
#define DEFAULT_MAX_SPEED_RAW        400
#define HARD_MAX_SPEED_RAW           2100
/* 启动回退固定使用旧驱动的 10 rpm，避免高速撞向机械限位。 */
#define HOMING_SPEED_RAW             100
#define HOMING_TIMEOUT_MS            25000U
#define HOMING_RELEASE_TOUT_MS       4000U
#define HOMING_SETTLE_TOUT_MS        2000U
#define HOMING_BRAKE_RETRY_MS        100U
#define HOMING_SETTLE_SAMPLES        5U
#define HOMING_SETTLE_RETRY_MAX      2U
#define HOMING_LIMIT_DEBOUNCE_MS     50U
#define HOMING_RELEASE_TICKS         (5LL * POSITION_SCALE * 1000LL / MICROMETERS_PER_REVOLUTION)
#define M0603_STALL_FAULT_CODE       0x08U
#define M0603_STALL_CLEAR_CURRENT_MA 500U
#define M0603_STALL_CLEAR_HOLD_MS    350U

static const char *TAG = "m0603b223";

typedef struct motor_tx_queue {
    uint8_t  frames[TX_QUEUE_CAPACITY][M0603B223_PROTO_FRAME_SIZE];
    uint8_t  count;
    uint32_t last_send_ms;
    bool     sent;
} motor_tx_queue_t;

typedef struct motor_comm {
    motor_tx_queue_t tx;
    uint8_t          rx[RX_BUFFER_CAPACITY];
    uint8_t          rx_size;
    uint8_t          id_frames_pending;
    bool             id_write_failed;
    uint32_t         last_response_ms;
    uint32_t         last_position_ms;
    uint32_t         last_position_query_ms;
    uint32_t         last_mode_query_ms;
    uint32_t         last_version_query_ms;
    uint32_t         last_zero_control_ms;
    uint32_t         last_current_sample_ms;
    uint32_t         last_current_log_ms;
} motor_comm_t;

typedef struct motor_motion {
    bool     moving;
    bool     fault_latched;
    bool     zero_sent;
    int32_t  target_um;
    int16_t  max_speed_raw;
    bool     stall_low_current_timing;   /**< 是否正在累计低电流持续时间。 */
    bool     stall_clear_armed;          /**< 是否暂时忽略低电流下的旧堵转状态。 */
    uint32_t stall_low_current_since_ms; /**< 低电流计时起点，单位 ms。 */
} motor_motion_t;

/** M0603B223 回零阶段。 */
typedef enum motor_homing_phase {
    MOTOR_HOMING_NOT_STARTED = 0,  /**< 尚未收到上电回零请求。 */
    MOTOR_HOMING_WAITING,          /**< 等待电机握手与位置反馈。 */
    MOTOR_HOMING_RELEASING,        /**< 初始限位已触发时先向外释放。 */
    MOTOR_HOMING_RELEASE_SETTLING, /**< 等待释放后的静止确认。 */
    MOTOR_HOMING_SEEKING,          /**< 向限位方向回退。 */
    MOTOR_HOMING_LIMIT_SETTLING,   /**< 限位触发后的静止确认。 */
    MOTOR_HOMING_DONE,             /**< 机械原点已确认。 */
    MOTOR_HOMING_FAILED,           /**< 回零失败并锁存。 */
} motor_homing_phase_t;

/** M0603B223 回零进度与稳定确认状态。 */
typedef struct motor_homing {
    motor_homing_phase_t phase;               /**< 当前回零阶段。 */
    uint32_t             deadline_ms;         /**< 当前阶段截止时刻，单位 ms。 */
    uint32_t             overall_deadline_ms; /**< 回零总截止时刻，单位 ms。 */
    uint32_t             last_brake_ms;       /**< 最近一次回零刹车入队时刻，单位 ms。 */
    uint32_t             limit_candidate_since_ms; /**< 限位候选电平起始时刻，单位 ms。 */
    int64_t              release_start_ticks; /**< 释放阶段起始原始计数。 */
    uint8_t              stable_samples;      /**< 连续稳定反馈样本数。 */
    uint8_t              settle_retry_count;  /**< 限位稳定确认已重试次数。 */
    bool                 limit_read_failed;   /**< 本次反馈周期限位读取失败。 */
    bool                 limit_candidate_active;   /**< 限位候选电平。 */
    bool                 limit_stable_active;      /**< 去抖后的限位电平。 */
    bool                 limit_filter_initialized; /**< 去抖状态是否已初始化。 */
} motor_homing_t;

/** M0603B223 原始位置与机械零点坐标。 */
typedef struct motor_position {
    int64_t  raw_ticks;         /**< 电机原始累计位置计数。 */
    int64_t  origin_ticks;      /**< 限位确认时的原始累计位置计数。 */
    uint16_t last_position_raw; /**< 上一帧单圈原始位置。 */
    bool     has_last_position; /**< 是否存在可连续解卷的上一帧位置。 */
    bool     raw_valid;         /**< 是否已取得原始位置反馈。 */
    bool     origin_valid;      /**< 是否已由机械限位建立逻辑零点。 */
} motor_position_t;

typedef struct motor_state {
    bool                      initialized;
    motor_comm_t              comm;
    motor_motion_t            motion;
    motor_homing_t            homing;
    motor_position_t          position;
    drv_m0603b223_telemetry_t telemetry;
} motor_state_t;

static motor_state_t motor_;
static bool          id_setup_started_this_boot_;

static bool start_id_setup(void);
static void begin_limit_settle(uint32_t now_ms);
static bool retry_limit_settle(uint32_t now_ms);

/** @brief 判断无符号毫秒时间是否已到达截止点。 */
static bool elapsed(uint32_t now_ms, uint32_t deadline_ms)
{
    return (int32_t)(now_ms - deadline_ms) >= 0;
}

/** @brief 将固定长度帧放入发送队列。 */
static bool enqueue_frame(const uint8_t *frame)
{
    motor_tx_queue_t *queue = &motor_.comm.tx;
    if (queue->count >= TX_QUEUE_CAPACITY) {
        APP_LOGW(TAG, "UART command queue full: command=0x%02x", (unsigned int)frame[1]);
        return false;
    }
    memcpy(queue->frames[queue->count++], frame, M0603B223_PROTO_FRAME_SIZE);
    return true;
}

/** @brief 将指定查询加入队列并合并重复查询。 */
static bool enqueue_query(m0603b223_proto_command_t command)
{
    motor_tx_queue_t *queue = &motor_.comm.tx;
    for (uint8_t index = 0U; index < queue->count; ++index) {
        if (queue->frames[index][0] == MOTOR_ID && queue->frames[index][1] == (uint8_t)command) {
            return true;
        }
    }
    uint8_t frame[M0603B223_PROTO_FRAME_SIZE];
    return m0603b223_proto_build_query(MOTOR_ID, command, frame) && enqueue_frame(frame);
}

/** @brief 更新待发送速度并合并过期速度给定。 */
static bool enqueue_control(int16_t speed, bool brake)
{
    const m0603b223_control_request_t request = { MOTOR_ID, speed, brake };
    uint8_t                           frame[M0603B223_PROTO_FRAME_SIZE];
    if (!m0603b223_proto_build_control(&request, frame)) {
        return false;
    }
    motor_tx_queue_t *queue = &motor_.comm.tx;
    for (uint8_t index = 0U; index < queue->count; ++index) {
        if (queue->frames[index][0] == MOTOR_ID && queue->frames[index][1] == M0603B223_PROTO_CMD_CONTROL) {
            memcpy(queue->frames[index], frame, sizeof(frame));
            return true;
        }
    }
    return enqueue_frame(frame);
}

/**
 * @brief 停止运动并移除待发送的速度指令。
 *
 * @retval true 状态已清除，且不需要刹车或刹车帧入队成功。
 * @retval false 需要刹车但刹车帧入队失败。
 */
static bool stop_motion_safely(void)
{
    motor_tx_queue_t *queue = &motor_.comm.tx;
    const bool        should_brake =
        motor_.motion.moving && motor_.telemetry.mode_ready && motor_.comm.id_frames_pending == 0U;
    motor_.motion.moving    = false;
    motor_.motion.zero_sent = false;
    for (uint8_t index = 0U; index < queue->count;) {
        if (queue->frames[index][0] == MOTOR_ID && queue->frames[index][1] == M0603B223_PROTO_CMD_CONTROL) {
            --queue->count;
            memmove(
                queue->frames[index], queue->frames[index + 1U],
                (size_t)(queue->count - index) * sizeof(queue->frames[0]));
        } else {
            ++index;
        }
    }
    if (should_brake && !enqueue_control(0, true)) {
        APP_LOGE(TAG, "Motor brake queue failed");
        return false;
    }
    return true;
}

/** @brief 判断故障码是否仅包含堵转故障位。 */
static bool is_stall_only_fault(uint8_t fault_code)
{
    const uint8_t non_stall_bits = fault_code & (uint8_t)~M0603_STALL_FAULT_CODE;
    return (fault_code & M0603_STALL_FAULT_CODE) != 0U && non_stall_bits == 0U;
}

/** @brief 判断供电电流是否有效且低于堵转恢复阈值。 */
static bool is_bus_current_low(void)
{
    return motor_.telemetry.bus_current_valid && motor_.telemetry.bus_current_ma < M0603_STALL_CLEAR_CURRENT_MA;
}

/** @brief 判断低电流恢复期间是否应忽略旧堵转状态。 */
static bool should_ignore_stall_fault(uint8_t fault_code)
{
    return motor_.motion.stall_clear_armed && is_stall_only_fault(fault_code) && is_bus_current_low();
}

/** @brief 停止运动并锁存电机报告的故障。 */
static void latch_motor_fault(uint8_t fault_code)
{
    (void)stop_motion_safely();
    motor_.telemetry.fault_code = fault_code;
    motor_.motion.fault_latched = true;
    if (!is_stall_only_fault(fault_code)) {
        motor_.motion.stall_low_current_timing = false;
        motor_.motion.stall_clear_armed        = false;
    }
}

/** @brief 将通信错误转为离线状态。 */
static void mark_communication_failed(void)
{
    (void)stop_motion_safely();
    motor_.telemetry.online        = false;
    motor_.telemetry.mode_ready    = false;
    motor_.telemetry.control_valid = false;
}

/** @brief 采样通用机械限位并完成时间窗去抖；读取失败时按已触发处理。 */
static void sample_limit(uint32_t now_ms)
{
    bool       active               = true;
    const bool read_ok              = bsp_tray_limit_active(&active);
    motor_.homing.limit_read_failed = !read_ok;
    motor_.telemetry.limit_active   = read_ok ? active : true;
    const bool sampled_active       = motor_.telemetry.limit_active;
    if (!motor_.homing.limit_filter_initialized) {
        motor_.homing.limit_candidate_active   = sampled_active;
        motor_.homing.limit_stable_active      = sampled_active;
        motor_.homing.limit_candidate_since_ms = now_ms;
        motor_.homing.limit_filter_initialized = true;
    } else if (sampled_active != motor_.homing.limit_candidate_active) {
        motor_.homing.limit_candidate_active   = sampled_active;
        motor_.homing.limit_candidate_since_ms = now_ms;
    } else if (sampled_active != motor_.homing.limit_stable_active &&
               elapsed(now_ms, motor_.homing.limit_candidate_since_ms + HOMING_LIMIT_DEBOUNCE_MS)) {
        motor_.homing.limit_stable_active = sampled_active;
    }
}

/** @brief 判断回零所需的握手、模式与位置反馈是否就绪。 */
static bool homing_feedback_ready(uint32_t now_ms)
{
    const bool online       = motor_.telemetry.online;
    const bool mode_ready   = motor_.telemetry.mode_ready;
    const bool raw_valid    = motor_.position.raw_valid;
    const bool id_done      = motor_.comm.id_frames_pending == 0U && !motor_.comm.id_write_failed;
    const bool feedback_new = now_ms - motor_.comm.last_position_ms < POSITION_TIMEOUT_MS;
    return online && mode_ready && raw_valid && id_done && feedback_new;
}

/** @brief 锁存回零失败并禁止普通位置控制。 */
static void fail_homing(const char *reason)
{
    if (motor_.homing.phase == MOTOR_HOMING_FAILED) {
        return;
    }
    (void)stop_motion_safely();
    motor_.homing.phase                    = MOTOR_HOMING_FAILED;
    motor_.homing.stable_samples           = 0U;
    motor_.homing.settle_retry_count       = 0U;
    motor_.motion.fault_latched            = true;
    motor_.telemetry.homing_failed         = true;
    motor_.motion.target_um                = 0;
    motor_.position.origin_valid           = false;
    motor_.telemetry.origin_valid          = false;
    motor_.telemetry.position_um           = -1;
    APP_LOGE(TAG, "Homing failed: %s", reason);
}

/** @brief 用当前原始位置建立机械零点并完成回零。 */
static void confirm_origin(void)
{
    if (!motor_.position.raw_valid) {
        fail_homing("position feedback unavailable");
        return;
    }
    motor_.position.origin_ticks     = motor_.position.raw_ticks;
    motor_.position.origin_valid     = true;
    motor_.telemetry.origin_valid    = true;
    motor_.telemetry.position_um     = 0;
    motor_.telemetry.homing_failed   = false;
    motor_.motion.target_um          = 0;
    motor_.motion.moving             = false;
    motor_.motion.zero_sent          = true;
    motor_.homing.phase                    = MOTOR_HOMING_DONE;
    motor_.homing.stable_samples           = 0U;
    motor_.homing.settle_retry_count       = 0U;
    motor_.comm.last_zero_control_ms       = (uint32_t)(esp_timer_get_time() / 1000);
    APP_LOGI(TAG, "Mechanical origin confirmed at raw_ticks=%lld", (long long)motor_.position.origin_ticks);
}

/** @brief 开始等待限位触发后的静止确认。 */
static void begin_limit_settle(uint32_t now_ms)
{
    if (motor_.homing.phase == MOTOR_HOMING_LIMIT_SETTLING) {
        return;
    }
    if (motor_.homing.phase == MOTOR_HOMING_DONE) {
        motor_.homing.overall_deadline_ms = now_ms + HOMING_TIMEOUT_MS;
    }
    if (!stop_motion_safely()) {
        fail_homing("limit brake queue failed");
        return;
    }
    motor_.homing.phase              = MOTOR_HOMING_LIMIT_SETTLING;
    motor_.homing.deadline_ms        = now_ms + HOMING_SETTLE_TOUT_MS;
    motor_.homing.last_brake_ms      = now_ms;
    motor_.homing.stable_samples     = 0U;
    motor_.homing.settle_retry_count = 0U;
    motor_.motion.target_um          = 0;
    APP_LOGI(TAG, "Retract limit active; waiting for stable stop");
}

/** @brief 在限位稳定确认超时后重发刹车并重新开始稳定采样。 */
static bool retry_limit_settle(uint32_t now_ms)
{
    if (motor_.homing.settle_retry_count >= HOMING_SETTLE_RETRY_MAX) {
        return false;
    }
    if (!enqueue_control(0, true)) {
        return false;
    }
    ++motor_.homing.settle_retry_count;
    motor_.homing.deadline_ms    = now_ms + HOMING_SETTLE_TOUT_MS;
    motor_.homing.last_brake_ms  = now_ms;
    motor_.homing.stable_samples = 0U;
    motor_.motion.zero_sent      = true;
    APP_LOGW(TAG, "Limit settle retry: retry=%u", (unsigned int)motor_.homing.settle_retry_count);
    return true;
}

/** @brief 开始向机械限位方向回退。 */
static void begin_homing_seek(void)
{
    motor_.homing.phase          = MOTOR_HOMING_SEEKING;
    motor_.homing.deadline_ms    = motor_.homing.overall_deadline_ms;
    motor_.homing.stable_samples = 0U;
    motor_.motion.moving         = true;
    motor_.motion.zero_sent      = false;
    APP_LOGI(TAG, "Homing started: retract at %u rpm", HOMING_SPEED_RAW / 10U);
}

/** @brief 限位在静止确认阶段释放时继续寻找真实限位。 */
static void resume_homing_seek(void)
{
    motor_.homing.phase          = MOTOR_HOMING_SEEKING;
    motor_.homing.deadline_ms    = motor_.homing.overall_deadline_ms;
    motor_.homing.stable_samples = 0U;
    motor_.motion.moving         = true;
    motor_.motion.zero_sent      = false;
    APP_LOGW(TAG, "Limit released during settle; resuming seek");
}

/** @brief 开始释放初始已触发的限位。 */
static void begin_homing_release(uint32_t now_ms)
{
    motor_.homing.phase               = MOTOR_HOMING_RELEASING;
    motor_.homing.deadline_ms         = now_ms + HOMING_RELEASE_TOUT_MS;
    motor_.homing.release_start_ticks = motor_.position.raw_ticks;
    motor_.homing.stable_samples      = 0U;
    motor_.motion.moving              = true;
    motor_.motion.zero_sent           = false;
    APP_LOGI(TAG, "Homing limit already active; releasing 5 mm");
}

/** @brief 开始释放后的静止确认。 */
static void begin_release_settle(uint32_t now_ms)
{
    if (!stop_motion_safely()) {
        fail_homing("release brake queue failed");
        return;
    }
    motor_.homing.phase          = MOTOR_HOMING_RELEASE_SETTLING;
    motor_.homing.deadline_ms    = now_ms + HOMING_SETTLE_TOUT_MS;
    motor_.homing.last_brake_ms  = now_ms;
    motor_.homing.stable_samples = 0U;
}

/**
 * @brief 静止确认期间在速度反馈仍非零时周期性重发刹车。
 *
 * @param now_ms 当前时间，单位 ms。
 * @retval true 当前无需重发或刹车帧入队成功。
 * @retval false 刹车帧入队失败。
 * @note 仅由控制任务调用。
 */
static bool maintain_homing_brake(uint32_t now_ms)
{
    if (motor_.telemetry.speed_raw == 0 || !elapsed(now_ms, motor_.homing.last_brake_ms + HOMING_BRAKE_RETRY_MS)) {
        return true;
    }
    if (!enqueue_control(0, true)) {
        return false;
    }
    motor_.homing.last_brake_ms = now_ms;
    motor_.motion.zero_sent     = true;
    return true;
}

/** @brief 推进 M0603B223 上电回零和正常回退触发的归零流程。 */
static void process_homing(uint32_t now_ms)
{
    const motor_homing_phase_t phase = motor_.homing.phase;
    if (phase == MOTOR_HOMING_NOT_STARTED || phase == MOTOR_HOMING_DONE || phase == MOTOR_HOMING_FAILED) {
        return;
    }
    if (elapsed(now_ms, motor_.homing.overall_deadline_ms)) {
        fail_homing("timeout");
        return;
    }
    if (elapsed(now_ms, motor_.homing.deadline_ms)) {
        if (phase != MOTOR_HOMING_LIMIT_SETTLING || !retry_limit_settle(now_ms)) {
            fail_homing(phase == MOTOR_HOMING_LIMIT_SETTLING ? "limit settle timeout" : "timeout");
        }
        return;
    }
    if (motor_.homing.limit_read_failed) {
        fail_homing("limit input read failed");
        return;
    }
    if (motor_.motion.fault_latched) {
        fail_homing("motor fault");
        return;
    }
    if (phase != MOTOR_HOMING_WAITING && !homing_feedback_ready(now_ms)) {
        fail_homing("feedback unavailable");
        return;
    }

    const bool active = motor_.homing.limit_stable_active;
    switch (phase) {
    case MOTOR_HOMING_WAITING:
        if (!homing_feedback_ready(now_ms)) {
            return;
        }
        if (active) {
            begin_homing_release(now_ms);
        } else {
            begin_homing_seek();
        }
        break;
    case MOTOR_HOMING_RELEASING: {
        const int64_t released_ticks = motor_.homing.release_start_ticks - motor_.position.raw_ticks;
        if (!active && released_ticks >= HOMING_RELEASE_TICKS) {
            begin_release_settle(now_ms);
        } else if (!enqueue_control(-HOMING_SPEED_RAW, false)) {
            fail_homing("release command queue failed");
        }
        break;
    }
    case MOTOR_HOMING_RELEASE_SETTLING:
        if (!maintain_homing_brake(now_ms)) {
            fail_homing("release brake retry failed");
            break;
        }
        motor_.homing.stable_samples =
            (!active && motor_.telemetry.speed_raw == 0) ? (uint8_t)(motor_.homing.stable_samples + 1U) : 0U;
        if (motor_.homing.stable_samples >= HOMING_SETTLE_SAMPLES) {
            begin_homing_seek();
        }
        break;
    case MOTOR_HOMING_SEEKING:
        if (active) {
            begin_limit_settle(now_ms);
        } else if (!enqueue_control(HOMING_SPEED_RAW, false)) {
            fail_homing("seek command queue failed");
        }
        break;
    case MOTOR_HOMING_LIMIT_SETTLING:
        if (!maintain_homing_brake(now_ms)) {
            fail_homing("limit brake retry failed");
            break;
        }
        if (!active) {
            resume_homing_seek();
            break;
        }
        motor_.homing.stable_samples =
            (active && motor_.telemetry.speed_raw == 0) ? (uint8_t)(motor_.homing.stable_samples + 1U) : 0U;
        if (motor_.homing.stable_samples >= HOMING_SETTLE_SAMPLES) {
            confirm_origin();
        }
        break;
    default:
        break;
    }
}

/** @brief 按固定周期采样供电桥电流并更新遥测有效性。 */
static void sample_bus_current(uint32_t now_ms)
{
    if (!elapsed(now_ms, motor_.comm.last_current_sample_ms + CURRENT_SAMPLE_MS)) {
        return;
    }
    motor_.comm.last_current_sample_ms   = now_ms;
    bsp_tray_m0603b223_current_t current = { 0 };
    motor_.telemetry.bus_current_valid   = bsp_tray_m0603b223_read_current(&current);
    if (motor_.telemetry.bus_current_valid) {
        motor_.telemetry.bus_current_ma = current.current_ma;
    }
    if (elapsed(now_ms, motor_.comm.last_current_log_ms + 1000U)) {
        motor_.comm.last_current_log_ms = now_ms;
        if (!motor_.telemetry.bus_current_valid) {
            APP_LOGW(TAG, "Current ADC sample unavailable");
        }
    }
}

/** @brief 在堵转后供电电流持续低于阈值时清除软件锁存。 */
static void update_stall_clear_state(uint32_t now_ms)
{
    if (!is_bus_current_low()) {
        motor_.motion.stall_low_current_timing = false;
        motor_.motion.stall_clear_armed        = false;
        return;
    }
    const bool stall_latched = motor_.motion.fault_latched && is_stall_only_fault(motor_.telemetry.fault_code);
    if (!stall_latched) {
        return;
    }
    if (!motor_.motion.stall_low_current_timing) {
        motor_.motion.stall_low_current_timing   = true;
        motor_.motion.stall_low_current_since_ms = now_ms;
        return;
    }
    if (!elapsed(now_ms, motor_.motion.stall_low_current_since_ms + M0603_STALL_CLEAR_HOLD_MS)) {
        return;
    }
    motor_.motion.fault_latched            = false;
    motor_.motion.stall_low_current_timing = false;
    motor_.motion.stall_clear_armed        = true;
    motor_.motion.moving                   = false;
    motor_.motion.zero_sent                = false;
    motor_.telemetry.fault_code            = 0U;
    motor_.comm.last_zero_control_ms       = now_ms - CONTROL_RETRY_MS;
    APP_LOGI(TAG, "Stall fault cleared after low supply current");
}

/** @brief 周期发送队首帧并确认 UART 发送完成。 */
static void send_queued_frame(uint32_t now_ms)
{
    motor_tx_queue_t *queue = &motor_.comm.tx;
    if (queue->count == 0U || (queue->sent && now_ms - queue->last_send_ms < FRAME_INTERVAL_MS)) {
        return;
    }
    uint8_t frame[M0603B223_PROTO_FRAME_SIZE];
    memcpy(frame, queue->frames[0], sizeof(frame));
    --queue->count;
    memmove(queue->frames, queue->frames + 1, (size_t)queue->count * sizeof(queue->frames[0]));
    queue->last_send_ms = now_ms;
    queue->sent         = true;
    const bool id_frame = frame[0] == 0xAAU && frame[1] == 0x55U;
    if (!bsp_tray_m0603b223_write(frame, sizeof(frame))) {
        APP_LOGE(TAG, "UART write failed: command=0x%02x", (unsigned int)frame[1]);
        if (id_frame)
            motor_.comm.id_write_failed = true;
        mark_communication_failed();
        return;
    }
    if (!bsp_tray_m0603b223_wait_tx_done(UART_TX_TIMEOUT_MS)) {
        APP_LOGE(TAG, "UART TX completion timeout or failure: command=0x%02x", (unsigned int)frame[1]);
        if (id_frame)
            motor_.comm.id_write_failed = true;
        mark_communication_failed();
        return;
    }
    queue->last_send_ms = (uint32_t)(esp_timer_get_time() / 1000);
    if (id_frame && motor_.comm.id_frames_pending > 0U) {
        --motor_.comm.id_frames_pending;
    }
}

/** @brief 按 32768 刻度周期计算相邻单圈位置的带符号增量。 */
static int32_t position_sample_delta(uint16_t previous_raw, uint16_t current_raw)
{
    const int32_t scale = (int32_t)POSITION_SCALE;
    const int32_t half  = scale / 2;
    int32_t       delta = (int32_t)current_raw - (int32_t)previous_raw;
    if (delta > half) {
        delta -= scale;
    } else if (delta < -half) {
        delta += scale;
    }
    return delta;
}

/** @brief 判断相邻位置增量是否符合当前速度和时间间隔。 */
static bool position_delta_is_plausible(int32_t delta, uint32_t elapsed_ms, int16_t max_speed_raw)
{
    if (elapsed_ms > POSITION_FEEDBACK_MAX_GAP_MS) {
        return false;
    }
    const int64_t absolute_delta =
        delta < 0 ? -(int64_t)delta : (int64_t)delta;
    const int64_t speed_raw =
        max_speed_raw > 0 ? (int64_t)max_speed_raw : (int64_t)DEFAULT_MAX_SPEED_RAW;
    const int64_t ticks_per_second = speed_raw * POSITION_SCALE / MOTOR_SPEED_RAW_PER_MINUTE;
    const int64_t expected_ticks   = ticks_per_second * elapsed_ms / 1000LL;
    const int64_t tolerance_ticks  = POSITION_TOLERANCE_UM * POSITION_SCALE / MICROMETERS_PER_REVOLUTION;
    const int64_t allowed_ticks    = expected_ticks + expected_ticks / 2LL + tolerance_ticks;
    return absolute_delta <= allowed_ticks && absolute_delta < POSITION_SCALE / 2LL;
}

/** @brief 位置反馈异常后安全停车并从限位重新建立零点。 */
static void restart_homing_after_feedback_error(uint32_t now_ms)
{
    (void)stop_motion_safely();
    motor_.homing.phase                   = MOTOR_HOMING_WAITING;
    motor_.homing.overall_deadline_ms     = now_ms + HOMING_TIMEOUT_MS;
    motor_.homing.deadline_ms             = motor_.homing.overall_deadline_ms;
    motor_.homing.stable_samples          = 0U;
    motor_.homing.settle_retry_count      = 0U;
    motor_.homing.limit_filter_initialized = false;
    motor_.motion.target_um               = 0;
    motor_.position.origin_valid          = false;
    motor_.telemetry.origin_valid         = false;
    motor_.telemetry.position_um          = -1;
    motor_.telemetry.homing_failed        = false;
    APP_LOGW(TAG, "Position feedback discontinuity; restarting homing");
}

/** @brief 将单圈位置按连续增量展开为累计原始位置。 */
static void update_position_raw(const m0603b223_proto_telemetry_t *feedback, uint32_t now_ms)
{
    const int64_t protocol_raw_ticks = (int64_t)feedback->revolutions * POSITION_SCALE + feedback->position_raw;
    int64_t       next_raw_ticks     = protocol_raw_ticks;
    bool          restart_homing     = false;
    if (motor_.position.has_last_position) {
        const int32_t  delta      = position_sample_delta(motor_.position.last_position_raw, feedback->position_raw);
        const uint32_t elapsed_ms = now_ms - motor_.comm.last_position_ms;
        if (elapsed_ms > POSITION_FEEDBACK_MAX_GAP_MS) {
            APP_LOGW(TAG, "Position feedback gap=%lums; resynchronizing", (unsigned long)elapsed_ms);
        } else if (!position_delta_is_plausible(delta, elapsed_ms, motor_.motion.max_speed_raw)) {
            restart_homing = true;
        } else {
            next_raw_ticks = motor_.position.raw_ticks + delta;
        }
    }
    motor_.position.raw_ticks         = next_raw_ticks;
    motor_.position.last_position_raw = feedback->position_raw;
    motor_.position.has_last_position = true;
    motor_.position.raw_valid         = true;
    motor_.comm.last_position_ms      = now_ms;
    if (restart_homing) {
        motor_.position.origin_valid  = false;
        motor_.telemetry.origin_valid = false;
        motor_.telemetry.position_um  = -1;
        restart_homing_after_feedback_error(now_ms);
    }
}

/** @brief 根据有效反馈更新电机状态。 */
static void accept_frame(const m0603b223_proto_telemetry_t *feedback, uint32_t now_ms)
{
    motor_.comm.last_response_ms = now_ms;
    motor_.telemetry.online      = true;
    if (feedback->command == M0603B223_PROTO_CMD_QUERY_MODE || feedback->command == M0603B223_PROTO_CMD_SET_MODE) {
        const bool speed_mode = feedback->mode == M0603B223_PROTO_MODE_SPEED;
        if (!speed_mode && motor_.motion.moving) {
            (void)stop_motion_safely();
        }
        motor_.telemetry.mode       = feedback->mode;
        motor_.telemetry.mode_ready = speed_mode;
    } else if (feedback->command == M0603B223_PROTO_CMD_FEEDBACK) {
        const bool ignore_stall = should_ignore_stall_fault(feedback->fault_code);
        if (feedback->fault_code != 0U && !ignore_stall) {
            latch_motor_fault(feedback->fault_code);
            return;
        }
        update_position_raw(feedback, now_ms);
        if (motor_.position.origin_valid) {
            const int64_t logical_ticks = motor_.position.origin_ticks - motor_.position.raw_ticks;
            int64_t       position      = logical_ticks * MICROMETERS_PER_REVOLUTION / POSITION_SCALE;
            if (position < 0) {
                position = 0;
            } else if (position > TRAVEL_UM) {
                position = TRAVEL_UM;
            }
            motor_.telemetry.position_um = (int32_t)position;
        } else {
            motor_.telemetry.position_um = -1;
        }
        motor_.telemetry.origin_valid = motor_.position.origin_valid;
        motor_.telemetry.fault_code   = ignore_stall ? 0U : feedback->fault_code;
    } else if (feedback->command == M0603B223_PROTO_CMD_CONTROL) {
        motor_.telemetry.control_valid = true;
        motor_.telemetry.speed_raw     = feedback->speed_raw;
        motor_.telemetry.current_raw   = feedback->current_raw;
        motor_.telemetry.temperature_c = feedback->temperature_c;
        const bool ignore_stall        = should_ignore_stall_fault(feedback->fault_code);
        if (feedback->fault_code != 0U && !ignore_stall) {
            latch_motor_fault(feedback->fault_code);
            return;
        }
        motor_.telemetry.fault_code = ignore_stall ? 0U : feedback->fault_code;
    }
}

/** @brief 从接收缓存重同步并消费所有完整有效帧。 */
static void consume_rx_frames(uint32_t now_ms)
{
    bool discarded = false;
    while (motor_.comm.rx_size >= M0603B223_PROTO_FRAME_SIZE) {
        m0603b223_proto_telemetry_t feedback;
        if (m0603b223_proto_parse(motor_.comm.rx, MOTOR_ID, &feedback) != M0603B223_PROTO_PARSE_INVALID) {
            accept_frame(&feedback, now_ms);
            motor_.comm.rx_size -= M0603B223_PROTO_FRAME_SIZE;
            memmove(motor_.comm.rx, motor_.comm.rx + M0603B223_PROTO_FRAME_SIZE, (size_t)motor_.comm.rx_size);
            continue;
        }
        discarded = true;
        --motor_.comm.rx_size;
        memmove(motor_.comm.rx, motor_.comm.rx + 1U, (size_t)motor_.comm.rx_size);
    }
    if (discarded) {
        //APP_LOGW(TAG, "Discarding invalid RX bytes before the next valid frame");
    }
}

/** @brief 读取串口数据并恢复任意顺序的反馈帧。 */
static bool receive_bytes(uint32_t now_ms)
{
    uint8_t data[32];
    size_t  received = 0U;
    if (!bsp_tray_m0603b223_read(data, sizeof(data), &received)) {
        APP_LOGE(TAG, "UART read failed");
        mark_communication_failed();
        return false;
    }
    for (size_t index = 0U; index < received; ++index) {
        if (motor_.comm.rx_size >= RX_BUFFER_CAPACITY) {
            motor_.comm.rx_size = 0U;
        }
        motor_.comm.rx[motor_.comm.rx_size++] = data[index];
    }
    consume_rx_frames(now_ms);
    return true;
}

/** @brief 根据机械零点逻辑位置计算目标物理速度。 */
static int16_t desired_speed(uint32_t now_ms)
{
    const bool    limit_active       = motor_.homing.limit_stable_active;
    const int64_t error              = (int64_t)motor_.motion.target_um - motor_.telemetry.position_um;
    const bool    seek_retract_limit = motor_.motion.target_um == 0 && !limit_active;
    const bool    within_tolerance =
        !seek_retract_limit && error >= -POSITION_TOLERANCE_UM && error <= POSITION_TOLERANCE_UM;
    const bool beyond_min = !seek_retract_limit && motor_.telemetry.position_um <= 0 && error < 0;
    const bool beyond_max = motor_.telemetry.position_um >= TRAVEL_UM && error > 0;
    if (within_tolerance || beyond_min || beyond_max) {
        motor_.motion.moving = false;
        return 0;
    }
    int64_t speed = -(error / 50);
    if (speed > motor_.motion.max_speed_raw)
        speed = motor_.motion.max_speed_raw;
    if (speed < -motor_.motion.max_speed_raw)
        speed = -motor_.motion.max_speed_raw;
    if (speed > 0 && limit_active) {
        begin_limit_settle(now_ms);
        return 0;
    }
    return (int16_t)speed;
}

bool drv_m0603b223_motor_init(void)
{
    if (motor_.initialized)
        return true;
    if (!bsp_tray_limit_init()) {
        return false;
    }
    if (!bsp_tray_m0603b223_init()) {
        bsp_tray_limit_deinit();
        return false;
    }
    memset(&motor_, 0, sizeof(motor_));
    motor_.initialized                 = true;
    motor_.motion.target_um            = 0;
    motor_.motion.max_speed_raw        = DEFAULT_MAX_SPEED_RAW;
    motor_.telemetry.position_um       = -1;
    motor_.telemetry.target_speed_rpm  = DEFAULT_MAX_SPEED_RAW / 10U;
    const uint32_t now_ms              = (uint32_t)(esp_timer_get_time() / 1000);
    motor_.comm.last_position_query_ms = now_ms - POSITION_QUERY_MS;
    motor_.comm.last_mode_query_ms     = now_ms - MODE_QUERY_MS;
    motor_.comm.last_version_query_ms  = now_ms - VERSION_QUERY_MS;
    motor_.comm.last_current_sample_ms = now_ms - CURRENT_SAMPLE_MS;
    motor_.comm.last_current_log_ms    = now_ms - 1000U;
    if (!id_setup_started_this_boot_ && !start_id_setup()) {
        bsp_tray_m0603b223_deinit();
        bsp_tray_limit_deinit();
        memset(&motor_, 0, sizeof(motor_));
        return false;
    }
    return true;
}

void drv_m0603b223_motor_deinit(void)
{
    if (motor_.initialized) {
        (void)stop_motion_safely();
        motor_.comm.tx.sent = false;
        send_queued_frame((uint32_t)(esp_timer_get_time() / 1000));
        bsp_tray_m0603b223_deinit();
        bsp_tray_limit_deinit();
        memset(&motor_, 0, sizeof(motor_));
    }
}

void drv_m0603b223_motor_poll(void)
{
    if (!motor_.initialized)
        return;
    const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
    (void)receive_bytes(now_ms);
    sample_limit(now_ms);
    sample_bus_current(now_ms);
    update_stall_clear_state(now_ms);
    if (motor_.telemetry.online && now_ms - motor_.comm.last_response_ms >= ONLINE_TIMEOUT_MS) {
        if (motor_.motion.moving)
            (void)stop_motion_safely();
        motor_.telemetry.online        = false;
        motor_.telemetry.mode_ready    = false;
        motor_.telemetry.control_valid = false;
        APP_LOGW(TAG, "Motor offline: feedback timeout");
    }
    if (motor_.motion.moving && now_ms - motor_.comm.last_position_ms >= POSITION_TIMEOUT_MS) {
        APP_LOGE(TAG, "Motor motion locked: position feedback timeout");
        (void)stop_motion_safely();
    }

    const bool id_setup_done = motor_.comm.id_frames_pending == 0U && !motor_.comm.id_write_failed;
    if (id_setup_done) {
        if (!motor_.telemetry.mode_ready && elapsed(now_ms, motor_.comm.last_mode_query_ms + MODE_QUERY_MS) &&
            enqueue_query(M0603B223_PROTO_CMD_QUERY_MODE)) {
            motor_.comm.last_mode_query_ms = now_ms;
        }
        if (elapsed(now_ms, motor_.comm.last_position_query_ms + POSITION_QUERY_MS) &&
            enqueue_query(M0603B223_PROTO_CMD_FEEDBACK)) {
            motor_.comm.last_position_query_ms = now_ms;
        }
        if (elapsed(now_ms, motor_.comm.last_version_query_ms + VERSION_QUERY_MS) &&
            enqueue_query(M0603B223_PROTO_CMD_QUERY_VERSION)) {
            motor_.comm.last_version_query_ms = now_ms;
        }
        const bool homing_active = motor_.homing.phase != MOTOR_HOMING_NOT_STARTED &&
                                   motor_.homing.phase != MOTOR_HOMING_DONE &&
                                   motor_.homing.phase != MOTOR_HOMING_FAILED;
        if (homing_active) {
            process_homing(now_ms);
        } else if (motor_.homing.phase == MOTOR_HOMING_DONE && motor_.homing.limit_read_failed) {
            fail_homing("limit input read failed");
        } else if (
            motor_.homing.phase == MOTOR_HOMING_DONE && motor_.telemetry.mode_ready && !motor_.motion.fault_latched) {
            if (motor_.motion.moving) {
                const int16_t speed = desired_speed(now_ms);
                (void)enqueue_control(speed, speed == 0);
                motor_.motion.zero_sent = speed == 0;
            } else if (
                !motor_.telemetry.control_valid &&
                (!motor_.motion.zero_sent || elapsed(now_ms, motor_.comm.last_zero_control_ms + CONTROL_RETRY_MS))) {
                if (enqueue_control(0, false)) {
                    motor_.motion.zero_sent          = true;
                    motor_.comm.last_zero_control_ms = now_ms;
                }
            } else if (motor_.telemetry.control_valid && !motor_.motion.zero_sent) {
                if (enqueue_control(0, false)) {
                    motor_.motion.zero_sent          = true;
                    motor_.comm.last_zero_control_ms = now_ms;
                }
            }
        }
    }
    send_queued_frame(now_ms);
}

/** @brief 在本次主控上电周期内启动一次五帧 ID 设置序列。 */
static bool start_id_setup(void)
{
    if (!motor_.initialized || id_setup_started_this_boot_) {
        return false;
    }
    uint8_t frame[M0603B223_PROTO_FRAME_SIZE];
    if (!m0603b223_proto_build_set_id(MOTOR_ID, frame))
        return false;
    motor_.comm.tx.count          = 0U;
    id_setup_started_this_boot_   = true;
    motor_.comm.id_frames_pending = 5U;
    for (uint8_t index = 0U; index < 5U; ++index) {
        if (!enqueue_frame(frame)) {
            motor_.comm.id_write_failed = true;
            id_setup_started_this_boot_ = false;
            return false;
        }
    }
    motor_.telemetry.mode_ready    = false;
    motor_.telemetry.control_valid = false;
    motor_.motion.zero_sent        = false;
    APP_LOGI(TAG, "Motor power-on ID sequence queued: id=%u", (unsigned int)MOTOR_ID);
    return true;
}

bool drv_m0603b223_motor_start_homing(void)
{
    if (!motor_.initialized || motor_.motion.fault_latched || motor_.comm.id_write_failed) {
        return false;
    }
    if (motor_.homing.phase == MOTOR_HOMING_DONE) {
        return true;
    }
    if (motor_.homing.phase == MOTOR_HOMING_FAILED) {
        return false;
    }
    if (motor_.homing.phase != MOTOR_HOMING_NOT_STARTED) {
        return true;
    }
    motor_.homing.phase                    = MOTOR_HOMING_WAITING;
    motor_.homing.overall_deadline_ms      = (uint32_t)(esp_timer_get_time() / 1000) + HOMING_TIMEOUT_MS;
    motor_.homing.deadline_ms              = motor_.homing.overall_deadline_ms;
    motor_.homing.stable_samples           = 0U;
    motor_.homing.settle_retry_count       = 0U;
    motor_.homing.limit_filter_initialized = false;
    motor_.motion.moving                   = false;
    motor_.motion.target_um                = 0;
    APP_LOGI(TAG, "Homing requested");
    return true;
}

bool drv_m0603b223_motor_set_target(int32_t target_um)
{
    const uint32_t now_ms         = (uint32_t)(esp_timer_get_time() / 1000);
    const bool     feedback_ready = motor_.initialized && motor_.telemetry.online && motor_.telemetry.mode_ready &&
                                motor_.position.origin_valid && motor_.homing.phase == MOTOR_HOMING_DONE;
    const bool setup_ready =
        !motor_.motion.fault_latched && motor_.comm.id_frames_pending == 0U && !motor_.comm.id_write_failed;
    const bool target_in_range = target_um >= 0 && target_um <= TRAVEL_UM;
    const bool feedback_fresh  = now_ms - motor_.comm.last_position_ms < POSITION_TIMEOUT_MS;
    if (!feedback_ready || !setup_ready || !target_in_range || !feedback_fresh) {
        APP_LOGW(TAG, "Motor target rejected: feedback unavailable, stale or fault latched");
        return false;
    }
    motor_.motion.target_um = target_um;
    motor_.motion.moving    = true;
    motor_.motion.zero_sent = false;
    return true;
}

bool drv_m0603b223_motor_set_speed_limit_rpm(uint16_t speed_rpm)
{
    const uint16_t hard_max_speed_rpm = HARD_MAX_SPEED_RAW / 10U;
    if (!motor_.initialized || speed_rpm == 0U || speed_rpm > hard_max_speed_rpm) {
        return false;
    }
    motor_.motion.max_speed_raw       = (int16_t)(speed_rpm * 10U);
    motor_.telemetry.target_speed_rpm = speed_rpm;
    return true;
}

bool drv_m0603b223_motor_stop(void)
{
    const bool cancel_homing =
        motor_.homing.phase == MOTOR_HOMING_WAITING || motor_.homing.phase == MOTOR_HOMING_RELEASING ||
        motor_.homing.phase == MOTOR_HOMING_RELEASE_SETTLING || motor_.homing.phase == MOTOR_HOMING_SEEKING;
    if (cancel_homing) {
        fail_homing("cancelled by stop");
        return false;
    }
    const bool already_stopped = !motor_.motion.moving && motor_.telemetry.speed_raw == 0;
    motor_.motion.moving       = false;
    if (!motor_.initialized || !motor_.telemetry.mode_ready)
        return false;
    if (motor_.comm.id_frames_pending > 0U)
        return already_stopped;
    if (already_stopped && motor_.motion.zero_sent)
        return true;
    motor_.comm.tx.count    = 0U;
    motor_.motion.zero_sent = true;
    return enqueue_control(0, true);
}

bool drv_m0603b223_motor_get_telemetry(drv_m0603b223_telemetry_t *telemetry)
{
    if (!motor_.initialized || telemetry == NULL)
        return false;
    *telemetry        = motor_.telemetry;
    telemetry->moving = motor_.motion.moving || motor_.telemetry.speed_raw != 0;
    return true;
}
