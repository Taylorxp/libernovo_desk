/**
 * @file drv_m0603_link.c
 * @brief 用独立任务串行访问旧 M0603B223 驱动并维护高频遥测快照。
 */
#include "drv_m0603_link.h"
#include "m0603_config_jobs.h"
#include "m0603_homing.h"
#include "m0603_link_mailbox.h"
#include "m0603_monitor.h"
#include "osal_api.h"
#include <stdatomic.h>

#include <math.h>
#include <stddef.h>

#include "app_log.h"
#include "app_mechanics.h"
#include "drv_m0603b223_motor.h"

enum {
    OUTER_LIMIT_REPORT_LOG_INTERVAL_MS = 1000U
};

static const char *const TAG = "m0603_link";
/** @brief M0603 交付与反馈共享边界；保留原 link lock、原子标志和独立唤醒。 */
typedef struct link_shared_context {
    void (*wake)(void);
    osal_critical_t      lock;
    m0603_link_mailbox_t mailbox;
    drv_m0603_snapshot_t snapshot;
    drv_m0603_config_t   config_snapshot;
    atomic_bool          started;
    /* 主动查询独立于运动邮箱，仅由通信任务消费，访问时使用 lock_。 */
    bool status_query_pending;
} link_shared_context_t;

static link_shared_context_t link_shared_ = {
    .lock = OSAL_CRITICAL_INITIALIZER,
};
/** @brief P7 通信 owner 的目标、保护监测和边沿报告。 */
typedef struct link_motion_context {
    m0603_monitor_t monitor;
    float           last_command_target_mm;
    /* 记录外端锁存期间实时位置上报日志的上次时刻。 */
    uint32_t outer_limit_report_log_ms;
} link_motion_context_t;

static link_motion_context_t link_motion_;
/* 仅随动减速阶段延长推进观察窗，避免最低 0.1 rpm 被误判停滞。 */
/** @brief 运行时电机配置保存事务、重试和运动准入门禁。 */
typedef struct link_store_context {
    uint32_t config_save_retry_ms;
    /* 母线遇阻判据按新鲜母线样本计数，不依赖速度变化。 */
    bool config_save_pending;
    bool config_save_auto;
    bool config_store_gate; /**< 持 link lock：存储在途时禁止新普通电机命令，STOP 永远放行。 */
} link_store_context_t;

static link_store_context_t link_store_;

/* 按电机反馈的 4 A / 32767 满量程把原始电流转换为 mA。 */

/** @brief 独立映射真实回零阶段；旧业务/协议仍使用原点有效性投影。 */
static drv_m0603_homing_phase_t prv_homing_phase(uint8_t phase)
{
    switch (phase) {
    case MOTOR_HOMING_NOT_STARTED:
        return DRV_M0603_HOMING_NOT_STARTED;
    case MOTOR_HOMING_WAITING:
        return DRV_M0603_HOMING_WAITING;
    case MOTOR_HOMING_SEEKING:
        return DRV_M0603_HOMING_SEEKING;
    case MOTOR_HOMING_LIMIT_SETTLING:
        return DRV_M0603_HOMING_LIMIT_SETTLING;
    case MOTOR_HOMING_DONE:
        return DRV_M0603_HOMING_DONE;
    case MOTOR_HOMING_FAILED:
        return DRV_M0603_HOMING_FAILED;
    case MOTOR_HOMING_RECOVERING:
        return DRV_M0603_HOMING_RECOVERING;
    default:
        return DRV_M0603_HOMING_UNKNOWN;
    }
}

/* 把驱动原始遥测转换为与具体电机无关的应用快照。 */
static void update_snapshot(void)
{
    drv_m0603b223_telemetry_t telemetry = { 0 };
    drv_m0603_config_t        config    = { 0 };
    if (!drv_m0603b223_motor_get_telemetry(&telemetry)) {
        return;
    }
    (void)drv_m0603b223_motor_get_config(&config);
    drv_m0603_snapshot_t snapshot = {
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
        .target_mm                        = link_motion_.last_command_target_mm,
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
        .homing_diagnostic = {
            .phase = prv_homing_phase(telemetry.homing_stage),
            .last_reason = telemetry.homing_reason,
            .valid = true,
        },
        .sampled_ms                       = (uint32_t)(osal_now_us() / 1000),
    };
    osal_critical_enter(&link_shared_.lock);
    const bool outer_limit = link_shared_.snapshot.outer_limit_reached;
    /* 周期失败持久保存，快照刷新和普通停车不能抹掉遇阻终态。 */
    snapshot.position_sampled_ms  = telemetry.position_sampled_ms;
    snapshot.velocity_sampled_ms  = telemetry.velocity_sampled_ms;
    snapshot.motion_cycle_id      = link_shared_.snapshot.motion_cycle_id;
    snapshot.motion_failure       = link_shared_.snapshot.motion_failure;
    bool log_outer_limit_position = false;
    if (outer_limit) {
        /* 外端锁存期间位置与目标保持真实值，供上位机实时刷新。 */
        snapshot.outer_limit_reached = true;
        snapshot.fault               = false;
        /* 手动推拉使位置变化达到 1 mm 时按 1 s 限频记录，便于核对实时上报。 */
        if (fabsf(snapshot.position_mm - link_shared_.snapshot.position_mm) >= 1.0F &&
            snapshot.sampled_ms - link_motion_.outer_limit_report_log_ms >= OUTER_LIMIT_REPORT_LOG_INTERVAL_MS) {
            link_motion_.outer_limit_report_log_ms = snapshot.sampled_ms;
            log_outer_limit_position               = true;
        }
    }
    link_shared_.snapshot        = snapshot;
    link_shared_.config_snapshot = config;
    osal_critical_exit(&link_shared_.lock);
    if (log_outer_limit_position) {
        APP_LOGI(
            TAG, "Outer limit live report: position_mm=%.3f target_mm=%.3f", (double)snapshot.position_mm,
            (double)snapshot.target_mm);
    }
}

/* 在通信任务内记录当前周期终态；普通定位与随动共用，失败后同周期请求不再执行。 */
static void prv_record_motion_failure(drv_m0603_motion_failure_t failure)
{
    osal_critical_enter(&link_shared_.lock);
    const uint32_t cycle_id = link_shared_.snapshot.motion_cycle_id;
    const bool     changed  = link_shared_.snapshot.motion_failure == DRV_M0603_MOTION_OK;
    if (changed) {
        link_shared_.snapshot.motion_failure = failure;
    }
    osal_critical_exit(&link_shared_.lock);
    if (changed) {
        APP_LOGW(TAG, "Motion failed cycle=%lu reason=%u", (unsigned long)cycle_id, (unsigned)failure);
    }
}

/* 清空母线遇阻样本计数，供新命令、停止和条件失效时复用。 */
/** @brief 只有 Link 写跨任务发布快照，监测组件仅提出外端锁存。 */
static void latch_outer_limit(void)
{
    osal_critical_enter(&link_shared_.lock);
    link_shared_.snapshot.outer_limit_reached = true;
    link_shared_.snapshot.fault               = false;
    osal_critical_exit(&link_shared_.lock);
}
static void monitor_step(uint32_t now_ms)
{
    drv_m0603_snapshot_t snapshot;
    drv_m0603_config_t   config;
    osal_critical_enter(&link_shared_.lock);
    snapshot = link_shared_.snapshot;
    config   = link_shared_.config_snapshot;
    osal_critical_exit(&link_shared_.lock);
    const m0603_monitor_input_t input = { .snapshot    = &snapshot,
                                          .config      = &config,
                                          .stop        = drv_m0603b223_motor_speed_loop_stall_stop,
                                          .failure     = prv_record_motion_failure,
                                          .latch_outer = latch_outer_limit };
    m0603_monitor_step(&link_motion_.monitor, &input, now_ms);
}

/* 整体受理一轮随动目标；外端锁存按真实驱动位置判断方向。 */
static void prv_execute_motion(const drv_m0603_motion_request_t *request)
{
    osal_critical_enter(&link_shared_.lock);
    const bool same_cycle_failed = link_shared_.snapshot.motion_cycle_id == request->cycle_id &&
                                   link_shared_.snapshot.motion_failure != DRV_M0603_MOTION_OK;
    const bool outer_limit = link_shared_.snapshot.outer_limit_reached;
    if (!same_cycle_failed) {
        link_shared_.snapshot.motion_cycle_id = request->cycle_id;
        link_shared_.snapshot.motion_failure  = DRV_M0603_MOTION_OK;
    }
    osal_critical_exit(&link_shared_.lock);
    if (same_cycle_failed) {
        return;
    }
    drv_m0603b223_telemetry_t telemetry = { 0 };
    if (!drv_m0603b223_motor_get_telemetry(&telemetry)) {
        prv_record_motion_failure(DRV_M0603_MOTION_REJECTED);
        return;
    }
    const drv_m0603b223_motion_request_t motion = {
        .target_um          = request->target_um,
        .deceleration_um    = request->deceleration_um,
        .settle_ms          = request->settle_ms,
        .seek_retract_limit = request->seek_retract_limit,
    };
    if (!drv_m0603b223_motor_set_motion(&motion)) {
        prv_record_motion_failure(DRV_M0603_MOTION_REJECTED);
        return;
    }
    osal_critical_enter(&link_shared_.lock);
    /* 新随动周期受理后解除外端锁存，遇阻只终止上一周期。 */
    link_shared_.snapshot.outer_limit_reached = false;
    osal_critical_exit(&link_shared_.lock);
    if (outer_limit) {
        APP_LOGI(TAG, "Outer limit cleared by follow target: target_um=%ld", (long)request->target_um);
    }
    link_motion_.last_command_target_mm = (float)request->target_um / 1000.0F;
    m0603_monitor_target(
        &link_motion_.monitor, &(m0603_monitor_target_t){ .position_mm     = (float)telemetry.position_um / 1000.0F,
                                                          .deceleration_um = request->deceleration_um,
                                                          .now_ms          = (uint32_t)(osal_now_us() / 1000) });
    APP_LOGD(
        TAG, "Follow motion accepted cycle=%lu target_um=%ld", (unsigned long)request->cycle_id,
        (long)request->target_um);
}

/* 在通信任务中执行一条最新值命令。 */
/** @brief P7 只复制满足原静止和参数确认条件的完整配置；慢池写 NVS。 */
static bool queue_config_save(bool automatic)
{
    drv_m0603_config_t snapshot;
    if (!drv_m0603b223_motor_save_snapshot(&snapshot))
        return false;
    osal_critical_enter(&link_shared_.lock);
    const bool allowed = !link_store_.config_store_gate && link_shared_.mailbox.normal.type == LINK_COMMAND_NONE &&
                         link_shared_.mailbox.urgent.type == LINK_COMMAND_NONE && !link_shared_.mailbox.stop_active;
    if (allowed)
        link_store_.config_store_gate = true;
    osal_critical_exit(&link_shared_.lock);
    if (!allowed)
        return false;
    if (!m0603_config_jobs_submit(&snapshot)) {
        osal_critical_enter(&link_shared_.lock);
        link_store_.config_store_gate = false;
        osal_critical_exit(&link_shared_.lock);
        return false;
    }
    link_store_.config_save_auto = automatic;
    return true;
}

/** @brief 每拍消费实际写入结果；自动持久化失败限频再申请最新安全快照。 */
static void service_config_save(uint32_t now_ms)
{
    app_status_t result;
    if (m0603_config_jobs_take(&result)) {
        osal_critical_enter(&link_shared_.lock);
        link_store_.config_store_gate = false;
        osal_critical_exit(&link_shared_.lock);
        if (result == APP_OK) {
            APP_LOGI(TAG, "Motor config saved to NVS");
        } else {
            APP_LOGW(TAG, "Motor config save failed: %s", app_status_name(result));
            if (link_store_.config_save_auto) {
                link_store_.config_save_pending  = true;
                link_store_.config_save_retry_ms = now_ms + 1000U;
            }
        }
        link_store_.config_save_auto = false;
    }
    if (link_store_.config_save_pending && (int32_t)(now_ms - link_store_.config_save_retry_ms) >= 0 &&
        queue_config_save(true))
        link_store_.config_save_pending = false;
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
        if (!isfinite(target_mm)) {
            APP_LOGW(TAG, "Motor target rejected: non-finite value");
            break;
        }
        if (target_mm < 0.0F) {
            target_mm = 0.0F;
        }
        if (target_mm > APP_TRAY_COMMAND_MAX_MM) {
            target_mm = APP_TRAY_COMMAND_MAX_MM;
        }
        bool  outer_limit         = false;
        float current_position_mm = 0.0F;
        osal_critical_enter(&link_shared_.lock);
        outer_limit         = link_shared_.snapshot.outer_limit_reached;
        current_position_mm = link_shared_.snapshot.position_mm;
        osal_critical_exit(&link_shared_.lock);
        /* 新位置命令允许任意方向，驱动受理后解除外端锁存并重新控制。 */
        if (drv_m0603b223_motor_set_target((int32_t)(target_mm * 1000.0F))) {
            osal_critical_enter(&link_shared_.lock);
            link_shared_.snapshot.outer_limit_reached = false;
            link_shared_.snapshot.motion_cycle_id     = 0U;
            link_shared_.snapshot.motion_failure      = DRV_M0603_MOTION_OK;
            osal_critical_exit(&link_shared_.lock);
            if (outer_limit) {
                APP_LOGI(
                    TAG, "Outer limit cleared by position target: target_mm=%.3f position_mm=%.3f", (double)target_mm,
                    (double)current_position_mm);
            }
            link_motion_.last_command_target_mm = target_mm;
            m0603_monitor_target(
                &link_motion_.monitor, &(m0603_monitor_target_t){ .position_mm = current_position_mm,
                                                                  .ordinary    = true,
                                                                  .now_ms      = (uint32_t)(osal_now_us() / 1000) });
        } else {
            osal_critical_enter(&link_shared_.lock);
            link_shared_.snapshot.motion_cycle_id = 0U;
            link_shared_.snapshot.motion_failure  = DRV_M0603_MOTION_REJECTED;
            osal_critical_exit(&link_shared_.lock);
        }
        break;
    }
    case LINK_COMMAND_SPEED:
        if (!isfinite(command->value) || command->value < 0.0F || command->value > 65535.0F) {
            APP_LOGW(TAG, "Motor speed rejected: out of range");
            break;
        }
        (void)drv_m0603b223_motor_set_speed_limit_rpm((uint16_t)command->value);
        break;
    case LINK_COMMAND_HOME:
        /* 显式回零建立独立运动身份，不能继承随动失败。 */
        osal_critical_enter(&link_shared_.lock);
        link_shared_.snapshot.outer_limit_reached = false;
        link_shared_.snapshot.motion_cycle_id     = 0U;
        link_shared_.snapshot.motion_failure      = DRV_M0603_MOTION_OK;
        osal_critical_exit(&link_shared_.lock);
        m0603_monitor_stop(&link_motion_.monitor, true);
        if (!drv_m0603b223_motor_start_homing())
            prv_record_motion_failure(DRV_M0603_MOTION_REJECTED);
        break;
    case LINK_COMMAND_STOP:
        osal_critical_enter(&link_shared_.lock);
        link_motion_.last_command_target_mm = link_shared_.snapshot.position_mm;
        osal_critical_exit(&link_shared_.lock);
        m0603_monitor_stop(&link_motion_.monitor, false);
        (void)drv_m0603b223_motor_stop();
        break;
    case LINK_COMMAND_EMERGENCY_STOP:
        osal_critical_enter(&link_shared_.lock);
        link_motion_.last_command_target_mm = link_shared_.snapshot.position_mm;
        osal_critical_exit(&link_shared_.lock);
        m0603_monitor_stop(&link_motion_.monitor, false);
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
        if (!drv_m0603b223_motor_set_config_param((drv_m0603_config_param_t)command->index, command->signed_value)) {
            APP_LOGW(TAG, "Motor config set rejected: param=%u", (unsigned int)command->index);
        } else if (command->flag) {
            link_store_.config_save_retry_ms = (uint32_t)(osal_now_us() / 1000);
            link_store_.config_save_pending  = true;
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
bool drv_m0603_link_step(void)
{
    if (!link_shared_.started)
        return false;
    /* 命令领取在线性化锁内进行；同一轮先停后轮询，不执行后续普通命令。 */
    osal_critical_enter(&link_shared_.lock);
    const link_command_t command              = m0603_link_mailbox_take(&link_shared_.mailbox, false);
    const bool           status_query_pending = link_shared_.status_query_pending;
    link_shared_.status_query_pending         = false;
    osal_critical_exit(&link_shared_.lock);

    execute_command(&command);
    /* 普通命令处理期间到达的 STOP 必须在本轮 UART poll 前再次检查。 */
    osal_critical_enter(&link_shared_.lock);
    const link_command_t stop = m0603_link_mailbox_take(&link_shared_.mailbox, true);
    osal_critical_exit(&link_shared_.lock);
    execute_command(&stop);
    if (status_query_pending) {
        (void)drv_m0603b223_motor_query_status();
    }
    drv_m0603b223_motor_poll();
    update_snapshot();
    osal_critical_enter(&link_shared_.lock);
    m0603_link_mailbox_finish_stop(&link_shared_.mailbox);
    osal_critical_exit(&link_shared_.lock);
    const uint32_t now_ms = (uint32_t)(osal_now_us() / 1000);
    service_config_save(now_ms);
    /* 遇阻只由母线电流判据、位置进度看门狗和电机故障位负责。 */
    monitor_step(now_ms);
    return true;
}

/** @brief 只确认邮箱准入，满载或停止屏障显式拒绝；不宣称设备已经执行。 */
static app_status_t submit_command(const link_command_t *command, bool urgent)
{
    if (command == NULL)
        return APP_ERR_INVALID_ARG;
    osal_critical_enter(&link_shared_.lock);
    const app_status_t result = link_shared_.started
                                    ? (!urgent && link_store_.config_store_gate
                                           ? APP_ERR_NOT_FINISHED
                                           : m0603_link_mailbox_submit(&link_shared_.mailbox, command, urgent))
                                    : APP_ERR_INVALID_STATE;
    osal_critical_exit(&link_shared_.lock);
    if (result == APP_OK)
        link_shared_.wake();
    return result;
}

app_status_t drv_m0603_link_prepare(void (*wake)(void))
{
    if (!wake || (link_shared_.wake && link_shared_.wake != wake))
        return APP_ERR_INVALID_ARG;
    if (!link_shared_.wake)
        link_shared_.wake = wake;
    if (link_shared_.started) {
        return APP_OK;
    }
    if (!drv_m0603b223_motor_init()) {
        return APP_FAIL;
    }
    link_store_.config_save_pending  = false;
    link_store_.config_save_auto     = false;
    link_store_.config_save_retry_ms = (uint32_t)(osal_now_us() / 1000);
    link_shared_.started             = true;
    /* 每次启动从空查询标志开始，初始化失败时不留下待处理请求。 */
    osal_critical_enter(&link_shared_.lock);
    link_shared_.status_query_pending = false;
    link_shared_.mailbox              = (m0603_link_mailbox_t){ 0 };
    link_store_.config_store_gate     = false;
    link_shared_.snapshot             = (drv_m0603_snapshot_t){ .position_mm = -1.0F };
    osal_critical_exit(&link_shared_.lock);
    link_motion_.monitor                = (m0603_monitor_t){ 0 };
    link_motion_.last_command_target_mm = 0.0F;
    APP_LOGI(TAG, "Motion mailbox reset on start");
    return APP_OK;
}

void drv_m0603_link_request_stop(void)
{
    if (!link_shared_.started) {
        return;
    }
    link_shared_.started = false;
    link_shared_.wake();
}

void drv_m0603_link_release(void)
{
    /* 通信任务已退出，丢弃尚未发送的查询，避免下次启动误发。 */
    osal_critical_enter(&link_shared_.lock);
    link_shared_.status_query_pending     = false;
    link_shared_.mailbox                  = (m0603_link_mailbox_t){ 0 };
    link_store_.config_store_gate         = false;
    link_shared_.snapshot.motion_cycle_id = 0U;
    link_shared_.snapshot.motion_failure  = DRV_M0603_MOTION_OK;
    osal_critical_exit(&link_shared_.lock);
    m0603_monitor_stop(&link_motion_.monitor, true);
    APP_LOGI(TAG, "Motion mailbox cleared on stop");
    link_store_.config_save_pending = false;
    link_store_.config_save_auto    = false;
    drv_m0603b223_motor_deinit();
}

app_status_t drv_m0603_link_set_target_mm(float target_mm)
{
    const link_command_t command = { .type = LINK_COMMAND_TARGET, .value = target_mm };
    return submit_command(&command, false);
}

/* 随动位置与曲线只写一次邮箱，不借助全局速度配置实现减速。 */
app_status_t drv_m0603_link_set_motion(const drv_m0603_motion_request_t *request)
{
    if (request == NULL || request->cycle_id == 0U || request->target_um < 0 ||
        request->target_um > (int32_t)(APP_TRAY_COMMAND_MAX_MM * 1000.0F) || request->settle_ms == 0U) {
        APP_LOGW(TAG, "Follow mailbox request rejected: invalid profile");
        return APP_ERR_INVALID_ARG;
    }
    const link_command_t command = { .type = LINK_COMMAND_MOTION, .motion = *request };
    return submit_command(&command, false);
}

app_status_t drv_m0603_link_set_speed_rpm(uint16_t speed_rpm)
{
    const link_command_t command = { .type = LINK_COMMAND_SPEED, .value = (float)speed_rpm };
    return submit_command(&command, false);
}

app_status_t drv_m0603_link_set_acceleration_ms_per_rpm(uint8_t acceleration_ms_per_rpm)
{
    const link_command_t command = {
        .type         = LINK_COMMAND_CONFIG_SET,
        .signed_value = acceleration_ms_per_rpm,
        .index        = (uint8_t)DRV_M0603_PARAM_ACCELERATION,
        .flag         = true,
    };
    return submit_command(&command, false);
}

app_status_t drv_m0603_link_set_speed_loop_stall_bus_current_raw(uint16_t current_raw)
{
    const link_command_t command = {
        .type         = LINK_COMMAND_CONFIG_SET,
        .signed_value = current_raw,
        /* 遇阻阈值统一写母线电流参数，Iq 阈值仅保留历史配置兼容。 */
        .index = (uint8_t)DRV_M0603_PARAM_SPEED_LOOP_STALL_BUS_CURRENT_RAW,
        .flag  = true,
    };
    return submit_command(&command, false);
}

app_status_t drv_m0603_link_home(void)
{
    const link_command_t command = { .type = LINK_COMMAND_HOME };
    return submit_command(&command, false);
}

app_status_t drv_m0603_link_stop_motion(void)
{
    const link_command_t command = { .type = LINK_COMMAND_STOP };
    return submit_command(&command, true);
}

app_status_t drv_m0603_link_emergency_stop(void)
{
    const link_command_t command = { .type = LINK_COMMAND_EMERGENCY_STOP };
    return submit_command(&command, true);
}

app_status_t drv_m0603_link_clear_fault(void)
{
    const link_command_t command = { .type = LINK_COMMAND_CLEAR_FAULT };
    return submit_command(&command, false);
}

/* 仅提交独立查询标志，UART 队列仍只由通信任务访问。 */
app_status_t drv_m0603_link_query_status(void)
{
    if (!link_shared_.started) {
        APP_LOGW(TAG, "Motor status query rejected: link is not started");
        return APP_ERR_INVALID_STATE;
    }
    osal_critical_enter(&link_shared_.lock);
    link_shared_.status_query_pending = true;
    osal_critical_exit(&link_shared_.lock);
    link_shared_.wake();
    APP_LOGI(TAG, "Motor status query submitted: command=0x%02X", 0x75U);
    return APP_OK;
}

bool drv_m0603_link_get_snapshot(drv_m0603_snapshot_t *snapshot)
{
    if (snapshot == NULL || !link_shared_.started) {
        return false;
    }
    osal_critical_enter(&link_shared_.lock);
    *snapshot = link_shared_.snapshot;
    osal_critical_exit(&link_shared_.lock);
    return true;
}

bool drv_m0603_link_set_uart_log_enabled(bool enabled)
{
    return drv_m0603b223_motor_set_uart_log_enabled(enabled);
}

bool drv_m0603_link_get_uart_log_enabled(void)
{
    return drv_m0603b223_motor_get_uart_log_enabled();
}

app_status_t drv_m0603_link_set_speed_pi(uint8_t segment, bool integral, uint32_t value)
{
    const link_command_t command = {
        .type           = LINK_COMMAND_SPEED_PI_SET,
        .unsigned_value = value,
        .index          = segment,
        .flag           = integral,
    };
    return submit_command(&command, false);
}

app_status_t drv_m0603_link_reset_speed_pi(void)
{
    const link_command_t command = { .type = LINK_COMMAND_SPEED_PI_RESET };
    return submit_command(&command, false);
}

app_status_t drv_m0603_link_set_config_param(drv_m0603_config_param_t param, int32_t value)
{
    const link_command_t command = {
        .type         = LINK_COMMAND_CONFIG_SET,
        .signed_value = value,
        .index        = (uint8_t)param,
    };
    return submit_command(&command, false);
}

app_status_t drv_m0603_link_reset_config(void)
{
    const link_command_t command = { .type = LINK_COMMAND_CONFIG_RESET };
    return submit_command(&command, false);
}

app_status_t drv_m0603_link_save_config(void)
{
    const link_command_t command = { .type = LINK_COMMAND_CONFIG_SAVE };
    return submit_command(&command, false);
}

bool drv_m0603_link_get_config(drv_m0603_config_t *config)
{
    if (config == NULL || !link_shared_.started) {
        return false;
    }
    osal_critical_enter(&link_shared_.lock);
    *config = link_shared_.config_snapshot;
    osal_critical_exit(&link_shared_.lock);
    return true;
}

bool drv_m0603_link_store_start(void (*wake)(void))
{
    return m0603_config_jobs_start(wake);
}

void drv_m0603_link_store_stop(void)
{
    m0603_config_jobs_stop();
}

void drv_m0603_link_store_step(uint32_t now_ms)
{
    m0603_config_jobs_step(now_ms);
}
