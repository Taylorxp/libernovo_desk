/**
 * @file od2_m0603_driver_adapter.c
 * @brief 在组合根把 M0603 驱动操作转换为小桌板通用注册描述。
 */
#include "od2_motor_console.h"
#include "od2_tray_device.h"

#include <stddef.h>

#include "app_log.h"
#include "od2_m0603_link.h"
#include "od2_mechanics.h"

/* 启动 M0603 通信任务。 */
static od2_status_t prv_start(void *context)
{
    void (*const *slot)(void) = context;
    return od2_m0603_link_prepare(*slot);
}

/* 停止并释放 M0603 通信资源。 */
static void prv_stop(void *context)
{
    (void)context;
    od2_m0603_link_request_stop();
}

/* 将通用微米目标转换为 M0603 毫米目标。 */
static od2_status_t prv_set_target(void *context, int32_t target_um)
{
    (void)context;
    return od2_m0603_link_set_target_mm((float)target_um / 1000.0F);
}

/* 将通用随动请求整体交给通信邮箱，避免速度和位置相互覆盖。 */
static od2_status_t prv_set_motion(void *context, const od2_keyboard_motion_request_t *request)
{
    (void)context;
    if (request == NULL) {
        return OD2_ERR_INVALID_ARG;
    }
    const od2_m0603_motion_request_t motion = {
        .target_um          = request->target_um,
        .deceleration_um    = request->deceleration_um,
        .cycle_id           = request->cycle_id,
        .settle_ms          = request->settle_ms,
        .seek_retract_limit = request->seek_retract_limit,
    };
    APP_LOGD(
        "keyboard_driver", "Follow motion submitted cycle=%lu target_um=%ld", (unsigned long)motion.cycle_id,
        (long)motion.target_um);
    return od2_m0603_link_set_motion(&motion);
}

/* 设置 M0603 速度限制。 */
static od2_status_t prv_set_speed(void *context, uint16_t speed_rpm)
{
    (void)context;
    return od2_m0603_link_set_speed_rpm(speed_rpm);
}

/* 直接设置 M0603 速度环加速度，不进行单位换算。 */
static od2_status_t prv_set_acceleration(void *context, uint8_t acceleration_ms_per_rpm)
{
    (void)context;
    return od2_m0603_link_set_acceleration_ms_per_rpm(acceleration_ms_per_rpm);
}

/* 原样设置速度环母线电流遇阻阈值，不进行单位换算。 */
static od2_status_t prv_set_speed_loop_stall_bus_current(void *context, uint16_t current_raw)
{
    (void)context;
    /* 上层遇阻阈值直接写母线电流参数，不再修改已停用的 Iq 阈值。 */
    return od2_m0603_link_set_speed_loop_stall_bus_current_raw(current_raw);
}

/* 请求 M0603 物理限位回零。 */
static od2_status_t prv_home(void *context)
{
    (void)context;
    return od2_m0603_link_home();
}

/* 执行 M0603 受控停止。 */
static od2_status_t prv_stop_motion(void *context)
{
    (void)context;
    return od2_m0603_link_stop_motion();
}

/* 执行 M0603 急停。 */
static od2_status_t prv_emergency_stop(void *context)
{
    (void)context;
    return od2_m0603_link_emergency_stop();
}

/* 清除 M0603 在反馈安全后可恢复的软件锁存。 */
static od2_status_t prv_clear_fault(void *context)
{
    (void)context;
    return od2_m0603_link_clear_fault();
}

/* 将 M0603 遥测转换为键盘通用快照。 */
static bool prv_get_snapshot(void *context, od2_keyboard_snapshot_t *snapshot)
{
    (void)context;
    od2_m0603_snapshot_t driver_snapshot = { 0 };
    if (snapshot == NULL || !od2_m0603_link_get_snapshot(&driver_snapshot)) {
        return false;
    }
    od2_keyboard_state_t state = OD2_KEYBOARD_IDLE;
    if (driver_snapshot.outer_limit_reached) {
        state = OD2_KEYBOARD_OUTER_LIMIT;
    } else if (driver_snapshot.fault) {
        state = OD2_KEYBOARD_FAULT;
    } else if (!driver_snapshot.online) {
        state = OD2_KEYBOARD_OFFLINE;
    } else if (driver_snapshot.moving && !driver_snapshot.origin_valid) {
        state = OD2_KEYBOARD_HOMING;
    } else if (driver_snapshot.moving) {
        state = OD2_KEYBOARD_MOVING;
    }
    *snapshot = (od2_keyboard_snapshot_t){
        .online              = driver_snapshot.online,
        .origin_valid        = driver_snapshot.origin_valid,
        .limit_active        = driver_snapshot.limit_active,
        .moving              = driver_snapshot.moving,
        .fault               = driver_snapshot.fault,
        .fault_latched       = driver_snapshot.fault_latched,
        .mode_failed         = driver_snapshot.mode_failed,
        .homing_failed       = driver_snapshot.homing_failed,
        .outer_limit_reached = driver_snapshot.outer_limit_reached,
        .speed_loop_active   = driver_snapshot.speed_loop_active,
        .current_loop_active = driver_snapshot.current_loop_active,
        /* M0603 以电流环确认静止工作模式，实际停稳仍分别由反馈判断。 */
        .idle_mode_verified = driver_snapshot.current_loop_active,
        .state              = state,
        .position_mm        = driver_snapshot.position_mm,
        .target_mm          = driver_snapshot.target_mm,
        .velocity_rpm       = driver_snapshot.velocity_rpm,
        .current_ma         = driver_snapshot.current_ma,
        .iq_current_raw     = driver_snapshot.iq_current_raw,
        /* 母线电流原始值透传给通用快照，由 D2 协议偏移 25 上报。 */
        .bus_current_raw                  = driver_snapshot.bus_current_raw,
        .iq_current_valid                 = driver_snapshot.iq_current_valid,
        .bus_current_valid                = driver_snapshot.bus_current_valid,
        .speed_loop_stall_bus_current_raw = driver_snapshot.speed_loop_stall_bus_current_raw,
        /* 档位由当前母线阈值反查，现场自定义阈值上报为 0。 */
        .speed_loop_stall_level  = od2_keyboard_stall_level_from_raw(driver_snapshot.speed_loop_stall_bus_current_raw),
        .iq_current_sampled_ms   = driver_snapshot.iq_current_sampled_ms,
        .iq_current_sequence     = driver_snapshot.iq_current_sequence,
        .acceleration_ms_per_rpm = driver_snapshot.acceleration_ms_per_rpm,
        .fault_code              = driver_snapshot.outer_limit_reached
                                       ? 0U
                                       : (driver_snapshot.fault_code != 0U
                                              ? driver_snapshot.fault_code
                                              : ((driver_snapshot.fault_latched || driver_snapshot.homing_failed) ? UINT8_MAX : 0U)),
        .homing_phase            = driver_snapshot.homing_phase,
        .sampled_ms              = driver_snapshot.sampled_ms,
        /* 按语义转换持久终态，不能把驱动外端覆盖位置当作正常到位。 */
        .position_sampled_ms = driver_snapshot.position_sampled_ms,
        .velocity_sampled_ms = driver_snapshot.velocity_sampled_ms,
        .motion_cycle_id     = driver_snapshot.motion_cycle_id,
        .motion_failure      = driver_snapshot.motion_failure == OD2_M0603_MOTION_OUTER_BLOCKED
                                   ? OD2_KEYBOARD_MOTION_OUTER_BLOCKED
                               : driver_snapshot.motion_failure == OD2_M0603_MOTION_BLOCKED ? OD2_KEYBOARD_MOTION_BLOCKED
                               : driver_snapshot.motion_failure == OD2_M0603_MOTION_REJECTED ? OD2_KEYBOARD_MOTION_REJECTED
                                                                                             : OD2_KEYBOARD_MOTION_OK,
    };
    return true;
}

static const od2_keyboard_driver_ops_t ops_ = {
    .start                                = prv_start,
    .stop                                 = prv_stop,
    .set_target_um                        = prv_set_target,
    .set_motion                           = prv_set_motion,
    .set_speed_rpm                        = prv_set_speed,
    .set_acceleration_ms_per_rpm          = prv_set_acceleration,
    .set_speed_loop_stall_bus_current_raw = prv_set_speed_loop_stall_bus_current,
    .home                                 = prv_home,
    .stop_motion                          = prv_stop_motion,
    .emergency_stop                       = prv_emergency_stop,
    .clear_fault                          = prv_clear_fault,
    .get_snapshot                         = prv_get_snapshot,
};

static void (*motor_wake_)(void);
static const od2_keyboard_driver_t driver_ = {
    .identifier   = "m0603b223",
    .capabilities = OD2_KEYBOARD_CAP_POSITION | OD2_KEYBOARD_CAP_HOMING | OD2_KEYBOARD_CAP_CURRENT |
                    OD2_KEYBOARD_CAP_SPEED_LIMIT | OD2_KEYBOARD_CAP_EMERGENCY_STOP | OD2_KEYBOARD_CAP_ACCELERATION |
                    OD2_KEYBOARD_CAP_CLEAR_FAULT | OD2_KEYBOARD_CAP_SPEED_LOOP_STALL_CURRENT,
    .command_max_mm    = OD2_TRAY_COMMAND_MAX_MM,
    .structural_max_mm = OD2_TRAY_STRUCTURAL_MAX_MM,
    .context           = &motor_wake_,
    .ops               = &ops_,
};

const od2_keyboard_driver_t *od2_tray_device_driver(void (*wake)(void))
{
    if (!wake || (motor_wake_ && motor_wake_ != wake))
        return NULL;
    if (!motor_wake_)
        motor_wake_ = wake;
    return &driver_;
}

bool od2_tray_device_step(void)
{
    return od2_m0603_link_step();
}
void od2_tray_device_release(void)
{
    od2_m0603_link_release();
}
bool od2_tray_device_store_start(void (*wake)(void))
{
    return od2_m0603_link_store_start(wake);
}
void od2_tray_device_store_stop(void)
{
    od2_m0603_link_store_stop();
}
void od2_tray_device_store_step(uint32_t now_ms)
{
    od2_m0603_link_store_step(now_ms);
}
od2_status_t od2_tray_device_register_console(od2_console_register_fn register_command)
{
    return od2_m0603_driver_adapter_register_console(register_command);
}

void od2_tray_device_rx_statistics(od2_tray_rx_stats_t *out)
{
    if (!out)
        return;
    od2_m0603_rx_stats_t rx;
    od2_m0603_link_rx_statistics(&rx);
    *out = (od2_tray_rx_stats_t){ .valid_frames    = rx.valid_frames,
                                  .discarded_bytes = rx.discarded_bytes,
                                  .resync_events   = rx.resync_events,
                                  .read_errors     = rx.read_errors,
                                  .last_valid_ms   = rx.last_valid_ms };
}

/** @brief 驱动维护阶段映射为 Device 的通用回零阶段。 */
static od2_tray_homing_phase_t prv_tray_homing_phase(od2_m0603_homing_phase_t phase)
{
    switch (phase) {
    case OD2_M0603_HOMING_NOT_STARTED:
        return OD2_TRAY_HOMING_NOT_STARTED;
    case OD2_M0603_HOMING_WAITING:
        return OD2_TRAY_HOMING_WAITING;
    case OD2_M0603_HOMING_SEEKING:
        return OD2_TRAY_HOMING_SEEKING;
    case OD2_M0603_HOMING_LIMIT_SETTLING:
        return OD2_TRAY_HOMING_LIMIT_SETTLING;
    case OD2_M0603_HOMING_DONE:
        return OD2_TRAY_HOMING_DONE;
    case OD2_M0603_HOMING_FAILED:
        return OD2_TRAY_HOMING_FAILED;
    case OD2_M0603_HOMING_RECOVERING:
        return OD2_TRAY_HOMING_RECOVERING;
    default:
        return OD2_TRAY_HOMING_UNKNOWN;
    }
}

bool od2_tray_device_homing_diagnostic(od2_tray_homing_diagnostic_t *out)
{
    od2_m0603_snapshot_t snapshot;
    if (!out || !od2_m0603_link_get_snapshot(&snapshot) || !snapshot.homing_diagnostic.valid) {
        return false;
    }
    *out = (od2_tray_homing_diagnostic_t){
        .phase       = prv_tray_homing_phase(snapshot.homing_diagnostic.phase),
        .last_reason = snapshot.homing_diagnostic.last_reason,
        .sampled_ms  = snapshot.sampled_ms,
    };
    return true;
}
