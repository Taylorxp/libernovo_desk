/**
 * @file od2_m0603_driver_adapter.c
 * @brief 在组合根把 M0603 驱动操作转换为小桌板通用注册描述。
 */
#include "od2_m0603_driver_adapter.h"

#include "od2_board.h"
#include "od2_m0603_link.h"

/* 启动 M0603 通信任务。 */
static esp_err_t prv_start(void *context)
{
    (void)context;
    return od2_m0603_link_start();
}

/* 停止并释放 M0603 通信资源。 */
static void prv_stop(void *context)
{
    (void)context;
    od2_m0603_link_stop();
}

/* 将通用微米目标转换为 M0603 毫米目标。 */
static esp_err_t prv_set_target(void *context, int32_t target_um)
{
    (void)context;
    return od2_m0603_link_set_target_mm((float)target_um / 1000.0F);
}

/* 设置 M0603 速度限制。 */
static esp_err_t prv_set_speed(void *context, uint16_t speed_rpm)
{
    (void)context;
    return od2_m0603_link_set_speed_rpm(speed_rpm);
}

/* 请求 M0603 物理限位回零。 */
static esp_err_t prv_home(void *context)
{
    (void)context;
    return od2_m0603_link_home();
}

/* 执行 M0603 受控停止。 */
static esp_err_t prv_stop_motion(void *context)
{
    (void)context;
    return od2_m0603_link_stop_motion();
}

/* 执行 M0603 急停。 */
static esp_err_t prv_emergency_stop(void *context)
{
    (void)context;
    return od2_m0603_link_emergency_stop();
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
        .online = driver_snapshot.online,
        .origin_valid = driver_snapshot.origin_valid,
        .limit_active = driver_snapshot.limit_active,
        .moving = driver_snapshot.moving,
        .fault = driver_snapshot.fault,
        .outer_limit_reached = driver_snapshot.outer_limit_reached,
        .state = state,
        .position_mm = driver_snapshot.position_mm,
        .target_mm = driver_snapshot.target_mm,
        .velocity_rpm = driver_snapshot.velocity_rpm,
        .current_ma = driver_snapshot.current_ma,
        .fault_code = driver_snapshot.fault_code,
        .homing_phase = driver_snapshot.homing_phase,
        .sampled_ms = driver_snapshot.sampled_ms,
    };
    return true;
}

static const od2_keyboard_driver_ops_t s_ops = {
    .start = prv_start,
    .stop = prv_stop,
    .set_target_um = prv_set_target,
    .set_speed_rpm = prv_set_speed,
    .home = prv_home,
    .stop_motion = prv_stop_motion,
    .emergency_stop = prv_emergency_stop,
    .get_snapshot = prv_get_snapshot,
};

static const od2_keyboard_driver_t s_driver = {
    .identifier = "m0603b223",
    .capabilities = OD2_KEYBOARD_CAP_POSITION | OD2_KEYBOARD_CAP_HOMING | OD2_KEYBOARD_CAP_CURRENT |
                    OD2_KEYBOARD_CAP_SPEED_LIMIT | OD2_KEYBOARD_CAP_EMERGENCY_STOP,
    .command_max_mm = OD2_TRAY_COMMAND_MAX_MM,
    .structural_max_mm = OD2_TRAY_STRUCTURAL_MAX_MM,
    .context = NULL,
    .ops = &s_ops,
};

const od2_keyboard_driver_t *od2_m0603_driver_adapter_get(void)
{
    return &s_driver;
}
