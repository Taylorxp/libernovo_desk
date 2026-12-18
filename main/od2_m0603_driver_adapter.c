/**
 * @file od2_m0603_driver_adapter.c
 * @brief 在组合根把 M0603 驱动操作转换为小桌板通用注册描述。
 */
#include "od2_m0603_driver_adapter.h"

#include <stddef.h>
#include <stdio.h>
#include <strings.h>

#include "app_log.h"
#include "od2_board.h"
#include "od2_console.h"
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

/* 将通用随动请求整体交给通信邮箱，避免速度和位置相互覆盖。 */
static esp_err_t prv_set_motion(void *context, const od2_keyboard_motion_request_t *request)
{
    (void)context;
    if (request == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    const od2_m0603_motion_request_t motion = {
        .target_um = request->target_um,
        .deceleration_um = request->deceleration_um,
        .cycle_id = request->cycle_id,
        .settle_ms = request->settle_ms,
        .seek_retract_limit = request->seek_retract_limit,
    };
    APP_LOGD("keyboard_driver", "Follow motion submitted cycle=%lu target_um=%ld",
             (unsigned long)motion.cycle_id, (long)motion.target_um);
    return od2_m0603_link_set_motion(&motion);
}

/* 设置 M0603 速度限制。 */
static esp_err_t prv_set_speed(void *context, uint16_t speed_rpm)
{
    (void)context;
    return od2_m0603_link_set_speed_rpm(speed_rpm);
}

/* 直接设置 M0603 速度环加速度，不进行单位换算。 */
static esp_err_t prv_set_acceleration(void *context, uint8_t acceleration_ms_per_rpm)
{
    (void)context;
    return od2_m0603_link_set_acceleration_ms_per_rpm(acceleration_ms_per_rpm);
}

/* 原样设置速度环母线电流遇阻阈值，不进行单位换算。 */
static esp_err_t prv_set_speed_loop_stall_bus_current(void *context, uint16_t current_raw)
{
    (void)context;
    /* 上层遇阻阈值直接写母线电流参数，不再修改已停用的 Iq 阈值。 */
    return od2_m0603_link_set_speed_loop_stall_bus_current_raw(current_raw);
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

/* 清除 M0603 在反馈安全后可恢复的软件锁存。 */
static esp_err_t prv_clear_fault(void *context)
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
        .online = driver_snapshot.online,
        .origin_valid = driver_snapshot.origin_valid,
        .limit_active = driver_snapshot.limit_active,
        .moving = driver_snapshot.moving,
        .fault = driver_snapshot.fault,
        .fault_latched = driver_snapshot.fault_latched,
        .mode_failed = driver_snapshot.mode_failed,
        .homing_failed = driver_snapshot.homing_failed,
        .outer_limit_reached = driver_snapshot.outer_limit_reached,
        .speed_loop_active = driver_snapshot.speed_loop_active,
        .current_loop_active = driver_snapshot.current_loop_active,
        .state = state,
        .position_mm = driver_snapshot.position_mm,
        .target_mm = driver_snapshot.target_mm,
        .velocity_rpm = driver_snapshot.velocity_rpm,
        .current_ma = driver_snapshot.current_ma,
        .iq_current_raw = driver_snapshot.iq_current_raw,
        /* 母线电流原始值透传给通用快照，由 D2 协议偏移 25 上报。 */
        .bus_current_raw = driver_snapshot.bus_current_raw,
        .iq_current_valid = driver_snapshot.iq_current_valid,
        .speed_loop_stall_bus_current_raw = driver_snapshot.speed_loop_stall_bus_current_raw,
        /* 档位由当前母线阈值反查，现场自定义阈值上报为 0。 */
        .speed_loop_stall_level = od2_keyboard_stall_level_from_raw(driver_snapshot.speed_loop_stall_bus_current_raw),
        .iq_current_sampled_ms = driver_snapshot.iq_current_sampled_ms,
        .iq_current_sequence = driver_snapshot.iq_current_sequence,
        .acceleration_ms_per_rpm = driver_snapshot.acceleration_ms_per_rpm,
        .fault_code = driver_snapshot.outer_limit_reached
                          ? 0U
                          : (driver_snapshot.fault_code != 0U
                                 ? driver_snapshot.fault_code
                                 : ((driver_snapshot.fault_latched || driver_snapshot.homing_failed) ? UINT8_MAX : 0U)),
        .homing_phase = driver_snapshot.homing_phase,
        .sampled_ms = driver_snapshot.sampled_ms,
        /* 按语义转换持久终态，不能把驱动外端覆盖位置当作正常到位。 */
        .position_sampled_ms = driver_snapshot.position_sampled_ms,
        .velocity_sampled_ms = driver_snapshot.velocity_sampled_ms,
        .motion_cycle_id = driver_snapshot.motion_cycle_id,
        .motion_failure = driver_snapshot.motion_failure == OD2_M0603_MOTION_OUTER_BLOCKED
                              ? OD2_KEYBOARD_MOTION_OUTER_BLOCKED
                          : driver_snapshot.motion_failure == OD2_M0603_MOTION_BLOCKED
                              ? OD2_KEYBOARD_MOTION_BLOCKED
                          : driver_snapshot.motion_failure == OD2_M0603_MOTION_REJECTED
                              ? OD2_KEYBOARD_MOTION_REJECTED : OD2_KEYBOARD_MOTION_OK,
    };
    return true;
}

static const od2_keyboard_driver_ops_t s_ops = {
    .start = prv_start,
    .stop = prv_stop,
    .set_target_um = prv_set_target,
    .set_motion = prv_set_motion,
    .set_speed_rpm = prv_set_speed,
    .set_acceleration_ms_per_rpm = prv_set_acceleration,
    .set_speed_loop_stall_bus_current_raw = prv_set_speed_loop_stall_bus_current,
    .home = prv_home,
    .stop_motion = prv_stop_motion,
    .emergency_stop = prv_emergency_stop,
    .clear_fault = prv_clear_fault,
    .get_snapshot = prv_get_snapshot,
};

static const od2_keyboard_driver_t s_driver = {
    .identifier = "m0603b223",
    .capabilities = OD2_KEYBOARD_CAP_POSITION | OD2_KEYBOARD_CAP_HOMING | OD2_KEYBOARD_CAP_CURRENT |
                    OD2_KEYBOARD_CAP_SPEED_LIMIT | OD2_KEYBOARD_CAP_EMERGENCY_STOP |
                    OD2_KEYBOARD_CAP_ACCELERATION | OD2_KEYBOARD_CAP_CLEAR_FAULT |
                    OD2_KEYBOARD_CAP_SPEED_LOOP_STALL_CURRENT,
    .command_max_mm = OD2_TRAY_COMMAND_MAX_MM,
    .structural_max_mm = OD2_TRAY_STRUCTURAL_MAX_MM,
    .context = NULL,
    .ops = &s_ops,
};

const od2_keyboard_driver_t *od2_m0603_driver_adapter_get(void)
{
    return &s_driver;
}

/* 处理电机串口原始帧日志开关命令。 */
static void prv_handle_motorlog_command(char *line)
{
    char state[8] = { 0 };
    const int field_count = line != NULL ? sscanf(line, "%*s %7s", state) : 0;
    if (field_count == 1 && (strcasecmp(state, "on") == 0 || strcasecmp(state, "off") == 0)) {
        (void)od2_m0603_link_set_uart_log_enabled(strcasecmp(state, "on") == 0);
    } else if (field_count > 0) {
        puts("usage: motorlog on|off");
        return;
    }
    printf("motorlog: UART frame log is %s\r\n",
           od2_m0603_link_get_uart_log_enabled() ? "on" : "off");
}

static const od2_console_command_t s_motorlog_command = {
    .name = "motorlog",
    .help = "enable or disable motor UART frame logging",
    .handler = prv_handle_motorlog_command,
};

/* 处理主动模式状态查询；命令受理仅表示已提交给通信任务。 */
static void prv_handle_motorstatus_command(char *line)
{
    char extra[8] = { 0 };
    if (line == NULL || sscanf(line, "%*s %7s", extra) > 0) {
        puts("usage: motorstatus");
        return;
    }
    const esp_err_t error = od2_m0603_link_query_status();
    printf("motorstatus: %s\r\n", error == ESP_OK ? "accepted" : "rejected");
}

/* 主动查询只增加调试入口，回帧继续使用现有模式反馈解析。 */
static const od2_console_command_t s_motorstatus_command = {
    .name = "motorstatus",
    .help = "query motor mode, enable state, and fault code once",
    .handler = prv_handle_motorstatus_command,
};

/* 输出 ESP32 内部完整电机参数表。 */
static void prv_print_motor_config(const od2_m0603_config_t *config)
{
    puts("Current ESP32 motor configuration:");
    printf("  assist_current_raw=%u\r\n", (unsigned int)config->assist_current_raw);
    printf("  assist_min_um=%ld\r\n", (long)config->assist_min_um);
    printf("  assist_max_um=%ld\r\n", (long)config->assist_max_um);
    printf("  assist_max_speed_rpm=%u\r\n", (unsigned int)config->assist_max_speed_rpm);
    printf("  user_modified_mask=0x%08lx\r\n", (unsigned long)config->user_modified_mask);
    printf("  limit_release_current_raw=%d\r\n", config->limit_release_current_raw);
    printf("  limit_release_max_ms=%u\r\n", (unsigned int)config->limit_release_max_ms);
    printf("  limit_release_retry_ms=%u\r\n", (unsigned int)config->limit_release_retry_ms);
    printf("  limit_release_attempts=%u\r\n", (unsigned int)config->limit_release_max_attempts);
    printf("  acceleration_ms_per_rpm=%u\r\n", (unsigned int)config->acceleration_ms_per_rpm);
    printf("  stall_clear_current_ma=%u\r\n", (unsigned int)config->stall_clear_current_ma);
    printf("  stall_clear_hold_ms=%u\r\n", (unsigned int)config->stall_clear_hold_ms);
    printf("  speed_loop_stall_current_raw=%u\r\n",
           (unsigned int)config->speed_loop_stall_current_raw);
    /* 输出母线遇阻阈值，便于实机标定外伸和收回方向的触发点。 */
    printf("  speed_loop_stall_bus_current_raw=%u\r\n",
           (unsigned int)config->speed_loop_stall_bus_current_raw);
    printf("  outward_stall_confirm_ms=%u\r\n", (unsigned int)config->outward_stall_confirm_ms);
    printf("  outward_stall_position_um=%u\r\n", (unsigned int)config->outward_stall_position_um);
    for (uint8_t segment = 0U; segment < OD2_M0603_SPEED_PI_SEGMENTS; ++segment) {
        printf("  segment%u: P=%lu I=%u\r\n", (unsigned int)segment,
               (unsigned long)config->speed_p_num[segment],
               (unsigned int)config->speed_i_num[segment]);
    }
}

/* 处理速度环分段 PI 显示、实时设置和恢复命令。 */
static void prv_handle_motorpid_command(char *line)
{
    char action[8] = { 0 };
    unsigned int segment = 0U;
    char kind = '\0';
    unsigned long value = 0UL;
    const int fields = line != NULL ? sscanf(line, "%*s %7s %u %c %lu", action, &segment, &kind, &value) : 0;
    esp_err_t error = ESP_ERR_INVALID_ARG;
    if (fields == 1 && strcasecmp(action, "show") == 0) {
        od2_m0603_config_t config = { 0 };
        if (od2_m0603_link_get_config(&config)) {
            puts("Current speed-loop PID parameters (P/I numerators):");
            for (uint8_t index = 0U; index < OD2_M0603_SPEED_PI_SEGMENTS; ++index) {
                printf("  segment%u: P=%lu I=%u\r\n", (unsigned int)index,
                       (unsigned long)config.speed_p_num[index], (unsigned int)config.speed_i_num[index]);
            }
        } else {
            puts("motorpid: failed to read parameters");
        }
        return;
    } else if (fields == 1 && strcasecmp(action, "reset") == 0) {
        error = od2_m0603_link_reset_speed_pi();
    } else if (fields == 4 && strcasecmp(action, "set") == 0 && segment < 8U &&
               (kind == 'p' || kind == 'P' || kind == 'i' || kind == 'I') &&
               ((kind != 'i' && kind != 'I') || value <= UINT16_MAX)) {
        error = od2_m0603_link_set_speed_pi((uint8_t)segment, kind == 'i' || kind == 'I', (uint32_t)value);
    } else {
        puts("usage: motorpid show | motorpid set <0..7> <p|i> <numerator> | motorpid reset");
        return;
    }
    if (error == ESP_OK) {
        puts("motorpid: accepted; changes are active but not saved to ESP32 flash");
    } else {
        puts("motorpid: failed; check motor state");
    }
}

static const od2_console_command_t s_motorpid_command = {
    .name = "motorpid",
    .help = "show, update, or reset speed-loop PID parameters",
    .handler = prv_handle_motorpid_command,
};

/* 把英文参数名映射为可持久化参数标识。 */
static bool prv_parse_config_param(const char *name, od2_m0603_config_param_t *param)
{
    static const struct {
        const char *name;
        od2_m0603_config_param_t param;
    } params[] = {
        { "assist_current", OD2_M0603_PARAM_ASSIST_CURRENT },
        { "assist_min_um", OD2_M0603_PARAM_ASSIST_MIN_UM },
        { "assist_max_um", OD2_M0603_PARAM_ASSIST_MAX_UM },
        { "assist_max_speed_rpm", OD2_M0603_PARAM_ASSIST_MAX_SPEED_RPM },
        { "limit_release_current", OD2_M0603_PARAM_LIMIT_RELEASE_CURRENT },
        { "limit_release_max_ms", OD2_M0603_PARAM_LIMIT_RELEASE_MAX_MS },
        { "limit_release_retry_ms", OD2_M0603_PARAM_LIMIT_RELEASE_RETRY_MS },
        { "limit_release_attempts", OD2_M0603_PARAM_LIMIT_RELEASE_ATTEMPTS },
        { "acceleration", OD2_M0603_PARAM_ACCELERATION },
        { "stall_clear_current", OD2_M0603_PARAM_STALL_CLEAR_CURRENT_MA },
        { "stall_clear_hold_ms", OD2_M0603_PARAM_STALL_CLEAR_HOLD_MS },
        { "speed_loop_stall_current", OD2_M0603_PARAM_SPEED_LOOP_STALL_CURRENT_RAW },
        /* 母线遇阻阈值使用独立英文名称，与 Iq 阈值区分。 */
        { "bus_stall_current", OD2_M0603_PARAM_SPEED_LOOP_STALL_BUS_CURRENT_RAW },
        { "outward_stall_confirm_ms", OD2_M0603_PARAM_OUTWARD_STALL_CONFIRM_MS },
        { "outward_stall_position_um", OD2_M0603_PARAM_OUTWARD_STALL_POSITION_UM },
    };
    for (size_t index = 0U; index < sizeof(params) / sizeof(params[0]); ++index) {
        if (strcasecmp(name, params[index].name) == 0) {
            *param = params[index].param;
            return true;
        }
    }
    return false;
}

/* 处理电流、保护和运动参数的显示、设置和恢复命令。 */
static void prv_handle_motorcfg_command(char *line)
{
    char action[8] = { 0 };
    char name[32] = { 0 };
    long value = 0L;
    const int fields = line != NULL ? sscanf(line, "%*s %7s %31s %ld", action, name, &value) : 0;
    if (fields == 1 && strcasecmp(action, "show") == 0) {
        od2_m0603_config_t config = { 0 };
        if (od2_m0603_link_get_config(&config)) {
            prv_print_motor_config(&config);
        } else {
            puts("motorcfg: failed to read parameters");
        }
        return;
    }
    if (fields == 1 && strcasecmp(action, "reset") == 0) {
        const esp_err_t error = od2_m0603_link_reset_config();
        puts(error == ESP_OK ? "motorcfg: defaults restored but not saved to ESP32 flash"
                             : "motorcfg: reset failed");
        return;
    }
    od2_m0603_config_param_t param = OD2_M0603_PARAM_COUNT;
    if (fields == 3 && strcasecmp(action, "set") == 0 && prv_parse_config_param(name, &param) &&
        value >= INT32_MIN && value <= INT32_MAX) {
        const esp_err_t error = od2_m0603_link_set_config_param(param, (int32_t)value);
        puts(error == ESP_OK ? "motorcfg: accepted and active but not saved to ESP32 flash"
                             : "motorcfg: update failed");
        return;
    }
    puts("usage: motorcfg show | motorcfg set <name> <value> | motorcfg reset");
}

static const od2_console_command_t s_motorcfg_command = {
    .name = "motorcfg",
    .help = "show, update, or reset current and motion parameters",
    .handler = prv_handle_motorcfg_command,
};

/* 将当前完整电机参数表保存到 ESP32 Flash。 */
static void prv_handle_motorsave_command(char *line)
{
    char extra[8] = { 0 };
    if (line == NULL || sscanf(line, "%*s %7s", extra) > 0) {
        puts("usage: motorsave");
        return;
    }
    const esp_err_t error = od2_m0603_link_save_config();
    puts(error == ESP_OK ? "motorsave: accepted; data will be stored in ESP32 flash while idle"
                         : "motorsave: request failed");
}

static const od2_console_command_t s_motorsave_command = {
    .name = "motorsave",
    .help = "save the current motor configuration to ESP32 flash",
    .handler = prv_handle_motorsave_command,
};

/* 在控制台启动前注册驱动调试命令，任一注册失败即返回错误。 */
esp_err_t od2_m0603_driver_adapter_register_console(void)
{
    esp_err_t error = od2_console_register_command(&s_motorlog_command);
    /* 主动查询与已有驱动调试命令共用动态注册入口。 */
    if (error == ESP_OK) {
        error = od2_console_register_command(&s_motorstatus_command);
    }
    if (error == ESP_OK) {
        error = od2_console_register_command(&s_motorpid_command);
    }
    if (error == ESP_OK) {
        error = od2_console_register_command(&s_motorcfg_command);
    }
    if (error == ESP_OK) {
        error = od2_console_register_command(&s_motorsave_command);
    }
    return error;
}
