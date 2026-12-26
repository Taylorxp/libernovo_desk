/**
 * @file od2_motor_console.c
 * @brief 工厂终端只向 M0603 所有者提交已有的参数/诊断请求。
 */
#include "od2_motor_console.h"
#include "od2_console_contract.h"
#include "od2_m0603_link.h"
#include <stdio.h>
#include <strings.h>
/* 处理电机串口原始帧日志开关命令。 */
static void prv_handle_motorlog_command(char *line)
{
    char      state[8]    = { 0 };
    const int field_count = line != NULL ? sscanf(line, "%*s %7s", state) : 0;
    if (field_count == 1 && (strcasecmp(state, "on") == 0 || strcasecmp(state, "off") == 0)) {
        (void)od2_m0603_link_set_uart_log_enabled(strcasecmp(state, "on") == 0);
    } else if (field_count > 0) {
        puts("usage: motorlog on|off");
        return;
    }
    printf("motorlog: UART frame log is %s\r\n", od2_m0603_link_get_uart_log_enabled() ? "on" : "off");
}

static const od2_console_command_t motorlog_command_ = {
    .name    = "motorlog",
    .help    = "enable or disable motor UART frame logging",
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
    const od2_status_t error = od2_m0603_link_query_status();
    printf("motorstatus: %s\r\n", error == OD2_OK ? "accepted" : "rejected");
}

/* 主动查询只增加调试入口，回帧继续使用现有模式反馈解析。 */
static const od2_console_command_t motorstatus_command_ = {
    .name    = "motorstatus",
    .help    = "query motor mode, enable state, and fault code once",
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
    printf("  speed_loop_stall_current_raw=%u\r\n", (unsigned int)config->speed_loop_stall_current_raw);
    /* 输出母线遇阻阈值，便于实机标定外伸和收回方向的触发点。 */
    printf("  speed_loop_stall_bus_current_raw=%u\r\n", (unsigned int)config->speed_loop_stall_bus_current_raw);
    printf("  outward_stall_confirm_ms=%u\r\n", (unsigned int)config->outward_stall_confirm_ms);
    printf("  outward_stall_position_um=%u\r\n", (unsigned int)config->outward_stall_position_um);
    for (uint8_t segment = 0U; segment < OD2_M0603_SPEED_PI_SEGMENTS; ++segment) {
        printf(
            "  segment%u: P=%lu I=%u\r\n", (unsigned int)segment, (unsigned long)config->speed_p_num[segment],
            (unsigned int)config->speed_i_num[segment]);
    }
}

/* 处理速度环分段 PI 显示、实时设置和恢复命令。 */
static void prv_handle_motorpid_command(char *line)
{
    char          action[8] = { 0 };
    unsigned int  segment   = 0U;
    char          kind      = '\0';
    unsigned long value     = 0UL;
    const int     fields    = line != NULL ? sscanf(line, "%*s %7s %u %c %lu", action, &segment, &kind, &value) : 0;
    od2_status_t  error     = OD2_ERR_INVALID_ARG;
    if (fields == 1 && strcasecmp(action, "show") == 0) {
        od2_m0603_config_t config = { 0 };
        if (od2_m0603_link_get_config(&config)) {
            puts("Current speed-loop PID parameters (P/I numerators):");
            for (uint8_t index = 0U; index < OD2_M0603_SPEED_PI_SEGMENTS; ++index) {
                printf(
                    "  segment%u: P=%lu I=%u\r\n", (unsigned int)index, (unsigned long)config.speed_p_num[index],
                    (unsigned int)config.speed_i_num[index]);
            }
        } else {
            puts("motorpid: failed to read parameters");
        }
        return;
    } else if (fields == 1 && strcasecmp(action, "reset") == 0) {
        error = od2_m0603_link_reset_speed_pi();
    } else if (
        fields == 4 && strcasecmp(action, "set") == 0 && segment < 8U &&
        (kind == 'p' || kind == 'P' || kind == 'i' || kind == 'I') &&
        ((kind != 'i' && kind != 'I') || value <= UINT16_MAX)) {
        error = od2_m0603_link_set_speed_pi((uint8_t)segment, kind == 'i' || kind == 'I', (uint32_t)value);
    } else {
        puts("usage: motorpid show | motorpid set <0..7> <p|i> <numerator> | motorpid reset");
        return;
    }
    if (error == OD2_OK) {
        puts("motorpid: accepted; changes are active but not saved to ESP32 flash");
    } else {
        puts("motorpid: failed; check motor state");
    }
}

static const od2_console_command_t motorpid_command_ = {
    .name    = "motorpid",
    .help    = "show, update, or reset speed-loop PID parameters",
    .handler = prv_handle_motorpid_command,
};

/* 把英文参数名映射为可持久化参数标识。 */
static bool prv_parse_config_param(const char *name, od2_m0603_config_param_t *param)
{
    static const struct {
        const char              *name;
        od2_m0603_config_param_t param;
    } params[] = {
        { "assist_current",            OD2_M0603_PARAM_ASSIST_CURRENT                   },
        { "assist_min_um",             OD2_M0603_PARAM_ASSIST_MIN_UM                    },
        { "assist_max_um",             OD2_M0603_PARAM_ASSIST_MAX_UM                    },
        { "assist_max_speed_rpm",      OD2_M0603_PARAM_ASSIST_MAX_SPEED_RPM             },
        { "limit_release_current",     OD2_M0603_PARAM_LIMIT_RELEASE_CURRENT            },
        { "limit_release_max_ms",      OD2_M0603_PARAM_LIMIT_RELEASE_MAX_MS             },
        { "limit_release_retry_ms",    OD2_M0603_PARAM_LIMIT_RELEASE_RETRY_MS           },
        { "limit_release_attempts",    OD2_M0603_PARAM_LIMIT_RELEASE_ATTEMPTS           },
        { "acceleration",              OD2_M0603_PARAM_ACCELERATION                     },
        { "stall_clear_current",       OD2_M0603_PARAM_STALL_CLEAR_CURRENT_MA           },
        { "stall_clear_hold_ms",       OD2_M0603_PARAM_STALL_CLEAR_HOLD_MS              },
        { "speed_loop_stall_current",  OD2_M0603_PARAM_SPEED_LOOP_STALL_CURRENT_RAW     },
        /* 母线遇阻阈值使用独立英文名称，与 Iq 阈值区分。 */
        { "bus_stall_current",         OD2_M0603_PARAM_SPEED_LOOP_STALL_BUS_CURRENT_RAW },
        { "outward_stall_confirm_ms",  OD2_M0603_PARAM_OUTWARD_STALL_CONFIRM_MS         },
        { "outward_stall_position_um", OD2_M0603_PARAM_OUTWARD_STALL_POSITION_UM        },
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
    char      action[8] = { 0 };
    char      name[32]  = { 0 };
    long      value     = 0L;
    const int fields    = line != NULL ? sscanf(line, "%*s %7s %31s %ld", action, name, &value) : 0;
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
        const od2_status_t error = od2_m0603_link_reset_config();
        puts(error == OD2_OK ? "motorcfg: defaults restored but not saved to ESP32 flash" : "motorcfg: reset failed");
        return;
    }
    od2_m0603_config_param_t param = OD2_M0603_PARAM_COUNT;
    if (fields == 3 && strcasecmp(action, "set") == 0 && prv_parse_config_param(name, &param) && value >= INT32_MIN &&
        value <= INT32_MAX) {
        const od2_status_t error = od2_m0603_link_set_config_param(param, (int32_t)value);
        puts(
            error == OD2_OK ? "motorcfg: accepted and active but not saved to ESP32 flash" : "motorcfg: update failed");
        return;
    }
    puts("usage: motorcfg show | motorcfg set <name> <value> | motorcfg reset");
}

static const od2_console_command_t motorcfg_command_ = {
    .name    = "motorcfg",
    .help    = "show, update, or reset current and motion parameters",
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
    const od2_status_t error = od2_m0603_link_save_config();
    puts(
        error == OD2_OK ? "motorsave: accepted; data will be stored in ESP32 flash while idle"
                        : "motorsave: request failed");
}

static const od2_console_command_t motorsave_command_ = {
    .name    = "motorsave",
    .help    = "save the current motor configuration to ESP32 flash",
    .handler = prv_handle_motorsave_command,
};

/* 在控制台启动前注册驱动调试命令，任一注册失败即返回错误。 */
od2_status_t od2_m0603_driver_adapter_register_console(od2_console_register_fn register_command)
{
    if (!register_command)
        return OD2_ERR_INVALID_ARG;
    od2_status_t error = register_command(&motorlog_command_);
    /* 主动查询与已有驱动调试命令共用动态注册入口。 */
    if (error == OD2_OK) {
        error = register_command(&motorstatus_command_);
    }
    if (error == OD2_OK) {
        error = register_command(&motorpid_command_);
    }
    if (error == OD2_OK) {
        error = register_command(&motorcfg_command_);
    }
    if (error == OD2_OK) {
        error = register_command(&motorsave_command_);
    }
    return error;
}
