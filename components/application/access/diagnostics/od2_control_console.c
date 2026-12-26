/**
 * @file od2_control_console.c
 * @brief 将 USB 终端命令转换为控制意图，并注册诊断入口。
 */
#include "od2_control_console.h"
#include "od2_diagnostic_console.h"

#include <ctype.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "od2_console.h"
#include "od2_events.h"
#include "od2_exchange.h"
#include "od2_product_limits.h"

/* 从可修改输入行取出下一个空白分隔字段。 */
static char *next_token(char **cursor)
{
    char *start;
    char *end;
    if (cursor == NULL || *cursor == NULL) {
        return NULL;
    }
    start = *cursor;
    while (isspace((unsigned char)*start)) {
        ++start;
    }
    if (*start == '\0') {
        *cursor = start;
        return NULL;
    }
    end = start;
    while (*end != '\0' && !isspace((unsigned char)*end)) {
        ++end;
    }
    if (*end != '\0') {
        *end    = '\0';
        *cursor = end + 1;
    } else {
        *cursor = end;
    }
    return start;
}

/* 发布终端命令并返回系统通知是否受理。 */
static bool publish_console_command(const od2_command_t *command)
{
    if (command == NULL) {
        return false;
    }
    return od2_exchange_command(command);
}

/* 解析有符号十进制整数并拒绝尾随字符。 */
static bool parse_integer(const char *text, long *value)
{
    if (text == NULL || value == NULL) {
        return false;
    }
    char      *end    = NULL;
    const long parsed = strtol(text, &end, 10);
    if (end == text || *end != '\0') {
        return false;
    }
    *value = parsed;
    return true;
}

/* 输出一项命令是否成功进入系统通知。 */
static void print_command_result(const char *name, bool queued)
{
    printf("%s: %s\r\n", name, queued ? "queued" : "rejected-at-ingress");
    fflush(stdout);
}

/* 处理 height 命令并校验桌面目标范围。 */
static void handle_height_command(char *line)
{
    char *cursor = line;
    long  height = 0;
    (void)next_token(&cursor);
    const char *text = next_token(&cursor);
    if (!parse_integer(text, &height) || height < 630 || height > 1221) {
        puts("height: range must be 630..1221");
        return;
    }
    const od2_command_t command = {
        .type      = OD2_CMD_DESK_HEIGHT,
        .source    = OD2_SOURCE_USB_CONSOLE,
        .int_value = (int32_t)height,
    };
    print_command_result("height", publish_console_command(&command));
}

/* 处理桌面停止和档位运行、保存命令。 */
static void handle_desk_command(char *line)
{
    char *cursor = line;
    (void)next_token(&cursor);
    const char   *operation = next_token(&cursor);
    od2_command_t command   = {
          .source = OD2_SOURCE_USB_CONSOLE,
    };
    if (operation != NULL && strcasecmp(operation, "stop") == 0) {
        command.type = OD2_CMD_DESK_STOP;
        print_command_result("desk stop", publish_console_command(&command));
        return;
    }
    /* 调试入口：立柱运行中触发控制器执行遇阻回退。 */
    if (operation != NULL && strcasecmp(operation, "retreat") == 0) {
        command.type = OD2_CMD_DESK_OBSTACLE_RETRACT;
        print_command_result("desk retreat", publish_console_command(&command));
        return;
    }
    const char *action    = operation != NULL && strcasecmp(operation, "gear") == 0 ? next_token(&cursor) : NULL;
    const char *gear_text = action != NULL ? next_token(&cursor) : NULL;
    long        gear      = 0;
    if (action == NULL || gear_text == NULL || !parse_integer(gear_text, &gear) || gear < 1 ||
        gear > (long)OD2_GEAR_COUNT || (strcasecmp(action, "run") != 0 && strcasecmp(action, "save") != 0)) {
        puts("usage: desk stop | desk retreat | desk gear run|save <1..4>");
        return;
    }
    command.type      = strcasecmp(action, "run") == 0 ? OD2_CMD_DESK_GEAR_RUN : OD2_CMD_DESK_GEAR_SAVE;
    command.int_value = (int32_t)gear;
    print_command_result(
        command.type == OD2_CMD_DESK_GEAR_RUN ? "desk gear run" : "desk gear save", publish_console_command(&command));
}

/* 处理小桌板位置、停止、跟随和联动命令。 */
static void handle_keyboard_command(char *line)
{
    char *cursor = line;
    (void)next_token(&cursor);
    const char   *operation = next_token(&cursor);
    od2_command_t command   = {
          .source = OD2_SOURCE_USB_CONSOLE,
    };
    if (operation != NULL && strcasecmp(operation, "stop") == 0) {
        command.type = OD2_CMD_KEYBOARD_STOP;
        print_command_result("keyboard stop", publish_console_command(&command));
        return;
    }
    if (operation != NULL && strcasecmp(operation, "follow") == 0) {
        const char *state = next_token(&cursor);
        if (state == NULL || (strcasecmp(state, "on") != 0 && strcasecmp(state, "off") != 0)) {
            puts("usage: keyboard follow on|off");
            return;
        }
        command.type       = OD2_CMD_FOLLOW_SET;
        command.bool_value = strcasecmp(state, "on") == 0;
        print_command_result("keyboard follow", publish_console_command(&command));
        return;
    }
    if (operation != NULL && strcasecmp(operation, "follow-delta") == 0) {
        const char *delta_text = next_token(&cursor);
        long        delta_mm   = 0;
        if (!parse_integer(delta_text, &delta_mm) || delta_mm < (long)OD2_KEYBOARD_FOLLOW_HEIGHT_DELTA_MIN_MM ||
            delta_mm > (long)OD2_KEYBOARD_FOLLOW_HEIGHT_DELTA_MAX_MM) {
            puts("usage: keyboard follow-delta <10..800>");
            return;
        }
        command.type      = OD2_CMD_FOLLOW_HEIGHT_DELTA;
        command.int_value = (int32_t)delta_mm;
        print_command_result("keyboard follow-delta", publish_console_command(&command));
        return;
    }
    if (operation != NULL && strcasecmp(operation, "stall-current") == 0) {
        const char *current_text = next_token(&cursor);
        long        current_raw  = 0;
        if (!parse_integer(current_text, &current_raw) ||
            current_raw < (long)OD2_KEYBOARD_SPEED_LOOP_STALL_CURRENT_MIN_RAW ||
            current_raw > (long)OD2_KEYBOARD_SPEED_LOOP_STALL_CURRENT_MAX_RAW) {
            puts("keyboard stall-current: range must be 1..32767 (bus current raw)");
            return;
        }
        command.type      = OD2_CMD_KEYBOARD_SPEED_LOOP_STALL_CURRENT;
        command.int_value = (int32_t)current_raw;
        print_command_result("keyboard stall-current", publish_console_command(&command));
        return;
    }
    if (operation != NULL && strcasecmp(operation, "stall-level") == 0) {
        /* 档位命令只是 raw 阈值的语义化封装，范围与协议定义保持一致。 */
        const char *level_text = next_token(&cursor);
        long        level      = 0;
        if (!parse_integer(level_text, &level) || level < (long)OD2_KEYBOARD_STALL_LEVEL_MIN ||
            level > (long)OD2_KEYBOARD_STALL_LEVEL_MAX) {
            puts("keyboard stall-level: range must be 1..4 (1 most sensitive)");
            return;
        }
        command.type      = OD2_CMD_KEYBOARD_STALL_LEVEL;
        command.int_value = (int32_t)level;
        print_command_result("keyboard stall-level", publish_console_command(&command));
        return;
    }
    long position = 0;
    if (!parse_integer(operation, &position) || position < 0 || position > 230) {
        puts("keyboard: range must be 0..230, effective outward limit is 225");
        return;
    }
    command.type        = OD2_CMD_KEYBOARD_POSITION;
    command.float_value = (float)position;
    command.bool_value  = true;
    print_command_result("keyboard", publish_console_command(&command));
}

/* pressure 子命令：level <1..3> 设置档位；calibrate a|b 校准对应通道空载基准。 */
static void handle_pressure_command(char *line)
{
    const char   *operation = next_token(&line);
    od2_command_t command   = { .source = OD2_SOURCE_USB_CONSOLE };

    if (operation != NULL && strcasecmp(operation, "level") == 0) {
        const char *level_text = next_token(&line);
        long        level      = 0;
        if (!parse_integer(level_text, &level) || level < (long)OD2_PRESSURE_LEVEL_MIN ||
            level > (long)OD2_PRESSURE_LEVEL_MAX) {
            puts("pressure level: range must be 1..3 (1 most sensitive)");
            return;
        }
        command.type      = OD2_CMD_PRESSURE_LEVEL;
        command.int_value = (int32_t)level;
        print_command_result("pressure level", publish_console_command(&command));
        return;
    }
    if (operation != NULL && strcasecmp(operation, "calibrate") == 0) {
        const char *channel_text = next_token(&line);
        if (channel_text == NULL || (strcasecmp(channel_text, "a") != 0 && strcasecmp(channel_text, "b") != 0)) {
            puts("pressure calibrate: channel must be a or b");
            return;
        }
        command.type = strcasecmp(channel_text, "a") == 0 ? OD2_CMD_PRESSURE_CALIBRATE_A : OD2_CMD_PRESSURE_CALIBRATE_B;
        print_command_result("pressure calibrate", publish_console_command(&command));
        return;
    }
    puts("usage: pressure level <1..3> | pressure calibrate a|b");
}

/* 汇总桌面、小桌板、跟随、控制和服务状态。 */
static const od2_console_command_t console_commands_[] = {
    { "height",   "move desk to height in mm",                                        handle_height_command        },
    { "desk",     "desk stop, retreat or gear run|save",                              handle_desk_command          },
    { "keyboard", "position, stop, follow, follow-delta, stall-current, stall-level", handle_keyboard_command      },
    { "pressure", "level <1..3>, calibrate a|b pressure anti-collision",              handle_pressure_command      },
    { "status",   "show desk, keyboard, follow and resources",                        od2_diagnostic_handle_status },
    { "diag",     "show diagnostics: boot|timing|fault",                              od2_diagnostic_handle_diag   },
};

static bool commands_registered_;

od2_status_t od2_control_register_console_commands(void (*diagnostics)(void), od2_device_diag_read_t device_read)
{
    if (!diagnostics || !device_read)
        return OD2_ERR_INVALID_ARG;
    if (commands_registered_) {
        return OD2_OK;
    }
    od2_diagnostic_console_bind(diagnostics, device_read);
    for (size_t index = 0U; index < sizeof(console_commands_) / sizeof(console_commands_[0]); ++index) {
        const od2_status_t error = od2_console_register_command(&console_commands_[index]);
        if (error != OD2_OK) {
            return error;
        }
    }
    commands_registered_ = true;
    return OD2_OK;
}
