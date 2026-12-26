/**
 * @file od2_control_console.c
 * @brief 将 USB 终端命令转换为控制事件并输出系统状态。
 */
#include "od2_control_console.h"
#include "od2_task_manager.h"

#include <ctype.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "od2_console.h"
#include "od2_contracts.h"
#include "od2_control.h"
#include "od2_desk_service.h"
#include "od2_events.h"
#include "od2_exchange.h"
#include "od2_follow_service.h"
#include "od2_keyboard.h"
#include "od2_pressure_guard.h"
#include "od2_supervisor.h"
#include "od2_work_pool.h"
#include "osal_api.h"

static const od2_task_table_t *task_table_;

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
static void print_command_result(const char *name, bool accepted)
{
    printf("%s: %s\r\n", name, accepted ? "accepted" : "failed");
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
        if (!parse_integer(delta_text, &delta_mm) || delta_mm < OD2_KEYBOARD_FOLLOW_HEIGHT_DELTA_MIN_MM ||
            delta_mm > OD2_KEYBOARD_FOLLOW_HEIGHT_DELTA_MAX_MM) {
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

/** @brief 输出单行任务资源与本代心跳诊断，保留原有资源输出字段。 @param descriptor 静态任务描述行。 */
static void print_task_status(const od2_task_descriptor_t *descriptor)
{
    const osal_worker_t *row = &descriptor->worker;
    uint32_t             free_bytes;
    const bool           running = osal_worker_measure(row, &free_bytes);
    printf(
        "task.%s: running=%u priority=%u stack_bytes=%lu stack_free_bytes=%lu\r\n", row->name, (unsigned)running,
        (unsigned)row->priority, (unsigned long)row->stack_bytes, (unsigned long)free_bytes);
    printf(
        "task.%s.manager: id=%u group=%u phase=%u stop_rank=%u\r\n", row->name, (unsigned)descriptor->id,
        (unsigned)descriptor->group, (unsigned)descriptor->phase, (unsigned)descriptor->stop_rank);
    osal_worker_health_t health;
    if (osal_worker_read_health(row, &health)) {
        printf(
            "task.%s.health: period_ms=%lu timeout_ms=%lu seen=%u last_ms=%lu expired=%u returned=%u\r\n", row->name,
            (unsigned long)row->period_ms, (unsigned long)row->heartbeat_timeout_ms, (unsigned)health.seen,
            (unsigned long)health.last_heartbeat_ms, (unsigned)health.expired, (unsigned)health.returned);
    }
}

/* 汇总桌面、小桌板、跟随、控制和服务状态。 */
static void handle_status_command(char *line)
{
    (void)line;
    od2_desk_snapshot_t     desk     = { 0 };
    od2_keyboard_snapshot_t keyboard = { 0 };
    od2_follow_status_t     follow   = { 0 };
    od2_control_snapshot_t  control  = { 0 };
    od2_system_snapshot_t   system   = { 0 };
    (void)od2_desk_service_snapshot(&desk);
    (void)od2_keyboard_snapshot(&keyboard);
    (void)od2_follow_service_get_status(&follow);
    (void)od2_control_snapshot(&control);
    (void)od2_supervisor_snapshot(&system);
    printf(
        "desk: online=%u moving=%u height=%ldmm target_valid=%u target=%ldmm err=0x%02x\r\n", desk.online, desk.moving,
        (long)desk.height_mm, desk.target_valid, (long)desk.target_mm, desk.error_code);
    printf("keypad: child_lock=%u\r\n", (unsigned)control.hand_child_lock);
    printf(
        "keyboard: online=%u moving=%u origin=%u limit=%u outer_limit=%u "
        "position=%.1fmm target=%.1fmm velocity=%.1frpm current=%umA "
        "speed_loop=%u current_loop=%u fault=0x%02x\r\n",
        keyboard.online, keyboard.moving, keyboard.origin_valid, keyboard.limit_active, keyboard.outer_limit_reached,
        (double)keyboard.position_mm, (double)keyboard.target_mm, (double)keyboard.velocity_rpm, keyboard.current_ma,
        keyboard.speed_loop_active, keyboard.current_loop_active, keyboard.fault_code);
    printf(
        "keyboard_protection: iq_raw=%d iq_valid=%u stall_bus_current_raw=%u stall_level=%u "
        "fault_latched=%u mode_failed=%u\r\n",
        keyboard.iq_current_raw, keyboard.iq_current_valid, keyboard.speed_loop_stall_bus_current_raw,
        (unsigned)keyboard.speed_loop_stall_level, keyboard.fault_latched, keyboard.mode_failed);
    /* 压力膜遥测：原始值、滤波值、基准与档位来源于保护组件快照。 */
    od2_pressure_guard_snapshot_t pressure = { 0 };
    od2_pressure_guard_snapshot(&pressure);
    printf(
        "pressure_protection: raw_a=%d raw_b=%d filtered_a=%d filtered_b=%d base_a=%d base_b=%d "
        "delta=%u level=%u\r\n",
        pressure.raw_a, pressure.raw_b, pressure.filtered_a_raw, pressure.filtered_b_raw, pressure.baseline_a_raw,
        pressure.baseline_b_raw, (unsigned)pressure.delta_raw,
        (unsigned)od2_pressure_level_from_delta_raw(pressure.delta_raw));
    printf(
        "follow: state=%u enabled=%u delta=%umm cycle=%u\r\n", (unsigned)follow.state, follow.follow_enabled,
        (unsigned)follow.follow_height_delta_mm, (unsigned)follow.cycle_active);
    printf(
        "gear: active=%u phase=%u status=%u target=%u\r\n", control.gear_sequence_active, control.gear_phase,
        (unsigned)control.gear_action.status, control.gear_action.gear);
    printf("components: ready=0x%04x failed=0x%04x\r\n", system.initialized_mask, system.failed_mask);
    static const char *const routes[] = { "control", "direct", "mesh" };
    for (unsigned i = 0U; i < OD2_ENDPOINT_COUNT; i++) {
        od2_route_stats_t route;
        od2_exchange_statistics((od2_endpoint_t)i, &route);
        printf(
            "exchange.%s: offered=%lu delivered=%lu full=%lu closed=%lu purged=%lu peak=%lu max_wait_ms=%lu\r\n",
            routes[i], (unsigned long)route.offered, (unsigned long)route.delivered, (unsigned long)route.full,
            (unsigned long)route.closed, (unsigned long)route.discarded, (unsigned long)route.peak,
            (unsigned long)route.max_wait_ms);
    }
    static const char *const workers[] = { "ota", "mesh", "prefs", "hand", "direct" };
    for (unsigned i = 0U; i < OD2_WORK_COUNT; i++) {
        od2_work_stats_t member;
        od2_work_pool_statistics((od2_work_slot_t)i, &member);
        printf(
            "%s.%s: calls=%lu max_step_us=%lu max_gap_ms=%lu\r\n", i >= OD2_WORK_HAND ? "od2_fast" : "od2_bg",
            workers[i], (unsigned long)member.calls, (unsigned long)member.max_step_us,
            (unsigned long)member.max_gap_ms);
    }
    if (task_table_) {
        for (size_t i = 0; i < task_table_->count; ++i)
            print_task_status(&task_table_->rows[i]);
    }
    printf("od2_fast.stack_free_bytes=%lu\r\n", (unsigned long)od2_work_pool_fast_stack_free());
    printf("od2_bg.stack_free_bytes=%lu\r\n", (unsigned long)od2_work_pool_stack_free());
    printf(
        "resource: heap=%lu min_heap=%lu stack_free=%u\r\n", (unsigned long)osal_heap_free_bytes(OSAL_HEAP_DEFAULT),
        (unsigned long)osal_heap_minimum_bytes(OSAL_HEAP_DEFAULT), (unsigned)osal_task_stack_high_water_mark(NULL));
    fflush(stdout);
}

static const od2_console_command_t console_commands_[] = {
    { "height",   "move desk to height in mm",                                        handle_height_command   },
    { "desk",     "desk stop, retreat or gear run|save",                              handle_desk_command     },
    { "keyboard", "position, stop, follow, follow-delta, stall-current, stall-level", handle_keyboard_command },
    { "pressure", "level <1..3>, calibrate a|b pressure anti-collision",              handle_pressure_command },
    { "status",   "show desk, keyboard, follow and resources",                        handle_status_command   },
};

static bool commands_registered_;

od2_status_t od2_control_register_console_commands(const od2_task_table_t *table)
{
    if (!table || !table->rows || !table->count)
        return OD2_ERR_INVALID_ARG;
    if (commands_registered_) {
        return OD2_OK;
    }
    task_table_ = table;
    for (size_t index = 0U; index < sizeof(console_commands_) / sizeof(console_commands_[0]); ++index) {
        const od2_status_t error = od2_console_register_command(&console_commands_[index]);
        if (error != OD2_OK) {
            return error;
        }
    }
    commands_registered_ = true;
    return OD2_OK;
}
