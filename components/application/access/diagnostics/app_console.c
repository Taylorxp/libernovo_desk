/**
 * @file app_console.c
 * @brief 提供 USB Serial/JTAG 行编辑、基础命令和动态命令注册。
 */
#include "app_console.h"
#include "osal_api.h"

#include "app_log.h"
#include "platform.h"
#include <ctype.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>

enum {
    CONSOLE_MAX_COMMANDS = 20U,
};

static const app_console_transport_t  *serial_transport_;
static const char                     *TAG = "app_console";
static const app_console_command_t    *commands_[CONSOLE_MAX_COMMANDS];
static size_t                          command_count_;
static app_console_byte_handler_fn     byte_handler_;
static app_console_protocol_control_fn protocol_control_;
static app_console_protocol_service_fn protocol_service_;
static atomic_bool                     started_;

/* 输出提示符并立即刷新，便于串口工具稳定显示。 */
static void print_prompt(void)
{
    fputs("od2_console > ", stdout);
    fflush(stdout);
}

/* 输出基础命令和所有运行时注册命令。 */
static void print_help(void)
{
    puts("");
    puts("Commands:");
    /* 帮助列表不再公开问号别名。 */
    puts("  help            - show help");
    puts("  version         - show firmware version");
    puts("  reboot          - restart ESP32-S3");
    puts("  proto           - enable or disable the binary debug protocol");
    for (size_t index = 0U; index < command_count_; ++index) {
        const size_t name_length = strlen(commands_[index]->name);
        printf("  %s", commands_[index]->name);
        for (size_t padding = name_length; padding < 15U; ++padding) {
            putchar(' ');
        }
        printf(" - %s\r\n", commands_[index]->help);
    }
    putchar('\r');
    putchar('\n');
    fflush(stdout);
}

/* 输出当前固件描述信息。 */
static void print_version(void)
{
    platform_fw_identity_t identity;
    printf(
        "version: %s\r\n", platform_fw_identity(&identity) && identity.version_str ? identity.version_str : "unknown");
    fflush(stdout);
}

/* 处理内置 proto 命令，协议开关动作由注入的回调执行。 */
static void handle_proto_command(char *line)
{
    char      action[8] = { 0 };
    const int fields    = line != NULL ? sscanf(line, "%*s %7s", action) : 0;
    if (protocol_control_ == NULL) {
        puts("proto: not supported");
        fflush(stdout);
        return;
    }
    if (fields == 1 && strcasecmp(action, "on") == 0) {
        puts(protocol_control_(true) ? "proto: on" : "proto: start failed");
    } else if (fields == 1 && strcasecmp(action, "off") == 0) {
        (void)protocol_control_(false);
        puts("proto: off");
    } else {
        puts("usage: proto on|off");
    }
    fflush(stdout);
}

/* 提取并规范化首个命令字，参数部分不在这里拆分。 */
static size_t get_command(const char *line, char *command, size_t capacity)
{
    size_t length = 0U;
    if (line == NULL || command == NULL || capacity == 0U) {
        return 0U;
    }
    while (line[length] != '\0' && !isspace((unsigned char)line[length])) {
        if (length + 1U >= capacity) {
            return 0U;
        }
        command[length] = (char)tolower((unsigned char)line[length]);
        ++length;
    }
    command[length] = '\0';
    return length;
}

/* 执行基础命令或分派给注册命令处理器。 */
static void dispatch_line(char *line)
{
    char command[32];
    if (get_command(line, command, sizeof(command)) == 0U) {
        return;
    }
    /* 基础帮助仅由 help 命令触发。 */
    if (strcmp(command, "help") == 0) {
        print_help();
        return;
    }
    if (strcmp(command, "version") == 0) {
        print_version();
        return;
    }
    if (strcmp(command, "reboot") == 0) {
        puts("reboot: accepted");
        fflush(stdout);
        osal_delay_ticks(osal_ticks_from_ms(100U));
        platform_restart();
    }
    if (strcmp(command, "proto") == 0) {
        handle_proto_command(line);
        return;
    }
    for (size_t index = 0U; index < command_count_; ++index) {
        if (strcmp(command, commands_[index]->name) == 0) {
            commands_[index]->handler(line);
            return;
        }
    }
    APP_LOGI(TAG, "Unknown command: %s", command);
    /* 问号作为普通未知命令处理，不再自动输出帮助。 */
    if (strcmp(command, "?") != 0) {
        print_help();
    }
}

void app_console_begin(app_console_session_t *session)
{
    *session = (app_console_session_t){ 0 };
    print_help();
    print_prompt();
}

bool app_console_running(void)
{
    return started_;
}

/** @brief 单次 USB/D2 服务与行编辑；等待上限由任务调用者传入。 */
void app_console_step(app_console_session_t *session, uint32_t period_ms)
{
    uint8_t value = 0U;
    /* 每次只等到下一个服务期限。输入持续到达时也会回到这里检查，避免状态帧被饿死。 */
    uint32_t wait_ms = protocol_service_ != NULL ? protocol_service_() : UINT32_MAX;
    if (wait_ms > period_ms) {
        wait_ms = period_ms;
    }
    const int received = serial_transport_->read(&value, 1U, wait_ms);
    if (!started_ || received <= 0) {
        return;
    }
    /* 二进制协议优先消费字节；返回 true 时不回显、不进入文本行。 */
    if (byte_handler_ != NULL && byte_handler_(value)) {
        return;
    }
    if (value == '\n' && session->skip_lf) {
        session->skip_lf = false;
        return;
    }
    session->skip_lf = value == '\r';
    if (value == '\r' || value == '\n') {
        putchar('\n');
        session->line[session->length] = '\0';
        if (session->length > 0U) {
            dispatch_line(session->line);
        }
        session->length = 0U;
        print_prompt();
    } else if (value == '\b' || value == 0x7FU) {
        if (session->length > 0U) {
            --session->length;
            fputs("\b \b", stdout);
            fflush(stdout);
        }
    } else if (isprint((unsigned char)value)) {
        if (session->length < sizeof(session->line) - 1U) {
            session->line[session->length++] = (char)value;
            putchar(value);
            fflush(stdout);
        } else {
            puts("\r\nLine too long");
            session->length = 0U;
            print_prompt();
        }
    }
}

void app_console_end(void)
{
    /* 退出请求不是强杀：完成当前写/解析后关闭 D2。 */
    if (protocol_control_ != NULL)
        (void)protocol_control_(false);
}

/* 注册唯一原始字节处理器；仅在终端启动前的组装阶段调用。 */
void app_console_set_byte_handler(app_console_byte_handler_fn handler)
{
    byte_handler_ = handler;
}

/* 注入协议开关回调；console 只负责命令文本，不依赖协议组件。 */
void app_console_set_protocol_control(app_console_protocol_control_fn control)
{
    protocol_control_ = control;
}

void app_console_set_protocol_service(app_console_protocol_service_fn service)
{
    protocol_service_ = service;
}

app_status_t app_console_register_command(const app_console_command_t *command)
{
    if (command == NULL || command->name == NULL || command->help == NULL || command->handler == NULL ||
        command->name[0] == '\0' || started_) {
        return APP_ERR_INVALID_ARG;
    }
    if (command_count_ >= CONSOLE_MAX_COMMANDS) {
        return APP_ERR_NO_MEM;
    }
    for (size_t index = 0U; index < command_count_; ++index) {
        if (strcmp(command->name, commands_[index]->name) == 0) {
            return APP_ERR_INVALID_STATE;
        }
    }
    commands_[command_count_++] = command;
    return APP_OK;
}

bool app_console_bind_transport(const app_console_transport_t *port)
{
    if (!port || !port->start || !port->stop || !port->read || !port->write ||
        (serial_transport_ && serial_transport_ != port))
        return false;
    serial_transport_ = port;
    return true;
}

app_status_t app_console_write_binary(const uint8_t *data, size_t length, uint32_t wait_ms)
{
    return serial_transport_ ? serial_transport_->write(data, length, wait_ms) : APP_ERR_INVALID_STATE;
}

app_status_t app_console_prepare(void)
{
    if (started_) {
        return APP_OK;
    }
    if (!serial_transport_ || serial_transport_->start() != APP_OK) {
        return APP_FAIL;
    }
    started_ = true;
    return APP_OK;
}

void app_console_request_stop(void)
{
    if (!started_) {
        return;
    }
    started_ = false;
}

void app_console_release(void)
{
    if (serial_transport_)
        serial_transport_->stop();
}
