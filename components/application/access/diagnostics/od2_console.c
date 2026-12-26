/**
 * @file od2_console.c
 * @brief 提供 USB Serial/JTAG 行编辑、基础命令和动态命令注册。
 */
#include "od2_console.h"
#include "osal_worker.h"

#include "app_log.h"
#include "platform.h"
#include <assert.h>
#include <ctype.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>

#include "od2_serial_port.h"

enum {
    CONSOLE_LINE_BYTES   = 128U,
    CONSOLE_MAX_COMMANDS = 20U,
};

static const char                     *TAG = "od2_console";
static const od2_console_command_t    *commands_[CONSOLE_MAX_COMMANDS];
static size_t                          command_count_;
static od2_console_byte_handler_fn     byte_handler_;
static od2_console_protocol_control_fn protocol_control_;
static od2_console_protocol_service_fn protocol_service_;
static osal_semaphore_storage_t        exit_store_;
static osal_semaphore_handle_t         exit_;
static const osal_worker_t            *task_;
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

/* 从 USB FIFO 逐字节接收，完成回显、退格和整行分派。 */
void od2_console_run(void *context)
{
    const osal_worker_t *worker                   = context;
    char                 line[CONSOLE_LINE_BYTES] = { 0 };
    size_t               length                   = 0U;
    uint8_t              value                    = 0U;
    bool                 skip_lf                  = false;

    print_help();
    print_prompt();
    while (started_) {
        osal_worker_heartbeat(worker);
        /* 每次只等到下一个服务期限。输入持续到达时也会回到这里检查，避免状态帧被饿死。 */
        uint32_t wait_ms = protocol_service_ != NULL ? protocol_service_() : UINT32_MAX;
        if (wait_ms > worker->period_ms) {
            wait_ms = worker->period_ms;
        }
        const int received = od2_serial_port_read_bytes(&value, 1U, osal_ticks_from_ms(wait_ms));
        if (!started_ || received <= 0) {
            continue;
        }
        /* 二进制协议优先消费字节；返回 true 时不回显、不进入文本行。 */
        if (byte_handler_ != NULL && byte_handler_(value)) {
            continue;
        }
        if (value == '\n' && skip_lf) {
            skip_lf = false;
            continue;
        }
        skip_lf = value == '\r';
        if (value == '\r' || value == '\n') {
            putchar('\n');
            line[length] = '\0';
            if (length > 0U) {
                dispatch_line(line);
            }
            length = 0U;
            print_prompt();
        } else if (value == '\b' || value == 0x7FU) {
            if (length > 0U) {
                --length;
                fputs("\b \b", stdout);
                fflush(stdout);
            }
        } else if (isprint((unsigned char)value)) {
            if (length < sizeof(line) - 1U) {
                line[length++] = (char)value;
                putchar(value);
                fflush(stdout);
            } else {
                puts("\r\nLine too long");
                length = 0U;
                print_prompt();
            }
        }
    }
    /* 退出请求不是强杀：完成当前写/解析，关闭 D2，再交还 USB 资源。 */
    if (protocol_control_ != NULL) {
        (void)protocol_control_(false);
    }
    (void)osal_semaphore_give(exit_);
    /* 返回统一入口后由它确认退出并自挂起。 */
}

/* 注册唯一原始字节处理器；仅在终端启动前的组装阶段调用。 */
void od2_console_set_byte_handler(od2_console_byte_handler_fn handler)
{
    byte_handler_ = handler;
}

/* 注入协议开关回调；console 只负责命令文本，不依赖协议组件。 */
void od2_console_set_protocol_control(od2_console_protocol_control_fn control)
{
    protocol_control_ = control;
}

void od2_console_set_protocol_service(od2_console_protocol_service_fn service)
{
    protocol_service_ = service;
}

od2_status_t od2_console_register_command(const od2_console_command_t *command)
{
    if (command == NULL || command->name == NULL || command->help == NULL || command->handler == NULL ||
        command->name[0] == '\0' || started_) {
        return OD2_ERR_INVALID_ARG;
    }
    if (command_count_ >= CONSOLE_MAX_COMMANDS) {
        return OD2_ERR_NO_MEM;
    }
    for (size_t index = 0U; index < command_count_; ++index) {
        if (strcmp(command->name, commands_[index]->name) == 0) {
            return OD2_ERR_INVALID_STATE;
        }
    }
    commands_[command_count_++] = command;
    return OD2_OK;
}

od2_status_t od2_console_start(const osal_worker_t *worker)
{
    if (!worker || worker->entry != od2_console_run || (task_ && task_ != worker))
        return OD2_ERR_INVALID_ARG;
    if (!task_)
        task_ = worker;
    if (started_) {
        return OD2_OK;
    }
    if (od2_serial_port_start() != OD2_OK) {
        return OD2_FAIL;
    }
    if (exit_ == NULL) {
        exit_ = osal_binary_semaphore_create_static(&exit_store_);
    }
    if (exit_ == NULL) {
        od2_serial_port_stop();
        return OD2_ERR_NO_MEM;
    }
    started_ = true;
    if (!osal_worker_start(task_, od2_console_run)) {
        started_ = false;
        od2_serial_port_stop();
        return OD2_ERR_NO_MEM;
    }
    return OD2_OK;
}

void od2_console_stop(void)
{
    if (!started_) {
        return;
    }
    assert(!osal_worker_is_current(task_));
    started_ = false;
    (void)osal_semaphore_take(exit_, osal_max_delay());
    /* 双核上退出信号可能先于自挂起被观察到。等待挂起，避免重启复用尚在另一核运行的静态栈。 */
    osal_worker_join(task_);
    od2_serial_port_stop();
}
