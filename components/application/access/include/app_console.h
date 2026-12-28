/**
 * @file app_console.h
 * @brief 声明可注册命令的 USB 文本调试终端。
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "app_console_contract.h"

typedef struct app_console_transport {
    app_status_t (*start)(void);
    void (*stop)(void);
    int (*read)(void *buffer, uint32_t length, uint32_t wait_ms);
    app_status_t (*write)(const uint8_t *data, size_t length, uint32_t wait_ms);
} app_console_transport_t;
/** @brief 组合根注入固定字节传输；Access 不依赖 USB/BSP 实现。 */
bool app_console_bind_transport(const app_console_transport_t *port);
/** @brief 仅 USB/终端所有者发送原始帧，等待单位 ms。 */
app_status_t app_console_write_binary(const uint8_t *data, size_t length, uint32_t wait_ms);

/** 原始字节处理器：返回 true 表示该字节已被二进制协议消费，不再进入文本行。 */
typedef bool (*app_console_byte_handler_fn)(uint8_t byte);

/** 注册唯一的原始字节处理器，供二进制协议在回显和分行之前截获字节。 */
void app_console_set_byte_handler(app_console_byte_handler_fn handler);

/** 协议开关回调：enabled=true 开启，false 关闭；返回 true 表示操作成功。 */
typedef bool (*app_console_protocol_control_fn)(bool enabled);

/** 注入协议开关回调，使 `proto on|off` 与 help/version 一样作为内置命令。 */
void app_console_set_protocol_control(app_console_protocol_control_fn control);

/** @brief 单次推进可选协议，返回距离下次调度的最大等待毫秒数；UINT32_MAX 表示无期限。 */
typedef uint32_t (*app_console_protocol_service_fn)(void);

/** @brief 组合阶段注册通常为 10 ms 的协议服务；仅诊断任务调用，不从定时器/ISR 写 USB。 */
void app_console_set_protocol_service(app_console_protocol_service_fn service);

/** 在终端启动前注册一项命令。 */
app_status_t app_console_register_command(const app_console_command_t *command);

/** 准备 USB Serial/JTAG 调试终端，不创建线程。 */
app_status_t app_console_prepare(void);
/** @brief USB 文本行状态，仅在一个任务栈上存在。 */
typedef struct app_console_session {
    char   line[128];
    size_t length;
    bool   skip_lf;
} app_console_session_t;
void app_console_begin(app_console_session_t *session);
bool app_console_running(void);
void app_console_step(app_console_session_t *session, uint32_t period_ms);
void app_console_end(void);
/** @brief 串行生命周期调用：从诊断线程之外请求退出；管理器负责等待当前 USB/命令调用完成。 */
void app_console_request_stop(void);
/** @brief 仅在统一管理器确认执行入口退出或创建失败后清理资源。 */
void app_console_release(void);
