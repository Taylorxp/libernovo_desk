/**
 * @file od2_console.h
 * @brief 声明可注册命令的 USB 文本调试终端。
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "od2_console_contract.h"

/** 原始字节处理器：返回 true 表示该字节已被二进制协议消费，不再进入文本行。 */
typedef bool (*od2_console_byte_handler_fn)(uint8_t byte);

/** 注册唯一的原始字节处理器，供二进制协议在回显和分行之前截获字节。 */
void od2_console_set_byte_handler(od2_console_byte_handler_fn handler);

/** 协议开关回调：enabled=true 开启，false 关闭；返回 true 表示操作成功。 */
typedef bool (*od2_console_protocol_control_fn)(bool enabled);

/** 注入协议开关回调，使 `proto on|off` 与 help/version 一样作为内置命令。 */
void od2_console_set_protocol_control(od2_console_protocol_control_fn control);

/** @brief 单次推进可选协议，返回距离下次调度的最大等待毫秒数；UINT32_MAX 表示无期限。 */
typedef uint32_t (*od2_console_protocol_service_fn)(void);

/** @brief 组合阶段注册通常为 10 ms 的协议服务；仅诊断任务调用，不从定时器/ISR 写 USB。 */
void od2_console_set_protocol_service(od2_console_protocol_service_fn service);

/** 在终端启动前注册一项命令。 */
od2_status_t od2_console_register_command(const od2_console_command_t *command);

/** 准备 USB Serial/JTAG 调试终端，不创建线程。 */
od2_status_t od2_console_prepare(void);
/** @brief USB 文本行状态，仅在一个任务栈上存在。 */
typedef struct od2_console_session {
    char   line[128];
    size_t length;
    bool   skip_lf;
} od2_console_session_t;
void od2_console_begin(od2_console_session_t *session);
bool od2_console_running(void);
void od2_console_step(od2_console_session_t *session, uint32_t period_ms);
void od2_console_end(void);
/** @brief 串行生命周期调用：从诊断线程之外请求退出；管理器负责等待当前 USB/命令调用完成。 */
void od2_console_request_stop(void);
/** @brief 仅在统一管理器确认执行入口退出或创建失败后清理资源。 */
void od2_console_release(void);
