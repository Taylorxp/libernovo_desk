/**
 * @file od2_console.h
 * @brief 声明可注册命令的 USB 文本调试终端。
 */
#ifndef OD2_CONSOLE_H
#define OD2_CONSOLE_H

#include <stdbool.h>
#include <stdint.h>

#include "od2_status.h"

struct osal_worker;

/** 调试命令处理回调，参数为包含命令和参数的完整输入行。 */
typedef void (*od2_console_command_handler_fn)(char *line);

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

/** 调试命令名称、帮助文本和处理回调。 */
typedef struct od2_console_command {
    const char                    *name;
    const char                    *help;
    od2_console_command_handler_fn handler;
} od2_console_command_t;

/** 在终端启动前注册一项命令。 */
od2_status_t od2_console_register_command(const od2_console_command_t *command);

/** 启动 USB Serial/JTAG 调试终端。 */
od2_status_t od2_console_start(const struct osal_worker *worker);
/** @brief 产品任务表的执行入口。 @param context 未使用；只能由调度器调用。 */
void od2_console_run(void *context);
/** @brief 串行生命周期调用：从诊断线程之外请求退出并等待当前 USB/命令调用完成，再回收驱动。 */
void od2_console_stop(void);

#endif /* !OD2_CONSOLE_H */
