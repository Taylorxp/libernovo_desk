/**
 * @file od2_console_contract.h
 * @brief 诊断命令注册值契约；设备插件不依赖具体访问终端。
 */
#pragma once
#include "od2_status.h"

/** 调试命令处理回调，参数为包含命令和参数的完整输入行。 */
typedef void (*od2_console_command_handler_fn)(char *line);

/** 调试命令名称、帮助文本和处理回调。 */
typedef struct od2_console_command {
    const char                    *name;
    const char                    *help;
    od2_console_command_handler_fn handler;
} od2_console_command_t;

/** @brief 组合阶段注册静态命令，返回终端实际受理状态。 */
typedef od2_status_t (*od2_console_register_fn)(const od2_console_command_t *command);
