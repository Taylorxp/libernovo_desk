/**
 * @file app_console_contract.h
 * @brief 诊断命令注册值契约；设备插件不依赖具体访问终端。
 */
#pragma once
#include "app_status.h"

/** 调试命令处理回调，参数为包含命令和参数的完整输入行。 */
typedef void (*app_console_command_handler_fn)(char *line);

/** 调试命令名称、帮助文本和处理回调。 */
typedef struct app_console_command {
    const char                    *name;
    const char                    *help;
    app_console_command_handler_fn handler;
} app_console_command_t;

/** @brief 组合阶段注册静态命令，返回终端实际受理状态。 */
typedef app_status_t (*app_console_register_fn)(const app_console_command_t *command);
