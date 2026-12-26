/**
 * @file od2_control_console.h
 * @brief 声明控制模块向 USB 调试终端注册命令的私有入口。
 */
#pragma once

#include "od2_status.h"
#include <stddef.h>

struct osal_worker;

/** 注册桌面、键盘、档位、跟随和状态命令。 */
od2_status_t od2_control_register_console_commands(const struct osal_worker *rows, size_t count);
