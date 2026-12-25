/**
 * @file od2_control_console.h
 * @brief 声明控制模块向 USB 调试终端注册命令的私有入口。
 */
#ifndef OD2_CONTROL_CONSOLE_H
#define OD2_CONTROL_CONSOLE_H

#include "od2_status.h"
#include <stddef.h>

struct osal_worker;

/** 注册桌面、键盘、档位、跟随和状态命令。 */
od2_status_t od2_control_register_console_commands(const struct osal_worker *rows, size_t count);

#endif /* !OD2_CONTROL_CONSOLE_H */
