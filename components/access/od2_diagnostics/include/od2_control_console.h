/**
 * @file od2_control_console.h
 * @brief 声明控制模块向 USB 调试终端注册命令的私有入口。
 */
#ifndef OD2_CONTROL_CONSOLE_H
#define OD2_CONTROL_CONSOLE_H

#include "esp_err.h"

/** 注册桌面、键盘、档位、跟随和状态命令。 */
esp_err_t od2_control_register_console_commands(void);

#endif /* !OD2_CONTROL_CONSOLE_H */
