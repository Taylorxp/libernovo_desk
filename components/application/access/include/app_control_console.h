/**
 * @file app_control_console.h
 * @brief 声明控制模块向 USB 调试终端注册命令的私有入口。
 */
#pragma once

#include "app_status.h"
#include "device_diagnostic_contract.h"
#include <stddef.h>

/** @brief 注册业务及只读诊断命令，注入任务显示与设备诊断回调。 */
app_status_t app_control_register_console_commands(void (*diagnostics)(void), device_diag_read_t device_read);
