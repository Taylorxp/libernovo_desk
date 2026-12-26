/**
 * @file od2_control_console.h
 * @brief 声明控制模块向 USB 调试终端注册命令的私有入口。
 */
#pragma once

#include "od2_device_diagnostic_contract.h"
#include "od2_status.h"
#include <stddef.h>

/** @brief 注册业务及只读诊断命令，注入任务显示与设备诊断回调。 */
od2_status_t od2_control_register_console_commands(void (*diagnostics)(void), od2_device_diag_read_t device_read);
