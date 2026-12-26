/** @file od2_diagnostic_console.h @brief Access 私有的 USB 诊断显示与注册注入接口。 */
#pragma once

#include "od2_device_diagnostic_contract.h"

/** @brief 装配期注入只读任务显示与设备快照。 */
void od2_diagnostic_console_bind(void (*timing)(void), od2_device_diag_read_t device_read);
/** @brief USB 文本 status 命令，只读展示。 */
void od2_diagnostic_handle_status(char *line);
/** @brief USB 文本 diag 子命令，仅调用只读诊断接口。 */
void od2_diagnostic_handle_diag(char *line);
