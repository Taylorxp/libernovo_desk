/** @file od2_trace_console.h @brief Access 私有追踪名称和只读环呈现。 */
#pragma once
#include "od2_trace.h"

/** @brief 准入判定固定诊断名称。 */
const char *od2_diagnostic_admission_name(od2_admission_t value);
/** @brief 业务命令类型固定名称，未知值显示 unknown。 */
const char *od2_diagnostic_command_name(od2_command_type_t value);
/** @brief 复制环边界并逐项读取追踪，过期条目不补造。 */
void od2_diagnostic_print_trace(void);
