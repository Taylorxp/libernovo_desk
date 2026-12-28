/** @file app_control_diagnostic_console.h @brief Access 私有控制事务诊断呈现。 */
#pragma once
#include "app_observation.h"

/** @brief 打印同一次业务发布的压力保护事务证据。 */
void app_diagnostic_print_pressure(const pressure_diagnostic_t *pressure);
/** @brief 打印实际维护阶段和当前/最近裁决原因。 */
void app_diagnostic_print_maintenance(void);
/** @brief 只读展示现有配置事务与启动恢复证据。 */
void app_diagnostic_print_config(void);
