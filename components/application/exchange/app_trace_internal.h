/** @file app_trace_internal.h @brief Exchange 生命周期事件写入接口，诊断不反向驱动业务。 */
#pragma once
#include "app_trace.h"

/** @brief 分配本机提交编号并追加准入事件，含未准入/未初始化提交。 */
uint32_t app_trace_admission(const app_command_t *command, app_admission_t result);
/** @brief 追加已填写事件；时间、序号由追踪拥有者写入。 */
void app_trace_append(app_trace_entry_t entry);
/** @brief 记录领取或行政清除，不把领取当作业务受理。 */
void app_trace_command(const app_command_t *command, app_trace_stage_t stage, uint32_t detail);
/** @brief 记录 Control 受理或 SDK 受理消息结算；返回值不参与业务。 */
void app_trace_result(const app_command_result_t *result, app_trace_stage_t stage, uint32_t detail);
/** @brief 记录终态或 SDK 终态消息结算；返回值不参与业务。 */
void app_trace_outcome(const operation_outcome_t *outcome, app_trace_stage_t stage, uint32_t detail);
