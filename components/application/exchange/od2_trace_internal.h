/** @file od2_trace_internal.h @brief Exchange 生命周期事件写入接口，诊断不反向驱动业务。 */
#pragma once
#include "od2_trace.h"

/** @brief 分配本机提交编号并追加准入事件，含未准入/未初始化提交。 */
uint32_t od2_trace_admission(const od2_command_t *command, od2_admission_t result);
/** @brief 追加已填写事件；时间、序号由追踪拥有者写入。 */
void od2_trace_append(od2_trace_entry_t entry);
/** @brief 记录领取或行政清除，不把领取当作业务受理。 */
void od2_trace_command(const od2_command_t *command, od2_trace_stage_t stage, uint32_t detail);
/** @brief 记录 Control 受理或 SDK 受理消息结算；返回值不参与业务。 */
void od2_trace_result(const od2_command_result_t *result, od2_trace_stage_t stage, uint32_t detail);
/** @brief 记录终态或 SDK 终态消息结算；返回值不参与业务。 */
void od2_trace_outcome(const od2_operation_outcome_t *outcome, od2_trace_stage_t stage, uint32_t detail);
