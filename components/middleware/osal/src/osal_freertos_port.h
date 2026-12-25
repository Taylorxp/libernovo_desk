/** @file osal_freertos_port.h @brief FreeRTOS 芯片端口的时钟、栈单位与执行上下文契约。 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "osal_api.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 读取端口单调微秒时钟。 @return 自启动起的微秒数。 @note 不得以节拍时钟代替。 */
int64_t osal_freertos_port_now_us(void);

/** @brief 将栈容量转换为端口创建任务使用的单位。 @param stack_size_bytes 栈容量，单位字节。 @return 端口栈深。 */
uint32_t osal_freertos_port_stack_depth(uint32_t stack_size_bytes);

/** @brief 读取任务剩余栈高水位。 @param task 任务句柄，NULL 表示当前任务。 @return 剩余栈字节数。 */
uint32_t osal_freertos_port_stack_high_water_bytes(osal_task_handle_t task);

/** @brief 确认任务已挂起并离开所有处理器。 @param task 有效任务句柄。 @return 可回收时为 true。 @note 调用方须禁止恢复任务。 */
bool osal_freertos_port_task_is_suspended(osal_task_handle_t task);

/** @brief 读取内部可按字节访问的 RAM 堆诊断。 @param info 输出诊断。 @return 参数有效且平台支持。 */
bool osal_freertos_port_internal_heap_info(osal_internal_heap_info_t *info);

/** @brief 进入任务或中断共享的临界区。 @param critical 锁存储。 @note 必须配对退出，期间不得阻塞。 */
void osal_freertos_port_critical_enter(osal_critical_t *critical);

/** @brief 退出当前持有的临界区。 @param critical 与进入时相同的锁存储。 */
void osal_freertos_port_critical_exit(osal_critical_t *critical);

#ifdef __cplusplus
}
#endif
