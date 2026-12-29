/** @file app_task_owners.h @brief 组合根的任务所有者启动与回收适配。 */
#pragma once

#include "app_task_manager.h"

/** @brief 启动快池并记录原故障语义。 @param worker 静态任务行。 @return 启动结果。 */
app_status_t app_task_owner_start_fast(const osal_worker_t *worker);
/** @brief 启动慢池并记录原故障语义。 @param worker 静态任务行。 @return 启动结果。 */
app_status_t app_task_owner_start_background(const osal_worker_t *worker);
/** @brief 通过小桌板注册接口准备电机及启动任务。 @param worker 静态任务行。 @return 启动结果。 */
app_status_t app_task_owner_start_motor(const osal_worker_t *worker);
/** @brief 准备 Control 核心服务，不依赖诊断命令注册。 @param worker 静态任务行。 @return 启动结果。 */
app_status_t app_task_owner_start_control(const osal_worker_t *worker);
/** @brief 初始化测距设备并启动采样任务。 @param worker 静态任务行。 @return 启动结果。 */
app_status_t app_task_owner_start_tof(const osal_worker_t *worker);
/** @brief 启动唯一 USB/D2 工作任务。 @param worker 静态任务行。 @return 启动结果。 */
app_status_t app_task_owner_start_usb(const osal_worker_t *worker);
/** @brief 关闭小桌板服务并回收通信任务。 @param worker 静态任务行。 @return 已回收。 */
bool app_task_owner_stop_motor(const osal_worker_t *worker);
/** @brief 关闭 Control 并等待原持久化续接完成。 @param worker 静态任务行。 @return 已回收。 */
bool app_task_owner_stop_control(const osal_worker_t *worker);
/** @brief 停止采样并回收 I2C 服务。 @param worker 静态任务行。 @return 已回收。 */
bool app_task_owner_stop_tof(const osal_worker_t *worker);
/** @brief 关闭 USB/D2 工作任务。 @param worker 静态任务行。 @return 已回收。 */
bool app_task_owner_stop_usb(const osal_worker_t *worker);

/** @brief 统一回收确认后释放资源。 */
void app_task_owner_release_motor(const osal_worker_t *worker);
void app_task_owner_release_control(const osal_worker_t *worker);
void app_task_owner_release_tof(const osal_worker_t *worker);
void app_task_owner_release_usb(const osal_worker_t *worker);
void app_task_owner_report(const osal_worker_t *worker, app_status_t result);

/** @brief 预检成功后先关闭该组业务入场，不回收任务。 */
void app_task_owner_close_group(app_task_group_t group);
