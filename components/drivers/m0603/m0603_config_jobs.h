/** @file m0603_config_jobs.h @brief 电机参数配置的单笔不可变后台存储事务。 */
#pragma once
#include "drv_m0603_config.h"

/** @brief 组合上下文启动后台存储成员；唤醒回调生命周期固定。 */
bool m0603_config_jobs_start(void (*wake)(void));
/** @brief 仅停止后台成员且通信 owner 已退出后释放；排队未执行值可取消。 */
void m0603_config_jobs_stop(void);
/** @brief P7 非阻塞复制完整参数表；忙/未启动返回 false。 */
bool m0603_config_jobs_submit(const drv_m0603_config_t *snapshot);
/** @brief 慢池执行一次原始 NVS 保存；不读取或者修改电机状态。 */
void m0603_config_jobs_step(uint32_t now_ms);
/** @brief P7 取得真实存储结果并回收槽。 */
bool m0603_config_jobs_take(app_status_t *result);
