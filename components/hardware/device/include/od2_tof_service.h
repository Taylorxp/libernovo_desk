/**
 * @file od2_tof_service.h
 * @brief 声明三槽 TOF 周期采样服务。
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>

#include "od2_observation.h"
#include "od2_state_model.h"
#include "od2_status.h"

od2_status_t od2_tof_service_prepare(void);
/** @brief 单次测距采样并发布值，关闭时返回 false。 */
bool od2_tof_service_step(void);
void od2_tof_service_request_stop(void);
/** @brief 仅在统一管理器确认执行入口退出或创建失败后清理资源。 */
void od2_tof_service_release(void);
bool od2_tof_service_get_status(od2_tof_status_t *status);

/** 每槽独立的本代采样诊断，计数饱和；时间均为这次轮询起点，单位 ms（可回绕）。 */
typedef struct od2_tof_slot_health {
    uint32_t attempts;      /**< 已完成的读槽尝试。 */
    uint32_t read_failures; /**< 读槽调用未能返回样本。 */
    uint32_t not_ready;     /**< 返回样本但通信未就绪。 */
    uint32_t no_new_frame;  /**< 通信就绪但没有新帧。 */
    uint32_t new_frames;    /**< 收到独立的新帧，不要求距离有效。 */
    uint32_t valid_ranges;  /**< 新帧且距离有效，与任务心跳独立。 */
    uint32_t last_attempt_ms;
    uint32_t last_frame_ms; /**< new_frames 非零时有效。 */
    uint32_t last_valid_ms; /**< valid_ranges 非零时有效，不被失败或重复帧刷新。 */
} od2_tof_slot_health_t;

/** @brief 复制单槽采样诊断，不发起测距。 @param slot 槽号。 @param[out] out 目标快照。
 * @return 服务已准备且槽号有效时返回 true。 */
bool od2_tof_service_slot_health(size_t slot, od2_tof_slot_health_t *out);
