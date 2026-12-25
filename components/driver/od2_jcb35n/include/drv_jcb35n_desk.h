/**
 * @file drv_jcb35n_desk.h
 * @brief JCB35N 升降桌设备 IO 与原始状态。
 */

#ifndef OD2_JCB35N_DESK_H
#define OD2_JCB35N_DESK_H

#include "jcb35n_proto.h"

#include <stdbool.h>
#include <stdint.h>

/* driver 持有 UART IO 传输；协议帧构造、校验和与响应解析见共享协议组件
 * components/protocols/jcb35n_protocol/（2026-10-22 提炼）。 */

/** @brief 从一帧合法 JCB35N 响应解码出的原始字段。 */
typedef jcb35n_proto_sts_t drv_jcb35n_sts_t;

/**
 * @brief 初始化升降桌 UART 传输。
 *
 * @retval true 初始化成功。
 * @retval false BSP UART 初始化失败。
 */
bool drv_jcb35n_desk_init(void);

/**
 * @brief 发送停止命令后幂等释放升降桌 UART。
 */
void drv_jcb35n_desk_deinit(void);

/**
 * @brief 返回驱动是否就绪。
 *
 * @retval true 已完成初始化。
 * @retval false 尚未初始化或已释放。
 */
bool drv_jcb35n_desk_is_rdy(void);

/**
 * @brief 发送上升命令。
 *
 * @retval true 驱动已就绪且命令帧发送成功。
 * @retval false 驱动未就绪或发送失败。
 */
bool drv_jcb35n_desk_move_up(void);

/**
 * @brief 发送下降命令。
 *
 * @retval true 驱动已就绪且命令帧发送成功。
 * @retval false 驱动未就绪或发送失败。
 */
bool drv_jcb35n_desk_move_down(void);

/**
 * @brief 发送停止命令。
 *
 * @retval true 驱动已就绪且命令帧发送成功。
 * @retval false 驱动未就绪或发送失败。
 */
bool drv_jcb35n_desk_stop(void);

/**
 * @brief 发送急停命令。
 *
 * @retval true 驱动已就绪且命令帧发送成功。
 * @retval false 驱动未就绪或发送失败。
 */
bool drv_jcb35n_desk_emergency_stop(void);

/**
 * @brief 发送到指定高度命令。
 *
 * @param height_mm 目标高度（mm）。
 * @retval true 驱动已就绪且命令帧发送成功。
 * @retval false 驱动未就绪或发送失败。
 */
bool drv_jcb35n_desk_move_to_height(uint16_t height_mm);

/**
 * @brief 发送保存记忆位命令。
 *
 * @param slot 记忆槽位 1-4。
 * @retval true 驱动已就绪且命令帧发送成功。
 * @retval false 驱动未就绪、槽位非法或发送失败。
 */
bool drv_jcb35n_desk_save_memory(uint8_t slot);

/**
 * @brief 发送运行到记忆位命令。
 *
 * @param slot 记忆槽位 1-4。
 * @retval true 驱动已就绪且命令帧发送成功。
 * @retval false 驱动未就绪、槽位非法或发送失败。
 */
bool drv_jcb35n_desk_run_memory(uint8_t slot);

/**
 * @brief 发送设置速度上限命令。
 *
 * @param type 速度上限 Type 字节（0-255）。
 * @retval true 驱动已就绪且命令帧发送成功。
 * @retval false 驱动未就绪或发送失败。
 */
bool drv_jcb35n_desk_set_spd_limit(uint8_t type);

/**
 * @brief 发送设置运行速度命令。
 *
 * @param type 运行速度 Type 字节（0-255）。
 * @retval true 驱动已就绪且命令帧发送成功。
 * @retval false 驱动未就绪或发送失败。
 */
bool drv_jcb35n_desk_set_run_spd(uint8_t type);

/**
 * @brief 发送执行遇阻回退命令。
 *
 * 仅在立柱运行过程中生效（慢停止阶段除外），由控制器自动完成回退。
 *
 * @retval true 驱动已就绪且命令帧发送成功。
 * @retval false 驱动未就绪或发送失败。
 */
bool drv_jcb35n_desk_obstacle_retract(void);

/**
 * @brief 发送查询状态命令。
 *
 * @retval true 驱动已就绪且命令帧发送成功。
 * @retval false 驱动未就绪或发送失败。
 */
bool drv_jcb35n_desk_query_sts(void);

/**
 * @brief 读取并解析一帧升降桌状态（读走本次接收的全部字节）。
 *
 * @param sts 成功时写入解码后的原始状态。
 * @retval true 解析出一帧完整状态。
 * @retval false 驱动未就绪、参数为空、无接收数据或本次接收无完整帧。
 */
bool drv_jcb35n_desk_poll_sts(drv_jcb35n_sts_t *sts);

#endif /* OD2_JCB35N_DESK_H */
