/** @file od2_access_executor.h @brief 接入服务的执行请求端口；不暴露线程、周期或回调注册。 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum od2_access_member {
    OD2_ACCESS_OTA,
    OD2_ACCESS_MESH,
    OD2_ACCESS_HAND,
    OD2_ACCESS_DIRECT,
    OD2_ACCESS_MEMBER_COUNT
} od2_access_member_t;

typedef struct od2_access_executor {
    bool (*enable)(od2_access_member_t member);
    void (*disable)(od2_access_member_t member);
    void (*kick)(od2_access_member_t member);
} od2_access_executor_t;

/** @brief 由 Tasks 在任何接入初始化前绑定唯一不变端口。 */
bool od2_access_executor_install(const od2_access_executor_t *executor);
/** @brief 使能已定义成员；未安装执行器时返回失败。 */
bool od2_access_work_enable(od2_access_member_t member);
/** @brief 禁止进入并等待正在执行的成员完成。 */
void od2_access_work_disable(od2_access_member_t member);
/** @brief 仅提示调度器；不代表本次业务已执行。 */
void od2_access_work_kick(od2_access_member_t member);

/** @brief 接入模块的一次有界推进，调用者为 Tasks 固定成员表。 */
void od2_ble_jobs_step(uint32_t now_ms);
void od2_ble_mesh_tick(uint32_t now_ms);
void od2_hand_controller_step(uint32_t now_ms);
void od2_ble_protocol_step(uint32_t now_ms);
