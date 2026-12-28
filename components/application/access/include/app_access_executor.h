/** @file app_access_executor.h @brief 接入服务的执行请求端口；不暴露线程、周期或回调注册。 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum app_access_member {
    APP_ACCESS_OTA,
    APP_ACCESS_MESH,
    APP_ACCESS_HAND,
    APP_ACCESS_DIRECT,
    APP_ACCESS_MEMBER_COUNT
} app_access_member_t;

typedef struct app_access_executor {
    bool (*enable)(app_access_member_t member);
    void (*disable)(app_access_member_t member);
    void (*kick)(app_access_member_t member);
} app_access_executor_t;

/** @brief 由 Tasks 在任何接入初始化前绑定唯一不变端口。 */
bool app_access_executor_install(const app_access_executor_t *executor);
/** @brief 使能已定义成员；未安装执行器时返回失败。 */
bool app_access_work_enable(app_access_member_t member);
/** @brief 禁止进入并等待正在执行的成员完成。 */
void app_access_work_disable(app_access_member_t member);
/** @brief 仅提示调度器；不代表本次业务已执行。 */
void app_access_work_kick(app_access_member_t member);

/** @brief 接入模块的一次有界推进，调用者为 Tasks 固定成员表。 */
void ble_ota_jobs_step(uint32_t now_ms);
void ble_mesh_tick(uint32_t now_ms);
void hand_controller_step(uint32_t now_ms);
void ble_direct_protocol_step(uint32_t now_ms);
