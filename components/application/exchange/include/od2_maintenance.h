/** @file od2_maintenance.h @brief Control 授权的单槽维护事务，跨线程仅传值。 */
#pragma once

#include "od2_maintenance_contract.h"
#include <stdbool.h>
#include <stdint.h>

typedef enum od2_maintenance_phase {
    OD2_MAINTENANCE_IDLE,
    OD2_MAINTENANCE_REQUESTED,
    OD2_MAINTENANCE_GRANTED,
    OD2_MAINTENANCE_DENIED,
    OD2_MAINTENANCE_REVOKED,
} od2_maintenance_phase_t;

typedef struct od2_maintenance_view {
    uint32_t                 token;
    od2_maintenance_phase_t  phase;
    od2_maintenance_phase_t  last_outcome; /**< 最近一次授予、拒绝或撤销；释放不清除。 */
    od2_maintenance_reason_t reason;       /**< 对应 last_outcome；新请求复位。 */
} od2_maintenance_view_t;

/** @brief 后台请求独占许可，非零标记；已有事务返回零。 */
uint32_t od2_maintenance_request(void);
/** @brief 跨线程读取当前标记与阶段，返回值不借用内部内存。 */
od2_maintenance_view_t od2_maintenance_read(void);
/** @brief 仅 Control 在已关闭软件运动入口后裁决请求。NONE 表示授权；过期标记不生效。 */
bool od2_maintenance_decide_reason(uint32_t token, od2_maintenance_reason_t reason);
/** @brief 旧调用方布尔裁决；无具体拒绝原因时使用 UNSPECIFIED。 */
bool od2_maintenance_decide(uint32_t token, bool allow);
/** @brief 仅 Control 作废许可；直到唯一后台 owner 释放前继续屏蔽普通运动。 */
void od2_maintenance_revoke_reason(uint32_t token, od2_maintenance_reason_t reason);
/** @brief 旧调用方撤销许可，原因未指定。 */
void od2_maintenance_revoke(uint32_t token);
/** @brief 后台在 SDK 操作结束或失败后释放本代许可。 */
void od2_maintenance_release(uint32_t token);
/** @brief 仅相同标记的已授权阶段可继续进入 SDK。 */
bool od2_maintenance_granted(uint32_t token);
