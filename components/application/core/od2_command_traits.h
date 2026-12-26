/** @file od2_command_traits.h @brief Core 内部命令归属、动作生命周期及持久化策略。 */
#pragma once
#include "od2_events.h"

typedef enum od2_command_owner {
    OD2_OWNER_UNSUPPORTED,
    OD2_OWNER_DESK,
    OD2_OWNER_TRAY,
    OD2_OWNER_FOLLOW,
    OD2_OWNER_GEAR,
    OD2_OWNER_PRESSURE,
} od2_command_owner_t;

typedef enum od2_command_operation {
    OD2_OPERATION_IMMEDIATE,
    OD2_OPERATION_DESK,
    OD2_OPERATION_TRAY,
    OD2_OPERATION_GEAR,
    OD2_OPERATION_FOLLOW,
} od2_command_operation_t;

typedef enum od2_scalar_setting {
    OD2_SCALAR_NONE,
    OD2_SCALAR_TRAY_SPEED,
    OD2_SCALAR_FOLLOW_DISTANCE,
    OD2_SCALAR_FOLLOW_DELTA,
    OD2_SCALAR_DESK_LIMIT,
    OD2_SCALAR_DESK_SPEED,
    OD2_SCALAR_COUNT,
} od2_scalar_setting_t;

enum {
    OD2_TRAIT_DESK_MOTION     = 1U << 0,
    OD2_TRAIT_DESK_READY      = 1U << 1,
    OD2_TRAIT_MANUAL_TAKEOVER = 1U << 2,
    OD2_TRAIT_CANCEL_FOLLOW   = 1U << 3,
    OD2_TRAIT_PREWRITE        = 1U << 4,
};

typedef struct od2_command_traits {
    od2_command_owner_t     owner;
    od2_command_operation_t operation;
    od2_scalar_setting_t    scalar;
    uint8_t                 flags;
    uint32_t                changed_mask;
} od2_command_traits_t;

/** @brief 获取显式分类；未知类型的 owner 为 UNSUPPORTED，不依赖枚举顺序。 */
const od2_command_traits_t *od2_command_traits(od2_command_type_t type);
