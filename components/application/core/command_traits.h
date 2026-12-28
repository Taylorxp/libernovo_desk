/** @file command_traits.h @brief Core 内部命令归属、动作生命周期及持久化策略。 */
#pragma once
#include "app_events.h"

typedef enum app_command_owner {
    APP_OWNER_UNSUPPORTED,
    APP_OWNER_DESK,
    APP_OWNER_TRAY,
    APP_OWNER_FOLLOW,
    APP_OWNER_GEAR,
    APP_OWNER_PRESSURE,
} app_command_owner_t;

typedef enum app_command_operation {
    APP_OPERATION_IMMEDIATE,
    APP_OPERATION_DESK,
    APP_OPERATION_TRAY,
    APP_OPERATION_GEAR,
    APP_OPERATION_FOLLOW,
} app_command_operation_t;

typedef enum app_scalar_setting {
    APP_SCALAR_NONE,
    APP_SCALAR_TRAY_SPEED,
    APP_SCALAR_FOLLOW_DISTANCE,
    APP_SCALAR_FOLLOW_DELTA,
    APP_SCALAR_DESK_LIMIT,
    APP_SCALAR_DESK_SPEED,
    APP_SCALAR_COUNT,
} app_scalar_setting_t;

enum {
    APP_TRAIT_DESK_MOTION     = 1U << 0,
    APP_TRAIT_DESK_READY      = 1U << 1,
    APP_TRAIT_MANUAL_TAKEOVER = 1U << 2,
    APP_TRAIT_CANCEL_FOLLOW   = 1U << 3,
    APP_TRAIT_PREWRITE        = 1U << 4,
};

typedef struct command_traits {
    app_command_owner_t     owner;
    app_command_operation_t operation;
    app_scalar_setting_t    scalar;
    uint8_t                 flags;
    uint32_t                changed_mask;
} command_traits_t;

/** @brief 获取显式分类；未知类型的 owner 为 UNSUPPORTED，不依赖枚举顺序。 */
const command_traits_t *command_traits(app_command_type_t type);
