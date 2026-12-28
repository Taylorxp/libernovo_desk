/** @file command_traits.c @brief 统一维护 Core 命令归属和命令生命周期。 */
#include "command_traits.h"
#include <stddef.h>

/* 非运动型取消、队列急停配额由各自契约决定，本表仅描述 Core 业务责任。 */
static const command_traits_t traits_[] = {
    [APP_CMD_NONE]                              = { .owner = APP_OWNER_UNSUPPORTED },
    [APP_CMD_DESK_UP]                           = { .owner     = APP_OWNER_DESK,
                                                   .operation = APP_OPERATION_DESK,
                                                   .flags     = APP_TRAIT_DESK_MOTION | APP_TRAIT_DESK_READY | APP_TRAIT_MANUAL_TAKEOVER },
    [APP_CMD_DESK_DOWN]                         = { .owner     = APP_OWNER_DESK,
                                                   .operation = APP_OPERATION_DESK,
                                                   .flags     = APP_TRAIT_DESK_MOTION | APP_TRAIT_DESK_READY | APP_TRAIT_MANUAL_TAKEOVER },
    [APP_CMD_DESK_STOP]                         = { .owner     = APP_OWNER_DESK,
                                                   .operation = APP_OPERATION_DESK,
                                                   .flags     = APP_TRAIT_MANUAL_TAKEOVER },
    [APP_CMD_DESK_EMERGENCY_STOP]               = { .owner     = APP_OWNER_DESK,
                                                   .operation = APP_OPERATION_DESK,
                                                   .flags     = APP_TRAIT_MANUAL_TAKEOVER | APP_TRAIT_CANCEL_FOLLOW },
    [APP_CMD_DESK_HEIGHT]                       = { .owner     = APP_OWNER_DESK,
                                                   .operation = APP_OPERATION_DESK,
                                                   .flags     = APP_TRAIT_DESK_MOTION | APP_TRAIT_DESK_READY | APP_TRAIT_MANUAL_TAKEOVER },
    [APP_CMD_DESK_MEMORY_RUN]                   = { .owner     = APP_OWNER_DESK,
                                                   .operation = APP_OPERATION_DESK,
                                                   .flags = APP_TRAIT_DESK_MOTION | APP_TRAIT_DESK_READY | APP_TRAIT_MANUAL_TAKEOVER },
    [APP_CMD_DESK_MEMORY_SAVE]                  = { .owner = APP_OWNER_DESK },
    [APP_CMD_DESK_SPEED_LIMIT]                  = { .owner        = APP_OWNER_DESK,
                                                   .scalar       = APP_SCALAR_DESK_LIMIT,
                                                   .changed_mask = APP_STATE_CHANGE_DESK_SPEED_LIMIT },
    [APP_CMD_DESK_RUN_SPEED]                    = { .owner        = APP_OWNER_DESK,
                                                   .scalar       = APP_SCALAR_DESK_SPEED,
                                                   .changed_mask = APP_STATE_CHANGE_DESK_RUN_SPEED },
    [APP_CMD_DESK_OBSTACLE_RETRACT]             = { .owner = APP_OWNER_DESK },
    [APP_CMD_DESK_GEAR_RUN]                     = { .owner     = APP_OWNER_GEAR,
                                                   .operation = APP_OPERATION_GEAR,
                                                   .flags     = APP_TRAIT_DESK_READY },
    [APP_CMD_DESK_GEAR_SAVE]                    = { .owner        = APP_OWNER_GEAR,
                                                   .flags        = APP_TRAIT_PREWRITE,
                                                   .changed_mask = APP_STATE_CHANGE_GEAR_SETTINGS },
    [APP_CMD_DESK_GEAR_CANCEL]                  = { .owner = APP_OWNER_GEAR },
    [APP_CMD_KEYBOARD_POSITION]                 = { .owner     = APP_OWNER_TRAY,
                                                   .operation = APP_OPERATION_TRAY,
                                                   .flags =
                                                        APP_TRAIT_DESK_READY | APP_TRAIT_MANUAL_TAKEOVER | APP_TRAIT_CANCEL_FOLLOW },
    [APP_CMD_KEYBOARD_SPEED]                    = { .owner        = APP_OWNER_TRAY,
                                                   .scalar       = APP_SCALAR_TRAY_SPEED,
                                                   .changed_mask = APP_STATE_CHANGE_KEYBOARD_SPEED },
    [APP_CMD_KEYBOARD_STOP]                     = { .owner     = APP_OWNER_TRAY,
                                                   .operation = APP_OPERATION_TRAY,
                                                   .flags     = APP_TRAIT_MANUAL_TAKEOVER | APP_TRAIT_CANCEL_FOLLOW },
    [APP_CMD_KEYBOARD_EMERGENCY_STOP]           = { .owner     = APP_OWNER_TRAY,
                                                   .operation = APP_OPERATION_TRAY,
                                                   .flags     = APP_TRAIT_MANUAL_TAKEOVER | APP_TRAIT_CANCEL_FOLLOW },
    [APP_CMD_KEYBOARD_HOME]                     = { .owner     = APP_OWNER_TRAY,
                                                   .operation = APP_OPERATION_TRAY,
                                                   .flags = APP_TRAIT_DESK_READY | APP_TRAIT_MANUAL_TAKEOVER | APP_TRAIT_CANCEL_FOLLOW },
    [APP_CMD_KEYBOARD_ACCELERATION]             = { .owner        = APP_OWNER_TRAY,
                                                   .changed_mask = APP_STATE_CHANGE_KEYBOARD_ACCELERATION },
    [APP_CMD_KEYBOARD_SPEED_LOOP_STALL_CURRENT] = { .owner        = APP_OWNER_TRAY,
                                                   .changed_mask = APP_STATE_CHANGE_KEYBOARD_STALL_CURRENT },
    [APP_CMD_KEYBOARD_CLEAR_FAULT]              = { .owner = APP_OWNER_TRAY },
    [APP_CMD_FOLLOW_SET]                        = { .owner        = APP_OWNER_FOLLOW,
                                                   .operation    = APP_OPERATION_FOLLOW,
                                                   .changed_mask = APP_STATE_CHANGE_FOLLOW_ENABLED },
    [APP_CMD_FOLLOW_SAFE_DISTANCE]              = { .owner        = APP_OWNER_FOLLOW,
                                                   .scalar       = APP_SCALAR_FOLLOW_DISTANCE,
                                                   .changed_mask = APP_STATE_CHANGE_FOLLOW_SAFE_DISTANCE },
    [APP_CMD_FOLLOW_HEIGHT_DELTA]               = { .owner        = APP_OWNER_FOLLOW,
                                                   .scalar       = APP_SCALAR_FOLLOW_DELTA,
                                                   .changed_mask = APP_STATE_CHANGE_FOLLOW_HEIGHT_DELTA },
    [APP_CMD_STATE_QUERY]                       = { .owner = APP_OWNER_UNSUPPORTED }, /* 接入层直接查询观察值。 */
    [APP_CMD_MESH_RESET]                        = { .owner = APP_OWNER_UNSUPPORTED }, /* Mesh 维护入口不进入 Core。 */
    [APP_CMD_KEYBOARD_STALL_LEVEL]              = { .owner        = APP_OWNER_TRAY,
                                                   .changed_mask = APP_STATE_CHANGE_KEYBOARD_STALL_CURRENT },
    [APP_CMD_PRESSURE_LEVEL]                    = { .owner = APP_OWNER_PRESSURE, .flags = APP_TRAIT_PREWRITE },
    [APP_CMD_PRESSURE_CALIBRATE_A]              = { .owner = APP_OWNER_PRESSURE },
    [APP_CMD_PRESSURE_CALIBRATE_B]              = { .owner = APP_OWNER_PRESSURE },
};

const command_traits_t *command_traits(app_command_type_t type)
{
    if ((unsigned)type >= sizeof(traits_) / sizeof(traits_[0]))
        return &traits_[APP_CMD_NONE];

    return &traits_[type];
}
