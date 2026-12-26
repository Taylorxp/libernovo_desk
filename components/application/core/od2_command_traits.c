/** @file od2_command_traits.c @brief 统一维护 Core 命令归属和命令生命周期。 */
#include "od2_command_traits.h"
#include <stddef.h>

/* 非运动型取消、队列急停配额由各自契约决定，本表仅描述 Core 业务责任。 */
static const od2_command_traits_t traits_[] = {
    [OD2_CMD_NONE]                              = { .owner = OD2_OWNER_UNSUPPORTED },
    [OD2_CMD_DESK_UP]                           = { .owner     = OD2_OWNER_DESK,
                                                   .operation = OD2_OPERATION_DESK,
                                                   .flags     = OD2_TRAIT_DESK_MOTION | OD2_TRAIT_DESK_READY | OD2_TRAIT_MANUAL_TAKEOVER },
    [OD2_CMD_DESK_DOWN]                         = { .owner     = OD2_OWNER_DESK,
                                                   .operation = OD2_OPERATION_DESK,
                                                   .flags     = OD2_TRAIT_DESK_MOTION | OD2_TRAIT_DESK_READY | OD2_TRAIT_MANUAL_TAKEOVER },
    [OD2_CMD_DESK_STOP]                         = { .owner     = OD2_OWNER_DESK,
                                                   .operation = OD2_OPERATION_DESK,
                                                   .flags     = OD2_TRAIT_MANUAL_TAKEOVER },
    [OD2_CMD_DESK_EMERGENCY_STOP]               = { .owner     = OD2_OWNER_DESK,
                                                   .operation = OD2_OPERATION_DESK,
                                                   .flags     = OD2_TRAIT_MANUAL_TAKEOVER | OD2_TRAIT_CANCEL_FOLLOW },
    [OD2_CMD_DESK_HEIGHT]                       = { .owner     = OD2_OWNER_DESK,
                                                   .operation = OD2_OPERATION_DESK,
                                                   .flags     = OD2_TRAIT_DESK_MOTION | OD2_TRAIT_DESK_READY | OD2_TRAIT_MANUAL_TAKEOVER },
    [OD2_CMD_DESK_MEMORY_RUN]                   = { .owner     = OD2_OWNER_DESK,
                                                   .operation = OD2_OPERATION_DESK,
                                                   .flags = OD2_TRAIT_DESK_MOTION | OD2_TRAIT_DESK_READY | OD2_TRAIT_MANUAL_TAKEOVER },
    [OD2_CMD_DESK_MEMORY_SAVE]                  = { .owner = OD2_OWNER_DESK },
    [OD2_CMD_DESK_SPEED_LIMIT]                  = { .owner        = OD2_OWNER_DESK,
                                                   .scalar       = OD2_SCALAR_DESK_LIMIT,
                                                   .changed_mask = OD2_STATE_CHANGE_DESK_SPEED_LIMIT },
    [OD2_CMD_DESK_RUN_SPEED]                    = { .owner        = OD2_OWNER_DESK,
                                                   .scalar       = OD2_SCALAR_DESK_SPEED,
                                                   .changed_mask = OD2_STATE_CHANGE_DESK_RUN_SPEED },
    [OD2_CMD_DESK_OBSTACLE_RETRACT]             = { .owner = OD2_OWNER_DESK },
    [OD2_CMD_DESK_GEAR_RUN]                     = { .owner     = OD2_OWNER_GEAR,
                                                   .operation = OD2_OPERATION_GEAR,
                                                   .flags     = OD2_TRAIT_DESK_READY },
    [OD2_CMD_DESK_GEAR_SAVE]                    = { .owner        = OD2_OWNER_GEAR,
                                                   .flags        = OD2_TRAIT_PREWRITE,
                                                   .changed_mask = OD2_STATE_CHANGE_GEAR_SETTINGS },
    [OD2_CMD_DESK_GEAR_CANCEL]                  = { .owner = OD2_OWNER_GEAR },
    [OD2_CMD_KEYBOARD_POSITION]                 = { .owner     = OD2_OWNER_TRAY,
                                                   .operation = OD2_OPERATION_TRAY,
                                                   .flags =
                                                        OD2_TRAIT_DESK_READY | OD2_TRAIT_MANUAL_TAKEOVER | OD2_TRAIT_CANCEL_FOLLOW },
    [OD2_CMD_KEYBOARD_SPEED]                    = { .owner        = OD2_OWNER_TRAY,
                                                   .scalar       = OD2_SCALAR_TRAY_SPEED,
                                                   .changed_mask = OD2_STATE_CHANGE_KEYBOARD_SPEED },
    [OD2_CMD_KEYBOARD_STOP]                     = { .owner     = OD2_OWNER_TRAY,
                                                   .operation = OD2_OPERATION_TRAY,
                                                   .flags     = OD2_TRAIT_MANUAL_TAKEOVER | OD2_TRAIT_CANCEL_FOLLOW },
    [OD2_CMD_KEYBOARD_EMERGENCY_STOP]           = { .owner     = OD2_OWNER_TRAY,
                                                   .operation = OD2_OPERATION_TRAY,
                                                   .flags     = OD2_TRAIT_MANUAL_TAKEOVER | OD2_TRAIT_CANCEL_FOLLOW },
    [OD2_CMD_KEYBOARD_HOME]                     = { .owner     = OD2_OWNER_TRAY,
                                                   .operation = OD2_OPERATION_TRAY,
                                                   .flags = OD2_TRAIT_DESK_READY | OD2_TRAIT_MANUAL_TAKEOVER | OD2_TRAIT_CANCEL_FOLLOW },
    [OD2_CMD_KEYBOARD_ACCELERATION]             = { .owner        = OD2_OWNER_TRAY,
                                                   .changed_mask = OD2_STATE_CHANGE_KEYBOARD_ACCELERATION },
    [OD2_CMD_KEYBOARD_SPEED_LOOP_STALL_CURRENT] = { .owner        = OD2_OWNER_TRAY,
                                                   .changed_mask = OD2_STATE_CHANGE_KEYBOARD_STALL_CURRENT },
    [OD2_CMD_KEYBOARD_CLEAR_FAULT]              = { .owner = OD2_OWNER_TRAY },
    [OD2_CMD_FOLLOW_SET]                        = { .owner        = OD2_OWNER_FOLLOW,
                                                   .operation    = OD2_OPERATION_FOLLOW,
                                                   .changed_mask = OD2_STATE_CHANGE_FOLLOW_ENABLED },
    [OD2_CMD_FOLLOW_SAFE_DISTANCE]              = { .owner        = OD2_OWNER_FOLLOW,
                                                   .scalar       = OD2_SCALAR_FOLLOW_DISTANCE,
                                                   .changed_mask = OD2_STATE_CHANGE_FOLLOW_SAFE_DISTANCE },
    [OD2_CMD_FOLLOW_HEIGHT_DELTA]               = { .owner        = OD2_OWNER_FOLLOW,
                                                   .scalar       = OD2_SCALAR_FOLLOW_DELTA,
                                                   .changed_mask = OD2_STATE_CHANGE_FOLLOW_HEIGHT_DELTA },
    [OD2_CMD_STATE_QUERY]                       = { .owner = OD2_OWNER_UNSUPPORTED }, /* 接入层直接查询观察值。 */
    [OD2_CMD_MESH_RESET]                        = { .owner = OD2_OWNER_UNSUPPORTED }, /* Mesh 维护入口不进入 Core。 */
    [OD2_CMD_KEYBOARD_STALL_LEVEL]              = { .owner        = OD2_OWNER_TRAY,
                                                   .changed_mask = OD2_STATE_CHANGE_KEYBOARD_STALL_CURRENT },
    [OD2_CMD_PRESSURE_LEVEL]                    = { .owner = OD2_OWNER_PRESSURE, .flags = OD2_TRAIT_PREWRITE },
    [OD2_CMD_PRESSURE_CALIBRATE_A]              = { .owner = OD2_OWNER_PRESSURE },
    [OD2_CMD_PRESSURE_CALIBRATE_B]              = { .owner = OD2_OWNER_PRESSURE },
};

const od2_command_traits_t *od2_command_traits(od2_command_type_t type)
{
    if ((unsigned)type >= sizeof(traits_) / sizeof(traits_[0]))
        return &traits_[OD2_CMD_NONE];

    return &traits_[type];
}
