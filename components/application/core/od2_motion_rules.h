/**
 * @file od2_motion_rules.h
 * @brief 控制域共享的运动分类、到位及随动状态查询规则。
 */
#pragma once
#include "od2_follow_service.h"
#include "od2_state_model.h"
#include <math.h>
#include <stddef.h>

static inline bool keyboard_reached_target(const od2_keyboard_snapshot_t *keyboard, float target_mm)
{
    if (keyboard == NULL || keyboard->moving || keyboard->fault || !keyboard->origin_valid) {
        return false;
    }
    if (target_mm <= 0.5F) {
        /* 普通 0 mm 按位置容差完成，显式 HOME 由设备确认机械原点；两者均等待设备确认静止工作模式。 */
        return keyboard->idle_mode_verified && keyboard->position_mm >= 0.0F && keyboard->position_mm <= 2.0F;
    }
    return fabsf(keyboard->position_mm - target_mm) <= 2.0F;
}

static inline bool is_desk_motion(od2_command_type_t type)
{
    return type == OD2_CMD_DESK_UP || type == OD2_CMD_DESK_DOWN || type == OD2_CMD_DESK_HEIGHT ||
           type == OD2_CMD_DESK_MEMORY_RUN;
}

static inline bool prv_is_follow_enabled(void)
{
    od2_follow_status_t status = { 0 };
    return od2_follow_service_get_status(&status) && status.follow_enabled;
}
