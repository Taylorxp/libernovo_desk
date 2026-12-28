/**
 * @file app_stored.h
 * @brief 声明应用参数持久化接口。
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "app_product_limits.h"
#include "app_status.h"
#include "config_store.h"

/** 应用配置域的修改位。 */
typedef enum app_stored_setting {
    APP_APP_SETTING_KEYBOARD_SPEED = 0,
    APP_APP_SETTING_FOLLOW_SAFE_DISTANCE,
    APP_APP_SETTING_FOLLOW_HEIGHT_DELTA,
    APP_APP_SETTING_DESK_SPEED_LIMIT,
    APP_APP_SETTING_DESK_RUN_SPEED,
    APP_APP_SETTING_GEAR_TABLE,
} app_stored_setting_t;

_Static_assert(
    APP_APP_SETTING_GEAR_TABLE < APP_CONFIG_STORE_MASK_BITS, "application setting exceeds config mask width");

typedef struct app_stored {
    /* 触发随动的桌高变化阈值，单位毫米。 */
    uint16_t                keyboard_follow_height_delta_mm;
    uint16_t                gear_height_mm[APP_GEAR_COUNT];
    uint16_t                gear_keyboard_tenth_mm[APP_GEAR_COUNT];
    uint16_t                keyboard_speed_rpm;               /**< 小桌板跟随、行程和回零共用速度，单位 rpm。 */
    uint8_t                 keyboard_follow_safe_distance_mm; /**< 随动最终保持的安全距离，单位 mm。 */
    uint8_t                 desk_speed_limit;                 /**< 桌面速度上限 Type 原始值。 */
    uint8_t                 desk_run_speed;                   /**< 桌面运行速度 Type 原始值。 */
    bool                    desk_speed_limit_valid;           /**< 是否存在已保存的桌面速度上限。 */
    bool                    desk_run_speed_valid;             /**< 是否存在已保存的桌面运行速度。 */
    config_store_metadata_t metadata;                         /**< 应用配置版本和用户修改位。 */
} app_stored_t;

app_status_t app_stored_load(app_stored_t *stored);
app_status_t
app_stored_save_gears(const uint16_t heights_mm[APP_GEAR_COUNT], const float keyboard_positions_mm[APP_GEAR_COUNT]);
app_status_t app_stored_save_speed(uint16_t speed_rpm);
app_status_t app_stored_save_follow_safe_distance(uint8_t distance_mm);
/** @brief 保存随动触发高度差，单位毫米。 */
app_status_t app_stored_save_follow_height_delta(uint16_t height_delta_mm);
app_status_t app_stored_save_desk_speed_limit(uint8_t speed_type);
app_status_t app_stored_save_desk_run_speed(uint8_t speed_type);
