/**
 * @file od2_app_stored.h
 * @brief 声明应用参数持久化接口。
 */
#ifndef OD2_APP_STORED_H
#define OD2_APP_STORED_H

#include <stdbool.h>
#include <stdint.h>

#include "od2_config_store.h"
#include "od2_contracts.h"
#include "od2_status.h"

/** 应用配置域的修改位。 */
typedef enum od2_app_stored_setting {
    OD2_APP_SETTING_KEYBOARD_SPEED = 0,
    OD2_APP_SETTING_FOLLOW_SAFE_DISTANCE,
    OD2_APP_SETTING_FOLLOW_HEIGHT_DELTA,
    OD2_APP_SETTING_DESK_SPEED_LIMIT,
    OD2_APP_SETTING_DESK_RUN_SPEED,
    OD2_APP_SETTING_GEAR_TABLE,
} od2_app_stored_setting_t;

_Static_assert(
    OD2_APP_SETTING_GEAR_TABLE < OD2_CONFIG_STORE_MASK_BITS, "application setting exceeds config mask width");

typedef struct od2_app_stored {
    /* 触发随动的桌高变化阈值，单位毫米。 */
    uint16_t                    keyboard_follow_height_delta_mm;
    uint16_t                    gear_height_mm[OD2_GEAR_COUNT];
    uint16_t                    gear_keyboard_tenth_mm[OD2_GEAR_COUNT];
    uint16_t                    keyboard_speed_rpm;               /**< 小桌板跟随、行程和回零共用速度，单位 rpm。 */
    uint8_t                     keyboard_follow_safe_distance_mm; /**< 随动最终保持的安全距离，单位 mm。 */
    uint8_t                     desk_speed_limit;                 /**< 桌面速度上限 Type 原始值。 */
    uint8_t                     desk_run_speed;                   /**< 桌面运行速度 Type 原始值。 */
    bool                        desk_speed_limit_valid;           /**< 是否存在已保存的桌面速度上限。 */
    bool                        desk_run_speed_valid;             /**< 是否存在已保存的桌面运行速度。 */
    od2_config_store_metadata_t metadata;                         /**< 应用配置版本和用户修改位。 */
} od2_app_stored_t;

od2_status_t od2_app_stored_load(od2_app_stored_t *stored);
od2_status_t
od2_app_stored_save_gears(const uint16_t heights_mm[OD2_GEAR_COUNT], const float keyboard_positions_mm[OD2_GEAR_COUNT]);
od2_status_t od2_app_stored_save_speed(uint16_t speed_rpm);
od2_status_t od2_app_stored_save_follow_safe_distance(uint8_t distance_mm);
/** @brief 保存随动触发高度差，单位毫米。 */
od2_status_t od2_app_stored_save_follow_height_delta(uint16_t height_delta_mm);
od2_status_t od2_app_stored_save_desk_speed_limit(uint8_t speed_type);
od2_status_t od2_app_stored_save_desk_run_speed(uint8_t speed_type);

#endif /* !OD2_APP_STORED_H */
