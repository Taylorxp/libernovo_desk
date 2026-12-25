/**
 * @file od2_app_stored.c
 * @brief 使用固定大小 NVS blob 保存四档双轴位置。
 */
#include "od2_app_stored.h"

#include <math.h>
#include <string.h>

#include "nvs.h"

enum {
    APP_STORED_MAGIC                         = 0x4F443250U,
    APP_STORED_VERSION                       = 1U,
    APP_STORED_SETTINGS_VERSION              = 1U,
    APP_STORED_LEGACY_FOLLOW_SAFE_DEFAULT_MM = 20U,
};

typedef struct stored_gears {
    uint32_t magic;
    uint16_t version;
    uint16_t heights_mm[OD2_GEAR_COUNT];
    uint16_t keyboard_tenth_mm[OD2_GEAR_COUNT];
    uint16_t keyboard_speed_rpm;
    uint16_t reserved;
} stored_gears_t;

/* 返回出厂默认双轴档位。 */
static void set_defaults(od2_app_stored_t *app_stored)
{
    const uint16_t heights[OD2_GEAR_COUNT]   = { 650U, 1030U, 770U, 800U };
    const uint16_t keyboards[OD2_GEAR_COUNT] = { 0U, 800U, 1600U, 2250U };
    memcpy(app_stored->gear_height_mm, heights, sizeof(heights));
    memcpy(app_stored->gear_keyboard_tenth_mm, keyboards, sizeof(keyboards));
    app_stored->keyboard_speed_rpm               = OD2_KEYBOARD_DEFAULT_SPEED_RPM;
    app_stored->keyboard_follow_safe_distance_mm = OD2_KEYBOARD_FOLLOW_SAFE_DISTANCE_DEFAULT_MM;
    app_stored->keyboard_follow_height_delta_mm  = OD2_KEYBOARD_FOLLOW_HEIGHT_DELTA_DEFAULT_MM;
    app_stored->desk_speed_limit                 = 0U;
    app_stored->desk_run_speed                   = 0U;
    app_stored->desk_speed_limit_valid           = false;
    app_stored->desk_run_speed_valid             = false;
    od2_config_store_reset(&app_stored->metadata, APP_STORED_SETTINGS_VERSION);
}

/* 判断应用参数是否被用户显式修改。 */
static bool setting_is_modified(const od2_config_store_metadata_t *metadata, od2_app_stored_setting_t setting)
{
    return od2_config_store_is_modified(metadata, (uint16_t)setting);
}

/* 保存单个应用参数的修改位。 */
static esp_err_t mark_setting_modified(od2_app_stored_setting_t setting)
{
    od2_config_store_metadata_t metadata = { 0 };
    esp_err_t                   error    = od2_config_store_load("od2_prefs", &metadata);
    if (error != ESP_OK) {
        od2_config_store_reset(&metadata, APP_STORED_SETTINGS_VERSION);
    }
    od2_config_store_set_modified(&metadata, (uint16_t)setting, true);
    return od2_config_store_save("od2_prefs", &metadata);
}

esp_err_t od2_app_stored_load(od2_app_stored_t *app_stored)
{
    if (app_stored == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    set_defaults(app_stored);
    nvs_handle_t                handle       = 0;
    od2_config_store_metadata_t metadata     = { 0 };
    const bool                  has_metadata = od2_config_store_load("od2_prefs", &metadata) == ESP_OK;
    if (!has_metadata) {
        od2_config_store_reset(&metadata, APP_STORED_SETTINGS_VERSION);
    }
    const bool      namespace_found = nvs_open("od2_prefs", NVS_READONLY, &handle) == ESP_OK;
    stored_gears_t  blob            = { 0 };
    size_t          length          = sizeof(blob);
    const esp_err_t gear_error = namespace_found ? nvs_get_blob(handle, "gears", &blob, &length) : ESP_ERR_NOT_FOUND;
    const bool      has_gears  = gear_error == ESP_OK && length == sizeof(blob) && blob.magic == APP_STORED_MAGIC &&
                           blob.version == APP_STORED_VERSION;
    uint16_t   saved_speed     = 0U;
    const bool has_saved_speed = namespace_found && nvs_get_u16(handle, "tray_speed", &saved_speed) == ESP_OK &&
                                 saved_speed >= 1U && saved_speed <= OD2_KEYBOARD_MAX_SPEED_RPM;
    uint8_t    follow_safe_distance  = 0U;
    const bool has_saved_follow_safe = namespace_found &&
                                       nvs_get_u8(handle, "follow_safe", &follow_safe_distance) == ESP_OK &&
                                       follow_safe_distance >= OD2_KEYBOARD_FOLLOW_SAFE_DISTANCE_MIN_MM &&
                                       follow_safe_distance <= OD2_KEYBOARD_FOLLOW_SAFE_DISTANCE_MAX_MM;
    uint16_t   follow_height_delta    = 0U;
    const bool has_saved_follow_delta = namespace_found &&
                                        nvs_get_u16(handle, "follow_delta", &follow_height_delta) == ESP_OK &&
                                        follow_height_delta >= OD2_KEYBOARD_FOLLOW_HEIGHT_DELTA_MIN_MM &&
                                        follow_height_delta <= OD2_KEYBOARD_FOLLOW_HEIGHT_DELTA_MAX_MM;
    uint8_t       desk_speed             = 0U;
    const bool    has_desk_speed_limit   = namespace_found && nvs_get_u8(handle, "desk_lim_spd", &desk_speed) == ESP_OK;
    const uint8_t saved_desk_speed_limit = desk_speed;
    desk_speed                           = 0U;
    const bool    has_desk_run_speed     = namespace_found && nvs_get_u8(handle, "desk_run_spd", &desk_speed) == ESP_OK;
    const uint8_t saved_desk_run_speed   = desk_speed;
    if (handle != 0U) {
        nvs_close(handle);
    }

    if (has_metadata) {
        if (setting_is_modified(&metadata, OD2_APP_SETTING_GEAR_TABLE) && has_gears) {
            memcpy(app_stored->gear_height_mm, blob.heights_mm, sizeof(blob.heights_mm));
            memcpy(app_stored->gear_keyboard_tenth_mm, blob.keyboard_tenth_mm, sizeof(blob.keyboard_tenth_mm));
        }
        if (setting_is_modified(&metadata, OD2_APP_SETTING_KEYBOARD_SPEED)) {
            if (has_saved_speed) {
                app_stored->keyboard_speed_rpm = saved_speed;
            } else if (
                has_gears && blob.keyboard_speed_rpm >= 1U && blob.keyboard_speed_rpm <= OD2_KEYBOARD_MAX_SPEED_RPM) {
                app_stored->keyboard_speed_rpm = blob.keyboard_speed_rpm;
            }
        }
        if (setting_is_modified(&metadata, OD2_APP_SETTING_FOLLOW_SAFE_DISTANCE) && has_saved_follow_safe) {
            app_stored->keyboard_follow_safe_distance_mm = follow_safe_distance;
        }
        if (setting_is_modified(&metadata, OD2_APP_SETTING_FOLLOW_HEIGHT_DELTA) && has_saved_follow_delta) {
            app_stored->keyboard_follow_height_delta_mm = follow_height_delta;
        }
        if (setting_is_modified(&metadata, OD2_APP_SETTING_DESK_SPEED_LIMIT) && has_desk_speed_limit) {
            app_stored->desk_speed_limit       = saved_desk_speed_limit;
            app_stored->desk_speed_limit_valid = true;
        }
        if (setting_is_modified(&metadata, OD2_APP_SETTING_DESK_RUN_SPEED) && has_desk_run_speed) {
            app_stored->desk_run_speed       = saved_desk_run_speed;
            app_stored->desk_run_speed_valid = true;
        }
    } else {
        if (has_gears) {
            memcpy(app_stored->gear_height_mm, blob.heights_mm, sizeof(blob.heights_mm));
            memcpy(app_stored->gear_keyboard_tenth_mm, blob.keyboard_tenth_mm, sizeof(blob.keyboard_tenth_mm));
            od2_config_store_set_modified(&metadata, (uint16_t)OD2_APP_SETTING_GEAR_TABLE, true);
        }
        if (has_saved_speed) {
            app_stored->keyboard_speed_rpm = saved_speed;
            od2_config_store_set_modified(&metadata, (uint16_t)OD2_APP_SETTING_KEYBOARD_SPEED, true);
        } else if (
            has_gears && blob.keyboard_speed_rpm >= 1U && blob.keyboard_speed_rpm <= OD2_KEYBOARD_MAX_SPEED_RPM) {
            app_stored->keyboard_speed_rpm = blob.keyboard_speed_rpm;
            od2_config_store_set_modified(&metadata, (uint16_t)OD2_APP_SETTING_KEYBOARD_SPEED, true);
        }
        if (has_saved_follow_safe) {
            if (follow_safe_distance == APP_STORED_LEGACY_FOLLOW_SAFE_DEFAULT_MM) {
                app_stored->keyboard_follow_safe_distance_mm = OD2_KEYBOARD_FOLLOW_SAFE_DISTANCE_DEFAULT_MM;
            } else {
                app_stored->keyboard_follow_safe_distance_mm = follow_safe_distance;
                od2_config_store_set_modified(&metadata, (uint16_t)OD2_APP_SETTING_FOLLOW_SAFE_DISTANCE, true);
            }
        }
        if (has_saved_follow_delta) {
            app_stored->keyboard_follow_height_delta_mm = follow_height_delta;
            od2_config_store_set_modified(&metadata, (uint16_t)OD2_APP_SETTING_FOLLOW_HEIGHT_DELTA, true);
        }
        if (has_desk_speed_limit) {
            app_stored->desk_speed_limit       = saved_desk_speed_limit;
            app_stored->desk_speed_limit_valid = true;
            od2_config_store_set_modified(&metadata, (uint16_t)OD2_APP_SETTING_DESK_SPEED_LIMIT, true);
        }
        if (has_desk_run_speed) {
            app_stored->desk_run_speed       = saved_desk_run_speed;
            app_stored->desk_run_speed_valid = true;
            od2_config_store_set_modified(&metadata, (uint16_t)OD2_APP_SETTING_DESK_RUN_SPEED, true);
        }
    }
    app_stored->metadata = metadata;
    if (!has_metadata) {
        (void)od2_config_store_save("od2_prefs", &metadata);
    }
    if (app_stored->keyboard_speed_rpm < 1U || app_stored->keyboard_speed_rpm > OD2_KEYBOARD_MAX_SPEED_RPM) {
        app_stored->keyboard_speed_rpm = OD2_KEYBOARD_DEFAULT_SPEED_RPM;
    }
    return (has_gears || namespace_found) ? ESP_OK : ESP_ERR_NOT_FOUND;
}

esp_err_t
od2_app_stored_save_gears(const uint16_t heights_mm[OD2_GEAR_COUNT], const float keyboard_positions_mm[OD2_GEAR_COUNT])
{
    if (heights_mm == NULL || keyboard_positions_mm == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    stored_gears_t stored = {
        .magic              = APP_STORED_MAGIC,
        .version            = APP_STORED_VERSION,
        .keyboard_speed_rpm = OD2_KEYBOARD_DEFAULT_SPEED_RPM,
    };
    for (size_t index = 0U; index < OD2_GEAR_COUNT; ++index) {
        if (heights_mm[index] < 630U || heights_mm[index] > 1221U || !isfinite(keyboard_positions_mm[index]) ||
            keyboard_positions_mm[index] < 0.0F || keyboard_positions_mm[index] > 225.0F) {
            return ESP_ERR_INVALID_ARG;
        }
        stored.heights_mm[index]        = heights_mm[index];
        stored.keyboard_tenth_mm[index] = (uint16_t)lroundf(keyboard_positions_mm[index] * 10.0F);
    }
    nvs_handle_t handle = 0;
    esp_err_t    error  = nvs_open("od2_prefs", NVS_READWRITE, &handle);
    if (error == ESP_OK) {
        error = nvs_set_blob(handle, "gears", &stored, sizeof(stored));
    }
    if (error == ESP_OK) {
        error = nvs_commit(handle);
    }
    if (handle != 0U) {
        nvs_close(handle);
    }
    if (error == ESP_OK) {
        error = mark_setting_modified(OD2_APP_SETTING_GEAR_TABLE);
    }
    return error;
}

esp_err_t od2_app_stored_save_speed(uint16_t speed_rpm)
{
    if (speed_rpm < 1U || speed_rpm > OD2_KEYBOARD_MAX_SPEED_RPM) {
        return ESP_ERR_INVALID_ARG;
    }
    nvs_handle_t handle = 0;
    esp_err_t    error  = nvs_open("od2_prefs", NVS_READWRITE, &handle);
    if (error == ESP_OK) {
        error = nvs_set_u16(handle, "tray_speed", speed_rpm);
    }
    if (error == ESP_OK) {
        error = nvs_commit(handle);
    }
    if (handle != 0U) {
        nvs_close(handle);
    }
    if (error == ESP_OK) {
        error = mark_setting_modified(OD2_APP_SETTING_KEYBOARD_SPEED);
    }
    return error;
}

/* 保存随动最终保持的安全距离。 */
esp_err_t od2_app_stored_save_follow_safe_distance(uint8_t distance_mm)
{
    if (distance_mm < OD2_KEYBOARD_FOLLOW_SAFE_DISTANCE_MIN_MM ||
        distance_mm > OD2_KEYBOARD_FOLLOW_SAFE_DISTANCE_MAX_MM) {
        return ESP_ERR_INVALID_ARG;
    }
    nvs_handle_t handle = 0;
    esp_err_t    error  = nvs_open("od2_prefs", NVS_READWRITE, &handle);
    if (error == ESP_OK) {
        error = nvs_set_u8(handle, "follow_safe", distance_mm);
    }
    if (error == ESP_OK) {
        error = nvs_commit(handle);
    }
    if (handle != 0U) {
        nvs_close(handle);
    }
    if (error == ESP_OK) {
        error = mark_setting_modified(OD2_APP_SETTING_FOLLOW_SAFE_DISTANCE);
    }
    return error;
}

/* 保存触发随动所需的桌高变化阈值，单位毫米。 */
esp_err_t od2_app_stored_save_follow_height_delta(uint16_t height_delta_mm)
{
    if (height_delta_mm < OD2_KEYBOARD_FOLLOW_HEIGHT_DELTA_MIN_MM ||
        height_delta_mm > OD2_KEYBOARD_FOLLOW_HEIGHT_DELTA_MAX_MM) {
        return ESP_ERR_INVALID_ARG;
    }
    nvs_handle_t handle = 0;
    esp_err_t    error  = nvs_open("od2_prefs", NVS_READWRITE, &handle);
    if (error == ESP_OK) {
        error = nvs_set_u16(handle, "follow_delta", height_delta_mm);
    }
    if (error == ESP_OK) {
        error = nvs_commit(handle);
    }
    if (handle != 0U) {
        nvs_close(handle);
    }
    if (error == ESP_OK) {
        error = mark_setting_modified(OD2_APP_SETTING_FOLLOW_HEIGHT_DELTA);
    }
    return error;
}

/* 保存桌面速度上限 Type 原始值。 */
esp_err_t od2_app_stored_save_desk_speed_limit(uint8_t speed_type)
{
    nvs_handle_t handle = 0;
    esp_err_t    error  = nvs_open("od2_prefs", NVS_READWRITE, &handle);
    if (error == ESP_OK) {
        error = nvs_set_u8(handle, "desk_lim_spd", speed_type);
    }
    if (error == ESP_OK) {
        error = nvs_commit(handle);
    }
    if (handle != 0U) {
        nvs_close(handle);
    }
    if (error == ESP_OK) {
        error = mark_setting_modified(OD2_APP_SETTING_DESK_SPEED_LIMIT);
    }
    return error;
}

/* 保存桌面运行速度 Type 原始值。 */
esp_err_t od2_app_stored_save_desk_run_speed(uint8_t speed_type)
{
    nvs_handle_t handle = 0;
    esp_err_t    error  = nvs_open("od2_prefs", NVS_READWRITE, &handle);
    if (error == ESP_OK) {
        error = nvs_set_u8(handle, "desk_run_spd", speed_type);
    }
    if (error == ESP_OK) {
        error = nvs_commit(handle);
    }
    if (handle != 0U) {
        nvs_close(handle);
    }
    if (error == ESP_OK) {
        error = mark_setting_modified(OD2_APP_SETTING_DESK_RUN_SPEED);
    }
    return error;
}
