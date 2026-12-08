/**
 * @file od2_m0603_config.c
 * @brief 使用固定长度 NVS blob 保存 M0603 电机整张参数表。
 */
#include "od2_m0603_config.h"

#include <stddef.h>
#include <string.h>

#include "nvs.h"

enum {
    M0603_CONFIG_MAGIC = 0x4D303643U,
    M0603_CONFIG_VERSION = 1U,
};

typedef struct m0603_stored_config {
    uint32_t          magic;
    uint16_t          version;
    uint16_t          size;
    uint32_t          checksum;
    od2_m0603_config_t config;
} m0603_stored_config_t;

/* 计算参数表校验值，避免读取损坏或旧布局数据。 */
static uint32_t config_checksum(const od2_m0603_config_t *config)
{
    const uint8_t *data = (const uint8_t *)config;
    uint32_t hash = 2166136261U;
    for (size_t index = 0U; index < sizeof(*config); ++index) {
        hash ^= data[index];
        hash *= 16777619U;
    }
    return hash;
}

void od2_m0603_config_set_defaults(od2_m0603_config_t *config)
{
    if (config == NULL) {
        return;
    }
    const uint32_t speed_p[OD2_M0603_SPEED_PI_SEGMENTS] = {
        15360U, 15360U, 15360U, 41142U, 34285U, 6000U, 3964U, 7928U,
    };
    const uint16_t speed_i[OD2_M0603_SPEED_PI_SEGMENTS] = {
        16U, 32U, 32U, 8U, 8U, 8U, 8U, 8U,
    };
    memset(config, 0, sizeof(*config));
    config->assist_current_raw          = 800U;
    config->assist_start_ticks          = 40U;
    config->assist_stop_ticks           = 15U;
    config->assist_stop_hold_ms         = 300U;
    config->limit_release_current_raw   = -800;
    config->limit_release_max_ms        = 120U;
    config->limit_release_retry_ms      = 500U;
    config->limit_release_max_attempts  = 3U;
    config->acceleration_ms_per_rpm     = 6U;
    config->stall_clear_current_ma      = 500U;
    config->stall_clear_hold_ms         = 350U;
    config->outward_stall_current_ma    = 3000U;
    config->outward_stall_confirm_ms    = 500U;
    config->outward_stall_position_um   = 500U;
    memcpy(config->speed_p_num, speed_p, sizeof(speed_p));
    memcpy(config->speed_i_num, speed_i, sizeof(speed_i));
}

bool od2_m0603_config_validate(const od2_m0603_config_t *config)
{
    if (config == NULL) {
        return false;
    }
    return config->assist_current_raw >= 1U && config->assist_current_raw <= 3000U &&
           config->assist_start_ticks >= 1U && config->assist_start_ticks <= 16384U &&
           config->assist_stop_ticks >= 1U && config->assist_stop_ticks < config->assist_start_ticks &&
           config->assist_stop_hold_ms <= 5000U &&
           config->limit_release_current_raw >= -3000 && config->limit_release_current_raw <= 3000 &&
           config->limit_release_current_raw != 0 &&
           config->limit_release_max_ms >= 1U && config->limit_release_max_ms <= 2000U &&
           config->limit_release_retry_ms <= 5000U &&
           config->limit_release_max_attempts >= 1U && config->limit_release_max_attempts <= 10U &&
           config->stall_clear_current_ma <= 5000U && config->stall_clear_hold_ms <= 10000U &&
           config->outward_stall_current_ma >= 1U && config->outward_stall_current_ma <= 10000U &&
           config->outward_stall_confirm_ms <= 10000U &&
           config->outward_stall_position_um <= 10000U;
}

esp_err_t od2_m0603_config_load(od2_m0603_config_t *config)
{
    if (config == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    od2_m0603_config_set_defaults(config);
    nvs_handle_t handle = 0;
    esp_err_t error = nvs_open("od2_m0603", NVS_READONLY, &handle);
    if (error != ESP_OK) {
        return error;
    }
    m0603_stored_config_t stored = { 0 };
    size_t length = sizeof(stored);
    error = nvs_get_blob(handle, "config", &stored, &length);
    nvs_close(handle);
    if (error != ESP_OK) {
        return error;
    }
    if (length != sizeof(stored) || stored.magic != M0603_CONFIG_MAGIC ||
        stored.version != M0603_CONFIG_VERSION || stored.size != sizeof(stored.config) ||
        stored.checksum != config_checksum(&stored.config) ||
        !od2_m0603_config_validate(&stored.config)) {
        return ESP_ERR_INVALID_VERSION;
    }
    *config = stored.config;
    return ESP_OK;
}

esp_err_t od2_m0603_config_save(const od2_m0603_config_t *config)
{
    if (!od2_m0603_config_validate(config)) {
        return ESP_ERR_INVALID_ARG;
    }
    m0603_stored_config_t stored = {
        .magic = M0603_CONFIG_MAGIC,
        .version = M0603_CONFIG_VERSION,
        .size = sizeof(*config),
        .config = *config,
    };
    stored.checksum = config_checksum(&stored.config);
    nvs_handle_t handle = 0;
    esp_err_t error = nvs_open("od2_m0603", NVS_READWRITE, &handle);
    if (error == ESP_OK) {
        error = nvs_set_blob(handle, "config", &stored, sizeof(stored));
    }
    if (error == ESP_OK) {
        error = nvs_commit(handle);
    }
    if (handle != 0U) {
        nvs_close(handle);
    }
    return error;
}

bool od2_m0603_config_set_param(od2_m0603_config_t *config, od2_m0603_config_param_t param, int32_t value)
{
    if (config == NULL) {
        return false;
    }
    od2_m0603_config_t next = *config;
    switch (param) {
    case OD2_M0603_PARAM_ASSIST_CURRENT:
        if (value < 0 || value > UINT16_MAX) {
            return false;
        }
        next.assist_current_raw = (uint16_t)value;
        break;
    case OD2_M0603_PARAM_ASSIST_START_TICKS:
        if (value < 0 || value > UINT16_MAX) {
            return false;
        }
        next.assist_start_ticks = (uint16_t)value;
        break;
    case OD2_M0603_PARAM_ASSIST_STOP_TICKS:
        if (value < 0 || value > UINT16_MAX) {
            return false;
        }
        next.assist_stop_ticks = (uint16_t)value;
        break;
    case OD2_M0603_PARAM_ASSIST_STOP_HOLD_MS:
        if (value < 0 || value > UINT16_MAX) {
            return false;
        }
        next.assist_stop_hold_ms = (uint16_t)value;
        break;
    case OD2_M0603_PARAM_LIMIT_RELEASE_CURRENT:
        if (value < INT16_MIN || value > INT16_MAX) {
            return false;
        }
        next.limit_release_current_raw = (int16_t)value;
        break;
    case OD2_M0603_PARAM_LIMIT_RELEASE_MAX_MS:
        if (value < 0 || value > UINT16_MAX) {
            return false;
        }
        next.limit_release_max_ms = (uint16_t)value;
        break;
    case OD2_M0603_PARAM_LIMIT_RELEASE_RETRY_MS:
        if (value < 0 || value > UINT16_MAX) {
            return false;
        }
        next.limit_release_retry_ms = (uint16_t)value;
        break;
    case OD2_M0603_PARAM_LIMIT_RELEASE_ATTEMPTS:
        if (value < 0 || value > UINT8_MAX) {
            return false;
        }
        next.limit_release_max_attempts = (uint8_t)value;
        break;
    case OD2_M0603_PARAM_ACCELERATION:
        if (value < 0 || value > UINT8_MAX) {
            return false;
        }
        next.acceleration_ms_per_rpm = (uint8_t)value;
        break;
    case OD2_M0603_PARAM_STALL_CLEAR_CURRENT_MA:
        if (value < 0 || value > UINT16_MAX) {
            return false;
        }
        next.stall_clear_current_ma = (uint16_t)value;
        break;
    case OD2_M0603_PARAM_STALL_CLEAR_HOLD_MS:
        if (value < 0 || value > UINT16_MAX) {
            return false;
        }
        next.stall_clear_hold_ms = (uint16_t)value;
        break;
    case OD2_M0603_PARAM_OUTWARD_STALL_CURRENT_MA:
        if (value < 0 || value > UINT16_MAX) {
            return false;
        }
        next.outward_stall_current_ma = (uint16_t)value;
        break;
    case OD2_M0603_PARAM_OUTWARD_STALL_CONFIRM_MS:
        if (value < 0 || value > UINT16_MAX) {
            return false;
        }
        next.outward_stall_confirm_ms = (uint16_t)value;
        break;
    case OD2_M0603_PARAM_OUTWARD_STALL_POSITION_UM:
        if (value < 0 || value > UINT16_MAX) {
            return false;
        }
        next.outward_stall_position_um = (uint16_t)value;
        break;
    default:
        return false;
    }
    if (!od2_m0603_config_validate(&next)) {
        return false;
    }
    *config = next;
    return true;
}
