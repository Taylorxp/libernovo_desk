/**
 * @file od2_m0603_config.c
 * @brief 使用固定长度 NVS blob 保存 M0603 电机整张参数表。
 */
#include "od2_m0603_config.h"

#include <stddef.h>
#include <string.h>

#include "storage_backend.h"

enum {
    M0603_CONFIG_MAGIC   = 0x4D303643U,
    M0603_CONFIG_VERSION = 13U,
};

typedef struct m0603_stored_config {
    uint32_t           magic;
    uint16_t           version;
    uint16_t           size;
    uint32_t           checksum;
    od2_m0603_config_t config;
} m0603_stored_config_t;

/** 旧版 v2 参数布局，仅用于迁移，禁止新增业务逻辑依赖。 */
typedef struct m0603_config_v2 {
    uint16_t assist_current_raw;
    int32_t  assist_min_um;
    int32_t  assist_max_um;
    uint16_t assist_max_speed_rpm;
    int16_t  limit_release_current_raw;
    uint16_t limit_release_max_ms;
    uint16_t limit_release_retry_ms;
    uint16_t stall_clear_current_ma;
    uint16_t stall_clear_hold_ms;
    uint16_t outward_stall_current_ma;
    uint16_t outward_stall_confirm_ms;
    uint16_t outward_stall_position_um;
    uint8_t  limit_release_max_attempts;
    uint8_t  acceleration_ms_per_rpm;
    uint32_t speed_p_num[OD2_M0603_SPEED_PI_SEGMENTS];
    uint16_t speed_i_num[OD2_M0603_SPEED_PI_SEGMENTS];
} m0603_config_v2_t;

typedef struct m0603_stored_config_v2 {
    uint32_t          magic;
    uint16_t          version;
    uint16_t          size;
    uint32_t          checksum;
    m0603_config_v2_t config;
} m0603_stored_config_v2_t;

/** 旧版 v3～v6 参数布局，仅用于迁移，禁止新增业务逻辑依赖。 */
typedef struct m0603_config_v3 {
    uint16_t assist_current_raw;
    int32_t  assist_min_um;
    int32_t  assist_max_um;
    uint16_t assist_max_speed_rpm;
    int16_t  limit_release_current_raw;
    uint16_t limit_release_max_ms;
    uint16_t limit_release_retry_ms;
    uint16_t stall_clear_current_ma;
    uint16_t stall_clear_hold_ms;
    uint16_t speed_loop_stall_current_raw;
    uint16_t outward_stall_confirm_ms;
    uint16_t outward_stall_position_um;
    uint8_t  limit_release_max_attempts;
    uint8_t  acceleration_ms_per_rpm;
    uint32_t speed_p_num[OD2_M0603_SPEED_PI_SEGMENTS];
    uint16_t speed_i_num[OD2_M0603_SPEED_PI_SEGMENTS];
} m0603_config_v3_t;

typedef struct m0603_stored_config_v3 {
    uint32_t          magic;
    uint16_t          version;
    uint16_t          size;
    uint32_t          checksum;
    m0603_config_v3_t config;
} m0603_stored_config_v3_t;

/** 旧版 v7～v11 参数布局，仅用于迁移，禁止新增业务逻辑依赖。 */
typedef struct m0603_config_v11 {
    uint16_t assist_current_raw;
    int32_t  assist_min_um;
    int32_t  assist_max_um;
    uint16_t assist_max_speed_rpm;
    int16_t  limit_release_current_raw;
    uint16_t limit_release_max_ms;
    uint16_t limit_release_retry_ms;
    uint16_t stall_clear_current_ma;
    uint16_t stall_clear_hold_ms;
    uint16_t speed_loop_stall_current_raw;
    uint16_t outward_stall_confirm_ms;
    uint16_t outward_stall_position_um;
    uint8_t  limit_release_max_attempts;
    uint8_t  acceleration_ms_per_rpm;
    uint32_t speed_p_num[OD2_M0603_SPEED_PI_SEGMENTS];
    uint16_t speed_i_num[OD2_M0603_SPEED_PI_SEGMENTS];
    uint32_t user_modified_mask;
} m0603_config_v11_t;

typedef struct m0603_stored_config_v11 {
    uint32_t           magic;
    uint16_t           version;
    uint16_t           size;
    uint32_t           checksum;
    m0603_config_v11_t config;
} m0603_stored_config_v11_t;

/* 计算参数表校验值，避免读取损坏或旧布局数据。 */
static uint32_t config_checksum(const od2_m0603_config_t *config)
{
    const uint8_t *data = (const uint8_t *)config;
    uint32_t       hash = 2166136261U;
    for (size_t index = 0U; index < sizeof(*config); ++index) {
        hash ^= data[index];
        hash *= 16777619U;
    }
    return hash;
}

/* 计算旧版参数表校验值，迁移时保持与原保存格式一致。 */
static uint32_t config_checksum_v2(const m0603_config_v2_t *config)
{
    const uint8_t *data = (const uint8_t *)config;
    uint32_t       hash = 2166136261U;
    for (size_t index = 0U; index < sizeof(*config); ++index) {
        hash ^= data[index];
        hash *= 16777619U;
    }
    return hash;
}

/* 计算 v3～v6 参数表校验值，迁移时保持与原保存格式一致。 */
static uint32_t config_checksum_v3(const m0603_config_v3_t *config)
{
    const uint8_t *data = (const uint8_t *)config;
    uint32_t       hash = 2166136261U;
    for (size_t index = 0U; index < sizeof(*config); ++index) {
        hash ^= data[index];
        hash *= 16777619U;
    }
    return hash;
}

/* 计算 v7～v11 参数表校验值，迁移时保持与原保存格式一致。 */
static uint32_t config_checksum_v11(const m0603_config_v11_t *config)
{
    const uint8_t *data = (const uint8_t *)config;
    uint32_t       hash = 2166136261U;
    for (size_t index = 0U; index < sizeof(*config); ++index) {
        hash ^= data[index];
        hash *= 16777619U;
    }
    return hash;
}

/* 将 v2 参数迁移到当前版本；旧 mA 阈值不能直接作为 Iq 原始阈值。 */
static void upgrade_config_v2(const m0603_config_v2_t *source, od2_m0603_config_t *target)
{
    memset(target, 0, sizeof(*target));
    *target = (od2_m0603_config_t){
        .assist_current_raw           = source->assist_current_raw == 1200U ? 1500U : source->assist_current_raw,
        .assist_min_um                = source->assist_min_um,
        .assist_max_um                = source->assist_max_um,
        .assist_max_speed_rpm         = source->assist_max_speed_rpm,
        .limit_release_current_raw    = source->limit_release_current_raw,
        .limit_release_max_ms         = source->limit_release_max_ms,
        .limit_release_retry_ms       = source->limit_release_retry_ms,
        .stall_clear_current_ma       = source->stall_clear_current_ma,
        .stall_clear_hold_ms          = source->stall_clear_hold_ms,
        .speed_loop_stall_current_raw = 6144U,
        /* 旧配置没有母线遇阻参数，迁移时使用新默认阈值。 */
        .speed_loop_stall_bus_current_raw = 1400U,
        .outward_stall_confirm_ms         = 150U,
        .outward_stall_position_um        = source->outward_stall_position_um,
        .limit_release_max_attempts       = source->limit_release_max_attempts,
        .acceleration_ms_per_rpm          = source->acceleration_ms_per_rpm,
        .user_modified_mask               = UINT32_MAX,
    };
    memcpy(target->speed_p_num, source->speed_p_num, sizeof(target->speed_p_num));
    memcpy(target->speed_i_num, source->speed_i_num, sizeof(target->speed_i_num));
}

/* 将无修改位的旧参数迁移到 v7，并保守保护旧设备上的现网参数。 */
static void upgrade_config_v3(const m0603_config_v3_t *source, od2_m0603_config_t *target)
{
    memset(target, 0, sizeof(*target));
    *target = (od2_m0603_config_t){
        .assist_current_raw        = source->assist_current_raw == 1200U ? 1500U : source->assist_current_raw,
        .assist_min_um             = source->assist_min_um,
        .assist_max_um             = source->assist_max_um,
        .assist_max_speed_rpm      = source->assist_max_speed_rpm,
        .limit_release_current_raw = source->limit_release_current_raw,
        .limit_release_max_ms      = source->limit_release_max_ms,
        .limit_release_retry_ms    = source->limit_release_retry_ms,
        .stall_clear_current_ma    = source->stall_clear_current_ma,
        .stall_clear_hold_ms       = source->stall_clear_hold_ms,
        .speed_loop_stall_current_raw =
            source->speed_loop_stall_current_raw == 16384U ? 6144U : source->speed_loop_stall_current_raw,
        /* 旧配置没有母线遇阻参数，迁移时使用新默认阈值。 */
        .speed_loop_stall_bus_current_raw = 1400U,
        .outward_stall_confirm_ms  = source->outward_stall_confirm_ms == 500U ? 150U : source->outward_stall_confirm_ms,
        .outward_stall_position_um = source->outward_stall_position_um,
        .limit_release_max_attempts = source->limit_release_max_attempts,
        .acceleration_ms_per_rpm    = source->acceleration_ms_per_rpm,
        .user_modified_mask         = UINT32_MAX,
    };
    memcpy(target->speed_p_num, source->speed_p_num, sizeof(target->speed_p_num));
    memcpy(target->speed_i_num, source->speed_i_num, sizeof(target->speed_i_num));
}

/* 将 v7～v11 参数补齐为当前布局，新增母线阈值使用默认值。 */
static void upgrade_config_v11(const m0603_config_v11_t *source, od2_m0603_config_t *target)
{
    memset(target, 0, sizeof(*target));
    *target = (od2_m0603_config_t){
        .assist_current_raw           = source->assist_current_raw,
        .assist_min_um                = source->assist_min_um,
        .assist_max_um                = source->assist_max_um,
        .assist_max_speed_rpm         = source->assist_max_speed_rpm,
        .limit_release_current_raw    = source->limit_release_current_raw,
        .limit_release_max_ms         = source->limit_release_max_ms,
        .limit_release_retry_ms       = source->limit_release_retry_ms,
        .stall_clear_current_ma       = source->stall_clear_current_ma,
        .stall_clear_hold_ms          = source->stall_clear_hold_ms,
        .speed_loop_stall_current_raw = source->speed_loop_stall_current_raw,
        /* 旧版参数表没有母线遇阻阈值，迁移时用默认值补全。 */
        .speed_loop_stall_bus_current_raw = 1400U,
        .outward_stall_confirm_ms         = source->outward_stall_confirm_ms,
        .outward_stall_position_um        = source->outward_stall_position_um,
        .limit_release_max_attempts       = source->limit_release_max_attempts,
        .acceleration_ms_per_rpm          = source->acceleration_ms_per_rpm,
        .user_modified_mask               = source->user_modified_mask,
    };
    memcpy(target->speed_p_num, source->speed_p_num, sizeof(target->speed_p_num));
    memcpy(target->speed_i_num, source->speed_i_num, sizeof(target->speed_i_num));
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
    config->assist_current_raw           = 1500U;
    config->assist_min_um                = 0;
    config->assist_max_um                = 225000;
    config->assist_max_speed_rpm         = 180U;
    config->limit_release_current_raw    = -2000;
    config->limit_release_max_ms         = 1000U;
    config->limit_release_retry_ms       = 0U;
    config->limit_release_max_attempts   = 1U;
    config->acceleration_ms_per_rpm      = 6U;
    config->stall_clear_current_ma       = 500U;
    config->stall_clear_hold_ms          = 350U;
    config->speed_loop_stall_current_raw = 6144U;
    /* 母线遇阻默认取二档 1400 raw，四档 1000/1400/1800/2200 见契约层。 */
    config->speed_loop_stall_bus_current_raw = 1400U;
    config->outward_stall_confirm_ms         = 150U;
    config->outward_stall_position_um        = 500U;
    memcpy(config->speed_p_num, speed_p, sizeof(speed_p));
    memcpy(config->speed_i_num, speed_i, sizeof(speed_i));
}

bool od2_m0603_config_validate(const od2_m0603_config_t *config)
{
    if (config == NULL) {
        return false;
    }
    return config->assist_current_raw >= 1U && config->assist_current_raw <= 3000U && config->assist_min_um >= 0 &&
           config->assist_max_um > config->assist_min_um && config->assist_max_um <= 230000 &&
           config->assist_max_speed_rpm <= 180U && config->limit_release_current_raw >= -2000 &&
           config->limit_release_current_raw <= -1 && config->limit_release_max_ms >= 1U &&
           config->limit_release_max_ms <= 2000U && config->limit_release_retry_ms <= 5000U &&
           config->limit_release_max_attempts >= 1U && config->limit_release_max_attempts <= 10U &&
           config->stall_clear_current_ma <= 5000U && config->stall_clear_hold_ms <= 10000U &&
           config->speed_loop_stall_current_raw >= 1U && config->speed_loop_stall_current_raw <= 32767U &&
           config->speed_loop_stall_bus_current_raw >= 1U && config->speed_loop_stall_bus_current_raw <= 32767U &&
           config->outward_stall_confirm_ms <= 10000U && config->outward_stall_position_um <= 10000U;
}

/* 旧版单次释放参数未显式修改时迁移到新的递增加流默认值。 */
static void upgrade_limit_release_defaults(od2_m0603_config_t *config)
{
    const uint32_t current_bit  = UINT32_C(1) << (uint32_t)OD2_M0603_PARAM_LIMIT_RELEASE_CURRENT;
    const uint32_t max_ms_bit   = UINT32_C(1) << (uint32_t)OD2_M0603_PARAM_LIMIT_RELEASE_MAX_MS;
    const uint32_t retry_bit    = UINT32_C(1) << (uint32_t)OD2_M0603_PARAM_LIMIT_RELEASE_RETRY_MS;
    const uint32_t attempts_bit = UINT32_C(1) << (uint32_t)OD2_M0603_PARAM_LIMIT_RELEASE_ATTEMPTS;
    if ((config->user_modified_mask & current_bit) == 0U) {
        config->limit_release_current_raw = -2000;
    }
    if ((config->user_modified_mask & max_ms_bit) == 0U) {
        config->limit_release_max_ms = 1000U;
    }
    if ((config->user_modified_mask & retry_bit) == 0U) {
        config->limit_release_retry_ms = 0U;
    }
    if ((config->user_modified_mask & attempts_bit) == 0U) {
        config->limit_release_max_attempts = 1U;
    }
}

od2_status_t od2_m0603_config_load(od2_m0603_config_t *config)
{
    if (config == NULL) {
        return OD2_ERR_INVALID_ARG;
    }
    od2_m0603_config_set_defaults(config);
    storage_backend_session_t session = { 0 };
    od2_status_t              error   = storage_backend_open(&session, "od2_m0603", STORAGE_BACKEND_READ_ONLY);
    if (error != OD2_OK) {
        return error;
    }
    uint8_t blob[sizeof(m0603_stored_config_t)] = { 0 };
    size_t  length                              = sizeof(blob);
    error = storage_backend_get_blob_into(STORAGE_BACKEND_RECORD(&session, "config"), blob, &length);
    storage_backend_close(&session);
    if (error != OD2_OK) {
        return error;
    }
    if (length == sizeof(m0603_stored_config_t)) {
        m0603_stored_config_t stored = { 0 };
        memcpy(&stored, blob, sizeof(stored));
        if (stored.magic == M0603_CONFIG_MAGIC && stored.version == M0603_CONFIG_VERSION &&
            stored.size == sizeof(stored.config) && stored.checksum == config_checksum(&stored.config) &&
            od2_m0603_config_validate(&stored.config)) {
            *config = stored.config;
            return OD2_OK;
        }
        if (stored.magic == M0603_CONFIG_MAGIC && stored.version == 12U && stored.size == sizeof(stored.config) &&
            stored.checksum == config_checksum(&stored.config) && od2_m0603_config_validate(&stored.config)) {
            od2_m0603_config_t upgraded  = stored.config;
            const uint32_t bus_stall_bit = UINT32_C(1) << (uint32_t)OD2_M0603_PARAM_SPEED_LOOP_STALL_BUS_CURRENT_RAW;
            /* v12 未修改的 1024 raw 旧默认值升级为四档体系的二档 1400 raw。 */
            if ((upgraded.user_modified_mask & bus_stall_bit) == 0U &&
                upgraded.speed_loop_stall_bus_current_raw == 1024U) {
                upgraded.speed_loop_stall_bus_current_raw = 1400U;
            }
            *config = upgraded;
            (void)od2_m0603_config_save(&upgraded);
            return OD2_OK;
        }
    }
    if (length == sizeof(m0603_stored_config_v11_t)) {
        m0603_stored_config_v11_t stored_v11 = { 0 };
        memcpy(&stored_v11, blob, sizeof(stored_v11));
        od2_m0603_config_t upgraded = { 0 };
        upgrade_config_v11(&stored_v11.config, &upgraded);
        if (stored_v11.magic == M0603_CONFIG_MAGIC && stored_v11.version >= 7U && stored_v11.version <= 11U &&
            stored_v11.size == sizeof(stored_v11.config) &&
            stored_v11.checksum == config_checksum_v11(&stored_v11.config)) {
            const uint32_t modified_bit = UINT32_C(1) << (uint32_t)OD2_M0603_PARAM_ASSIST_MAX_SPEED_RPM;
            if (stored_v11.version == 7U && (upgraded.user_modified_mask & modified_bit) == 0U) {
                upgraded.assist_max_speed_rpm = 180U;
            }
            const uint32_t assist_current_bit = UINT32_C(1) << (uint32_t)OD2_M0603_PARAM_ASSIST_CURRENT;
            if ((upgraded.user_modified_mask & assist_current_bit) == 0U) {
                upgraded.assist_current_raw = 1500U;
            }
            /* 突变量判据替换绝对电流阈值后，未显式修改的旧默认 8192 升级为 6144。 */
            const uint32_t stall_current_bit = UINT32_C(1) << (uint32_t)OD2_M0603_PARAM_SPEED_LOOP_STALL_CURRENT_RAW;
            if ((upgraded.user_modified_mask & stall_current_bit) == 0U &&
                upgraded.speed_loop_stall_current_raw == 8192U) {
                upgraded.speed_loop_stall_current_raw = 6144U;
            }
            upgrade_limit_release_defaults(&upgraded);
            /* 新参数在旧掩码中没有置位，升级后默认阈值不视为用户修改。 */
            if (od2_m0603_config_validate(&upgraded)) {
                *config = upgraded;
                (void)od2_m0603_config_save(&upgraded);
                return OD2_OK;
            }
        }
    }
    if (length == sizeof(m0603_stored_config_v3_t)) {
        m0603_stored_config_v3_t stored_v3 = { 0 };
        memcpy(&stored_v3, blob, sizeof(stored_v3));
        od2_m0603_config_t upgraded = { 0 };
        upgrade_config_v3(&stored_v3.config, &upgraded);
        if (stored_v3.magic == M0603_CONFIG_MAGIC && stored_v3.version >= 3U && stored_v3.version <= 6U &&
            stored_v3.size == sizeof(stored_v3.config) && stored_v3.checksum == config_checksum_v3(&stored_v3.config) &&
            od2_m0603_config_validate(&upgraded)) {
            *config = upgraded;
            (void)od2_m0603_config_save(&upgraded);
            return OD2_OK;
        }
    }
    if (length == sizeof(m0603_stored_config_v2_t)) {
        m0603_stored_config_v2_t stored_v2 = { 0 };
        memcpy(&stored_v2, blob, sizeof(stored_v2));
        od2_m0603_config_t upgraded = { 0 };
        upgrade_config_v2(&stored_v2.config, &upgraded);
        if (stored_v2.magic == M0603_CONFIG_MAGIC && stored_v2.version == 2U &&
            stored_v2.size == sizeof(stored_v2.config) && stored_v2.checksum == config_checksum_v2(&stored_v2.config) &&
            od2_m0603_config_validate(&upgraded)) {
            *config = upgraded;
            (void)od2_m0603_config_save(&upgraded);
            return OD2_OK;
        }
    }
    return OD2_ERR_INVALID_VERSION;
}

od2_status_t od2_m0603_config_save(const od2_m0603_config_t *config)
{
    if (!od2_m0603_config_validate(config)) {
        return OD2_ERR_INVALID_ARG;
    }
    m0603_stored_config_t stored = {
        .magic   = M0603_CONFIG_MAGIC,
        .version = M0603_CONFIG_VERSION,
        .size    = sizeof(*config),
        .config  = *config,
    };
    stored.checksum                   = config_checksum(&stored.config);
    storage_backend_session_t session = { 0 };
    od2_status_t              error   = storage_backend_open(&session, "od2_m0603", STORAGE_BACKEND_READ_WRITE);
    if (error == OD2_OK) {
        error = storage_backend_set_blob(STORAGE_BACKEND_RECORD(&session, "config"), &stored, sizeof(stored));
    }
    if (error == OD2_OK) {
        error = storage_backend_commit(&session);
    }
    storage_backend_close(&session);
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
    case OD2_M0603_PARAM_ASSIST_MIN_UM:
        next.assist_min_um = value;
        break;
    case OD2_M0603_PARAM_ASSIST_MAX_UM:
        next.assist_max_um = value;
        break;
    case OD2_M0603_PARAM_ASSIST_MAX_SPEED_RPM:
        if (value < 0 || value > UINT16_MAX) {
            return false;
        }
        next.assist_max_speed_rpm = (uint16_t)value;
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
    case OD2_M0603_PARAM_SPEED_LOOP_STALL_CURRENT_RAW:
        if (value < 0 || value > UINT16_MAX) {
            return false;
        }
        next.speed_loop_stall_current_raw = (uint16_t)value;
        break;
    case OD2_M0603_PARAM_SPEED_LOOP_STALL_BUS_CURRENT_RAW:
        if (value < 0 || value > UINT16_MAX) {
            return false;
        }
        /* 母线遇阻阈值允许运行时调节，校验交给统一参数检查。 */
        next.speed_loop_stall_bus_current_raw = (uint16_t)value;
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
    next.user_modified_mask |= UINT32_C(1) << (uint32_t)param;
    *config = next;
    return true;
}
