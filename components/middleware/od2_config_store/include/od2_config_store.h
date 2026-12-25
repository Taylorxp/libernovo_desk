/**
 * @file od2_config_store.h
 * @brief 定义各配置域共用的版本和用户修改位持久化接口。
 */
#ifndef OD2_CONFIG_STORE_H
#define OD2_CONFIG_STORE_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define OD2_CONFIG_STORE_MASK_WORDS 4U
#define OD2_CONFIG_STORE_MASK_BITS (OD2_CONFIG_STORE_MASK_WORDS * 32U)

/** 单个配置域共用的元数据。 */
typedef struct od2_config_store_metadata {
    uint16_t settings_version; /**< 参数默认值和迁移规则版本。 */
    uint16_t reserved;
    uint32_t modified_mask[OD2_CONFIG_STORE_MASK_WORDS]; /**< 用户显式修改位。 */
} od2_config_store_metadata_t;

/** @brief 从指定 NVS 命名空间加载配置域元数据。 */
esp_err_t od2_config_store_load(const char *namespace_name, od2_config_store_metadata_t *metadata);

/** @brief 将配置域元数据保存到指定 NVS 命名空间。 */
esp_err_t od2_config_store_save(const char *namespace_name,
                                const od2_config_store_metadata_t *metadata);

/** @brief 判断指定参数位是否被用户修改。 */
bool od2_config_store_is_modified(const od2_config_store_metadata_t *metadata, uint16_t bit_index);

/** @brief 修改指定参数位的用户修改状态。 */
void od2_config_store_set_modified(od2_config_store_metadata_t *metadata, uint16_t bit_index,
                                   bool modified);

/** @brief 清除全部修改位并设置当前默认值版本。 */
void od2_config_store_reset(od2_config_store_metadata_t *metadata, uint16_t settings_version);

#ifdef __cplusplus
}
#endif

#endif /* OD2_CONFIG_STORE_H */
