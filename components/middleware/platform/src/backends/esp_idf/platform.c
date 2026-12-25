/**
 * @file platform.c
 * @brief 平台身份、启动诊断及系统动作的 ESP-IDF 后端。
 */

#include "platform.h"

#include <stddef.h>

#include "esp_app_desc.h"
#include "esp_mac.h"
#include "esp_random.h"
#include "esp_system.h"

/** @copydoc platform_fw_identity */
bool platform_fw_identity(platform_fw_identity_t *identity)
{
    if (identity == NULL) {
        return false;
    }
    const esp_app_desc_t *description = esp_app_get_description();
    if (description == NULL) {
        return false;
    }
    identity->version_str = description->version;
    identity->elf_sha256  = description->app_elf_sha256;
    return true;
}

/** @copydoc platform_boot_nonce */
uint64_t platform_boot_nonce(void)
{
    return ((uint64_t)esp_random() << 32U) | esp_random();
}

/** @copydoc platform_bt_address */
bool platform_bt_address(uint8_t out[6])
{
    return out != NULL && esp_read_mac(out, ESP_MAC_BT) == ESP_OK;
}

/** @copydoc platform_restart */
void platform_restart(void)
{
    esp_restart();
}
