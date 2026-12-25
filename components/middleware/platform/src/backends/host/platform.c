/** @file platform.c @brief 主机测试使用的固定固件身份、启动计数与系统动作后端。 */

#include "platform.h"

#include <stddef.h>
#include <string.h>

static const uint8_t host_elf_sha256_[32] = { 0 };

/** @copydoc platform_fw_identity */
bool platform_fw_identity(platform_fw_identity_t *identity)
{
    if (identity == NULL) {
        return false;
    }
    identity->version_str = "host";
    identity->elf_sha256  = host_elf_sha256_;
    return true;
}

/** @copydoc platform_boot_nonce */
uint64_t platform_boot_nonce(void)
{
    static uint64_t nonce_ = 0;
    ++nonce_;
    return nonce_;
}

/** @copydoc platform_bt_address */
bool platform_bt_address(uint8_t out[6])
{
    if (out == NULL) {
        return false;
    }
    memset(out, 0, 6U);
    return true;
}

/** @copydoc platform_restart */
void platform_restart(void)
{
}
