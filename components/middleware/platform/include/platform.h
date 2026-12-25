/**
 * @file platform.h
 * @brief 平台身份、运行基础设施、启动诊断及系统动作的适配接口。
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 固件身份：镜像内的版本字符串与 ELF SHA256 摘要。 */
typedef struct platform_fw_identity {
    const char    *version_str; /**< 版本字符串，NUL 结尾。 */
    const uint8_t *elf_sha256;  /**< 32 字节镜像 SHA256 摘要。 */
} platform_fw_identity_t;

/**
 * @brief 读取固件身份。
 * @param identity 输出固件版本与镜像摘要。
 * @retval true 读取成功。
 * @retval false 参数无效。
 * @note host 后端返回静态测试身份，不触发任何平台读取。
 */
bool platform_fw_identity(platform_fw_identity_t *identity);

/**
 * @brief 生成一次 64 位启动随机数。
 * @return 本次调用取得的随机数；host 后端为递增计数。
 */
uint64_t platform_boot_nonce(void);

/** @brief 读取蓝牙基址的六个原始字节；不指定产品命名格式。 @param out 六字节输出。 @return 成功为 true。 */
bool platform_bt_address(uint8_t out[6]);

/**
 * @brief 请求重启设备。
 * @note 正常不返回；host 后端为空操作，仅保证路径可链接。
 */
void platform_restart(void);

#ifdef __cplusplus
}
#endif
