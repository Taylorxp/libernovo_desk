/** @file ble_ota_port.h @brief BLE OTA 原生分区写入与摘要端口接口。 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/** @brief 选择备用分区并检查容量，不启动擦写。 @param image_size 镜像总字节数。 @return 0 成功。 */
int ble_ota_port_prepare(uint32_t image_size);
/** @brief 启动已选择分区的擦写并初始化 SHA-256，失败时释放写入句柄。 */
int ble_ota_port_begin(uint32_t image_size);
/** @brief 写入一个固件分块并更新摘要。 @param data 数据。 @param size 字节数。 @return 0 成功。 */
int ble_ota_port_write(const uint8_t *data, size_t size);
/** @brief 结束摘要计算并输出 SHA-256。 @param out 32 字节摘要。 @return 0 成功。 */
int ble_ota_port_hash_finish(uint8_t out[32]);
/** @brief 结束 OTA 写入并校验镜像。 @return 0 成功。 */
int ble_ota_port_end(void);
/** @brief 将目标分区设为启动分区。 @return 0 成功。 */
int ble_ota_port_set_boot(void);
/** @brief 中止当前 OTA 会话并释放资源。 */
void ble_ota_port_abort(void);
/** @brief 标记当前镜像有效并取消回滚。 @return 0 成功。 */
int ble_ota_port_mark_valid(void);
/** @brief 查询当前镜像是否待自证。 @return 待自证为 true。 */
bool ble_ota_port_pending_verify(void);
