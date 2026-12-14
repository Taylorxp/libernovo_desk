/**
 * @file od2_ble.h
 * @brief 声明统一 BLE Host、直连 GATT 和 Mesh 生命周期。
 */
#ifndef OD2_BLE_H
#define OD2_BLE_H

#include <stdint.h>

#include "esp_err.h"

esp_err_t od2_ble_start(void);
void od2_ble_stop(void);
esp_err_t od2_ble_mesh_reset(void);
/** 提交清除全部电脑配对请求；有连接时发送后等待队列排空，无连接时直接清理本地记录。 */
esp_err_t od2_ble_request_unpair(void);
/** 原子消费一次蓝牙电脑密钥删除成功提示。 */
uint32_t od2_ble_take_unpair_success(void);
/** 确认当前 OTA 镜像已完成基础启动检查。 */
void od2_ble_confirm_running_image(void);

#endif /* OD2_BLE_H */
