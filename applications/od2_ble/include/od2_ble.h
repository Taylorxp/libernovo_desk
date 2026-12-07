/**
 * @file od2_ble.h
 * @brief 声明统一 BLE Host、直连 GATT 和 Mesh 生命周期。
 */
#ifndef OD2_BLE_H
#define OD2_BLE_H

#include "esp_err.h"

esp_err_t od2_ble_start(void);
void od2_ble_stop(void);
esp_err_t od2_ble_mesh_reset(void);
/** 确认当前 OTA 镜像已完成基础启动检查。 */
void od2_ble_confirm_running_image(void);

#endif /* OD2_BLE_H */
