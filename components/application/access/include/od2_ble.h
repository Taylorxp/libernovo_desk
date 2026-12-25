/**
 * @file od2_ble.h
 * @brief 声明统一 BLE Host、直连 GATT 和 Mesh 生命周期。
 */
#ifndef OD2_BLE_H
#define OD2_BLE_H

#include <stdint.h>

#include "od2_status.h"

od2_status_t od2_ble_start(void);
void         od2_ble_stop(void);
/**
 * @brief 向 USB 文本终端注册只在当前节点执行的 Mesh 退网命令。
 * @return 注册成功返回 `OD2_OK`，命令表无容量返回对应错误。
 * @note 必须在 `od2_console_start()` 前调用。
 */
od2_status_t od2_ble_register_console_commands(void);
/** 异步提交 Mesh 退网请求；清理完成后恢复未配网广播。 */
od2_status_t od2_ble_request_mesh_reset(void);
/** 原子消费一次 Mesh 退网完成提示。 */
uint32_t od2_ble_take_mesh_reset_success(void);
/** 提交清除全部电脑配对请求；仅清理直连绑定，有连接时等待发送队列排空后断线。 */
od2_status_t od2_ble_request_unpair(void);
/** 原子消费一次蓝牙电脑密钥删除成功提示。 */
uint32_t od2_ble_take_unpair_success(void);
/** 确认当前 OTA 镜像已完成基础启动检查。 */
void od2_ble_confirm_running_image(void);

#endif /* !OD2_BLE_H */
