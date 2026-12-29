/**
 * @file ble_access.h
 * @brief 声明统一 BLE Host、直连 GATT 和 Mesh 生命周期。
 */
#pragma once

#include <stdint.h>

#include "app_status.h"

app_status_t ble_access_start(void);
void         ble_access_stop(void);
/**
 * @brief 向 USB 文本终端注册只在当前节点执行的 Mesh 退网命令。
 * @return 注册成功返回 `APP_OK`，命令表无容量返回对应错误。
 * @note 必须在 `app_console_prepare()` 前调用。
 */
app_status_t ble_access_register_console_commands(void);
/** 异步提交 Mesh 退网请求；清理完成后恢复未配网广播。 */
app_status_t ble_access_request_mesh_reset(void);
/** 原子消费一次 Mesh 退网完成提示。 */
uint32_t ble_access_take_mesh_reset_success(void);
/** 提交清除全部电脑配对请求；仅清理直连绑定，有连接时等待发送队列排空后断线。 */
app_status_t ble_access_request_unpair(void);
/** 原子消费一次蓝牙电脑密钥删除成功提示。 */
uint32_t ble_access_take_unpair_success(void);
/** @brief 仅核心启动许可开放后提交当前待验证镜像的确认。 */
void ble_access_confirm_running_image(void);
