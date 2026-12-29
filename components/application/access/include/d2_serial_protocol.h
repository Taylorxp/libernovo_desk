/**
 * @file d2_serial_protocol.h
 * @brief 声明 USB 串口二进制调试协议 D2。
 */
#pragma once

#include "app_status.h"

/** @brief 注册 console 原始字节处理器，必须在 `app_console_prepare()` 之前调用。 */
app_status_t d2_serial_protocol_register(void);
