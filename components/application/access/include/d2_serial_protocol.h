/**
 * @file d2_serial_protocol.h
 * @brief 声明 USB 串口二进制调试协议 D2。
 */
#pragma once

#include "app_status.h"

/** @brief 注册 console 原始字节处理器，必须在 `app_console_prepare()` 之前调用。 */
app_status_t d2_serial_protocol_register(void);

/** @brief 启用二进制解析及名义 10 ms 的状态上报，由 USB 任务推进；应在 `app_console_prepare()` 之后调用。 */
app_status_t d2_serial_protocol_start(void);

/** @brief 关闭二进制解析和状态上报，不销毁 USB 任务；已在途的帧不能撤回。 */
void d2_serial_protocol_stop(void);
