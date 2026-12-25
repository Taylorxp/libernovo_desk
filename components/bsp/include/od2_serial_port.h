/**
 * @file od2_serial_port.h
 * @brief 声明 USB Serial/JTAG 原始字节通道，文本日志与二进制帧共用驱动发送队列。
 */
#ifndef OD2_SERIAL_PORT_H
#define OD2_SERIAL_PORT_H

#include <stddef.h>
#include <stdint.h>

#include "od2_status.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 启动 USB Serial/JTAG 驱动并把 stdout VFS 切到驱动发送路径。
 *
 * @return 成功或已启动返回 `OD2_OK`，驱动安装失败返回 `OD2_FAIL`。
 */
od2_status_t od2_serial_port_start(void);

/** @brief 停止串口通道，恢复 VFS 非驱动模式并卸载由本模块安装的驱动。 */
void od2_serial_port_stop(void);

/**
 * @brief 读取 USB Serial/JTAG 原始字节，供文本终端和二进制协议共用接收流。
 *
 * @param[out] buffer 接收缓冲区，不能为空。
 * @param[in] length 期望读取的最大字节数，必须大于 0。
 * @param[in] ticks_to_wait 等待字节的超时时间，单位 FreeRTOS tick。
 * @return 实际读取字节数；参数无效或通道未启动返回 0。
 */
int od2_serial_port_read_bytes(void *buffer, uint32_t length, uint32_t ticks_to_wait);

/**
 * @brief 原样发送一段二进制数据，不做换行转换或字符转义。
 *
 * @param[in] data 待发送的完整数据，不能为空。
 * @param[in] length 数据长度，必须大于 0 且不超过内部 TX 缓冲容量。
 * @param[in] ticks_to_wait 等待 TX 缓冲空间的超时时间，单位 FreeRTOS tick。
 * @return 全部入队返回 `OD2_OK`；参数无效返回 `OD2_ERR_INVALID_ARG`；未启动返回 `OD2_ERR_INVALID_STATE`；
 *         超时未写入返回 `OD2_ERR_TIMEOUT`。
 */
od2_status_t od2_serial_port_write_binary(const uint8_t *data, size_t length, uint32_t ticks_to_wait);

#ifdef __cplusplus
}
#endif

#endif /* !OD2_SERIAL_PORT_H */
