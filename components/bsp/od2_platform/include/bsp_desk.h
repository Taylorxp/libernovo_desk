/**
 * @file bsp_desk.h
 * @brief 提供 JCB35N UART1 原始字节接口。
 */
#ifndef OD2_PLATFORM_BSP_DESK_H
#define OD2_PLATFORM_BSP_DESK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

bool bsp_desk_init(void);
void bsp_desk_deinit(void);
bool bsp_desk_write(const uint8_t *data, size_t size);
bool bsp_desk_read(uint8_t *data, size_t capacity, size_t *size);
bool bsp_desk_discard_rx(void);

#endif /* !OD2_PLATFORM_BSP_DESK_H */
