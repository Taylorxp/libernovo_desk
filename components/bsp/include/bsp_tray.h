/**
 * @file bsp_tray.h
 * @brief 提供 M0603B223 UART、供电桥、电流和限位原始接口。
 */
#ifndef OD2_PLATFORM_BSP_TRAY_H
#define OD2_PLATFORM_BSP_TRAY_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* M0603B223 电流全部来自串口反馈解析，平台层不再提供 GPIO16 电流 ADC 接口。 */
bool bsp_tray_limit_init(void);
void bsp_tray_limit_deinit(void);
bool bsp_tray_limit_active(bool *active);
bool bsp_tray_limit_active_from_isr(void);
bool bsp_tray_m0603b223_init(void);
void bsp_tray_m0603b223_deinit(void);
bool bsp_tray_m0603b223_write(const uint8_t *data, size_t size);
bool bsp_tray_m0603b223_wait_tx_done(uint32_t timeout_ms);
bool bsp_tray_m0603b223_read(uint8_t *data, size_t capacity, size_t *size);

#endif /* !OD2_PLATFORM_BSP_TRAY_H */
