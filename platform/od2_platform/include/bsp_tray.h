/**
 * @file bsp_tray.h
 * @brief 提供 M0603B223 UART、供电桥、电流和限位原始接口。
 */
#ifndef OD2_PLATFORM_BSP_TRAY_H
#define OD2_PLATFORM_BSP_TRAY_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/** M0603B223 供电电流滤波结果。 */
typedef struct bsp_tray_m0603b223_current {
    uint16_t current_ma;
    int32_t raw;
    int32_t filtered_raw;
    int32_t voltage_mv;
    int32_t filtered_voltage_mv;
    int32_t zero_raw;
} bsp_tray_m0603b223_current_t;

bool bsp_tray_limit_init(void);
void bsp_tray_limit_deinit(void);
bool bsp_tray_limit_active(bool *active);
bool bsp_tray_limit_active_from_isr(void);
bool bsp_tray_m0603b223_init(void);
void bsp_tray_m0603b223_deinit(void);
bool bsp_tray_m0603b223_write(const uint8_t *data, size_t size);
bool bsp_tray_m0603b223_wait_tx_done(uint32_t timeout_ms);
bool bsp_tray_m0603b223_read(uint8_t *data, size_t capacity, size_t *size);
/* 电流采样脚 GPIO16 已分配给压力膜 A 路，本接口固定返回 false。 */
bool bsp_tray_m0603b223_read_current(bsp_tray_m0603b223_current_t *current);

#endif /* OD2_PLATFORM_BSP_TRAY_H */
