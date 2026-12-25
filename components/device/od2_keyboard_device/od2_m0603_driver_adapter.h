/**
 * @file od2_m0603_driver_adapter.h
 * @brief 组合根向小桌板应用提供 M0603 驱动描述。
 */
#ifndef OD2_M0603_DRIVER_ADAPTER_H
#define OD2_M0603_DRIVER_ADAPTER_H

#include "od2_contracts.h"

const od2_keyboard_driver_t *od2_m0603_driver_adapter_get(void);
esp_err_t od2_m0603_driver_adapter_register_console(void);

#endif /* OD2_M0603_DRIVER_ADAPTER_H */
