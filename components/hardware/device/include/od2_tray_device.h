/** @file od2_tray_device.h @brief 小桌板硬件执行和后台存储能力；Tasks 不接触电机型号。 */
#pragma once
#include "od2_console_contract.h"
#include "od2_keyboard_device_contract.h"

const od2_keyboard_driver_t *od2_tray_device_driver(void (*wake)(void));
bool                         od2_tray_device_step(void);
void                         od2_tray_device_release(void);
bool                         od2_tray_device_store_start(void (*wake)(void));
void                         od2_tray_device_store_stop(void);
void                         od2_tray_device_store_step(uint32_t now_ms);
od2_status_t                 od2_tray_device_register_console(od2_console_register_fn register_command);
