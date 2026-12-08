/**
 * @file od2_keyboard.h
 * @brief 声明键盘小桌板应用状态机、驱动注册和命令入口。
 */
#ifndef OD2_KEYBOARD_H
#define OD2_KEYBOARD_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "od2_contracts.h"

/** 初始化小桌板应用并注册唯一驱动。 */
esp_err_t od2_keyboard_start(const od2_keyboard_driver_t *driver);
void od2_keyboard_stop(void);
esp_err_t od2_keyboard_handle(const od2_command_t *command);
void od2_keyboard_tick(uint32_t now_ms);
bool od2_keyboard_snapshot(od2_keyboard_snapshot_t *snapshot);
bool od2_keyboard_is_ready(void);

/** 返回当前注册驱动的稳定标识。 */
const char *od2_keyboard_driver_identifier(void);

/** 返回当前驱动允许的普通目标上限，单位毫米。 */
float od2_keyboard_command_max_mm(void);

/** 返回当前驱动声明的结构极限，单位毫米。 */
float od2_keyboard_structural_max_mm(void);

/** 供随动状态机直接提交小桌板目标，单位毫米。 */
esp_err_t od2_keyboard_set_target_mm(float target_mm);

/** 供随动状态机执行受控停止。 */
esp_err_t od2_keyboard_stop_motion(void);

/** 供随动状态机执行急停。 */
esp_err_t od2_keyboard_emergency_stop(void);

/** 清除当前驱动可恢复的软件故障锁存。 */
esp_err_t od2_keyboard_clear_fault(void);

#endif /* OD2_KEYBOARD_H */
