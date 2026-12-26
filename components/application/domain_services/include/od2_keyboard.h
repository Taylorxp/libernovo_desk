/**
 * @file od2_keyboard.h
 * @brief 声明键盘小桌板应用状态机、驱动注册和命令入口。
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "od2_keyboard_device_contract.h"
#include "od2_status.h"

/** 初始化小桌板应用并注册唯一驱动。 */
od2_status_t od2_keyboard_start(const od2_keyboard_driver_t *driver);
void         od2_keyboard_stop(void);
od2_status_t od2_keyboard_handle(const od2_command_t *command);
void         od2_keyboard_tick(uint32_t now_ms);
bool         od2_keyboard_snapshot(od2_keyboard_snapshot_t *snapshot);
bool         od2_keyboard_is_ready(void);
bool         od2_keyboard_is_homing(void);

/** 返回当前注册驱动的稳定标识。 */
const char *od2_keyboard_driver_identifier(void);

/** 返回当前驱动允许的普通目标上限，单位毫米。 */
float od2_keyboard_command_max_mm(void);

/** 返回当前驱动声明的结构极限，单位毫米。 */
float od2_keyboard_structural_max_mm(void);

/** 供随动状态机直接提交小桌板目标，单位毫米。 */
od2_status_t od2_keyboard_set_target_mm(float target_mm);

/**
 * @brief 整体提交随动目标与减速参数，驱动异步执行。
 * @param[in] request 非空请求，目标单位 um，cycle_id 必须非零。
 * @return OD2_OK 表示请求已提交；失败结果通过带周期标识的快照返回。
 */
od2_status_t od2_keyboard_set_motion(const od2_keyboard_motion_request_t *request);

/** 供随动状态机执行受控停止。 */
od2_status_t od2_keyboard_stop_motion(void);

/** 供随动状态机执行急停。 */
od2_status_t od2_keyboard_emergency_stop(void);

/** 清除当前驱动可恢复的软件故障锁存。 */
od2_status_t od2_keyboard_clear_fault(void);

/** @brief 仅 Control 使用；维护期间不自动提交 HOME，反馈、紧急停止照常。 */
void od2_keyboard_suspend_auto_home(bool suspend);
