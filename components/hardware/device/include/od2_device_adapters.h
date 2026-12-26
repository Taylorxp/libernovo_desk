/**
 * @file od2_device_adapters.h
 * @brief 组合根选择具体设备的只读端口。
 */
#pragma once

#include "od2_device_ports.h"

/** @brief 获取本产品升降桌设备端口；返回静态只读对象。 */
const od2_desk_port_t *od2_desk_device(void);
/** @brief 获取本产品手控器设备端口；返回静态只读对象。 */
const od2_keypad_port_t *od2_keypad_device(void);
/** @brief 读取本产品双路压力膜，返回实际采集状态。 */
bool od2_pressure_device_read(od2_pressure_sample_t *sample);
