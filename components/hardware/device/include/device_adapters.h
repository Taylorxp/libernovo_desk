/**
 * @file device_adapters.h
 * @brief 组合根选择具体设备的只读端口。
 */
#pragma once

#include "device_ports.h"

/** @brief 获取本产品升降桌设备端口；返回静态只读对象。 */
const desk_port_t *desk_device(void);
/** @brief 获取本产品手控器设备端口；返回静态只读对象。 */
const keypad_port_t *keypad_device(void);
/** @brief 读取本产品双路压力膜，返回实际采集状态。 */
bool pressure_device_read(pressure_sample_t *sample);
