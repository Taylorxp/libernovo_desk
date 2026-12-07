/**
 * @file od2_sys_notify_bridge.h
 * @brief 在 OD2 契约标识和通用通知组件标识之间转换。
 */
#ifndef OD2_SYS_NOTIFY_BRIDGE_H
#define OD2_SYS_NOTIFY_BRIDGE_H

#include "od2_contracts.h"
#include "sys_notify.h"

/** 将组件状态标识转换为通知组件标识。 */
static inline sys_notify_component_id_t od2_notify_component(od2_component_t component)
{
    switch (component) {
    case OD2_COMPONENT_SYSTEM:
        return SYS_NOTIFY_COMPONENT_SYSTEM;
    case OD2_COMPONENT_PLATFORM:
        return SYS_NOTIFY_COMPONENT_PLATFORM;
    case OD2_COMPONENT_DESK:
        return SYS_NOTIFY_COMPONENT_DESK;
    case OD2_COMPONENT_KEYBOARD:
        return SYS_NOTIFY_COMPONENT_KEYBOARD;
    case OD2_COMPONENT_KEYBOARD_DRIVER:
        return SYS_NOTIFY_COMPONENT_KEYBOARD_DRIVER;
    case OD2_COMPONENT_TOF:
        return SYS_NOTIFY_COMPONENT_TOF;
    case OD2_COMPONENT_FOLLOW:
        return SYS_NOTIFY_COMPONENT_FOLLOW;
    case OD2_COMPONENT_HAND_CONTROLLER:
        return SYS_NOTIFY_COMPONENT_HAND_CONTROLLER;
    case OD2_COMPONENT_BLE:
        return SYS_NOTIFY_COMPONENT_BLE;
    case OD2_COMPONENT_MESH:
        return SYS_NOTIFY_COMPONENT_MESH;
    case OD2_COMPONENT_STORAGE:
        return SYS_NOTIFY_COMPONENT_STORAGE;
    default:
        return SYS_NOTIFY_COMPONENT_SYSTEM;
    }
}

/** 将命令来源转换为通知组件标识。 */
static inline sys_notify_component_id_t od2_notify_command_source(od2_command_source_t source)
{
    switch (source) {
    case OD2_SOURCE_USB_CONSOLE:
        return SYS_NOTIFY_COMPONENT_CONSOLE;
    case OD2_SOURCE_HAND_CONTROLLER:
        return SYS_NOTIFY_COMPONENT_HAND_CONTROLLER;
    case OD2_SOURCE_BLE_DIRECT:
        return SYS_NOTIFY_COMPONENT_BLE;
    case OD2_SOURCE_BLE_MESH:
        return SYS_NOTIFY_COMPONENT_MESH;
    default:
        return SYS_NOTIFY_COMPONENT_CONTROL;
    }
}

#endif /* OD2_SYS_NOTIFY_BRIDGE_H */
