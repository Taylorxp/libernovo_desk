/**
 * @file sys_notify_def.h
 * @brief 定义 OD2 系统通知框架使用的组件标识和复合事件键。
 */
#ifndef OD2_SYS_NOTIFY_DEF_H
#define OD2_SYS_NOTIFY_DEF_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 可参与系统通知路由的组件标识。 */
typedef enum {
    SYS_NOTIFY_COMPONENT_NONE = 0,
    SYS_NOTIFY_COMPONENT_SYSTEM,
    SYS_NOTIFY_COMPONENT_SUPERVISOR,
    SYS_NOTIFY_COMPONENT_CONTROL,
    SYS_NOTIFY_COMPONENT_PLATFORM,
    SYS_NOTIFY_COMPONENT_DESK,
    SYS_NOTIFY_COMPONENT_KEYBOARD,
    SYS_NOTIFY_COMPONENT_KEYBOARD_DRIVER,
    SYS_NOTIFY_COMPONENT_TOF,
    SYS_NOTIFY_COMPONENT_FOLLOW,
    SYS_NOTIFY_COMPONENT_HAND_CONTROLLER,
    SYS_NOTIFY_COMPONENT_BLE,
    SYS_NOTIFY_COMPONENT_MESH,
    SYS_NOTIFY_COMPONENT_CONSOLE,
    SYS_NOTIFY_COMPONENT_STORAGE,
    SYS_NOTIFY_COMPONENT_COUNT,
} sys_notify_component_id_t;

/** @brief 由事件归属组件和组件内部事件编号组成的全局唯一键。 */
typedef struct {
    sys_notify_component_id_t owner; /**< 定义事件编号的组件。 */
    uint16_t event_id;               /**< 组件内部非零事件编号。 */
} sys_notify_event_key_t;

#ifdef __cplusplus
}
#endif

#endif /* OD2_SYS_NOTIFY_DEF_H */
