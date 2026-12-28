/**
 * @file keyboard_device_contract.h
 * @brief 小桌板能力、原子目标请求及设备适配回调。
 */
#pragma once

#include "app_state_model.h"

/** 小桌板驱动通用能力。 */
typedef enum keyboard_service_driver_capability {
    APP_KEYBOARD_CAP_POSITION                 = 1U << 0,
    APP_KEYBOARD_CAP_HOMING                   = 1U << 1,
    APP_KEYBOARD_CAP_CURRENT                  = 1U << 2,
    APP_KEYBOARD_CAP_SPEED_LIMIT              = 1U << 3,
    APP_KEYBOARD_CAP_EMERGENCY_STOP           = 1U << 4,
    APP_KEYBOARD_CAP_ACCELERATION             = 1U << 5,
    APP_KEYBOARD_CAP_CLEAR_FAULT              = 1U << 6,
    APP_KEYBOARD_CAP_SPEED_LOOP_STALL_CURRENT = 1U << 7,
} keyboard_service_driver_capability_t;
/** 同一笔随动请求的目标与速度曲线；由控制任务提交，驱动复制后异步执行。 */
typedef struct keyboard_service_motion_request {
    int32_t  target_um;          /**< 机械原点坐标中的绝对目标，单位 um，限制在普通行程内。 */
    uint32_t deceleration_um;    /**< 按距离比例减速的窗口，单位 um；0 保留普通定位曲线。 */
    uint32_t cycle_id;           /**< 非零随动周期标识，同一轮覆盖目标必须保持一致。 */
    uint16_t settle_ms;          /**< 到位后连续零速确认时间，单位 ms。 */
    bool     seek_retract_limit; /**< 0 mm 内收是否必须确认机械原点限位；TOF 调整不主动寻找开关。 */
} keyboard_service_motion_request_t;
/** 小桌板驱动回调表，所有函数在应用控制任务上下文串行调用。 */
typedef struct keyboard_service_driver_ops {
    app_status_t (*start)(void *context);
    void (*stop)(void *context);
    app_status_t (*set_target_um)(void *context, int32_t target_um);
    /* 目标和减速参数必须整体复制，不能拆成两次邮箱写入。 */
    app_status_t (*set_motion)(void *context, const keyboard_service_motion_request_t *request);
    app_status_t (*set_speed_rpm)(void *context, uint16_t speed_rpm);
    app_status_t (*set_acceleration_ms_per_rpm)(void *context, uint8_t acceleration_ms_per_rpm);
    app_status_t (*set_speed_loop_stall_bus_current_raw)(void *context, uint16_t current_raw);
    app_status_t (*home)(void *context);
    app_status_t (*stop_motion)(void *context);
    app_status_t (*emergency_stop)(void *context);
    app_status_t (*clear_fault)(void *context);
    /** @brief 提供同一次设备事实快照；idle_mode_verified 必须来自实际模式确认，未知时为 false。 */
    bool (*get_snapshot)(void *context, keyboard_service_snapshot_t *snapshot);
} keyboard_service_driver_ops_t;

/** 小桌板驱动注册描述。 */
typedef struct keyboard_service_driver {
    const char                          *identifier;
    uint32_t                             capabilities;
    float                                command_max_mm;
    float                                structural_max_mm;
    void                                *context;
    const keyboard_service_driver_ops_t *ops;
} keyboard_service_driver_t;
