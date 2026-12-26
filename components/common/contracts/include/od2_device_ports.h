/**
 * @file od2_device_ports.h
 * @brief 设备能力契约；组合根注入只读端口，业务不依赖具体器件。
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "od2_status.h"

/** 升降桌设备操作，参数单位为毫米、记忆位或速度类型。 */
typedef enum od2_desk_output_kind {
    OD2_DESK_OUTPUT_UP,
    OD2_DESK_OUTPUT_DOWN,
    OD2_DESK_OUTPUT_STOP,
    OD2_DESK_OUTPUT_EMERGENCY_STOP,
    OD2_DESK_OUTPUT_HEIGHT,
    OD2_DESK_OUTPUT_MEMORY_RUN,
    OD2_DESK_OUTPUT_MEMORY_SAVE,
    OD2_DESK_OUTPUT_SPEED_LIMIT,
    OD2_DESK_OUTPUT_RUN_SPEED,
    OD2_DESK_OUTPUT_OBSTACLE_RETRACT,
    OD2_DESK_OUTPUT_QUERY,
} od2_desk_output_kind_t;

/** 单帧设备反馈，不包含具体线协议的控制码。 */
typedef struct od2_desk_feedback {
    bool    height_valid;
    bool    error_valid;
    int32_t height_mm;
    uint8_t error_code;
    char    display_fault[4];
} od2_desk_feedback_t;

/** 仅组合/控制上下文使用；输出成功仅表示设备接口受理。 */
typedef struct od2_desk_port {
    bool (*start)(void);
    void (*stop)(void);
    bool (*send)(od2_desk_output_kind_t kind, uint16_t value);
    bool (*poll)(od2_desk_feedback_t *feedback);
    uint16_t startup_guard_ms;  /**< 设备启动后首次查询所需的最短等待，可为零。 */
    uint16_t manual_refresh_ms; /**< 手动方向续发间隔（非零），由设备通信约束决定。 */
} od2_desk_port_t;

enum {
    OD2_PRESSURE_CHANNEL_A_MASK = 1U << 0,
    OD2_PRESSURE_CHANNEL_B_MASK = 1U << 1,
};

/** 压力原始采样契约：未取得为 -1，饱和保持原始满量程。 */
typedef struct od2_pressure_sample {
    int32_t raw_a;
    int32_t raw_b;
    uint8_t valid_mask;
    uint8_t saturated_mask;
} od2_pressure_sample_t;

/** 控制上下文调用，单路失败仍保留另一通道数据。 */
typedef bool (*od2_pressure_read_t)(od2_pressure_sample_t *sample);

/** 手控器逻辑键，不依赖扫描芯片的电气编码。 */
typedef enum od2_hand_key {
    OD2_HAND_KEY_NONE = 0,
    OD2_HAND_KEY_SW1  = 1U << 0,
    OD2_HAND_KEY_SW2  = 1U << 1,
    OD2_HAND_KEY_SW3  = 1U << 2,
    OD2_HAND_KEY_SW4  = 1U << 3,
    OD2_HAND_KEY_SW5  = 1U << 4,
    OD2_HAND_KEY_SW6  = 1U << 5,
} od2_hand_key_t;

/** 生命周期由组合根负责，扫描与显示由同一执行成员串行调用。 */
typedef struct od2_keypad_port {
    od2_status_t (*start)(void);
    void (*stop)(void);
    od2_status_t (*read_keys)(uint8_t *pressed_mask);
    od2_status_t (*display)(const char text[3], uint8_t decimal_point_mask);
} od2_keypad_port_t;
