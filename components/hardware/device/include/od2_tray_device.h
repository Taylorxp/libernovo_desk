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

/** 本次开机的链路接收诊断；无逐帧日志，计数饱和，重开任务不清零。 */
typedef struct od2_tray_rx_stats {
    uint32_t valid_frames;    /**< 协议解析器接受的完整帧。 */
    uint32_t discarded_bytes; /**< 为重新对齐丢弃的字节。 */
    uint32_t resync_events;   /**< 连续丢弃事件次数，跨读合并，接受有效帧后结束。 */
    uint32_t read_errors;     /**< UART 读取失败，不包含空读。 */
    uint32_t last_valid_ms;   /**< 最近有效帧对应轮询时刻；valid_frames 非零时有效。 */
} od2_tray_rx_stats_t;

/** @brief 复制接收诊断，不读串口。 @param[out] out 目标快照。 */
void od2_tray_device_rx_statistics(od2_tray_rx_stats_t *out);

/** 小桌板回零维护阶段，与具体电机型号、旧协议投影解耦。 */
typedef enum od2_tray_homing_phase {
    OD2_TRAY_HOMING_NOT_STARTED = 0,
    OD2_TRAY_HOMING_WAITING,
    OD2_TRAY_HOMING_SEEKING,
    OD2_TRAY_HOMING_LIMIT_SETTLING,
    OD2_TRAY_HOMING_DONE,
    OD2_TRAY_HOMING_FAILED,
    OD2_TRAY_HOMING_RECOVERING,
    OD2_TRAY_HOMING_UNKNOWN = 255,
} od2_tray_homing_phase_t;

typedef struct od2_tray_homing_diagnostic {
    od2_tray_homing_phase_t phase;
    const char             *last_reason; /**< 最近阶段变化原因；不可变静态字符串，未转换阶段时允许 NULL。 */
    uint32_t                sampled_ms;  /**< 链路快照发布时间，并非阶段变化时刻。 */
} od2_tray_homing_diagnostic_t;

/** @brief 复制已有链路快照，不请求通信或读取硬件；未启动/未发布/空指针返回 false。 */
bool od2_tray_device_homing_diagnostic(od2_tray_homing_diagnostic_t *out);
