/**
 * @file drv_jcb35n_status.h
 * @brief 设备对上层公开的反馈值；不暴露命令编码和帧解析 API。
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>
typedef struct drv_jcb35n_sts {
    bool    height_valid;   /**< 本帧含高度与记忆位字段。 */
    bool    err_valid;      /**< 本帧含错误字段。 */
    int32_t curr_height_mm; /**< 当前桌面高度（mm）。 */
    uint8_t memory_flags;   /**< 高度响应中的记忆位标志。 */
    uint8_t raw_state;      /**< 未识别的响应功能码。 */
    uint8_t raw_err;        /**< 错误响应中的错误码。 */
} drv_jcb35n_sts_t;

/** JCB35N 桌面控制器错误码，数值与控制器错误码表一致；0 表示无故障。 */
typedef enum od2_desk_error_code {
    OD2_DESK_ERROR_NONE                     = 0x00, /**< 无错误。 */
    OD2_DESK_ERROR_E01_M1_OVERCURRENT       = 0x01, /**< M1 过流。 */
    OD2_DESK_ERROR_E02_M2_OVERCURRENT       = 0x02, /**< M2 过流。 */
    OD2_DESK_ERROR_E03_M3_OVERCURRENT       = 0x03, /**< M3 过流。 */
    OD2_DESK_ERROR_E04_M4_OVERCURRENT       = 0x04, /**< M4 过流。 */
    OD2_DESK_ERROR_E05_M5_OVERCURRENT       = 0x05, /**< M5 过流。 */
    OD2_DESK_ERROR_E06_M6_OVERCURRENT       = 0x06, /**< M6 过流。 */
    OD2_DESK_ERROR_E07_M1_HALL_DISCONNECTED = 0x07, /**< M1 霍尔信号断。 */
    OD2_DESK_ERROR_E08_M2_HALL_DISCONNECTED = 0x08, /**< M2 霍尔信号断。 */
    OD2_DESK_ERROR_E09_M3_HALL_DISCONNECTED = 0x09, /**< M3 霍尔信号断。 */
    OD2_DESK_ERROR_E10_M4_HALL_DISCONNECTED = 0x0A, /**< M4 霍尔信号断。 */
    OD2_DESK_ERROR_E11_M5_HALL_DISCONNECTED = 0x0B, /**< M5 霍尔信号断。 */
    OD2_DESK_ERROR_E12_M6_HALL_DISCONNECTED = 0x0C, /**< M6 霍尔信号断。 */
    OD2_DESK_ERROR_E13_CTL_LINK             = 0x0D, /**< AB 控制器通讯中断。 */
    OD2_DESK_ERROR_H01_WORK_PROTECTION      = 0x0E, /**< 工作制保护。 */
    OD2_DESK_ERROR_H01_OVERHEAT             = 0x0F, /**< 过热保护。 */
    OD2_DESK_ERROR_LOC_KEY_LOCK             = 0x10, /**< 手控器按键锁定。 */
} od2_desk_error_code_t;
