/**
 * @file od2_board.h
 * @brief 定义 OD2 新板唯一硬件资源和产品运动边界。
 */
#ifndef OD2_PLATFORM_BOARD_H
#define OD2_PLATFORM_BOARD_H

#include <stdbool.h>
#include <stdint.h>

enum {
    OD2_DESK_UART_TX_GPIO    = 17,
    OD2_DESK_UART_RX_GPIO    = 18,
    OD2_TRAY_UART_TX_GPIO    = 47,
    OD2_TRAY_UART_RX_GPIO    = 48,
    OD2_TRAY_LIMIT_GPIO      = 41,
    OD2_HAND_DIO_GPIO        = 5,
    OD2_HAND_CLK_GPIO        = 6,
    OD2_BRIDGE_MODE_GPIO     = 11,
    OD2_BRIDGE_RESET_GPIO    = 14,
    OD2_BRIDGE_SLEEP_GPIO    = 13,
    OD2_BRIDGE_FAULT_GPIO    = 12,
    OD2_BRIDGE_A_EN_GPIO     = 9,
    OD2_BRIDGE_A_PHASE_GPIO  = 10,
    OD2_BRIDGE_B_EN_GPIO     = 46,
    OD2_BRIDGE_B_PHASE_GPIO  = 3,
    OD2_PRESSURE_FILM_A_GPIO = 16,
    OD2_PRESSURE_FILM_B_GPIO = 15,
    OD2_TOF_I2C_SDA_GPIO     = 38,
    OD2_TOF_I2C_SCL_GPIO     = 39,
    OD2_TOF_CHAIN_GPIO       = 40,
};

/** 正常命令允许的最大外伸位置，单位毫米。 */
#define OD2_TRAY_COMMAND_MAX_MM 225.0F
/** 结构机械极限，仅由外伸堵转分类使用，单位毫米。 */
#define OD2_TRAY_STRUCTURAL_MAX_MM 230.0F
/** 桌面反馈和定高命令允许的高度范围，单位毫米。 */
#define OD2_DESK_HEIGHT_MIN_MM 630
#define OD2_DESK_HEIGHT_MAX_MM 1221
/** 外伸堵转暂定电流和确认时间，待实机标定。 */
#define OD2_TRAY_OUTWARD_STALL_CURRENT_MA 3000U
#define OD2_TRAY_OUTWARD_STALL_CONFIRM_MS 500U
/** 外伸堵转位置变化阈值，单位毫米。 */
#define OD2_TRAY_OUTWARD_STALL_POSITION_MM 0.5F

/** 板级初始化结果，各资源失败只影响对应能力。 */
typedef struct od2_platform_init_result {
    bool desk_uart;
    bool tray_uart;
    bool limit_gpio;
    bool pressure_adc; /**< 压力膜双路 ADC 已就绪；GPIO16 固定分配给压力膜 A 路。 */
    bool tof_i2c;
} od2_platform_init_result_t;

#endif /* !OD2_PLATFORM_BOARD_H */
