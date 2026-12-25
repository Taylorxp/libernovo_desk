/**
 * @file bsp_resource_state.h
 * @brief 资源 BSP 的固定生命周期状态。
 */

#ifndef OD2_PLATFORM_BSP_RESOURCE_STATE_H
#define OD2_PLATFORM_BSP_RESOURCE_STATE_H

#include <stdint.h>

/** UART/I2C 固定资源的最小生命周期状态。 */
typedef enum bsp_resource_state {
    BSP_RESOURCE_STATE_IDLE = 0,        /**< 未安装，可初始化。 */
    BSP_RESOURCE_STATE_RDY,             /**< 已安装，可执行运行期 I/O。 */
    BSP_RESOURCE_STATE_CLEANUP_PENDING, /**< 删除失败，下一次初始化前必须先重试清理。 */
} bsp_resource_state_t;

#endif /* !OD2_PLATFORM_BSP_RESOURCE_STATE_H */
