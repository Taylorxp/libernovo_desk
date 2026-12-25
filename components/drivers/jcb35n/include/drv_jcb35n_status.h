/**
 * @file drv_jcb35n_status.h
 * @brief 设备对上层公开的反馈值；不暴露命令编码和帧解析 API。
 */
#ifndef DRV_JCB35N_STATUS_H
#define DRV_JCB35N_STATUS_H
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
#endif /* !DRV_JCB35N_STATUS_H */
