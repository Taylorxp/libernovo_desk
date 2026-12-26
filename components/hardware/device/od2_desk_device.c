/**
 * @file od2_desk_device.c
 * @brief 将具体升降桌命令、反馈转换成通用设备契约。
 */
#include "od2_device_adapters.h"

#include "drv_jcb35n_desk.h"

/** @brief 将设备输出转换为 JCB35N 调用；只在控制上下文执行。 */
static bool prv_send(od2_desk_output_kind_t kind, uint16_t value)
{
    switch (kind) {
    case OD2_DESK_OUTPUT_UP:
        return drv_jcb35n_desk_move_up();
    case OD2_DESK_OUTPUT_DOWN:
        return drv_jcb35n_desk_move_down();
    case OD2_DESK_OUTPUT_STOP:
        return drv_jcb35n_desk_stop();
    case OD2_DESK_OUTPUT_EMERGENCY_STOP:
        return drv_jcb35n_desk_emergency_stop();
    case OD2_DESK_OUTPUT_HEIGHT:
        return drv_jcb35n_desk_move_to_height(value);
    case OD2_DESK_OUTPUT_MEMORY_RUN:
        return drv_jcb35n_desk_run_memory((uint8_t)value);
    case OD2_DESK_OUTPUT_MEMORY_SAVE:
        return drv_jcb35n_desk_save_memory((uint8_t)value);
    case OD2_DESK_OUTPUT_SPEED_LIMIT:
        return drv_jcb35n_desk_set_spd_limit((uint8_t)value);
    case OD2_DESK_OUTPUT_RUN_SPEED:
        return drv_jcb35n_desk_set_run_spd((uint8_t)value);
    case OD2_DESK_OUTPUT_OBSTACLE_RETRACT:
        return drv_jcb35n_desk_obstacle_retract();
    case OD2_DESK_OUTPUT_QUERY:
        return drv_jcb35n_desk_query_sts();
    }
    return false;
}

/** @brief 复制真实反馈，不向业务暴露原始帧结构。 */
static bool prv_poll(od2_desk_feedback_t *feedback)
{
    drv_jcb35n_sts_t raw = { 0 };
    if (!feedback || !drv_jcb35n_desk_poll_sts(&raw))
        return false;
    *feedback = (od2_desk_feedback_t){
        .height_valid = raw.height_valid,
        .error_valid  = raw.err_valid,
        .height_mm    = raw.curr_height_mm,
        .error_code   = raw.raw_err,
    };
    return true;
}

static const od2_desk_port_t port_ = {
    .start = drv_jcb35n_desk_init,
    .stop  = drv_jcb35n_desk_deinit,
    .send  = prv_send,
    .poll  = prv_poll,
};

/** @copydoc od2_desk_device */
const od2_desk_port_t *od2_desk_device(void)
{
    return &port_;
}
