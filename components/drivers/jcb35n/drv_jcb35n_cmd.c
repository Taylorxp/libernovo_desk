/**
 * @file drv_jcb35n_cmd.c
 * @brief JCB35N UART 命令发送与状态轮询传输。
 *
 * 协议帧构造和解析位于本设备的私有 protocol/ 内，
 * 本文件只做 UART IO 胶水（2026-10-22 提炼后）。
 */

#include "drv_jcb35n_desk.h"
#include "jcb35n_proto.h"

#include "bsp_desk.h"

#include <stddef.h>
#include <string.h>

/** 初始化成功标志，仅本文件访问。 */
static bool    desk_rdy_ = false;
static uint8_t rx_pending_[32];
static size_t  rx_pending_sz_;
static bool    rx_boundary_pending_; /**< 丢弃失败时阻断反馈，直到成功建立新 RX 边界。 */

/**
 * @brief 构造并发送一条 JCB35N 命令帧。
 * @param cmd 协议命令。
 * @param param 命令参数。
 * @return 发送成功时返回 true。
 */
static bool send_cmd(jcb35n_proto_cmd_t cmd, uint16_t param)
{
    if (!desk_rdy_) {
        return false;
    }
    uint8_t       frm[JCB35N_PROTO_MAX_FRM_SZ] = { 0U };
    const uint8_t frm_sz                       = jcb35n_proto_build_cmd_frm(cmd, param, frm, (uint8_t)sizeof(frm));
    return frm_sz != 0U && bsp_desk_write(frm, frm_sz);
}

bool drv_jcb35n_desk_init(void)
{
    if (desk_rdy_) {
        return true;
    }
    desk_rdy_            = bsp_desk_init();
    rx_pending_sz_       = 0U;
    rx_boundary_pending_ = false;
    return desk_rdy_;
}

void drv_jcb35n_desk_deinit(void)
{
    if (!desk_rdy_) {
        return;
    }
    (void)drv_jcb35n_desk_stop();
    bsp_desk_deinit();
    desk_rdy_            = false;
    rx_pending_sz_       = 0U;
    rx_boundary_pending_ = false;
}

bool drv_jcb35n_desk_move_up(void)
{
    return send_cmd(JCB35N_PROTO_CMD_MOVE_UP, 0U);
}

bool drv_jcb35n_desk_move_down(void)
{
    return send_cmd(JCB35N_PROTO_CMD_MOVE_DOWN, 0U);
}

/** @brief STOP 必须先派发，再同时清空 UART 积压与协议半帧；失败时禁止复用旧反馈。 */
static bool stop_and_discard_rx(jcb35n_proto_cmd_t cmd)
{
    if (!desk_rdy_)
        return false;
    const bool sent      = send_cmd(cmd, 0U);
    rx_pending_sz_       = 0U;
    rx_boundary_pending_ = !bsp_desk_discard_rx();
    return sent && !rx_boundary_pending_;
}

bool drv_jcb35n_desk_stop(void)
{
    return stop_and_discard_rx(JCB35N_PROTO_CMD_STOP);
}

bool drv_jcb35n_desk_emergency_stop(void)
{
    return stop_and_discard_rx(JCB35N_PROTO_CMD_EMERGENCY_STOP);
}

bool drv_jcb35n_desk_move_to_height(uint16_t height_mm)
{
    return send_cmd(JCB35N_PROTO_CMD_MOVE_TO_HEIGHT, height_mm);
}

bool drv_jcb35n_desk_save_memory(uint8_t slot)
{
    return send_cmd(JCB35N_PROTO_CMD_SAVE_MEMORY, slot);
}

bool drv_jcb35n_desk_run_memory(uint8_t slot)
{
    return send_cmd(JCB35N_PROTO_CMD_RUN_MEMORY, slot);
}

bool drv_jcb35n_desk_set_spd_limit(uint8_t type)
{
    return send_cmd(JCB35N_PROTO_CMD_SET_SPD_LIMIT, type);
}

bool drv_jcb35n_desk_set_run_spd(uint8_t type)
{
    return send_cmd(JCB35N_PROTO_CMD_SET_RUN_SPD, type);
}

/* 遇阻回退为无参数命令，发送后由控制器内部完成反向回退。 */
bool drv_jcb35n_desk_obstacle_retract(void)
{
    return send_cmd(JCB35N_PROTO_CMD_OBSTACLE_RETRACT, 0U);
}

bool drv_jcb35n_desk_query_sts(void)
{
    return send_cmd(JCB35N_PROTO_CMD_QUERY_STS, 0U);
}

bool drv_jcb35n_desk_poll_sts(drv_jcb35n_sts_t *sts)
{
    if (!desk_rdy_ || sts == NULL) {
        return false;
    }

    *sts = (drv_jcb35n_sts_t){ 0 };
    if (rx_boundary_pending_) {
        rx_pending_sz_       = 0U;
        rx_boundary_pending_ = !bsp_desk_discard_rx();
        return false;
    }

    size_t received_sz = 0U;
    if (rx_pending_sz_ < sizeof(rx_pending_) &&
        bsp_desk_read(rx_pending_ + rx_pending_sz_, sizeof(rx_pending_) - rx_pending_sz_, &received_sz)) {
        rx_pending_sz_ += received_sz;
    }
    bool received = false;
    *sts          = (drv_jcb35n_sts_t){ 0 };
    while (rx_pending_sz_ > 0U) {
        uint8_t                        consumed = 0U;
        drv_jcb35n_sts_t               parsed   = { 0 };
        const jcb35n_proto_parse_res_t res =
            jcb35n_proto_parse_resp(rx_pending_, (uint8_t)rx_pending_sz_, &consumed, &parsed);
        if (res == JCB35N_PROTO_PARSE_INCOMPLETE || consumed == 0U) {
            if (rx_pending_sz_ == sizeof(rx_pending_)) {
                memmove(rx_pending_, rx_pending_ + 1U, --rx_pending_sz_);
                continue;
            }
            break;
        }
        rx_pending_sz_ -= consumed;
        memmove(rx_pending_, rx_pending_ + consumed, rx_pending_sz_);
        if (res == JCB35N_PROTO_PARSE_DONE) {
            received = true;
            if (parsed.height_valid) {
                sts->height_valid   = true;
                sts->curr_height_mm = parsed.curr_height_mm;
                sts->memory_flags   = parsed.memory_flags;
            }
            if (parsed.err_valid && (!sts->err_valid || parsed.raw_err != 0U)) {
                sts->err_valid = true;
                sts->raw_err   = parsed.raw_err;
            }
            if (parsed.raw_state != 0U || (!sts->height_valid && !sts->err_valid)) {
                sts->raw_state = parsed.raw_state;
            }
        }
    }
    return received;
}
