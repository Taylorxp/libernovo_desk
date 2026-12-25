/**
 * @file jcb35n_proto_frm.c
 * @brief JCB35N 命令帧构造与校验和。
 */

#include "jcb35n_proto.h"

#include <stdbool.h>
#include <stddef.h>

#define JCB35N_PROTO_HEADER_FIRST  0xF1U /**< 命令帧头第一字节。 */
#define JCB35N_PROTO_HEADER_SECOND 0xF1U /**< 命令帧头第二字节。 */
#define JCB35N_PROTO_FRM_TAIL      0x7EU /**< 命令帧尾。 */

#define JCB35N_PROTO_FUNCTION_QUERY_STS        0x07U /**< 查询状态功能码。 */
#define JCB35N_PROTO_FUNCTION_MOVE_UP          0x01U /**< 上升功能码。 */
#define JCB35N_PROTO_FUNCTION_MOVE_DOWN        0x02U /**< 下降功能码。 */
#define JCB35N_PROTO_FUNCTION_STOP             0x0AU /**< 停止功能码。 */
#define JCB35N_PROTO_FUNCTION_EMERGENCY_STOP   0x2BU /**< 急停功能码。 */
#define JCB35N_PROTO_FUNCTION_MOVE_TO_HEIGHT   0x1BU /**< 移动到指定高度功能码。 */
#define JCB35N_PROTO_FUNCTION_SET_SPD_LIMIT    0x13U /**< 设置速度上限功能码。 */
#define JCB35N_PROTO_FUNCTION_SET_RUN_SPD      0x67U /**< 设置运行速度功能码。 */
#define JCB35N_PROTO_FUNCTION_OBSTACLE_RETRACT 0x68U /**< 执行遇阻回退功能码。 */

/** 保存记忆位功能码表，下标为槽位 1-4。 */
static const uint8_t JCB35N_PROTO_SAVE_MEMORY_FUNCTIONS[] = {
    0x03U,
    0x04U,
    0x25U,
    0x26U,
};

/** 运行记忆位功能码表，下标为槽位 1-4。 */
static const uint8_t JCB35N_PROTO_RUN_MEMORY_FUNCTIONS[] = {
    0x05U,
    0x06U,
    0x27U,
    0x28U,
};

/**
 * @brief 将记忆位槽号映射为 JCB35N 功能码。
 * @param slot 槽号，范围 1 到 4。
 * @param save 是否为保存操作。
 * @return 功能码；槽号无效返回 0。
 */
static uint8_t memory_function(uint8_t slot, bool save)
{
    if (slot < 1U || slot > 4U) {
        return 0U;
    }
    return save ? JCB35N_PROTO_SAVE_MEMORY_FUNCTIONS[slot - 1U] : JCB35N_PROTO_RUN_MEMORY_FUNCTIONS[slot - 1U];
}

/**
 * @brief 将协议命令映射为 JCB35N 功能码。
 * @param cmd 协议命令。
 * @param param 命令参数。
 * @return 功能码；不支持命令返回 0。
 */
static uint8_t cmd_function(jcb35n_proto_cmd_t cmd, uint16_t param)
{
    switch (cmd) {
    case JCB35N_PROTO_CMD_QUERY_STS:
        return JCB35N_PROTO_FUNCTION_QUERY_STS;
    case JCB35N_PROTO_CMD_MOVE_UP:
        return JCB35N_PROTO_FUNCTION_MOVE_UP;
    case JCB35N_PROTO_CMD_MOVE_DOWN:
        return JCB35N_PROTO_FUNCTION_MOVE_DOWN;
    case JCB35N_PROTO_CMD_STOP:
        return JCB35N_PROTO_FUNCTION_STOP;
    case JCB35N_PROTO_CMD_EMERGENCY_STOP:
        return JCB35N_PROTO_FUNCTION_EMERGENCY_STOP;
    case JCB35N_PROTO_CMD_MOVE_TO_HEIGHT:
        return JCB35N_PROTO_FUNCTION_MOVE_TO_HEIGHT;
    case JCB35N_PROTO_CMD_SAVE_MEMORY:
        return memory_function((uint8_t)param, true);
    case JCB35N_PROTO_CMD_RUN_MEMORY:
        return memory_function((uint8_t)param, false);
    case JCB35N_PROTO_CMD_SET_SPD_LIMIT:
        return JCB35N_PROTO_FUNCTION_SET_SPD_LIMIT;
    case JCB35N_PROTO_CMD_SET_RUN_SPD:
        return JCB35N_PROTO_FUNCTION_SET_RUN_SPD;
    case JCB35N_PROTO_CMD_OBSTACLE_RETRACT:
        return JCB35N_PROTO_FUNCTION_OBSTACLE_RETRACT;
    }
    return 0U;
}

/**
 * @brief 计算 JCB35N 命令帧校验和。
 * @param function 功能码。
 * @param payload 载荷。
 * @param payload_sz 载荷字节数。
 * @return 8 位累加和。
 */
static uint8_t chksum(uint8_t function, const uint8_t *payload, uint8_t payload_sz)
{
    uint8_t sum = (uint8_t)(function + payload_sz);
    for (uint8_t idx = 0U; idx < payload_sz; ++idx) {
        sum = (uint8_t)(sum + payload[idx]);
    }
    return sum;
}

uint8_t jcb35n_proto_build_cmd_frm(jcb35n_proto_cmd_t cmd, uint16_t param, uint8_t *frm, uint8_t capacity)
{
    const uint8_t function = cmd_function(cmd, param);
    if (frm == NULL || function == 0U) {
        return 0U;
    }

    const bool    has_height = cmd == JCB35N_PROTO_CMD_MOVE_TO_HEIGHT;
    const bool    has_type   = cmd == JCB35N_PROTO_CMD_SET_SPD_LIMIT || cmd == JCB35N_PROTO_CMD_SET_RUN_SPD;
    const uint8_t payload_sz = has_height ? 2U : (has_type ? 1U : 0U);
    const uint8_t frm_sz     = (uint8_t)(payload_sz + 6U);
    if (capacity < frm_sz) {
        return 0U;
    }

    uint8_t payload[2] = { 0U };
    if (has_height) {
        payload[0] = (uint8_t)((param >> 8U) & 0xFFU);
        payload[1] = (uint8_t)(param & 0xFFU);
    } else if (has_type) {
        payload[0] = (uint8_t)(param & 0xFFU);
    }

    frm[0] = JCB35N_PROTO_HEADER_FIRST;
    frm[1] = JCB35N_PROTO_HEADER_SECOND;
    frm[2] = function;
    frm[3] = payload_sz;
    for (uint8_t idx = 0U; idx < payload_sz; ++idx) {
        frm[4U + idx] = payload[idx];
    }
    frm[frm_sz - 2U] = chksum(function, payload, payload_sz);
    frm[frm_sz - 1U] = JCB35N_PROTO_FRM_TAIL;
    return frm_sz;
}
