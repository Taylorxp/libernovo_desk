/**
 * @file jcb35n_proto.h
 * @brief JCB35N 升降桌 UART 命令帧协议编解码（纯协议逻辑，零 IDF 依赖）。
 *
 * 从 app_drivers/desk/jcb35n_desk 提炼（2026-10-22）：命令帧构造、校验和与
 * 响应流同步/校验/解码与 UART 传输无关，下沉为共享协议编解码组件，准入标准
 * 见 ARCHITECTURE.zh.md（零 IDF 依赖、host 可直编译、不得反向依赖）。
 * UART 收发等传输胶水留在驱动层 drv_jcb35n_cmd.c。
 */

#ifndef JCB35N_PROTO_H
#define JCB35N_PROTO_H

#include <stdbool.h>
#include <stdint.h>

/** @brief 命令帧最大长度（bytes）。 */
#define JCB35N_PROTO_MAX_FRM_SZ 16U

/**
 * @brief JCB35N 命令类型。
 */
typedef enum jcb35n_proto_cmd {
    JCB35N_PROTO_CMD_QUERY_STS = 0,  /**< 查询状态。 */
    JCB35N_PROTO_CMD_MOVE_UP,        /**< 上升。 */
    JCB35N_PROTO_CMD_MOVE_DOWN,      /**< 下降。 */
    JCB35N_PROTO_CMD_STOP,           /**< 停止。 */
    JCB35N_PROTO_CMD_EMERGENCY_STOP, /**< 急停。 */
    JCB35N_PROTO_CMD_MOVE_TO_HEIGHT, /**< 移动到指定高度（参数为高度毫米）。 */
    JCB35N_PROTO_CMD_SAVE_MEMORY,    /**< 保存记忆位（参数为槽位）。 */
    JCB35N_PROTO_CMD_RUN_MEMORY,     /**< 运行到记忆位（参数为槽位）。 */
    JCB35N_PROTO_CMD_SET_SPD_LIMIT,  /**< 设置速度上限（参数为 Type 字节 0-255）。 */
    JCB35N_PROTO_CMD_SET_RUN_SPD,    /**< 设置运行速度（参数为 Type 字节 0-255）。 */
    JCB35N_PROTO_CMD_OBSTACLE_RETRACT, /**< 执行遇阻回退（无参数，仅立柱运行时生效）。 */
} jcb35n_proto_cmd_t;

/**
 * @brief 响应解析结果。
 */
typedef enum jcb35n_proto_parse_res {
    JCB35N_PROTO_PARSE_INCOMPLETE = 0, /**< 帧不完整，继续接收。 */
    JCB35N_PROTO_PARSE_SKIPPED,        /**< 跳过无关字节。 */
    JCB35N_PROTO_PARSE_DONE,           /**< 完整帧已解析。 */
} jcb35n_proto_parse_res_t;

/**
 * @brief 从一帧合法 JCB35N 响应解码出的原始字段。
 */
typedef struct jcb35n_proto_sts {
    bool    height_valid;   /**< 本帧含高度与记忆位字段。 */
    bool    err_valid;      /**< 本帧含错误字段。 */
    int32_t curr_height_mm; /**< 当前桌面高度（mm）。 */
    uint8_t memory_flags;   /**< 高度响应中的记忆位标志。 */
    uint8_t raw_state;      /**< 未识别的响应功能码。 */
    uint8_t raw_err;        /**< 错误响应中的错误码。 */
} jcb35n_proto_sts_t;

/**
 * @brief 构造 JCB35N 命令帧。
 *
 * @param cmd 命令类型。
 * @param param 命令参数（高度毫米或记忆槽位，无参数命令填 0）。
 * @param frm 输出帧缓存。
 * @param capacity 帧缓存容量（bytes）。
 * @return 帧长度（bytes）；参数无效或缓存不足返回 0。
 */
uint8_t jcb35n_proto_build_cmd_frm(jcb35n_proto_cmd_t cmd, uint16_t param, uint8_t *frm, uint8_t capacity);

/**
 * @brief 从接收缓冲解析一帧 JCB35N 响应。
 *
 * @param dat 接收缓冲。
 * @param size 接收缓冲内有效字节数。
 * @param consumed 成功时写入本次消费的字节数。
 * @param sts 完整帧解码后的原始状态输出。
 * @return 解析结果（不完整 / 跳过 / 完整帧）。
 */
jcb35n_proto_parse_res_t
jcb35n_proto_parse_resp(const uint8_t *dat, uint8_t size, uint8_t *consumed, jcb35n_proto_sts_t *sts);

#endif /* JCB35N_PROTO_H */
