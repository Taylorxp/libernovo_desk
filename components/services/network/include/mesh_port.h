/** @file mesh_port.h @brief Mesh 传输端口；不保存产品去重、重发或控制状态。 */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum {
    MESH_PORT_SET_MIN_LENGTH = 7
};
typedef enum mesh_port_event {
    MESH_PORT_PROVISIONED,
    MESH_PORT_RESET
} mesh_port_event_t;
typedef struct mesh_port_reply_token mesh_port_reply_token_t;
/** @brief 当前 SDK 回调借用的入站视图；data 和 reply 均不得保存到回调返回以后。 */
typedef struct mesh_port_packet {
    uint16_t                       source;
    bool                           local;
    const uint8_t                 *data;
    size_t                         length;
    const mesh_port_reply_token_t *reply;
} mesh_port_packet_t;
typedef struct mesh_port_callbacks {
    void (*received)(const mesh_port_packet_t *packet);
    void (*provisioning)(mesh_port_event_t event);
    void (*configured)(void);
} mesh_port_callbacks_t;

/** @brief 注册静态回调并初始化单元素节点；uuid、oob 和回调表持续有效。返回原始平台错误或 0。 */
int mesh_port_start(uint8_t uuid[16], uint8_t oob[16], const mesh_port_callbacks_t *handlers);
/** @brief 停止节点，不擦除持久配置。 */
void mesh_port_stop(void);
/** @brief 获取持久配网状态。 */
bool mesh_port_provisioned(void);
/** @brief 获取模型的首个绑定密钥索引；未绑定返回 false。 */
bool mesh_port_app_key(uint16_t *index);
/** @brief 设置未配网设备名称，不更改 Direct 广播名称。 */
int mesh_port_set_name(const char *name);
/** @brief 启用 PB-ADV 与 PB-GATT。 */
int mesh_port_enable_provisioning(void);
/** @brief 只暂停 PB-ADV。 */
int mesh_port_pause_adv(void);
/** @brief 提交本地退网；成功提交不等于已完成。 */
int mesh_port_reset(void);
/** @brief 使用入站上下文同步提交状态回复，不跨回调保存 SDK 指针。 */
int mesh_port_reply(const mesh_port_packet_t *rx, uint8_t *data, size_t length);
/** @brief 在保留的网络上下文提交一份广播载荷，不在端口重试。 */
int mesh_port_broadcast(uint16_t app_index, uint8_t *data, size_t length);
