/** @file m0603_link_mailbox.h @brief 通信所有者的有界指令准入和停止屏障。 */
#pragma once

#include "od2_m0603_link.h"

typedef enum link_command_type {
    LINK_COMMAND_NONE = 0,
    LINK_COMMAND_TARGET,
    LINK_COMMAND_MOTION,
    LINK_COMMAND_SPEED,
    LINK_COMMAND_HOME,
    LINK_COMMAND_STOP,
    LINK_COMMAND_EMERGENCY_STOP,
    LINK_COMMAND_CLEAR_FAULT,
    LINK_COMMAND_SPEED_PI_SET,
    LINK_COMMAND_SPEED_PI_RESET,
    LINK_COMMAND_CONFIG_SET,
    LINK_COMMAND_CONFIG_RESET,
    LINK_COMMAND_CONFIG_SAVE,
} link_command_type_t;

typedef struct link_command {
    link_command_type_t        type;
    float                      value;
    uint32_t                   unsigned_value;
    int32_t                    signed_value;
    uint8_t                    index;
    bool                       flag;
    od2_m0603_motion_request_t motion; /**< 目标和减速曲线整体复制，生命周期属于邮箱。 */
} link_command_t;

typedef struct m0603_link_mailbox {
    link_command_t normal;
    link_command_t urgent;
    bool           stop_active;
} m0603_link_mailbox_t;

/** @brief 调用者持锁。停止保留独立槽，其它事务不得覆盖。 */
od2_status_t m0603_link_mailbox_submit(m0603_link_mailbox_t *mailbox, const link_command_t *command, bool urgent);
/** @brief 调用者持锁。急停优先；only_stop 时不领取普通事务。 */
link_command_t m0603_link_mailbox_take(m0603_link_mailbox_t *mailbox, bool only_stop);
/** @brief 调用者持锁。完成实际停止轮询后解除准入屏障。 */
void m0603_link_mailbox_finish_stop(m0603_link_mailbox_t *mailbox);
