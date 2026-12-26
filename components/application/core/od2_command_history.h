/** @file od2_command_history.h @brief 有界命令历史、动作幂等标识和结果重放。 */
#pragma once

#include "od2_events.h"
#include "od2_status.h"
#include <stddef.h>

enum {
    CONTROL_COMMAND_HISTORY_SIZE = 8U
};

typedef struct od2_command_terminal {
    od2_command_type_t    command_type;
    od2_status_t          error;
    uint32_t              os_error;
    od2_command_outcome_t outcome;
} od2_command_terminal_t;

typedef struct control_command_history_entry {
    bool                   used;
    bool                   awaiting_terminal;
    bool                   terminal_valid;
    od2_command_source_t   source;
    uint32_t               request_id;
    uint32_t               fingerprint;
    od2_status_t           error;
    uint32_t               os_error;
    char                   action_id[OD2_REQUEST_ID_BYTES];
    od2_command_terminal_t terminal;
} control_command_history_entry_t;

typedef struct od2_command_history {
    control_command_history_entry_t entries[CONTROL_COMMAND_HISTORY_SIZE];
    size_t                          next;
} od2_command_history_t;

uint32_t                         od2_command_history_fingerprint(const od2_command_t *command);
control_command_history_entry_t *od2_command_history_find(od2_command_history_t *history, const od2_command_t *command);
void                             od2_command_history_record(
                                od2_command_history_t *history, const od2_command_t *command, od2_status_t error, uint32_t os_error);

/** @brief 保留活动事务，不允许近期开销覆盖未完成的原始动作。 */
void od2_command_history_expect(od2_command_history_t *history, const od2_command_t *command, bool expect);
/** @brief 按原始本地编号记录真实终态供同 action_id 幂等查询。 */
void od2_command_history_finish(od2_command_history_t *history, const od2_operation_outcome_t *outcome);
