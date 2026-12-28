/** @file command_history.h @brief 有界命令历史、动作幂等标识和结果重放。 */
#pragma once

#include "app_events.h"
#include "app_status.h"
#include <stddef.h>

enum {
    CONTROL_COMMAND_HISTORY_SIZE = 8U
};

typedef struct app_command_terminal {
    app_command_type_t    command_type;
    app_status_t          error;
    uint32_t              os_error;
    app_command_outcome_t outcome;
} app_command_terminal_t;

typedef struct control_command_history_entry {
    bool                   used;
    bool                   awaiting_terminal;
    bool                   terminal_valid;
    app_command_source_t   source;
    uint32_t               request_id;
    uint32_t               fingerprint;
    app_status_t           error;
    uint32_t               os_error;
    char                   action_id[APP_REQUEST_ID_BYTES];
    app_command_terminal_t terminal;
} control_command_history_entry_t;

typedef struct command_history {
    control_command_history_entry_t entries[CONTROL_COMMAND_HISTORY_SIZE];
    size_t                          next;
} command_history_t;

uint32_t                         command_history_fingerprint(const app_command_t *command);
control_command_history_entry_t *command_history_find(command_history_t *history, const app_command_t *command);
/** @brief 记录首次实际受理结果，不允许重复记录或终态改写。 */
void command_history_record(
    command_history_t *history, const app_command_t *command, app_status_t error, uint32_t os_error);

/** @brief 保留活动事务，不允许近期开销覆盖未完成的原始动作。 */
void command_history_expect(command_history_t *history, const app_command_t *command, bool expect);
/** @brief 仅为期待终态的原始编号记录一次真实终态供同 action_id 幂等查询。 */
void command_history_finish(command_history_t *history, const operation_outcome_t *outcome);
