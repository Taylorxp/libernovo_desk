/** @file od2_command_history.h @brief 有界命令历史、动作幂等标识和结果重放。 */
#pragma once

#include "od2_command_contract.h"
#include "od2_status.h"
#include <stddef.h>

enum {
    CONTROL_COMMAND_HISTORY_SIZE = 8U
};

typedef struct control_command_history_entry {
    bool                 used;
    od2_command_source_t source;
    uint32_t             request_id;
    uint32_t             fingerprint;
    od2_status_t         error;
    uint32_t             os_error;
    char                 action_id[OD2_REQUEST_ID_BYTES];
} control_command_history_entry_t;

typedef struct od2_command_history {
    control_command_history_entry_t entries[CONTROL_COMMAND_HISTORY_SIZE];
    size_t                          next;
} od2_command_history_t;

uint32_t                         od2_command_history_fingerprint(const od2_command_t *command);
control_command_history_entry_t *od2_command_history_find(od2_command_history_t *history, const od2_command_t *command);
void                             od2_command_history_record(
                                od2_command_history_t *history, const od2_command_t *command, od2_status_t error, uint32_t os_error);
