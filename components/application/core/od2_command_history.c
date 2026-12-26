/** @file od2_command_history.c @brief 单写者固定环形历史；独立于业务分发、通信路由和持久化。 */
#include "od2_command_history.h"

#include <stdio.h>
#include <string.h>

uint32_t od2_command_history_fingerprint(const od2_command_t *command)
{
    uint32_t hash = 2166136261U;
    uint32_t bits;
    /* 只关联对当前命令有业务影响的策略，诊断来源和 transport ID 仍不进入指纹。 */
    const uint8_t policy =
        command->type == OD2_CMD_DESK_GEAR_RUN    ? command->intent_flags & OD2_INTENT_SUPPRESS_REBROADCAST
        : command->type == OD2_CMD_DESK_GEAR_SAVE ? command->intent_flags & OD2_INTENT_LOCAL_SAVE_INDICATION
                                                  : 0U;
    const uint32_t values[] = {
        (uint32_t)command->type,
        (uint32_t)command->int_value,
        (uint32_t)command->bool_value,
        (uint32_t)policy,
    };

    memcpy(&bits, &command->float_value, sizeof(bits));
    for (size_t index = 0U; index < sizeof(values) / sizeof(values[0]); ++index) {
        hash = (hash ^ values[index]) * 16777619U;
    }
    hash = (hash ^ bits) * 16777619U;
    for (size_t index = 0U; command->request_text[index] != '\0'; ++index) {
        hash = (hash ^ (uint8_t)command->request_text[index]) * 16777619U;
    }
    return hash;
}

control_command_history_entry_t *od2_command_history_find(od2_command_history_t *history, const od2_command_t *command)
{
    if (command->request_text[0] == '\0') {
        return NULL;
    }
    for (size_t index = 0U; index < CONTROL_COMMAND_HISTORY_SIZE; ++index) {
        control_command_history_entry_t *entry = &history->entries[index];

        if (entry->used && entry->source == command->source && strcmp(entry->action_id, command->request_text) == 0) {
            return entry;
        }
    }
    return NULL;
}

void od2_command_history_record(
    od2_command_history_t *history, const od2_command_t *command, od2_status_t error, uint32_t os_error)
{
    control_command_history_entry_t *entry = od2_command_history_find(history, command);

    if (command->request_text[0] == '\0') {
        return;
    }
    /* 只保存第一份实际受理回执，包括失败；重放或终态永远不能替换它。 */
    if (entry != NULL)
        return;

    /* 只有已结束的历史槽可回收，不能让密集的查询/配置请求淘汰活动动作。 */
    for (size_t i = 0U; i < CONTROL_COMMAND_HISTORY_SIZE; ++i) {
        const size_t index = (history->next + i) % CONTROL_COMMAND_HISTORY_SIZE;
        if (!history->entries[index].awaiting_terminal) {
            entry         = &history->entries[index];
            history->next = (index + 1U) % CONTROL_COMMAND_HISTORY_SIZE;
            break;
        }
    }
    if (!entry)
        return;
    *entry = (control_command_history_entry_t){
        .used        = true,
        .source      = command->source,
        .request_id  = command->request_id,
        .fingerprint = od2_command_history_fingerprint(command),
        .action_id   = { 0 },
    };
    (void)snprintf(entry->action_id, sizeof(entry->action_id), "%s", command->request_text);
    entry->error    = error;
    entry->os_error = os_error;
}

void od2_command_history_expect(od2_command_history_t *history, const od2_command_t *command, bool expect)
{
    control_command_history_entry_t *entry = od2_command_history_find(history, command);
    if (entry && entry->request_id == command->request_id &&
        entry->fingerprint == od2_command_history_fingerprint(command) && !entry->terminal_valid)
        entry->awaiting_terminal = expect;
}

void od2_command_history_finish(od2_command_history_t *history, const od2_operation_outcome_t *outcome)
{
    for (size_t i = 0; i < CONTROL_COMMAND_HISTORY_SIZE; ++i) {
        control_command_history_entry_t *entry = &history->entries[i];
        if (entry->used && entry->request_id == outcome->request_id && entry->source == outcome->source &&
            !strcmp(entry->action_id, outcome->action_id)) {
            /* 不为只受理/已拒绝的请求制造终态；已完成的真实终态不可覆盖。 */
            if (!entry->awaiting_terminal || entry->terminal_valid)
                return;
            entry->awaiting_terminal = false;
            entry->terminal_valid    = true;
            entry->terminal          = (od2_command_terminal_t){ .command_type = outcome->command_type,
                                                                 .error        = outcome->error,
                                                                 .os_error     = outcome->os_error,
                                                                 .outcome      = outcome->outcome };
            return;
        }
    }
}
