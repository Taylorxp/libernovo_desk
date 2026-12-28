/** @file m0603_link_mailbox.c @brief 最新目标与不可覆盖事务分离，停止优先且不能被清故障覆盖。 */
#include "m0603_link_mailbox.h"

/** @brief 只有可能重新驱动电机的旧意图被停止作废。 */
static bool motion_intent(link_command_type_t type)
{
    return type == LINK_COMMAND_TARGET || type == LINK_COMMAND_MOTION || type == LINK_COMMAND_HOME;
}

/** @brief 只有同类目标、同一随动周期可替换；配置、回零、维护一律不可覆盖。 */
static bool can_replace(const link_command_t *old, const link_command_t *next)
{
    return (old->type == LINK_COMMAND_TARGET && next->type == LINK_COMMAND_TARGET) ||
           (old->type == LINK_COMMAND_MOTION && next->type == LINK_COMMAND_MOTION &&
            old->motion.cycle_id == next->motion.cycle_id);
}

app_status_t m0603_link_mailbox_submit(m0603_link_mailbox_t *mailbox, const link_command_t *command, bool urgent)
{
    if (urgent) {
        if (command->type != LINK_COMMAND_STOP && command->type != LINK_COMMAND_EMERGENCY_STOP)
            return APP_ERR_INVALID_ARG;
        /* 普通停车不能降级已经等待执行的紧急停车。 */
        if (mailbox->urgent.type != LINK_COMMAND_EMERGENCY_STOP)
            mailbox->urgent = *command;
        if (motion_intent(mailbox->normal.type))
            mailbox->normal = (link_command_t){ 0 };
        return APP_OK;
    }
    if (mailbox->stop_active || mailbox->urgent.type != LINK_COMMAND_NONE)
        return APP_ERR_INVALID_STATE;
    if (mailbox->normal.type != LINK_COMMAND_NONE && !can_replace(&mailbox->normal, command))
        return APP_ERR_NOT_FINISHED;
    mailbox->normal = *command;
    return APP_OK;
}

link_command_t m0603_link_mailbox_take(m0603_link_mailbox_t *mailbox, bool only_stop)
{
    if (!mailbox->stop_active && mailbox->urgent.type != LINK_COMMAND_NONE) {
        const link_command_t command = mailbox->urgent;
        mailbox->urgent              = (link_command_t){ 0 };
        mailbox->stop_active         = true;
        return command;
    }
    if (only_stop || mailbox->stop_active)
        return (link_command_t){ 0 };
    const link_command_t command = mailbox->normal;
    mailbox->normal              = (link_command_t){ 0 };
    return command;
}

void m0603_link_mailbox_finish_stop(m0603_link_mailbox_t *mailbox)
{
    mailbox->stop_active = false;
}
