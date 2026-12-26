/** @file od2_access_executor.c @brief 执行器端口的单次装配与转发。 */
#include "od2_access_executor.h"

#include <stddef.h>

static const od2_access_executor_t *executor_;

bool od2_access_executor_install(const od2_access_executor_t *executor)
{
    if (!executor || !executor->enable || !executor->disable || !executor->kick || (executor_ && executor_ != executor))
        return false;
    executor_ = executor;
    return true;
}

bool od2_access_work_enable(od2_access_member_t member)
{
    return executor_ && (unsigned)member < OD2_ACCESS_MEMBER_COUNT && executor_->enable(member);
}

void od2_access_work_disable(od2_access_member_t member)
{
    if (executor_ && (unsigned)member < OD2_ACCESS_MEMBER_COUNT)
        executor_->disable(member);
}

void od2_access_work_kick(od2_access_member_t member)
{
    if (executor_ && (unsigned)member < OD2_ACCESS_MEMBER_COUNT)
        executor_->kick(member);
}
