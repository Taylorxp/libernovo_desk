/** @file app_access_executor.c @brief 执行器端口的单次装配与转发。 */
#include "app_access_executor.h"

#include <stddef.h>

static const app_access_executor_t *executor_;

bool app_access_executor_install(const app_access_executor_t *executor)
{
    if (!executor || !executor->enable || !executor->disable || !executor->kick || (executor_ && executor_ != executor))
        return false;
    executor_ = executor;
    return true;
}

bool app_access_work_enable(app_access_member_t member)
{
    return executor_ && (unsigned)member < APP_ACCESS_MEMBER_COUNT && executor_->enable(member);
}

void app_access_work_disable(app_access_member_t member)
{
    if (executor_ && (unsigned)member < APP_ACCESS_MEMBER_COUNT)
        executor_->disable(member);
}

void app_access_work_kick(app_access_member_t member)
{
    if (executor_ && (unsigned)member < APP_ACCESS_MEMBER_COUNT)
        executor_->kick(member);
}
