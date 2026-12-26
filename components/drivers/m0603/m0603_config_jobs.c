/** @file m0603_config_jobs.c @brief 不可变配置快照在 P3 写入，P7 不调用 Flash。 */
#include "m0603_config_jobs.h"
#include "osal_api.h"
#include <stddef.h>

typedef enum config_job_phase {
    CONFIG_JOB_IDLE,
    CONFIG_JOB_QUEUED,
    CONFIG_JOB_ACTIVE,
    CONFIG_JOB_DONE,
} config_job_phase_t;

static struct {
    config_job_phase_t phase;
    bool               open;
    od2_m0603_config_t snapshot;
    od2_status_t       result;
    void (*wake_)(void);
} job_;
static osal_critical_t lock_ = OSAL_CRITICAL_INITIALIZER;

bool m0603_config_jobs_start(void (*wake)(void))
{
    if (!wake)
        return false;
    osal_critical_enter(&lock_);
    const bool valid = !job_.open && job_.phase == CONFIG_JOB_IDLE;
    if (valid) {
        job_.wake_ = wake;
        job_.open  = true;
    }
    osal_critical_exit(&lock_);
    return valid;
}

void m0603_config_jobs_stop(void)
{
    osal_critical_enter(&lock_);
    /* 生命周期在后台步骤与 P7 退出后调用；不强制中断 SDK。 */
    if (job_.phase != CONFIG_JOB_ACTIVE) {
        job_.open  = false;
        job_.phase = CONFIG_JOB_IDLE;
        job_.wake_ = NULL;
    }
    osal_critical_exit(&lock_);
}

bool m0603_config_jobs_submit(const od2_m0603_config_t *snapshot)
{
    if (!snapshot)
        return false;
    osal_critical_enter(&lock_);
    const bool ok      = job_.open && job_.phase == CONFIG_JOB_IDLE;
    void (*wake)(void) = job_.wake_;
    if (ok) {
        job_.snapshot = *snapshot;
        job_.phase    = CONFIG_JOB_QUEUED;
    }
    osal_critical_exit(&lock_);
    if (ok)
        wake();
    return ok;
}

void m0603_config_jobs_step(uint32_t now_ms)
{
    (void)now_ms;
    osal_critical_enter(&lock_);
    const bool claimed = job_.open && job_.phase == CONFIG_JOB_QUEUED;
    if (claimed)
        job_.phase = CONFIG_JOB_ACTIVE;
    osal_critical_exit(&lock_);
    if (!claimed)
        return;
    /* ACTIVE 时 submit/stop 不会覆盖独占快照，因此无需二次复制或跨 SDK 持锁。 */
    const od2_status_t result = od2_m0603_config_save(&job_.snapshot);
    osal_critical_enter(&lock_);
    job_.result = result;
    job_.phase  = CONFIG_JOB_DONE;
    osal_critical_exit(&lock_);
}

bool m0603_config_jobs_take(od2_status_t *result)
{
    if (!result)
        return false;
    osal_critical_enter(&lock_);
    const bool done = job_.phase == CONFIG_JOB_DONE;
    if (done) {
        *result    = job_.result;
        job_.phase = CONFIG_JOB_IDLE;
    }
    osal_critical_exit(&lock_);
    return done;
}
