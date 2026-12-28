/* Link the production manifest to explicitly simulated lifecycle callbacks in isolated owner tests.
 * The real callbacks are separately linked and checked by the boot phase test. Not firmware source. */
#include <assert.h>
#include "app_task_owners.h"
#ifndef APP_FIXTURE_START
#define APP_FIXTURE_START(worker) ((void)(worker), assert(!"unexpected owner start"), APP_ERR_INVALID_STATE)
#define APP_FIXTURE_STOP(worker) ((void)(worker), assert(!"unexpected owner stop"), false)
#define APP_FIXTURE_CAN_STOP(worker) ((void)(worker), assert(!"unexpected owner preflight"), false)
#endif
#define START(name) app_status_t app_task_owner_start_##name(const osal_worker_t *worker){return APP_FIXTURE_START(worker);}
#define STOP(name) bool app_task_owner_stop_##name(const osal_worker_t *worker){return APP_FIXTURE_STOP(worker);}
START(fast) START(background) START(motor) START(control) START(tof) START(usb)
STOP(motor) STOP(control) STOP(tof) STOP(usb)
#ifndef APP_TEST_REAL_POOLS
bool app_work_pool_attach_access(void){return true;}
bool app_work_pool_can_stop(const osal_worker_t *worker){return APP_FIXTURE_CAN_STOP(worker);}
bool app_work_pool_request_stop(const osal_worker_t *worker){return APP_FIXTURE_STOP(worker);}
#endif
#ifndef APP_FIXTURE_RELEASE
#define APP_FIXTURE_RELEASE(worker) ((void)(worker))
#endif
#define RELEASE(name) void app_task_owner_release_##name(const osal_worker_t *worker){APP_FIXTURE_RELEASE(worker);}
RELEASE(motor) RELEASE(control) RELEASE(tof) RELEASE(usb)
void app_task_owner_report(const osal_worker_t *w, app_status_t result){(void)w;(void)result;}
#undef RELEASE
#undef START
#undef STOP

#ifndef APP_FIXTURE_CLOSE_GROUP
#define APP_FIXTURE_CLOSE_GROUP(group) ((void)(group))
#endif
void app_task_owner_close_group(app_task_group_t group){APP_FIXTURE_CLOSE_GROUP(group);}
