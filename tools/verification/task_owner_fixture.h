/* Link the production manifest to explicitly simulated lifecycle callbacks in isolated owner tests.
 * The real callbacks are separately linked and checked by the boot phase test. Not firmware source. */
#include <assert.h>
#include "od2_task_owners.h"
#ifndef OD2_FIXTURE_START
#define OD2_FIXTURE_START(worker) ((void)(worker), assert(!"unexpected owner start"), OD2_ERR_INVALID_STATE)
#define OD2_FIXTURE_STOP(worker) ((void)(worker), assert(!"unexpected owner stop"), false)
#define OD2_FIXTURE_CAN_STOP(worker) ((void)(worker), assert(!"unexpected owner preflight"), false)
#endif
#define START(name) od2_status_t od2_task_owner_start_##name(const osal_worker_t *worker){return OD2_FIXTURE_START(worker);}
#define STOP(name) bool od2_task_owner_stop_##name(const osal_worker_t *worker){return OD2_FIXTURE_STOP(worker);}
START(fast) START(background) START(motor) START(control) START(tof) START(usb)
STOP(motor) STOP(control) STOP(tof) STOP(usb)
#ifndef OD2_TEST_REAL_POOLS
bool od2_work_pool_attach_access(void){return true;}
bool od2_work_pool_can_stop(const osal_worker_t *worker){return OD2_FIXTURE_CAN_STOP(worker);}
bool od2_work_pool_request_stop(const osal_worker_t *worker){return OD2_FIXTURE_STOP(worker);}
#endif
#ifndef OD2_FIXTURE_RELEASE
#define OD2_FIXTURE_RELEASE(worker) ((void)(worker))
#endif
#define RELEASE(name) void od2_task_owner_release_##name(const osal_worker_t *worker){OD2_FIXTURE_RELEASE(worker);}
RELEASE(motor) RELEASE(control) RELEASE(tof) RELEASE(usb)
void od2_task_owner_report(const osal_worker_t *w, od2_status_t result){(void)w;(void)result;}
#undef RELEASE
#undef START
#undef STOP

#ifndef OD2_FIXTURE_CLOSE_GROUP
#define OD2_FIXTURE_CLOSE_GROUP(group) ((void)(group))
#endif
void od2_task_owner_close_group(od2_task_group_t group){OD2_FIXTURE_CLOSE_GROUP(group);}
