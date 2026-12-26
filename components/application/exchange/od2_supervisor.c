/** @file od2_supervisor.c @brief 步骤证据及组件聚合，历史错误不被无关成功覆盖。 */
#include "od2_supervisor.h"
#include "app_log.h"
#include "od2_events.h"
#include "od2_exchange.h"
#include "osal_api.h"

typedef struct boot_spec {
    const char *name;
    uint16_t    components;
} boot_spec_t;
#define COMPONENT(id) (UINT16_C(1) << OD2_COMPONENT_##id)
/* UART 预检保留首错；DESK 当前状态以实际服务重试/初始化结果为准。 */
static const boot_spec_t specs_[OD2_BOOT_STEP_COUNT] = {
    [OD2_BOOT_TASK_TABLE]        = { "task_table",        COMPONENT(SYSTEM)                                },
    [OD2_BOOT_CONSOLE_TRANSPORT] = { "console_transport", COMPONENT(SYSTEM)                                },
    [OD2_BOOT_EXCHANGE]          = { "exchange",          COMPONENT(SYSTEM)                                },
    [OD2_BOOT_FAST_POOL]         = { "fast_pool",         COMPONENT(SYSTEM)                                },
    [OD2_BOOT_SLOW_POOL]         = { "slow_pool",         COMPONENT(SYSTEM)                                },
    [OD2_BOOT_STORAGE]           = { "storage",           COMPONENT(STORAGE)                               },
    [OD2_BOOT_PLATFORM]          = { "platform",          COMPONENT(PLATFORM)                              },
    [OD2_BOOT_DESK_UART]         = { "desk_uart",         0U                                               },
    [OD2_BOOT_TRAY_UART]         = { "tray_uart",         0U                                               },
    [OD2_BOOT_TRAY_BRIDGE]       = { "tray_bridge",       0U                                               },
    [OD2_BOOT_LIMIT_GPIO]        = { "limit_gpio",        0U                                               },
    [OD2_BOOT_PRESSURE_ADC]      = { "pressure_adc",      0U                                               },
    [OD2_BOOT_DESK_SERVICE]      = { "desk_service",      COMPONENT(DESK)                                  },
    [OD2_BOOT_TRAY_STORE]        = { "tray_store",        0U                                               },
    [OD2_BOOT_MOTOR_TASK]        = { "motor_task",        COMPONENT(KEYBOARD) | COMPONENT(KEYBOARD_DRIVER) },
    [OD2_BOOT_TRAY_CONSOLE]      = { "tray_console",      COMPONENT(SYSTEM)                                },
    [OD2_BOOT_FOLLOW]            = { "follow",            COMPONENT(FOLLOW)                                },
    [OD2_BOOT_CONTROL_CONSOLE]   = { "control_console",   0U                                               },
    [OD2_BOOT_CONTROL_TASK]      = { "control_task",      COMPONENT(SYSTEM)                                },
    [OD2_BOOT_HAND]              = { "hand",              COMPONENT(HAND_CONTROLLER)                       },
    [OD2_BOOT_BLE]               = { "ble",               COMPONENT(BLE)                                   },
    [OD2_BOOT_BLE_CONSOLE]       = { "ble_console",       COMPONENT(SYSTEM)                                },
    [OD2_BOOT_TOF_TASK]          = { "tof_task",          COMPONENT(TOF)                                   },
    [OD2_BOOT_D2_CONSOLE]        = { "d2_console",        COMPONENT(SYSTEM)                                },
    [OD2_BOOT_USB_TASK]          = { "usb_task",          COMPONENT(SYSTEM)                                },
};
#undef COMPONENT
static const char           *TAG = "od2_supervisor";
static od2_boot_step_view_t  steps_[OD2_BOOT_STEP_COUNT];
static od2_component_state_t states_[OD2_COMPONENT_COUNT];
static od2_status_t          errors_[OD2_COMPONENT_COUNT];
static osal_critical_t       lock_ = OSAL_CRITICAL_INITIALIZER;

/** @brief 仅失败时沿原故障通道发事件，始终保留本地证据。 */
static void emit_failure(od2_component_t component, od2_status_t error)
{
    const od2_component_fault_event_t event = {
        .component = component,
        .esp_error = error,
        .os_error  = OD2_ERROR_COMPONENT_INIT_FAILED,
    };
    (void)od2_exchange_fault(&event);
}

void od2_supervisor_record_step(od2_boot_step_t step, od2_status_t error)
{
    if ((unsigned)step >= OD2_BOOT_STEP_COUNT)
        return;
    const uint32_t now = (uint32_t)(osal_now_us() / 1000);
    osal_critical_enter(&lock_);
    od2_boot_step_view_t *view = &steps_[step];
    if (view->attempts != UINT32_MAX)
        ++view->attempts;
    view->updated_ms    = now;
    view->current_error = error;
    if (error != OD2_OK) {
        if (view->first_error == OD2_OK) {
            view->first_error    = error;
            view->first_error_ms = now;
        }
        view->last_error    = error;
        view->last_error_ms = now;
    }
    osal_critical_exit(&lock_);
    if (error == OD2_OK)
        return;
    APP_LOGE(TAG, "Boot step %s failed: %s", specs_[step].name, od2_status_name(error));
    for (unsigned i = 0U; i < OD2_COMPONENT_COUNT; ++i) {
        if (specs_[step].components & (UINT16_C(1) << i))
            emit_failure((od2_component_t)i, error);
    }
}

const char *od2_supervisor_step_name(od2_boot_step_t step)
{
    return (unsigned)step < OD2_BOOT_STEP_COUNT ? specs_[step].name : "unknown";
}

bool od2_supervisor_step_snapshot(od2_boot_step_t step, od2_boot_step_view_t *view)
{
    if (!view || (unsigned)step >= OD2_BOOT_STEP_COUNT)
        return false;
    osal_critical_enter(&lock_);
    *view = steps_[step];
    osal_critical_exit(&lock_);
    return true;
}

void od2_supervisor_record(od2_component_t component, od2_status_t error)
{
    if ((unsigned)component >= OD2_COMPONENT_COUNT)
        return;
    osal_critical_enter(&lock_);
    errors_[component] = error;
    states_[component] = error == OD2_OK ? OD2_COMPONENT_READY : OD2_COMPONENT_FAILED;
    osal_critical_exit(&lock_);
    if (error != OD2_OK) {
        APP_LOGE(TAG, "Component failure id=%u error=%s", (unsigned)component, od2_status_name(error));
        emit_failure(component, error);
    }
}

/** @brief 锁内聚合，任一步骤当前失败均为组件失败；未尝试步骤不是 READY。 */
static od2_component_state_t aggregate(od2_component_t component, od2_status_t *error)
{
    *error = errors_[component];
    if (states_[component] == OD2_COMPONENT_FAILED)
        return OD2_COMPONENT_FAILED;
    bool applicable = false;
    bool pending    = false;
    for (unsigned i = 0U; i < OD2_BOOT_STEP_COUNT; ++i) {
        if (!(specs_[i].components & (UINT16_C(1) << component)))
            continue;
        applicable                       = true;
        const od2_boot_step_view_t *view = &steps_[i];
        if (!view->attempts)
            pending = true;
        else if (view->current_error != OD2_OK) {
            *error = view->current_error;
            return OD2_COMPONENT_FAILED;
        }
    }
    return applicable ? (pending ? OD2_COMPONENT_PENDING : OD2_COMPONENT_READY) : states_[component];
}

bool od2_supervisor_snapshot(od2_system_snapshot_t *snapshot)
{
    if (!snapshot)
        return false;
    osal_critical_enter(&lock_);
    snapshot->initialized_mask = 0U;
    snapshot->failed_mask      = 0U;
    for (unsigned i = 0U; i < OD2_COMPONENT_COUNT; ++i) {
        const od2_component_state_t state = aggregate((od2_component_t)i, &snapshot->component_error[i]);
        if (state == OD2_COMPONENT_READY)
            snapshot->initialized_mask |= (uint16_t)(1U << i);
        else if (state == OD2_COMPONENT_FAILED)
            snapshot->failed_mask |= (uint16_t)(1U << i);
    }
    osal_critical_exit(&lock_);
    return true;
}

bool od2_supervisor_component_ready(od2_component_t component)
{
    if ((unsigned)component >= OD2_COMPONENT_COUNT)
        return false;
    osal_critical_enter(&lock_);
    od2_status_t error;
    const bool   ready = aggregate(component, &error) == OD2_COMPONENT_READY;
    osal_critical_exit(&lock_);
    return ready;
}
