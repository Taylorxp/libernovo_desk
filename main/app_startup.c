/** @file app_startup.c @brief 产品启动顺序、端口注入和降级汇总；不持有运行期业务状态。 */
#include "app_startup.h"

#include "app_console.h"
#include "app_control_console.h"
#include "app_exchange.h"
#include "app_log.h"
#include "app_supervisor.h"
#include "app_task_table.h"
#include "ble_access.h"
#include "bsp_platform.h"
#include "bsp_serial_port.h"
#include "d2_serial_protocol.h"
#include "desk_service.h"
#include "device_adapters.h"
#include "device_diagnostics.h"
#include "follow_service.h"
#include "hand_controller.h"
#include "storage_backend.h"
#include "tray_device.h"

static const char *const             TAG                = "app_startup";
static const app_console_transport_t console_transport_ = { .start = bsp_serial_port_start,
                                                            .stop  = bsp_serial_port_stop,
                                                            .read  = bsp_serial_port_read_bytes,
                                                            .write = bsp_serial_port_write_binary };

/** @brief 建立传输、静态交换、共享执行资源与存储。 @return 共享任务阶段成功。 */
static bool start_foundation(void)
{
    app_supervisor_record_step(
        APP_BOOT_CONSOLE_TRANSPORT, app_console_bind_transport(&console_transport_) ? APP_OK : APP_FAIL);
    app_supervisor_record_step(APP_BOOT_EXCHANGE, app_exchange_start() ? APP_OK : APP_FAIL);
    const bool ready = app_task_table_start_phase(&app_tasks, APP_TASK_PHASE_POOLS);
    app_supervisor_record_step(APP_BOOT_STORAGE, storage_backend_start());
    return ready;
}

/** @brief 板级独立预检保留具体失败和平台汇总；BSP 不依赖 Supervisor。 */
static void start_platform(void)
{
    const bsp_platform_init_result_t result = bsp_platform_init();
    app_supervisor_record_step(
        APP_BOOT_PLATFORM,
        result.desk_uart && result.tray_uart && result.tray_bridge && result.limit_gpio && result.pressure_adc
            ? APP_OK
            : APP_FAIL);
    app_supervisor_record_step(APP_BOOT_DESK_UART, result.desk_uart ? APP_OK : APP_FAIL);
    app_supervisor_record_step(APP_BOOT_TRAY_UART, result.tray_uart ? APP_OK : APP_FAIL);
    app_supervisor_record_step(APP_BOOT_TRAY_BRIDGE, result.tray_bridge ? APP_OK : APP_FAIL);
    app_supervisor_record_step(APP_BOOT_LIMIT_GPIO, result.limit_gpio ? APP_OK : APP_FAIL);
    app_supervisor_record_step(APP_BOOT_PRESSURE_ADC, result.pressure_adc ? APP_OK : APP_FAIL);
}

/** @brief 先准备板级和桌轴，再经任务表准备小桌板通信。 @return 电机任务阶段成功。 */
static bool start_devices(void)
{
    start_platform();
    app_supervisor_record_step(APP_BOOT_DESK_SERVICE, desk_service_start(desk_device()));
    return app_task_table_start_phase(&app_tasks, APP_TASK_PHASE_MOTOR);
}

/** @brief 注册小桌板终端、准备随动和控制。 @return Control 任务阶段成功。 */
static bool start_control(void)
{
    app_supervisor_record_step(APP_BOOT_TRAY_CONSOLE, tray_device_register_console(app_console_register_command));
    app_supervisor_record_step(APP_BOOT_FOLLOW, follow_service_start());
    app_supervisor_record_step(
        APP_BOOT_CONTROL_CONSOLE,
        app_control_register_console_commands(app_tasks_print_diagnostics, device_diagnostics_read));
    return app_task_table_start_phase(&app_tasks, APP_TASK_PHASE_CONTROL);
}

/** @brief 按原顺序开放手控和 BLE、准备 TOF，D2 默认关闭后启动 USB。 @return 两任务阶段均成功。 */
static bool start_access(void)
{
    app_supervisor_record_step(APP_BOOT_HAND, hand_controller_start(keypad_device()));
    app_supervisor_record_step(APP_BOOT_BLE, ble_access_start());
    app_supervisor_record_step(APP_BOOT_BLE_CONSOLE, ble_access_register_console_commands());
    const bool tof_ready = app_task_table_start_phase(&app_tasks, APP_TASK_PHASE_TOF);
    app_supervisor_record_step(APP_BOOT_D2_CONSOLE, d2_serial_protocol_register());
    return app_task_table_start_phase(&app_tasks, APP_TASK_PHASE_USB) && tof_ready;
}

/** @brief 按所有已记录的启动步骤判断是否全数成功；未尝试也是降级证据。 @return 所有步骤成功。 */
static bool boot_steps_ready(void)
{
    for (unsigned i = 0U; i < APP_BOOT_STEP_COUNT; ++i) {
        app_boot_step_view_t step;
        if (!app_supervisor_step_snapshot((app_boot_step_t)i, &step) || !step.attempts || step.current_error != APP_OK)
            return false;
    }
    return true;
}

bool app_startup_start(void)
{
    const app_status_t status = app_tasks_init();
    app_supervisor_record_step(APP_BOOT_TASK_TABLE, status);
    if (status != APP_OK) {
        APP_LOGE(TAG, "Startup halted: task assembly failed");
        return false;
    }

    bool ready = start_foundation();
    ready &= start_devices();
    ready &= start_control();
    ready &= start_access();

    /* 在最终 owner 证据与运行槽通过之后才开放确认；非关键接入故障仍可降级。 */
    const bool workers_running = app_tasks_core_workers_running();
    if (app_supervisor_finish_boot(workers_running))
        ble_access_confirm_running_image();
    if (ready && workers_running && boot_steps_ready())
        APP_LOGI(TAG, "Startup complete");
    else
        APP_LOGW(TAG, "Startup complete in degraded mode; see diag boot");
    return true;
}
