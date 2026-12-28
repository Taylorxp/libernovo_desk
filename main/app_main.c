/**
 * @file app_main.c
 * @brief OD2 应用入口，按依赖启动并以降级模式运行各组件。
 */
#include <stdbool.h>
#include <string.h>

#include "app_console.h"
#include "app_exchange.h"
#include "app_log.h"
#include "app_state_model.h"
#include "app_supervisor.h"
#include "app_task_table.h"
#include "ble_access.h"
#include "bsp_platform.h"
#include "bsp_serial_port.h"
#include "d2_serial_protocol.h"
#include "desk_service.h"
#include "device_adapters.h"
#include "follow_service.h"
#include "hand_controller.h"
#include "osal_api.h"
#include "storage_backend.h"
#include "tray_device.h"

static const char *const TAG = "app_main";

/** @brief 组合根将设备传输超时从毫秒转换为 OSAL tick。 */
static int console_read(void *buffer, uint32_t length, uint32_t wait_ms)
{
    return bsp_serial_port_read_bytes(buffer, length, osal_ticks_from_ms(wait_ms));
}
static app_status_t console_write(const uint8_t *data, size_t length, uint32_t wait_ms)
{
    return bsp_serial_port_write_binary(data, length, osal_ticks_from_ms(wait_ms));
}
static const app_console_transport_t console_transport_ = { .start = bsp_serial_port_start,
                                                            .stop  = bsp_serial_port_stop,
                                                            .read  = console_read,
                                                            .write = console_write };

/* 按依赖启动全部模块，任一失败只记录并继续。 */
void app_main(void)
{
    const bool table_ready = app_tasks_init();
    app_supervisor_record_step(APP_BOOT_TASK_TABLE, table_ready ? APP_OK : APP_FAIL);
    if (!table_ready) {
        APP_LOGE(TAG, "Invalid static task table; refusing application startup");
        return;
    }
    const bool console_ready = app_console_bind_transport(&console_transport_);
    app_supervisor_record_step(APP_BOOT_CONSOLE_TRANSPORT, console_ready ? APP_OK : APP_FAIL);
    if (!console_ready)
        APP_LOGE(TAG, "Console transport bind failed");
    const bool exchange_ready = app_exchange_start();
    app_supervisor_record_step(APP_BOOT_EXCHANGE, exchange_ready ? APP_OK : APP_FAIL);
    if (!exchange_ready) {
        APP_LOGE(TAG, "Static exchange initialization failed; continuing in degraded mode");
    }
    (void)app_task_table_start_phase(&app_tasks, APP_TASK_PHASE_POOLS);
    app_supervisor_record_step(APP_BOOT_STORAGE, storage_backend_start());
    const bsp_platform_init_result_t platform = bsp_platform_init();
    app_supervisor_record_step(
        APP_BOOT_PLATFORM,
        platform.desk_uart && platform.tray_uart && platform.tray_bridge && platform.limit_gpio && platform.pressure_adc
            ? APP_OK
            : APP_FAIL);
    app_supervisor_record_step(APP_BOOT_DESK_UART, platform.desk_uart ? APP_OK : APP_FAIL);
    app_supervisor_record_step(APP_BOOT_TRAY_UART, platform.tray_uart ? APP_OK : APP_FAIL);
    app_supervisor_record_step(APP_BOOT_TRAY_BRIDGE, platform.tray_bridge ? APP_OK : APP_FAIL);
    app_supervisor_record_step(APP_BOOT_LIMIT_GPIO, platform.limit_gpio ? APP_OK : APP_FAIL);
    app_supervisor_record_step(APP_BOOT_PRESSURE_ADC, platform.pressure_adc ? APP_OK : APP_FAIL);

    app_supervisor_record_step(APP_BOOT_DESK_SERVICE, desk_service_start(desk_device()));
    (void)app_task_table_start_phase(&app_tasks, APP_TASK_PHASE_MOTOR);
    app_supervisor_record_step(APP_BOOT_TRAY_CONSOLE, tray_device_register_console(app_console_register_command));
    app_supervisor_record_step(APP_BOOT_FOLLOW, follow_service_start());
    (void)app_task_table_start_phase(&app_tasks, APP_TASK_PHASE_CONTROL);
    app_supervisor_record_step(APP_BOOT_HAND, hand_controller_start(keypad_device()));
    app_supervisor_record_step(APP_BOOT_BLE, ble_access_start());
    app_supervisor_record_step(APP_BOOT_BLE_CONSOLE, ble_access_register_console_commands());
    /* TOF 在 UI、终端和控制链就绪后初始化，失败只关闭自动跟随输入。 */
    (void)app_task_table_start_phase(&app_tasks, APP_TASK_PHASE_TOF);
    /* 协议默认关闭，只注册 proto 命令；需要时在终端执行 proto on。 */
    app_supervisor_record_step(APP_BOOT_D2_CONSOLE, d2_serial_protocol_register());
    (void)app_task_table_start_phase(&app_tasks, APP_TASK_PHASE_USB);
    ble_access_confirm_running_image();
    APP_LOGI(TAG, "OD2 startup complete");
    app_tasks_supervise_forever();
}
