/**
 * @file app_main.c
 * @brief OD2 应用入口，按依赖启动并以降级模式运行各组件。
 */
#include <stdbool.h>
#include <string.h>

#include "app_log.h"
#include "od2_ble.h"
#include "od2_console.h"
#include "od2_desk_service.h"
#include "od2_device_adapters.h"
#include "od2_exchange.h"
#include "od2_follow_service.h"
#include "od2_hand_controller.h"
#include "od2_platform.h"
#include "od2_serial_port.h"
#include "od2_serial_protocol.h"
#include "od2_state_model.h"
#include "od2_supervisor.h"
#include "od2_task_table.h"
#include "od2_tray_device.h"
#include "osal_api.h"
#include "storage_backend.h"

static const char *TAG = "od2_main";

/** @brief 组合根将设备传输超时从毫秒转换为 OSAL tick。 */
static int console_read(void *buffer, uint32_t length, uint32_t wait_ms)
{
    return od2_serial_port_read_bytes(buffer, length, osal_ticks_from_ms(wait_ms));
}
static od2_status_t console_write(const uint8_t *data, size_t length, uint32_t wait_ms)
{
    return od2_serial_port_write_binary(data, length, osal_ticks_from_ms(wait_ms));
}
static const od2_console_transport_t console_transport_ = { .start = od2_serial_port_start,
                                                            .stop  = od2_serial_port_stop,
                                                            .read  = console_read,
                                                            .write = console_write };

/* 按依赖启动全部模块，任一失败只记录并继续。 */
void app_main(void)
{
    if (!od2_tasks_init()) {
        APP_LOGE(TAG, "Invalid static task table; refusing application startup");
        return;
    }
    if (!od2_console_bind_transport(&console_transport_))
        APP_LOGE(TAG, "Console transport bind failed");
    const bool exchange_ready = od2_exchange_start();
    od2_supervisor_record(OD2_COMPONENT_SYSTEM, exchange_ready ? OD2_OK : OD2_FAIL);
    if (!exchange_ready) {
        APP_LOGE(TAG, "Static exchange initialization failed; continuing in degraded mode");
    }
    (void)od2_task_table_start_phase(&od2_tasks, OD2_TASK_PHASE_POOLS);
    od2_supervisor_record(OD2_COMPONENT_STORAGE, storage_backend_start());
    const od2_platform_init_result_t platform = od2_platform_init();
    od2_supervisor_record(
        OD2_COMPONENT_PLATFORM,
        platform.desk_uart && platform.tray_uart && platform.tray_bridge && platform.limit_gpio && platform.pressure_adc
            ? OD2_OK
            : OD2_FAIL);
    od2_supervisor_record(OD2_COMPONENT_DESK, platform.desk_uart ? OD2_OK : OD2_FAIL);

    od2_supervisor_record(OD2_COMPONENT_DESK, od2_desk_service_start(od2_desk_device()));
    (void)od2_task_table_start_phase(&od2_tasks, OD2_TASK_PHASE_MOTOR);
    od2_supervisor_record(OD2_COMPONENT_SYSTEM, od2_tray_device_register_console(od2_console_register_command));
    od2_supervisor_record(OD2_COMPONENT_FOLLOW, od2_follow_service_start());
    (void)od2_task_table_start_phase(&od2_tasks, OD2_TASK_PHASE_CONTROL);
    od2_supervisor_record(OD2_COMPONENT_HAND_CONTROLLER, od2_hand_controller_start(od2_keypad_device()));
    od2_supervisor_record(OD2_COMPONENT_BLE, od2_ble_start());
    od2_supervisor_record(OD2_COMPONENT_SYSTEM, od2_ble_register_console_commands());
    /* TOF 在 UI、终端和控制链就绪后初始化，失败只关闭自动跟随输入。 */
    (void)od2_task_table_start_phase(&od2_tasks, OD2_TASK_PHASE_TOF);
    /* 协议默认关闭，只注册 proto 命令；需要时在终端执行 proto on。 */
    od2_supervisor_record(OD2_COMPONENT_SYSTEM, od2_serial_protocol_register());
    (void)od2_task_table_start_phase(&od2_tasks, OD2_TASK_PHASE_USB);
    od2_ble_confirm_running_image();
    APP_LOGI(TAG, "OD2 startup complete");
    od2_tasks_supervise_forever();
}
