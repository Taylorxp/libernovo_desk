/**
 * @file app_main.c
 * @brief OD2 应用入口，按依赖启动并以降级模式运行各组件。
 */
#include <stdbool.h>
#include <string.h>

#include "app_log.h"
#include "od2_ble.h"
#include "od2_console.h"
#include "od2_contracts.h"
#include "od2_control.h"
#include "od2_control_console.h"
#include "od2_desk_service.h"
#include "od2_exchange.h"
#include "od2_follow_service.h"
#include "od2_hand_controller.h"
#include "od2_keyboard.h"
#include "od2_m0603_driver_adapter.h"
#include "od2_motor_console.h"
#include "od2_platform.h"
#include "od2_serial_protocol.h"
#include "od2_supervisor.h"
#include "od2_task_table.h"
#include "od2_tof_service.h"
#include "od2_work_pool.h"
#include "osal_api.h"
#include "storage_backend.h"

static const char *TAG = "od2_main";

/* 按依赖启动全部模块，任一失败只记录并继续。 */
void app_main(void)
{
    const bool exchange_ready = od2_exchange_start();
    od2_supervisor_record(OD2_COMPONENT_SYSTEM, exchange_ready ? OD2_OK : OD2_FAIL);
    if (!exchange_ready) {
        APP_LOGE(TAG, "Static exchange initialization failed; continuing in degraded mode");
    }
    if (!od2_work_pool_fast_start(&od2_task_table[OD2_TASK_FAST])) {
        APP_LOGE(TAG, "Fast work pool unavailable; hand/direct steps cannot start");
        od2_supervisor_record(OD2_COMPONENT_SYSTEM, OD2_ERR_NO_MEM);
    }
    const bool pool_ready = od2_work_pool_start(&od2_task_table[OD2_TASK_BACKGROUND]);
    if (!pool_ready) {
        APP_LOGE(TAG, "Background work pool unavailable; network jobs disabled");
        od2_supervisor_record(OD2_COMPONENT_SYSTEM, OD2_ERR_NO_MEM);
    }
    od2_supervisor_record(OD2_COMPONENT_STORAGE, storage_backend_start());
    const od2_platform_init_result_t platform = od2_platform_init();
    od2_supervisor_record(
        OD2_COMPONENT_PLATFORM,
        platform.desk_uart && platform.tray_uart && platform.limit_gpio && platform.pressure_adc ? OD2_OK : OD2_FAIL);
    od2_supervisor_record(OD2_COMPONENT_DESK, platform.desk_uart ? OD2_OK : OD2_FAIL);

    od2_supervisor_record(OD2_COMPONENT_DESK, od2_desk_service_start());
    const od2_status_t keyboard_error =
        od2_keyboard_start(od2_m0603_driver_adapter_get(&od2_task_table[OD2_TASK_MOTOR]));
    od2_supervisor_record(OD2_COMPONENT_KEYBOARD_DRIVER, keyboard_error);
    od2_supervisor_record(OD2_COMPONENT_KEYBOARD, keyboard_error);
    od2_supervisor_record(OD2_COMPONENT_SYSTEM, od2_m0603_driver_adapter_register_console());
    od2_supervisor_record(OD2_COMPONENT_FOLLOW, od2_follow_service_start());
    const od2_status_t console_registration = od2_control_register_console_commands(od2_task_table, OD2_TASK_COUNT);
    od2_supervisor_record(
        OD2_COMPONENT_SYSTEM,
        console_registration == OD2_OK ? od2_control_start(&od2_task_table[OD2_TASK_CONTROL]) : console_registration);
    od2_supervisor_record(OD2_COMPONENT_HAND_CONTROLLER, od2_hand_controller_start());
    od2_supervisor_record(OD2_COMPONENT_BLE, od2_ble_start());
    od2_supervisor_record(OD2_COMPONENT_SYSTEM, od2_ble_register_console_commands());
    /* TOF 在 UI、终端和控制链就绪后初始化，失败只关闭自动跟随输入。 */
    od2_supervisor_record(OD2_COMPONENT_TOF, od2_tof_service_start(&od2_task_table[OD2_TASK_TOF]));
    /* 协议默认关闭，只注册 proto 命令；需要时在终端执行 proto on。 */
    od2_supervisor_record(OD2_COMPONENT_SYSTEM, od2_serial_protocol_register());
    od2_supervisor_record(OD2_COMPONENT_SYSTEM, od2_console_start(&od2_task_table[OD2_TASK_USB]));
    od2_ble_confirm_running_image();
    APP_LOGI(TAG, "OD2 startup complete");
    while (true) {
        const uint32_t now_ms = (uint32_t)(osal_now_us() / 1000);
        for (size_t i = 0U; i < OD2_TASK_COUNT; ++i) {
            if (osal_worker_check_health(&od2_task_table[i], now_ms))
                APP_LOGW(TAG, "Task heartbeat expired: %s", od2_task_table[i].name);
        }
        osal_delay_ticks(osal_ticks_from_ms(1000U));
    }
}
