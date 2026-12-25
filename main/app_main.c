/**
 * @file app_main.c
 * @brief OD2 应用入口，按依赖启动并以降级模式运行各组件。
 */
#include <stdbool.h>
#include <string.h>

#include "app_log.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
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
#include "od2_tof_service.h"
#include "od2_work_pool.h"

static const char *TAG = "od2_main";

/* 初始化 NVS，损坏时擦除一次并继续降级启动。 */
static void init_nvs(void)
{
    esp_err_t error = nvs_flash_init();
    if (error == ESP_ERR_NVS_NO_FREE_PAGES || error == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        (void)nvs_flash_erase();
        error = nvs_flash_init();
    }
    od2_supervisor_record(OD2_COMPONENT_STORAGE, error);
}

/* 按依赖启动全部模块，任一失败只记录并继续。 */
void app_main(void)
{
    const bool exchange_ready = od2_exchange_start();
    od2_supervisor_record(OD2_COMPONENT_SYSTEM, exchange_ready ? ESP_OK : ESP_FAIL);
    if (!exchange_ready) {
        APP_LOGE(TAG, "Static exchange initialization failed; continuing in degraded mode");
    }
    if (!od2_work_pool_fast_start()) {
        APP_LOGE(TAG, "Fast work pool unavailable; hand/direct steps cannot start");
        od2_supervisor_record(OD2_COMPONENT_SYSTEM, ESP_ERR_NO_MEM);
    }
    const bool pool_ready = od2_work_pool_start();
    if (!pool_ready) {
        APP_LOGE(TAG, "Background work pool unavailable; network jobs disabled");
        od2_supervisor_record(OD2_COMPONENT_SYSTEM, ESP_ERR_NO_MEM);
    }
    init_nvs();
    const od2_platform_init_result_t platform = od2_platform_init();
    od2_supervisor_record(
        OD2_COMPONENT_PLATFORM,
        platform.desk_uart && platform.tray_uart && platform.limit_gpio && platform.pressure_adc ? ESP_OK : ESP_FAIL);
    od2_supervisor_record(OD2_COMPONENT_DESK, platform.desk_uart ? ESP_OK : ESP_FAIL);

    od2_supervisor_record(OD2_COMPONENT_DESK, od2_desk_service_start());
    const esp_err_t keyboard_error = od2_keyboard_start(od2_m0603_driver_adapter_get());
    od2_supervisor_record(OD2_COMPONENT_KEYBOARD_DRIVER, keyboard_error);
    od2_supervisor_record(OD2_COMPONENT_KEYBOARD, keyboard_error);
    od2_supervisor_record(OD2_COMPONENT_SYSTEM, od2_m0603_driver_adapter_register_console());
    od2_supervisor_record(OD2_COMPONENT_FOLLOW, od2_follow_service_start());
    const esp_err_t console_registration = od2_control_register_console_commands();
    od2_supervisor_record(
        OD2_COMPONENT_SYSTEM, console_registration == ESP_OK ? od2_control_start() : console_registration);
    od2_supervisor_record(OD2_COMPONENT_HAND_CONTROLLER, od2_hand_controller_start());
    od2_supervisor_record(OD2_COMPONENT_BLE, od2_ble_start());
    od2_supervisor_record(OD2_COMPONENT_SYSTEM, od2_ble_register_console_commands());
    /* TOF 在 UI、终端和控制链就绪后初始化，失败只关闭自动跟随输入。 */
    od2_supervisor_record(OD2_COMPONENT_TOF, od2_tof_service_start());
    /* 协议默认关闭，只注册 proto 命令；需要时在终端执行 proto on。 */
    od2_supervisor_record(OD2_COMPONENT_SYSTEM, od2_serial_protocol_register());
    od2_supervisor_record(OD2_COMPONENT_SYSTEM, od2_console_start());
    od2_ble_confirm_running_image();
    APP_LOGI(TAG, "OD2 startup complete");
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(1000U));
    }
}
