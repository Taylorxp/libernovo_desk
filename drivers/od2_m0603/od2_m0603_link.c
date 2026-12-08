/**
 * @file od2_m0603_link.c
 * @brief 用独立任务串行访问旧 M0603B223 驱动并维护高频遥测快照。
 */
#include "od2_m0603_link.h"

#include <math.h>
#include <stddef.h>

#include "app_log.h"
#include "drv_m0603b223_motor.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "od2_board.h"

enum {
    LINK_TASK_STACK_BYTES = 4096U,
    LINK_TASK_PRIORITY = 7U,
    LINK_POLL_MS = 10U,
};

typedef enum link_command_type {
    LINK_COMMAND_NONE = 0,
    LINK_COMMAND_TARGET,
    LINK_COMMAND_SPEED,
    LINK_COMMAND_HOME,
    LINK_COMMAND_STOP,
    LINK_COMMAND_EMERGENCY_STOP,
    LINK_COMMAND_CLEAR_FAULT,
    LINK_COMMAND_SPEED_PI_SET,
    LINK_COMMAND_SPEED_PI_RESET,
    LINK_COMMAND_CONFIG_SET,
    LINK_COMMAND_CONFIG_RESET,
    LINK_COMMAND_CONFIG_SAVE,
} link_command_type_t;

typedef struct link_command {
    link_command_type_t type;
    float value;
    uint32_t unsigned_value;
    int32_t signed_value;
    uint8_t index;
    bool flag;
} link_command_t;

static const char *TAG = "m0603_link";
static StaticTask_t s_task_control;
static StackType_t s_task_stack[LINK_TASK_STACK_BYTES / sizeof(StackType_t)];
static TaskHandle_t s_task;
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static link_command_t s_pending_command;
static link_command_t s_urgent_command;
static od2_m0603_snapshot_t s_snapshot;
static od2_m0603_config_t s_config_snapshot;
static bool s_started;
static float s_last_command_target_mm;
static float s_stall_reference_mm;
static uint32_t s_stall_started_ms;
static bool s_stall_tracking;
static bool s_config_save_pending;

/* 把驱动原始遥测转换为与具体电机无关的应用快照。 */
static void update_snapshot(void)
{
    drv_m0603b223_telemetry_t telemetry = { 0 };
    od2_m0603_config_t config = { 0 };
    if (!drv_m0603b223_motor_get_telemetry(&telemetry)) {
        return;
    }
    (void)drv_m0603b223_motor_get_config(&config);
    od2_m0603_snapshot_t snapshot = {
        .online = telemetry.online,
        .origin_valid = telemetry.origin_valid,
        .limit_active = telemetry.limit_active,
        .moving = telemetry.moving,
        .fault = telemetry.fault_code != 0U || telemetry.homing_failed || telemetry.fault_latched,
        .fault_latched = telemetry.fault_latched,
        .homing_failed = telemetry.homing_failed,
        .outer_limit_reached = false,
        .position_mm = telemetry.position_um >= 0 ? (float)telemetry.position_um / 1000.0F : -1.0F,
        .target_mm = s_last_command_target_mm,
        .velocity_rpm = (float)telemetry.speed_raw / 10.0F,
        .current_ma = telemetry.bus_current_ma,
        .acceleration_ms_per_rpm = config.acceleration_ms_per_rpm,
        .fault_code = telemetry.fault_code,
        .homing_phase = telemetry.origin_valid ? 2U : 1U,
        .sampled_ms = (uint32_t)(esp_timer_get_time() / 1000),
    };
    portENTER_CRITICAL(&s_lock);
    const bool outer_limit = s_snapshot.outer_limit_reached;
    if (outer_limit) {
        snapshot.outer_limit_reached = true;
        snapshot.position_mm = OD2_TRAY_STRUCTURAL_MAX_MM;
        snapshot.target_mm = OD2_TRAY_STRUCTURAL_MAX_MM;
        snapshot.fault = false;
    }
    s_snapshot = snapshot;
    s_config_snapshot = config;
    portEXIT_CRITICAL(&s_lock);
}

/* 外伸方向持续高电流且位置不变化时锁存结构上限。 */
static void update_outward_stall(uint32_t now_ms)
{
    od2_m0603_snapshot_t snapshot;
    od2_m0603_config_t config;
    portENTER_CRITICAL(&s_lock);
    snapshot = s_snapshot;
    config = s_config_snapshot;
    portEXIT_CRITICAL(&s_lock);
    const bool motor_stall = (snapshot.fault_code & 0x08U) != 0U;
    const bool outward = (snapshot.moving || motor_stall) &&
                         snapshot.target_mm > snapshot.position_mm + 0.5F;
    const bool high_current = snapshot.current_ma >= config.outward_stall_current_ma;
    if (!outward || (!high_current && !motor_stall)) {
        s_stall_tracking = false;
        return;
    }
    if (!s_stall_tracking) {
        s_stall_tracking = true;
        s_stall_reference_mm = snapshot.position_mm;
        s_stall_started_ms = now_ms;
        return;
    }
    const bool position_stable = fabsf(snapshot.position_mm - s_stall_reference_mm) <=
                                 (float)config.outward_stall_position_um / 1000.0F;
    if (!motor_stall && (!position_stable ||
                         now_ms - s_stall_started_ms < config.outward_stall_confirm_ms)) {
        return;
    }
    (void)drv_m0603b223_motor_stop();
    portENTER_CRITICAL(&s_lock);
    s_snapshot.outer_limit_reached = true;
    s_snapshot.position_mm = OD2_TRAY_STRUCTURAL_MAX_MM;
    s_snapshot.target_mm = OD2_TRAY_STRUCTURAL_MAX_MM;
    s_snapshot.fault = false;
    portEXIT_CRITICAL(&s_lock);
    APP_LOGW(TAG, "Outward stall classified as structural limit 230 mm");
}

/* 在通信任务中执行一条最新值命令。 */
static void execute_command(const link_command_t *command)
{
    if (command == NULL || command->type == LINK_COMMAND_NONE) {
        return;
    }
    switch (command->type) {
    case LINK_COMMAND_TARGET: {
        float target_mm = command->value;
        if (target_mm > OD2_TRAY_COMMAND_MAX_MM) {
            target_mm = OD2_TRAY_COMMAND_MAX_MM;
        }
        bool outer_limit = false;
        float current_position_mm = 0.0F;
        portENTER_CRITICAL(&s_lock);
        outer_limit = s_snapshot.outer_limit_reached;
        current_position_mm = s_snapshot.position_mm;
        portEXIT_CRITICAL(&s_lock);
        if (outer_limit && target_mm > current_position_mm) {
            return;
        }
        if (target_mm < current_position_mm) {
            portENTER_CRITICAL(&s_lock);
            s_snapshot.outer_limit_reached = false;
            portEXIT_CRITICAL(&s_lock);
        }
        if (drv_m0603b223_motor_set_target((int32_t)(target_mm * 1000.0F))) {
            s_last_command_target_mm = target_mm;
        }
        break;
    }
    case LINK_COMMAND_SPEED:
        (void)drv_m0603b223_motor_set_speed_limit_rpm((uint16_t)command->value);
        break;
    case LINK_COMMAND_HOME:
        s_last_command_target_mm = 0.0F;
        (void)drv_m0603b223_motor_start_homing();
        break;
    case LINK_COMMAND_STOP:
        (void)drv_m0603b223_motor_stop();
        break;
    case LINK_COMMAND_EMERGENCY_STOP:
        (void)drv_m0603b223_motor_stop();
        break;
    case LINK_COMMAND_CLEAR_FAULT:
        if (!drv_m0603b223_motor_clear_fault()) {
            APP_LOGW(TAG, "Motor fault clear rejected");
        }
        break;
    case LINK_COMMAND_SPEED_PI_SET:
        if (!drv_m0603b223_motor_set_speed_pi(command->index, command->flag, command->unsigned_value)) {
            APP_LOGW(TAG, "Speed PI write rejected");
        }
        break;
    case LINK_COMMAND_SPEED_PI_RESET:
        if (!drv_m0603b223_motor_reset_speed_pi()) {
            APP_LOGW(TAG, "Speed PI reset rejected");
        }
        break;
    case LINK_COMMAND_CONFIG_SET:
        if (!drv_m0603b223_motor_set_config_param((od2_m0603_config_param_t)command->index,
                                                 command->signed_value)) {
            APP_LOGW(TAG, "Motor config set rejected: param=%u", (unsigned int)command->index);
        } else if (command->flag) {
            s_config_save_pending = true;
        }
        break;
    case LINK_COMMAND_CONFIG_RESET:
        if (!drv_m0603b223_motor_reset_config()) {
            APP_LOGW(TAG, "Motor config reset rejected");
        }
        break;
    case LINK_COMMAND_CONFIG_SAVE:
        if (!drv_m0603b223_motor_save_config()) {
            APP_LOGW(TAG, "Motor config save rejected");
        }
        break;
    default:
        break;
    }
}

/* 通信任务按 10 ms 节拍运行旧驱动并处理邮箱。 */
static void link_task(void *context)
{
    (void)context;
    while (s_started) {
        link_command_t urgent = { 0 };
        link_command_t normal = { 0 };
        portENTER_CRITICAL(&s_lock);
        urgent = s_urgent_command;
        s_urgent_command = (link_command_t){ 0 };
        normal = s_pending_command;
        s_pending_command = (link_command_t){ 0 };
        portEXIT_CRITICAL(&s_lock);

        execute_command(&urgent);
        execute_command(&normal);
        drv_m0603b223_motor_poll();
        update_snapshot();
        if (s_config_save_pending && drv_m0603b223_motor_save_config()) {
            s_config_save_pending = false;
        }
        const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
        update_outward_stall(now_ms);
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(LINK_POLL_MS));
    }
    vTaskSuspend(NULL);
}

/* 提交最新普通命令，停止类命令覆盖普通邮箱。 */
static esp_err_t submit_command(const link_command_t *command, bool urgent)
{
    if (!s_started || command == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    portENTER_CRITICAL(&s_lock);
    if (urgent) {
        s_urgent_command = *command;
        s_pending_command = (link_command_t){ 0 };
    } else {
        s_pending_command = *command;
    }
    portEXIT_CRITICAL(&s_lock);
    if (s_task != NULL) {
        xTaskNotifyGive(s_task);
    }
    return ESP_OK;
}

esp_err_t od2_m0603_link_start(void)
{
    if (s_started) {
        return ESP_OK;
    }
    if (!drv_m0603b223_motor_init()) {
        return ESP_FAIL;
    }
    s_config_save_pending = false;
    s_started = true;
    s_task = xTaskCreateStatic(link_task, "m0603_link", LINK_TASK_STACK_BYTES / sizeof(StackType_t), NULL,
                               LINK_TASK_PRIORITY, s_task_stack, &s_task_control);
    if (s_task == NULL) {
        s_started = false;
        drv_m0603b223_motor_deinit();
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

void od2_m0603_link_stop(void)
{
    if (!s_started) {
        return;
    }
    s_started = false;
    if (s_task != NULL) {
        xTaskNotifyGive(s_task);
        vTaskDelay(pdMS_TO_TICKS(30));
        vTaskDelete(s_task);
        s_task = NULL;
    }
    s_config_save_pending = false;
    drv_m0603b223_motor_deinit();
}

esp_err_t od2_m0603_link_set_target_mm(float target_mm)
{
    const link_command_t command = { .type = LINK_COMMAND_TARGET, .value = target_mm };
    return submit_command(&command, false);
}

esp_err_t od2_m0603_link_set_speed_rpm(uint16_t speed_rpm)
{
    const link_command_t command = { .type = LINK_COMMAND_SPEED, .value = (float)speed_rpm };
    return submit_command(&command, false);
}

esp_err_t od2_m0603_link_set_acceleration_ms_per_rpm(uint8_t acceleration_ms_per_rpm)
{
    const link_command_t command = {
        .type = LINK_COMMAND_CONFIG_SET,
        .signed_value = acceleration_ms_per_rpm,
        .index = (uint8_t)OD2_M0603_PARAM_ACCELERATION,
        .flag = true,
    };
    return submit_command(&command, false);
}

esp_err_t od2_m0603_link_home(void)
{
    const link_command_t command = { .type = LINK_COMMAND_HOME };
    return submit_command(&command, false);
}

esp_err_t od2_m0603_link_stop_motion(void)
{
    const link_command_t command = { .type = LINK_COMMAND_STOP };
    return submit_command(&command, true);
}

esp_err_t od2_m0603_link_emergency_stop(void)
{
    const link_command_t command = { .type = LINK_COMMAND_EMERGENCY_STOP };
    return submit_command(&command, true);
}

esp_err_t od2_m0603_link_clear_fault(void)
{
    const link_command_t command = { .type = LINK_COMMAND_CLEAR_FAULT };
    return submit_command(&command, true);
}

bool od2_m0603_link_get_snapshot(od2_m0603_snapshot_t *snapshot)
{
    if (snapshot == NULL || !s_started) {
        return false;
    }
    portENTER_CRITICAL(&s_lock);
    *snapshot = s_snapshot;
    portEXIT_CRITICAL(&s_lock);
    return true;
}

bool od2_m0603_link_set_uart_log_enabled(bool enabled)
{
    return drv_m0603b223_motor_set_uart_log_enabled(enabled);
}

bool od2_m0603_link_get_uart_log_enabled(void)
{
    return drv_m0603b223_motor_get_uart_log_enabled();
}

esp_err_t od2_m0603_link_set_speed_pi(uint8_t segment, bool integral, uint32_t value)
{
    const link_command_t command = {
        .type = LINK_COMMAND_SPEED_PI_SET,
        .unsigned_value = value,
        .index = segment,
        .flag = integral,
    };
    return submit_command(&command, false);
}

esp_err_t od2_m0603_link_reset_speed_pi(void)
{
    const link_command_t command = { .type = LINK_COMMAND_SPEED_PI_RESET };
    return submit_command(&command, false);
}

esp_err_t od2_m0603_link_set_config_param(od2_m0603_config_param_t param, int32_t value)
{
    const link_command_t command = {
        .type = LINK_COMMAND_CONFIG_SET,
        .signed_value = value,
        .index = (uint8_t)param,
    };
    return submit_command(&command, false);
}

esp_err_t od2_m0603_link_reset_config(void)
{
    const link_command_t command = { .type = LINK_COMMAND_CONFIG_RESET };
    return submit_command(&command, false);
}

esp_err_t od2_m0603_link_save_config(void)
{
    const link_command_t command = { .type = LINK_COMMAND_CONFIG_SAVE };
    return submit_command(&command, false);
}

bool od2_m0603_link_get_config(od2_m0603_config_t *config)
{
    if (config == NULL || !s_started) {
        return false;
    }
    portENTER_CRITICAL(&s_lock);
    *config = s_config_snapshot;
    portEXIT_CRITICAL(&s_lock);
    return true;
}
