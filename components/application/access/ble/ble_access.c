/**
 * @file ble_access.c
 * @brief 在固定接入端口组合产品协议、Mesh 与 NVS 状态，Host 不反向引用 Control 或产品。
 */
#include "ble_access.h"
#include "app_console.h"
#include "app_supervisor.h"
#include "ble_access_internal.h"
#include "ble_ota_internal.h"
#include "ble_ota_jobs.h"
#include "net_ble_unpair.h"
#include "storage_backend.h"
#include <stdio.h>
#include <string.h>
#include <strings.h>

/** 接入层拥有产品组件编号，Host 仅转交 SDK 状态。 */
static void record_mesh_status(app_status_t result)
{
    app_supervisor_record(APP_COMPONENT_MESH, result);
}

app_status_t ble_access_start(void)
{
    static const net_ble_host_hooks_t hooks = {
        .session_changed = ble_ota_jobs_session_changed,
        .identity        = ble_direct_protocol_encode_identity,
        .receive         = ble_direct_protocol_submit_frame,
        .request_state   = ble_direct_protocol_request_state,
        .direct_start    = ble_direct_protocol_start,
        .direct_stop     = ble_direct_protocol_stop,
        .mesh_start      = ble_mesh_start,
        .mesh_stop       = ble_mesh_stop,
        .mesh_link       = ble_mesh_set_direct_connection,
        .mesh_status     = record_mesh_status,
    };
    return net_ble_host_start(&hooks);
}

void ble_access_stop(void)
{
    net_ble_host_stop();
}

app_status_t ble_access_request_unpair(void)
{
    return net_ble_host_request_unpair();
}

uint32_t ble_access_take_unpair_success(void)
{
    return net_ble_host_take_unpair_success();
}

/* 同步输出调试命令受理结果，实际退网由 BLE 协议任务异步完成。 */
static void prv_handle_mesh_command(char *line)
{
    char      action[8]   = { 0 };
    char      extra[2]    = { 0 };
    const int field_count = line != NULL ? sscanf(line, "%*s %7s %1s", action, extra) : 0;

    if (field_count != 1 || strcasecmp(action, "reset") != 0) {
        puts("usage: mesh reset");
        return;
    }
    const app_status_t error = ble_access_request_mesh_reset();
    if (error == APP_OK) {
        puts("mesh reset: accepted; Mesh leave runs asynchronously");
    } else {
        printf("mesh reset: rejected (%s)\r\n", app_status_name(error));
    }
}

static const app_console_command_t mesh_console_command_ = {
    .name    = "mesh",
    .help    = "reset BLE Mesh network state only",
    .handler = prv_handle_mesh_command,
};

/* 将单字节十六进制字符转换为数值，非法字符返回 -1。 */
static int prv_hex_digit_value(char value)
{
    if (value >= '0' && value <= '9') {
        return value - '0';
    }
    if (value >= 'a' && value <= 'f') {
        return value - 'a' + 10;
    }
    if (value >= 'A' && value <= 'F') {
        return value - 'A' + 10;
    }
    return -1;
}

/* 解析冒号分隔或连续十二位十六进制地址，输入按高位到低位写入蓝牙地址数组。 */
static bool prv_parse_mesh_address(const char *text, uint8_t *address)
{
    if (text == NULL || address == NULL) {
        return false;
    }
    const size_t length = strlen(text);
    const size_t step   = length == 17U ? 3U : 2U;
    if (length != 12U && length != 17U) {
        return false;
    }

    uint8_t parsed[NET_BLE_MESH_ADDRESS_LENGTH] = { 0 };
    for (size_t index = 0U; index < NET_BLE_MESH_ADDRESS_LENGTH; ++index) {
        const size_t offset = index * step;
        const int    high   = prv_hex_digit_value(text[offset]);
        const int    low    = prv_hex_digit_value(text[offset + 1U]);
        if (high < 0 || low < 0 ||
            (step == 3U && index + 1U < NET_BLE_MESH_ADDRESS_LENGTH && text[offset + 2U] != ':')) {
            return false;
        }
        parsed[NET_BLE_MESH_ADDRESS_LENGTH - 1U - index] = (uint8_t)((high << 4) | low);
    }
    memcpy(address, parsed, sizeof(parsed));
    return true;
}

/* 将蓝牙地址数组格式化为高位在前的冒号分隔文本。 */
static bool prv_format_mesh_address(const uint8_t *address, char *text, size_t capacity)
{
    const int length = snprintf(
        text, capacity, "%02X:%02X:%02X:%02X:%02X:%02X", (unsigned)address[5], (unsigned)address[4],
        (unsigned)address[3], (unsigned)address[2], (unsigned)address[1], (unsigned)address[0]);
    return length >= 0 && (size_t)length < capacity;
}

/* 展示持久化的 Mesh 地址，或校验后写入工厂分配的新地址。 */
static void prv_handle_mesh_address_command(char *line)
{
    char      action[8]   = { 0 };
    char      value[32]   = { 0 };
    char      extra[2]    = { 0 };
    const int field_count = line != NULL ? sscanf(line, "%*s %7s %31s %1s", action, value, extra) : 0;
    if (field_count == 1 && strcasecmp(action, "show") == 0) {
        uint8_t            address[NET_BLE_MESH_ADDRESS_LENGTH] = { 0 };
        const app_status_t error                                = net_ble_mesh_address_load(address);
        if (error == APP_OK) {
            char text[18] = { 0 };
            if (prv_format_mesh_address(address, text, sizeof(text))) {
                printf("meshaddr: %s (persisted; reboot required if changed)\r\n", text);
            } else {
                puts("meshaddr: format failed");
            }
        } else if (error == STORAGE_BACKEND_NOT_FOUND) {
            puts("meshaddr: not configured");
        } else {
            printf("meshaddr: invalid (%s)\r\n", app_status_name(error));
        }
        fflush(stdout);
        return;
    }
    if (field_count == 2 && strcasecmp(action, "set") == 0) {
        uint8_t address[NET_BLE_MESH_ADDRESS_LENGTH] = { 0 };
        if (!prv_parse_mesh_address(value, address)) {
            puts("meshaddr: rejected (format)");
            fflush(stdout);
            return;
        }
        const app_status_t error = net_ble_mesh_address_save(address);
        if (error == APP_OK) {
            char text[18] = { 0 };
            if (prv_format_mesh_address(address, text, sizeof(text))) {
                printf("meshaddr: set %s; reboot required\r\n", text);
            } else {
                puts("meshaddr: set; reboot required");
            }
        } else if (error == APP_ERR_INVALID_ARG) {
            puts("meshaddr: rejected (static random address required)");
        } else {
            printf("meshaddr: rejected (%s)\r\n", app_status_name(error));
        }
        fflush(stdout);
        return;
    }
    puts("usage: meshaddr show | meshaddr set XX:XX:XX:XX:XX:XX");
    fflush(stdout);
}

static const app_console_command_t mesh_address_console_command_ = {
    .name    = "meshaddr",
    .help    = "show or set persisted Mesh static random address",
    .handler = prv_handle_mesh_address_command,
};

/* 在终端启动前登记 Mesh 命令，保证通用终端只依赖命令表而不依赖 BLE 业务。 */
app_status_t ble_access_register_console_commands(void)
{
    const app_status_t error = app_console_register_command(&mesh_console_command_);
    if (error != APP_OK) {
        return error;
    }
    return app_console_register_command(&mesh_address_console_command_);
}

app_status_t ble_access_request_mesh_reset(void)
{
#if CONFIG_APP_ENABLE_BLE_MESH
    return ble_mesh_request_reset();
#else
    return APP_ERR_NOT_SUPPORTED;
#endif /* CONFIG_APP_ENABLE_BLE_MESH */
}

uint32_t ble_access_take_mesh_reset_success(void)
{
#if CONFIG_APP_ENABLE_BLE_MESH
    return ble_mesh_take_reset_success();
#else
    return 0U;
#endif /* CONFIG_APP_ENABLE_BLE_MESH */
}

void ble_access_confirm_running_image(void)
{
    if (!app_supervisor_ota_boot_allowed())
        return;
    if (!ble_ota_jobs_confirm()) {
        /* 核心启动已通过、BLE 后台不可用时由启动上下文确认；writer 仍检查许可。 */
        ble_ota_confirm_running();
    }
}
