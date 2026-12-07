/**
 * @file od2_console.c
 * @brief 提供 USB Serial/JTAG 行编辑、基础命令和动态命令注册。
 */
#include "od2_console.h"

#include <stdbool.h>
#include <ctype.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "driver/usb_serial_jtag.h"
#include "esp_app_desc.h"
#include "esp_log.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

enum {
    CONSOLE_LINE_BYTES = 128U,
    CONSOLE_MAX_COMMANDS = 20U,
    CONSOLE_RX_BYTES = 256U,
    CONSOLE_TX_BYTES = 512U,
    CONSOLE_TASK_STACK_BYTES = 4096U,
    CONSOLE_TASK_PRIORITY = 5U,
};

static const char *TAG = "od2_console";
static const od2_console_command_t *s_commands[CONSOLE_MAX_COMMANDS];
static size_t s_command_count;
static StaticTask_t s_task_control;
static StackType_t s_task_stack[CONSOLE_TASK_STACK_BYTES / sizeof(StackType_t)];
static TaskHandle_t s_task;
static bool s_started;
static bool s_installed;

/* 输出提示符并立即刷新，便于串口工具稳定显示。 */
static void print_prompt(void)
{
    fputs("od2_console > ", stdout);
    fflush(stdout);
}

/* 输出基础命令和所有运行时注册命令。 */
static void print_help(void)
{
    puts("");
    puts("Commands:");
    /* 帮助列表不再公开问号别名。 */
    puts("  help            - show help");
    puts("  version         - show firmware version");
    puts("  reboot          - restart ESP32-S3");
    for (size_t index = 0U; index < s_command_count; ++index) {
        const size_t name_length = strlen(s_commands[index]->name);
        printf("  %s", s_commands[index]->name);
        for (size_t padding = name_length; padding < 15U; ++padding) {
            putchar(' ');
        }
        printf(" - %s\r\n", s_commands[index]->help);
    }
    putchar('\r');
    putchar('\n');
    fflush(stdout);
}

/* 输出当前固件描述信息。 */
static void print_version(void)
{
    const esp_app_desc_t *description = esp_app_get_description();
    printf("version: %s\r\n", description != NULL ? description->version : "unknown");
    fflush(stdout);
}

/* 提取并规范化首个命令字，参数部分不在这里拆分。 */
static size_t get_command(const char *line, char *command, size_t capacity)
{
    size_t length = 0U;
    if (line == NULL || command == NULL || capacity == 0U) {
        return 0U;
    }
    while (line[length] != '\0' && !isspace((unsigned char)line[length])) {
        if (length + 1U >= capacity) {
            return 0U;
        }
        command[length] = (char)tolower((unsigned char)line[length]);
        ++length;
    }
    command[length] = '\0';
    return length;
}

/* 执行基础命令或分派给注册命令处理器。 */
static void dispatch_line(char *line)
{
    char command[32];
    if (get_command(line, command, sizeof(command)) == 0U) {
        return;
    }
    /* 基础帮助仅由 help 命令触发。 */
    if (strcmp(command, "help") == 0) {
        print_help();
        return;
    }
    if (strcmp(command, "version") == 0) {
        print_version();
        return;
    }
    if (strcmp(command, "reboot") == 0) {
        puts("reboot: accepted");
        fflush(stdout);
        vTaskDelay(pdMS_TO_TICKS(100U));
        esp_restart();
    }
    for (size_t index = 0U; index < s_command_count; ++index) {
        if (strcmp(command, s_commands[index]->name) == 0) {
            s_commands[index]->handler(line);
            return;
        }
    }
    ESP_LOGI(TAG, "Unknown command: %s", command);
    /* 问号作为普通未知命令处理，不再自动输出帮助。 */
    if (strcmp(command, "?") != 0) {
        print_help();
    }
}

/* 从 USB FIFO 逐字节接收，完成回显、退格和整行分派。 */
static void console_task(void *context)
{
    (void)context;
    char line[CONSOLE_LINE_BYTES] = { 0 };
    size_t length = 0U;
    uint8_t value = 0U;
    bool skip_lf = false;

    print_help();
    print_prompt();
    while (s_started) {
        const int received = usb_serial_jtag_read_bytes(&value, 1U, pdMS_TO_TICKS(100U));
        if (received <= 0) {
            continue;
        }
        if (value == '\n' && skip_lf) {
            skip_lf = false;
            continue;
        }
        skip_lf = value == '\r';
        if (value == '\r' || value == '\n') {
            putchar('\n');
            line[length] = '\0';
            if (length > 0U) {
                dispatch_line(line);
            }
            length = 0U;
            print_prompt();
        } else if (value == '\b' || value == 0x7FU) {
            if (length > 0U) {
                --length;
                fputs("\b \b", stdout);
                fflush(stdout);
            }
        } else if (isprint((unsigned char)value)) {
            if (length < sizeof(line) - 1U) {
                line[length++] = (char)value;
                putchar(value);
                fflush(stdout);
            } else {
                puts("\r\nLine too long");
                length = 0U;
                print_prompt();
            }
        }
    }
    vTaskSuspend(NULL);
}

esp_err_t od2_console_register_command(const od2_console_command_t *command)
{
    if (command == NULL || command->name == NULL || command->help == NULL ||
        command->handler == NULL || command->name[0] == '\0' || s_started) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_command_count >= CONSOLE_MAX_COMMANDS) {
        return ESP_ERR_NO_MEM;
    }
    for (size_t index = 0U; index < s_command_count; ++index) {
        if (strcmp(command->name, s_commands[index]->name) == 0) {
            return ESP_ERR_INVALID_STATE;
        }
    }
    s_commands[s_command_count++] = command;
    return ESP_OK;
}

esp_err_t od2_console_start(void)
{
    if (s_started) {
        return ESP_OK;
    }
    if (!usb_serial_jtag_is_driver_installed()) {
        usb_serial_jtag_driver_config_t config = {
            .tx_buffer_size = CONSOLE_TX_BYTES,
            .rx_buffer_size = CONSOLE_RX_BYTES,
        };
        if (usb_serial_jtag_driver_install(&config) != ESP_OK) {
            return ESP_FAIL;
        }
        s_installed = true;
    }
    s_started = true;
    s_task = xTaskCreateStatic(console_task, "usb_console", CONSOLE_TASK_STACK_BYTES / sizeof(StackType_t), NULL,
                               CONSOLE_TASK_PRIORITY, s_task_stack, &s_task_control);
    if (s_task == NULL) {
        s_started = false;
        if (s_installed) {
            (void)usb_serial_jtag_driver_uninstall();
            s_installed = false;
        }
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

void od2_console_stop(void)
{
    if (!s_started) {
        return;
    }
    s_started = false;
    vTaskDelete(s_task);
    s_task = NULL;
    if (s_installed) {
        (void)usb_serial_jtag_driver_uninstall();
        s_installed = false;
    }
}
