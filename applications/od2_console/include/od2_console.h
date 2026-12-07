/**
 * @file od2_console.h
 * @brief 声明可注册命令的 USB 文本调试终端。
 */
#ifndef OD2_CONSOLE_H
#define OD2_CONSOLE_H

#include "esp_err.h"

/** 调试命令处理回调，参数为包含命令和参数的完整输入行。 */
typedef void (*od2_console_command_handler_fn)(char *line);

/** 调试命令名称、帮助文本和处理回调。 */
typedef struct od2_console_command {
    const char *name;
    const char *help;
    od2_console_command_handler_fn handler;
} od2_console_command_t;

/** 在终端启动前注册一项命令。 */
esp_err_t od2_console_register_command(const od2_console_command_t *command);

/** 启动 USB Serial/JTAG 调试终端。 */
esp_err_t od2_console_start(void);
void od2_console_stop(void);

#endif /* OD2_CONSOLE_H */
