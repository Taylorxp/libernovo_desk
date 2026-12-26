/** @file app_log_backend_esp_idf.h @brief 保持 ESP-IDF 级别过滤和参数求值语义的日志宏后端。 */

#pragma once

#include "esp_log.h"

/** 输出 Error 级别日志，仅用于任务上下文。 */
#define APP_LOGE(...) ESP_LOGE(__VA_ARGS__)
/** 输出 Warning 级别日志，仅用于任务上下文。 */
#define APP_LOGW(...) ESP_LOGW(__VA_ARGS__)
/** 输出 Info 级别日志，仅用于任务上下文。 */
#define APP_LOGI(...) ESP_LOGI(__VA_ARGS__)
/** 输出 Debug 级别日志，仅用于任务上下文。 */
#define APP_LOGD(...) ESP_LOGD(__VA_ARGS__)
/** 输出 Verbose 级别日志，仅用于任务上下文。 */
#define APP_LOGV(...) ESP_LOGV(__VA_ARGS__)
/** 输出 Info 级别十六进制缓冲区日志，仅用于任务上下文。 */
#define APP_LOG_BUFFER_HEX_INFO(tag, data, size) ESP_LOG_BUFFER_HEX_LEVEL(tag, data, size, ESP_LOG_INFO)
