/**
 * @file app_log.h
 * @brief 统一项目日志宏，保持英文日志正文和模块标签。
 */
#ifndef OD2_PLATFORM_APP_LOG_H
#define OD2_PLATFORM_APP_LOG_H

#include "esp_log.h"

/* 以下宏只用于项目日志，格式参数按 ESP-IDF 规则检查。 */
#define APP_LOGE(tag, format, ...)               ESP_LOGE(tag, format, ##__VA_ARGS__)
#define APP_LOGW(tag, format, ...)               ESP_LOGW(tag, format, ##__VA_ARGS__)
#define APP_LOGI(tag, format, ...)               ESP_LOGI(tag, format, ##__VA_ARGS__)
#define APP_LOGD(tag, format, ...)               ESP_LOGD(tag, format, ##__VA_ARGS__)
#define APP_LOG_BUFFER_HEX_INFO(tag, data, size) ESP_LOG_BUFFER_HEX_INFO(tag, data, size)

#endif /* !OD2_PLATFORM_APP_LOG_H */
