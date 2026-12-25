/**
 * @file app_log.h
 * @brief 升降桌统一日志接口与平台后端适配。
 */

#pragma once

/* 默认使用 ESP-IDF；独立 host 测试可显式选择 NONE。 */
#if !defined(CONFIG_APP_LOG_BACKEND_ESP_IDF) && !defined(CONFIG_APP_LOG_BACKEND_NONE)
#define CONFIG_APP_LOG_BACKEND_ESP_IDF 1
#endif /* !CONFIG_APP_LOG_BACKEND_ESP_IDF && !CONFIG_APP_LOG_BACKEND_NONE */

#if defined(CONFIG_APP_LOG_BACKEND_ESP_IDF) && defined(CONFIG_APP_LOG_BACKEND_NONE)
#error "Select exactly one app_log backend"
#elif defined(CONFIG_APP_LOG_BACKEND_ESP_IDF)

#include "app_log_backend_esp_idf.h"

#elif defined(CONFIG_APP_LOG_BACKEND_NONE)

/** 保留编译引用，关闭日志时不执行实参。 */
static inline void app_log_discard(const char *tag, const char *format, ...)
{
    (void)tag;
    (void)format;
}

/** 关闭日志时保留类型检查且不执行实参。 */
#define APP_LOG_DISCARD(...)              \
    do {                                  \
        if (0) {                          \
            app_log_discard(__VA_ARGS__); \
        }                                 \
    } while (0)

/** 丢弃 Error 级别日志。 */
#define APP_LOGE(...) APP_LOG_DISCARD(__VA_ARGS__)
/** 丢弃 Warning 级别日志。 */
#define APP_LOGW(...) APP_LOG_DISCARD(__VA_ARGS__)
/** 丢弃 Info 级别日志。 */
#define APP_LOGI(...) APP_LOG_DISCARD(__VA_ARGS__)
/** 丢弃 Debug 级别日志。 */
#define APP_LOGD(...) APP_LOG_DISCARD(__VA_ARGS__)
/** 丢弃 Verbose 级别日志。 */
#define APP_LOGV(...) APP_LOG_DISCARD(__VA_ARGS__)
/** 丢弃十六进制缓冲区日志。 */
#define APP_LOG_BUFFER_HEX_INFO(tag, data, size) \
    do {                                         \
        if (0) {                                 \
            (void)(tag);                         \
            (void)(data);                        \
            (void)(size);                        \
        }                                        \
    } while (0)

#endif /* CONFIG_APP_LOG_BACKEND_ESP_IDF && CONFIG_APP_LOG_BACKEND_NONE */
