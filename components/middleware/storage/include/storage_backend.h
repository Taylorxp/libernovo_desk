/**
 * @file storage_backend.h
 * @brief 可移植的同步存储会话；键名、值格式、提交时机及迁移规则归调用模块。
 */
#pragma once
#include "app_status.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 缺失的持久化命名空间或键；保留 OD2 已有状态码，不等于通用 NOT_FOUND。 */
enum {
    STORAGE_BACKEND_NOT_FOUND = 0x1102
};
/** @brief 只读打开不创建命名空间；读写允许创建。 */
typedef enum storage_backend_access {
    STORAGE_BACKEND_READ_ONLY,
    STORAGE_BACKEND_READ_WRITE
} storage_backend_access_t;
/** @brief 调用者持有，使用前零初始化，不得复制已打开的会话。 */
typedef struct storage_backend_session {
    uintptr_t opaque_handle;
    bool      opened;
} storage_backend_session_t;
/** @brief 对一个已打开会话内键的同步借用。 */
typedef struct storage_backend_record {
    const storage_backend_session_t *session;
    const char                      *key_name;
} storage_backend_record_t;

#ifndef __cplusplus
/** @brief 创建仅在本作用域使用的记录引用，不复制键字符串。 */
#define STORAGE_BACKEND_RECORD(s, k) (&(const storage_backend_record_t){ .session = (s), .key_name = (k) })
#endif /* !__cplusplus */

/** @brief 启动默认后端，保留 OD2 原有恢复策略和最后一次初始化的错误码。 */
app_status_t storage_backend_start(void);
/** @brief 打开默认分区的会话，原样返回存储错误；成功后必须显式关闭。 */
app_status_t
storage_backend_open(storage_backend_session_t *session, const char *namespace_name, storage_backend_access_t access);
/** @brief 关闭会话，不隐式提交；对未打开的会话无操作。 */
void storage_backend_close(storage_backend_session_t *session);
/** @brief 显式提交；不关闭会话。 */
app_status_t storage_backend_commit(const storage_backend_session_t *session);
/** @brief 一次读取可变长度 blob，输入容量，输出实际长度。旧版本记录可短于缓冲区。 */
app_status_t storage_backend_get_blob_into(const storage_backend_record_t *record, void *data, size_t *size_bytes);
/** @brief 按 blob 类型写入指定字节，不隐式提交。 */
app_status_t storage_backend_set_blob(const storage_backend_record_t *record, const void *data, size_t size_bytes);
/** @brief 按原有类型读取 U8。 */
app_status_t storage_backend_get_u8(const storage_backend_record_t *record, uint8_t *value);
/** @brief 按原有类型写入 U8，不隐式提交。 */
app_status_t storage_backend_set_u8(const storage_backend_record_t *record, uint8_t value);
/** @brief 按原有类型读取 U16。 */
app_status_t storage_backend_get_u16(const storage_backend_record_t *record, uint16_t *value);
/** @brief 按原有类型写入 U16，不隐式提交。 */
app_status_t storage_backend_set_u16(const storage_backend_record_t *record, uint16_t value);
/** @brief 写入以 NUL 结尾的原生字符串记录，不隐式提交。 */
app_status_t storage_backend_set_string(const storage_backend_record_t *record, const char *data);

#ifdef __cplusplus
}
#endif
