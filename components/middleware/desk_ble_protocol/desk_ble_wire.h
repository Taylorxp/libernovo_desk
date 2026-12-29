/**
 * @file desk_ble_wire.h
 * @brief BLE Legacy 与 Message 编解码器内部共用的有界游标及线格式原语。
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/** @brief 有界写入状态。 */
typedef struct desk_ble_wire_writer {
    uint8_t *data;     /**< 目标缓冲。 */
    size_t   capacity; /**< 缓冲容量。 */
    size_t   size;     /**< 已写入长度。 */
} desk_ble_wire_writer_t;

/** @brief 有界读取状态。 */
typedef struct desk_ble_wire_reader {
    const uint8_t *data;     /**< 输入缓冲。 */
    size_t         size;     /**< 总长度。 */
    size_t         position; /**< 当前偏移。 */
} desk_ble_wire_reader_t;

/**
 * @brief 编码 varint。
 * @param writer 有界输出游标（有效缓冲及位置）。
 * @param value 待编码整数。
 * @return 全部编码成功时为 true；容量不足保留已写的前缀。
 */
bool desk_ble_wire_write_varint(desk_ble_wire_writer_t *writer, uint64_t value);

/**
 * @brief 写入字段标签并预留长度。
 * @param writer 有界输出游标。
 * @param tag Protobuf 字段标签。
 * @param offset 成功时返回长度位置。
 * @return 成功为 true，容量不足为 false。
 */
bool desk_ble_wire_begin_message(desk_ble_wire_writer_t *writer, uint32_t tag, size_t *offset);

/**
 * @brief 写回嵌套消息长度，必要时移动载荷。
 * @param writer 有界输出游标。
 * @param offset 对应 begin 返回的位置。
 * @return 成功为 true，位置错误或容量不足为 false。
 */
bool desk_ble_wire_end_message(desk_ble_wire_writer_t *writer, size_t offset);

/**
 * @brief 校验 UTF-8，拒绝过长形式、代理项和越界码点。
 * @param bytes 输入字节（size 非零时有效）。
 * @param size 字节数。
 * @return 合法 UTF-8 为 true；零字节由调用方按字段约束处理。
 */
bool desk_ble_wire_valid_utf8(const uint8_t *bytes, size_t size);

/**
 * @brief 读取 varint 并拒绝溢出或截断；保留 Legacy/Message 对非最短编码的接受语义。
 * @param reader 有界输入游标。
 * @param value 成功时写入解码值。
 * @return 成功为 true，失败时已消费前缀不回退。
 */
bool desk_ble_wire_read_varint(desk_ble_wire_reader_t *reader, uint64_t *value);
