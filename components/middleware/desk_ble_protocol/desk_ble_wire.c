/**
 * @file desk_ble_wire.c
 * @brief Legacy 与 Message 共用 Protobuf 原语及 UTF-8 校验，不包含业务字段。
 */
#include "desk_ble_wire.h"

#include <string.h>

/** @copydoc desk_ble_wire_write_varint */
bool desk_ble_wire_write_varint(desk_ble_wire_writer_t *writer, uint64_t value)
{
    do {
        uint8_t byte = (uint8_t)(value & 0x7fU);
        value >>= 7U;
        if (writer->size >= writer->capacity) {
            return false;
        }
        writer->data[writer->size++] = (uint8_t)(byte | (value != 0U ? 0x80U : 0U));
    } while (value != 0U);
    return true;
}

/** @copydoc desk_ble_wire_begin_message */
bool desk_ble_wire_begin_message(desk_ble_wire_writer_t *writer, uint32_t tag, size_t *offset)
{
    if (!desk_ble_wire_write_varint(writer, tag) || writer->size == writer->capacity) {
        return false;
    }
    *offset = writer->size++;
    return true;
}

/** @copydoc desk_ble_wire_end_message */
bool desk_ble_wire_end_message(desk_ble_wire_writer_t *writer, size_t offset)
{
    uint8_t                bytes[5];
    desk_ble_wire_writer_t length = { bytes, sizeof(bytes), 0U };
    size_t                 payload_size;
    size_t                 shift;
    if (offset >= writer->size) {
        return false;
    }
    payload_size = writer->size - offset - 1U;
    if (!desk_ble_wire_write_varint(&length, payload_size)) {
        return false;
    }
    shift = length.size - 1U;
    if (shift > writer->capacity - writer->size) {
        return false;
    }
    memmove(writer->data + offset + length.size, writer->data + offset + 1U, payload_size);
    memcpy(writer->data + offset, bytes, length.size);
    writer->size += shift;
    return true;
}

/** @copydoc desk_ble_wire_valid_utf8 */
bool desk_ble_wire_valid_utf8(const uint8_t *bytes, size_t size)
{
    size_t index = 0U;
    while (index < size) {
        uint32_t      codepoint;
        uint32_t      minimum;
        unsigned      continuation;
        const uint8_t first = bytes[index++];
        if (first < 0x80U) {
            continue;
        }
        if (first >= 0xc2U && first <= 0xdfU) {
            codepoint    = first & 0x1fU;
            minimum      = 0x80U;
            continuation = 1U;
        } else if (first >= 0xe0U && first <= 0xefU) {
            codepoint    = first & 0x0fU;
            minimum      = 0x800U;
            continuation = 2U;
        } else if (first >= 0xf0U && first <= 0xf4U) {
            codepoint    = first & 0x07U;
            minimum      = 0x10000U;
            continuation = 3U;
        } else {
            return false;
        }
        if (continuation > size - index) {
            return false;
        }
        while (continuation-- > 0U) {
            const uint8_t byte = bytes[index++];
            if ((byte & 0xc0U) != 0x80U) {
                return false;
            }
            codepoint = (codepoint << 6U) | (byte & 0x3fU);
        }
        if (codepoint < minimum || codepoint > 0x10ffffU || (codepoint >= 0xd800U && codepoint <= 0xdfffU)) {
            return false;
        }
    }
    return true;
}

/** @copydoc desk_ble_wire_read_varint */
bool desk_ble_wire_read_varint(desk_ble_wire_reader_t *reader, uint64_t *value)
{
    uint64_t result = 0U;
    unsigned shift;
    for (shift = 0U; shift < 70U; shift += 7U) {
        uint8_t byte;
        if (reader->position >= reader->size) {
            return false;
        }
        byte = reader->data[reader->position++];
        if (shift == 63U && (byte & 0xfeU) != 0U) {
            return false;
        }
        result |= (uint64_t)(byte & 0x7fU) << shift;
        if ((byte & 0x80U) == 0U) {
            *value = result;
            return true;
        }
    }
    return false;
}
