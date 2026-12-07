/**
 * @file desk_ble_message.c
 * @brief 不依赖平台和动态内存的桌面 BLE 消息信封实现。
 */
#include "desk_ble_message.h"

#include <string.h>

#define DESK_BLE_MESSAGE_LIMIT       8192U
#define DESK_BLE_REQUEST_ID_LIMIT    64U
#define DESK_BLE_DEVICE_ID_LIMIT     64U
#define DESK_BLE_BOOT_ID_LIMIT       64U
#define DESK_BLE_ERROR_CODE_LIMIT    64U
#define DESK_BLE_ERROR_MESSAGE_LIMIT 256U

/** @brief 有界写入状态。 */
typedef struct message_writer {
    uint8_t *data;     /**< 目标缓冲。 */
    size_t   capacity; /**< 缓冲容量。 */
    size_t   size;     /**< 已写入长度。 */
} message_writer_t;

/** @brief 有界读取状态。 */
typedef struct message_reader {
    const uint8_t *data;     /**< 输入缓冲。 */
    size_t         size;     /**< 总长度。 */
    size_t         position; /**< 当前偏移。 */
} message_reader_t;

/** @brief 编码 varint。 */
static bool write_varint(message_writer_t *writer, uint64_t value)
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

/** @brief 写入 length-delimited 切片。 */
static bool write_slice(message_writer_t *writer, uint32_t tag, desk_ble_bytes_t value)
{
    if ((value.data == NULL && value.size != 0U) || !write_varint(writer, tag) || !write_varint(writer, value.size) ||
        value.size > writer->capacity - writer->size) {
        return false;
    }
    if (value.size != 0U) {
        memcpy(writer->data + writer->size, value.data, value.size);
        writer->size += value.size;
    }
    return true;
}

/** @brief 写入 fixed64 值。 */
static bool write_fixed64(message_writer_t *writer, uint32_t tag, uint64_t value)
{
    unsigned shift;
    if (!write_varint(writer, tag) || writer->capacity - writer->size < 8U) {
        return false;
    }
    for (shift = 0U; shift < 64U; shift += 8U) {
        writer->data[writer->size++] = (uint8_t)(value >> shift);
    }
    return true;
}

/** @brief 开始一个嵌套消息。 */
static bool begin_message(message_writer_t *writer, uint32_t tag, size_t *offset)
{
    if (!write_varint(writer, tag) || writer->size == writer->capacity) {
        return false;
    }
    *offset = writer->size++;
    return true;
}

/** @brief 写回嵌套消息长度。 */
static bool end_message(message_writer_t *writer, size_t offset)
{
    uint8_t          bytes[5];
    message_writer_t length = { bytes, sizeof(bytes), 0U };
    size_t           payload_size;
    size_t           shift;
    if (offset >= writer->size) {
        return false;
    }
    payload_size = writer->size - offset - 1U;
    if (!write_varint(&length, payload_size)) {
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

/** @brief 校验请求标识字符和长度。 */
static bool valid_request_id(desk_ble_bytes_t value)
{
    size_t index;
    if (value.data == NULL || value.size == 0U || value.size > DESK_BLE_REQUEST_ID_LIMIT) {
        return false;
    }
    for (index = 0U; index < value.size; ++index) {
        uint8_t c = value.data[index];
        if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '.' || c == '_' ||
              c == ':' || c == '-')) {
            return false;
        }
    }
    return true;
}

/** @brief 验证 UTF-8，拒绝过长形式、代理项和越界码点。 */
static bool valid_utf8(const uint8_t *bytes, size_t size)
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

/** @brief 检查事件字段的长度、字符及可选请求标识。 */
static bool valid_event(const desk_ble_message_t *message)
{
    return valid_request_id(message->event_code) && message->event_detail.size <= DESK_BLE_ERROR_MESSAGE_LIMIT &&
           (message->event_detail.data != NULL || message->event_detail.size == 0U) &&
           valid_utf8(message->event_detail.data, message->event_detail.size) &&
           (message->event_request_id.size == 0U || valid_request_id(message->event_request_id));
}

/** @brief 检查协议文本切片的长度和 UTF-8 合法性。 */
static bool valid_bounded_text(desk_ble_bytes_t value, size_t limit, bool non_empty)
{
    return (value.data != NULL || value.size == 0U) && value.size <= limit && (!non_empty || value.size != 0U) &&
           valid_utf8(value.data, value.size);
}

/** @brief 编码固件更新开始消息。 */
static bool write_firmware_update_begin(message_writer_t *writer, const desk_ble_message_t *message)
{
    size_t inner;
    return valid_request_id(message->update_id) && valid_bounded_text(message->component, 64U, true) &&
           valid_bounded_text(message->image_version, 64U, true) && message->image_size_bytes != 0U &&
           message->image_sha256.size == 32U && begin_message(writer, 306U, &inner) &&
           write_slice(writer, 10U, message->update_id) && write_slice(writer, 18U, message->component) &&
           write_slice(writer, 26U, message->image_version) && write_varint(writer, 32U) &&
           write_varint(writer, message->image_size_bytes) && write_slice(writer, 42U, message->image_sha256) &&
           end_message(writer, inner);
}

/** @brief 编码固件更新数据分块。 */
static bool write_firmware_update_chunk(message_writer_t *writer, const desk_ble_message_t *message)
{
    size_t inner;
    return valid_request_id(message->update_id) && message->chunk_data.data != NULL && message->chunk_data.size != 0U &&
           message->chunk_data.size <= 4096U && begin_message(writer, 314U, &inner) &&
           write_slice(writer, 10U, message->update_id) && write_varint(writer, 16U) &&
           write_varint(writer, message->chunk_offset) && write_slice(writer, 26U, message->chunk_data) &&
           end_message(writer, inner);
}

/** @brief 编码固件更新完成消息。 */
static bool write_firmware_update_finish(message_writer_t *writer, const desk_ble_message_t *message)
{
    size_t inner;
    return valid_request_id(message->update_id) && begin_message(writer, 322U, &inner) &&
           write_slice(writer, 10U, message->update_id) && end_message(writer, inner);
}

/** @brief 编码命令请求及其 oneof。 */
static bool write_command(message_writer_t *writer, const desk_ble_message_t *message)
{
    size_t outer;
    size_t inner;
    if (!valid_request_id(message->request_id) || !begin_message(writer, 82U, &outer) ||
        !write_slice(writer, 10U, message->request_id)) {
        return false;
    }
    if (message->kind == DESK_BLE_MESSAGE_GET_STATE) {
        if (!write_varint(writer, 298U) || !write_varint(writer, 0U)) {
            return false;
        }
    } else if (message->kind == DESK_BLE_MESSAGE_FIRMWARE_UPDATE_BEGIN) {
        if (!write_firmware_update_begin(writer, message)) {
            return false;
        }
    } else if (message->kind == DESK_BLE_MESSAGE_FIRMWARE_UPDATE_CHUNK) {
        if (!write_firmware_update_chunk(writer, message)) {
            return false;
        }
    } else if (message->kind == DESK_BLE_MESSAGE_FIRMWARE_UPDATE_FINISH) {
        if (!write_firmware_update_finish(writer, message)) {
            return false;
        }
    } else if (
        !begin_message(writer, 330U, &inner) || !write_slice(writer, 10U, message->legacy_object) ||
        !end_message(writer, inner)) {
        return false;
    }
    return end_message(writer, outer);
}

/** @brief 编码设备回执。 */
static bool write_response(message_writer_t *writer, const desk_ble_message_t *message)
{
    size_t outer;
    if (!valid_request_id(message->request_id) || message->result < 1U || message->result > 4U ||
        message->error_code.size > DESK_BLE_ERROR_CODE_LIMIT ||
        message->error_message.size > DESK_BLE_ERROR_MESSAGE_LIMIT || !begin_message(writer, 90U, &outer) ||
        !write_slice(writer, 10U, message->request_id) || !write_varint(writer, 16U) ||
        !write_varint(writer, message->result) || !write_slice(writer, 26U, message->error_code) ||
        !write_slice(writer, 34U, message->error_message) || !write_fixed64(writer, 41U, message->state_seq)) {
        return false;
    }
    return end_message(writer, outer);
}

/** @brief 编码设备全量状态及其旧字段对象。 */
static bool write_state(message_writer_t *writer, const desk_ble_message_t *message)
{
    size_t outer;
    if (message->device_id.size == 0U || message->device_id.size > DESK_BLE_DEVICE_ID_LIMIT ||
        message->boot_id.size == 0U || message->boot_id.size > DESK_BLE_BOOT_ID_LIMIT ||
        !begin_message(writer, 98U, &outer) || !write_slice(writer, 10U, message->device_id) ||
        !write_slice(writer, 18U, message->boot_id) || !write_fixed64(writer, 25U, message->state_seq) ||
        !write_fixed64(writer, 33U, message->sampled_at_ms) || !write_varint(writer, 40U) ||
        !write_varint(writer, message->online ? 1U : 0U) || !write_slice(writer, 178U, message->legacy_object)) {
        return false;
    }
    return end_message(writer, outer);
}

/** @brief 编码设备诊断事件。 */
static bool write_event(message_writer_t *writer, const desk_ble_message_t *message)
{
    size_t outer;
    return valid_event(message) && begin_message(writer, 106U, &outer) &&
           write_slice(writer, 10U, message->event_code) && write_slice(writer, 18U, message->event_detail) &&
           write_slice(writer, 26U, message->event_request_id) && end_message(writer, outer);
}

bool desk_ble_message_encode(const desk_ble_message_t *message, desk_ble_message_output_t *output)
{
    message_writer_t writer;
    bool             written = false;
    if (message == NULL || output == NULL || output->data == NULL) {
        return false;
    }
    output->size    = 0U;
    writer.data     = output->data;
    writer.capacity = output->capacity < DESK_BLE_MESSAGE_LIMIT ? output->capacity : DESK_BLE_MESSAGE_LIMIT;
    writer.size     = 0U;
    if (!write_varint(&writer, 8U) || !write_varint(&writer, 1U) || !write_varint(&writer, 16U) ||
        !write_varint(&writer, message->message_id) || !write_fixed64(&writer, 25U, message->sent_at_ms)) {
        return false;
    }
    if (message->kind == DESK_BLE_MESSAGE_COMMAND || message->kind == DESK_BLE_MESSAGE_GET_STATE ||
        message->kind == DESK_BLE_MESSAGE_FIRMWARE_UPDATE_BEGIN ||
        message->kind == DESK_BLE_MESSAGE_FIRMWARE_UPDATE_CHUNK ||
        message->kind == DESK_BLE_MESSAGE_FIRMWARE_UPDATE_FINISH) {
        written = write_command(&writer, message);
    } else if (message->kind == DESK_BLE_MESSAGE_RESPONSE) {
        written = write_response(&writer, message);
    } else if (message->kind == DESK_BLE_MESSAGE_STATE) {
        written = write_state(&writer, message);
    } else if (message->kind == DESK_BLE_MESSAGE_EVENT) {
        written = write_event(&writer, message);
    }
    if (written) {
        output->size = writer.size;
    }
    return written;
}

/** @brief 读取 varint 并拒绝溢出。 */
static bool read_varint(message_reader_t *reader, uint64_t *value)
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

/** @brief 读取 length-delimited 切片。 */
static bool read_slice(message_reader_t *reader, desk_ble_bytes_t *value)
{
    uint64_t length;
    if (!read_varint(reader, &length) || length > reader->size - reader->position) {
        return false;
    }
    value->data = reader->data + reader->position;
    value->size = (size_t)length;
    reader->position += (size_t)length;
    return true;
}

/** @brief 读取 fixed64。 */
static bool read_fixed64(message_reader_t *reader, uint64_t *value)
{
    uint64_t number = 0U;
    unsigned shift;
    if (reader->size - reader->position < 8U) {
        return false;
    }
    for (shift = 0U; shift < 64U; shift += 8U) {
        number |= (uint64_t)reader->data[reader->position++] << shift;
    }
    *value = number;
    return true;
}

/** @brief 跳过未知字段以保持 Protobuf 向后兼容。 */
static bool skip_field(message_reader_t *reader, uint32_t wire)
{
    uint64_t         number;
    desk_ble_bytes_t bytes;
    if (wire == 0U) {
        return read_varint(reader, &number);
    }
    if (wire == 1U) {
        return read_fixed64(reader, &number);
    }
    if (wire == 2U) {
        return read_slice(reader, &bytes);
    }
    if (wire == 5U && reader->size - reader->position >= 4U) {
        reader->position += 4U;
        return true;
    }
    return false;
}

/** @brief 读取 LegacyCommand 内的对象字段。 */
static bool read_legacy_command(desk_ble_bytes_t bytes, desk_ble_message_t *message)
{
    message_reader_t reader = { bytes.data, bytes.size, 0U };
    bool             found  = false;
    while (reader.position < reader.size) {
        uint64_t key;
        if (!read_varint(&reader, &key) || key < 8U || key > UINT32_MAX) {
            return false;
        }
        if (key == 10U && !found) {
            found = read_slice(&reader, &message->legacy_object);
            if (!found) {
                return false;
            }
        } else if ((key >> 3U) == 1U || !skip_field(&reader, (uint32_t)(key & 7U))) {
            return false;
        }
    }
    return found;
}

/** @brief 读取固件更新开始消息并校验必填字段。 */
static bool read_firmware_update_begin(desk_ble_bytes_t bytes, desk_ble_message_t *message)
{
    message_reader_t reader = { bytes.data, bytes.size, 0U };
    uint32_t         seen   = 0U;
    while (reader.position < reader.size) {
        uint64_t key;
        uint64_t value;
        uint32_t number;
        if (!read_varint(&reader, &key) || key < 8U || key > UINT32_MAX) {
            return false;
        }
        number = (uint32_t)(key >> 3U);
        if (number >= 1U && number <= 5U) {
            if ((seen & (1U << number)) != 0U) {
                return false;
            }
            seen |= 1U << number;
        }
        if (key == 10U) {
            if (!read_slice(&reader, &message->update_id)) {
                return false;
            }
        } else if (key == 18U) {
            if (!read_slice(&reader, &message->component)) {
                return false;
            }
        } else if (key == 26U) {
            if (!read_slice(&reader, &message->image_version)) {
                return false;
            }
        } else if (key == 32U) {
            if (!read_varint(&reader, &value) || value > UINT32_MAX) {
                return false;
            }
            message->image_size_bytes = (uint32_t)value;
        } else if (key == 42U) {
            if (!read_slice(&reader, &message->image_sha256)) {
                return false;
            }
        } else if ((number >= 1U && number <= 5U) || !skip_field(&reader, (uint32_t)(key & 7U))) {
            return false;
        }
    }
    return valid_request_id(message->update_id) && valid_bounded_text(message->component, 64U, true) &&
           valid_bounded_text(message->image_version, 64U, true) && message->image_size_bytes != 0U &&
           message->image_sha256.size == 32U;
}

/** @brief 读取固件更新分块并校验数据长度。 */
static bool read_firmware_update_chunk(desk_ble_bytes_t bytes, desk_ble_message_t *message)
{
    message_reader_t reader = { bytes.data, bytes.size, 0U };
    uint32_t         seen   = 0U;
    while (reader.position < reader.size) {
        uint64_t key;
        uint64_t value;
        uint32_t number;
        if (!read_varint(&reader, &key) || key < 8U || key > UINT32_MAX) {
            return false;
        }
        number = (uint32_t)(key >> 3U);
        if (number >= 1U && number <= 3U) {
            if ((seen & (1U << number)) != 0U) {
                return false;
            }
            seen |= 1U << number;
        }
        if (key == 10U) {
            if (!read_slice(&reader, &message->update_id)) {
                return false;
            }
        } else if (key == 16U) {
            if (!read_varint(&reader, &value) || value > UINT32_MAX) {
                return false;
            }
            message->chunk_offset = (uint32_t)value;
        } else if (key == 26U) {
            if (!read_slice(&reader, &message->chunk_data)) {
                return false;
            }
        } else if ((number >= 1U && number <= 3U) || !skip_field(&reader, (uint32_t)(key & 7U))) {
            return false;
        }
    }
    return valid_request_id(message->update_id) && message->chunk_data.data != NULL && message->chunk_data.size != 0U &&
           message->chunk_data.size <= 4096U;
}

/** @brief 读取固件更新完成消息。 */
static bool read_firmware_update_finish(desk_ble_bytes_t bytes, desk_ble_message_t *message)
{
    message_reader_t reader = { bytes.data, bytes.size, 0U };
    bool             found  = false;
    while (reader.position < reader.size) {
        uint64_t key;
        if (!read_varint(&reader, &key) || key < 8U || key > UINT32_MAX) {
            return false;
        }
        if (key == 10U && !found) {
            found = read_slice(&reader, &message->update_id);
            if (!found) {
                return false;
            }
        } else if ((key >> 3U) == 1U || !skip_field(&reader, (uint32_t)(key & 7U))) {
            return false;
        }
    }
    return found && valid_request_id(message->update_id);
}

/** @brief 读取命令请求，拒绝重复 oneof。 */
static bool read_command(desk_ble_bytes_t bytes, desk_ble_message_t *message)
{
    message_reader_t reader      = { bytes.data, bytes.size, 0U };
    bool             has_request = false;
    bool             has_command = false;
    while (reader.position < reader.size) {
        uint64_t         key;
        desk_ble_bytes_t value;
        if (!read_varint(&reader, &key) || key < 8U || key > UINT32_MAX) {
            return false;
        }
        if (key == 10U && !has_request) {
            has_request = read_slice(&reader, &message->request_id);
            if (!has_request) {
                return false;
            }
        } else if ((key == 298U || key == 306U || key == 314U || key == 322U || key == 330U) && !has_command) {
            if (!read_slice(&reader, &value)) {
                return false;
            }
            has_command = true;
            if (key == 298U) {
                message->kind = DESK_BLE_MESSAGE_GET_STATE;
            } else if (key == 306U) {
                message->kind = DESK_BLE_MESSAGE_FIRMWARE_UPDATE_BEGIN;
            } else if (key == 314U) {
                message->kind = DESK_BLE_MESSAGE_FIRMWARE_UPDATE_CHUNK;
            } else if (key == 322U) {
                message->kind = DESK_BLE_MESSAGE_FIRMWARE_UPDATE_FINISH;
            } else {
                message->kind = DESK_BLE_MESSAGE_COMMAND;
            }
            if (key == 330U && !read_legacy_command(value, message)) {
                return false;
            }
            if (key == 306U && !read_firmware_update_begin(value, message)) {
                return false;
            }
            if (key == 314U && !read_firmware_update_chunk(value, message)) {
                return false;
            }
            if (key == 322U && !read_firmware_update_finish(value, message)) {
                return false;
            }
        } else if (
            (key >> 3U) == 1U || ((key >> 3U) >= 10U && (key >> 3U) <= 41U) ||
            !skip_field(&reader, (uint32_t)(key & 7U))) {
            return false;
        }
    }
    return has_request && has_command && valid_request_id(message->request_id);
}

/** @brief 读取命令回执。 */
static bool read_response(desk_ble_bytes_t bytes, desk_ble_message_t *message)
{
    message_reader_t reader = { bytes.data, bytes.size, 0U };
    uint32_t         seen   = 0U;
    while (reader.position < reader.size) {
        uint64_t key;
        uint64_t value;
        uint32_t number;
        if (!read_varint(&reader, &key) || key < 8U || key > UINT32_MAX) {
            return false;
        }
        number = (uint32_t)(key >> 3U);
        if (number <= 5U) {
            if ((seen & (1U << number)) != 0U) {
                return false;
            }
            seen |= 1U << number;
        }
        if (key == 10U) {
            if (!read_slice(&reader, &message->request_id)) {
                return false;
            }
        } else if (key == 16U) {
            if (!read_varint(&reader, &value) || value > UINT32_MAX) {
                return false;
            }
            message->result = (uint32_t)value;
        } else if (key == 26U) {
            if (!read_slice(&reader, &message->error_code)) {
                return false;
            }
        } else if (key == 34U) {
            if (!read_slice(&reader, &message->error_message)) {
                return false;
            }
        } else if (key == 41U) {
            if (!read_fixed64(&reader, &message->state_seq)) {
                return false;
            }
        } else if (number <= 5U || !skip_field(&reader, (uint32_t)(key & 7U))) {
            return false;
        }
    }
    return valid_request_id(message->request_id) && message->result >= 1U && message->result <= 4U &&
           message->error_code.size <= DESK_BLE_ERROR_CODE_LIMIT &&
           message->error_message.size <= DESK_BLE_ERROR_MESSAGE_LIMIT;
}

/** @brief 读取状态并拒绝暂不能核验的类型化投影。 */
static bool read_state(desk_ble_bytes_t bytes, desk_ble_message_t *message)
{
    message_reader_t reader = { bytes.data, bytes.size, 0U };
    uint32_t         seen   = 0U;
    while (reader.position < reader.size) {
        uint64_t key;
        uint64_t value;
        uint32_t number;
        if (!read_varint(&reader, &key) || key < 8U || key > UINT32_MAX) {
            return false;
        }
        number = (uint32_t)(key >> 3U);
        if ((number >= 1U && number <= 5U) || number == 22U) {
            if ((seen & (1U << number)) != 0U) {
                return false;
            }
            seen |= 1U << number;
        }
        if (key == 10U) {
            if (!read_slice(&reader, &message->device_id)) {
                return false;
            }
        } else if (key == 18U) {
            if (!read_slice(&reader, &message->boot_id)) {
                return false;
            }
        } else if (key == 25U) {
            if (!read_fixed64(&reader, &message->state_seq)) {
                return false;
            }
        } else if (key == 33U) {
            if (!read_fixed64(&reader, &message->sampled_at_ms)) {
                return false;
            }
        } else if (key == 40U) {
            if (!read_varint(&reader, &value) || value > 1U) {
                return false;
            }
            message->online = value != 0U;
        } else if (key == 178U) {
            if (!read_slice(&reader, &message->legacy_object)) {
                return false;
            }
        } else if (
            (number >= 1U && number <= 5U) || (number >= 10U && number <= 22U) ||
            !skip_field(&reader, (uint32_t)(key & 7U))) {
            return false;
        }
    }
    return (seen & (1U << 22U)) != 0U && message->device_id.size > 0U &&
           message->device_id.size <= DESK_BLE_DEVICE_ID_LIMIT && message->boot_id.size > 0U &&
           message->boot_id.size <= DESK_BLE_BOOT_ID_LIMIT;
}

/** @brief 读取设备事件并拒绝重复或类型错误的字段。 */
static bool read_event(desk_ble_bytes_t bytes, desk_ble_message_t *message)
{
    message_reader_t reader = { bytes.data, bytes.size, 0U };
    uint32_t         seen   = 0U;
    while (reader.position < reader.size) {
        uint64_t          key;
        uint32_t          number;
        desk_ble_bytes_t *target;
        if (!read_varint(&reader, &key) || key < 8U || key > UINT32_MAX) {
            return false;
        }
        number = (uint32_t)(key >> 3U);
        if (number >= 1U && number <= 3U) {
            if ((seen & (1U << number)) != 0U || (key & 7U) != 2U) {
                return false;
            }
            seen |= 1U << number;
            target = number == 1U ? &message->event_code
                                  : (number == 2U ? &message->event_detail : &message->event_request_id);
            if (!read_slice(&reader, target)) {
                return false;
            }
        } else if (!skip_field(&reader, (uint32_t)(key & 7U))) {
            return false;
        }
    }
    return valid_event(message);
}

bool desk_ble_message_decode(const uint8_t *bytes, size_t size, desk_ble_message_t *message)
{
    message_reader_t reader  = { bytes, size, 0U };
    uint32_t         seen    = 0U;
    uint64_t         version = 0U;
    if (bytes == NULL || message == NULL || size == 0U || size > DESK_BLE_MESSAGE_LIMIT) {
        return false;
    }
    memset(message, 0, sizeof(*message));
    while (reader.position < reader.size) {
        uint64_t         key;
        uint32_t         number;
        desk_ble_bytes_t body;
        if (!read_varint(&reader, &key) || key < 8U || key > UINT32_MAX) {
            return false;
        }
        number = (uint32_t)(key >> 3U);
        if (number <= 3U) {
            if ((seen & (1U << number)) != 0U) {
                return false;
            }
            seen |= 1U << number;
        }
        if (key == 8U) {
            if (!read_varint(&reader, &version)) {
                return false;
            }
        } else if (key == 16U) {
            if (!read_varint(&reader, &message->message_id)) {
                return false;
            }
        } else if (key == 25U) {
            if (!read_fixed64(&reader, &message->sent_at_ms)) {
                return false;
            }
        } else if (key == 82U || key == 90U || key == 98U || key == 106U) {
            if (message->kind != DESK_BLE_MESSAGE_NONE || !read_slice(&reader, &body)) {
                return false;
            }
            if (key == 82U) {
                if (!read_command(body, message)) {
                    return false;
                }
            } else if (key == 90U) {
                message->kind = DESK_BLE_MESSAGE_RESPONSE;
                if (!read_response(body, message)) {
                    return false;
                }
            } else if (key == 98U) {
                message->kind = DESK_BLE_MESSAGE_STATE;
                if (!read_state(body, message)) {
                    return false;
                }
            } else {
                message->kind = DESK_BLE_MESSAGE_EVENT;
                if (!read_event(body, message)) {
                    return false;
                }
            }
        } else if (number <= 3U || (number >= 10U && number <= 13U) || !skip_field(&reader, (uint32_t)(key & 7U))) {
            return false;
        }
    }
    return version == 1U && message->kind != DESK_BLE_MESSAGE_NONE;
}
