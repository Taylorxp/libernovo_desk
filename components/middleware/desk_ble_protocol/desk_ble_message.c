/**
 * @file desk_ble_message.c
 * @brief 不依赖平台和动态内存的桌面 BLE 消息信封实现。
 */
#include "desk_ble_message.h"

#include <math.h>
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

static bool begin_message(message_writer_t *writer, uint32_t tag, size_t *offset);
static bool end_message(message_writer_t *writer, size_t offset);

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

/** @brief 写入可选整数，未出现字段完全不编码。 */
static bool write_optional_i32(message_writer_t *writer, uint32_t tag, desk_ble_optional_i32_t value)
{
    return !value.present || (write_varint(writer, tag) && write_varint(writer, (uint64_t)(int64_t)value.value));
}

/** @brief 写入可选无符号整数。 */
static bool write_optional_u32(message_writer_t *writer, uint32_t tag, desk_ble_optional_u32_t value)
{
    return !value.present || (write_varint(writer, tag) && write_varint(writer, value.value));
}

/** @brief 写入可选布尔值。 */
static bool write_optional_bool(message_writer_t *writer, uint32_t tag, desk_ble_optional_bool_t value)
{
    return !value.present || (write_varint(writer, tag) && write_varint(writer, value.value ? 1U : 0U));
}

/** @brief 写入可选浮点数，使用 protobuf double 的 little-endian fixed64 编码。 */
static bool write_optional_double(message_writer_t *writer, uint32_t tag, desk_ble_optional_double_t value)
{
    uint64_t bits = 0U;
    if (!value.present)
        return true;
    if (sizeof(value.value) != sizeof(bits))
        return false;
    memcpy(&bits, &value.value, sizeof(bits));
    return write_fixed64(writer, tag, bits);
}

/** @brief 写入可选字符串。 */
static bool write_optional_text(message_writer_t *writer, uint32_t tag, desk_ble_optional_text_t value)
{
    return !value.present || write_slice(writer, tag, value.value);
}

/** @brief 编码原生升降桌状态。 */
static bool write_desk_state(message_writer_t *writer, const desk_ble_desk_state_t *desk)
{
    size_t inner;
    return begin_message(writer, 82U, &inner) && write_optional_i32(writer, 8U, desk->position_mm) &&
           write_optional_i32(writer, 16U, desk->target_mm) && write_optional_u32(writer, 24U, desk->motion) &&
           write_optional_bool(writer, 32U, desk->moving) && write_optional_u32(writer, 48U, desk->error_code) &&
           write_optional_u32(writer, 56U, desk->speed_limit) && write_optional_u32(writer, 64U, desk->run_speed) &&
           write_optional_u32(writer, 72U, desk->current_gear) && write_optional_text(writer, 82U, desk->state_text) &&
           write_optional_text(writer, 90U, desk->error_text) && end_message(writer, inner);
}

/** @brief 编码原生小桌板状态。 */
static bool write_keyboard_state(message_writer_t *writer, const desk_ble_keyboard_state_t *keyboard)
{
    size_t inner;
    return begin_message(writer, 90U, &inner) && write_optional_i32(writer, 8U, keyboard->position_mm) &&
           write_optional_u32(writer, 24U, keyboard->motion) && write_optional_bool(writer, 32U, keyboard->moving) &&
           write_optional_bool(writer, 56U, keyboard->follow_origin_confirmed) &&
           write_optional_u32(writer, 88U, keyboard->follow_safe_distance_mm) &&
           write_optional_u32(writer, 96U, keyboard->target_speed_rpm) &&
           write_optional_text(writer, 106U, keyboard->motor_model) &&
           write_optional_i32(writer, 112U, keyboard->distance_1_mm) &&
           write_optional_i32(writer, 120U, keyboard->distance_2_mm) &&
           write_optional_i32(writer, 128U, keyboard->distance_3_mm) &&
           write_optional_u32(writer, 136U, keyboard->error_1) && write_optional_u32(writer, 144U, keyboard->error_2) &&
           write_optional_u32(writer, 152U, keyboard->error_3) &&
           write_optional_text(writer, 162U, keyboard->follow_status) &&
           write_optional_text(writer, 170U, keyboard->follow_start_reason) &&
           write_optional_text(writer, 178U, keyboard->move_error) && end_message(writer, inner);
}

/** @brief 编码原生步进参数状态。 */
static bool write_stepper_state(message_writer_t *writer, const desk_ble_stepper_state_t *stepper)
{
    size_t inner;
    return begin_message(writer, 98U, &inner) && write_optional_u32(writer, 8U, stepper->speed_rpm) &&
           write_optional_u32(writer, 16U, stepper->acceleration_ms_per_rpm) &&
           write_optional_bool(writer, 32U, stepper->enabled) && write_optional_bool(writer, 40U, stepper->fault) &&
           write_optional_u32(writer, 48U, stepper->error_code) &&
           write_optional_text(writer, 58U, stepper->fault_text) && end_message(writer, inner);
}

/** @brief 编码原生档位状态。 */
static bool write_gear_state(message_writer_t *writer, const desk_ble_gear_state_t *gear)
{
    size_t inner;
    return begin_message(writer, 114U, &inner) && write_optional_bool(writer, 8U, gear->sequence_active) &&
           write_optional_u32(writer, 16U, gear->sequence_phase) && write_slice(writer, 26U, gear->gear_heights_mm) &&
           write_slice(writer, 34U, gear->keyboard_positions_mm) && end_message(writer, inner);
}

/** @brief 编码原生档位关联请求状态。 */
static bool write_gear_action_state(message_writer_t *writer, const desk_ble_gear_action_state_t *action)
{
    size_t inner;
    return begin_message(writer, 186U, &inner) && write_optional_u32(writer, 8U, action->protocol) &&
           write_optional_text(writer, 18U, action->request_id) && write_optional_u32(writer, 24U, action->gear) &&
           write_optional_i32(writer, 32U, action->target_height_mm) &&
           write_optional_double(writer, 41U, action->target_keyboard_mm) &&
           write_optional_text(writer, 50U, action->status) && write_optional_text(writer, 58U, action->error) &&
           write_optional_text(writer, 66U, action->initial_error) && end_message(writer, inner);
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
        (message->is_delta && message->base_state_seq == 0U) || !begin_message(writer, 98U, &outer) ||
        !write_slice(writer, 10U, message->device_id) || !write_slice(writer, 18U, message->boot_id) ||
        !write_fixed64(writer, 25U, message->state_seq) || !write_fixed64(writer, 33U, message->sampled_at_ms) ||
        !write_varint(writer, 40U) || !write_varint(writer, message->online ? 1U : 0U) || !write_varint(writer, 48U) ||
        !write_varint(writer, message->is_delta ? 1U : 0U) || !write_fixed64(writer, 57U, message->base_state_seq) ||
        !write_optional_text(writer, 66U, message->model)) {
        return false;
    }
    if (message->has_native_state &&
        (!write_desk_state(writer, &message->desk) || !write_keyboard_state(writer, &message->keyboard) ||
         !write_stepper_state(writer, &message->stepper) || !write_gear_state(writer, &message->gear))) {
        return false;
    }
    if (message->has_native_state && !write_gear_action_state(writer, &message->gear_action))
        return false;
    if ((!message->has_native_state || message->legacy_object.size != 0U) &&
        !write_slice(writer, 178U, message->legacy_object)) {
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

static bool skip_field(message_reader_t *reader, uint32_t wire);

/** @brief 读取可选整数并在重复时拒绝。 */
static bool read_optional_i32(message_reader_t *reader, uint64_t key, desk_ble_optional_i32_t *target)
{
    uint64_t value;
    if (target->present || (key & 7U) != 0U || !read_varint(reader, &value) ||
        (value > UINT32_MAX && value < UINT64_MAX - (uint64_t)INT32_MAX))
        return false;
    target->value   = (int32_t)(uint32_t)value;
    target->present = true;
    return true;
}

/** @brief 读取可选无符号整数并在重复时拒绝。 */
static bool read_optional_u32(message_reader_t *reader, uint64_t key, desk_ble_optional_u32_t *target)
{
    uint64_t value;
    if (target->present || (key & 7U) != 0U || !read_varint(reader, &value) || value > UINT32_MAX)
        return false;
    target->value   = (uint32_t)value;
    target->present = true;
    return true;
}

/** @brief 读取可选布尔值并拒绝重复或越界值。 */
static bool read_optional_bool(message_reader_t *reader, uint64_t key, desk_ble_optional_bool_t *target)
{
    uint64_t value;
    if (target->present || (key & 7U) != 0U || !read_varint(reader, &value) || value > 1U)
        return false;
    target->value   = value != 0U;
    target->present = true;
    return true;
}

/** @brief 读取可选 double，并拒绝重复字段或非法浮点值。 */
static bool read_optional_double(message_reader_t *reader, uint64_t key, desk_ble_optional_double_t *target)
{
    uint64_t bits  = 0U;
    double   value = 0.0;
    if (target->present || (key & 7U) != 1U || sizeof(value) != sizeof(bits) || !read_fixed64(reader, &bits)) {
        return false;
    }
    memcpy(&value, &bits, sizeof(value));
    if (!isfinite(value))
        return false;
    target->value   = value;
    target->present = true;
    return true;
}

/** @brief 读取可选字符串并校验 UTF-8。 */
static bool read_optional_text(message_reader_t *reader, uint64_t key, desk_ble_optional_text_t *target)
{
    if (target->present || (key & 7U) != 2U || !read_slice(reader, &target->value) ||
        !valid_utf8(target->value.data, target->value.size))
        return false;
    target->present = true;
    return true;
}

/** @brief 解析原生升降桌状态。 */
static bool read_desk_state(desk_ble_bytes_t bytes, desk_ble_message_t *message)
{
    message_reader_t reader = { bytes.data, bytes.size, 0U };
    while (reader.position < reader.size) {
        uint64_t key;
        if (!read_varint(&reader, &key) || key < 8U || key > UINT32_MAX)
            return false;
        if (key == 8U && !read_optional_i32(&reader, key, &message->desk.position_mm))
            return false;
        if (key == 16U && !read_optional_i32(&reader, key, &message->desk.target_mm))
            return false;
        if (key == 24U && !read_optional_u32(&reader, key, &message->desk.motion))
            return false;
        if (key == 32U && !read_optional_bool(&reader, key, &message->desk.moving))
            return false;
        if (key == 48U && !read_optional_u32(&reader, key, &message->desk.error_code))
            return false;
        if (key == 56U && !read_optional_u32(&reader, key, &message->desk.speed_limit))
            return false;
        if (key == 64U && !read_optional_u32(&reader, key, &message->desk.run_speed))
            return false;
        if (key == 72U && !read_optional_u32(&reader, key, &message->desk.current_gear))
            return false;
        if (key == 82U && !read_optional_text(&reader, key, &message->desk.state_text))
            return false;
        if (key == 90U && !read_optional_text(&reader, key, &message->desk.error_text))
            return false;
        if (key != 8U && key != 16U && key != 24U && key != 32U && key != 48U && key != 56U && key != 64U &&
            key != 72U && key != 82U && key != 90U && !skip_field(&reader, (uint32_t)(key & 7U)))
            return false;
    }
    message->has_native_state = true;
    return true;
}

/** @brief 解析原生小桌板状态。 */
static bool read_keyboard_state(desk_ble_bytes_t bytes, desk_ble_message_t *message)
{
    message_reader_t reader = { bytes.data, bytes.size, 0U };
    while (reader.position < reader.size) {
        uint64_t key;
        if (!read_varint(&reader, &key) || key < 8U || key > UINT32_MAX)
            return false;
        if (key == 8U && !read_optional_i32(&reader, key, &message->keyboard.position_mm))
            return false;
        if (key == 24U && !read_optional_u32(&reader, key, &message->keyboard.motion))
            return false;
        if (key == 32U && !read_optional_bool(&reader, key, &message->keyboard.moving))
            return false;
        if (key == 56U && !read_optional_bool(&reader, key, &message->keyboard.follow_origin_confirmed))
            return false;
        if (key == 88U && !read_optional_u32(&reader, key, &message->keyboard.follow_safe_distance_mm))
            return false;
        if (key == 96U && !read_optional_u32(&reader, key, &message->keyboard.target_speed_rpm))
            return false;
        if (key == 106U && !read_optional_text(&reader, key, &message->keyboard.motor_model))
            return false;
        if (key == 112U && !read_optional_i32(&reader, key, &message->keyboard.distance_1_mm))
            return false;
        if (key == 120U && !read_optional_i32(&reader, key, &message->keyboard.distance_2_mm))
            return false;
        if (key == 128U && !read_optional_i32(&reader, key, &message->keyboard.distance_3_mm))
            return false;
        if (key == 136U && !read_optional_u32(&reader, key, &message->keyboard.error_1))
            return false;
        if (key == 144U && !read_optional_u32(&reader, key, &message->keyboard.error_2))
            return false;
        if (key == 152U && !read_optional_u32(&reader, key, &message->keyboard.error_3))
            return false;
        if (key == 162U && !read_optional_text(&reader, key, &message->keyboard.follow_status))
            return false;
        if (key == 170U && !read_optional_text(&reader, key, &message->keyboard.follow_start_reason))
            return false;
        if (key == 178U && !read_optional_text(&reader, key, &message->keyboard.move_error))
            return false;
        if (!(key == 8U || (key >= 24U && key <= 40U && (key & 7U) == 0U) || key == 56U || key == 64U || key == 74U ||
              key == 82U || key == 88U || key == 96U || key == 106U || key == 112U || key == 120U || key == 128U ||
              key == 136U || key == 144U || key == 152U || key == 162U || key == 170U || key == 178U) &&
            !skip_field(&reader, (uint32_t)(key & 7U)))
            return false;
    }
    message->has_native_state = true;
    return true;
}

/** @brief 解析原生步进参数状态。 */
static bool read_stepper_state(desk_ble_bytes_t bytes, desk_ble_message_t *message)
{
    message_reader_t reader = { bytes.data, bytes.size, 0U };
    while (reader.position < reader.size) {
        uint64_t key;
        if (!read_varint(&reader, &key) || key < 8U || key > UINT32_MAX)
            return false;
        if (key == 8U && !read_optional_u32(&reader, key, &message->stepper.speed_rpm))
            return false;
        if (key == 16U && !read_optional_u32(&reader, key, &message->stepper.acceleration_ms_per_rpm))
            return false;
        if (key == 32U && !read_optional_bool(&reader, key, &message->stepper.enabled))
            return false;
        if (key == 40U && !read_optional_bool(&reader, key, &message->stepper.fault))
            return false;
        if (key == 48U && !read_optional_u32(&reader, key, &message->stepper.error_code))
            return false;
        if (key == 58U && !read_optional_text(&reader, key, &message->stepper.fault_text))
            return false;
        if (key != 8U && key != 16U && key != 24U && key != 32U && key != 40U && key != 48U && key != 58U &&
            !skip_field(&reader, (uint32_t)(key & 7U)))
            return false;
    }
    message->has_native_state = true;
    return true;
}

/** @brief 解析原生档位状态，数组原始字节由上层按 varint 解码。 */
static bool read_gear_state(desk_ble_bytes_t bytes, desk_ble_message_t *message)
{
    message_reader_t reader = { bytes.data, bytes.size, 0U };
    while (reader.position < reader.size) {
        uint64_t key;
        if (!read_varint(&reader, &key) || key < 8U || key > UINT32_MAX)
            return false;
        if (key == 8U && !read_optional_bool(&reader, key, &message->gear.sequence_active))
            return false;
        if (key == 16U && !read_optional_u32(&reader, key, &message->gear.sequence_phase))
            return false;
        if (key == 26U && !read_slice(&reader, &message->gear.gear_heights_mm))
            return false;
        if (key == 34U && !read_slice(&reader, &message->gear.keyboard_positions_mm))
            return false;
        if (key != 8U && key != 16U && key != 26U && key != 34U && !skip_field(&reader, (uint32_t)(key & 7U)))
            return false;
    }
    message->has_native_state = true;
    return true;
}

/** @brief 解析原生档位关联请求状态。 */
static bool read_gear_action_state(desk_ble_bytes_t bytes, desk_ble_message_t *message)
{
    message_reader_t reader = { bytes.data, bytes.size, 0U };
    while (reader.position < reader.size) {
        uint64_t key;
        if (!read_varint(&reader, &key) || key < 8U || key > UINT32_MAX)
            return false;
        if (key == 8U && !read_optional_u32(&reader, key, &message->gear_action.protocol))
            return false;
        if (key == 18U && !read_optional_text(&reader, key, &message->gear_action.request_id))
            return false;
        if (key == 24U && !read_optional_u32(&reader, key, &message->gear_action.gear))
            return false;
        if (key == 32U && !read_optional_i32(&reader, key, &message->gear_action.target_height_mm))
            return false;
        if (key == 41U && !read_optional_double(&reader, key, &message->gear_action.target_keyboard_mm))
            return false;
        if (key == 50U && !read_optional_text(&reader, key, &message->gear_action.status))
            return false;
        if (key == 58U && !read_optional_text(&reader, key, &message->gear_action.error))
            return false;
        if (key == 66U && !read_optional_text(&reader, key, &message->gear_action.initial_error))
            return false;
        if (key != 8U && key != 18U && key != 24U && key != 32U && key != 41U && key != 50U && key != 58U &&
            key != 66U && !skip_field(&reader, (uint32_t)(key & 7U)))
            return false;
    }
    message->has_native_state = true;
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
    uint64_t         seen   = 0U;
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
        uint64_t         key;
        uint64_t         value;
        uint32_t         number;
        desk_ble_bytes_t value_bytes;
        if (!read_varint(&reader, &key) || key < 8U || key > UINT32_MAX) {
            return false;
        }
        number = (uint32_t)(key >> 3U);
        if (number <= 63U &&
            ((number >= 1U && number <= 8U) || (number >= 10U && number <= 14U) || number == 22U || number == 23U)) {
            if ((seen & (1ULL << number)) != 0U) {
                return false;
            }
            seen |= 1ULL << number;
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
        } else if (key == 48U) {
            if (!read_varint(&reader, &value) || value > 1U) {
                return false;
            }
            message->is_delta = value != 0U;
        } else if (key == 57U) {
            if (!read_fixed64(&reader, &message->base_state_seq)) {
                return false;
            }
        } else if (key == 66U) {
            if (!read_optional_text(&reader, key, &message->model)) {
                return false;
            }
        } else if (key == 82U) {
            if (!read_slice(&reader, &value_bytes) || !read_desk_state(value_bytes, message)) {
                return false;
            }
        } else if (key == 90U) {
            if (!read_slice(&reader, &value_bytes) || !read_keyboard_state(value_bytes, message)) {
                return false;
            }
        } else if (key == 98U) {
            if (!read_slice(&reader, &value_bytes) || !read_stepper_state(value_bytes, message)) {
                return false;
            }
        } else if (key == 114U) {
            if (!read_slice(&reader, &value_bytes) || !read_gear_state(value_bytes, message)) {
                return false;
            }
        } else if (key == 186U) {
            if (!read_slice(&reader, &value_bytes) || !read_gear_action_state(value_bytes, message)) {
                return false;
            }
        } else if (key == 178U) {
            if (!read_slice(&reader, &message->legacy_object)) {
                return false;
            }
        } else if (
            (number >= 1U && number <= 8U) || (number >= 10U && number <= 23U) ||
            !skip_field(&reader, (uint32_t)(key & 7U))) {
            return false;
        }
    }
    return (message->legacy_object.size != 0U || message->has_native_state) && message->device_id.size > 0U &&
           message->device_id.size <= DESK_BLE_DEVICE_ID_LIMIT && message->boot_id.size > 0U &&
           message->boot_id.size <= DESK_BLE_BOOT_ID_LIMIT && (!message->is_delta || message->base_state_seq != 0U);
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
