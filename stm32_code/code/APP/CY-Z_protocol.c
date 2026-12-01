#include "CY-Z_protocol.h"

#include <string.h>

/**
 * @brief 功能：从字节数组读取 16 位小端整数。
 * @note 用法：仅供本文件解析协议字段时内部调用。
 */
static uint16_t cyz_read_u16_le(const uint8_t *data)
{
    return (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}

/**
 * @brief 功能：从字节数组读取 32 位小端整数。
 * @note 用法：仅供本文件解析协议字段时内部调用。
 */
static uint32_t cyz_read_u32_le(const uint8_t *data)
{
    return (uint32_t)data[0] |
           ((uint32_t)data[1] << 8) |
           ((uint32_t)data[2] << 16) |
           ((uint32_t)data[3] << 24);
}

/**
 * @brief 功能：把 16 位整数写成小端字节序。
 * @note 用法：仅供本文件打包协议字段时内部调用。
 */
static void cyz_write_u16_le(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
}

/**
 * @brief 功能：把 32 位整数写成小端字节序。
 * @note 用法：仅供本文件打包协议字段时内部调用。
 */
static void cyz_write_u32_le(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
    data[2] = (uint8_t)(value >> 16);
    data[3] = (uint8_t)(value >> 24);
}

/**
 * @brief 功能：从小端字节数组还原单精度浮点数。
 * @note 用法：仅供遥测和比例因子解析函数内部调用。
 */
static float cyz_read_float_le(const uint8_t *data)
{
    uint32_t bits = cyz_read_u32_le(data);
    float value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

/**
 * @brief 功能：计算数据块的 Modbus CRC16。
 * @note 用法：传入数据地址和长度；空数据可用长度 0。
 */
uint16_t CYZ_CRC16_Modbus(const uint8_t *data, uint16_t length)
{
    uint16_t crc = 0xFFFFU;
    uint16_t i;
    uint8_t bit;

    if ((data == 0) && (length != 0U)) {
        return 0U;
    }

    for (i = 0U; i < length; ++i) {
        crc ^= data[i];
        for (bit = 0U; bit < 8U; ++bit) {
            if ((crc & 1U) != 0U) {
                crc = (uint16_t)((crc >> 1) ^ 0xA001U);
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

/**
 * @brief 功能：校验并解析一帧遥测数据。
 * @note 用法：传入完整遥测帧、长度和输出结构体。
 */
CYZ_Status CYZ_ParseTelemetry(const uint8_t *frame, uint16_t length,
                                    CYZ_Telemetry *telemetry)
{
    if ((frame == 0) || (telemetry == 0)) return CYZ_ERROR_ARGUMENT;
    if (length != CYZ_TELEMETRY_FRAME_SIZE) return CYZ_ERROR_LENGTH;
    if ((frame[0] != 0xAAU) || (frame[1] != 0x55U)) return CYZ_ERROR_HEADER;
    if ((frame[14] != 0x55U) || (frame[15] != 0xAAU)) return CYZ_ERROR_TAIL;
    if (cyz_read_u16_le(&frame[12]) != CYZ_CRC16_Modbus(&frame[2], 10U)) {
        return CYZ_ERROR_CRC;
    }
    telemetry->sequence = cyz_read_u16_le(&frame[2]);
    telemetry->angle_deg = cyz_read_float_le(&frame[4]);
    telemetry->gyro_filtered_dps = cyz_read_float_le(&frame[8]);
    return CYZ_OK;
}

/**
 * @brief 功能：校验并解析一帧控制命令 ACK。
 * @note 用法：传入完整 ACK 帧、长度和输出结构体。
 */
CYZ_Status CYZ_ParseAck(const uint8_t *frame, uint16_t length,
                              CYZ_Ack *ack)
{
    if ((frame == 0) || (ack == 0)) return CYZ_ERROR_ARGUMENT;
    if (length != CYZ_ACK_FRAME_SIZE) return CYZ_ERROR_LENGTH;
    if ((frame[0] != 0xA5U) || (frame[1] != 0x5BU)) return CYZ_ERROR_HEADER;
    if (frame[7] != 0x5BU) return CYZ_ERROR_TAIL;
    if (cyz_read_u16_le(&frame[5]) != CYZ_CRC16_Modbus(&frame[2], 3U)) {
        return CYZ_ERROR_CRC;
    }
    ack->command = frame[2];
    ack->result = frame[3];
    ack->sequence = frame[4];
    return CYZ_OK;
}

/**
 * @brief 功能：校验并解析比例因子响应帧。
 * @note 用法：传入完整响应帧、长度和输出结构体。
 */
CYZ_Status CYZ_ParseScaleResponse(const uint8_t *frame, uint16_t length,
                                        CYZ_ScaleResponse *response)
{
    if ((frame == 0) || (response == 0)) return CYZ_ERROR_ARGUMENT;
    if (length != CYZ_SCALE_FRAME_SIZE) return CYZ_ERROR_LENGTH;
    if ((frame[0] != 0xA5U) || (frame[1] != 0x5CU)) return CYZ_ERROR_HEADER;
    if (frame[11] != 0x5CU) return CYZ_ERROR_TAIL;
    if (cyz_read_u16_le(&frame[9]) != CYZ_CRC16_Modbus(&frame[2], 7U)) {
        return CYZ_ERROR_CRC;
    }
    if ((frame[2] != CYZ_CMD_GET_SCALE) || (frame[8] != 0U)) {
        return CYZ_ERROR_VALUE;
    }
    response->command = frame[2];
    response->sequence = frame[3];
    response->gyro_scale_factor = cyz_read_float_le(&frame[4]);
    return CYZ_OK;
}

/**
 * @brief 功能：校验并解析 Bootloader 心跳帧。
 * @note 用法：传入完整心跳帧、长度和输出结构体。
 */
CYZ_Status CYZ_ParseBootHeartbeat(const uint8_t *frame, uint16_t length,
                                        CYZ_BootHeartbeat *heartbeat)
{
    if ((frame == 0) || (heartbeat == 0)) return CYZ_ERROR_ARGUMENT;
    if (length != CYZ_BOOT_HEARTBEAT_FRAME_SIZE) return CYZ_ERROR_LENGTH;
    if ((frame[0] != 0xC5U) || (frame[1] != 0x5CU)) return CYZ_ERROR_HEADER;
    if (frame[7] != 0x5CU) return CYZ_ERROR_TAIL;
    if (cyz_read_u16_le(&frame[5]) != CYZ_CRC16_Modbus(&frame[2], 3U)) {
        return CYZ_ERROR_CRC;
    }
    heartbeat->state = frame[2];
    heartbeat->app_valid = frame[3];
    heartbeat->remaining_seconds = frame[4];
    return CYZ_OK;
}

/**
 * @brief 功能：校验并解析 Bootloader 命令应答帧。
 * @note 用法：传入完整应答帧、长度和输出结构体。
 */
CYZ_Status CYZ_ParseBootAck(const uint8_t *frame, uint16_t length,
                                  CYZ_BootAck *ack)
{
    if ((frame == 0) || (ack == 0)) return CYZ_ERROR_ARGUMENT;
    if (length != CYZ_BOOT_ACK_FRAME_SIZE) return CYZ_ERROR_LENGTH;
    if ((frame[0] != 0xC5U) || (frame[1] != 0x5BU)) return CYZ_ERROR_HEADER;
    if (frame[9] != 0x5BU) return CYZ_ERROR_TAIL;
    if (cyz_read_u16_le(&frame[7]) != CYZ_CRC16_Modbus(&frame[2], 5U)) {
        return CYZ_ERROR_CRC;
    }
    ack->command = frame[2];
    ack->result = frame[3];
    ack->sequence = frame[4];
    ack->detail = cyz_read_u16_le(&frame[5]);
    return CYZ_OK;
}

/**
 * @brief 功能：打包一帧普通控制命令。
 * @note 用法：提供至少 CYZ_COMMAND_FRAME_SIZE 字节的输出缓冲区。
 */
uint16_t CYZ_PackCommand(uint8_t *frame, uint8_t command,
                            uint8_t parameter, uint8_t sequence)
{
    uint16_t crc;
    if (frame == 0) return 0U;
    frame[0] = 0xA5U;
    frame[1] = 0x5AU;
    frame[2] = command;
    frame[3] = parameter;
    frame[4] = sequence;
    crc = CYZ_CRC16_Modbus(&frame[2], 3U);
    cyz_write_u16_le(&frame[5], crc);
    frame[7] = 0x5AU;
    return CYZ_COMMAND_FRAME_SIZE;
}

/**
 * @brief 功能：按统一格式打包 Bootloader 命令帧。
 * @note 用法：仅供各 Bootloader 打包接口内部调用。
 */
static uint16_t cyz_pack_boot(uint8_t *frame, uint8_t command,
                                 uint8_t sequence, const uint8_t *payload,
                                 uint16_t payload_length)
{
    uint16_t crc;
    uint16_t total_length;
    if ((frame == 0) || ((payload == 0) && (payload_length != 0U))) return 0U;
    if (payload_length > CYZ_BOOT_MAX_PAYLOAD_SIZE) return 0U;
    frame[0] = 0xC5U;
    frame[1] = 0x5AU;
    frame[2] = command;
    frame[3] = sequence;
    cyz_write_u16_le(&frame[4], payload_length);
    if (payload_length != 0U) memcpy(&frame[6], payload, payload_length);
    crc = CYZ_CRC16_Modbus(&frame[2], (uint16_t)(4U + payload_length));
    cyz_write_u16_le(&frame[6U + payload_length], crc);
    frame[8U + payload_length] = 0x5AU;
    total_length = (uint16_t)(9U + payload_length);
    return total_length;
}

/**
 * @brief 功能：打包包含固件大小和 CRC32 的升级开始帧。
 * @note 用法：提供至少 17 字节的输出缓冲区。
 */
uint16_t CYZ_PackBootStart(uint8_t *frame, uint8_t sequence,
                              uint32_t total_size, uint32_t image_crc32)
{
    uint8_t payload[8];
    cyz_write_u32_le(&payload[0], total_size);
    cyz_write_u32_le(&payload[4], image_crc32);
    return cyz_pack_boot(frame, CYZ_BOOT_CMD_START, sequence, payload, 8U);
}

/**
 * @brief 功能：打包带偏移地址的固件数据帧。
 * @note 用法：数据块长度不得超过 CYZ_BOOT_MAX_DATA_SIZE。
 */
uint16_t CYZ_PackBootData(uint8_t *frame, uint8_t sequence,
                             uint32_t offset, const uint8_t *data,
                             uint16_t data_length)
{
    uint8_t payload[CYZ_BOOT_MAX_PAYLOAD_SIZE];
    if ((data == 0) || (data_length == 0U) ||
        (data_length > CYZ_BOOT_MAX_DATA_SIZE)) return 0U;
    cyz_write_u32_le(&payload[0], offset);
    cyz_write_u16_le(&payload[4], data_length);
    memcpy(&payload[6], data, data_length);
    return cyz_pack_boot(frame, CYZ_BOOT_CMD_DATA, sequence,
                            payload, (uint16_t)(6U + data_length));
}

/**
 * @brief 功能：打包升级结束命令帧。
 * @note 用法：固件数据全部发送后生成此帧。
 */
uint16_t CYZ_PackBootEnd(uint8_t *frame, uint8_t sequence)
{
    return cyz_pack_boot(frame, CYZ_BOOT_CMD_END, sequence, 0, 0U);
}

/**
 * @brief 功能：打包升级中止命令帧。
 * @note 用法：需要取消升级时生成此帧。
 */
uint16_t CYZ_PackBootAbort(uint8_t *frame, uint8_t sequence)
{
    return cyz_pack_boot(frame, CYZ_BOOT_CMD_ABORT, sequence, 0, 0U);
}

/**
 * @brief 功能：清空并初始化流式协议解析器。
 * @note 用法：开始接收前或串口出错后调用。
 */
void CYZ_StreamParser_Init(CYZ_StreamParser *parser)
{
    if (parser != 0) memset(parser, 0, sizeof(*parser));
}

/**
 * @brief 功能：判断字节是否可能是协议帧的首字节。
 * @note 用法：仅供流解析器同步帧头时内部调用。
 */
static uint8_t cyz_is_first_header(uint8_t byte)
{
    return (uint8_t)((byte == 0xAAU) || (byte == 0xA5U) || (byte == 0xC5U));
}

/**
 * @brief 功能：解析失败后根据当前字节重新同步帧头。
 * @note 用法：仅供流解析器遇到无效帧头时内部调用。
 */
static void cyz_parser_resync(CYZ_StreamParser *parser, uint8_t byte)
{
    parser->position = 0U;
    parser->expected_length = 0U;
    if (cyz_is_first_header(byte) != 0U) {
        parser->buffer[0] = byte;
        parser->position = 1U;
    }
}

/**
 * @brief 功能：逐字节解析 CY-Z 数据流并输出完整帧。
 * @note 用法：每收到一个字节调用一次，并检查输出帧的 type。
 */
CYZ_Status CYZ_StreamParser_Input(CYZ_StreamParser *parser,
                                        uint8_t byte, CYZ_Frame *frame)
{
    CYZ_Status status;
    if ((parser == 0) || (frame == 0)) return CYZ_ERROR_ARGUMENT;
    frame->type = CYZ_FRAME_NONE;

    if (parser->position == 0U) {
        if (cyz_is_first_header(byte) != 0U) {
            parser->buffer[0] = byte;
            parser->position = 1U;
        }
        return CYZ_OK;
    }

    if (parser->position == 1U) {
        if ((parser->buffer[0] == 0xAAU) && (byte == 0x55U)) {
            parser->expected_length = CYZ_TELEMETRY_FRAME_SIZE;
        } else if ((parser->buffer[0] == 0xA5U) && (byte == 0x5BU)) {
            parser->expected_length = CYZ_ACK_FRAME_SIZE;
        } else if ((parser->buffer[0] == 0xA5U) && (byte == 0x5CU)) {
            parser->expected_length = CYZ_SCALE_FRAME_SIZE;
        } else if ((parser->buffer[0] == 0xC5U) && (byte == 0x5CU)) {
            parser->expected_length = CYZ_BOOT_HEARTBEAT_FRAME_SIZE;
        } else if ((parser->buffer[0] == 0xC5U) && (byte == 0x5BU)) {
            parser->expected_length = CYZ_BOOT_ACK_FRAME_SIZE;
        } else {
            cyz_parser_resync(parser, byte);
            return CYZ_ERROR_HEADER;
        }
    }

    parser->buffer[parser->position++] = byte;
    if (parser->position < parser->expected_length) return CYZ_OK;

    if (parser->buffer[0] == 0xAAU) {
        status = CYZ_ParseTelemetry(parser->buffer, parser->expected_length,
                                       &frame->data.telemetry);
        if (status == CYZ_OK) frame->type = CYZ_FRAME_TELEMETRY;
    } else if ((parser->buffer[0] == 0xA5U) && (parser->buffer[1] == 0x5BU)) {
        status = CYZ_ParseAck(parser->buffer, parser->expected_length,
                                 &frame->data.ack);
        if (status == CYZ_OK) frame->type = CYZ_FRAME_ACK;
    } else if (parser->buffer[0] == 0xA5U) {
        status = CYZ_ParseScaleResponse(parser->buffer, parser->expected_length,
                                           &frame->data.scale);
        if (status == CYZ_OK) frame->type = CYZ_FRAME_SCALE;
    } else if (parser->buffer[1] == 0x5CU) {
        status = CYZ_ParseBootHeartbeat(parser->buffer, parser->expected_length,
                                           &frame->data.boot_heartbeat);
        if (status == CYZ_OK) frame->type = CYZ_FRAME_BOOT_HEARTBEAT;
    } else {
        status = CYZ_ParseBootAck(parser->buffer, parser->expected_length,
                                     &frame->data.boot_ack);
        if (status == CYZ_OK) frame->type = CYZ_FRAME_BOOT_ACK;
    }
    parser->position = 0U;
    parser->expected_length = 0U;
    return status;
}
