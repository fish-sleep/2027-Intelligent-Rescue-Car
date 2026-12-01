#ifndef CYZ_PROTOCOL_H
#define CYZ_PROTOCOL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CYZ_TELEMETRY_FRAME_SIZE       16U
#define CYZ_COMMAND_FRAME_SIZE          8U
#define CYZ_ACK_FRAME_SIZE              8U
#define CYZ_SCALE_FRAME_SIZE           12U
#define CYZ_BOOT_HEARTBEAT_FRAME_SIZE   8U
#define CYZ_BOOT_ACK_FRAME_SIZE         10U
#define CYZ_BOOT_MAX_DATA_SIZE         256U
#define CYZ_BOOT_MAX_PAYLOAD_SIZE      262U
#define CYZ_BOOT_MAX_COMMAND_SIZE      271U

typedef enum {
    CYZ_OK = 0,
    CYZ_ERROR_ARGUMENT,
    CYZ_ERROR_LENGTH,
    CYZ_ERROR_HEADER,
    CYZ_ERROR_TAIL,
    CYZ_ERROR_CRC,
    CYZ_ERROR_VALUE
} CYZ_Status;

typedef enum {
    CYZ_RATE_50_HZ = 0x00,
    CYZ_RATE_20_HZ = 0x01,
    CYZ_RATE_10_HZ = 0x02,
    CYZ_RATE_QUERY  = 0x03
} CYZ_ReportRate;

typedef enum {
    CYZ_CMD_ZERO_OR_BIAS       = 0x01,
    CYZ_CMD_GET_RATE           = 0x02,
    CYZ_CMD_SET_RATE           = 0x03,
    CYZ_CMD_QUERY_TELEMETRY    = 0x04,
    CYZ_CMD_CALIBRATION_START  = 0x05,
    CYZ_CMD_CALIBRATION_FINISH = 0x06,
    CYZ_CMD_CALIBRATION_CANCEL = 0x07,
    CYZ_CMD_GET_SCALE          = 0x08,
    CYZ_CMD_ENTER_BOOTLOADER   = 0x09
} CYZ_Command;

typedef enum {
    CYZ_RESULT_SUCCESS       = 0x00,
    CYZ_RESULT_NOT_STATIONARY = 0x01,
    CYZ_RESULT_BAD_COMMAND   = 0x02,
    CYZ_RESULT_EXECUTION_FAILED = 0x03
} CYZ_CommandResult;

typedef enum {
    CYZ_BOOT_CMD_START = 0x01,
    CYZ_BOOT_CMD_DATA  = 0x02,
    CYZ_BOOT_CMD_END   = 0x03,
    CYZ_BOOT_CMD_ABORT = 0x04
} CYZ_BootCommand;

typedef enum {
    CYZ_BOOT_WAITING     = 0x00,
    CYZ_BOOT_DOWNLOADING = 0x01,
    CYZ_BOOT_JUMPING     = 0x02,
    CYZ_BOOT_ERROR_WAIT  = 0x03
} CYZ_BootState;

typedef enum {
    CYZ_FRAME_NONE = 0,
    CYZ_FRAME_TELEMETRY,
    CYZ_FRAME_ACK,
    CYZ_FRAME_SCALE,
    CYZ_FRAME_BOOT_HEARTBEAT,
    CYZ_FRAME_BOOT_ACK
} CYZ_FrameType;

typedef struct {
    uint16_t sequence;
    float angle_deg;
    float gyro_filtered_dps;
} CYZ_Telemetry;

typedef struct {
    uint8_t command;
    uint8_t result;
    uint8_t sequence;
} CYZ_Ack;

typedef struct {
    uint8_t command;
    uint8_t sequence;
    float gyro_scale_factor;
} CYZ_ScaleResponse;

typedef struct {
    uint8_t state;
    uint8_t app_valid;
    uint8_t remaining_seconds;
} CYZ_BootHeartbeat;

typedef struct {
    uint8_t command;
    uint8_t result;
    uint8_t sequence;
    uint16_t detail;
} CYZ_BootAck;

typedef struct {
    CYZ_FrameType type;
    union {
        CYZ_Telemetry telemetry;
        CYZ_Ack ack;
        CYZ_ScaleResponse scale;
        CYZ_BootHeartbeat boot_heartbeat;
        CYZ_BootAck boot_ack;
    } data;
} CYZ_Frame;

typedef struct {
    uint8_t buffer[CYZ_TELEMETRY_FRAME_SIZE];
    uint8_t position;
    uint8_t expected_length;
} CYZ_StreamParser;

/**
 * @brief 功能：计算数据块的 Modbus CRC16。
 * @note 用法：传入数据地址和长度；空数据可用长度 0。
 */
uint16_t CYZ_CRC16_Modbus(const uint8_t *data, uint16_t length);

/**
 * @brief 功能：校验并解析一帧遥测数据。
 * @note 用法：传入完整遥测帧、长度和输出结构体。
 */
CYZ_Status CYZ_ParseTelemetry(const uint8_t *frame, uint16_t length,
                                    CYZ_Telemetry *telemetry);
/**
 * @brief 功能：校验并解析一帧控制命令 ACK。
 * @note 用法：传入完整 ACK 帧、长度和输出结构体。
 */
CYZ_Status CYZ_ParseAck(const uint8_t *frame, uint16_t length,
                              CYZ_Ack *ack);
/**
 * @brief 功能：校验并解析比例因子响应帧。
 * @note 用法：传入完整响应帧、长度和输出结构体。
 */
CYZ_Status CYZ_ParseScaleResponse(const uint8_t *frame, uint16_t length,
                                        CYZ_ScaleResponse *response);
/**
 * @brief 功能：校验并解析 Bootloader 心跳帧。
 * @note 用法：传入完整心跳帧、长度和输出结构体。
 */
CYZ_Status CYZ_ParseBootHeartbeat(const uint8_t *frame, uint16_t length,
                                        CYZ_BootHeartbeat *heartbeat);
/**
 * @brief 功能：校验并解析 Bootloader 命令应答帧。
 * @note 用法：传入完整应答帧、长度和输出结构体。
 */
CYZ_Status CYZ_ParseBootAck(const uint8_t *frame, uint16_t length,
                                  CYZ_BootAck *ack);

/**
 * @brief 功能：打包一帧普通控制命令。
 * @note 用法：提供至少 CYZ_COMMAND_FRAME_SIZE 字节的输出缓冲区。
 */
uint16_t CYZ_PackCommand(uint8_t *frame, uint8_t command,
                            uint8_t parameter, uint8_t sequence);
/**
 * @brief 功能：打包包含固件大小和 CRC32 的升级开始帧。
 * @note 用法：提供至少 17 字节的输出缓冲区。
 */
uint16_t CYZ_PackBootStart(uint8_t *frame, uint8_t sequence,
                              uint32_t total_size, uint32_t image_crc32);
/**
 * @brief 功能：打包带偏移地址的固件数据帧。
 * @note 用法：数据块长度不得超过 CYZ_BOOT_MAX_DATA_SIZE。
 */
uint16_t CYZ_PackBootData(uint8_t *frame, uint8_t sequence,
                             uint32_t offset, const uint8_t *data,
                             uint16_t data_length);
/**
 * @brief 功能：打包升级结束命令帧。
 * @note 用法：固件数据全部发送后生成此帧。
 */
uint16_t CYZ_PackBootEnd(uint8_t *frame, uint8_t sequence);
/**
 * @brief 功能：打包升级中止命令帧。
 * @note 用法：需要取消升级时生成此帧。
 */
uint16_t CYZ_PackBootAbort(uint8_t *frame, uint8_t sequence);

/**
 * @brief 功能：清空并初始化流式协议解析器。
 * @note 用法：开始接收前或串口出错后调用。
 */
void CYZ_StreamParser_Init(CYZ_StreamParser *parser);
/**
 * @brief 功能：逐字节解析 CY-Z 数据流并输出完整帧。
 * @note 用法：每收到一个字节调用一次，并检查输出帧的 type。
 */
CYZ_Status CYZ_StreamParser_Input(CYZ_StreamParser *parser,
                                        uint8_t byte, CYZ_Frame *frame);

#ifdef __cplusplus
}
#endif

#endif
