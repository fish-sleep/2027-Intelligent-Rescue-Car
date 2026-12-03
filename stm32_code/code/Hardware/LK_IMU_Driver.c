#include "LK_IMU_Driver.h"

#include <string.h>

/**
 * @brief 功能：清空设备句柄、绑定串口并初始化流解析器。
 * @note 用法：使用其他驱动接口前先调用一次。
 */
CYZ_Status CYZ_Driver_Init(CYZ_Handle *device, UART_HandleTypeDef *uart)
{
    if ((device == 0) || (uart == 0)) return CYZ_ERROR_ARGUMENT;
    memset(device, 0, sizeof(*device));
    device->uart = uart;
    CYZ_StreamParser_Init(&device->parser);
    return CYZ_OK;
}

/**
 * @brief 功能：注册完整协议帧的接收回调及用户参数。
 * @note 用法：初始化后按需调用；回调会在接收解析上下文中执行。
 */
void CYZ_Driver_SetFrameCallback(CYZ_Handle *device,
                             CYZ_FrameCallback callback, void *user_data)
{
    if (device == 0) return;
    device->frame_callback = callback;
    device->callback_user_data = user_data;
}

/**
 * @brief 功能：启动 CY-Z 串口中断接收。
 * @note 用法：驱动初始化成功后调用。
 */
HAL_StatusTypeDef CYZ_Driver_StartReceiveIT(CYZ_Handle *device)
{
    HAL_StatusTypeDef status;
    if ((device == 0) || (device->uart == 0)) return HAL_ERROR;
    status = HAL_UART_Receive_IT(device->uart, &device->rx_byte, 1U);
    if (status == HAL_OK) device->receiving = 1U;
    return status;
}

/**
 * @brief 功能：停止 CY-Z 串口中断接收。
 * @note 用法：暂停通信或释放串口前调用。
 */
HAL_StatusTypeDef CYZ_Driver_StopReceiveIT(CYZ_Handle *device)
{
    if ((device == 0) || (device->uart == 0)) return HAL_ERROR;
    device->receiving = 0U;
    return HAL_UART_AbortReceive_IT(device->uart);
}

/**
 * @brief 功能：把字节流送入协议解析器并更新最新帧数据。
 * @note 用法：传入接收缓冲区和长度；也可用于 DMA 或轮询接收。
 */
CYZ_Status CYZ_Driver_InputBytes(CYZ_Handle *device,
                                const uint8_t *data, uint16_t length)
{
    uint16_t i;
    CYZ_Status status = CYZ_OK;
    CYZ_Frame frame;
    if ((device == 0) || ((data == 0) && (length != 0U))) {
        return CYZ_ERROR_ARGUMENT;
    }

    for (i = 0U; i < length; ++i) {
        status = CYZ_StreamParser_Input(&device->parser, data[i], &frame);
        if (status != CYZ_OK) {
            if (status != CYZ_ERROR_HEADER) device->invalid_frame_count++;
            continue;
        }
        if (frame.type != CYZ_FRAME_NONE) {
            device->latest_frame = frame;
            if (frame.type == CYZ_FRAME_TELEMETRY) {
                device->latest_telemetry = frame.data.telemetry;
                device->telemetry_frame_count++;
            }
            device->valid_frame_count++;
            if (device->frame_callback != 0) {
                device->frame_callback(&device->latest_frame,
                                       device->callback_user_data);
            }
        }
    }
    return status;
}

/**
 * @brief 功能：处理 HAL 单字节接收完成事件并重新挂接接收。
 * @note 用法：从对应的 HAL UART 接收完成回调中调用。
 */
void CYZ_Driver_UART_RxCpltCallback(CYZ_Handle *device,
                                UART_HandleTypeDef *uart)
{
    if ((device == 0) || (uart != device->uart)) return;
    (void)CYZ_Driver_InputBytes(device, &device->rx_byte, 1U);
    if (device->receiving != 0U) {
        (void)HAL_UART_Receive_IT(device->uart, &device->rx_byte, 1U);
    }
}

/**
 * @brief 功能：处理串口错误并复位流解析状态。
 * @note 用法：从对应串口的错误回调或错误中断中调用。
 */
void CYZ_Driver_UART_ErrorCallback(CYZ_Handle *device,
                               UART_HandleTypeDef *uart)
{
    if ((device == 0) || (uart != device->uart)) return;
    CYZ_StreamParser_Init(&device->parser);
    if (device->receiving != 0U) {
        (void)HAL_UART_Receive_IT(device->uart, &device->rx_byte, 1U);
    }
}

/**
 * @brief 功能：打包并发送一条通用 CY-Z 控制命令。
 * @note 用法：传入命令、参数和超时时间；通常由具体命令封装函数调用。
 */
HAL_StatusTypeDef CYZ_Driver_SendCommand(CYZ_Handle *device,
                                     uint8_t command, uint8_t parameter,
                                     uint32_t timeout_ms)
{
    uint8_t frame[CYZ_COMMAND_FRAME_SIZE];
    uint16_t length;
    if ((device == 0) || (device->uart == 0)) return HAL_ERROR;
    length = CYZ_PackCommand(frame, command, parameter,
                                device->command_sequence++);
    return HAL_UART_Transmit(device->uart, frame, length, timeout_ms);
}

/**
 * @brief 功能：发送角度归零命令。
 * @note 用法：设备初始化后传入超时时间调用。
 */
HAL_StatusTypeDef CYZ_Driver_ZeroAngle(CYZ_Handle *device, uint32_t timeout_ms)
{
    return CYZ_Driver_SendCommand(device, CYZ_CMD_ZERO_OR_BIAS, 0x01U, timeout_ms);
}

/**
 * @brief 功能：发送零偏重新估计命令。
 * @note 用法：模块静止时传入超时时间调用。
 */
HAL_StatusTypeDef CYZ_Driver_ReestimateBias(CYZ_Handle *device, uint32_t timeout_ms)
{
    return CYZ_Driver_SendCommand(device, CYZ_CMD_ZERO_OR_BIAS, 0x02U, timeout_ms);
}

/**
 * @brief 功能：发送上报频率查询命令。
 * @note 用法：传入设备句柄和发送超时时间调用。
 */
HAL_StatusTypeDef CYZ_Driver_GetReportRate(CYZ_Handle *device, uint32_t timeout_ms)
{
    return CYZ_Driver_SendCommand(device, CYZ_CMD_GET_RATE, 0x00U, timeout_ms);
}

/**
 * @brief 功能：发送遥测上报频率设置命令。
 * @note 用法：传入有效 CYZ_ReportRate 枚举值和超时时间。
 */
HAL_StatusTypeDef CYZ_Driver_SetReportRate(CYZ_Handle *device,
                                       CYZ_ReportRate rate, uint32_t timeout_ms)
{
    if ((uint8_t)rate > (uint8_t)CYZ_RATE_QUERY) return HAL_ERROR;
    return CYZ_Driver_SendCommand(device, CYZ_CMD_SET_RATE, (uint8_t)rate, timeout_ms);
}

/**
 * @brief 功能：发送单帧遥测查询命令。
 * @note 用法：模块处于查询模式时调用。
 */
HAL_StatusTypeDef CYZ_Driver_QueryTelemetry(CYZ_Handle *device, uint32_t timeout_ms)
{
    return CYZ_Driver_SendCommand(device, CYZ_CMD_QUERY_TELEMETRY, 0x00U, timeout_ms);
}

/**
 * @brief 功能：发送比例因子校准开始命令。
 * @note 用法：传入 1、2、3 或 6 圈及发送超时时间。
 */
HAL_StatusTypeDef CYZ_Driver_StartScaleCalibration(CYZ_Handle *device,
                                               uint8_t turns, uint32_t timeout_ms)
{
    if ((turns != 1U) && (turns != 2U) && (turns != 3U) && (turns != 6U)) {
        return HAL_ERROR;
    }
    return CYZ_Driver_SendCommand(device, CYZ_CMD_CALIBRATION_START,
                              turns, timeout_ms);
}

/**
 * @brief 功能：发送比例因子校准完成命令。
 * @note 用法：完成规定旋转圈数并静止后调用。
 */
HAL_StatusTypeDef CYZ_Driver_FinishScaleCalibration(CYZ_Handle *device,
                                                uint32_t timeout_ms)
{
    return CYZ_Driver_SendCommand(device, CYZ_CMD_CALIBRATION_FINISH, 0U, timeout_ms);
}

/**
 * @brief 功能：发送比例因子校准取消命令。
 * @note 用法：需要中止校准时调用。
 */
HAL_StatusTypeDef CYZ_Driver_CancelScaleCalibration(CYZ_Handle *device,
                                                uint32_t timeout_ms)
{
    return CYZ_Driver_SendCommand(device, CYZ_CMD_CALIBRATION_CANCEL, 0U, timeout_ms);
}

/**
 * @brief 功能：发送比例因子查询命令。
 * @note 用法：调用后从接收到的比例因子响应帧读取结果。
 */
HAL_StatusTypeDef CYZ_Driver_GetScaleFactor(CYZ_Handle *device,
                                        uint32_t timeout_ms)
{
    return CYZ_Driver_SendCommand(device, CYZ_CMD_GET_SCALE, 0U, timeout_ms);
}

/**
 * @brief 功能：发送进入 Bootloader 命令。
 * @note 用法：开始固件升级流程前调用。
 */
HAL_StatusTypeDef CYZ_Driver_EnterBootloader(CYZ_Handle *device,
                                         uint32_t timeout_ms)
{
    return CYZ_Driver_SendCommand(device, CYZ_CMD_ENTER_BOOTLOADER, 0U, timeout_ms);
}

/**
 * @brief 功能：校验参数并发送 Bootloader 协议帧。
 * @note 用法：仅供本文件的 Bootloader 发送接口内部调用。
 */
static HAL_StatusTypeDef cyz_boot_transmit(CYZ_Handle *device,
                                              const uint8_t *frame,
                                              uint16_t length,
                                              uint32_t timeout_ms)
{
    if ((device == 0) || (device->uart == 0) || (frame == 0) || (length == 0U)) {
        return HAL_ERROR;
    }
    return HAL_UART_Transmit(device->uart, (uint8_t *)frame, length, timeout_ms);
}

/**
 * @brief 功能：发送升级开始帧，携带固件大小和 CRC32。
 * @note 用法：进入 Bootloader 并收到心跳后首先调用。
 */
HAL_StatusTypeDef CYZ_Driver_BootStart(CYZ_Handle *device, uint32_t total_size,
                                   uint32_t image_crc32, uint32_t timeout_ms)
{
    uint8_t frame[17];
    uint16_t length;
    if (device == 0) return HAL_ERROR;
    length = CYZ_PackBootStart(frame, device->boot_sequence++,
                                  total_size, image_crc32);
    return cyz_boot_transmit(device, frame, length, timeout_ms);
}

/**
 * @brief 功能：发送指定偏移位置的一块固件数据。
 * @note 用法：BootStart 成功后按偏移顺序分块调用。
 */
HAL_StatusTypeDef CYZ_Driver_BootData(CYZ_Handle *device, uint32_t offset,
                                  const uint8_t *data, uint16_t data_length,
                                  uint32_t timeout_ms)
{
    uint8_t frame[CYZ_BOOT_MAX_COMMAND_SIZE];
    uint16_t length;
    if (device == 0) return HAL_ERROR;
    length = CYZ_PackBootData(frame, device->boot_sequence++, offset,
                                 data, data_length);
    return cyz_boot_transmit(device, frame, length, timeout_ms);
}

/**
 * @brief 功能：发送升级结束帧并请求校验固件。
 * @note 用法：全部固件数据发送完成后调用。
 */
HAL_StatusTypeDef CYZ_Driver_BootEnd(CYZ_Handle *device, uint32_t timeout_ms)
{
    uint8_t frame[9];
    uint16_t length;
    if (device == 0) return HAL_ERROR;
    length = CYZ_PackBootEnd(frame, device->boot_sequence++);
    return cyz_boot_transmit(device, frame, length, timeout_ms);
}

/**
 * @brief 功能：发送升级中止帧。
 * @note 用法：升级过程出错或需要取消时调用。
 */
HAL_StatusTypeDef CYZ_Driver_BootAbort(CYZ_Handle *device, uint32_t timeout_ms)
{
    uint8_t frame[9];
    uint16_t length;
    if (device == 0) return HAL_ERROR;
    length = CYZ_PackBootAbort(frame, device->boot_sequence++);
    return cyz_boot_transmit(device, frame, length, timeout_ms);
}
