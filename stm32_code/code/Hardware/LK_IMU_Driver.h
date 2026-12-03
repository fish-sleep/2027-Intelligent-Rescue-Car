#ifndef LK_IMU_DRIVER_H
#define LK_IMU_DRIVER_H

#include "LK_IMU_Parse.h"
#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CYZ_DEFAULT_TX_TIMEOUT_MS 100U

typedef void (*CYZ_FrameCallback)(const CYZ_Frame *frame, void *user_data);

typedef struct {
    UART_HandleTypeDef *uart;
    CYZ_StreamParser parser;
    CYZ_Frame latest_frame;
    CYZ_Telemetry latest_telemetry;
    CYZ_FrameCallback frame_callback;
    void *callback_user_data;
    uint32_t valid_frame_count;
    uint32_t telemetry_frame_count;
    uint32_t invalid_frame_count;
    uint8_t command_sequence;
    uint8_t boot_sequence;
    uint8_t rx_byte;
    uint8_t receiving;
} CYZ_Handle;

/**
 * @brief 功能：清空设备句柄、绑定串口并初始化流解析器。
 * @note 用法：使用其他驱动接口前先调用一次。
 */
CYZ_Status CYZ_Driver_Init(CYZ_Handle *device, UART_HandleTypeDef *uart);
/**
 * @brief 功能：注册完整协议帧的接收回调及用户参数。
 * @note 用法：初始化后按需调用；回调会在接收解析上下文中执行。
 */
void CYZ_Driver_SetFrameCallback(CYZ_Handle *device,
                             CYZ_FrameCallback callback, void *user_data);
/**
 * @brief 功能：启动 CY-Z 串口中断接收。
 * @note 用法：驱动初始化成功后调用。
 */
HAL_StatusTypeDef CYZ_Driver_StartReceiveIT(CYZ_Handle *device);
/**
 * @brief 功能：停止 CY-Z 串口中断接收。
 * @note 用法：暂停通信或释放串口前调用。
 */
HAL_StatusTypeDef CYZ_Driver_StopReceiveIT(CYZ_Handle *device);
/**
 * @brief 功能：处理 HAL 单字节接收完成事件并重新挂接接收。
 * @note 用法：从对应的 HAL UART 接收完成回调中调用。
 */
void CYZ_Driver_UART_RxCpltCallback(CYZ_Handle *device,
                                UART_HandleTypeDef *uart);
/**
 * @brief 功能：处理串口错误并复位流解析状态。
 * @note 用法：从对应串口的错误回调或错误中断中调用。
 */
void CYZ_Driver_UART_ErrorCallback(CYZ_Handle *device,
                               UART_HandleTypeDef *uart);
/**
 * @brief 功能：把字节流送入协议解析器并更新最新帧数据。
 * @note 用法：传入接收缓冲区和长度；也可用于 DMA 或轮询接收。
 */
CYZ_Status CYZ_Driver_InputBytes(CYZ_Handle *device,
                                const uint8_t *data, uint16_t length);

/**
 * @brief 功能：打包并发送一条通用 CY-Z 控制命令。
 * @note 用法：传入命令、参数和超时时间；通常由具体命令封装函数调用。
 */
HAL_StatusTypeDef CYZ_Driver_SendCommand(CYZ_Handle *device,
                                     uint8_t command, uint8_t parameter,
                                     uint32_t timeout_ms);
/**
 * @brief 功能：发送角度归零命令。
 * @note 用法：设备初始化后传入超时时间调用。
 */
HAL_StatusTypeDef CYZ_Driver_ZeroAngle(CYZ_Handle *device, uint32_t timeout_ms);
/**
 * @brief 功能：发送零偏重新估计命令。
 * @note 用法：模块静止时传入超时时间调用。
 */
HAL_StatusTypeDef CYZ_Driver_ReestimateBias(CYZ_Handle *device, uint32_t timeout_ms);
/**
 * @brief 功能：发送上报频率查询命令。
 * @note 用法：传入设备句柄和发送超时时间调用。
 */
HAL_StatusTypeDef CYZ_Driver_GetReportRate(CYZ_Handle *device, uint32_t timeout_ms);
/**
 * @brief 功能：发送遥测上报频率设置命令。
 * @note 用法：传入有效 CYZ_ReportRate 枚举值和超时时间。
 */
HAL_StatusTypeDef CYZ_Driver_SetReportRate(CYZ_Handle *device,
                                       CYZ_ReportRate rate, uint32_t timeout_ms);
/**
 * @brief 功能：发送单帧遥测查询命令。
 * @note 用法：模块处于查询模式时调用。
 */
HAL_StatusTypeDef CYZ_Driver_QueryTelemetry(CYZ_Handle *device, uint32_t timeout_ms);
/**
 * @brief 功能：发送比例因子校准开始命令。
 * @note 用法：传入 1、2、3 或 6 圈及发送超时时间。
 */
HAL_StatusTypeDef CYZ_Driver_StartScaleCalibration(CYZ_Handle *device,
                                               uint8_t turns, uint32_t timeout_ms);
/**
 * @brief 功能：发送比例因子校准完成命令。
 * @note 用法：完成规定旋转圈数并静止后调用。
 */
HAL_StatusTypeDef CYZ_Driver_FinishScaleCalibration(CYZ_Handle *device,
                                                uint32_t timeout_ms);
/**
 * @brief 功能：发送比例因子校准取消命令。
 * @note 用法：需要中止校准时调用。
 */
HAL_StatusTypeDef CYZ_Driver_CancelScaleCalibration(CYZ_Handle *device,
                                                uint32_t timeout_ms);
/**
 * @brief 功能：发送比例因子查询命令。
 * @note 用法：调用后从接收到的比例因子响应帧读取结果。
 */
HAL_StatusTypeDef CYZ_Driver_GetScaleFactor(CYZ_Handle *device,
                                        uint32_t timeout_ms);
/**
 * @brief 功能：发送进入 Bootloader 命令。
 * @note 用法：开始固件升级流程前调用。
 */
HAL_StatusTypeDef CYZ_Driver_EnterBootloader(CYZ_Handle *device,
                                         uint32_t timeout_ms);

/**
 * @brief 功能：发送升级开始帧，携带固件大小和 CRC32。
 * @note 用法：进入 Bootloader 并收到心跳后首先调用。
 */
HAL_StatusTypeDef CYZ_Driver_BootStart(CYZ_Handle *device, uint32_t total_size,
                                   uint32_t image_crc32, uint32_t timeout_ms);
/**
 * @brief 功能：发送指定偏移位置的一块固件数据。
 * @note 用法：BootStart 成功后按偏移顺序分块调用。
 */
HAL_StatusTypeDef CYZ_Driver_BootData(CYZ_Handle *device, uint32_t offset,
                                  const uint8_t *data, uint16_t data_length,
                                  uint32_t timeout_ms);
/**
 * @brief 功能：发送升级结束帧并请求校验固件。
 * @note 用法：全部固件数据发送完成后调用。
 */
HAL_StatusTypeDef CYZ_Driver_BootEnd(CYZ_Handle *device, uint32_t timeout_ms);
/**
 * @brief 功能：发送升级中止帧。
 * @note 用法：升级过程出错或需要取消时调用。
 */
HAL_StatusTypeDef CYZ_Driver_BootAbort(CYZ_Handle *device, uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif

#endif
