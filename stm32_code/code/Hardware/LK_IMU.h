#ifndef LK_IMU_H
#define LK_IMU_H

#include "main.h"
#include "usart.h"
#include "LK_IMU_Driver.h"
#include "stdio.h"

#ifdef __cplusplus
extern "C" {
#endif

/* CY-Z module UART and optional debug UART. */
#define CYZ_MPU_MODULE_UART_HANDLE   (&huart2)//可以在这里修改为其他串口句柄
#define CYZ_MPU_PRINTF_UART_HANDLE   (&huart1)//可以在这里修改为其他串口句柄

extern CYZ_Handle g_cyz;

/* Call after MX_USART2_UART_Init(). */
/**
 * @brief 功能：初始化 CY-Z 驱动并启动串口接收。
 * @note 用法：底层串口初始化完成后调用一次。
 */
HAL_StatusTypeDef CYZ_Init(void);

/* Forward the matching HAL UART callbacks to these functions. */
/**
 * @brief 功能：转交 HAL 串口接收完成事件并继续接收。
 * @note 用法：在 HAL_UART_RxCpltCallback() 中传入对应串口句柄。
 */
void CYZ_UART_RxCpltCallback(UART_HandleTypeDef *huart);
/**
 * @brief 功能：处理 CY-Z 串口错误并复位接收解析状态。
 * @note 用法：在底层串口错误回调或错误中断中调用。
 */
void CYZ_UART_ErrorCallback(UART_HandleTypeDef *huart);

/* Latest valid telemetry values. */
/**
 * @brief 功能：判断是否已经收到有效遥测数据。
 * @note 用法：读取角度或角速度前调用，返回非 0 表示数据有效。
 */
uint8_t CYZ_HasTelemetry(void);
/**
 * @brief 功能：读取最近一帧遥测数据的序号。
 * @note 用法：CYZ_HasTelemetry() 返回非 0 后调用。
 */
uint16_t CYZ_GetSequence(void);
/**
 * @brief 功能：读取最近一帧的积分角度，单位为度。
 * @note 用法：CYZ_HasTelemetry() 返回非 0 后调用。
 */
float CYZ_GetAngleDeg(void);
/**
 * @brief 功能：读取最近一帧的角速度，单位为度每秒。
 * @note 用法：CYZ_HasTelemetry() 返回非 0 后调用。
 */
float CYZ_GetGyroDps(void);

/* Results are returned asynchronously through g_cyz.latest_frame. */
/**
 * @brief 功能：向模块发送角度归零命令。
 * @note 用法：模块保持静止时调用，并通过最新 ACK 判断执行结果。
 */
HAL_StatusTypeDef CYZ_ZeroAngle(void);
/**
 * @brief 功能：向模块发送零偏重新估计命令。
 * @note 用法：模块保持静止时调用，并等待最新 ACK。
 */
HAL_StatusTypeDef CYZ_ReestimateBias(void);
/**
 * @brief 功能：查询模块当前遥测上报频率。
 * @note 用法：初始化后调用，并从最新 ACK 的结果字段读取频率。
 */
HAL_StatusTypeDef CYZ_GetReportRate(void);
/**
 * @brief 功能：设置模块的遥测上报频率。
 * @note 用法：传入 CYZ_ReportRate 枚举值，并检查发送状态及最新 ACK。
 */
HAL_StatusTypeDef CYZ_SetReportRate(CYZ_ReportRate rate);
/**
 * @brief 功能：请求模块返回一帧遥测数据。
 * @note 用法：模块处于查询模式时调用。
 */
HAL_StatusTypeDef CYZ_QueryTelemetry(void);
/**
 * @brief 功能：启动角速度比例因子校准。
 * @note 用法：模块静止时传入 1、2、3 或 6 圈，并按 ACK 提示操作。
 */
HAL_StatusTypeDef CYZ_StartScaleCalibration(uint8_t turns);
/**
 * @brief 功能：结束比例因子校准并请求保存结果。
 * @note 用法：完成指定圈数并静止后调用。
 */
HAL_StatusTypeDef CYZ_FinishScaleCalibration(void);
/**
 * @brief 功能：取消当前比例因子校准。
 * @note 用法：需要中止校准流程时调用。
 */
HAL_StatusTypeDef CYZ_CancelScaleCalibration(void);
/**
 * @brief 功能：查询模块当前角速度比例因子。
 * @note 用法：调用后从 g_cyz.latest_frame.data.scale 读取响应。
 */
HAL_StatusTypeDef CYZ_GetScaleFactor(void);
/**
 * @brief 功能：命令模块进入 Bootloader 升级模式。
 * @note 用法：准备开始固件升级时调用，并等待模块复位后的心跳帧。
 */
HAL_StatusTypeDef CYZ_EnterBootloader(void);

#ifdef __cplusplus
}
#endif

#endif
