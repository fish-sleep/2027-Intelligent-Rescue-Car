/*
 * CY-Z 模块使用说明
 *
 * 1. 串口配置
 *    模块连接 USART2, 波特率 115200, 8 位数据位, 无校验, 1 位停止位。
 *    当前串口句柄由 CYZ_MPU_MODULE_UART_HANDLE 指定为 huart2，可在 CY-Z.h 中修改。
 *
 * 2. 数据协议
 *    模块周期发送 5 字节数据帧, 帧头固定为 0x5A：
 *        - 0xAA 帧：Z 轴角速度 wz，数据为大端(高字节在前)的 16 位有符号数；
 *                   换算：wz = raw / 32768 * 2000，单位 °/s。
 *        - 0xBB 帧：Z 轴角度 Yaw，数据为大端的 16 位有符号数；
 *                   换算：Yaw = raw / 32768 * 180，单位 °，范围 -180 ~ 180。
 *    校验和 = 帧头 + 类型 + 数据低字节 + 数据高字节，取低 8 位。
 *
 * 3. 初始化
 *    在 main.c 中执行完 MX_USART2_UART_Init() 后调用：
 *
 *        if (CYZ_Init() != HAL_OK)
 *        {
 *            Error_Handler();
 *        }
 *
 * 4. 串口中断回调
 *    在 main.c 中加入以下回调。驱动会逐字节拼帧、校验并更新角度：
 *
 *        void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
 *        {
 *            CYZ_UART_RxCpltCallback(huart);
 *        }
 *
 *        void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
 *        {
 *            CYZ_UART_ErrorCallback(huart);
 *        }
 *
 * 5. 查看角度数据
 *    收到至少一帧有效数据后, 可在主循环中读取：
 *
 *        float angle_deg;
 *        float gyro_dps;
 *
 *        if (CYZ_HasTelemetry())
 *        {
 *            angle_deg = CYZ_GetAngleDeg();
 *            gyro_dps  = CYZ_GetGyroDps();
 *        }
 *
 *    angle_deg 是 Z 轴角度 Yaw，单位为度。
 *    gyro_dps  是 Z 轴角速度，单位为度每秒。
 */

#include "LK_IMU.h"

#include <string.h>

CYZ_Handle g_cyz;

/* 5 字节帧接收缓冲（帧头 0x5A + 类型 + 2 字节数据 + 校验和） */
static uint8_t g_cyz_rx_buffer[11];
static uint8_t g_cyz_rx_count;

/**
 * @brief 功能：逐字节解析 0x5A 开头的 5 字节数据帧。
 * @note 由 CYZ_UART_RxCpltCallback() 每收到一个字节调用一次。
 */
static void CYZ_ParseByte(uint8_t byte)
{
    uint8_t sum;
    int16_t raw;

    g_cyz_rx_buffer[g_cyz_rx_count++] = byte;

    /* 帧头不是 0x5A, 丢弃并重新同步 */
    if (g_cyz_rx_buffer[0] != 0x5AU) {
        g_cyz_rx_count = 0U;
        return;
    }

    /* 未收满 5 字节, 继续等待 */
    if (g_cyz_rx_count < 5U) {
        return;
    }

    if (g_cyz_rx_buffer[1] == 0xAAU) {
        /* Z 轴角速度帧：校验和 = 0x5A + 0xAA + AzL + AzH */
        sum = (uint8_t)(g_cyz_rx_buffer[0] + g_cyz_rx_buffer[1] +
                        g_cyz_rx_buffer[2] + g_cyz_rx_buffer[3]);
        if (sum == g_cyz_rx_buffer[4]) {
            raw = (int16_t)(((uint16_t)g_cyz_rx_buffer[3] << 8) |
                            (uint16_t)g_cyz_rx_buffer[2]);
            g_cyz.latest_telemetry.gyro_filtered_dps =
                (float)raw / 32768.0f * 2000.0f;
            g_cyz.latest_telemetry.sequence++;
            g_cyz.telemetry_frame_count++;
        }
    } else if (g_cyz_rx_buffer[1] == 0xBBU) {
        /* Z 轴角度 Yaw 帧：校验和 = 0x5A + 0xBB + YawH + YawL */
        sum = (uint8_t)(g_cyz_rx_buffer[0] + g_cyz_rx_buffer[1] +
                        g_cyz_rx_buffer[2] + g_cyz_rx_buffer[3]);
        if (sum == g_cyz_rx_buffer[4]) {
            raw = (int16_t)(((uint16_t)g_cyz_rx_buffer[3] << 8) |
                            (uint16_t)g_cyz_rx_buffer[2]);
            g_cyz.latest_telemetry.angle_deg =
                (float)raw / 32768.0f * 180.0f;
            g_cyz.latest_telemetry.sequence++;
            g_cyz.telemetry_frame_count++;
        }
    }

    g_cyz_rx_count = 0U;
}

/**
 * @brief 初始化 CY-Z 模块驱动并启动串口中断接收。
 * @note 必须在 MX_USART2_UART_Init() 执行完成后调用一次。
 * @return HAL_OK 表示初始化成功；HAL_ERROR 表示启动接收失败。
 */
HAL_StatusTypeDef CYZ_Init(void)
{
    memset(&g_cyz, 0, sizeof(g_cyz));
    g_cyz.uart = CYZ_MPU_MODULE_UART_HANDLE;
    g_cyz.rx_byte = 0U;
    g_cyz.receiving = 1U;
    g_cyz_rx_count = 0U;

    if (HAL_UART_Receive_IT(g_cyz.uart, &g_cyz.rx_byte, 1U) != HAL_OK) {
        g_cyz.receiving = 0U;
        return HAL_ERROR;
    }
    return HAL_OK;
}

/**
 * @brief 处理 CY-Z 串口接收完成事件。
 * @param huart 发生接收完成事件的串口句柄。
 * @note 在 HAL_UART_RxCpltCallback() 中调用本函数；函数会解析当前字节并继续接收。
 */
void CYZ_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart != g_cyz.uart) {
        return;
    }

    CYZ_ParseByte(g_cyz.rx_byte);
    (void)HAL_UART_Receive_IT(g_cyz.uart, &g_cyz.rx_byte, 1U);
}

/**
 * @brief 处理 CY-Z 串口错误并恢复接收。
 * @param huart 发生错误的串口句柄。
 * @note 在 HAL_UART_ErrorCallback() 中调用，用于清理半帧数据并重新启动接收。
 */
void CYZ_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart != g_cyz.uart) {
        return;
    }

    g_cyz_rx_count = 0U;
    (void)HAL_UART_AbortReceive(huart);
    (void)HAL_UART_Receive_IT(g_cyz.uart, &g_cyz.rx_byte, 1U);
}

/**
 * @brief 判断是否已经收到过有效数据帧。
 * @return 非 0 表示角度数据可以读取；0 表示尚未收到有效数据。
 */
uint8_t CYZ_HasTelemetry(void)
{
    return (uint8_t)(g_cyz.telemetry_frame_count != 0U);
}

/**
 * @brief 获取最近一帧数据的序号。
 * @return 16 位帧序号；每收到一帧有效数据自动加 1。
 * @note 建议先调用 CYZ_HasTelemetry() 判断数据是否有效。
 */
uint16_t CYZ_GetSequence(void)
{
    return g_cyz.latest_telemetry.sequence;
}

/**
 * @brief 获取最近一帧的 Z 轴角度 Yaw。
 * @return 当前角度，单位为度，范围 -180 ~ 180。
 * @note 建议先调用 CYZ_HasTelemetry()；也可在 Keil Watch 中查看
 *       g_cyz.latest_telemetry.angle_deg。
 */
float CYZ_GetAngleDeg(void)
{
    return g_cyz.latest_telemetry.angle_deg;
}

/**
 * @brief 获取最近一帧的 Z 轴角速度。
 * @return 角速度，单位为度每秒。
 * @note 建议先调用 CYZ_HasTelemetry()；也可查看
 *       g_cyz.latest_telemetry.gyro_filtered_dps。
 */
float CYZ_GetGyroDps(void)
{
    return g_cyz.latest_telemetry.gyro_filtered_dps;
}

/**
 * @brief 发送一段原始字节到模块。
 * @note 仅供内部命令发送函数调用；发送超时使用 CYZ_DEFAULT_TX_TIMEOUT_MS。
 */
static HAL_StatusTypeDef CYZ_SendBytes(const uint8_t *data, uint16_t length)
{
    if (g_cyz.uart == NULL) {
        return HAL_ERROR;
    }
    return HAL_UART_Transmit(g_cyz.uart, (uint8_t *)data, length,
                             CYZ_DEFAULT_TX_TIMEOUT_MS);
}

/**
 * @brief 发送 Z 轴角度归零并保存。
 * @return HAL_OK 表示三条命令全部发送成功。
 * @note 调用前必须保持模块静止；指令顺序为 解锁 -> 归零 -> 保存，中间各延时 100ms。
 */
HAL_StatusTypeDef CYZ_ZeroAngle(void)
{
    static const uint8_t unlock[5]   = {0x55U, 0xAAU, 0x13U, 0x8EU, 0x5FU};
    static const uint8_t yaw_zero[5] = {0x55U, 0xAAU, 0x15U, 0x00U, 0x00U};
    static const uint8_t save[5]     = {0x55U, 0xAAU, 0x00U, 0x00U, 0x00U};

    if (CYZ_SendBytes(unlock, 5U) != HAL_OK) {
        return HAL_ERROR;
    }
    HAL_Delay(100U);
    if (CYZ_SendBytes(yaw_zero, 5U) != HAL_OK) {
        return HAL_ERROR;
    }
    HAL_Delay(100U);
    if (CYZ_SendBytes(save, 5U) != HAL_OK) {
        return HAL_ERROR;
    }
    return HAL_OK;
}

/* 该陀螺仪不支持以下命令, 保留接口以兼容原有调用点, 直接返回失败。 */
HAL_StatusTypeDef CYZ_ReestimateBias(void)
{
    return HAL_ERROR;
}

HAL_StatusTypeDef CYZ_GetReportRate(void)
{
    return HAL_ERROR;
}

HAL_StatusTypeDef CYZ_SetReportRate(CYZ_ReportRate rate)
{
    (void)rate;
    return HAL_ERROR;
}

HAL_StatusTypeDef CYZ_QueryTelemetry(void)
{
    return HAL_ERROR;
}

HAL_StatusTypeDef CYZ_StartScaleCalibration(uint8_t turns)
{
    (void)turns;
    return HAL_ERROR;
}

HAL_StatusTypeDef CYZ_FinishScaleCalibration(void)
{
    return HAL_ERROR;
}

HAL_StatusTypeDef CYZ_CancelScaleCalibration(void)
{
    return HAL_ERROR;
}

HAL_StatusTypeDef CYZ_GetScaleFactor(void)
{
    return HAL_ERROR;
}

HAL_StatusTypeDef CYZ_EnterBootloader(void)
{
    return HAL_ERROR;
}

/**
 * @brief 功能：将 printf 的单个字符重定向到调试串口。
 * @note 用法：初始化调试串口后可直接使用 printf() 输出。
 */
int fputc(int ch, FILE *stream)
{
    uint8_t byte;

    (void)stream;
    byte = (uint8_t)ch;
    (void)HAL_UART_Transmit(CYZ_MPU_PRINTF_UART_HANDLE,
                            &byte,
                            1U,
                            20);
    return ch;
}
