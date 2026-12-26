#ifndef SERVO_H
#define SERVO_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

#define SERVO_COUNT          3U
#define SERVO_MIN_ANGLE_DEG  0.0f
#define SERVO_MAX_ANGLE_DEG  180.0f
#define SERVO_MIN_PULSE_US   500U
#define SERVO_MAX_PULSE_US   2500U
#define SERVO_1_INITIAL_ANGLE_DEG 70.0f  /* PA6，摄像头 Y 轴：搜索 70°，低头复检 45° */
#define SERVO_2_INITIAL_ANGLE_DEG 50.0f  /* PE13，夹爪：合拢 50°（单舵机连杆同步两片爪） */
#define SERVO_3_INITIAL_ANGLE_DEG 90.0f  /* PE14，前面推台：默认 90° 铲刀贴地 */
#define SERVO_UPDATE_PERIOD_MS 20U
#define SERVO_GIMBAL_SLEW_RATE_DEG_S 25.0f
#define SERVO_GATE_SLEW_RATE_DEG_S   60.0f

/**
 * @brief 启动三路 PWM，并将摄像头 Y 轴、夹爪、前面推台初始化为 70、50、90 度。
 * @retval HAL_OK 全部通道启动成功。
 * @retval HAL_ERROR 至少一个通道启动失败。
 */
HAL_StatusTypeDef Servo_Init(void);

/**
 * @brief 设置一个舵机的目标角度。
 * @param servo_number 舵机编号，范围为 1～3。
 * @param angle_deg 目标角度，超过 0～180 度时会自动限幅。
 * @retval HAL_OK 设置成功。
 * @retval HAL_ERROR 舵机编号无效。
 */
HAL_StatusTypeDef Servo_SetAngle(uint8_t servo_number, float angle_deg);

/* 平滑控制接口；使用时需要在主循环中调用 Servo_Task()。 */
HAL_StatusTypeDef Servo_SetTargetAngle(uint8_t servo_number, float angle_deg);

/* 让每路舵机逐步移动到目标角度。 */
void Servo_Task(uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* SERVO_H */
