#include "servo.h"
#include "tim.h"

typedef struct
{
  TIM_HandleTypeDef *timer;
  uint32_t channel;
} ServoChannel_t;

/* 小车实际舵机接线。 */
static const ServoChannel_t servo_channels[SERVO_COUNT] =
{
  {&htim3, TIM_CHANNEL_1}, /* 1 号：PA6，摄像头 Y 轴 */
  {&htim1, TIM_CHANNEL_3}, /* 2 号：PE13，夹爪（单舵机经连杆同步两片爪） */
  {&htim1, TIM_CHANNEL_4}  /* 3 号：PE14，前面推台（90° 铲刀贴地，120° 抬起） */
};

static const float servo_initial_angles[SERVO_COUNT] =
{
  SERVO_1_INITIAL_ANGLE_DEG,
  SERVO_2_INITIAL_ANGLE_DEG,
  SERVO_3_INITIAL_ANGLE_DEG
};

static float current_angles[SERVO_COUNT];
static float target_angles[SERVO_COUNT];
static uint32_t last_servo_tick;

static float Servo_ClampAngle(float angle_deg)
{
  if (angle_deg < SERVO_MIN_ANGLE_DEG) return SERVO_MIN_ANGLE_DEG;
  if (angle_deg > SERVO_MAX_ANGLE_DEG) return SERVO_MAX_ANGLE_DEG;
  return angle_deg;
}

static uint32_t Servo_AngleToPulse(float angle_deg)
{
  float safe_angle = Servo_ClampAngle(angle_deg);
  float pulse_us = (float)SERVO_MIN_PULSE_US
                 + safe_angle *
                   (float)(SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US) /
                   SERVO_MAX_ANGLE_DEG;
  return (uint32_t)(pulse_us + 0.5f);
}

HAL_StatusTypeDef Servo_Init(void)
{
  uint8_t index;

  for (index = 0U; index < SERVO_COUNT; ++index)
  {
    current_angles[index] = servo_initial_angles[index];
    target_angles[index] = servo_initial_angles[index];
    __HAL_TIM_SET_COMPARE(servo_channels[index].timer,
                          servo_channels[index].channel,
                          Servo_AngleToPulse(servo_initial_angles[index]));
    if (HAL_TIM_PWM_Start(servo_channels[index].timer,
                          servo_channels[index].channel) != HAL_OK)
    {
      return HAL_ERROR;
    }
  }

  last_servo_tick = HAL_GetTick();
  return HAL_OK;
}

HAL_StatusTypeDef Servo_SetAngle(uint8_t servo_number, float angle_deg)
{
  uint8_t index;
  float safe_angle;

  if ((servo_number == 0U) || (servo_number > SERVO_COUNT))
  {
    return HAL_ERROR;
  }

  index = servo_number - 1U;
  safe_angle = Servo_ClampAngle(angle_deg);
  current_angles[index] = safe_angle;
  target_angles[index] = safe_angle;
  __HAL_TIM_SET_COMPARE(servo_channels[index].timer,
                        servo_channels[index].channel,
                        Servo_AngleToPulse(safe_angle));
  return HAL_OK;
}

HAL_StatusTypeDef Servo_SetTargetAngle(uint8_t servo_number, float angle_deg)
{
  if ((servo_number == 0U) || (servo_number > SERVO_COUNT))
  {
    return HAL_ERROR;
  }

  target_angles[servo_number - 1U] = Servo_ClampAngle(angle_deg);
  return HAL_OK;
}

void Servo_Task(uint32_t now_ms)
{
  uint32_t elapsed_ms = now_ms - last_servo_tick;
  uint8_t index;

  if (elapsed_ms < SERVO_UPDATE_PERIOD_MS) return;
  last_servo_tick = now_ms;

  for (index = 0U; index < SERVO_COUNT; ++index)
  {
    float slew_rate = (index == 0U) ? SERVO_GIMBAL_SLEW_RATE_DEG_S
                                   : SERVO_GATE_SLEW_RATE_DEG_S;
    float max_step = slew_rate * (float)elapsed_ms / 1000.0f;
    float error = target_angles[index] - current_angles[index];

    if (max_step > 5.0f) max_step = 5.0f;
    if (error > max_step) current_angles[index] += max_step;
    else if (error < -max_step) current_angles[index] -= max_step;
    else current_angles[index] = target_angles[index];

    __HAL_TIM_SET_COMPARE(servo_channels[index].timer,
                          servo_channels[index].channel,
                          Servo_AngleToPulse(current_angles[index]));
  }
}
