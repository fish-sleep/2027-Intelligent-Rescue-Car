#ifndef FUNCTION_CAR_DRIVE_H
#define FUNCTION_CAR_DRIVE_H

#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 场地坐标系：
 *   原点：用户定义的 1 号位置，初始化为 (0, 0)
 *   +X：从 1 号位置指向 2 号位置
 *   +Y：从 1 号位置指向 3 号位置
 *   r = 0 度：车头朝向 +X
 *   r 为正：在场地图中顺时针旋转，即从 +X 转向 +Y
 */

/*
 * 电机每转一圈小车实际行进 220 mm（实测标定值）。
 * 轮径 70 mm 的理论周长为 π × 70 ≈ 219.9 mm，当前使用 220 mm；
 * 实际值以实车标定为准，不能只按轮径估算。
 */
#define DRIVE_WHEEL_TRAVEL_PER_REV_MM       (220.0f)

/* 两侧驱动轮中心间距，实测 180 mm。 */
#define DRIVE_TRACK_WIDTH_MM                (180.0f)

#define DRIVE_MOTOR_ADDRESS                 (1U)
/* 根据当前左右电机的实际安装方向定义车体前进方向。 */
#define DRIVE_LEFT_FORWARD_DIRECTION        (1U)
#define DRIVE_RIGHT_FORWARD_DIRECTION       (0U)
/* 将两侧编码器计数统一成：车体向前时计数增量为正。 */
#define DRIVE_LEFT_ENCODER_FORWARD_SIGN     (-1)
#define DRIVE_RIGHT_ENCODER_FORWARD_SIGN    (1)

/*
 * 当前 QMM01 安装方向下，小车从 +X 顺时针转向 +Y 时原始角度减小，
 * 因此乘以 -1，将陀螺仪角度转换成场地坐标系角度。
 */
#define DRIVE_IMU_TO_FIELD_SIGN             (-1.0f)

typedef enum {
    DRIVE_STATE_IDLE = 0,
    DRIVE_STATE_WAITING_FEEDBACK,
    DRIVE_STATE_ALIGNING_TO_PATH,
    DRIVE_STATE_MOVING_TO_TARGET,
    DRIVE_STATE_ALIGNING_FINAL_HEADING,
    DRIVE_STATE_ARRIVED,
    DRIVE_STATE_ERROR,
    DRIVE_STATE_SETTLING_AT_TARGET,  /* 进入位置容差后等待电机完全停止。 */
    DRIVE_STATE_VERIFYING_ARRIVAL    /* 最终调角停稳后复查位置和角度。 */
} Drive_State;

typedef struct {
    float x_mm;
    float y_mm;
    float heading_deg;
} Drive_Pose;

/* 调试观察量：最近一次实际下发给左右电机的转速和串口发送结果。 */
extern volatile int16_t g_drive_last_left_rpm;
extern volatile int16_t g_drive_last_right_rpm;
extern volatile uint8_t g_drive_last_left_tx_status;
extern volatile uint8_t g_drive_last_right_tx_status;
extern volatile uint32_t g_drive_speed_command_count;
extern volatile uint8_t g_drive_fault_flags;

/** 初始化电机反馈接收、里程计和导航控制器。 */
HAL_StatusTypeDef Drive_Init(void);

/** 在主循环中持续调用；本函数为非阻塞函数。 */
void Drive_Update(void);

/**
 * 设置导航目标，位置单位为毫米，车头角度单位为度。
 * 目标会立即保存，并由 Drive_Update() 持续执行。
 */
HAL_StatusTypeDef Drive_GoTo(float x_mm, float y_mm, float heading_deg);

/** 从当前位置先沿 X 轴、再沿 Y 轴到达目标，最后调整车头角度。 */
HAL_StatusTypeDef Drive_GoTo_line(float x_mm, float y_mm, float heading_deg);

/**
 * 先沿 r0_deg 所在直线行驶，再沿剩余的 X 轴或 Y 轴到达目标，
 * 最后将车头调整到 r1_deg。dir = 0 时前进，dir = 1 时倒车。
 */
HAL_StatusTypeDef Drive_GoTo_Angle(float x_mm, float y_mm,
                                   float r0_deg, uint8_t dir, float r1_deg);

/**
 * 从当前位置开始，车头转到 heading_deg 后向前行驶 distance_mm 毫米。
 * distance_mm 必须大于等于 0，结束时车头保持 heading_deg。
 */
HAL_StatusTypeDef Go_mm(float distance_mm, float heading_deg);

/** 按调用时的当前车头方向，向前直线行驶 distance_mm 毫米。 */
HAL_StatusTypeDef Go_Line_mm(float distance_mm);

/**
 * 原地连续旋转 rotation_deg 度，不在中间角度停车。
 * 正数沿航向角增大方向旋转，负数沿航向角减小方向旋转。
 */
HAL_StatusTypeDef Drive_TurnContinuous(float rotation_deg);

/**
 * 慢速原地连续旋转（搜索用）：以 rpm 的轮速差一直转，直到调用 Drive_Stop()。
 * rpm 为正时航向角增大，为负时减小；轮速 6 rpm 约 18°/s（一圈约 20 s）。
 */
HAL_StatusTypeDef Drive_SpinContinuous(float rpm);

/** 以指定转速持续直线前进，直到调用 Drive_Stop()。 */
HAL_StatusTypeDef Drive_ForwardContinuous(float rpm);

/**
 * 视觉伺服：以 forward_rpm 持续前进，同时按 steer_rpm 做差速纠偏
 * （steer_rpm 为正时航向角增大，即左轮减速、右轮加速）。
 * 已经处于伺服状态时只更新前进速度与纠偏量，不重启导航状态机，
 * 因此可以在每个视觉帧里反复调用实现逐帧纠偏。用 Drive_Stop() 结束。
 */
HAL_StatusTypeDef Drive_ForwardSteer(float forward_rpm, float steer_rpm);

/**
 * 设置直线行驶的固定基准转速，单位为 RPM。
 * rpm 为 0 时恢复按剩余距离自动计算转速；有效范围为 0～80 RPM。
 * 原地转向仍使用独立的转向转速，不受本函数影响。
 */
void Drive_SetForwardSpeed(float rpm);

/** 停止两侧电机并取消当前目标。 */
void Drive_Stop(void);

/** 重置已知场地位姿，例如将小车放到起始位置后调用。 */
void Drive_SetPose(float x_mm, float y_mm, float heading_deg);

/** 获取最新位姿估计值。 */
Drive_Pose Drive_GetPose(void);

/** 运行时设置 PID 参数（航向 Kp、航向 Kd、距离 Kp）。Kp<=0 忽略，Kd 允许为 0。 */
void Drive_SetPidGains(float heading_kp, float heading_kd, float distance_kp);

/** 运行时设置航向积分系数 Ki；Ki>=0 生效，设为 0 退回 PD。 */
void Drive_SetHeadingKi(float heading_ki);

/** 获取当前航向误差（度），供调试上传。 */
float Drive_GetHeadingErrorDeg(void);

/** 获取当前距离误差（mm），供调试上传。 */
float Drive_GetDistanceErrorMm(void);

/** 获取当前航向 Kp / Kd / Ki / 距离 Kp。 */
float Drive_GetHeadingKp(void);
float Drive_GetHeadingKd(void);
float Drive_GetHeadingKi(void);
float Drive_GetDistanceKp(void);

/** 获取场地坐标系下的航向角速度，单位 度/秒；IMU 无效时返回 0。 */
float Drive_GetYawRateDps(void);

/** 航向保持：用航向 PID 原地修正，把车头保持在目标航向。 */
void Drive_HoldHeading(float target_heading_deg);

/** 两侧编码器和 QMM01 航向数据均有效后返回非零值。 */
uint8_t Drive_HasValidPose(void);

/** 目标正在等待或执行时返回非零值。 */
uint8_t Drive_IsBusy(void);

/** 获取当前导航状态。 */
Drive_State Drive_GetState(void);

/** 将 main.c 中的 HAL 串口回调转发给电机反馈解析器。 */
void Drive_UART_RxCpltCallback(UART_HandleTypeDef *huart);
void Drive_UART_ErrorCallback(UART_HandleTypeDef *huart);

#ifdef __cplusplus
}
#endif

#endif
