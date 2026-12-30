#include "Car_drive.h"

#include "LK_IMU.h"
#include "usart.h"

#include <math.h>
#include <string.h>

#define DRIVE_ENCODER_COUNTS_PER_REV        (65536.0f)
#define DRIVE_DEG_PER_RAD                   (57.29577951308232f)
#define DRIVE_RAD_PER_DEG                   (0.017453292519943295f)

#define DRIVE_MOTOR_QUERY_PERIOD_MS         (20U)
#define DRIVE_CONTROL_PERIOD_MS             (20U)
#define DRIVE_FEEDBACK_TIMEOUT_MS           (500U)
#define DRIVE_IMU_FALLBACK_TIMEOUT_MS       (200U)
#define DRIVE_UART_TIMEOUT_MS               (20U)
#define DRIVE_MOTOR_REPLY_GUARD_MS           (5U)

#define DRIVE_FAULT_NONE                    (0U)
#define DRIVE_FAULT_LEFT                    (1U << 0)
#define DRIVE_FAULT_RIGHT                   (1U << 1)
#define DRIVE_FAULT_IMU                     (1U << 2)

#define DRIVE_POSITION_TOLERANCE_MM         (20.0f)
#define DRIVE_PATH_ALIGN_TOLERANCE_DEG      (5.0f)
/* 航向 PID 的死区：1° 内认为已对准。 */
#define DRIVE_FINAL_HEADING_TOLERANCE_DEG   (1.0f)
#define DRIVE_REALIGN_THRESHOLD_DEG         (35.0f)
#define DRIVE_DIRECTION_COMPONENT_EPSILON   (0.0001f)

#define DRIVE_MAX_FORWARD_RPM               (80.0f)
#define DRIVE_MIN_FORWARD_RPM               (18.0f)
/* 轮速输出范围：允许倒车，范围 -80 ~ +80 RPM */
#define DRIVE_MIN_WHEEL_RPM                 (-DRIVE_MAX_FORWARD_RPM)
/* 航向保持时的基准前进速度：0 = 只原地转向、不前进 */
#define DRIVE_HOLD_BASE_RPM                 (0.0f)
#define DRIVE_MAX_TURN_RPM                  (45.0f)
#define DRIVE_MIN_TURN_RPM                  (8.0f)
/*
 * 最小转向速度不再在误差很小时硬性顶到 8RPM：
 * 从最终航向容差 2° 到该角度之间线性收小，避免小误差过冲来回晃。
 */
#define DRIVE_MIN_TURN_FADE_DEG             (8.0f)
#define DRIVE_CONTINUOUS_TURN_RPM           (30.0f)
#define DRIVE_MAX_STEERING_RPM              (30.0f)
/*
 * T 型加减速（梯形速度曲线）：STM32 统一在软件里限制每个控制周期的轮速变化率。
 * 加速和减速都用固定斜率，单位 RPM/s；需要更丝滑就调小，需要更跟手就调大。
 */
#define DRIVE_ACCEL_RPM_PER_S               (300.0f)
#define DRIVE_DECEL_RPM_PER_S               (300.0f)
/* 单次轮廓积分允许的最长补步时间，避免控制任务被长时间阻塞后速度跳变。 */
#define DRIVE_PROFILE_MAX_DT_MS             (40U)
/* 平滑停车的最长等待时间（兜底，防止异常情况下死等）。 */
#define DRIVE_T_STOP_TIMEOUT_MS             (1000U)
/* PID 默认值：可在运行时由串口1（VOFA+）下发覆盖 */
#define DRIVE_DISTANCE_KP_DEFAULT           (1.0f)
#define DRIVE_HEADING_KP_DEFAULT            (0.70f)
/* 航向 D 项系数，单位 RPM/(度/秒)。先给小值，避免放大陀螺仪噪声；调大更阻尼。 */
#define DRIVE_HEADING_KD_DEFAULT            (0.28f)
/*
 * 航向 I 项系数，单位 RPM/(度·秒)。只用于消除持续的小航向偏差，先给保守值。
 * 如果小晃动反而变大，把 DRIVE_HEADING_KI_DEFAULT 改回 0 即可退回原 PD。
 */
#define DRIVE_HEADING_KI_DEFAULT            (0.05f)
/* I 项最大贡献，防止长时间偏差造成积分饱和。 */
#define DRIVE_HEADING_I_MAX_RPM             (8.0f)
/* 误差很小时不积分，避免在目标附近来回积累。 */
#define DRIVE_HEADING_I_DEADZONE_DEG        (0.5f)
#define DRIVE_MOTOR_STOP_ACCELERATION        (255U)

/*
 * Emm 速度模式加减速档位：0 表示不使用曲线、直接启动，1～255 使用曲线。
 * T 型加减速改由 STM32 软件轮廓完成（DRIVE_ACCEL/DECEL_RPM_PER_S），
 * 因此驱动器速度模式设为 0，避免电机内部曲线和软件斜坡叠加导致迟滞。
 * 停车帧仍使用 DRIVE_MOTOR_STOP_ACCELERATION 最大减速度。
 */
#define DRIVE_MOTOR_ACCELERATION            (0U)

/* 单次更新时，丢弃超过电机四圈的异常编码器跳变。 */
#define DRIVE_MAX_ENCODER_DELTA_COUNTS      (262144LL)


#define DRIVE_SPEED_CMD_MIN_DELTA_RPM       (1)
#define DRIVE_SPEED_CMD_MIN_INTERVAL_MS     (40U)
/* 指令完全不变时的低频刷新周期，防止某条指令丢失后电机长期停在旧速度。 */
#define DRIVE_SPEED_CMD_REFRESH_MS          (500U)

typedef struct {
    UART_HandleTypeDef *uart;
    volatile uint8_t rx_byte;
    uint8_t frame[8];
    uint8_t frame_length;
    uint8_t expected_length;
    volatile uint8_t position_negative;
    volatile uint32_t position_magnitude;
    volatile uint32_t position_sequence;
    volatile uint32_t last_position_tick;
} Drive_MotorReceiver;

typedef enum {
    DRIVE_LINE_STAGE_NONE = 0,
    DRIVE_LINE_STAGE_X,
    DRIVE_LINE_STAGE_Y
} Drive_LineStage;

typedef enum {
    DRIVE_ANGLE_STAGE_NONE = 0,
    DRIVE_ANGLE_STAGE_FIRST,
    DRIVE_ANGLE_STAGE_FINAL
} Drive_AngleStage;

static Drive_MotorReceiver g_left_receiver;
static Drive_MotorReceiver g_right_receiver;

static Drive_Pose g_pose;
static Drive_Pose g_target;
static Drive_Pose g_line_final_target;
static Drive_Pose g_angle_final_target;
static Drive_State g_state = DRIVE_STATE_IDLE;
static Drive_LineStage g_line_stage = DRIVE_LINE_STAGE_NONE;
static Drive_AngleStage g_angle_stage = DRIVE_ANGLE_STAGE_NONE;

static uint8_t g_initialized;
static uint8_t g_target_active;
static uint8_t g_continuous_turn_active;
static uint8_t g_continuous_forward_active;
static uint8_t g_encoder_ready;
static uint8_t g_imu_valid;
static uint8_t g_imu_reference_pending;
volatile uint8_t g_drive_fault_flags;
static uint8_t g_line_y_pending;
/* 0：自动选择；1：强制前进；-1：强制倒车。 */
static int8_t g_movement_direction_override;
/* 0：按剩余距离自动计算；大于 0：直线移动时固定使用该基准转速。 */
static float g_forward_speed_override_rpm;
static float g_continuous_turn_target_deg;
static float g_continuous_turn_progress_deg;
static float g_continuous_turn_last_heading_deg;
static float g_continuous_turn_direction;
static float g_continuous_forward_rpm;
/* 视觉伺服时的差速纠偏量：左轮 = 前进-纠偏，右轮 = 前进+纠偏。 */
static float g_continuous_forward_steer_rpm;
/* 速度指令发送闸门的最后一次实际下发记录。 */
static int16_t g_sent_left_rpm;
static int16_t g_sent_right_rpm;
static uint8_t g_sent_valid;
static uint32_t g_sent_tick;
/* T 型加减速软件轮廓：左右轮当前输出目标（浮点 RPM）与上次积分时刻。 */
static float g_profile_left_rpm;
static float g_profile_right_rpm;
static uint32_t g_profile_tick;
volatile int16_t g_drive_last_left_rpm;
volatile int16_t g_drive_last_right_rpm;
volatile uint8_t g_drive_last_left_tx_status;
volatile uint8_t g_drive_last_right_tx_status;
volatile uint32_t g_drive_speed_command_count;

static uint32_t g_left_used_sequence;
static uint32_t g_right_used_sequence;
static int64_t g_last_left_counts;
static int64_t g_last_right_counts;
static float g_last_odometry_heading_deg;
/* 航向 D 项状态：上一次误差与时间戳 */
static float g_turn_last_error_deg;
static uint32_t g_turn_last_tick;
static uint8_t g_turn_d_ready;
/* 可在运行时调整的 PID 参数（串口1下发覆盖） */
static float g_pid_heading_kp = DRIVE_HEADING_KP_DEFAULT;
static float g_pid_heading_kd = DRIVE_HEADING_KD_DEFAULT;
static float g_pid_heading_ki = DRIVE_HEADING_KI_DEFAULT;
static float g_pid_distance_kp = DRIVE_DISTANCE_KP_DEFAULT;
/* 航向积分项状态，单位 RPM；已经乘过 Ki。 */
static float g_pid_heading_integral_rpm;
/* 调试用：当前航向误差与距离 */
static float g_dbg_heading_error_deg;
static float g_dbg_distance_mm;

static uint16_t g_last_imu_sequence;
static uint32_t g_last_imu_tick;
static float g_imu_heading_offset_deg;
static float g_pending_reference_heading_deg;

static uint32_t g_last_query_tick;
static uint32_t g_last_control_tick;
static uint32_t g_motor_settle_start_tick;

static HAL_StatusTypeDef drive_start_target(float x_mm,
                                             float y_mm,
                                             float heading_deg);

static float drive_absf(float value)
{
    return (value < 0.0f) ? -value : value;
}

static float drive_clampf(float value, float minimum, float maximum)
{
    if (value < minimum) return minimum;
    if (value > maximum) return maximum;
    return value;
}

static float drive_normalize_heading(float heading_deg)
{
    while (heading_deg > 180.0f) heading_deg -= 360.0f;
    while (heading_deg <= -180.0f) heading_deg += 360.0f;
    return heading_deg;
}

static int16_t drive_round_rpm(float rpm)
{
    if (rpm >= 0.0f) return (int16_t)(rpm + 0.5f);
    return (int16_t)(rpm - 0.5f);
}

static uint8_t drive_value_is_valid(float value)
{
    if (value != value) return 0U;
    return (uint8_t)(drive_absf(value) <= 100000.0f);
}

static void drive_reset_parser(Drive_MotorReceiver *receiver, uint8_t byte)
{
    receiver->frame_length = 0U;
    receiver->expected_length = 0U;

    if (byte == DRIVE_MOTOR_ADDRESS) {
        receiver->frame[0] = byte;
        receiver->frame_length = 1U;
    }
}

static void drive_parse_motor_byte(Drive_MotorReceiver *receiver, uint8_t byte)
{
    uint32_t magnitude;

    if (receiver->frame_length == 0U) {
        if (byte == DRIVE_MOTOR_ADDRESS) {
            receiver->frame[0] = byte;
            receiver->frame_length = 1U;
        }
        return;
    }

    receiver->frame[receiver->frame_length++] = byte;

    if (receiver->frame_length == 2U) {
        receiver->expected_length = (byte == 0x36U) ? 8U : 4U;
    }

    if ((receiver->expected_length == 0U) ||
        (receiver->frame_length < receiver->expected_length)) {
        return;
    }

    if (receiver->frame[receiver->expected_length - 1U] != 0x6BU) {
        drive_reset_parser(receiver, byte);
        return;
    }

    if ((receiver->frame[1] == 0x36U) &&
        (receiver->frame[2] <= 1U)) {
        magnitude = ((uint32_t)receiver->frame[3] << 24) |
                    ((uint32_t)receiver->frame[4] << 16) |
                    ((uint32_t)receiver->frame[5] << 8) |
                    (uint32_t)receiver->frame[6];
        receiver->position_negative = receiver->frame[2];
        receiver->position_magnitude = magnitude;
        receiver->last_position_tick = HAL_GetTick();
        receiver->position_sequence++;
    }

    receiver->frame_length = 0U;
    receiver->expected_length = 0U;
}

static void drive_snapshot_motor(const Drive_MotorReceiver *receiver,
                                 uint8_t encoder_forward_positive,
                                 int64_t *counts,
                                 uint32_t *sequence,
                                 uint32_t *last_tick)
{
    uint32_t primask;
    uint8_t negative;
    uint32_t magnitude;

    primask = __get_PRIMASK();
    __disable_irq();
    negative = receiver->position_negative;
    magnitude = receiver->position_magnitude;
    *sequence = receiver->position_sequence;
    *last_tick = receiver->last_position_tick;
    if (primask == 0U) __enable_irq();

    *counts = (negative != 0U) ? -(int64_t)magnitude : (int64_t)magnitude;
    if (encoder_forward_positive == 0U) *counts = -*counts;
}

static HAL_StatusTypeDef drive_send_position_query(UART_HandleTypeDef *uart)
{
    uint8_t command[3];

    command[0] = DRIVE_MOTOR_ADDRESS;
    command[1] = 0x36U;
    command[2] = 0x6BU;
    return HAL_UART_Transmit(uart, command, sizeof(command), DRIVE_UART_TIMEOUT_MS);
}

/* 上电后显式使能电机，避免驱动器处于未使能状态而只收命令不转动。 */
static HAL_StatusTypeDef drive_send_motor_enable(UART_HandleTypeDef *uart)
{
    uint8_t command[6];

    command[0] = DRIVE_MOTOR_ADDRESS;
    command[1] = 0xF3U;
    command[2] = 0xABU;
    command[3] = 1U;
    command[4] = 0U;
    command[5] = 0x6BU;
    return HAL_UART_Transmit(uart, command, sizeof(command), DRIVE_UART_TIMEOUT_MS);
}

static HAL_StatusTypeDef drive_send_motor_speed(UART_HandleTypeDef *uart,
                                                 int16_t signed_rpm,
                                                 uint8_t forward_direction,
                                                 uint8_t acceleration)
{
    uint8_t command[8];
    uint16_t magnitude;
    uint8_t direction;

    if (signed_rpm < 0) {
        magnitude = (uint16_t)(-signed_rpm);
        direction = (uint8_t)(forward_direction == 0U);
    } else {
        magnitude = (uint16_t)signed_rpm;
        direction = forward_direction;
    }

    command[0] = DRIVE_MOTOR_ADDRESS;
    command[1] = 0xF6U;
    command[2] = direction;
    command[3] = (uint8_t)(magnitude >> 8);
    command[4] = (uint8_t)magnitude;
    command[5] = acceleration;
    command[6] = 0U;
    command[7] = 0x6BU;

    return HAL_UART_Transmit(uart, command, sizeof(command), DRIVE_UART_TIMEOUT_MS);
}

/* 判断新指令相对上次下发的变化量是否小到可以攒一拍再发。 */
static uint8_t drive_speed_change_is_small(int16_t left_command_rpm,
                                            int16_t right_command_rpm,
                                            uint32_t now)
{
    int16_t left_delta;
    int16_t right_delta;
    uint32_t elapsed_ms;

    if (g_sent_valid == 0U) return 0U;

    left_delta = (int16_t)((left_command_rpm >= g_sent_left_rpm) ?
                           (left_command_rpm - g_sent_left_rpm) :
                           (g_sent_left_rpm - left_command_rpm));
    right_delta = (int16_t)((right_command_rpm >= g_sent_right_rpm) ?
                            (right_command_rpm - g_sent_right_rpm) :
                            (g_sent_right_rpm - right_command_rpm));
    elapsed_ms = (uint32_t)(now - g_sent_tick);

    if ((left_delta == 0) && (right_delta == 0)) {
        /* 指令完全没变：只在刷新周期到了才重发一次。 */
        return (uint8_t)(elapsed_ms < DRIVE_SPEED_CMD_REFRESH_MS);
    }

    /* 变化量不足一个最小台阶，且距上次下发太近：先攒着。 */
    return (uint8_t)((left_delta < DRIVE_SPEED_CMD_MIN_DELTA_RPM) &&
                     (right_delta < DRIVE_SPEED_CMD_MIN_DELTA_RPM) &&
                     (elapsed_ms < DRIVE_SPEED_CMD_MIN_INTERVAL_MS));
}

/*
 * T 型加减速的单轮轮廓积分：
 *   速度朝着目标变化时按 DRIVE_ACCEL_RPM_PER_S 限制加速斜率；
 *   速度朝反方向回落（减速/回零/换向）时按 DRIVE_DECEL_RPM_PER_S 限制减速斜率。
 * 每个控制周期调用一次，斜坡为一次线性，因此整体速度曲线呈梯形（T 型）。
 */
static float drive_profile_rpm(float current, float target, float dt_s)
{
    float diff;
    float limit;
    float step;

    diff = target - current;
    if (diff == 0.0f) return current;

    limit = ((current * diff) < 0.0f) ? DRIVE_DECEL_RPM_PER_S :
                                        DRIVE_ACCEL_RPM_PER_S;
    step = limit * dt_s;

    if (diff > 0.0f) {
        if (diff <= step) return target;
        return current + step;
    }
    if (-diff <= step) return target;
    return current - step;
}

static HAL_StatusTypeDef drive_send_speed_pair(int16_t left_command_rpm,
                                               int16_t right_command_rpm,
                                               uint32_t now)
{
    HAL_StatusTypeDef left_status;
    HAL_StatusTypeDef right_status;

    /* 发送闸门：抑制连续减速段里低频幅度的重复下发，见上方宏定义说明。 */
    if (drive_speed_change_is_small(left_command_rpm, right_command_rpm,
                                    now) != 0U) {
        return HAL_OK;
    }

    g_sent_valid = 1U;
    g_sent_left_rpm = left_command_rpm;
    g_sent_right_rpm = right_command_rpm;
    g_sent_tick = now;

    g_drive_last_left_rpm = left_command_rpm;
    g_drive_last_right_rpm = right_command_rpm;
    g_drive_speed_command_count++;

    left_status = drive_send_motor_speed(&huart4,
                                          left_command_rpm,
                                          DRIVE_LEFT_FORWARD_DIRECTION,
                                          DRIVE_MOTOR_ACCELERATION);
    right_status = drive_send_motor_speed(&huart5,
                                           right_command_rpm,
                                           DRIVE_RIGHT_FORWARD_DIRECTION,
                                           DRIVE_MOTOR_ACCELERATION);
    g_drive_last_left_tx_status = (uint8_t)left_status;
    g_drive_last_right_tx_status = (uint8_t)right_status;

    if ((left_status != HAL_OK) || (right_status != HAL_OK)) return HAL_ERROR;
    return HAL_OK;
}

static HAL_StatusTypeDef drive_set_wheel_speeds(float left_rpm, float right_rpm)
{
    int16_t left_command_rpm;
    int16_t right_command_rpm;
    uint32_t now;
    uint32_t dt_ms;
    float dt_s;

    left_rpm = drive_clampf(left_rpm, DRIVE_MIN_WHEEL_RPM, DRIVE_MAX_FORWARD_RPM);
    right_rpm = drive_clampf(right_rpm, DRIVE_MIN_WHEEL_RPM, DRIVE_MAX_FORWARD_RPM);

    /* 软件 T 型轮廓：把目标轮速经过线性加减速斜坡后再下发。 */
    now = HAL_GetTick();
    dt_ms = (uint32_t)(now - g_profile_tick);
    if (dt_ms > DRIVE_PROFILE_MAX_DT_MS) dt_ms = DRIVE_PROFILE_MAX_DT_MS;
    dt_s = (float)dt_ms / 1000.0f;
    g_profile_left_rpm = drive_profile_rpm(g_profile_left_rpm, left_rpm, dt_s);
    g_profile_right_rpm = drive_profile_rpm(g_profile_right_rpm, right_rpm, dt_s);
    g_profile_tick = now;

    left_command_rpm = drive_round_rpm(g_profile_left_rpm);
    right_command_rpm = drive_round_rpm(g_profile_right_rpm);
    return drive_send_speed_pair(left_command_rpm, right_command_rpm, now);
}

/* 立即停止：故障/状态切换时使用，发送 0 速度帧并同步清零软件轮廓。 */
static void drive_command_stop(void)
{
    /* 停止时使用最大减速度，避免由前进切换到原地转向时产生圆弧漂移。 */
    (void)drive_send_motor_speed(&huart4, 0,
                                 DRIVE_LEFT_FORWARD_DIRECTION,
                                 DRIVE_MOTOR_STOP_ACCELERATION);
    (void)drive_send_motor_speed(&huart5, 0,
                                 DRIVE_RIGHT_FORWARD_DIRECTION,
                                 DRIVE_MOTOR_STOP_ACCELERATION);
    /* 同步调试变量，避免 VOFA/上位机看到的是上一次的非零指令 */
    g_drive_last_left_rpm = 0;
    g_drive_last_right_rpm = 0;
    /* 停车指令绕过闸门直接下发，闸门记录也要跟着归零。 */
    g_sent_valid = 1U;
    g_sent_left_rpm = 0;
    g_sent_right_rpm = 0;
    g_sent_tick = HAL_GetTick();
    /* 软件轮廓同步归零，下一段运动重新从 0 开始加速。 */
    g_profile_left_rpm = 0.0f;
    g_profile_right_rpm = 0.0f;
    g_profile_tick = HAL_GetTick();
    /* 停车后清掉航向积分和 D 项历史，下一段运动重新开始。 */
    g_pid_heading_integral_rpm = 0.0f;
    g_turn_d_ready = 0U;
    g_turn_last_error_deg = 0.0f;
}

/*
 * 平滑停车：按 DRIVE_DECEL_RPM_PER_S 把软件轮廓线性降到 0，
 * 用于正常流程中的 Drive_Stop()，避免高速直接发 0 造成顿挫。
 */
static void drive_smooth_stop_to_zero(void)
{
    uint32_t start_tick;
    uint32_t now;
    uint32_t dt_ms;
    float dt_s;
    int16_t left_command_rpm;
    int16_t right_command_rpm;

    if (g_initialized == 0U) return;

    start_tick = HAL_GetTick();
    while ((drive_absf(g_profile_left_rpm) > 0.5f) ||
           (drive_absf(g_profile_right_rpm) > 0.5f)) {
        if ((uint32_t)(HAL_GetTick() - start_tick) >=
            DRIVE_T_STOP_TIMEOUT_MS) {
            break;
        }

        now = HAL_GetTick();
        dt_ms = (uint32_t)(now - g_profile_tick);
        if (dt_ms == 0U) {
            HAL_Delay(1U);
            continue;
        }
        if (dt_ms > DRIVE_PROFILE_MAX_DT_MS) dt_ms = DRIVE_PROFILE_MAX_DT_MS;
        dt_s = (float)dt_ms / 1000.0f;

        g_profile_left_rpm = drive_profile_rpm(g_profile_left_rpm, 0.0f, dt_s);
        g_profile_right_rpm = drive_profile_rpm(g_profile_right_rpm, 0.0f, dt_s);
        g_profile_tick = now;

        left_command_rpm = drive_round_rpm(g_profile_left_rpm);
        right_command_rpm = drive_round_rpm(g_profile_right_rpm);
        (void)drive_send_speed_pair(left_command_rpm, right_command_rpm, now);
        HAL_Delay(1U);
    }

    /* 轮廓已接近 0，再发一次最终停止帧，确保电机完全停住。 */
    drive_command_stop();
}

static void drive_update_imu(uint32_t now)
{
    uint16_t sequence;
    float raw_heading_deg;

    if (CYZ_HasTelemetry() == 0U) return;

    sequence = CYZ_GetSequence();
    if (sequence == g_last_imu_sequence) return;

    raw_heading_deg = DRIVE_IMU_TO_FIELD_SIGN * CYZ_GetAngleDeg();
    if (g_imu_reference_pending != 0U) {
        g_imu_heading_offset_deg = drive_normalize_heading(
            g_pending_reference_heading_deg - raw_heading_deg);
        g_imu_reference_pending = 0U;
    }

    g_pose.heading_deg = drive_normalize_heading(
        raw_heading_deg + g_imu_heading_offset_deg);
    g_last_imu_sequence = sequence;
    g_last_imu_tick = now;
    g_imu_valid = 1U;
}

static void drive_update_odometry(uint32_t now)
{
    int64_t left_counts;
    int64_t right_counts;
    int64_t left_delta;
    int64_t right_delta;
    uint32_t left_sequence;
    uint32_t right_sequence;
    uint32_t left_tick;
    uint32_t right_tick;
    float left_mm;
    float right_mm;
    float center_mm;
    float heading_before_deg;
    float heading_delta_deg;
    float midpoint_heading_rad;

    drive_snapshot_motor(&g_left_receiver,
                         (uint8_t)(DRIVE_LEFT_ENCODER_FORWARD_SIGN > 0),
                         &left_counts, &left_sequence, &left_tick);
    drive_snapshot_motor(&g_right_receiver,
                         (uint8_t)(DRIVE_RIGHT_ENCODER_FORWARD_SIGN > 0),
                         &right_counts, &right_sequence, &right_tick);

    if ((left_sequence == 0U) || (right_sequence == 0U)) return;

    if (g_encoder_ready == 0U) {
        g_last_left_counts = left_counts;
        g_last_right_counts = right_counts;
        g_left_used_sequence = left_sequence;
        g_right_used_sequence = right_sequence;
        g_last_odometry_heading_deg = g_pose.heading_deg;
        g_encoder_ready = 1U;
        return;
    }

    if ((left_sequence == g_left_used_sequence) ||
        (right_sequence == g_right_used_sequence)) {
        return;
    }

    left_delta = left_counts - g_last_left_counts;
    right_delta = right_counts - g_last_right_counts;
    g_last_left_counts = left_counts;
    g_last_right_counts = right_counts;
    g_left_used_sequence = left_sequence;
    g_right_used_sequence = right_sequence;

    if ((left_delta > DRIVE_MAX_ENCODER_DELTA_COUNTS) ||
        (left_delta < -DRIVE_MAX_ENCODER_DELTA_COUNTS) ||
        (right_delta > DRIVE_MAX_ENCODER_DELTA_COUNTS) ||
        (right_delta < -DRIVE_MAX_ENCODER_DELTA_COUNTS)) {
        return;
    }

    left_mm = ((float)left_delta * DRIVE_WHEEL_TRAVEL_PER_REV_MM) /
              DRIVE_ENCODER_COUNTS_PER_REV;
    right_mm = ((float)right_delta * DRIVE_WHEEL_TRAVEL_PER_REV_MM) /
               DRIVE_ENCODER_COUNTS_PER_REV;
    center_mm = 0.5f * (left_mm + right_mm);

    heading_before_deg = g_last_odometry_heading_deg;
    if ((g_imu_valid == 0U) ||
        ((uint32_t)(now - g_last_imu_tick) > DRIVE_IMU_FALLBACK_TIMEOUT_MS)) {
        heading_delta_deg = ((left_mm - right_mm) / DRIVE_TRACK_WIDTH_MM) *
                            DRIVE_DEG_PER_RAD;
        g_pose.heading_deg = drive_normalize_heading(
            g_pose.heading_deg + heading_delta_deg);
    }

    heading_delta_deg = drive_normalize_heading(
        g_pose.heading_deg - heading_before_deg);
    midpoint_heading_rad = (heading_before_deg + 0.5f * heading_delta_deg) *
                           DRIVE_RAD_PER_DEG;
    g_pose.x_mm += center_mm * cosf(midpoint_heading_rad);
    g_pose.y_mm += center_mm * sinf(midpoint_heading_rad);
    g_last_odometry_heading_deg = g_pose.heading_deg;

    (void)left_tick;
    (void)right_tick;
}

/* 航向 PID 控制：P 项快速响应，D 项抑制震荡，I 项消除小偏差。 */
static float drive_turn_pid(float heading_error_deg, float max_rpm)
{
    uint32_t now;
    uint32_t dt_ms;
    float dt_s;
    float derivative;
    float p_term;
    float d_term;
    float turn_rpm;

    now = HAL_GetTick();

    /*
     * 航向 PID 统一死区：误差在 1° 内不再输出转向，也不继续积分。
     * 这不仅用于最终摆正，也用于直线行驶中的航向差速，避免小误差频繁修正造成车身轻晃。
     */
    if (drive_absf(heading_error_deg) <= DRIVE_FINAL_HEADING_TOLERANCE_DEG) {
        g_pid_heading_integral_rpm = 0.0f;
        g_turn_last_error_deg = heading_error_deg;
        g_turn_last_tick = now;
        g_turn_d_ready = 1U;
        return 0.0f;
    }

    if (g_turn_d_ready != 0U) {
        dt_ms = (uint32_t)(now - g_turn_last_tick);
        if (dt_ms == 0U) dt_ms = 1U;
        dt_s = (float)dt_ms / 1000.0f;
        derivative = (heading_error_deg - g_turn_last_error_deg)
                   * 1000.0f / (float)dt_ms;
    } else {
        dt_s = 0.0f;
        derivative = 0.0f;
    }

    g_turn_last_error_deg = heading_error_deg;
    g_turn_last_tick = now;
    g_turn_d_ready = 1U;

    p_term = g_pid_heading_kp * heading_error_deg;
    d_term = g_pid_heading_kd * derivative;

    if (drive_absf(heading_error_deg) <= DRIVE_HEADING_I_DEADZONE_DEG) {
        /* 进入小误差区后清掉积分，避免目标附近来回积累。 */
        g_pid_heading_integral_rpm = 0.0f;
    } else if ((g_pid_heading_ki > 0.0f) && (dt_s > 0.0f)) {
        float proposed_integral;
        float raw_output;

        proposed_integral = g_pid_heading_integral_rpm +
            g_pid_heading_ki * heading_error_deg * dt_s;
        proposed_integral = drive_clampf(proposed_integral,
                                         -DRIVE_HEADING_I_MAX_RPM,
                                         DRIVE_HEADING_I_MAX_RPM);
        raw_output = p_term + d_term + proposed_integral;
        /*
         * 条件积分抗饱和：
         * - 输出未饱和时正常积分；
         * - 已饱和但误差方向相反时允许积分回退；
         * - 已饱和且误差继续推高输出时停止积分。
         */
        if ((drive_absf(raw_output) <= max_rpm) ||
            ((raw_output > max_rpm) && (heading_error_deg < 0.0f)) ||
            ((raw_output < -max_rpm) && (heading_error_deg > 0.0f))) {
            g_pid_heading_integral_rpm = proposed_integral;
        }
    }

    turn_rpm = p_term + d_term + g_pid_heading_integral_rpm;
    return drive_clampf(turn_rpm, -max_rpm, max_rpm);
}

static float drive_turn_command(float heading_error_deg)
{
    float turn_rpm;
    float abs_error;
    float min_turn_rpm;

    turn_rpm = drive_turn_pid(heading_error_deg, DRIVE_MAX_TURN_RPM);
    abs_error = drive_absf(heading_error_deg);

    /*
     * 大误差仍保留 8RPM 下限来克服静摩擦；
     * 进入 2°~8° 区间后下限线性减小，2° 容差内不再强抬，
     * 避免小误差时 8RPM 反复过冲。
     */
    min_turn_rpm = DRIVE_MIN_TURN_RPM;
    if (abs_error < DRIVE_MIN_TURN_FADE_DEG) {
        if (abs_error <= DRIVE_FINAL_HEADING_TOLERANCE_DEG) {
            min_turn_rpm = 0.0f;
        } else {
            min_turn_rpm = DRIVE_MIN_TURN_RPM *
                (abs_error - DRIVE_FINAL_HEADING_TOLERANCE_DEG) /
                (DRIVE_MIN_TURN_FADE_DEG - DRIVE_FINAL_HEADING_TOLERANCE_DEG);
        }
    }

    if ((turn_rpm > 0.0f) && (turn_rpm < min_turn_rpm)) {
        turn_rpm = min_turn_rpm;
    } else if ((turn_rpm < 0.0f) && (turn_rpm > -min_turn_rpm)) {
        turn_rpm = -min_turn_rpm;
    }
    return turn_rpm;
}

static float drive_limit_absf(float value, float limit)
{
    if (limit < 0.0f) limit = -limit;
    if (value > limit) return limit;
    if (value < -limit) return -limit;
    return value;
}

/*
 * 梯形加减速的刹车距离约束（直线/转向通用）：
 *   - 直线：让目标前进速度不超过“按 DRIVE_DECEL_RPM_PER_S 能在剩余距离内停住”的速度；
 *     剩余距离扣掉位置容差，到达容差边界时允许速度为 0。
 *   - 转向：同理，按剩余角度和转向角速度换算。
 * 这样 T 型轮廓在末段可以真正减速到接近 0 再停车，而不是高速时突然发 0。
 */
static float drive_forward_brake_limit_rpm(float distance_mm)
{
    float effective_mm;
    float mm_per_s_per_rpm;

    effective_mm = distance_mm - DRIVE_POSITION_TOLERANCE_MM;
    if (effective_mm <= 0.0f) return 0.0f;

    mm_per_s_per_rpm = DRIVE_WHEEL_TRAVEL_PER_REV_MM / 60.0f;
    return sqrtf(2.0f * DRIVE_DECEL_RPM_PER_S * effective_mm /
                 mm_per_s_per_rpm);
}

static float drive_turn_brake_limit_rpm(float angle_error_deg,
                                        float tolerance_deg)
{
    float effective_deg;
    float deg_per_s_per_rpm;

    effective_deg = drive_absf(angle_error_deg) - tolerance_deg;
    if (effective_deg <= 0.0f) return 0.0f;

    deg_per_s_per_rpm = (2.0f * (DRIVE_WHEEL_TRAVEL_PER_REV_MM / 60.0f) *
                         DRIVE_DEG_PER_RAD) / DRIVE_TRACK_WIDTH_MM;
    return sqrtf(2.0f * DRIVE_DECEL_RPM_PER_S * effective_deg /
                 deg_per_s_per_rpm);
}

static void drive_update_navigation(void)
{
    uint32_t now;
    float delta_x;
    float delta_y;
    float distance_mm;
    float path_heading_deg;
    float heading_error_deg;
    float reverse_heading_error_deg;
    float movement_sign;
    float forward_rpm;
    float turn_rpm;
    float forward_brake_limit_rpm;

    if (g_target_active == 0U) return;

    if (Drive_HasValidPose() == 0U) {
        g_state = DRIVE_STATE_WAITING_FEEDBACK;
        drive_command_stop();
        return;
    }

    delta_x = g_target.x_mm - g_pose.x_mm;
    delta_y = g_target.y_mm - g_pose.y_mm;
    distance_mm = sqrtf(delta_x * delta_x + delta_y * delta_y);
    now = HAL_GetTick();

    if (g_state == DRIVE_STATE_WAITING_FEEDBACK) {
        g_state = DRIVE_STATE_ALIGNING_TO_PATH;
    }

    if ((g_state == DRIVE_STATE_ALIGNING_TO_PATH) ||
        (g_state == DRIVE_STATE_MOVING_TO_TARGET)) {
        if (distance_mm <= DRIVE_POSITION_TOLERANCE_MM) {
            drive_command_stop();
            g_motor_settle_start_tick = now;
            g_state = DRIVE_STATE_SETTLING_AT_TARGET;
            return;
        }

        path_heading_deg = atan2f(delta_y, delta_x) * DRIVE_DEG_PER_RAD;
        heading_error_deg = drive_normalize_heading(
            path_heading_deg - g_pose.heading_deg);
        reverse_heading_error_deg = drive_normalize_heading(
            path_heading_deg + 180.0f - g_pose.heading_deg);
        movement_sign = 1.0f;

        if (g_movement_direction_override < 0) {
            heading_error_deg = reverse_heading_error_deg;
            movement_sign = -1.0f;
        } else if ((g_movement_direction_override == 0) &&
                   (drive_absf(reverse_heading_error_deg) <
                    drive_absf(heading_error_deg))) {
            /* 普通导航选择转角较小的方向，避免原地转向 180 度。 */
            heading_error_deg = reverse_heading_error_deg;
            movement_sign = -1.0f;
        }

        /* 记录当前误差，供串口1上传给 VOFA+ */
        g_dbg_distance_mm = distance_mm;
        g_dbg_heading_error_deg = heading_error_deg;

        if (g_state == DRIVE_STATE_ALIGNING_TO_PATH) {
            if (drive_absf(heading_error_deg) <= DRIVE_PATH_ALIGN_TOLERANCE_DEG) {
                drive_command_stop();
                g_state = DRIVE_STATE_MOVING_TO_TARGET;
                return;
            }

            turn_rpm = drive_turn_command(heading_error_deg);
            /* T 型转向减速：按剩余角度限制转向目标速度，避免最后冲过头。 */
            turn_rpm = drive_limit_absf(
                turn_rpm,
                drive_turn_brake_limit_rpm(heading_error_deg,
                                           DRIVE_PATH_ALIGN_TOLERANCE_DEG));
            /* 按当前电机安装方向，正航向角使用左轮后退、右轮前进。 */
            (void)drive_set_wheel_speeds(-turn_rpm, turn_rpm);
            return;
        }

        if (drive_absf(heading_error_deg) > DRIVE_REALIGN_THRESHOLD_DEG) {
            drive_command_stop();
            g_state = DRIVE_STATE_ALIGNING_TO_PATH;
            return;
        }

        if (g_forward_speed_override_rpm > 0.0f) {
            forward_rpm = g_forward_speed_override_rpm;
        } else {
            forward_rpm = drive_clampf(
                g_pid_distance_kp * distance_mm,
                DRIVE_MIN_FORWARD_RPM,
                DRIVE_MAX_FORWARD_RPM);
        }
        /*
         * T 型直线减速：接近目标时按刹车距离限制目标前进速度，
         * 让软件轮廓能在位置容差前平滑降到接近 0。
         */
        forward_brake_limit_rpm = drive_forward_brake_limit_rpm(distance_mm);
        if (forward_rpm > forward_brake_limit_rpm) {
            forward_rpm = forward_brake_limit_rpm;
        }
        forward_rpm *= movement_sign;
        turn_rpm = drive_turn_pid(heading_error_deg, DRIVE_MAX_STEERING_RPM);
        (void)drive_set_wheel_speeds(forward_rpm - turn_rpm,
                                     forward_rpm + turn_rpm);
        return;
    }

    if (g_state == DRIVE_STATE_SETTLING_AT_TARGET) {
        if ((uint32_t)(now - g_motor_settle_start_tick) < 200U) {
            return;
        }

        if (distance_mm > DRIVE_POSITION_TOLERANCE_MM) {
            g_state = DRIVE_STATE_ALIGNING_TO_PATH;
            return;
        }

        g_state = DRIVE_STATE_ALIGNING_FINAL_HEADING;
        return;
    }

    if (g_state == DRIVE_STATE_ALIGNING_FINAL_HEADING) {
        heading_error_deg = drive_normalize_heading(
            g_target.heading_deg - g_pose.heading_deg);
        if (drive_absf(heading_error_deg) <= DRIVE_FINAL_HEADING_TOLERANCE_DEG) {
            drive_command_stop();
            g_motor_settle_start_tick = now;
            g_state = DRIVE_STATE_VERIFYING_ARRIVAL;
            return;
        }

        turn_rpm = drive_turn_command(heading_error_deg);
        /* T 型转向减速：最终摆正同样按剩余角度限制目标转速。 */
        turn_rpm = drive_limit_absf(
            turn_rpm,
            drive_turn_brake_limit_rpm(heading_error_deg,
                                       DRIVE_FINAL_HEADING_TOLERANCE_DEG));
        (void)drive_set_wheel_speeds(-turn_rpm, turn_rpm);
        return;
    }

    if (g_state == DRIVE_STATE_VERIFYING_ARRIVAL) {
        if ((uint32_t)(now - g_motor_settle_start_tick) < 200U) {
            return;
        }

        heading_error_deg = drive_normalize_heading(
            g_target.heading_deg - g_pose.heading_deg);
        if (distance_mm > DRIVE_POSITION_TOLERANCE_MM) {
            g_state = DRIVE_STATE_ALIGNING_TO_PATH;
            return;
        }
        if (drive_absf(heading_error_deg) > DRIVE_FINAL_HEADING_TOLERANCE_DEG) {
            g_state = DRIVE_STATE_ALIGNING_FINAL_HEADING;
            return;
        }

        g_target_active = 0U;
        g_state = DRIVE_STATE_ARRIVED;
    }
}

static void drive_update_continuous_turn_progress(void)
{
    float heading_delta_deg;

    if ((g_continuous_turn_active == 0U) ||
        (Drive_HasValidPose() == 0U)) return;

    heading_delta_deg = drive_normalize_heading(
        g_pose.heading_deg - g_continuous_turn_last_heading_deg);
    g_continuous_turn_last_heading_deg = g_pose.heading_deg;
    g_continuous_turn_progress_deg +=
        heading_delta_deg * g_continuous_turn_direction;
    if (g_continuous_turn_progress_deg < 0.0f) {
        g_continuous_turn_progress_deg = 0.0f;
    }
}

static void drive_update_continuous_turn_control(void)
{
    float turn_rpm;
    float remaining_deg;

    if (g_continuous_turn_active == 0U) return;

    if (g_continuous_turn_progress_deg >= g_continuous_turn_target_deg) {
        drive_command_stop();
        g_continuous_turn_active = 0U;
        g_state = DRIVE_STATE_ARRIVED;
        return;
    }

    remaining_deg = g_continuous_turn_target_deg - g_continuous_turn_progress_deg;
    turn_rpm = DRIVE_CONTINUOUS_TURN_RPM * g_continuous_turn_direction;
    turn_rpm = drive_limit_absf(turn_rpm,
                                drive_turn_brake_limit_rpm(remaining_deg, 0.0f));
    if (drive_set_wheel_speeds(-turn_rpm, turn_rpm) != HAL_OK) {
        drive_command_stop();
        g_continuous_turn_active = 0U;
        g_drive_fault_flags |= DRIVE_FAULT_LEFT | DRIVE_FAULT_RIGHT;
        g_state = DRIVE_STATE_ERROR;
    }
}

static void drive_update_continuous_forward_control(void)
{
    if (g_continuous_forward_active == 0U) return;

    if (drive_set_wheel_speeds(g_continuous_forward_rpm -
                               g_continuous_forward_steer_rpm,
                               g_continuous_forward_rpm +
                               g_continuous_forward_steer_rpm) != HAL_OK) {
        drive_command_stop();
        g_continuous_forward_active = 0U;
        g_drive_fault_flags |= DRIVE_FAULT_LEFT | DRIVE_FAULT_RIGHT;
        g_state = DRIVE_STATE_ERROR;
    }
}

static void drive_update_line_navigation(void)
{
    if (g_state != DRIVE_STATE_ARRIVED) return;

    if ((g_line_stage == DRIVE_LINE_STAGE_X) && (g_line_y_pending != 0U)) {
        g_line_stage = DRIVE_LINE_STAGE_Y;
        g_line_y_pending = 0U;
        if (drive_start_target(g_line_final_target.x_mm,
                               g_line_final_target.y_mm,
                               g_line_final_target.heading_deg) != HAL_OK) {
            g_line_stage = DRIVE_LINE_STAGE_NONE;
        }
        return;
    }

    if ((g_line_stage == DRIVE_LINE_STAGE_X) ||
        (g_line_stage == DRIVE_LINE_STAGE_Y)) {
        g_line_stage = DRIVE_LINE_STAGE_NONE;
        g_line_y_pending = 0U;
    }
}

static void drive_update_angle_navigation(void)
{
    if (g_state != DRIVE_STATE_ARRIVED) return;

    if (g_angle_stage == DRIVE_ANGLE_STAGE_FIRST) {
        g_movement_direction_override = 0;
        g_angle_stage = DRIVE_ANGLE_STAGE_FINAL;
        if (drive_start_target(g_angle_final_target.x_mm,
                               g_angle_final_target.y_mm,
                               g_angle_final_target.heading_deg) != HAL_OK) {
            g_angle_stage = DRIVE_ANGLE_STAGE_NONE;
        }
        return;
    }

    if (g_angle_stage == DRIVE_ANGLE_STAGE_FINAL) {
        g_angle_stage = DRIVE_ANGLE_STAGE_NONE;
        g_movement_direction_override = 0;
    }
}

HAL_StatusTypeDef Drive_Init(void)
{
    HAL_StatusTypeDef left_status;
    HAL_StatusTypeDef right_status;
    uint32_t now;

    memset(&g_left_receiver, 0, sizeof(g_left_receiver));
    memset(&g_right_receiver, 0, sizeof(g_right_receiver));
    g_forward_speed_override_rpm = 0.0f;
    g_sent_left_rpm = 0;
    g_sent_right_rpm = 0;
    g_sent_valid = 0U;
    g_sent_tick = 0U;
    g_left_receiver.uart = &huart4;
    g_right_receiver.uart = &huart5;

    memset(&g_pose, 0, sizeof(g_pose));
    memset(&g_target, 0, sizeof(g_target));
    memset(&g_line_final_target, 0, sizeof(g_line_final_target));
    memset(&g_angle_final_target, 0, sizeof(g_angle_final_target));
    g_initialized = 0U;
    g_state = DRIVE_STATE_IDLE;
    g_line_stage = DRIVE_LINE_STAGE_NONE;
    g_angle_stage = DRIVE_ANGLE_STAGE_NONE;
    g_target_active = 0U;
    g_continuous_turn_active = 0U;
    g_continuous_forward_active = 0U;
    g_encoder_ready = 0U;
    g_imu_valid = 0U;
    g_imu_reference_pending = 1U;
    g_drive_fault_flags = DRIVE_FAULT_NONE;
    g_line_y_pending = 0U;
    g_movement_direction_override = 0;
    g_continuous_turn_target_deg = 0.0f;
    g_continuous_turn_progress_deg = 0.0f;
    g_continuous_turn_last_heading_deg = 0.0f;
    g_continuous_turn_direction = 1.0f;
    g_pid_heading_integral_rpm = 0.0f;
    g_turn_last_error_deg = 0.0f;
    g_turn_last_tick = 0U;
    g_turn_d_ready = 0U;
    g_continuous_forward_rpm = 0.0f;
    g_continuous_forward_steer_rpm = 0.0f;
    g_pending_reference_heading_deg = 0.0f;
    g_imu_heading_offset_deg = 0.0f;
    g_last_imu_sequence = (CYZ_HasTelemetry() != 0U) ?
                          CYZ_GetSequence() : 0xFFFFU;

    now = HAL_GetTick();
    g_last_query_tick = now;
    g_last_control_tick = now - DRIVE_CONTROL_PERIOD_MS;
    g_motor_settle_start_tick = now;
    g_profile_left_rpm = 0.0f;
    g_profile_right_rpm = 0.0f;
    g_profile_tick = now;

    left_status = HAL_UART_Receive_IT(&huart4,
                                     (uint8_t *)&g_left_receiver.rx_byte,
                                     1U);
    right_status = HAL_UART_Receive_IT(&huart5,
                                      (uint8_t *)&g_right_receiver.rx_byte,
                                      1U);
    if ((left_status != HAL_OK) || (right_status != HAL_OK)) {
        if (left_status != HAL_OK) g_drive_fault_flags |= DRIVE_FAULT_LEFT;
        if (right_status != HAL_OK) g_drive_fault_flags |= DRIVE_FAULT_RIGHT;
        g_state = DRIVE_STATE_ERROR;
        return HAL_ERROR;
    }

    left_status = drive_send_motor_enable(&huart4);
    right_status = drive_send_motor_enable(&huart5);
    g_drive_last_left_tx_status = (uint8_t)left_status;
    g_drive_last_right_tx_status = (uint8_t)right_status;
    if ((left_status != HAL_OK) || (right_status != HAL_OK)) {
        if (left_status != HAL_OK) g_drive_fault_flags |= DRIVE_FAULT_LEFT;
        if (right_status != HAL_OK) g_drive_fault_flags |= DRIVE_FAULT_RIGHT;
        g_state = DRIVE_STATE_ERROR;
        return HAL_ERROR;
    }
    HAL_Delay(DRIVE_MOTOR_REPLY_GUARD_MS);

    g_initialized = 1U;
    drive_command_stop();
    HAL_Delay(DRIVE_MOTOR_REPLY_GUARD_MS);
    g_last_query_tick = HAL_GetTick();
    (void)drive_send_position_query(&huart4);
    (void)drive_send_position_query(&huart5);
    return HAL_OK;
}

void Drive_Update(void)
{
    uint32_t now;
    uint32_t left_tick;
    uint32_t right_tick;
    uint32_t feedback_now;
    uint32_t unused_sequence;
    int64_t unused_counts;
    uint8_t fault_flags;

    if (g_initialized == 0U) return;

    now = HAL_GetTick();
    drive_update_imu(now);
    drive_update_odometry(now);
    drive_update_continuous_turn_progress();

    if ((uint32_t)(now - g_last_query_tick) >= DRIVE_MOTOR_QUERY_PERIOD_MS) {
        g_last_query_tick = now;
        (void)drive_send_position_query(&huart4);
        (void)drive_send_position_query(&huart5);
    }

    if (((g_target_active != 0U) ||
         (g_continuous_turn_active != 0U) ||
         (g_continuous_forward_active != 0U)) &&
        (Drive_HasValidPose() != 0U)) {
        drive_snapshot_motor(&g_left_receiver, 1U,
                             &unused_counts, &unused_sequence, &left_tick);
        drive_snapshot_motor(&g_right_receiver, 1U,
                             &unused_counts, &unused_sequence, &right_tick);
        feedback_now = HAL_GetTick();
        fault_flags = DRIVE_FAULT_NONE;
        if ((uint32_t)(feedback_now - left_tick) > DRIVE_FEEDBACK_TIMEOUT_MS) {
            fault_flags |= DRIVE_FAULT_LEFT;
        }
        if ((uint32_t)(feedback_now - right_tick) > DRIVE_FEEDBACK_TIMEOUT_MS) {
            fault_flags |= DRIVE_FAULT_RIGHT;
        }
        if ((uint32_t)(feedback_now - g_last_imu_tick) > DRIVE_FEEDBACK_TIMEOUT_MS) {
            fault_flags |= DRIVE_FAULT_IMU;
        }
        if (fault_flags != DRIVE_FAULT_NONE) {
            g_drive_fault_flags = fault_flags;
            drive_command_stop();
            g_target_active = 0U;
            g_continuous_turn_active = 0U;
            g_continuous_forward_active = 0U;
            g_line_stage = DRIVE_LINE_STAGE_NONE;
            g_angle_stage = DRIVE_ANGLE_STAGE_NONE;
            g_line_y_pending = 0U;
            g_movement_direction_override = 0;
            g_state = DRIVE_STATE_ERROR;
        }
    }

    now = HAL_GetTick();
    if (((uint32_t)(now - g_last_control_tick) >= DRIVE_CONTROL_PERIOD_MS) &&
        ((uint32_t)(now - g_last_query_tick) >= DRIVE_MOTOR_REPLY_GUARD_MS)) {
        g_last_control_tick = now;
        if (g_continuous_forward_active != 0U) {
            drive_update_continuous_forward_control();
        } else if (g_continuous_turn_active != 0U) {
            drive_update_continuous_turn_control();
        } else {
            drive_update_navigation();
            drive_update_line_navigation();
            drive_update_angle_navigation();
        }
    }

}

static HAL_StatusTypeDef drive_start_target(float x_mm,
                                             float y_mm,
                                             float heading_deg)
{
    if ((drive_value_is_valid(x_mm) == 0U) ||
        (drive_value_is_valid(y_mm) == 0U) ||
        (drive_value_is_valid(heading_deg) == 0U) ||
        (g_initialized == 0U)) {
        return HAL_ERROR;
    }

    g_target.x_mm = x_mm;
    g_target.y_mm = y_mm;
    g_target.heading_deg = drive_normalize_heading(heading_deg);
    g_drive_fault_flags = DRIVE_FAULT_NONE;
    g_continuous_turn_active = 0U;
    g_continuous_forward_active = 0U;
    g_target_active = 1U;
    g_pid_heading_integral_rpm = 0.0f;
    g_turn_last_error_deg = 0.0f;
    g_turn_d_ready = 0U;
    g_state = (Drive_HasValidPose() != 0U) ?
              DRIVE_STATE_ALIGNING_TO_PATH : DRIVE_STATE_WAITING_FEEDBACK;
    return HAL_OK;
}

HAL_StatusTypeDef Drive_GoTo(float x_mm, float y_mm, float heading_deg)
{
    HAL_StatusTypeDef status;

    status = drive_start_target(x_mm, y_mm, heading_deg);
    if (status == HAL_OK) {
        g_line_stage = DRIVE_LINE_STAGE_NONE;
        g_angle_stage = DRIVE_ANGLE_STAGE_NONE;
        g_line_y_pending = 0U;
        g_movement_direction_override = 0;
    }
    return status;
}

HAL_StatusTypeDef Drive_GoTo_line(float x_mm, float y_mm, float heading_deg)
{
    Drive_Pose pose;
    HAL_StatusTypeDef status;
    float delta_x;
    float delta_y;
    float x_stage_heading_deg;

    if ((drive_value_is_valid(x_mm) == 0U) ||
        (drive_value_is_valid(y_mm) == 0U) ||
        (drive_value_is_valid(heading_deg) == 0U) ||
        (g_initialized == 0U)) {
        return HAL_ERROR;
    }

    pose = Drive_GetPose();
    delta_x = x_mm - pose.x_mm;
    delta_y = y_mm - pose.y_mm;
    g_line_final_target.x_mm = x_mm;
    g_line_final_target.y_mm = y_mm;
    g_line_final_target.heading_deg = drive_normalize_heading(heading_deg);

    if (drive_absf(delta_x) > DRIVE_POSITION_TOLERANCE_MM) {
        g_line_stage = DRIVE_LINE_STAGE_X;
        g_line_y_pending = (uint8_t)(
            drive_absf(delta_y) > DRIVE_POSITION_TOLERANCE_MM);
        if (g_line_y_pending != 0U) {
            x_stage_heading_deg = (delta_y >= 0.0f) ? 90.0f : -90.0f;
        } else {
            x_stage_heading_deg = g_line_final_target.heading_deg;
        }
        status = drive_start_target(x_mm, pose.y_mm, x_stage_heading_deg);
    } else {
        g_line_stage = DRIVE_LINE_STAGE_Y;
        g_line_y_pending = 0U;
        status = drive_start_target(x_mm, y_mm,
                                    g_line_final_target.heading_deg);
    }

    if (status != HAL_OK) {
        g_line_stage = DRIVE_LINE_STAGE_NONE;
        g_line_y_pending = 0U;
    } else {
        g_angle_stage = DRIVE_ANGLE_STAGE_NONE;
        g_movement_direction_override = 0;
    }
    return status;
}

HAL_StatusTypeDef Drive_GoTo_Angle(float x_mm, float y_mm,
                                   float r0_deg, uint8_t dir, float r1_deg)
{
    Drive_Pose pose;
    HAL_StatusTypeDef status;
    float delta_x;
    float delta_y;
    float target_distance;
    float r0_normalized;
    float direction_x;
    float direction_y;
    float candidate_t;
    float candidate_distance;
    float best_t;
    float best_distance;
    float waypoint_x;
    float waypoint_y;
    float remainder_distance;
    int8_t travel_direction;
    uint8_t candidate_found;
    uint8_t x_candidate_selected;

    if ((drive_value_is_valid(x_mm) == 0U) ||
        (drive_value_is_valid(y_mm) == 0U) ||
        (drive_value_is_valid(r0_deg) == 0U) ||
        (drive_value_is_valid(r1_deg) == 0U) ||
        (dir > 1U) ||
        (g_initialized == 0U)) {
        return HAL_ERROR;
    }

    pose = Drive_GetPose();
    delta_x = x_mm - pose.x_mm;
    delta_y = y_mm - pose.y_mm;
    target_distance = sqrtf(delta_x * delta_x + delta_y * delta_y);
    r0_normalized = drive_normalize_heading(r0_deg);
    direction_x = cosf(r0_normalized * DRIVE_RAD_PER_DEG);
    direction_y = sinf(r0_normalized * DRIVE_RAD_PER_DEG);
    travel_direction = (dir == 0U) ? 1 : -1;
    candidate_found = 0U;
    x_candidate_selected = 0U;
    best_t = 0.0f;
    best_distance = 0.0f;

    /* dir 为 0 时前进、为 1 时倒车，取最先到达的目标 X/Y 坐标线。 */
    if (target_distance > DRIVE_POSITION_TOLERANCE_MM) {
        if (drive_absf(direction_x) > DRIVE_DIRECTION_COMPONENT_EPSILON) {
            candidate_t = delta_x / direction_x;
            candidate_distance = drive_absf(candidate_t);
            if ((candidate_t * (float)travel_direction) >
                DRIVE_POSITION_TOLERANCE_MM) {
                candidate_found = 1U;
                x_candidate_selected = 1U;
                best_t = candidate_t;
                best_distance = candidate_distance;
            }
        }

        if (drive_absf(direction_y) > DRIVE_DIRECTION_COMPONENT_EPSILON) {
            candidate_t = delta_y / direction_y;
            candidate_distance = drive_absf(candidate_t);
            if (((candidate_t * (float)travel_direction) >
                 DRIVE_POSITION_TOLERANCE_MM) &&
                ((candidate_found == 0U) ||
                 (candidate_distance < best_distance))) {
                candidate_found = 1U;
                x_candidate_selected = 0U;
                best_t = candidate_t;
                best_distance = candidate_distance;
            }
        }
    }

    g_angle_final_target.x_mm = x_mm;
    g_angle_final_target.y_mm = y_mm;
    g_angle_final_target.heading_deg = drive_normalize_heading(r1_deg);

    if (candidate_found != 0U) {
        waypoint_x = pose.x_mm + best_t * direction_x;
        waypoint_y = pose.y_mm + best_t * direction_y;
        if (x_candidate_selected != 0U) {
            waypoint_x = x_mm;
        } else {
            waypoint_y = y_mm;
        }

        if ((drive_value_is_valid(waypoint_x) == 0U) ||
            (drive_value_is_valid(waypoint_y) == 0U)) {
            return HAL_ERROR;
        }

        delta_x = x_mm - waypoint_x;
        delta_y = y_mm - waypoint_y;
        remainder_distance = sqrtf(delta_x * delta_x + delta_y * delta_y);
        if (remainder_distance > DRIVE_POSITION_TOLERANCE_MM) {
            status = drive_start_target(waypoint_x, waypoint_y, r0_normalized);
            if (status == HAL_OK) {
                g_angle_stage = DRIVE_ANGLE_STAGE_FIRST;
                g_movement_direction_override = travel_direction;
            }
        } else {
            status = drive_start_target(x_mm, y_mm,
                                        g_angle_final_target.heading_deg);
            if (status == HAL_OK) {
                g_angle_stage = DRIVE_ANGLE_STAGE_FINAL;
                g_movement_direction_override = travel_direction;
            }
        }
    } else {
        /* 目标太近或 r0 段没有有效路程时，直接完成剩余坐标和最终角度。 */
        status = drive_start_target(x_mm, y_mm,
                                    g_angle_final_target.heading_deg);
        if (status == HAL_OK) {
            g_angle_stage = DRIVE_ANGLE_STAGE_FINAL;
            g_movement_direction_override = 0;
        }
    }

    if (status == HAL_OK) {
        g_line_stage = DRIVE_LINE_STAGE_NONE;
        g_line_y_pending = 0U;
    } else {
        g_angle_stage = DRIVE_ANGLE_STAGE_NONE;
        g_movement_direction_override = 0;
    }
    return status;
}

HAL_StatusTypeDef Go_mm(float distance_mm, float heading_deg)
{
    Drive_Pose pose;
    HAL_StatusTypeDef status;
    float heading_normalized;
    float heading_rad;
    float target_x_mm;
    float target_y_mm;

    if ((drive_value_is_valid(distance_mm) == 0U) ||
        (drive_value_is_valid(heading_deg) == 0U) ||
        (distance_mm < 0.0f) ||
        (g_initialized == 0U)) {
        return HAL_ERROR;
    }

    pose = Drive_GetPose();
    heading_normalized = drive_normalize_heading(heading_deg);
    heading_rad = heading_normalized * DRIVE_RAD_PER_DEG;
    target_x_mm = pose.x_mm + distance_mm * cosf(heading_rad);
    target_y_mm = pose.y_mm + distance_mm * sinf(heading_rad);

    status = drive_start_target(target_x_mm, target_y_mm,
                                heading_normalized);
    if (status == HAL_OK) {
        g_line_stage = DRIVE_LINE_STAGE_NONE;
        g_line_y_pending = 0U;
        /* 复用最终阶段，在到达后自动清除强制前进状态。 */
        g_angle_stage = DRIVE_ANGLE_STAGE_FINAL;
        g_movement_direction_override = 1;
    }
    return status;
}

HAL_StatusTypeDef Go_Line_mm(float distance_mm)
{
    Drive_Pose pose;

    pose = Drive_GetPose();
    return Go_mm(distance_mm, pose.heading_deg);
}

HAL_StatusTypeDef Drive_TurnContinuous(float rotation_deg)
{
    float turn_rpm;

    if ((drive_value_is_valid(rotation_deg) == 0U) ||
        (drive_absf(rotation_deg) < DRIVE_FINAL_HEADING_TOLERANCE_DEG) ||
        (g_initialized == 0U) ||
        (Drive_HasValidPose() == 0U) ||
        (Drive_IsBusy() != 0U)) {
        return HAL_ERROR;
    }

    g_target_active = 0U;
    g_continuous_forward_active = 0U;
    g_line_stage = DRIVE_LINE_STAGE_NONE;
    g_angle_stage = DRIVE_ANGLE_STAGE_NONE;
    g_line_y_pending = 0U;
    g_movement_direction_override = 0;
    g_drive_fault_flags = DRIVE_FAULT_NONE;
    g_continuous_turn_target_deg = drive_absf(rotation_deg);
    g_continuous_turn_progress_deg = 0.0f;
    g_continuous_turn_last_heading_deg = g_pose.heading_deg;
    g_continuous_turn_direction = (rotation_deg > 0.0f) ? 1.0f : -1.0f;
    g_continuous_turn_active = 1U;
    g_state = DRIVE_STATE_ALIGNING_FINAL_HEADING;

    turn_rpm = DRIVE_CONTINUOUS_TURN_RPM * g_continuous_turn_direction;
    if (drive_set_wheel_speeds(-turn_rpm, turn_rpm) != HAL_OK) {
        drive_command_stop();
        g_continuous_turn_active = 0U;
        g_state = DRIVE_STATE_ERROR;
        return HAL_ERROR;
    }
    return HAL_OK;
}

HAL_StatusTypeDef Drive_SpinContinuous(float rpm)
{
    float turn_rpm;

    if ((drive_value_is_valid(rpm) == 0U) ||
        (g_initialized == 0U) ||
        (Drive_HasValidPose() == 0U) ||
        (Drive_IsBusy() != 0U)) {
        return HAL_ERROR;
    }

    turn_rpm = drive_clampf(rpm,
                            -DRIVE_MAX_STEERING_RPM,
                            DRIVE_MAX_STEERING_RPM);
    if (drive_absf(turn_rpm) < 1.0f) {
        return HAL_ERROR;
    }

    g_target_active = 0U;
    g_continuous_turn_active = 0U;
    g_line_stage = DRIVE_LINE_STAGE_NONE;
    g_angle_stage = DRIVE_ANGLE_STAGE_NONE;
    g_line_y_pending = 0U;
    g_movement_direction_override = 0;
    g_drive_fault_flags = DRIVE_FAULT_NONE;
    /*
     * 借用连续前进伺服通道：前进速度给 0、纠偏量给轮速，
     * drive_update_continuous_forward_control() 会算出左右轮 -r/+r，
     * 也就是原地慢慢转圈，直到调用 Drive_Stop()。
     */
    g_continuous_forward_rpm = 0.0f;
    g_continuous_forward_steer_rpm = turn_rpm;
    g_continuous_forward_active = 1U;
    g_state = DRIVE_STATE_MOVING_TO_TARGET;

    if (drive_set_wheel_speeds(-turn_rpm, turn_rpm) != HAL_OK) {
        drive_command_stop();
        g_continuous_forward_active = 0U;
        g_state = DRIVE_STATE_ERROR;
        return HAL_ERROR;
    }
    return HAL_OK;
}

static HAL_StatusTypeDef drive_start_continuous_forward(float rpm, float steer_rpm)
{
    if ((drive_value_is_valid(rpm) == 0U) ||
        (drive_value_is_valid(steer_rpm) == 0U) ||
        (rpm <= 0.0f) ||
        (g_initialized == 0U) ||
        (Drive_HasValidPose() == 0U)) {
        return HAL_ERROR;
    }

    g_target_active = 0U;
    g_continuous_turn_active = 0U;
    g_line_stage = DRIVE_LINE_STAGE_NONE;
    g_angle_stage = DRIVE_ANGLE_STAGE_NONE;
    g_line_y_pending = 0U;
    g_movement_direction_override = 0;
    g_drive_fault_flags = DRIVE_FAULT_NONE;
    g_continuous_forward_rpm = drive_clampf(rpm,
                                             DRIVE_MIN_FORWARD_RPM,
                                             DRIVE_MAX_FORWARD_RPM);
    g_continuous_forward_steer_rpm = drive_clampf(steer_rpm,
                                                   -DRIVE_MAX_STEERING_RPM,
                                                   DRIVE_MAX_STEERING_RPM);
    g_continuous_forward_active = 1U;
    g_state = DRIVE_STATE_MOVING_TO_TARGET;

    if (drive_set_wheel_speeds(g_continuous_forward_rpm -
                               g_continuous_forward_steer_rpm,
                               g_continuous_forward_rpm +
                               g_continuous_forward_steer_rpm) != HAL_OK) {
        drive_command_stop();
        g_continuous_forward_active = 0U;
        g_state = DRIVE_STATE_ERROR;
        return HAL_ERROR;
    }
    return HAL_OK;
}

HAL_StatusTypeDef Drive_ForwardContinuous(float rpm)
{
    return drive_start_continuous_forward(rpm, 0.0f);
}

HAL_StatusTypeDef Drive_ForwardSteer(float forward_rpm, float steer_rpm)
{
    if ((drive_value_is_valid(forward_rpm) == 0U) ||
        (drive_value_is_valid(steer_rpm) == 0U)) {
        return HAL_ERROR;
    }

    if (g_continuous_forward_active != 0U) {
        /* 已在视觉伺服中：只更新速度与纠偏量，状态机保持不变。 */
        g_continuous_forward_rpm = drive_clampf(forward_rpm,
                                                 DRIVE_MIN_FORWARD_RPM,
                                                 DRIVE_MAX_FORWARD_RPM);
        g_continuous_forward_steer_rpm = drive_clampf(steer_rpm,
                                                       -DRIVE_MAX_STEERING_RPM,
                                                       DRIVE_MAX_STEERING_RPM);
        return HAL_OK;
    }

    return drive_start_continuous_forward(forward_rpm, steer_rpm);
}

void Drive_SetForwardSpeed(float rpm)
{
    g_forward_speed_override_rpm = drive_clampf(rpm,
                                                 0.0f,
                                                 DRIVE_MAX_FORWARD_RPM);
}

void Drive_Stop(void)
{
    if (g_initialized != 0U) {
        if ((g_state == DRIVE_STATE_ERROR) ||
            (g_drive_fault_flags != DRIVE_FAULT_NONE)) {
            /* 故障/异常停车：立即发送 0 速度帧。 */
            drive_command_stop();
        } else {
            /* 正常停车：按减速度斜坡平滑降到 0 后再结束。 */
            drive_smooth_stop_to_zero();
        }
    }
    g_drive_fault_flags = DRIVE_FAULT_NONE;
    g_target_active = 0U;
    g_continuous_turn_active = 0U;
    g_continuous_forward_active = 0U;
    g_line_stage = DRIVE_LINE_STAGE_NONE;
    g_angle_stage = DRIVE_ANGLE_STAGE_NONE;
    g_line_y_pending = 0U;
    g_movement_direction_override = 0;
    g_pid_heading_integral_rpm = 0.0f;
    g_turn_d_ready = 0U;
    g_turn_last_error_deg = 0.0f;
    g_state = DRIVE_STATE_IDLE;
    g_motor_settle_start_tick = HAL_GetTick();
}

void Drive_SetPose(float x_mm, float y_mm, float heading_deg)
{
    float raw_heading_deg;

    if ((drive_value_is_valid(x_mm) == 0U) ||
        (drive_value_is_valid(y_mm) == 0U) ||
        (drive_value_is_valid(heading_deg) == 0U)) {
        return;
    }

    if (g_initialized != 0U) drive_command_stop();
    g_drive_fault_flags = DRIVE_FAULT_NONE;
    g_target_active = 0U;
    g_continuous_turn_active = 0U;
    g_continuous_forward_active = 0U;
    g_line_stage = DRIVE_LINE_STAGE_NONE;
    g_angle_stage = DRIVE_ANGLE_STAGE_NONE;
    g_line_y_pending = 0U;
    g_movement_direction_override = 0;
    g_state = DRIVE_STATE_IDLE;
    g_motor_settle_start_tick = HAL_GetTick();

    g_pose.x_mm = x_mm;
    g_pose.y_mm = y_mm;
    g_pose.heading_deg = drive_normalize_heading(heading_deg);
    g_encoder_ready = 0U;
    g_last_odometry_heading_deg = g_pose.heading_deg;

    if (CYZ_HasTelemetry() != 0U) {
        raw_heading_deg = DRIVE_IMU_TO_FIELD_SIGN * CYZ_GetAngleDeg();
        g_imu_heading_offset_deg = drive_normalize_heading(
            g_pose.heading_deg - raw_heading_deg);
        g_imu_reference_pending = 0U;
    } else {
        g_pending_reference_heading_deg = g_pose.heading_deg;
        g_imu_reference_pending = 1U;
    }
}

Drive_Pose Drive_GetPose(void)
{
    Drive_Pose pose;
    uint32_t primask;

    primask = __get_PRIMASK();
    __disable_irq();
    pose = g_pose;
    if (primask == 0U) __enable_irq();
    return pose;
}

/* 运行时设置 PID 参数（串口1下发调用）。Kp<=0 忽略，Kd 允许为 0。 */
void Drive_SetPidGains(float heading_kp, float heading_kd, float distance_kp)
{
    if (heading_kp > 0.0f) {
        g_pid_heading_kp = heading_kp;
    }
    if (heading_kd >= 0.0f) {
        g_pid_heading_kd = heading_kd;
    }
    if (distance_kp > 0.0f) {
        g_pid_distance_kp = distance_kp;
    }
    /* 参数变化后清空积分，避免旧参数积累的 I 项残留。 */
    g_pid_heading_integral_rpm = 0.0f;
}

void Drive_SetHeadingKi(float heading_ki)
{
    if (heading_ki >= 0.0f) {
        g_pid_heading_ki = heading_ki;
        g_pid_heading_integral_rpm = 0.0f;
    }
}

float Drive_GetHeadingKi(void)
{
    return g_pid_heading_ki;
}

float Drive_GetHeadingErrorDeg(void)
{
    return g_dbg_heading_error_deg;
}

float Drive_GetDistanceErrorMm(void)
{
    return g_dbg_distance_mm;
}

/*
 * 陀螺仪原始角速度换算到场地坐标系（与航向使用同一符号），
 * 供视觉纠偏的航向角速度阻尼 D 项使用。IMU 无效时返回 0。
 */
float Drive_GetYawRateDps(void)
{
    if (g_imu_valid == 0U) {
        return 0.0f;
    }
    return DRIVE_IMU_TO_FIELD_SIGN * CYZ_GetGyroDps();
}

float Drive_GetHeadingKp(void)
{
    return g_pid_heading_kp;
}

float Drive_GetHeadingKd(void)
{
    return g_pid_heading_kd;
}

float Drive_GetDistanceKp(void)
{
    return g_pid_distance_kp;
}

/* 航向保持：用航向 PID 原地修正，把车头保持在目标航向。 */
void Drive_HoldHeading(float target_heading_deg)
{
    float heading_error;
    float turn_rpm;

    if (g_initialized == 0U) {
        return;
    }

    heading_error = drive_normalize_heading(
        target_heading_deg - g_pose.heading_deg);

    if (drive_absf(heading_error) < DRIVE_FINAL_HEADING_TOLERANCE_DEG) {
        drive_command_stop();
        return;
    }

    turn_rpm = drive_turn_command(heading_error);
    turn_rpm = drive_limit_absf(
        turn_rpm,
        drive_turn_brake_limit_rpm(heading_error,
                                   DRIVE_FINAL_HEADING_TOLERANCE_DEG));
    /* 基准前进速度 0：左轮后退、右轮前进，纯原地转向 */
    (void)drive_set_wheel_speeds(DRIVE_HOLD_BASE_RPM - turn_rpm,
                                 DRIVE_HOLD_BASE_RPM + turn_rpm);
}

uint8_t Drive_HasValidPose(void)
{
    return (uint8_t)((g_encoder_ready != 0U) && (g_imu_valid != 0U));
}

uint8_t Drive_IsBusy(void)
{
    return (uint8_t)((g_state == DRIVE_STATE_WAITING_FEEDBACK) ||
                     (g_state == DRIVE_STATE_ALIGNING_TO_PATH) ||
                     (g_state == DRIVE_STATE_MOVING_TO_TARGET) ||
                     (g_state == DRIVE_STATE_ALIGNING_FINAL_HEADING) ||
                     (g_state == DRIVE_STATE_SETTLING_AT_TARGET) ||
                     (g_state == DRIVE_STATE_VERIFYING_ARRIVAL));
}

Drive_State Drive_GetState(void)
{
    return g_state;
}

void Drive_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    Drive_MotorReceiver *receiver;

    if (huart == &huart4) {
        receiver = &g_left_receiver;
    } else if (huart == &huart5) {
        receiver = &g_right_receiver;
    } else {
        return;
    }

    drive_parse_motor_byte(receiver, receiver->rx_byte);
    (void)HAL_UART_Receive_IT(receiver->uart,
                             (uint8_t *)&receiver->rx_byte,
                             1U);
}

void Drive_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    Drive_MotorReceiver *receiver;

    if (huart == &huart4) {
        receiver = &g_left_receiver;
    } else if (huart == &huart5) {
        receiver = &g_right_receiver;
    } else {
        return;
    }

    receiver->frame_length = 0U;
    receiver->expected_length = 0U;
    (void)HAL_UART_AbortReceive(huart);
    (void)HAL_UART_Receive_IT(receiver->uart,
                             (uint8_t *)&receiver->rx_byte,
                             1U);
}
