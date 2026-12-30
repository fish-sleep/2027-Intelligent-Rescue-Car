#ifndef FUNCTION_MENU_H
#define FUNCTION_MENU_H

#include "main.h"

/*
 * ===== 夹爪四个姿态（2 号舵机 PE13，单舵机经连杆同步两片爪） =====
 *   合爪：夹紧/搬运/撞开前（当前 50°）
 *   抓绿：抓取绿色物料时的开爪姿态（当前 40°）
 *   抓橙：抓取橙色物料（伤员）时的开爪姿态（当前 35°）
 *   大开：复检失败以及投放释放时的全开姿态（当前 25°）
 * 角度按夹爪实测修改；黑色物料目前沿用抓绿姿态。
 */
#define MEMU_CLAW_CLOSE_DEG                (50.0f)
#define MEMU_CLAW_OPEN_GREEN_DEG           (40.0f)
#define MEMU_CLAW_OPEN_ORANGE_DEG          (35.0f)
#define MEMU_CLAW_OPEN_BIG_DEG             (25.0f)

#ifdef __cplusplus
extern "C" {
#endif

/** 任务轮次标志：0 为首轮绿色目标，首次投放动作完成后置 1。 */
extern volatile uint8_t START_FLAG;

/** 供 USART1 调试/上位机读取的救援状态快照。 */
typedef struct {
    uint8_t rescue_state;
    uint8_t drive_state;
    uint8_t pose_valid;

    float x_mm;
    float y_mm;
    float heading_deg;
    float yaw_rate_dps;

    uint8_t target_found;
    int32_t target_type;
    int32_t target_x;
    int32_t target_y;
    int32_t target_distance_mm;

    uint8_t black_found;
    uint8_t black_fresh;
    int32_t black_x_raw;
    float black_x_filtered;
    int32_t black_y;

    int32_t y_raw;
    float y_lowpass;
    float y_output;
    uint8_t y_confirm;

    uint8_t zone_found;
    int32_t zone_x;
    int32_t zone_y;

    uint8_t odom_active;
    float steer_rpm;
    float forward_rpm;
    int16_t left_rpm;
    int16_t right_rpm;

    uint8_t align_phase;
    float align_shift_mm;

    int32_t capture_type;
    uint8_t captured_casualty;
    uint8_t start_flag;
    uint8_t delivered_count;

    uint32_t camera_frame_sequence;
    uint8_t camera_mode;
    uint8_t drive_fault_flags;
} Menu_Telemetry;

/** 读取当前救援/视觉/里程计状态，供 USART1 上发。 */
void MEMU_GetTelemetry(Menu_Telemetry *out);

/** 初始化时调用一次：发送 WULIAO，并进入等待到达中心状态。
 * 成功后由 main.c 下发前往中心的运动命令；发送失败返回 HAL_ERROR。
 */
HAL_StatusTypeDef MEMU_Init(void);

/**
 * 主循环持续调用：第 1 轮只抓一个绿色目标，第 2 轮只抓橙色，
 * 第 3 轮起允许绿色/橙色/黑色（蓝色仍不作为抓取目标）。
 * 合爪前低头识别目标，确认后合爪；复检通过后发送 CHANGDI，
 * 完成场地定位并返回搜索。
 */
void MEMU_Run(void);

#ifdef __cplusplus
}
#endif

#endif
