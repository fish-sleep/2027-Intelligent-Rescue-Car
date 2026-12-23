#ifndef FUNCTION_MENU_H
#define FUNCTION_MENU_H

#include "main.h"

/*
 * ===== 夹爪四个姿态（2 号舵机 PE13，单舵机经连杆同步两片爪） =====
 *   合爪：夹紧/搬运/撞开前（当前 50°）
 *   抓绿：抓取绿色物料时的开爪姿态（当前 40°）
 *   抓橙：抓取橙色物料（伤员）时的开爪姿态（当前 35°）
 *   大开：预检/复检失败以及投放释放时的全开姿态（当前 25°）
 * 角度按夹爪实测修改；黑色物料目前沿用抓绿姿态。
 */
#define MEMU_CLAW_CLOSE_DEG                (50.0f)
#define MEMU_CLAW_OPEN_GREEN_DEG           (40.0f)
#define MEMU_CLAW_OPEN_ORANGE_DEG          (35.0f)
#define MEMU_CLAW_OPEN_BIG_DEG             (25.0f)

/*
 * 场地视觉引导调试模式：
 *   1 = 上电后不做中心导航、搜索、抓取，直接切 CHANGDI 场地模式接收摄像头
 *       场地帧，用黑色中线做视觉纠偏前往投放区，到达后停车（RESCUE_STOPPED）；
 *   0 = 正常流程：先导航到场地中心，之后复检确认物料后直接视觉引导去投放区。
 */
#define MEMU_FIELD_DEBUG_ENABLE            (1U)

#ifdef __cplusplus
extern "C" {
#endif

/** 任务轮次标志：0 为首轮绿色目标，首次最终 250 mm 动作到达后置 1。 */
extern volatile uint8_t START_FLAG;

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
