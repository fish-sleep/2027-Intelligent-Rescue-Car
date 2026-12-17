#ifndef FUNCTION_MENU_H
#define FUNCTION_MENU_H

#include "main.h"

/*
 * ===== 夹爪四个姿态（2 号舵机 PE13，单舵机经连杆同步两片爪） =====
 *   合爪：夹紧/搬运/撞开前（沿用原机械框闭合角度 50°）
 *   抓绿：抓取绿色物料时的开爪姿态
 *   抓橙：抓取橙色物料（伤员）时的开爪姿态
 *   大开：预检/复检失败以及投放释放时的全开姿态
 * 绿/橙两个抓取姿态先沿用原机械框张开角度(0°)，现场按夹爪实测角度修改。
 * main.c 的舵机调试模式也会直接引用这四个宏。
 */
#define MEMU_CLAW_CLOSE_DEG                (50.0f)
#define MEMU_CLAW_OPEN_GREEN_DEG           (40.0f)
#define MEMU_CLAW_OPEN_ORANGE_DEG          (35.0f)
#define MEMU_CLAW_OPEN_BIG_DEG             (25.0f)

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
 * 主循环持续调用：首轮夹取绿色目标；后续轮次允许仅橙色或仅绿色
 * （蓝色/黑色物料暂不作为抓取目标）。合爪前低头识别目标，确认后合爪；
 * 复检通过后发送 CHANGDI，完成场地定位并返回搜索。
 */
void MEMU_Run(void);

#ifdef __cplusplus
}
#endif

#endif
