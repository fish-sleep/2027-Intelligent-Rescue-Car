#ifndef FUNCTION_MENU_H
#define FUNCTION_MENU_H

#include "main.h"

/* 到达中心后的机械框角度（闭合 50°）。 */
#define MEMU_START_CENTER_FRAME_DEG        (50.0f)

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
 * 主循环持续调用：首轮框取绿色目标；后续轮次允许仅橙色、
 * 仅绿色、仅黑色或绿色+黑色。确认后发送 CHANGDI，完成场地定位并返回搜索。
 */
void MEMU_Run(void);

#ifdef __cplusplus
}
#endif

#endif
