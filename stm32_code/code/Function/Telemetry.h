#ifndef FUNCTION_TELEMETRY_H
#define FUNCTION_TELEMETRY_H

#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 初始化遥测发送状态；USART1 需已在 main.c 中初始化。 */
void Telemetry_Init(void);

/**
 * 主循环调用；内部每 50ms 通过 USART1 发送一帧 CSV 遥测。
 * 发送忙时丢弃当前帧，不阻塞控制循环。
 */
void Telemetry_Task(void);

#ifdef __cplusplus
}
#endif

#endif
