#ifndef APP_CAM_H
#define APP_CAM_H

#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 最新一帧最多保存 200 个整数：num, t1,x1,y1,d1, ... */
#define CAM_MAX_DATA_VALUES             (200U)
/* 目标帧每个目标占 4 个字段：类型、x、y、测距(mm)。 */
#define CAM_VALUES_PER_TARGET           (4U)
/* 旧版场地列表帧（已不使用）每个目标占 3 个字段：类型、x、y。 */
#define CAM_FIELD_VALUES_PER_TARGET     (3U)
#define CAM_MAX_TARGET_COUNT            ((CAM_MAX_DATA_VALUES - 1U) / \
                                         CAM_VALUES_PER_TARGET)

typedef struct {
    int32_t type;
    int32_t x;
    int32_t y;
    int32_t distance_mm;   /* 摄像头标定的测距距离，0 表示未知 */
    uint32_t frame_sequence;
} CAM_Target;

typedef enum {
    CAM_RECEIVE_TARGET_LIST = 0,
    CAM_RECEIVE_COLOR_TARGET,
    CAM_RECEIVE_FIELD_LIST
} CAM_ReceiveMode;

#define CAM_COLOR_NONE                  (0U)
#define CAM_COLOR_RED                   (1U)
#define CAM_COLOR_BLUE                  (2U)
/* 场地模式左右投放区（被黑线分开）：11=左侧区域1，12=右侧区域2。 */
#define CAM_COLOR_ZONE1                 (11U)
#define CAM_COLOR_ZONE2                 (12U)
/* 旧版场地帧 (2,x,y,0)：t=2 表示黑色中线（与旧 CAM_COLOR_BLUE 数值相同）。 */
#define CAM_COLOR_BLACK_LEGACY          (2U)
#define CAM_MODE_FLAG_TARGET            (0U)
#define CAM_MODE_FLAG_FIELD             (1U)
#define CAM_MODE_FLAG_FIELD_LIST        (2U)
#define CAM_MAX_FIELD_TARGET_COUNT      (2U)

typedef struct {
    uint8_t color;
    int32_t x;
    int32_t y;
    /* 旧协议为标定距离；场地模式当前复用为黑色中线中心 x 像素(0=未知)。 */
    int32_t line_mm;
    uint32_t frame_sequence;
} CAM_ColorTarget;

/*
 * 最新一帧数据。CAM_DataCount 表示有效元素数量；
 * CAM_FrameSequence 每成功接收并解析一帧后加 1。
 */
extern volatile int32_t CAM_Data[CAM_MAX_DATA_VALUES];
extern volatile uint16_t CAM_DataCount;
extern volatile uint32_t CAM_FrameSequence;
extern volatile uint32_t CAM_InvalidFrameCount;
extern volatile uint32_t CAM_RxErrorCount;
/* 0：WULIAO 目标判别；1：CHANGDI 场地判别。 */
extern volatile uint8_t CAM_ModeFlag;

/** 启动 USART3(PB10/PB11) 的 DMA+空闲中断接收。 */
HAL_StatusTypeDef CAM_Init(void);

/** 从最新一帧中寻找指定类型的第一个目标。 */
uint8_t CAM_FindTarget(uint8_t target_type, CAM_Target *target);

/**
 * 复制最新一帧的全部目标，返回实际复制数量。
 * 目标模式使用绿/橙/黑/蓝类型；场地模式使用投放区(红 11/12、旧 1/2)类型。
 * capacity 最大可传 CAM_MAX_TARGET_COUNT，场地模式实际最多返回 2 个。
 */
uint8_t CAM_GetTargets(CAM_Target *targets, uint8_t capacity);

/** 切换接收格式并丢弃上一模式的旧帧和未完成帧。 */
void CAM_SetReceiveMode(CAM_ReceiveMode mode);

/** 读取旧版颜色模式最新帧；(0) 也属于有效帧并返回 CAM_COLOR_NONE。 */
uint8_t CAM_GetColorTarget(CAM_ColorTarget *target);

/**
 * 读取场地模式最新帧里的投放区目标（t=11 / t=12，一帧可能同时有两块），
 * 返回实际填充的目标个数；空帧 (0) 或不是场地区域帧时返回 0。
 * capacity 传 CAM_MAX_FIELD_TARGET_COUNT 即可。
 */
uint8_t CAM_GetColorTargets(CAM_ColorTarget *targets, uint8_t capacity);

/** 通过 USART3 向摄像头发送一段原始 ASCII 命令，不自动添加换行。 */
HAL_StatusTypeDef CAM_SendCommand(const char *command);
/** 清空最新视觉帧、解析中的半帧和帧序号，用于预检/复检前丢弃旧串口数据。 */
void CAM_ClearFrames(void);

/** 转发 HAL_UARTEx_RxEventCallback，用于处理 DMA 已接收的数据。 */
void CAM_UART_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size);

/** 转发 HAL_UART_ErrorCallback，用于串口错误后恢复接收。 */
void CAM_UART_ErrorCallback(UART_HandleTypeDef *huart);

#ifdef __cplusplus
}
#endif

#endif
