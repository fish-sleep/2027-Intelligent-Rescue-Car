#include "CAM.h"

#include "usart.h"

#include <string.h>

#define CAM_DMA_RX_BUFFER_SIZE          (128U)
#define CAM_TX_TIMEOUT_MS               (100U)
#define CAM_INT32_MAX_MAGNITUDE         (2147483647ULL)
#define CAM_INT32_MIN_MAGNITUDE         (2147483648ULL)

volatile int32_t CAM_Data[CAM_MAX_DATA_VALUES];
volatile uint16_t CAM_DataCount;
volatile uint32_t CAM_FrameSequence;
volatile uint32_t CAM_InvalidFrameCount;
volatile uint32_t CAM_RxErrorCount;
volatile uint8_t CAM_ModeFlag;

static uint8_t g_dma_rx_buffer[CAM_DMA_RX_BUFFER_SIZE];
static int32_t g_parsing_values[CAM_MAX_DATA_VALUES];
static uint16_t g_parsing_count;
static uint64_t g_number_magnitude;
static uint8_t g_collecting_frame;
static uint8_t g_number_has_digit;
static uint8_t g_number_negative;
static uint8_t g_frame_error;

static void cam_reset_number(void)
{
    g_number_magnitude = 0ULL;
    g_number_has_digit = 0U;
    g_number_negative = 0U;
}

static void cam_start_new_frame(void)
{
    g_collecting_frame = 1U;
    g_parsing_count = 0U;
    g_frame_error = 0U;
    cam_reset_number();
}

static void cam_discard_partial_frame(void)
{
    g_collecting_frame = 0U;
    g_parsing_count = 0U;
    g_frame_error = 0U;
    cam_reset_number();
}

static uint8_t cam_finish_number(void)
{
    uint64_t maximum_magnitude;
    int64_t signed_value;

    if ((g_number_has_digit == 0U) ||
        (g_parsing_count >= CAM_MAX_DATA_VALUES)) {
        g_frame_error = 1U;
        return 0U;
    }

    maximum_magnitude = (g_number_negative != 0U) ?
                        CAM_INT32_MIN_MAGNITUDE : CAM_INT32_MAX_MAGNITUDE;
    if (g_number_magnitude > maximum_magnitude) {
        g_frame_error = 1U;
        return 0U;
    }

    signed_value = (g_number_negative != 0U) ?
                   -(int64_t)g_number_magnitude :
                   (int64_t)g_number_magnitude;
    g_parsing_values[g_parsing_count++] = (int32_t)signed_value;
    cam_reset_number();
    return 1U;
}

static uint8_t cam_frame_is_valid(void)
{
    int32_t target_count;
    uint32_t expected_value_count;
    uint16_t index;

    if ((g_frame_error != 0U) || (g_parsing_count == 0U)) return 0U;

    if (CAM_ModeFlag == CAM_MODE_FLAG_FIELD) {
        if (g_parsing_count == 1U) {
            return (uint8_t)(g_parsing_values[0] ==
                             (int32_t)CAM_COLOR_NONE);
        }
        /*
         * 场地模式两种帧：
         *   旧 4 字段 (t,x,y,line)，t=1 红垫 / 2 黑线；
         *   新 8 字段 (11,xL,yL,0,12,xR,yR,0)，左右投放区同帧。
         */
        if ((g_parsing_count != 4U) && (g_parsing_count != 8U)) return 0U;
        for (index = 0U; index < g_parsing_count; index += 4U) {
            switch (g_parsing_values[index]) {
                case (int32_t)CAM_COLOR_RED:
                case (int32_t)CAM_COLOR_BLUE:
                case (int32_t)CAM_COLOR_ZONE1:
                case (int32_t)CAM_COLOR_ZONE2:
                    break;
                default:
                    return 0U;
            }
            if ((g_parsing_values[index + 1U] < 0) ||
                (g_parsing_values[index + 2U] < 0) ||
                (g_parsing_values[index + 3U] < 0)) {
                return 0U;
            }
        }
        return 1U;
    }

    if (CAM_ModeFlag == CAM_MODE_FLAG_FIELD_LIST) {
        target_count = g_parsing_values[0];
        if ((target_count < 0) ||
            ((uint32_t)target_count > CAM_MAX_FIELD_TARGET_COUNT)) {
            return 0U;
        }

        expected_value_count = 1U +
                               (uint32_t)target_count *
                               CAM_FIELD_VALUES_PER_TARGET;
        if ((uint32_t)g_parsing_count != expected_value_count) return 0U;

        /* 场地列表帧：1 为红色投放区，2 为黑色分界线，坐标在 640×480 内。 */
        for (index = 1U; index < g_parsing_count;
             index += CAM_FIELD_VALUES_PER_TARGET) {
            if ((g_parsing_values[index] < 1) ||
                (g_parsing_values[index] > 2) ||
                (g_parsing_values[index + 1U] < 0) ||
                (g_parsing_values[index + 1U] > 640) ||
                (g_parsing_values[index + 2U] < 0) ||
                (g_parsing_values[index + 2U] > 480)) {
                return 0U;
            }
        }
        return 1U;
    }

    target_count = g_parsing_values[0];
    if ((target_count < 0) ||
        ((uint32_t)target_count > CAM_MAX_TARGET_COUNT)) {
        return 0U;
    }

    expected_value_count = 1U +
                           (uint32_t)target_count * CAM_VALUES_PER_TARGET;
    if ((uint32_t)g_parsing_count != expected_value_count) return 0U;

    /* 每个目标：类型只能 1：绿、2：橙、3：黑、4：蓝；x、y、测距均不能为负。 */
    for (index = 1U; index < g_parsing_count; index += CAM_VALUES_PER_TARGET) {
        if ((g_parsing_values[index] < 1) ||
            (g_parsing_values[index] > 4) ||
            (g_parsing_values[index + 1U] < 0) ||
            (g_parsing_values[index + 2U] < 0) ||
            (g_parsing_values[index + 3U] < 0)) {
            return 0U;
        }
    }
    return 1U;
}

static void cam_publish_frame(void)
{
    uint16_t index;

    for (index = 0U; index < g_parsing_count; index++) {
        CAM_Data[index] = g_parsing_values[index];
    }
    for (; index < CAM_MAX_DATA_VALUES; index++) {
        CAM_Data[index] = 0;
    }

    /* 最后更新数量和序号，主循环不会把半次复制误认为新帧。 */
    CAM_DataCount = g_parsing_count;
    CAM_FrameSequence++;
}

static void cam_parse_byte(uint8_t byte)
{
    uint8_t digit;
    uint64_t maximum_magnitude;

    if (byte == (uint8_t)'(') {
        cam_start_new_frame();
        return;
    }
    if (g_collecting_frame == 0U) return;

    if ((byte >= (uint8_t)'0') && (byte <= (uint8_t)'9')) {
        digit = (uint8_t)(byte - (uint8_t)'0');
        maximum_magnitude = (g_number_negative != 0U) ?
                            CAM_INT32_MIN_MAGNITUDE : CAM_INT32_MAX_MAGNITUDE;
        if (g_number_magnitude > ((maximum_magnitude - digit) / 10ULL)) {
            g_frame_error = 1U;
            return;
        }
        g_number_magnitude = g_number_magnitude * 10ULL + digit;
        g_number_has_digit = 1U;
        return;
    }

    if ((byte == (uint8_t)'-') &&
        (g_number_has_digit == 0U) &&
        (g_number_negative == 0U)) {
        g_number_negative = 1U;
        return;
    }

    if (byte == (uint8_t)',') {
        (void)cam_finish_number();
        return;
    }

    if (byte == (uint8_t)')') {
        (void)cam_finish_number();
        if (cam_frame_is_valid() != 0U) {
            cam_publish_frame();
        } else {
            CAM_InvalidFrameCount++;
        }
        cam_discard_partial_frame();
        return;
    }

    g_frame_error = 1U;
}

static HAL_StatusTypeDef cam_start_dma_receive(void)
{
    HAL_StatusTypeDef status;

    if (huart3.hdmarx == NULL) return HAL_ERROR;

    status = HAL_UARTEx_ReceiveToIdle_DMA(&huart3,
                                          g_dma_rx_buffer,
                                          CAM_DMA_RX_BUFFER_SIZE);
    if ((status == HAL_OK) && (huart3.hdmarx != NULL)) {
        /* 空闲事件或缓冲区满时处理即可，不需要半传输中断。 */
        __HAL_DMA_DISABLE_IT(huart3.hdmarx, DMA_IT_HT);
    }
    return status;
}

HAL_StatusTypeDef CAM_Init(void)
{
    memset((void *)CAM_Data, 0, sizeof(CAM_Data));
    memset(g_parsing_values, 0, sizeof(g_parsing_values));
    CAM_DataCount = 0U;
    CAM_FrameSequence = 0U;
    CAM_InvalidFrameCount = 0U;
    CAM_RxErrorCount = 0U;
    CAM_ModeFlag = CAM_MODE_FLAG_TARGET;
    cam_discard_partial_frame();
    return cam_start_dma_receive();
}

HAL_StatusTypeDef CAM_SendCommand(const char *command)
{
    size_t length;

    if (command == NULL) return HAL_ERROR;

    length = strlen(command);
    if ((length == 0U) || (length > UINT16_MAX)) return HAL_ERROR;
    return HAL_UART_Transmit(&huart3,
                             (uint8_t *)command,
                             (uint16_t)length,
                             CAM_TX_TIMEOUT_MS);
}

uint8_t CAM_FindTarget(uint8_t target_type, CAM_Target *target)
{
    uint32_t primask;
    uint32_t frame_sequence;
    int32_t target_count;
    uint16_t value_count;
    uint16_t index;
    uint8_t found;

    if ((target == NULL) || (target_type < 1U) || (target_type > 4U)) return 0U;

    found = 0U;
    primask = __get_PRIMASK();
    __disable_irq();
    frame_sequence = CAM_FrameSequence;
    value_count = CAM_DataCount;
    if ((CAM_ModeFlag == CAM_MODE_FLAG_TARGET) &&
        (frame_sequence != 0U) && (value_count > 0U) &&
        (value_count <= CAM_MAX_DATA_VALUES)) {
        target_count = CAM_Data[0];
        if ((target_count >= 0) &&
            ((uint32_t)target_count <= CAM_MAX_TARGET_COUNT) &&
            ((uint32_t)value_count ==
             (1U + (uint32_t)target_count * CAM_VALUES_PER_TARGET))) {
            for (index = 1U; (index + 3U) < value_count;
                 index += CAM_VALUES_PER_TARGET) {
                if (CAM_Data[index] == (int32_t)target_type) {
                    target->type = CAM_Data[index];
                    target->x = CAM_Data[index + 1U];
                    target->y = CAM_Data[index + 2U];
                    target->distance_mm = CAM_Data[index + 3U];
                    target->frame_sequence = frame_sequence;
                    found = 1U;
                    break;
                }
            }
        }
    }
    if (primask == 0U) __enable_irq();
    return found;
}

uint8_t CAM_GetTargets(CAM_Target *targets, uint8_t capacity)
{
    uint32_t primask;
    uint32_t frame_sequence;
    uint32_t max_target_count;
    int32_t target_count;
    uint16_t value_count;
    uint16_t index;
    uint8_t step;
    uint8_t copied_count;

    if ((targets == NULL) || (capacity == 0U)) return 0U;
    if (capacity > CAM_MAX_TARGET_COUNT) capacity = CAM_MAX_TARGET_COUNT;

    copied_count = 0U;
    primask = __get_PRIMASK();
    __disable_irq();
    frame_sequence = CAM_FrameSequence;
    value_count = CAM_DataCount;
    /* 目标列表帧每目标 4 字段（含测距），旧场地列表帧每目标 3 字段。 */
    if (CAM_ModeFlag == CAM_MODE_FLAG_FIELD_LIST) {
        step = (uint8_t)CAM_FIELD_VALUES_PER_TARGET;
        max_target_count = CAM_MAX_FIELD_TARGET_COUNT;
    } else {
        step = (uint8_t)CAM_VALUES_PER_TARGET;
        max_target_count = CAM_MAX_TARGET_COUNT;
    }
    if (((CAM_ModeFlag == CAM_MODE_FLAG_TARGET) ||
         (CAM_ModeFlag == CAM_MODE_FLAG_FIELD_LIST)) &&
        (frame_sequence != 0U) && (value_count > 0U) &&
        (value_count <= CAM_MAX_DATA_VALUES)) {
        target_count = CAM_Data[0];
        if ((target_count >= 0) &&
            ((uint32_t)target_count <= max_target_count) &&
            ((uint32_t)value_count ==
             (1U + (uint32_t)target_count * step))) {
            for (index = 1U;
                 ((uint16_t)(index + step - 1U) < value_count) &&
                 (copied_count < capacity);
                 index = (uint16_t)(index + step)) {
                targets[copied_count].type = CAM_Data[index];
                targets[copied_count].x = CAM_Data[index + 1U];
                targets[copied_count].y = CAM_Data[index + 2U];
                targets[copied_count].distance_mm =
                    (step == (uint8_t)CAM_VALUES_PER_TARGET) ?
                    CAM_Data[index + 3U] : 0;
                targets[copied_count].frame_sequence = frame_sequence;
                copied_count++;
            }
        }
    }
    if (primask == 0U) __enable_irq();
    return copied_count;
}

void CAM_ClearFrames(void)
{
    uint32_t primask;

    primask = __get_PRIMASK();
    __disable_irq();
    memset((void *)CAM_Data, 0, sizeof(CAM_Data));
    CAM_DataCount = 0U;
    CAM_FrameSequence = 0U;
    cam_discard_partial_frame();
    if (primask == 0U) __enable_irq();
}

void CAM_SetReceiveMode(CAM_ReceiveMode mode)
{
    uint32_t primask;

    if ((mode != CAM_RECEIVE_TARGET_LIST) &&
        (mode != CAM_RECEIVE_COLOR_TARGET) &&
        (mode != CAM_RECEIVE_FIELD_LIST)) {
        return;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    if (mode == CAM_RECEIVE_COLOR_TARGET) {
        CAM_ModeFlag = CAM_MODE_FLAG_FIELD;
    } else if (mode == CAM_RECEIVE_FIELD_LIST) {
        CAM_ModeFlag = CAM_MODE_FLAG_FIELD_LIST;
    } else {
        CAM_ModeFlag = CAM_MODE_FLAG_TARGET;
    }
    CAM_DataCount = 0U;
    CAM_FrameSequence = 0U;
    cam_discard_partial_frame();
    if (primask == 0U) __enable_irq();
}

uint8_t CAM_GetColorTarget(CAM_ColorTarget *target)
{
    uint32_t primask;
    uint32_t frame_sequence;
    uint16_t value_count;
    uint8_t valid;

    if (target == NULL) return 0U;

    valid = 0U;
    primask = __get_PRIMASK();
    __disable_irq();
    frame_sequence = CAM_FrameSequence;
    value_count = CAM_DataCount;
    if ((CAM_ModeFlag == CAM_MODE_FLAG_FIELD) &&
        (frame_sequence != 0U)) {
        if ((value_count == 1U) &&
            (CAM_Data[0] == (int32_t)CAM_COLOR_NONE)) {
            target->color = CAM_COLOR_NONE;
            target->x = 0;
            target->y = 0;
            target->line_mm = 0;
            target->frame_sequence = frame_sequence;
            valid = 1U;
        } else if ((value_count == 4U) &&
                   ((CAM_Data[0] == (int32_t)CAM_COLOR_RED) ||
                    (CAM_Data[0] == (int32_t)CAM_COLOR_BLUE))) {
            target->color = (uint8_t)CAM_Data[0];
            target->x = CAM_Data[1];
            target->y = CAM_Data[2];
            target->line_mm = CAM_Data[3];
            target->frame_sequence = frame_sequence;
            valid = 1U;
        }
    }
    if (primask == 0U) __enable_irq();
    return valid;
}

uint8_t CAM_GetColorTargets(CAM_ColorTarget *targets, uint8_t capacity)
{
    uint32_t primask;
    uint32_t frame_sequence;
    uint16_t value_count;
    uint16_t offset;
    uint8_t count;
    int32_t value_t;

    if ((targets == NULL) || (capacity == 0U)) return 0U;

    count = 0U;
    primask = __get_PRIMASK();
    __disable_irq();
    frame_sequence = CAM_FrameSequence;
    value_count = CAM_DataCount;
    if ((CAM_ModeFlag == CAM_MODE_FLAG_FIELD) &&
        (frame_sequence != 0U) &&
        ((value_count == 4U) || (value_count == 8U))) {
        for (offset = 0U; offset < value_count; offset += 4U) {
            value_t = CAM_Data[offset];
            if ((value_t != (int32_t)CAM_COLOR_ZONE1) &&
                (value_t != (int32_t)CAM_COLOR_ZONE2) &&
                (value_t != (int32_t)CAM_COLOR_BLACK_LEGACY)) {
                continue;
            }
            if (count >= capacity) break;
            targets[count].color = (uint8_t)value_t;
            targets[count].x = CAM_Data[offset + 1U];
            targets[count].y = CAM_Data[offset + 2U];
            targets[count].line_mm = CAM_Data[offset + 3U];
            targets[count].frame_sequence = frame_sequence;
            count++;
        }
    }
    if (primask == 0U) __enable_irq();
    return count;
}

void CAM_UART_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
    uint16_t index;

    if (huart != &huart3) return;
    if (size > CAM_DMA_RX_BUFFER_SIZE) size = CAM_DMA_RX_BUFFER_SIZE;

    for (index = 0U; index < size; index++) {
        cam_parse_byte(g_dma_rx_buffer[index]);
    }
    (void)cam_start_dma_receive();
}

void CAM_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart != &huart3) return;

    CAM_RxErrorCount++;
    cam_discard_partial_frame();
    (void)HAL_UART_AbortReceive(huart);
    (void)cam_start_dma_receive();
}
