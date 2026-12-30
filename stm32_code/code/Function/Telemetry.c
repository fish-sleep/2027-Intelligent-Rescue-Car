#include "Telemetry.h"

#include "Menu.h"
#include "usart.h"

#define TELEMETRY_TX_BUF_SIZE       (640U)
#define TELEMETRY_UPLOAD_PERIOD_MS  (50U)

static char g_telemetry_tx_buf[TELEMETRY_TX_BUF_SIZE];
static uint32_t g_telemetry_last_upload_tick;
static uint32_t g_telemetry_sequence;

/* 把一个 float 以 "xx.xx" 追加到缓冲区，返回新位置。 */
static uint16_t Telemetry_AppendFloat(char *buf, uint16_t pos, float value)
{
    int32_t scaled;
    uint32_t ip;
    uint32_t fp;
    char digits[12];
    uint8_t n = 0U;
    uint8_t i;

    if (value < 0.0f) {
        buf[pos++] = '-';
        value = -value;
    }
    if (value > 99999.0f) {
        value = 99999.0f;
    }

    scaled = (int32_t)(value * 100.0f + 0.5f);
    ip = (uint32_t)(scaled / 100);
    fp = (uint32_t)(scaled % 100U);

    if (ip == 0U) {
        buf[pos++] = '0';
    } else {
        while (ip > 0U) {
            digits[n++] = (char)('0' + (ip % 10U));
            ip /= 10U;
        }
        for (i = n; i > 0U; i--) {
            buf[pos++] = digits[i - 1U];
        }
    }

    buf[pos++] = '.';
    buf[pos++] = (char)('0' + (fp / 10U));
    buf[pos++] = (char)('0' + (fp % 10U));
    return pos;
}

/* 把一个有符号整数追加到缓冲区，返回新位置。 */
static uint16_t Telemetry_AppendInt(char *buf, uint16_t pos, int32_t value)
{
    char digits[12];
    uint8_t n = 0U;
    uint32_t magnitude;

    if (value < 0) {
        buf[pos++] = '-';
        magnitude = (uint32_t)(-value);
    } else {
        magnitude = (uint32_t)value;
    }

    if (magnitude == 0U) {
        buf[pos++] = '0';
        return pos;
    }
    while (magnitude > 0U) {
        digits[n++] = (char)('0' + (magnitude % 10U));
        magnitude /= 10U;
    }
    while (n > 0U) {
        n--;
        buf[pos++] = digits[n];
    }
    return pos;
}

static void Telemetry_Upload(void)
{
    Menu_Telemetry t;
    char *buf;
    uint16_t len;
    uint32_t tick;
    uint32_t seq;

    if (huart1.gState != HAL_UART_STATE_READY) {
        return;
    }

    MEMU_GetTelemetry(&t);
    tick = HAL_GetTick();
    seq = g_telemetry_sequence;
    buf = g_telemetry_tx_buf;
    len = 0U;

    buf[len++] = '$';
    buf[len++] = 'T';

#define TELEM_INT(v) do { \
        buf[len++] = ','; \
        len = Telemetry_AppendInt(buf, len, (int32_t)(v)); \
    } while (0)
#define TELEM_FLOAT(v) do { \
        buf[len++] = ','; \
        len = Telemetry_AppendFloat(buf, len, (float)(v)); \
    } while (0)

    TELEM_INT(seq);
    TELEM_INT(tick);
    TELEM_INT(t.rescue_state);
    TELEM_INT(t.drive_state);
    TELEM_INT(t.pose_valid);
    TELEM_FLOAT(t.x_mm);
    TELEM_FLOAT(t.y_mm);
    TELEM_FLOAT(t.heading_deg);
    TELEM_FLOAT(t.yaw_rate_dps);
    TELEM_INT(t.target_found);
    TELEM_INT(t.target_type);
    TELEM_INT(t.target_x);
    TELEM_INT(t.target_y);
    TELEM_INT(t.target_distance_mm);
    TELEM_INT(t.black_found);
    TELEM_INT(t.black_fresh);
    TELEM_INT(t.black_x_raw);
    TELEM_FLOAT(t.black_x_filtered);
    TELEM_INT(t.black_y);
    TELEM_INT(t.y_raw);
    TELEM_FLOAT(t.y_lowpass);
    TELEM_FLOAT(t.y_output);
    TELEM_INT(t.y_confirm);
    TELEM_INT(t.zone_found);
    TELEM_INT(t.zone_x);
    TELEM_INT(t.zone_y);
    TELEM_INT(t.odom_active);
    TELEM_FLOAT(t.steer_rpm);
    TELEM_FLOAT(t.forward_rpm);
    TELEM_INT(t.left_rpm);
    TELEM_INT(t.right_rpm);
    TELEM_INT(t.align_phase);
    TELEM_FLOAT(t.align_shift_mm);
    TELEM_INT(t.capture_type);
    TELEM_INT(t.captured_casualty);
    TELEM_INT(t.start_flag);
    TELEM_INT(t.delivered_count);
    TELEM_INT(t.camera_frame_sequence);
    TELEM_INT(t.camera_mode);
    TELEM_INT(t.drive_fault_flags);

#undef TELEM_INT
#undef TELEM_FLOAT

    buf[len++] = '\r';
    buf[len++] = '\n';

    if (HAL_UART_Transmit_IT(&huart1, (uint8_t *)buf, len) == HAL_OK) {
        g_telemetry_sequence++;
    }
}

void Telemetry_Init(void)
{
    static const char boot_banner[] = "$TBOOT\r\n";

    g_telemetry_last_upload_tick = HAL_GetTick();
    g_telemetry_sequence = 0U;

    /*
     * 上电一次性发送的串口自检标记，用来区分：
     *   - 完全看不到 $TBOOT：STM32/USART1/PA9 或烧录/工程配置问题；
     *   - 能看到 $TBOOT 但看不到 $T,...：后续遥测任务或发送状态问题。
     * 正式使用时可删除。
     */
    (void)HAL_UART_Transmit(&huart1,
                            (uint8_t *)boot_banner,
                            (uint16_t)(sizeof(boot_banner) - 1U),
                            100U);
}

void Telemetry_Task(void)
{
    uint32_t now;

    now = HAL_GetTick();
    if ((uint32_t)(now - g_telemetry_last_upload_tick) <
        TELEMETRY_UPLOAD_PERIOD_MS) {
        return;
    }
    g_telemetry_last_upload_tick = now;
    Telemetry_Upload();
}
