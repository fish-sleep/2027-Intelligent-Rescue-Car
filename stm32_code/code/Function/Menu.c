#include "Menu.h"

#include "CAM.h"
#include "Car_drive.h"
#include "servo.h"

#include <math.h>

typedef enum {
    RESCUE_WAIT_START_CENTER = 0,
    RESCUE_WAIT_START_FRAME,
    RESCUE_SEARCH,
    RESCUE_SEARCH_SPIN,           /* 找不到目标时缓慢原地转圈。 */
    RESCUE_TRACKING,
    RESCUE_WAIT_TARGET_ADJUST,
    RESCUE_BLUE_ESCAPE_FORWARD,
    RESCUE_BLUE_ESCAPE_FIRST_TURN,
    RESCUE_BLUE_ESCAPE_FIRST_BACKWARD,
    RESCUE_BLUE_ESCAPE_RETURN_TURN,
    RESCUE_BLUE_ESCAPE_FINAL_BACKWARD,
    RESCUE_WAIT_CAPTURE_FRAME_OPEN,
    RESCUE_WAIT_CAPTURE_DISTANCE,
    RESCUE_WAIT_CAPTURE_APPROACH, /* 远距离预前进到 300mm 后回 TRACKING 重新对准。 */
    RESCUE_WAIT_CAPTURE_FORWARD,
    RESCUE_WAIT_FRAME_CLOSE,      /* 闭框与镜头下降并行，等两路舵机到位。 */
    RESCUE_WAIT_CAMERA_INSPECTION,
    RESCUE_WAIT_CONFIRM_FRAME_OPEN,
    RESCUE_START_FIELD_NAVIGATION,
    RESCUE_WAIT_REJECT_FRAME_OPEN,
    RESCUE_WAIT_REJECT_BACKWARD,
    RESCUE_WAIT_REJECT_KNOCK_PREP,/* 复检失败：先闭框，等舵机到位再前撞。 */
    RESCUE_WAIT_REJECT_KNOCK,     /* 复检失败：用闭合的框往前撞把物料顶出去。 */
    RESCUE_WAIT_REJECT_FRAME_RETURN,
    RESCUE_WAIT_REJECT_BLUE_FORWARD,
    RESCUE_WAIT_REJECT_BLUE_LEFT_TURN,
    RESCUE_WAIT_MISPLACED_RESET,  /* 抓偏修正：开框+镜头复位，等舵机。 */
    RESCUE_WAIT_MISPLACED_BACKOFF,/* 抓偏修正：后退一小段后重新对准。 */
    RESCUE_WAIT_FINAL_HEADING,    /* 摆正后收尾：停车并切入视觉纠偏。 */
    RESCUE_FIELD_NAVIGATION,      /* 放置区导航：朝放置区地点 1 直行。 */
    RESCUE_FIELD_ALIGN_POSTURE,   /* 放置区摆正姿态：航向修正到 -90°。 */
    RESCUE_FIELD_APPROACH,        /* 视觉伺服接近物料区，机械框保持闭合。 */
    RESCUE_FIELD_DROP_FRAME_OPEN, /* 到位停车、开框并等待舵机到位。 */
    RESCUE_FIELD_PUSH_FORWARD,    /* 开框后前进固定距离，把物资推进去。 */
    RESCUE_FIELD_BACK_OFF,        /* 后退固定距离，离开投放点。 */
    RESCUE_FIELD_RETREAT,         /* 闭框后倒车撤退，并切回物资识别。 */
    RESCUE_WAIT_RESTART_HEADING,
    RESCUE_STOPPED,
    RESCUE_ERROR
} MEMU_RescueState;

#define MEMU_GREEN_TARGET_TYPE             (1U)
#define MEMU_ORANGE_TARGET_TYPE            (2U)
#define MEMU_BLACK_TARGET_TYPE             (3U)
#define MEMU_BLUE_TARGET_TYPE              (4U)
/* 单目标按宽窗口框取；多目标必须先通过纵向目标数量筛选。 */
#define MEMU_SINGLE_TARGET_X_MIN           (150)
#define MEMU_SINGLE_TARGET_X_MAX           (450)
#define MEMU_SINGLE_TARGET_Y_MIN           (230)
#define MEMU_SINGLE_TARGET_Y_MAX           (440)
#define MEMU_INSPECTION_X_MIN              (125)
#define MEMU_INSPECTION_X_MAX              (470)
#define MEMU_INSPECTION_Y_MIN              (130)
#define MEMU_INSPECTION_Y_MAX              (400)
/*
 * 复检的框内中心判定：物料中心落在画面中央 ±100px、纵向不高于 Y_MIN，
 * 否则算这一帧抓偏（数量/类别对得上也不算成功）。
 * 这个判据只用来看"抓得很偏"，别拿它当精定位用，所以刻意放宽了：
 *   ±100px ≈ 半个视场的 1/3，Y 上限放到 420 > 复检窗口 400 = 纵向不再额外卡。
 */
#define MEMU_INSPECTION_CENTER_X           (320)
#define MEMU_INSPECTION_CENTER_TOL_PX      (100)
#define MEMU_INSPECTION_BAND_Y_MIN         (150)
#define MEMU_INSPECTION_BAND_Y_MAX         (420)
/* 连续这么多帧"类别对得上但没在框中心"才判抓偏失败。 */
#define MEMU_INSPECTION_MISPLACED_LIMIT    (3U)
/* 第二轮可接受窗口：X 260～330（与视觉伺服第二轮窗口一致）。 */
#define MEMU_SECONDARY_X_MIN               (260)
#define MEMU_SECONDARY_X_MAX               (330)
#define MEMU_SECONDARY_Y_MIN               (260)
#define MEMU_SECONDARY_Y_MAX               (330)
#define MEMU_SECONDARY_LOCK_NONE            (0U)
#define MEMU_SECONDARY_LOCK_ORANGE          (1U)
#define MEMU_SECONDARY_LOCK_GREEN_BLACK     (2U)
#define MEMU_MULTI_TARGET_X_MIN            (240)
#define MEMU_MULTI_TARGET_X_MAX            (330)
#define MEMU_MULTI_TARGET_Y_MIN            (220)
#define MEMU_MULTI_TARGET_Y_MAX            (310)
/* 首轮可接受窗口：X 290～320（区间中心 305，与视觉伺服纠偏中心一致）。 */
#define MEMU_FIRST_GREEN_X_MIN             (290)
#define MEMU_FIRST_GREEN_X_MAX             (320)
#define MEMU_FIRST_GREEN_Y_MIN             (250)
#define MEMU_FIRST_GREEN_Y_MAX             (350)
#define MEMU_MULTI_GREEN_Y_SPREAD_MAX      (40)
#define MEMU_MULTI_TARGET_MIN_COUNT        (2U) /* 不分颜色，且带内必须有绿色 */
#define MEMU_GREEN_ALIGN_STEP_DEG          (5.0f)
#define MEMU_MULTI_ALIGN_STEP_DEG          (15.0f)
/*
 * 物料模式横向对准：把目标 X 与目标中心 305 的像素偏差换算成这一步要转的航向角：
 *   step_deg = (x - 305) / k        k = 每度多少像素(px/deg)
 *   |x-305| <= 15 (首轮窗口 290～320) -> 0°：已对准，直接进测距采样
 *   其余按比例算，再限制到 2°～20°：偏差大转得多，偏差小也至少转 2°
 * k 不写死：每实际转过一步，就用"转了多少度、下一步目标像素移了多少"反推 k，
 *   再做滑动平均更新（在线标定 P 增益）。这样不同相机/安装高度都能自动适应，
 *   不会因为固定 K 偏大而反复过冲、收不进死区。
 */
#define MEMU_TARGET_ALIGN_CENTER_X  ((MEMU_FIRST_GREEN_X_MIN + MEMU_FIRST_GREEN_X_MAX) / 2)
#define MEMU_TARGET_ALIGN_MIN_DEG          (2.0f)
#define MEMU_TARGET_ALIGN_MAX_DEG          (20.0f)
/*
 * k 的初始值(px/deg)：按 640 像素宽、约 64° 水平视场粗估为 10。
 * 初值宁可偏大(k 大 → 第一步偏小、最多多转几次)，首次转动后就被在线标定覆盖。
 */
#define MEMU_TARGET_ALIGN_INIT_PX_PER_DEG  (10.0f)
/* 在线标定时 k 的合理区间，超出说明这次测量不可信，直接丢弃。 */
#define MEMU_TARGET_ALIGN_MIN_PX_PER_DEG   (0.5f)
#define MEMU_TARGET_ALIGN_MAX_PX_PER_DEG   (80.0f)
/* 标定样本取舍：转动后目标像素位移太小(没测准)或太大(换目标/误检)都不采信。 */
#define MEMU_TARGET_ALIGN_CALIB_MIN_MOVE_PX (3.0f)
#define MEMU_TARGET_ALIGN_CALIB_MAX_MOVE_PX (200.0f)
/* 标定滑动平均系数：新样本占 1/2，收敛快又不被单帧抖动带跑。 */
#define MEMU_TARGET_ALIGN_CALIB_ALPHA      (0.5f)
/* 图像 X 增大表示目标在右侧；若摄像头画面镜像，只需改成 -1.0f。 */
#define MEMU_TARGET_TURN_SIGN              (1.0f)
/*
 * 搜索：找不到目标时不再一次转 15° 再停下判断，而是缓慢原地连续转圈。
 * 轮速 6 rpm ≈ 18°/s，转一圈约 20 s；转满 SPIN_MAX_MS 还没有目标就报错，
 * 避免一直原地转。负号表示航向角减小（与原来固定 -15° 的方向一致）。
 */
#define MEMU_SEARCH_SPIN_RPM               (-6.0f)
#define MEMU_SEARCH_SPIN_MAX_MS            (22000U)
#define MEMU_APPROACH_FAR_Y_MIN            (20)
#define MEMU_APPROACH_MIN_STEP_MM          (30.0f)
#define MEMU_CAPTURE_FORWARD_MM            (100.0f)
/*
 * 开框后的前进量改由摄像头对目标的测距决定：
 * 测距为 0（未知）时退回 MEMU_CAPTURE_FINAL_FORWARD_MM。
 * 测距超过 MEMU_CAPTURE_LONG_DISTANCE_MM 的情况已被下面的"预前进 + 近距离重新对准"处理掉，
 * 所以开框后的前进量不会超过 300mm，不再需要单独的上限截断。
 */
#define MEMU_CAPTURE_FINAL_FORWARD_MM      (150.0f)
/*
 * 远距离抓取：测出的物料距离超过 MEMU_CAPTURE_LONG_DISTANCE_MM(300mm) 时，
 * 框保持闭合先直线前进"测距 − 300mm"，一步把距离拉到 300mm 附近，
 * 然后回到 TRACKING 用近距离画面重新对准一次，再重新测距、开框抓取。
 * 近距离对准能把残余偏角造成的末端横向偏移按比例缩小。
 * 每次抓取只预前进一次，避免测距一直判远时一路往前顶。
 */
#define MEMU_CAPTURE_LONG_DISTANCE_MM      (300.0f)
/*
 * 测距采样：停车后连续取 5 帧目标测距，去掉最大值和最小值，
 * 用剩下 3 个的平均值作为前进量，避免单帧抖动。
 */
#define MEMU_CAPTURE_DISTANCE_SAMPLES      (5U)
/* 采样的帧数上限：目标丢失时不能无限等，到上限就用已有样本。 */
#define MEMU_CAPTURE_DISTANCE_MAX_FRAMES   (30U)
/*
* 平均测距后扣掉的余量：机械框本身有厚度，停在测得距离再往前 0mm，宏定义方便不同车模进行补偿
 * 开框就已经能把物料套进框内，避免直接顶到物料。
 */
#define MEMU_CAPTURE_DISTANCE_OFFSET_MM    (0.0f)
#define MEMU_BLUE_ESCAPE_MOVE_MM           (200.0f)
#define MEMU_BLUE_ESCAPE_TURN_DEG          (50.0f)
#define MEMU_BLUE_ESCAPE_X_MIDDLE          (330)
#define MEMU_CAPTURE_FRAME_CLOSE_DEG       (50.0f)
#define MEMU_SERVO_SETTLE_MS               (500U)
#define MEMU_INSPECTION_MAX_FRAMES         (10U)
#define MEMU_INSPECTION_REQUIRED_FRAMES    (3U)
#define MEMU_CAMERA_Y_SERVO_INDEX          (1U)
#define MEMU_CAMERA_Y_SEARCH_DEG            (60.0f)
#define MEMU_CAMERA_Y_INSPECTION_DEG       (40.0f)
/* 场地模式俯仰：暂与搜索角度保持一致，宏保留以便单独调整。 */
#define MEMU_CAMERA_Y_FIELD_DEG            (60.0f)
#define MEMU_CONFIRM_FRAME_OPEN_DEG         (0.0f)
#define MEMU_CONFIRM_FRAME_OPEN_HOLD_MS     (200U)
#define MEMU_REJECT_FRAME_RETURN_DEG        (15.0f)
#define MEMU_SECONDARY_FRAME_RETURN_DEG     (40.0f)
#define MEMU_FIELD_RETURN_FRAME_DEG         (25.0f)
#define MEMU_REJECT_BACKWARD_MM             (200.0f)
/*
 * 复检失败的动作组：开框(0°) → 后退 200mm → **闭框(50°) 后再往前撞一段** →
 * 框回 15°/40°、镜头回搜索角 → 重新搜索。
 * 往前撞这一段用闭合的机械框（刚性框口）把卡在框口/框下的物料顶出去，
 * 避免下一次又抓到同一块。
 */
#define MEMU_REJECT_KNOCK_MM                (250.0f)
/*
 * 抓偏轻量修正：复检发现"物料就在框里、只是没在中心"时，
 * 开框 + 镜头回搜索角 → 后退一小段 → 重新对准再抓，不走整套 reject。
 * MEMU_MISPLACED_RETRY_MAX 次仍偏才退回重流程。
 */
#define MEMU_MISPLACED_BACKOFF_MM           (150.0f)
#define MEMU_MISPLACED_RETRY_MAX            (2U)
#define MEMU_REJECT_BLUE_FORWARD_MM         (180.0f)
#define MEMU_REJECT_BLUE_LEFT_TURN_DEG      (-50.0f)
#define MEMU_SECONDARY_RESTART_HEADING_DEG  (90.0f)
#define MEMU_FINAL_HEADING_DEG             (-90.0f)
/* 放置区地点坐标(mm)：地点 1 放普通/核心物料，地点 2 放伤员救援物料。 */
#define MEMU_FIELD_PLACE1_X_MM             (1450.0f)
#define MEMU_FIELD_PLACE1_Y_MM             (600.0f)
#define MEMU_FIELD_PLACE2_X_MM             (1750.0f)
#define MEMU_FIELD_PLACE2_Y_MM             (600.0f)
#define MEMU_DEG_PER_RAD                   (57.29577951308232f)
/*
 * 场地模式帧格式 (t,x,y,line)：t=1 紫色投放区，t=2 黑色边界线。
 * 当前投放流程只使用 t=1 的紫色坐标，t=2 帧直接忽略。
 */
#define MEMU_FIELD_FRAME_PURPLE            (1U)
#define MEMU_FIELD_FRAME_BLACK             (2U)
/* 紫色信息不是每帧都有，最近一次检测结果在该时间内继续有效。 */
#define MEMU_FIELD_HOLD_MS                 (500U)

/*
 * 视觉伺服接近：紫色框中心与画面中线的偏差换算成差速纠偏量。
 * 画面 x 增大表示目标在右侧，此时正转（航向角增大）让车头追过去；
 * 若摄像头画面左右镜像，把 MEMU_FIELD_STEER_SIGN 改成 -1.0f。
 * IMAGE_CENTER_X 必须等于模型输入宽度的一半（输入 640 宽时就是 320）。
 */
#define MEMU_FIELD_IMAGE_CENTER_X          (320)
#define MEMU_FIELD_STEER_SIGN              (1.0f)
#define MEMU_FIELD_STEER_DEADBAND_PX       (12)
#define MEMU_FIELD_STEER_GAIN_RPM_PER_PX   (0.30f)
#define MEMU_FIELD_STEER_MAX_RPM           (30.0f)

/*
 * 紫色框 y 达到 Y_MIN(330) 即判定到位：停车、开框，随后执行推进/后退那一套投放动作。
 * y 越大表示物料在画面里越靠下、离车越近，所以到位点从 300 提到 330。
 * Y_MAX 只是期望到达时的参考上限，不参与判定。
 * 进入 SLOW_Y 后先降速再逼近，避免 50 RPM 冲过判定点。
 */
#define MEMU_FIELD_PURPLE_Y_MIN            (330)
#define MEMU_FIELD_PURPLE_Y_MAX            (350)
#define MEMU_FIELD_PURPLE_SLOW_Y_MIN       (280)
#define MEMU_FIELD_CRUISE_RPM               (80.0f)
#define MEMU_FIELD_SLOW_RPM                 (25.0f)
/*
 * 视觉纠偏(FIELD_APPROACH)的前进转速：单独 50 RPM，
 * 定点导航的直线速度仍由 MEMU_FIELD_CRUISE_RPM(80) 决定，互不影响。
 */
#define MEMU_FIELD_APPROACH_RPM             (50.0f)
/* 视觉伺服最长时间：超时仍没到达就停车报错，避免一路开到场地边。 */
#define MEMU_FIELD_APPROACH_TIMEOUT_MS      (6000U)

/*
 * 投放动作：开框 -> 前进 PUSH 推进去 -> 后退 BACK_OFF -> 闭框 -> 倒车 RETREAT。
 * 轮径 70mm（一圈约 220mm），推进/后退都按"够用就好"取小值：
 * 到位判据已经提到紫框 y≥330，车停得比原来近，不需要再走那么远。
 */
#define MEMU_FIELD_PUSH_FORWARD_MM         (50.0f)
#define MEMU_FIELD_BACK_OFF_MM             (150.0f)
#define MEMU_FIELD_RETREAT_MM              (200.0f)
#define MEMU_FIELD_RETURN_FRAME_DEG        (25.0f)
#define MEMU_RAD_PER_DEG                   (0.017453292519943295f)
#define MEMU_CAMERA_START_COMMAND          "WULIAO"
#define MEMU_CAPTURED_COMMAND              "CHANGDI"

volatile uint8_t START_FLAG = 0U;

static MEMU_RescueState g_rescue_state = RESCUE_STOPPED;
static CAM_Target g_rescue_target;
static uint32_t g_rescue_last_frame_sequence;
static uint32_t g_rescue_servo_start_tick;
static CAM_Target g_camera_targets[CAM_MAX_TARGET_COUNT];
/* 场地模式最近一次紫色目标，带超时保持。 */
static int32_t g_field_purple_x;
static int32_t g_field_purple_y;
static uint32_t g_field_purple_tick;
static uint8_t g_field_purple_seen;
/* 进入视觉伺服的时刻，用于接近超时保护。 */
static uint32_t g_field_approach_start_tick;
/* 本次框取要前进的距离，由摄像头对目标的测距决定。 */
static float g_capture_forward_mm = MEMU_CAPTURE_FINAL_FORWARD_MM;
/* 测距采样：正在采样的目标特征 + 已采样本。 */
static int32_t g_capture_distance_samples[MEMU_CAPTURE_DISTANCE_SAMPLES];
static uint8_t g_capture_distance_count;
static uint8_t g_capture_distance_frames;
static int32_t g_capture_sample_type;
static int32_t g_capture_sample_x;
static int32_t g_capture_sample_y;
/* 本次抓取是否已经做过"远距离预前进"，保证每次抓取最多预前进一次。 */
static uint8_t g_capture_long_approach_done;
/*
 * 横向对准的在线标定状态：
 *   g_align_px_per_deg  —— 当前估计的"每度多少像素"；
 *   g_align_pending     —— 上一步已经转出去，等待下一次观测来反推 k；
 *   另外三个变量记录这次转动的角度、转动前的偏差和目标类别。
 */
static float g_align_px_per_deg = MEMU_TARGET_ALIGN_INIT_PX_PER_DEG;
static float g_align_last_turn_deg;
static int32_t g_align_last_error_px;
static int32_t g_align_last_target_type;
static uint8_t g_align_calib_pending;
/* 框取前进期间冻结画面处理，避免识别到别的物料干扰状态机。 */
static uint8_t g_capture_frame_lock;
static uint8_t g_secondary_lock_type;
static uint8_t g_inspection_frame_count;
static uint8_t g_inspection_success_count;
/* 类别/数量对得上、但物料没落在框中心的帧数：连续够多就直接判抓偏。 */
static uint8_t g_inspection_misplaced_count;
/* 本次抓取已经做过几次"抓偏轻量修正"，超过上限才退回重流程。 */
static uint8_t g_misplaced_retry_count;
/* 缓慢转圈搜索的起始时刻，用于搜索超时。 */
static uint32_t g_search_spin_start_tick;
/* 成功复检帧里带橙色的帧数，用于判断框内是不是伤员救援物料。 */
static uint8_t g_inspection_orange_success_count;
/* 1 = 框内是伤员救援物料(去地点 2)；0 = 普通/核心物料(去地点 1)。 */
static uint8_t g_captured_is_casualty;
static uint8_t g_reject_blue_behind;
static float g_blue_escape_first_turn_deg;
static float g_blue_escape_return_turn_deg;

static int32_t MEMU_AbsI32(int32_t value)
{
    return (value < 0) ? -value : value;
}

/* 允许的组合：仅橙、仅绿、仅黑、绿+黑。 */
static uint8_t MEMU_IsAllowedTargetGroup(uint8_t total_count,
                                         uint8_t green_count,
                                         uint8_t orange_count,
                                         uint8_t black_count,
                                         uint8_t blue_count)
{
    uint8_t recognized_count;

    recognized_count = green_count + orange_count + black_count + blue_count;
    if ((total_count == 0U) || (blue_count != 0U) ||
        (recognized_count != total_count)) {
        return 0U;
    }
    if ((orange_count != 0U) &&
        ((green_count != 0U) || (black_count != 0U))) {
        return 0U;
    }
    return 1U;
}

static void MEMU_RescueFail(void)
{
    Drive_Stop();
    g_rescue_state = RESCUE_ERROR;
}

static HAL_StatusTypeDef MEMU_TurnRelative(float delta_heading_deg)
{
    Drive_Pose pose;

    pose = Drive_GetPose();
    return Go_mm(0.0f, pose.heading_deg + delta_heading_deg);
}

static HAL_StatusTypeDef MEMU_MoveBackward(float distance_mm)
{
    Drive_Pose pose;
    float heading_rad;
    float target_x_mm;
    float target_y_mm;

    pose = Drive_GetPose();
    heading_rad = pose.heading_deg * MEMU_RAD_PER_DEG;
    target_x_mm = pose.x_mm - distance_mm * cosf(heading_rad);
    target_y_mm = pose.y_mm - distance_mm * sinf(heading_rad);
    return Drive_GoTo_Angle(target_x_mm, target_y_mm,
                            pose.heading_deg, 1U, pose.heading_deg);
}

/* 进入场地模式或初始化时，清空紫色目标的历史检测结果。 */
static void MEMU_ResetFieldVision(void)
{
    g_field_purple_x = 0;
    g_field_purple_y = 0;
    g_field_purple_tick = 0U;
    g_field_purple_seen = 0U;
    g_field_approach_start_tick = 0U;
}

/*
 * 解析场地模式帧 (t,x,y,line)：
 *   t=1 紫色投放区：更新紫色像素坐标；
 *   t=2 黑色边界线：当前投放流程不使用，直接忽略。
 */
static void MEMU_UpdateFieldFrame(const CAM_ColorTarget *frame, uint32_t now)
{
    if (frame->color != MEMU_FIELD_FRAME_PURPLE) {
        return;
    }

    g_field_purple_x = frame->x;
    g_field_purple_y = frame->y;
    g_field_purple_tick = now;
    g_field_purple_seen = 1U;
}

/*
 * 按紫色框中心与画面中线的水平偏差算出差速纠偏量。
 * 返回正数时航向角增大（左轮减速、右轮加速），把车头转向目标。
 */
static float MEMU_FieldSteerRpm(uint8_t purple_found, int32_t purple_x)
{
    int32_t error_px;
    float steer_rpm;

    if (purple_found == 0U) {
        return 0.0f;
    }

    error_px = purple_x - (int32_t)MEMU_FIELD_IMAGE_CENTER_X;
    if ((error_px <= (int32_t)MEMU_FIELD_STEER_DEADBAND_PX) &&
        (error_px >= -(int32_t)MEMU_FIELD_STEER_DEADBAND_PX)) {
        return 0.0f;
    }

    steer_rpm = MEMU_FIELD_STEER_SIGN *
                MEMU_FIELD_STEER_GAIN_RPM_PER_PX *
                (float)error_px;
    if (steer_rpm > MEMU_FIELD_STEER_MAX_RPM) {
        steer_rpm = MEMU_FIELD_STEER_MAX_RPM;
    } else if (steer_rpm < -MEMU_FIELD_STEER_MAX_RPM) {
        steer_rpm = -MEMU_FIELD_STEER_MAX_RPM;
    }
    return steer_rpm;
}

static uint8_t MEMU_FindBestGreenTarget(const CAM_Target *targets,
                                        uint8_t target_count,
                                        CAM_Target *selected_target,
                                        uint8_t *band_target_count,
                                        uint8_t *green_target_count,
                                        uint8_t *x_first_adjust)
{
    uint8_t index;
    uint8_t max_y_green_index;
    uint8_t min_x_green_index;
    uint8_t best_x_in_range_index;
    uint8_t in_range_green_count;
    uint8_t all_y_within_spread;
    uint8_t found;
    uint8_t in_band;
    uint8_t best_in_band;
    uint8_t green_count;
    int32_t target_score;
    int32_t best_score;
    int32_t target_x_range_error;
    int32_t best_x_range_error;
    int32_t target_x_center_error;
    int32_t best_x_center_error;
    int32_t center_x;
    int32_t center_y;

    if ((targets == NULL) || (selected_target == NULL) ||
        (band_target_count == NULL) || (green_target_count == NULL) ||
        (x_first_adjust == NULL)) return 0U;

    *band_target_count = 0U;
    *green_target_count = 0U;
    *x_first_adjust = 0U;
    found = 0U;
    best_in_band = 0U;
    green_count = 0U;
    max_y_green_index = 0U;
    min_x_green_index = 0U;
    best_x_in_range_index = 0U;
    in_range_green_count = 0U;
    all_y_within_spread = 1U;
    best_score = 0;
    best_x_range_error = 0;
    best_x_center_error = 0;
    center_x = (target_count >= MEMU_MULTI_TARGET_MIN_COUNT) ?
               (MEMU_MULTI_TARGET_X_MIN + MEMU_MULTI_TARGET_X_MAX) / 2 :
               (MEMU_SINGLE_TARGET_X_MIN + MEMU_SINGLE_TARGET_X_MAX) / 2;
    center_y = (target_count >= MEMU_MULTI_TARGET_MIN_COUNT) ?
               (MEMU_MULTI_TARGET_Y_MIN + MEMU_MULTI_TARGET_Y_MAX) / 2 :
               (MEMU_SINGLE_TARGET_Y_MIN + MEMU_SINGLE_TARGET_Y_MAX) / 2;

    for (index = 0U; index < target_count; index++) {
        in_band = (uint8_t)((targets[index].y >= MEMU_MULTI_TARGET_Y_MIN) &&
                            (targets[index].y <= MEMU_MULTI_TARGET_Y_MAX));
        /* 此处统计全部颜色，不能只统计绿色目标。 */
        if (in_band != 0U) (*band_target_count)++;
        if (targets[index].type != (int32_t)MEMU_GREEN_TARGET_TYPE) continue;

        if ((green_count == 0U) ||
            (targets[index].y > targets[max_y_green_index].y)) {
            max_y_green_index = index;
        }
        if ((green_count == 0U) ||
            (targets[index].x < targets[min_x_green_index].x)) {
            min_x_green_index = index;
        }
        if ((targets[index].y >= MEMU_FIRST_GREEN_Y_MIN) &&
            (targets[index].y <= MEMU_FIRST_GREEN_Y_MAX)) {
            if (targets[index].x < MEMU_FIRST_GREEN_X_MIN) {
                target_x_range_error = MEMU_FIRST_GREEN_X_MIN - targets[index].x;
            } else if (targets[index].x > MEMU_FIRST_GREEN_X_MAX) {
                target_x_range_error = targets[index].x - MEMU_FIRST_GREEN_X_MAX;
            } else {
                target_x_range_error = 0;
            }
            target_x_center_error = MEMU_AbsI32(
                targets[index].x -
                ((MEMU_FIRST_GREEN_X_MIN + MEMU_FIRST_GREEN_X_MAX) / 2));
            if ((in_range_green_count == 0U) ||
                (target_x_range_error < best_x_range_error) ||
                ((target_x_range_error == best_x_range_error) &&
                 (target_x_center_error < best_x_center_error))) {
                best_x_in_range_index = index;
                best_x_range_error = target_x_range_error;
                best_x_center_error = target_x_center_error;
            }
            in_range_green_count++;
        }
        green_count++;

        target_score = MEMU_AbsI32(targets[index].x - center_x) +
                       MEMU_AbsI32(targets[index].y - center_y);
        /* 多个绿色中优先选择纵向带内的，避免带外绿色遮蔽可框取目标。 */
        if ((found == 0U) || (in_band > best_in_band) ||
            ((in_band == best_in_band) && (target_score < best_score))) {
            *selected_target = targets[index];
            best_score = target_score;
            best_in_band = in_band;
            found = 1U;
        }
    }

    *green_target_count = green_count;
    if (green_count >= MEMU_MULTI_TARGET_MIN_COUNT) {
        if (in_range_green_count != 0U) {
            /*
             * Y 合格目标中优先选 X 已在 290～320 的；否则选离该区间最近的。
             * 多个 X 都合格时，再选最接近区间中心 305 的目标。
             */
            *selected_target = targets[best_x_in_range_index];
        } else {
            for (index = 0U; index < target_count; index++) {
                if (targets[index].type != (int32_t)MEMU_GREEN_TARGET_TYPE) {
                    continue;
                }
                if ((targets[max_y_green_index].y - targets[index].y) >
                    MEMU_MULTI_GREEN_Y_SPREAD_MAX) {
                    all_y_within_spread = 0U;
                    break;
                }
            }

            if (all_y_within_spread != 0U) {
                /* 所有绿色 Y 差不超过 40：选 X 最小者，先固定向右调 X。 */
                *selected_target = targets[min_x_green_index];
                *x_first_adjust = 1U;
            } else {
                /* 未形成紧密组时使用 Y 最大目标，避免流程无后续动作。 */
                *selected_target = targets[max_y_green_index];
            }
        }
    }
    return found;
}

/* 清空测距采样状态。 */
static void MEMU_ResetCaptureDistance(void)
{
    uint8_t index;

    for (index = 0U; index < (uint8_t)MEMU_CAPTURE_DISTANCE_SAMPLES; index++) {
        g_capture_distance_samples[index] = 0;
    }
    g_capture_distance_count = 0U;
    g_capture_distance_frames = 0U;
    g_capture_sample_type = 0;
    g_capture_sample_x = 0;
    g_capture_sample_y = 0;
}

/*
 * 对已采样本排序，去掉最大值和最小值，返回剩余样本的平均值。
 * 样本不足 3 个时退化为普通平均；一个样本都没有时返回 0。
 */
static int32_t MEMU_AverageTrimmedDistance(void)
{
    int32_t sorted[MEMU_CAPTURE_DISTANCE_SAMPLES];
    uint8_t count;
    uint8_t index;
    uint8_t insert_at;
    int32_t carried;
    int32_t sum;

    count = g_capture_distance_count;
    if (count == 0U) return 0;
    if (count > (uint8_t)MEMU_CAPTURE_DISTANCE_SAMPLES) {
        count = (uint8_t)MEMU_CAPTURE_DISTANCE_SAMPLES;
    }

    for (index = 0U; index < count; index++) {
        sorted[index] = g_capture_distance_samples[index];
    }
    /* 插入排序：样本最多 5 个，代价可以忽略。 */
    for (index = 1U; index < count; index++) {
        carried = sorted[index];
        insert_at = index;
        while ((insert_at > 0U) && (sorted[insert_at - 1U] > carried)) {
            sorted[insert_at] = sorted[insert_at - 1U];
            insert_at--;
        }
        sorted[insert_at] = carried;
    }

    if (count < 3U) {
        sum = 0;
        for (index = 0U; index < count; index++) sum += sorted[index];
        return sum / (int32_t)count;
    }

    /* 去掉最小的 sorted[0] 和最大的 sorted[count-1]。 */
    sum = 0;
    for (index = 1U; index < (uint8_t)(count - 1U); index++) {
        sum += sorted[index];
    }
    return sum / (int32_t)(count - 2U);
}

/*
 * 在当前画面里找到与采样目标同类型、且位置最接近的一个目标，
 * 用它本帧的测距作为样本；找不到返回 0。
 */
static uint8_t MEMU_FindSampleTarget(const CAM_Target *targets,
                                     uint8_t target_count,
                                     CAM_Target *found_target)
{
    uint8_t index;
    uint8_t found;
    int32_t score;
    int32_t best_score;

    if ((targets == NULL) || (found_target == NULL) || (target_count == 0U)) {
        return 0U;
    }

    found = 0U;
    best_score = 0;
    for (index = 0U; index < target_count; index++) {
        if (targets[index].type != g_capture_sample_type) continue;

        score = MEMU_AbsI32(targets[index].x - g_capture_sample_x) +
                MEMU_AbsI32(targets[index].y - g_capture_sample_y);
        if ((found == 0U) || (score < best_score)) {
            *found_target = targets[index];
            best_score = score;
            found = 1U;
        }
    }
    return found;
}

/*
 * 进入测距采样：停车后连续取若干帧同一目标的测距，
 * 取去掉极值后的平均值作为框取前进距离。
 */
static HAL_StatusTypeDef MEMU_BeginDistanceSampling(const CAM_Target *target)
{
    if (target == NULL) return HAL_ERROR;

    Drive_Stop();
    MEMU_ResetCaptureDistance();
    g_capture_sample_type = target->type;
    g_capture_sample_x = target->x;
    g_capture_sample_y = target->y;
    /*
     * 这里不清零 g_capture_long_approach_done：
     * 远距离补偿每次抓取流程只做一次，统一在 RETREAT 切回物料识别时重置，
     * 否则一次抓取里会"补偿一下、再补偿一下"地反复挪。
     */
    g_rescue_state = RESCUE_WAIT_CAPTURE_DISTANCE;
    return HAL_OK;
}

/*
 * 开始框取：先把机械框张开(0°)，等伺服稳定后按 forward_mm 前进。
 * forward_mm 为负表示没有有效测距，退回固定值。
 */
static HAL_StatusTypeDef MEMU_StartCapture(float forward_mm)
{
    if (forward_mm < 0.0f) {
        forward_mm = MEMU_CAPTURE_FINAL_FORWARD_MM;
    }
    g_capture_forward_mm = forward_mm;

    /* 从这里开始到框闭合，画面处理冻结，避免中途识别到别的物料。 */
    g_capture_frame_lock = 1U;

    if (Servo_SetAngle(2U, MEMU_CONFIRM_FRAME_OPEN_DEG) != HAL_OK) {
        return HAL_ERROR;
    }
    g_rescue_servo_start_tick = HAL_GetTick();
    g_rescue_state = RESCUE_WAIT_CAPTURE_FRAME_OPEN;
    return HAL_OK;
}

/*
 * 用上一次转动的实际效果在线标定 px→deg：
 *   转过 Δθ 后，偏差 e 从 e0 变成 e1（e = x - 305），
 *   实测 k = (e0 - e1) / Δθ，即"每度让目标移动多少像素"。
 * 只在确实转过(跳过 2° 以下)、还是同一类目标、位移量合理时才采信。
 */
static void MEMU_AlignCalibrate(const CAM_Target *target)
{
    float delta_deg;
    float moved_px;
    float gain_meas;

    if ((g_align_calib_pending == 0U) || (target == NULL)) return;

    /* 不管这次样本用不用，这次观测都算把上一步的结果消费掉了。 */
    g_align_calib_pending = 0U;

    delta_deg = g_align_last_turn_deg;
    if ((delta_deg < MEMU_TARGET_ALIGN_MIN_DEG) &&
        (delta_deg > -MEMU_TARGET_ALIGN_MIN_DEG)) {
        return;
    }
    if (target->type != g_align_last_target_type) return;

    /* 向右转(Δθ>0)时 x 变小，所以 moved_px 与 Δθ 同号才算有效样本。 */
    moved_px = (float)g_align_last_error_px -
               (float)(target->x - (int32_t)MEMU_TARGET_ALIGN_CENTER_X);
    if ((moved_px * delta_deg) <= 0.0f) return;
    if (moved_px < 0.0f) moved_px = -moved_px;
    if ((moved_px < MEMU_TARGET_ALIGN_CALIB_MIN_MOVE_PX) ||
        (moved_px > MEMU_TARGET_ALIGN_CALIB_MAX_MOVE_PX)) {
        return;
    }

    gain_meas = moved_px / ((delta_deg < 0.0f) ? -delta_deg : delta_deg);
    if (gain_meas < MEMU_TARGET_ALIGN_MIN_PX_PER_DEG) {
        gain_meas = MEMU_TARGET_ALIGN_MIN_PX_PER_DEG;
    } else if (gain_meas > MEMU_TARGET_ALIGN_MAX_PX_PER_DEG) {
        gain_meas = MEMU_TARGET_ALIGN_MAX_PX_PER_DEG;
    }
    g_align_px_per_deg = MEMU_TARGET_ALIGN_CALIB_ALPHA * gain_meas +
                         (1.0f - MEMU_TARGET_ALIGN_CALIB_ALPHA) *
                         g_align_px_per_deg;
}

/* 记录这一拍实际下达的转角，供下一次观测做在线标定。 */
static void MEMU_AlignRecordTurn(const CAM_Target *target, float turn_deg)
{
    if (target == NULL) return;

    g_align_last_error_px = target->x - (int32_t)MEMU_TARGET_ALIGN_CENTER_X;
    g_align_last_turn_deg = turn_deg;
    g_align_last_target_type = target->type;
    g_align_calib_pending = 1U;
}

/*
 * 物料模式横向对准的航向步长（度，带符号：正=向右转）。
 *   返回 0 表示已在首轮可接受窗口(290～320)内，不需要再转。
 *   步长 = 偏差 / 在线标定出的 k，并限制在 2°～20°。
 */
static float MEMU_TargetAlignStepDeg(const CAM_Target *target)
{
    int32_t inner_half_px;
    int32_t error_px;
    float step_deg;

    if (target == NULL) return 0.0f;

    /* 先吃掉上一步的转动结果，把 k 标定好再算这一步。 */
    MEMU_AlignCalibrate(target);

    inner_half_px = (MEMU_FIRST_GREEN_X_MAX - MEMU_FIRST_GREEN_X_MIN) / 2;
    error_px = target->x - (int32_t)MEMU_TARGET_ALIGN_CENTER_X;
    if (MEMU_AbsI32(error_px) <= inner_half_px) {
        return 0.0f;
    }

    step_deg = (float)MEMU_AbsI32(error_px) / g_align_px_per_deg;
    if (step_deg < MEMU_TARGET_ALIGN_MIN_DEG) {
        step_deg = MEMU_TARGET_ALIGN_MIN_DEG;
    } else if (step_deg > MEMU_TARGET_ALIGN_MAX_DEG) {
        step_deg = MEMU_TARGET_ALIGN_MAX_DEG;
    }

    return (error_px > 0) ? step_deg : -step_deg;
}

static HAL_StatusTypeDef MEMU_AdjustToGreenTarget(const CAM_Target *target,
                                                  uint8_t target_count,
                                                  uint8_t green_target_count,
                                                  uint8_t x_first_adjust,
                                                  uint8_t band_target_count,
                                                  int32_t group_y_min,
                                                  int32_t group_y_max)
{
    HAL_StatusTypeDef status;
    float applied_deg;

    (void)target_count;
    (void)green_target_count;
    (void)band_target_count;
    (void)group_y_min;
    (void)group_y_max;

    if (target == NULL) return HAL_ERROR;

    /* 带符号的步长；窗口内返回 0，直接进测距采样。 */
    applied_deg = MEMU_TargetAlignStepDeg(target);

    if ((x_first_adjust != 0U) &&
        ((target->x < MEMU_FIRST_GREEN_X_MIN) ||
         (target->x > MEMU_FIRST_GREEN_X_MAX))) {
        /* 紧密多目标组固定向右转，直到所选目标 X 合格。 */
        applied_deg = (applied_deg < 0.0f) ? -applied_deg : applied_deg;
    } else if ((target->x >= MEMU_FIRST_GREEN_X_MIN) &&
               (target->x <= MEMU_FIRST_GREEN_X_MAX)) {
        /*
         * 横向已对准画面中间，进入测距采样：停稳后连续取 5 帧目标测距，
         * 去掉极值取平均作为前进量，纵向不再用像素阈值试探。
         */
        return MEMU_BeginDistanceSampling(target);
    }

    /* 其余情况是 X 偏出窗口：applied_deg 已带符号（正=向右），直接用。 */
    MEMU_AlignRecordTurn(target, applied_deg);
    status = MEMU_TurnRelative(applied_deg);
    if (status == HAL_OK) g_rescue_state = RESCUE_WAIT_TARGET_ADJUST;
    return status;
}

static uint8_t MEMU_TargetMatchesSecondaryLock(int32_t target_type)
{
    if (g_secondary_lock_type == MEMU_SECONDARY_LOCK_ORANGE) {
        return (uint8_t)(target_type == (int32_t)MEMU_ORANGE_TARGET_TYPE);
    }
    if (g_secondary_lock_type == MEMU_SECONDARY_LOCK_GREEN_BLACK) {
        return (uint8_t)((target_type == (int32_t)MEMU_GREEN_TARGET_TYPE) ||
                         (target_type == (int32_t)MEMU_BLACK_TARGET_TYPE));
    }
    return 0U;
}

/* 第二轮起：锁定离窗口中心最近的可框目标，并把冲突目标移出窗口。 */
/*
 * 在副窗口里选一个允许框取的目标：跳过蓝色，并遵守当前的类别锁定；
 * 取离副窗口中心最近的。第二轮起框取前用它取测距值。
 */
static uint8_t MEMU_FindSecondaryTarget(const CAM_Target *targets,
                                        uint8_t target_count,
                                        CAM_Target *selected_target)
{
    uint8_t pass;
    uint8_t index;
    uint8_t found;
    int32_t center_x;
    int32_t center_y;
    int32_t score;
    int32_t best_score;

    if ((targets == NULL) || (selected_target == NULL) ||
        (target_count == 0U)) {
        return 0U;
    }

    center_x = (MEMU_SECONDARY_X_MIN + MEMU_SECONDARY_X_MAX) / 2;
    center_y = (MEMU_SECONDARY_Y_MIN + MEMU_SECONDARY_Y_MAX) / 2;
    found = 0U;

    for (pass = 0U; pass < 2U; pass++) {
        best_score = 0;
        for (index = 0U; index < target_count; index++) {
            if ((targets[index].type == (int32_t)MEMU_BLUE_TARGET_TYPE) ||
                ((g_secondary_lock_type != MEMU_SECONDARY_LOCK_NONE) &&
                 (MEMU_TargetMatchesSecondaryLock(targets[index].type) == 0U))) {
                continue;
            }

            score = MEMU_AbsI32(targets[index].x - center_x) +
                    MEMU_AbsI32(targets[index].y - center_y);
            if ((found == 0U) || (score < best_score)) {
                *selected_target = targets[index];
                best_score = score;
                found = 1U;
            }
        }
        if (found != 0U) break;
        g_secondary_lock_type = MEMU_SECONDARY_LOCK_NONE;
    }

    return found;
}

static HAL_StatusTypeDef MEMU_AdjustSecondaryTargetGroup(
    const CAM_Target *targets,
    uint8_t target_count)
{
    CAM_Target selected_target;
    CAM_Target conflict_target;
    HAL_StatusTypeDef status;
    uint8_t index;
    uint8_t conflict_found;
    int32_t score;
    int32_t best_score;
    int32_t delta_x;
    int32_t delta_y;
    float step_deg;

    if ((targets == NULL) || (target_count == 0U)) return HAL_ERROR;

    if (MEMU_FindSecondaryTarget(targets, target_count,
                                 &selected_target) == 0U) {
        return HAL_ERROR;
    }
    if (g_secondary_lock_type == MEMU_SECONDARY_LOCK_NONE) {
        g_secondary_lock_type =
            (selected_target.type == (int32_t)MEMU_ORANGE_TARGET_TYPE) ?
            MEMU_SECONDARY_LOCK_ORANGE : MEMU_SECONDARY_LOCK_GREEN_BLACK;
    }

    /*
     * 带符号的步长（正=向右转）：内部会先用上一次转动的结果标定 k，
     * 目标已出第二轮窗口(260/330)时偏差大，自然取到最大 20°。
     */
    step_deg = MEMU_TargetAlignStepDeg(&selected_target);

    if (selected_target.x < MEMU_SECONDARY_X_MIN) {
        if (step_deg > -MEMU_TARGET_ALIGN_MIN_DEG) {
            step_deg = -MEMU_TARGET_ALIGN_MIN_DEG;
        }
        MEMU_AlignRecordTurn(&selected_target, step_deg);
        status = MEMU_TurnRelative(step_deg);
    } else if (selected_target.x > MEMU_SECONDARY_X_MAX) {
        if (step_deg < MEMU_TARGET_ALIGN_MIN_DEG) {
            step_deg = MEMU_TARGET_ALIGN_MIN_DEG;
        }
        MEMU_AlignRecordTurn(&selected_target, step_deg);
        status = MEMU_TurnRelative(step_deg);
    } else if (selected_target.distance_mm > 0) {
        /*
         * 横向已对准、测距有效：直接进"测距采样 → 远则一次补偿到 300mm →
         * 开框 → 按测距前进"的一次性抓取流程，
         * 不再用 100mm 一步去把 y 磨进窗口。
         */
        return MEMU_BeginDistanceSampling(&selected_target);
    } else if (selected_target.y < MEMU_SECONDARY_Y_MIN) {
        /* 兜底：摄像头没给测距时，才退回按 y 窗口一小步一小步逼近。 */
        status = Go_Line_mm(MEMU_CAPTURE_FORWARD_MM);
    } else if (selected_target.y > MEMU_SECONDARY_Y_MAX) {
        status = MEMU_MoveBackward(MEMU_APPROACH_MIN_STEP_MM);
    } else {
        conflict_found = 0U;
        best_score = 0;
        for (index = 0U; index < target_count; index++) {
            if ((targets[index].x < MEMU_SECONDARY_X_MIN) ||
                (targets[index].x > MEMU_SECONDARY_X_MAX) ||
                (targets[index].y < MEMU_SECONDARY_Y_MIN) ||
                (targets[index].y > MEMU_SECONDARY_Y_MAX) ||
                (MEMU_TargetMatchesSecondaryLock(targets[index].type) != 0U)) {
                continue;
            }

            score = MEMU_AbsI32(targets[index].x - selected_target.x) +
                    MEMU_AbsI32(targets[index].y - selected_target.y);
            if ((conflict_found == 0U) || (score < best_score)) {
                conflict_target = targets[index];
                best_score = score;
                conflict_found = 1U;
            }
        }

        if (conflict_found == 0U) {
            g_secondary_lock_type = MEMU_SECONDARY_LOCK_NONE;
            return MEMU_BeginDistanceSampling(&selected_target);
        }

        delta_x = conflict_target.x - selected_target.x;
        delta_y = conflict_target.y - selected_target.y;
        if (MEMU_AbsI32(delta_x) >= MEMU_AbsI32(delta_y)) {
            /* 冲突目标在左侧时向左推出画面窗口，反之向右推出。 */
            status = MEMU_TurnRelative((delta_x <= 0) ?
                     MEMU_GREEN_ALIGN_STEP_DEG : -MEMU_GREEN_ALIGN_STEP_DEG);
        } else {
            /* 冲突目标在上方时后退推出，位于下方时前进推出。 */
            status = (delta_y < 0) ?
                     MEMU_MoveBackward(MEMU_APPROACH_MIN_STEP_MM) :
                     Go_Line_mm(MEMU_CAPTURE_FORWARD_MM);
        }
    }

    if (status == HAL_OK) g_rescue_state = RESCUE_WAIT_TARGET_ADJUST;
    return status;
}

HAL_StatusTypeDef MEMU_Init(void)
{
    /* 中心坐标由 main.c 设置，这里只初始化摄像头和后续流程。 */
    /* 新一轮任务从物资识别阶段开始，恢复按距离自动调速。 */
    START_FLAG = 0U;
    g_secondary_lock_type = MEMU_SECONDARY_LOCK_NONE;
    g_inspection_frame_count = 0U;
    g_inspection_success_count = 0U;
    g_inspection_orange_success_count = 0U;
    g_inspection_misplaced_count = 0U;
    g_misplaced_retry_count = 0U;
    g_search_spin_start_tick = 0U;
    g_captured_is_casualty = 0U;
    g_reject_blue_behind = 0U;
    g_blue_escape_first_turn_deg = 0.0f;
    g_blue_escape_return_turn_deg = 0.0f;
    MEMU_ResetCaptureDistance();
    g_capture_long_approach_done = 0U;
    /* 新一轮任务重新学习 px→deg 的标定值。 */
    g_align_px_per_deg = MEMU_TARGET_ALIGN_INIT_PX_PER_DEG;
    g_align_calib_pending = 0U;
    g_capture_frame_lock = 0U;
    g_capture_forward_mm = MEMU_CAPTURE_FINAL_FORWARD_MM;
    MEMU_ResetFieldVision();
    Drive_SetForwardSpeed(0.0f);
    if (CAM_SendCommand(MEMU_CAMERA_START_COMMAND) != HAL_OK) {
        MEMU_RescueFail();
        return HAL_ERROR;
    }

    CAM_SetReceiveMode(CAM_RECEIVE_TARGET_LIST);
    g_rescue_last_frame_sequence = CAM_FrameSequence;
    g_rescue_servo_start_tick = 0U;
    g_rescue_state = RESCUE_WAIT_START_CENTER;
    return HAL_OK;
}

void MEMU_Run(void)
{
    uint32_t now;
    uint32_t frame_sequence;
    uint8_t new_frame;
    uint8_t target_found;
    uint8_t band_target_count;
    uint8_t green_target_count;
    uint8_t first_green_x_first_adjust;
    uint8_t camera_target_count;
    uint8_t inspection_target_count;
    uint8_t inspection_green_count;
    uint8_t inspection_orange_count;
    uint8_t inspection_black_count;
    uint8_t inspection_blue_count;
    uint8_t inspection_non_blue_found;
    uint8_t inspection_blue_found;
    uint8_t inspection_center_count;
    uint8_t secondary_target_count;
    uint8_t secondary_green_count;
    uint8_t secondary_orange_count;
    uint8_t secondary_black_count;
    uint8_t secondary_blue_count;
    uint8_t frame_green_count;
    uint8_t frame_orange_count;
    uint8_t frame_black_count;
    uint8_t frame_blue_count;
    uint8_t dominant_blue_found;
    uint8_t non_blue_found;
    uint8_t secondary_group_available;
    uint8_t search_target_available;
    uint8_t inspection_success;
    uint8_t purple_found;
    int32_t purple_x;
    int32_t purple_y;
    float field_forward_rpm;
    float field_steer_rpm;
    float field_heading_deg;
    float field_target_x_mm;
    float field_target_y_mm;
    int32_t frame_y_min;
    int32_t frame_y_max;
    int32_t inspection_max_non_blue_y;
    int32_t inspection_max_blue_y;
    int32_t max_blue_y;
    int32_t max_non_blue_y;
    Drive_Pose field_pose;
    uint8_t index;
    CAM_ColorTarget color_target;
    CAM_Target dominant_blue_target;

    now = HAL_GetTick();
    frame_sequence = CAM_FrameSequence;
    new_frame = (uint8_t)(frame_sequence != g_rescue_last_frame_sequence);
    if (g_capture_frame_lock != 0U) {
        /*
         * 框取推进期间冻结画面处理：既不再解析新帧，也不让状态机
         * 通过 new_frame 看到画面变化，避免识别到别的物料而混乱。
         * 解锁后第一帧会立刻被当成新帧使用。
         */
        new_frame = 0U;
    }
    target_found = 0U;
    band_target_count = 0U;
    green_target_count = 0U;
    first_green_x_first_adjust = 0U;
    camera_target_count = 0U;
    inspection_target_count = 0U;
    inspection_green_count = 0U;
    inspection_orange_count = 0U;
    inspection_black_count = 0U;
    inspection_blue_count = 0U;
    inspection_non_blue_found = 0U;
    inspection_blue_found = 0U;
    inspection_center_count = 0U;
    secondary_target_count = 0U;
    secondary_green_count = 0U;
    secondary_orange_count = 0U;
    secondary_black_count = 0U;
    secondary_blue_count = 0U;
    frame_green_count = 0U;
    frame_orange_count = 0U;
    frame_black_count = 0U;
    frame_blue_count = 0U;
    dominant_blue_found = 0U;
    non_blue_found = 0U;
    secondary_group_available = 0U;
    search_target_available = 0U;
    inspection_success = 0U;
    purple_found = 0U;
    purple_x = 0;
    purple_y = 0;
    field_forward_rpm = MEMU_FIELD_APPROACH_RPM;
    field_steer_rpm = 0.0f;
    frame_y_min = 0;
    frame_y_max = 0;
    inspection_max_non_blue_y = 0;
    inspection_max_blue_y = 0;
    max_blue_y = 0;
    max_non_blue_y = 0;
    if (new_frame != 0U) {
        g_rescue_last_frame_sequence = frame_sequence;
        if (CAM_ModeFlag == CAM_MODE_FLAG_FIELD) {
            /* 场地模式一帧只有一个目标：(t,x,y,line)，这里只用 t=1 的紫色坐标。 */
            if (CAM_GetColorTarget(&color_target) != 0U) {
                MEMU_UpdateFieldFrame(&color_target, now);
            }
            /* 紫色目标不是每帧都有，用最近一次检测结果保持一小段时间。 */
            if ((g_field_purple_seen != 0U) &&
                ((uint32_t)(now - g_field_purple_tick) <=
                 (uint32_t)MEMU_FIELD_HOLD_MS)) {
                purple_x = g_field_purple_x;
                purple_y = g_field_purple_y;
                purple_found = 1U;
            }
        } else {
            camera_target_count = CAM_GetTargets(g_camera_targets,
                                                 CAM_MAX_TARGET_COUNT);
            for (index = 0U; index < camera_target_count; index++) {
                if (index == 0U) {
                    frame_y_min = g_camera_targets[index].y;
                    frame_y_max = g_camera_targets[index].y;
                } else {
                    if (g_camera_targets[index].y < frame_y_min) {
                        frame_y_min = g_camera_targets[index].y;
                    }
                    if (g_camera_targets[index].y > frame_y_max) {
                        frame_y_max = g_camera_targets[index].y;
                    }
                }
                switch (g_camera_targets[index].type) {
                    case MEMU_GREEN_TARGET_TYPE: frame_green_count++; break;
                    case MEMU_ORANGE_TARGET_TYPE: frame_orange_count++; break;
                    case MEMU_BLACK_TARGET_TYPE: frame_black_count++; break;
                    case MEMU_BLUE_TARGET_TYPE: frame_blue_count++; break;
                    default: break;
                }
                if (g_camera_targets[index].type == MEMU_BLUE_TARGET_TYPE) {
                    if ((dominant_blue_found == 0U) ||
                        (g_camera_targets[index].y > max_blue_y)) {
                        dominant_blue_target = g_camera_targets[index];
                        max_blue_y = g_camera_targets[index].y;
                        dominant_blue_found = 1U;
                    }
                } else if ((g_camera_targets[index].type == MEMU_GREEN_TARGET_TYPE) ||
                           (g_camera_targets[index].type == MEMU_ORANGE_TARGET_TYPE) ||
                           (g_camera_targets[index].type == MEMU_BLACK_TARGET_TYPE)) {
                    if ((non_blue_found == 0U) ||
                        (g_camera_targets[index].y > max_non_blue_y)) {
                        max_non_blue_y = g_camera_targets[index].y;
                        non_blue_found = 1U;
                    }
                }
                if ((g_camera_targets[index].x >= MEMU_INSPECTION_X_MIN) &&
                    (g_camera_targets[index].x <= MEMU_INSPECTION_X_MAX) &&
                    (g_camera_targets[index].y >= MEMU_INSPECTION_Y_MIN) &&
                    (g_camera_targets[index].y <= MEMU_INSPECTION_Y_MAX)) {
                    inspection_target_count++;
                    switch (g_camera_targets[index].type) {
                        case MEMU_GREEN_TARGET_TYPE:
                            inspection_green_count++;
                            if ((inspection_non_blue_found == 0U) ||
                                (g_camera_targets[index].y >
                                 inspection_max_non_blue_y)) {
                                inspection_max_non_blue_y =
                                    g_camera_targets[index].y;
                                inspection_non_blue_found = 1U;
                            }
                            break;
                        case MEMU_ORANGE_TARGET_TYPE:
                            inspection_orange_count++;
                            if ((inspection_non_blue_found == 0U) ||
                                (g_camera_targets[index].y >
                                 inspection_max_non_blue_y)) {
                                inspection_max_non_blue_y =
                                    g_camera_targets[index].y;
                                inspection_non_blue_found = 1U;
                            }
                            break;
                        case MEMU_BLACK_TARGET_TYPE:
                            inspection_black_count++;
                            if ((inspection_non_blue_found == 0U) ||
                                (g_camera_targets[index].y >
                                 inspection_max_non_blue_y)) {
                                inspection_max_non_blue_y =
                                    g_camera_targets[index].y;
                                inspection_non_blue_found = 1U;
                            }
                            break;
                        case MEMU_BLUE_TARGET_TYPE:
                            inspection_blue_count++;
                            if ((inspection_blue_found == 0U) ||
                                (g_camera_targets[index].y >
                                 inspection_max_blue_y)) {
                                inspection_max_blue_y =
                                    g_camera_targets[index].y;
                                inspection_blue_found = 1U;
                            }
                            break;
                        default: break;
                    }
                    /*
                     * 框内中心判定：只有中心落在画面中央 ±60px、
                     * 纵向落在中下区域的物料才算"抓正了"。
                     */
                    if ((MEMU_AbsI32(g_camera_targets[index].x -
                                     (int32_t)MEMU_INSPECTION_CENTER_X) <=
                         (int32_t)MEMU_INSPECTION_CENTER_TOL_PX) &&
                        (g_camera_targets[index].y >=
                         MEMU_INSPECTION_BAND_Y_MIN) &&
                        (g_camera_targets[index].y <=
                         MEMU_INSPECTION_BAND_Y_MAX)) {
                        inspection_center_count++;
                    }
                }
                if ((g_camera_targets[index].x >= MEMU_SECONDARY_X_MIN) &&
                    (g_camera_targets[index].x <= MEMU_SECONDARY_X_MAX) &&
                    (g_camera_targets[index].y >= MEMU_SECONDARY_Y_MIN) &&
                    (g_camera_targets[index].y <= MEMU_SECONDARY_Y_MAX)) {
                    secondary_target_count++;
                    switch (g_camera_targets[index].type) {
                        case MEMU_GREEN_TARGET_TYPE: secondary_green_count++; break;
                        case MEMU_ORANGE_TARGET_TYPE: secondary_orange_count++; break;
                        case MEMU_BLACK_TARGET_TYPE: secondary_black_count++; break;
                        case MEMU_BLUE_TARGET_TYPE: secondary_blue_count++; break;
                        default: break;
                    }
                }
            }
            target_found = MEMU_FindBestGreenTarget(g_camera_targets,
                                                     camera_target_count,
                                                     &g_rescue_target,
                                                     &band_target_count,
                                                     &green_target_count,
                                                     &first_green_x_first_adjust);
            if (START_FLAG != 0U) {
                /* 必须同时存在非蓝色目标，且蓝色最大Y严格更大时才避让。 */
                if ((dominant_blue_found != 0U) &&
                    ((non_blue_found == 0U) ||
                     (max_blue_y <= max_non_blue_y))) {
                    dominant_blue_found = 0U;
                }
                secondary_group_available = (uint8_t)(
                    (frame_green_count != 0U) ||
                    (frame_orange_count != 0U) ||
                    (frame_black_count != 0U));
                /*
                 * 第二轮起只判断窗口内的目标组合；窗口外目标不再阻止框取。
                 * 只要 X=260～330、Y=260～330 内存在允许组合即可执行。
                 */
                search_target_available = MEMU_IsAllowedTargetGroup(
                    secondary_target_count,
                    secondary_green_count,
                    secondary_orange_count,
                    secondary_black_count,
                    secondary_blue_count);
            } else {
                search_target_available = target_found;
            }
        }
    }

    switch (g_rescue_state) {
        case RESCUE_WAIT_START_CENTER:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                /* 行驶到中心前保持初始化的 5°，到达后使用配置的张开角度。 */
                if (Servo_SetAngle(2U, MEMU_START_CENTER_FRAME_DEG) == HAL_OK) {
                    g_rescue_servo_start_tick = now;
                    g_rescue_state = RESCUE_WAIT_START_FRAME;
                } else {
                    MEMU_RescueFail();
                }
            }
            break;

        case RESCUE_WAIT_START_FRAME:
            /* 非阻塞等待机械框动作完成，之后才开始搜索目标。 */
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if ((uint32_t)(now - g_rescue_servo_start_tick) >=
                       MEMU_SERVO_SETTLE_MS) {
                g_rescue_state = RESCUE_SEARCH;
            }
            break;

        case RESCUE_SEARCH:
        case RESCUE_TRACKING:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
                break;
            }
            if ((Drive_IsBusy() != 0U) || (new_frame == 0U)) break;

            if ((START_FLAG != 0U) && (dominant_blue_found != 0U)) {
                /* 蓝色目标最靠近小车时，先执行完整避让，再重新读取画面。 */
                g_secondary_lock_type = MEMU_SECONDARY_LOCK_NONE;
                if (dominant_blue_target.x > MEMU_BLUE_ESCAPE_X_MIDDLE) {
                    g_blue_escape_first_turn_deg = -MEMU_BLUE_ESCAPE_TURN_DEG;
                    g_blue_escape_return_turn_deg = MEMU_BLUE_ESCAPE_TURN_DEG;
                } else {
                    g_blue_escape_first_turn_deg = MEMU_BLUE_ESCAPE_TURN_DEG;
                    g_blue_escape_return_turn_deg = -MEMU_BLUE_ESCAPE_TURN_DEG;
                }
                if (Go_Line_mm(MEMU_BLUE_ESCAPE_MOVE_MM) == HAL_OK) {
                    g_rescue_state = RESCUE_BLUE_ESCAPE_FORWARD;
                } else {
                    MEMU_RescueFail();
                }
            } else if ((START_FLAG != 0U) &&
                (secondary_group_available != 0U) &&
                (search_target_available == 0U)) {
                /* 画面有可框目标但窗口内仍有冲突：锁定目标并微调隔离。 */
                if (MEMU_AdjustSecondaryTargetGroup(g_camera_targets,
                                                    camera_target_count) != HAL_OK) {
                    MEMU_RescueFail();
                }
            } else if (search_target_available == 0U) {
                /* 画面中没有允许框取的目标：开始缓慢原地转圈搜索。 */
                if (START_FLAG != 0U) {
                    g_secondary_lock_type = MEMU_SECONDARY_LOCK_NONE;
                }
                if (Drive_SpinContinuous(MEMU_SEARCH_SPIN_RPM) == HAL_OK) {
                    g_search_spin_start_tick = now;
                    g_rescue_state = RESCUE_SEARCH_SPIN;
                } else {
                    MEMU_RescueFail();
                }
            } else if (START_FLAG != 0U) {
                /* 第二轮起目标已进入指定窗口：先采样测距，再按平均值框取。 */
                g_secondary_lock_type = MEMU_SECONDARY_LOCK_NONE;
                if ((MEMU_FindSecondaryTarget(g_camera_targets,
                                              camera_target_count,
                                              &g_rescue_target) == 0U) ||
                    (MEMU_BeginDistanceSampling(&g_rescue_target) != HAL_OK)) {
                    MEMU_RescueFail();
                }
            } else {
                g_rescue_state = RESCUE_TRACKING;
                if (MEMU_AdjustToGreenTarget(&g_rescue_target,
                                              camera_target_count,
                                              green_target_count,
                                              first_green_x_first_adjust,
                                              band_target_count,
                                              frame_y_min,
                                              frame_y_max) != HAL_OK) {
                    MEMU_RescueFail();
                }
            }
            break;

        case RESCUE_SEARCH_SPIN:
            /*
             * 缓慢原地转圈搜索：边转边看，一旦出现可框目标就停车进跟踪；
             * 转满 SPIN_MAX_MS（约一圈多）还没有目标就停车报错。
             */
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
                break;
            }
            if ((new_frame != 0U) &&
                (((START_FLAG != 0U) &&
                  ((secondary_group_available != 0U) ||
                   (search_target_available != 0U))) ||
                 ((START_FLAG == 0U) && (search_target_available != 0U)))) {
                Drive_Stop();
                g_rescue_last_frame_sequence = CAM_FrameSequence;
                g_rescue_state = RESCUE_TRACKING;
                break;
            }
            if ((uint32_t)(now - g_search_spin_start_tick) >=
                MEMU_SEARCH_SPIN_MAX_MS) {
                Drive_Stop();
                MEMU_RescueFail();
            }
            break;

        case RESCUE_WAIT_TARGET_ADJUST:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                /* 每次转动或小步移动结束后，必须用停稳后的新帧重新判断。 */
                g_rescue_last_frame_sequence = CAM_FrameSequence;
                g_rescue_state = RESCUE_TRACKING;
            }
            break;

        case RESCUE_BLUE_ESCAPE_FORWARD:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                if (MEMU_TurnRelative(g_blue_escape_first_turn_deg) == HAL_OK) {
                    g_rescue_state = RESCUE_BLUE_ESCAPE_FIRST_TURN;
                } else {
                    MEMU_RescueFail();
                }
            }
            break;

        case RESCUE_BLUE_ESCAPE_FIRST_TURN:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                if (MEMU_MoveBackward(MEMU_BLUE_ESCAPE_MOVE_MM) == HAL_OK) {
                    g_rescue_state = RESCUE_BLUE_ESCAPE_FIRST_BACKWARD;
                } else {
                    MEMU_RescueFail();
                }
            }
            break;

        case RESCUE_BLUE_ESCAPE_FIRST_BACKWARD:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                if (MEMU_TurnRelative(g_blue_escape_return_turn_deg) == HAL_OK) {
                    g_rescue_state = RESCUE_BLUE_ESCAPE_RETURN_TURN;
                } else {
                    MEMU_RescueFail();
                }
            }
            break;

        case RESCUE_BLUE_ESCAPE_RETURN_TURN:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                if (MEMU_MoveBackward(MEMU_BLUE_ESCAPE_MOVE_MM) == HAL_OK) {
                    g_rescue_state = RESCUE_BLUE_ESCAPE_FINAL_BACKWARD;
                } else {
                    MEMU_RescueFail();
                }
            }
            break;

        case RESCUE_BLUE_ESCAPE_FINAL_BACKWARD:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                /* 避让结束后丢弃旧画面，回到第二轮目标搜索。 */
                g_rescue_last_frame_sequence = CAM_FrameSequence;
                g_rescue_state = RESCUE_SEARCH;
            }
            break;

        case RESCUE_WAIT_CAPTURE_DISTANCE:
            /*
             * 停车连续采样同一目标的测距：攒够 MEMU_CAPTURE_DISTANCE_SAMPLES
             * 帧，或到达帧数上限后，用去掉极值的平均值作为框取前进量。
             */
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
                break;
            }
            if (new_frame == 0U) break;

            g_capture_distance_frames++;
            {
                CAM_Target sample_target;

                if ((MEMU_FindSampleTarget(g_camera_targets,
                                           camera_target_count,
                                           &sample_target) != 0U) &&
                    (sample_target.distance_mm > 0) &&
                    (g_capture_distance_count <
                     (uint8_t)MEMU_CAPTURE_DISTANCE_SAMPLES)) {
                    g_capture_distance_samples[g_capture_distance_count] =
                        sample_target.distance_mm;
                    g_capture_distance_count++;
                }
            }

            if ((g_capture_distance_count >=
                 (uint8_t)MEMU_CAPTURE_DISTANCE_SAMPLES) ||
                (g_capture_distance_frames >=
                 (uint8_t)MEMU_CAPTURE_DISTANCE_MAX_FRAMES)) {
                int32_t distance_mm;
                int32_t forward_mm;
                int32_t approach_mm;

                /*
                 * 先对 5 个样本去极值求平均，再扣掉固定余量作为实际前进量。
                 * 一个有效样本都没有时用 -1 通知 StartCapture 退回固定值。
                 */
                distance_mm = MEMU_AverageTrimmedDistance();

                if ((distance_mm > (int32_t)MEMU_CAPTURE_LONG_DISTANCE_MM) &&
                    (g_capture_long_approach_done == 0U)) {
                    /*
                     * 物料还太远(>300mm)：框保持闭合，先直线前进
                     * "测得距离 − 300mm"，一步把距离拉到 300mm 附近；
                     * 到点后回到 TRACKING 用近距离画面重新对准，再测距抓取。
                     */
                    approach_mm = distance_mm -
                                  (int32_t)MEMU_CAPTURE_LONG_DISTANCE_MM;
                    g_capture_long_approach_done = 1U;
                    if (Go_Line_mm((float)approach_mm) == HAL_OK) {
                        g_rescue_state = RESCUE_WAIT_CAPTURE_APPROACH;
                    } else {
                        MEMU_RescueFail();
                    }
                    break;
                }

                /* 采样完成：直接进入"开框 → 按测距前进"的抓取动作。 */

                forward_mm = distance_mm;
                if (forward_mm > 0) {
                    forward_mm -= (int32_t)MEMU_CAPTURE_DISTANCE_OFFSET_MM;
                    if (forward_mm < 0) {
                        /* 已经比余量还近，原地开框即可。 */
                        forward_mm = 0;
                    }
                } else {
                    forward_mm = -1;
                }

                if (MEMU_StartCapture((float)forward_mm) != HAL_OK) {
                    MEMU_RescueFail();
                }
            }
            break;

        case RESCUE_WAIT_CAPTURE_APPROACH:
            /*
             * 远距离预前进结束（此时离物料约 300mm）：
             * 停车、清空旧样本，回到 TRACKING 用近距离画面**重新对准一次**，
             * 对准后会自动重新测距、再开框抓取。
             * 近距离对准能按比例减小残余偏角带来的末端横向偏移。
             */
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                Drive_Stop();
                MEMU_ResetCaptureDistance();
                g_rescue_last_frame_sequence = CAM_FrameSequence;
                g_rescue_state = RESCUE_TRACKING;
            }
            break;

        case RESCUE_WAIT_CAPTURE_FRAME_OPEN:
            /* 机械框张开(0°)后等伺服稳定，再按测距前进框住物体。 */
            if ((uint32_t)(now - g_rescue_servo_start_tick) >=
                MEMU_SERVO_SETTLE_MS) {
                if (Go_Line_mm(g_capture_forward_mm) == HAL_OK) {
                    g_rescue_state = RESCUE_WAIT_CAPTURE_FORWARD;
                } else {
                    MEMU_RescueFail();
                }
            }
            break;

        case RESCUE_WAIT_CAPTURE_FORWARD:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                /*
                 * 框取推进到位：闭框和镜头下降两个舵机同时下发，
                 * 两路并行动作，等一个到位时间就够，省掉一次 500ms 等待。
                 */
                Drive_Stop();
                if ((Servo_SetAngle(2U,
                                    MEMU_CAPTURE_FRAME_CLOSE_DEG) != HAL_OK) ||
                    (Servo_SetAngle(MEMU_CAMERA_Y_SERVO_INDEX,
                                    MEMU_CAMERA_Y_INSPECTION_DEG) != HAL_OK)) {
                    MEMU_RescueFail();
                } else {
                    g_rescue_servo_start_tick = now;
                    g_rescue_state = RESCUE_WAIT_FRAME_CLOSE;
                }
            }
            break;

        case RESCUE_WAIT_FRAME_CLOSE:
            /* 闭框与镜头下降并行，等两路舵机都到位。 */
            if ((uint32_t)(now - g_rescue_servo_start_tick) >=
                MEMU_SERVO_SETTLE_MS) {
                /*
                 * 丢弃动作期间的画面，复检只使用 40° 停稳后的新帧；
                 * 同时清空复检计数（含抓偏计数）。
                 */
                g_capture_frame_lock = 0U;
                g_rescue_last_frame_sequence = CAM_FrameSequence;
                g_inspection_frame_count = 0U;
                g_inspection_success_count = 0U;
                g_inspection_orange_success_count = 0U;
                g_inspection_misplaced_count = 0U;
                g_reject_blue_behind = 0U;
                g_rescue_state = RESCUE_WAIT_CAMERA_INSPECTION;
            }
            break;

        case RESCUE_WAIT_CAMERA_INSPECTION:
            if (new_frame != 0U) {
                g_inspection_frame_count++;
                if ((inspection_blue_found != 0U) &&
                    (inspection_non_blue_found != 0U) &&
                    (inspection_max_blue_y < inspection_max_non_blue_y)) {
                    /* 蓝色位于其他物资上方，复检失败后执行额外脱离动作。 */
                    g_reject_blue_behind = 1U;
                }
                if (START_FLAG == 0U) {
                    inspection_success = (uint8_t)(
                        (inspection_target_count == 1U) &&
                        (inspection_green_count == 1U));
                } else {
                    /* 第二轮及以后按复检窗口统计组合，但画面中任意蓝色都判失败。 */
                    inspection_success = MEMU_IsAllowedTargetGroup(
                        inspection_target_count,
                        inspection_green_count,
                        inspection_orange_count,
                        inspection_black_count,
                        inspection_blue_count);
                    if (frame_blue_count != 0U) {
                        inspection_success = 0U;
                    }
                }

                if (inspection_success != 0U) {
                    if (inspection_center_count == 0U) {
                        /*
                         * 类别和数量都对得上，但物料没有落在框中心：
                         * 判这一帧抓偏，不计成功，并累计抓偏帧数。
                         */
                        inspection_success = 0U;
                        g_inspection_misplaced_count++;
                    }
                }

                if (inspection_success != 0U) {
                    g_inspection_success_count++;
                    /* 成功帧里带橙色(伤员)的帧数，供最终判定类别用。 */
                    if (inspection_orange_count != 0U) {
                        g_inspection_orange_success_count++;
                    }
                }

                if (g_inspection_success_count >=
                    MEMU_INSPECTION_REQUIRED_FRAMES) {
                    /*
                     * 按多数确定框内物资类别：
                     * 橙色(伤员救援物料)多数 → 去放置区地点 2；
                     * 绿色(普通)/黑色(核心)      → 去放置区地点 1。
                     * 首轮只接受绿色，这里自然判为普通物料。
                     */
                    g_captured_is_casualty = (uint8_t)(
                        (uint16_t)g_inspection_orange_success_count * 2U >
                        (uint16_t)g_inspection_success_count);
                    /* 本次抓取成功，抓偏修正次数清零，下一轮重新计数。 */
                    g_misplaced_retry_count = 0U;
                    /* 复检成功：机械框保持夹紧，直接切到场地模式（发 CHANGDI）。 */
                    g_rescue_state = RESCUE_START_FIELD_NAVIGATION;
                } else if (g_inspection_misplaced_count >=
                           MEMU_INSPECTION_MISPLACED_LIMIT) {
                    /*
                     * 只是抓偏（物料在框里但不在中心）：轻量修正重抓——
                     * 开框 + 镜头回搜索角 → 后退一小段 → 重新对准再抓，
                     * 不走"后退 200 + 重新搜索"的整套流程。
                     */
                    if (g_misplaced_retry_count < MEMU_MISPLACED_RETRY_MAX) {
                        if ((Servo_SetAngle(2U,
                                            MEMU_CONFIRM_FRAME_OPEN_DEG) != HAL_OK) ||
                            (Servo_SetAngle(MEMU_CAMERA_Y_SERVO_INDEX,
                                            MEMU_CAMERA_Y_SEARCH_DEG) != HAL_OK)) {
                            MEMU_RescueFail();
                        } else {
                            g_misplaced_retry_count++;
                            g_rescue_servo_start_tick = now;
                            g_rescue_state = RESCUE_WAIT_MISPLACED_RESET;
                        }
                    } else if (Servo_SetAngle(2U,
                                              MEMU_CONFIRM_FRAME_OPEN_DEG) == HAL_OK) {
                        /* 修正次数用完仍然偏：退回原来的重 reject 流程。 */
                        g_rescue_servo_start_tick = now;
                        g_rescue_state = RESCUE_WAIT_REJECT_FRAME_OPEN;
                    } else {
                        MEMU_RescueFail();
                    }
                } else if ((g_inspection_frame_count >=
                            MEMU_INSPECTION_MAX_FRAMES) &&
                           (Servo_SetAngle(2U,
                                           MEMU_CONFIRM_FRAME_OPEN_DEG) == HAL_OK)) {
                    /*
                     * 复检内容不对（不是抓偏）：张开机械框后后退，
                     * 不必等满 10 帧，早失败早重试。
                     */
                    g_rescue_servo_start_tick = now;
                    g_rescue_state = RESCUE_WAIT_REJECT_FRAME_OPEN;
                } else if (g_inspection_frame_count >=
                           MEMU_INSPECTION_MAX_FRAMES) {
                    MEMU_RescueFail();
                }
            }
            break;

        case RESCUE_WAIT_CONFIRM_FRAME_OPEN:
            if ((uint32_t)(now - g_rescue_servo_start_tick) >=
                MEMU_CONFIRM_FRAME_OPEN_HOLD_MS) {
                if (Servo_SetAngle(2U, MEMU_CAPTURE_FRAME_CLOSE_DEG) == HAL_OK) {
                    g_rescue_state = RESCUE_START_FIELD_NAVIGATION;
                } else {
                    MEMU_RescueFail();
                }
            }
            break;

        case RESCUE_START_FIELD_NAVIGATION:
            /* 机械框保持夹紧，发 CHANGDI 切换场地识别，随后立即进入放置区导航。 */
            if (CAM_SendCommand(MEMU_CAPTURED_COMMAND) == HAL_OK) {
                /* 场地模式改用 (t,x,y,line) 单目标帧，由 CAM_GetColorTarget() 解析。 */
                CAM_SetReceiveMode(CAM_RECEIVE_COLOR_TARGET);
                MEMU_ResetFieldVision();
                /* 进入 CHANGDI 场地阶段后，所有直线移动固定为 80 RPM。 */
                Drive_SetForwardSpeed(MEMU_FIELD_CRUISE_RPM);
                if (Servo_SetAngle(MEMU_CAMERA_Y_SERVO_INDEX,
                                   MEMU_CAMERA_Y_FIELD_DEG) == HAL_OK) {
                    g_rescue_state = RESCUE_FIELD_NAVIGATION;
                } else {
                    MEMU_RescueFail();
                }
            } else {
                MEMU_RescueFail();
            }
            break;

        case RESCUE_FIELD_NAVIGATION:
            /*
             * 放置区导航：用当前场地坐标与放置区地点 1 的连线方位角作为航向，
             * 直接下发 Drive_GoTo_Angle 前往该点，到达后本状态结束。
             */
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
                break;
            }
            if (Drive_GetState() == DRIVE_STATE_IDLE) {
                /*
                 * 进入本状态后的第一拍：按框内物资类别选放置区地点，
                 * 再用当前坐标与该地点的连线方位角作为航向下发导航。
                 */
                field_target_x_mm = (g_captured_is_casualty != 0U) ?
                                    MEMU_FIELD_PLACE2_X_MM :
                                    MEMU_FIELD_PLACE1_X_MM;
                field_target_y_mm = (g_captured_is_casualty != 0U) ?
                                    MEMU_FIELD_PLACE2_Y_MM :
                                    MEMU_FIELD_PLACE1_Y_MM;
                field_pose = Drive_GetPose();
                field_heading_deg = atan2f(field_target_y_mm - field_pose.y_mm,
                                           field_target_x_mm - field_pose.x_mm) *
                                    MEMU_DEG_PER_RAD;
                if (Drive_GoTo_Angle(field_target_x_mm,
                                     field_target_y_mm,
                                     field_heading_deg, 0U,
                                     field_heading_deg) != HAL_OK) {
                    MEMU_RescueFail();
                }
                break;
            }
            if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                /*
                 * 先停车把 Drive 状态复位成 IDLE，
                 * 下一个状态用它作为“还没下发转向”的首拍标志。
                 */
                Drive_Stop();
                g_rescue_state = RESCUE_FIELD_ALIGN_POSTURE;
            }
            break;

        case RESCUE_FIELD_ALIGN_POSTURE:
            /* 放置区摆正姿态：只做一件事，用航向 PID 把车头修正到 -90°。 */
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
                break;
            }
            if (Drive_GetState() == DRIVE_STATE_IDLE) {
                if (Go_mm(0.0f, MEMU_FINAL_HEADING_DEG) != HAL_OK) {
                    MEMU_RescueFail();
                }
                break;
            }
            if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                /*
                 * 摆正完成：不再停车收尾，直接交给 FINAL_HEADING 状态，
                 * 由它在下一拍停车并把状态机切入视觉纠偏(APPROACH)，
                 * 纠偏到位后依次执行开框 -> 前进 -> 后退 -> 闭合。
                 */
                g_rescue_state = RESCUE_WAIT_FINAL_HEADING;
            }
            break;

        case RESCUE_WAIT_REJECT_FRAME_OPEN:
            if ((uint32_t)(now - g_rescue_servo_start_tick) >=
                MEMU_SERVO_SETTLE_MS) {
                if (MEMU_MoveBackward(MEMU_REJECT_BACKWARD_MM) == HAL_OK) {
                    g_rescue_state = RESCUE_WAIT_REJECT_BACKWARD;
                } else {
                    MEMU_RescueFail();
                }
            }
            break;

        case RESCUE_WAIT_REJECT_BACKWARD:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                /*
                 * 退够了：先把机械框闭合(50°)，等舵机到位后再往前撞，
                 * 用刚性框口把卡住的物料顶出去。
                 */
                if (Servo_SetAngle(2U,
                                   MEMU_CAPTURE_FRAME_CLOSE_DEG) == HAL_OK) {
                    g_rescue_servo_start_tick = now;
                    g_rescue_state = RESCUE_WAIT_REJECT_KNOCK_PREP;
                } else {
                    MEMU_RescueFail();
                }
            }
            break;

        case RESCUE_WAIT_REJECT_KNOCK_PREP:
            /* 等框闭合到位，再用闭框状态往前撞。 */
            if ((uint32_t)(now - g_rescue_servo_start_tick) >=
                MEMU_SERVO_SETTLE_MS) {
                if (Go_Line_mm(MEMU_REJECT_KNOCK_MM) == HAL_OK) {
                    g_rescue_state = RESCUE_WAIT_REJECT_KNOCK;
                } else {
                    MEMU_RescueFail();
                }
            }
            break;

        case RESCUE_WAIT_REJECT_KNOCK:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                /*
                 * 撞开完成：把"远距离预前进"的机会还回去（重新搜索后距离可能又变远），
                 * 首轮恢复15°、第二轮及以后恢复40°，摄像头回搜索角。
                 */
                g_capture_long_approach_done = 0U;
                if ((Servo_SetAngle(2U,
                                    (START_FLAG != 0U) ?
                                    MEMU_SECONDARY_FRAME_RETURN_DEG :
                                    MEMU_REJECT_FRAME_RETURN_DEG) == HAL_OK) &&
                    (Servo_SetAngle(MEMU_CAMERA_Y_SERVO_INDEX,
                                    MEMU_CAMERA_Y_SEARCH_DEG) == HAL_OK)) {
                    g_rescue_servo_start_tick = now;
                    g_rescue_state = RESCUE_WAIT_REJECT_FRAME_RETURN;
                } else {
                    MEMU_RescueFail();
                }
            }
            break;

        case RESCUE_WAIT_REJECT_FRAME_RETURN:
            if ((uint32_t)(now - g_rescue_servo_start_tick) >=
                MEMU_SERVO_SETTLE_MS) {
                if (g_reject_blue_behind != 0U) {
                    /* 已后退 200mm + 前撞 250mm，再前进 180mm 并左转绕开蓝色。 */
                    if (Go_Line_mm(MEMU_REJECT_BLUE_FORWARD_MM) == HAL_OK) {
                        g_rescue_state = RESCUE_WAIT_REJECT_BLUE_FORWARD;
                    } else {
                        MEMU_RescueFail();
                    }
                } else {
                    /* 普通复检失败只需等待一帧新数据重新搜索。 */
                    g_rescue_last_frame_sequence = CAM_FrameSequence;
                    g_rescue_state = RESCUE_SEARCH;
                }
            }
            break;

        case RESCUE_WAIT_REJECT_BLUE_FORWARD:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                if (MEMU_TurnRelative(MEMU_REJECT_BLUE_LEFT_TURN_DEG) == HAL_OK) {
                    g_rescue_state = RESCUE_WAIT_REJECT_BLUE_LEFT_TURN;
                } else {
                    MEMU_RescueFail();
                }
            }
            break;

        case RESCUE_WAIT_REJECT_BLUE_LEFT_TURN:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                g_reject_blue_behind = 0U;
                g_rescue_last_frame_sequence = CAM_FrameSequence;
                g_rescue_state = RESCUE_SEARCH;
            }
            break;

        case RESCUE_WAIT_MISPLACED_RESET:
            /*
             * 抓偏轻量修正：开框(0°) + 镜头回搜索角已同时下发，
             * 等舵机到位后原地后退一小段，把物料重新让进视野再对准。
             */
            if ((uint32_t)(now - g_rescue_servo_start_tick) >=
                MEMU_SERVO_SETTLE_MS) {
                if (MEMU_MoveBackward(MEMU_MISPLACED_BACKOFF_MM) == HAL_OK) {
                    g_rescue_state = RESCUE_WAIT_MISPLACED_BACKOFF;
                } else {
                    MEMU_RescueFail();
                }
            }
            break;

        case RESCUE_WAIT_MISPLACED_BACKOFF:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                /*
                 * 后退到位：框恢复闭合姿态，并把"远距离预前进"的机会还回去
                 * （退过之后距离必然又变远），然后回 TRACKING 重新对准抓取。
                 */
                Drive_Stop();
                g_capture_long_approach_done = 0U;
                if (Servo_SetAngle(2U,
                                   MEMU_CAPTURE_FRAME_CLOSE_DEG) != HAL_OK) {
                    MEMU_RescueFail();
                    break;
                }
                g_rescue_last_frame_sequence = CAM_FrameSequence;
                g_rescue_state = RESCUE_TRACKING;
            }
            break;

        case RESCUE_WAIT_FINAL_HEADING:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                Drive_Stop();
                g_field_approach_start_tick = now;
                g_rescue_last_frame_sequence = CAM_FrameSequence;
                g_rescue_state = RESCUE_FIELD_APPROACH;
            }
            break;

        case RESCUE_FIELD_APPROACH:
            /* 机械框保持闭合，边前进边按紫色框水平偏差做视觉纠偏。 */
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
                break;
            }
            if ((uint32_t)(now - g_field_approach_start_tick) >=
                MEMU_FIELD_APPROACH_TIMEOUT_MS) {
                /* 超时仍未到达物料区：停车报错，避免一路开到场地边。 */
                Drive_Stop();
                MEMU_RescueFail();
                break;
            }
            if (new_frame == 0U) break;

            field_steer_rpm = MEMU_FieldSteerRpm(purple_found, purple_x);

            if ((purple_found != 0U) &&
                (purple_y >= MEMU_FIELD_PURPLE_Y_MIN)) {
                /* 物料区已到位：停车、开框，等舵机走完再推进。 */
                Drive_Stop();
                if (Servo_SetAngle(2U,
                                   MEMU_CONFIRM_FRAME_OPEN_DEG) == HAL_OK) {
                    g_rescue_servo_start_tick = now;
                    g_rescue_state = RESCUE_FIELD_DROP_FRAME_OPEN;
                } else {
                    MEMU_RescueFail();
                }
                break;
            }

            /* 视觉纠偏巡航 50 RPM，快到物料区降到 25 RPM，避免冲过判定点。 */
            field_forward_rpm = ((purple_found != 0U) &&
                                 (purple_y >= MEMU_FIELD_PURPLE_SLOW_Y_MIN)) ?
                                MEMU_FIELD_SLOW_RPM : MEMU_FIELD_APPROACH_RPM;
            if (Drive_ForwardSteer(field_forward_rpm,
                                   field_steer_rpm) != HAL_OK) {
                MEMU_RescueFail();
            }
            break;

        case RESCUE_FIELD_DROP_FRAME_OPEN:
            if ((uint32_t)(now - g_rescue_servo_start_tick) >=
                MEMU_SERVO_SETTLE_MS) {
                /* 机械框已张开，沿当前朝向前进 50 mm，把物资推进投放点。 */
                field_pose = Drive_GetPose();
                if (Go_mm(MEMU_FIELD_PUSH_FORWARD_MM,
                          field_pose.heading_deg) == HAL_OK) {
                    g_rescue_state = RESCUE_FIELD_PUSH_FORWARD;
                } else {
                    MEMU_RescueFail();
                }
            }
            break;

        case RESCUE_FIELD_PUSH_FORWARD:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                /* 第一轮投放完成，之后按后续轮次的规则搜索物资。 */
                START_FLAG = 1U;
                if (MEMU_MoveBackward(MEMU_FIELD_BACK_OFF_MM) == HAL_OK) {
                    g_rescue_state = RESCUE_FIELD_BACK_OFF;
                } else {
                    MEMU_RescueFail();
                }
            }
            break;

        case RESCUE_FIELD_BACK_OFF:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                /* 离开投放点后闭合机械框，再倒车撤退。 */
                if (Servo_SetAngle(2U,
                                   MEMU_CAPTURE_FRAME_CLOSE_DEG) != HAL_OK) {
                    MEMU_RescueFail();
                } else if (MEMU_MoveBackward(MEMU_FIELD_RETREAT_MM) == HAL_OK) {
                    g_rescue_state = RESCUE_FIELD_RETREAT;
                } else {
                    MEMU_RescueFail();
                }
            }
            break;

        case RESCUE_FIELD_RETREAT:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                Drive_Stop();
                /* 撤退到位后通知摄像头恢复物资识别，并切回目标解析模式。 */
                if (CAM_SendCommand(MEMU_CAMERA_START_COMMAND) != HAL_OK) {
                    MEMU_RescueFail();
                    break;
                }
                CAM_SetReceiveMode(CAM_RECEIVE_TARGET_LIST);
                Drive_SetForwardSpeed(0.0f);
                g_secondary_lock_type = MEMU_SECONDARY_LOCK_NONE;
                /* 新一轮抓取：远距离预前进与抓偏修正的机会都重新给一次。 */
                g_capture_long_approach_done = 0U;
                g_misplaced_retry_count = 0U;
                if (Servo_SetAngle(MEMU_CAMERA_Y_SERVO_INDEX,
                                   MEMU_CAMERA_Y_SEARCH_DEG) != HAL_OK) {
                    MEMU_RescueFail();
                    break;
                }
                if (Servo_SetAngle(2U,
                                   MEMU_FIELD_RETURN_FRAME_DEG) != HAL_OK) {
                    MEMU_RescueFail();
                    break;
                }
                /*
                 * 只转身不前进：车头转到 90° 后直接进 SEARCH，
                 * 由 SEARCH 的缓慢转圈去寻找下一件物料。
                 */
                if (Go_mm(0.0f,
                          MEMU_SECONDARY_RESTART_HEADING_DEG) == HAL_OK) {
                    g_rescue_state = RESCUE_WAIT_RESTART_HEADING;
                } else {
                    MEMU_RescueFail();
                }
            }
            break;

        case RESCUE_WAIT_RESTART_HEADING:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                g_rescue_last_frame_sequence = CAM_FrameSequence;
                g_rescue_state = RESCUE_SEARCH;
            }
            break;

        case RESCUE_STOPPED:
            break;

        case RESCUE_ERROR:
        default:
            break;
    }
}
