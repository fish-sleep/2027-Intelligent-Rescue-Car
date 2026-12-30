#include "Menu.h"

#include "CAM.h"
#include "Car_drive.h"
#include "servo.h"

#include <math.h>
#include <string.h>

typedef enum {
    RESCUE_WAIT_START_CENTER = 0,
    RESCUE_WAIT_START_CLAW,
    RESCUE_SEARCH,
    RESCUE_SEARCH_SPIN,           /* 找不到目标时缓慢原地转圈。 */
    RESCUE_TRACKING,
    RESCUE_WAIT_TARGET_ADJUST,
    RESCUE_BLUE_KNOCK_PREP,       /* 蓝色撞开：夹爪合拢到位。 */
    RESCUE_BLUE_KNOCK_FORWARD,    /* 蓝色撞开：按测距前进把蓝色顶开。 */
    RESCUE_WAIT_CAPTURE_CLAW_OPEN,
    RESCUE_WAIT_CAPTURE_DISTANCE,
    RESCUE_WAIT_CAPTURE_APPROACH, /* 远距离预前进到 300mm 后回 TRACKING 重新对准。 */
    RESCUE_WAIT_CAPTURE_FORWARD,
    RESCUE_WAIT_CLAW_CLOSE,       /* 抓取到位后直接合爪并等待稳定。 */
    RESCUE_WAIT_INSPECTION_BACKOFF,/* 合爪后先后退100mm，再低头复检。 */
    RESCUE_WAIT_INSPECTION_LOWER, /* 后退停车后再低头到复检角并等待稳定。 */
    RESCUE_WAIT_INSPECTION_DELAY, /* 低头到位后再延时，丢弃旧帧，只用最新画面复检。 */
    RESCUE_WAIT_CAMERA_INSPECTION,
    RESCUE_WAIT_CONFIRM_CLAW_OPEN,
    RESCUE_FIELD_TURN_TO_PLACE,    /* 复检后里程计定点导航到投放区前方中点，再摆正到 -90°。 */
    RESCUE_START_FIELD_NAVIGATION,
    RESCUE_FIELD_WAIT_BLACK_LINE,  /* 切场地模式后等待左右投放区/黑线视觉帧。 */
    RESCUE_FIELD_ODOM_APPROACH,    /* 旧流程保留：当前不再进入。 */
    RESCUE_FIELD_WAIT_BLACK_STOP,  /* 旧流程保留：当前不再进入。 */
    RESCUE_WAIT_REJECT_CLAW_OPEN,
    RESCUE_WAIT_REJECT_BACKWARD,
    RESCUE_WAIT_REJECT_KNOCK_PREP,/* 复检失败：先合爪，等舵机到位再前撞。 */
    RESCUE_WAIT_REJECT_KNOCK,     /* 复检失败：用合拢的夹爪往前撞把物料顶出去。 */
    RESCUE_WAIT_REJECT_CLAW_RETURN,
    RESCUE_FIELD_APPROACH,        /* 视觉伺服靠近，到 y 阈值后直接投放。 */
    RESCUE_FIELD_ALIGN_X,         /* 旧流程保留：当前不再进入。 */
    RESCUE_FIELD_DELIVER_TURN1,   /* 旧多段投放保留：当前不再进入。 */
    RESCUE_FIELD_DELIVER_STRAIGHT1,/* 旧多段投放保留：当前不再进入。 */
    RESCUE_FIELD_DELIVER_TURN2,   /* 旧多段投放保留：当前不再进入。 */
    RESCUE_FIELD_DELIVER_STRAIGHT2,/* 旧多段投放保留：当前不再进入。 */
    RESCUE_FIELD_DELIVER_PUSHER_UP,/* 开爪后抬起推台并等待到位。 */
    RESCUE_FIELD_DELIVER_PUSH,    /* 沿当前车头方向往前推进80mm。 */
    RESCUE_FIELD_DELIVER_CLAW_OPEN,/* 到达投放区后直接大开爪。 */
    RESCUE_FIELD_BACK_OFF,        /* 推进后后退，放下推台、合起夹爪。 */
    RESCUE_FIELD_RETREAT,         /* 投放完成，校准位姿并切回物资识别。 */
    RESCUE_WAIT_RESTART_HEADING,
    RESCUE_STOPPED,
    RESCUE_ERROR
} MEMU_RescueState;

#define MEMU_GREEN_TARGET_TYPE             (1U)
#define MEMU_ORANGE_TARGET_TYPE            (2U)
#define MEMU_BLACK_TARGET_TYPE             (3U)
#define MEMU_BLUE_TARGET_TYPE              (4U)
/* 第二轮可接受窗口：X 260～330（与视觉伺服第二轮窗口一致）。 */
#define MEMU_SECONDARY_X_MIN               (260)
#define MEMU_SECONDARY_X_MAX               (330)
#define MEMU_SECONDARY_Y_MIN               (260)
#define MEMU_SECONDARY_Y_MAX               (330)
#define MEMU_SECONDARY_LOCK_NONE            (0U)
#define MEMU_SECONDARY_LOCK_ORANGE          (1U)
#define MEMU_SECONDARY_LOCK_GREEN           (2U)
#define MEMU_MULTI_TARGET_Y_MIN            (220)
#define MEMU_MULTI_TARGET_Y_MAX            (310)
/* 首轮可接受窗口：X 290～320（区间中心 305，与视觉伺服纠偏中心一致）。 */
#define MEMU_FIRST_GREEN_X_MIN             (290)
#define MEMU_FIRST_GREEN_X_MAX             (320)
/*
 * 选目标时的同档容差（先 x 后 y）：
 * 先选 x 离画面中心 310 最近（x 误差最小）的目标；
 * 与最小 x 误差相差不超过这个值的视为同一档，档内再选 y 最大（离车最近）的。
 */
#define MEMU_GREEN_X_TIE_PX                (20)
/* 图像尺寸用于串口坐标合法性检查；中线按实车标定值 310 使用。 */
#define MEMU_IMAGE_WIDTH                   (640)
#define MEMU_IMAGE_HEIGHT                  (480)
#define MEMU_IMAGE_CENTER_X                (310)
#define MEMU_GREEN_ALIGN_STEP_DEG          (5.0f)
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
/*
 * 搜索：找不到目标时不再一次转 15° 再停下判断，而是原地连续转圈。
 * 轮速 15 rpm ≈ 44.6°/s，转一圈约 8 s；转满 SPIN_MAX_MS 还没有目标就报错，
 * 避免一直原地转。负号表示航向角减小（与原来固定 -15° 的方向一致）。
 */
#define MEMU_SEARCH_SPIN_RPM               (-15.0f)
#define MEMU_SEARCH_SPIN_MAX_MS            (22000U)
#define MEMU_APPROACH_MIN_STEP_MM          (30.0f)
#define MEMU_CAPTURE_FORWARD_MM            (100.0f)
/*
 * 开爪后的前进量改由摄像头对目标的测距决定：
 * 测距为 0（未知）时退回 MEMU_CAPTURE_FINAL_FORWARD_MM。
 * 测距超过 MEMU_CAPTURE_LONG_DISTANCE_MM 的情况已被下面的"预前进 + 近距离重新对准"处理掉，
 * 所以开爪后的前进量不会超过 300mm，不再需要单独的上限截断。
 */
#define MEMU_CAPTURE_FINAL_FORWARD_MM      (120.0f)
/*
 * 远距离抓取：测出的物料距离超过 MEMU_CAPTURE_LONG_DISTANCE_MM(300mm) 时，
 * 夹爪保持合拢先直线前进"测距 − 300mm"，一步把距离拉到 300mm 附近，
 * 然后回到 TRACKING 用近距离画面重新对准一次，再重新测距、开爪抓取。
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
 * 平均测距后扣掉的余量：夹爪本身有厚度，停在测得距离再往前补偿，
 * 当前为 80mm，宏定义方便不同车模进行标定。
 */
#define MEMU_CAPTURE_DISTANCE_OFFSET_MM    (80.0f)
/*
 * ===== 抓取前的近距离孤立度（防止把旁边物料一起夹进来） =====
 * 近距离孤立度：测距采样时用"测距 + 图像 x"把物料换算到相机横向平面(mm)，
 *   目标与最近其它物料的 mm 距离 < 夹爪半宽 + 余量 就判为"不孤立"（会带进旁边料）。
 *   夹爪宽度、余量按实车实测改。
 */
#define MEMU_CLAW_MOUTH_WIDTH_MM           (120.0f)  /* 夹爪有效夹持宽度(实测) */
#define MEMU_ISOLATE_MARGIN_MM             (20.0f)
#define MEMU_NEAR_ISOLATE_MIN_MM           (((MEMU_CLAW_MOUTH_WIDTH_MM) / 2.0f) + \
                                            (MEMU_ISOLATE_MARGIN_MM))
#define MEMU_CAMERA_FOCAL_PX               (708.5f)  /* 相机等效焦距(px, 与 distance.py 一致) */
#define MEMU_NEAR_ISOLATE_RETRY_MAX        (2U)      /* 不孤立最多退回重试几次，之后硬抓 */
/* 合爪后先夹紧后退100mm，停车后再低头复检。 */
#define MEMU_INSPECTION_BACKOFF_MM         (100.0f)
/*
 * 蓝色处理：不对蓝色做对准/避让，只在"蓝色中心与某个物料目标中心足够近"
 * 且这对目标里较近的一个已经够近（y >= MEMU_BLUE_KNOCK_MIN_Y）时，
 * 按测得距离前进把它撞开（与复检失败的"后退100+固定前撞150"撞开动作组分开）。
 * 中心点像素距离阈值 MEMU_BLUE_NEAR_PX；每轮最多撞 MEMU_BLUE_KNOCK_MAX 次。
 */
#define MEMU_BLUE_NEAR_PX                  (60)
#define MEMU_BLUE_KNOCK_MAX                (3U)
#define MEMU_BLUE_KNOCK_MIN_Y              (240)
#define MEMU_BLUE_KNOCK_GAP_MM             (40.0f)
#define MEMU_BLUE_KNOCK_DEFAULT_MM         (150.0f)
#define MEMU_BLUE_KNOCK_MIN_FORWARD_MM     (80.0f)
#define MEMU_BLUE_KNOCK_MAX_FORWARD_MM     (400.0f)
#define MEMU_SERVO_SETTLE_MS               (500U)
#define MEMU_ADJUST_SETTLE_MS              (100U)
/* 合爪完成后额外等待一段时间再开始复检，只使用之后到达的新帧，避免旧画面误判。 */
#define MEMU_INSPECTION_DELAY_MS           (200U)
#define MEMU_INSPECTION_MAX_FRAMES         (10U)
#define MEMU_INSPECTION_REQUIRED_FRAMES    (5U)
/* 摄像头俯仰角度宏已统一挪到 main.h 的"舵机角度调试区"（MAIN_CAMERA_Y_*）。 */
#define MEMU_CONFIRM_CLAW_OPEN_HOLD_MS     (200U)
#define MEMU_REJECT_BACKWARD_MM             (100.0f)
/*
 * 复检失败动作组：大开爪 → 后退 100mm → **合爪后再往前撞一段** →
 * 夹爪回合爪姿态、镜头回搜索角 → 重新搜索。
 * 往前撞这一段用合拢的夹爪把卡在爪口/爪下的物料顶出去，
 * 避免下一次又抓到同一块。
 */
#define MEMU_REJECT_KNOCK_MM                (150.0f)
#define MEMU_SECONDARY_RESTART_HEADING_DEG  (90.0f)
#define MEMU_FINAL_HEADING_DEG             (-90.0f)
/*
 * 两个投放区的场地坐标(mm)：
 *   区域1(t=11，黑线左侧)放绿色/黑色物料；
 *   区域2(t=12，黑线右侧)放橙色物料。
 * 复检后用当前全局位姿与选中的投放区坐标计算方位角，
 * 先原地掉头朝向投放区，再由视觉纠偏接近并用这两个坐标做投放后校准。
 */
#define MEMU_FIELD_PLACE1_X_MM             (1450.0f)
#define MEMU_FIELD_PLACE1_Y_MM             (500.0f)
#define MEMU_FIELD_PLACE2_X_MM             (1750.0f)
#define MEMU_FIELD_PLACE2_Y_MM             (500.0f)
/* 复检后先用里程计导航到投放区前方的共同中点，再摆正到 -90°。 */
#define MEMU_FIELD_NAV_X_MM                (1600.0f)
#define MEMU_FIELD_NAV_Y_MM                (800.0f)
#define MEMU_DEG_PER_RAD                   (57.29577951308232f)
/*
 * 场地模式帧格式 (t,x,y,line)，新模式一帧同时给左右两个投放区：
 *   (11,xL,yL,0,12,xR,yR,0) —— t=11 = 区域1（黑线左侧，放绿/黑物料），
 *                              t=12 = 区域2（黑线右侧，放橙色物料）。
 * 本轮要投哪个区由物料的类别决定：橙(伤员) → 区域2，绿/黑 → 区域1。
 * 帧类型常量直接使用 CAM.h 的 CAM_COLOR_ZONE1/CAM_COLOR_ZONE2/CAM_COLOR_BLACK_LEGACY。
 */
/* 区域信息不是每帧都有，最近一次检测结果在该时间内继续有效。 */
#define MEMU_FIELD_HOLD_MS                 (500U)

/*
 * 视觉伺服接近：投放区（红色框）中心与画面中线的偏差换算成差速纠偏量。
 * 画面 x 增大表示目标在右侧，此时正转（航向角增大）让车头追过去；
 * 若摄像头画面左右镜像，把 MEMU_FIELD_STEER_SIGN 改成 -1.0f。
 * 画面中心使用 MEMU_IMAGE_CENTER_X（当前按实车标定为 310）。
 */
#define MEMU_FIELD_STEER_SIGN              (1.0f)
#define MEMU_FIELD_STEER_DEADBAND_PX       (12)
/*
 * 单一视觉差速引导：黑线 x 误差直接换算成差速纠偏量。
 * 不叠加航向串级 PID，保持简单稳定的视觉引导。
 */
#define MEMU_FIELD_STEER_GAIN_RPM_PER_PX   (0.10f)
#define MEMU_FIELD_STEER_MAX_RPM           (10.0f)
/* 黑线 x 一阶低通系数：新值占 alpha，旧值占 1-alpha；越小越平滑、滞后越大。 */
#define MEMU_FIELD_BLACK_X_FILTER_ALPHA    (0.35f)

/*
 * 远距离视觉靠近到 y>=180 停车，然后做黑线归中：
 *   1) 摆正车身到 -90°；
 *   2) 测黑线 x 与 320 的偏差；
 *   3) 黑线在左：转180° → 按偏差比例前进 → 转回-90°；
 *      黑线在右：转0°   → 按偏差比例前进 → 转回-90°；
 *   4) 重新测黑线偏差，直到 |x-320|<=20px。
 */
#define MEMU_FIELD_ALIGN_Y_MIN             (180)
/* 视觉伺服靠近投放区的到达阈值；到达后不再摆正车身，直接执行投放动作。 */
#define MEMU_FIELD_APPROACH_STOP_Y_MIN     (330)
/* 视觉靠近 y 值一阶低通，抑制帧间抖动；连续多帧达到阈值才停车。 */
#define MEMU_FIELD_APPROACH_Y_FILTER_ALPHA (0.35f)
/* 低通后的 y 每 10 个取一组，去掉最大 2 个、最小 2 个，剩下 6 个取均值。 */
#define MEMU_FIELD_APPROACH_Y_WINDOW_SIZE  (10U)
#define MEMU_FIELD_APPROACH_Y_CONFIRM_FRAMES (5U)
#define MEMU_FIELD_ALIGN_TOL_PX            (40.0f)
#define MEMU_FIELD_ALIGN_LEFT_HEADING_DEG  (180.0f)
#define MEMU_FIELD_ALIGN_RIGHT_HEADING_DEG (0.0f)
/* 偏差像素转横移距离的比例系数，需按实车相机/高度标定。 */
#define MEMU_FIELD_ALIGN_SHIFT_MM_PER_PX   (0.7f)
#define MEMU_FIELD_ALIGN_STOP_SETTLE_MS    (200U)
/* 切场地模式后等待黑线数据的宽限时间；超时仍无黑线则先用里程计靠近。 */
#define MEMU_FIELD_BLACK_WAIT_MS           (500U)
/* 无黑线时里程计靠近的目标 y，放在投放区前方；可按场地实测调整。 */
#define MEMU_FIELD_ODOM_APPROACH_Y_MM      (800.0f)


#define MEMU_FIELD_CRUISE_RPM               (80.0f)
/*
 * 视觉纠偏(FIELD_APPROACH)的前进转速：单独 60 RPM，
 * 定点导航的直线速度仍由 MEMU_FIELD_CRUISE_RPM(80) 决定，互不影响。
 */
#define MEMU_FIELD_APPROACH_RPM             (60.0f)
/*
 * 视觉伺服到达后的投放动作：
 *   直接开爪 → 抬推台 → 沿当前车头方向推进80mm
 *   → 后退150mm → 放下推台 → 合起夹爪 → 校准里程计并回搜索。
 * 到达后不再摆正车身，也不再执行左右转向的固定投放段。
 */
#define MEMU_FIELD_DELIVER_LEFT_HEADING_DEG   (180.0f)
#define MEMU_FIELD_DELIVER_RIGHT_HEADING_DEG  (0.0f)
#define MEMU_FIELD_DELIVER_STRAIGHT1_MM       (120.0f)
#define MEMU_FIELD_DELIVER_STRAIGHT2_MM       (100.0f)
#define MEMU_FIELD_DELIVER_PUSH_MM            (80.0f)
#define MEMU_FIELD_BACK_OFF_MM                (150.0f)
#define MEMU_FIELD_RETREAT_MM                 (200.0f)
#define MEMU_RAD_PER_DEG                   (0.017453292519943295f)
#define MEMU_CAMERA_START_COMMAND          "WULIAO"
#define MEMU_CAPTURED_COMMAND              "CHANGDI"
#define MEMU_CAMERA_INSPECTION_COMMAND     "FUJIAN"

volatile uint8_t START_FLAG = 0U;
/*
 * 已成功投放的物料数（每完成一次"推进到位"加 1），用来区分轮次：
 *   0 → 第 1 轮：只抓一个绿色；
 *   1 → 第 2 轮：只抓橙色；
 *   >=2 → 第 3 轮起：绿色、橙色可以作为目标，橙色优先；黑色不抓取。
 */
static uint8_t g_delivered_count = 0U;

static MEMU_RescueState g_rescue_state = RESCUE_STOPPED;
static CAM_Target g_rescue_target;
static uint32_t g_rescue_last_frame_sequence;
static uint32_t g_rescue_servo_start_tick;
/* 到位后画面稳定窗口：active=1 表示正在等新画面，tick 是窗口起点。 */
static uint8_t g_adjust_settle_active;
static uint32_t g_adjust_settle_tick;
static CAM_Target g_camera_targets[CAM_MAX_TARGET_COUNT];
/*
 * 场地模式最近一次检测到的投放区，0=区域1(t=11)，1=区域2(t=12)，
 * 各带一个超时保持，按物料类别选其中一路用。
 */
static int32_t g_field_zone_x[CAM_MAX_FIELD_TARGET_COUNT];
static int32_t g_field_zone_y[CAM_MAX_FIELD_TARGET_COUNT];
static uint32_t g_field_zone_tick[CAM_MAX_FIELD_TARGET_COUNT];
static uint8_t g_field_zone_seen[CAM_MAX_FIELD_TARGET_COUNT];
/* 摄像头场地帧 line 字段复用为黑色中线中心 x 像素（0=未知）。 */
static int32_t g_field_black_x;
static uint32_t g_field_black_tick;
static uint8_t g_field_black_seen;
/* 旧版 (2,x,y,0) 帧额外提供黑线中心 y，可用于旧协议的到达/减速判据。 */
static int32_t g_field_black_y;
static uint8_t g_field_black_y_valid;
/* 黑线中心 x 的一阶低通结果，供视觉纠偏使用。 */
static float g_field_black_x_filtered;
static uint8_t g_field_black_filter_ready;
/* 视觉靠近 y 的一阶低通结果 + 5 点去极值均值 + 连续达到阈值的帧计数。 */
static float g_field_approach_y_filtered;
static uint8_t g_field_approach_y_filter_ready;
static float g_field_approach_y_window[MEMU_FIELD_APPROACH_Y_WINDOW_SIZE];
static uint8_t g_field_approach_y_window_index;
static uint8_t g_field_approach_y_window_count;
static float g_field_approach_y_output;
static uint8_t g_field_approach_y_confirm_count;
/* 遥测快照补充量：最近目标、最近 y 原始值、视觉输出速度。 */
static uint8_t g_telemetry_target_found;
static int32_t g_telemetry_y_raw;
static float g_telemetry_steer_rpm;
static float g_telemetry_forward_rpm;
/* 场地流程分段计时：等待黑线、ALIGN_X 子阶段。 */
static uint32_t g_field_black_wait_tick;
static uint8_t g_field_align_phase;
static uint32_t g_field_align_tick;
/* 摆放阶段里程计定点导航与 -90° 摆正的分段。 */
static uint8_t g_field_nav_phase;
/* 切场地模式后等待摄像头从复检俯仰角回到场地俯仰角。 */
static uint8_t g_field_camera_settle_active;
static uint32_t g_field_camera_settle_tick;
static float g_field_align_lateral_heading_deg;
static float g_field_align_shift_mm;

/* 本次夹取要前进的距离，由摄像头对目标的测距决定。 */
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
/* 近距离孤立度不通过时，已经退回重试过几次（到上限就硬抓，避免死循环）。 */
static uint8_t g_near_isolate_retry;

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
/* 夹取前进期间冻结画面处理，避免识别到别的物料干扰状态机。 */
static uint8_t g_capture_frame_lock;
static uint8_t g_secondary_lock_type;
static uint8_t g_inspection_frame_count;
static uint8_t g_inspection_success_count;
/* 缓慢转圈搜索的起始时刻，用于搜索超时。 */
static uint32_t g_search_spin_start_tick;
/* 成功复检帧里带橙色的帧数，用于判断爪内是不是伤员救援物料。 */
static uint8_t g_inspection_orange_success_count;
/* 1 = 爪内是伤员救援物料(去地点 2)；0 = 普通/核心物料(去地点 1)。 */
static uint8_t g_captured_is_casualty;
/* 本轮物资识别里已经执行过几次"蓝色贴目标就撞开"。 */
static uint8_t g_blue_knock_count;
/* 本次蓝色撞开要前进的距离，按最近目标的测距算。 */
static float g_blue_knock_forward_mm = MEMU_BLUE_KNOCK_DEFAULT_MM;
/*
 * 首轮选目标"粘滞"：已经选中的绿色目标没被拉黑/丢框前一直沿用，
 * 避免两个物料（一个左、一个中）之间因帧间小变化来回切换，导致左右转震荡。
 * 用上一次转角和在线标定的 k 预测目标转完后的 x，再按预测位置匹配同一个目标。
 */
#define MEMU_FIRST_TARGET_LOCK_RADIUS_PX   (100)
static uint8_t g_first_target_lock_valid;
static int32_t g_first_target_lock_x;
static int32_t g_first_target_lock_y;

static int32_t MEMU_AbsI32(int32_t value)
{
    return (value < 0) ? -value : value;
}

/* 本次抓取目标类型 → 开爪姿态：橙色(伤员)用抓橙，其余（绿色/黑色等）用抓绿。 */
static float MEMU_ClawOpenDegForTarget(int32_t target_type)
{
    if (target_type == (int32_t)MEMU_ORANGE_TARGET_TYPE) {
        return MEMU_CLAW_OPEN_ORANGE_DEG;
    }
    return MEMU_CLAW_OPEN_GREEN_DEG;
}

/* 允许的组合：仅橙、仅绿；黑色物料不参与抓取。 */
static uint8_t MEMU_IsAllowedTargetGroup(uint8_t total_count,
                                         uint8_t green_count,
                                         uint8_t orange_count,
                                         uint8_t black_count,
                                         uint8_t blue_count)
{
    uint8_t recognized_count;

    recognized_count = green_count + orange_count + black_count + blue_count;
    if ((total_count == 0U) || (blue_count != 0U) || (black_count != 0U) ||
        (recognized_count != total_count)) {
        return 0U;
    }
    if ((orange_count != 0U) && (green_count != 0U)) {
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

/* 重置用于视觉靠近停车的 y 低通、5点滤波和连续确认状态。 */
static void MEMU_ResetFieldApproachY(void)
{
    g_field_approach_y_filtered = 0.0f;
    g_field_approach_y_filter_ready = 0U;
    g_field_approach_y_window_index = 0U;
    g_field_approach_y_window_count = 0U;
    g_field_approach_y_output = 0.0f;
    g_field_approach_y_confirm_count = 0U;
    g_telemetry_y_raw = 0;
    g_telemetry_steer_rpm = 0.0f;
    g_telemetry_forward_rpm = 0.0f;
}

/* 进入场地模式或初始化时，清空两个投放区的历史检测结果。 */
static void MEMU_ResetFieldVision(void)
{
    uint8_t zone_index;

    for (zone_index = 0U; zone_index < CAM_MAX_FIELD_TARGET_COUNT; zone_index++) {
        g_field_zone_x[zone_index] = 0;
        g_field_zone_y[zone_index] = 0;
        g_field_zone_tick[zone_index] = 0U;
        g_field_zone_seen[zone_index] = 0U;
    }
    g_field_black_x = 0;
    g_field_black_tick = 0U;
    g_field_black_seen = 0U;
    g_field_black_y = 0;
    g_field_black_y_valid = 0U;
    g_field_black_x_filtered = 0.0f;
    g_field_black_filter_ready = 0U;
    MEMU_ResetFieldApproachY();
    g_field_camera_settle_active = 0U;
    g_field_camera_settle_tick = 0U;
    g_field_black_wait_tick = 0U;
    g_field_align_phase = 0U;
    g_field_align_tick = 0U;
    g_field_align_lateral_heading_deg = MEMU_FINAL_HEADING_DEG;
    g_field_align_shift_mm = 0.0f;
}

/* 黑线数据是否在保持时间内新鲜有效。 */
static uint8_t MEMU_FieldBlackFresh(uint32_t now)
{
    if ((g_field_black_seen == 0U) ||
        ((uint32_t)(now - g_field_black_tick) >
         (uint32_t)MEMU_FIELD_HOLD_MS)) {
        return 0U;
    }
    /* 串口数值合法性：坐标必须在摄像头画面范围内。 */
    if ((g_field_black_x < 0) ||
        (g_field_black_x >= MEMU_IMAGE_WIDTH)) {
        return 0U;
    }
    if ((g_field_black_y_valid != 0U) &&
        ((g_field_black_y < 0) ||
         (g_field_black_y >= MEMU_IMAGE_HEIGHT))) {
        return 0U;
    }
    return 1U;
}

/*
 * 解析场地模式帧 (t,x,y,line)：
 *   t=11 区域1（黑线左侧）：index 0；
 *   t=12 区域2（黑线右侧）：index 1；
 *   line 字段由摄像头复用为黑色中线中心 x 像素（0=未知）；
 *   t=2 为旧版摄像头协议：黑色中线，x/y 即黑线中心坐标（忽略第 4 字段）。
 */
static void MEMU_UpdateFieldFrame(const CAM_ColorTarget *frame, uint32_t now)
{
    uint8_t zone_index;

    if (frame->color == CAM_COLOR_BLACK_LEGACY) {
        if ((frame->x < 0) || (frame->x >= MEMU_IMAGE_WIDTH) ||
            (frame->y < 0) || (frame->y >= MEMU_IMAGE_HEIGHT)) {
            return;
        }
        g_field_black_x = frame->x;
        g_field_black_y = frame->y;
        g_field_black_tick = now;
        g_field_black_seen = 1U;
        g_field_black_y_valid = 1U;
        return;
    }

    if (frame->color == CAM_COLOR_ZONE1) {
        zone_index = 0U;
    } else if (frame->color == CAM_COLOR_ZONE2) {
        zone_index = 1U;
    } else {
        return;
    }

    g_field_zone_x[zone_index] = frame->x;
    g_field_zone_y[zone_index] = frame->y;
    g_field_zone_tick[zone_index] = now;
    g_field_zone_seen[zone_index] = 1U;
    if ((frame->line_mm > 0) && (frame->line_mm < MEMU_IMAGE_WIDTH)) {
        g_field_black_x = frame->line_mm;
        g_field_black_tick = now;
        g_field_black_seen = 1U;
    }
}

/*
 * 单一视觉差速引导：黑线 x 误差直接换算成差速纠偏量。
 * 不再叠加航向串级 PID；航向 -90° 只用于后续到达后的摆正。
 */
static float MEMU_FieldSteerRpm(uint8_t target_found, float target_x)
{
    float error_px;
    float steer_rpm;

    if (target_found == 0U) {
        return 0.0f;
    }

    error_px = target_x - (float)MEMU_IMAGE_CENTER_X;
    if ((error_px <= (float)MEMU_FIELD_STEER_DEADBAND_PX) &&
        (error_px >= -(float)MEMU_FIELD_STEER_DEADBAND_PX)) {
        return 0.0f;
    }

    steer_rpm = MEMU_FIELD_STEER_SIGN *
                MEMU_FIELD_STEER_GAIN_RPM_PER_PX * error_px;
    if (steer_rpm > MEMU_FIELD_STEER_MAX_RPM) {
        steer_rpm = MEMU_FIELD_STEER_MAX_RPM;
    } else if (steer_rpm < -MEMU_FIELD_STEER_MAX_RPM) {
        steer_rpm = -MEMU_FIELD_STEER_MAX_RPM;
    }
    return steer_rpm;
}

/* ================= 目标选择：孤立优先 + 失败黑名单 ================= */

/*
 * 孤立目标：它与画面里"离它最近的其它目标"的曼哈顿像素距离 >= 该阈值。
 * 越孤立，夹爪进去时越不容易刮到旁边的物料，优先抓。
 */
#define MEMU_ISOLATED_MIN_PX               (80)
/* 失败黑名单：抓取/复检反复失败的目标，TTL(ms) 内不再优先选它。 */
#define MEMU_FAIL_BLACKLIST_MAX            (4U)
#define MEMU_FAIL_BLACKLIST_RADIUS_PX      (60)
#define MEMU_FAIL_BLACKLIST_TTL_MS         (12000U)

typedef struct {
    int32_t  x;
    int32_t  y;
    int32_t  type;
    uint32_t tick;
    uint8_t  valid;
} MEMU_FailRecord;

static MEMU_FailRecord g_fail_records[MEMU_FAIL_BLACKLIST_MAX];

/* 某个候选目标是否被其它目标"挤"着：返回它到最近其它目标的曼哈顿距离(px)。 */
static int32_t MEMU_TargetIsolationPx(const CAM_Target *targets,
                                      uint8_t target_count,
                                      uint8_t index)
{
    uint8_t other;
    int32_t min_dist;
    int32_t dist;

    min_dist = 100000;
    for (other = 0U; other < target_count; other++) {
        if (other == index) continue;
        dist = MEMU_AbsI32(targets[other].x - targets[index].x) +
               MEMU_AbsI32(targets[other].y - targets[index].y);
        if (dist < min_dist) min_dist = dist;
    }
    return min_dist;
}

/* 目标是否命中失败黑名单（还在 TTL 内、同类型且位置相近）。 */
static uint8_t MEMU_BlacklistHit(const CAM_Target *target)
{
    uint8_t i;
    uint32_t now;

    now = HAL_GetTick();
    for (i = 0U; i < MEMU_FAIL_BLACKLIST_MAX; i++) {
        if (g_fail_records[i].valid == 0U) continue;
        if ((uint32_t)(now - g_fail_records[i].tick) >=
            MEMU_FAIL_BLACKLIST_TTL_MS) {
            g_fail_records[i].valid = 0U;      /* 过期自动作废 */
            continue;
        }
        if ((g_fail_records[i].type == target->type) &&
            (MEMU_AbsI32(g_fail_records[i].x - target->x) <=
             (int32_t)MEMU_FAIL_BLACKLIST_RADIUS_PX) &&
            (MEMU_AbsI32(g_fail_records[i].y - target->y) <=
             (int32_t)MEMU_FAIL_BLACKLIST_RADIUS_PX)) {
            return 1U;
        }
    }
    return 0U;
}

/* 记入失败黑名单：同一目标刷新时间，否则找空位/挤掉最旧一条。 */
static void MEMU_BlacklistAdd(int32_t type, int32_t x, int32_t y)
{
    uint8_t i;
    uint8_t slot;
    uint32_t now;
    uint32_t age;
    uint32_t oldest_age;

    now = HAL_GetTick();
    for (i = 0U; i < MEMU_FAIL_BLACKLIST_MAX; i++) {
        if ((g_fail_records[i].valid != 0U) &&
            ((uint32_t)(now - g_fail_records[i].tick) <
             MEMU_FAIL_BLACKLIST_TTL_MS) &&
            (g_fail_records[i].type == type) &&
            (MEMU_AbsI32(g_fail_records[i].x - x) <=
             (int32_t)MEMU_FAIL_BLACKLIST_RADIUS_PX) &&
            (MEMU_AbsI32(g_fail_records[i].y - y) <=
             (int32_t)MEMU_FAIL_BLACKLIST_RADIUS_PX)) {
            g_fail_records[i].x = x;
            g_fail_records[i].y = y;
            g_fail_records[i].tick = now;
            g_fail_records[i].valid = 1U;
            return;
        }
    }

    slot = MEMU_FAIL_BLACKLIST_MAX;
    oldest_age = 0U;
    for (i = 0U; i < MEMU_FAIL_BLACKLIST_MAX; i++) {
        if ((g_fail_records[i].valid == 0U) ||
            ((uint32_t)(now - g_fail_records[i].tick) >=
             MEMU_FAIL_BLACKLIST_TTL_MS)) {
            slot = i;
            break;
        }
        age = (uint32_t)(now - g_fail_records[i].tick);
        if ((slot == MEMU_FAIL_BLACKLIST_MAX) || (age > oldest_age)) {
            slot = i;
            oldest_age = age;
        }
    }
    if (slot >= MEMU_FAIL_BLACKLIST_MAX) slot = 0U;

    g_fail_records[slot].type = type;
    g_fail_records[slot].x = x;
    g_fail_records[slot].y = y;
    g_fail_records[slot].tick = now;
    g_fail_records[slot].valid = 1U;
}

/* 清空失败黑名单（新任务/新一轮时调用）。 */
static void MEMU_BlacklistClear(void)
{
    uint8_t i;

    for (i = 0U; i < MEMU_FAIL_BLACKLIST_MAX; i++) {
        g_fail_records[i].valid = 0U;
        g_fail_records[i].x = 0;
        g_fail_records[i].y = 0;
        g_fail_records[i].type = 0;
        g_fail_records[i].tick = 0U;
    }
}

static uint8_t MEMU_FindBestGreenTarget(const CAM_Target *targets,
                                        uint8_t target_count,
                                        CAM_Target *selected_target,
                                        uint8_t *band_target_count,
                                        uint8_t *green_target_count,
                                        uint8_t *x_first_adjust)
{
    uint8_t index;
    uint8_t found;
    uint8_t green_count;
    uint8_t clean_green_exists;
    uint8_t isolated_green_exists;
    uint8_t skip_this;
    uint8_t best_found;
    uint8_t best_index;
    int32_t isolation_px;
    int32_t best_y;
    int32_t best_x_error;
    int32_t x_error;
    uint8_t lock_index;
    uint8_t lock_found;
    int32_t lock_best;
    int32_t lock_dist;
    int32_t expected_x;

    if ((targets == NULL) || (selected_target == NULL) ||
        (band_target_count == NULL) || (green_target_count == NULL) ||
        (x_first_adjust == NULL)) return 0U;

    *band_target_count = 0U;
    *green_target_count = 0U;
    *x_first_adjust = 0U;
    found = 0U;
    best_found = 0U;
    best_index = 0U;
    green_count = 0U;
    best_y = 0;
    best_x_error = 0;

    /*
     * 候选过滤：
     *   1) 先看有没有"不在失败黑名单里"的绿色；全是黑名单时忽略黑名单；
     *   2) 再看有没有"孤立"的绿色（离最近其它目标 >= 阈值）；有就只选孤立的。
     */
    clean_green_exists = 0U;
    isolated_green_exists = 0U;
    for (index = 0U; index < target_count; index++) {
        if (targets[index].type != (int32_t)MEMU_GREEN_TARGET_TYPE) continue;
        if (MEMU_BlacklistHit(&targets[index]) != 0U) continue;
        clean_green_exists = 1U;
        isolation_px = MEMU_TargetIsolationPx(targets, target_count, index);
        if (isolation_px >= (int32_t)MEMU_ISOLATED_MIN_PX) {
            isolated_green_exists = 1U;
        }
    }

    /*
     * 选目标规则（先 x 后 y）：
     *   第一遍：统计带内目标数（全部颜色）和候选绿色数，并找 x 离画面中心 320
     *           最近（x 误差最小）的候选。
     *   第二遍：把 x 误差与最小者相差 <= MEMU_GREEN_X_TIE_PX 的视为同一档，
     *           档内再选 y 最大（离车最近）的，最终只选出一个目标。
     */
    for (index = 0U; index < target_count; index++) {
        if ((targets[index].y >= MEMU_MULTI_TARGET_Y_MIN) &&
            (targets[index].y <= MEMU_MULTI_TARGET_Y_MAX)) {
            (*band_target_count)++;
        }
        if (targets[index].type != (int32_t)MEMU_GREEN_TARGET_TYPE) continue;

        skip_this = 0U;
        if ((clean_green_exists != 0U) &&
            (MEMU_BlacklistHit(&targets[index]) != 0U)) {
            skip_this = 1U;
        }
        if ((skip_this == 0U) && (isolated_green_exists != 0U)) {
            isolation_px = MEMU_TargetIsolationPx(targets, target_count, index);
            if (isolation_px < (int32_t)MEMU_ISOLATED_MIN_PX) {
                skip_this = 1U;
            }
        }
        if (skip_this != 0U) continue;

        green_count++;
        x_error = MEMU_AbsI32(targets[index].x -
                              MEMU_IMAGE_CENTER_X);
        if ((found == 0U) || (x_error < best_x_error)) {
            best_x_error = x_error;
            found = 1U;
        }
    }
    *green_target_count = green_count;

    if (found != 0U) {
        best_found = 0U;
        best_index = 0U;
        best_y = 0;
        for (index = 0U; index < target_count; index++) {
            if (targets[index].type != (int32_t)MEMU_GREEN_TARGET_TYPE) continue;

            skip_this = 0U;
            if ((clean_green_exists != 0U) &&
                (MEMU_BlacklistHit(&targets[index]) != 0U)) {
                skip_this = 1U;
            }
            if ((skip_this == 0U) && (isolated_green_exists != 0U)) {
                isolation_px = MEMU_TargetIsolationPx(targets, target_count,
                                                      index);
                if (isolation_px < (int32_t)MEMU_ISOLATED_MIN_PX) {
                    skip_this = 1U;
                }
            }
            if (skip_this != 0U) continue;

            x_error = MEMU_AbsI32(targets[index].x -
                                  MEMU_IMAGE_CENTER_X);
            if (x_error > (best_x_error + (int32_t)MEMU_GREEN_X_TIE_PX)) {
                continue;
            }
            if ((best_found == 0U) || (targets[index].y > best_y)) {
                best_index = index;
                best_y = targets[index].y;
                best_found = 1U;
            }
        }
        if (best_found != 0U) {
            *selected_target = targets[best_index];
        }
    }

    /*
     * 目标粘滞：多目标时优先沿用上一次选中的那个绿色，
     * 用上一次转角 + 在线标定 k 预测它现在应在的位置，按最近匹配，
     * 避免在两块料之间来回切换导致左右转震荡。
     */
    if ((found != 0U) && (g_first_target_lock_valid != 0U)) {
        expected_x = g_first_target_lock_x;
        if (g_align_calib_pending != 0U) {
            expected_x -= (int32_t)(g_align_px_per_deg *
                                    g_align_last_turn_deg);
        }
        lock_found = 0U;
        lock_best = 0;
        lock_index = 0U;
        for (index = 0U; index < target_count; index++) {
            if (targets[index].type != (int32_t)MEMU_GREEN_TARGET_TYPE) continue;
            if (MEMU_BlacklistHit(&targets[index]) != 0U) continue;
            lock_dist = MEMU_AbsI32(targets[index].x - expected_x) +
                        MEMU_AbsI32(targets[index].y - g_first_target_lock_y);
            if (lock_dist > (int32_t)MEMU_FIRST_TARGET_LOCK_RADIUS_PX) continue;
            if ((lock_found == 0U) || (lock_dist < lock_best)) {
                lock_index = index;
                lock_best = lock_dist;
                lock_found = 1U;
            }
        }
        if (lock_found != 0U) {
            *selected_target = targets[lock_index];
            *x_first_adjust = 0U;
        }
    }

    if (found != 0U) {
        g_first_target_lock_x = selected_target->x;
        g_first_target_lock_y = selected_target->y;
        g_first_target_lock_valid = 1U;
    } else {
        g_first_target_lock_valid = 0U;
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
 * 近距离孤立度（毫米）：用"测距 + 图像 x"把目标换算到相机横向平面，
 * 求采样目标到最近其它目标的水平面距离（横向差 + 纵深差）。
 * 距离 < MEMU_NEAR_ISOLATE_MIN_MM（爪口半宽 + 余量）判为"不孤立"，
 * 说明抓取时旁边那块会被一起夹进爪口，应退回（换目标）。
 * 距离无效(<=0)无法换算：采样目标无效按孤立处理；其它目标无效则跳过。
 */
static uint8_t MEMU_TargetNearIsolated(const CAM_Target *targets,
                                       uint8_t target_count,
                                       const CAM_Target *self)
{
    uint8_t index;
    float self_lateral_mm;
    float other_lateral_mm;
    float lateral_mm;
    float depth_mm;
    float dist_mm;

    if ((targets == NULL) || (self == NULL)) return 1U;
    if (self->distance_mm <= 0) return 1U;

    self_lateral_mm = ((float)self->x - (float)MEMU_IMAGE_CENTER_X) *
                      (float)self->distance_mm / MEMU_CAMERA_FOCAL_PX;

    for (index = 0U; index < target_count; index++) {
        if ((targets[index].type == self->type) &&
            (targets[index].x == self->x) &&
            (targets[index].y == self->y)) {
            continue;   /* 自己 */
        }
        if (targets[index].distance_mm <= 0) continue;

        other_lateral_mm = ((float)targets[index].x -
                            (float)MEMU_IMAGE_CENTER_X) *
                           (float)targets[index].distance_mm / MEMU_CAMERA_FOCAL_PX;
        lateral_mm = other_lateral_mm - self_lateral_mm;
        depth_mm = (float)targets[index].distance_mm - (float)self->distance_mm;
        dist_mm = sqrtf(lateral_mm * lateral_mm + depth_mm * depth_mm);
        if (dist_mm < MEMU_NEAR_ISOLATE_MIN_MM) {
            return 0U;
        }
    }
    return 1U;
}

/*
 * 进入测距采样：停车后连续取若干帧同一目标的测距，
 * 取去掉极值后的平均值作为夹取前进距离。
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
 * 开始抓取：先按本次目标类型选择夹爪姿态（绿色/橙色），等伺服稳定后
 * 按 forward_mm 前进；到位置后低头识别，确认只有目标才合爪。
 * forward_mm 为负表示没有有效测距，退回固定值。
 */
static HAL_StatusTypeDef MEMU_StartCapture(float forward_mm)
{
    float open_deg;

    if (forward_mm < 0.0f) {
        forward_mm = MEMU_CAPTURE_FINAL_FORWARD_MM;
    }
    g_capture_forward_mm = forward_mm;
    /* 真正开始抓取了：把"近距离不孤立"的重试次数清零，下次抓取重新计数。 */
    g_near_isolate_retry = 0U;

    /* 从这里开始到合爪，画面处理冻结，避免中途识别到别的物料。 */
    g_capture_frame_lock = 1U;

    open_deg = MEMU_ClawOpenDegForTarget(g_capture_sample_type);
    if (Servo_SetAngle(2U, open_deg) != HAL_OK) {
        return HAL_ERROR;
    }
    g_rescue_servo_start_tick = HAL_GetTick();
    g_rescue_state = RESCUE_WAIT_CAPTURE_CLAW_OPEN;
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
    (void)x_first_adjust;

    if (target == NULL) return HAL_ERROR;

    /* 目标 X 已在窗口内：直接进测距采样。 */
    if ((target->x >= MEMU_FIRST_GREEN_X_MIN) &&
        (target->x <= MEMU_FIRST_GREEN_X_MAX)) {
        /*
         * 横向已对准画面中间，进入测距采样：停稳后连续取 5 帧目标测距，
         * 去掉极值取平均作为前进量，纵向不再用像素阈值试探。
         */
        return MEMU_BeginDistanceSampling(target);
    }

    /* 带符号的步长（正=向右）：目标在窗口左边就左转、在右边就右转，
     * 不再强制固定向右，避免左边目标被越转越远。 */
    applied_deg = MEMU_TargetAlignStepDeg(target);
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
    if (g_secondary_lock_type == MEMU_SECONDARY_LOCK_GREEN) {
        return (uint8_t)(target_type == (int32_t)MEMU_GREEN_TARGET_TYPE);
    }
    return 0U;
}

/* 第 2 轮（刚完成第 1 次投放）：只允许橙色候选。 */
static uint8_t MEMU_IsRound2OrangeOnly(void)
{
    return (uint8_t)((START_FLAG != 0U) && (g_delivered_count == 1U));
}

/*
 * 当前轮次允许作为"物料目标"的类型（搜索/蓝色撞开/选目标都用这一份规则）：
 *   第 1 轮（START_FLAG == 0）：只算绿色；
 *   第 2 轮：只算橙色；
 *   第 3 轮起：绿色、橙色可作为目标，橙色优先；
 *   黑色不抓取，蓝色任何时候都不算目标。单次搬运最多携带一个橙色物料。
 */
static uint8_t MEMU_IsRoundTargetType(int32_t type)
{
    if ((type == (int32_t)MEMU_BLUE_TARGET_TYPE) ||
        (type == (int32_t)MEMU_BLACK_TARGET_TYPE)) {
        return 0U;
    }
    if (START_FLAG == 0U) {
        return (uint8_t)(type == (int32_t)MEMU_GREEN_TARGET_TYPE);
    }
    if (MEMU_IsRound2OrangeOnly() != 0U) {
        return (uint8_t)(type == (int32_t)MEMU_ORANGE_TARGET_TYPE);
    }
    return (uint8_t)((type == (int32_t)MEMU_GREEN_TARGET_TYPE) ||
                     (type == (int32_t)MEMU_ORANGE_TARGET_TYPE));
}

/* 第二轮候选允许条件：排除蓝色；第 2 轮只允许橙色；有类别锁定时只允许锁定类别。 */
static uint8_t MEMU_IsSelectable(const CAM_Target *target, uint8_t respect_lock)
{
    if ((target->type == (int32_t)MEMU_BLUE_TARGET_TYPE) ||
        (target->type == (int32_t)MEMU_BLACK_TARGET_TYPE)) {
        return 0U;
    }
    if ((MEMU_IsRound2OrangeOnly() != 0U) &&
        (target->type != (int32_t)MEMU_ORANGE_TARGET_TYPE)) {
        return 0U;
    }
    if ((respect_lock != 0U) &&
        (g_secondary_lock_type != MEMU_SECONDARY_LOCK_NONE) &&
        (MEMU_TargetMatchesSecondaryLock(target->type) == 0U)) {
        return 0U;
    }
    return 1U;
}

/*
 * 第二轮选目标（优先级从高到低）：
 *   1) 不是蓝色，且符合当前类别锁定（pass0）；
 *   2) 不在失败黑名单里（若全部候选都在黑名单里，忽略黑名单）；
 *   3) 橙色最优先（有非黑名单的橙色候选时只在橙色里选）；
 *   4) 孤立优先（在没有橙色的前提下，存在离其它目标足够远的候选时，
 *      只在孤立候选里选）；
 *   5) 先 x 后 y（与首轮绿色一致）：先取 x 离画面中心 320 最近（x 误差最小）者，
 *      x 误差与最小者相差 <= MEMU_GREEN_X_TIE_PX 的视为同一档，档内选 y 最大（最近）的。
 * pass0 找不到就把类别锁定清掉、再按同样的规则找一次（原逻辑）。
 */
static uint8_t MEMU_FindSecondaryTarget(const CAM_Target *targets,
                                        uint8_t target_count,
                                        CAM_Target *selected_target)
{
    uint8_t pass;
    uint8_t index;
    uint8_t found;
    uint8_t respect_lock;
    uint8_t clean_exists;
    uint8_t orange_exists;
    uint8_t isolated_exists;
    uint8_t best_found;
    uint8_t best_index;
    int32_t best_y;
    int32_t best_x_error;
    int32_t x_error;

    if ((targets == NULL) || (selected_target == NULL) ||
        (target_count == 0U)) {
        return 0U;
    }

    for (pass = 0U; pass < 2U; pass++) {
        respect_lock = (uint8_t)((pass == 0U) ? 1U : 0U);

        /*
         * 先统计这一 pass 下：
         *   clean_exists   —— 有没有"非黑名单"的允许候选；
         *   orange_exists  —— 这些候选里有没有橙色（第二轮起橙色最优先）；
         *   isolated_exists—— 在"橙色优先"筛完之后，还有没有孤立候选。
         */
        clean_exists = 0U;
        orange_exists = 0U;
        isolated_exists = 0U;
        for (index = 0U; index < target_count; index++) {
            if (MEMU_IsSelectable(&targets[index], respect_lock) == 0U) continue;
            if (MEMU_BlacklistHit(&targets[index]) != 0U) continue;
            clean_exists = 1U;
            if (targets[index].type == (int32_t)MEMU_ORANGE_TARGET_TYPE) {
                orange_exists = 1U;
            }
        }
        for (index = 0U; index < target_count; index++) {
            if (MEMU_IsSelectable(&targets[index], respect_lock) == 0U) continue;
            if (MEMU_BlacklistHit(&targets[index]) != 0U) continue;
            if ((orange_exists != 0U) &&
                (targets[index].type != (int32_t)MEMU_ORANGE_TARGET_TYPE)) {
                continue;
            }
            if (MEMU_TargetIsolationPx(targets, target_count, index) >=
                (int32_t)MEMU_ISOLATED_MIN_PX) {
                isolated_exists = 1U;
            }
        }

        /*
         * 选目标规则（与首轮绿色一致：先 x 后 y，只是候选已经过
         * "类别锁/黑名单/橙色优先/孤立优先"筛选）：
         *   第一遍：找候选里 x 离画面中心 320 最近（x 误差最小）者；
         *   第二遍：x 误差与最小者相差 <= MEMU_GREEN_X_TIE_PX 的视为同一档，
         *           档内再选 y 最大（离车最近）的。
         */
        found = 0U;
        best_x_error = 0;
        for (index = 0U; index < target_count; index++) {
            if (MEMU_IsSelectable(&targets[index], respect_lock) == 0U) continue;
            if ((clean_exists != 0U) &&
                (MEMU_BlacklistHit(&targets[index]) != 0U)) continue;
            if ((orange_exists != 0U) &&
                (targets[index].type != (int32_t)MEMU_ORANGE_TARGET_TYPE)) continue;
            if ((isolated_exists != 0U) &&
                (MEMU_TargetIsolationPx(targets, target_count, index) <
                 (int32_t)MEMU_ISOLATED_MIN_PX)) continue;

            x_error = MEMU_AbsI32(targets[index].x -
                                  MEMU_IMAGE_CENTER_X);
            if ((found == 0U) || (x_error < best_x_error)) {
                best_x_error = x_error;
                found = 1U;
            }
        }
        if (found != 0U) {
            best_found = 0U;
            best_index = 0U;
            best_y = 0;
            for (index = 0U; index < target_count; index++) {
                if (MEMU_IsSelectable(&targets[index], respect_lock) == 0U) continue;
                if ((clean_exists != 0U) &&
                    (MEMU_BlacklistHit(&targets[index]) != 0U)) continue;
                if ((orange_exists != 0U) &&
                    (targets[index].type != (int32_t)MEMU_ORANGE_TARGET_TYPE)) continue;
                if ((isolated_exists != 0U) &&
                    (MEMU_TargetIsolationPx(targets, target_count, index) <
                     (int32_t)MEMU_ISOLATED_MIN_PX)) continue;

                x_error = MEMU_AbsI32(targets[index].x -
                                      MEMU_IMAGE_CENTER_X);
                if (x_error > (best_x_error + (int32_t)MEMU_GREEN_X_TIE_PX)) {
                    continue;
                }
                if ((best_found == 0U) || (targets[index].y > best_y)) {
                    best_index = index;
                    best_y = targets[index].y;
                    best_found = 1U;
                }
            }
            if (best_found != 0U) {
                *selected_target = targets[best_index];
                return 1U;
            }
        }
        if (g_secondary_lock_type == MEMU_SECONDARY_LOCK_NONE) break;
        g_secondary_lock_type = MEMU_SECONDARY_LOCK_NONE;
    }

    return 0U;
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
            MEMU_SECONDARY_LOCK_ORANGE : MEMU_SECONDARY_LOCK_GREEN;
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
         * 开爪 → 按测距前进"的一次性抓取流程，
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
    g_delivered_count = 0U;
    g_secondary_lock_type = MEMU_SECONDARY_LOCK_NONE;
    g_inspection_frame_count = 0U;
    g_inspection_success_count = 0U;
    g_inspection_orange_success_count = 0U;
    g_search_spin_start_tick = 0U;
    g_adjust_settle_active = 0U;
    g_adjust_settle_tick = 0U;
    g_captured_is_casualty = 0U;
    g_blue_knock_count = 0U;
    g_blue_knock_forward_mm = MEMU_BLUE_KNOCK_DEFAULT_MM;
    g_first_target_lock_valid = 0U;
    g_first_target_lock_x = 0;
    g_first_target_lock_y = 0;
    MEMU_BlacklistClear();
    MEMU_ResetCaptureDistance();
    g_capture_long_approach_done = 0U;
    g_near_isolate_retry = 0U;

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

/*
 * 蓝色撞开这次要前进多远：用最近目标的测距 - 接触余量，
 * 夹在 [MIN, MAX] 之间；测距无效(<=0)时退回固定 150mm。
 */
static float MEMU_BlueKnockForwardMm(int32_t distance_mm)
{
    float forward_mm;

    if (distance_mm <= 0) {
        return MEMU_BLUE_KNOCK_DEFAULT_MM;
    }
    forward_mm = (float)distance_mm - MEMU_BLUE_KNOCK_GAP_MM;
    if (forward_mm < MEMU_BLUE_KNOCK_MIN_FORWARD_MM) {
        forward_mm = MEMU_BLUE_KNOCK_MIN_FORWARD_MM;
    } else if (forward_mm > MEMU_BLUE_KNOCK_MAX_FORWARD_MM) {
        forward_mm = MEMU_BLUE_KNOCK_MAX_FORWARD_MM;
    }
    return forward_mm;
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
    uint8_t secondary_target_count;
    uint8_t secondary_green_count;
    uint8_t secondary_orange_count;
    uint8_t secondary_black_count;
    uint8_t secondary_blue_count;
    uint8_t frame_green_count;
    uint8_t frame_orange_count;
    uint8_t frame_black_count;
    uint8_t frame_blue_count;
    uint8_t blue_near_target;
    int32_t blue_knock_max_y;
    int32_t blue_knock_distance_mm;
    uint8_t secondary_group_available;
    uint8_t search_target_available;
    uint8_t inspection_success;
    uint8_t zone_found;
    uint8_t zone_index;
    uint8_t zone_count;
    int32_t zone_x;
    int32_t zone_y;
    uint8_t field_line_found;
    int32_t field_line_x;
    int32_t field_line_y;
    uint8_t field_approach_y_valid;
    int32_t field_approach_y;
    float field_forward_rpm;
    float field_steer_rpm;
    float field_heading_deg;
    float field_target_x_mm;
    float field_target_y_mm;
    int32_t frame_y_min;
    int32_t frame_y_max;
    Drive_Pose field_pose;
    uint8_t index;
    uint8_t blue_index;
    uint8_t other_index;
    CAM_ColorTarget field_targets[CAM_MAX_FIELD_TARGET_COUNT];

    now = HAL_GetTick();
    frame_sequence = CAM_FrameSequence;
    new_frame = (uint8_t)(frame_sequence != g_rescue_last_frame_sequence);
    if (g_capture_frame_lock != 0U) {
        /*
         * 夹取推进期间冻结画面处理：既不再解析新帧，也不让状态机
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
    secondary_target_count = 0U;
    secondary_green_count = 0U;
    secondary_orange_count = 0U;
    secondary_black_count = 0U;
    secondary_blue_count = 0U;
    frame_green_count = 0U;
    frame_orange_count = 0U;
    frame_black_count = 0U;
    frame_blue_count = 0U;
    blue_near_target = 0U;
    blue_knock_max_y = 0;
    blue_knock_distance_mm = 0;
    secondary_group_available = 0U;
    search_target_available = 0U;
    inspection_success = 0U;
    zone_found = 0U;
    zone_index = 0U;
    zone_count = 0U;
    zone_x = 0;
    zone_y = 0;
    field_line_found = 0U;
    field_line_x = 0;
    field_line_y = 0;
    field_approach_y_valid = 0U;
    field_approach_y = 0;
    field_forward_rpm = MEMU_FIELD_APPROACH_RPM;
    field_steer_rpm = 0.0f;
    frame_y_min = 0;
    frame_y_max = 0;
    if (new_frame != 0U) {
        g_rescue_last_frame_sequence = frame_sequence;
        if (CAM_ModeFlag == CAM_MODE_FLAG_FIELD) {
            g_telemetry_target_found = 0U;
            /*
             * 场地模式一帧可能同时给两个投放区：(11,xL,yL,0,12,xR,yR,0)。
             * 先把两块都更新进缓存，再按本轮物料类别选要用的那一块：
             * 橙(伤员) → 区域2(t=12)，绿/黑 → 区域1(t=11)。
             */
            zone_count = CAM_GetColorTargets(field_targets,
                                             CAM_MAX_FIELD_TARGET_COUNT);
            for (index = 0U; index < zone_count; index++) {
                MEMU_UpdateFieldFrame(&field_targets[index], now);
            }
            zone_index = (g_captured_is_casualty != 0U) ? 1U : 0U;
            /* 区域不是每帧都有，用最近一次检测结果保持一小段时间。 */
            if ((g_field_zone_seen[zone_index] != 0U) &&
                ((uint32_t)(now - g_field_zone_tick[zone_index]) <=
                 (uint32_t)MEMU_FIELD_HOLD_MS)) {
                zone_x = g_field_zone_x[zone_index];
                zone_y = g_field_zone_y[zone_index];
                zone_found = 1U;
            }
            /* 黑色中线中心同样做 500ms 保持；缺失时下面回退用投放区中心。 */
            if ((g_field_black_seen != 0U) &&
                ((uint32_t)(now - g_field_black_tick) <=
                 (uint32_t)MEMU_FIELD_HOLD_MS)) {
                field_line_x = g_field_black_x;
                field_line_y = g_field_black_y;
                field_line_found = 1U;
            }
            /* 黑线中心 x 做一阶低通，抑制逐帧检测抖动；丢失时重置滤波。 */
            if (field_line_found != 0U) {
                if (g_field_black_filter_ready == 0U) {
                    g_field_black_x_filtered = (float)field_line_x;
                    g_field_black_filter_ready = 1U;
                } else {
                    g_field_black_x_filtered +=
                        MEMU_FIELD_BLACK_X_FILTER_ALPHA *
                        ((float)field_line_x - g_field_black_x_filtered);
                }
            } else {
                g_field_black_filter_ready = 0U;
            }
            if ((field_line_found != 0U) &&
                (g_field_black_y_valid != 0U)) {
                /* 黑色中线自带 y 时优先用它，避免投放区中心 y 过早触发停车。 */
                field_approach_y = field_line_y;
                field_approach_y_valid = 1U;
            } else if (zone_found != 0U) {
                field_approach_y = zone_y;
                field_approach_y_valid = 1U;
            }
            /* 对用于停车判断的 y 做一阶低通，再从最近 10 个低通值去掉最大2个、最小2个后取均值。 */
            if (field_approach_y_valid != 0U) {
                g_telemetry_y_raw = field_approach_y;
                if (g_field_approach_y_filter_ready == 0U) {
                    g_field_approach_y_filtered = (float)field_approach_y;
                    g_field_approach_y_filter_ready = 1U;
                } else {
                    g_field_approach_y_filtered +=
                        MEMU_FIELD_APPROACH_Y_FILTER_ALPHA *
                        ((float)field_approach_y -
                         g_field_approach_y_filtered);
                }
                g_field_approach_y_window[g_field_approach_y_window_index] =
                    g_field_approach_y_filtered;
                g_field_approach_y_window_index++;
                if (g_field_approach_y_window_index >=
                    MEMU_FIELD_APPROACH_Y_WINDOW_SIZE) {
                    g_field_approach_y_window_index = 0U;
                }
                if (g_field_approach_y_window_count <
                    MEMU_FIELD_APPROACH_Y_WINDOW_SIZE) {
                    g_field_approach_y_window_count++;
                }
                if (g_field_approach_y_window_count >=
                    MEMU_FIELD_APPROACH_Y_WINDOW_SIZE) {
                    float sorted_y[MEMU_FIELD_APPROACH_Y_WINDOW_SIZE];
                    float sum_y;

                    /* 插入排序后去掉最小2个和最大2个，剩余6个求平均。 */
                    for (index = 0U;
                         index < MEMU_FIELD_APPROACH_Y_WINDOW_SIZE;
                         index++) {
                        float key_y;
                        uint8_t insert_pos;

                        key_y = g_field_approach_y_window[index];
                        insert_pos = index;
                        while ((insert_pos > 0U) &&
                               (sorted_y[insert_pos - 1U] > key_y)) {
                            sorted_y[insert_pos] =
                                sorted_y[insert_pos - 1U];
                            insert_pos--;
                        }
                        sorted_y[insert_pos] = key_y;
                    }
                    sum_y = 0.0f;
                    for (index = 2U;
                         index < (MEMU_FIELD_APPROACH_Y_WINDOW_SIZE - 2U);
                         index++) {
                        sum_y += sorted_y[index];
                    }
                    g_field_approach_y_output =
                        sum_y / (float)(MEMU_FIELD_APPROACH_Y_WINDOW_SIZE - 4U);
                } else {
                    g_field_approach_y_output = g_field_approach_y_filtered;
                }
            } else {
                g_field_approach_y_filter_ready = 0U;
                g_field_approach_y_window_index = 0U;
                g_field_approach_y_window_count = 0U;
                g_field_approach_y_output = 0.0f;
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
            g_telemetry_target_found = target_found;
            if (START_FLAG != 0U) {
                if (MEMU_IsRound2OrangeOnly() != 0U) {
                    /*
                     * 第 2 轮只抓橙色：画面里有橙色才算"有可用目标"；
                     * 窗口内也必须是纯橙（混了绿/黑/蓝都算不可抓）。
                     */
                    secondary_group_available = (uint8_t)(frame_orange_count != 0U);
                    search_target_available = (uint8_t)(
                        (secondary_target_count != 0U) &&
                        (secondary_orange_count == secondary_target_count) &&
                        (secondary_green_count == 0U) &&
                        (secondary_black_count == 0U) &&
                        (secondary_blue_count == 0U));
                } else {
                    secondary_group_available = (uint8_t)(
                        (frame_green_count != 0U) ||
                        (frame_orange_count != 0U));
                    /*
                     * 第三轮起只判断窗口内的目标组合；窗口外目标不再阻止夹取。
                     * 只要 X=260～330、Y=260～330 内存在允许组合即可执行。
                     */
                    search_target_available = MEMU_IsAllowedTargetGroup(
                        secondary_target_count,
                        secondary_green_count,
                        secondary_orange_count,
                        secondary_black_count,
                        secondary_blue_count);
                }
            } else {
                search_target_available = target_found;
            }
            /*
             * 蓝色不避让、也不对准，只判断"蓝色中心与任何一个非蓝物料目标中心"
             * 是不是足够近（像素阈值 MEMU_BLUE_NEAR_PX），并且这对目标里较近的
             * 一个已经足够近（y >= MEMU_BLUE_KNOCK_MIN_Y，避免远处同框也触发）。
             * 满足时在 SEARCH/TRACKING 里按较近目标的测距前进，把它撞开。
             */
            for (blue_index = 0U; blue_index < camera_target_count;
                 blue_index++) {
                if (g_camera_targets[blue_index].type !=
                    (int32_t)MEMU_BLUE_TARGET_TYPE) {
                    continue;
                }
                for (other_index = 0U; other_index < camera_target_count;
                     other_index++) {
                    int32_t pair_max_y;
                    int32_t near_distance_mm;

                    /* 蓝色撞开只配对"本轮允许的物料类型"（首轮绿、第二轮橙、之后绿/橙/黑）。 */
                    if (MEMU_IsRoundTargetType(
                            g_camera_targets[other_index].type) == 0U) {
                        continue;
                    }
                    if ((MEMU_AbsI32(g_camera_targets[blue_index].x -
                                     g_camera_targets[other_index].x) >
                         (int32_t)MEMU_BLUE_NEAR_PX) ||
                        (MEMU_AbsI32(g_camera_targets[blue_index].y -
                                     g_camera_targets[other_index].y) >
                         (int32_t)MEMU_BLUE_NEAR_PX)) {
                        continue;
                    }
                    if (g_camera_targets[blue_index].y >=
                        g_camera_targets[other_index].y) {
                        pair_max_y = g_camera_targets[blue_index].y;
                        near_distance_mm = g_camera_targets[blue_index].distance_mm;
                    } else {
                        pair_max_y = g_camera_targets[other_index].y;
                        near_distance_mm = g_camera_targets[other_index].distance_mm;
                    }
                    if (pair_max_y < (int32_t)MEMU_BLUE_KNOCK_MIN_Y) {
                        continue;
                    }
                    if ((pair_max_y > blue_knock_max_y) ||
                        (blue_near_target == 0U)) {
                        blue_near_target = 1U;
                        blue_knock_max_y = pair_max_y;
                        blue_knock_distance_mm = near_distance_mm;
                    }
                }
            }
        }
    }

    switch (g_rescue_state) {
        case RESCUE_WAIT_START_CENTER:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if ((Drive_GetState() == DRIVE_STATE_ARRIVED) ||
                       (Drive_GetState() == DRIVE_STATE_IDLE)) {
                /*
                 * 到达中心后放下前面推台到默认 90° 铲刀贴地，
                 * 同时合爪，等待舵机到位再进入搜索。
                 */
                if ((Servo_SetAngle(MAIN_PUSHER_SERVO_INDEX,
                                    MAIN_PUSHER_DOWN_DEG) == HAL_OK) &&
                    (Servo_SetAngle(2U,
                                    MEMU_CLAW_CLOSE_DEG) == HAL_OK)) {
                    g_rescue_servo_start_tick = now;
                    g_rescue_state = RESCUE_WAIT_START_CLAW;
                } else {
                    MEMU_RescueFail();
                }
            }
            break;

        case RESCUE_WAIT_START_CLAW:
            /* 非阻塞等待夹爪合拢动作完成，之后才开始搜索目标。 */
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

            if ((blue_near_target != 0U) &&
                (g_blue_knock_count < MEMU_BLUE_KNOCK_MAX)) {
                /*
                 * 蓝色贴着某个物料目标且已经足够近：走"蓝色专用"的小动作组，
                 * 不后退、按较近目标的测距前进撞开（与复检失败的
                 * 大开爪→后退100→合爪→前撞150 撞开动作组分开）。
                 */
                g_blue_knock_count++;
                g_blue_knock_forward_mm =
                    MEMU_BlueKnockForwardMm(blue_knock_distance_mm);
                if (Servo_SetAngle(2U,
                                   MEMU_CLAW_CLOSE_DEG) == HAL_OK) {
                    g_rescue_servo_start_tick = now;
                    g_rescue_state = RESCUE_BLUE_KNOCK_PREP;
                } else {
                    MEMU_RescueFail();
                }
            } else if ((START_FLAG != 0U) &&
                (secondary_group_available != 0U) &&
                (search_target_available == 0U)) {
                /* 画面有可夹取目标但窗口内仍有冲突：锁定目标并微调隔离。 */
                if (MEMU_AdjustSecondaryTargetGroup(g_camera_targets,
                                                    camera_target_count) != HAL_OK) {
                    MEMU_RescueFail();
                }
            } else if (search_target_available == 0U) {
                /* 画面中没有允许夹取的目标：开始缓慢原地转圈搜索。 */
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
                /* 第二轮起目标已进入指定窗口：先采样测距，再按平均值夹取。 */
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
             * 缓慢原地转圈搜索：边转边看，一旦出现可夹取目标就停车进跟踪；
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
                g_adjust_settle_active = 0U;
                MEMU_RescueFail();
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                if (g_adjust_settle_active == 0U) {
                    /*
                     * 刚停稳：先进入画面稳定窗口，窗口内收到的帧可能是
                     * 移动途中拍的，全部丢弃不用。
                     */
                    g_adjust_settle_active = 1U;
                    g_adjust_settle_tick = now;
                } else if ((uint32_t)(now - g_adjust_settle_tick) >=
                           MEMU_ADJUST_SETTLE_MS) {
                    /*
                     * 窗口结束：丢弃窗口内收到/正在处理的帧，用窗口结束后
                     * 到达的新帧重新判断（TRACKING 会等下一帧再动作）。
                     */
                    g_adjust_settle_active = 0U;
                    g_rescue_last_frame_sequence = CAM_FrameSequence;
                    g_rescue_state = RESCUE_TRACKING;
                }
            }
            break;

        case RESCUE_BLUE_KNOCK_PREP:
            /* 蓝色撞开：夹爪合拢到位后，按测距算出的距离直接前进撞开。 */
            if ((uint32_t)(now - g_rescue_servo_start_tick) >=
                MEMU_SERVO_SETTLE_MS) {
                if (Go_Line_mm(g_blue_knock_forward_mm) == HAL_OK) {
                    g_rescue_state = RESCUE_BLUE_KNOCK_FORWARD;
                } else {
                    MEMU_RescueFail();
                }
            }
            break;

        case RESCUE_BLUE_KNOCK_FORWARD:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                /* 撞开完成：丢弃旧帧，回 SEARCH 重新判断。 */
                g_capture_long_approach_done = 0U;
                g_rescue_last_frame_sequence = CAM_FrameSequence;
                g_rescue_state = RESCUE_SEARCH;
            }
            break;

        case RESCUE_WAIT_CAPTURE_DISTANCE:
            /*
             * 停车连续采样同一目标的测距：攒够 MEMU_CAPTURE_DISTANCE_SAMPLES
             * 帧，或到达帧数上限后，用去掉极值的平均值作为夹取前进量。
             */
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
                break;
            }
            if (new_frame == 0U) break;

            g_capture_distance_frames++;
            {
                CAM_Target sample_target;
                uint8_t sample_found;

                sample_found = MEMU_FindSampleTarget(g_camera_targets,
                                                     camera_target_count,
                                                     &sample_target);
                if ((sample_found != 0U) &&
                    (sample_target.distance_mm > 0) &&
                    (g_capture_distance_count <
                     (uint8_t)MEMU_CAPTURE_DISTANCE_SAMPLES)) {
                    g_capture_distance_samples[g_capture_distance_count] =
                        sample_target.distance_mm;
                    g_capture_distance_count++;
                }

                /*
                 * 近距离孤立度复检：预前进/对准之后车已停在物料前，
                 * 用当前帧把目标与其它目标的距离换算成 mm，
                 * 小于"爪口半宽 + 余量"说明合爪会把旁边那块也夹进来。
                 * 处理：不抓，退回 TRACKING 重新对准/换目标；
                 * 最多退 MEMU_NEAR_ISOLATE_RETRY_MAX 次，之后硬抓避免死循环。
                 * 只对近距离（预前进已完成或测距 <= 300mm）的采样生效。
                 */
                if ((sample_found != 0U) &&
                    (sample_target.distance_mm > 0) &&
                    ((g_capture_long_approach_done != 0U) ||
                     (sample_target.distance_mm <=
                      (int32_t)MEMU_CAPTURE_LONG_DISTANCE_MM)) &&
                    (MEMU_TargetNearIsolated(g_camera_targets,
                                             camera_target_count,
                                             &sample_target) == 0U)) {
                    if (g_near_isolate_retry < MEMU_NEAR_ISOLATE_RETRY_MAX) {
                        g_near_isolate_retry++;
                        Drive_Stop();
                        MEMU_ResetCaptureDistance();
                        g_rescue_last_frame_sequence = CAM_FrameSequence;
                        g_rescue_state = RESCUE_TRACKING;
                        break;
                    }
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
                     * 物料还太远(>300mm)：夹爪保持合拢，先直线前进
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

                /* 采样完成：按目标类型选开爪姿态 → 按测距前进 → 低头识别 → 合爪。 */

                forward_mm = distance_mm;
                if (forward_mm > 0) {
                    forward_mm -= (int32_t)MEMU_CAPTURE_DISTANCE_OFFSET_MM;
                    if (forward_mm < 0) {
                        /* 已经比余量还近，原地开爪即可。 */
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
             * 对准后会自动重新测距、再开爪抓取。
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

        case RESCUE_WAIT_CAPTURE_CLAW_OPEN:
            /* 夹爪已按目标类型张开（抓绿/抓橙姿态）并稳定，再按测距前进。 */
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
                 * 抓取到位：直接合爪；
                 * 合爪稳定后先夹紧后退100mm，停车后再低头复检。
                 */
                Drive_Stop();
                if (Servo_SetAngle(2U,
                                   MEMU_CLAW_CLOSE_DEG) == HAL_OK) {
                    g_rescue_servo_start_tick = now;
                    g_rescue_state = RESCUE_WAIT_CLAW_CLOSE;
                } else {
                    MEMU_RescueFail();
                }
            }
            break;

        case RESCUE_WAIT_CLAW_CLOSE:
            /* 合爪到位后先夹紧后退100mm，停车后再低头复检。 */
            if ((uint32_t)(now - g_rescue_servo_start_tick) >=
                MEMU_SERVO_SETTLE_MS) {
                if (MEMU_MoveBackward(MEMU_INSPECTION_BACKOFF_MM) == HAL_OK) {
                    g_rescue_state = RESCUE_WAIT_INSPECTION_BACKOFF;
                } else {
                    MEMU_RescueFail();
                }
            }
            break;

        case RESCUE_WAIT_INSPECTION_BACKOFF:
            /* 后退100mm到位后停车，再把摄像头低头到复检角度。 */
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                Drive_Stop();
                /* 先把摄像头转到复检角；FUJIAN 等俯仰舵机稳定后再发送。 */
                if (Servo_SetAngle(MAIN_CAMERA_Y_SERVO_INDEX,
                                   MAIN_CAMERA_Y_INSPECTION_DEG) == HAL_OK) {
                    g_rescue_servo_start_tick = now;
                    g_rescue_state = RESCUE_WAIT_INSPECTION_LOWER;
                } else {
                    MEMU_RescueFail();
                }
            }
            break;

        case RESCUE_WAIT_INSPECTION_LOWER:
            /*
             * 等俯仰舵机真正稳定后再发送 FUJIAN；
             * 避免摄像头在低头过程中进入复检模式，误识别到其他物体。
             */
            if ((uint32_t)(now - g_rescue_servo_start_tick) >=
                MEMU_SERVO_SETTLE_MS) {
                if (CAM_SendCommand(MEMU_CAMERA_INSPECTION_COMMAND) != HAL_OK) {
                    MEMU_RescueFail();
                    break;
                }
                g_rescue_servo_start_tick = now;
                g_rescue_state = RESCUE_WAIT_INSPECTION_DELAY;
            }
            break;

        case RESCUE_WAIT_INSPECTION_DELAY:
            /* 延时结束后丢弃之前所有画面，只把之后到达的新帧作为复检数据。 */
            if ((uint32_t)(now - g_rescue_servo_start_tick) >=
                MEMU_INSPECTION_DELAY_MS) {
                /* 复检开始前清空旧串口帧，只统计之后新到的帧。 */
                CAM_ClearFrames();
                g_capture_frame_lock = 0U;
                g_rescue_last_frame_sequence = 0U;
                g_inspection_frame_count = 0U;
                g_inspection_success_count = 0U;
                g_inspection_orange_success_count = 0U;
                g_rescue_state = RESCUE_WAIT_CAMERA_INSPECTION;
            }
            break;

        case RESCUE_WAIT_CAMERA_INSPECTION:
            if (new_frame != 0U) {
                g_inspection_frame_count++;
                if (START_FLAG == 0U) {
                    /*
                     * 复检不再限制 X/Y 窗口：直接统计整帧目标，
                     * 避免物料被夹住后中心移出窗口导致误判失败。
                     */
                    inspection_success = (uint8_t)(
                        (camera_target_count == 1U) &&
                        (frame_green_count == 1U));
                } else if (MEMU_IsRound2OrangeOnly() != 0U) {
                    /*
                     * 第 2 轮只接受纯橙（且画面中不能有蓝色）。
                     * 单次搬运最多携带一个橙色：整帧必须恰好一个橙色。
                     */
                    inspection_success = (uint8_t)(
                        (camera_target_count == 1U) &&
                        (frame_orange_count == 1U) &&
                        (frame_green_count == 0U) &&
                        (frame_black_count == 0U) &&
                        (frame_blue_count == 0U));
                } else {
                    /* 第三轮及以后按整帧统计组合，但画面中任意蓝色都判失败。 */
                    inspection_success = MEMU_IsAllowedTargetGroup(
                        camera_target_count,
                        frame_green_count,
                        frame_orange_count,
                        frame_black_count,
                        frame_blue_count);
                    /*
                     * 单次搬运最多携带一个橙色：只要整帧里出现橙色，
                     * 就必须是恰好一个目标且为橙色，不能一次带多个橙色。
                     */
                    if ((frame_orange_count != 0U) &&
                        ((frame_orange_count != 1U) ||
                         (camera_target_count != 1U))) {
                        inspection_success = 0U;
                    }
                    if (frame_blue_count != 0U) {
                        inspection_success = 0U;
                    }
                }

                if (inspection_success != 0U) {
                    g_inspection_success_count++;
                    /* 成功帧里带橙色(伤员)的帧数，供最终判定类别用。 */
                    if (frame_orange_count != 0U) {
                        g_inspection_orange_success_count++;
                    }
                } else {
                    /* 要求连续通过：失败一帧就重新累计。 */
                    g_inspection_success_count = 0U;
                    g_inspection_orange_success_count = 0U;
                }

                if (g_inspection_success_count >=
                    MEMU_INSPECTION_REQUIRED_FRAMES) {
                    /*
                     * 按多数确定爪内物资类别：
                     * 橙色(伤员救援物料)多数 → 去放置区地点 2；
                     * 绿色(普通)/黑色(核心)      → 去放置区地点 1。
                     * 首轮只接受绿色，这里自然判为普通物料。
                     */
                    g_captured_is_casualty = (uint8_t)(
                        (uint16_t)g_inspection_orange_success_count * 2U >
                        (uint16_t)g_inspection_success_count);
                    /*
                     * 复检成功：立即通知 MaixCAM2 切到场地模式；
                     * 之后先做里程计定点导航，视觉模式已经在后台完成切换。
                     */
                    if (CAM_SendCommand(MEMU_CAPTURED_COMMAND) != HAL_OK) {
                        MEMU_RescueFail();
                        break;
                    }
                    g_field_nav_phase = 0U;
                    g_rescue_state = RESCUE_FIELD_TURN_TO_PLACE;
                } else if ((g_inspection_frame_count >=
                            MEMU_INSPECTION_MAX_FRAMES) &&
                           (Servo_SetAngle(2U,
                                           MEMU_CLAW_OPEN_BIG_DEG) == HAL_OK)) {
                    /*
                     * 复检内容不对：记入失败黑名单，先大开爪，随后由 reject 动作组
                     * 执行"后退100mm → 合爪 → 前进150mm 撞一下"，
                     * 不必等满 10 帧，早失败早重试。
                     */
                    MEMU_BlacklistAdd(g_capture_sample_type,
                                      g_capture_sample_x,
                                      g_capture_sample_y);
                    g_rescue_servo_start_tick = now;
                    g_rescue_state = RESCUE_WAIT_REJECT_CLAW_OPEN;
                } else if (g_inspection_frame_count >=
                           MEMU_INSPECTION_MAX_FRAMES) {
                    MEMU_RescueFail();
                }
            }
            break;

        case RESCUE_WAIT_CONFIRM_CLAW_OPEN:
            if ((uint32_t)(now - g_rescue_servo_start_tick) >=
                MEMU_CONFIRM_CLAW_OPEN_HOLD_MS) {
                if (Servo_SetAngle(2U, MEMU_CLAW_CLOSE_DEG) == HAL_OK) {
                    g_field_nav_phase = 0U;
                    g_rescue_state = RESCUE_FIELD_TURN_TO_PLACE;
                } else {
                    MEMU_RescueFail();
                }
            }
            break;

        case RESCUE_START_FIELD_NAVIGATION:
            /*
             * CHANGDI 已经在复检通过时发送；里程计定点导航也已经在
             * TURN_TO_PLACE 完成。这里只切接收格式、复位视觉缓存，
             * 等摄像头抬到场地角度后再用左右投放区视觉帧做伺服靠近。
             */
            CAM_SetReceiveMode(CAM_RECEIVE_COLOR_TARGET);
            MEMU_ResetFieldVision();
            /* 进入场地阶段后，定点直行使用场地固定速度。 */
            Drive_SetForwardSpeed(MEMU_FIELD_CRUISE_RPM);
            if (Servo_SetAngle(MAIN_CAMERA_Y_SERVO_INDEX,
                               MAIN_CAMERA_Y_FIELD_DEG) == HAL_OK) {
                Drive_Stop();
                g_rescue_last_frame_sequence = CAM_FrameSequence;
                g_field_camera_settle_active = 1U;
                g_field_camera_settle_tick = now;
                g_field_black_wait_tick = now;
                g_rescue_state = RESCUE_FIELD_WAIT_BLACK_LINE;
            } else {
                MEMU_RescueFail();
            }
            break;

        case RESCUE_FIELD_WAIT_BLACK_LINE:
            /*
             * 切到场地模式后等待视觉帧：
             *   - 收到左右投放区帧，或旧协议黑线帧 → 进入视觉伺服靠近；
             *   - 当前不再用里程计做兜底，避免破坏已经完成的定点导航。
             */
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
                break;
            }
            /*
             * 复检时摄像头在45°，切 CHANGDI 后要先把镜头抬回场地角度。
             * 这段时间内收到的低角度黑线 y 偏大，不能拿来触发靠近结束。
             */
            if (g_field_camera_settle_active != 0U) {
                if ((uint32_t)(now - g_field_camera_settle_tick) <
                    MEMU_SERVO_SETTLE_MS) {
                    break;
                }
                g_field_camera_settle_active = 0U;
                /* 丢弃低角度阶段的黑线/投放区/y 滤波缓存，重新从场地角度取样。 */
                MEMU_ResetFieldVision();
                g_rescue_last_frame_sequence = CAM_FrameSequence;
                g_field_black_wait_tick = now;
                break;
            }
            /*
             * 新版视觉同时发送左右两个投放区帧 (11,...,12,...)；
             * 只要收到选中区域或黑线数据，就进入视觉伺服。这里不再用里程计兜底。
             */
            if ((zone_found != 0U) || (field_line_found != 0U)) {
                MEMU_ResetFieldApproachY();
                g_rescue_state = RESCUE_FIELD_APPROACH;
                break;
            }
            break;

        case RESCUE_FIELD_ODOM_APPROACH:
            /* 还没有黑线：用里程计靠近投放区；一旦收到黑线立即切视觉引导。 */
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
                break;
            }
            if (MEMU_FieldBlackFresh(now) != 0U) {
                /* 不停车，直接切回视觉引导；Drive_ForwardSteer 会接管当前轮速。 */
                MEMU_ResetFieldApproachY();
                g_rescue_state = RESCUE_FIELD_APPROACH;
                break;
            }
            if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                Drive_Stop();
                g_rescue_state = RESCUE_FIELD_WAIT_BLACK_STOP;
            }
            break;

        case RESCUE_FIELD_WAIT_BLACK_STOP:
            /* 里程计已到投放区前方但还没有黑线：停车等待黑线数据。 */
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
                break;
            }
            if (MEMU_FieldBlackFresh(now) != 0U) {
                Drive_Stop();
                MEMU_ResetFieldApproachY();
                g_rescue_state = RESCUE_FIELD_APPROACH;
            }
            break;

        case RESCUE_FIELD_TURN_TO_PLACE:
            /*
             * 复检成功后恢复里程计定点导航：
             *   阶段0：导航到投放区前方中点 (NAV_X, NAV_Y)；
             *   阶段1：到达后再摆正车身到 -90°；
             *   阶段2：摆正完成，切 CHANGDI 进入场地视觉伺服。
             */
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
                break;
            }
            if (Drive_GetState() == DRIVE_STATE_IDLE) {
                if (Drive_HasValidPose() == 0U) {
                    break;
                }
                if (g_field_nav_phase == 0U) {
                    field_pose = Drive_GetPose();
                    field_heading_deg =
                        atan2f(MEMU_FIELD_NAV_Y_MM - field_pose.y_mm,
                               MEMU_FIELD_NAV_X_MM - field_pose.x_mm) *
                        MEMU_DEG_PER_RAD;
                    if (Drive_GoTo_Angle(MEMU_FIELD_NAV_X_MM,
                                         MEMU_FIELD_NAV_Y_MM,
                                         field_heading_deg, 0U,
                                         field_heading_deg) == HAL_OK) {
                        g_field_nav_phase = 1U;
                    } else {
                        MEMU_RescueFail();
                    }
                } else if (g_field_nav_phase == 1U) {
                    /* 定点导航完成后单独把车头摆正到 -90°。 */
                    if (Go_mm(0.0f, MEMU_FINAL_HEADING_DEG) == HAL_OK) {
                        g_field_nav_phase = 2U;
                    } else {
                        MEMU_RescueFail();
                    }
                }
                break;
            }
            if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                if (g_field_nav_phase == 1U) {
                    Drive_Stop();
                    if (Go_mm(0.0f, MEMU_FINAL_HEADING_DEG) == HAL_OK) {
                        g_field_nav_phase = 2U;
                    } else {
                        MEMU_RescueFail();
                    }
                } else if (g_field_nav_phase == 2U) {
                    Drive_Stop();
                    g_field_nav_phase = 0U;
                    g_rescue_state = RESCUE_START_FIELD_NAVIGATION;
                }
            }
            break;

        case RESCUE_WAIT_REJECT_CLAW_OPEN:
            if ((uint32_t)(now - g_rescue_servo_start_tick) >=
                200U) {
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
                 * 退够了：先把夹爪闭合(50°)，等舵机到位后再往前撞，
                 * 用刚性爪口把卡住的物料顶出去。
                 */
                if (Servo_SetAngle(2U,
                                   MEMU_CLAW_CLOSE_DEG) == HAL_OK) {
                    g_rescue_servo_start_tick = now;
                    g_rescue_state = RESCUE_WAIT_REJECT_KNOCK_PREP;
                } else {
                    MEMU_RescueFail();
                }
            }
            break;

        case RESCUE_WAIT_REJECT_KNOCK_PREP:
            /* 等合爪到位，再用合爪状态往前撞。 */
            if ((uint32_t)(now - g_rescue_servo_start_tick) >=
                200U) {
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
                 * 首轮/第二轮统一回到合爪(50°)角度，摄像头回搜索角。
                 */
                g_capture_long_approach_done = 0U;
                if ((Servo_SetAngle(2U,
                                    MEMU_CLAW_CLOSE_DEG) == HAL_OK) &&
                    (Servo_SetAngle(MAIN_CAMERA_Y_SERVO_INDEX,
                                    MAIN_CAMERA_Y_SEARCH_DEG) == HAL_OK)) {
                    g_rescue_servo_start_tick = now;
                    g_rescue_state = RESCUE_WAIT_REJECT_CLAW_RETURN;
                } else {
                    MEMU_RescueFail();
                }
            }
            break;

        case RESCUE_WAIT_REJECT_CLAW_RETURN:
            if ((uint32_t)(now - g_rescue_servo_start_tick) >=
                200U) {
                /* 复检失败结束：退出 FUJIAN 复检模式，恢复 WULIAO 目标检测。 */
                if (CAM_SendCommand(MEMU_CAMERA_START_COMMAND) != HAL_OK) {
                    MEMU_RescueFail();
                    break;
                }
                CAM_SetReceiveMode(CAM_RECEIVE_TARGET_LIST);
                g_rescue_last_frame_sequence = CAM_FrameSequence;
                g_rescue_state = RESCUE_SEARCH;
            }
            break;

        case RESCUE_FIELD_APPROACH:
            /*
             * 视觉伺服靠近：优先用视觉串口发来的选中左右投放区中心 x 纠偏；
             * 没有投放区帧时，才回退用旧协议黑线 x 纠偏。
             * 到达 y 阈值后直接执行投放，不再摆正车身、不再做 ALIGN_X。
             */
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
                break;
            }
            if (new_frame == 0U) break;
            if ((zone_found == 0U) && (field_line_found == 0U)) {
                /* 视觉数据丢失时先停车等待，不再盲走，也不切回旧里程计流程。 */
                Drive_Stop();
                break;
            }

            field_steer_rpm = MEMU_FieldSteerRpm(
                (uint8_t)((zone_found != 0U) || (field_line_found != 0U)),
                (zone_found != 0U) ? (float)zone_x
                                   : g_field_black_x_filtered);

            if ((field_approach_y_valid != 0U) &&
                (g_field_approach_y_window_count >=
                 MEMU_FIELD_APPROACH_Y_WINDOW_SIZE)) {
                if (g_field_approach_y_output >=
                    (float)MEMU_FIELD_APPROACH_STOP_Y_MIN) {
                    if (g_field_approach_y_confirm_count < 0xFFU) {
                        g_field_approach_y_confirm_count++;
                    }
                } else {
                    g_field_approach_y_confirm_count = 0U;
                }
            } else {
                g_field_approach_y_confirm_count = 0U;
            }

            if (g_field_approach_y_confirm_count >=
                MEMU_FIELD_APPROACH_Y_CONFIRM_FRAMES) {
                Drive_Stop();
                if (Servo_SetAngle(2U,
                                   MEMU_CLAW_OPEN_BIG_DEG) != HAL_OK) {
                    MEMU_RescueFail();
                } else {
                    g_rescue_servo_start_tick = now;
                    g_rescue_state = RESCUE_FIELD_DELIVER_CLAW_OPEN;
                }
                break;
            }

            g_telemetry_steer_rpm = field_steer_rpm;
            g_telemetry_forward_rpm = MEMU_FIELD_APPROACH_RPM;
            if (Drive_ForwardSteer(MEMU_FIELD_APPROACH_RPM,
                                   field_steer_rpm) != HAL_OK) {
                MEMU_RescueFail();
            }
            break;

        case RESCUE_FIELD_ALIGN_X:
            /*
             * 黑线归中：
             *   1) 先原地摆正到 -90°；
             *   2) 测黑线 x 与 MEMU_IMAGE_CENTER_X 的偏差；
             *   3) 黑线在左 → 转到180°、前进按偏差比例算出的距离、
             *      再转回-90°；黑线在右 → 转到0°、前进、再转回-90°；
             *   4) 再测偏差，直到偏差进入容差，然后停车结束。
             */
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
                break;
            }
            if (g_field_align_phase == 0U) {
                /* 先摆正到 -90°。 */
                if (Drive_GetState() == DRIVE_STATE_IDLE) {
                    if (Go_mm(0.0f, MEMU_FINAL_HEADING_DEG) != HAL_OK) {
                        MEMU_RescueFail();
                    }
                } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                    Drive_Stop();
                    g_field_align_phase = 1U;
                    g_field_align_tick = now;
                }
                break;
            }
            if (g_field_align_phase == 1U) {
                if ((uint32_t)(now - g_field_align_tick) <
                    MEMU_FIELD_ALIGN_STOP_SETTLE_MS) {
                    break;
                }
                if (MEMU_FieldBlackFresh(now) == 0U) {
                    /* 黑线串口数据失效/丢失：不要停在归中状态，退回视觉导航。 */
                    Drive_Stop();
                    MEMU_ResetFieldApproachY();
                    g_rescue_state = RESCUE_FIELD_APPROACH;
                    break;
                }
                if (new_frame == 0U) break;
                {
                    float error_px;

                    error_px = g_field_black_x_filtered -
                               (float)MEMU_IMAGE_CENTER_X;
                    if ((error_px <= MEMU_FIELD_ALIGN_TOL_PX) &&
                        (error_px >= -MEMU_FIELD_ALIGN_TOL_PX)) {
                        Drive_Stop();
                        g_rescue_state = RESCUE_FIELD_DELIVER_TURN1;
                        break;
                    }

                    g_field_align_lateral_heading_deg =
                        (error_px < 0.0f) ?
                        MEMU_FIELD_ALIGN_LEFT_HEADING_DEG :
                        MEMU_FIELD_ALIGN_RIGHT_HEADING_DEG;
                    g_field_align_shift_mm =
                        fabsf(error_px) *
                        MEMU_FIELD_ALIGN_SHIFT_MM_PER_PX;

                    if (Go_mm(0.0f,
                              g_field_align_lateral_heading_deg) == HAL_OK) {
                        g_field_align_phase = 2U;
                    } else {
                        MEMU_RescueFail();
                    }
                }
                break;
            }
            if (g_field_align_phase == 2U) {
                /* 转到横向朝向；到位后按偏差距离直行横移。 */
                if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                    Drive_Stop();
                    if (Go_mm(g_field_align_shift_mm,
                              g_field_align_lateral_heading_deg) == HAL_OK) {
                        g_field_align_phase = 3U;
                    } else {
                        MEMU_RescueFail();
                    }
                }
                break;
            }
            if (g_field_align_phase == 3U) {
                /* 横移完成后再转回 -90°，准备重新测黑线偏差。 */
                if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                    Drive_Stop();
                    if (Go_mm(0.0f, MEMU_FINAL_HEADING_DEG) == HAL_OK) {
                        g_field_align_phase = 4U;
                    } else {
                        MEMU_RescueFail();
                    }
                }
                break;
            }
            if (g_field_align_phase == 4U) {
                if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                    Drive_Stop();
                    g_field_align_phase = 1U;
                    g_field_align_tick = now;
                }
            }
            break;

        case RESCUE_FIELD_DELIVER_TURN1:
            /* 绿/黑：转到180°；橙：转到0°。 */
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
                break;
            }
            if (Drive_GetState() == DRIVE_STATE_IDLE) {
                field_heading_deg = (g_captured_is_casualty != 0U) ?
                    MEMU_FIELD_DELIVER_RIGHT_HEADING_DEG :
                    MEMU_FIELD_DELIVER_LEFT_HEADING_DEG;
                if (Go_mm(0.0f, field_heading_deg) != HAL_OK) {
                    MEMU_RescueFail();
                }
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                Drive_Stop();
                g_rescue_state = RESCUE_FIELD_DELIVER_STRAIGHT1;
            }
            break;

        case RESCUE_FIELD_DELIVER_STRAIGHT1:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
                break;
            }
            if (Drive_GetState() == DRIVE_STATE_IDLE) {
                field_heading_deg = (g_captured_is_casualty != 0U) ?
                    MEMU_FIELD_DELIVER_RIGHT_HEADING_DEG :
                    MEMU_FIELD_DELIVER_LEFT_HEADING_DEG;
                if (Go_mm(MEMU_FIELD_DELIVER_STRAIGHT1_MM,
                          field_heading_deg) != HAL_OK) {
                    MEMU_RescueFail();
                }
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                Drive_Stop();
                g_rescue_state = RESCUE_FIELD_DELIVER_TURN2;
            }
            break;

        case RESCUE_FIELD_DELIVER_TURN2:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
                break;
            }
            if (Drive_GetState() == DRIVE_STATE_IDLE) {
                if (Go_mm(0.0f, MEMU_FINAL_HEADING_DEG) != HAL_OK) {
                    MEMU_RescueFail();
                }
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                Drive_Stop();
                g_rescue_state = RESCUE_FIELD_DELIVER_STRAIGHT2;
            }
            break;

        case RESCUE_FIELD_DELIVER_STRAIGHT2:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
                break;
            }
            if (Drive_GetState() == DRIVE_STATE_IDLE) {
                if (Go_mm(MEMU_FIELD_DELIVER_STRAIGHT2_MM,
                          MEMU_FINAL_HEADING_DEG) != HAL_OK) {
                    MEMU_RescueFail();
                }
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                Drive_Stop();
                if (Servo_SetAngle(MAIN_PUSHER_SERVO_INDEX,
                                   MAIN_PUSHER_UP_DEG) != HAL_OK) {
                    MEMU_RescueFail();
                } else {
                    g_rescue_servo_start_tick = now;
                    g_rescue_state = RESCUE_FIELD_DELIVER_PUSHER_UP;
                }
            }
            break;

        case RESCUE_FIELD_DELIVER_PUSHER_UP:
            if ((uint32_t)(now - g_rescue_servo_start_tick) >=
                MEMU_SERVO_SETTLE_MS) {
                g_rescue_state = RESCUE_FIELD_DELIVER_PUSH;
            }
            break;

        case RESCUE_FIELD_DELIVER_PUSH:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
                break;
            }
            if (Drive_GetState() == DRIVE_STATE_IDLE) {
                /* 不重新摆航向，沿当前车头方向往前推进。 */
                if (Go_Line_mm(MEMU_FIELD_DELIVER_PUSH_MM) != HAL_OK) {
                    MEMU_RescueFail();
                }
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                Drive_Stop();
                START_FLAG = 1U;
                if (g_delivered_count < 0xFFU) {
                    g_delivered_count++;
                }
                if (MEMU_MoveBackward(MEMU_FIELD_BACK_OFF_MM) == HAL_OK) {
                    g_rescue_state = RESCUE_FIELD_BACK_OFF;
                } else {
                    MEMU_RescueFail();
                }
            }
            break;

        case RESCUE_FIELD_DELIVER_CLAW_OPEN:
            /*
             * 视觉伺服到达后已经打开夹爪，这里等开爪到位后抬起推台。
             */
            if ((uint32_t)(now - g_rescue_servo_start_tick) >=
                MEMU_SERVO_SETTLE_MS) {
                if (Servo_SetAngle(MAIN_PUSHER_SERVO_INDEX,
                                   MAIN_PUSHER_UP_DEG) != HAL_OK) {
                    MEMU_RescueFail();
                } else {
                    g_rescue_servo_start_tick = now;
                    g_rescue_state = RESCUE_FIELD_DELIVER_PUSHER_UP;
                }
            }
            break;

        case RESCUE_FIELD_BACK_OFF:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                /* 推进后后退，先放下推台，再合起夹爪。 */
                if ((Servo_SetAngle(MAIN_PUSHER_SERVO_INDEX,
                                    MAIN_PUSHER_DOWN_DEG) != HAL_OK) ||
                    (Servo_SetAngle(2U,
                                    MEMU_CLAW_CLOSE_DEG) != HAL_OK)) {
                    MEMU_RescueFail();
                } else {
                    g_rescue_servo_start_tick = now;
                    g_rescue_state = RESCUE_FIELD_RETREAT;
                }
            }
            break;

        case RESCUE_FIELD_RETREAT:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                if ((uint32_t)(now - g_rescue_servo_start_tick) <
                    MEMU_SERVO_SETTLE_MS) {
                    break;
                }
                Drive_Stop();
                /*
                 * 放置完成、推进后已经后退、放下推台并合爪后校准里程计：
                 * 按刚放下的物料类别，把位姿直接对齐到对应投放区的坐标
                 * （绿/黑 → 区域1，橙 → 区域2），抵掉视觉接近/投放阶段的累计误差。
                 * 不再额外要求摆正车身，航向保持当前值。
                 */
                {
                    Drive_Pose place_pose;
                    float calibrate_x_mm;
                    float calibrate_y_mm;

                    place_pose = Drive_GetPose();
                    if (g_captured_is_casualty != 0U) {
                        calibrate_x_mm = MEMU_FIELD_PLACE2_X_MM;
                        calibrate_y_mm = MEMU_FIELD_PLACE2_Y_MM;
                    } else {
                        calibrate_x_mm = MEMU_FIELD_PLACE1_X_MM;
                        calibrate_y_mm = MEMU_FIELD_PLACE1_Y_MM;
                    }
                    Drive_SetPose(calibrate_x_mm, calibrate_y_mm,
                                  place_pose.heading_deg);
                }
                /* 撤退到位后通知摄像头恢复物资识别，并切回目标解析模式。 */
                if (CAM_SendCommand(MEMU_CAMERA_START_COMMAND) != HAL_OK) {
                    MEMU_RescueFail();
                    break;
                }
                CAM_SetReceiveMode(CAM_RECEIVE_TARGET_LIST);
                Drive_SetForwardSpeed(0.0f);
                g_secondary_lock_type = MEMU_SECONDARY_LOCK_NONE;
                /* 新一轮抓取：预前进、蓝色撞开的机会重新给一次。 */
                g_capture_long_approach_done = 0U;
                g_near_isolate_retry = 0U;

                g_blue_knock_count = 0U;
                g_blue_knock_forward_mm = MEMU_BLUE_KNOCK_DEFAULT_MM;
                g_first_target_lock_valid = 0U;
                g_first_target_lock_x = 0;
                g_first_target_lock_y = 0;
                MEMU_BlacklistClear();
                if (Servo_SetAngle(MAIN_CAMERA_Y_SERVO_INDEX,
                                   MAIN_CAMERA_Y_SEARCH_DEG) != HAL_OK) {
                    MEMU_RescueFail();
                    break;
                }
                if (Servo_SetAngle(2U,
                                   MEMU_CLAW_CLOSE_DEG) != HAL_OK) {
                    MEMU_RescueFail();
                    break;
                }
                /* 投放结束、开始搜索下一轮前，把前面推台放回默认 90° 铲刀状态。 */
                if (Servo_SetAngle(MAIN_PUSHER_SERVO_INDEX,
                                   MAIN_PUSHER_DOWN_DEG) != HAL_OK) {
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

void MEMU_GetTelemetry(Menu_Telemetry *out)
{
    uint32_t now;
    uint8_t zone_index;
    Drive_Pose pose;

    if (out == NULL) return;

    memset(out, 0, sizeof(*out));
    now = HAL_GetTick();
    pose = Drive_GetPose();

    out->rescue_state = (uint8_t)g_rescue_state;
    out->drive_state = (uint8_t)Drive_GetState();
    out->pose_valid = Drive_HasValidPose();
    out->x_mm = pose.x_mm;
    out->y_mm = pose.y_mm;
    out->heading_deg = pose.heading_deg;
    out->yaw_rate_dps = Drive_GetYawRateDps();

    out->target_found = g_telemetry_target_found;
    out->target_type = g_rescue_target.type;
    out->target_x = g_rescue_target.x;
    out->target_y = g_rescue_target.y;
    out->target_distance_mm = g_rescue_target.distance_mm;

    out->black_found = (uint8_t)(g_field_black_seen != 0U);
    out->black_fresh = MEMU_FieldBlackFresh(now);
    out->black_x_raw = g_field_black_x;
    out->black_x_filtered = g_field_black_x_filtered;
    out->black_y = g_field_black_y;

    out->y_raw = g_telemetry_y_raw;
    out->y_lowpass = g_field_approach_y_filtered;
    out->y_output = g_field_approach_y_output;
    out->y_confirm = g_field_approach_y_confirm_count;

    zone_index = (g_captured_is_casualty != 0U) ? 1U : 0U;
    if ((g_field_zone_seen[zone_index] != 0U) &&
        ((uint32_t)(now - g_field_zone_tick[zone_index]) <=
         (uint32_t)MEMU_FIELD_HOLD_MS)) {
        out->zone_found = 1U;
        out->zone_x = g_field_zone_x[zone_index];
        out->zone_y = g_field_zone_y[zone_index];
    }

    out->odom_active =
        (uint8_t)(g_rescue_state == RESCUE_FIELD_ODOM_APPROACH);
    out->steer_rpm = g_telemetry_steer_rpm;
    out->forward_rpm = g_telemetry_forward_rpm;
    out->left_rpm = g_drive_last_left_rpm;
    out->right_rpm = g_drive_last_right_rpm;

    out->align_phase = g_field_align_phase;
    out->align_shift_mm = g_field_align_shift_mm;

    out->capture_type = g_capture_sample_type;
    out->captured_casualty = g_captured_is_casualty;
    out->start_flag = START_FLAG;
    out->delivered_count = g_delivered_count;

    out->camera_frame_sequence = CAM_FrameSequence;
    out->camera_mode = CAM_ModeFlag;
    out->drive_fault_flags = g_drive_fault_flags;
}
