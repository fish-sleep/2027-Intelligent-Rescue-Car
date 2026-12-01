#include "memu.h"

#include "CAM.h"
#include "drive.h"
#include "servo.h"

#include <math.h>

typedef enum {
    MEMU_RESCUE_WAIT_START_CENTER = 0,
    MEMU_RESCUE_WAIT_START_FRAME,
    MEMU_RESCUE_SEARCH,
    MEMU_RESCUE_SEARCH_TURNING,
    MEMU_RESCUE_TRACKING,
    MEMU_RESCUE_WAIT_TARGET_ADJUST,
    MEMU_RESCUE_BLUE_ESCAPE_FORWARD,
    MEMU_RESCUE_BLUE_ESCAPE_FIRST_TURN,
    MEMU_RESCUE_BLUE_ESCAPE_FIRST_BACKWARD,
    MEMU_RESCUE_BLUE_ESCAPE_RETURN_TURN,
    MEMU_RESCUE_BLUE_ESCAPE_FINAL_BACKWARD,
    MEMU_RESCUE_WAIT_CAPTURE_FRAME_OPEN,
    MEMU_RESCUE_WAIT_CAPTURE_FORWARD,
    MEMU_RESCUE_WAIT_FRAME_CLOSE,
    MEMU_RESCUE_WAIT_CAMERA_LOWER,
    MEMU_RESCUE_WAIT_CAMERA_INSPECTION,
    MEMU_RESCUE_WAIT_CONFIRM_FRAME_OPEN,
    MEMU_RESCUE_START_FIELD_NAVIGATION,
    MEMU_RESCUE_WAIT_REJECT_FRAME_OPEN,
    MEMU_RESCUE_WAIT_REJECT_BACKWARD,
    MEMU_RESCUE_WAIT_REJECT_FRAME_RETURN,
    MEMU_RESCUE_WAIT_REJECT_BLUE_FORWARD,
    MEMU_RESCUE_WAIT_REJECT_BLUE_LEFT_TURN,
    MEMU_RESCUE_WAIT_FINAL_HEADING,
    MEMU_RESCUE_FIELD_SEARCH_PURPLE,
    MEMU_RESCUE_FIELD_APPROACH_PURPLE,
    MEMU_RESCUE_FIELD_BLACK_TURNING,
    MEMU_RESCUE_FIELD_BLACK_RETURN_TURNING,
    MEMU_RESCUE_FIELD_BLACK_ADJUST_BACK,
    MEMU_RESCUE_FIELD_BLACK_ADJUST_TURNING,
    MEMU_RESCUE_FIELD_WAIT_FRAME_OPEN,
    MEMU_RESCUE_FIELD_AFTER_PRE_ALIGN,
    MEMU_RESCUE_FIELD_WAIT_BETWEEN_FRAME_OPEN,
    MEMU_RESCUE_FIELD_AFTER_ALIGN_FORWARD,
    MEMU_RESCUE_FIELD_AFTER_ALIGN_BACKWARD,
    MEMU_RESCUE_WAIT_RESTART_HEADING,
    MEMU_RESCUE_STOPPED,
    MEMU_RESCUE_ERROR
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
#define MEMU_SECONDARY_X_MIN               (250)
#define MEMU_SECONDARY_X_MAX               (340)
#define MEMU_SECONDARY_Y_MIN               (260)
#define MEMU_SECONDARY_Y_MAX               (330)
#define MEMU_SECONDARY_LOCK_NONE            (0U)
#define MEMU_SECONDARY_LOCK_ORANGE          (1U)
#define MEMU_SECONDARY_LOCK_GREEN_BLACK     (2U)
#define MEMU_MULTI_TARGET_X_MIN            (240)
#define MEMU_MULTI_TARGET_X_MAX            (330)
#define MEMU_MULTI_TARGET_Y_MIN            (220)
#define MEMU_MULTI_TARGET_Y_MAX            (310)
#define MEMU_FIRST_GREEN_X_MIN             (280)
#define MEMU_FIRST_GREEN_X_MAX             (330)
#define MEMU_FIRST_GREEN_Y_MIN             (250)
#define MEMU_FIRST_GREEN_Y_MAX             (350)
#define MEMU_MULTI_GREEN_Y_SPREAD_MAX      (40)
#define MEMU_MULTI_TARGET_MIN_COUNT        (2U) /* 不分颜色，且带内必须有绿色 */
#define MEMU_GREEN_ALIGN_STEP_DEG          (5.0f)
#define MEMU_MULTI_ALIGN_STEP_DEG          (15.0f)
/* 图像 X 增大表示目标在右侧；若摄像头画面镜像，只需改成 -1.0f。 */
#define MEMU_TARGET_TURN_SIGN              (1.0f)
/* drive.h 中正角为顺时针：左转减 15°，图像目标偏左时减 5°。 */
#define MEMU_SEARCH_TURN_STEP_DEG          (-15.0f)
#define MEMU_APPROACH_FAR_Y_MIN            (20)
#define MEMU_APPROACH_MIN_STEP_MM          (30.0f)
#define MEMU_CAPTURE_FORWARD_MM            (100.0f)
#define MEMU_CAPTURE_FINAL_FORWARD_MM      (150.0f)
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
#define MEMU_CAMERA_Y_FIELD_DEG            (50.0f)
#define MEMU_CONFIRM_FRAME_OPEN_DEG         (0.0f)
#define MEMU_CONFIRM_FRAME_OPEN_HOLD_MS     (200U)
#define MEMU_REJECT_FRAME_RETURN_DEG        (15.0f)
#define MEMU_SECONDARY_FRAME_RETURN_DEG     (40.0f)
#define MEMU_FIELD_RETURN_FRAME_DEG         (25.0f)
#define MEMU_REJECT_BACKWARD_MM             (200.0f)
#define MEMU_REJECT_BLUE_FORWARD_MM         (180.0f)
#define MEMU_REJECT_BLUE_LEFT_TURN_DEG      (-50.0f)
#define MEMU_SECONDARY_RESTART_HEADING_DEG  (90.0f)
#define MEMU_FINAL_HEADING_DEG             (-90.0f)
#define MEMU_FIELD_PURPLE_TARGET_TYPE      (1U)
#define MEMU_FIELD_BLACK_TARGET_TYPE       (2U)
#define MEMU_FIELD_PURPLE_Y_MIN            (300)
#define MEMU_FIELD_PURPLE_Y_MAX            (330)
#define MEMU_FIELD_BLACK_X_LOW             (40)
#define MEMU_FIELD_BLACK_X_MIDDLE_LOW      (230)
#define MEMU_FIELD_BLACK_X_MIDDLE_HIGH     (400)
#define MEMU_FIELD_BLACK_X_HIGH            (590)
#define MEMU_FIELD_PURPLE_X_MIDDLE         (330)
#define MEMU_FIELD_HEADING_TOLERANCE_DEG   (3.0f)
#define MEMU_FIELD_MOVE_STEP_MM            (30.0f)
#define MEMU_FIELD_SCAN_STEP_DEG           (15.0f)
#define MEMU_FIELD_LEFT_SCAN_MAX_COUNT     (6U)
#define MEMU_FIELD_RETURN_TURN_DEG         (90.0f)
#define MEMU_FIELD_PRE_ALIGN_SHORT_MM      (150.0f)
#define MEMU_FIELD_PRE_ALIGN_OFFSET_MM     (150.0f)
#define MEMU_FIELD_PRE_ALIGN_MEDIUM_MM     (200.0f)
#define MEMU_FIELD_PRE_ALIGN_LONG_MM       (250.0f)
#define MEMU_FIELD_PRE_ALIGN_EXTRA_MM      (350.0f)
#define MEMU_FIELD_PRE_ALIGN_FORWARD_DEG   (0.0f)
#define MEMU_FIELD_PRE_ALIGN_BACKWARD_DEG  (180.0f)
#define MEMU_FIELD_AFTER_ALIGN_MM          (400.0f)
#define MEMU_FIELD_FINAL_MOVE_MM           (400.0f)
#define MEMU_FIELD_AFTER_ALIGN_HEADING_DEG (-110.0f)
#define MEMU_FIELD_ORANGE_ALIGN_HEADING_DEG (-70.0f)
#define MEMU_FIELD_COMMON_HEADING_DEG      (-90.0f)
#define MEMU_FIELD_FINAL_BACKWARD_MM       (1000.0f)
#define MEMU_FIELD_CRUISE_RPM               (80.0f)
#define MEMU_FIELD_AFTER_ALIGN_RPM          (80.0f)
#define MEMU_RAD_PER_DEG                   (0.017453292519943295f)
#define MEMU_CAMERA_START_COMMAND          "WULIAO"
#define MEMU_CAPTURED_COMMAND              "CHANGDI"

volatile uint8_t START_FLAG = 0U;

static MEMU_RescueState g_rescue_state = MEMU_RESCUE_STOPPED;
static CAM_Target g_rescue_target;
static uint32_t g_rescue_last_frame_sequence;
static uint32_t g_rescue_servo_start_tick;
static CAM_Target g_camera_targets[CAM_MAX_TARGET_COUNT];
static int8_t g_field_scan_direction;
static uint8_t g_field_left_scan_count;
static uint8_t g_field_approach_forward;
static float g_field_adjust_delta_deg;
static float g_field_pre_align_distance_mm;
static float g_field_pre_align_heading_deg;
static float g_field_after_align_heading_deg = MEMU_FIELD_AFTER_ALIGN_HEADING_DEG;
static float g_field_route_frame_deg = MEMU_CONFIRM_FRAME_OPEN_DEG;
static uint8_t g_field_open_frame_between_moves;
static uint8_t g_captured_target_is_orange;
static uint8_t g_secondary_lock_type;
static uint8_t g_inspection_frame_count;
static uint8_t g_inspection_success_count;
static uint8_t g_inspection_orange_success_count;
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
    g_rescue_state = MEMU_RESCUE_ERROR;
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

static void MEMU_FindFieldTargets(const CAM_Target *targets,
                                  uint8_t target_count,
                                  uint8_t *purple_found,
                                  CAM_Target *purple_target,
                                  uint8_t *black_found,
                                  CAM_Target *black_target)
{
    uint8_t index;

    *purple_found = 0U;
    *black_found = 0U;
    for (index = 0U; index < target_count; index++) {
        if ((targets[index].type == (int32_t)MEMU_FIELD_PURPLE_TARGET_TYPE) &&
            (*purple_found == 0U)) {
            *purple_target = targets[index];
            *purple_found = 1U;
        } else if ((targets[index].type == (int32_t)MEMU_FIELD_BLACK_TARGET_TYPE) &&
                   (*black_found == 0U)) {
            *black_target = targets[index];
            *black_found = 1U;
        }
    }
}

static void MEMU_ResetFieldRoute(void)
{
    g_field_pre_align_distance_mm = 0.0f;
    g_field_pre_align_heading_deg = 0.0f;
    g_field_after_align_heading_deg = MEMU_FIELD_COMMON_HEADING_DEG;
    g_field_route_frame_deg = MEMU_CONFIRM_FRAME_OPEN_DEG;
    g_field_open_frame_between_moves = 0U;
}

static void MEMU_SelectFieldRouteWithoutBlack(int32_t purple_x)
{
    MEMU_ResetFieldRoute();
    g_field_pre_align_distance_mm =
        (purple_x < MEMU_FIELD_PURPLE_X_MIDDLE) ?
        MEMU_FIELD_PRE_ALIGN_EXTRA_MM : MEMU_FIELD_PRE_ALIGN_OFFSET_MM;
    g_field_route_frame_deg = MEMU_CAPTURE_FRAME_CLOSE_DEG;
    g_field_open_frame_between_moves = 1U;

    if (g_captured_target_is_orange != 0U) {
        g_field_pre_align_heading_deg =
            (purple_x < MEMU_FIELD_PURPLE_X_MIDDLE) ?
            MEMU_FIELD_PRE_ALIGN_FORWARD_DEG :
            MEMU_FIELD_PRE_ALIGN_BACKWARD_DEG;
    } else {
        g_field_pre_align_heading_deg =
            (purple_x < MEMU_FIELD_PURPLE_X_MIDDLE) ?
            MEMU_FIELD_PRE_ALIGN_BACKWARD_DEG :
            MEMU_FIELD_PRE_ALIGN_FORWARD_DEG;
    }
}

static void MEMU_SelectFieldRouteWithBlack(int32_t black_x)
{
    MEMU_ResetFieldRoute();

    if (g_captured_target_is_orange != 0U) {
        if (black_x < MEMU_FIELD_BLACK_X_LOW) {
            g_field_pre_align_distance_mm = MEMU_FIELD_PRE_ALIGN_LONG_MM;
            g_field_pre_align_heading_deg = MEMU_FIELD_PRE_ALIGN_FORWARD_DEG;
            g_field_route_frame_deg = MEMU_CAPTURE_FRAME_CLOSE_DEG;
        } else if (black_x <= MEMU_FIELD_BLACK_X_MIDDLE_LOW) {
            g_field_pre_align_distance_mm = MEMU_FIELD_PRE_ALIGN_MEDIUM_MM;
            g_field_pre_align_heading_deg = MEMU_FIELD_PRE_ALIGN_FORWARD_DEG;
            g_field_route_frame_deg = MEMU_CAPTURE_FRAME_CLOSE_DEG;
        } else if (black_x <= MEMU_FIELD_BLACK_X_MIDDLE_HIGH) {
            g_field_pre_align_distance_mm = MEMU_FIELD_PRE_ALIGN_SHORT_MM;
            g_field_pre_align_heading_deg = MEMU_FIELD_PRE_ALIGN_FORWARD_DEG;
            g_field_route_frame_deg = MEMU_CAPTURE_FRAME_CLOSE_DEG;
        } else if (black_x <= MEMU_FIELD_BLACK_X_HIGH) {
            /* 该范围直接沿 -90° 前进 400 mm。 */
        } else {
            g_field_pre_align_distance_mm = MEMU_FIELD_PRE_ALIGN_OFFSET_MM;
            g_field_pre_align_heading_deg = MEMU_FIELD_PRE_ALIGN_BACKWARD_DEG;
            g_field_route_frame_deg = MEMU_CAPTURE_FRAME_CLOSE_DEG;
        }
    } else {
        if (black_x < MEMU_FIELD_BLACK_X_LOW) {
            g_field_pre_align_distance_mm = MEMU_FIELD_PRE_ALIGN_LONG_MM;
            g_field_pre_align_heading_deg = MEMU_FIELD_PRE_ALIGN_BACKWARD_DEG;
            g_field_route_frame_deg = MEMU_CAPTURE_FRAME_CLOSE_DEG;
        } else if (black_x <= MEMU_FIELD_BLACK_X_MIDDLE_LOW) {
            g_field_pre_align_distance_mm = MEMU_FIELD_PRE_ALIGN_MEDIUM_MM;
            g_field_pre_align_heading_deg = MEMU_FIELD_PRE_ALIGN_BACKWARD_DEG;
            g_field_route_frame_deg = MEMU_CAPTURE_FRAME_CLOSE_DEG;
        } else if (black_x <= MEMU_FIELD_BLACK_X_MIDDLE_HIGH) {
            g_field_pre_align_distance_mm = MEMU_FIELD_PRE_ALIGN_SHORT_MM;
            g_field_pre_align_heading_deg = MEMU_FIELD_PRE_ALIGN_BACKWARD_DEG;
            g_field_route_frame_deg = MEMU_CAPTURE_FRAME_CLOSE_DEG;
        } else if (black_x <= MEMU_FIELD_BLACK_X_HIGH) {
            /* 该范围直接沿 -90° 前进 400 mm。 */
        } else {
            g_field_pre_align_distance_mm = MEMU_FIELD_PRE_ALIGN_OFFSET_MM;
            g_field_pre_align_heading_deg = MEMU_FIELD_PRE_ALIGN_FORWARD_DEG;
            g_field_route_frame_deg = MEMU_CAPTURE_FRAME_CLOSE_DEG;
        }
    }
    /* 所有两段式投放路线均在第一段到达后将机械框打开到 40°。 */
    g_field_open_frame_between_moves =
        (uint8_t)(g_field_pre_align_distance_mm > 0.0f);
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
             * Y 合格目标中优先选 X 已在 280～330 的；否则选离该区间最近的。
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

/* 开始框取：先把机械框张开(0°)罩住物体，等伺服稳定后再前进。 */
static HAL_StatusTypeDef MEMU_StartCapture(void)
{
    if (Servo_SetAngle(2U, MEMU_CONFIRM_FRAME_OPEN_DEG) != HAL_OK) {
        return HAL_ERROR;
    }
    g_rescue_servo_start_tick = HAL_GetTick();
    g_rescue_state = MEMU_RESCUE_WAIT_CAPTURE_FRAME_OPEN;
    return HAL_OK;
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

    (void)target_count;
    (void)green_target_count;
    (void)band_target_count;
    (void)group_y_min;
    (void)group_y_max;

    if ((x_first_adjust != 0U) &&
        ((target->x < MEMU_FIRST_GREEN_X_MIN) ||
         (target->x > MEMU_FIRST_GREEN_X_MAX))) {
        /* 紧密多目标组固定向右转 5°，直到所选目标 X 合格。 */
        status = MEMU_TurnRelative(MEMU_GREEN_ALIGN_STEP_DEG);
    } else if (target->y < MEMU_FIRST_GREEN_Y_MIN) {
        /* 普通分支先调 Y；紧密组则在 X 合格后才会进入这里。 */
        status = Go_Line_mm(MEMU_CAPTURE_FORWARD_MM);
    } else if (target->y > MEMU_FIRST_GREEN_Y_MAX) {
        status = MEMU_MoveBackward(MEMU_APPROACH_MIN_STEP_MM);
    } else if (target->x > MEMU_FIRST_GREEN_X_MAX) {
        /* X>330 时小车向右转 5°。 */
        status = MEMU_TurnRelative(MEMU_GREEN_ALIGN_STEP_DEG);
    } else if (target->x < MEMU_FIRST_GREEN_X_MIN) {
        /* X<280 时小车向左转 5°。 */
        status = MEMU_TurnRelative(-MEMU_GREEN_ALIGN_STEP_DEG);
    } else {
        /* Y=250～350 且 X=280～330，先张开机械框，再前进 150 mm 框取。 */
        return MEMU_StartCapture();
    }

    if (status == HAL_OK) g_rescue_state = MEMU_RESCUE_WAIT_TARGET_ADJUST;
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
static HAL_StatusTypeDef MEMU_AdjustSecondaryTargetGroup(
    const CAM_Target *targets,
    uint8_t target_count)
{
    CAM_Target selected_target;
    CAM_Target conflict_target;
    HAL_StatusTypeDef status;
    uint8_t pass;
    uint8_t index;
    uint8_t selected_found;
    uint8_t conflict_found;
    int32_t center_x;
    int32_t center_y;
    int32_t score;
    int32_t best_score;
    int32_t delta_x;
    int32_t delta_y;

    if ((targets == NULL) || (target_count == 0U)) return HAL_ERROR;

    center_x = (MEMU_SECONDARY_X_MIN + MEMU_SECONDARY_X_MAX) / 2;
    center_y = (MEMU_SECONDARY_Y_MIN + MEMU_SECONDARY_Y_MAX) / 2;
    selected_found = 0U;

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
            if ((selected_found == 0U) || (score < best_score)) {
                selected_target = targets[index];
                best_score = score;
                selected_found = 1U;
            }
        }
        if (selected_found != 0U) break;
        g_secondary_lock_type = MEMU_SECONDARY_LOCK_NONE;
    }

    if (selected_found == 0U) return HAL_ERROR;
    if (g_secondary_lock_type == MEMU_SECONDARY_LOCK_NONE) {
        g_secondary_lock_type =
            (selected_target.type == (int32_t)MEMU_ORANGE_TARGET_TYPE) ?
            MEMU_SECONDARY_LOCK_ORANGE : MEMU_SECONDARY_LOCK_GREEN_BLACK;
    }

    if (selected_target.x < MEMU_SECONDARY_X_MIN) {
        status = MEMU_TurnRelative(-MEMU_GREEN_ALIGN_STEP_DEG);
    } else if (selected_target.x > MEMU_SECONDARY_X_MAX) {
        status = MEMU_TurnRelative(MEMU_GREEN_ALIGN_STEP_DEG);
    } else if (selected_target.y < MEMU_SECONDARY_Y_MIN) {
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
            return MEMU_StartCapture();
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

    if (status == HAL_OK) g_rescue_state = MEMU_RESCUE_WAIT_TARGET_ADJUST;
    return status;
}

HAL_StatusTypeDef MEMU_Init(void)
{
    /* 中心坐标由 main.c 设置，这里只初始化摄像头和后续流程。 */
    /* 新一轮任务从物资识别阶段开始，恢复按距离自动调速。 */
    START_FLAG = 0U;
    g_field_pre_align_distance_mm = 0.0f;
    g_field_pre_align_heading_deg = 0.0f;
    g_field_after_align_heading_deg = MEMU_FIELD_AFTER_ALIGN_HEADING_DEG;
    g_field_route_frame_deg = MEMU_CONFIRM_FRAME_OPEN_DEG;
    g_field_open_frame_between_moves = 0U;
    g_captured_target_is_orange = 0U;
    g_field_approach_forward = 0U;
    g_secondary_lock_type = MEMU_SECONDARY_LOCK_NONE;
    g_inspection_frame_count = 0U;
    g_inspection_success_count = 0U;
    g_inspection_orange_success_count = 0U;
    g_reject_blue_behind = 0U;
    g_blue_escape_first_turn_deg = 0.0f;
    g_blue_escape_return_turn_deg = 0.0f;
    Drive_SetForwardSpeed(0.0f);
    if (CAM_SendCommand(MEMU_CAMERA_START_COMMAND) != HAL_OK) {
        MEMU_RescueFail();
        return HAL_ERROR;
    }

    CAM_SetReceiveMode(CAM_RECEIVE_TARGET_LIST);
    g_rescue_last_frame_sequence = CAM_FrameSequence;
    g_rescue_servo_start_tick = 0U;
    g_rescue_state = MEMU_RESCUE_WAIT_START_CENTER;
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
    uint8_t field_target_count;
    uint8_t purple_found;
    uint8_t black_found;
    int32_t frame_y_min;
    int32_t frame_y_max;
    int32_t inspection_max_non_blue_y;
    int32_t inspection_max_blue_y;
    int32_t max_blue_y;
    int32_t max_non_blue_y;
    Drive_Pose field_pose;
    uint8_t index;
    CAM_Target purple_target;
    CAM_Target black_target;
    CAM_Target dominant_blue_target;

    now = HAL_GetTick();
    frame_sequence = CAM_FrameSequence;
    new_frame = (uint8_t)(frame_sequence != g_rescue_last_frame_sequence);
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
    field_target_count = 0U;
    purple_found = 0U;
    black_found = 0U;
    frame_y_min = 0;
    frame_y_max = 0;
    inspection_max_non_blue_y = 0;
    inspection_max_blue_y = 0;
    max_blue_y = 0;
    max_non_blue_y = 0;
    if (new_frame != 0U) {
        g_rescue_last_frame_sequence = frame_sequence;
        if (CAM_ModeFlag == CAM_MODE_FLAG_FIELD_LIST) {
            field_target_count = CAM_GetTargets(g_camera_targets,
                                                CAM_MAX_FIELD_TARGET_COUNT);
            MEMU_FindFieldTargets(g_camera_targets,
                                  field_target_count,
                                  &purple_found,
                                  &purple_target,
                                  &black_found,
                                  &black_target);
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
                 * 只要 X=250～340、Y=260～330 内存在允许组合即可执行。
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
        case MEMU_RESCUE_WAIT_START_CENTER:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                /* 行驶到中心前保持初始化的 5°，到达后使用配置的张开角度。 */
                if (Servo_SetAngle(2U, MEMU_START_CENTER_FRAME_DEG) == HAL_OK) {
                    g_rescue_servo_start_tick = now;
                    g_rescue_state = MEMU_RESCUE_WAIT_START_FRAME;
                } else {
                    MEMU_RescueFail();
                }
            }
            break;

        case MEMU_RESCUE_WAIT_START_FRAME:
            /* 非阻塞等待机械框动作完成，之后才开始搜索目标。 */
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if ((uint32_t)(now - g_rescue_servo_start_tick) >=
                       MEMU_SERVO_SETTLE_MS) {
                g_rescue_state = MEMU_RESCUE_SEARCH;
            }
            break;

        case MEMU_RESCUE_SEARCH:
        case MEMU_RESCUE_TRACKING:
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
                    g_rescue_state = MEMU_RESCUE_BLUE_ESCAPE_FORWARD;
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
                /* 画面中没有允许框取的目标组合时，向左转 15°继续寻找。 */
                if (START_FLAG != 0U) {
                    g_secondary_lock_type = MEMU_SECONDARY_LOCK_NONE;
                }
                if (MEMU_TurnRelative(MEMU_SEARCH_TURN_STEP_DEG) == HAL_OK) {
                    g_rescue_state = MEMU_RESCUE_SEARCH_TURNING;
                } else {
                    MEMU_RescueFail();
                }
            } else if (START_FLAG != 0U) {
                /* 第二轮起目标已进入指定窗口，先张开机械框，再前进框取。 */
                g_secondary_lock_type = MEMU_SECONDARY_LOCK_NONE;
                if (MEMU_StartCapture() != HAL_OK) {
                    MEMU_RescueFail();
                }
            } else {
                g_rescue_state = MEMU_RESCUE_TRACKING;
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

        case MEMU_RESCUE_SEARCH_TURNING:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if ((new_frame != 0U) &&
                       (((START_FLAG != 0U) &&
                         ((secondary_group_available != 0U) ||
                          (search_target_available != 0U))) ||
                        ((START_FLAG == 0U) &&
                         (search_target_available != 0U)))) {
                Drive_Stop();
                g_rescue_last_frame_sequence = CAM_FrameSequence;
                g_rescue_state = MEMU_RESCUE_TRACKING;
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                g_rescue_last_frame_sequence = CAM_FrameSequence;
                g_rescue_state = MEMU_RESCUE_SEARCH;
            }
            break;

        case MEMU_RESCUE_WAIT_TARGET_ADJUST:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                /* 每次转动或小步移动结束后，必须用停稳后的新帧重新判断。 */
                g_rescue_last_frame_sequence = CAM_FrameSequence;
                g_rescue_state = MEMU_RESCUE_TRACKING;
            }
            break;

        case MEMU_RESCUE_BLUE_ESCAPE_FORWARD:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                if (MEMU_TurnRelative(g_blue_escape_first_turn_deg) == HAL_OK) {
                    g_rescue_state = MEMU_RESCUE_BLUE_ESCAPE_FIRST_TURN;
                } else {
                    MEMU_RescueFail();
                }
            }
            break;

        case MEMU_RESCUE_BLUE_ESCAPE_FIRST_TURN:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                if (MEMU_MoveBackward(MEMU_BLUE_ESCAPE_MOVE_MM) == HAL_OK) {
                    g_rescue_state = MEMU_RESCUE_BLUE_ESCAPE_FIRST_BACKWARD;
                } else {
                    MEMU_RescueFail();
                }
            }
            break;

        case MEMU_RESCUE_BLUE_ESCAPE_FIRST_BACKWARD:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                if (MEMU_TurnRelative(g_blue_escape_return_turn_deg) == HAL_OK) {
                    g_rescue_state = MEMU_RESCUE_BLUE_ESCAPE_RETURN_TURN;
                } else {
                    MEMU_RescueFail();
                }
            }
            break;

        case MEMU_RESCUE_BLUE_ESCAPE_RETURN_TURN:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                if (MEMU_MoveBackward(MEMU_BLUE_ESCAPE_MOVE_MM) == HAL_OK) {
                    g_rescue_state = MEMU_RESCUE_BLUE_ESCAPE_FINAL_BACKWARD;
                } else {
                    MEMU_RescueFail();
                }
            }
            break;

        case MEMU_RESCUE_BLUE_ESCAPE_FINAL_BACKWARD:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                /* 避让结束后丢弃旧画面，回到第二轮目标搜索。 */
                g_rescue_last_frame_sequence = CAM_FrameSequence;
                g_rescue_state = MEMU_RESCUE_SEARCH;
            }
            break;

        case MEMU_RESCUE_WAIT_CAPTURE_FRAME_OPEN:
            /* 机械框张开(0°)后等伺服稳定，再前进 150mm 罩住物体。 */
            if ((uint32_t)(now - g_rescue_servo_start_tick) >=
                MEMU_SERVO_SETTLE_MS) {
                if (Go_Line_mm(MEMU_CAPTURE_FINAL_FORWARD_MM) == HAL_OK) {
                    g_rescue_state = MEMU_RESCUE_WAIT_CAPTURE_FORWARD;
                } else {
                    MEMU_RescueFail();
                }
            }
            break;

        case MEMU_RESCUE_WAIT_CAPTURE_FORWARD:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                if (Servo_SetAngle(2U,
                                   MEMU_CAPTURE_FRAME_CLOSE_DEG) == HAL_OK) {
                    g_rescue_servo_start_tick = now;
                    g_rescue_state = MEMU_RESCUE_WAIT_FRAME_CLOSE;
                } else {
                    MEMU_RescueFail();
                }
            }
            break;

        case MEMU_RESCUE_WAIT_FRAME_CLOSE:
            if ((uint32_t)(now - g_rescue_servo_start_tick) >=
                MEMU_SERVO_SETTLE_MS) {
                /* 框取动作完成，摄像头下降复检期间及之后始终停车。 */
                Drive_Stop();
                if (Servo_SetAngle(MEMU_CAMERA_Y_SERVO_INDEX,
                                   MEMU_CAMERA_Y_INSPECTION_DEG) == HAL_OK) {
                    g_rescue_servo_start_tick = now;
                    g_rescue_state = MEMU_RESCUE_WAIT_CAMERA_LOWER;
                } else {
                    MEMU_RescueFail();
                }
            }
            break;

        case MEMU_RESCUE_WAIT_CAMERA_LOWER:
            if ((uint32_t)(now - g_rescue_servo_start_tick) >=
                MEMU_SERVO_SETTLE_MS) {
                /* 丢弃镜头下降期间的画面，复检只使用 40° 停稳后的新帧。 */
                g_rescue_last_frame_sequence = CAM_FrameSequence;
                g_inspection_frame_count = 0U;
                g_inspection_success_count = 0U;
                g_inspection_orange_success_count = 0U;
                g_reject_blue_behind = 0U;
                g_rescue_state = MEMU_RESCUE_WAIT_CAMERA_INSPECTION;
            }
            break;

        case MEMU_RESCUE_WAIT_CAMERA_INSPECTION:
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
                    g_inspection_success_count++;
                    if ((START_FLAG != 0U) &&
                        (inspection_orange_count != 0U)) {
                        g_inspection_orange_success_count++;
                    }
                }

                if (g_inspection_success_count >=
                    MEMU_INSPECTION_REQUIRED_FRAMES) {
                    if (START_FLAG == 0U) {
                        g_captured_target_is_orange = 0U;
                    } else {
                        /* 三个成功帧中按多数确定框内属于纯橙色还是其他允许组合。 */
                        g_captured_target_is_orange = (uint8_t)(
                            (uint16_t)g_inspection_orange_success_count * 2U >
                            (uint16_t)g_inspection_success_count);
                    }
                    g_field_after_align_heading_deg =
                        (g_captured_target_is_orange != 0U) ?
                        MEMU_FIELD_ORANGE_ALIGN_HEADING_DEG :
                        MEMU_FIELD_AFTER_ALIGN_HEADING_DEG;
                    /* 复检成功：机械框保持夹紧，直接切到场地模式（发 CHANGDI）。 */
                    g_rescue_state = MEMU_RESCUE_START_FIELD_NAVIGATION;
                } else if ((g_inspection_frame_count >=
                            MEMU_INSPECTION_MAX_FRAMES) &&
                           (Servo_SetAngle(2U,
                                           MEMU_CONFIRM_FRAME_OPEN_DEG) == HAL_OK)) {
                    /* 复检失败：张开机械框后后退 200mm，再回到寻找目标姿态。 */
                    g_rescue_servo_start_tick = now;
                    g_rescue_state = MEMU_RESCUE_WAIT_REJECT_FRAME_OPEN;
                } else if (g_inspection_frame_count >=
                           MEMU_INSPECTION_MAX_FRAMES) {
                    MEMU_RescueFail();
                }
            }
            break;

        case MEMU_RESCUE_WAIT_CONFIRM_FRAME_OPEN:
            if ((uint32_t)(now - g_rescue_servo_start_tick) >=
                MEMU_CONFIRM_FRAME_OPEN_HOLD_MS) {
                if (Servo_SetAngle(2U, MEMU_CAPTURE_FRAME_CLOSE_DEG) == HAL_OK) {
                    g_rescue_state = MEMU_RESCUE_START_FIELD_NAVIGATION;
                } else {
                    MEMU_RescueFail();
                }
            }
            break;

        case MEMU_RESCUE_START_FIELD_NAVIGATION:
            /* 机械框保持夹紧，直接发 CHANGDI 切换场地识别。 */
            if (CAM_SendCommand(MEMU_CAPTURED_COMMAND) == HAL_OK) {
                CAM_SetReceiveMode(CAM_RECEIVE_FIELD_LIST);
                /* 进入 CHANGDI 场地阶段后，所有直线移动固定为 80 RPM。 */
                Drive_SetForwardSpeed(MEMU_FIELD_CRUISE_RPM);
                if ((Servo_SetAngle(MEMU_CAMERA_Y_SERVO_INDEX,
                                    MEMU_CAMERA_Y_FIELD_DEG) == HAL_OK) &&
                    (Go_mm(0.0f, MEMU_FINAL_HEADING_DEG) == HAL_OK)) {
                    g_rescue_state = MEMU_RESCUE_WAIT_FINAL_HEADING;
                } else {
                    MEMU_RescueFail();
                }
            } else {
                MEMU_RescueFail();
            }
            break;

        case MEMU_RESCUE_WAIT_REJECT_FRAME_OPEN:
            if ((uint32_t)(now - g_rescue_servo_start_tick) >=
                MEMU_SERVO_SETTLE_MS) {
                if (MEMU_MoveBackward(MEMU_REJECT_BACKWARD_MM) == HAL_OK) {
                    g_rescue_state = MEMU_RESCUE_WAIT_REJECT_BACKWARD;
                } else {
                    MEMU_RescueFail();
                }
            }
            break;

        case MEMU_RESCUE_WAIT_REJECT_BACKWARD:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                /* 首轮失败恢复15°，第二轮及以后失败恢复40°；摄像头回到寻找角度。 */
                if ((Servo_SetAngle(2U,
                                    (START_FLAG != 0U) ?
                                    MEMU_SECONDARY_FRAME_RETURN_DEG :
                                    MEMU_REJECT_FRAME_RETURN_DEG) == HAL_OK) &&
                    (Servo_SetAngle(MEMU_CAMERA_Y_SERVO_INDEX,
                                    MEMU_CAMERA_Y_SEARCH_DEG) == HAL_OK)) {
                    g_rescue_servo_start_tick = now;
                    g_rescue_state = MEMU_RESCUE_WAIT_REJECT_FRAME_RETURN;
                } else {
                    MEMU_RescueFail();
                }
            }
            break;

        case MEMU_RESCUE_WAIT_REJECT_FRAME_RETURN:
            if ((uint32_t)(now - g_rescue_servo_start_tick) >=
                MEMU_SERVO_SETTLE_MS) {
                if (g_reject_blue_behind != 0U) {
                    /* 已后退200mm且摄像头回到70°，再前进180mm绕开蓝色。 */
                    if (Go_Line_mm(MEMU_REJECT_BLUE_FORWARD_MM) == HAL_OK) {
                        g_rescue_state = MEMU_RESCUE_WAIT_REJECT_BLUE_FORWARD;
                    } else {
                        MEMU_RescueFail();
                    }
                } else {
                    /* 普通复检失败只需等待一帧新数据重新搜索。 */
                    g_rescue_last_frame_sequence = CAM_FrameSequence;
                    g_rescue_state = MEMU_RESCUE_SEARCH;
                }
            }
            break;

        case MEMU_RESCUE_WAIT_REJECT_BLUE_FORWARD:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                if (MEMU_TurnRelative(MEMU_REJECT_BLUE_LEFT_TURN_DEG) == HAL_OK) {
                    g_rescue_state = MEMU_RESCUE_WAIT_REJECT_BLUE_LEFT_TURN;
                } else {
                    MEMU_RescueFail();
                }
            }
            break;

        case MEMU_RESCUE_WAIT_REJECT_BLUE_LEFT_TURN:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                g_reject_blue_behind = 0U;
                g_rescue_last_frame_sequence = CAM_FrameSequence;
                g_rescue_state = MEMU_RESCUE_SEARCH;
            }
            break;

        case MEMU_RESCUE_WAIT_FINAL_HEADING:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                Drive_Stop();
                g_field_scan_direction = -1;
                g_field_left_scan_count = 0U;
                g_field_adjust_delta_deg = 0.0f;
                g_rescue_last_frame_sequence = CAM_FrameSequence;
                g_rescue_state = MEMU_RESCUE_FIELD_SEARCH_PURPLE;
            }
            break;

        case MEMU_RESCUE_FIELD_SEARCH_PURPLE:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
                break;
            }
            if ((Drive_IsBusy() != 0U) || (new_frame == 0U)) break;
            if ((purple_found == 0U) ||
                (purple_target.y < MEMU_FIELD_PURPLE_Y_MIN)) {
                /* 没有紫色信号或 y<300 时，以 80 RPM 连续前进。 */
                if (Drive_ForwardContinuous(MEMU_FIELD_CRUISE_RPM) == HAL_OK) {
                    g_field_approach_forward = 1U;
                    g_rescue_state = MEMU_RESCUE_FIELD_APPROACH_PURPLE;
                } else {
                    MEMU_RescueFail();
                }
            } else if (purple_target.y > MEMU_FIELD_PURPLE_Y_MAX) {
                if (MEMU_MoveBackward(MEMU_FIELD_MOVE_STEP_MM) == HAL_OK) {
                    g_field_approach_forward = 0U;
                    g_rescue_state = MEMU_RESCUE_FIELD_APPROACH_PURPLE;
                } else {
                    MEMU_RescueFail();
                }
            } else if (black_found == 0U) {
                /* 无黑线时根据紫色场地 X 直接选择两段投放路线。 */
                MEMU_SelectFieldRouteWithoutBlack(purple_target.x);
                if (Servo_SetAngle(2U, g_field_route_frame_deg) == HAL_OK) {
                    g_rescue_servo_start_tick = now;
                    g_rescue_state = MEMU_RESCUE_FIELD_WAIT_FRAME_OPEN;
                } else {
                    MEMU_RescueFail();
                }
            } else {
                field_pose = Drive_GetPose();
                if (fabsf(field_pose.heading_deg - MEMU_FINAL_HEADING_DEG) >
                    MEMU_FIELD_HEADING_TOLERANCE_DEG) {
                    /* 只有车头回到 -90° 附近后，才判断黑线 X 是否合格。 */
                    if (Go_mm(0.0f, MEMU_FINAL_HEADING_DEG) == HAL_OK) {
                        g_rescue_state = MEMU_RESCUE_FIELD_BLACK_ADJUST_TURNING;
                    } else {
                        MEMU_RescueFail();
                    }
                } else {
                    MEMU_SelectFieldRouteWithBlack(black_target.x);
                    /* 根据物资类别和黑线 X 选择机械框角度及投放路径。 */
                    if (Servo_SetAngle(2U, g_field_route_frame_deg) != HAL_OK) {
                        MEMU_RescueFail();
                        break;
                    }
                    g_rescue_servo_start_tick = now;
                    g_rescue_state = MEMU_RESCUE_FIELD_WAIT_FRAME_OPEN;
                }
            }
            break;

        case MEMU_RESCUE_FIELD_APPROACH_PURPLE:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if ((g_field_approach_forward != 0U) &&
                       (new_frame != 0U) &&
                       (purple_found != 0U) &&
                       (purple_target.y >= MEMU_FIELD_PURPLE_Y_MIN)) {
                /* 连续前进中紫色已到 y>=300，立即停车并使用新帧判断路线。 */
                Drive_Stop();
                g_field_approach_forward = 0U;
                g_rescue_last_frame_sequence = CAM_FrameSequence;
                g_rescue_state = MEMU_RESCUE_FIELD_SEARCH_PURPLE;
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                /* 后退微调完成后，等待停稳的新场地帧。 */
                g_rescue_last_frame_sequence = CAM_FrameSequence;
                g_rescue_state = MEMU_RESCUE_FIELD_SEARCH_PURPLE;
            }
            break;

        case MEMU_RESCUE_FIELD_BLACK_TURNING:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if ((new_frame != 0U) && (black_found != 0U)) {
                /* 转动过程中已经看到黑线，先停车，再用停稳帧判断 x。 */
                Drive_Stop();
                g_rescue_last_frame_sequence = CAM_FrameSequence;
                g_rescue_state = MEMU_RESCUE_FIELD_SEARCH_PURPLE;
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                g_rescue_last_frame_sequence = CAM_FrameSequence;
                g_rescue_state = MEMU_RESCUE_FIELD_SEARCH_PURPLE;
            }
            break;

        case MEMU_RESCUE_FIELD_BLACK_RETURN_TURNING:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                /* 左转 6 次未找到后回到 -90°，再向右转 15°开始扫描。 */
                g_field_scan_direction = 1;
                g_field_left_scan_count = 0U;
                if (MEMU_TurnRelative(MEMU_FIELD_SCAN_STEP_DEG) == HAL_OK) {
                    g_rescue_state = MEMU_RESCUE_FIELD_BLACK_TURNING;
                } else {
                    MEMU_RescueFail();
                }
            }
            break;

        case MEMU_RESCUE_FIELD_BLACK_ADJUST_BACK:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                if (MEMU_TurnRelative(g_field_adjust_delta_deg) == HAL_OK) {
                    g_rescue_state = MEMU_RESCUE_FIELD_BLACK_ADJUST_TURNING;
                } else {
                    MEMU_RescueFail();
                }
            }
            break;

        case MEMU_RESCUE_FIELD_BLACK_ADJUST_TURNING:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                g_rescue_last_frame_sequence = CAM_FrameSequence;
                g_rescue_state = MEMU_RESCUE_FIELD_SEARCH_PURPLE;
            }
            break;

        case MEMU_RESCUE_FIELD_WAIT_FRAME_OPEN:
            if ((uint32_t)(now - g_rescue_servo_start_tick) >=
                MEMU_SERVO_SETTLE_MS) {
                /* 机械框到达所选角度后，投放路径中的每一段均使用 80 RPM。 */
                Drive_SetForwardSpeed(MEMU_FIELD_AFTER_ALIGN_RPM);
                if (g_field_pre_align_distance_mm > 0.0f) {
                    if (Go_mm(g_field_pre_align_distance_mm,
                              g_field_pre_align_heading_deg) == HAL_OK) {
                        g_rescue_state = MEMU_RESCUE_FIELD_AFTER_PRE_ALIGN;
                    } else {
                        MEMU_RescueFail();
                    }
                } else if (Go_mm(MEMU_FIELD_AFTER_ALIGN_MM,
                                 g_field_after_align_heading_deg) == HAL_OK) {
                    g_rescue_state = MEMU_RESCUE_FIELD_AFTER_ALIGN_FORWARD;
                } else {
                    MEMU_RescueFail();
                }
            }
            break;

        case MEMU_RESCUE_FIELD_AFTER_PRE_ALIGN:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                if (g_field_open_frame_between_moves != 0U) {
                    /* 两段式路线第一段结束后，先将机械框打开到 40°。 */
                    if (Servo_SetAngle(2U,
                                       MEMU_CONFIRM_FRAME_OPEN_DEG) == HAL_OK) {
                        g_rescue_servo_start_tick = now;
                        g_rescue_state =
                            MEMU_RESCUE_FIELD_WAIT_BETWEEN_FRAME_OPEN;
                    } else {
                        MEMU_RescueFail();
                    }
                } else if (Go_mm(MEMU_FIELD_FINAL_MOVE_MM,
                                 g_field_after_align_heading_deg) == HAL_OK) {
                    g_rescue_state = MEMU_RESCUE_FIELD_AFTER_ALIGN_FORWARD;
                } else {
                    MEMU_RescueFail();
                }
            }
            break;

        case MEMU_RESCUE_FIELD_WAIT_BETWEEN_FRAME_OPEN:
            if ((uint32_t)(now - g_rescue_servo_start_tick) >=
                MEMU_SERVO_SETTLE_MS) {
                /* 机械框到达 40° 后再下发第二段 400 mm。 */
                if (Go_mm(MEMU_FIELD_FINAL_MOVE_MM,
                          g_field_after_align_heading_deg) == HAL_OK) {
                    g_rescue_state = MEMU_RESCUE_FIELD_AFTER_ALIGN_FORWARD;
                } else {
                    MEMU_RescueFail();
                }
            }
            break;

        case MEMU_RESCUE_FIELD_AFTER_ALIGN_FORWARD:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                START_FLAG = 1U;
                /* 保持当前车头朝向，不掉头直接倒车 1000 mm。 */
                if (MEMU_MoveBackward(MEMU_FIELD_FINAL_BACKWARD_MM) == HAL_OK) {
                    g_rescue_state = MEMU_RESCUE_FIELD_AFTER_ALIGN_BACKWARD;
                } else {
                    MEMU_RescueFail();
                }
            }
            break;

        case MEMU_RESCUE_FIELD_AFTER_ALIGN_BACKWARD:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                Drive_Stop();
                /* 倒车停车后通知摄像头恢复物资识别，并切回对应解析模式。 */
                if (CAM_SendCommand(MEMU_CAMERA_START_COMMAND) != HAL_OK) {
                    MEMU_RescueFail();
                    break;
                }
                CAM_SetReceiveMode(CAM_RECEIVE_TARGET_LIST);
                Drive_SetForwardSpeed(0.0f);
                g_secondary_lock_type = MEMU_SECONDARY_LOCK_NONE;
                if (Servo_SetAngle(MEMU_CAMERA_Y_SERVO_INDEX,
                                   MEMU_CAMERA_Y_SEARCH_DEG) == HAL_OK) {
                    if (START_FLAG != 0U) {
                        if (Servo_SetAngle(2U,
                                           MEMU_FIELD_RETURN_FRAME_DEG) != HAL_OK) {
                            MEMU_RescueFail();
                            break;
                        }
                        if (Go_mm(0.0f,
                                  MEMU_SECONDARY_RESTART_HEADING_DEG) == HAL_OK) {
                            g_rescue_state = MEMU_RESCUE_WAIT_RESTART_HEADING;
                        } else {
                            MEMU_RescueFail();
                        }
                    } else {
                        if (Servo_SetAngle(2U,
                                           MEMU_CONFIRM_FRAME_OPEN_DEG) == HAL_OK) {
                            g_rescue_state = MEMU_RESCUE_STOPPED;
                        } else {
                            MEMU_RescueFail();
                        }
                    }
                } else {
                    MEMU_RescueFail();
                }
            }
            break;

        case MEMU_RESCUE_WAIT_RESTART_HEADING:
            if (Drive_GetState() == DRIVE_STATE_ERROR) {
                MEMU_RescueFail();
            } else if (Drive_GetState() == DRIVE_STATE_ARRIVED) {
                g_rescue_last_frame_sequence = CAM_FrameSequence;
                g_rescue_state = MEMU_RESCUE_SEARCH;
            }
            break;

        case MEMU_RESCUE_STOPPED:
            break;

        case MEMU_RESCUE_ERROR:
        default:
            break;
    }
}
