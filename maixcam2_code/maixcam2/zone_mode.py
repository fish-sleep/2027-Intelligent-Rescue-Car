"""模式 2 黑线中心检测。"""

import time

from maix import image

try:
    from . import black
    from .field_utils import _field_thresholds, _field_black_lab
    from .protocol import encode_zone_frame, encode_zone_sides
except ImportError:
    import black
    from field_utils import _field_thresholds, _field_black_lab
    from protocol import encode_zone_frame, encode_zone_sides

def detect_zone(frame, width, height, tracker, field_color="blue"):
    """场地模式:黑色中心优先,带速度预测和全图候选软 ROI 筛选。

    黑色候选全部来自全图检测;预测位置只用于给候选排序/软筛选,
    预测附近没有候选时会回到全图候选,不会因为硬 ROI 丢失目标。
    黑线未检出但场地已识别时,用左右场地色块整体中心兜底。
    只发送 11/12 左右场地中心,不再发送单独的黑色 t=2 记录;
    黑色中心 x 如可用,放在每段的 line 字段里。
    """
    now = time.monotonic()
    field_lab, field_pixels_min, _ = _field_thresholds(field_color)

    # ---- 全图黑色候选 + 预测位置附近的软 ROI 筛选 ----
    candidates, left_blob, right_blob = black.detect_black_candidates(
        frame, width, height, field_lab=field_lab,
        field_pixels_min=field_pixels_min,
        black_lab=_field_black_lab(field_color), with_sides=True)
    predicted = tracker.predict(now)
    movement_px = tracker.motion_px(now)
    chosen = black.choose_black_candidate(candidates, predicted, movement_px)
    black_tracked = tracker.update(chosen, now) if chosen is not None else None

    fallback = False
    if black_tracked is None:
        # 黑线阈值没命中,但场地已经识别到时,用左右场地色块整体中心兜底
        fallback_box = black.field_center_box(
            frame, width, height, field_lab, field_pixels_min)
        if fallback_box is None:
            return encode_zone_frame(None, width, height)
        black_tracked = (
            fallback_box.x(), fallback_box.y(),
            fallback_box.w(), fallback_box.h(),
        )
        fallback = True

    bx, by, bw, bh = black_tracked
    center_x = int(round(bx + bw / 2.0))
    center_y = int(round(by + bh / 2.0))
    if not fallback:
        # 黑线就是左右分界:按黑线中心重新划分 11/12 左右场地。
        left_by_black, right_by_black = black.field_sides_by_black(
            frame, width, height, field_lab, field_pixels_min, center_x)
        if left_by_black is not None or right_by_black is not None:
            left_blob, right_blob = left_by_black, right_by_black
    if fallback:
        frame.draw_string(
            bx, max(0, by - 18),
            "BLACK CENTER FALLBACK ({},{})".format(center_x, center_y),
            color=image.Color.from_rgb(255, 180, 0),
        )
    else:
        frame.draw_rect(
            bx, by, bw, bh,
            color=image.Color.from_rgb(0, 255, 0), thickness=3)
        frame.draw_rect(
            center_x - 5, center_y - 5, 10, 10,
            color=image.Color.from_rgb(255, 255, 0), thickness=2)
        frame.draw_string(
            bx, max(0, by - 18),
            "BLACK CENTER ({},{})".format(center_x, center_y),
            color=image.Color.from_rgb(0, 255, 0),
        )

    # ---- 11/12 只画框、不发送；只画实际检测到的那一侧，避免缺一侧时重叠 ----
    side_items = []
    if left_blob is not None:
        side_items.append(("11", left_blob, (0, 120, 255)))
    if right_blob is not None:
        side_items.append(("12", right_blob, (0, 220, 220)))
    for tag, blob, color in side_items:
        bcx = int(round(blob.x() + blob.w() / 2.0))
        bcy = int(round(blob.y() + blob.h() / 2.0))
        frame.draw_rect(
            blob.x(), blob.y(), blob.w(), blob.h(),
            color=image.Color.from_rgb(*color), thickness=3)
        frame.draw_rect(
            bcx - 5, bcy - 5, 10, 10,
            color=image.Color.from_rgb(255, 255, 0), thickness=2)
        frame.draw_string(
            blob.x(), max(0, blob.y() - 18),
            "{} ({},{})".format(tag, bcx, bcy),
            color=image.Color.from_rgb(*color))
    # 场地帧：左右都识别到时发 8 字段
    # (11,xL,yL,black_x,12,xR,yR,black_x)；黑色中心放在 line 字段。
    line_x = 0 if fallback else center_x
    if left_blob is not None and right_blob is not None:
        left_det = {
            "class_id": 2, "x": left_blob.x(), "y": left_blob.y(),
            "w": left_blob.w(), "h": left_blob.h(), "line": line_x,
        }
        right_det = {
            "class_id": 3, "x": right_blob.x(), "y": right_blob.y(),
            "w": right_blob.w(), "h": right_blob.h(), "line": line_x,
        }
        return encode_zone_sides(left_det, right_det, width, height)
    if left_blob is not None:
        return encode_zone_frame({
            "class_id": 2, "x": left_blob.x(), "y": left_blob.y(),
            "w": left_blob.w(), "h": left_blob.h(), "line": line_x,
        }, width, height)
    if right_blob is not None:
        return encode_zone_frame({
            "class_id": 3, "x": right_blob.x(), "y": right_blob.y(),
            "w": right_blob.w(), "h": right_blob.h(), "line": line_x,
        }, width, height)
    return encode_zone_frame(None, width, height)
