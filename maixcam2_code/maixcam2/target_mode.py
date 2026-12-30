"""模式 1 目标检测与画面绘制。"""

from maix import image

try:
    from . import config
    from .field_utils import _field_mat_rects, _target_field_flags
    from .protocol import CLASS_TYPES, encode_frame
except ImportError:
    import config
    from field_utils import _field_mat_rects, _target_field_flags
    from protocol import CLASS_TYPES, encode_frame

def detect_targets(detector, frame, distance_estimator, target_lock=None,
                   field_memory_filter=None, field_color="blue",
                   roi_filter=None, inspection=False):
    """目标模式:检测所有目标,逐个估算测距,画框并生成 ASCII 帧。

    场地内的物料(已搬运进去的):先由 YOLO 检出,再用当前场地色(红/蓝)
    的严格外接框和目标框外圈采样判断是否在场地内;满足则跳过不上报。
    传入 field_memory_filter 时,强证据命中会短暂记忆,场外目标仍立即上报。
    传入 target_lock 时,锁定目标的同类型其他目标不发送,其他类型照发。
    inspection=True 用于模式3复检:不做场地排除,只保留 roi_filter 内的目标。
    """
    objects = detector.detect(
        frame,
        conf_th=config.CONFIDENCE_THRESHOLD,
        iou_th=config.IOU_THRESHOLD,
    )
    width = detector.input_width()
    height = detector.input_height()
    # 按得分降序;复检模式先裁 ROI 再取 MAX_TARGETS,避免 ROI 外目标挤占名额
    selected = sorted(objects, key=lambda obj: obj.score, reverse=True)
    if roi_filter is not None:
        selected = [
            obj for obj in selected
            if roi_filter(
                int(round(obj.x + obj.w / 2.0)),
                int(round(obj.y + obj.h / 2.0)),
            )
        ]
    selected = selected[: config.MAX_TARGETS]
    # 环采样时跳过所有候选目标框,避免相邻物料(尤其是橙色/红色/蓝色)污染场地判断
    target_boxes = [
        (obj.x, obj.y, obj.x + obj.w, obj.y + obj.h) for obj in selected
    ]
    mat_rects = (
        _field_mat_rects(frame, width, height, field_color)
        if (config.EXCLUDE_TARGETS_IN_ZONE and not inspection)
        else []
    )
    if config.EXCLUDE_TARGETS_IN_ZONE and not inspection:
        field_flags = [
            _target_field_flags(frame, obj, target_boxes, width, height,
                                mat_rects, field_color)
            for obj in selected
        ]
    else:
        field_flags = [(False, False)] * len(selected)

    if field_memory_filter is not None and config.EXCLUDE_TARGETS_IN_ZONE:
        allowed_objects, field_blocked = field_memory_filter.apply(
            selected, field_flags
        )
    else:
        allowed_objects = [
            obj for obj, (in_field, _) in zip(selected, field_flags)
            if not in_field
        ]
        field_blocked = [
            obj for obj, (in_field, _) in zip(selected, field_flags)
            if in_field
        ]

    detections = []
    for obj in allowed_objects:
        # 测距由检测框高度反推,协议里 0 表示未知
        distance_mm = (
            distance_estimator.estimate(obj.class_id, obj.w, obj.h)
            if distance_estimator is not None
            else 0
        )
        detections.append(
            {
                "class_id": obj.class_id,
                "x": obj.x,
                "y": obj.y,
                "w": obj.w,
                "h": obj.h,
                "distance": distance_mm,
                "score": obj.score,
            }
        )
    # 摄像头端目标锁:同类型只留锁定目标,其他类型全部保留
    if target_lock is not None:
        # 锁定目标被场地排除时立即清锁,避免用"丢失保持"继续发它的旧坐标
        target_lock.cancel_if_excluded(field_blocked)
        detections = target_lock.apply(detections)
    for detection in detections:
        class_id = int(detection["class_id"])
        center_x = int(round(detection["x"] + detection["w"] / 2))
        center_y = int(round(detection["y"] + detection["h"] / 2))
        target_type = CLASS_TYPES[class_id]  # 协议约定的目标类型编号
        distance_mm = detection.get("distance", 0)
        frame.draw_rect(
            detection["x"], detection["y"], detection["w"], detection["h"],
            color=image.COLOR_RED, thickness=2,
        )
        label = "T{} {:.0f}% ({},{}) D{}".format(
            target_type, float(detection.get("score", 0.0)) * 100,
            center_x, center_y,
            "{}mm".format(distance_mm) if distance_mm else "?",
        )
        if detection.get("stale"):
            label = "LOCK " + label
        # 框上方标注:类型、置信度、中心坐标、测距
        frame.draw_string(
            detection["x"], max(0, detection["y"] - 18), label,
            color=image.Color.from_rgb(0, 0, 0),
        )
    return encode_frame(detections, width, height)
