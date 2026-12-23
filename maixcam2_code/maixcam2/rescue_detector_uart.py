"""MaixCAM2 四分类检测器:每帧图像通过串口发送一帧 ASCII 数据。"""

import time

import numpy as np
from maix import app, camera, display, err, image, nn, pinmap, tensor, uart

# 优先按包方式相对导入(以包部署时);作为独立脚本运行时回退到顶层导入。
try:
    from . import config
    from . import black
    from .distance import DistanceEstimator
    from .protocol import (CommandParser, CLASS_TYPES, encode_frame,
                           encode_zone_frame, encode_zone_sides)
except ImportError:
    import config
    import black
    from distance import DistanceEstimator
    from protocol import (CommandParser, CLASS_TYPES, encode_frame,
                          encode_zone_frame, encode_zone_sides)


DFL_OUTPUT = "/model.23/dfl/conv/Conv_output_0"  # 边框四方向距离输出的节点名
SCORE_OUTPUT = "/model.23/Sigmoid_output_0"  # 各 anchor 类别得分输出的节点名
STRIDES = (8, 16, 32)  # YOLO11 三个检测头的下采样步长
MAX_NMS_CANDIDATES = 300  # 进入 NMS 的最大候选框数,控制计算量
MODE_TARGET = 1  # 模式 1:目标(物资/伤员/危险品)检测
MODE_ZONE = 2  # 模式 2:当前场地色块(红/蓝) + 黑色边界;输出左=11/右=12
START_IN_ZONE_MODE = 0  # 开机是否直接进入模式 2(1=开机就场地色/黑识别,0=先停在模式 1)


class Detection:
    """轻量兼容对象,字段与 nn.YOLO11 返回的检测结果一致。"""

    __slots__ = ("x", "y", "w", "h", "class_id", "score")  # 固定字段,降低内存开销

    def __init__(self, x, y, w, h, class_id, score):
        # 统一转为整数坐标与浮点得分,与 MaixPy 原生检测对象的字段类型保持一致
        self.x = int(x)
        self.y = int(y)
        self.w = int(w)
        self.h = int(h)
        self.class_id = int(class_id)
        self.score = float(score)


def _class_aware_nms(boxes, scores, class_ids, iou_threshold):
    """按类别做非极大值抑制,返回按得分降序排列的保留框索引。"""

    kept = []
    for class_id in np.unique(class_ids):  # 只在同类别之间做抑制,避免跨类误删
        indexes = np.flatnonzero(class_ids == class_id)
        order = indexes[np.argsort(scores[indexes])[::-1]]  # 按得分从高到低排序
        while order.size:
            best = int(order[0])  # 当前得分最高的框直接保留
            kept.append(best)
            if order.size == 1:
                break

            # 计算 best 框与其余候选框的交集面积
            rest = order[1:]
            x1 = np.maximum(boxes[best, 0], boxes[rest, 0])
            y1 = np.maximum(boxes[best, 1], boxes[rest, 1])
            x2 = np.minimum(boxes[best, 2], boxes[rest, 2])
            y2 = np.minimum(boxes[best, 3], boxes[rest, 3])
            intersection = np.maximum(0.0, x2 - x1) * np.maximum(0.0, y2 - y1)
            best_area = (boxes[best, 2] - boxes[best, 0]) * (
                boxes[best, 3] - boxes[best, 1]
            )
            rest_area = (boxes[rest, 2] - boxes[rest, 0]) * (
                boxes[rest, 3] - boxes[rest, 1]
            )
            union = np.maximum(best_area + rest_area - intersection, 1e-6)
            # 丢弃与 best 的 IoU 超过阈值的重叠框,剩余候选继续迭代
            order = rest[(intersection / union) <= iou_threshold]

    # 最终按得分降序返回所有保留框的全局索引
    return sorted(kept, key=lambda index: float(scores[index]), reverse=True)


class RawYOLO11Detector:
    """直接解码 MaixHub 双输出 YOLO11 模型,绕开 MaixPy 对 4 类别的处理 bug。"""

    def __init__(self, model_path):
        self._model = nn.NN(model_path, False)  # 加载原始模型,不走 MaixPy 内置后处理
        input_shape = self._model.inputs_info()[0].shape
        # 输入必须是 1xHxWx3 的 NHWC 形状,否则模型与预期不符
        if len(input_shape) != 4 or input_shape[0] != 1 or input_shape[3] != 3:
            raise RuntimeError("Unexpected model input shape: {}".format(input_shape))
        self._height = int(input_shape[1])
        self._width = int(input_shape[2])
        self._format = image.Format.FMT_RGB888  # 推理输入像素格式

        extra = self._model.extra_info()
        # 从模型元信息读取类别名(逗号分隔),顺序与 class_id 一致
        self.labels = tuple(label.strip() for label in extra["labels"].split(","))
        output_shapes = {info.name: tuple(info.shape) for info in self._model.outputs_info()}
        # 三个尺度网格的 anchor 总数
        expected_anchors = sum(
            (self._width // stride) * (self._height // stride) for stride in STRIDES
        )
        # 校验两个输出节点的形状,防止模型结构变化导致解码错位
        if output_shapes.get(DFL_OUTPUT) != (1, 4, expected_anchors, 1):
            raise RuntimeError("Unexpected DFL output: {}".format(output_shapes))
        if output_shapes.get(SCORE_OUTPUT) != (1, len(self.labels), expected_anchors):
            raise RuntimeError("Unexpected score output: {}".format(output_shapes))

        # 预计算每个 anchor 的网格中心坐标与所属步长,推理时无需重复生成
        grid_x = []
        grid_y = []
        strides = []
        for stride in STRIDES:
            grid_width = self._width // stride
            grid_height = self._height // stride
            xs, ys = np.meshgrid(
                np.arange(grid_width, dtype=np.float32),
                np.arange(grid_height, dtype=np.float32),
            )
            grid_x.append(xs.reshape(-1))
            grid_y.append(ys.reshape(-1))
            strides.append(np.full(grid_width * grid_height, stride, dtype=np.float32))
        self._grid_x = np.concatenate(grid_x)
        self._grid_y = np.concatenate(grid_y)
        self._strides = np.concatenate(strides)

    def input_width(self):
        """模型输入图像宽度(像素)。"""
        return self._width

    def input_height(self):
        """模型输入图像高度(像素)。"""
        return self._height

    def input_format(self):
        """模型输入像素格式。"""
        return self._format

    def detect(self, frame, conf_th, iou_th):
        """对一帧图像推理,返回经置信度过滤和 NMS 后的 Detection 列表。"""
        # 像素归一化到 [0,1],FIT_FILL 拉伸填充到模型输入尺寸
        outputs = self._model.forward_image(
            frame,
            [0.0, 0.0, 0.0],
            [1.0 / 255.0, 1.0 / 255.0, 1.0 / 255.0],
            image.Fit.FIT_FILL,
            True,
        )
        # DFL 分支:4 x anchor 数,每个 anchor 四边到框边的距离偏移
        distances = tensor.tensor_to_numpy_float32(outputs[DFL_OUTPUT]).reshape(4, -1)
        # 得分分支:类别数 x anchor 数,按列取最大得到每个 anchor 的类别与得分
        class_scores = tensor.tensor_to_numpy_float32(outputs[SCORE_OUTPUT]).reshape(
            len(self.labels), -1
        )
        class_ids = np.argmax(class_scores, axis=0)
        anchor_indexes = np.arange(class_scores.shape[1])
        scores = class_scores[class_ids, anchor_indexes]
        # 先按置信度阈值过滤候选框
        candidates = np.flatnonzero(scores >= conf_th)
        if not candidates.size:
            return []
        if candidates.size > MAX_NMS_CANDIDATES:
            # 候选过多时只保留得分最高的前 N 个,限制 NMS 计算量
            candidate_scores = scores[candidates]
            top = np.argsort(candidate_scores)[-MAX_NMS_CANDIDATES:]
            candidates = candidates[top]

        # 由 anchor 中心加减四边距离,还原像素坐标 (x1, y1, x2, y2)
        candidate_distances = distances[:, candidates]
        candidate_strides = self._strides[candidates]
        centers_x = self._grid_x[candidates] + 0.5
        centers_y = self._grid_y[candidates] + 0.5
        x1 = (centers_x - candidate_distances[0]) * candidate_strides
        y1 = (centers_y - candidate_distances[1]) * candidate_strides
        x2 = (centers_x + candidate_distances[2]) * candidate_strides
        y2 = (centers_y + candidate_distances[3]) * candidate_strides
        boxes = np.column_stack((x1, y1, x2, y2)).astype(np.float32)
        # 把框边界裁剪到图像范围内
        boxes[:, 0] = np.clip(boxes[:, 0], 0, self._width - 1)
        boxes[:, 1] = np.clip(boxes[:, 1], 0, self._height - 1)
        boxes[:, 2] = np.clip(boxes[:, 2], 0, self._width - 1)
        boxes[:, 3] = np.clip(boxes[:, 3], 0, self._height - 1)

        # 过滤退化框(宽或高非正),再做分类别 NMS
        valid = (boxes[:, 2] > boxes[:, 0]) & (boxes[:, 3] > boxes[:, 1])
        boxes = boxes[valid]
        candidate_scores = scores[candidates][valid]
        candidate_classes = class_ids[candidates][valid]
        kept = _class_aware_nms(boxes, candidate_scores, candidate_classes, iou_th)
        # 转换为 (x, y, w, h) 形式的 Detection 对象列表
        return [
            Detection(
                boxes[index, 0],
                boxes[index, 1],
                boxes[index, 2] - boxes[index, 0],
                boxes[index, 3] - boxes[index, 1],
                candidate_classes[index],
                candidate_scores[index],
            )
            for index in kept
        ]


def initialize_uart():
    """把 A21/A22 引脚复用为 UART4 收发,并打开串口设备。"""
    err.check_raise(
        pinmap.set_pin_function(config.UART_TX_PIN, "UART4_TX"),
        "Failed to map UART4 TX",
    )
    err.check_raise(
        pinmap.set_pin_function(config.UART_RX_PIN, "UART4_RX"),
        "Failed to map UART4 RX",
    )
    return uart.UART(config.UART_DEVICE, config.UART_BAUD)


def validate_detector(detector, expected_labels, target_detector=None):
    """校验模型标签顺序与预期一致;可选地校验与目标模型的输入规格匹配。"""
    labels = tuple(detector.labels)
    if labels != expected_labels:
        # 标签顺序错位会导致类型编号全部错误,必须立即报错
        raise RuntimeError("Model labels/order mismatch: {}".format(labels))
    if target_detector is not None and (
        detector.input_width() != target_detector.input_width()
        or detector.input_height() != target_detector.input_height()
        or detector.input_format() != target_detector.input_format()
    ):
        # 两个模型共用同一相机流,输入尺寸/格式必须一致
        raise RuntimeError("Target and zone model input formats must match")
    return labels


def draw_mode_indicator(frame, mode, field_color="blue"):
    """在画面左上角绘制当前模式和场地颜色(1=目标, 2=投放区)。"""
    frame.draw_rect(0, 0, 48, 48, color=image.Color.from_rgb(0, 0, 0), thickness=-1)
    frame.draw_string(
        12,
        5,
        str(mode),
        color=image.Color.from_rgb(255, 255, 255),
        scale=2,
    )
    is_blue = str(field_color).lower() == "blue"
    field_name = "BLUE" if is_blue else "RED"
    field_rgb = (0, 160, 255) if is_blue else (255, 60, 60)
    frame.draw_rect(52, 0, 104, 48, color=image.Color.from_rgb(0, 0, 0), thickness=-1)
    frame.draw_string(
        62,
        10,
        field_name,
        color=image.Color.from_rgb(*field_rgb),
        scale=2,
    )


def _ring_points(x0, y0, x1, y1, offset):
    """目标框外一圈的采样点:每边 3 点(25%/50%/75%) + 4 个角,共 16 点。"""
    points = []
    for frac in (0.25, 0.5, 0.75):
        points.append((x0 + (x1 - x0) * frac, y0 - offset))
        points.append((x0 + (x1 - x0) * frac, y1 + offset))
        points.append((x0 - offset, y0 + (y1 - y0) * frac))
        points.append((x1 + offset, y0 + (y1 - y0) * frac))
    points.extend((
        (x0 - offset, y0 - offset),
        (x1 + offset, y0 - offset),
        (x0 - offset, y1 + offset),
        (x1 + offset, y1 + offset),
    ))
    return points


def _field_thresholds(field_color):
    """按当前场地颜色返回 (场色阈值, 场色最小像素, 严格场色阈值)。"""
    if str(field_color).lower() == "blue":
        return config.BLUE_LAB, config.BLUE_PIXELS_MIN, config.ZONE_MAT_BLUE_LAB
    return config.RED_LAB, config.RED_PIXELS_MIN, config.ZONE_MAT_RED_LAB


def _field_mat_rects(frame, width, height, field_color="blue"):
    """用严格场地色阈值找场地外接框，作为场地排除的补充判据。

    只用于模式 1 的场地排除，不改动模式 2 的场色阈值；这样橙色(红场)
    或蓝色物料(蓝场)不会因为与场地色重叠而生成假场地。
    """
    rects = []
    if not getattr(config, "ZONE_MAT_EXCLUDE_ENABLE", 1):
        return rects
    _, _, strict_lab = _field_thresholds(field_color)
    for blob in black.collect_blobs(
        frame,
        strict_lab,
        config.ZONE_MAT_MIN_PIXELS,
        width,
        height,
        merge=False,
    ):
        rects.append((
            blob.x(),
            blob.y(),
            blob.x() + blob.w(),
            blob.y() + blob.h(),
        ))
    return rects


def _target_center_in_rects(target, rects, margin):
    center_x = int(round(target.x + target.w / 2))
    center_y = int(round(target.y + target.h / 2))
    for rx0, ry0, rx1, ry1 in rects:
        if (rx0 - margin <= center_x <= rx1 + margin
                and ry0 - margin <= center_y <= ry1 + margin):
            return True
    return False


def _target_overlap_ratio(target, rects):
    """目标框与场地框的最大重叠面积 / 目标框面积。"""
    if not rects:
        return 0.0
    tx0 = float(target.x)
    ty0 = float(target.y)
    tx1 = tx0 + max(1.0, float(target.w))
    ty1 = ty0 + max(1.0, float(target.h))
    target_area = max(1.0, (tx1 - tx0) * (ty1 - ty0))
    best = 0.0
    for rx0, ry0, rx1, ry1 in rects:
        ix0 = max(tx0, float(rx0))
        iy0 = max(ty0, float(ry0))
        ix1 = min(tx1, float(rx1))
        iy1 = min(ty1, float(ry1))
        if ix1 <= ix0 or iy1 <= iy0:
            continue
        ratio = ((ix1 - ix0) * (iy1 - iy0)) / target_area
        if ratio > best:
            best = ratio
    return best


def _target_is_in_field(frame, target, target_boxes, width, height, mat_rects=None,
                        field_color="blue"):
    """目标是否在场地内。

    优先判断目标中心是否落入严格场地色外接框(含余量)，否则再看目标框外
    两圈采样点是否主要落在当前场地色/黑色上。
    """
    if mat_rects:
        margin = int(getattr(config, "ZONE_MAT_EXCLUDE_MARGIN_PX", 20))
        if _target_center_in_rects(target, mat_rects, margin):
            return True
        if _target_overlap_ratio(target, mat_rects) >= config.ZONE_MAT_OVERLAP_MIN:
            return True

    pad = max(1, int(config.ZONE_RING_MARGIN_PX))
    x0 = int(target.x)
    y0 = int(target.y)
    x1 = int(target.x + target.w)
    y1 = int(target.y + target.h)
    field_pixels = 0
    strict_field_pixels = 0
    black_pixels = 0
    total = 0
    field_lab, _, strict_lab = _field_thresholds(field_color)
    field_min, field_max, field_a_min, field_a_max, field_b_min, field_b_max = field_lab
    strict_min, strict_max, strict_a_min, strict_a_max, strict_b_min, strict_b_max = strict_lab
    blk_min, blk_max, blk_a_min, blk_a_max, blk_b_min, blk_b_max = config.BLACK_LAB
    for offset in (pad, pad * 2):
        for fx, fy in _ring_points(x0, y0, x1, y1, offset):
            px = int(round(fx))
            py = int(round(fy))
            if px < 0 or py < 0 or px >= width or py >= height:
                continue
            covered = False
            for bx0, by0, bx1, by1 in target_boxes:
                if bx0 <= px < bx1 and by0 <= py < by1:
                    covered = True
                    break
            if covered:
                continue
            rgb = frame.get_pixel(px, py, True)
            lab_l, lab_a, lab_b = black.rgb_to_lab(rgb[0], rgb[1], rgb[2])
            total += 1
            if (blk_min <= lab_l <= blk_max
                    and blk_a_min <= lab_a <= blk_a_max
                    and blk_b_min <= lab_b <= blk_b_max):
                black_pixels += 1
            else:
                if (field_min <= lab_l <= field_max
                        and field_a_min <= lab_a <= field_a_max
                        and field_b_min <= lab_b <= field_b_max):
                    field_pixels += 1
                if (strict_min <= lab_l <= strict_max
                        and strict_a_min <= lab_a <= strict_a_max
                        and strict_b_min <= lab_b <= strict_b_max):
                    strict_field_pixels += 1
    if total < max(1, int(config.ZONE_RING_MIN_SAMPLES)):
        return False
    field_ratio = (field_pixels + black_pixels) / float(total)
    strict_ratio = strict_field_pixels / float(total)
    return (field_ratio >= config.ZONE_RING_MIN_FIELD
            or strict_ratio >= config.ZONE_STRICT_RING_MIN_FIELD)


def _target_field_flags(frame, target, target_boxes, width, height, mat_rects,
                        field_color="blue"):
    """返回 (是否在场地内, 是否强证据)。

    强证据 = 目标中心严格落入当前场地色外接框内(不额外扩边)，且该场地框
    面积至少是目标框的 2 倍；只由它触发场地短记忆。这样蓝色物料自己的
    蓝色外接框不会被当成蓝场。环采样或扩边命中只算弱证据，只挡当前帧。
    """
    strong = False
    if mat_rects:
        center_x = int(round(target.x + target.w / 2))
        center_y = int(round(target.y + target.h / 2))
        target_area = max(1.0, float(target.w)) * max(1.0, float(target.h))
        for rx0, ry0, rx1, ry1 in mat_rects:
            if (rx0 <= center_x <= rx1 and ry0 <= center_y <= ry1
                    and (rx1 - rx0) * (ry1 - ry0) >= target_area * 2.0):
                strong = True
                break
    if strong:
        return True, True
    return (
        _target_is_in_field(frame, target, target_boxes, width, height, mat_rects,
                            field_color),
        False,
    )


class FieldMemoryFilter:
    """S 方案场地记忆。

    场外目标立即放行，不做逐目标确认；只有强证据(严格场地色框)才把该目标
    进入短记忆，之后即使场地色短暂漏检也继续排除。环采样误判只挡当前帧，
    不延长记忆。
    """

    def __init__(self, enabled=None):
        if enabled is None:
            enabled = getattr(config, "FIELD_STRONG_MEMORY_ENABLE", 1)
        self.enabled = bool(enabled)
        self._frame = 0
        self._tracks = []

    def reset(self):
        self._tracks = []

    def apply(self, objects, field_flags):
        """field_flags 每项为 (in_field, strong)；返回 (allowed, blocked)。"""
        if not self.enabled:
            allowed = [
                obj for obj, (in_field, _) in zip(objects, field_flags)
                if not in_field
            ]
            blocked = [
                obj for obj, (in_field, _) in zip(objects, field_flags)
                if in_field
            ]
            return allowed, blocked

        self._frame += 1
        items = []
        for index, obj in enumerate(objects):
            flags = field_flags[index] if index < len(field_flags) else (False, False)
            center_x = int(round(obj.x + obj.w / 2))
            center_y = int(round(obj.y + obj.h / 2))
            items.append({
                "obj": obj,
                "class_id": int(obj.class_id),
                "cx": center_x,
                "cy": center_y,
                "in_field": bool(flags[0]),
                "strong": bool(flags[1]),
                "decision": "allowed",
            })

        used = [False] * len(items)
        gate = config.FIELD_TRACK_GATE_PX
        memory = max(0, int(config.FIELD_STRONG_MEMORY_FRAMES))
        for track in self._tracks:
            best_index = -1
            best_dist = None
            for index, item in enumerate(items):
                if used[index] or item["class_id"] != track["class_id"]:
                    continue
                dist = (abs(item["cx"] - track["x"])
                        + abs(item["cy"] - track["y"]))
                if dist <= gate and (best_dist is None or dist < best_dist):
                    best_index = index
                    best_dist = dist
            if best_index < 0:
                continue
            item = items[best_index]
            used[best_index] = True
            track["x"] = item["cx"]
            track["y"] = item["cy"]
            track["last_seen"] = self._frame
            if item["in_field"]:
                if item["strong"]:
                    track["strong_frame"] = self._frame
                item["decision"] = "blocked"
            elif self._frame - track["strong_frame"] <= memory:
                item["decision"] = "blocked"

        for index, item in enumerate(items):
            if used[index]:
                continue
            self._tracks.append({
                "class_id": item["class_id"],
                "x": item["cx"],
                "y": item["cy"],
                "last_seen": self._frame,
                "strong_frame": self._frame if item["strong"] else -9999,
            })
            if item["in_field"]:
                item["decision"] = "blocked"

        max_age = max(1, int(config.FIELD_TRACK_MAX_AGE))
        self._tracks = [
            track for track in self._tracks
            if self._frame - track["last_seen"] <= max_age
        ]

        allowed = []
        blocked = []
        for item in items:
            if item["decision"] == "blocked":
                blocked.append(item["obj"])
            else:
                allowed.append(item["obj"])
        return allowed, blocked


class TargetLockFilter:
    """摄像头端目标锁。

    同一目标中心在锁定区累计出现足够帧数后锁定；锁定后只保留它的同类型
    目标，其他同类型目标不发送；其他类型全部照常发送。目标短暂丢失时继续
    发送锁定目标上一次的完整检测记录，超过丢失时限后解锁。

    第一轮只允许绿色参与锁定；第二轮有橙色时只允许橙色，否则绿/黑；
    蓝色永远不参与锁定，始终全部发送。
    """

    def __init__(self, enabled=None):
        if enabled is None:
            enabled = getattr(config, "TARGET_LOCK_ENABLE", 1)
        self.enabled = bool(enabled)
        self.second_round = False
        self.locked = False
        self._frame = 0
        self._tracks = []
        self._lock_class_id = -1
        self._lock_x = 0
        self._lock_y = 0
        self._lock_last = None
        self._lock_missed = 0

    def reset(self):
        """模式切换或新一轮时清空锁和候选轨迹；轮次状态保留。"""
        self._tracks = []
        self._clear_lock()

    def set_second_round(self, value):
        """设置当前是否已进入第二轮（进入时清空候选轨迹）。"""
        self.second_round = bool(value)
        self.reset()

    def _clear_lock(self):
        self.locked = False
        self._lock_class_id = -1
        self._lock_x = 0
        self._lock_y = 0
        self._lock_last = None
        self._lock_missed = 0

    @staticmethod
    def _center(detection):
        return (
            int(round(float(detection["x"]) + float(detection["w"]) / 2.0)),
            int(round(float(detection["y"]) + float(detection["h"]) / 2.0)),
        )

    def _in_lock_range(self, center_x, center_y):
        return (
            config.TARGET_LOCK_X_MIN <= center_x <= config.TARGET_LOCK_X_MAX
            and config.TARGET_LOCK_Y_MIN <= center_y <= config.TARGET_LOCK_Y_MAX
        )

    def _eligible_classes(self, items):
        classes = {item["class_id"] for item in items}
        if not self.second_round:
            return {0}  # 第一轮 STM32 只选绿色
        if 2 in classes:
            return {2}  # 第二轮橙色优先
        return {0, 1}  # 无橙色时绿/黑可选；蓝色绝不参与

    def _update_tracks(self, items):
        for track in self._tracks:
            track["matched"] = False
        used = [False] * len(items)
        gate = config.TARGET_LOCK_TRACK_GATE_PX
        for track in self._tracks:
            best_index = -1
            best_dist = None
            for index, item in enumerate(items):
                if used[index] or item["class_id"] != track["class_id"]:
                    continue
                dist = (abs(item["cx"] - track["x"])
                        + abs(item["cy"] - track["y"]))
                if dist <= gate and (best_dist is None or dist < best_dist):
                    best_index = index
                    best_dist = dist
            if best_index >= 0:
                item = items[best_index]
                used[best_index] = True
                track["x"] = item["cx"]
                track["y"] = item["cy"]
                track["last_seen"] = self._frame
                track["matched"] = True
                track["det"] = item["det"]
                if self._in_lock_range(item["cx"], item["cy"]):
                    track["hits"] += 1
            else:
                track["matched"] = False
        for index, item in enumerate(items):
            if used[index] or item["class_id"] not in (0, 1, 2):
                continue
            self._tracks.append({
                "class_id": item["class_id"],
                "x": item["cx"],
                "y": item["cy"],
                "last_seen": self._frame,
                "hits": 1 if self._in_lock_range(item["cx"], item["cy"]) else 0,
                "matched": True,
                "det": item["det"],
            })
        max_age = config.TARGET_LOCK_TRACK_MAX_AGE
        self._tracks = [
            track for track in self._tracks
            if self._frame - track["last_seen"] <= max_age
        ]

    def _try_lock(self, eligible_classes):
        candidates = [
            track for track in self._tracks
            if track["matched"]
            and track["class_id"] in eligible_classes
            and track["hits"] >= config.TARGET_LOCK_HITS
        ]
        if not candidates:
            return
        center_x = (config.TARGET_LOCK_X_MIN + config.TARGET_LOCK_X_MAX) / 2.0
        center_y = (config.TARGET_LOCK_Y_MIN + config.TARGET_LOCK_Y_MAX) / 2.0
        candidates.sort(key=lambda track: (
            -track["hits"],
            abs(track["x"] - center_x) + abs(track["y"] - center_y),
        ))
        chosen = candidates[0]
        self.locked = True
        self._lock_class_id = chosen["class_id"]
        self._lock_x = chosen["x"]
        self._lock_y = chosen["y"]
        self._lock_last = dict(chosen["det"])
        self._lock_missed = 0
        self._tracks = []

    def _filter_locked(self, detections, items):
        gate = config.TARGET_LOCK_TRACK_GATE_PX
        best_index = -1
        best_dist = None
        for index, item in enumerate(items):
            if item["class_id"] != self._lock_class_id:
                continue
            dist = (abs(item["cx"] - self._lock_x)
                    + abs(item["cy"] - self._lock_y))
            if dist <= gate and (best_dist is None or dist < best_dist):
                best_index = index
                best_dist = dist
        if best_index >= 0:
            item = items[best_index]
            self._lock_x = item["cx"]
            self._lock_y = item["cy"]
            self._lock_last = dict(item["det"])
            self._lock_missed = 0
            return [
                other["det"] for other in items
                if other["class_id"] != self._lock_class_id or other is item
            ]

        self._lock_missed += 1
        if self._lock_missed > config.TARGET_LOCK_LOST_FRAMES:
            self._clear_lock()
            return detections

        kept = [
            other["det"] for other in items
            if other["class_id"] != self._lock_class_id
        ]
        if self._lock_last is not None:
            stale = dict(self._lock_last)
            stale["stale"] = True
            kept.append(stale)
        return kept

    def cancel_if_excluded(self, excluded_objects):
        """锁定目标被场地排除时立即清锁，不再继续发送它的旧坐标。"""
        if not self.locked or not excluded_objects:
            return False
        gate = config.TARGET_LOCK_TRACK_GATE_PX
        for target in excluded_objects:
            if int(target.class_id) != self._lock_class_id:
                continue
            center_x = int(round(target.x + target.w / 2))
            center_y = int(round(target.y + target.h / 2))
            if (abs(center_x - self._lock_x)
                    + abs(center_y - self._lock_y)) <= gate:
                self._tracks = []
                self._clear_lock()
                return True
        return False

    def apply(self, detections):
        """对当前帧检测列表应用目标锁，返回实际要发送的检测列表。"""
        if not self.enabled:
            return detections
        self._frame += 1
        items = []
        for detection in detections:
            center_x, center_y = self._center(detection)
            items.append({
                "det": detection,
                "class_id": int(detection["class_id"]),
                "cx": center_x,
                "cy": center_y,
            })
        if self.locked:
            return self._filter_locked(detections, items)

        self._update_tracks(items)
        self._try_lock(self._eligible_classes(items))
        if self.locked:
            return self._filter_locked(detections, items)
        return detections


def detect_targets(detector, frame, distance_estimator, target_lock=None,
                   field_memory_filter=None, field_color="blue"):
    """目标模式:检测所有目标,逐个估算测距,画框并生成 ASCII 帧。

    场地内的物料(已搬运进去的):先由 YOLO 检出,再用当前场地色(红/蓝)
    的严格外接框和目标框外圈采样判断是否在场地内;满足则跳过不上报。
    传入 field_memory_filter 时,强证据命中会短暂记忆,场外目标仍立即上报。
    传入 target_lock 时,锁定目标的同类型其他目标不发送,其他类型照发。
    """
    objects = detector.detect(
        frame,
        conf_th=config.CONFIDENCE_THRESHOLD,
        iou_th=config.IOU_THRESHOLD,
    )
    width = detector.input_width()
    height = detector.input_height()
    # 按得分降序,最多上报 config.MAX_TARGETS 个目标
    selected = sorted(objects, key=lambda obj: obj.score, reverse=True)[: config.MAX_TARGETS]
    # 环采样时跳过所有候选目标框,避免相邻物料(尤其是橙色/红色/蓝色)污染场地判断
    target_boxes = [
        (obj.x, obj.y, obj.x + obj.w, obj.y + obj.h) for obj in selected
    ]
    mat_rects = (
        _field_mat_rects(frame, width, height, field_color)
        if config.EXCLUDE_TARGETS_IN_ZONE
        else []
    )
    if config.EXCLUDE_TARGETS_IN_ZONE:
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


def _field_fallback_sides(field_blobs):
    """黑线丢失时用场地色块估计左右两侧。

    场地图上的左右色块通常仍被黑色分界线物理隔开。取质心 x 相邻色块之间
    最大的空隙作为左右分界,左右各取面积最大的色块;只有一块场地时,
    两侧都用同一个色块,至少保证 STM32 还能按场地 y 接近并停车。
    """
    if not field_blobs:
        return None, None
    ordered = sorted(field_blobs, key=lambda blob: blob.cxf())
    if len(ordered) == 1:
        return ordered[0], ordered[0]
    split_index = 1
    best_gap = -1.0
    for index in range(1, len(ordered)):
        gap = ordered[index].cxf() - ordered[index - 1].cxf()
        if gap > best_gap:
            best_gap = gap
            split_index = index
    left_group = ordered[:split_index]
    right_group = ordered[split_index:]
    left = max(left_group, key=lambda blob: blob.pixels())
    right = max(right_group, key=lambda blob: blob.pixels())
    return left, right


def detect_zone(frame, width, height, black_filter, left_filter, right_filter,
                field_color="blue"):
    """场地模式:用黑色分界线把场地色块分成左右两块,上报左右中心和黑线中心。

    黑线确认后把当前场地色(红/蓝)按黑色中心 x 分成左右两块;黑线缺失或
    只有一侧色块时,用色块回退估计/补齐左右两侧,继续输出 11/12,保证 STM32
    仍能按场地 y 停车。黑线和色块都没有 -> (0)。
    左右一起发:(11,lx,ly,line,12,rx,ry,line),其中 line 复用为黑色中线
    中心 x 像素(0=未知)，供 STM32 做黑线居中的差速视觉纠偏。
    场地色(1)/黑色(2)只作内部标记,不再发送。
    """
    now = time.monotonic()
    field_lab, field_pixels_min, _ = _field_thresholds(field_color)

    # ---- 黑色分界线(内部自带 空间滤波 + 场地色门限 + 时间滤波) ----
    black_tracked = black.detect_black(
        frame, width, height, black_filter, now,
        field_lab=field_lab, field_pixels_min=field_pixels_min,
    )

    # ---- 场地色块:不合并,靠黑线分成左右 ----
    field_blobs = black.collect_blobs(frame, field_lab, field_pixels_min,
                                      width, height, merge=False)
    left_blob = right_blob = None
    if black_tracked is not None:
        bx, by, bw, bh = black_tracked
        line_x = bx + bw / 2.0
        for blob in field_blobs:
            if blob.cxf() < line_x:  # 质心在黑线左边
                if left_blob is None or blob.pixels() > left_blob.pixels():
                    left_blob = blob
            else:
                if right_blob is None or blob.pixels() > right_blob.pixels():
                    right_blob = blob
    elif config.ZONE_BLACK_MISSING_FALLBACK:
        # 黑线丢失时不直接放弃：用场地色块估计左右，继续给 11/12
        left_blob, right_blob = _field_fallback_sides(field_blobs)
    # 黑线存在但只识别到一侧色块时也补齐，保证 STM32 始终有场地 y 可用
    if config.ZONE_BLACK_MISSING_FALLBACK and (left_blob is None or right_blob is None):
        fallback_left, fallback_right = _field_fallback_sides(field_blobs)
        if left_blob is None:
            left_blob = fallback_left
        if right_blob is None:
            right_blob = fallback_right

    left_tracked = left_filter.update(left_blob, now)
    right_tracked = right_filter.update(right_blob, now)

    # ---- 画图:原始场地色块细框 + L/R 跟踪框(黑线绿框由 detect_black 画) ----
    raw_color = ((0, 0, 255) if str(field_color).lower() == "blue"
                 else (255, 0, 0))
    for blob in field_blobs:
        frame.draw_rect(blob.x(), blob.y(), blob.w(), blob.h(),
                        color=image.Color.from_rgb(*raw_color), thickness=1)
    items = ((left_tracked, (0, 120, 255), "L"),
             (right_tracked, (0, 220, 220), "R"))
    for item, color, tag in items:
        if item is None:
            continue
        tx, ty, tw, th = item
        frame.draw_rect(tx, ty, tw, th, color=image.Color.from_rgb(*color), thickness=3)
        frame.draw_string(tx, max(0, ty - 18),
                          "{} {}x{}".format(tag, tw, th),
                          color=image.Color.from_rgb(*color))
        frame.draw_rect(int(tx + tw / 2) - 5, int(ty + th / 2) - 5, 10, 10,
                        color=image.Color.from_rgb(255, 255, 0), thickness=2)

    # ---- 左右一起发:(11,lx,ly,line,12,rx,ry,line);任一侧缺失则 (0) ----
    if left_tracked is None or right_tracked is None:
        return encode_zone_frame(None, width, height)

    # line 字段复用为黑色中线中心 x 像素(0=未知)：
    # 有黑线跟踪结果时优先用黑线中心；黑线缺失但左右色块都在时用两色块
    # 质心中点近似中线，供 STM32 做“黑线居中”的两轮差速视觉纠偏。
    line_x = 0
    if black_tracked is not None:
        bx, by, bw, bh = black_tracked
        line_x = int(round(bx + bw / 2.0))
    elif left_blob is not None and right_blob is not None and left_blob is not right_blob:
        line_x = int(round((left_blob.cxf() + right_blob.cxf()) / 2.0))

    lx, ly, lw, lh = left_tracked
    rx, ry, rw, rh = right_tracked
    return encode_zone_sides(
        {"class_id": 2, "x": lx, "y": ly, "w": lw, "h": lh, "line": line_x},
        {"class_id": 3, "x": rx, "y": ry, "w": rw, "h": rh, "line": line_x},
        width,
        height,
    )


def main():
    """主流程:加载模型、初始化串口/相机,循环检测并每帧发送一帧 ASCII 数据。"""
    target_detector = RawYOLO11Detector(config.TARGET_MODEL_PATH)  # 目标检测模型
    target_labels = validate_detector(target_detector, config.EXPECTED_LABELS)
    # 物料模式也要报测距:用同一份标定文件,按目标类别高度反推距离
    target_distance_estimator = DistanceEstimator(
        config.DISTANCE_CALIBRATION_PATH, target_labels
    )
    mode = MODE_TARGET  # 默认处于目标检测模式
    command_parser = CommandParser()  # 处理串口命令拆包/粘连
    serial = initialize_uart()  # 打开 UART4


    
    if START_IN_ZONE_MODE:
        # 调试用:开机直接进入模式 2(当前场地色块阈值),便于上板观察效果
        mode = MODE_ZONE
        print("BOOT IN MODE 2 FIELD/BLACK BLOB (threshold)")


    cam = camera.Camera(
        target_detector.input_width(),
        target_detector.input_height(),
        target_detector.input_format(),
    )
    screen = display.Display()
    print("Target detector labels:", target_labels)
    print("UART4: {} baud, TX={}, RX={}".format(
        config.UART_BAUD, config.UART_TX_PIN, config.UART_RX_PIN
    ))
    last_log_time = 0.0  # 用于限制打印频率:每秒最多输出一条帧数据
    black_filter = black.BlackFilter()  # 模式 2 黑色分界线的时间滤波器
    left_filter = black.BlackFilter()  # 黑线左侧场地色块
    right_filter = black.BlackFilter()  # 黑线右侧场地色块
    target_lock_filter = TargetLockFilter()  # 模式 1 摄像头端目标锁
    field_memory_filter = FieldMemoryFilter()  # 模式 1 强证据短记忆
    second_round = False  # 第一轮绿色；经过一次场地后进入第二轮
    field_mode_seen = False
    target_lock_filter.enabled = False  # 第一次模式 1 不锁定
    field_color = str(getattr(config, "DEFAULT_FIELD_COLOR", "red")).lower()

    while not app.need_exit():
        # 解析串口收到的模式/场地颜色命令
        for command in command_parser.feed(serial.read()):
            if command == "WULIAO":
                mode = MODE_TARGET
                black_filter.reset()
                left_filter.reset()
                right_filter.reset()
                if field_mode_seen:
                    second_round = True
                target_lock_filter.enabled = bool(
                    config.TARGET_LOCK_ENABLE and second_round
                )
                target_lock_filter.set_second_round(second_round)
                field_memory_filter.reset()
                print("MODE 1 TARGET")
            elif command == "CHANGDI":
                # 模式 2 走颜色阈值,不需要加载任何模型
                mode = MODE_ZONE
                black_filter.reset()
                left_filter.reset()
                right_filter.reset()
                field_mode_seen = True
                target_lock_filter.reset()
                field_memory_filter.reset()
                print("MODE 2 SIDE FIELD (L=11 R=12)")
            elif command in ("RED", "BLUE"):
                new_color = command.lower()
                if new_color != field_color:
                    field_color = new_color
                    black_filter.reset()
                    left_filter.reset()
                    right_filter.reset()
                    field_memory_filter.reset()
                print("FIELD COLOR {}".format(field_color.upper()))

        frame = cam.read()
        # 按当前模式推理,生成要发送的 ASCII 帧
        if mode == MODE_TARGET:
            payload = detect_targets(target_detector, frame, target_distance_estimator,
                                     target_lock=target_lock_filter,
                                     field_memory_filter=field_memory_filter,
                                     field_color=field_color)
        else:
            payload = detect_zone(
                frame,
                target_detector.input_width(),
                target_detector.input_height(),
                black_filter,
                left_filter,
                right_filter,
                field_color=field_color,
            )
        draw_mode_indicator(frame, mode, field_color)  # 左上角叠加模式编号和场地颜色
        serial.write(payload.encode("ascii"))  # 每帧通过串口发送一次
        now = time.monotonic()
        if now - last_log_time >= 1.0:
            print(payload.strip())  # 限频打印,便于在控制台观察输出
            last_log_time = now
        screen.show(frame)


if __name__ == "__main__":
    main()
