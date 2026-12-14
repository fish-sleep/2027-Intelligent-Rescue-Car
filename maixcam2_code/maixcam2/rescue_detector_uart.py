"""MaixCAM2 四分类检测器:每帧图像通过串口发送一帧 ASCII 数据。"""

import time

import numpy as np
from maix import app, camera, display, err, image, nn, pinmap, tensor, uart

# 优先按包方式相对导入(以包部署时);作为独立脚本运行时回退到顶层导入。
try:
    from . import config
    from . import black
    from .distance import DistanceEstimator
    from .protocol import CommandParser, CLASS_TYPES, SIDE_COMMAND, encode_frame, encode_zone_frame
except ImportError:
    import config
    import black
    from distance import DistanceEstimator
    from protocol import CommandParser, CLASS_TYPES, SIDE_COMMAND, encode_frame, encode_zone_frame


DFL_OUTPUT = "/model.23/dfl/conv/Conv_output_0"  # 边框四方向距离输出的节点名
SCORE_OUTPUT = "/model.23/Sigmoid_output_0"  # 各 anchor 类别得分输出的节点名
STRIDES = (8, 16, 32)  # YOLO11 三个检测头的下采样步长
MAX_NMS_CANDIDATES = 300  # 进入 NMS 的最大候选框数,控制计算量
MODE_TARGET = 1  # 模式 1:目标(物资/伤员/危险品)检测
MODE_ZONE = 2  # 模式 2:红色投放区(t=1) + 黑色边界(t=2);收到 B 后改为左=11/右=12
START_IN_ZONE_MODE = 0  # 开机是否直接进入模式 2(1=开机就红/黑识别,0=先停在模式 1)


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


def draw_mode_indicator(frame, mode):
    """在画面左上角绘制当前模式编号(1=目标, 2=投放区)。"""
    frame.draw_rect(0, 0, 48, 48, color=image.Color.from_rgb(0, 0, 0), thickness=-1)
    frame.draw_string(
        12,
        5,
        str(mode),
        color=image.Color.from_rgb(255, 255, 255),
        scale=2,
    )


def detect_targets(detector, frame, distance_estimator):
    """目标模式:检测所有目标,逐个估算测距,画框并生成 ASCII 帧。"""
    objects = detector.detect(
        frame,
        conf_th=config.CONFIDENCE_THRESHOLD,
        iou_th=config.IOU_THRESHOLD,
    )
    # 按得分降序,最多上报 config.MAX_TARGETS 个目标
    selected = sorted(objects, key=lambda obj: obj.score, reverse=True)[: config.MAX_TARGETS]
    detections = []
    for obj in selected:
        center_x = int(round(obj.x + obj.w / 2))
        center_y = int(round(obj.y + obj.h / 2))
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
            }
        )
        target_type = CLASS_TYPES[obj.class_id]  # 协议约定的目标类型编号
        frame.draw_rect(obj.x, obj.y, obj.w, obj.h, color=image.COLOR_RED, thickness=2)
        # 框上方标注:类型、置信度、中心坐标、测距
        frame.draw_string(
            obj.x,
            max(0, obj.y - 18),
            "T{} {:.0f}% ({},{}) D{}".format(
                target_type, obj.score * 100, center_x, center_y,
                "{}mm".format(distance_mm) if distance_mm else "?",
            ),
            color=image.Color.from_rgb(0, 0, 0),
        )
    return encode_frame(detections, detector.input_width(), detector.input_height())


def detect_zone(frame, width, height, zone_filter, black_filter,
                left_filter, right_filter, split_sides=False):
    """投放区模式(模式 2)。

    默认:黑色(t=2)优先,其次红色(t=1),都没有发 (0)。
    split_sides=True(收到 "B" 之后):改为以黑色中心为界,发左红(t=11)/右红(t=12)。
    帧格式始终是 (t,x,y,line) 四个字段。
    """
    if split_sides:
        return detect_zone_side(frame, width, height,
                                black_filter, left_filter, right_filter)

    now = time.monotonic()

    # ---- 黑色边界:先跑,必须在画任何叠加框之前,避免框线像素污染色块判定 ----
    # black.detect_black 内部自带:空间滤波 + 红垫门限 + 时间滤波 + 画绿框
    black_tracked = black.detect_black(frame, width, height, black_filter, now)

    # ---- 红色投放区:LAB 阈值 + 空间滤波 + 时间滤波 ----
    red_blobs = black.collect_blobs(frame, config.RED_LAB, config.RED_PIXELS_MIN,
                                    width, height)
    red = max(red_blobs, key=lambda b: b.pixels()) if red_blobs else None
    candidates = []
    if red is not None:
        candidates.append((0, red.x(), red.y(), red.w(), red.h(), red.pixels()))
    red_tracked = zone_filter.update(candidates, now)

    # ---- 画原始候选:红框 ----
    if red is not None:
        frame.draw_rect(red.x(), red.y(), red.w(), red.h(),
                        color=image.Color.from_rgb(255, 0, 0), thickness=2)
        frame.draw_string(red.x(), max(0, red.y() - 18),
                          "RED {}px".format(red.pixels()),
                          color=image.Color.from_rgb(255, 80, 80))
    # ---- 画红色跟踪框(蓝色粗框)+ 中心点 ----
    if red_tracked is not None:
        _, tx, ty, tw, th = red_tracked
        frame.draw_rect(tx, ty, tw, th, color=image.Color.from_rgb(0, 120, 255), thickness=3)
        frame.draw_rect(int(tx + tw / 2) - 5, int(ty + th / 2) - 5, 10, 10,
                        color=image.Color.from_rgb(255, 255, 0), thickness=2)

    # ---- 输出:黑优先(class_id=1 -> 协议 t=2),其次红(t=1),都没有发 (0) ----
    if black_tracked is not None:
        bx, by, bw, bh = black_tracked
        detection = {"class_id": 1, "x": bx, "y": by, "w": bw, "h": bh, "line": 0}
    elif red_tracked is not None:
        _, rx, ry, rw, rh = red_tracked
        detection = {"class_id": 0, "x": rx, "y": ry, "w": rw, "h": rh, "line": 0}
    else:
        detection = None
    return encode_zone_frame(detection, width, height)


def detect_zone_side(frame, width, height, black_filter, left_filter, right_filter):
    """模式 3(收到 "B" 后进入):以黑色中心为分界,分别上报左右红色。

    左红 -> (11,x,y,0),右红 -> (12,x,y,0);哪一侧认到就发哪一侧,都没有发 (0)。
    帧格式仍是 (t,x,y,line) 四个字段,没有改协议。
    """
    now = time.monotonic()

    black_tracked = black.detect_black(frame, width, height, black_filter, now)

    # merge=False:红块不合并,靠黑线分成左右
    red_blobs = black.collect_blobs(frame, config.RED_LAB, config.RED_PIXELS_MIN,
                                    width, height, merge=False)
    left_blob = right_blob = None
    if black_tracked is not None:
        bx, by, bw, bh = black_tracked
        line_x = bx + bw / 2.0
        for blob in red_blobs:
            if blob.cxf() < line_x:  # 质心在黑线左边
                if left_blob is None or blob.pixels() > left_blob.pixels():
                    left_blob = blob
            else:
                if right_blob is None or blob.pixels() > right_blob.pixels():
                    right_blob = blob

    left_tracked = left_filter.update(left_blob, now)
    right_tracked = right_filter.update(right_blob, now)

    # ---- 画图:原始红块细框 + L/R 跟踪框 ----
    for blob in red_blobs:
        frame.draw_rect(blob.x(), blob.y(), blob.w(), blob.h(),
                        color=image.Color.from_rgb(255, 0, 0), thickness=1)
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

    # ---- 组装串口帧:左=11,右=12;帧格式不变 ----
    parts = []
    if left_tracked is not None:
        lx, ly, lw, lh = left_tracked
        parts.append(encode_zone_frame(
            {"class_id": 2, "x": lx, "y": ly, "w": lw, "h": lh, "line": 0},
            width, height))
    if right_tracked is not None:
        rx, ry, rw, rh = right_tracked
        parts.append(encode_zone_frame(
            {"class_id": 3, "x": rx, "y": ry, "w": rw, "h": rh, "line": 0},
            width, height))
    if not parts:
        return encode_zone_frame(None, width, height)
    return "".join(parts)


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
        # 调试用:开机直接进入模式 2(红色色块阈值),便于上板观察效果
        mode = MODE_ZONE
        print("BOOT IN MODE 2 RED/BLACK BLOB (threshold)")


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
    zone_filter = black.ZoneFilter()  # 模式 2 单块红(无黑线时)的时间滤波器
    black_filter = black.BlackFilter()  # 模式 2 黑色时间滤波器(复用 black.py)
    left_filter = black.BlackFilter()  # 黑线左侧红色
    right_filter = black.BlackFilter()  # 黑线右侧红色
    zone_split = False  # 模式 2 内:收到 B 之后改为报左右红(11/12)

    while not app.need_exit():
        # 解析串口收到的模式切换命令
        for command in command_parser.feed(serial.read()):
            if command == "WULIAO":
                mode = MODE_TARGET
                zone_split = False
                zone_filter.reset()
                black_filter.reset()
                left_filter.reset()
                right_filter.reset()
                print("MODE 1 TARGET")
            elif command == "CHANGDI":
                # 模式 2 走颜色阈值,不需要加载任何模型
                mode = MODE_ZONE
                zone_split = False
                zone_filter.reset()
                black_filter.reset()
                left_filter.reset()
                right_filter.reset()
                print("MODE 2 RED/BLACK BLOB")
            elif command == SIDE_COMMAND.decode():
                # 车在黑色区域停稳后,下位机发 B:仍在模式 2,改为区分左/右红块(11/12)
                mode = MODE_ZONE
                zone_split = True
                zone_filter.reset()
                black_filter.reset()
                left_filter.reset()
                right_filter.reset()
                print("MODE 2 SIDE RED (L=11 R=12)")

        frame = cam.read()
        # 按当前模式推理,生成要发送的 ASCII 帧
        if mode == MODE_TARGET:
            payload = detect_targets(target_detector, frame, target_distance_estimator)
        else:
            payload = detect_zone(
                frame,
                target_detector.input_width(),
                target_detector.input_height(),
                zone_filter,
                black_filter,
                left_filter,
                right_filter,
                zone_split,
            )
        draw_mode_indicator(frame, mode)  # 左上角叠加当前模式编号
        serial.write(payload.encode("ascii"))  # 每帧通过串口发送一次
        now = time.monotonic()
        if now - last_log_time >= 1.0:
            print(payload.strip())  # 限频打印,便于在控制台观察输出
            last_log_time = now
        screen.show(frame)


if __name__ == "__main__":
    main()
