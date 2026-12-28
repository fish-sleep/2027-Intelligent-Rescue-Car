"""YOLO11 原始解码与模型标签校验。"""

import numpy as np
from maix import image, nn, tensor

DFL_OUTPUT = "/model.23/dfl/conv/Conv_output_0"

SCORE_OUTPUT = "/model.23/Sigmoid_output_0"

STRIDES = (8, 16, 32)

MAX_NMS_CANDIDATES = 300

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
