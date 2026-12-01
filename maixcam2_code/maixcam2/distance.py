"""MaixCAM2 检测结果的按类别距离估算。"""

from __future__ import annotations

import json


INVALID_DISTANCE_MM = 0  # 距离未知/无效时的返回值(协议规定 0 表示 unknown)


class DistanceEstimator:
    """根据检测框高度(或可选标定文件)估算距离(毫米)。"""

    def __init__(self, path, labels):
        self._labels = tuple(labels)  # 类别索引 -> 类别名
        self._models = {}  # 每类标定的 "距离 = a / 框高 + b" 模型
        # 等效焦距由现场标定反推: f = a / H = 28340.09 / 40mm ≈ 708.5 px,
        # 已含 YOLO 框不贴边的放大系数;标定文件里的每类别 a、b 优先生效。
        self._focal_y_px = 708.5  # 等效焦距(像素),未标定类别的兜底参数
        self._physical_heights_mm = {  # 各类目标的假定物理高度(毫米)
            "ordinary_supply": 40.0,
            "core_supply": 40.0,
            "casualty": 40.0,
            "hazard": 40.0,
            "red_zone": 360.0,
            "blue_zone": 360.0,
        }
        try:
            with open(path, "r", encoding="utf-8") as stream:
                document = json.load(stream)
        except (OSError, ValueError) as error:
            # 标定文件缺失或损坏:退回到默认针孔模型近似,不中断运行
            print("Distance calibration unavailable:", error)
            return

        classes = document.get("classes", {})
        for label in self._labels:
            values = classes.get(label)
            if not values:
                continue  # 该类别没有标定数据,使用默认近似
            try:
                a = float(values["a"])
                b = float(values["b"])
            except (KeyError, TypeError, ValueError):
                print("Invalid distance calibration for", label)
                continue
            if a <= 0:
                # a 必须为正,否则距离随框高增大反而变小,不合理
                print("Distance calibration coefficient a must be positive for", label)
                continue
            self._models[label] = (a, b)  # 保存有效的标定系数

    def estimate(self, class_id, bbox_width, bbox_height):
        """返回目标到相机的估计距离(毫米),无法估计返回 0。"""
        del bbox_width  # 宽度暂未使用,预留给未来的宽/高融合标定。
        if class_id < 0 or class_id >= len(self._labels):
            return INVALID_DISTANCE_MM  # 类别索引越界
        pixel_height = float(bbox_height)
        if pixel_height <= 0:
            return INVALID_DISTANCE_MM  # 框高非正,无法计算

        label = self._labels[class_id]
        model = self._models.get(label)
        if model is not None:
            # 优先使用标定模型:distance = a / bbox_height + b
            a, b = model
            value = int(round(a / pixel_height + b))
        else:
            # 未标定:针孔模型 distance = 焦距 * 物理高度 / 像素高度
            physical_height = self._physical_heights_mm.get(label)
            if physical_height is None:
                return INVALID_DISTANCE_MM  # 未知类别,没有假定高度
            value = int(round(self._focal_y_px * physical_height / pixel_height))
        if value <= 0 or value > 65535:
            # 超出协议可表达的 uint16 范围,视为无效
            return INVALID_DISTANCE_MM
        return value

    def calibrated_labels(self):
        """列出实际带有标定系数的类别名,便于检查标定覆盖情况。"""
        return tuple(label for label in self._labels if label in self._models)
