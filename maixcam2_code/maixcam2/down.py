"""MaixCAM2 低头 ROI 线框预览。

独立运行:相机画面正常显示,只用绿色线框画出 ROI。
不做二值化、不对 ROI 外涂黑、不加载模型、不碰串口。
"""

import cv2
import numpy as np
from maix import app, camera, display, image

CAM_W, CAM_H = 640, 480

# 原始标定尺寸
SRC_W, SRC_H = 1311, 987

# 1311x987 原图上的 ROI 点，顺序保持不变
ROI_POINTS_SRC = [
    (108, 464),   # P0
    (218, 189),   # P1
    (653, 1),     # P2
    (1166, 161),  # P3
    (1283, 448),  # P4
]

# 换算到当前 640x480 显示坐标
ROI_POINTS = [
    (int(round(x * CAM_W / SRC_W)), int(round(y * CAM_H / SRC_H)))
    for x, y in ROI_POINTS_SRC
]

ROI_POLY = np.array(ROI_POINTS, dtype=np.int32)

# 换算后的矩形 ROI，可用于 find_blobs(roi=ROI_RECT)
_xs = [p[0] for p in ROI_POINTS]
_ys = [p[1] for p in ROI_POINTS]
ROI_RECT = (
    min(_xs), min(_ys),
    max(_xs) - min(_xs), max(_ys) - min(_ys),
)

ROI_COLOR = (0, 255, 0)  # BGR 绿色
ROI_THICKNESS = 2


def in_roi(x, y):
    """判断 640x480 图像坐标 (x, y) 是否在 ROI 内。"""
    return cv2.pointPolygonTest(
        ROI_POLY, (float(x), float(y)), False) >= 0


def draw_roi(frame):
    """只在原图上叠加 ROI 线框，保留全部原始画面。"""
    arr = image.image2cv(frame, ensure_bgr=True, copy=True)
    cv2.polylines(
        arr, [ROI_POLY], isClosed=True,
        color=ROI_COLOR, thickness=ROI_THICKNESS)
    return image.cv2image(arr, bgr=True)


def main():
    cam = camera.Camera(CAM_W, CAM_H, image.Format.FMT_RGB888)
    screen = display.Display()
    print("ROI_POINTS_640x480 =", ROI_POINTS)
    while not app.need_exit():
        frame = cam.read()
        screen.show(draw_roi(frame))


if __name__ == "__main__":
    main()
