"""独立运行:只检测红色场地中的黑色分界线,输出黑条中心坐标。

用法:
    MaixVision 直接打开本文件运行,或 python3 black_center.py

阈值全部来自 config.py:
    RED_LAB / RED_PIXELS_MIN
    BLACK_LAB / BLACK_PIXELS_MIN / BLACK_PIXELS_MAX
    BLACK_NEAR_RED_MARGIN / ZONE_MIN_FILL / ZONE_MIN_HITS / ZONE_HOLD_MS ...

输出:
    屏幕显示检测框和黑色中心坐标
    UART4 每帧发送 (2,x,y,0)\r\n; 没检测到黑线发 (0)\r\n
    (2 是原协议里"黑色边界"的类型编号; 若只想看屏幕/日志, 把 SEND_UART 改 0)
"""

import os
import sys
import time

from maix import app, camera, display, err, image, pinmap, uart

# MaixVision 直接运行时只上传当前文件到 /tmp/maixpy_run/main.py,
# 同目录没有 black.py/config.py/protocol.py; 这里把已安装 app 目录加入导入路径。
_IMPORT_DIRS = (
    "/maixapp/apps/rescue_detector",
    os.path.dirname(os.path.abspath(__file__)),
    os.getcwd(),
)
for _dir in _IMPORT_DIRS:
    if _dir and os.path.isdir(_dir) and _dir not in sys.path:
        sys.path.insert(0, _dir)

try:
    from . import black, config
    from .protocol import encode_zone_frame
except ImportError:
    try:
        import black
        import config
        from protocol import encode_zone_frame
    except ImportError as error:
        raise SystemExit(
            "black_center: 找不到 black.py/config.py/protocol.py。\n"
            "请确认设备已安装 rescue_detector app (/maixapp/apps/rescue_detector), "
            "或把本文件与这些 .py 放在同一目录。\n"
            "原始错误: {}".format(error)
        )


CAM_W, CAM_H = 640, 480
FIELD_COLOR = "red"      # 这个脚本专门测红场里的黑条; 蓝场可改 "blue"
SEND_UART = 1            # 1=通过 UART4 发 (2,x,y,0)/(0); 0=只显示和打印
PRINT_PERIOD_S = 0.2     # 控制台最多每 0.2 秒打印一次


def _field_thresholds():
    if FIELD_COLOR == "blue":
        return config.BLUE_LAB, config.BLUE_PIXELS_MIN
    return config.RED_LAB, config.RED_PIXELS_MIN


def _black_lab():
    if FIELD_COLOR == "blue":
        return getattr(config, "BLACK_LAB_BLUE", black.BLACK_LAB)
    return black.BLACK_LAB


def _field_on_both_sides(frame, blob, field_lab):
    """黑块左右边缘外都必须能找到当前场地色,只保留中间分界条带。"""
    l_min, l_max, a_min, a_max, b_min, b_max = field_lab
    x0 = int(blob.x())
    y0 = int(blob.y())
    x1 = int(blob.x() + blob.w())
    y1 = int(blob.y() + blob.h())
    search_px = max(1, int(getattr(config, "BLACK_SIDE_SEARCH_PX", 80)))
    min_rows = max(1, int(getattr(config, "BLACK_SIDE_MIN_ROWS", 1)))
    matched_rows = 0
    for frac in (0.25, 0.5, 0.75):
        py = int(round(y0 + (y1 - y0) * frac))
        if py < 0 or py >= CAM_H:
            continue
        left = False
        right = False
        for dx in range(1, search_px + 1):
            px = x0 - dx
            if px < 0:
                break
            rgb = frame.get_pixel(px, py, True)
            ll, aa, bb = black.rgb_to_lab(rgb[0], rgb[1], rgb[2])
            if (l_min <= ll <= l_max and a_min <= aa <= a_max
                    and b_min <= bb <= b_max):
                left = True
                break
        for dx in range(1, search_px + 1):
            px = x1 + dx
            if px >= CAM_W:
                break
            rgb = frame.get_pixel(px, py, True)
            ll, aa, bb = black.rgb_to_lab(rgb[0], rgb[1], rgb[2])
            if (l_min <= ll <= l_max and a_min <= aa <= a_max
                    and b_min <= bb <= b_max):
                right = True
                break
        if left and right:
            matched_rows += 1
    return matched_rows >= min_rows


def _run_has_field_both_sides(frame, py, run_start, run_end, field_lab):
    """某一行的一段黑块左右是否都有场地色。"""
    l_min, l_max, a_min, a_max, b_min, b_max = field_lab
    search_px = max(1, int(getattr(config, "BLACK_SIDE_SEARCH_PX", 80)))
    left = False
    right = False
    for dx in range(1, search_px + 1):
        px = run_start - dx
        if px < 0:
            break
        rgb = frame.get_pixel(px, py, True)
        ll, aa, bb = black.rgb_to_lab(rgb[0], rgb[1], rgb[2])
        if (l_min <= ll <= l_max and a_min <= aa <= a_max
                and b_min <= bb <= b_max):
            left = True
            break
    for dx in range(1, search_px + 1):
        px = run_end + dx
        if px >= CAM_W:
            break
        rgb = frame.get_pixel(px, py, True)
        ll, aa, bb = black.rgb_to_lab(rgb[0], rgb[1], rgb[2])
        if (l_min <= ll <= l_max and a_min <= aa <= a_max
                and b_min <= bb <= b_max):
            right = True
            break
    return left and right


def _scan_middle_strip(frame, blob, field_lab, black_lab=None):
    """大黑块(黑线+紫色边框粘连)里按行找左右都有场地色的黑条。"""
    if black_lab is None:
        black_lab = black.BLACK_LAB
    bl_min, bl_max, ba_min, ba_max, bb_min, bb_max = black_lab
    x0 = max(0, int(blob.x()))
    y0 = max(0, int(blob.y()))
    x1 = min(CAM_W - 1, int(blob.x() + blob.w()))
    y1 = min(CAM_H - 1, int(blob.y() + blob.h()))
    accepted = []
    for frac in (0.1, 0.25, 0.4, 0.5, 0.6, 0.75, 0.9):
        py = int(round(y0 + (y1 - y0) * frac))
        if py < 0 or py >= CAM_H:
            continue
        run_start = None
        for px in range(x0, x1 + 2):
            is_black = False
            if px <= x1:
                rgb = frame.get_pixel(px, py, True)
                ll, aa, bb = black.rgb_to_lab(rgb[0], rgb[1], rgb[2])
                is_black = (bl_min <= ll <= bl_max and ba_min <= aa <= ba_max
                            and bb_min <= bb <= bb_max)
            if is_black:
                if run_start is None:
                    run_start = px
            elif run_start is not None:
                if _run_has_field_both_sides(frame, py, run_start, px - 1,
                                             field_lab):
                    accepted.append((run_start, px - 1, py))
                run_start = None
    if not accepted:
        return None
    min_x = min(item[0] for item in accepted)
    max_x = max(item[1] for item in accepted)
    min_y = min(item[2] for item in accepted)
    max_y = max(item[2] for item in accepted)
    return _Box(min_x, min_y, max_x - min_x + 1, max_y - min_y + 1)


class _Box:
    """BlackFilter.update 需要的轻量框对象。"""

    def __init__(self, x, y, w, h):
        self._x, self._y, self._w, self._h = x, y, w, h

    def x(self):
        return self._x

    def y(self):
        return self._y

    def w(self):
        return self._w

    def h(self):
        return self._h


def _detect_middle_black(frame, black_filter, now, field_lab, field_pixels_min):
    """黑线必须位于场地色块内部,且左右两侧都有场地色。"""
    field_blobs = black.collect_blobs(
        frame, field_lab, field_pixels_min, CAM_W, CAM_H)
    field = max(field_blobs, key=lambda b: b.pixels()) if field_blobs else None
    black_lab = _black_lab()
    black_blobs = black.collect_blobs(
        frame, black_lab, black.BLACK_PIXELS_MIN, CAM_W, CAM_H,
        black.ZONE_MIN_FILL_BLACK, max_pixels=black.BLACK_PIXELS_MAX)
    if field is None:
        black_blobs = []
    else:
        black_blobs = [
            blob for blob in black_blobs
            if black.near_red(blob, field, black.BLACK_NEAR_RED_MARGIN)
        ]
    candidates = [
        blob for blob in black_blobs
        if _field_on_both_sides(frame, blob, field_lab)
    ]
    candidate = max(candidates, key=lambda b: b.pixels()) if candidates else None
    if candidate is None and black_blobs:
        # 紫色边框和黑线粘连时,大框左右外侧不一定有红色;按行拆出中间黑条。
        for blob in sorted(black_blobs, key=lambda b: b.pixels(), reverse=True):
            scanned = _scan_middle_strip(
                frame, blob, field_lab, black_lab=black_lab)
            if scanned is not None:
                candidate = scanned
                break
    tracked = black_filter.update(candidate, now)
    if tracked is not None:
        tx, ty, tw, th = tracked
        frame.draw_rect(tx, ty, tw, th,
                        color=image.Color.from_rgb(0, 255, 0), thickness=3)
        frame.draw_rect(int(tx + tw / 2) - 5, int(ty + th / 2) - 5, 10, 10,
                        color=image.Color.from_rgb(255, 255, 0), thickness=2)
    return tracked


def _init_uart():
    """复用 A21/A22 为 UART4,用于把黑条中心发给下位机。"""
    err.check_raise(
        pinmap.set_pin_function(config.UART_TX_PIN, "UART4_TX"),
        "Failed to map UART4 TX",
    )
    err.check_raise(
        pinmap.set_pin_function(config.UART_RX_PIN, "UART4_RX"),
        "Failed to map UART4 RX",
    )
    return uart.UART(config.UART_DEVICE, config.UART_BAUD)


def _make_payload(tracked):
    """黑条中心按原场地帧协议编码成 (2,x,y,0); 无黑条为 (0)。"""
    if tracked is None:
        return encode_zone_frame(None, CAM_W, CAM_H)
    tx, ty, tw, th = tracked
    detection = {
        "class_id": 1,       # ZONE_TYPES[1] = 2: 黑色边界
        "x": tx,
        "y": ty,
        "w": tw,
        "h": th,
        "line": 0,
    }
    return encode_zone_frame(detection, CAM_W, CAM_H)


def main():
    cam = camera.Camera(CAM_W, CAM_H, image.Format.FMT_RGB888)
    cam.skip_frames(30)  # 等自动曝光/白平衡稳定
    screen = display.Display()
    uart_port = _init_uart() if SEND_UART else None
    black_filter = black.BlackFilter()
    field_lab, field_pixels_min = _field_thresholds()
    last_print = 0.0

    print("BLACK CENTER  FIELD={}  SEND_UART={}".format(FIELD_COLOR.upper(), SEND_UART))
    if SEND_UART:
        print("UART4 {} baud TX={} RX={}".format(
            config.UART_BAUD, config.UART_TX_PIN, config.UART_RX_PIN))

    while not app.need_exit():
        frame = cam.read()
        now = time.monotonic()

        # 只用黑块: 必须在场地色块内部, 且黑块左右两侧都有场地色
        tracked = _detect_middle_black(
            frame, black_filter, now, field_lab, field_pixels_min)
        payload = _make_payload(tracked)

        if uart_port is not None:
            uart_port.write(payload.encode("ascii"))

        if now - last_print >= PRINT_PERIOD_S:
            if tracked is None:
                print("BLACK NONE")
            else:
                tx, ty, tw, th = tracked
                print("BLACK CENTER x={} y={} w={} h={}".format(
                    int(tx + tw / 2.0), int(ty + th / 2.0), tw, th))
            print(payload.strip())
            last_print = now

        # 屏幕顶部状态条
        frame.draw_rect(0, 0, CAM_W, 34,
                        color=image.Color.from_rgb(0, 0, 0), thickness=-1)
        if tracked is None:
            text = "{} FIELD  BLACK NOT FOUND".format(FIELD_COLOR.upper())
            color = image.Color.from_rgb(255, 180, 0)
        else:
            tx, ty, tw, th = tracked
            text = "{} FIELD  BLACK CENTER ({},{})".format(
                FIELD_COLOR.upper(), int(tx + tw / 2.0), int(ty + th / 2.0))
            color = image.Color.from_rgb(0, 255, 0)
        frame.draw_string(6, 8, text, color=color, scale=2)
        screen.show(frame)


if __name__ == "__main__":
    main()
