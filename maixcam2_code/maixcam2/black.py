"""黑色色块识别 demo(独立脚本,MaixVision 里直接打开本文件运行)。

用途:现场验证 config.BLACK_LAB 是否稳定。屏幕上实时显示:
    红框   = 红垫原始候选(只用于判断"黑线在不在垫子上")
    白框   = 黑色原始候选
    绿粗框 = 经过空间 + 时间滤波后,最终认下的黑块

检测流程和主程序模式 2 完全一致:
    find_blobs(BLACK_LAB)
    -> 空间滤波:面积、最小尺寸、填充率、超大框
    -> 若画面里有红块,只保留红块附近(外扩 15%)的黑块
    -> 时间滤波:连续 N 帧确认、丢失保持、位置平滑、跳变重置

不需要模型、不碰串口、不控制补光灯,可以单独运行。
"""

import time

from maix import app, camera, display, image

try:
    from . import config  # 作为包内模块被 import 时(如 rescue_detector_uart)
except ImportError:
    try:
        import config  # 作为项目里的文件运行时,读取统一配置
    except ImportError:
        config = None  # 单文件运行时没有 config.py,用下面的内置默认值


def _cfg(name, default):
    """优先用 config.py 里的值;没有 config 或没有该字段就用默认值。"""
    return getattr(config, name, default) if config is not None else default


# ============================ 可调参数 ============================
CAM_W, CAM_H = 640, 480        # 相机画面尺寸

BLACK_LAB = _cfg("BLACK_LAB", (0, 30, 0, 20, -5, 40))
BLACK_PIXELS_MIN = _cfg("BLACK_PIXELS_MIN", 300)
BLACK_PIXELS_MAX = _cfg("BLACK_PIXELS_MAX", 20000)
BLACK_NEAR_RED_MARGIN = _cfg("BLACK_NEAR_RED_MARGIN", 0.15)
BLACK_REQUIRE_BOTH_SIDES = _cfg("BLACK_REQUIRE_BOTH_SIDES", 1)
BLACK_SIDE_SEARCH_PX = _cfg("BLACK_SIDE_SEARCH_PX", 80)
BLACK_SIDE_MIN_ROWS = _cfg("BLACK_SIDE_MIN_ROWS", 1)
RED_LAB = _cfg("RED_LAB", (12, 65, 28, 75, 8, 45))
RED_PIXELS_MIN = _cfg("RED_PIXELS_MIN", 300)

ZONE_MIN_FILL = _cfg("ZONE_MIN_FILL", 0.30)
ZONE_MIN_FILL_BLACK = _cfg("ZONE_MIN_FILL_BLACK", 0.05)
ZONE_MIN_HITS = _cfg("ZONE_MIN_HITS", 1)
ZONE_HOLD_MS = _cfg("ZONE_HOLD_MS", 0)
ZONE_SMOOTH = _cfg("ZONE_SMOOTH", 0.9)
ZONE_MAX_JUMP_PX = _cfg("ZONE_MAX_JUMP_PX", 0)
# =================================================================


def blob_ok(blob, min_pixels, width, height, min_fill=None, max_pixels=None):
    """空间滤波:面积、最小尺寸、填充率、超大框。"""
    if min_fill is None:
        min_fill = ZONE_MIN_FILL
    area = blob.pixels()
    if area < min_pixels:
        return False
    if max_pixels is not None and area > max_pixels:
        return False
    if blob.w() < 6 or blob.h() < 6:
        return False
    fill = area / float(max(1, blob.w() * blob.h()))
    if fill < min_fill:
        return False
    if blob.w() * blob.h() > 0.9 * width * height:
        return False
    return True


def collect_blobs(frame, lab, min_pixels, width, height, min_fill=None, merge=True,
                  max_pixels=None):
    """按阈值找块并做空间滤波。merge=False 时不合并相邻块(拆左右红块用)。"""
    blobs = frame.find_blobs([lab], roi=[0, 0, width, height],
                             pixels_threshold=min_pixels, merge=merge)
    return [b for b in blobs
            if blob_ok(b, min_pixels, width, height, min_fill, max_pixels)]


def near_red(blob, red, margin):
    """黑块中心是否落在红块外接框外扩 margin 内。"""
    if red is None:
        return False
    mx = red.w() * margin
    my = red.h() * margin
    cx = blob.x() + blob.w() / 2.0
    cy = blob.y() + blob.h() / 2.0
    return (red.x() - mx <= cx <= red.x() + red.w() + mx
            and red.y() - my <= cy <= red.y() + red.h() + my)


def field_on_both_sides(frame, blob, field_lab, width, height):
    """黑块左右两侧是否都有当前场地色。

    只认中间的分界条带: 黑块左右边缘外 BLACK_SIDE_SEARCH_PX 内必须找得
    到场地色; 紫色边框、贴边的黑色小块通常只有一侧有场地色, 会被丢弃。
    """
    if not BLACK_REQUIRE_BOTH_SIDES:
        return True
    l_min, l_max, a_min, a_max, b_min, b_max = field_lab
    x0 = int(blob.x())
    y0 = int(blob.y())
    x1 = int(blob.x() + blob.w())
    y1 = int(blob.y() + blob.h())
    matched_rows = 0
    for frac in (0.25, 0.5, 0.75):
        py = int(round(y0 + (y1 - y0) * frac))
        if py < 0 or py >= height:
            continue
        left = False
        right = False
        for dx in range(1, max(1, int(BLACK_SIDE_SEARCH_PX)) + 1):
            px = x0 - dx
            if px < 0:
                break
            rgb = frame.get_pixel(px, py, True)
            ll, aa, bb = rgb_to_lab(rgb[0], rgb[1], rgb[2])
            if (l_min <= ll <= l_max and a_min <= aa <= a_max
                    and b_min <= bb <= b_max):
                left = True
                break
        for dx in range(1, max(1, int(BLACK_SIDE_SEARCH_PX)) + 1):
            px = x1 + dx
            if px >= width:
                break
            rgb = frame.get_pixel(px, py, True)
            ll, aa, bb = rgb_to_lab(rgb[0], rgb[1], rgb[2])
            if (l_min <= ll <= l_max and a_min <= aa <= a_max
                    and b_min <= bb <= b_max):
                right = True
                break
        if left and right:
            matched_rows += 1
    return matched_rows >= max(1, int(BLACK_SIDE_MIN_ROWS))


def _run_has_field_both_sides(frame, py, run_start, run_end, field_lab, width):
    l_min, l_max, a_min, a_max, b_min, b_max = field_lab
    left = False
    right = False
    for dx in range(1, max(1, int(BLACK_SIDE_SEARCH_PX)) + 1):
        px = run_start - dx
        if px < 0:
            break
        rgb = frame.get_pixel(px, py, True)
        ll, aa, bb = rgb_to_lab(rgb[0], rgb[1], rgb[2])
        if (l_min <= ll <= l_max and a_min <= aa <= a_max
                and b_min <= bb <= b_max):
            left = True
            break
    for dx in range(1, max(1, int(BLACK_SIDE_SEARCH_PX)) + 1):
        px = run_end + dx
        if px >= width:
            break
        rgb = frame.get_pixel(px, py, True)
        ll, aa, bb = rgb_to_lab(rgb[0], rgb[1], rgb[2])
        if (l_min <= ll <= l_max and a_min <= aa <= a_max
                and b_min <= bb <= b_max):
            right = True
            break
    return left and right


class _CandidateBox:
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


def _scan_middle_strip(frame, blob, field_lab, width, height):
    """从可能和大片紫色边框粘连的黑块中按行拆分出中间黑条。"""
    bl_min, bl_max, ba_min, ba_max, bb_min, bb_max = BLACK_LAB
    x0 = max(0, int(blob.x()))
    y0 = max(0, int(blob.y()))
    x1 = min(width - 1, int(blob.x() + blob.w()))
    y1 = min(height - 1, int(blob.y() + blob.h()))
    accepted = []
    for frac in (0.1, 0.25, 0.4, 0.5, 0.6, 0.75, 0.9):
        py = int(round(y0 + (y1 - y0) * frac))
        if py < 0 or py >= height:
            continue
        run_start = None
        for px in range(x0, x1 + 2):
            is_black = False
            if px <= x1:
                rgb = frame.get_pixel(px, py, True)
                ll, aa, bb = rgb_to_lab(rgb[0], rgb[1], rgb[2])
                is_black = (bl_min <= ll <= bl_max and ba_min <= aa <= ba_max
                            and bb_min <= bb <= bb_max)
            if is_black:
                if run_start is None:
                    run_start = px
            elif run_start is not None:
                if _run_has_field_both_sides(frame, py, run_start, px - 1,
                                             field_lab, width):
                    accepted.append((run_start, px - 1, py))
                run_start = None
    if not accepted:
        return None
    min_x = min(item[0] for item in accepted)
    max_x = max(item[1] for item in accepted)
    min_y = min(item[2] for item in accepted)
    max_y = max(item[2] for item in accepted)
    return _CandidateBox(min_x, min_y, max_x - min_x + 1, max_y - min_y + 1)


class BlackFilter:
    """时间滤波:连续命中确认 + 短暂丢失保持 + 位置平滑 + 跳变重置。"""

    def __init__(self):
        self.x = self.y = self.w = self.h = 0.0
        self.hit = 0
        self.last_t = 0.0

    def reset(self):
        self.hit = 0

    def has(self):
        return self.hit > 0

    def update(self, blob, now):
        """blob 为 None 表示本帧没找到;返回 (x, y, w, h) 或 None。"""
        if blob is None:
            if self.hit > 0 and (now - self.last_t) * 1000.0 <= ZONE_HOLD_MS:
                return (int(self.x), int(self.y), int(self.w), int(self.h))
            self.reset()
            return None

        bx, by, bw, bh = blob.x(), blob.y(), blob.w(), blob.h()
        if self.hit > 0:
            cx, cy = bx + bw / 2.0, by + bh / 2.0
            px, py = self.x + self.w / 2.0, self.y + self.h / 2.0
            if (ZONE_MAX_JUMP_PX > 0
                    and abs(cx - px) + abs(cy - py) > ZONE_MAX_JUMP_PX):
                self.reset()  # 跳变:当成新目标重新计数

        if self.hit == 0:
            self.x, self.y = float(bx), float(by)
            self.w, self.h = float(bw), float(bh)
            self.hit = 1
            self.last_t = now
            if ZONE_MIN_HITS <= 1:
                return (int(bx), int(by), int(bw), int(bh))  # 首帧直接输出
            return None  # 第 1 帧只记账,不输出

        self.hit += 1
        self.last_t = now
        a = ZONE_SMOOTH
        self.x += (bx - self.x) * a
        self.y += (by - self.y) * a
        self.w += (bw - self.w) * a
        self.h += (bh - self.h) * a
        if self.hit < ZONE_MIN_HITS:
            return None
        return (int(self.x), int(self.y), int(self.w), int(self.h))


class ZoneFilter:
    """多颜色投放区时间滤波:在 BlackFilter 思路上增加类别跟踪。

    投放区未来可能有多种颜色(目前红色),每种颜色一个 class_id;
    candidates=[(class_id, x, y, w, h, pixels)],返回 (class_id, x, y, w, h) 或 None。
    规则:连续 ZONE_MIN_HITS 帧才输出、丢失 ZONE_HOLD_MS 内保持、EMA 平滑、
    类别变化或位置跳变超过 ZONE_MAX_JUMP_PX 则重新计数。
    """

    def __init__(self):
        self.cls = None
        self.x = self.y = self.w = self.h = 0.0
        self.hit = 0
        self.last_t = 0.0

    def reset(self):
        self.cls = None
        self.hit = 0

    def update(self, candidates, now):
        """candidates=[(class_id,x,y,w,h,pixels)];返回 (class_id,x,y,w,h) 或 None。"""
        best = max(candidates, key=lambda c: c[5]) if candidates else None
        if best is None:
            # 短暂丢失:保持上次结果一小段时间,避免目标闪烁
            if (self.cls is not None
                    and (now - self.last_t) * 1000.0 <= ZONE_HOLD_MS):
                return (self.cls, int(self.x), int(self.y), int(self.w), int(self.h))
            self.reset()
            return None

        cid, bx, by, bw, bh, _pixels = best
        if self.cls is not None:
            cx, cy = bx + bw / 2.0, by + bh / 2.0
            px, py = self.x + self.w / 2.0, self.y + self.h / 2.0
            # 类别变了或位置跳太远:当成新目标,重新计数
            if (cid != self.cls or (ZONE_MAX_JUMP_PX > 0
                    and abs(cx - px) + abs(cy - py) > ZONE_MAX_JUMP_PX)):
                self.reset()

        if self.cls is None:
            self.cls = cid
            self.x, self.y = float(bx), float(by)
            self.w, self.h = float(bw), float(bh)
            self.hit = 1
            self.last_t = now
            if ZONE_MIN_HITS <= 1:
                return (cid, int(bx), int(by), int(bw), int(bh))
            return None  # 第 1 帧只记账,不输出

        self.hit += 1
        self.last_t = now
        a = ZONE_SMOOTH  # 0=完全不跟随,1=完全跟随
        self.x += (bx - self.x) * a
        self.y += (by - self.y) * a
        self.w += (bw - self.w) * a
        self.h += (bh - self.h) * a
        if self.hit < ZONE_MIN_HITS:
            return None
        return (self.cls, int(self.x), int(self.y), int(self.w), int(self.h))


def detect_black(frame, width, height, black_filter, now=None,
                 field_lab=None, field_pixels_min=None):
    """找场地色块(用于门限)和黑色,画框并返回滤波后的黑块 (x,y,w,h) 或 None。

    field_lab 默认红色,模式 2 切到蓝色场地时由调用方传入 BLUE_LAB。
    """
    if now is None:
        now = time.monotonic()
    if field_lab is None:
        field_lab = RED_LAB
    if field_pixels_min is None:
        field_pixels_min = RED_PIXELS_MIN

    field_blobs = collect_blobs(frame, field_lab, field_pixels_min, width, height)
    field = max(field_blobs, key=lambda b: b.pixels()) if field_blobs else None

    black_blobs = collect_blobs(frame, BLACK_LAB, BLACK_PIXELS_MIN, width, height,
                                ZONE_MIN_FILL_BLACK, max_pixels=BLACK_PIXELS_MAX)
    near_red_blobs = []
    if field is None:
        # 没有场地色块就不认黑:只识别"场地色块内"的黑色
        black_blobs = []
    else:
        near_red_blobs = [
            b for b in black_blobs
            if near_red(b, field, BLACK_NEAR_RED_MARGIN)
        ]
        black_blobs = [
            b for b in near_red_blobs
            if field_on_both_sides(frame, b, field_lab, width, height)
        ]

    # ---- 画原始候选(调试用,默认关闭,只留最终绿框)----
    if SHOW_RAW_CANDIDATES:
        if field is not None:
            frame.draw_rect(field.x(), field.y(), field.w(), field.h(),
                            color=image.Color.from_rgb(255, 0, 0), thickness=2)
            frame.draw_string(field.x(), max(0, field.y() - 18),
                              "FIELD {}px".format(field.pixels()),
                              color=image.Color.from_rgb(255, 80, 80))
        for blob in black_blobs:
            frame.draw_rect(blob.x(), blob.y(), blob.w(), blob.h(),
                            color=image.Color.from_rgb(255, 255, 255), thickness=2)

    black = max(black_blobs, key=lambda b: b.pixels()) if black_blobs else None
    if black is None and near_red_blobs:
        # 紫色边框与黑线粘连时,直接框外可能没有两侧红色;按行拆中间条带。
        for blob in sorted(near_red_blobs, key=lambda b: b.pixels(), reverse=True):
            scanned = _scan_middle_strip(frame, blob, field_lab, width, height)
            if scanned is not None:
                black = scanned
                break
    tracked = black_filter.update(black, now)

    # ---- 画滤波后的目标 ----
    if tracked is not None:
        tx, ty, tw, th = tracked
        frame.draw_rect(tx, ty, tw, th,
                        color=image.Color.from_rgb(0, 255, 0), thickness=3)
        frame.draw_rect(int(tx + tw / 2) - 5, int(ty + th / 2) - 5, 10, 10,
                        color=image.Color.from_rgb(255, 255, 0), thickness=2)
    return tracked


# ---- 左下角二值化预览:只按 BLACK_LAB 判定,白=黑,黑=其他 ----
SHOW_RAW_CANDIDATES = 0  # 1=显示红色/白色原始候选框(调试用),0=画面只留最终绿框
PREVIEW_STRIDE = 16   # 采样间隔:640/16=40 列,480/16=30 行
PREVIEW_SCALE = 4     # 每个采样格画 4x4 像素:40x30 -> 160x120 小窗
PREVIEW_MARGIN = 6    # 离画面左下角的边距

_GAMMA_LUT = None


def _gamma_lut():
    """sRGB 反伽马查表,避免每像素重复做 pow。"""
    global _GAMMA_LUT
    if _GAMMA_LUT is None:
        table = []
        for value in range(256):
            c = value / 255.0
            table.append(((c + 0.055) / 1.055) ** 2.4 if c > 0.04045 else c / 12.92)
        _GAMMA_LUT = table
    return _GAMMA_LUT


def rgb_to_lab(r, g, b):
    """sRGB(0~255) -> CIELAB(L 0~100, a/b 约 ±128)。"""
    table = _gamma_lut()
    rl, gl, bl = table[r], table[g], table[b]
    x = (rl * 0.4124 + gl * 0.3576 + bl * 0.1805) / 0.95047
    y = rl * 0.2126 + gl * 0.7152 + bl * 0.0722
    z = (rl * 0.0193 + gl * 0.1192 + bl * 0.9505) / 1.08883

    def conv(t):
        return t ** (1.0 / 3.0) if t > 0.008856 else 7.787 * t + 16.0 / 116.0

    fx, fy, fz = conv(x), conv(y), conv(z)
    return 116.0 * fy - 16.0, 500.0 * (fx - fy), 200.0 * (fy - fz)


def compute_binary_mask(frame, width, height):
    """按 BLACK_LAB 降采样二值化,返回 (mask_rows, cols, rows)。

    必须在往画面上画任何东西之前调用,否则会把叠加的框也算进阈值判断。
    """
    l_min, l_max, a_min, a_max, b_min, b_max = BLACK_LAB
    cols = width // PREVIEW_STRIDE
    rows = height // PREVIEW_STRIDE
    mask_rows = []
    for row in range(rows):
        py = row * PREVIEW_STRIDE + PREVIEW_STRIDE // 2
        line = bytearray(cols)
        for col in range(cols):
            px = col * PREVIEW_STRIDE + PREVIEW_STRIDE // 2
            r, g, b = frame.get_pixel(px, py, True)
            lab_l, lab_a, lab_b = rgb_to_lab(r, g, b)
            if (l_min <= lab_l <= l_max and a_min <= lab_a <= a_max
                    and b_min <= lab_b <= b_max):
                line[col] = 1
        mask_rows.append(line)
    return mask_rows, cols, rows


def draw_binary_preview(frame, mask_rows, cols, rows):
    """在画面左下角画二值化小窗:白色=命中黑色阈值。"""
    white = image.Color.from_rgb(255, 255, 255)
    black = image.Color.from_rgb(0, 0, 0)
    win_w = cols * PREVIEW_SCALE
    win_h = rows * PREVIEW_SCALE
    x0 = PREVIEW_MARGIN
    y0 = frame.height() - win_h - PREVIEW_MARGIN

    frame.draw_rect(x0, y0, win_w, win_h, color=black, thickness=-1)  # 黑底
    frame.draw_string(x0, max(0, y0 - 16), "BLACK BIN", color=white,
                      scale=2, thickness=2)
    for row in range(rows):  # 每行把连续命中合并成一段再画
        line = mask_rows[row]
        col = 0
        while col < cols:
            if line[col]:
                start = col
                while col < cols and line[col]:
                    col += 1
                frame.draw_rect(x0 + start * PREVIEW_SCALE,
                                y0 + row * PREVIEW_SCALE,
                                (col - start) * PREVIEW_SCALE,
                                PREVIEW_SCALE,
                                color=white, thickness=-1)
            else:
                col += 1
    frame.draw_rect(x0, y0, win_w, win_h, color=white, thickness=1)  # 边框


def open_display(retries=3, delay=0.5):
    """打开显示。VO 被 launcher/上一个程序占用时会失败,最多重试 3 次。"""
    last = None
    for _ in range(retries):
        try:
            return display.Display()
        except Exception as error:
            last = error
            time.sleep(delay)
    print("显示初始化失败(VO 被占用): {}".format(last))
    print("处理办法:1) 重启设备;2) 关掉 MaixVision 里还在运行的其它程序;3) 等 2 秒再运行")
    raise SystemExit(1)


def main():
    """相机预览 + 黑色识别,每秒打印一次结果。"""
    cam = camera.Camera(CAM_W, CAM_H, image.Format.FMT_RGB888)
    screen = open_display()
    print("屏幕: {}x{}  画面: {}x{}".format(
        screen.width(), screen.height(), CAM_W, CAM_H))
    print("BLACK_LAB = {}".format(BLACK_LAB))
    print("BLACK_PIXELS_MIN = {}  MAX = {}  fill>={:.2f}  hits>={}  hold={}ms  smooth={}".format(
        BLACK_PIXELS_MIN, BLACK_PIXELS_MAX, ZONE_MIN_FILL, ZONE_MIN_HITS, ZONE_HOLD_MS, ZONE_SMOOTH))

    black_filter = BlackFilter()
    last_print = 0.0
    yellow = image.Color.from_rgb(255, 255, 0)
    black_c = image.Color.from_rgb(0, 0, 0)
    white = image.Color.from_rgb(255, 255, 255)

    while not app.need_exit():
        frame = cam.read()
        # 先在没有叠加任何东西的原始帧上算二值化掩码
        mask_data = compute_binary_mask(frame, CAM_W, CAM_H)
        tracked = detect_black(frame, CAM_W, CAM_H, black_filter)

        # 顶部信息条
        frame.draw_rect(0, 0, CAM_W, 46, color=black_c, thickness=-1)
        if tracked is not None:
            tx, ty, tw, th = tracked
            frame.draw_string(
                6, 6,
                "BLACK {}x{}  CENTER ({},{})".format(tw, th, tx + tw // 2, ty + th // 2),
                color=yellow, scale=2, thickness=2)
            frame.draw_string(
                6, 26,
                "LAB {}  AREA {}~{}px".format(BLACK_LAB, BLACK_PIXELS_MIN, BLACK_PIXELS_MAX),
                color=white, scale=2, thickness=2)
        else:
            frame.draw_string(6, 6, "NO BLACK", color=yellow, scale=2, thickness=2)
            frame.draw_string(
                6, 26,
                "LAB {}  AREA {}~{}px".format(BLACK_LAB, BLACK_PIXELS_MIN, BLACK_PIXELS_MAX),
                color=white, scale=2, thickness=2)

        # 左下角二值化预览(只按黑色阈值)
        draw_binary_preview(frame, *mask_data)

        screen.show(frame)

        now = time.monotonic()
        if now - last_print >= 1.0:
            last_print = now
            if tracked is None:
                print("NO BLACK")
            else:
                tx, ty, tw, th = tracked
                print("BLACK {}x{} center=({},{})".format(
                    tw, th, tx + tw // 2, ty + th // 2))


if __name__ == "__main__":
    main()
