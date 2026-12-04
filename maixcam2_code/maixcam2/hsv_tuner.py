"""HSV 阈值调试器(独立脚本,MaixVision 里直接打开本文件运行)。

为什么用它:
  MaixPy 的 find_blobs 只吃 LAB 六元组,但现场用 HSV 的色相/饱和度更好找紫色。
  这个工具让你用 6 个滑块调 HSV,实时看到命中区域,再把"画面里实际命中的
  那些像素"反算成 LAB 包围盒,直接粘回 config.PURPLE_LAB 就能用。

功能:
  - 相机实时预览(640x480)
  - 底部 6 个滑块,手指按住拖动:
        左列: Hmin / Smin / Vmin      右列: Hmax / Smax / Vmax
  - 白色块   = HSV 滑块判定的命中像素
  - 青色框   = 把反算出的 LAB 阈值丢给 find_blobs 后的真实结果(和程序里一致)
  - 终端每秒打印一次:
        HSV_JSON {"hmin":..,...}
        PURPLE_LAB = (Lmin, Lmax, Amin, Amax, Bmin, Bmax)
        hits=... bbox=... lab_blobs=...

起始值:由 START_LAB(现有紫色阈值)反算成 HSV,方便从当前阈值继续微调。
"""

import time

from maix import app, camera, display, image, touchscreen


# ============================ 可调参数 ============================
CAM_W, CAM_H = 640, 480       # 相机画面尺寸
SAMPLE_STRIDE = 10            # 掩码采样间隔:640/10=64 列,480/10=48 行
TOUCH_ROTATION = 0            # 触摸与画面同向(实测),如需旋转改 90/180/270

START_LAB = (35, 65, 10, 60, -75, -10)  # 当前使用的紫色 LAB 阈值,作为初始值
HUE_WINDOW = 22.0             # 由 LAB 中心反算 HSV 时,H 取中心 ±22°
SV_WINDOW = 25.0              # S、V 各取中心 ±25

LAB_PAD = 3                   # 反算 LAB 盒子时向外留的余量
MIN_HITS_FOR_LAB = 10         # 命中像素少于此值就不算 LAB 盒子(避免噪声)

SLIDER_H = 44                 # 单个滑块行高
SLIDER_TOP = CAM_H - 3 * SLIDER_H - 4  # 滑块区域顶部(3 行)
COL_W = CAM_W // 2            # 左右两列宽度
# =================================================================


def clamp(value, low, high):
    """把数值限制在 [low, high]。"""
    return max(low, min(high, value))


# ---------------------------------------------------------------- 颜色转换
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


def rgb_to_hsv(r, g, b):
    """sRGB(0~255) -> HSV,返回 (H 0~360, S 0~100, V 0~100)。"""
    rf, gf, bf = r / 255.0, g / 255.0, b / 255.0
    maximum = max(rf, gf, bf)
    minimum = min(rf, gf, bf)
    delta = maximum - minimum
    value = maximum
    saturation = 0.0 if maximum <= 0.0 else delta / maximum
    if delta <= 1e-9:
        hue = 0.0
    elif maximum == rf:
        hue = (60.0 * ((gf - bf) / delta) + 360.0) % 360.0
    elif maximum == gf:
        hue = 60.0 * ((bf - rf) / delta) + 120.0
    else:
        hue = 60.0 * ((rf - gf) / delta) + 240.0
    return hue, saturation * 100.0, value * 100.0


def hsv_to_rgb(h, s, v):
    """HSV(H 0~360, S 0~100, V 0~100) -> sRGB(0~255)。"""
    h = h % 360.0
    s = clamp(s, 0.0, 100.0) / 100.0
    v = clamp(v, 0.0, 100.0) / 100.0
    c = v * s
    x = c * (1.0 - abs((h / 60.0) % 2.0 - 1.0))
    m = v - c
    if h < 60.0:
        rf, gf, bf = c, x, 0.0
    elif h < 120.0:
        rf, gf, bf = x, c, 0.0
    elif h < 180.0:
        rf, gf, bf = 0.0, c, x
    elif h < 240.0:
        rf, gf, bf = 0.0, x, c
    elif h < 300.0:
        rf, gf, bf = x, 0.0, c
    else:
        rf, gf, bf = c, 0.0, x
    return (int(round((rf + m) * 255.0)),
            int(round((gf + m) * 255.0)),
            int(round((bf + m) * 255.0)))


def rgb_to_lab(r, g, b):
    """sRGB(0~255) -> CIELAB(L 0~100, a/b 约 ±128),与阈值编辑器口径一致。"""
    table = _gamma_lut()
    rl, gl, bl = table[r], table[g], table[b]
    x = (rl * 0.4124 + gl * 0.3576 + bl * 0.1805) / 0.95047
    y = rl * 0.2126 + gl * 0.7152 + bl * 0.0722
    z = (rl * 0.0193 + gl * 0.1192 + bl * 0.9505) / 1.08883

    def conv(t):
        return t ** (1.0 / 3.0) if t > 0.008856 else 7.787 * t + 16.0 / 116.0

    fx, fy, fz = conv(x), conv(y), conv(z)
    return 116.0 * fy - 16.0, 500.0 * (fx - fy), 200.0 * (fy - fz)


def lab_to_rgb(l, a, b):
    """CIELAB -> sRGB(0~255),用于把现有 LAB 阈值反算成 HSV 起始值。"""
    fy = (l + 16.0) / 116.0
    fx = fy + a / 500.0
    fz = fy - b / 200.0

    def inv(t):
        cube = t ** 3
        return cube if cube > 0.008856 else (t - 16.0 / 116.0) / 7.787

    x = inv(fx) * 0.95047
    y = inv(fy)
    z = inv(fz) * 1.08883
    rl = x * 3.2406 + y * -1.5372 + z * -0.4986
    gl = x * -0.9689 + y * 1.8758 + z * 0.0415
    bl = x * 0.0557 + y * -0.2040 + z * 1.0570

    def encode(c):
        c = clamp(c, 0.0, 1.0)
        return 12.92 * c if c <= 0.0031308 else 1.055 * (c ** (1.0 / 2.4)) - 0.055

    return (int(round(encode(rl) * 255.0)),
            int(round(encode(gl) * 255.0)),
            int(round(encode(bl) * 255.0)))


def hsv_in_range(hue, sat, val, hmin, hmax, smin, smax, vmin, vmax):
    """HSV 是否落在当前范围内;色相区间跨 0° 时按绕回处理。"""
    if hmin <= hmax:
        hue_ok = hmin <= hue <= hmax
    else:
        hue_ok = hue >= hmin or hue <= hmax
    return hue_ok and smin <= sat <= smax and vmin <= val <= vmax


# ---------------------------------------------------------------- 滑块
class Slider:
    """一条水平滑块:标签 + 数值 + 轨道 + 滑块头。"""

    def __init__(self, name, value_min, value_max, value, rect):
        self.name = name
        self.value_min = float(value_min)
        self.value_max = float(value_max)
        self.value = float(value)
        self.rect = rect  # (x, y, w, h)
        x, y, w, h = rect
        self.track_x0 = x + 132       # 轨道左端
        self.track_x1 = x + w - 10    # 轨道右端
        self.track_y = y + h // 2 + 4

    def contains(self, px, py):
        x, y, w, h = self.rect
        return x <= px < x + w and y <= py < y + h

    def set_from_x(self, px):
        """按触摸横坐标设置数值(超出轨道两端自动夹住)。"""
        ratio = (px - self.track_x0) / float(max(1, self.track_x1 - self.track_x0))
        ratio = clamp(ratio, 0.0, 1.0)
        self.value = self.value_min + ratio * (self.value_max - self.value_min)

    def knob_x(self):
        ratio = (self.value - self.value_min) / float(
            max(1e-6, self.value_max - self.value_min))
        return int(round(self.track_x0 + ratio * (self.track_x1 - self.track_x0)))

    def draw(self, frame, white, gray, blue, yellow):
        x, y, w, h = self.rect
        frame.draw_string(x + 4, y + 10, self.name, color=white, scale=2, thickness=2)
        frame.draw_string(x + 78, y + 10, "{:.0f}".format(self.value),
                          color=yellow, scale=2, thickness=2)
        frame.draw_line(self.track_x0, self.track_y, self.track_x1, self.track_y,
                        color=gray, thickness=4)
        knob = self.knob_x()
        frame.draw_line(self.track_x0, self.track_y, knob, self.track_y,
                        color=blue, thickness=4)
        frame.draw_rect(knob - 5, y + 8, 10, h - 16, color=white, thickness=-1)


def build_sliders():
    """按 START_LAB 反算初始 HSV,创建 6 个滑块。"""
    l0 = (START_LAB[0] + START_LAB[1]) / 2.0
    a0 = (START_LAB[2] + START_LAB[3]) / 2.0
    b0 = (START_LAB[4] + START_LAB[5]) / 2.0
    r, g, b = lab_to_rgb(l0, a0, b0)
    hue, sat, val = rgb_to_hsv(r, g, b)
    hmin = (hue - HUE_WINDOW) % 360.0
    hmax = (hue + HUE_WINDOW) % 360.0
    smin = clamp(sat - SV_WINDOW, 0.0, 100.0)
    smax = clamp(sat + SV_WINDOW, 0.0, 100.0)
    vmin = clamp(val - SV_WINDOW, 0.0, 100.0)
    vmax = clamp(val + SV_WINDOW, 0.0, 100.0)
    print("起始 LAB: {}".format(START_LAB))
    print("反算 HSV: H {:.0f} S {:.0f} V {:.0f}".format(hue, sat, val))

    # 左列 Hmin/Smin/Vmin,右列 Hmax/Smax/Vmax
    specs = [
        ("Hmin", 0, 359, hmin), ("Smin", 0, 100, smin), ("Vmin", 0, 100, vmin),
        ("Hmax", 0, 359, hmax), ("Smax", 0, 100, smax), ("Vmax", 0, 100, vmax),
    ]
    sliders = []
    for index, (name, low, high, value) in enumerate(specs):
        column = index // 3          # 0=左列, 1=右列
        row = index % 3
        rect = (column * COL_W + 6, SLIDER_TOP + row * SLIDER_H,
                COL_W - 12, SLIDER_H - 4)
        sliders.append(Slider(name, low, high, value, rect))
    return sliders


def screen_to_frame(tx, ty, sw, sh, fw, fh, rotation):
    """屏幕坐标 -> 画面坐标(支持 0/90/180/270 旋转)。"""
    u = tx / float(max(1, sw))
    v = ty / float(max(1, sh))
    if rotation == 90:
        fx, fy = v, 1.0 - u
    elif rotation == 180:
        fx, fy = 1.0 - u, 1.0 - v
    elif rotation == 270:
        fx, fy = 1.0 - v, u
    else:
        fx, fy = u, v
    return int(fx * fw), int(fy * fh)


def main():
    """主循环:采图 -> HSV 判定 -> 反算 LAB -> find_blobs 验证 -> 上屏。"""
    cam = camera.Camera(CAM_W, CAM_H, image.Format.FMT_RGB888)
    screen = display.Display()
    touch = touchscreen.TouchScreen()
    sw, sh = screen.width(), screen.height()
    print("屏幕: {}x{}  画面: {}x{}".format(sw, sh, CAM_W, CAM_H))

    sliders = build_sliders()
    active = None      # 当前被拖动滑块的索引
    last_print = 0.0

    white = image.Color.from_rgb(255, 255, 255)
    gray = image.Color.from_rgb(120, 120, 120)
    black = image.Color.from_rgb(0, 0, 0)
    blue = image.Color.from_rgb(0, 160, 255)
    yellow = image.Color.from_rgb(255, 255, 0)
    green = image.Color.from_rgb(0, 255, 0)
    magenta = image.Color.from_rgb(255, 0, 255)
    cyan = image.Color.from_rgb(0, 255, 255)

    cols = CAM_W // SAMPLE_STRIDE
    rows = CAM_H // SAMPLE_STRIDE

    while not app.need_exit():
        frame = cam.read()

        # ---- 触摸:按下时选中滑块,按住拖动持续更新数值 ----
        if touch.available():
            event = touch.read()
            if len(event) >= 3:
                tx, ty = screen_to_frame(event[0], event[1], sw, sh,
                                         CAM_W, CAM_H, TOUCH_ROTATION)
                if event[2]:
                    if active is None:
                        active = next(
                            (i for i, s in enumerate(sliders) if s.contains(tx, ty)),
                            None)
                    if active is not None:
                        sliders[active].set_from_x(tx)
                else:
                    active = None

        hmin = sliders[0].value
        hmax = sliders[3].value
        smin = sliders[1].value
        smax = sliders[4].value
        vmin = sliders[2].value
        vmax = sliders[5].value

        # ---- 第一遍:采样判定,同时统计命中像素的 LAB 范围 ----
        mask_rows = []
        hits = 0
        l_min, l_max = 999.0, -999.0
        a_min, a_max = 999.0, -999.0
        b_min, b_max = 999.0, -999.0
        for row in range(rows):
            py = row * SAMPLE_STRIDE + SAMPLE_STRIDE // 2
            line = bytearray(cols)
            for col in range(cols):
                px = col * SAMPLE_STRIDE + SAMPLE_STRIDE // 2
                r, g, b = frame.get_pixel(px, py, True)
                hue, sat, val = rgb_to_hsv(r, g, b)
                if hsv_in_range(hue, sat, val, hmin, hmax, smin, smax, vmin, vmax):
                    line[col] = 1
                    hits += 1
                    # 只对命中的点算 LAB,开销很小
                    lab_l, lab_a, lab_b = rgb_to_lab(r, g, b)
                    l_min, l_max = min(l_min, lab_l), max(l_max, lab_l)
                    a_min, a_max = min(a_min, lab_a), max(a_max, lab_a)
                    b_min, b_max = min(b_min, lab_b), max(b_max, lab_b)
            mask_rows.append(line)

        # ---- 用实际命中的颜色反算 LAB 包围盒(比 HSV 立方体采样紧得多)----
        lab_box = None
        if hits >= MIN_HITS_FOR_LAB:
            lab_box = (
                int(round(clamp(l_min - LAB_PAD, 0, 100))),
                int(round(clamp(l_max + LAB_PAD, 0, 100))),
                int(round(clamp(a_min - LAB_PAD, -128, 127))),
                int(round(clamp(a_max + LAB_PAD, -128, 127))),
                int(round(clamp(b_min - LAB_PAD, -128, 127))),
                int(round(clamp(b_max + LAB_PAD, -128, 127))),
            )

        # ---- 用这个 LAB 盒子跑一次 find_blobs(画面此时还没被涂改)----
        lab_blobs = []
        if lab_box is not None:
            lab_blobs = frame.find_blobs([lab_box], roi=[0, 0, CAM_W, CAM_H],
                                         pixels_threshold=300, merge=True)

        # ---- 第二遍:画白色掩码、命中外接框和青色 LAB 框 ----
        bx0, by0, bx1, by1 = CAM_W, CAM_H, -1, -1
        for row in range(rows):
            line = mask_rows[row]
            base_y = row * SAMPLE_STRIDE
            col = 0
            while col < cols:
                if line[col]:
                    start = col
                    while col < cols and line[col]:
                        col += 1
                    frame.draw_rect(start * SAMPLE_STRIDE, base_y,
                                    (col - start) * SAMPLE_STRIDE, SAMPLE_STRIDE,
                                    color=white, thickness=-1)
                    bx0 = min(bx0, start * SAMPLE_STRIDE)
                    by0 = min(by0, base_y)
                    bx1 = max(bx1, col * SAMPLE_STRIDE)
                    by1 = max(by1, base_y + SAMPLE_STRIDE)
                else:
                    col += 1
        if hits > 0:
            frame.draw_rect(bx0, by0, bx1 - bx0, by1 - by0,
                            color=magenta, thickness=2)
        for blob in lab_blobs:
            frame.draw_rect(blob.x(), blob.y(), blob.w(), blob.h(),
                            color=cyan, thickness=2)

        # ---- 顶部信息条 ----
        frame.draw_rect(0, 0, CAM_W, 92, color=black, thickness=-1)
        frame.draw_string(6, 4,
                          "HSV  H {:.0f}-{:.0f}   S {:.0f}-{:.0f}   V {:.0f}-{:.0f}".format(
                              hmin, hmax, smin, smax, vmin, vmax),
                          color=yellow, scale=2, thickness=2)
        if lab_box:
            frame.draw_string(6, 26,
                              "LAB  L {}-{}  a {}-{}  b {}-{}".format(*lab_box),
                              color=green, scale=2, thickness=2)
        else:
            frame.draw_string(6, 26, "LAB  -- (put target in view)",
                              color=green, scale=2, thickness=2)
        frame.draw_string(6, 48,
                          "HITS {}  BBOX {}  LAB_BLOBS {}".format(
                              hits,
                              "x{} y{} w{} h{}".format(bx0, by0, bx1 - bx0, by1 - by0)
                              if hits else "--",
                              len(lab_blobs)),
                          color=white, scale=2, thickness=2)
        frame.draw_string(6, 70, "WHITE=HSV  CYAN=LAB  (LAB PRINTED 1/S)",
                          color=gray, scale=2, thickness=2)

        # ---- 底部滑块区 ----
        frame.draw_rect(0, SLIDER_TOP - 4, CAM_W, CAM_H - SLIDER_TOP + 4,
                        color=black, thickness=-1)
        for slider in sliders:
            slider.draw(frame, white, gray, blue, yellow)
        if active is not None:
            sx, sy, swi, shi = sliders[active].rect
            frame.draw_rect(sx - 2, sy - 2, swi + 4, shi + 4,
                            color=blue, thickness=1)

        screen.show(frame)

        # ---- 终端每秒打印一次,方便直接复制 ----
        now = time.monotonic()
        if now - last_print >= 1.0:
            last_print = now
            print('HSV_JSON {{"hmin": {:.0f}, "hmax": {:.0f}, "smin": {:.0f}, '
                  '"smax": {:.0f}, "vmin": {:.0f}, "vmax": {:.0f}}}'.format(
                      hmin, hmax, smin, smax, vmin, vmax))
            if lab_box:
                print("PURPLE_LAB = ({}, {}, {}, {}, {}, {})".format(*lab_box))
            else:
                print("PURPLE_LAB = none (hits too few)")
            print("hits={} bbox={} lab_blobs={}".format(
                hits,
                "({},{},{},{})".format(bx0, by0, bx1 - bx0, by1 - by0)
                if hits else "--",
                len(lab_blobs)))


if __name__ == "__main__":
    main()
