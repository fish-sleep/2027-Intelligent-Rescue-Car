"""黑色分界线识别 demo(独立脚本,MaixVision 里直接打开本文件运行)。

用途:现场验证新版黑线候选。检测链路与主程序模式 2 一致:
    find_blobs(BLACK_LAB / BLACK_LAB_BLUE)
    -> 空间滤波:面积、最小尺寸、填充率、超大框
    -> 场地色成对选择 + 黑线支撑评分
    -> 黑线候选必须位于左右场地缺口内,且左右有场地色
    -> 全图候选 + 软 ROI 选择
    -> alpha-beta 位置/速度跟踪
    -> 黑线丢失时用场地中心兜底(橙色框提示)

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
BLACK_GAP_SCAN_MARGIN_PX = _cfg("BLACK_GAP_SCAN_MARGIN_PX", 40)
BLACK_SEARCH_MARGIN_PX = _cfg("BLACK_SEARCH_MARGIN_PX", 100)
BLACK_SUPPORT_MIN_HEIGHT_RATIO = _cfg("BLACK_SUPPORT_MIN_HEIGHT_RATIO", 0.30)
BLACK_SUPPORT_MAX_WIDTH_RATIO = _cfg("BLACK_SUPPORT_MAX_WIDTH_RATIO", 0.60)
BLACK_SUPPORT_WEIGHT = _cfg("BLACK_SUPPORT_WEIGHT", 0.50)
RED_LAB = _cfg("RED_LAB", (12, 65, 28, 75, 8, 45))
RED_PIXELS_MIN = _cfg("RED_PIXELS_MIN", 300)

ZONE_MIN_FILL = _cfg("ZONE_MIN_FILL", 0.30)
ZONE_MIN_FILL_BLACK = _cfg("ZONE_MIN_FILL_BLACK", 0.05)
# 模式 2 黑色中心跟踪(alpha-beta + 软 ROI 候选筛选)
BLACK_TRACK_ALPHA = _cfg("BLACK_TRACK_ALPHA", 0.75)
BLACK_TRACK_BETA = _cfg("BLACK_TRACK_BETA", 0.30)
BLACK_TRACK_GATE_BASE_PX = _cfg("BLACK_TRACK_GATE_BASE_PX", 90)
BLACK_TRACK_GATE_SPEED_GAIN = _cfg("BLACK_TRACK_GATE_SPEED_GAIN", 2.0)
BLACK_TRACK_MAX_DT_S = _cfg("BLACK_TRACK_MAX_DT_S", 0.2)
BLACK_TRACK_SIZE_ALPHA = _cfg("BLACK_TRACK_SIZE_ALPHA", 0.25)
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
                  max_pixels=None, roi=None):
    """按阈值找块并做空间滤波。merge=False 时不合并相邻块(拆左右红块用)。"""
    if roi is None:
        roi = [0, 0, width, height]
    blobs = frame.find_blobs([lab], roi=roi,
                             pixels_threshold=min_pixels, merge=merge)
    return [b for b in blobs
            if blob_ok(b, min_pixels, width, height, min_fill, max_pixels)]


def _union_field_box(left, right):
    if right is None:
        return left
    x0 = min(left.x(), right.x())
    y0 = min(left.y(), right.y())
    x1 = max(left.x() + left.w(), right.x() + right.w())
    y1 = max(left.y() + left.h(), right.y() + right.h())
    return _CandidateBox(x0, y0, x1 - x0 + 1, y1 - y0 + 1)


def _pair_black_support(left, right, black_blobs):
    """计算一对左右场地中间是否存在可信黑线,返回 0~1。"""
    if not black_blobs:
        return 0.0
    gap_left = left.x() + left.w()
    gap_right = right.x()
    gap_lo = min(gap_left, gap_right)
    gap_hi = max(gap_left, gap_right)
    margin = float(BLACK_GAP_SCAN_MARGIN_PX)
    field_y0 = min(left.y(), right.y())
    field_y1 = max(left.y() + left.h(), right.y() + right.h())
    field_h = max(1.0, float(field_y1 - field_y0))
    union_w = max(1.0, float(
        max(left.x() + left.w(), right.x() + right.w())
        - min(left.x(), right.x())))
    best = 0.0
    for blob in black_blobs:
        cx = blob.x() + blob.w() / 2.0
        if cx < gap_lo - margin or cx > gap_hi + margin:
            continue
        overlap_y = (min(blob.y() + blob.h(), field_y1)
                     - max(blob.y(), field_y0))
        overlap_ratio = max(0.0, overlap_y) / field_h
        if overlap_ratio < 0.2:
            continue
        height_ratio = blob.h() / field_h
        width_ratio = blob.w() / union_w
        if height_ratio < BLACK_SUPPORT_MIN_HEIGHT_RATIO:
            continue
        if width_ratio > BLACK_SUPPORT_MAX_WIDTH_RATIO:
            continue
        support = min(1.0, height_ratio) * max(0.0, 1.0 - width_ratio)
        if not (gap_lo <= cx <= gap_hi):
            support *= 0.5  # 只在缺口附近、不算严格夹在中间
        support *= min(1.0, overlap_ratio / 0.5)
        if support > best:
            best = support
    return best


def select_field_pair(field_blobs, black_blobs=None):
    """从当前场地色块中挑出左右两块场地,避免把同色物料当场地。

    先按同一高度、左右分开、合并宽度做几何筛选;若传入黑色候选,
    再用“中间有可信黑线”给这一对场地加支撑分,避免选到蓝色物料。
    没有黑线时仍然只用几何配对,并保留最大单块兜底。
    """
    if not field_blobs:
        return None, None
    if len(field_blobs) == 1:
        return field_blobs[0], None

    best = None
    best_score = -1.0
    for i in range(len(field_blobs)):
        for j in range(i + 1, len(field_blobs)):
            a, b = field_blobs[i], field_blobs[j]
            if a.cxf() > b.cxf():
                a, b = b, a
            overlap_y = (min(a.y() + a.h(), b.y() + b.h())
                         - max(a.y(), b.y()))
            if overlap_y < min(a.h(), b.h()) * 0.2:
                continue
            if b.x() < a.x() + a.w() * 0.3:
                continue
            union_width = (max(a.x() + a.w(), b.x() + b.w())
                           - min(a.x(), b.x()))
            support = _pair_black_support(a, b, black_blobs)
            score = union_width * (1.0 + BLACK_SUPPORT_WEIGHT * support)
            if score > best_score:
                best_score = score
                best = (a, b)
    if best is not None:
        return best
    return max(field_blobs, key=lambda b: b.pixels()), None


def field_sides_by_black(frame, width, height, field_lab, field_pixels_min,
                         black_x):
    """按黑色中心 x 把当前场地色块分成左右两个场地。"""
    field_blobs = collect_blobs(
        frame, field_lab, field_pixels_min, width, height, merge=False)
    left = right = None
    for blob in field_blobs:
        if blob.cxf() < float(black_x):
            if left is None or blob.pixels() > left.pixels():
                left = blob
        else:
            if right is None or blob.pixels() > right.pixels():
                right = blob
    return left, right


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

    def pixels(self):
        return max(1, int(self._w) * int(self._h))


def _scan_middle_strip(frame, blob, field_lab, width, height, black_lab=None,
                       field_pair=None):
    """从可能和大片紫色边框粘连的黑块中按行拆分出中间黑条。

    使用行 ROI 的 find_blobs(C 层)拿黑像素段,避免 Python 逐像素算 LAB;
    有左右场地对时只看两块场地之间的缺口,扫描区域窄很多。
    """
    if black_lab is None:
        black_lab = BLACK_LAB
    x0 = max(0, int(blob.x()))
    y0 = max(0, int(blob.y()))
    x1 = min(width - 1, int(blob.x() + blob.w()))
    y1 = min(height - 1, int(blob.y() + blob.h()))
    if field_pair is not None and field_pair[1] is not None:
        left, right = field_pair
        gap_left = left.x() + left.w()
        gap_right = right.x()
        margin = int(BLACK_GAP_SCAN_MARGIN_PX)
        if gap_left <= gap_right:
            search_x0 = max(x0, gap_left - margin)
            search_x1 = min(x1, gap_right + margin)
        else:
            gap_center = (gap_left + gap_right) / 2.0
            search_x0 = max(x0, int(gap_center - margin))
            search_x1 = min(x1, int(gap_center + margin))
        if search_x0 > search_x1:
            return None
        scan_x = (search_x0, search_x1)
    else:
        scan_x = (x0, x1)

    accepted = []
    for frac in (0.1, 0.25, 0.4, 0.5, 0.6, 0.75, 0.9):
        py = int(round(y0 + (y1 - y0) * frac))
        if py < 0 or py >= height:
            continue
        row_blobs = frame.find_blobs(
            [black_lab], roi=[scan_x[0], py, scan_x[1] - scan_x[0] + 1, 1],
            pixels_threshold=1, merge=False)
        for run in row_blobs:
            run_start = run.x()
            run_end = run.x() + run.w() - 1
            if field_pair is not None and field_pair[1] is not None:
                run_cx = (run_start + run_end) / 2.0
                if not (scan_x[0] <= run_cx <= scan_x[1]):
                    continue
            elif not _run_has_field_both_sides(
                    frame, py, run_start, run_end, field_lab, width):
                continue
            accepted.append((run_start, run_end, py))
    if not accepted:
        return None
    min_x = min(item[0] for item in accepted)
    max_x = max(item[1] for item in accepted)
    min_y = min(item[2] for item in accepted)
    max_y = max(item[2] for item in accepted)
    return _CandidateBox(min_x, min_y, max_x - min_x + 1, max_y - min_y + 1)


def field_center_box(frame, width, height, field_lab, field_pixels_min):
    """黑线没检出时,用当前场地色块的左右整体中心作为兜底。

    先找左右两块场地色,取它们外接范围的中心;只有一块场地时取该块中心。
    真实黑线优先,只有黑线完全没检出时才使用这个兜底。
    """
    field_blobs = collect_blobs(
        frame, field_lab, field_pixels_min, width, height, merge=False)
    if not field_blobs:
        return None

    left, right = select_field_pair(field_blobs)
    if left is None:
        return None
    if right is None:
        cx = left.x() + left.w() / 2.0
        cy = left.y() + left.h() / 2.0
    else:
        box = _union_field_box(left, right)
        cx = box.x() + box.w() / 2.0
        cy = box.y() + box.h() / 2.0
    cx = max(0, min(width - 1, int(round(cx))))
    cy = max(0, min(height - 1, int(round(cy))))
    return _CandidateBox(cx - 1, cy - 1, 2, 2)


def detect_black_candidates(frame, width, height, field_lab=None,
                            field_pixels_min=None, black_lab=None,
                            with_sides=False):
    """返回当前帧所有通过场地/黑线约束的黑色候选。

    候选只来自全图检测;紫色边框和黑线粘连且没有直接候选时,再按行拆出
    中间黑条作为候选。真实黑线是否选用由跟踪器结合预测位置决定。
    black_lab 可按场地颜色传入(红/蓝使用不同黑线阈值),默认用 BLACK_LAB。
    with_sides=True 时同时返回 (candidates, left_field, right_field)，
    仅供模式 2 画 11/12 框，不代表串口会发送 11/12。
    """
    if field_lab is None:
        field_lab = RED_LAB
    if field_pixels_min is None:
        field_pixels_min = RED_PIXELS_MIN
    if black_lab is None:
        black_lab = BLACK_LAB

    field_blobs = collect_blobs(
        frame, field_lab, field_pixels_min, width, height, merge=False)
    # 黑线支撑需要先拿到全图黑色候选,再把“中间有黑线”作为场地配对的加分项。
    black_blobs = collect_blobs(
        frame, black_lab, BLACK_PIXELS_MIN, width, height,
        ZONE_MIN_FILL_BLACK, max_pixels=BLACK_PIXELS_MAX)
    left, right = select_field_pair(field_blobs, black_blobs)
    if left is None:
        return ([], None, None) if with_sides else []
    field = _union_field_box(left, right)

    near_blobs = [
        b for b in black_blobs
        if near_red(b, field, BLACK_NEAR_RED_MARGIN)
    ]
    candidates = [
        b for b in near_blobs
        if field_on_both_sides(frame, b, field_lab, width, height)
    ]
    if candidates:
        return (candidates, left, right) if with_sides else candidates

    for blob in sorted(near_blobs, key=lambda b: b.pixels(), reverse=True):
        scanned = _scan_middle_strip(
            frame, blob, field_lab, width, height, black_lab=black_lab,
            field_pair=(left, right))
        if scanned is not None:
            result = [scanned]
            return (result, left, right) if with_sides else result
    return ([], left, right) if with_sides else []


def choose_black_candidate(candidates, predicted=None, movement_px=0.0):
    """优先从预测位置附近的软 ROI 中选候选;没有附近候选则回到全图候选。"""
    if not candidates:
        return None
    if predicted is None:
        return max(candidates, key=lambda b: b.pixels())

    gate = (BLACK_TRACK_GATE_BASE_PX
            + max(0.0, float(movement_px)) * BLACK_TRACK_GATE_SPEED_GAIN)
    near_candidates = []
    for blob in candidates:
        cx = blob.x() + blob.w() / 2.0
        cy = blob.y() + blob.h() / 2.0
        if abs(cx - predicted[0]) + abs(cy - predicted[1]) <= gate:
            near_candidates.append(blob)
    pool = near_candidates if near_candidates else candidates
    return max(pool, key=lambda b: b.pixels())


class AlphaBetaTracker:
    """位置/速度 alpha-beta 跟踪器;用于预测候选搜索中心和抑制抖动。"""

    def __init__(self):
        self.alpha = float(BLACK_TRACK_ALPHA)
        self.beta = float(BLACK_TRACK_BETA)
        self.max_dt = float(BLACK_TRACK_MAX_DT_S)
        self.size_alpha = float(BLACK_TRACK_SIZE_ALPHA)
        self.reset()

    def reset(self):
        self.initialized = False
        self.x = self.y = 0.0
        self.w = self.h = 0.0
        self.vx = self.vy = 0.0
        self.last_t = 0.0

    def predict(self, now):
        if not self.initialized:
            return None
        dt = max(0.0, now - self.last_t)
        if dt > self.max_dt:
            dt = self.max_dt
        return (self.x + self.vx * dt, self.y + self.vy * dt)

    def motion_px(self, now):
        """按当前帧间隔估计这段运动中该留多大的候选门限。"""
        if not self.initialized:
            return 0.0
        dt = min(max(0.0, now - self.last_t), self.max_dt)
        return (abs(self.vx) + abs(self.vy)) * dt

    def update(self, blob, now):
        if blob is None:
            return None  # 第 2 步先不用预测值输出;第 3 步再接管短时丢失

        mx = blob.x() + blob.w() / 2.0
        my = blob.y() + blob.h() / 2.0
        bw = float(blob.w())
        bh = float(blob.h())
        if not self.initialized:
            self.initialized = True
            self.x, self.y = mx, my
            self.w, self.h = bw, bh
            self.vx = self.vy = 0.0
            self.last_t = now
            return (int(round(mx - bw / 2.0)), int(round(my - bh / 2.0)),
                    int(bw), int(bh))

        dt = now - self.last_t
        if dt <= 0.0 or dt > self.max_dt:
            # 超时/异常帧间隔:不拿旧速度/旧尺寸外推,直接用当前测量重新开始
            self.x, self.y = mx, my
            self.w, self.h = bw, bh
            self.vx = self.vy = 0.0
            self.last_t = now
            return (int(round(mx - bw / 2.0)), int(round(my - bh / 2.0)),
                    int(bw), int(bh))

        pred_x = self.x + self.vx * dt
        pred_y = self.y + self.vy * dt
        residual_x = mx - pred_x
        residual_y = my - pred_y
        self.x = pred_x + self.alpha * residual_x
        self.y = pred_y + self.alpha * residual_y
        self.vx += self.beta * residual_x / dt
        self.vy += self.beta * residual_y / dt
        # 宽高单独做 EMA,避免候选从细黑线变成粘连大黑块时框突然涨缩。
        self.w += (bw - self.w) * self.size_alpha
        self.h += (bh - self.h) * self.size_alpha
        self.last_t = now
        return (int(round(self.x - self.w / 2.0)),
                int(round(self.y - self.h / 2.0)),
                max(1, int(round(self.w))), max(1, int(round(self.h))))








# ---- 左下角二值化预览:只按 BLACK_LAB 判定,白=黑,黑=其他 ----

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
    """独立运行:使用主程序同款新版候选和 alpha-beta 跟踪。"""
    cam = camera.Camera(CAM_W, CAM_H, image.Format.FMT_RGB888)
    screen = open_display()
    field_color = str(_cfg("DEFAULT_FIELD_COLOR", "blue")).lower()
    if field_color == "blue":
        field_lab = _cfg("BLUE_LAB", (30, 70, -20, 15, -60, -20))
        field_pixels_min = _cfg("BLUE_PIXELS_MIN", 300)
        black_lab = _cfg("BLACK_LAB_BLUE", BLACK_LAB)
    else:
        field_lab = RED_LAB
        field_pixels_min = RED_PIXELS_MIN
        black_lab = BLACK_LAB
    print("FIELD={} BLACK_LAB={}".format(field_color.upper(), black_lab))

    tracker = AlphaBetaTracker()
    last_print = 0.0
    yellow = image.Color.from_rgb(255, 255, 0)
    green = image.Color.from_rgb(0, 255, 0)
    orange = image.Color.from_rgb(255, 180, 0)

    while not app.need_exit():
        frame = cam.read()
        now = time.monotonic()
        candidates = detect_black_candidates(
            frame, CAM_W, CAM_H, field_lab=field_lab,
            field_pixels_min=field_pixels_min, black_lab=black_lab,
        )
        predicted = tracker.predict(now)
        movement_px = tracker.motion_px(now)
        chosen = choose_black_candidate(candidates, predicted, movement_px)
        tracked = tracker.update(chosen, now) if chosen is not None else None
        fallback = False
        if tracked is None:
            box = field_center_box(
                frame, CAM_W, CAM_H, field_lab, field_pixels_min)
            if box is not None:
                tracked = (box.x(), box.y(), box.w(), box.h())
                fallback = True

        if tracked is not None:
            tx, ty, tw, th = tracked
            color = orange if fallback else green
            frame.draw_rect(tx, ty, tw, th, color=color, thickness=3)
            frame.draw_rect(
                int(tx + tw / 2) - 5, int(ty + th / 2) - 5,
                10, 10, color=yellow, thickness=2)
            frame.draw_string(
                6, 6,
                "BLACK {}x{} CENTER ({},{})".format(
                    tw, th, tx + tw // 2, ty + th // 2),
                color=color, scale=2, thickness=2)
        else:
            frame.draw_string(6, 6, "NO BLACK", color=yellow, scale=2, thickness=2)

        screen.show(frame)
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
