"""场地阈值、场地框采样和目标场地判断。"""

try:
    from . import config, black
except ImportError:
    import config
    import black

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

def _field_black_lab(field_color):
    """按场地颜色选择黑线阈值;蓝场单独用 a 更紧的阈值排除暗紫边。"""
    if str(field_color).lower() == "blue":
        return config.BLACK_LAB_BLUE
    return config.BLACK_LAB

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
