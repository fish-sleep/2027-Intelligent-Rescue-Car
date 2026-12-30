"""MaixCAM2 救援检测器使用的 ASCII 串口协议。

一帧完整画面的编码格式为::

    (num,t1,x1,y1,d1,...,tn,xn,yn,dn)\r\n

``x``、``y`` 是目标中心点的像素坐标,``d`` 是该目标的测距距离(毫米);0 表示未知。
投放区帧使用两种格式:
``(t,x,y,line)`` 和左右合并的 ``(11,xL,yL,line,12,xR,yR,line)``;
``t``:场地色块=1、黑色边界=2、左侧场地=11、右侧场地=12,
``line`` 在当前场地模式下复用为黑色中线中心 x 像素(0 表示未知)。任一侧缺失时输出 ``(0)``。
场地颜色由串口 ``RED`` / ``BLUE`` 选择,大小写不敏感。
"""

from __future__ import annotations


# 模型训练时的类别顺序,索引与推理输出的 class_id 一一对应。
CLASS_NAMES = (
    "ordinary_supply",  # 普通物资
    "core_supply",  # 核心物资
    "casualty",  # 伤员
    "hazard",  # 危险品
)

# 模型类别顺序为绿、黑、橙、蓝;协议约定的类型编号为绿=1、橙=2、黑=3、蓝=4。
# 这里把模型类别索引映射为串口协议约定的目标类型编号。
CLASS_TYPES = (1, 3, 2, 4)
TYPE_TO_NAME = dict(zip(CLASS_TYPES, CLASS_NAMES))  # 类型编号 -> 类别名,供解码校验
ZONE_TYPES = (1, 2, 11, 12)  # 场地色块=1, 黑色边界=2, 左侧场地=11, 右侧场地=12
MODE_COMMANDS = (b"WULIAO", b"CHANGDI", b"FUJIAN")  # 上位机下发的模式切换命令
FIELD_COLOR_COMMANDS = (b"RED", b"BLUE")  # 抽签决定的场地颜色,大小写不敏感
COMMANDS = MODE_COMMANDS + FIELD_COLOR_COMMANDS  # 串口需要识别的全部命令
TARGET_FIELDS = 4  # 每个目标占 类型,x,y,测距 共四个字段


class CommandParser:
    """从被拆分或粘连的 UART 字节流中提取模式/场地颜色命令。"""

    def __init__(self) -> None:
        self._buffer = b""  # 未消费的字节缓存,用于处理命令被拆包的情况

    def feed(self, data: bytes) -> list[str]:
        """喂入新收到的串口字节,返回本次解析出的完整命令列表。"""
        if not data:
            return []
        self._buffer += bytes(data).upper()  # 统一转大写,忽略大小写差异
        commands = []
        while self._buffer:
            # 找出缓存中所有已完整出现的命令及其位置
            matches = [
                (self._buffer.find(command), command)
                for command in COMMANDS
                if self._buffer.find(command) >= 0
            ]
            if matches:
                # 按出现顺序消费最早的一条命令,并丢弃其前面的垃圾字节
                offset, command = min(matches, key=lambda item: item[0])
                self._buffer = self._buffer[offset + len(command) :]
                commands.append(command.decode("ascii"))
                continue

            # 没有完整命令:只保留可能是某命令前缀的尾部字节,其余丢弃
            keep = 0
            maximum = min(len(self._buffer), max(map(len, COMMANDS)) - 1)
            for length in range(1, maximum + 1):
                suffix = self._buffer[-length:]
                if any(command.startswith(suffix) for command in COMMANDS):
                    keep = length
            self._buffer = self._buffer[-keep:] if keep else b""
            break
        return commands


def _clamp(value: int, minimum: int, maximum: int) -> int:
    """把数值限制在 [minimum, maximum] 闭区间内。"""
    return max(minimum, min(value, maximum))


def build_frame(detections: list[dict], width: int, height: int) -> dict:
    """把检测器输出的字典列表规范化为确定性的串口记录。"""
    if width <= 0 or height <= 0:
        raise ValueError("width and height must be positive")

    objects = []
    for detection in detections:
        class_id = int(detection["class_id"])
        if not 0 <= class_id < len(CLASS_TYPES):
            continue  # 越界的类别索引直接忽略

        # 由左上角坐标 + 宽高计算中心点像素坐标,并裁剪到画面范围内
        box_x = float(detection["x"])
        box_y = float(detection["y"])
        box_width = max(1.0, float(detection["w"]))
        box_height = max(1.0, float(detection["h"]))
        center_x = _clamp(int(round(box_x + box_width / 2)), 0, width - 1)
        center_y = _clamp(int(round(box_y + box_height / 2)), 0, height - 1)
        # 测距由检测框高度反推,限制在 uint16 范围内,0 表示未知
        distance_mm = _clamp(
            int(round(float(detection.get("distance", 0)))), 0, 65535
        )
        objects.append(
            [CLASS_TYPES[class_id], center_x, center_y, distance_mm]
        )

    # 按 x、y、类型排序,保证同一画面的输出顺序稳定(从左到右),便于下位机解析。
    objects.sort(key=lambda item: (item[1], item[2], item[0]))
    return {"num": len(objects), "objects": objects}


def encode_frame(detections: list[dict], width: int, height: int) -> str:
    """按约定的 ASCII 格式编码当前画面。

    输出形如 "(2,1,100,200,850,4,50,60,0)\\r\\n":
    目标数量 + 每个目标的 类型,x,y,测距(mm)。
    """
    frame = build_frame(detections, width, height)
    fields = [frame["num"]]
    for item in frame["objects"]:
        fields.extend(item)
    return "(" + ",".join(str(value) for value in fields) + ")\r\n"


def decode_frame(line: str) -> dict:
    """解码并校验一帧数据,主要用于电脑端串口监视。"""
    text = line.strip()
    # 基本格式检查:必须由 "(...)" 包裹
    if len(text) < 3 or not text.startswith("(") or not text.endswith(")"):
        raise ValueError("frame must be enclosed in parentheses")
    try:
        fields = [int(value) for value in text[1:-1].split(",")]
    except ValueError as error:
        raise ValueError("frame contains a non-integer field") from error

    num = fields[0]
    if num < 0:
        raise ValueError("num must be non-negative")
    # 每个目标占 4 个字段(类型、x、y、测距),总字段数必须与 num 一致
    expected_length = 1 + TARGET_FIELDS * num
    if len(fields) != expected_length:
        raise ValueError(
            "frame length does not match num: expected {}, got {}".format(
                expected_length, len(fields)
            )
        )

    objects = []
    for index in range(num):
        offset = 1 + index * TARGET_FIELDS
        item = fields[offset : offset + TARGET_FIELDS]
        if item[0] not in TYPE_TO_NAME:
            raise ValueError("invalid target type: {}".format(item[0]))
        if any(value < 0 for value in item[1:4]):
            raise ValueError("position and distance must be non-negative")
        objects.append(item)
    return {"num": num, "objects": objects}


def build_zone_frame(detection: dict | None, width: int, height: int) -> dict | None:
    """用检测框中心点构建一条投放区记录。"""
    if width <= 0 or height <= 0:
        raise ValueError("width and height must be positive")
    if detection is None:
        return None  # 未检测到投放区
    class_id = int(detection["class_id"])
    if not 0 <= class_id < len(ZONE_TYPES):
        return None  # 越界的类别索引视为无结果
    # 中心点坐标同样由左上角 + 宽高换算并裁剪到画面内
    center_x = _clamp(
        int(round(float(detection["x"]) + max(1.0, float(detection["w"])) / 2)),
        0,
        width - 1,
    )
    center_y = _clamp(
        int(round(float(detection["y"]) + max(1.0, float(detection["h"])) / 2)),
        0,
        height - 1,
    )
    # 标定距离限制在 uint16 范围内,0 表示未知
    line_distance = _clamp(
        int(round(float(detection.get("line", 0)))), 0, 65535
    )
    return {
        "t": ZONE_TYPES[class_id],
        "x": center_x,
        "y": center_y,
        "line": line_distance,
    }


def encode_zone_frame(detection: dict | None, width: int, height: int) -> str:
    """把投放区编码为 ``(t,x,y,line)``,未检测到时输出 ``(0)``。"""
    zone = build_zone_frame(detection, width, height)
    if zone is None:
        return "(0)\r\n"  # 无投放区时的固定空帧
    return "({},{},{},{})\r\n".format(
        zone["t"], zone["x"], zone["y"], zone["line"]
    )


def encode_zone_sides(left: dict | None, right: dict | None,
                      width: int, height: int) -> str:
    """把左右两个投放区编码成 ``(tL,xL,yL,lineL,tR,xR,yR,lineR)``。

    任一侧缺失(或类别非法)时输出 ``(0)``,保证帧格式固定。
    """
    if left is None or right is None:
        return "(0)\r\n"
    left_zone = build_zone_frame(left, width, height)
    right_zone = build_zone_frame(right, width, height)
    if left_zone is None or right_zone is None:
        return "(0)\r\n"
    return "({},{},{},{},{},{},{},{})\r\n".format(
        left_zone["t"], left_zone["x"], left_zone["y"], left_zone["line"],
        right_zone["t"], right_zone["x"], right_zone["y"], right_zone["line"],
    )


def decode_zone_frame(line: str):
    """解码投放区输出,供电脑端串口监视使用。

    支持 ``(t,x,y,line)``(返回 dict)和
    ``(tL,xL,yL,lineL,tR,xR,yR,lineR)``(返回两个 dict 的列表);``(0)`` 返回 None。
    """
    text = line.strip()
    if text == "(0)":
        return None  # 空帧:画面中没有投放区
    if len(text) < 7 or not text.startswith("(") or not text.endswith(")"):
        raise ValueError("zone frame must be enclosed in parentheses")
    try:
        values = [int(value) for value in text[1:-1].split(",")]
    except ValueError as error:
        raise ValueError("zone frame contains a non-integer field") from error
    if len(values) not in (4, 8):
        raise ValueError("zone frame must contain 4 or 8 fields")
    zones = []
    for index in range(0, len(values), 4):
        zone_t, center_x, center_y, line_distance = values[index:index + 4]
        if zone_t not in ZONE_TYPES:
            raise ValueError("invalid zone t: {}".format(zone_t))
        if center_x < 0 or center_y < 0 or line_distance < 0:
            raise ValueError("zone position and line distance must be non-negative")
        zones.append({"t": zone_t, "x": center_x, "y": center_y, "line": line_distance})
    return zones[0] if len(zones) == 1 else zones
