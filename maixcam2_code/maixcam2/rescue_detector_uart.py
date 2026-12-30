"""MaixCAM2 主程序：模式切换、串口调度和主循环。"""

import time

from maix import app, camera, display, err, image, pinmap, uart

try:
    from . import config, black, down
    from .distance import DistanceEstimator
    from .protocol import (CommandParser, CLASS_TYPES, encode_frame,
                           encode_zone_frame)
    from .yolo_detector import Detection, RawYOLO11Detector, validate_detector
    from .vision_filters import FieldMemoryFilter, TargetLockFilter
    from .target_mode import detect_targets
    from .zone_mode import detect_zone
    from .field_utils import (_field_thresholds, _field_black_lab,
                              _field_mat_rects, _target_is_in_field,
                              _target_field_flags)
except ImportError:
    import config
    import black
    import down
    from distance import DistanceEstimator
    from protocol import (CommandParser, CLASS_TYPES, encode_frame,
                          encode_zone_frame)
    from yolo_detector import Detection, RawYOLO11Detector, validate_detector
    from vision_filters import FieldMemoryFilter, TargetLockFilter
    from target_mode import detect_targets
    from zone_mode import detect_zone
    from field_utils import (_field_thresholds, _field_black_lab,
                             _field_mat_rects, _target_is_in_field,
                             _target_field_flags)

MODE_TARGET = 1

MODE_ZONE = 2

MODE_INSPECT = 3

START_IN_ZONE_MODE = 0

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

def draw_mode_indicator(frame, mode, field_color="blue"):
    """在画面左上角绘制当前模式和场地颜色(1=目标, 2=投放区, 3=复检)。"""
    frame.draw_rect(0, 0, 48, 48, color=image.Color.from_rgb(0, 0, 0), thickness=-1)
    frame.draw_string(
        12,
        5,
        str(mode),
        color=image.Color.from_rgb(255, 255, 255),
        scale=2,
    )
    is_blue = str(field_color).lower() == "blue"
    field_name = "BLUE" if is_blue else "RED"
    field_rgb = (0, 160, 255) if is_blue else (255, 60, 60)
    frame.draw_rect(52, 0, 104, 48, color=image.Color.from_rgb(0, 0, 0), thickness=-1)
    frame.draw_string(
        62,
        10,
        field_name,
        color=image.Color.from_rgb(*field_rgb),
        scale=2,
    )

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
        # 调试用:开机直接进入模式 2(当前场地色块阈值),便于上板观察效果
        mode = MODE_ZONE
        print("BOOT IN MODE 2 FIELD/BLACK BLOB (threshold)")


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
    tracker = black.AlphaBetaTracker()  # 模式 2 黑色中心 alpha-beta 跟踪器
    target_lock_filter = TargetLockFilter()  # 模式 1 摄像头端目标锁
    field_memory_filter = FieldMemoryFilter()  # 模式 1 强证据短记忆
    second_round = False  # 第一轮绿色；经过一次场地后进入第二轮
    field_mode_seen = False
    target_lock_filter.enabled = False  # 第一次模式 1 不锁定
    field_color = str(getattr(config, "DEFAULT_FIELD_COLOR", "red")).lower()

    while not app.need_exit():
        # 解析串口收到的模式/场地颜色命令
        for command in command_parser.feed(serial.read()):
            if command == "WULIAO":
                mode = MODE_TARGET
                tracker.reset()
                if field_mode_seen:
                    second_round = True
                target_lock_filter.enabled = bool(
                    config.TARGET_LOCK_ENABLE and second_round
                )
                target_lock_filter.set_second_round(second_round)
                field_memory_filter.reset()
                print("MODE 1 TARGET")
            elif command == "CHANGDI":
                # 模式 2 走颜色阈值,不需要加载任何模型
                mode = MODE_ZONE
                tracker.reset()
                field_mode_seen = True
                target_lock_filter.reset()
                field_memory_filter.reset()
                print("MODE 2 BLACK CENTER")
            elif command == "FUJIAN":
                # 模式 3: 低头复检;只输出 down.py ROI 内的目标列表
                mode = MODE_INSPECT
                target_lock_filter.reset()
                field_memory_filter.reset()
                print("MODE 3 INSPECTION ROI")
            elif command in ("RED", "BLUE"):
                new_color = command.lower()
                if new_color != field_color:
                    field_color = new_color
                    tracker.reset()
                    field_memory_filter.reset()
                print("FIELD COLOR {}".format(field_color.upper()))

        frame = cam.read()
        # 按当前模式推理,生成要发送的 ASCII 帧
        if mode == MODE_TARGET:
            payload = detect_targets(target_detector, frame, target_distance_estimator,
                                     target_lock=target_lock_filter,
                                     field_memory_filter=field_memory_filter,
                                     field_color=field_color)
        elif mode == MODE_INSPECT:
            # 复检模式不启用目标锁/场地记忆/场地排除,只保留 ROI 内目标
            payload = detect_targets(
                target_detector, frame, target_distance_estimator,
                field_color=field_color,
                roi_filter=down.in_roi,
                inspection=True,
            )
            frame = down.draw_roi(frame)
        else:
            payload = detect_zone(
                frame,
                target_detector.input_width(),
                target_detector.input_height(),
                tracker,
                field_color=field_color,
            )
        draw_mode_indicator(frame, mode, field_color)  # 左上角叠加模式编号和场地颜色
        serial.write(payload.encode("ascii"))  # 每帧通过串口发送一次
        now = time.monotonic()
        if now - last_log_time >= 1.0:
            print(payload.strip())  # 限频打印,便于在控制台观察输出
            last_log_time = now
        screen.show(frame)


if __name__ == "__main__":
    main()
