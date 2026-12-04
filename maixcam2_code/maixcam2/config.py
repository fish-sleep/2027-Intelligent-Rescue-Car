"""MaixCAM2 救援检测应用的运行时配置。"""

import os


APP_DIR = os.path.dirname(os.path.abspath(__file__))  # 应用目录(部署到设备上的位置)
TARGET_MODEL_PATH = os.path.join(APP_DIR, "models", "target_yolo11.mud")  # 目标(物资/伤员/危险品)模型
DISTANCE_CALIBRATION_PATH = os.path.join(APP_DIR, "distance_calibration.json")  # 距离标定文件

CONFIDENCE_THRESHOLD = 0.65 # 检测置信度阈值,低于该值的候选框被丢弃
IOU_THRESHOLD = 0.65 # NMS 的 IoU 阈值,重叠超过该值的同类框被抑制
MAX_TARGETS = 40  # 单帧最多上报的目标数量

UART_DEVICE = "/dev/ttyS4"  # 串口设备节点(UART4)
UART_BAUD = 115200  # 串口波特率
UART_TX_PIN = "A21"  # 发送引脚,需复用为 UART4_TX
UART_RX_PIN = "A22"  # 接收引脚,需复用为 UART4_RX

# 目标模型期望的类别顺序,加载模型后会严格校验,防止标签错位导致类型编号错误。
EXPECTED_LABELS = (
    "ordinary_supply",
    "core_supply",
    "casualty",
    "hazard",
)

# 模式 2(投放区):不用模型,直接按 LAB 阈值找红色色块。
# 阈值取自 MaixPy 色块识别界面的红色档:L 0-80、A 40-80、B 10-80。
RED_LAB = (0, 80, 40, 80, 10, 80)  # 红色 LAB 阈值 (Lmin,Lmax,Amin,Amax,Bmin,Bmax)
RED_PIXELS_MIN = 300  # 红块至少这么多像素才算数,滤掉噪点
