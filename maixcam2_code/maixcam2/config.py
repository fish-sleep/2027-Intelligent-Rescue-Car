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
# 实测红垫 L 39~47、a 55~68、b 27~42;b 上限 58 用于把橙色物料(b 64~79)排除。
RED_LAB = (20, 75, 50, 80, 20, 58)  # 红色 LAB 阈值 (Lmin,Lmax,Amin,Amax,Bmin,Bmax)
RED_PIXELS_MIN = 300  # 红块至少这么多像素才算数,滤掉噪点

# 模式 2 的黑色分界线(只作左右分界标记,不再上报 t=2)。
# 当前现场实测(640x480):黑带 L 11~27、a 中位≈3、b 中位≈3。
# 紫色(左上紫条 / 红垫紫边)的 a≈30~45,即使暗到 L<30 也不算黑,所以 a 上限收到 20;
# 左上紫条 b≈0~4,不能靠 b 下限区分,故用 a 上限。L 上限 30 / b -5~40 排除红垫、白地、背景。
BLACK_LAB = (0, 30, 0, 20, -5, 40)  # 黑色 LAB 阈值
BLACK_PIXELS_MIN = 120  # 候选阈值:当前场景黑带约 3000px,远处细线约 150px
BLACK_NEAR_RED_MARGIN = 0.15  # 黑块中心必须落在红块外接框外扩 15% 内(黑线在红垫上)
# 注意:没有红块时不再认黑(不做面积兜底),只识别"红框内"的黑色。
ZONE_PREFER_BLACK = 1  # 同帧红黑都有时:0=优先报红(t=1),1=优先报黑(t=2)

# 模式 2 的滤波参数(摄像头会移动,靠这些参数把输出稳住)
ZONE_MIN_FILL = 0.30   # 空间滤波:像素数/外接框面积,低于此值视为散点(红垫等成片色块)
ZONE_MIN_FILL_BLACK = 0.05  # 黑线细长/斜置,填充率天然很低(斜线约 0.07),单独放宽
ZONE_MIN_HITS = 2      # 时间滤波:连续命中多少帧才开始上报
ZONE_HOLD_MS = 300     # 短暂丢失(遮挡/闪帧)时保持上次结果的时间
ZONE_SMOOTH = 0.5      # 位置/尺寸平滑系数:0=不动,1=完全跟随(越小越稳、越滞后)
ZONE_MAX_JUMP_PX = 140  # 与上次中心距离超过此值视为跳变,重新计数

# 模式 1 场地排除:中心落在场地色块(红垫/黑线/左右红块,即 t=1/2/11/12 区域)
# 内的物料视为"已搬运进场的",不检测不上报,防止转圈时反复追踪场内物料。
EXCLUDE_TARGETS_IN_ZONE = 1   # 1=启用排除,0=恢复旧行为(场内物料也上报)
ZONE_EXCLUDE_MARGIN_PX = 20   # 色块外接框向外扩的像素余量(物料压在边缘也能盖住)
