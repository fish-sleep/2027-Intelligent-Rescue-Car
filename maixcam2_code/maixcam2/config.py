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

# 模式 2(投放区):不用模型,直接按 LAB 阈值找场地色块。
# 两帧现场实拍(red_live_0 / red_live_new):红垫 L 23.6~49.2、a 36~62.8、b 11.5~43.8;
# 同画面橙色物料 b 45.6~63.2。B 上限 45 排橙色,下限 8 保留暗红。
RED_LAB = (12, 65, 28, 75, 8, 50)  # 红色 LAB 阈值 (Lmin,Lmax,Amin,Amax,Bmin,Bmax)
RED_PIXELS_MIN = 300  # 红块至少这么多像素才算数,滤掉噪点

# 蓝色场地(抽签结果由 STM32 串口 RED/BLUE 选择;默认蓝色)。
# 现场实拍(blue_live_0):蓝垫 L 38.5~56.8、a -4.2~6.2、b -40.1~-24.0;
# 紫色边框 a 偏高;蓝色物料(参考图) L 15~48、b -31~-16。
# BLUE_LAB 用于模式 2 找场地;ZONE_MAT_BLUE_LAB 是强证据用的严格阈值。
DEFAULT_FIELD_COLOR = "red"  # red / blue; 收到 RED/BLUE 后切换
BLUE_LAB = (30, 70, -20, 15, -60, -20)
BLUE_PIXELS_MIN = 300

# 模式 2 的黑色分界线(只作左右分界标记,不再上报 t=2)。
# 当前现场实测(640x480):黑带 L 11~27、a 中位≈3、b 中位≈3。
# 紫色(左上紫条 / 场地紫边)的 a≈30~45,即使暗到 L<30 也不算黑,所以 a 上限收到 20;
# 左上紫条 b≈0~4,不能靠 b 下限区分,故用 a 上限。L 上限 30 / b -5~40 排除场地色块、白地、背景。
BLACK_LAB = (0, 30, 0, 20, -5, 40)  # 黑色 LAB 阈值(红场)
# 蓝场暗紫边会和黑线粘连, a 上限 20 时整块填充率约 0.037 会被空间滤波丢掉;
# 蓝场单独收到 15, 让黑线单独成形, 不影响红场阈值。
# 另外蓝场黑线在远近/反光下会偏蓝, b 会落到 -20 左右, 蓝场 b 下限必须放到 -20。
BLACK_LAB_BLUE = (0, 30, 0, 15, -20, 40)  # 蓝色场地的黑线 LAB 阈值
# 黑色分界线面积范围(640x480, blob.pixels()):
#   实测正常黑线约 1447~4444px(以前更近时约 3000px);物块小阴影约 70~190px。
#   极小值 120 会把阴影/小噪点放进来,所以下限收到 300px;上限 20000px 用来挡一大片阴影/背景/紫色。
#   注意:极远处细线可能只有约 150px,如果还要极远识别,需要把 MIN 调回 150 左右(但小阴影也会更容易通过)。
BLACK_PIXELS_MIN = 300
BLACK_PIXELS_MAX = 20000
BLACK_NEAR_RED_MARGIN = 0.15  # 黑块中心必须落在场地色块外接框外扩 15% 内(黑线在场地内)
# 中间黑条约束: 黑块左右两侧都必须有场地色像素, 避免紫色边框/边缘黑块被认成黑线。
BLACK_REQUIRE_BOTH_SIDES = 1
BLACK_SIDE_SEARCH_PX = 80   # 从黑块左右边缘向外找场地色的搜索距离(像素)
BLACK_SIDE_MIN_ROWS = 1     # 3 个采样高度中至少几个高度左右都有场地色
BLACK_GAP_SCAN_MARGIN_PX = 40  # 按行拆分时,在左右场地缺口两侧额外扫描的像素
BLACK_SEARCH_MARGIN_PX = 100  # 黑线全图搜索时,按场地整体外接框外扩的 ROI 边距
# 场地成对评分时,黑线必须位于左右场地之间,并具备线状高度/宽度
BLACK_SUPPORT_MIN_HEIGHT_RATIO = 0.30  # 黑线高度至少占场地合并高度的比例
BLACK_SUPPORT_MAX_WIDTH_RATIO = 0.60   # 黑线宽度最多占场地合并宽度的比例
BLACK_SUPPORT_WEIGHT = 0.50            # 黑线支撑对场地配对分数的加权
# 注意:没有场地色块时不再认黑(不做面积兜底),只识别"场地框内"的黑色。
ZONE_PREFER_BLACK = 1  # 同帧场地色/黑都有时:0=优先报场地色(t=1),1=优先报黑(t=2)

# 独立 black.py 的时间滤波参数(主程序模式 2 已改用 alpha-beta)
ZONE_MIN_FILL = 0.25   # 空间滤波:像素数/外接框面积,低于此值视为散点(右侧红场被遮挡时填充率约0.30)
ZONE_MIN_FILL_BLACK = 0.05  # 黑线细长/斜置,填充率天然很低(斜线约 0.07),单独放宽
ZONE_MIN_HITS = 1      # 时间滤波:连续命中多少帧才开始上报(1=首帧立即跟上)
ZONE_HOLD_MS = 0       # 丢失时保持上次结果的时间;高速运动用 0,避免输出旧坐标
ZONE_SMOOTH = 0.9      # 位置/尺寸平滑系数:0=不动,1=完全跟随(越小越稳、越滞后)
ZONE_MAX_JUMP_PX = 0   # 与上次中心距离超过此值视为跳变重新计数;0=不因跳变重置,快速甩动时可直接跟过去

# 模式 2 的 alpha-beta 跟踪和软 ROI 候选筛选
# 全图检测不变;ROI 只用于给候选排序,预测附近没有候选时会回退到全图候选。
BLACK_TRACK_ALPHA = 0.75  # 位置修正系数(越大越跟测量,越小越平滑)
BLACK_TRACK_BETA = 0.30   # 速度修正系数
BLACK_TRACK_GATE_BASE_PX = 90  # 软 ROI 基础半径(像素)
BLACK_TRACK_GATE_SPEED_GAIN = 2.0  # 按速度*时间额外扩大的半径系数
BLACK_TRACK_MAX_DT_S = 0.2  # 帧间隔超过该值时不信任旧速度,重新初始化
BLACK_TRACK_SIZE_ALPHA = 0.25  # 框宽高平滑系数(越大越跟当前测量,越小越稳)

# 模式 1 场地排除:先 YOLO 检出目标,再看目标框外一圈是否被当前场地色/黑色包围。
# 不再用整个场地的外接大框判断,避免与场地色接近的物料把自己排除。
EXCLUDE_TARGETS_IN_ZONE = 1   # 1=启用排除,0=恢复旧行为(场内物料也上报)
ZONE_RING_MARGIN_PX = 12      # 目标框外采样圈的间距(实际取该间距和它的 2 倍两圈)
ZONE_RING_MIN_FIELD = 0.25    # 环内当前场地色+黑像素占比 >= 此值 → 认为目标在场地内
ZONE_RING_MIN_SAMPLES = 8     # 环内有效采样点少于此值(贴边/被挡) → 不排除

# 场地排除补充: 用比场色阈值更严格的阈值只认场地, 再按场地外接框做中心排除。
# 红场用 RED 严格阈值避开橙色; 蓝场用 BLUE 严格阈值避开蓝色物料和紫色边框。
ZONE_MAT_EXCLUDE_ENABLE = 1
ZONE_MAT_RED_LAB = (15, 65, 30, 75, 10, 50)
ZONE_MAT_BLUE_LAB = (35, 70, -15, 15, -60, -30)  # 严格蓝垫阈值,避开蓝色物料/紫边
ZONE_MAT_MIN_PIXELS = 300
ZONE_MAT_EXCLUDE_MARGIN_PX = 20
ZONE_MAT_OVERLAP_MIN = 0.15       # 目标框与严格场地框重叠比例达到此值即排除
ZONE_STRICT_RING_MIN_FIELD = 0.10 # 目标框外环严格场地色占比达到此值即排除
# S 方案: 场外目标不延迟; 只有目标中心落入严格场地色框(强证据)时才开始短记忆,
# 环采样误判只挡当前帧, 不延长记忆。
FIELD_STRONG_MEMORY_ENABLE = 1
FIELD_STRONG_MEMORY_FRAMES = 5
FIELD_TRACK_GATE_PX = 80
FIELD_TRACK_MAX_AGE = 15

# 模式 1 摄像头端目标锁:同一目标中心在锁定区累计出现 TARGET_LOCK_HITS 帧后锁定,
# 锁定后只保留它这一个同类型目标,其他同类型不发;其他类型照常全部发送。
# 第一轮只允许绿色参与锁定;第二轮有橙色时橙色优先,没有橙色时绿/黑;蓝色永远不参与。
# 目标短暂丢失时继续发送锁定目标上一次的完整坐标,超过 TARGET_LOCK_LOST_FRAMES 帧后解锁。
# 第一次模式 1 不启用锁定; 进入过场地后的后续模式 1 才启用(主循环按 second_round 控制)。
TARGET_LOCK_ENABLE = 1
TARGET_LOCK_X_MIN = 260       # 锁定区(像素),覆盖 STM32 第一/第二轮中心窗口
TARGET_LOCK_X_MAX = 330
TARGET_LOCK_Y_MIN = 250
TARGET_LOCK_Y_MAX = 350
TARGET_LOCK_HITS = 4          # 同一目标在锁定区内累计出现多少帧后锁定
TARGET_LOCK_TRACK_GATE_PX = 80  # 帧间同一目标的最近邻匹配门限
TARGET_LOCK_TRACK_MAX_AGE = 12  # 目标消失多少帧后丢弃其候选轨迹
TARGET_LOCK_LOST_FRAMES = 10    # 锁定目标连续丢失多少帧后解锁(期间继续发上次坐标)
