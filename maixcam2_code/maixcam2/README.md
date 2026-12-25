# MaixCAM2 智能救援视觉模块

运行在 MaixCAM2（AX630C，NPU 3.2TOPS@INT8）上的视觉检测程序。
通过 UART4 与 STM32 下位机通信：**每帧图像输出一次 ASCII 检测结果**，下位机据此完成目标定位与场地任务。

## 工作模式

程序有两种模式，开机默认模式由 `rescue_detector_uart.py` 顶部的 `START_IN_ZONE_MODE` 开关决定（1=开机直进模式 2 调试，0=停在模式 1 等下位机指令）。

| 模式 | 名称 | 识别方式 | 输出协议 |
|---|---|---|---|
| 1 | 目标检测（物资/伤员/危险品） | YOLO11 模型（NPU 推理） | `(num,t,x,y,d,...)\r\n` |
| 2 | 场地投放区 | 当前场地色块（红/蓝）定黑线 + LAB 颜色阈值 + 双层滤波（不用模型），只发黑线中心 | `(2,x,y,0)\r\n` 或 `(0)` |

下位机可随时通过串口发送切换命令（无需帧头帧尾，支持粘包/拆包，大小写不敏感）：

- `CHANGDI` → 切到模式 2
- `WULIAO` → 切回模式 1
- `RED` / `BLUE` → 选择红色/蓝色场地阈值（开机默认红色）
- `RED` → 选择红色场地阈值
- 场地颜色命令只切换红/蓝阈值，不改变当前模式；`WULIAO`/`CHANGDI` 仍负责模式切换

## 模式调用与切换机制

### 每帧循环结构

```
┌─ 每帧 ──────────────────────────────────────┐
│ ① 收串口 → CommandParser 解析 → 可能切模式    │
│ ② frame = cam.read()                        │
│ ③ mode==1 → detect_targets()                │
│    mode==2 → detect_zone()                  │
│ ④ 左上角画模式编号+场地颜色 → serial.write(payload) │
│ ⑤ 屏幕显示                                   │
└─────────────────────────────────────────────┘
```

两个模式共用同一相机流、同一串口，靠 `mode` 变量二选一；命令监听每帧都执行，与当前处于哪个模式无关。
模式 2 只识别黑色分界线中心并发送这个坐标（`t=2`）；不再计算/发送左右两块场地的中心（`t=11/12`）。

### `START_IN_ZONE_MODE` 调试开关

- 只在**开机时执行一次**，仅决定 `mode` 的初始值，**不影响任何命令切换**：
  - `= 0`（正式比赛）：开机停在模式 1，完全由 STM32 指令驱动
  - `= 1`（上板调试）：开机直进模式 2 观察场地效果；之后 STM32 发 `WULIAO`/`CHANGDI` 依然正常切换
- 唯一差别是开机第一帧站在哪个模式。若比赛流程开局需要模式 1 且 STM32 不主动发 `WULIAO`，正式使用前务必改回 0

### STM32 侧发命令

往 TX 线（接 MaixCAM2 的 A22/RX）发原始 ASCII 即可，无协议包装要求：

```c
uart_send("RED");       // 抽签为红色场地（若为蓝色发 BLUE）
uart_send("CHANGDI");   // 切到场地模式
uart_send("WULIAO");    // 切回物资模式
```

没有 STM32 时，用电脑串口工具（115200，接 A21/A22）直接敲命令也能切。

### 屏幕实时状态判读

| 看到 | 含义 |
|---|---|
| 左上角黑底数字 `1`/`2` | 当前模式 |
| 左上角数字右边 `BLUE`/`RED` | 当前选择的场地颜色（默认 BLUE） |
| 模式 1：红框 + `T{类型} {置信度}% (x,y) D{mm}` | YOLO 检出的目标 |
| 模式 2：红细框 `FIELD Npx` | 当前场地色原始候选（还没过时间滤波） |
| 模式 2：绿粗框 + 黄心 | 已确认的黑色分界线，发送其中心 `(2,x,y,0)` |

### 典型比赛时序

```
开机(模式1) ──检测物资/伤员──> STM32 收到目标坐标去投放
       │
       ├─ STM32 发 CHANGDI → 模式2 → 相机用当前场地色确认黑线,发送黑线中心 (2,x,y,0)
       │       STM32 用 x 偏差做循迹纠偏,靠近黑边
       └─ 场地任务完 → STM32 发 WULIAO → 回模式1
```

## 串口协议（详见 `protocol.py`）

波特率 115200，设备节点 `/dev/ttyS4`（A21=TX，A22=RX，需先复用引脚功能）。

### 模式 1：目标帧

```
(num,t1,x1,y1,d1,...,tn,xn,yn,dn)\r\n
```

- `num`：本帧目标数（最多 `MAX_TARGETS=40` 个，按 x,y 排序保证稳定）
- `t`：目标类型编号：绿=1、橙=2、黑=3、蓝=4（模型类别顺序为绿黑橙蓝，由 `CLASS_TYPES` 映射）
- `x,y`：目标中心像素坐标（模型输入分辨率下）
- `d`：测距（毫米），由检测框高度反推（`distance.py` + `distance_calibration.json` 标定），0=未知
- 场地排除（`EXCLUDE_TARGETS_IN_ZONE=1`）：先 YOLO 检出目标，再在目标框外两圈固定采样点（外扩 `ZONE_RING_MARGIN_PX` 和 2 倍）看周围是否主要被当前场地色/黑色包围，占比达到阈值才跳过；采样时跳过所有目标框，避免物料把自己算进场地。另用更严格的场色阈值找场地外接框：红场用 `ZONE_MAT_RED_LAB`，蓝场用 `ZONE_MAT_BLUE_LAB`，目标中心落入框内、目标框与场地框重叠达到 `ZONE_MAT_OVERLAP_MIN`，或目标框外环严格场色占比达到 `ZONE_STRICT_RING_MIN_FIELD`，都会跳过；该阈值只用于模式 1 排除，不改模式 2 的 `RED_LAB`/`BLUE_LAB`
- 场地强证据短记忆（`FIELD_STRONG_MEMORY_ENABLE=1`）：场外目标不延迟、立即上报；只有目标中心严格落入当前场地色外接框（强证据）且场地框面积至少为目标框 2 倍时，才触发 `FIELD_STRONG_MEMORY_FRAMES` 帧短记忆，期间场地色漏检也继续排除；只有环采样命中或场地色扩边命中（弱证据）时只挡当前帧，不延长记忆
- 目标锁（`TARGET_LOCK_ENABLE=1`，在 MaixCAM 端）：**第一次模式 1 不锁定，进入过场地后的后续模式 1 才启用**；同一目标中心在锁定区累计出现 `TARGET_LOCK_HITS` 帧后锁定；锁定后**该目标所属类型只发送锁定目标，其他同类型目标不发**，但其他类型（黑/蓝/橙等）只要识别到就全部发送。第一轮只允许绿色参与锁定；第二轮有橙色时橙色优先，否则绿/黑；蓝色不参与锁定。目标短暂丢失时继续发送锁定目标上一次坐标，超过 `TARGET_LOCK_LOST_FRAMES` 帧后解锁。轮次通过 `WULIAO`/`CHANGDI` 命令序列推断；锁定目标被场地排除时立即清锁

### 模式 2：场地帧

```
(2,x,y,0)\r\n   ← 黑色分界线中心坐标
(0)\r\n         ← 黑线和场地都没有
```

- 使用与 `black_center.py` 相同的黑线中心逻辑：黑块必须在当前场地色块内，且黑条左右两侧都要有当前场地色
- 蓝色物料可能比单块蓝色场地还大，场地必须按“同一高度、左右分开”成对选择，不能只取面积最大的单块
- 黑线与紫色边框粘连成大黑块时，用场地左右缺口限制扫描范围，按行用 C 层 `find_blobs` 拆出中间黑条，避免 Python 逐像素算 LAB
- 黑线搜索先按场地整体外接框外扩 ROI 做全图筛选；真实黑线/场地色约束仍然生效
- 当前场地色（红/蓝）只作为黑线两侧的约束，不再计算/发送左右两侧场地色块中心（11/12）
- 真实黑线优先；黑线未检出但当前场地色块已识别时，用左右场地色块整体中心作为兜底，屏幕标橙色 `BLACK CENTER FALLBACK`，仍发送 `(2,x,y,0)`；连场地色块都没有才发 `(0)`；真实黑线一旦检出，绝不会被场地中心覆盖
- 每帧先在全图检测所有黑线候选，再用 alpha-beta 预测位置做软 ROI 筛选；预测附近没有候选时会回到全图候选，不做硬裁剪
- 输出坐标由 alpha-beta 跟踪器更新；首帧直接输出；帧间隔异常时不让旧速度外推
- `line` 当前固定 0

## 文件结构

```
maixcam2/
├── main.py                  # 程序入口(转调 rescue_detector_uart.main)
├── rescue_detector_uart.py  # 主程序:模型加载、双模式循环、串口收发
├── black.py                 # 色块识别模块:空间/时间滤波器 + 黑边完整流程(可独立运行调试)
├── black_center.py          # 独立黑条中心检测:只找红场里的黑色分界线并发 (2,x,y,0)
├── protocol.py              # ASCII 协议编解码 + 命令解析(WULIAO/CHANGDI/RED/BLUE)
├── config.py                # 全部可调参数(模型路径、串口、LAB 阈值、滤波参数)
├── distance.py              # 测距估计器 d = a/h + b
├── distance_calibration.json# 各类别测距标定系数
├── capture_dataset.py       # 数据集采集脚本:触摸抓拍 2560x1440 照片并上传训练服务器
├── hsv_tuner.py             # HSV 滑块阈值调试器(触摸屏),反算 LAB 阈值
├── app.yaml                 # MaixPy 应用打包清单
└── models/
    ├── target_yolo11.*      # 模式 1 目标检测模型(npu/vnpu 双版本 + mud)
    └── changdi_yolo11.*     # 旧场地 YOLO 模型(当前模式 2 已不使用,保留备援)
```

## 模式 2 检测流程

```
每帧(模式 2):
  black.collect_blobs()          先找当前场地色(红/蓝)块, 黑线必须在场地色块附近
  black.detect_black_candidates() 全图取所有黑线候选:
                                  find_blobs(BLACK_LAB / BLACK_LAB_BLUE) → 空间滤波
                                  → 黑块左右两侧必须有场地色
                                  → 紫边/黑线粘连时按行拆中间黑条
  AlphaBetaTracker.predict()     预测当前位置, 算软 ROI 半径
  choose_black_candidate()       预测附近有候选则优先选; 没有则回退全图候选
  AlphaBetaTracker.update()      alpha-beta 更新位置/速度 → 绿粗框
  黑线无候选 → 场地中心兜底; 场地也没有 → (0)
  输出: (2,x,y,0)
```

关键参数都在 `config.py`，改一处即全链路生效：

| 参数 | 当前值 | 说明 |
|---|---|---|
| `RED_LAB` | (12,65,28,75,8,45) | 红色场地 LAB 阈值（两帧实测；B 上限 45 排橙色） |
| `RED_PIXELS_MIN` | 300 | 红色场地色块最小像素数 |
| `BLUE_LAB` | (30,70,-20,15,-60,-20) | 蓝色场地 LAB 阈值（现场实测蓝垫 L38.5~56.8、b-40.1~-24） |
| `BLUE_PIXELS_MIN` | 300 | 蓝色场地色块最小像素数 |
| `DEFAULT_FIELD_COLOR` | "red" | 开机默认场地色，收到 RED/BLUE 后切换 |
| `BLACK_LAB` | (0,30,0,20,-5,40) | 红场黑色 LAB 阈值（实测黑带 L 11~27、a≈3、b≈3；a 上限 20 排除紫色 a≈30~45） |
| `BLACK_LAB_BLUE` | (0,30,0,15,-20,40) | 蓝场黑色 LAB 阈值；蓝场暗紫边与黑线粘连时用 a 上限 15，蓝场黑线偏蓝时 b 下限放到 -20 |
| `BLACK_PIXELS_MIN` | 300 | 黑线像素面积下限，滤掉小阴影/噪点；极远细线（约 150px）需另调低 |
| `BLACK_REQUIRE_BOTH_SIDES` | 1 | 黑条左右两侧都必须有场地色才认作中间黑线 |
| `BLACK_SIDE_SEARCH_PX` | 80 | 从黑块左右边缘向外找场地色的搜索距离 |
| `BLACK_SIDE_MIN_ROWS` | 1 | 3 个采样高度中至少几行左右都有场地色 |
| `BLACK_GAP_SCAN_MARGIN_PX` | 40 | 左右场地缺口两侧额外扫描的像素 |
| `BLACK_SEARCH_MARGIN_PX` | 100 | 黑线搜索 ROI 相对场地整体外接框的外扩边距 |
| `BLACK_PIXELS_MAX` | 20000 | 黑线像素面积上限，滤掉大片阴影/背景/紫色 |
| `ZONE_MIN_HITS` | 1 | `black_center`/独立 `black.py` 的连续帧确认；模式 2 主程序改用 alpha-beta |
| `ZONE_HOLD_MS` | 0 | `black_center`/独立 `black.py` 的丢失保持时间 |
| `ZONE_SMOOTH` | 0.9 | `black_center`/独立 `black.py` 的 EMA 平滑系数 |
| `ZONE_MAX_JUMP_PX` | 0 | `black_center`/独立 `black.py` 的跳变重置阈值 |
| `BLACK_TRACK_ALPHA` | 0.75 | alpha-beta 位置修正系数 |
| `BLACK_TRACK_BETA` | 0.30 | alpha-beta 速度修正系数 |
| `BLACK_TRACK_GATE_BASE_PX` | 90 | 预测位置软 ROI 的基础半径 |
| `BLACK_TRACK_GATE_SPEED_GAIN` | 2.0 | 软 ROI 随速度×时间扩大的系数 |
| `BLACK_TRACK_MAX_DT_S` | 0.2 | 帧间隔超过此值时不信任旧速度，重新初始化 |
| `CONFIDENCE_THRESHOLD` | 0.65 | 模式 1 YOLO 置信度阈值 |
| `EXCLUDE_TARGETS_IN_ZONE` | 1 | 模式 1 是否排除场地内目标 |
| `ZONE_RING_MARGIN_PX` | 12 | 目标框外采样圈间距（取 1 倍和 2 倍两圈） |
| `ZONE_RING_MIN_FIELD` | 0.25 | 周围当前场地色+黑占比达到此值判定目标在场地内 |
| `ZONE_RING_MIN_SAMPLES` | 8 | 有效采样点少于该值时不排除（贴边/被挡） |
| `ZONE_MAT_EXCLUDE_ENABLE` | 1 | 是否用严格场地色外接框补充场地排除 |
| `ZONE_MAT_RED_LAB` | (15,65,30,75,10,44) | 只用于模式 1 场地排除的红色严格阈值（排除橙色） |
| `ZONE_MAT_BLUE_LAB` | (35,70,-15,15,-60,-30) | 只用于模式 1 场地排除的蓝色严格阈值（排除蓝色物料/紫色边框） |
| `ZONE_MAT_MIN_PIXELS` | 300 | 场地色外接框候选最小像素数 |
| `ZONE_MAT_EXCLUDE_MARGIN_PX` | 20 | 场地色外接框向外扩的排除余量 |
| `ZONE_MAT_OVERLAP_MIN` | 0.15 | 目标框与严格场地框重叠比例达到此值即排除 |
| `ZONE_STRICT_RING_MIN_FIELD` | 0.10 | 目标框外环严格场色占比达到此值即排除 |
| `FIELD_STRONG_MEMORY_ENABLE` | 1 | 是否启用强证据短记忆（场外目标不延迟） |
| `FIELD_STRONG_MEMORY_FRAMES` | 5 | 强证据命中后继续排除的帧数 |
| `FIELD_TRACK_GATE_PX` | 80 | 场地记忆的帧间目标匹配门限 |
| `FIELD_TRACK_MAX_AGE` | 15 | 目标消失多少帧后丢弃场地记忆轨迹 |
| `TARGET_LOCK_ENABLE` | 1 | 摄像头端目标锁开关 |
| `TARGET_LOCK_X_MIN/MAX` | 260/330 | 目标中心须进入的 X 锁定范围（像素） |
| `TARGET_LOCK_Y_MIN/MAX` | 250/350 | 目标中心须进入的 Y 锁定范围（像素） |
| `TARGET_LOCK_HITS` | 4 | 中心在锁定区累计出现多少帧后锁定 |
| `TARGET_LOCK_TRACK_GATE_PX` | 80 | 帧间同一目标最近邻匹配门限 |
| `TARGET_LOCK_TRACK_MAX_AGE` | 12 | 目标消失超过多少帧后丢弃候选轨迹 |
| `TARGET_LOCK_LOST_FRAMES` | 10 | 锁定目标丢失超过多少帧后解锁 |

## 部署与运行

### 方式一：MaixVision 直接运行

1. 用 MaixVision 连接设备
2. 打开 `main.py`（或 `rescue_detector_uart.py`）点击运行

### 方式二：打包为应用

`app.yaml` 已声明全部随包文件，通过 MaixVision 打包安装后在设备 launcher 中启动。

### 调试工具（独立运行，互不影响）

- **`black.py`**：现场验证场地色/黑 LAB 阈值与滤波参数，屏幕显示候选框/跟踪框/二值化预览
- **`black_center.py`**：单独运行只检测红场里的黑色分界线（要求黑条左右都有场地色），屏幕显示黑条中心，UART4 可发 `(2,x,y,0)` / `(0)`，用于比较红色场地与黑色条带方案
- **`hsv_tuner.py`**：触摸屏拖 6 个滑块调 HSV，自动反算 LAB 六元组，抄回 `config.py`
- **`capture_dataset.py`**：触摸抓拍高分辨率数据集照片，自动上传训练服务器（失败下次补传）

## 注意事项

- **模型标签顺序强校验**：启动时校验模型 labels 必须为 `(ordinary_supply, core_supply, casualty, hazard)`，顺序错了直接报错，防止类型编号错位
- **RawYOLO11Detector**：模式 1 手动解码模型双输出（DFL + Sigmoid），绕开 MaixPy 内置 YOLO11 对 4 类别模型的后处理 bug，勿轻易换回 `nn.YOLO11`
- **黑线依赖场地色块**：画面里没有当前场地色的色块时不会识别黑线（输出 `(0)`）
- **STM32 侧适配**：模式 2 现在只发送黑色分界线中心：`(2,x,y,0)`（4 个字段）；黑线漏检时用场地中心兜底，场地也没有才发送 `(0)`
