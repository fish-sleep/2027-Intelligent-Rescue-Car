# MaixCAM2 智能救援视觉模块

运行在 MaixCAM2（AX630C，NPU 3.2TOPS@INT8）上的视觉检测程序。
通过 UART4 与 STM32 下位机通信：**每帧图像输出一次 ASCII 检测结果**，下位机据此完成目标定位与场地任务。

## 工作模式

程序有两种模式，开机默认模式由 `rescue_detector_uart.py` 顶部的 `START_IN_ZONE_MODE` 开关决定（1=开机直进模式 2 调试，0=停在模式 1 等下位机指令）。

| 模式 | 名称 | 识别方式 | 输出协议 |
|---|---|---|---|
| 1 | 目标检测（物资/伤员/危险品） | YOLO11 模型（NPU 推理） | `(num,t,x,y,d,...)\r\n` |
| 2 | 场地投放区 | LAB 颜色阈值 + 双层滤波（不用模型） | `(t,x,y,line)\r\n` |

下位机可随时通过串口发送切换命令（无需帧头帧尾，支持粘包/拆包）：

- `CHANGDI` → 切到模式 2
- `WULIAO` → 切回模式 1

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

### 模式 2：场地帧（每帧只发一个目标）

```
(1,x,y,line)\r\n   ← 红色投放区中心
(2,x,y,line)\r\n   ← 黑色边界中心（优先级高于红色）
(0)\r\n            ← 本帧没有识别到
```

- 红黑同时确认时**只发黑色**（`t=2`）
- `line` 为标定距离，当前固定 0（未标定），下位机只用 x/y
- 输出坐标经过空间滤波 + 时间滤波（连续 2 帧确认、丢失保持 300ms、EMA 平滑），坐标稳定不闪烁

## 文件结构

```
maixcam2/
├── main.py                  # 程序入口(转调 rescue_detector_uart.main)
├── rescue_detector_uart.py  # 主程序:模型加载、双模式循环、串口收发
├── black.py                 # 色块识别模块:空间/时间滤波器 + 黑边完整流程(可独立运行调试)
├── protocol.py              # ASCII 协议编解码 + 命令解析(WULIAO/CHANGDI)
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
每帧:
  black.detect_black()      黑色: find_blobs(BLACK_LAB) → 空间滤波
                            → 红垫门限(黑块中心须在红块外扩15%内)
                            → BlackFilter 时间滤波 → 绿粗框
  black.collect_blobs()     红色: find_blobs(RED_LAB) → 空间滤波
                            → ZoneFilter 时间滤波 → 蓝粗框
  输出优先级: 黑(t=2) > 红(t=1) > 无(0)
```

关键参数都在 `config.py`，改一处即全链路生效：

| 参数 | 当前值 | 说明 |
|---|---|---|
| `RED_LAB` | (0,80,40,80,10,80) | 红色 LAB 阈值 |
| `BLACK_LAB` | (0,30,-128,127,10,80) | 黑色 LAB 阈值（实测黑带 L 17~29） |
| `ZONE_MIN_HITS` | 2 | 连续 N 帧确认后才上报 |
| `ZONE_HOLD_MS` | 300 | 短暂丢失时的保持输出时间 |
| `ZONE_SMOOTH` | 0.5 | EMA 平滑系数（越小越稳、越滞后） |
| `ZONE_MAX_JUMP_PX` | 140 | 超过此位移视为换目标，重新计数 |
| `CONFIDENCE_THRESHOLD` | 0.65 | 模式 1 YOLO 置信度阈值 |

## 部署与运行

### 方式一：MaixVision 直接运行

1. 用 MaixVision 连接设备
2. 打开 `main.py`（或 `rescue_detector_uart.py`）点击运行

### 方式二：打包为应用

`app.yaml` 已声明全部随包文件，通过 MaixVision 打包安装后在设备 launcher 中启动。

### 调试工具（独立运行，互不影响）

- **`black.py`**：现场验证红/黑 LAB 阈值与滤波参数，屏幕显示候选框/跟踪框/二值化预览
- **`hsv_tuner.py`**：触摸屏拖 6 个滑块调 HSV，自动反算 LAB 六元组，抄回 `config.py`
- **`capture_dataset.py`**：触摸抓拍高分辨率数据集照片，自动上传训练服务器（失败下次补传）

## 注意事项

- **模型标签顺序强校验**：启动时校验模型 labels 必须为 `(ordinary_supply, core_supply, casualty, hazard)`，顺序错了直接报错，防止类型编号错位
- **RawYOLO11Detector**：模式 1 手动解码模型双输出（DFL + Sigmoid），绕开 MaixPy 内置 YOLO11 对 4 类别模型的后处理 bug，勿轻易换回 `nn.YOLO11`
- **黑边依赖红垫**：画面里没有红垫时不会上报黑边（`t=2` 只在红垫可见时出现）
- **STM32 侧适配**：下位机需同时处理模式 1 的多目标帧和模式 2 的 `(t,x,y,line)` 帧，注意 `t=2` 新分支
