# 工创智能救援 · MaixCAM2 + STM32F407VGT6（夹爪版）

> 面向 2027 工创赛智能救援赛项的完整工程：MaixCAM2 负责视觉识别与测距，STM32F407VGT6 负责底盘导航、夹爪/云台控制与救援任务状态机。

---

## 1. 项目概述

本工程由两个相互配合的子工程组成：

| 子工程 | 平台 | 主要职责 |
| --- | --- | --- |
| [`maixcam2_code/maixcam2`](maixcam2_code/maixcam2) | MaixCAM2（MaixPy） | YOLO11 四分类目标检测（排除场地内物料）、红垫+黑线左右分区识别、基于检测框高度的测距、UART ASCII 协议收发 |
| [`stm32_code/code`](stm32_code/code) | STM32F407VGT6（HAL + Keil MDK） | 两轮差速底盘、Emm_V5 闭环步进电机、串口 IMU、俯仰舵机 + 单舵机连杆夹爪 + 前面推台舵机、蓝色撞开、按轮次选取物料、救援/投放全流程状态机、VOFA+ 调参 |

整体流程：

1. 上电完成外设初始化并停车校准陀螺仪；根据 PA4 电平选择场地颜色（低=红 `RED`，高=蓝 `BLUE`），等待 PC0 按键期间保持摄像头为 `CHANGDI` 场地模式并持续输出场地数据；按下 PC0 后才发送 `WULIAO` 进入任务；
2. 按下 PC0 后小车前往场地中心 `(1500,1500)`，到达后夹爪合拢 50° 并等待 500ms，开始搜索；
3. 按轮次搜索并选取物料：**第 1 轮只抓一个绿色，第 2 轮只抓橙色，第 3 轮起允许绿色/橙色/黑色，且橙色优先**；但**单次从物料到投放区的搬运最多只能抓一个橙色**（复检整帧内若出现多个橙色判失败）；蓝色不作为抓取目标，贴近物料时先撞开；
4. 停车测距采样，距离 >300mm 时先预前进；随后按目标类型选择开爪姿态（绿色/黑色用抓绿姿态，橙色用抓橙姿态），按测距前进，到位后直接合爪，不再做合爪前预检；
5. 合爪后先夹紧后退 100mm，停车并把摄像头低头到复检角，稳定后复检判定“普通/核心/伤员”类别；复检失败执行“大开爪 → 后退 100mm → 合爪 → 前进 150mm 撞一下”；
6. 复检确认物料后先按里程计全局位姿和选中的投放区坐标算出方位角，**原地掉头看向投放区**；发送 `CHANGDI` 后优先等黑线数据，收到则进入单一视觉差速靠近（到 y≥160 停车做 ALIGN_X 归中，再最终靠近到 y≥330）；若 500ms 内没有黑线，则先用里程计靠近投放区前方，期间收到黑线再切回视觉引导；到达后绿色/黑色向左侧区域1、橙色向右侧区域2投放；
7. 黑线归中完成后按左右分区投放：绿/黑转到0°→直行120mm→转回-90°→直行100mm→抬推台→推进80mm→开爪；橙转到180°→直行120mm→转回-90°→直行100mm→抬推台→推进80mm→开爪；随后后退150mm、合爪50°、后退200mm，校准里程计并切回 `WULIAO`、转向 90° 进入下一轮；
8. 本轮撞散（SMASH）逻辑已取消，搜索阶段不再做“成簇低头撞散”动作。

---

## 2. 系统架构

```mermaid
flowchart LR
  subgraph V["MaixCAM2 视觉端"]
    CAM["摄像头 640×480"]
    YOLO["YOLO11 目标检测"]
    BLOB["红垫/黑线 LAB 色块 + 左右分区"]
    ENC["ASCII 协议编码"]
    CAM --> YOLO --> ENC
    CAM --> BLOB --> ENC
  end

  subgraph M["STM32F407VGT6 控制端"]
    VISION["USART3 DMA 帧解析"]
    NAV["Car_drive 导航/里程计"]
    FSM["Menu 救援状态机"]
    MOTOR["UART4/UART5 Emm_V5"]
    SERVO["TIM1/TIM3 舵机"]
    IMU["USART2 IMU"]
    MODE["PA4 Mode 输入 / PC0 启动按键"]
  end

  ENC -- "USART3 115200 目标/场地帧" --> VISION
  VISION --> FSM
  FSM --> NAV --> MOTOR
  FSM --> SERVO
  IMU --> NAV
  MODE --> FSM
  FSM -- "WULIAO / CHANGDI" --> ENC
```

### 2.1 硬件连接与串口分配

| STM32 外设 | 引脚 | 波特率 | 连接对象 | 用途 |
| --- | --- | --- | --- | --- |
| USART1 | PA9 / PA10 | 115200 | PC / VOFA+ | 上传航向误差、距离误差、航向、左右轮 RPM；接收 PID 参数 |
| USART2 | PA2 / PA3 | 115200 | CY-Z（QMM01）IMU | 航向角遥测 |
| USART3 | PB10 / PB11 | 115200 | MaixCAM2 UART4 | DMA + 空闲中断接收视觉帧；发送 `WULIAO` / `CHANGDI`，等待启动时按 PA4 持续更新 `RED` / `BLUE` |
| UART4 | PA0 / PA1 | 115200 | 左轮 Emm_V5 | 速度指令、位置查询与反馈 |
| UART5 | PC12 / PD2 | 115200 | 右轮 Emm_V5 | 速度指令、位置查询与反馈 |
| TIM3_CH1 | PA6 | 50Hz PWM | 1 号舵机 | 摄像头俯仰（搜索 70° / 复检 45° / 场地 70°） |
| TIM1_CH3 | PE13 | 50Hz PWM | 2 号舵机 | 夹爪（单舵机经连杆同步两片爪） |
| TIM1_CH4 | PE14 | 50Hz PWM | 3 号舵机 | 前面推台（90° 默认铲刀贴地，120° 抬起） |
| — | PA4 | — | 场地颜色输入 | `Mode_Pin`：低电平 → `RED` 红场地，高电平 → `BLUE` 蓝场地 |
| — | PC0 | — | 启动按键输入 | `KEY_Pin`：上拉输入，按下为低电平，开始前往场地中心并执行任务 |

> MaixCAM2 侧：UART4 TX = `A21`，RX = `A22`，需要与 STM32 的 USART3 **交叉接线**：
> `A21 → PB11(USART3_RX)`，`A22 ← PB10(USART3_TX)`，共地。

---

## 3. 目录结构

```text
工创智能救援/
├─ README.md                        # 本文件
├─ maixcam2_code/
│  ├─ readme.md                     # 上传路径备注
│  └─ maixcam2/
│     ├─ app.yaml                   # MaixCAM2 应用清单（rescue_detector v1.2.5）
│     ├─ main.py                    # 程序入口，调用 rescue_detector_uart.main()
│     ├─ rescue_detector_uart.py    # 主循环、YOLO11 原始解码、模式切换、串口发送
│     ├─ black.py                   # 红/黑色块空间+时间滤波，黑线识别（可独立运行调试）
│     ├─ protocol.py                # ASCII 帧编解码（目标帧/左右投放区帧）、命令解析器
│     ├─ config.py                  # 阈值、串口、模型路径、LAB 阈值、排除/滤波参数
│     ├─ distance.py                # 基于检测框高度的测距
│     ├─ distance_calibration.json  # 各类别测距标定系数 a / b
│     ├─ capture_dataset.py         # 触摸抓拍数据集并上传
│     ├─ hsv_tuner.py               # HSV/LAB 阈值调试工具
│     ├─ models/
│     │  ├─ target_yolo11.mud       # 四分类目标模型
│     │  ├─ target_yolo11_npu.axmodel
│     │  ├─ target_yolo11_vnpu.axmodel
│     │  └─ changdi_yolo11*.axmodel # 场地模型（当前投放流程未使用）
│     └─ dist/                      # 打包后的应用压缩包
└─ stm32_code/
   └─ code/
      ├─ stm_control.ioc            # STM32CubeMX 工程（含 PA4 Mode 输入、PC0 KEY 输入）
      ├─ Core/
      │  ├─ Inc/main.h              # 引脚宏、摄像头俯仰角度宏 MAIN_CAMERA_Y_*
      │  └─ Src/main.c              # 初始化、PA4 场地切换/PC0 启动等待、主循环
      ├─ Function/
      │  ├─ Car_drive.c/.h          # 底盘导航、里程计、PID、电机协议
      │  └─ Menu.c/.h               # 救援任务状态机（MEMU）与夹爪姿态宏 MEMU_CLAW_*
      ├─ Hardware/
      │  ├─ CAM.c/.h                # 视觉串口帧解析（支持目标帧/场地帧 11/12）
      │  ├─ Emm_V5.c/.h             # 张大头 Emm_V5 步进电机驱动
      │  ├─ LK_IMU*.c/.h            # CY-Z / LK-IMU 串口 IMU 驱动
      │  └─ servo.c/.h              # 三路舵机控制（俯仰 + 夹爪 + 前面推台）
      └─ MDK-ARM/
         └─ stm_control.uvprojx     # Keil MDK 工程
```

---

## 4. 通信协议

### 4.1 视觉 → STM32：目标帧

```text
(num,t1,x1,y1,d1,t2,x2,y2,d2,...)\r\n
```

| 字段 | 含义 |
| --- | --- |
| `num` | 本帧目标数量，0 表示无目标 |
| `t` | 目标类型：`1` 绿色（普通物资）、`2` 橙色（伤员）、`3` 黑色（核心物资）、`4` 蓝色（危险品） |
| `x,y` | 检测框中心点像素坐标（模型输入画面内，当前按 640×480） |
| `d` | 测距，单位 mm，`0` 表示未知 |

示例：`(2,1,100,200,850,4,50,60,0)`

### 4.2 视觉 → STM32：投放区帧

```text
(11,xL,yL,line,12,xR,yR,line)\r\n   ; 黑线左侧投放区(t=11) + 右侧投放区(t=12)，一帧同时发
(2,x,y,0)\r\n                  ; 旧版黑线帧也可解析：t=2=黑色中线，x/y=黑线中心，第4字段忽略
(0)\r\n                        ; 未检测到黑线，或左右任一侧缺失
```

- 黑色分界线由红垫确认；确认后按黑线中心 x 把红垫拆成左右两块；
- 左侧 `t=11`（放绿色/黑色普通/核心物资），右侧 `t=12`（放橙色伤员物资）；
- `line` 字段复用为黑色中线中心 x 像素（0=未知）；黑线缺失但左右色块都在时用两色块质心中点近似；
- 同时兼容旧版摄像头 `(2,x,y,0)`：STM32 将 t=2 识别为黑色中线，x 用于差速纠偏，y 作为旧协议下的减速/到位判据（与投放区 y 阈值 280/330 共用）；
- 8 字段帧需要左右两侧都识别到才输出，否则输出 `(0)`。

### 4.3 STM32 → 视觉：命令

| 命令 | 发送时机 | 含义 |
| --- | --- | --- |
| `WULIAO` | `MEMU_Init()` 及每轮撤离后 | 进入模式 1：目标检测（YOLO11 四分类） |
| `CHANGDI` | 复检通过后 | 进入模式 2：红垫+黑线左右分区识别（不用模型） |
| `RED` | PC0 启动等待期间，PA4 低电平或电平变化时 | 通知摄像头选择 RED 红色场地 |
| `BLUE` | PC0 启动等待期间，PA4 高电平或电平变化时 | 通知摄像头选择 BLUE 蓝色场地 |

命令为原始 ASCII，**不带换行**；MaixCAM2 侧解析器可处理拆包/粘连，并忽略大小写，当前已支持 `WULIAO` / `CHANGDI` / `RED` / `BLUE`。

### 4.4 STM32 → 电机：Emm_V5 协议

| 操作 | 帧格式 | 说明 |
| --- | --- | --- |
| 位置查询 | `01 36 6B` | 电机返回 `01 36 dir pos[4] 6B`（8 字节） |
| 电机使能 | `01 F3 AB 01 00 6B` | 上电后必须显式使能 |
| 速度控制 | `01 F6 dir velH velL acc 00 6B` | `dir=1` 正转、`0` 反转；`vel` 单位 RPM |

- 电机地址固定为 `1`；
- 速度指令带发送闸门：变化小于 1 RPM 且距上次发送小于 40ms 时合并；指令不变时每 500ms 刷新一次；
- 反馈超过 500ms 未更新即判定故障并停车。

### 4.5 STM32 → PC：VOFA+ 调试

每 20ms 上传 FireWater 文本：

```text
航向误差(°),距离误差(mm),航向角(°),左轮RPM,右轮RPM\n
```

PC 可下发：

```text
heading_kp,heading_kd,distance_kp\n
```

只发 1 个或 2 个数时，其余参数保持当前值。

---

## 5. MaixCAM2 视觉端逻辑

### 5.1 主循环流程

```mermaid
flowchart TD
  A["main.py 调用 rescue_detector_uart.main()"] --> B["加载 models/target_yolo11.mud"]
  B --> C["校验模型输入形状、DFL/Score 输出、标签顺序"]
  C --> D["加载 distance_calibration.json"]
  D --> E["初始化 UART4：A21/A22，115200"]
  E --> F{"START_IN_ZONE_MODE"}
  F -- "1" --> G["开机进入模式 2：场地模式"]
  F -- "0" --> H["开机进入模式 1：目标检测"]
  G --> I["打开相机与显示屏"]
  H --> I
  I --> J["主循环开始"]
  J --> K["读取串口，解析 WULIAO / CHANGDI 并重置滤波器"]
  K --> L["cam.read() 获取一帧"]
  L --> M{"当前模式"}
  M -- "模式 1" --> N["detect_targets：YOLO 推理 + NMS + 测距 + 排除场地区域内物料"]
  M -- "模式 2" --> O["detect_zone：红垫+黑线滤波 → 按黑线拆左右红块 → 11/12 帧"]
  N --> P["encode_frame 生成目标帧"]
  O --> Q["encode_zone_sides 生成左右站点帧；缺失输出 (0)"]
  P --> R["左上角绘制模式号"]
  Q --> R
  R --> S["serial.write 每帧发送"]
  S --> T["限频 1Hz 打印 + screen.show"]
  T --> U{"app.need_exit()"}
  U -- "否" --> J
  U -- "是" --> V["退出"]
```

> `rescue_detector_uart.py` 中 `START_IN_ZONE_MODE` 默认为 `0`（开机停在模式 1），仅用于上板调试时改为 `1`；STM32 初始化时发送 `WULIAO`，切换命令随时生效。

### 5.2 YOLO11 原始解码

MaixHub 模型只输出两个节点：

- `DFL`：`1 × 4 × anchors × 1`，每个 anchor 的四边距离；
- `Score`：`1 × 类别数 × anchors`。

程序不依赖 MaixPy 内置后处理，自行解码以规避四分类后处理问题。

```mermaid
flowchart TD
  A["forward_image：RGB 归一化 1/255 + FIT_FILL"] --> B["读取 DFL 输出并 reshape 为 4×N"]
  B --> C["读取 Score 输出并 reshape 为 C×N"]
  C --> D["按列 argmax 得到每个 anchor 的 class_id 与 score"]
  D --> E["置信度过滤 score ≥ 0.65"]
  E --> F{"候选数 > 300"}
  F -- "是" --> G["只保留得分最高的 300 个"]
  F -- "否" --> H["全部保留"]
  G --> H
  H --> I["anchor 中心 ± 四边距离 × 步长，还原 x1,y1,x2,y2"]
  I --> J["裁剪到画面范围，剔除宽高非正的退化框"]
  J --> K["分类别 NMS，IoU 阈值 0.65"]
  K --> L["按得分降序输出 Detection 列表"]
```

相关参数在 [`config.py`](maixcam2_code/maixcam2/config.py)：

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `CONFIDENCE_THRESHOLD` | 0.65 | 检测置信度阈值 |
| `IOU_THRESHOLD` | 0.65 | 分类别 NMS IoU 阈值 |
| `MAX_TARGETS` | 40 | 单帧最多上报目标数 |
| `STRIDES` | 8 / 16 / 32 | YOLO11 三个检测头步长 |
| `MAX_NMS_CANDIDATES` | 300 | 进入 NMS 的最大候选数 |

模型标签顺序在启动时强校验为 `ordinary_supply, core_supply, casualty, hazard`，`CLASS_TYPES=(1,3,2,4)` 映射为绿/黑/橙/蓝。

### 5.3 测距原理

[`distance.py`](maixcam2_code/maixcam2/distance.py) 优先使用标定文件中的线性反比模型：

```text
distance_mm = a / bbox_height_px + b
```

[`distance_calibration.json`](maixcam2_code/maixcam2/distance_calibration.json) 当前四类目标与场地类别共用同一组系数：

```json
{
  "version": 1,
  "formula": "distance_mm = a / bbox_height + b",
  "classes": {
    "ordinary_supply": { "a": 28340.0923, "b": 68.8806 },
    "core_supply":     { "a": 28340.0923, "b": 68.8806 },
    "casualty":        { "a": 28340.0923, "b": 68.8806 },
    "hazard":          { "a": 28340.0923, "b": 68.8806 },
    "purple_zone":     { "a": 28340.0923, "b": 68.8806 },
    "black_boundary":  { "a": 28340.0923, "b": 68.8806 }
  }
}
```

- 标定文件缺失或某类别无系数时，退回针孔模型：`距离 = 708.5 × 物理高度 / 框高`；
- 物资假定高度 40mm；
- 结果限制在 `0~65535`，`0` 表示未知；
- 测距只用于“夹取前前进多少”和近距离孤立度判定，不参与场地坐标定位。

### 5.4 模式 2：投放区左右识别

`CHANGDI` 模式**不加载场地模型**，使用 LAB 阈值 + 空间/时间双层滤波：

```python
RED_LAB = (20, 75, 50, 80, 20, 58)       # 红垫：b 上限 58 排除橙色物料
RED_PIXELS_MIN = 300

BLACK_LAB = (0, 30, 0, 20, -5, 40)       # 黑线：a 上限 20 排除紫色
BLACK_PIXELS_MIN = 120
BLACK_NEAR_RED_MARGIN = 0.15             # 黑块中心须落在红块外接框外扩 15% 内

ZONE_MIN_FILL = 0.30                     # 空间滤波：填充率（黑线单独放宽到 0.05）
ZONE_MIN_HITS = 2                        # 连续命中多少帧才上报
ZONE_HOLD_MS = 300                       # 短暂丢失保持时间
ZONE_SMOOTH = 0.5                        # 位置/尺寸 EMA 平滑
ZONE_MAX_JUMP_PX = 140                   # 跳变阈值，超过则重新计数
```

流程（[`black.py`](maixcam2_code/maixcam2/black.py) + `rescue_detector_uart.detect_zone`）：

1. `find_blobs(RED_LAB)` 找红垫，`find_blobs(BLACK_LAB)` 找黑块并做空间滤波；
2. 黑块必须落在红块外接框外扩 15% 内，再经 `BlackFilter` 时间滤波确认黑线（绿粗框）；
3. 红色用 `merge=False` 找块，按黑线中心 x 拆成左右两侧：质心在黑线左边 → 左，否则 → 右；
4. 左右各自经 `BlackFilter` 时间滤波后，同时上报 `(11,lx,ly,0,12,rx,ry,0)`；
5. 没有黑线或任一侧缺失时输出 `(0)`；红色(1)/黑色(2)只作内部标记，不再发送。

> 模式 1 也复用同一套红/黑阈值和空间滤波：`EXCLUDE_TARGETS_IN_ZONE = 1` 时，中心落在红垫/黑线区域（外扩 `ZONE_EXCLUDE_MARGIN_PX = 20`）内的物料被视为已搬运进场，不作为目标上报。

---

## 6. STM32 控制端逻辑

### 6.1 上电初始化

```mermaid
flowchart TD
  A["HAL_Init + SystemClock 168MHz"] --> B["GPIO / DMA / UART4 / UART5 / USART1 / USART2 / USART3 / TIM1 / TIM3"]
  B --> C["启动 USART1 单字节中断接收（VOFA+）"]
  C --> D["CAM_Init：USART3 DMA + 空闲中断"]
  D --> E["Servo_Init：摄像头 70°，夹爪合拢 50°，前面推台默认 90°"]
  E --> F["CYZ_Init + CYZ_ZeroAngle：陀螺仪初始化与归零"]
  F --> G["Drive_Init：电机使能；Drive_SetPose(0,0,90°)；Drive_Stop 停车"]
  G --> H["等待 PC0：PA4 低=RED / 高=BLUE<br/>保持摄像头 CHANGDI 场地模式并持续输出场地帧<br/>每 500ms 重发场地/颜色命令直到摄像头响应"]
  H --> I["按下 PC0：前面推台抬到 120° 等 500ms"]
  I --> J["MEMU_Init：发送 WULIAO，状态置 WAIT_START_CENTER"]
  J --> K["Drive_GoTo_Angle(1500,1500, r0=45°, 前进, r1=45°)"]
  K --> L["循环 Drive_Update + 1ms 直到 ARRIVED"]
  L --> M["到达中心：前面推台放回 90°，夹爪合拢 50°"]
  M --> N["进入主循环：Drive_Update + MEMU_Run"]
```

> 上电中心动作由 [`main.c`](stm32_code/code/Core/Src/main.c) 的 `MAIN_START_CENTER_ENABLE` 控制；按下 PC0 后才通过 `Drive_GoTo_Angle` 闭环前往场地中心并转到 45°。
> **启动前等待阶段**：PA4 低电平选择红色场地（`RED`），高电平选择蓝色场地（`BLUE`）；等待期间不运动，保持 `CHANGDI` 场地模式让摄像头持续输出场地数据，若摄像头尚未切到场地模式则每 500ms 重发 `CHANGDI` 和颜色命令；PC0 按下（低电平）后才进入任务。
> 到达中心后由 `MEMU_Run()` 执行合爪、搜索、抓取、复检，之后切场地模式并视觉纠偏前往投放区。
> 普通运动保留 T 型加减速速度控制，串口通过 `WULIAO`/`CHANGDI` 及 PA4 的 `RED`/`BLUE` 切换摄像头模式。

### 6.2 底盘控制：`Drive_Update()`

`Drive_Update()` 在主循环中持续调用，内部是非阻塞状态机，周期任务为 20ms。

```mermaid
flowchart TD
  A["Drive_Update()"] --> B["drive_update_imu：读取 CY-Z 航向并加零点偏移"]
  B --> C["drive_update_odometry：左右编码器增量 → 中心位移 + 航向"]
  C --> D["drive_update_continuous_turn_progress：累计连续旋转角度"]
  D --> E{"距上次位置查询 ≥ 20ms"}
  E -- "是" --> F["UART4/UART5 发送 0x36 位置查询"]
  E -- "否" --> G["跳过查询"]
  F --> H{"存在定点/连续运动任务"}
  G --> H
  H -- "是" --> I["检查左右电机与 IMU 反馈是否超时 500ms"]
  I --> J{"有超时"}
  J -- "是" --> K["停车，记录故障标志，状态 = ERROR"]
  J -- "否" --> L{"距上次控制 ≥ 20ms 且查询后 ≥ 5ms"}
  H -- "否" --> L
  L -- "否" --> M["返回"]
  L -- "是" --> N{"当前运动类型"}
  N -- "视觉伺服" --> O["Drive_ForwardSteer：前进 ± 差速纠偏"]
  N -- "连续旋转" --> P["连续旋转控制：固定 30 RPM"]
  N -- "定点导航" --> Q["drive_update_navigation 导航状态机"]
  Q --> R["到达一段后自动启动 GoTo_line / GoTo_Angle 下一段"]
  O --> M
  P --> M
  R --> M
```

坐标系与关键标定（[`Car_drive.h`](stm32_code/code/Function/Car_drive.h)）：

| 常量 | 值 | 说明 |
| --- | --- | --- |
| `DRIVE_WHEEL_TRAVEL_PER_REV_MM` | 280.0 | 电机转一圈小车实际行进距离（实测） |
| `DRIVE_TRACK_WIDTH_MM` | 180.0 | 左右轮中心距（实测） |
| `DRIVE_ENCODER_COUNTS_PER_REV` | 65536 | 编码器每圈计数 |
| `DRIVE_LEFT_ENCODER_FORWARD_SIGN` | -1 | 左编码器方向统一 |
| `DRIVE_RIGHT_ENCODER_FORWARD_SIGN` | 1 | 右编码器方向统一 |
| `DRIVE_IMU_TO_FIELD_SIGN` | -1.0 | IMU 角度 → 场地航向 |
| `DRIVE_MAX_FORWARD_RPM` | 80 | 最大前进/轮速（轮速限幅 -80 ~ +80 RPM） |
| `DRIVE_MIN_FORWARD_RPM` | 18 | 最小前进转速 |
| `DRIVE_MAX_TURN_RPM` | 45 | 原地转向最大转速 |
| `DRIVE_MIN_TURN_RPM` | 8 | 原地转向最小转速 |
| `DRIVE_CONTINUOUS_TURN_RPM` | 30 | 连续旋转转速 |
| `DRIVE_MAX_STEERING_RPM` | 30 | 差速纠偏（视觉伺服/慢速转圈）最大转速（内部宏） |
| `DRIVE_ACCEL_RPM_PER_S` | 300.0 | T 型加减速的软件加速斜率（RPM/s） |
| `DRIVE_DECEL_RPM_PER_S` | 300.0 | T 型加减速的软件减速斜率（RPM/s） |
| `DRIVE_MOTOR_ACCELERATION` | 0 | 驱动器速度模式 acc=0（不再叠加内部曲线，T 型轮廓由 STM32 软件完成） |
| `DRIVE_MOTOR_STOP_ACCELERATION` | 255 | 故障/最终停止帧使用的最大减速度档 |
| `DRIVE_PROFILE_MAX_DT_MS` | 40 | 轮廓积分最大补步时间 |
| `DRIVE_HEADING_KP_DEFAULT` | 0.70 | 航向 P |
| `DRIVE_HEADING_KD_DEFAULT` | 0.28 | 航向 D |
| `DRIVE_DISTANCE_KP_DEFAULT` | 1.0 | 距离 P |

**速度控制与 T 型加减速**：

- `drive_set_wheel_speeds()` 在每次 20ms 控制周期对左右轮目标速度做软件轮廓积分：加速 = `DRIVE_ACCEL_RPM_PER_S`，减速/换向 = `DRIVE_DECEL_RPM_PER_S`，形成梯形（T 型）速度曲线；
- 定点导航在接近目标时用 `drive_forward_brake_limit_rpm()` 按刹车距离限制目标前进速度；纯转向同样按剩余角度限制目标转向速度，保证末段线性减速到接近 0 再停车；
- `Drive_Stop()` 正常停车按减速轮廓平滑降到 0；`DRIVE_STATE_ERROR`/故障状态或内部控制状态切换仍发送最大减速度停车帧；
- 驱动器速度模式 `acc=0`，避免电机内部加减速曲线与 STM32 软件轮廓叠加造成迟滞；
- 普通运动轮速上限 ±80 RPM。按 `DRIVE_WHEEL_TRAVEL_PER_REV_MM = 280mm` 换算，80 RPM 对应约 `80 × 280 / 60 = 373mm/s`（0.37m/s）；
- 张大头 Emm42_V5.0 步进闭环驱动器说明书标称最高转速 `0.1~3000RPM+`（每个电机参数不同最高转速不同），协议速度模式范围为 `0.0~3000.0RPM`；实际车辆带载最高转速受供电电压、电流、负载与加减速影响，应以实车测试为准，`±80 RPM` 处于很安全的范围内。

补充能力（[`Car_drive.h`](stm32_code/code/Function/Car_drive.h)）：

- `Drive_SpinContinuous(rpm)`：原地连续旋转搜索（当前 `-15 RPM`，约 44.6°/s，转一圈约 8s）；
- `Drive_ForwardSteer(forward_rpm, steer_rpm)`：视觉伺服前进 + 差速纠偏，可逐帧更新；
- `Drive_SetForwardSpeed(rpm)`：固定直线基准转速（场地阶段 `MEMU_FIELD_CRUISE_RPM` 目标为 100 RPM，但会被普通轮速上限限幅到 80 RPM；传 0 恢复按剩余距离自动调速；允许范围 0~80 RPM）。

场地坐标定义：

- 原点：1 号位置 `(0,0)`；
- `+X`：1 号位置 → 2 号位置；
- `+Y`：1 号位置 → 3 号位置；
- `r=0°`：车头朝 `+X`；`r` 增大为场地中顺时针旋转。

### 6.3 定点导航状态机

```mermaid
stateDiagram-v2
  [*] --> IDLE
  IDLE --> WAITING_FEEDBACK: 收到目标但位姿无效
  IDLE --> ALIGNING_TO_PATH: 收到目标且位姿有效
  WAITING_FEEDBACK --> ALIGNING_TO_PATH: 位姿变为有效
  ALIGNING_TO_PATH --> MOVING_TO_TARGET: 航向误差小于 5°
  ALIGNING_TO_PATH --> ALIGNING_TO_PATH: 原地 PD 转向
  MOVING_TO_TARGET --> ALIGNING_TO_PATH: 航向误差大于 35°
  MOVING_TO_TARGET --> SETTLING_AT_TARGET: 距离小于 20mm
  MOVING_TO_TARGET --> MOVING_TO_TARGET: 距离 P + 航向 PD 差速前进
  SETTLING_AT_TARGET --> ALIGNING_TO_PATH: 停稳 200ms 后位置超差
  SETTLING_AT_TARGET --> ALIGNING_FINAL_HEADING: 停稳 200ms 且位置合格
  ALIGNING_FINAL_HEADING --> VERIFYING_ARRIVAL: 航向误差小于 2°
  VERIFYING_ARRIVAL --> ALIGNING_TO_PATH: 位置超差
  VERIFYING_ARRIVAL --> ALIGNING_FINAL_HEADING: 角度超差
  VERIFYING_ARRIVAL --> ARRIVED: 停稳 200ms 后复检通过
  ARRIVED --> [*]
```

补充说明：

- 普通导航会自动选择“车头朝向目标”或“车尾朝向目标”中转角更小的方向，避免原地掉头 180°；
- `Drive_GoTo_line` 先走 X 轴再走 Y 轴；
- `Drive_GoTo_Angle` 先沿 `r0` 方向走到与目标 X/Y 坐标线相交的路径点，再走剩余坐标，最后转到 `r1`；
- `Go_mm(distance, heading)` 把相对位移换算成绝对坐标目标，因此复用同一套导航状态机；
- `MEMU_MoveBackward()` 用 `dir=1` 倒车实现后退。

### 6.4 救援任务总流程：`MEMU_Run()`

```mermaid
flowchart TD
  A["MEMU_Run() 每帧调用"] --> B["WAIT_START_CENTER：等待到达中心"]
  B --> C["夹爪合拢 50° + 等待 500ms"]
  C --> D["SEARCH / TRACKING"]
  D --> E{"蓝色贴近本轮允许物料且 y≥240?"}
  E -- "是，且未满 3 次" --> E1["蓝色撞开：合爪 50° → 按测距前进"]
  E1 --> D
  E -- "否" --> G{"轮次"}
  G -- "第 1 轮" --> H["只选 1 个绿色<br/>X 对准窗口 290~320"]
  G -- "第 2 轮" --> I["只选橙色<br/>窗口内必须纯橙 X/Y 260~330"]
  G -- "第 3 轮起" --> J["窗口 X/Y 260~330<br/>允许组合：仅橙 / 仅绿 / 仅黑 / 绿+黑<br/>橙色优先；单次搬运只允许带一个橙色"]
  H --> K{"存在可选目标?"}
  I --> K
  J --> K
  K -- "否" --> L["原地转圈搜索（-15 RPM，22s 超时）"]
  L --> D
  K -- "是" --> M["停车测距采样：5 样本/30 帧，去极值平均"]
  M --> N{"距离 >300mm 且未预前进?"}
  N -- "是" --> N1["直线预前进 (距离-300)mm，重新对准"]
  N1 --> D
  N -- "否" --> O["按目标类型开爪（绿/黑用抓绿，橙用抓橙）<br/>→ 按测距前进到位 → 直接合爪 50°"]
  O --> Q["合爪稳定后后退 100mm → 停车 → 摄像头低头 45°<br/>→ 延时 200ms 清空旧帧 → 复检（10 帧内连续 5 帧成功）"]
  Q --> R{"复检通过?"}
  R -- "否" --> R1["大开爪 25° → 后退 100 → 合爪 → 前撞 150<br/>→ 抬头 → 记黑名单 → 回 SEARCH"]
  R1 --> D
  R -- "是" --> S["橙色成功帧过半 → 伤员<br/>否则普通/核心"]
  S --> S1["RESCUE_FIELD_TURN_TO_PLACE：<br/>用当前全局位姿与选中投放区坐标算方位角<br/>Go_mm(0,方位角) 原地掉头朝向投放区"]
  S1 --> T["发送 CHANGDI，切场地模式，摄像头 70°<br/>等待黑线数据（最长500ms）"]
  T --> T1["有黑线：FIELD_APPROACH 远距离单一视觉差速<br/>到 y≥160 停车"]
  T --> T2["无黑线：里程计靠近选中投放区前方<br/>途中/到达后收到黑线 → 切视觉引导"]
  T1 --> U["ALIGN_X：y≥200停车→摆正-90°→测黑线x<br/>左偏转180°、右偏转0°→按偏差×比例直行<br/>→转回-90°再测，直到|x-320|≤20px"]
  T2 --> U
  U --> W["归中后绿/黑：转到0°→直行120→转回-90°→直行100<br/>橙：转到180°→直行120→转回-90°→直行100<br/>→抬推台→推进80→开爪→后退/合爪/后退200"]
  W --> X["按类别校准里程计到区域1/区域2 坐标"]
  X --> Y["发送 WULIAO，恢复目标模式<br/>摄像头 70°，夹爪 50°，推台回 90°，转向 90°"]
  Y --> Z["清空黑名单/蓝色撞开计数，回到 SEARCH"]
  Z --> D
```

> `START_FLAG` 在最终投放“推台抬起后的80mm前进”到达后置 1；`g_delivered_count` 同步加 1，用来区分第 1 轮 / 第 2 轮 / 第 3 轮起。
> 合爪前预检已取消；抓取到位后直接合爪，再后退100mm、停车低头复检。复检失败动作组：**大开爪（25°）停 200ms → 后退 100mm → 合爪（50°）停 200ms → 前进 150mm 撞一下** → 夹爪回 50°、摄像头回 70°、记黑名单后回 `SEARCH`。

### 6.5 物料选取规则

**轮次规则**（`g_delivered_count`，`MEMU_IsRoundTargetType()`）：

- **第 1 轮**（`START_FLAG == 0`，`g_delivered_count == 0`）：只抓一个绿色目标；
- **第 2 轮**（`g_delivered_count == 1`）：只抓橙色，窗口内必须纯橙，复检也只接受纯橙且整帧无蓝色；
- **单次搬运橙色数量限制**：每一趟“从物料到场地的搬运”最多携带一个橙色物料；复检时若整帧出现两个及以上橙色，或其他类型与橙色混在一起，该帧判失败；成功投放后下一趟仍然**橙色优先**，不会整局禁用橙色；
- **第 3 轮起**（`g_delivered_count >= 2`）：绿色、橙色、黑色都可作为抓取目标，橙色优先；进入窗口的允许组合为 **仅橙 / 仅绿 / 仅黑 / 绿+黑**；
- **蓝色**任何轮次都不作为抓取目标，只做蓝色撞开。

**首轮目标选择**（`MEMU_FindBestGreenTarget`）：

- 只从绿色目标中选；
- 两级优先级：优先非失败黑名单目标 → 优先孤立目标（与最近其它目标曼哈顿距离 ≥ 80px）；
- 先选 x 离画面中心 `320` 最近（x 误差最小）的候选，x 误差相差 ≤ `20px` 视为同一档，档内选 y 最大（离车最近）的；
- 目标粘滞：已选中的绿色按上一次转角 + 在线标定 k 预测位置匹配，避免两块料之间来回切换；
- 对准窗口 `X 290~320`（中心 305，死区 ±15px），超出后按在线标定 `step_deg = (x - 305) / k` 转向，单步限制 `2°~20°`。

**后续轮目标选择**（`MEMU_FindSecondaryTarget`）：

- 候选先过滤：排除蓝色；第 2 轮只允许橙色；按类别锁定过滤；
- 优先级：非黑名单 → 橙色最优先（有非黑名单橙色时只在橙色里选）→ 孤立优先 → 先 x 后 y（x 离 320 最近，x 误差相差 ≤20px 同档后选 y 最大）；
- 单次搬运中的橙色数量限制在复检阶段执行：复检整帧出现多个橙色时判失败，不会把多个橙色一起带到场地；投放完成后下一趟仍按橙色优先选择；
- 类别锁定：选定橙色锁定橙色，选定绿/黑锁定绿/黑；锁定失效后清锁重试一次；
- 窗口冲突由 `MEMU_AdjustSecondaryTargetGroup` 按 X/Y 偏差小步挪车隔离；
- 每次对准/小步移动到达后，`WAIT_TARGET_ADJUST` 先等待 `MEMU_ADJUST_SETTLE_MS = 100ms` 画面稳定窗口，丢弃窗口内旧帧再回 `TRACKING`。

**失败黑名单**：复检失败的目标按“类型 + 位置半径 60px”记入，12 秒内不再优先选择（最多 4 条）。

**横向对准在线标定**：

- 初始 `k = 10 px/deg`，合理区间 `0.5~80 px/deg`；
- 每转一步，用“转过角度”和“目标像素位移”反推真实 `k`，再做 0.5 滑动平均；
- 步长为带符号值（目标在左就左转、在右就右转），限制在 `2°~20°`；
- `|目标X-305| ≤ 15`（窗口 290~320）即进入测距采样。

### 6.6 测距采样与夹取

```mermaid
flowchart TD
  A["开始测距采样"] --> B["最多采集 5 个有效样本 / 30 帧"]
  B --> C["同类型且离采样点最近的目标作为样本"]
  C --> C1{"近距离且与最近物料 < 80mm?"}
  C1 -- "是，且重试未满 2 次" --> C2["不抓：回 TRACKING 换目标"]
  C1 -- "否" --> D["排序后去掉最大值和最小值，剩余取平均"]
  D --> E{"平均距离 > 300mm 且本轮未预前进"}
  E -- "是" --> F["夹爪保持合拢 50°，直线前进 (距离 - 300)mm"]
  F --> G["到达后清空样本，回 TRACKING 重新对准"]
  G --> B
  E -- "否" --> H["按目标类型开爪：绿/黑→抓绿 40°，橙→抓橙 35°，等 500ms"]
  H --> I["按平均距离前进到位"]
  I --> J["直接合爪 50°，等 500ms 夹紧"]
  J --> K["后退 100mm，停车稳定"]
  K --> L["摄像头低头 45°，等 500ms 后延时 200ms 排空旧帧"]
  L --> M["进入复检，只统计之后到达的新帧"]
```

要点：

- 无有效测距时退回固定前进量 `MEMU_CAPTURE_FINAL_FORWARD_MM = 120mm`；
- `MEMU_CAPTURE_DISTANCE_OFFSET_MM = 0`，可按夹爪实际厚度补偿；
- 近距离孤立度：用测距和图像 x 把目标换算到相机横向平面（焦距 708.5px），与其它目标距离小于 `MEMU_CLAW_MOUTH_WIDTH_MM/2 + MEMU_ISOLATE_MARGIN_MM = 80mm` 判为“不孤立”，最多退回重试 2 次后硬抓；
- 抓取前进、合爪、后退和低头期间 `g_capture_frame_lock = 1` 冻结画面解析，复检开始前 `CAM_ClearFrames()` 清空旧帧；
- 合爪前预检已取消：抓取到位后直接合爪，先夹紧后退100mm，停车稳定后摄像头低头45°再复检；
- 预检相关宏 `MEMU_PRECHECK_*` 和状态已删除；
- 远距离预前进每次抓取只做一次，在复检失败撞出/撤离/蓝色撞开阶段重新允许。

### 6.7 复检与失败回退

```mermaid
flowchart TD
  A["合爪 50° 停稳，再延时 200ms 排空旧帧，只取之后新帧"] --> B["累计新帧，最多 10 帧"]
  B --> C{"本帧通过"}
  C -- "第 1 轮" --> D["整帧恰好 1 个目标且为绿色"]
  C -- "第 2 轮" --> E["整帧纯橙，且无蓝色"]
  C -- "第 3 轮起" --> F["整帧为允许组合，且无蓝色"]
  D --> G{"通过"}
  E --> G
  F --> G
  G -- "是" --> H["连续成功帧 +1；若含橙色，橙色连续成功帧 +1"]
  G -- "否" --> I["连续成功帧清零"]
  H --> J{"连续成功帧 ≥ 5"}
  I --> J
  J -- "是" --> K["橙色成功帧 > 成功帧/2 → 伤员<br/>否则普通/核心"]
  K --> L["发 CHANGDI，进入投放"]
  J -- "否" --> M{"已处理 10 帧"}
  M -- "否" --> B
  M -- "是" --> N["目标记入失败黑名单；大开爪 25°，等 200ms"]
  N --> O["后退 100mm → 合爪 50° 等 200ms → 前进 150mm 撞一下"]
  O --> P["夹爪回 50°、摄像头回 70°，等 200ms"]
  P --> Q["丢弃旧帧，回到 SEARCH"]
```

合爪前预检已删除；复检取消 X/Y 窗口限制，直接统计整帧目标。复检开始前会调用 `CAM_ClearFrames()` 清空旧视觉帧、解析中的半帧和帧序号，只统计之后新到的帧。复检失败时先用大开爪释放，再用合拢的夹爪（前进 150mm）把卡住的物料顶出去，避免下次重复抓到同一块。

### 6.8 投放区导航与投放

```mermaid
flowchart TD
  A0["复检通过：RESCUE_FIELD_TURN_TO_PLACE<br/>用当前全局位姿与选中投放区坐标 atan2 算方位角"] --> A1["Go_mm(0, 方位角) 原地掉头朝向投放区<br/>橙色→区域2(1750,600)，绿/黑→区域1(1450,600)"]
  A1 --> A["发 CHANGDI，切场地模式，摄像头 70°<br/>RESCUE_FIELD_WAIT_BLACK_LINE 最长等500ms"]
  A --> A2["有黑线：FIELD_APPROACH 远距离单一视觉差速<br/>到 y≥200 停车"]
  A --> A3["无黑线：RESCUE_FIELD_ODOM_APPROACH<br/>里程计靠近选中投放区前方 (x=1450/1750, y=800)"]
  A3 --> A4["途中收到黑线：不调用 Drive_Stop<br/>直接启动 Drive_ForwardSteer 接管 → 切视觉"]
  A2 --> B["远距离视觉 y 低通→每5点去除最大最小取3点均值<br/>连续3帧达到 y≥200 后停车"]
  A4 --> B
  B --> C["RESCUE_FIELD_ALIGN_X：先摆正到-90°<br/>测黑线x；左偏→转180°、右偏→转0°<br/>按偏差×0.5mm/px直行，再转回-90°，重新测<br/>直到|x-320|≤20px"]
  C --> D["归中完成停车后按材料分区投放"]
  D --> D1["绿/黑：转到0° → 直行120mm → 转回-90° → 直行100mm<br/>橙：转到180° → 直行120mm → 转回-90° → 直行100mm"]
  D1 --> D2["抬推台到120°等500ms → 推进80mm → 大开爪25°等500ms"]
  D2 --> D3["后退150mm → 合爪50° → 后退200mm<br/>校准到区域1/区域2，WULIAO，摄像头70°，推台90°，转向90°回SEARCH"]
```

> 复检确认物料后先进入 `RESCUE_FIELD_TURN_TO_PLACE`，原地掉头朝向选中投放区（绿/黑→左侧区域1，橙→右侧区域2）。随后发 `CHANGDI` 切场地模式：先等黑线数据，收到黑线则走单一视觉差速靠近；500ms 内没有黑线则先用里程计靠近投放区前方（选中区域 x、y=800），途中或停车等到黑线后立即切回视觉引导。视觉靠近不再使用串级航向 PID，只用黑线 x 误差直接差速；若视觉导航途中黑线丢失超过 500ms，会切入里程计靠近，黑线恢复后再切回视觉；到 y≥200（y 经低通、每 5 点去极值均值且连续多帧确认）后停车并先摆正到 -90°，然后进入黑线归中：测黑线 x 与 320 的偏差；黑线在左→转180°、在右→转0°，按 |偏差|×0.5mm/px 直行横移，再转回 -90° 重新测量，直到 |x-320|≤20px。归中完成后按复检得到的物料类型投放：绿/黑转到0°→直行120mm→转回-90°→直行100mm→抬推台→推进80mm→开爪；橙转到180°→直行120mm→转回-90°→直行100mm→抬推台→推进80mm→开爪；随后后退150mm、合爪50°、后退200mm，校准位姿并回搜索。新 8 字段帧取 `line`/投放区中心，旧版 `(2,x,y,0)` 帧取 t=2 的 x/y；黑线缺失时回退用当前投放区中心。

### 6.9 蓝色撞开

**蓝色撞开（BLUE_KNOCK）**：不对蓝色做对准/避让。当蓝色中心与某个“本轮允许的物料目标”中心在 X/Y 方向都相差 ≤ 60px，且两者中较近的那个 `y ≥ 240` 时，执行撞开：

- 本轮允许的配对类型：第 1 轮绿色、第 2 轮橙色、第 3 轮起绿色/黑色（橙色仅在尚未成功抓取投放橙色时允许）；
- 夹爪先合拢到 50°，等待 500ms 后按较近目标测距前进：`clamp(测距-40, 80, 400)`，无测距退回 150mm；
- 撞开完成后丢弃旧帧，回 `SEARCH` 重新判断；
- 每轮最多撞 `MEMU_BLUE_KNOCK_MAX = 3` 次，新轮次清零（投放后重置）。

> 成簇撞散（SMASH）已从状态机中完全移除：搜索阶段遇到多个物料时不再低头撞散，直接按轮次规则选择目标。

---

## 7. 时序概览

```mermaid
sequenceDiagram
  participant STM32 as STM32F407
  participant CAM as MaixCAM2
  participant MOTOR as Emm_V5 电机
  participant IMU as CY-Z IMU

  STM32->>CAM: PA4 低/高 → RED / BLUE（等待 PC0 期间持续切换/重发）
  STM32->>CAM: WULIAO
  CAM-->>STM32: 目标帧 (n,t,x,y,d,...) 每帧
  STM32->>MOTOR: 0xF6 速度指令 每 20ms
  MOTOR-->>STM32: 0x36 位置反馈
  IMU-->>STM32: 航向角遥测
  Note over STM32: 搜索、对准、测距、夹取、复检
  STM32->>CAM: CHANGDI
  CAM-->>STM32: 场地帧 (11,xL,yL,0,12,xR,yR,0)
  Note over STM32: 导航到中点、视觉伺服选 11/12 区、投放
  STM32->>CAM: WULIAO
```

---

## 8. 编译、烧录与运行

### 8.1 MaixCAM2

1. 通过 MaixVision / USB 将 [`maixcam2_code/maixcam2`](maixcam2_code/maixcam2) 整个目录上传到设备应用目录；
2. 确认 `models/` 下的 `target_yolo11.mud`、`target_yolo11_npu.axmodel`、`target_yolo11_vnpu.axmodel` 已上传；
3. 在 MaixVision 中打开 `main.py` 直接运行，或将应用加入设备应用列表；
4. 首次运行前检查 [`config.py`](maixcam2_code/maixcam2/config.py)：
   - `UART_DEVICE = "/dev/ttyS4"`、`UART_BAUD = 115200`；
   - `UART_TX_PIN = "A21"`、`UART_RX_PIN = "A22"`；
   - `CONFIDENCE_THRESHOLD` / `IOU_THRESHOLD`；
   - `RED_LAB` / `BLACK_LAB` 与 `ZONE_*` 滤波参数；
   - `EXCLUDE_TARGETS_IN_ZONE`（模式 1 是否排除场地内物料）；
   - `START_IN_ZONE_MODE` 调试开关（默认 0）。

辅助脚本：

- `black.py`：现场调试红/黑 LAB 阈值与滤波参数，可单独运行；
- `capture_dataset.py`：触摸抓拍并上传数据集；
- `hsv_tuner.py`：HSV 滑块调参并反算 LAB 阈值。

### 8.2 STM32F407VGT6

1. 使用 Keil MDK 打开 [`stm_control.uvprojx`](stm32_code/code/MDK-ARM/stm_control.uvprojx)；
2. 确认器件为 `STM32F407VGTx`，编译；
3. 使用 ST-LINK / DAP 烧录；
4. 若修改外设配置，用 STM32CubeMX 打开 [`stm_control.ioc`](stm32_code/code/stm_control.ioc) 重新生成代码（注意保留 `USER CODE` 区域；PA4 已在 ioc 中配置为 `Mode` 输入，PC0 为 `KEY` 上拉输入）。

编译依赖：

- STM32F4xx HAL Driver；
- `Function/` 与 `Hardware/` 下的自定义驱动；
- 需要把 `Function`、`Hardware` 加入 Keil 的 Include Paths（工程中已配置）。

---

## 9. 参数标定与调参

### 9.1 视觉阈值

| 文件 | 参数 | 作用 |
| --- | --- | --- |
| `config.py` | `CONFIDENCE_THRESHOLD` | 检测置信度 |
| `config.py` | `IOU_THRESHOLD` | NMS 重叠抑制 |
| `config.py` | `MAX_TARGETS` | 单帧上报上限 |
| `config.py` | `RED_LAB` / `RED_PIXELS_MIN` | 红垫 LAB 阈值与最小像素数 |
| `config.py` | `BLACK_LAB` / `BLACK_PIXELS_MIN` | 黑线 LAB 阈值与最小像素数 |
| `config.py` | `ZONE_MIN_HITS` / `ZONE_HOLD_MS` / `ZONE_SMOOTH` / `ZONE_MAX_JUMP_PX` | 场地模式时间滤波 |
| `config.py` | `ZONE_MIN_FILL` / `ZONE_MIN_FILL_BLACK` | 场地模式空间填充率滤波 |
| `config.py` | `EXCLUDE_TARGETS_IN_ZONE` / `ZONE_EXCLUDE_MARGIN_PX` | 模式 1 排除场地内物料 |
| `distance_calibration.json` | `classes.*.a` / `b` | 各类别测距反比模型系数 |

### 9.2 底盘标定

按顺序确认：

1. **轮子每圈实际行进距离**：`DRIVE_WHEEL_TRAVEL_PER_REV_MM = 280.0`（不要按轮径直接算）；
2. **轮距**：`DRIVE_TRACK_WIDTH_MM = 180.0`；
3. **电机安装方向**：`DRIVE_LEFT_FORWARD_DIRECTION` / `DRIVE_RIGHT_FORWARD_DIRECTION`；
4. **编码器方向**：`DRIVE_LEFT_ENCODER_FORWARD_SIGN` / `DRIVE_RIGHT_ENCODER_FORWARD_SIGN`；
5. **IMU 方向**：`DRIVE_IMU_TO_FIELD_SIGN`；
6. **PID**：可通过 VOFA+ 在线下发，或修改 `Car_drive.c` 默认值。

### 9.3 任务参数

主要宏位于 [`Menu.c`](stm32_code/code/Function/Menu.c)，夹爪姿态宏位于 [`Menu.h`](stm32_code/code/Function/Menu.h)，摄像头俯仰角度位于 [`main.h`](stm32_code/code/Core/Inc/main.h)：

| 类别 | 宏 | 说明 |
| --- | --- | --- |
| 目标窗口 | `MEMU_FIRST_GREEN_X_MIN/MAX` | 首轮 X 对准窗口 290~320 |
| 目标窗口 | `MEMU_SECONDARY_X_MIN/MAX` / `Y_MIN/MAX` | 后续轮副窗口 260~330 |
| 目标选择 | `MEMU_SELECT_CENTER_X` | 选目标 x 中心 320 |
| 目标选择 | `MEMU_GREEN_X_TIE_PX` | x 同档容差 20px |
| 目标选择 | `MEMU_ISOLATED_MIN_PX` | 孤立判定距离 80px |
| 目标选择 | `MEMU_FAIL_BLACKLIST_TTL_MS` | 失败黑名单 12s |
| 目标选择 | `MEMU_ADJUST_SETTLE_MS` | 调整后画面稳定窗口 100ms |
| 对准 | `MEMU_TARGET_ALIGN_INIT_PX_PER_DEG` | 初始 px/deg（10） |
| 对准 | `MEMU_TARGET_ALIGN_MIN/MAX_DEG` | 单步转角限制 2°~20° |

| 搜索 | `MEMU_SEARCH_SPIN_RPM` | 原地转圈搜索 -15 RPM（约 44.6°/s） |
| 搜索 | `MEMU_SEARCH_SPIN_MAX_MS` | 搜索超时 22000ms |
| 夹取 | `MEMU_CAPTURE_DISTANCE_SAMPLES` | 测距样本数 5 |
| 夹取 | `MEMU_CAPTURE_LONG_DISTANCE_MM` | 远距离预前进阈值 300mm |
| 夹取 | `MEMU_CAPTURE_FINAL_FORWARD_MM` | 无测距时固定前进 120mm |
| 夹取 | `MEMU_CAPTURE_DISTANCE_OFFSET_MM` | 测距前进补偿 0mm |
| 夹取 | `MEMU_CLAW_MOUTH_WIDTH_MM` / `MEMU_ISOLATE_MARGIN_MM` | 夹爪有效宽度 120mm / 余量 20mm |
| 夹取 | `MEMU_NEAR_ISOLATE_RETRY_MAX` | 不孤立最多重试 2 次 |
| 复检 | `MEMU_INSPECTION_BACKOFF_MM` | 合爪后先夹紧后退 100mm，再低头复检 |
| 复检 | `MEMU_INSPECTION_MAX_FRAMES` | 最多复检 10 帧 |
| 复检 | `MEMU_INSPECTION_REQUIRED_FRAMES` | 需要连续 5 帧通过 |
| 复检 | `MEMU_INSPECTION_DELAY_MS` | 合爪后再延时 200ms 排空旧帧，只取之后新帧 |
| 恢复 | `MEMU_REJECT_BACKWARD_MM` / `MEMU_REJECT_KNOCK_MM` | 后退 100mm / 前撞 150mm |
| 蓝色 | `MEMU_BLUE_NEAR_PX` / `MEMU_BLUE_KNOCK_MAX` | 贴近 60px / 每轮最多 3 次 |
| 蓝色 | `MEMU_BLUE_KNOCK_MIN_FORWARD_MM` / `MAX_FORWARD_MM` | 前撞距离 80~400mm |
| 蓝色 | `MEMU_BLUE_KNOCK_MIN_Y` / `MEMU_BLUE_KNOCK_DEFAULT_MM` | y≥240 / 无测距前进 150mm |
| 投放 | `MEMU_FIELD_PLACE1_X/Y_MM` | 区域1 校准坐标 (1450,600) |
| 投放 | `MEMU_FIELD_PLACE2_X/Y_MM` | 区域2 校准坐标 (1750,600) |
| 投放 | `MEMU_FIELD_CRUISE_RPM` | 场地阶段固定直线速度 80 RPM |
| 投放 | `MEMU_FIELD_APPROACH_RPM` | 视觉靠近基准速度 60 RPM |
| 投放 | `MEMU_FIELD_STEER_GAIN_RPM_PER_PX` / `MEMU_FIELD_STEER_MAX_RPM` | 单一视觉差速增益 0.10 RPM/px，纠偏限幅 ±10 RPM |
| 投放 | `MEMU_FIELD_BLACK_X_FILTER_ALPHA` | 黑线 x 一阶低通系数 0.35，越小越平滑但滞后越大 |
| 投放 | `MEMU_FIELD_ALIGN_Y_MIN` | 远距离靠近停车阈值 y≥200，随后进入 ALIGN_X |
| 投放 | `MEMU_FIELD_APPROACH_Y_FILTER_ALPHA` | 靠近 y 一阶低通系数 0.35 |
| 投放 | `MEMU_FIELD_APPROACH_Y_WINDOW_SIZE` | 低通后每 5 个 y 去掉最大/最小，剩余 3 个取均值 |
| 投放 | `MEMU_FIELD_APPROACH_Y_CONFIRM_FRAMES` | 滤波后 y 连续 3 帧达到阈值才停车 |
| 投放 | `MEMU_FIELD_ALIGN_TOL_PX` | ALIGN_X 黑线 x 容差 20px |
| 投放 | `MEMU_FIELD_ALIGN_LEFT_HEADING_DEG` / `RIGHT_HEADING_DEG` | 黑线在左转到180°，在右转到0° |
| 投放 | `MEMU_FIELD_ALIGN_SHIFT_MM_PER_PX` | 黑线偏差像素→横移距离比例，当前 1.1 mm/px |
| 投放 | `MEMU_FIELD_ALIGN_STOP_SETTLE_MS` | 每次回到-90°后等待画面稳定 200ms |
| 投放 | `MEMU_FIELD_BLACK_WAIT_MS` | 切场地模式后等待黑线数据的宽限时间 500ms |
| 投放 | `MEMU_FIELD_ODOM_APPROACH_Y_MM` | 无黑线时里程计靠近目标 y=800（x 取选中投放区） |
| 投放 | `MEMU_FIELD_DELIVER_LEFT_HEADING_DEG` / `RIGHT_HEADING_DEG` | 绿/黑目标 0°，橙目标 180° |
| 投放 | `MEMU_FIELD_DELIVER_STRAIGHT1_MM` / `STRAIGHT2_MM` / `PUSH_MM` | 第一段直行 120mm / 第二段 100mm / 抬推台后推进 80mm |
| 投放 | `MEMU_FIELD_BACK_OFF_MM` | 后退 150mm |
| 投放 | `MEMU_FIELD_RETREAT_MM` | 撤离 200mm |
| 舵机稳定 | `MEMU_SERVO_SETTLE_MS` | 夹爪/镜头动作等待 500ms（正常流程） |
| 夹爪姿态 | `MEMU_CLAW_CLOSE_DEG` | 合爪 50° |
| 夹爪姿态 | `MEMU_CLAW_OPEN_GREEN_DEG` | 抓取绿色物料姿态 40° |
| 夹爪姿态 | `MEMU_CLAW_OPEN_ORANGE_DEG` | 抓取橙色物料姿态 35° |
| 夹爪姿态 | `MEMU_CLAW_OPEN_BIG_DEG` | 大开姿态 25°（复检失败、投放释放） |
| 俯仰角度 | `MAIN_CAMERA_Y_SEARCH/INSPECTION/FIELD_DEG` | 70° / 45° / 70° |

> 导航位置稳定、复检失败动作组里大开爪/合爪后的等待时间，当前直接写为 `200ms`（未使用宏定义）。

### 9.4 舵机

| 编号 | 定时器/通道 | 功能 | 初始角 | 常用角 |
| --- | --- | --- | --- | --- |
| 1 | TIM3_CH1 / PA6 | 摄像头俯仰 | 70° | 搜索 70°，复检 45°，场地 70° |
| 2 | TIM1_CH3 / PE13 | 夹爪（单舵机 + 连杆同步两片爪） | 50° | 合爪 50°，抓绿 40°，抓橙 35°，大开 25° |
| 3 | TIM1_CH4 / PE14 | 前面推台 | 90° | 90° 默认铲刀贴地；120° 抬起 |

PWM 脉宽范围 `500~2500us` 对应 `0~180°`。`servo.c` 还提供 `Servo_Task()` 斜坡平滑接口，当前主循环直接使用 `Servo_SetAngle()`。

- 夹爪四个姿态宏定义在 [`Menu.h`](stm32_code/code/Function/Menu.h) 的 `MEMU_CLAW_*`；现场实测后直接改这里的角度。
- 前面推台两个状态角度在 [`main.h`](stm32_code/code/Core/Inc/main.h)：`MAIN_PUSHER_DOWN_DEG = 90°`、`MAIN_PUSHER_UP_DEG = 120°`；舵机编号 `MAIN_PUSHER_SERVO_INDEX = 3`。
- 推台动作：上电等待 PC0 时默认 90°，按下 PC0 前往中心前抬到 120°，到达中心后放回 90°；到达投放区时抬到 120°，撤离并开始下一轮前放回 90°。
- `MAIN_CAMERA_Y_SMASH_DEG = 60°` 宏保留但正式流程不再使用（撞散动作已取消）。

---

## 10. 调试与故障排查

| 现象 | 排查方向 |
| --- | --- |
| 视觉端没有帧发出 | 检查 `UART_DEVICE`、A21/A22 引脚复用、TX/RX 是否交叉、共地、波特率 |
| STM32 收不到视觉帧 | 检查 USART3 PB10/PB11、DMA 配置、`CAM_RxErrorCount` / `CAM_InvalidFrameCount` |
| 模式不切换 | 确认 STM32 发送了 `WULIAO` / `CHANGDI`；视觉端命令解析器会忽略大小写 |
| 场地颜色切换无效果 | 确认 PA4 电平与接线；确认等待 PC0 期间摄像头已收到 `RED`/`BLUE`；若摄像头启动慢会自动重发 |
| 上电后小车不动 | 这是正常现象，需要先根据 PA4 选择场地并按下 PC0 才开始前往场地中心 |
| 目标类型对不上 | 检查模型标签顺序必须为 `ordinary_supply, core_supply, casualty, hazard`；`CLASS_TYPES=(1,3,2,4)` |
| 测距明显偏大/偏小 | 重新标定 `distance_calibration.json` 的 `a/b`，或修改 `MEMU_CAPTURE_DISTANCE_OFFSET_MM` |
| 电机只响不转 | 检查电机地址、是否使能、`0x6B` 帧尾、供电与共地 |
| 行驶距离偏大/偏小 | 确认使用实测值 `DRIVE_WHEEL_TRAVEL_PER_REV_MM=220`，不要按 70mm 轮径直接计算 |
| 航向越走越偏 | 检查 `DRIVE_IMU_TO_FIELD_SIGN`、IMU 零点、编码器方向 |
| 原地转向画弧 | 停车指令已使用最大减速度；检查左右电机方向/编码器符号是否一致 |
| 视觉靠近提前结束 | 检查 `MEMU_FIELD_ALIGN_Y_MIN`、y 低通/5点滤波参数和黑线数据来源 |
| 夹取时识别到别的物资 | 抓取期间画面应被 `g_capture_frame_lock` 冻结；抓取前已用近距离孤立度检查，复检失败会执行大开爪/后退/前撞动作组 |
| 夹爪角度不对/夹不稳 | 修改 `Menu.h` 的 `MEMU_CLAW_*`；确认单舵机连杆方向和 500ms 稳定时间 |
| 第 3 轮起仍不抓黑色 | 确认已完成至少 2 次投放（`g_delivered_count >= 2`）且黑色目标在副窗口 `X/Y 260~330` 内 |
| 第 2 轮抓不到橙色 | 第 2 轮副窗口要求纯橙，窗口内混入绿/黑/蓝会判不可抓 |
| 场地模式一直输出 `(0)` | 检查画面是否有红垫、黑线是否落在红垫外扩 15% 内、`BLACK_LAB` 阈值与 `ZONE_MIN_HITS` |
| 物料在场地内不识别 | `EXCLUDE_TARGETS_IN_ZONE = 1` 会排除红垫/黑线区域（外扩 20px）内的目标，调参时可设为 0 |
| 左右投放区选反 | 确认黑线中心 x 将红垫正确分成左右；橙色应命中 `t=12`，绿/黑命中 `t=11` |
| 抓取总把旁边物料带进来 | 检查 `MEMU_CLAW_MOUTH_WIDTH_MM`、`MEMU_ISOLATE_MARGIN_MM` 与 `MEMU_NEAR_ISOLATE_RETRY_MAX` 参数 |

调试建议：

1. 先用 VOFA+ 观察航向误差、距离误差、左右轮 RPM；
2. 单步测试 `Go_mm` / `Drive_TurnContinuous` / `Drive_SpinContinuous`，确认底盘方向；
3. 再测试视觉帧解析：在 PC 串口助手接 USART3 RX，确认目标帧/场地帧格式；
4. 单独运行 `black.py` 验证红/黑阈值与滤波效果；
5. 最后跑完整 `MEMU_Run` 流程。

---

## 11. 已知注意事项

- 复检失败执行“大开爪 → 后退 100mm → 合爪 → 前进 150mm 撞一下”；复检失败记黑名单后回 `SEARCH`；
- 成簇撞散（SMASH）已取消：没有 `RESCUE_SMASH_*` 状态，也不再使用 `MEMU_SMASH_*` 宏；
- 蓝色始终不作为抓取目标；蓝色撞开只与“本轮允许的物料类型”配对；
- 第 1 轮只抓一个绿色，第 2 轮只抓橙色，第 3 轮起允许绿色/橙色/黑色且橙色优先；单次从物料到投放区的搬运最多携带一个橙色（复检整帧出现多个橙色判失败），后续趟仍可继续按橙色优先选择；
- STM32 上电停车并等待 PC0 启动：PA4 低电平选择红色场地（`RED`）、高电平选择蓝色场地（`BLUE`），等待期间保持 `CHANGDI` 场地模式并让摄像头持续输出场地数据，按下 PC0 后才发送 `WULIAO` 并前往场地中心；当前 MaixCAM2 已支持解析 `WULIAO` / `CHANGDI` / `RED` / `BLUE`；
- `START_IN_ZONE_MODE` 默认 `0`；仅上板调试场地模式时改为 `1`；
- 当前 `CHANGDI` 模式使用红垫+黑线 LAB 阈值与滤波，不加载 `changdi_yolo11` 场地模型；
- 场地帧支持 `t=11/12` 同时输出左右两块，也兼容旧版 `(2,x,y,0)` 黑线帧；STM32 优先用黑线中心 x 做差速视觉纠偏，旧帧 y 参与减速/到位判定，黑线缺失时回退用选中投放区的 `x/y`；
- `maixcam2_code/readme.md` 仅记录上传路径，不是功能代码；
- `maixcam2_code/maixcam2/dist/`、`__pycache__/`、`.vscode/` 为打包/本机缓存，提交前可按需忽略；
- 修改 CubeMX 生成代码时，只在 `USER CODE BEGIN/END` 区域内添加逻辑，避免重新生成被覆盖；
- Keil 工程文件 `stm_control.uvoptx`、`stm_control.uvguix.*` 属于本机调试配置，提交前可按需忽略。

---

## 11. 无线串口上位机与状态遥测

- STM32 通过 USART1（PA9/PA10，115200）每 50ms 发送一帧 CSV 遥测；
- 无线串口模块 TX/RX 与 USART1 交叉连接并共地；
- 遥测包含救援状态、底盘状态、位姿、航向角速度、视觉目标、黑线 x/y、y 低通/5点滤波输出、轮速、归中阶段、抓取类型等；
- 上位机程序位于 `tools/upper_computer/host_app.py`，依赖 `pyserial`；
- 上位机保存 `logs/raw_*.log` 和 `logs/data_*.csv`，CSV 可直接发来分析。

运行：

```powershell
pip install -r tools/upper_computer/requirements.txt
python tools/upper_computer/host_app.py
```

详细接线、字段说明和状态编号见 `tools/upper_computer/README.md`。

---

## 12. 许可与致谢

本项目用于工创赛智能救援赛项学习与参赛。电机驱动部分基于张大头 Emm_V5 官方例程，IMU 驱动基于 CY-Z/LK-IMU 协议实现。使用前请确认各硬件模块的供电、电平与通信参数一致。
