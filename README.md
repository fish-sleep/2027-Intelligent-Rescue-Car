# 工创智能救援 · MaixCAM2 + STM32F407VGT6

> 面向 2027 工创赛智能救援赛项的完整工程：MaixCAM2 负责视觉识别与测距，STM32F407VGT6 负责底盘导航、机械框/云台控制与救援任务状态机。

---

## 1. 项目概述

本工程由两个相互配合的子工程组成：

| 子工程 | 平台 | 主要职责 |
| --- | --- | --- |
| [`maixcam2_code/maixcam2`](maixcam2_code/maixcam2) | MaixCAM2（MaixPy） | YOLO11 四分类目标检测、红色投放区色块识别、基于检测框高度的测距、UART ASCII 协议收发 |
| [`stm32_code/code`](stm32_code/code) | STM32F407VGT6（HAL + Keil MDK） | 两轮差速底盘、Emm_V5 闭环步进电机、ICM/串口 IMU、两路舵机、救援/投放全流程状态机、VOFA+ 调参 |

整体目标：

1. 小车从起点前往场地中心，原地旋转一圈并动作机械框；
2. 视觉搜索物资/伤员/危险品，横向对准后按测距前进，用机械框框取；
3. 摄像头低头复检框内物资，判定“普通/核心/伤员”类别；
4. 切换场地识别模式，导航至对应投放点；
5. 视觉伺服接近紫色投放区，开框、推进、后退、闭框、撤离；
6. 回到目标识别模式，继续下一轮任务；遇到蓝色危险品时执行避让。

---

## 2. 系统架构

```mermaid
flowchart LR
  subgraph V["MaixCAM2 视觉端"]
    CAM["摄像头 640×480"]
    YOLO["YOLO11 目标检测"]
    BLOB["LAB 红色色块识别"]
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
  end

  ENC -- "USART3 115200 目标/场地帧" --> VISION
  VISION --> FSM
  FSM --> NAV --> MOTOR
  FSM --> SERVO
  IMU --> NAV
  FSM -- "WULIAO / CHANGDI 模式命令" --> ENC
```

### 2.1 硬件连接与串口分配

| STM32 外设 | 引脚 | 波特率 | 连接对象 | 用途 |
| --- | --- | --- | --- | --- |
| USART1 | PA9 / PA10 | 115200 | PC / VOFA+ | 上传航向误差、距离误差、航向、左右轮 RPM；接收 PID 参数 |
| USART2 | PA2 / PA3 | 115200 | CY-Z（QMM01）IMU | 航向角遥测 |
| USART3 | PB10 / PB11 | 115200 | MaixCAM2 UART4 | DMA + 空闲中断接收视觉帧，发送 `WULIAO` / `CHANGDI` |
| UART4 | PA0 / PA1 | 115200 | 左轮 Emm_V5 | 速度指令、位置查询与反馈 |
| UART5 | PC12 / PD2 | 115200 | 右轮 Emm_V5 | 速度指令、位置查询与反馈 |
| TIM3_CH1 | PA6 | 50Hz PWM | 1 号舵机 | 摄像头俯仰（搜索 60° / 复检 40°） |
| TIM1_CH3 | PE13 | 50Hz PWM | 2 号舵机 | 机械框（抬起 0° / 闭合 50°） |

> MaixCAM2 侧：UART4 TX = `A21`，RX = `A22`，需要与 STM32 的 USART3 **交叉接线**：
> `A21 → PB11(USART3_RX)`，`A22 ← PB10(USART3_TX)`，共地。

---

## 3. 目录结构

```text
工创智能救援/
├─ README.md                        # 本文件
├─ maixcam2_code/
│  ├─ 1.md                          # 上传路径备注
│  └─ maixcam2/
│     ├─ app.yaml                   # MaixCAM2 应用清单（rescue_detector v1.2.5）
│     ├─ main.py                    # 程序入口，调用 rescue_detector_uart.main()
│     ├─ rescue_detector_uart.py    # 主循环、YOLO11 原始解码、模式切换、串口发送
│     ├─ protocol.py                # ASCII 帧编解码、命令解析器
│     ├─ config.py                  # 阈值、串口、模型路径、LAB 阈值
│     ├─ distance.py                # 基于检测框高度的测距
│     ├─ distance_calibration.json  # 测距标定系数 a / b
│     ├─ capture_dataset.py         # 触摸抓拍数据集并上传
│     ├─ hsv_tuner.py               # HSV/LAB 阈值调试工具
│     ├─ wifi_setup.py              # Wi-Fi 配网脚本
│     └─ models/
│        ├─ target_yolo11.mud       # 四分类目标模型
│        ├─ target_yolo11_npu.axmodel
│        ├─ target_yolo11_vnpu.axmodel
│        └─ changdi_yolo11*.axmodel # 场地模型（当前投放流程未使用）
└─ stm32_code/
   └─ code/
      ├─ stm_control.ioc            # STM32CubeMX 工程
      ├─ Core/                      # HAL 初始化、时钟、中断、DMA
      ├─ Function/
      │  ├─ Car_drive.c/.h          # 底盘导航、里程计、PID、电机协议
      │  └─ Menu.c/.h               # 救援任务状态机（MEMU）
      ├─ Hardware/
      │  ├─ CAM.c/.h                # 视觉串口帧解析
      │  ├─ Emm_V5.c/.h             # 张大头 Emm_V5 步进电机驱动
      │  ├─ LK_IMU*.c/.h            # CY-Z / LK-IMU 串口 IMU 驱动
      │  └─ servo.c/.h              # 两路舵机控制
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
(t,x,y,line)\r\n       ; t=1 紫色/红色投放区，t=2 黑色边界
(0)\r\n                ; 未检测到投放区
```

当前 STM32 投放流程只使用 `t=1` 的紫色坐标，`line` 暂未参与控制。

### 4.3 STM32 → 视觉：模式命令

| 命令 | 含义 |
| --- | --- |
| `WULIAO` | 进入目标检测模式（YOLO11 四分类） |
| `CHANGDI` | 进入场地模式（当前实现为 LAB 红色色块识别） |

命令为原始 ASCII，**不带换行**；MaixCAM2 侧解析器可处理拆包/粘连，并忽略大小写。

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
  F -- "1" --> G["开机进入模式 2：红色色块"]
  F -- "0" --> H["开机进入模式 1：目标检测"]
  G --> I["打开相机与显示屏"]
  H --> I
  I --> J["主循环开始"]
  J --> K["读取串口，解析 WULIAO / CHANGDI"]
  K --> L["cam.read() 获取一帧"]
  L --> M{"当前模式"}
  M -- "模式 1" --> N["detect_targets：YOLO 推理 + NMS + 测距 + 画框"]
  M -- "模式 2" --> O["detect_red_zone：LAB 阈值 + find_blobs 取最大红块"]
  N --> P["encode_frame 生成目标帧"]
  O --> Q["encode_zone_frame 生成场地帧"]
  P --> R["左上角绘制模式号"]
  Q --> R
  R --> S["serial.write 每帧发送"]
  S --> T["限频 1Hz 打印 + screen.show"]
  T --> U{"app.need_exit()"}
  U -- "否" --> J
  U -- "是" --> V["退出"]
```

> `rescue_detector_uart.py` 中 `START_IN_ZONE_MODE = 1` 是调试开关。正式比赛建议改为 `0`，让视觉端默认处于目标检测模式；STM32 初始化时会发送 `WULIAO`，通常也会自动纠正。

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

### 5.3 测距原理

[`distance.py`](maixcam2_code/maixcam2/distance.py) 优先使用标定文件中的线性反比模型：

```text
distance_mm = a / bbox_height_px + b
```

[`distance_calibration.json`](maixcam2_code/maixcam2/distance_calibration.json) 当前系数：

```json
{ "a": 28340.0923, "b": 68.8806 }
```

- 标定文件缺失或某类别无系数时，退回针孔模型：`距离 = 708.5 × 物理高度 / 框高`；
- 物资假定高度 40mm；
- 结果限制在 `0~65535`，`0` 表示未知；
- 测距只用于“框取前前进多少”，不参与场地坐标定位。

### 5.4 模式 2：红色投放区识别

当前 `CHANGDI` 模式**不加载场地模型**，直接用 LAB 阈值找红色/紫色块：

```python
RED_LAB = (0, 80, 40, 80, 10, 80)  # Lmin,Lmax,Amin,Amax,Bmin,Bmax
RED_PIXELS_MIN = 300               # 最少像素数
```

流程：全画面 `find_blobs` → 相邻块合并 → 取像素最多的块 → 输出中心点 `(1,x,y,0)`；无红块输出 `(0)`。

---

## 6. STM32 控制端逻辑

### 6.1 上电初始化

```mermaid
flowchart TD
  A["HAL_Init + SystemClock 168MHz"] --> B["GPIO / DMA / UART4 / UART5 / USART1 / USART2 / USART3 / TIM1 / TIM3"]
  B --> C["启动 USART1 单字节中断接收（VOFA+）"]
  C --> D["CAM_Init：USART3 DMA + 空闲中断"]
  D --> E["Servo_Init：摄像头 60°，机械框 50°"]
  E --> F["CYZ_Init + CYZ_ZeroAngle：IMU 初始化与归零"]
  F --> G["Drive_Init：电机使能 + 首次位置查询"]
  G --> H["Drive_SetPose(0,0,90°)"]
  H --> I["MEMU_Init：发送 WULIAO，状态置 WAIT_START_CENTER"]
  I --> J["Drive_GoTo_Angle(1500,1500, r0=45°, 前进, r1=45°)"]
  J --> K{"Drive 状态 = ARRIVED"}
  K -- "否" --> L["Drive_Update + 1ms"]
  L --> K
  K -- "是" --> M["Drive_TurnContinuous(360°) 原地连续旋转"]
  M --> N{"旋转完成"}
  N -- "否" --> O["Drive_Update + 1ms"]
  O --> N
  N -- "是" --> P["机械框 0° 保持 200ms → 55°"]
  P --> Q["进入主循环"]
  Q --> R["Drive_Update() 底盘任务"]
  R --> S["MEMU_Run() 救援任务"]
  S --> T["每 20ms VOFA_Upload()"]
  T --> R
```

> 上电中心动作由 [`main.c`](stm32_code/code/Core/Src/main.c) 的 `MAIN_START_CENTER_ENABLE` 控制，坐标/角度均由宏定义。
> `MEMU_Init()` 在发送 `WULIAO` 后，到达中心时会把机械框设为 50°。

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
| `DRIVE_MAX_FORWARD_RPM` | 80 | 最大前进转速 |
| `DRIVE_MIN_FORWARD_RPM` | 18 | 最小前进转速 |
| `DRIVE_MAX_TURN_RPM` | 45 | 原地转向最大转速 |
| `DRIVE_MIN_TURN_RPM` | 8 | 原地转向最小转速 |
| `DRIVE_CONTINUOUS_TURN_RPM` | 30 | 连续旋转转速 |
| `DRIVE_HEADING_KP_DEFAULT` | 0.70 | 航向 P |
| `DRIVE_HEADING_KD_DEFAULT` | 0.28 | 航向 D |
| `DRIVE_DISTANCE_KP_DEFAULT` | 1.0 | 距离 P |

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
  SETTLING_AT_TARGET --> ALIGNING_TO_PATH: 停稳 350ms 后位置超差
  SETTLING_AT_TARGET --> ALIGNING_FINAL_HEADING: 停稳且位置合格
  ALIGNING_FINAL_HEADING --> VERIFYING_ARRIVAL: 航向误差小于 2°
  VERIFYING_ARRIVAL --> ALIGNING_TO_PATH: 位置超差
  VERIFYING_ARRIVAL --> ALIGNING_FINAL_HEADING: 角度超差
  VERIFYING_ARRIVAL --> ARRIVED: 停稳 350ms 后复检通过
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
  B --> C["机械框 50° + 等待 500ms"]
  C --> D["SEARCH / TRACKING 搜索目标"]
  D --> E{"START_FLAG"}
  E -- "0 首轮" --> F["只接受绿色目标<br/>对准窗口 X 290~320，Y 250~350"]
  E -- "1 后续轮" --> G["副窗口 X 260~330，Y 260~330<br/>允许组合：仅橙 / 仅绿 / 仅黑 / 绿+黑<br/>蓝色优先避让"]
  F --> H{"画面中存在可框目标"}
  G --> H
  H -- "否" --> I["左转 15°，边转边看"]
  I --> D
  H -- "是" --> J["首轮：横向对准<br/>后续轮：直接进入测距采样"]
  J --> K["停车采样测距，去极值取平均"]
  K --> L["抓取：开框 → 按测距前进 → 闭框"]
  L --> M["摄像头降到 40°，停稳后复检"]
  M --> N{"10 帧内成功 ≥ 3 帧"}
  N -- "否" --> O["开框，后退 200mm，恢复搜索"]
  O --> D
  N -- "是" --> P["橙色成功帧过半 → 伤员<br/>否则普通/核心物资"]
  P --> Q["发送 CHANGDI，切换场地模式"]
  Q --> R["导航到投放点<br/>伤员 → (1750,600)<br/>普通/核心 → (1450,600)"]
  R --> S["摆正航向 -90°"]
  S --> T["视觉伺服接近紫色投放区"]
  T --> U["开框 → 前进 50mm → 后退 150mm<br/>→ 闭框 → 后退 400mm"]
  U --> V["发送 WULIAO，恢复目标模式"]
  V --> W["摄像头 60°，机械框 25°，转向 90°"]
  W --> X["START_FLAG = 1"]
  X --> D
```

> `START_FLAG` 在第一次投放“推进 50mm”到达后置 1；首轮只抓绿色，后续轮允许橙色/绿色/黑色组合。

### 6.5 搜索与横向对准

首轮目标选择（[`MEMU_FindBestGreenTarget`](stm32_code/code/Function/Menu.c)）：

- 只从绿色目标中选；
- 优先选择落在纵向带 `Y 220~310` 的目标；
- 多个绿色时，优先选择 X 已在 `290~320` 的；否则选离该区间最近的；
- 若所有绿色 Y 差不超过 40 像素，则选择 X 最小者，并固定先向右调整。

横向对准使用**在线标定**的 `px/deg`：

```text
step_deg = (目标X - 305) / k
```

- 初始 `k = 10 px/deg`；
- 每转一步，用“转过角度”和“目标像素位移”反推真实 `k`，再做 0.5 滑动平均；
- 步长限制在 `2°~20°`；
- `|目标X-305| ≤ 15` 即进入测距采样。

```mermaid
flowchart TD
  A["检出首个可框目标"] --> B{"START_FLAG = 0"}
  B -- "是" --> C["MEMU_AdjustToGreenTarget：计算 X 偏差"]
  C --> D["用在线标定 k 换算转角，限制 2°~20°"]
  D --> E["Go_mm 0mm 相对转向"]
  E --> F["WAIT_TARGET_ADJUST 等车停稳"]
  F --> G["用新帧重新判断"]
  G --> C
  C --> H{"目标 X 在 290~320"}
  H -- "是" --> I["MEMU_BeginDistanceSampling"]
  B -- "否" --> I
  I --> J["停车，记录目标类型与位置"]
  J --> K["WAIT_CAPTURE_DISTANCE 连续采样"]
```

### 6.6 测距采样与抓取

```mermaid
flowchart TD
  A["开始测距采样"] --> B["最多采集 5 个有效样本 / 30 帧"]
  B --> C["同类型且离采样点最近的目标作为样本"]
  C --> D["排序后去掉最大值和最小值，剩余取平均"]
  D --> E{"平均距离 > 600mm 且本轮未预前进"}
  E -- "是" --> F["机械框保持闭合，直线前进 (距离 - 600)mm"]
  F --> G["到达后清空样本，重新采样"]
  G --> B
  E -- "否" --> H["开框到 0°，等 500ms"]
  H --> I["按平均距离前进"]
  I --> J["闭框到 50°，等 500ms"]
  J --> K["摄像头降到 40°，等 500ms"]
  K --> L["解锁画面，进入复检"]
```

要点：

- 无有效测距时退回固定前进量 `MEMU_CAPTURE_FINAL_FORWARD_MM = 150mm`；
- `MEMU_CAPTURE_DISTANCE_OFFSET_MM = 0`，可按车模机械框厚度补偿；
- 抓取期间 `g_capture_frame_lock = 1` 冻结画面解析，避免识别到其他物资；
- 远距离预前进每次抓取只做一次，在撤离阶段重新允许。

### 6.7 复检与失败回退

```mermaid
flowchart TD
  A["摄像头 40° 停稳，开始复检"] --> B["累计新帧，最多 10 帧"]
  B --> C{"本帧通过"}
  C -- "首轮" --> D["窗口内恰好 1 个目标且为绿色"]
  C -- "后续轮" --> E["窗口内为允许组合，且整帧无蓝色"]
  D --> F{"通过"}
  E --> F
  F -- "是" --> G["成功帧 +1；若含橙色，橙色成功帧 +1"]
  F -- "否" --> H["继续"]
  G --> I{"成功帧 ≥ 3"}
  H --> I
  I -- "是" --> J["橙色成功帧 > 成功帧/2 → 伤员<br/>否则普通/核心"]
  J --> K["发 CHANGDI，进入投放"]
  I -- "否" --> L{"已处理 10 帧"}
  L -- "否" --> B
  L -- "是" --> M["开框 0°，等 500ms，后退 200mm"]
  M --> N["机械框恢复 15°/40°，摄像头回 60°"]
  N --> O{"复检时蓝色位于非蓝色上方"}
  O -- "是" --> P["前进 180mm，左转 50°"]
  O -- "否" --> Q["回到 SEARCH"]
  P --> Q
```

### 6.8 投放区导航与投放

```mermaid
flowchart TD
  A["发 CHANGDI，切到 (t,x,y,line) 帧"] --> B["设定投放点<br/>伤员 → 地点 2 (1750,600)<br/>其他 → 地点 1 (1450,600)"]
  B --> C["按当前坐标到投放点的方位角 Drive_GoTo_Angle"]
  C --> D["到达后 Go_mm(0, -90°) 摆正车身"]
  D --> E["FIELD_APPROACH：机械框闭合，视觉伺服"]
  E --> F["紫框 X 与画面中线 320 比较<br/>死区 12px，增益 0.30 RPM/px，上限 30"]
  F --> G{"紫框 Y ≥ 330"}
  G -- "否" --> H{"超过 6s"}
  H -- "是" --> I["停车 + ERROR"]
  H -- "否" --> J["继续前进：Y≥280 时由 50 RPM 降到 25 RPM"]
  J --> E
  G -- "是" --> K["停车，开框 0°，等 500ms"]
  K --> L["沿当前航向前进 50mm 推进物资"]
  L --> M["START_FLAG = 1"]
  M --> N["后退 150mm 离开投放点"]
  N --> O["闭框 50°"]
  O --> P["后退 400mm 撤离"]
  P --> Q["发 WULIAO，恢复目标模式"]
  Q --> R["摄像头 60°，机械框 25°"]
  R --> S["Go_mm(0, 90°) 转到下一轮起始航向"]
  S --> T["丢弃旧帧，回到 SEARCH"]
```

### 6.9 蓝色危险品避让

后续轮搜索时，如果蓝色目标**最靠近车**（且没有更靠下的非蓝色目标），执行整套避让：

```mermaid
flowchart TD
  A["副窗口中检测到主导蓝色目标"] --> B["前进 200mm"]
  B --> C{"蓝块 X > 330"}
  C -- "是" --> D["第一次左转 -50°"]
  C -- "否" --> E["第一次右转 +50°"]
  D --> F["后退 200mm"]
  E --> F
  F --> G["反向转回 50°"]
  G --> H["再后退 200mm"]
  H --> I["丢弃旧帧，回到 SEARCH"]
```

---

## 7. 时序概览

```mermaid
sequenceDiagram
  participant STM32 as STM32F407
  participant CAM as MaixCAM2
  participant MOTOR as Emm_V5 电机
  participant IMU as CY-Z IMU

  STM32->>CAM: "WULIAO"
  CAM-->>STM32: 目标帧 (n,t,x,y,d,...) 每帧
  STM32->>MOTOR: 0xF6 速度指令 每 20ms
  MOTOR-->>STM32: 0x36 位置反馈
  IMU-->>STM32: 航向角遥测
  Note over STM32: 搜索、对准、测距、框取、复检
  STM32->>CAM: "CHANGDI"
  CAM-->>STM32: 场地帧 (t,x,y,line)
  Note over STM32: 导航、视觉伺服、投放
  STM32->>CAM: "WULIAO"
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
   - `START_IN_ZONE_MODE` 调试开关。

辅助脚本：

- `capture_dataset.py`：触摸抓拍并上传数据集；
- `hsv_tuner.py`：HSV 滑块调参并反算 LAB 阈值；
- `wifi_setup.py`：连接指定 Wi-Fi（密码已清除，需要自行填写）。

### 8.2 STM32F407VGT6

1. 使用 Keil MDK 打开 [`stm_control.uvprojx`](stm32_code/code/MDK-ARM/stm_control.uvprojx)；
2. 确认器件为 `STM32F407VGTx`，编译；
3. 使用 ST-LINK / DAP 烧录；
4. 若修改外设配置，用 STM32CubeMX 打开 [`stm_control.ioc`](stm32_code/code/stm_control.ioc) 重新生成代码（注意保留 `USER CODE` 区域）。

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
| `config.py` | `RED_LAB` | 红色/紫色色块 LAB 阈值 |
| `config.py` | `RED_PIXELS_MIN` | 红块最小像素数 |
| `distance_calibration.json` | `a` / `b` | 测距反比模型系数 |

### 9.2 底盘标定

按顺序确认：

1. **轮子每圈实际行进距离**：`DRIVE_WHEEL_TRAVEL_PER_REV_MM = 280.0`（不要按轮径直接算）；
2. **轮距**：`DRIVE_TRACK_WIDTH_MM = 180.0`；
3. **电机安装方向**：`DRIVE_LEFT_FORWARD_DIRECTION` / `DRIVE_RIGHT_FORWARD_DIRECTION`；
4. **编码器方向**：`DRIVE_LEFT_ENCODER_FORWARD_SIGN` / `DRIVE_RIGHT_ENCODER_FORWARD_SIGN`；
5. **IMU 方向**：`DRIVE_IMU_TO_FIELD_SIGN`；
6. **PID**：可通过 VOFA+ 在线下发，或修改 `Car_drive.c` 默认值。

### 9.3 任务参数

主要宏位于 [`Menu.c`](stm32_code/code/Function/Menu.c)：

| 类别 | 宏 | 说明 |
| --- | --- | --- |
| 目标窗口 | `MEMU_FIRST_GREEN_X_MIN/MAX` | 首轮 X 对准窗口 290~320 |
| 目标窗口 | `MEMU_SECONDARY_X_MIN/MAX` | 后续轮副窗口 260~330 |
| 对准 | `MEMU_TARGET_ALIGN_INIT_PX_PER_DEG` | 初始 px/deg |
| 对准 | `MEMU_TARGET_ALIGN_MIN/MAX_DEG` | 单步转角限制 |
| 抓取 | `MEMU_CAPTURE_DISTANCE_SAMPLES` | 测距样本数 5 |
| 抓取 | `MEMU_CAPTURE_LONG_DISTANCE_MM` | 远距离预前进阈值 600mm |
| 抓取 | `MEMU_CAPTURE_FINAL_FORWARD_MM` | 无测距时固定前进 150mm |
| 复检 | `MEMU_INSPECTION_MAX_FRAMES` | 最多复检 10 帧 |
| 复检 | `MEMU_INSPECTION_REQUIRED_FRAMES` | 需要 3 帧通过 |
| 投放 | `MEMU_FIELD_PLACE1_X/Y_MM` | 地点 1 (1450,600) |
| 投放 | `MEMU_FIELD_PLACE2_X/Y_MM` | 地点 2 (1750,600) |
| 投放 | `MEMU_FIELD_PURPLE_Y_MIN` | 紫框到位判据 y≥330 |
| 投放 | `MEMU_FIELD_APPROACH_TIMEOUT_MS` | 视觉伺服超时 6s |
| 投放 | `MEMU_FIELD_PUSH_FORWARD_MM` | 推进 50mm |
| 投放 | `MEMU_FIELD_BACK_OFF_MM` | 后退 150mm |
| 投放 | `MEMU_FIELD_RETREAT_MM` | 撤离 400mm |

### 9.4 舵机

| 编号 | 定时器/通道 | 功能 | 初始角 | 常用角 |
| --- | --- | --- | --- | --- |
| 1 | TIM3_CH1 / PA6 | 摄像头俯仰 | 60° | 搜索 60°，复检 40° |
| 2 | TIM1_CH3 / PE13 | 机械框 | 50° | 抬起 0°，闭合 50° |

PWM 脉宽范围 `500~2500us` 对应 `0~180°`。

---

## 10. 调试与故障排查

| 现象 | 排查方向 |
| --- | --- |
| 视觉端没有帧发出 | 检查 `UART_DEVICE`、A21/A22 引脚复用、TX/RX 是否交叉、共地、波特率 |
| STM32 收不到视觉帧 | 检查 USART3 PB10/PB11、DMA 配置、`CAM_RxErrorCount` / `CAM_InvalidFrameCount` |
| 模式不切换 | 确认 STM32 发送了 `WULIAO` / `CHANGDI`；视觉端命令解析器会忽略大小写 |
| 目标类型对不上 | 检查模型标签顺序必须为 `ordinary_supply, core_supply, casualty, hazard`；`CLASS_TYPES=(1,3,2,4)` |
| 测距明显偏大/偏小 | 重新标定 `distance_calibration.json` 的 `a/b`，或修改 `MEMU_CAPTURE_DISTANCE_OFFSET_MM` |
| 电机只响不转 | 检查电机地址、是否使能、`0x6B` 帧尾、供电与共地 |
| 行驶距离偏 27% | 确认使用 `DRIVE_WHEEL_TRAVEL_PER_REV_MM=280`，不要按 70mm 轮径直接计算 |
| 航向越走越偏 | 检查 `DRIVE_IMU_TO_FIELD_SIGN`、IMU 零点、编码器方向 |
| 原地转向画弧 | 停车指令已使用最大减速度；检查左右电机方向/编码器符号是否一致 |
| 投放时冲过紫框 | 调小 `MEMU_FIELD_APPROACH_RPM`，或提前 `MEMU_FIELD_PURPLE_SLOW_Y_MIN` |
| 框取时识别到别的物资 | 抓取期间画面应被 `g_capture_frame_lock` 冻结，检查是否在非抓取状态进入采样 |

调试建议：

1. 先用 VOFA+ 观察航向误差、距离误差、左右轮 RPM；
2. 单步测试 `Go_mm` / `Drive_TurnContinuous`，确认底盘方向；
3. 再测试视觉帧解析：在 PC 串口助手接 USART3 RX，确认帧格式；
4. 最后跑完整 `MEMU_Run` 流程。

---

## 11. 已知注意事项

- `START_IN_ZONE_MODE = 1` 是视觉端调试开关，正式比赛建议设为 `0`；
- `wifi_setup.py` 中密码已被清除，仅保留配网框架；
- 当前 `CHANGDI` 模式使用 LAB 红色阈值，不加载 `changdi_yolo11` 场地模型；
- 场地帧的 `line` 字段当前固定为 `0`，投放只依赖紫色框 `x/y`；
- `maixcam2_code/1.md` 仅记录上传路径，不是功能代码；
- 修改 CubeMX 生成代码时，只在 `USER CODE BEGIN/END` 区域内添加逻辑，避免重新生成被覆盖；
- Keil 工程文件 `stm_control.uvoptx`、`stm_control.uvguix.*` 属于本机调试配置，提交前可按需忽略。

---

## 12. 许可与致谢

本项目用于工创赛智能救援赛项学习与参赛。电机驱动部分基于张大头 Emm_V5 官方例程，IMU 驱动基于 CY-Z/LK-IMU 协议实现。使用前请确认各硬件模块的供电、电平与通信参数一致。
