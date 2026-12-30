# 智能救援车无线串口上位机

## 1. 文件

- `host_app.py`：图形上位机，Tkinter 界面 + pyserial 串口读取 + 实时曲线 + CSV 记录
- `requirements.txt`：Python 依赖，只需要 `pyserial`

## 2. 安装依赖

```powershell
pip install -r tools/upper_computer/requirements.txt
```

Python 需要带 Tkinter。Windows 官方 Python 默认包含 Tkinter。

## 3. 无线串口接线

STM32 使用 USART1：

```text
STM32 PA9  (USART1_TX) -> 无线模块 RXD
STM32 PA10 (USART1_RX) <- 无线模块 TXD
STM32 GND              -> 无线模块 GND
```

注意：

- STM32 是 3.3V 电平，不要把 5V TTL 直接接到 PA10；
- 模块波特率设为 115200，和 STM32 USART1 一致；
- 蓝牙模块配对后会生成一个 COM 口，在电脑设备管理器里能看到；
- 如果使用 WiFi 透传模块，需要先在模块配置里设置为串口透传模式或 TCP 客户端/服务器模式，PC 侧使用虚拟串口或网络连接。

## 4. 运行

```powershell
python tools/upper_computer/host_app.py
```

操作步骤：

1. 点击“刷新”，选择无线串口对应的 COM 口；
2. 波特率选择 `115200`；
3. 点击“连接”；
4. 数据帧会显示在“实时状态”和“原始日志”；
5. “实时曲线”显示黑线 X、Y 滤波、轮速、航向；
6. 连接期间自动在同目录下保存：

```text
logs/raw_YYYYMMDD_HHMMSS.log
logs/data_YYYYMMDD_HHMMSS.csv
```

`data_*.csv` 的第一列是 PC 主机时间 `host_time`，后面是 STM32 遥测字段。

## 5. STM32 遥测格式

USART1 每 50ms 发送一行，115200 波特率：

```text
$T,seq,tick_ms,rescue_state,drive_state,pose_valid,x_mm,y_mm,heading_deg,yaw_rate_dps,
target_found,target_type,target_x,target_y,target_distance_mm,
black_found,black_fresh,black_x_raw,black_x_filtered,black_y,
y_raw,y_lowpass,y_output,y_confirm,
zone_found,zone_x,zone_y,odom_active,steer_rpm,forward_rpm,left_rpm,right_rpm,
align_phase,align_shift_mm,capture_type,captured_casualty,start_flag,delivered_count,
camera_frame_sequence,camera_mode,drive_fault_flags
```

实际发送时是单行 CSV，以 `\r\n` 结束。

## 6. 字段说明

| 字段 | 说明 |
|---|---|
| `seq` | 遥测帧序号，用于统计丢帧 |
| `tick_ms` | STM32 HAL_GetTick() |
| `rescue_state` | MEMU 救援状态编号，见 `host_app.py` 中 `RESCUE_STATE_NAMES` |
| `drive_state` | 底盘导航状态编号 |
| `pose_valid` | 里程计和 IMU 位姿是否有效 |
| `x_mm/y_mm/heading_deg` | 当前位姿 |
| `yaw_rate_dps` | 航向角速度 |
| `target_found/target_type` | 当前选中目标是否存在及类型：1绿/2橙/3黑/4蓝 |
| `target_x/target_y/target_distance_mm` | 目标像素坐标和测距 |
| `black_found` | 最近是否检测到黑线 |
| `black_fresh` | 黑线数据是否仍在 500ms 保持时间内 |
| `black_x_raw/black_x_filtered` | 黑线原始 X 和低通 X |
| `black_y` | 黑线 Y |
| `y_raw` | 最近原始 y |
| `y_lowpass` | y 一阶低通值 |
| `y_output` | 5 点去最大最小后的 3 点均值 |
| `y_confirm` | 连续达到阈值计数 |
| `zone_found/zone_x/zone_y` | 当前选中投放区信息 |
| `odom_active` | 是否处于里程计靠近状态 |
| `steer_rpm/forward_rpm` | 最近一次视觉差速输出 |
| `left_rpm/right_rpm` | 最近下发左右轮转速 |
| `align_phase/align_shift_mm` | 黑线归中当前阶段及本次横移距离 |
| `capture_type/captured_casualty` | 抓取目标类型和伤员判断 |
| `start_flag/delivered_count` | 轮次标志和已投放计数 |
| `camera_frame_sequence` | 摄像头帧序号 |
| `camera_mode` | 0=物资模式，1=场地模式 |
| `drive_fault_flags` | 底盘故障标志 |

## 7. 状态编号

救援状态列表：

```text
0  WAIT_START_CENTER
1  WAIT_START_CLAW
2  SEARCH
3  SEARCH_SPIN
4  TRACKING
5  WAIT_TARGET_ADJUST
6  BLUE_KNOCK_PREP
7  BLUE_KNOCK_FORWARD
8  WAIT_CAPTURE_CLAW_OPEN
9  WAIT_CAPTURE_DISTANCE
10 WAIT_CAPTURE_APPROACH
11 WAIT_CAPTURE_FORWARD
12 WAIT_CLAW_CLOSE
13 WAIT_INSPECTION_BACKOFF
14 WAIT_INSPECTION_LOWER
15 WAIT_INSPECTION_DELAY
16 WAIT_CAMERA_INSPECTION
17 WAIT_CONFIRM_CLAW_OPEN
18 FIELD_TURN_TO_PLACE
19 START_FIELD_NAVIGATION
20 FIELD_WAIT_BLACK_LINE
21 FIELD_ODOM_APPROACH
22 FIELD_WAIT_BLACK_STOP
23 WAIT_REJECT_CLAW_OPEN
24 WAIT_REJECT_BACKWARD
25 WAIT_REJECT_KNOCK_PREP
26 WAIT_REJECT_KNOCK
27 WAIT_REJECT_CLAW_RETURN
28 FIELD_APPROACH
29 FIELD_ALIGN_X
30 FIELD_DELIVER_TURN1
31 FIELD_DELIVER_STRAIGHT1
32 FIELD_DELIVER_TURN2
33 FIELD_DELIVER_STRAIGHT2
34 FIELD_DELIVER_PUSHER_UP
35 FIELD_DELIVER_PUSH
36 FIELD_DELIVER_CLAW_OPEN
37 FIELD_BACK_OFF
38 FIELD_RETREAT
39 WAIT_RESTART_HEADING
40 STOPPED
41 ERROR
```

## 8. 分析数据

把 `data_*.csv` 发给我即可离线分析。建议同时保留对应的 `raw_*.log`，如果出现串口丢包或格式异常，可以对照原始数据。
