#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""智能救援车无线串口上位机。

功能：
  - 通过无线串口/USB-TTL 读取 STM32 USART1 的 CSV 遥测
  - 实时显示救援状态、视觉、里程计、黑线归中、轮速等数据
  - 保存 raw_*.log 和 data_*.csv，供离线分析
  - 使用 Tkinter 自带 Canvas 画实时曲线，不依赖 matplotlib

依赖：
  pip install pyserial
"""

from __future__ import annotations

import csv
import datetime
import queue
import threading
import time
from collections import deque
from pathlib import Path
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

try:
    import serial
    from serial.tools import list_ports
except Exception:  # pyserial 未安装时仍然可以打开界面并提示
    serial = None
    list_ports = None


FIELDS = [
    "seq",
    "tick_ms",
    "rescue_state",
    "drive_state",
    "pose_valid",
    "x_mm",
    "y_mm",
    "heading_deg",
    "yaw_rate_dps",
    "target_found",
    "target_type",
    "target_x",
    "target_y",
    "target_distance_mm",
    "black_found",
    "black_fresh",
    "black_x_raw",
    "black_x_filtered",
    "black_y",
    "y_raw",
    "y_lowpass",
    "y_output",
    "y_confirm",
    "zone_found",
    "zone_x",
    "zone_y",
    "odom_active",
    "steer_rpm",
    "forward_rpm",
    "left_rpm",
    "right_rpm",
    "align_phase",
    "align_shift_mm",
    "capture_type",
    "captured_casualty",
    "start_flag",
    "delivered_count",
    "camera_frame_sequence",
    "camera_mode",
    "drive_fault_flags",
]

RESCUE_STATE_NAMES = [
    "WAIT_START_CENTER",
    "WAIT_START_CLAW",
    "SEARCH",
    "SEARCH_SPIN",
    "TRACKING",
    "WAIT_TARGET_ADJUST",
    "BLUE_KNOCK_PREP",
    "BLUE_KNOCK_FORWARD",
    "WAIT_CAPTURE_CLAW_OPEN",
    "WAIT_CAPTURE_DISTANCE",
    "WAIT_CAPTURE_APPROACH",
    "WAIT_CAPTURE_FORWARD",
    "WAIT_CLAW_CLOSE",
    "WAIT_INSPECTION_BACKOFF",
    "WAIT_INSPECTION_LOWER",
    "WAIT_INSPECTION_DELAY",
    "WAIT_CAMERA_INSPECTION",
    "WAIT_CONFIRM_CLAW_OPEN",
    "FIELD_TURN_TO_PLACE",
    "START_FIELD_NAVIGATION",
    "FIELD_WAIT_BLACK_LINE",
    "FIELD_ODOM_APPROACH",
    "FIELD_WAIT_BLACK_STOP",
    "WAIT_REJECT_CLAW_OPEN",
    "WAIT_REJECT_BACKWARD",
    "WAIT_REJECT_KNOCK_PREP",
    "WAIT_REJECT_KNOCK",
    "WAIT_REJECT_CLAW_RETURN",
    "FIELD_APPROACH",
    "FIELD_ALIGN_X",
    "FIELD_DELIVER_TURN1",
    "FIELD_DELIVER_STRAIGHT1",
    "FIELD_DELIVER_TURN2",
    "FIELD_DELIVER_STRAIGHT2",
    "FIELD_DELIVER_PUSHER_UP",
    "FIELD_DELIVER_PUSH",
    "FIELD_DELIVER_CLAW_OPEN",
    "FIELD_BACK_OFF",
    "FIELD_RETREAT",
    "WAIT_RESTART_HEADING",
    "STOPPED",
    "ERROR",
]

DRIVE_STATE_NAMES = [
    "IDLE",
    "WAITING_FEEDBACK",
    "ALIGNING_TO_PATH",
    "MOVING_TO_TARGET",
    "ALIGNING_FINAL_HEADING",
    "ARRIVED",
    "ERROR",
    "SETTLING_AT_TARGET",
    "VERIFYING_ARRIVAL",
]

TARGET_TYPE_NAMES = {
    0: "无",
    1: "绿色",
    2: "橙色",
    3: "黑色",
    4: "蓝色",
}


def state_name(value: float) -> str:
    idx = int(value)
    if 0 <= idx < len(RESCUE_STATE_NAMES):
        return RESCUE_STATE_NAMES[idx]
    return "UNKNOWN"


def drive_name(value: float) -> str:
    idx = int(value)
    if 0 <= idx < len(DRIVE_STATE_NAMES):
        return DRIVE_STATE_NAMES[idx]
    return "UNKNOWN"


def target_name(value: float) -> str:
    return TARGET_TYPE_NAMES.get(int(value), "UNKNOWN")


class SerialWorker(threading.Thread):
    def __init__(self, port: str, baud: int, output_queue: queue.Queue):
        super().__init__(daemon=True)
        self._queue = output_queue
        self._running = True
        self._serial = serial.Serial(
            port=port,
            baudrate=baud,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=0.1,
        )

    def run(self) -> None:
        while self._running:
            try:
                raw = self._serial.readline()
            except Exception as exc:  # 串口掉线
                self._queue.put(("error", str(exc)))
                break
            if not raw:
                continue
            text = raw.decode("ascii", errors="replace").strip()
            if text:
                self._queue.put(("line", text))

    def stop(self) -> None:
        self._running = False
        try:
            self._serial.close()
        except Exception:
            pass


class PlotPanel(ttk.Frame):
    """一个简单的实时折线图，用 Canvas 绘制，不依赖 matplotlib。"""

    def __init__(self, master, title: str, series, refs=None, height: int = 150):
        super().__init__(master)
        self.title = title
        self.series = series  # [(field_name, color, label), ...]
        self.refs = refs or []  # [(value, color, label), ...]
        self._history = []
        ttk.Label(self, text=title).pack(anchor="w")
        self.canvas = tk.Canvas(
            self,
            height=height,
            bg="#111827",
            highlightthickness=0,
        )
        self.canvas.pack(fill="x", expand=True)
        self.canvas.bind("<Configure>", lambda _event: self.redraw())

    def set_history(self, history) -> None:
        self._history = history
        self.redraw()

    def redraw(self) -> None:
        canvas = self.canvas
        canvas.delete("all")
        width = max(canvas.winfo_width(), 200)
        height = max(canvas.winfo_height(), 80)
        left, right, top, bottom = 58, 18, 20, 22
        plot_w = width - left - right
        plot_h = height - top - bottom
        if plot_w <= 10 or plot_h <= 10:
            return

        if len(self._history) < 2:
            canvas.create_text(
                width / 2,
                height / 2,
                text="等待数据...",
                fill="#9ca3af",
            )
            return

        records = self._history
        t0 = float(records[0]["tick_ms"])
        t1 = float(records[-1]["tick_ms"])
        span = max(1.0, t1 - t0)

        values = []
        for rec in records:
            for key, _color, _label in self.series:
                if key in rec:
                    values.append(float(rec[key]))
        for ref_value, _color, _label in self.refs:
            values.append(float(ref_value))
        if not values:
            return

        ymin = min(values)
        ymax = max(values)
        if abs(ymax - ymin) < 1e-6:
            ymin -= 1.0
            ymax += 1.0
        pad = (ymax - ymin) * 0.12
        ymin -= pad
        ymax += pad
        y_span = ymax - ymin

        def map_x(t: float) -> float:
            return left + (t - t0) / span * plot_w

        def map_y(v: float) -> float:
            return top + (ymax - v) / y_span * plot_h

        # 网格和纵轴刻度
        for i in range(4):
            value = ymin + y_span * i / 3.0
            py = map_y(value)
            canvas.create_line(left, py, left + plot_w, py, fill="#374151")
            canvas.create_text(
                left - 5,
                py,
                text=f"{value:.1f}",
                anchor="e",
                fill="#9ca3af",
                font=("Consolas", 8),
            )
        canvas.create_rectangle(left, top, left + plot_w, top + plot_h, outline="#4b5563")

        # 横轴时间标签
        for i in range(3):
            t = t0 + span * i / 2.0
            px = map_x(t)
            canvas.create_line(px, top, px, top + plot_h, fill="#1f2937")
            canvas.create_text(
                px,
                height - 10,
                text=f"{(t - t0) / 1000.0:.1f}s",
                fill="#9ca3af",
                font=("Consolas", 8),
            )

        # 参考线
        for ref_value, ref_color, ref_label in self.refs:
            py = map_y(float(ref_value))
            canvas.create_line(
                left,
                py,
                left + plot_w,
                py,
                fill=ref_color,
                dash=(4, 3),
            )
            canvas.create_text(
                left + plot_w - 2,
                py - 6,
                text=str(ref_label),
                anchor="e",
                fill=ref_color,
                font=("Consolas", 8),
            )

        # 曲线和图例
        legend_x = left + 4
        for key, color, label in self.series:
            points = []
            for rec in records:
                if key not in rec:
                    continue
                points.append(map_x(float(rec["tick_ms"])))
                points.append(map_y(float(rec[key])))
            if len(points) >= 4:
                canvas.create_line(
                    *points,
                    fill=color,
                    width=2,
                    smooth=False,
                )
            canvas.create_text(
                legend_x,
                8,
                text=label,
                anchor="w",
                fill=color,
                font=("Consolas", 9),
            )
            legend_x += max(70, len(label) * 8 + 18)


class HostApp:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("智能救援车 无线串口上位机")
        self.root.geometry("1180x900")
        self.root.minsize(900, 700)

        self.worker = None
        self.rx_queue = queue.Queue()
        self.history = deque(maxlen=600)
        self.plot_dirty = False
        self.packets = 0
        self.lost_packets = 0
        self.last_seq = None

        self.raw_file = None
        self.csv_file = None
        self.csv_writer = None
        self.current_data_path: Path | None = None
        self.current_raw_path: Path | None = None
        self.log_dir = Path("logs")
        self.log_dir.mkdir(exist_ok=True)

        self._build_ui()
        self._refresh_ports()
        self.root.after(50, self._poll_queue)
        self.root.after(100, self._refresh_plots)
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

    def _build_ui(self) -> None:
        top = ttk.Frame(self.root, padding=8)
        top.pack(fill="x")

        ttk.Label(top, text="串口:").pack(side="left")
        self.port_var = tk.StringVar()
        self.port_combo = ttk.Combobox(
            top,
            textvariable=self.port_var,
            width=16,
            state="readonly",
        )
        self.port_combo.pack(side="left", padx=(4, 8))

        ttk.Button(top, text="刷新", command=self._refresh_ports).pack(side="left")

        ttk.Label(top, text="波特率:").pack(side="left", padx=(16, 0))
        self.baud_var = tk.StringVar(value="115200")
        self.baud_combo = ttk.Combobox(
            top,
            textvariable=self.baud_var,
            values=("9600", "19200", "38400", "57600", "115200", "230400", "460800"),
            width=10,
        )
        self.baud_combo.pack(side="left", padx=(4, 8))

        self.connect_var = tk.StringVar(value="连接")
        self.connect_button = ttk.Button(
            top,
            textvariable=self.connect_var,
            command=self._toggle_connection,
        )
        self.connect_button.pack(side="left")

        ttk.Label(top, text="保存目录:").pack(side="left", padx=(20, 0))
        self.log_dir_var = tk.StringVar(value=str(self.log_dir))
        ttk.Entry(top, textvariable=self.log_dir_var, width=28).pack(side="left", padx=4)
        ttk.Button(top, text="浏览", command=self._choose_log_dir).pack(side="left")

        self.status_var = tk.StringVar(value="未连接")
        ttk.Label(
            self.root,
            textvariable=self.status_var,
            anchor="w",
            padding=(10, 0, 10, 6),
        ).pack(fill="x")

        notebook = ttk.Notebook(self.root)
        notebook.pack(fill="both", expand=True, padx=8, pady=(0, 8))

        # ---------- 实时状态 ----------
        state_tab = ttk.Frame(notebook, padding=10)
        notebook.add(state_tab, text="实时状态")

        self.state_vars = {}
        field_rows = [
            ("救援状态", "rescue_state"),
            ("底盘状态", "drive_state"),
            ("位姿有效", "pose_valid"),
            ("位姿 X/Y (mm)", "pose_xy"),
            ("航向 / 角速度", "heading_yaw"),
            ("目标 found/type", "target_state"),
            ("目标 X/Y/距离", "target_xy"),
            ("黑线 found/fresh", "black_state"),
            ("黑线 X 原/滤", "black_x"),
            ("黑线 Y", "black_y"),
            ("y 原/低通/输出", "y_values"),
            ("y 连续确认", "y_confirm"),
            ("区域 found/X/Y", "zone_values"),
            ("里程计接管 odom", "odom_active"),
            ("视觉 steer/forward", "visual_speed"),
            ("轮速 left/right", "wheel_speed"),
            ("归中 phase/shift", "align_values"),
            ("抓取类型/是否伤员", "capture_values"),
            ("START/已投放", "delivery_values"),
            ("摄像头帧号/模式/故障", "camera_values"),
        ]
        for row, (label, key) in enumerate(field_rows):
            ttk.Label(state_tab, text=label + ":").grid(
                row=row, column=0, sticky="w", padx=(0, 10), pady=2
            )
            var = tk.StringVar(value="-")
            self.state_vars[key] = var
            ttk.Label(state_tab, textvariable=var).grid(
                row=row, column=1, sticky="w", pady=2
            )

        # ---------- 曲线 ----------
        plot_tab = ttk.Frame(notebook, padding=6)
        notebook.add(plot_tab, text="实时曲线")

        self.plot_panels = []

        p1 = PlotPanel(
            plot_tab,
            "黑线 X（像素，虚线 320）",
            [
                ("black_x_raw", "#f97316", "raw"),
                ("black_x_filtered", "#22c55e", "filter"),
            ],
            refs=[(320, "#6b7280", "320")],
            height=150,
        )
        p1.pack(fill="x", expand=True)
        self.plot_panels.append(p1)

        p2 = PlotPanel(
            plot_tab,
            "视觉靠近 Y（像素，虚线 200）",
            [
                ("y_raw", "#f97316", "raw"),
                ("y_lowpass", "#38bdf8", "lowpass"),
                ("y_output", "#22c55e", "trim5"),
            ],
            refs=[(200, "#6b7280", "200")],
            height=150,
        )
        p2.pack(fill="x", expand=True)
        self.plot_panels.append(p2)

        p3 = PlotPanel(
            plot_tab,
            "轮速 / 视觉纠偏（RPM）",
            [
                ("left_rpm", "#f97316", "left"),
                ("right_rpm", "#38bdf8", "right"),
                ("steer_rpm", "#22c55e", "steer"),
                ("forward_rpm", "#a855f7", "forward"),
            ],
            height=150,
        )
        p3.pack(fill="x", expand=True)
        self.plot_panels.append(p3)

        p4 = PlotPanel(
            plot_tab,
            "航向 / 角速度",
            [
                ("heading_deg", "#22c55e", "heading"),
                ("yaw_rate_dps", "#f97316", "yaw_rate"),
            ],
            height=150,
        )
        p4.pack(fill="x", expand=True)
        self.plot_panels.append(p4)

        # ---------- 原始日志 ----------
        raw_tab = ttk.Frame(notebook, padding=4)
        notebook.add(raw_tab, text="原始日志")
        self.raw_text = tk.Text(raw_tab, wrap="none", bg="#111827", fg="#e5e7eb")
        raw_scroll_y = ttk.Scrollbar(raw_tab, orient="vertical", command=self.raw_text.yview)
        raw_scroll_x = ttk.Scrollbar(raw_tab, orient="horizontal", command=self.raw_text.xview)
        self.raw_text.configure(
            yscrollcommand=raw_scroll_y.set,
            xscrollcommand=raw_scroll_x.set,
        )
        self.raw_text.pack(side="left", fill="both", expand=True)
        raw_scroll_y.pack(side="right", fill="y")
        raw_scroll_x.pack(side="bottom", fill="x")

        bottom = ttk.Frame(self.root, padding=(8, 0, 8, 8))
        bottom.pack(fill="x")
        self.path_var = tk.StringVar(value="尚未开始记录")
        ttk.Label(bottom, textvariable=self.path_var).pack(side="left")

    def _choose_log_dir(self) -> None:
        selected = filedialog.askdirectory(initialdir=str(self.log_dir))
        if selected:
            self.log_dir = Path(selected)
            self.log_dir_var.set(str(self.log_dir))

    def _refresh_ports(self) -> None:
        if list_ports is None:
            self.port_combo["values"] = []
            self.status_var.set("未安装 pyserial，请先执行: pip install pyserial")
            return
        ports = [p.device for p in list_ports.comports()]
        self.port_combo["values"] = ports
        if ports and self.port_var.get() not in ports:
            self.port_var.set(ports[0])

    def _toggle_connection(self) -> None:
        if self.worker is not None:
            self._disconnect()
        else:
            self._connect()

    def _connect(self) -> None:
        if serial is None:
            messagebox.showerror("缺少依赖", "请先安装 pyserial:\n\npip install pyserial")
            return
        port = self.port_var.get().strip()
        if not port:
            messagebox.showwarning("提示", "请先选择串口")
            return
        try:
            baud = int(self.baud_var.get())
        except ValueError:
            messagebox.showwarning("提示", "波特率无效")
            return

        try:
            self.log_dir = Path(self.log_dir_var.get().strip() or "logs")
            self.log_dir.mkdir(parents=True, exist_ok=True)
            stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
            self.current_data_path = self.log_dir / ("data_" + stamp + ".csv")
            self.current_raw_path = self.log_dir / ("raw_" + stamp + ".log")

            self.raw_file = open(self.current_raw_path, "w", encoding="utf-8")
            self.csv_file = open(
                self.current_data_path, "w", newline="", encoding="utf-8-sig"
            )
            self.csv_writer = csv.writer(self.csv_file)
            self.csv_writer.writerow(["host_time"] + FIELDS)
            self.csv_file.flush()

            self.worker = SerialWorker(port, baud, self.rx_queue)
            self.worker.start()
        except Exception as exc:
            self._close_log_files()
            self.worker = None
            messagebox.showerror("串口打开失败", str(exc))
            return

        self.packets = 0
        self.lost_packets = 0
        self.last_seq = None
        self.history.clear()
        self.plot_dirty = True
        self.connect_var.set("断开")
        self.port_combo.configure(state="disabled")
        self.baud_combo.configure(state="disabled")
        self.status_var.set(f"已连接 {port} @ {baud}，等待遥测...")
        self.path_var.set(
            f"记录中: {self.current_data_path.name}  /  {self.current_raw_path.name}"
        )

    def _disconnect(self) -> None:
        if self.worker is not None:
            self.worker.stop()
            self.worker = None
        self._close_log_files()
        self.connect_var.set("连接")
        self.port_combo.configure(state="readonly")
        self.baud_combo.configure(state="normal")
        self.status_var.set("已断开")
        self.path_var.set("记录已关闭")

    def _close_log_files(self) -> None:
        for fp in (self.raw_file, self.csv_file):
            if fp is not None:
                try:
                    fp.close()
                except Exception:
                    pass
        self.raw_file = None
        self.csv_file = None
        self.csv_writer = None

    @staticmethod
    def _parse_line(text: str):
        if not text.startswith("$T,"):
            return None, None
        parts = text.split(",")
        if len(parts) != len(FIELDS) + 1:
            return None, None
        values = parts[1:]
        record = {}
        try:
            for name, raw in zip(FIELDS, values):
                record[name] = float(raw)
        except ValueError:
            return None, None
        return record, values

    def _poll_queue(self) -> None:
        handled = 0
        while handled < 200:
            try:
                kind, payload = self.rx_queue.get_nowait()
            except queue.Empty:
                break
            handled += 1

            if kind == "error":
                self.status_var.set(f"串口错误: {payload}")
                continue
            if kind != "line":
                continue

            line = str(payload)
            host_time = datetime.datetime.now().isoformat(timespec="milliseconds")
            if self.raw_file is not None:
                self.raw_file.write(f"[{host_time}] {line}\n")
                self.raw_file.flush()

            self._append_raw_log(f"[{host_time}] {line}")
            record, values = self._parse_line(line)
            if record is None:
                continue

            if self.csv_writer is not None:
                self.csv_writer.writerow([host_time] + values)
                self.csv_file.flush()

            seq = int(record["seq"])
            if self.last_seq is not None:
                diff = seq - self.last_seq
                if diff > 1:
                    self.lost_packets += diff - 1
            self.last_seq = seq
            self.packets += 1

            self.history.append(record)
            self.plot_dirty = True
            self._update_state_labels(record)

        self.status_var.set(
            f"已连接  packets={self.packets}  lost={self.lost_packets}"
            if self.worker is not None
            else self.status_var.get()
        )
        self.root.after(50, self._poll_queue)

    def _append_raw_log(self, line: str) -> None:
        self.raw_text.insert("end", line + "\n")
        # 只保留最近约 2000 行，避免长时间运行占满内存
        line_count = int(self.raw_text.index("end-1c").split(".")[0])
        if line_count > 2000:
            self.raw_text.delete("1.0", "200.0")
        self.raw_text.see("end")

    def _update_state_labels(self, rec) -> None:
        def val(key):
            return rec.get(key, 0.0)

        self.state_vars["rescue_state"].set(
            f"{state_name(val('rescue_state'))} ({int(val('rescue_state'))})"
        )
        self.state_vars["drive_state"].set(
            f"{drive_name(val('drive_state'))} ({int(val('drive_state'))})"
        )
        self.state_vars["pose_valid"].set(str(int(val("pose_valid"))))
        self.state_vars["pose_xy"].set(
            f"x={val('x_mm'):.1f}  y={val('y_mm'):.1f}"
        )
        self.state_vars["heading_yaw"].set(
            f"{val('heading_deg'):.1f}°  {val('yaw_rate_dps'):.1f}°/s"
        )
        self.state_vars["target_state"].set(
            f"{int(val('target_found'))}  {target_name(val('target_type'))}"
        )
        self.state_vars["target_xy"].set(
            f"x={val('target_x'):.0f}  y={val('target_y'):.0f}  "
            f"d={val('target_distance_mm'):.0f}"
        )
        self.state_vars["black_state"].set(
            f"found={int(val('black_found'))}  fresh={int(val('black_fresh'))}"
        )
        self.state_vars["black_x"].set(
            f"raw={val('black_x_raw'):.1f}  filter={val('black_x_filtered'):.1f}"
        )
        self.state_vars["black_y"].set(f"{val('black_y'):.1f}")
        self.state_vars["y_values"].set(
            f"{val('y_raw'):.1f} / {val('y_lowpass'):.1f} / {val('y_output'):.1f}"
        )
        self.state_vars["y_confirm"].set(f"{int(val('y_confirm'))}")
        self.state_vars["zone_values"].set(
            f"found={int(val('zone_found'))}  "
            f"x={val('zone_x'):.0f}  y={val('zone_y'):.0f}"
        )
        self.state_vars["odom_active"].set(f"{int(val('odom_active'))}")
        self.state_vars["visual_speed"].set(
            f"steer={val('steer_rpm'):.2f}  forward={val('forward_rpm'):.1f}"
        )
        self.state_vars["wheel_speed"].set(
            f"left={val('left_rpm'):.0f}  right={val('right_rpm'):.0f}"
        )
        self.state_vars["align_values"].set(
            f"phase={int(val('align_phase'))}  "
            f"shift={val('align_shift_mm'):.1f}mm"
        )
        self.state_vars["capture_values"].set(
            f"type={target_name(val('capture_type'))}  casualty={int(val('captured_casualty'))}"
        )
        self.state_vars["delivery_values"].set(
            f"START={int(val('start_flag'))}  delivered={int(val('delivered_count'))}"
        )
        self.state_vars["camera_values"].set(
            f"frame={int(val('camera_frame_sequence'))}  "
            f"mode={int(val('camera_mode'))}  fault={int(val('drive_fault_flags'))}"
        )

    def _refresh_plots(self) -> None:
        if self.plot_dirty:
            self.plot_dirty = False
            if len(self.history) >= 2:
                history = list(self.history)
                for panel in self.plot_panels:
                    panel.set_history(history)
        self.root.after(100, self._refresh_plots)

    def _on_close(self) -> None:
        if self.worker is not None:
            self.worker.stop()
            self.worker = None
        self._close_log_files()
        self.root.destroy()


def main() -> None:
    root = tk.Tk()
    HostApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
