"""Graphical ground station for the STM32 car."""

import argparse
from collections import deque, namedtuple
from contextlib import ExitStack
import csv
from datetime import datetime
import math
from pathlib import Path
import time
import tkinter as tk
from tkinter import messagebox, ttk

from ground_station import FrameStream, TEL_FIELDS, frame, telemetry_row


BG = "#101923"
PANEL = "#172532"
CANVAS = "#0c151e"
GRID = "#253845"
TEXT = "#eef6fa"
MUTED = "#a6bac8"
TEAL = "#66e5d2"
AMBER = "#ffcf7d"
RED = "#922e39"
FONT = "Microsoft YaHei UI"
MODES = {"0": "待机", "1": "手动", "2": "导航中", "3": "已到达", "4": "台架标定"}
LOC_FIELDS = ("epoch", "right_m", "forward_m", "yaw_deg", "limit_mps", "phase")
RUN_FIELDS = LOC_FIELDS + ("selection", "target_right_m", "target_forward_m",
                           "remaining_m", "line_offset_m", "line_yaw_error_deg", "last_pulse")
Pose = namedtuple("Pose", ("stamp",) + LOC_FIELDS)
PHASES = {
    0: "待台架标定", 1: "1/6 左轮正向脉冲", 2: "2/6 左轮反向脉冲",
    3: "3/6 右轮正向脉冲", 4: "4/6 右轮反向脉冲", 5: "5/6 左轮闭环核验",
    6: "6/6 右轮闭环核验", 7: "标定通过", 10: "标定已取消", 11: "标定通信或时序超时",
    12: "车轮未停稳", 13: "另一轮出现计数", 14: "编码器反馈不足", 15: "方向异常",
    16: "轮速不稳定", 17: "左右轮响应差异过大", 18: "轮速跟踪未通过", 19: "换向保护",
}
LINK_TIMEOUT = 1.0
WAITING_TEL = "串口已打开，等待遥测。"
LIVE_TEL = "已收到车辆遥测。"
STALE_TEL = "遥测中断，等待恢复。"
# Wheel speed ratios for a forward arc. The input sets the outer wheel speed.
DRIVE = {"后退": (-1, -1), "左转": (0.5, 1), "前进": (1, 1), "右转": (1, 0.5)}


def pulse_failure(phase, pwm, pins, dl, dr, ms, travel=None, first=0, last=0, *, crossed=False):
    """Describe MCU samples only. No measurement of bridge power or shaft motion."""
    left = phase in (1, 2, 5)
    wheel, delta = ("左轮", dl) if left else ("右轮", dr)
    bridge_a = left != crossed
    enable = "ENA" if bridge_a else "ENB"
    active, idle = pins & 3, (pins >> 2) & 3
    if not bridge_a:
        active, idle = idle, active
    if not pins or not pwm or ms < 100:
        return PHASES[14]
    if active != 3:
        return f"{wheel} · {enable} 采样{('未知', '仅低电平', '仅高电平')[active]}"
    if idle & 2:
        return f"{wheel}启动时另一侧使能也出现高电平"
    expected = (1 if pwm > 0 else 2) << (0 if bridge_a else 2)
    if pins >> 4 != expected:
        return f"{wheel} · IN1–4 电平与启动指令不符"
    if travel == 0:
        return f"{wheel} · 主控有脉冲，{ms} ms 内未采到编码器变化"
    if travel is not None:
        if travel > abs(delta):
            return f"{wheel} · 计数有往返，累计变化 {travel}，净计数 {delta:+d}"
        if ms - last >= 100:
            return f"{wheel} · {first} ms 首次计数，随后已 {ms-last} ms 无变化"
        return f"{wheel} · {first} ms 首次计数，净计数 {delta:+d}，进展不足"
    feedback = "净计数为 0" if not delta else f"净计数 {delta:+d}，反馈不足"
    return f"{wheel} · 主控有脉冲，方向电平相符 · {feedback}"


class PositionPlot(tk.Canvas):
    def __init__(self, parent, select, indoor=False):
        super().__init__(parent, bg=CANVAS, highlightthickness=0, cursor="crosshair")
        self.select = select
        self.indoor = indoor
        self.pick_local = False
        self.origin = None
        self.east_per_degree = 0
        self.center = (0.0, 0.0)
        self.span = 3.0 if indoor else 100.0
        self.position = None
        self.heading = None
        self.target = None
        self.trail = deque(maxlen=2500)
        self.bind("<Configure>", lambda event: self.draw())
        self.bind("<Button-1>", self._click)
        self.bind("<MouseWheel>", lambda event: self.zoom(0.5 if event.delta > 0 else 2))

    def reset(self):
        self.origin = self.position = self.heading = self.target = None
        self.center = (0.0, 0.0)
        self.trail.clear()
        self.draw()

    def update_position(self, position, heading, new_fix):
        if position and self.origin is None and not self.indoor:
            self.origin = position
            self.east_per_degree = 111194.93 * math.cos(math.radians(position[0]))
        if position and new_fix:
            self.trail.append(self.to_local(position))
        elif position is None and self.position is not None:
            self.trail.append(None)
        self.position = position
        self.heading = heading
        self.draw()

    def to_local(self, position):
        if self.indoor:
            return position
        latitude, longitude = position
        lat0, lon0 = self.origin
        delta = (longitude - lon0 + 180) % 360 - 180
        return delta * self.east_per_degree, (latitude - lat0) * 111194.93

    def to_position(self, east, north):
        if self.pick_local:
            return (east, north) if self.position is not None else None
        if self.origin is None or self.east_per_degree < 1.0:
            return None
        lat0, lon0 = self.origin
        latitude = lat0 + north / 111194.93
        longitude = (lon0 + east / self.east_per_degree + 180) % 360 - 180
        if -90 <= latitude <= 90:
            return latitude, longitude
        return None

    def scale(self):
        return max(1.0, min(self.winfo_width(), self.winfo_height()) - 88) / self.span

    def _screen(self, east, north):
        scale = self.scale()
        return (self.winfo_width() / 2 + (east - self.center[0]) * scale,
                self.winfo_height() / 2 - (north - self.center[1]) * scale)

    def _click(self, event):
        if self.indoor and not self.pick_local:
            return
        scale = self.scale()
        position = self.to_position(
            self.center[0] + (event.x - self.winfo_width() / 2) / scale,
            self.center[1] + (self.winfo_height() / 2 - event.y) / scale,
        )
        if position is not None:
            self.select(position)

    def zoom(self, factor):
        self.span = min(12800.0, max(0.5 if self.indoor else 12.5, self.span * factor))
        self.draw()

    def recenter(self):
        if self.position is not None:
            self.center = self.to_local(self.position)
            self.draw()

    def draw(self):
        self.delete("all")
        w, h = self.winfo_width(), self.winfo_height()
        if w < 100 or h < 100:
            return
        scale = self.scale()
        step = self.span / 5
        for i in range(math.ceil(w / 2 / (step * scale)) + 1):
            for x in {w / 2 - i * step * scale, w / 2 + i * step * scale}:
                self.create_line(x, 0, x, h, fill=GRID)
        for i in range(math.ceil(h / 2 / (step * scale)) + 1):
            for y in {h / 2 - i * step * scale, h / 2 + i * step * scale}:
                self.create_line(0, y, w, y, fill=GRID)

        segment = []
        for point in (*self.trail, None):
            if point is not None:
                segment.extend(self._screen(*point))
            else:
                if len(segment) >= 4:
                    self.create_line(*segment, fill=TEAL, width=2)
                segment.clear()

        target_xy = self._screen(*self.to_local(self.target)) if self.target else None
        if self.position:
            x, y = self._screen(*self.to_local(self.position))
            if target_xy:
                self.create_line(x, y, *target_xy, fill=AMBER, dash=(5, 7))
            self.create_oval(x - 12, y - 12, x + 12, y + 12, outline=TEAL, width=1)
            if self.heading is None:
                self.create_oval(x - 4, y - 4, x + 4, y + 4, fill=TEAL, outline="")
            else:
                vertices = []
                for offset, radius in ((0, 10), (145, 8), (215, 8)):
                    angle = math.radians(self.heading + offset)
                    vertices.extend((x + radius * math.sin(angle), y - radius * math.cos(angle)))
                self.create_polygon(*vertices, fill=TEAL)
        if target_xy:
            x, y = target_xy
            self.create_oval(x - 6, y - 6, x + 6, y + 6, outline=AMBER, width=2)
            self.create_line(x - 10, y, x + 10, y, fill=AMBER)
            self.create_line(x, y - 10, x, y + 10, fill=AMBER)
        if (self.position if self.indoor else self.origin) is None:
            self.create_text(w / 2, h / 2, text="等待航向与轮速数据" if self.indoor else "等待有效 GPS 定位", fill=MUTED,
                             font=(FONT, 14))
        self.create_text(w - 31, 20, text="前" if self.indoor else "北", fill=MUTED, font=(FONT, 10))
        self.create_line(w - 31, 59, w - 31, 33, arrow="last", fill=MUTED, width=2)
        self.create_line(20, h - 23, 20 + step * scale, h - 23, fill=MUTED, width=2)
        self.create_text(20, h - 33, text=f"{step:g} m", fill=MUTED, anchor="sw",
                         font=(FONT, 9))


class GroundStation:
    def __init__(self, root, args, track):
        self.root = root
        self.track = track
        self.demo = args.demo
        self.indoor = getattr(args, "indoor", False)
        self.local = getattr(args, "local", False)
        self.line_goal = False
        self.line_ref = None
        self.navigating = False
        self.pose = None
        self.pulse = None
        self.tuning = False
        self.last_tick = 0.0
        self.reset_epoch = None
        self.last_motion = None
        self.port = None
        self.stream = FrameStream()
        self.row = None
        self.gps_diag = None
        self.gps_status = tk.StringVar()
        self.drive_diag = None
        self.drive_status = tk.StringVar()
        self.yaw_sample = None
        self.yaw_zero = 0.0
        self.last_rx = self.last_keep = self.quiet_until = 0.0
        self.last_fix = None
        self.pending = None
        self.want_armed = False
        self.driving = None
        self.drive_buttons = {}
        self.drive_speed = tk.StringVar(value="0.4" if self.demo else "")
        self.target = None
        self.link_status = tk.StringVar(value="未连接")
        self.message = tk.StringVar(value="选择串口并连接，或用 --demo 运行模拟。")
        self.port_name = tk.StringVar(value=args.port or "")
        self.baud = tk.StringVar(value=str(args.baud))
        self.speed = tk.StringVar(value="2.0" if args.demo else "")
        self.heading = tk.StringVar()
        self.metrics = {}
        self.last_instruments = None
        self._layout()
        self.root.protocol("WM_DELETE_WINDOW", self.close)
        self.root.bind("<Escape>", lambda event: self.stop())
        for event in ("<ButtonRelease-1>", "<FocusOut>", "<Unmap>"):
            self.root.bind(event, self.release_drive, add="+")
        if args.demo or args.port:
            self.connect()
        self.poll()

    def _layout(self):
        r = self.root
        r.title("STM32 小车地面站 · 精确停车" if self.local else "STM32 小车地面站")
        r.geometry("1180x760")
        r.minsize(920, 650)
        r.configure(bg=BG)
        r.option_add("*Font", (FONT, 10))
        style = ttk.Style(r)
        style.theme_use("clam")
        style.configure("TButton", background=GRID, foreground=TEXT, padding=(10, 7),
                        borderwidth=0, font=(FONT, 10))
        style.map("TButton", background=[("disabled", PANEL), ("pressed", "#236860"),
                                        ("active", "#36566a")],
                  foreground=[("disabled", "#688295")])
        style.configure("TEntry", fieldbackground=CANVAS, foreground=TEXT, insertcolor=TEXT,
                        borderwidth=1, padding=5, font=(FONT, 10))
        style.configure("Stop.TButton", background=RED, foreground="white")
        style.map("Stop.TButton", background=[("active", "#b83a49"), ("disabled", PANEL)])

        header = tk.Frame(r, bg=BG)
        header.pack(fill="x", padx=22, pady=(16, 12))
        self.label(header, "小车地面站", size=22, weight="bold", bg=BG).pack(side="left")
        self.label(header, variable=self.link_status, color=TEAL, bg=BG).pack(side="right")
        if self.demo:
            self.label(header, "模拟模式", color=AMBER, bg=BG).pack(side="right", padx=14)
        self.label(header, variable=self.drive_status, color=AMBER, bg=BG).pack(side="left", padx=20)

        connection = tk.Frame(r, bg=PANEL, padx=12, pady=8)
        connection.pack(fill="x", padx=22, pady=(0, 12))
        self.label(connection, "串口").pack(side="left")
        self.port_entry = ttk.Entry(connection, width=12, textvariable=self.port_name)
        self.port_entry.pack(side="left", padx=(7, 14))
        self.label(connection, "波特率").pack(side="left")
        self.baud_entry = ttk.Entry(connection, width=10, textvariable=self.baud)
        self.baud_entry.pack(side="left", padx=(7, 14))
        self.connect_button = ttk.Button(connection, text="连接", command=self.connect)
        self.connect_button.pack(side="left")
        self.stop_button = ttk.Button(connection, text="停止  Esc", style="Stop.TButton",
                                      command=self.stop)
        self.stop_button.pack(side="right")
        if self.local:
            self.port_entry.configure(width=9)
            self.baud_entry.configure(width=8)
            self.connect_button.configure(width=6)
            self.goal_x, self.goal_y = tk.StringVar(), tk.StringVar()
            self.coord_inputs = []
            self.updating_goal = False
            for title, var in (("右 X (m)", self.goal_x), ("前 Y (m)", self.goal_y)):
                self.label(connection, title, color=MUTED, size=9).pack(side="left", padx=(8, 3))
                entry = ttk.Entry(connection, width=7, textvariable=var, state="disabled")
                entry.pack(side="left")
                self.coord_inputs.append(entry)
                var.trace_add("write", self.edit_coordinates)
            self.precise_button = ttk.Button(connection, text="预选", width=4, state="disabled",
                                             command=self.select_coordinates)
            self.precise_button.pack(side="left", padx=5)

        body = tk.Frame(r, bg=BG)
        body.pack(fill="both", expand=True, padx=22)
        map_panel = tk.Frame(body, bg=PANEL)
        map_panel.pack(side="left", fill="both", expand=True)
        toolbar = tk.Frame(map_panel, bg=PANEL, padx=12, pady=7)
        toolbar.pack(fill="x")
        self.label(toolbar, "室内估算轨迹" if self.indoor or self.local else "位置与轨迹", size=13, weight="bold").pack(side="left")
        self.plot = PositionPlot(map_panel, self.select_target, self.indoor or self.local)
        self.plot.pick_local = self.local
        if self.demo or self.local:
            self.plot.span = 12.5
        self.zero_btn = ttk.Button(toolbar, text="重设起点" if self.local else "航向显示归零",
                                   command=self.set_origin if self.local else self.zero_yaw, state="disabled")
        self.zero_btn.pack(side="left", padx=4)
        if self.indoor:
            ttk.Button(toolbar, text="重设起点", command=self.reset_motion).pack(side="left", padx=6)
        for name, action in (("回到车辆", self.plot.recenter),
                             ("＋", lambda: self.plot.zoom(0.5)),
                             ("－", lambda: self.plot.zoom(2))):
            ttk.Button(toolbar, text=name, width=7 if name == "回到车辆" else 2,
                       command=action).pack(side="right", padx=(4, 0))
        if not self.indoor:
            drive = tk.Frame(map_panel, bg=PANEL, padx=10, pady=8)
            drive.pack(side="bottom", fill="x")
            self.label(drive, "手动轮速 m/s", color=MUTED, size=9).pack(side="left")
            ttk.Entry(drive, width=6, textvariable=self.drive_speed).pack(side="left", padx=6)
            self.label(drive, "按住行驶，松开停车", color=TEAL, size=9).pack(side="right")
            for name in DRIVE:
                button = ttk.Button(drive, text=name, width=4, state="disabled", takefocus=False)
                button.pack(side="left", padx=2, fill="x", expand=True)
                button.bind("<ButtonPress-1>", lambda event, key=name: self.press_drive(key))
                button.bind("<ButtonRelease-1>", self.release_drive)
                button.bind("<Leave>", self.release_drive)
                self.drive_buttons[name] = button
        self.plot.pack(fill="both", expand=True, padx=8)
        legend = tk.Frame(map_panel, bg=PANEL, padx=12, pady=9)
        legend.pack(fill="x")
        self.label(legend, "●  车辆与轨迹", color=TEAL).pack(side="left")
        if not self.indoor:
            self.label(legend, "⊕  目标点", color=AMBER).pack(side="left", padx=15)
        self.coordinates = tk.StringVar(value="目标  —")
        self.label(legend, variable=self.coordinates, color=MUTED, size=9).pack(side="right")

        sidebar = tk.Frame(body, bg=PANEL, width=306, padx=14, pady=6)
        sidebar.pack(side="right", fill="y", padx=(12, 0))
        sidebar.pack_propagate(False)
        self.label(sidebar, "车辆遥测", size=14, weight="bold").pack(anchor="w", pady=(0, 2))
        for key, title in (("state", "车辆状态"), ("gps", "右 / 前 (m)" if self.local else "GPS 位置"),
                           ("speed", "轮速 左 / 右"), ("counts", "计数 左 / 右"),
                           ("pose", "横滚 / 俯仰"), ("heading", "航向")):
            row = tk.Frame(sidebar, bg=PANEL)
            row.pack(fill="x", pady=1)
            self.label(row, title, color=MUTED, size=9).pack(side="left")
            var = self.metrics[key] = tk.StringVar(value="—")
            self.label(row, variable=var, size=10, weight="bold").pack(side="right")

        self.instruments = tk.Canvas(sidebar, width=270, height=61, bg=CANVAS,
                                     highlightthickness=0)
        self.instruments.pack(fill="x", pady=(4, 0))
        self.instruments.bind("<Configure>", lambda event: self.draw_instruments(self.row))
        ttk.Separator(sidebar).pack(fill="x", pady=4)
        self.label(sidebar, "航点控制", size=14, weight="bold").pack(anchor="w", pady=(0, 2))
        row = tk.Frame(sidebar, bg=PANEL)
        row.pack(fill="x", pady=(0, 3))
        if self.local:
            self.heading_button = ttk.Button(row, text="台架标定", command=self.start_tune)
            self.heading_button.pack(side="left", fill="x", expand=True)
            self.five_button = ttk.Button(row, text="选前方 5 m", command=self.ahead)
            self.five_button.pack(side="right", fill="x", expand=True, padx=(6, 0))
        else:
            self.label(row, "初始真北航向  °", color=MUTED, size=9).pack(side="left")
            ttk.Entry(row, width=6, textvariable=self.heading).pack(side="left", padx=(6, 0))
            self.heading_button = ttk.Button(row, text="设置", command=self.set_heading)
            self.heading_button.pack(side="right", padx=(6, 0))
        row = tk.Frame(sidebar, bg=PANEL)
        row.pack(fill="x", pady=(0, 4))
        self.label(row, "导航速度  m/s", color=MUTED, size=9).pack(side="left")
        ttk.Entry(row, width=9, textvariable=self.speed).pack(side="right")
        row = tk.Frame(sidebar, bg=PANEL)
        row.pack(fill="x")
        self.arm_button = ttk.Button(row, text="解锁", command=self.arm)
        self.arm_button.pack(side="left", fill="x", expand=True)
        self.send_button = ttk.Button(row, text="发送航点", command=self.send_target)
        self.send_button.pack(side="right", fill="x", expand=True, padx=(6, 0))
        hint = "只读轨迹 · 65 mm 轮径 · 1320 计数/圈" if self.indoor else "解锁后，点击图面即发送目标点。"
        if self.local:
            hint = "解锁后点图即行驶，Esc 停车。"
        self.label(sidebar, hint, color=MUTED, size=9).pack(
            anchor="w", pady=(4, 0))
        footer = tk.Frame(r, bg=BG)
        footer.pack(fill="x", padx=22, pady=(9, 12))
        self.label(footer, variable=self.gps_status, color=TEAL, bg=BG, size=10).pack(side="right")
        self.label(footer, variable=self.message, color=MUTED, bg=BG, size=10).pack(side="left")

    @staticmethod
    def label(parent, content="", *, variable=None, color=TEXT, bg=PANEL, size=10, weight="normal"):
        return tk.Label(parent, text=content, textvariable=variable, fg=color, bg=bg,
                        font=(FONT, size, weight), anchor="w", justify="left")

    def connect(self):
        if self.port:
            self.disconnect("已断开连接。")
            return
        try:
            if self.demo:
                from ground_station_demo import DemoSerial
                self.port = DemoSerial()
            else:
                import serial
                port = self.port_name.get().strip()
                if not port:
                    raise ValueError("请输入实际串口，例如 COM5。")
                self.port = serial.Serial(port, int(self.baud.get()), timeout=0, write_timeout=0.1)
        except ImportError:
            self.message.set("缺少 pyserial。请执行 python -m pip install pyserial。")
            return
        except (OSError, ValueError) as error:
            self.message.set(f"连接失败。{error}")
            return

        self.stream = FrameStream()
        self.last_fix = self.row = self.pending = self.target = None
        self.pose = self.reset_epoch = None
        self.pulse = None
        self.yaw_sample = None
        self.yaw_zero = 0.0
        self.gps_diag = None
        self.drive_diag = None
        self.last_rx = 0.0
        self.plot.reset()
        self.last_motion = None
        self.coordinates.set("目标  —")
        self.connect_button.config(text="断开")
        self.port_entry.state(["disabled"])
        self.baud_entry.state(["disabled"])
        if self.indoor:
            self.message.set("只读模式 · 手推小车，起始车头方向为前方")
            self.reset_motion()
        else:
            self.stop(WAITING_TEL)

    def disconnect(self, reason):
        port, self.port = self.port, None
        self.pose = self.reset_epoch = None
        self.tuning = False
        self.driving = None
        self.want_armed = False
        self.row = self.pending = None
        if port:
            try:
                if not self.indoor:
                    port.write(frame("STOP"))
            except OSError:
                pass
            finally:
                try:
                    port.close()
                except OSError:
                    pass
        self.plot.update_position(None, None, False)
        self.connect_button.config(text="连接")
        self.port_entry.state(["!disabled"])
        self.baud_entry.state(["!disabled"])
        self.message.set(reason)
        self.refresh(time.monotonic())

    def transmit(self, payload):
        if self.port is None or self.indoor:
            return False
        try:
            data = frame(payload)
            if self.port.write(data) != len(data):
                raise OSError("串口发送不完整")
            return True
        except OSError as error:
            self.disconnect(f"串口已断开。{error}")
            return False

    def stop(self, message="已发送停车指令。"):
        self.navigating = False
        self.tuning = False
        self.reset_epoch = None
        self.driving = None
        self.want_armed = False
        self.pending = None
        self.quiet_until = time.monotonic() + 0.4
        if self.transmit("STOP"):
            self.message.set(message)

    def request(self, payload, label):
        if self.pending or time.monotonic() < self.quiet_until:
            self.message.set("等待上一条指令处理完成。")
            return False
        if self.transmit(payload):
            self.pending = (label, time.monotonic())
            self.message.set(f"已发送{label}，等待车辆回复。")
            return True
        return False

    def fresh(self, now):
        return bool(self.port and self.row and now - self.last_rx < LINK_TIMEOUT)

    def can_zero(self, now):
        return (self.fresh(now) and self.row["imu_valid"] == "1" and
                self.row["heading_valid"] == "0" and self.yaw_sample is not None and
                now - self.yaw_sample[0] < 1 and self.yaw_sample[1] is not None)

    def zero_yaw(self):
        if self.can_zero(time.monotonic()):
            self.yaw_zero = self.yaw_sample[1]

    def pose_live(self, now):
        return bool(self.pose and now - self.pose.stamp < LINK_TIMEOUT and self.fresh(now))

    def local_valid(self, now):
        return (self.pose_live(now) and self.pose.epoch > 0 and self.reset_epoch is None and
                self.row["imu_valid"] == "1" and self.row["mode"] != "4" and not self.tuning)

    def calibrated(self, now):
        return not self.local or (self.local_valid(now) and self.pose.phase == 7 and self.pose.limit_mps > 0)

    def can_setup(self, now):
        return (self.local and self.local_valid(now) and not self.pending and not self.want_armed and
                self.row["armed"] == "0" and self.row["mode"] in ("0", "3") and now >= self.quiet_until)

    def start_tune(self):
        if not self.can_setup(time.monotonic()):
            return
        agreed = messagebox.askyesno(
            "台架标定会转动左右轮",
            "请确认底盘固定、两轮悬空、轮旁无人，线路和编码器方向已核对。\n"
            "已核实复位时 EN 为低电平，动力有硬件限流，随时能断电。\n\n"
            "将逐轮正反转并检验闭环，共 6 次短脉冲。按 Esc 可停止。\n"
            "确认满足这些条件并开始？", default="no", parent=self.root)
        if agreed and self.can_setup(time.monotonic()) and self.request("TUNE,STAND", "台架标定"):
            self.tuning = True
            self.pulse = None
            self.last_tick = 0.0
            self.clear_goal()

    def clear_goal(self):
        self.line_goal = False
        self.line_ref = None
        self.target = self.plot.target = None
        self.coordinates.set("目标  —")
        self.plot.draw()

    def set_origin(self):
        if self.can_setup(time.monotonic()) and self.request("ORIGIN", "重设起点"):
            self.reset_epoch = self.pose.epoch
            self.clear_goal()

    def ahead(self):
        if self.local_valid(time.monotonic()) and self.row["mode"] in ("0", "3"):
            angle = math.radians(self.pose.yaw_deg)
            self.select_target((self.pose.right_m + 5 * math.sin(angle),
                                self.pose.forward_m + 5 * math.cos(angle)), line=True)

    def arm(self):
        now = time.monotonic()
        if (not self.indoor and self.fresh(now) and self.calibrated(now) and self.row["ready"] == "1" and
                self.row["armed"] == "0" and self.request("ARM", "解锁")):
            self.want_armed = True

    def can_drive(self, now):
        return (not self.indoor and not self.navigating and self.want_armed and self.fresh(now) and self.calibrated(now) and
                self.row["ready"] == "1" and self.row["armed"] == "1" and
                self.row["mode"] in ("0", "1") and self.pending is None and
                now >= self.quiet_until and self.driving is None)

    def press_drive(self, name):
        if not self.can_drive(time.monotonic()):
            return "break"
        try:
            speed = float(self.drive_speed.get())
            if not 0 < speed <= (self.pose.limit_mps if self.local else 100):
                raise ValueError
        except ValueError:
            self.message.set("请输入大于零且在车辆标定范围内的手动轮速。")
            return "break"
        left, right = DRIVE[name]
        if self.request(f"SPEED,{speed*left:.8g},{speed*right:.8g}", name):
            self.driving = name
        return "break"

    def release_drive(self, event=None):
        if self.driving is not None:
            self.stop("已发送停车指令，再次行驶前请重新解锁。")

    def set_heading(self):
        try:
            degrees = float(self.heading.get())
            if not 0 <= degrees < 360:
                raise ValueError
        except ValueError:
            self.message.set("请输入 0 至 360° 之间的真北顺时针航向，360° 用 0 表示。")
            return
        if self.fresh(time.monotonic()) and self.row["armed"] == "0":
            self.request(f"HEADING,{degrees:.6f}", "初始航向")

    def edit_coordinates(self, *_):
        if not self.updating_goal and self.target and not self.want_armed:
            self.clear_goal()
            self.message.set("坐标已修改，请重新预选。")

    def select_coordinates(self):
        if not self.can_setup(time.monotonic()):
            return
        try:
            point = tuple(round(float(var.get()), 3) for var in (self.goal_x, self.goal_y))
            if not all(map(math.isfinite, point)):
                raise ValueError
        except ValueError:
            self.clear_goal()
            self.message.set("请填写 X、Y 坐标，单位为米，最多保留三位小数。")
            return
        self.select_target(point)

    def select_target(self, position, line=False):
        if self.local:
            if (self.pending or self.navigating or self.driving or not self.local_valid(time.monotonic())
                    or self.row["mode"] not in ("0", "3")):
                return
            distance = math.hypot(position[0] - self.pose.right_m, position[1] - self.pose.forward_m)
            if not 0.05 < distance <= 10:
                self.clear_goal()
                self.message.set("请选择距离小车超过 5 cm 且不超过 10 m 的目标。")
                return
            self.line_goal = line
            self.line_ref = self.pose if line else None
            self.show_target(position)
            if not line and self.want_armed and self.row["armed"] == "1":
                self.send_target(position)
                return
            self.message.set("目标已选。确认路径空旷，解锁后点击发送航点。")
            return
        if self.want_armed and self.row and self.row["armed"] == "1":
            self.send_target(position)
        else:
            self.show_target(position)
            self.message.set("已选中目标点。解锁后可发送。")

    def show_target(self, position):
        self.target = self.plot.target = position
        self.plot.draw()
        if self.local:
            self.updating_goal = True
            self.goal_x.set(f"{position[0]:.3f}")
            self.goal_y.set(f"{position[1]:.3f}")
            self.updating_goal = False
            self.show_remaining()
        else:
            self.coordinates.set(f"目标  {position[0]:.7f}, {position[1]:.7f}")

    def show_remaining(self):
        if self.target and self.pose and self.pose.epoch:
            x, y = self.target
            d = math.hypot(x - self.pose.right_m, y - self.pose.forward_m)
            if self.line_ref:
                a = math.radians(self.line_ref.yaw_deg)
                side = ((self.pose.right_m - self.line_ref.right_m) * math.cos(a) -
                        (self.pose.forward_m - self.line_ref.forward_m) * math.sin(a))
                yaw = self.pose.yaw_deg - self.line_ref.yaw_deg
                self.coordinates.set(f"余 {d:.3f} m  ·  估偏 {side*100:+.1f} cm  ·  {yaw:+.2f}°")
                return ("LINE5", x, y, round(d, 4), round(side, 4), round(yaw, 2))
            self.coordinates.set(f"({x:.3f}, {y:.3f}) m   ·   估距 {d*100:.1f} cm")
            return ("GOTO", x, y, round(d, 4), "", "")
        return ("",) * 6

    def can_navigate(self, now):
        return (not self.indoor and not self.navigating and self.driving is None and self.fresh(now) and
                self.want_armed and self.row["armed"] == "1" and self.row["ready"] == "1" and
                ((self.calibrated(now) and self.row["mode"] == "0") if self.local else
                 (self.row["gps_valid"] == "1" and self.row["heading_valid"] == "1")))

    def send_target(self, position=None):
        position = position or self.target
        if not position or not self.can_navigate(time.monotonic()):
            self.message.set("请先选点、标定并解锁。" if self.local else "发送航点需要车辆解锁、有效 GPS 与航向。")
            return
        try:
            speed = float(self.speed.get())
            if not 0 < speed <= (self.pose.limit_mps if self.local else 100):
                raise ValueError
        except ValueError:
            self.message.set("请输入大于零且在车辆已标定范围内的导航速度。")
            return
        a, b = position
        verb = "LINE5" if self.line_goal else "GOTO"
        cmd = (f"{verb},{self.pose.epoch},{a:.4f},{b:.4f},{speed:.8g}" if self.local
               else f"TARGET,{a:.7f},{b:.7f},{speed:.8g}")
        if self.request(cmd, "航点"):
            self.navigating = self.local
            self.show_target(position)

    def reset_motion(self):
        self.last_motion = None
        self.plot.reset()
        self.coordinates.set("等待起点")

    def update_motion(self, now):
        if not self.fresh(now) or self.row["imu_valid"] != "1" or self.yaw_sample[1] is None:
            self.reset_motion()
            return
        stamp, left, right = (int(self.row[key]) for key in ("time_ms", "left_count", "right_count"))
        yaw = self.yaw_sample[1]
        if self.last_motion:
            previous, old_left, old_right, old_yaw = self.last_motion
            if stamp == previous:
                return
            if stamp < previous or stamp - previous > 1000 or self.plot.position is None:
                self.reset_motion()
        if self.last_motion is None:
            self.start_yaw = yaw
            position = (0.0, 0.0)
        else:
            # Forward counts are negative on the left and positive on the right.
            distance = ((right - old_right) - (left - old_left)) * math.pi * 0.065 / (2 * 1320)
            angle = math.radians((old_yaw + yaw) / 2 - self.start_yaw)
            x, y = self.plot.position
            position = (x + distance * math.sin(angle), y + distance * math.cos(angle))
        self.last_motion = stamp, left, right, yaw
        self.plot.update_position(position, yaw - self.start_yaw, position != self.plot.position)
        self.coordinates.set(f"右向 {position[0]:+.3f} m   前向 {position[1]:+.3f} m")

    def receive_pose(self, payload, now):
        try:
            _, epoch, x, y, yaw, limit, phase = payload.split(",")
            pose = Pose(now, int(epoch), float(x), float(y), float(yaw), float(limit), int(phase))
        except ValueError:
            return
        if (pose.phase not in PHASES or not 0 <= pose.epoch <= 0xffffffff or
                not all(math.isfinite(v) and abs(v) < 1e7 for v in pose[2:6]) or
                not 0 <= pose.limit_mps <= 1.3 or not self.fresh(now)):
            return
        old, self.pose = self.pose, pose
        # LOC precedes PULSE. Never attribute the preceding step's sample to a new failure.
        if (not pose.phase or (pose.phase == 14 and old and old.phase != 14)
                or (1 <= pose.phase <= 6 and self.pulse and self.pulse[1] != pose.phase)):
            self.pulse = None
        if old is None or old.epoch != pose.epoch:
            self.reset_epoch = None
            self.clear_goal()
            self.goal_x.set("")
            self.goal_y.set("")
            self.plot.reset()
            if old and self.want_armed:
                self.stop("坐标原点变化，已发送停车。")
        if self.tuning and not self.pending and pose.phase >= 7:
            self.tuning = False
            self.message.set("标定通过。保持上电，放平静止后重设起点。" if pose.phase == 7
                             else f"标定停止 · {PHASES[pose.phase]}。")
        if pose.phase == 7 and pose.limit_mps and (not old or old.phase != 7 or old.limit_mps != pose.limit_mps):
            default = f"{min(200, math.floor(pose.limit_mps * 850)) / 1000:.3f}"
            self.speed.set(default)
            self.drive_speed.set(default)
        position = (pose.right_m, pose.forward_m) if pose.epoch else None
        self.plot.update_position(position, pose.yaw_deg, position != self.plot.position)
        selection = self.show_remaining()
        if self.track:
            try:
                last = self.pulse[2] if self.pulse and now - self.pulse[0] < 1 else ""
                self.track.writerow(dict(self.row, **dict(zip(RUN_FIELDS, pose[1:] + selection + (last,)))))
            except OSError as error:
                self.track = None
                self.message.set(f"轨迹文件写入失败。{error}")

    def receive(self, payload, now):
        if self.local and payload.startswith("PULSE,"):
            try:
                crossed = payload.endswith(",X")
                fields = payload.split(",")[1:]
                phase, pwm, pins, dl, dr, ms, *motion = map(int, fields[:-1] if crossed else fields)
            except ValueError:
                return
            if not (1 <= phase <= 6 and abs(pwm) <= 1000 and 0 <= pins <= 255
                    and 0 <= ms <= 320 and max(abs(dl), abs(dr)) <= 2**31):
                return
            levels = "?低高脉"
            ena, enb = levels[pins & 3], levels[(pins >> 2) & 3]
            direction = ''.join(str((pins >> i) & 1) for i in range(4, 8)) if pins else "----"
            wheel = "左" if phase in (1, 2, 5) else "右"
            if motion:
                if len(motion) != 3:
                    return
                travel, first, last = motion
                net = abs(dl if wheel == "左" else dr)
                if not (net <= travel <= 2**31 and (travel-net) % 2 == 0 and
                        (0 < first <= last <= ms if travel else first == last == 0)):
                    return
            info = (f"第{phase}步 {wheel}起始{pwm:+d}‰  EN {ena}/{enb}  IN {direction}  "
                    f"Δ {dl}/{dr}  {ms}ms")
            if crossed:
                info = "交叉接线 " + info
            self.pulse = now, phase, payload, info, pulse_failure(phase, pwm, pins, dl, dr, ms, *motion, crossed=crossed)
            return
        if self.local and payload.startswith("LOC,"):
            self.receive_pose(payload, now)
            return
        if payload.startswith("DRV,"):
            try:
                blocked, fault = map(int, payload.split(",")[1:])
            except ValueError:
                return
            if not (0 <= blocked <= 15 and 0 <= fault <= 3):
                return
            reasons = []
            if fault:
                side = ("", "左轮", "右轮", "双轮")[fault]
                reasons.append(f"上次停机因{side}反馈不足")
            if blocked:
                items = ("驱动方向", "编码器", "PID", "输出与速度上限")
                reasons.append("待确认 " + "、".join(
                    name for bit, name in enumerate(items) if blocked & (1 << bit)))
            self.drive_diag = (now, " · ".join(reasons))
            return
        if payload.startswith("YAW,"):
            value = payload[4:]
            if value == "CAL":
                self.yaw_sample = (now, None)
                self.yaw_zero = 0.0
            else:
                try:
                    angle = float(value)
                except ValueError:
                    return
                if math.isfinite(angle):
                    self.yaw_sample = (now, angle)
                else:
                    return
            if self.indoor:
                self.update_motion(now)
            return
        if payload.startswith("GPSD,"):
            try:
                received, sentences, used = map(int, payload.split(",")[1:])
            except ValueError:
                return
            if 0 <= received <= 0xffffffff and 0 <= sentences <= 0xffffffff and -1 <= used <= 99:
                satellites = "—" if used < 0 else str(used)
                self.gps_diag = (now, f"GPS 接收 {received} 字节  ·  有效报文 {sentences}  ·  参与定位 {satellites} 颗")
            return
        if payload in ("ACK", "ERR"):
            if self.pending:
                label, _ = self.pending
                self.pending = None
                if payload == "ERR":
                    self.reset_epoch = None
                    if self.want_armed or self.tuning:
                        self.stop(f"车辆拒绝{label}指令，已发送停车。")
                    else:
                        self.message.set(f"车辆拒绝{label}指令。")
                else:
                    self.message.set(f"车辆已接收{label}指令。")
            elif payload == "ERR" and self.tuning:
                self.stop("标定中断，已发送停车。")
            elif payload == "ERR" and self.want_armed:
                # KEEP is rejected when the firmware has already disarmed, including arrival.
                self.want_armed = False
                self.message.set("车辆已停止接收心跳，等待状态回传。")
            return

        row = telemetry_row(payload)
        if not row:
            return
        try:
            if (self.indoor or self.local) and (not 0 <= int(row["time_ms"]) <= 0xffffffff or
                                any(not -2**31 <= int(row[k]) < 2**31 for k in ("left_count", "right_count"))):
                return
            if (row["mode"] not in MODES or any(row[k] not in ("0", "1") for k in
                    ("ready", "armed", "gps_valid", "imu_valid", "heading_valid"))):
                return
            for key in ("latitude", "longitude", "left_mps", "right_mps",
                        "roll_deg", "pitch_deg", "heading_deg"):
                row[key] = float(row[key])
                if not math.isfinite(row[key]):
                    return
            if not (-90 <= row["latitude"] <= 90 and -180 <= row["longitude"] <= 180):
                return
        except ValueError:
            return

        prior = self.row
        self.row, self.last_rx = row, now
        if self.driving is not None and (row["ready"] != "1" or row["armed"] != "1" or
                                         row["mode"] not in ("0", "1")):
            self.stop("车辆状态变化，已取消手动行驶并发送停车。")
        if prior and prior["armed"] == "1" and row["armed"] == "0":
            if self.local and self.navigating and row["mode"] == "0":
                self.message.set("导航已停止，未确认到达。请查看估距和车辆状态。")
            else:
                self.message.set("车辆已到达并停车。" if row["mode"] == "3" else "车辆已退出解锁。")
            self.navigating = False
            self.want_armed = False
        if self.local:
            return
        position = (row["latitude"], row["longitude"]) if row["gps_valid"] == "1" else None
        heading = row["heading_deg"] if row["heading_valid"] == "1" else None
        new_fix = bool(position and row["fix_ms"] != self.last_fix)
        if new_fix:
            self.last_fix = row["fix_ms"]
            if self.track:
                try:
                    self.track.writerow(row)
                except OSError as error:
                    self.track = None
                    self.message.set(f"轨迹文件写入失败。{error}")
        if not self.indoor:
            self.plot.update_position(position, heading, new_fix)

    def draw_instruments(self, row):
        canvas = self.instruments
        canvas.delete("all")
        cx, cy = 32, 30
        radius = 24
        canvas.create_oval(cx - radius, cy - radius, cx + radius, cy + radius, outline=GRID)
        canvas.create_line(cx - 5, cy, cx + 5, cy, fill=MUTED)
        if row and row["imu_valid"] == "1":
            angle = math.radians(row["roll_deg"])
            shift = max(-18, min(18, row["pitch_deg"] * 0.4))
            width = math.sqrt(radius * radius - shift * shift)
            ox, oy = cx - shift * math.sin(angle), cy + shift * math.cos(angle)
            dx, dy = width * math.cos(angle), width * math.sin(angle)
            canvas.create_line(ox - dx, oy - dy, ox + dx, oy + dy, fill=TEAL, width=2)

        x0, x1 = 86, max(106, canvas.winfo_width() - 15)
        mid = (x0 + x1) / 2
        canvas.create_line(mid, 11, mid, 50, fill=MUTED)
        for y, key, label, color in ((20, "left_mps", "左", TEAL),
                                      (41, "right_mps", "右", "#79aef2")):
            canvas.create_text(72, y, text=label, fill=MUTED, font=(FONT, 9))
            canvas.create_line(x0, y, x1, y, fill=GRID, width=7)
            if row:
                maximum = max(0.5, abs(row["left_mps"]), abs(row["right_mps"]))
                end = mid + row[key] / maximum * (x1 - x0) / 2
                if abs(end - mid) > 0.5:
                    canvas.create_line(mid, y, end, y, fill=color, width=7)

    def refresh(self, now):
        live = self.fresh(now)
        row = self.row if live else None
        current = live and self.gps_diag and now - self.gps_diag[0] < 3
        self.gps_status.set(self.gps_diag[1] if current else "")
        if not live:
            self.drive_diag = None
        recent = self.drive_diag and now - self.drive_diag[0] < 3
        self.drive_status.set(self.drive_diag[1] if recent else "")
        yaw_live = live and self.yaw_sample and now - self.yaw_sample[0] < 1
        if not yaw_live:
            self.yaw_zero = 0.0
        self.zero_btn.configure(state="normal" if self.can_zero(now) else "disabled")
        if self.indoor and self.last_motion and not yaw_live:
            self.reset_motion()
        heading = "待标定"
        if live and row["heading_valid"] == "1":
            heading = f"真北 {row['heading_deg']:.1f}°"
        elif yaw_live:
            angle = self.yaw_sample[1]
            heading = "保持静止 5 秒" if angle is None else f"相对 {angle-self.yaw_zero:+.2f}°"
        self.link_status.set("遥测在线" if live else ("等待遥测" if self.port else "未连接"))
        notice = self.message.get()
        if live and notice in (WAITING_TEL, STALE_TEL):
            self.message.set(LIVE_TEL)
        elif not live and self.port and notice == LIVE_TEL:
            self.message.set(STALE_TEL)
        if live:
            state = MODES[row["mode"]]
            if row["armed"] == "1":
                state += "  ·  已解锁"
            elif row["ready"] == "0":
                state += "  ·  未就绪"
            metrics = {
                "state": state,
                "gps": (f"{row['latitude']:.7f}, {row['longitude']:.7f}"
                        if row["gps_valid"] == "1" else "定位无效"),
                "speed": f"{row['left_mps']:.3f} / {row['right_mps']:.3f} m/s",
                "counts": f"{row['left_count']} / {row['right_count']}",
                "pose": (f"{row['roll_deg']:.1f}° / {row['pitch_deg']:.1f}°"
                         if row["imu_valid"] == "1" else "姿态无效"),
                "heading": heading,
            }
        else:
            metrics = dict.fromkeys(self.metrics, "—")
        for name, value in metrics.items():
            self.metrics[name].set(value)
        if self.last_instruments is not row:
            self.last_instruments = row
            self.draw_instruments(row)

        free = self.pending is None and now >= self.quiet_until
        can_arm = free and live and self.calibrated(now) and row["ready"] == "1" and row["armed"] == "0"
        can_heading = free and live and row["imu_valid"] == "1" and row["armed"] == "0"
        if self.yaw_sample:
            can_heading = can_heading and yaw_live and self.yaw_sample[1] is not None
        if self.local:
            can_heading = self.can_setup(now)
            self.zero_btn.configure(state="normal" if can_heading else "disabled")
            for widget in (*self.coord_inputs, self.precise_button):
                widget.configure(state="normal" if can_heading else "disabled")
            selectable = self.local_valid(now) and free and not self.navigating and row["mode"] in ("0", "3")
            self.five_button.configure(state="normal" if selectable else "disabled")
            self.metrics["gps"].set("—")
            self.gps_status.set("已解锁 · 点图即行驶 · Esc 停车" if live and self.want_armed and
                                row["armed"] == "1" and row["mode"] == "0" else
                                "室内里程计 · 右为 X 正向，前为 Y 正向")
            if self.pose_live(now):
                p = self.pose
                status = PHASES[p.phase]
                if self.pulse and now - self.pulse[0] < 1 and p.phase not in (0, 7):
                    self.gps_status.set(self.pulse[3])
                    if p.phase == 14:
                        status = self.pulse[4]
                if p.phase == 7:
                    status += f"  ·  轮速上限 {p.limit_mps:.4f} m/s"
                if p.epoch:
                    self.metrics["gps"].set(f"{p.right_m:+.3f} / {p.forward_m:+.3f}")
                    self.metrics["heading"].set(f"相对 {p.yaw_deg:+.2f}°")
                elif self.row["mode"] != "4":
                    status = "保持静止，等待航向"
                if recent and "反馈不足" in self.drive_diag[1] and p.phase == 7:
                    status += " · " + self.drive_diag[1]
                self.drive_status.set(status)
            else:
                self.drive_status.set("等待 V6 室内数据")
                if self.plot.position is not None:
                    self.plot.update_position(None, None, False)
        can_send = free and self.target is not None and self.can_navigate(now)
        drive_enabled = self.can_drive(now)
        for name, button in self.drive_buttons.items():
            held = self.driving == name
            button.state(["!disabled" if held or drive_enabled else "disabled",
                          "pressed" if held else "!pressed"])
        for button, enabled in ((self.arm_button, can_arm), (self.heading_button, can_heading),
                                (self.send_button, can_send), (self.stop_button, bool(self.port))):
            button.state(["!disabled" if enabled and not self.indoor else "disabled"])

    def poll(self):
        now = time.monotonic()
        if self.port:
            if (self.want_armed or self.tuning) and (not self.fresh(now) or
                                                    (self.local and not self.pose_live(now))):
                self.stop("遥测超时，已停止心跳并发送停车。")
            self.poll_serial(now)
        self.refresh(now)
        self.root.after(40, self.poll)

    def poll_serial(self, now):
        if not self.port:
            return
        try:
            data = self.port.read(min(self.port.in_waiting, 4096))
        except OSError as error:
            self.disconnect(f"串口读取失败。{error}")
            return
        for payload in self.stream.receive(data):
            self.receive(payload, now)
            if not self.port:
                return
        if self.pending and now - self.pending[1] >= LINK_TIMEOUT:
            self.stop("车辆回复超时，已发送停车。")
        elif self.tuning and not self.pending and now - self.last_tick >= 0.12 and self.transmit("TICK"):
            self.last_tick = now
        elif (not self.pending and self.want_armed and self.row and self.row["armed"] == "1" and
              now - self.last_keep >= 0.25 and self.transmit("KEEP")):
            self.last_keep = now
        if self.plot.position is not None and not self.fresh(now):
            self.plot.update_position(None, None, False)

    def close(self):
        self.disconnect("已退出。")
        self.root.destroy()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", help="open a serial port at startup, e.g. COM5")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--track", help="create a CSV file for GPS or local telemetry")
    parser.add_argument("--record", action="store_true", help="create a timestamped CSV in records")
    parser.add_argument("--demo", action="store_true", help="use simulated telemetry and commands")
    parser.add_argument("--indoor", action="store_true", help="read-only wheel and yaw odometry")
    parser.add_argument("--local", action="store_true", help="V6 on-board odometry and indoor control")
    args = parser.parse_args()
    if args.local and (args.indoor or args.demo):
        parser.error("--local is separate from --indoor and --demo")
    if args.record and args.track:
        parser.error("choose either --record or --track")
    if args.indoor and args.demo:
        parser.error("--indoor requires real telemetry")
    if args.demo and args.port:
        parser.error("--demo and --port are mutually exclusive")
    try:
        with ExitStack() as stack:
            track = None
            if args.record:
                directory = Path(__file__).resolve().parents[1] / "records"
                directory.mkdir(exist_ok=True)
                args.track = directory / datetime.now().strftime("car_%Y%m%d_%H%M%S_%f.csv")
            if args.track:
                output = stack.enter_context(open(args.track, "x", newline="", encoding="utf-8",
                                                  buffering=1))
                track = csv.DictWriter(output, fieldnames=TEL_FIELDS + (RUN_FIELDS if args.local else ()))
                track.writeheader()
            root = tk.Tk()
            GroundStation(root, args, track)
            root.mainloop()
    except (OSError, tk.TclError) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
