#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""CW32L012 电机上位机（UART1 115200 8N1）。

依赖：Python 3.9+；串口功能需要 pyserial（pip install pyserial）。
未安装 pyserial 时仍可启动界面并使用演示数据，便于联调 UI。
"""
from __future__ import annotations

import queue
import re
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk

try:
    import serial
    from serial.tools import list_ports
except ImportError:  # UI can still run in demo mode
    serial = None
    list_ports = None

TELEMETRY_RE = re.compile(
    r"st=(?P<st>-?\d+)\s+flt=(?P<flt>-?\d+)\s+trip=(?P<trip>-?\d+)\s+"
    r"eos/ms=(?P<eos>-?\d+)\s+ok=(?P<ok>-?\d+)\s+rpm=(?P<rpm>-?\d+)\s+"
    r"vbus=(?P<vbus>-?\d+)mV\s+ia=(?P<ia>-?\d+)mA\s+ib=(?P<ib>-?\d+)mA\s+"
    r"id=(?P<id>-?\d+)mA\s+iq=(?P<iq>-?\d+)mA\s+hfi=(?P<hfi>-?\d+)uA\s+"
    r"psi=(?P<psi>-?\d+)uWb"
)
STATES = {0: "IDLE", 1: "ALIGN", 2: "IF_RAMP", 3: "BLEND", 4: "RUN", 5: "FAULT", 6: "HFI_CHECK", 7: "HFI_RUN"}
FAULTS = {0: "无故障", 1: "过流", 2: "母线过压/欠压", 3: "磁链交接失败", 4: "启动超时/失速", 5: "ADC 校准失败", 6: "ADC 采样异常", 7: "电流通道贴轨", 8: "板级锁存"}


class SerialWorker:
    def __init__(self, on_line, on_state):
        self.on_line, self.on_state = on_line, on_state
        self.ser = None
        self.stop_event = threading.Event()
        self.thread = None

    def open(self, port, baud):
        if serial is None:
            raise RuntimeError("未安装 pyserial：请执行 pip install pyserial")
        self.ser = serial.Serial(port, baudrate=baud, timeout=0.2)
        self.stop_event.clear()
        self.thread = threading.Thread(target=self._read_loop, daemon=True)
        self.thread.start()
        self.on_state(True, f"已连接 {port}")

    def close(self):
        self.stop_event.set()
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None
        self.on_state(False, "未连接")

    def send(self, command):
        if not self.ser or not self.ser.is_open:
            return False
        self.ser.write((command.strip() + "\r\n").encode("ascii"))
        return True

    def _read_loop(self):
        while not self.stop_event.is_set() and self.ser:
            try:
                line = self.ser.readline()
                if line:
                    self.on_line(line.decode("utf-8", errors="replace").strip())
            except Exception as exc:
                self.on_line(f"[串口错误] {exc}")
                break


class MotorHost(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("CW32L012 电机上位机")
        self.geometry("1050x680")
        self.minsize(900, 580)
        self.worker = SerialWorker(self.handle_line, self.connection_state)
        self.demo = False
        self.demo_after = None
        self.last_data = {}
        self.log_queue = queue.Queue()
        self._build_style()
        self._build_ui()
        self.refresh_ports()
        self.after(100, self._drain_log)
        self.protocol("WM_DELETE_WINDOW", self.on_close)

    def _build_style(self):
        style = ttk.Style(self)
        try:
            style.theme_use("clam")
        except tk.TclError:
            pass
        style.configure("Title.TLabel", font=("Microsoft YaHei", 18, "bold"))
        style.configure("Card.TLabelframe", padding=10)
        style.configure("Value.TLabel", font=("Consolas", 17, "bold"), foreground="#146c94")
        style.configure("Danger.TButton", foreground="#b42318")

    def _build_ui(self):
        top = ttk.Frame(self, padding=(14, 10)); top.pack(fill="x")
        ttk.Label(top, text="CW32L012 电机上位机", style="Title.TLabel").pack(side="left")
        ttk.Label(top, text="UART1 · 115200 8N1", foreground="#666").pack(side="left", padx=18)
        conn = ttk.LabelFrame(self, text="连接", style="Card.TLabelframe"); conn.pack(fill="x", padx=14, pady=(0, 8))
        ttk.Label(conn, text="串口").pack(side="left")
        self.port_box = ttk.Combobox(conn, width=18, state="readonly"); self.port_box.pack(side="left", padx=6)
        ttk.Button(conn, text="刷新", command=self.refresh_ports).pack(side="left")
        ttk.Label(conn, text="波特率").pack(side="left", padx=(18, 4))
        self.baud_box = ttk.Combobox(conn, width=10, values=["115200", "57600", "38400"], state="readonly"); self.baud_box.set("115200"); self.baud_box.pack(side="left")
        self.connect_btn = ttk.Button(conn, text="连接", command=self.toggle_connection); self.connect_btn.pack(side="left", padx=10)
        ttk.Button(conn, text="演示模式", command=self.toggle_demo).pack(side="left")
        self.conn_label = ttk.Label(conn, text="未连接", foreground="#b42318"); self.conn_label.pack(side="right", padx=8)

        main = ttk.Frame(self, padding=(14, 0)); main.pack(fill="both", expand=True)
        left = ttk.Frame(main); left.pack(side="left", fill="both", expand=True)
        right = ttk.Frame(main, width=310); right.pack(side="right", fill="y", padx=(12, 0)); right.pack_propagate(False)

        cards = ttk.Frame(left); cards.pack(fill="x")
        self.value_labels = {}
        for key, title, unit in [("rpm", "转速", "RPM"), ("vbus", "母线电压", "V"), ("ia", "A相电流", "A"), ("ib", "B相电流", "A")]:
            frame = ttk.LabelFrame(cards, text=title, style="Card.TLabelframe"); frame.pack(side="left", fill="x", expand=True, padx=(0, 8))
            value = ttk.Label(frame, text="--", style="Value.TLabel"); value.pack(anchor="center")
            ttk.Label(frame, text=unit, foreground="#777").pack(anchor="center")
            self.value_labels[key] = value

        status = ttk.LabelFrame(left, text="运行状态", style="Card.TLabelframe"); status.pack(fill="x", pady=10)
        self.state_var = tk.StringVar(value="IDLE")
        self.fault_var = tk.StringVar(value="无故障")
        self.observer_var = tk.StringVar(value="--")
        for label, var in [("状态", self.state_var), ("故障", self.fault_var), ("观测器", self.observer_var)]:
            ttk.Label(status, text=label + "：").pack(side="left", padx=(0, 3)); ttk.Label(status, textvariable=var, font=("Microsoft YaHei", 11, "bold")).pack(side="left", padx=(0, 28))

        plot = ttk.LabelFrame(left, text="实时趋势（最近 60 点）", style="Card.TLabelframe"); plot.pack(fill="both", expand=True)
        self.canvas = tk.Canvas(plot, background="#101820", highlightthickness=0); self.canvas.pack(fill="both", expand=True)
        self.samples = []

        control = ttk.LabelFrame(right, text="电机控制", style="Card.TLabelframe"); control.pack(fill="x")
        ttk.Label(control, text="目标转速 (RPM)").pack(anchor="w")
        row = ttk.Frame(control); row.pack(fill="x", pady=5)
        self.speed_var = tk.StringVar(value="100")
        ttk.Entry(row, textvariable=self.speed_var, width=10).pack(side="left")
        ttk.Button(row, text="设定", command=self.set_speed).pack(side="left", padx=5)
        ttk.Button(control, text="启动 START", command=lambda: self.command("start")).pack(fill="x", pady=3)
        ttk.Button(control, text="停止 STOP", style="Danger.TButton", command=lambda: self.command("stop")).pack(fill="x", pady=3)
        ttk.Button(control, text="故障清除 CLEAR", command=lambda: self.command("clear")).pack(fill="x", pady=3)
        ttk.Separator(right).pack(fill="x", pady=12)
        diag = ttk.LabelFrame(right, text="诊断", style="Card.TLabelframe"); diag.pack(fill="x")
        ttk.Button(diag, text="读取状态 status", command=lambda: self.command("status")).pack(fill="x", pady=3)
        ttk.Button(diag, text="读取采样 probe", command=lambda: self.command("probe")).pack(fill="x", pady=3)
        ttk.Button(diag, text="帮助 help", command=lambda: self.command("help")).pack(fill="x", pady=3)
        ttk.Label(right, text="串口日志", font=("Microsoft YaHei", 10, "bold")).pack(anchor="w", pady=(14, 4))
        self.log = tk.Text(right, height=12, width=42, state="disabled", background="#f7f7f7", font=("Consolas", 9))
        self.log.pack(fill="both", expand=True)

    def refresh_ports(self):
        ports = [p.device for p in list_ports.comports()] if list_ports else []
        self.port_box["values"] = ports or ["COM3", "COM4"]
        if not self.port_box.get(): self.port_box.current(0)

    def toggle_connection(self):
        if self.worker.ser:
            self.worker.close(); self.connect_btn.config(text="连接"); return
        try:
            self.worker.open(self.port_box.get(), int(self.baud_box.get()))
            self.connect_btn.config(text="断开")
        except Exception as exc:
            messagebox.showerror("连接失败", str(exc))

    def toggle_demo(self):
        self.demo = not self.demo
        if self.demo:
            self.conn_label.config(text="演示模式", foreground="#146c94")
            self._log("[演示] 已启用，不会向硬件发送命令")
            self._demo_tick()
        else:
            if self.demo_after: self.after_cancel(self.demo_after)
            self.conn_label.config(text="未连接", foreground="#b42318")

    def _demo_tick(self):
        if not self.demo: return
        now = time.time(); rpm = int(180 + 80 * __import__('math').sin(now / 3))
        line = f"st=4 flt=0 trip=0 eos/ms=5 ok=1 rpm={rpm} vbus=12000mV ia=120mA ib=-80mA id=20mA iq=140mA hfi=320uA psi=410uWb"
        self.handle_line(line); self.demo_after = self.after(500, self._demo_tick)

    def command(self, text):
        if self.demo:
            self._log("[演示发送] " + text); return
        if not self.worker.send(text): self._log("[未连接] " + text)
        else: self._log("> " + text)

    def set_speed(self):
        try: speed = int(float(self.speed_var.get()))
        except ValueError:
            messagebox.showwarning("输入错误", "请输入整数转速"); return
        self.command(f"speed {max(0, speed)}")

    def handle_line(self, line):
        self.log_queue.put(line)
        match = TELEMETRY_RE.search(line)
        if match: self.after(0, self.update_telemetry, {k: int(v) for k, v in match.groupdict().items()})

    def update_telemetry(self, data):
        self.last_data = data
        self.value_labels["rpm"].config(text=str(data["rpm"]))
        self.value_labels["vbus"].config(text=f"{data['vbus'] / 1000:.2f}")
        self.value_labels["ia"].config(text=f"{data['ia'] / 1000:.3f}")
        self.value_labels["ib"].config(text=f"{data['ib'] / 1000:.3f}")
        self.state_var.set(STATES.get(data["st"], f"未知({data['st']})"))
        self.fault_var.set(FAULTS.get(data["flt"], f"故障码 {data['flt']}"))
        self.observer_var.set("正常" if data["ok"] else "未通过")
        self.samples.append(data["rpm"]); self.samples = self.samples[-60:]; self.draw_plot()

    def draw_plot(self):
        self.canvas.delete("all"); w, h = max(1, self.canvas.winfo_width()), max(1, self.canvas.winfo_height())
        for y in (h * .25, h * .5, h * .75): self.canvas.create_line(0, y, w, y, fill="#263746")
        if len(self.samples) < 2: return
        maxv = max(100, max(self.samples)); pts = []
        for i, value in enumerate(self.samples): pts += [i * w / 59, h - 12 - value / maxv * (h - 24)]
        self.canvas.create_line(*pts, fill="#4cc9f0", width=2, smooth=True)
        self.canvas.create_text(8, 8, anchor="nw", text=f"{self.samples[-1]} RPM", fill="#bdefff")

    def connection_state(self, connected, text):
        self.after(0, lambda: self.conn_label.config(text=text, foreground="#16803c" if connected else "#b42318"))

    def _log(self, line):
        self.log_queue.put(line)

    def _drain_log(self):
        try:
            while True:
                line = self.log_queue.get_nowait()
                self.log.config(state="normal"); self.log.insert("end", line + "\n"); self.log.see("end"); self.log.config(state="disabled")
        except queue.Empty: pass
        self.after(100, self._drain_log)

    def on_close(self):
        self.worker.close(); self.destroy()


if __name__ == "__main__":
    MotorHost().mainloop()
