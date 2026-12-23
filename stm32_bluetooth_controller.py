"""
STM32 小车蓝牙遥控上位机
依赖：Python 3.9+、pyserial
安装：py -m pip install pyserial
运行：py stm32_bluetooth_controller.py

协议（每条命令独立一行）：
F 前进；B 后退；L 原地左转；R 原地右转；S 停止；Q 查询状态
注意：小车固件与 HC-06 蓝牙模块的串口波特率必须一致。
工程审查记录显示固件 USART1 实际为 115200 8N1，但模块曾记录为 9600；
因此界面提供波特率选择，默认 115200，请按实物模块配置选择。
"""

import tkinter as tk
from tkinter import ttk, messagebox
import time
import queue

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    serial = None
    list_ports = None


APP_TITLE = "STM32 小车蓝牙遥控"
SEND_INTERVAL_MS = 100
READ_POLL_MS = 30
BAUD_RATES = ("115200", "9600", "57600", "38400", "19200", "4800")


class CarController:
    def __init__(self, root):
        self.root = root
        self.root.title(APP_TITLE)
        self.root.geometry("760x650")
        self.root.minsize(680, 590)

        self.ser = None
        self.running_direction = None
        self.repeat_job = None
        self.read_job = None
        self.last_tx = ""
        self.rx_queue = queue.Queue()
        self.closing = False
        self._focus_check_job = None

        self.port_var = tk.StringVar()
        self.baud_var = tk.StringVar(value="115200")
        self.connection_var = tk.StringVar(value="未连接")
        self.feedback_var = tk.StringVar(value="等待小车反馈")
        self.command_var = tk.StringVar(value="当前指令：STOP")
        self._build_ui()
        self.refresh_ports()

        self.root.bind("<FocusOut>", self._on_focus_out)
        self.root.bind("<FocusIn>", self._on_focus_in)
        self.root.bind("<KeyPress>", self._on_key_press)
        self.root.bind("<KeyRelease>", self._on_key_release)
        self.root.protocol("WM_DELETE_WINDOW", self.close)
        self.root.after(READ_POLL_MS, self._poll_serial)

    def _build_ui(self):
        style = ttk.Style()
        try:
            style.theme_use("clam")
        except tk.TclError:
            pass

        outer = ttk.Frame(self.root, padding=16)
        outer.pack(fill="both", expand=True)

        ttk.Label(outer, text="STM32 小车蓝牙遥控",
                  font=("Microsoft YaHei UI", 19, "bold")).pack(anchor="w")
        ttk.Label(outer, text="按住方向持续发送 · 松开立即停车 · 实时查看串口反馈",
                  foreground="#555").pack(anchor="w", pady=(2, 14))

        conn = ttk.LabelFrame(outer, text="蓝牙串口连接", padding=12)
        conn.pack(fill="x", pady=(0, 12))

        row = ttk.Frame(conn)
        row.pack(fill="x")
        ttk.Label(row, text="串口").pack(side="left")
        self.port_box = ttk.Combobox(row, textvariable=self.port_var,
                                     width=16, state="readonly")
        self.port_box.pack(side="left", padx=(6, 12))
        ttk.Button(row, text="刷新", command=self.refresh_ports).pack(side="left")

        ttk.Label(row, text="波特率").pack(side="left", padx=(18, 0))
        self.baud_box = ttk.Combobox(row, textvariable=self.baud_var,
                                     values=BAUD_RATES, width=10, state="readonly")
        self.baud_box.pack(side="left", padx=6)

        self.connect_button = ttk.Button(row, text="连接", command=self.toggle_connection)
        self.connect_button.pack(side="left", padx=(12, 0))
        ttk.Label(conn, textvariable=self.connection_var,
                  foreground="#176b3a").pack(anchor="w", pady=(9, 0))
        ttk.Label(conn,
                  text="串口参数：8 数据位 / 无校验 / 1 停止位。先确认 HC-06 与固件波特率一致。",
                  foreground="#666", wraplength=680).pack(anchor="w", pady=(4, 0))

        control = ttk.LabelFrame(outer, text="方向控制（也可使用键盘 W/A/S/D 或方向键）",
                                 padding=12)
        control.pack(fill="x", pady=(0, 12))

        pad = ttk.Frame(control)
        pad.pack(pady=4)
        self._make_direction_button(pad, "▲\n前进  F", "F", 0, 1)
        self._make_direction_button(pad, "◀\n左转  L", "L", 1, 0)
        self._make_direction_button(pad, "■\n停止  S", "S", 1, 1, stop=True)
        self._make_direction_button(pad, "▶\n右转  R", "R", 1, 2)
        self._make_direction_button(pad, "▼\n后退  B", "B", 2, 1)

        arc = ttk.Frame(control)
        arc.pack(pady=(8, 0))
        self._make_direction_button(arc, "左弧线  G", "G", 0, 0)
        self._make_direction_button(arc, "右弧线  I", "I", 0, 1)
        ttk.Label(control, text="鼠标：按住方向按钮运动，松开即发送 S。窗口失焦、断开连接或关闭程序也会发送 S。",
                  foreground="#555", wraplength=690).pack(anchor="w", pady=(10, 0))

        status = ttk.LabelFrame(outer, text="小车状态", padding=12)
        status.pack(fill="x", pady=(0, 12))
        ttk.Label(status, textvariable=self.command_var,
                  font=("Microsoft YaHei UI", 12, "bold")).pack(anchor="w")
        ttk.Label(status, textvariable=self.feedback_var,
                  foreground="#155a9c", wraplength=690).pack(anchor="w", pady=(7, 0))
        tools = ttk.Frame(status)
        tools.pack(anchor="w", pady=(10, 0))
        ttk.Button(tools, text="查询状态  Q", command=self.query_status).pack(side="left")
        ttk.Button(tools, text="清空反馈", command=self.clear_feedback).pack(side="left", padx=8)

        log_frame = ttk.LabelFrame(outer, text="串口收发日志", padding=8)
        log_frame.pack(fill="both", expand=True)
        self.log = tk.Text(log_frame, height=9, wrap="word", state="disabled",
                           font=("Consolas", 9))
        scroll = ttk.Scrollbar(log_frame, orient="vertical", command=self.log.yview)
        self.log.configure(yscrollcommand=scroll.set)
        self.log.pack(side="left", fill="both", expand=True)
        scroll.pack(side="right", fill="y")

        ttk.Label(outer,
                  text="安全提示：首次测试请架空车轮；确保急停可用，确认方向与实车一致后再落地测试。",
                  foreground="#a14b00", wraplength=700).pack(anchor="w", pady=(10, 0))

    def _make_direction_button(self, parent, label, command, row, col, stop=False):
        btn = tk.Button(parent, text=label, width=13, height=2,
                        font=("Microsoft YaHei UI", 10, "bold"),
                        relief="raised", bd=2,
                        bg="#f4dede" if stop else "#e8eef7",
                        activebackground="#f2caca" if stop else "#d5e3f5")
        btn.grid(row=row, column=col, padx=5, pady=4, ipadx=3, ipady=3)
        if stop:
            btn.bind("<ButtonPress-1>", lambda e: self.stop_motion(force=True))
        else:
            btn.bind("<ButtonPress-1>", lambda e, c=command: self.start_motion(c))
            btn.bind("<ButtonRelease-1>", lambda e: self.stop_motion())
            btn.bind("<Leave>", lambda e: self.stop_motion() if self.running_direction else None)

    def _log(self, message):
        stamp = time.strftime("%H:%M:%S")
        self.log.configure(state="normal")
        self.log.insert("end", f"[{stamp}] {message}\n")
        self.log.see("end")
        # 防止日志无限增长
        lines = int(self.log.index("end-1c").split(".")[0])
        if lines > 500:
            self.log.delete("1.0", f"{lines-400}.0")
        self.log.configure(state="disabled")

    def refresh_ports(self):
        if list_ports is None:
            return
        ports = [p.device for p in list_ports.comports()]
        self.port_box["values"] = ports
        if ports and self.port_var.get() not in ports:
            self.port_var.set(ports[0])
        elif not ports:
            self.port_var.set("")
        self._log("已刷新串口列表：" + (", ".join(ports) if ports else "未发现串口"))

    def toggle_connection(self):
        if self.ser and self.ser.is_open:
            self.disconnect()
            return
        if serial is None:
            messagebox.showerror("缺少依赖", "请先运行：py -m pip install pyserial")
            return
        port = self.port_var.get().strip()
        if not port:
            messagebox.showwarning("请选择串口", "请先刷新并选择蓝牙对应的 COM 端口。")
            return
        try:
            self.ser = serial.Serial(
                port=port,
                baudrate=int(self.baud_var.get()),
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=0,
                write_timeout=0.15
            )
            self.connection_var.set(f"已连接：{port} @ {self.baud_var.get()} 8N1")
            self.connect_button.configure(text="断开")
            self._log(f"串口已连接：{port} @ {self.baud_var.get()} 8N1")
            self.feedback_var.set("已连接，等待小车反馈")
        except Exception as exc:
            self.ser = None
            messagebox.showerror("连接失败", str(exc))
            self._log(f"连接失败：{exc}")

    def _send(self, command):
        if not self.ser or not self.ser.is_open:
            self._log(f"未连接，未发送 {command}")
            return False
        try:
            payload = (command + "\n").encode("ascii")
            self.ser.write(payload)
            self.last_tx = command
            self._log(f"发送 → {command}")
            return True
        except Exception as exc:
            self._log(f"发送失败：{exc}")
            self.disconnect(send_stop=False)
            return False

    def start_motion(self, command):
        if command not in ("F", "B", "L", "R", "G", "I"):
            return
        if not self.ser or not self.ser.is_open:
            self.feedback_var.set("尚未连接蓝牙串口")
            return
        if self.running_direction == command:
            return
        self._cancel_repeat()
        self.running_direction = command
        self.command_var.set(f"当前指令：{command}（按住发送）")
        self._send(command)
        self._schedule_repeat()

    def _schedule_repeat(self):
        self._cancel_repeat()
        if self.running_direction:
            self.repeat_job = self.root.after(SEND_INTERVAL_MS, self._repeat_motion)

    def _repeat_motion(self):
        self.repeat_job = None
        if self.running_direction:
            self._send(self.running_direction)
            self._schedule_repeat()

    def _cancel_repeat(self):
        if self.repeat_job is not None:
            try:
                self.root.after_cancel(self.repeat_job)
            except tk.TclError:
                pass
            self.repeat_job = None

    def stop_motion(self, force=False):
        had_motion = self.running_direction is not None
        self.running_direction = None
        self._cancel_repeat()
        self.command_var.set("当前指令：STOP")
        if (had_motion or force) and self.ser and self.ser.is_open:
            self._send("S")

    def query_status(self):
        if self.ser and self.ser.is_open:
            self._send("Q")
        else:
            self.feedback_var.set("请先连接蓝牙串口")

    def disconnect(self, send_stop=True):
        if send_stop:
            self.stop_motion()
        else:
            self.running_direction = None
            self._cancel_repeat()
        if self.ser:
            try:
                if self.ser.is_open:
                    self.ser.close()
            except Exception:
                pass
        self.ser = None
        self.connection_var.set("未连接")
        self.connect_button.configure(text="连接")
        self._log("串口已断开")

    def _poll_serial(self):
        if self.closing:
            return
        if self.ser and self.ser.is_open:
            try:
                waiting = self.ser.in_waiting
                if waiting:
                    data = self.ser.read(waiting)
                    text = data.decode("utf-8", errors="replace")
                    for line in text.replace("\r", "\n").split("\n"):
                        line = line.strip()
                        if line:
                            self.feedback_var.set(line)
                            self._log(f"接收 ← {line}")
            except Exception as exc:
                self._log(f"接收失败：{exc}")
                self.disconnect(send_stop=False)
        self.read_job = self.root.after(READ_POLL_MS, self._poll_serial)

    def _on_key_press(self, event):
        keymap = {
            "Up": "F", "w": "F", "W": "F",
            "Down": "B", "s": "B", "S": "B",
            "Left": "L", "a": "L", "A": "L",
            "Right": "R", "d": "R", "D": "R",
        }
        command = keymap.get(event.keysym)
        if command and self.running_direction is None:
            self.start_motion(command)

    def _on_key_release(self, event):
        motion_keys = {"Up", "Down", "Left", "Right", "w", "W", "s", "S", "a", "A", "d", "D"}
        if event.keysym in motion_keys:
            self.stop_motion()

    def _on_focus_out(self, _event):
        # 延迟检查，避免窗口内部控件切换焦点时误触发；真正切到其他窗口则停车。
        if self._focus_check_job is not None:
            self.root.after_cancel(self._focus_check_job)
        self._focus_check_job = self.root.after(80, self._check_focus)

    def _check_focus(self):
        self._focus_check_job = None
        try:
            if self.root.focus_displayof() is None:
                self.stop_motion()
        except tk.TclError:
            self.stop_motion()

    def _on_focus_in(self, _event):
        if self._focus_check_job is not None:
            try:
                self.root.after_cancel(self._focus_check_job)
            except tk.TclError:
                pass
            self._focus_check_job = None

    def clear_feedback(self):
        self.feedback_var.set("等待小车反馈")
        self.log.configure(state="normal")
        self.log.delete("1.0", "end")
        self.log.configure(state="disabled")

    def close(self):
        self.closing = True
        self.stop_motion()
        if self.read_job is not None:
            try:
                self.root.after_cancel(self.read_job)
            except tk.TclError:
                pass
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
        self.root.destroy()


def main():
    root = tk.Tk()
    CarController(root)
    root.mainloop()


if __name__ == "__main__":
    main()
