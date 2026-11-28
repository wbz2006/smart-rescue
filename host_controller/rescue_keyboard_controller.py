import queue
import math
import struct
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk
from tkinter.scrolledtext import ScrolledText

import serial
from serial.tools import list_ports


BAUDRATE = 921600
SEND_PERIOD_S = 0.01
SOF = 0xA5
CONTROL_COMMAND = 0x0202
CHASSIS_ZERO_FORCE = 0
CHASSIS_MOVE = 1
CLAW_LOCK = 1
CAMERA_PITCH_DEG = 110
MAX_LOG_LINES = 400


def crc8(data):
    value = 0
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = ((value << 1) ^ 0x31) & 0xFF if value & 0x80 else (value << 1) & 0xFF
    return value


def crc16(data):
    value = 0xFFFF
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = (value >> 1) ^ 0xA001 if value & 1 else value >> 1
    return value


def pack_control(seq, vx_mm_s, wz_rad_s, chassis_mode):
    payload = struct.pack(
        "<fffBBB",
        float(vx_mm_s),
        0.0,
        float(wz_rad_s),
        chassis_mode,
        CLAW_LOCK,
        CAMERA_PITCH_DEG,
    )
    header = bytes((SOF,)) + struct.pack("<H", len(payload) + 2)
    body = header + bytes((crc8(header),)) + struct.pack("<HBB", CONTROL_COMMAND, seq, 0) + payload
    return body + struct.pack("<H", crc16(body))


class RescueKeyboardController(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Rescue Keyboard Controller")
        self.geometry("720x460")
        self.minsize(640, 400)

        self.serial_port = None
        self.serial_lock = threading.Lock()
        self.stop_event = threading.Event()
        self.sender_thread = None
        self.reader_thread = None
        self.state_lock = threading.Lock()
        self.pressed_keys = set()
        self.linear_speed = 200.0
        self.angular_speed = 0.5
        self.sequence = 0
        self.log_queue = queue.Queue()

        self.port_var = tk.StringVar()
        self.linear_var = tk.StringVar(value="200")
        self.angular_var = tk.StringVar(value="0.5")
        self.status_var = tk.StringVar(value="Disconnected")
        self.motion_var = tk.StringVar(value="STOP")

        self._build_ui()
        self.bind_all("<KeyPress>", self._on_key_press)
        self.bind_all("<KeyRelease>", self._on_key_release)
        self.bind_all("<FocusOut>", self._on_focus_out)
        self.protocol("WM_DELETE_WINDOW", self._close)
        self.after(50, self._drain_log)
        self.after(50, self._update_motion_label)
        self._refresh_ports()

    def _build_ui(self):
        root = ttk.Frame(self, padding=12)
        root.pack(fill=tk.BOTH, expand=True)

        connection = ttk.LabelFrame(root, text="Connection", padding=8)
        connection.pack(fill=tk.X)
        ttk.Label(connection, text="USART7 COM:").pack(side=tk.LEFT)
        self.port_box = ttk.Combobox(connection, textvariable=self.port_var, width=14, state="readonly")
        self.port_box.pack(side=tk.LEFT, padx=(6, 6))
        ttk.Button(connection, text="Refresh", command=self._refresh_ports).pack(side=tk.LEFT)
        self.connect_button = ttk.Button(connection, text="Connect", command=self._toggle_connection)
        self.connect_button.pack(side=tk.LEFT, padx=(12, 0))
        ttk.Label(connection, textvariable=self.status_var).pack(side=tk.LEFT, padx=(16, 0))

        settings = ttk.LabelFrame(root, text="Speed", padding=8)
        settings.pack(fill=tk.X, pady=(10, 0))
        ttk.Label(settings, text="Linear mm/s:").pack(side=tk.LEFT)
        ttk.Entry(settings, textvariable=self.linear_var, width=10).pack(side=tk.LEFT, padx=(6, 14))
        ttk.Label(settings, text="Angular rad/s:").pack(side=tk.LEFT)
        ttk.Entry(settings, textvariable=self.angular_var, width=10).pack(side=tk.LEFT, padx=(6, 6))
        ttk.Button(settings, text="Apply", command=self._apply_speed).pack(side=tk.LEFT, padx=(8, 0))

        controls = ttk.LabelFrame(root, text="Keyboard", padding=12)
        controls.pack(fill=tk.X, pady=(10, 0))
        ttk.Label(
            controls,
            text="W forward   S reverse   A turn left   D turn right   Space stop",
        ).pack(anchor=tk.W)
        ttk.Label(controls, text="Current command:").pack(side=tk.LEFT, pady=(12, 0))
        ttk.Label(controls, textvariable=self.motion_var, font=("Consolas", 11, "bold")).pack(
            side=tk.LEFT, padx=(8, 0), pady=(12, 0)
        )

        log_frame = ttk.LabelFrame(root, text="USART7 debug output", padding=6)
        log_frame.pack(fill=tk.BOTH, expand=True, pady=(10, 0))
        self.log_text = ScrolledText(log_frame, height=12, state=tk.DISABLED, wrap=tk.WORD)
        self.log_text.pack(fill=tk.BOTH, expand=True)

    def _refresh_ports(self):
        ports = [port.device for port in list_ports.comports()]
        self.port_box["values"] = ports
        if ports and self.port_var.get() not in ports:
            self.port_var.set(ports[0])

    def _apply_speed(self):
        try:
            linear = float(self.linear_var.get())
            angular = float(self.angular_var.get())
            if not math.isfinite(linear) or not math.isfinite(angular) or linear <= 0 or angular <= 0:
                raise ValueError
        except ValueError:
            messagebox.showerror("Invalid speed", "Speed values must be positive numbers.")
            return
        with self.state_lock:
            self.linear_speed = linear
            self.angular_speed = angular
        self._append_log(f"speed set: {linear:.1f} mm/s, {angular:.2f} rad/s")

    def _toggle_connection(self):
        if self.serial_port is None:
            self._connect()
        else:
            self._disconnect()

    def _connect(self):
        port = self.port_var.get().strip()
        if not port:
            messagebox.showerror("No serial port", "Select the USB-to-serial port connected to USART7.")
            return
        try:
            connection = serial.Serial(port, BAUDRATE, timeout=0.05, write_timeout=0.2)
        except serial.SerialException as error:
            messagebox.showerror("Serial connection failed", str(error))
            return

        self.serial_port = connection
        self.stop_event.clear()
        with self.state_lock:
            self.pressed_keys.clear()
        self.sender_thread = threading.Thread(target=self._sender_loop, daemon=True)
        self.reader_thread = threading.Thread(target=self._reader_loop, daemon=True)
        self.sender_thread.start()
        self.reader_thread.start()
        self.status_var.set(f"Connected: {port} @ {BAUDRATE}")
        self.connect_button.configure(text="Disconnect")
        self._append_log("connected; holding zero speed until a key is pressed")
        self.focus_force()

    def _disconnect(self):
        self.stop_event.set()
        self._send_zero()
        connection = self.serial_port
        self.serial_port = None
        if connection is not None:
            try:
                connection.close()
            except serial.SerialException:
                pass
        with self.state_lock:
            self.pressed_keys.clear()
        self.status_var.set("Disconnected")
        self.connect_button.configure(text="Connect")

    def _send_zero(self):
        self._send_frame(0.0, 0.0, CHASSIS_ZERO_FORCE, report_error=False)

    def _send_frame(self, vx_mm_s, wz_rad_s, chassis_mode, report_error=True):
        connection = self.serial_port
        if connection is None or not connection.is_open:
            return
        try:
            with self.serial_lock:
                frame = pack_control(self.sequence, vx_mm_s, wz_rad_s, chassis_mode)
                if connection.write(frame) == len(frame):
                    self.sequence = (self.sequence + 1) & 0xFF
        except (serial.SerialException, OSError) as error:
            if report_error:
                self.log_queue.put(("disconnect", f"serial write failed: {error}"))
                self.stop_event.set()

    def _sender_loop(self):
        next_send = time.monotonic()
        while not self.stop_event.is_set():
            with self.state_lock:
                keys = set(self.pressed_keys)
                linear = self.linear_speed
                angular = self.angular_speed
            vx = (int("w" in keys) - int("s" in keys)) * linear
            wz = (int("a" in keys) - int("d" in keys)) * angular
            # Keep the chassis speed loop enabled while releasing a key so it brakes smoothly.
            self._send_frame(vx, wz, CHASSIS_MOVE)
            next_send += SEND_PERIOD_S
            delay = next_send - time.monotonic()
            if delay > 0:
                self.stop_event.wait(delay)
            else:
                next_send = time.monotonic()

    def _reader_loop(self):
        while not self.stop_event.is_set():
            connection = self.serial_port
            if connection is None or not connection.is_open:
                return
            try:
                data = connection.read(connection.in_waiting or 1)
            except (serial.SerialException, OSError) as error:
                self.log_queue.put(("disconnect", f"serial read failed: {error}"))
                self.stop_event.set()
                return
            if data:
                self.log_queue.put(("text", data.decode("utf-8", errors="replace")))

    def _on_key_press(self, event):
        key = event.keysym.lower()
        if event.widget.winfo_class() in {"TEntry", "Entry", "TCombobox", "Combobox"}:
            return
        if key == "space":
            with self.state_lock:
                self.pressed_keys.clear()
            return
        if key in {"w", "a", "s", "d"}:
            with self.state_lock:
                self.pressed_keys.add(key)

    def _on_key_release(self, event):
        key = event.keysym.lower()
        if key in {"w", "a", "s", "d"}:
            with self.state_lock:
                self.pressed_keys.discard(key)

    def _on_focus_out(self, _event):
        with self.state_lock:
            self.pressed_keys.clear()

    def _update_motion_label(self):
        if self.focus_displayof() is None:
            with self.state_lock:
                self.pressed_keys.clear()
        with self.state_lock:
            keys = set(self.pressed_keys)
        if not keys:
            self.motion_var.set("STOP")
        else:
            self.motion_var.set(" ".join(sorted(key.upper() for key in keys)))
        self.after(50, self._update_motion_label)

    def _append_log(self, message):
        self.log_queue.put(("text", message + "\n"))

    def _drain_log(self):
        messages = []
        disconnect_requested = False
        while True:
            try:
                kind, message = self.log_queue.get_nowait()
                if kind == "disconnect":
                    disconnect_requested = True
                messages.append((kind, message))
            except queue.Empty:
                break
        if messages:
            self.log_text.configure(state=tk.NORMAL)
            for kind, message in messages:
                self.log_text.insert(tk.END, message)
            lines = int(self.log_text.index("end-1c").split(".")[0])
            if lines > MAX_LOG_LINES:
                self.log_text.delete("1.0", f"{lines - MAX_LOG_LINES}.0")
            self.log_text.see(tk.END)
            self.log_text.configure(state=tk.DISABLED)
        if disconnect_requested and self.serial_port is not None:
            self._disconnect()
        self.after(50, self._drain_log)

    def _close(self):
        if self.serial_port is not None:
            self._disconnect()
        self.destroy()


if __name__ == "__main__":
    RescueKeyboardController().mainloop()
