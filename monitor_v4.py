import math
import queue
import tkinter as tk
from tkinter import ttk
from collections import deque

from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg

from netlink import NetLink
from protocol import make_command

POLL_MS = 50          
WINDOW_S = 10         
MAX_POINTS = 400      

BG = "#000000"
C_SP = "#ffff00"
C_ENC1 = "#00ff00"
C_ENC2 = "#ff00ff"
C_PWM = "#00ffff"

FIELDS = (("sp", "setpoint"), ("kp", "kp"), ("ki", "ki"), ("kd", "kd"))


class App:
    def __init__(self, root):
        self.root = root
        root.title("Monitor PID Motor DC - Dual Encoder")
        root.protocol("WM_DELETE_WINDOW", self.on_close)

        self.inbox = queue.Queue()
        self.link = NetLink(self.inbox)

        self.connected = False
        self.connecting = False
        self.device_running = False
        self.params = None
        self.pwm = None

        self.vars = {}
        self.dirty = {key: False for key, _ in FIELDS}

        self.t = deque(maxlen=MAX_POINTS)
        self.sp = deque(maxlen=MAX_POINTS)
        self.rpm = deque(maxlen=MAX_POINTS)
        self.t2 = deque(maxlen=MAX_POINTS)
        self.rpm2 = deque(maxlen=MAX_POINTS)

        top = ttk.Frame(root)
        top.pack(side=tk.TOP, fill=tk.X, padx=8, pady=6)
        ttk.Label(top, text="IP:").pack(side=tk.LEFT)
        self.host_var = tk.StringVar(value="192.168.4.1")
        ttk.Entry(top, textvariable=self.host_var, width=16).pack(side=tk.LEFT, padx=(2, 8))
        ttk.Label(top, text="Port:").pack(side=tk.LEFT)
        self.port_var = tk.StringVar(value="5000")
        ttk.Entry(top, textvariable=self.port_var, width=6).pack(side=tk.LEFT, padx=(2, 8))
        self.btn_conn = ttk.Button(top, text="Hubungkan", command=self.toggle_connection)
        self.btn_conn.pack(side=tk.LEFT)
        self.status = ttk.Label(top, text="Belum terhubung")
        self.status.pack(side=tk.RIGHT)

        info = ttk.Frame(root)
        info.pack(side=tk.BOTTOM, fill=tk.X, padx=8, pady=(0, 6))
        self.info = ttk.Label(info, text="")
        self.info.pack(side=tk.LEFT)

        pid = ttk.Frame(root)
        pid.pack(side=tk.BOTTOM, fill=tk.X, padx=8, pady=(0, 6))
        for key, title in (("kp", "Kp"), ("ki", "Ki"), ("kd", "Kd")):
            ttk.Label(pid, text=f"{title}:").pack(side=tk.LEFT, padx=(0 if key == "kp" else 12, 2))
            self.make_entry(pid, key, width=8)
        ttk.Button(pid, text="Terapkan PID", command=self.send_pid).pack(side=tk.LEFT, padx=8)
        ttk.Button(pid, text="Simpan di ESP32 (SAVE)", command=self.save_on_device).pack(side=tk.LEFT)
        self.note = ttk.Label(pid, text="")
        self.note.pack(side=tk.LEFT, padx=12)

        ctrl = ttk.Frame(root)
        ctrl.pack(side=tk.BOTTOM, fill=tk.X, padx=8, pady=6)
        self.btn_run = ttk.Button(ctrl, text="RUN", command=self.toggle_run)
        self.btn_run.pack(side=tk.LEFT)
        ttk.Label(ctrl, text="Setpoint (RPM):").pack(side=tk.LEFT, padx=(16, 2))
        self.make_entry(ctrl, "sp", width=8)
        ttk.Button(ctrl, text="Kirim", command=self.send_setpoint).pack(side=tk.LEFT, padx=4)

        rd = tk.Frame(root, bg=BG)
        rd.pack(side=tk.BOTTOM, fill=tk.X, padx=8, pady=(0, 6))
        font = ("Consolas", 14, "bold")
        self.lbl_e1 = tk.Label(rd, text="ENC1 (BLKG): -", fg=C_ENC1, bg=BG, font=font)
        self.lbl_e1.pack(side=tk.LEFT, padx=(8, 20), pady=4)
        self.lbl_e2 = tk.Label(rd, text="ENC2 (OPTK): -", fg=C_ENC2, bg=BG, font=font)
        self.lbl_e2.pack(side=tk.LEFT, padx=(0, 20), pady=4)
        self.lbl_pwm = tk.Label(rd, text="PWM: -", fg=C_PWM, bg=BG, font=font)
        self.lbl_pwm.pack(side=tk.LEFT, pady=4)

        self.fig = Figure(figsize=(8, 4.5), dpi=100, facecolor=BG)
        self.ax = self.fig.add_subplot(111, facecolor=BG)
        self.ax.set_xlabel("Waktu (s)", color="white")
        self.ax.set_ylabel("Kecepatan (RPM)", color="white")
        self.ax.set_ylim(-250, 250)
        self.ax.tick_params(colors="white")
        for spine in self.ax.spines.values():
            spine.set_color("#888888")
        self.ax.grid(True, color="#333333")
        self.ax.axhline(0, color="#777777", linewidth=0.8)
        (self.line_sp,) = self.ax.plot([], [], color=C_SP, linewidth=1.5, label="Setpoint")
        (self.line_rpm,) = self.ax.plot([], [], color=C_ENC1, linewidth=1.5, label="ENC1 (belakang)")
        (self.line_rpm2,) = self.ax.plot([], [], color=C_ENC2, linewidth=1.5, label="ENC2 (optik)")
        self.ax.legend(loc="upper right", facecolor=BG, edgecolor="#888888", labelcolor="white")
        self.fig.tight_layout()
        self.canvas = FigureCanvasTkAgg(self.fig, master=root)
        self.canvas.get_tk_widget().pack(side=tk.TOP, fill=tk.BOTH, expand=True)

        self.update_info()
        self.update_note()
        self.set_buttons()
        self.root.after(POLL_MS, self.poll)

    def make_entry(self, parent, key, width):
        """Buat kolom isian untuk satu parameter, lengkap dengan penanda 'sudah diubah'."""
        var = tk.StringVar(value="")
        self.vars[key] = var
        entry = ttk.Entry(parent, textvariable=var, width=width)
        entry.pack(side=tk.LEFT)
        entry.bind("<KeyRelease>", lambda e, k=key: self.mark_dirty(k))
        entry.bind("<Return>", lambda e: self.send_setpoint() if key == "sp" else self.send_pid())
        return entry

    def device_text(self, key):
        """Nilai parameter menurut ESP32, dalam bentuk teks (kosong jika belum diketahui)."""
        if self.params is None:
            return ""
        pkey = dict(FIELDS)[key]
        return f"{self.params[pkey]:g}"

    def mark_dirty(self, key):
        """Dipanggil setiap tombol keyboard dilepas di kolom: apakah isinya berbeda dari ESP32?"""
        self.dirty[key] = self.vars[key].get().strip() != self.device_text(key)
        self.update_note()

    def sync_fields(self):
        """Isi kolom dengan nilai terkini ESP32, kecuali kolom yang sedang kamu ketik."""
        for key, _ in FIELDS:
            dev = self.device_text(key)
            var = self.vars[key]
            if self.dirty[key]:
                if var.get().strip() == dev:
                    self.dirty[key] = False
            elif var.get() != dev:
                var.set(dev)
        self.update_note()

    def update_note(self):
        if any(self.dirty.values()):
            self.note.config(text="Ada isian yang belum dikirim")
        elif self.params is None:
            self.note.config(text="")
        else:
            self.note.config(text="Sinkron dengan ESP32")

    def toggle_connection(self):
        if self.connected or self.connecting:
            self.link.disconnect()
            self.connected = False
            self.connecting = False
            self.status.config(text="Terputus")
            self.set_buttons()
            return

        host = self.host_var.get().strip()
        try:
            port = int(self.port_var.get())
        except ValueError:
            self.status.config(text="Port harus berupa angka")
            return
        if not host:
            self.status.config(text="IP belum diisi")
            return

        self.connecting = True
        self.status.config(text=f"Menghubungkan ke {host}:{port} ...")
        self.set_buttons()
        self.link.connect(host, port)

    def send(self, name, value=None):
        if not self.link.send(make_command(name, value)):
            self.status.config(text="Belum terhubung, perintah tidak terkirim")
            return False
        return True

    def read_number(self, key, label, allow_negative):
        """Baca kolom sebagai angka. Kembalikan None (dan tampilkan pesan) jika tidak valid."""
        text = self.vars[key].get().strip().replace(",", ".")
        try:
            v = float(text)
        except ValueError:
            self.status.config(text=f"{label} harus berupa angka")
            return None
        if not math.isfinite(v):
            self.status.config(text=f"{label} harus berupa angka")
            return None
        if v < 0 and not allow_negative:
            self.status.config(text=f"{label} tidak boleh negatif")
            return None
        return v

    def toggle_run(self):
        self.send("STOP" if self.device_running else "RUN")

    def send_setpoint(self):
        v = self.read_number("sp", "Setpoint", allow_negative=True)
        if v is None:
            return
        if self.send("SP", v):
            self.dirty["sp"] = False
            self.update_note()

    def send_pid(self):
        values = {}
        for key, name in (("kp", "Kp"), ("ki", "Ki"), ("kd", "Kd")):
            v = self.read_number(key, name, allow_negative=False)
            if v is None:
                return
            values[key] = v
        for key, v in values.items():
            if not self.send(key.upper(), v):
                return
        for key in values:
            self.dirty[key] = False
        self.update_note()

    def save_on_device(self):
        self.send("SAVE")

    def poll(self):
        got_data = False
        while True:
            try:
                msg = self.inbox.get_nowait()
            except queue.Empty:
                break
            kind = msg["type"]
            if kind == "data":
                self.on_data(msg)
                got_data = True
            elif kind == "data2":
                self.on_data2(msg)
                got_data = True
            elif kind == "params":
                self.params = msg
                self.sync_fields()
            elif kind == "status":
                self.device_running = msg["running"]
                self.set_buttons()
            elif kind == "connected":
                self.connected = True
                self.connecting = False
                self.status.config(text="Terhubung")
                self.set_buttons()
                self.link.send(make_command("GET"))
            elif kind == "disconnected":
                self.connected = False
                self.connecting = False
                self.device_running = False
                self.status.config(text="Terputus")
                self.set_buttons()
            elif kind == "error":
                self.connecting = False
                self.status.config(text=msg["text"])
                self.set_buttons()

        self.update_info()
        if got_data:
            self.redraw()
        self.root.after(POLL_MS, self.poll)

    def on_data(self, m):
        t = m["t_ms"] / 1000.0
        if self.t and t < self.t[-1]:
            self.t.clear()
            self.sp.clear()
            self.rpm.clear()
            self.t2.clear()
            self.rpm2.clear()
        self.t.append(t)
        self.sp.append(m["setpoint"])
        self.rpm.append(m["rpm"])
        self.pwm = m["pwm"]
        self.lbl_e1.config(text=f"ENC1 (BLKG): {m['rpm']:.1f}")
        self.lbl_pwm.config(text=f"PWM: {m['pwm']} / 255")

    def on_data2(self, m):
        """RPM encoder optik (baris O dari ESP32)."""
        t = m["t_ms"] / 1000.0
        if self.t2 and t < self.t2[-1]:
            self.t2.clear()
            self.rpm2.clear()
        self.t2.append(t)
        self.rpm2.append(m["rpm2"])
        self.lbl_e2.config(text=f"ENC2 (OPTK): {m['rpm2']:.1f}")

    def set_buttons(self):
        self.btn_conn.config(text="Putuskan" if (self.connected or self.connecting) else "Hubungkan")
        self.btn_run.config(text="STOP" if self.device_running else "RUN")

    def update_info(self):
        p = self.params
        pwm = "-" if self.pwm is None else self.pwm
        if p is None:
            text = f"Di ESP32 -> Setpoint: -   Kp: -   Ki: -   Kd: -   PWM: {pwm}"
        else:
            text = (f"Di ESP32 -> Setpoint: {p['setpoint']:g}   Kp: {p['kp']:g}   "
                    f"Ki: {p['ki']:g}   Kd: {p['kd']:g}   PWM: {pwm}")
        self.info.config(text=text)

    def redraw(self):
        if not self.t:
            return
        t = list(self.t)
        sp = list(self.sp)
        rpm = list(self.rpm)
        t2 = list(self.t2)
        rpm2 = list(self.rpm2)
        self.line_sp.set_data(t, sp)
        self.line_rpm.set_data(t, rpm)
        self.line_rpm2.set_data(t2, rpm2)

        t_end = t[-1]
        left = max(0.0, t_end - WINDOW_S)
        self.ax.set_xlim(left, max(WINDOW_S, t_end))

        vis = [v for tt, a, b in zip(t, sp, rpm) if tt >= left for v in (a, b)]
        vis += [v for tt, v in zip(t2, rpm2) if tt >= left]
        hi = math.ceil(max(50.0, max(vis)) * 1.05 / 50.0) * 50.0
        lo = math.floor(min(0.0, min(vis)) * 1.05 / 50.0) * 50.0
        self.ax.set_ylim(lo, hi)
        self.canvas.draw_idle()

    def on_close(self):
        self.link.disconnect()
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    App(root)
    root.mainloop()