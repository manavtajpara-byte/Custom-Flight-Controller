"""
Bhramaputra 4.0 - Phase 1 Interactive 3D AUV GUI
------------------------------------------------
Features:
  - Live 3D wireframe AUV visualization (Roll, Pitch, Depth)
  - Real-time 8-Thruster PWM bar indicators (M1-M8)
  - Game-style keyboard control (W/A/S/D, Q/E, R/F, SPACE, X)
  - Connects to Arduino Nano over Serial (or runs in Simulation Mode if disconnected)

Requirements:
    pip install pyserial

Usage:
    python auv_3d_gui.py
"""

import math
import time
import tkinter as tk
from tkinter import ttk
import serial
import serial.tools.list_ports


class AUV3DGui:
    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("Bhramaputra 4.0 — Phase 1 3D Flight Controller GUI")
        self.root.geometry("1020x640")
        self.root.configure(bg="#0f172a")

        self.ser = None
        self.sim_mode = True
        self.power = 150
        self.surge = self.sway = self.heave = self.yaw = 0
        self.held_keys = set()

        self.roll = 0.0
        self.pitch = 0.0
        self.depth = 0.0
        self.pressure = 1013.25
        self.temp_c = 25.0
        self.pwms = [1500] * 8
        self.mpu_pkts = 0
        self.baro_pkts = 0
        self.rx_buf = ""

        self._build_ui()
        self._bind_keys()
        self._refresh_ports()
        self.root.after(30, self._update_loop)

    def _build_ui(self):
        # Top bar
        top = tk.Frame(self.root, bg="#1e293b", padx=12, pady=8)
        top.pack(fill=tk.X)

        tk.Label(top, text="COM Port:", fg="#cbd5e1", bg="#1e293b", font=("Consolas", 10)).pack(side=tk.LEFT)
        self.port_var = tk.StringVar()
        self.port_combo = ttk.Combobox(top, textvariable=self.port_var, width=14, state="readonly")
        self.port_combo.pack(side=tk.LEFT, padx=6)

        tk.Button(top, text="Refresh", command=self._refresh_ports, bg="#334155", fg="white", relief=tk.FLAT, padx=8).pack(side=tk.LEFT, padx=2)
        self.conn_btn = tk.Button(top, text="Connect", command=self._toggle_connect, bg="#0284c7", fg="white", relief=tk.FLAT, padx=10)
        self.conn_btn.pack(side=tk.LEFT, padx=6)

        self.status_lbl = tk.Label(top, text="MODE: SIMULATION (No Arduino)", fg="#38bdf8", bg="#1e293b", font=("Consolas", 10, "bold"))
        self.status_lbl.pack(side=tk.LEFT, padx=14)

        tk.Button(top, text="E-STOP (X)", command=self._estop, bg="#dc2626", fg="white", font=("Consolas", 10, "bold"), relief=tk.FLAT, padx=12).pack(side=tk.RIGHT)

        # Main split
        main = tk.Frame(self.root, bg="#0f172a")
        main.pack(fill=tk.BOTH, expand=True, padx=12, pady=10)

        # Left: 3D Canvas
        self.canvas = tk.Canvas(main, width=620, height=500, bg="#020617", highlightthickness=1, highlightbackground="#334155")
        self.canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        # Right: Telemetry + 8 Thrusters
        right = tk.Frame(main, width=340, bg="#1e293b", padx=12, pady=12)
        right.pack(side=tk.RIGHT, fill=tk.Y, padx=(12, 0))
        right.pack_propagate(False)

        tk.Label(right, text="ATTITUDE & PRESSURE (BAR30)", fg="#94a3b8", bg="#1e293b", font=("Consolas", 10, "bold")).pack(anchor=tk.W)
        self.telem_lbl = tk.Label(right, text="Roll:  0.0°\nPitch: 0.0°\nDepth: 0.00 m\nPress: 1013.2 mbar\nTemp:  25.0 °C\nPower: 150 us", fg="#f8fafc", bg="#0f172a", justify=tk.LEFT, font=("Consolas", 10), padx=10, pady=6)
        self.telem_lbl.pack(fill=tk.X, pady=(4, 12))

        tk.Label(right, text="TD7 PRO POWER LIMIT (µs)", fg="#94a3b8", bg="#1e293b", font=("Consolas", 10, "bold")).pack(anchor=tk.W)
        self.power_scale = tk.Scale(right, from_=50, to=400, orient=tk.HORIZONTAL, bg="#0f172a", fg="#f8fafc", troughcolor="#334155", highlightthickness=0, command=self._on_power_slider)
        self.power_scale.set(self.power)
        self.power_scale.pack(fill=tk.X, pady=(4, 10))

        tk.Label(right, text="8× THRUSTER PWM (1100–1900 µs)", fg="#94a3b8", bg="#1e293b", font=("Consolas", 10, "bold")).pack(anchor=tk.W)
        self.bar_canvas = tk.Canvas(right, width=310, height=250, bg="#0f172a", highlightthickness=0)
        self.bar_canvas.pack(pady=(6, 12))

        controls_txt = (
            "KEYBOARD CONTROLS:\n"
            " W/S : Surge   | A/D : Sway\n"
            " Q/E : Yaw     | R/F : Heave\n"
            " +/- : Power   | SPACE : Hover\n"
            " X   : E-STOP"
        )
        tk.Label(right, text=controls_txt, fg="#cbd5e1", bg="#0f172a", justify=tk.LEFT, font=("Consolas", 9), padx=10, pady=8).pack(fill=tk.X, side=tk.BOTTOM)

    def _bind_keys(self):
        self.root.bind("<KeyPress>", self._on_key_press)
        self.root.bind("<KeyRelease>", self._on_key_release)
        self.root.bind("<FocusOut>", self._on_focus_out)

    def _refresh_ports(self):
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self.port_combo["values"] = ports
        if ports and not self.port_var.get():
            self.port_var.set(ports[0])

    def _toggle_connect(self):
        if self.ser and self.ser.is_open:
            self._estop()
            self.ser.close()
            self.ser = None
            self.sim_mode = True
            self.conn_btn.config(text="Connect", bg="#0284c7")
            self.status_lbl.config(text="MODE: SIMULATION (No Arduino)", fg="#38bdf8")
            return

        port = self.port_var.get()
        if not port:
            return
        try:
            self.ser = serial.Serial(port, 115200, timeout=0.02)
            time.sleep(2.0)
            self.ser.reset_input_buffer()
            self.sim_mode = False
            self.conn_btn.config(text="Disconnect", bg="#475569")
            self.status_lbl.config(text=f"CONNECTED: {port}", fg="#4ade80")
        except Exception as e:
            self.status_lbl.config(text=f"ERR: {e}", fg="#f87171")

    def _on_power_slider(self, val):
        self.power = int(float(val))
        if self.ser and self.ser.is_open:
            self.ser.write(f"P,{self.power}\n".encode("ascii"))

    def _estop(self):
        self.surge = self.sway = self.heave = self.yaw = 0
        self.pwms = [1500] * 8
        if self.ser and self.ser.is_open:
            self.ser.write(b"S\n")

    def _update_motion_from_keys(self):
        self.surge = self.sway = self.heave = self.yaw = 0
        if "w" in self.held_keys:
            self.surge += self.power
        if "s" in self.held_keys:
            self.surge -= self.power
        if "a" in self.held_keys:
            self.sway -= self.power
        if "d" in self.held_keys:
            self.sway += self.power
        if "q" in self.held_keys:
            self.yaw -= self.power
        if "e" in self.held_keys:
            self.yaw += self.power
        if "r" in self.held_keys:
            self.heave += self.power
        if "f" in self.held_keys:
            self.heave -= self.power

        if self.ser and self.ser.is_open:
            cmd = f"C,{self.surge},{self.sway},{self.heave},{self.yaw}\n"
            self.ser.write(cmd.encode("ascii"))

    def _on_key_press(self, event):
        k = event.keysym.lower()
        if k in ("plus", "equal"):
            self.power = min(400, self.power + 25)
            self.power_scale.set(self.power)
            return
        if k == "minus":
            self.power = max(50, self.power - 25)
            self.power_scale.set(self.power)
            return
        if k == "x":
            self.held_keys.clear()
            self._estop()
            return
        if k == "space":
            self.held_keys.clear()
            self._update_motion_from_keys()
            return
        if k in ("w", "s", "a", "d", "q", "e", "r", "f") and k not in self.held_keys:
            self.held_keys.add(k)
            self._update_motion_from_keys()

    def _on_key_release(self, event):
        k = event.keysym.lower()
        if k in self.held_keys:
            self.held_keys.discard(k)
            self._update_motion_from_keys()

    def _on_focus_out(self, _event):
        if self.held_keys:
            self.held_keys.clear()
            self._update_motion_from_keys()

    def _read_serial(self):
        if self.ser and self.ser.is_open:
            waiting = self.ser.in_waiting
            if waiting:
                self.rx_buf += self.ser.read(waiting).decode("utf-8", errors="ignore")
                while "\n" in self.rx_buf:
                    line, self.rx_buf = self.rx_buf.split("\n", 1)
                    line = line.strip()
                    if not line:
                        continue
                    parts = line.split(",")
                    if not parts:
                        continue
                    if parts[0] == "MPU" and len(parts) == 11:
                        try:
                            self.roll = float(parts[1])
                            self.pitch = float(parts[2])
                            self.pwms = [int(x) for x in parts[3:11]]
                            self.mpu_pkts += 1
                        except ValueError:
                            pass
                    elif parts[0] == "BARO" and len(parts) == 4:
                        try:
                            self.depth = float(parts[1])
                            self.pressure = float(parts[2])
                            self.temp_c = float(parts[3])
                            self.baro_pkts += 1
                        except ValueError:
                            pass
                    try:
                        self.roll = float(parts[0])
                        self.pitch = float(parts[1])
                        self.depth = float(parts[2])
                        self.pwms = [int(x) for x in parts[3:11]]
                    except ValueError:
                        pass
        else:
            # Smooth simulation response when no Arduino is connected
            self.roll += (self.sway * 0.08 - self.roll) * 0.15
            self.pitch += (-self.surge * 0.08 - self.pitch) * 0.15
            self.depth = max(0.0, self.depth - self.heave * 0.0005)
            m = [
                self.surge + self.sway + self.yaw,
                self.surge - self.sway - self.yaw,
                self.surge - self.sway + self.yaw,
                self.surge + self.sway - self.yaw,
                self.heave, self.heave, self.heave, self.heave,
            ]
            self.pwms = [max(1100, min(1900, int(1500 + v))) for v in m]

    def _draw_3d_auv(self):
        c = self.canvas
        c.delete("all")
        w = max(c.winfo_width(), 620)
        h = max(c.winfo_height(), 500)
        cx, cy = w / 2, h / 2

        # AUV box vertices (length=2.2, width=1.4, height=0.8)
        verts = [
            (-1.1, -0.7, -0.4), (1.1, -0.7, -0.4), (1.1, 0.7, -0.4), (-1.1, 0.7, -0.4),
            (-1.1, -0.7,  0.4), (1.1, -0.7,  0.4), (1.1, 0.7,  0.4), (-1.1, 0.7,  0.4),
            (1.45, 0.0, 0.0)  # Front nose pointer
        ]
        edges = [
            (0,1),(1,2),(2,3),(3,0),
            (4,5),(5,6),(6,7),(7,4),
            (0,4),(1,5),(2,6),(3,7),
            (1,8),(2,8),(5,8),(6,8)
        ]

        r = math.radians(self.roll)
        p = math.radians(self.pitch)
        cr, sr = math.cos(r), math.sin(r)
        cp, sp = math.cos(p), math.sin(p)

        # Isometric camera angle so 3D depth is always visible at 0,0
        vp = math.radians(-22.0)
        vy = math.radians(28.0)
        cvp, svp = math.cos(vp), math.sin(vp)
        cvy, svy = math.cos(vy), math.sin(vy)

        proj = []
        for x, y, z in verts:
            # 1. AUV Roll (X) then Pitch (Y)
            y1 = y * cr - z * sr
            z1 = y * sr + z * cr
            x2 = x * cp + z1 * sp
            z2 = -x * sp + z1 * cp
            # 2. Camera isometric view (Yaw then Pitch)
            x3 = x2 * cvy - y1 * svy
            y3 = x2 * svy + y1 * cvy
            y4 = y3 * cvp - z2 * svp
            z4 = y3 * svp + z2 * cvp
            # Perspective projection
            scale = 220.0 / (4.5 - z4)
            px = cx + x3 * scale * 1.3
            py = cy - y4 * scale * 1.3
            proj.append((px, py))

        for i, (a, b) in enumerate(edges):
            color = "#38bdf8" if i < 12 else "#f59e0b"
            width = 2.5 if i < 12 else 2.0
            c.create_line(proj[a][0], proj[a][1], proj[b][0], proj[b][1], fill=color, width=width)

        c.create_text(14, 16, anchor=tk.W, text="BHRAMAPUTRA 4.0 — LIVE 3D ATTITUDE", fill="#94a3b8", font=("Consolas", 10, "bold"))

    def _draw_bars(self):
        bc = self.bar_canvas
        bc.delete("all")
        names = ["M1 FL-H", "M2 FR-H", "M3 RL-H", "M4 RR-H", "M5 FL-V", "M6 FR-V", "M7 RL-V", "M8 RR-V"]
        pwms = self.pwms if len(self.pwms) == 8 else [1500] * 8
        for i, pwm in enumerate(pwms):
            y = 12 + i * 29
            bc.create_text(4, y + 8, anchor=tk.W, text=names[i], fill="#cbd5e1", font=("Consolas", 9))
            bc.create_rectangle(75, y, 245, y + 16, fill="#1e293b", outline="#334155")
            norm = (pwm - 1100) / 800.0
            fill_x = 75 + norm * 170
            color = "#4ade80" if pwm > 1510 else ("#f87171" if pwm < 1490 else "#64748b")
            bc.create_line(160, y - 1, 160, y + 17, fill="#94a3b8")
            bc.create_rectangle(min(160, fill_x), y + 2, max(160, fill_x), y + 14, fill=color, outline="")
            bc.create_text(252, y + 8, anchor=tk.W, text=f"{pwm}", fill="#f8fafc", font=("Consolas", 9))

    def _update_loop(self):
        try:
            self._read_serial()
            self._draw_3d_auv()
            self._draw_bars()
            self.telem_lbl.config(
                text=f"Roll:  {self.roll:6.1f}°\nPitch: {self.pitch:6.1f}°\nDepth: {self.depth:6.2f} m\nPress: {self.pressure:6.1f} mbar\nTemp:  {self.temp_c:6.1f} °C\nPower: {self.power:4d} us\nCh0(MPU):{self.mpu_pkts} Ch1(Baro):{self.baro_pkts}"
            )
        except Exception as e:
            self.status_lbl.config(text=f"GUI ERR: {e}", fg="#f87171")
        finally:
            self.root.after(30, self._update_loop)


if __name__ == "__main__":
    root = tk.Tk()
    app = AUV3DGui(root)
    root.mainloop()
