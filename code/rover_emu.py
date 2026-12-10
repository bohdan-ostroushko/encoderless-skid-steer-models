# -*- coding: utf-8 -*-
"""
Емулятор WAVE ROVER (ESP32 JSON-протокол) + RPLIDAR C1 через псевдотермінали (pty).
Потрібен лише для режиму --demo: перевірити, що програма тесту працює, без руху ровера.
Параметри "справжньої" моделі навмисно задані, щоб звіт можна було звірити з ними.
"""
import json
import math
import os
import random
import threading
import time
import tty

TRUTH = {
    "deadzone_u": 0.06,          # |u| нижче — колесо стоїть (рух прямо)
    "spin_deadzone_u": 0.20,     # поворот на місці: потрібен зрив бічного тертя
    "right_gain": 0.975,         # правий борт слабший -> дуга вправо при русі прямо
    "chi_roll": 1.15,            # ефективна колія в русі
    "spin_orient_amp": 0.15,     # ±15 % швидкості повороту з періодом 90° (шви плитки)
    "saturation_u": 0.50,        # |u| вище — повний ШІМ
    "wheel_mps_per_u": 0.90,     # м/с на одиницю (після мертвої зони, лінійно)
    "track_B_m": 0.17,
    "chi": 1.55,                 # ефективна колія = chi*B при повороті
    "tau_s": 0.15,
    "delay_s": 0.06,
    "icr_offset_lidar_m": [-0.035, 0.010],  # центр обертання в системі лідара (x вперед, y вліво)
    "lidar_forward_deg_ccw": float(os.getenv("ROVER_EMU_FWD_DEG", "0")),
    "gyro_units": "deg/s",
    "gyro_bias_dps": 0.4,
    "gyro_noise_dps": 0.3,
    "yaw_drift_from_bias": True,
    "batt_ref_v": 12.0,          # wheel speed scales with V/12 V
    "batt_drop_v_per_s": 0.0004, # open-circuit drop per second of motion
    "batt_sag_v": 0.45,          # sag at full load
}

ROOM = [((-2.0, -1.6), (2.6, -1.6)), ((2.6, -1.6), (2.6, 2.1)), ((2.6, 2.1), (-2.0, 2.1)),
        ((-2.0, 2.1), (-2.0, -1.6)),
        ((1.0, 0.5), (1.4, 0.5)), ((1.4, 0.5), (1.4, 0.9)), ((1.4, 0.9), (1.0, 0.9)), ((1.0, 0.9), (1.0, 0.5)),
        ((-1.4, -1.0), (-0.9, -1.3)), ((-0.6, 1.5), (0.2, 1.5))]


def _ray(px, py, ang):
    dx, dy = math.cos(ang), math.sin(ang)
    best = None
    for (x1, y1), (x2, y2) in ROOM:
        ex, ey = x2 - x1, y2 - y1
        den = dx * ey - dy * ex
        if abs(den) < 1e-12:
            continue
        t = ((x1 - px) * ey - (y1 - py) * ex) / den
        s = ((x1 - px) * dy - (y1 - py) * dx) / den
        if t > 0 and 0 <= s <= 1:
            if best is None or t < best:
                best = t
    return best


def _wall_dist(px, py):
    best = 9.0
    for (x1, y1), (x2, y2) in ROOM:
        ex, ey = x2 - x1, y2 - y1
        L2 = ex * ex + ey * ey
        t = max(0.0, min(1.0, ((px - x1) * ex + (py - y1) * ey) / L2)) if L2 > 0 else 0.0
        best = min(best, math.hypot(px - (x1 + t * ex), py - (y1 + t * ey)))
    return best


class Emu:
    def __init__(self):
        self.mcu_m, mcu_s = os.openpty()
        self.lid_m, lid_s = os.openpty()
        for fd in (self.mcu_m, self.lid_m, mcu_s, lid_s):
            tty.setraw(fd)
        self._slaves = (mcu_s, lid_s)
        self.mcu_path = os.ttyname(mcu_s)
        self.lidar_path = os.ttyname(lid_s)
        self.lock = threading.Lock()
        # state: body (ICR) point pose
        self.th = float(os.getenv("ROVER_EMU_TH", str(math.pi)))   # facing the open part of the room
        lx, ly = TRUTH["icr_offset_lidar_m"]
        self.cx = float(os.getenv("ROVER_EMU_X", "0.3"))
        self.cy = float(os.getenv("ROVER_EMU_Y", "0.2"))
        self.bumps = 0                 # v2.10: the body cannot pass through walls (stops at ~0.12 m)
        self.v = 0.0
        self.w = 0.0
        self.cmd_hist = []   # (t, L, R)
        self.yaw_meas = math.degrees(self.th)
        self.gz = 0.0
        self.stream = False
        self.oled = ["<default screen>", "", "", ""]
        self.oled_writes = 0
        self.mute_until = 0.0
        self.scanning = False
        self.lidar_spinup = float(os.getenv("ROVER_EMU_LIDAR_SPINUP", "0"))   # s from SCAN to first data
        self.lidar_deaf_until = time.monotonic() + float(os.getenv("ROVER_EMU_LIDAR_DEAF", "0"))
        self.scan_data_at = 0.0
        # battery (v2.9): open-circuit voltage falls with motor-on time, sags under load; wheel speed ∝ voltage
        self.v_oc = float(os.getenv("ROVER_EMU_V0", "12.3"))
        self.v_meas = self.v_oc
        self.running = True
        self.t_last = time.monotonic()
        self.ths = [threading.Thread(target=f, daemon=True) for f in
                    (self._physics, self._mcu_rx, self._mcu_stream, self._lidar_rx, self._lidar_tx)]
        for t in self.ths:
            t.start()

    # ---------------- model -----------------
    @staticmethod
    def _eff(u, opposite=False):
        a = min(abs(u), TRUTH["saturation_u"])
        dz = TRUTH["spin_deadzone_u"] if opposite else TRUTH["deadzone_u"]
        if a <= dz:
            return 0.0
        return math.copysign(a - dz, u)

    def _cmd_at(self, t):
        L = R = 0.0
        for tc, l, r in self.cmd_hist:
            if tc <= t:
                L, R = l, r
            else:
                break
        return L, R

    def _physics(self):
        t_prev = time.monotonic()
        while self.running:
            time.sleep(0.004)
            t = time.monotonic()
            dt = min(0.05, t - t_prev)
            t_prev = t
            with self.lock:
                L, R = self._cmd_at(t - TRUTH["delay_s"])
                load = min(1.0, (abs(L) + abs(R)) / 1.0)
                if load > 0.02:
                    self.v_oc -= TRUTH["batt_drop_v_per_s"] * dt * (0.5 + load)
                self.v_meas = self.v_oc - TRUTH["batt_sag_v"] * load
                k = TRUTH["wheel_mps_per_u"] * self.v_meas / TRUTH["batt_ref_v"]
                opp = L * R < 0
                vl, vr = k * self._eff(L, opp), k * self._eff(R, opp) * TRUTH["right_gain"]
                v_t = (vl + vr) / 2
                if opp:
                    w_t = (vr - vl) / (TRUTH["chi"] * TRUTH["track_B_m"]) * (
                        1.0 + TRUTH["spin_orient_amp"] * math.cos(4.0 * self.th))
                else:
                    w_t = (vr - vl) / (TRUTH["chi_roll"] * TRUTH["track_B_m"])
                a = dt / TRUTH["tau_s"]
                self.v += (v_t - self.v) * a
                self.w += (w_t - self.w) * a
                self.th += self.w * dt
                nx = self.cx + self.v * math.cos(self.th) * dt
                ny = self.cy + self.v * math.sin(self.th) * dt
                if _wall_dist(nx, ny) < 0.12 and _wall_dist(nx, ny) < _wall_dist(self.cx, self.cy):
                    self.v = 0.0                   # bumped into a wall
                    self.bumps += 1
                else:
                    self.cx, self.cy = nx, ny
                gz_true = math.degrees(self.w)
                self.gz = gz_true + TRUTH["gyro_bias_dps"] + random.gauss(0, TRUTH["gyro_noise_dps"])
                self.yaw_meas += self.gz * dt
                if len(self.cmd_hist) > 400:
                    self.cmd_hist = self.cmd_hist[-200:]

    def _lidar_pose(self):
        # lidar = ICR point - R(th)*icr_offset  (icr offset given in lidar frame)
        # the LiDAR is mounted turned by -lidar_forward_deg_ccw: the rover's nose is at +fwd in the LiDAR frame
        ox, oy = TRUTH["icr_offset_lidar_m"]
        tl = self.th - math.radians(TRUTH["lidar_forward_deg_ccw"])
        c, s = math.cos(tl), math.sin(tl)
        return self.cx - (c * ox - s * oy), self.cy - (s * ox + c * oy), tl

    # ---------------- ESP32 -----------------
    def _feedback(self, T):
        with self.lock:
            y = ((self.yaw_meas + 180) % 360) - 180
            L, R = self._cmd_at(time.monotonic())
            gz = self.gz
        if T == 1002:
            return {"T": 1002, "r": round(random.gauss(0, 0.2), 2), "p": round(random.gauss(0, 0.2), 2),
                    "y": round(y, 2), "ax": 0, "ay": 0, "az": 1000, "gx": round(random.gauss(0, 0.3), 2),
                    "gy": round(random.gauss(0, 0.3), 2), "gz": round(gz, 2), "mx": 0, "my": 0, "mz": 0,
                    "temp": 31.5}
        return {"T": 1001, "L": L, "R": R, "r": 0.1, "p": -0.2, "y": round(y, 2), "v": round(self.v_meas + random.gauss(0, 0.01), 2),
                "temp": 31.5}

    def _write_mcu(self, obj):
        try:
            os.write(self.mcu_m, (json.dumps(obj, separators=(",", ":")) + "\r\n").encode())
        except OSError:
            pass

    def _mcu_rx(self):
        buf = b""
        while self.running:
            try:
                d = os.read(self.mcu_m, 4096)
            except OSError:
                time.sleep(0.01)
                continue
            buf += d
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                try:
                    obj = json.loads(line.decode().strip())
                except Exception:
                    continue
                T = obj.get("T")
                if time.monotonic() < self.mute_until:
                    continue                      # still booting
                if T == 3:
                    i = int(obj.get("lineNum", 0))
                    if 0 <= i < 4:
                        self.oled[i] = str(obj.get("Text", ""))
                        self.oled_writes += 1
                elif T == -3:
                    self.oled = ["<default screen>", "", "", ""]
                elif T == 1:
                    with self.lock:
                        self.cmd_hist.append((time.monotonic(), float(obj.get("L", 0)), float(obj.get("R", 0))))
                elif T == 126:
                    self._write_mcu(self._feedback(1002))
                elif T == 130:
                    self._write_mcu(self._feedback(1001))
                elif T == 131:
                    self.stream = bool(obj.get("cmd"))

    def reboot(self):
        """Simulate an ESP32 reset (brown-out / DTR): default OLED, stream off, ROM boot text, 1 s mute."""
        self.stream = False
        self.oled = ["<default screen>", "", "", ""]
        self.mute_until = time.monotonic() + 1.0
        with self.lock:
            self.cmd_hist.append((time.monotonic(), 0.0, 0.0))
        try:
            os.write(self.mcu_m, b"ets Jul 29 2019 12:21:46\r\n\r\nrst:0x1 (POWERON_RESET),boot:0x13 (SPI_FAST_FLASH_BOOT)\r\n")
        except OSError:
            pass

    def _mcu_stream(self):
        while self.running:
            time.sleep(0.05)   # 20 Hz feedback
            if self.stream and time.monotonic() >= self.mute_until:
                self._write_mcu(self._feedback(1001))

    # ---------------- LiDAR -----------------
    def _desc(self, size, mode, dtype):
        os.write(self.lid_m, b"\xA5\x5A" + ((size & 0x3FFFFFFF) | (mode << 30)).to_bytes(4, "little") + bytes([dtype]))

    def _lidar_rx(self):
        while self.running:
            try:
                d = os.read(self.lid_m, 64)
            except OSError:
                time.sleep(0.01)
                continue
            if time.monotonic() < self.lidar_deaf_until:
                continue                          # lidar still booting: ignores requests
            i = 0
            while i < len(d) - 1:
                if d[i] == 0xA5:
                    c = d[i + 1]
                    if c in (0x25, 0x40):
                        self.scanning = False
                    elif c == 0x50:
                        self._desc(20, 0, 0x04)
                        os.write(self.lid_m, bytes([65, 1, 1, 18]) + bytes(range(16)))
                    elif c == 0x52:
                        self._desc(3, 0, 0x06)
                        os.write(self.lid_m, bytes([0, 0, 0]))
                    elif c == 0x20:
                        self._desc(5, 1, 0x81)
                        self.scan_data_at = time.monotonic() + self.lidar_spinup
                        self.scanning = True
                    i += 2
                else:
                    i += 1

    def _lidar_tx(self):
        ang = 0.0
        step = 0.72
        while self.running:
            time.sleep(0.01)
            if not self.scanning or time.monotonic() < self.scan_data_at:
                continue
            with self.lock:
                px, py, th = self._lidar_pose()
            out = bytearray()
            for _ in range(50):     # 5000 Hz
                start = ang < step / 2
                phi = th - math.radians(ang)        # RPLIDAR angle grows clockwise
                r = _ray(px, py, phi)
                dist = 0 if (r is None or r > 12 or random.random() < 0.04) else max(0.0, r + random.gauss(0, 0.015)) * 1000
                q = 47 if dist > 0 else 0
                b0 = (q << 2) | (0 if start else 2) | (1 if start else 0)
                aq = int(round(ang * 64)) & 0x7FFF
                b1 = ((aq & 0x7F) << 1) | 1
                b2 = (aq >> 7) & 0xFF
                dq = int(round(dist * 4)) & 0xFFFF
                out += bytes([b0, b1, b2, dq & 0xFF, dq >> 8])
                ang += step
                if ang >= 360.0:
                    ang -= 360.0
            try:
                os.write(self.lid_m, bytes(out))
            except OSError:
                pass

    def truth(self):
        return dict(TRUTH)

    def stop(self):
        self.running = False
        time.sleep(0.05)


def _place(self, cx, cy, th):
    """Demo only: a person puts the rover back by hand."""
    with self.lock:
        self.cx, self.cy, self.th = cx, cy, th
        self.v = self.w = 0.0


Emu.place = _place


def start():
    return Emu()
