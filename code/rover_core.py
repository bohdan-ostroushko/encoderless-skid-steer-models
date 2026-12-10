# -*- coding: utf-8 -*-
"""
Ядро тесту WAVE ROVER (не залежить від інтерфейсу): serial, ESP32, RPLIDAR C1,
захист, план тесту, виконання сесії, запис даних. Використовується з
rover_test.py (термінал) і rover_web.py (веб-сторінка).
Лише стандартна бібліотека Python 3.9+.
"""
import errno
import array
import glob
import gzip
import json
import math
import os
import platform
import queue
import select
import socket
import subprocess
import sys
import termios
import threading
import time
import zipfile
from collections import deque
from pathlib import Path

VERSION = "2.10.4"
HERE = Path(__file__).resolve().parent

YAW_NAMES = ("y", "yaw", "yaw_deg", "heading", "heading_deg", "head")
GZ_NAMES = ("gz", "gyro_z", "gyr_z", "gyroz", "wz", "g_z", "gyrz")
ROLL_NAMES = ("r", "roll", "roll_deg")
PITCH_NAMES = ("p", "pitch", "pitch_deg")
VOLT_NAMES = ("v", "voltage", "vin", "batt_v")


# ============================================================================
#  Serial port on plain termios (no pyserial)
# ============================================================================
class PosixSerial:
    _BAUDS = {9600: termios.B9600, 19200: termios.B19200, 38400: termios.B38400,
              57600: termios.B57600, 115200: termios.B115200, 230400: termios.B230400}
    for _b in (460800, 921600):
        if hasattr(termios, "B%d" % _b):
            _BAUDS[_b] = getattr(termios, "B%d" % _b)

    def __init__(self, path, baud):
        self.path = path
        self.baud = baud
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        self._buf = bytearray()
        self._wlock = threading.Lock()
        try:
            iflag, oflag, cflag, lflag, _i, _o, cc = termios.tcgetattr(self.fd)
            iflag &= ~(termios.IGNBRK | termios.BRKINT | termios.PARMRK | termios.ISTRIP | termios.INLCR |
                       termios.IGNCR | termios.ICRNL | termios.IXON | termios.IXOFF | termios.IXANY | termios.INPCK)
            oflag &= ~termios.OPOST
            lflag &= ~(termios.ECHO | termios.ECHONL | termios.ICANON | termios.ISIG | termios.IEXTEN)
            cflag &= ~(termios.CSIZE | termios.PARENB | termios.CSTOPB)
            if hasattr(termios, "CRTSCTS"):
                cflag &= ~termios.CRTSCTS
            cflag |= termios.CS8 | termios.CREAD | termios.CLOCAL
            speed = self._BAUDS[baud]
            cc[termios.VMIN] = 0
            cc[termios.VTIME] = 0
            termios.tcsetattr(self.fd, termios.TCSANOW, [iflag, oflag, cflag, lflag, speed, speed, cc])
            termios.tcflush(self.fd, termios.TCIOFLUSH)
        except Exception:
            os.close(self.fd)
            raise

    def read(self, n=4096, timeout=0.1):
        fd = self.fd
        if fd < 0:
            raise OSError(errno.EBADF, "port closed")
        try:
            r, _, _ = select.select([fd], [], [], timeout)
        except (OSError, ValueError):
            raise OSError(errno.EBADF, "port closed")
        if not r:
            return b""
        try:
            data = os.read(fd, n)
        except BlockingIOError:
            return b""
        except OSError as e:
            if e.errno in (errno.EAGAIN, errno.EINTR):
                return b""
            raise
        if not data:   # readable but empty = hangup (USB device unplugged / reset)
            raise OSError(errno.EIO, "serial hangup (device disconnected?)")
        return data

    def readline(self, timeout=0.2):
        deadline = time.monotonic() + timeout
        while True:
            i = self._buf.find(b"\n")
            if i >= 0:
                line = bytes(self._buf[:i + 1])
                del self._buf[:i + 1]
                return line
            left = deadline - time.monotonic()
            if left <= 0:
                return b""
            chunk = self.read(4096, min(left, 0.05))
            if chunk:
                self._buf += chunk
                if len(self._buf) > 65536:
                    del self._buf[:-4096]

    def write(self, data):
        with self._wlock:
            if self.fd < 0:
                raise OSError(errno.EBADF, "port closed")
            view = memoryview(data)
            total = 0
            deadline = time.monotonic() + 1.0
            while total < len(data):
                try:
                    total += os.write(self.fd, view[total:])
                except BlockingIOError:
                    if time.monotonic() > deadline:
                        raise TimeoutError("serial write timeout on %s" % self.path)
                    select.select([], [self.fd], [], 0.02)
            return total

    def flush_input(self):
        self._buf.clear()
        try:
            termios.tcflush(self.fd, termios.TCIFLUSH)
        except Exception:
            pass
        while self.read(4096, 0.0):
            pass

    def close(self):
        fd, self.fd = self.fd, -1
        if fd >= 0:
            try:
                os.close(fd)
            except Exception:
                pass


def reopen_serial(path, baud, still_running, on_log=None):
    """Wait until the device node is back (USB re-enumeration) and reopen it."""
    while still_running():
        time.sleep(1.0)
        if not os.path.exists(path):
            continue
        try:
            return PosixSerial(path, baud)
        except Exception as e:
            if on_log:
                on_log("reopen %s failed: %s" % (path, e))
    return None


# ============================================================================
#  Helpers
# ============================================================================
T0 = time.monotonic()


def now():
    return time.monotonic() - T0


def flatten(obj, prefix=""):
    out = {}
    if isinstance(obj, dict):
        for k, v in obj.items():
            key = "%s.%s" % (prefix, k) if prefix else str(k)
            if isinstance(v, dict):
                out.update(flatten(v, key))
            elif isinstance(v, bool):
                continue
            elif isinstance(v, (int, float)) and math.isfinite(v):
                out[key] = float(v)
    return out


def pick_key(keys, names):
    """Single-letter names (r, p, y, v) must match case exactly: 'R' is the right-motor command."""
    keys = list(keys)
    exact = {k.split(".")[-1]: k for k in keys}
    low = {k.split(".")[-1].lower(): k for k in keys}
    for n in names:
        if len(n) == 1:
            if n in exact:
                return exact[n]
        elif n in low:
            return low[n]
    return None


def unwrap_deg(vals):
    out, off, prev = [], 0.0, None
    for v in vals:
        if prev is not None:
            d = v - prev
            if d > 180:
                off -= 360
            elif d < -180:
                off += 360
        out.append(v + off)
        prev = v
    return out


def slope(xs, ys):
    n = len(xs)
    if n < 2:
        return None
    mx, my = sum(xs) / n, sum(ys) / n
    sxx = sum((x - mx) ** 2 for x in xs)
    if sxx <= 0:
        return None
    return sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sxx


# ============================================================================
#  Port detection
# ============================================================================
def list_candidates():
    c = sorted(glob.glob("/dev/serial/by-id/*"))
    for p in ("/dev/serial0", "/dev/ttyAMA0", "/dev/ttyAMA10"):
        if os.path.exists(p):
            c.append(p)
    c += sorted(glob.glob("/dev/ttyUSB*")) + sorted(glob.glob("/dev/ttyACM*"))
    out, seen = [], set()
    for p in c:
        rp = os.path.realpath(p)
        if rp in seen:
            continue
        seen.add(rp)
        out.append(p)
    return out


def _read_until(ser, n, timeout):
    buf = b""
    dl = time.monotonic() + timeout
    while len(buf) < n and time.monotonic() < dl:
        buf += ser.read(n - len(buf), 0.05)
    return buf


def lidar_request(ser, cmd, timeout=1.0):
    ser.write(bytes([0xA5, cmd]))
    buf = b""
    dl = time.monotonic() + timeout
    while time.monotonic() < dl:
        buf += ser.read(256, 0.05)
        i = buf.find(b"\xA5\x5A")
        if i >= 0 and len(buf) >= i + 7:
            d = buf[i:i + 7]
            size = int.from_bytes(d[2:6], "little") & 0x3FFFFFFF
            rest = buf[i + 7:]
            if len(rest) < size:
                rest += _read_until(ser, size - len(rest), max(0.05, dl - time.monotonic()))
            return d[6], rest[:size]
    return None, None


def probe_lidar(path, baud=460800):
    try:
        ser = PosixSerial(path, baud)
    except Exception:
        return None
    try:
        ser.write(b"\xA5\x25")
        time.sleep(0.08)
        ser.flush_input()
        dtype, p = lidar_request(ser, 0x50, 1.0)
        if dtype != 0x04 or p is None or len(p) < 20:
            return None
        info = {"model": p[0], "firmware": "%d.%02d" % (p[2], p[1]), "hardware": p[3], "serial": p[4:20].hex().upper()}
        dtype, h = lidar_request(ser, 0x52, 1.0)
        if dtype == 0x06 and h and len(h) >= 3:
            info["health_status"] = h[0]
            info["health_error"] = int.from_bytes(h[1:3], "little")
        return info
    except Exception:
        return None
    finally:
        ser.close()


def probe_mcu(path, baud=115200, timeout=3.0):
    try:
        ser = PosixSerial(path, baud)
    except Exception:
        return None
    try:
        time.sleep(0.3)
        ser.flush_input()
        dl = time.monotonic() + timeout
        next_ping = 0.0
        while time.monotonic() < dl:
            if time.monotonic() >= next_ping:
                ser.write(b'{"T":130}\n')
                next_ping = time.monotonic() + 0.8
            line = ser.readline(0.2)
            s = line.decode("utf-8", "ignore").strip()
            if s.startswith("{") and s.endswith("}"):
                try:
                    if isinstance(json.loads(s), dict):
                        return s
                except Exception:
                    pass
        return None
    except Exception:
        return None
    finally:
        ser.close()


def detect_ports(mcu_port=None, lidar_port=None, say=print):
    lidar_info = None
    cands = list_candidates()
    say("Знайдені serial-пристрої: %s" % (", ".join(cands) if cands else "немає"))
    no_access = [p for p in cands if not os.access(p, os.R_OK | os.W_OK)]
    if no_access:
        say("! Немає прав на %s — виконайте: sudo usermod -aG dialout $USER і перезавантажтеся" % ", ".join(no_access))
    if lidar_port:
        lidar_info = probe_lidar(lidar_port)
    else:
        for p in cands:
            if mcu_port and os.path.realpath(p) == os.path.realpath(mcu_port):
                continue
            info = probe_lidar(p)
            if info:
                lidar_port, lidar_info = p, info
                break
    if not mcu_port:
        for p in cands:
            if lidar_port and os.path.realpath(p) == os.path.realpath(lidar_port):
                continue
            if probe_mcu(p):
                mcu_port = p
                break
    return mcu_port, lidar_port, lidar_info


def other_rover_processes():
    try:
        out = subprocess.run(["pgrep", "-af", "app.py|sllidar|rplidar|rover_web.py|rover_test.py"],
                             capture_output=True, text=True, timeout=3).stdout
    except Exception:
        return []
    me = os.getpid()
    res = []
    for line in out.splitlines():
        parts = line.split(None, 1)
        if not parts:
            continue
        try:
            pid = int(parts[0])
        except ValueError:
            continue
        cmd = parts[1] if len(parts) > 1 else ""
        if pid == me or pid == os.getppid() or "pgrep" in cmd or not ("python" in cmd or "app.py" in cmd):
            continue
        res.append((pid, cmd))
    return res


# ============================================================================
#  Data logger
# ============================================================================
class DataLog:
    def __init__(self, outdir):
        self.outdir = outdir
        self.files = {
            "serial": gzip.open(outdir / "serial.jsonl.gz", "wt", encoding="utf-8", compresslevel=5),
            "scan": gzip.open(outdir / "lidar_scans.jsonl.gz", "wt", encoding="utf-8", compresslevel=5),
            "event": open(outdir / "events.jsonl", "w", encoding="utf-8"),
        }
        self.q = queue.Queue()
        self.events = []
        self._th = threading.Thread(target=self._run, daemon=True)
        self._th.start()

    def put(self, kind, rec):
        self.q.put((kind, rec))

    def event(self, kind, **data):
        rec = {"t": round(now(), 4), "kind": kind}
        rec.update(data)
        self.events.append(rec)
        self.put("event", rec)

    def _run(self):
        while True:
            item = self.q.get()
            if item is None:
                break
            kind, rec = item
            try:
                self.files[kind].write(json.dumps(rec, ensure_ascii=False, separators=(",", ":")) + "\n")
            except Exception:
                pass

    def close(self):
        self.q.put(None)
        self._th.join(timeout=15)
        for f in self.files.values():
            try:
                f.close()
            except Exception:
                pass


# ============================================================================
#  ESP32 link
# ============================================================================
class Mcu:
    """ESP32 link. Always keeps latest values; stores full history only while recording."""

    def __init__(self, path, cmd_hz=10.0):
        self.ser = PosixSerial(path, 115200)
        self.path = path
        self.sink = None              # DataLog while a test session is recording
        self.recording = False
        self.rx = []
        self.rx_bad = 0
        self.tx_count = 0
        self.last_rx_t = None
        self.latest = {}
        self.yaw_hist = deque(maxlen=200)
        self.gz_hist = deque(maxlen=200)      # raw gyro z (deg/s) — reliable rotation rate
        self.acc_hist = deque(maxlen=200)     # (t, ax, ay, az) — for filtered tilt
        self.pr_hist = deque(maxlen=300)      # (t, max(|p|,|r|)) — fallback tilt
        self.gz_bias = 0.0                    # deg/s, estimated while standing still
        self.heading = 0.0                    # deg, integral of (gz - bias) since reset_heading()
        self._gz_last = None
        self.yaw_key = None
        self.cmd = (0.0, 0.0)
        self.cmd_hz = cmd_hz
        self.poll_hz = 0.0
        self.estop = False            # latched emergency stop: forces zero commands
        self.running = True
        self.lock = threading.Lock()
        self.oled_quiet = False       # do not write OLED during motion segments
        self.dead = False             # serial lost (USB unplug / reset)
        self.reopens = 0
        self.boot_t = None            # time of detected ESP32 reboot / link restore (-> resend OLED)
        self.last_err = None
        time.sleep(0.3)
        self.ser.flush_input()
        self._threads = [threading.Thread(target=f, daemon=True) for f in (self._reader, self._heartbeat, self._poller)]
        for th in self._threads:
            th.start()

    # recording ----------------------------------------------------------
    def start_recording(self, sink):
        self.rx = []
        self.rx_bad = 0
        self.tx_count = 0
        self.sink = sink
        self.recording = True

    def stop_recording(self):
        self.recording = False
        self.sink = None
        self.poll_hz = 0.0

    def _log(self, rec):
        s = self.sink
        if s is not None:
            s.put("serial", rec)

    # tx -----------------------------------------------------------------
    def send(self, obj):
        line = json.dumps(obj, separators=(",", ":"), ensure_ascii=False)
        if self.dead:
            return False
        try:
            self.ser.write((line + "\n").encode("utf-8"))
            self.tx_count += 1
            self._log({"t": round(now(), 4), "d": "tx", "s": line})
            return True
        except Exception as e:
            if self.sink:
                self.sink.event("tx_error", err=str(e))
            return False

    def set_cmd(self, L, R):
        with self.lock:
            if self.estop:
                L, R = 0.0, 0.0
            self.cmd = (round(float(L), 4), round(float(R), 4))
            L, R = self.cmd
        self.send({"T": 1, "L": L, "R": R})

    def stop_motors(self, repeats=3):
        with self.lock:
            self.cmd = (0.0, 0.0)
        for i in range(repeats):
            self.send({"T": 1, "L": 0.0, "R": 0.0})
            if i < repeats - 1:
                time.sleep(0.03)

    def emergency_stop(self):
        self.estop = True
        self.stop_motors()

    def oled(self, lines):
        if self.oled_quiet:
            return
        for i, txt in enumerate(lines[:4]):
            self.send({"T": 3, "lineNum": i, "Text": str(txt)[:21]})
            time.sleep(0.02)

    # threads -------------------------------------------------------------
    def _reader(self):
        while self.running:
            try:
                raw = self.ser.readline(0.2)
            except Exception as e:
                self.last_err = "ESP32: %s" % e
                if self.sink:
                    self.sink.event("rx_error", err=str(e))
                if not self.running:
                    break
                self.dead = True
                self.ser.close()
                ser = reopen_serial(self.path, 115200, lambda: self.running)
                if ser is None:
                    break
                self.ser = ser
                self.dead = False
                self.reopens += 1
                self.boot_t = now()
                if self.sink:
                    self.sink.event("mcu_reopened", n=self.reopens)
                continue
            if not raw:
                continue
            t = now()
            s = raw.decode("utf-8", "ignore").strip()
            if not s:
                continue
            if self.last_rx_t is not None and t - self.last_rx_t > 2.0:
                self.boot_t = t           # data again after silence: ESP32 may have rebooted
            if not s.startswith("{") and any(k in s for k in ("rst:", "ets ", "boot:", "ESP-ROM", "entry 0x")):
                self.boot_t = t
            self.last_rx_t = t
            self._log({"t": round(t, 4), "d": "rx", "s": s})
            obj = None
            if s.startswith("{"):
                try:
                    obj = json.loads(s)
                except Exception:
                    obj = None
            if not isinstance(obj, dict):
                self.rx_bad += 1
                continue
            if self.recording:
                self.rx.append((t, obj))
            flat = flatten(obj)
            for k, v in flat.items():
                self.latest[k] = (t, v)
            yk = self.yaw_key or pick_key(flat.keys(), YAW_NAMES)
            if yk and yk in flat:
                self.yaw_hist.append((t, flat[yk]))
            if "gz" in flat:
                g = flat["gz"]
                self.gz_hist.append((t, g))
                if self._gz_last is not None and 0 < t - self._gz_last[0] < 0.25:
                    self.heading += 0.5 * (g + self._gz_last[1] - 2 * self.gz_bias) * (t - self._gz_last[0])
                self._gz_last = (t, g)
            if "ax" in flat and "ay" in flat and "az" in flat:
                self.acc_hist.append((t, flat["ax"], flat["ay"], flat["az"]))
            if "p" in flat or "r" in flat:
                self.pr_hist.append((t, max(abs(flat.get("p", 0.0)), abs(flat.get("r", 0.0)))))

    def _heartbeat(self):
        period = 1.0 / max(1.0, self.cmd_hz)
        while self.running:
            time.sleep(period)
            with self.lock:
                L, R = (0.0, 0.0) if self.estop else self.cmd
            self.send({"T": 1, "L": L, "R": R})

    def _poller(self):
        while self.running:
            hz = self.poll_hz
            if hz <= 0:
                time.sleep(0.1)
                continue
            self.send({"T": 126})
            time.sleep(1.0 / hz)

    # values ---------------------------------------------------------------
    def value(self, names, max_age=1.0):
        k = pick_key(self.latest.keys(), names)
        if not k:
            return None
        t, v = self.latest[k]
        return v if now() - t <= max_age else None

    def yaw_rate_dps(self, window=0.6):
        """Rotation rate, deg/s. Raw gyro gz first (median over 0.3 s); the ESP32 fused yaw 'y'
        overestimates fast spins by up to 1.5-2x (measured), so it is only a fallback."""
        g = [v for t, v in list(self.gz_hist) if now() - t <= 0.3]
        if len(g) >= 3:
            g.sort()
            return g[len(g) // 2]
        pts = [(t, y) for t, y in list(self.yaw_hist) if now() - t <= window]
        if len(pts) < 3:
            return None
        return slope([t for t, _ in pts], unwrap_deg([y for _, y in pts]))

    def reset_heading(self):
        self.heading = 0.0

    def gz_fresh(self, max_age=0.3):
        return bool(self.gz_hist) and now() - self.gz_hist[-1][0] <= max_age

    def estimate_gz_bias(self, window=2.0):
        g = sorted(v for t, v in list(self.gz_hist) if now() - t <= window)
        if len(g) >= 10:
            self.gz_bias = g[len(g) // 2]
        return self.gz_bias

    def tilt_deg(self, window=1.0):
        """Filtered tilt, deg. Mean accelerometer vector over 1 s (vibration-proof); fallback: median of
        |p|,|r| over 1 s. Instant ESP32 p/r jump to 30 deg during fast spins although the rover is level."""
        a = [(x, y, z) for t, x, y, z in list(self.acc_hist) if now() - t <= window]
        if len(a) >= 5:
            mx = sum(v[0] for v in a) / len(a)
            my = sum(v[1] for v in a) / len(a)
            mz = sum(v[2] for v in a) / len(a)
            if abs(mz) > 1e-6 or abs(mx) + abs(my) > 1e-6:
                return math.degrees(math.atan2(math.hypot(mx, my), abs(mz)))
        pr = sorted(v for t, v in list(self.pr_hist) if now() - t <= window)
        if len(pr) >= 5:
            return pr[len(pr) // 2]
        return None

    def rx_age(self):
        return None if self.last_rx_t is None else now() - self.last_rx_t

    def health(self):
        a = self.rx_age()
        return {"dead": self.dead, "rx_age": None if a is None else round(a, 2), "reopens": self.reopens,
                "last_err": self.last_err}

    def close(self):
        try:
            self.stop_motors()
        except Exception:
            pass
        self.running = False
        time.sleep(0.15)
        try:
            self.stop_motors()
        except Exception:
            pass
        self.ser.close()


# ============================================================================
#  RPLIDAR C1 (standard SCAN)
# ============================================================================
class Lidar:
    """RPLIDAR C1, standard SCAN. Tolerant start: waits for spin-up (up to 10 s) before resetting,
    backs off between restarts, reopens the port after USB loss, keeps counters for diagnostics."""
    SPINUP_TIMEOUT_S = 10.0     # no data at all after SCAN -> restart
    STALL_TIMEOUT_S = 3.0       # data was flowing and stopped -> restart

    def __init__(self, path, baud=460800):
        self.path = path
        self.baud = baud
        self.dead = False
        self.reopens = 0
        self.last_err = None
        self.ser = PosixSerial(path, baud)
        self.info = {}
        self.sink = None
        self.recording = False
        self.scans = []
        self.resync = 0
        self.nodes = 0
        self.nodes_total = 0
        self.bytes_total = 0
        self.scans_total = 0
        self.desc_ok = False
        self.state = "старт"
        self.running = True
        self.last_scan = None
        self.scan_times = deque(maxlen=30)
        self.restarts = 0
        self._need_desc = True
        self._scan_sent = time.monotonic()
        self._start_scan()
        self._th = threading.Thread(target=self._run, daemon=True)
        self._th.start()

    def start_recording(self, sink):
        self.scans = []
        self.resync = 0
        self.nodes = 0
        self.sink = sink
        self.recording = True

    def stop_recording(self):
        self.recording = False
        self.sink = None

    def scan_hz(self):
        ts = list(self.scan_times)
        if len(ts) < 3 or now() - ts[-1] > 1.0:
            return None
        return (len(ts) - 1) / max(1e-3, ts[-1] - ts[0])

    def status(self):
        return {"state": self.state, "bytes": self.bytes_total, "nodes": self.nodes_total, "scans": self.scans_total,
                "desc_ok": self.desc_ok, "resync": self.resync, "restarts": self.restarts, "reopens": self.reopens,
                "dead": self.dead, "last_err": self.last_err, "info": self.info}

    def _start_scan(self):
        self.state = "запит інформації"
        self.ser.write(b"\xA5\x25")          # STOP
        time.sleep(0.1)
        self.ser.flush_input()
        dtype, p = lidar_request(self.ser, 0x50, 1.0)
        if dtype == 0x04 and p and len(p) >= 20:
            self.info.update({"model": p[0], "firmware": "%d.%02d" % (p[2], p[1]), "hardware": p[3],
                              "serial": p[4:20].hex().upper()})
        dtype, h = lidar_request(self.ser, 0x52, 1.0)
        if dtype == 0x06 and h and len(h) >= 3:
            self.info.update({"health_status": h[0], "health_error": int.from_bytes(h[1:3], "little")})
            if h[0] == 2:
                self.last_err = "LiDAR health=ERROR code %d" % self.info["health_error"]
        self.ser.flush_input()
        self.ser.write(b"\xA5\x20")          # SCAN (motor spins up, then data starts)
        self._need_desc = True
        self._scan_sent = time.monotonic()
        self.state = "розкручування / очікування даних"

    def _restart(self, why):
        self.restarts += 1
        self.last_err = "перезапуск LiDAR: %s" % why
        if self.sink:
            self.sink.event("lidar_restart", n=self.restarts, why=why)
        try:
            self.ser.write(b"\xA5\x25")
            time.sleep(0.2)
            self.ser.write(b"\xA5\x40")      # RESET
            self.state = "скидання"
            time.sleep(2.5)                   # C1 reboots and prints its banner
            self.ser.flush_input()
            self._start_scan()
        except Exception as e:
            self.last_err = "LiDAR restart: %s" % e

    def _run(self):
        buf = bytearray()
        cur = None
        last_data = None
        backoff_until = 0.0
        while self.running:
            try:
                chunk = self.ser.read(4096, 0.1)
            except Exception as e:
                self.last_err = "LiDAR: %s" % e
                if self.sink:
                    self.sink.event("lidar_error", err=str(e))
                if not self.running:
                    break
                self.dead = True
                self.state = "порт втрачено, чекаю"
                self.ser.close()
                ser = reopen_serial(self.path, self.baud, lambda: self.running)
                if ser is None:
                    break
                self.ser = ser
                try:
                    time.sleep(1.0)
                    self._start_scan()
                except Exception as e2:
                    self.last_err = "LiDAR restart: %s" % e2
                self.dead = False
                self.reopens += 1
                buf.clear()
                cur = None
                last_data = None
                if self.sink:
                    self.sink.event("lidar_reopened", n=self.reopens)
                continue
            tch = now()
            mono = time.monotonic()
            if not chunk:
                waited = mono - (last_data if last_data else self._scan_sent)
                limit = self.STALL_TIMEOUT_S if (last_data and self.nodes_total) else self.SPINUP_TIMEOUT_S
                if waited > limit and mono > backoff_until and self.restarts < 1000:
                    self._restart("немає даних %.0f с%s" % (waited, "" if last_data else " після SCAN"))
                    buf.clear()
                    cur = None
                    last_data = None
                    backoff_until = time.monotonic() + min(60.0, 5.0 * self.restarts)
                continue
            last_data = mono
            self.bytes_total += len(chunk)
            buf += chunk
            if self._need_desc:
                i = buf.find(b"\xA5\x5A")
                if i < 0 or len(buf) < i + 7:
                    if len(buf) > 4096:
                        del buf[:-16]
                    continue
                del buf[:i + 7]
                self._need_desc = False
                self.desc_ok = True
                self.state = "сканує"
            n_nodes = len(buf) // 5
            pos = 0
            k = 0
            end = len(buf)
            while end - pos >= 5:
                b0 = buf[pos]
                b1 = buf[pos + 1]
                s = b0 & 1
                if s == ((b0 >> 1) & 1) or (b1 & 1) != 1:
                    pos += 1
                    self.resync += 1
                    continue
                ang = ((b1 >> 1) | (buf[pos + 2] << 7)) / 64.0
                dist = (buf[pos + 3] | (buf[pos + 4] << 8)) / 4.0
                q = b0 >> 2
                pos += 5
                k += 1
                tn = tch - max(0, n_nodes - k) * 0.0002
                if s == 1:
                    if cur is not None and len(cur["a"]) > 20:
                        self._finish(cur)
                    cur = {"t0": tn, "t1": tn, "a": array.array("f"), "d": array.array("f"), "q": array.array("B")}
                if cur is None:
                    continue
                cur["a"].append(ang)
                cur["d"].append(dist)
                cur["q"].append(q)
                cur["t1"] = tn
                self.nodes += 1
                self.nodes_total += 1
            del buf[:pos]

    def _finish(self, sc):
        self.last_scan = sc
        self.scans_total += 1
        self.scan_times.append(sc["t0"])
        if self.recording:
            self.scans.append(sc)
            s = self.sink
            if s is not None:
                s.put("scan", {"t0": round(sc["t0"], 4), "t1": round(sc["t1"], 4),
                               "a": [round(x, 2) for x in sc["a"]], "d": [round(x, 1) for x in sc["d"]],
                               "q": list(sc["q"])})

    def close(self):
        self.running = False
        self._th.join(timeout=1.0)
        try:
            self.ser.write(b"\xA5\x25")
            time.sleep(0.05)
        except Exception:
            pass
        self.ser.close()


def lidar_selftest(paths=None, exclude=(), say=print, scan_s=6.0):
    """Step-by-step raw RPLIDAR check. Returns (found_path or None, report_text). Port must be free."""
    out = []

    def p(msg):
        out.append(msg)
        say(msg)

    cands = paths or list_candidates()
    ex = {os.path.realpath(x) for x in exclude if x}
    cands = [c for c in cands if os.path.realpath(c) not in ex]
    p("Кандидати: %s" % (", ".join("%s -> %s" % (c, os.path.realpath(c)) for c in cands) or "немає USB-serial"))
    found = None
    for path in cands:
        for baud in (460800, 256000, 115200):
            p("\n== %s @ %d" % (path, baud))
            try:
                ser = PosixSerial(path, baud)
            except Exception as e:
                p("  не відкривається: %s" % e)
                break
            try:
                ser.write(b"\xA5\x25")
                time.sleep(0.1)
                junk = ser.read(4096, 0.2)
                if junk:
                    p("  до запиту вже йшли дані: %d байт (%s...)" % (len(junk), junk[:24].hex(" ")))
                ser.flush_input()
                dtype, pl = lidar_request(ser, 0x50, 1.5)
                if dtype is None:
                    p("  GET_INFO: немає відповіді")
                    continue
                p("  GET_INFO: тип 0x%02X, %d байт: %s" % (dtype, len(pl or b""), (pl or b"").hex(" ")))
                if pl and len(pl) >= 20:
                    p("    модель %d, прошивка %d.%02d, апаратна %d" % (pl[0], pl[2], pl[1], pl[3]))
                dtype, h = lidar_request(ser, 0x52, 1.5)
                p("  GET_HEALTH: %s" % ("немає відповіді" if dtype is None else "статус %d (0=OK,1=попередження,2=ПОМИЛКА), код %d"
                                        % (h[0], int.from_bytes(h[1:3], "little")) if h and len(h) >= 3 else "дивна відповідь"))
                ser.flush_input()
                ser.write(b"\xA5\x20")
                t0 = time.monotonic()
                raw = bytearray()
                marks = []                      # (time since SCAN, cumulative bytes)
                while time.monotonic() - t0 < scan_s:
                    ch = ser.read(4096, 0.1)
                    if ch:
                        raw += ch
                        marks.append((time.monotonic() - t0, len(raw)))
                di = raw.find(b"\xA5\x5A")
                need = (di + 7 + 5) if di >= 0 else 1
                first_t = next((tm for tm, n in marks if n >= need), None)
                ser.write(b"\xA5\x25")
                p("  SCAN: за %.0f с отримано %d байт; перші точки через %s після команди (розкручування)" % (
                    scan_s, len(raw), ("%.2f с" % first_t) if first_t is not None else "— (даних немає)"))
                i = raw.find(b"\xA5\x5A")
                p("  дескриптор відповіді: %s" % (raw[i:i + 7].hex(" ") if i >= 0 else "НЕ знайдено"))
                if raw[:40]:
                    p("  перші байти: %s" % raw[:40].hex(" "))
                if i >= 0:
                    body = raw[i + 7:]
                    ok = bad = starts = 0
                    pos = 0
                    dists = []
                    while len(body) - pos >= 5:
                        b0, b1 = body[pos], body[pos + 1]
                        if (b0 & 1) == ((b0 >> 1) & 1) or (b1 & 1) != 1:
                            bad += 1
                            pos += 1
                            continue
                        ok += 1
                        starts += b0 & 1
                        d = (body[pos + 3] | (body[pos + 4] << 8)) / 4.0
                        if d > 0:
                            dists.append(d)
                        pos += 5
                    p("  розбір: вузлів %d, зсувів синхронізації %d, обертів %d (~%.1f Гц), ненульових відстаней %d%s" % (
                        ok, bad, starts, starts / max(0.1, scan_s - (first_t or 0)), len(dists),
                        (", медіана %.0f мм" % sorted(dists)[len(dists) // 2]) if dists else ""))
                    if ok > 500 and starts >= 3:
                        found = path
                        p("  ✔ LiDAR працює на %s @ %d" % (path, baud))
                elif len(raw) > 0:
                    p("  ! дані є, але без дескриптора — можливо, інша швидкість або інший протокол")
                if found:
                    return found, "\n".join(out)
                if dtype is not None:
                    break           # device answered at this baud; no need to try others
            finally:
                try:
                    ser.write(b"\xA5\x25")
                except Exception:
                    pass
                ser.close()
    p("\n✖ Робочий LiDAR не знайдено.")
    return None, "\n".join(out)


# ============================================================================
#  Proximity guard
# ============================================================================
class Guard:
    """Obstacle stop from the live LiDAR scan.
    direction 0: anything closer than stop_m in any direction (identification tests, conservative);
    direction +1/-1: only the corridor the rover is driving into (width 2*half_w, stop_m ahead/behind the LiDAR),
    so a wall beside the rover does not stop a straight drive (v2.6)."""
    def __init__(self, lidar, stop_m=0.30, ignore_below_m=0.16, half_w=0.15):
        self.lidar = lidar
        self.stop_m = stop_m
        self.ignore_below = ignore_below_m
        self.half_w = half_w
        self.fwd_deg = 0.0           # forward axis in the LiDAR frame (CCW), from identification
        self.mask = set()

    def learn_mask(self, scans):
        hits = {}
        for sc in scans:
            for a, d in zip(sc["a"], sc["d"]):
                r = d / 1000.0
                if d > 0 and self.ignore_below <= r < self.stop_m + 0.08:
                    b = int(a) % 360
                    hits[b] = hits.get(b, 0) + 1
        need = max(1, len(scans) // 2)
        self.mask = {b for b, c in hits.items() if c >= need}
        return sorted(self.mask)

    def nearest(self, direction=0):
        sc = self.lidar.last_scan if self.lidar else None
        if not sc or now() - sc["t1"] > 0.6:
            return None
        best = None
        hit = None
        cnt = {}
        for a, d in zip(sc["a"], sc["d"]):
            r = d / 1000.0
            if d <= 0 or r < self.ignore_below:
                continue
            b = int(a) % 360
            if b in self.mask or (b + 1) % 360 in self.mask or (b - 1) % 360 in self.mask:
                continue
            if direction:
                rel = math.radians(-a - self.fwd_deg)          # CCW from the rover nose
                x, y = r * math.cos(rel) * direction, r * math.sin(rel)
                inside = 0.0 < x <= self.stop_m and abs(y) <= self.half_w
            else:
                inside = r < self.stop_m
            if inside:
                cnt[b // 5] = cnt.get(b // 5, 0) + 1
                if hit is None or r < hit[0]:
                    hit = (r, a)
            if best is None or r < best[0]:
                best = (r, a)
        blocked = (sum(cnt.values()) >= 3) if direction else any(c >= 3 for c in cnt.values())
        rep_ = hit if (blocked and hit) else best
        return {"blocked": blocked, "nearest_m": rep_[0] if rep_ else None, "bearing_deg": rep_[1] if rep_ else None}


# ============================================================================
#  Plan
# ============================================================================
TEST_MODES = ("arcs", "heading", "turns", "route", "dataset", "goto", "marks")


def make_plan(mode, fast=False):
    if mode in TEST_MODES:
        import rover_tests
        return rover_tests.plan_for(mode, fast)
    if mode == "quick":
        return {"mode": "quick", "static_start_s": 12.0, "static_end_s": 6.0,
                "spin_levels": [0.20, 0.25, 0.30, 0.40, 0.50], "spin_reps": 1, "spin_on_s": 2.0, "spin_off_s": 1.7,
                "long_levels": [0.30], "long_on_s": 4.0, "long_off_s": 2.0,
                "line_levels": [0.14], "line_reps": 1, "line_on_s": 1.2, "line_off_s": 2.0,
                "line_long_levels": [], "line_long_on_s": 2.5, "motion": True}
    plan = {"mode": "full", "static_start_s": 60.0, "static_end_s": 20.0,
            # v2.3: the real rover does not turn below u~0.2 (breakaway), so levels are dense around 0.2-0.3
            "spin_levels": [0.16, 0.18, 0.20, 0.22, 0.24, 0.26, 0.28, 0.30, 0.35, 0.40, 0.45, 0.50], "spin_reps": 2,
            "spin_on_s": 2.0, "spin_off_s": 1.7,
            "long_levels": [0.30, 0.40], "long_on_s": 4.0, "long_off_s": 2.2,
            "line_levels": [0.06, 0.10, 0.14, 0.20], "line_reps": 2, "line_on_s": 1.2, "line_off_s": 2.0,
            "line_long_levels": [0.14], "line_long_on_s": 2.5, "motion": True}
    if mode == "connection":
        plan.update({"mode": "connection", "static_start_s": 30.0, "static_end_s": 0.0, "motion": False})
    elif fast:      # v2.10 «surface in 30 min»: the same quantities, fewer repetitions, shorter statics (≈3 min)
        plan.update({"static_start_s": 20.0, "static_end_s": 8.0,
                     "spin_levels": [0.13, 0.16, 0.19, 0.22, 0.25, 0.28, 0.32, 0.40, 0.50], "spin_reps": 1,
                     "spin_off_s": 1.5, "long_levels": [0.30], "long_off_s": 2.0, "line_off_s": 1.8, "fast": True})
    return plan


def plan_durations(plan):
    spins = (len(plan["spin_levels"]) * 2 * plan["spin_reps"] * (plan["spin_on_s"] + plan["spin_off_s"]) +
             len(plan["long_levels"]) * 2 * (plan["long_on_s"] + plan["long_off_s"]))
    lines = (len(plan["line_levels"]) * 2 * plan["line_reps"] * (plan["line_on_s"] + plan["line_off_s"]) +
             len(plan.get("line_long_levels", [])) * 2 * (plan.get("line_long_on_s", 2.5) + plan["line_off_s"]))
    d = {"discovery": 12.0, "static_start": plan["static_start_s"]}
    if plan["motion"]:
        d["spins"] = spins
        d["lines"] = lines
    if plan["static_end_s"] > 0:
        d["static_end"] = plan["static_end_s"]
    return d


STAGE_NAMES = {"discovery": "Перевірка протоколу ESP32", "static_start": "Статика (початок)",
               "spins": "Повороти на місці", "lines": "Вперед-назад", "static_end": "Статика (кінець)",
               "analysis": "Аналіз і звіт", "prepare": "Підготовка: IMU, еталонний скан, вільна площа",
               "arcs": "А. Дуги (керування курсом у русі)", "heading": "Б. Утримання курсу: без корекції / гіроскоп / гіроскоп + LiDAR",
               "turns": "В. Поворот на кут: за часом / за гіроскопом", "route": "Г. Маршрут «квадрат»: три методи",
               "dataset": "Е. Датасет: випадкові команди", "return": "Повернення в центр",
               "relocate": "Поставте ровер на старт", "goto": "Ж. Точка A→B за моделлю",
               "marks": "З. Перевірка за мітками (рулетка)", "mark": "Поставте мітку"}


class Abort(Exception):
    pass


class LinkLost(Exception):
    pass


class _Done(Exception):
    pass


# ============================================================================
#  UI interface (terminal implementation)
# ============================================================================
class CliUI:
    def __init__(self, auto_yes=False):
        self.auto_yes = auto_yes

    def say(self, msg=""):
        print(msg, flush=True)

    def ask(self, stage, prompt):
        if self.auto_yes:
            self.say(prompt + "  [--yes → продовжую]")
            return True
        try:
            ans = input(prompt + "\n  Enter = почати,  s + Enter = пропустити цей етап: ").strip().lower()
        except EOFError:
            return True
        return ans not in ("s", "п", "skip")

    def progress(self, **kw):
        pass

    def check(self):
        pass

    def link_ok(self):
        return True

    def wait_resume(self, reason):
        self.say("Пауза: %s" % reason)
        try:
            input("  Enter = продовжити: ")
        except EOFError:
            pass


# ============================================================================
#  Runner
# ============================================================================
class Runner:
    def __init__(self, opts, log, mcu, lidar, guard, ui, plan):
        self.o = opts
        self.log = log
        self.mcu = mcu
        self.lidar = lidar
        self.guard = guard
        self.ui = ui
        self.plan = plan
        self.spin_cap = None
        self.emu = None
        self.durations = dict(plan["durations"]) if plan.get("durations") else plan_durations(plan)
        self.total = sum(self.durations.values())
        self.done = 0.0
        self.stage = None
        self.stage_done = 0.0
        self.stage_states = {k: "pending" for k in list(self.durations) + ["analysis"]}
        self.boot_ref = mcu.boot_t

    # progress ----------------------------------------------------------------
    def _prog(self, detail="", add=0.0):
        self.stage_done += add
        frac_stage = min(1.0, self.stage_done / max(1e-6, self.durations.get(self.stage, 1.0)))
        overall = min(0.999, (self.done + min(self.stage_done, self.durations.get(self.stage, 0))) / max(1e-6, self.total))
        self.ui.progress(stage=self.stage, detail=detail, stage_frac=frac_stage, overall=overall,
                         stages=dict(self.stage_states))

    # safety ------------------------------------------------------------------
    def check_safety(self, linear=False, motion=False, direction=0):
        self.ui.check()
        if self.mcu.boot_t != self.boot_ref:
            raise Abort("ESP32 перезапустився під час тесту — найімовірніше просадка живлення батареї "
                        "або збій USB. Перевірте заряд і кабель, потім повторіть тест.")
        tilt_max = self.o.get("tilt_max", 30.0)
        tilt = self.mcu.tilt_deg()
        if tilt is not None and tilt > tilt_max:
            raise Abort("нахил %.1f° (усереднено за 1 с) перевищує %.0f° — ровер перекидається?" % (tilt, tilt_max))
        if motion and not self.ui.link_ok():
            raise LinkLost()
        if motion:
            age = self.mcu.rx_age()
            if self.mcu.dead or (age is not None and age > 2.0):
                raise Abort("ESP32 не відповідає (%s) — можлива просадка живлення або збій USB"
                            % ("порт втрачено" if self.mcu.dead else "%.1f с без даних" % age))
        if linear and self.guard and not self.o.get("no_guard"):
            g = self.guard.nearest(direction)
            if g is None:
                raise Abort("немає свіжих даних лідара — рух вперед/назад без контролю перешкод заборонено")
            if g["blocked"]:
                return "перешкода %.2f м @ %.0f°%s" % (g["nearest_m"], g["bearing_deg"],
                                                      {1: " попереду", -1: " позаду"}.get(direction, ""))
        return None

    def wait(self, dur, detail="", count=True):
        t_end = now() + dur
        last = now()
        while now() < t_end:
            self.check_safety()
            time.sleep(0.02)
            if count and now() - last >= 0.5:
                self._prog(detail, now() - last)
                last = now()
        if count:
            self._prog(detail, max(0.0, now() - last))

    def segment(self, name, L, R, on_s, off_s, linear=False, **meta):
        attempts = 0
        while True:
            try:
                return self._segment_once(name, L, R, on_s, off_s, linear, **meta)
            except LinkLost:
                self.mcu.stop_motors()
                self.mcu.oled_quiet = False
                attempts += 1
                self.log.event("link_lost", name=name, attempt=attempts)
                self.ui.say("! Зв'язок з браузером втрачено — мотори зупинено (%s)" % name)
                self.ui.wait_resume("Зв'язок з браузером втрачався. Ровер стоїть. Сегмент «%s» буде повторено." % name)
                self.wait(1.0, count=False)

    def _segment_once(self, name, L, R, on_s, off_s, linear, **meta):
        dirn = (1 if L + R > 0 else -1) if linear else 0      # v2.10: only the corridor the rover drives into
        self.check_safety(linear, motion=True, direction=dirn)
        self.mcu.oled_quiet = True
        self.log.event("seg_start", name=name, L=L, R=R, on_s=on_s, linear=linear, **meta)
        self.mcu.set_cmd(L, R)
        t_end = now() + on_s
        reason = None
        peak = 0.0
        try:
            while now() < t_end:
                reason = self.check_safety(linear, motion=True, direction=dirn)
                if reason:
                    break
                w = self.mcu.yaw_rate_dps()
                if w is not None:
                    peak = max(peak, abs(w))
                time.sleep(0.01)
        except LinkLost:
            self.mcu.set_cmd(0.0, 0.0)
            self.log.event("seg_stop", name=name, early="link_lost", interrupted=True)
            raise
        except BaseException as e:
            self.mcu.set_cmd(0.0, 0.0)
            self.log.event("seg_stop", name=name, early="abort: %s" % e, interrupted=True)
            raise
        finally:
            self.mcu.set_cmd(0.0, 0.0)
        self.log.event("seg_stop", name=name, early=reason)
        if reason:
            self.ui.say("    ! зупинено раніше: %s" % reason)
        self._prog(name, on_s)
        self.wait(off_s, name)
        self.mcu.oled_quiet = False
        return peak, reason

    # ---- room for straight segments (v2.10): reposition instead of driving into an obstacle -------------
    def _rover_pts(self):
        """Live scan in the rover frame (x forward along the motion axis, y left), m."""
        sc = self.lidar.last_scan if self.lidar else None
        if not sc or now() - sc["t1"] > 0.8 or not self.guard:
            return []
        g = self.guard
        out = []
        for a, d in zip(sc["a"], sc["d"]):
            r = d / 1000.0
            if d <= 0 or r < g.ignore_below or r > 6.0 or int(a) % 360 in g.mask:
                continue
            rel = math.radians(-a - g.fwd_deg)
            out.append((r * math.cos(rel), r * math.sin(rel)))
        return out

    def free_along(self):
        """Free length of the motion corridor ahead and behind the LiDAR, m (None without a fresh scan)."""
        pts = self._rover_pts()
        if not pts:
            return None, None
        hw = self.guard.half_w
        f = b = 6.0
        for x, y in pts:
            if abs(y) <= hw:
                if x > 0:
                    f = min(f, x)
                else:
                    b = min(b, -x)
        return f, b

    def ensure_room(self, need_f, need_b, label=""):
        """Before a straight segment: enough free corridor in front/behind? If not, turn to the most open axis and
        move to the middle of it (logged as 'repos' segments that the analysis ignores). False -> skip the segment."""
        if not self.guard or not self.lidar or self.o.get("no_guard") or not self.plan.get("motion", True):
            return True
        f, b = self.free_along()
        if f is None:
            return True
        if f >= need_f and b >= need_b:
            return True
        self.repos_n = getattr(self, "repos_n", 0) + 1
        if self.repos_n > 12:
            self.log.event("repos_skip", label=label, front=round(f, 3), back=round(b, 3), why="limit")
            return False
        self.ui.say("    мало місця перед «%s»: спереду %.2f м, ззаду %.2f м (потрібно %.2f / %.2f) — переставляюся" % (
            label, f, b, need_f, need_b))
        self.log.event("repos_start", label=label, front=round(f, 3), back=round(b, 3), need_f=round(need_f, 3),
                       need_b=round(need_b, 3))
        try:
            import rover_nav as nv
            pts = self._rover_pts()
            a, fa, ba = nv.best_axis(pts, self.guard.half_w)
            rot = a if a <= 90 else a - 180
            if abs(rot) > 6 and min(fa, ba) > min(f, b) + 0.08:
                self._repos_turn(rot)
            f, b = self.free_along()
            if f is not None and (f < need_f or b < need_b):
                self._repos_shift(0.5 * ((f - need_f) - (b - need_b)))
        except Abort:
            raise
        except Exception as e:                                  # never lose the test because of a reposition
            self.log.event("repos_error", err=repr(e))
        f, b = self.free_along()
        ok = f is not None and f >= need_f and b >= need_b
        self.log.event("repos_end", label=label, front=f and round(f, 3), back=b and round(b, 3), ok=ok)
        if not ok:
            self.ui.say("    ! місця все одно замало (спереду %s, ззаду %s м) — сегмент пропущено" % (
                f and round(f, 2), b and round(b, 2)))
            self.log.event("repos_skip", label=label, front=f and round(f, 3), back=b and round(b, 3), why="room")
        return ok

    def _repos_turn(self, rot):
        d = 1 if rot > 0 else -1
        name = "repos_turn_%d" % self.repos_n
        u = 0.30
        h0 = self.mcu.heading
        self.log.event("seg_start", name=name, seg="repos", L=-d * u, R=d * u, target_deg=round(rot, 1))
        t0 = now()
        reason = None
        try:
            while True:
                if now() - t0 > 7.0:
                    reason = "timeout"
                    break
                self.check_safety(motion=True)
                dh = d * (self.mcu.heading - h0)
                if dh >= abs(rot) - 7.0:
                    break
                if now() - t0 > 0.8 and dh < 3.0:
                    u = min(0.55, u + 0.002)                   # not turning yet: more torque, slowly
                self.mcu.set_cmd(-d * u, d * u)
                time.sleep(0.02)
        finally:
            self.mcu.set_cmd(0.0, 0.0)
        self.log.event("seg_stop", name=name, early=reason)
        self.wait(0.9, count=False)
        self.log.event("seg_result", name=name, dheading_gz=round(self.mcu.heading - h0, 2))

    def _repos_shift(self, s):
        """Drive along the axis so that the corridor margins ahead/behind become equal (s > 0: forward)."""
        if abs(s) < 0.04:
            return
        d = 1 if s > 0 else -1
        s = min(abs(s), 0.6)
        f0, b0 = self.free_along()
        name = "repos_shift_%d" % self.repos_n
        u = 0.12
        self.log.event("seg_start", name=name, seg="repos", L=d * u, R=d * u, shift_m=round(d * s, 3), linear=True)
        t0 = now()
        reason = None
        try:
            while now() - t0 < 6.0:
                reason = self.check_safety(True, motion=True, direction=d)
                if reason:
                    break
                f, b = self.free_along()
                if f is not None:
                    if d > 0:
                        moved = (f0 - f) if f0 < 5.9 else (b - b0)
                    else:
                        moved = (b0 - b) if b0 < 5.9 else (f - f0)
                    if moved >= s - 0.02:
                        break
                self.mcu.set_cmd(d * u, d * u)
                time.sleep(0.02)
        finally:
            self.mcu.set_cmd(0.0, 0.0)
        self.log.event("seg_stop", name=name, early=reason)
        self.wait(0.9, count=False)

    def run_stage(self, stage, fn, prompt=None):
        self.stage = stage
        self.stage_done = 0.0
        if prompt is not None:
            self.stage_states[stage] = "confirm"
            self._prog("очікує підтвердження")
            if not self.ui.ask(stage, prompt):
                self.stage_states[stage] = "skipped"
                self.log.event("stage_skipped", name=stage)
                self.done += self.durations.get(stage, 0)
                self._prog("пропущено")
                return False
        self.stage_states[stage] = "running"
        self.log.event("phase_start", name=stage)
        self.ui.say("\n=== %s ===" % STAGE_NAMES.get(stage, stage))
        self._prog("")
        try:
            fn()
            self.stage_states[stage] = "done"
        except BaseException:
            self.stage_states[stage] = "aborted"
            raise
        finally:
            self.mcu.stop_motors()
            self.mcu.oled_quiet = False
            self.log.event("phase_end", name=stage)
            self.done += self.durations.get(stage, 0)
            self.stage_done = 0.0
            self._prog("")
        return True

    # stages ------------------------------------------------------------------
    def discovery(self):
        m, ui = self.mcu, self.ui
        m.send({"T": 143, "cmd": 0})           # echo off: the ESP32 was echoing every command back (2x traffic)
        ui.say("Слухаю ESP32 3 с без запитів...")
        t_a = now()
        self.wait(3.0, "прослуховування")
        self.log.event("disc_passive", t_from=t_a, t_to=now())
        for cmd in ({"T": 130}, {"T": 126}):
            t_a = now()
            m.send(cmd)
            self.wait(1.0, "запит T:%d" % cmd["T"])
            self.log.event("disc_single", cmd=cmd["T"], t_from=t_a, t_to=now())
        ui.say("Опитування T:126 з частотою 50 Гц протягом 3 с...")
        t_a = now()
        m.poll_hz = 50.0
        self.wait(3.0, "опитування IMU 50 Гц")
        m.poll_hz = 0.0
        self.wait(0.3, count=False)
        self.log.event("disc_poll50", t_from=t_a, t_to=now())
        ui.say("Потік телеметрії T:131 — слухаю 4 с...")
        m.send({"T": 131, "cmd": 1})
        self.wait(0.5, count=False)
        t_a = now()
        self.wait(4.0, "потік телеметрії")
        self.log.event("disc_stream", t_from=t_a, t_to=now())

        def rates(a, b):
            msgs = [o for t, o in m.rx if a <= t <= b]
            useful = [o for o in msgs if pick_key(flatten(o).keys(), YAW_NAMES + GZ_NAMES)]
            return len(useful) / max(1e-3, b - a)

        ev = {e["kind"]: e for e in self.log.events if e["kind"].startswith("disc_")}
        poll_useful = rates(ev["disc_poll50"]["t_from"], ev["disc_poll50"]["t_to"])
        stream_useful = rates(ev["disc_stream"]["t_from"], ev["disc_stream"]["t_to"])
        all_keys = set()
        for _, o in m.rx:
            all_keys |= set(flatten(o).keys())
        m.yaw_key = pick_key(all_keys, YAW_NAMES)
        gz_key = pick_key(all_keys, GZ_NAMES)
        gz_in_stream = any(gz_key and gz_key in flatten(o) for t, o in m.rx
                           if ev["disc_stream"]["t_from"] <= t <= ev["disc_stream"]["t_to"] and o.get("T") != 1002)
        if stream_useful >= 15.0 and (gz_in_stream or not gz_key):
            m.poll_hz, strategy = 0.0, "stream"
        elif stream_useful >= 15.0 and gz_key and poll_useful >= 2.0:
            m.poll_hz = max(10.0, min(40.0, 0.7 * poll_useful))
            strategy = "stream+poll_T126@%.0fHz" % m.poll_hz
        elif poll_useful >= 2.0:
            m.poll_hz = max(10.0, min(40.0, 0.8 * (poll_useful + stream_useful)))
            strategy = "poll_T126@%.0fHz" % m.poll_hz
        else:
            strategy = "none"
        self.log.event("imu_strategy", strategy=strategy, stream_rate=round(stream_useful, 2),
                       poll_rate=round(poll_useful, 2), yaw_key=m.yaw_key, gz_key=gz_key, keys=sorted(all_keys))
        ui.say("Ключі телеметрії: %s" % (", ".join(sorted(all_keys)) or "немає JSON!"))
        ui.say("yaw: %s, gz: %s; потік %.1f Гц, опитування %.1f Гц → %s" % (m.yaw_key, gz_key, stream_useful,
                                                                            poll_useful, strategy))
        if strategy == "none":
            ui.say("! IMU-даних немає: повороти обмежено рівнем 0.30, аналіз лише за LiDAR.")
            self.spin_cap = 0.30

    def static(self, dur, label):
        self.ui.say("Не торкайтеся ровера %.0f с..." % dur)
        self.log.event("static_window", label=label, t_from=now(), dur=dur)
        self.wait(dur, "статика: не торкатися")
        self.log.event("static_window_end", label=label, t_to=now())

    def spins(self):
        plan = self.plan
        omega_max = self.o.get("omega_max", 250.0)
        for rep in range(plan["spin_reps"]):
            for u in plan["spin_levels"]:
                if self.spin_cap is not None and u > self.spin_cap + 1e-9:
                    self.ui.say("    рівень %.3f пропущено (обмеження %.3f)" % (u, self.spin_cap))
                    self._prog("пропущено", 2 * (plan["spin_on_s"] + plan["spin_off_s"]))
                    continue
                for d in (+1, -1):
                    name = "spin_u%.3f_%s_r%d" % (u, "ccw" if d > 0 else "cw", rep + 1)
                    self.ui.say("поворот u=%.3f %s (повтор %d)" % (u, "↺" if d > 0 else "↻", rep + 1))
                    peak, _ = self.segment(name, -d * u, d * u, plan["spin_on_s"], plan["spin_off_s"],
                                           seg="spin", u=u, dir=d, rep=rep + 1)
                    if peak > omega_max:
                        self.spin_cap = u
                        self.log.event("spin_cap", u=u, peak_dps=round(peak, 1))
                        self.ui.say("    ω≈%.0f °/с > %.0f °/с — вищі рівні пропускаю" % (peak, omega_max))
        for u in plan["long_levels"]:
            if self.spin_cap is not None and u > self.spin_cap + 1e-9:
                self._prog("пропущено", 2 * (plan["long_on_s"] + plan["long_off_s"]))
                continue
            for d in (+1, -1):
                name = "spinlong_u%.3f_%s" % (u, "ccw" if d > 0 else "cw")
                self.ui.say("довгий поворот u=%.3f %s" % (u, "↺" if d > 0 else "↻"))
                self.segment(name, -d * u, d * u, plan["long_on_s"], plan["long_off_s"],
                             seg="spinlong", u=u, dir=d, rep=1)

    def lines(self):
        plan = self.plan
        stop_m = self.guard.stop_m if self.guard else 0.30

        def need(u, on_s):                       # expected travel (generous speed guess) + guard distance + margin
            return 1.8 * max(0.0, u - 0.03) * on_s + stop_m + 0.06
        for rep in range(plan["line_reps"]):
            for u in plan["line_levels"]:
                for d in (+1, -1):
                    name = "line_u%.3f_%s_r%d" % (u, "fwd" if d > 0 else "back", rep + 1)
                    n_ = need(u, plan["line_on_s"])
                    if not self.ensure_room(n_ if d > 0 else 0.0, n_, name):
                        self._prog("пропущено", plan["line_on_s"] + plan["line_off_s"])
                        continue
                    self.ui.say("%s u=%.3f (повтор %d)" % ("вперед" if d > 0 else "назад", u, rep + 1))
                    self.segment(name, d * u, d * u, plan["line_on_s"], plan["line_off_s"], linear=True,
                                 seg="line", u=u, dir=d, rep=rep + 1)
        for u in plan.get("line_long_levels", []):
            for d in (+1, -1):
                name = "linelong_u%.3f_%s" % (u, "fwd" if d > 0 else "back")
                n_ = need(u, plan.get("line_long_on_s", 2.5))
                if not self.ensure_room(n_ if d > 0 else 0.0, n_, name):
                    self._prog("пропущено", plan.get("line_long_on_s", 2.5) + plan["line_off_s"])
                    continue
                self.ui.say("довгий %s u=%.3f (~0,4 м, для кривизни траєкторії)" % ("вперед" if d > 0 else "назад", u))
                self.segment(name, d * u, d * u, plan.get("line_long_on_s", 2.5), plan["line_off_s"], linear=True,
                             seg="line", u=u, dir=d, rep=1, long=True)


# ============================================================================
#  Session: run one complete test with already opened devices
# ============================================================================
def run_session(opts, ui, mcu, lidar, emu=None, lidar_info=None):
    """opts: mode, surface, track_mm, lidar_offset_mm, notes, guard_m, omega_max, tilt_max, no_guard, out_dir,
    demo, analysis. Returns dict(outdir, zip, aborted, summary)."""
    plan = make_plan(opts.get("mode", "full"), bool(opts.get("fast")))
    stamp = time.strftime("%Y%m%d_%H%M%S")
    outdir = Path(opts.get("out_dir") or (HERE / "results")) / ("wave_rover_test_%s%s" % (stamp, "_demo" if opts.get("demo") else ""))
    outdir.mkdir(parents=True, exist_ok=True)
    console = open(outdir / "console.log", "w", encoding="utf-8")
    base_say = ui.say

    def say(msg=""):
        base_say(msg)
        try:
            console.write(str(msg) + "\n")
            console.flush()
        except Exception:
            pass

    ui.say = say
    log = DataLog(outdir)
    meta = {"version": VERSION, "started": time.strftime("%Y-%m-%d %H:%M:%S"), "host": socket.gethostname(),
            "python": sys.version.split()[0], "platform": platform.platform(), "demo": bool(opts.get("demo")),
            "mcu_port": mcu.path, "lidar_port": lidar.path if lidar else None, "lidar_info_probe": lidar_info,
            "plan": plan, "options": {k: v for k, v in opts.items() if k not in ("out_dir",)},
            "cmd_hz": mcu.cmd_hz, "command_format": '{"T":1,"L":<left>,"R":<right>}; spin CCW: L=-u, R=+u'}
    try:
        meta["os_release"] = Path("/etc/os-release").read_text().splitlines()[:4]
    except Exception:
        pass
    say("Результати: %s" % outdir)
    mcu.estop = False
    mcu.yaw_key = None
    mcu.start_recording(log)
    if lidar:
        lidar.start_recording(log)
    guard = Guard(lidar, stop_m=opts.get("guard_m", 0.30)) if lidar else None
    if guard:
        guard.fwd_deg = float(opts.get("lidar_forward_deg") or 0.0)
    run = Runner(opts, log, mcu, lidar, guard, ui, plan)
    run.emu = emu
    aborted = None
    try:
        mcu.stop_motors()
        if plan["mode"] in TEST_MODES:
            import rover_tests
            rover_tests.run_mode(run, plan, opts)
            raise _Done()
        run.run_stage("discovery", run.discovery)
        if lidar:
            time.sleep(0.5)
            say("LiDAR: %d сканів, info=%s" % (len(lidar.scans), lidar.info))
        run.run_stage("static_start", lambda: run.static(plan["static_start_s"], "start"),
                      prompt="Поставте ровер на підлогу в центрі вільної зони (≥1 м з боків, ≥1,5 м спереду і ззаду). "
                             "Батарея заряджена, людей і рухомих предметів у кімнаті немає. Під час статики не торкайтеся ровера.")
        if lidar and guard:
            mask = guard.learn_mask(lidar.scans[-30:])
            log.event("guard_mask", bins=mask)
            if mask:
                say("Захист ігнорує кути (власні деталі ровера?): %s" % mask[:40])
        if plan["motion"]:
            run.run_stage("spins", run.spins,
                          prompt="Ровер крутитиметься на місці з наростаючою швидкістю (до %.2f), ~%d с. "
                                 "Не підходьте ближче 0,5 м. Кнопка СТОП — завжди внизу сторінки."
                                 % (max(plan["spin_levels"]), run.durations["spins"]))
            if lidar and lidar.scans:
                run.run_stage("lines", run.lines,
                              prompt="Ровер поїде вперед і назад (до ~0,8 м, повертається на місце). "
                                     "Перевірте, що спереду і ззаду ≥1,5 м вільно.")
            else:
                say("Вперед-назад пропущено: без лідара немає захисту від зіткнення.")
                run.stage_states["lines"] = "skipped"
                run.done += run.durations.get("lines", 0)
        if plan["static_end_s"] > 0:
            run.run_stage("static_end", lambda: run.static(plan["static_end_s"], "end"))
    except _Done:
        pass
    except Abort as e:
        mcu.stop_motors()
        aborted = str(e)
        say("!!! АВАРІЙНА ЗУПИНКА: %s" % aborted)
        log.event("abort", reason=aborted)
    except KeyboardInterrupt:
        mcu.stop_motors()
        aborted = "Ctrl+C"
        say("!!! Перервано — мотори зупинено")
        log.event("abort", reason="user_interrupt")
    except Exception as e:
        try:
            mcu.stop_motors()
        except Exception:
            pass
        aborted = "error: %r" % e
        import traceback
        say(traceback.format_exc())
        log.event("abort", reason=aborted)
    finally:
        mcu.stop_motors()
        mcu.oled_quiet = False
        meta["mcu_stats"] = {"rx_json": len(mcu.rx), "rx_bad": mcu.rx_bad, "tx": mcu.tx_count}
        mcu.stop_recording()
        if lidar:
            meta["lidar_info"] = lidar.info
            meta["lidar_stats"] = {"scans": len(lidar.scans), "nodes": lidar.nodes,
                                   "resync_bytes": lidar.resync, "restarts": lidar.restarts}
            lidar.stop_recording()
        if emu:
            meta["demo_truth"] = emu.truth()

    meta["finished"] = time.strftime("%Y-%m-%d %H:%M:%S")
    meta["aborted"] = aborted
    meta["stage_states"] = run.stage_states
    log.close()
    (outdir / "run_meta.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")
    if lidar:
        lidar.scans = []
    mcu.rx = []

    summary = None
    if opts.get("analysis", True):
        run.stage = "analysis"
        run.stage_states["analysis"] = "running"
        run._prog("аналіз даних")
        say("Аналіз даних (на Raspberry Pi 1–3 хв)...")
        try:
            sys.path.insert(0, str(HERE))
            import rover_analysis
            summary = rover_analysis.analyze(outdir, verbose=False)
            run.stage_states["analysis"] = "done"
        except Exception as e:
            import traceback
            (outdir / "analysis_error.txt").write_text(traceback.format_exc(), encoding="utf-8")
            say("! Аналіз не вдався, сирі дані збережено: %r" % e)
            run.stage_states["analysis"] = "aborted"
    console.close()
    ui.say = base_say
    zpath = outdir.with_suffix(".zip")
    with zipfile.ZipFile(zpath, "w", compression=zipfile.ZIP_DEFLATED) as z:
        for f in sorted(outdir.iterdir()):
            z.write(f, arcname="%s/%s" % (outdir.name, f.name))
        for src in ("rover_core.py", "rover_analysis.py", "rover_web.py"):
            if (HERE / src).exists():
                z.write(HERE / src, arcname="%s/code/%s" % (outdir.name, src))
    run.done = run.total
    ui.progress(stage="done", detail="готово", stage_frac=1.0, overall=1.0, stages=dict(run.stage_states))
    ui.say("ГОТОВО: %s (%.1f МБ)%s" % (zpath, zpath.stat().st_size / 1e6, ("  — перервано: " + aborted) if aborted else ""))
    return {"outdir": str(outdir), "zip": str(zpath), "aborted": aborted, "summary": summary}
