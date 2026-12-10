# -*- coding: utf-8 -*-
"""
WAVE ROVER — ручне керування з допомогою, жива LiDAR-одометрія і карта приміщення (v2.8).

DriveController: сторінка надсилає «намір» (вперед/назад −1…1, поворот −1…1) кожні 100 мс, сервер 50 разів
за секунду рахує команди бортів. Режими допомоги:
  none      — команди напряму (як раніше, але до 100 %);
  model     — лише модель: різниця бортів підбирається моделлю так, щоб прогнозована кутова швидкість
              дорівнювала бажаній (0 при русі прямо). Датчики не використовуються — перевірка якості моделі;
  gyro      — гіроскоп: прямо — утримання курсу (ПІ), поворот — регулювання кутової швидкості;
  model_gyro— модель дає початкову команду, гіроскоп добирає залишок.
Безпека: обмеження швидкості, плавний розгін, гальмівний шлях залежно від швидкості (коридор руху за LiDAR),
сповільнення біля перешкод, нахил, аварійна зупинка, сторожовий таймер зв'язку.

LiveOdom: поза ровера за LiDAR (ICP скан → ключовий скан, перевірка обертання гіроскопом, періодичне зіставлення
з картою) + сітка зайнятості 5 см. Карту можна зберегти (PGM + YAML у форматі ROS map_server, SVG).
"""
import base64
import math
import threading
import time
from collections import deque

import rover_core as core
import rover_learn as rl
import rover_nav as nv

DRIVE_TIMEOUT_S = 0.35
GRID = 0.05


def clamp(x, a, b):
    return a if x < a else b if x > b else x


# ============================================================================
#  Kinematic predictor from the identified parameters (works without any learning)
# ============================================================================
class IdentModel:
    """(v, ω) step model built from the identification of the surface (line_k, u0, k_delta, spin table)."""
    name = "Кінематична (ідентифікація)"

    def __init__(self, md):
        md = md or {}
        tb = md.get("spin_table") or [[0.222, 0.0], [0.3, 39.6], [0.4, 100.6], [0.5, 204.6]]
        self.p = {"K": float(md.get("line_k") or 1.73), "u0": float(md.get("line_u0") or 0.042),
                  "kd": float(md.get("k_delta") or 10.0), "c": 0.0,
                  "spin": [(float(u), math.radians(float(w))) for u, w in tb],
                  "av": 1 - math.exp(-rl.DT / 0.09), "aw": 1 - math.exp(-rl.DT / 0.09), "d": 1}
        self._m = rl.PhysModel()
        self._m.p = self.p

    def predict(self, f):
        return self._m.predict(f)


# ============================================================================
#  Manual driving with assistance
# ============================================================================
class DriveController:
    MODES = ("none", "model", "gyro", "model_gyro")

    def __init__(self, ctl):
        self.ctl = ctl              # rover_web.Controller (mcu, lidar, guard, model())
        self.intent = {"f": 0.0, "t": 0.0, "time": 0.0}
        self.set = {"max_u": 0.30, "turn_u": 0.35, "ramp_s": 0.4, "assist": "gyro", "model": None,
                    "w_max": 90.0, "slowdown": True}
        self.models = None          # learned {name: predictor}
        self.L = self.R = 0.0
        self.active = False
        self.info = ""
        self.href = None            # heading reference for straight driving (deg, mcu.heading frame)
        self.i_term = 0.0
        self.d_fb = 0.0             # gyro correction of Δ for turning
        self.last_t = time.monotonic()
        self.ff_cache = {}
        self.still_since = None
        self.trace = deque(maxlen=400)
        self.volt = None            # battery voltage given to voltage-compensated models
        self.volt_t = 0.0
        self.manual_t = 0.0         # last joystick command from the person (automation yields to it)
        self.guard_off_until = 0.0  # obstacle stop switched off by the person (to get out of a dead end)

    # ---- settings / models ---------------------------------------------------------
    def set_models(self, models):
        self.models = models
        self.ff_cache = {}
        names = self.model_names()
        if self.set.get("model") not in names:
            pref = [n for n in names if n.startswith("Гібрид")] or [n for n in names if "MLP" in n] or names
            self.set["model"] = pref[0] if pref else None

    def model_names(self):
        n = [IdentModel.name]
        if self.models:
            n += [k for k in self.models if not k.startswith("Без моделі")]
        return n

    def model_obj(self, name=None):
        name = name or self.set.get("model")
        if self.models and name in self.models:
            return self.models[name]
        return IdentModel(self.ctl.model())

    def configure(self, b):
        s = self.set
        if "max_u" in b:
            s["max_u"] = clamp(float(b["max_u"]), 0.05, 1.0)
        if "turn_u" in b:
            s["turn_u"] = clamp(float(b["turn_u"]), 0.1, 1.0)
        if "ramp_s" in b:
            s["ramp_s"] = clamp(float(b["ramp_s"]), 0.0, 2.0)
        if "w_max" in b:
            s["w_max"] = clamp(float(b["w_max"]), 20.0, 300.0)
        if b.get("assist") in self.MODES:
            if s["assist"] != b["assist"]:
                self.href = None
                self.i_term = self.d_fb = 0.0
            s["assist"] = b["assist"]
        if b.get("model") in self.model_names():
            s["model"] = b["model"]
            self.ff_cache = {}
        if "slowdown" in b:
            s["slowdown"] = bool(b["slowdown"])
        return dict(s)

    def command(self, f, t):
        self.intent = {"f": clamp(float(f), -1.0, 1.0), "t": clamp(float(t), -1.0, 1.0), "time": time.monotonic()}

    def stop(self):
        self.intent = {"f": 0.0, "t": 0.0, "time": 0.0}

    GUARD_OFF_S = 90.0
    GUARD_OFF_U = 0.15          # crawl limit while the obstacle stop is off

    def guard_off(self):
        return time.monotonic() < self.guard_off_until

    def set_guard(self, on):
        self.guard_off_until = 0.0 if on else time.monotonic() + self.GUARD_OFF_S
        return self.guard_off()

    # ---- helpers -----------------------------------------------------------------
    def _gz(self, m):
        g = list(m.gz_hist)[-3:]
        if not g or core.now() - g[-1][0] > 0.3:
            return None
        return sum(v for _, v in g) / len(g) - m.gz_bias

    def _ensure_imu(self, m):
        if m.poll_hz < 30:
            m.send({"T": 143, "cmd": 0})
            m.poll_hz = 40.0

    def corridor(self, direction):
        """Nearest obstacle ahead (direction +1) or behind (−1) inside the rover's corridor, m."""
        lid = self.ctl.lidar
        sc = lid.last_scan if lid else None
        if not sc or core.now() - sc["t1"] > 0.6:
            return None
        g = self.ctl.jog_guard
        mask = g.mask if g else set()
        fwd = float(self.ctl.model().get("lidar_forward_deg") or 0.0)
        best = 99.0
        for a, d in zip(sc["a"], sc["d"]):
            if d <= 0:
                continue
            r = d / 1000.0
            if r < 0.16:
                continue
            b = int(a) % 360
            if b in mask:
                continue
            rel = math.radians(-a - fwd)
            x, y = r * math.cos(rel) * direction, r * math.sin(rel)
            if x > 0 and abs(y) <= 0.15 and x < best:
                best = x
        return best

    def stop_dist(self, u):
        v = float(self.ctl.model().get("line_k") or 1.73) * abs(u)
        return 0.25 + 0.35 * v + v * v / (2 * 1.5)     # margin + reaction 0.35 s + braking 1.5 m/s²

    def feedforward(self, u, w_des):
        """Δ for which the chosen model predicts angular rate w_des (deg/s) at forward command u."""
        key = (self.set.get("model"), round(u, 2), round(w_des / 5.0))
        if key in self.ff_cache:
            return self.ff_cache[key]
        m = self.model_obj()
        target = math.radians(w_des)

        def w_of(dl):                         # steady angular rate: mean over 1…2 s of constant command
            sim = rl.Sim(m)
            acc = 0.0
            for k in range(20):
                sim.step(u - dl, u + dl)
                if k >= 10:
                    acc += sim.st[1]
            return acc / 10.0
        lo, hi = -0.6, 0.6
        flo, fhi = w_of(lo) - target, w_of(hi) - target
        if flo * fhi > 0:
            dl = lo if abs(flo) < abs(fhi) else hi
        else:
            for _ in range(14):
                mid = 0.5 * (lo + hi)
                fm = w_of(mid) - target
                if fm * flo <= 0:
                    hi, fhi = mid, fm
                else:
                    lo, flo = mid, fm
            dl = 0.5 * (lo + hi)
        if len(self.ff_cache) > 400:
            self.ff_cache = {}
        self.ff_cache[key] = dl
        return dl

    # ---- the 50 Hz step ----------------------------------------------------------------
    def step(self):
        c = self.ctl
        m = c.mcu
        tnow = time.monotonic()
        dt = clamp(tnow - self.last_t, 0.0, 0.1)
        self.last_t = tnow
        if not m or c.test_running:
            self.active = False
            return
        self._ensure_imu(m)
        if tnow - self.volt_t > 3.0 and self.models:
            self.volt_t = tnow
            v = m.value(core.VOLT_NAMES, 5.0)
            if v and (self.volt is None or abs(v - self.volt) > 0.08):
                self.volt = v
                for mdl in self.models.values():
                    rl.set_voltage(mdl, v)
                self.ff_cache = {}
        it = self.intent
        fresh = tnow - it["time"] < DRIVE_TIMEOUT_S
        f, tr = (it["f"], it["t"]) if fresh else (0.0, 0.0)
        s = self.set
        reason = ""
        gz = self._gz(m)
        # bias while standing still
        if abs(f) < 1e-3 and abs(tr) < 1e-3 and abs(self.L) < 1e-3 and abs(self.R) < 1e-3:
            if self.still_since is None:
                self.still_since = tnow
            elif tnow - self.still_since > 2.5:
                m.estimate_gz_bias(2.0)
                self.still_since = tnow - 0.5
        else:
            self.still_since = None
        # ---- desired commands
        u = f * s["max_u"]
        assist = s["assist"]
        need_gyro = assist in ("gyro", "model_gyro")
        if need_gyro and gz is None:
            reason = "немає даних гіроскопа — допомога вимкнена"
            assist = "none" if assist == "gyro" else "model"
        spin = abs(f) < 0.05
        if spin:
            u = 0.0
        if abs(tr) < 0.05 and not spin:                    # straight
            w_des = 0.0
        else:
            w_des = tr * (s["w_max"] if spin else min(s["w_max"], 60.0))
        if assist == "none":
            if spin:
                dl = tr * s["turn_u"]
            else:
                dl = tr * max(0.05, 0.6 * abs(u)) if abs(tr) >= 0.05 else 0.0
            self.href = None
        else:
            ff = self.feedforward(u, w_des) if assist in ("model", "model_gyro") else 0.0
            if assist == "gyro" and spin:
                ff = math.copysign(tests_spin_u(abs(w_des), c.model()), w_des) if abs(w_des) > 1 else 0.0
            elif assist == "gyro":
                ff = math.radians(w_des) / max(1.0, kd_at(c.model(), u))
            fb = 0.0
            if need_gyro and gz is not None:
                if w_des == 0.0 and not spin and abs(f) > 1e-3:   # heading hold
                    if self.href is None:
                        if abs(gz) < 25:
                            self.href = m.heading
                            self.i_term = 0.0
                    if self.href is not None:
                        kd = float(c.model().get("k_delta") or 10.0)
                        kp = 1.0 / (kd * 0.6)
                        ki = kp / 1.5
                        e = math.radians(core.wrap180(self.href - m.heading)) if hasattr(core, "wrap180") else \
                            math.radians(((self.href - m.heading + 180) % 360) - 180)
                        self.i_term = clamp(self.i_term + ki * e * dt, -0.12, 0.12)
                        fb = clamp(kp * e + self.i_term, -0.15, 0.15)
                    self.d_fb = 0.0
                else:                                             # rate regulation
                    self.href = None
                    self.d_fb = clamp(self.d_fb + 0.008 * (w_des - gz) * dt, -0.5, 0.5)
                    fb = self.d_fb
                    if abs(f) < 1e-3 and abs(tr) < 1e-3:
                        self.d_fb = 0.0
            else:
                self.href = None if abs(f) < 1e-3 else self.href
            dl = ff + fb
            if abs(f) < 1e-3 and abs(tr) < 1e-3:
                dl = 0.0
                self.href = None
                self.i_term *= 0.98
        L_t, R_t = clamp(u - dl, -1.0, 1.0), clamp(u + dl, -1.0, 1.0)
        if assist in ("model", "model_gyro"):
            rg = getattr(self.model_obj(), "train_range", None) or {}
            if rg.get("u_max") and abs(u) > rg["u_max"] * 1.15:
                reason = "швидкість поза межами навчання моделі (до %.2f) — прогноз ненадійний" % rg["u_max"]
        # ---- safety: tilt, obstacles (braking distance grows with speed), soft slow-down
        tilt = m.tilt_deg()
        if tilt is not None and tilt > 30:
            L_t = R_t = 0.0
            reason = "нахил %.0f° >30°" % tilt
        lin = 0.5 * (L_t + R_t)
        if self.guard_off():
            k = max(abs(L_t), abs(R_t))
            if L_t * R_t > 0 and k > self.GUARD_OFF_U:   # forward/back: crawl only (turning in place unchanged)
                L_t, R_t = L_t * self.GUARD_OFF_U / k, R_t * self.GUARD_OFF_U / k
            reason = "ЗАХИСТ ВИМКНЕНО (ще %d с) — лише повзком, обережно" % (self.guard_off_until - tnow)
        elif abs(lin) > 0.02 and L_t * R_t > 0:
            dirn = 1 if lin > 0 else -1
            dist = self.corridor(dirn)
            sd = self.stop_dist(lin)
            if dist is None:
                L_t = R_t = 0.0
                reason = "немає даних лідара — вперед/назад заблоковано"
            elif dist < sd:
                L_t = R_t = 0.0
                reason = "перешкода %.2f м %s (гальмівний шлях %.2f м)" % (dist, "попереду" if dirn > 0 else "позаду", sd)
            elif s["slowdown"] and dist < 2.5 * sd:
                k = clamp((dist - sd) / (1.5 * sd), 0.25, 1.0)
                L_t, R_t = L_t * k, R_t * k
                reason = "сповільнення: перешкода %.2f м" % dist
        if m.estop or m.dead:
            L_t = R_t = 0.0
        # ---- ramp (acceleration limit); braking is immediate
        if s["ramp_s"] > 0:
            stepu = dt / s["ramp_s"]

            def ramp(cur, tgt):
                if abs(tgt) < abs(cur) and cur * tgt >= 0:
                    return tgt
                return cur + clamp(tgt - cur, -stepu, stepu)
            L_n, R_n = ramp(self.L, L_t), ramp(self.R, R_t)
        else:
            L_n, R_n = L_t, R_t
        self.info = reason
        moving = abs(L_n) > 1e-3 or abs(R_n) > 1e-3
        if moving:
            if (round(L_n, 3), round(R_n, 3)) != m.cmd:
                m.set_cmd(round(L_n, 3), round(R_n, 3))
            self.active = True
        elif self.active:
            m.stop_motors()
            self.active = False
        self.L, self.R = L_n if moving else 0.0, R_n if moving else 0.0
        self.trace.append((core.now(), self.L, self.R, gz))
        fd = getattr(c, "freedrive", None)
        if fd is not None:
            fd.feed(self.L, self.R, gz)

    # ---- prediction for the page -------------------------------------------------------
    def predict_path(self, seconds=2.0):
        """Where the chosen model says the rover goes in the next seconds with the current commands."""
        m = self.model_obj()
        g = self._gz(self.ctl.mcu) if self.ctl.mcu else None
        sim = rl.Sim(m, 0.0, math.radians(g) if g is not None else 0.0)
        tr = list(self.trace)
        if tr:                                     # rough current speed from the last commands
            sim.st[0] = float(self.ctl.model().get("line_k") or 1.73) * 0.5 * (tr[-1][1] + tr[-1][2]) * 0.8
        pts = [(0.0, 0.0)]
        for _ in range(int(seconds / rl.DT)):
            x, y, _ = sim.step(self.L, self.R)
            pts.append((round(x, 3), round(y, 3)))
        return {"model": getattr(m, "name", "?"), "pts": pts}

    def state(self):
        return {"settings": dict(self.set), "models": self.model_names(), "L": round(self.L, 3), "R": round(self.R, 3),
                "active": self.active, "info": self.info, "href": self.href is not None,
                "guard_off_s": max(0, round(self.guard_off_until - time.monotonic())),
                "learned": bool(self.models)}


def tests_spin_u(w, md):
    """Command for in-place angular rate w (deg/s) from the surface's spin table."""
    tb = md.get("spin_table") or [[0.222, 0.0], [0.3, 39.6], [0.4, 100.6], [0.5, 204.6]]
    if w <= 0:
        return 0.0
    for (u1, w1), (u2, w2) in zip(tb, tb[1:]):
        if w <= w2:
            return u1 + (u2 - u1) * (w - w1) / ((w2 - w1) or 1e-6)
    return tb[-1][0]


# ============================================================================
#  Live LiDAR odometry + occupancy grid
# ============================================================================
class GridMap:
    def __init__(self, res=GRID):
        self.res = res
        self.lo = {}                 # (ix, iy) -> log-odds
        self.lock = threading.Lock()
        self.ver = 0

    def insert(self, pose, pts, max_r=6.0):
        x0, y0, th = pose
        c, s = math.cos(th), math.sin(th)
        r = self.res
        ix0, iy0 = int(math.floor(x0 / r)), int(math.floor(y0 / r))
        with self.lock:
            lo = self.lo
            for k, (px, py) in enumerate(pts):
                d = math.hypot(px, py)
                if d > max_r:
                    continue
                X, Y = x0 + c * px - s * py, y0 + s * px + c * py
                ix1, iy1 = int(math.floor(X / r)), int(math.floor(Y / r))
                # free cells along the ray (every 2nd point to save CPU)
                if k % 2 == 0:
                    n = max(abs(ix1 - ix0), abs(iy1 - iy0))
                    for j in range(1, n):
                        cx = ix0 + (ix1 - ix0) * j // n
                        cy = iy0 + (iy1 - iy0) * j // n
                        v = lo.get((cx, cy), 0.0) - 0.4
                        lo[(cx, cy)] = v if v > -2.0 else -2.0
                v = lo.get((ix1, iy1), 0.0) + 0.9
                lo[(ix1, iy1)] = v if v < 3.5 else 3.5
            self.ver += 1

    def occupied_points(self, cx, cy, radius=5.0):
        r = self.res
        out = []
        with self.lock:
            for (ix, iy), v in self.lo.items():
                if v > 0.8:
                    X, Y = (ix + 0.5) * r, (iy + 0.5) * r
                    if abs(X - cx) < radius and abs(Y - cy) < radius:
                        out.append((X, Y))
        return out

    def export(self):
        """Bounding box + one byte per cell: 0 unknown, 1 free, 2 occupied (base64)."""
        with self.lock:
            if not self.lo:
                return None
            xs = [k[0] for k in self.lo]
            ys = [k[1] for k in self.lo]
            x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
            w, h = x1 - x0 + 1, y1 - y0 + 1
            if w * h > 400 * 400:
                return None
            buf = bytearray(w * h)
            for (ix, iy), v in self.lo.items():
                buf[(iy - y0) * w + (ix - x0)] = 2 if v > 0.8 else (1 if v < -0.6 else 0)
        return {"x0": x0, "y0": y0, "w": w, "h": h, "res": self.res, "data": base64.b64encode(bytes(buf)).decode()}

    def area_free_m2(self):
        with self.lock:
            return sum(1 for v in self.lo.values() if v < -0.6) * self.res * self.res


FAST_W = math.radians(60.0)     # faster rotation: gyro only, no map updates
SLOW_W = math.radians(20.0)     # rotation has stopped: re-anchor to the map


class PoseGraph:
    """Graph SLAM (2D): keyframes of the LiDAR odometry are nodes, consecutive keyframes are joined by odometry
    edges, a revisited place gives a loop-closure edge (ICP between the new keyframe and an old one). Gauss-Newton
    on the whole graph removes the drift accumulated around the loop; the occupancy map is then rebuilt from the
    keyframes at their corrected poses (like Karto / slam_toolbox, much smaller)."""
    W_ODO = (1 / 0.015 ** 2, 1 / 0.015 ** 2, 1 / 0.012 ** 2)
    W_LOOP = (1 / 0.03 ** 2, 1 / 0.03 ** 2, 1 / 0.02 ** 2)

    def __init__(self):
        self.nodes = []          # {"p": [x, y, th], "pts": local points}
        self.edges = []          # (i, j, z(x, y, th) = pose j in frame i, weights)
        self.loops = 0
        self.last_opt = None
        self.ms = 0.0

    def add(self, pose, pts):
        sub = pts[::max(1, len(pts) // 300)]
        n = len(self.nodes)
        self.nodes.append({"p": list(pose), "pts": sub, "grid": None})
        if n > 0:
            self.edges.append((n - 1, n, rl._relative(self.nodes[n - 1]["p"], pose), self.W_ODO))
        return n

    def _grid(self, j):
        nd = self.nodes[j]
        if nd["grid"] is None:
            nd["grid"] = rl.Grid(nd["pts"])
        return nd["grid"]

    def find_loop(self, i, max_d=1.0, gap=12):
        """Loop closure for node i against old nodes nearby; True when an edge was added."""
        p = self.nodes[i]["p"]
        cands = sorted((math.hypot(nd["p"][0] - p[0], nd["p"][1] - p[1]), j) for j, nd in enumerate(self.nodes[:max(0, i - gap)]))
        added = False
        for d, j in [c for c in cands if c[0] < max_d][:2]:
            if any(e[0] == j and e[1] == i for e in self.edges):
                continue
            init = rl._relative(self.nodes[j]["p"], p)
            res = []
            for dth in (0.0, 0.12, -0.12):
                r = rl.icp(self._grid(j), self.nodes[i]["pts"], (init[2] + dth, init[0], init[1]), iters=16, npts=240)
                if r and r["inliers"] > 0.65 and r["rms"] < 0.035:
                    res.append(r)
            if len(res) < 2:
                continue
            res.sort(key=lambda r: r["rms"])
            a, b = res[0], res[1]
            if math.hypot(a["tx"] - b["tx"], a["ty"] - b["ty"]) > 0.03 or abs(rl.wrap(a["th"] - b["th"])) > math.radians(1.5):
                continue                                     # starts disagree: ambiguous place, no edge
            if math.hypot(a["tx"] - init[0], a["ty"] - init[1]) > 0.5 or abs(rl.wrap(a["th"] - init[2])) > math.radians(20):
                continue
            self.edges.append((j, i, (a["tx"], a["ty"], a["th"]), self.W_LOOP))
            self.loops += 1
            added = True
        return added

    def optimize(self, iters=8):
        """Gauss-Newton; node 0 fixed. Returns the correction of the last node (old pose, new pose) or None."""
        try:
            import numpy as np
        except ImportError:
            return None
        t_a = time.perf_counter()
        N = len(self.nodes)
        x = np.array([nd["p"] for nd in self.nodes], dtype=float)
        old_last = tuple(x[-1])
        for _ in range(iters):
            H = np.zeros((3 * N, 3 * N))
            b = np.zeros(3 * N)
            for i, j, z, w in self.edges:
                xi, xj = x[i], x[j]
                c, s_ = math.cos(xi[2]), math.sin(xi[2])
                dx, dy = xj[0] - xi[0], xj[1] - xi[1]
                e = np.array([c * dx + s_ * dy - z[0], -s_ * dx + c * dy - z[1], rl.wrap(xj[2] - xi[2] - z[2])])
                A = np.array([[-c, -s_, -s_ * dx + c * dy], [s_, -c, -c * dx - s_ * dy], [0.0, 0.0, -1.0]])
                B = np.array([[c, s_, 0.0], [-s_, c, 0.0], [0.0, 0.0, 1.0]])
                W = np.diag(w)
                ii, jj = slice(3 * i, 3 * i + 3), slice(3 * j, 3 * j + 3)
                H[ii, ii] += A.T @ W @ A
                H[ii, jj] += A.T @ W @ B
                H[jj, ii] += B.T @ W @ A
                H[jj, jj] += B.T @ W @ B
                b[ii] += A.T @ W @ e
                b[jj] += B.T @ W @ e
            H[0:3, 0:3] += np.eye(3) * 1e9
            dx_ = np.linalg.solve(H, -b)
            x += dx_.reshape(-1, 3)
            if float(np.abs(dx_).max()) < 1e-4:
                break
        for k, nd in enumerate(self.nodes):
            nd["p"] = [float(x[k, 0]), float(x[k, 1]), float(x[k, 2])]
        self.ms = (time.perf_counter() - t_a) * 1000
        self.last_opt = time.time()
        return old_last, tuple(self.nodes[-1]["p"])

    def rebuild(self):
        gm = GridMap()
        for nd in self.nodes:
            gm.insert(tuple(nd["p"]), nd["pts"])
        return gm


class LiveOdom:
    """Pose of the rover in the map frame from LiDAR scans (+ gyro), in a background thread."""

    def __init__(self, ctl):
        self.ctl = ctl
        self.running = False
        self.th = None
        self.lock = threading.Lock()
        self.reset()

    def seed(self, pose):
        """Put the odometry on a known pose (x, y m; th rad): the next scan becomes the keyframe there."""
        with self.lock:
            self.pose = tuple(pose)
            self.kf = None
            self.v_body = (0.0, 0.0)
            self.snap = (self.pose, self.last_t1, self.rot_pending)

    def reset(self):
        self.pose = (0.0, 0.0, 0.0)
        self.kf = None
        self.kf_pose = (0.0, 0.0, 0.0)
        self.kf_head = None
        self.last_t1 = None
        self.last_head = None
        self.v_body = (0.0, 0.0)
        self.map = GridMap()
        self.trail = deque(maxlen=3000)
        self.stats = {"scans": 0, "icp": 0, "gyro": 0, "map_fix": 0, "ms": 0.0, "since": time.time(), "spin": 0,
                      "reanchor": 0, "reanchor_fail": 0}
        self.last_insert = None
        self.last_mapfix = 0.0
        self.graph = PoseGraph()
        self.rot_pending = False      # a fast rotation happened: re-anchor to the map before trusting scans again
        self.rebuilding = False
        # v2.10.2: (pose, t_scan, rot_pending) of the last processed scan, swapped in one assignment. Readers take it
        # without the lock — the lock is held for the whole scan matching (up to ~1 s on the Pi with a map fix), and
        # waiting for it froze the control loop of «gyro + LiDAR» while the motors kept the last command
        self.snap = (self.pose, None, False)

    def start(self, reset=False):
        if reset:
            self.reset()
        if self.running:
            return
        self.running = True
        self.th = threading.Thread(target=self._loop, daemon=True)
        self.th.start()

    def stop(self):
        self.running = False

    def _heading(self):
        m = self.ctl.mcu
        return math.radians(m.heading) if m else None

    def _loop(self):
        while self.running:
            try:
                if self.ctl.test_running:          # v2.10: training runs as a low-priority process, the map goes on
                    time.sleep(0.5)
                    continue
                lid = self.ctl.lidar
                sc = lid.last_scan if lid else None
                if not sc or sc["t1"] == self.last_t1 or core.now() - sc["t1"] > 0.5:
                    time.sleep(0.03)
                    continue
                t_a = time.perf_counter()
                with self.lock:
                    self._process(sc)
                    self.snap = (self.pose, self.last_t1, self.rot_pending)
                ms = (time.perf_counter() - t_a) * 1000
                self.stats["ms"] = 0.9 * self.stats["ms"] + 0.1 * ms if self.stats["scans"] else ms
                self.stats["ms_max"] = max(self.stats.get("ms_max", 0.0), ms)
            except Exception as e:
                self.ctl.error("odom", e)
                time.sleep(0.5)

    def _deskew(self, sc, w_rad, v_body):
        a, d = sc["a"], sc["d"]
        n = len(a)
        T = sc["t1"] - sc["t0"]
        out = []
        for i in range(n):
            if d[i] <= 0:
                continue
            r = d[i] / 1000.0
            if r < 0.16 or r > 10.0:
                continue
            ang = -math.radians(a[i])
            px, py = r * math.cos(ang), r * math.sin(ang)
            dt = T * (1.0 - i / max(1, n - 1))
            phi = -w_rad * dt
            c, s = math.cos(phi), math.sin(phi)
            out.append((c * px - s * py - v_body[0] * dt, s * px + c * py - v_body[1] * dt))
        return out

    def _process(self, sc):
        st = self.stats
        st["scans"] += 1
        head = self._heading()
        m = self.ctl.mcu
        g = list(m.gz_hist)[-3:] if m else []
        w = math.radians(sum(v for _, v in g) / len(g) - m.gz_bias) if g else 0.0
        pts = self._deskew(sc, w, self.v_body)
        t1 = sc["t1"]
        # rotation rate during this scan (raw gyro): fast spins distort the scan more than the deskew can fix
        wmax = 0.0
        if m:
            bias = m.gz_bias or 0.0
            gs = [abs(v - bias) for t, v in list(m.gz_hist)[-40:] if sc["t0"] - 0.05 <= t <= t1 + 0.02]
            wmax = math.radians(max(gs)) if gs else abs(w)
        if self.kf is not None and wmax > FAST_W:
            self._spin_step(st, head, t1)
            return
        if self.kf is not None and self.rot_pending:
            if wmax < SLOW_W:
                self._reanchor(st, pts, head, t1)
            else:
                self._spin_step(st, head, t1)
            return
        if self.kf is None:
            self.kf = rl.Grid(pts)
            self.kf_pose = self.pose
            self.kf_head = head
            self.last_t1, self.last_head = t1, head
            self.map.insert(self.pose, pts)
            self.last_insert = self.pose
            self.trail.append((round(self.pose[0], 3), round(self.pose[1], 3)))
            return
        dt = max(1e-3, t1 - self.last_t1)
        rel_pred = rl._relative(self.kf_pose, self.pose)
        dth_g = (head - self.kf_head) if (head is not None and self.kf_head is not None) else rel_pred[2]
        c0, s0 = math.cos(rel_pred[2]), math.sin(rel_pred[2])
        pred = (rel_pred[0] + (c0 * self.v_body[0] - s0 * self.v_body[1]) * dt,
                rel_pred[1] + (s0 * self.v_body[0] + c0 * self.v_body[1]) * dt, dth_g)
        res = rl.icp(self.kf, pts, (pred[2], pred[0], pred[1]), iters=14, npts=260)
        gate = math.radians(1.5) + 0.04 * abs(dth_g - rel_pred[2]) + 0.02 * abs(dth_g)
        ok = res is not None and res["inliers"] > 0.5 and res["rms"] < 0.045 and abs(rl.wrap(res["th"] - dth_g)) < gate
        rel = (res["tx"], res["ty"], res["th"]) if ok else pred
        st["icp" if ok else "gyro"] += 1
        new_pose = rl.compose(self.kf_pose, rel)
        d = rl._relative(self.pose, new_pose)
        self.v_body = (0.6 * self.v_body[0] + 0.4 * d[0] / dt, 0.6 * self.v_body[1] + 0.4 * d[1] / dt)
        self.pose = new_pose
        self.last_t1, self.last_head = t1, head
        moved_kf = ok and (math.hypot(rel[0], rel[1]) > 0.12 or abs(rel[2]) > math.radians(12))
        if moved_kf or (not ok and st["gyro"] % 5 == 0):
            # correct drift against the map built so far (scan-to-map), at most twice a second
            if time.time() - self.last_mapfix > 0.5 and len(self.map.lo) > 200:
                self.last_mapfix = time.time()
                mp = self.map.occupied_points(self.pose[0], self.pose[1], 5.0)
                if len(mp) > 80:
                    mg = rl.Grid(mp, cell=0.15)
                    r2 = rl.icp(mg, pts, (self.pose[2], self.pose[0], self.pose[1]), iters=12, npts=200)
                    if r2 and r2["inliers"] > 0.6 and r2["rms"] < 0.04 and \
                            math.hypot(r2["tx"] - self.pose[0], r2["ty"] - self.pose[1]) < 0.15 and \
                            abs(rl.wrap(r2["th"] - self.pose[2])) < math.radians(6):
                        self.pose = (r2["tx"], r2["ty"], r2["th"])
                        st["map_fix"] += 1
            self.kf = rl.Grid(pts)
            self.kf_pose = self.pose
            self.kf_head = head
            if ok and wmax < SLOW_W:
                self._graph_node(pts)
        lp = self.last_insert
        if ok and wmax < SLOW_W and (lp is None or math.hypot(self.pose[0] - lp[0], self.pose[1] - lp[1]) > 0.08 or
                                     abs(rl.wrap(self.pose[2] - lp[2])) > math.radians(8)):
            self.map.insert(self.pose, pts)
            self.last_insert = self.pose
        tr = self.trail
        if not tr or math.hypot(self.pose[0] - tr[-1][0], self.pose[1] - tr[-1][1]) > 0.02:
            tr.append((round(self.pose[0], 3), round(self.pose[1], 3)))

    def _spin_step(self, st, head, t1):
        """Fast rotation: heading from the gyro only, the position is held (in-place turn), nothing goes to the map."""
        st["spin"] += 1
        dt = max(1e-3, t1 - self.last_t1)
        self.v_body = (0.5 * self.v_body[0], 0.5 * self.v_body[1])
        if head is not None and self.last_head is not None:
            dth = rl.wrap(head - self.last_head)
            c, s_ = math.cos(self.pose[2]), math.sin(self.pose[2])
            self.pose = (self.pose[0] + (c * self.v_body[0] - s_ * self.v_body[1]) * dt,
                         self.pose[1] + (s_ * self.v_body[0] + c * self.v_body[1]) * dt, self.pose[2] + dth)
        self.last_t1, self.last_head = t1, head
        self.rot_pending = True

    def _reanchor(self, st, pts, head, t1):
        """After a fast rotation: find the scan in the map (several start headings, the gyro may be a few degrees
        off), then continue from there. Falls back to the keyframe from before the rotation."""
        self.last_t1, self.last_head = t1, head
        cands = []
        mp = self.map.occupied_points(self.pose[0], self.pose[1], 5.0) if len(self.map.lo) > 200 else []
        if len(mp) > 80:
            ref, base = rl.Grid(mp, cell=0.15), self.pose
        else:
            ref, base = self.kf, rl._relative(self.kf_pose, self.pose)
        for dth in (0.0, 0.07, -0.07, 0.14, -0.14):
            r = rl.icp(ref, pts, (base[2] + dth, base[0], base[1]), iters=16, npts=240)
            if r and r["inliers"] > 0.55 and r["rms"] < 0.045 and math.hypot(r["tx"] - base[0], r["ty"] - base[1]) < 0.25 \
                    and abs(rl.wrap(r["th"] - base[2])) < math.radians(15):
                cands.append(r)
        if not cands:
            st["reanchor_fail"] += 1
            if st["reanchor_fail"] % 4 == 0:            # give up after a few scans: continue from the gyro estimate
                self.rot_pending = False
                self.kf, self.kf_pose, self.kf_head = rl.Grid(pts), self.pose, head
            return
        r = min(cands, key=lambda r: r["rms"])
        self.pose = (r["tx"], r["ty"], r["th"]) if ref is not self.kf else rl.compose(self.kf_pose, (r["tx"], r["ty"], r["th"]))
        self.kf, self.kf_pose, self.kf_head = rl.Grid(pts), self.pose, head
        self.v_body = (0.0, 0.0)
        self.rot_pending = False
        st["reanchor"] += 1
        self.map.insert(self.pose, pts)
        self.last_insert = self.pose
        self._graph_node(pts)

    def _graph_node(self, pts):
        g = self.graph
        i = g.add(self.pose, pts)
        if i > 15 and i % 3 == 0 and g.find_loop(i, gap=15):
            res = g.optimize()
            if res:
                old, new = res
                self.pose = rl.compose(new, rl._relative(old, self.pose))
                self.kf_pose = rl.compose(new, rl._relative(old, self.kf_pose))
                self.last_insert = None
                if not self.rebuilding:
                    self.rebuilding = True
                    threading.Thread(target=self._rebuild, daemon=True).start()

    def _rebuild(self):
        try:
            gm = self.graph.rebuild()
            with self.lock:
                gm.ver = self.map.ver + 1
                self.map = gm
        except Exception as e:
            self.ctl.error("slam", e)
        finally:
            self.rebuilding = False

    def state(self, with_map=False):
        st = self.stats
        out = {"running": self.running, "pose": [round(self.pose[0], 3), round(self.pose[1], 3),
                                                 round(math.degrees(self.pose[2]), 1)],
               "scans": st["scans"], "icp_share": round(st["icp"] / max(1, st["icp"] + st["gyro"]), 2),
               "map_fix": st["map_fix"], "ms": round(st["ms"], 1), "map_ver": self.map.ver,
               "nodes": len(self.graph.nodes), "loops": self.graph.loops, "spin": st["spin"], "reanchor": st["reanchor"],
               "area_m2": round(self.map.area_free_m2(), 2)}
        if with_map:
            out["map"] = self.map.export()
            out["trail"] = list(self.trail)[-600:]
        return out

    def save(self, outdir):
        """PGM + YAML (ROS map_server), SVG preview, trail CSV."""
        import json as _json
        e = self.map.export()
        if not e:
            return None
        w, h = e["w"], e["h"]
        data = base64.b64decode(e["data"])
        pgm = bytearray(b"P5\n%d %d\n255\n" % (w, h))
        for row in range(h - 1, -1, -1):              # PGM top row = max y
            for col in range(w):
                v = data[row * w + col]
                pgm.append(0 if v == 2 else 254 if v == 1 else 205)
        (outdir / "map.pgm").write_bytes(bytes(pgm))
        (outdir / "map.yaml").write_text(
            "image: map.pgm\nresolution: %.3f\norigin: [%.3f, %.3f, 0.0]\nnegate: 0\noccupied_thresh: 0.65\n"
            "free_thresh: 0.196\n" % (e["res"], e["x0"] * e["res"], e["y0"] * e["res"]), encoding="utf-8")
        sc = 4
        svg = ['<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d">' % (w * sc, h * sc),
               '<rect width="100%" height="100%" fill="#cdcdcd"/>']
        for row in range(h):
            for col in range(w):
                v = data[row * w + col]
                if v:
                    svg.append('<rect x="%d" y="%d" width="%d" height="%d" fill="%s"/>' % (
                        col * sc, (h - 1 - row) * sc, sc, sc, "#111" if v == 2 else "#fff"))
        tr = list(self.trail)
        if tr:
            svg.append('<polyline fill="none" stroke="#2563eb" stroke-width="2" points="%s"/>' % " ".join(
                "%.1f,%.1f" % ((x / e["res"] - e["x0"]) * sc, (h - (y / e["res"] - e["y0"])) * sc) for x, y in tr))
        svg.append("</svg>")
        (outdir / "map.svg").write_text("\n".join(svg), encoding="utf-8")
        with open(outdir / "trail.csv", "w", encoding="utf-8") as f:
            f.write("x,y\n")
            for x, y in tr:
                f.write("%.3f,%.3f\n" % (x, y))
        with open(outdir / "keyframes.csv", "w", encoding="utf-8") as f:
            f.write("node,x,y,th_deg\n")
            for k, nd in enumerate(self.graph.nodes):
                f.write("%d,%.4f,%.4f,%.2f\n" % (k, nd["p"][0], nd["p"][1], math.degrees(nd["p"][2])))
        with open(outdir / "loops.csv", "w", encoding="utf-8") as f:
            f.write("from,to,dx,dy,dth_deg,kind\n")
            for i, j, z, w in self.graph.edges:
                f.write("%d,%d,%.4f,%.4f,%.2f,%s\n" % (i, j, z[0], z[1], math.degrees(z[2]), "loop" if j - i > 1 else "odom"))
        (outdir / "map_meta.json").write_text(_json.dumps(self.state(), ensure_ascii=False, indent=1), encoding="utf-8")
        return e


# ============================================================================
#  Autonomous exploration inside a radius (frontier based), driving through the safe DriveController
# ============================================================================
def kd_at(md, u):
    """k_Δ (rad/s per unit of side difference) at forward command u: from the table (arcs test / free driving) when
    there is one — it grows ~2x from u 0.1 to 0.3 (analysis 25.11, 01.12) — else the single value."""
    tbl = md.get("k_delta_table")
    if tbl:
        tbl = sorted(tbl)
        a = abs(u)
        if a <= tbl[0][0]:
            return float(tbl[0][1])
        for (u1, k1), (u2, k2) in zip(tbl, tbl[1:]):
            if a <= u2:
                return float(k1 + (k2 - k1) * (a - u1) / max(1e-9, u2 - u1))
        return float(tbl[-1][1])
    return float(md.get("k_delta") or 10.0)


ROBOT_R = 0.16          # half width of the rover + a little: the planner keeps the body this far from obstacles
AUTO_CFG = ("assist", "max_u", "w_max", "slowdown", "ramp_s")


class AutoBase:
    """Common parts of the autonomous modes (exploration, driving to points on the map): every motion is a
    'virtual joystick' for DriveController (obstacle corridor, braking distance, tilt and E-stop stay active).
    The person can take over at any moment: a joystick command pauses the automation while they drive."""
    title = ""

    def __init__(self, ctl):
        self.ctl = ctl
        self.running = False
        self.state = {"phase": "idle", "msg": ""}
        self.path = []
        self.t_end = None
        self.saved = {}

    # ---- life cycle ----------------------------------------------------------------------
    def _can_start(self):
        c = self.ctl
        if self.running:
            return "уже працює"
        if c.test_running or c.learn.get("running"):
            return "зачекайте завершення тесту або навчання"
        for other in (getattr(c, "explorer", None), getattr(c, "nav", None)):
            if other is not None and other is not self and other.running:
                return "уже працює інший автоматичний режим — спершу зупиніть його"
        if not c.mcu or c.mcu.estop:
            return "ESP32 не готовий або активна аварійна зупинка"
        if not (c.lidar and c.lidar.scan_hz()):
            return "потрібен LiDAR"
        if c.drive.guard_off():
            return "увімкніть захист від перешкод (вимкнено вручну)"
        return None

    def _take_drive(self):
        c = self.ctl
        self.saved = dict(c.drive.set)
        c.drive.configure({"assist": "gyro", "max_u": min(self.saved.get("max_u", 0.2), 0.2), "w_max": 45.0,
                           "slowdown": True, "ramp_s": 0.4})

    def _release_drive(self):
        c = self.ctl
        c.drive.stop()
        c.drive.configure({k: self.saved.get(k) for k in AUTO_CFG if self.saved.get(k) is not None})
        self.path = []

    def stop(self, why="зупинено"):
        if self.running:
            self.running = False
            self.state["phase"] = "stopped"
            self.state["msg"] = why
        self.ctl.drive.stop()

    def _alive(self):
        c = self.ctl
        if not self.running:
            return False
        if c.mcu is None or c.mcu.estop or c.test_running:
            self.stop("аварійна зупинка або тест")
            return False
        if c.drive.guard_off():
            self.stop("захист від перешкод вимкнено вручну")
            return False
        if not c.link_ok():
            self.stop("втрачено зв'язок зі сторінкою")
            return False
        if self.t_end and time.monotonic() > self.t_end:
            self.stop("вичерпано час")
            return False
        return True

    # ---- the person takes over --------------------------------------------------------------
    def _manual(self):
        return time.monotonic() - self.ctl.drive.manual_t < 1.5

    def _wait_manual(self):
        """Yield while the person drives; afterwards the automation re-plans from the new place."""
        if not self._manual():
            return False
        prev = self.state.get("phase")
        self.state["phase"] = "ручне керування — автоматика чекає"
        self.path = []
        while self.running and self._manual():
            if not self._alive():
                return True
            time.sleep(0.1)
        time.sleep(0.6)
        self.state["phase"] = prev
        self.state["manual"] = self.state.get("manual", 0) + 1
        return True

    # ---- geometry ---------------------------------------------------------------------------------
    def _fwd(self):
        return math.radians(float(self.ctl.model().get("lidar_forward_deg") or 0.0))

    def _pose(self):
        """(x, y) of the LiDAR in the map frame, heading of the rover's motion axis (rad)."""
        x, y, th = self.ctl.odom.pose
        return x, y, th + self._fwd()

    def _scan_world(self, max_r=2.5):
        lid = self.ctl.lidar
        sc = lid.last_scan if lid else None
        if not sc or core.now() - sc["t1"] > 0.6:
            return []
        g = self.ctl.jog_guard
        mask = g.mask if g else set()
        x, y, th = self.ctl.odom.pose
        c, s = math.cos(th), math.sin(th)
        pts = []
        for a, d in zip(sc["a"], sc["d"]):
            if d <= 0:
                continue
            r = d / 1000.0
            if r < 0.16 or r > max_r or int(a) % 360 in mask:
                continue
            ang = -math.radians(a)
            px, py = r * math.cos(ang), r * math.sin(ang)
            pts.append((x + c * px - s * py, y + s * px + c * py))
        return pts

    def _grid(self, wider=0.0):
        mp = self.ctl.odom.map
        with mp.lock:
            lo = dict(mp.lo)
        G = nv.Grid.from_logodds(lo, mp.res, robot_r=ROBOT_R + wider, soft_r=0.45 + wider)
        G.add_obstacles(self._scan_world())
        return G

    def _route_hit(self, wps, here, ahead=1.2):
        """A live LiDAR point now lies on the remaining route (closer than the body half width)."""
        pts = self._scan_world(ahead + 0.4)
        if not pts or not wps:
            return False
        segs, left, a = [], ahead, here
        for b in wps:
            L = math.hypot(b[0] - a[0], b[1] - a[1])
            segs.append((a, b, L))
            left -= L
            a = b
            if left <= 0:
                break
        lim = 0.6 * ROBOT_R                    # the planner keeps ≥ ROBOT_R: a point this close is a NEW obstacle
        hits = 0
        for (px, py) in pts:
            if math.hypot(px - here[0], py - here[1]) < 0.35:
                continue                         # next to the rover: the corridor guard handles it
            for (a, b, L) in segs:
                if L < 1e-6:
                    continue
                t = max(0.0, min(1.0, ((px - a[0]) * (b[0] - a[0]) + (py - a[1]) * (b[1] - a[1])) / (L * L)))
                qx, qy = a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])
                if math.hypot(px - qx, py - qy) < lim and math.hypot(qx - here[0], qy - here[1]) > 0.30:
                    hits += 1
                    break
            if hits >= 2:
                return True
        return False

    # ---- motion primitives ---------------------------------------------------------------------
    def _turn_to(self, bearing, tol=10.0):
        t0 = time.monotonic()
        while time.monotonic() - t0 < 8.0:
            if not self._alive():
                return False
            if self._manual():
                self.ctl.drive.stop()
                return "manual"
            e = math.degrees(rl.wrap(bearing - self._pose()[2]))
            if abs(e) <= tol:
                break
            self.ctl.drive.command(0, clamp(e / 45.0, -1, 1) if abs(e) > 25 else math.copysign(0.45, e))
            time.sleep(0.08)
        self.ctl.drive.stop()
        time.sleep(0.35)
        return True

    def _hold(self, f, t, sec, until=None):
        t0 = time.monotonic()
        while time.monotonic() - t0 < sec:
            if not self._alive():
                return False
            if self._manual():
                break
            if until and until():
                break
            self.ctl.drive.command(f, t)
            time.sleep(0.08)
        self.ctl.drive.stop()
        return True

    def _backoff(self, dist=0.15):
        """Reverse a little if the way behind is free (after a stop in front of an obstacle)."""
        back = self.ctl.drive.corridor(-1)
        if back is None or back < 0.35:
            return False
        x0, y0, _ = self._pose()
        self.state["phase"] = "від'їзд від перешкоди"
        t0 = time.monotonic()
        while time.monotonic() - t0 < 2.5:
            if not self._alive() or self._manual():
                break
            x, y, _ = self._pose()
            if math.hypot(x - x0, y - y0) >= dist or "перешкода" in (self.ctl.drive.info or ""):
                break
            self.ctl.drive.command(-0.6, 0)
            time.sleep(0.08)
        self.ctl.drive.stop()
        time.sleep(0.4)
        self.state["backoffs"] = self.state.get("backoffs", 0) + 1
        return True

    def _follow(self, wps, final_tol=0.12, phase=None):
        """Drive through the waypoints. -> 'ok' | 'blocked' | 'replan' | 'manual' | 'stop' | 'timeout'."""
        wps = list(wps)
        self.path = list(wps)
        last_chk = 0.0
        for i, (gx, gy) in enumerate(wps):
            x, y, _ = self._pose()
            limit = 8.0 + math.hypot(gx - x, gy - y) / 0.05
            t_wp = time.monotonic()
            tol = final_tol if i == len(wps) - 1 else 0.15
            while True:
                if not self._alive():
                    return "stop"
                if self._manual():
                    self.ctl.drive.stop()
                    return "manual"
                x, y, th = self._pose()
                d = math.hypot(gx - x, gy - y)
                if d < tol:
                    break
                tn = time.monotonic()
                if tn - t_wp > limit:
                    self.ctl.drive.stop()
                    return "timeout"
                if tn - last_chk > 0.4:
                    last_chk = tn
                    if self._route_hit(wps[i:], (x, y)):
                        self.ctl.drive.stop()
                        time.sleep(0.3)
                        return "replan"
                b = math.atan2(gy - y, gx - x)
                e = math.degrees(rl.wrap(b - th))
                if abs(e) > 28:
                    r = self._turn_to(b)
                    if r == "manual":
                        return "manual"
                    if not r:
                        return "stop"
                    if phase:
                        self.state["phase"] = phase
                    continue
                front = self.ctl.drive.corridor(1)
                f = clamp(0.35 + 1.2 * d, 0.35, 1.0)
                if front is not None and front < 0.7:
                    f = 0.35                         # close to something ahead: slow (shorter braking distance)
                self.ctl.drive.command(f, clamp(e / 30.0, -0.6, 0.6))
                time.sleep(0.08)
                if "перешкода" in (self.ctl.drive.info or ""):
                    self.ctl.drive.stop()
                    time.sleep(0.4)
                    return "blocked"
            self.path = wps[i + 1:]
        self.ctl.drive.stop()
        time.sleep(0.3)
        return "ok"

    def _go(self, goal, unknown_cost=1.5, tries=4, label="рух до цілі", final_tol=0.12):
        """Plan + drive to one goal with re-planning: new obstacles on the route, stops in front of obstacles
        (back off, plan again), the person driving in between. -> 'ok' | 'fail' | 'stop'."""
        fails = 0
        blocks = 0
        while self._alive():
            self.state["phase"] = "планування"
            G = self._grid(wider=min(0.08, 0.04 * blocks))     # after a stop in front of an obstacle: wider berth
            x, y, _ = self._pose()
            if math.hypot(goal[0] - x, goal[1] - y) < final_tol:
                return "ok"
            path = G.plan((x, y), goal, unknown_cost=unknown_cost)
            if not path:
                fails += 1
                self.state["msg"] = "шлях не знайдено (спроба %d)" % fails
                if fails >= tries:
                    return "fail"
                self._backoff()
                time.sleep(0.8)
                continue
            wps = G.simplify(path, unknown_ok=unknown_cost is not None)
            self.state["phase"] = label
            r = self._follow(wps, final_tol, label)
            if r == "ok":
                return "ok"
            if r == "stop":
                return "stop"
            if r == "manual":
                self._wait_manual()
                continue
            if r == "replan":
                self.state["replans"] = self.state.get("replans", 0) + 1
                fails += 0.34                      # new obstacles: plan again, but not forever
            else:
                fails += 1
                blocks += r == "blocked"
                self.state["msg"] = "перешкода на шляху — від'їжджаю і планую інакше" if r == "blocked" else \
                    "ціль не досягнуто вчасно — планую інакше"
                self._backoff()
            if fails >= tries:
                return "fail"
        return "stop"

    def status(self):
        st = dict(self.state)
        st["running"] = self.running
        st["path"] = [[round(p[0], 2), round(p[1], 2)] for p in self.path[:40]]
        if st.get("started"):
            st["elapsed_s"] = round(time.time() - st["started"])
        return st


class Explorer(AutoBase):
    """Goes to the nearest reachable frontier (known free place next to unknown space) inside a circle of radius R
    around the start, looks around, repeats; then visits places not yet driven near; returns to the start."""
    title = "Автокартографування"

    def __init__(self, ctl):
        super().__init__(ctl)
        self.state = {"phase": "idle", "msg": "", "goals": 0, "failed": 0, "started": None, "radius": None}
        self.black = set()
        self.goal = None

    def start(self, radius=1.5, minutes=8.0):
        err = self._can_start()
        if err:
            return False, err
        c = self.ctl
        self.radius = clamp(float(radius), 0.5, 5.0)
        self.t_end = time.monotonic() + 60.0 * clamp(float(minutes), 1.0, 30.0)
        self._take_drive()
        c.odom.start(reset=True)
        self.black = set()
        self.goal = None
        self._rp_goal, self._rp_n = None, 0
        self.state = {"phase": "start", "msg": "", "goals": 0, "failed": 0, "started": time.time(),
                      "radius": self.radius, "manual": 0, "replans": 0, "backoffs": 0}
        self.running = True
        threading.Thread(target=self._run, daemon=True).start()
        c.log_line("Автокартографування: радіус %.1f м, до %.0f хв" % (self.radius, minutes))
        return True, ""

    def _look_around(self):
        self.state["phase"] = "огляд"
        m = self.ctl.mcu
        h0 = m.heading
        ok = self._hold(0, 1, 12.0, until=lambda: abs(m.heading - h0) >= 350)
        time.sleep(0.6)
        return ok

    def _candidates(self, G):
        x, y, _ = self._pose()
        C = G.c
        R = self.radius
        unknown = lambda k: not G.known(k)
        front = []
        for k in (G.free or ()):
            X, Y = nv.center(k, C)
            if X * X + Y * Y > R * R or k in self.black or not G.passable(k):
                continue
            if any(unknown((k[0] + dx, k[1] + dy)) for dx, dy in ((2, 0), (-2, 0), (0, 2), (0, -2))):
                if math.hypot(X - x, Y - y) > 0.30:
                    front.append(k)
        mode = "межі"
        cand = front
        if not cand:
            trail = list(self.ctl.odom.trail)[::10] + [(x, y)]
            far = []
            for k in (G.free or ()):
                if (k[0] % 2) or (k[1] % 2) or k in self.black or not G.passable(k):
                    continue
                X, Y = nv.center(k, C)
                if X * X + Y * Y > R * R:
                    continue
                if min((X - a) ** 2 + (Y - b) ** 2 for a, b in trail) > 0.75 ** 2:
                    far.append(k)
            cand = far
            mode = "покриття"
        cand.sort(key=lambda k: math.hypot(nv.center(k, C)[0] - x, nv.center(k, C)[1] - y))
        return cand, len(front), mode

    def _blacklist(self, k, r=0.35):
        n = int(math.ceil(r / nv.CELL))
        self.black |= {(k[0] + dx, k[1] + dy) for dx in range(-n, n + 1) for dy in range(-n, n + 1)
                       if dx * dx + dy * dy <= n * n}

    def _run(self):
        c = self.ctl
        try:
            time.sleep(1.5)
            self._look_around()
            stuck = 0
            while self._alive():
                if self._wait_manual() and self.goal is not None:
                    self._blacklist(self.goal)            # the person intervened: leave that place
                    self.goal = None
                self.state["phase"] = "планування"
                G = self._grid()
                cand, nfront, mode = self._candidates(G)
                self.state["frontiers"] = nfront
                self.state["mode"] = mode
                if not cand:
                    self.state["msg"] = "досліджено все в межах радіуса"
                    break
                x, y, _ = self._pose()
                path = None
                for k in cand[:8]:                         # nearest few: the first one with a path wins
                    path = G.plan((x, y), nv.center(k, G.c))
                    if path:
                        self.goal = k
                        break
                    self._blacklist(k, 0.15)
                if not path:
                    stuck += 1
                    self.state["msg"] = "до найближчих меж немає проїзду"
                    if stuck >= 3:
                        self._backoff()
                        self._hold(0, 1, 2.0)
                        stuck = 0
                    continue
                stuck = 0
                wps = G.simplify(path)
                self.state["phase"] = "рух до межі" if mode == "межі" else "рух до неоглянутого місця"
                r = self._follow(wps, 0.15, self.state["phase"])
                if r == "ok":
                    self.state["goals"] += 1
                    self._blacklist(self.goal, 0.25)
                    self._look_around()
                elif r == "stop":
                    break
                elif r == "manual":
                    continue
                elif r == "replan":
                    self.state["replans"] += 1
                    same = getattr(self, "_rp_goal", None) == self.goal
                    self._rp_goal, self._rp_n = self.goal, (self._rp_n + 1 if same else 1)
                    if self._rp_n >= 3:                    # keeps appearing blocked: choose another place
                        self._blacklist(self.goal)
                        self._rp_n = 0
                else:
                    self.state["failed"] += 1
                    self._blacklist(self.goal)
                    self._backoff()
            # return to the start point (planned around obstacles; the person may take over)
            if self.running:
                self.t_end = time.monotonic() + 120.0
                r = self._go((0.0, 0.0), unknown_cost=None, tries=4, label="повернення в центр", final_tol=0.15)
                if r == "fail":
                    r = self._go((0.0, 0.0), unknown_cost=2.0, tries=2, label="повернення в центр", final_tol=0.15)
                if r == "fail":
                    self.state["msg"] = (self.state.get("msg") or "") + "; не вдалося повернутися в центр"
        except Exception as e:
            c.error("explore", e)
            self.state["msg"] = "помилка: %r" % e
        finally:
            self._release_drive()
            if self.running:
                self.running = False
                self.state["phase"] = "готово"
            c.log_line("Автокартографування: %s; цілей %d, невдалих %d, ручних втручань %d, вільна площа %.1f м²" % (
                self.state.get("msg") or self.state["phase"], self.state["goals"], self.state["failed"],
                self.state.get("manual", 0), c.odom.map.area_free_m2()))


class Navigator(AutoBase):
    """Drive to points the person marked on the map (one point or a route of several), around obstacles.
    The route is planned on the map (+ the live scan); when a new obstacle appears on it, or the corridor guard
    stops the rover, it backs off and plans again. Unknown parts of the map are allowed, but cost more."""
    title = "Поїздка за точками"

    def __init__(self, ctl):
        super().__init__(ctl)
        self.goals = []
        self.state = {"phase": "idle", "msg": ""}

    def start(self, points, loop=False):
        err = self._can_start()
        if err:
            return False, err
        try:
            goals = [(float(p[0]), float(p[1])) for p in (points or [])][:30]
        except (TypeError, ValueError, IndexError):
            return False, "неправильні точки"
        if not goals:
            return False, "позначте на карті хоча б одну точку"
        c = self.ctl
        if not c.odom.running:
            c.odom.start(reset=False)
        if c.odom.stats.get("scans", 0) < 3 and not c.odom.map.lo:
            return False, "карти ще немає — увімкніть картографування і дайте лідару кілька секунд"
        self.goals = goals
        self.t_end = time.monotonic() + 60.0 * (3.0 + 1.5 * len(goals))
        self._take_drive()
        self.state = {"phase": "start", "msg": "", "goal_i": 0, "n": len(goals), "reached": 0, "skipped": 0,
                      "started": time.time(), "manual": 0, "replans": 0, "backoffs": 0}
        self.running = True
        threading.Thread(target=self._run, daemon=True).start()
        c.log_line("Поїздка за точками: %d точ." % len(goals))
        return True, ""

    def _run(self):
        c = self.ctl
        try:
            time.sleep(0.6)
            for i, g in enumerate(self.goals):
                if not self._alive():
                    break
                self.state["goal_i"] = i
                r = self._go(g, unknown_cost=1.5, tries=4, label="рух до точки %d з %d" % (i + 1, len(self.goals)))
                if r == "ok":
                    self.state["reached"] += 1
                elif r == "fail":
                    self.state["skipped"] += 1
                    self.state["msg"] = "точку %d пропущено: немає проїзду" % (i + 1)
                    c.log_line("Поїздка: точку %d (%.2f, %.2f) пропущено — немає проїзду" % (i + 1, g[0], g[1]))
                else:
                    break
            if self.running:
                self.state["phase"] = "готово"
                if not self.state.get("msg"):
                    self.state["msg"] = "усі точки досягнуто"
        except Exception as e:
            c.error("nav", e)
            self.state["msg"] = "помилка: %r" % e
        finally:
            self._release_drive()
            self.running = False
            c.log_line("Поїздка за точками: досягнуто %d з %d, пропущено %d, перепланувань %d, ручних втручань %d" % (
                self.state.get("reached", 0), len(self.goals), self.state.get("skipped", 0),
                self.state.get("replans", 0), self.state.get("manual", 0)))

    def status(self):
        st = super().status()
        st["goals"] = [[round(g[0], 2), round(g[1], 2)] for g in self.goals]
        return st
