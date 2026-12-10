# -*- coding: utf-8 -*-
"""
Тести v2.5 для першої статті і датасету (лише стандартна бібліотека):

  А  arcs     — дуги: рух уперед/назад з різницею бортів → як ровер повертає В РУСІ
  Б  heading  — утримання курсу: без корекції / гіроскоп (PI за gz) / гіроскоп + LiDAR (почергово)
  В  turns    — поворот на кут ±90°/±180°: «за часом» / «за гіроскопом»
  Г  route    — маршрут «квадрат»: без корекції / гіроскоп / гіроскоп + LiDAR
  Е  dataset  — епізоди з випадковими командами для моделі прогнозування
  Ж  goto     — точка A→B за моделлю: без корекції / модель + гіроскоп + LiDAR
  З  marks    — перевірка вимірювань рулеткою: мітки на підлозі в точках зупинки

Кожен тест: підготовка (IMU, зміщення гіроскопа, еталонний скан, вільна площа за лідаром) →
перевірка, чи вистачає місця (параметри зменшуються під наявну площу) → тест → повернення в центр.
Між рухами ровер стоїть ≥1,2 с, щоб лідар зафіксував позу (вимірювання до/після).
"""
import math
import os
import random
import time

import rover_core as core
from rover_core import now, Abort, LinkLost

# ---------------------------------------------------------------------------
#  Model defaults (from the tile tests of 25.11.2026); replaced by identified values if present
# ---------------------------------------------------------------------------
LINE_K = 1.70          # m/s per unit of command, straight motion
LINE_U0 = 0.04         # dead zone, straight motion
SPIN_TABLE = [(0.20, 0.0), (0.22, 8.0), (0.26, 35.0), (0.30, 60.0), (0.35, 85.0), (0.40, 125.0),
              (0.45, 170.0), (0.50, 215.0)]          # |u| -> deg/s, in-place turn
K_DELTA = 10.0         # rad/s per unit of side difference while moving (refined by test A)
TURN_U = 0.40          # breakaway / time-based (open-loop baseline) command for in-place turns
TURN_CRUISE_U = 0.33   # (v2.6 fixed profile; kept for the record)
TURN_FINAL_U = 0.29
TURN_SLOW_DEG = 25.0   # closed turns: final slow part, deg
TURN_W_CRUISE = 70.0   # closed turns (v2.8): angular speed regulated by the gyro, deg/s — the same on any floor
TURN_W_FINAL = 30.0
TURN_KU = 0.0035       # command change per (deg/s of rate error) per second
CORR_U = 0.30
MARGIN = 0.35          # m of clearance kept around the motion envelope

# area requirements, m (front, back, left, right) — minimum to run the test at all
REQUIRE = {
    "arcs": {"front": 0.75, "back": 0.45, "left": 0.50, "right": 0.50},
    "heading": {"front": 1.00, "back": 0.40, "left": 0.35, "right": 0.35},
    "turns": {"front": 0.35, "back": 0.35, "left": 0.35, "right": 0.35},
    "route": {"front": 0.85, "back": 0.45, "left": 0.85, "right": 0.45},
    "goto": {"front": 1.10, "back": 0.40, "left": 0.55, "right": 0.55},
    "dataset": {"front": 0.70, "back": 0.70, "left": 0.70, "right": 0.70},
    "marks": {"front": 0.95, "back": 0.40, "left": 0.70, "right": 0.40},
}
COMFORT = {   # area at which the test runs with full-size parameters
    "arcs": {"front": 1.00, "back": 0.60, "left": 0.70, "right": 0.70},
    "heading": {"front": 1.90, "back": 0.50, "left": 0.50, "right": 0.50},
    "turns": {"front": 0.45, "back": 0.45, "left": 0.45, "right": 0.45},
    "route": {"front": 1.25, "back": 0.55, "left": 1.25, "right": 0.55},
    "goto": {"front": 1.50, "back": 0.50, "left": 0.80, "right": 0.80},
    "dataset": {"front": 1.40, "back": 1.40, "left": 1.40, "right": 1.40},
    "marks": {"front": 1.45, "back": 0.50, "left": 1.00, "right": 0.50},
}
TEST_INFO = {
    "arcs": ("А. Дуги", "Рух уперед і назад з різною різницею бортів: як ровер повертає в русі. "
                        "Потрібен для налаштування регулятора курсу і для прогнозування кривих.", 5),
    "heading": ("Б. Утримання курсу", "Прямо й назад почергово трьома методами: без корекції, гіроскоп, гіроскоп + LiDAR "
                                    "(LiDAR під час руху тримає ровер на лінії). Головний результат статті: наскільки "
                                    "зменшується відхилення.", 8),
    "turns": ("В. Поворот на кут", "Повороти на ±90° і ±180° «за часом» і «за гіроскопом» з ранньою зупинкою.", 3),
    "route": ("Г. Маршрут «квадрат»", "Квадрат проти год. стрілки трьома методами: без корекції, гіроскоп, гіроскоп + LiDAR; "
                                     "похибка повернення в старт.", 6),
    "dataset": ("Е. Датасет", "Епізоди по 12 с з випадковими командами в межах вільної площі; між епізодами — повернення в центр.", 8),
    "goto": ("Ж. Точка A→B за моделлю", "Кожна модель (кінематична з ідентифікації та навчені) веде ровер до точки двома "
                                       "способами: без корекції (дуга за прогнозом) і з корекцією (модель + гіроскоп + LiDAR). "
                                       "LiDAR міряє, наскільки близько ровер зупинився.", 14),
    "marks": ("З. Перевірка за мітками", "Незалежна перевірка вимірювань рулеткою. На кожній з 5 зупинок ровер чекає, поки ви "
                                        "наклеїте скотч біля середини переднього бампера і відійдете. Після тесту введіть "
                                        "7 відстаней між мітками в розділі «Стаття».", 7),
}
SUITE_MODES = ("arcs", "heading", "turns", "route", "dataset", "goto")   # automatic tests (З needs a person)
_IDENT_FULL_REQ = {"front": 1.50, "back": 0.60, "left": 0.50, "right": 0.50}
REQUIRE["suite"] = {k: max([REQUIRE[m][k] for m in SUITE_MODES] + [_IDENT_FULL_REQ[k]]) for k in ("front", "back", "left", "right")}
COMFORT["suite"] = {k: max(COMFORT[m][k] for m in SUITE_MODES) for k in ("front", "back", "left", "right")}
MARK_PAIRS = [(0, 1), (1, 2), (2, 3), (0, 2), (0, 3), (1, 3), (0, 4)]   # distances the user measures with a tape
METHODS = ("open", "closed", "fused")
METHOD_NAMES = {"open": "без корекції", "closed": "гіроскоп", "fused": "гіроскоп + LiDAR"}


_DEF = (tuple(SPIN_TABLE), LINE_K, LINE_U0)


FAST_EST = {"arcs": 95, "heading": 380, "turns": 80, "route": 325, "dataset": 270, "goto": 330, "marks": 300}


def plan_for(mode, fast=False):
    est = {"arcs": 260, "heading": 420, "turns": 150, "route": 300, "dataset": 480, "goto": 840, "marks": 300}[mode]
    if fast:
        est = FAST_EST[mode]
    d = {"prepare": 12.0, mode: float(est)}
    if mode != "marks":
        d["return"] = 15.0
    return {"mode": mode, "motion": True, "durations": d}


def requirements():
    return {m: {"title": TEST_INFO[m][0], "about": TEST_INFO[m][1], "minutes": TEST_INFO[m][2],
                "min": REQUIRE[m], "comfort": COMFORT[m]} for m in REQUIRE}


# ---------------------------------------------------------------------------
#  Free space from LiDAR (robot frame: forward = lidar forward axis from conf)
# ---------------------------------------------------------------------------
def free_space(scans, fwd_deg=0.0, mask=(), ignore_below=0.16, half_width=20.0):
    sectors = {"front": 0.0, "left": 90.0, "back": 180.0, "right": -90.0}
    vals = {k: [] for k in sectors}
    for sc in scans:
        for a, d in zip(sc["a"], sc["d"]):
            r = d / 1000.0
            if d <= 0 or r < ignore_below:
                continue
            b = int(a) % 360
            if b in mask or (b + 1) % 360 in mask or (b - 1) % 360 in mask:
                continue
            rel = ((-a - fwd_deg) + 180.0) % 360.0 - 180.0
            for k, c in sectors.items():
                if abs(((rel - c) + 180.0) % 360.0 - 180.0) <= half_width:
                    vals[k].append(r)
    out = {}
    for k, v in vals.items():
        if len(v) >= 5:
            v.sort()
            out[k] = round(v[max(0, int(0.05 * len(v)) - 1)], 2)   # 5th percentile: robust nearest
        else:
            out[k] = 8.0 if not v else round(min(v), 2)            # nothing seen = open space (C1 range)
    return out


def space_verdict(mode, fs):
    req, com = REQUIRE[mode], COMFORT[mode]
    lack = {k: (req[k], fs.get(k, 0)) for k in req if fs.get(k, 0) < req[k]}
    if lack:
        return "insufficient", lack
    if any(fs.get(k, 0) < com[k] for k in com):
        return "reduced", {}
    return "full", {}


def plan_arc(model, tgt, u=0.2, max_steps=120, coast=8):
    """Constant (u−Δ, u+Δ) for N steps of 0.1 s, then stop: choose Δ and N so that the model predicts
    the stop (with coasting) closest to the target. Returns (Δ, N, predicted end in the start frame)."""
    import rover_learn as rl
    best = None

    def scan(dls):
        nonlocal best
        for dl in dls:
            sim = rl.Sim(model)
            for k in range(1, max_steps + 1):
                sim.step(u - dl, u + dl)
                if k >= 4 and k % 2 == 0:
                    c = sim.copy()
                    for _ in range(coast):
                        c.step(0.0, 0.0)
                    d = math.hypot(c.x - tgt[0], c.y - tgt[1])
                    if best is None or d < best[0]:
                        best = (d, dl, k, (c.x, c.y))
    lim = 0.9 * u              # both sides keep the same sign: an arc, not a turn on the spot
    n = 40
    scan([-lim + 2 * lim * i / n for i in range(n + 1)])
    d0, h = best[1], 2 * lim / n
    scan([max(-lim, min(lim, d0 - h + h * i / 10)) for i in range(21)])
    return best[1], best[2], best[3]


def spin_u(w):
    """Inverse of the spin table: command for the angular rate w (deg/s)."""
    lo, hi = 0.0, 1.0
    for _ in range(30):
        mid = 0.5 * (lo + hi)
        if spin_omega(mid) < w:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def spin_omega(u):
    """deg/s for in-place turn command |u| (interpolated table)."""
    u = abs(u)
    t = SPIN_TABLE
    if u <= t[0][0]:
        return 0.0
    for (u1, w1), (u2, w2) in zip(t, t[1:]):
        if u <= u2:
            return w1 + (w2 - w1) * (u - u1) / (u2 - u1)
    return t[-1][1]


def line_v(u):
    a = abs(u) - LINE_U0
    return math.copysign(max(0.0, a) * LINE_K, u)


def wrap180_rad(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


# ---------------------------------------------------------------------------
#  Test runner: motion primitives on top of rover_core.Runner
# ---------------------------------------------------------------------------
class _OdoHost:
    """Lets rover_drive.LiveOdom (LiDAR odometry of the manual drive) run inside a test on the same devices."""
    test_running = False

    def __init__(self, run):
        self.mcu = run.mcu
        self.lidar = run.lidar
        self.learn = {}
        self.log = run.log

    def error(self, where, e):
        try:
            self.log.event("odom_error", where=where, err=repr(e))
        except Exception:
            pass


class Tests:
    def __init__(self, run, plan, opts):
        self.r = run
        self.m = run.mcu
        self.lid = run.lidar
        self.log = run.log
        self.ui = run.ui
        self.o = opts
        self.plan = plan
        self.ref = None              # reference scan points (start pose)
        self.fwd = float(opts.get("lidar_forward_deg") or 0.0)
        self.pose = [0.0, 0.0, 0.0]  # dead-reckoned pose in the reference frame (x, y m; th deg)
        self.k_delta = float(opts.get("k_delta") or K_DELTA)
        self.turn_lead = {1: None, -1: None}
        self.corr_lead = {1: 4.0, -1: 4.0}
        self.turn_u = {1: None, -1: None}      # command that gave the cruise rate last time (per direction)
        self.hold_i = {1: 0.0, -1: 0.0}
        self.v_scale = 1.0            # learned: actual / model speed (from LiDAR fixes during returns)
        self.space = {}
        self.dr = [0.0, 0.0, 0.0]     # dead reckoning only (gyro + speed model), never corrected by LiDAR (test З)
        self.odo = None               # live LiDAR odometry (gyro + LiDAR method)
        self.odo_sync_on = True
        global SPIN_TABLE, LINE_K, LINE_U0
        # model from previous identification (web keeps it in config.json); otherwise built-in defaults
        SPIN_TABLE = sorted(tuple(x) for x in opts["spin_table"]) if opts.get("spin_table") else list(_DEF[0])
        LINE_K = float(opts["line_k"]) if opts.get("line_k") else _DEF[1]
        LINE_U0 = float(opts["line_u0"]) if opts.get("line_u0") is not None else _DEF[2]

    # ---- helpers ---------------------------------------------------------
    def say(self, msg):
        self.ui.say(msg)

    def pause(self, dur, detail="пауза (лідар фіксує позу)"):
        self.r.wait(dur, detail)
        if dur >= 0.9:
            self._bias_refresh(dur - 0.45)

    def _bias_refresh(self, window):
        """v2.10: the gyro bias drifts by ~0.1 °/s over a session (start vs end statics 25.11, 01.12) — more than the
        error of a 20 s estimate. Every standing pause refreshes it a little (median of the still part of the pause)."""
        m = self.m
        g = sorted(v for t, v in list(m.gz_hist) if now() - t <= window)
        if len(g) < 15:
            return
        med = g[len(g) // 2]
        spread = g[int(0.9 * (len(g) - 1))] - g[int(0.1 * (len(g) - 1))]
        if spread > 4.0 or abs(med - m.gz_bias) > 0.6:      # still moving / disturbed: keep the old value
            return
        old = m.gz_bias
        m.gz_bias = 0.85 * old + 0.15 * med
        self._bias_n = getattr(self, "_bias_n", 0) + 1
        if self._bias_n % 10 == 1:
            self.log.event("gz_bias_refresh", old=round(old, 4), new=round(m.gz_bias, 4), n=self._bias_n)

    def static_scans(self, n=2):
        if not self.lid:
            return []
        t_end = now() + 3.0
        while now() < t_end:
            sc = [s for s in self.lid.scans[-6:] if s["t1"] > now() - 1.2]
            if len(sc) >= n:
                return sc[-n:]
            time.sleep(0.05)
        return self.lid.scans[-n:]

    def localize(self, wide=False):
        """Pose of the rover in the reference frame from LiDAR scan matching (rover must stand still)."""
        if not self.lid or not self.ref:
            return None
        import rover_analysis as ra
        cur = []
        for sc in self.static_scans(2):
            cur += ra.scan_points(sc)
        self.pose[2] = wrap180(self.pose[2])
        x0, y0, th0 = self.pose
        op = self.odo_pose(1.5)
        if op is not None:                       # the live LiDAR odometry is a much better prior than dead reckoning
            x0, y0, th0 = op[0], op[1], wrap180(op[2])
        m = None if wide else ra.match(self.ref, cur, th0, 20.0, 0.40, t0=(x0, y0))
        if m is None or m["quality"] < 0.6:
            self.say("    локалізація: широкий пошук...")
            m2 = ra.match_global(self.ref, cur, (x0, y0), th0)
            if m2 is not None and (m is None or m2["quality"] > m["quality"]):
                m = m2
        if m is None:
            return None
        self.log.event("localize", x=round(m["tx"], 4), y=round(m["ty"], 4), th=round(m["dth_deg"], 2),
                       q=round(m["quality"], 3), prior=[round(v, 3) for v in self.pose])
        if m["quality"] >= 0.5:
            self.pose = [m["tx"], m["ty"], m["dth_deg"]]
        if m["quality"] >= 0.6 and self.odo_sync_on:
            self.odo_sync()
        return m

    # ---- live LiDAR odometry (method «гіроскоп + LiDAR») ----------------------------------
    def odo_on(self):
        if self.odo is None:
            import rover_drive as rd
            self.odo = rd.LiveOdom(_OdoHost(self.r))
            self.odo_sync()
            self.odo.start()

    def odo_off(self):
        if self.odo:
            self.odo.stop()

    def odo_sync(self):
        """Put the live odometry on the latest static LiDAR fix (test reference frame)."""
        if self.odo is not None:
            self.odo.seed((self.pose[0], self.pose[1], math.radians(self.pose[2])))

    def odo_pose(self, max_age=0.45):
        """(x, y, th_deg, t_scan) from the live odometry or None if stale."""
        o = self.odo
        if not o or not o.running or o.last_t1 is None or o.kf is None or now() - o.last_t1 > max_age:
            return None
        snap = getattr(o, "snap", None)
        if snap is None:
            with o.lock:
                snap = (o.pose, o.last_t1, o.rot_pending)
        p, t1 = snap[0], snap[1]
        if t1 is None or now() - t1 > max_age:
            return None
        return (p[0], p[1], math.degrees(p[2]), t1)

    def battery(self):
        try:
            return self.m.value(core.VOLT_NAMES, 3.0)
        except Exception:
            return None

    def _gz_now(self):
        """Latest angular rate, deg/s (mean of the last 3 gyro samples, bias removed)."""
        g = list(self.m.gz_hist)[-3:]
        if not g:
            return 0.0
        return sum(v for _, v in g) / len(g) - self.m.gz_bias

    def _dr_update(self, L, R, dt):
        """Dead reckoning between LiDAR fixes: heading from gz, speed from the line model."""
        th = math.radians(self.pose[2])
        if L * R > 0:
            v = line_v(0.5 * (L + R))
            self.pose[0] += v * math.cos(th) * dt
            self.pose[1] += v * math.sin(th) * dt
            thd = math.radians(self.dr[2])
            self.dr[0] += v * math.cos(thd) * dt
            self.dr[1] += v * math.sin(thd) * dt

    # ---- generic controlled motion -----------------------------------------
    def motion(self, name, duration, control, linear, seg, **meta):
        """Run control(t, heading) -> (L, R) or None (finish) every 20 ms. Retries after link loss."""
        attempts = 0
        while True:
            try:
                return self._motion_once(name, duration, control, linear, seg, **meta)
            except LinkLost:
                self.m.stop_motors()
                self.m.oled_quiet = False
                attempts += 1
                self.log.event("link_lost", name=name, attempt=attempts)
                self.say("! Зв'язок з браузером втрачено — мотори зупинено (%s)" % name)
                self.ui.wait_resume("Зв'язок з браузером втрачався. Ровер стоїть. «%s» буде повторено." % name)
                self.r.wait(1.0, count=False)

    def _motion_once(self, name, duration, control, linear, seg, **meta):
        r = self.r
        r.check_safety(False, motion=True)
        if not self.m.gz_fresh(0.5):
            raise Abort("немає свіжих даних гіроскопа gz — керування за курсом неможливе")
        self.m.oled_quiet = True
        h0 = self.m.heading
        th_pose0 = self.pose[2]
        th_dr0 = self.dr[2]
        bv = self.battery()
        self.log.event("seg_start", name=name, seg=seg, on_s=round(duration, 3), linear=linear,
                       batt=round(bv, 2) if bv else None, **meta)
        t0 = now()
        last = t0
        last_log = 0.0
        reason = None
        L = R = 0.0
        try:
            while True:
                t = now() - t0
                if t >= duration:
                    break
                cmd = control(t, self.m.heading - h0)
                if cmd is None:
                    reason = r.check_safety(False, motion=True)
                    break
                L, R = cmd
                dirn = (1 if L + R > 0 else -1 if L + R < 0 else 0) if linear else 0
                reason = r.check_safety(bool(dirn), motion=True, direction=dirn)
                if reason:
                    break
                self.m.set_cmd(L, R)
                tn = now()
                self.pose[2] = th_pose0 + (self.m.heading - h0)
                self.dr[2] = th_dr0 + (self.m.heading - h0)
                self._dr_update(L, R, tn - last)
                last = tn
                if tn - last_log >= 0.05:
                    self.log.event("ctl", name=name, t=round(t, 3), L=round(L, 4), R=round(R, 4),
                                   h=round(self.m.heading - h0, 2))
                    last_log = tn
                time.sleep(0.02)
        except LinkLost:
            self.m.set_cmd(0.0, 0.0)
            self.log.event("seg_stop", name=name, early="link_lost", interrupted=True)
            raise
        except BaseException as e:
            self.m.set_cmd(0.0, 0.0)
            self.log.event("seg_stop", name=name, early="abort: %s" % e, interrupted=True)
            raise
        finally:
            self.m.set_cmd(0.0, 0.0)
        t_on = now() - t0
        self.log.event("seg_stop", name=name, early=reason, t_on=round(t_on, 3))
        if reason:
            self.say("    ! зупинено раніше: %s" % reason)
        self.r.wait(0.8, count=False)        # coast & rebound settle (heading keeps integrating)
        self.pose[2] = th_pose0 + (self.m.heading - h0)
        self.dr[2] = th_dr0 + (self.m.heading - h0)
        self.log.event("seg_result", name=name, dheading_gz=round(self.m.heading - h0, 3), t_on=round(t_on, 3))
        self.m.oled_quiet = False
        r._prog(name, t_on + 0.8)
        return {"t_on": t_on, "dheading": self.m.heading - h0, "early": reason}

    # ---- primitives ----------------------------------------------------------
    def drive(self, name, dist, u, hold, seg="hold", href=None, ramp=0.0, **meta):
        """Straight drive dist (m, sign = direction) at |u|; hold=True -> PI heading hold on gz.
        href: absolute heading to hold (gz frame of this test, deg); None -> heading at the start of the drive.
        ramp: seconds to ramp the command up (gentler start, less wheel slip)."""
        u = math.copysign(abs(u), dist)
        v = (abs(line_v(u)) or 0.05) * self.v_scale
        T = abs(dist) / v + 0.5 * ramp
        d = 1 if dist > 0 else -1
        Tc = 0.6
        kp = 1.0 / (self.k_delta * Tc)          # unit of side difference per rad of heading error
        ki = kp / 1.5
        st = {"i": self.hold_i[d]}
        lim = 0.10
        h_start = self.m.heading
        off = 0.0 if href is None else wrap180(href - h_start)

        def ctl(t, h):
            uu = u if (ramp <= 0 or t >= ramp) else math.copysign(max(LINE_U0 + 0.02, abs(u) * t / ramp), u)
            if not hold:
                return (uu, uu)
            e = math.radians(off - h)
            st["i"] = max(-lim, min(lim, st["i"] + ki * e * 0.02))
            du = max(-lim, min(lim, kp * e + st["i"]))
            return (uu - du, uu + du)

        res = self.motion(name, T, ctl, True, seg, u=round(u, 3), dist=round(dist, 3), mode="closed" if hold else "open",
                          dir=d, expect_m=round(abs(dist), 3), expect_deg=10 + abs(off), kp=round(kp, 4), ki=round(ki, 4),
                          href_off=round(off, 2), ramp=ramp, **meta)
        if hold:
            self.hold_i[d] = 0.7 * st["i"]
        return res

    def fused_heading(self, st):
        """Heading in the reference frame: last LiDAR odometry heading + gyro increment since that scan."""
        op = self.odo_pose()
        snap = getattr(self.odo, "snap", None) if self.odo else None
        if op is not None and (snap[2] if snap else getattr(self.odo, "rot_pending", False)):
            # v2.10.1: the odometry is in «spin» mode (yaw > 60 °/s): it holds the position as for an in-place turn, which
            # is wrong while driving forward -> treat it as stale, the caller extrapolates from the last good fix
            st["spin_n"] = st.get("spin_n", 0) + 1
            op = None
        if op is not None and op[3] != st.get("t1"):
            st["t1"], st["odo"], st["gz_at"] = op[3], op, self.m.heading
        if st.get("odo") is None:
            return None, None
        o = st["odo"]
        return o, o[2] + (self.m.heading - st["gz_at"])

    def drive_line(self, name, p0, th_line, length, u, seg="hold", ld=0.35, ramp=0.3, stop_at_end=True, **meta):
        """Method «гіроскоп + LiDAR»: follow the line from p0 (x, y) along th_line (deg, reference frame; the MOTION
        direction — the LiDAR heading of the rover is th_line − lidar_forward_deg) for
        `length` m (sign = direction). Outer loop (each LiDAR scan, ~10 Hz): lateral error from the live LiDAR
        odometry -> heading reference (pure pursuit, lookahead ld). Inner loop (50 Hz): PI on the gyro heading.
        Stops when the LiDAR along-track distance reaches the end (minus the coast)."""
        d = 1 if length > 0 else -1
        u = d * abs(u)
        v = (abs(line_v(u)) or 0.05) * self.v_scale
        T_max = abs(length) / max(0.03, 0.5 * v) + 3.0
        Tc = 0.6
        kp = 1.0 / (self.k_delta * Tc)
        ki = kp / 1.5
        lim = 0.12
        cl, sl = math.cos(math.radians(th_line)), math.sin(math.radians(th_line))
        st = {"i": 0.0, "odo": None, "t1": None, "gz_at": None, "s": 0.0, "e_y": 0.0, "max_ey": 0.0, "stale": 0,
              "v": None, "prev": None, "end": "time"}
        h_start = self.m.heading
        th_start = self.pose[2]

        def ctl(t, h):
            uu = u if (ramp <= 0 or t >= ramp) else math.copysign(max(LINE_U0 + 0.02, abs(u) * t / ramp), u)
            o, th_est = self.fused_heading(st)
            if o is None:                                     # no LiDAR yet: gyro only, line = start heading
                th_est = th_start + (self.m.heading - h_start)
                th_des = th_start + self.fwd
                st["stale"] += 1
            else:
                dx, dy = o[0] - p0[0], o[1] - p0[1]
                s_al = dx * cl + dy * sl
                e_y = -dx * sl + dy * cl
                st["s"], st["e_y"] = s_al, e_y
                st["max_ey"] = max(st["max_ey"], abs(e_y))
                if st["prev"] is None or st["prev"][1] != st["t1"]:
                    if st["prev"] is not None and st["t1"] - st["prev"][1] > 0.02:
                        vm = (s_al - st["prev"][0]) / (st["t1"] - st["prev"][1])
                        st["v"] = vm if st["v"] is None else 0.6 * st["v"] + 0.4 * vm
                    st["prev"] = (s_al, st["t1"])
                # stop lead: measured speed × (LiDAR latency + coast); the model speed only until it is measured
                lead = abs(st["v"] if st["v"] is not None else v) * 0.25
                if stop_at_end and d * s_al >= abs(length) - lead:
                    st["end"] = "distance"
                    return None
                th_des = th_line - d * math.degrees(math.atan2(e_y, ld))
                th_des = th_line + max(-25.0, min(25.0, wrap180(th_des - th_line)))
            e = math.radians(wrap180(th_des - self.fwd - th_est))     # nose (LiDAR) heading for this motion direction
            st["i"] = max(-lim, min(lim, st["i"] + ki * e * 0.02))
            du = max(-lim, min(lim, kp * e + st["i"]))
            return (uu - du, uu + du)

        res = self.motion(name, T_max, ctl, True, seg, u=round(u, 3), dist=round(length, 3), mode="fused", dir=d,
                          expect_m=round(abs(length), 3), expect_deg=20, kp=round(kp, 4), ki=round(ki, 4),
                          line=[round(p0[0], 4), round(p0[1], 4), round(th_line, 2)], ld=ld, **meta)
        self.log.event("fused_result", name=name, s=round(st["s"], 4), e_y=round(st["e_y"], 4),
                       max_ey=round(st["max_ey"], 4), stale=st["stale"], end=st["end"] if not res.get("early") else "guard",
                       v_meas=round(st["v"], 4) if st["v"] is not None else None)
        return res

    def fused_turn_to(self, name, th_abs, seg="turn", **meta):
        """In-place turn so that the motion direction becomes th_abs (reference frame; LiDAR odometry heading)."""
        op = self.odo_pose(0.6)
        th = op[2] if op else self.pose[2]
        ang = wrap180(th_abs - self.fwd - th)            # th_abs = motion direction; LiDAR heading = th_abs - fwd
        if abs(ang) > 4.0:
            self.turn(name, ang, True, seg=seg, corr_tol=8.0, max_corr=1, **meta)
        return ang

    def goto_point(self, name, px, py, u=0.15, seg="move", **meta):
        """Gyro + LiDAR: turn towards the point, then follow the straight line to it."""
        self.pause(0.5)
        op = self.odo_pose(0.6)
        x, y = (op[0], op[1]) if op else (self.pose[0], self.pose[1])
        bearing = math.degrees(math.atan2(py - y, px - x))
        self.fused_turn_to(name + "_turn", bearing, seg=seg, **meta)
        self.pause(0.5)
        op = self.odo_pose(0.6)
        x, y = (op[0], op[1]) if op else (self.pose[0], self.pose[1])
        dist = math.hypot(px - x, py - y)
        bearing = math.degrees(math.atan2(py - y, px - x))
        if dist > 0.03:
            self.drive_line(name, (x, y), bearing, dist, u, seg=seg, **meta)

    def turn(self, name, angle, closed, seg="turn", u=TURN_U, corr_tol=8.0, max_corr=1, **meta):
        """In-place turn by angle (deg, + = CCW).
        open  ("time"): constant u for the time predicted by the identified table — baseline.
        closed ("gz"): speed profile — breakaway u for 0.15 s, cruise, slow final TURN_SLOW_DEG, automatic boost on
        stall (stick-slip), stop by gz with a learned coast lead; then up to max_corr gentle closed corrections
        only if the residual exceeds corr_tol (tiny pulses on tile jump ~10°, so small errors are left alone)."""
        d = 1 if angle > 0 else -1
        w = max(20.0, spin_omega(u))
        target = abs(angle)
        if not closed:
            T = target / w
            res = self.motion(name, T, lambda t, h: (-d * u, d * u), False, seg, u=u, target_deg=angle,
                              mode="time", expect_deg=target, **meta)
            return res
        # angular-rate regulation: the command is adjusted so that the gyro shows TURN_W_CRUISE, then TURN_W_FINAL
        # for the last TURN_SLOW_DEG. Works without knowing the floor (tile: u≈0.35, parquet: u≈0.2 for 70 °/s).
        u_c = self.turn_u[d] or max(0.15, min(0.5, spin_u(TURN_W_CRUISE)))
        lead = self.turn_lead[d] if self.turn_lead[d] is not None else TURN_W_FINAL * 0.35
        st = {"stop_h": None, "u": u_c, "t": 0.0, "cruise_u": [], "w": []}

        def ctl(t, h):
            done = d * h
            if done >= target - lead:
                st["stop_h"] = h
                return None
            dt = max(0.0, t - st["t"])
            st["t"] = t
            wm = d * self._gz_now()
            st["w"].append(wm)
            want = TURN_W_CRUISE if target - done > TURN_SLOW_DEG else TURN_W_FINAL
            if target < 2 * TURN_SLOW_DEG:
                want = TURN_W_FINAL + (TURN_W_CRUISE - TURN_W_FINAL) * 0.3
            if t < 0.12:                                   # breakaway
                return (-d * min(0.6, st["u"] + 0.08), d * min(0.6, st["u"] + 0.08))
            st["u"] = max(0.08, min(0.65, st["u"] + TURN_KU * (want - wm) * dt))
            if want == TURN_W_CRUISE and abs(wm - want) < 15:
                st["cruise_u"].append(st["u"])
            return (-d * st["u"], d * st["u"])

        res = self.motion(name, target / 15.0 + 2.5, ctl, False, seg, u=round(u_c, 3), target_deg=angle, mode="gz",
                          lead_deg=round(lead, 1), expect_deg=target, w_cruise=TURN_W_CRUISE, w_final=TURN_W_FINAL, **meta)
        if st["cruise_u"]:
            self.turn_u[d] = sum(st["cruise_u"]) / len(st["cruise_u"])
        if st["stop_h"] is not None:
            coast = d * (res["dheading"] - st["stop_h"])
            coast = max(0.0, min(25.0, coast))
            self.turn_lead[d] = coast if self.turn_lead[d] is None else 0.6 * self.turn_lead[d] + 0.4 * coast
        done = d * res["dheading"]
        for k in range(max_corr):
            err = target - done
            if abs(err) <= corr_tol:
                break
            dd = d if err > 0 else -d
            want = abs(err)
            cl = min(self.corr_lead[dd], 0.7 * want)
            cs = {"stop": None}

            cs["u"] = max(0.1, min(0.5, (self.turn_u[dd] or spin_u(TURN_W_CRUISE)) * 0.9))
            cs["t"] = 0.0

            def cctl(t, h, dd=dd, want=want, cl=cl, cs=cs):
                if dd * h >= want - cl:
                    cs["stop"] = h
                    return None
                dt = max(0.0, t - cs["t"])
                cs["t"] = t
                cs["u"] = max(0.08, min(0.6, cs["u"] + TURN_KU * (20.0 - dd * self._gz_now()) * dt))
                return (-dd * cs["u"], dd * cs["u"])
            r2 = self.motion(name + "_corr%d" % (k + 1), 1.2, cctl, False, "turn_corr", u=CORR_U,
                             target_deg=round(err * d, 2), expect_deg=want, lead_deg=round(cl, 1))
            if cs["stop"] is not None:
                c = max(0.0, min(15.0, dd * (r2["dheading"] - cs["stop"])))
                self.corr_lead[dd] = 0.6 * self.corr_lead[dd] + 0.4 * c
            done += d * r2["dheading"]
        return res

    def _relocate(self, why):
        self.say("    ! " + why)
        self.log.event("relocate_ask", why=why)
        if not self.ui.ask("relocate", "%s Поставте ровер вручну на стартову мітку тим самим напрямком, що й на "
                                       "старті (ручне керування або руками), і натисніть «Почати етап». "
                                       "«Пропустити» — завершити тест (дані вже збережено)." % why):
            raise Abort("ровер не повернувся на старт — тест завершено користувачем")
        emu = getattr(self.r, "emu", None)
        if emu is not None and getattr(self, "_emu_start", None):
            emu.place(*self._emu_start)                  # demo: simulate the person putting the rover back
            self.r.wait(1.2, count=False)
        self.pose = [0.0, 0.0, 0.0]
        self.dr = [0.0, 0.0, 0.0]
        self.m.reset_heading()
        m = self.localize()
        if m is None or m["quality"] < 0.5:
            raise Abort("після ручного встановлення сцена не впізнана (якість %s)" % (m and round(m["quality"], 2)))
        self.log.event("relocated", x=round(self.pose[0], 3), y=round(self.pose[1], 3), th=round(self.pose[2], 1))
        return True

    def _plan_to(self, goal=(0.0, 0.0)):
        """v2.10: route from the current pose to `goal` (reference frame) around obstacles, planned on a 5 cm grid
        from the reference scan and the current scan (rays = known free space). -> waypoints or None."""
        import rover_analysis as ra
        import rover_nav as nv
        if not self.ref:
            return [tuple(goal)], None
        cur = []
        for sc in self.static_scans(2):
            cur += ra.scan_points(sc)
        x, y, th = self.pose
        c, s_ = math.cos(math.radians(th)), math.sin(math.radians(th))
        world = [(x + c * px - s_ * py, y + s_ * px + c * py) for px, py in cur]
        G = nv.Grid.from_scans([(0.0, 0.0, list(self.ref)), (x, y, world)], robot_r=0.16, soft_r=0.40)
        if G.segment_ok((x, y), goal, r=0.15):
            return [tuple(goal)], G
        path = G.plan((x, y), goal) or G.plan((x, y), goal, unknown_cost=3.0)
        if not path:
            return None, G
        return G.simplify(path, unknown_ok=True), G

    def return_to_start(self, tol=0.08, align=True, label="return", ask=True):
        """Drive back to the reference pose using LiDAR localisation. Returns True when within ~tol.
        v2.10: if the straight way is blocked, a route around the obstacles is planned (grid from the reference
        and current scans); after a stop in front of an obstacle the rover backs off and plans again.
        Only if that fails too, the person is asked to put the rover back (autonomous mode: the test ends)."""
        blocked = 0
        planned = 0
        for it in range(8):
            m = self.localize()
            if m is None or m["quality"] < 0.5:
                self.log.event("localize_failed", q=m and m["quality"])
                if not ask:
                    return False
                return self._relocate("Лідар не впізнав сцену (якість %s)." % (m and round(m["quality"], 2)))
            x, y, th = self.pose
            dist = math.hypot(x, y)
            self.say("    позиція: %.2f, %.2f м, курс %.0f° (відстань до центру %.2f м)" % (x, y, th, dist))
            if dist <= tol:
                break
            tgt = (0.0, 0.0)
            direct = True
            try:
                wps, _G = self._plan_to((0.0, 0.0))
            except Exception as e:                       # planning must never break the test
                self.log.event("plan_error", err=repr(e))
                wps = [(0.0, 0.0)]
            if wps is None:
                self.log.event("return_plan", ok=False)
                blocked += 1
                if blocked >= 3:
                    break
                self._back_off(label, it)
                continue
            if len(wps) > 1 or math.hypot(wps[0][0], wps[0][1]) > 1e-6:
                tgt = wps[0]
                direct = False
                planned += 1
                self.log.event("return_plan", ok=True, wps=[[round(a, 3), round(b, 3)] for a, b in wps],
                               x=round(x, 3), y=round(y, 3))
                self.say("    прямий шлях закрито — об'їзд через %d точ.: %s" % (
                    len(wps), ", ".join("(%.2f, %.2f)" % p for p in wps)))
            dx, dy = tgt[0] - x, tgt[1] - y
            seg_d = math.hypot(dx, dy)
            bearing = math.degrees(math.atan2(dy, dx))
            turn = wrap180(bearing - th)
            direction = 1
            if direct and abs(turn) > 100 and not blocked:   # back up instead of turning around
                turn = wrap180(turn - 180)
                direction = -1
            if abs(turn) > 8:
                self.turn("%s_%d_turn" % (label, it + 1), turn, True, seg="return", corr_tol=6.0, max_corr=1)
                self.pause(0.4)
                self.localize()
                x, y, th = self.pose
                dx, dy = tgt[0] - x, tgt[1] - y
                bearing = math.degrees(math.atan2(dy, dx))
                seg_d = math.hypot(dx, dy)
            href = self.m.heading + wrap180((bearing if direction > 0 else bearing + 180.0) - self.pose[2])
            p0 = list(self.pose)
            res = self.drive("%s_%d_drive" % (label, it + 1), direction * seg_d, 0.13, True, seg="return",
                             href=href, ramp=0.3)
            self.pause(0.4)
            m2 = self.localize()
            moved = math.hypot(self.pose[0] - p0[0], self.pose[1] - p0[1]) if m2 is not None else None
            if res.get("early") and (moved is None or moved < 0.05):
                blocked += 1
                self.log.event("return_blocked", reason=res["early"], direction=direction, attempt=blocked)
                if blocked >= 3:
                    break
                self._back_off(label, it, -direction)
                continue
            if direct and m2 is not None and m2["quality"] >= 0.6 and seg_d > 0.15 and moved > 0.03:
                self.v_scale = max(0.3, min(3.0, self.v_scale * (0.5 + 0.5 * moved / seg_d)))
                self.log.event("v_scale", value=round(self.v_scale, 3), cmd=round(seg_d, 3), moved=round(moved, 3))
        ok = math.hypot(self.pose[0], self.pose[1]) <= max(0.15, 2 * tol)
        self.log.event("return_result", ok=ok, blocked=blocked, planned=planned, label=label)
        if not ok:
            if not ask:
                return False
            return self._relocate("Ровер не зміг повернутися на старт (шлях заблоковано навіть в об'їзд).")
        if align:
            m = self.localize()
            if m is not None and m["quality"] >= 0.5 and abs(self.pose[2]) > 6:
                self.turn("%s_align" % label, wrap180(-self.pose[2]), True, seg="return", corr_tol=5.0, max_corr=1)
                self.pause(0.4)
                self.localize()
        return True

    def _back_off(self, label, it, direction=None):
        """Move 10 cm away from the obstacle in front (or behind) if that side of the corridor is free."""
        f, b = self.r.free_along() if hasattr(self.r, "free_along") else (None, None)
        if direction is None:
            if f is None:
                return
            direction = 1 if f > b else -1
        room = f if direction > 0 else b
        stop_m = self.r.guard.stop_m if self.r.guard else 0.30
        if room is None or room < stop_m + 0.12:
            self.log.event("back_off", done=False, room=room and round(room, 3))
            return
        self.say("    від'їжджаю від перешкоди на 10 см і планую шлях заново")
        self.drive("%s_%d_backoff" % (label, it + 1), direction * 0.10, 0.12, True, seg="return")
        self.pause(0.4)
        self.log.event("back_off", done=True, direction=direction)

    # ---- preparation ---------------------------------------------------------------
    def go_home(self):
        """Test series: come back to the home point of the series (the LiDAR scene recorded at its start) before the
        test takes its own reference — otherwise small return errors of every test add up over many tests."""
        self.ref = [tuple(p) for p in self.o["home_ref"]]
        self.pose = [0.0, 0.0, 0.0]
        m = self.localize()
        if m is None or m["quality"] < 0.5:
            self.say("Домашню точку набору не впізнано (якість %s) — тест почнеться з поточного місця" % (
                m and round(m["quality"], 2)))
            self.log.event("home", found=False, q=m and round(m["quality"], 3))
            self.ref, self.pose = [], [0.0, 0.0, 0.0]
            return
        off = math.hypot(self.pose[0], self.pose[1])
        self.log.event("home", found=True, x=round(self.pose[0], 4), y=round(self.pose[1], 4), th=round(self.pose[2], 2),
                       q=round(m["quality"], 3))
        if off > 0.05 or abs(self.pose[2]) > 5.0:
            self.say("Повернення в домашню точку набору: зміщення %.0f см, курс %.0f°" % (100 * off, self.pose[2]))
            try:
                self.return_to_start(tol=0.04, label="home", ask=False)
            except Abort as e:
                self.say("  домашню точку не досягнуто: %s — тест почнеться з поточного місця" % e)
        self.ref, self.pose = [], [0.0, 0.0, 0.0]
        self.m.reset_heading()

    def prepare(self, mode):
        m = self.m
        m.send({"T": 143, "cmd": 0})
        m.send({"T": 131, "cmd": 1})
        m.poll_hz = 40.0
        self.r.wait(1.5, "запуск телеметрії")
        if not m.gz_fresh(0.5):
            raise Abort("ESP32 не надсилає gz (T:126). Ці тести потребують гіроскопа.")
        self.r.wait(2.0, "оцінка зміщення гіроскопа (не торкатися)")
        b = m.estimate_gz_bias(2.0)
        m.reset_heading()
        if not self.lid or not self.lid.scans:
            raise Abort("LiDAR не дає сканів — без нього тести з рухом неможливі")
        import rover_analysis as ra
        if self.o.get("home_ref"):
            self.go_home()
        scs = self.static_scans(3)
        self.ref = []
        for sc in scs:
            self.ref += ra.scan_points(sc)
        emu = getattr(self.r, "emu", None)
        if emu is not None:
            self._emu_start = (emu.cx, emu.cy, emu.th)
            with emu.lock:
                self._emu_ref = emu._lidar_pose()
        mask = self.r.guard.learn_mask(self.lid.scans[-20:]) if self.r.guard else []
        self.space = free_space(scs, self.fwd, set(mask))
        verdict, lack = space_verdict(mode, self.space)
        self.log.event("prepare", gz_bias=round(b, 3), space=self.space, verdict=verdict, mask=mask,
                       k_delta=self.k_delta, fwd_deg=self.fwd)
        self.say("Зміщення gz: %.2f °/с; вільно (м): спереду %.2f, ззаду %.2f, ліворуч %.2f, праворуч %.2f → %s" % (
            b, self.space["front"], self.space["back"], self.space["left"], self.space["right"],
            {"full": "повний розмір", "reduced": "зменшені параметри", "insufficient": "НЕ ВИСТАЧАЄ"}[verdict]))
        return verdict, lack

    # ---- A: arcs ----------------------------------------------------------------------------
    def test_arcs(self):
        fs = self.space
        levels = [0.10, 0.15, 0.20, 0.30]
        deltas = [0.0, 0.03, -0.03, 0.06, -0.06, 0.10, -0.10, 0.15, -0.15]
        if self.o.get("fast"):
            levels, deltas = [0.15, 0.30], [0.0, 0.05, -0.05, 0.12, -0.12]
        if self.o.get("short"):
            levels, deltas = [0.15, 0.30], [0.0, 0.06, -0.06, 0.15, -0.15]
        for u in levels:
            v = line_v(u)
            T = max(0.5, min(1.2, (fs["front"] - MARGIN) / max(0.05, v)))
            for dlt in deltas:
                for d in (1, -1):
                    name = "arc_u%.2f_d%+.2f_%s" % (u, dlt, "fwd" if d > 0 else "back")
                    # forward: L=u-Δ, R=u+Δ (Δ>0 -> turns left). Backward retraces the same arc: both the
                    # speed and the rotation change sign -> L=-(u-Δ), R=-(u+Δ).
                    L, R = d * (u - dlt), d * (u + dlt)
                    self.motion(name, T, lambda t, h, L=L, R=R: (L, R), True, "arc", u=u, delta=dlt, dir=d,
                                dRL=round((R - L) / 2, 3), expect_m=round(v * T * 1.3, 3), expect_deg=120)
                    self.pause(1.2)
            if math.hypot(self.pose[0], self.pose[1]) > 0.15 or abs(self.pose[2]) > 30:
                self.return_to_start(label="arcs_ret")
        self.return_to_start(label="arcs_end")

    # ---- B: heading hold open vs closed -----------------------------------------------
    def calibrate_axis(self, u=0.15, pairs=2):
        """Direction of straight motion in the LiDAR frame (mount angle of the LiDAR + side slip of the skid-steer),
        from gyro-held runs forward and back, each measured by static LiDAR fixes. Open-loop runs of the
        identification curve and bias this estimate by 1-2 deg — and 1 deg is ~1.7 cm/m of «lateral deviation»."""
        fs = self.space
        Lc = round(max(0.4, min(0.8, fs["front"] - 0.45)), 2)
        est = []
        for i in range(pairs):
            for dirn, tag in ((1, "fwd"), (-1, "back")):
                m0 = self.localize()
                if m0 is None or m0["quality"] < 0.6:
                    continue
                p0 = list(self.pose)
                self.drive("axis_%s_r%d" % (tag, i + 1), dirn * Lc, u, True, seg="axis", rep=i + 1)
                self.pause(1.0)
                m1 = self.localize()
                if m1 is None or m1["quality"] < 0.6:
                    continue
                dx, dy = self.pose[0] - p0[0], self.pose[1] - p0[1]
                if math.hypot(dx, dy) < 0.25:
                    continue
                if dirn < 0:
                    dx, dy = -dx, -dy
                est.append(wrap180(math.degrees(math.atan2(dy, dx)) - p0[2]))
        prev = self.fwd
        if len(est) >= max(2, 2 * pairs - 1) and max(est) - min(est) < 5.0:
            cx = sum(math.cos(math.radians(a)) for a in est)
            cy = sum(math.sin(math.radians(a)) for a in est)
            self.fwd = round(math.degrees(math.atan2(cy, cx)), 2)
            self.say("Вісь руху відносно лідара: %.2f° (було %.2f°; заїзди: %s)" % (
                self.fwd, prev, ", ".join("%.1f" % a for a in est)))
            self.log.event("axis_calib", fwd_deg=self.fwd, values=[round(a, 2) for a in est], prev=prev, ok=True)
        else:
            self.say("  ! калібрування осі не вдалося (%s) — лишаю %.2f°" % (est, prev))
            self.log.event("axis_calib", fwd_deg=prev, values=[round(a, 2) for a in est], prev=prev, ok=False)
        if math.hypot(self.pose[0], self.pose[1]) > 0.08 or abs(self.pose[2]) > 6:
            self.return_to_start(label="axis_ret")

    def test_heading(self, pairs=6, u=0.15):
        """Three methods in rotating order: open (no correction), closed (PI on the gyro), fused (gyro + LiDAR line
        following). Each run = forward Lh, then back Lh; the LiDAR measures the lateral deviation of each leg."""
        if self.o.get("fast"):
            pairs = 3                         # 6 legs per method per series; series of several days are pooled
        if self.o.get("short"):
            pairs = 2
        Lh = round(max(0.5, min(1.5, self.space["front"] - 0.40)), 2)
        self.calibrate_axis(pairs=1 if (self.o.get("short") or self.o.get("fast")) else 2)
        self.say("Довжина заїзду: %.2f м (за вільною площею); методи: %s" % (Lh, ", ".join(METHOD_NAMES[m] for m in METHODS)))
        self.log.event("heading_params", length=Lh, u=u, methods=list(METHODS))
        for i in range(pairs):
            k = i % len(METHODS)
            for mode in METHODS[k:] + METHODS[:k]:
                for dirn, tag in ((1, "fwd"), (-1, "back")):
                    name = "hold_%s_%s_r%d" % (mode, tag, i + 1)
                    if mode == "fused":
                        op = self.odo_pose(0.6) or (self.pose[0], self.pose[1], self.pose[2], None)
                        self.drive_line(name, (op[0], op[1]), op[2] + self.fwd, dirn * Lh, u, seg="hold", ramp=0.0, rep=i + 1)
                    else:
                        self.drive(name, dirn * Lh, u, mode == "closed", seg="hold", rep=i + 1)
                    self.pause(1.2)
                m = self.localize()
                if m is None or math.hypot(self.pose[0], self.pose[1]) > 0.10 or abs(self.pose[2]) > 8:
                    self.return_to_start(label="hold_ret")

    # ---- C: turns -------------------------------------------------------------------------
    def test_turns(self, reps=3):
        if self.o.get("fast"):
            reps = 2
        if self.o.get("short"):
            reps = 1
        angles = [90, -90, 180, -180]
        for rep in range(reps):
            for a in angles:
                for mode in (("time", "gz") if rep % 2 == 0 else ("gz", "time")):
                    self.turn("turn_%s_%+d_r%d" % (mode, a, rep + 1), a, mode == "gz", rep=rep + 1)
                    self.pause(1.2)
            self.return_to_start(tol=0.10, label="turns_ret")

    # ---- D: square route --------------------------------------------------------------------
    def test_route(self, reps=2, u=0.15):
        """Square CCW, three methods.
        open: time-based turns, no heading hold (baseline).
        closed: every leg holds the ABSOLUTE heading k*90° from the start (gz), turns stop by gz and do not chase small
        residuals (the next leg absorbs them).
        fused: the corners are fixed points of the reference frame; every leg follows the straight line between them with
        the live LiDAR odometry (lateral error -> heading reference for the gyro loop), stops at the corner by the
        LiDAR distance, turns to the absolute heading measured by the LiDAR.
        A leg stopped by the obstacle guard invalidates the run."""
        if self.o.get("short"):
            reps = 1
        fs = self.space
        s = round(max(0.35, min(0.8, fs["front"] - 0.40, fs["left"] - 0.40)), 2)
        self.say("Сторона квадрата: %.2f м (спереду %.2f, ліворуч %.2f м вільно)" % (s, fs["front"], fs["left"]))
        self.log.event("route_params", side=s, u=u, methods=list(METHODS))
        for rep in range(reps):
            k0 = rep % len(METHODS)
            for mode in METHODS[k0:] + METHODS[:k0]:
                rid = "route_%s_r%d" % (mode, rep + 1)
                self.localize()
                if math.hypot(self.pose[0], self.pose[1]) > 0.12 or abs(self.pose[2]) > 10:
                    self.return_to_start(tol=0.06, label=rid + "_pre")
                self.pause(1.5, "фіксація стартової пози")
                H0 = self.m.heading
                self.log.event("route_start", route=rid, mode=mode, side=s)
                valid = True
                op = self.odo_pose(0.6)
                x0, y0, th0 = (op[0], op[1], op[2]) if op else tuple(self.pose)
                th0 += self.fwd                                   # motion direction of the rover
                c0, s0 = math.cos(math.radians(th0)), math.sin(math.radians(th0))
                corners = [(x0 + c0 * a - s0 * b, y0 + s0 * a + c0 * b) for a, b in ((0, 0), (s, 0), (s, s), (0, s))]
                for k in range(4):
                    leg = "%s_leg%d" % (rid, k + 1)
                    if mode == "fused":
                        res = self.drive_line(leg, corners[k], th0 + 90.0 * k, s, u, seg="route_leg", route=rid,
                                              leg=k + 1, ramp=0.3)
                    else:
                        res = self.drive(leg, s, u, mode == "closed", seg="route_leg", route=rid, leg=k + 1,
                                         href=H0 + 90.0 * k if mode == "closed" else None, ramp=0.3)
                    if res.get("early"):
                        valid = False
                        self.log.event("route_invalid", route=rid, leg=k + 1, reason=res["early"])
                        self.say("    маршрут %s недійсний: %s — повертаюся на старт" % (rid, res["early"]))
                        break
                    self.pause(1.0)
                    tn = "%s_turn%d" % (rid, k + 1)
                    if mode == "fused":
                        self.fused_turn_to(tn, th0 + 90.0 * (k + 1), seg="route_turn", route=rid, leg=k + 1)
                    elif mode == "closed":
                        ang = wrap180(H0 + 90.0 * (k + 1) - self.m.heading)
                        self.turn(tn, ang, True, seg="route_turn", route=rid, leg=k + 1, corr_tol=12.0, max_corr=1)
                    else:
                        self.turn(tn, 90, False, seg="route_turn", route=rid, leg=k + 1)
                    self.pause(1.2)
                self.log.event("route_end", route=rid, mode=mode, valid=valid)
                self.pause(1.5, "фіксація кінцевої пози")
                self.return_to_start(label=rid + "_ret")

    # ---- Ж: A→B with a model-planned open-loop arc
    GOTO_TAGS = {"Кінематична (ідентифікація)": "ident", "Фізична (сіра скринька)": "phys", "Нейромережа (MLP)": "mlp",
                 "Гібридна (фізична + MLP)": "hybrid", "Градієнтний бустинг": "boost"}

    def goto_models(self):
        import rover_drive as rd
        import rover_learn as rl
        md = {k: self.o.get(k) for k in ("line_k", "line_u0", "k_delta", "spin_table") if self.o.get(k) is not None}
        out = [(rd.IdentModel.name, rd.IdentModel(md))]
        lz = self.o.get("learn_zip")
        if lz and os.path.exists(lz):
            lm = rl.load_models(lz)
            for name in ("Фізична (сіра скринька)", "Нейромережа (MLP)", "Гібридна (фізична + MLP)", "Градієнтний бустинг"):
                if name in lm:
                    out.append((name, lm[name]))
        else:
            self.say("  ! навчених моделей для цього покриття немає — порівнюється лише кінематична модель. "
                     "Спершу «Е. Датасет» і «Модель і прогноз → Навчити».")
        return out

    def _ff_table(self, name, mdl, u):
        """Steady ω and v of a model vs side difference Δ at command u (feedforward), its coast distance and gain."""
        import rover_learn as rl
        key = (name, round(u, 3))
        if key in self._fft:
            return self._fft[key]
        rows = []
        for i in range(-12, 13):
            dl = 0.9 * u * i / 12.0
            sim = rl.Sim(mdl)
            ws, vs = [], []
            for k in range(22):
                sim.step(u - dl, u + dl)
                if k >= 10:
                    ws.append(sim.st[1])
                    vs.append(sim.st[0])
            rows.append((dl, sum(ws) / len(ws), sum(vs) / len(vs)))
        sim = rl.Sim(mdl)
        for k in range(20):
            sim.step(u, u)
        x0 = sim.x
        for k in range(10):
            sim.step(0.0, 0.0)
        slope = (rows[13][1] - rows[11][1]) / (rows[13][0] - rows[11][0])
        tab = {"rows": rows, "v": rows[12][2], "coast": max(0.0, sim.x - x0),
               "slope": slope if abs(slope) > 0.5 else 5.0}
        self._fft[key] = tab
        return tab

    @staticmethod
    def _ff_inverse(tab, w):
        best = None
        rows = tab["rows"]
        for (d1, w1, _), (d2, w2, _) in zip(rows, rows[1:]):
            if min(w1, w2) <= w <= max(w1, w2) and abs(w2 - w1) > 1e-9:
                dl = d1 + (d2 - d1) * (w - w1) / (w2 - w1)
                if best is None or abs(dl) < abs(best):
                    best = dl
        if best is None:
            best = min(rows, key=lambda r: abs(r[1] - w))[0]
        return best

    GOTO_W_MAX = math.radians(40.0)      # turn-rate demand limit: stays below the odometry «spin» threshold (60 °/s)
    GOTO_SLEW = 0.012                     # max change of the side difference per control step (50 Hz)

    def _goto_fused(self, seg, name, mdl, tgt, u, T_plan, **meta):
        """Model + gyro + LiDAR: pure pursuit towards the target from the live LiDAR odometry; the model gives the side
        difference for the wanted turn rate (feedforward), the gyro corrects the rate, and the model's coast decides
        when to cut the motors.
        v2.10.1 safeguards (MLP trials 6/14 of 02.12): the gyro-loop gain no longer follows the model's own slope
        (a learned model can be flat near Δ=0 -> gain ×5 -> bang-bang ±0.18 at 80–90 °/s), the turn-rate demand and
        the rate of change of Δ are limited, and the motion is cut by dead reckoning if the LiDAR stop does not come
        (overrun) or the yaw keeps oscillating."""
        tab = self._ff_table(name, mdl, u)
        v = max(0.03, tab["v"])
        lim = 0.9 * u
        kref = max(1.0, float(self.k_delta or 3.0))
        slope_fb = min(2.0 * kref, max(0.6 * kref, abs(tab["slope"])))
        x0, y0 = self.pose[0], self.pose[1]
        dist = math.hypot(tgt[0] - x0, tgt[1] - y0)
        st = {"odo": None, "t1": None, "gz_at": None, "end": None, "D": None, "vm": None, "prev": None,
              "dl": 0.0, "s_dr": 0.0, "tp": None, "osc": 0.0}
        coast = max(0.0, tab["coast"] + getattr(self, "coast_add", 0.0))

        st["dtl"], st["gap"] = 0.05, 0.0

        def ctl(t, h):
            if st["tp"] is not None:
                gap = t - st["tp"]
                st["gap"], st["last_gap"] = max(st["gap"], gap), gap
                st["dtl"] = 0.8 * st["dtl"] + 0.2 * min(0.3, gap)       # control-loop period (EMA)
            dt = 0.02 if st["tp"] is None else max(0.0, min(1.0, t - st["tp"]))
            st["tp"] = t
            gz = self._gz_now()
            st["osc"] = st["osc"] + dt if abs(gz) > 55.0 else max(0.0, st["osc"] - 0.5 * dt)
            vv = st["vm"] if (st["vm"] is not None and t > 0.8) else v
            st["s_dr"] += vv * dt                       # dead-reckoned path length (does not depend on the LiDAR)
            if st["s_dr"] > 1.3 * dist + 0.08:
                st["end"] = "overrun"
                return None
            if st["osc"] > 0.6:
                st["end"] = "oscillation"
                return None
            o, th_est = self.fused_heading(st)
            if o is None:
                if t > 1.0:
                    st["end"] = "no_lidar"
                    return None
                return (u, u)
            if st["prev"] is not None and st["prev"][3] != o[3] and o[3] - st["prev"][3] > 0.03:
                vi = math.hypot(o[0] - st["prev"][0], o[1] - st["prev"][1]) / (o[3] - st["prev"][3])
                st["vm"] = vi if st["vm"] is None else 0.6 * st["vm"] + 0.4 * vi       # measured speed (LiDAR)
            if st["prev"] is None or st["prev"][3] != o[3]:
                st["prev"] = o
            c, s_ = math.cos(math.radians(th_est + self.fwd)), math.sin(math.radians(th_est + self.fwd))
            rx, ry = tgt[0] - o[0], tgt[1] - o[1]
            bx, by = c * rx + s_ * ry, -s_ * rx + c * ry
            bx -= vv * max(0.0, now() - st["t1"])          # travel since the scan (measured speed)
            st["D"] = math.hypot(bx, by)
            # v2.10.2: + half a control period of travel — the command is held until the next call
            if bx <= coast * (vv / v if v > 0 else 1.0) + vv * (0.04 + 0.5 * st["dtl"]) or st["D"] < 0.02:
                st["end"] = "arrived"
                return None
            w_des = v * 2.0 * by / max(1e-3, bx * bx + by * by)
            w_des = max(-self.GOTO_W_MAX, min(self.GOTO_W_MAX, w_des))
            dl = self._ff_inverse(tab, w_des) + 0.5 * (w_des - math.radians(gz)) / slope_fb
            dl = max(-lim, min(lim, dl))
            dl = max(st["dl"] - self.GOTO_SLEW, min(st["dl"] + self.GOTO_SLEW, dl))
            st["dl"] = dl
            return (u - dl, u + dl)

        res = self.motion(seg, T_plan * 1.8 + 2.0, ctl, True, "goto", model=name, method="fused", target=list(tgt),
                          expect_m=round(dist, 3), expect_deg=60, coast_m=round(tab["coast"], 4), v_model=round(v, 4),
                          slope=round(tab["slope"], 3), slope_fb=round(slope_fb, 3),
                          coast_add=round(getattr(self, "coast_add", 0.0), 4), **meta)
        res["end"] = st["end"] or "time"
        res["loop_gap_s"] = round(st["gap"], 3)
        res["hold_s"] = round(st.get("last_gap", 0.0), 3)     # how long the last command ran before the stop
        if st.get("spin_n"):
            res["odo_spin"] = st["spin_n"]
        if res["end"] != "arrived":
            self.say("    ! зупинка не за LiDAR: %s%s" % (
                {"overrun": "проїхано на 30 % більше за відстань до цілі (LiDAR-зупинка не спрацювала)",
                 "oscillation": "розгойдування курсу > 55 °/с", "no_lidar": "немає LiDAR-одометрії",
                 "time": "вичерпано час"}.get(res["end"], res["end"]),
                ", одометрія в режимі розвороту %d скан." % st["spin_n"] if st.get("spin_n") else ""))
        return res

    def test_goto(self, reps=1, u=0.2):
        """Every model drives to each target twice: open loop (the model plans an arc, no correction) and with
        correction (model + gyro + LiDAR). The LiDAR measures where the rover stopped."""
        import rover_learn as rl
        models = self.goto_models()
        self._fft = {}
        fs = self.space
        D = round(max(0.4, min(0.9, fs["front"] - 0.45)), 2)
        lat = round(max(0.12, min(0.35, 0.45 * D, fs["left"] - 0.35, fs["right"] - 0.35)), 2)
        targets = [(D, 0.0), (round(0.85 * D, 2), lat), (round(0.85 * D, 2), -lat)]
        self.coast_add = float(self.o.get("coast_add") or 0.0)
        if self.o.get("fast"):           # the main comparison: identification model vs learned hybrid, 2 targets
            models = [(n, m) for n, m in models if self.GOTO_TAGS.get(n) in ("ident", "hybrid")] or models
            targets = targets[:2]
        if self.o.get("short"):
            reps, targets = 1, targets[1:2]
        self.say("Цілі (м, від старту): %s; моделі: %s; методи: без корекції / модель + гіроскоп + LiDAR" % (
            targets, ", ".join(n for n, _ in models)))
        self.log.event("goto_params", targets=targets, models=[n for n, _ in models], u=u, reps=reps,
                       methods=["open", "fused"])
        trial = 0
        for rep in range(reps):
            for ti, (tx, ty) in enumerate(targets):
                k = (rep + ti) % len(models)
                order = models[k:] + models[:k]
                for mi, (name, mdl) in enumerate(order):
                    meths = ("open", "fused") if (mi + ti + rep) % 2 == 0 else ("fused", "open")
                    for method in meths:
                        trial += 1
                        m0 = self.localize()
                        if m0 is None or math.hypot(self.pose[0], self.pose[1]) > 0.06 or abs(self.pose[2]) > 6:
                            self.return_to_start(tol=0.05, label="goto_pre%d" % trial)
                            m0 = self.localize()
                        self.pause(1.0)
                        rl.set_voltage(mdl, self.battery())
                        x0, y0, th0 = self.pose
                        th0 = th0 + self.fwd                                    # motion direction
                        c, s_ = math.cos(math.radians(-th0)), math.sin(math.radians(-th0))
                        rx_, ry_ = tx - x0, ty - y0                               # target in the current rover frame
                        tgt = (c * rx_ - s_ * ry_, s_ * rx_ + c * ry_)
                        t_a = time.time()
                        dl, steps, pend = plan_arc(mdl, tgt, u)
                        plan_s = time.time() - t_a
                        cth, sth = math.cos(math.radians(th0)), math.sin(math.radians(th0))
                        pred_abs = (x0 + cth * pend[0] - sth * pend[1], y0 + sth * pend[0] + cth * pend[1])
                        tag = self.GOTO_TAGS.get(name, "m")
                        seg = "goto_%s_%s_t%d_r%d" % (tag, "o" if method == "open" else "f", ti + 1, rep + 1)
                        T = steps * rl.DT
                        if method == "open":
                            self.say("  [%d] %s, без корекції → (%.2f, %.2f): Δ=%.3f, %.1f с, прогноз (%.2f, %.2f)" % (
                                trial, name, tx, ty, dl, T, pred_abs[0], pred_abs[1]))
                        else:
                            self.say("  [%d] %s, модель + гіроскоп + LiDAR → (%.2f, %.2f)" % (trial, name, tx, ty))
                        self.log.event("goto_start", seg=seg, model=name, method=method, target=[tx, ty],
                                       start=[round(x0, 4), round(y0, 4), round(th0, 2)], dl=round(dl, 4), steps=steps,
                                       pred=[round(pred_abs[0], 4), round(pred_abs[1], 4)] if method == "open" else None,
                                       plan_s=round(plan_s, 2), batt=self.battery(),
                                       coast_add=round(getattr(self, "coast_add", 0.0), 4) if method == "fused" else None)
                        if method == "open":
                            def ctl(t, h, T=T, dl=dl):
                                if t >= T:
                                    return None
                                return (u - dl, u + dl)
                            res = self.motion(seg, T + 1.0, ctl, True, "goto", model=name, method="open", target=[tx, ty],
                                              dl=round(dl, 4), expect_m=round(math.hypot(*tgt), 3), expect_deg=60)
                        else:
                            res = self._goto_fused(seg, name, mdl, (tx, ty), u, T)
                        self.pause(1.2)
                        m1 = self.localize()
                        if m1 is not None and m1["quality"] >= 0.5:
                            ex, ey = self.pose[0], self.pose[1]
                            err = math.hypot(ex - tx, ey - ty)
                            if method == "fused" and not res.get("early") and res.get("end") == "arrived" and \
                                    (res.get("hold_s") or 0.0) <= 0.4 and \
                                    abs(((ex - tx) * (tx - x0) + (ey - ty) * (ty - y0)) / (math.hypot(tx - x0, ty - y0) or 1.0)) <= 0.15:
                                # v2.10.1: only normal LiDAR stops within ±15 cm adapt the coast (one runaway trial
                                # used to push the correction to its limit and spoil the next trial)
                                # along-track overshoot (+) / shortfall (−) -> the stop is moved by 60 % of it next time
                                L_ = math.hypot(tx - x0, ty - y0) or 1.0
                                e_al = ((ex - tx) * (tx - x0) + (ey - ty) * (ty - y0)) / L_
                                old = getattr(self, "coast_add", 0.0)
                                self.coast_add = max(-0.05, min(0.25, old + 0.6 * e_al))
                                self.log.event("coast_adapt", seg=seg, along_m=round(e_al, 4), old=round(old, 4),
                                               new=round(self.coast_add, 4))
                            perr = math.hypot(ex - pred_abs[0], ey - pred_abs[1]) if method == "open" else None
                            self.say("      фактично (%.2f, %.2f): до цілі %.1f см%s%s" % (
                                ex, ey, 100 * err, ", від прогнозу моделі %.1f см" % (100 * perr) if perr is not None else "",
                                "  (зупинено: %s)" % res["early"] if res.get("early") else ""))
                            self.log.event("goto_end", seg=seg, model=name, method=method, target=[tx, ty],
                                           end=[round(ex, 4), round(ey, 4), round(self.pose[2], 2)], err=round(err, 4),
                                           pred_err=round(perr, 4) if perr is not None else None,
                                           q=round(m1["quality"], 3), early=res.get("early"), stop=res.get("end"),
                                           loop_gap_s=res.get("loop_gap_s"), hold_s=res.get("hold_s"), coast_next=round(getattr(self, "coast_add", 0.0), 4))
                        else:
                            self.log.event("goto_end", seg=seg, model=name, method=method, target=[tx, ty], end=None,
                                           early=res.get("early"), stop=res.get("end"))
                        self.return_to_start(tol=0.05, label=seg + "_ret")

    # ---- З: ground truth with tape marks --------------------------------------------------------
    def _emu_rel(self):
        emu = getattr(self.r, "emu", None)
        if emu is None or getattr(self, "_emu_ref", None) is None:
            return None
        with emu.lock:
            x, y, th = emu._lidar_pose()
        x0, y0, th0 = self._emu_ref
        c, s_ = math.cos(-th0), math.sin(-th0)
        return [round(c * (x - x0) - s_ * (y - y0), 4), round(s_ * (x - x0) + c * (y - y0), 4),
                round(math.degrees(wrap180_rad(th - th0)), 2)]

    def _mark(self, idx, total):
        self.pause(0.8)
        ok = self.ui.ask("mark", "Мітка %d з %d: наклейте шматок скотчу на підлогу впритул до СЕРЕДИНИ ПЕРЕДНЬОГО БАМПЕРА "
                                 "(або проведіть олівцем риску по краю бампера на скотчі). Підпишіть номер %d. Відійдіть від "
                                 "ровера на 1 м і натисніть «Мітку поставлено»." % (idx, total - 1, idx))
        if not ok:
            self.log.event("mark", idx=idx, skipped=True)
            self.say("    мітку %d пропущено" % idx)
            return
        self.r.wait(3.0, "людина відходить від ровера")
        op = self.odo_pose(1.5)
        m = self.localize()
        good = m is not None and m["quality"] >= 0.5
        ev = {"idx": idx, "static": [round(self.pose[0], 4), round(self.pose[1], 4), round(self.pose[2], 2)] if good else None,
              "q": round(m["quality"], 3) if m else None,
              "odom": [round(op[0], 4), round(op[1], 4), round(op[2], 2)] if op else None,
              "dr": [round(self.dr[0], 4), round(self.dr[1], 4), round(wrap180(self.dr[2]), 2)], "batt": self.battery()}
        tr = self._emu_rel()
        if tr:
            ev["emu_truth"] = tr
        self.log.event("mark", **ev)
        self.say("    мітка %d: LiDAR (%.2f, %.2f) м%s" % (idx, self.pose[0], self.pose[1], "" if good else " — НЕ впізнано"))

    def test_marks(self, u=0.15):
        """Independent check of the measurements with a tape. Marks: 0 = start, 1..3 = stops, 4 = after the return.
        Three estimates of every stop are logged: static LiDAR fix (the measurement used in all tests), the live LiDAR
        odometry (not re-synced during this test, so its drift accumulates) and dead reckoning (gyro + speed model)."""
        fs = self.space
        a = round(max(0.5, min(1.0, fs["front"] - 0.45)), 2)
        b = round(max(0.3, min(0.6, fs["left"] - 0.40)), 2)
        pts = [(a, 0.0), (a, b), (round(0.35 * a, 2), b)]
        self.odo_sync_on = False
        self.say("Точки зупинок (м від старту): %s" % pts)
        self.log.event("marks_params", points=pts, u=u, pairs=MARK_PAIRS, fwd_deg=self.fwd)
        total = len(pts) + 2
        self._mark(0, total)
        for i, (px, py) in enumerate(pts, 1):
            self.goto_point("marks_p%d" % i, px, py, u, seg="move", point=i)
            self._mark(i, total)
        self.return_to_start(tol=0.05, label="marks_ret", align=True)
        self._mark(len(pts) + 1, total)
        self.odo_sync_on = True

    # ---- E: dataset episodes ---------------------------------------------------------------
    def test_dataset(self, episodes=16, ep_len=12.0, seed=None):
        if self.o.get("fast"):
            episodes, ep_len = 12, 15.0         # 180 s of motion (on the 01.12 data 3 min gave ~the accuracy of 13 min)
        if self.o.get("short"):
            episodes, ep_len = 2, 8.0
        rng = random.Random(seed if seed is not None else int(time.time()))
        Rmax = max(0.30, min(1.0, min(self.space.values()) - 0.40))
        self.say("Радіус зони епізодів: %.2f м; найбільша команда руху %.2f" % (Rmax, max(0.22, min(0.40, 0.22 + 0.45 * (Rmax - 0.35)))))
        for ep in range(episodes):
            self.pause(1.5, "фіксація стартової пози")
            self.log.event("episode_start", ep=ep + 1, radius=Rmax)
            t_ep = 0.0
            k = 0
            while t_ep < ep_len:
                r = math.hypot(self.pose[0], self.pose[1])
                kind = rng.random()
                dur = rng.uniform(0.3, 1.5)
                if r > 0.7 * Rmax:                       # steer back toward the centre
                    bearing = math.degrees(math.atan2(-self.pose[1], -self.pose[0]))
                    err = wrap180(bearing - self.pose[2])
                    if abs(err) > 25:
                        L, R = (-0.30, 0.30) if err > 0 else (0.30, -0.30)
                        dur = min(1.2, abs(err) / max(30.0, spin_omega(0.30)))
                    else:
                        L = R = 0.15
                elif kind < 0.25:                        # in-place turn (low values too: slippery floors spin at 0.1)
                    uu = rng.uniform(0.12, 0.45) * rng.choice((-1, 1))
                    L, R = -uu, uu
                elif kind < 0.35:                        # stop
                    L = R = 0.0
                else:                                    # forward/backward with random side difference
                    # v2.8: up to 0.40 when there is room (manual driving now goes faster); shorter at high speed
                    # v2.9.3: the top speed grows smoothly with the room; fast commands are shorter so that the
                    # travel of one command stays within ~0.6 of the zone radius
                    top = max(0.22, min(0.40, 0.22 + 0.45 * (Rmax - 0.35)))
                    ua = rng.uniform(0.06, top) * rng.choice((1, 1, -1))
                    dl = rng.uniform(-0.12, 0.12) * (1.0 + abs(ua))
                    L, R = ua - dl, ua + dl
                    v_ = max(0.05, abs(line_v(ua)))
                    dur = max(0.3, min(dur, 0.6 * Rmax / v_))
                k += 1
                lin = L * R > 0
                self.motion("ep%02d_c%02d" % (ep + 1, k), dur, lambda t, h, L=L, R=R: (L, R), lin, "episode",
                            episode=ep + 1, L=round(L, 3), R=round(R, 3))
                t_ep += dur + 0.8
            self.log.event("episode_end", ep=ep + 1)
            self.pause(1.2)
            if self.o.get("fast") and ep < episodes - 1:
                m_ = self.localize()                 # fast: go back to the centre only when far from it
                if m_ is not None and m_["quality"] >= 0.5 and math.hypot(self.pose[0], self.pose[1]) < 0.45 * Rmax:
                    continue
            self.return_to_start(label="ep%02d_ret" % (ep + 1), align=False)


def run_mode(run, plan, opts):
    """Entry from rover_core.run_session for the v2.5 test modes."""
    mode = plan["mode"]
    T = Tests(run, plan, opts)
    holder = {}

    def prep():
        holder["v"] = T.prepare(mode)
    run.run_stage("prepare", prep)
    verdict, lack = holder["v"]
    fs = T.space
    req = REQUIRE[mode]
    msg = ("Вільно (м): спереду %.2f, ззаду %.2f, ліворуч %.2f, праворуч %.2f. Потрібно мінімум: спереду %.2f, ззаду %.2f, "
           "ліворуч %.2f, праворуч %.2f." % (fs["front"], fs["back"], fs["left"], fs["right"],
                                             req["front"], req["back"], req["left"], req["right"]))
    if verdict == "insufficient":
        raise Abort("недостатньо місця для тесту «%s». %s Перемістіть ровер або звільніть зону." % (TEST_INFO[mode][0], msg))
    prompt = "%s — %s %s %s Тримайте поруч кнопку СТОП." % (
        TEST_INFO[mode][0], TEST_INFO[mode][1], msg,
        "Площа менша за комфортну — параметри буде зменшено." if verdict == "reduced" else "Площі достатньо.")
    fn = {"arcs": T.test_arcs, "heading": T.test_heading, "turns": T.test_turns, "route": T.test_route,
          "dataset": T.test_dataset, "goto": T.test_goto, "marks": T.test_marks}[mode]
    if mode in ("heading", "route", "goto", "marks"):
        T.odo_on()
    try:
        if run.run_stage(mode, fn, prompt=prompt):
            if mode != "marks":
                run.run_stage("return", lambda: T.return_to_start(label="final"))
    finally:
        T.odo_off()
        T.m.poll_hz = 0.0
