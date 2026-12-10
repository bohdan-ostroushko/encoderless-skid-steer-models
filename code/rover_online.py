# -*- coding: utf-8 -*-
"""
WAVE ROVER — довчання під час вільної їзди (v2.10).

Поки ровер їздить вручну, за точками або картографує (і LiDAR-одометрія працює), програма:
  1) записує епізоди руху у форматі датасету (крок 0,1 с: x, y, курс з LiDAR, v, ω з гіроскопа, команди, напруга)
     у results/freedrive_<час>/episodes.jsonl — вони додаються до навчання моделей прогнозу цього покриття;
  2) на ходу оцінює параметри моделі покриття з усталених ділянок руху (команда незмінна ≥ 0,6 с):
     швидкість розвороту на місці за рівнями команди і напрямками, швидкість прямого руху, k_Δ при русі дугою;
  3) порівнює оцінки з моделлю покриття: якщо вони стабільно відрізняються (> 5 %), обережно підтягує модель
     (не більше ніж наполовину різниці, не частіше ніж раз на хвилину) — у сесії швидкість розвороту
     падала на 6–17 % за 10–16 хв (аналіз даних 25.11 і 01.12), тож модель на початку сесії «старіє»;
  4) порівнює оцінки з моделями всіх покриттів — підказка, якщо рухи більше схожі на інше покриття.
"""
import json
import math
import threading
import time
from pathlib import Path

import rover_core as core

DT = 0.1
STEADY_S = 0.6          # a command held this long gives a steady-state sample
MIN_EP_S = 6.0          # shorter episodes are not useful for the prediction horizons of the models
MAX_EP_S = 30.0
IDLE_END_S = 1.5        # no command this long ends an episode
FORGET = 0.97           # per steady sample in a bin: ~33 samples of memory
APPLY_EVERY_S = 60.0
APPLY_SHARE = 0.5       # move the model at most half-way to the online estimate per application
MIN_BIN_N = 5


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def _interp(tbl, u):
    if not tbl:
        return None
    tbl = sorted(tbl)
    if u <= tbl[0][0]:
        return tbl[0][1] if u >= tbl[0][0] - 1e-9 else 0.0
    for (u1, w1), (u2, w2) in zip(tbl, tbl[1:]):
        if u <= u2:
            return w1 + (w2 - w1) * (u - u1) / max(1e-9, u2 - u1)
    return tbl[-1][1]


class Bins:
    """Exponentially forgetting means per key."""

    def __init__(self):
        self.d = {}

    def add(self, key, val):
        m, w, n = self.d.get(key, (0.0, 0.0, 0))
        w = w * FORGET + 1.0
        m = m + (val - m) / w
        self.d[key] = (m, w, n + 1)

    def items(self, min_n=MIN_BIN_N):
        return sorted((k, m, n) for k, (m, w, n) in self.d.items() if n >= min_n)

    def to_json(self):
        return {"%s" % (k,): [round(m, 4), round(w, 2), n] for k, (m, w, n) in self.d.items()}


class OnlineIdent:
    """Steady-state estimates from free driving."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.spin = Bins()        # key (u bin, dir) -> |ω| deg/s
        self.line = Bins()        # key (u bin, dir) -> |v| m/s
        self.arc = Bins()         # key |ū| bin -> k_Δ rad/s per unit
        self.samples = 0
        self.t0 = time.time()

    @staticmethod
    def ubin(u, step=0.02):
        return round(round(abs(u) / step) * step, 3)

    def add(self, L, R, v, w_rad):
        """One steady sample: command (L, R), body speed v (m/s, LiDAR), turn rate (rad/s, gyro)."""
        self.samples += 1
        if L * R < 0 and abs(abs(L) - abs(R)) < 0.02:
            u = 0.5 * (abs(L) + abs(R))
            d = 1 if R > 0 else -1
            self.spin.add((self.ubin(u), d), max(0.0, math.degrees(w_rad) * d))
        elif L * R > 0 and abs(R - L) < 0.01 and abs(w_rad) < math.radians(15):
            u = 0.5 * (L + R)
            self.line.add((self.ubin(u), 1 if u > 0 else -1), abs(v))
        elif L * R > 0 and abs(R - L) >= 0.04:
            ub = 0.5 * (L + R)
            dl = 0.5 * (R - L)
            k = w_rad / dl * (1 if ub > 0 else -1)
            if 0.3 < k < 40:
                self.arc.add(self.ubin(ub, 0.05), k)

    # ---- derived model --------------------------------------------------------------
    def spin_table(self):
        acc = {}
        for (u, d), m, n in self.spin.items():
            acc.setdefault(u, []).append(m)
        if len(acc) < 3:
            return None
        tbl, top = [], 0.0
        for u in sorted(acc):
            top = max(top, sum(acc[u]) / len(acc[u]))
            tbl.append([u, round(top, 1)])
        return tbl

    def line_fit(self):
        pts = [(u, m, n) for (u, d), m, n in self.line.items(3)]
        if len({p[0] for p in pts}) < 2:
            return None
        sw = sum(n for _, _, n in pts)
        mu = sum(u * n for u, _, n in pts) / sw
        mv = sum(v * n for _, v, n in pts) / sw
        num = sum(n * (u - mu) * (v - mv) for u, v, n in pts)
        den = sum(n * (u - mu) ** 2 for u, _, n in pts)
        if den <= 1e-9:
            return None
        k = num / den
        u0 = mu - mv / k if k > 0 else None
        if not (0.5 <= k <= 4.0) or u0 is None or not (-0.05 <= u0 <= 0.2):
            return None
        return {"line_k": round(k, 3), "line_u0": round(max(0.0, u0), 4)}

    def kd_table(self):
        it = self.arc.items(3)
        return [[u, round(m, 3)] for u, m, n in it] if it else None

    def ratio_to(self, md):
        """Online / model turn rate on common command levels (mean ratio, number of levels)."""
        tbl = md.get("spin_table") if md else None
        if not tbl:
            return None, 0
        r = []
        acc = {}
        for (u, d), m, n in self.spin.items():
            acc.setdefault(u, []).append(m)
        for u, ms in acc.items():
            w = _interp(tbl, u)
            if w and w > 20 and sum(ms) / len(ms) > 5:
                r.append(sum(ms) / len(ms) / w)
        if not r:
            return None, 0
        return sum(r) / len(r), len(r)

    def state(self):
        return {"samples": self.samples, "spin_table": self.spin_table(), "line": self.line_fit(),
                "k_delta_table": self.kd_table(), "spin_bins": len(self.spin.items()), "line_bins": len(self.line.items(3)),
                "arc_bins": len(self.arc.items(3))}


class FreeDriveLearner:
    """Runs in the web service: records episodes and feeds OnlineIdent while the rover drives outside tests."""

    def __init__(self, ctl, results_dir):
        self.ctl = ctl
        self.R = Path(results_dir)
        self.ident = OnlineIdent()
        self.surface = None
        self.rec = []                 # (t, L, R, gz_dps) from DriveController.step (50 Hz)
        self.lock = threading.Lock()
        self.poses = []               # (t_scan, x, y, th) of the current episode
        self.ep_t0 = None
        self.last_cmd_t = None
        self.session = None           # folder of the present free-drive session
        self.n_eps = 0
        self.rows_total = 0
        self.last_apply = 0.0
        self.applied = []
        self.hint = None
        self.running = True
        self._icp0 = None
        self.retrain_msg = None
        self._last_retrain_chk = 0.0
        threading.Thread(target=self._loop, daemon=True).start()

    # ---- feed from the drive controller (50 Hz) ----------------------------------------
    def feed(self, L, R, gz):
        if not self.running:
            return
        with self.lock:
            self.rec.append((core.now(), L, R, gz))
            if len(self.rec) > 3000:
                self.rec = self.rec[-2000:]

    # ---- main loop (10 Hz) ------------------------------------------------------------------
    def enabled(self):
        return bool(self.ctl.conf.get("online_learn", True))

    def _loop(self):
        last_t1 = None
        while self.running:
            time.sleep(0.05)
            try:
                self._maybe_retrain()
            except Exception as e:
                self.ctl.error("freedrive_retrain", e)
            try:
                c = self.ctl
                od = c.odom
                if c.test_running or not od.running or not self.enabled():
                    self._end_episode()
                    continue
                if c.surface() != self.surface:
                    self._end_episode()
                    self._close_session()
                    self.surface = c.surface()
                    self.ident.reset()
                    self.hint = None
                t1 = od.last_t1
                if t1 is None or t1 == last_t1:
                    continue
                last_t1 = t1
                with od.lock:
                    pose = tuple(od.pose)
                    st = od.stats
                    icp_ok = st.get("icp", 0), st.get("gyro", 0)
                moving = abs(c.drive.L) > 1e-3 or abs(c.drive.R) > 1e-3
                tn = core.now()
                if moving:
                    self.last_cmd_t = tn
                if self.ep_t0 is None:
                    if moving:
                        self.ep_t0 = t1
                        self.poses = [(t1, pose[0], pose[1], pose[2])]
                        self._icp0 = icp_ok
                    continue
                self.poses.append((t1, pose[0], pose[1], pose[2]))
                if (self.last_cmd_t is not None and tn - self.last_cmd_t > IDLE_END_S) or t1 - self.ep_t0 > MAX_EP_S:
                    self._end_episode(icp_ok)
                self._maybe_apply()
            except Exception as e:
                self.ctl.error("freedrive", e)
                self._end_episode()
                time.sleep(1.0)

    # ---- episodes ---------------------------------------------------------------------------
    def _end_episode(self, icp_now=None):
        if icp_now is None and self.ep_t0 is not None:
            st = self.ctl.odom.stats
            icp_now = (st.get("icp", 0), st.get("gyro", 0))
        poses, t0 = self.poses, self.ep_t0
        self.poses, self.ep_t0 = [], None
        if not poses or t0 is None or poses[-1][0] - poses[0][0] < MIN_EP_S:
            return
        with self.lock:
            rec = [r for r in self.rec if poses[0][0] - 0.2 <= r[0] <= poses[-1][0] + 0.2]
        if len(rec) < 20:
            return
        share = None
        if icp_now and getattr(self, "_icp0", None):
            di = icp_now[0] - self._icp0[0]
            dg = icp_now[1] - self._icp0[1]
            share = di / float(max(1, di + dg))
        rows = self._resample(poses, rec)
        if len(rows) < int(MIN_EP_S / DT):
            return
        self._steady_samples(rows)
        if share is not None and share < 0.6:
            return                                        # odometry mostly from the gyro: not for training
        self._save(rows, share)

    def _resample(self, poses, rec):
        T0, T1 = poses[0][0], poses[-1][0]
        n = int((T1 - T0) / DT)

        def interp(seq, t, idx):
            for k in range(1, len(seq)):
                if seq[k][0] >= t:
                    a, b = seq[k - 1], seq[k]
                    f = (t - a[0]) / max(1e-6, b[0] - a[0])
                    if idx == 3:                              # heading: interpolate on the circle
                        return a[3] + f * _wrap(b[3] - a[3])
                    return a[idx] + f * (b[idx] - a[idx])
            return seq[-1][idx]

        def mean_rec(t0, t1, idx):
            v = [r[idx] for r in rec if t0 <= r[0] < t1 and r[idx] is not None]
            return sum(v) / len(v) if v else None
        V = None
        try:
            V = self.ctl.mcu.value(core.VOLT_NAMES, 5.0) if self.ctl.mcu else None
        except Exception:
            V = None
        rows = []
        for k in range(n + 1):
            t = T0 + k * DT
            rows.append({"t": round(t, 3), "x": interp(poses, t, 1), "y": interp(poses, t, 2), "th": interp(poses, t, 3)})
        for k, r in enumerate(rows):
            a, b = rows[max(0, k - 1)], rows[min(len(rows) - 1, k + 1)]
            dtt = (b["t"] - a["t"]) or DT
            c, s = math.cos(r["th"]), math.sin(r["th"])
            dx, dy = (b["x"] - a["x"]) / dtt, (b["y"] - a["y"]) / dtt
            r["v"] = c * dx + s * dy
            r["vy"] = -s * dx + c * dy
            g = mean_rec(r["t"] - DT / 2, r["t"] + DT / 2, 3)
            r["w"] = math.radians(g) if g is not None else _wrap(b["th"] - a["th"]) / dtt
            r["w_lid"] = _wrap(b["th"] - a["th"]) / dtt
            r["L"] = mean_rec(r["t"], r["t"] + DT, 1) or 0.0
            r["R"] = mean_rec(r["t"], r["t"] + DT, 2) or 0.0
            r["V"] = V
        for r in rows:
            for k_ in ("x", "y", "th", "v", "vy", "w", "w_lid", "L", "R"):
                r[k_] = round(r[k_], 5)
        return rows

    def _steady_samples(self, rows):
        """Steady state = the last 0.6 s: commands within ±0.015 and turn rate within ±5 °/s (with the gyro assist the
        commands move a little, but the pair (mean command, mean rate) is still a point of the steady-state map).
        One sample per 0.3 s at most, so that a long steady stretch does not dominate the bins."""
        n = int(round(STEADY_S / DT))
        last = -1e9
        for k in range(n + 2, len(rows)):
            win = rows[k - n:k]
            Ls, Rs, Ws = [r["L"] for r in win], [r["R"] for r in win], [r["w"] for r in win]
            if max(Ls) - min(Ls) > 0.03 or max(Rs) - min(Rs) > 0.03 or \
                    max(Ws) - min(Ws) > math.radians(10) or rows[k]["t"] - last < 0.3:
                continue
            L, R = sum(Ls) / n, sum(Rs) / n
            if abs(L) < 1e-3 and abs(R) < 1e-3:
                continue
            last = rows[k]["t"]
            self.ident.add(L, R, sum(r["v"] for r in win) / n, sum(Ws) / n)

    def _save(self, rows, share):
        if self.session is None:
            stamp = time.strftime("%Y%m%d_%H%M%S")
            self.session = self.R / ("freedrive_%s" % stamp)
            self.session.mkdir(parents=True, exist_ok=True)
            (self.session / "run_meta.json").write_text(json.dumps(
                {"version": core.VERSION, "started": time.strftime("%Y-%m-%d %H:%M:%S"), "aborted": None,
                 "options": {"mode": "freedrive", "surface": self.surface}}, ensure_ascii=False, indent=1),
                encoding="utf-8")
        self.n_eps += 1
        self.rows_total += len(rows)
        with open(self.session / "episodes.jsonl", "a", encoding="utf-8") as f:
            f.write(json.dumps({"ep": self.n_eps, "lidar_share": round(share, 3) if share is not None else None,
                                "rows": rows}, separators=(",", ":")) + "\n")

    def _close_session(self):
        self.session = None
        self.n_eps = 0

    # ---- model update ------------------------------------------------------------------------
    def suggestion(self):
        md = self.ctl.model()
        st = self.ident.state()
        out = {}
        ratio, nl = self.ident.ratio_to(md)
        if st["spin_table"] and nl >= 3 and ratio is not None and abs(ratio - 1) > 0.05:
            out["spin_table"] = st["spin_table"]
        ln = st["line"]
        if ln and md.get("line_k") and abs(ln["line_k"] / md["line_k"] - 1) > 0.05:
            out.update(ln)
        kt = st["k_delta_table"]
        if kt:
            kd_now = md.get("k_delta")
            kd_on = _interp(kt, 0.15)
            if kd_on and kd_now and abs(kd_on / kd_now - 1) > 0.08:
                out["k_delta_table"] = kt
        return out, ratio, nl

    def apply(self, force=False):
        """Blend the online estimates into the surface model (half-way). Returns the list of changed keys."""
        sug, ratio, nl = self.suggestion()
        if not sug:
            return []
        md = self.ctl.model()
        changed = []
        a = 1.0 if force else APPLY_SHARE
        if "spin_table" in sug:
            old = md.get("spin_table") or []
            new = []
            for u, w in sug["spin_table"]:
                w0 = _interp(old, u) if old else None
                new.append([u, round(w if w0 is None else w0 + a * (w - w0), 1)])
            # keep the model's own points outside the online range (e.g. high commands not driven yet)
            lo, hi = new[0][0], new[-1][0]
            g = 1.0 + a * ((ratio or 1.0) - 1.0)         # outside the driven range: scale by the same ratio
            new = sorted([[p[0], round(p[1] * g, 1)] for p in old if p[0] < lo - 1e-6 or p[0] > hi + 1e-6] + new)
            top = 0.0
            for p in new:                                           # monotonic
                top = max(top, p[1])
                p[1] = top
            md["spin_table"] = new
            changed.append("таблиця повороту (×%.2f)" % ratio if ratio else "таблиця повороту")
        if "line_k" in sug and md.get("line_k"):
            md["line_k"] = round(md["line_k"] + a * (sug["line_k"] - md["line_k"]), 3)
            changed.append("підсилення прямого руху")
        if "k_delta_table" in sug:
            md["k_delta_table"] = sug["k_delta_table"]
            kd_on = _interp(sug["k_delta_table"], 0.15)
            if kd_on and md.get("k_delta"):
                md["k_delta"] = round(md["k_delta"] + a * (kd_on - md["k_delta"]), 3)
            changed.append("k_Δ")
        if changed:
            md["online_updated"] = time.strftime("%Y-%m-%d %H:%M")
            self.ctl.surf_entry()["model"] = md
            self.ctl.save_conf_now()
            if hasattr(self.ctl.drive, "ff_cache"):
                self.ctl.drive.ff_cache = {}
            self.applied = (self.applied + [{"t": time.strftime("%H:%M"), "what": changed}])[-10:]
            self.ctl.log_line("Довчання під час їзди: модель «%s» підтягнуто — %s" % (self.surface, ", ".join(changed)))
        return changed

    def _maybe_apply(self):
        if not self.ctl.conf.get("online_apply", True):
            return
        if time.time() - self.last_apply < APPLY_EVERY_S:
            return
        self.last_apply = time.time()
        self.apply()
        self._match_surfaces()

    RETRAIN_NEW_S = 180.0        # at least 3 min of new free driving since the last training of this surface
    RETRAIN_IDLE_S = 20.0

    def _maybe_retrain(self):
        c = self.ctl
        if time.time() - self._last_retrain_chk < 30.0:
            return
        self._last_retrain_chk = time.time()
        if not c.conf.get("online_retrain", True) or c.test_running or c.learn.get("running"):
            return
        if getattr(c, "explorer", None) and c.explorer.running or getattr(c, "nav", None) and c.nav.running:
            return
        if c.suite.get("running") or c.paper_job.get("running"):
            return
        if time.monotonic() - c.drive.intent.get("time", 0.0) < self.RETRAIN_IDLE_S or c.drive.active:
            return
        lz = c.surf_entry().get("learn")
        since = (self.R / lz).stat().st_mtime if lz and (self.R / lz).exists() else 0.0
        new = freedrive_seconds(self.R, c.surface(), since)
        if new < self.RETRAIN_NEW_S:
            return
        ok, err = c.start_learn("learn", bg=True)
        self.retrain_msg = ("%s: донавчання на %.1f хв нової вільної їзди" % (time.strftime("%H:%M"), new / 60.0)) if ok \
            else ("не вдалося почати донавчання: %s" % err)
        c.log_line("Довчання під час їзди: %s" % self.retrain_msg)

    def _match_surfaces(self):
        """Which stored surface model fits the recent motion best (spin rates)."""
        best = []
        for key, e in (self.ctl.surfaces() or {}).items():
            md = e.get("model") or {}
            r, n = self.ident.ratio_to(md)
            if r is not None and n >= 3:
                best.append((abs(r - 1), e.get("name") or key, r))
        best.sort()
        self.hint = None
        if best:
            cur = self.ctl.surface()
            mine = next((b for b in best if core_skey(b[1]) == core_skey(cur)), None)
            if best[0][1] and core_skey(best[0][1]) != core_skey(cur) and (mine is None or mine[0] - best[0][0] > 0.15):
                self.hint = "Рухи більше схожі на покриття «%s» (розбіжність %d %%), ніж на «%s»%s." % (
                    best[0][1], round(100 * best[0][0]), cur, " (%d %%)" % round(100 * mine[0]) if mine else "")

    def state(self):
        md = self.ctl.model()
        ratio, nl = self.ident.ratio_to(md)
        sug, _, _ = self.suggestion()
        return {"enabled": self.enabled(), "apply": bool(self.ctl.conf.get("online_apply", True)),
                "surface": self.surface, "recording": self.ep_t0 is not None,
                "session": self.session.name if self.session else None, "episodes": self.n_eps,
                "minutes_session": round(self.rows_total * DT / 60.0, 1),
                "minutes_surface": round(freedrive_seconds(self.R, self.ctl.surface()) / 60.0, 1),
                "ident": self.ident.state(), "ratio": round(ratio, 3) if ratio else None, "levels": nl,
                "suggest": sorted(sug.keys()), "applied": self.applied, "hint": self.hint,
                "retrain": bool(self.ctl.conf.get("online_retrain", True)), "retrain_msg": self.retrain_msg}


def core_skey(x):
    return " ".join(str(x or "").split()).strip().lower()


def freedrive_runs(results_dir, surface=None):
    out = []
    for d in sorted(Path(results_dir).glob("freedrive_*")):
        if not (d / "episodes.jsonl").exists():
            continue
        try:
            o = json.loads((d / "run_meta.json").read_text(encoding="utf-8")).get("options") or {}
        except Exception:
            o = {}
        if surface is None or core_skey(o.get("surface")) == core_skey(surface):
            out.append(d)
    return out


_CNT = {}


def _rows_in(p):
    """Usable rows of an episodes.jsonl (cached by size + mtime: the state is polled every second)."""
    st = p.stat()
    key = (str(p), st.st_size, st.st_mtime)
    if key not in _CNT:
        n = 0
        try:
            for line in open(p, encoding="utf-8"):
                j = json.loads(line)
                if (j.get("lidar_share") or 0.0) >= 0.6:
                    n += len(j.get("rows") or [])
        except (OSError, ValueError):
            pass
        _CNT[key] = n
    return _CNT[key]


def freedrive_seconds(results_dir, surface=None, since=0.0):
    """Seconds of recorded free-drive episodes (optionally only in files changed after `since`, epoch s)."""
    n = 0
    for d in freedrive_runs(results_dir, surface):
        p = d / "episodes.jsonl"
        if p.stat().st_mtime < since:
            continue
        n += _rows_in(p)
    return n * DT
