#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
WAVE ROVER — моделі прогнозу руху за даними (v2.7).

  1) LiDAR-одометрія: траєкторія (x, y, θ) для кожного скану під час руху. ICP «точка-точка» між сканами,
     спотворення скану під час руху компенсується за гіроскопом, курс між сканами — з гіроскопа.
  2) Набір прикладів з кроком 0,1 с: стан (v, ω), команди бортів з історією → стан на наступному кроці.
  3) Моделі: фізична (сіра скринька, параметри підбираються на навчальних даних), лінійна ARX,
     нейронна мережа (MLP), гібридна (фізична + MLP на залишках).
  4) Перевірка на епізодах, яких модель не бачила: похибка одного кроку і прогнозу траєкторії на 0,5 / 1 / 2 с.
  5) Звіт report.md + графіки SVG + ваги моделей JSON, архів у results/ (видно на сторінці «Результати»).

Працює на Raspberry Pi без сторонніх бібліотек; якщо встановлено numpy — навчання нейромережі в рази швидше.

  python3 rover_learn.py                    усі результати тестів «Е. Датасет» з папки results/
  python3 rover_learn.py DIR_OR_ZIP ...     вказані результати
  python3 rover_learn.py --odom-check DIR   перевірка LiDAR-одометрії на будь-якому тесті з рухом
"""
import argparse
import gzip
import json
import math
import os
import random
import sys
import time
import zipfile
from pathlib import Path

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rover_analysis as ra  # noqa: E402

try:
    import numpy as np        # optional
except Exception:             # pragma: no cover
    np = None

HERE = Path(__file__).resolve().parent
DT = 0.1                      # model step, s (LiDAR rate)
HIST = 5                      # command history, steps (0.5 s)
HORIZONS = (5, 10, 20, 50)    # 0.5, 1, 2, 5 s
VREF = 12.0                   # battery voltage the commands are normalised to (motor voltage = command × battery)
H_NAMES = {5: "0,5 с", 10: "1 с", 20: "2 с", 30: "3 с", 50: "5 с"}


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# ============================================================================
#  Timeline helpers
# ============================================================================
class Series:
    """Piecewise-linear (or step) time series with fast monotone lookup."""

    def __init__(self, ts, vs, step=False):
        self.t, self.v, self.step = ts, vs, step

    def at(self, t):
        ts = self.t
        if not ts:
            return 0.0
        lo, hi = 0, len(ts) - 1
        if t <= ts[0]:
            return self.v[0]
        if t >= ts[hi]:
            return self.v[hi]
        while hi - lo > 1:
            mid = (lo + hi) // 2
            if ts[mid] <= t:
                lo = mid
            else:
                hi = mid
        if self.step:
            return self.v[lo]
        f = (t - ts[lo]) / (ts[hi] - ts[lo] or 1e-9)
        return self.v[lo] + f * (self.v[hi] - self.v[lo])

    def mean(self, a, b, n=10):
        return sum(self.at(a + (b - a) * (i + 0.5) / n) for i in range(n)) / n


def build_series(events, rx, tx):
    bias = 0.0
    for e in events:
        if e.get("kind") == "prepare" and e.get("gz_bias") is not None:
            bias = float(e["gz_bias"])
    gz = [(t, float(o["gz"]) - bias) for t, o in rx if o.get("T") == 1002 and o.get("gz") is not None]
    cmds = [(t, float(o.get("L", 0.0)), float(o.get("R", 0.0))) for t, o in tx if o.get("T") == 1]
    volt = []
    for t, o in rx:
        if o.get("T") == 1001:
            v = o.get("v", o.get("voltage"))
            if isinstance(v, (int, float)) and 6.0 < v < 20.0:
                volt.append((t, float(v)))
    # heading by trapezoid integration of gz (deg/s -> rad)
    th, hs, ts = 0.0, [], []
    for i, (t, w) in enumerate(gz):
        if i:
            th += math.radians(0.5 * (w + gz[i - 1][1]) * (t - gz[i - 1][0]))
        ts.append(t)
        hs.append(th)
    return {"bias": bias,
            "gz": Series([t for t, _ in gz], [w for _, w in gz]),
            "head": Series(ts, hs),
            "L": Series([t for t, _, _ in cmds], [l_ for _, l_, _ in cmds], step=True),
            "R": Series([t for t, _, _ in cmds], [r_ for _, _, r_ in cmds], step=True),
            "V": Series([t for t, _ in volt], [v for _, v in volt]) if len(volt) >= 2 else None}


# ============================================================================
#  LiDAR odometry
# ============================================================================
def deskew(sc, S, v_body):
    """Points of one scan expressed in the rover frame at the scan end time t1.
    Rotation during the sweep from the gyro, translation from the current velocity estimate."""
    a, d = sc["a"], sc["d"]
    n = len(a)
    t0, t1 = sc["t0"], sc["t1"]
    h1 = S["head"].at(t1)
    vx, vy = v_body
    out = []
    for i in range(n):
        if d[i] <= 0:
            continue
        r = d[i] / 1000.0
        if r < 0.16 or r > 10.0:
            continue
        ang = -math.radians(a[i])
        px, py = r * math.cos(ang), r * math.sin(ang)
        tau = t0 + (t1 - t0) * (i / max(1, n - 1))
        phi = S["head"].at(tau) - h1          # frame(τ) relative to frame(t1), rotation
        dt = t1 - tau
        c, s = math.cos(phi), math.sin(phi)
        out.append((c * px - s * py - vx * dt, s * px + c * py - vy * dt))
    return out


class Grid:
    def __init__(self, pts, cell=0.12):
        self.cell = cell
        self.g = {}
        for p in pts:
            self.g.setdefault((math.floor(p[0] / cell), math.floor(p[1] / cell)), []).append(p)

    def nearest(self, x, y, maxd):
        c = self.cell
        ix, iy = math.floor(x / c), math.floor(y / c)
        best, bd = None, maxd * maxd
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for q in self.g.get((ix + dx, iy + dy), ()):
                    dd = (q[0] - x) ** 2 + (q[1] - y) ** 2
                    if dd < bd:
                        best, bd = q, dd
        return best, bd


def icp(grid, cur, init, iters=18, npts=320):
    """Rigid (th, tx, ty) with p_ref ≈ R(th) p_cur + t. Point-to-point ICP with shrinking gate."""
    if len(cur) < 40:
        return None
    step = max(1, len(cur) // npts)
    pts = cur[::step]
    th, tx, ty = init
    gate = 0.25
    inl = 0.0
    rms = 9.0
    for it in range(iters):
        c, s = math.cos(th), math.sin(th)
        A, B = [], []
        for x, y in pts:
            X, Y = c * x - s * y + tx, s * x + c * y + ty
            q, dd = grid.nearest(X, Y, gate)
            if q is not None:
                A.append((x, y))
                B.append(q)
        if len(A) < 30:
            return None
        n = float(len(A))
        ax = sum(p[0] for p in A) / n
        ay = sum(p[1] for p in A) / n
        bx = sum(p[0] for p in B) / n
        by = sum(p[1] for p in B) / n
        sxx = sxy = syx = syy = 0.0
        for (x, y), (X, Y) in zip(A, B):
            x -= ax
            y -= ay
            X -= bx
            Y -= by
            sxx += x * X
            sxy += x * Y
            syx += y * X
            syy += y * Y
        nth = math.atan2(sxy - syx, sxx + syy)
        c, s = math.cos(nth), math.sin(nth)
        ntx, nty = bx - (c * ax - s * ay), by - (s * ax + c * ay)
        dch = abs(nth - th) + abs(ntx - tx) + abs(nty - ty)
        th, tx, ty = nth, ntx, nty
        inl = len(A) / float(len(pts))
        gate = max(0.06, gate * 0.75)
        if dch < 1e-4 and gate <= 0.07:
            break
    # residual
    c, s = math.cos(th), math.sin(th)
    e = []
    for x, y in pts:
        q, dd = grid.nearest(c * x - s * y + tx, s * x + c * y + ty, 0.06)
        if q is not None:
            e.append(dd)
    rms = math.sqrt(sum(e) / len(e)) if e else 9.0
    return {"th": th, "tx": tx, "ty": ty, "inliers": len(e) / float(len(pts)), "rms": rms}


def compose(p, d):
    """pose p (x,y,th) ∘ relative d (x,y,th) expressed in p's frame."""
    c, s = math.cos(p[2]), math.sin(p[2])
    return (p[0] + c * d[0] - s * d[1], p[1] + s * d[0] + c * d[1], p[2] + d[2])


def _is_static(S, sc, settle=0.4):
    t1 = sc["t1"]
    t0 = sc["t0"] - settle
    for k in range(8):
        t = t0 + (t1 - t0) * k / 7.0
        if abs(S["L"].at(t)) > 1e-6 or abs(S["R"].at(t)) > 1e-6:
            return False
    return abs(S["gz"].at(t1)) < 3.0 and abs(S["gz"].at(sc["t0"])) < 3.0


def _anchor_match(anchor_grid, pts, pred):
    """ICP to a static anchor scan from several rotation guesses around the prediction."""
    best = None
    for dth in (0.0, 4.0, -4.0, 8.0, -8.0, 12.0, -12.0):
        m = icp(anchor_grid, pts, (pred[2] + math.radians(dth), pred[0], pred[1]), iters=22)
        if m and (best is None or (m["inliers"], -m["rms"]) > (best["inliers"], -best["rms"])):
            best = m
    if best and best["inliers"] > 0.6 and best["rms"] < 0.035:
        return best
    return None


def odometry(scans, S, t_start, t_end, log=None, anchors=True):
    """Pose for every scan with t1 in [t_start, t_end]; pose 0 = first scan (rover still at t_start).
    1) frame-to-keyframe ICP (new keyframe after 0.12 m / 12°), rotation checked against the gyro;
       on a false/weak match: gyro + constant velocity;
    2) at every stop (no command ≥0.4 s, gyro quiet) the scan is matched to the start scan (static, deskew-free)
       and the drift accumulated since the previous stop is spread linearly over that motion (loop closure)."""
    scs = [sc for sc in scans if t_start <= sc["t1"] <= t_end and len(sc.get("a", ())) > 50]
    if len(scs) < 3:
        return []
    out = []
    v_body = (0.0, 0.0)
    kf_pose = (0.0, 0.0, 0.0)
    kf_pts = deskew(scs[0], S, v_body)
    kf_grid = Grid(kf_pts)
    anchor_grid = kf_grid
    kf_head = S["head"].at(scs[0]["t1"])
    pose = kf_pose
    out.append({"t": scs[0]["t1"], "x": 0.0, "y": 0.0, "th": 0.0, "q": 1.0, "src": "kf"})
    prev_t = scs[0]["t1"]
    fails = 0
    last_anchor_i = 0
    moved_since_anchor = False
    n_anchor = 0
    for sc in scs[1:]:
        t1 = sc["t1"]
        dt = max(1e-3, t1 - prev_t)
        static = _is_static(S, sc)
        cur = deskew(sc, S, (0.0, 0.0) if static else v_body)
        # prediction: heading from gyro, translation from current velocity
        dth_g = S["head"].at(t1) - kf_head
        rel_pred = _relative(kf_pose, pose)
        c0, s0 = math.cos(rel_pred[2]), math.sin(rel_pred[2])
        pred = (rel_pred[0] + (c0 * v_body[0] - s0 * v_body[1]) * dt,
                rel_pred[1] + (s0 * v_body[0] + c0 * v_body[1]) * dt, dth_g)
        m = icp(kf_grid, cur, (pred[2], pred[0], pred[1]))
        # the gyro is very accurate over a fraction of a second: an ICP rotation far from it is a false match
        gate = math.radians(1.5) + 0.04 * abs(dth_g - rel_pred[2]) + 0.02 * abs(dth_g)
        ok = m is not None and m["inliers"] > 0.5 and m["rms"] < 0.045 and abs(wrap(m["th"] - dth_g)) < gate
        if ok:
            rel = (m["tx"], m["ty"], m["th"])
            src, q = "icp", m["inliers"]
        else:
            rel = pred
            src, q = "gyro", 0.0
            fails += 1
        new_pose = compose(kf_pose, rel)
        d = _relative(pose, new_pose)
        if static:
            v_body = (0.0, 0.0)
        else:
            v_body = (0.6 * v_body[0] + 0.4 * d[0] / dt, 0.6 * v_body[1] + 0.4 * d[1] / dt)
            if abs(S["L"].at(t1)) > 1e-6 or abs(S["R"].at(t1)) > 1e-6:
                moved_since_anchor = True
        pose = new_pose
        prev_t = t1
        out.append({"t": t1, "x": pose[0], "y": pose[1], "th": pose[2], "q": round(q, 3), "src": src})
        new_kf = ok and (math.hypot(rel[0], rel[1]) > 0.12 or abs(rel[2]) > math.radians(12))
        # ---- loop closure at a stop
        if anchors and static and moved_since_anchor:
            am = _anchor_match(anchor_grid, cur, pose)
            if am is not None:
                corr = (am["tx"] - pose[0], am["ty"] - pose[1], wrap(am["th"] - pose[2]))
                i1 = len(out) - 1
                span = out[i1]["t"] - out[last_anchor_i]["t"] or 1.0
                for j in range(last_anchor_i + 1, i1 + 1):
                    f = (out[j]["t"] - out[last_anchor_i]["t"]) / span
                    out[j]["x"] += f * corr[0]
                    out[j]["y"] += f * corr[1]
                    out[j]["th"] += f * corr[2]
                pose = (am["tx"], am["ty"], am["th"])
                out[i1]["src"] = "anchor"
                last_anchor_i = i1
                moved_since_anchor = False
                n_anchor += 1
                new_kf = True
        if new_kf or (not ok and fails % 5 == 0):
            kf_pose, kf_pts = pose, cur
            kf_grid = Grid(kf_pts)
            kf_head = S["head"].at(t1)
    if log:
        log("    одометрія: %d сканів, ICP %d, за гіроскопом %d, прив'язок у зупинках %d" % (
            len(out), sum(1 for o in out if o["src"] in ("icp", "anchor")), fails, n_anchor))
    return out


def _relative(a, b):
    """b expressed in a's frame."""
    c, s = math.cos(a[2]), math.sin(a[2])
    dx, dy = b[0] - a[0], b[1] - a[1]
    return (c * dx + s * dy, -s * dx + c * dy, b[2] - a[2])


def odom_check(run_dir, log=print, anchors=False):
    """Compare odometry with the static LiDAR localisation events of a test run (ground truth at stops)."""
    meta, events, rx, tx, _, scans = ra.load(run_dir)
    S = build_series(events, rx, tx)
    prep = next((e for e in events if e.get("kind") == "phase_end" and e.get("name") == "prepare"), None)
    t0 = prep["t"] if prep else scans[0]["t1"]
    ref_t = next((e["t"] for e in events if e.get("kind") == "prepare"), t0)
    t_end = events[-1]["t"]
    t_a = time.time()
    od = odometry(scans, S, ref_t - 0.3, t_end, log=log, anchors=anchors)
    log("    час обробки: %.1f с на %d сканів (%.0f мс/скан)" % (time.time() - t_a, len(od), 1000 * (time.time() - t_a) / max(1, len(od))))
    loc = [e for e in events if e.get("kind") == "localize" and e.get("q", 0) >= 0.6]
    rows = []
    relocated = [e["t"] for e in events if e.get("kind") in ("relocated",)]
    for e in loc:
        if any(r <= e["t"] for r in relocated):
            break
        o = min(od, key=lambda p: abs(p["t"] - e["t"]))
        if abs(o["t"] - e["t"]) > 0.5:
            continue
        rows.append({"t": round(e["t"] - ref_t, 1), "lidar_static": (e["x"], e["y"], e["th"]),
                     "odom": (round(o["x"], 3), round(o["y"], 3), round(math.degrees(wrap(o["th"])), 2)),
                     "err_m": round(math.hypot(o["x"] - e["x"], o["y"] - e["y"]), 3),
                     "err_deg": round(math.degrees(wrap(o["th"] - math.radians(e["th"]))), 2)})
    return od, rows


# ============================================================================
#  Samples
# ============================================================================
def episodes_of(run_dir, log=print):
    """List of episodes: dict(t, x, y, th, v, w, L, R) sampled every DT from LiDAR odometry + gyro."""
    fd = Path(run_dir) / "episodes.jsonl"
    if fd.exists():                         # free driving (v2.10): rows already computed on the rover
        meta = json.loads((Path(run_dir) / "run_meta.json").read_text(encoding="utf-8"))
        surface = (meta.get("options") or {}).get("surface") or "?"
        eps = []
        for line in open(fd, encoding="utf-8"):
            try:
                j = json.loads(line)
            except ValueError:
                continue
            rows = j.get("rows") or []
            if rows:
                eps.append({"run": Path(run_dir).name, "ep": j.get("ep"), "surface": surface, "rows": rows,
                            "lidar_share": j.get("lidar_share") if j.get("lidar_share") is not None else 0.0,
                            "free": True})
        log("  %s: %d епізодів вільної їзди (покриття: %s)" % (Path(run_dir).name, len(eps), surface))
        return eps
    cache = Path(run_dir) / EP_CACHE
    src = Path(run_dir) / "lidar_scans.jsonl.gz"
    if cache.exists() and src.exists():
        try:
            j = json.loads(gzip.decompress(cache.read_bytes()).decode("utf-8"))
            if j.get("ver") == EP_CACHE_VER and j.get("src_size") == src.stat().st_size:
                try:                                   # v2.10.3: the surface may have been corrected since
                    sf = (json.loads((Path(run_dir) / "run_meta.json").read_text(encoding="utf-8")).get("options") or {}).get("surface")
                except (OSError, ValueError):
                    sf = None
                for e in j["eps"]:
                    e["surface"] = sf or e.get("surface") or "?"
                log("  %s: %d епізодів (з кешу)" % (Path(run_dir).name, len(j["eps"])))
                return j["eps"]
        except Exception:
            pass
    eps = _episodes_of_scans(run_dir, log)
    try:
        if src.exists():
            cache.write_bytes(gzip.compress(json.dumps({"ver": EP_CACHE_VER, "src_size": src.stat().st_size, "eps": eps},
                                                       separators=(",", ":")).encode("utf-8")))
    except Exception:
        pass
    return eps


EP_CACHE = "learn_episodes.json.gz"
EP_CACHE_VER = 1          # bump when the odometry / resampling below changes


def _episodes_of_scans(run_dir, log=print):
    meta, events, rx, tx, _, scans = ra.load(run_dir)
    S = build_series(events, rx, tx)
    surface = (meta.get("options") or {}).get("surface") or "?"
    eps = []
    starts = [e for e in events if e.get("kind") == "episode_start"]
    for st in starts:
        en = next((e for e in events if e.get("kind") == "episode_end" and e.get("ep") == st.get("ep")), None)
        if not en:
            continue
        od = odometry(scans, S, st["t"] - 0.25, en["t"] + 0.6)
        if len(od) < 30:
            continue
        good = sum(1 for o in od if o["src"] != "gyro") / float(len(od))
        # uniform grid at DT
        T0, T1 = od[0]["t"], od[-1]["t"]
        n = int((T1 - T0) / DT)
        xs = Series([o["t"] for o in od], [o["x"] for o in od])
        ys = Series([o["t"] for o in od], [o["y"] for o in od])
        hs = Series([o["t"] for o in od], [o["th"] for o in od])
        rows = []
        for k in range(n + 1):
            t = T0 + k * DT
            rows.append({"t": t, "x": xs.at(t), "y": ys.at(t), "th": hs.at(t)})
        for k, r in enumerate(rows):          # body-frame velocities (central difference), ω from gyro
            a = rows[max(0, k - 1)]
            b = rows[min(len(rows) - 1, k + 1)]
            dtt = b["t"] - a["t"] or DT
            c, s = math.cos(r["th"]), math.sin(r["th"])
            dx, dy = (b["x"] - a["x"]) / dtt, (b["y"] - a["y"]) / dtt
            r["v"] = c * dx + s * dy
            r["vy"] = -s * dx + c * dy
            r["w"] = math.radians(S["gz"].mean(r["t"] - DT / 2, r["t"] + DT / 2, 5))
            r["L"] = S["L"].mean(r["t"], r["t"] + DT, 10)       # command applied during the next step
            r["R"] = S["R"].mean(r["t"], r["t"] + DT, 10)
            r["V"] = S["V"].at(r["t"]) if S["V"] else None
        for k, r in enumerate(rows):          # turn rate from the LiDAR odometry alone (ablation: no gyro)
            a = rows[max(0, k - 1)]
            b = rows[min(len(rows) - 1, k + 1)]
            r["w_lid"] = wrap(b["th"] - a["th"]) / ((b["t"] - a["t"]) or DT)
        eps.append({"run": Path(run_dir).name, "ep": st.get("ep"), "surface": surface, "rows": rows,
                    "lidar_share": round(good, 3)})
    log("  %s: %d епізодів (покриття: %s)" % (Path(run_dir).name, len(eps), surface))
    return eps


def volt_share(eps):
    n = sum(len(e["rows"]) for e in eps)
    return sum(1 for e in eps for r in e["rows"] if r.get("V")) / float(n or 1)


def variant(eps, volt=True, gyro=True):
    """Copies of the episodes for training/evaluation:
    volt — commands normalised to VREF (L·V/VREF): the same command gives more speed on a full battery;
    gyro — ω from the gyro (False: from the LiDAR odometry only, ablation)."""
    out = []
    for e in eps:
        rows = []
        for r in e["rows"]:
            q = dict(r)
            if volt and r.get("V"):
                g = r["V"] / VREF
                q["L"], q["R"] = r["L"] * g, r["R"] * g
            if not gyro:
                q["w"] = r["w_lid"]
            rows.append(q)
        out.append(dict(e, rows=rows))
    return out


class VoltComp:
    """Wraps a model trained on voltage-normalised commands: scales the commands of the feature vector by V/VREF.
    Set .V to the measured battery voltage (set_voltage); None -> VREF (no scaling)."""

    def __init__(self, inner, vref=VREF):
        self.inner = inner
        self.vref = vref
        self.V = None
        self.name = inner.name
        self.train_range = getattr(inner, "train_range", {})

    def predict(self, f):
        if self.V:
            g = self.V / self.vref
            f = f[:2] + [x * g for x in f[2:]]
        return self.inner.predict(f)

    def to_json(self):
        return dict(self.inner.to_json(), volt_ref=self.vref)


def set_voltage(model, v):
    """Tell a voltage-compensated model the present battery voltage (no effect on other models)."""
    if isinstance(model, VoltComp) and v:
        model.V = float(v)


def features(rows, k):
    """Input vector at step k: state, current command, command history."""
    r = rows[k]
    f = [r["v"], r["w"]]
    for j in range(HIST):
        q = rows[max(0, k - j)]
        f += [q["L"], q["R"]]
    return f


def dataset(eps):
    X, Y, idx = [], [], []
    for ei, e in enumerate(eps):
        rows = e["rows"]
        for k in range(len(rows) - 1):
            X.append(features(rows, k))
            Y.append([rows[k + 1]["v"], rows[k + 1]["w"]])
            idx.append((ei, k))
    return X, Y, idx


# ============================================================================
#  Models: predict (v, ω) at k+1 from features(k)
# ============================================================================
def dz(u, u0):
    return math.copysign(max(0.0, abs(u) - u0), u)


class PhysModel:
    """Grey box: first-order lag towards a static map with dead zones; spin and moving turn handled separately.
    v_ss = K·dz(ū, u0);  ω_ss = spin table (in place) or kΔ·Δ + c·v_ss (moving);  x+ = x + a·(x_ss(u_{k-d}) − x)."""
    name = "Фізична (сіра скринька)"

    def __init__(self):
        self.p = {}

    def _ss(self, L, R, p):
        ub, dl = 0.5 * (L + R), 0.5 * (R - L)
        v = p["K"] * dz(ub, p["u0"])
        if L * R < 0 or abs(ub) < p["u0"]:
            w = math.copysign(self._spin(abs(dl), p), dl) if abs(dl) > 1e-6 else 0.0
        else:
            w = p["kd"] * dl + p["c"] * v
        return v, w

    @staticmethod
    def _spin(a, p):
        tb = p["spin"]
        if a <= tb[0][0]:
            return 0.0
        for (u1, w1), (u2, w2) in zip(tb, tb[1:]):
            if a <= u2:
                return w1 + (w2 - w1) * (a - u1) / (u2 - u1)
        return tb[-1][1]

    def predict(self, f, p=None):
        p = p or self.p
        v, w = f[0], f[1]
        d = p["d"]
        L, R = f[2 + 2 * d], f[3 + 2 * d]
        vs, ws = self._ss(L, R, p)
        return [v + p["av"] * (vs - v), w + p["aw"] * (ws - w)]

    def fit(self, X, Y, log=print):
        # static gains by least squares on (near) steady samples, then lag/delay by grid search
        best = None
        for u0 in [0.02 + 0.01 * i for i in range(8)]:
            num = den = 0.0
            for f, y in zip(X, Y):
                L, R = f[2], f[3]
                if L * R > 0 and abs(y[0] - f[0]) < 0.02:
                    z = dz(0.5 * (L + R), u0)
                    num += z * y[0]
                    den += z * z
            K = num / den if den > 1e-9 else 1.5
            err = 0.0
            for f, y in zip(X, Y):
                L, R = f[2], f[3]
                if L * R > 0 and abs(y[0] - f[0]) < 0.02:
                    err += (K * dz(0.5 * (L + R), u0) - y[0]) ** 2
            if best is None or err < best[0]:
                best = (err, u0, K)
        _, u0, K = best
        # moving turn: ω ≈ kΔ·Δ + c·v  (least squares on steady moving samples)
        a11 = a12 = a22 = b1 = b2 = 0.0
        for f, y in zip(X, Y):
            L, R = f[2], f[3]
            if L * R > 0 and abs(y[1] - f[1]) < 0.15:
                dl, v = 0.5 * (R - L), K * dz(0.5 * (L + R), u0)
                a11 += dl * dl
                a12 += dl * v
                a22 += v * v
                b1 += dl * y[1]
                b2 += v * y[1]
        det = a11 * a22 - a12 * a12
        kd, c = ((b1 * a22 - b2 * a12) / det, (a11 * b2 - a12 * b1) / det) if abs(det) > 1e-12 else (8.0, 0.0)
        # spin table: median steady |ω| per |Δ| bin
        bins = {}
        for f, y in zip(X, Y):
            L, R = f[2], f[3]
            if L * R < 0 and abs(y[1] - f[1]) < 0.2:
                b = round(abs(0.5 * (R - L)) / 0.05) * 0.05
                bins.setdefault(round(b, 2), []).append(abs(y[1]))
        tb = sorted((b, sorted(v)[len(v) // 2]) for b, v in bins.items() if len(v) >= 3)
        mono, top = [], 0.0
        for b, w in tb:
            top = max(top, w)
            mono.append((b, top))
        if len(mono) < 2:
            mono = [(0.2, 0.0), (0.5, 3.5)]
        first_moving = next((b for b, w in mono if w > 0.05), mono[0][0])
        mono = [(max(0.0, first_moving - 0.05), 0.0)] + [m for m in mono if m[0] >= first_moving]
        p = {"K": K, "u0": u0, "kd": kd, "c": c, "spin": mono, "av": 0.5, "aw": 0.5, "d": 0}
        best = None
        for d in range(0, min(3, HIST)):
            for av in (0.3, 0.45, 0.6, 0.75, 0.9):
                for aw in (0.3, 0.45, 0.6, 0.75, 0.9):
                    q = dict(p, d=d, av=av, aw=aw)
                    e = 0.0
                    for f, y in zip(X, Y):
                        pv, pw = self.predict(f, q)
                        e += (pv - y[0]) ** 2 + 0.05 * (pw - y[1]) ** 2
                    if best is None or e < best[0]:
                        best = (e, q)
        self.p = best[1]
        return self

    def to_json(self):
        return {"type": "phys", "params": self.p}


def _solve(A, b):
    """Gaussian elimination with partial pivoting (small dense systems)."""
    n = len(A)
    M = [row[:] + [b[i]] for i, row in enumerate(A)]
    for c in range(n):
        piv = max(range(c, n), key=lambda r: abs(M[r][c]))
        M[c], M[piv] = M[piv], M[c]
        if abs(M[c][c]) < 1e-12:
            continue
        for r in range(n):
            if r != c:
                fct = M[r][c] / M[c][c]
                if fct:
                    for k in range(c, n + 1):
                        M[r][k] -= fct * M[c][k]
    return [M[i][n] / M[i][i] if abs(M[i][i]) > 1e-12 else 0.0 for i in range(n)]


class ARXModel:
    """Linear autoregressive model with exogenous inputs, ridge least squares."""
    name = "Лінійна ARX"

    def fit(self, X, Y, lam=1e-3, log=print):
        n = len(X[0]) + 1
        self.W = []
        for o in range(len(Y[0])):
            A = [[0.0] * n for _ in range(n)]
            b = [0.0] * n
            for f, y in zip(X, Y):
                z = f + [1.0]
                for i in range(n):
                    zi = z[i]
                    b[i] += zi * y[o]
                    Ai = A[i]
                    for j in range(n):
                        Ai[j] += zi * z[j]
            for i in range(n):
                A[i][i] += lam * len(X)
            self.W.append(_solve(A, b))
        return self

    def predict(self, f):
        z = f + [1.0]
        return [sum(w * x for w, x in zip(W, z)) for W in self.W]

    def to_json(self):
        return {"type": "arx", "W": self.W, "hist": HIST}


class MLP:
    """One hidden layer (tanh), predicts the CHANGE of the state; inputs/outputs standardised.
    numpy if available, otherwise pure Python (slower, fewer epochs)."""
    name = "Нейромережа (MLP)"

    def __init__(self, hidden=32, seed=1, base=None):
        self.h = hidden
        self.seed = seed
        self.base = base          # hybrid: learn residual of this model

    def _target(self, f, y):
        b = self.base.predict(f) if self.base else [f[0], f[1]]
        return [y[0] - b[0], y[1] - b[1]]

    def fit(self, X, Y, epochs=None, log=print, Xv=None, Yv=None):
        T = [self._target(f, y) for f, y in zip(X, Y)]
        nin, nout = len(X[0]), 2
        self.mx = [sum(f[i] for f in X) / len(X) for i in range(nin)]
        self.sx = [max(1e-6, math.sqrt(sum((f[i] - self.mx[i]) ** 2 for f in X) / len(X))) for i in range(nin)]
        self.my = [sum(t[i] for t in T) / len(T) for i in range(nout)]
        self.sy = [max(1e-6, math.sqrt(sum((t[i] - self.my[i]) ** 2 for t in T) / len(T))) for i in range(nout)]
        Xn = [[(f[i] - self.mx[i]) / self.sx[i] for i in range(nin)] for f in X]
        Tn = [[(t[i] - self.my[i]) / self.sy[i] for i in range(nout)] for t in T]
        Vn = VT = None
        if Xv:
            Vn = [[(f[i] - self.mx[i]) / self.sx[i] for i in range(nin)] for f in Xv]
            VT = [[(t[i] - self.my[i]) / self.sy[i] for i in range(nout)] for t in (self._target(f, y) for f, y in zip(Xv, Yv))]
        if np is not None:
            self._fit_np(Xn, Tn, Vn, VT, epochs or 400, log)
        else:                                   # pure Python: keep it to a few minutes on a Raspberry Pi
            if len(Xn) > 2500:
                st = len(Xn) / 2500.0
                keep = [int(i * st) for i in range(2500)]
                Xn, Tn = [Xn[i] for i in keep], [Tn[i] for i in keep]
            if Vn and len(Vn) > 400:
                st = len(Vn) / 400.0
                keep = [int(i * st) for i in range(400)]
                Vn, VT = [Vn[i] for i in keep], [VT[i] for i in keep]
            self._fit_py(Xn, Tn, Vn, VT, epochs or 150, log)
        return self

    # ---- numpy ---------------------------------------------------------------
    def _fit_np(self, Xn, Tn, Vn, VT, epochs, log):
        rng = np.random.default_rng(self.seed)
        X = np.asarray(Xn)
        T = np.asarray(Tn)
        nin, h = X.shape[1], self.h
        W1 = rng.normal(0, 1 / math.sqrt(nin), (nin, h))
        b1 = np.zeros(h)
        W2 = rng.normal(0, 1 / math.sqrt(h), (h, 2))
        b2 = np.zeros(2)
        P = [W1, b1, W2, b2]
        m = [np.zeros_like(p) for p in P]
        v = [np.zeros_like(p) for p in P]
        lr, b1m, b2m, eps, wd = 3e-3, 0.9, 0.999, 1e-8, 1e-4
        best, best_P, bad, step = None, None, 0, 0
        n = len(X)
        for ep in range(epochs):
            perm = rng.permutation(n)
            for i in range(0, n, 64):
                bi = perm[i:i + 64]
                x, t = X[bi], T[bi]
                H = np.tanh(x @ W1 + b1)
                out = H @ W2 + b2
                g = 2 * (out - t) / len(bi)
                gW2 = H.T @ g + wd * W2
                gb2 = g.sum(0)
                gH = (g @ W2.T) * (1 - H ** 2)
                gW1 = x.T @ gH + wd * W1
                gb1 = gH.sum(0)
                step += 1
                for k, gr in enumerate((gW1, gb1, gW2, gb2)):
                    m[k] = b1m * m[k] + (1 - b1m) * gr
                    v[k] = b2m * v[k] + (1 - b2m) * gr * gr
                    P[k] -= lr * (m[k] / (1 - b1m ** step)) / (np.sqrt(v[k] / (1 - b2m ** step)) + eps)
            if Vn is not None and (ep % 5 == 4 or ep == epochs - 1):
                Hv = np.tanh(np.asarray(Vn) @ W1 + b1)
                e = float(((Hv @ W2 + b2 - np.asarray(VT)) ** 2).mean())
                if best is None or e < best - 1e-5:
                    best, best_P, bad = e, [p.copy() for p in P], 0
                else:
                    bad += 1
                    if bad >= 12:
                        break
        if best_P is not None:
            P = best_P
        self.W1, self.b1, self.W2, self.b2 = [p.tolist() for p in P]
        self.epochs_run = ep + 1

    # ---- pure Python ------------------------------------------------------------
    def _fit_py(self, Xn, Tn, Vn, VT, epochs, log):
        rnd = random.Random(self.seed)
        nin, h = len(Xn[0]), self.h
        W1 = [[rnd.gauss(0, 1 / math.sqrt(nin)) for _ in range(h)] for _ in range(nin)]
        b1 = [0.0] * h
        W2 = [[rnd.gauss(0, 1 / math.sqrt(h)) for _ in range(2)] for _ in range(h)]
        b2 = [0.0, 0.0]
        lr = 0.01
        idx = list(range(len(Xn)))
        best, best_P, bad = None, None, 0
        for ep in range(epochs):
            rnd.shuffle(idx)
            for i in idx:                                   # plain SGD with momentum-free decay
                x, t = Xn[i], Tn[i]
                H = [math.tanh(sum(x[a] * W1[a][j] for a in range(nin)) + b1[j]) for j in range(h)]
                out = [sum(H[j] * W2[j][o] for j in range(h)) + b2[o] for o in range(2)]
                g = [2 * (out[o] - t[o]) for o in range(2)]
                gH = [(g[0] * W2[j][0] + g[1] * W2[j][1]) * (1 - H[j] * H[j]) for j in range(h)]
                for j in range(h):
                    W2[j][0] -= lr * g[0] * H[j]
                    W2[j][1] -= lr * g[1] * H[j]
                b2[0] -= lr * g[0]
                b2[1] -= lr * g[1]
                for a in range(nin):
                    xa = x[a]
                    if xa:
                        Wa = W1[a]
                        for j in range(h):
                            Wa[j] -= lr * gH[j] * xa
                for j in range(h):
                    b1[j] -= lr * gH[j]
            lr *= 0.985
            if Vn is not None:
                self.W1, self.b1, self.W2, self.b2 = W1, b1, W2, b2
                e = sum((a - b) ** 2 for f, t in zip(Vn, VT) for a, b in zip(self._fwd(f), t)) / len(Vn)
                if best is None or e < best - 1e-5:
                    best, best_P, bad = e, ([r[:] for r in W1], b1[:], [r[:] for r in W2], b2[:]), 0
                else:
                    bad += 1
                    if bad >= 15:
                        break
        if best_P:
            W1, b1, W2, b2 = best_P
        self.W1, self.b1, self.W2, self.b2 = W1, b1, W2, b2
        self.epochs_run = ep + 1

    def _fwd(self, xn):
        H = [math.tanh(sum(xn[a] * self.W1[a][j] for a in range(len(xn))) + self.b1[j]) for j in range(self.h)]
        return [sum(H[j] * self.W2[j][o] for j in range(self.h)) + self.b2[o] for o in range(2)]

    def predict(self, f):
        xn = [(f[i] - self.mx[i]) / self.sx[i] for i in range(len(f))]
        o = self._fwd(xn)
        d = [o[i] * self.sy[i] + self.my[i] for i in range(2)]
        b = self.base.predict(f) if self.base else [f[0], f[1]]
        return [b[0] + d[0], b[1] + d[1]]

    def to_json(self):
        return {"type": "mlp", "hidden": self.h, "hist": HIST, "mx": self.mx, "sx": self.sx, "my": self.my,
                "sy": self.sy, "W1": self.W1, "b1": self.b1, "W2": self.W2, "b2": self.b2,
                "base": self.base.to_json() if self.base else None}


class Hybrid(MLP):
    name = "Гібридна (фізична + MLP)"


class Persistence:
    """Reference: the state does not change (sanity floor)."""
    name = "Без моделі (стан не змінюється)"

    def fit(self, X, Y, log=print):
        return self

    def predict(self, f):
        return [f[0], f[1]]

    def to_json(self):
        return {"type": "persistence"}


class GBT:
    """Gradient boosting of shallow regression trees (squared loss) on the CHANGE of the state, one ensemble per
    output (v, ω). Splits on quantile bins of every feature; numpy speeds up the histograms, pure Python works too.
    Early stopping on the validation episode."""
    name = "Градієнтний бустинг"

    def __init__(self, n_trees=200, depth=3, lr=0.1, bins=24, min_leaf=15):
        self.n, self.depth, self.lr, self.bins, self.min_leaf = n_trees, depth, lr, bins, min_leaf

    def _edges(self, X):
        nf = len(X[0])
        edges = []
        for j in range(nf):
            col = sorted(f[j] for f in X)
            e = []
            for q in range(1, self.bins):
                v = col[int(q * (len(col) - 1) / self.bins)]
                if not e or v > e[-1] + 1e-9:
                    e.append(v)
            edges.append(e)
        return edges

    @staticmethod
    def _bin(v, e):
        lo, hi = 0, len(e)
        while lo < hi:                       # number of edges < v  -> bin index; split "bin <= b" == "v <= e[b]"
            mid = (lo + hi) // 2
            if e[mid] < v:
                lo = mid + 1
            else:
                hi = mid
        return lo

    def _tree(self, B, r, idx, depth):
        n = len(idx)
        tot = sum(r[i] for i in idx)
        if depth == 0 or n < 2 * self.min_leaf:
            return tot / n
        best = None
        nb = self.bins + 1
        for j in range(len(B[0])):
            if np is not None:
                bj = self._Bnp[idx, j]
                cnt = np.bincount(bj, minlength=nb)
                sm = np.bincount(bj, weights=self._rnp[idx], minlength=nb)
                cnt_l, sum_l = np.cumsum(cnt)[:-1], np.cumsum(sm)[:-1]
                ok = (cnt_l >= self.min_leaf) & (n - cnt_l >= self.min_leaf)
                if not ok.any():
                    continue
                gain = np.where(ok, sum_l ** 2 / np.maximum(cnt_l, 1) + (tot - sum_l) ** 2 / np.maximum(n - cnt_l, 1), -1e18)
                b = int(gain.argmax())
                g = float(gain[b])
            else:
                cnt = [0] * nb
                sm = [0.0] * nb
                for i in idx:
                    k = B[i][j]
                    cnt[k] += 1
                    sm[k] += r[i]
                cl = sl = 0.0
                g, b = -1e18, -1
                for k in range(nb - 1):
                    cl += cnt[k]
                    sl += sm[k]
                    if cl >= self.min_leaf and n - cl >= self.min_leaf:
                        gg = sl * sl / cl + (tot - sl) ** 2 / (n - cl)
                        if gg > g:
                            g, b = gg, k
                if b < 0:
                    continue
            if best is None or g > best[0]:
                best = (g, j, b)
        if best is None or best[0] <= tot * tot / n + 1e-12:
            return tot / n
        _, j, b = best
        if b >= len(self.edges[j]):
            return tot / n
        L = [i for i in idx if B[i][j] <= b]
        R = [i for i in idx if B[i][j] > b]
        if not L or not R:
            return tot / n
        return (j, self.edges[j][b], self._tree(B, r, L, depth - 1), self._tree(B, r, R, depth - 1))

    @staticmethod
    def _eval(t, f):
        while isinstance(t, (tuple, list)):
            t = t[2] if f[t[0]] <= t[1] else t[3]
        return t

    def fit(self, X, Y, log=print, Xv=None, Yv=None):
        T = [[y[0] - f[0], y[1] - f[1]] for f, y in zip(X, Y)]
        self.my = [sum(t[o] for t in T) / len(T) for o in range(2)]
        self.sy = [max(1e-6, math.sqrt(sum((t[o] - self.my[o]) ** 2 for t in T) / len(T))) for o in range(2)]
        self.edges = self._edges(X)
        B = [[self._bin(f[j], self.edges[j]) for j in range(len(f))] for f in X]
        if np is not None:
            self._Bnp = np.asarray(B, dtype=np.int64)
        idx_all = list(range(len(X)))
        self.trees = [[], []]
        for o in range(2):
            tn = [(t[o] - self.my[o]) / self.sy[o] for t in T]
            F = [0.0] * len(X)
            Fv = [0.0] * len(Xv) if Xv else None
            tv = [((y[o] - f[o]) - self.my[o]) / self.sy[o] for f, y in zip(Xv, Yv)] if Xv else None
            best, best_n, bad = None, 0, 0
            for k in range(self.n):
                r = [a - b for a, b in zip(tn, F)]
                if np is not None:
                    self._rnp = np.asarray(r)
                tree = self._tree(B, r, idx_all, self.depth)
                self.trees[o].append(tree)
                for i, f in enumerate(X):
                    F[i] += self.lr * self._eval(tree, f)
                if Xv:
                    for i, f in enumerate(Xv):
                        Fv[i] += self.lr * self._eval(tree, f)
                    e = sum((a - b) ** 2 for a, b in zip(Fv, tv)) / len(tv)
                    if best is None or e < best - 1e-6:
                        best, best_n, bad = e, k + 1, 0
                    else:
                        bad += 1
                        if bad >= 25:
                            break
            if Xv and best_n:
                self.trees[o] = self.trees[o][:best_n]
        self._Bnp = self._rnp = None
        self.epochs_run = [len(t) for t in self.trees]
        return self

    def predict(self, f):
        out = []
        for o in range(2):
            s_ = sum(self._eval(t, f) for t in self.trees[o])
            out.append(f[o] + self.lr * s_ * self.sy[o] + self.my[o])
        return out

    def to_json(self):
        return {"type": "gbt", "lr": self.lr, "my": self.my, "sy": self.sy, "trees": self.trees, "hist": HIST}


def n_params(m):
    """Number of fitted parameters (for the computational cost table)."""
    m = getattr(m, "inner", m)
    if isinstance(m, PhysModel):
        return 7 + 2 * len(m.p.get("spin", []))
    if isinstance(m, ARXModel):
        return sum(len(w) for w in m.W)
    if isinstance(m, MLP):
        n = len(m.W1) * len(m.W1[0]) + len(m.b1) + len(m.W2) * 2 + 2
        return n + (n_params(m.base) if m.base else 0)
    if isinstance(m, GBT):
        def cnt(t):
            return 1 if not isinstance(t, (tuple, list)) else 1 + cnt(t[2]) + cnt(t[3])
        return sum(cnt(t) for ts in m.trees for t in ts)
    return 0


def model_from_json(j):
    """Rebuild a predictor from models.json (for driving assistance and the A→B test)."""
    t = j.get("type")
    if t == "phys":
        m = PhysModel()
        m.p = dict(j["params"])
        m.p["spin"] = [tuple(x) for x in m.p["spin"]]
        return m
    if t == "arx":
        m = ARXModel()
        m.W = j["W"]
        return m
    if t == "mlp":
        base = model_from_json(j["base"]) if j.get("base") else None
        m = (Hybrid if base else MLP)(hidden=j["hidden"], base=base)
        for k in ("mx", "sx", "my", "sy", "W1", "b1", "W2", "b2"):
            setattr(m, k, j[k])
        return m
    if t == "persistence":
        return Persistence()
    if t == "gbt":
        m = GBT(lr=j["lr"])
        m.my, m.sy = j["my"], j["sy"]
        m.trees = [[_tuplize(x) for x in ts] for ts in j["trees"]]
        return m
    raise ValueError("невідомий тип моделі %r" % t)


def _tuplize(t):
    return (t[0], t[1], _tuplize(t[2]), _tuplize(t[3])) if isinstance(t, list) else t


def model_from_json_v(j):
    """model_from_json + voltage compensation wrapper when the model was trained on normalised commands."""
    m = model_from_json(j)
    return VoltComp(m, j["volt_ref"]) if j.get("volt_ref") else m


def load_models(path):
    """{name: model} from a learn result folder / models.json / learn zip."""
    p = Path(path)
    if p.suffix == ".zip":
        with zipfile.ZipFile(p) as z:
            n = next(x for x in z.namelist() if x.endswith("models.json"))
            data = json.loads(z.read(n).decode("utf-8"))
    else:
        if p.is_dir():
            p = p / "models.json"
        data = json.loads(p.read_text(encoding="utf-8"))
    out = {}
    for name, j in data.items():
        m = model_from_json_v(j)
        m.train_range = j.get("train_range") or {}
        out[name] = m
    return out


class Sim:
    """Step a (v, ω) model forward with a command sequence; integrates the pose (start frame)."""

    def __init__(self, model, v=0.0, w=0.0, hist=None):
        self.m = model
        self.st = [v, w]
        self.hist = list(hist or [(0.0, 0.0)] * HIST)
        self.x = self.y = self.th = 0.0

    def step(self, L, R):
        self.hist = [(L, R)] + self.hist[:HIST - 1]
        f = self.st[:]
        for a, b in self.hist:
            f += [a, b]
        nxt = self.m.predict(f)
        vm, wm = 0.5 * (self.st[0] + nxt[0]), 0.5 * (self.st[1] + nxt[1])
        thm = self.th + 0.5 * wm * DT
        self.x += vm * math.cos(thm) * DT
        self.y += vm * math.sin(thm) * DT
        self.th += wm * DT
        self.st = nxt
        return self.x, self.y, self.th

    def copy(self):
        c = Sim(self.m, self.st[0], self.st[1], self.hist)
        c.x, c.y, c.th = self.x, self.y, self.th
        return c


# ============================================================================
#  Evaluation
# ============================================================================
def rollout(model, rows, k0, H):
    """Open-loop prediction over H steps from the true state at k0 with the true commands.
    Returns predicted and true pose change in the start frame."""
    st = [rows[k0]["v"], rows[k0]["w"]]
    x = y = th = 0.0
    hist = [(rows[max(0, k0 - j)]["L"], rows[max(0, k0 - j)]["R"]) for j in range(HIST)]
    for k in range(k0, k0 + H):
        f = st[:]
        for L, R in hist:
            f += [L, R]
        nxt = model.predict(f)
        v_mid, w_mid = 0.5 * (st[0] + nxt[0]), 0.5 * (st[1] + nxt[1])
        th_mid = th + 0.5 * w_mid * DT
        x += v_mid * math.cos(th_mid) * DT
        y += v_mid * math.sin(th_mid) * DT
        th += w_mid * DT
        st = nxt
        q = rows[min(len(rows) - 1, k + 1)]
        hist = [(q["L"], q["R"])] + hist[:-1]
    a, b = rows[k0], rows[k0 + H]
    c, s = math.cos(a["th"]), math.sin(a["th"])
    dx, dy = b["x"] - a["x"], b["y"] - a["y"]
    tr = (c * dx + s * dy, -s * dx + c * dy, b["th"] - a["th"])
    return (x, y, th), tr


def evaluate(model, eps):
    X, Y, _ = dataset(eps)
    ev, ew = [], []
    for f, y in zip(X, Y):
        p = model.predict(f)
        ev.append((p[0] - y[0]) ** 2)
        ew.append((p[1] - y[1]) ** 2)
    res = {"one_step_rmse_v_mps": math.sqrt(sum(ev) / len(ev)), "one_step_rmse_w_dps": math.degrees(math.sqrt(sum(ew) / len(ew)))}
    for H in HORIZONS:
        pe, he = [], []
        for e in eps:
            rows = e["rows"]
            for k0 in range(HIST, len(rows) - H, 2):
                p, t = rollout(model, rows, k0, H)
                pe.append(math.hypot(p[0] - t[0], p[1] - t[1]))
                he.append(abs(math.degrees(wrap(p[2] - t[2]))))
        if pe:
            pe.sort()
            he.sort()
            res["h%d" % H] = {"pos_mean_m": sum(pe) / len(pe), "pos_p90_m": pe[int(0.9 * (len(pe) - 1))],
                              "head_mean_deg": sum(he) / len(he), "head_p90_deg": he[int(0.9 * (len(he) - 1))], "n": len(pe)}
    return res


def split(eps, test_share=0.25, seed=7):
    """By episode, so that test trajectories are never seen in training."""
    order = list(range(len(eps)))
    random.Random(seed).shuffle(order)
    nt = max(1, int(round(len(eps) * test_share)))
    test = sorted(order[:nt])
    return [eps[i] for i in order[nt:]], [eps[i] for i in test]


# ============================================================================
#  SVG charts (no matplotlib on the Pi)
# ============================================================================
COLORS = {"truth": "#111827", "Фізична (сіра скринька)": "#2563eb", "Лінійна ARX": "#d97706",
          "Нейромережа (MLP)": "#dc2626", "Гібридна (фізична + MLP)": "#059669", "Без моделі (стан не змінюється)": "#9ca3af",
          "Градієнтний бустинг": "#7c3aed"}
DASH = ["", "8 4", "3 3", "10 3 2 3", "1 4", "6 2 2 2 2 2"]
MARK = ["circle", "square", "triangle", "diamond", "cross", "circle"]


def _nice(raw):
    raw = raw or 1.0
    mag = 10 ** math.floor(math.log10(raw))
    return next(m * mag for m in (1, 2, 2.5, 5, 10) if m * mag >= raw)


def svg_lines(path, series, xlab, ylab, title="", xs_fmt="%.1f"):
    """Line chart, black and white friendly (dash + marker per series). series: [(name, [(x, y), ...]), ...]."""
    W, H, ml, mb, mt, mr = 640, 380, 64, 92, 36, 20
    pts = [p for _, ps in series for p in ps if p[1] is not None]
    if not pts:
        return
    xmin, xmax = min(p[0] for p in pts), max(p[0] for p in pts)
    if xmax <= xmin:
        xmax = xmin + 1
    ymax = _nice(max(p[1] for p in pts) * 1.1)
    X = lambda x: ml + (W - ml - mr) * (x - xmin) / (xmax - xmin)
    Y = lambda y: H - mb - (H - mb - mt) * y / ymax
    o = ['<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" font-family="Times New Roman" font-size="13">' % (W, H),
         '<rect width="100%" height="100%" fill="white"/>',
         '<text x="%d" y="22" font-size="15" font-weight="bold">%s</text>' % (ml, title)]
    for i in range(6):
        v = ymax * i / 5
        o.append('<line x1="%d" x2="%d" y1="%.1f" y2="%.1f" stroke="#d1d5db"/>' % (ml, W - mr, Y(v), Y(v)))
        o.append('<text x="%d" y="%.1f" text-anchor="end">%s</text>' % (ml - 6, Y(v) + 4, ("%.3g" % v).replace(".", ",")))
    xt = sorted(set(p[0] for p in pts))
    if len(xt) > 7 or any(b - a < 0.06 * (xmax - xmin) for a, b in zip(xt, xt[1:])):
        st = _nice((xmax - xmin) / 6.0)
        x0 = math.ceil(xmin / st - 1e-9) * st
        xt = [x0 + i * st for i in range(int((xmax - x0) / st + 1e-9) + 1)]
        nd = max(0, -int(math.floor(math.log10(st) + 1e-9)))
        xs_fmt = "%%.%df" % nd
    for x in xt:
        o.append('<text x="%.1f" y="%d" text-anchor="middle">%s</text>' % (X(x), H - mb + 18, (xs_fmt % x).replace(".", ",")))
    o.append('<line x1="%d" x2="%d" y1="%d" y2="%d" stroke="black"/>' % (ml, W - mr, H - mb, H - mb))
    o.append('<line x1="%d" x2="%d" y1="%d" y2="%d" stroke="black"/>' % (ml, ml, mt, H - mb))
    o.append('<text x="%d" y="%d" text-anchor="middle">%s</text>' % ((ml + W - mr) // 2, H - mb + 38, xlab))
    o.append('<text x="16" y="%d" transform="rotate(-90 16 %d)" text-anchor="middle">%s</text>' % (H // 2 - 20, H // 2 - 20, ylab))
    for k, (name, ps) in enumerate(series):
        ps = [p for p in ps if p[1] is not None]
        if not ps:
            continue
        d = DASH[k % len(DASH)]
        o.append('<polyline points="%s" fill="none" stroke="black" stroke-width="1.6"%s/>' % (
            " ".join("%.1f,%.1f" % (X(x), Y(y)) for x, y in ps), ' stroke-dasharray="%s"' % d if d else ""))
        for x, y in ps:
            o.append(_marker(MARK[k % len(MARK)], X(x), Y(y), k))
        lx, ly = ml + (k % 3) * 190, H - 40 + (k // 3) * 16
        o.append('<line x1="%d" x2="%d" y1="%d" y2="%d" stroke="black" stroke-width="1.6"%s/>' % (
            lx, lx + 28, ly, ly, ' stroke-dasharray="%s"' % d if d else ""))
        o.append(_marker(MARK[k % len(MARK)], lx + 14, ly, k))
        o.append('<text x="%d" y="%d">%s</text>' % (lx + 34, ly + 4, name.split(" (")[0]))
    o.append("</svg>")
    Path(path).write_text("\n".join(o), encoding="utf-8")


def _marker(kind, x, y, k):
    fill = "black" if k % 2 == 0 else "white"
    if kind == "square":
        return '<rect x="%.1f" y="%.1f" width="7" height="7" fill="%s" stroke="black"/>' % (x - 3.5, y - 3.5, fill)
    if kind == "triangle":
        return '<polygon points="%.1f,%.1f %.1f,%.1f %.1f,%.1f" fill="%s" stroke="black"/>' % (x, y - 4.5, x - 4, y + 3, x + 4, y + 3, fill)
    if kind == "diamond":
        return '<polygon points="%.1f,%.1f %.1f,%.1f %.1f,%.1f %.1f,%.1f" fill="%s" stroke="black"/>' % (
            x, y - 5, x + 4, y, x, y + 5, x - 4, y, fill)
    if kind == "cross":
        return '<path d="M%.1f %.1fL%.1f %.1fM%.1f %.1fL%.1f %.1f" stroke="black" stroke-width="1.5"/>' % (
            x - 4, y - 4, x + 4, y + 4, x - 4, y + 4, x + 4, y - 4)
    return '<circle cx="%.1f" cy="%.1f" r="3.8" fill="%s" stroke="black"/>' % (x, y, fill)


def svg_horizon(path, res, names, title=""):
    series = [(n, [(h * DT, (res[n].get("h%d" % h) or {}).get("pos_mean_m")) for h in HORIZONS]) for n in names]
    svg_lines(path, series, "горизонт прогнозу, с", "похибка положення, м", title)


def svg_bars(path, results, names, metric="pos_mean_m", unit="м", title=""):
    W, H, ml, mb, mt = 640, 340, 60, 60, 40
    groups = list(HORIZONS)
    vals = [[(results[n].get("h%d" % h) or {}).get(metric, 0.0) for h in groups] for n in names]
    raw = max(max(v) for v in vals) * 1.1 or 1.0
    mag = 10 ** math.floor(math.log10(raw))
    vmax = next(m * mag for m in (1, 2, 2.5, 5, 10) if m * mag >= raw)
    gw = (W - ml - 20) / len(groups)
    bw = gw * 0.8 / len(names)
    o = ['<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" font-family="Times New Roman" font-size="13">' % (W, H),
         '<rect width="100%" height="100%" fill="white"/>',
         '<text x="%d" y="22" font-size="15" font-weight="bold">%s</text>' % (ml, title)]
    for i in range(6):
        v = vmax * i / 5
        y = H - mb - (H - mb - mt) * i / 5
        o.append('<line x1="%d" x2="%d" y1="%.1f" y2="%.1f" stroke="#e5e7eb"/>' % (ml, W - 20, y, y))
        o.append('<text x="%d" y="%.1f" text-anchor="end">%.3g</text>' % (ml - 6, y + 4, v))
    for gi, h in enumerate(groups):
        x0 = ml + gi * gw + gw * 0.1
        o.append('<text x="%.1f" y="%d" text-anchor="middle">%.1f с</text>' % (ml + gi * gw + gw / 2, H - mb + 18, h * DT))
        for ni, n in enumerate(names):
            v = vals[ni][gi]
            bh = (H - mb - mt) * v / vmax
            o.append('<rect x="%.1f" y="%.1f" width="%.1f" height="%.1f" fill="%s"/>' % (
                x0 + ni * bw, H - mb - bh, bw - 2, bh, COLORS.get(n, "#666")))
    lx = ml
    for n in names:
        o.append('<rect x="%d" y="%d" width="12" height="12" fill="%s"/><text x="%d" y="%d">%s</text>' % (
            lx, H - 24, COLORS.get(n, "#666"), lx + 16, H - 14, n.split(" (")[0]))
        lx += 16 + 8 * len(n.split(" (")[0]) + 14
    o.append('<text x="14" y="%d" transform="rotate(-90 14 %d)" text-anchor="middle">%s</text>' % (H // 2, H // 2, unit))
    o.append("</svg>")
    Path(path).write_text("\n".join(o), encoding="utf-8")


def svg_traj(path, ep, models, k0=None, H=20, title=""):
    rows = ep["rows"]
    k0 = k0 if k0 is not None else HIST
    H = min(H, len(rows) - k0 - 1)
    a = rows[k0]
    c, s = math.cos(a["th"]), math.sin(a["th"])
    truth = []
    for k in range(k0, k0 + H + 1):
        dx, dy = rows[k]["x"] - a["x"], rows[k]["y"] - a["y"]
        truth.append((c * dx + s * dy, -s * dx + c * dy))
    lines = {"truth": truth}
    for m in models:
        pts = [(0.0, 0.0)]
        for h in range(1, H + 1):
            p, _ = rollout(m, rows, k0, h)
            pts.append((p[0], p[1]))
        lines[m.name] = pts
    allp = [p for v in lines.values() for p in v]
    xmin, xmax = min(p[0] for p in allp), max(p[0] for p in allp)
    ymin, ymax = min(p[1] for p in allp), max(p[1] for p in allp)
    span = max(xmax - xmin, ymax - ymin, 0.2) * 1.15
    cx, cy = (xmin + xmax) / 2, (ymin + ymax) / 2
    W = 420
    sc = (W - 60) / span

    def P(p):
        return (W / 2 + (p[0] - cx) * sc, W / 2 + 10 - (p[1] - cy) * sc)
    o = ['<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" font-family="Times New Roman" font-size="12">' % (W, W + 100),
         '<rect width="100%" height="100%" fill="white"/>',
         '<text x="10" y="18" font-size="14" font-weight="bold">%s</text>' % title]
    for n, pts in lines.items():
        d = " ".join("%.1f,%.1f" % P(p) for p in pts)
        o.append('<polyline points="%s" fill="none" stroke="%s" stroke-width="%s"%s/>' % (
            d, COLORS.get(n, "#666"), "3" if n == "truth" else "2", ' stroke-dasharray="6 4"' if n != "truth" else ""))
    x0, y0 = P((0, 0))
    o.append('<circle cx="%.1f" cy="%.1f" r="4" fill="#111827"/>' % (x0, y0))
    ly = W + 14
    for n in lines:
        o.append('<line x1="10" x2="34" y1="%d" y2="%d" stroke="%s" stroke-width="3"/><text x="40" y="%d">%s</text>' % (
            ly, ly, COLORS.get(n, "#666"), ly + 4, "Фактична траєкторія (LiDAR)" if n == "truth" else n))
        ly += 15
    o.append('<text x="%d" y="%d" text-anchor="end">масштаб: %.2f м по ширині</text>' % (W - 8, W + 2, span))
    o.append("</svg>")
    Path(path).write_text("\n".join(o), encoding="utf-8")


# ============================================================================
#  Main pipeline
# ============================================================================
def find_dataset_runs(results_dir):
    out = []
    for d in sorted(Path(results_dir).glob("wave_rover_test_*")):
        if not d.is_dir():
            continue
        try:
            meta = json.loads((d / "run_meta.json").read_text(encoding="utf-8"))
        except Exception:
            continue
        if (meta.get("options") or {}).get("mode") == "dataset" and (d / "lidar_scans.jsonl.gz").exists():
            out.append(d)
    for d in sorted(Path(results_dir).glob("freedrive_*")):     # v2.10: episodes recorded during free driving
        if (d / "episodes.jsonl").exists() and (d / "run_meta.json").exists():
            out.append(d)
    return out


def _unzip(p, tmp):
    z = zipfile.ZipFile(p)
    dst = tmp / Path(p).stem
    z.extractall(dst)
    sub = [x for x in dst.rglob("run_meta.json")]
    return sub[0].parent if sub else dst


def run(inputs=None, out_root=None, log=print, progress=None, seed=1, surface=None):
    t_all = time.time()
    out_root = Path(out_root or HERE / "results")
    stamp = time.strftime("%Y%m%d_%H%M%S")
    outdir = out_root / ("learn_%s" % stamp)
    outdir.mkdir(parents=True, exist_ok=True)
    tmp = outdir / "_in"
    dirs = []
    for p in inputs or []:
        p = Path(p)
        if p.suffix == ".zip":
            tmp.mkdir(exist_ok=True)
            dirs.append(_unzip(p, tmp))
        elif p.is_dir():
            dirs.append(p)
    if not inputs:
        dirs = find_dataset_runs(out_root)
    if not dirs:
        raise RuntimeError("немає результатів тесту «Е. Датасет» — спершу виконайте його (бажано 2–3 рази)")
    log("Навчання моделей прогнозу руху: %d результатів датасету" % len(dirs))

    def prog(x, msg):
        if progress:
            progress(x, msg)
        log(msg)
    eps = []
    for i, d in enumerate(dirs):
        prog(0.05 + 0.45 * i / len(dirs), "LiDAR-одометрія: %s" % d.name)
        eps += episodes_of(d, log=log)
    eps = [e for e in eps if e["lidar_share"] >= 0.6 and len(e["rows"]) > HIST + HORIZONS[-1] + 2]
    if surface:
        other = sorted(set(e["surface"] for e in eps if e["surface"].strip().lower() != surface.strip().lower()))
        eps_other = [e for e in eps if e["surface"].strip().lower() != surface.strip().lower()]
        eps = [e for e in eps if e["surface"].strip().lower() == surface.strip().lower()]
        log("Покриття «%s»: %d епізодів (інші покриття: %s — лише для перевірки перенесення)" % (
            surface, len(eps), ", ".join(other) or "немає"))
    else:
        eps_other = []
    if len(eps) < 4:
        raise RuntimeError("замало епізодів з надійною LiDAR-одометрією (%d) — потрібно щонайменше 4" % len(eps))
    surfaces = sorted(set(e["surface"] for e in eps))
    vshare = volt_share(eps)
    use_volt = vshare >= 0.9
    vs_all = [r["V"] for e in eps for r in e["rows"] if r.get("V")]
    volt = {"used": use_volt, "share": round(vshare, 3), "vref": VREF,
            "v_min": round(min(vs_all), 2) if vs_all else None, "v_max": round(max(vs_all), 2) if vs_all else None}
    log("Напруга батареї в даних: %s–%s В; нормування команд до %.0f В: %s" % (
        volt["v_min"], volt["v_max"], VREF, "так" if use_volt else "ні (мало даних про напругу)"))
    eps_raw = eps
    eps = variant(eps_raw, volt=use_volt)
    eps_other = variant(eps_other, volt=use_volt)
    train, test = split(eps, seed=seed)
    # validation for early stopping: one training episode out
    val = train[-1:]
    tr_core = train[:-1] if len(train) > 2 else train
    X, Y, _ = dataset(tr_core)
    Xv, Yv, _ = dataset(val)
    Xa, Ya, _ = dataset(train)
    log("Епізодів: %d (навчання %d, тест %d); прикладів навчання: %d; покриття: %s" % (
        len(eps), len(train), len(test), len(Xa), ", ".join(surfaces)))
    prog(0.55, "Фізична модель")
    t = time.time()
    phys = PhysModel().fit(Xa, Ya)
    times = {phys.name: time.time() - t}
    prog(0.60, "Лінійна ARX")
    t = time.time()
    arx = ARXModel().fit(Xa, Ya)
    times[arx.name] = time.time() - t
    prog(0.64, "Нейромережа (MLP)%s" % ("" if np is not None else " — без numpy, повільніше"))
    t = time.time()
    mlp = MLP(hidden=32, seed=seed).fit(X, Y, Xv=Xv, Yv=Yv)
    times[mlp.name] = time.time() - t
    prog(0.74, "Гібридна модель")
    t = time.time()
    hyb = Hybrid(hidden=24, seed=seed + 1, base=phys).fit(X, Y, Xv=Xv, Yv=Yv)
    times[hyb.name] = time.time() - t
    prog(0.80, "Градієнтний бустинг")
    t = time.time()
    gbt = GBT().fit(X, Y, Xv=Xv, Yv=Yv)
    times[gbt.name] = time.time() - t
    base = Persistence()
    models = [base, phys, arx, mlp, hyb, gbt]
    prog(0.86, "Оцінка на тестових епізодах")
    res = {m.name: evaluate(m, test) for m in models}
    res_train = {m.name: evaluate(m, train) for m in models[1:]}
    # inference cost and size
    f0 = X[len(X) // 2]
    infer, params, size_kb = {}, {}, {}
    for m in models[1:]:
        t = time.perf_counter()
        for _ in range(200):
            m.predict(f0)
        infer[m.name] = (time.perf_counter() - t) / 200 * 1000
        params[m.name] = n_params(m)
        size_kb[m.name] = round(len(json.dumps(m.to_json())) / 1024.0, 1)
    # cross-surface transfer
    cross = []
    if len(surfaces) >= 2:
        for sa in surfaces:
            for sb in surfaces:
                if sa == sb:
                    continue
                tr = [e for e in eps if e["surface"] == sa]
                te = [e for e in eps if e["surface"] == sb]
                Xs, Ys, _ = dataset(tr)
                pm = PhysModel().fit(Xs, Ys)
                mm = MLP(hidden=32, seed=seed).fit(Xs, Ys, epochs=200 if np is not None else 30)
                cross.append({"train": sa, "test": sb, pm.name: evaluate(pm, te).get("h10"), mm.name: evaluate(mm, te).get("h10")})
    for sb in sorted(set(e["surface"] for e in eps_other)):
        te = [e for e in eps_other if e["surface"] == sb]
        cross.append({"train": ", ".join(surfaces), "test": sb, phys.name: evaluate(phys, te).get("h10"),
                      mlp.name: evaluate(mlp, te).get("h10")})
    prog(0.94, "Звіт і графіки")
    names = [m.name for m in models]
    svg_bars(outdir / "pos_error.svg", res, names, "pos_mean_m", "м", "Середня похибка положення на тестових епізодах")
    svg_bars(outdir / "head_error.svg", res, names, "head_mean_deg", "°", "Середня похибка курсу на тестових епізодах")
    # illustrative window: the test segment with the longest actual path over 3 s
    Hx = 30
    best = None
    for e in test:
        rows = e["rows"]
        for k0 in range(HIST, len(rows) - Hx - 1, 3):
            pl = sum(math.hypot(rows[k + 1]["x"] - rows[k]["x"], rows[k + 1]["y"] - rows[k]["y"]) for k in range(k0, k0 + Hx))
            if best is None or pl > best[0]:
                best = (pl, e, k0)
    if best:
        svg_traj(outdir / "trajectory_example.svg", best[1], models[1:], k0=best[2], H=Hx,
                 title="Прогноз на 3 с без корекції, тестовий епізод %s" % best[1]["ep"])
    u_lin = sorted(abs(0.5 * (f[2] + f[3])) for f in Xa if f[2] * f[3] > 0)
    u_spin = sorted(abs(0.5 * (f[3] - f[2])) for f in Xa if f[2] * f[3] < 0)
    rng_ = {"u_max": round(u_lin[int(0.98 * (len(u_lin) - 1))], 3) if u_lin else None,
            "spin_max": round(u_spin[int(0.98 * (len(u_spin) - 1))], 3) if u_spin else None}
    mj = {m.name: dict(m.to_json(), train_range=rng_) for m in models}
    if use_volt:
        for n in mj:
            if n != base.name:
                mj[n]["volt_ref"] = VREF
    json.dump(mj, open(outdir / "models.json", "w", encoding="utf-8"), ensure_ascii=False)
    with open(outdir / "samples_10hz.csv", "w", encoding="utf-8") as f:
        f.write("run,episode,surface,split,t,x,y,th,v,vy,w,w_lidar,L,R,batt_v\n")
        test_ids = set((e["run"], e["ep"]) for e in test)
        for e in eps_raw:
            sp = "test" if (e["run"], e["ep"]) in test_ids else "train"
            for r in e["rows"]:
                f.write("%s,%s,%s,%s,%.3f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%s\n" % (
                    e["run"], e["ep"], e["surface"], sp, r["t"], r["x"], r["y"], r["th"], r["v"], r["vy"], r["w"],
                    r["w_lid"], r["L"], r["R"], "%.2f" % r["V"] if r.get("V") else ""))
    meta = {"version": "2.9", "started": stamp, "options": {"mode": "learn", "surface": surface or ", ".join(surfaces)},
            "aborted": None,
            "inputs": [str(d) for d in dirs], "numpy": bool(np is not None), "episodes": len(eps),
            "train": [(e["run"], e["ep"]) for e in train], "test": [(e["run"], e["ep"]) for e in test]}
    json.dump(meta, open(outdir / "run_meta.json", "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    svg_horizon(outdir / "horizon.svg", res, names[1:], "Похибка прогнозу положення залежно від горизонту")
    rep = report(res, res_train, times, infer, cross, phys, eps, train, test, surfaces, len(Xa), time.time() - t_all, mlp, rng_,
                 params=params, size_kb=size_kb, volt=volt, gbt=gbt)
    (outdir / "report.md").write_text(rep, encoding="utf-8")
    summary = {"test": res, "train": res_train, "train_time_s": times, "infer_ms": infer, "cross_surface": cross,
               "phys_params": phys.p, "train_range": rng_, "params": params, "size_kb": size_kb, "volt": volt,
               "surface": surface or ", ".join(surfaces), "episodes": {"train": len(train), "test": len(test)}}
    json.dump(summary, open(outdir / "summary.json", "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    if tmp.exists():
        import shutil
        shutil.rmtree(tmp, ignore_errors=True)
    zp = out_root / (outdir.name + ".zip")
    with zipfile.ZipFile(zp, "w", zipfile.ZIP_DEFLATED) as z:
        for p in sorted(outdir.rglob("*")):
            if p.is_file():
                z.write(p, Path(outdir.name) / p.relative_to(outdir))
    prog(1.0, "Готово: %s" % zp.name)
    return {"zip": str(zp), "outdir": str(outdir), "summary": summary}


def _load_eps(inputs, out_root, log, prog):
    tmp = None
    dirs = []
    for p in inputs or []:
        p = Path(p)
        if p.suffix == ".zip":
            tmp = tmp or (out_root / ("_in_%d" % os.getpid()))
            tmp.mkdir(parents=True, exist_ok=True)
            dirs.append(_unzip(p, tmp))
        elif p.is_dir():
            dirs.append(p)
    if not inputs:
        dirs = find_dataset_runs(out_root)
    if not dirs:
        raise RuntimeError("немає результатів тесту «Е. Датасет»")
    eps = []
    for i, d in enumerate(dirs):
        prog(0.02 + 0.33 * i / len(dirs), "LiDAR-одометрія: %s" % d.name)
        eps += episodes_of(d, log=log)
    eps = [e for e in eps if e["lidar_share"] >= 0.6 and len(e["rows"]) > HIST + HORIZONS[-1] + 2]
    return eps, tmp


def _skey(x):
    return " ".join(str(x or "").split()).strip().lower()


def _fit_pair(train, seed, epochs):
    """Physical model and MLP on a list of episodes (one episode kept for early stopping)."""
    val = train[-1:]
    core = train[:-1] if len(train) > 2 else train
    X, Y, _ = dataset(core)
    Xv, Yv, _ = dataset(val)
    Xa, Ya, _ = dataset(train)
    return PhysModel().fit(Xa, Ya), MLP(hidden=32, seed=seed).fit(X, Y, epochs=epochs, Xv=Xv, Yv=Yv)


def _tr_row(train, test, added, ph, ml, dtest):
    a, b = evaluate(ph, dtest).get("h20") or {}, evaluate(ml, dtest).get("h20") or {}
    return {"train": train, "test": test, "added": added, ph.name: a.get("pos_mean_m"), ml.name: b.get("pos_mean_m"),
            "head": {ph.name: a.get("head_mean_deg"), ml.name: b.get("head_mean_deg")}}


def research(inputs=None, out_root=None, log=print, progress=None, seed=1, surface=None):
    """Additional study for the article: ablation, amount of data, transfer between surfaces, error vs horizon."""
    global HIST, HORIZONS
    t_all = time.time()
    out_root = Path(out_root or HERE / "results")
    stamp = time.strftime("%Y%m%d_%H%M%S")
    outdir = out_root / ("research_%s" % stamp)
    outdir.mkdir(parents=True, exist_ok=True)

    def prog(x, msg):
        if progress:
            progress(x, msg)
        log(msg)
    H0, HZ0 = HIST, HORIZONS
    HORIZONS = (5, 10, 20, 30, 50)
    try:
        eps_all, tmp = _load_eps(inputs, out_root, log, prog)
        cnt = {}
        for e in eps_all:
            cnt[e["surface"]] = cnt.get(e["surface"], 0) + 1
        cur = surface or (max(cnt, key=cnt.get) if cnt else None)
        mine = [e for e in eps_all if _skey(e["surface"]) == _skey(cur)]
        if len(mine) < 4:
            raise RuntimeError("на покритті «%s» замало епізодів (%d), потрібно щонайменше 4" % (cur, len(mine)))
        use_volt = volt_share(mine) >= 0.9
        ep_n = 250 if np is not None else 40
        R = {"surface": cur, "episodes": cnt, "volt_used": use_volt, "numpy": np is not None}
        # ---- A. ablation
        prog(0.38, "Абляція")
        variants = [("Повна модель", use_volt, True, H0)]
        if use_volt:
            variants.append(("Без урахування напруги", False, True, H0))
        variants += [("Без історії команд", use_volt, True, 1), ("ω з LiDAR замість гіроскопа", use_volt, False, H0)]
        abl = []
        for vi, (vn, vo, gy, hi) in enumerate(variants):
            prog(0.38 + 0.2 * vi / len(variants), "Абляція: %s" % vn)
            HIST = hi
            ev = variant(mine, volt=vo, gyro=gy)
            tr, te = split(ev, seed=seed)
            ph, ml = _fit_pair(tr, seed, ep_n)
            row = {"variant": vn}
            for m in (ph, ml):
                r_ = evaluate(m, te)
                row[m.name] = {h: (r_.get("h%d" % h) or {}).get("pos_mean_m") for h in (10, 20)}
                row[m.name]["head20"] = (r_.get("h20") or {}).get("head_mean_deg")
            abl.append(row)
            HIST = H0
        R["ablation"] = abl
        # ---- B. amount of data
        ev = variant(mine, volt=use_volt)
        tr, te = split(ev, seed=seed)
        curve = []
        for fi, frac in enumerate((0.25, 0.5, 0.75, 1.0)):
            n = max(2, int(round(frac * len(tr))))
            prog(0.58 + 0.12 * fi / 4, "Обсяг даних: %d епізодів" % n)
            ph, ml = _fit_pair(tr[:n], seed, ep_n)
            ep_, em_ = evaluate(ph, te).get("h20") or {}, evaluate(ml, te).get("h20") or {}
            curve.append({"episodes": n, "minutes": round(sum(len(e["rows"]) for e in tr[:n]) * DT / 60.0, 1),
                          ph.name: ep_.get("pos_mean_m"), ml.name: em_.get("pos_mean_m"),
                          "head": {ph.name: ep_.get("head_mean_deg"), ml.name: em_.get("head_mean_deg")}})
        R["data_curve"] = curve
        # ---- C. transfer between surfaces (with and without a few episodes of the new floor)
        trans = []
        others = [sf for sf, c in cnt.items() if _skey(sf) != _skey(cur) and c >= 3]
        for oi, other in enumerate(others):
            src_all = variant([e for e in eps_all if _skey(e["surface"]) == _skey(other)], volt=use_volt)
            for src_name, src, dst_name, dst in ((other, src_all, cur, ev), (cur, ev, other, src_all)):
                pool, dtest = split(dst, test_share=0.5, seed=seed)
                for k in (0, 1, 2, 4):
                    if k > len(pool):
                        continue
                    prog(0.70 + 0.15 * oi / max(1, len(others)), "Перенесення %s → %s, +%d еп." % (src_name, dst_name, k))
                    ph, ml = _fit_pair(src + pool[:k], seed, ep_n)
                    trans.append(_tr_row(src_name, dst_name, k, ph, ml, dtest))
                ph, ml = _fit_pair(pool, seed, ep_n)
                trans.append(_tr_row(dst_name + " (власні дані)", dst_name, len(pool), ph, ml, dtest))
        R["transfer"] = trans
        # ---- D. error vs horizon
        prog(0.86, "Похибка залежно від горизонту")
        ph, ml = _fit_pair(tr, seed, ep_n)
        Xa, Ya, _ = dataset(tr[:-1] if len(tr) > 2 else tr)
        Xv, Yv, _ = dataset(tr[-1:])
        hy = Hybrid(hidden=24, seed=seed + 1, base=ph).fit(Xa, Ya, epochs=ep_n, Xv=Xv, Yv=Yv)
        gb = GBT().fit(Xa, Ya, Xv=Xv, Yv=Yv)
        hor = {}
        for m in (Persistence(), ph, ml, hy, gb):
            r_ = evaluate(m, te)
            hor[m.name] = {str(h): {"pos_m": (r_.get("h%d" % h) or {}).get("pos_mean_m"),
                                    "head_deg": (r_.get("h%d" % h) or {}).get("head_mean_deg")} for h in HORIZONS}
        R["horizon"] = hor
        prog(0.95, "Звіт і графіки")
        names = [PhysModel.name, MLP.name]
        svg_lines(outdir / "data_curve.svg", [(n, [(c["minutes"], c[n]) for c in curve]) for n in names],
                  "обсяг навчальних даних, хв руху", "похибка положення за 2 с, м", "Точність залежно від обсягу даних")
        svg_lines(outdir / "horizon.svg", [(n, [(int(h) * DT, v["pos_m"]) for h, v in hor[n].items()]) for n in hor],
                  "горизонт прогнозу, с", "похибка положення, м", "Похибка прогнозу залежно від горизонту")
        for other in others:
            ser = []
            for src_name, dst_name in ((other, cur), (cur, other)):
                for n in names:
                    pts = [(t_["added"], (t_.get("head") or {}).get(n)) for t_ in trans if t_["train"] == src_name and t_["test"] == dst_name]
                    if pts:
                        ser.append(("%s → %s: %s" % (src_name, dst_name, n.split(" (")[0]), pts))
            fn = "transfer_%s.svg" % "".join(ch if ch.isalnum() else "_" for ch in other)
            svg_lines(outdir / fn, ser, "епізодів нового покриття, доданих до навчання", "похибка курсу за 2 с, °",
                      "Перенесення моделі між покриттями", xs_fmt="%d")
        (outdir / "report.md").write_text(research_report(R, time.time() - t_all), encoding="utf-8")
        json.dump(R, open(outdir / "summary.json", "w", encoding="utf-8"), ensure_ascii=False, indent=1)
        json.dump({"version": "2.9", "started": stamp, "options": {"mode": "research", "surface": cur}, "aborted": None},
                  open(outdir / "run_meta.json", "w", encoding="utf-8"), ensure_ascii=False, indent=1)
        if tmp is not None and tmp.exists():
            import shutil
            shutil.rmtree(tmp, ignore_errors=True)
        zp = out_root / (outdir.name + ".zip")
        with zipfile.ZipFile(zp, "w", zipfile.ZIP_DEFLATED) as z:
            for p in sorted(outdir.rglob("*")):
                if p.is_file():
                    z.write(p, Path(outdir.name) / p.relative_to(outdir))
        prog(1.0, "Готово: %s" % zp.name)
        return {"zip": str(zp), "outdir": str(outdir), "summary": R}
    finally:
        HIST, HORIZONS = H0, HZ0


def research_report(R, dt):
    P, M = PhysModel.name, MLP.name
    o = ["# Дослідження моделей прогнозу руху", "",
         "- Покриття: %s; епізодів за покриттями: %s; нормування за напругою: %s; numpy: %s; час: %.0f с" % (
             R["surface"], ", ".join("%s: %d" % kv for kv in R["episodes"].items()), "так" if R["volt_used"] else "ні",
             "так" if R["numpy"] else "ні", dt), "",
         "## Абляція: внесок складових моделі (тестові епізоди, середня похибка положення, м)", "",
         "| варіант | фізична, 1 с | фізична, 2 с | MLP, 1 с | MLP, 2 с | MLP: курс за 2 с, ° |", "|---|---|---|---|---|---|"]
    for a in R["ablation"]:
        o.append("| %s | %s | %s | %s | %s | %s |" % (a["variant"], _f(a[P][10]), _f(a[P][20]), _f(a[M][10]), _f(a[M][20]),
                                                     _f(a[M]["head20"], 2)))
    o += ["", "## Обсяг навчальних даних (похибка за 2 с: положення, м / курс, °)", "",
          "| епізодів | хв руху | фізична, м | MLP, м | фізична, ° | MLP, ° |", "|---|---|---|---|---|---|"]
    for c in R["data_curve"]:
        h = c.get("head") or {}
        o.append("| %d | %.1f | %s | %s | %s | %s |" % (c["episodes"], c["minutes"], _f(c[P]), _f(c[M]), _f(h.get(P), 2), _f(h.get(M), 2)))
    o += ["", "Графік: `data_curve.svg`.", ""]
    if R["transfer"]:
        o += ["## Перенесення між покриттями (похибка положення за 2 с, м)", "",
              "Модель навчена на одному покритті, до навчання додано k епізодів нового покриття; перевірка на епізодах нового "
              "покриття, яких модель не бачила. Похибка положення близька до шуму LiDAR-одометрії, тому чутливіша метрика — курс.",
              "", "| навчання | перевірка | +епізодів | фізична, м | MLP, м | фізична, ° | MLP, ° |", "|---|---|---|---|---|---|---|"]
        for t_ in R["transfer"]:
            h = t_.get("head") or {}
            o.append("| %s | %s | %d | %s | %s | %s | %s |" % (t_["train"], t_["test"], t_["added"], _f(t_[P]), _f(t_[M]),
                                                          _f(h.get(P), 2), _f(h.get(M), 2)))
        o += ["", "Графіки: `transfer_*.svg`.", ""]
    else:
        o += ["## Перенесення між покриттями", "", "Потрібні дані «Е. Датасет» щонайменше з двох покриттів (≥3 епізоди на кожному).", ""]
    o += ["## Похибка залежно від горизонту прогнозу (положення, м)", ""]
    hs = list(next(iter(R["horizon"].values())).keys())
    o += ["| модель | " + " | ".join(("%.1f с" % (int(h) * DT)).replace(".", ",") for h in hs) + " |", "|---|" + "---|" * len(hs)]
    for n, v in R["horizon"].items():
        o.append("| %s | %s |" % (n, " | ".join(_f(v[h]["pos_m"]) for h in hs)))
    o += ["", "Графік: `horizon.svg`."]
    return "\n".join(o) + "\n"


def _f(x, nd=3):
    return "-" if x is None else ("%.*f" % (nd, x))


def report(res, res_train, times, infer, cross, phys, eps, train, test, surfaces, n_train, dt_all, mlp, summary_range=None,
           params=None, size_kb=None, volt=None, gbt=None):
    o = ["# Моделі прогнозу руху: порівняння", "",
         "- Епізодів: %d (навчання %d, тест %d, розбиття за епізодами); прикладів навчання: %d; крок моделі %.1f с; історія команд %.1f с" % (
             len(eps), len(train), len(test), n_train, DT, HIST * DT),
         "- Покриття: %s; numpy: %s; час навчання і оцінки: %.0f с" % (", ".join(surfaces), "так" if np is not None else "ні", dt_all),
         "- Фактична траєкторія: LiDAR-одометрія (ICP між сканами, компенсація спотворення сканів за гіроскопом), кутова швидкість: гіроскоп.",
         "", "## Тест: похибка прогнозу траєкторії (епізоди, яких моделі не бачили)", "",
         "| модель | крок: v, м/с | крок: ω, °/с | 0,5 с: положення, м | 1 с: положення, м | 2 с: положення, м | 5 с: положення, м | 2 с: курс, ° | 2 с: курс P90, ° |",
         "|---|---|---|---|---|---|---|---|---|"]
    for n, r in res.items():
        o.append("| %s | %s | %s | %s | %s | %s | %s | %s | %s |" % (
            n, _f(r["one_step_rmse_v_mps"], 4), _f(r["one_step_rmse_w_dps"], 2),
            _f((r.get("h5") or {}).get("pos_mean_m")), _f((r.get("h10") or {}).get("pos_mean_m")),
            _f((r.get("h20") or {}).get("pos_mean_m")), _f((r.get("h50") or {}).get("pos_mean_m")),
            _f((r.get("h20") or {}).get("head_mean_deg"), 2), _f((r.get("h20") or {}).get("head_p90_deg"), 2)))
    if volt:
        o += ["", "Напруга батареї в даних: %s–%s В. %s" % (
            volt.get("v_min"), volt.get("v_max"),
            "Команди нормовано до %.0f В (швидкість мотора пропорційна команді × напрузі), моделі враховують поточну напругу." % volt["vref"]
            if volt.get("used") else "Нормування за напругою не застосовано: у даних мало вимірювань напруги.")]
    o += ["", "Графіки: `pos_error.svg`, `head_error.svg`, `horizon.svg`, `trajectory_example.svg`.", "",
          "## Навчальні епізоди (для контролю перенавчання)", "",
          "| модель | 1 с: положення, м | 2 с: положення, м | 2 с: курс, ° |", "|---|---|---|---|"]
    for n, r in res_train.items():
        o.append("| %s | %s | %s | %s |" % (n, _f((r.get("h10") or {}).get("pos_mean_m")), _f((r.get("h20") or {}).get("pos_mean_m")),
                                          _f((r.get("h20") or {}).get("head_mean_deg"), 2)))
    o += ["", "## Обчислювальна вартість (на цьому комп'ютері)", "",
          "| модель | параметрів | розмір, КБ | навчання, с | прогноз одного кроку, мс | частка циклу керування 20 мс |",
          "|---|---|---|---|---|---|"]
    for n in infer:
        o.append("| %s | %s | %s | %s | %s | %s %% |" % (n, (params or {}).get(n, "-"), (size_kb or {}).get(n, "-"),
                                                     _f(times.get(n), 1), _f(infer[n], 3), _f(100 * infer[n] / 20.0, 1)))
    o.append("")
    o.append("MLP: %d прихованих нейронів (tanh), епох: %s, рання зупинка за валідаційним епізодом." % (mlp.h, getattr(mlp, "epochs_run", "?")))
    if gbt is not None:
        o.append("Градієнтний бустинг: дерева глибини %d, крок навчання %.2f, дерев (v, ω): %s, рання зупинка за валідаційним епізодом." % (
            gbt.depth, gbt.lr, gbt.epochs_run))
    if cross:
        o += ["", "## Перенесення між покриттями (прогноз на 1 с, положення, м)", "",
              "| навчання | тест | фізична | MLP |", "|---|---|---|---|"]
        for c in cross:
            o.append("| %s | %s | %s | %s |" % (c["train"], c["test"], _f((c.get(PhysModel.name) or {}).get("pos_mean_m")),
                                              _f((c.get(MLP.name) or {}).get("pos_mean_m"))))
    p = phys.p
    o += ["", "## Параметри фізичної моделі (підібрані на навчальних даних)", "",
          "- K = %.3f м/с на од.; u0 = %.3f; kΔ = %.2f рад/с на од.; власна кривина c = %.3f рад/м; затримка %d крок(и); "
          "a_v = %.2f, a_ω = %.2f (за крок %.1f с)" % (p["K"], p["u0"], p["kd"], p["c"], p["d"], p["av"], p["aw"], DT),
          "- поворот на місці (|Δ| → рад/с): %s" % ", ".join("%.2f→%.2f" % (a, b) for a, b in p["spin"]), "",
          "## Епізоди", "", "| результат | епізод | покриття | частка сканів з ICP | частина |", "|---|---|---|---|---|"]
    for e in eps:
        o.append("| %s | %s | %s | %.2f | %s |" % (e["run"], e["ep"], e["surface"], e["lidar_share"], "тест" if e in test else "навчання"))
    o += ["", "Моделі навчені на командах до |u| = %s (рух) і %s (поворот на місці); за цими межами прогноз ненадійний." % (
        (summary_range or {}).get("u_max"), (summary_range or {}).get("spin_max"))] if summary_range else []
    o += ["", "Таблиця всіх прикладів з кроком 0,1 с: `samples_10hz.csv`; ваги моделей: `models.json`."]
    return "\n".join(o) + "\n"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("inputs", nargs="*")
    ap.add_argument("--odom-check", metavar="DIR")
    ap.add_argument("--anchors", action="store_true", help="з прив'язкою до стартового скану в зупинках")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--progress", action="store_true", help="рядки @@P для веб-сторінки")
    ap.add_argument("--surface", help="навчати лише на цьому покритті")
    ap.add_argument("--research", action="store_true", help="дослідження: абляція, обсяг даних, перенесення, горизонт")
    a = ap.parse_args()
    fn = research if a.research else run
    if a.odom_check:
        od, rows = odom_check(a.odom_check, anchors=a.anchors)
        for r in rows:
            print(r)
        if rows:
            print("середня похибка одометрії в точках зупинки: %.3f м, %.2f°" % (
                sum(r["err_m"] for r in rows) / len(rows), sum(abs(r["err_deg"]) for r in rows) / len(rows)))
        return
    if a.progress:
        def pr(x, msg):
            print("@@P %.3f %s" % (x, msg), flush=True)
        try:
            r = fn(a.inputs or None, seed=a.seed, log=lambda m: print(m, flush=True), progress=pr, surface=a.surface)
        except Exception as e:
            print("@@ERR %s" % e, flush=True)
            sys.exit(2)
        print("@@DONE %s" % Path(r["zip"]).name, flush=True)
        return
    r = fn(a.inputs or None, seed=a.seed, surface=a.surface)
    print(open(Path(r["outdir"]) / "report.md", encoding="utf-8").read())
    print("Архів:", r["zip"])


if __name__ == "__main__":
    main()
