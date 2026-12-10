#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Аналіз результатів rover_test.py → report.md + summary.json.
Лише стандартна бібліотека. Можна запускати окремо:
    python3 rover_analysis.py results/wave_rover_test_YYYYmmdd_HHMMSS
"""
import gzip
import json
import math
import statistics as st
import sys
import time
from pathlib import Path

YAW_NAMES = ("y", "yaw", "yaw_deg", "heading", "heading_deg", "head")
GZ_NAMES = ("gz", "gyro_z", "gyr_z", "gyroz", "wz", "g_z", "gyrz")
ROLL_NAMES = ("r", "roll", "roll_deg")
PITCH_NAMES = ("p", "pitch", "pitch_deg")


# --------------------------------------------------------------------------- utils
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
    """Single-letter names (r, p, y) must match case exactly: 'R' is the right-motor command."""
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


def linfit(xs, ys):
    n = len(xs)
    if n < 2:
        return None, None
    mx, my = sum(xs) / n, sum(ys) / n
    sxx = sum((x - mx) ** 2 for x in xs)
    if sxx <= 0:
        return None, None
    a = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sxx
    return a, my - a * mx


def r2(x, nd=3):
    if x is None:
        return None
    try:
        if not math.isfinite(x):
            return None
    except TypeError:
        return x
    return round(x, nd)


def mean(v):
    return sum(v) / len(v) if v else None


def std(v):
    return st.pstdev(v) if len(v) >= 2 else None


def median(v):
    return st.median(v) if v else None


def pct(v, p):
    if not v:
        return None
    s = sorted(v)
    i = min(len(s) - 1, max(0, int(round(p / 100.0 * (len(s) - 1)))))
    return s[i]


def wrap180(a):
    return ((a + 180.0) % 360.0) - 180.0


# --------------------------------------------------------------------------- loading
def load(outdir):
    outdir = Path(outdir)
    meta = json.loads((outdir / "run_meta.json").read_text(encoding="utf-8"))
    events = [json.loads(l) for l in (outdir / "events.jsonl").read_text(encoding="utf-8").splitlines() if l.strip()]
    rx, tx, raw_by_T = [], [], {}
    with gzip.open(outdir / "serial.jsonl.gz", "rt", encoding="utf-8") as f:
        for line in f:
            try:
                rec = json.loads(line)
            except Exception:
                continue
            s = rec.get("s", "")
            try:
                obj = json.loads(s)
            except Exception:
                obj = None
            if rec.get("d") == "tx":
                if isinstance(obj, dict):
                    tx.append((rec["t"], obj))
            else:
                if isinstance(obj, dict):
                    rx.append((rec["t"], obj))
                    T = obj.get("T", "?")
                    raw_by_T.setdefault(str(T), [])
                    if len(raw_by_T[str(T)]) < 2:
                        raw_by_T[str(T)].append(s[:400])
                else:
                    raw_by_T.setdefault("non-json", [])
                    if len(raw_by_T["non-json"]) < 3:
                        raw_by_T["non-json"].append(s[:200])
    scans = []
    p = outdir / "lidar_scans.jsonl.gz"
    if p.exists():
        try:
            with gzip.open(p, "rt", encoding="utf-8") as f:
                for line in f:
                    try:
                        scans.append(json.loads(line))
                    except Exception:
                        pass
        except (EOFError, OSError):
            pass
    elif (outdir / COMPACT_SCANS).exists():            # analysis pack (v2.10): compact lossless-to-0.01° scans
        scans = read_compact_scans(outdir / COMPACT_SCANS)
    return meta, events, rx, tx, raw_by_T, scans


# --------------------------------------------------------------------------- compact scan file (analysis pack)
COMPACT_SCANS = "lidar_scans.rsc"


def write_compact_scans(src_gz, dst):
    """lidar_scans.jsonl.gz -> compact file (~4x smaller): angles to 0.01°, distances to 1 mm, quality kept.
    Layout: zlib( JSON header line {"t0":[],"t1":[],"n":[]} + angle deltas int16 + distance deltas int16 (overflow
    escaped) + quality uint8 )."""
    import array
    import zlib
    t0s, t1s, ns = [], [], []
    A, D, Q = array.array("h"), array.array("h"), bytearray()
    big = []                                       # (global index, value) of distance deltas outside int16
    with gzip.open(src_gz, "rt", encoding="utf-8") as f:
        for line in f:
            try:
                sc = json.loads(line)
            except Exception:
                continue
            a = [int(round(x * 100)) % 36000 for x in sc["a"]]
            d = [int(round(x)) for x in sc["d"]]
            q = sc.get("q") or [0] * len(a)
            t0s.append(sc["t0"])
            t1s.append(sc["t1"])
            ns.append(len(a))
            pa, pd = 18000, 0
            for k in range(len(a)):
                A.append(((a[k] - pa + 18000) % 36000) - 18000)
                pa = a[k]
                dd = d[k] - pd
                pd = d[k]
                if -32767 <= dd <= 32767:
                    D.append(dd)
                else:
                    big.append((len(D), dd))
                    D.append(-32768)
                Q.append(max(0, min(255, int(q[k]))))
    head = json.dumps({"t0": t0s, "t1": t1s, "n": ns, "big": big}, separators=(",", ":")).encode()
    payload = head + b"\n" + A.tobytes() + D.tobytes() + bytes(Q)
    Path(dst).write_bytes(zlib.compress(payload, 9))
    return len(ns)


def read_compact_scans(path):
    import array
    import zlib
    raw = zlib.decompress(Path(path).read_bytes())
    i = raw.index(b"\n")
    h = json.loads(raw[:i])
    N = sum(h["n"])
    A = array.array("h")
    A.frombytes(raw[i + 1:i + 1 + 2 * N])
    D = array.array("h")
    D.frombytes(raw[i + 1 + 2 * N:i + 1 + 4 * N])
    Q = raw[i + 1 + 4 * N:i + 1 + 5 * N]
    big = dict((k, v) for k, v in h.get("big", []))
    out, k = [], 0
    for t0, t1, n in zip(h["t0"], h["t1"], h["n"]):
        a, d, q = [], [], []
        pa, pd = 18000, 0
        for j in range(n):
            pa = (pa + A[k]) % 36000
            dd = big.get(k, D[k]) if D[k] == -32768 else D[k]
            pd += dd
            a.append(pa / 100.0)
            d.append(float(pd))
            q.append(Q[k])
            k += 1
        out.append({"t0": t0, "t1": t1, "a": a, "d": d, "q": q})
    return out


# --------------------------------------------------------------------------- lidar geometry
def scan_points(sc, rmin=0.16, rmax=10.0):
    pts = []
    for a, d in zip(sc["a"], sc["d"]):
        if d <= 0:
            continue
        r = d / 1000.0
        if r < rmin or r > rmax:
            continue
        th = -math.radians(a)          # RPLIDAR: clockwise → CCW frame
        pts.append((r * math.cos(th), r * math.sin(th)))
    return pts


def profile(pts):
    prof = [0.0] * 360
    for x, y in pts:
        b = int(math.degrees(math.atan2(y, x)) % 360.0) % 360
        r = math.hypot(x, y)
        if prof[b] == 0.0 or r < prof[b]:
            prof[b] = r
    return prof


def rot_by_profile(A, B, max_shift=180):
    """Robot CCW rotation δ (deg) so that B[i-δ] ≈ A[i]."""
    costs = {}
    for s in range(-max_shift, max_shift + 1):
        tot, n = 0.0, 0
        for i in range(360):
            a = A[i]
            if a == 0.0:
                continue
            b = B[(i - s) % 360]
            if b == 0.0:
                continue
            tot += min(abs(a - b), 0.5)
            n += 1
        costs[s] = tot / n if n >= 60 else 9.0
    best = min(costs, key=costs.get)
    c0, cm, cp = costs[best], costs.get(best - 1), costs.get(best + 1)
    frac = 0.0
    if cm is not None and cp is not None and cm + cp - 2 * c0 > 1e-9:
        frac = 0.5 * (cm - cp) / (cm + cp - 2 * c0)
    return wrap180(best + frac), c0


def _grid(pts, res):
    inv = 1.0 / res
    g = set()
    fl = math.floor
    for x, y in pts:
        ix, iy = fl(x * inv), fl(y * inv)
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                g.add((ix + dx, iy + dy))
    return g


def _sub(pts, n):
    if len(pts) <= n:
        return pts
    k = len(pts) / float(n)
    return [pts[int(i * k)] for i in range(n)]


def _search(ref, cur, res, th0, thw, ths, tx0, ty0, tw, ts, npts):
    g = _grid(ref, res)
    inv = 1.0 / res
    fl = math.floor
    pts = _sub(cur, npts)
    nth = max(0, int(round(thw / ths)))
    nt = max(0, int(round(tw / ts)))
    best = None
    for i in range(-nth, nth + 1):
        th = th0 + i * ths
        c, s = math.cos(th), math.sin(th)
        rp = [(c * x - s * y, s * x + c * y) for x, y in pts]
        for j in range(-nt, nt + 1):
            tx = tx0 + j * ts
            for k in range(-nt, nt + 1):
                ty = ty0 + k * ts
                hit = 0
                for X, Y in rp:
                    if (fl((X + tx) * inv), fl((Y + ty) * inv)) in g:
                        hit += 1
                key = hit - 1e-4 * (abs(i) + abs(j) + abs(k))
                if best is None or key > best[0]:
                    best = (key, th, tx, ty, hit)
    return best[1], best[2], best[3], best[4] / float(len(pts) or 1)


def match(ref, cur, th0_deg, th_win_deg, t_win_m, t0=(0.0, 0.0)):
    """Find (tx, ty, dθ) such that p_ref = R(dθ) p_cur + t. Returns dict."""
    if len(ref) < 50 or len(cur) < 50:
        return None
    th = math.radians(th0_deg)
    tx, ty = t0
    th, tx, ty, _ = _search(ref, cur, 0.05, th, math.radians(th_win_deg), math.radians(1.0),
                            tx, ty, t_win_m, 0.05 if t_win_m > 0.2 else 0.03, 120)
    th, tx, ty, _ = _search(ref, cur, 0.015, th, math.radians(1.2), math.radians(0.3), tx, ty, 0.06, 0.01, 260)
    th, tx, ty, _ = _search(ref, cur, 0.008, th, math.radians(0.3), math.radians(0.1), tx, ty, 0.012, 0.003, 600)
    # quality = share of points within ~3-6 cm of the reference (tolerant to C1 range noise ±30 mm)
    _, _, _, q = _search(ref, cur, 0.03, th, 0.0, 1.0, tx, ty, 0.0, 1.0, 600)
    return {"tx": tx, "ty": ty, "dth_deg": math.degrees(th), "quality": q}


def rot_candidates(A, B, k=3, min_sep=20):
    """Top-k rotation hypotheses (deg) from profile correlation (robust when the rover moved far)."""
    costs = []
    for sft in range(-180, 180):
        tot, n = 0.0, 0
        for i in range(0, 360, 2):
            a = A[i]
            if a == 0.0:
                continue
            b = B[(i - sft) % 360]
            if b == 0.0:
                continue
            tot += min(abs(a - b), 0.5)
            n += 1
        costs.append((tot / n if n >= 40 else 9.0, sft))
    costs.sort()
    out = []
    for c, sft in costs:
        if all(abs(wrap180(sft - o)) >= min_sep for o in out):
            out.append(float(sft))
        if len(out) >= k:
            break
    return out


def match_global(ref, cur, prior_xy=(0.0, 0.0), prior_th=0.0, window=1.3):
    """Wide relocalisation: several heading hypotheses x coarse 10 cm grid, then fine refinement."""
    if len(ref) < 50 or len(cur) < 50:
        return None
    hyps = [wrap180(prior_th), wrap180(prior_th + 12), wrap180(prior_th - 12)]
    for h in rot_candidates(profile(ref), profile(cur)):
        if all(abs(wrap180(h - o)) > 8 for o in hyps):
            hyps.append(h)
    best = None
    for h in hyps:
        for cx, cy in (prior_xy, (0.0, 0.0)):
            th, tx, ty, q = _search(ref, cur, 0.10, math.radians(h), math.radians(8.0), math.radians(2.0),
                                    cx, cy, window, 0.10, 90)
            if best is None or q > best[3]:
                best = (th, tx, ty, q)
    th, tx, ty, _ = best
    m = match(ref, cur, math.degrees(th), 3.0, 0.12, t0=(tx, ty))
    return m


def merged_points(scs):
    pts = []
    for sc in scs:
        pts += scan_points(sc)
    return pts


# --------------------------------------------------------------------------- step-response fit
def fit_fopdt(ts, ys, t_on, K, t_end):
    """Fit y = K(1-exp(-(t-t_on-L)/tau)) for t>t_on+L. Returns (L, tau, rmse)."""
    pts = [(t - t_on, y) for t, y in zip(ts, ys) if t_on - 0.2 <= t <= t_end]
    if len(pts) < 6 or K is None or abs(K) < 1e-6:
        return None
    best = None
    for Li in range(0, 41):
        L = Li * 0.01
        for ti in range(2, 101):
            tau = ti * 0.01
            e = 0.0
            for dt, y in pts:
                m = 0.0 if dt < L else K * (1.0 - math.exp(-(dt - L) / tau))
                e += (y - m) ** 2
            if best is None or e < best[0]:
                best = (e, L, tau)
    rmse = math.sqrt(best[0] / len(pts))
    return best[1], best[2], rmse


# --------------------------------------------------------------------------- main analysis
def analyze(outdir, verbose=False):
    t_start = time.time()
    outdir = Path(outdir)
    meta, events, rx, tx, raw_by_T, scans = load(outdir)

    def log(msg):
        if verbose:
            print("  [аналіз] " + msg, flush=True)

    S = {"meta": {k: meta.get(k) for k in ("version", "started", "finished", "host", "python", "platform",
                                           "demo", "mcu_port", "lidar_port", "aborted", "plan", "os_release",
                                           "mcu_stats", "lidar_stats", "lidar_info")},
         "warnings": []}
    W = S["warnings"]
    ev = lambda kind: [e for e in events if e["kind"] == kind]

    # ---------------- protocol ----------------
    by_T = {}
    for t, o in rx:
        T = str(o.get("T", "?"))
        d = by_T.setdefault(T, {"n": 0, "keys": set(), "t": []})
        d["n"] += 1
        d["keys"] |= set(flatten(o).keys())
        d["t"].append(t)
    proto = {}
    for T, d in by_T.items():
        dts = [b - a for a, b in zip(d["t"], d["t"][1:])]
        proto[T] = {"count": d["n"], "keys": sorted(d["keys"]),
                    "median_dt_s": r2(median(dts), 4), "max_gap_s": r2(max(dts) if dts else None, 3),
                    "samples": raw_by_T.get(T, [])}
    if "non-json" in raw_by_T:
        proto["non-json"] = {"samples": raw_by_T["non-json"]}
    disc = {}
    for kind in ("disc_passive", "disc_poll50", "disc_stream"):
        e = ev(kind)
        if e:
            a, b = e[0]["t_from"], e[0]["t_to"]
            cnt = {}
            for t, o in rx:
                if a <= t <= b:
                    cnt[str(o.get("T", "?"))] = cnt.get(str(o.get("T", "?")), 0) + 1
            disc[kind] = {"duration_s": r2(b - a, 2), "rate_hz_by_T": {k: r2(v / (b - a), 2) for k, v in cnt.items()}}
    strat = ev("imu_strategy")
    S["protocol"] = {"by_T": proto, "discovery": disc, "imu_strategy": strat[0] if strat else None}
    tx_cmd = [(t, o) for t, o in tx if o.get("T") == 1]
    if len(tx_cmd) > 2:
        dts = [b[0] - a[0] for a, b in zip(tx_cmd, tx_cmd[1:])]
        S["protocol"]["tx_cmd_rate_hz"] = r2(1.0 / median(dts), 2) if median(dts) else None
    log("протокол: типи повідомлень %s" % sorted(proto.keys()))

    # ---------------- signals ----------------
    all_keys = set()
    for d in by_T.values():
        all_keys |= d["keys"]
    yaw_key = (strat[0].get("yaw_key") if strat else None) or pick_key(all_keys, YAW_NAMES)
    gz_key = (strat[0].get("gz_key") if strat else None) or pick_key(all_keys, GZ_NAMES)
    roll_key, pitch_key = pick_key(all_keys, ROLL_NAMES), pick_key(all_keys, PITCH_NAMES)

    def series(key):
        out = []
        if not key:
            return out
        for t, o in rx:
            f = flatten(o)
            if key in f:
                out.append((t, f[key]))
        return out

    yaw = series(yaw_key)
    gz = series(gz_key)
    yaw_u = list(zip([t for t, _ in yaw], unwrap_deg([v for _, v in yaw]))) if yaw else []
    S["signals"] = {"yaw_key": yaw_key, "gz_key": gz_key, "roll_key": roll_key, "pitch_key": pitch_key,
                    "yaw_samples": len(yaw), "gz_samples": len(gz)}
    if not yaw:
        W.append("ESP32 не повертає кут курсу (yaw) — ідентифікація лише за LiDAR.")
    if not gz:
        W.append("У телеметрії немає сирого гіроскопа gz — швидкість повороту рахується з похідної yaw "
                 "(гірше для τ). Варто додати стрім gz у прошивку ESP32.")

    def rate_in(seq, a, b):
        ts = [t for t, _ in seq if a <= t <= b]
        if len(ts) < 3:
            return None, None
        dts = [y - x for x, y in zip(ts, ts[1:])]
        return len(ts) / max(1e-3, b - a), max(dts)

    ph = {}
    for e in ev("phase_start"):
        end = [x for x in ev("phase_end") if x["name"] == e["name"]]
        ph[e["name"]] = (e["t"], end[0]["t"] if end else (rx[-1][0] if rx else e["t"]))
    rates = {}
    for name, (a, b) in ph.items():
        ry, gy = rate_in(yaw, a, b)
        rg, gg = rate_in(gz, a, b)
        rates[name] = {"yaw_hz": r2(ry, 1), "yaw_max_gap_s": r2(gy, 3), "gz_hz": r2(rg, 1), "gz_max_gap_s": r2(gg, 3)}
    S["signals"]["rates_by_phase"] = rates
    if "spins" in rates and rates["spins"]["yaw_hz"] and rates["spins"]["yaw_hz"] < 25:
        W.append("Частота IMU під час руху %.1f Гц — замало для точної оцінки τ (бажано ≥50 Гц)."
                 % rates["spins"]["yaw_hz"])

    # ---------------- static ----------------
    stat = {}
    for e in ev("static_window"):
        end = [x for x in ev("static_window_end") if x["label"] == e["label"]]
        a = e["t_from"] + 1.0
        b = end[0]["t_to"] if end else a
        if b - a < 3:
            continue
        r = {"duration_s": r2(b - a, 1)}
        yy = [(t, v) for t, v in yaw_u if a <= t <= b]
        if len(yy) > 5:
            r["yaw_drift_deg_per_min"] = r2(linfit([t for t, _ in yy], [v for _, v in yy])[0] * 60, 3)
            r["yaw_std_deg"] = r2(std([v for _, v in yy]), 3)
        gg = [v for t, v in gz if a <= t <= b]
        if len(gg) > 5:
            r["gz_mean"] = r2(mean(gg), 4)
            r["gz_std"] = r2(std(gg), 4)
        for k in (roll_key, pitch_key):
            vv = [v for t, v in series(k) if a <= t <= b]
            if len(vv) > 5:
                r["%s_mean" % k] = r2(mean(vv), 3)
                r["%s_std" % k] = r2(std(vv), 3)
        sw = [sc for sc in scans if a <= sc["t0"] and sc["t1"] <= b]
        r["lidar_scans"] = len(sw)
        stat[e["label"]] = r
        stat[e["label"]]["_win"] = (a, b)
    S["static"] = {k: {kk: vv for kk, vv in v.items() if kk != "_win"} for k, v in stat.items()}

    # ---------------- lidar quality ----------------
    L = {}
    if scans:
        t0s = [sc["t0"] for sc in scans]
        dts = [b - a for a, b in zip(t0s, t0s[1:])]
        npts = [len(sc["a"]) for sc in scans]
        valid = [sum(1 for d in sc["d"] if d > 0) / max(1, len(sc["d"])) for sc in scans]
        qs = [q for sc in scans[:50] for q, d in zip(sc["q"], sc["d"]) if d > 0]
        steps = []
        for sc in scans[5:15]:
            aa = sorted(sc["a"])
            steps += [b - a for a, b in zip(aa, aa[1:]) if 0 < b - a < 5]
        L = {"scans": len(scans), "scan_rate_hz": r2(1.0 / median(dts), 2) if dts and median(dts) else None,
             "points_per_scan_median": median(npts), "points_per_scan_min": min(npts),
             "valid_fraction_median": r2(median(valid), 3), "quality_median": median(qs),
             "angular_step_deg_median": r2(median(steps), 3)}
        if "start" in stat:
            a, b = stat["start"]["_win"]
            sw = [sc for sc in scans if a <= sc["t0"] and sc["t1"] <= b]
            if len(sw) >= 10:
                bins = {}
                for sc in sw:
                    prof = profile(scan_points(sc))
                    for i, r in enumerate(prof):
                        if r > 0:
                            bins.setdefault(i, []).append(r)
                sds = [std(v) * 1000 for v in bins.values() if len(v) >= 0.8 * len(sw)]
                L["static_range_noise_mm_median"] = r2(median(sds), 2)
                L["static_range_noise_mm_p90"] = r2(pct(sds, 90), 2)
                log("еталон: повторюваність пози у статиці...")
                ref = merged_points(sw[:3])
                rep = []
                for sc in sw[3::max(1, len(sw[3:]) // 25 or 1)][:25]:
                    m = match(ref, scan_points(sc), 0.0, 2.0, 0.05)
                    if m:
                        rep.append(m)
                if rep:
                    L["static_pose_repeatability"] = {
                        "n": len(rep),
                        "std_x_mm": r2(std([m["tx"] * 1000 for m in rep]), 2),
                        "std_y_mm": r2(std([m["ty"] * 1000 for m in rep]), 2),
                        "std_theta_deg": r2(std([m["dth_deg"] for m in rep]), 3),
                        "max_abs_xy_mm": r2(max(math.hypot(m["tx"], m["ty"]) * 1000 for m in rep), 2),
                        "max_abs_theta_deg": r2(max(abs(m["dth_deg"]) for m in rep), 3),
                        "quality_median": r2(median([m["quality"] for m in rep]), 3)}
        if L.get("scan_rate_hz") and not (7.0 <= L["scan_rate_hz"] <= 13.0):
            W.append("Нетипова частота сканування LiDAR: %.1f Гц" % L["scan_rate_hz"])
    else:
        W.append("Немає сканів LiDAR.")
    S["lidar"] = L

    # ---------------- segments ----------------
    starts = ev("seg_start")
    stops = ev("seg_stop")
    bounds = sorted([e["t"] for e in starts] + [e["t"] for e in ev("phase_end")])
    segs = []
    for i, s0 in enumerate(starts):
        s1 = next((x for x in stops if x["name"] == s0["name"] and x["t"] >= s0["t"]), None)
        if not s1 or s1.get("interrupted"):
            continue                       # interrupted (link loss / abort) — repeated later or unusable
        t_next = next((b for b in bounds if b > s1["t"] + 0.05), s1["t"] + 2.0)
        on_tx = next((t for t, o in tx_cmd if t >= s0["t"] - 0.001 and
                      (abs(o.get("L", 0)) > 1e-6 or abs(o.get("R", 0)) > 1e-6)), s0["t"])
        off_tx = next((t for t, o in tx_cmd if t >= s1["t"] - 0.05 and
                       abs(o.get("L", 0)) < 1e-6 and abs(o.get("R", 0)) < 1e-6), s1["t"])
        segs.append({"name": s0["name"], "seg": s0.get("seg"), "u": s0.get("u"), "dir": s0.get("dir"),
                     "rep": s0.get("rep"), "L": s0.get("L"), "R": s0.get("R"),
                     "t_on": on_tx, "t_off": off_tx, "t_next": t_next, "T_on": off_tx - on_tx,
                     "early_stop": s1.get("early"), "meta": s0,
                     "gz_dheading": next((e.get("dheading_gz") for e in events if e["kind"] == "seg_result"
                                          and e.get("name") == s0["name"] and e["t"] >= s1["t"]), None)})
    log("сегментів руху: %d" % len(segs))

    def nearest_before(seq, t):
        best = None
        for tt, v in seq:
            if tt <= t:
                best = (tt, v)
            else:
                break
        return best

    def nearest_after(seq, t):
        for tt, v in seq:
            if tt >= t:
                return (tt, v)
        return None

    prev_next = 0.0
    for k, sg in enumerate(segs):
        a, b, c = sg["t_on"], sg["t_off"], sg["t_next"]
        T_on = sg["T_on"]
        # IMU: ESP32 fused yaw 'y' (kept for comparison only) ...
        yb = nearest_before(yaw_u, a - 0.02)
        ya = nearest_before(yaw_u, c - 0.05)
        if yb and ya and ya[0] > b:
            sg["yaw_y_dyaw_deg"] = ya[1] - yb[1]
            sg["imu_dyaw_deg"] = sg["yaw_y_dyaw_deg"]
            sg["imu_omega_avg_dps"] = sg["imu_dyaw_deg"] / T_on if T_on > 0 else None
            sg["imu_source"] = "y"
        win = [(t, v) for t, v in yaw_u if a + 0.5 * T_on <= t <= b]
        if len(win) >= 3:
            sg["imu_omega_ss_dps"] = linfit([t for t, _ in win], [v for _, v in win])[0]
        # ... raw gyro gz integrated (bias removed) — preferred: matches LiDAR within ~3%
        if gz:
            g_bias = [v for t, v in gz if a - 0.8 <= t <= a - 0.02]
            bz = median(g_bias) if len(g_bias) >= 3 else 0.0
            gw = [(t, v - bz) for t, v in gz if a - 0.02 <= t <= c - 0.05]
            if len(gw) >= 5 and gw[-1][0] > b:
                tot = 0.0
                for (t1, v1), (t2, v2) in zip(gw, gw[1:]):
                    if t2 - t1 < 0.25:
                        tot += 0.5 * (v1 + v2) * (t2 - t1)
                sg["gz_dyaw_deg"] = tot
                sg["imu_dyaw_deg"] = tot
                sg["imu_omega_avg_dps"] = tot / T_on if T_on > 0 else None
                sg["imu_source"] = "gz"
            # non-parametric step metrics on gz (delay, 63 %, 90 %, stop overshoot, settling)
            K_ = None
            g_ss2 = [v - bz for t, v in gz if a + 0.5 * T_on <= t <= b]
            if len(g_ss2) >= 3:
                K_ = median(g_ss2)
            if K_ is not None and abs(K_) > 15:
                on = [(t - a, (v - bz) / K_) for t, v in gz if a - 0.05 <= t <= b]
                def first_cross(series, lvl):
                    return next((dt for dt, y in series if dt >= 0 and y >= lvl), None)
                sg["step_t10_s"] = first_cross(on, 0.10)
                sg["step_t63_s"] = first_cross(on, 0.63)
                sg["step_t90_s"] = first_cross(on, 0.90)
                off = [(t - b, (v - bz) / K_) for t, v in gz if b <= t <= min(c, b + 1.0)]
                if off:
                    sg["stop_undershoot_pct"] = round(-100.0 * min(0.0, min(y for _, y in off)), 1)
                    late = [dt for dt, y in off if abs(y) > 0.05]
                    sg["stop_settle_s"] = max(late) if late else 0.0
        if gz:
            g_before = [v for t, v in gz if a - 0.8 <= t <= a]
            g_ss = [v for t, v in gz if a + 0.5 * T_on <= t <= b]
            if g_ss:
                bias = mean(g_before) if g_before else 0.0
                sg["gz_ss_raw"] = mean(g_ss) - bias
            # step-response fit on gz (bias removed)
            if g_ss and len(g_ss) >= 3:
                bias = mean(g_before) if g_before else 0.0
                K = mean(g_ss) - bias
                tsr = [t for t, v in gz if a - 0.2 <= t <= b]
                ysr = [v - bias for t, v in gz if a - 0.2 <= t <= b]
                f = fit_fopdt(tsr, ysr, a, K, b)
                if f:
                    sg["fit_on_L_s"], sg["fit_on_tau_s"], sg["fit_on_rmse"] = f
                # decay after stop: fit y = K*exp(-(t-b-L)/tau) as K - step
                tsd = [t for t, v in gz if b - 0.2 <= t <= min(c, b + 1.5)]
                ysd = [K - (v - bias) for t, v in gz if b - 0.2 <= t <= min(c, b + 1.5)]
                f2 = fit_fopdt(tsd, ysd, b, K, min(c, b + 1.5))
                if f2:
                    sg["fit_off_L_s"], sg["fit_off_tau_s"], sg["fit_off_rmse"] = f2
        elif len(yaw_u) > 10 and sg.get("imu_omega_ss_dps"):
            pts = [(t, v) for t, v in yaw_u if a - 0.4 <= t <= b]
            rt, rv = [], []
            for (t1, v1), (t2, v2) in zip(pts, pts[1:]):
                if t2 - t1 > 1e-3:
                    rt.append(0.5 * (t1 + t2))
                    rv.append((v2 - v1) / (t2 - t1))
            f = fit_fopdt(rt, rv, a, sg["imu_omega_ss_dps"], b)
            if f:
                sg["fit_on_L_s"], sg["fit_on_tau_s"], sg["fit_on_rmse"] = f
                sg["fit_source"] = "d(yaw)/dt"
        # tilt: ESP32 fused p/r (instant) vs mean accelerometer vector (true tilt)
        prs = [max(abs(o.get("p", 0.0)), abs(o.get("r", 0.0))) for t, o in rx if a <= t <= b + 0.5 and ("p" in o or "r" in o)
               and o.get("T") != 1]
        accs = [(o["ax"], o["ay"], o["az"]) for t, o in rx if a <= t <= b + 0.5 and all(k in o for k in ("ax", "ay", "az"))]
        if prs:
            sg["tilt_fused_max_deg"] = max(prs)
        if len(accs) >= 5:
            mx_, my_, mz_ = (sum(v[i] for v in accs) / len(accs) for i in range(3))
            sg["tilt_acc_mean_deg"] = math.degrees(math.atan2(math.hypot(mx_, my_), abs(mz_) or 1e-9))
        # LiDAR before/after static scans
        if scans:
            settle_from = (segs[k - 1]["t_off"] + 0.7) if k > 0 else (a - 3.0)
            before = [s for s in scans if s["t0"] >= max(settle_from, a - 3.0) and s["t1"] <= a - 0.02]
            after = [s for s in scans if s["t0"] >= b + 0.7 and s["t1"] <= c - 0.02]
            if before and after:
                ref = merged_points(before[-2:])
                cur = merged_points(after[-2:])
                imu_hint = sg.get("imu_dyaw_deg")
                mt = sg.get("meta") or {}
                if sg["seg"] in ("spin", "spinlong"):
                    d0, cost = rot_by_profile(profile(ref), profile(cur), 180)
                    m = match(ref, cur, d0, 3.0, 0.15)
                elif mt.get("expect_deg") is not None or mt.get("expect_m") is not None:
                    hint = sg.get("gz_dheading")
                    if hint is None:
                        d0, cost = rot_by_profile(profile(ref), profile(cur), int(min(180, (mt.get("expect_deg") or 20) + 30)))
                    else:
                        d0 = wrap180(hint)
                    m = match(ref, cur, d0, 6.0, max(0.15, 1.3 * float(mt.get("expect_m") or 0.0) + 0.1))
                    if m and hint is not None:
                        sg["imu_dyaw_deg"] = hint
                else:
                    d0, cost = rot_by_profile(profile(ref), profile(cur), 20)
                    m = match(ref, cur, d0, 5.0, 0.9)
                if m:
                    dth = m["dth_deg"]
                    total = dth
                    if imu_hint is not None:
                        kk = round((imu_hint - dth) / 360.0)
                        total = dth + 360.0 * kk
                        sg["lidar_unwrapped_with_imu"] = kk != 0
                    elif sg["seg"] in ("spin", "spinlong"):
                        sg["lidar_rotation_ambiguous_mod360"] = True
                    sg["lidar_dtheta_deg"] = total
                    sg["lidar_tx"], sg["lidar_ty"] = m["tx"], m["ty"]
                    sg["lidar_match_quality"] = m["quality"]
                    sg["lidar_omega_ss_dps"] = total / T_on if T_on > 0 else None
                    if sg["seg"] in ("spin", "spinlong"):
                        th = math.radians(total)
                        c1, s1 = math.cos(th), math.sin(th)
                        det = 2.0 * (1.0 - c1)
                        if abs(math.sin(th / 2.0)) > 0.3 and det > 1e-6:
                            tx_, ty_ = m["tx"], m["ty"]
                            sg["icr_x_m"] = ((1 - c1) * tx_ - s1 * ty_) / det
                            sg["icr_y_m"] = (s1 * tx_ + (1 - c1) * ty_) / det
                    else:
                        sg["lidar_dist_m"] = math.hypot(m["tx"], m["ty"])
                        sg["lidar_dir_deg"] = math.degrees(math.atan2(m["ty"], m["tx"]))
        prev_next = c
        if verbose and (k % 5 == 0):
            log("сегмент %d/%d" % (k + 1, len(segs)))

    # ---------------- spins: model ----------------
    def omega_of(sg):
        if sg.get("lidar_omega_ss_dps") is not None and (sg.get("lidar_match_quality") or 0) > 0.5 \
                and not sg.get("lidar_rotation_ambiguous_mod360"):
            return sg["lidar_omega_ss_dps"], "lidar"
        if sg.get("imu_omega_avg_dps") is not None:
            return sg["imu_omega_avg_dps"], "imu_yaw"
        if sg.get("imu_omega_ss_dps") is not None:
            return sg["imu_omega_ss_dps"], "imu_yaw_ss"
        return None, None

    spin_rows = [s for s in segs if s["seg"] in ("spin", "spinlong")]
    model = {}
    sign_ok = []
    for d in (+1, -1):
        pts = []
        for s in spin_rows:
            if s["dir"] != d:
                continue
            w, src = omega_of(s)
            if w is None:
                continue
            pts.append((s["u"], d * w))       # positive if rotation matches expected direction
            sign_ok.append(d * w > 0 or abs(w) < 3)
        pts.sort()
        moving = [(u, w) for u, w in pts if w > 4.0]
        res = {"points": [(r2(u, 3), r2(w, 2)) for u, w in pts]}
        if len(moving) >= 2:
            lin = [(u, w) for u, w in moving if u <= 0.45] or moving
            a, b0 = linfit([u for u, _ in lin], [w for _, w in lin])
            if a:
                res["gain_dps_per_u"] = r2(a, 2)
                res["deadzone_u"] = r2(-b0 / a, 4)
                hi = [(u, w) for u, w in moving if u > 0.45]
                sat = [(u, w) for u, w in hi if w < 0.88 * (a * u + b0)]
                if sat:
                    w_sat = max(w for _, w in moving)
                    res["saturation_suspected"] = True
                    res["saturation_u_est"] = r2((w_sat - b0) / a, 3)
                    res["omega_max_dps"] = r2(w_sat, 1)
        model["ccw" if d > 0 else "cw"] = res
    if sign_ok and not all(sign_ok):
        W.append("Напрям обертання не відповідає очікуваному (L=-u,R=+u → проти год. стрілки). "
                 "Перевірте знаки/DIR_MUL або напрям IMU.")
    taus = [s["fit_on_tau_s"] for s in spin_rows if s.get("fit_on_tau_s") and (omega_of(s)[0] or 0) and abs(omega_of(s)[0]) > 10]
    Ls = [s["fit_on_L_s"] for s in spin_rows if s.get("fit_on_L_s") is not None and (omega_of(s)[0] or 0) and abs(omega_of(s)[0]) > 10]
    taus_off = [s["fit_off_tau_s"] for s in spin_rows if s.get("fit_off_tau_s") and (omega_of(s)[0] or 0) and abs(omega_of(s)[0]) > 10]
    model["tau_on_s_median"] = r2(median(taus), 3)
    model["delay_on_s_median"] = r2(median(Ls), 3)
    model["tau_off_s_median"] = r2(median(taus_off), 3)
    model["tau_on_s_iqr"] = [r2(pct(taus, 25), 3), r2(pct(taus, 75), 3)] if taus else None
    icr = [(s["icr_x_m"], s["icr_y_m"]) for s in spin_rows if s.get("icr_x_m") is not None
           and (s.get("lidar_match_quality") or 0) > 0.5]
    if icr:
        model["icr_in_lidar_frame_m"] = {"x_median": r2(median([p[0] for p in icr]), 4),
                                         "y_median": r2(median([p[1] for p in icr]), 4),
                                         "x_std": r2(std([p[0] for p in icr]), 4),
                                         "y_std": r2(std([p[1] for p in icr]), 4), "n": len(icr)}
    # gyro scale vs lidar
    ratios = [s["lidar_omega_ss_dps"] / s["gz_ss_raw"] for s in spin_rows
              if s.get("gz_ss_raw") and s.get("lidar_omega_ss_dps") and abs(s["gz_ss_raw"]) > 1e-3
              and (s.get("lidar_match_quality") or 0) > 0.5 and abs(s["lidar_omega_ss_dps"]) > 10
              and s["seg"] == "spinlong"]
    ratios_all = [s["lidar_omega_ss_dps"] / s["gz_ss_raw"] for s in spin_rows
                  if s.get("gz_ss_raw") and s.get("lidar_omega_ss_dps") and abs(s["gz_ss_raw"]) > 1e-3
                  and (s.get("lidar_match_quality") or 0) > 0.5 and abs(s["lidar_omega_ss_dps"]) > 10]
    if ratios_all:
        model["gz_scale_lidar_over_gz"] = {"median_long": r2(median(ratios), 4), "median_all": r2(median(ratios_all), 4),
                                           "n": len(ratios_all),
                                           "note": "≈1 → gz у °/с; інакше — коефіцієнт переведення в °/с"}
    yawr = [s["lidar_dtheta_deg"] / s["imu_dyaw_deg"] for s in spin_rows
            if s.get("imu_dyaw_deg") and s.get("lidar_dtheta_deg") and abs(s["imu_dyaw_deg"]) > 20
            and (s.get("lidar_match_quality") or 0) > 0.5]
    if yawr:
        model["yaw_scale_lidar_over_imu"] = {"median": r2(median(yawr), 4), "min": r2(min(yawr), 4),
                                             "max": r2(max(yawr), 4), "n": len(yawr)}
    stepm = [s for s in spin_rows if s.get("step_t63_s") is not None]
    if stepm:
        model["step_response_gz"] = {
            "n": len(stepm),
            "t10_delay_s_median": r2(median([s["step_t10_s"] for s in stepm if s.get("step_t10_s") is not None]), 3),
            "t63_s_median": r2(median([s["step_t63_s"] for s in stepm]), 3),
            "t90_s_median": r2(median([s["step_t90_s"] for s in stepm if s.get("step_t90_s") is not None]), 3),
            "stop_undershoot_pct_median": r2(median([s["stop_undershoot_pct"] for s in stepm if s.get("stop_undershoot_pct") is not None]), 1),
            "stop_settle_s_median": r2(median([s["stop_settle_s"] for s in stepm if s.get("stop_settle_s") is not None]), 3),
            "note": "непараметрично з gz; частота gz ~%s Гц обмежує роздільність" % (rates.get("spins", {}).get("gz_hz"))}
    yy = [(s["yaw_y_dyaw_deg"], s["lidar_dtheta_deg"]) for s in spin_rows if s.get("yaw_y_dyaw_deg") is not None
          and s.get("lidar_dtheta_deg") is not None and abs(s["lidar_dtheta_deg"]) > 60 and (s.get("lidar_match_quality") or 0) > 0.5]
    if yy:
        ratios_y = [l / y for y, l in yy if abs(y) > 1]
        model["esp32_yaw_y_vs_lidar"] = {"median_ratio": r2(median(ratios_y), 3), "min": r2(min(ratios_y), 3),
                                         "max": r2(max(ratios_y), 3), "n": len(ratios_y)}
        if ratios_y and (median(ratios_y) < 0.85 or median(ratios_y) > 1.15 or max(ratios_y) / max(1e-6, min(ratios_y)) > 1.5):
            W.append("Кут курсу y від ESP32 ненадійний під час швидких поворотів (LiDAR/y = %.2f…%.2f). "
                     "Для обертання використано сирий гіроскоп gz." % (min(ratios_y), max(ratios_y)))
    tf = [s["tilt_fused_max_deg"] for s in segs if s.get("tilt_fused_max_deg") is not None]
    ta = [s["tilt_acc_mean_deg"] for s in segs if s.get("tilt_acc_mean_deg") is not None]
    if tf:
        S["tilt"] = {"fused_pr_max_deg": r2(max(tf), 1), "acc_mean_max_deg": r2(max(ta), 1) if ta else None,
                     "note": "p/r з ESP32 миттєві (вібрація, прискорення); фактичний нахил — усереднений акселерометр"}
        if max(tf) > 15 and ta and max(ta) < 10:
            W.append("Кути p/r від ESP32 під час руху стрибають до %.0f°, хоча усереднений нахил ≤ %.1f° — це вібрація, "
                     "а не нахил. Захист від перекидання тепер використовує усереднений акселерометр." % (max(tf), max(ta)))
    S["spin_model"] = model

    # ---------------- lines ----------------
    line_rows = [s for s in segs if s["seg"] == "line"]
    lines = {}
    fwd_dirs = [s["lidar_dir_deg"] for s in line_rows if s["dir"] > 0 and s.get("lidar_dist_m", 0) > 0.03
                and (s.get("lidar_match_quality") or 0) > 0.5]
    if fwd_dirs:
        # circular mean
        cx = mean([math.cos(math.radians(x)) for x in fwd_dirs])
        cy = mean([math.sin(math.radians(x)) for x in fwd_dirs])
        fwd = math.degrees(math.atan2(cy, cx))
        lines["lidar_forward_axis_deg_ccw"] = r2(fwd, 2)
        lines["note_axis"] = ("напрям руху 'вперед' у системі лідара (0° = нуль лідара, кути проти год. стрілки); "
                              "RPLIDAR-кут цього напрямку = %.1f° (за год. стрілкою)" % ((-fwd) % 360))
        pts = []
        for s in line_rows:
            if s.get("lidar_dist_m") is None or (s.get("lidar_match_quality") or 0) <= 0.5:
                continue
            proj = s["lidar_tx"] * math.cos(math.radians(fwd)) + s["lidar_ty"] * math.sin(math.radians(fwd))
            s["v_avg_mps"] = proj / s["T_on"] if (s.get("T_on") or 0) > 0.3 else None
            lat = -s["lidar_tx"] * math.sin(math.radians(fwd)) + s["lidar_ty"] * math.cos(math.radians(fwd))
            s["lateral_m"] = lat
            if s["v_avg_mps"] is None or s.get("early"):        # stopped by the obstacle guard: not a full segment
                continue
            pts.append((s["u"], s["dir"] * s["v_avg_mps"]))
        lines["points"] = [(r2(u, 3), r2(v, 4)) for u, v in sorted(pts)]
        mv = [(u, v) for u, v in pts if v > 0.01]
        if len(set(u for u, _ in mv)) >= 2:
            a, b0 = linfit([u for u, _ in mv], [v for _, v in mv])
            if a:
                lines["gain_mps_per_u"] = r2(a, 4)
                lines["deadzone_u"] = r2(-b0 / a, 4)
        elif mv:
            u0s = [model.get(k, {}).get("deadzone_u") for k in ("ccw", "cw")]
            u0s = [x for x in u0s if x is not None]
            u0 = mean(u0s) if u0s else 0.0
            lines["gain_mps_per_u_single_level"] = r2(mean([v / (u - u0) for u, v in mv if u > u0 + 1e-3]), 4)
            lines["note_single_level"] = "один рівень: мертву зону взято з поворотів (u0=%.3f)" % u0
        hd = [s.get("lidar_dtheta_deg") for s in line_rows if s.get("lidar_dtheta_deg") is not None]
        if hd:
            lines["heading_change_deg_abs_median"] = r2(median([abs(x) for x in hd]), 3)
        # path curvature kappa = dθ/ds (signed by travel direction; <0 = veers right / clockwise)
        curv = {}
        for s in line_rows:
            d_ = s.get("lidar_dist_m")
            if d_ and d_ > 0.12 and s.get("lidar_dtheta_deg") is not None and (s.get("lidar_match_quality") or 0) > 0.5:
                k = s["lidar_dtheta_deg"] / d_ * (1 if s["dir"] > 0 else -1)
                s["curvature_deg_per_m"] = k
                curv.setdefault("fwd" if s["dir"] > 0 else "back", []).append(k)
        for key, ks in curv.items():
            km = mean(ks)
            kr = math.radians(km)
            lines["curvature_" + key] = {
                "deg_per_m": r2(km, 2), "std": r2(std(ks), 2), "n": len(ks),
                "radius_m": r2(abs(1.0 / kr), 2) if abs(kr) > 1e-6 else None,
                "lateral_cm_per_1m": r2(abs(kr) / 2 * 100, 1), "lateral_cm_per_2m": r2(abs(kr) * 2 * 100, 1),
                "direction": "вправо (за год. стрілкою)" if km < 0 else "вліво (проти год. стрілки)",
                "side_speed_imbalance_pct_chi1": r2(abs(kr) * 0.128 * 100, 2)}
            if abs(km) > 3:
                W.append("Рух «прямо» йде дугою %s: %.1f °/м (радіус ≈%.1f м, ≈%.0f см убік на 1 м) — %s. "
                         "Борти тягнуть неоднаково; це аргумент на користь замкненого контуру за курсом."
                         % ("вперед" if key == "fwd" else "назад", km, abs(1 / kr), abs(kr) / 2 * 100,
                            lines["curvature_" + key]["direction"]))
    S["lines"] = lines

    # effective track
    g_w = [model.get(k, {}).get("gain_dps_per_u") for k in ("ccw", "cw")]
    g_w = [g for g in g_w if g]
    g_v = lines.get("gain_mps_per_u") or lines.get("gain_mps_per_u_single_level")
    u0_w = [model.get(k, {}).get("deadzone_u") for k in ("ccw", "cw")]
    u0_w = [x for x in u0_w if x is not None]
    u0_v = lines.get("deadzone_u")
    if g_v and u0_v is not None and spin_rows:
        tab = {}
        for s in spin_rows:
            w_, src_ = omega_of(s)
            if w_ is None or abs(w_) < 10:
                continue
            tab.setdefault(s["u"], []).append(abs(w_))
        S["chi_effective"] = [{"u": u_, "omega_dps": r2(mean(ws), 1), "v_straight_mps": r2(g_v * (u_ - u0_v), 3),
                               "chiB_m": r2(2 * g_v * (u_ - u0_v) / math.radians(mean(ws)), 3),
                               "extrapolated_v": u_ > max(x for x, _ in lines.get("points", [(0, 0)]))}
                              for u_, ws in sorted(tab.items())]
        if u0_w and abs(mean(u0_w) - u0_v) > 0.03:
            W.append("Мертва зона повороту (u₀≈%.2f) значно більша, ніж прямого руху (u₀≈%.2f): поворот на місці "
                     "потребує зриву тертя. Єдиний χ тут не описує модель — див. χ_eff по рівнях." % (mean(u0_w), u0_v))
    if g_w and g_v:
        a_w = math.radians(mean(g_w))
        S["effective_track"] = {"chiB_m": r2(2.0 * g_v / a_w, 4),
                                "formula": "χ·B = 2·(dv/du) / (dω/du); χ = χ·B / B_виміряна (відстань між центрами лівих і правих коліс)",
                                "caveat": "якщо мертві зони прямого руху і повороту різні, оцінка наближена"}

    # user-supplied geometry: track B and lidar offset (forward of the geometric centre)
    opts = meta.get("options") or {}
    S["setup"] = {"surface": opts.get("surface"), "track_mm": opts.get("track_mm"),
                  "lidar_offset_mm": opts.get("lidar_offset_mm"), "notes": opts.get("notes"),
                  "battery_v_start": opts.get("battery_v_start")}
    vv = [(t, o.get("v")) for t, o in rx if o.get("T") == 1001 and isinstance(o.get("v"), (int, float)) and 6 < o.get("v") < 20]
    if vv:
        moving = []
        for sg in segs:
            moving += [v for t, v in vv if sg["t_on"] <= t <= sg["t_off"]]
        S["battery"] = {"start_v": r2(median([v for _, v in vv[:20]]), 2), "end_v": r2(median([v for _, v in vv[-20:]]), 2),
                        "min_v": r2(min(v for _, v in vv), 2), "mean_moving_v": r2(mean(moving), 2) if moving else None}
    try:
        B = float(opts.get("track_mm")) / 1000.0
    except (TypeError, ValueError):
        B = None
    if S.get("effective_track") and B and B > 0:
        S["effective_track"]["B_m"] = B
        S["effective_track"]["chi"] = r2(S["effective_track"]["chiB_m"] / B, 3)
    icr_l = model.get("icr_in_lidar_frame_m")
    if icr_l:
        fwd = lines.get("lidar_forward_axis_deg_ccw")
        fr = math.radians(fwd) if fwd is not None else 0.0
        xl, yl = icr_l["x_median"], icr_l["y_median"]
        xr = math.cos(fr) * xl + math.sin(fr) * yl          # rotate lidar frame -> robot frame (x forward)
        yr = -math.sin(fr) * xl + math.cos(fr) * yl
        try:
            off = float(opts.get("lidar_offset_mm") or 0.0) / 1000.0
        except (TypeError, ValueError):
            off = 0.0
        model["icr_from_geometric_centre_m"] = {
            "x_forward": r2(off + xr, 4), "y_left": r2(yr, 4),
            "note": ("лідар на %.0f мм попереду центру; вісь 'вперед' %s" %
                     (off * 1000, "з прямолінійних заїздів" if fwd is not None else "прийнята за 0° лідара (заїздів не було)"))}

    if (meta.get("plan") or {}).get("mode") in ("arcs", "heading", "turns", "route", "dataset", "goto", "marks"):
        try:
            analyze_tests(S, meta, events, rx, tx, scans, segs, outdir, log)
        except Exception as e:
            import traceback
            W.append("Помилка аналізу тесту: %r" % e)
            S["tests_error"] = traceback.format_exc()
    S["segments"] = [{k: (r2(v, 4) if isinstance(v, float) else v) for k, v in s.items() if k != "meta"} for s in segs]

    # ---------------- checks ----------------
    if meta.get("aborted"):
        W.append("Тест перервано: %s" % meta["aborted"])
    early = [s["name"] for s in segs if s.get("early_stop") and s.get("seg") != "repos"]
    if early:
        W.append("Сегменти зупинені захистом: %s" % ", ".join(early[:10]))
    # v2.10: recoveries near obstacles (identification repositions, planned returns, back-offs)
    rec = {"repositions": len(ev("repos_start")), "skipped_segments": len(ev("repos_skip")),
           "planned_returns": len([e for e in ev("return_plan") if e.get("ok")]),
           "failed_plans": len([e for e in ev("return_plan") if not e.get("ok")]),
           "return_blocked": len(ev("return_blocked")), "back_offs": len([e for e in ev("back_off") if e.get("done")]),
           "returns_failed": len([e for e in ev("return_result") if not e.get("ok")])}
    S["recovery"] = rec
    if any(rec.values()):
        W.append("Поведінка біля перешкод: переставлянь %d, пропущених сегментів %d, повернень в об'їзд %d, "
                 "зупинок на шляху назад %d, від'їздів %d, невдалих повернень %d. Зупинені й пропущені сегменти "
                 "в розрахунки не входять." % (rec["repositions"], rec["skipped_segments"], rec["planned_returns"],
                                               rec["return_blocked"], rec["back_offs"], rec["returns_failed"]))
    lowq = [s["name"] for s in segs if s.get("lidar_match_quality") is not None and s["lidar_match_quality"] < 0.5]
    if lowq:
        W.append("Низька якість зіставлення LiDAR-сканів (<0.5) у: %s" % ", ".join(lowq[:10]))
    rep = L.get("static_pose_repeatability")
    if rep and (rep["std_x_mm"] or 0) > 10:
        W.append("Шум еталонної пози у статиці >10 мм — бідна геометрія кімнати або рух у кадрі.")
    if (S["meta"].get("mcu_stats") or {}).get("rx_bad", 0) > 20:
        W.append("Багато не-JSON рядків від ESP32 (%d)." % S["meta"]["mcu_stats"]["rx_bad"])

    if meta.get("demo_truth"):
        S["demo_truth"] = meta["demo_truth"]
    S["analysis_seconds"] = r2(time.time() - t_start, 1)

    (outdir / "summary.json").write_text(json.dumps(S, ensure_ascii=False, indent=1, default=str), encoding="utf-8")
    write_report(outdir, S, segs)
    log("готово за %.1f с" % (time.time() - t_start))
    return S


# --------------------------------------------------------------------------- v2.5 tests
def mann_whitney(a, b):
    """Two-sided Mann-Whitney U test, normal approximation. Returns (U, p) or None."""
    n1, n2 = len(a), len(b)
    if n1 < 2 or n2 < 2:
        return None
    allv = sorted([(v, 0) for v in a] + [(v, 1) for v in b])
    ranks = [0.0] * len(allv)
    i = 0
    while i < len(allv):
        j = i
        while j + 1 < len(allv) and allv[j + 1][0] == allv[i][0]:
            j += 1
        for k in range(i, j + 1):
            ranks[k] = (i + j) / 2.0 + 1
        i = j + 1
    R1 = sum(r for r, (v, g) in zip(ranks, allv) if g == 0)
    U = R1 - n1 * (n1 + 1) / 2.0
    mu = n1 * n2 / 2.0
    sd = math.sqrt(n1 * n2 * (n1 + n2 + 1) / 12.0)
    if sd == 0:
        return U, 1.0
    z = (U - mu) / sd
    p = 2 * (1 - 0.5 * (1 + math.erf(abs(z) / math.sqrt(2))))
    return U, p


def cliffs_delta(a, b):
    """Effect size (Cliff's δ, −1…1): share of pairs a>b minus share a<b. |δ| ≥ 0.47 — large effect."""
    if not a or not b:
        return None
    gt = sum(1 for x in a for y in b if x > y)
    lt = sum(1 for x in a for y in b if x < y)
    return (gt - lt) / float(len(a) * len(b))


def ci95(v, n_boot=2000, seed=7):
    """95 % confidence interval of the mean (percentile bootstrap)."""
    import random as _r
    v = [x for x in v if x is not None]
    if len(v) < 2:
        return None
    rnd = _r.Random(seed)
    ms = sorted(sum(rnd.choice(v) for _ in v) / len(v) for _ in range(n_boot))
    return [ms[int(0.025 * n_boot)], ms[int(0.975 * n_boot) - 1]]


def compare(a, b):
    """a vs b (absolute errors): means, ratio, Mann–Whitney p, Cliff's δ."""
    a = [abs(x) for x in a if x is not None]
    b = [abs(x) for x in b if x is not None]
    mw = mann_whitney(a, b)
    ma, mb = (mean(a) if a else None), (mean(b) if b else None)
    d = cliffs_delta(a, b)
    return {"n_a": len(a), "n_b": len(b), "mean_a": r2(ma, 3), "mean_b": r2(mb, 3),
            "ratio": r2(ma / mb, 2) if ma is not None and mb and mb > 1e-9 else None,
            "p": r2(mw[1], 5) if mw else None, "cliffs_delta": r2(d, 3)}


def _stats(v):
    v = [x for x in v if x is not None]
    if not v:
        return None
    return {"n": len(v), "mean": r2(mean(v), 3), "sd": r2(std(v), 3) if len(v) > 1 else None,
            "mean_abs": r2(mean([abs(x) for x in v]), 3), "max_abs": r2(max(abs(x) for x in v), 3)}


def _match_between(scans, t_ref_end, t_cur_start, t_cur_end, hint_deg=None, expect_m=1.0):
    before = [s for s in scans if t_ref_end - 2.5 <= s["t0"] and s["t1"] <= t_ref_end]
    after = [s for s in scans if s["t0"] >= t_cur_start and s["t1"] <= t_cur_end]
    if not before or not after:
        return None
    ref, cur = merged_points(before[-2:]), merged_points(after[-2:])
    if hint_deg is not None:
        m = match(ref, cur, wrap180(hint_deg), 8.0, max(0.2, 1.3 * expect_m + 0.1))
        if m and m["quality"] >= 0.6:
            return m
    return match_global(ref, cur, (0.0, 0.0), hint_deg or 0.0, window=max(0.4, expect_m + 0.4))


GOTO_STALL_S = 0.4      # last command held longer than this before the LiDAR stop -> the stop came late


def goto_stalls(events):
    """{goto segment: seconds the last motor command was held before the stop} (control-loop stall at the end).
    Up to v2.10.1 the «gyro + LiDAR» loop waited for the odometry lock (scan matching, up to ~1 s on the Pi)."""
    last, out = {}, {}
    for e in events:
        if e["kind"] == "ctl" and str(e.get("name", "")).startswith("goto_"):
            last[e["name"]] = e["t"]
        elif e["kind"] == "seg_stop" and e.get("name") in last and e.get("t_on") is not None:
            out[e["name"]] = max(0.0, e["t_on"] - last[e["name"]])
    return out


def analyze_tests(S, meta, events, rx, tx, scans, segs, outdir, log):
    mode = meta["plan"]["mode"]
    opts = meta.get("options") or {}
    fwd = math.radians(float(opts.get("lidar_forward_deg") or 0.0))
    W = S["warnings"]
    T = {"mode": mode}
    if mode in ("heading", "route", "goto", "marks", "turns") and "lidar_forward_deg" not in opts:
        W.append("Тест виконано без ідентифікації на цьому покритті: вісь лідара відносно носа ровера невідома (прийнято 0°), "
                 "таблиця поворотів — типова. Бічне відхилення може містити похибку кріплення лідара (≈2 см на 1 м на 1°), "
                 "а метод «гіроскоп + LiDAR» веде ровер уздовж осі лідара. Спершу «Повна ідентифікація», потім повторіть тест.")
    prep = next((e for e in events if e["kind"] == "prepare"), None)
    if prep:
        T["space"] = prep.get("space")
        T["gz_bias"] = prep.get("gz_bias")
        T["k_delta_used"] = prep.get("k_delta")

    ax = next((e for e in events if e["kind"] == "axis_calib" and e.get("ok")), None)
    if ax is not None:                 # v2.9.3: the axis calibrated in this very test (gyro-held runs) is the reference
        fwd = math.radians(ax["fwd_deg"])
        T["axis_calib"] = {"fwd_deg": ax["fwd_deg"], "values": ax.get("values"), "prev_deg": ax.get("prev")}

    def lat_fwd(sg):
        tx_, ty_ = sg.get("lidar_tx"), sg.get("lidar_ty")
        if tx_ is None:
            return None, None
        return (tx_ * math.cos(fwd) + ty_ * math.sin(fwd), -tx_ * math.sin(fwd) + ty_ * math.cos(fwd))

    if mode == "arcs":
        rows = []
        for sg in segs:
            if sg["seg"] != "arc":
                continue
            mt = sg["meta"]
            w_gz = (sg["gz_dheading"] / sg["T_on"]) if sg.get("gz_dheading") is not None and sg["T_on"] > 0 else None
            fw, lt = lat_fwd(sg)
            kappa = None
            if sg.get("lidar_dist_m") and sg["lidar_dist_m"] > 0.05 and sg.get("lidar_dtheta_deg") is not None:
                kappa = sg["lidar_dtheta_deg"] / sg["lidar_dist_m"] * (1 if mt.get("dir", 1) > 0 else -1)
            rows.append({"name": sg["name"], "u": mt.get("u"), "delta": mt.get("delta"), "dir": mt.get("dir"),
                         "dRL": mt.get("dRL"), "T_on": r2(sg["T_on"], 3), "omega_gz_dps": r2(w_gz, 2),
                         "dtheta_lidar_deg": r2(sg.get("lidar_dtheta_deg"), 2), "dist_m": r2(sg.get("lidar_dist_m"), 3),
                         "kappa_deg_per_m": r2(kappa, 2), "q": r2(sg.get("lidar_match_quality"), 2)})
        T["arcs"] = rows
        per_u = {}
        for r_ in rows:
            if r_["omega_gz_dps"] is None or r_["dRL"] is None:
                continue
            per_u.setdefault(r_["u"], []).append((r_["dRL"], r_["omega_gz_dps"], r_["dir"]))
        model = {}
        for u, pts in sorted(per_u.items()):
            a, b0 = linfit([p[0] for p in pts], [p[1] for p in pts])
            zero = [p[1] * p[2] for p in pts if abs(p[0]) < 1e-6]
            fwdz = [p[1] for p in pts if abs(p[0]) < 1e-6 and p[2] > 0]
            if a:
                resid = [p[1] - (a * p[0] + b0) for p in pts]
                small = sorted({abs(p[0]) for p in pts if abs(p[0]) > 0})
                dz = None
                base = mean(fwdz) if fwdz else 0.0
                for dd in small:
                    resp = [abs(p[1] - (base if p[2] > 0 else -base)) for p in pts if abs(abs(p[0]) - dd) < 1e-6]
                    if resp and min(resp) > 4.0:
                        dz = dd
                        break
                model[str(u)] = {"gain_dps_per_unit": r2(a, 1), "k_delta_rad_s_per_unit": r2(math.radians(a), 3),
                                 "omega_at_zero_dps": r2(mean(zero), 2) if zero else None,
                                 "first_effective_delta": dz, "fit_rmse_dps": r2(math.sqrt(mean([e * e for e in resid])), 2),
                                 "n": len(pts)}
        T["arcs_model"] = model
        kd = [v["k_delta_rad_s_per_unit"] for k, v in model.items() if float(k) <= 0.20 and v["k_delta_rad_s_per_unit"]]
        if kd:
            T["k_delta_recommended"] = r2(median(kd), 3)
            T["heading_gains_recommended"] = {"Tc_s": 0.6, "kp_per_rad": r2(1 / (median(kd) * 0.6), 4),
                                               "ki_per_rad_s": r2(1 / (median(kd) * 0.6) / 1.5, 4)}

    elif mode == "heading":
        rows = []
        for sg in segs:
            if sg["seg"] != "hold":
                continue
            mt = sg["meta"]
            fw, lt = lat_fwd(sg)
            dist = abs(fw) if fw is not None else None
            rows.append({"name": sg["name"], "mode": mt.get("mode"), "dir": mt.get("dir"), "cmd_m": mt.get("dist"),
                         "dist_m": r2(dist, 3), "lateral_m": r2(lt, 4),
                         "lateral_cm_per_m": r2(lt / dist * 100, 2) if lt is not None and dist and dist > 0.2 else None,
                         "heading_err_deg": r2(sg.get("lidar_dtheta_deg"), 2), "heading_gz_deg": r2(sg.get("gz_dheading"), 2),
                         "q": r2(sg.get("lidar_match_quality"), 2)})
        T["heading_runs"] = rows
        ok = [r_ for r_ in rows if (r_["q"] or 0) >= 0.5]
        res = {}
        for md in ("open", "closed", "fused"):
            rr = [r_ for r_ in ok if r_["mode"] == md]
            if not rr and md == "fused":
                continue
            res[md] = {"lateral_cm_per_m": _stats([r_["lateral_cm_per_m"] for r_ in rr]),
                       "heading_err_deg": _stats([r_["heading_err_deg"] for r_ in rr]),
                       "fwd_lateral_cm_per_m": _stats([r_["lateral_cm_per_m"] for r_ in rr if r_["dir"] == 1]),
                       "back_lateral_cm_per_m": _stats([r_["lateral_cm_per_m"] for r_ in rr if r_["dir"] == -1])}
        cmpr = {}
        for key in ("lateral_cm_per_m", "heading_err_deg"):
            a = [abs(r_[key]) for r_ in ok if r_["mode"] == "open" and r_[key] is not None]
            b = [abs(r_[key]) for r_ in ok if r_["mode"] == "closed" and r_[key] is not None]
            mw = mann_whitney(a, b)
            cmpr[key] = {"open_mean_abs": r2(mean(a), 3) if a else None, "closed_mean_abs": r2(mean(b), 3) if b else None,
                         "improvement_x": r2(mean(a) / mean(b), 2) if a and b and mean(b) > 1e-9 else None,
                         "mann_whitney_p": r2(mw[1], 5) if mw else None}
        T["heading_stats"] = res
        T["heading_compare"] = cmpr
        pairs = {}
        for x, y in (("open", "closed"), ("closed", "fused"), ("open", "fused")):
            if x in res and y in res:
                pairs["%s_vs_%s" % (x, y)] = {key: compare([r_[key] for r_ in ok if r_["mode"] == x],
                                                           [r_[key] for r_ in ok if r_["mode"] == y])
                                              for key in ("lateral_cm_per_m", "heading_err_deg")}
        T["heading_pairs"] = pairs

    elif mode == "turns":
        rows = []
        main = [sg for sg in segs if sg["seg"] == "turn"]
        for i, sg in enumerate(main):
            mt = sg["meta"]
            corr = [x for x in segs if x["seg"] == "turn_corr" and x["name"].startswith(sg["name"] + "_corr")]
            last = corr[-1] if corr else sg
            gz_total = (sg.get("gz_dheading") or 0) + sum((x.get("gz_dheading") or 0) for x in corr)
            t_after_end = last["t_next"] - 0.02
            m = _match_between(scans, sg["t_on"] - 0.02, last["t_off"] + 0.7, t_after_end, hint_deg=gz_total, expect_m=0.1)
            act = None
            if m and m["quality"] >= 0.5:
                act = m["dth_deg"] + 360.0 * round((gz_total - m["dth_deg"]) / 360.0)
            tgt = mt.get("target_deg")
            rows.append({"name": sg["name"], "mode": mt.get("mode"), "target_deg": tgt, "corrections": len(corr),
                         "actual_lidar_deg": r2(act, 2), "actual_gz_deg": r2(gz_total, 2),
                         "error_deg": r2((act if act is not None else gz_total) - tgt, 2) if tgt is not None else None,
                         "source": "lidar" if act is not None else "gz", "q": r2(m and m["quality"], 2),
                         "t_total_s": r2(last["t_off"] - sg["t_on"], 2)})
        T["turn_runs"] = rows
        res = {}
        for md in ("time", "gz"):
            for ang in (90, 180):
                rr = [r_["error_deg"] for r_ in rows if r_["mode"] == md and abs(r_["target_deg"] or 0) == ang]
                res["%s_%d" % (md, ang)] = _stats(rr)
        a = [abs(r_["error_deg"]) for r_ in rows if r_["mode"] == "time" and r_["error_deg"] is not None]
        b = [abs(r_["error_deg"]) for r_ in rows if r_["mode"] == "gz" and r_["error_deg"] is not None]
        mw = mann_whitney(a, b)
        T["turn_stats"] = res
        T["turn_compare"] = {"time_mean_abs_deg": r2(mean(a), 2) if a else None, "gz_mean_abs_deg": r2(mean(b), 2) if b else None,
                             "improvement_x": r2(mean(a) / mean(b), 2) if a and b and mean(b) > 1e-9 else None,
                             "mann_whitney_p": r2(mw[1], 5) if mw else None}

    elif mode == "route":
        rows = []
        starts = [e for e in events if e["kind"] == "route_start"]
        for st_ in starts:
            en = next((e for e in events if e["kind"] == "route_end" and e.get("route") == st_["route"]), None)
            if not en:
                continue
            nxt = next((e["t"] for e in events if e["kind"] == "seg_start" and e["t"] > en["t"]), en["t"] + 3.0)
            legs = [sg for sg in segs if (sg.get("meta") or {}).get("route") == st_["route"] or
                    (sg["name"].startswith(st_["route"] + "_") and sg["seg"] in ("route_leg", "route_turn"))]
            gz_total = sum((sg.get("gz_dheading") or 0) for sg in legs if sg["seg"] in ("route_turn", "route_leg"))
            m = _match_between(scans, st_["t"], en["t"] + 0.3, nxt - 0.02, hint_deg=gz_total, expect_m=0.4)
            stopped = [sg["name"] for sg in legs if sg.get("early_stop")]
            valid = bool(en.get("valid", True)) and not stopped and len([sg for sg in legs if sg["seg"] == "route_leg"]) == 4
            corr = len([sg for sg in segs if sg["seg"] == "turn_corr" and sg["name"].startswith(st_["route"] + "_turn")])
            rows.append({"route": st_["route"], "mode": st_.get("mode"), "side_m": st_.get("side"),
                         "valid": valid, "stopped": ",".join(stopped) or None, "corrections": corr,
                         "end_dx_m": r2(m and m["tx"], 3), "end_dy_m": r2(m and m["ty"], 3),
                         "end_error_m": r2(math.hypot(m["tx"], m["ty"]), 3) if m else None,
                         "end_heading_err_deg": r2(wrap180(m["dth_deg"]), 2) if m else None,
                         "gz_total_deg": r2(gz_total, 1), "q": r2(m and m["quality"], 2)})
        T["route_runs"] = rows
        # only complete runs: a leg stopped by the obstacle guard means the square was not driven
        mds = [md for md in ("open", "closed", "fused") if any(r_["mode"] == md for r_ in rows) or md != "fused"]
        T["route_stats"] = {md: {"end_error_m": _stats([r_["end_error_m"] for r_ in rows if r_["mode"] == md and r_["valid"]]),
                                 "end_heading_err_deg": _stats([r_["end_heading_err_deg"] for r_ in rows
                                                                if r_["mode"] == md and r_["valid"]]),
                                 "invalid_runs": sum(1 for r_ in rows if r_["mode"] == md and not r_["valid"])}
                            for md in mds}
        T["route_pairs"] = {"%s_vs_%s" % (x, y): compare([r_["end_error_m"] for r_ in rows if r_["mode"] == x and r_["valid"]],
                                                         [r_["end_error_m"] for r_ in rows if r_["mode"] == y and r_["valid"]])
                            for x, y in (("open", "closed"), ("closed", "fused"), ("open", "fused")) if x in mds and y in mds}

    elif mode == "goto":
        st_ev = {e["seg"]: e for e in events if e["kind"] == "goto_start"}
        s_on = {e["name"]: e for e in events if e["kind"] == "seg_start"}
        s_off = {e["name"]: e for e in events if e["kind"] == "seg_stop"}
        rows = []
        # v2.10.1: why a fused trial stopped, and whether the coast correction it used was spoiled by a runaway trial
        # (replayed with the gating of v2.10.1: only LiDAR stops within ±15 cm adapt the coast)
        ca_true, ca_gated = 0.0, 0.0
        stall = goto_stalls(events)
        for e in sorted([e for e in events if e["kind"] in ("goto_start", "goto_end", "coast_adapt")], key=lambda e: e["t"]):
            if e["kind"] == "goto_start":
                if e.get("method") == "fused":
                    used = e.get("coast_add")
                    e["_ca_used"] = ca_true if used is None else used
                    e["_ca_gated"] = ca_gated
                continue
            if e["kind"] == "coast_adapt":
                ca_true = e["new"]
                continue
            if e.get("method") != "fused":
                continue
            stop = e.get("stop")
            if stop is None:
                a, b = s_on.get(e["seg"]) or {}, s_off.get(e["seg"]) or {}
                stop = "time" if (a.get("on_s") and b.get("t_on") is not None and b["t_on"] >= a["on_s"] - 0.05) else "arrived"
            e["_stop"] = stop
            ad = next((x for x in events if x["kind"] == "coast_adapt" and x.get("seg") == e["seg"]), None)
            if ad and stop == "arrived" and abs(ad["along_m"]) <= 0.15 and stall.get(e["seg"], 0.0) <= GOTO_STALL_S:
                ca_gated = max(-0.05, min(0.25, ca_gated + 0.6 * ad["along_m"]))
        for e in [e for e in events if e["kind"] == "goto_end"]:
            st = st_ev.get(e["seg"], {})
            stop = e.get("_stop") if e.get("method") == "fused" else None
            hold = stall.get(e["seg"])
            ca_bad = st.get("_ca_used") is not None and abs(st["_ca_used"] - st.get("_ca_gated", 0.0)) > 0.05
            why = None
            if stop and stop != "arrived":
                why = {"time": "LiDAR-зупинка не спрацювала (вичерпано час)", "overrun": "LiDAR-зупинка не спрацювала (перебіг)",
                       "oscillation": "розгойдування курсу", "no_lidar": "немає LiDAR-одометрії"}.get(stop, stop)
            elif stop and hold is not None and hold > GOTO_STALL_S:
                why = "цикл керування завис на %.1f с перед зупинкою (мотори тримали останню команду)" % hold
            elif ca_bad:
                why = "поправку зупинки зіпсувала попередня хибна спроба (%.0f см замість %.0f см)" % (
                    100 * st["_ca_used"], 100 * st["_ca_gated"])
            rows.append({"trial": e["seg"], "model": e.get("model"), "method": e.get("method") or st.get("method") or "open",
                         "target": "(%.2f, %.2f)" % tuple(e["target"]),
                         "dl": st.get("dl"), "time_s": r2((st.get("steps") or 0) * 0.1, 1),
                         "pred": "(%.2f, %.2f)" % tuple(st["pred"]) if st.get("pred") else None,
                         "end": "(%.2f, %.2f)" % tuple(e["end"][:2]) if e.get("end") else None,
                         "err_cm": r2(100 * e["err"], 1) if e.get("err") is not None else None,
                         "pred_err_cm": r2(100 * e["pred_err"], 1) if e.get("pred_err") is not None else None,
                         "early": e.get("early"), "q": e.get("q"), "batt": st.get("batt"),
                         "stop": stop, "coast_add": r2(st.get("_ca_used"), 3), "hold_s": r2(hold, 2) if stop else None,
                         "invalid": why})
        T["goto_runs"] = rows
        names = []
        for r_ in rows:
            if r_["model"] not in names:
                names.append(r_["model"])
        ok = [r_ for r_ in rows if r_["err_cm"] is not None and not r_["early"] and not r_.get("invalid")]
        T["goto_invalid"] = [{"trial": r_["trial"], "why": r_["invalid"], "err_cm": r_["err_cm"]} for r_ in rows if r_.get("invalid")]
        T["goto_stats"] = {n: {"arrival_err_cm": _stats([r_["err_cm"] for r_ in ok if r_["model"] == n and r_["method"] == "open"]),
                               "prediction_err_cm": _stats([r_["pred_err_cm"] for r_ in ok if r_["model"] == n and r_["method"] == "open"]),
                               "fused_err_cm": _stats([r_["err_cm"] for r_ in ok if r_["model"] == n and r_["method"] == "fused"])}
                           for n in names}
        base = names[0] if names else None
        cmp_ = []
        for meth in ("open", "fused"):
            for n in names[1:]:
                a = [r_["err_cm"] for r_ in ok if r_["model"] == base and r_["method"] == meth]
                b = [r_["err_cm"] for r_ in ok if r_["model"] == n and r_["method"] == meth]
                if not a or not b:
                    continue
                c = compare(a, b)
                cmp_.append({"model": n, "vs": base, "method": meth, "mean_cm": c["mean_b"], "base_mean_cm": c["mean_a"],
                             "improvement_x": c["ratio"], "p": c["p"], "cliffs_delta": c["cliffs_delta"]})
        T["goto_compare"] = cmp_
        T["goto_methods"] = {n: compare([r_["err_cm"] for r_ in ok if r_["model"] == n and r_["method"] == "open"],
                                        [r_["err_cm"] for r_ in ok if r_["model"] == n and r_["method"] == "fused"])
                             for n in names}

    elif mode == "marks":
        mk = [e for e in events if e["kind"] == "mark"]
        T["marks"] = [{k: e.get(k) for k in ("idx", "skipped", "static", "q", "odom", "dr", "emu_truth", "batt")} for e in mk]
        par = next((e for e in events if e["kind"] == "marks_params"), {})
        T["marks_pairs"] = par.get("pairs")
        T["marks_fwd_deg"] = par.get("fwd_deg", float(opts.get("lidar_forward_deg") or 0.0))
        T["marks_points"] = par.get("points")
        if any(m_.get("emu_truth") for m_ in T["marks"]):
            # emulator only: true pose error of each estimate (check of the method itself)
            errs = {}
            for est in ("static", "odom", "dr"):
                v = [math.hypot(m_[est][0] - m_["emu_truth"][0], m_[est][1] - m_["emu_truth"][1])
                     for m_ in T["marks"] if m_.get(est) and m_.get("emu_truth")]
                errs[est] = _stats([100 * x for x in v])
            T["marks_emu_err_cm"] = errs

    elif mode == "dataset":
        eps = []
        for st_ in [e for e in events if e["kind"] == "episode_start"]:
            en = next((e for e in events if e["kind"] == "episode_end" and e.get("ep") == st_["ep"]), None)
            if not en:
                continue
            nxt = next((e["t"] for e in events if e["kind"] == "seg_start" and e["t"] > en["t"]), en["t"] + 3.0)
            gz_total = sum((sg.get("gz_dheading") or 0) for sg in segs if (sg.get("meta") or {}).get("episode") == st_["ep"])
            m = _match_between(scans, st_["t"], en["t"] + 0.3, nxt - 0.02, hint_deg=gz_total, expect_m=0.6)
            eps.append({"episode": st_["ep"], "t_start": r2(st_["t"], 3), "t_end": r2(en["t"], 3),
                        "end_dx_m": r2(m and m["tx"], 3), "end_dy_m": r2(m and m["ty"], 3),
                        "end_dth_deg": r2(m and m["dth_deg"], 2), "q": r2(m and m["quality"], 2),
                        "commands": sum(1 for sg in segs if (sg.get("meta") or {}).get("episode") == st_["ep"])})
        T["episodes"] = eps
        with open(outdir / "dataset_episodes.csv", "w", encoding="utf-8") as f:
            f.write("episode,t_start,t_end,end_dx_m,end_dy_m,end_dth_deg,quality,commands\n")
            for e in eps:
                f.write("%s,%s,%s,%s,%s,%s,%s,%s\n" % (e["episode"], e["t_start"], e["t_end"], e["end_dx_m"], e["end_dy_m"],
                                                     e["end_dth_deg"], e["q"], e["commands"]))

    # synchronised 50 Hz table for every v2.5 test (dataset for the motion model)
    try:
        export_dataset_csv(outdir / "dataset_50hz.csv", events, rx, tx)
        T["dataset_csv"] = "dataset_50hz.csv"
    except Exception as e:
        W.append("Не вдалося записати dataset_50hz.csv: %r" % e)
    S["tests"] = T


def export_dataset_csv(path, events, rx, tx, hz=50.0):
    cmds = [(t, o.get("L", 0.0), o.get("R", 0.0)) for t, o in tx if o.get("T") == 1]
    imu = [(t, o) for t, o in rx if o.get("T") == 1002]
    stream = [(t, o) for t, o in rx if o.get("T") == 1001]
    if not cmds or not imu:
        return
    eps = []
    for st_ in [e for e in events if e["kind"] == "episode_start"]:
        en = next((e for e in events if e["kind"] == "episode_end" and e.get("ep") == st_["ep"]), None)
        if en:
            eps.append((st_["t"], en["t"], st_["ep"]))
    seg_iv = []
    for e in events:
        if e["kind"] == "seg_start":
            seg_iv.append([e["t"], None, e["name"], e.get("seg")])
        elif e["kind"] == "seg_stop" and seg_iv and seg_iv[-1][1] is None and seg_iv[-1][2] == e.get("name"):
            seg_iv[-1][1] = e["t"]
    t0, t1 = cmds[0][0], cmds[-1][0]
    ci = ii = si = gi = 0
    with open(path, "w", encoding="utf-8") as f:
        f.write("t,L,R,gz,gx,gy,ax,ay,az,yaw_esp,batt_v,episode,segment,seg_type\n")
        n = int((t1 - t0) * hz)
        for k in range(n):
            t = t0 + k / hz
            while ci + 1 < len(cmds) and cmds[ci + 1][0] <= t:
                ci += 1
            while ii + 1 < len(imu) and imu[ii + 1][0] <= t:
                ii += 1
            while si + 1 < len(stream) and stream[si + 1][0] <= t:
                si += 1
            while gi < len(seg_iv) and seg_iv[gi][1] is not None and seg_iv[gi][1] < t:
                gi += 1
            o = imu[ii][1]
            so = stream[si][1] if stream else {}
            ep = next((e for a, b, e in eps if a <= t <= b), 0)
            sg = seg_iv[gi] if gi < len(seg_iv) and seg_iv[gi][0] <= t <= (seg_iv[gi][1] or t) else None
            f.write("%.3f,%.4f,%.4f,%s,%s,%s,%s,%s,%s,%s,%s,%d,%s,%s\n" % (
                t, cmds[ci][1], cmds[ci][2], o.get("gz", ""), o.get("gx", ""), o.get("gy", ""), o.get("ax", ""),
                o.get("ay", ""), o.get("az", ""), so.get("y", ""), so.get("v", ""), ep,
                sg[2] if sg else "", sg[3] if sg else ""))


# --------------------------------------------------------------------------- report
def fmt(x, nd=3, unit=""):
    if x is None:
        return "—"
    if isinstance(x, float):
        return ("%." + str(nd) + "f%s") % (x, unit)
    return "%s%s" % (x, unit)


def _tbl(rows, cols, heads):
    out = ["| " + " | ".join(heads) + " |", "|" + "---|" * len(heads)]
    for r_ in rows:
        out.append("| " + " | ".join(fmt(r_.get(c), 3) if isinstance(r_.get(c), float) else str(r_.get(c) if r_.get(c) is not None else "—")
                                      for c in cols) + " |")
    return out


METHOD_UA = {"open": "без корекції", "closed": "гіроскоп", "fused": "гіроскоп + LiDAR"}


def _tests_report(S):
    T = S["tests"]
    mode = T["mode"]
    o = ["## 5. Тест: %s" % {"arcs": "А. Дуги", "heading": "Б. Утримання курсу", "turns": "В. Поворот на кут",
                             "route": "Г. Маршрут «квадрат»", "dataset": "Е. Датасет",
                             "goto": "Ж. Точка A→B за моделлю", "marks": "З. Перевірка за мітками"}.get(mode, mode), ""]
    if T.get("space"):
        o.append("- Вільна площа на старті (м): `%s`; зміщення gz: %s °/с; k_Δ у регуляторі: %s" % (
            json.dumps(T["space"]), T.get("gz_bias"), T.get("k_delta_used")))
        o.append("")
    if mode == "arcs":
        o.append("**Модель каналу курсу в русі** (ω = K·(R−L)/2 + ω₀; ω₀ — дрейф при рівних командах):")
        o.append("")
        o.append("| u | K, °/с на од. | k_Δ, рад/с на од. | ω₀, °/с | перша дієва різниця | СКВ підгонки, °/с | n |")
        o.append("|---|---|---|---|---|---|---|")
        for u, v in sorted(T.get("arcs_model", {}).items(), key=lambda x: float(x[0])):
            o.append("| %s | %s | %s | %s | %s | %s | %s |" % (u, v["gain_dps_per_unit"], v["k_delta_rad_s_per_unit"],
                                                            v["omega_at_zero_dps"], v["first_effective_delta"], v["fit_rmse_dps"], v["n"]))
        o.append("")
        if T.get("k_delta_recommended"):
            o.append("- **Рекомендовано для регулятора курсу:** k_Δ = %s рад/с на од.; `%s`" % (
                T["k_delta_recommended"], json.dumps(T.get("heading_gains_recommended"))))
            o.append("")
        o += _tbl(T.get("arcs", []), ["name", "u", "delta", "dir", "T_on", "omega_gz_dps", "dtheta_lidar_deg", "dist_m",
                                      "kappa_deg_per_m", "q"],
                  ["сегмент", "u", "Δ", "напрям", "T, с", "ω_gz, °/с", "Δθ LiDAR, °", "шлях, м", "κ, °/м", "якість"])
    elif mode == "heading":
        hs = T.get("heading_stats") or {}
        o.append("**Методи (модулі, усі заїзди з якістю LiDAR ≥ 0,5):**")
        o.append("")
        o.append("| метод | n | бічне відхилення, см на 1 м: середнє | макс. | похибка курсу в кінці, ° |")
        o.append("|---|---|---|---|---|")
        for md in ("open", "closed", "fused"):
            v = hs.get(md)
            if not v:
                continue
            a, b = v.get("lateral_cm_per_m") or {}, v.get("heading_err_deg") or {}
            o.append("| %s | %s | %s | %s | %s |" % (METHOD_UA.get(md, md), a.get("n"), a.get("mean_abs"), a.get("max_abs"),
                                                   b.get("mean_abs")))
        o.append("")
        o.append("| порівняння | бічне: разів | p (Манна–Уїтні) | δ Кліффа |")
        o.append("|---|---|---|---|")
        for k, v in (T.get("heading_pairs") or {}).items():
            x, y = k.split("_vs_")
            c = v.get("lateral_cm_per_m") or {}
            o.append("| %s → %s | %s | %s | %s |" % (METHOD_UA.get(x, x), METHOD_UA.get(y, y), c.get("ratio"), c.get("p"),
                                                  c.get("cliffs_delta")))
        o.append("")
        o.append("Деталі за режимами і напрямками: `%s`" % json.dumps(T.get("heading_stats"), ensure_ascii=False))
        o.append("")
        o += _tbl(T.get("heading_runs", []), ["name", "mode", "dir", "cmd_m", "dist_m", "lateral_m", "lateral_cm_per_m",
                                              "heading_err_deg", "heading_gz_deg", "q"],
                  ["заїзд", "режим", "напрям", "задано, м", "проїхав, м", "бічне, м", "см/м", "курс LiDAR, °", "курс gz, °", "якість"])
    elif mode == "turns":
        c = T.get("turn_compare", {})
        o.append("- **Середня |похибка|:** за часом %s°, за гіроскопом %s° → покращення ×%s (p = %s)" % (
            c.get("time_mean_abs_deg"), c.get("gz_mean_abs_deg"), c.get("improvement_x"), c.get("mann_whitney_p")))
        o.append("- За кутами: `%s`" % json.dumps(T.get("turn_stats"), ensure_ascii=False))
        o.append("")
        o += _tbl(T.get("turn_runs", []), ["name", "mode", "target_deg", "corrections", "actual_lidar_deg", "actual_gz_deg",
                                           "error_deg", "source", "t_total_s", "q"],
                  ["поворот", "режим", "ціль, °", "поправок", "факт LiDAR, °", "факт gz, °", "похибка, °", "джерело", "час, с", "якість"])
    elif mode == "route":
        o.append("| метод | повних проходів | похибка повернення: середнє, м | макс., м | курс, ° | неповних |")
        o.append("|---|---|---|---|---|---|")
        for md, v in (T.get("route_stats") or {}).items():
            a, b = v.get("end_error_m") or {}, v.get("end_heading_err_deg") or {}
            o.append("| %s | %s | %s | %s | %s | %s |" % (METHOD_UA.get(md, md), a.get("n"), a.get("mean_abs"), a.get("max_abs"),
                                                        b.get("mean_abs"), v.get("invalid_runs")))
        if T.get("route_pairs"):
            o.append("")
            o.append("Порівняння: `%s`" % json.dumps(T["route_pairs"], ensure_ascii=False))
        o.append("")
        o.append("- У статистику йдуть лише повні проходи (жоден відрізок не зупинений захистом від перешкод).")
        o.append("")
        o += _tbl(T.get("route_runs", []), ["route", "mode", "valid", "side_m", "end_dx_m", "end_dy_m", "end_error_m",
                                            "end_heading_err_deg", "gz_total_deg", "corrections", "stopped", "q"],
                  ["маршрут", "режим", "повний", "сторона, м", "dx, м", "dy, м", "похибка, м", "курс, °", "Σ gz, °",
                   "поправок", "зупинено захистом", "якість"])
    elif mode == "goto":
        o.append("**Без корекції:** ровер їде дугою, яку спланувала модель; «до цілі» — якість планування, «від прогнозу» — "
                 "наскільки модель вгадала, де ровер зупиниться. **З корекцією:** модель + гіроскоп + LiDAR. Кінцеве положення "
                 "міряє LiDAR у зупинці.")
        o.append("")
        o.append("| модель | n | без корекції: до цілі, см | макс., см | від прогнозу, см | з корекцією: до цілі, см | n | p | δ Кліффа |")
        o.append("|---|---|---|---|---|---|---|---|---|")
        gm = T.get("goto_methods") or {}
        for n, st in (T.get("goto_stats") or {}).items():
            a, b, f = st["arrival_err_cm"] or {}, st["prediction_err_cm"] or {}, st.get("fused_err_cm") or {}
            c = gm.get(n) or {}
            o.append("| %s | %s | %s | %s | %s | %s | %s | %s | %s |" % (n, a.get("n"), a.get("mean"), a.get("max_abs"), b.get("mean"),
                                                                     f.get("mean"), f.get("n"), c.get("p"), c.get("cliffs_delta")))
        if T.get("goto_compare"):
            o.append("")
            o.append("Порівняння з кінематичною моделлю (U-критерій Манна-Вітні): `%s`" % json.dumps(T["goto_compare"], ensure_ascii=False))
        o.append("")
        o += _tbl(T.get("goto_runs", []), ["trial", "model", "method", "target", "dl", "time_s", "pred", "end", "err_cm",
                                           "pred_err_cm", "early", "stop", "hold_s", "coast_add", "q", "invalid"],
                  ["спроба", "модель", "метод", "ціль, м", "Δ", "час, с", "прогноз, м", "факт, м", "до цілі, см", "від прогнозу, см",
                   "зупинено", "кінець", "утримання команди, с", "поправка, м", "якість", "не враховано"])
    elif mode == "marks":
        o.append("Положення ровера в кожній мітці за трьома оцінками (м, °). Порівняння з рулеткою — після введення відстаней "
                 "у розділі «Стаття» (зведення для статті).")
        o.append("")
        o.append("| мітка | LiDAR у зупинці | якість | LiDAR у русі | гіроскоп + модель |")
        o.append("|---|---|---|---|---|")
        f3 = lambda p: "(%.3f, %.3f, %.1f°)" % tuple(p) if p else "—"
        for m_ in T.get("marks") or []:
            if m_.get("skipped"):
                o.append("| %s | пропущено | | | |" % m_["idx"])
                continue
            o.append("| %s | %s | %s | %s | %s |" % (m_["idx"], f3(m_.get("static")), m_.get("q"), f3(m_.get("odom")), f3(m_.get("dr"))))
        if T.get("marks_emu_err_cm"):
            o.append("")
            o.append("Емулятор, справжня похибка положення, см: `%s`" % json.dumps(T["marks_emu_err_cm"], ensure_ascii=False))
    elif mode == "dataset":
        o.append("- Епізодів: %d; таблиці: `dataset_50hz.csv`, `dataset_episodes.csv`" % len(T.get("episodes", [])))
        o.append("")
        o += _tbl(T.get("episodes", []), ["episode", "t_start", "t_end", "commands", "end_dx_m", "end_dy_m", "end_dth_deg", "q"],
                  ["епізод", "t₀", "t₁", "команд", "dx, м", "dy, м", "dθ, °", "якість"])
    o.append("")
    return o


def write_report(outdir, S, segs):
    m = S["meta"]
    o = []
    o.append("# WAVE ROVER — звіт тесту діагностики та ідентифікації")
    o.append("")
    o.append("- Версія тесту: %s; початок: %s; кінець: %s" % (m.get("version"), m.get("started"), m.get("finished")))
    o.append("- Хост: %s; Python %s; %s" % (m.get("host"), m.get("python"), m.get("platform")))
    if m.get("os_release"):
        o.append("- ОС: %s" % "; ".join(m["os_release"]))
    o.append("- Порти: ESP32 `%s`, LiDAR `%s`; демо: %s" % (m.get("mcu_port"), m.get("lidar_port"), m.get("demo")))
    o.append("- LiDAR info: %s" % json.dumps(m.get("lidar_info"), ensure_ascii=False))
    o.append("- Статистика зв'язку: ESP32 %s; LiDAR %s" % (json.dumps(m.get("mcu_stats")), json.dumps(m.get("lidar_stats"))))
    if m.get("aborted"):
        o.append("- **Тест перервано:** %s" % m["aborted"])
    o.append("")
    if S.get("setup"):
        o.append("- Умови: `%s`" % json.dumps(S["setup"], ensure_ascii=False))
    if S.get("battery"):
        b = S["battery"]
        o.append("- Батарея: на старті %s В, у кінці %s В, мінімум %s В, у русі в середньому %s В" % (
            b.get("start_v"), b.get("end_v"), b.get("min_v"), b.get("mean_moving_v")))
    o.append("")
    o.append("## 0. Попередження")
    o += ["- " + w for w in S["warnings"]] or ["- немає"]
    o.append("")

    o.append("## 1. Протокол ESP32")
    p = S["protocol"]
    o.append("Стратегія IMU: `%s`" % json.dumps(p.get("imu_strategy"), ensure_ascii=False))
    o.append("")
    o.append("| T | кількість | медіана dt, с | макс. пауза, с | ключі |")
    o.append("|---|---|---|---|---|")
    for T, d in sorted(p["by_T"].items()):
        if T == "non-json":
            continue
        o.append("| %s | %s | %s | %s | %s |" % (T, d["count"], fmt(d["median_dt_s"], 4), fmt(d["max_gap_s"]),
                                                ", ".join(d["keys"])))
    o.append("")
    o.append("Приклади відповідей:")
    o.append("```")
    for T, d in sorted(p["by_T"].items()):
        for s in d.get("samples", []):
            o.append("%s: %s" % (T, s))
    o.append("```")
    o.append("Частоти на етапі перевірки (Гц за типами): `%s`" % json.dumps(p.get("discovery"), ensure_ascii=False))
    o.append("Частота надсилання команд T:1: %s Гц" % fmt(p.get("tx_cmd_rate_hz"), 1))
    o.append("")

    o.append("## 2. Сигнали IMU")
    sg = S["signals"]
    o.append("yaw=`%s`, gz=`%s`, roll=`%s`, pitch=`%s`; зразків yaw %s, gz %s" % (
        sg["yaw_key"], sg["gz_key"], sg["roll_key"], sg["pitch_key"], sg["yaw_samples"], sg["gz_samples"]))
    o.append("")
    o.append("| етап | yaw, Гц | макс. пауза yaw, с | gz, Гц | макс. пауза gz, с |")
    o.append("|---|---|---|---|---|")
    for k, r in sg.get("rates_by_phase", {}).items():
        o.append("| %s | %s | %s | %s | %s |" % (k, fmt(r["yaw_hz"], 1), fmt(r["yaw_max_gap_s"]), fmt(r["gz_hz"], 1),
                                                fmt(r["gz_max_gap_s"])))
    o.append("")
    o.append("## 3. Статика")
    for k, r in S.get("static", {}).items():
        o.append("- **%s**: %s" % (k, json.dumps(r, ensure_ascii=False)))
    o.append("")
    o.append("## 4. LiDAR")
    o.append("```")
    o.append(json.dumps(S.get("lidar"), ensure_ascii=False, indent=1))
    o.append("```")
    o.append("")
    if S.get("tests"):
        o += _tests_report(S)
        if S.get("demo_truth"):
            o.append("## Демо: справжні параметри емулятора")
            o.append("```")
            o.append(json.dumps(S["demo_truth"], ensure_ascii=False, indent=1))
            o.append("```")
        o.append("")
        o.append("_Аналіз: %s с. Синхронна таблиця 50 Гц: dataset_50hz.csv; сирі дані: serial.jsonl.gz, lidar_scans.jsonl.gz, events.jsonl._"
                 % S.get("analysis_seconds"))
        (Path(outdir) / "report.md").write_text("\n".join(o) + "\n", encoding="utf-8")
        return
    o.append("## 5. Повороти на місці (ω>0 — у заданому напрямку)")
    sm = S.get("spin_model", {})
    for d in ("ccw", "cw"):
        r = sm.get(d, {})
        o.append("- **%s**: підсилення %s °/с на од., мертва зона u₀=%s, насичення: %s (u≈%s, ω_max≈%s °/с)" % (
            d, fmt(r.get("gain_dps_per_u"), 1), fmt(r.get("deadzone_u"), 3),
            "так" if r.get("saturation_suspected") else "не виявлено",
            fmt(r.get("saturation_u_est"), 3), fmt(r.get("omega_max_dps"), 1)))
    o.append("- τ (розгін), медіана: %s с [IQR %s]; запізнення L: %s с; τ (гальмування): %s с" % (
        fmt(sm.get("tau_on_s_median")), sm.get("tau_on_s_iqr"), fmt(sm.get("delay_on_s_median")),
        fmt(sm.get("tau_off_s_median"))))
    o.append("- Центр обертання в системі лідара: `%s`" % json.dumps(sm.get("icr_in_lidar_frame_m")))
    o.append("- Центр обертання відносно геометричного центру ровера: `%s`"
             % json.dumps(sm.get("icr_from_geometric_centre_m"), ensure_ascii=False))
    o.append("- Масштаб gz (LiDAR/gz): `%s`" % json.dumps(sm.get("gz_scale_lidar_over_gz"), ensure_ascii=False))
    o.append("- Масштаб yaw (LiDAR/IMU): `%s`" % json.dumps(sm.get("yaw_scale_lidar_over_imu")))
    o.append("- Кут y від ESP32 проти LiDAR (Δθ_LiDAR/Δy): `%s`" % json.dumps(sm.get("esp32_yaw_y_vs_lidar")))
    o.append("- Перехідний процес за gz: `%s`" % json.dumps(sm.get("step_response_gz"), ensure_ascii=False))
    if S.get("tilt"):
        o.append("- Нахил: `%s`" % json.dumps(S["tilt"], ensure_ascii=False))
    o.append("")
    o.append("ω_gz — середня за інтегралом gz; ω_y — за кутом y ESP32 (для порівняння); t63/t90 — час від команди; "
             "відкат — недоліт gz після стопу, % від усталеної")
    o.append("")
    o.append("| сегмент | u | T_on, с | ω_LiDAR, °/с | ω_gz, °/с | ω_y, °/с | gz уст. | t10, с | t63, с | t90, с | відкат, % | якість | ICR x,y, м | нахил p/r макс / акс., ° |")
    o.append("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    for s in segs:
        if s["seg"] not in ("spin", "spinlong"):
            continue
        wy = (s["yaw_y_dyaw_deg"] / s["T_on"]) if s.get("yaw_y_dyaw_deg") is not None and s["T_on"] > 0 else None
        o.append("| %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s / %s |" % (
            s["name"], fmt(s["u"], 3), fmt(s["T_on"], 2), fmt(s.get("lidar_omega_ss_dps"), 1),
            fmt(s.get("imu_omega_avg_dps"), 1), fmt(wy, 1), fmt(s.get("gz_ss_raw"), 1),
            fmt(s.get("step_t10_s"), 3), fmt(s.get("step_t63_s"), 3), fmt(s.get("step_t90_s"), 3),
            fmt(s.get("stop_undershoot_pct"), 0), fmt(s.get("lidar_match_quality"), 2),
            ("%.3f, %.3f" % (s["icr_x_m"], s["icr_y_m"])) if s.get("icr_x_m") is not None else "—",
            fmt(s.get("tilt_fused_max_deg"), 0), fmt(s.get("tilt_acc_mean_deg"), 1)))
    o.append("")
    o.append("## 6. Прямолінійний рух")
    ln = S.get("lines", {})
    o.append("```")
    o.append(json.dumps(ln, ensure_ascii=False, indent=1))
    o.append("```")
    for key, title in (("curvature_fwd", "вперед"), ("curvature_back", "назад")):
        c = ln.get(key)
        if c:
            o.append("- **Кривизна руху %s:** %.1f °/м (σ %.1f, n=%d) → радіус ≈ %s м, %s; відхилення ≈ %s см на 1 м, %s см на 2 м; "
                     "дисбаланс бортів ≈ %s %% (χ=1, нижня оцінка)" % (title, c["deg_per_m"], c["std"] or 0, c["n"], c["radius_m"],
                                                                     c["direction"], c["lateral_cm_per_1m"], c["lateral_cm_per_2m"],
                                                                     c["side_speed_imbalance_pct_chi1"]))
    o.append("")
    o.append("| сегмент | u | T_on, с | відстань, м | напрям, ° | v сер., м/с | бічне зміщення, м | Δкурсу LiDAR, ° | Δкурсу IMU, ° | кривизна, °/м | якість |")
    o.append("|---|---|---|---|---|---|---|---|---|---|---|")
    for s in segs:
        if s["seg"] != "line":
            continue
        o.append("| %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s |" % (
            s["name"], fmt(s["u"], 3), fmt(s["T_on"], 2), fmt(s.get("lidar_dist_m")), fmt(s.get("lidar_dir_deg"), 1),
            fmt(s.get("v_avg_mps"), 3), fmt(s.get("lateral_m")), fmt(s.get("lidar_dtheta_deg"), 2),
            fmt(s.get("imu_dyaw_deg"), 2), fmt(s.get("curvature_deg_per_m"), 1), fmt(s.get("lidar_match_quality"), 2)))
    o.append("")
    if S.get("chi_effective"):
        o.append("**χ_eff по рівнях** (v — з прямолінійного руху за тієї ж команди; ω — поворот на місці):")
        o.append("")
        o.append("| u | ω, °/с | v прямо, м/с | χ·B, м | χ (B=%s мм) | v екстрапольовано |" % ((S.get("setup") or {}).get("track_mm") or "?"))
        o.append("|---|---|---|---|---|---|")
        B = ((S.get("setup") or {}).get("track_mm") or 0) / 1000.0
        for r in S["chi_effective"]:
            o.append("| %s | %s | %s | %s | %s | %s |" % (r["u"], r["omega_dps"], r["v_straight_mps"], r["chiB_m"],
                                                       fmt(r["chiB_m"] / B, 2) if B else "—", "так" if r["extrapolated_v"] else "ні"))
        o.append("")
    if S.get("effective_track"):
        o.append("**Ефективна колія:** `%s`" % json.dumps(S["effective_track"], ensure_ascii=False))
        o.append("")
    if S.get("demo_truth"):
        o.append("## Демо: справжні параметри емулятора (для перевірки аналізу)")
        o.append("```")
        o.append(json.dumps(S["demo_truth"], ensure_ascii=False, indent=1))
        o.append("```")
    o.append("")
    o.append("_Аналіз: %s с. Сирі дані: serial.jsonl.gz, lidar_scans.jsonl.gz, events.jsonl; повні числа — summary.json._"
             % S.get("analysis_seconds"))
    (Path(outdir) / "report.md").write_text("\n".join(o) + "\n", encoding="utf-8")


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    analyze(sys.argv[1], verbose=True)
    print("report.md і summary.json записано в", sys.argv[1])
