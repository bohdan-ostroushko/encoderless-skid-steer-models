import os
import sys, json, gzip, math, csv, pickle, bisect
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "code")))
import rover_analysis as A
R = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "data", "runs"))
def load(run):
    d = f"{R}/wave_rover_test_{run}"
    ev = [json.loads(l) for l in open(d + "/events.jsonl")]
    scans = [json.loads(l) for l in gzip.open(d + "/lidar_scans.jsonl.gz", "rt")]
    gz = [(float(r["t"]), float(r["gz"])) for r in csv.DictReader(open(d + "/dataset_50hz.csv"))]
    return ev, scans, gz
def track(ev, scans, gz, t0, t1):
    seq = [s for s in scans if t0 - 0.25 <= s["t1"] <= t1]
    gts = [t for t, _ in gz]
    bias = sum(v for t, v in gz if t0 - 3 < t < t0 - 0.3 and abs(v) < 2) / max(1, sum(1 for t, v in gz if t0 - 3 < t < t0 - 0.3 and abs(v) < 2))
    def gint(a, b):
        i, j = bisect.bisect_left(gts, a), bisect.bisect_left(gts, b)
        return sum((gz[k][1] - bias) * 0.02 for k in range(i, j))
    ref = A.scan_points(seq[0]); kf = (0.0, 0.0, 0.0); x = y = th = 0.0; out = [(0.0, 0.0, 0.0, seq[0]["t1"])]; tprev = seq[0]["t1"]
    kfpts = ref
    for s in seq[1:]:
        cur = A.scan_points(s)
        thp = th + gint(tprev, s["t1"])
        # predicted pose relative to keyframe
        c, sn = math.cos(math.radians(kf[2])), math.sin(math.radians(kf[2]))
        dx, dy = x - kf[0], y - kf[1]
        rx, ry = c * dx + sn * dy, -sn * dx + c * dy
        r = A.match(kfpts, cur, thp - kf[2], 6, 0.12, (rx, ry))
        if r and r["quality"] > 0.5:
            rth, rtx, rty = r["dth_deg"], r["tx"], r["ty"]
            x = kf[0] + c * rtx - sn * rty; y = kf[1] + sn * rtx + c * rty; th = kf[2] + rth
            if math.hypot(rtx, rty) > 0.25 or abs(rth) > 25:
                kf = (x, y, th); kfpts = cur
        else:
            th = thp
        tprev = s["t1"]; out.append((x, y, th, s["t1"]))
    return out
def seg_window(ev, prefix):
    st = [e for e in ev if e["kind"] == "seg_start" and e["name"].startswith(prefix) and "_ret" not in e["name"]]
    sp = [e for e in ev if e["kind"] == "seg_stop" and e["name"].startswith(prefix) and "_ret" not in e["name"]]
    return st[0]["t"], sp[-1]["t"] + 0.8
OUT = {}
ev, sc, gz = load("20261210_004044")
for m in ("open", "closed", "fused"):
    a, b = seg_window(ev, "hold_%s_fwd_r1" % m); OUT[("line", m)] = track(ev, sc, gz, a, b); print("line", m, OUT[("line", m)][-1][:3])
ev, sc, gz = load("20261202_033128")
for m in ("open", "closed", "fused"):
    a, b = seg_window(ev, "route_%s_r1_" % m); OUT[("square", m)] = track(ev, sc, gz, a, b); print("square", m, OUT[("square", m)][-1][:3])
ev, sc, gz = load("20261210_005029")
for m in ("o", "f"):
    a, b = seg_window(ev, "goto_ident_%s_t2_r1" % m); OUT[("goto", m)] = track(ev, sc, gz, a, b)
    gs = next(e for e in ev if e["kind"] == "goto_start" and e["seg"] == "goto_ident_%s_t2_r1" % m)
    ge = next(e for e in ev if e["kind"] == "goto_end" and e["seg"] == "goto_ident_%s_t2_r1" % m)
    OUT[("goto_meta", m)] = (gs, ge)
    print("goto", m, OUT[("goto", m)][-1][:3], gs.get("start"), gs.get("target"), ge.get("end"), ge.get("err_cm"))
pickle.dump(OUT, open("traj.pkl", "wb"))
