"""Additional checks quoted in the article (section «Матеріали і методи» / «Результати»):
1) lateral-to-longitudinal displacement ratio on 0.5 s segments (v_y = 0 assumption);
2) sensitivity of k_delta and c to the quasi-steady threshold;
3) planning (numerical inversion) time of the go-to-point test per model.
Run from this folder: python extra_checks.py"""
import os, sys, csv, json, math, glob, statistics as st
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.abspath(os.path.join(HERE, "..", "..", "code")))
import rover_learn as rl
R = os.path.abspath(os.path.join(HERE, "..", "..", "data", "runs"))
LEARN = (("learn_20261201_164447", "parquet"), ("learn_20261202_011245", "tile"))

def episodes(L, split=None, norm=False):
    eps = {}
    for r in csv.DictReader(open(f"{R}/{L}/samples_10hz.csv", encoding="utf-8")):
        if split and r["split"] != split: continue
        q = {k: float(r[k]) for k in ("t", "x", "y", "th", "v", "w", "L", "R")}
        if norm:
            V = float(r["batt_v"] or 12); q["L"] *= V / 12; q["R"] *= V / 12
        eps.setdefault((r["run"], r["episode"]), []).append(q)
    return list(eps.values())

print("1) lateral / longitudinal displacement, 0.5 s segments without spin-in-place")
W = 5
for L, sf in LEARN:
    lat, lon, dth = [], [], []
    for rows in episodes(L):
        for i in range(0, len(rows) - W, W):
            a, b = rows[i], rows[i + W]
            if any(rows[j]["L"] * rows[j]["R"] < 0 for j in range(i, i + W)): continue
            d = math.atan2(math.sin(b["th"] - a["th"]), math.cos(b["th"] - a["th"]))
            th = a["th"] + 0.5 * d; dx, dy = b["x"] - a["x"], b["y"] - a["y"]
            lon.append(abs(math.cos(th) * dx + math.sin(th) * dy)); lat.append(abs(-math.sin(th) * dx + math.cos(th) * dy)); dth.append(abs(d))
    lat, lon, dth = map(np.array, (lat, lon, dth)); m = lon > 0.045
    s, t = m & (dth < 0.087), m & (dth >= 0.087)
    print(f"  {sf}: all {lat[m].sum()/lon[m].sum():.3f}; straight {lat[s].sum()/lon[s].sum():.3f}; turning >5 deg {lat[t].sum()/lon[t].sum():.3f}")

print("2) k_delta, c vs quasi-steady threshold (rad/s per step)")
for L, sf in LEARN:
    X, Y, _ = rl.dataset([{"rows": e} for e in episodes(L, "train", norm=True)])
    p = rl.PhysModel().fit(X, Y, log=lambda *a: None).p
    for thr in (0.08, 0.10, 0.15, 0.25, 0.4):
        a11 = a12 = a22 = b1 = b2 = 0.0
        for f, y in zip(X, Y):
            if f[2] * f[3] > 0 and abs(y[1] - f[1]) < thr:
                dl, v = 0.5 * (f[3] - f[2]), p["K"] * rl.dz(0.5 * (f[2] + f[3]), p["u0"])
                a11 += dl * dl; a12 += dl * v; a22 += v * v; b1 += dl * y[1]; b2 += v * y[1]
        det = a11 * a22 - a12 * a12
        print(f"  {sf} thr {thr}: k_delta {(b1*a22-b2*a12)/det:.2f}  c {(a11*b2-a12*b1)/det:.3f}")

print("3) go-to-point planning time (open loop), median s")
pt = {}
for d in ("wave_rover_test_20261201_170859", "wave_rover_test_20261201_172529", "wave_rover_test_20261210_005029", "wave_rover_test_20261202_034453"):
    for line in open(f"{R}/{d}/events.jsonl", encoding="utf-8"):
        e = json.loads(line)
        if "plan_s" in e and e.get("method") == "open":
            pt.setdefault(e.get("model"), []).append(e["plan_s"])
for k, v in pt.items():
    print(f"  {k}: n {len(v)}, median {st.median(v):.2f}")
