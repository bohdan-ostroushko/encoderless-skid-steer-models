import os
import sys, json, csv, math, statistics as st
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "code")))
import rover_learn as rl
import numpy as np
from scipy.stats import wilcoxon
R = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "data", "runs"))
OUT = {}
for L, sf in (("learn_20261201_164447", "Паркет"), ("learn_20261202_011245", "Плитка")):
    models = rl.load_models(f"{R}/{L}")
    eps = {}
    for r in csv.DictReader(open(f"{R}/{L}/samples_10hz.csv", encoding="utf-8")):
        if r["split"] != "test": continue
        key = (r["run"], r["episode"])
        eps.setdefault(key, []).append({k: float(r[k]) for k in ("t", "x", "y", "th", "v", "w", "L", "R")} | {"V": float(r["batt_v"] or 12)})
    S = json.load(open(f"{R}/{L}/summary.json"))
    for norm in (False, True):
        res = {}
        for name, m in models.items():
            inner = getattr(m, "inner", m)
            per = []
            for key, rows in eps.items():
                rr = [dict(q, L=q["L"] * q["V"] / 12, R=q["R"] * q["V"] / 12) for q in rows] if norm else rows
                pe = []; he = []
                for k0 in range(rl.HIST, len(rr) - 20, 2):
                    p, t = rl.rollout(inner, rr, k0, 20)
                    pe.append(math.hypot(p[0] - t[0], p[1] - t[1])); he.append(abs(math.degrees(rl.wrap(p[2] - t[2]))))
                if pe: per.append((key, st.mean(pe), st.mean(he), len(pe)))
            res[name] = per
        allm = {n: sum(e * c for _, e, _, c in v) / sum(c for *_, c in v) for n, v in res.items()}
        print(L, "norm", norm, {n[:8]: round(100 * x, 2) for n, x in allm.items()}, "summary:", {n[:8]: round(100 * S["test"][n]["h20"]["pos_mean_m"], 2) for n in S["test"]})
        OUT[(sf, norm)] = res
import pickle; pickle.dump(OUT, open("paired.pkl", "wb"))
