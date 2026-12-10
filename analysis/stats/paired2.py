import os
import sys, json, csv, math, statistics as st, pickle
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
        q = {k: float(r[k]) for k in ("t", "x", "y", "th", "v", "w", "L", "R")}; V = float(r["batt_v"] or 12)
        q["L"] *= V / 12; q["R"] *= V / 12
        eps.setdefault((r["run"], r["episode"]), []).append(q)
    keys = sorted(eps)
    for name, m in models.items():
        inner = getattr(m, "inner", m)
        for H in (5, 10, 20, 50):
            P, Hd = [], []
            for key in keys:
                rr = eps[key]; pe = []; he = []
                for k0 in range(rl.HIST, len(rr) - H, 2):
                    p, t = rl.rollout(inner, rr, k0, H)
                    pe.append(math.hypot(p[0] - t[0], p[1] - t[1])); he.append(abs(math.degrees(rl.wrap(p[2] - t[2]))))
                P.append((st.mean(pe), len(pe)) if pe else (None, 0)); Hd.append((st.mean(he), len(he)) if he else (None, 0))
            OUT[(sf, name, H)] = (P, Hd)
    print(sf, len(keys), "episodes")
pickle.dump(OUT, open("paired2.pkl", "wb"))
