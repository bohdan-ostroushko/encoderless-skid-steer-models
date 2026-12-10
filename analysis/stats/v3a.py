import os
import sys, csv, math, statistics as st, pickle, random, time
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "code")))
import rover_learn as rl, rover_drive as rd
import numpy as np
from scipy.stats import wilcoxon
R = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "data", "runs"))
IDENT = {"Паркет": dict(k_delta=6.168, line_k=1.759, line_u0=0.0374, spin_table=[[0.108, 0.0], [0.13, 15.1], [0.16, 46.5], [0.19, 72.4], [0.22, 98.4], [0.25, 122.1], [0.28, 147.9], [0.3, 160.7], [0.32, 182.4], [0.4, 249.3]]),
         "Плитка": dict(k_delta=3.425, line_k=1.717, line_u0=0.0378, spin_table=[[0.148, 0.0], [0.16, 13.9], [0.19, 31.1], [0.22, 56.4], [0.25, 73.9], [0.28, 79.0], [0.3, 114.5], [0.32, 130.2], [0.4, 194.7], [0.5, 293.1]])}
def load(L, split, norm=True):
    eps = {}
    for r in csv.DictReader(open(f"{R}/{L}/samples_10hz.csv", encoding="utf-8")):
        if r["split"] != split: continue
        q = {k: float(r[k]) for k in ("t", "x", "y", "th", "v", "w", "L", "R")}; V = float(r["batt_v"] or 12)
        if norm: q["L"] *= V / 12; q["R"] *= V / 12
        eps.setdefault((r["run"], r["episode"]), []).append(q)
    return [{"rows": eps[k], "key": k} for k in sorted(eps)]
def ep_err(m, rows, H=20):
    pe, he = [], []
    for k0 in range(rl.HIST, len(rows) - H, 2):
        p, t = rl.rollout(m, rows, k0, H)
        pe.append(math.hypot(p[0] - t[0], p[1] - t[1])); he.append(abs(math.degrees(rl.wrap(p[2] - t[2]))))
    return st.mean(pe), st.mean(he), len(pe)
out = {}
for L, sf in (("learn_20261201_164447", "Паркет"), ("learn_20261202_011245", "Плитка")):
    test_n = load(L, "test"); test_raw = load(L, "test", norm=False)
    kin = rd.IdentModel(IDENT[sf])
    for H in (5, 10, 20, 50):
        out[(sf, "kin", H)] = [ep_err(kin, e["rows"], H) for e in test_raw]
    models = rl.load_models(f"{R}/{L}")
    phys = getattr(models["Фізична (сіра скринька)"], "inner", models["Фізична (сіра скринька)"])
    out[(sf, "phys", 20)] = [ep_err(phys, e["rows"]) for e in test_n]
    # validation sensitivity
    train = load(L, "train")
    print(sf, "train eps", len(train), "test", len(test_n))
    nval = 6 if sf == "Паркет" else 10
    for seed in (1, 2, 3):
        rr = random.Random(100 + seed); idx = list(range(len(train))); rr.shuffle(idx)
        val = [train[i] for i in idx[:nval]]; core = [train[i] for i in idx[nval:]]
        X, Y, _ = rl.dataset(core); Xv, Yv, _ = rl.dataset(val)
        t0 = time.time()
        mlp = rl.MLP(hidden=32, seed=1).fit(X, Y, Xv=Xv, Yv=Yv, log=lambda *a: None)
        hyb = rl.Hybrid(hidden=24, seed=2, base=phys).fit(X, Y, Xv=Xv, Yv=Yv, log=lambda *a: None)
        out[(sf, "mlp_v", seed)] = [ep_err(mlp, e["rows"]) for e in test_n]
        out[(sf, "hyb_v", seed)] = [ep_err(hyb, e["rows"]) for e in test_n]
        print(" seed", seed, "%.1fs" % (time.time() - t0))
pickle.dump(out, open("v3a.pkl", "wb"))
