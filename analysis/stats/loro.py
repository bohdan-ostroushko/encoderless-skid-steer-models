import os
import sys, csv, math, statistics as st, pickle, random, time
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "code")))
import rover_learn as rl, rover_drive as rd
import numpy as np
R = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "data", "runs"))
exec(open("v3a.py").read().split("def load")[0].split("R = ")[1].split("\n",1)[1])  # IDENT
def load_all(L, norm=True):
    eps = {}
    for r in csv.DictReader(open(f"{R}/{L}/samples_10hz.csv", encoding="utf-8")):
        q = {k: float(r[k]) for k in ("t", "x", "y", "th", "v", "w", "L", "R")}; V = float(r["batt_v"] or 12)
        if norm: q["L"] *= V / 12; q["R"] *= V / 12
        eps.setdefault((r["run"], r["episode"]), []).append(q)
    return [{"rows": eps[k], "run": k[0], "key": k} for k in sorted(eps)]
def ep_err(m, rows, H=20):
    pe, he = [], []
    for k0 in range(rl.HIST, len(rows) - H, 2):
        p, t = rl.rollout(m, rows, k0, H)
        pe.append(math.hypot(p[0] - t[0], p[1] - t[1])); he.append(abs(math.degrees(rl.wrap(p[2] - t[2]))))
    return (st.mean(pe), st.mean(he), len(pe)) if pe else None
q = lambda *a, **k: None
OUT = {}
for L, sf in (("learn_20261201_164447", "Паркет"), ("learn_20261202_011245", "Плитка")):
    E = load_all(L); Eraw = {e["key"]: e for e in load_all(L, norm=False)}
    runs = sorted({e["run"] for e in E if e["run"].startswith("wave_rover_test")})
    print(sf, "runs", runs, "episodes", len(E))
    kin = rd.IdentModel(IDENT[sf])
    for fr in runs:
        t0 = time.time()
        test = [e for e in E if e["run"] == fr]; train = [e for e in E if e["run"] != fr]
        rr = random.Random(7); idx = list(range(len(train))); rr.shuffle(idx)
        val = [train[idx[0]]]; core = [train[i] for i in idx[1:]]
        Xa, Ya, _ = rl.dataset(train); X, Y, _ = rl.dataset(core); Xv, Yv, _ = rl.dataset(val)
        phys = rl.PhysModel().fit(Xa, Ya, log=q)
        arx = rl.ARXModel().fit(Xa, Ya, log=q)
        mlp = rl.MLP(hidden=32, seed=1).fit(X, Y, Xv=Xv, Yv=Yv, log=q)
        hyb = rl.Hybrid(hidden=24, seed=2, base=phys).fit(X, Y, Xv=Xv, Yv=Yv, log=q)
        gbt = rl.GBT().fit(X, Y, Xv=Xv, Yv=Yv, log=q)
        ms = {"none": rl.Persistence(), "phys": phys, "arx": arx, "mlp": mlp, "hyb": hyb, "gbt": gbt}
        for n, m in ms.items():
            OUT[(sf, fr, n)] = [x for x in (ep_err(m, e["rows"]) for e in test) if x]
        OUT[(sf, fr, "kin")] = [x for x in (ep_err(kin, Eraw[e["key"]]["rows"]) for e in test) if x]
        print("  fold", fr[-15:], "test eps", len(test), "%.0fs" % (time.time() - t0), flush=True)
pickle.dump(OUT, open("loro.pkl", "wb"))
