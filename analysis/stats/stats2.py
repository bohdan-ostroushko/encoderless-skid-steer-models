import os
import sys, json, statistics as st
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "code")))
import rover_paper as P
from scipy.stats import mannwhitneyu, wilcoxon
import numpy as np
R = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "data", "runs"))
def mw(a, b): return float(mannwhitneyu(a, b, alternative="two-sided", method="auto").pvalue)
def cliff(a, b):
    gt = sum(1 for x in a for y in b if x > y); lt = sum(1 for x in a for y in b if x < y); return (gt - lt) / (len(a) * len(b))
def boot(v, n=2000, seed=7):
    rng = np.random.default_rng(seed); v = np.array(v); m = rng.choice(v, (n, len(v))).mean(1); return [round(x, 3) for x in np.percentile(m, [2.5, 97.5])]
runs = [r for r in P.scan(R) if P.usable(r, set()) and r["mode"] == "heading"]
per = {}
for r in runs:
    S = P._json(r["dir"] / "summary.json") or {}
    T = S.get("tests") or {}
    xs = [x for x in T.get("heading_runs", []) if (x.get("q") or 0) >= 0.5]
    stall = P.fused_stall(r) if any(x["mode"] == "fused" for x in xs) else 0
    cal = bool((T.get("axis_calib") or {}).get("fwd_deg") is not None)
    sk = P.skey(r["surface"])
    d = {}
    for x in xs:
        if x["mode"] == "fused" and (stall > 0.4 or not cal): continue
        d.setdefault(x["mode"], []).append((abs(x["lateral_cm_per_m"]), abs(x["lateral_m"]) * 100, x["dist_m"], abs(x["heading_err_deg"])))
    per.setdefault(sk, []).append((r["started"], d, cal, round(stall, 2)))
for sk, lst in per.items():
    print("==", sk, len(lst), "runs")
    om, cm = [], []
    for started, d, cal, stall in lst:
        print(" ", started, cal, stall, {m: (len(v), round(st.mean([a for a, *_ in v]), 2)) for m, v in d.items()})
        if "open" in d and "closed" in d:
            om.append(st.mean([a for a, *_ in d["open"]])); cm.append(st.mean([a for a, *_ in d["closed"]]))
    w = wilcoxon(om, cm, method="exact")
    print("  run-level paired open vs closed: n_runs", len(om), "p=%.4f" % w.pvalue, "means", round(st.mean(om), 2), round(st.mean(cm), 2))
    for started, d, cal, stall in lst:
        if "fused" in d:
            c = [a for a, *_ in d["closed"]]; f = [a for a, *_ in d["fused"]]; o = [a for a, *_ in d["open"]]
            print("  same-run", started, "closed", len(c), round(st.mean(c), 3), boot(c), "fused", len(f), round(st.mean(f), 3), boot(f),
                  "ratio %.1f p=%.4f d=%.2f" % (st.mean(c) / st.mean(f), mw(c, f), cliff(c, f)),
                  "abs lateral cm fused", round(st.mean([b for _, b, *_ in d["fused"]]), 2), "closed", round(st.mean([b for _, b, *_ in d["closed"]]), 2),
                  "open", round(st.mean([b for _, b, *_ in d["open"]]), 1), "len", round(st.mean([l for *_, l, _ in d["fused"]]), 2),
                  "head fused", round(st.mean([h for *_, h in d["fused"]]), 2), "head closed", round(st.mean([h for *_, h in d["closed"]]), 2))
            print("     open vs fused p=%.4f" % mw(o, f))
print("=== V3 extras")
allo, allc = [], []
for sk, lst in per.items():
    for started, d, cal, stall in lst:
        if "open" in d and "closed" in d:
            o = st.mean([a for a, *_ in d["open"]]); c = st.mean([a for a, *_ in d["closed"]])
            allo.append(o); allc.append(c); print(sk, started, "ratio %.2f" % (o / c), "n", len(d["open"]), len(d["closed"]),
                 "abs open cm %.1f closed %.1f" % (st.mean([b for _, b, *_ in d["open"]]), st.mean([b for _, b, *_ in d["closed"]])),
                 "len open %.2f closed %.2f" % (st.mean([l for *_, l, _ in d["open"]]), st.mean([l for *_, l, _ in d["closed"]])))
        if "fused" in d:
            o = [a for a, *_ in d["open"]]
            print("  same-run open cm/m", len(o), round(st.mean(o), 2), boot(o), "abs", round(st.mean([b for _, b, *_ in d["open"]]), 2),
                  "fused raw mean %.4f closed raw %.4f" % (st.mean([a for a, *_ in d["fused"]]), st.mean([a for a, *_ in d["closed"]])))
print("pooled 10 runs wilcoxon exact p=%.5f" % wilcoxon(allo, allc, method="exact").pvalue, len(allo), "min ratio %.2f" % min(o / c for o, c in zip(allo, allc)))
