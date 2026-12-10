import os
import sys, json, math, glob, statistics as st
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "code")))
import rover_paper as P
from scipy.stats import mannwhitneyu, wilcoxon
import numpy as np
R = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "data", "runs"))
calls = json.load(open("calls.json"))
def mw(a, b):
    r = mannwhitneyu(a, b, alternative="two-sided", method="auto")
    return float(r.pvalue)
def cliff(a, b):
    gt = sum(1 for x in a for y in b if x > y); lt = sum(1 for x in a for y in b if x < y)
    return (gt - lt) / (len(a) * len(b))
def boot(v, n=2000, seed=7):
    rng = np.random.default_rng(seed); v = np.array(v)
    m = rng.choice(v, (n, len(v))).mean(1); return np.percentile(m, [2.5, 97.5]).tolist()
def holm(ps):
    idx = sorted(range(len(ps)), key=lambda i: ps[i]); m = len(ps); adj = [0]*m; run = 0
    for r, i in enumerate(idx):
        run = max(run, min(1, (m - r) * ps[i])); adj[i] = run
    return adj
out = {}
# ---- B pooled + turns + route from the paper's own comparisons
fam = {}
for c in calls:
    if c["line"] in (745, 786, 823):
        key = (c["line"], c["k"], c["x"], c["y"])
        a, b = c["a"], c["b"]
        fam[key] = dict(n=(len(a), len(b)), ma=st.mean(a), mb=st.mean(b), ratio=st.mean(a)/st.mean(b), p=mw(a, b), d=cliff(a, b))
for k, v in fam.items(): print(k, {kk: (round(vv, 4) if isinstance(vv, float) else vv) for kk, vv in v.items()})
json.dump({str(k): v for k, v in fam.items()}, open("fam.json", "w"), ensure_ascii=False)
