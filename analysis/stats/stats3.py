import json, statistics as st
from scipy.stats import mannwhitneyu
import numpy as np
calls = json.load(open("calls.json"))
def mw(a, b): return float(mannwhitneyu(a, b, alternative="two-sided", method="auto").pvalue)
def cliff(a, b):
    gt = sum(1 for x in a for y in b if x > y); lt = sum(1 for x in a for y in b if x < y); return (gt - lt) / (len(a) * len(b))
def holm(ps):
    idx = sorted(range(len(ps)), key=lambda i: ps[i]); m = len(ps); adj = [0] * m; run = 0
    for r, i in enumerate(idx):
        run = max(run, min(1, (m - r) * ps[i])); adj[i] = run
    return adj
def boot(v, n=2000, seed=7):
    rng = np.random.default_rng(seed); v = np.array(v); m = rng.choice(v, (n, len(v))).mean(1); return [round(float(x), 1) for x in np.percentile(m, [2.5, 97.5])]
res = {}
for c in calls:
    if c["line"] != 917: continue
    res.setdefault(c["k"], []).append((c["n"], c["a"], c["b"]))
for k, lst in res.items():
    ps = [mw(a, b) if len(a) >= 2 and len(b) >= 2 else None for _, a, b in lst]
    valid = [p for p in ps if p is not None]
    adj = holm(valid); it = iter(adj)
    print("==", k)
    allo, allf = [], []
    for (n, a, b), p in zip(lst, ps):
        allo += a; allf += b
        print("  %-30s open n=%d %.1f %s fused n=%d %.1f %s p=%s holm=%s d=%.2f" % (n[:30], len(a), st.mean(a), boot(a), len(b), st.mean(b), boot(b),
              "%.4f" % p if p else "-", "%.3f" % next(it) if p else "-", cliff(a, b)))
    print("  pooled open n=%d %.2f %s fused n=%d %.2f %s p=%.2e d=%.2f" % (len(allo), st.mean(allo), boot(allo), len(allf), st.mean(allf), boot(allf), mw(allo, allf), cliff(allo, allf)))
# B, V, G holm
fam = json.load(open("fam.json"))
print({k: round(v["p"], 5) for k, v in fam.items()})
print("B holm", holm([1e-16, 1e-16, 0.0411, 0.0087]))
print("V holm", holm([0.0108, 1e-10]))
print("G holm", holm([0.0488, 0.0073, 0.0495, 0.0441]))
