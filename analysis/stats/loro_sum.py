import pickle, numpy as np
from scipy.stats import wilcoxon
O = pickle.load(open("loro.pkl", "rb"))
M = ["none", "kin", "phys", "arx", "mlp", "hyb", "gbt"]
def wm(v, i=0): v = np.array(v); return (v[:, i] * v[:, 2]).sum() / v[:, 2].sum()
for sf in ("Паркет", "Плитка"):
    folds = sorted({k[1] for k in O if k[0] == sf})
    print("==", sf)
    for m in M:
        per = [100 * wm(O[(sf, f, m)]) for f in folds]; perh = [wm(O[(sf, f, m)], 1) for f in folds]
        allv = sum((O[(sf, f, m)] for f in folds), [])
        print("  %-5s pooled %.2f cm %.1f° | folds %s | head %s" % (m, 100 * wm(allv), wm(allv, 1), " ".join("%.2f" % x for x in per), " ".join("%.1f" % x for x in perh)))
    for m in ("kin", "mlp", "hyb", "arx", "gbt"):
        a = np.array([x[0] for f in folds for x in O[(sf, f, "phys")]]); b = np.array([x[0] for f in folds for x in O[(sf, f, m)]])
        foldwins = sum(wm(O[(sf, f, m)]) < wm(O[(sf, f, "phys")]) for f in folds)
        print("   phys-%s diff %.2f cm, eps better %d/%d, p=%.4g, folds better %d/%d" % (m, 100 * (a - b).mean(), ((a - b) > 0).sum(), len(a), wilcoxon(a, b).pvalue, foldwins, len(folds)))
