import pickle, numpy as np
from scipy.stats import wilcoxon
D = pickle.load(open("paired2.pkl", "rb"))
rng = np.random.default_rng(7)
def wmean(lst):
    v = [(m, c) for m, c in lst if m is not None]; return sum(m * c for m, c in v) / sum(c for _, c in v)
def cboot(lst, n=2000):
    v = np.array([(m, c) for m, c in lst if m is not None]); out = []
    for _ in range(n):
        s = v[rng.integers(0, len(v), len(v))]; out.append((s[:, 0] * s[:, 1]).sum() / s[:, 1].sum())
    return np.percentile(out, [2.5, 97.5])
names = sorted({k[1] for k in D}); res = {}
for sf in ("Паркет", "Плитка"):
    for n in names:
        for H in (5, 10, 20, 50):
            P, Hd = D[(sf, n, H)]
            res[(sf, n, H)] = (wmean(P), cboot(P), wmean(Hd), cboot(Hd))
    print("==", sf)
    for n in names:
        a = res[(sf, n, 20)]
        print("  %-32s pos %.2f [%.2f–%.2f] head %.1f [%.1f–%.1f]" % (n[:32], 100 * a[0], 100 * a[1][0], 100 * a[1][1], a[2], a[3][0], a[3][1]))
    ph = "Фізична (сіра скринька)"
    for other in ("Нейромережа (MLP)", "Гібридна (фізична + MLP)", "Градієнтний бустинг", "Лінійна ARX"):
        for H in (20,):
            a = [m for m, c in D[(sf, ph, H)][0]]; b = [m for m, c in D[(sf, other, H)][0]]
            ah = [m for m, c in D[(sf, ph, H)][1]]; bh = [m for m, c in D[(sf, other, H)][1]]
            d = np.array(a) - np.array(b); dh = np.array(ah) - np.array(bh)
            bs = [d[rng.integers(0, len(d), len(d))].mean() for _ in range(2000)]
            bsh = [dh[rng.integers(0, len(dh), len(dh))].mean() for _ in range(2000)]
            print("   phys - %-22s pos diff %.2f cm CI [%.2f, %.2f] wilcoxon p=%.4f wins %d/%d | head diff %.2f CI [%.2f, %.2f] p=%.4f" % (
                other[:22], 100 * d.mean(), 100 * np.percentile(bs, 2.5), 100 * np.percentile(bs, 97.5), wilcoxon(a, b).pvalue, (d > 0).sum(), len(d),
                dh.mean(), np.percentile(bsh, 2.5), np.percentile(bsh, 97.5), wilcoxon(ah, bh).pvalue))
pickle.dump(res, open("horizon_ci.pkl", "wb"))
