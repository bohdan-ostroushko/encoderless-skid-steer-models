import os
import pickle, math
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
plt.rcParams.update({"font.family": "Liberation Serif", "font.size": 9.5})
D = pickle.load(open("traj.pkl", "rb"))
def rot(tr, phi):
    c, s = math.cos(math.radians(phi)), math.sin(math.radians(phi))
    return [(x * c + y * s, -x * s + y * c) for x, y, *_ in tr]
sty = {"open": dict(color="0.55", ls="--", lw=1.3, label="розімкнений контур"), "closed": dict(color="black", ls=":", lw=1.5, label="гіроскоп"),
       "fused": dict(color="black", ls="-", lw=1.5, label="гіроскоп + LiDAR")}
fig, axs = plt.subplots(1, 3, figsize=(6.9, 2.6), gridspec_kw=dict(width_ratios=[1.6, 0.85, 1]))
ax = axs[0]
for m in ("open", "closed", "fused"):
    p = rot(D[("line", m)], 2.27); ax.plot([x for x, y in p], [y for x, y in p], **sty[m])
    ex, ey = p[-1]; ax.plot([ex], [ey], marker="o", ms=3.5, mfc="white", mec="black", mew=0.8)
    ax.annotate(("%.1f см" % (100 * abs(ey - p[0][1]))).replace(".", ","), (ex, ey), xytext=(ex + 0.04, ey + {"open": -0.012, "closed": -0.035, "fused": 0.02}[m]), fontsize=7.5)
    print("line", m, ex, ey - p[0][1])
ax.axhline(0, color="0.8", lw=0.6, zorder=0)
ax.set_aspect("equal"); ax.set_ylim(-0.3, 0.1); ax.plot([0], [0], "ko", ms=4)
ax.set_xlabel("x, м"); ax.set_ylabel("y, м"); ax.set_title("а) пряма 1,5 м (плитка)", fontsize=9.5)

ax = axs[1]
for m in ("open", "closed", "fused"):
    p = rot(D[("square", m)], 0.98); ax.plot([x for x, y in p], [y for x, y in p], **sty[m])
    ex, ey = p[-1]; ax.plot([ex], [ey], marker="o", ms=3.5, mfc="white", mec="black", mew=0.8)
    print("square", m, math.hypot(ex - p[0][0], ey - p[0][1]))
ax.plot([0], [0], "ko", ms=4); ax.set_aspect("equal"); ax.set_xlabel("x, м"); ax.set_ylabel("y, м")
ax.set_title("б) квадрат (паркет)", fontsize=9.5)
ax = axs[2]
GE = {}
for m, key in (("open", "o"), ("fused", "f")):
    p = rot(D[("goto", key)], 2.27); ax.plot([x for x, y in p], [y for x, y in p], **sty[m])
    ex, ey = p[-1]; ax.plot([ex], [ey], marker="o", ms=3.5, mfc="white", mec="black", mew=0.8)
    GE[m] = (ex, ey)
gs, ge = D[("goto_meta", "f")]
x0, y0, th0 = gs["start"]; tx, ty = gs["target"]
c, s = math.cos(math.radians(-th0)), math.sin(math.radians(-th0))
lx, ly = c * (tx - x0) - s * (ty - y0), s * (tx - x0) + c * (ty - y0)
lx, ly = rot([(lx, ly)], 0.0)[0]
for m, (ex, ey) in GE.items():
    print("goto", m, math.hypot(ex - lx, ey - ly))
    ax.annotate(("%.1f см" % (100 * math.hypot(ex - lx, ey - ly))).replace(".", ","), (ex, ey), xytext=(ex + 0.03, ey - 0.08 if m == "open" else ey + 0.06), fontsize=7.5)
ax.plot([lx], [ly], marker="x", color="black", ms=8, mew=1.5); ax.annotate("ціль", (lx, ly), xytext=(lx - 0.28, ly + 0.02), fontsize=8.5)
ax.plot([0], [0], "ko", ms=4); ax.set_aspect("equal"); ax.set_xlabel("x, м"); ax.set_ylabel("y, м")
ax.set_xlim(-0.08, 0.95); ax.set_ylim(-0.12, 0.55)
ax.set_title("в) точка A→B (плитка)", fontsize=9.5)
for a in axs:
    for sp in ("top", "right"): a.spines[sp].set_visible(False)
    a.tick_params(labelsize=8.5)
    a.xaxis.set_major_formatter(matplotlib.ticker.FuncFormatter(lambda v, p: ("%g" % v).replace(".", ",")))
    a.yaxis.set_major_formatter(matplotlib.ticker.FuncFormatter(lambda v, p: ("%g" % v).replace(".", ",")))
fig.tight_layout(rect=(0, 0.08, 1, 1))
h, l = axs[0].get_legend_handles_labels()
fig.legend(h, l, loc="lower center", ncol=3, frameon=False, fontsize=8.5)
fig.savefig(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "figures", "fig4.png"), dpi=300, bbox_inches="tight")
