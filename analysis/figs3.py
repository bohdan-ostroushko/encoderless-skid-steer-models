import os
import matplotlib, math, pickle, json
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch, Rectangle, Arc, Circle
from matplotlib.ticker import FuncFormatter
import numpy as np
plt.rcParams.update({"font.family": "Liberation Serif", "font.size": 9, "mathtext.fontset": "stix"})
comma = FuncFormatter(lambda v, p: ("%g" % v).replace(".", ",").replace("-", "−"))

# ---------------- Fig 1 ----------------
fig = plt.figure(figsize=(6.9, 3.6))
axa = fig.add_axes([0.0, 0.08, 0.24, 0.84]); axb = fig.add_axes([0.25, 0.0, 0.75, 1.0])
for ax in (axa, axb): ax.axis("off")
axa.set_xlim(0, 26); axa.set_ylim(0, 40); axa.set_aspect("equal")
def arr(ax, p, q, ls="-", cs="arc3", lw=0.9, ms=8):
    ax.add_patch(FancyArrowPatch(p, q, arrowstyle="-|>", mutation_scale=ms, lw=lw, color="black", linestyle=ls, connectionstyle=cs, shrinkA=0, shrinkB=0))
ax = axa
ax.add_patch(Rectangle((4, 15), 11, 9, fc="#eeeeee", ec="black", lw=1.0))
for (x, y) in ((4.8, 24), (11.0, 24), (4.8, 13.4), (11.0, 13.4)):
    ax.add_patch(Rectangle((x, y), 3.2, 1.6, fc="0.35", ec="black", lw=0.5))
ax.add_patch(Circle((10.2, 19.5), 1.6, fc="white", ec="black", lw=0.8))
arr(ax, (9.5, 19.5), (22, 19.5)); ax.text(22.2, 18.3, "x", fontsize=9, style="italic")
arr(ax, (9.5, 19.5), (9.5, 32)); ax.text(10.1, 31.4, "y", fontsize=9, style="italic")
bb = math.radians(12); arr(ax, (10.2, 19.5), (10.2 + 11 * math.cos(bb), 19.5 + 11 * math.sin(bb)), ls="--")
ax.text(15.5, 23.8, "вісь LiDAR", fontsize=7)
ax.add_patch(Arc((10.2, 19.5), 14, 14, theta1=0, theta2=12, lw=0.7)); ax.text(17.6, 20.0, "β", fontsize=8)
ax.add_patch(Arc((9.5, 19.5), 5.5, 5.5, theta1=100, theta2=200, lw=0.7))
ax.add_patch(FancyArrowPatch((7.3, 21.3), (6.8, 19.0), arrowstyle="-|>", mutation_scale=6, lw=0.7, connectionstyle="arc3,rad=0.3"))
ax.text(0.0, 22.6, "θ, ω", fontsize=7.5)
ax.text(11.0, 27.0, "лівий борт, $u_L$", fontsize=7); ax.text(3.0, 10.6, "правий борт, $u_R$", fontsize=7)
ax.text(13, 3, "а) системи координат", ha="center", fontsize=8.5)

ax = axb; ax.set_xlim(0, 100); ax.set_ylim(0, 56)
def box(x, y, w, h, t, fs=8.0, lw=0.9, fill="white", ls="-"):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.25,rounding_size=0.8", fc=fill, ec="black", lw=lw, ls=ls))
    ax.text(x + w / 2, y + h / 2, t, ha="center", va="center", fontsize=fs)
ys = {1: 45, 2: 31, 3: 15}
for k, lab in ((1, "Метод 1\nрозімкнений\nконтур"), (2, "Метод 2\nгіроскоп"), (3, "Метод 3\nгіроскоп +\nLiDAR")):
    ax.text(0, ys[k] + 3, lab, fontsize=8, va="center", fontweight="bold")
# rover + sensors
box(84, 19, 15.5, 33, "Ровер\n(бортовий\nповорот,\nбез\nенкодерів)", fs=7.5, lw=1.3, fill="#eeeeee")
box(84, 8.5, 7.2, 6, "гіроскоп\n50 Гц", fs=6.8); box(92.3, 8.5, 7.2, 6, "LiDAR\n≈10 Гц", fs=6.8)
arr(ax, (87.6, 18.7), (87.6, 14.8)); arr(ax, (95.9, 18.7), (95.9, 14.8))
# method 1
box(14, ys[1], 15, 6, "задача: пряма,\nкут, точка")
box(34, ys[1], 26, 6, "обернена модель:\nсталі Δ і тривалість (Ж),\nтаблиця S (В)")
arr(ax, (29.4, ys[1] + 3), (33.6, ys[1] + 3)); arr(ax, (60.4, ys[1] + 3), (83.6, ys[1] + 3))
ax.text(66, ys[1] + 3.8, "$u_L, u_R$", fontsize=7.5)
# method 2
box(14, ys[2], 15, 6, "заданий курс\n(пряма), кут")
box(34, ys[2], 26, 6, "PI-регулятор курсу (Б)\nабо зупинка за кутом (В)")
arr(ax, (29.4, ys[2] + 3), (33.6, ys[2] + 3)); arr(ax, (60.4, ys[2] + 3), (83.6, ys[2] + 3))
ax.text(63, ys[2] + 3.8, "Δ, |Δ| ≤ 0,10", fontsize=7)
# method 3
box(14, ys[3], 15, 6, "лінія (Б),\nціль (Ж)")
box(33, ys[3], 17, 6, "pure pursuit\n(≈10 Гц)")
box(55, ys[3], 24, 6, "PI курсу (Б) або\nобернена модель + корекція\nза гіроскопом (Ж)", fs=7.4)
arr(ax, (29.4, ys[3] + 3), (32.6, ys[3] + 3)); arr(ax, (50.4, ys[3] + 3), (54.6, ys[3] + 3))
ax.text(48.5, ys[3] + 6.9, "θ* або ω*", fontsize=7)
arr(ax, (79.4, ys[3] + 3), (83.6, ys[3] + 3))
# LiDAR -> ICP -> pure pursuit
box(33, 2, 17, 6, "ICP-одометрія\n(x, y, θ)")
ax.plot([95.9, 95.9, 50.4], [8.1, 5.0, 5.0], color="black", lw=0.9); arr(ax, (52, 5.0), (50.4, 5.0))
arr(ax, (41.5, 8.4), (41.5, 14.6))
# gyro -> inner loops (dashed)
ax.plot([83.6, 81.5], [11.5, 11.5], color="black", lw=0.9, ls="--")
ax.plot([81.5, 72], [11.5, 11.5], color="black", lw=0.9, ls="--"); arr(ax, (72, 11.5), (72, 14.6), ls="--")
ax.plot([81.5, 81.5, 47], [11.5, 26.5, 26.5], color="black", lw=0.9, ls="--"); arr(ax, (47, 26.5), (47, 30.6), ls="--")
ax.text(49, 27.3, "курс / кутова швидкість за гіроскопом", fontsize=6.8)
ax.text(50, -2.5, "б) структура трьох методів керування", ha="center", fontsize=8.5)
fig.savefig("../figures/fig1.png", dpi=300, bbox_inches="tight"); plt.close(fig)

# ---------------- Fig 2 ----------------
data = json.load(open("stats/fig2data_v3.json"))
groups = [("open", "розімкнений контур", "white", ""), ("closed", "гіроскоп", "#bbbbbb", "///"),
          ("open_same", None, "white", ""), ("closed_same", None, "#bbbbbb", "///"), ("fused", "гіроскоп + LiDAR", "#555555", "xxx")]
fig, ax = plt.subplots(figsize=(6.6, 3.2)); w = 0.17
pos = [-0.42, -0.24, 0.06, 0.24, 0.42]
rng = np.random.default_rng(3)
for i, s in enumerate(("Паркет", "Плитка")):
    for j, (m, lab, col, hat) in enumerate(groups):
        v = data[s][m]["values"]; mn = np.mean(v); lo, hi = data[s][m]["ci"]; x = i * 1.25 + pos[j]
        ax.bar(x, mn, w * 0.92, color=col, edgecolor="black", hatch=hat, lw=0.8, label=lab if i == 0 else None, zorder=1)
        ax.errorbar(x, mn, yerr=[[mn - lo], [hi - mn]], fmt="none", ecolor="black", capsize=2.5, lw=0.9, zorder=3)
        ax.scatter(x + rng.uniform(-w * 0.3, w * 0.3, len(v)), np.maximum(v, 0.012), s=4, color="black", alpha=0.55, zorder=2, lw=0)
        ax.text(x, max(max(v), hi) * 1.3, ("%.2f" % mn).replace(".", ",") + "\nn=%d" % len(v), ha="center", va="bottom", fontsize=6.6)
    ax.text(i * 1.25 - 0.33, 0.0042, "усі прогони", ha="center", fontsize=7)
    ax.text(i * 1.25 + 0.24, 0.0042, "прогін з методом 3", ha="center", fontsize=7)
    ax.axvline(i * 1.25 - 0.075, color="0.7", lw=0.6, ls=":")
ax.set_yscale("log"); ax.set_ylim(0.01, 120); ax.yaxis.set_major_formatter(comma)
ax.set_xticks([0, 1.25]); ax.set_xticklabels(["Паркет", "Плитка"]); ax.tick_params(axis="x", pad=24, length=0)
ax.set_ylabel("бічне зміщення, см/м (лог. шкала)")
ax.legend(frameon=False, fontsize=8, loc="upper right", ncol=3, bbox_to_anchor=(1.0, 1.13))
for sp in ("top", "right"): ax.spines[sp].set_visible(False)
fig.savefig("../figures/fig2.png", dpi=300, bbox_inches="tight"); plt.close(fig)

# ---------------- Fig 3 ----------------
res = pickle.load(open("stats/horizon_ci.pkl", "rb")); V = pickle.load(open("stats/v3a.pkl", "rb"))
rng = np.random.default_rng(7)
def wm_ci(v):
    v = np.array(v); m = (v[:, 0] * v[:, 2]).sum() / v[:, 2].sum(); o = []
    for _ in range(2000):
        s = v[rng.integers(0, len(v), len(v))]; o.append((s[:, 0] * s[:, 2]).sum() / s[:, 2].sum())
    return m, np.percentile(o, [2.5, 97.5])
for s in ("Паркет", "Плитка"):
    for H in (5, 10, 20, 50):
        res[(s, "kin", H)] = wm_ci(V[(s, "kin", H)])[:1] + (wm_ci(V[(s, "kin", H)])[1],)
NAMES = [("Без моделі (стан не змінюється)", "без моделі (сталі v, ω)", ("k", ":", "x")), ("kin", "кінематична", ("0.55", (0, (1, 1)), "P")),
         ("Фізична (сіра скринька)", "фізична", ("k", "-", "s")), ("Лінійна ARX", "ARX", ("0.5", "--", "^")),
         ("Нейромережа (MLP)", "MLP", ("k", (0, (6, 1.5)), "o")), ("Гібридна (фізична + MLP)", "гібридна", ("0.4", "-", "D")),
         ("Градієнтний бустинг", "бустинг", ("0.3", "-.", "v"))]
fig, axs = plt.subplots(1, 2, figsize=(6.7, 3.3), sharey=True)
for ax, s in zip(axs, ("Паркет", "Плитка")):
    for k, (full, short, (c, ls, mk)) in enumerate(NAMES):
        xs = np.arange(4) + (k - 3) * 0.045
        m = [100 * res[(s, full, H)][0] for H in (5, 10, 20, 50)]
        lo = [100 * res[(s, full, H)][1][0] for H in (5, 10, 20, 50)]; hi = [100 * res[(s, full, H)][1][1] for H in (5, 10, 20, 50)]
        ax.errorbar(xs, m, yerr=[np.array(m) - lo, np.array(hi) - m], color=c, ls=ls, marker=mk, ms=4.2, lw=1.0, elinewidth=0.6, capsize=1.5,
                    label=short, mfc="white" if short in ("фізична", "гібридна") else c)
    ax.set_yscale("log"); ax.set_xticks(range(4)); ax.set_xticklabels(["0,5", "1", "2", "5"]); ax.yaxis.set_major_formatter(comma)
    ax.set_title(s, fontsize=9.5); ax.set_xlabel("горизонт прогнозу, с")
    for sp in ("top", "right"): ax.spines[sp].set_visible(False)
axs[0].set_ylabel("середня похибка позиції, см")
h, l = axs[0].get_legend_handles_labels()
fig.tight_layout(rect=(0, 0.12, 1, 1)); fig.legend(h, l, loc="lower center", ncol=4, frameon=False, fontsize=8.5)
fig.savefig("../figures/fig3.png", dpi=300, bbox_inches="tight"); plt.close(fig)
print("ok")
