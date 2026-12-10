#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
WAVE ROVER — робота над статтею (v2.9).

  coverage()    готовність даних: скільки прогонів кожного тесту є на кожному покритті і що робити далі
  truth_eval()  перевірка вимірювань рулеткою (тест «З. Перевірка за мітками»)
  build()       зведення для статті: таблиці (середнє, 95 % довірчий інтервал, p, розмір ефекту), рисунки SVG
                чорно-білі, CSV до кожної таблиці; один HTML-файл, який відкривається в браузері і копіюється у Word
  export_open() відкриті дані: CSV усіх прогонів з описом полів (для Zenodo / GitHub)

Лише стандартна бібліотека.

  python3 rover_paper.py                  зведення з папки results/
  python3 rover_paper.py --open-data      експорт відкритих даних
"""
import argparse
import html
import json
import re
import math
import os
import shutil
import sys
import time
import zipfile
from pathlib import Path

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rover_analysis as ra  # noqa: E402

HERE = Path(__file__).resolve().parent
from rover_core import VERSION  # noqa: E402  (one version for the whole program)

# order = recommended order of work on a new surface
TESTS = [("ident", "Ідентифікація (повна/швидка)", 1), ("arcs", "А. Дуги", 1), ("heading", "Б. Утримання курсу", 3),
         ("turns", "В. Поворот на кут", 3), ("route", "Г. Маршрут «квадрат»", 3), ("dataset", "Е. Датасет", 3),
         ("learn", "Навчання моделей", 1), ("goto", "Ж. Точка A→B", 2), ("marks", "З. Перевірка за мітками", 2)]
TITLE = {k: t for k, t, _ in TESTS}
METHOD = {"open": "без корекції", "closed": "гіроскоп", "fused": "гіроскоп + LiDAR", "time": "за часом", "gz": "за гіроскопом"}
EST = {"static": "LiDAR у зупинці (вимірювання в тестах)", "odom": "LiDAR-одометрія в русі", "dr": "гіроскоп + модель (без LiDAR)"}
MARK_PAIRS = [(0, 1), (1, 2), (2, 3), (0, 2), (0, 3), (1, 3), (0, 4)]


def skey(x):
    return " ".join(str(x or "").split()).strip().lower()


def _json(p):
    try:
        return json.loads(Path(p).read_text(encoding="utf-8"))
    except Exception:
        return None


def num(x, nd=1):
    """Number with a decimal comma (Ukrainian typography)."""
    if x is None:
        return "—"
    if isinstance(x, int):
        return str(x)
    if abs(x) < 0.5 * 10 ** -nd:
        x = 0.0
    return ("%.*f" % (nd, x)).replace(".", ",").replace("-", "−")


# ============================================================================
#  Runs
# ============================================================================
def scan(results_dir):
    """Every finished result folder: dict(name (zip), dir, mode, surface, started, short, aborted, demo)."""
    R = Path(results_dir)
    out = []
    for d in sorted(R.iterdir()) if R.exists() else []:
        if not d.is_dir() or not (R / (d.name + ".zip")).exists():
            continue
        meta = _json(d / "run_meta.json") or {}
        o = meta.get("options") or {}
        mode = o.get("mode")
        if not mode:
            continue
        if mode in ("full", "quick"):
            mode_k = "ident"
        else:
            mode_k = mode
        out.append({"name": d.name + ".zip", "dir": d, "mode": mode_k, "raw_mode": mode,
                    "surface": (o.get("surface") or "").strip() or "?", "started": meta.get("started") or d.name[-15:],
                    "short": bool(o.get("short")), "aborted": meta.get("aborted"), "demo": bool(o.get("demo") or meta.get("demo")),
                    "battery_v": o.get("battery_v_start"), "fast": bool(o.get("fast")), "version": meta.get("version"),
                    "mixed": learn_mixed(R, d.name) if mode in ("learn", "research") else None})
    return out


_MIX = {}


def learn_mixed(results_dir, learn_name):
    """v2.10.3: a learning whose training/test runs now belong to another surface (runs recorded under a wrong surface
    name and moved later) -> text of the problem, else None. Checked against the runs' current run_meta."""
    learn_name = Path(str(learn_name)).stem
    key = (str(results_dir), learn_name)
    if key in _MIX:
        return _MIX[key]
    out = None
    lm = _json(Path(results_dir) / learn_name / "run_meta.json") or {}
    sf = skey((lm.get("options") or {}).get("surface"))
    if lm.get("stale"):
        out = str(lm["stale"])
    elif sf and "," not in sf:
        bad = set()
        for x in (lm.get("train") or []) + (lm.get("test") or []):
            n = str(x[0]) if isinstance(x, (list, tuple)) and x else None
            if not n:
                continue
            o = (_json(Path(results_dir) / n / "run_meta.json") or {}).get("options") or {}
            if o.get("surface") and skey(o["surface"]) != sf:
                bad.add("%s (%s)" % (n, o["surface"]))
        if bad:
            out = "навчено разом із прогонами іншого покриття: " + ", ".join(sorted(bad))
    _MIX[key] = out
    return out


def fused_stall(r):
    """Longest pause of the «gyro + LiDAR» control loop in a run (s). v2.10–2.10.1 waited for the odometry lock
    (up to 1.3 s on the Pi); from v2.10.2 the loop does not wait (≤ 0.2 s)."""
    if r.get("_fstall") is not None:
        return r["_fstall"]
    meth, last, gap = {}, {}, 0.0
    try:
        for line in open(Path(r["dir"]) / "events.jsonl", encoding="utf-8"):
            if '"seg_start"' in line:
                e = json.loads(line)
                meth[e.get("name")] = e.get("method") or e.get("mode")
            elif '"ctl"' in line:
                e = json.loads(line)
                n = e.get("name")
                if meth.get(n) == "fused":
                    if n in last:
                        gap = max(gap, e["t"] - last[n])
                    last[n] = e["t"]
    except (OSError, ValueError, KeyError):
        pass
    r["_fstall"] = gap
    return gap


FUSED_STALL_S = 0.4


def _goto_late_stop(r, xs):
    """Summaries made before v2.10.2 do not know the control-loop stall: mark fused trials whose last motor command
    was held > 0.4 s before the stop (read from events.jsonl of the run)."""
    if not xs or all("hold_s" in x for x in xs if x.get("method") == "fused"):
        return
    try:
        import rover_analysis as ra
        ev = [json.loads(l) for l in open(Path(r["dir"]) / "events.jsonl", encoding="utf-8") if '"ctl"' in l or '"seg_stop"' in l]
    except (OSError, ValueError, ImportError):
        return
    hold = ra.goto_stalls(ev)
    for x in xs:
        h = hold.get(x.get("trial"))
        if x.get("method") == "fused" and "hold_s" not in x and h is not None:
            x["hold_s"] = round(h, 2)
            if h > ra.GOTO_STALL_S and not x.get("invalid"):
                x["invalid"] = "цикл керування завис на %.1f с перед зупинкою (мотори тримали останню команду)" % h


def usable(r, exclude):
    if r["name"] in exclude or r["short"]:
        return False
    if r.get("mixed"):              # v2.10.3: learned on runs of two surfaces (wrong surface name, corrected later)
        return False
    if r["aborted"] and r.get("mode") != "goto":      # v2.10.1: finished trials of an interrupted A→B test still count
        return False
    q = _json(r["dir"] / "quality.json")
    return not (q and q.get("reject") and not q.get("partial_ok"))


# ---- quality of a finished test (v2.10): reject = not usable for the article; retry = worth doing again ----------
def quality(run_dir):
    """-> {"ok", "reject", "reasons": [...]} from summary.json / events of one finished test."""
    d = Path(run_dir)
    meta = _json(d / "run_meta.json") or {}
    o = meta.get("options") or {}
    mode = o.get("mode")
    S = _json(d / "summary.json")
    R, reject, partial = [], False, False
    if meta.get("aborted") and mode != "goto":
        return {"ok": False, "reject": True, "reasons": ["тест перервано: %s" % str(meta["aborted"])[:120]]}
    if S is None:
        return {"ok": False, "reject": True, "reasons": ["аналіз не вдався (немає summary.json)"]}
    if meta.get("aborted"):
        R.append("тест перервано (%s) — враховано лише завершені спроби" % str(meta["aborted"])[:80])
    T = S.get("tests") or {}
    if mode in ("full", "quick"):
        if not _ident_rate(S, 0.30):
            R.append("не визначено швидкість повороту на місці")
            reject = True
        if not (S.get("lines") or {}).get("gain_mps_per_u"):
            R.append("не визначено швидкість прямого руху")
            reject = True
    elif mode == "arcs":
        if not T.get("k_delta_recommended"):
            R.append("не визначено k_Δ")
            reject = True
    elif mode == "heading":
        hr = [x for x in T.get("heading_runs", []) if (x.get("q") or 0) >= 0.5 and x.get("lateral_cm_per_m") is not None]
        for m_, t_ in (("open", "без корекції"), ("closed", "гіроскоп"), ("fused", "гіроскоп + LiDAR")):
            n = sum(1 for x in hr if x["mode"] == m_)
            if n < 4:
                R.append("«%s»: лише %d вдалих заїздів (потрібно ≥ 4)" % (t_, n))
                reject = reject or m_ != "fused"
        if not (T.get("axis_calib") or {}).get("fwd_deg") is not None:
            R.append("вісь лідара не відкалібрована — порівняння зі злиттям не ввійде у зведення")
    elif mode == "turns":
        tr = [x for x in T.get("turn_runs", []) if x.get("error_deg") is not None]
        for m_, t_ in (("gz", "за гіроскопом"), ("time", "за часом")):
            n = sum(1 for x in tr if x["mode"] == m_)
            if n < 6:
                R.append("«%s»: лише %d поворотів (потрібно ≥ 6)" % (t_, n))
                reject = True
    elif mode == "route":
        rr = [x for x in T.get("route_runs", []) if x.get("valid") and x.get("end_error_m") is not None]
        for m_, t_ in (("open", "без корекції"), ("closed", "гіроскоп"), ("fused", "гіроскоп + LiDAR")):
            n = sum(1 for x in rr if x["mode"] == m_)
            if n < (1 if m_ == "open" else 2):
                R.append("«%s»: лише %d повних проходів" % (t_, n))
                reject = reject or n == 0
    elif mode == "goto":
        gr = [x for x in T.get("goto_runs", []) if x.get("err_cm") is not None and not x.get("early") and not x.get("invalid")]
        for x in T.get("goto_runs", []):
            if x.get("invalid"):
                R.append("%s: %s" % (x["trial"], x["invalid"]))
        for m_, t_ in (("open", "без корекції"), ("fused", "з корекцією")):
            n = sum(1 for x in gr if x["method"] == m_)
            if n < 4:
                R.append("«%s»: лише %d вдалих спроб" % (t_, n))
                reject = True
        partial = bool(gr)   # v2.10.1: every trial is checked on its own -> the valid ones still go to the article
    elif mode == "dataset":
        n = 0
        try:
            for line in open(d / "events.jsonl", encoding="utf-8"):
                if '"episode_end"' in line:
                    n += 1
        except OSError:
            pass
        if n < 10:
            R.append("лише %d епізодів (потрібно ≥ 10)" % n)
            reject = n < 6
    out = {"ok": not R, "reject": reject, "reasons": R}
    if mode == "goto" and reject and partial:
        out["partial_ok"] = True
    return out


def write_quality(run_dir):
    q = quality(run_dir)
    try:
        (Path(run_dir) / "quality.json").write_text(json.dumps(q, ensure_ascii=False, indent=1), encoding="utf-8")
    except OSError:
        pass
    return q


def coverage(results_dir, exclude=(), current=None, surfaces_conf=None):
    """Matrix test × surface (number of usable runs), runs waiting for tape measurements, next step."""
    runs = scan(results_dir)
    names = {}
    for r in runs:
        if r["mode"] in TITLE and r["surface"] != "?":
            names.setdefault(skey(r["surface"]), r["surface"])
    for k, v in (surfaces_conf or {}).items():
        names.setdefault(k, v.get("name") or k)
    if current:
        names.setdefault(skey(current), current)
    cells = {m: {} for m, _, _ in TESTS}
    excluded = 0
    for r in runs:
        if r["mode"] not in cells:
            continue
        if not usable(r, exclude):
            excluded += 1 if r["name"] in exclude else 0
            continue
        c = cells[r["mode"]].setdefault(skey(r["surface"]), {"n": 0, "demo": 0, "fast": 0})
        c["n"] += 1
        c["demo"] += 1 if r["demo"] else 0
        c["fast"] += 1 if r.get("fast") else 0
    need_of = {m: n for m, _, n in TESTS}
    for m, row in cells.items():          # v2.10: a run of the «30 min» series is sized to be enough on its own
        for c in row.values():
            c["ok"] = c["n"] >= need_of[m] or c["fast"] > 0
    pending = []
    for r in runs:
        if r["mode"] == "marks" and usable(r, exclude):
            tr = _json(r["dir"] / "truth.json")
            pending.append({"name": r["name"], "surface": r["surface"], "started": r["started"], "has_truth": bool(tr),
                            "summary": truth_eval_dir(r["dir"]).get("short") if tr else None})
    nxt = None
    if current:
        ck = skey(current)
        for m, t, need in TESTS:
            n = (cells[m].get(ck) or {}).get("n", 0)
            if n < need and not (cells[m].get(ck) or {}).get("ok"):
                nxt = "На покритті «%s» далі: %s (є %d з %d)." % (current, t, n, need)
                break
        if not nxt:
            nxt = "На покритті «%s» даних достатньо. Сформуйте зведення або перейдіть на інше покриття." % current
        if any(p for p in pending if not p["has_truth"]):
            nxt += " Не забудьте ввести виміри рулеткою для тесту «З»."
    return {"surfaces": [{"key": k, "name": v} for k, v in sorted(names.items(), key=lambda kv: (kv[0] != skey(current), kv[1]))],
            "tests": [{"mode": m, "title": t, "need": need} for m, t, need in TESTS], "cells": cells,
            "marks": sorted(pending, key=lambda p: p["started"], reverse=True), "next": nxt, "excluded": excluded}


# ============================================================================
#  Tape measurements (test «З»)
# ============================================================================
def _front(p, off):
    th = math.radians(p[2])
    return (p[0] + off * math.cos(th), p[1] + off * math.sin(th))


def truth_eval(marks, truth, fwd_deg=0.0):
    """marks: summary tests.marks; truth: {"offset_mm", "distances": {"0-1": cm, ...}}.
    Front-bumper points of every estimate -> distances between marks -> error vs the tape (cm)."""
    off = float(truth.get("offset_mm") or 0.0) / 1000.0
    by = {m["idx"]: m for m in marks or [] if not m.get("skipped")}
    pairs = []
    for key, d_cm in (truth.get("distances") or {}).items():
        try:
            i, j = [int(x) for x in key.split("-")]
            d_cm = float(d_cm)
        except (ValueError, TypeError):
            continue
        if i not in by or j not in by or d_cm <= 0:
            continue
        row = {"pair": key, "tape_cm": d_cm}
        for est in EST:
            a, b = by[i].get(est), by[j].get(est)
            if a and b:
                a = (a[0], a[1], a[2] + fwd_deg)              # the bumper is on the rover axis, not the LiDAR axis
                b = (b[0], b[1], b[2] + fwd_deg)
                fa, fb = _front(a, off), _front(b, off)
                e = 100 * math.hypot(fb[0] - fa[0], fb[1] - fa[1])
                row[est + "_cm"] = round(e, 1)
                row[est + "_err_cm"] = round(e - d_cm, 1)
        pairs.append(row)
    stats = {}
    for est in EST:
        v = [p[est + "_err_cm"] for p in pairs if p.get(est + "_err_cm") is not None]
        if v:
            stats[est] = {"n": len(v), "mean_abs_cm": round(sum(abs(x) for x in v) / len(v), 2),
                          "rms_cm": round(math.sqrt(sum(x * x for x in v) / len(v)), 2),
                          "max_abs_cm": round(max(abs(x) for x in v), 2), "bias_cm": round(sum(v) / len(v), 2)}
    short = None
    if "static" in stats:
        short = "LiDAR: %s см (макс. %s); без LiDAR: %s см" % (
            num(stats["static"]["mean_abs_cm"]), num(stats["static"]["max_abs_cm"]),
            num((stats.get("dr") or {}).get("mean_abs_cm")))
    return {"pairs": pairs, "stats": stats, "short": short}


def truth_eval_dir(d):
    S = _json(Path(d) / "summary.json") or {}
    tr = _json(Path(d) / "truth.json")
    if not tr:
        return {}
    T = S.get("tests") or {}
    return truth_eval(T.get("marks"), tr, float(T.get("marks_fwd_deg") or 0.0))


def save_truth(results_dir, name, body):
    """Store the tape measurements of a «З» run next to its result (truth.json) and return the evaluation."""
    d = Path(results_dir) / Path(name).stem
    meta = _json(d / "run_meta.json") or {}
    if (meta.get("options") or {}).get("mode") != "marks":
        raise ValueError("це не результат тесту «З. Перевірка за мітками»")
    dist = {}
    for i, j in MARK_PAIRS:
        k = "%d-%d" % (i, j)
        v = (body.get("distances") or {}).get(k)
        try:
            v = float(str(v).replace(",", "."))
        except (TypeError, ValueError):
            continue
        if 1.0 <= v <= 1000.0:
            dist[k] = round(v, 1)
    try:
        off = float(str(body.get("offset_mm")).replace(",", "."))
    except (TypeError, ValueError):
        raise ValueError("вкажіть відстань від центру лідара до краю бампера, мм")
    if not 0 <= off <= 400:
        raise ValueError("відстань до бампера має бути 0–400 мм")
    if len(dist) < 3:
        raise ValueError("введіть щонайменше 3 відстані")
    tr = {"offset_mm": off, "distances": dist, "entered": time.strftime("%Y-%m-%d %H:%M")}
    (d / "truth.json").write_text(json.dumps(tr, ensure_ascii=False, indent=1), encoding="utf-8")
    return truth_eval_dir(d)


# ============================================================================
#  Statistics
# ============================================================================
def describe(v):
    v = [abs(x) for x in v if x is not None]
    if not v:
        return None
    m = sum(v) / len(v)
    sd = math.sqrt(sum((x - m) ** 2 for x in v) / (len(v) - 1)) if len(v) > 1 else None
    ci = ra.ci95(v)
    s = sorted(v)
    med = s[len(s) // 2] if len(s) % 2 else 0.5 * (s[len(s) // 2 - 1] + s[len(s) // 2])
    return {"n": len(v), "mean": m, "sd": sd, "ci": ci, "median": med, "max": max(v), "values": v}


def cmp(a, b):
    c = ra.compare(a, b)
    return c


# ============================================================================
#  Charts (black & white, Times New Roman)
# ============================================================================
MARKS = ["circle", "square", "triangle", "diamond", "cross"]


def _marker(kind, x, y, filled=True, r=4.2):
    f = "black" if filled else "white"
    if kind == "square":
        return '<rect x="%.1f" y="%.1f" width="%.1f" height="%.1f" fill="%s" stroke="black"/>' % (x - r, y - r, 2 * r, 2 * r, f)
    if kind == "triangle":
        return '<polygon points="%.1f,%.1f %.1f,%.1f %.1f,%.1f" fill="%s" stroke="black"/>' % (x, y - r * 1.2, x - r, y + r * 0.8, x + r, y + r * 0.8, f)
    if kind == "diamond":
        return '<polygon points="%.1f,%.1f %.1f,%.1f %.1f,%.1f %.1f,%.1f" fill="%s" stroke="black"/>' % (
            x, y - r * 1.2, x + r, y, x, y + r * 1.2, x - r, y, f)
    if kind == "cross":
        return '<path d="M%.1f %.1fL%.1f %.1fM%.1f %.1fL%.1f %.1f" stroke="black" stroke-width="1.6"/>' % (
            x - r, y - r, x + r, y + r, x - r, y + r, x + r, y - r)
    return '<circle cx="%.1f" cy="%.1f" r="%.1f" fill="%s" stroke="black"/>' % (x, y, r, f)


def _nice(raw):
    raw = raw or 1.0
    mag = 10 ** math.floor(math.log10(raw))
    return next(m * mag for m in (1, 2, 2.5, 5, 10) if m * mag >= raw)


def svg_dots(groups, series, data, ylab, title=""):
    """Dot plot: every measurement (small hollow points), mean (marker) and 95 % CI (whisker), per group × series.
    data[(group, series)] = describe(...)."""
    W, H, ml, mb, mt, mr = 680, 400, 70, 96, 36, 20
    vals = [x for d in data.values() if d for x in d["values"] + ([d["ci"][1]] if d.get("ci") else [])]
    if not vals:
        return None
    series = [sn for sn in series if any(data.get((g, sn)) for g in groups)]
    ymax = _nice(max(vals) * 1.08)
    gw = (W - ml - mr) / max(1, len(groups))
    sw = gw * 0.8 / max(1, len(series))
    Y = lambda y: H - mb - (H - mb - mt) * y / ymax
    o = ['<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" viewBox="0 0 %d %d" font-family="Times New Roman" font-size="14">' % (W, H, W, H),
         '<rect width="100%" height="100%" fill="white"/>']
    if title:
        o.append('<text x="%d" y="22" font-size="15" font-weight="bold">%s</text>' % (ml, html.escape(title)))
    for i in range(6):
        v = ymax * i / 5
        o.append('<line x1="%d" x2="%d" y1="%.1f" y2="%.1f" stroke="#cccccc" stroke-width="0.8"/>' % (ml, W - mr, Y(v), Y(v)))
        o.append('<text x="%d" y="%.1f" text-anchor="end">%s</text>' % (ml - 6, Y(v) + 5, ("%.3g" % v).replace(".", ",")))
    o.append('<line x1="%d" x2="%d" y1="%d" y2="%d" stroke="black"/>' % (ml, W - mr, H - mb, H - mb))
    o.append('<line x1="%d" x2="%d" y1="%d" y2="%d" stroke="black"/>' % (ml, ml, mt, H - mb))
    o.append('<text x="18" y="%d" transform="rotate(-90 18 %d)" text-anchor="middle">%s</text>' % ((H - mb + mt) // 2, (H - mb + mt) // 2, html.escape(ylab)))
    for gi, g in enumerate(groups):
        gx = ml + gi * gw + gw * 0.1
        o.append('<text x="%.1f" y="%d" text-anchor="middle">%s</text>' % (ml + gi * gw + gw / 2, H - mb + 20, html.escape(str(g))))
        for si, sname in enumerate(series):
            d = data.get((g, sname))
            if not d:
                continue
            cx = gx + si * sw + sw / 2
            for k, v in enumerate(d["values"]):
                jx = cx - sw * 0.25 + (sw * 0.5) * ((k * 0.618) % 1.0)
                o.append('<circle cx="%.1f" cy="%.1f" r="2.2" fill="none" stroke="#777777" stroke-width="0.8"/>' % (jx, Y(v)))
            if d.get("ci"):
                lo, hi = d["ci"]
                o.append('<path d="M%.1f %.1fL%.1f %.1fM%.1f %.1fL%.1f %.1fM%.1f %.1fL%.1f %.1f" stroke="black" stroke-width="1.4"/>' % (
                    cx, Y(lo), cx, Y(hi), cx - 6, Y(lo), cx + 6, Y(lo), cx - 6, Y(hi), cx + 6, Y(hi)))
            o.append(_marker(MARKS[si % len(MARKS)], cx, Y(d["mean"]), filled=si % 2 == 0, r=5))
    lx = ml
    for si, sname in enumerate(series):
        o.append(_marker(MARKS[si % len(MARKS)], lx + 6, H - 36, filled=si % 2 == 0, r=5))
        o.append('<text x="%d" y="%d">%s</text>' % (lx + 16, H - 31, html.escape(sname)))
        lx += 26 + int(7.2 * len(sname))
    o.append('<text x="%d" y="%d" font-size="12" fill="#444444">маркер — середнє, відрізок — 95 %% довірчий інтервал, кружечки — окремі вимірювання</text>' % (ml, H - 10))
    o.append("</svg>")
    return "\n".join(o)


def svg_lines(series, xlab, ylab, title=""):
    import rover_learn as rl
    tmp = Path(os.environ.get("TMPDIR", "/tmp")) / ("_paper_%d.svg" % os.getpid())
    rl.svg_lines(tmp, series, xlab, ylab, title)
    if not tmp.exists():
        return None
    s = tmp.read_text(encoding="utf-8")
    tmp.unlink()
    return s


# ============================================================================
#  Build
# ============================================================================
class Doc:
    def __init__(self, out):
        self.out = Path(out)
        (self.out / "tables").mkdir(parents=True, exist_ok=True)
        (self.out / "figures").mkdir(parents=True, exist_ok=True)
        self.parts = []
        self.nt = 0
        self.nf = 0

    def h(self, text, level=2):
        self.empty_check()
        self.parts.append("<h%d>%s</h%d>" % (level, html.escape(text), level))
        self.sec_start = len(self.parts)

    def empty_check(self):
        if getattr(self, "sec_start", None) is not None and len(self.parts) == self.sec_start:
            self.parts.append('<p class="mut">Немає даних: потрібні прогони цього тесту (не скорочені, не виключені).</p>')

    def p(self, text, cls=""):
        self.parts.append('<p%s>%s</p>' % (' class="%s"' % cls if cls else "", text))

    def table(self, slug, caption, heads, rows, note=None):
        if not rows:
            return
        self.nt += 1
        cap = "Таблиця %d — %s" % (self.nt, caption)
        t = ['<p class="cap">%s</p><table><thead><tr>%s</tr></thead><tbody>' % (
            html.escape(cap), "".join("<th>%s</th>" % html.escape(h_) for h_ in heads))]
        for r in rows:
            t.append("<tr>%s</tr>" % "".join("<td>%s</td>" % html.escape(str(c)) for c in r))
        t.append("</tbody></table>")
        if note:
            t.append('<p class="note">%s</p>' % note)
        self.parts.append("".join(t))
        fn = self.out / "tables" / ("%02d_%s.csv" % (self.nt, slug))
        with open(fn, "w", encoding="utf-8-sig") as f:
            f.write(";".join(heads) + "\n")
            for r in rows:
                f.write(";".join(str(c).replace(";", ",") for c in r) + "\n")

    def figure(self, slug, caption, svg, data_rows=None, data_heads=None):
        if not svg:
            return
        self.nf += 1
        fn = "%02d_%s.svg" % (self.nf, slug)
        (self.out / "figures" / fn).write_text(svg, encoding="utf-8")
        if data_rows:
            with open(self.out / "figures" / fn.replace(".svg", ".csv"), "w", encoding="utf-8-sig") as f:
                f.write(";".join(data_heads) + "\n")
                for r in data_rows:
                    f.write(";".join(str(c) for c in r) + "\n")
        self.parts.append('<div class="fig">%s<p class="cap">Рисунок %d — %s</p></div>' % (svg, self.nf, html.escape(caption)))

    def html(self, title, sub):
        css = """body{font-family:'Times New Roman',serif;font-size:14pt;max-width:1000px;margin:24px auto;padding:0 16px;color:#000}
h1{font-size:18pt}h2{font-size:16pt;margin-top:28px;border-bottom:1px solid #999}h3{font-size:14pt}
table{border-collapse:collapse;margin:6px 0 4px;font-size:12pt}th,td{border:1px solid #000;padding:3px 7px;text-align:center}
th{font-weight:bold;background:#f2f2f2}td:first-child{text-align:left}.cap{font-weight:normal;margin:14px 0 4px}
.fig{margin:16px 0}.fig svg{max-width:100%;height:auto}.note{font-size:11pt;color:#333}.mut{color:#555;font-size:12pt}
@media print{h2{page-break-after:avoid}.fig,table{page-break-inside:avoid}}"""
        return ('<!DOCTYPE html><html lang="uk"><head><meta charset="utf-8"><title>%s</title><style>%s</style></head><body>'
                '<h1>%s</h1><p class="mut">%s</p>%s</body></html>') % (html.escape(title), css, html.escape(title), sub, "\n".join(self.parts))


def _ci_txt(d, nd=1):
    if not d or not d.get("ci"):
        return "—"
    return "%s…%s" % (num(d["ci"][0], nd), num(d["ci"][1], nd))


def _p_txt(p):
    if p is None:
        return "—"
    return "< 0,001" if p < 0.001 else num(p, 3)


def _effect(dl):
    if dl is None:
        return "—"
    a = abs(dl)
    word = "великий" if a >= 0.474 else "середній" if a >= 0.33 else "малий" if a >= 0.147 else "незначний"
    return "%s (%s)" % (num(dl, 2), word)


def _spin_at(tbl, u):
    if not tbl:
        return None
    tb = sorted((float(a), float(b)) for a, b in tbl)
    if u <= tb[0][0]:
        return tb[0][1]
    for (u1, w1), (u2, w2) in zip(tb, tb[1:]):
        if u <= u2:
            return w1 + (w2 - w1) * (u - u1) / (u2 - u1)
    return tb[-1][1]


def build(results_dir, out_root=None, exclude=(), surfaces_conf=None, log=print):
    R = Path(results_dir)
    out_root = Path(out_root or R)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    out = out_root / ("paper_%s" % stamp)
    D = Doc(out)
    runs = [r for r in scan(R) if usable(r, exclude)]
    sname = {}
    for r in runs:
        if r["surface"] != "?":
            sname.setdefault(skey(r["surface"]), r["surface"])
    for k, v in (surfaces_conf or {}).items():
        if (v.get("model") or {}):
            sname.setdefault(k, v.get("name") or k)
    surfs = sorted(sname)
    SN = lambda k: sname.get(k, k)
    by = {}
    for r in runs:
        by.setdefault((r["mode"], skey(r["surface"])), []).append(r)
    used = []

    def summaries(mode, sk):
        out_ = []
        for r in sorted(by.get((mode, sk), []), key=lambda r: r["started"]):
            S = _json(r["dir"] / "summary.json")
            if S:
                out_.append((r, S))
                used.append(r)
        return out_

    log("Зведення: %d прогонів, покриття: %s" % (len(runs), ", ".join(SN(k) for k in surfs)))
    # ---- v2.10: validity checks of model-dependent results ----------------------------------------------------
    # Turns «by time», the square / A→B «without correction» depend on the surface model. They are valid only if
    # the model the test used came from an identification on the same surface (spin rate at u=0.30 within 25 %).
    # Comparisons with «gyro + LiDAR» need the LiDAR axis calibrated in that test (1° of axis error = 1.7 cm/m).
    idents = []
    for r in scan(R):
        if r["raw_mode"] != "full" or r["aborted"] or r["demo"]:
            continue
        S = _json(r["dir"] / "summary.json") or {}
        w30 = _ident_rate(S, 0.30)
        if w30:
            idents.append((skey(r["surface"]), r["started"], w30, r["name"]))
    auto_ex = []
    _mv = {}

    def model_valid(r):
        if r["name"] in _mv:
            return _mv[r["name"]]
        o = (_json(r["dir"] / "run_meta.json") or {}).get("options") or {}
        tb = (o.get("model_used") or {}).get("spin_table") or o.get("spin_table")
        res = (True, "")
        if o.get("model_src_surface") and skey(o["model_src_surface"]) != skey(r["surface"]):
            res = (False, "модель з покриття «%s»" % o["model_src_surface"])
        elif not isinstance(tb, list) or not tb:
            res = (False, "невідомо, з якою моделлю виконано")
        else:
            prev = [i for i in idents if i[0] == skey(r["surface"]) and i[1] < r["started"]]
            w_used = _spin_at(tb, 0.30)
            if not prev:
                res = (False, "до тесту не було ідентифікації цього покриття — модель з іншого")
            elif not w_used or abs(w_used / prev[-1][2] - 1) > 0.25:
                res = (False, "модель не відповідає ідентифікації покриття (ω(0,3) = %s проти %s °/с)" % (
                    num(w_used, 0), num(prev[-1][2], 0)))
        _mv[r["name"]] = res
        return res

    def drop(r, what, why):
        auto_ex.append([r["surface"], TITLE.get(r["mode"], r["mode"]), r["started"], what, why])

    def axis_ok(S):
        ax = (S.get("tests") or {}).get("axis_calib")
        return bool(ax and ax.get("fwd_deg") is not None)
    for r_ in scan(R):
        if r_.get("mixed") and r_["name"] not in exclude:
            drop(r_, "увесь результат", r_["mixed"])
    # ---------------------------------------------------------------- 1. model parameters
    D.h("1. Параметри моделі руху за покриттями")
    rows = []
    spin_series = []
    for k in surfs:
        md = ((surfaces_conf or {}).get(k) or {}).get("model") or {}
        tb = md.get("spin_table")
        if not md:
            continue
        dz = None
        if tb:
            tbs = sorted((float(a), float(b)) for a, b in tb)
            dz = next((a for a, b in tbs if b > 1.0), None)
            spin_series.append((SN(k), [(a, b) for a, b in tbs]))
        rows.append([SN(k), num(md.get("line_u0"), 3), num(md.get("line_k"), 2), num(dz, 2), num(_spin_at(tb, 0.30), 0),
                     num(_spin_at(tb, 0.40), 0), num(md.get("k_delta"), 2), md.get("source") or "—"])
    D.table("model_params", "Параметри моделі руху, визначені для кожного покриття",
            ["покриття", "мертва зона руху u₀", "підсилення руху, м/с на од.", "мертва зона повороту", "ω при u=0,30, °/с",
             "ω при u=0,40, °/с", "k_Δ, рад/с на од.", "джерело"], rows,
            "Ці параметри — «відбиток» покриття: за ними в майбутньому можна розпізнавати підлогу.")
    if spin_series:
        D.figure("spin_table", "Кутова швидкість повороту на місці залежно від команди на різних покриттях",
                 svg_lines(spin_series, "команда |u|", "кутова швидкість, °/с"),
                 [(n, num(a, 2), num(b, 1)) for n, ps in spin_series for a, b in ps], ["покриття", "u", "ω, °/с"])
    # ---------------------------------------------------------------- 2. heading hold
    D.h("2. Утримання курсу (тест «Б»)")
    rows, crow, data, groups = [], [], {}, []
    meths = ["open", "closed", "fused"]
    for k in surfs:
        allr, cal = [], []
        for r, S in summaries("heading", k):
            xs = [x for x in (S.get("tests") or {}).get("heading_runs", []) if (x.get("q") or 0) >= 0.5]
            st_ = fused_stall(r) if any(x["mode"] == "fused" for x in xs) else 0.0
            if st_ > FUSED_STALL_S:
                drop(r, "«гіроскоп + LiDAR»", "цикл керування зависав до %.1f с (помилка v2.10, виправлено у v2.10.2)" % st_)
                xs = [x for x in xs if x["mode"] != "fused"]
            if axis_ok(S):
                cal += xs
            else:
                allr += [x for x in xs if x["mode"] != "fused"]
                if any(x["mode"] == "fused" for x in xs):
                    drop(r, "«гіроскоп + LiDAR» і порівняння з ним", "вісь лідара в цьому тесті не калібровано")
        allr = allr + cal
        if not allr:
            continue
        groups.append(SN(k))
        for md in meths:
            lat = describe([x["lateral_cm_per_m"] for x in (cal if md == "fused" else allr) if x["mode"] == md])
            hd = describe([x["heading_err_deg"] for x in allr if x["mode"] == md])
            if not lat:
                continue
            data[(SN(k), METHOD[md])] = lat
            rows.append([SN(k), METHOD[md], lat["n"], num(lat["mean"], 2), _ci_txt(lat, 2), num(lat["sd"], 2), num(lat["max"], 2),
                         num(hd["mean"], 2) if hd else "—"])
        for x, y in (("open", "closed"), ("closed", "fused"), ("open", "fused")):
            src = cal if "fused" in (x, y) else allr        # with «gyro + LiDAR»: the same calibrated tests on both sides
            a = [r_["lateral_cm_per_m"] for r_ in src if r_["mode"] == x]
            b = [r_["lateral_cm_per_m"] for r_ in src if r_["mode"] == y]
            if len(a) >= 2 and len(b) >= 2:
                c = cmp(a, b)
                crow.append([SN(k), "%s → %s" % (METHOD[x], METHOD[y]) + (" *" if src is cal else ""), "%d / %d" % (len(a), len(b)),
                             num(c["ratio"], 1), _p_txt(c["p"]), _effect(c["cliffs_delta"])])
    D.table("heading", "Бічне відхилення від прямої при русі вперед і назад, см на 1 м шляху",
            ["покриття", "метод", "n", "середнє", "95 % ДІ", "СКВ", "макс.", "похибка курсу, °"], rows,
            "Еталонна пряма — вісь руху, відкалібрована на початку кожного тесту двома парами заїздів з гіроскопом "
            "(1° похибки осі дає ≈1,7 см/м бічного відхилення). Прогони без калібрування осі (до v2.9.3) позначено в таблиці 8.")
    D.table("heading_compare", "Порівняння методів утримання курсу (бічне відхилення)",
            ["покриття", "порівняння", "n", "зменшення, разів", "p (U-критерій Манна–Уїтні)", "δ Кліффа (розмір ефекту)"], crow,
            "* — лише тести з каліброваною віссю лідара (обидві групи з тих самих тестів). «Гіроскоп + LiDAR» у таблиці "
            "вище — теж лише з таких тестів.")
    if data:
        D.figure("heading", "Бічне відхилення за трьома методами корекції",
                 svg_dots(groups, [METHOD[m] for m in meths], data, "бічне відхилення, см/м"),
                 [(g, s_, num(v, 3)) for (g, s_), d in data.items() for v in d["values"]], ["покриття", "метод", "см/м"])
    # ---------------------------------------------------------------- 3. turns
    D.h("3. Поворот на заданий кут (тест «В»)")
    rows, crow, data, groups = [], [], {}, []
    for k in surfs:
        allr = []
        for r, S in summaries("turns", k):
            xs = (S.get("tests") or {}).get("turn_runs", [])
            ok, why = model_valid(r)
            if not ok and any(x["mode"] == "time" for x in xs):
                drop(r, "поворот «за часом»", why)
                xs = [x for x in xs if x["mode"] != "time"]
            allr += xs
        if not allr:
            continue
        for md in ("time", "gz"):
            for ang in (90, 180):
                d = describe([x["error_deg"] for x in allr if x["mode"] == md and abs(x.get("target_deg") or 0) == ang])
                if d:
                    rows.append([SN(k), METHOD[md], "%d°" % ang, d["n"], num(d["mean"], 1), _ci_txt(d), num(d["max"], 1)])
                    g_ = "%s, %d°" % (SN(k), ang)
                    if g_ not in groups:
                        groups.append(g_)
                    data[(g_, METHOD[md])] = d
        a = [x["error_deg"] for x in allr if x["mode"] == "time"]
        b = [x["error_deg"] for x in allr if x["mode"] == "gz"]
        if len(a) >= 2 and len(b) >= 2:
            c = cmp(a, b)
            crow.append([SN(k), num(c["ratio"], 1), _p_txt(c["p"]), _effect(c["cliffs_delta"])])
    D.table("turns", "Похибка повороту на місці, ° (модуль)", ["покриття", "метод", "кут", "n", "середнє", "95 % ДІ", "макс."], rows)
    D.table("turns_compare", "Порівняння: поворот за часом і за гіроскопом",
            ["покриття", "зменшення похибки, разів", "p", "δ Кліффа"], crow)
    if data:
        D.figure("turns", "Похибка повороту на місці", svg_dots(groups, [METHOD["time"], METHOD["gz"]], data, "похибка кута, °"),
                 [(g, s_, num(v, 2)) for (g, s_), d in data.items() for v in d["values"]], ["покриття", "метод", "°"])
    # ---------------------------------------------------------------- 4. square
    D.h("4. Маршрут «квадрат» (тест «Г»)")
    rows, crow, data, groups = [], [], {}, []
    for k in surfs:
        allr = []
        for r, S in summaries("route", k):
            xs = [x for x in (S.get("tests") or {}).get("route_runs", []) if x.get("valid") and x.get("end_error_m") is not None]
            st_ = fused_stall(r) if any(x["mode"] == "fused" for x in xs) else 0.0
            if st_ > FUSED_STALL_S:
                drop(r, "квадрат «гіроскоп + LiDAR»", "цикл керування зависав до %.1f с (помилка v2.10, виправлено у v2.10.2)" % st_)
                xs = [x for x in xs if x["mode"] != "fused"]
            ok, why = model_valid(r)
            if not ok and any(x["mode"] == "open" for x in xs):
                drop(r, "квадрат «без корекції»", why)
                xs = [x for x in xs if x["mode"] != "open"]
            allr += xs
        if not allr:
            continue
        groups.append(SN(k))
        for md in meths:
            d = describe([100 * x["end_error_m"] for x in allr if x["mode"] == md])
            hd = describe([x["end_heading_err_deg"] for x in allr if x["mode"] == md])
            if d:
                data[(SN(k), METHOD[md])] = d
                rows.append([SN(k), METHOD[md], d["n"], num(d["mean"], 1), _ci_txt(d), num(d["max"], 1), num(hd["mean"], 1) if hd else "—"])
        for x, y in (("open", "closed"), ("closed", "fused"), ("open", "fused")):
            a = [r_["end_error_m"] for r_ in allr if r_["mode"] == x]
            b = [r_["end_error_m"] for r_ in allr if r_["mode"] == y]
            if len(a) >= 2 and len(b) >= 2:
                c = cmp(a, b)
                crow.append([SN(k), "%s → %s" % (METHOD[x], METHOD[y]), num(c["ratio"], 1), _p_txt(c["p"]), _effect(c["cliffs_delta"])])
    D.table("route", "Похибка повернення в старт після квадрата, см",
            ["покриття", "метод", "n", "середнє", "95 % ДІ", "макс.", "похибка курсу, °"], rows,
            "Враховано лише повні проходи (жоден відрізок не зупинено захистом від перешкод).")
    D.table("route_compare", "Порівняння методів на маршруті", ["покриття", "порівняння", "зменшення, разів", "p", "δ Кліффа"], crow)
    if data:
        D.figure("route", "Похибка повернення в старт після квадрата", svg_dots(groups, [METHOD[m] for m in meths], data, "похибка, см"),
                 [(g, s_, num(v, 2)) for (g, s_), d in data.items() for v in d["values"]], ["покриття", "метод", "см"])
    # ---------------------------------------------------------------- 5. models: forecast
    D.h("5. Моделі прогнозу руху")
    rows, hz = [], []
    for k in surfs:
        lr = summaries("learn", k)
        if not lr:
            continue
        r, S = lr[-1]
        for n, v in (S.get("test") or {}).items():
            rows.append([SN(k), n] + [num(((v.get("h%d" % h) or {}).get("pos_mean_m") or 0) * 100, 1) if v.get("h%d" % h) else "—"
                                     for h in (5, 10, 20, 50)] +
                        [num((v.get("h20") or {}).get("head_mean_deg"), 1), (S.get("params") or {}).get(n, "—"),
                         num((S.get("infer_ms") or {}).get(n), 3)])
        if len(surfs) == 1 or not hz:
            hz = [(n, [(h * 0.1, ((v.get("h%d" % h) or {}).get("pos_mean_m") or 0) * 100) for h in (5, 10, 20, 50) if v.get("h%d" % h)])
                  for n, v in (S.get("test") or {}).items()]
            hz_s = SN(k)
    D.table("forecast", "Похибка прогнозу положення на епізодах, яких моделі не бачили, см",
            ["покриття", "модель", "0,5 с", "1 с", "2 с", "5 с", "курс за 2 с, °", "параметрів", "прогноз кроку, мс"], rows,
            "Прогноз без корекції з фактичного стану за фактичними командами; еталон — LiDAR-одометрія. Час — на Raspberry Pi.")
    if hz:
        D.figure("horizon", "Похибка прогнозу залежно від горизонту (%s)" % hz_s,
                 svg_lines(hz, "горизонт прогнозу, с", "похибка положення, см"),
                 [(n, num(x, 1), num(y, 2)) for n, ps in hz for x, y in ps], ["модель", "с", "см"])
    rs = sorted([r for r in runs if r["mode"] == "research"], key=lambda r: r["started"])
    if rs:
        S = _json(rs[-1]["dir"] / "summary.json") or {}
        used.append(rs[-1])
        P, M = "Фізична (сіра скринька)", "Нейромережа (MLP)"
        D.table("ablation", "Абляція (%s): похибка положення за 2 с, см" % S.get("surface"),
                ["варіант", "фізична", "нейромережа", "нейромережа: курс за 2 с, °"],
                [[a["variant"], num((_hk(a.get(P), 20) or 0) * 100, 1), num((_hk(a.get(M), 20) or 0) * 100, 1),
                  num((a.get(M) or {}).get("head20"), 1)]
                 for a in S.get("ablation") or []])
        hd = lambda r, n: (r.get("head") or {}).get(n)
        D.table("data_amount", "Точність залежно від обсягу навчальних даних (горизонт 2 с)",
                ["епізодів", "хв руху", "фізична, см", "нейромережа, см", "фізична: курс, °", "нейромережа: курс, °"],
                [[c["episodes"], num(c["minutes"], 1), num((c.get(P) or 0) * 100, 1), num((c.get(M) or 0) * 100, 1),
                  num(hd(c, P), 1), num(hd(c, M), 1)] for c in S.get("data_curve") or []])
        D.table("transfer", "Перенесення моделі між покриттями (горизонт 2 с)",
                ["навчання", "перевірка", "+ епізодів нового покриття", "фізична, см", "нейромережа, см", "фізична: курс, °",
                 "нейромережа: курс, °"],
                [[t["train"], t["test"], t["added"], num((t.get(P) or 0) * 100, 1), num((t.get(M) or 0) * 100, 1), num(hd(t, P), 1),
                  num(hd(t, M), 1)] for t in S.get("transfer") or []],
                "Похибка положення за 2 с близька до шуму LiDAR-одометрії (≈1 см), тому відмінності покриттів краще видно за курсом.")
    # ---------------------------------------------------------------- 6. A→B
    D.h("6. Рух до точки за моделлю (тест «Ж»)")
    for k in surfs:
        allr = []
        for r, S in summaries("goto", k):
            xs = [x for x in (S.get("tests") or {}).get("goto_runs", []) if x.get("err_cm") is not None and not x.get("early")]
            _goto_late_stop(r, xs)
            st_ = fused_stall(r) if any(x["method"] == "fused" for x in xs) else 0.0
            if st_ > FUSED_STALL_S:      # same rule as «Б» and «Г»: the whole «with correction» part of the run
                fx = [x for x in xs if x["method"] == "fused"]
                drop(r, "усі спроби «з корекцією» (%d)" % len(fx),
                     "цикл керування зависав до %.1f с (помилка v2.10–2.10.1, виправлено у v2.10.2)" % st_)
                xs = [x for x in xs if x["method"] != "fused"]
            for x in [x for x in xs if x.get("invalid")]:
                drop(r, "%s, %s (%s см)" % (x["model"].split(" (")[0], "з корекцією" if x["method"] == "fused" else "без корекції",
                                            num(x["err_cm"], 1)), x["invalid"])
            xs = [x for x in xs if not x.get("invalid")]
            lz = ((_json(Path(r["dir"]) / "run_meta.json") or {}).get("options") or {}).get("learn_zip")
            mix = learn_mixed(Path(r["dir"]).parent, lz) if lz else None
            lrn = [x for x in xs if "ідентифікац" not in x["model"]]
            if mix and lrn:
                drop(r, "навчені моделі (%s)" % ", ".join(sorted({x["model"].split(" (")[0] for x in lrn})), mix)
                xs = [x for x in xs if x not in lrn]
            ok, why = model_valid(r)
            kin = [x for x in xs if x["method"] == "open" and "ідентифікац" in x["model"]]
            if not ok and kin:
                drop(r, "кінематична модель «без корекції»", why)
                xs = [x for x in xs if x not in kin]
            allr += xs
        if not allr:
            continue
        names = []
        for x in allr:
            if x["model"] not in names:
                names.append(x["model"])
        rows, data = [], {}
        for n in names:
            a = describe([x["err_cm"] for x in allr if x["model"] == n and x["method"] == "open"])
            pe = describe([x["pred_err_cm"] for x in allr if x["model"] == n and x["method"] == "open"])
            f = describe([x["err_cm"] for x in allr if x["model"] == n and x["method"] == "fused"])
            c = cmp([x["err_cm"] for x in allr if x["model"] == n and x["method"] == "open"],
                    [x["err_cm"] for x in allr if x["model"] == n and x["method"] == "fused"])
            short = n.split(" (")[0]
            if a:
                data[(short, METHOD["open"])] = a
            if f:
                data[(short, "модель + гіроскоп + LiDAR")] = f
            rows.append([n, a["n"] if a else 0, num(a and a["mean"], 1), _ci_txt(a), num(pe and pe["mean"], 1),
                         f["n"] if f else 0, num(f and f["mean"], 1), _ci_txt(f), _p_txt(c["p"])])
        D.table("goto_%s" % k.replace(" ", "_"), "Відстань від цілі після руху за моделлю, см (%s)" % SN(k),
                ["модель", "n", "без корекції", "95 % ДІ", "від прогнозу моделі", "n", "з корекцією", "95 % ДІ", "p"], rows,
                "«Від прогнозу» — наскільки модель вгадала, де ровер зупиниться без корекції.")
        D.figure("goto_%s" % k.replace(" ", "_"), "Відстань від цілі: без корекції і з корекцією (%s)" % SN(k),
                 svg_dots([n.split(" (")[0] for n in names], [METHOD["open"], "модель + гіроскоп + LiDAR"], data, "відстань від цілі, см"),
                 [(g, s_, num(v, 2)) for (g, s_), d in data.items() for v in d["values"]], ["модель", "метод", "см"])
    # ---------------------------------------------------------------- 7. tape
    D.h("7. Незалежна перевірка вимірювань рулеткою (тест «З»)")
    rows, data, groups = [], {}, []
    for k in surfs:
        pairs = []
        for r, S in summaries("marks", k):
            ev = truth_eval_dir(r["dir"])
            pairs += ev.get("pairs") or []
        if not pairs:
            continue
        groups.append(SN(k))
        for est, en in EST.items():
            d = describe([p.get(est + "_err_cm") for p in pairs])
            if not d:
                continue
            bias = [p[est + "_err_cm"] for p in pairs if p.get(est + "_err_cm") is not None]
            data[(SN(k), en.split(" (")[0])] = d
            rows.append([SN(k), en, d["n"], num(d["mean"], 1), _ci_txt(d), num(math.sqrt(sum(x * x for x in d["values"]) / d["n"]), 1),
                         num(d["max"], 1), num(sum(bias) / len(bias), 1)])
    if rows:
        D.table("tape", "Похибка відстаней між мітками відносно рулетки, см",
                ["покриття", "оцінка положення", "відстаней", "середня |похибка|", "95 % ДІ", "СКП", "макс.", "систематична"], rows,
                "Мітки — середина переднього бампера в точках зупинки; відстані між мітками виміряно рулеткою.")
        D.figure("tape", "Похибка оцінки положення відносно рулетки",
                 svg_dots(groups, [EST[e].split(" (")[0] for e in EST], data, "похибка відстані, см"),
                 [(g, s_, num(v, 2)) for (g, s_), d in data.items() for v in d["values"]], ["покриття", "оцінка", "см"])
    else:
        D.p("Немає прогонів тесту «З» з введеними вимірами рулеткою.", "mut")
    D.empty_check()
    # ---------------------------------------------------------------- 8. runs & battery
    if auto_ex:
        D.h("Автоматично не враховано")
        D.table("auto_excluded", "Результати, які програма не включила до таблиць (перевірка достовірності)",
                ["покриття", "тест", "час", "що не враховано", "причина"], auto_ex,
                "Решта результатів цих прогонів (напр. повороти за гіроскопом) у таблицях є.")
    D.h("8. Використані прогони і стан батареї")
    rows = []
    seen = set()
    for r in sorted(used, key=lambda r: (skey(r["surface"]), r["started"])):
        if r["name"] in seen:
            continue
        seen.add(r["name"])
        S = _json(r["dir"] / "summary.json") or {}
        b = S.get("battery") or {}
        note = ""
        if r["mode"] == "heading":
            ax = (S.get("tests") or {}).get("axis_calib")
            note = "вісь %s°" % num(ax["fwd_deg"], 2) if ax else "вісь не калібровано"
        pt = ((_json(r["dir"] / "run_meta.json") or {}).get("options") or {}).get("phone_time")
        when = "%s (годинник ровера: %s)" % (pt, r["started"]) if pt else r["started"]
        rows.append([r["surface"], TITLE.get(r["mode"], r["mode"]), when, num(b.get("start_v") or r.get("battery_v"), 2),
                     num(b.get("mean_moving_v"), 2), num(b.get("end_v"), 2), note, "так" if r["demo"] else "", r["name"]])
    D.table("runs", "Прогони, використані у зведенні",
            ["покриття", "тест", "час", "батарея на старті, В", "у русі, В", "у кінці, В", "примітка", "емулятор", "файл"], rows)
    if exclude:
        D.p("Виключено вручну: %s." % html.escape(", ".join(sorted(exclude))), "mut")
    D.p("p — двосторонній U-критерій Манна–Уїтні; δ Кліффа — розмір ефекту (|δ| ≥ 0,47 — великий, ≥ 0,33 — середній, "
        "≥ 0,15 — малий); 95 % ДІ — бутстреп-інтервал середнього (2000 вибірок). Скорочені та перервані прогони не враховано.", "mut")
    # ---------------------------------------------------------------- write
    page = D.html("Зведення результатів для статті", "WAVE ROVER v%s · сформовано %s · прогонів: %d · покриття: %s" % (
        VERSION, time.strftime("%d.%m.%Y %H:%M"), len(seen), html.escape(", ".join(SN(k) for k in surfs))))
    (out / "index.html").write_text(page, encoding="utf-8")
    (out / "README.txt").write_text(
        "Зведення результатів для статті (WAVE ROVER v%s)\n\n"
        "index.html  — усі таблиці й рисунки; відкрийте в браузері, виділіть таблицю і вставте у Word.\n"
        "tables/     — кожна таблиця у CSV (роздільник «;», десяткова кома, UTF-8) — відкривається в Excel.\n"
        "figures/    — рисунки SVG (векторні, чорно-білі, Times New Roman) і CSV з даними до кожного.\n"
        "            Word 365 вставляє SVG напряму; для старого Word: відкрийте SVG у браузері → друк у PDF або Inkscape → PNG.\n" % VERSION,
        encoding="utf-8")
    json.dump({"version": VERSION, "started": stamp, "options": {"mode": "paper"}, "aborted": None,
               "runs": sorted(seen), "excluded": sorted(exclude)},
              open(out / "run_meta.json", "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    zp = out_root / (out.name + ".zip")
    with zipfile.ZipFile(zp, "w", zipfile.ZIP_DEFLATED) as z:
        for p in sorted(out.rglob("*")):
            if p.is_file():
                z.write(p, Path(out.name) / p.relative_to(out))
    log("Готово: %s (%d таблиць, %d рисунків)" % (zp.name, D.nt, D.nf))
    return {"zip": zp.name, "dir": str(out), "tables": D.nt, "figures": D.nf, "runs": len(seen)}


# ============================================================================
#  Open data
# ============================================================================
FIELDS = """Поля dataset_50hz.csv (синхронізовано на 50 Гц):
  t        час від початку запису, с
  L, R     команди лівого і правого борту, −1…1 (частка ШІМ)
  gz       кутова швидкість з гіроскопа, °/с (зміщення не віднято; оцінку зміщення див. summary.json → tests.gz_bias)
  gx, gy   кутові швидкості навколо інших осей, °/с
  ax..az   прискорення, одиниці ESP32
  yaw_esp  курс, який рахує ESP32, °
  batt_v   напруга батареї, В
  episode  номер епізоду (тест «Е. Датасет»), 0 — поза епізодом
  segment, seg_type  назва і тип відрізка руху

Поля samples_10hz.csv (результат LiDAR-одометрії, крок 0,1 с):
  x, y, th положення і курс у системі старту епізоду, м і рад
  v, vy    поздовжня і поперечна швидкість, м/с;  w — кутова швидкість з гіроскопа, рад/с; w_lidar — з LiDAR-одометрії
  L, R     команди;  batt_v — напруга батареї, В;  split — train/test, як у навчанні моделей
"""


RAW_FILES = ("lidar_scans.jsonl.gz", "serial.jsonl.gz", "console.log", "analysis_error.txt")


def export_size(results_dir):
    """Bytes of everything a full export would contain."""
    n = 0
    for d in Path(results_dir).iterdir():
        if d.is_dir() and not d.name.startswith(("open_data_", "full_export_", "_")):
            n += sum(p.stat().st_size for p in d.rglob("*") if p.is_file())
    return n


def export_full(results_dir, out_root=None, exclude=(), surfaces_conf=None, log=print):
    """Everything: every result folder with all files (raw LiDAR scans, ESP32 exchange, code, tape measurements, maps),
    the models of all surfaces and an index. For an archive of the research and for re-analysis elsewhere."""
    R = Path(results_dir)
    out_root = Path(out_root or R)
    need = export_size(R)
    st = os.statvfs(str(out_root))
    free = st.f_bavail * st.f_frsize
    if free < need * 1.05 + 150e6:
        raise RuntimeError("замало місця на картці: потрібно ≈%.0f МБ, вільно %.0f МБ" % (need * 1.05 / 1e6 + 150, free / 1e6))
    stamp = time.strftime("%Y%m%d_%H%M%S")
    name = "full_export_%s" % stamp
    zp = out_root / (name + ".zip")
    runs = scan(R)
    idx = ["name;test;surface;started;battery_v_start;in_summary;emulator;analysis_ok"]
    n_files = 0
    with zipfile.ZipFile(zp, "w", zipfile.ZIP_DEFLATED, allowZip64=True) as z:
        for d in sorted(R.iterdir()):
            if not d.is_dir() or d.name.startswith(("open_data_", "full_export_", "_")):
                continue
            for p in sorted(d.rglob("*")):
                if p.is_file():
                    comp = zipfile.ZIP_STORED if p.suffix in (".gz", ".zip", ".png", ".jpg") else zipfile.ZIP_DEFLATED
                    z.write(p, "%s/runs/%s" % (name, p.relative_to(R)), compress_type=comp)
                    n_files += 1
        for r in runs:
            idx.append(";".join([r["dir"].name, TITLE.get(r["mode"], r["mode"]), r["surface"], r["started"],
                                 str(r.get("battery_v") or ""), "ні" if r["name"] in exclude else "так",
                                 "так" if r["demo"] else "", "ні" if (r["dir"] / "analysis_error.txt").exists() else "так"]))
        z.writestr("%s/runs.csv" % name, "\ufeff" + "\n".join(idx) + "\n")
        z.writestr("%s/surfaces.json" % name, json.dumps(surfaces_conf or {}, ensure_ascii=False, indent=1))
        z.writestr("%s/README.md" % name,
                   "# Повний архів даних WAVE ROVER (v%s, %s)\n\n"
                   "- `runs/<прогін>/` — усі файли кожного прогону: сирі скани LiDAR (`lidar_scans.jsonl.gz`: t0, t1, кути a (°, за "
                   "год. стрілкою), відстані d (мм), якість q), повний обмін з ESP32 (`serial.jsonl.gz`), події (`events.jsonl`), "
                   "таблиці 50 Гц, підсумки аналізу, звіти, код програми, виміри рулеткою (`truth.json`), карти.\n"
                   "- `runs.csv` — перелік прогонів (тест, покриття, час, напруга, чи входить у зведення, чи вдався аналіз).\n"
                   "- `surfaces.json` — моделі руху всіх покриттів (ідентифікація, вісь лідара, навчені моделі).\n\n"
                   "Будь-який прогін можна переаналізувати: `python3 rover_analysis.py runs/<прогін>` (код — у `runs/<прогін>/code/`).\n\n"
                   "```\n%s```\n" % (VERSION, time.strftime("%d.%m.%Y %H:%M"), FIELDS))
    log("Готово: %s (%d файлів, %.0f МБ)" % (zp.name, n_files, zp.stat().st_size / 1e6))
    return {"zip": zp.name, "files": n_files, "mb": round(zp.stat().st_size / 1e6, 1)}


# ============================================================================
#  Analysis pack (v2.10): everything needed to re-analyse the research elsewhere, in parts small enough to upload
# ============================================================================
PACK_DIR = "_packs"
PACK_SKIP_DIRS = ("code",)          # program code: identical in every run (version is in run_meta.json)
PACK_DERIVED = ("dataset_50hz.csv", "learn_episodes.json.gz")  # rebuilt by rover_analysis.py from serial.jsonl.gz + events.jsonl


def _est(p):
    if p.name == "lidar_scans.jsonl.gz":
        return 0.31 * p.stat().st_size        # compact re-encoding
    if p.suffix in (".gz", ".zip", ".png", ".jpg"):
        return p.stat().st_size
    return 0.3 * p.stat().st_size             # text compresses well


def _run_files(d):
    out = []
    for p in sorted(d.rglob("*")):
        if p.is_file() and not any(part in PACK_SKIP_DIRS for part in p.relative_to(d).parts[:-1]) and \
                p.name not in PACK_DERIVED:
            out.append(p)
    return out


def _run_brief(r):
    """One line of the index: what the run is and how it ended (from summary.json, if the analysis succeeded)."""
    d = r["dir"]
    S = _json(d / "summary.json") or {}
    meta = _json(d / "run_meta.json") or {}
    W = S.get("warnings") or []
    rec = S.get("recovery") or {}
    return {"run": d.name, "test": TITLE.get(r["mode"], r["mode"]), "mode": r["raw_mode"], "surface": r["surface"],
            "started": r["started"], "version": meta.get("version"), "aborted": r.get("aborted"), "demo": r["demo"],
            "battery_v": r.get("battery_v"), "analysis_ok": not (d / "analysis_error.txt").exists() and bool(S),
            "warnings": len(W), "recovery": {k: v for k, v in rec.items() if v},
            "mb": round(sum(p.stat().st_size for p in _run_files(d)) / 1e6, 2)}


def pack_state(results_dir):
    return _json(Path(results_dir) / PACK_DIR / "state.json") or {}


def export_pack(results_dir, exclude=(), surfaces_conf=None, conf=None, part_mb=25.0, only_new=False, log=print,
                progress=None):
    """Pack for the analysis of the research (all tests, maps, model training, summaries, raw LiDAR scans and ESP32
    exchange) split into ZIP parts of ≤ part_mb MB; a run is never split between parts. only_new: only runs newer
    than the previous pack. Returns {'parts': [names], 'runs': n, 'mb': total}."""
    R = Path(results_dir)
    P = R / PACK_DIR
    P.mkdir(parents=True, exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    st = pack_state(R)
    since = st.get("last_stamp") if only_new else None
    dirs = []
    for d in sorted(R.iterdir()):
        if not d.is_dir() or d.name.startswith(("_", "open_data_", "full_export_", "paper_")):
            continue
        m_ = re.search(r"(\d{8}_\d{6})", d.name)
        if since and (not m_ or m_.group(1) <= since):
            continue
        dirs.append(d)
    if not dirs:
        raise RuntimeError("немає нових прогонів після попереднього пакета (%s)" % since if since else "немає прогонів")
    runs = {r["dir"].name: r for r in scan(R)}
    briefs = []
    for d in dirs:
        r = runs.get(d.name) or {"dir": d, "mode": "?", "raw_mode": "?", "surface": "?", "started": d.name[-15:],
                                 "demo": d.name.endswith("_demo"), "name": d.name + ".zip"}
        b = _run_brief(r)
        b["in_summary"] = r.get("name") not in exclude
        briefs.append(b)
    # latest paper build: tables and figures are small and useful for checking
    papers = sorted(d for d in R.iterdir() if d.is_dir() and d.name.startswith("paper_"))
    # distribute runs into parts (first-fit by order; a big run gets its own part)
    lim = part_mb * 1e6
    parts, cur, size = [], [], 0.0
    for d in dirs:
        s_ = sum(_est(p) for p in _run_files(d))
        if cur and size + s_ > lim:
            parts.append(cur)
            cur, size = [], 0.0
        cur.append(d)
        size += s_
    if cur:
        parts.append(cur)
    n = len(parts)
    base = "analysis_pack_%s" % stamp
    names = []
    for i, group in enumerate(parts, 1):
        zn = "%s_part%02d_of%02d.zip" % (base, i, n)
        with zipfile.ZipFile(P / zn, "w", zipfile.ZIP_DEFLATED, allowZip64=True) as z:
            for d in group:
                for p in _run_files(d):
                    arc = "%s/runs/%s" % (base, p.relative_to(R))
                    if p.name == "lidar_scans.jsonl.gz":
                        tmp = P / ("_tmp_%s.rsc" % d.name)
                        try:
                            ra.write_compact_scans(p, tmp)
                            z.write(tmp, arc[:-len("lidar_scans.jsonl.gz")] + ra.COMPACT_SCANS,
                                    compress_type=zipfile.ZIP_STORED)
                            continue
                        except Exception as e:               # damaged file: keep the original
                            log("  скани %s: стискання не вдалося (%r) — копіюю як є" % (d.name, e))
                        finally:
                            tmp.unlink(missing_ok=True) if tmp.exists() else None
                    comp = zipfile.ZIP_STORED if p.suffix in (".gz", ".zip", ".png", ".jpg") else zipfile.ZIP_DEFLATED
                    z.write(p, arc, compress_type=comp)
            z.writestr("%s/part%02d_runs.txt" % (base, i), "\n".join(d.name for d in group) + "\n")
            if i == 1:
                z.writestr("%s/INDEX.json" % base, json.dumps(
                    {"version": VERSION, "created": stamp, "parts": n, "only_new_since": since,
                     "runs": briefs, "part_of_run": {d.name: k for k, g in enumerate(parts, 1) for d in g}},
                    ensure_ascii=False, indent=1))
                z.writestr("%s/surfaces.json" % base, json.dumps(surfaces_conf or {}, ensure_ascii=False, indent=1))
                if conf:
                    keep = {k: v for k, v in conf.items() if k not in ("pin", "wifi", "networks", "psk")}
                    z.writestr("%s/config_models.json" % base, json.dumps(keep, ensure_ascii=False, indent=1, default=str))
                if papers:
                    for p in sorted(papers[-1].rglob("*")):
                        if p.is_file():
                            z.write(p, "%s/latest_paper/%s" % (base, p.relative_to(papers[-1])))
                rows = ["run;test;surface;started;version;aborted;analysis_ok;warnings;in_summary;part"]
                po = {d.name: k for k, g in enumerate(parts, 1) for d in g}
                for b in briefs:
                    rows.append(";".join(str(x if x is not None else "") for x in (
                        b["run"], b["test"], b["surface"], b["started"], b["version"], b["aborted"] or "",
                        "так" if b["analysis_ok"] else "ні", b["warnings"], "так" if b["in_summary"] else "ні",
                        po.get(b["run"]))))
                z.writestr("%s/runs.csv" % base, "﻿" + "\n".join(rows) + "\n")
                z.writestr("%s/README.md" % base,
                           "# Пакет для аналізу досліджень WAVE ROVER (v%s, %s)\n\n"
                           "Частин: %d. Розпакуйте всі частини в одну папку — вони доповнюють одна одну (`runs/`).\n\n"
                           "- `INDEX.json`, `runs.csv` — усі прогони: тест, покриття, версія, чи вдався аналіз, попередження, "
                           "поведінка біля перешкод, у якій частині лежить.\n"
                           "- `runs/<прогін>/` — усі файли прогону: події (`events.jsonl`), скани LiDAR (`lidar_scans.rsc` — "
                           "компактний формат, читає `rover_analysis.read_compact_scans`, кути 0,01°, відстані 1 мм), обмін з "
                           "ESP32, `summary.json`, звіт, виміри рулеткою, карти. Код програми не дублюється; "
                           "`dataset_50hz.csv` не включено — його відтворює `rover_analysis.py`.\n"
                           "- `surfaces.json`, `config_models.json` — моделі всіх покриттів і налаштування (без паролів).\n"
                           "- `latest_paper/` — останнє зведення для статті (таблиці CSV і рисунки SVG).\n\n"
                           "```\n%s```\n" % (VERSION, time.strftime("%d.%m.%Y %H:%M"), n, FIELDS))
        names.append(zn)
        if progress:
            progress(i / n)
        log("Пакет: частина %d з %d — %s (%.1f МБ)" % (i, n, zn, (P / zn).stat().st_size / 1e6))
    st = {"last_stamp": stamp, "last": names}
    (P / "state.json").write_text(json.dumps(st, ensure_ascii=False), encoding="utf-8")
    total = sum((P / x).stat().st_size for x in names) / 1e6
    log("Пакет для аналізу готовий: %d прогонів, %d частин, %.0f МБ" % (len(dirs), n, total))
    return {"parts": names, "runs": len(dirs), "mb": round(total, 1), "zip": names[0]}


def _ident_rate(S, u):
    """Spin rate at command u from an identification summary (mean of both directions, linear interpolation)."""
    sm = S.get("spin_model") or {}
    vals = []
    for d in ("ccw", "cw"):
        pts = sorted((a, b) for a, b in ((sm.get(d) or {}).get("points") or []) if a is not None and b is not None)
        if len(pts) < 3:
            continue
        acc = {}
        for a, b in pts:
            acc.setdefault(round(a, 3), []).append(max(0.0, b))
        tb = [(a, sum(v) / len(v)) for a, v in sorted(acc.items())]
        w = _spin_at([list(x) for x in tb], u)
        if w:
            vals.append(w)
    return sum(vals) / len(vals) if vals else None


def _hk(d, h):
    """Value for horizon h: JSON turns int keys into strings ("20"), the in-memory result has ints (20)."""
    if not isinstance(d, dict):
        return None
    v = d.get(h)
    return d.get(str(h)) if v is None else v


def export_open(results_dir, out_root=None, exclude=(), log=print):
    R = Path(results_dir)
    out_root = Path(out_root or R)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    out = out_root / ("open_data_%s" % stamp)
    out.mkdir(parents=True, exist_ok=True)
    runs = [r for r in scan(R) if usable(r, exclude) and r["mode"] not in ("paper", "open_data", "full_export")]
    idx = ["name;test;surface;started;battery_v_start;emulator;files"]
    for r in runs:
        files = []
        dst = out / "runs" / r["dir"].name
        for p in sorted(r["dir"].iterdir()):
            if not p.is_file() or p.name in RAW_FILES:
                continue
            dst.mkdir(parents=True, exist_ok=True)
            shutil.copy2(p, dst / p.name)
            files.append(p.name)
        if files:
            idx.append(";".join([r["dir"].name, TITLE.get(r["mode"], r["mode"]), r["surface"], r["started"],
                                 str(r.get("battery_v") or ""), "так" if r["demo"] else "", " ".join(files)]))
    (out / "runs.csv").write_text("\n".join(idx) + "\n", encoding="utf-8-sig")
    (out / "README.md").write_text(
        "# Набір даних: рух колісної платформи WAVE ROVER без енкодерів (IMU + LiDAR)\n\n"
        "Платформа: WAVE ROVER (4WD, бортовий поворот), ESP32, Raspberry Pi 5, RPLIDAR C1. Програма: WAVE ROVER test v%s.\n\n"
        "- `runs.csv` — перелік прогонів: тест, покриття, час, напруга батареї.\n"
        "- `runs/<прогін>/` — таблиці, події, підсумки, звіти, карти і виміри рулеткою кожного прогону. Сирі скани LiDAR "
        "(lidar_scans.jsonl.gz) і повний обмін з ESP32 (serial.jsonl.gz) — у «Повному архіві» (великий).\n\n"
        "## Поля\n\n```\n%s```\n\n"
        "## Ліцензія\n\nРекомендовано CC BY 4.0 (вкажіть при публікації на Zenodo).\n\n"
        "## Цитування\n\nДодайте опис статті і DOI набору після публікації.\n" % (VERSION, FIELDS), encoding="utf-8")
    json.dump({"version": VERSION, "started": stamp, "options": {"mode": "open_data"}, "aborted": None, "runs": len(runs)},
              open(out / "run_meta.json", "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    zp = out_root / (out.name + ".zip")
    with zipfile.ZipFile(zp, "w", zipfile.ZIP_DEFLATED) as z:
        for p in sorted(out.rglob("*")):
            if p.is_file():
                z.write(p, Path(out.name) / p.relative_to(out))
    log("Готово: %s (%d прогонів)" % (zp.name, len(runs)))
    return {"zip": zp.name, "runs": len(runs)}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--results", default=str(HERE / "results"))
    ap.add_argument("--open-data", action="store_true")
    ap.add_argument("--conf", help="config.json програми (параметри моделей за покриттями)")
    a = ap.parse_args()
    if a.open_data:
        export_open(a.results)
        return
    conf = _json(a.conf) if a.conf else None
    r = build(a.results, surfaces_conf=(conf or {}).get("surfaces"))
    print(r)


if __name__ == "__main__":
    main()
