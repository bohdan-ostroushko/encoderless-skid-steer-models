# -*- coding: utf-8 -*-
"""
Оновлення програми з ZIP-архіву (через веб-сторінку).

Порядок (нічого не змінюється, доки нова версія не пройде всі перевірки):
  1. перевірка архіву: є rover_web.py / rover_core.py / rover_analysis.py, немає шляхів «..»,
     абсолютних шляхів, символьних посилань; розмір у межах;
  2. розпакування в окрему папку .update_staging і компіляція всіх .py (синтаксис);
  3. ПРОБНИЙ ЗАПУСК нової версії в демо-режимі (емулятор, окремий порт, мотори не рухаються):
     сторінка має відповісти й показати нову версію;
  4. резервна копія поточної версії в backups/<дата>_v<версія>/;
  5. заміна файлів (кожен файл атомарно), маркер «оновлення не підтверджене»;
  6. перезапуск. Якщо нова версія тричі поспіль не стартує — автоматичний відкат.
Лише стандартна бібліотека.
"""
import io
import json
import os
import re
import shutil
import stat
import subprocess
import sys
import time
import urllib.request
import zipfile
from pathlib import Path

REQUIRED = ("rover_web.py", "rover_core.py", "rover_analysis.py", "rover_update.py", "rover_tests.py", "rover_net.py")
RESULT_MARKERS = ("run_meta.json", "summary.json", "lidar_scans.jsonl.gz", "serial.jsonl.gz", "events.jsonl")
SKIP_DIRS = ("results/", "backups/", "__pycache__/", ".update_staging/", ".git/", "__MACOSX/")
MAX_ZIP = 30 * 1024 * 1024
MAX_UNPACKED = 80 * 1024 * 1024
KEEP_BACKUPS = 5
TRIAL_PORT = 8099
MAX_START_ATTEMPTS = 3


class UpdateError(Exception):
    pass


def read_version(path):
    try:
        m = re.search(r'^VERSION\s*=\s*"([^"]+)"', Path(path).read_text(encoding="utf-8"), re.M)
        return m.group(1) if m else "?"
    except Exception:
        return "?"


def program_files(root):
    """Relative paths of program files in an installed dir (results/backups/caches excluded)."""
    root = Path(root)
    out = []
    for p in sorted(root.rglob("*")):
        if not p.is_file() or p.is_symlink():
            continue
        rel = p.relative_to(root).as_posix()
        if any(rel.startswith(d) for d in SKIP_DIRS) or rel.endswith((".tmp", ".pyc")):
            continue
        out.append(rel)
    return out


def _safe_rel(rel):
    if not rel or rel.startswith("/") or "\\" in rel or re.match(r"^[A-Za-z]:", rel):
        return False
    parts = rel.split("/")
    return all(p not in ("", ".", "..") for p in parts)


def inspect_zip(data):
    """Validate the archive; returns (zipfile, root_prefix, members[(name, rel)])."""
    if len(data) > MAX_ZIP:
        raise UpdateError("архів завеликий (%.1f МБ > %d МБ)" % (len(data) / 1e6, MAX_ZIP // 1024 // 1024))
    try:
        zf = zipfile.ZipFile(io.BytesIO(data))
    except zipfile.BadZipFile:
        raise UpdateError("це не ZIP-архів")
    names = [n for n in zf.namelist() if "__MACOSX" not in n]
    if any(n.split("/")[-1] in RESULT_MARKERS for n in names):
        raise UpdateError("це архів РЕЗУЛЬТАТІВ тесту, а не програми. Потрібен архів програми wave_rover_test_vX.zip")
    cands = [n for n in names if n.split("/")[-1] == "rover_web.py" and "/results/" not in "/" + n]
    if not cands:
        raise UpdateError("в архіві немає rover_web.py — це не архів програми ровера")
    cand = min(cands, key=len)
    root = cand[: -len("rover_web.py")]
    for req in REQUIRED:
        if root + req not in names:
            if req == "rover_update.py":
                raise UpdateError("ця версія не вміє оновлюватися через сторінку (немає rover_update.py) — "
                                  "її можна встановити лише вручну, щоб не втратити кнопку оновлення")
            raise UpdateError("в архіві бракує %s" % req)
    members = []
    total = 0
    for info in zf.infolist():
        n = info.filename
        if not n.startswith(root) or n.endswith("/") or "__MACOSX" in n:
            continue
        rel = n[len(root):]
        if any(rel.startswith(d) for d in SKIP_DIRS) or rel.endswith(".pyc"):
            continue
        if not _safe_rel(rel):
            raise UpdateError("небезпечний шлях в архіві: %s" % n)
        mode = (info.external_attr >> 16) & 0o170000
        if mode == stat.S_IFLNK:
            raise UpdateError("символьне посилання в архіві: %s" % n)
        total += info.file_size
        if total > MAX_UNPACKED:
            raise UpdateError("розпакований архів завеликий")
        members.append((n, rel))
    return zf, root, members


def stage(zf, members, staging):
    staging = Path(staging)
    if staging.exists():
        shutil.rmtree(staging)
    staging.mkdir(parents=True)
    for n, rel in members:
        dest = staging / rel
        dest.parent.mkdir(parents=True, exist_ok=True)
        dest.write_bytes(zf.read(n))
    errors = []
    for p in staging.rglob("*.py"):
        try:
            compile(p.read_text(encoding="utf-8"), str(p), "exec")
        except SyntaxError as e:
            errors.append("%s: рядок %s: %s" % (p.relative_to(staging), e.lineno, e.msg))
        except Exception as e:
            errors.append("%s: %r" % (p.relative_to(staging), e))
    if errors:
        raise UpdateError("синтаксичні помилки в новій версії:\n  " + "\n  ".join(errors[:10]))


def trial_run(staging, expect_version, timeout=40.0, log=print):
    """Start the NEW version in demo mode on a spare port and check that its page answers."""
    staging = Path(staging)
    conf = staging / ".trial_conf"
    conf.mkdir(exist_ok=True)
    env = dict(os.environ, XDG_CONFIG_HOME=str(conf), PYTHONUNBUFFERED="1")
    env.pop("INVOCATION_ID", None)
    out = open(staging / ".trial.log", "w", encoding="utf-8")
    pr = subprocess.Popen([sys.executable, str(staging / "rover_web.py"), "--demo", "--port", str(TRIAL_PORT),
                           "--pin", "0000"], cwd=str(staging), env=env, stdout=out, stderr=subprocess.STDOUT)
    ok, why, st = False, "", None
    t0 = time.monotonic()
    try:
        while time.monotonic() - t0 < timeout:
            if pr.poll() is not None:
                why = "нова версія завершилася з кодом %s під час старту" % pr.returncode
                break
            try:
                req = urllib.request.Request("http://127.0.0.1:%d/api/state" % TRIAL_PORT, headers={"X-Pin": "0000"})
                with urllib.request.urlopen(req, timeout=2) as f:
                    st = json.loads(f.read())
                if st.get("version") != expect_version:
                    why = "сторінка відповіла, але версія %s замість %s" % (st.get("version"), expect_version)
                    break
                if (st.get("devices") or {}).get("mcu_port"):
                    urllib.request.urlopen("http://127.0.0.1:%d/" % TRIAL_PORT, timeout=2).read(100)
                    ok = True
                    break
            except Exception:
                pass
            time.sleep(0.5)
        else:
            why = "нова версія не відповіла за %.0f с" % timeout
    finally:
        try:
            pr.terminate()
            pr.wait(timeout=8)
        except Exception:
            try:
                pr.kill()
            except Exception:
                pass
        out.close()
    tail = ""
    if not ok:
        try:
            tail = "\n".join((staging / ".trial.log").read_text(encoding="utf-8", errors="replace").splitlines()[-25:])
        except Exception:
            pass
    return ok, why, tail, (time.monotonic() - t0)


def backup(here, label):
    here = Path(here)
    dest = here / "backups" / ("%s_v%s" % (time.strftime("%Y%m%d_%H%M%S"), label))
    dest.mkdir(parents=True, exist_ok=True)
    for rel in program_files(here):
        d = dest / rel
        d.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(here / rel, d)
    # keep only the newest KEEP_BACKUPS
    olds = sorted([p for p in (here / "backups").iterdir() if p.is_dir()], key=lambda p: p.name)
    for p in olds[:-KEEP_BACKUPS]:
        shutil.rmtree(p, ignore_errors=True)
    return dest


def install_from(src_dir, here):
    """Copy every program file from src_dir into here, each atomically (write .tmp, then rename)."""
    src_dir, here = Path(src_dir), Path(here)
    changed = []
    for rel in program_files(src_dir):
        if rel.startswith(".trial"):
            continue
        s = src_dir / rel
        d = here / rel
        d.parent.mkdir(parents=True, exist_ok=True)
        new = s.read_bytes()
        if d.exists() and d.read_bytes() == new:
            continue
        tmp = d.with_name(d.name + ".tmp")
        tmp.write_bytes(new)
        mode = 0o755 if rel.endswith((".sh", ".py")) else 0o644
        os.chmod(tmp, mode)
        os.replace(tmp, d)
        changed.append(rel)
    return changed


def list_backups(here):
    b = Path(here) / "backups"
    if not b.exists():
        return []
    return [p.name for p in sorted((p for p in b.iterdir() if p.is_dir()), key=lambda p: p.name, reverse=True)]


# ---- start-up marker: automatic rollback if the new version keeps failing -----------------
def marker_path(conf_dir):
    return Path(conf_dir) / "update_pending.json"


def write_marker(conf_dir, data):
    p = marker_path(conf_dir)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(json.dumps(data, ensure_ascii=False), encoding="utf-8")


def startup_check(conf_dir, here, log=print):
    """Called first thing at start. Returns marker dict (update not yet confirmed) or None.
    After MAX_START_ATTEMPTS starts without confirmation -> restore the backup and return 'rolled_back'."""
    p = marker_path(conf_dir)
    if not p.exists():
        return None
    try:
        m = json.loads(p.read_text(encoding="utf-8"))
    except Exception:
        p.unlink()
        return None
    m["attempts"] = int(m.get("attempts", 0)) + 1
    if m["attempts"] > MAX_START_ATTEMPTS and m.get("backup") and Path(m["backup"]).exists():
        log("! Нова версія %s не змогла стабільно стартувати %d рази — повертаю %s" % (
            m.get("to"), MAX_START_ATTEMPTS, m.get("from")))
        install_from(m["backup"], here)
        p.unlink()
        try:
            (Path(conf_dir) / "last_update.json").write_text(json.dumps(dict(m, result="rolled_back", t_done=time.time()),
                                                                        ensure_ascii=False), encoding="utf-8")
        except Exception:
            pass
        return "rolled_back"
    write_marker(conf_dir, m)
    return m


def confirm(conf_dir):
    p = marker_path(conf_dir)
    if p.exists():
        try:
            m = json.loads(p.read_text(encoding="utf-8"))
        except Exception:
            m = {}
        p.unlink()
        try:
            (Path(conf_dir) / "last_update.json").write_text(json.dumps(dict(m, result="confirmed", t_done=time.time()),
                                                                        ensure_ascii=False), encoding="utf-8")
        except Exception:
            pass
        return m
    return None
