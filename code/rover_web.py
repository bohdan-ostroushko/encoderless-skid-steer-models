#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
WAVE ROVER — веб-сервіс калібрування (стартує автоматично як сервіс rover-test).

  * на OLED ровера: PIN, IP:порт, стан, Wi-Fi і LiDAR (оновлення кожні 3 с і одразу після перезапуску ESP32);
  * сторінка http://<IP>:8080 — запуск тесту, підтвердження етапів, СТОП, безпечне ручне керування,
    прогрес, live-LiDAR, результати, діагностика, перезапуск програми, вимкнення Pi;
  * якщо сторінка не на зв'язку >2 с, рух зупиняється, тест стає на паузу.

Запуск вручну (з видимим журналом):  ./start_manual.sh   або   python3 rover_web.py [--demo]
Лише стандартна бібліотека Python 3.9+.
"""
import argparse
import fcntl
import io
import json
import math
import os
import random
import re
import signal
import socket
import subprocess
import sys
import threading
import time
import traceback
import urllib.parse
import zipfile
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rover_core as core  # noqa: E402
import rover_update as upd  # noqa: E402
import rover_net as net  # noqa: E402
import rover_tests as rt  # noqa: E402
import rover_drive as rd  # noqa: E402
import rover_paper as rp  # noqa: E402
import rover_online as ro  # noqa: E402
import shutil  # noqa: E402

HERE = core.HERE
RESULTS = HERE / "results"
CONF_DIR = Path(os.getenv("XDG_CONFIG_HOME") or (Path.home() / ".config")) / "rover_test"
LINK_TIMEOUT_S = 2.0
JOG_TIMEOUT_S = 0.35
JOG_MAX = 0.20
BATT_MIN_V = 10.7
SUITE_BATT_MIN_V = 11.1      # test series: do not start the next test below this (results would not be comparable)
WIFI_SSID = os.getenv("ROVER_WIFI_SSID", "OBP")          # as the router broadcasts it (case matters)
WIFI_PROFILE = os.getenv("ROVER_WIFI_PROFILE", "obp")    # NetworkManager profile name (install_service.sh)
AUTO_AP_AFTER_S = 60.0       # auto policy: no client IP this long -> own access point
AP_IDLE_RETRY_S = 180.0      # auto policy: AP without clients this long -> try the client network again
IDENT_REQ = {   # informational area for the identification modes (they have their own obstacle guard)
    "full": {"front": 1.50, "back": 0.60, "left": 0.50, "right": 0.50},
    "quick": {"front": 1.00, "back": 0.50, "left": 0.45, "right": 0.45},
}
IDENT_INFO = {
    "full": ("Повна ідентифікація", "Статика, 12 рівнів поворотів на місці ×2, вперед-назад, довгий заїзд. "
             "Дає мертві зони, підсилення, запізнення, вісь лідара.", 11),
    "quick": ("Швидка ідентифікація", "Скорочений набір того самого (перевірка після змін).", 2),
    "connection": ("Лише зв'язок", "Ровер НЕ рухається: протокол ESP32, IMU, LiDAR, статика.", 1),
}
MODEL_KEYS = ("k_delta", "line_k", "line_u0", "lidar_forward_deg", "spin_table")
OLED_REFRESH_S = 3.0


# ============================================================================
#  Config (persistent PIN, last good ports, start counter)
# ============================================================================
def load_conf():
    try:
        return json.loads((CONF_DIR / "config.json").read_text(encoding="utf-8"))
    except Exception:
        return {}


def save_conf(d):
    try:
        CONF_DIR.mkdir(parents=True, exist_ok=True)
        tmp = CONF_DIR / "config.json.tmp"
        tmp.write_text(json.dumps(d, ensure_ascii=False, indent=1), encoding="utf-8")
        os.replace(tmp, CONF_DIR / "config.json")
    except Exception:
        pass


# ============================================================================
#  System info
# ============================================================================
def _run(cmd, timeout=3.0):
    try:
        return subprocess.run(cmd, capture_output=True, text=True, timeout=timeout).stdout
    except Exception:
        return ""


def _run_full(cmd, timeout=10.0):
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
        return r.returncode, (r.stdout or "") + (r.stderr or "")
    except Exception as e:
        return -1, repr(e)


def get_ip():
    out = _run(["ip", "-4", "-o", "addr", "show"])
    addrs = {}
    for line in out.splitlines():
        m = re.match(r"\d+:\s+(\S+)\s+inet\s+(\d+\.\d+\.\d+\.\d+)/", line)
        if m and m.group(1) != "lo":
            addrs[m.group(1)] = m.group(2)
    for pref in ("wlan0", "eth0"):
        if pref in addrs:
            return addrs[pref], pref
    if addrs:
        k = sorted(addrs)[0]
        return addrs[k], k
    return None, None


def get_wifi():
    info = {"ssid": None, "signal_dbm": None, "power_save": None}
    out = _run(["iw", "dev", "wlan0", "link"])
    m = re.search(r"SSID:\s*(.+)", out)
    if m:
        info["ssid"] = m.group(1).strip()
    m = re.search(r"signal:\s*(-?\d+)", out)
    if m:
        info["signal_dbm"] = int(m.group(1))
    if not info["ssid"]:
        s = _run(["iwgetid", "-r"]).strip()
        info["ssid"] = s or None
    ps = _run(["iw", "dev", "wlan0", "get", "power_save"])
    m = re.search(r"Power save:\s*(\w+)", ps)
    if m:
        info["power_save"] = m.group(1)
    return info


def get_power():
    """Raspberry Pi under-voltage/throttling flags (vcgencmd get_throttled)."""
    out = _run(["vcgencmd", "get_throttled"])
    m = re.search(r"0x([0-9a-fA-F]+)", out)
    if not m:
        return None
    v = int(m.group(1), 16)
    return {"raw": "0x%X" % v, "undervolt_now": bool(v & 0x1), "throttled_now": bool(v & 0x4),
            "undervolt_since_boot": bool(v & 0x10000), "throttled_since_boot": bool(v & 0x40000)}


def has_networkmanager():
    rc, out = _run_full(["systemctl", "is-active", "NetworkManager"], 3)
    return out.strip() == "active"


# ============================================================================
#  Web UI adapter for the test Runner
# ============================================================================
class WebUI:
    def __init__(self, ctl):
        self.ctl = ctl

    def say(self, msg=""):
        self.ctl.log_line(msg)

    def _wait_answer(self, pending, allowed):
        c = self.ctl
        c.answer = None
        c.answer_ev.clear()
        c.pending = pending
        try:
            while True:
                if c.stop_flag:
                    raise core.Abort("СТОП із веб-сторінки")
                if c.answer_ev.wait(0.1):
                    a = c.answer
                    c.answer_ev.clear()
                    if a in allowed:
                        return a
        finally:
            c.pending = None

    def autonomous(self):
        return bool((self.ctl.test_opts or {}).get("autonomous"))

    def ask(self, stage, prompt):
        if self.autonomous():
            if stage in ("relocate", "mark"):          # needs a person: in the autonomous mode the test ends here
                self.ctl.log_line("→ %s: автономний режим — людини немає, етап пропущено" % core.STAGE_NAMES.get(stage, stage))
                return False
            self.ctl.log_line("→ %s: почато автоматично (автономний режим)" % core.STAGE_NAMES.get(stage, stage))
            return True
        a = self._wait_answer({"kind": "stage", "stage": stage, "title": core.STAGE_NAMES.get(stage, stage),
                               "prompt": prompt, "id": "%s-%d" % (stage, int(time.time() * 1000))}, ("go", "skip"))
        self.ctl.log_line("→ %s: %s" % (core.STAGE_NAMES.get(stage, stage), "почато" if a == "go" else "пропущено"))
        return a == "go"

    def progress(self, **kw):
        self.ctl.progress = kw

    def check(self):
        if self.ctl.stop_flag:
            raise core.Abort("СТОП із веб-сторінки")

    def link_ok(self):
        # autonomous mode: the browser may go away; the obstacle guard, tilt, battery and ESP32 checks still apply
        return self.autonomous() or self.ctl.link_ok()

    def wait_resume(self, reason):
        self.ctl.paused = reason
        try:
            a = self._wait_answer({"kind": "resume", "title": "Пауза", "prompt": reason,
                                   "id": "resume-%d" % int(time.time() * 1000)}, ("resume", "finish"))
        finally:
            self.ctl.paused = None
        if a == "finish":
            raise core.Abort("тест завершено користувачем після паузи")
        t_end = time.monotonic() + 5.0
        while not self.ctl.link_ok():
            if self.ctl.stop_flag or time.monotonic() > t_end:
                raise core.Abort("зв'язок з браузером не відновився")
            time.sleep(0.1)


# ============================================================================
#  Controller
# ============================================================================
class Controller:
    def __init__(self, args):
        self.args = args
        self.conf = load_conf()
        self.conf["starts"] = int(self.conf.get("starts", 0)) + 1
        pin = args.pin or self.conf.get("pin")
        if not pin or not str(pin).isdigit():
            pin = "%04d" % random.randint(0, 9999)
        self.pin = str(pin)
        self.conf["pin"] = self.pin
        save_conf(self.conf)
        self.port = args.port
        self.started = time.time()
        self.mcu = None
        self.lidar = None
        self.lidar_info = None
        self.emu = None
        self.dev_lock = threading.RLock()
        self.dev_status = "запуск: пошук ESP32 і LiDAR..."
        self.connecting = False
        self.released = False
        self.logs = deque(maxlen=500)
        self.log_seq = 0
        self.errors = deque(maxlen=20)
        self._err_last = {}
        self.test_thread = None
        self.test_running = False
        self.stop_flag = False
        self.pending = None
        self.paused = None
        self.answer = None
        self.answer_ev = threading.Event()
        self.progress = {}
        self.test_started = None
        self.test_opts = None
        self.last_result = None
        self.last_hb = 0.0
        self.jog = {"L": 0.0, "R": 0.0, "t": 0.0}
        self.jog_info = ""
        self.jog_active = False
        self.jog_guard = None
        self.net = {"ip": None, "iface": None, "ssid": None, "signal_dbm": None, "power_save": None}
        self.power = None
        self.no_ip_since = None
        self.last_wifi_kick = 0.0
        self.wifi_kicks = 0
        self.oled_last = None
        self.oled_last_t = 0.0
        self.oled_boot_seen = None
        self.lidar_try_t = 0.0
        self.lidar_busy = False
        self.lidar_check = {"running": False, "report": None, "t": None}
        self.update = {"running": False, "log": [], "result": None}
        self.console = net.Console(HERE)
        self.learn = {"running": False, "log": [], "progress": 0.0, "msg": "", "result": None, "err": None, "proc": None}
        self.paper_job = {}
        self.suite = {"running": False, "steps": []}
        self.reanalysis = {}
        self.bg = {"queue": [], "current": None, "done": []}
        self.drive = rd.DriveController(self)
        self.drive.configure(self.conf.get("drive") or {})
        self.odom = rd.LiveOdom(self)
        self.explorer = rd.Explorer(self)
        self.nav = rd.Navigator(self)
        self.freedrive = ro.FreeDriveLearner(self, RESULTS)
        try:
            self.drive.set_models(self.learned_models())
            self._select_best_model()
        except Exception as e:
            self.error("models", e)
        self.wifi_policy = self.conf.get("wifi_policy") if self.conf.get("wifi_policy") in net.POLICIES else "auto"
        self.wifi_profile = self.conf.get("wifi_profile") or WIFI_PROFILE
        self.wifi_ssid = self.conf.get("wifi_ssid") or WIFI_SSID
        self.wifi_busy = None             # text of the running Wi-Fi action
        self.wifi_msg = ""
        self.ap_on = False
        self.ap_since = None
        self.ap_idle_since = None
        self.ap_clients = 0
        self.case_checked = False
        self.space_cache = (0.0, None)
        self.bad_pin = {}                 # ip -> [count, first_t, blocked_until]
        self.running = True
        RESULTS.mkdir(parents=True, exist_ok=True)
        if not args.demo:
            threading.Thread(target=self._powersave_off, daemon=True).start()
            threading.Thread(target=self._wifi_init, daemon=True).start()
        for name, step, period in (("devices", self._devices_step, lambda: 2.0 if self.mcu else 3.0),
                                   ("network", self._net_step, lambda: 3.0),
                                   ("oled", self._oled_step, lambda: 0.5),
                                   ("drive", self.drive.step, lambda: 0.02)):
            threading.Thread(target=self._loop, args=(name, step, period), daemon=True).start()

    # infrastructure ---------------------------------------------------------
    def _loop(self, name, step, period):
        """Background loop that never dies: errors are logged and the loop continues."""
        while self.running:
            try:
                step()
            except Exception as e:
                self.error(name, e)
                time.sleep(1.0)
            time.sleep(period())

    def error(self, where, e):
        key = "%s:%s" % (where, type(e).__name__)
        t = time.monotonic()
        if t - self._err_last.get(key, 0) > 30:
            self._err_last[key] = t
            self.errors.append({"t": time.strftime("%H:%M:%S"), "where": where, "err": repr(e)[:300]})
            self.log_line("! помилка [%s]: %r" % (where, e))
            print(traceback.format_exc(), flush=True)

    def log_line(self, msg):
        for line in str(msg).splitlines() or [""]:
            self.log_seq += 1
            self.logs.append((self.log_seq, time.strftime("%H:%M:%S"), line))
            print(line, flush=True)

    def busy(self):
        """A test, a test series or learning is running: keep the network as it is."""
        return self.test_running or self.suite.get("running") or self.learn.get("running")

    # link watchdog ------------------------------------------------------------
    def heartbeat(self):
        self.last_hb = time.monotonic()

    def link_ok(self):
        return time.monotonic() - self.last_hb < LINK_TIMEOUT_S

    # devices --------------------------------------------------------------------
    def _devices_step(self):
        if self.released or self.test_running or self.connecting:
            return
        m = self.mcu
        if m is None:
            self.connect_async()
            return
        if self.lidar is None and not self.lidar_busy and time.monotonic() - self.lidar_try_t > 10.0:
            self.lidar_try_t = time.monotonic()
            threading.Thread(target=self._lidar_retry, daemon=True).start()
        age = m.rx_age()
        if not m.dead and age is not None and age > 2.5:
            m.send({"T": 131, "cmd": 1})      # ESP32 may have rebooted and lost the stream setting
            m.send({"T": 130})
        if not m.dead and age is not None and age > 10.0:
            self.log_line("! ESP32 мовчить >10 с — перепідключаю")
            with self.dev_lock:
                self._disconnect()

    def connect_async(self):
        if self.connecting:
            return
        self.connecting = True

        def work():
            try:
                with self.dev_lock:
                    if self.mcu is None:
                        self._connect()
            except Exception as e:
                self.error("connect", e)
                self.dev_status = "помилка підключення: %r" % e
            finally:
                self.connecting = False
        threading.Thread(target=work, daemon=True).start()

    def _connect(self):
        if self.args.demo:
            if self.emu is None:
                import rover_emu
                self.emu = rover_emu.start()
            mcu_port, lidar_port = self.emu.mcu_path, self.emu.lidar_path
            info = core.probe_lidar(lidar_port)
            if not info:
                lidar_port = None          # like real hardware: not answering -> retry later
        else:
            procs = core.other_rover_processes()
            if procs:
                self.dev_status = "порти зайняті іншою програмою: %s" % "; ".join(c[:70] for _, c in procs)
                return
            mcu_port, lidar_port, info = self._find_ports()
        if not mcu_port:
            self.dev_status = "ESP32 не знайдено (USB-кабель? батарея ввімкнена?) — повтор кожні 3 с"
            return
        self.dev_status = "відкриваю ESP32 %s..." % mcu_port
        m = core.Mcu(mcu_port)
        # wait for the first data (ESP32 may be rebooting after the port was opened)
        t_end = time.monotonic() + 4.0
        next_req = 0.0
        while time.monotonic() < t_end and m.rx_age() is None:
            if time.monotonic() >= next_req:
                m.send({"T": 131, "cmd": 1})
                m.send({"T": 130})
                next_req = time.monotonic() + 1.0
            time.sleep(0.05)
        self.mcu = m
        self.oled_last = None              # force immediate OLED write
        self._oled_step()
        self.lidar_info = info
        if lidar_port:
            try:
                self.lidar = core.Lidar(lidar_port)
                self.jog_guard = core.Guard(self.lidar, stop_m=0.30)
            except Exception as e:
                self.lidar = None
                self.log_line("! LiDAR не відкрився: %s" % e)
        if not self.args.demo:
            self.conf["mcu_port"] = mcu_port
            if lidar_port:
                self.conf["lidar_port"] = lidar_port
            save_conf(self.conf)
        self.dev_status = "ok" if m.rx_age() is not None else "ESP32 відкрито, але він не надсилає даних"
        self.log_line("Пристрої: ESP32 %s, LiDAR %s" % (mcu_port, lidar_port or "не знайдено"))

    def _find_ports(self):
        """Fast path: last good ports first (quick OLED after boot); full scan only if they fail."""
        mp = self.args.mcu_port or self.conf.get("mcu_port")
        lp = self.args.lidar_port or self.conf.get("lidar_port")
        info = None
        if lp and os.path.exists(lp):
            info = core.probe_lidar(lp)
        if not info:
            lp = None
        if mp and os.path.exists(mp) and (not lp or os.path.realpath(mp) != os.path.realpath(lp)):
            self.dev_status = "перевіряю ESP32 на %s..." % mp
            if not core.probe_mcu(mp, timeout=2.5):
                mp = None
        else:
            mp = None
        if mp and (lp or not self.conf.get("lidar_port")):
            return mp, lp, info
        self.dev_status = "сканую USB-порти..."
        return core.detect_ports(mp, lp, lambda msg: None)

    def _disconnect(self):
        if self.mcu:
            try:
                self.mcu.close()
            except Exception:
                pass
        if self.lidar:
            try:
                self.lidar.close()
            except Exception:
                pass
        self.mcu = None
        self.lidar = None
        self.jog_guard = None

    def _open_lidar(self, path):
        lid = core.Lidar(path)
        self.lidar = lid
        self.jog_guard = core.Guard(lid, stop_m=0.30)
        if not self.args.demo:
            self.conf["lidar_port"] = path
            save_conf(self.conf)
        self.log_line("LiDAR підключено: %s %s" % (path, lid.info or ""))

    def _lidar_retry(self):
        """LiDAR was not found / not opened: look for it again (ESP32 port excluded)."""
        if self.lidar_busy or self.test_running or self.released:
            return
        self.lidar_busy = True
        try:
            with self.dev_lock:
                if self.lidar is not None or self.mcu is None:
                    return
                if self.args.demo and self.emu:
                    cands = [self.emu.lidar_path]
                else:
                    cands = [c for c in ([self.conf.get("lidar_port")] if self.conf.get("lidar_port") else []) + core.list_candidates()
                             if c and os.path.exists(c) and os.path.realpath(c) != os.path.realpath(self.mcu.path)]
                for c in dict.fromkeys(cands):
                    info = core.probe_lidar(c)
                    if info:
                        self.lidar_info = info
                        self._open_lidar(c)
                        return
                self.dev_status = "LiDAR не відповідає (повтор кожні 10 с). Натисніть «Перевірити LiDAR» для деталей."
        except Exception as e:
            self.error("lidar_retry", e)
        finally:
            self.lidar_busy = False

    def start_lidar_check(self):
        if self.test_running:
            return False, "під час тесту перевірка недоступна"
        if self.lidar_check["running"]:
            return False, "перевірка вже триває"
        self.lidar_check = {"running": True, "report": "Перевірка триває (до ~30 с)...", "t": time.strftime("%H:%M:%S")}

        def work():
            self.lidar_busy = True
            report = ""
            try:
                with self.dev_lock:
                    old = self.lidar.path if self.lidar else None
                    if self.lidar:
                        self.lidar.close()
                        self.lidar = None
                        self.jog_guard = None
                        time.sleep(0.5)
                    paths = None
                    if self.args.demo and self.emu:
                        paths = [self.emu.lidar_path]
                    elif old:
                        paths = [old] + [c for c in core.list_candidates() if os.path.realpath(c) != os.path.realpath(old)]
                    exclude = [self.mcu.path] if self.mcu else []
                    found, report = core.lidar_selftest(paths, exclude, say=lambda m: None)
                    target = found or old
                    if target:
                        try:
                            self._open_lidar(target)
                        except Exception as e:
                            report += "\n! не вдалося знову відкрити LiDAR: %r" % e
            except Exception as e:
                report += "\n! помилка перевірки: %r" % e
                self.error("lidar_check", e)
            finally:
                self.lidar_busy = False
                self.lidar_check = {"running": False, "report": report, "t": time.strftime("%H:%M:%S")}
                try:
                    (RESULTS / ("lidar_check_%s.txt" % time.strftime("%Y%m%d_%H%M%S"))).write_text(report, encoding="utf-8")
                except Exception:
                    pass
        threading.Thread(target=work, daemon=True).start()
        return True, ""

    # program update ------------------------------------------------------------
    def do_update(self, data):
        if self.test_running:
            return False, "спершу зупиніть тест", []
        if self.update.get("running"):
            return False, "оновлення вже триває", []
        self.update = {"running": True, "log": [], "result": None, "t": time.strftime("%H:%M:%S")}
        log = self.update["log"]

        def L(msg):
            log.append(msg)
            self.log_line("Оновлення: " + msg.splitlines()[0] if msg else "")

        staging = HERE / ".update_staging"
        try:
            zf, root, members = upd.inspect_zip(data)
            L("архів прийнято: %d файлів (%s)" % (len(members), root or "без папки"))
            upd.stage(zf, members, staging)
            old_ver, new_ver = core.VERSION, upd.read_version(staging / "rover_core.py")
            L("синтаксис усіх .py — ок; версія %s → %s" % (old_ver, new_ver))
            L("пробний запуск нової версії в демо-режимі (емулятор, мотори не рухаються)...")
            ok, why, tail, dt = upd.trial_run(staging, new_ver)
            if not ok:
                raise upd.UpdateError("пробний запуск не вдався: %s%s" % (why, ("\n--- журнал нової версії ---\n" + tail) if tail else ""))
            L("пробний запуск успішний (%.0f с): сторінка нової версії відповідає" % dt)
            svc_changed = False
            try:
                svc_changed = (HERE / "install_service.sh").read_bytes() != (staging / "install_service.sh").read_bytes()
            except Exception:
                pass
            b = upd.backup(HERE, old_ver)
            L("резервна копія поточної версії: backups/%s" % b.name)
            changed = upd.install_from(staging, HERE)
            L("замінено файлів: %d (%s)" % (len(changed), ", ".join(changed[:12]) + ("…" if len(changed) > 12 else "")))
            upd.write_marker(CONF_DIR, {"from": old_ver, "to": new_ver, "backup": str(b), "attempts": 0, "t": time.time()})
            if svc_changed:
                L("! У новій версії змінився install_service.sh — один раз: «Консоль → Застосувати системні налаштування» (або по SSH: sudo ./install_service.sh)")
            L("перезапуск програми...")
            self.update["result"] = {"ok": True, "from": old_ver, "to": new_ver, "service_script_changed": svc_changed}
            threading.Thread(target=restart_program, args=(1.2,), daemon=True).start()
            return True, "", list(log)
        except upd.UpdateError as e:
            L("✖ " + str(e))
            self.update["result"] = {"ok": False, "err": str(e).splitlines()[0]}
            return False, str(e).splitlines()[0], list(log)
        except Exception as e:
            self.error("update", e)
            L("✖ внутрішня помилка: %r" % e)
            self.update["result"] = {"ok": False, "err": repr(e)}
            return False, repr(e), list(log)
        finally:
            self.update["running"] = False
            shutil.rmtree(staging, ignore_errors=True)

    def rollback(self, name):
        if self.test_running or self.update.get("running"):
            return False, "спершу зупиніть тест / дочекайтеся оновлення"
        names = upd.list_backups(HERE)
        if name not in names:
            return False, "немає такої резервної копії"
        src = HERE / "backups" / name
        if not (src / "rover_web.py").exists():
            return False, "резервна копія неповна"
        cur = upd.backup(HERE, core.VERSION + "_before_rollback")
        changed = upd.install_from(src, HERE)
        self.log_line("Відкат до %s (замінено %d файлів; поточну версію збережено як %s)" % (name, len(changed), cur.name))
        upd.confirm(CONF_DIR)
        threading.Thread(target=restart_program, args=(1.2,), daemon=True).start()
        return True, ""

    def release(self):
        if self.test_running:
            return False, "спершу зупиніть тест"
        with self.dev_lock:
            self.released = True
            if self.mcu:
                try:
                    self.mcu.oled(["Rover Test", "porty zvilneno", "dlya app.py", ""])
                except Exception:
                    pass
            self._disconnect()
        self.dev_status = "порти звільнено (можна запускати app.py)"
        self.log_line("Порти звільнено")
        return True, ""

    def reconnect(self):
        if self.test_running:
            return False, "тест виконується"
        self.released = False
        with self.dev_lock:
            self._disconnect()
        self.dev_status = "перепідключення..."
        self.connect_async()
        return True, ""

    # network / power -------------------------------------------------------
    def _powersave_off(self):
        rc, out = _run_full(["sudo", "-n", "/usr/sbin/iw", "dev", "wlan0", "set", "power_save", "off"], 5)
        if rc != 0:
            rc, out = _run_full(["sudo", "-n", "iw", "dev", "wlan0", "set", "power_save", "off"], 5)

    def _net_step(self):
        ip, iface = get_ip()
        w = get_wifi() if not self.args.demo else {"ssid": "demo", "signal_dbm": None, "power_save": None}
        if self.args.demo and not ip:
            ip, iface = "127.0.0.1", "lo"
        old = self.net.get("ip")
        if not self.args.demo:
            self.ap_on = (ip == net.AP_IP) or (iface == "wlan0" and ip and ip.startswith("10.42.") and net.ap_active())
        self.net = {"ip": ip, "iface": iface, **w, "ap": self.ap_on, "policy": self.wifi_policy}
        if ip != old:
            self.log_line("Мережа: %s" % (("IP %s (%s, %s)" % (ip, iface, "точка доступу " + net.AP_SSID if self.ap_on
                                                                else (w.get("ssid") or "-"))) if ip else "немає IP — Wi-Fi втрачено"))
            self.oled_last = None
        self.power = None if self.args.demo else get_power()
        if self.args.demo or self.wifi_busy:
            return
        t = time.monotonic()
        pol = self.wifi_policy
        # ---- own access point is up
        if self.ap_on:
            self.no_ip_since = None
            if self.ap_since is None:
                self.ap_since = t
            self.ap_clients = net.ap_stations()
            if pol == "client":
                self._wifi_async("перехід на мережу %s" % self.wifi_ssid, self._go_client)
            elif pol == "auto":
                if self.ap_clients:
                    self.ap_idle_since = None
                elif self.ap_idle_since is None:
                    self.ap_idle_since = t
                elif t - self.ap_idle_since > AP_IDLE_RETRY_S and not self.busy():
                    self.ap_idle_since = None
                    self._wifi_async("перевірка мережі %s (до точки ніхто не підключений)" % self.wifi_ssid,
                                     self._try_client_then_ap)
            return
        self.ap_since = None
        if iface == "wlan0" and ip:
            self.no_ip_since = None
            if pol == "ap" and not self.busy():
                self._wifi_async("запуск точки доступу " + net.AP_SSID, self._go_ap)
            return
        # ---- no IP on wlan0
        if self.no_ip_since is None:
            self.no_ip_since = t
        lost = t - self.no_ip_since
        if pol == "ap":
            if t - self.last_wifi_kick > 30:
                self.last_wifi_kick = t
                self._wifi_async("запуск точки доступу " + net.AP_SSID, self._go_ap)
            return
        if pol == "auto" and lost > AUTO_AP_AFTER_S and self.wifi_kicks >= 1:
            self.log_line("Wi-Fi: немає мережі %s >%.0f с — вмикаю власну точку %s (пароль %s), адреса http://%s:%d" % (
                self.wifi_ssid, AUTO_AP_AFTER_S, net.AP_SSID, net.AP_PASS, net.AP_IP, self.port))
            self.last_wifi_kick = t
            self._wifi_async("запуск точки доступу " + net.AP_SSID, self._go_ap)
            return
        if lost > 20 and t - self.last_wifi_kick > 30:
            self.last_wifi_kick = t
            self.wifi_kicks += 1
            self._wifi_async("підключення до %s" % self.wifi_ssid, self._wifi_kick)

    def _wifi_init(self):
        """At start: take the real SSID from the NetworkManager profile and fix the letter case if needed."""
        time.sleep(4.0)
        if not has_networkmanager():
            return
        ss = net.profile_ssid(self.wifi_profile)
        if ss and not self.conf.get("wifi_ssid"):
            self.wifi_ssid = ss
        if not self.ap_on:
            self.case_checked = True
            real = net.fix_ssid_case(self.wifi_profile, log=self.log_line)
            if real:
                self.wifi_ssid = real
                self.conf["wifi_ssid"] = real
                save_conf(self.conf)
                if not self.net.get("ip"):
                    self.last_wifi_kick = 0.0
                    self.no_ip_since = time.monotonic() - 21

    def _wifi_async(self, what, fn, *a):
        if self.wifi_busy:
            return False
        self.wifi_busy = what

        def work():
            try:
                fn(*a)
            except Exception as e:
                self.error("wifi", e)
            finally:
                self.wifi_busy = None
                self.oled_last = None
        threading.Thread(target=work, daemon=True).start()
        return True

    def _wifi_kick(self):
        if not has_networkmanager():
            _run_full(["sudo", "-n", "/usr/sbin/wpa_cli", "-i", "wlan0", "reconfigure"], 10)
            return
        if not self.case_checked:
            self.case_checked = True
            real = net.fix_ssid_case(self.wifi_profile, log=self.log_line)
            if real:
                self.wifi_ssid = real
        self.log_line("Wi-Fi: немає IP >20 с — підключаюся до %s (профіль %s, спроба %d)" % (
            self.wifi_ssid, self.wifi_profile, self.wifi_kicks))
        rc, out = net.client_up(self.wifi_profile)
        self.wifi_msg = "підключено" if rc == 0 else "не вдалося: %s" % out.strip()[:200]
        self.log_line("Wi-Fi: " + self.wifi_msg)
        self._powersave_off()

    def _go_ap(self, password=None):
        rc, out = net.ap_up(password)
        self.wifi_msg = ("точка доступу %s увімкнена: пароль %s, адреса http://%s:%d" % (
            net.AP_SSID, net.AP_PASS, net.AP_IP, self.port)) if rc == 0 else "точка доступу НЕ запустилася: " + out[:200]
        self.log_line("Wi-Fi: " + self.wifi_msg)
        return rc == 0

    def _go_client(self, password=None):
        if net.ap_active():
            net.ap_down(password)
        rc, out = net.client_up(self.wifi_profile, password)
        self.wifi_msg = ("підключено до %s" % self.wifi_ssid) if rc == 0 else "не вдалося підключитися: " + out[:200]
        self.log_line("Wi-Fi: " + self.wifi_msg)
        if rc != 0 and self.wifi_policy != "client":
            self._go_ap(password)
        return rc == 0

    def _try_client_then_ap(self):
        self.log_line("Wi-Fi: до точки доступу ніхто не підключений %.0f хв — пробую мережу %s" % (
            AP_IDLE_RETRY_S / 60, self.wifi_ssid))
        self._go_client()

    def wifi_action(self, b):
        """Page actions: policy / client settings / switch now / scan."""
        act = b.get("action")
        pw = str(b.get("sudo_password") or "") or None
        if act == "scan":
            if self.args.demo:
                return True, {"nets": [{"ssid": "OBP", "signal": 78, "security": "WPA2", "chan": "6", "in_use": True},
                                       {"ssid": "Neighbour", "signal": 40, "security": "WPA2", "chan": "11", "in_use": False}],
                              "profiles": [{"name": "obp", "ssid": "OBP", "mode": "infrastructure", "autoconnect": "yes"}]}
            nets, err = net.scan(True)
            return True, {"nets": nets[:25], "err": err, "profiles": net.wifi_profiles()}
        if self.test_running:
            return False, "під час тесту мережу не змінюю"
        if act == "policy":
            v = b.get("value")
            if v not in net.POLICIES:
                return False, "невідомий режим"
            self.wifi_policy = v
            self.conf["wifi_policy"] = v
            save_conf(self.conf)
            self.log_line("Wi-Fi: режим «%s»" % {"auto": "авто", "client": "лише мережа", "ap": "лише точка доступу"}[v])
            self.last_wifi_kick = 0.0
            if self.args.demo:
                return True, "демо: режим збережено, мережа не змінюється"
            if v == "ap" and not self.ap_on:
                self._wifi_async("запуск точки доступу", self._go_ap, pw)
            elif v == "client" and self.ap_on:
                self._wifi_async("перехід на мережу", self._go_client, pw)
            return True, ""
        if act == "client":
            ssid = str(b.get("ssid") or "").strip()
            psk = str(b.get("psk") or "")
            if not ssid or len(ssid) > 32:
                return False, "SSID 1–32 символи (великі/малі літери мають значення!)"
            if psk and not (8 <= len(psk) <= 63):
                return False, "пароль Wi-Fi — 8…63 символи"
            self.wifi_ssid = ssid
            self.conf["wifi_ssid"] = ssid
            self.conf["wifi_profile"] = self.wifi_profile
            save_conf(self.conf)
            if self.args.demo:
                return True, "демо: збережено SSID %s" % ssid
            rc, out = net.set_client(self.wifi_profile, ssid, psk, pw)
            if rc != 0:
                return False, "профіль не змінено: %s" % out[:200]
            self.log_line("Wi-Fi: профіль %s → SSID «%s»%s" % (self.wifi_profile, ssid, ", пароль змінено" if psk else ""))
            if b.get("connect"):
                self._wifi_async("підключення до %s" % ssid, self._go_client, pw)
            return True, ""
        if act in ("ap_now", "client_now"):
            if self.args.demo:
                return True, "демо: перемикання імітовано"
            if act == "ap_now":
                ok = self._wifi_async("запуск точки доступу", self._go_ap, pw)
            else:
                ok = self._wifi_async("підключення до %s" % self.wifi_ssid, self._go_client, pw)
            return (True, "") if ok else (False, "уже виконується: %s" % self.wifi_busy)
        return False, "невідома дія"

    def wifi_state(self):
        return {"policy": self.wifi_policy, "ssid": self.wifi_ssid, "profile": self.wifi_profile,
                "ap": self.ap_on, "ap_ssid": net.AP_SSID, "ap_pass": net.AP_PASS, "ap_ip": net.AP_IP,
                "ap_clients": self.ap_clients, "busy": self.wifi_busy, "msg": self.wifi_msg,
                "no_ip_s": round(time.monotonic() - self.no_ip_since) if self.no_ip_since else None}

    # console ------------------------------------------------------------------
    def shell_start(self, b):
        if self.test_running:
            return False, "під час тесту консоль вимкнена (СТОП або дочекайтеся кінця)"
        cmd = str(b.get("cmd") or "")
        if b.get("preset") == "install":
            cmd = net.install_cmd(HERE)
        self.log_line("Консоль: $ %s" % cmd[:200])
        return self.console.start(cmd, str(b.get("sudo_password") or "") or None, b.get("timeout") or 60)

    # prediction models (rover_learn.py in a separate process: heavy CPU must not disturb the 50 Hz control) ---
    def dataset_runs(self, surface=None):
        """Dataset results (cached 10 s); with surface: only those recorded on that floor."""
        t, cache = getattr(self, "_ds_cache", (0.0, None))
        if cache is None or time.monotonic() - t > 10:
            cache = []
            try:
                import rover_learn
                for d in rover_learn.find_dataset_runs(RESULTS):
                    try:
                        o = json.loads((d / "run_meta.json").read_text(encoding="utf-8")).get("options") or {}
                    except Exception:
                        o = {}
                    cache.append((d.name, o.get("surface") or ""))
            except Exception:
                cache = []
            self._ds_cache = (time.monotonic(), cache)
        if surface is None:
            return [n for n, _ in cache]
        return [n for n, sf in cache if self._skey(sf) == self._skey(surface)]

    def start_learn(self, kind="learn", bg=False, surface=None):
        if self.learn["running"]:
            return False, "навчання або дослідження вже триває"
        if self.test_running and not bg:
            return False, "дочекайтеся кінця тесту"
        if self.paper_job.get("running"):
            return False, "дочекайтеся кінця формування зведення"
        self._ds_cache = (0.0, None)
        surf = surface or self.surface()
        if not self.dataset_runs(surf):
            return False, "немає результатів тесту «Е. Датасет» на покритті «%s» — спершу виконайте його (2–3 рази)" % surf
        L = self.learn
        L.update({"running": True, "log": [], "progress": 0.0, "msg": "запуск", "result": None, "err": None,
                  "t0": time.time(), "surface": surf, "kind": kind})
        self.log_line("=== %s ===" % ("Дослідження моделей" if kind == "research" else "Навчання моделей прогнозу руху"))

        def work():
            try:
                cmd = [sys.executable, str(HERE / "rover_learn.py"), "--progress", "--surface", surf]
                if kind == "research":
                    cmd.append("--research")
                if hasattr(os, "nice"):
                    cmd = ["nice", "-n", "10"] + cmd
                env = dict(os.environ, OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1", MKL_NUM_THREADS="1")
                p = subprocess.Popen(cmd, cwd=str(HERE), stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                                     env=env)
                L["proc"] = p
                for line in p.stdout:
                    line = line.rstrip()
                    if line.startswith("@@P "):
                        try:
                            x, msg = line[4:].split(" ", 1)
                            L["progress"], L["msg"] = float(x), msg
                        except ValueError:
                            pass
                    elif line.startswith("@@ERR "):
                        L["err"] = line[6:]
                    elif line.startswith("@@DONE "):
                        L["result"] = line[7:]
                    else:
                        L["log"] = (L["log"] + [line])[-200:]
                p.wait()
                if L["result"] and kind == "learn":
                    self._after_learn(L["result"], surf)
                if p.returncode != 0 and not L["err"]:
                    L["err"] = "процес завершився з кодом %s: %s" % (p.returncode, " | ".join(L["log"][-3:]))
            except Exception as e:
                L["err"] = repr(e)
            finally:
                L["running"] = False
                L["proc"] = None
                self.log_line("Навчання моделей: %s" % (("готово, " + L["result"]) if L["result"] else ("помилка: %s" % L["err"])))
        threading.Thread(target=work, daemon=True).start()
        return True, ""

    def stop_learn(self):
        p = self.learn.get("proc")
        if p:
            p.terminate()
        return True, ""

    def learn_state(self):
        L = self.learn
        summ = None
        if L.get("result") and L.get("kind", "learn") == "learn":
            try:
                sj = json.loads((RESULTS / Path(L["result"]).stem / "summary.json").read_text(encoding="utf-8"))
                summ = {n: {"h5": (r.get("h5") or {}).get("pos_mean_m"), "h10": (r.get("h10") or {}).get("pos_mean_m"),
                            "h20": (r.get("h20") or {}).get("pos_mean_m"), "h50": (r.get("h50") or {}).get("pos_mean_m"),
                            "head20": (r.get("h20") or {}).get("head_mean_deg")}
                        for n, r in sj.get("test", {}).items()}
            except Exception:
                summ = None
        return {"running": L["running"], "progress": L["progress"], "msg": L["msg"], "log": L["log"][-12:],
                "result": L["result"], "err": L["err"], "summary": summ, "kind": L.get("kind", "learn"),
                "elapsed": round(time.time() - L.get("t0", time.time())) if L["running"] else None}

    # ---- article: coverage, tape measurements, summary, open data ------------------------------
    def paper_exclude(self):
        return set(self.conf.get("paper_exclude") or [])

    def set_paper_include(self, name, include):
        name = Path(str(name or "")).name
        if not name.endswith(".zip") or not (RESULTS / name).exists():
            return False, "немає такого результату"
        ex = self.paper_exclude()
        if include:
            ex.discard(name)
        else:
            ex.add(name)
        self.conf["paper_exclude"] = sorted(ex)
        save_conf(self.conf)
        self._cov_cache = None
        return True, ""

    def paper_info(self):
        t, cache = getattr(self, "_cov_cache", None) or (0.0, None)
        if cache is None or time.monotonic() - t > 4.0:
            try:
                cache = rp.coverage(RESULTS, self.paper_exclude(), self.surface(), self.surfaces())
                cache["export_mb"] = round(rp.export_size(RESULTS) / 1e6)
            except Exception as e:
                self.error("paper", e)
                cache = {"err": repr(e)}
            self._cov_cache = (time.monotonic(), cache)
        last = {}
        for kind in ("paper", "open_data", "research", "full_export"):
            z = sorted(RESULTS.glob("%s_*.zip" % kind))
            last[kind] = z[-1].name if z else None
        try:
            ps = rp.pack_state(RESULTS)
            last["pack"] = [n for n in (ps.get("last") or []) if (RESULTS / rp.PACK_DIR / n).exists()]
            last["pack_mb"] = round(sum((RESULTS / rp.PACK_DIR / n).stat().st_size for n in last["pack"]) / 1e6, 1)
            last["pack_since"] = ps.get("last_stamp")
        except Exception:
            last["pack"] = []
        return dict(cache, job=dict((k, v) for k, v in self.paper_job.items() if k != "thread"), last=last,
                    learn=self.learn_state(), offset_mm=self.conf.get("mark_offset_mm"), pairs=rt.MARK_PAIRS,
                    demo=bool(self.args.demo))

    def save_truth(self, b):
        try:
            res = rp.save_truth(RESULTS, b.get("name"), b)
        except (ValueError, OSError) as e:
            return False, str(e)
        try:
            self.conf["mark_offset_mm"] = float(str(b.get("offset_mm")).replace(",", "."))
            save_conf(self.conf)
        except (TypeError, ValueError):
            pass
        self._cov_cache = None
        self.log_line("Виміри рулеткою збережено: %s — %s" % (b.get("name"), res.get("short")))
        return True, res

    def truth_get(self, name):
        d = RESULTS / Path(Path(str(name or "")).name).stem
        S = rp._json(d / "summary.json") or {}
        return {"truth": rp._json(d / "truth.json"), "eval": rp.truth_eval_dir(d) if (d / "truth.json").exists() else None,
                "marks": [m.get("idx") for m in ((S.get("tests") or {}).get("marks") or []) if not m.get("skipped")
                          and m.get("static")]}

    def start_paper(self, kind):
        J = self.paper_job
        if J.get("running"):
            return False, "вже виконується"
        if self.test_running:
            return False, "дочекайтеся кінця тесту"
        if self.learn.get("running"):
            return False, "дочекайтеся кінця навчання моделей"
        if self.bg_busy():
            return False, "зачекайте: аналіз останніх тестів іде у фоні (%s)" % (self.bg.get("current") or "черга")
        J.clear()
        J.update({"running": True, "kind": kind, "msg": "формування...", "result": None, "err": None, "t0": time.time(),
                  "progress": 0.0})

        def work():
            try:
                if kind == "paper":
                    r = rp.build(RESULTS, exclude=self.paper_exclude(), surfaces_conf=self.surfaces(), log=self.log_line)
                elif kind in ("pack", "pack_new"):
                    J["msg"] = "пакування для аналізу (на Raspberry Pi кілька хвилин)..."
                    r = rp.export_pack(RESULTS, exclude=self.paper_exclude(), surfaces_conf=self.surfaces(),
                                       conf=self.conf, only_new=kind == "pack_new", log=self.log_line,
                                       progress=lambda f: J.update(progress=round(f, 2)))
                    J["parts"] = r["parts"]
                elif kind == "full":
                    J["msg"] = "пакування всіх даних (кілька хвилин)..."
                    r = rp.export_full(RESULTS, exclude=self.paper_exclude(), surfaces_conf=self.surfaces(), log=self.log_line)
                else:
                    r = rp.export_open(RESULTS, exclude=self.paper_exclude(), log=self.log_line)
                J["result"] = r["zip"]
                J["msg"] = "готово"
            except Exception as e:
                self.error("paper", e)
                J["err"] = str(e) if isinstance(e, (RuntimeError, ValueError, OSError)) else repr(e)
            finally:
                J["running"] = False
                self._cov_cache = None
        threading.Thread(target=work, daemon=True).start()
        return True, ""

    # model learned from finished tests -----------------------------------------
    # ---- re-analysis of a saved result (after a fix of the analysis, or when it failed on the Pi) ----
    def reanalyze(self, name):
        name = Path(str(name or "")).name
        d = RESULTS / Path(name).stem
        if not name.startswith("wave_rover_test_") or not (d / "run_meta.json").exists():
            return False, "немає такого результату тесту"
        if self.test_running or self.reanalysis.get("running"):
            return False, "зачекайте: виконується тест або інший аналіз"
        R = self.reanalysis
        R.clear()
        R.update({"running": True, "name": name, "msg": "аналіз...", "t0": time.time()})
        self.log_line("Повторний аналіз %s (на Raspberry Pi 1–3 хв)..." % name)

        def work():
            import rover_analysis
            try:
                S = rover_analysis.analyze(d, verbose=False)
                (d / "analysis_error.txt").unlink(missing_ok=True) if (d / "analysis_error.txt").exists() else None
                zp = RESULTS / name
                with zipfile.ZipFile(zp, "w", compression=zipfile.ZIP_DEFLATED) as z:
                    for f in sorted(d.iterdir()):
                        if f.is_file():
                            z.write(f, arcname="%s/%s" % (d.name, f.name))
                        elif f.is_dir():
                            for g in sorted(f.iterdir()):
                                z.write(g, arcname="%s/%s/%s" % (d.name, f.name, g.name))
                meta = json.loads((d / "run_meta.json").read_text(encoding="utf-8"))
                mode = (meta.get("options") or {}).get("mode")
                surf = (meta.get("options") or {}).get("surface")
                msg = "готово"
                if mode in ("full", "quick", "arcs", "heading") and surf:
                    if rp.skey(surf) == rp.skey(self.surface()):
                        self._learn_model({"summary": S, "zip": str(zp), "aborted": meta.get("aborted")}, mode)
                        msg = "готово; модель покриття «%s» оновлено з цього результату" % surf
                    else:
                        msg = "готово; щоб оновити модель покриття «%s», виберіть його і повторіть аналіз" % surf
                R["msg"] = msg
                self.log_line("Повторний аналіз %s: %s" % (name, msg))
            except Exception as e:
                self.error("reanalysis", e)
                R["msg"] = "помилка: %r" % e
            finally:
                R["running"] = False
                self._cov_cache = None
        threading.Thread(target=work, daemon=True).start()
        return True, ""

    # ---- v2.10.3: runs recorded under a wrong surface name -------------------------------------
    RELABEL_PREFIX = ("wave_rover_test_", "freedrive_")

    def relabel_list(self):
        """Test runs and free-driving records with their surface (newest first) for the «wrong surface» tool."""
        out = []
        for d in sorted([d for d in RESULTS.iterdir() if d.is_dir() and d.name.startswith(self.RELABEL_PREFIX)],
                        key=lambda d: d.name, reverse=True)[:120]:
            try:
                meta = json.loads((d / "run_meta.json").read_text(encoding="utf-8"))
            except (OSError, ValueError):
                continue
            o = meta.get("options") or {}
            out.append({"name": d.name, "mode": o.get("mode") or ("freedrive" if d.name.startswith("freedrive_") else "?"),
                        "surface": o.get("surface") or "", "time": o.get("phone_time") or meta.get("started") or d.name,
                        "short": bool(o.get("short")), "fast": bool(o.get("fast")), "aborted": bool(meta.get("aborted")),
                        "series": o.get("series"), "relabeled": bool(meta.get("surface_relabel"))})
        return out

    def relabel_runs(self, names, surface):
        """Move runs to another surface: run_meta (folder and ZIP), quality checks, the identified model of both
        surfaces (rebuilt from their own runs), learned models that used the moved runs (re-trained)."""
        if self.test_running or self.suite.get("running"):
            return False, "дочекайтеся кінця тесту / набору"
        if self.learn["running"] or self.paper_job.get("running") or self.bg_busy():
            return False, "дочекайтеся кінця навчання / зведення / фонового аналізу"
        if getattr(self, "relabel", {}).get("running"):
            return False, "перенесення вже триває"
        new = " ".join(str(surface or "").split()).strip()[:40]
        if not new:
            return False, "вкажіть покриття"
        names = [Path(str(n)).name.replace(".zip", "") for n in (names or [])]
        dirs = [RESULTS / n for n in names if n.startswith(self.RELABEL_PREFIX) and (RESULTS / n / "run_meta.json").exists()]
        if not dirs:
            return False, "не вибрано жодного прогону"
        R = self.relabel = {"running": True, "msg": "перенесення %d прогонів..." % len(dirs), "log": []}

        def say(m):
            R["log"] = (R["log"] + [m])[-40:]
            R["msg"] = m
            self.log_line("Покриття: " + m)

        def work():
            import rover_paper as rpp
            try:
                self.surf_entry(new)
                moved, touched = {}, set()
                for d in dirs:
                    meta = json.loads((d / "run_meta.json").read_text(encoding="utf-8"))
                    o = meta.setdefault("options", {})
                    old = o.get("surface") or ""
                    if self._skey(old) == self._skey(new):
                        continue
                    o["surface"] = new
                    meta.setdefault("surface_relabel", []).append({"from": old, "to": new, "at": time.strftime("%Y-%m-%d %H:%M:%S")})
                    self._write_meta(d, meta)
                    moved[d.name] = old
                    touched.update({self._skey(old), self._skey(new)})
                if not moved:
                    say("усі вибрані прогони вже мають покриття «%s»" % new)
                    return
                say("перенесено %d: %s" % (len(moved), ", ".join("%s (було «%s»)" % (n, o) for n, o in sorted(moved.items()))))
                # model-dependent checks: which surface the model of every later run came from
                src_moved = {n for n in moved}
                for d in [d for d in RESULTS.iterdir() if d.is_dir() and d.name.startswith("wave_rover_test_")]:
                    try:
                        meta = json.loads((d / "run_meta.json").read_text(encoding="utf-8"))
                    except (OSError, ValueError):
                        continue
                    o = meta.get("options") or {}
                    src = Path(o.get("model_src") or "").stem
                    chg = False
                    if src in src_moved and self._skey(o.get("model_src_surface")) != self._skey(new):
                        o["model_src_surface"] = new
                        chg = True
                    if chg:
                        self._write_meta(d, meta)
                    if (chg or d.name in moved or self._skey(o.get("surface")) in touched) and (d / "quality.json").exists():
                        rpp.write_quality(d)      # model checks compare with the surface's own identification
                # identified model of every touched surface: replayed from its own runs
                for k in sorted(touched):
                    name = (self.surfaces().get(k) or {}).get("name") or k
                    say(self._rebuild_surface_model(name))
                # learned models that saw the moved runs are mixed -> unlinked and trained again
                retrain = set()
                for ld in sorted(RESULTS.glob("learn_*")):
                    try:
                        lm = json.loads((ld / "run_meta.json").read_text(encoding="utf-8"))
                    except (OSError, ValueError):
                        continue
                    used = {str(x[0]) for x in (lm.get("train") or []) + (lm.get("test") or []) if x} | \
                           {Path(str(x)).name for x in (lm.get("inputs") or [])}
                    if used & set(moved):
                        lm["stale"] = "навчено на прогонах, які потім перенесено на інше покриття: %s" % ", ".join(sorted(used & set(moved)))
                        (ld / "run_meta.json").write_text(json.dumps(lm, ensure_ascii=False, indent=1), encoding="utf-8")
                        for k, e in self.surfaces().items():
                            if e.get("learn") == ld.name + ".zip":
                                e.pop("learn", None)
                                retrain.add(e.get("name") or k)
                                say("навчання %s використало перенесені прогони — моделі «%s» буде навчено заново" % (ld.name, e.get("name") or k))
                moved_ds = [n for n in moved if n.startswith("freedrive_") or
                            (json.loads((RESULTS / n / "run_meta.json").read_text(encoding="utf-8")).get("options") or {}).get("mode") == "dataset"]
                if moved_ds:
                    retrain.update({new} | {o for n, o in moved.items() if n in moved_ds and o})
                save_conf(self.conf)
                self._ds_cache = (0.0, None)
                self.__dict__.pop("_rank_c", None)
                self.drive.set_models(self.learned_models())
                self._select_best_model()
                self._cov_cache = None
                q = [x for x in sorted(retrain, key=self._skey) if self.dataset_runs(x)]
                if q:
                    say("навчання моделей заново: %s (у фоні, по черзі)" % ", ".join("«%s»" % x for x in q))
                    self._learn_queue(q)
                say("готово. Зведення для статті сформуйте заново — воно вже бачить нові покриття")
            except Exception as e:
                self.error("relabel", e)
                R["msg"] = "помилка: %r" % e
            finally:
                R["running"] = False
                self._cov_cache = None
        threading.Thread(target=work, daemon=True).start()
        return True, ""

    def _write_meta(self, d, meta, zip_too=True):
        data = json.dumps(meta, ensure_ascii=False, indent=1)
        (d / "run_meta.json").write_text(data, encoding="utf-8")
        zp = RESULTS / (d.name + ".zip")
        if not zip_too or not zp.exists():
            return
        tmp = zp.with_suffix(".zip.tmp")
        try:
            with zipfile.ZipFile(zp) as zi, zipfile.ZipFile(tmp, "w", compression=zipfile.ZIP_DEFLATED) as zo:
                for it in zi.infolist():
                    if it.filename.endswith("/run_meta.json") and it.filename.count("/") == 1:
                        zo.writestr(it.filename, data)
                    else:
                        with zi.open(it) as src, zo.open(it, "w") as dst:
                            shutil.copyfileobj(src, dst, 1 << 20)
            os.replace(tmp, zp)
        except Exception as e:
            tmp.unlink(missing_ok=True)
            self.error("relabel_zip", e)

    def _rebuild_surface_model(self, name):
        """The identified model of a surface = what its own runs gave, replayed in the order they were made."""
        e = self.surf_entry(name)
        e["model"] = {}
        n = 0
        for d in sorted([d for d in RESULTS.iterdir() if d.is_dir() and d.name.startswith("wave_rover_test_")],
                        key=lambda d: d.name):
            try:
                meta = json.loads((d / "run_meta.json").read_text(encoding="utf-8"))
            except (OSError, ValueError):
                continue
            o = meta.get("options") or {}
            mode = o.get("mode")
            if self._skey(o.get("surface")) != self._skey(name) or meta.get("aborted") or o.get("short"):
                continue
            if mode == "goto":
                self._coast_from_events(d, name, save=False)
                continue
            if mode not in ("full", "quick", "arcs", "heading") or not (d / "summary.json").exists():
                continue
            q = rp._json(d / "quality.json") if hasattr(rp, "_json") else None
            if q and q.get("reject"):
                continue
            try:
                S = json.loads((d / "summary.json").read_text(encoding="utf-8"))
            except (OSError, ValueError):
                continue
            self._learn_model({"summary": S, "zip": str(RESULTS / (d.name + ".zip"))}, mode, name, quiet=True)
            n += 1
        md = e.get("model") or {}
        if e.get("learn") and (RESULTS / e["learn"]).exists():
            self._fill_from_learn(e, e["learn"], name)
        save_conf(self.conf)
        if not md.get("spin_table"):
            return "модель «%s»: немає власної повної ідентифікації — перед тестами на цьому покритті пройдіть її (набір зробить це сам)" % name
        return "модель «%s» перераховано з %d власних прогонів (ω(0,30)=%s °/с, kΔ=%s)" % (
            name, n, next((round(w) for u, w in md["spin_table"] if u >= 0.299), "?"), md.get("k_delta", "?"))

    def _learn_queue(self, surfaces):
        def work():
            for sf in surfaces:
                while self.learn["running"] or self.test_running:
                    time.sleep(2)
                ok, err = self.start_learn("learn", bg=True, surface=sf)
                if not ok:
                    self.log_line("Навчання «%s» не запущено: %s" % (sf, err))
                    continue
                time.sleep(1)
                while self.learn["running"]:
                    time.sleep(2)
        threading.Thread(target=work, daemon=True).start()

    # ---- test series: all automatic tests in one go ---------------------------------------------
    SUITE_MIN = {"full": 11, "learn": 10}

    def has_ident(self):
        """Full identification done on this surface (it measures the turn table and the LiDAR axis)."""
        md = self.model()
        return bool(md.get("spin_table")) and md.get("ident") == "full"

    def suite_plan(self, preset="missing"):
        """Steps of the series for the current surface. missing — what the article still lacks (table «Готовність
        даних»); once — every automatic test once. «З» needs a person and is never in the series."""
        cov = rp.coverage(RESULTS, self.paper_exclude(), self.surface(), self.surfaces())
        ck = rp.skey(self.surface())
        have = {m: ((cov["cells"].get(m) or {}).get(ck) or {}).get("n", 0) for m, _, _ in rp.TESTS}
        need = {m: n for m, _, n in rp.TESTS}
        steps = []

        def add(mode, i=0, k=1):
            if mode == "full":
                title, mins = IDENT_INFO["full"][0], IDENT_INFO["full"][2]
            elif mode == "learn":
                title, mins = "Навчання моделей прогнозу", self.SUITE_MIN["learn"]
            else:
                title, mins = rt.TEST_INFO[mode][0], rt.TEST_INFO[mode][2]
            steps.append({"mode": mode, "title": title + (" (%d з %d)" % (i + 1, k) if k > 1 else ""), "min": mins,
                          "status": "wait"})
        if preset == "fast30":
            return self._plan_fast30()
        if preset == "retry":
            return self._plan_fast30(only=(self.suite or {}).get("retry") or [])
        if preset == "fused":         # v2.10.3: «gyro + LiDAR» again after the control-loop fix (Б, Г fast; Ж — all 5 models)
            pl = self._plan_fast30(only=["heading", "route", "goto"])
            for st in pl["steps"]:
                if st["mode"] == "goto":
                    st.update({"fast": False, "min": 12.0, "title": rt.TEST_INFO["goto"][0] + " (усі моделі)"})
            pl["preset"] = "fused"
            pl["minutes"] = round(sum(st["min"] for st in pl["steps"]) + 1.0)
            return pl
        okc = {m: ((cov["cells"].get(m) or {}).get(ck) or {}).get("ok") for m, _, _ in rp.TESTS}
        cnt = {m: (0 if okc.get(m) else max(0, need[m] - have[m])) if preset == "missing" else 1
               for m in ("arcs", "heading", "turns", "route", "dataset", "goto")}
        if not self.has_ident():
            add("full")
        for i in range(cnt["arcs"]):
            add("arcs", i, cnt["arcs"])
        # rounds Б, В, Г, Е: the battery discharges evenly over all tests instead of over the last one
        for r in range(max(cnt[m] for m in ("heading", "turns", "route", "dataset"))):
            for m in ("heading", "turns", "route", "dataset"):
                if r < cnt[m]:
                    add(m, r, cnt[m])
        new_ds = cnt["dataset"] > 0
        if new_ds or have["learn"] == 0:
            add("learn")
        for i in range(cnt["goto"]):
            add("goto", i, cnt["goto"])
        return {"preset": preset, "surface": self.surface(), "steps": steps,
                "minutes": sum(st["min"] for st in steps), "marks_left": max(0, need["marks"] - have["marks"])}

    # minutes on the real rover, scaled from the 25.11 / 01.12 runs (motion + analysis on the Pi where it is not deferred)
    FAST_MIN = {"full": 3.4, "arcs": 1.8, "dataset": 4.6, "learn": 0.0, "heading": 6.5, "turns": 1.4, "route": 5.6,
                "goto": 5.6}

    def _plan_fast30(self, only=None):
        """«New surface in 30 min»: every parameter of the surface model and every comparison of the article in one
        series. Sized repetitions; the analysis of tests that do not change the model runs in the background while the
        rover drives on; model training (CPU) runs in a separate process during Б, В, Г."""
        steps = []
        for mode in ("full", "dataset", "learn", "arcs", "heading", "turns", "route", "goto"):
            if only is not None and mode not in only:
                continue
            if mode == "full":
                title = IDENT_INFO["full"][0] + " (скорочена)"
            elif mode == "learn":
                title = "Навчання моделей прогнозу — у фоні, поки йдуть А, Б, В, Г"
            else:
                title = rt.TEST_INFO[mode][0]
            steps.append({"mode": mode, "title": title, "min": self.FAST_MIN[mode], "status": "wait", "fast": True,
                          "bg": mode == "learn"})
        if only is not None:          # a retry: the learning step waits for its own dataset, so not in the background
            for st in steps:
                st["bg"] = st["bg"] and "dataset" in only
        return {"preset": "retry" if only is not None else "fast30", "surface": self.surface(), "steps": steps,
                "minutes": round(sum(st["min"] for st in steps) + 1.5), "marks_left": 0}

    # ---- background analysis (v2.10): tests that do not change the model are analysed while the rover drives on ------
    def bg_analyze(self, outdir, mode):
        B = self.bg
        B["queue"].append((str(outdir), mode))
        if not B.get("thread") or not B["thread"].is_alive():
            B["thread"] = threading.Thread(target=self._bg_worker, daemon=True)
            B["thread"].start()

    def bg_busy(self):
        B = self.bg
        return bool(B["queue"]) or bool(B.get("current"))

    def _bg_worker(self):
        B = self.bg
        while B["queue"]:
            d, mode = B["queue"].pop(0)
            d = Path(d)
            B["current"] = d.name
            t0 = time.time()
            try:
                env = dict(os.environ, OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1", MKL_NUM_THREADS="1")
                cmd = [sys.executable, "-c", "import sys; sys.path.insert(0, sys.argv[1]); import rover_analysis as ra; "
                       "ra.analyze(sys.argv[2], verbose=False)", str(HERE), str(d)]
                if hasattr(os, "nice"):
                    cmd = ["nice", "-n", "10"] + cmd
                r = subprocess.run(cmd, cwd=str(HERE), capture_output=True, text=True, timeout=1800, env=env)
                if r.returncode != 0 or not (d / "summary.json").exists():
                    (d / "analysis_error.txt").write_text((r.stderr or r.stdout or "")[-6000:], encoding="utf-8")
                    self.log_line("! Аналіз у фоні не вдався: %s (див. analysis_error.txt; «Повторити аналіз»)" % d.name)
                else:
                    (d / "analysis_error.txt").unlink(missing_ok=True) if (d / "analysis_error.txt").exists() else None
                zp = RESULTS / (d.name + ".zip")
                with zipfile.ZipFile(zp, "w", compression=zipfile.ZIP_DEFLATED) as z:
                    for f in sorted(d.iterdir()):
                        if f.is_file():
                            z.write(f, arcname="%s/%s" % (d.name, f.name))
                    for src in ("rover_core.py", "rover_analysis.py", "rover_web.py"):
                        if (HERE / src).exists():
                            z.write(HERE / src, arcname="%s/code/%s" % (d.name, src))
                B["done"] = (B.get("done") or []) + [d.name]
                self.log_line("Аналіз у фоні готовий: %s (%.0f с)" % (d.name, time.time() - t0))
            except Exception as e:
                self.error("bg_analysis", e)
            finally:
                B["current"] = None
                self._cov_cache = None

    def _coast_from_events(self, outdir, surface=None, save=True):
        """A→B with correction: the stop correction the test arrived at is kept for the next tests on this surface."""
        last = None
        try:
            for line in open(Path(outdir) / "events.jsonl", encoding="utf-8"):
                if '"coast_adapt"' in line:
                    last = json.loads(line)
        except (OSError, ValueError):
            return
        if last is not None:
            e = self.surf_entry(surface)
            md = dict(e.get("model") or {})
            md["coast_add"] = last["new"]
            e["model"] = md
            if save:
                save_conf(self.conf)

    def sync_clock(self, client_ms):
        """The Raspberry Pi has no clock battery: without internet it starts from the time it was switched off (runs of
        08–09.12 were named 01–02.12). The rover's clock is not changed here; the difference to the phone is shown on the
        page and written into every new test (run_meta: phone_offset_s) so that reports can show the real date."""
        try:
            ct = float(client_ms) / 1000.0
        except (TypeError, ValueError):
            return
        off = ct - time.time()
        self.clock_offset = off if abs(off) >= 120 else 0.0
        if abs(off) < 120:
            self.clock_msg = None
            return
        self.clock_msg = ("Годинник ровера показує %s, а телефон — %s (ровер без інтернету не знає точного часу). "
                          "Дати в назвах тестів будуть зсунуті; справжній час записується в кожен тест. Щоб виправити "
                          "годинник, підключіть ровер на хвилину до Wi-Fi з інтернетом." % (
                              time.strftime("%d.%m %H:%M"), time.strftime("%d.%m %H:%M", time.localtime(ct))))

    def _axis_from_events(self, outdir):
        """Heading test with deferred analysis: take the axis calibration straight from events.jsonl, so that the next
        tests of the series already use it (the full analysis comes later in the background)."""
        try:
            for line in open(Path(outdir) / "events.jsonl", encoding="utf-8"):
                if '"axis_calib"' in line:
                    e = json.loads(line)
                    if e.get("ok") and e.get("fwd_deg") is not None and abs(e["fwd_deg"]) <= 15:
                        md = self.model()
                        md.update({"lidar_forward_deg": round(e["fwd_deg"], 2), "axis_src": "heading",
                                   "updated": time.strftime("%Y-%m-%d %H:%M")})
                        self.surf_entry()["model"] = md
                        save_conf(self.conf)
                        self.log_line("Вісь лідара з тесту Б: %.2f° (для наступних тестів набору)" % e["fwd_deg"])
        except (OSError, ValueError) as e:
            self.error("axis", e)

    def _home_scene(self):
        """LiDAR points of the present scene (rover standing still) = home point of the series."""
        import rover_analysis as ra
        if not self.lidar:
            return None
        t0 = core.now()
        got, last = [], None
        while core.now() - t0 < 3.0 and len(got) < 3:
            sc = self.lidar.last_scan
            if sc and sc is not last and sc["t1"] > t0:
                got.append(sc)
                last = sc
            time.sleep(0.05)
        pts = []
        for sc in got:
            pts += ra.scan_points(sc)
        if len(pts) > 1500:
            pts = pts[::int(math.ceil(len(pts) / 1500.0))]
        return [[round(p[0], 4), round(p[1], 4)] for p in pts] if len(pts) > 60 else None

    def start_suite(self, body):
        if self.suite.get("running") or self.test_running or self.learn.get("running"):
            return False, "вже щось виконується"
        checks = body.get("checks") or []
        if len(checks) < 3 or not all(checks):
            return False, "підтвердіть усі пункти підготовки"
        if not self.mcu or self.mcu.dead:
            return False, "ESP32 не підключено"
        if not (self.lidar and self.lidar.scan_hz()):
            return False, "для набору тестів потрібен LiDAR зі свіжими сканами"
        v = self.mcu.value(core.VOLT_NAMES, 5.0)
        if v is not None and v < SUITE_BATT_MIN_V + 0.2 and not self.args.demo:
            return False, "батарея %.2f В — для набору потрібно ≥ %.1f В, зарядіть" % (v, SUITE_BATT_MIN_V + 0.2)
        if body.get("surface"):
            self.set_surface(body.get("surface"))
        plan = self.suite_plan(body.get("preset") or "missing")
        if not plan["steps"]:
            return False, "на покритті «%s» усі автоматичні тести вже є. Лишився тест «З» (потребує людини)." % self.surface()
        home = self._home_scene()
        if not home:
            return False, "не вдалося записати домашню точку (немає сканів LiDAR)"
        auto = bool(body.get("autonomous"))
        S = {"running": True, "steps": plan["steps"], "idx": -1, "autonomous": auto, "preset": plan["preset"],
             "surface": self.surface(), "t0": time.time(), "stop": None, "msg": "", "minutes": plan["minutes"],
             "series": time.strftime("%Y%m%d_%H%M%S"), "marks_left": plan["marks_left"], "end": None,
             "short": bool(body.get("short"))}   # short: shortened tests, for checking the program only (not in the UI)
        self.suite = S
        self.log_line("=== НАБІР ТЕСТІВ: %d кроків, ~%d хв, покриття «%s»%s ===" % (
            len(S["steps"]), S["minutes"], S["surface"], ", АВТОНОМНО" if auto else ""))

        def work():
            fails = 0
            try:
                for i, st in enumerate(S["steps"]):
                    if S["stop"]:
                        break
                    for st_ in S["steps"]:                 # background training finished meanwhile
                        if st_.get("bg") and st_["status"] == "run" and not self.learn.get("running"):
                            st_["status"] = "done" if self.learn.get("result") else "fail"
                            st_["note"] = Path(self.learn.get("result") or "").name or (self.learn.get("err") or "")
                    S["idx"] = i
                    st["t0"] = time.time()
                    if st["mode"] != "learn":
                        bv = self.mcu.value(core.VOLT_NAMES, 5.0) if self.mcu else None
                        if bv is not None and bv < SUITE_BATT_MIN_V and not self.args.demo:
                            st["status"] = "skip"
                            S["stop"] = "батарея %.2f В < %.1f В — зарядіть і запустіть набір ще раз (зроблене збережено)" % (
                                bv, SUITE_BATT_MIN_V)
                            break
                    st["status"] = "run"
                    S["msg"] = st["title"]
                    if st["mode"] == "learn" and st.get("bg"):
                        ok, err = self.start_learn("learn", bg=True)
                        if not ok:
                            st["status"], st["note"] = "fail", err
                        else:
                            st["note"] = "у фоні"
                        st["t1"] = time.time()
                        continue
                    if st["mode"] == "goto" and self.learn.get("running"):
                        S["msg"] = "чекаю завершення навчання моделей (потрібні для «Ж»)"
                        while self.learn.get("running") and not S["stop"]:
                            time.sleep(1.0)
                        S["msg"] = st["title"]
                    if st["mode"] == "learn":
                        ok, err = self.start_learn("learn")
                        if ok:
                            while self.learn.get("running"):
                                time.sleep(1.0)
                            ok = bool(self.learn.get("result"))
                            err = self.learn.get("err") or ("зупинено" if not ok else "")
                        st["status"] = "done" if ok else "fail"
                        st["note"] = err or Path(self.learn.get("result") or "").name
                    else:
                        md_ = "quick" if (S["short"] and st["mode"] == "full") else st["mode"]
                        fast = bool(st.get("fast"))
                        ok, err = self.start_test({"mode": md_, "checks": [True, True, True], "surface": S["surface"],
                                                   "autonomous": auto, "home_ref": home, "series": S["series"],
                                                   "short": S["short"], "fast": fast, "bg_ok": fast,
                                                   "defer_analysis": fast and md_ not in ("full", "quick", "arcs")})
                        if not ok:
                            st["status"], st["note"] = "fail", err
                        else:
                            time.sleep(0.5)
                            while self.test_running:
                                time.sleep(0.5)
                            r = self.last_result or {}
                            st["result"] = r.get("name")
                            if r.get("aborted"):
                                st["status"], st["note"] = "fail", str(r.get("aborted"))[:160]
                            else:
                                st["status"] = "done"
                    st["t1"] = time.time()
                    if st["mode"] == "full" and st["status"] == "done" and not self.has_ident() and not S["short"]:
                        st["status"], st["note"] = "fail", "аналіз ідентифікації не вдався — модель не оновлено"
                        S["stop"] = ("без ідентифікації решта тестів пішла б зі старою моделлю — набір зупинено. "
                                     "«Повторити аналіз» у «Результатах» або запустіть набір ще раз")
                        break
                    if st["status"] == "fail":
                        fails += 1
                        if S["stop"]:
                            break
                        if fails >= 2:
                            S["stop"] = "два кроки поспіль не вдалися — набір зупинено, перевірте ровер і журнал"
                            break
                    else:
                        fails = 0
                    time.sleep(3.0)
                # background work of the series: model training and the analysis of the last tests
                if not S["stop"] and (self.learn.get("running") or self.bg_busy()):
                    S["msg"] = "рух завершено; аналіз і навчання у фоні"
                    while (self.learn.get("running") or self.bg_busy()) and not S["stop"]:
                        time.sleep(1.0)
                for st in S["steps"]:
                    if st["mode"] == "learn" and st.get("bg") and st["status"] == "run":
                        ok_ = bool(self.learn.get("result"))
                        st["status"] = "done" if ok_ else "fail"
                        st["note"] = Path(self.learn.get("result") or "").name or (self.learn.get("err") or "")
                self._suite_quality(S)
            except Exception as e:
                self.error("suite", e)
                S["stop"] = "помилка: %r" % e
            finally:
                for st in S["steps"]:
                    if st["mode"] == "learn" and st.get("bg") and st["status"] == "run" and not self.learn.get("running"):
                        st["status"] = "done" if self.learn.get("result") else "fail"
                    if st["status"] in ("wait", "run"):
                        st["status"] = "skip" if st["status"] == "wait" else "fail"
                S["retry"] = [st["mode"] for st in S["steps"] if st["status"] in ("fail", "skip", "warn")
                              and st["mode"] != "learn"]
                if any(st["mode"] == "learn" and st["status"] in ("fail", "skip") for st in S["steps"]) or \
                        ("dataset" in S["retry"] and "learn" not in S["retry"]):
                    S["retry"].append("learn")
                if S["retry"] and "goto" not in S["retry"] and "learn" in S["retry"]:
                    S["retry"].append("goto")
                S["running"] = False
                S["end"] = time.time()
                self._select_best_model()
                done = sum(1 for st in S["steps"] if st["status"] == "done")
                S["msg"] = ("Набір завершено: %d з %d кроків" % (done, len(S["steps"]))) + (" · " + S["stop"] if S["stop"] else "")
                self.log_line("=== %s ===" % S["msg"])
                self._cov_cache = None
                self.oled_last = None
        threading.Thread(target=work, daemon=True).start()
        return True, ""

    def _suite_quality(self, S):
        """Every finished test of the series is checked (enough valid data?). Rejected tests are marked, left out of
        the summary for the article automatically (quality.json) and offered again at the end."""
        for st in S["steps"]:
            if st["status"] != "done" or not st.get("result") or st["mode"] == "learn":
                continue
            d = RESULTS / Path(st["result"]).stem
            if not d.exists():
                continue
            q = rp.write_quality(d)
            if q["reject"]:
                st["status"] = "fail"
                st["note"] = "відкинуто: " + "; ".join(q["reasons"])
                self.log_line("Набір: «%s» відкинуто — %s" % (st["title"], "; ".join(q["reasons"])))
            elif not q["ok"]:
                st["status"] = "warn"
                st["note"] = "; ".join(q["reasons"])
        self._cov_cache = None

    # ---- the best model of the surface (for the drive mode list) --------------------------------------------------
    def model_ranking(self):
        """{name: {"pos_cm", "head_deg", "score"}} from the last training on this surface (test episodes, horizon 2 s);
        score = position error / best + heading error / best (lower is better)."""
        z = self.surf_entry().get("learn")
        S = rp._json(RESULTS / Path(z).stem / "summary.json") if z else None
        if not S:
            return {}, None
        rows = {}
        for n, v in (S.get("test") or {}).items():
            h = v.get("h20") or {}
            if n.startswith("Без моделі") or h.get("pos_mean_m") is None:
                continue
            rows[n] = {"pos_cm": round(100 * h["pos_mean_m"], 1), "head_deg": round(h.get("head_mean_deg") or 0, 1)}
        if not rows:
            return {}, None
        bp = min(r["pos_cm"] for r in rows.values()) or 1e-6
        bh = min(r["head_deg"] for r in rows.values() if r["head_deg"]) if any(r["head_deg"] for r in rows.values()) else 1.0
        for r in rows.values():
            r["score"] = round(r["pos_cm"] / bp + (r["head_deg"] / bh if r["head_deg"] else 1.0), 3)
        best = min(rows, key=lambda n: rows[n]["score"])
        return rows, best

    def _rank_cached(self):
        key = (self.surface(), self.surf_entry().get("learn"))
        c = getattr(self, "_rank_c", None)
        if not c or c[0] != key:
            rows, best = self.model_ranking()
            self._rank_c = (key, {"rows": rows, "best": best})
        return self._rank_c[1]

    def _select_best_model(self):
        rows, best = self.model_ranking()
        if best and best in self.drive.model_names() and self.drive.set.get("model") != best:
            self.drive.configure({"model": best})
            self.log_line("Модель для керування: «%s» — найкраща на покритті «%s» (%.1f см, %.1f° за 2 с)" % (
                best, self.surface(), rows[best]["pos_cm"], rows[best]["head_deg"]))

    def suite_state(self):
        S = self.suite
        if not S.get("steps"):
            return None
        out = {k: S.get(k) for k in ("running", "idx", "autonomous", "preset", "surface", "t0", "stop", "msg", "minutes",
                                     "marks_left", "end", "retry")}
        out["steps"] = [{k: st.get(k) for k in ("mode", "title", "min", "status", "note", "result", "t0", "t1")}
                        for st in S["steps"]]
        out["elapsed"] = round((S.get("end") or time.time()) - S.get("t0", time.time()))
        out["bg"] = {"current": self.bg.get("current"), "queue": len(self.bg["queue"]),
                     "learn": bool(self.learn.get("running")), "learn_p": self.learn.get("progress")}
        return out

    def stop_suite(self):
        if not self.suite.get("running"):
            return False, "набір не виконується"
        self.suite["stop"] = "зупинено після поточного кроку"
        self.log_line("Набір тестів: зупиниться після поточного кроку")
        return True, ""

    # ---- floor surfaces: every surface keeps its own identified model and learned models ----
    @staticmethod
    def _skey(name):
        return " ".join(str(name or "").split()).strip().lower()

    def surfaces(self):
        sf = self.conf.setdefault("surfaces", {})
        if self.conf.get("model") and not sf:        # migrate v2.7 single model: to the surface it was measured on
            name = None
            src = (self.conf["model"].get("source") or "")
            try:
                o = json.loads((RESULTS / Path(src).stem / "run_meta.json").read_text(encoding="utf-8")).get("options") or {}
                name = o.get("surface")
            except Exception:
                pass
            name = (name or "плитка").strip()
            sf[self._skey(name)] = {"name": name, "model": self.conf.pop("model")}
            save_conf(self.conf)
        return sf

    def surface(self):
        cur = self.conf.get("surface") or (self.conf.get("last_form") or {}).get("surface") or "плитка"
        return cur.strip()

    def set_surface(self, name, save=True):
        name = " ".join(str(name or "").split()).strip()[:40]
        if not name:
            return False, "назва покриття порожня"
        sf = self.surfaces()
        if self._skey(name) not in sf:
            sf[self._skey(name)] = {"name": name, "model": {}}
            self.log_line("Нове покриття «%s»: модель порожня — спершу повна ідентифікація і «А. Дуги»" % name)
        if name != self.conf.get("surface"):
            self.log_line("Покриття: «%s»" % name)
        self.conf["surface"] = name
        if save:
            save_conf(self.conf)
        self.drive.set_models(self.learned_models())
        self._select_best_model()
        return True, ""

    def surf_entry(self, name=None):
        sf = self.surfaces()
        k = self._skey(name or self.surface())
        return sf.setdefault(k, {"name": name or self.surface(), "model": {}})

    def model(self):
        return dict(self.surf_entry().get("model") or {})

    def _find_learn(self, surface):
        for d in sorted(RESULTS.glob("learn_*"), reverse=True):
            if not d.is_dir() or not (RESULTS / (d.name + ".zip")).exists():
                continue
            sf = None
            try:
                lm_ = json.loads((d / "run_meta.json").read_text(encoding="utf-8"))
                if lm_.get("stale"):                 # v2.10.3: trained on runs later moved to another surface
                    continue
                sf = (lm_.get("options") or {}).get("surface")
            except Exception:
                pass
            if not sf:
                m = re.search(r"Покриття: ([^;\n]+);", (d / "report.md").read_text(encoding="utf-8")) if (d / "report.md").exists() else None
                sf = m.group(1) if m else None
            if sf and self._skey(sf) == self._skey(surface):
                return d.name + ".zip"
        return None

    def learned_models(self):
        """{name: predictor} of the last learning on the current surface (None if never trained)."""
        e = self.surf_entry()
        z = e.get("learn")
        if not z or not (RESULTS / z).exists():
            z = self._find_learn(self.surface())          # v2.7 results: link the newest learning of this floor
            if not z:
                return None
            e["learn"] = z
            self._fill_from_learn(e, z, self.surface())
            save_conf(self.conf)
        try:
            import rover_learn
            return rover_learn.load_models(RESULTS / z)
        except Exception as ex:
            self.error("models", ex)
            return None

    def _learn_model(self, res, mode, surface=None, quiet=False):
        S = res.get("summary") or {}
        if res.get("aborted") or not S:
            return
        md = dict(self.surf_entry(surface).get("model") or {})
        upd_ = {}
        ln = S.get("lines") or {}
        g = ln.get("gain_mps_per_u") or ln.get("gain_mps_per_u_single_level")
        if mode in ("full", "quick"):
            if g and 0.8 <= g <= 3.5:
                upd_["line_k"] = round(g, 3)
            dz = ln.get("deadzone_u")
            if dz is not None and 0.0 <= dz <= 0.15:
                upd_["line_u0"] = round(dz, 4)
            sm = S.get("spin_model") or {}
            acc = {}
            for d in ("ccw", "cw"):
                for u, w in (sm.get(d) or {}).get("points") or []:
                    if u is not None and w is not None and 0.1 <= u <= 0.8:
                        acc.setdefault(round(u, 3), []).append(max(0.0, w))
            if len(acc) >= 4:
                tbl, top = [], 0.0
                dzs = [(sm.get(d) or {}).get("deadzone_u") for d in ("ccw", "cw")]
                dzs = [x for x in dzs if x is not None and 0.05 <= x <= 0.4]
                if dzs:
                    tbl.append([round(sum(dzs) / len(dzs), 3), 0.0])
                for u in sorted(acc):
                    top = max(top, sum(acc[u]) / len(acc[u]))      # monotonic table
                    if tbl and top < 0.5 and tbl[-1][1] < 0.5:
                        tbl[-1] = [max(tbl[-1][0], u), 0.0]          # keep only the last zero point
                    elif not tbl or u > tbl[-1][0]:
                        tbl.append([u, round(top, 1)])
                if len(tbl) >= 3:
                    upd_["spin_table"] = tbl
            fwd = ln.get("lidar_forward_axis_deg_ccw")
            if mode == "full" and fwd is not None and abs(fwd) <= 30:     # quick has too few lines
                upd_["lidar_forward_deg"] = round(fwd, 2)
            if mode == "full" and upd_.get("spin_table"):
                upd_["ident"] = "full"
        kd = (S.get("tests") or {}).get("k_delta_recommended")
        if kd and 2.0 <= kd <= 40.0:
            upd_["k_delta"] = round(kd, 3)
        am = (S.get("tests") or {}).get("arcs_model") or {}
        kt = sorted([round(float(u), 3), round(v["k_delta_rad_s_per_unit"], 3)] for u, v in am.items()
                    if isinstance(v, dict) and v.get("k_delta_rad_s_per_unit") and 0.5 <= v["k_delta_rad_s_per_unit"] <= 40)
        if len(kt) >= 2:
            upd_["k_delta_table"] = kt
        ax = (S.get("tests") or {}).get("axis_calib")
        if ax and ax.get("fwd_deg") is not None and abs(ax["fwd_deg"]) <= 15:      # the heading test calibrates the axis
            upd_["lidar_forward_deg"] = round(ax["fwd_deg"], 2)
            upd_["axis_src"] = "heading"
        if upd_:
            md.update(upd_)
            md["updated"] = time.strftime("%Y-%m-%d %H:%M")
            md["source"] = Path(res.get("zip") or "").name
            self.surf_entry(surface)["model"] = md
            if quiet:
                return
            save_conf(self.conf)
            self.log_line("Модель ровера оновлено з тесту: %s (використовуватиметься в наступних тестах)" %
                          ", ".join("%s=%s" % (k, ("%d точок" % len(v)) if k == "spin_table" else v) for k, v in upd_.items()))

    def reset_model(self):
        e = self.surf_entry()
        e["model"] = {}
        e.pop("learn", None)
        save_conf(self.conf)
        self.drive.set_models(None)
        self.log_line("Модель покриття «%s» скинуто — тести використовуватимуть вбудовані значення" % self.surface())
        return True, ""

    def _after_learn(self, zipname, surface):
        """Remember the learning result for the surface; fill gaps of the identified model from the learned
        physical model (e.g. the in-place turn table when no identification was run on this floor)."""
        e = self.surf_entry(surface)
        e["learn"] = zipname
        self._fill_from_learn(e, zipname, surface)
        save_conf(self.conf)
        if self._skey(surface) == self._skey(self.surface()):
            self.drive.set_models(self.learned_models())
            self._select_best_model()

    def _fill_from_learn(self, e, zipname, surface):
        try:
            sj = json.loads((RESULTS / Path(zipname).stem / "summary.json").read_text(encoding="utf-8"))
            p = sj.get("phys_params") or {}
            md = e.setdefault("model", {})
            filled = []
            if "spin_table" not in md and p.get("spin"):
                md["spin_table"] = [[round(u, 3), round(math.degrees(w), 1)] for u, w in p["spin"]]
                filled.append("таблиця повороту")
            if "line_k" not in md and p.get("K"):
                md["line_k"] = round(p["K"], 3)
                filled.append("підсилення")
            if "line_u0" not in md and p.get("u0") is not None:
                md["line_u0"] = round(p["u0"], 4)
                filled.append("мертва зона")
            if filled:
                md["source_learn"] = zipname
                self.log_line("Модель покриття «%s» доповнено з навченої фізичної моделі: %s" % (surface, ", ".join(filled)))
        except Exception as ex:
            self.error("after_learn", ex)

    # free area from the live LiDAR ------------------------------------------------
    def space(self):
        t, cached = self.space_cache
        if time.monotonic() - t < 0.8:
            return cached
        out = None
        lid = self.lidar
        last = lid.last_scan if lid else None
        ring = self.__dict__.setdefault("_space_ring", deque(maxlen=3))
        if last and (not ring or ring[-1]["t1"] != last["t1"]):
            ring.append(last)
        sc = list(ring)
        if sc and core.now() - sc[-1]["t1"] < 2.0:
            mask = set(self.jog_guard.mask) if self.jog_guard else set()
            fs = rt.free_space(sc, float(self.model().get("lidar_forward_deg") or 0.0), mask)
            tests = {}
            for mode in tuple(core.TEST_MODES) + ("suite",):
                v, lack = rt.space_verdict(mode, fs)
                tests[mode] = {"verdict": v, "req": rt.REQUIRE[mode], "comfort": rt.COMFORT[mode]}
            for mode, req in IDENT_REQ.items():
                ok = all(fs.get(k, 0) >= r for k, r in req.items())
                tests[mode] = {"verdict": "full" if ok else "insufficient", "req": req, "comfort": req}
            out = {"fs": fs, "tests": tests, "fwd_deg": float(self.model().get("lidar_forward_deg") or 0.0)}
        self.space_cache = (time.monotonic(), out)
        return out

    def tests_info(self):
        info = [{"mode": "suite", "title": "Набір тестів: усе підряд", "group": "suite", "min": None,
                 "desc": "Ідентифікація (якщо її ще немає), А, Б, В, Г, Е, навчання моделей і Ж — один за одним, без "
                         "натискань. Перед кожним тестом ровер повертається в домашню точку. Можна в автономному режимі: "
                         "ровер продовжить, навіть якщо телефон відключиться. Тест «З» — окремо (потрібна людина).",
                 "req": rt.REQUIRE["suite"], "comfort": rt.COMFORT["suite"]}]
        for mode in core.TEST_MODES:
            title, desc, mins = rt.TEST_INFO[mode]
            info.append({"mode": mode, "title": title, "desc": desc, "min": mins, "group": "pub",
                         "req": rt.REQUIRE[mode], "comfort": rt.COMFORT[mode]})
        for mode, (title, desc, mins) in IDENT_INFO.items():
            info.append({"mode": mode, "title": title, "desc": desc, "min": mins, "group": "ident",
                         "req": IDENT_REQ.get(mode), "comfort": IDENT_REQ.get(mode)})
        return info

    # bad PIN rate limit ------------------------------------------------------------
    def pin_blocked(self, ip):
        e = self.bad_pin.get(ip)
        return bool(e and e[2] > time.monotonic())

    def pin_fail(self, ip):
        t = time.monotonic()
        e = self.bad_pin.get(ip)
        if not e or t - e[1] > 300:
            e = [0, t, 0.0]
        e[0] += 1
        if e[0] >= 8:
            e[2] = t + 120.0
            self.log_line("! Забагато невірних PIN з %s — блок на 2 хв" % ip)
            e[0], e[1] = 0, t
        self.bad_pin[ip] = e

    # OLED -------------------------------------------------------------------
    def status_line(self):
        m = self.mcu
        if m and m.estop:
            return "E-STOP"
        if self.paused:
            return "PAUZA: zv'yazok"
        if self.pending and self.test_running:
            return "CHEKAYU: web"
        if self.suite.get("running") and not self.test_running:
            return "NABIR %d/%d %s" % (self.suite.get("idx", 0) + 1, len(self.suite["steps"]),
                                       "navch" if self.learn.get("running") else "")
        if self.test_running:
            p = self.progress or {}
            st = {"discovery": "proto", "static_start": "static", "spins": "povoroty", "lines": "liniya",
                  "static_end": "static2", "analysis": "analiz", "prepare": "pidgot", "arcs": "dugy",
                  "heading": "kurs", "turns": "kuty", "route": "kvadrat", "dataset": "dataset", "goto": "tochka",
                  "marks": "mitky", "mark": "MITKA?",
                  "return": "povern"}.get(p.get("stage"), "")
            if self.suite.get("running"):
                return "%d/%d %d%% %s%s" % (self.suite.get("idx", 0) + 1, len(self.suite["steps"]),
                                            int(100 * (p.get("overall") or 0)), st, " A" if self.suite.get("autonomous") else "")
            return "RUN %d%% %s%s" % (int(100 * (p.get("overall") or 0)), st,
                                      " A" if (self.test_opts or {}).get("autonomous") else "")
        if self.power and self.power.get("undervolt_now"):
            return "! ZHYVLENNYA Pi"
        if self.last_result and time.time() - self.last_result.get("t", 0) < 3600:
            return "GOTOVO: zip" if not self.last_result.get("aborted") else "PERERVANO"
        v = m.value(core.VOLT_NAMES, 5.0) if m else None
        return "READY %s" % ("%.1fV" % v if v else "")

    def oled_lines(self):
        ip = self.net.get("ip")
        lid = "ok" if (self.lidar and self.lidar.scan_hz()) else "--"
        if self.ap_on:
            return ["ROVER TEST PIN %s" % self.pin, "%s:%d" % (ip or net.AP_IP, self.port), self.status_line(),
                    ("AP %s/%s" % (net.AP_SSID, net.AP_PASS))[:21]]
        if ip:
            l1 = "%s:%d" % (ip, self.port)
        elif self.wifi_busy and "точк" in self.wifi_busy:
            l1 = "AP %s: start..." % net.AP_SSID
        elif time.time() - self.started < 90:
            l1 = "WiFi %s: zachekayte" % self.wifi_ssid
        else:
            l1 = "NO WIFI (%s)" % self.wifi_ssid
        sig = self.net.get("signal_dbm")
        l3 = "%s %s L:%s" % ((self.net.get("ssid") or "-")[:7], ("%ddBm" % sig) if sig is not None else "", lid)
        return ["ROVER TEST PIN %s" % self.pin, l1, self.status_line(), l3]

    def _oled_step(self):
        m = self.mcu
        if not m or self.released or m.dead or m.oled_quiet:
            return
        lines = self.oled_lines()
        t = time.monotonic()
        rebooted = m.boot_t is not None and m.boot_t != self.oled_boot_seen
        if rebooted or lines != self.oled_last or t - self.oled_last_t > OLED_REFRESH_S:
            if rebooted:
                self.oled_boot_seen = m.boot_t
                time.sleep(1.2)          # let the ESP32 finish booting before writing
                if not self.test_running:
                    m.send({"T": 131, "cmd": 1})
                self.log_line("ESP32 перезапустився / зв'язок відновлено — оновлюю екран")
            m.oled(lines)
            self.oled_last, self.oled_last_t = lines, t

    # manual control ------------------------------------------------------------
    def jog_cmd(self, L, R):                # v2.7 API: converted to the intent of the drive controller
        f = 0.5 * (float(L) + float(R))
        t = 0.5 * (float(R) - float(L))
        mx = max(0.05, self.drive.set["max_u"])
        return self.drive_cmd(f / mx, t / max(0.1, self.drive.set["turn_u"]))

    def drive_cmd(self, f, t):
        if self.test_running:
            return False, "під час тесту ручне керування вимкнене"
        if not self.mcu:
            return False, "ESP32 не підключено"
        if self.mcu.estop:
            return False, "аварійну зупинку не скинуто"
        try:
            if abs(float(f)) + abs(float(t)) > 0.05:
                self.drive.manual_t = time.monotonic()     # automation (map/route) pauses while the person drives
        except (TypeError, ValueError):
            return False, "неправильна команда"
        self.drive.command(f, t)
        return True, self.drive.info

    def save_conf_now(self):
        save_conf(self.conf)

    def online_cmd(self, b):
        a = b.get("action")
        fd = self.freedrive
        if a in ("enable", "apply_auto", "retrain_auto"):
            key = {"enable": "online_learn", "apply_auto": "online_apply", "retrain_auto": "online_retrain"}[a]
            self.conf[key] = bool(b.get("on"))
            save_conf(self.conf)
            return True, ""
        if a == "apply":
            ch = fd.apply(force=True)
            return (True, "") if ch else (False, "оцінки ще не відрізняються від моделі або даних замало")
        if a == "reset":
            fd.ident.reset()
            fd.applied = []
            return True, ""
        if a == "learn":
            return self.start_learn("learn")
        return False, "невідома дія"

    def set_guard(self, on):
        if self.test_running:
            return False, "під час тесту не змінюється"
        off = not self.drive.set_guard(bool(on))
        if not off:
            self.explorer.stop("захист вимкнено вручну")
            self.nav.stop("захист вимкнено вручну")
            self.log_line("! Захист від перешкод у ручному керуванні ВИМКНЕНО на %d с (лише повзком)" % self.drive.GUARD_OFF_S)
        else:
            self.log_line("Захист від перешкод увімкнено")
        return True, ""

    def nav_cmd(self, b):
        if b.get("action") == "stop":
            self.nav.stop("зупинено користувачем")
            return True, ""
        return self.nav.start(b.get("points") or [])

    def jog_stop(self):
        self.drive.stop()
        if self.mcu and not self.test_running:
            self.mcu.stop_motors()

    def drive_cfg(self, b):
        st = self.drive.configure(b)
        self.conf["drive"] = {k: st[k] for k in ("max_u", "turn_u", "ramp_s", "assist", "w_max", "slowdown")}
        save_conf(self.conf)
        return True, ""

    def map_cmd(self, b):
        a = b.get("action")
        if a == "explore":
            return self.explorer.start(b.get("radius", 1.5), b.get("minutes", 8))
        if a == "explore_stop":
            self.explorer.stop("зупинено користувачем")
            return True, ""
        if a in ("start", "stop") and (self.explorer.running or self.nav.running):
            return False, "карта потрібна автоматичній поїздці — спершу зупиніть її"
        if a == "start":
            self.odom.start(reset=bool(b.get("reset")))
            self.log_line("Карта/одометрія: %s" % ("нова карта" if b.get("reset") else "запущено"))
        elif a == "stop":
            self.odom.stop()
        elif a == "save":
            st = self.odom.state()
            if st["scans"] < 5:
                return False, "карта порожня — увімкніть картографування і проїдьте приміщенням"
            stamp = time.strftime("%Y%m%d_%H%M%S")
            outdir = RESULTS / ("map_%s" % stamp)
            outdir.mkdir(parents=True, exist_ok=True)
            if not self.odom.save(outdir):
                return False, "не вдалося зберегти карту"
            (outdir / "run_meta.json").write_text(json.dumps({"options": {"mode": "map", "surface": self.surface()},
                                                               "aborted": None, "version": core.VERSION}), encoding="utf-8")
            (outdir / "report.md").write_text(
                "# Карта приміщення\n\n- площа вільних клітинок: %.2f м²\n- сканів: %d, частка ICP: %.0f %%, виправлень за картою: %d\n"
                "- SLAM (граф поз): ключових кадрів %d, замикань петель %d; швидких поворотів (скани без карти): %d, "
                "повторних прив'язок до карти після поворотів: %d\n"
                "- файли: map.pgm + map.yaml (формат ROS map_server), map.svg, trail.csv, keyframes.csv, loops.csv\n" % (
                    st["area_m2"], st["scans"], 100 * st["icp_share"], st["map_fix"], st.get("nodes", 0), st.get("loops", 0),
                    st.get("spin", 0), st.get("reanchor", 0)), encoding="utf-8")
            zp = RESULTS / (outdir.name + ".zip")
            with zipfile.ZipFile(zp, "w", zipfile.ZIP_DEFLATED) as z:
                for f in outdir.iterdir():
                    z.write(f, Path(outdir.name) / f.name)
            self.log_line("Карту збережено: %s" % zp.name)
            return True, zp.name
        else:
            return False, "невідома дія"
        return True, ""

    # test --------------------------------------------------------------------------
    def start_test(self, body):
        if self.test_running:
            return False, "тест уже виконується"
        if self.learn.get("running") and not body.get("bg_ok"):
            return False, "триває навчання моделей (навантажує процесор) — дочекайтеся або зупиніть його"
        if self.paper_job.get("running"):
            return False, "формується зведення — зачекайте кілька секунд"
        if self.explorer.running or self.nav.running:
            return False, "триває автоматична поїздка (карта) — зупиніть її"
        if not self.mcu or self.mcu.dead:
            return False, "ESP32 не підключено"
        checks = body.get("checks") or []
        if len(checks) < 3 or not all(checks):
            return False, "підтвердіть усі пункти підготовки"
        v = self.mcu.value(core.VOLT_NAMES, 5.0)
        if v is not None and v < BATT_MIN_V and not self.args.demo:
            return False, "батарея %.2f В < %.1f В — зарядіть" % (v, BATT_MIN_V)
        if body.get("surface"):
            self.set_surface(body.get("surface"))
        modes = ("full", "quick", "connection") + tuple(core.TEST_MODES)
        mode = body.get("mode") if body.get("mode") in modes else "full"
        if mode in core.TEST_MODES and not (self.lidar and self.lidar.scan_hz()):
            return False, "для цього тесту потрібен LiDAR зі свіжими сканами"

        def num(key, default):
            try:
                return float(body.get(key, default))
            except (TypeError, ValueError):
                return default

        auto = bool(body.get("autonomous"))
        if auto and mode == "marks":
            return False, "тест «З» потребує людини (мітки на підлозі) — вимкніть автономний режим"
        opts = {"mode": mode, "surface": str(body.get("surface") or "плитка")[:60], "autonomous": auto,
                "track_mm": num("track_mm", 128.0), "lidar_offset_mm": num("lidar_offset_mm", 10.0),
                "notes": str(body.get("notes") or "")[:300], "battery_v_start": v,
                "pi_power_at_start": self.power, "wifi_at_start": dict(self.net),
                "omega_max": 250.0, "tilt_max": 30.0, "guard_m": 0.30, "demo": bool(self.args.demo),
                "analysis": not body.get("defer_analysis"), "out_dir": str(RESULTS), "ui": "web",
                "short": bool(body.get("short")), "fast": bool(body.get("fast"))}
        md = self.model()
        if mode in ("heading", "turns", "route", "goto", "marks") and not self.args.demo and not body.get("force") and (
                not self.has_ident()):
            return False, ("на покритті «%s» ще немає ідентифікації. Спершу «Повна ідентифікація» (11 хв): вона вимірює, "
                           "як ровер повертає на цьому покритті, і кут кріплення лідара. Без неї бічне відхилення має "
                           "похибку ≈2 см/м на кожен градус, а повороти «за часом» — до 100°." % self.surface())
        for k in MODEL_KEYS:
            if md.get(k) is not None:
                opts[k] = md[k]
        opts["model_used"] = {k: md.get(k) for k in MODEL_KEYS if md.get(k) is not None}
        if getattr(self, "clock_offset", 0.0):
            opts["phone_offset_s"] = round(self.clock_offset)
            opts["phone_time"] = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(time.time() + self.clock_offset))
        if md.get("coast_add") is not None:
            opts["coast_add"] = md["coast_add"]
        # v2.10: where the model came from — the summary checks that model-dependent results used this surface's model
        opts["model_src"] = md.get("source")
        opts["model_ident"] = md.get("ident")
        src = md.get("source")
        if src and (RESULTS / Path(src).stem / "run_meta.json").exists():
            try:
                opts["model_src_surface"] = (json.loads((RESULTS / Path(src).stem / "run_meta.json").read_text(
                    encoding="utf-8")).get("options") or {}).get("surface")
            except (OSError, ValueError):
                pass
        lz = self.surf_entry().get("learn")
        if lz and (RESULTS / lz).exists():
            opts["learn_zip"] = str(RESULTS / lz)
        opts["surface"] = self.surface()
        if body.get("home_ref"):
            opts["home_ref"] = body["home_ref"]
            opts["series"] = body.get("series")
        self.conf["last_form"] = {k: opts[k] for k in ("surface", "track_mm", "lidar_offset_mm")}
        save_conf(self.conf)
        self.jog_stop()
        self.stop_flag = False
        self.progress = {}
        self.pending = None
        self.paused = None
        self.test_opts = opts
        self.test_started = time.time()
        self.test_running = True
        self.last_result = None
        self.heartbeat()

        def worker():
            try:
                self.log_line("=== СТАРТ тесту: режим %s%s%s ===" % (mode, " (скорочено)" if opts["short"] else "",
                                                                   " · АВТОНОМНО" if opts["autonomous"] else ""))
                if opts["model_used"]:
                    self.log_line("Модель з попередніх тестів: %s" % json.dumps(opts["model_used"]))
                res = core.run_session(opts, WebUI(self), self.mcu, self.lidar, emu=self.emu,
                                       lidar_info=self.lidar_info)
                res["t"] = time.time()
                res["summary_short"] = summarize(res.get("summary"))
                res["name"] = Path(res["zip"]).name
                res["mode"] = mode
                if not opts["analysis"] and not res.get("aborted"):
                    if mode == "heading":
                        self._axis_from_events(res["outdir"])
                    if mode == "goto":
                        self._coast_from_events(res["outdir"])
                    self.bg_analyze(res["outdir"], mode)
                    self.log_line("Аналіз «%s» — у фоні, ровер їде далі" % res["name"])
                elif not res.get("summary") and not res.get("aborted"):
                    res["analysis_failed"] = True
                    self.log_line("! АНАЛІЗ НЕ ВДАВСЯ: %s. Сирі дані збережено. %s Натисніть «Повторити аналіз» у «Результатах» "
                                  "(після оновлення програми)." % (res["name"], "Модель покриття НЕ оновлено." if mode in
                                                                   ("full", "quick", "arcs", "heading") else ""))
                self.last_result = res
                try:
                    self._learn_model(res, mode)
                except Exception as e:
                    self.error("model", e)
            except Exception as e:
                self.error("test", e)
                self.last_result = {"t": time.time(), "aborted": "error: %r" % e}
            finally:
                try:
                    if self.mcu:
                        self.mcu.stop_motors()
                        self.mcu.send({"T": 131, "cmd": 1})
                except Exception:
                    pass
                self.test_running = False
                self.pending = None
                self.paused = None
                self.oled_last = None

        self.test_thread = threading.Thread(target=worker, daemon=True)
        self.test_thread.start()
        return True, ""

    def answer_pending(self, answer, pid):
        p = self.pending
        if not p or (pid and pid != p.get("id")):
            return False, "немає запиту або він застарів"
        self.answer = answer
        self.answer_ev.set()
        self.heartbeat()
        return True, ""

    def emergency_stop(self, source="web"):
        self.stop_flag = bool(self.test_running)
        if self.suite.get("running"):
            self.suite["stop"] = "СТОП"
            if self.learn.get("running"):
                self.stop_learn()
        self.explorer.stop("СТОП")
        self.nav.stop("СТОП")
        self.drive.stop()
        if self.mcu:
            self.mcu.emergency_stop()
        self.log_line("!!! СТОП (%s)" % source)
        if self.pending:
            self.answer_ev.set()

    def reset_estop(self):
        if self.mcu:
            self.mcu.estop = False
        self.log_line("Аварійну зупинку скинуто")
        return True, ""

    # state -----------------------------------------------------------------------
    def state(self, authed):
        m = self.mcu
        lid = self.lidar
        dev = {"status": self.dev_status, "released": self.released, "connecting": self.connecting,
               "mcu_port": m.path if m else None, "mcu": m.health() if m else None,
               "lidar_port": lid.path if lid else None,
               "lidar_hz": round(lid.scan_hz(), 1) if lid and lid.scan_hz() else None,
               "lidar": lid.status() if lid else None, "lidar_busy": self.lidar_busy,
               "lidar_check": self.lidar_check,
               "lidar_info": lid.info if lid else None}
        imu = {}
        if m:
            for k, names in (("yaw", core.YAW_NAMES), ("gz", core.GZ_NAMES), ("roll", core.ROLL_NAMES),
                             ("pitch", core.PITCH_NAMES), ("volt", core.VOLT_NAMES)):
                v = m.value(names, 3.0)
                imu[k] = round(v, 2) if v is not None else None
            w = m.yaw_rate_dps()
            imu["yaw_rate"] = round(w, 1) if w is not None else None
            tl = m.tilt_deg()
            imu["tilt"] = round(tl, 1) if tl is not None else None
            imu["estop"] = m.estop
            imu["cmd"] = list(m.cmd)
        near = None
        if self.jog_guard:
            g = self.jog_guard.nearest()
            if g:
                near = {"m": round(g["nearest_m"], 3) if g["nearest_m"] else None,
                        "bearing": round(g["bearing_deg"], 1) if g["bearing_deg"] is not None else None,
                        "blocked": g["blocked"]}
        res = None
        if self.last_result:
            res = {k: self.last_result.get(k) for k in ("name", "aborted", "summary_short", "t", "mode")}
        return {"version": core.VERSION, "demo": bool(self.args.demo), "authed": authed,
                "clock_msg": getattr(self, "clock_msg", None),
                "service": {"uptime_s": int(time.time() - self.started), "starts": self.conf.get("starts"),
                            "pid": os.getpid(), "under_systemd": bool(os.getenv("INVOCATION_ID"))},
                "net": self.net, "power": self.power, "port": self.port, "oled": self.oled_lines(),
                "devices": dev, "imu": imu, "near": near, "jog_info": self.drive.info,
                "link_ok": self.link_ok(), "batt_min_v": BATT_MIN_V, "errors": list(self.errors)[-5:],
                "form": self.conf.get("last_form"),
                "update": {"running": self.update.get("running"), "log": self.update.get("log", [])[-30:],
                           "result": self.update.get("result"), "t": self.update.get("t")},
                "backups": upd.list_backups(HERE)[:5], "last_update": _last_update(),
                "test": {"running": self.test_running, "progress": self.progress, "pending": self.pending,
                         "paused": self.paused, "started": self.test_started, "opts": self.test_opts,
                         "elapsed": round(time.time() - self.test_started, 1) if self.test_started and self.test_running else None},
                "result": res, "results": list_results(),
                "wifi": self.wifi_state(), "space": self.space() if authed else None,
                "tests_info": self.tests_info(), "model": self.model(),
                "learn": self.learn_state(), "dataset_runs": len(self.dataset_runs(self.surface())) if authed else None,
                "drive": dict(self.drive.state(), ranking=self._rank_cached()), "odom": self.odom.state(),
                "surface": self.surface(),
                "explore": self.explorer.status(), "nav": self.nav.status(),
                "online": self.freedrive.state() if authed else None,
                "surfaces": sorted({(e.get("name") or k) for k, e in self.surfaces().items()} | {self.surface()}),
                "surface_learn": self.surf_entry().get("learn"),
                "surfaces_info": [{"name": e.get("name") or k, "ident": bool((e.get("model") or {}).get("spin_table")) and
                                   (e.get("model") or {}).get("ident") == "full",
                                   "learn": bool(e.get("learn"))} for k, e in sorted(self.surfaces().items())],
                "has_ident": self.has_ident(), "suite": self.suite_state(),
                "reanalysis": {k: self.reanalysis.get(k) for k in ("running", "name", "msg")} if self.reanalysis else None,
                "console": {"busy": self.console.busy(), "history": self.console.history[:15],
                            "quick": net.QUICK_COMMANDS},
                "demo_oled": (list(self.emu.oled) + [self.emu.oled_writes]) if self.emu else None,
                "demo_lidar_pose": list(self.emu._lidar_pose()) if self.emu else None,
                "logs": [list(x) for x in list(self.logs)[-60:]]}

    def lidar_points(self):
        sc = self.lidar.last_scan if self.lidar else None
        if not sc:
            return {"pts": [], "age": None}
        pts = []
        step = max(1, len(sc["a"]) // 420)
        for i in range(0, len(sc["a"]), step):
            d = sc["d"][i]
            if d <= 0:
                continue
            th = -math.radians(sc["a"][i])
            r = d / 1000.0
            pts.append([round(r * math.cos(th), 3), round(r * math.sin(th), 3)])
        out = {"pts": pts, "age": round(core.now() - sc["t1"], 2)}
        try:
            out["pred"] = self.drive.predict_path()
        except Exception as e:
            self.error("predict", e)
        return out

    # diagnostics ---------------------------------------------------------------------
    def diag_zip(self):
        bio = io.BytesIO()
        cmds = [
            ("system.txt", [["uname", "-a"], ["cat", "/etc/os-release"], ["uptime"], ["vcgencmd", "get_throttled"],
                            ["vcgencmd", "measure_volts"], ["vcgencmd", "measure_temp"], ["free", "-h"], ["df", "-h", "/"]]),
            ("wifi.txt", [["ip", "addr"], ["ip", "route"], ["iw", "dev", "wlan0", "link"],
                          ["iw", "dev", "wlan0", "get", "power_save"], ["nmcli", "general"], ["nmcli", "device"],
                          ["nmcli", "-f", "NAME,TYPE,DEVICE,AUTOCONNECT,AUTOCONNECT-PRIORITY", "connection"],
                          ["nmcli", "-f", "SSID,SIGNAL,CHAN,SECURITY", "dev", "wifi", "list"],
                          ["rfkill", "list"]]),
            ("usb.txt", [["lsusb"], ["ls", "-l", "/dev/serial/by-id/"], ["ls", "-l", "/dev/"]]),
            ("journal_rover.txt", [["journalctl", "-u", "rover-test", "-b", "-n", "600", "--no-pager"]]),
            ("journal_network.txt", [["journalctl", "-u", "NetworkManager", "-u", "wpa_supplicant", "-b", "-n", "400", "--no-pager"]]),
            ("journal_kernel.txt", [["journalctl", "-k", "-b", "-n", "400", "--no-pager"]]),
        ]
        with zipfile.ZipFile(bio, "w", zipfile.ZIP_DEFLATED) as z:
            for fname, group in cmds:
                parts = []
                for c in group:
                    rc, out = _run_full(c, 15)
                    parts.append("$ %s   (rc=%s)\n%s\n" % (" ".join(c), rc, out))
                z.writestr(fname, "\n".join(parts))
            try:
                obp = _run(["nmcli", "-s", "connection", "show", WIFI_SSID], 10)
                obp = re.sub(r"(psk:\s*).*", r"\1<приховано>", obp)
                z.writestr("wifi_obp_profile.txt", obp)
            except Exception:
                pass
            z.writestr("service_state.json", json.dumps(self.state(True), ensure_ascii=False, indent=1, default=str))
            z.writestr("service_log.txt", "\n".join("%s  %s" % (t, l) for _, t, l in self.logs))
            if self.lidar_check.get("report"):
                z.writestr("lidar_check.txt", self.lidar_check["report"])
            z.writestr("config.json", json.dumps({k: v for k, v in self.conf.items() if k != "pin"}, ensure_ascii=False, indent=1))
        return bio.getvalue()

    def shutdown(self):
        self.running = False
        try:
            if self.mcu:
                self.mcu.stop_motors()
        except Exception:
            pass
        with self.dev_lock:
            self._disconnect()
        if self.emu:
            self.emu.stop()


def _last_update():
    try:
        d = json.loads((CONF_DIR / "last_update.json").read_text(encoding="utf-8"))
        if time.time() - d.get("t_done", 0) < 6 * 3600:
            return d
    except Exception:
        pass
    return None


def summarize(S):
    if not S:
        return None
    sm = S.get("spin_model") or {}
    ln = S.get("lines") or {}
    out = {
        "warnings": S.get("warnings", [])[:8],
        "spin_gain_dps_per_u": [sm.get(d, {}).get("gain_dps_per_u") for d in ("ccw", "cw")],
        "spin_deadzone_u": [sm.get(d, {}).get("deadzone_u") for d in ("ccw", "cw")],
        "saturation_u": [sm.get(d, {}).get("saturation_u_est") for d in ("ccw", "cw")],
        "tau_s": sm.get("tau_on_s_median"), "delay_s": sm.get("delay_on_s_median"),
        "icr_centre_m": sm.get("icr_from_geometric_centre_m"),
        "line_gain_mps_per_u": ln.get("gain_mps_per_u") or ln.get("gain_mps_per_u_single_level"),
        "line_deadzone_u": ln.get("deadzone_u"),
        "lidar_forward_deg": ln.get("lidar_forward_axis_deg_ccw"),
        "chi": (S.get("effective_track") or {}).get("chi"),
        "chiB_m": (S.get("effective_track") or {}).get("chiB_m"),
        "imu": (S.get("protocol") or {}).get("imu_strategy", {}) and (S["protocol"]["imu_strategy"] or {}).get("strategy"),
        "lidar_repeat_mm": ((S.get("lidar") or {}).get("static_pose_repeatability") or {}).get("std_x_mm"),
    }
    T = S.get("tests")
    if T:
        rows = []
        if T.get("k_delta_recommended"):
            g = T.get("heading_gains_recommended") or {}
            rows.append(["k_Δ (поворот у русі), рад/с на од.", T["k_delta_recommended"]])
            rows.append(["рекомендовані kp / ki регулятора курсу, 1/рад", "%s / %s" % (g.get("kp_per_rad"), g.get("ki_per_rad_s"))])
        hs = T.get("heading_stats") or {}
        if hs:
            f = lambda md: ((hs.get(md) or {}).get("lateral_cm_per_m") or {}).get("mean_abs")
            rows.append(["бічне відхилення, см/м: без корекції / гіроскоп / гіроскоп + LiDAR",
                         "%s / %s / %s" % (f("open"), f("closed"), f("fused") if "fused" in hs else "—")])
            for k, v in (T.get("heading_pairs") or {}).items():
                c = v.get("lateral_cm_per_m") or {}
                x, y = k.split("_vs_")
                rows.append(["%s → %s: разів (p)" % ({"open": "без корекції", "closed": "гіроскоп", "fused": "гіроскоп + LiDAR"}[x],
                                                     {"open": "без корекції", "closed": "гіроскоп", "fused": "гіроскоп + LiDAR"}[y]),
                             "%s (p=%s)" % (c.get("ratio"), c.get("p"))])
        c = T.get("turn_compare")
        if c:
            rows.append(["похибка кута, °: за часом / за гіроскопом",
                         "%s / %s" % (c.get("time_mean_abs_deg"), c.get("gz_mean_abs_deg"))])
            rows.append(["покращення, разів (p)", "%s (p=%s)" % (c.get("improvement_x"), c.get("mann_whitney_p"))])
        rs = T.get("route_stats")
        if rs:
            f = lambda md: ((rs.get(md) or {}).get("end_error_m") or {}).get("mean_abs")
            rows.append(["похибка повернення в старт, м: без корекції / гіроскоп / гіроскоп + LiDAR",
                         "%s / %s / %s" % (f("open"), f("closed"), f("fused") if "fused" in rs else "—")])
        if T.get("episodes"):
            rows.append(["епізодів датасету", len(T["episodes"])])
        for n, st in (T.get("goto_stats") or {}).items():
            a, b, fu = st.get("arrival_err_cm") or {}, st.get("prediction_err_cm") or {}, st.get("fused_err_cm") or {}
            rows.append(["%s: до цілі без корекції / з корекцією, см" % n.split(" (")[0],
                         "%s / %s (від прогнозу %s)" % (a.get("mean"), fu.get("mean", "—"), b.get("mean"))])
        if T.get("marks") is not None:
            ok = [m for m in T["marks"] if m.get("static")]
            rows.append(["міток записано", "%d з %d" % (len(ok), len(T["marks"]))])
        out["tests"] = rows
    return out


_RES_META = {}


def _result_meta(f):
    """mode / short / aborted of a result folder (cached by name+mtime)."""
    key = (f.name, f.stat().st_mtime)
    if key in _RES_META:
        return _RES_META[key]
    out = {"mode": "full_export" if f.name.startswith("full_export_") else None, "short": False, "aborted": None}
    try:
        m = json.loads((RESULTS / f.stem / "run_meta.json").read_text(encoding="utf-8"))
        o = m.get("options") or {}
        out = {"mode": o.get("mode"), "short": bool(o.get("short")), "aborted": m.get("aborted"),
               "surface": o.get("surface")}
    except Exception:
        pass
    _RES_META[key] = out
    return out


def list_results():
    out = []
    try:
        ex = CTL.paper_exclude() if CTL else set()
        for f in sorted(RESULTS.glob("*.zip"), key=lambda p: p.stat().st_mtime, reverse=True)[:30]:
            st = f.stat()
            out.append(dict({"name": f.name, "size_mb": round(st.st_size / 1e6, 2),
                             "time": time.strftime("%d.%m %H:%M", time.localtime(st.st_mtime)),
                             "has_report": (RESULTS / f.stem / "report.md").exists(), "excluded": f.name in ex,
                             "analysis_error": (RESULTS / f.stem / "analysis_error.txt").exists(),
                             "has_html": (RESULTS / f.stem / "index.html").exists()}, **_result_meta(f)))
    except Exception:
        pass
    return out


# ============================================================================
#  HTTP
# ============================================================================
CTL = None


class Handler(BaseHTTPRequestHandler):
    server_version = "RoverTest/" + core.VERSION

    def log_message(self, fmt, *args):
        pass

    def _send(self, code, body, ctype="application/json; charset=utf-8", extra=None):
        if isinstance(body, (dict, list)):
            body = json.dumps(body, ensure_ascii=False).encode("utf-8")
        elif isinstance(body, str):
            body = body.encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        for k, v in (extra or {}).items():
            self.send_header(k, v)
        self.end_headers()
        self.wfile.write(body)

    def _send_file(self, path, name, ctype="application/zip"):
        """Large files (full archive, pack parts) are streamed in 1 MB blocks instead of being read into memory."""
        size = path.stat().st_size
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(size))
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Disposition", 'attachment; filename="%s"' % name)
        self.end_headers()
        with open(path, "rb") as f:
            while True:
                b = f.read(1 << 20)
                if not b:
                    break
                try:
                    self.wfile.write(b)
                except (BrokenPipeError, ConnectionResetError):
                    return

    def _authed(self):
        ip = self.client_address[0]
        pin = self.headers.get("X-Pin", "")
        if not pin or CTL.pin_blocked(ip):
            return False
        if pin == CTL.pin:
            return True
        CTL.pin_fail(ip)
        return False

    def _body(self):
        n = int(self.headers.get("Content-Length") or 0)
        if n <= 0 or n > 100000:
            return {}
        try:
            return json.loads(self.rfile.read(n).decode("utf-8"))
        except Exception:
            return {}

    def do_GET(self):
        u = urllib.parse.urlparse(self.path)
        q = urllib.parse.parse_qs(u.query)
        if u.path in ("/", "/index.html"):
            return self._send(200, INDEX_HTML, "text/html; charset=utf-8")
        if u.path == "/api/state":
            a = self._authed()
            if a:
                CTL.heartbeat()
                ct = (q.get("ct") or [None])[0]
                if ct:
                    CTL.sync_clock(ct)
            return self._send(200, CTL.state(a))
        if u.path == "/api/shell":
            if not self._authed():
                return self._send(403, {"ok": False, "err": "потрібен PIN"})
            CTL.heartbeat()
            return self._send(200, CTL.console.state((q.get("since") or ["0"])[0]))
        if u.path == "/api/map":
            if not self._authed():
                return self._send(403, {"ok": False, "err": "потрібен PIN"})
            CTL.heartbeat()
            return self._send(200, CTL.odom.state(with_map=True))
        if u.path == "/api/lidar":
            if self._authed():
                CTL.heartbeat()
            return self._send(200, CTL.lidar_points())
        if u.path == "/api/relabel":
            return self._send(200, {"runs": CTL.relabel_list(), "state": {k: v for k, v in (getattr(CTL, "relabel", None) or {}).items()},
                                    "surfaces": sorted({(e.get("name") or k) for k, e in CTL.surfaces().items()})})
        if u.path == "/api/paper":
            if not self._authed():
                return self._send(403, {"ok": False, "err": "потрібен PIN"})
            CTL.heartbeat()
            return self._send(200, CTL.paper_info())
        if u.path == "/api/suite_plan":
            if not self._authed():
                return self._send(403, {"ok": False, "err": "потрібен PIN"})
            return self._send(200, CTL.suite_plan((q.get("preset") or ["missing"])[0]))
        if u.path == "/api/truth":
            if not self._authed():
                return self._send(403, {"ok": False, "err": "потрібен PIN"})
            return self._send(200, CTL.truth_get((q.get("name") or [""])[0]))
        if u.path == "/api/paper_html":
            name = Path((q.get("name") or [""])[0]).name
            p = RESULTS / Path(name).stem / "index.html"
            if name.startswith("paper_") and p.exists():
                return self._send(200, p.read_text(encoding="utf-8"), "text/html; charset=utf-8")
            zp = RESULTS / (Path(name).stem + ".zip")
            if name.startswith("paper_") and zp.exists():           # folder gone: read the page from the ZIP
                try:
                    with zipfile.ZipFile(zp) as z:
                        inner = next((n for n in z.namelist() if n.endswith("/index.html")), None)
                        if inner:
                            return self._send(200, z.read(inner).decode("utf-8"), "text/html; charset=utf-8")
                except (zipfile.BadZipFile, OSError):
                    pass
            return self._send(404, "Зведення %s не знайдено — сформуйте його ще раз." % name, "text/plain; charset=utf-8")
        if u.path == "/api/report":
            name = Path((q.get("name") or [""])[0]).name
            p = RESULTS / Path(name).stem / "report.md"
            if not name or not p.exists():
                return self._send(404, {"ok": False, "err": "звіту немає"})
            return self._send(200, p.read_text(encoding="utf-8"), "text/plain; charset=utf-8")
        if u.path == "/api/diag":
            if (q.get("pin") or [""])[0] != CTL.pin and not self._authed():
                return self._send(403, {"ok": False, "err": "потрібен PIN"})
            name = "rover_diag_%s.zip" % time.strftime("%Y%m%d_%H%M%S")
            return self._send(200, CTL.diag_zip(), "application/zip",
                              {"Content-Disposition": 'attachment; filename="%s"' % name})
        if u.path.startswith("/results/"):
            name = Path(urllib.parse.unquote(u.path[len("/results/"):])).name
            p = RESULTS / name
            if not name.endswith(".zip") or not p.exists():
                return self._send(404, "Файл %s не знайдено (можливо, видалено або ще формується)." % name,
                                  "text/plain; charset=utf-8")
            return self._send_file(p, name)
        if u.path.startswith("/pack/"):
            name = Path(urllib.parse.unquote(u.path[len("/pack/"):])).name
            p = RESULTS / rp.PACK_DIR / name
            if not name.endswith(".zip") or not p.exists():
                return self._send(404, "Частину пакета %s не знайдено." % name, "text/plain; charset=utf-8")
            return self._send_file(p, name)
        return self._send(404, {"ok": False})

    def do_POST(self):
        u = urllib.parse.urlparse(self.path)
        if u.path == "/api/update":
            if not self._authed():
                return self._send(403, {"ok": False, "err": "потрібен PIN з екрана ровера"})
            n = int(self.headers.get("Content-Length") or 0)
            if n <= 0 or n > upd.MAX_ZIP:
                return self._send(413, {"ok": False, "err": "порожній або завеликий файл", "log": []})
            data = self.rfile.read(n)
            CTL.heartbeat()
            ok, err, log = CTL.do_update(data)
            return self._send(200 if ok else 409, {"ok": ok, "err": err, "log": log})
        b = self._body()
        if u.path == "/api/stop":                      # STOP works without PIN
            CTL.emergency_stop("кнопка СТОП")
            return self._send(200, {"ok": True})
        if u.path == "/api/auth":
            ip = self.client_address[0]
            if CTL.pin_blocked(ip):
                return self._send(429, {"ok": False, "err": "забагато спроб — зачекайте 2 хв"})
            ok = str(b.get("pin", "")) == CTL.pin
            if not ok:
                CTL.pin_fail(ip)
            return self._send(200 if ok else 403, {"ok": ok})
        if not self._authed():
            return self._send(403, {"ok": False, "err": "потрібен PIN з екрана ровера"})
        CTL.heartbeat()
        ok, err = True, ""
        if u.path == "/api/start":
            ok, err = CTL.start_test(b)
        elif u.path == "/api/answer":
            ok, err = CTL.answer_pending(b.get("answer"), b.get("id"))
        elif u.path == "/api/reset_estop":
            ok, err = CTL.reset_estop()
        elif u.path == "/api/jog":
            ok, err = CTL.jog_cmd(b.get("L", 0), b.get("R", 0))
        elif u.path == "/api/jog_stop":
            CTL.jog_stop()
        elif u.path == "/api/drive":
            ok, err = CTL.drive_cmd(b.get("f", 0), b.get("t", 0))
        elif u.path == "/api/drive_cfg":
            ok, err = CTL.drive_cfg(b)
        elif u.path == "/api/online":
            ok, err = CTL.online_cmd(b)
        elif u.path == "/api/guard":
            ok, err = CTL.set_guard(b.get("on", True))
        elif u.path == "/api/nav":
            ok, err = CTL.nav_cmd(b)
        elif u.path == "/api/surface":
            ok, err = CTL.set_surface(b.get("name"))
        elif u.path == "/api/map":
            ok, res = CTL.map_cmd(b)
            if ok and res:
                return self._send(200, {"ok": True, "zip": res})
            err = res
        elif u.path == "/api/reconnect":
            ok, err = CTL.reconnect()
        elif u.path == "/api/release":
            ok, err = CTL.release()
        elif u.path == "/api/lidar_check":
            ok, err = CTL.start_lidar_check()
        elif u.path == "/api/demo_reboot" and CTL.args.demo and CTL.emu:
            CTL.emu.reboot()
        elif u.path == "/api/shell":
            ok, res = CTL.shell_start(b)
            return self._send(200 if ok else 409, {"ok": ok, "id": res} if ok else {"ok": False, "err": res})
        elif u.path == "/api/shell_kill":
            ok = CTL.console.kill()
            err = "" if ok else "нічого не виконується"
        elif u.path == "/api/wifi":
            ok, res = CTL.wifi_action(b)
            if isinstance(res, dict):
                return self._send(200, dict(res, ok=True))
            err = res
            if ok:
                return self._send(200, {"ok": True, "msg": res})
        elif u.path == "/api/learn":
            ok, err = CTL.start_learn("research" if b.get("kind") == "research" else "learn")
        elif u.path == "/api/paper":
            ok, err = CTL.start_paper(b.get("kind") if b.get("kind") in ("open_data", "full", "pack", "pack_new") else "paper")
        elif u.path == "/api/reanalyze":
            ok, err = CTL.reanalyze(b.get("name"))
        elif u.path == "/api/suite":
            if b.get("action") == "stop":
                ok, err = CTL.stop_suite()
            else:
                ok, err = CTL.start_suite(b)
        elif u.path == "/api/relabel":
            ok, err = CTL.relabel_runs(b.get("names") or [], b.get("surface"))
        elif u.path == "/api/paper_include":
            ok, err = CTL.set_paper_include(b.get("name"), bool(b.get("include")))
        elif u.path == "/api/truth":
            ok, res = CTL.save_truth(b)
            if ok:
                return self._send(200, {"ok": True, "eval": res})
            err = res
        elif u.path == "/api/learn_stop":
            ok, err = CTL.stop_learn()
        elif u.path == "/api/model_reset":
            ok, err = CTL.reset_model()
        elif u.path == "/api/rollback":
            ok, err = CTL.rollback(str(b.get("name", "")))
        elif u.path == "/api/restart":
            if CTL.test_running:
                ok, err = False, "спершу зупиніть тест (СТОП)"
            else:
                threading.Thread(target=restart_program, daemon=True).start()
        elif u.path == "/api/power":
            if CTL.test_running:
                ok, err = False, "спершу зупиніть тест"
            elif CTL.args.demo:
                ok, err = False, "у демо-режимі вимкнення недоступне"
            else:
                action = "poweroff" if b.get("action") == "shutdown" else "reboot"
                CTL.log_line("Система: %s" % action)
                if CTL.mcu:
                    CTL.mcu.stop_motors()
                    CTL.mcu.oled(["Rover Test", "Vymykayus..." if action == "poweroff" else "Perezavantazhennya", "", ""])
                r = subprocess.run(["sudo", "-n", "/usr/bin/systemctl", action], capture_output=True, text=True)
                ok, err = r.returncode == 0, (r.stderr or "").strip()[:200]
        else:
            return self._send(404, {"ok": False})
        return self._send(200 if ok else 409, {"ok": ok, "err": err})


# ============================================================================
#  Page
# ============================================================================
INDEX_HTML = r"""<!DOCTYPE html>
<html lang="uk"><head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1">
<title>WAVE ROVER</title>
<style>
:root{--bg:#f4f5f7;--card:#fff;--ink:#1d2330;--mut:#667085;--line:#e3e6ea;--ok:#1a7f37;--warn:#b54708;--bad:#c4320a;--acc:#2554c7;--side:#161b26}
*{box-sizing:border-box}body{margin:0;font:15px/1.4 system-ui,-apple-system,"Segoe UI",Roboto,sans-serif;background:var(--bg);color:var(--ink);padding-bottom:92px}
header{position:sticky;top:0;z-index:20;background:#1d2330;color:#fff;padding:8px 12px;display:flex;align-items:center;gap:10px}
header h1{font-size:16px;margin:0;font-weight:650;white-space:nowrap}
#burger{background:none;padding:4px 8px;font-size:22px;line-height:1;color:#fff}
.chips{display:flex;gap:5px;flex:1;overflow-x:auto;justify-content:flex-start;flex-wrap:nowrap;scrollbar-width:none}
.chip{font-size:12px;border-radius:10px;padding:2px 8px;background:#2a3346;white-space:nowrap}
.chip.ok{background:#14532d;color:#bbf7d0}.chip.warn{background:#78350f;color:#fde68a}.chip.bad{background:#7f1d1d;color:#fecaca}
.dot{width:11px;height:11px;border-radius:50%;background:#888;display:inline-block;flex:0 0 auto}.dot.ok{background:#3ccf6e}.dot.bad{background:#ff5a3c}
nav{position:fixed;top:0;bottom:0;left:0;width:230px;background:var(--side);color:#cbd5e1;z-index:30;transform:translateX(-100%);transition:transform .2s;padding:12px 0;overflow:auto}
nav.open{transform:none}
nav .brand{padding:6px 18px 14px;color:#fff;font-weight:650}
nav a{display:flex;gap:10px;align-items:center;padding:11px 18px;color:#cbd5e1;text-decoration:none;font-size:15px}
nav a.act{background:#2554c7;color:#fff}nav a .n{margin-left:auto;font-size:11px;background:#f59e0b;color:#111;border-radius:8px;padding:0 6px}
#scrim{position:fixed;inset:0;background:rgba(0,0,0,.35);z-index:25;display:none}#scrim.on{display:block}
main{max-width:860px;margin:0 auto;padding:12px}
#banner{display:none;background:#c4320a;color:#fff;padding:10px 14px;font-weight:600}
.card{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:14px;margin-bottom:12px}
.card h2{font-size:16px;margin:0 0 10px;font-weight:650}
h3.grp{font-size:12px;margin:14px 0 4px;color:var(--mut);text-transform:uppercase;letter-spacing:.05em}
.grid{display:grid;grid-template-columns:repeat(auto-fill,minmax(150px,1fr));gap:8px}
.tile{border:1px solid var(--line);border-radius:8px;padding:8px 10px}.tile .k{font-size:12px;color:var(--mut)}.tile .v{font-size:16px;font-weight:600;font-variant-numeric:tabular-nums}
.ok{color:var(--ok)}.warn{color:var(--warn)}.bad{color:var(--bad)}.mut{color:var(--mut)}
label{display:block;margin:6px 0}input[type=text],input[type=number],input[type=password]{width:100%;padding:9px;border:1px solid #c9ced6;border-radius:7px;font-size:15px}
.row{display:flex;gap:10px;flex-wrap:wrap}.row>*{flex:1;min-width:130px}
button{font:inherit;border:0;border-radius:8px;padding:11px 14px;background:var(--acc);color:#fff;font-weight:600;cursor:pointer;touch-action:manipulation}
button.sec{background:#e8ebf0;color:var(--ink)}button.danger{background:var(--bad)}button:disabled{opacity:.45;cursor:not-allowed}
.checks label{display:flex;gap:10px;align-items:flex-start;padding:8px 0;border-bottom:1px solid var(--line)}.checks input{width:22px;height:22px;margin:0;flex:0 0 auto}
.bar{height:14px;background:#e8ebf0;border-radius:7px;overflow:hidden}.bar>div{height:100%;background:var(--acc);width:0;transition:width .3s}
.stages{list-style:none;padding:0;margin:10px 0}.stages li{padding:3px 0;display:flex;gap:8px}
.ask{border:2px solid var(--warn);background:#fff7ed;border-radius:10px;padding:14px;margin:10px 0}.ask h3{margin:0 0 6px;font-size:16px}
#gask{position:fixed;left:10px;right:10px;bottom:86px;z-index:15;max-width:640px;margin:0 auto;box-shadow:0 6px 30px rgba(0,0,0,.25)}
@media(min-width:960px){#gask{left:240px}}
.stopbar{position:fixed;left:0;right:0;bottom:0;padding:10px 12px;background:rgba(29,35,48,.97);z-index:18;display:flex;gap:10px;align-items:center}
.stopbar button{flex:1;font-size:22px;padding:16px;background:#e02d1b;letter-spacing:1px}
.stopbar .reset{flex:0 0 auto;font-size:14px;padding:16px 12px;background:#f3b400;color:#1d2330}
pre{background:#0f1420;color:#d6deeb;padding:10px;border-radius:8px;overflow:auto;max-height:320px;font-size:12px;white-space:pre-wrap;margin:8px 0 0}
.pad{display:grid;grid-template-columns:repeat(3,68px);grid-template-rows:repeat(3,58px);gap:8px;justify-content:center;margin:10px 0;user-select:none;-webkit-user-select:none}
.pad button{font-size:22px;padding:0}.pad .c{background:#e8ebf0;color:var(--mut);font-size:11px}
.pad8 button{font-size:24px}#mapcv{background:#cdcdcd;cursor:crosshair}.mmode{display:flex;gap:6px;margin:6px 0}.mmode button{flex:1;background:#e8ebf0;color:var(--ink);padding:9px 6px;font-size:14px}.mmode button.on{background:var(--acc);color:#fff}
label.opt{display:flex;gap:10px;align-items:flex-start;margin-top:8px;font-size:14px}label.opt input{width:22px;height:22px;flex:0 0 22px;margin-top:1px}
.suite li{list-style:none;padding:3px 0}.suite ul{padding:0;margin:6px 0}.suite .cur{font-weight:650}
table.cov td,table.cov th{text-align:center;padding:5px 6px}table.cov td:first-child,table.cov th:first-child{text-align:left}
.cv0{color:var(--mut)}.cv1{background:#fef3c7}.cv2{background:#dcfce7;font-weight:650}.covcur{outline:2px solid var(--acc)}
.mk{border:1px solid var(--line);border-radius:10px;padding:8px 10px;margin:8px 0}.mkgrid{display:grid;grid-template-columns:repeat(auto-fill,minmax(96px,1fr));gap:6px}
.mkgrid label{font-size:13px}.mkgrid input{width:100%}.inc{white-space:nowrap;font-size:12px;color:var(--mut)}
canvas{width:100%;max-width:400px;aspect-ratio:1;display:block;margin:0 auto;background:#0f1420;border-radius:10px}
table{border-collapse:collapse;width:100%;font-size:14px}td,th{padding:6px 4px;border-bottom:1px solid var(--line);text-align:left}th{font-size:12px;color:var(--mut);font-weight:600}
.small{font-size:12px}.hide{display:none!important}
.steps{display:flex;gap:4px;margin:0 0 12px}.steps div{flex:1;text-align:center;font-size:11px;color:var(--mut);padding-top:6px;border-top:4px solid #dfe3ea}
.steps div.on{color:var(--acc);border-color:var(--acc);font-weight:650}.steps div.done{border-color:#93a8e6}
.tcard{display:flex;gap:10px;align-items:flex-start;border:1px solid var(--line);border-radius:10px;padding:11px;margin:8px 0;cursor:pointer;background:#fff}
.tcard.sel{border-color:var(--acc);box-shadow:0 0 0 2px #2554c733}.tcard .ic{font-size:22px;line-height:1;width:28px;text-align:center}
.tcard .body{flex:1}.tcard .ttl{display:flex;gap:6px;align-items:center;flex-wrap:wrap}.tcard .ttl b{margin-right:auto}
.badge{font-size:12px;border-radius:10px;padding:2px 8px;white-space:nowrap;background:#e8ebf0;color:var(--mut)}
.badge.full,.badge.done{background:#dcfce7;color:#166534}.badge.reduced{background:#fef3c7;color:#92400e}.badge.insufficient{background:#fee2e2;color:#991b1b}.badge.next{background:#dbeafe;color:#1e40af}
.side td:nth-child(n+2){text-align:right;font-variant-numeric:tabular-nums}
.navbtns{display:flex;gap:10px;margin-top:12px}.navbtns button{flex:1}
.big{font-size:17px;padding:14px}
.qbtn{display:inline-block;margin:3px 4px 3px 0;padding:7px 10px;font-size:13px}
.seg label{border:1px solid var(--line);border-radius:8px;padding:9px 10px;margin:6px 0;display:flex;gap:8px}
details summary{cursor:pointer;font-weight:600;padding:4px 0}
@media(min-width:960px){nav{transform:none}#burger{display:none}#scrim{display:none!important}
 body{padding-left:230px}.stopbar{left:230px!important}header{padding-left:16px}}
</style></head><body>
<header><button id="burger" onclick="nav(true)" aria-label="меню">☰</button><span class="dot" id="linkdot"></span><h1>WAVE ROVER</h1>
 <div class="chips" id="chips"></div></header>
<div id="scrim" onclick="nav(false)"></div>
<nav id="nav">
 <div class="brand">WAVE ROVER <span class="small mut" id="navver"></span></div>
 <a href="#tests" data-s="tests">🧪 Тести <span class="n hide" id="nav_tests_n">!</span></a>
 <a href="#drive" data-s="drive">🕹 Керування і LiDAR</a>
 <a href="#results" data-s="results">📁 Результати</a>
 <a href="#model" data-s="model">🧠 Модель і прогноз</a>
 <a href="#paper" data-s="paper">📄 Стаття <span class="n hide" id="nav_paper_n">!</span></a>
 <a href="#wifi" data-s="wifi">📶 Wi-Fi</a>
 <a href="#console" data-s="console">⌨ Консоль</a>
 <a href="#system" data-s="system">⚙ Система <span class="n hide" id="nav_sys_n">!</span></a>
 <a href="#help" data-s="help">ℹ Довідка</a>
</nav>
<div id="banner">Немає зв'язку з ровером (&gt;2 с). Рух зупиниться автоматично; тест стане на паузу. Сторінка підключиться сама.</div>
<div id="clkbar" class="hide" style="background:#fff7e6;border-bottom:1px solid #f0c36d;padding:6px 12px;font-size:13px"></div>
<main>

<div class="card hide" id="pincard">
 <h2>Вхід</h2>
 <p class="mut small">PIN — у верхньому рядку екрана ровера (<b>ROVER TEST PIN ····</b>). Він постійний, браузер його запам'ятає.
  Без PIN сторінка лише показує стан; кнопка СТОП працює завжди.</p>
 <div class="row"><input type="password" id="pin" inputmode="numeric" maxlength="8" placeholder="PIN" onkeydown="if(event.key==='Enter')doAuth()"><button onclick="doAuth()">Увійти</button></div>
 <div id="pinerr" class="bad small"></div>
</div>

<!-- ============ TESTS (wizard) ============ -->
<section id="s_tests">
 <div class="steps" id="wsteps"></div>
 <!-- step 1 -->
 <div class="card" id="w1">
  <h2>1. Виберіть тест</h2>
  <div id="tlist"></div>
  <div class="navbtns"><button class="big" id="w1next" onclick="wGo(2)">Далі: місце для тесту →</button></div>
 </div>
 <!-- step 2 -->
 <div class="card hide" id="w2">
  <h2>2. Місце для тесту: <span id="w2title"></span></h2>
  <p class="small mut" id="w2tip"></p>
  <canvas class="lidcv" width="400" height="400"></canvas>
  <table class="side" style="margin-top:10px"><thead><tr><th>бік</th><th>потрібно, м</th><th>повний розмір, м</th><th>зараз, м</th></tr></thead><tbody id="w2tbl"></tbody></table>
  <p id="w2verd" style="font-weight:600;margin:10px 0 0"></p>
  <details style="margin-top:8px"><summary>Підвести ровер кнопками</summary>
   <div class="pad"><span></span><button data-j="f">▲</button><span></span><button data-j="l">↺</button><button class="c" disabled>утримуйте</button><button data-j="r">↻</button><span></span><button data-j="b">▼</button><span></span></div>
   <div class="small warn" style="text-align:center" data-jinfo></div>
  </details>
  <div class="navbtns"><button class="sec" onclick="wGo(1)">← Назад</button><button id="w2next" onclick="wGo(3)">Далі →</button></div>
 </div>
 <!-- step 3 -->
 <div class="card hide" id="w3">
  <h2>3. Перевірка перед стартом</h2>
  <div class="checks">
   <label><input type="checkbox" class="chk"><span>Батарея заряджена (зараз <b id="w3batt">—</b>; бажано ≥ 11,4 В)</span></label>
   <label><input type="checkbox" class="chk"><span>Кабелі не чіпляються за колеса, лідар закріплений, поруч немає людей, тварин, дзеркал і скла</span></label>
   <label><input type="checkbox" class="chk"><span id="chk3txt">Сторінка лишатиметься відкритою, екран телефона не вимкнеться (інакше ровер зупиниться)</span></label>
  </div>
  <div style="margin-top:10px"><div class="small mut">Покриття (для кожного — своя модель)</div>
   <div class="row" style="align-items:center"><select id="surface" onchange="surfChange('surface')"></select></div>
   <div id="surface_new" class="row hide" style="margin-top:6px"><input type="text" id="surface_name" placeholder="назва, напр. ламінат"><button onclick="surfCreate('surface')">Створити</button><button class="sec" onclick="surfCancel('surface')">Скасувати</button></div>
   <div id="surface_hint" class="small"></div></div>
  <div id="w3suite" class="hide" style="margin-top:10px">
   <div class="small mut">Що виконати</div>
   <label class="opt"><input type="radio" name="spreset" value="fast30" checked onchange="suitePlanLoad()"><span><b>⏱ Нове покриття за 30 хв</b> — усі параметри моделі
    і всі порівняння для статті за одну серію (скорочена ідентифікація, А, Е, Б, В, Г, Ж; аналіз і навчання — у фоні)</span></label>
   <label class="opt"><input type="radio" name="spreset" value="fused" onchange="suitePlanLoad()"><span><b>Перевірка «гіроскоп + LiDAR»</b> — Б, Г і Ж (усі моделі),
    ≈25 хв. Потрібна на покритті, де ці тести робили версією 2.10–2.10.1 (цикл керування зависав)</span></label>
   <label class="opt"><input type="radio" name="spreset" value="missing" onchange="suitePlanLoad()"><span><b>Усе, чого бракує для статті</b> на цьому покритті (за таблицею «Готовність даних»)</span></label>
   <label class="opt"><input type="radio" name="spreset" value="once" onchange="suitePlanLoad()"><span><b>Кожен тест по одному разу</b></span></label>
   <div id="w3plan" class="small" style="margin-top:6px"></div></div>
  <label class="opt" id="autolbl"><input type="checkbox" id="auto" onchange="render()"><span><b>Автономний режим</b> — ровер продовжує, навіть якщо телефон відключиться
   від мережі. Захист від перешкод, нахилу і низького заряду працює; етапи, де потрібна людина, пропускаються.</span></label>
  <label class="opt" id="shortlbl"><input type="checkbox" id="short"><span><b>Скорочений варіант</b> — ≈⅓ часу, щоб перевірити, що все працює</span></label>
  <details style="margin-top:6px"><summary>Параметри ровера</summary>
   <div class="row">
    <label>Колія B, мм<input type="number" id="track" value="128"></label><label>Лідар попереду центру, мм<input type="number" id="loff" value="10"></label></div>
   <label>Нотатки<input type="text" id="notes" placeholder="напр. після зарядки"></label>
  </details>
  <div id="starterr" class="bad small"></div>
  <div class="navbtns"><button class="sec" onclick="wGo(2)">← Назад</button><button id="startbtn" class="big" onclick="startTest()">▶ Почати</button></div>
 </div>
 <!-- step 4 -->
 <div class="card hide" id="w4">
  <h2>4. Виконується: <span id="w4title"></span></h2>
  <div id="w4suite" class="hide"></div>
  <div class="row" style="align-items:center"><div class="bar"><div id="pbar"></div></div><b id="ppct" style="flex:0 0 52px;text-align:right">0%</b></div>
  <div id="pdetail" class="mut small" style="margin-top:4px"></div>
  <div id="askbox"></div>
  <ul class="stages" id="stages"></ul>
  <pre id="w4log" style="max-height:160px"></pre>
 </div>
 <!-- step 5 -->
 <div class="card hide" id="w5">
  <h2>5. Результат</h2>
  <div id="result"></div>
  <div class="navbtns" style="flex-wrap:wrap"><button class="sec" onclick="wRepeat()">↻ Повторити</button><button id="w5next" onclick="wNext()">Наступний тест →</button></div>
  <button class="sec" style="width:100%;margin-top:8px" onclick="wGo(1)">До списку тестів</button>
 </div>
</section>

<!-- ============ DRIVE ============ -->
<section id="s_drive" class="hide">
 <div class="card">
  <h2>Ручне керування</h2>
  <p class="small mut">Рух лише поки утримуєте кнопку (або стрілки / WASD на клавіатурі). Вперед і назад ровер зупиняється,
   якщо в коридорі руху перешкода ближча за гальмівний шлях (росте зі швидкістю). Під час тесту вимкнено.</p>
  <div class="pad pad8"><button data-j="fl">↖</button><button data-j="f">▲</button><button data-j="fr">↗</button>
   <button data-j="l">↺</button><button class="c" disabled>утримуйте</button><button data-j="r">↻</button>
   <button data-j="bl">↙</button><button data-j="b">▼</button><button data-j="br">↘</button></div>
  <div class="small warn" style="text-align:center;min-height:16px" data-jinfo></div>
  <div class="small mut" style="text-align:center" id="drvcmd"></div>
  <button id="guardbtn" class="sec" style="width:100%;margin-top:8px" onclick="guardToggle()">Вимкнути захист від перешкод…</button>
  <div class="small mut" id="guardinfo">Якщо ровер застряг у тупику (перешкоди і спереду, і ззаду) — вимкніть захист на 90 с і
   виїдьте повзком (до 15 %). Автоматичні режими при цьому зупиняються.</div>
 </div>
 <div class="card">
  <h2>Допомога в керуванні</h2>
  <div class="seg" id="assistseg">
   <label><input type="radio" name="assist" value="none"><span><b>Без допомоги</b><br><span class="small mut">команди бортів напряму</span></span></label>
   <label><input type="radio" name="assist" value="model"><span><b>Лише модель</b><br><span class="small mut">модель підбирає різницю бортів,
    щоб їхати прямо або з заданою кутовою швидкістю; датчики не використовуються. Так видно, наскільки модель точна</span></span></label>
   <label><input type="radio" name="assist" value="gyro"><span><b>Гіроскоп</b><br><span class="small mut">прямо: утримання курсу;
    поворот: задана кутова швидкість незалежно від покриття</span></span></label>
   <label><input type="radio" name="assist" value="model_gyro"><span><b>Модель + гіроскоп</b><br><span class="small mut">модель дає
    початкову команду, гіроскоп виправляє залишок</span></span></label>
  </div>
  <label>Модель<select id="drvmodel" style="width:100%;padding:9px;border:1px solid #c9ced6;border-radius:7px;font-size:15px"></select></label>
  <div class="small mut" id="drvmodelinfo"></div>
  <label>Максимальна швидкість: <b id="v_max_u"></b><input type="range" id="max_u" min="0.05" max="1" step="0.05" style="width:100%"></label>
  <label>Поворот на місці без допомоги: <b id="v_turn_u"></b><input type="range" id="turn_u" min="0.1" max="1" step="0.05" style="width:100%"></label>
  <label>Кутова швидкість з допомогою: <b id="v_w_max"></b><input type="range" id="w_max" min="20" max="250" step="10" style="width:100%"></label>
  <label>Плавність розгону (час до повної швидкості): <b id="v_ramp_s"></b><input type="range" id="ramp_s" min="0" max="1.5" step="0.1" style="width:100%"></label>
  <label style="display:flex;gap:10px;align-items:center"><input type="checkbox" id="slowdown" style="width:20px;height:20px"> Сповільнюватися біля перешкод</label>
  <p class="small warn">Понад 50 % ровер їде швидше 0,8 м/с: гальмівний шлях до 0,8 м. Починайте з малої швидкості у вільному місці.</p>
 </div>
 <div class="card">
  <h2>LiDAR і прогноз <span class="small mut">(ніс — вправо; червоне коло 0,30 м)</span></h2>
  <canvas class="lidcv" width="400" height="400"></canvas>
  <div class="small mut" style="margin-top:6px">Пунктир: куди, за обраною моделлю, ровер приїде за 2 с з поточними командами.</div>
  <div id="near" class="small mut" style="text-align:center;margin-top:6px"></div>
  <div id="lidstat" class="small mut" style="margin-top:6px"></div>
  <button id="lidbtn" class="sec" style="width:100%;margin-top:8px" onclick="post('/api/lidar_check')">Перевірити LiDAR</button>
  <pre id="lidrep" class="hide"></pre>
 </div>
 <div class="card">
  <h2>Карта приміщення</h2>
  <p class="small mut">Увімкніть і проїдьте приміщенням (вручну, повільно, з паузами на поворотах). Положення ровера визначає
   LiDAR, карта будується автоматично. Збережена карта (формат ROS: map.pgm + map.yaml) з'явиться в «Результатах».</p>
  <div class="mmode"><button data-mm="ruler" onclick="mapMode('ruler')">📏 Лінійка</button><button data-mm="point" onclick="mapMode('point')">🎯 Точка</button><button data-mm="route" onclick="mapMode('route')">〰 Маршрут</button></div>
  <canvas id="mapcv" width="400" height="400"></canvas>
  <div class="small mut" id="maphint"></div>
  <div id="navbox" class="hide">
   <div class="row" style="margin-top:6px"><button id="navgo" onclick="navGo()">Поїхали</button>
    <button class="sec" onclick="navClear()">Очистити</button><button class="danger" onclick="post('/api/nav',{action:'stop'})">Зупинити</button></div>
   <div id="navstat" class="small" style="margin-top:6px"></div>
  </div>
  <div id="mapstat" class="small mut" style="margin-top:6px"></div>
  <div class="row" style="margin-top:8px"><button onclick="post('/api/map',{action:'start',reset:true})">Почати нову карту</button>
   <button class="sec" id="mappause" onclick="post('/api/map',{action:S&&S.odom&&S.odom.running?'stop':'start'})">Пауза</button></div>
  <button class="sec" style="width:100%;margin-top:8px" onclick="post('/api/map',{action:'save'}).then(j=>{$('mapstat').textContent=j.ok===false?j.err:('Збережено: '+j.zip)})">Зберегти карту</button>
  <h3 class="grp">Автоматично</h3>
  <p class="small mut">Ровер сам їздить до найближчих недосліджених місць у колі заданого радіуса від поточного положення,
   оглядається і повертається в центр. Швидкість до 20 %, усі захисти активні; зупиняється при втраті зв'язку зі сторінкою.
   Шлях планується в обхід перешкод; якщо ровер уперся — від'їжджає і обирає іншу ціль. Будь-яка команда з джойстика
   ставить автоматику на паузу: проведіть ровер вручну, відпустіть — він продовжить звідти, оминаючи те місце.</p>
  <div class="row"><label>Радіус, м<input type="number" id="exr" value="1.5" min="0.5" max="5" step="0.5"></label>
   <label>Ліміт часу, хв<input type="number" id="exm" value="8" min="1" max="30"></label></div>
  <div class="row"><button id="exbtn" onclick="if(confirm('Почати автокартографування? Ровер рухатиметься сам у радіусі '+$('exr').value+' м.'))post('/api/map',{action:'explore',radius:+$('exr').value,minutes:+$('exm').value}).then(j=>{if(j.ok===false)alert(j.err)})">Почати автокартографування</button>
   <button class="danger" onclick="post('/api/map',{action:'explore_stop'})">Зупинити</button></div>
  <div id="exstat" class="small" style="margin-top:6px"></div>
 </div>
</section>

<!-- ============ RESULTS ============ -->
<section id="s_results" class="hide">
 <div class="card"><h2>Результати тестів</h2>
  <p class="small mut">Завантажте ZIP і надішліть для аналізу. «Звіт» — короткий текстовий звіт прямо тут.</p>
  <p id="reanal" class="small" style="margin:4px 0"></p>
  <table id="results"></table><pre id="report" class="hide" style="max-height:60vh"></pre></div>
 <div class="card"><h2>Виправити покриття прогонів</h2>
  <p class="small mut">Якщо тести записано під неправильною назвою покриття (наприклад, «плитка», а їхали по паркету):
   позначте їх і перенесіть на правильне покриття. Програма виправить опис прогонів (і в ZIP), заново перерахує модель
   обох покриттів з їхніх власних прогонів, а навчені моделі, які бачили ці прогони, навчить заново.</p>
  <button class="sec" onclick="rlLoad()">Показати прогони</button>
  <div id="rlbox" class="hide" style="margin-top:8px">
   <label>Правильне покриття <input type="text" id="rlsurf" list="rlsurfs" placeholder="напр.: паркет" style="max-width:220px"></label>
   <datalist id="rlsurfs"></datalist>
   <p class="small mut" style="margin:6px 0">Час — за телефоном, якщо він був підключений (годинник ровера відставав). Shift+клік — позначити діапазон.</p>
   <div id="rllist" style="max-height:55vh;overflow:auto"></div>
   <button id="rlbtn" onclick="rlGo()" style="margin-top:8px">Перенести вибрані</button>
  </div>
  <p id="rlmsg" class="small" style="margin-top:6px"></p><pre id="rllog" class="hide small"></pre></div>
</section>

<!-- ============ MODEL ============ -->
<section id="s_paper" class="hide">
 <div class="card"><h2>Готовність даних для статті</h2>
  <p class="small mut">Скільки прогонів кожного тесту є на кожному покритті (без скорочених, перерваних і виключених у «Результатах»).
   Зелене — достатньо для статистики, жовте — ще мало. Рамкою виділено поточне покриття.</p>
  <div style="overflow-x:auto"><table id="covtbl" class="cov"></table></div>
  <p id="covnext" style="margin:10px 0 0;font-weight:600"></p></div>
 <div class="card"><h2>Виміри рулеткою (тест «З»)</h2>
  <p class="small mut">Після тесту «З» на підлозі лишаються мітки 0–4 (середина переднього бампера в кожній зупинці). Виміряйте рулеткою
   відстані між мітками і один раз — відстань від центру лідара (вісь обертання башточки) до переднього краю бампера.
   Програма порівняє з рулеткою три оцінки положення: LiDAR у зупинці, LiDAR у русі і гіроскоп + модель без LiDAR.</p>
  <div id="marklist"></div></div>
 <div class="card"><h2>Зведення для статті</h2>
  <p class="small mut">Усі таблиці й рисунки з усіх прогонів по всіх покриттях: середнє, 95 % довірчий інтервал, p (U-критерій
   Манна–Уїтні), розмір ефекту (δ Кліффа). Рисунки чорно-білі (SVG), до кожної таблиці CSV. Відкривається в браузері, таблиці
   копіюються у Word. Формується за кілька секунд.</p>
  <button id="pbbtn" onclick="paperJob('paper')">Сформувати зведення</button>
  <div id="pbres" class="small" style="margin-top:8px"></div></div>
 <div class="card"><h2>Дослідження моделей <span class="small mut">(додатково)</span></h2>
  <p class="small mut">Абляція (внесок напруги, історії команд, гіроскопа), точність залежно від обсягу даних, перенесення моделі
   між покриттями (потрібен «Е. Датасет» на двох покриттях), похибка на горизонті до 5 с. Поточне покриття; 2–15 хв.
   Результат потрапляє у зведення.</p>
  <button class="sec" id="rsbtn" onclick="post('/api/learn',{kind:'research'}).then(j=>{if(j&&j.ok===false)$('rserr').textContent=j.err})">Запустити дослідження</button>
  <div id="rserr" class="small bad"></div>
  <div id="rsrun" class="hide" style="margin-top:8px"><div class="row" style="align-items:center"><div class="bar"><div id="rsbar"></div></div><b id="rspct" style="flex:0 0 52px;text-align:right">0%</b></div>
   <div id="rsmsg" class="small mut"></div></div>
  <div id="rsres" class="small" style="margin-top:6px"></div></div>
 <div class="card"><h2>Експорт даних</h2>
  <p class="small mut">Таблиці всіх прогонів у CSV з описом полів і README — для публікації набору даних (Zenodo, GitHub) разом зі статтею.
   Виключені прогони не потрапляють.</p>
  <button class="sec" onclick="paperJob('open_data')">Експортувати набір даних</button>
  <div id="odres" class="small" style="margin-top:8px"></div>
  <p class="small mut" style="margin-top:14px"><b>Повний архів</b> — усе без винятку: сирі скани LiDAR, обмін з ESP32, код, виміри рулеткою,
   карти, моделі всіх покриттів. Для резервної копії і повторного аналізу на комп'ютері. <span id="fullsz"></span></p>
  <button class="sec" onclick="paperJob('full')">Повний архів усіх даних</button>
  <div id="fullres" class="small" style="margin-top:8px"></div></div>
 <div class="card">
  <h2>📦 Пакет для аналізу</h2>
  <p class="small mut">Усі дані, потрібні для глибокого аналізу і підготовки статті (тести, ідентифікації, навчання моделей, карти,
   скани LiDAR у стиснутому форматі, обмін з ESP32, моделі покриттів, останнє зведення), частинами до 25 МБ — щоб кожну можна
   було завантажити в чат. «Лише нові» — тільки прогони після попереднього пакета.</p>
  <div class="row"><button onclick="paperJob('pack_new')">Лише нові прогони</button><button class="sec" onclick="paperJob('pack')">Усі прогони</button></div>
  <div id="packres" class="small" style="margin-top:8px"></div></div>
</section>

<section id="s_model" class="hide">
 <div class="card"><h2>Покриття</h2>
  <p class="small mut">Для кожного покриття зберігається своя модель: ідентифікація, «Дуги» і навчені моделі прогнозу. Перемкніть
   покриття, перш ніж тестувати на іншій підлозі (його також можна змінити на кроці «Перевірка» перед тестом).</p>
  <div class="row" style="align-items:center"><select id="surfsel" onchange="surfChange('surfsel')"></select></div>
  <div id="surfsel_new" class="row hide" style="margin-top:6px"><input type="text" id="surfsel_name" placeholder="назва, напр. ламінат"><button onclick="surfCreate('surfsel')">Створити</button><button class="sec" onclick="surfCancel('surfsel')">Скасувати</button></div>
  <div id="surfsel_hint" class="small"></div></div>
 <div class="card"><h2>Модель ровера (ідентифікація)</h2>
  <p class="small mut">Параметри з ідентифікації (повна/швидка) і тесту «А. Дуги». Наступні тести беруть їх автоматично,
   тож базові методи («за часом», «без регулятора») теж працюють на ідентифікованій моделі. Своя для кожного покриття.</p>
  <table id="modeltbl"></table>
  <button class="sec" style="margin-top:10px" onclick="if(confirm('Скинути збережену модель?'))post('/api/model_reset')">Скинути модель</button></div>
 <div class="card"><h2>Довчання під час вільної їзди</h2>
  <p class="small mut">Поки ви їздите вручну, за точками або картографуєте (карта ввімкнена), ровер записує епізоди руху для
   навчання моделей і з усталених ділянок оцінює параметри покриття: швидкість розвороту, швидкість прямого руху, k_Δ.
   За даними 25.11 і 01.12 швидкість розвороту за 10–16 хв їзди падає на 6–17 %, тож модель з початку сесії «старіє».
   Довчання її поступово підтягує.</p>
  <label class="opt"><input type="checkbox" id="onl_en" onchange="post('/api/online',{action:'enable',on:this.checked})"><span><b>Записувати і оцінювати</b></span></label>
  <label class="opt"><input type="checkbox" id="onl_ap" onchange="post('/api/online',{action:'apply_auto',on:this.checked})"><span><b>Автоматично підтягувати модель покриття</b> — не частіше ніж раз на хвилину, не більше ніж на половину різниці</span></label>
  <label class="opt"><input type="checkbox" id="onl_rt" onchange="post('/api/online',{action:'retrain_auto',on:this.checked})"><span><b>Автоматично донавчати моделі прогнозу</b> — коли назбирається ≥ 3 хв нової їзди і ровер постоїть 20 с</span></label>
  <div id="onlstat" class="small" style="margin-top:6px"></div>
  <div class="row" style="margin-top:8px"><button class="sec" onclick="post('/api/online',{action:'apply'}).then(j=>{if(j.ok===false)alert(j.err)})">Застосувати оцінки зараз</button>
   <button class="sec" onclick="post('/api/online',{action:'learn'}).then(j=>{if(j.ok===false)alert(j.err)})">Донавчити зараз</button>
   <button class="sec" onclick="post('/api/online',{action:'reset'})">Скинути оцінки</button></div></div>
 <div class="card"><h2>Моделі прогнозу руху (нейромережа)</h2>
  <p class="small mut">Навчає і порівнює п'ять моделей на даних тесту «Е. Датасет»: фізичну, лінійну ARX, нейромережу, гібридну
   (фізична + нейромережа) і градієнтний бустинг. Фактичну траєкторію дає LiDAR-одометрія. Перевірка йде на епізодах, яких
   моделі не бачили: похибка прогнозу на 0,5, 1, 2 і 5 с. Моделі враховують напругу батареї. Навчання йде на даних поточного покриття; дані інших покриттів — для перевірки перенесення.
   Займає 3–10 хв, тести в цей час недоступні. Навчені моделі одразу доступні в ручному керуванні і в тесті «Ж».</p>
  <p id="lrnruns" class="small"></p>
  <div class="row"><button id="lrnbtn" onclick="post('/api/learn').then(j=>{if(j&&j.ok===false)$('lrnerr').textContent=j.err})">Навчити і порівняти моделі</button>
   <button class="sec" id="lrnstop" onclick="post('/api/learn_stop')">Зупинити</button></div>
  <div id="lrnerr" class="small bad"></div>
  <div id="lrnrun" class="hide" style="margin-top:8px"><div class="row" style="align-items:center"><div class="bar"><div id="lrnbar"></div></div><b id="lrnpct" style="flex:0 0 52px;text-align:right">0%</b></div>
   <div id="lrnmsg" class="small mut"></div></div>
  <div id="lrnres"></div>
  <pre id="lrnlog" class="hide" style="max-height:180px"></pre></div>
</section>

<!-- ============ WIFI ============ -->
<section id="s_wifi" class="hide">
 <div class="card"><h2>Wi-Fi</h2><div id="wifistat" class="small"></div></div>
 <div class="card"><h2>Режим</h2>
  <div class="seg">
   <label><input type="radio" name="wpol" value="auto"><span><b>Авто</b> (рекомендовано)<br><span class="small mut">роутер; якщо його немає 1 хв —
    власна точка доступу; точка без клієнтів 3 хв — знову роутер</span></span></label>
   <label><input type="radio" name="wpol" value="ap"><span><b>Лише точка доступу ровера</b><br><span class="small mut">найстабільніше для тестів, не залежить від роутера</span></span></label>
   <label><input type="radio" name="wpol" value="client"><span><b>Лише роутер</b><br><span class="small mut">без точки доступу</span></span></label>
  </div>
  <p class="small warn" id="apinfo"></p>
  <div class="row"><button class="sec" onclick="wifiNow('ap_now')">Увімкнути точку зараз</button><button class="sec" onclick="wifiNow('client_now')">Підключитися до роутера</button></div>
 </div>
 <div class="card"><h2>Мережа роутера</h2>
  <div class="row"><label>SSID (точно, з регістром)<input type="text" id="wssid" autocomplete="off"></label>
   <label>Пароль (порожньо — не міняти)<input type="password" id="wpsk" autocomplete="new-password"></label></div>
  <div class="row"><button class="sec" onclick="wifiScan()">Знайти мережі поруч</button><button onclick="wifiSave()">Зберегти і підключитися</button></div>
  <div id="wnets" class="small" style="margin-top:6px"></div><div id="wifierr" class="small bad"></div>
  <p class="small mut">Якщо потрібен пароль sudo — він береться з поля в розділі «Консоль».</p></div>
</section>

<!-- ============ CONSOLE ============ -->
<section id="s_console" class="hide">
 <div class="card"><h2>Консоль Raspberry Pi</h2>
  <p class="small mut">Як термінал по SSH (без інтерактиву), у папці програми. <code>sudo</code> — без пароля, якщо налаштовано,
   інакше з паролем із поля нижче (не зберігається). Під час тесту вимкнено.</p>
  <div id="qcmds"></div>
  <input type="text" id="concmd" list="conhist" placeholder="команда, напр.: nmcli device wifi list" autocomplete="off" style="margin-top:6px" onkeydown="if(event.key==='Enter')conRun()">
  <datalist id="conhist"></datalist>
  <div class="row" style="margin-top:6px"><label style="flex:2">Пароль sudo (необов'язково)<input type="password" id="sudopw" autocomplete="off"></label>
   <label style="flex:1">Тайм-аут, с<input type="number" id="contmo" value="60" min="5" max="600"></label></div>
  <div class="row"><button id="conrun" onclick="conRun()">Виконати</button><button class="sec" onclick="post('/api/shell_kill')">Перервати</button></div>
  <button class="sec" style="width:100%;margin-top:8px" onclick="conInstall()">Застосувати системні налаштування (install_service.sh)</button>
  <div id="conerr" class="small bad"></div><pre id="conout" style="min-height:90px;max-height:55vh">—</pre></div>
</section>

<!-- ============ SYSTEM ============ -->
<section id="s_system" class="hide">
 <div id="errbox" class="card hide" style="border-color:#f3b400;background:#fffbeb"></div>
 <div class="card"><h2>Стан ровера</h2><div class="grid" id="tiles"></div><div id="devmsg" class="small mut" style="margin-top:8px"></div></div>
 <div class="card"><h2>Програма</h2><p class="small mut" id="svcinfo"></p>
  <div class="row"><button onclick="restartProg()">Перезапустити програму</button><button class="sec" onclick="diag()">Діагностика (ZIP)</button></div>
  <div class="row" style="margin-top:8px"><button class="sec" onclick="post('/api/reconnect')">Перепідключити пристрої</button>
   <button class="sec" onclick="if(confirm('Звільнити порти ESP32 і LiDAR?'))post('/api/release')">Звільнити порти</button></div>
  <div class="row" style="margin-top:8px"><button class="sec" onclick="if(confirm('Перезавантажити Raspberry Pi?'))post('/api/power',{action:'reboot'})">Перезавантажити Pi</button>
   <button class="danger" onclick="if(confirm('Вимкнути Raspberry Pi?'))post('/api/power',{action:'shutdown'})">Вимкнути Pi</button></div>
  <div id="syserr" class="bad small"></div></div>
 <div class="card"><h2>Оновлення програми</h2>
  <p class="small mut">Архів <b>wave_rover_test_vX.zip</b>: перевірка → пробний запуск у демо → встановлення. Якщо щось не так — лишиться поточна версія.</p>
  <input type="file" id="updfile" accept=".zip,application/zip" style="width:100%;margin:6px 0">
  <button id="updbtn" onclick="doUpdate()" style="width:100%">Встановити оновлення</button>
  <pre id="updlog" class="hide"></pre><div id="backups" class="small" style="margin-top:8px"></div></div>
 <div class="card"><h2>Журнал</h2><pre id="log" style="max-height:50vh"></pre></div>
</section>

<!-- ============ HELP ============ -->
<section id="s_help" class="hide">
 <div class="card"><h2>Як цим користуватися</h2><ol class="small">
  <li>Програма стартує сама при ввімкненні ровера. На екрані ровера — PIN і адреса сторінки.</li>
  <li><b>Тести</b>: виберіть тест → поставте ровер (схема покаже, чи вистачає місця) → підтвердіть перевірку → «Почати».
   Перед кожним етапом із рухом — окреме підтвердження. Після тесту — «Завантажити ZIP».</li>
  <li>Рекомендований порядок на новому покритті: Повна ідентифікація → А. Дуги → Б. Курс → В. Поворот → Г. Квадрат → Е. Датасет.</li>
  <li><b>СТОП</b> внизу працює завжди. Якщо сторінка втрачає зв'язок &gt;2 с — ровер зупиняється, тест стає на паузу.</li>
  <li>Щось не так: СТОП → «Система → Перезапустити програму». Не допомогло — «Діагностика (ZIP)» і надішліть файл.</li>
  <li>Нестабільний Wi-Fi — «Wi-Fi → Лише точка доступу ровера» (мережа ROVER-AP / <ap-password>, сторінка http://10.42.0.1:8080).</li>
 </ol></div>
</section>
</main>

<div id="gask" class="ask hide"></div>
<div class="stopbar"><button onclick="doStop()">■ СТОП</button><button class="reset hide" id="resetbtn" onclick="post('/api/reset_estop')">Скинути<br>СТОП</button></div>

<script>
let PIN='';try{PIN=localStorage.getItem('rover_pin')||''}catch(e){}
{const up=new URLSearchParams(location.search).get('pin');if(up){PIN=up;try{localStorage.setItem('rover_pin',up)}catch(e){}}}
let S=null,lastOk=0,polling=false,jogTimer=null,shownReport='',formFilled=false,VER0=null,updBusy=false;
let SEC='tests',WZ={step:1,mode:null},tlistKey='',conId=null,conLen=0,conPoll=null,qKey='',wifiFilled=false,LASTPTS=null,startedAt=0;
try{WZ.mode=localStorage.getItem('rover_mode')}catch(e){}
const ORDER=['full','arcs','heading','turns','route','dataset','goto','marks'];
const ICONS={suite:'🚀',full:'🔬',quick:'⚡',connection:'🔌',arcs:'〰',heading:'➡',turns:'↻',route:'⬜',dataset:'🎲',goto:'🎯',marks:'📏'};
const MODE_T={learn:'Навчання моделей прогнозу',research:'Дослідження моделей',paper:'Зведення для статті',open_data:'Відкриті дані',full_export:'Повний архів даних',map:'Карта приміщення'};
const $=id=>document.getElementById(id);
function tfetch(url,opt,ms){const c=new AbortController();const t=setTimeout(()=>c.abort(),ms||1500);return fetch(url,Object.assign({},opt||{},{signal:c.signal})).finally(()=>clearTimeout(t))}
function hdr(){return PIN?{'X-Pin':PIN,'Content-Type':'application/json'}:{'Content-Type':'application/json'}}
async function post(url,body){try{const r=await tfetch(url,{method:'POST',headers:hdr(),body:JSON.stringify(body||{})},6000);const j=await r.json().catch(()=>({}));
 if(!r.ok||j.ok===false){const m=j.err||('сервер відповів '+r.status+' на '+url+(r.status===403?' (потрібен PIN — оновіть сторінку і введіть PIN)':(r.status===404?' (немає такої дії — оновіть сторінку: можливо, після оновлення програми відкрита стара сторінка)':'')));if(url==='/api/start')$('starterr').textContent=m;else if(['/api/power','/api/release','/api/reconnect','/api/restart'].includes(url))$('syserr').textContent=m;return Object.assign({ok:false,err:m},j)}
 if(url==='/api/start')$('starterr').textContent='';return j}catch(e){return {ok:false,err:String(e)}}}
function fmt(v,d,u){return (v===null||v===undefined)?'—':(typeof v==='number'?v.toFixed(d):v)+(u||'')}
function esc(s){return String(s).replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]))}
function upt(s){s=s||0;return s<120?s+' с':(s<7200?Math.round(s/60)+' хв':(s/3600).toFixed(1)+' год')}

/* ---------- navigation ---------- */
function nav(open){$('nav').classList.toggle('open',open);$('scrim').classList.toggle('on',open)}
function show(sec){if(!$('s_'+sec))sec='tests';SEC=sec;document.querySelectorAll('main>section').forEach(x=>x.classList.toggle('hide',x.id!=='s_'+sec));
 document.querySelectorAll('nav a').forEach(a=>a.classList.toggle('act',a.dataset.s===sec));nav(false);if(LASTPTS)drawAll(LASTPTS);if(S)render();if(sec==='paper')paperPoll(true)}
window.addEventListener('hashchange',()=>show(location.hash.slice(1)));
show(location.hash.slice(1)||'tests');

/* ---------- auth / system actions ---------- */
async function doAuth(){const p=$('pin').value.trim();const r=await fetch('/api/auth',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({pin:p})});
 const j=await r.json().catch(()=>({}));if(r.ok){PIN=p;try{localStorage.setItem('rover_pin',p)}catch(e){};$('pinerr').textContent=''}else{$('pinerr').textContent=j.err||'Невірний PIN'}}
function doStop(){for(let i=0;i<3;i++)setTimeout(()=>tfetch('/api/stop',{method:'POST'},1500).catch(()=>{}),i*150);jogEnd()}
function restartProg(){if(!confirm('Перезапустити програму? (~10 с, Pi не перезавантажується)'))return;post('/api/restart');$('syserr').textContent='Перезапуск... сторінка підключиться сама.'}
function diag(){if(!PIN){alert('Спершу введіть PIN');return}location.href='/api/diag?pin='+encodeURIComponent(PIN)}
async function doUpdate(){const f=$('updfile').files[0];if(!f){alert('Виберіть ZIP-файл програми');return}
 if(!S||!S.authed){alert('Спершу введіть PIN');return}if(S.test.running){alert('Спершу зупиніть тест');return}
 if(!confirm('Встановити оновлення з '+f.name+'?\nПоточна v'+S.version+' піде в резервну копію.'))return;
 updBusy=true;$('updbtn').disabled=true;$('updlog').classList.remove('hide');$('updlog').textContent='Завантаження і перевірка (до 1 хв)...';
 try{const r=await tfetch('/api/update',{method:'POST',headers:{'X-Pin':PIN,'Content-Type':'application/zip'},body:f},150000);const j=await r.json().catch(()=>({ok:false,err:'помилка '+r.status}));
  $('updlog').textContent=(j.log||[]).join('\n')+(j.ok?'\n\n✔ Встановлено. Програма перезапускається — сторінка оновиться сама.':'\n\n✖ Не встановлено: '+(j.err||'помилка')+'\nПрацює v'+S.version+'.')}
 catch(e){$('updlog').textContent+='\n✖ Помилка зв\'язку: '+e}updBusy=false;$('updbtn').disabled=false}
function rollbackTo(n){if(!confirm('Повернути версію '+n+'?'))return;post('/api/rollback',{name:n}).then(j=>{if(j&&j.ok!==false){$('updlog').classList.remove('hide');$('updlog').textContent='Відкат до '+n+'...'}})}

/* ---------- tests wizard ---------- */
const SIDES=[['front','спереду'],['back','ззаду'],['left','ліворуч'],['right','праворуч']];
const VERD={full:'✔ місця досить',reduced:'◐ місця менше — тест зменшить розміри',insufficient:'✖ замало місця'};
function tinfo(m){return ((S&&S.tests_info)||[]).find(x=>x.mode===m)}
function doneMap(){const d={};for(const r of (S&&S.results)||[]){if(r.mode&&!r.aborted&&!d[r.mode])d[r.mode]=r.time+(r.short?' (скор.)':'')}return d}
function nextMode(){const d=doneMap();return ORDER.find(m=>!d[m])||null}
function selMode(m){WZ.mode=m;try{localStorage.setItem('rover_mode',m)}catch(e){};document.querySelectorAll('.tcard').forEach(c=>c.classList.toggle('sel',c.dataset.m===m));render()}
function wGo(n){if(n>=2&&!WZ.mode){alert('Виберіть тест');return}
 const ti=tinfo(WZ.mode);if(n===2&&ti&&!ti.req)n=(WZ.step===3?1:3);
 WZ.step=n;window.scrollTo(0,0);render();if(LASTPTS)drawAll(LASTPTS)}
function wRepeat(){WZ.step=3;render()}
function wNext(){const n=nextMode();if(n){selMode(n);WZ.step=2}else WZ.step=1;render()}
function startTest(){const checks=[...document.querySelectorAll('.chk')].map(c=>c.checked);
 if(!checks.every(x=>x)){$('starterr').textContent='Підтвердіть усі пункти перевірки';return}
 const mode=WZ.mode,sh=$('short').checked,auto=$('auto').checked&&mode!=='marks',surf=S.surface;
 if(mode==='suite'){const pr=(document.querySelector('input[name=spreset]:checked')||{}).value||'fast30';
  post('/api/suite',{preset:pr,checks,surface:surf,autonomous:auto}).then(j=>{if(j&&j.ok===false){$('starterr').textContent=j.err;return}
   $('starterr').textContent='';startedAt=Date.now();WZ.step=4;document.querySelectorAll('.chk').forEach(c=>c.checked=false);render()});return}
 post('/api/start',{mode,short:sh,autonomous:auto,checks:checks.concat([true]),surface:surf,track_mm:$('track').value,lidar_offset_mm:$('loff').value,notes:$('notes').value})
  .then(j=>{if(j&&j.ok!==false){startedAt=Date.now();WZ.step=4;document.querySelectorAll('.chk').forEach(c=>c.checked=false);render()}})}
function answer(a,id){post('/api/answer',{answer:a,id})}
function renderTests(s){const info=s.tests_info||[],key=info.map(x=>x.mode).join()+'|'+((s.results||[]).map(r=>r.name).join());
 const d=doneMap(),nx=nextMode();
 if(key!==tlistKey){tlistKey=key;let h='',grp='';
  for(const t of info){if(t.group!==grp){grp=t.group;h+='<h3 class="grp">'+({suite:'Усе одразу',pub:'Тести для статті'}[grp]||'Ідентифікація моделі')+'</h3>'}
   h+=`<div class="tcard" data-m="${t.mode}" onclick="selMode('${t.mode}')"><div class="ic">${ICONS[t.mode]||'•'}</div><div class="body"><div class="ttl"><b>${esc(t.title)}</b>
    ${d[t.mode]?'<span class="badge done">✓ '+esc(d[t.mode])+'</span>':''}${t.mode===nx?'<span class="badge next">рекомендовано далі</span>':''}
    <span class="badge" id="vb_${t.mode}"></span>${t.min?'<span class="small mut">~'+t.min+' хв</span>':''}</div><div class="small mut">${esc(t.desc)}</div></div></div>`}
  $('tlist').innerHTML=h}
 if(!WZ.mode||!tinfo(WZ.mode))WZ.mode=nx||'heading';
 document.querySelectorAll('.tcard').forEach(c=>c.classList.toggle('sel',c.dataset.m===WZ.mode));
 const sp=s.space;for(const t of info){const b=$('vb_'+t.mode);if(!b)continue;if(!t.req){b.className='badge';b.textContent='без руху';continue}
  const v=sp&&sp.tests[t.mode];b.className='badge '+(v?v.verdict:'');b.textContent=v?{full:'✔ місце',reduced:'◐ місце',insufficient:'✖ місце'}[v.verdict]:'—'}
 const t=s.test,suiteOn=!!(s.suite&&s.suite.running),running=t.running||suiteOn;
 if(suiteOn)WZ.mode='suite';
 if(running)WZ.step=4;else if(WZ.step===4&&Date.now()-startedAt>4000)WZ.step=(s.result||(WZ.mode==='suite'&&s.suite))?5:1;
 const ti=tinfo(WZ.mode)||{title:WZ.mode||''};
 for(let k=1;k<=5;k++)$('w'+k).classList.toggle('hide',WZ.step!==k);
 $('wsteps').innerHTML=['Вибір','Місце','Перевірка','Виконання','Результат'].map((n,i)=>`<div class="${i+1===WZ.step?'on':(i+1<WZ.step?'done':'')}">${i+1}. ${n}</div>`).join('');
 $('w1next').disabled=!s.authed||running;$('w1next').textContent=ti.req?'Далі: місце для «'+ti.title+'» →':'Далі: перевірка →';
 if(WZ.step===1&&!ti.req)$('w1next').onclick=()=>wGo(3);else $('w1next').onclick=()=>wGo(2);
 // step 2
 $('w2title').textContent=ti.title;
 if(ti.req){const v=sp&&sp.tests[WZ.mode];
  $('w2tip').textContent='Поставте ровер у центр вільної зони, носом уздовж найдовшого вільного напрямку'+(WZ.mode==='route'?' (квадрат іде вперед і ліворуч)':'')+(WZ.mode==='suite'?'. Це місце стане домашньою точкою: перед кожним тестом ровер повертатиметься сюди. Для швидкостей до 0,40 у датасеті потрібно ≥1,3 м з усіх боків':'')+'. Рамка на схемі: суцільна — мінімум, пунктир — повний розмір.';
  $('w2tbl').innerHTML=SIDES.map(([k,n])=>{const have=sp?sp.fs[k]:null,lack=have!=null&&have<ti.req[k],cf=ti.comfort&&have!=null&&have<ti.comfort[k];
   return `<tr><td>${n}</td><td>${ti.req[k].toFixed(2)}</td><td>${ti.comfort?ti.comfort[k].toFixed(2):'—'}</td><td class="${lack?'bad':(cf?'warn':'ok')}"><b>${have==null?'—':(have>=8?'>8':have.toFixed(2))}</b></td></tr>`}).join('');
  $('w2verd').className=v?(v.verdict==='insufficient'?'bad':(v.verdict==='reduced'?'warn':'ok')):'mut';
  $('w2verd').textContent=v?VERD[v.verdict]:'Немає свіжих даних LiDAR — перевірте лідар у розділі «Керування і LiDAR».';
  $('w2next').disabled=!v||v.verdict==='insufficient'||!s.authed;$('w2next').textContent=(v&&v.verdict==='insufficient')?'Звільніть місце або пересуньте ровер':'Далі: перевірка →'}
 // step 3
 const bv=(s.imu||{}).volt;$('w3batt').textContent=bv==null?'—':bv.toFixed(2)+' В';$('w3batt').className=bv==null?'':(bv<s.batt_min_v?'bad':(bv<11.3?'warn':'ok'));
 const isS=WZ.mode==='suite';$('startbtn').textContent=isS?'🚀 Почати набір':'▶ Почати тест';
 $('startbtn').disabled=!s.authed||!s.devices.mcu_port||running||(isS&&SPLAN&&!SPLAN.steps.length);
 $('w3suite').classList.toggle('hide',!isS);$('shortlbl').classList.toggle('hide',isS);$('autolbl').classList.toggle('hide',WZ.mode==='marks');
 if(WZ.step===3&&isS&&splanKey!==(s.surface||'')+'|'+(s.results||[]).length){splanKey=(s.surface||'')+'|'+(s.results||[]).length;suitePlanLoad()}
 $('chk3txt').textContent=($('auto').checked&&WZ.mode!=='marks')?'Зона вільна від людей, тварин і предметів, які можуть зрушити, на весь час '+(isS?'набору':'тесту')+'; ровер ніхто не підніме':'Сторінка лишатиметься відкритою, екран телефона не вимкнеться (інакше ровер зупиниться)';
 surfRender('surface',s);
 if(s.form&&!formFilled){formFilled=true;if(s.form.track_mm)$('track').value=s.form.track_mm;if(s.form.lidar_offset_mm!=null)$('loff').value=s.form.lidar_offset_mm;$('auto').checked=false}
 // step 4
 renderSuite(s);
 if(suiteOn&&!t.running){const L=s.learn||{},U=s.suite,cs=U.steps[U.idx]||{};const pct=L.running?Math.round(100*(L.progress||0)):0;
  $('pbar').style.width=pct+'%';$('ppct').textContent=pct+'%';$('w4title').textContent='Набір: '+(cs.title||'');
  $('pdetail').textContent=L.running?(L.msg||''):'підготовка наступного кроку…';$('stages').innerHTML=''}
 if(t.running){const p=t.progress||{};const pct=Math.round(100*(p.overall||0));$('pbar').style.width=pct+'%';$('ppct').textContent=pct+'%';
  const om=(t.opts||{}).mode;$('w4title').textContent=(suiteOn?'Набір · ':'')+(tinfo(om)||{title:om}).title+((t.opts||{}).short?' (скорочено)':'')+((t.opts||{}).autonomous?' · автономно':'');
  $('pdetail').textContent=(STN[p.stage]||p.stage||'')+(p.detail?' — '+p.detail:'')+(t.elapsed?' · '+Math.round(t.elapsed)+' с':'');
  const st=p.stages||{};$('stages').innerHTML=Object.keys(st).map(k=>`<li><span>${ICON[st[k]]||'·'}</span><span class="${st[k]==='running'?'':'mut'}">${STN[k]||k}</span></li>`).join('');
  $('w4log').textContent=(s.logs||[]).slice(-10).map(l=>l[2]).join('\n');$('w4log').scrollTop=1e9}
 const a=t.pending;let h='';
 if(a){const dis=s.authed?'':'disabled';if(a.kind==='stage')h=`<h3>${esc(a.title)}</h3><p>${esc(a.prompt)}</p><div class="row"><button onclick="answer('go','${a.id}')" ${dis}>${a.stage==='relocate'?'Ровер на старті — продовжити':(a.stage==='mark'?'Мітку поставлено':'Почати етап')}</button><button class="sec" onclick="answer('skip','${a.id}')" ${dis}>${a.stage==='relocate'?'Завершити тест':(a.stage==='mark'?'Пропустити мітку':'Пропустити')}</button></div>`;
  else h=`<h3>⏸ ${esc(a.title)}</h3><p>${esc(a.prompt)}</p><div class="row"><button onclick="answer('resume','${a.id}')" ${dis}>Продовжити</button><button class="danger" onclick="answer('finish','${a.id}')" ${dis}>Завершити тест</button></div>`}
 const inTests=SEC==='tests'&&WZ.step===4;
 if($('askbox').dataset.k!==(a?a.id:'')){$('askbox').innerHTML=a?'<div class="ask">'+h+'</div>':'';$('askbox').dataset.k=a?a.id:''}
 $('gask').classList.toggle('hide',!a||inTests);if($('gask').dataset.k!==(a?a.id:'')){$('gask').innerHTML=a?h+'<div class="small mut" style="margin-top:6px"><a href="#tests">відкрити тест</a></div>':'';$('gask').dataset.k=a?a.id:''}
 $('nav_tests_n').classList.toggle('hide',!a);
 // step 5
 if(WZ.mode==='suite'&&s.suite&&!running){const U=s.suite;const k='suite'+U.t0+U.steps.map(x=>x.status).join();
  if($('result').dataset.k!==k){$('result').dataset.k=k;$('result').innerHTML=`<p style="font-size:16px"><b>${esc(U.msg||'')}</b></p><ul style="padding-left:18px">${U.steps.map(x=>`<li>${SST[x.status]||''} ${esc(x.title)}${x.result?' · <a href="/results/'+encodeURIComponent(x.result)+'">ZIP</a>':''}${x.note?' <span class="small '+(x.status==='fail'?'bad':'mut')+'">— '+esc(x.note)+'</span>':''}</li>`).join('')}</ul>
   <p class="ask">Подивіться «📄 Стаття»: що вже готово і що лишилося${U.marks_left?' (тест «З» потребує людини)':''}. Невдалі прогони можна виключити в «Результатах». <a href="#paper">Перейти →</a></p>`}
  $('w5next').textContent='Набір ще раз →';$('w5next').disabled=false;$('w5next').onclick=()=>{WZ.step=2;render()}}
 else{$('w5next').onclick=wNext}
 const r=s.result;if(r&&!running&&WZ.mode!=='suite'){const ss=r.summary_short||{};const rt=tinfo(r.mode)||{title:r.mode||''};
  let html=`<p style="font-size:16px"><b>${r.aborted?'⚠ Перервано: '+esc(r.aborted):'✔ «'+esc(rt.title)+'» завершено'}</b></p>`+
   (r.name?`<p><a href="/results/${encodeURIComponent(r.name)}"><button style="width:100%">⬇ Завантажити ${esc(r.name)}</button></a></p>`:'');
  if(ss.tests)html+='<table>'+ss.tests.map(x=>`<tr><td>${esc(x[0])}</td><td style="text-align:right"><b>${esc(x[1])}</b></td></tr>`).join('')+'</table>';
  else if(ss.spin_gain_dps_per_u)html+=`<table><tr><td>Підсилення повороту, °/с на од. (ccw / cw)</td><td style="text-align:right">${fmt(ss.spin_gain_dps_per_u[0],1)} / ${fmt(ss.spin_gain_dps_per_u[1],1)}</td></tr>
   <tr><td>Мертва зона повороту u₀</td><td style="text-align:right">${fmt(ss.spin_deadzone_u[0],3)} / ${fmt(ss.spin_deadzone_u[1],3)}</td></tr>
   <tr><td>τ / запізнення, с</td><td style="text-align:right">${fmt(ss.tau_s,3)} / ${fmt(ss.delay_s,3)}</td></tr>
   <tr><td>Лінійне підсилення, м/с на од.</td><td style="text-align:right">${fmt(ss.line_gain_mps_per_u,3)}</td></tr></table>`;
  if(r.mode==='marks'&&!r.aborted)html+='<p class="ask"><b>Наступний крок:</b> виміряйте рулеткою відстані між мітками і введіть їх у розділі «Стаття». <a href="#paper">Перейти →</a></p>';
  if((ss.warnings||[]).length)html+='<p class="warn small">'+ss.warnings.map(esc).join('<br>')+'</p>';
  if($('result').dataset.k!==r.name+r.t){$('result').innerHTML=html;$('result').dataset.k=r.name+r.t}
  const nx2=nextMode();$('w5next').textContent=nx2?'Далі: «'+((tinfo(nx2)||{}).title||nx2)+'» →':'Усі тести виконано ✓';$('w5next').disabled=!nx2}}
const STN={discovery:'Перевірка протоколу ESP32',static_start:'Статика (початок)',spins:'Повороти на місці',lines:'Вперед-назад',static_end:'Статика (кінець)',analysis:'Аналіз і звіт',
 prepare:'Підготовка: гіроскоп, площа',goto:'Ж. Точка A→B',marks:'З. Перевірка за мітками',mark:'Мітка',arcs:'А. Дуги',heading:'Б. Утримання курсу',turns:'В. Поворот на кут',route:'Г. Квадрат',dataset:'Е. Датасет',return:'Повернення в старт'};
const ICON={pending:'○',confirm:'❓',running:'▶',done:'✔',skipped:'⤼',aborted:'✖'};

/* ---------- other sections ---------- */
function renderStatus(s){const d=s.devices,i=s.imu||{},n=s.net||{},w=s.wifi||{};
 const v=i.volt,vcls=v==null?'':(v<s.batt_min_v?'bad':(v<11.3?'warn':'ok'));
 const mOk=d.mcu_port&&d.mcu&&!d.mcu.dead&&d.mcu.rx_age!=null&&d.mcu.rx_age<2;
 const chips=[['ESP32',mOk?'ok':'bad'],['LiDAR',d.lidar_hz?'ok':(d.lidar_port?'warn':'bad')],[v==null?'— В':v.toFixed(1)+' В',vcls],
  [w.ap?'AP':(n.ssid?'Wi-Fi':'без Wi-Fi'),w.ap?'ok':(n.ssid?((n.signal_dbm!=null&&n.signal_dbm<-72)?'warn':'ok'):'warn')]];
 if(i.estop)chips.unshift(['E-STOP','bad']);if(s.demo)chips.push(['ДЕМО','warn']);
 $('chips').innerHTML=chips.map(c=>`<span class="chip ${c[1]}">${esc(c[0])}</span>`).join('');
 $('navver').textContent='v'+s.version;
 const tl=[['ESP32',!d.mcu_port?(d.connecting?'підключення…':'✖ не знайдено'):(d.mcu&&d.mcu.dead?'✖ порт втрачено':(mOk?'✔ на зв\'язку':'⚠ мовчить')),mOk?'ok':'bad'],
  ['LiDAR',d.lidar_hz?('✔ '+d.lidar_hz+' Гц'):(d.lidar_port?('⚠ '+((d.lidar&&d.lidar.state)||'немає сканів')):(d.lidar_busy?'пошук…':'✖ не знайдено')),d.lidar_hz?'ok':'warn'],
  ['Батарея',fmt(v,2,' В'),vcls],['Кут. швидкість',fmt(i.yaw_rate,1,' °/с'),''],['Нахил',fmt(i.tilt,1,'°'),(i.tilt||0)>20?'warn':''],
  ['Wi-Fi',w.ap?'точка '+(w.ap_ssid||''):((n.ssid||'—')+(n.signal_dbm!=null?' '+n.signal_dbm+' dBm':'')),n.ssid||w.ap?'ok':'warn'],
  ['Живлення Pi',!s.power?'—':(s.power.undervolt_now?'ПРОСАДКА!':(s.power.undervolt_since_boot?'були просадки':'норма')),!s.power?'mut':(s.power.undervolt_now?'bad':(s.power.undervolt_since_boot?'warn':'ok'))],
  ['Аварійна зупинка',i.estop?'АКТИВНА':'ні',i.estop?'bad':'ok']];
 $('tiles').innerHTML=tl.map(t=>`<div class="tile"><div class="k">${t[0]}</div><div class="v ${t[2]}">${esc(t[1])}</div></div>`).join('');
 $('devmsg').textContent=(d.status&&d.status!=='ok'?d.status+' · ':'')+'OLED: '+(s.oled||[]).join(' | ');
 const L=d.lidar;$('lidstat').textContent=L?('Стан: '+L.state+' · обертів '+L.scans+' · перезапусків '+L.restarts+(L.last_err?' · '+L.last_err:'')):(d.lidar_busy?'пошук LiDAR…':'LiDAR не підключено');
 const lc=d.lidar_check||{};$('lidbtn').disabled=!s.authed||lc.running||s.test.running;$('lidbtn').textContent=lc.running?'Перевірка триває…':'Перевірити LiDAR';
 if(lc.report){$('lidrep').classList.remove('hide');$('lidrep').textContent=(lc.t?'['+lc.t+'] ':'')+lc.report}
 const nr=s.near;$('near').textContent=nr&&nr.m?('найближче: '+nr.m.toFixed(2)+' м @ '+fmt(nr.bearing,0,'°')):'';
 document.querySelectorAll('[data-jinfo]').forEach(x=>x.textContent=s.jog_info||'');
 const er=s.errors||[];$('errbox').classList.toggle('hide',!er.length);$('nav_sys_n').classList.toggle('hide',!er.length&&!(s.power&&s.power.undervolt_now));
 if(er.length)$('errbox').innerHTML='<b>Останні помилки програми</b> (вона працює далі):<br><span class="small">'+er.map(e=>esc(e.t+' ['+e.where+'] '+e.err)).join('<br>')+'</span>';
 const sv=s.service||{};$('svcinfo').textContent='v'+s.version+' працює '+upt(sv.uptime_s)+' · запусків: '+(sv.starts||'?')+(sv.under_systemd?' · сервіс rover-test':' · запущено вручну');
 const lu=s.last_update;if(lu&&lu.result==='rolled_back')$('syserr').textContent='⚠ Оновлення до v'+lu.to+' не стартувало — повернуто v'+lu.from+'.';
 const up=s.update||{};if(up.running&&!updBusy){$('updlog').classList.remove('hide');$('updlog').textContent='Триває оновлення...\n'+(up.log||[]).join('\n')}
 $('updbtn').disabled=!s.authed||up.running||s.test.running||updBusy;
 $('backups').innerHTML=(s.backups||[]).length?('Резервні копії: '+s.backups.map(n=>`<br>${esc(n)} <a href="#system" onclick="rollbackTo('${esc(n)}');return false">повернути</a>`).join('')):'';
 if(SEC==='system'){$('log').textContent=(s.logs||[]).map(l=>l[1]+'  '+l[2]).join('\n');$('log').scrollTop=1e9}
 $('resetbtn').classList.toggle('hide',!i.estop)}
const TESTRES=['full','quick','arcs','heading','turns','route','dataset','goto','marks','learn','research'];
function resKey(s){return (s.results||[]).map(x=>x.name+(x.excluded?1:0)+(x.analysis_error?1:0)).join()+JSON.stringify(s.reanalysis||{})}
function reanalyze(n){post('/api/reanalyze',{name:n}).then(j=>{if(j&&j.ok===false)alert(j.err)})}
let RL=null,rlLast=-1,rlPoll=null;
function rlTime(t){t=String(t||'');let m=t.match(/^(\d{4})-(\d\d)-(\d\d)[ T](\d\d):(\d\d)/);if(m)return {d:m[3]+'.'+m[2],h:m[4]+':'+m[5]};
 m=t.match(/(\d{4})(\d\d)(\d\d)_(\d\d)(\d\d)/);return m?{d:m[3]+'.'+m[2],h:m[4]+':'+m[5]}:{d:'?',h:t}}
async function rlLoad(){const r=await tfetch('/api/relabel',{headers:hdr()},8000).catch(()=>null);if(!r||!r.ok){$('rlmsg').textContent='не вдалося отримати список';return}
 RL=await r.json();$('rlbox').classList.remove('hide');$('rlsurfs').innerHTML=(RL.surfaces||[]).map(x=>`<option value="${esc(x)}">`).join('');
 const T=n=>n==='freedrive'?'Вільна їзда (навчання)':(MODE_T[n]||(tinfo(n)||{title:n||'?'}).title);let day='',h='';
 (RL.runs||[]).forEach((x,i)=>{const t=rlTime(x.time);if(t.d!==day){day=t.d;h+=`<div style="margin-top:8px"><b>${esc(day)}</b> <a href="#results" class="small" onclick="rlDay('${esc(day)}');return false">позначити день</a></div>`}
  h+=`<label style="display:block;padding:3px 0" data-day="${esc(t.d)}"><input type="checkbox" data-i="${i}" onclick="rlClick(event,${i})"> ${esc(t.h)} · ${esc(T(x.mode))}${x.fast?' (швидко)':''}${x.short?' (скор.)':''}${x.aborted?' <span class="bad">перервано</span>':''} · <b>${esc(x.surface||'—')}</b>${x.relabeled?' <span class="small mut">(вже виправлено)</span>':''}<br><span class="small mut">${esc(x.name)}</span></label>`});
 $('rllist').innerHTML=h||'<span class="mut">прогонів немає</span>';rlState(RL.state)}
function rlBoxes(){return [...document.querySelectorAll('#rllist input[type=checkbox]')]}
function rlClick(ev,i){const b=rlBoxes();if(ev.shiftKey&&rlLast>=0){const [a,c]=[Math.min(rlLast,i),Math.max(rlLast,i)];for(let k=a;k<=c;k++)b[k].checked=b[i].checked}rlLast=i;rlCount()}
function rlDay(d){const ls=[...document.querySelectorAll('#rllist label[data-day="'+d+'"] input')];const on=!ls.every(x=>x.checked);ls.forEach(x=>x.checked=on);rlCount()}
function rlCount(){const n=rlBoxes().filter(x=>x.checked).length;$('rlbtn').textContent=n?'Перенести вибрані ('+n+')':'Перенести вибрані'}
async function rlGo(){const names=rlBoxes().filter(x=>x.checked).map(x=>RL.runs[+x.dataset.i].name),sf=($('rlsurf').value||'').trim();
 if(!names.length){alert('Позначте прогони');return}if(!sf){alert('Вкажіть правильне покриття');return}
 if(!confirm('Перенести '+names.length+' прогонів на покриття «'+sf+'»?\nМодель обох покриттів буде перераховано, навчені моделі — навчено заново (кілька хвилин у фоні).'))return;
 const j=await post('/api/relabel',{names,surface:sf});if(j&&j.ok===false){alert(j.err);return}$('rlmsg').textContent='виконується…';rlWatch()}
function rlState(st){st=st||{};$('rlmsg').textContent=st.msg?((st.running?'⏳ ':'')+st.msg):'';$('rllog').classList.toggle('hide',!(st.log||[]).length);$('rllog').textContent=(st.log||[]).join('\n');$('rlbtn').disabled=!!st.running}
function rlWatch(){clearInterval(rlPoll);rlPoll=setInterval(async()=>{const r=await tfetch('/api/relabel',{headers:hdr()},8000).catch(()=>null);if(!r||!r.ok)return;const j=await r.json();rlState(j.state);if(!(j.state||{}).running){clearInterval(rlPoll);rlLoad()}},2000)}
function renderResults(s){const T=n=>MODE_T[n]||(tinfo(n)||{title:n||'?'}).title;const k=resKey(s);if($('results').dataset.k===k)return;$('results').dataset.k=k;
 const ra=s.reanalysis;$('reanal').innerHTML=ra?(ra.running?'⏳ Повторний аналіз '+esc(ra.name)+'…':'Повторний аналіз '+esc(ra.name)+': '+esc(ra.msg||'')):'';
 $('results').innerHTML=(s.results||[]).map(x=>{const inc=TESTRES.includes(x.mode)&&!x.short&&!x.aborted;
  return `<tr><td><b>${esc(x.time)}</b> · ${esc(T(x.mode))}${x.surface&&x.mode!=='paper'&&x.mode!=='open_data'?' · '+esc(x.surface):''}${x.short?' (скор.)':''}${x.aborted?' <span class="bad">перервано</span>':''}<br><span class="small mut" style="word-break:break-all">${esc(x.name)} · ${x.size_mb} МБ</span>
  ${x.analysis_error?`<br><span class="bad small">⚠ аналіз не вдався</span> <button class="sec" style="padding:4px 10px;font-size:13px" onclick="reanalyze('${esc(x.name)}')">Повторити аналіз</button>`:''}
  ${inc?`<br><label class="inc"><input type="checkbox" ${x.excluded?'':'checked'} onchange="post('/api/paper_include',{name:'${esc(x.name)}',include:this.checked})"> у зведенні для статті</label>`:''}
  ${x.name.startsWith('wave_rover_test_')&&!x.analysis_error?` <a href="#results" class="small" onclick="if(confirm('Повторити аналіз цього прогону новою версією програми? 1–3 хв.'))reanalyze('${esc(x.name)}');return false">переаналізувати</a>`:''}</td>
  <td style="white-space:nowrap;text-align:right"><a href="/results/${encodeURIComponent(x.name)}">ZIP</a>${x.has_html?` · <a href="/api/paper_html?name=${encodeURIComponent(x.name)}" target="_blank">відкрити</a>`:''}${x.has_report?` · <a href="#results" onclick="showReport('${esc(x.name)}');return false">звіт</a>`:''}</td></tr>`}).join('')||'<tr><td class="mut">ще немає</td></tr>'}
async function showReport(name){if(shownReport===name){$('report').classList.add('hide');shownReport='';return}
 const r=await fetch('/api/report?name='+encodeURIComponent(name));$('report').textContent=r.ok?await r.text():'звіту немає';$('report').classList.remove('hide');shownReport=name}
function renderLearn(s){const L0=s.learn||{},L=L0.kind==='research'?Object.assign({},L0,{result:null,summary:null,msg:'дослідження моделей (розділ «Стаття»): '+(L0.msg||'')}):L0;
 $('lrnruns').innerHTML='Результатів «Е. Датасет»: <b>'+(s.dataset_runs==null?'?':s.dataset_runs)+'</b>'+(s.dataset_runs?'':' — спершу виконайте тест «Е. Датасет» (2–3 рази, з різних місць)');
 $('lrnbtn').disabled=!s.authed||L.running||s.test.running||!s.dataset_runs;$('lrnstop').classList.toggle('hide',!L.running);
 $('lrnrun').classList.toggle('hide',!L.running);if(L.running){const p=Math.round(100*(L.progress||0));$('lrnbar').style.width=p+'%';$('lrnpct').textContent=p+'%';$('lrnmsg').textContent=(L.msg||'')+(L.elapsed!=null?' · '+L.elapsed+' с':'')}
 $('lrnerr').textContent=L.err?'Помилка: '+L.err:'';
 $('lrnlog').classList.toggle('hide',!(L.log||[]).length);$('lrnlog').textContent=(L.log||[]).join('\n');
 let h='';if(L.result){h='<p><b>Готово.</b> <a href="/results/'+encodeURIComponent(L.result)+'">ZIP</a> · <a href="#results" onclick="showReport(\''+esc(L.result)+'\');location.hash=\'#results\';return false">звіт</a></p>';
  if(L.summary)h+='<table><tr><th>модель (тест)</th><th>0,5 с, м</th><th>1 с, м</th><th>2 с, м</th><th>5 с, м</th><th>курс 2 с, °</th></tr>'+Object.keys(L.summary).map(n=>{const r=L.summary[n];return `<tr><td>${esc(n)}</td><td>${fmt(r.h5,3)}</td><td>${fmt(r.h10,3)}</td><td>${fmt(r.h20,3)}</td><td>${fmt(r.h50,3)}</td><td>${fmt(r.head20,1)}</td></tr>`}).join('')+'</table><p class="small mut">Похибка положення: середня відстань між прогнозом і фактичною траєкторією.</p>'}
 if($('lrnres').dataset.k!==String(L.result)+(L.summary?1:0)){$('lrnres').innerHTML=h;$('lrnres').dataset.k=String(L.result)+(L.summary?1:0)}}
function renderModel(s){renderLearn(s);surfRender('surfsel',s);const m=s.model||{};const names={k_delta:['k_Δ, рад/с на од. (поворот у русі)',3],line_k:['лінійне підсилення, м/с на од.',3],line_u0:['мертва зона прямого руху u₀',4],lidar_forward_deg:['вісь лідара відносно носа, °',2]};
 const stb=m.spin_table?m.spin_table.map(x=>(+x[0]).toFixed(2)+'→'+Math.round(x[1])).join(', '):null;
 $('modeltbl').innerHTML=Object.keys(names).map(k=>`<tr><td>${names[k][0]}</td><td style="text-align:right"><b>${m[k]!=null?(+m[k]).toFixed(names[k][1]):'<span class="mut">вбудоване</span>'}</b></td></tr>`).join('')+
  `<tr><td>поворот на місці, u → °/с</td><td style="text-align:right" class="small"><b>${stb?esc(stb):'<span class="mut">вбудоване</span>'}</b></td></tr>`+
  (m.k_delta_table?`<tr><td>k_Δ за швидкістю, u → рад/с на од.</td><td style="text-align:right" class="small"><b>${esc(m.k_delta_table.map(x=>(+x[0]).toFixed(2)+'→'+(+x[1]).toFixed(1)).join(', '))}</b></td></tr>`:'')+
  (m.updated?`<tr><td colspan="2" class="small mut">оновлено ${esc(m.updated)} · ${esc(m.source||'')}${m.online_updated?' · довчання під час їзди: '+esc(m.online_updated):''}</td></tr>`:'');
 const O=s.online;if(O){for(const [id,k] of [['onl_en','enabled'],['onl_ap','apply'],['onl_rt','retrain']]){const e=$(id);if(e&&document.activeElement!==e)e.checked=!!O[k]}
  const I=O.ident||{},st=I.spin_table?I.spin_table.map(x=>(+x[0]).toFixed(2)+'→'+Math.round(x[1])).join(', '):'—';
  $('onlstat').innerHTML=(O.enabled?(O.recording?'<b class="ok">● запис епізоду</b> · ':'')+'Записано на покритті «'+esc(s.surface||'')+'»: <b>'+O.minutes_surface+' хв</b> вільної їзди'+(O.session?' (зараз '+O.episodes+' еп., '+O.minutes_session+' хв)':''):'<span class="mut">вимкнено</span>')+
   '<br>Оцінки з їзди (усталених ділянок '+(I.samples||0)+'): розворот u→°/с '+esc(st)+(I.line?'; прямий рух '+I.line.line_k+' м/с на од., u₀ '+I.line.line_u0:'')+(I.k_delta_table?'; k_Δ '+esc(I.k_delta_table.map(x=>(+x[0]).toFixed(2)+'→'+(+x[1]).toFixed(1)).join(', ')):'')+
   (O.ratio?'<br>Розворот зараз: <b>'+Math.round(100*O.ratio)+' %</b> від моделі (за '+O.levels+' рівнями)'+(O.suggest&&O.suggest.length?' — <span class="warn">модель варто підтягнути</span>':' — модель відповідає'):'')+
   (O.hint?'<br><span class="warn">'+esc(O.hint)+'</span>':'')+
   (O.applied&&O.applied.length?'<br><span class="mut">Підтягнуто: '+O.applied.map(a=>a.t+' '+a.what.join(', ')).join('; ')+'</span>':'')+
   (O.retrain_msg?'<br><span class="mut">'+esc(O.retrain_msg)+'</span>':'')}}
function renderWifi(s){const w=s.wifi||{},n=s.net||{};
 const st=w.ap?`<b class="ok">Працює точка доступу ${esc(w.ap_ssid)}</b> · клієнтів: ${w.ap_clients} · http://${esc(w.ap_ip)}:${s.port}`:
  (n.iface==='wlan0'&&n.ip?`<b class="ok">Підключено до ${esc(n.ssid||'?')}</b> · IP ${esc(n.ip)}${n.signal_dbm!=null?' · '+n.signal_dbm+' dBm':''}`:(s.demo?'<b>ДЕМО</b>: мережа не змінюється':`<b class="warn">Немає Wi-Fi IP</b>${w.no_ip_s!=null?' вже '+w.no_ip_s+' с':''}`));
 $('wifistat').innerHTML=st+`<br><span class="mut">Роутер: <b>${esc(w.ssid||'?')}</b> (профіль ${esc(w.profile||'?')})${w.busy?' · ⏳ '+esc(w.busy):''}${w.msg?' · '+esc(w.msg):''}</span>`;
 document.querySelectorAll('input[name=wpol]').forEach(r=>{r.checked=(r.value===w.policy);r.disabled=!s.authed||s.test.running});
 $('apinfo').innerHTML=`Точка ровера: <b>${esc(w.ap_ssid||'ROVER-AP')}</b>, пароль <b>${esc(w.ap_pass||'')}</b>, сторінка <b>http://${esc(w.ap_ip||'10.42.0.1')}:${s.port}</b>. Після перемикання сторінка втратить зв'язок — підключіть телефон до нової мережі (адресу покаже екран ровера).`;
 if(!wifiFilled&&w.ssid){wifiFilled=true;$('wssid').value=w.ssid}}
function renderConsole(s){const c=s.console||{};const q=c.quick||[];const k=q.map(x=>x[0]).join();
 if(k!==qKey){qKey=k;$('qcmds').innerHTML=q.map((x,i)=>`<button class="sec qbtn" title="${esc(x[1])}" onclick="conQuick(${i})">${esc(x[0])}</button>`).join('')}
 $('conhist').innerHTML=(c.history||[]).map(h=>`<option value="${esc(h)}">`).join('');$('conrun').disabled=!s.authed||s.test.running||c.busy;if(c.busy&&!conPoll)conStartPoll()}
function conQuick(i){const q=(S.console.quick||[])[i];if(!q)return;$('concmd').value=q[1];conRun()}
async function conRun(cmd,preset){cmd=cmd||$('concmd').value.trim();if(!cmd&&!preset)return;
 const j=await post('/api/shell',{cmd,preset,sudo_password:$('sudopw').value,timeout:+$('contmo').value||60});
 if(!j||j.ok===false){$('conerr').textContent=(j&&j.err)||'помилка';return}$('conerr').textContent='';conId=j.id;conLen=0;$('conout').textContent='$ '+(preset?'[інсталятор]':cmd)+'\n';conStartPoll()}
function conInstall(){if(!confirm('Запустити install_service.sh окремо від програми?\nВиправить профіль Wi-Fi, створить точку ROVER-AP, дозволи sudo і перезапустить програму. Wi-Fi може зникнути на ~20 с.'))return;conRun('','install')}
function conStartPoll(){if(conPoll)return;conPoll=setInterval(async()=>{try{const r=await tfetch('/api/shell?since='+conLen,{headers:hdr(),cache:'no-store'},2000);const j=await r.json();
  if(j.id==null){clearInterval(conPoll);conPoll=null;return}
  if(j.id!==conId){conId=j.id;conLen=0;$('conout').textContent='$ '+j.cmd+'\n';const r2=await tfetch('/api/shell?since=0',{headers:hdr()},2000);Object.assign(j,await r2.json())}
  if(j.out){$('conout').textContent+=j.out;$('conout').scrollTop=1e9}conLen=j.len;
  if(!j.running){$('conout').textContent+='\n[код '+j.rc+(j.killed?', перервано':'')+', '+j.dt+' с'+(j.truncated?', вивід обрізано':'')+']';clearInterval(conPoll);conPoll=null}}catch(e){}},400)}
async function wifiNow(a){if(!confirm(a==='ap_now'?'Увімкнути точку доступу ровера? Зв\'язок через роутер зникне.':'Підключитися до роутера? Якщо ви зараз через точку ровера — зв\'язок зникне.'))return;
 const j=await post('/api/wifi',{action:a,sudo_password:$('sudopw').value});$('wifierr').textContent=j&&j.ok===false?j.err:(j&&j.msg||'')}
async function wifiSave(){const ssid=$('wssid').value.trim();if(!ssid){alert('Введіть SSID');return}
 if(!confirm('Зберегти мережу «'+ssid+'» і підключитися? Якщо дані хибні — у режимі «Авто» за хвилину ввімкнеться точка ровера.'))return;
 const j=await post('/api/wifi',{action:'client',ssid,psk:$('wpsk').value,connect:true,sudo_password:$('sudopw').value});$('wifierr').textContent=j&&j.ok===false?j.err:(j&&j.msg||'збережено');$('wpsk').value=''}
async function wifiScan(){$('wnets').textContent='пошук (до 20 с)...';const r=await tfetch('/api/wifi',{method:'POST',headers:hdr(),body:JSON.stringify({action:'scan'})},30000).catch(()=>null);
 const j=r?await r.json().catch(()=>null):null;if(!j||!j.nets){$('wnets').textContent='не вдалося';return}
 $('wnets').innerHTML=j.nets.map(n=>`<a href="#wifi" onclick="$('wssid').value=this.dataset.s;return false" data-s="${esc(n.ssid)}">${esc(n.ssid)}</a> ${n.signal}% ${esc(n.security||'')} к.${esc(n.chan)}${n.in_use?' <b>(підключено)</b>':''}`).join('<br>')+
  (j.profiles&&j.profiles.length?'<br><span class="mut">Профілі: '+j.profiles.map(p=>esc(p.name)+' → «'+esc(p.ssid||'?')+'»').join(', ')+'</span>':'')}
document.addEventListener('change',e=>{if(e.target.name==='wpol'){const v=e.target.value;
 if(!confirm('Режим Wi-Fi: «'+{auto:'Авто',ap:'Лише точка доступу',client:'Лише роутер'}[v]+'»?'+(v==='ap'?'\nЗв\'язок через роутер зникне — підключіться до мережі ровера.':''))){render();return}
 post('/api/wifi',{action:'policy',value:v,sudo_password:$('sudopw').value}).then(j=>{$('wifierr').textContent=j&&j.ok===false?j.err:(j&&j.msg||'')})}});

/* ---------- main render / poll ---------- */
function render(){const s=S;if(!s)return;
 $('pincard').classList.toggle('hide',!!s.authed);
 if(VER0===null)VER0=s.version;else if(s.version!==VER0){location.reload();return}
 renderStatus(s);renderTests(s);if(SEC==='drive')renderDrive(s);
 if(SEC==='results')renderResults(s);if(SEC==='model')renderModel(s);if(SEC==='paper')paperPoll();if(SEC==='wifi')renderWifi(s);if(SEC==='console')renderConsole(s);
 document.querySelectorAll('.pad').forEach(p=>p.style.opacity=(s.test.running||!s.authed)?.4:1)}
async function poll(){if(polling)return;polling=true;try{const r=await tfetch('/api/state?ct='+Date.now(),{headers:hdr(),cache:'no-store'},1500);S=await r.json();lastOk=Date.now();{const cb=$('clkbar');if(cb){cb.classList.toggle('hide',!S.clock_msg);cb.textContent=S.clock_msg||''}}
 if(PIN&&!S.authed){PIN='';try{localStorage.removeItem('rover_pin')}catch(e){}}render()}catch(e){}polling=false;
 const ok=Date.now()-lastOk<2000;$('linkdot').className='dot '+(ok?'ok':'bad');$('banner').style.display=ok?'none':'block'}
setInterval(poll,330);poll();

/* ---------- LiDAR drawing ---------- */
async function lidar(){if(!(SEC==='drive'||(SEC==='tests'&&WZ.step===2)))return;try{const r=await tfetch('/api/lidar',{headers:hdr(),cache:'no-store'},1500);drawAll(await r.json())}catch(e){}}
setInterval(lidar,500);
function areaRect(g,W,sc,a,fwd,col,dash){if(!a)return;const ang=-fwd*Math.PI/180,cs=Math.cos(ang),sn=Math.sin(ang);
 const P=[[a.front,a.left],[a.front,-a.right],[-a.back,-a.right],[-a.back,a.left]].map(([x,y])=>[W/2+(x*cs-y*sn)*sc,W/2-(x*sn+y*cs)*sc]);
 g.save();g.strokeStyle=col;g.lineWidth=2;g.setLineDash(dash?[6,5]:[]);g.beginPath();P.forEach((p,i)=>i?g.lineTo(p[0],p[1]):g.moveTo(p[0],p[1]));g.closePath();g.stroke();g.restore()}
function drawAll(j){LASTPTS=j;document.querySelectorAll('canvas.lidcv').forEach(c=>{if(c.offsetParent!==null)draw(c,j)})}
function draw(c,j){const g=c.getContext('2d'),W=c.width,R=3.0,sc=W/2/R;g.fillStyle='#0f1420';g.fillRect(0,0,W,W);
 g.strokeStyle='#2a3346';g.lineWidth=1;for(let k=1;k<=3;k++){g.beginPath();g.arc(W/2,W/2,k*sc,0,7);g.stroke()}
 g.fillStyle='#55657f';g.font='11px system-ui';g.fillText('1 м',W/2+sc+3,W/2-3);
 g.strokeStyle='#e02d1b';g.beginPath();g.arc(W/2,W/2,0.30*sc,0,7);g.stroke();
 const ti=tinfo(WZ.mode),sp=S&&S.space,fwd=sp?sp.fwd_deg:0;
 if(ti&&ti.req&&c.closest('#s_tests')){const v=sp&&sp.tests[WZ.mode];const col=!v?'#8892a6':(v.verdict==='insufficient'?'#ff5a3c':(v.verdict==='reduced'?'#f3b400':'#3ccf6e'));
  areaRect(g,W,sc,ti.req,fwd,col,false);areaRect(g,W,sc,ti.comfort,fwd,col,true);g.fillStyle=col;g.fillText(ti.title,8,W-10)}
 g.fillStyle='#7cc4ff';for(const p of (j.pts||[])){const x=W/2+p[0]*sc,y=W/2-p[1]*sc;if(x>=0&&x<W&&y>=0&&y<W)g.fillRect(x-1,y-1,2.4,2.4)}
 const pr=j.pred;if(pr&&pr.pts&&c.closest('#s_drive')){const fw=-((S&&S.space&&S.space.fwd_deg)||0)*Math.PI/180,cf=Math.cos(fw),sf=Math.sin(fw);
  g.strokeStyle='#ffd166';g.lineWidth=2;g.setLineDash([5,4]);g.beginPath();pr.pts.forEach((p,i)=>{const x=W/2+(p[0]*cf-p[1]*sf)*sc,y=W/2-(p[0]*sf+p[1]*cf)*sc;i?g.lineTo(x,y):g.moveTo(x,y)});g.stroke();g.setLineDash([]);
  g.fillStyle='#ffd166';g.fillText('прогноз 2 с: '+pr.model,8,32)}
 g.fillStyle='#ffd166';g.beginPath();g.moveTo(W/2+10,W/2);g.lineTo(W/2-7,W/2-7);g.lineTo(W/2-7,W/2+7);g.fill();
 if(j.age==null||j.age>1){g.fillStyle='#ff8a70';g.fillText('немає свіжих сканів',8,16)}}

/* ---------- jog ---------- */
const JV={f:[1,0],b:[-1,0],l:[0,1],r:[0,-1],fl:[1,0.6],fr:[1,-0.6],bl:[-1,0.6],br:[-1,-0.6]};
let jogKey=null;
function jogStart(k){if(!S||!S.authed||S.test.running)return;jogEnd(true);jogKey=k;const send=()=>{const v=JV[jogKey]||[0,0];post('/api/drive',{f:v[0],t:v[1]})};send();jogTimer=setInterval(send,100)}
function jogEnd(silent){if(jogTimer){clearInterval(jogTimer);jogTimer=null;jogKey=null;if(!silent)post('/api/jog_stop')}}
document.querySelectorAll('[data-j]').forEach(b=>{const k=b.dataset.j;
 b.addEventListener('pointerdown',e=>{e.preventDefault();b.setPointerCapture&&b.setPointerCapture(e.pointerId);jogStart(k)});
 ['pointerup','pointercancel','pointerleave','lostpointercapture'].forEach(ev=>b.addEventListener(ev,()=>jogEnd()));
 b.addEventListener('contextmenu',e=>e.preventDefault())});
const KEYS={};const KM={ArrowUp:'u',KeyW:'u',ArrowDown:'d',KeyS:'d',ArrowLeft:'l',KeyA:'l',ArrowRight:'r',KeyD:'r'};
function keyIntent(){const u=KEYS.u?1:0,d=KEYS.d?1:0,l=KEYS.l?1:0,r=KEYS.r?1:0;const f=u-d,t=l-r;
 if(!f&&!t){if(jogTimer)jogEnd();return}const k=(f>0?'f':f<0?'b':'')+(t>0?'l':t<0?'r':'');
 const map={f:'f',b:'b',l:'l',r:'r',fl:'fl',fr:'fr',bl:'bl',br:'br'};if(jogKey!==map[k])jogStart(map[k])}
document.addEventListener('keydown',e=>{if(SEC!=='drive'||e.target.tagName==='INPUT'||e.target.tagName==='SELECT')return;const k=KM[e.code];if(!k)return;e.preventDefault();if(!KEYS[k]){KEYS[k]=1;keyIntent()}});
document.addEventListener('keyup',e=>{const k=KM[e.code];if(!k)return;KEYS[k]=0;keyIntent()});
/* drive settings */
const DSL={max_u:v=>Math.round(v*100)+' %',turn_u:v=>Math.round(v*100)+' %',w_max:v=>v+' °/с',ramp_s:v=>(+v).toFixed(1)+' с'};
let drvFilled=false,drvT=null;
function drvSend(){clearTimeout(drvT);drvT=setTimeout(()=>{const b={};for(const k in DSL)b[k]=+$(k).value;b.slowdown=$('slowdown').checked;
 const a=document.querySelector('input[name=assist]:checked');if(a)b.assist=a.value;b.model=$('drvmodel').value;post('/api/drive_cfg',b)},250)}
for(const k in DSL){$(k).addEventListener('input',()=>{$('v_'+k).textContent=DSL[k]($(k).value);drvSend()})}
$('slowdown').addEventListener('change',drvSend);$('drvmodel').addEventListener('change',drvSend);
document.addEventListener('change',e=>{if(e.target.name==='assist')drvSend()});
function renderDrive(s){const d=s.drive||{};const st=d.settings||{};
 if(!drvFilled&&st.max_u!=null){drvFilled=true;for(const k in DSL){$(k).value=st[k];$('v_'+k).textContent=DSL[k](st[k])}$('slowdown').checked=!!st.slowdown;
  document.querySelectorAll('input[name=assist]').forEach(r=>r.checked=r.value===st.assist)}
 const RK=d.ranking||{},RR=RK.rows||{};
 const opts=(d.models||[]).map(n=>{const r=RR[n],b=n===RK.best;return `<option value="${esc(n)}" ${n===st.model?'selected':''}${b?' style="color:#15803d;font-weight:700"':''}>${b?'✅ ':''}${esc(n)}${r?' · '+(''+r.pos_cm).replace('.',',')+' см, '+(''+r.head_deg).replace('.',',')+'° за 2 с':''}${b?' — найкраща':''}</option>`}).join('');
 if($('drvmodel').dataset.k!==opts){$('drvmodel').innerHTML=opts;$('drvmodel').dataset.k=opts}
 $('drvmodel').style.borderColor=st.model&&st.model===RK.best?'#16a34a':'#c9ced6';$('drvmodel').style.background=st.model&&st.model===RK.best?'#effaf1':'';
 $('drvmodelinfo').textContent=d.learned?('Навчені моделі покриття «'+(s.surface||'')+'» завантажено.'+(RK.best?' ✅ Найкраща за точністю прогнозу на нових епізодах: «'+RK.best+'»'+(st.model!==RK.best?' (зараз вибрано іншу)':' — вибрано')+'.':'')):'Навчених моделей для покриття «'+(s.surface||'')+'» немає — доступна лише кінематична (з ідентифікації).';
 $('drvcmd').textContent=d.active?('L '+d.L.toFixed(2)+'  R '+d.R.toFixed(2)+(d.href?' · утримання курсу':'')):'';
 const o=s.odom||{};$('mappause').textContent=o.running?'Пауза':'Продовжити';
 const ex=s.explore||{};$('exbtn').disabled=!!ex.running||!s.authed||s.test.running||!!(s.nav&&s.nav.running);
 $('exstat').textContent=ex.phase&&ex.phase!=='idle'?('Стан: '+ex.phase+(ex.running?' (працює)':'')+' · досягнуто цілей '+ex.goals+', невдалих '+ex.failed+(ex.frontiers!=null?', меж '+ex.frontiers:'')+(ex.manual?', ручних втручань '+ex.manual:'')+(ex.backoffs?', від\'їздів '+ex.backoffs:'')+(ex.elapsed_s!=null?' · '+ex.elapsed_s+' с':'')+(ex.msg?' · '+ex.msg:'')):'';
 const gs=(d.guard_off_s||0);$('guardbtn').textContent=gs>0?('Увімкнути захист (вимкнено ще '+gs+' с)'):'Вимкнути захист від перешкод…';$('guardbtn').className=gs>0?'danger':'sec';
 const nv=s.nav||{};$('navgo').disabled=!!nv.running||!s.authed||s.test.running||!!ex.running;
 $('navstat').textContent=nv.phase&&nv.phase!=='idle'?('Стан: '+nv.phase+(nv.running?' · точка '+((nv.goal_i||0)+1)+' з '+(nv.n||0):'')+' · досягнуто '+(nv.reached||0)+(nv.skipped?', пропущено '+nv.skipped:'')+(nv.replans?', перепланувань '+nv.replans:'')+(nv.manual?', ручних втручань '+nv.manual:'')+(nv.msg?' · '+nv.msg:'')):'';
 if(nv.running||ex.running)drawMap();
 $('mapstat').textContent=o.scans?('сканів '+o.scans+', ICP '+Math.round(100*o.icp_share)+' %, SLAM: кадрів '+(o.nodes||0)+', замикань петель '+(o.loops||0)+', прив\'язок після поворотів '+(o.reanchor||0)+', вільна площа '+o.area_m2+' м², '+o.ms+' мс/скан · поза ('+o.pose.join(', ')+'°)'):'карта не будується'}
let MAPD=null;async function mapPoll(){if(SEC!=='drive'||!S||!S.odom||!S.odom.scans)return;try{const r=await tfetch('/api/map',{headers:hdr(),cache:'no-store'},2500);MAPD=await r.json();drawMap()}catch(e){}}
setInterval(mapPoll,1000);
// ---- surface picker (select of existing surfaces + «нове»)
function surfRender(id,s){const sel=$(id);if(!sel||document.activeElement===sel)return;const inf=s.surfaces_info||[],cur=s.surface||'';
 const names=inf.map(x=>x.name);if(!names.some(n=>n.toLowerCase()===cur.toLowerCase()))names.push(cur);
 const k=names.join('|')+'#'+cur+'#'+inf.map(x=>x.ident?1:0).join('');if(sel.dataset.k===k)return;sel.dataset.k=k;
 sel.innerHTML=names.map(n=>{const x=inf.find(i=>i.name.toLowerCase()===n.toLowerCase())||{};return `<option value="${esc(n)}" ${n.toLowerCase()===cur.toLowerCase()?'selected':''}>${esc(n)}${x.ident?' ✓':' — без ідентифікації'}</option>`}).join('')+'<option value="__new__">➕ Нове покриття…</option>';
 const h=$(id+'_hint');if(h)h.innerHTML=s.has_ident?'<span class="ok">✓ ідентифікацію виконано</span>'+(s.surface_learn?' · навчені моделі є':' · навчених моделей ще немає'):'<span class="warn">Ще немає ідентифікації — почніть з «Повна ідентифікація» або набору тестів.</span>'}
function surfChange(id){const v=$(id).value;if(v==='__new__'){$(id+'_new').classList.remove('hide');$(id+'_name').focus();return}
 $(id+'_new').classList.add('hide');post('/api/surface',{name:v}).then(j=>{if(j.ok===false)alert(j.err);$(id).dataset.k='';if(WZ.mode==='suite')suitePlanLoad()})}
function surfCreate(id){const v=$(id+'_name').value.trim();if(!v){alert('Введіть назву покриття');return}
 post('/api/surface',{name:v}).then(j=>{if(j.ok===false){alert(j.err);return}$(id+'_name').value='';$(id+'_new').classList.add('hide');$(id).dataset.k='';$(id).blur();if(WZ.mode==='suite')suitePlanLoad()})}
function surfCancel(id){$(id+'_new').classList.add('hide');$(id).dataset.k='';$(id).blur();render()}
// ---- test series
let SPLAN=null,splanKey='';
async function suitePlanLoad(){const pr=(document.querySelector('input[name=spreset]:checked')||{}).value||'fast30';
 try{const r=await tfetch('/api/suite_plan?preset='+pr,{headers:hdr()},5000);SPLAN=await r.json();renderSuitePlan()}catch(e){}}
function hm(m){m=Math.round(m);return m<60?m+' хв':Math.floor(m/60)+' год '+(m%60)+' хв'}
function renderSuitePlan(){const P=SPLAN;if(!P)return;
 $('w3plan').innerHTML=P.steps.length?`<ol style="margin:4px 0 4px 18px;padding:0">${P.steps.map(x=>`<li>${esc(x.title)} <span class="mut">${x.bg?'':'~'+x.min+' хв'}</span></li>`).join('')}</ol>
  <b>Разом ~${hm(P.minutes)}</b> на покритті «${esc(P.surface)}».${P.minutes>70?' <span class="warn">Батареї може не вистачити: набір сам зупиниться при '+11.1+' В — зарядіть і запустіть ще раз, зроблене збережеться.</span>':''}
  ${P.marks_left?'<br><span class="mut">Тест «З» (мітки, потрібна людина) — окремо, ще '+P.marks_left+' раз(и).</span>':''}`:
  '<span class="ok">Усі автоматичні тести на цьому покритті вже є.</span>'+(P.marks_left?' Лишився тест «З» (потрібна людина).':'');
 $('startbtn').disabled=!P.steps.length||!S||!S.authed}
const SST={wait:'○',run:'▶',done:'✔',fail:'✖',skip:'⤼',warn:'⚠'};
const MTITLE={full:'ідентифікація',arcs:'А. дуги',dataset:'Е. датасет',learn:'навчання',heading:'Б. курс',turns:'В. повороти',route:'Г. квадрат',goto:'Ж. точка A→B'};
function suiteRetry(U){if(!confirm('Пройти ще раз: '+U.retry.map(m=>MTITLE[m]||m).join(', ')+'?'))return;
 post('/api/suite',{preset:'retry',checks:[1,1,1],autonomous:!!U.autonomous,surface:U.surface}).then(j=>{if(j.ok===false)alert(j.err)})}
function renderSuite(s){const U=s.suite,el=$('w4suite');const on=!!(U&&(U.running||WZ.mode==='suite'));el.classList.toggle('hide',!on||!U);if(!on||!U)return;
 const left=U.steps.filter(x=>x.status==='wait'||x.status==='run').reduce((a,x)=>a+x.min,0);
 el.innerHTML=`<div class="suite"><b>Набір тестів</b> · «${esc(U.surface)}»${U.autonomous?' · <span class="ok">автономно</span>':''} · минуло ${hm(U.elapsed/60)}${U.running?' · залишилось ~'+hm(left):''}
  <ul>${U.steps.map((x,i)=>`<li class="${i===U.idx&&U.running?'cur':''}">${SST[x.status]||'·'} ${esc(x.title)}${x.note?' <span class="small '+(x.status==='fail'?'bad':(x.status==='warn'?'warn':'mut'))+'">— '+esc(x.note)+'</span>':''}</li>`).join('')}</ul>
  ${U.bg&&(U.bg.current||U.bg.learn||U.bg.queue)?'<p class="small mut">У фоні: '+[U.bg.current?'аналіз '+esc(U.bg.current)+(U.bg.queue?' (+'+U.bg.queue+' у черзі)':''):'',U.bg.learn?'навчання моделей '+Math.round(100*(U.bg.learn_p||0))+' %':''].filter(Boolean).join(' · ')+'</p>':''}
  ${U.running?'<button class="sec" onclick="post(\'/api/suite\',{action:\'stop\'})">Зупинити набір після цього кроку</button>':'<p><b>'+esc(U.msg||'')+'</b></p>'+
   (U.retry&&U.retry.length?'<p class="small">Не вдалося або відкинуто (у зведення не потрапить): <b>'+U.retry.map(m=>MTITLE[m]||m).join(', ')+'</b></p><button id="retrybtn">Пройти їх ще раз</button>':
    '<p class="small ok">Усі кроки вдалися — дані готові для зведення.</p>')}</div>`;
 const rb=$('retrybtn');if(rb)rb.onclick=()=>suiteRetry(U)}
// ---- article section
let PAP=null,papAt=0,papKey=null;
async function paperPoll(force){if(!S||!S.authed||(!force&&Date.now()-papAt<2500))return;papAt=Date.now();
 try{const r=await tfetch('/api/paper',{headers:hdr(),cache:'no-store'},4000);PAP=await r.json();renderPaper()}catch(e){}}
function covCls(n,need){return !n?'cv0':(n>=need?'cv2':'cv1')}
function renderPaper(){const P=PAP;if(!P||P.err){$('covnext').textContent=P&&P.err?'Помилка: '+P.err:'';return}
 const sf=P.surfaces||[],cur=(S.surface||'').trim().toLowerCase().replace(/\s+/g,' ');
 $('covtbl').innerHTML='<tr><th>тест</th>'+sf.map(x=>`<th class="${x.key===cur?'covcur':''}">${esc(x.name)}</th>`).join('')+'<th>потрібно</th></tr>'+
  P.tests.map(t=>'<tr><td>'+esc(t.title)+'</td>'+sf.map(x=>{const c=(P.cells[t.mode]||{})[x.key]||{};return `<td class="${c.ok?'cv2':covCls(c.n,t.need)} ${x.key===cur?'covcur':''}">${c.n?c.n+(c.ok?' ✓':''):'—'}${c.fast?'<span class="small mut"> ⏱</span>':''}${c.demo?'<span class="small mut"> емул.</span>':''}</td>`}).join('')+`<td class="mut">${t.need}</td></tr>`).join('');
 $('covnext').textContent=P.next||'';
 const pend=(P.marks||[]).filter(m=>!m.has_truth).length;$('nav_paper_n').classList.toggle('hide',!pend);
 const mk=(P.marks||[]).map(m=>m.name+(m.has_truth?1:0)).join();
 if(mk!==papKey){papKey=mk;$('marklist').innerHTML=(P.marks||[]).length?(P.marks||[]).map((m,i)=>`<div class="mk"><b>${esc(m.surface)}</b> · ${esc(m.started)}
   ${m.has_truth?`<span class="ok"> ✓ виміри введено</span><br><span class="small">${esc(m.summary||'')}</span>`:'<span class="warn"> чекає вимірів</span>'}
   <details ${m.has_truth?'':'open'} ontoggle="if(this.open)mkFill(${i})"><summary class="small">${m.has_truth?'змінити виміри':'ввести виміри'}</summary>
   <label class="small">Від центру лідара до переднього краю бампера, мм<input type="text" inputmode="decimal" id="mkoff${i}" value="${P.offset_mm!=null?P.offset_mm:''}" placeholder="напр. 115"></label>
   <div class="small mut" style="margin:6px 0 2px">Відстані між мітками, см (порожнє — не міряли; потрібно щонайменше 3):</div>
   <div class="mkgrid">${(P.pairs||[]).map(p=>`<label>${p[0]}–${p[1]}<input type="text" inputmode="decimal" id="mk${i}_${p[0]}-${p[1]}"></label>`).join('')}</div>
   <button style="margin-top:8px" onclick="mkSave(${i})">Зберегти і порівняти</button><div class="small" id="mkres${i}"></div></details></div>`).join(''):
   '<p class="small mut">Ще немає прогонів тесту «З. Перевірка за мітками».</p>';(P.marks||[]).forEach((m,i)=>{if(!m.has_truth)mkFill(i)})}
 const J=P.job||{},lt=P.last||{};$('pbbtn').disabled=!!J.running||S.test.running;
 const ln=(n,html)=>n?`<a href="/results/${encodeURIComponent(n)}">ZIP</a>${html?` · <a href="/api/paper_html?name=${encodeURIComponent(n)}" target="_blank"><b>відкрити</b></a>`:''} <span class="mut">${esc(n)}</span>`:'';
 $('pbres').innerHTML=(J.running&&J.kind==='paper'?'⏳ формується...':'')+(J.err&&J.kind==='paper'?'<span class="bad">Помилка: '+esc(J.err)+'</span> ':'')+(lt.paper?'Останнє: '+ln(lt.paper,true):'');
 $('odres').innerHTML=(J.running&&J.kind==='open_data'?'⏳ експорт...':'')+(J.err&&J.kind==='open_data'?'<span class="bad">Помилка: '+esc(J.err)+'</span> ':'')+(lt.open_data?'Останній: '+ln(lt.open_data):'');
 $('fullsz').textContent=P.export_mb!=null?'Зараз ≈'+P.export_mb+' МБ.':'';
 const pk=lt.pack||[],pj=(J.kind==='pack'||J.kind==='pack_new');
 $('packres').innerHTML=(J.running&&pj?'⏳ '+esc(J.msg||'')+' '+Math.round(100*(J.progress||0))+' %':'')+(J.err&&pj?'<span class="bad">Помилка: '+esc(J.err)+'</span> ':'')+
  (pk.length&&!(J.running&&pj)?'Останній пакет ('+pk.length+' част., '+lt.pack_mb+' МБ) — завантажте всі частини:<br>'+pk.map((n,i)=>`<a href="/pack/${encodeURIComponent(n)}">частина ${i+1}</a>`).join(' · '):'');
 $('fullres').innerHTML=(J.running&&J.kind==='full'?'⏳ пакування (кілька хвилин)...':'')+(J.err&&J.kind==='full'?'<span class="bad">Помилка: '+esc(J.err)+'</span> ':'')+(lt.full_export?'Останній: '+ln(lt.full_export):'');
 const L=P.learn||{},rs=L.kind==='research';$('rsbtn').disabled=L.running||S.test.running;$('rsrun').classList.toggle('hide',!(L.running&&rs));
 if(L.running&&rs){const p=Math.round(100*(L.progress||0));$('rsbar').style.width=p+'%';$('rspct').textContent=p+'%';$('rsmsg').textContent=(L.msg||'')+(L.elapsed!=null?' · '+L.elapsed+' с':'')}
 $('rserr').textContent=rs&&L.err?'Помилка: '+L.err:'';
 $('rsres').innerHTML=lt.research?'Останнє: <a href="/results/'+encodeURIComponent(lt.research)+'">ZIP</a> · <a href="#results" onclick="showReport(\''+esc(lt.research)+'\');location.hash=\'#results\';return false">звіт</a>':''}
async function mkFill(i){const m=(PAP.marks||[])[i];if(!m||!m.has_truth)return;try{const r=await tfetch('/api/truth?name='+encodeURIComponent(m.name),{headers:hdr()},3000);const j=await r.json();
 const t=j.truth||{};if(t.offset_mm!=null)$('mkoff'+i).value=t.offset_mm;for(const k in (t.distances||{})){const e=$('mk'+i+'_'+k);if(e)e.value=t.distances[k]}
 if(j.eval)$('mkres'+i).innerHTML=mkTable(j.eval)}catch(e){}}
function mkTable(ev){const E={static:'LiDAR у зупинці',odom:'LiDAR у русі',dr:'гіроскоп + модель'};const st=ev.stats||{};
 return '<table style="margin-top:6px"><tr><th>оцінка</th><th>відстаней</th><th>|похибка|, см</th><th>макс., см</th><th>систем., см</th></tr>'+Object.keys(E).filter(k=>st[k]).map(k=>`<tr><td>${E[k]}</td><td>${st[k].n}</td><td>${st[k].mean_abs_cm}</td><td>${st[k].max_abs_cm}</td><td>${st[k].bias_cm}</td></tr>`).join('')+'</table>'}
async function mkSave(i){const m=PAP.marks[i],d={};for(const p of PAP.pairs){const k=p[0]+'-'+p[1],v=$('mk'+i+'_'+k).value.trim();if(v)d[k]=v}
 const j=await post('/api/truth',{name:m.name,offset_mm:$('mkoff'+i).value,distances:d});
 if(!j||j.ok===false){$('mkres'+i).innerHTML='<span class="bad">'+esc((j&&j.err)||'помилка')+'</span>';return}
 $('mkres'+i).innerHTML=mkTable(j.eval);papKey='';paperPoll(true)}
function paperJob(kind){const box={paper:'pbres',open_data:'odres',full:'fullres',pack:'packres',pack_new:'packres'}[kind];
 post('/api/paper',{kind}).then(j=>{if(j&&j.ok===false){const e=$(box);if(e)e.innerHTML='<span class="bad">Не вдалося почати: '+esc(j.err||'')+'</span>';else alert(j.err)}
  paperPoll(true);setTimeout(()=>paperPoll(true),2500);setTimeout(()=>paperPoll(true),8000)})}
// ---- map ruler
let RULER=[],MAPT=null;
let MAPMODE='ruler',NAVPTS=[];
const MMHINT={ruler:'Лінійка: торкніться двох точок на карті — покаже відстань (порівняйте з рулеткою). Третій дотик — скинути.',
 point:'Торкніться місця на карті, куди їхати, і натисніть «Поїхали». Шлях будується в обхід перешкод; якщо на шляху з\'явиться нова перешкода — ровер перепланує. Будь-яка команда з джойстика ставить автоматику на паузу.',
 route:'Торкайтеся точок по черзі — ровер проїде їх у цьому порядку (до 30). Між точками шлях планується в обхід перешкод.'};
function mapMode(m){MAPMODE=m;document.querySelectorAll('.mmode button').forEach(b=>b.classList.toggle('on',b.dataset.mm===m));$('maphint').textContent=MMHINT[m];
 $('navbox').classList.toggle('hide',m==='ruler');if(m==='point'&&NAVPTS.length>1)NAVPTS=NAVPTS.slice(-1);drawMap()}
function navClear(){NAVPTS=[];drawMap()}
function navGo(){if(!NAVPTS.length){alert('Спершу позначте точку на карті');return}post('/api/nav',{action:'go',points:NAVPTS}).then(j=>{if(j.ok===false)alert(j.err)})}
function guardToggle(){const d=(S&&S.drive)||{};if(d.guard_off_s>0){post('/api/guard',{on:true});return}
 if(confirm('Вимкнути зупинку перед перешкодами на 90 с?\n\nРовер їхатиме вперед/назад лише повзком (до 15 %), але НЕ зупиниться перед перешкодою. Використовуйте, тільки щоб виїхати з тупика, і стежте за ровером.'))post('/api/guard',{on:false}).then(j=>{if(j.ok===false)alert(j.err)})}
document.addEventListener('DOMContentLoaded',()=>{mapMode('ruler');const c=$('mapcv');if(c)c.addEventListener('click',ev=>{if(!MAPT)return;const b=c.getBoundingClientRect(),k=c.width/b.width;
 const px=(ev.clientX-b.left)*k,py=(ev.clientY-b.top)*k;const T=MAPT;const x=((px-T.ox)/T.sc+T.x0)*T.res,y=(T.h-(py-T.oy)/T.sc+T.y0)*T.res;
 if(MAPMODE==='ruler')RULER=RULER.length>=2?[]:RULER.concat([[x,y]]);
 else if(MAPMODE==='point')NAVPTS=[[+x.toFixed(3),+y.toFixed(3)]];
 else if(NAVPTS.length<30)NAVPTS.push([+x.toFixed(3),+y.toFixed(3)]);drawMap()})});
function drawMap(){const c=$('mapcv'),g=c.getContext('2d'),W=c.width;g.fillStyle='#cdcdcd';g.fillRect(0,0,W,W);const M=MAPD&&MAPD.map;if(!M)return;
 const bytes=atob(M.data);const sc=Math.min(W/M.w,W/M.h,40),ox=(W-M.w*sc)/2,oy=(W-M.h*sc)/2;
 for(let iy=0;iy<M.h;iy++)for(let ix=0;ix<M.w;ix++){const v=bytes.charCodeAt(iy*M.w+ix);if(!v)continue;g.fillStyle=v===2?'#111':'#fff';g.fillRect(ox+ix*sc,oy+(M.h-1-iy)*sc,Math.ceil(sc),Math.ceil(sc))}
 const P=(x,y)=>[ox+(x/M.res-M.x0)*sc,oy+(M.h-(y/M.res-M.y0))*sc];
 const tr=MAPD.trail||[];if(tr.length>1){g.strokeStyle='#2563eb';g.lineWidth=2;g.beginPath();tr.forEach((p,i)=>{const q=P(p[0],p[1]);i?g.lineTo(q[0],q[1]):g.moveTo(q[0],q[1])});g.stroke()}
 const ps=MAPD.pose;if(ps){const q=P(ps[0],ps[1]),a=-ps[2]*Math.PI/180;g.fillStyle='#e02d1b';g.beginPath();g.moveTo(q[0]+10*Math.cos(a),q[1]+10*Math.sin(a));
  g.lineTo(q[0]+7*Math.cos(a+2.5),q[1]+7*Math.sin(a+2.5));g.lineTo(q[0]+7*Math.cos(a-2.5),q[1]+7*Math.sin(a-2.5));g.fill()}
 MAPT={ox,oy,sc,x0:M.x0,y0:M.y0,res:M.res,h:M.h};
 const line=(pts,col,w,dash)=>{if(pts.length<2)return;g.strokeStyle=col;g.lineWidth=w;g.setLineDash(dash||[]);g.beginPath();pts.forEach((p,i)=>{const q=P(p[0],p[1]);i?g.lineTo(q[0],q[1]):g.moveTo(q[0],q[1])});g.stroke();g.setLineDash([])};
 const NV=(S&&S.nav)||{},EX=(S&&S.explore)||{};
 if(ps&&EX.running&&EX.path&&EX.path.length)line([[ps[0],ps[1]]].concat(EX.path),'#7c3aed',2,[5,4]);
 if(ps&&NV.running&&NV.path&&NV.path.length)line([[ps[0],ps[1]]].concat(NV.path),'#16a34a',3);
 const gp=NV.running?(NV.goals||[]):NAVPTS;if(MAPMODE!=='ruler'||NV.running){line(gp,'#d97706',1.5,[3,4]);
  gp.forEach((p,i)=>{const q=P(p[0],p[1]),done=NV.running&&i<NV.goal_i;g.fillStyle=done?'#9ca3af':'#d97706';g.beginPath();g.arc(q[0],q[1],7,0,7);g.fill();
   g.fillStyle='#fff';g.font='bold 10px system-ui';g.fillText(String(i+1),q[0]-3,q[1]+4)})}
 if(RULER.length){g.strokeStyle='#d97706';g.fillStyle='#d97706';g.lineWidth=2;const a=P(RULER[0][0],RULER[0][1]);g.beginPath();g.arc(a[0],a[1],4,0,7);g.fill();
  if(RULER.length>1){const b=P(RULER[1][0],RULER[1][1]);g.beginPath();g.arc(b[0],b[1],4,0,7);g.fill();g.beginPath();g.moveTo(a[0],a[1]);g.lineTo(b[0],b[1]);g.stroke();
   const d=Math.hypot(RULER[1][0]-RULER[0][0],RULER[1][1]-RULER[0][1]);g.font='bold 14px system-ui';g.fillStyle='#000';g.fillText((d*100).toFixed(0)+' см',(a[0]+b[0])/2+6,(a[1]+b[1])/2-6)}}
 g.fillStyle='#333';g.font='11px system-ui';g.fillText('1 клітинка = '+Math.round(M.res*100)+' см; масштаб '+(W/sc*M.res).toFixed(1)+' м по ширині',6,W-6)}
window.addEventListener('blur',()=>jogEnd());document.addEventListener('visibilitychange',()=>{if(document.hidden)jogEnd()});
</script></body></html>
"""


# ============================================================================
#  Main
# ============================================================================
# ============================================================================
#  Main: single instance, restart without reboot
# ============================================================================
SRV = None
LOCK_FD = None


def acquire_lock():
    global LOCK_FD
    CONF_DIR.mkdir(parents=True, exist_ok=True)
    LOCK_FD = os.open(str(CONF_DIR / "rover_web.lock"), os.O_RDWR | os.O_CREAT, 0o644)
    try:
        fcntl.flock(LOCK_FD, fcntl.LOCK_EX | fcntl.LOCK_NB)
        return True
    except OSError:
        return False


def restart_program(delay=0.5):
    """Re-exec this program in place (same PID -> systemd keeps tracking it). Pi is not rebooted."""
    time.sleep(delay)
    CTL.log_line("=== Перезапуск програми ===")
    try:
        CTL.emergency_stop("перезапуск програми")
        time.sleep(0.2)
        CTL.shutdown()
        if SRV:
            SRV.server_close()
    except Exception:
        pass
    sys.stdout.flush()
    os.execv(sys.executable, [sys.executable] + sys.argv)


def main():
    global CTL, SRV
    ap = argparse.ArgumentParser(description="WAVE ROVER — веб-сервіс калібрування")
    ap.add_argument("--port", type=int, default=int(os.getenv("ROVER_WEB_PORT", "8080")))
    ap.add_argument("--pin", default=os.getenv("ROVER_PIN"))
    ap.add_argument("--mcu-port", default=os.getenv("SERIAL_PORT"))
    ap.add_argument("--lidar-port", default=os.getenv("LIDAR_PORT"))
    ap.add_argument("--demo", action="store_true", help="емулятор ESP32+LiDAR замість ровера")
    args = ap.parse_args()
    if not acquire_lock():
        ip, _ = get_ip()
        print("\n! Програма калібрування ВЖЕ ПРАЦЮЄ (найімовірніше як сервіс rover-test, що стартує сам).")
        print("  Просто відкрийте сторінку: http://%s:%d" % (ip or "<IP ровера>", args.port))
        print("  Щоб запустити вручну з видимим журналом:  ./start_manual.sh")
        sys.exit(4)
    try:
        SRV = ThreadingHTTPServer(("0.0.0.0", args.port), Handler)
    except OSError as e:
        print("\n! Порт %d зайнятий (%s). Інша програма вже слухає цей порт." % (args.port, e))
        sys.exit(5)
    SRV.daemon_threads = True
    pending = None if args.demo and os.getenv("XDG_CONFIG_HOME", "").endswith(".trial_conf") else \
        upd.startup_check(CONF_DIR, HERE, log=print)
    if pending == "rolled_back":
        SRV.server_close()
        sys.stdout.flush()
        os.execv(sys.executable, [sys.executable] + sys.argv)      # start the restored previous version
    CTL = Controller(args)
    lu = _last_update()
    if lu and lu.get("result") == "rolled_back":
        CTL.log_line("! Оновлення до v%s не змогло стартувати — автоматично повернуто v%s" % (lu.get("to"), lu.get("from")))
    if isinstance(pending, dict):
        CTL.log_line("Нова версія v%s стартувала (спроба %d) — підтвердження через 30 с роботи" % (pending.get("to"), pending.get("attempts")))

        def _confirm():
            m = upd.confirm(CONF_DIR)
            if m:
                CTL.log_line("✔ Оновлення v%s → v%s підтверджено" % (m.get("from"), m.get("to")))
        tm = threading.Timer(30.0, _confirm)
        tm.daemon = True
        tm.start()
    CTL.log_line("WAVE ROVER веб-сервіс v%s, порт %d, PIN %s%s%s" % (
        core.VERSION, args.port, CTL.pin, " (ДЕМО)" if args.demo else "",
        " — сервіс systemd" if os.getenv("INVOCATION_ID") else " — запущено вручну"))

    def on_term(signum, frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, on_term)
    try:
        SRV.serve_forever(poll_interval=0.3)
    except KeyboardInterrupt:
        pass
    finally:
        CTL.log_line("Зупинка програми")
        try:
            CTL.emergency_stop("зупинка програми")
            if CTL.mcu:
                CTL.mcu.oled(["Rover Test", "prohrama zupynena", "", ""])
        except Exception:
            pass
        time.sleep(0.2)
        CTL.shutdown()
        SRV.server_close()


if __name__ == "__main__":
    main()
