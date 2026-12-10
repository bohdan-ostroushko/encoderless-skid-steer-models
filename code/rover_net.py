"""WAVE ROVER — Wi-Fi (client / own access point) and web console helpers.

Everything goes through NetworkManager (nmcli). Root actions use `sudo -n` (passwordless rule from
install_service.sh or the Raspberry Pi OS default), or `sudo -S` with a password typed on the page.

Wi-Fi policy (stored in config.json, key "wifi_policy"):
  auto   — connect to the client network; if there is no IP for ~60 s, start own access point ROVER-AP.
           While the AP is up and nobody is connected to it for 3 min, try the client network again.
  client — only the client network (no access point ever).
  ap     — always own access point ROVER-AP (most stable: does not depend on the router).
"""
import os
import re
import shlex
import signal
import subprocess
import tempfile
import threading
import time

AP_PROFILE = "rover-ap"
AP_SSID = os.getenv("ROVER_AP_SSID", "ROVER-AP")
AP_PASS = os.getenv("ROVER_AP_PASS", "change-me-please")
AP_IP = "10.42.0.1"
POLICIES = ("auto", "client", "ap")
NMCLI = "/usr/bin/nmcli"


def run(cmd, timeout=10.0, inp=None):
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout, input=inp)
        return r.returncode, ((r.stdout or "") + (r.stderr or "")).strip()
    except subprocess.TimeoutExpired:
        return -2, "тайм-аут %.0f с" % timeout
    except Exception as e:
        return -1, repr(e)


def sudo(cmd, password=None, timeout=20.0):
    """Run cmd as root: `sudo -n` (no password) or `sudo -S` with the password from the page."""
    if password:
        return run(["sudo", "-S", "-p", ""] + list(cmd), timeout, inp=password + "\n")
    return run(["sudo", "-n"] + list(cmd), timeout)


def _nm_split(line):
    """nmcli -t output: fields separated by ':' with '\\:' escaped."""
    out, cur, esc = [], "", False
    for ch in line:
        if esc:
            cur += ch
            esc = False
        elif ch == "\\":
            esc = True
        elif ch == ":":
            out.append(cur)
            cur = ""
        else:
            cur += ch
    out.append(cur)
    return out


def nm_running():
    rc, out = run(["systemctl", "is-active", "NetworkManager"], 3)
    return out.strip() == "active"


def active_connections():
    rc, out = run([NMCLI, "-t", "-f", "NAME,TYPE,DEVICE", "connection", "show", "--active"], 5)
    res = []
    if rc == 0:
        for line in out.splitlines():
            f = _nm_split(line)
            if len(f) >= 3:
                res.append({"name": f[0], "type": f[1], "device": f[2]})
    return res


def wifi_profiles():
    rc, out = run([NMCLI, "-t", "-f", "NAME,TYPE,AUTOCONNECT", "connection", "show"], 5)
    res = []
    if rc != 0:
        return res
    for line in out.splitlines():
        f = _nm_split(line)
        if len(f) >= 3 and "wireless" in f[1]:
            rc2, ssid = run([NMCLI, "-g", "802-11-wireless.ssid,802-11-wireless.mode", "connection", "show", f[0]], 5)
            parts = [x.replace("\\:", ":") for x in ssid.splitlines()] if rc2 == 0 else []
            res.append({"name": f[0], "autoconnect": f[2], "ssid": parts[0] if parts else None,
                        "mode": parts[1] if len(parts) > 1 else None})
    return res


def scan(rescan=True):
    rc, out = run([NMCLI, "-t", "-f", "IN-USE,SSID,SIGNAL,SECURITY,CHAN", "device", "wifi", "list",
                   "--rescan", "yes" if rescan else "auto"], 25)
    nets = {}
    if rc != 0:
        return [], out
    for line in out.splitlines():
        f = _nm_split(line)
        if len(f) < 5 or not f[1]:
            continue
        try:
            sig = int(f[2])
        except ValueError:
            sig = 0
        if f[1] not in nets or nets[f[1]]["signal"] < sig:
            nets[f[1]] = {"ssid": f[1], "signal": sig, "security": f[3], "chan": f[4], "in_use": f[0] == "*"}
    return sorted(nets.values(), key=lambda n: -n["signal"]), ""


def ap_active():
    return any(c["name"] == AP_PROFILE for c in active_connections())


def ap_stations():
    rc, out = run(["iw", "dev", "wlan0", "station", "dump"], 3)
    return len(re.findall(r"^Station ", out, re.M)) if rc == 0 else 0


def ensure_ap_profile(password=None):
    """Create/refresh the access-point profile (WPA2, shared IPv4 = DHCP for the phone)."""
    exists = any(p["name"] == AP_PROFILE for p in wifi_profiles())
    args = ["802-11-wireless.mode", "ap", "802-11-wireless.band", "bg", "802-11-wireless.channel", "6",
            "802-11-wireless.ssid", AP_SSID, "ipv4.method", "shared", "ipv4.addresses", AP_IP + "/24",
            "ipv6.method", "disabled", "wifi-sec.key-mgmt", "wpa-psk", "wifi-sec.psk", AP_PASS,
            "wifi-sec.proto", "rsn", "wifi-sec.pairwise", "ccmp", "wifi-sec.group", "ccmp", "wifi-sec.pmf", "disable",
            "connection.autoconnect", "no"]
    if exists:
        return sudo([NMCLI, "connection", "modify", AP_PROFILE] + args, password)
    return sudo([NMCLI, "connection", "add", "type", "wifi", "ifname", "wlan0", "con-name", AP_PROFILE] + args,
                password)


def ap_up(password=None):
    rc, out = ensure_ap_profile(password)
    if rc != 0:
        return rc, "профіль точки доступу: " + out
    return sudo([NMCLI, "connection", "up", AP_PROFILE], password, 40)


def ap_down(password=None):
    return sudo([NMCLI, "connection", "down", AP_PROFILE], password, 20)


def client_up(profile, password=None):
    return sudo([NMCLI, "connection", "up", profile], password, 45)


def set_client(profile, ssid, psk, password=None):
    """Create or rewrite the client profile with exact SSID (case matters!) and password."""
    exists = any(p["name"] == profile for p in wifi_profiles())
    args = ["802-11-wireless.ssid", ssid, "802-11-wireless.mode", "infrastructure",
            "connection.autoconnect", "yes", "connection.autoconnect-priority", "10",
            "ipv4.method", "auto", "802-11-wireless.powersave", "2"]
    if psk:
        args += ["wifi-sec.key-mgmt", "wpa-psk", "wifi-sec.psk", psk]
    if exists:
        return sudo([NMCLI, "connection", "modify", profile] + args, password)
    return sudo([NMCLI, "connection", "add", "type", "wifi", "ifname", "wlan0", "con-name", profile] + args,
                password)


def fix_ssid_case(profile, password=None, log=print):
    """The router may broadcast 'OBP' while the profile says 'obp' -> NetworkManager never connects.
    If the scan shows exactly one network that matches case-insensitively, copy its exact spelling."""
    prof = [p for p in wifi_profiles() if p["name"] == profile]
    if not prof or not prof[0]["ssid"]:
        return False
    want = prof[0]["ssid"]
    nets, _ = scan(rescan=True)
    exact = [n for n in nets if n["ssid"] == want]
    near = [n for n in nets if n["ssid"].lower() == want.lower() and n["ssid"] != want]
    if exact or len(near) != 1:
        return False
    real = near[0]["ssid"]
    rc, out = sudo([NMCLI, "connection", "modify", profile, "802-11-wireless.ssid", real], password)
    log("Wi-Fi: у профілі «%s» SSID «%s», а мережа називається «%s» — виправлено%s" % (
        profile, want, real, "" if rc == 0 else " НЕ вдалося: " + out[:120]))
    return real if rc == 0 else False


def profile_ssid(profile):
    for p in wifi_profiles():
        if p["name"] == profile:
            return p["ssid"]
    return None


# ============================================================================
#  Web console: one command at a time, streamed output, timeout, kill
# ============================================================================
class Console:
    MAX_OUT = 200_000

    def __init__(self, cwd):
        self.cwd = str(cwd)
        self.lock = threading.Lock()
        self.job = None
        self.seq = 0
        self.history = []

    def busy(self):
        j = self.job
        return bool(j and j["running"])

    def start(self, cmd, password=None, timeout=60.0):
        cmd = (cmd or "").strip()
        if not cmd:
            return False, "порожня команда"
        if len(cmd) > 2000:
            return False, "задовга команда"
        with self.lock:
            if self.busy():
                return False, "попередня команда ще виконується (є кнопка «Перервати»)"
            self.seq += 1
            timeout = max(1.0, min(600.0, float(timeout or 60)))
            askpass = None
            env = dict(os.environ)
            env.update({"TERM": "dumb", "LANG": env.get("LANG", "C.UTF-8"), "SYSTEMD_PAGER": "", "PAGER": "cat",
                        "NO_COLOR": "1"})
            if password:
                fd, askpass = tempfile.mkstemp(prefix="rover_askpass_")
                os.write(fd, b"#!/bin/sh\nprintf '%s\\n' \"$ROVER_SUDO_PW\"\n")
                os.close(fd)
                os.chmod(askpass, 0o700)
                env["SUDO_ASKPASS"] = askpass
                env["ROVER_SUDO_PW"] = password
                wrap = 'sudo(){ command sudo -A "$@"; }; '
            else:
                wrap = 'sudo(){ command sudo -n "$@"; }; '
            job = {"id": self.seq, "cmd": cmd, "out": "", "rc": None, "running": True, "t0": time.time(),
                   "dt": None, "timeout": timeout, "truncated": False, "killed": False}
            try:
                p = subprocess.Popen(["/bin/bash", "-c", wrap + cmd], cwd=self.cwd, env=env, stdin=subprocess.DEVNULL,
                                     stdout=subprocess.PIPE, stderr=subprocess.STDOUT, start_new_session=True)
            except Exception as e:
                if askpass:
                    os.unlink(askpass)
                return False, repr(e)
            job["proc"] = p
            self.job = job
            self.history = ([cmd] + [h for h in self.history if h != cmd])[:30]
        threading.Thread(target=self._reader, args=(job, askpass), daemon=True).start()
        threading.Thread(target=self._timer, args=(job,), daemon=True).start()
        return True, job["id"]

    def _reader(self, job, askpass):
        p = job["proc"]
        try:
            while True:
                b = p.stdout.read1(4096) if hasattr(p.stdout, "read1") else p.stdout.read(4096)
                if not b:
                    break
                if len(job["out"]) < self.MAX_OUT:
                    job["out"] += b.decode("utf-8", "replace")
                else:
                    job["truncated"] = True
            p.wait()
        finally:
            if askpass:
                try:
                    os.unlink(askpass)
                except OSError:
                    pass
            job["rc"] = p.returncode
            job["dt"] = round(time.time() - job["t0"], 1)
            job["running"] = False

    def _timer(self, job):
        t_end = job["t0"] + job["timeout"]
        while job["running"] and time.time() < t_end:
            time.sleep(0.2)
        if job["running"]:
            job["out"] += "\n[тайм-аут %.0f с — команду перервано]\n" % job["timeout"]
            self.kill(job)

    def kill(self, job=None):
        job = job or self.job
        if not job or not job["running"]:
            return False
        job["killed"] = True
        try:
            os.killpg(job["proc"].pid, signal.SIGTERM)
            time.sleep(0.5)
            if job["running"]:
                os.killpg(job["proc"].pid, signal.SIGKILL)
        except Exception:
            pass
        return True

    def state(self, since=0):
        j = self.job
        if not j:
            return {"id": None, "history": self.history}
        out = j["out"]
        since = max(0, min(int(since or 0), len(out)))
        return {"id": j["id"], "cmd": j["cmd"], "running": j["running"], "rc": j["rc"], "dt": j["dt"],
                "elapsed": round(time.time() - j["t0"], 1), "len": len(out), "out": out[since:],
                "truncated": j["truncated"], "killed": j["killed"], "history": self.history}


QUICK_COMMANDS = [
    ("Стан Wi-Fi", "nmcli device status; echo; iw dev wlan0 link; echo; ip -4 addr show wlan0"),
    ("Мережі поруч", "nmcli -f IN-USE,SSID,SIGNAL,SECURITY,CHAN device wifi list --rescan yes"),
    ("Профілі", "nmcli -f NAME,TYPE,AUTOCONNECT,AUTOCONNECT-PRIORITY,DEVICE connection show; echo; "
                "for c in $(nmcli -g NAME,TYPE connection show | grep wireless | cut -d: -f1); do "
                "echo \"$c -> SSID: $(nmcli -g 802-11-wireless.ssid connection show \"$c\")\"; done"),
    ("Журнал Wi-Fi", "journalctl -u NetworkManager -n 60 --no-pager"),
    ("Журнал програми", "journalctl -u rover-test -n 80 --no-pager"),
    ("Живлення / температура", "vcgencmd get_throttled; vcgencmd measure_temp; uptime; free -h; df -h /"),
    ("USB / порти", "ls -l /dev/serial/by-id/ /dev/ttyUSB* /dev/ttyAMA0 2>&1; lsusb"),
    ("Країна Wi-Fi", "iw reg get | head -5; raspi-config nonint get_wifi_country 2>/dev/null"),
    ("numpy (швидше навчання)", "python3 -c 'import numpy;print(\"numpy\", numpy.__version__, \"уже встановлено\")' 2>/dev/null || sudo apt-get install -y python3-numpy"),
]


def install_cmd(here):
    """Installer must survive the service restart it performs -> run it as a separate transient unit."""
    sh = os.path.join(str(here), "install_service.sh")
    return ("U=rover-install-$(date +%%s); sudo systemd-run --unit=$U --collect --setenv=ROVER_USER=$(id -un) "
            "/bin/bash %s && echo \"Інсталятор запущено окремо ($U). Wi-Fi може зникнути на ~20 с, програма "
            "перезапуститься. Потім: journalctl -u $U --no-pager\"" % shlex.quote(sh))
