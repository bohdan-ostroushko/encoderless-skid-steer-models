#!/usr/bin/env bash
# =============================================================================
#  WAVE ROVER — встановлення програми калібрування v2.5 (повторний запуск безпечний):
#      sudo ./install_service.sh                     мережа OBP / <ap-password>
#      sudo ./install_service.sh "МояМережа" "пароль"  інша мережа роутера
#  Можна запустити і зі сторінки: «Консоль → Застосувати системні налаштування».
#  1) Wi-Fi роутера: профіль "obp" з ТОЧНОЮ назвою мережі (регістр літер!), автопідключення
#  2) власна точка доступу ROVER-AP / <ap-password> (http://10.42.0.1:8080), вмикається програмою
#  3) доступ до USB-serial і діагностики (групи dialout, adm, video)
#  4) дозволи sudo для кнопок сторінки (nmcli, iw, вимкнення/перезавантаження)
#  5) сервіс rover-test: автозапуск, перезапуск при збої (перезапускається ОСТАННІМ кроком)
# =============================================================================
set -u
WIFI_SSID="${1:-OBP}"
WIFI_PASS="${2:-<ap-password>}"
PROFILE="obp"
AP_PROFILE="rover-ap"
AP_SSID="ROVER-AP"
AP_PASS="<ap-password>"
WIFI_COUNTRY="UA"
WEB_PORT="8080"

if [ "$(id -u)" -ne 0 ]; then exec sudo bash "$0" "$@"; fi
DIR="$(cd "$(dirname "$0")" && pwd)"
RUN_USER="${ROVER_USER:-${SUDO_USER:-}}"
if [ -z "$RUN_USER" ] || [ "$RUN_USER" = "root" ]; then RUN_USER="$(stat -c %U "$DIR" 2>/dev/null)"; fi
if [ -z "$RUN_USER" ] || [ "$RUN_USER" = "root" ]; then RUN_USER="$(logname 2>/dev/null || echo pi)"; fi
PY="$(command -v python3)"
IW="$(command -v iw || echo /usr/sbin/iw)"
NMCLI="$(command -v nmcli || echo /usr/bin/nmcli)"
WPACLI="$(command -v wpa_cli || echo /usr/sbin/wpa_cli)"
SYSTEMCTL="$(command -v systemctl)"
echo "== WAVE ROVER v2.5 | користувач: $RUN_USER | папка: $DIR | python: $PY"

# ---- 1. Wi-Fi роутера -----------------------------------------------------------
echo "== [1/5] Wi-Fi роутера \"$WIFI_SSID\""
command -v raspi-config >/dev/null 2>&1 && raspi-config nonint do_wifi_country "$WIFI_COUNTRY" >/dev/null 2>&1
rfkill unblock wifi >/dev/null 2>&1 || true
"$IW" dev wlan0 set power_save off >/dev/null 2>&1 || true
HAVE_NM=0
if command -v nmcli >/dev/null 2>&1 && systemctl is-active --quiet NetworkManager; then HAVE_NM=1; fi

if [ "$HAVE_NM" = 1 ]; then
  mkdir -p /etc/NetworkManager/conf.d
  printf '[connection]\nwifi.powersave = 2\n' > /etc/NetworkManager/conf.d/rover-wifi-powersave-off.conf
  # знайти мережу в ефірі БЕЗ урахування регістру і взяти точне написання ("obp" -> "OBP")
  LIST="$(nmcli -t -f SSID,SECURITY dev wifi list --rescan yes 2>/dev/null)"
  REAL="$(printf '%s\n' "$LIST" | awk -F: -v w="$WIFI_SSID" 'tolower($1)==tolower(w){print $1; exit}')"
  SEC="$(printf '%s\n' "$LIST" | awk -F: -v w="$WIFI_SSID" 'tolower($1)==tolower(w){sub(/^[^:]*:/,""); print; exit}')"
  if [ -n "$REAL" ]; then
    [ "$REAL" != "$WIFI_SSID" ] && echo "   ! мережа в ефірі називається \"$REAL\" (а не \"$WIFI_SSID\") — використовую \"$REAL\""
    WIFI_SSID="$REAL"
    echo "   мережу видно, захист: ${SEC:-?}"
  else
    echo "   ! мережа \"$WIFI_SSID\" зараз не видна — профіль усе одно буде записано (перевірте назву і регістр)"
  fi
  KEYMGMT="wpa-psk"
  if echo "$SEC" | grep -q "WPA3" && ! echo "$SEC" | grep -qE "WPA2|WPA1"; then KEYMGMT="sae"; fi
  OPTS=(802-11-wireless.ssid "$WIFI_SSID" 802-11-wireless.mode infrastructure
        wifi-sec.key-mgmt "$KEYMGMT" wifi-sec.psk "$WIFI_PASS"
        connection.autoconnect yes connection.autoconnect-priority 100 connection.autoconnect-retries 0
        802-11-wireless.powersave 2 ipv4.method auto)
  if nmcli -t -f NAME connection show | grep -qx "$PROFILE"; then
    # modify (не delete): активне з'єднання не рветься, якщо скрипт запущено зі сторінки
    nmcli connection modify "$PROFILE" "${OPTS[@]}" && echo "   профіль \"$PROFILE\" оновлено: SSID \"$WIFI_SSID\", $KEYMGMT"
  else
    nmcli connection add type wifi ifname wlan0 con-name "$PROFILE" "${OPTS[@]}" >/dev/null \
      && echo "   профіль \"$PROFILE\" створено: SSID \"$WIFI_SSID\", $KEYMGMT"
  fi
  CUR="$(nmcli -t -f NAME,DEVICE connection show --active 2>/dev/null | awk -F: '$2=="wlan0"{print $1}')"
  if [ "$CUR" = "$PROFILE" ]; then
    echo "   уже підключено через \"$PROFILE\" — не перепідключаю"
  elif [ "$CUR" = "$AP_PROFILE" ]; then
    echo "   зараз працює точка доступу ровера — не перемикаю (керування на сторінці «Wi-Fi»)"
  elif nmcli --wait 30 connection up "$PROFILE" >/dev/null 2>&1; then
    echo "   підключено до \"$WIFI_SSID\""
  else
    echo "   зараз не підключилося — програма в режимі «Авто» через 1 хв увімкне точку доступу $AP_SSID"
  fi
else
  WPA=/etc/wpa_supplicant/wpa_supplicant.conf
  if [ -f "$WPA" ]; then
    grep -q "^country=" "$WPA" || sed -i "1i country=$WIFI_COUNTRY" "$WPA"
    if ! grep -q "ssid=\"$WIFI_SSID\"" "$WPA"; then
      printf '\nnetwork={\n    ssid="%s"\n    psk="%s"\n    priority=100\n}\n' "$WIFI_SSID" "$WIFI_PASS" >> "$WPA"
    fi
    "$WPACLI" -i wlan0 reconfigure >/dev/null 2>&1 || true
    echo "   мережу додано до wpa_supplicant (без NetworkManager точка доступу недоступна)"
  else
    echo "   ! не знайдено ні NetworkManager, ні wpa_supplicant.conf — налаштуйте Wi-Fi вручну"
  fi
fi

# ---- 2. власна точка доступу ------------------------------------------------------
echo "== [2/5] Точка доступу $AP_SSID (пароль $AP_PASS)"
if [ "$HAVE_NM" = 1 ]; then
  if ! command -v dnsmasq >/dev/null 2>&1 && ! dpkg -s dnsmasq-base >/dev/null 2>&1; then
    echo "   встановлюю dnsmasq-base (роздача адрес телефону)..."
    apt-get install -y dnsmasq-base >/dev/null 2>&1 && echo "   встановлено" || echo "   ! не вдалося (немає інтернету?) — точка може не роздавати адреси"
  fi
  AOPTS=(802-11-wireless.ssid "$AP_SSID" 802-11-wireless.mode ap 802-11-wireless.band bg 802-11-wireless.channel 6
         ipv4.method shared ipv4.addresses 10.42.0.1/24 ipv6.method disabled
         wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$AP_PASS" wifi-sec.proto rsn wifi-sec.pairwise ccmp
         wifi-sec.group ccmp wifi-sec.pmf disable connection.autoconnect no)
  if nmcli -t -f NAME connection show | grep -qx "$AP_PROFILE"; then
    nmcli connection modify "$AP_PROFILE" "${AOPTS[@]}" && echo "   профіль \"$AP_PROFILE\" оновлено"
  else
    nmcli connection add type wifi ifname wlan0 con-name "$AP_PROFILE" "${AOPTS[@]}" >/dev/null && echo "   профіль \"$AP_PROFILE\" створено"
  fi
  echo "   вмикається програмою: режим «Авто» (якщо роутера немає 1 хв) або «Лише точка доступу»"
  echo "   підключення: Wi-Fi $AP_SSID / $AP_PASS -> http://10.42.0.1:$WEB_PORT"
else
  echo "   пропущено (немає NetworkManager)"
fi

# ---- 3. groups -----------------------------------------------------------------
echo "== [3/5] Права доступу"
for g in dialout adm video netdev; do getent group "$g" >/dev/null && usermod -aG "$g" "$RUN_USER"; done
echo "   $RUN_USER: dialout (USB-serial), adm (журнали), video (vcgencmd), netdev"

# ---- 4. sudo rules for the web page ----------------------------------------------
echo "== [4/5] Дозволи для кнопок сторінки"
SUDOERS=/etc/sudoers.d/rover-test
cat > "$SUDOERS" <<EOF
$RUN_USER ALL=(root) NOPASSWD: $SYSTEMCTL poweroff, $SYSTEMCTL reboot
$RUN_USER ALL=(root) NOPASSWD: $NMCLI
$RUN_USER ALL=(root) NOPASSWD: $IW
$RUN_USER ALL=(root) NOPASSWD: $WPACLI -i wlan0 reconfigure
EOF
chmod 440 "$SUDOERS"
if visudo -cf "$SUDOERS" >/dev/null; then echo "   готово (nmcli, iw, вимкнення/перезавантаження без пароля)"; else echo "   ! помилка sudoers — файл видалено"; rm -f "$SUDOERS"; fi

# ---- 5. service (LAST: restarting it may stop a page-started run of this script) ----
echo "== [5/5] Сервіс rover-test (автозапуск)"
chmod +x "$DIR"/*.sh "$DIR"/*.py 2>/dev/null || true
chown -R "$RUN_USER": "$DIR" 2>/dev/null || true
cat > /etc/systemd/system/rover-test.service <<EOF
[Unit]
Description=WAVE ROVER calibration web service (http://<IP>:$WEB_PORT)
After=network.target NetworkManager.service
Wants=network-online.target

[Service]
Type=simple
User=$RUN_USER
SupplementaryGroups=dialout adm video
WorkingDirectory=$DIR
Environment=PYTHONUNBUFFERED=1
Environment=ROVER_WEB_PORT=$WEB_PORT
Environment=ROVER_WIFI_SSID=$WIFI_SSID
Environment=ROVER_WIFI_PROFILE=$PROFILE
ExecStartPre=-+$IW dev wlan0 set power_save off
ExecStart=$PY $DIR/rover_web.py
Restart=always
RestartSec=3
KillSignal=SIGTERM
TimeoutStopSec=10

[Install]
WantedBy=multi-user.target
EOF
systemctl daemon-reload
systemctl enable rover-test.service >/dev/null 2>&1

IP="$(hostname -I 2>/dev/null | awk '{print $1}')"
PIN="$(sudo -u "$RUN_USER" python3 -c 'import json,os;print(json.load(open(os.path.expanduser("~/.config/rover_test/config.json")))["pin"])' 2>/dev/null)"
echo
echo "=================================================================="
echo " ГОТОВО."
echo " Сторінка:  http://${IP:-<IP ровера>}:$WEB_PORT   (через точку ровера: http://10.42.0.1:$WEB_PORT)"
echo " PIN:       ${PIN:-дивіться на екрані ровера}   (постійний; також на OLED)"
echo " Якщо скрипт запускали вперше — перезавантажте Pi один раз (права груп):  sudo reboot"
echo "------------------------------------------------------------------"
echo "   ./start_manual.sh                 запуск вручну з видимим журналом"
echo "   sudo systemctl restart rover-test перезапустити програму"
echo "   journalctl -u rover-test -f       журнал сервісу"
echo "=================================================================="
echo " Перезапускаю сервіс rover-test..."
systemctl restart rover-test.service
sleep 3
if systemctl is-active --quiet rover-test.service; then
  echo " сервіс працює і стартуватиме сам при кожному ввімкненні"
else
  echo " ! сервіс не стартував — журнал: journalctl -u rover-test -n 50"
fi
