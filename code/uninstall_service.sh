#!/usr/bin/env bash
# Прибирає сервіс rover-test з автозапуску. Wi-Fi-профілі "obp" і "rover-ap" лишаються.
[ "$(id -u)" -ne 0 ] && exec sudo bash "$0" "$@"
systemctl disable --now rover-test.service 2>/dev/null
rm -f /etc/systemd/system/rover-test.service /etc/sudoers.d/rover-test
systemctl daemon-reload
echo "Сервіс rover-test видалено з автозапуску."
echo "Wi-Fi профілі obp і rover-ap залишено (видалити: sudo nmcli connection delete obp rover-ap)."
