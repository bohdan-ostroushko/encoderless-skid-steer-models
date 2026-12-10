#!/usr/bin/env bash
# Запуск програми калібрування ВРУЧНУ з видимим журналом (для налагодження).
# Зазвичай не потрібно: програма стартує сама як сервіс rover-test.
cd "$(dirname "$0")" || exit 1
RESTORE=0
if systemctl is-active --quiet rover-test 2>/dev/null; then
  echo "Сервіс rover-test зараз працює (автозапуск). Зупиняю його на час ручного запуску..."
  sudo systemctl stop rover-test || exit 1
  RESTORE=1
fi
echo "Ручний запуск. Журнал — у цьому вікні. Ctrl+C — зупинити (мотори зупиняться)."
python3 rover_web.py "$@"
if [ "$RESTORE" = 1 ]; then
  read -r -p "Повернути автоматичний сервіс rover-test? [Y/n] " a
  case "$a" in n|N) echo "Сервіс не запущено. Запустити: sudo systemctl start rover-test";; *) sudo systemctl start rover-test && echo "Сервіс знову працює.";; esac
fi
