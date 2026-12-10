#!/usr/bin/env bash
# Терміналний варіант тесту (основний спосіб — веб-сторінка, див. README_TEST.md).
#   ./run_test.sh                      повний тест
#   ./run_test.sh --mode quick         скорочений
#   ./run_test.sh --mode connection    без руху
#   ./run_test.sh --demo --mode quick --yes   емулятор
cd "$(dirname "$0")" || exit 1
python3 rover_test.py "$@"
code=$?
echo; read -r -p "Enter — закрити..." _
exit $code
