#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Покрокова перевірка RPLIDAR C1 (без вебсторінки). Сервіс має бути зупинений:
    sudo systemctl stop rover-test ; python3 lidar_check.py ; sudo systemctl start rover-test
"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rover_core as core
paths = sys.argv[1:] or None
procs = core.other_rover_processes()
if procs:
    print("! Порти зайняті: %s\n  Зупиніть: sudo systemctl stop rover-test" % "; ".join(c for _, c in procs))
    sys.exit(2)
found, _ = core.lidar_selftest(paths)
sys.exit(0 if found else 1)
