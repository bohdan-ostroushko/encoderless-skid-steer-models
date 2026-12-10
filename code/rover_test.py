#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
WAVE ROVER — тест діагностики та ідентифікації, ТЕРМІНАЛЬНИЙ варіант.
Основний спосіб — веб-сервіс rover_web.py (керування з телефона/ноутбука).

  python3 rover_test.py                 повний тест (~10 хв)
  python3 rover_test.py --mode quick    скорочений (~2 хв)
  python3 rover_test.py --mode connection   лише зв'язок + статика
  python3 rover_test.py --demo --mode quick --yes   емулятор, без ровера
Ctrl+C — аварійна зупинка.
"""
import argparse
import os
import signal
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rover_core as core  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mode", choices=("full", "quick", "connection") + core.TEST_MODES, default="full")
    ap.add_argument("--short", action="store_true", help="скорочена версія нових тестів (для перевірки)")
    ap.add_argument("--quick", action="store_true", help="те саме, що --mode quick")
    ap.add_argument("--skip-motion", action="store_true", help="те саме, що --mode connection")
    ap.add_argument("--mcu-port", default=os.getenv("SERIAL_PORT"))
    ap.add_argument("--lidar-port", default=os.getenv("LIDAR_PORT"))
    ap.add_argument("--yes", action="store_true")
    ap.add_argument("--demo", action="store_true")
    ap.add_argument("--surface", default="плитка")
    ap.add_argument("--learn", help="архів learn_….zip з навченими моделями (для тесту goto)")
    ap.add_argument("--track-mm", type=float, default=128.0, help="колія B: між центрами лівих і правих коліс, мм")
    ap.add_argument("--lidar-offset-mm", type=float, default=10.0, help="лідар попереду центру ровера, мм")
    ap.add_argument("--lidar-forward-deg", type=float, help="вісь ровера в системі лідара, ° (з ідентифікації)")
    ap.add_argument("--omega-max", type=float, default=250.0)
    ap.add_argument("--tilt-max", type=float, default=30.0)
    ap.add_argument("--guard-m", type=float, default=0.30)
    ap.add_argument("--no-guard", action="store_true")
    ap.add_argument("--no-analysis", action="store_true")
    args = ap.parse_args()
    mode = "quick" if args.quick else ("connection" if args.skip_motion else args.mode)
    ui = core.CliUI(auto_yes=args.yes)
    ui.say("=" * 70)
    ui.say(" WAVE ROVER — тест діагностики та ідентифікації v%s (термінал)" % core.VERSION)
    ui.say(" Ctrl+C — аварійна зупинка")
    ui.say("=" * 70)

    emu = None
    if args.demo:
        import rover_emu
        emu = rover_emu.start()
        args.mcu_port, args.lidar_port = emu.mcu_path, emu.lidar_path
    else:
        procs = core.other_rover_processes()
        if procs:
            ui.say("! Запущені інші програми ровера (займають порти):")
            for pid, cmd in procs:
                ui.say("   PID %d: %s" % (pid, cmd[:110]))
            ui.say("Закрийте їх (веб-сервіс: sudo systemctl stop rover-test) і запустіть ще раз.")
            return 2

    mcu_port, lidar_port, info = core.detect_ports(args.mcu_port, args.lidar_port, ui.say)
    ui.say("ESP32: %s   LiDAR: %s" % (mcu_port, lidar_port))
    if not mcu_port:
        ui.say("! ESP32 не знайдено. Перевірте USB-кабель і живлення.")
        return 3
    signal.signal(signal.SIGINT, signal.default_int_handler)

    def on_term(signum, frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, on_term)
    signal.signal(signal.SIGHUP, on_term)
    mcu = core.Mcu(mcu_port)
    lidar = None
    if lidar_port:
        try:
            lidar = core.Lidar(lidar_port)
        except Exception as e:
            ui.say("! LiDAR не відкрився: %s" % e)
    opts = {"mode": mode, "surface": args.surface, "track_mm": args.track_mm, "lidar_offset_mm": args.lidar_offset_mm,
            "omega_max": args.omega_max, "tilt_max": args.tilt_max, "guard_m": args.guard_m,
            "no_guard": args.no_guard, "demo": args.demo, "analysis": not args.no_analysis,
            "out_dir": os.path.join(os.path.dirname(os.path.abspath(__file__)), "results"), "ui": "terminal",
            "short": args.short, "learn_zip": os.path.abspath(args.learn) if args.learn else None}
    if args.lidar_forward_deg is not None:
        opts["lidar_forward_deg"] = args.lidar_forward_deg
    try:
        res = core.run_session(opts, ui, mcu, lidar, emu=emu, lidar_info=info)
    finally:
        mcu.close()
        if lidar:
            lidar.close()
        if emu:
            emu.stop()
    ui.say("\nНадішліть файл: %s" % res["zip"])
    return 0


if __name__ == "__main__":
    sys.exit(main())
