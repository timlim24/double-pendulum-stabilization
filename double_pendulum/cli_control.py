#!/usr/bin/env python3
"""
cli_control.py (подвійний маятник)
==================================
Панель керування та моніторингу стенду ПОДВІЙНОГО маятника
(esp32_double_pendulum або double_pendulum/virtual_stand.py). Окрема від
одинарного (cli_control.py у корені).

Клавіші:
  [1] / [S]    — ↑↑ обидва вверх
  [2]          — ↑↓ 1-й вверх, 2-й вниз
  [3]          — ↓↑ 1-й вниз, 2-й вверх
  [4] / [0]    — ↓↓ обидва вниз (активне гасіння)
  [X] / Space  — стоп
  [H]          — хомінг           [C] — поточне місце = X 0
  [I]          — SysID (краще через double_pendulum/sys_id.py)
  [F]          — ланка 1 висить з ІНШОГО боку (облік перекруту дроту ±180°)
  [Q]          — вихід

    python double_pendulum/cli_control.py [--port /dev/ttyUSB0] [--baud 115200]
"""

import argparse
import re
import select
import sys
import termios
import threading
import time
import tty

import serial

KEYS = {
    "1": (b"1", "\033[1;35m↑↑ обидва вверх\033[0m"),
    "s": (b"s", "\033[1;35m↑↑ обидва вверх\033[0m"),
    "2": (b"2", "\033[1;35m↑↓ 1-вверх 2-вниз\033[0m"),
    "3": (b"3", "\033[1;35m↓↑ 1-вниз 2-вверх\033[0m"),
    "4": (b"4", "\033[1;34m↓↓ обидва вниз\033[0m"),
    "0": (b"0", "\033[1;34m↓↓ обидва вниз\033[0m"),
    "x": (b"x", "\033[1;31mстоп\033[0m"),
    " ": (b"x", "\033[1;31mстоп\033[0m"),
    "h": (b"h", "\033[1;33mхомінг\033[0m"),
    "c": (b"c", "\033[1;34mцентр = тут\033[0m"),
    "i": (b"i", "\033[1;36mSysID\033[0m"),
    "f": (b"f", "\033[1;35mсторона ±180°\033[0m"),
}

TELEMETRY_RE = re.compile(
    r"\[(?P<state>[^\]]*)\]\s*X:\s*(?P<x>[+-]?[\d.]+)m\s*\|\s*V:\s*(?P<v>[+-]?[\d.]+)m/s\s*\|\s*"
    r"L:(?P<l>\d)\s*R:(?P<r>\d)\s*\|\s*θ1:\s*(?P<th1>[+-]?[\d.]+)°\s*θ2:\s*(?P<th2>[+-]?[\d.]+)°\s*"
    r"\(низ\s*(?P<p1>[+-]?[\d.]+)°\s*(?P<p2>[+-]?[\d.]+)°\)\s*\|\s*"
    r"w1:\s*(?P<w1>[+-]?[\d.]+)\s*w2:\s*(?P<w2>[+-]?[\d.]+)\s*\|\s*перекрут:(?P<tw>\S+)(?P<rest>.*)"
)
STATE_COLORS = {"БАЛАНС": "1;32", "ПІДЙОМ": "1;35", "ЗАНУЛЕННЯ": "1;34", "ОЧІКУЄ": "1;33", "SYSID": "1;36"}
TWIST_COLORS = {"OK": "32", "ЗАХИСТ": "1;33", "МЕЖА!": "1;31"}

running = True
last_cmd = "—"
lock = threading.Lock()


def keyboard_thread(ser):
    global running, last_cmd
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        while running:
            r, _, _ = select.select([sys.stdin], [], [], 0.05)
            if not r:
                continue
            ch = sys.stdin.read(1).lower()
            if ch in ("q", "\x03"):
                running = False
                break
            if ch in KEYS:
                data, label = KEYS[ch]
                ser.write(data)
                ser.flush()
                with lock:
                    last_cmd = label
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)


def main():
    global running
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="/dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=115200)
    args = ap.parse_args()

    try:
        ser = serial.Serial(args.port, args.baud, timeout=0.1)
    except Exception as e:
        sys.exit(f"Помилка відкриття порту {args.port}: {e}")

    w = sys.stdout.write
    w("\033[2J\033[H\033[1;36m" + "=" * 108 + "\033[0m\r\n")
    w("\033[1;32m  ПОДВІЙНИЙ МАЯТНИК\033[0m  "
      "[1/S] ↑↑  [2] ↑↓  [3] ↓↑  [4/0] ↓↓  [X] стоп [H] хомінг [C] центр [I] SysID [F] ±180° [Q] вихід\r\n")
    w("\033[1;36m" + "=" * 108 + "\033[0m\r\n")
    sys.stdout.flush()

    threading.Thread(target=keyboard_thread, args=(ser,), daemon=True).start()
    in_dump = False
    try:
        while running:
            line = ser.readline().decode("utf-8", errors="ignore").strip()
            if not line:
                continue
            if line.startswith("SYSID_BEGIN"):
                in_dump = True
                w(f"\r\033[K\033[36m{line} (дані SysID — для фіту double_pendulum/sys_id.py)\033[0m\r\n")
                continue
            if line.startswith("SYSID_END"):
                in_dump = False
                continue
            if in_dump or line.startswith("D,"):
                continue
            if line.startswith("EVT:"):
                text = line.split(" ", 1)[1] if " " in line else line
                hot = any(k in text for k in ("ПЕРЕКРУТ", "перекру", "Дріт"))
                col = "\033[1;31m" if hot else ""
                w(f"\r\033[K{time.strftime('%H:%M:%S')}  {col}{text}\033[0m\r\n")
                sys.stdout.flush()
                continue
            m = TELEMETRY_RE.search(line)
            if not m:
                w(f"\r\033[K{line}\r\n")
                sys.stdout.flush()
                continue
            st = m.group("state")
            color = next((c for k, c in STATE_COLORS.items() if k in st), "1;37")
            tw = m.group("tw")
            l_badge = "\033[1;31mL:СТОП\033[0m" if m.group("l") == "0" else "\033[32mL\033[0m"
            r_badge = "\033[1;31mR:СТОП\033[0m" if m.group("r") == "0" else "\033[32mR\033[0m"
            with lock:
                cmd = last_cmd
            w(
                f"\r\033[K[\033[{color}m{st:<15}\033[0m] X:{float(m.group('x')) * 100:+6.1f}см "
                f"V:{float(m.group('v')):+5.2f} {l_badge} {r_badge} "
                f"θ1:\033[{TWIST_COLORS.get(tw, '37')}m{float(m.group('th1')):+7.1f}°\033[0m "
                f"θ2:{float(m.group('th2')):+6.1f}° (від низу {float(m.group('p1')):+5.1f}° {float(m.group('p2')):+5.1f}°) "
                f"ω:{float(m.group('w1')):+5.2f}/{float(m.group('w2')):+5.2f} "
                f"перекрут:\033[{TWIST_COLORS.get(tw, '37')}m{tw}\033[0m | {cmd}"
            )
            sys.stdout.flush()
    except KeyboardInterrupt:
        pass
    finally:
        running = False
        ser.close()
        w("\r\n\033[1;32mКонсоль закрито.\033[0m\r\n")


if __name__ == "__main__":
    main()
