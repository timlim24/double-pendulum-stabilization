#!/usr/bin/env python3
"""
virtual_stand.py (подвійний маятник)
====================================
Віртуальний стенд: прошивка подвійного маятника (C-ядро) + модель стенду,
підключені до псевдотерміналу. Говорить по "UART" тим самим протоколом, що
esp32_double_pendulum/main/main.c, тож double_pendulum/cli_control.py і
double_pendulum/sys_id.py працюють з ним так само, як із залізом.

    python double_pendulum/virtual_stand.py            # друкує шлях /dev/pts/N
    python double_pendulum/cli_control.py --port /dev/pts/N
    python double_pendulum/sys_id.py --port /dev/pts/N --no-save
"""

import argparse
import math
import os
import pty
import select
import time
import tty

try:
    from . import controller_lib as cl
    from .hwconfig import HW
    from .params import load_params
except ImportError:
    import controller_lib as cl
    from hwconfig import HW
    from params import load_params

KEYS = {
    "1": cl.CMD_SWINGUP, "s": cl.CMD_SWINGUP,
    "2": cl.CMD_SWING_UD, "3": cl.CMD_SWING_DU,
    "4": cl.CMD_MODE_DD, "0": cl.CMD_MODE_DD,
    "x": cl.CMD_ABORT, " ": cl.CMD_ABORT, "h": cl.CMD_HOME,
    "c": cl.CMD_SET_CENTER, "i": cl.CMD_SYSID, "f": cl.CMD_FLIP_SIDE,
}


def telemetry_line(tel, pl):
    """Той самий формат, що друкує io_task у прошивці."""
    r2d = 180.0 / math.pi
    tw = "МЕЖА!" if tel["twist_fault"] else ("ЗАХИСТ" if tel["twist_guard"] else "OK")
    st_txt = cl.state_name(tel["state"])
    if tel["state"] in (cl.ST_SWINGUP, cl.ST_BALANCING):
        st_txt = f"{st_txt} {cl.mode_tag(tel['mode'])}"
    return (
        f"[{st_txt}] X:{tel['x']:+6.3f}m | V:{tel['v']:+5.2f}m/s | "
        f"L:{0 if pl['stop_l'] else 1} R:{0 if pl['stop_r'] else 1} | "
        f"θ1:{tel['th1'] * r2d:+7.1f}° θ2:{tel['th2'] * r2d:+6.1f}° "
        f"(низ {tel['phi1'] * r2d:+6.1f}° {tel['phi2'] * r2d:+6.1f}°) | "
        f"w1:{tel['w1']:+5.2f} w2:{tel['w2']:+5.2f} | перекрут:{tw} | "
        f"Тіки:{pl['ticks1']}/{pl['ticks2']} Нуль:{tel['enc1_zero']}/{tel['enc2_zero']} | "
        f"{'home OK' if tel['homed'] else 'НЕ КАЛІБР.'} | цикл:0мкс"
    )


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--speed", type=float, default=1.0, help="прискорення часу (1 = реальний час)")
    ap.add_argument("--g-scale", type=float, default=1.0, help="справжні G1, G2 ×k (розбіжність моделі)")
    ap.add_argument("--boot-side", type=int, default=1, choices=(1, -1),
                    help="з якого боку СПРАВДІ висить ланка 1 при ввімкненні (+1/−1)")
    args = ap.parse_args()

    master, slave = pty.openpty()
    tty.setraw(slave)
    os.set_blocking(master, False)
    print(f"Віртуальний стенд (подвійний): {os.ttyname(slave)}   (Ctrl+C — вихід)", flush=True)

    p = load_params()
    p.G1 *= args.g_scale
    p.G2 *= args.g_scale
    th = math.pi * args.boot_side
    bench = cl.Bench(p, x0=0.07, th1=th, th2=th, off1=777, off2=-123)
    seen = 0
    pending = 0
    dump = None
    dt = cl.CTRL_DT
    decim = int(HW["SYSID_LOG_DECIM"])
    t_wall0 = time.monotonic()
    io_tick = 0

    def out(s):
        data = (s + "\r\n").encode()
        while data:
            try:
                n = os.write(master, data)
                data = data[n:]
            except BlockingIOError:
                select.select([], [master], [], 0.5)

    try:
        while True:
            try:
                for ch in os.read(master, 256).decode(errors="ignore"):
                    pending |= KEYS.get(ch.lower(), 0)
            except BlockingIOError:
                pass

            for _ in range(5):
                bench.step(pending, buffer_free=dump is None)
                pending = 0
            for _, code, text in bench.log_events[seen:]:
                out(f"EVT:{code} {text}")
                if code == cl.EV_SYSID_TRIAL_DONE:
                    trial = bench.ctrl.telemetry()["sysid_trial"]
                    dump = (trial, sorted(bench.sysid.get(trial, [])))
                elif code == cl.EV_SWINGLOG_DONE:
                    trial = int(HW["DP_SWINGLOG_TRIAL"]) if "DP_SWINGLOG_TRIAL" in HW else 10
                    dump = (trial, sorted(bench.sysid.get(trial, [])))
            seen = len(bench.log_events)

            if dump is not None:
                trial, rows = dump
                out(f"SYSID_BEGIN,{trial},{len(rows)},{dt * decim:.4f}")
                for i, x, v, t1, t2 in rows:
                    out(f"D,{i},{x:.5f},{v:.4f},{t1},{t2}")
                out(f"SYSID_END,{trial}")
                bench.sysid.pop(trial, None)
                dump = None

            io_tick += 1
            if io_tick >= 10:
                io_tick = 0
                out(telemetry_line(bench.ctrl.telemetry(), bench.plant.get()))

            target = (bench.t / args.speed) - (time.monotonic() - t_wall0)
            if target > 0:
                time.sleep(target)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
