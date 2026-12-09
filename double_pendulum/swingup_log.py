#!/usr/bin/env python3
"""
swingup_log.py (подвійний маятник)
==================================
Запис і розбір ОДНОГО підйому зі стенду: план vs факт vs модель.

Прошивка під час підйому пише (250 Гц) X візка, командну швидкість і обидва
енкодери — від старту до 1.5 с після кінця підйому (захоплення чи скасування) —
і вивантажує запис по UART (як тріал SysID №10). Скрипт:
  1. чекає стан "ОЧІКУЄ", надсилає 's', ловить вивантаження;
  2. зберігає sysid_data/dp_swing_*.npz;
  3. малює swingup_dp_log.png:
       * план (траєкторія з dp_swingup_trajectory),
       * факт (енкодери стенду),
       * модель: симуляція ланок з ТИМИ САМИМИ командами швидкості візка, що
         реально були (відкритий контур, як у SysID).
     Факт ≈ модель, але ≠ план → зворотний зв'язок не встиг (запас приводу).
     Факт ≠ модель → модель/привід (пропущені кроки, тертя на великій швидкості).

    python double_pendulum/swingup_log.py --port /dev/ttyUSB0
    python double_pendulum/swingup_log.py --balance --port /dev/ttyUSB0   # баланс з руки
    python double_pendulum/swingup_log.py --file sysid_data/dp_swing_X.npz
"""

import argparse
import os
import sys
import time
from datetime import datetime
from pathlib import Path

os.environ.setdefault("MPLCONFIGDIR", "/tmp/matplotlib")

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))

import controller_lib as cl  # noqa: E402
from hwconfig import HW  # noqa: E402
from params import load_params  # noqa: E402
from sys_id import _import_plt, detect_loop_stalls  # noqa: E402

DATA_DIR = ROOT / "sysid_data"
PLOT_PATH = ROOT / "swingup_dp_log.png"
TRIAL = 10
SEG = 0.3  # с: відрізок перезапуску моделі
RPT1, RPT2 = HW["ENC1_RAD_PER_TICK"], HW["ENC2_RAD_PER_TICK"]
MODE_FILES = {
    "up-up": (b"1", HERE / "swingup_trajectory.npz"),
    "up-down": (b"2", HERE / "swingup_ud.npz"),
    "down-up": (b"3", HERE / "swingup_du.npz"),
}


def record(port, baud, timeout=120.0, balance=False, mode="up-up"):
    import serial

    ser = serial.Serial(port, baud, timeout=0.2)
    time.sleep(0.3)
    ser.reset_input_buffer()
    rows, n_exp, side, events = {}, None, 1, []
    started = in_dump = False
    dt = 0.004
    t0 = last = time.time()
    cmd_bytes = MODE_FILES[mode][0]
    if balance:
        started = True  # 's' не надсилаємо: маятник піднімають рукою
        timeout = 600.0
        print("Підніміть маятник рукою: запис почнеться з захоплення вгорі ...")
    else:
        print(f"Чекаю стан 'ОЧІКУЄ' і запускаю підйом ({mode}) ...")
    while time.time() - t0 < timeout:
        line = ser.readline().decode("utf-8", errors="ignore").strip()
        if not line:
            continue
        # команда запуску — лише коли стенд справді чекає (не під час хомінгу/гасіння)
        if not started and line.startswith("[ОЧІКУЄ") and time.time() - last > 2.0:
            ser.write(cmd_bytes)
            last = time.time()
        if line.startswith("EVT:"):
            code = int(line[4:].split(" ", 1)[0] or 0)
            text = line.split(" ", 1)[-1]
            print("  " + text)
            events.append(text)
            if code == cl.EV_SWINGUP_START:
                started = True
                side = -1 if "−180" in text else 1
            continue
        if line.startswith(f"SYSID_BEGIN,{TRIAL},"):
            _, _, n, dt = line.split(",")
            n_exp, dt = int(n), float(dt)
            in_dump = True
            continue
        if in_dump and line.startswith("D,"):
            try:
                _, i, x, v, t1, t2 = line.split(",")
                rows[int(i)] = (float(x), float(v), int(t1), int(t2))
            except ValueError:
                pass
            continue
        if in_dump and line.startswith("SYSID_END"):
            break
    ser.close()
    if not rows:
        sys.exit("Запис підйому не отримано (підйом не стартував?).")
    n = n_exp or max(rows) + 1
    arr = np.full((n, 4), np.nan)
    for i, r in rows.items():
        if i < n:
            arr[i] = r
    ok = ~np.isnan(arr[:, 0])
    idx = np.arange(n)
    for j in range(4):
        arr[~ok, j] = np.interp(idx[~ok], idx[ok], arr[ok, j])
    print(f"Отримано {ok.sum()}/{n} зразків")
    DATA_DIR.mkdir(exist_ok=True)
    path = DATA_DIR / f"dp_swing_{datetime.now():%Y%m%d_%H%M%S}.npz"
    np.savez_compressed(path, dt=dt, x=arr[:, 0], v=arr[:, 1], ticks1=arr[:, 2], ticks2=arr[:, 3],
                        side=side, mode=mode, events=np.array(events), balance=balance)
    print(f"✓ {path}")
    return path


def _report_stalls(ticks2, dt):
    stalls = detect_loop_stalls(ticks2, dt)
    if stalls:
        ts = ", ".join(f"{t:.3f}с (~{ms:.0f}мс)" for t, _, _, _, ms in stalls[:6])
        more = f" (+{len(stalls) - 6})" if len(stalls) > 6 else ""
        print(f"\033[33m! Виявлено {len(stalls)} зависань циклу: {ts}{more}\033[0m")
    else:
        print("Зависання циклу: 0 ✓")


def analyze_balance(d, no_plot=False):
    """Захоплення з руки: баланс і (можливо) падіння."""
    dt = float(d["dt"])
    _report_stalls(d["ticks2"], dt)
    x, v = d["x"], d["v"]
    t1 = d["ticks1"] * RPT1
    th1 = min((s * np.pi + t1 for s in (1, -1)), key=lambda a: abs(a[0]))  # вгорі θ1 ≈ 0
    t2 = d["ticks2"] - np.round(d["ticks2"][0] / (2 * np.pi / RPT2)) * (2 * np.pi / RPT2)
    th2 = np.angle(np.exp(1j * (th1 + t2 * RPT2)))
    t = np.arange(len(x)) * dt
    fell = np.abs(th1) > HW["FALL_TH1"]
    fell |= np.abs(th2) > HW["FALL_TH2"]
    t_fall = t[np.argmax(fell)] if fell.any() else None
    n = max(0, np.argmax(fell) - int(0.3 / dt)) if fell.any() else len(t)  # без самого падіння
    a = np.gradient(v, dt)
    print(f"\nБаланс: {'впав через %.2f с' % t_fall if t_fall is not None else 'тримав увесь запис (%.1f с)' % t[-1]}")
    if n > 10:
        th1d, th2d = np.degrees(th1[:n]), np.degrees(th2[:n])
        print(f"  (статистика до {t[n - 1]:.1f} с — без останніх 0.3 с перед падінням)")
        print(f"  θ1: середнє {th1d.mean():+.2f}°, розмах {np.ptp(th1d):.2f}°   θ2: середнє {th2d.mean():+.2f}°, "
              f"розмах {np.ptp(th2d):.2f}°")
        print(f"  X: від {x[:n].min() * 100:+.1f} до {x[:n].max() * 100:+.1f} см, max|v| {np.abs(v[:n]).max():.2f} м/с, "
              f"max|a| {np.abs(a[:n]).max():.1f} м/с²")
        sat = np.mean(np.abs(a[:n]) > 0.95 * HW["MAX_CART_ACCEL"]) * 100
        print(f"  частка часу з прискоренням на межі: {sat:.0f}%")
        y = th1d - th1d.mean()
        zc = np.where(np.diff(np.sign(y)) != 0)[0]
        if len(zc) > 3:
            print(f"  коливання θ1: ~{1 / (2 * np.mean(np.diff(zc)) * dt):.1f} Гц")
    if not no_plot:
        plt = _import_plt()
        if plt is not None:
            fig, ax = plt.subplots(4, 1, figsize=(13, 11), sharex=True)
            ax[0].plot(t, x * 100, "b")
            ax[0].set_ylabel("X, см")
            ax[1].plot(t, v, "b", label="v команда")
            ax[1].set_ylabel("V, м/с")
            ax[2].plot(t, a, "g", lw=0.8)
            ax[2].set_ylabel("a, м/с²")
            ax[3].plot(t, np.degrees(th1), "b", label="θ1")
            ax[3].plot(t, np.degrees(th2), "orange", label="θ2")
            ax[3].set_ylim(-45, 45)
            ax[3].set_ylabel("кут від верху, °")
            ax[3].set_xlabel("Час від захоплення, с")
            for axx in ax:
                axx.grid(alpha=0.4, ls="--")
                if t_fall is not None:
                    axx.axvline(t_fall, color="r", ls=":")
            ax[3].legend()
            plt.tight_layout()
            plt.savefig(PLOT_PATH, dpi=110)
            plt.close(fig)
            print(f"✓ Графік: {PLOT_PATH}")


def analyze(path, no_plot=False):
    d = np.load(path, allow_pickle=True)
    if bool(d["balance"]) if "balance" in d.files else False:
        return analyze_balance(d, no_plot=no_plot)
    dt, side = float(d["dt"]), int(d["side"])
    _report_stalls(d["ticks2"], dt)
    x, v = d["x"], d["v"]
    # кути (від верху): θ1 = ±π + тіки без цілих початкових обертів (після [F]); β без цілих обертів
    cpr1 = 2 * np.pi / RPT1
    t1 = d["ticks1"] - np.round(d["ticks1"][0] / cpr1) * cpr1
    th1 = side * np.pi + t1 * RPT1
    cpr2 = 2 * np.pi / RPT2
    t2 = d["ticks2"] - np.round(d["ticks2"][0] / cpr2) * cpr2
    th2 = th1 + t2 * RPT2
    t = np.arange(len(x)) * dt

    mode = str(d["mode"]) if "mode" in d.files else "up-up"
    tr = np.load(MODE_FILES.get(mode, MODE_FILES["up-up"])[1])
    tp, ref = tr["t"], tr["ref"] * side

    p = load_params()
    # Модель на тих самих командах візка, ПЕРЕЗАПУСК із фактичного стану кожні SEG с:
    # система хаотична, тож одна довга симуляція розходиться навіть з точною моделлю.
    from scipy.signal import savgol_filter

    w1 = savgol_filter(th1, 15, 3, deriv=1, delta=dt)
    w2 = savgol_filter(th2, 15, 3, deriv=1, delta=dt)
    v_dead = HW["MIN_STEP_FREQ"] / HW["STEPS_PER_METER"]
    vin = np.where(np.abs(v) < v_dead, 0.0, v)
    n_ol = min(len(v), int(round(4.0 / dt)))
    ol1, ol2 = cl.simulate_open_loop(p.plant_vector(), [th1[0], th2[0], 0.0, 0.0], dt, vin[:n_ol])
    ol_e1 = float(np.degrees(np.sqrt(np.mean((ol1 - th1[:n_ol]) ** 2))))
    ol_eb = float(np.degrees(np.sqrt(np.mean(((ol2 - ol1) - (th2[:n_ol] - th1[:n_ol])) ** 2))))
    print(f"\nНеперервна open-loop модель (0..{n_ol * dt:.1f} с): RMS θ1={ol_e1:.1f}°, β={ol_eb:.1f}°")

    seg = int(SEG / dt)
    m1, m2 = np.full_like(th1, np.nan), np.full_like(th2, np.nan)
    print(f"\nМодель vs стенд, перезапуск кожні {SEG} с (похибка в кінці відрізка):")
    print("   t, с  |θ1|макс  |ω2−ω1|  |a|команди   ланка 1   ланка 2")
    for i0 in range(0, len(v) - 2, seg):
        sl = slice(i0, min(i0 + seg + 1, len(v)))
        a1, a2 = cl.simulate_open_loop(p.plant_vector(), [th1[i0], th2[i0], w1[i0], w2[i0]], dt, vin[sl])
        m1[sl], m2[sl] = a1, a2
        e1 = np.degrees(np.abs(a1 - th1[sl])).max()
        e2 = np.degrees(np.abs(np.angle(np.exp(1j * ((a2 - a1) - (th2[sl] - th1[sl])))))).max()
        acc = np.abs(np.diff(v[sl]) / dt).max() if sl.stop - sl.start > 1 else 0.0
        print(f"  {i0 * dt:5.1f}  {np.degrees(np.abs(th1[sl])).max():6.0f}°  {np.abs(w2[sl] - w1[sl]).max():6.1f}"
              f"  {acc:8.1f}    {e1:6.1f}°   {e2:6.1f}°")

    def wrapd(a):
        return np.degrees(np.angle(np.exp(1j * a)))

    n = min(len(t), int(tp[-1] / dt) + 1)
    ref_i = np.array([np.interp(t[:n], tp, ref[k]) for k in range(7)])
    e1 = np.degrees(th1[:n] - ref_i[1])
    e2 = wrapd(th2[:n] - ref_i[2])
    em1 = np.degrees(th1 - m1)
    em2 = wrapd(th2 - m2)
    print("\nВідхилення факт − план:")
    for lim in (5, 20, 45):
        i1 = np.argmax(np.abs(e1) > lim) if np.any(np.abs(e1) > lim) else None
        i2 = np.argmax(np.abs(e2) > lim) if np.any(np.abs(e2) > lim) else None
        print(f"  > {lim:2d}°: ланка 1 — {t[i1]:.2f} с" if i1 is not None else f"  > {lim:2d}°: ланка 1 — ні",
              f"| ланка 2 — {t[i2]:.2f} с" if i2 is not None else "| ланка 2 — ні")

    vmax_log = float(np.abs(v).max())
    ac_log = np.gradient(v, dt)
    v_sat = float(np.mean(np.abs(v) > max(vmax_log - 0.01, 0.50)) * 100.0)
    a_sat = float(np.mean(np.abs(ac_log) > 0.95 * HW["SWINGUP_MAX_ACCEL"]) * 100.0)
    print(f"max |v|={vmax_log:.2f} м/с (насичення {v_sat:.1f}%), насичення |a|={a_sat:.1f}%, max |x|={np.abs(x).max():.3f} м")
    print(f"max |ω1|={np.abs(w1).max():.1f} рад/с, max |ω_rel|={np.abs(w2 - w1).max():.1f} рад/с")

    if not no_plot:
        plt = _import_plt()
        if plt is not None:
            fig, ax = plt.subplots(4, 1, figsize=(13, 12), sharex=True)
            ax[0].plot(tp, ref[0] * 100, "k--", lw=1, label="план")
            ax[0].plot(t, x * 100, "b", lw=1.3, label="факт")
            ax[0].set_ylabel("X, см")
            ax[1].plot(tp, ref[3], "k--", lw=1, label="план")
            ax[1].plot(t, v, "b", lw=1.3, label="команда")
            ax[1].set_ylabel("V, м/с")
            ax[2].plot(tp, np.degrees(ref[1]), "k--", lw=1, label="план")
            ax[2].plot(t, np.degrees(th1), "b", lw=1.3, label="факт")
            ax[2].plot(t, np.degrees(m1), "r:", lw=1.2, label=f"модель (ті самі команди, перезапуск кожні {SEG} с)")
            ax[2].set_ylabel("θ1, °")
            ax[3].plot(t[:n], e2, "b", lw=1.3, label="ланка 2: факт − план")
            ax[3].plot(t, em2, "r:", lw=1.2, label=f"ланка 2: факт − модель (за {SEG} с)")
            ax[3].plot(t[:n], e1, "g", lw=1, label="ланка 1: факт − план")
            ax[3].set_ylabel("похибка, °")
            ax[3].set_ylim(-90, 90)
            ax[3].set_xlabel("Час, с")
            for a in ax:
                a.grid(alpha=0.4, ls="--")
                a.legend(loc="upper right", fontsize=8)
            plt.tight_layout()
            plt.savefig(PLOT_PATH, dpi=110)
            plt.close(fig)
            print(f"✓ Графік: {PLOT_PATH}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="/dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--file", help="розібрати збережений запис")
    ap.add_argument("--balance", action="store_true",
                    help="записати баланс після захоплення з руки (без підйому)")
    ap.add_argument("--mode", default="up-up", choices=tuple(MODE_FILES),
                    help="режим стабілізації: up-up (↑↑), up-down (↑↓), down-up (↓↑)")
    ap.add_argument("--no-plot", action="store_true", help="не генерувати/не перезаписувати swingup_dp_log.png")
    a = ap.parse_args()
    analyze(a.file if a.file else record(a.port, a.baud, balance=a.balance, mode=a.mode), no_plot=a.no_plot)


if __name__ == "__main__":
    main()
