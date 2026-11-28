#!/usr/bin/env python3
"""
sys_id.py (подвійний маятник)
=============================
Системна ідентифікація ПОДВІЙНОГО маятника на кроковому візку. Окремий від
одинарного (sys_id.py у корені), та сама схема:

 1. Стенд (команда 'i') сам виконує 3 гладкі профілі руху візка:
      1 — резонанс повільної моди + вільне згасання обох мод,
      2 — chirp 0.4–2.4 Гц (обидві власні частоти),
      3 — ступені ±5 см (валідація),
    пише в RAM на 250 Гц (X, команда швидкості, тіки обох енкодерів) і
    вивантажує по UART після кожного тріалу.
 2. Спільний фіт усіх тріалів (scipy least_squares, симуляція на C — та сама
    модель, що в прошивці). Порівнюються θ1 і відносний кут ланки 2 (θ2 − θ1).
 3. Перевірка: фіт на тріалах 1+2, прогноз тріалу 3.
 4. Запис у common_double/dp_params.json, перегенерація dp_params.h,
    траєкторії підйому і самоперевірка прошивки в симуляції.

Невідомі: J1, J2, c12, G2, d1, d2, c1, c2 (G1 фіксує масштаб: динаміка не
змінюється, якщо всі інерційні параметри помножити на одне число).
κ і τ — від візка, за замовчуванням беруться з SysID одинарного (той самий
візок); --fit-drive — підбирати й їх.

    python double_pendulum/sys_id.py                    # записати зі стенду і підібрати
    python double_pendulum/sys_id.py --file sysid_data/dp_X.npz
    python double_pendulum/sys_id.py --simulate         # перевірка фітера на синтетиці
    python double_pendulum/sys_id.py --flash            # після фіту зібрати і прошити ESP32
"""

import argparse
import copy
import glob
import os
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))

import controller_lib as cl  # noqa: E402
from hwconfig import HW  # noqa: E402
from params import load_params, mode_freqs, save_params, write_c_header  # noqa: E402

DATA_DIR = ROOT / "sysid_data"
PLOT_PATH = ROOT / "sysid_dp_result.png"
RPT1, RPT2 = HW["ENC1_RAD_PER_TICK"], HW["ENC2_RAD_PER_TICK"]
SPM = HW["STEPS_PER_METER"]
MIN_STEP = HW["MIN_STEP_FREQ"]

FIT_NAMES = ["J1", "J2", "c12", "G2", "d1", "d2", "c1", "c2"]
DRIVE_NAMES = ["kappa", "tau_act"]
N_LOCAL = 4  # зсув нуля θ1, зсув нуля β, ω1(0), ω2(0)


# =============================================================================
# 1. Запис
# =============================================================================
def record_from_stand(port, baud, timeout=400.0):
    import serial

    print("\033[1;36m=== SysID подвійного маятника: запис зі стенду ===\033[0m")
    print("Обидві ланки мають висіти спокійно, візок відкалібрований.")
    print("Руками нічого не чіпати: 3 тріали ~12+12+9 с + заспокоєння + вивантаження.\n")
    ser = serial.Serial(port, baud, timeout=0.2)
    time.sleep(0.3)
    ser.reset_input_buffer()
    trials, cur, expected = {}, None, 0
    t0 = time.time()
    last_send, started = 0.0, False
    while time.time() - t0 < timeout:
        if not started and time.time() - last_send > 2.0:
            ser.write(b"i")
            last_send = time.time()
        line = ser.readline().decode("utf-8", errors="ignore").strip()
        if not line:
            continue
        if line.startswith("EVT:"):
            code = int(line[4:].split(" ", 1)[0] or 0)
            print("  " + line.split(" ", 1)[-1])
            if code == cl.EV_SYSID_START:
                started = True
            elif code == cl.EV_CMD_REJECTED and not started:
                print("  (стенд ще не готовий — повторю запит)")
            elif code == cl.EV_SYSID_ALL_DONE:
                break
        elif line.startswith("SYSID_BEGIN"):
            _, trial, n, dt = line.split(",")
            cur, expected = int(trial), int(n)
            trials[cur] = {"dt": float(dt), "rows": {}}
            print(f"  ← вивантаження тріалу {cur}: {expected} зразків ...")
        elif line.startswith("D,") and cur is not None:
            try:
                _, i, x, v, t1, t2 = line.split(",")
                trials[cur]["rows"][int(i)] = (float(x), float(v), int(t1), int(t2))
            except ValueError:
                pass
        elif line.startswith("SYSID_END") and cur is not None:
            got = len(trials[cur]["rows"])
            print(f"    отримано {got}/{expected}")
            trials[cur]["n"] = expected
            cur = None
    ser.close()
    out = {}
    for k, tr in sorted(trials.items()):
        arr = _rows_to_arrays(tr)
        miss = 1.0 - arr["valid"].mean()
        if miss > 0.02:
            print(f"\033[31m✗ тріал {k}: втрачено {miss * 100:.1f}% зразків — відкинуто\033[0m")
            continue
        out[k] = arr
    if len(out) < 2:
        sys.exit(f"Придатних тріалів: {len(out)} — повторіть запис.")
    return out


def _rows_to_arrays(tr):
    n = tr.get("n", max(tr["rows"]) + 1)
    cols = [np.full(n, np.nan) for _ in range(4)]
    for i, row in tr["rows"].items():
        if 0 <= i < n:
            for c, val in zip(cols, row):
                c[i] = val
    valid = ~np.isnan(cols[2])
    idx = np.arange(n)
    for c in cols:
        c[~valid] = np.interp(idx[~valid], idx[valid], c[valid])
    x, v, t1, t2 = cols
    return {"dt": tr["dt"], "x": x, "v": v, "ticks1": t1, "ticks2": t2, "valid": valid}


def record_synthetic(truth):
    print("\033[1;36m=== SysID на синтетиці (прошивка + модель стенду) ===\033[0m")
    b = cl.Bench(truth, x0=0.05)
    while b.ctrl.telemetry()["state"] != cl.ST_WAITING:
        b.step()
    b.step(cl.CMD_SYSID)
    while not any(c == cl.EV_SYSID_ALL_DONE for _, c, _ in b.log_events):
        b.step()
    dt = cl.CTRL_DT * HW["SYSID_LOG_DECIM"]
    out = {}
    for k, rows in b.sysid.items():
        rows = sorted(rows)
        out[k] = {"dt": dt, "x": np.array([r[1] for r in rows]), "v": np.array([r[2] for r in rows]),
                  "ticks1": np.array([r[3] for r in rows], float),
                  "ticks2": np.array([r[4] for r in rows], float), "valid": np.ones(len(rows), bool)}
    return out


# =============================================================================
# 2. Модель та фіт
# =============================================================================
def deadband(v):
    return np.where(np.abs(v) * SPM < MIN_STEP, 0.0, v)


def _drop_turns(ticks, cpr, dt):
    """
    Прибрати цілі оберти. Прошивка рахує кути З ОБЕРТАМИ (облік перекруту), тож
    якщо ланка колись зробила оберт (ланка 2 крутиться вільно), тіки тріалу
    починаються з ±cpr·n. Для моделі важливий лише кут відносно висіння.
    """
    n0 = max(5, int(0.25 / dt))
    return ticks - np.round(np.median(ticks[:n0]) / cpr) * cpr


def measured(tr):
    """θ1 (від верху, висить = +π) і β = θ2 − θ1 з тіків (без цілих обертів)."""
    t1 = _drop_turns(tr["ticks1"], 2 * np.pi / RPT1, tr["dt"])
    t2 = _drop_turns(tr["ticks2"], 2 * np.pi / RPT2, tr["dt"])
    return np.pi + t1 * RPT1, t2 * RPT2


def apply_globals(prior, names, g):
    p = copy.deepcopy(prior)
    for n, val in zip(names, g):
        setattr(p, n, float(val))
    return p


def simulate_trial(p, local, tr):
    off1, off2, w1, w2 = local
    s0 = [np.pi + off1, np.pi + off1 + off2, w1, w2]
    th1, th2 = cl.simulate_open_loop(p.plant_vector(), s0, tr["dt"], deadband(tr["v"]))
    return th1 - off1, (th2 - th1) - off2  # зсуви нуля енкодерів


def _local_guess(tr):
    return [0.0, 0.0, 0.0, 0.0]


def fit(trials, keys, prior, names, verbose=True):
    keys = list(keys)
    g0 = np.array([getattr(prior, n) for n in names], float)
    # фіт у логарифмах (усі параметри додатні), з широкими межами
    x0 = list(np.log(np.maximum(g0, 1e-7)))
    lo = list(np.log(np.maximum(g0, 1e-7)) - np.log(30.0))
    hi = list(np.log(np.maximum(g0, 1e-7)) + np.log(30.0))
    for k in keys:
        x0 += _local_guess(trials[k])
        lo += [-0.3, -0.3, -3.0, -3.0]
        hi += [0.3, 0.3, 3.0, 3.0]
    x0 = np.clip(x0, np.array(lo) + 1e-9, np.array(hi) - 1e-9)
    ng = len(names)

    def resid(z):
        p = apply_globals(prior, names, np.exp(z[:ng]))
        r = []
        for i, k in enumerate(keys):
            tr = trials[k]
            local = z[ng + N_LOCAL * i: ng + N_LOCAL * (i + 1)]
            s1, sb = simulate_trial(p, local, tr)
            m1, mb = measured(tr)
            r.append(np.where(tr["valid"], s1 - m1, 0.0))
            r.append(np.where(tr["valid"], sb - mb, 0.0))
        out = np.concatenate(r)
        return np.where(np.isfinite(out), out, 10.0)

    res = least_squares(resid, x0, bounds=(lo, hi), x_scale="jac", max_nfev=300, verbose=0)
    dof = max(1, len(res.fun) - len(res.x))
    s2 = 2 * res.cost / dof
    try:
        cov = np.linalg.inv(res.jac.T @ res.jac) * s2
        rel_std = np.sqrt(np.clip(np.diag(cov), 0, None))[:ng]  # відносна (лог) похибка
    except np.linalg.LinAlgError:
        rel_std = np.full(ng, np.nan)
    g = np.exp(res.x[:ng])
    locals_ = {k: res.x[ng + N_LOCAL * i: ng + N_LOCAL * (i + 1)] for i, k in enumerate(keys)}
    return g, rel_std, locals_


def score(trials, p, locals_, k):
    tr = trials[k]
    m1, mb = measured(tr)
    if k in locals_:
        local = locals_[k]
    else:
        def r(lp):
            s1, sb = simulate_trial(p, lp, tr)
            return np.concatenate([np.where(tr["valid"], s1 - m1, 0), np.where(tr["valid"], sb - mb, 0)])
        local = least_squares(r, [0, 0, 0, 0], bounds=([-0.3, -0.3, -3, -3], [0.3, 0.3, 3, 3])).x
    s1, sb = simulate_trial(p, local, tr)
    v = tr["valid"]
    e1, eb = (s1 - m1)[v], (sb - mb)[v]
    rms1, rmsb = float(np.degrees(np.sqrt(np.mean(e1 ** 2)))), float(np.degrees(np.sqrt(np.mean(eb ** 2))))
    return rms1, rmsb, s1, sb


# =============================================================================
# 3. Звіт
# =============================================================================
def plot(trials, p, scores, val_note, path=PLOT_PATH):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    titles = {1: "Тріал 1: резонанс + згасання", 2: "Тріал 2: chirp 0.4–2.4 Гц", 3: "Тріал 3: ступені ±5 см"}
    fig, axes = plt.subplots(len(trials), 2, figsize=(15, 3.2 * len(trials)), squeeze=False)
    for row, k in zip(axes, sorted(trials)):
        tr = trials[k]
        t = np.arange(len(tr["ticks1"])) * tr["dt"]
        rms1, rmsb, s1, sb = scores[k]
        m1, mb = measured(tr)
        row[0].plot(t, np.degrees(m1 - np.pi), "b-", lw=1.4, label="Стенд")
        row[0].plot(t, np.degrees(s1 - np.pi), "r--", lw=1.1, label=f"Модель (RMS {rms1:.2f}°)")
        row[0].set_ylabel("Ланка 1 від низу, °")
        row[1].plot(t, np.degrees(mb), "b-", lw=1.4, label="Стенд")
        row[1].plot(t, np.degrees(sb), "r--", lw=1.1, label=f"Модель (RMS {rmsb:.2f}°)")
        row[1].set_ylabel("Ланка 2 відносно 1, °")
        for ax in row:
            ax.set_title(titles.get(k, f"Тріал {k}") + (val_note if k == 3 else ""), fontsize=10)
            ax.grid(alpha=0.4, ls="--")
            ax.legend(loc="upper right")
    for ax in axes[-1]:
        ax.set_xlabel("Час, с")
    plt.tight_layout()
    Path(path).parent.mkdir(exist_ok=True)
    plt.savefig(path, dpi=120)
    print(f"✓ Графік: {path}")


def find_idf_export():
    cands = []
    if os.environ.get("IDF_PATH"):
        cands.append(Path(os.environ["IDF_PATH"]) / "export.sh")
    cands += [Path(q) for q in sorted(glob.glob(os.path.expanduser("~/.espressif/v*/esp-idf/export.sh")))[::-1]]
    cands.append(Path.home() / "esp" / "esp-idf" / "export.sh")
    return next((c for c in cands if c.exists()), None)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="/dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--file", help="фіт збереженого запису .npz")
    ap.add_argument("--simulate", action="store_true", help="синтетичні дані (тест фітера)")
    ap.add_argument("--fit-drive", action="store_true", help="підбирати також κ і τ")
    ap.add_argument("--no-save", action="store_true")
    ap.add_argument("--force", action="store_true", help="зберегти навіть при поганій якості")
    ap.add_argument("--no-traj", action="store_true", help="не перераховувати траєкторію підйому (довго)")
    ap.add_argument("--flash", action="store_true", help="зібрати та прошити esp32_double_pendulum")
    args = ap.parse_args()

    prior = load_params()
    names = FIT_NAMES + (DRIVE_NAMES if args.fit_drive else [])

    if args.file:
        trials = np.load(args.file, allow_pickle=True)["trials"].item()
        src = args.file
    elif args.simulate:
        truth = copy.deepcopy(prior)
        truth.J1 *= 1.12
        truth.J2 *= 0.9
        truth.c12 *= 1.08
        truth.G2 *= 0.93
        truth.d1, truth.d2, truth.c1, truth.c2 = 8e-4, 2e-4, 3e-4, 2e-4
        print("Справжні:", {n: round(getattr(truth, n), 6) for n in names})
        trials = record_synthetic(truth)
        src = "synthetic"
        args.no_save = True
    else:
        trials = record_from_stand(args.port, args.baud)
        DATA_DIR.mkdir(exist_ok=True)
        src = DATA_DIR / f"dp_sysid_{datetime.now():%Y%m%d_%H%M%S}.npz"
        np.savez_compressed(src, trials=np.array(trials, dtype=object))
        print(f"✓ Сирі дані: {src}")

    val = None
    if all(k in trials for k in (1, 2, 3)):
        print("\n\033[1;33m>>> Фіт на тріалах 1+2, перевірка на тріалі 3 ...\033[0m")
        g_cv, _, loc_cv = fit(trials, [1, 2], prior, names)
        val = score(trials, apply_globals(prior, names, g_cv), loc_cv, 3)
        print(f"   прогноз тріалу 3: RMS ланка 1 {val[0]:.2f}°, ланка 2 {val[1]:.2f}°")

    print("\033[1;33m>>> Фінальний фіт на всіх тріалах ...\033[0m")
    g, rel_std, locs = fit(trials, sorted(trials), prior, names)
    p = apply_globals(prior, names, g)
    scores = {k: score(trials, p, locs, k) for k in sorted(trials)}

    print("\n" + "=" * 72)
    print(f" {'параметр':<10}{'значення':>14}{'± %':>8}   {'було':>14}")
    for n, v, s in zip(names, g, rel_std):
        print(f" {n:<10}{v:>14.6g}{100 * s:>7.1f}%   {getattr(prior, n):>14.6g}")
    w1, w2 = mode_freqs(p)
    print(f" моди внизу: {w1 / 2 / np.pi:.3f} Гц, {w2 / 2 / np.pi:.3f} Гц")
    for k, (r1, rb, _, _) in scores.items():
        print(f" тріал {k}: RMS ланка 1 {r1:.2f}°, ланка 2 (відносно 1) {rb:.2f}°")
    print("=" * 72)

    val_note = f" — ПРОГНОЗ: {val[0]:.2f}° / {val[1]:.2f}°" if val else ""
    plot(trials, p, scores, val_note, DATA_DIR / "dp_synthetic_check.png" if args.simulate else PLOT_PATH)

    good = all(max(s[0], s[1]) < 3.0 for s in scores.values()) and (val is None or max(val[0], val[1]) < 4.0)
    if not good and not args.force:
        print("\033[31m✗ Якість фіту низька (RMS > 3°) — параметри НЕ збережено. --force щоб зберегти.\033[0m")
        return 1
    if args.no_save:
        print("(--no-save / --simulate: параметри не змінено)")
        return 0

    p.sysid_info = {
        "date": datetime.now().isoformat(timespec="seconds"),
        "source": str(src),
        "rms_deg": {str(k): [round(s[0], 3), round(s[1], 3)] for k, s in scores.items()},
        "validation_rms_deg": [round(val[0], 3), round(val[1], 3)] if val else None,
        "rel_std": {n: float(s) for n, s in zip(names, rel_std)},
    }
    save_params(p)
    write_c_header(p)
    print("✓ common_double/dp_params.json + dp_params.h оновлено")

    if not args.no_traj:
        import mpc_generator

        print(">>> Перерахунок траєкторії підйому (кілька хвилин) ...")
        mpc_generator.generate(p, verbose=True)

    print("\n>>> Перевірка прошивки в симуляції з новими параметрами ...")
    rc = subprocess.run([sys.executable, str(HERE / "selftest.py"), "--quick"]).returncode
    if rc != 0:
        print("\033[31m✗ Самоперевірка не пройшла — не прошивайте.\033[0m")
        return 1
    if args.flash:
        exp = find_idf_export()
        if not exp:
            print("ESP-IDF не знайдено (задайте IDF_PATH).")
            return 1
        cmd = f"source '{exp}' >/dev/null 2>&1 && idf.py -C esp32_double_pendulum -p {args.port} build flash"
        return subprocess.run(cmd, shell=True, executable="/bin/bash", cwd=str(ROOT)).returncode
    print("Прошити: idf.py -C esp32_double_pendulum -p", args.port, "build flash   (або --flash)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
