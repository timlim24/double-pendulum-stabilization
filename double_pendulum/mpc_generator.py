"""
mpc_generator.py (подвійний маятник)
====================================
Офлайн-оптимізація траєкторії підйому ПОДВІЙНОГО маятника (CasADi + IPOPT) +
часозмінний LQR (TVLQR) для відстеження на залізі.

Модель кінематична: стан [x, θ1, θ2, v, ω1, ω2, a], керування — ривок j = da/dt.
Враховано в'язке тертя та зовнішній квадратичний опір повітря (q1, q2).
Старт: обидві ланки висять (θ1 = θ2 = +π). Фініш: обидві вертикально вгору
(θ1 = 0, θ2 = 2πk), візок у центрі.

Перекрут дроту: |θ1| ≤ TH1_MAX у всій траєкторії (межа конструкції 360°,
запас — на похибки відстеження). Старт з −π — дзеркальна траєкторія, її
прошивка отримує сама (усе з мінусом), окремо не генерується.

Генератор формує різноманітних кандидатів (плавні інтерполяційні наближення з
0 / ±1 обертом ланки 2 + накачка енергії на кількох тривалостях і межах
швидкості), відбирає розв'язки за НАДІЙНІСТЮ в повній SIL-симуляції контуру
прошивки (оцінювач RK4 + τ_act + квантування + 1 с LQR-балансу після перехоплення)
на збурених моделях.

Результат:
  * double_pendulum/swingup_trajectory.npz
  * common_double/dp_swingup_trajectory.h

На стенді: a = a_ref(t + τ + dt/2) − K(t)·(s − s_ref(t)), s = [x, θ1, θ2, v, ω1, ω2].
"""

import os

# Вимкнути мультитрединг BLAS до імпорту NumPy/CasADi, щоб паралельні IPOPT-воркери не сперечалися за ядра
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")
os.environ.setdefault("MPLCONFIGDIR", "/tmp/matplotlib")

import argparse
import copy as _copy
import math
import multiprocessing as mp
import sys
import time
from concurrent.futures import ProcessPoolExecutor, as_completed
from dataclasses import asdict
from pathlib import Path

import numpy as np
import scipy.linalg

try:
    import casadi as ca
except ImportError:  # pragma: no cover
    ca = None

try:
    from . import controller_lib as cl
    from .hwconfig import COMMON_DIR, HW
    from .params import (
        COULOMB_EPS,
        DPParams,
        balance_gains,
        balance_gains_mode,
        dp_acc,
        load_params,
        terminal_cost_6state,
        terminal_cost_6state_mode,
    )
except ImportError:
    import controller_lib as cl
    from hwconfig import COMMON_DIR, HW
    from params import (
        COULOMB_EPS,
        DPParams,
        balance_gains,
        balance_gains_mode,
        dp_acc,
        load_params,
        terminal_cost_6state,
        terminal_cost_6state_mode,
    )

HERE = Path(__file__).resolve().parent
NPZ_PATH = HERE / "swingup_trajectory.npz"
HEADER_PATH = COMMON_DIR / "dp_swingup_trajectory.h"

# Обмеження траєкторії — м'якші за апаратні (|a| ≤ 7.5, рейка ±35 см),
# щоб лишався запас для зворотного зв'язку.
X_MAX = 0.25
# Межа швидкості візка залежить від режиму драйвера (DRIVER_MICROSTEP у dp_config.h):
# частота кроків / STEPS_PER_METER. План бере ~80% від неї — решта для зворотного зв'язку.
V_DRIVE = min(HW["MAX_CART_VELOCITY"], HW["MAX_STEP_FREQ_HZ"] / HW["STEPS_PER_METER"])
V_MAX = round(min(0.77, 0.81 * V_DRIVE), 2)  # пів-кроку: 0.77 м/с, 1/8: 0.55 м/с
T_TOTAL = 5.0 if V_MAX > 0.60 else 6.0
A_MAX = 4.8
J_MAX = 150.0
TH1_MAX = 4.9  # 281°: перекрут дроту під час підйому (межа 360°)
W_REL_MAX = 25.0  # рад/с: прибирає шалений спін ланки 2 і втрати на аеродинаміці
W_REL_COST = 0.05
W2_COST = 0.05
OPT_DT = 0.02
STORE_DT = 0.002  # точна сітка 500 Гц (нульова похибка LERP)
COULOMB = True    # сухе тертя c1 ≈ 0.0024 Н·м відчутне на стенді; у tvlqr() лінеаризація без tanh
# Номінальний момент звисаючого кабелю енкодера 2 на ланці 1 поблизу верху (Н·м),
# середнє за 8 запусками 06.12 (24 вікна, RMS 0.05–0.15°). У прошивці дзеркалиться знаком swing_dir.
CABLE_TAU = 0.032

# Дискретизація лінеаризованої моделі для TVLQR (крок 2 мс):
TVLQR_DISCRETIZATION = "expm"

# Ваги TVLQR [x, θ1, θ2, v, ω1, ω2], R
TV_Q = np.diag([350.0, 400.0, 400.0, 35.0, 10.0, 10.0])
TV_R = np.array([[4.0]])

MODE_SPECS = {
    "up-up": {
        "npz": HERE / "swingup_trajectory.npz",
        "header": COMMON_DIR / "dp_swingup_trajectory.h",
        "prefix": "DP_SWING",
        "array": "s_dp_swing",
        "s1": 1.0,
        "s2": 1.0,
        "th1_base": 0.0,
        "th2_base": 0.0,
        "cable_tau": CABLE_TAU,
        "tv_q": TV_Q,
        "tv_r": TV_R,
        "catch_frac": HW["SWINGUP_CATCH_FRACTION"],
    },
    "up-down": {
        "npz": HERE / "swingup_ud.npz",
        "header": COMMON_DIR / "dp_swingup_ud.h",
        "prefix": "DP_SWING_UD",
        "array": "s_dp_swing_ud",
        "s1": 1.0,
        "s2": -1.0,
        "th1_base": 0.0,
        "th2_base": math.pi,
        "cable_tau": CABLE_TAU,
        "tv_q": np.diag([200.0, 400.0, 120.0, 25.0, 10.0, 4.0]),
        "tv_r": np.array([[4.0]]),
        "catch_frac": 0.72,
    },
    "down-up": {
        "npz": HERE / "swingup_du.npz",
        "header": COMMON_DIR / "dp_swingup_du.h",
        "prefix": "DP_SWING_DU",
        "array": "s_dp_swing_du",
        "s1": -1.0,
        "s2": 1.0,
        "th1_base": math.pi,
        "th2_base": 0.0,
        "cable_tau": 0.0,
        "tv_q": np.diag([250.0, 250.0, 450.0, 30.0, 8.0, 12.0]),
        "tv_r": np.array([[4.0]]),
        "catch_frac": 0.68,
    },
}


def _cable_tau(th1, cos=np.cos, c_tau=CABLE_TAU):
    if c_tau == 0.0:
        return 0.0
    h = 0.5 * (1.0 + cos(th1))
    return c_tau * h * h


def _th1_eq_top(p: DPParams, c_tau=CABLE_TAU) -> float:
    if c_tau == 0.0:
        return 0.0
    th1 = -c_tau / p.G1
    for _ in range(12):
        h = 0.5 * (1.0 + math.cos(th1))
        val = p.G1 * math.sin(th1) + c_tau * h * h
        dval = p.G1 * math.cos(th1) - c_tau * h * math.sin(th1)
        th1 -= val / dval
    return th1


def _mode_th1_end(p: DPParams, mode: str) -> float:
    sp = MODE_SPECS[mode]
    return _th1_eq_top(p, sp["cable_tau"]) if sp["s1"] > 0 else sp["th1_base"]


def _f_casadi(p: DPParams, c_tau=CABLE_TAU, coulomb=COULOMB):
    s = ca.SX.sym("s", 7)
    j = ca.SX.sym("j")
    tc = _cable_tau(s[1], ca.cos, c_tau) if c_tau != 0.0 else 0.0
    a1, a2 = dp_acc(
        p, s[1], s[2], s[4], s[5], s[6],
        ca.sin, ca.cos, ca.tanh, coulomb=coulomb, sqrt=ca.sqrt,
        tau1=tc,
    )
    return ca.Function("f", [s, j], [ca.vertcat(s[3], s[4], s[5], s[6], a1, a2, j)])


def interp_guess(T, N, dt, xmax, vmax, amax, k_turn, seed, th1_end=0.0, th2_end=None):
    """Плавна квінтична інтерполяція θ1: π→th1_end, θ2: π→th2_end із розгойдуванням візка."""
    if th2_end is None:
        th2_end = 2.0 * np.pi * k_turn
    rng = np.random.default_rng(seed)
    u = np.linspace(0.0, 1.0, N + 1)
    sm = u ** 3 * (10.0 - 15.0 * u + 6.0 * u ** 2)
    amp = min(xmax * 0.85, rng.uniform(0.14, 0.22))
    freq_m = rng.uniform(2.0, 4.0)
    phase = rng.uniform(-0.4, 0.4)
    w1_bump = rng.uniform(-0.35, 0.35)
    w2_bump = rng.uniform(-0.45, 0.45)

    Xg = np.zeros((7, N + 1))
    Xg[0] = np.clip(amp * np.sin(freq_m * np.pi * u + phase) * np.sin(np.pi * u), -xmax, xmax)
    Xg[1] = np.pi + (th1_end - np.pi) * sm + w1_bump * np.sin(np.pi * u)
    Xg[2] = np.pi + (th2_end - np.pi) * sm + w2_bump * np.sin(2.0 * np.pi * u)
    Xg[3] = np.clip(np.gradient(Xg[0], dt), -vmax, vmax)
    Xg[4] = np.gradient(Xg[1], dt)
    Xg[5] = np.gradient(Xg[2], dt)
    Xg[6] = np.clip(np.gradient(Xg[3], dt), -amax, amax)
    Ug = np.clip(np.diff(Xg[6]) / dt, -J_MAX, J_MAX)[None]
    return Xg, Ug


def pump_guess(p: DPParams, T, N, dt, xmax, vmax, amax, seed):
    """Накачка енергії з центруванням візка — фізично послідовне наближення."""
    rng = np.random.default_rng(seed)
    kp, kx = rng.uniform(15, 65), rng.uniform(5, 18)
    s = np.array([0.0, np.pi + 0.02 * rng.standard_normal(), np.pi, 0.0, 0.0, 0.0, 0.0])
    S, U = [s.copy()], []
    e_top = 0.0
    for k in range(N):
        ph = p.ga1 * np.cos(s[1]) * s[4] + p.ga2 * np.cos(s[2]) * s[5]
        e = (0.5 * (p.J1 * s[4] ** 2 + p.J2 * s[5] ** 2) + p.c12 * np.cos(s[1] - s[2]) * s[4] * s[5]
             + p.G1 * (np.cos(s[1]) - 1.0) + p.G2 * (np.cos(s[2]) - 1.0))
        kick = 0.35 * np.sin(5.0 * k * dt) * (k * dt < 0.65)
        at = np.clip(kp * ph * np.sign(e_top - e) - kx * s[0] - 2.0 * np.sqrt(kx) * s[3] + kick,
                     -amax, amax)
        j = np.clip((at - s[6]) / dt, -J_MAX, J_MAX)
        U.append(j)
        sub = 6
        h = dt / sub
        for _ in range(sub):
            a1, a2 = dp_acc(p, s[1], s[2], s[4], s[5], s[6], coulomb=COULOMB)
            s = s + h * np.array([s[3], s[4], s[5], s[6], a1, a2, j])
        s[3] = np.clip(s[3], -vmax, vmax)
        s[0] = np.clip(s[0], -xmax, xmax)
        S.append(s.copy())
    return np.array(S).T, np.array(U)[None]


def _build(p, N, dt, hard, W, X0, U0, vmax, wrel_max, th2_end=0.0, max_iter=1200,
           mode="up-up", coulomb=COULOMB):
    sp = MODE_SPECS[mode]
    f = _f_casadi(p, c_tau=sp["cable_tau"], coulomb=coulomb)
    o = ca.Opti()
    X = o.variable(7, N + 1)
    U = o.variable(1, N)

    # Векторизований RK4 через map(N) — у рази швидший за Python-цикл при побудові графу
    sk = X[:, :-1]
    jk = U[0, :]
    f_map = f.map(N)
    k1 = f_map(sk, jk)
    k2 = f_map(sk + dt / 2.0 * k1, jk)
    k3 = f_map(sk + dt / 2.0 * k2, jk)
    k4 = f_map(sk + dt * k3, jk)
    o.subject_to(X[:, 1:] == sk + dt / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4))

    th1_end = _mode_th1_end(p, mode)
    o.subject_to(X[:, 0] == ca.DM([0, np.pi, np.pi, 0, 0, 0, 0]))
    if hard:
        o.subject_to(X[:, N] - ca.DM([0, th1_end, th2_end, 0, 0, 0, 0]) == 0)
    o.subject_to(o.bounded(-X_MAX, X[0, :], X_MAX))
    o.subject_to(o.bounded(-vmax, X[3, :], vmax))
    o.subject_to(o.bounded(-A_MAX, X[6, :], A_MAX))
    o.subject_to(o.bounded(-J_MAX, U, J_MAX))
    o.subject_to(o.bounded(-TH1_MAX, X[1, :], TH1_MAX))
    o.subject_to(o.bounded(-wrel_max, X[5, :] - X[4, :], wrel_max))
    cost = dt * (
        ca.sumsqr(X[6, :])
        + 0.001 * ca.sumsqr(U)
        + 15.0 * ca.sumsqr(X[0, :])
        + W_REL_COST * ca.sumsqr(X[5, :] - X[4, :])
        + W2_COST * ca.sumsqr(X[5, :])
    )
    if not hard:
        dth2 = X[2, N] - sp["th2_base"]
        term = ca.vertcat(X[0, N], X[1, N] - th1_end, ca.sin(dth2), 1.0 - ca.cos(dth2),
                          X[3, N], X[4, N], X[5, N], X[6, N])
        cost = cost + W * ca.sumsqr(term)
    o.minimize(cost)
    o.set_initial(X, X0)
    o.set_initial(U, U0)
    o.solver("ipopt", {"ipopt.print_level": 0, "print_time": 0, "ipopt.sb": "yes",
                       "ipopt.max_iter": max_iter})
    return o, X, U, cost


def solve_seed(args):
    """Один кандидат (окремий процес). Повертає dict з розв'язком або причиною невдачі."""
    pdict, T, vmax, wrel_max, kind, k_turn, seed, mode = args
    p = DPParams(**pdict)
    sp = MODE_SPECS[mode]
    th1_end = _mode_th1_end(p, mode)
    th2_end = sp["th2_base"] + 2.0 * np.pi * k_turn
    N = int(round(T / OPT_DT))
    dt = T / N
    t0 = time.time()
    if kind == "interp":
        Xg, Ug = interp_guess(T, N, dt, X_MAX, vmax, A_MAX, k_turn, seed,
                              th1_end=th1_end, th2_end=th2_end)
    else:
        Xg, Ug = pump_guess(p, T, N, dt, X_MAX, vmax, A_MAX, seed)

    label = f"T={T:.1f} v≤{vmax:.2f} {kind}(k={k_turn:+d})#{seed}"
    try:
        if mode != "up-up" and kind == "interp":
            try:
                o1, X1, U1, _ = _build(p, N, dt, True, 0.0, Xg, Ug, vmax, wrel_max,
                                       th2_end, max_iter=700, mode=mode, coulomb=False)
                s1 = o1.solve()
                S1, U1v = np.array(s1.value(X1)), np.atleast_2d(s1.value(U1))
                o2, X2, U2, cost2 = _build(p, N, dt, True, 0.0, S1, U1v, vmax, wrel_max,
                                           th2_end, max_iter=400, mode=mode, coulomb=True)
                s2 = o2.solve()
                return {"ok": True, "label": label, "seed": seed, "cost": float(s2.value(cost2)),
                        "dt": dt, "S": np.array(s2.value(X2)), "U": np.atleast_1d(s2.value(U2)),
                        "sec": time.time() - t0}
            except RuntimeError:
                pass
        elif kind == "interp":
            # Для interp спершу пробуємо прямий жорсткий розв'язок (сходиться за ~2–12 с)
            try:
                o, X, U, cost = _build(p, N, dt, True, 0.0, Xg, Ug, vmax, wrel_max,
                                       th2_end, max_iter=900, mode=mode)
                sol = o.solve()
                S = np.array(sol.value(X))
                return {"ok": True, "label": label, "seed": seed, "cost": float(sol.value(cost)),
                        "dt": dt, "S": S, "U": np.atleast_1d(sol.value(U)), "sec": time.time() - t0}
            except RuntimeError:
                pass

        c_homo = False if mode != "up-up" else COULOMB
        for W in (10.0, 1e3, 1e5):
            o, X, U, _ = _build(p, N, dt, False, W, Xg, Ug, vmax, wrel_max,
                                th2_end, max_iter=700, mode=mode, coulomb=c_homo)
            try:
                sol = o.solve()
                Xg, Ug = sol.value(X), np.atleast_2d(sol.value(U))
            except RuntimeError:
                Xg, Ug = o.debug.value(X), np.atleast_2d(o.debug.value(U))
        th2_snap = sp["th2_base"] + 2.0 * np.pi * round((float(Xg[2, -1]) - sp["th2_base"]) / (2.0 * np.pi))
        o, X, U, cost = _build(p, N, dt, True, 0.0, Xg, Ug, vmax, wrel_max,
                               th2_snap, max_iter=700, mode=mode, coulomb=c_homo)
        sol = o.solve()
        S, Uv = np.array(sol.value(X)), np.atleast_1d(sol.value(U))
        if not c_homo and COULOMB:
            o2, X2, U2, cost2 = _build(p, N, dt, True, 0.0, S, np.atleast_2d(Uv), vmax, wrel_max,
                                       th2_snap, max_iter=400, mode=mode, coulomb=True)
            sol2 = o2.solve()
            S, Uv, cost = np.array(sol2.value(X2)), np.atleast_1d(sol2.value(U2)), cost2
            sol = sol2
        return {"ok": True, "label": label, "seed": seed, "cost": float(sol.value(cost)),
                "dt": dt, "S": S, "U": Uv, "sec": time.time() - t0}
    except RuntimeError as e:
        return {"ok": False, "label": label, "seed": seed,
                "err": str(e).splitlines()[0][:65], "sec": time.time() - t0}


def build_jobs(pdict, T=None, seeds=None, wrel_max=W_REL_MAX, mode="up-up"):
    if T is not None:
        jobs = []
        turns = (0, -1, 1) if mode != "down-up" else (0, 1)
        for idx, s in enumerate(seeds):
            kind = "interp" if (mode != "up-up" or idx % 4 != 3) else "pump"
            kt = turns[idx % len(turns)]
            jobs.append((pdict, float(T), V_MAX, wrel_max, kind, kt, s, mode))
        return jobs

    if mode == "up-down":
        specs = [
            (4.5, V_MAX, "interp", 0, 11), (4.5, V_MAX, "interp", -1, 12),
            (4.5, V_MAX, "interp", 0, 13), (4.5, V_MAX, "interp", -1, 14),
            (5.0, V_MAX, "interp", 0, 21), (5.0, V_MAX, "interp", 0, 22),
            (5.0, V_MAX, "interp", -1, 23), (5.0, V_MAX, "interp", -1, 24),
            (5.0, V_MAX, "interp", 1, 25), (5.0, V_MAX, "interp", 1, 26),
            (5.5, 0.70, "interp", 0, 31), (5.5, 0.70, "interp", 0, 32),
            (5.5, 0.70, "interp", -1, 33), (5.5, 0.70, "interp", -1, 34),
            (5.5, 0.70, "interp", 1, 35), (5.5, 0.70, "interp", 1, 36),
        ]
    elif mode == "down-up":
        specs = [
            (3.5, V_MAX, "interp", 0, 11), (3.5, V_MAX, "interp", 0, 12),
            (3.5, V_MAX, "interp", 1, 13), (3.5, V_MAX, "interp", 1, 14),
            (4.0, V_MAX, "interp", 0, 21), (4.0, V_MAX, "interp", 0, 22),
            (4.0, V_MAX, "interp", 1, 23), (4.0, V_MAX, "interp", 1, 24),
            (4.5, 0.65, "interp", 0, 31), (4.5, 0.65, "interp", 0, 32),
            (4.5, 0.65, "interp", 1, 33), (4.5, 0.65, "interp", 1, 34),
        ]
    elif V_MAX > 0.60:  # пів-кроку (V_DRIVE = 0.95 м/с)
        specs = [
            (4.5, V_MAX, "interp", 0, 11), (4.5, V_MAX, "interp", 0, 12),
            (4.5, V_MAX, "interp", -1, 13), (4.5, V_MAX, "interp", 1, 14),
            (5.0, V_MAX, "interp", 0, 21), (5.0, V_MAX, "interp", 0, 22),
            (5.0, V_MAX, "interp", -1, 23), (5.0, V_MAX, "interp", 1, 24),
            (5.0, V_MAX, "pump", 0, 25), (5.0, V_MAX, "pump", 0, 26),
            (5.5, 0.65, "interp", 0, 31), (5.5, 0.65, "interp", 0, 32),
            (5.5, 0.65, "interp", -1, 33), (5.5, 0.65, "interp", 1, 34),
            (6.0, 0.55, "interp", 0, 41), (6.0, 0.55, "interp", 0, 42),
            (6.0, 0.55, "interp", -1, 43), (6.0, 0.55, "interp", 1, 44),
        ]
    else:  # 1/8 мікрокроку (V_DRIVE = 0.683 м/с)
        specs = [
            (6.0, V_MAX, "interp", 0, 51), (6.0, V_MAX, "interp", 0, 52),
            (6.0, V_MAX, "interp", -1, 53), (6.0, V_MAX, "interp", 1, 54),
            (6.5, V_MAX, "interp", 0, 61), (6.5, V_MAX, "interp", -1, 62),
            (6.5, V_MAX, "interp", 1, 63), (6.5, V_MAX, "pump", 0, 64),
            (7.0, V_MAX, "interp", 0, 71), (7.0, V_MAX, "interp", -1, 72),
            (7.0, V_MAX, "interp", 1, 73), (7.0, V_MAX, "pump", 0, 74),
        ]
    return [(pdict, t, vm, wrel_max, kd, kt, sd, mode) for t, vm, kd, kt, sd in specs]


def optimize(p: DPParams, T=None, seeds=(1, 2, 3, 4, 5, 6), workers=None, verbose=True, wrel_max=W_REL_MAX, mode="up-up"):
    if ca is None:
        raise RuntimeError("casadi не встановлено: pip install casadi")
    pdict = asdict(p)
    jobs = build_jobs(pdict, T=T, seeds=seeds, wrel_max=wrel_max, mode=mode)
    workers = workers or min(len(jobs), os.cpu_count() or 1)
    found = []
    ctx = mp.get_context("fork") if hasattr(mp, "get_context") else None
    kw = {"mp_context": ctx} if ctx is not None else {}
    with ProcessPoolExecutor(max_workers=workers, **kw) as ex:
        futs = [ex.submit(solve_seed, j) for j in jobs]
        for fut in as_completed(futs):
            r = fut.result()
            if verbose:
                if r["ok"]:
                    S = r["S"]
                    wr = np.abs(S[5] - S[4]).max()
                    vm = np.abs(S[3]).max()
                    msg = f"cost={r['cost']:.2f}, max|ω_rel|={wr:.1f}, max|v|={vm:.2f}"
                else:
                    msg = f"не зійшовся ({r['err']})"
                print(f"  {r['label']:<28s}: {msg}  [{r['sec']:.1f} с]", flush=True)
            if r["ok"]:
                found.append(r)
    if not found:
        raise RuntimeError("жоден кандидат не дав розв'язку — збільшіть T або кількість seed")
    return found


# -----------------------------------------------------------------------------
# Відбір кандидатів за НАДІЙНІСТЮ в повній SIL-симуляції прошивки:
# C-модель стенду (dp_plant_sim.c з квантуванням, люфтом, τ_act) + точний
# оцінювач RK4 (α/β/γ, v_act) + lead a_ref + 1.0 с LQR-балансу після перехоплення.
# -----------------------------------------------------------------------------
ROBUST_VARIANTS = [
    ("номінал", {}),
    ("G ×0.96", {"G": 0.96}), ("G ×0.97", {"G": 0.97}), ("G ×0.98", {"G": 0.98}),
    ("G ×1.02", {"G": 1.02}), ("G ×1.03", {"G": 1.03}), ("G ×1.04", {"G": 1.04}),
    ("J1 ×0.97", {"J1": 0.97}), ("J1 ×1.03", {"J1": 1.03}),
    ("J2 ×0.97", {"J2": 0.97}), ("J2 ×1.03", {"J2": 1.03}),
    ("c12 ×0.97", {"c12": 0.97}), ("c12 ×1.03", {"c12": 1.03}),
    ("тертя ×3", {"fric": 3.0}),
    ("опір ×0.5", {"drag": 0.5}), ("опір ×0.7", {"drag": 0.7}),
    ("опір ×1.3", {"drag": 1.3}), ("опір ×1.5", {"drag": 1.5}), ("опір ×2.0", {"drag": 2.0}),
    ("κ ×0.95", {"kappa": 0.95}), ("κ ×1.05", {"kappa": 1.05}),
    ("τ = 8 мс", {"tau_abs": 0.008}),
    ("люфт 0.5 мм", {"backlash_m": 0.0005}), ("люфт 1.0 мм", {"backlash_m": 0.001}),
    ("нуль θ1 −0.8°", {"th1_off_deg": -0.8}), ("нуль θ1 +0.8°", {"th1_off_deg": 0.8}),
    ("нуль β −0.5°", {"beta_off_deg": -0.5}), ("нуль β +0.5°", {"beta_off_deg": 0.5}),
    ("привід ≤6.5", {"a_cap": 6.5}), ("привід ≤6.0", {"a_cap": 6.0}),
]


def _perturb(p: DPParams, v: dict):
    q = _copy.deepcopy(p)
    opts = {"backlash_m": 0.0, "th1_off_rad": 0.0, "beta_off_rad": 0.0, "a_cap": None}
    for k, f in v.items():
        if k == "G":
            q.G1 *= f
            q.G2 *= f
        elif k == "fric":
            q.d1 *= f
            q.d2 *= f
            q.c1 *= f
            q.c2 *= f
        elif k == "drag":
            q.q1 *= f
            q.q2 *= f
        elif k == "tau_abs":
            q.tau_act = f
        elif k == "backlash_m":
            opts["backlash_m"] = f
        elif k == "th1_off_deg":
            opts["th1_off_rad"] = math.radians(f)
        elif k == "beta_off_deg":
            opts["beta_off_rad"] = math.radians(f)
        elif k == "a_cap":
            opts["a_cap"] = f
        else:
            setattr(q, k, getattr(q, k) * f)
    return q, opts


def _wrap_pi(a: float) -> float:
    return math.remainder(a, 2.0 * math.pi)


def _clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


def _model_acc_scalar(p: DPParams, th1: float, th2: float, w1: float, w2: float, a: float):
    d = th1 - th2
    sd = math.sin(d)
    cd = math.cos(d)
    wr = w2 - w1
    f1 = -p.d1 * w1 - p.c1 * math.tanh(w1 / COULOMB_EPS)
    f2 = -p.d2 * wr - p.c2 * math.tanh(wr / COULOMB_EPS)
    r1 = p.G1 * math.sin(th1) + p.ga1 * a * math.cos(th1) - p.c12 * sd * w2 * w2 + f1 - f2 - p.q1 * w1 * abs(w1)
    r2 = p.G2 * math.sin(th2) + p.ga2 * a * math.cos(th2) + p.c12 * sd * w1 * w1 + f2 - p.q2 * w2 * abs(w2)
    m12 = p.c12 * cd
    det = p.J1 * p.J2 - m12 * m12
    return (p.J2 * r1 - m12 * r2) / det, (p.J1 * r2 - m12 * r1) / det


def _rk4_predict(p: DPParams, th1: float, th2: float, w1: float, w2: float, b1: float, b2: float, a: float, dt: float):
    def deriv(s0, s1, s2, s3):
        a1, a2 = _model_acc_scalar(p, s0, s1, s2, s3, a)
        return s2, s3, a1 + b1, a2 + b2

    h = 0.5 * dt
    k1 = deriv(th1, th2, w1, w2)
    k2 = deriv(th1 + h * k1[0], th2 + h * k1[1], w1 + h * k1[2], w2 + h * k1[3])
    k3 = deriv(th1 + h * k2[0], th2 + h * k2[1], w1 + h * k2[2], w2 + h * k2[3])
    k4 = deriv(th1 + dt * k3[0], th2 + dt * k3[1], w1 + dt * k3[2], w2 + dt * k3[3])
    c6 = dt / 6.0
    return (
        th1 + c6 * (k1[0] + 2.0 * k2[0] + 2.0 * k3[0] + k4[0]),
        th2 + c6 * (k1[1] + 2.0 * k2[1] + 2.0 * k3[1] + k4[1]),
        w1 + c6 * (k1[2] + 2.0 * k2[2] + 2.0 * k3[2] + k4[2]),
        w2 + c6 * (k1[3] + 2.0 * k2[3] + 2.0 * k3[3] + k4[3]),
    )


def closed_loop_ok(
    p_true: DPParams,
    fine,
    K_fine,
    dt,
    p_ctrl: DPParams,
    K_bal,
    backlash_m=0.0,
    th1_off_rad=0.0,
    beta_off_rad=0.0,
    a_cap=None,
    cable_tau=None,
    mode="up-up",
):
    """
    Повна перевірка підйому та утримання балансу (1.0 с) у замкненому контурі:
    C-модель стенду (dp_plant_sim.c) + контур 500 Гц, ідентичний dp_controller.c.
    """
    sp = MODE_SPECS[mode]
    if cable_tau is None:
        cable_tau = sp["cable_tau"]
    s1 = sp["s1"]
    rpt1 = HW["ENC1_RAD_PER_TICK"]
    rpt2 = HW["ENC2_RAD_PER_TICK"]
    enc1_dir = HW["ENC1_DIR"]
    enc2_dir = HW["ENC2_DIR"]
    pl = cl.Plant(p_true)
    off1 = -int(round(enc1_dir * th1_off_rad / rpt1))
    off2 = -int(round(enc2_dir * (beta_off_rad - th1_off_rad) / rpt2))
    pl.reset(
        0.0,
        float(fine[1, 0]) + 0.005 + th1_off_rad,
        float(fine[2, 0]) + beta_off_rad,
        0.0,
        0.0,
        off1,
        off2,
    )
    if backlash_m > 0.0:
        pl.set_backlash(backlash_m)
    spm = HW["STEPS_PER_METER"]
    min_freq = HW["MIN_STEP_FREQ"]
    v_step_max = HW["MAX_STEP_FREQ_HZ"] / spm
    v_max_hw = HW["MAX_CART_VELOCITY"]
    est_a, est_b, est_g = HW["EST_ALPHA"], HW["EST_BETA"], HW["EST_GAMMA"]
    est_g_sw = HW["EST_GAMMA_SWINGUP"]
    est_g_sw_up = HW["EST_GAMMA_SWINGUP_UP"]
    up_frac = HW["EST_UP_FRACTION"]
    up_th1 = HW["EST_UP_TH1_MAX"]
    up_blend = HW["EST_UP_BLEND_RAD"]
    eq_max = HW["TH1_EQ_MAX_RAD"]
    eq_sw_gain = HW["TH1_EQ_SW_GAIN"]
    eq_sw_slew = HW["TH1_EQ_SW_SLEW"]
    eq_bal_gain = HW["TH1_EQ_BAL_GAIN"]
    eq_bal_slew = HW["TH1_EQ_BAL_SLEW"]
    est_bmax = HW["EST_BIAS_MAX"]
    sw_amax = HW["SWINGUP_MAX_ACCEL"]
    bal_amax = HW["MAX_CART_ACCEL"]
    bal_vmax = HW["BALANCE_MAX_VELOCITY"]
    x_abort = HW["X_SWINGUP_ABORT_M"]
    x_soft = HW["X_SOFT_LIMIT_M"]
    x_sw_catch = HW["X_SWINGUP_CATCH_M"]
    v_sw_catch = HW["SWINGUP_CATCH_V"]
    catch_frac = sp["catch_frac"]
    if mode == "up-up":
        c_th1, c_th2, c_rel = HW["CATCH_TH1"], HW["CATCH_TH2"], HW["CATCH_REL"]
        c_w1, c_w2 = HW["CATCH_W1"], HW["CATCH_W2"]
        fall_th1, fall_th2 = HW["FALL_TH1"], HW["FALL_TH2"]
    elif mode == "up-down":
        c_th1, c_th2, c_rel = HW["CATCH_UD_TH1"], HW["CATCH_UD_TH2"], None
        c_w1, c_w2 = HW["CATCH_UD_W1"], HW["CATCH_UD_W2"]
        fall_th1, fall_th2 = HW["FALL_UD_TH1"], HW["FALL_UD_TH2"]
    else:
        c_th1, c_th2, c_rel = HW["CATCH_DU_TH1"], HW["CATCH_DU_TH2"], HW["CATCH_DU_REL"]
        c_w1, c_w2 = HW["CATCH_DU_W1"], HW["CATCH_DU_W2"]
        fall_th1, fall_th2 = HW["FALL_DU_TH1"], HW["FALL_DU_TH2"]
    hang_ok_rad = HW["HANG_OK_RAD"]
    max_e1, max_e2 = HW["SWINGUP_MAX_TH1_ERR"], HW["SWINGUP_MAX_TH2_ERR"]
    tw_abort = HW["SWINGUP_TWIST_ABORT_RAD"]
    i_clamp = HW["BALANCE_I_CLAMP"]

    n = fine.shape[1]
    T_sw = (n - 1) * dt
    t_lead = p_ctrl.tau_act + 0.5 * dt
    alpha_act = (1.0 - math.exp(-dt / p_ctrl.tau_act)) if p_ctrl.tau_act > 1e-4 else 1.0

    eth1 = float(fine[1, 0])
    eth2 = float(fine[2, 0])
    ew1 = ew2 = eb1 = eb2 = th1_eq = 0.0
    v_cmd = v_act_est = v_plant = 0.0
    swing_t = 0.0
    balancing = False
    bal_steps = 0
    bal_need = int(round(1.0 / dt))
    x_int = 0.0
    max_steps = n + bal_need + 10

    for _ in range(max_steps):
        st = pl.get()
        x_meas = st["x_meas"]
        v_eff = 0.0 if abs(v_cmd) * spm < min_freq else v_cmd
        v_act_new = v_act_est + alpha_act * (v_eff - v_act_est)
        a_act = (v_act_new - v_act_est) / dt
        v_act_est = v_act_new

        m1 = math.pi + enc1_dir * st["ticks1"] * rpt1
        m2 = m1 + enc2_dir * st["ticks2"] * rpt2
        p1, p2, pw1, pw2 = _rk4_predict(p_ctrl, eth1, eth2, ew1, ew2, eb1, eb2, a_act, dt)
        r1 = m1 - p1
        r2 = m2 - p2
        eth1 = p1 + est_a * r1
        ew1 = pw1 + (est_b / dt) * r1
        eth2 = p2 + est_a * r2
        ew2 = pw2 + (est_b / dt) * r2
        sw_up = (not balancing) and (s1 > 0.0) and (swing_t > up_frac * T_sw) and (abs(eth1) < up_th1)
        gam = est_g if balancing else (est_g_sw_up if sw_up else est_g_sw)
        eb1 = _clamp(eb1 + (gam / (dt * dt)) * r1, -est_bmax, est_bmax)
        eb2 = _clamp(eb2 + (gam / (dt * dt)) * r2, -est_bmax, est_bmax)
        d1 = eth1 if s1 > 0.0 else _wrap_pi(eth1 + math.pi)
        d2 = _wrap_pi(eth2) if sp["s2"] > 0.0 else _wrap_pi(eth2 + math.pi)

        if sw_up:
            tau1_hat = p_ctrl.J1 * eb1 + p_ctrl.c12 * math.cos(eth1 - eth2) * eb2
            w_bl = _clamp((up_th1 - abs(eth1)) / up_blend, 0.0, 1.0)
            tgt = _clamp(-eq_sw_gain * tau1_hat / p_ctrl.G1, -eq_max, eq_max) * w_bl
            th1_eq += _clamp(tgt - th1_eq, -eq_sw_slew * dt, eq_sw_slew * dt)
        elif balancing:
            tau1_hat = p_ctrl.J1 * eb1 + p_ctrl.c12 * math.cos(eth1 - eth2) * eb2
            tgt = _clamp(-s1 * eq_bal_gain * tau1_hat / p_ctrl.G1, -eq_max, eq_max)
            th1_eq += _clamp(tgt - th1_eq, -eq_bal_slew * dt, eq_bal_slew * dt)
        else:
            th1_eq = 0.0

        if not balancing and swing_t > catch_frac * T_sw:
            eq_c = th1_eq if s1 > 0.0 else 0.0
            hang_ok = True if s1 > 0.0 else (abs(abs(eth1) - math.pi) < hang_ok_rad)
            rel_ok = True if c_rel is None else (abs(_wrap_pi(d2 - (d1 - eq_c))) < c_rel)
            if (hang_ok and abs(d1 - eq_c) < c_th1 and abs(d2) < c_th2 and rel_ok
                    and abs(ew1) < c_w1 and abs(ew2) < c_w2
                    and abs(x_meas) < x_sw_catch
                    and (swing_t > 0.95 * T_sw or abs(v_cmd) < v_sw_catch)):
                balancing = True
                x_int = 0.0

        if not balancing:
            s_idx = swing_t / dt
            i = min(int(s_idx), n - 2)
            f = 1.0 if int(s_idx) >= n - 1 else (s_idx - i)
            rp = fine[:, i] + f * (fine[:, i + 1] - fine[:, i])
            kp = K_fine[i] + f * (K_fine[i + 1] - K_fine[i])

            sf = _clamp((swing_t + t_lead) / dt, 0.0, float(n - 1))
            jf = min(int(sf), n - 2)
            ff = 1.0 if int(sf) >= n - 1 else (sf - jf)
            a_ff = float(fine[6, jf] + ff * (fine[6, jf + 1] - fine[6, jf]))

            th1_r = float(rp[1])
            eq_ref = 0.0
            if sw_up and cable_tau != 0.0:
                w_bl = _clamp((up_th1 - abs(eth1)) / up_blend, 0.0, 1.0)
                eq_ref = (-_cable_tau(th1_r, math.cos, cable_tau) / p_ctrl.G1) * w_bl
            e0 = x_meas - float(rp[0])
            e1 = (eth1 - (th1_eq - eq_ref)) - th1_r
            e2 = _wrap_pi(eth2 - float(rp[2]))
            e3 = v_cmd - float(rp[3])
            e4 = ew1 - float(rp[4])
            e5 = ew2 - float(rp[5])
            a_cmd = a_ff - (
                float(kp[0]) * e0 + float(kp[1]) * e1 + float(kp[2]) * e2
                + float(kp[3]) * e3 + float(kp[4]) * e4 + float(kp[5]) * e5
            )
            a_cmd = _clamp(a_cmd, -sw_amax, sw_amax)
            a_lim = sw_amax
            v_target = _clamp(v_cmd + a_cmd * dt, -v_max_hw, v_max_hw)
            lo, hi = -x_abort, x_abort
            swing_t += dt

            if (abs(x_meas) > x_abort - 0.005 or abs(e1) > max_e1
                    or abs(e2) > max_e2 or abs(eth1) > tw_abort or swing_t >= T_sw):
                return False
        else:
            x_int = _clamp(x_int + x_meas * dt, -i_clamp, i_clamp)
            a_cmd = -(
                float(K_bal[0]) * x_meas + float(K_bal[1]) * (d1 - th1_eq) + float(K_bal[2]) * d2
                + float(K_bal[3]) * v_cmd + float(K_bal[4]) * ew1 + float(K_bal[5]) * ew2
                + float(K_bal[6]) * x_int
            )
            a_cmd = _clamp(a_cmd, -bal_amax, bal_amax)
            a_lim = bal_amax
            v_target = _clamp(v_cmd + a_cmd * dt, -bal_vmax, bal_vmax)
            lo, hi = -x_soft, x_soft
            hang_bad = (s1 < 0.0) and (abs(abs(eth1) - math.pi) > hang_ok_rad)
            if hang_bad or abs(d1) > fall_th1 or abs(d2) > fall_th2 or abs(x_meas) > x_soft - 0.005:
                return False
            bal_steps += 1
            if bal_steps >= bal_need:
                return True

        d_hi = hi - x_meas
        d_lo = x_meas - lo
        v_hi = math.sqrt(2.0 * 0.8 * a_lim * d_hi) if d_hi > 0.0 else 0.0
        v_lo = math.sqrt(2.0 * 0.8 * a_lim * d_lo) if d_lo > 0.0 else 0.0
        v_target = _clamp(v_target, -v_lo, v_hi)
        v_target = _clamp(v_target, -min(v_max_hw, v_step_max), min(v_max_hw, v_step_max))
        v_cmd = v_cmd + _clamp(v_target - v_cmd, -a_lim * dt, a_lim * dt)
        if a_cap is not None:
            v_plant = v_plant + _clamp(v_cmd - v_plant, -a_cap * dt, a_cap * dt)
            pl.step(v_plant, 0, dt)
        else:
            pl.step(v_cmd, 0, dt)
    return False


def robustness(p: DPParams, fine, dt, K_fine=None, return_failed=False, cable_tau=None, mode="up-up"):
    if cable_tau is None:
        cable_tau = MODE_SPECS[mode]["cable_tau"]
    if K_fine is None:
        K_fine = tvlqr(p, fine, dt, mode=mode)
    K_bal = balance_gains_mode(p, mode=mode, dt=dt)
    passed, failed = 0, []
    for name, spec in ROBUST_VARIANTS:
        q, opts = _perturb(p, spec)
        if closed_loop_ok(q, fine, K_fine, dt, p, K_bal, cable_tau=cable_tau, mode=mode, **opts):
            passed += 1
        else:
            failed.append(name)
    return (passed, failed) if return_failed else passed


def pick_robust(p: DPParams, found, ctrl_dt, verbose=True, wrel_max=W_REL_MAX, replace=False, mode="up-up"):
    best = None
    npz_path = MODE_SPECS[mode]["npz"]
    if npz_path.exists() and not replace:
        try:
            d0 = np.load(npz_path)
            fine0 = d0["fine"]
            ct0 = float(d0["cable_tau"]) if "cable_tau" in d0 else 0.0
            wr0 = float(np.abs(fine0[5] - fine0[4]).max())
            vm0 = float(np.abs(fine0[3]).max())
            am0 = float(np.abs(fine0[6]).max())
            if wr0 > wrel_max + 0.5 or vm0 > V_MAX + 0.02 or am0 > A_MAX + 0.05:
                if verbose:
                    print(f"  поточну траєкторію ігноровано (max|ω_rel|={wr0:.1f}>{wrel_max:.0f}, "
                          f"max|v|={vm0:.2f}>{V_MAX:.2f} або max|a|={am0:.2f}>{A_MAX:.2f})", flush=True)
            else:
                score0, _ = robustness(p, fine0, ctrl_dt, return_failed=True, cable_tau=ct0, mode=mode)
                if verbose:
                    print(f"  поточна траєкторія: надійність {score0}/{len(ROBUST_VARIANTS)}", flush=True)
                best = ((score0, -round(wr0, 1), -round(am0, 1), -round(vm0, 2), 0.0), fine0, None)
        except Exception:  # noqa: BLE001
            best = None

    for r in found:
        fine = resample_fine(p, r["dt"], r["S"], r["U"], ctrl_dt, mode=mode)
        score, failed = robustness(p, fine, ctrl_dt, return_failed=True, mode=mode)
        wr_max = float(np.abs(fine[5] - fine[4]).max())
        a_max = float(np.abs(fine[6]).max())
        v_max = float(np.abs(fine[3]).max())
        key = (score, -round(wr_max, 1), -round(a_max, 1), -round(v_max, 2), -r["cost"])
        if verbose:
            f_txt = f" [впали: {', '.join(failed)}]" if failed else ""
            print(f"  {r['label']:<28s}: надійність {score:2d}/{len(ROBUST_VARIANTS)}, "
                  f"max|ω_rel|={wr_max:4.1f}, max|a|={a_max:.2f}, max|v|={v_max:.2f}{f_txt}", flush=True)
        if best is None or key > best[0]:
            best = (key, fine, r)

    if verbose:
        chosen = "поточну траєкторію (нові не кращі)" if best[2] is None else best[2]["label"]
        print(f"  обрано: {chosen}", flush=True)
    return best[1]


def resample_fine(p: DPParams, opt_dt, S, U, fine_dt, mode="up-up"):
    """Ресемпл з кроком контуру (ривок ZOH, RK4, multiple shooting з вузлів)."""
    sub = int(round(opt_dt / fine_dt))
    h = opt_dt / sub
    c_tau = MODE_SPECS[mode]["cable_tau"]

    def f(s, j):
        tc = _cable_tau(s[1], math.cos, c_tau) if c_tau != 0.0 else 0.0
        a1, a2 = dp_acc(p, s[1], s[2], s[4], s[5], s[6], coulomb=COULOMB, tau1=tc)
        return np.array([s[3], s[4], s[5], s[6], a1, a2, j])

    out = np.zeros((7, len(U) * sub + 1))
    for k, j in enumerate(U):
        s = S[:, k].copy()
        for i in range(sub):
            out[:, k * sub + i] = s
            k1 = f(s, j)
            k2 = f(s + h / 2 * k1, j)
            k3 = f(s + h / 2 * k2, j)
            k4 = f(s + h * k3, j)
            s = s + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    out[:, -1] = S[:, -1]
    return out


def tvlqr(p: DPParams, ref, dt, mode="up-up"):
    """Дискретний TVLQR уздовж траєкторії (точна лінеаризація CasADi). K[k] — 6 коеф."""
    sp = MODE_SPECS[mode]
    s = ca.SX.sym("s", 6)
    a = ca.SX.sym("a")
    # Без tanh у лінеаризації: поблизу ω1=0 похідна c1/ε ≈ 0.05 Н·м·с фальшиво "обіцяє" велике в'язке демпфування
    a1, a2 = dp_acc(p, s[1], s[2], s[4], s[5], a, ca.sin, ca.cos, ca.tanh, coulomb=False, sqrt=ca.sqrt)
    fc = ca.vertcat(s[3], s[4], s[5], a, a1, a2)
    jac = ca.Function("lin_ab", [s, a], [ca.jacobian(fc, s), ca.jacobian(fc, a)])
    _, P = terminal_cost_6state_mode(p, dt, mode=mode)
    tv_q, tv_r = sp["tv_q"], sp["tv_r"]
    n = ref.shape[1]
    K_all = np.zeros((n, 6))
    I6 = np.eye(6)
    for k in range(n - 1, -1, -1):
        Ac, Bc = (np.array(m) for m in jac(ref[:6, k], ref[6, k]))
        if TVLQR_DISCRETIZATION == "expm":
            M = np.zeros((7, 7))
            M[:6, :6], M[:6, 6:] = Ac * dt, Bc * dt
            E = scipy.linalg.expm(M)
            Ad, Bd = E[:6, :6], E[:6, 6:]
        else:
            Ad = I6 + Ac * dt + Ac @ Ac * dt * dt / 2
            Bd = Bc * dt + Ac @ Bc * dt * dt / 2
        K = np.linalg.solve(tv_r + Bd.T @ P @ Bd, Bd.T @ P @ Ad)
        P = tv_q + Ad.T @ P @ (Ad - Bd @ K)
        P = 0.5 * (P + P.T)
        K_all[k] = K.ravel()
    return K_all


def export_header(t, ref, K, path=None, mode="up-up"):
    sp = MODE_SPECS[mode]
    path = path or sp["header"]
    pfx = sp["prefix"]
    arr = sp["array"]
    c_tau = sp["cable_tau"]
    n = len(t)
    v_max_ref = float(np.abs(ref[3]).max())
    with open(path, "w", encoding="utf-8") as fh:
        fh.write("// АВТОГЕНЕРОВАНО double_pendulum/mpc_generator.py — НЕ РЕДАГУВАТИ\n")
        fh.write(f"// Підйом подвійного маятника ({mode}) + TVLQR: a = a_ref - K·(s - s_ref),\n")
        fh.write("// s = [x, θ1, θ2, v, ω1, ω2]. Старт θ1 = θ2 = +180°; з −180° — дзеркально.\n")
        fh.write("#pragma once\n\n")
        fh.write(f"#define {pfx}_N {n}\n")
        fh.write(f"#define {pfx}_DT {STORE_DT:.4f}f\n")
        fh.write(f"#define {pfx}_T {t[-1]:.4f}f\n")
        fh.write(f"#define {pfx}_X_MAX {X_MAX:.3f}f\n")
        fh.write(f"#define {pfx}_V_MAX {v_max_ref:.3f}f\n")
        fh.write(f"#define {pfx}_A_MAX {A_MAX:.3f}f\n")
        fh.write(f"#define {pfx}_TH1_MAX {TH1_MAX:.3f}f\n")
        fh.write(f"#define {pfx}_CABLE_TAU {c_tau:.5f}f\n\n")
        fh.write("#ifndef DP_SWING_POINT_T_DEFINED\n#define DP_SWING_POINT_T_DEFINED\n")
        fh.write("typedef struct {\n  float x, th1, th2, v, w1, w2, a;\n  float k[6];\n} dp_swing_point_t;\n")
        fh.write("#endif\n\n")
        fh.write(f"static const dp_swing_point_t {arr}[{pfx}_N] = {{\n")
        for i in range(n):
            x, th1, th2, v, w1, w2, a = ref[:, i]
            k = K[i]
            fh.write(
                f"  {{{x:.6f}f, {th1:.6f}f, {th2:.6f}f, {v:.6f}f, {w1:.5f}f, {w2:.5f}f, {a:.5f}f, "
                "{" + ", ".join(f"{kk:.4f}f" for kk in k) + "}},\n"
            )
        fh.write("};\n")


def _print_summary(t, ref, K, score=None, failed=None, mode="up-up"):
    sp = MODE_SPECS[mode]
    end = ref[:, -1]
    vmax_ref = float(np.abs(ref[3]).max())
    khz = vmax_ref * HW["STEPS_PER_METER"] / 1000.0
    turns = (end[2] - sp["th2_base"]) / (2.0 * np.pi)
    flash_kb = len(t) * 13 * 4 / 1024.0
    if score is not None:
        f_txt = f" (впали: {', '.join(failed)})" if failed else " (усі пройдено!)"
        print(f"[{mode}] Надійність (SIL, {len(ROBUST_VARIANTS)} збурених моделей): {score}/{len(ROBUST_VARIANTS)}{f_txt}")
    print(f"T={t[-1]:.2f} с ({len(t)} вузлів @ {1.0/STORE_DT:.0f} Гц, ~{flash_kb:.1f} КБ флешу)")
    print(f"max|x|={np.abs(ref[0]).max():.3f} м  max|v|={vmax_ref:.3f} м/с "
          f"(запас {V_DRIVE - vmax_ref:.2f} м/с, пік {khz:.1f} кГц)  max|a|={np.abs(ref[6]).max():.2f} м/с²")
    print(f"max|ω1|={np.abs(ref[4]).max():.1f} рад/с  max|ω2|={np.abs(ref[5]).max():.1f} рад/с  "
          f"max|ω_rel|={np.abs(ref[5] - ref[4]).max():.1f} рад/с  "
          f"θ1 ∈ [{np.degrees(ref[1].min()):.0f}°, {np.degrees(ref[1].max()):.0f}°]  оберти2={turns:+.2f}")
    print(f"кінець: θ1={np.degrees(end[1]):+.2f}°, "
          f"θ2={np.degrees(np.angle(np.exp(1j * end[2]))):+.2f}°, x={end[0]:+.4f}")
    print(f"max|K| = {np.abs(K).max(axis=0).round(1)}")


def warm_start(p: DPParams, verbose=True, wrel_max=W_REL_MAX, mode="up-up"):
    """Швидке (~0.5–2 с) уточнення збереженої траєкторії під оновлені параметри моделі."""
    if ca is None:
        raise RuntimeError("casadi не встановлено: pip install casadi")
    sp = MODE_SPECS[mode]
    fine0 = np.load(sp["npz"])["fine"]
    ctrl_dt = HW["CTRL_DT"]
    stride = max(1, int(round(OPT_DT / ctrl_dt)))
    if (fine0.shape[1] - 1) % stride != 0:
        raise RuntimeError(f"довжина fine={fine0.shape[1]} не кратна кроку OPT_DT={OPT_DT}")
    X0 = fine0[:, ::stride]
    N = X0.shape[1] - 1
    dt = ((fine0.shape[1] - 1) * ctrl_dt) / N
    U0 = np.clip(np.diff(X0[6]) / dt, -J_MAX, J_MAX)[None]
    th2_end = sp["th2_base"] + 2.0 * np.pi * round((float(X0[2, -1]) - sp["th2_base"]) / (2.0 * np.pi))
    t0 = time.time()
    o, X, U, cost = _build(p, N, dt, True, 0.0, X0, U0, V_MAX, wrel_max, th2_end, max_iter=400, mode=mode)
    sol = o.solve()
    S = np.array(sol.value(X))
    Uv = np.atleast_1d(sol.value(U))
    if verbose:
        print(f"  warm-start ({mode}) T={N * dt:.2f} с: cost={float(sol.value(cost)):.2f}, "
              f"max|ω_rel|={np.abs(S[5] - S[4]).max():.1f}, max|a|={np.abs(S[6]).max():.2f}, "
              f"max|v|={np.abs(S[3]).max():.2f}  [{time.time() - t0:.2f} с]", flush=True)
    return resample_fine(p, dt, S, Uv, ctrl_dt, mode=mode)


def generate(p: DPParams = None, verbose=True, tvlqr_only=False, T=None, seeds=None,
             workers=None, wrel_max=W_REL_MAX, replace=False, warm=False, mode="up-up"):
    p = p or load_params()
    ctrl_dt = HW["CTRL_DT"]
    sp = MODE_SPECS[mode]
    if tvlqr_only:
        fine = np.load(sp["npz"])["fine"]
        return _finish(p, fine, ctrl_dt, verbose, mode=mode)
    if warm:
        fine = warm_start(p, verbose=verbose, wrel_max=wrel_max, mode=mode)
        return _finish(p, fine, ctrl_dt, verbose, mode=mode)
    seeds = seeds or tuple(range(1, 13))
    if verbose:
        print("=" * 74)
        print(f"Оптимізація підйому ПОДВІЙНОГО маятника ({mode}) (CasADi/IPOPT + аеродинаміка)")
        print(f"Режим приводу: V_DRIVE={V_DRIVE:.2f} м/с, |x|≤{X_MAX} м, |v|≤{V_MAX} м/с, "
              f"|a|≤{A_MAX} м/с², |ω_rel|≤{wrel_max:.0f} рад/с, |θ1|≤{np.degrees(TH1_MAX):.0f}°")
        print("=" * 74)
    found = optimize(p, T, seeds, workers, verbose, wrel_max=wrel_max, mode=mode)
    if verbose:
        print(f"Відбір за надійністю (повна SIL-симуляція на {len(ROBUST_VARIANTS)} збурених моделях) ...")
    fine = pick_robust(p, found, ctrl_dt, verbose, wrel_max=wrel_max, replace=replace, mode=mode)
    return _finish(p, fine, ctrl_dt, verbose, mode=mode)


def _finish(p, fine, ctrl_dt, verbose, mode="up-up"):
    sp = MODE_SPECS[mode]
    K_fine = tvlqr(p, fine, ctrl_dt, mode=mode)
    step = max(1, int(round(STORE_DT / ctrl_dt)))
    idx = np.arange(0, fine.shape[1], step)
    t = idx * ctrl_dt
    ref = fine[:, idx]
    K = K_fine[idx]
    np.savez_compressed(sp["npz"], t=t, ref=ref, K=K, fine=fine, cable_tau=np.float64(sp["cable_tau"]))
    export_header(t, ref, K, mode=mode)
    if verbose:
        sc, failed = robustness(p, fine, ctrl_dt, K_fine=K_fine, return_failed=True, mode=mode)
        print(f"✓ {sp['npz']}\n✓ {sp['header']}")
        _print_summary(t, ref, K, sc, failed, mode=mode)
    return t, ref, K


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mode", default="up-up", choices=[*MODE_SPECS, "all"],
                    help="рівновага: up-up (↑↑), up-down (↑↓), down-up (↓↑), або all")
    ap.add_argument("--tvlqr-only", action="store_true", help="лише перерахувати TVLQR для збереженої траєкторії")
    ap.add_argument("--warm-start", action="store_true", help="швидкий (~1 с) перерахунок збереженої траєкторії під нову модель")
    ap.add_argument("--T", type=float, default=None, help=f"фіксована тривалість підйому, с (типово авто-мікс)")
    ap.add_argument("--seeds", type=int, default=12, help="кількість кандидатів при явному --T")
    ap.add_argument("--wrel-max", type=float, default=W_REL_MAX, help=f"макс. |ω2−ω1|, рад/с (типово {W_REL_MAX})")
    ap.add_argument("--replace", action="store_true", help="ігнорувати поточну траєкторію при відборі")
    ap.add_argument("--workers", type=int, default=None)
    ap.add_argument("--check", action="store_true", help="лише оцінити надійність поточної траєкторії")
    a = ap.parse_args()
    modes = list(MODE_SPECS) if a.mode == "all" else [a.mode]
    for m in modes:
        if a.check:
            pc = load_params()
            sp = MODE_SPECS[m]
            tr = np.load(sp["npz"])
            fine = tr["fine"]
            ct = float(tr["cable_tau"]) if "cable_tau" in tr else 0.0
            K_fine = tvlqr(pc, fine, HW["CTRL_DT"], mode=m)
            sc, failed = robustness(pc, fine, HW["CTRL_DT"], K_fine=K_fine, return_failed=True, cable_tau=ct, mode=m)
            _print_summary(tr["t"], tr["ref"], tr["K"], sc, failed, mode=m)
        else:
            generate(tvlqr_only=a.tvlqr_only, T=a.T, seeds=tuple(range(1, a.seeds + 1)),
                     workers=a.workers, wrel_max=a.wrel_max, replace=a.replace, warm=a.warm_start, mode=m)
    sys.exit(0)
