"""
mpc_generator.py (подвійний маятник)
====================================
Офлайн-оптимізація траєкторії підйому ПОДВІЙНОГО маятника (CasADi + IPOPT) +
часозмінний LQR (TVLQR) для відстеження на залізі. Той самий підхід, що й в
одинарного (single_pendulum/mpc_generator.py), але модель з двома ланками.

Модель кінематична: стан [x, θ1, θ2, v, ω1, ω2, a], керування — ривок j = da/dt.
Старт: обидві ланки висять (θ1 = θ2 = +π). Фініш: обидві вертикально вгору
(θ1 = 0, θ2 = 2πk — ланка 2 може зробити кілька обертів, їй можна), візок у центрі.

Перекрут дроту: |θ1| ≤ TH1_MAX у всій траєкторії (межа конструкції 360°,
запас — на похибки відстеження). Старт з −π — дзеркальна траєкторія, її
прошивка отримує сама (усе з мінусом), окремо не генерується.

Задача для подвійного маятника сильно неопукла: з "наївного" початкового
наближення IPOPT не сходиться. Тому:
  1. початкове наближення — симуляція накачки енергії (a ∝ горизонтальному
     імпульсу ланок) з різними коефіцієнтами (seed);
  2. продовження: м'який штраф за фініш (вага 10 → 1e3 → 1e5), потім жорсткий
     фініш з θ2(T) = найближче 2πk;
  3. кілька seed паралельно; з розв'язків, що зійшлися, береться НАЙНАДІЙНІШИЙ:
     кожен проганяється з TVLQR на моделях з похибкою ±2–3% (і тертям ×3),
     перемагає той, що найчастіше доходить у зону захоплення.

Результат:
  * double_pendulum/swingup_trajectory.npz
  * common_double/dp_swingup_trajectory.h

На стенді: a = a_ref(t) − K(t)·(s − s_ref(t)), s = [x, θ1, θ2, v, ω1, ω2].
"""

import argparse
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
import scipy.linalg

os.environ.setdefault("MPLCONFIGDIR", "/tmp/matplotlib")

try:
    import casadi as ca
except ImportError:  # pragma: no cover
    ca = None

try:
    from .hwconfig import COMMON_DIR, HW
    from .params import DPParams, dp_acc, load_params, terminal_cost_6state
except ImportError:
    from hwconfig import COMMON_DIR, HW
    from params import DPParams, dp_acc, load_params, terminal_cost_6state

HERE = Path(__file__).resolve().parent
NPZ_PATH = HERE / "swingup_trajectory.npz"
HEADER_PATH = COMMON_DIR / "dp_swingup_trajectory.h"

# Обмеження траєкторії — м'якші за апаратні (|v| ≤ 0.65, |a| ≤ 7.5, рейка ±35 см),
# щоб лишався запас для зворотного зв'язку.
T_TOTAL = 7.0
X_MAX = 0.25
# Межа швидкості візка залежить від режиму драйвера (DRIVER_MICROSTEP у dp_config.h):
# частота кроків / STEPS_PER_METER. План бере ~80% від неї — решта для зворотного зв'язку.
V_DRIVE = min(HW["MAX_CART_VELOCITY"], HW["MAX_STEP_FREQ_HZ"] / HW["STEPS_PER_METER"])
V_MAX = round(min(0.80, 0.81 * V_DRIVE), 2)  # 1/8: 0.55 м/с, пів-кроку: 0.77 м/с
A_MAX = 6.0
J_MAX = 150.0
TH1_MAX = 4.9  # 281°: перекрут дроту під час підйому (межа 360°)
# Обмеження обертання ланки 2 відносно ланки 1 |ω2 − ω1|. Для параметрів стенду
# (SysID 28.11) усі знайдені підйоми крутять ланку 2 до ~40 рад/с; жорстке
# обмеження (12–24 рад/с) чи штраф — розв'язку не дають. Тому за замовчуванням
# вимкнено; лишено, щоб спробувати після зміни приводу (вища швидкість візка).
W_REL_MAX = 60.0  # рад/с
W_REL_COST = 0.0
OPT_DT = 0.02
STORE_DT = 0.01
# Сухе тертя в шарнірах мізерне (~1e-4 Н·м проти G1 ≈ 0.85 Н·м), а його гладка
# апроксимація tanh(ω/ε) робить задачу для IPOPT дуже жорсткою — для подвійного
# маятника оптимізатор з ним не сходиться. В'язке тертя враховується.
COULOMB = False

# Дискретизація лінеаризованої моделі для TVLQR (крок 2 мс):
#   "expm"    — точна, через матричну експоненту (ZOH);
#   "taylor2" — наближена: Ad = I + A·dt + A²·dt²/2 (як раніше).
TVLQR_DISCRETIZATION = "expm"

# Ваги TVLQR [x, θ1, θ2, v, ω1, ω2], R
TV_Q = np.diag([60.0, 400.0, 400.0, 8.0, 10.0, 10.0])
TV_R = np.array([[2.0]])


def _f_casadi(p: DPParams):
    s = ca.SX.sym("s", 7)
    j = ca.SX.sym("j")
    a1, a2 = dp_acc(p, s[1], s[2], s[4], s[5], s[6], ca.sin, ca.cos, ca.tanh, coulomb=COULOMB)
    return ca.Function("f", [s, j], [ca.vertcat(s[3], s[4], s[5], s[6], a1, a2, j)])


def initial_guess(p: DPParams, T, seed):
    """Накачка енергії з центруванням візка — фізично послідовне наближення."""
    rng = np.random.default_rng(seed)
    kp, kx = rng.uniform(20, 80), rng.uniform(5, 20)
    N = int(round(T / OPT_DT))
    s = np.array([0, np.pi + 0.02 * rng.standard_normal(), np.pi, 0, 0, 0, 0.0])
    S, U = [s.copy()], []
    e_top = 0.0
    for k in range(N):
        ph = p.ga1 * np.cos(s[1]) * s[4] + p.ga2 * np.cos(s[2]) * s[5]
        e = (0.5 * (p.J1 * s[4] ** 2 + p.J2 * s[5] ** 2) + p.c12 * np.cos(s[1] - s[2]) * s[4] * s[5]
             + p.G1 * (np.cos(s[1]) - 1) + p.G2 * (np.cos(s[2]) - 1))
        kick = 0.3 * np.sin(5.0 * k * OPT_DT) * (k * OPT_DT < 0.6)
        at = np.clip(kp * ph * np.sign(e_top - e) - kx * s[0] - 2 * np.sqrt(kx) * s[3] + kick,
                     -A_MAX, A_MAX)
        j = np.clip((at - s[6]) / OPT_DT, -J_MAX, J_MAX)
        U.append(j)
        for _ in range(10):
            h = OPT_DT / 10
            a1, a2 = dp_acc(p, s[1], s[2], s[4], s[5], s[6], coulomb=COULOMB)
            s = s + h * np.array([s[3], s[4], s[5], s[6], a1, a2, j])
        s[3] = np.clip(s[3], -V_MAX, V_MAX)
        s[0] = np.clip(s[0], -X_MAX, X_MAX)
        S.append(s.copy())
    return np.array(S).T, np.array(U)[None]


def _build(p, N, dt, hard, W, X0, U0, th2_end=0.0):
    f = _f_casadi(p)
    o = ca.Opti()
    X = o.variable(7, N + 1)
    U = o.variable(1, N)
    for k in range(N):
        s, j = X[:, k], U[0, k]
        k1 = f(s, j)
        k2 = f(s + dt / 2 * k1, j)
        k3 = f(s + dt / 2 * k2, j)
        k4 = f(s + dt * k3, j)
        o.subject_to(X[:, k + 1] == s + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4))
    o.subject_to(X[:, 0] == ca.DM([0, np.pi, np.pi, 0, 0, 0, 0]))
    if hard:
        o.subject_to(X[:, N] - ca.DM([0, 0, th2_end, 0, 0, 0, 0]) == 0)
    o.subject_to(o.bounded(-X_MAX, X[0, :], X_MAX))
    o.subject_to(o.bounded(-V_MAX, X[3, :], V_MAX))
    o.subject_to(o.bounded(-A_MAX, X[6, :], A_MAX))
    o.subject_to(o.bounded(-J_MAX, U, J_MAX))
    o.subject_to(o.bounded(-TH1_MAX, X[1, :], TH1_MAX))
    o.subject_to(o.bounded(-W_REL_MAX, X[5, :] - X[4, :], W_REL_MAX))
    cost = dt * (ca.sumsqr(X[6, :]) + 0.001 * ca.sumsqr(U) + 20.0 * ca.sumsqr(X[0, :])
                 + W_REL_COST * ca.sumsqr(X[5, :] - X[4, :]))
    if not hard:
        term = ca.vertcat(X[0, N], X[1, N], ca.sin(X[2, N]), 1 - ca.cos(X[2, N]), X[3, N],
                          X[4, N], X[5, N], X[6, N])
        cost = cost + W * ca.sumsqr(term)
    o.minimize(cost)
    o.set_initial(X, X0)
    o.set_initial(U, U0)
    o.solver("ipopt", {"ipopt.print_level": 0, "print_time": 0, "ipopt.sb": "yes",
                       "ipopt.max_iter": 2000})
    return o, X, U, cost


def solve_seed(args):
    """Один seed (окремий процес). Повертає dict з розв'язком або причиною невдачі."""
    pdict, T, seed = args
    p = DPParams(**pdict)
    N = int(round(T / OPT_DT))
    dt = T / N
    t0 = time.time()
    Xg, Ug = initial_guess(p, T, seed)
    try:
        for W in (10.0, 1e3, 1e5):
            o, X, U, _ = _build(p, N, dt, False, W, Xg, Ug)
            try:
                sol = o.solve()
                Xg, Ug = sol.value(X), np.atleast_2d(sol.value(U))
            except RuntimeError:
                Xg, Ug = o.debug.value(X), np.atleast_2d(o.debug.value(U))
        th2_end = 2 * np.pi * round(Xg[2, -1] / (2 * np.pi))
        o, X, U, cost = _build(p, N, dt, True, 0.0, Xg, Ug, th2_end)
        sol = o.solve()
        return {"ok": True, "seed": seed, "cost": float(sol.value(cost)), "dt": dt,
                "S": np.array(sol.value(X)), "U": np.atleast_1d(sol.value(U)),
                "sec": time.time() - t0}
    except RuntimeError as e:
        return {"ok": False, "seed": seed, "err": str(e).splitlines()[0][:80],
                "sec": time.time() - t0}


def optimize(p: DPParams, T=None, seeds=(1, 2, 3, 4, 5, 6), workers=None, verbose=True):
    if ca is None:
        raise RuntimeError("casadi не встановлено: pip install casadi")
    T = T_TOTAL if T is None else T
    from dataclasses import asdict

    pdict = asdict(p)
    jobs = [(pdict, T, s) for s in seeds]
    workers = workers or min(len(jobs), os.cpu_count() or 1)
    found = []
    with ProcessPoolExecutor(max_workers=workers) as ex:
        for r in ex.map(solve_seed, jobs):
            if verbose:
                msg = f"cost={r['cost']:.3f}" if r["ok"] else f"не зійшовся ({r['err']})"
                print(f"  seed {r['seed']}: {msg}  [{r['sec']:.0f} с]", flush=True)
            if r["ok"]:
                found.append(r)
    if not found:
        raise RuntimeError("жоден seed не дав розв'язку — збільшіть T або кількість seed")
    return found


# -----------------------------------------------------------------------------
# Відбір кандидатів за НАДІЙНІСТЮ: мінімальна "вартість" ще не означає, що
# TVLQR дотягне маятник до верху, коли модель трохи неточна. Кожен кандидат
# проганяється (Python, нелінійна модель + TVLQR + межі приводу) на кількох
# спотворених моделях; виграє той, що найчастіше доходить у зону захоплення.
# -----------------------------------------------------------------------------
ROBUST_VARIANTS = [
    {}, {"G": 0.98}, {"G": 1.02}, {"G": 0.97}, {"G": 1.03}, {"J1": 1.03}, {"J1": 0.97},
    {"J2": 1.03}, {"J2": 0.97}, {"c12": 1.03}, {"c12": 0.97}, {"fric": 3.0},
    {"kappa": 0.95}, {"kappa": 1.05},  # привід (пропущені кроки / неточний STEPS_PER_METER)
]


def _perturb(p: DPParams, v: dict) -> DPParams:
    import copy as _copy

    q = _copy.deepcopy(p)
    for k, f in v.items():
        if k == "G":
            q.G1 *= f
            q.G2 *= f
        elif k == "fric":
            q.d1 *= f
            q.d2 *= f
        else:
            setattr(q, k, getattr(q, k) * f)
    return q


def closed_loop_ok(p_true: DPParams, fine, K_fine, dt):
    """Відстеження траєкторії з TVLQR на "справжній" моделі p_true. True — дійшов у зону захоплення."""
    v_max, a_max = V_DRIVE, HW["SWINGUP_MAX_ACCEL"]
    s = fine[:6, 0].copy()
    s[1] += 0.005
    n = fine.shape[1]
    for k in range(n - 1):
        e = s - fine[:6, k]
        e[2] = np.angle(np.exp(1j * e[2]))
        a = float(np.clip(fine[6, k] - K_fine[k] @ e, -a_max, a_max))
        if abs(s[3] + a * dt) > v_max:
            a = (np.sign(s[3]) * v_max - s[3]) / dt
        h = dt / 2
        for _ in range(2):
            def f(y):
                a1, a2 = dp_acc(p_true, y[1], y[2], y[4], y[5], a)
                return np.array([y[3], y[4], y[5], a, a1, a2])
            k1 = f(s)
            k2 = f(s + h / 2 * k1)
            k3 = f(s + h / 2 * k2)
            k4 = f(s + h * k3)
            s = s + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        if abs(s[0]) > HW["X_SWINGUP_ABORT_M"] or abs(s[1]) > HW["SWINGUP_TWIST_ABORT_RAD"]:
            return False
        if abs(s[1] - fine[1, k + 1]) > HW["SWINGUP_MAX_TH1_ERR"]:
            return False
    th2 = np.angle(np.exp(1j * s[2]))
    return abs(s[1]) < HW["CATCH_TH1"] and abs(th2) < HW["CATCH_TH2"] and abs(s[4]) < 2 * HW["CATCH_W1"]


def robustness(p: DPParams, fine, dt):
    K_fine = tvlqr(p, fine, dt)
    return sum(closed_loop_ok(_perturb(p, v), fine, K_fine, dt) for v in ROBUST_VARIANTS)


def pick_robust(p: DPParams, found, ctrl_dt, verbose=True):
    best = None
    if NPZ_PATH.exists():
        # Поточна траєкторія — теж кандидат: генератор не має її погіршити
        try:
            fine0 = np.load(NPZ_PATH)["fine"]
            score0 = robustness(p, fine0, ctrl_dt)
            if verbose:
                print(f"  поточна траєкторія: надійність {score0}/{len(ROBUST_VARIANTS)}", flush=True)
            best = ((score0, 0.0), fine0, None)
        except Exception:  # noqa: BLE001 — пошкоджений/старий формат — просто ігноруємо
            best = None
    for r in found:
        fine = resample_fine(p, r["dt"], r["S"], r["U"], ctrl_dt)
        score = robustness(p, fine, ctrl_dt)
        if verbose:
            print(f"  seed {r['seed']}: cost={r['cost']:.2f}, надійність {score}/{len(ROBUST_VARIANTS)} "
                  f"(модель ±2–3%, тертя ×3, κ ±5%)", flush=True)
        key = (score, -r["cost"])
        if best is None or key > best[0]:
            best = (key, fine, r)
    if verbose:
        print("  обрано: " + ("поточну траєкторію (нові не надійніші)" if best[2] is None
                              else f"seed {best[2]['seed']}"), flush=True)
    return best[1]


def resample_fine(p: DPParams, opt_dt, S, U, fine_dt):
    """Ресемпл з кроком контуру (ривок ZOH, RK4, multiple shooting з вузлів)."""
    sub = int(round(opt_dt / fine_dt))
    h = opt_dt / sub

    def f(s, j):
        a1, a2 = dp_acc(p, s[1], s[2], s[4], s[5], s[6], coulomb=COULOMB)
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


def tvlqr(p: DPParams, ref, dt):
    """Дискретний TVLQR уздовж траєкторії (точна лінеаризація CasADi). K[k] — 6 коеф."""
    s = ca.SX.sym("s", 6)
    a = ca.SX.sym("a")
    a1, a2 = dp_acc(p, s[1], s[2], s[4], s[5], a, ca.sin, ca.cos, ca.tanh, coulomb=COULOMB)
    fc = ca.vertcat(s[3], s[4], s[5], a, a1, a2)
    jac = ca.Function("lin_ab", [s, a], [ca.jacobian(fc, s), ca.jacobian(fc, a)])
    _, P = terminal_cost_6state(p, dt)
    n = ref.shape[1]
    K_all = np.zeros((n, 6))
    I6 = np.eye(6)
    for k in range(n - 1, -1, -1):
        Ac, Bc = (np.array(m) for m in jac(ref[:6, k], ref[6, k]))
        if TVLQR_DISCRETIZATION == "expm":
            # Точна дискретизація (ZOH): exp([[A, B], [0, 0]]·dt) = [[Ad, Bd], [0, I]]
            M = np.zeros((7, 7))
            M[:6, :6], M[:6, 6:] = Ac * dt, Bc * dt
            E = scipy.linalg.expm(M)
            Ad, Bd = E[:6, :6], E[:6, 6:]
        else:  # "taylor2": перші члени ряду експоненти
            Ad = I6 + Ac * dt + Ac @ Ac * dt * dt / 2
            Bd = Bc * dt + Ac @ Bc * dt * dt / 2
        K = np.linalg.solve(TV_R + Bd.T @ P @ Bd, Bd.T @ P @ Ad)
        P = TV_Q + Ad.T @ P @ (Ad - Bd @ K)
        P = 0.5 * (P + P.T)
        K_all[k] = K.ravel()
    return K_all


def export_header(t, ref, K, path=HEADER_PATH):
    n = len(t)
    with open(path, "w", encoding="utf-8") as fh:
        fh.write("// АВТОГЕНЕРОВАНО double_pendulum/mpc_generator.py — НЕ РЕДАГУВАТИ\n")
        fh.write("// Підйом подвійного маятника + TVLQR: a = a_ref - K·(s - s_ref),\n")
        fh.write("// s = [x, θ1, θ2, v, ω1, ω2]. Старт θ1 = θ2 = +180°; з −180° — дзеркально.\n")
        fh.write("#pragma once\n\n")
        fh.write(f"#define DP_SWING_N {n}\n")
        fh.write(f"#define DP_SWING_DT {STORE_DT:.4f}f\n")
        fh.write(f"#define DP_SWING_T {t[-1]:.4f}f\n")
        fh.write(f"#define DP_SWING_X_MAX {X_MAX:.3f}f\n")
        fh.write(f"#define DP_SWING_V_MAX {V_MAX:.3f}f\n")
        fh.write(f"#define DP_SWING_A_MAX {A_MAX:.3f}f\n")
        fh.write(f"#define DP_SWING_TH1_MAX {TH1_MAX:.3f}f\n\n")
        fh.write("typedef struct {\n  float x, th1, th2, v, w1, w2, a;\n  float k[6];\n} dp_swing_point_t;\n\n")
        fh.write("static const dp_swing_point_t s_dp_swing[DP_SWING_N] = {\n")
        for i in range(n):
            x, th1, th2, v, w1, w2, a = ref[:, i]
            k = K[i]
            fh.write(
                f"  {{{x:.6f}f, {th1:.6f}f, {th2:.6f}f, {v:.6f}f, {w1:.5f}f, {w2:.5f}f, {a:.5f}f, "
                "{" + ", ".join(f"{kk:.4f}f" for kk in k) + "}},\n"
            )
        fh.write("};\n")


def generate(p: DPParams = None, verbose=True, tvlqr_only=False, T=None, seeds=None, workers=None):
    p = p or load_params()
    ctrl_dt = HW["CTRL_DT"]
    if tvlqr_only:
        fine = np.load(NPZ_PATH)["fine"]
        return _finish(p, fine, ctrl_dt, verbose)
    T = T or T_TOTAL
    seeds = seeds or tuple(range(1, 13))
    if verbose:
        print("=" * 74)
        print("Оптимізація підйому ПОДВІЙНОГО маятника (кінематична модель, CasADi/IPOPT)")
        print(f"T={T} с, |x|≤{X_MAX} м, |v|≤{V_MAX} м/с, |a|≤{A_MAX} м/с², |θ1|≤{np.degrees(TH1_MAX):.0f}°, "
              f"seed: {list(seeds)}  (кожен seed — кілька хвилин)")
        print("=" * 74)
    found = optimize(p, T, seeds, workers, verbose)
    if verbose:
        print("Відбір за надійністю (симуляція TVLQR на спотворених моделях) ...")
    fine = pick_robust(p, found, ctrl_dt, verbose)
    return _finish(p, fine, ctrl_dt, verbose)


def _finish(p, fine, ctrl_dt, verbose):
    K_fine = tvlqr(p, fine, ctrl_dt)
    step = int(round(STORE_DT / ctrl_dt))
    idx = np.arange(0, fine.shape[1], step)
    t = idx * ctrl_dt
    ref = fine[:, idx]
    K = K_fine[idx]
    np.savez_compressed(NPZ_PATH, t=t, ref=ref, K=K, fine=fine)
    export_header(t, ref, K)
    if verbose:
        end = fine[:, -1]
        print(f"✓ {NPZ_PATH}\n✓ {HEADER_PATH}")
        print(f"max|x|={np.abs(ref[0]).max():.3f} м  max|v|={np.abs(ref[3]).max():.3f} м/с  "
              f"max|a|={np.abs(ref[6]).max():.2f} м/с²  θ1 ∈ [{np.degrees(ref[1].min()):.0f}°, "
              f"{np.degrees(ref[1].max()):.0f}°]")
        print(f"кінець (ресемпл 500 Гц): θ1={np.degrees(end[1]):+.2f}°, "
              f"θ2={np.degrees(np.angle(np.exp(1j * end[2]))):+.2f}°, x={end[0]:+.4f}")
        print(f"max|K| = {np.abs(K).max(axis=0).round(1)}")
    return t, ref, K


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--tvlqr-only", action="store_true", help="лише перерахувати TVLQR для збереженої траєкторії")
    ap.add_argument("--T", type=float, default=None, help=f"тривалість підйому, с (типово {T_TOTAL})")
    ap.add_argument("--seeds", type=int, default=12,
                    help="скільки початкових наближень пробувати (сходиться ~1 з 6)")
    ap.add_argument("--workers", type=int, default=None)
    ap.add_argument("--check", action="store_true", help="лише оцінити надійність поточної траєкторії")
    a = ap.parse_args()
    if a.check:
        pc = load_params()
        sc = robustness(pc, np.load(NPZ_PATH)["fine"], HW["CTRL_DT"])
        print(f"Надійність поточної траєкторії: {sc}/{len(ROBUST_VARIANTS)} "
              f"(модель ±2–3%, тертя ×3, κ ±5%)")
        sys.exit(0)
    generate(tvlqr_only=a.tvlqr_only, T=a.T, seeds=tuple(range(1, a.seeds + 1)), workers=a.workers)
    sys.exit(0)
