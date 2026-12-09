"""
params.py (подвійний маятник)
=============================
Єдине джерело правди для параметрів ланок і коефіцієнтів регуляторів
ПОДВІЙНОГО маятника.

  common_double/dp_params.json  — редагується руками або double_pendulum/sys_id.py
  common_double/dp_params.h     — ГЕНЕРУЄТЬСЯ звідси (не редагувати вручну)

Модель (однакова в прошивці, симуляції, генераторі траєкторії та SysID).
Візок кінематичний: вхід — прискорення візка a. Кути абсолютні, від ВЕРХУ,
θ > 0 — ланка в бік −X (конвенція стенду):

  [J1           c12 cos(θ1−θ2)] [θ1'']   [G1 sinθ1 + γ1 a cosθ1 − c12 sin(θ1−θ2) ω2² + τ1]
  [c12 cos(θ1−θ2)           J2] [θ2''] = [G2 sinθ2 + γ2 a cosθ2 + c12 sin(θ1−θ2) ω1² + τ2]

  τ1 = −d1 ω1 − c1 tanh(ω1/ε) − q1 ω1|ω1| − τ_л,
  τ2 = τ_л − q2 ω2|ω2|,   τ_л = −d2 (ω2−ω1) − c2 tanh((ω2−ω1)/ε)

Зміст параметрів (m — маса, l — відстань від осі до центру мас, L1 — відстань
між осями ланки 1, J1p/J2p — момент інерції ланки відносно СВОЄЇ осі):
  J1  = J1p + m2·L1²            J2 = J2p          c12 = m2·L1·l2
  G1  = (m1·l1 + m2·L1)·g       G2 = m2·l2·g
  γ1  = κ·G1/g,  γ2 = κ·G2/g    (κ — підсилення приводу, як у одинарного)

Динаміка не змінюється, якщо всі J, c12, G, d, c помножити на одне число, —
тому SysID фіксує G1, а решту підбирає.

Запуск як скрипт перегенеровує common_double/dp_params.h.
"""

import json
import sys
from dataclasses import asdict, dataclass, field
from pathlib import Path

import numpy as np
import scipy.linalg
from scipy.signal import cont2discrete

try:
    from .hwconfig import COMMON_DIR, HW
except ImportError:
    from hwconfig import COMMON_DIR, HW

PARAMS_JSON = COMMON_DIR / "dp_params.json"
PARAMS_H = COMMON_DIR / "dp_params.h"
G = 9.81
COULOMB_EPS = 0.05
DRAG_EPS_SQ = 1e-4  # згладжування |ω| ≈ sqrt(ω² + ε²) для CasADi/IPOPT

MODE_SIGNS = {
    "up-up": (1.0, 1.0),
    "up-down": (1.0, -1.0),
    "down-up": (-1.0, 1.0),
    "down-down": (-1.0, -1.0),
}
LQR_Q_UD = [150.0, 220.0, 60.0, 25.0, 6.0, 2.0, 80.0]
LQR_R_UD = 4.0
LQR_Q_DU = [180.0, 140.0, 250.0, 28.0, 5.0, 6.0, 80.0]
LQR_R_DU = 4.0


def default_geometry() -> dict:
    """
    Апріорна оцінка з вимірів стенду (до SysID).
      ланка 1: 178 г разом з енкодером 2 у лікті, довжина ~33 см;
      ланка 2: 148 г, 30 см.
    НЕ виміряно (припущення, уточнюються SysID): відстань між осями ланки 1
    (взято 31 см), маса енкодера 2 (~80 г, у лікті), ланка 2 — рівномірний стрижень.
    """
    m1, m2 = 0.178, 0.148
    L1 = 0.31
    m_enc, rod1_len = 0.080, 0.33
    m_rod1 = m1 - m_enc
    l1 = (m_rod1 * rod1_len / 2 + m_enc * L1) / m1
    J1p = m_rod1 * rod1_len**2 / 3 + m_enc * L1**2
    L2 = 0.30
    l2 = L2 / 2
    J2p = m2 * L2**2 / 3
    return {"m1": m1, "m2": m2, "L1": L1, "l1": round(l1, 4), "l2": l2,
            "J1p": round(J1p, 6), "J2p": round(J2p, 6)}


def lumped_from_geometry(geo: dict) -> dict:
    m2, L1, l2 = geo["m2"], geo["L1"], geo["l2"]
    return {
        "J1": geo["J1p"] + m2 * L1**2,
        "J2": geo["J2p"],
        "c12": m2 * L1 * l2,
        "G1": (geo["m1"] * geo["l1"] + m2 * L1) * G,
        "G2": m2 * l2 * G,
    }


_PRIOR = lumped_from_geometry(default_geometry())


@dataclass
class DPParams:
    # Інерційні параметри (SI): кг·м², Н·м
    J1: float = _PRIOR["J1"]
    J2: float = _PRIOR["J2"]
    c12: float = _PRIOR["c12"]
    G1: float = _PRIOR["G1"]
    G2: float = _PRIOR["G2"]
    kappa: float = 1.0545  # як у одинарного: той самий візок і STEPS_PER_METER
    # Тертя: в'язке (Н·м·с) і сухе (Н·м) — головний шарнір (1) і лікоть (2)
    d1: float = 3.5e-4
    d2: float = 1.0e-4
    c1: float = 1.0e-4
    c2: float = 1.0e-4
    # Зовнішній квадратичний опір повітря (Н·м·с²): −q_i · ω_i · |ω_i|
    q1: float = 0.0
    q2: float = 0.0
    tau_act: float = 0.0024  # запізнення приводу (с), з SysID одинарного

    # Ваги LQR балансу: [x, θ1, θ2, v, ω1, ω2, ∫x], R
    lqr_q: list = field(default_factory=lambda: [250.0, 200.0, 200.0, 30.0, 5.0, 5.0, 100.0])
    lqr_r: float = 5.0
    geometry: dict = field(default_factory=default_geometry)
    sysid_info: dict = field(default_factory=dict)

    @property
    def ga1(self) -> float:
        return self.kappa * self.G1 / G

    @property
    def ga2(self) -> float:
        return self.kappa * self.G2 / G

    def plant_vector(self):
        """14 параметрів для dp_plant_sim.c."""
        return [self.J1, self.J2, self.c12, self.G1, self.G2, self.ga1, self.ga2,
                self.d1, self.d2, self.c1, self.c2, self.q1, self.q2, self.tau_act]


def load_params(path: Path = PARAMS_JSON) -> DPParams:
    if not Path(path).exists():
        return DPParams()
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    known = {k: v for k, v in data.items() if k in DPParams.__dataclass_fields__}
    return DPParams(**known)


def save_params(p: DPParams, path: Path = PARAMS_JSON) -> None:
    Path(path).write_text(json.dumps(asdict(p), indent=2, ensure_ascii=False) + "\n", encoding="utf-8")


# -----------------------------------------------------------------------------
# Нелінійна модель (numpy або casadi)
# -----------------------------------------------------------------------------
def dp_acc(p: DPParams, th1, th2, w1, w2, a, sin=np.sin, cos=np.cos, tanh=np.tanh, coulomb=True, sqrt=None, tau1=0.0):
    d = th1 - th2
    sd, cd = sin(d), cos(d)
    wr = w2 - w1
    f1 = -p.d1 * w1
    f2 = -p.d2 * wr
    if coulomb:
        f1 = f1 - p.c1 * tanh(w1 / COULOMB_EPS)
        f2 = f2 - p.c2 * tanh(wr / COULOMB_EPS)
    if sqrt is not None:
        abs1 = sqrt(w1 * w1 + DRAG_EPS_SQ)
        abs2 = sqrt(w2 * w2 + DRAG_EPS_SQ)
    else:
        abs1 = np.abs(w1)
        abs2 = np.abs(w2)
    r1 = p.G1 * sin(th1) + p.ga1 * a * cos(th1) - p.c12 * sd * w2**2 + f1 - f2 - p.q1 * w1 * abs1 + tau1
    r2 = p.G2 * sin(th2) + p.ga2 * a * cos(th2) + p.c12 * sd * w1**2 + f2 - p.q2 * w2 * abs2
    m12 = p.c12 * cd
    det = p.J1 * p.J2 - m12 * m12
    return (p.J2 * r1 - m12 * r2) / det, (p.J1 * r2 - m12 * r1) / det


def energy(p: DPParams, th1, th2, w1, w2):
    """Енергія ланок у системі візка (0 = обидві нерухомо вгорі)."""
    kin = 0.5 * (p.J1 * w1**2 + p.J2 * w2**2) + p.c12 * np.cos(th1 - th2) * w1 * w2
    return kin + p.G1 * (np.cos(th1) - 1) + p.G2 * (np.cos(th2) - 1)


# -----------------------------------------------------------------------------
# Лінійні моделі. Стан [x, θ1, θ2, v, ω1, ω2], вхід a
# -----------------------------------------------------------------------------
def _mass(p):
    return np.array([[p.J1, p.c12], [p.c12, p.J2]])


def _friction(p):
    # τ = Df · [ω1, ω2]
    return np.array([[-(p.d1 + p.d2), p.d2], [p.d2, -p.d2]])


def linear_mode(p: DPParams, s1: float, s2: float, with_integral: bool = False):
    """Лінійна модель біля довільної рівноваги (s1 = cos θ1_eq, s2 = cos θ2_eq ∈ {+1, −1})."""
    m_eq = np.array([[p.J1, s1 * s2 * p.c12], [s1 * s2 * p.c12, p.J2]])
    mi = np.linalg.inv(m_eq)
    A = np.zeros((6, 6))
    A[0, 3] = A[1, 4] = A[2, 5] = 1.0
    A[4:, 1:3] = mi @ np.diag([s1 * p.G1, s2 * p.G2])
    A[4:, 4:] = mi @ _friction(p)
    B = np.zeros((6, 1))
    B[3, 0] = 1.0
    B[4:, 0] = mi @ np.array([s1 * p.ga1, s2 * p.ga2])
    if with_integral:
        A = np.block([[A, np.zeros((6, 1))], [np.array([[1, 0, 0, 0, 0, 0, 0]])]])
        B = np.vstack([B, [[0]]])
    return A, B


def linear(p: DPParams, top: bool = True):
    s = 1.0 if top else -1.0  # унизу sin → −δ, cos → −1
    return linear_mode(p, s, s, with_integral=False)


def linear_top(p: DPParams, with_integral: bool):
    return linear_mode(p, 1.0, 1.0, with_integral=with_integral)


def dlqr(A, B, Q, R, dt):
    n = A.shape[0]
    Ad, Bd, *_ = cont2discrete((A, B, np.eye(n), np.zeros((n, 1))), dt)
    P = scipy.linalg.solve_discrete_are(Ad, Bd, Q, R)
    K = np.linalg.solve(R + Bd.T @ P @ Bd, Bd.T @ P @ Ad)
    return K.ravel(), P, Ad, Bd


def _mode_weights(p: DPParams, mode: str):
    if mode == "up-up":
        return p.lqr_q, p.lqr_r
    if mode == "up-down":
        return LQR_Q_UD, LQR_R_UD
    if mode == "down-up":
        return LQR_Q_DU, LQR_R_DU
    raise ValueError(f"невідомий режим LQR: {mode}")


def balance_gains_mode(p: DPParams, mode: str = "up-up", dt: float = None):
    """K для a = −K·[x, δθ1, δθ2, v, ω1, ω2, ∫x] для заданої рівноваги."""
    dt = dt or HW["CTRL_DT"]
    s1, s2 = MODE_SIGNS[mode]
    q, r = _mode_weights(p, mode)
    A, B = linear_mode(p, s1, s2, with_integral=True)
    K, *_ = dlqr(A, B, np.diag(q), np.array([[r]]), dt)
    return K


def terminal_cost_6state_mode(p: DPParams, dt: float, mode: str = "up-up"):
    s1, s2 = MODE_SIGNS[mode]
    q, r = _mode_weights(p, mode)
    A, B = linear_mode(p, s1, s2, with_integral=False)
    K, P, *_ = dlqr(A, B, np.diag(q[:6]), np.array([[r]]), dt)
    return K, P


def balance_gains(p: DPParams, dt: float = None):
    """K для a = −K·[x, θ1, θ2, v, ω1, ω2, ∫x] (дискретний LQR на частоті контуру)."""
    return balance_gains_mode(p, "up-up", dt)


def terminal_cost_6state(p: DPParams, dt: float):
    return terminal_cost_6state_mode(p, dt, "up-up")


def mode_freqs(p: DPParams):
    """Власні частоти коливань унизу (рад/с): повільна (ланки разом) і швидка."""
    lam = np.linalg.eigvals(np.linalg.inv(_mass(p)) @ np.diag([p.G1, p.G2]))
    w = np.sort(np.sqrt(np.abs(lam.real)))
    return float(w[0]), float(w[1])


def _down_closed_loop(p, K):
    A, B = linear(p, top=False)
    # a = −K·p_h − kx x − kv v;  унизу p_h = γ1 cosθ1 ω1 + γ2 cosθ2 ω2 ≈ −(γ1 ω1 + γ2 ω2)
    F = np.array([[-HW["DOWN_K_X"], 0, 0, -HW["DOWN_K_V"], K * p.ga1, K * p.ga2]])
    return A + B @ F


def down_damping(p: DPParams, K: float):
    """Відносне затухання двох мод коливань ланок при гасінні з коефіцієнтом K."""
    lam = np.linalg.eigvals(_down_closed_loop(p, K))
    lam = sorted(lam[lam.imag > 1e-6], key=lambda z: abs(z))[-2:]
    return [float(-z.real / abs(z)) for z in lam]


def down_damp_gain(p: DPParams) -> float:
    """K, що максимізує найгірше затухання двох мод (у межах розумного)."""
    best, best_k = -1.0, 1.0
    for K in np.geomspace(1.0, 2000.0, 400):
        z = down_damping(p, K)
        if len(z) == 2 and min(z) > best:
            best, best_k = min(z), K
    return float(best_k)


# -----------------------------------------------------------------------------
# Генерація C-заголовка
# -----------------------------------------------------------------------------
def down_rate_gains(p: DPParams):
    """
    Гасіння малих коливань унизу лише по кутових швидкостях:
        a = −(k1·ω1 + k2·ω2) − kx·x − kv·v
    Без кутів — тож зсув нуля енкодерів (поки автокорекція його не прибрала) не
    штовхає візок убік. Підбираємо пасивні коефіцієнти (k1 ≤ 0, k2 ≤ 0), стійкі
    при будь-якому сухому терті/залипанні шарнірів поблизу ω ≈ 0 (інакше k2 > 0
    підкачує ланку 2, коли ланка 1 пригальмована c1). Максимізуємо найгіршу
    швидкість згасання −Re(λ) коливальних мод по сітці еквівалентного тертя.
    Повертає (k1, k2, ζ_min).
    """
    A0, B = linear(p, top=False)
    Mi = np.linalg.inv(_mass(p))
    kx, kv = HW["DOWN_K_X"], HW["DOWN_K_V"]
    cases = []
    for d1a, d2a in ((0.0, 0.0), (0.05, 0.0), (0.2, 0.0), (1.0, 0.0), (10.0, 0.0), (0.0, 0.05), (0.0, 1.0)):
        Ac = A0.copy()
        d1, d2 = p.d1 + d1a, p.d2 + d2a
        Ac[4:, 4:] = Mi @ np.array([[-(d1 + d2), d2], [d2, -d2]])
        cases.append(Ac)
    best = (-1.0, 0.0, 0.0, 0.0)  # (sigma_min, z_min, k1, k2)
    for k1 in np.linspace(-15.0, 0.0, 61):
        for k2 in np.linspace(-6.0, 0.0, 49):
            F = np.array([[-kx, 0, 0, -kv, -k1, -k2]])
            smin, zmin = 1e9, 1e9
            ok = True
            for Ac in cases:
                lam = np.linalg.eigvals(Ac + B @ F)
                if lam.real.max() > -1e-3:
                    ok = False
                    break
                osc = [l for l in lam if l.imag > 0.5]
                if osc:
                    smin = min(smin, min(-l.real for l in osc))
                    zmin = min(zmin, min(-l.real / abs(l) for l in osc))
            if ok and smin > best[0]:
                best = (float(smin), float(zmin), float(k1), float(k2))
    return best[2], best[3], best[1]


def write_c_header(p: DPParams, path: Path = PARAMS_H) -> None:
    K = balance_gains(p)
    K_ud = balance_gains_mode(p, "up-down")
    K_du = balance_gains_mode(p, "down-up")
    kd = down_damp_gain(p)
    w_slow, w_fast = mode_freqs(p)
    zs = down_damping(p, kd)
    k1, k2, zl = down_rate_gains(p)
    def f(v):
        txt = f"{float(v):.7g}"
        return (txt if any(ch in txt for ch in ".en") else txt + ".0") + "f"
    lines = [
        "// АВТОГЕНЕРОВАНО double_pendulum/params.py з common_double/dp_params.json",
        "// НЕ РЕДАГУВАТИ ВРУЧНУ. Перегенерувати: python double_pendulum/params.py",
        "#pragma once",
        "",
        "// Модель ланок (див. dp_controller.h), SI",
        f"#define DP_J1 {f(p.J1)}",
        f"#define DP_J2 {f(p.J2)}",
        f"#define DP_C12 {f(p.c12)}",
        f"#define DP_G1 {f(p.G1)}",
        f"#define DP_G2 {f(p.G2)}",
        f"#define DP_GA1 {f(p.ga1)} // γ1 = κ·G1/g",
        f"#define DP_GA2 {f(p.ga2)} // γ2 = κ·G2/g",
        f"#define DP_D1 {f(p.d1)}",
        f"#define DP_D2 {f(p.d2)}",
        f"#define DP_C1 {f(p.c1)}",
        f"#define DP_C2 {f(p.c2)}",
        f"#define DP_Q1 {f(p.q1)}",
        f"#define DP_Q2 {f(p.q2)}",
        f"#define DP_TAU_ACT {f(p.tau_act)}",
        "",
        f"// Власні частоти внизу: {w_slow / 2 / np.pi:.3f} Гц і {w_fast / 2 / np.pi:.3f} Гц",
        f"#define DP_MODE1_W {f(w_slow)}",
        f"#define DP_MODE2_W {f(w_fast)}",
        "",
        "// LQR балансу: a = -K·[x, θ1, θ2, v, ω1, ω2, ∫x]",
        f"// Q = diag{tuple(p.lqr_q)}, R = {p.lqr_r}",
        "#define DP_LQR_K {" + ", ".join(f(k) for k in K) + "}",
        f"// Режим ↑↓ (1-й вверх, 2-й вниз): Q = diag{tuple(LQR_Q_UD)}, R = {LQR_R_UD}",
        "#define DP_LQR_K_UD {" + ", ".join(f(k) for k in K_ud) + "}",
        f"// Режим ↓↑ (1-й вниз, 2-й вверх): Q = diag{tuple(LQR_Q_DU)}, R = {LQR_R_DU}",
        "#define DP_LQR_K_DU {" + ", ".join(f(k) for k in K_du) + "}",
        "",
        f"// Гасіння внизу: a = -DOWN_K_DAMP·(γ1 cosθ1 ω1 + γ2 cosθ2 ω2); ζ мод = "
        f"{zs[0]:.2f}, {zs[1]:.2f}",
        f"#define DP_DOWN_K_DAMP {f(kd)}",
        "",
        "// Гасіння малих коливань: a = -(k1·ω1 + k2·ω2) - DOWN_K_X·x - DOWN_K_V·v",
        f"// найгірше затухання мод ζ = {zl:.2f}",
        "#define DP_DOWN_KW {" + f"{f(k1)}, {f(k2)}" + "}",
        "",
    ]
    Path(path).write_text("\n".join(lines), encoding="utf-8")


if __name__ == "__main__":
    params = load_params()
    if not PARAMS_JSON.exists() or "--save" in sys.argv:
        save_params(params)
    write_c_header(params)
    K = balance_gains(params)
    w1, w2 = mode_freqs(params)
    A, _ = linear_top(params, False)
    unst = sorted(np.linalg.eigvals(A).real)[-2:]
    print(f"Моди внизу: {w1:.2f} та {w2:.2f} рад/с ({w1 / 2 / np.pi:.2f} / {w2 / 2 / np.pi:.2f} Гц)")
    print(f"Нестійкі полюси вгорі: {unst[0]:.2f}, {unst[1]:.2f} 1/с")
    print("LQR K [x, θ1, θ2, v, ω1, ω2, ∫x] =", np.round(K, 3))
    kd = down_damp_gain(params)
    print(f"DOWN_K_DAMP = {kd:.2f}, затухання мод = {np.round(down_damping(params, kd), 3)}")
    k1, k2, zl = down_rate_gains(params)
    print(f"Гасіння малих коливань: k1={k1:.2f}, k2={k2:.2f}, ζ_min={zl:.2f}")
    print(f"✓ {PARAMS_H}")
