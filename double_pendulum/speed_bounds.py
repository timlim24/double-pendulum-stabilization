"""
speed_bounds.py — Аналіз нижньої та верхньої меж швидкодії стабілізації LQR
===========================================================================
Рахує теоретичні (лінійні дискретні моделі T1–T4), апаратні (енкодери,
кроковий привід, постійні часу) та нелінійні SIL-межі (cl.Plant = dp_plant_sim.c)
для всіх 3 нестійких режимів подвійного маятника (↑↑, ↑↓, ↓↑).

Зберігає зведені результати у sysid_data/speed_bounds_results.json.
"""

import json
import sys
from pathlib import Path

import numpy as np
import scipy.linalg
from scipy.signal import cont2discrete

try:
    from . import controller_lib as cl
    from . import params as P
    from .hwconfig import COMMON_DIR, HW
except ImportError:
    import controller_lib as cl
    import params as P
    from hwconfig import COMMON_DIR, HW

ROOT = COMMON_DIR.parent
SYSID_DIR = ROOT / "sysid_data"
OUT_JSON = SYSID_DIR / "speed_bounds_results.json"

MODES = ("up-up", "up-down", "down-up")
FALL_THRESH = {
    "up-up": (float(HW["FALL_TH1"]), float(HW["FALL_TH2"])),
    "up-down": (float(HW["FALL_UD_TH1"]), float(HW["FALL_UD_TH2"])),
    "down-up": (float(HW["FALL_DU_TH1"]), float(HW["FALL_DU_TH2"])),
}


def wrap_pi(a: float) -> float:
    return float((a + np.pi) % (2.0 * np.pi) - np.pi)


# -----------------------------------------------------------------------------
# 1. Нижня межа швидкодії: енкодери, привід, механіка маятника, реальні логи
# -----------------------------------------------------------------------------
def analyze_lower_bound(p: P.DPParams) -> dict:
    cpr1 = float(HW["ENC1_CPR"])
    cpr2 = float(HW["ENC2_CPR"])
    dth1 = 2.0 * np.pi / cpr1
    dth2 = 2.0 * np.pi / cpr2
    g1_ns = float(HW["ENC1_GLITCH_NS"])
    g2_ns = float(HW["ENC2_GLITCH_NS"])

    # Мінімальний півперіод на кожному каналі A/B > max_glitch_ns -> f_max_ch = 1 / (2 * glitch)
    f1_ch_max = 1.0 / (2.0 * g1_ns * 1e-9)
    f2_ch_max = 1.0 / (2.0 * g2_ns * 1e-9)
    w1_glitch_max = (4.0 * f1_ch_max) * dth1
    w2_glitch_max = (4.0 * f2_ch_max) * dth2

    # Оптопара LPD3806 / GTS06: типовий максимум ~100 кГц на канал (5000 rpm @ 600 PPR = 50 кГц)
    sigma_th1_deg = np.degrees(dth1 / np.sqrt(12.0))
    sigma_th2_deg = np.degrees(dth2 / np.sqrt(12.0))

    quant_table = []
    for ts_ms in (0.2, 0.5, 1.0, 2.0, 4.0, 8.0, 16.0, 32.0):
        ts = ts_ms / 1000.0
        # 1-tick finite diff std: sqrt(2) * (delta / sqrt(12)) / Ts = delta / (Ts * sqrt(6))
        sw1 = dth1 / (ts * np.sqrt(6.0))
        sw2 = dth2 / (ts * np.sqrt(6.0))
        # З оцінювачем (експоненційна смуга alpha, beta/Ts) для фіксованого alpha=0.27 або адапт.:
        alpha_ad = float(np.clip(1.0 - np.exp(-157.0 * ts), 0.27, 0.85))
        beta_ad = 0.55 * alpha_ad**2 / (2.0 - alpha_ad)
        quant_table.append({
            "ts_ms": ts_ms,
            "fs_hz": round(1000.0 / ts_ms, 1),
            "sigma_w1_fd_rads": round(float(sw1), 4),
            "sigma_w2_fd_rads": round(float(sw2), 4),
            "obs_gain_fixed_beta_dt": round(float(HW["EST_BETA"]) / ts, 2),
            "obs_gain_adapt_beta_dt": round(beta_ad / ts, 2),
        })

    # Статистика інтервалів між тіками на реальних логах балансу (t ∈ [5.5, 12.5] с, 250 Гц)
    log_files = [
        ("up-up", SYSID_DIR / "dp_swing_20261209_113000.npz"),
        ("up-down", SYSID_DIR / "dp_swing_20261209_113401.npz"),
        ("down-up", SYSID_DIR / "dp_swing_20261206_183419.npz"),
    ]
    live_tick_stats = {}
    steps_per_m = float(HW["STEPS_PER_METER"])
    for mode, path in log_files:
        if not path.exists():
            continue
        d = np.load(path, allow_pickle=True)
        dt = float(d["dt"])
        t = np.arange(len(d["x"])) * dt
        m = (t >= 5.5) & (t <= 12.5)
        dt1 = np.abs(np.diff(d["ticks1"][m]))
        dt2 = np.abs(np.diff(d["ticks2"][m]))
        v = np.abs(d["v"][m][1:])
        w1 = dt1 * dth1 / dt
        wb = dt2 * dth2 / dt
        f_step = v * steps_per_m
        mean_w1 = max(float(w1.mean()), 1e-6)
        mean_wb = max(float(wb.mean()), 1e-6)
        dt_tick1_ms = 1000.0 * dth1 / mean_w1
        dt_tick2_ms = 1000.0 * dth2 / mean_wb
        live_tick_stats[mode] = {
            "file": path.name,
            "w1_rms_rads": round(float(np.sqrt(np.mean(w1**2))), 3),
            "w1_p95_rads": round(float(np.percentile(w1, 95)), 3),
            "w1_max_rads": round(float(w1.max()), 3),
            "wb_rms_rads": round(float(np.sqrt(np.mean(wb**2))), 3),
            "wb_p95_rads": round(float(np.percentile(wb, 95)), 3),
            "wb_max_rads": round(float(wb.max()), 3),
            "mean_dt_tick1_ms": round(dt_tick1_ms, 2),
            "mean_dt_tick2_ms": round(dt_tick2_ms, 2),
            "zero_tick_4ms_pct_1": round(100.0 * float(np.mean(dt1 == 0)), 1),
            "zero_tick_4ms_pct_2": round(100.0 * float(np.mean(dt2 == 0)), 1),
            "est_zero_tick_2ms_pct_1": round(100.0 * float(np.mean(np.exp(-w1 * 0.002 / dth1))), 1),
            "est_zero_tick_2ms_pct_2": round(100.0 * float(np.mean(np.exp(-wb * 0.002 / dth2))), 1),
            "v_rms_mps": round(float(np.sqrt(np.mean(v**2))), 3),
            "v_max_mps": round(float(v.max()), 3),
            "f_step_rms_hz": round(float(np.sqrt(np.mean(f_step**2))), 1),
            "f_step_max_hz": round(float(f_step.max()), 1),
            "zero_v_pct": round(100.0 * float(np.mean(f_step < float(HW["MIN_STEP_FREQ"]))), 1),
        }

    # Верифікація τ_act безпосередньо на SysID-записі dp_sysid_20261204_143659.npz
    sysid_path = SYSID_DIR / "dp_sysid_20261204_143659.npz"
    tau_sweep = []
    if sysid_path.exists():
        sd = np.load(sysid_path, allow_pickle=True)
        trials = sd["trials"].item()
        for tau_ms in np.arange(0.0, 12.5, 0.5):
            pt = P.DPParams(**{**p.__dict__, "tau_act": tau_ms / 1000.0})
            pvec = pt.plant_vector()
            errs = []
            for k in (1, 2, 3):
                tr = trials[k]
                dt_s = float(tr["dt"])
                th1_m = np.pi + tr["ticks1"] * dth1
                th2_m = th1_m + tr["ticks2"] * dth2
                w10 = float(np.mean(np.diff(th1_m[:3])) / dt_s)
                w20 = float(np.mean(np.diff(th2_m[:3])) / dt_s)
                o1, o2 = cl.simulate_open_loop(pvec, [th1_m[0], th2_m[0], w10, w20], dt_s, tr["v"])
                errs.append(np.sqrt(np.mean(np.degrees(o1 - th1_m)**2 + np.degrees(o2 - th2_m)**2)))
            tau_sweep.append({"tau_ms": float(tau_ms), "rms_combined_deg": round(float(np.mean(errs)), 4)})

    # Привід і кроковик
    min_step_hz = float(HW["MIN_STEP_FREQ"])
    max_step_hz = float(HW["MAX_STEP_FREQ_HZ"])
    v_deadband = min_step_hz / steps_per_m
    v_step_max = max_step_hz / steps_per_m

    # Власні моди й полюси LQR на 500 Гц
    w_slow, w_fast = P.mode_freqs(p)
    plant_modes = {}
    for mode in MODES:
        s1, s2 = P.MODE_SIGNS[mode]
        A, _ = P.linear_mode(p, s1, s2, with_integral=False)
        Ai, Bi = P.linear_mode(p, s1, s2, with_integral=True)
        ol = np.linalg.eigvals(A)
        pos = sorted([float(z.real) for z in ol if z.real > 1e-6], reverse=True)
        K500 = P.balance_gains_mode(p, mode, dt=0.002)
        Ad, Bd, *_ = cont2discrete((Ai, Bi, np.eye(7), np.zeros((7, 1))), 0.002)
        cl_z = np.linalg.eigvals(Ad - Bd @ K500.reshape(1, -1))
        cl_s = np.log(cl_z.astype(complex)) / 0.002
        s_max = float(np.max(np.abs(cl_s)))
        f_bw = s_max / (2.0 * np.pi)
        damp = [float(-z.real / abs(z)) for z in cl_s if abs(z) > 1e-6]
        plant_modes[mode] = {
            "unstable_poles_rad_s": [round(x, 4) for x in pos],
            "unstable_tau_ms": [round(1000.0 / x, 2) for x in pos],
            "cl_500hz_s_max_rad_s": round(s_max, 3),
            "cl_500hz_f_bw_hz": round(f_bw, 3),
            "cl_500hz_slowest_re": round(float(np.max(cl_s.real)), 4),
            "cl_500hz_zeta_min": round(min(damp), 4),
            "fs_over_fbw_at_500hz": round(500.0 / f_bw, 1),
            "franklin_powell_min_fs_20x_hz": round(20.0 * f_bw, 1),
            "nyquist_min_fs_2x_hz": round(2.0 * f_bw, 2),
        }

    return {
        "encoders": {
            "enc1_cpr": int(cpr1),
            "enc1_deg_per_tick": round(np.degrees(dth1), 4),
            "enc1_sigma_th_deg": round(float(sigma_th1_deg), 5),
            "enc1_glitch_ns": int(g1_ns),
            "enc1_fmax_ch_khz_glitch": round(f1_ch_max / 1000.0, 2),
            "enc1_wmax_glitch_rads": round(float(w1_glitch_max), 1),
            "enc2_cpr": int(cpr2),
            "enc2_deg_per_tick": round(np.degrees(dth2), 4),
            "enc2_sigma_th_deg": round(float(sigma_th2_deg), 5),
            "enc2_glitch_ns": int(g2_ns),
            "enc2_fmax_ch_khz_glitch": round(f2_ch_max / 1000.0, 2),
            "enc2_wmax_glitch_rads": round(float(w2_glitch_max), 1),
        },
        "quant_noise_vs_ts": quant_table,
        "live_tick_stats": live_tick_stats,
        "actuator": {
            "steps_per_m": steps_per_m,
            "dx_um": round(1e6 / steps_per_m, 2),
            "min_step_hz": min_step_hz,
            "v_deadband_mm_s": round(v_deadband * 1000.0, 3),
            "ledc_min_hw_hz": 20,
            "ledc_max_period_ms": 50.0,
            "max_step_hz": max_step_hz,
            "min_step_period_us": round(1e6 / max_step_hz, 2),
            "v_step_max_mps": round(v_step_max, 3),
            "v_bal_limit_mps": float(HW["BALANCE_MAX_VELOCITY"]),
            "dir_setup_us": 5,
            "tau_act_ms": round(p.tau_act * 1000.0, 4),
            "tau_act_bw_hz": round(1.0 / (2.0 * np.pi * p.tau_act), 2),
            "kappa": round(p.kappa, 5),
            "tau_act_sysid_sweep": tau_sweep,
        },
        "pendulum_bottom_modes": {
            "f1_hz": round(w_slow / (2.0 * np.pi), 4),
            "T1_s": round(2.0 * np.pi / w_slow, 4),
            "f2_hz": round(w_fast / (2.0 * np.pi), 4),
            "T2_s": round(2.0 * np.pi / w_fast, 4),
        },
        "plant_modes": plant_modes,
    }


# -----------------------------------------------------------------------------
# 2. Теоретичні лінійні дискретні межі T1–T4
# -----------------------------------------------------------------------------
def _linear_matrices(p: P.DPParams, mode: str):
    s1, s2 = P.MODE_SIGNS[mode]
    Ai, Bi = P.linear_mode(p, s1, s2, with_integral=True)
    A6, B6 = P.linear_mode(p, s1, s2, with_integral=False)
    # 8-станова модель з v_cmd + затримкою tau_act: z = [x, th1, th2, v_act, w1, w2, x_int, v_cmd]
    A8 = np.zeros((8, 8))
    A8[:7, :7] = Ai
    A8[:7, 3] -= Bi[:, 0] / p.tau_act
    A8[:7, 7] += Bi[:, 0] / p.tau_act
    # 9-станова з 1 тактом обчислювальної затримки: z9 = [z8, a_prev]
    A9 = np.zeros((9, 9))
    A9[:8, :8] = A8
    return Ai, Bi, A6, B6, A8, A9


def _observer_gains(ts: float, obs_mode: int) -> tuple[float, float]:
    if obs_mode == 0:
        return float(HW["EST_ALPHA"]), float(HW["EST_BETA"])
    alpha = float(np.clip(1.0 - np.exp(-157.0 * ts), float(HW["EST_ALPHA"]), 0.85))
    beta = 0.55 * alpha * alpha / (2.0 - alpha)
    return alpha, beta


def _t4_closed_loop_rho(p: P.DPParams, A8: np.ndarray, A6: np.ndarray, B6: np.ndarray,
                        K: np.ndarray, ts: float, obs_mode: int) -> float:
    """
    Exact linear 12-state closed-loop with plant (8 states) + alpha-beta observer (4 error states):
      plant state z8 = [x, th1, th2, v_act, w1, w2, x_int, v_cmd]
      obs state   eh = [e_th1, e_th2, e_w1, e_w2] (replaces states 1,2,4,5 in feedback)
      On each Ts step:
        1) Sensor m = [th1, th2], observer prediction p = expm(A6*Ts) ... wait: in firmware,
           during step [k, k+1], observer predicts from eh_k using HELD v_cmd_k!
           Wait: at start of step k, controller uses (eh_k updated at t_k) -> computes a_cmd_k ->
           v_cmd^+ = v_cmd_k + Ts * a_cmd_k -> holds v_cmd^+ over Ts.
        Let's track state immediately BEFORE sample-k update: [z8(k), eh_pred_at_k]?
        Cleaner: track y = [z8_post_meas(k), e_th1, e_th2, e_w1, e_w2] where z8 is before v_cmd update:
        At time k:
          m_k = [th1(k), th2(k)] = [z8[1], z8[2]]
          # Prediction was done over prev interval with prev v_cmd? Wait: at start of step k,
          # observer runs alpha-beta update on PREVIOUS prediction p_k vs m_k!
          # Wait: even cleaner: track pre-update [z8(k), p_th1(k), p_th2(k), p_w1(k), p_w2(k)] (12 states):
          - residual r = m(k) - p(k)
          - eh_k = p(k) + [alpha*r; (beta/Ts)*r]
          - ctrl state s_k = [x_k, eh_th1, eh_th2, v_cmd_k, eh_w1, eh_w2, x_int_k + x_k*Ts]
            (Wait: in dp_controller.c, x_int_new = x_int + x*Ts is used at step k)
          - a_cmd_k = -K @ s_k
          - plant over Ts: z8(k+1) = M8 @ (z8(k) + e_vcmd * Ts * a_cmd_k + e_xint_not_yet)
            Note: in A8 continuous dynamics, dot(x_int) = x(t), which matches x_int += x*Ts cleanly (keep Ad exact on x_int and use s[6]=x_int+x*Ts)!
          - observer prediction over Ts (using exact linear dynamics of (z6 with held v_cmd^+ -> v_act)):
            In dp_controller.c, observer ALSO integrates v_act(t) using v_cmd^+! Let's include its own tracked v_act_est? Wait: in linear regime v_act_est tracks v_act identically after 1 ms!
            So observer prediction is [th1, th2, w1, w2] evolving from (x_k? unused, eh_th, v_act(k), eh_w, v_cmd^+) via M8!
    """
    alpha, beta = _observer_gains(ts, obs_mode)
    M8 = scipy.linalg.expm(A8 * ts)
    # Linear map for one step on 12-state y = [z8 (8), p_obs (4)]
    # Helper: given y as a 12-vector, compute y_next via linear operator columns
    n = 12
    Acl = np.zeros((n, n))
    # Indices in z8: 0:x, 1:th1, 2:th2, 3:v_act, 4:w1, 5:w2, 6:x_int, 7:v_cmd
    # Indices in p_obs: 8:p_th1, 9:p_th2, 10:p_w1, 11:p_w2
    obs_idx = [1, 2, 4, 5]
    for col in range(n):
        y = np.zeros(n)
        y[col] = 1.0
        z8 = y[:8].copy()
        p4 = y[8:].copy()
        r1 = z8[1] - p4[0]
        r2 = z8[2] - p4[1]
        eh_th1 = p4[0] + alpha * r1
        eh_th2 = p4[1] + alpha * r2
        eh_w1 = p4[2] + (beta / ts) * r1
        eh_w2 = p4[3] + (beta / ts) * r2
        s = np.array([z8[0], eh_th1, eh_th2, z8[7], eh_w1, eh_w2, z8[6] + z8[0] * ts])
        a_cmd = float(-K @ s)
        z8_pre = z8.copy()
        z8_pre[7] += ts * a_cmd
        z8_next = M8 @ z8_pre
        # Observer predicts from [0, eh_th1, eh_th2, z8[3], eh_w1, eh_w2, 0, z8_pre[7]] over ts
        zo_pre = np.array([0.0, eh_th1, eh_th2, z8[3], eh_w1, eh_w2, 0.0, z8_pre[7]])
        zo_next = M8 @ zo_pre
        p4_next = zo_next[obs_idx]
        Acl[:8, col] = z8_next
        Acl[8:, col] = p4_next
    return float(np.max(np.abs(np.linalg.eigvals(Acl))))


def analyze_linear_upper_bounds(p: P.DPParams) -> dict:
    ts_grid = np.arange(0.5, 160.5, 0.5)
    out = {}
    for mode in MODES:
        Ai, Bi, A6, B6, A8, _ = _linear_matrices(p, mode)
        K500 = P.balance_gains_mode(p, mode, dt=0.002)
        e8 = np.zeros((8, 1)); e8[7, 0] = 1.0
        C_fb = np.zeros((7, 8))
        C_fb[0, 0] = C_fb[1, 1] = C_fb[2, 2] = C_fb[3, 7] = C_fb[4, 4] = C_fb[5, 5] = C_fb[6, 6] = 1.0

        # Also prebuild exact 9-state matrix for T3 (1-sample compute delay: u applied at start of NEXT Ts)
        curves = {"t1_ideal_fixed": [], "t1_ideal_dare": [],
                  "t2_fw_fixed": [], "t2_fw_dare": [],
                  "t3_delay_fixed": [], "t3_delay_dare": [],
                  "t4_obs_fixed": [], "t4_obs_adapt_dare": []}
        tmax = {k: None for k in curves}

        for ts_ms in ts_grid:
            ts = float(ts_ms) / 1000.0
            Kd = P.balance_gains_mode(p, mode, dt=ts)

            # T1: 7-state accel-ZOH
            Ad, Bd, *_ = cont2discrete((Ai, Bi, np.eye(7), np.zeros((7, 1))), ts)
            r_t1_f = float(np.max(np.abs(np.linalg.eigvals(Ad - Bd @ K500.reshape(1, -1)))))
            r_t1_d = float(np.max(np.abs(np.linalg.eigvals(Ad - Bd @ Kd.reshape(1, -1)))))

            # T2: 8-state firmware v-ZOH + tau_act
            M8 = scipy.linalg.expm(A8 * ts)
            B8 = M8 @ (e8 * ts)
            r_t2_f = float(np.max(np.abs(np.linalg.eigvals(M8 - B8 @ (K500.reshape(1, -1) @ C_fb)))))
            r_t2_d = float(np.max(np.abs(np.linalg.eigvals(M8 - B8 @ (Kd.reshape(1, -1) @ C_fb)))))

            # T3: 9-state [z8, a_prev] — at k, v_cmd += Ts*a_prev; next a_prev = -K * C_fb z8
            M9 = np.zeros((9, 9))
            M9[:8, :8] = M8
            M9[:8, 8:9] = B8
            K9_f = np.zeros((1, 9)); K9_f[0, :8] = -K500 @ C_fb
            K9_d = np.zeros((1, 9)); K9_d[0, :8] = -Kd @ C_fb
            E9 = np.zeros((9, 1)); E9[8, 0] = 1.0
            r_t3_f = float(np.max(np.abs(np.linalg.eigvals(M9 + E9 @ K9_f))))
            r_t3_d = float(np.max(np.abs(np.linalg.eigvals(M9 + E9 @ K9_d))))

            # T4: 12-state plant + observer
            r_t4_f = _t4_closed_loop_rho(p, A8, A6, B6, K500, ts, obs_mode=0)
            r_t4_d = _t4_closed_loop_rho(p, A8, A6, B6, Kd, ts, obs_mode=1)

            vals = {
                "t1_ideal_fixed": r_t1_f, "t1_ideal_dare": r_t1_d,
                "t2_fw_fixed": r_t2_f, "t2_fw_dare": r_t2_d,
                "t3_delay_fixed": r_t3_f, "t3_delay_dare": r_t3_d,
                "t4_obs_fixed": r_t4_f, "t4_obs_adapt_dare": r_t4_d,
            }
            for k, rho in vals.items():
                if ts_ms in (2.0, 4.0, 6.0, 8.0, 10.0, 12.0, 16.0, 20.0, 24.0, 30.0, 40.0, 50.0, 60.0, 70.0, 80.0, 100.0, 120.0):
                    curves[k].append({"ts_ms": float(ts_ms), "rho": round(rho, 4)})
                if tmax[k] is None and rho >= 1.0:
                    tmax[k] = round(float(ts_ms - 0.5), 1)
        for k in tmax:
            if tmax[k] is None:
                tmax[k] = float(ts_grid[-1])
        out[mode] = {"tmax_ms": tmax, "rho_samples": curves}
    return out


# -----------------------------------------------------------------------------
# 3. Нелінійна SIL-симуляція на точному C-стенді (cl.Plant)
# -----------------------------------------------------------------------------
def simulate_nonlinear(p_plant: P.DPParams, p_model: P.DPParams, mode: str, ts_ms: float,
                       resyn: bool = False, with_obs: bool = True, obs_mode: int = 1,
                       th1_0_deg: float = 2.0, th2_0_deg: float = 2.0,
                       dur: float = 12.0, backlash_m: float = 0.0, enc1_off_ticks: int = 0,
                       kick_t: float = None, kick_dw1: float = 0.0) -> dict:
    ts = ts_ms / 1000.0
    s1, s2 = P.MODE_SIGNS[mode]
    th1_eq = 0.0 if s1 > 0 else np.pi
    th2_eq = 0.0 if s2 > 0 else np.pi
    fall1, fall2 = FALL_THRESH[mode]
    dth1 = 2.0 * np.pi / float(HW["ENC1_CPR"])
    dth2 = 2.0 * np.pi / float(HW["ENC2_CPR"])
    enc2_dir = int(HW["ENC2_DIR"])
    steps_per_m = float(HW["STEPS_PER_METER"])
    min_step_hz = float(HW["MIN_STEP_FREQ"])
    max_a = float(HW["MAX_CART_ACCEL"])
    max_v = float(HW["BALANCE_MAX_VELOCITY"])
    x_limit = float(HW["X_SOFT_LIMIT_M"]) - 0.005

    K = P.balance_gains_mode(p_model, mode, dt=ts if resyn else 0.002)
    pl = cl.Plant(p_plant)
    d1_0, d2_0 = np.radians(th1_0_deg), np.radians(th2_0_deg)
    pl.reset(0.0, th1_eq + d1_0, th2_eq + d2_0, 0.0, 0.0, 0, 0)
    if backlash_m > 0.0:
        pl.set_backlash(backlash_m)

    e_th1, e_th2, e_w1, e_w2 = th1_eq + d1_0, th2_eq + d2_0, 0.0, 0.0
    e_b1, e_b2 = 0.0, 0.0
    v_cmd, v_act_est, x_int = 0.0, 0.0, 0.0

    if obs_mode == 0:
        alpha, beta, gamma = float(HW["EST_ALPHA"]), float(HW["EST_BETA"]), float(HW["EST_GAMMA"])
    else:
        alpha = float(np.clip(1.0 - np.exp(-157.0 * ts), float(HW["EST_ALPHA"]), 0.85))
        beta = 0.55 * alpha * alpha / (2.0 - alpha)
        gamma = float(HW["EST_GAMMA"]) * (ts / 0.002)

    n_sub = max(1, int(round(ts / 0.002))) if with_obs else 1
    hh = ts / n_sub
    al_act = 1.0 - np.exp(-hh / p_model.tau_act)

    n_steps = int(round(dur / ts))
    xs, e1s, e2s, acmds = [], [], [], []
    kicked = False
    for k in range(n_steps):
        t_now = k * ts
        if kick_t is not None and not kicked and t_now >= kick_t:
            pl.kick(kick_dw1, 0.0)
            kicked = True
        g = pl.get()
        d1_true = wrap_pi(g["th1"] - th1_eq)
        d2_true = wrap_pi(g["th2"] - th2_eq)
        if abs(g["x"]) > x_limit or abs(d1_true) > fall1 or abs(d2_true) > fall2:
            return {"ok": False, "t_hold": round(t_now, 3)}

        if with_obs:
            p1, p2, pw1, pw2 = e_th1, e_th2, e_w1, e_w2
            va = v_act_est
            v_eff = 0.0 if abs(v_cmd) * steps_per_m < min_step_hz else v_cmd
            for _ in range(n_sub):
                va_n = va + al_act * (v_eff - va)
                a_a = (va_n - va) / hh
                va = va_n
                a1, a2 = P.dp_acc(p_model, p1, p2, pw1, pw2, a_a)
                p1 += pw1 * hh + 0.5 * (a1 + e_b1) * hh * hh
                p2 += pw2 * hh + 0.5 * (a2 + e_b2) * hh * hh
                pw1 += (a1 + e_b1) * hh
                pw2 += (a2 + e_b2) * hh
            v_act_est = va
            m1 = np.pi + (g["ticks1"] + enc1_off_ticks) * dth1
            m2 = m1 + enc2_dir * g["ticks2"] * dth2
            r1 = wrap_pi(m1 - p1)
            r2 = wrap_pi(m2 - p2)
            e_th1 = p1 + alpha * r1
            e_w1 = pw1 + (beta / ts) * r1
            e_th2 = p2 + alpha * r2
            e_w2 = pw2 + (beta / ts) * r2
            e_b1 = float(np.clip(e_b1 + (gamma / (ts * ts)) * r1, -20.0, 20.0))
            e_b2 = float(np.clip(e_b2 + (gamma / (ts * ts)) * r2, -20.0, 20.0))
            d1_fb, d2_fb = wrap_pi(e_th1 - th1_eq), wrap_pi(e_th2 - th2_eq)
            x_int = float(np.clip(x_int + g["x_meas"] * ts, -float(HW["BALANCE_I_CLAMP"]), float(HW["BALANCE_I_CLAMP"])))
            st = np.array([g["x_meas"], d1_fb, d2_fb, v_cmd, e_w1, e_w2, x_int])
        else:
            x_int = float(np.clip(x_int + g["x"] * ts, -float(HW["BALANCE_I_CLAMP"]), float(HW["BALANCE_I_CLAMP"])))
            st = np.array([g["x"], d1_true, d2_true, g["v"], g["w1"], g["w2"], x_int])

        a_cmd = float(np.clip(-K @ st, -max_a, max_a))
        v_cmd = float(np.clip(v_cmd + a_cmd * ts, -max_v, max_v))
        pl.step(v_cmd, 0, ts)
        xs.append(g["x"])
        e1s.append(np.degrees(d1_true))
        e2s.append(np.degrees(d2_true))
        acmds.append(a_cmd)

    # Сталість на другій половині (або всюди)
    xs_a, e1_a, e2_a, a_a = map(np.array, (xs, e1s, e2s, acmds))
    return {
        "ok": True,
        "t_hold": float(dur),
        "rms_x_mm": round(float(np.sqrt(np.mean(xs_a**2)) * 1000.0), 2),
        "max_x_mm": round(float(np.max(np.abs(xs_a)) * 1000.0), 2),
        "rms_th1_deg": round(float(np.sqrt(np.mean(e1_a**2))), 3),
        "rms_th2_deg": round(float(np.sqrt(np.mean(e2_a**2))), 3),
        "rms_a_mps2": round(float(np.sqrt(np.mean(a_a**2))), 3),
        "sat_a_pct": round(100.0 * float(np.mean(np.abs(a_a) >= max_a - 1e-3)), 2),
    }


def find_tmax_sim(p_plant, p_model, mode, **kw) -> dict:
    tmax = 0
    rows = []
    for ms in range(2, 132, 2):
        res = simulate_nonlinear(p_plant, p_model, mode, float(ms), **kw)
        rows.append({"ts_ms": ms, **res})
        if res["ok"]:
            tmax = ms
        else:
            # Перевіримо точність до 1 мс на межі
            if ms > 2:
                r_mid = simulate_nonlinear(p_plant, p_model, mode, float(ms - 1), **kw)
                if r_mid["ok"]:
                    tmax = ms - 1
            break
    return {"tmax_ms": tmax, "fmin_hz": round(1000.0 / max(tmax, 1), 2), "trace": rows}


def analyze_nonlinear_sil(p: P.DPParams) -> dict:
    p_stress = P.DPParams(**{**p.__dict__, "G1": p.G1 * 1.05, "J1": p.J1 * 0.95})
    configs = {
        "S1_exact_fixed_K500": (p, dict(resyn=False, with_obs=False, obs_mode=0)),
        "S2_exact_DARE_K": (p, dict(resyn=True, with_obs=False, obs_mode=0)),
        "S3_enc_obs_fixed": (p, dict(resyn=False, with_obs=True, obs_mode=0)),
        "S4_enc_obs_adapt_K500": (p, dict(resyn=False, with_obs=True, obs_mode=1)),
        "S5_enc_obs_adapt_DARE": (p, dict(resyn=True, with_obs=True, obs_mode=1)),
        "S5_stress_real_bench": (p_stress, dict(resyn=True, with_obs=True, obs_mode=1,
                                                backlash_m=0.0003, enc1_off_ticks=9,
                                                kick_t=3.0, kick_dw1=0.25)),
    }
    tmax_table = {}
    for mode in MODES:
        tmax_table[mode] = {}
        for cname, (pp, kw) in configs.items():
            res = find_tmax_sim(pp, p, mode, **kw)
            tmax_table[mode][cname] = {
                "tmax_ms": res["tmax_ms"],
                "fmin_hz": res["fmin_hz"],
            }

    # Детальна сітка якості (нижня та середня межа) для ↑↑
    lower_grid = {}
    for cname, resyn, om in [("S3_obs_fixed_K500", False, 0), ("S5_obs_adapt_DARE", True, 1)]:
        rows = []
        for ts_ms in (0.5, 1.0, 2.0, 4.0, 6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 18.0, 20.0, 25.0, 30.0, 40.0, 50.0, 60.0):
            r = simulate_nonlinear(p, p, "up-up", ts_ms, resyn=resyn, with_obs=True, obs_mode=om, th1_0_deg=2.0, th2_0_deg=2.0)
            rows.append({"ts_ms": ts_ms, "fs_hz": round(1000.0 / ts_ms, 1), **r})
        lower_grid[cname] = rows

    # Область притягання (ROA) для ↑↑ при збільшенні Ts (S5_obs_adapt_DARE vs S3_obs_fixed_K500)
    roa = []
    for ts_ms in (2, 4, 8, 12, 16, 20, 25, 30, 35, 40, 45, 50, 55, 60):
        entry = {"ts_ms": ts_ms}
        for tag, resyn, om in [("S5_adapt_DARE", True, 1), ("S3_fixed", False, 0)]:
            # max синхронний кут (theta1 = theta2)
            max_syn = 0.0
            for th in np.arange(0.5, 10.5, 0.5):
                r = simulate_nonlinear(p, p, "up-up", float(ts_ms), resyn=resyn, with_obs=True, obs_mode=om,
                                       th1_0_deg=float(th), th2_0_deg=float(th), dur=8.0)
                if r["ok"]:
                    max_syn = float(th)
                else:
                    break
            # max протифазний кут (theta1 = -theta2)
            max_anti = 0.0
            for th in np.arange(0.25, 6.25, 0.25):
                r = simulate_nonlinear(p, p, "up-up", float(ts_ms), resyn=resyn, with_obs=True, obs_mode=om,
                                       th1_0_deg=float(th), th2_0_deg=-float(th), dur=8.0)
                if r["ok"]:
                    max_anti = float(th)
                else:
                    break
            # max поштовх dw1 з рівноваги
            max_kick = 0.0
            for dw in np.arange(0.1, 2.5, 0.1):
                r = simulate_nonlinear(p, p, "up-up", float(ts_ms), resyn=resyn, with_obs=True, obs_mode=om,
                                       th1_0_deg=0.0, th2_0_deg=0.0, kick_t=1.0, kick_dw1=float(dw), dur=8.0)
                if r["ok"]:
                    max_kick = round(float(dw), 2)
                else:
                    break
            entry[tag] = {"th_inphase_deg": max_syn, "th_antiphase_deg": max_anti, "kick_dw1_rads": max_kick}
        roa.append(entry)

    return {
        "tmax_by_mode": tmax_table,
        "up_up_sweep_metrics": lower_grid,
        "up_up_roa_vs_ts": roa,
    }


def main() -> int:
    p = P.load_params()
    lower = analyze_lower_bound(p)
    linear = analyze_linear_upper_bounds(p)
    sil = analyze_nonlinear_sil(p)

    results = {"lower_bound": lower, "linear_upper": linear, "nonlinear_sil": sil}
    SYSID_DIR.mkdir(exist_ok=True)
    OUT_JSON.write_text(json.dumps(results, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")

    print("=== 1. НИЖНЯ МЕЖА: ЕНКОДЕРИ ТА ПРИВІД ===")
    enc = lower["encoders"]
    act = lower["actuator"]
    print(f"  ENC1 (LPD3806 600PPR×4): {enc['enc1_cpr']} CPR ({enc['enc1_deg_per_tick']}°/тік, σ_θ={enc['enc1_sigma_th_deg']}°), glitch {enc['enc1_glitch_ns']} нс → f_ch={enc['enc1_fmax_ch_khz_glitch']} кГц, ω1_max={enc['enc1_wmax_glitch_rads']} рад/с")
    print(f"  ENC2 (GTS06 2000PPR×4):  {enc['enc2_cpr']} CPR ({enc['enc2_deg_per_tick']}°/тік, σ_θ={enc['enc2_sigma_th_deg']}°), glitch {enc['enc2_glitch_ns']} нс → f_ch={enc['enc2_fmax_ch_khz_glitch']} кГц, ωrel_max={enc['enc2_wmax_glitch_rads']} рад/с")
    print(f"  Привід (TB6560 1/2): {act['steps_per_m']:.2f} крок/м ({act['dx_um']} мкм), τ_act={act['tau_act_ms']} мс (f_bw={act['tau_act_bw_hz']} Гц), мертва зона {act['v_deadband_mm_s']} мм/с ({act['ledc_max_period_ms']} мс LEDC), f_step_max={act['max_step_hz']:.0f} Гц")
    print("\n  Реальна статистика тіків у живому балансі:")
    for m, s in lower["live_tick_stats"].items():
        print(f"    {m:7s}: Δt_tick1={s['mean_dt_tick1_ms']}мс (0-тік@4мс={s['zero_tick_4ms_pct_1']}%, @2мс~{s['est_zero_tick_2ms_pct_1']}%), Δt_tick2={s['mean_dt_tick2_ms']}мс (0-тік@4мс={s['zero_tick_4ms_pct_2']}%, @2мс~{s['est_zero_tick_2ms_pct_2']}%), f_step={s['f_step_rms_hz']}/{s['f_step_max_hz']} Гц")

    print("\n=== 2. ТЕОРЕТИЧНІ МЕЖІ (ЛІНІЙНІ МОДЕЛІ T1–T4) ===")
    for m in MODES:
        pm = lower["plant_modes"][m]
        tm = linear[m]["tmax_ms"]
        print(f"  {m:7s} (τ_p={pm['unstable_tau_ms']} мс, f_bw={pm['cl_500hz_f_bw_hz']} Гц):")
        print(f"    T1 ідеал ZOH     : fixed K={tm['t1_ideal_fixed']:5.1f} мс | DARE K={tm['t1_ideal_dare']:5.1f} мс")
        print(f"    T2 v-ZOH+τ_act   : fixed K={tm['t2_fw_fixed']:5.1f} мс | DARE K={tm['t2_fw_dare']:5.1f} мс")
        print(f"    T3 +1 такт затр. : fixed K={tm['t3_delay_fixed']:5.1f} мс | DARE K={tm['t3_delay_dare']:5.1f} мс")
        print(f"    T4 +оцінювач     : fixed+fix={tm['t4_obs_fixed']:4.1f} мс | adapt+DARE={tm['t4_obs_adapt_dare']:5.1f} мс")

    print("\n=== 3. НЕЛІНІЙНА SIL-СИМУЛЯЦІЯ (dp_plant_sim.c, T_max, θ0=2°) ===")
    for m in MODES:
        tt = sil["tmax_by_mode"][m]
        print(f"  {m:7s}: S1={tt['S1_exact_fixed_K500']['tmax_ms']}мс | S2={tt['S2_exact_DARE_K']['tmax_ms']}мс | S3(штат)={tt['S3_enc_obs_fixed']['tmax_ms']}мс ({tt['S3_enc_obs_fixed']['fmin_hz']}Гц) | S4={tt['S4_enc_obs_adapt_K500']['tmax_ms']}мс | S5(DARE)={tt['S5_enc_obs_adapt_DARE']['tmax_ms']}мс ({tt['S5_enc_obs_adapt_DARE']['fmin_hz']}Гц) | S5_stress={tt['S5_stress_real_bench']['tmax_ms']}мс")

    print(f"\n✓ Збережено: {OUT_JSON}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
