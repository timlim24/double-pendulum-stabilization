#!/usr/bin/env python3
"""
selftest.py (подвійний маятник)
===============================
Автоматична перевірка ПРОШИВКИ подвійного маятника (того самого C-ядра) у
симуляції стенду. Головна вимога, яку перевіряє КОЖЕН сценарій: ланка 1 ніколи
не перекручує дріт енкодера 2 більше ніж на ±360° (|θ1| ≤ TWIST_LIMIT_RAD).

Сценарій:
  хомінг → гасіння → підняття рукою через лівий бік → захоплення → баланс →
  поштовх → стоп (падіння, гасіння) → ланку розкрутили рукою (захист) →
  підняття рукою через ПРАВИЙ бік (+360°: ловити НЕ можна) → розкручування →
  зсув нулів енкодерів → підйом (якщо траєкторія згенерована) → SysID.
Окремо: стенд увімкнули, коли ланка висіла на −180° (облік хибний) → [F] →
підйом дзеркальною траєкторією.

    python double_pendulum/selftest.py            # усі варіанти моделі
    python double_pendulum/selftest.py --quick    # тільки номінальний
"""

import argparse
import copy
import math
import sys

import numpy as np

try:
    from . import controller_lib as cl
    from .hwconfig import HW
    from .params import load_params
except ImportError:
    import controller_lib as cl
    from hwconfig import HW
    from params import load_params

LIMIT = HW["TWIST_LIMIT_RAD"]
HAS_SWINGUP = None


class Fail(Exception):
    pass


def has_swingup():
    global HAS_SWINGUP
    if HAS_SWINGUP is None:
        txt = (cl.COMMON_DIR / "dp_swingup_trajectory.h").read_text(encoding="utf-8")
        HAS_SWINGUP = "ЗАГЛУШКА" not in txt
    return HAS_SWINGUP


def state(b):
    return b.ctrl.telemetry()["state"]


def run_until(b, cond, timeout, cmd_first=0, label=""):
    cmd = cmd_first
    t_end = b.t + timeout
    while b.t < t_end:
        b.step(cmd)
        cmd = 0
        check_twist(b)
        if cond(b):
            return b.t
    raise Fail(f"таймаут: {label} (стан={cl.state_name(state(b))})")


def run_for(b, T, cmd_first=0):
    cmd = cmd_first
    for _ in range(int(T / cl.CTRL_DT)):
        b.step(cmd)
        cmd = 0
        check_twist(b)


def check_twist(b):
    if b.hand_active:  # ланки веде рука — прошивка за це не відповідає
        b.max_abs_th1 = abs(b.plant.get()["th1"])
        return
    if b.max_abs_th1 > LIMIT:
        raise Fail(f"ПЕРЕКРУТ: |θ1| = {math.degrees(b.max_abs_th1):.0f}° > 360°")


def state_is(*states):
    return lambda b: state(b) in states


def events_since(b, n0, code):
    return [e for e in b.log_events[n0:] if e[1] == code]


def hand_lift(b, via_left):
    th1 = b.plant.get()["th1"]
    tgt = 2 * math.pi * (math.floor(th1 / (2 * math.pi)) if via_left else math.ceil(th1 / (2 * math.pi)))
    d = -math.copysign(math.radians(1.0), tgt) if tgt else math.radians(1.0)  # усередину ±360°
    b.hand_move(tgt + d, tgt + 1.7 * d, 1.6)


def balance_metrics(b, T, m, prefix):
    xs, t1, t2 = [], [], []
    for _ in range(int(T / cl.CTRL_DT)):
        b.step()
        check_twist(b)
        tel = b.ctrl.telemetry()
        if tel["state"] != cl.ST_BALANCING:
            raise Fail(f"{prefix}: впав під час балансу")
        xs.append(b.plant.get()["x"])
        t1.append(tel["th1"])
        t2.append(tel["th2"])
    n = len(xs) // 2
    m[f"{prefix}_x_rms_mm"] = 1000 * float(np.sqrt(np.mean(np.square(xs[n:]))))
    m[f"{prefix}_th1_rms_deg"] = float(np.degrees(np.sqrt(np.mean(np.square(t1[n:])))))
    m[f"{prefix}_th2_rms_deg"] = float(np.degrees(np.sqrt(np.mean(np.square(t2[n:])))))


def swingup(b, m, key):
    t0 = b.t
    run_until(b, state_is(cl.ST_SWINGUP), 25.0, cmd_first=cl.CMD_SWINGUP, label="старт підйому")
    run_until(b, state_is(cl.ST_BALANCING, cl.ST_ZEROING), 15.0, label="підйом")
    if state(b) != cl.ST_BALANCING:
        raise Fail(f"{key}: підйом не вдався: " + b.log_events[-1][2])
    m[f"{key}_s"] = b.t - t0
    balance_metrics(b, 4.0, m, key)
    run_until(b, state_is(cl.ST_ZEROING), 0.1, cmd_first=cl.CMD_ABORT, label="стоп")
    run_until(b, state_is(cl.ST_WAITING), 60.0, label="гасіння після підйому")


def scenario(p_true, verbose=False, sysid=True, swing=True):
    m = {}
    b = cl.Bench(p_true, x0=0.10, th1=math.pi + 0.01, th2=math.pi - 0.02, off1=12345, off2=-4321)
    b.plant.set_backlash(getattr(p_true, "backlash_m", 0.0))

    # 1. Хомінг та заспокоєння
    run_until(b, state_is(cl.ST_WAITING), 45.0, label="хомінг -> очікування")
    if abs(b.plant.get()["x"]) > 0.005:
        raise Fail(f"центр після хомінгу хибний: x_true={b.plant.get()['x']:.4f}")

    # 2. Підняли рукою через лівий бік (θ1: +180° → 0°) → захоплення → баланс
    hand_lift(b, via_left=True)
    run_until(b, state_is(cl.ST_BALANCING), 6.0, label="захоплення після підняття рукою")
    run_for(b, 0.5)
    balance_metrics(b, 5.0, m, "bal")

    # 3. Поштовх ланки 1 під час балансу
    b.plant.kick(0.3, 0.0)
    mx = 0.0
    for _ in range(int(4.0 / cl.CTRL_DT)):
        b.step()
        check_twist(b)
        mx = max(mx, abs(b.plant.get()["x"]))
        if state(b) != cl.ST_BALANCING:
            raise Fail("не втримав поштовх ланки 1 (0.3 рад/с)")
    m["kick_max_x_mm"] = 1000 * mx

    # 4. Стоп → обидві ланки падають → гасіння (дріт не перекрутити!)
    b.max_abs_th1 = abs(b.plant.get()["th1"])
    run_until(b, state_is(cl.ST_ZEROING), 0.1, cmd_first=cl.CMD_ABORT, label="стоп")
    t0 = b.t
    run_until(b, state_is(cl.ST_WAITING), 60.0, label="гасіння після падіння")
    m["fall_zeroing_s"] = b.t - t0
    m["fall_max_th1_deg"] = math.degrees(b.max_abs_th1)

    # 5. Ланку 1 сильно розкрутили рукою (Δω1 = Δω2 = 9 рад/с) → захист від перекруту
    n0 = len(b.log_events)
    b.max_abs_th1 = abs(b.plant.get()["th1"])
    b.plant.kick(9.0, 9.0)
    run_for(b, 0.5)
    run_until(b, state_is(cl.ST_WAITING, cl.ST_BALANCING), 60.0, label="гасіння після розкручування")
    if state(b) == cl.ST_BALANCING:  # ланка сповільнилась біля верху — стенд її підхопив
        m["spin_caught"] = True
        run_until(b, state_is(cl.ST_ZEROING), 0.1, cmd_first=cl.CMD_ABORT, label="стоп")
        run_until(b, state_is(cl.ST_WAITING), 60.0, label="гасіння після стопу")
    m["spin_max_th1_deg"] = math.degrees(b.max_abs_th1)
    m["spin_guard_events"] = len(events_since(b, n0, cl.EV_TWIST_GUARD))
    # Якщо ланка все ж зробила оберт — прошивка має попросити розкрутити і не дати підйом
    if not (abs(abs(b.ctrl.telemetry()["th1"]) - math.pi) < 0.6):
        raise Fail(f"після розкручування ланка висить не на ±180° (θ1={math.degrees(b.ctrl.telemetry()['th1']):.0f}°)")

    # 6. Підняли рукою через "не той" бік: θ1 → ±360° — ловити НЕ можна (дріт на межі)
    n0 = len(b.log_events)
    b.max_abs_th1 = 0.0
    th1_before = b.ctrl.telemetry()["th1"]
    hand_lift(b, via_left=th1_before < 0)  # з +180° — через правий, з −180° — через лівий
    run_for(b, 4.0)
    if events_since(b, n0, cl.EV_CATCH):
        raise Fail("зловив верх при перекруті ±360° (не мав)")
    b.max_abs_th1 = 0.0  # рука сама довела до межі — це не провина прошивки
    # рука опускає ланки назад тим самим шляхом (розкручує)
    b.hand_move(th1_before, th1_before + 0.01, 1.5, hold=0.0)
    run_until(b, state_is(cl.ST_WAITING), 60.0, label="очікування після опускання")
    if b.ctrl.telemetry()["twist_fault"]:
        raise Fail("ознака перекруту не скинулась після розкручування")

    # 7. Збитий нуль енкодерів (ланки "перескочили" тіки): автокорекція, обертів не губимо
    pl = b.plant.get()
    b.plant.reset(pl["x"], pl["th1"], pl["th2"], 0.0, 0.0, 12345 + 25, -4321 - 160)
    b.plant.set_backlash(getattr(p_true, "backlash_m", 0.0))
    b.plant.set_measured_x(b.ctrl.telemetry()["x"])
    t0 = b.t
    run_until(b, lambda bb: any(e[1] == cl.EV_ZERO_CORRECTED for e in bb.log_events[-3:]), 15.0,
              label="автокорекція нулів")
    run_until(b, state_is(cl.ST_WAITING), 25.0, label="очікування після корекції нулів")
    m["zero_fix_s"] = b.t - t0
    tel = b.ctrl.telemetry()
    if abs(tel["phi1"]) > math.radians(0.5) or abs(tel["phi2"]) > math.radians(0.5):
        raise Fail("нулі скориговано неточно")
    if abs(tel["th1"] - b.plant.get()["th1"]) > 0.05:
        raise Fail("автокорекція нуля загубила оберти ланки 1 (облік перекруту)")

    # 8. Підйом за траєкторією
    if swing and has_swingup():
        b.max_abs_th1 = 0.0
        swingup(b, m, "swingup")
        m["swingup_max_th1_deg"] = math.degrees(b.max_abs_th1)

    # 9. Стопери ніколи не торкались
    stoppers = [e for e in b.log_events if e[1] == cl.EV_STOPPER]
    if stoppers:
        raise Fail(f"торкання стопера: {stoppers[0][2]}")

    # 10. SysID
    if sysid:
        run_until(b, lambda bb: any(e[1] == cl.EV_SYSID_ALL_DONE for e in bb.log_events), 200.0,
                  cmd_first=cl.CMD_SYSID, label="SysID")
        m["sysid_samples"] = {k: len(v) for k, v in b.sysid.items()}
        m["sysid_max_x_mm"] = 1000 * max(abs(s[1]) for v in b.sysid.values() for s in v)

    if verbose:
        for t, _, text in b.log_events:
            print(f"   {t:7.2f} с  {text}")
    return m, b


def scenario_wrong_side(p_true, verbose=False, swing=True):
    """Стенд увімкнули, коли ланка 1 висіла на −180°, а прошивка вважає +180°."""
    m = {}
    b = cl.Bench(p_true, x0=-0.05, th1=-math.pi, th2=-math.pi, off1=777, off2=55)
    run_until(b, state_is(cl.ST_WAITING), 45.0, label="хомінг (хибна сторона)")
    err = b.ctrl.telemetry()["th1"] - b.plant.get()["th1"]
    if abs(abs(err) - 2 * math.pi) > 0.05:
        raise Fail("модель тесту: очікувалась помилка обліку на 1 оберт")
    run_for(b, 0.1, cmd_first=cl.CMD_FLIP_SIDE)
    err = b.ctrl.telemetry()["th1"] - b.plant.get()["th1"]
    if abs(err) > 0.05:
        raise Fail(f"[F] не виправив облік перекруту (похибка {math.degrees(err):.0f}°)")
    m["flip_ok"] = True
    if swing and has_swingup():
        b.max_abs_th1 = 0.0
        swingup(b, m, "mirror")
        m["mirror_max_th1_deg"] = math.degrees(b.max_abs_th1)
    if verbose:
        for t, _, text in b.log_events:
            print(f"   {t:7.2f} с  {text}")
    return m, b


def variants(p):
    """
    (назва, параметри "справжнього" стенду, чи перевіряти підйом).
    Баланс і гасіння мають працювати з похибкою моделі ±5–15%. Підйом подвійного
    маятника чутливий до моделі: у симуляції проходить при G1,G2 −3…+2%,
    J1 0…+3%, J2/c12 < ±5% — тому для грубих розбіжностей він не перевіряється.
    """
    out = [("номінал", p, True)]
    for name, kw, sw in [
        ("G1,G2 −2%", {"G1": p.G1 * 0.98, "G2": p.G2 * 0.98}, True),
        ("G1,G2 +2%", {"G1": p.G1 * 1.02, "G2": p.G2 * 1.02}, True),
        ("G1,G2 −10%", {"G1": p.G1 * 0.90, "G2": p.G2 * 0.90}, False),
        ("G1,G2 +10%", {"G1": p.G1 * 1.10, "G2": p.G2 * 1.10}, False),
        ("J1 +5%", {"J1": p.J1 * 1.05}, False),
        ("J1 −10%", {"J1": p.J1 * 0.90}, False),
        ("κ 0.95", {"kappa": p.kappa * 0.95}, True),
        ("κ 1.05", {"kappa": p.kappa * 1.05}, True),
        ("τ 8 мс", {"tau_act": 0.008}, True),
        ("тертя ×3", {"d1": p.d1 * 3, "d2": p.d2 * 3, "c1": p.c1 * 3, "c2": p.c2 * 3}, True),
        ("опір повітря ×0.5", {"q1": p.q1 * 0.5, "q2": p.q2 * 0.5}, True),
        ("опір повітря ×1.5", {"q1": p.q1 * 1.5, "q2": p.q2 * 1.5}, True),
        ("люфт паса 0.5 мм", {"backlash_m": 0.0005}, True),
    ]:
        q = copy.deepcopy(p)
        for k, v in kw.items():
            setattr(q, k, v)
        out.append((name, q, sw))
    return out


def _fmt(m):
    return ", ".join(f"{k}={v:.2f}" if isinstance(v, float) else f"{k}={v}" for k, v in m.items())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("-v", "--verbose", action="store_true")
    args = ap.parse_args()

    p = load_params()
    vs = variants(p)[:1] if args.quick else variants(p)
    if not has_swingup():
        print("(траєкторія підйому не згенерована — підйом не перевіряється; "
              "python double_pendulum/mpc_generator.py)")
    ok = True
    for i, (name, q, sw) in enumerate(vs):
        for label, fn in (("", lambda: scenario(q, args.verbose and i == 0, sysid=(i == 0), swing=sw)),
                          (" / старт з −180°", lambda: scenario_wrong_side(q, args.verbose and i == 0, swing=sw))):
            try:
                m, _ = fn()
                print(f"✓ {name + label:34s} {_fmt(m)}", flush=True)
            except Fail as e:
                ok = False
                print(f"✗ {name + label:34s} {e}", flush=True)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
