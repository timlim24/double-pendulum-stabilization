"""
hw_speed_bench.py — Живе тестування меж швидкодії LQR на стенді ESP32 (/dev/ttyUSB0)
====================================================================================
Виконує послідовно на підключеному стенді (з тимчасовою прошивкою бенчмарку):
  L1: мікросекундне профілювання 500 Гц циклу на ESP32 (240 МГц, DP_ST_BALANCING)
  L2: ↑↑ (obs0+fixed K vs obs1+DARE K)
  L3: ↓↑ (obs0+fixed K vs obs1+DARE K)
  L4: ↑↓ (obs0+fixed K vs obs1+DARE K)

Після кожного експерименту інкрементально зберігає результати в sysid_data/hw_speed_bounds.json.
"""

import argparse
import json
import re
import sys
import time
from pathlib import Path

import numpy as np
import serial

try:
    from . import params as P
    from .hwconfig import COMMON_DIR
except ImportError:
    import params as P
    from hwconfig import COMMON_DIR

ROOT = COMMON_DIR.parent
OUT_JSON = ROOT / "sysid_data" / "hw_speed_bounds.json"

TEL_RE = re.compile(
    r"\[([^\]]+)\]\s*X:([+-]?\d+\.\d+)m\s*\|\s*V:([+-]?\d+\.\d+)m/s\s*\|\s*"
    r"L:(\d+)\s*R:(\d+)\s*\|\s*θ1:\s*([+-]?\d+\.\d+)°\s*θ2:\s*([+-]?\d+\.\d+)°.*?"
    r"w1:\s*([+-]?\d+\.\d+)\s*w2:\s*([+-]?\d+\.\d+)\s*\|\s*перекрут:(\S+).*?"
    r"(home OK|НЕ КАЛІБР\.)([^|]*)\|\s*цикл:(\d+)мкс\s*пер:(\d+)мкс\s*проп:(\d+)"
)


def wrap180(a: float) -> float:
    return float((a + 180.0) % 360.0 - 180.0)


def mode_err_deg(mode: str, th1_deg: float, th2_deg: float) -> tuple[float, float]:
    if mode == "up-up":
        return wrap180(th1_deg), wrap180(th2_deg)
    if mode == "up-down":
        return wrap180(th1_deg), wrap180(th2_deg + 180.0)
    if mode == "down-up":
        return wrap180(th1_deg + 180.0), wrap180(th2_deg)
    raise ValueError(mode)


class BenchSerial:
    def __init__(self, port: str = "/dev/ttyUSB0", baud: int = 115200):
        self.ser = serial.Serial(port, baud, timeout=0.25)
        time.sleep(0.15)
        self.ser.reset_input_buffer()
        self.in_sysid_dump = False
        self.last_tel = None

    def close(self):
        self.ser.close()

    def write(self, data: bytes):
        self.ser.write(data)
        self.ser.flush()

    def readline(self) -> tuple[str, dict | None]:
        raw = self.ser.readline()
        if not raw:
            return "", None
        s = raw.decode("utf-8", errors="replace").strip()
        if not s:
            return "", None
        if s.startswith("SYSID_BEGIN"):
            self.in_sysid_dump = True
            return s, None
        if s.startswith("SYSID_END"):
            self.in_sysid_dump = False
            return s, None
        if self.in_sysid_dump or s.startswith("D,"):
            return "", None

        m = TEL_RE.search(s)
        if m:
            tel = {
                "raw": s,
                "state": m.group(1),
                "x": float(m.group(2)),
                "v": float(m.group(3)),
                "stop_l": m.group(4) == "0",
                "stop_r": m.group(5) == "0",
                "th1": float(m.group(6)),
                "th2": float(m.group(7)),
                "w1": float(m.group(8)),
                "w2": float(m.group(9)),
                "twist": m.group(10),
                "homed": m.group(11) == "home OK",
                "pcnt_warn": m.group(12).strip(),
                "loop_us": int(m.group(13)),
                "per_us": int(m.group(14)),
                "overruns": int(m.group(15)),
            }
            self.last_tel = tel
            self._safety_check(s, tel)
            return s, tel

        if s.startswith("EVT:23") or s.startswith("EVT:13"):
            raise RuntimeError(f"Критична подія стенду: {s}")
        return s, None

    def _safety_check(self, raw: str, tel: dict):
        if tel["twist"] == "МЕЖА!":
            self.write(b"4")
            raise RuntimeError(f"Межа перекруту на стенді: {raw}")
        if "!PCNT" in tel["pcnt_warn"]:
            self.write(b"4")
            raise RuntimeError(f"Збій PCNT кроків: {raw}")

    def wait_waiting(self, timeout_s: float = 50.0) -> dict:
        t0 = time.time()
        while time.time() - t0 < timeout_s:
            s, tel = self.readline()
            if s.startswith("EVT:") and not s.startswith("EVT:14"):
                print(f"    {s}", flush=True)
            if tel and "ОЧІКУЄ" in tel["state"] and tel["homed"] and tel["twist"] == "OK":
                return tel
        raise TimeoutError(f"Не дочекався ОЧІКУЄ '1-4' за {timeout_s} с (останнє: {self.last_tel})")

    def set_bench(self, div: int, obs_mode: int, use_k: bool, k_vec=None, timeout_s: float = 12.0):
        if use_k and k_vec is not None:
            ks = ",".join(f"{float(v):.6g}" for v in k_vec)
            cmd = f"b,{int(div)},{int(obs_mode)},1,{ks}\n".encode("ascii")
        else:
            cmd = f"b,{int(div)},{int(obs_mode)},0\n".encode("ascii")
        self.write(cmd)
        t0 = time.time()
        while time.time() - t0 < timeout_s:
            s, tel = self.readline()
            if s.startswith("SYSID_END"):
                # Перешлемо після закінчення вивантаження, якщо IO був зайнятий
                self.write(cmd)
            if s.startswith("BENCH_ACK"):
                return s
            if tel and "БАЛАНС" not in tel["state"]:
                return f"LOST:{tel['state']}"
            if s.startswith("EVT:11") or s.startswith("EVT:12"):
                return f"LOST:{s}"
        raise TimeoutError(f"Немає BENCH_ACK на {cmd.decode().strip()}")

    def launch_and_catch(self, mode: str, retries: int = 1) -> dict:
        cmd = {"up-up": b"1", "up-down": b"2", "down-up": b"3"}[mode]
        tag = {"up-up": "БАЛАНС ↑↑", "up-down": "БАЛАНС ↑↓", "down-up": "БАЛАНС ↓↑"}[mode]
        for attempt in range(retries + 1):
            w = self.wait_waiting(50.0)
            print(f"  [{mode}] Старт з ОЧІКУЄ (θ1={w['th1']:+.1f}°, спроба {attempt+1})...", flush=True)
            self.write(cmd)
            t0 = time.time()
            while time.time() - t0 < 20.0:
                s, tel = self.readline()
                if s.startswith("EVT:"):
                    print(f"    {s}", flush=True)
                    if s.startswith("EVT:8") or s.startswith("EVT:9") or s.startswith("EVT:11"):
                        break
                if tel and tag in tel["state"]:
                    return tel
            self.wait_waiting(45.0)
        raise RuntimeError(f"Не вдалося вийти в {tag} після {retries+1} спроб")

    def hold_at(self, mode: str, dur_s: float) -> tuple[bool, float, list[dict]]:
        tag = {"up-up": "БАЛАНС ↑↑", "up-down": "БАЛАНС ↑↓", "down-up": "БАЛАНС ↓↑"}[mode]
        rows = []
        t0 = time.time()
        while True:
            now = time.time() - t0
            if now >= dur_s:
                return True, now, rows
            s, tel = self.readline()
            if s.startswith("EVT:"):
                print(f"    [+{now:.2f}s] {s}", flush=True)
                if s.startswith("EVT:11") or s.startswith("EVT:12"):
                    return False, now, rows
            if tel:
                if tag in tel["state"]:
                    rows.append(tel)
                elif now > 0.2:
                    return False, now, rows


def run_l1_profiler(bs: BenchSerial) -> dict:
    print("\n=== L1: Мікросекундне профілювання 500 Гц контуру ESP32 ===")
    bs.launch_and_catch("up-up", retries=1)
    ok, _, _ = bs.hold_at("up-up", 2.0)
    if not ok:
        raise RuntimeError("Впав під час розгону перед L1 профілюванням")

    bs.write(b"p")
    samples = []
    stats = {}
    total_cnt = 0
    capturing = False
    t0 = time.time()
    while time.time() - t0 < 15.0:
        s, tel = bs.readline()
        if not s:
            continue
        if s.startswith("PROF_BEGIN"):
            capturing = True
            total_cnt = int(s.split(",")[2])
        elif s.startswith("PROF_STAT"):
            _, j, mn, sm, mx = s.split(",")
            stats[int(j)] = {"min": int(mn), "sum": int(sm), "max": int(mx)}
        elif s.startswith("P,") and capturing:
            parts = s.split(",")
            samples.append([int(v) for v in parts[2:7]])
        elif s.startswith("PROF_END"):
            break

    assert len(samples) >= 200, f"Замало зразків профілювача: {len(samples)}"
    arr = np.array(samples, dtype=np.float64)
    names = ["t_sens_us", "t_ctrl_us", "t_act_us", "t_tot_us", "t_per_us"]
    summary = {"n_samples": len(samples), "cumulative_cycles": total_cnt, "metrics": {}}
    for idx, nm in enumerate(names):
        col = arr[:, idx]
        st = stats.get(idx, {})
        cum_mean = (st["sum"] / max(total_cnt, 1)) if st else float(col.mean())
        summary["metrics"][nm] = {
            "min": int(col.min()),
            "p50": round(float(np.percentile(col, 50)), 2),
            "mean": round(float(col.mean()), 2),
            "p95": round(float(np.percentile(col, 95)), 2),
            "p99": round(float(np.percentile(col, 99)), 2),
            "max": int(col.max()),
            "std": round(float(col.std()), 2),
            "cum_min": st.get("min"),
            "cum_mean": round(cum_mean, 2),
            "cum_max": st.get("max"),
        }
        m = summary["metrics"][nm]
        print(f"  {nm:10s}: min={m['min']:4d} p50={m['p50']:6.1f} mean={m['mean']:6.1f} p95={m['p95']:6.1f} max={m['max']:5d} µs (cum mean={m['cum_mean']:.1f}, max={m['cum_max']})")
    tot = summary["metrics"]["t_tot_us"]
    summary["cpu_load_mean_pct"] = round(100.0 * tot["mean"] / 2000.0, 2)
    summary["cpu_load_max_pct"] = round(100.0 * tot["max"] / 2000.0, 2)
    print(f"  Навантаження 500 Гц (бюджет 2000 µs): середнє {summary['cpu_load_mean_pct']}%, пік {summary['cpu_load_max_pct']}%")
    return summary


def summarize_rows(mode: str, rows: list[dict], div: int, obs_mode: int, use_k: bool, ok: bool, t_hold: float) -> dict:
    ts_ms = div * 2
    if not rows:
        return {"div": div, "ts_ms": ts_ms, "fs_hz": round(1000.0 / ts_ms, 2),
                "obs_mode": obs_mode, "use_k": use_k, "ok": ok, "t_hold_s": round(t_hold, 2),
                "n": 0, "overruns_delta": 0}
    xs = np.array([r["x"] for r in rows])
    e1, e2 = [], []
    for r in rows:
        d1, d2 = mode_err_deg(mode, r["th1"], r["th2"])
        e1.append(d1); e2.append(d2)
    e1a, e2a = np.array(e1), np.array(e2)
    vs = np.array([r["v"] for r in rows])
    return {
        "div": div,
        "ts_ms": ts_ms,
        "fs_hz": round(1000.0 / ts_ms, 2),
        "obs_mode": obs_mode,
        "use_k": use_k,
        "ok": ok,
        "t_hold_s": round(t_hold, 2),
        "n": len(rows),
        "overruns_delta": int(rows[-1]["overruns"] - rows[0]["overruns"]),
        "rms_x_mm": round(float(np.sqrt(np.mean(xs**2)) * 1000.0), 2),
        "max_x_mm": round(float(np.max(np.abs(xs)) * 1000.0), 2),
        "rms_th1_deg": round(float(np.sqrt(np.mean(e1a**2))), 2),
        "max_th1_deg": round(float(np.max(np.abs(e1a))), 2),
        "rms_th2_deg": round(float(np.sqrt(np.mean(e2a**2))), 2),
        "max_th2_deg": round(float(np.max(np.abs(e2a))), 2),
        "rms_v_mps": round(float(np.sqrt(np.mean(vs**2))), 3),
        "end_x_m": round(float(xs[-1]), 3),
    }


def drain_swinglog(bs: BenchSerial, mode: str, timeout_s: float = 24.0) -> bool:
    """Чекає одноразове вивантаження 12.8с буфера запису на 500 Гц перед перебором Ts."""
    tag = {"up-up": "БАЛАНС ↑↑", "up-down": "БАЛАНС ↑↓", "down-up": "БАЛАНС ↓↑"}[mode]
    t0 = time.time()
    saw_begin = False
    while time.time() - t0 < timeout_s:
        s, tel = bs.readline()
        if s.startswith("SYSID_BEGIN"):
            saw_begin = True
        elif s.startswith("SYSID_END"):
            t1 = time.time()
            while time.time() - t1 < 0.6:
                _, tel2 = bs.readline()
                if tel2:
                    return tag in tel2["state"]
            return True
        elif s.startswith("EVT:"):
            print(f"    [буфер] {s}", flush=True)
            if s.startswith("EVT:11") or s.startswith("EVT:12"):
                return False
        elif tel and tag not in tel["state"] and (time.time() - t0) > 0.3 and not saw_begin:
            return False
    return True


def run_mode_sweep(bs: BenchSerial, p: P.DPParams, mode: str, divs: list[int],
                   obs_mode: int, use_k: bool, hold_s: float, already_balancing: bool = False,
                   refine_step_divs: int = 0, catch_retries: int = 1) -> dict:
    label = f"{mode} obs={obs_mode} {'DARE' if use_k else 'fixedK'}"
    print(f"\n=== Живий прогін {label}: divs={divs} (hold {hold_s}с/крок) ===")
    if not already_balancing:
        bs.launch_and_catch(mode, retries=catch_retries)
    bs.set_bench(1, obs_mode, False)
    if not drain_swinglog(bs, mode, timeout_s=24.0):
        print("  ! Перезапуск перед прогрівом після зльоту під час вивантаження буфера", flush=True)
        bs.wait_waiting(45.0)
        bs.launch_and_catch(mode, retries=catch_retries)
        bs.set_bench(1, obs_mode, False)
        drain_swinglog(bs, mode, timeout_s=24.0)
    ok_init, _, _ = bs.hold_at(mode, 1.0)
    if not ok_init:
        raise RuntimeError(f"Впав під час прогріву 2мс для {label}")

    steps = []
    tmax_ms = 2
    fail_div = None
    for idx, div in enumerate(divs):
        # Якщо попередній крок відвів візок далеко від центру — повернемо 1.5с на 2мс перед наступним
        if idx > 0 and steps[-1]["ok"] and abs(steps[-1]["end_x_m"]) > 0.14:
            print(f"    (центрування 1.5с @ 2мс перед div={div}, X={steps[-1]['end_x_m']:+.3f}м)", flush=True)
            bs.set_bench(1, obs_mode, False)
            ok_c, _, _ = bs.hold_at(mode, 1.5)
            if not ok_c:
                print(f"    ! Впав під час проміжного центрування", flush=True)
                bs.wait_waiting(45.0)
                bs.launch_and_catch(mode, retries=catch_retries)
                bs.set_bench(1, obs_mode, False)
                drain_swinglog(bs, mode, timeout_s=24.0)
                bs.hold_at(mode, 1.5)

        kd = P.balance_gains_mode(p, mode, dt=div * 0.002) if use_k else None
        ack = bs.set_bench(div, obs_mode, use_k, kd)
        if ack.startswith("LOST"):
            row = summarize_rows(mode, [], div, obs_mode, use_k, False, 0.0)
            steps.append(row)
            fail_div = div
            print(f"  Ts={div*2:3d}мс: ВПАВ одразу при перемиканні ({ack})", flush=True)
            break
        ok, t_h, rows = bs.hold_at(mode, hold_s)
        row = summarize_rows(mode, rows, div, obs_mode, use_k, ok, t_h)
        steps.append(row)
        print(f"  Ts={row['ts_ms']:3d}мс ({row['fs_hz']:5.1f}Гц): ok={str(ok):5s} t={row['t_hold_s']:4.2f}с n={row['n']:2d} "
              f"RMS_x={row.get('rms_x_mm','-')!s:>5}мм max_x={row.get('max_x_mm','-')!s:>5}мм "
              f"RMS_th1={row.get('rms_th1_deg','-')!s:>4}° RMS_th2={row.get('rms_th2_deg','-')!s:>4}° "
              f"ovr={row.get('overruns_delta',0):+d}", flush=True)
        if ok:
            tmax_ms = div * 2
        else:
            fail_div = div
            break

    if fail_div is None:
        bs.write(b"4")
    bs.wait_waiting(45.0)

    # Уточнення межі (T_fail - step) на свіжому підйомі, якщо крок сітки > 2 мс
    refinement = []
    if fail_div is not None and refine_step_divs > 0 and fail_div - refine_step_divs > 1:
        test_divs = list(range(max(2, fail_div - 2 * refine_step_divs), fail_div, refine_step_divs))
        # Якщо попередній успішний уже перевірений, тестуємо тільки проміжок між last_ok та fail_div
        last_ok_div = tmax_ms // 2
        mid_divs = [d for d in range(last_ok_div + 1, fail_div) if (d - last_ok_div) % max(1, refine_step_divs // 2) == 0]
        if not mid_divs and fail_div - last_ok_div == 2:
            mid_divs = [last_ok_div + 1]
        for d_mid in mid_divs[:2]:
            print(f"  [уточнення {label}] Свіжий старт для Ts={d_mid*2}мс...", flush=True)
            bs.launch_and_catch(mode, retries=catch_retries)
            bs.set_bench(1, obs_mode, False)
            drain_swinglog(bs, mode, timeout_s=24.0)
            bs.hold_at(mode, 1.0)
            kd = P.balance_gains_mode(p, mode, dt=d_mid * 0.002) if use_k else None
            ack = bs.set_bench(d_mid, obs_mode, use_k, kd)
            if ack.startswith("LOST"):
                r_mid = summarize_rows(mode, [], d_mid, obs_mode, use_k, False, 0.0)
            else:
                ok_m, t_m, rows_m = bs.hold_at(mode, hold_s)
                r_mid = summarize_rows(mode, rows_m, d_mid, obs_mode, use_k, ok_m, t_m)
                if ok_m:
                    bs.write(b"4")
            bs.wait_waiting(45.0)
            refinement.append(r_mid)
            print(f"  -> уточнення Ts={d_mid*2}мс: ok={r_mid['ok']} t={r_mid['t_hold_s']}с RMS_x={r_mid.get('rms_x_mm','-')}мм", flush=True)
            if r_mid["ok"]:
                tmax_ms = max(tmax_ms, d_mid * 2)

    return {
        "mode": mode,
        "obs_mode": obs_mode,
        "use_k": use_k,
        "tmax_live_ms": tmax_ms,
        "fmin_live_hz": round(1000.0 / max(tmax_ms, 1), 2),
        "steps": steps,
        "refinement": refinement,
    }


def save_json(data: dict):
    OUT_JSON.parent.mkdir(exist_ok=True)
    OUT_JSON.write_text(json.dumps(data, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyUSB0")
    ap.add_argument("--resume", action="store_true", help="продовжити зі збереженого hw_speed_bounds.json")
    args = ap.parse_args()
    p = P.load_params()
    bs = BenchSerial(args.port)
    results = json.loads(OUT_JSON.read_text(encoding="utf-8")) if (args.resume and OUT_JSON.exists()) else {"runs": {}}
    results.setdefault("runs", {})
    try:
        w0 = bs.wait_waiting(30.0)
        results.setdefault("start_stand", w0["raw"])
        save_json(results)

        if "l1_profiler" not in results:
            results["l1_profiler"] = run_l1_profiler(bs)
            save_json(results)
            already = True
        else:
            already = False

        if "L2a_up_up_obs0_fixedK" not in results["runs"]:
            results["runs"]["L2a_up_up_obs0_fixedK"] = run_mode_sweep(
                bs, p, "up-up", [1, 2, 3, 4, 5, 6, 7, 8, 9, 10],
                obs_mode=0, use_k=False, hold_s=6.0, already_balancing=already,
            )
            already = False
            save_json(results)

        # L3: DOWN-UP (accel-ZOH без зриву кроковика)
        if "L3a_down_up_azoh_obs0_fixedK" not in results["runs"]:
            results["runs"]["L3a_down_up_azoh_obs0_fixedK"] = run_mode_sweep(
                bs, p, "down-up", [1, 3, 5, 6, 7, 8, 9, 10, 11, 13, 15],
                obs_mode=10, use_k=False, hold_s=5.0, already_balancing=already,
                refine_step_divs=0,
            )
            already = False
            save_json(results)

        if "L3b_down_up_azoh_obs1_DARE" not in results["runs"]:
            results["runs"]["L3b_down_up_azoh_obs1_DARE"] = run_mode_sweep(
                bs, p, "down-up", [1, 5, 10, 15, 20, 24, 28, 32, 36, 40, 45, 50],
                obs_mode=11, use_k=True, hold_s=5.0, refine_step_divs=0,
            )
            save_json(results)

        # L4: UP-DOWN (accel-ZOH)
        if "L4a_up_down_azoh_obs0_fixedK" not in results["runs"]:
            results["runs"]["L4a_up_down_azoh_obs0_fixedK"] = run_mode_sweep(
                bs, p, "up-down", [1, 3, 5, 7, 8, 9, 10, 11, 12, 13, 15, 17],
                obs_mode=10, use_k=False, hold_s=5.0, refine_step_divs=0,
            )
            save_json(results)

        if "L4b_up_down_azoh_obs1_DARE" not in results["runs"]:
            results["runs"]["L4b_up_down_azoh_obs1_DARE"] = run_mode_sweep(
                bs, p, "up-down", [1, 5, 10, 15, 20, 25, 30, 35, 40, 45, 50, 55, 60],
                obs_mode=11, use_k=True, hold_s=5.0, refine_step_divs=0,
            )
            save_json(results)

        if "L2c_up_up_azoh_obs1_DARE" not in results["runs"]:
            try:
                results["runs"]["L2c_up_up_azoh_obs1_DARE"] = run_mode_sweep(
                    bs, p, "up-up", [1, 5, 9, 13, 17, 19, 21, 23, 25, 27, 29],
                    obs_mode=11, use_k=True, hold_s=5.0, refine_step_divs=0,
                    catch_retries=2,
                )
            except RuntimeError as e:
                print(f"  ! Попередження: L2c пропущено після невдалих підйомів ↑↑: {e}", flush=True)
                results["l2c_note"] = str(e)
                try:
                    bs.wait_waiting(45.0)
                except Exception:
                    pass
            save_json(results)

        wf = bs.wait_waiting(30.0)
        results["end_stand"] = wf["raw"]
        results["end_phys_side"] = 1 if wf["th1"] >= 0 else -1
        save_json(results)
        print("\n=== УСІ ЖИВІ ТЕСТИ L1–L4 ЗАВЕРШЕНО ===")
        for k, r in results["runs"].items():
            print(f"  {k:30s}: T_max_live = {r['tmax_live_ms']:3d} мс ({r['fmin_live_hz']:5.2f} Гц)")
        print(f"  Фінальний стан стенду: {wf['raw']}")
    finally:
        try:
            bs.write(b"4")
        except Exception:
            pass
        bs.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
