"""
controller_lib.py (подвійний маятник)
=====================================
Python-обгортка (ctypes) над ТИМ САМИМ C-кодом, що працює на ESP32:
  common_double/dp_controller.c       — ядро керування подвійного маятника
  common_double/host/dp_plant_sim.c   — модель стенду (візок + дві ланки + енкодери)

Бібліотека збирається автоматично (gcc) при першому імпорті або якщо змінилися
вихідні файли/заголовки.
"""

import ctypes as C
import subprocess
from pathlib import Path

import numpy as np

try:
    from .hwconfig import COMMON_DIR, EVENTS, HW, MODES, STATES
except ImportError:
    from hwconfig import COMMON_DIR, EVENTS, HW, MODES, STATES

BUILD_DIR = Path(__file__).resolve().parent / "_build"
LIB_PATH = BUILD_DIR / "libdoublepend.so"
SOURCES = [
    COMMON_DIR / "dp_controller.c",
    COMMON_DIR / "host" / "dp_host_api.c",
    COMMON_DIR / "host" / "dp_plant_sim.c",
]
HEADERS = [
    COMMON_DIR / "dp_controller.h",
    COMMON_DIR / "dp_config.h",
    COMMON_DIR / "dp_params.h",
    COMMON_DIR / "dp_swingup_trajectory.h",
    COMMON_DIR / "dp_swingup_ud.h",
    COMMON_DIR / "dp_swingup_du.h",
]

CMD_SWINGUP = 1 << 0
CMD_SET_CENTER = 1 << 1
CMD_HOME = 1 << 2
CMD_SYSID = 1 << 3
CMD_ABORT = 1 << 4
CMD_FLIP_SIDE = 1 << 5
CMD_SWING_UD = 1 << 6
CMD_SWING_DU = 1 << 7
CMD_MODE_DD = 1 << 8

# Стани/події/режими з dp_controller.h, без префікса DP_ (ST_BALANCING, EV_CATCH, MODE_UP_UP, ...)
globals().update({k[3:]: v for k, v in STATES.items() if k != "DP_ST_COUNT"})
globals().update({k[3:]: v for k, v in EVENTS.items() if k != "DP_EV_COUNT"})
globals().update({k[3:]: v for k, v in MODES.items() if k != "DP_MODE_COUNT"})

NTEL = 21
TEL_KEYS = ["state", "t", "x", "v", "a", "th1", "th2", "phi1", "phi2", "w1", "w2", "homed",
            "swing_t", "sysid_trial", "enc1_zero", "enc2_zero", "twist_guard", "twist_fault",
            "swing_dir", "th1_ref", "mode"]


def build(force: bool = False) -> Path:
    BUILD_DIR.mkdir(exist_ok=True)
    newest = max(p.stat().st_mtime for p in SOURCES + HEADERS)
    if force or not LIB_PATH.exists() or LIB_PATH.stat().st_mtime < newest:
        cmd = [
            "gcc", "-O2", "-shared", "-fPIC", "-std=c11", "-Wall", "-Wextra",
            "-Wno-unused-parameter", "-D_GNU_SOURCE",
            f"-I{COMMON_DIR}", "-o", str(LIB_PATH), *map(str, SOURCES), "-lm",
        ]
        subprocess.run(cmd, check=True)
    return LIB_PATH


def _load():
    lib = C.CDLL(str(build()))
    fp = C.POINTER(C.c_float)
    dp = C.POINTER(C.c_double)
    vp = C.c_void_p
    sig = {
        "dpa_create": (vp, [C.c_int32, C.c_int32]),
        "dpa_destroy": (None, [vp]),
        "dpa_step": (None, [vp, C.c_int32, C.c_int32, C.c_float, C.c_int, C.c_int, C.c_uint32, C.c_int]),
        "dpa_output": (None, [vp, fp]),
        "dpa_telemetry": (None, [vp, fp]),
        "dpa_n_events": (C.c_int, [vp]),
        "dpa_event": (C.c_int, [vp, C.c_int, C.POINTER(C.c_int), C.c_char_p, C.c_int]),
        "dpa_sysid": (None, [vp, fp]),
        "dpa_get_gains": (None, [vp, fp]),
        "dpa_set_gains": (None, [vp, fp]),
        "dpa_state_name": (C.c_char_p, [C.c_int]),
        "dpa_mode_name": (C.c_char_p, [C.c_int]),
        "dpa_mode_tag": (C.c_char_p, [C.c_int]),
        "dpa_sysid_profile": (None, [C.c_int, C.c_float, fp, fp]),
        "dpa_sysid_duration": (C.c_float, [C.c_int]),
        "dpa_model_acc": (None, [C.c_float] * 5 + [fp]),
        "dpa_const": (C.c_float, [C.c_char_p]),
        "dpa_debug_sync": (None, [vp, C.c_int32, C.c_int32, C.c_float, C.c_float]),
        "dplant_create": (vp, [dp]),
        "dplant_destroy": (None, [vp]),
        "dplant_set_params": (None, [vp, dp]),
        "dplant_reset": (None, [vp] + [C.c_double] * 5 + [C.c_int32, C.c_int32]),
        "dplant_kick": (None, [vp, C.c_double, C.c_double]),
        "dplant_set_links": (None, [vp] + [C.c_double] * 4),
        "dplant_set_backlash": (None, [vp, C.c_double]),
        "dplant_set_measured_x": (None, [vp, C.c_double]),
        "dplant_step": (None, [vp, C.c_double, C.c_int, C.c_double]),
        "dplant_get": (None, [vp, dp]),
        "dplant_simulate": (None, [dp, dp, C.c_int, C.c_double, dp, dp, dp]),
    }
    for name, (res, args) in sig.items():
        fn = getattr(lib, name)
        fn.restype = res
        fn.argtypes = args
    return lib


LIB = _load()
CTRL_DT = float(LIB.dpa_const(b"CTRL_DT"))
DEBOUNCE_SAMPLES = int(HW["STOPPER_DEBOUNCE_SAMPLES"])


def state_name(s: int) -> str:
    return LIB.dpa_state_name(int(s)).decode("utf-8")


def mode_name(m: int) -> str:
    return LIB.dpa_mode_name(int(m)).decode("utf-8")


def mode_tag(m: int) -> str:
    return LIB.dpa_mode_tag(int(m)).decode("utf-8")


def _fbuf(n):
    return (C.c_float * n)()


def _dvec(vals):
    return (C.c_double * len(vals))(*[float(v) for v in vals])


class Controller:
    """Ядро керування подвійного маятника (точна копія логіки прошивки)."""

    def __init__(self, enc1: int = 0, enc2: int = 0):
        self.h = LIB.dpa_create(int(enc1), int(enc2))
        self._o4, self._tel, self._s8, self._g7 = _fbuf(4), _fbuf(NTEL), _fbuf(8), _fbuf(7)
        self._ev = C.create_string_buffer(256)

    def __del__(self):
        if getattr(self, "h", None):
            LIB.dpa_destroy(self.h)
            self.h = None

    def step(self, t1, t2, cart_x, stop_l, stop_r, cmd=0, buffer_free=True):
        LIB.dpa_step(self.h, int(t1), int(t2), float(cart_x), int(stop_l), int(stop_r), int(cmd),
                     int(buffer_free))
        LIB.dpa_output(self.h, self._o4)
        o = self._o4
        return o[0], bool(o[1]), bool(o[2]), o[3]

    def events(self):
        res = []
        code = C.c_int()
        for i in range(LIB.dpa_n_events(self.h)):
            LIB.dpa_event(self.h, i, C.byref(code), self._ev, 256)
            res.append((code.value, self._ev.value.decode("utf-8", errors="replace")))
        return res

    def telemetry(self) -> dict:
        LIB.dpa_telemetry(self.h, self._tel)
        d = dict(zip(TEL_KEYS, list(self._tel)))
        for k in ("state", "sysid_trial", "enc1_zero", "enc2_zero", "mode"):
            d[k] = int(d[k])
        for k in ("homed", "twist_guard", "twist_fault"):
            d[k] = bool(d[k])
        return d

    def sysid_sample(self):
        LIB.dpa_sysid(self.h, self._s8)
        s = list(self._s8)
        return {"sample": bool(s[0]), "trial": int(s[1]), "index": int(s[2]), "x": s[3],
                "v": s[4], "ticks1": int(s[5]), "ticks2": int(s[6]), "trial_done": bool(s[7])}

    def debug_sync(self, t1, t2, w1=0.0, w2=0.0):
        """Тільки для тестів: оцінювач миттєво = виміру (без перехідного процесу)."""
        LIB.dpa_debug_sync(self.h, int(t1), int(t2), float(w1), float(w2))

    def get_gains(self):
        LIB.dpa_get_gains(self.h, self._g7)
        return list(self._g7)

    def set_gains(self, g):
        LIB.dpa_set_gains(self.h, (C.c_float * 7)(*[float(v) for v in g]))


class Plant:
    """Модель стенду: кроковий візок + дві ланки + енкодери + стопери."""

    def __init__(self, params):
        pv = params.plant_vector()
        if len(pv) != 14:
            raise ValueError(f"очікувалось 14 параметрів моделі, отримано {len(pv)}")
        self.h = LIB.dplant_create(_dvec(pv))
        self._o = (C.c_double * 11)()

    def __del__(self):
        if getattr(self, "h", None):
            LIB.dplant_destroy(self.h)
            self.h = None

    def set_params(self, params):
        pv = params.plant_vector()
        if len(pv) != 14:
            raise ValueError(f"очікувалось 14 параметрів моделі, отримано {len(pv)}")
        LIB.dplant_set_params(self.h, _dvec(pv))

    def reset(self, x=0.0, th1=np.pi, th2=np.pi, w1=0.0, w2=0.0, off1=0, off2=0):
        LIB.dplant_reset(self.h, x, th1, th2, w1, w2, int(off1), int(off2))

    def kick(self, dw1, dw2=0.0):
        LIB.dplant_kick(self.h, float(dw1), float(dw2))

    def set_links(self, th1, th2, w1=0.0, w2=0.0):
        LIB.dplant_set_links(self.h, float(th1), float(th2), float(w1), float(w2))

    def set_backlash(self, meters):
        LIB.dplant_set_backlash(self.h, float(meters))

    def set_measured_x(self, value):
        LIB.dplant_set_measured_x(self.h, float(value))

    def step(self, v_cmd, hard_stop, dt):
        LIB.dplant_step(self.h, float(v_cmd), int(hard_stop), float(dt))

    def get(self) -> dict:
        LIB.dplant_get(self.h, self._o)
        o = list(self._o)
        return {"x": o[0], "v": o[1], "th1": o[2], "th2": o[3], "w1": o[4], "w2": o[5],
                "x_meas": o[6], "ticks1": int(o[7]), "ticks2": int(o[8]),
                "stop_l": bool(o[9]), "stop_r": bool(o[10])}


def simulate_open_loop(pvec, s0, dt, v_in):
    """Відкритий контур (SysID). pvec — 14 параметрів моделі, s0 = [θ1, θ2, ω1, ω2]."""
    if len(pvec) != 14:
        raise ValueError(f"очікувалось 14 параметрів моделі, отримано {len(pvec)}")
    v = np.ascontiguousarray(v_in, dtype=np.float64)
    o1, o2 = np.zeros_like(v), np.zeros_like(v)
    dp = C.POINTER(C.c_double)
    pv = np.ascontiguousarray(pvec, dtype=np.float64)
    s = np.ascontiguousarray(s0, dtype=np.float64)
    LIB.dplant_simulate(pv.ctypes.data_as(dp), s.ctypes.data_as(dp), len(v), float(dt),
                        v.ctypes.data_as(dp), o1.ctypes.data_as(dp), o2.ctypes.data_as(dp))
    return o1, o2


def sysid_profile(trial, t):
    x, v = C.c_float(), C.c_float()
    LIB.dpa_sysid_profile(int(trial), float(t), C.byref(x), C.byref(v))
    return x.value, v.value


def sysid_duration(trial):
    return float(LIB.dpa_sysid_duration(int(trial)))


class Bench:
    """Замкнений контур: контролер + модель стенду, крок 500 Гц (як на ESP32)."""

    def __init__(self, params, x0=0.0, th1=np.pi, th2=np.pi, w1=0.0, w2=0.0, off1=0, off2=0):
        self.plant = Plant(params)
        self.plant.reset(x0, th1, th2, w1, w2, off1, off2)
        st = self.plant.get()
        self.ctrl = Controller(st["ticks1"], st["ticks2"])
        self.v_cmd = 0.0
        self.hard = False
        self.t = 0.0
        self.log_events = []
        self.sysid = {}
        self.max_abs_th1 = abs(th1)
        self._hand = None  # (t0, T, th1_0, th2_0, th1_1, th2_1)
        self._deb = {"l": [False, 0], "r": [False, 0]}

    def _debounce(self, key, raw):
        state = self._deb[key]
        if raw != state[0]:
            state[1] += 1
            if state[1] >= DEBOUNCE_SAMPLES:
                state[0], state[1] = raw, 0
        else:
            state[1] = 0
        return state[0]

    def hand_move(self, th1_target, th2_target, duration=1.5, hold=4.0):
        """
        Рука веде обидві ланки до заданих кутів (абсолютних, від верху) за
        duration с плавним профілем, тримає їх нерухомо до hold с і відпускає —
        або раніше, щойно стенд почав ловити (подія захоплення). θ1 — з обертами:
        ціль обирайте поряд із поточним кутом (наприклад, 0 для +180°, а не 2π).
        """
        st = self.plant.get()
        self._hand = (self.t, duration, st["th1"], st["th2"], th1_target, th2_target, hold)

    def place_links(self, th1, th2, w1=0.0, w2=0.0):
        """Тільки для тестів: миттєво поставити ланки і синхронізувати оцінювач."""
        self.plant.set_links(th1, th2, w1, w2)
        st = self.plant.get()
        self.ctrl.debug_sync(st["ticks1"], st["ticks2"], w1, w2)

    @property
    def hand_active(self):
        return self._hand is not None

    def _apply_hand(self):
        t0, T, a1, a2, b1, b2, hold = self._hand
        u = min(1.0, (self.t - t0) / T)
        s = u * u * u * (10 - 15 * u + 6 * u * u)
        ds = 30 * u * u * (1 - u) ** 2 / T
        self.plant.set_links(a1 + (b1 - a1) * s, a2 + (b2 - a2) * s, (b1 - a1) * ds, (b2 - a2) * ds)
        if self.t - t0 >= T + hold:
            self._hand = None

    def step(self, cmd=0, buffer_free=True):
        self.plant.step(self.v_cmd, self.hard, CTRL_DT)
        if self._hand is not None:
            self._apply_hand()
        st = self.plant.get()
        self.max_abs_th1 = max(self.max_abs_th1, abs(st["th1"]))
        st["stop_l"] = self._debounce("l", st["stop_l"])
        st["stop_r"] = self._debounce("r", st["stop_r"])
        v, hard, set_x, set_val = self.ctrl.step(
            st["ticks1"], st["ticks2"], st["x_meas"], st["stop_l"], st["stop_r"], cmd, buffer_free)
        if set_x:
            self.plant.set_measured_x(set_val)
        self.v_cmd, self.hard = v, hard
        self.t += CTRL_DT
        for code, text in self.ctrl.events():
            self.log_events.append((self.t, code, text))
            if code == EV_CATCH and self._hand is not None:
                self._hand = None  # людина відпускає маятник, щойно візок почав ловити
        s = self.ctrl.sysid_sample()
        if s["sample"]:
            self.sysid.setdefault(s["trial"], []).append(
                (s["index"], s["x"], s["v"], s["ticks1"], s["ticks2"]))
        return st
