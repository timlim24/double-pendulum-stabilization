"""
simulation_manager.py (подвійний маятник)
=========================================
Цифровий двійник стенду: ТЕ САМЕ C-ядро керування, що працює на ESP32
(common_double/dp_controller.c), + модель стенду (common_double/host/dp_plant_sim.c)
з параметрами з common_double/dp_params.json.
"""

import collections
import copy
import math

try:
    from . import controller_lib as cl
    from .params import DPParams, load_params
except ImportError:
    import controller_lib as cl
    from params import DPParams, load_params

TWO_PI = 2.0 * math.pi


class SimulationManager:
    def __init__(self, params: DPParams = None, x0: float = 0.08, boot_side: int = 1):
        self.params = copy.deepcopy(params or load_params())
        self.x0 = x0
        self.boot_side = boot_side  # з якого боку СПРАВДІ висить ланка 1 при ввімкненні
        self.events = collections.deque(maxlen=8)
        self._time_acc = 0.0
        self._pending_cmd = 0
        self.reset()

    # ------------------------------------------------------------------
    def reset(self) -> None:
        """Нове ввімкнення: візок не в центрі, обидві ланки висять."""
        th = math.pi * (1 if self.boot_side >= 0 else -1)
        self.bench = cl.Bench(self.params, x0=self.x0, th1=th, th2=th, off1=1000, off2=-500)
        self.events.clear()
        self.events.append("Старт: хомінг -> центр -> гасіння коливань")
        if self.boot_side < 0:
            self.events.append("Ланка 1 СПРАВДІ висить на −180°, а прошивка вважає +180° — натисніть [F]")
        self._seen = 0

    def toggle_boot_side(self) -> None:
        self.boot_side = -self.boot_side
        self.reset()

    def command(self, cmd: int) -> None:
        self._pending_cmd |= cmd

    def kick(self, dw1: float, dw2: float = 0.0) -> None:
        self.bench.plant.kick(dw1, dw2)
        self.events.append(f"Поштовх: Δω1 = {dw1:+.1f}, Δω2 = {dw2:+.1f} рад/с")

    def hand_lift(self, via_left: bool, mode: int = cl.MODE_UP_UP) -> None:
        """
        Рука піднімає ланки в один із 3 нестійких режимів (↑↑, ↑↓, ↓↑).
        Через лівий бік θ1 зменшується (з +180° → 0°), через правий — зростає
        (з +180° → +360°: перекрут на межі, прошивка такий верх НЕ ловить).
        """
        pl = self.bench.plant.get()
        th1, th2 = pl["th1"], pl["th2"]
        if mode == cl.MODE_DOWN_UP:
            tgt1 = math.pi + TWO_PI * round((th1 - math.pi) / TWO_PI)
            tgt2 = TWO_PI * round(th2 / TWO_PI) + math.radians(0.7)
            self.bench.hand_move(tgt1 + math.radians(0.4), tgt2, 1.4, hold=3.0)
            self.events.append(f"Рука піднімає маятник у ↓↑: θ1={math.degrees(tgt1):+.0f}°, θ2→0°")
            return
        tgt1 = TWO_PI * (math.floor(th1 / TWO_PI) if via_left else math.ceil(th1 / TWO_PI))
        if mode == cl.MODE_UP_DOWN:
            tgt2 = tgt1 + math.pi + TWO_PI * round((th2 - (tgt1 + math.pi)) / TWO_PI)
            self.bench.hand_move(tgt1 + math.radians(0.8), tgt2 + math.radians(0.5), 1.6, hold=3.0)
            self.events.append(f"Рука піднімає маятник у ↑↓: θ1 → {math.degrees(tgt1):+.0f}°, θ2 вниз")
            return
        if abs(tgt1 - th1) < 0.3:  # уже вгорі
            return
        tgt2 = tgt1 + TWO_PI * round((th2 - th1) / TWO_PI) + math.radians(0.7)
        self.bench.hand_move(tgt1 + math.radians(1.0), tgt2, 1.6)
        side = "лівий (−X)" if via_left else "правий (+X)"
        self.events.append(f"Рука піднімає маятник через {side} бік: θ1 → {math.degrees(tgt1):+.0f}°")

    def set_model_scale(self, scale: float = 1.0) -> None:
        """Розбіжність моделі: "справжні" гравітаційні моменти ланок ×scale."""
        p = copy.deepcopy(self.params)
        p.G1 *= scale
        p.G2 *= scale
        self.bench.plant.set_params(p)

    # ------------------------------------------------------------------
    def update(self, dt_real: float) -> None:
        self._time_acc += dt_real
        n = int(self._time_acc / cl.CTRL_DT)
        self._time_acc -= n * cl.CTRL_DT
        for _ in range(min(n, 50)):
            self.bench.step(self._pending_cmd)
            self._pending_cmd = 0
        log = self.bench.log_events
        for t, _, text in log[self._seen:]:
            self.events.append(f"{t:6.2f} с  {text}")
        self._seen = len(log)

    @property
    def telemetry(self) -> dict:
        return self.bench.ctrl.telemetry()

    @property
    def plant(self) -> dict:
        return self.bench.plant.get()

    @property
    def state_name(self) -> str:
        return cl.state_name(self.telemetry["state"])
