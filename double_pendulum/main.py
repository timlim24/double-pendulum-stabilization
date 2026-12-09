"""
main.py (подвійний маятник)
===========================
Інтерактивний симулятор стенду ПОДВІЙНОГО маятника (Pygame). Під капотом —
ТОЙ САМИЙ C-код керування, що прошивається в ESP32 (esp32_double_pendulum),
і модель стенду з параметрами з common_double/dp_params.json.

Клавіші:
  1 / S    — ↑↑ обидва вверх (у стані "ОЧІКУЄ '1-4'" або перемикання з балансу)
  2        — ↑↓ 1-й вверх, 2-й вниз
  3        — ↓↑ 1-й вниз, 2-й вверх
  4 / 0    — ↓↓ обидва вниз (активне гасіння)
  X/Space  — стоп            H — хомінг        C — поточне місце = центр
  I        — SysID           F — ланка 1 висить з іншого боку (облік перекруту)
  L / P    — підняти маятник рукою через лівий / правий бік (↑↑)
  U / J    — підняти рукою в ↑↓ / ↓↑
  ← / →    — поштовх ланки 1     ↑ — розкрутити ланку 1 (перевірка захисту)
  B        — "ввімкнути" стенд з ланкою на −180° (облік хибний на оберт)
  M        — розбіжність моделі (G ±5%)   R — перезапуск   F11 — екран   Esc — вихід
"""

import math

import numpy as np
import pygame

try:
    from . import controller_lib as cl
    from .hwconfig import HW
    from .simulation_manager import SimulationManager
    from .ui import Button, Oscilloscope, ProgressBar, TwistGauge
except ImportError:
    import controller_lib as cl
    from hwconfig import HW
    from simulation_manager import SimulationManager
    from ui import Button, Oscilloscope, ProgressBar, TwistGauge

from pathlib import Path

SWING_T_MAP = {}
for _m, _fn in ((cl.MODE_UP_UP, "swingup_trajectory.npz"),
                (cl.MODE_UP_DOWN, "swingup_ud.npz"),
                (cl.MODE_DOWN_UP, "swingup_du.npz")):
    try:
        SWING_T_MAP[_m] = float(np.load(Path(__file__).with_name(_fn))["t"][-1])
    except Exception:  # pragma: no cover
        SWING_T_MAP[_m] = 5.0

STATE_COLORS = {
    cl.ST_BALANCING: (70, 220, 130),
    cl.ST_SWINGUP: (190, 80, 230),
    cl.ST_ZEROING: (70, 170, 240),
    cl.ST_WAITING: (240, 190, 60),
    cl.ST_SYSID: (90, 210, 220),
}


def dev_from_vertical(th):
    """Відхилення від найближчої вертикалі (верх або низ), градуси."""
    w = math.atan2(math.sin(th), math.cos(th))
    if abs(w) > math.pi / 2:
        w = w - math.copysign(math.pi, w)
    return math.degrees(w)


class DoublePendulumApp:
    def __init__(self):
        pygame.init()
        pygame.display.set_caption("Цифровий двійник стенду: подвійний маятник (прошивка ESP32 у симуляції)")
        info = pygame.display.Info()
        self.width = min(1500, max(1000, int(info.current_w * 0.8)))
        self.height = min(950, max(680, int(info.current_h * 0.85)))
        self.screen = pygame.display.set_mode((self.width, self.height), pygame.RESIZABLE)
        self.clock = pygame.time.Clock()
        self.fullscreen = False
        self.sim = SimulationManager()
        geo = self.sim.params.geometry
        self.L1 = float(geo.get("L1", 0.31))
        self.L2 = 0.30
        self.model_scales = [1.0, 0.95, 1.05]
        self.model_idx = 0
        self.osc = Oscilloscope(0, 0, 330, 140)
        self.progress = ProgressBar(30, 130, 400, 16)
        self.gauge = TwistGauge(0, 0, 400, 18)
        self._layout()

    # ------------------------------------------------------------------
    def _layout(self):
        s = max(0.85, min(self.width / 1300.0, self.height / 800.0))
        self.scale = s
        fam = "DejaVu Sans,Ubuntu,Arial"
        self.font = pygame.font.SysFont(fam, max(13, int(15 * s)))
        self.font_title = pygame.font.SysFont(fam, max(17, int(20 * s)), bold=True)
        self.font_small = pygame.font.SysFont(fam, max(11, int(12 * s)))
        self.font_mono = pygame.font.SysFont("DejaVu Sans Mono,Consolas", max(12, int(14 * s)))

        panel_y = self.height - int(195 * s)
        top = int(165 * s)
        avail = panel_y - 10 - top
        self.origin_x = self.width // 2
        self.rail_y = top + avail // 2
        reach = self.L1 + self.L2
        rail_px = max(self.width * 0.30, min(self.width * 0.55, self.width - 2 * 380))
        self.ppm = int(min(rail_px / HW["RAIL_DISTANCE_M"], (avail / 2 - 10) / reach))
        self.osc.rect = pygame.Rect(self.width - 350, 20, 330, 140)
        self.gauge.rect = pygame.Rect(30, int(118 * s), int(420 * s), 16)
        self.panel_y = panel_y

        bw, bh = int(166 * s), int(30 * s)

        def btn(col, row, text, color, cb):
            c2 = tuple(min(255, v + 30) for v in color)
            return Button(30 + col * (bw + 10), panel_y + 12 + row * (bh + 8), bw, bh, text, color, c2, cb)

        sim = self.sim
        self.buttons = [
            btn(0, 0, "↑↑ Обидва вверх [1]", (45, 120, 210), lambda: sim.command(cl.CMD_SWINGUP)),
            btn(1, 0, "↑↓ 1-вверх 2-вниз [2]", (75, 110, 210), lambda: sim.command(cl.CMD_SWING_UD)),
            btn(2, 0, "↓↑ 1-вниз 2-вверх [3]", (125, 85, 200), lambda: sim.command(cl.CMD_SWING_DU)),
            btn(3, 0, "↓↓ Обидва вниз [4]", (60, 125, 165), lambda: sim.command(cl.CMD_MODE_DD)),
            btn(4, 0, "■ Стоп [X]", (150, 50, 50), lambda: sim.command(cl.CMD_ABORT)),
            btn(0, 1, "⌂ Хомінг [H]", (85, 95, 115), lambda: sim.command(cl.CMD_HOME)),
            btn(1, 1, "◎ Центр [C]", (35, 125, 95), lambda: sim.command(cl.CMD_SET_CENTER)),
            btn(2, 1, "± Сторона [F]", (90, 80, 140), lambda: sim.command(cl.CMD_FLIP_SIDE)),
            btn(3, 1, "≈ SysID [I]", (35, 125, 125), lambda: sim.command(cl.CMD_SYSID)),
            btn(4, 1, "↻ Скинути [R]", (85, 95, 115), sim.reset),
            btn(0, 2, "↖ Рукою ↑↑ [L]", (60, 120, 80), lambda: sim.hand_lift(True)),
            btn(1, 2, "↗ Рукою справа [P]", (120, 100, 50), lambda: sim.hand_lift(False)),
            btn(2, 2, "✋ Рукою ↑↓ [U]", (65, 115, 130), lambda: sim.hand_lift(True, cl.MODE_UP_DOWN)),
            btn(3, 2, "✋ Рукою ↓↑ [J]", (115, 90, 140), lambda: sim.hand_lift(True, cl.MODE_DOWN_UP)),
            btn(4, 2, "⟲ Розкрутити [↑]", (130, 70, 70), lambda: sim.kick(9.0, 9.0)),
            btn(0, 3, "← поштовх", (90, 80, 140), lambda: sim.kick(0.5)),
            btn(1, 3, "поштовх →", (90, 80, 140), lambda: sim.kick(-0.5)),
            btn(2, 3, "Модель [M]", (110, 100, 60), self.toggle_model),
            btn(3, 3, "Старт з −180° [B]", (110, 70, 110), sim.toggle_boot_side),
        ]

    def toggle_model(self):
        self.model_idx = (self.model_idx + 1) % len(self.model_scales)
        sc = self.model_scales[self.model_idx]
        self.sim.set_model_scale(sc)
        self.sim.events.append(f"Розбіжність моделі: справжні G1, G2 ×{sc:.2f}")

    def toggle_fullscreen(self):
        self.fullscreen = not self.fullscreen
        if self.fullscreen:
            info = pygame.display.Info()
            self.width, self.height = info.current_w, info.current_h
            self.screen = pygame.display.set_mode((self.width, self.height), pygame.FULLSCREEN)
        else:
            self.width, self.height = 1300, 820
            self.screen = pygame.display.set_mode((self.width, self.height), pygame.RESIZABLE)
        self._layout()

    # ------------------------------------------------------------------
    def run(self):
        keymap = {
            pygame.K_1: cl.CMD_SWINGUP, pygame.K_s: cl.CMD_SWINGUP,
            pygame.K_2: cl.CMD_SWING_UD, pygame.K_3: cl.CMD_SWING_DU,
            pygame.K_4: cl.CMD_MODE_DD, pygame.K_0: cl.CMD_MODE_DD,
            pygame.K_x: cl.CMD_ABORT, pygame.K_SPACE: cl.CMD_ABORT,
            pygame.K_h: cl.CMD_HOME, pygame.K_c: cl.CMD_SET_CENTER, pygame.K_i: cl.CMD_SYSID,
            pygame.K_f: cl.CMD_FLIP_SIDE,
        }
        running = True
        while running:
            dt = min(0.05, self.clock.tick(60) / 1000.0)
            for ev in pygame.event.get():
                if ev.type == pygame.QUIT:
                    running = False
                elif ev.type == pygame.VIDEORESIZE and not self.fullscreen:
                    self.width, self.height = ev.w, ev.h
                    self.screen = pygame.display.set_mode((self.width, self.height), pygame.RESIZABLE)
                    self._layout()
                elif ev.type == pygame.KEYDOWN:
                    if ev.key == pygame.K_ESCAPE:
                        running = False
                    elif ev.key == pygame.K_F11:
                        self.toggle_fullscreen()
                    elif ev.key in keymap:
                        self.sim.command(keymap[ev.key])
                    elif ev.key == pygame.K_r:
                        self.sim.reset()
                    elif ev.key == pygame.K_l:
                        self.sim.hand_lift(True)
                    elif ev.key == pygame.K_p:
                        self.sim.hand_lift(False)
                    elif ev.key == pygame.K_u:
                        self.sim.hand_lift(True, cl.MODE_UP_DOWN)
                    elif ev.key == pygame.K_j:
                        self.sim.hand_lift(True, cl.MODE_DOWN_UP)
                    elif ev.key == pygame.K_UP:
                        self.sim.kick(9.0, 9.0)
                    elif ev.key == pygame.K_LEFT:
                        self.sim.kick(0.5)
                    elif ev.key == pygame.K_RIGHT:
                        self.sim.kick(-0.5)
                    elif ev.key == pygame.K_m:
                        self.toggle_model()
                    elif ev.key == pygame.K_b:
                        self.sim.toggle_boot_side()
                for b in self.buttons:
                    b.handle_event(ev)

            self.sim.update(dt)
            tel = self.sim.telemetry
            pl = self.sim.plant
            self.osc.push(dev_from_vertical(pl["th1"]), dev_from_vertical(pl["th2"]), tel["x"] * 100.0)
            self._render(tel, pl)
            pygame.display.flip()
        pygame.quit()

    # ------------------------------------------------------------------
    def _render(self, tel, plant):
        scr = self.screen
        scr.fill((16, 20, 28))
        scr.blit(self.font_title.render("ЦИФРОВИЙ ДВІЙНИК СТЕНДУ — ПОДВІЙНИЙ МАЯТНИК", True, (240, 245, 255)), (30, 20))
        col = STATE_COLORS.get(tel["state"], (200, 200, 200))
        st_lbl = self.sim.state_name
        if tel["state"] in (cl.ST_SWINGUP, cl.ST_BALANCING):
            st_lbl += f"  {cl.mode_tag(tel['mode'])} ({cl.mode_name(tel['mode'])})"
        scr.blit(self.font.render(f"Стан: {st_lbl}", True, col), (30, 50))
        p = self.sim.params
        model_txt = (f"Модель: J1={p.J1 * 1e3:.2f}, J2={p.J2 * 1e3:.2f} г·м², G1={p.G1:.3f}, G2={p.G2:.3f} Н·м, "
                     f"κ={p.kappa:.3f}, τ={p.tau_act * 1000:.1f} мс")
        if self.model_scales[self.model_idx] != 1.0:
            model_txt += f"   | справжні G ×{self.model_scales[self.model_idx]:.2f}"
        scr.blit(self.font_small.render(model_txt, True, (150, 165, 190)), (30, 74))
        if tel["state"] == cl.ST_SWINGUP:
            self.progress.rect.topleft = (30, int(142 * self.scale))
            sw_dur = SWING_T_MAP.get(tel["mode"], 5.0)
            self.progress.draw(scr, min(1.0, tel["swing_t"] / sw_dur), self.font_small,
                               f"Підйом {cl.mode_tag(tel['mode'])}")

        self.gauge.draw(scr, self.font_small, math.degrees(plant["th1"]), math.degrees(HW["TWIST_GUARD_RAD"]),
                        math.degrees(HW["TWIST_LIMIT_RAD"]), tel["twist_guard"], tel["twist_fault"])

        # Рейка, стопери, межі
        ppm, oy, ox = self.ppm, self.rail_y, self.origin_x
        lim = HW["RAIL_CENTER_M"]
        l_px, r_px = int(ox - lim * ppm), int(ox + lim * ppm)
        pygame.draw.line(scr, (40, 48, 65), (l_px - 20, oy), (r_px + 20, oy), 10)
        pygame.draw.line(scr, (95, 110, 140), (l_px - 20, oy - 2), (r_px + 20, oy - 2), 2)
        for px in (l_px - 14, r_px):
            pygame.draw.rect(scr, (220, 50, 60), (px, oy - 24, 14, 48), border_radius=3)
        for xm, c in ((HW["X_SOFT_LIMIT_M"], (200, 90, 60)), (HW["X_DOWN_LIMIT_M"], (60, 120, 200))):
            for sgn in (-1, 1):
                px = int(ox + sgn * xm * ppm)
                pygame.draw.line(scr, c, (px, oy - 12), (px, oy + 12), 2)

        cw, ch = max(26, int(HW["CART_WIDTH_M"] * ppm)), max(18, int(HW["CART_WIDTH_M"] * ppm * 0.55))
        cx = int(ox + plant["x"] * ppm)
        pygame.draw.rect(scr, (45, 95, 160), (cx - cw // 2, oy - ch // 2, cw, ch), border_radius=4)
        ex = int(ox + tel["x"] * ppm)
        pygame.draw.rect(scr, (200, 220, 255), (ex - cw // 2, oy - ch // 2, cw, ch), 1, border_radius=4)

        # Ланки (конвенція стенду: θ > 0 — ланка в бік −X)
        th1, th2 = plant["th1"], plant["th2"]
        e = (int(cx - self.L1 * ppm * math.sin(th1)), int(oy - self.L1 * ppm * math.cos(th1)))
        tip = (int(e[0] - self.L2 * ppm * math.sin(th2)), int(e[1] - self.L2 * ppm * math.cos(th2)))
        link1_col = (255, 90, 90) if tel["twist_fault"] else ((255, 200, 70) if tel["twist_guard"] else (200, 215, 235))
        pygame.draw.line(scr, link1_col, (cx, oy), e, 6)
        pygame.draw.line(scr, (235, 160, 70), e, tip, 5)
        r = max(7, int(10 * self.scale))
        pygame.draw.circle(scr, (90, 100, 120), e, r)  # енкодер 2 у лікті
        pygame.draw.circle(scr, (255, 190, 100), tip, max(5, r - 3))
        pygame.draw.circle(scr, (30, 35, 45), (cx, oy), 6)

        lines = [
            f"X:  {tel['x'] * 100:+7.2f} см (справжнє {plant['x'] * 100:+.2f})",
            f"V:  {tel['v']:+7.3f} м/с   a: {tel['a']:+6.2f} м/с²",
            f"θ1: {math.degrees(tel['th1']):+7.1f}°  (з обертами)",
            f"θ2: {math.degrees(tel['th2']):+7.1f}°",
            f"ω1: {tel['w1']:+6.2f}  ω2: {tel['w2']:+6.2f} рад/с",
            f"Калібровано: {'так' if tel['homed'] else 'НІ'}",
        ]
        ix, iy = self.width - 350, 175
        pygame.draw.rect(scr, (20, 26, 38), (ix - 10, iy - 8, 340, len(lines) * 21 + 14), border_radius=6)
        for i, ln in enumerate(lines):
            scr.blit(self.font_mono.render(ln, True, (215, 230, 250)), (ix, iy + i * 21))

        ey = self.panel_y - 6 * 17 - 8
        for i, ln in enumerate(list(self.sim.events)[-6:]):
            scr.blit(self.font_small.render(ln, True, (170, 185, 205)), (30, ey + i * 17))

        self.osc.draw(scr, self.font_small)
        for b in self.buttons:
            b.draw(scr, self.font)


if __name__ == "__main__":
    DoublePendulumApp().run()
