"""
Картинки для презентації (етап 2) у стилі слайдів Canva: прозоре тло,
світлий текст, бежеві стрілки. Запуск з кореня проєкту:

    ./venv/bin/python docs/img/slides/make_slides_img.py

Шрифт: MontserratS-*.ttf (статичні накреслення Montserrat) у FONT_DIR,
інакше — DejaVu Sans.
"""

import os
import sys
from pathlib import Path

import numpy as np

os.environ.setdefault("MPLCONFIGDIR", "/tmp/matplotlib")
import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib import font_manager as fm  # noqa: E402
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch  # noqa: E402

ROOT = Path(__file__).resolve().parents[3]
OUT = Path(__file__).resolve().parent
FONT_DIR = Path(os.environ.get("FONT_DIR", OUT / "fonts"))

FAMILY = "DejaVu Sans"
if FONT_DIR.exists():
    for f in FONT_DIR.glob("MontserratS-*.ttf"):
        fm.fontManager.addfont(str(f))
    FAMILY = "MontserratS"
plt.rcParams["font.family"] = [FAMILY, "DejaVu Sans"]  # DejaVu — для ω, φ

TEXT = "#ffffff"
MUTED = "#a9b3c2"
ACCENT = "#d2b99a"
BOX = "#dfe6f0"
BOX_TXT = "#141a24"
DARK = "#11161f"
BLUE = "#3432c7"
BLUE_L = "#7d8bff"
ORANGE = "#f0a35e"


def canvas(w, h):
    fig = plt.figure(figsize=(w / 100, h / 100), dpi=100)
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, w)
    ax.set_ylim(h, 0)
    ax.axis("off")
    return fig, ax


def save(fig, name):
    p = OUT / name
    fig.savefig(p, dpi=200, transparent=True)
    plt.close(fig)
    print("✓", p.relative_to(ROOT))


def box(ax, cx, cy, w, h, title, sub=None, kind="light", tsize=21, ssize=14):
    fc, tc, sc, ec = {
        "light": (BOX, BOX_TXT, "#4a5568", BOX),
        "accent": (BLUE, TEXT, "#cfd3ff", "#6e6cf0"),
        "dark": (DARK, TEXT, MUTED, ACCENT),
    }[kind]
    p = FancyBboxPatch((cx - w / 2, cy - h / 2), w, h,
                       boxstyle="round,pad=0,rounding_size=22",
                       fc=fc, ec=ec, lw=1.6, zorder=3)
    ax.add_patch(p)
    if sub:
        ax.text(cx, cy - h * 0.13, title, ha="center", va="center", color=tc,
                fontsize=tsize, fontweight="medium", zorder=4)
        ax.text(cx, cy + h * 0.22, sub, ha="center", va="center", color=sc,
                fontsize=ssize, zorder=4, linespacing=1.3)
    else:
        ax.text(cx, cy, title, ha="center", va="center", color=tc,
                fontsize=tsize, fontweight="medium", zorder=4, linespacing=1.3)
    return p


def label(ax, x, y, text, size=13):
    ax.text(x, y, text, ha="center", va="center", color=TEXT, fontsize=size,
            zorder=6, linespacing=1.25,
            bbox=dict(boxstyle="round,pad=0.45,rounding_size=0.6", fc=DARK,
                      ec="#3a4252", lw=1))


def arrow(ax, pa, pb, text=None, rad=0.0, lpos=0.5, loff=(0, 0), both=False,
          dashed=False, size=13, at=None):
    (xa, ya), (xb, yb) = pa.get_center(), pb.get_center()
    a = FancyArrowPatch(posA=(xa, ya), posB=(xb, yb), patchA=pa, patchB=pb,
                        connectionstyle=f"arc3,rad={rad}",
                        arrowstyle="<|-|>" if both else "-|>",
                        mutation_scale=22, lw=2.2, color=ACCENT, zorder=2,
                        shrinkA=4, shrinkB=4, linestyle="--" if dashed else "-")
    ax.add_patch(a)
    if text and at is not None:
        label(ax, at[0], at[1], text, size)
    elif text:
        # точка на дузі arc3: середина хорди + зсув по нормалі
        mx, my = xa + (xb - xa) * lpos, ya + (yb - ya) * lpos
        dx, dy = xb - xa, yb - ya
        k = 4 * lpos * (1 - lpos)
        mx += rad * dy * k
        my -= rad * dx * k
        label(ax, mx + loff[0], my + loff[1], text, size)


def get_center(self):
    x, y, w, h = self.get_x(), self.get_y(), self.get_width(), self.get_height()
    return (x + w / 2, y + h / 2)


FancyBboxPatch.get_center = get_center


# =============================================================================
# 1. Залізо
# =============================================================================
def hardware():
    W, H = 1800, 860
    fig, ax = canvas(W, H)
    esp = box(ax, 820, 400, 470, 330, "", kind="accent")
    ax.text(820, 285, "ESP32", ha="center", color=TEXT, fontsize=30, fontweight="semibold", zorder=5)
    lines = [
        ("Ядро 1:", "керування 500 разів/с"),
        ("Ядро 0:", "зв'язок з ПК, телеметрія"),
        ("LEDC:", "апаратно генерує кроки"),
        ("PCNT:", "рахує кроки й енкодер"),
    ]
    for i, (a, b) in enumerate(lines):
        y = 335 + i * 50
        ax.text(625, y, a, ha="left", va="center", color="#cfd3ff", fontsize=16, zorder=5)
        ax.text(735, y, b, ha="left", va="center", color=TEXT, fontsize=16, zorder=5)

    pc = box(ax, 170, 400, 270, 150, "ПК", "cli_control.py\nsys_id.py · симулятор", tsize=24, ssize=13)
    psu = box(ax, 1560, 95, 330, 100, "Блок живлення", "24 В", tsize=19)
    drv = box(ax, 1560, 280, 330, 120, "Драйвер TB6560", "струм в обмотки", tsize=20)
    mot = box(ax, 1560, 470, 330, 120, "Двигун NEMA 17", "KS 42BYGHW811", tsize=20)
    cart = box(ax, 1560, 680, 330, 130, "Візок + маятник", "пас · рейка 84.5 см", kind="dark", tsize=20)
    enc = box(ax, 1060, 760, 330, 120, "Енкодер LPD3806", "2400 позицій / оберт", tsize=19)
    stp = box(ax, 560, 760, 330, 120, "2 кінцевики", "лівий · правий", tsize=19)

    arrow(ax, pc, esp, "USB / UART", both=True)
    arrow(ax, psu, drv)
    arrow(ax, esp, drv, "STEP · DIR · EN", at=(1215, 312))
    arrow(ax, drv, mot, "фази A, B")
    arrow(ax, mot, cart, "пас")
    arrow(ax, cart, enc, "кут маятника", dashed=True, at=(1310, 715))
    arrow(ax, enc, esp, "A / B", at=(985, 640))
    arrow(ax, stp, esp, "0 В = натиснуто", at=(625, 640))
    save(fig, "hardware.png")


# =============================================================================
# 2. Автомат станів
# =============================================================================
def state_machine():
    W, H = 1800, 900
    fig, ax = canvas(W, H)
    bw, bh = 300, 112
    seek = box(ax, 190, 150, bw, bh, "Пошук стопера", "HOMING_SEEK")
    cent = box(ax, 190, 470, bw, bh, "Виїзд у центр", "HOMING_CENTER")
    zero = box(ax, 640, 470, bw, bh, "Гасіння внизу", "ZEROING")
    sysid = box(ax, 640, 150, bw, bh, "SysID", "3 тестові рухи")
    wait = box(ax, 1100, 150, bw, bh, "Очікування", "WAITING")
    swing = box(ax, 1590, 150, bw, bh, "Підйом", "траєкторія + TVLQR", kind="accent")
    bal = box(ax, 1590, 750, bw, bh, "Баланс", "LQR", kind="accent")
    stop = box(ax, 1100, 750, bw, bh, "Плавна зупинка", "STOPPING")

    ax.plot([190], [42], "o", ms=14, color=ACCENT, zorder=5)
    ax.annotate("", xy=(190, 92), xytext=(190, 50),
                arrowprops=dict(arrowstyle="-|>", color=ACCENT, lw=2.2, mutation_scale=22))
    ax.text(215, 50, "ввімкнення", color=MUTED, fontsize=14, va="center")

    arrow(ax, seek, cent, "стопер знайдено")
    arrow(ax, cent, zero, "у центрі")
    arrow(ax, zero, wait, "спокій 0.5 с", rad=-0.12, at=(790, 285))
    arrow(ax, wait, zero, "збурили", rad=-0.12, at=(912, 330))
    arrow(ax, wait, sysid, "команда I")
    arrow(ax, sysid, zero, "3 тріали")
    arrow(ax, wait, swing, "команда S")
    arrow(ax, swing, bal, "зловили вгорі")
    arrow(ax, swing, stop, "відхилення від плану\nабо межа рейки", lpos=0.45)
    arrow(ax, bal, stop, "впав · межа · X")
    arrow(ax, stop, zero, "зупинився")
    # «підняли рукою»: обхід знизу під «Плавною зупинкою»
    ax.plot([560, 560, 1530, 1530], [526, 865, 865, 812], color=ACCENT, lw=2.2, zorder=2,
            solid_joinstyle="round")
    ax.annotate("", xy=(1530, 808), xytext=(1530, 840),
                arrowprops=dict(arrowstyle="-|>", color=ACCENT, lw=2.2, mutation_scale=22))
    label(ax, 800, 865, "маятник підняли рукою")
    save(fig, "state_machine.png")


# =============================================================================
# 3. Архітектура коду
# =============================================================================
def architecture():
    W, H = 1800, 800
    fig, ax = canvas(W, H)
    core = box(ax, 900, 140, 600, 160, "controller.c", "ядро керування — один файл C\nавтомат станів · оцінювач · LQR · TVLQR",
               kind="accent", tsize=30, ssize=15)
    par = box(ax, 230, 140, 330, 130, "Параметри з SysID", "→ K і траєкторія\n(генеруються)", kind="dark", tsize=18, ssize=14)
    esp = box(ax, 420, 430, 520, 140, "ESP32 — прошивка", "датчики → ядро → двигун, 500 Гц", tsize=22, ssize=15)
    pc = box(ax, 1365, 430, 520, 140, "ПК — через ctypes", "те саме ядро + модель стенду", tsize=22, ssize=15)
    stand = box(ax, 420, 680, 380, 110, "Реальний стенд", kind="dark", tsize=20)
    chips = []
    names = ["Симулятор", "Автотест\n9 моделей", "SysID", "Віртуальний\nстенд"]
    for i, n in enumerate(names):
        chips.append(box(ax, 1035 + i * 220, 680, 200, 110, n, kind="dark", tsize=16))
    arrow(ax, par, core)
    arrow(ax, core, esp, rad=0.12)
    arrow(ax, core, pc, rad=-0.12)
    arrow(ax, esp, stand)
    for c in chips:
        arrow(ax, pc, c)
    save(fig, "architecture.png")


# =============================================================================
# 4. Баги заліза
# =============================================================================
def bugs():
    W, H = 1760, 760
    fig, ax = canvas(W, H)
    cols = [(40, "Що бачили"), (610, "Причина"), (1180, "Рішення")]
    colw = 540
    for x, t in cols:
        ax.text(x + 20, 40, t.upper(), color=ACCENT, fontsize=17, fontweight="medium", va="center")
    rows = [
        ("Після руху «низ» маятника\nз'їжджав на 60°",
         "Нуль енкодера скидався,\nпоки маятник ще хитався",
         "Нуль — лише в спокої\n+ автокорекція внизу"),
        ("Центр рейки поступово\n«пливе»",
         "Позицію рахували з команд,\nа не з реально виданих кроків",
         "Лічильник реальних кроків\n+ калібрування на стопері"),
        ("Коливання внизу\nдовго не гаснуть",
         "Регулятор змінював частоту\nколивань, а не енергію",
         "Гасіння за енергією:\na = K·ω·cos φ"),
    ]
    for r, row in enumerate(rows):
        y = 95 + r * 220
        for c, (x, _) in enumerate(cols):
            kind_fc = BOX if c == 2 else DARK
            ec = BOX if c == 2 else "#3a4252"
            p = FancyBboxPatch((x, y), colw, 185, boxstyle="round,pad=0,rounding_size=22",
                               fc=kind_fc, ec=ec, lw=1.4, zorder=2)
            ax.add_patch(p)
            ax.text(x + 30, y + 92, row[c], color=BOX_TXT if c == 2 else TEXT, fontsize=19,
                    va="center", ha="left", linespacing=1.35, zorder=3,
                    fontweight="medium" if c == 2 else "normal")
            if c < 2:
                ax.annotate("", xy=(x + colw + 28, y + 92), xytext=(x + colw + 4, y + 92),
                            arrowprops=dict(arrowstyle="-|>", color=ACCENT, lw=2.2, mutation_scale=20))
    save(fig, "bugs.png")


# =============================================================================
# 5. Графіки
# =============================================================================
def style_axes(ax):
    ax.set_facecolor("none")
    for s in ax.spines.values():
        s.set_color("#5a6475")
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)
    ax.tick_params(colors=MUTED, labelsize=13)
    ax.yaxis.label.set_color(MUTED)
    ax.xaxis.label.set_color(MUTED)
    ax.grid(color="#2a3140", lw=0.8)


def sysid_chart():
    sys.path.insert(0, str(ROOT))
    import sys_id as S  # noqa: E402
    from params import load_params  # noqa: E402

    trials = np.load(ROOT / "sysid_data/sysid_20261115_135350.npz", allow_pickle=True)["trials"].item()
    p = load_params()
    g = [p.omega0_sq, p.kappa, p.d_visc, p.c_coul, p.tau_act]
    fig, axes = plt.subplots(2, 1, figsize=(10, 7.2), dpi=100)
    fig.patch.set_alpha(0)
    spec = [(1, "Резонанс + вільне згасання", (0, 11)), (3, "Переїзди ±5 см", (0, 9))]
    for ax, (k, title, xl) in zip(axes, spec):
        rms, r2, sim, _ = S.score(trials, g, {}, k)
        tr = trials[k]
        t = np.arange(len(tr["ticks"])) * tr["dt"]
        ax.plot(t, np.degrees(tr["ticks"] * S.RPT), color=BLUE_L, lw=2.6, label="Стенд")
        ax.plot(t, np.degrees(sim), color=ORANGE, lw=1.8, ls="--", label="Модель")
        style_axes(ax)
        ax.set_xlim(*xl)
        ax.set_ylabel("кут, °", fontsize=14)
        ax.set_title(f"{title}   ·   похибка {rms:.2f}°", color=TEXT, fontsize=17, loc="left", pad=10)
    axes[0].legend(loc="lower right", bbox_to_anchor=(1.0, 1.0), ncol=2, frameon=False,
                   labelcolor=TEXT, fontsize=14)
    axes[1].set_xlabel("час, с", fontsize=14)
    fig.tight_layout(h_pad=2.0)
    save(fig, "sysid.png")


def trajectory_chart():
    old = np.load(OUT / "old_traj.npz") if (OUT / "old_traj.npz").exists() else None
    if old is None:
        import subprocess
        import io
        raw = subprocess.run(["git", "show", "0d0d694:single_pendulum/mpc_trajectory.npz"],
                             cwd=ROOT, capture_output=True, check=True).stdout
        old = np.load(io.BytesIO(raw))
    new = np.load(ROOT / "single_pendulum/swingup_trajectory.npz")
    t_o, v_o = old["time"], old["v"]
    a_o = np.gradient(v_o, t_o)
    t_n, a_n, v_n = new["t"], new["a"], new["v"]

    fig, axes = plt.subplots(2, 1, figsize=(10, 7.2), dpi=100, sharex=True)
    fig.patch.set_alpha(0)
    ax = axes[0]
    ax.plot(t_o, a_o, color=ORANGE, lw=2.2, label=f"Було: до {np.abs(a_o).max():.1f} м/с²")
    ax.plot(t_n, a_n, color=BLUE_L, lw=2.6, label=f"Стало: до {np.abs(a_n).max():.1f} м/с²")
    style_axes(ax)
    ax.set_ylabel("прискорення, м/с²", fontsize=14)
    ax.legend(loc="upper right", frameon=False, labelcolor=TEXT, fontsize=14)
    ax = axes[1]
    ax.plot(t_o, v_o, color=ORANGE, lw=2.2, label=f"Було: до {np.abs(v_o).max():.2f} м/с")
    ax.plot(t_n, v_n, color=BLUE_L, lw=2.6, label=f"Стало: до {np.abs(v_n).max():.2f} м/с")
    style_axes(ax)
    ax.set_ylabel("швидкість, м/с", fontsize=14)
    ax.set_xlabel("час, с", fontsize=14)
    ax.legend(loc="upper right", frameon=False, labelcolor=TEXT, fontsize=14)
    fig.tight_layout(h_pad=1.5)
    save(fig, "trajectory.png")


if __name__ == "__main__":
    hardware()
    state_machine()
    architecture()
    bugs()
    sysid_chart()
    trajectory_chart()
