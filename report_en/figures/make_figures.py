"""
Generates every figure used by report_en/main.tex (English labels, white background,
sized for an IEEE two-column page) and prints the numbers quoted in the text.

Run from the project root:

    ./venv/bin/python report_en/figures/make_figures.py
"""

import copy
import os
import sys
from pathlib import Path

import numpy as np

os.environ.setdefault("MPLCONFIGDIR", "/tmp/matplotlib")
import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
OUT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))

plt.rcParams.update({
    "font.family": "DejaVu Sans",
    "font.size": 7,
    "axes.titlesize": 7,
    "axes.labelsize": 7,
    "xtick.labelsize": 6.5,
    "ytick.labelsize": 6.5,
    "legend.fontsize": 6.5,
    "axes.linewidth": 0.6,
    "pdf.fonttype": 42,
})

INK = "#1b2333"
MUTED = "#5a6475"
BOX = "#e9eef5"
EDGE = "#9aa6b8"
ACC = "#3432c7"
ARROW = "#555b66"
BLUE = "#2f55d4"
ORANGE = "#e07b1a"
GREY = "#8a8f99"


def save(fig, name):
    p = OUT / name
    fig.savefig(p, bbox_inches="tight", pad_inches=0.02)
    plt.close(fig)
    print("  wrote", p.relative_to(ROOT))


# =============================================================================
# Diagram helpers (coordinates in abstract units, y grows downwards)
# =============================================================================
def canvas(w_in, h_in, W, H):
    fig = plt.figure(figsize=(w_in, h_in))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, W)
    ax.set_ylim(H, 0)
    ax.axis("off")
    return fig, ax


def box(ax, cx, cy, w, h, title, sub=None, kind="light", ts=8, ss=6.3):
    fc, tc, sc, ec = {
        "light": (BOX, INK, MUTED, EDGE),
        "accent": (ACC, "white", "#d6d8ff", ACC),
        "plain": ("white", INK, MUTED, INK),
    }[kind]
    p = FancyBboxPatch((cx - w / 2, cy - h / 2), w, h,
                       boxstyle="round,pad=0,rounding_size=18", fc=fc, ec=ec, lw=0.8, zorder=3)
    ax.add_patch(p)
    if sub:
        ax.text(cx, cy - h * 0.15, title, ha="center", va="center", color=tc, fontsize=ts,
                fontweight="bold", zorder=4)
        ax.text(cx, cy + h * 0.21, sub, ha="center", va="center", color=sc, fontsize=ss,
                zorder=4, linespacing=1.15)
    else:
        ax.text(cx, cy, title, ha="center", va="center", color=tc, fontsize=ts,
                fontweight="bold", zorder=4, linespacing=1.15)
    return p


def label(ax, x, y, text, size=6):
    ax.text(x, y, text, ha="center", va="center", color=INK, fontsize=size, zorder=6,
            linespacing=1.1,
            bbox=dict(boxstyle="round,pad=0.25", fc="white", ec=EDGE, lw=0.5))


def arrow(ax, pa, pb, text=None, at=None, rad=0.0, both=False, dashed=False):
    ca = (pa.get_x() + pa.get_width() / 2, pa.get_y() + pa.get_height() / 2)
    cb = (pb.get_x() + pb.get_width() / 2, pb.get_y() + pb.get_height() / 2)
    a = FancyArrowPatch(posA=ca, posB=cb, patchA=pa, patchB=pb,
                        connectionstyle=f"arc3,rad={rad}",
                        arrowstyle="<|-|>" if both else "-|>", mutation_scale=8, lw=0.9,
                        color=ARROW, zorder=2, shrinkA=2, shrinkB=2,
                        linestyle="--" if dashed else "-")
    ax.add_patch(a)
    if text:
        if at is None:
            at = ((ca[0] + cb[0]) / 2, (ca[1] + cb[1]) / 2)
        label(ax, at[0], at[1], text)


# =============================================================================
# 1. Hardware block diagram
# =============================================================================
# Section 1. Hardware block diagram
# =============================================================================
def fig_hardware():
    fig, ax = canvas(7.0, 3.4, 1800, 900)
    esp = box(ax, 820, 360, 500, 330, "", kind="accent")
    ax.text(820, 238, "ESP32 (ESP-IDF, 240 MHz)", ha="center", color="white", fontsize=9,
            fontweight="bold", zorder=5)
    rows = [("Core 1:", "control loop, 500 Hz"), ("Core 0:", "commands, telemetry, logs"),
            ("LEDC:", "STEP pulses, 20 Hz–15 kHz"), ("PCNT:", "2 encoders + step count")]
    for i, (a, b) in enumerate(rows):
        y = 296 + i * 50
        ax.text(605, y, a, color="#d6d8ff", fontsize=6.8, va="center", zorder=5)
        ax.text(700, y, b, color="white", fontsize=6.8, va="center", zorder=5)
    pc = box(ax, 160, 360, 260, 150, "PC", "CLI, SysID,\nsimulator")
    psu = box(ax, 1570, 75, 330, 95, "Bench supply", "24 V")
    drv = box(ax, 1570, 245, 330, 115, "TB6560 driver", "half-step, STEP/DIR")
    mot = box(ax, 1570, 425, 330, 115, "NEMA 17 stepper", "KS 42BYGHW811, 1.8°/step")
    cart = box(ax, 1570, 625, 330, 125, "Cart + 2 links", "belt drive, 84.5 cm rail",
               kind="plain")
    enc1 = box(ax, 1180, 800, 370, 120, "Encoder 1: LPD3806",
               "pivot θ1, 2400 counts/rev")
    enc2 = box(ax, 720, 800, 370, 120, "Encoder 2: GTS06",
               "elbow θ2 − θ1, 8000 counts/rev")
    stp = box(ax, 260, 800, 330, 120, "2 limit switches", "active-LOW, 3.3 V")
    arrow(ax, pc, esp, "USB / UART", both=True)
    arrow(ax, psu, drv)
    arrow(ax, esp, drv, "STEP, DIR, EN\nGPIO 18/19/21", at=(1210, 280))
    arrow(ax, drv, mot, "phases A, B")
    arrow(ax, mot, cart, "belt")
    arrow(ax, cart, enc1, "link angles", dashed=True, at=(1440, 712))
    arrow(ax, enc1, esp, "A/B: GPIO 16/17", at=(1030, 640))
    arrow(ax, enc2, esp, "A/B: GPIO 25/26", at=(760, 640))
    arrow(ax, stp, esp, "GPIO 32/33", at=(470, 640))
    save(fig, "fig_hardware.pdf")


# =============================================================================
# Section 2. Side view of the plant with dimensions (to scale, cm)
# =============================================================================
def _dim(ax, x0, y0, x1, y1, text, off=(0, 0), rot=0, size=6.3):
    ax.annotate("", xy=(x1, y1), xytext=(x0, y0),
                arrowprops=dict(arrowstyle="<|-|>", color=INK, lw=0.6, mutation_scale=6,
                                shrinkA=0, shrinkB=0))
    ax.text((x0 + x1) / 2 + off[0], (y0 + y1) / 2 + off[1], text, ha="center", va="center",
            fontsize=size, color=INK, rotation=rot,
            bbox=dict(boxstyle="round,pad=0.15", fc="white", ec="none"))


def fig_plant():
    from matplotlib.patches import Rectangle, Circle
    fig = plt.figure(figsize=(3.45, 2.85))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(-52, 52)
    ax.set_ylim(-17, 70)
    ax.set_aspect("equal")
    ax.axis("off")
    half = 84.5 / 2
    # rail and limit switches
    ax.add_patch(Rectangle((-half - 3, -1.2), 2 * half + 6, 2.4, fc=BOX, ec=EDGE, lw=0.6))
    for sx in (-half, half):
        ax.add_patch(Rectangle((sx - (1.6 if sx > 0 else 0), 1.2), 1.6, 3.2, fc=GREY, ec=INK,
                               lw=0.5))
    ax.text(-half + 0.8, 6.3, "left\nswitch", ha="center", fontsize=5.6, color=MUTED)
    ax.text(half - 0.8, 6.3, "right\nswitch", ha="center", fontsize=5.6, color=MUTED)
    # cart at the center
    ax.add_patch(Rectangle((-2.3, 1.2), 4.6, 3.6, fc=ACC, ec=ACC, lw=0.6))
    ax.text(5.5, 3.0, "cart", fontsize=6, color=INK, va="center")
    # links upright (link 1: pivot-to-elbow 31 cm, link 2: 30 cm)
    pivot, elbow, tip = 4.8, 4.8 + 31.0, 4.8 + 31.0 + 30.0
    ax.plot([0, 0], [pivot, elbow], color=INK, lw=2.4, solid_capstyle="round")
    ax.plot([0, 0], [elbow, tip], color=ORANGE, lw=2.0, solid_capstyle="round")
    ax.add_patch(Circle((0, pivot), 1.1, fc="white", ec=INK, lw=0.7, zorder=5))
    ax.add_patch(Rectangle((-1.6, elbow - 1.6), 3.2, 3.2, fc=GREY, ec=INK, lw=0.6, zorder=5))
    ax.text(-3.0, pivot + 1.5, "encoder 1", ha="right", fontsize=5.8, color=MUTED)
    ax.text(-3.0, elbow, "encoder 2", ha="right", fontsize=5.8, color=MUTED, va="center")
    ax.text(2.2, (pivot + elbow) / 2, "link 1\n178 g", fontsize=6, color=INK, va="center")
    ax.text(2.2, (elbow + tip) / 2, "link 2\n148 g", fontsize=6, color=ORANGE, va="center")
    # dimensions
    _dim(ax, 17, pivot, 17, elbow, "≈31 cm (axis to axis)", rot=90)
    _dim(ax, 17, elbow, 17, tip, "30 cm", rot=90)
    _dim(ax, -half, -5.5, half, -5.5, "84.5 cm between limit switches")
    _dim(ax, -half + 2.3, -12, half - 2.3, -12, "cart travel 79.9 cm  (x = ±39.95 cm)")
    ax.plot([0, 0], [-14, -1.2], color=MUTED, lw=0.5, ls=":")
    ax.text(0, -15.8, "x = 0", ha="center", fontsize=5.8, color=MUTED)
    save(fig, "fig_plant.pdf")


# =============================================================================
# Section 3. Notation: coordinates, angles, geometry
# =============================================================================
def _offset_dim(ax, p0, p1, off, text, label_off):
    """Dimension line parallel to p0-p1, shifted by `off` along the normal n = (-dy, dx)."""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    d = (p1 - p0) / np.hypot(*(p1 - p0))
    n = np.array([-d[1], d[0]])
    q0, q1 = p0 + off * n, p1 + off * n
    for p, q in ((p0, q0), (p1, q1)):
        e = q + 0.012 * np.sign(off) * n
        ax.plot([p[0], e[0]], [p[1], e[1]], color=MUTED, lw=0.4)
    ax.annotate("", xy=q1, xytext=q0,
                arrowprops=dict(arrowstyle="<|-|>", color=INK, lw=0.6, mutation_scale=6,
                                shrinkA=0, shrinkB=0))
    m = (q0 + q1) / 2 + label_off * n
    ax.text(m[0], m[1], text, fontsize=7.5, ha="center", va="center", color=INK)


def _arc(ax, c, r, a0, a1, text, tr, size=7.5, color=INK):
    t = np.linspace(np.radians(a0), np.radians(a1), 40)
    ax.plot(c[0] + r * np.cos(t), c[1] + r * np.sin(t), color=color, lw=0.7)
    ax.annotate("", xy=(c[0] + r * np.cos(t[-1]), c[1] + r * np.sin(t[-1])),
                xytext=(c[0] + r * np.cos(t[-3]), c[1] + r * np.sin(t[-3])),
                arrowprops=dict(arrowstyle="-|>", color=color, lw=0.7, mutation_scale=6))
    ax.text(tr[0], tr[1], text, fontsize=size, color=color, ha="center", va="center")


def fig_notation():
    from matplotlib.patches import Rectangle, Circle
    fig = plt.figure(figsize=(3.45, 3.55))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(-0.40, 0.33)
    ax.set_ylim(-0.115, 0.56)
    ax.set_aspect("equal")
    ax.axis("off")
    xc = 0.11                               # cart position
    th1, th2 = np.radians(22), np.radians(48)
    L1, l1, l2, L2 = 0.31, 0.23, 0.15, 0.30
    pv = np.array([xc, 0.0])
    el = pv + L1 * np.array([-np.sin(th1), np.cos(th1)])
    tip = el + L2 * np.array([-np.sin(th2), np.cos(th2)])
    c1 = pv + l1 * np.array([-np.sin(th1), np.cos(th1)])
    c2 = el + l2 * np.array([-np.sin(th2), np.cos(th2)])
    # rail, origin, cart
    ax.plot([-0.38, 0.28], [-0.035, -0.035], color=EDGE, lw=2.2, solid_capstyle="butt")
    ax.add_patch(Rectangle((xc - 0.035, -0.03), 0.07, 0.03, fc=ACC, ec=ACC))
    ax.plot([0, 0], [-0.075, -0.02], color=MUTED, lw=0.6, ls=":")
    ax.text(0, -0.095, "x = 0 (rail center)", ha="center", fontsize=5.8, color=MUTED)
    ax.annotate("", xy=(xc, -0.06), xytext=(0, -0.06),
                arrowprops=dict(arrowstyle="-|>", color=INK, lw=0.7, mutation_scale=7))
    ax.text(xc / 2, -0.047, "x", fontsize=7.5, ha="center", style="italic")
    ax.annotate("", xy=(xc + 0.13, -0.015), xytext=(xc + 0.045, -0.015),
                arrowprops=dict(arrowstyle="-|>", color=ORANGE, lw=1.0, mutation_scale=8))
    ax.text(xc + 0.137, -0.015, "a = ẍ", fontsize=7, color=ORANGE, va="center")
    ax.annotate("", xy=(0.25, 0.40), xytext=(0.25, 0.50),
                arrowprops=dict(arrowstyle="-|>", color=MUTED, lw=0.8, mutation_scale=7))
    ax.text(0.262, 0.45, "g", fontsize=7.5, color=MUTED, style="italic", va="center")
    # vertical references
    ax.plot([pv[0], pv[0]], [0, 0.20], color=MUTED, lw=0.5, ls="--")
    ax.plot([el[0], el[0]], [el[1], el[1] + 0.17], color=MUTED, lw=0.5, ls="--")
    # links
    ax.plot(*zip(pv, el), color=INK, lw=2.4, solid_capstyle="round")
    ax.plot(*zip(el, tip), color=BLUE, lw=2.0, solid_capstyle="round")
    ax.add_patch(Circle(pv, 0.009, fc="white", ec=INK, lw=0.7, zorder=5))
    ax.add_patch(Circle(el, 0.009, fc="white", ec=INK, lw=0.7, zorder=5))
    for c, name, lp in ((c1, "$m_1,\\ J_{1p}$", (0.175, 0.265)),
                        (c2, "$m_2,\\ J_{2p}$", (0.035, 0.525))):
        ax.add_patch(Circle(c, 0.008, fc=ORANGE, ec=INK, lw=0.5, zorder=6))
        ax.plot([c[0], lp[0] - 0.035], [c[1], lp[1] - 0.008], color=MUTED, lw=0.4)
        ax.text(lp[0], lp[1], name, fontsize=7, va="center", ha="center")
    ax.text(pv[0] + 0.015, pv[1] + 0.012, "pivot", fontsize=5.8, color=MUTED)
    ax.text(el[0] + 0.015, el[1] - 0.014, "elbow", fontsize=5.8, color=MUTED)
    # angles (counterclockwise from upward vertical)
    _arc(ax, pv, 0.12, 90, 90 + 22, r"$\theta_1$", (pv[0] - 0.02, pv[1] + 0.152))
    _arc(ax, el, 0.11, 90, 90 + 48, r"$\theta_2$", (el[0] - 0.035, el[1] + 0.135))
    # lengths: normal n = (-cos, -sin) points down-left, so negative offsets go up-right
    _offset_dim(ax, pv, el, -0.085, "$L_1$", -0.022)
    _offset_dim(ax, pv, c1, 0.045, "$l_1$", 0.025)
    _offset_dim(ax, el, c2, 0.04, "$l_2$", 0.025)
    save(fig, "fig_notation.pdf")


# =============================================================================
# Section 4. Identification: measured vs. model for the three SysID motions
# =============================================================================
def fig_sysid():
    sys.path.insert(0, str(ROOT / "double_pendulum"))
    import sys_id as S
    from params import load_params
    p = load_params()
    trials = np.load(ROOT / p.sysid_info["source"], allow_pickle=True)["trials"].item()
    titles = {1: "Motion 1: slow-mode resonance + free decay",
              2: "Motion 2: chirp 0.4–2.4 Hz",
              3: "Motion 3: moves to ±5 cm"}
    fig, axes = plt.subplots(3, 2, figsize=(7.1, 4.3), sharex="row")
    for row, k in zip(axes, sorted(trials)):
        tr = trials[k]
        rms1, rmsb, s1, sb = S.score(trials, p, {}, k)
        m1, mb = S.measured(tr)
        t = np.arange(len(m1)) * tr["dt"]
        row[0].plot(t, np.degrees(m1 - np.pi), color=BLUE, lw=1.2, label="bench")
        row[0].plot(t, np.degrees(s1 - np.pi), "--", color=ORANGE, lw=1.0,
                    label=f"model ({rms1:.2f}° RMS)")
        row[1].plot(t, np.degrees(mb), color=BLUE, lw=1.2, label="bench")
        row[1].plot(t, np.degrees(sb), "--", color=ORANGE, lw=1.0,
                    label=f"model ({rmsb:.2f}° RMS)")
        row[0].set_ylabel("link 1 from bottom [°]")
        row[1].set_ylabel(r"$\theta_2-\theta_1$ [°]")
        for a in row:
            a.set_title(titles[k])
            a.legend(loc="upper right")
            a.grid(alpha=0.25, lw=0.4)
        print(f"  motion {k}: RMS link 1 {rms1:.3f}°, elbow {rmsb:.3f}°")
    for a in axes[-1]:
        a.set_xlabel("time [s]")
    fig.tight_layout(h_pad=0.6, w_pad=1.0)
    save(fig, "fig_sysid.pdf")


# =============================================================================
# Section 6. Control system: offline (PC) and online (ESP32) parts
# =============================================================================
def fig_control():
    from matplotlib.patches import Rectangle
    fig, ax = canvas(7.1, 3.75, 1800, 950)
    # two bands
    for y0, h, txt in ((20, 400, "PC  —  offline, computed once before flashing"),
                       (450, 480, "ESP32  —  online, every 2 ms (500 Hz)")):
        ax.add_patch(Rectangle((15, y0), 1770, h, fc="#f6f8fb", ec=EDGE, lw=0.6, ls="--",
                               zorder=0))
        ax.text(35, y0 + 28, txt, fontsize=7, color=MUTED, fontweight="bold", va="center")
    # offline
    mdl = box(ax, 215, 220, 300, 130, "Identified model", "equations of motion\n+ SysID parameters")
    opt = box(ax, 650, 140, 400, 130, "Trajectory optimization",
              "constrained NMPC problem\nCasADi + IPOPT")
    tvl = box(ax, 1100, 140, 330, 130, "TVLQR gains K(t)", "Riccati along the plan")
    lqr = box(ax, 860, 320, 400, 115, "LQR gains K", "discrete Riccati, 3 equilibria")
    hdr = box(ax, 1560, 230, 330, 170, "Tables in firmware",
              "plan  s_ref(t), a_ref(t)\ngains  K(t)\nbalance gains  K")
    arrow(ax, mdl, opt)
    arrow(ax, opt, tvl)
    arrow(ax, tvl, hdr)
    arrow(ax, mdl, lqr)
    arrow(ax, lqr, hdr)
    # online
    sen = box(ax, 200, 690, 290, 130, "Sensors", "encoders 1, 2\nstep counter → x")
    est = box(ax, 560, 690, 320, 130, "State estimator", "model prediction\n+ encoder correction")
    swg = box(ax, 1000, 580, 400, 130, "Swing-up: TVLQR", "a = a_ref(t) − K(t)(ŝ − s_ref(t))",
              kind="accent")
    bal = box(ax, 1000, 810, 400, 130, "Balance: LQR", "a = −K (ŝ − s*)", kind="accent")
    drv = box(ax, 1395, 690, 260, 130, "Drive", "a → v_cmd →\nstep frequency")
    plt_ = box(ax, 1655, 690, 210, 130, "Cart +\npendulum", kind="plain")
    arrow(ax, sen, est)
    arrow(ax, est, swg, "ŝ", at=(800, 615))
    arrow(ax, est, bal, "ŝ", at=(800, 775))
    arrow(ax, swg, drv, "a", at=(1240, 615))
    arrow(ax, bal, drv, "a", at=(1240, 775))
    arrow(ax, drv, plt_)
    arrow(ax, swg, bal, "near the top\nand slow", at=(1000, 695))
    arrow(ax, hdr, swg, "flashed into firmware", at=(1330, 430), rad=0.0)
    # feedback path from plant back to sensors
    ys = 905
    ax.plot([1655, 1655, 200, 200], [755, ys, ys, 755 + 3], color=ARROW, lw=0.9, zorder=2)
    ax.annotate("", xy=(200, 757), xytext=(200, ys - 40),
                arrowprops=dict(arrowstyle="-|>", color=ARROW, lw=0.9, mutation_scale=8))
    label(ax, 930, ys, "measured angles θ1, θ2 − θ1 and cart steps")
    save(fig, "fig_control.pdf")


# =============================================================================
# Section 8. Optimized swing-up plan (up-up) with its limits
# =============================================================================
def fig_plan():
    d = np.load(ROOT / "double_pendulum" / "swingup_trajectory.npz")
    t, r = d["t"], d["fine"]
    fig, ax = plt.subplots(3, 1, figsize=(3.45, 3.6), sharex=True)
    ax[0].plot(t, r[0] * 100, color=BLUE, lw=1.2)
    for y in (25, -25):
        ax[0].axhline(y, color=GREY, lw=0.7, ls=":")
    ax[0].set_ylabel("cart x [cm]")
    ax[1].plot(t, np.degrees(r[1]), color=INK, lw=1.2, label=r"$\theta_1$")
    ax[1].plot(t, np.degrees(r[2]), color=ORANGE, lw=1.2, label=r"$\theta_2$")
    ax[1].axhline(281, color=GREY, lw=0.7, ls=":")
    ax[1].set_ylim(-20, 320)
    ax[1].set_ylabel("angle [°]")
    ax[1].legend(loc="lower left", ncol=2)
    ax[2].plot(t, r[6], color=BLUE, lw=1.2)
    for y in (4.8, -4.8):
        ax[2].axhline(y, color=GREY, lw=0.7, ls=":")
    ax[2].set_ylabel("cart accel. [m/s²]")
    ax[2].set_xlabel("time [s]")
    for a in ax:
        a.grid(alpha=0.25, lw=0.4)
    fig.tight_layout(h_pad=0.3)
    save(fig, "fig_plan.pdf")


# =============================================================================
# Section 9. Sampling-period limits of the LQR balance (up-up)
# =============================================================================
def fig_speed():
    import json
    sil = json.load(open(ROOT / "sysid_data" / "speed_bounds_results.json"))
    sil = sil["nonlinear_sil"]["up_up_sweep_metrics"]
    hw = json.load(open(ROOT / "sysid_data" / "hw_speed_bounds.json"))["runs"]
    fig, ax = plt.subplots(2, 1, figsize=(3.45, 3.3))

    # (a) simulation: faster than 2 ms only makes the cart command noisier
    for key, col, lab in (("S3_obs_fixed_K500", BLUE, "standard"),
                          ("S5_obs_adapt_DARE", ORANGE, "adapted")):
        pts = [s for s in sil[key] if s["ok"]]
        ax[0].plot([s["ts_ms"] for s in pts], [s["rms_a_mps2"] for s in pts],
                   "o-", ms=2.5, lw=1.0, color=col, label=lab)
    ax[0].axvline(2, color=GREY, lw=0.7, ls=":")
    ax[0].set_xscale("log")
    ax[0].set_xticks([0.5, 1, 2, 4, 8, 16, 32, 64])
    ax[0].set_xticklabels(["0.5", "1", "2", "4", "8", "16", "32", "64"])
    ax[0].set_ylabel("RMS cart accel. [m/s²]")
    ax[0].set_title("(a) simulation, ↑↑: command noise")
    ax[0].legend(loc="upper right")

    # (b) bench: cart excursion grows with Ts until the pendulum falls
    for key, col, lab in (("L2a_up_up_obs0_fixedK", BLUE, "standard"),
                          ("L2c_up_up_azoh_obs1_DARE", ORANGE, "adapted")):
        st = hw[key]["steps"]
        ok = [s for s in st if s["ok"]]
        bad = [s for s in st if not s["ok"]]
        ax[1].plot([s["ts_ms"] for s in ok], [s["rms_x_mm"] for s in ok],
                   "o-", ms=2.5, lw=1.0, color=col, label=lab)
        for s in bad:
            ax[1].plot(s["ts_ms"], 175, "x", color=col, ms=5, mew=1.2)
    ax[1].text(11.5, 175, "fall", va="center", fontsize=6.3, color=MUTED)
    ax[1].text(51.5, 175, "fall", va="center", fontsize=6.3, color=MUTED)
    ax[1].set_xlim(0, 57)
    ax[1].axvline(2, color=GREY, lw=0.7, ls=":")
    ax[1].set_ylim(0, 190)
    ax[1].set_xlabel("sampling period $T_s$ [ms]")
    ax[1].set_ylabel("RMS cart position [mm]")
    ax[1].set_title("(b) bench, ↑↑: balance quality")
    ax[1].legend(loc="lower right")
    for a in ax:
        a.grid(alpha=0.25, lw=0.4)
    fig.tight_layout(h_pad=0.6)
    save(fig, "fig_speed.pdf")


FIGURES = {"hardware": fig_hardware, "plant": fig_plant, "notation": fig_notation,
           "sysid": fig_sysid, "control": fig_control,
           "plan": fig_plan, "speed": fig_speed}

if __name__ == "__main__":
    # Optional argument: names of figures to rebuild (default: all).
    names = sys.argv[1:] or list(FIGURES)
    for n in names:
        FIGURES[n]()
