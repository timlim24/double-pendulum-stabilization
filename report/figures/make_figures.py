"""
Generates every figure used by report/main.tex (English labels, white background,
sized for an IEEE two-column page) and prints the numbers quoted in the text.

Run from the project root:

    ./venv/bin/python report/figures/make_figures.py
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
sys.path.insert(0, str(ROOT / "single_pendulum"))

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
def fig_hardware():
    fig, ax = canvas(7.0, 3.2, 1800, 820)
    esp = box(ax, 820, 380, 470, 320, "", kind="accent")
    ax.text(820, 262, "ESP32 (ESP-IDF)", ha="center", color="white", fontsize=9,
            fontweight="bold", zorder=5)
    rows = [("Core 1:", "control loop, 500 Hz"), ("Core 0:", "commands, telemetry"),
            ("LEDC:", "generates STEP pulses"), ("PCNT:", "counts steps + encoder")]
    for i, (a, b) in enumerate(rows):
        y = 318 + i * 48
        ax.text(615, y, a, color="#d6d8ff", fontsize=6.8, va="center", zorder=5)
        ax.text(715, y, b, color="white", fontsize=6.8, va="center", zorder=5)
    pc = box(ax, 160, 380, 260, 150, "PC", "cli_control.py\nsys_id.py, simulator")
    psu = box(ax, 1560, 85, 320, 95, "Bench supply", "24 V")
    drv = box(ax, 1560, 265, 320, 115, "TB6560 driver", "STEP/DIR to coil current")
    mot = box(ax, 1560, 450, 320, 115, "NEMA 17 stepper", "KS 42BYGHW811")
    cart = box(ax, 1560, 650, 320, 125, "Cart + pendulum", "belt drive, 84.5 cm rail",
               kind="plain")
    enc = box(ax, 1060, 740, 330, 115, "LPD3806 encoder", "2400 counts/rev (0.15°)")
    stp = box(ax, 560, 740, 330, 115, "2 limit switches", "active-LOW")
    arrow(ax, pc, esp, "USB / UART", both=True)
    arrow(ax, psu, drv)
    arrow(ax, esp, drv, "STEP, DIR, EN\nGPIO 18/19/21", at=(1205, 300))
    arrow(ax, drv, mot, "phases A, B")
    arrow(ax, mot, cart, "belt")
    arrow(ax, cart, enc, "pivot angle", dashed=True, at=(1300, 700))
    arrow(ax, enc, esp, "A/B: GPIO 16/17", at=(990, 610))
    arrow(ax, stp, esp, "GPIO 32/33", at=(640, 610))
    save(fig, "fig_hardware.pdf")


# =============================================================================
# 2. Software architecture
# =============================================================================
def fig_architecture():
    fig, ax = canvas(7.0, 2.9, 1800, 760)
    core = box(ax, 900, 120, 620, 150, "common/controller.c",
               "one C file: state machine, estimator,\nbottom damping, TVLQR, LQR", kind="accent",
               ts=9)
    par = box(ax, 220, 120, 340, 150, "Generated headers",
              "pendulum_params.h (K)\nswingup_trajectory.h")
    esp = box(ax, 420, 400, 560, 130, "ESP32 firmware", "sensors -> core -> motor, 500 Hz")
    pc = box(ax, 1365, 400, 560, 130, "PC (Python ctypes)", "same core + plant model plant_sim.c")
    stand = box(ax, 420, 650, 380, 110, "Physical bench", kind="plain")
    names = ["Interactive\nsimulator", "Self-test\n(9 models)", "SysID\nfitting",
             "Virtual\nserial stand"]
    chips = [box(ax, 1035 + i * 220, 650, 200, 110, n, kind="plain", ts=6.8)
             for i, n in enumerate(names)]
    arrow(ax, par, core)
    arrow(ax, core, esp, rad=0.12)
    arrow(ax, core, pc, rad=-0.12)
    arrow(ax, esp, stand)
    for c in chips:
        arrow(ax, pc, c)
    save(fig, "fig_architecture.pdf")


# =============================================================================
# 3. State machine
# =============================================================================
def fig_state_machine():
    fig, ax = canvas(7.0, 3.5, 1800, 900)
    bw, bh = 300, 112
    seek = box(ax, 190, 150, bw, bh, "Find stopper", "HOMING_SEEK")
    cent = box(ax, 190, 470, bw, bh, "Move to center", "HOMING_CENTER")
    zero = box(ax, 640, 470, bw, bh, "Damp at bottom", "ZEROING")
    sysid = box(ax, 640, 150, bw, bh, "SysID", "3 test motions")
    wait = box(ax, 1100, 150, bw, bh, "Waiting", "WAITING")
    swing = box(ax, 1590, 150, bw, bh, "Swing-up", "trajectory + TVLQR", kind="accent")
    bal = box(ax, 1590, 750, bw, bh, "Balance", "LQR", kind="accent")
    stop = box(ax, 1100, 750, bw, bh, "Smooth stop", "STOPPING")
    ax.plot([190], [40], "o", ms=5, color=ARROW, zorder=5)
    ax.annotate("", xy=(190, 92), xytext=(190, 48),
                arrowprops=dict(arrowstyle="-|>", color=ARROW, lw=0.9, mutation_scale=8))
    ax.text(215, 48, "power on", color=MUTED, fontsize=6.3, va="center")
    arrow(ax, seek, cent, "stopper hit")
    arrow(ax, cent, zero, "centered")
    arrow(ax, zero, wait, "calm 0.5 s", rad=-0.12, at=(790, 285))
    arrow(ax, wait, zero, "disturbed", rad=-0.12, at=(912, 330))
    arrow(ax, wait, sysid, "cmd I")
    arrow(ax, sysid, zero, "3 trials done")
    arrow(ax, wait, swing, "cmd S")
    arrow(ax, swing, bal, "caught at top")
    arrow(ax, swing, stop, "off plan /\nrail limit", at=(1345, 450))
    arrow(ax, bal, stop, "fall / limit / cmd X")
    arrow(ax, stop, zero, "stopped")
    ax.plot([560, 560, 1530, 1530], [526, 865, 865, 812], color=ARROW, lw=0.9, zorder=2)
    ax.annotate("", xy=(1530, 808), xytext=(1530, 840),
                arrowprops=dict(arrowstyle="-|>", color=ARROW, lw=0.9, mutation_scale=8))
    label(ax, 800, 865, "pendulum lifted by hand near upright")
    save(fig, "fig_state_machine.pdf")


# =============================================================================
# 4. Charts
# =============================================================================
def style(ax):
    ax.grid(color="#e3e6eb", lw=0.5)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)


def fig_sysid():
    import sys_id as S
    from params import load_params

    trials = np.load(ROOT / "sysid_data/sysid_20261115_135350.npz", allow_pickle=True)[
        "trials"].item()
    p = load_params()
    g = [p.omega0_sq, p.kappa, p.d_visc, p.c_coul, p.tau_act]
    titles = {1: "Trial 1: resonance + free decay", 2: "Trial 2: chirp 0.4-1.8 Hz",
              3: "Trial 3: +/-5 cm moves"}
    fig, axes = plt.subplots(3, 1, figsize=(3.5, 4.0))
    print("SysID fit with final parameters:")
    for ax, k in zip(axes, (1, 2, 3)):
        rms, r2, sim, _ = S.score(trials, g, {}, k)
        tr = trials[k]
        t = np.arange(len(tr["ticks"])) * tr["dt"]
        ax.plot(t, np.degrees(tr["ticks"] * S.RPT), color=BLUE, lw=1.4, label="Measured")
        ax.plot(t, np.degrees(sim), color=ORANGE, lw=0.8, ls="--", label="Model")
        ax.set_title(f"{titles[k]}  (RMS error {rms:.2f}°)", loc="left", pad=2)
        ax.set_ylabel("angle [°]")
        ax.set_xlim(0, t[-1])
        style(ax)
        print(f"  trial {k}: RMS {rms:.3f} deg, R2 {r2:.2f} %")
    fig.legend(*axes[0].get_legend_handles_labels(), loc="upper right", ncol=2,
               frameon=False, bbox_to_anchor=(1.0, 1.04))
    axes[-1].set_xlabel("time [s]")
    fig.tight_layout(h_pad=0.6)
    save(fig, "fig_sysid.pdf")


def fig_swingup_plan():
    d = np.load(ROOT / "single_pendulum/swingup_trajectory.npz")
    t, th, x, a = d["t"], d["theta"], d["x"], d["a"]
    fig, axes = plt.subplots(3, 1, figsize=(3.5, 3.4), sharex=True)
    axes[0].plot(t, np.degrees(th), color=BLUE, lw=1.1)
    axes[0].set_ylabel("angle from\nupright [°]")
    axes[0].axhline(0, color=GREY, lw=0.5)
    axes[1].plot(t, 100 * x, color=BLUE, lw=1.1)
    axes[1].set_ylabel("cart x [cm]")
    axes[2].plot(t, a, color=BLUE, lw=1.1)
    axes[2].axhline(3, color=GREY, lw=0.6, ls=":")
    axes[2].axhline(-3, color=GREY, lw=0.6, ls=":")
    axes[2].set_ylabel("cart accel.\n[m/s²]")
    axes[2].set_xlabel("time [s]")
    for ax in axes:
        style(ax)
    fig.tight_layout(h_pad=0.4)
    save(fig, "fig_swingup_plan.pdf")
    up = t[np.argmax(np.abs(np.degrees(np.angle(np.exp(1j * th)))) < 5)]
    print(f"Swing-up plan: max|a|={np.abs(a).max():.2f}, max|v|={np.abs(d['v']).max():.3f}, "
          f"max|x|={np.abs(x).max():.3f} m, reference within 5 deg of upright at {up:.2f} s")


# =============================================================================
# 5. Software-in-the-loop runs (same C core as the firmware)
# =============================================================================
def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def sil_run(p, record=False, kick=True):
    import controller_lib as cl
    b = cl.Bench(p, x0=0.10, phi0=0.0, enc_off=12345)
    b.plant.set_backlash(getattr(p, "backlash_m", 0.0))
    while b.ctrl.telemetry()["state"] != cl.ST_WAITING:
        b.step()
        if b.t > 60:
            raise RuntimeError("no WAITING")
    t0 = b.t
    ts, th, xs = [], [], []
    t_up = None
    cmd = cl.CMD_SWINGUP
    n_bal = 0
    kicked = False
    while b.t - t0 < 20.0:
        b.step(cmd)
        cmd = 0
        st = b.plant.get()
        theta = wrap(st["phi"] + np.pi)
        if t_up is None and abs(theta) < np.radians(5):
            t_up = b.t - t0
        if record:
            ts.append(b.t - t0)
            th.append(np.degrees(theta))
            xs.append(100 * st["x"])
        if b.ctrl.telemetry()["state"] == cl.ST_BALANCING:
            n_bal += 1
            if kick and not kicked and n_bal * cl.CTRL_DT > 6.0:
                b.plant.kick(1.2)
                kicked = True
                t_kick = b.t - t0
        if not record and t_up is not None and n_bal > 0:
            break
    out = {"t_up": t_up}
    if record:
        thu = np.degrees(np.unwrap(np.radians(th)))
        thu -= 360.0 * np.round(thu[-1] / 360.0)  # finish near 0 deg (upright)
        out.update(t=np.array(ts), th=thu, x=np.array(xs), t_kick=t_kick)
    return out


def sil_upright_table():
    from params import load_params
    from selftest import variants
    names_en = ["Nominal", "omega0^2 -7%", "omega0^2 +10%", "kappa 0.85", "kappa 1.15",
                "tau 12 ms", "Coulomb 0.4", "viscous x3", "backlash 1 mm"]
    print("SIL: time from swing-up command until |theta| < 5 deg")
    for name, (_, q) in zip(names_en, variants(load_params())):
        r = sil_run(q)
        print(f"  {name:16s} {r['t_up']:.2f} s")


def fig_sil_run():
    from params import load_params
    p = load_params()
    q = copy.deepcopy(p)
    q.omega0_sq *= 0.93
    r0 = sil_run(p, record=True)
    r1 = sil_run(q, record=True)
    fig, axes = plt.subplots(2, 1, figsize=(3.5, 2.7), sharex=True)
    axes[0].plot(r0["t"], r0["th"], color=BLUE, lw=1.0, label="model = identified")
    axes[0].plot(r1["t"], r1["th"], color=ORANGE, lw=0.8, ls="--", label=r"$\omega_0^2$ 7% lower")
    axes[0].set_ylabel("angle from\nupright [°]")
    axes[0].legend(loc="upper right", bbox_to_anchor=(1.0, 1.25), ncol=2, frameon=False)
    axes[1].plot(r0["t"], r0["x"], color=BLUE, lw=1.0)
    axes[1].plot(r1["t"], r1["x"], color=ORANGE, lw=0.8, ls="--")
    axes[1].set_ylabel("cart x [cm]")
    axes[1].set_xlabel("time since swing-up command [s]")
    for ax in axes:
        style(ax)
        ax.axvline(r0["t_kick"], color=GREY, lw=0.6, ls=":")
    axes[0].text(r0["t_kick"] + 0.2, 60, "kick\n1.2 rad/s", fontsize=6, color=MUTED)
    axes[0].set_xlim(0, 18)
    fig.tight_layout(h_pad=0.4)
    save(fig, "fig_sil_run.pdf")


if __name__ == "__main__":
    fig_hardware()
    fig_architecture()
    fig_state_machine()
    fig_sysid()
    fig_swingup_plan()
    fig_sil_run()
    sil_upright_table()
