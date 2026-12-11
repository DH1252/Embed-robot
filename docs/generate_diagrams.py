"""Generate IEEE-style control block diagram and KiCad-style wiring schematic PNGs
for the ESP32-S3 self-balancing robot (matching main/sketch.cpp and main/wifi_gamepad.cpp).

Outputs:
    docs/control_block_diagram.png
    docs/wiring_schematic.png
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Sequence, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Arc, Circle, FancyArrowPatch, Polygon, Rectangle

OUT_DIR = Path(__file__).resolve().parent

# IEEE / KiCad technical drawing palette (pure white sheet, restrained ink)
PAPER     = "#FFFFFF"
INK       = "#111827"
SUBINK    = "#374151"
FRAME     = "#4B5563"
GRID_BG   = "#FAFAFA"

# KiCad symbol & net colors
SYM_FILL  = "#FFFDF2"   # Classic schematic symbol cream
SYM_EDGE  = "#841C26"   # Classic KiCad maroon outline
NET_SIG   = "#166534"   # Classic KiCad schematic net green
NET_12V   = "#B91C1C"   # Red: 3S 12V motor rail
NET_5V    = "#C2410C"   # Orange: 5V buck output
NET_3V3   = "#A16207"   # Ochre: 3.3V logic rail
NET_GND   = "#111827"   # Black: GND
NET_BUS   = "#1D4ED8"   # Blue: I2C / comms highlight
NET_WARN  = "#B91C1C"   # Crimson: failsafe path

FONT_SANS = "DejaVu Sans"
FONT_MONO = "DejaVu Sans Mono"


def draw_sheet_frame(ax, w: float, h: float, title: str, subtitle: str, rev: str = "Rev 1.0") -> None:
    """Draw ISO/IEEE technical sheet border and bottom-right title block."""
    m = 1.2
    ax.add_patch(Rectangle((m, m), w - 2 * m, h - 2 * m, fc=PAPER, ec=INK, lw=1.4, zorder=0))
    ax.add_patch(Rectangle((m + 0.35, m + 0.35), w - 2 * (m + 0.35), h - 2 * (m + 0.35), fc="none", ec=FRAME, lw=0.6, zorder=0))

    # Bottom-right engineering title block
    tb_w, tb_h = 30.0, 5.2
    tb_x = w - m - 0.35 - tb_w
    tb_y = m + 0.35
    ax.add_patch(Rectangle((tb_x, tb_y), tb_w, tb_h, fc=PAPER, ec=INK, lw=1.2, zorder=10))
    ax.plot([tb_x, tb_x + tb_w], [tb_y + 2.35, tb_y + 2.35], color=INK, lw=0.8, zorder=11)
    ax.plot([tb_x + 21.5, tb_x + 21.5], [tb_y, tb_y + 2.35], color=INK, lw=0.8, zorder=11)

    ax.text(tb_x + 0.7, tb_y + 3.8, title, ha="left", va="center",
            fontsize=9.2, fontweight="bold", color=INK, family=FONT_SANS, zorder=12)
    ax.text(tb_x + 0.7, tb_y + 1.18, subtitle, ha="left", va="center",
            fontsize=7.2, color=SUBINK, family=FONT_SANS, zorder=12)
    ax.text(tb_x + 25.75, tb_y + 1.18, rev, ha="center", va="center",
            fontsize=7.5, fontweight="bold", color=INK, family=FONT_MONO, zorder=12)


def draw_tech_block(
    ax,
    x: float,
    y: float,
    w: float,
    h: float,
    title: str,
    lines: str = "",
    *,
    fc: str = PAPER,
    ec: str = INK,
    lw: float = 1.25,
    title_size: float = 8.4,
    body_size: float = 7.2,
    mono_body: bool = False,
    zorder: int = 3,
) -> None:
    """Draw a sharp rectangular IEEE-style engineering block (no shadows, no cards)."""
    ax.add_patch(Rectangle((x, y), w, h, fc=fc, ec=ec, lw=lw, zorder=zorder))
    if lines:
        # Thin divider under title
        div_y = y + h - 1.75
        ax.plot([x, x + w], [div_y, div_y], color=ec, lw=0.75, zorder=zorder + 1)
        ax.text(x + w / 2.0, y + h - 0.88, title, ha="center", va="center",
                fontsize=title_size, fontweight="bold", color=INK, family=FONT_SANS, zorder=zorder + 2)
        ax.text(x + w / 2.0, y + (h - 1.75) / 2.0, lines, ha="center", va="center",
                fontsize=body_size, color=SUBINK, linespacing=1.34,
                family=FONT_MONO if mono_body else FONT_SANS, zorder=zorder + 2)
    else:
        ax.text(x + w / 2.0, y + h / 2.0, title, ha="center", va="center",
                fontsize=title_size, fontweight="bold", color=INK, family=FONT_SANS, zorder=zorder + 2)


def draw_sum_node(ax, x: float, y: float, r: float = 0.85, signs: Sequence[Tuple[float, float, str]] = (), zorder: int = 6):
    """Draw a standard IEEE control-system summing junction circle."""
    ax.add_patch(Circle((x, y), r, fc=PAPER, ec=INK, lw=1.2, zorder=zorder))
    ax.text(x, y, "Σ", ha="center", va="center", fontsize=9.5, fontweight="bold", color=INK, zorder=zorder + 1)
    for dx, dy, s in signs:
        ax.text(x + dx, y + dy, s, ha="center", va="center", fontsize=8.0, fontweight="bold", color=INK, zorder=zorder + 2)


def draw_wire(
    ax,
    pts: Sequence[Tuple[float, float]],
    *,
    color: str = INK,
    lw: float = 1.25,
    ls: str = "-",
    arrow_end: bool = True,
    arrow_start: bool = False,
    label: str = "",
    label_pos: Tuple[float, float] | None = None,
    label_size: float = 7.0,
    label_bg: str = PAPER,
    mono: bool = False,
    zorder: int = 5,
    ms: float = 10.5,
) -> None:
    """Draw orthogonal signal/wire polyline with optional arrowheads and crisp label."""
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]

    if len(pts) > 2:
        ax.plot(xs[:-1], ys[:-1], color=color, lw=lw, ls=ls, solid_capstyle="butt", solid_joinstyle="miter", zorder=zorder)
        p0, p1 = pts[-2], pts[-1]
    else:
        p0, p1 = pts[0], pts[1]

    if arrow_end or arrow_start:
        if arrow_start and len(pts) > 2:
            ax.add_patch(FancyArrowPatch(pts[1], pts[0], arrowstyle="-|>", mutation_scale=ms, color=color, lw=lw, ls=ls, zorder=zorder))
            style = "-|>" if arrow_end else "-"
        else:
            style = "<|-|>" if (arrow_start and arrow_end) else ("-|>" if arrow_end else "<|-")
        ax.add_patch(FancyArrowPatch(p0, p1, arrowstyle=style, mutation_scale=ms, color=color, lw=lw, ls=ls, zorder=zorder))
    else:
        ax.plot([p0[0], p1[0]], [p0[1], p1[1]], color=color, lw=lw, ls=ls, solid_capstyle="butt", zorder=zorder)

    if label:
        lx, ly = label_pos if label_pos else (0.5 * (xs[0] + xs[-1]), 0.5 * (ys[0] + ys[-1]))
        ax.text(
            lx, ly, label, ha="center", va="center",
            fontsize=label_size, fontweight="bold" if mono else "normal",
            color=color, family=FONT_MONO if mono else FONT_SANS,
            bbox=dict(boxstyle="square,pad=0.14", fc=label_bg, ec="none", alpha=0.95),
            zorder=zorder + 2,
        )


def draw_dot(ax, x: float, y: float, color: str = INK, r: float = 0.24, zorder: int = 8) -> None:
    ax.add_patch(Circle((x, y), r, fc=color, ec=color, lw=0.4, zorder=zorder))


def draw_gnd_symbol(ax, x: float, y: float, stem: float = 0.9, color: str = NET_GND, zorder: int = 7) -> None:
    """Draw a standard 3-bar schematic GND symbol hanging downward from (x, y)."""
    ax.plot([x, x], [y, y - stem], color=color, lw=1.3, zorder=zorder)
    y0 = y - stem
    for idx, hw in enumerate((0.95, 0.60, 0.26)):
        yy = y0 - idx * 0.34
        ax.plot([x - hw, x + hw], [yy, yy], color=color, lw=1.3, zorder=zorder)


def draw_pwr_flag(ax, x: float, y: float, label: str, color: str, direction: str = "up", stem: float = 0.9, zorder: int = 7) -> None:
    """Draw a standard KiCad-style power port flag (+3.3V, +5V, +12V)."""
    s = 1.0 if direction == "up" else -1.0
    y1 = y + s * stem
    ax.plot([x, x], [y, y1], color=color, lw=1.4, zorder=zorder)
    ax.plot([x - 0.75, x + 0.75], [y1, y1], color=color, lw=1.8, zorder=zorder)
    ax.text(x, y1 + s * 0.65, label, ha="center", va="center",
            fontsize=6.8, fontweight="bold", color=color, family=FONT_MONO, zorder=zorder + 1)


def draw_battery_symbol(ax, cx: float, cy: float, color: str = NET_12V, zorder: int = 6) -> None:
    """Draw a 3-cell battery schematic symbol centered at (cx, cy), horizontal orientation."""
    # Negative plate on left, positive plate on right
    plates = [
        (-2.2, 0.55, 2.0), (-1.6, 1.15, 1.2),
        (-0.8, 0.55, 2.0), (-0.2, 1.15, 1.2),
        ( 0.6, 0.55, 2.0), ( 1.2, 1.15, 1.2),
    ]
    for dx, hh, lw in plates:
        ax.plot([cx + dx, cx + dx], [cy - hh, cy + hh], color=INK, lw=lw, zorder=zorder)
    # Dashed links between cells
    ax.plot([cx - 1.6, cx - 0.8], [cy, cy], color=INK, lw=0.9, ls=":", zorder=zorder)
    ax.plot([cx - 0.2, cx + 0.6], [cy, cy], color=INK, lw=0.9, ls=":", zorder=zorder)
    # Leads out
    ax.plot([cx - 3.2, cx - 2.2], [cy, cy], color=NET_GND, lw=1.6, zorder=zorder)
    ax.plot([cx + 1.2, cx + 2.4], [cy, cy], color=color, lw=1.8, zorder=zorder)
    ax.text(cx + 1.75, cy + 0.95, "+", ha="center", va="center", fontsize=8.5, fontweight="bold", color=color, zorder=zorder + 1)
    ax.text(cx - 2.75, cy + 0.85, "−", ha="center", va="center", fontsize=8.5, fontweight="bold", color=NET_GND, zorder=zorder + 1)


def draw_switch_symbol(ax, x0: float, x1: float, y: float, label: str = "SW1", color: str = NET_12V, zorder: int = 6) -> None:
    """Draw an SPST toggle switch symbol between x0 and x1 at height y."""
    ax.add_patch(Circle((x0, y), 0.28, fc=PAPER, ec=color, lw=1.4, zorder=zorder + 1))
    ax.add_patch(Circle((x1, y), 0.28, fc=PAPER, ec=color, lw=1.4, zorder=zorder + 1))
    ax.plot([x0 + 0.24, x1 - 0.3], [y + 0.12, y + 1.15], color=INK, lw=1.6, zorder=zorder)
    ax.text(0.5 * (x0 + x1), y + 1.75, label, ha="center", va="center",
            fontsize=7.3, fontweight="bold", color=INK, family=FONT_MONO, zorder=zorder + 1)


def draw_cap_symbol(ax, x: float, y_top: float, y_bot: float, label: str = "C1\n470 µF", color: str = INK, zorder: int = 6) -> None:
    """Draw a polarized electrolytic decoupling capacitor between y_top and y_bot."""
    ym = 0.5 * (y_top + y_bot)
    gap = 0.28
    ax.plot([x, x], [y_top, ym + gap], color=NET_12V, lw=1.3, zorder=zorder)
    ax.plot([x, x], [ym - gap, y_bot], color=NET_GND, lw=1.3, zorder=zorder)
    ax.plot([x - 0.85, x + 0.85], [ym + gap, ym + gap], color=color, lw=1.6, zorder=zorder)
    ax.plot([x - 0.85, x + 0.85], [ym - gap, ym - gap], color=color, lw=1.6, zorder=zorder)
    ax.text(x - 0.6, ym + 0.72, "+", ha="center", va="center", fontsize=7.5, fontweight="bold", color=NET_12V, zorder=zorder + 1)
    ax.text(x + 1.15, ym, label, ha="left", va="center", fontsize=6.6, color=INK, family=FONT_MONO, zorder=zorder + 1)


# ==============================================================================
# SHEET 1: IEEE-STYLE CONTROL SYSTEM BLOCK DIAGRAM
# ==============================================================================
def build_control_block_diagram(out_path: Path) -> None:
    W, H = 104.0, 62.0
    fig, ax = plt.subplots(figsize=(20.8, 12.4), dpi=220)
    fig.patch.set_facecolor(PAPER)
    ax.set_facecolor(PAPER)
    ax.set_xlim(0, W)
    ax.set_ylim(0, H)
    ax.axis("off")

    draw_sheet_frame(
        ax, W, H,
        title="ESP32-S3 SELF-BALANCING ROBOT: CONTROL BLOCK DIAGRAM",
        subtitle="Core 1: 800 Hz Attitude + ZUPT Yaw / 400 Hz LQI  |  Core 0: Wi-Fi WS + Params + INA226",
        rev="main/sketch.cpp",
    )

    # Top-left sheet heading (clean engineering label, no banner)
    ax.text(2.6, 59.1, "DUAL-CORE CONTROL ARCHITECTURE", ha="left", va="center",
            fontsize=11.5, fontweight="bold", color=INK, family=FONT_SANS)
    ax.text(2.6, 57.6, "ESP32-S3-N16R8  |  BMI160 (800 Hz INT1)  |  PCNT 4x Encoders (400 Hz)  |  esp-dsp 5-State LQI (EMF_COMP_FRAC = 0.65)",
            ha="left", va="center", fontsize=7.8, color=SUBINK, family=FONT_SANS)

    # ---- Subtle dashed execution-domain frames ----
    domains = [
        (2.4, 46.2, 99.2, 10.2, "CORE 0: COMMS, BATTERY & TELEMETRY (20-33 Hz)",           NET_BUS,  1.0),
        (2.4, 18.0, 44.2, 26.4, "CORE 1: 800 Hz ESTIMATION (BMI160 INT1 ISR)",            NET_SIG,  1.0),
        (48.6, 18.0, 53.0, 26.4, "CORE 1: 400 Hz LQI, YAW & FAILSAFE (2:1 DECIMATION)",   INK,     11.0),
        (2.4, 6.8,  67.6, 8.4,  "PHYSICAL PLANT & SENSORS",                               FRAME,    1.0),
    ]
    for dx, dy, dw, dh, dt, dc, tx in domains:
        ax.add_patch(Rectangle((dx, dy), dw, dh, fc=GRID_BG, ec=dc, lw=1.0, ls="--", zorder=1))
        ax.text(dx + tx, dy + dh - 0.85, dt, ha="left", va="center",
                fontsize=7.6, fontweight="bold", color=dc, family=FONT_MONO, zorder=2)

    # ---- CORE 0 BLOCKS ----
    draw_tech_block(ax, 4.0, 47.4, 19.0, 6.8, "Browser Gamepad + Tune UI",
                    "http://192.168.4.1\nTouch sticks, triggers, WASD\n72-param live tuner + NVS", ec=NET_BUS)
    draw_tech_block(ax, 28.4, 47.4, 22.8, 6.8, "Wi-Fi SoftAP + HTTP/WS",
                    "AP: BalanceBot (TCP_NODELAY)\n/ws: C,v,y & S (350 ms WDT)\n/api/params: Core 0 LQI/LPF", ec=NET_BUS)
    draw_tech_block(ax, 57.0, 47.4, 19.2, 6.8, "INA226 Bus Monitor",
                    "I2C0 (GPIO 41/42, 0x40)\n20 Hz vBatt LPF (alpha=0.2)\nLow-batt fault < 9.9 V (1.5 s)", ec=NET_BUS)
    draw_tech_block(ax, 81.0, 47.4, 19.0, 6.8, "Telemetry Output",
                    "20 Hz WebSocket JSON\nUART0 + USB-JTAG:\nth, p, v, z, u, y, uy, lk, Vb", ec=FRAME)

    draw_wire(ax, [(23.0, 50.8), (28.4, 50.8)], color=NET_BUS, arrow_start=True, arrow_end=True,
              label="Wi-Fi /ws", label_pos=(25.7, 51.85), label_bg=GRID_BG, mono=True)
    draw_wire(ax, [(76.2, 50.8), (81.0, 50.8)], color=NET_BUS, label="vBatt", label_pos=(78.6, 51.8), label_bg=GRID_BG, mono=True)

    # ---- CORE 1: 800 Hz ESTIMATION ----
    draw_tech_block(ax, 4.0, 36.2, 17.6, 6.3, "BMI160 IMU (I2C1)",
                    "GPIO 11/12, INT1=GPIO 9\n0x69, 800 Hz ODR\n+/-2g acc, +/-500 dps gyr\nIMU_XY_SIGN = -1 (180 deg Z)",
                    ec=NET_SIG, body_size=6.9, mono_body=True)
    draw_tech_block(ax, 25.6, 36.2, 19.4, 6.3, "Butterworth LPFs (esp-dsp)",
                    "2nd-order dsps_biquad_f32\nACC cutoff = 45 Hz (Q=0.707)\nGYR cutoff = 80 Hz (Q=0.707)\nRejects all-zero I2C burst",
                    ec=NET_SIG, body_size=6.9, mono_body=True)

    draw_tech_block(ax, 4.0, 27.0, 18.2, 6.3, "Gravity Comp & Dyn R",
                    "axG = accX - aAxle*cos(th)\nazG = accZ - aAxle*sin(th)\nrMeas = 0.08 + 18*(a^2+e^2)\naccAng = atan2(-axG, azG)",
                    ec=NET_SIG, body_size=6.8, mono_body=True)
    draw_tech_block(ax, 26.2, 27.0, 18.8, 6.3, "Yaw Estimator (ZUPT + Fusion)",
                    "800 Hz: psi += dt*(gyrY - bY)\n400 Hz: + w*(dEncYaw - dGyro)\nw <= 0.85 (fades |v|, |thD|)\nZUPT bY: dL=dR=0 (0.2 s, Q=1e-8)",
                    ec=NET_SIG, body_size=6.4, mono_body=True)

    draw_tech_block(ax, 4.0, 18.8, 41.0, 6.0, "3-State Attitude Kalman Filter (800 Hz, Joseph-Form 6-Float P)",
                    "State x = [ theta,  b_p,  leak ]    |    Predict: theta += dt*(gyrP - b_p - leak*yawRate)\n"
                    "Update: learns Z->Y gyro leak from accAng during turns (zero accY input, |leak| <= 0.15)\n"
                    "Q_angle=5e-5, Q_bias=1e-7, Q_leak=1e-6 (active turn > 0.15 rad/s); frozen when disarmed or |theta| > 14 deg",
                    ec=NET_SIG, body_size=6.8, mono_body=True)

    # Arrows inside 800 Hz domain
    draw_wire(ax, [(21.6, 39.35), (25.6, 39.35)], color=NET_SIG, label="raw", label_pos=(23.6, 40.2), label_bg=GRID_BG, mono=True)
    draw_wire(ax, [(31.0, 36.2), (31.0, 34.7), (13.1, 34.7), (13.1, 33.3)], color=NET_SIG,
              label="accX, accZ", label_pos=(20.0, 34.7), label_bg=GRID_BG, mono=True)
    draw_wire(ax, [(37.6, 36.2), (37.6, 33.3)], color=NET_SIG, label="gyrY", label_pos=(39.7, 34.75), label_bg=GRID_BG, mono=True)
    draw_wire(ax, [(34.0, 36.2), (34.0, 35.3), (24.0, 35.3), (24.0, 24.8)], color=NET_BUS,
              label="gyrP", label_pos=(24.0, 30.2), label_bg=GRID_BG, mono=True)
    draw_wire(ax, [(13.1, 27.0), (13.1, 24.8)], color=NET_SIG, label="accAng, rMeas", label_pos=(8.2, 25.9), label_bg=GRID_BG, mono=True)
    draw_wire(ax, [(35.6, 27.0), (35.6, 24.8)], color=NET_SIG, label="yawRate", label_pos=(39.2, 25.9), label_bg=GRID_BG, mono=True)

    # ---- CORE 1: 400 Hz CONTROL ----
    draw_tech_block(ax, 50.0, 36.2, 19.8, 6.3, "Reference & Spot-Hold",
                    "vRef slew <= 0.50 m/s^2 (max 0.25)\nDrive / settle / anchor pRef\nposInt gate |v|<0.035, bleed 0.996\nTilt weight w(th): 8 -> 22 deg",
                    ec=INK, body_size=6.7, mono_body=True)
    draw_tech_block(ax, 74.8, 36.2, 22.8, 6.3, "5-State LQI (esp-dsp DARE)",
                    "EMF_COMP_FRAC = 0.65 (R_eff=16 Ohm)\nK = [-9.59,-39.40,-21.94,-1.61,-2.77]\nerr = [w*ep, clamp(ev), th, thD, w*z]\nuBal = (KT/r)*vRef - K*err",
                    ec=INK, body_size=6.8, mono_body=True)

    draw_tech_block(ax, 50.0, 27.0, 19.8, 6.3, "Yaw Rate PI / Heading PID",
                    "cmd.yaw != 0: PI (1.4/3.5) + FF\ncmd.yaw == 0: PID (4.0/3.5/0.45)\nCap: min(3.5 V, Vb - |uBal|)\nAnti-windup clamp active",
                    ec=INK, body_size=6.7, mono_body=True)

    # Summing nodes for Diff Mixer (explicit IEEE control blocks)
    draw_sum_node(ax, 76.8, 31.5, r=0.80, signs=[(0.50, 1.05, "+"), (-1.05, -0.50, "−")])
    draw_sum_node(ax, 76.8, 28.0, r=0.80, signs=[(0.50, 1.05, "+"), (-1.05, -0.50, "+")])

    draw_tech_block(ax, 80.0, 27.0, 17.6, 6.3, "PWM Stage (25 kHz)",
                    "duty = |u|/Vb + bias\nDeadband 1.5% (0.50 V)\n10-bit LEDC PWMA/B\nAIN1/2, BIN1/2, STBY",
                    ec=INK, body_size=6.8, mono_body=True)

    draw_tech_block(ax, 50.0, 18.8, 19.8, 6.0, "2-State Velocity KF (400 Hz)",
                    "encPos = 0.5*(tL + tR)*m/tick\np = encPos + R_wheel*theta\nOutputs: pos, vel, aAxle\ndEncYaw = (dR - dL)*rad/tick",
                    ec=NET_SIG, body_size=6.6, mono_body=True)
    draw_tech_block(ax, 74.8, 18.8, 22.8, 6.0, "Failsafe & Arm Supervisor",
                    "Disarm (STBY=LOW) when:\n|th|>37 deg | accZ<0.35g (50 ms)\nVb<9.9 V (1.5 s) | IMU timeout\nRe-arm upright (<8.6 deg, >0.8g)",
                    fc="#FEF2F2", ec=NET_WARN, body_size=6.8, mono_body=True)

    # ---- Cross-domain wires ----
    # Core 0 -> Core 1 (cmd.vel, cmd.yaw)
    draw_wire(ax, [(39.8, 47.4), (39.8, 45.3), (54.8, 45.3), (54.8, 42.5)], color=NET_BUS,
              label="cmd.vel", label_pos=(51.2, 45.3), label_bg=PAPER, mono=True)
    draw_dot(ax, 47.5, 45.3, NET_BUS)
    draw_wire(ax, [(47.5, 45.3), (47.5, 31.2), (50.0, 31.2)], color=NET_BUS,
              label="cmd.yaw", label_pos=(47.5, 38.0), label_bg=PAPER, mono=True)

    # INA226 vBatt / lowBatt -> PWM Stage & Failsafe (corridor x=99.2)
    draw_wire(ax, [(66.6, 47.4), (66.6, 45.3), (99.2, 45.3), (99.2, 30.8), (97.6, 30.8)], color=NET_BUS,
              label="vBatt, lowBatt", label_pos=(83.0, 45.3), label_bg=PAPER, mono=True)
    draw_dot(ax, 99.2, 30.8, NET_BUS)
    draw_wire(ax, [(99.2, 30.8), (99.2, 21.8), (97.6, 21.8)], color=NET_BUS)

    # 800 Hz -> 400 Hz
    draw_wire(ax, [(45.0, 29.0), (50.0, 29.0)], color=NET_SIG, label="psi, yawRate", label_pos=(47.5, 27.9), label_bg=PAPER, mono=True)
    draw_wire(ax, [(45.0, 21.8), (50.0, 21.8)], color=NET_SIG, label="theta", label_pos=(47.5, 22.65), label_bg=PAPER, mono=True)
    # theta, thetaDot -> LQI & Failsafe (clean open corridor y=25.9, then riser x=72.2)
    draw_wire(ax, [(45.0, 23.8), (47.5, 23.8), (47.5, 25.9), (72.2, 25.9), (72.2, 38.0), (74.8, 38.0)], color=NET_SIG,
              label="th, thD", label_pos=(59.8, 25.9), label_bg=GRID_BG, mono=True)
    draw_dot(ax, 72.2, 25.9, NET_SIG)
    draw_wire(ax, [(72.2, 25.9), (72.2, 21.8), (74.8, 21.8)], color=NET_SIG)

    # Velocity KF -> Ref & Gravity Comp
    draw_wire(ax, [(69.8, 23.2), (71.0, 23.2), (71.0, 35.35), (59.9, 35.35), (59.9, 36.2)], color=NET_SIG,
              label="pos, vel", label_pos=(65.4, 35.35), label_bg=GRID_BG, mono=True)
    draw_wire(ax, [(55.5, 18.8), (55.5, 17.15), (3.1, 17.15), (3.1, 30.15), (4.0, 30.15)], color=NET_SIG, ls="--",
              label="aAxle feedback", label_pos=(28.0, 17.15), label_bg=PAPER, mono=True)

    # Ref -> LQI
    draw_wire(ax, [(69.8, 39.8), (74.8, 39.8)], color=INK, label="err, vRef", label_pos=(72.3, 40.7), label_bg=GRID_BG, mono=True)

    # LQI (uBal) -> both summing junctions + Yaw headroom cap
    draw_wire(ax, [(85.0, 36.2), (85.0, 34.2), (76.8, 34.2), (76.8, 32.3)], color=INK,
              label="uBal", label_pos=(81.2, 34.2), label_bg=GRID_BG, mono=True)
    draw_dot(ax, 76.8, 34.2, INK)
    draw_wire(ax, [(76.8, 34.2), (66.5, 34.2), (66.5, 33.3)], color=INK, ls=":")
    # Orthogonal drop of uBal into top of lower sum node (x=75.3 -> y=29.75 -> x=76.8 -> top 28.8)
    draw_dot(ax, 75.3, 34.2, INK)
    draw_wire(ax, [(75.3, 34.2), (75.3, 29.75), (76.8, 29.75), (76.8, 28.8)], color=INK, arrow_end=True)

    # Yaw (uYaw) -> both summing junctions
    draw_wire(ax, [(69.8, 28.0), (76.0, 28.0)], color=INK)
    draw_dot(ax, 73.7, 28.0, INK)
    draw_wire(ax, [(73.7, 28.0), (73.7, 31.5), (76.0, 31.5)], color=INK,
              label="uYaw", label_pos=(73.7, 29.75), label_bg=GRID_BG, mono=True)

    # Summing junctions -> PWM Stage (uL, uR)
    draw_wire(ax, [(77.6, 31.5), (80.0, 31.5)], color=INK, label="uL", label_pos=(78.8, 32.3), label_bg=GRID_BG, mono=True)
    draw_wire(ax, [(77.6, 28.0), (80.0, 28.0)], color=INK, label="uR", label_pos=(78.8, 27.2), label_bg=GRID_BG, mono=True)

    # Failsafe -> PWM Stage (STBY)
    draw_wire(ax, [(88.8, 24.8), (88.8, 27.0)], color=NET_WARN, label="STBY", label_pos=(90.8, 25.9), label_bg=GRID_BG, mono=True)

    # ---- PLANT & SENSORS ----
    draw_tech_block(ax, 3.8, 7.5, 19.6, 6.2, "PCNT Encoders (4x)",
                    "L: GPIO 18/21 (+1)\nR: GPIO 38/39 (-1)\n2059.2 CPR, pull-ups ON",
                    ec=NET_SIG, body_size=6.8, mono_body=True)
    draw_tech_block(ax, 27.2, 7.5, 21.0, 6.2, "Balancing Chassis",
                    "M=0.55 kg, L_com=64 mm\nI_yy=0.0020 kg*m^2\n65x26 mm wheels, 180 mm",
                    ec=INK, body_size=6.8, mono_body=True)
    draw_tech_block(ax, 51.8, 7.5, 17.0, 6.2, "TB6612 + Motors",
                    "2x JGA25-370 130 RPM\n1:46.8 gearbox, 12 V\nKe=0.88, R_eff=16 Ohm",
                    ec=INK, body_size=6.8, mono_body=True)

    # Plant <-> Control links
    draw_wire(ax, [(97.6, 29.0), (100.4, 29.0), (100.4, 10.6), (68.8, 10.6)], color=INK, lw=1.45,
              label="PWMA/B, AIN/BIN, STBY", label_pos=(85.5, 10.6), label_bg=PAPER, mono=True)
    draw_wire(ax, [(51.8, 10.6), (48.2, 10.6)], color=INK, lw=1.4, label="tau_L,R", label_pos=(50.0, 11.55), label_bg=GRID_BG, mono=True)
    draw_wire(ax, [(27.2, 10.6), (23.4, 10.6)], color=NET_SIG, lw=1.4, label="w_L,R", label_pos=(25.3, 11.55), label_bg=GRID_BG, mono=True)
    draw_wire(ax, [(21.2, 13.7), (21.2, 15.85), (60.7, 15.85), (60.7, 18.8)], color=NET_SIG, lw=1.35,
              label="dL, dR ticks (400 Hz)", label_pos=(33.5, 15.85), label_bg=PAPER, mono=True)
    # Branch dL, dR -> Yaw Estimator (400 Hz encoder-delta fusion & ZUPT gate)
    draw_dot(ax, 45.9, 15.85, NET_SIG)
    draw_wire(ax, [(45.9, 15.85), (45.9, 32.1), (45.0, 32.1)], color=NET_SIG, ls="--", lw=1.25,
              label="dEncYaw, ZUPT", label_pos=(52.8, 15.85), label_bg=PAPER, mono=True)
    draw_wire(ax, [(37.7, 7.5), (37.7, 4.2), (1.95, 4.2), (1.95, 39.35), (4.0, 39.35)], color=NET_SIG, ls="--", lw=1.25,
              label="Physical chassis pitch, accel, yaw", label_pos=(19.0, 4.2), label_bg=PAPER)

    plt.tight_layout(pad=0.1)
    fig.savefig(out_path, dpi=220, facecolor=PAPER)
    plt.close(fig)


# ==============================================================================
# SHEET 2: KiCad-STYLE HARDWARE WIRING SCHEMATIC
# ==============================================================================
def build_wiring_schematic(out_path: Path) -> None:
    W, H = 104.0, 64.0
    fig, ax = plt.subplots(figsize=(20.8, 12.8), dpi=220)
    fig.patch.set_facecolor(PAPER)
    ax.set_facecolor(PAPER)
    ax.set_xlim(0, W)
    ax.set_ylim(0, H)
    ax.axis("off")

    draw_sheet_frame(
        ax, W, H,
        title="ESP32-S3 SELF-BALANCING ROBOT: WIRING SCHEMATIC",
        subtitle="ESP32-S3-DevKitC-1-N16R8 (14 GPIOs)  |  BMI160  |  INA226  |  TB6612FNG",
        rev="Rev 1.0",
    )

    # Top-left heading
    ax.text(2.6, 61.1, "POWER DISTRIBUTION & GPIO SCHEMATIC", ha="left", va="center",
            fontsize=11.5, fontweight="bold", color=INK, family=FONT_SANS)
    ax.text(2.6, 59.6, "3S 18650 (9.9-12.6 V)  |  5 V Buck (>=2 A)  |  3.3 V Logic Rail  |  Star GND",
            ha="left", va="center", fontsize=7.8, color=SUBINK, family=FONT_SANS)

    # ==========================================================================
    # TOP POWER STAGE (True schematic symbols: Battery, SW1, INA226, Buck, C1)
    # ==========================================================================
    ax.add_patch(Rectangle((2.4, 46.8), 99.2, 11.5, fc=GRID_BG, ec=FRAME, lw=0.9, ls="--", zorder=1))
    ax.text(3.3, 57.5, "POWER STAGE", ha="left", va="center", fontsize=7.6, fontweight="bold", color=FRAME, family=FONT_MONO, zorder=2)

    # Battery symbol BT1
    draw_battery_symbol(ax, 8.8, 52.8, color=NET_12V)
    draw_gnd_symbol(ax, 5.6, 52.8, stem=2.2)
    ax.text(8.8, 55.2, "BT1: 3S 18650", ha="center", va="center", fontsize=7.6, fontweight="bold", color=INK, family=FONT_MONO)
    ax.text(8.8, 49.4, "9.9-12.6 V\n(11.4 V nom)", ha="center", va="center", fontsize=6.8, color=SUBINK, family=FONT_MONO)

    # Wire BT1+ -> SW1 -> U2 (INA226 Shunt)
    draw_wire(ax, [(11.2, 52.8), (16.5, 52.8)], color=NET_12V, lw=1.8, arrow_end=False)
    draw_switch_symbol(ax, 16.5, 21.8, 52.8, label="SW1", color=NET_12V)
    draw_wire(ax, [(21.8, 52.8), (27.5, 52.8)], color=NET_12V, lw=1.8, arrow_end=False,
              label="VBAT", label_pos=(24.6, 53.7), label_bg=GRID_BG, mono=True)

    # U2: INA226 Shunt Block (KiCad cream/maroon symbol)
    ax.add_patch(Rectangle((27.5, 48.6), 17.5, 7.2, fc=SYM_FILL, ec=SYM_EDGE, lw=1.4, zorder=3))
    ax.text(36.25, 54.6, "U2: INA226 (0x40)", ha="center", va="center", fontsize=8.0, fontweight="bold", color=SYM_EDGE, family=FONT_MONO, zorder=4)
    ax.text(28.2, 52.8, "IN+/VBS", ha="left", va="center", fontsize=6.9, fontweight="bold", color=INK, family=FONT_MONO, zorder=4)
    ax.text(44.3, 52.8, "IN-", ha="right", va="center", fontsize=6.9, fontweight="bold", color=INK, family=FONT_MONO, zorder=4)
    ax.text(36.25, 50.3, "A0=A1=GND | VCC=+3.3V\nSDA=GPIO41, SCL=GPIO42", ha="center", va="center",
            fontsize=6.5, color=SUBINK, family=FONT_MONO, linespacing=1.3, zorder=4)
    draw_gnd_symbol(ax, 36.25, 48.6, stem=0.7)

    # Wire U2 IN- -> +12V bus -> U3 (5V Buck) & drop to TB6612 VM + C1!
    draw_wire(ax, [(45.0, 52.8), (55.5, 52.8)], color=NET_12V, lw=1.9, arrow_end=False,
              label="+12V_BUS", label_pos=(50.2, 53.75), label_bg=GRID_BG, mono=True)
    draw_dot(ax, 50.2, 52.8, NET_12V)

    # U3: 5V Buck Converter symbol
    ax.add_patch(Rectangle((55.5, 48.6), 17.0, 7.2, fc=SYM_FILL, ec=SYM_EDGE, lw=1.4, zorder=3))
    ax.text(64.0, 54.6, "U3: 5V BUCK", ha="center", va="center", fontsize=8.0, fontweight="bold", color=SYM_EDGE, family=FONT_MONO, zorder=4)
    ax.text(56.2, 52.8, "VIN", ha="left", va="center", fontsize=6.9, fontweight="bold", color=INK, family=FONT_MONO, zorder=4)
    ax.text(71.8, 52.8, "VOUT", ha="right", va="center", fontsize=6.9, fontweight="bold", color=INK, family=FONT_MONO, zorder=4)
    ax.text(64.0, 50.3, "12 V -> 5.0 V\nRated >= 2 A", ha="center", va="center",
            fontsize=6.7, color=SUBINK, family=FONT_MONO, linespacing=1.3, zorder=4)
    draw_gnd_symbol(ax, 64.0, 48.6, stem=0.7)

    # +5V rail out of U3 -> down to ESP32 5V (VIN)
    draw_wire(ax, [(72.5, 52.8), (77.2, 52.8), (77.2, 44.2), (32.8, 44.2), (32.8, 39.2), (36.8, 39.2)],
              color=NET_5V, lw=1.7, arrow_end=False, label="+5V_REG", label_pos=(46.2, 44.2), label_bg=PAPER, mono=True)

    # +12V_MOTOR drop from (50.2, 52.8) -> TB6612 VM (x=78.8) & C1 470uF in open space (x=90.2)
    draw_wire(ax, [(50.2, 52.8), (50.2, 45.6), (90.2, 45.6)], color=NET_12V, lw=1.9, arrow_end=False,
              label="+12V_MOTOR (VM)", label_pos=(66.0, 45.6), label_bg=PAPER, mono=True)
    draw_dot(ax, 78.8, 45.6, NET_12V)
    draw_wire(ax, [(78.8, 45.6), (78.8, 42.6)], color=NET_12V, lw=1.9, arrow_end=False)
    # Decoupling capacitor C1 across +12V_MOTOR and GND to the right of U5
    draw_cap_symbol(ax, 90.2, 45.6, 42.6, label="C1\n470 uF\n25 V")
    draw_gnd_symbol(ax, 90.2, 42.6, stem=0.8)

    # Right side of Power Stage: concise power summary table (no filler!)
    ax.add_patch(Rectangle((81.5, 48.6), 18.6, 7.2, fc=PAPER, ec=FRAME, lw=0.9, zorder=3))
    ax.text(90.8, 54.6, "RAIL BUDGET", ha="center", va="center", fontsize=7.6, fontweight="bold", color=INK, family=FONT_MONO, zorder=4)
    ax.text(82.4, 51.2,
            "+12V : TB6612 VM, U3 VIN\n"
            "+5V  : ESP32-S3 5V (VIN)\n"
            "+3.3V: BMI160, INA226,\n"
            "       TB6612 VCC, Enc L/R",
            ha="left", va="center", fontsize=6.6, color=INK, family=FONT_MONO, linespacing=1.35, zorder=4)

    # ==========================================================================
    # CENTER SYMBOL: U1 ESP32-S3-DevKitC-1-N16R8  (x = 36.8 .. 63.8, y = 9.4 .. 42.6)
    # ==========================================================================
    ux, uy, uw, uh = 36.8, 9.4, 27.0, 33.2
    ax.add_patch(Rectangle((ux, uy), uw, uh, fc=SYM_FILL, ec=SYM_EDGE, lw=1.8, zorder=3))
    ax.text(ux + uw / 2.0, uy + uh - 1.15, "U1: ESP32-S3-DevKitC-1 (N16R8)", ha="center", va="center",
            fontsize=8.8, fontweight="bold", color=SYM_EDGE, family=FONT_MONO, zorder=4)
    ax.plot([ux, ux + uw], [uy + uh - 2.2, uy + uh - 2.2], color=SYM_EDGE, lw=0.9, zorder=4)

    # Minimal center reference block inside U1
    ax.text(ux + uw / 2.0, 26.8, "240 MHz Dual-Core\nCore 1: 800 / 400 Hz\nCore 0: Wi-Fi + INA226\n\nWi-Fi AP: BalanceBot\nIP: 192.168.4.1",
            ha="center", va="center", fontsize=6.8, color=SUBINK, family=FONT_MONO, linespacing=1.45, zorder=4)

    def pin_left(py: float, pin_txt: str, gpio_txt: str, col: str = INK):
        ax.plot([ux - 1.1, ux], [py, py], color=col, lw=1.4, zorder=6)
        ax.text(ux + 0.5, py, pin_txt, ha="left", va="center", fontsize=7.1, fontweight="bold", color=INK, family=FONT_MONO, zorder=6)
        if gpio_txt:
            ax.text(ux - 1.3, py + 0.45, gpio_txt, ha="right", va="bottom", fontsize=6.4, color=SUBINK, family=FONT_MONO, zorder=6)

    def pin_right(py: float, pin_txt: str, gpio_txt: str, col: str = INK):
        ax.plot([ux + uw, ux + uw + 1.1], [py, py], color=col, lw=1.4, zorder=6)
        ax.text(ux + uw - 0.5, py, pin_txt, ha="right", va="center", fontsize=7.1, fontweight="bold", color=INK, family=FONT_MONO, zorder=6)
        if gpio_txt:
            ax.text(ux + uw + 1.3, py + 0.45, gpio_txt, ha="left", va="bottom", fontsize=6.4, color=SUBINK, family=FONT_MONO, zorder=6)

    for py, ptxt, gtxt, col in [
        (39.2, "5V (VIN)", "",       NET_5V),
        (36.8, "3V3",      "",       NET_3V3),
        (34.4, "GND",      "",       NET_GND),
        (30.4, "GPIO 11",  "I2C1",   NET_SIG),
        (28.0, "GPIO 12",  "I2C1",   NET_SIG),
        (25.6, "GPIO 9",   "INT1",   NET_SIG),
        (19.2, "GPIO 41",  "I2C0",   NET_SIG),
        (16.8, "GPIO 42",  "I2C0",   NET_SIG),
    ]:
        pin_left(py, ptxt, gtxt, col)

    for py, ptxt, gtxt, col in [
        (38.6, "GPIO 4",  "PWMA",    NET_SIG),
        (36.6, "GPIO 5",  "AIN1",    NET_SIG),
        (34.6, "GPIO 6",  "AIN2",    NET_SIG),
        (32.2, "GPIO 7",  "PWMB",    NET_SIG),
        (30.2, "GPIO 15", "BIN1",    NET_SIG),
        (28.2, "GPIO 16", "BIN2",    NET_SIG),
        (25.8, "GPIO 17", "STBY",    NET_WARN),
        (19.6, "GPIO 18", "ENC_L_A", NET_SIG),
        (17.8, "GPIO 21", "ENC_L_B", NET_SIG),
        (12.2, "GPIO 38", "ENC_R_A", NET_SIG),
        (10.4, "GPIO 39", "ENC_R_B", NET_SIG),
    ]:
        pin_right(py, ptxt, gtxt, col)

    # ==========================================================================
    # LEFT MODULES: U4 BMI160 (SEN0250) & U2 INA226 I2C0 INTERFACE
    # ==========================================================================
    bx, by, bw, bh = 2.6, 24.0, 23.8, 16.0
    ax.add_patch(Rectangle((bx, by), bw, bh, fc=SYM_FILL, ec=SYM_EDGE, lw=1.4, zorder=3))
    ax.text(bx + bw / 2.0, by + bh - 1.0, "U4: Gravity BMI160", ha="center", va="center",
            fontsize=8.2, fontweight="bold", color=SYM_EDGE, family=FONT_MONO, zorder=4)
    ax.plot([bx, bx + bw], [by + bh - 2.0, by + bh - 2.0], color=SYM_EDGE, lw=0.8, zorder=4)
    ax.text(bx + 0.8, by + 6.6,
            "SEN0250 (0x69)\nI2C1 @ 400 kHz\n800 Hz Acc/Gyr ODR\nFlat face-up\n180 deg Z rotation\nIMU_XY_SIGN = -1",
            ha="left", va="center", fontsize=6.7, color=SUBINK, family=FONT_MONO, linespacing=1.35, zorder=4)

    for py, lbl, col in [
        (36.8, "+ (3.3V)", NET_3V3),
        (34.4, "- (GND)",  NET_GND),
        (30.4, "D (SDA)",  NET_SIG),
        (28.0, "C (SCL)",  NET_SIG),
        (25.6, "INT1",     NET_SIG),
    ]:
        ax.plot([bx + bw, bx + bw + 1.0], [py, py], color=col, lw=1.4, zorder=6)
        ax.text(bx + bw - 0.5, py, lbl, ha="right", va="center", fontsize=7.0, fontweight="bold", color=INK, family=FONT_MONO, zorder=6)

    # Wires U4 <-> U1
    draw_wire(ax, [(35.7, 36.8), (27.4, 36.8)], color=NET_3V3, lw=1.7, arrow_end=False, label="+3.3V", label_pos=(31.5, 37.6), label_bg=PAPER, mono=True)
    draw_wire(ax, [(35.7, 34.4), (27.4, 34.4)], color=NET_GND, lw=1.6, arrow_end=False, label="GND", label_pos=(31.5, 35.15), label_bg=PAPER, mono=True)
    draw_wire(ax, [(27.4, 30.4), (35.7, 30.4)], color=NET_SIG, lw=1.4, arrow_end=False, label="I2C1_SDA", label_pos=(31.5, 31.1), label_bg=PAPER, mono=True)
    draw_wire(ax, [(27.4, 28.0), (35.7, 28.0)], color=NET_SIG, lw=1.4, arrow_end=False, label="I2C1_SCL", label_pos=(31.5, 28.7), label_bg=PAPER, mono=True)
    draw_wire(ax, [(27.4, 25.6), (35.7, 25.6)], color=NET_SIG, lw=1.4, arrow_end=True,  label="IMU_INT1", label_pos=(31.5, 26.3), label_bg=PAPER, mono=True)

    # U2 INA226 I2C0 Signal block
    ix, iy, iw, ih = 2.6, 11.4, 23.8, 10.6
    ax.add_patch(Rectangle((ix, iy), iw, ih, fc=SYM_FILL, ec=SYM_EDGE, lw=1.4, zorder=3))
    ax.text(ix + iw / 2.0, iy + ih - 1.0, "U2: INA226 (I2C0 Pins)", ha="center", va="center",
            fontsize=8.0, fontweight="bold", color=SYM_EDGE, family=FONT_MONO, zorder=4)
    ax.plot([ix, ix + iw], [iy + ih - 2.0, iy + ih - 2.0], color=SYM_EDGE, lw=0.8, zorder=4)
    ax.text(ix + 0.8, iy + 4.2,
            "Addr: 0x40 (A0=A1=0)\nI2C0 @ 400 kHz\n20 Hz bus poll\nSame IC as top U2",
            ha="left", va="center", fontsize=6.7, color=SUBINK, family=FONT_MONO, linespacing=1.35, zorder=4)

    for py, lbl, col in [(19.2, "SDA", NET_SIG), (16.8, "SCL", NET_SIG), (14.4, "VCC", NET_3V3), (12.4, "GND", NET_GND)]:
        ax.plot([ix + iw, ix + iw + 1.0], [py, py], color=col, lw=1.4, zorder=6)
        ax.text(ix + iw - 0.5, py, lbl, ha="right", va="center", fontsize=7.0, fontweight="bold", color=INK, family=FONT_MONO, zorder=6)

    draw_wire(ax, [(27.4, 19.2), (35.7, 19.2)], color=NET_SIG, lw=1.4, arrow_end=False, label="I2C0_SDA", label_pos=(31.5, 19.9), label_bg=PAPER, mono=True)
    draw_wire(ax, [(27.4, 16.8), (35.7, 16.8)], color=NET_SIG, lw=1.4, arrow_end=False, label="I2C0_SCL", label_pos=(31.5, 17.5), label_bg=PAPER, mono=True)
    draw_dot(ax, 29.0, 36.8, NET_3V3)
    draw_wire(ax, [(29.0, 36.8), (29.0, 14.4), (27.4, 14.4)], color=NET_3V3, lw=1.35, arrow_end=False)
    draw_dot(ax, 28.0, 34.4, NET_GND)
    draw_wire(ax, [(28.0, 34.4), (28.0, 12.4), (27.4, 12.4)], color=NET_GND, lw=1.35, arrow_end=False)

    # ==========================================================================
    # RIGHT MODULES: U5 TB6612FNG + M1/M2 MOTORS + J1/J2 ENCODERS
    # ==========================================================================
    tx, ty, tw, th = 72.4, 24.4, 14.4, 18.2
    ax.add_patch(Rectangle((tx, ty), tw, th, fc=SYM_FILL, ec=SYM_EDGE, lw=1.5, zorder=3))
    ax.text(tx + tw / 2.0, ty + th - 1.0, "U5: TB6612FNG", ha="center", va="center",
            fontsize=8.2, fontweight="bold", color=SYM_EDGE, family=FONT_MONO, zorder=4)
    ax.plot([tx, tx + tw], [ty + th - 2.0, ty + th - 2.0], color=SYM_EDGE, lw=0.8, zorder=4)

    # Top VM pin label & bottom VCC/GND flags
    ax.text(78.8, ty + th - 2.65, "VM", ha="center", va="center", fontsize=6.9, fontweight="bold", color=NET_12V, family=FONT_MONO, zorder=5)
    draw_pwr_flag(ax, 82.8, ty + th, "+3.3V", NET_3V3, direction="up", stem=0.85)
    ax.text(82.8, ty + th - 2.65, "VCC", ha="center", va="center", fontsize=6.7, fontweight="bold", color=NET_3V3, family=FONT_MONO, zorder=5)
    draw_gnd_symbol(ax, 79.6, ty, stem=0.75)
    ax.text(79.6, ty + 0.65, "GND", ha="center", va="center", fontsize=6.7, fontweight="bold", color=NET_GND, family=FONT_MONO, zorder=5)

    for py, lbl, col in [
        (38.6, "PWMA", NET_SIG),
        (36.6, "AIN1", NET_SIG),
        (34.6, "AIN2", NET_SIG),
        (32.2, "PWMB", NET_SIG),
        (30.2, "BIN1", NET_SIG),
        (28.2, "BIN2", NET_SIG),
        (25.8, "STBY", NET_WARN),
    ]:
        ax.plot([tx - 1.0, tx], [py, py], color=col, lw=1.4, zorder=6)
        ax.text(tx + 0.5, py, lbl, ha="left", va="center", fontsize=7.0, fontweight="bold", color=INK, family=FONT_MONO, zorder=6)
        draw_wire(ax, [(64.9, py), (tx - 1.0, py)], color=col, lw=1.4, arrow_end=False)

    # Outputs AO1/AO2 -> M1, BO1/BO2 -> M2
    for py, lbl in [(37.4, "AO1"), (35.2, "AO2"), (29.8, "BO1"), (27.6, "BO2")]:
        ax.plot([tx + tw, tx + tw + 1.0], [py, py], color=NET_12V, lw=1.6, zorder=6)
        ax.text(tx + tw - 0.5, py, lbl, ha="right", va="center", fontsize=6.9, fontweight="bold", color=INK, family=FONT_MONO, zorder=6)

    # Motor M1 & M2 schematic circles + labels
    m_dx = math.sqrt(1.65**2 - 1.1**2)
    for my, name, spec, y1, y2 in [
        (36.3, "M1: LEFT",  "JGA25-370\n130 RPM 1:46.8\nsign = +1", 37.4, 35.2),
        (28.7, "M2: RIGHT", "JGA25-370\n130 RPM 1:46.8\nsign = -1", 29.8, 27.6),
    ]:
        mcx = 92.2
        ax.add_patch(Circle((mcx, my), 1.65, fc=SYM_FILL, ec=SYM_EDGE, lw=1.5, zorder=4))
        ax.text(mcx, my, "M", ha="center", va="center", fontsize=10.5, fontweight="bold", color=SYM_EDGE, family=FONT_MONO, zorder=5)
        draw_wire(ax, [(tx + tw + 1.0, y1), (mcx - m_dx, y1)], color=NET_12V, lw=1.6, arrow_end=False)
        draw_wire(ax, [(tx + tw + 1.0, y2), (mcx - m_dx, y2)], color=NET_12V, lw=1.6, arrow_end=False)
        ax.text(94.4, my + 1.0, name, ha="left", va="center", fontsize=7.3, fontweight="bold", color=INK, family=FONT_MONO)
        ax.text(94.4, my - 0.7, spec, ha="left", va="center", fontsize=6.3, color=SUBINK, family=FONT_MONO, linespacing=1.25)

    # J1 & J2 Quadrature Hall Encoders
    for ey, title, c1, c2, sign_txt in [
        (17.0, "J1: LEFT ENCODER (PCNT 4x)",  19.6, 17.8, "2059.2 CPR | sign +1 | pull-ups ON"),
        ( 9.6, "J2: RIGHT ENCODER (PCNT 4x)", 12.2, 10.4, "2059.2 CPR | sign -1 | pull-ups ON"),
    ]:
        ex, ew, eh = 72.4, 28.6, 4.6
        ax.add_patch(Rectangle((ex, ey), ew, eh, fc=SYM_FILL, ec=SYM_EDGE, lw=1.4, zorder=3))
        ax.text(ex + ew / 2.0, ey + eh - 0.78, title, ha="center", va="center",
                fontsize=7.6, fontweight="bold", color=SYM_EDGE, family=FONT_MONO, zorder=4)
        ax.plot([ex, ex + ew], [ey + eh - 1.55, ey + eh - 1.55], color=SYM_EDGE, lw=0.75, zorder=4)
        ax.text(ex + 16.0, ey + 1.55, sign_txt, ha="center", va="center", fontsize=6.4, color=SUBINK, family=FONT_MONO, zorder=4)

        for py, lbl in [(c1, "CH_A"), (c2, "CH_B")]:
            ax.plot([ex - 1.0, ex], [py, py], color=NET_SIG, lw=1.4, zorder=6)
            ax.text(ex + 0.5, py, lbl, ha="left", va="center", fontsize=6.8, fontweight="bold", color=INK, family=FONT_MONO, zorder=6)
            draw_wire(ax, [(64.9, py), (ex - 1.0, py)], color=NET_SIG, lw=1.4, arrow_end=False)

        # Staggered +3.3V and GND flags with generous vertical and horizontal clearance
        draw_pwr_flag(ax, ex + ew - 6.0, ey + eh, "+3.3V", NET_3V3, direction="up", stem=0.65)
        draw_gnd_symbol(ax, ex + ew - 1.6, ey, stem=0.6)

    # ==========================================================================
    # BOTTOM-LEFT ENGINEERING NOTES BOX (Stop-slop compliant: concise, active, zero adverbs/em-dashes)
    # ==========================================================================
    ax.add_patch(Rectangle((2.4, 1.9), 67.6, 6.7, fc=PAPER, ec=FRAME, lw=0.95, zorder=3))
    ax.text(3.3, 7.65, "DESIGN NOTES", ha="left", va="center", fontsize=7.8, fontweight="bold", color=INK, family=FONT_MONO, zorder=4)
    ax.plot([2.4, 70.0], [6.8, 6.8], color=FRAME, lw=0.65, zorder=4)
    ax.text(
        3.3, 4.35,
        "1. Supply U4 (Gravity BMI160) '+' from the 3.3 V rail; its level-shifter pulls SDA/SCL to VIN.\n"
        "2. Connect battery minus, U3 GND, U1 GND, U5 GND/PGND, U2 GND, U4 '-', and encoder GNDs at one star point.\n"
        "3. Mount C1 (470 uF, 25 V) near U5 VM/GND pins to absorb motor PWM current spikes.\n"
        "4. Net colors: Red = +12V, Orange = +5V, Ochre = +3.3V, Black = GND, Green = Logic Signal, Crimson = STBY.",
        ha="left", va="center", fontsize=6.8, color=INK, family=FONT_SANS, linespacing=1.45, zorder=4,
    )

    plt.tight_layout(pad=0.1)
    fig.savefig(out_path, dpi=220, facecolor=PAPER)
    plt.close(fig)


if __name__ == "__main__":
    p1 = OUT_DIR / "control_block_diagram.png"
    p2 = OUT_DIR / "wiring_schematic.png"
    build_control_block_diagram(p1)
    build_wiring_schematic(p2)
    print(f"Generated:\n  {p1}\n  {p2}")
