#!/usr/bin/env python3
"""Draw a human-readable circuit schematic as exports/schematic.svg.

This is documentation artwork (not generated from the CAD document).  The
topology matches the netlist in README.md and the copper layout tables in
build_am_radio_pcb.py.
"""
from __future__ import annotations

from pathlib import Path

OUT = Path(__file__).resolve().parent.parent / "exports"
OUT.mkdir(parents=True, exist_ok=True)

W, H = 1600, 1000
WIRE = "#183153"
PART = "#151515"
LABEL = "#1d1d1f"
MUTED = "#5c6773"
FILL = "#fbfbf8"
ACCENT = "#0b6e4f"

svg: list[str] = []


def add(s: str):
    svg.append(s)


def wire(pts, color=WIRE, width=2.6):
    d = " ".join(f"{'M' if i == 0 else 'L'} {x} {y}" for i, (x, y) in enumerate(pts))
    add(f'<path d="{d}" fill="none" stroke="{color}" stroke-width="{width}" '
        f'stroke-linejoin="round" stroke-linecap="round"/>')


def dot(x, y, r=4.6, color=WIRE):
    add(f'<circle cx="{x}" cy="{y}" r="{r}" fill="{color}"/>')


def terminal(x, y, color=WIRE):
    add(f'<circle cx="{x}" cy="{y}" r="6" fill="{FILL}" stroke="{color}" stroke-width="2.6"/>')


def text(x, y, s, size=17, weight="normal", anchor="start", color=LABEL, family="DejaVu Sans, sans-serif", style="normal"):
    s = (s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;"))
    add(f'<text x="{x}" y="{y}" font-family="{family}" font-size="{size}" '
        f'font-weight="{weight}" font-style="{style}" text-anchor="{anchor}" fill="{color}">{s}</text>')


def mono(x, y, s, size=15, weight="normal", anchor="start", color=MUTED):
    text(x, y, s, size=size, weight=weight, anchor=anchor, color=color,
         family="DejaVu Sans Mono, monospace")


def resistor_v(x, y, h=74, w=30):
    add(f'<rect x="{x - w / 2}" y="{y - h / 2}" width="{w}" height="{h}" fill="#ffffff" '
        f'stroke="{PART}" stroke-width="2.8"/>')


def resistor_h(x, y, w=68, h=28):
    add(f'<rect x="{x - w / 2}" y="{y - h / 2}" width="{w}" height="{h}" fill="#ffffff" '
        f'stroke="{PART}" stroke-width="2.8"/>')


def cap_v(x, y, gap=16, half=18):
    """Non-polarised capacitor centred at y; leads are drawn by caller."""
    add(f'<line x1="{x - half}" y1="{y - gap / 2}" x2="{x + half}" y2="{y - gap / 2}" '
        f'stroke="{PART}" stroke-width="3.4"/>')
    add(f'<line x1="{x - half}" y1="{y + gap / 2}" x2="{x + half}" y2="{y + gap / 2}" '
        f'stroke="{PART}" stroke-width="3.4"/>')


def cap_h(x, y, gap=16, half=20):
    add(f'<line x1="{x - gap / 2}" y1="{y - half}" x2="{x - gap / 2}" y2="{y + half}" '
        f'stroke="{PART}" stroke-width="3.4"/>')
    add(f'<line x1="{x + gap / 2}" y1="{y - half}" x2="{x + gap / 2}" y2="{y + half}" '
        f'stroke="{PART}" stroke-width="3.4"/>')


def gnd_symbol(x, y, color=WIRE):
    add(f'<line x1="{x - 18}" y1="{y}" x2="{x + 18}" y2="{y}" stroke="{color}" stroke-width="2.8"/>')
    add(f'<line x1="{x - 11}" y1="{y + 8}" x2="{x + 11}" y2="{y + 8}" stroke="{color}" stroke-width="2.8"/>')
    add(f'<line x1="{x - 5}" y1="{y + 16}" x2="{x + 5}" y2="{y + 16}" stroke="{color}" stroke-width="2.8"/>')


def coil_v(x, y_top, bumps=5, r=17, color=PART):
    """Vertical inductor: semicircular bumps bulging to the left."""
    y = y_top
    d = [f"M {x} {y}"]
    for _ in range(bumps):
        d.append(f"A {r} {r} 0 0 0 {x} {y + 2 * r}")
        y += 2 * r
    add(f'<path d="{" ".join(d)}" fill="none" stroke="{color}" stroke-width="3"/>')
    return y


def build():
    add('<?xml version="1.0" encoding="UTF-8"?>')
    add(f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}">')
    add('<title>AM Radio Receiver - TA7642 + 2N3904 schematic</title>')
    add(f'<rect width="{W}" height="{H}" fill="{FILL}"/>')

    # Titles
    text(W / 2, 48, "AM RADIO RECEIVER  -  TA7642 + 2N3904", size=29, weight="bold", anchor="middle")
    text(W / 2, 78, "Single-sided AM broadcast receiver  |  1.5 V supply  |  32 Ω earphone  |  Rev A",
         size=16, anchor="middle", color=MUTED)
    add(f'<line x1="40" y1="96" x2="{W - 40}" y2="96" stroke="#d6d9dd" stroke-width="1.5"/>')

    # Rails
    yv, yg = 150, 860
    wire([(150, yv), (1380, yv)])
    wire([(150, yg), (1300, yg)])
    terminal(150, yv)
    terminal(150, yg)
    gnd_symbol(1300, yg)
    text(138, 132, "VCC  +1.5 V   (J2.1)", size=18, weight="bold", anchor="start", color=ACCENT)
    text(138, 903, "GND   (J2.2)", size=18, weight="bold", anchor="start", color=MUTED)

    # Tank: L1 and C5 between TANK_HOT (y=360) and TANK_COLD (y=610)
    yh, yc = 360, 610
    x_l, x_c = 160, 280
    wire([(120, yh), (420, yh)])            # HOT to U1 pin 2
    wire([(120, yc), (730, yc)])            # COLD to R2 bottom
    terminal(120, yh)
    terminal(120, yc)
    # L1
    wire([(x_l, yh), (x_l, 432)])
    coil_end = coil_v(x_l, 432, bumps=5, r=17)
    wire([(x_l, coil_end), (x_l, yc)])
    text(50, 442, "L1", size=18, weight="bold")
    text(50, 466, "~370 uH", size=16)
    text(50, 488, "ferrite rod", size=14, color=MUTED)
    text(50, 508, "J1 pins 1+4", size=14, color=MUTED)
    # C5 variable
    c5y = 485
    wire([(x_c, yh), (x_c, c5y - 8)])
    cap_v(x_c, c5y, gap=16, half=22)
    wire([(x_c, c5y + 8), (x_c, yc)])
    # tuning arrow through C5
    add(f'<line x1="248" y1="522" x2="312" y2="452" stroke="{ACCENT}" stroke-width="2.6"/>')
    add(f'<path d="M 300 454 L 312 452 L 310 464" fill="none" stroke="{ACCENT}" stroke-width="2.6"/>')
    text(314, 462, "C5", size=18, weight="bold")
    text(314, 485, "140 pF", size=16)
    text(314, 507, "variable", size=14, color=MUTED)
    text(314, 528, "J1 pins 2+3", size=14, color=MUTED)
    dot(x_l, yh); dot(x_c, yh); dot(x_l, yc); dot(x_c, yc)
    mono(300, 348, "TANK_HOT", size=14, color=MUTED)
    mono(384, 600, "TANK_COLD", size=14, color=MUTED)

    # U1 TA7642 block
    ux0, ux1, uy0, uy1 = 420, 620, 300, 540
    add(f'<rect x="{ux0}" y="{uy0}" width="{ux1 - ux0}" height="{uy1 - uy0}" rx="4" '
        f'fill="#ffffff" stroke="{PART}" stroke-width="3"/>')
    text((ux0 + ux1) / 2, 462, "U1", size=26, weight="bold", anchor="middle")
    text((ux0 + ux1) / 2, 490, "TA7642", size=20, anchor="middle")
    mono(432, 351, "2  IN", size=14)
    mono(608, 401, "3  OUT / PWR", size=14, anchor="end")
    mono(474, 526, "1  GND", size=14)
    # U1 pin 1 to local ground
    wire([(460, uy1), (460, 566)])
    gnd_symbol(460, 566)
    text(486, 578, "GND", size=14, color=MUTED)

    # P3 node and branches
    xp3, yp3 = 780, 410
    wire([(ux1, yp3), (900, yp3)])          # pin 3 -> P3 bus -> C3 left plate
    # R1 from VCC rail to P3
    wire([(xp3, yv), (xp3, 235)])
    resistor_v(xp3, 272)
    wire([(xp3, 309), (xp3, yp3)])
    text(812, 263, "R1", size=18, weight="bold")
    text(812, 286, "1 kΩ", size=16)
    dot(xp3, yv); dot(xp3, yp3)

    # R2 from P3 branch down to TANK_COLD
    xr2 = 730
    wire([(xr2, yp3), (xp3, yp3)])
    wire([(xr2, yp3), (xr2, 456)])
    resistor_v(xr2, 493)
    wire([(xr2, 530), (xr2, yc)])
    dot(xr2, yp3); dot(xr2, yc)
    text(752, 486, "R2", size=18, weight="bold")
    text(752, 510, "100 kΩ", size=16)

    # C1 from P3 branch to GND
    xc1 = 830
    c1y = 630
    wire([(xc1, yp3), (xp3, yp3)])
    wire([(xc1, yp3), (xc1, c1y - 8)])
    cap_v(xc1, c1y, gap=16, half=20)
    wire([(xc1, c1y + 8), (xc1, yg)])
    dot(xc1, yp3); dot(xc1, yg)
    text(852, 628, "C1", size=18, weight="bold")
    text(852, 652, "0.1 uF", size=16)
    mono(634, 398, "P3", size=14)

    # C2 from TANK_COLD to GND
    xc2 = 360
    c2y = 736
    wire([(xc2, yc), (xc2, c2y - 8)])
    cap_v(xc2, c2y, gap=16, half=20)
    wire([(xc2, c2y + 8), (xc2, yg)])
    dot(xc2, yc); dot(xc2, yg)
    text(388, 730, "C2", size=18, weight="bold")
    text(388, 754, "10 nF", size=16)

    # C3 from P3 to BASE node
    xc3 = 916
    base_x = 980
    cap_h(xc3, yp3, gap=16, half=22)
    wire([(xc3 + 8, yp3), (base_x, yp3)])
    text(888, 372, "C3  0.1 uF", size=17, weight="bold")
    dot(base_x, yp3)

    # R3 from BASE (up and round) to COLL
    y_r3, x_coll = 212, 1110
    wire([(base_x, yp3), (base_x, y_r3), (1008, y_r3)])
    resistor_h(1042, y_r3)
    wire([(1076, y_r3), (x_coll, y_r3), (x_coll, 270)])
    text(1004, 186, "R3  100 kΩ", size=17, weight="bold")
    mono(1002, 400, "BASE", size=14)

    # Q1 2N3904 NPN
    qx, qy = 1092, 410
    add(f'<circle cx="{qx}" cy="{qy}" r="52" fill="none" stroke="{PART}" stroke-width="3"/>')
    bx = 1070
    wire([(base_x, qy), (bx, qy)])
    add(f'<line x1="{bx}" y1="374" x2="{bx}" y2="446" stroke="{PART}" stroke-width="5.5"/>')
    wire([(bx, 392), (x_coll, 358), (x_coll, 270)], color=PART, width=3)
    wire([(bx, 428), (x_coll, 462), (x_coll, 610)], color=PART, width=3)
    # emitter arrow (pointing away from base toward emitter lead)
    add(f'<path d="M 1092 436 L 1110 462 L 1086 458 Z" fill="{PART}"/>')
    text(1150, 380, "Q1", size=18, weight="bold")
    text(1150, 404, "2N3904", size=16)
    dot(x_coll, 270)
    mono(1120, 262, "COLL", size=14)

    # J3 earphone connector
    wire([(x_coll, 270), (1380, 270)])
    terminal(1380, yv); terminal(1380, 270)
    text(1396, 145, "J3.1  VCC", size=16, weight="bold")
    text(1396, 268, "J3.2  COLL", size=16, weight="bold")
    text(1396, 204, "J3", size=18, weight="bold")
    text(1396, 226, "EARPHONE", size=14, color=MUTED)
    text(1396, 245, "32 Ω", size=15, color=ACCENT, weight="bold")

    # EMIT node, R4 and C4
    xe, ye = 1110, 610
    dot(xe, ye)
    mono(1120, 633, "EMIT", size=14)
    wire([(xe, ye), (xe, 700)])
    resistor_v(xe, 737)
    wire([(xe, 774), (xe, yg)])
    dot(xe, yg)
    text(1090, 730, "R4", size=18, weight="bold", anchor="end")
    text(1090, 753, "270 Ω", size=16, anchor="end")

    xc4 = 1260
    c4y = 704
    wire([(xe, ye), (xc4, ye), (xc4, c4y - 10)])
    # polarised capacitor: straight + plate, curved - plate
    add(f'<line x1="{xc4 - 22}" y1="{c4y - 10}" x2="{xc4 + 22}" y2="{c4y - 10}" '
        f'stroke="{PART}" stroke-width="3.6"/>')
    add(f'<path d="M {xc4 - 22} {c4y + 12} Q {xc4} {c4y - 2} {xc4 + 22} {c4y + 12}" '
        f'fill="none" stroke="{PART}" stroke-width="3.6"/>')
    wire([(xc4, c4y + 8), (xc4, yg)])
    dot(xc4, yg)
    text(1218, 676, "+", size=26, weight="bold", color=ACCENT, anchor="middle")
    text(1292, 700, "C4", size=18, weight="bold")
    text(1292, 723, "47 uF", size=16)
    text(1292, 744, "16 V", size=14, color=MUTED)

    # Footnotes
    add(f'<line x1="40" y1="918" x2="{W - 40}" y2="918" stroke="#d6d9dd" stroke-width="1.5"/>')
    mono(50, 944, "TANK HEADER J1: L1 across pins 1+4, C5 across pins 2+3.  Tuned tank = L1 || C5 between TANK_HOT (U1.2) and TANK_COLD (AC-grounded by C2).",
         size=14)
    mono(50, 970, "BATTERY J2: pin 1 = +1.5 V, pin 2 = GND.  Use a 32 Ω earphone only; do not fit a loudspeaker directly.  R2 returns to TANK_COLD, not GND.",
         size=14)
    add("</svg>")
    (OUT / "schematic.svg").write_text("\n".join(svg) + "\n", encoding="utf-8")


if __name__ == "__main__":
    build()
    print("Wrote", OUT / "schematic.svg")
