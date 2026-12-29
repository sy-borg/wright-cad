#!/usr/bin/env python3
"""Export 2D fabrication helper artwork for the AM Radio PCB.

Reads the layout tables from build_am_radio_pcb.py (no engine connection is
needed) and writes into ../exports relative to this script:

  copper_top.svg          1:1 top-view copper artwork, black on white (mm)
  copper_top.dxf          ASCII DXF R12 outlines of the same copper layer
  copper_top_preview.svg  10 px/mm preview with drills and a title strip
  drill.csv               every drill hit with X/Y, diameter and kind
  bom.csv                 through-hole bill of materials

The copper artwork shows pads filled (drills are in drill.csv), which is the
usual convention for a home-etched single-sided mask.  It is a top view; mirror
it horizontally if you use a toner-transfer method that needs a mirrored mask.
"""
from __future__ import annotations

import csv
import importlib.util
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent
OUT = HERE.parent / "exports"
OUT.mkdir(parents=True, exist_ok=True)


def load_layout():
    spec = importlib.util.spec_from_file_location("am_layout", HERE / "build_am_radio_pcb.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


M = load_layout()
W, H, R = M.BOARD_W, M.BOARD_H, M.CORNER_R
BOARD_COLOR = "#9aa0a6"
COPPER_COLOR = "#111111"

BOM = [
    # ref, value, footprint, quantity, notes
    ("U1", "TA7642 (MK484/ZN414 equivalent)", "TO-92, 3-pin, 1.27 mm pitch", 1,
     "AM RF amplifier + detector + AGC; pin 1 GND (silk '1'), pin 2 RF IN, pin 3 OUT/VCC"),
    ("Q1", "2N3904 (or BC548)", "TO-92, 3-pin, 1.27 mm pitch", 1,
     "NPN audio amplifier; flat side faces board bottom edge, pins E-B-C left to right"),
    ("R1", "1 kOhm, 1/4 W", "axial, 10.16 mm lead spacing", 1, "TA7642 supply dropper from +1.5 V to P3"),
    ("R2", "100 kOhm, 1/4 W", "axial, 10.16 mm lead spacing", 1, "bias from P3 to cold end of tuned tank"),
    ("R3", "100 kOhm, 1/4 W", "axial, 10.16 mm lead spacing", 1, "collector-to-base self-bias for Q1"),
    ("R4", "270 Ohm, 1/4 W", "axial, 10.16 mm lead spacing", 1, "Q1 emitter degeneration"),
    ("C1", "0.1 uF ceramic (104)", "radial, 7.62 mm lead spacing", 1, "decouples TA7642 output/supply node P3 to GND"),
    ("C2", "10 nF ceramic (103)", "radial, 7.62 mm lead spacing", 1, "AC-grounds the cold end of the tuned tank"),
    ("C3", "0.1 uF ceramic (104)", "radial, 7.62 mm lead spacing", 1, "audio coupling from P3 to Q1 base"),
    ("C4", "47 uF, 16 V electrolytic", "radial, 2.5 mm lead spacing, 6.3 mm can", 1,
     "emitter bypass; + lead at square pad, - lead at GND pad"),
    ("J1", "4-pin 2.54 mm header / terminal block", "1x4, 2.54 mm pitch", 1,
     "tank connections: pins 1-2 TANK_HOT, pins 3-4 TANK_COLD; coil across 1+4, tuning capacitor across 2+3"),
    ("J2", "2-pin 2.54 mm header / terminal block", "1x2, 2.54 mm pitch", 1,
     "1.5 V battery: pin 1 (+1.5 V, square), pin 2 (GND)"),
    ("J3", "2-pin 2.54 mm header / terminal block", "1x2, 2.54 mm pitch", 1,
     "32 Ohm earphone: pin 1 (VCC, square), pin 2 (Q1 collector)"),
    ("L1", "(off-board) ferrite-rod antenna coil, about 300-400 uH", "wired to J1 pins 1 and 4", 1,
     "about 55-70 turns of 0.3 mm enamelled wire on a 10 x 100 mm ferrite rod; value can be tuned experimentally"),
    ("C5", "(off-board) variable tuning capacitor, about 140 pF", "wired to J1 pins 2 and 3", 1,
     "air/variable trimmer; use about 20-250 pF if full 530-1700 kHz coverage is wanted with L1"),
    ("BT1", "(off-board) 1.5 V AA/AAA cell or holder", "wired to J2", 1,
     "do not exceed the TA7642 supply rating; 1.5 V keeps P3 near its 1.2-1.6 V operating point"),
    ("HP1", "(off-board) 32 Ohm earphone", "wired to J3", 1,
     "low-impedance earpiece; do not connect a loudspeaker directly"),
]


def rounded_rect_path(w=W, h=H, r=R):
    return (f"M {r} 0 H {w-r} A {r} {r} 0 0 1 {w} {r} V {h-r} "
            f"A {r} {r} 0 0 1 {w-r} {h} H {r} A {r} {r} 0 0 1 0 {h-r} "
            f"V {r} A {r} {r} 0 0 1 {r} 0 Z")


def copper_svg_group():
    """Return SVG markup for the copper layer in board coordinates (y up)."""
    out = []
    out.append(f'<path d="{rounded_rect_path()}" fill="none" stroke="{BOARD_COLOR}" '
               f'stroke-width="0.20"/>')
    # Traces first, pads on top
    out.append(f'<g stroke="{COPPER_COLOR}" fill="none" stroke-linecap="round">')
    for x1, y1, x2, y2, w, _name in M.TRACES:
        out.append(f'  <line x1="{x1:.3f}" y1="{y1:.3f}" x2="{x2:.3f}" y2="{y2:.3f}" '
                   f'stroke-width="{w:.3f}"/>')
    out.append("</g>")
    out.append(f'<g fill="{COPPER_COLOR}" stroke="none">')
    for x, y, dia in M.JOINTS:
        out.append(f'  <circle cx="{x:.3f}" cy="{y:.3f}" r="{dia / 2:.3f}"/>')
    for name, x, y, shape, size, _drill, _group in M.PADS:
        if shape == "round":
            out.append(f'  <circle cx="{x:.3f}" cy="{y:.3f}" r="{size / 2:.3f}"/>')
        else:
            out.append(f'  <rect x="{x - size / 2:.3f}" y="{y - size / 2:.3f}" '
                       f'width="{size:.3f}" height="{size:.3f}"/>')
    out.append("</g>")
    return "\n".join(out)


def write_svg():
    svg = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}mm" height="{H}mm" '
        f'viewBox="0 0 {W} {H}">',
        "  <title>AM Radio PCB - top copper artwork (top view, 1:1 mm)</title>",
        f'  <rect x="0" y="0" width="{W}" height="{H}" fill="#ffffff"/>',
        f'  <g transform="translate(0,{H}) scale(1,-1)">',
        copper_svg_group(),
        "  </g>",
        "</svg>",
        "",
    ]
    (OUT / "copper_top.svg").write_text("\n".join(svg), encoding="utf-8")


def write_preview():
    scale, ox = 10.0, 100.0
    board_bottom_y = 660.0  # pixel row of board-local y=0 (SVG y grows downward)
    pw, ph = 1080, 830
    s = []
    s.append('<?xml version="1.0" encoding="UTF-8"?>')
    s.append(f'<svg xmlns="http://www.w3.org/2000/svg" width="{pw}" height="{ph}" '
             f'viewBox="0 0 {pw} {ph}">')
    s.append("  <title>AM Radio PCB - top copper artwork preview</title>")
    s.append('  <rect width="1080" height="830" fill="#f3f4f1"/>')
    s.append(f'  <g transform="translate({ox},{board_bottom_y}) scale({scale},{-scale})">')
    s.append(copper_svg_group())
    s.append("  </g>")
    # drill overlay in pixel space (y down): white hole + faint centre cross
    s.append('  <g fill="#ffffff" stroke="none">')
    for cx, cy in M.MOUNT_HOLES:
        s.append(f'    <circle cx="{ox + scale * cx:.2f}" cy="{board_bottom_y - scale * cy:.2f}" '
                 f'r="{scale * M.MOUNT_DRILL / 2:.2f}"/>')
    for name, x, y, shape, size, drill, group in M.PADS:
        s.append(f'    <circle cx="{ox + scale * x:.2f}" cy="{board_bottom_y - scale * y:.2f}" '
                 f'r="{scale * drill / 2:.2f}"/>')
    s.append("  </g>")
    s.append('  <g stroke="#777777" stroke-width="1" fill="none">')
    for cx, cy in M.MOUNT_HOLES:
        px, py = ox + scale * cx, board_bottom_y - scale * cy
        sr = scale * M.MOUNT_DRILL / 2 + 3
        s.append(f'    <line x1="{px - sr:.1f}" y1="{py:.1f}" x2="{px + sr:.1f}" y2="{py:.1f}"/>')
        s.append(f'    <line x1="{px:.1f}" y1="{py - sr:.1f}" x2="{px:.1f}" y2="{py + sr:.1f}"/>')
    s.append("  </g>")
    s.append('  <text x="540" y="52" text-anchor="middle" font-family="DejaVu Sans Mono, monospace" '
             'font-size="26" font-weight="bold" fill="#1b1b1b">AM RADIO PCB - TOP COPPER (TOP VIEW)</text>')
    s.append('  <text x="100" y="712" font-family="DejaVu Sans Mono, monospace" font-size="15" '
             'fill="#333333">88 x 56 mm, 1.6 mm FR4, single-sided top copper, 10 px/mm. '
             'White = drills: 30 component + 4 mounting holes.</text>')
    s.append('  <text x="100" y="742" font-family="DejaVu Sans Mono, monospace" font-size="15" '
             'fill="#333333">copper_top.svg is exactly 88 x 56 mm with pads filled for etching; '
             'drill.csv lists every hole.</text>')
    s.append('  <text x="100" y="772" font-family="DejaVu Sans Mono, monospace" font-size="15" '
             'fill="#555555">Preview only: mirror horizontally if your toner-transfer process '
             'needs a mirrored mask.</text>')
    s.append("</svg>")
    (OUT / "copper_top_preview.svg").write_text("\n".join(s) + "\n", encoding="utf-8")


def write_dxf():
    lines = []

    def add(*items):
        lines.extend(str(x) for x in items)

    def line(x1, y1, x2, y2, layer="COPPER"):
        add(0, "LINE", 8, layer, 10, f"{x1:.4f}", 20, f"{y1:.4f}", 30, "0.0",
            11, f"{x2:.4f}", 21, f"{y2:.4f}", 31, "0.0")

    def circle(x, y, r, layer="COPPER"):
        add(0, "CIRCLE", 8, layer, 10, f"{x:.4f}", 20, f"{y:.4f}", 30, "0.0", 40, f"{r:.4f}")

    def arc(x, y, r, a0, a1, layer="EDGE"):
        add(0, "ARC", 8, layer, 10, f"{x:.4f}", 20, f"{y:.4f}", 30, "0.0",
            40, f"{r:.4f}", 50, f"{a0:.4f}", 51, f"{a1:.4f}")

    # Header: AC1009 (R12) + millimetres
    add(0, "SECTION", 2, "HEADER", 9, "$ACADVER", 1, "AC1009",
        9, "$INSUNITS", 70, 4, 0, "ENDSEC")
    add(0, "SECTION", 2, "ENTITIES")
    # Board outline: four lines and four quarter arcs (CCW)
    w, h, r = W, H, R
    line(r, 0, w - r, 0, "EDGE")
    arc(w - r, r, r, 270, 360)
    line(w, r, w, h - r, "EDGE")
    arc(w - r, h - r, r, 0, 90)
    line(w - r, h, r, h, "EDGE")
    arc(r, h - r, r, 90, 180)
    line(0, h - r, 0, r, "EDGE")
    arc(r, r, r, 180, 270)
    # Traces as closed outline rectangles
    for x1, y1, x2, y2, width, name in M.TRACES:
        dx, dy = x2 - x1, y2 - y1
        length = math.hypot(dx, dy)
        if length == 0:
            continue
        nx, ny = -dy / length * width / 2.0, dx / length * width / 2.0
        corners = [(x1 + nx, y1 + ny), (x2 + nx, y2 + ny), (x2 - nx, y2 - ny), (x1 - nx, y1 - ny)]
        for i in range(4):
            a, b = corners[i], corners[(i + 1) % 4]
            line(a[0], a[1], b[0], b[1])
    # Copper joints
    for x, y, dia in M.JOINTS:
        circle(x, y, dia / 2.0)
    # Pads
    for name, x, y, shape, size, drill, group in M.PADS:
        if shape == "round":
            circle(x, y, size / 2.0)
        else:
            hs = size / 2.0
            pts = [(x - hs, y - hs), (x + hs, y - hs), (x + hs, y + hs), (x - hs, y + hs)]
            for i in range(4):
                a, b = pts[i], pts[(i + 1) % 4]
                line(a[0], a[1], b[0], b[1])
    add(0, "ENDSEC", 0, "EOF")
    (OUT / "copper_top.dxf").write_text("\n".join(lines) + "\n", encoding="utf-8")


def write_drill_csv():
    rows = []
    for name, x, y, shape, size, drill, group in M.PADS:
        rows.append((name, f"{x:.2f}", f"{y:.2f}", f"{drill:.2f}", "plated through-hole (component)"))
    for i, (x, y) in enumerate(M.MOUNT_HOLES, start=1):
        rows.append((f"MH{i}", f"{x:.2f}", f"{y:.2f}", f"{M.MOUNT_DRILL:.2f}", "non-plated mounting hole"))
    with (OUT / "drill.csv").open("w", newline="", encoding="utf-8") as f:
        wr = csv.writer(f)
        wr.writerow(["hole", "x_mm", "y_mm", "diameter_mm", "kind"])
        wr.writerows(rows)


def write_bom_csv():
    with (OUT / "bom.csv").open("w", newline="", encoding="utf-8") as f:
        wr = csv.writer(f)
        wr.writerow(["ref", "value", "footprint_or_connection", "qty", "notes"])
        for row in BOM:
            wr.writerow(row)


if __name__ == "__main__":
    write_svg()
    write_preview()
    write_dxf()
    write_drill_csv()
    write_bom_csv()
    print("Wrote copper_top.svg, copper_top_preview.svg, copper_top.dxf, drill.csv, bom.csv to", OUT)
