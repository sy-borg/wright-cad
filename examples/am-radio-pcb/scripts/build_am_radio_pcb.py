#!/usr/bin/env python3
"""Build the AM Radio PCB (TA7642 + 2N3904) with Wright CAD.

This script is the canonical recipe for the project.  Run it against the
project's wright engine, e.g.

    WRIGHT_PORT=56661 python scripts/build_am_radio_pcb.py

The PCB is a single-sided, top-copper, all-through-hole 88 x 56 mm board.
Layer stack (z, mm):
    0.00 .. 1.60   FR4 substrate with rounded corners and all drills
    1.60 .. 1.67   copper traces / copper joints (0.07 mm for visibility)
    1.60 .. 1.70   tinned pads (annular, drilled through)
    1.60 .. 1.64   white silkscreen graphics and text

All dimensions are millimetres.  Coordinates are board-local: origin at the
lower-left corner, +X right, +Y up, +Z out of the top face.
"""
from __future__ import annotations

import argparse
import math
import os
import sys
from pathlib import Path

# Make the local Wright Python client importable when the repo is checked out.
_WRIGHT_PY = "/home/sa/src/wright-cad/python"
if Path(_WRIGHT_PY).is_dir() and _WRIGHT_PY not in sys.path:
    sys.path.insert(0, _WRIGHT_PY)
from wright import Wright  # noqa: E402

# ---------------------------------------------------------------------------
# Geometry constants
# ---------------------------------------------------------------------------
BOARD_NAME = "AM Radio PCB"
BOARD_W, BOARD_H = 88.0, 56.0
BOARD_T = 1.6
CORNER_R = 3.0
COPPER_T = 0.07
PAD_T = 0.10
SILK_T = 0.04

# Colours (linear RGBA in 0..1): green solder-mask/substrate, bare copper,
# gold/tin pads, white silkscreen.
COL_BOARD = [0.035, 0.23, 0.13, 1.0]
COL_COPPER = [0.82, 0.42, 0.15, 1.0]
COL_PAD = [0.90, 0.66, 0.27, 1.0]
COL_SILK = [0.95, 0.95, 0.90, 1.0]

# Copper/pad/silk solids start 20 um inside the substrate.  That avoids
# coplanar bottom faces on the board top (which z-fight in the renderer) while
# keeping the visible layer tops at 1.67 / 1.70 / 1.64 mm.
EMBED = 0.02
Z_OVERLAY_BOTTOM = BOARD_T - EMBED
Z_BOARD_TOP = BOARD_T
Z_COPPER_C = Z_OVERLAY_BOTTOM + (COPPER_T + EMBED) / 2.0
Z_PAD_C = Z_OVERLAY_BOTTOM + (PAD_T + EMBED) / 2.0
Z_PAD_TOP = BOARD_T + PAD_T

# Mounting holes: non-plated 3.2 mm holes at the four corners.
MOUNT_HOLES = [(4.5, 4.5), (83.5, 4.5), (4.5, 51.5), (83.5, 51.5)]
MOUNT_DRILL = 3.2

# ---------------------------------------------------------------------------
# Component footprints / pads
# ---------------------------------------------------------------------------
# Pad tuple: (name, x, y, shape, size_mm, drill_mm, group)
# shape is "round" or "square"; size is diameter for round / side for square.
PADS: list[tuple[str, float, float, str, float, float, str]] = []


def pad(name, x, y, shape="round", size=1.8, drill=0.8, group=""):
    PADS.append((name, float(x), float(y), shape, float(size), float(drill), group))


# --- Connectors -------------------------------------------------------------
# J1: 4-pin 2.54 mm tank header on the left edge.  Pins 1-2 = TANK_HOT,
# pins 3-4 = TANK_COLD.  Antenna coil across 1+4, tuning capacitor across 2+3.
J1_Y = [37.00, 34.46, 31.92, 29.38]
pad("J1.1 HOT", 5.0, J1_Y[0], "square", 1.8, 0.9, "J1")
pad("J1.2 HOT", 5.0, J1_Y[1], "round", 1.8, 0.9, "J1")
pad("J1.3 COLD", 5.0, J1_Y[2], "round", 1.8, 0.9, "J1")
pad("J1.4 COLD", 5.0, J1_Y[3], "round", 1.8, 0.9, "J1")

# J2: battery header on the top edge, pin 1 square = +1.5 V, pin 2 = GND.
pad("J2.1 +1.5V", 74.54, 51.0, "square", 1.8, 0.9, "J2")
pad("J2.2 GND", 72.00, 51.0, "round", 1.8, 0.9, "J2")

# J3: earphone header on the top edge, pin 1 square = VCC, pin 2 = collector.
pad("J3.1 VCC", 63.54, 51.0, "square", 1.8, 0.9, "J3")
pad("J3.2 COLL", 61.00, 51.0, "round", 1.8, 0.9, "J3")

# --- Axial resistors and capacitors (10.16 mm / 7.62 mm lead spacing) -------
pad("R1.1 P3", 31.00, 44.00, "round", 1.8, 0.8, "R1")
pad("R1.2 VCC", 41.16, 44.00, "round", 1.8, 0.8, "R1")
pad("R2.1 COLD", 18.50, 28.00, "round", 1.8, 0.8, "R2")
pad("R2.2 P3", 28.66, 28.00, "round", 1.8, 0.8, "R2")
pad("R3.1 BASE", 50.84, 42.00, "round", 1.8, 0.8, "R3")
pad("R3.2 COLL", 61.00, 42.00, "round", 1.8, 0.8, "R3")
pad("R4.1 EMIT", 56.73, 28.00, "round", 1.8, 0.8, "R4")
pad("R4.2 GND", 56.73, 17.84, "round", 1.8, 0.8, "R4")
pad("C1.1 GND", 23.00, 21.00, "round", 1.8, 0.8, "C1")
pad("C1.2 P3", 30.62, 21.00, "round", 1.8, 0.8, "C1")
pad("C2.1 GND", 10.88, 16.00, "round", 1.8, 0.8, "C2")
pad("C2.2 COLD", 18.50, 16.00, "round", 1.8, 0.8, "C2")
pad("C3.1 P3", 37.62, 34.00, "round", 1.8, 0.8, "C3")
pad("C3.2 BASE", 45.24, 34.00, "round", 1.8, 0.8, "C3")

# --- C4: 47 uF radial electrolytic, 2.5 mm lead spacing ---------------------
pad("C4.+ EMIT", 66.00, 24.00, "square", 1.6, 0.7, "C4")
pad("C4.- GND", 68.50, 24.00, "round", 1.6, 0.7, "C4")

# --- TO-92 devices: flat side facing the bottom edge, pins 1-2-3 left-to-right
# U1 TA7642: 1 = GND, 2 = RF input, 3 = output/supply (P3).
for idx, (x, net) in enumerate([(23.73, "GND"), (25.00, "IN"), (26.27, "P3")], start=1):
    pad(f"U1.{idx} {net}", x, 34.00, "round", 1.05, 0.60, "U1")
# Q1 2N3904: 1 = emitter, 2 = base, 3 = collector.
for idx, (x, net) in enumerate([(56.73, "EMIT"), (58.00, "BASE"), (59.27, "COLL")], start=1):
    pad(f"Q1.{idx} {net}", x, 34.00, "round", 1.05, 0.60, "Q1")

# ---------------------------------------------------------------------------
# Top-copper routing: (x1, y1, x2, y2, width, name)
# ---------------------------------------------------------------------------
TRACES: list[tuple[float, float, float, float, float, str]] = [
    # TANK_HOT: J1.1-J1.2 link -> bus at x=13 -> over U1 -> down into U1.2.
    # Approaching U1.2 from above keeps the tank hot side clear of the U1.1
    # ground drop and all P3 copper.
    (5.00, 37.00, 5.00, 34.46, 1.0, "HOT J1.1-J1.2"),
    (5.00, 34.46, 13.00, 34.46, 1.2, "HOT J1.2-bus"),
    (13.00, 34.46, 13.00, 40.50, 1.0, "HOT bus up"),
    (13.00, 40.50, 25.00, 40.50, 1.0, "HOT bus over U1"),
    (25.00, 40.50, 25.00, 34.00, 0.8, "HOT U1.2 fanout"),
    # TANK_COLD: J1.3-J1.4 link -> downstream to C2 and R2
    (5.00, 31.92, 5.00, 29.38, 1.0, "COLD J1.3-J1.4"),
    (5.00, 29.38, 18.50, 29.38, 1.2, "COLD J1.4-bus"),
    (18.50, 29.38, 18.50, 28.00, 1.2, "COLD bus to R2"),
    (18.50, 28.00, 18.50, 16.00, 1.2, "COLD bus to C2"),
    (10.88, 16.00, 10.88, 8.00, 1.2, "GND C2 drop"),
    # U1 pin 1 (GND): drops beside U1, steps left around R2, then down to bus
    (23.73, 34.00, 23.73, 32.50, 0.8, "GND U1.1 down"),
    (23.73, 32.50, 20.20, 32.50, 0.8, "GND U1.1 left"),
    (20.20, 32.50, 20.20, 8.00, 1.0, "GND U1.1 bus drop"),
    (23.00, 21.00, 23.00, 8.00, 1.2, "GND C1 drop"),
    # P3 node: U1.3 -> P3 bus; bus feeds R1.1, R2.2, C1.2 and C3.1
    (26.27, 34.00, 26.27, 32.00, 0.8, "P3 U1.3 fanout"),
    (26.27, 32.00, 31.00, 32.00, 1.0, "P3 U1.3-bus"),
    (31.00, 44.00, 31.00, 21.00, 1.2, "P3 bus"),
    (31.00, 28.00, 28.66, 28.00, 1.0, "P3 R2.2 stub"),
    (31.00, 34.00, 37.62, 34.00, 1.0, "P3 C3.1"),
    (31.00, 21.00, 30.62, 21.00, 1.2, "P3 C1.2 stub"),
    # VCC top rail and drops
    (41.16, 52.90, 74.54, 52.90, 1.2, "VCC top rail"),
    (41.16, 52.90, 41.16, 44.00, 1.2, "VCC R1.2 drop"),
    (63.54, 52.90, 63.54, 51.00, 1.2, "VCC J3.1 drop"),
    (74.54, 52.90, 74.54, 51.00, 1.2, "VCC J2.1 drop"),
    # BASE: C3.2 -> R3.1 and Q1.2.  Q1.2 is approached from above the pin row
    # so the base trace never crosses the emitter drop at x=56.73.
    (45.24, 34.00, 45.24, 42.00, 1.0, "BASE C3.2 up"),
    (45.24, 42.00, 50.84, 42.00, 1.0, "BASE to R3.1"),
    (45.24, 35.80, 58.00, 35.80, 0.8, "BASE to Q1.2"),
    (58.00, 35.80, 58.00, 34.00, 0.8, "BASE Q1.2 fanout"),
    # COLL: Q1.3 -> R3.2 trunk -> J3.2
    (59.27, 34.00, 61.00, 34.00, 0.8, "COLL Q1.3 stub"),
    (61.00, 34.00, 61.00, 51.00, 1.2, "COLL trunk"),
    # EMIT: Q1.1 -> R4.1 -> C4.+ ; R4.2 and C4.- to GND
    (56.73, 34.00, 56.73, 28.00, 0.8, "EMIT Q1.1 to R4.1"),
    (56.73, 28.00, 66.00, 28.00, 1.0, "EMIT to C4.+"),
    (66.00, 28.00, 66.00, 24.00, 1.0, "EMIT C4.+ drop"),
    (56.73, 17.84, 56.73, 8.00, 1.2, "GND R4.2 drop"),
    (68.50, 24.00, 72.00, 24.00, 1.2, "GND C4.- to trunk"),
    # GND trunk and bottom bus
    (72.00, 51.00, 72.00, 8.00, 1.4, "GND trunk"),
    (10.88, 8.00, 72.00, 8.00, 1.5, "GND bottom bus"),
]

# Copper-only joint discs at corners and tees: (x, y, diameter)
JOINTS: list[tuple[float, float, float]] = [
    (13.00, 34.46, 1.0), (13.00, 40.50, 1.0), (25.00, 40.50, 0.9),
    (18.50, 29.38, 1.2),
    (20.20, 32.50, 0.8),
    (26.27, 32.00, 0.8), (31.00, 32.00, 1.0),
    (31.00, 34.00, 1.2), (31.00, 28.00, 1.0),
    (41.16, 52.90, 1.2), (63.54, 52.90, 1.2), (74.54, 52.90, 1.2),
    (45.24, 42.00, 1.0), (45.24, 35.80, 0.8), (58.00, 35.80, 0.8),
    (61.00, 34.00, 1.0),
    (66.00, 28.00, 1.0),
    (72.00, 24.00, 1.4), (72.00, 8.00, 1.5),
    (20.20, 8.00, 1.0), (23.00, 8.00, 1.2), (56.73, 8.00, 1.5), (10.88, 8.00, 1.2),
]

# ---------------------------------------------------------------------------
# Silkscreen text: (text, x, y, height, stroke)
# ---------------------------------------------------------------------------
TEXT: list[tuple[str, float, float, float, float]] = [
    # Left: tank connector legend
    ("J1  ANT/TUNE", 8.8, 48.0, 2.2, 0.22),
    ("1,2 HOT  3,4 COLD", 8.8, 45.20, 1.55, 0.19),
    ("ANT 1-4  TUNE 2-3", 8.8, 42.72, 1.40, 0.18),
    ("1", 6.6, 37.85, 1.3, 0.17),
    ("2", 6.6, 35.31, 1.3, 0.17),
    ("3", 6.6, 32.77, 1.3, 0.17),
    ("4", 6.6, 30.23, 1.3, 0.17),
    # Active devices (U1 stacked just right of the P3 bus)
    ("U1", 32.5, 39.85, 1.8, 0.21),
    ("TA7642", 32.5, 37.75, 1.7, 0.20),
    ("1", 21.7, 33.45, 1.25, 0.17),
    ("3", 27.35, 33.3, 1.25, 0.17),
    ("Q1", 46.5, 39.25, 1.8, 0.21),
    ("2N3904", 46.5, 37.05, 1.7, 0.20),
    # Resistor / capacitor value labels (kept clear of every copper trace)
    ("R1 1k", 32.6, 45.65, 1.7, 0.21),
    ("R2", 24.35, 25.00, 1.6, 0.20),
    ("100K", 24.35, 22.95, 1.6, 0.20),
    ("C1", 24.35, 18.20, 1.6, 0.20),
    ("0.1UF", 24.15, 16.30, 1.4, 0.18),
    ("C2", 12.2, 13.35, 1.5, 0.19),
    ("10NF", 12.1, 11.55, 1.4, 0.18),
    ("C3 0.1uF", 32.2, 35.45, 1.55, 0.20),
    ("R3 100k", 49.9, 43.72, 1.7, 0.21),
    ("R4 270R", 45.0, 22.50, 1.7, 0.21),
    ("C4 47uF", 60.8, 16.85, 1.7, 0.21),
    # Top connectors (above the VCC rail)
    ("EAR 32R", 49.2, 53.82, 1.8, 0.21),
    ("BAT 1.5V", 62.6, 53.82, 1.8, 0.21),
    # Bottom title strip
    ("AM RADIO RECEIVER", 11.5, 2.85, 2.8, 0.26),
    ("TA7642 + 2N3904", 54.0, 3.30, 1.85, 0.21),
]


def text_width(s: str, h: float, stroke: float) -> float:
    """Exact advance width of the built-in stroke font, outline included."""
    n = len(s)
    return ((5.0 * (n - 1) + 4.0) / 6.0) * h + stroke


# ---------------------------------------------------------------------------
# Builder
# ---------------------------------------------------------------------------
class Builder:
    def __init__(self, cad: Wright, doc: int):
        self.cad = cad
        self.doc = doc
        self.count = 0
        self.ids: dict[str, int] = {}

    def call(self, method: str, **params):
        params.setdefault("doc", self.doc)
        out = self.cad.call(method, params)
        self.count += 1
        return out

    # -- sketches ------------------------------------------------------------
    def add_sketch(self, name: str, z: float = 0.0) -> int:
        plane = {"datum": {"plane": "xy", "offset": z}}
        out = self.call("add_sketch", name=name, plane=plane)
        return int(out["entity"])

    def line(self, sk: int, p1, p2, construction: bool = False):
        return self.call("add_sketch_line", sketch=sk, p1=list(p1), p2=list(p2),
                         construction=construction)

    def loop(self, sk: int, pts):
        for i in range(len(pts)):
            self.line(sk, pts[i], pts[(i + 1) % len(pts)])

    def circle(self, sk: int, cx, cy, r):
        return self.call("add_sketch_circle", sketch=sk, center=[cx, cy], radius=r)

    def arc(self, sk: int, cx, cy, r, a0, a1):
        return self.call("add_sketch_arc", sketch=sk, center=[cx, cy], radius=r,
                         start_deg=a0, end_deg=a1)

    def text(self, sk: int, s: str, x: float, y: float, h: float, stroke: float):
        return self.call("add_sketch_text", sketch=sk, text=s, origin=[x, y],
                         height=h, stroke=stroke)

    # -- solids --------------------------------------------------------------
    def extrude(self, sk: int, distance: float, name: str, color):
        out = self.call("extrude", sketch=sk, distance=distance, name=name, color=color)
        self.ids[name] = int(out["entity"])
        return int(out["entity"])

    def box(self, name: str, cx, cy, zc, w, l, h, color):
        out = self.call("add_box", name=name, center=[cx, cy, zc], size=[w, l, h],
                        color=color)
        return int(out["entity"])

    def cylinder(self, name: str, cx, cy, zc, r, h, color, segments=24):
        out = self.call("add_cylinder", name=name, center=[cx, cy, zc], radius=r,
                        height=h, segments=segments, color=color)
        return int(out["entity"])

    def transform(self, entity: int, **kwargs):
        return self.call("transform", entity=entity, **kwargs)


def build_board(b: Builder) -> int:
    sk = b.add_sketch("board-profile", 0.0)
    w, h, r = BOARD_W, BOARD_H, CORNER_R
    # CCW rounded-rectangle outer loop
    b.line(sk, (r, 0), (w - r, 0))
    b.arc(sk, w - r, r, r, -90, 0)
    b.line(sk, (w, r), (w, h - r))
    b.arc(sk, w - r, h - r, r, 0, 90)
    b.line(sk, (w - r, h), (r, h))
    b.arc(sk, r, h - r, r, 90, 180)
    b.line(sk, (0, h - r), (0, r))
    b.arc(sk, r, r, r, 180, 270)
    # Mounting holes
    for cx, cy in MOUNT_HOLES:
        b.circle(sk, cx, cy, MOUNT_DRILL / 2.0)
    # Every through-hole pad gets a drilled hole in the substrate
    for name, x, y, shape, size, drill, group in PADS:
        b.circle(sk, x, y, drill / 2.0)
    return b.extrude(sk, BOARD_T, "Substrate - FR4 88x56x1.6", COL_BOARD)


def build_pads(b: Builder):
    for name, x, y, shape, size, drill, group in PADS:
        ph = PAD_T + EMBED
        if shape == "round":
            e = b.cylinder(f"Pad {name}", x, y, Z_PAD_C, size / 2.0, ph, COL_PAD)
        else:
            e = b.box(f"Pad {name}", x, y, Z_PAD_C, size, size, ph, COL_PAD)
        # Drill the pad in place -> annular ring or drilled square pad
        b.call("hole", entity=e, center=[x, y, Z_PAD_TOP], normal=[0, 0, 1],
               diameter=drill, segments=24)


def build_copper(b: Builder):
    for i, (x1, y1, x2, y2, width, name) in enumerate(TRACES):
        dx, dy = x2 - x1, y2 - y1
        length = math.hypot(dx, dy)
        ang = math.degrees(math.atan2(dy, dx))
        cx, cy = (x1 + x2) / 2.0, (y1 + y2) / 2.0
        e = b.box(f"Cu {name}", cx, cy, Z_COPPER_C, length, width, COPPER_T + EMBED, COL_COPPER)
        if abs(ang) > 1e-9:
            b.transform(e, rotation_deg=[0.0, 0.0, ang])
    # Joint discs are 6 um taller than the trace boxes so coplanar overlaps do
    # not z-fight in the renderer.
    jh = COPPER_T + EMBED + 0.006
    for i, (x, y, dia) in enumerate(JOINTS):
        b.cylinder(f"Cu joint {i + 1:02d}", x, y, Z_OVERLAY_BOTTOM + jh / 2.0, dia / 2.0, jh,
                   COL_COPPER, segments=24)


# -- silkscreen drawing helpers ---------------------------------------------
def rect_loop(b: Builder, sk: int, x0, y0, x1, y1):
    b.loop(sk, [(x0, y0), (x1, y0), (x1, y1), (x0, y1)])


def silk_filled_rect(b: Builder, sk: int, x0, y0, x1, y1):
    rect_loop(b, sk, x0, y0, x1, y1)


def silk_stroke_rect(b: Builder, sk: int, x0, y0, x1, y1, w=0.20):
    rect_loop(b, sk, x0, y0, x1, y1)
    rect_loop(b, sk, x0 + w, y0 + w, x1 - w, y1 - w)


def silk_annulus(b: Builder, sk: int, cx, cy, r_outer, w=0.22):
    b.circle(sk, cx, cy, r_outer)
    b.circle(sk, cx, cy, r_outer - w)


def silk_plus(b: Builder, sk: int, cx, cy, arm=0.65, t=0.25):
    """Plus sign as ONE non-self-intersecting cross polygon."""
    h, q = arm, t / 2.0
    b.loop(sk, [
        (cx - h, cy - q), (cx - q, cy - q), (cx - q, cy - h), (cx + q, cy - h),
        (cx + q, cy - q), (cx + h, cy - q), (cx + h, cy + q), (cx + q, cy + q),
        (cx + q, cy + h), (cx - q, cy + h), (cx - q, cy + q), (cx - h, cy + q),
    ])


def silk_minus(b: Builder, sk: int, cx, cy, arm=0.65, t=0.25):
    silk_filled_rect(b, sk, cx - arm, cy - t / 2.0, cx + arm, cy + t / 2.0)


def silk_d_outline(b: Builder, sk: int, cx, bottom, half_w, cy, stroke=0.25):
    """TO-92 outline: flat side at y=bottom, semicircular top about (cx, cy)."""
    # outer loop
    b.line(sk, (cx - half_w, bottom), (cx + half_w, bottom))
    b.line(sk, (cx + half_w, bottom), (cx + half_w, cy))
    b.arc(sk, cx, cy, half_w, 0, 180)
    b.line(sk, (cx - half_w, cy), (cx - half_w, bottom))
    # inner loop (stroke inset)
    hi = half_w - stroke
    bi = bottom + stroke
    b.line(sk, (cx - hi, bi), (cx + hi, bi))
    b.line(sk, (cx + hi, bi), (cx + hi, cy))
    b.arc(sk, cx, cy, hi, 0, 180)
    b.line(sk, (cx - hi, cy), (cx - hi, bi))


def build_silk_graphics(b: Builder) -> int:
    sk = b.add_sketch("silk-graphics", Z_OVERLAY_BOTTOM)
    # Mounting-hole keep-out rings
    for cx, cy in MOUNT_HOLES:
        silk_annulus(b, sk, cx, cy, 2.2, 0.22)
    # TO-92 bodies (flat side faces the bottom edge)
    silk_d_outline(b, sk, 25.00, 34.60, 2.40, 36.90, 0.25)
    silk_d_outline(b, sk, 58.00, 34.60, 2.40, 36.90, 0.25)
    # Axial resistor / capacitor body outlines
    silk_stroke_rect(b, sk, 33.08, 43.00, 39.08, 45.00, 0.20)   # R1
    silk_stroke_rect(b, sk, 20.58, 27.00, 26.58, 29.00, 0.20)   # R2
    silk_stroke_rect(b, sk, 52.92, 41.00, 58.92, 43.00, 0.20)   # R3
    silk_stroke_rect(b, sk, 55.63, 19.92, 57.83, 25.92, 0.20)   # R4 (vertical)
    silk_stroke_rect(b, sk, 24.51, 20.00, 29.11, 22.00, 0.20)   # C1
    silk_stroke_rect(b, sk, 12.39, 15.00, 16.99, 17.00, 0.20)   # C2
    silk_stroke_rect(b, sk, 39.13, 33.00, 43.73, 35.00, 0.20)   # C3
    # C4 radial electrolytic can
    silk_annulus(b, sk, 67.25, 24.00, 3.20, 0.22)
    silk_plus(b, sk, 64.20, 26.60, 0.45, 0.22)                  # C4 + mark
    # Battery polarity marks next to J2
    silk_minus(b, sk, 70.00, 50.20, 0.65, 0.25)
    silk_plus(b, sk, 76.40, 50.20, 0.65, 0.25)
    return b.extrude(sk, SILK_T + EMBED, "Silkscreen - legends", COL_SILK)


def build_silk_text(b: Builder) -> int:
    sk = b.add_sketch("silk-text", Z_OVERLAY_BOTTOM)
    for s, x, y, h, stroke in TEXT:
        b.text(sk, s, x, y, h, stroke)
    return b.extrude(sk, SILK_T + EMBED, "Silkscreen - labels", COL_SILK)


def check_text_layout():
    """Sanity-check that every label sits inside the board (read-only)."""
    problems = []
    for s, x, y, h, stroke in TEXT:
        w = text_width(s, h, stroke)
        x1 = x + w
        y0, y1 = y - 0.08 * h, y + 1.08 * h
        if x1 > BOARD_W - 1.0 or x < 1.0 or y0 < 0.8 or y1 > BOARD_H - 0.2:
            problems.append((s, x, y, x1, y0, y1))
    return problems


def connect(port: int | None) -> Wright:
    if port is None:
        port = os.environ.get("WRIGHT_PORT")
    if port:
        return Wright.connect(host="127.0.0.1", port=int(port), publish=False)
    return Wright.open()


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--port", type=int, default=None, help="wright TCP engine port")
    ap.add_argument("--no-exports", action="store_true", help="skip STL/3MF/STEP exports")
    args = ap.parse_args()

    problems = check_text_layout()
    if problems:
        print("Text layout warnings:", *problems, sep="\n  ")

    cad = connect(args.port)
    cad.initialize()
    # Close the old scratch document if this is a rebuild over it
    for d in cad.list_documents():
        if d.get("name") == "scratch-test":
            cad.call("close_document", {"doc": d["doc"]})
    doc = cad.document(BOARD_NAME, reset=True, doc=1)
    b = Builder(cad, doc)

    board_e = build_board(b)
    build_pads(b)
    build_copper(b)
    silk_g = build_silk_graphics(b)
    silk_t = build_silk_text(b)

    print(f"Built doc {doc}: {b.count} commands, {len(cad.get_scene(doc)['entities'])} entities")
    print(f"  substrate={board_e} silk_graphics={silk_g} silk_text={silk_t}")

    # Embed this script as the canonical source recipe
    source_text = Path(__file__).read_text(encoding="utf-8")
    cad.call("save_document", {"doc": doc, "path": "am_radio_pcb.wcad",
                               "source": {"language": "python", "text": source_text}})
    print("Saved am_radio_pcb.wcad")

    if not args.no_exports:
        # Full coloured multi-part build and neutral exchange formats
        for method, path in [
            ("export_3mf", "exports/am_radio_pcb.3mf"),
            ("export_stl", "exports/am_radio_pcb.stl"),
            ("export_step", "exports/am_radio_pcb.step"),
        ]:
            try:
                r = cad.call(method, {"doc": doc, "path": path})
                print(f"{method}: {path} ({r.get('bytes', '?')} bytes)")
            except Exception as exc:  # noqa: BLE001
                print(f"{method} failed: {exc}")
        # Board-only STL (drilled substrate, no copper/silk solids)
        try:
            r = cad.call("export_stl", {"doc": doc, "path": "exports/am_radio_pcb_board.stl",
                                        "entities": [board_e]})
            print(f"export_stl board-only: exports/am_radio_pcb_board.stl ({r.get('bytes', '?')} bytes)")
        except Exception as exc:  # noqa: BLE001
            print(f"board-only STL failed: {exc}")


if __name__ == "__main__":
    main()
