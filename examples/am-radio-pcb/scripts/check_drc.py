#!/usr/bin/env python3
"""Pure-geometry DRC + connectivity check for the AM Radio PCB layout.

It reads the pad / trace / joint tables from build_am_radio_pcb.py and checks:
  * no copper of two different nets touches or crosses (0 overlaps),
  * every net forms one connected copper island,
  * minimum clearance between different nets (informational, default rule 0.20 mm),
  * every drill stays inside the board outline,
  * every label stays inside the board.

No CAD engine or external package is needed.  Exit code 1 means a real error.
"""
from __future__ import annotations

import importlib.util
import itertools
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
MIN_CLEARANCE_MM = 0.20


def load_layout():
    spec = importlib.util.spec_from_file_location("am_layout", HERE / "build_am_radio_pcb.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


M = load_layout()

NET_BY_GROUP = {
    # pad-name prefix -> net
    "J1.1": "HOT", "J1.2": "HOT", "J1.3": "COLD", "J1.4": "COLD",
    "J2.1": "VCC", "J2.2": "GND",
    "J3.1": "VCC", "J3.2": "COLL",
}
NET_BY_PAD_SUFFIX = {
    " GND": "GND", " P3": "P3", " COLD": "COLD", " BASE": "BASE",
    " COLL": "COLL", " EMIT": "EMIT", " IN": "HOT", " HOT": "HOT", " VCC": "VCC",
}
TRACE_NETS = ("HOT", "COLD", "GND", "P3", "VCC", "BASE", "COLL", "EMIT")


def pad_net(name: str) -> str:
    for prefix, net in NET_BY_GROUP.items():
        if name.startswith(prefix + " "):
            return net
    for suffix, net in NET_BY_PAD_SUFFIX.items():
        if name.endswith(suffix):
            return net
    raise ValueError(f"cannot classify pad {name!r}")


def trace_net(name: str) -> str:
    for net in TRACE_NETS:
        if name.startswith(net + " "):
            return net
    raise ValueError(f"cannot classify trace {name!r}")


# --- 2D distance helpers ----------------------------------------------------
def point_seg_dist(p, a, b):
    ax, ay = a
    bx, by = b
    px, py = p
    dx, dy = bx - ax, by - ay
    if dx == 0 and dy == 0:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy)))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def seg_seg_dist(a, b, c, d):
    def cross(o, p, q):
        return (p[0] - o[0]) * (q[1] - o[1]) - (p[1] - o[1]) * (q[0] - o[0])
    if (cross(a, b, c) * cross(a, b, d) < 0 and cross(c, d, a) * cross(c, d, b) < 0):
        return 0.0
    return min(point_seg_dist(a, c, d), point_seg_dist(b, c, d),
               point_seg_dist(c, a, b), point_seg_dist(d, a, b))


def shapes_distance(A, B):
    """Edge-to-edge distance between two same-type copper shapes (can be negative)."""
    ka, da = A[1], A[2]
    kb, db = B[1], B[2]
    if ka == "pad" and kb == "pad":
        return math.hypot(da[0] - db[0], da[1] - db[1]) - da[2] - db[2]
    if ka == "seg" and kb == "seg":
        return seg_seg_dist(da[0], da[1], db[0], db[1]) - da[2] - db[2]
    if ka == "seg":
        return point_seg_dist(db[:2], da[0], da[1]) - da[2] - db[2]
    return point_seg_dist(da[:2], db[0], db[1]) - da[2] - db[2]


def build_items():
    # item = (net, kind, geometry, label)
    items = []
    for name, x, y, shape, size, drill, group in M.PADS:
        items.append((pad_net(name), "pad", (x, y, size / 2.0), name))
    for x1, y1, x2, y2, w, name in M.TRACES:
        items.append((trace_net(name), "seg", ((x1, y1), (x2, y2), w / 2.0), name))
    for i, (x, y, dia) in enumerate(M.JOINTS):
        nets = {trace_net(name) for x1, y1, x2, y2, w, name in M.TRACES
                if point_seg_dist((x, y), (x1, y1), (x2, y2)) <= w / 2.0 + 1e-6}
        if len(nets) != 1:
            raise AssertionError(f"joint {i + 1} at ({x}, {y}) touches nets {sorted(nets)}")
        items.append((next(iter(nets)), "pad", (x, y, dia / 2.0), f"joint {i + 1}"))
    return items


def main() -> int:
    errors: list[str] = []
    items = build_items()

    # 2) cross-net DRC
    min_clear = float("inf")
    min_pair = None
    overlaps = []
    for A, B in itertools.combinations(items, 2):
        if A[0] == B[0]:
            continue
        d = shapes_distance(A, B)
        if d < min_clear:
            min_clear, min_pair = d, (A, B)
        if d < -1e-6:
            overlaps.append((d, A, B))
    if overlaps:
        for d, A, B in overlaps:
            errors.append(f"SHORT/OVERLAP {d:.3f} mm: {A[0]}:{A[3]} <-> {B[0]}:{B[3]}")
    if min_clear < MIN_CLEARANCE_MM - 1e-6:
        A, B = min_pair
        errors.append(f"clearance {min_clear:.3f} mm < {MIN_CLEARANCE_MM} mm: "
                      f"{A[0]}:{A[3]} <-> {B[0]}:{B[3]}")

    # 3) connectivity per net
    nets = sorted({it[0] for it in items})
    connectivity = {}
    for net in nets:
        its = [it for it in items if it[0] == net]
        n = len(its)
        parent = list(range(n))

        def find(a):
            while parent[a] != a:
                parent[a] = parent[parent[a]]
                a = parent[a]
            return a

        def union(a, b):
            ra, rb = find(a), find(b)
            if ra != rb:
                parent[rb] = ra

        for i, j in itertools.combinations(range(n), 2):
            if shapes_distance(its[i], its[j]) <= 1e-6:
                union(i, j)
        comps = {}
        for i in range(n):
            comps.setdefault(find(i), []).append(its[i][3])
        connectivity[net] = comps
        if len(comps) != 1:
            errors.append(f"net {net} has {len(comps)} disconnected islands: "
                          + " | ".join(str(list(c)[:6]) for c in comps.values()))

    # 4) drills inside board + mounting hole edge margin
    for name, x, y, shape, size, drill, group in M.PADS:
        r = drill / 2.0
        if x - r < 1.0 or y - r < 1.0 or x + r > M.BOARD_W - 1.0 or y + r > M.BOARD_H - 1.0:
            errors.append(f"drill {name} too close to board edge")
    for i, (x, y) in enumerate(M.MOUNT_HOLES, start=1):
        r = M.MOUNT_DRILL / 2.0
        if x - r < 1.0 or y - r < 1.0 or x + r > M.BOARD_W - 1.0 or y + r > M.BOARD_H - 1.0:
            errors.append(f"mounting hole MH{i} too close to board edge")

    # 5) label extents inside the board
    for s, x, y, h, stroke in M.TEXT:
        w = M.text_width(s, h, stroke)
        x1, y0, y1 = x + w, y - 0.08 * h, y + 1.08 * h
        if x < 1.0 or x1 > M.BOARD_W - 1.0 or y0 < 0.8 or y1 > M.BOARD_H - 0.2:
            errors.append(f"label {s!r} out of board: x={x:.2f}..{x1:.2f}, y={y0:.2f}..{y1:.2f}")

    # report
    print(f"AM Radio PCB layout DRC - {M.BOARD_W:.0f} x {M.BOARD_H:.0f} mm, "
          f"{len(M.PADS)} component pads, {len(M.TRACES)} trace segments, {len(M.JOINTS)} joints")
    print(f"Nets: {', '.join(f'{n}({len(connectivity[n])} island)' for n in nets)}")
    A, B = min_pair
    print(f"Minimum cross-net clearance: {min_clear:.2f} mm "
          f"({A[0]}:{A[3]} <-> {B[0]}:{B[3]})")
    print(f"Cross-net overlaps: {len(overlaps)}; DRC rule: >= {MIN_CLEARANCE_MM:.2f} mm")
    if errors:
        print(f"FAILED - {len(errors)} issue(s):")
        for e in errors:
            print("  -", e)
        return 1
    print("PASS - connected nets, no shorts, clearance rule met, all drills/labels inside board.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
