#!/usr/bin/env python3
"""Draw docs_detent.png: a plan section and a through-section of the detent
spring tongue, straight from the exported mesh.

    python detent_figure.py            # after mount.py has written mount.stl
"""
from __future__ import annotations

import struct

import numpy as np
from PIL import Image, ImageDraw

STL = "mount.stl"
OUT = "docs_detent.png"

# model -> print frame: the part is moved so its bbox spans x +-17.5, y +-50.25,
# z 0..44.26, i.e. the cradle centre ends up at (0, 32.75); the seat is z 40.76.
CX, CY = 0.0, 32.75
SEAT = 40.76


def load_tris(path: str) -> np.ndarray:
    raw = open(path, "rb").read()
    n = struct.unpack("<I", raw[80:84])[0]
    rec = np.frombuffer(raw[84:84 + n * 50], dtype=np.uint8).reshape(n, 50)
    return rec[:, 12:48].copy().view("<f4").reshape(n, 3, 3).astype(float)


def slice_plane(tris, axis: int, value: float):
    """Segments where the triangles cross a plane normal to `axis`."""
    u, w = [a for a in (0, 1, 2) if a != axis]
    out = []
    for t in tris:
        p = []
        for i in range(3):
            a, b = t[i], t[(i + 1) % 3]
            if (a[axis] - value) * (b[axis] - value) < 0:
                f = (value - a[axis]) / (b[axis] - a[axis])
                q = a + (b - a) * f
                p.append((q[u], q[w]))
        if len(p) == 2:
            out.append(p)
    return out


def fill_spans(segs, lo: float, hi: float, step: float):
    """Scanline fill of a set of closed loops, one span list per scan line."""
    rows = []
    y = lo
    while y <= hi:
        xs = []
        for (ax, ay), (bx, by) in segs:
            if (ay > y) != (by > y):
                xs.append(ax + (y - ay) * (bx - ax) / (by - ay))
        xs.sort()
        rows.append((y, [(xs[i], xs[i + 1]) for i in range(0, len(xs) - 1, 2)]))
        y += step
    return rows


def panel(segs, win, scale):
    """win = (u0, u1, v0, v1); v grows upwards in the picture."""
    u0, u1, v0, v1 = win
    W, H = int((u1 - u0) * scale), int((v1 - v0) * scale)
    img = Image.new("RGB", (W, H), "white")
    dr = ImageDraw.Draw(img)
    step = 0.25 / scale
    for v, spans in fill_spans(segs, v0, v1, step):
        yy = H - (v - v0) * scale
        for a, b in spans:
            if b <= u0 or a >= u1:
                continue
            dr.line([(max(a, u0) - u0) * scale, yy, (min(b, u1) - u0) * scale, yy],
                    fill=(212, 214, 219), width=1)
    for (ax, ay), (bx, by) in segs:
        if max(ax, bx) < u0 or min(ax, bx) > u1 or max(ay, by) < v0 or min(ay, by) > v1:
            continue
        dr.line([((ax - u0) * scale, H - (ay - v0) * scale),
                 ((bx - u0) * scale, H - (by - v0) * scale)], fill=(40, 42, 46), width=2)
    return img


def main() -> None:
    tris = load_tris(STL)
    S = 40  # px per mm

    # A: plan section 2 mm below the seat -- the tongue, its two slots and the wall
    plan = panel(slice_plane(tris, 2, SEAT - 2.0),
                 (9.5, 18.0, CY - 7.0, CY + 9.0), S)
    # B: through-section at x = 13.1 (mid-rib): floor, ramp, lip and wall
    cut = panel(slice_plane(tris, 0, 13.1),
                (CY - 7.0, CY + 9.0, SEAT - 3.2, SEAT + 2.6), S)

    pad, head = 18, 34
    W = max(plan.width, cut.width) + 2 * pad
    H = head + plan.height + 12 + head + cut.height + pad
    img = Image.new("RGB", (W, H), "white")
    dr = ImageDraw.Draw(img)

    y = head
    img.paste(plan, (pad, y))
    dr.text((pad, 10), "A  plan section, 2 mm below the seat: the freed tongue"
            " (1.2 mm rib) sits inside a 0.8 mm U-slot", fill=(30, 30, 30))
    dr.text((pad + 4, y + plan.height - 20), "root (stays attached)", fill=(90, 90, 90))
    dr.text((pad + 4, y + 6), "free end", fill=(90, 90, 90))
    y += plan.height + 12 + head
    img.paste(cut, (pad, y))
    dr.text((pad, y - head + 10), "B  section through the rib (x = 13.1): 3 mm floor, "
            "0.4 mm ramp, 1.8 mm lip slot", fill=(30, 30, 30))
    img.save(OUT)
    print(f"wrote {OUT} ({img.width}x{img.height})")


if __name__ == "__main__":
    main()
