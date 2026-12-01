# Out-front bike computer mount — 31.8 mm road handlebar

A one-piece, 3D-printable out-front mount: a split clamp that bolts around the
handlebar, a tapered arm, and a Garmin-compatible quarter-turn cradle with a spring-loaded click.

![mount](mount.png)

| | |
|---|---|
| Bar clamp | 31.8 mm ("oversize" road bar), bore Ø32.4 for print clearance |
| Clamp bolt | 1 × M5 × 20 + washer + nut (nyloc), counterbored head |
| Cradle | Ø35 outside, Ø26 lip opening, 1.8 mm tab slot |
| Detent | spring tongue in the floor, ≈3 N click |
| Arm reach | 52 mm from bar centre to cradle centre |
| Size / mass | 35 × 100 × 44 mm, 13.7 cm³ ≈ 17 g in ASA |
| Print | base down as modelled, 25 % overhang, supports under the head + in the bore |

![cradle](docs_cradle.png)

## Files

| file | what |
|---|---|
| `mount.stl` / `mount.3mf` | the finished part, already sitting on the bed |
| `mount.wcad` | Wright document (program + parameters + the script below) |
| `mount.py` | the parametric source — edit, run, done |
| `mount_drawing.svg` | dimensioned front/top/right/iso sheet |
| `docs_detent.png` | section drawing of the detent tongue (`detent_figure.py`) |

Rebuild everything with `python mount.py`.

## The interface

The cradle is a two-tab quarter-turn seat sized from the published community
measurements of the Garmin interface (Garmin publishes no drawing, so treat
these as the starting point, not gospel):

| feature | value | source range |
|---|---|---|
| lip opening | Ø26 | 26–26.5 |
| lip thickness band (slot height) | 1.8 | tab 1.5–1.75 + clearance |
| lip radial depth | 1.5 | 0.75–1.3 overlap |
| entry notches | 11.4 wide, 180° apart | tab 11 + 0.4 |
| cradle outside | Ø35 | 32.5–36 |

Tabs enter through the two notches (**front/back**, i.e. along the bike), then
rotate 90° so they sit under the lips (**left/right**) — the orientation Edge
units and Varia lights use. The 1.8 mm slot means the tab lands on the cradle
floor with ~0.3 mm of play and the lip holds it down.

## Printing

Print it exactly as it comes out of the box — cradle opening up, bar bore
horizontal, bottom land on the bed. **Do not print it on its side**: the lips
would end up in the Z direction and split between layers at the root.

* 0.2 mm layers (the 1.8 mm slot then lands on nine whole layers)
* 4 walls, 40 % infill, supports under the head and inside the bar bore
* **ASA or PC** for anything that lives in the sun. PETG for a shaded bar or a
  trainer bike. PLA only for a fit check — it creeps in a hot car and the mount
  starts to rattle.
* 5 perimeters in the arm and around the cradle ring
* the detent's 0.8 mm slots need no support, but do not let the slicer bridge
  them shut — check them in the preview and clear them with a blade

Support removal: the only awkward spot is the top of the Ø32 bore. A rough bore
is fine — it grips the bar.

## The click

The floor carries a spring tongue — that's what makes it feel like a Garmin mount
instead of a friction fit.

![detent](docs_detent.png)

A 0.8 mm U-shaped slot frees a 1.2 mm wide rib of the 3 mm cradle floor; it stays
attached at the back and springs down at the front. On top of the free end sits a
0.4 mm ramp that the device's tab rides over for the last few degrees of the
quarter turn. The tab holds the tongue down, and the tongue pops up behind it —
that is the click, and the steep face of the ramp is what resists turning back.

| | |
|---|---|
| leaf | 1.2 × 3.0 × 12.6 mm (rib × floor thickness × free length) |
| slots | 0.8 mm, cut right through the floor |
| ramp | 0.4 mm crest, ~15° climb, ~60° far side |
| spring rate | ≈ 8 N/mm |
| click force | ≈ 3 N at the crest (tune with `det_bump_h`) |
| peak stress | ≈ 23 MPa at full 0.4 mm deflection |

It is deliberately a rib, not a thin membrane: 3 mm of material deep means it
springs in Z (bending about the floor's own axis) while staying stiff sideways,
so it needs no relief pocket underneath and prints with the rest of the floor.

## Fit and test

1. Slide the clamp over the bar, leave the bolt just snug.
2. Twist the computer in with the tabs front-to-back, then a quarter turn
   clockwise as you look at the screen. It should drop in with no force, turn
   without binding halfway, and click onto the floor.
3. Tighten the M5. The clamp closes 1.8 mm of slot; you should see the gap
   nearly disappear.
4. Shake it hard, then ride with a lanyard for the first few rides.

If the device will not go in, the notches or the slot are tight — sand the
notch walls, not the lips. If it rattles, the slot is too tall for your
device's tabs: it is a parameter (`lip_bot`), measured in whole layers.

If the click is too light, raise `det_bump_h` in 0.1 mm steps; if the device
fights the last few degrees, lower it or move `det_crest_y` 0.5 mm one way. Clear
the two 0.8 mm slots with a knife blade after printing — a fused slot is a dead
spring.

## Design notes and limits

* **The detent is a spring, not a latch.** The tongue holds the tab, but a hard
  enough knock can still push it back over the ramp — the same as a real Garmin
  mount, only with more give. Print in a stiff filament if you care.
* The tongue is the only tuned part of the model. Its force scales as the cube
  of `floor_z - head_z` (the floor thickness) and inversely with the cube of the
  leaf length, so if you change either, re-read the click force printed by
  `python mount.py`.
* The lip's inner-bottom edge is sharp. If the tab catches on the first
  overhang layer, run a 0.4 mm chamfer along it (or scrape it with a blade).
* The clamp has ~0.5 mm of take-up; it is sized for a nominal 31.8 bar, not for
  a 32.4 one.
* Bolt holes and the bore are modelled at nominal + clearance, not tapped.

## Changing it

Everything lives in the `P` dict at the top of `mount.py` — bar diameter, arm
length, cradle geometry, clearance. Change a value and re-run; the document is
fully parametric and the `.wcad` replays identically.
