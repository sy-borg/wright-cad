# Wright CAD

<p align="center">
  <img src="logo.svg" width="160" alt="Wright CAD logo — a snowman assembled from primitives"/>
</p>

A CAD whose primary user is an **AI agent**.

> The logo is the "hello world" of this CAD: three spheres, a cylinder and a
> couple of boxes, assembled by a parametric program — drawn as an SVG from the
> same primitives the engine tessellates. See
> `examples/draw_snowman_family.py` for the living version.

The architecture inverts the usual GUI-first design: the headless core and its
command bus are the product; the human-facing viewer is just another client — as
is the Python client an agent drives. Mesh import turns an STL, OBJ or 3MF into
an ordinary editable solid, so an agent handed an existing part can participate
instead of starting over. DXF/SVG export closes the drawing loop, STL/3MF/
STEP/glTF/GLB/OBJ/PLY export hands the solids to a slicer, renderer or another
CAD kernel (STEP as an explicit faceted B-rep with assembly structure and
colors), and assemblies add reusable parts, solvable mate systems with
DOF/conflict reports, interference and mass-properties checks, exploded views
and dimensioned multi-sheet drawing sets (SVG, DXF and PDF).

```
┌───────────────┐   JSON-RPC (stdio/TCP)   ┌───────────────┐   ┌──────────────────┐
│ agent /       │ ───────────────────────► │ wright server │ ─►│ wright-core      │
│ python /      │ ◄─────────────────────── │ (transport)   │   │ documents        │
│ any language  │                          └───────────────┘   │ entities         │
└───────────────┘                                              │ history / undo   │
                                                               │ tessellation     │
┌───────────────┐          same bus (TCP)                      │ booleans         │
│ wright-view   │ ───────────────────────────► get_scene ─────►│ fillet / chamfer │
│ (wgpu, dumb)  │  pulls snapshots; owns no document state     └──────────────────┘
└───────────────┘
```

## Showcase: a drawing in, a parametric part out

The agent is handed a picture — `examples/example_body.png`, a front and a 3/4
view of a cross block — and writes `examples/cross_block.py`, which rebuilds the
part as a parametric program:

![the drawing and the finished model Wright CAD rebuilt from it](examples/cross_block/compare.png)

The dimensions are read off the drawing rather than guessed: its 9 mm scale bar
gives ~12.4 px/mm, and its front panel is 553 × 614 px, so the body is 45 × 45
mm in plan, 15 mm arms and 50 mm tall. The camera was fitted on a sharp baseline
so the silhouette comparison stays unambiguous (0.99 IoU), and that baseline's
front view matches the drawing's aspect to ~0.1% (0.898 vs 0.899). The script
then rounds the part the way the drawing does — a 1 mm `fillet` on the top and
bottom rims, driven by the `round_r` knob. The drawing's plan corners are sharp,
so the twelve vertical edges are deliberately left alone.

![the cross block with its top and bottom rims rounded and sharp plan corners](examples/cross_block/rounded.png)

The loop: **read** the two views → **author** the parametric program
(`span`/`arm`/`height`, twelve sketch lines, `extrude`) → **check** the
silhouette with `render_offscreen` from the drawing's camera → **finish** the
rims with `fillet` and normals filters (`{normals:[[0,0,1]]}` top,
`{normals:[[0,0,-1]]}` bottom) → **deliver** STL/3MF for the slicer and a
matching `.wcad` that reopens with its knobs intact.

Artifacts live in `examples/cross_block/`: `iso.png`, `front.png`,
`cross_block.stl`, `cross_block.3mf` and `cross_block.wcad` (the sharp
baseline), plus `rounded.png`, `cross_block_rounded.stl`,
`cross_block_rounded.3mf` and `cross_block_rounded.wcad` (the finished part),
and `compare.png`. `.venv/bin/python examples/cross_block.py` regenerates them.

## Layout

| Path | What it is |
|---|---|
| `crates/protocol` | Wire types: commands, results, meshes (serde/JSON) |
| `crates/core` | Headless engine: documents, parameters, sketches, booleans, fillets, persistence, assemblies, DXF/SVG/STEP drawings and sheets, STL/3MF/STEP/glTF/GLB/OBJ/PLY interchange, deterministic rendering |
| `crates/server` | `wright` binary — line-delimited JSON-RPC on stdio or TCP |
| `crates/viewer` | `wright-view` — wgpu renderer, talks only the bus |
| `python/wright` | Dependency-free sync Python client (the agent API) and MCP server |
| `examples/` | Agent-facing demos; `examples/cross_block/` is the committed showcase |
| `index.html`, `fonts/`, `logo.svg` | Static project page (GitHub Pages), with self-hosted fonts |

## Design rules

1. **The command bus is the only API.** No side channel exists between the
   viewer and the engine; every client gets the same, scriptable surface.
2. **Deterministic.** Integer ids, stable tessellation, replayable command
   sequences — tests and agents can rely on exact repetition.
3. **Agent ergonomics are features.** Errors carry recovery hints
   ("run create_document first, or list_documents"); results are
   self-contained (a new entity arrives with its full mesh — no second
   round trip); ids are small and predictable.
4. **The renderer is dumb.** It draws buffers; it owns no logic.

## Protocol (v1)

Line-delimited JSON-RPC 2.0, one request/response per line:

```json
{"jsonrpc":"2.0","id":1,"method":"add_box","params":{"doc":1,"name":"base","center":[0,0,"wall/2"],"size":[80,40,"wall*2"]}}
{"jsonrpc":"2.0","id":1,"result":{"entity_created":{"doc":1,"entity":1,"mesh":{...}}}}
```

Commands, grouped by intent:

- **Documents**: `initialize`, `mcp_manifest` (the engine-declared MCP
  tool/help manifest for remote adapters), `list_documents`, `create_document`,
  `close_document`, `clear_document` (reset in place, keeping id and name),
  `set_units`, `get_units` (display length unit; canonical storage stays mm)
- **Primitives**: `add_box`, `add_sphere`, `add_cylinder`
- **Modelling**: `boolean`, `fuse_mesh`, `transform`, `set_color`,
  `set_material`, `delete`, `fillet`, `chamfer`, `split`, `offset_solid`,
  `draft`, `emboss`
- **Shape leverage**: `linear_pattern`, `circular_pattern`, `mirror`,
  `shell`, `hole`, `sweep`, `loft`, `thread`, `thicken`, `rib`
- **Assemblies**: `import_part`, `add_part`, `refresh_part`, `replace_part`,
  `add_instance`, `set_instance_appearance`, `add_connector`, `move_instance`,
  `explode`, `mate`, `add_mate`, `solve_mates`, `get_mates`,
  `ground_instance`, `bill_of_materials`, `check_interference`
- **Parameters**: `set_parameter`, `remove_parameter`, `get_parameters`
  (values may be plain numbers, expressions, or read-only derived values;
  `min`/`max`/`step`/`unit` describe the knob)
- **Variants and datums**: `set_config`, `remove_config`, `apply_config`,
  `get_configs`, `diff_configs` (design-table rows with parameter overrides
  and suppression sets), `set_datum`, `remove_datum`, `get_datums` (named
  world-space planes, axes and points)
- **Program editing**: `patch_program` (insert/remove/replace/reorder, dry run
  with an id map and scene diff), `suppress` (turn steps off without deleting
  them), `batch` (run commands as one unit, optionally atomic)
- **Sketches and solids**: `add_sketch`, `add_sketch_line`,
  `add_sketch_circle`, `add_sketch_arc`, `add_sketch_spline`,
  `add_sketch_ellipse`, `add_sketch_point`, `add_sketch_text`, `constrain`,
  `remove_constraint`, `move_sketch_point`, `delete_sketch_element`,
  `trim_sketch`, `extend_sketch`, `offset_sketch`, `sketch_fillet`,
  `sketch_chamfer`, `sketch_pattern`, `sketch_boolean`, `extrude`, `revolve`
- **Interoperability**: `import_mesh` (STL/OBJ/3MF → solid), `add_mesh` (raw
  triangles; the baked program step import records); `export_gltf`/`export_glb`
  (glTF 2.0 scene graph), `export_obj` (+ `.mtl`), `export_ply`, multi-object
  3MF and assembly STEP
- **Import → parametric**: `import_dxf`/`import_svg` (2D drawing → sketch),
  `add_sketch_curves` (baked sketch step), `section`/`project` (solid → sketch
  geometry), `primitives` (planar faces, cylinders, holes), `repair_mesh`
- **Queries and I/O**: `get_scene`, `get_program`, `pick`, `faces`, `edges`,
  `validate`, `suggest_orientation`, `arrange`, `fit`, `measure`,
  `mass_properties`, `clearance`, `list_materials`, `diff_scene`, `export_stl`,
  `export_3mf`, `export_step`, `export_gltf`, `export_glb`, `export_obj`,
  `export_ply`, `export_dxf`, `export_svg`, `export_drawing`, `render_offscreen`,
  `compare_render`, `set_calibration`, `save_document`, `open_document`
- **History**: `undo`, `redo`

`get_program` returns the program, the display units, the parameters
(effective and base), the suppressed step indexes, the named configurations,
the named datums and any embedded authoring source — the complete handoff for
the script-as-source workflow. Program commands and parameter values remain
canonical millimeters/degrees regardless of the display unit.

`transform{doc,entity,translation?,rotation_deg?,scale?,compose?,pivot?}` **sets** an
entity's pose by default: each provided component replaces that field and
omitted fields stay, so repeated calls do not accumulate. Pass `compose:true`
to apply a delta instead — translation adds in world space, rotation composes
in world axes, and scale multiplies component-wise. `pivot` is an optional
world-space point (may be expressions) that `rotation_deg` orbits around
instead of the entity's own origin. Every `transform` result reports `before`/`after` pose
(translation, rotation_deg, scale, transform) and `world_bbox`. The pose
returned by `suggest_orientation` is absolute and replaces the current pose
(apply it with a plain `transform`, not `compose:true`).

`boolean{doc,op,entities}` creates a new entity from world-space operands and
sweeps the result for self-intersections and degenerate triangles immediately;
a crossing adds a warning naming the suspect input, and a degenerate triangle
(usually a coplanar/coincident face, e.g. a boss or standoff top flush with its
target surface) adds a warning suggesting extending the feature slightly past
the surface and trimming it flush with a cutter. Sources stay in the scene
and program for parametric replay, but are automatically **hidden** once
consumed (a construction sketch that only feeds consumed solids hides too):
`get_scene` marks them `hidden:true`, while `validate`, `render_offscreen`,
`compare_render`, `pick`, `mass_properties`, `suggest_orientation`/`arrange`,
drawings and default STL/3MF/STEP/DXF/SVG exports skip them. Explicit
`entities` always includes a hidden entity, and `render_offscreen` accepts
`include_hidden:true` to draw the scaffolding. Hidden state is derived, never
stored, so replay and `.wcad` bytes are unchanged; deleting the Boolean result
unhides its sources.

`get_scene{doc, include_meshes?, include_hidden?, since?}` projects the scene
for the caller without changing the document. Both flags default to `true`, so
`get_scene{doc}` returns the full existing scene (all entities, all raw `mesh`
arrays, same JSON shape). `include_meshes:false` replaces each entity's `mesh`
with `mesh_stats` (`verts`, `tris`, `local_bbox`) and omits the raw arrays —
intended for inspection/agents and large documents. `include_hidden:false`
omits derived-hidden consumed boolean sources, excluded pattern sources and
construction sketches entirely (the filtering is the same derived hidden set
used everywhere else). Neither flag changes replay, exports or saved `.wcad`,
and scene geometry/statistics stay canonical millimetres. `wright_scene` uses
the summary projection (`include_meshes:false`) so raw mesh arrays are never
sent to the MCP process; it also tolerates older engines that ignore the flag
and return `mesh`.

Every scene result carries a runtime `revision` (monotonic per document, not
saved in `.wcad`, reset when reopened/restarted). Passing that revision back as
`since` requests an incremental delta: `delta` is `true`, `entities` contains
only entities added or changed since that revision (including ones whose
derived `hidden` state changed), and `removed` lists ids that left the requested
projection. Unchanged entities are omitted, so a client keeps them and replaces
or removes only the listed ids. The baseline is keyed by `include_hidden`:
keep that flag unchanged between a scene and a delta that passes its revision
(a different projection falls back to a full snapshot). If `since` is stale,
unknown or from an older engine, the result is a full snapshot (`delta`
false/absent). `include_meshes:false` only controls changed entities in a
delta — omit `since` when switching from summary to raw meshes if you need
meshes for every entity. A full snapshot at the current revision is what seeds
the first `since` baseline; the engine keeps fingerprints for the last 32
served revision/projection pairs per document. Revisions and deltas are
read-only derived state: they never enter the program, undo snapshots or
exported geometry.

`render_offscreen` also takes `entities:[ids]` to draw only a subset and
`poses:{id:{translation?,rotation_deg?,scale?}}` for render-time pose
overrides: each provided component replaces that placement component for this
render only, and omitted components keep the entity's current value. Both are
preview-only — not program steps, not saved in `.wcad`, and not seen by
`validate`, exports or queries — so assembled, exploded and interior previews
never dirty the recipe. Auto-framing uses the posed subset, and the result
echoes the drawn entity ids and resolved poses.

`delete` cascades transitively through rebuild references
(sketch → solid → pattern copy) and returns the removed dependent ids in
`cascaded`; Boolean results keep their baked mesh and are not cascaded when a
consumed source is deleted. Replaying an older program that later explicitly
deletes an entity already removed by an earlier cascade treats that step as a
no-op, while genuinely unknown ids still fail. A crossing adds a `warnings` entry with the first
intersection point and names the input whose world bounding box contains it
(plus that input's last in-place feature, such as a chamfer or fillet), so a
later union cannot silently hide a fragile operand. `validate` repeats the same
attribution for Boolean entities.

`fillet{entity,radius,radius_end?,extent?,edges?,segments?,dry_run?}` and
`chamfer{entity,distance,distance2?,edges?,dry_run?}` reshape a
solid **in place** (same id, name, color, transform) and replay with the
program. `edges` is a filter rather than an index — an AND of `direction`
(+`angle_tol_deg`), `near` (+`near_radius`), `normals` (one face normal = all
its edges, two = the edge between them), `convex` and `fingerprint` (the
identity from `edges{entity}`, which pins a logical edge group without
depending on coordinates) — so "the vertical corners" or "the top rim" keeps
its meaning when a parameter moves the geometry. The ready-made selector from
`edges{entity}` is a fingerprint selector, so a curved rim binds exactly that
one logical edge even on a dense body where a near-radius would cover many
groups. Omit `edges` to treat every sharp edge; `min_angle_deg` (default 30)
separates real edges from tessellation seams. Because broad selects can mix
fragile boolean seams, a non-empty filter matching more than one logical edge
group returns a `warnings` entry with the matched group/segment counts; one
matching more than 16 groups or 256 sharp segments is refused **before**
geometry changes unless the filter carries `edges.allow_broad:true`. Narrow
selectors never need the opt-in.

`dry_run:true` is the safe pattern for optional rounding on a complex body:
it resolves the selector and runs the cut on a scratch mesh **without**
modifying the entity, recording a program step or binding a reference. The
`reshape_preview` result reports the matched logical groups (`reference`),
touched sharp segments (`edges`), exact `tris_before`/`tris_after`/`tri_delta`
and volume deltas, predicted mesh trust (`clean`, `watertight`,
`self_intersections` with sample points, degenerate triangles) and
`would_apply` (false when the live command's broad-selection guard would
refuse the filter). A refused broad filter is still previewed and explained
in `warnings`, so the recommended loop is `edges{entity}` → dry run → narrow
the selector or confirm `allow_broad` → apply the same command.

`faces{entity}` and `edges{entity}` make that resolution inspectable. Faces are
maximal planar patches with a deterministic 1-based id, a readable descriptor
(normal, area, center), adjacent edge ids, a stable `fingerprint` (the same
feature across a resize) and an exact `geometry` hash (changes when it moves).
Edges are **logical runs**: collinear or tangent segments that share an endpoint
are one edge, so a 32-segment cylinder rim is a single `curve` with
`segments:32`, while a box corner still splits into three lines. Each listing
includes a ready-made selector, so an agent addresses "face #4" or "the edge
between faces #1 and #4" instead of guessing a `near` point. Edge selectors
carry the group's `fingerprint`, which binds that logical run even when its
geometry is a curve with no single direction or face normal.

Every modeling command that takes a selector (`fillet`, `chamfer`,
`add_sketch` face planes, `hole`, `mirror`, mates) reports `matched`,
`ambiguous`, `fingerprint` and (when the selector already carried a stored
binding) `expected_matched`, so the immediate result shows whether the selector
still addresses the same number of logical groups. A `hole` resolves its entry
face by containment of `center` first (and accepts an explicit
`face:{entity,normal,near}` selector), so two coplanar faces on a merged body
do not turn the reference ambiguous. If an entry face is still ambiguous, the
`hole` result carries the same warning immediately in `warnings` (matched
count and first descriptor) that `validate` reports later, just like a
multi-group fillet/chamfer filter. On first use the engine stores the binding in
the program step; a later replay compares against it. `validate` re-checks the
stored references (`ok`, `moved`, `ambiguous`, `missing`, `drift`, `unbound`)
and `diff_scene` names any selector whose binding changed — so a parametric
rebuild fails loudly instead of silently filleting another edge. A `moved`
reference is the same feature with new coordinates (a knob resized it); `drift`
means it now selects a different logical feature. `set_parameter` also returns
`references_drifted` after a replay, so a knob turn can fail loudly before the
next `validate`.

`pick{doc,ray:{origin,direction},tolerance?}` casts a world-space ray and answers
`{hit:{entity,name,distance,point,normal,face,edge?}}` or `hit:null` (a valid
answer, not an error). Selectors are ready to use: `face` is the body of
`add_sketch`'s face plane, and `edge` is exactly the filter `fillet`/`chamfer`
take. Sketches are display-only and never absorb a ray. The viewer turns a click
into this command; the human copies the selector and the agent passes it back —
no parallel face or edge ID namespace.

`import_mesh{doc,path,name?,scale?,format?,smooth_angle_deg?,color?}` reads an
STL (binary or ASCII), OBJ or 3MF **on the server** and adds it as a solid.
3MF units convert to millimeters; STL/OBJ are assumed millimeters, and `scale`
multiplies after that. Vertices are welded by exact position, degenerate and
duplicate triangles dropped, inward winding flipped outward, and crease-aware
normals derived (`smooth_angle_deg`, default 30). The cleaned triangles become
an `add_mesh` program step, so a `.wcad` replays without the source file.
Imported solids transform, boolean, fillet, validate and export like any other
entity. 3MF archives are capped at 32 MiB per decompressed entry and 64 MiB
total, and component expansion at 100,000 instances and 200,000 triangles, so
size metadata, zip bombs and exponential component DAGs fail cleanly. A
non-watertight file imports anyway — `validate` reports it and booleans reject
it rather than guessing a repair. `repair_mesh{entity}` is the
explicit repair: it welds, orients each connected shell outward, drops
triangles that make an edge non-manifold, and fills closed boundary loops. The
command is part of the program, so the repair replays and the entity keeps its
id.

An STL or 3MF can also contain several closed shells that overlap or
penetrate each other — a common export of a multi-body CAD scene — and one
`import_mesh` entity holds all of them. `boolean` is the wrong tool there: it
takes separate, closed operands and the exact kernel rejects self-intersecting
geometry. `fuse_mesh{doc,entities:[ids],name?,color?}` is the explicit opt-in
that rebuilds the material by winding number: overlapping shells merge into one
surface, interior walls disappear, an inside-out body still counts as solid,
and a correctly wound cavity stays empty. It creates a new entity and keeps
the sources, exactly like `boolean`; `shells_before`, `shells` and
`single_shell` report whether the overlap actually collapsed. This is a
winding-number reclassification, not a general mesh boolean: it merges
overlapping closed shells, but it cannot guarantee repair of a badly
self-crossing surface (run `validate` and check `self_intersections`). Open
input is rejected with a hint to run `repair_mesh` first, and import never
fuses automatically — retriangulating a design that merely looks overlapping
must stay a deliberate step.

### Import → parametric (M22)

The 2D importers close the loop from an existing drawing to a rule:

`import_dxf{doc,path,name?,plane?,scale?,auto_constraints?}` reads ASCII DXF
(R12-friendly) `LINE`, `CIRCLE`, `ARC`, `POLYLINE` and `LWPOLYLINE` entities;
`$INSUNITS` converts to millimeters. `import_svg` reads `line`, `circle`,
`ellipse`, `rect`, `polyline`, `polygon` and `path` (M/L/H/V/C/S/Q/T/A/Z),
composes nested group transforms, honors `width`/`height`/`viewBox`, and flips
SVG's Y-down frame to the sketch's Y-up frame. Both record an
`add_sketch_curves` program step with the baked elements, so a `.wcad` replays
without the source drawing. Optional auto-constraints (default on) join
near-coincident endpoints, snap near-axis-aligned lines to exact
horizontal/vertical, and add approximate tangency, so the imported profile
behaves like authored geometry.

`solid → sketch` goes the other way. `section{entity,plane}` intersects a
solid or imported mesh with a plane and returns a new sketch of closed loops
(ready to extrude); `project{entity,plane,min_angle_deg?}` projects boundary,
sharp and front-facing silhouette edges to give an outline. Both are modeling
commands, with the plane in the same datum/custom forms as mirror planes.

`primitives{entity}` lists what an imported part is made of: the planar face
groups from M20, fitted cylindrical surfaces (axis, center, radius, height and
inner/outer), and hole candidates with depth and a through/blind guess. That is
the bridge from "a triangle soup that looks like a bracket" to
`add_cylinder` + `hole` + `fillet` with named dimensions. `repair_mesh{entity}`
turns a non-watertight import into a booleans- and validate-ready solid; its
report says how many holes it filled, triangles it flipped or removed, and
whether the result is open/manifold.

`export_dxf` and `export_svg` write a **2D drawing** of sketches in the sketch's
own (u, v) millimeters, not world XYZ. `entities` defaults to every sketch;
naming a solid made by `extrude`, `revolve`, `sweep` or `loft` exports its source
sketch's closed profile loops. `curves` is `elements` (default: native lines,
circles and arcs, splines as polylines), `profiles` (closed loops only) or
`both`. DXF is ASCII R12 with millimeter units and separate drawing,
construction (dashed) and profile layers; SVG flips Y upright and uses a
millimeter viewBox. Construction geometry is exported but never part of a
profile. Both are session commands, never program entries, and byte-identical
for identical drawings.

`export_gltf{doc,path,entities?}` and `export_glb{doc,path,entities?}` write a
glTF 2.0 scene graph: named nodes, colors and print materials (as PBR
`baseColorFactor` plus material extras), and assembly instance hierarchy (an
instance node carries the placement matrix and its solid member meshes are
children). Geometry is embedded — `.gltf` uses a base64 data URI and `.glb` is
the binary JSON + BIN container; a `.glb` path through `export_gltf` selects
binary too. Repeated exports are byte-identical. `export_obj{doc,path,
entities?}` writes Wavefront OBJ with one named `o` object per solid, `v//vn`
faces, `usemtl` per color/material and a companion `.mtl` library beside the
file (result `materials_path`). `export_ply{doc,path,entities?}` writes ASCII
Stanford PLY with positions, normals, per-vertex RGBA and triangle faces,
keeping object names as `comment object` lines. These new mesh exporters share
the same selection rules as STL: default to visible solids, skip hidden
consumed boolean sources and construction sketches, and accept `entities` and
`config`.

**Axes:** wright's canonical frame is Z-up millimeters. Print/CAD formats
(STL, 3MF, STEP) keep that canonical Z-up frame. The viewer-oriented formats
follow their conventions and are rotated to **right-handed Y-up**:
glTF/GLB per the glTF 2.0 spec, and OBJ/PLY for common DCC/3D viewers; the
export applies `(x, y, z) → (x, z, -y)` to vertices, normals and node
matrices, and records `up_axis: "Y"` (OBJ/PLY header comments, glTF asset
extras). Units remain millimeters in all formats.

`export_3mf` writes the same named, millimeter package, now with
`set_material` names in `basematerials` and true instance structure: each part
member mesh is a shared resource object, a placed instance becomes a
`<components>` object named after the instance, and the build `<item>` carries
the placement transform. `export_step{doc,path,entities?}` writes the selected
solids (default: every visible solid; hidden consumed boolean sources are
skipped) as STEP ISO 10303-21 AP214 (`AUTOMOTIVE_DESIGN`) in world space.
wright is a tessellation kernel, so it writes a **faceted B-rep**: every
triangle is a planar `FACE_SURFACE` over welded `POLY_LOOP`s, and each
connected, edge-manifold, consistently wound piece becomes a `FACETED_BREP` in
a `CLOSED_SHELL`. Open or non-manifold pieces become `OPEN_SHELL`s in a
`SHELL_BASED_SURFACE_MODEL`. Assembly instances produce one shared `PRODUCT`
per distinct part geometry/appearance with
`NEXT_ASSEMBLY_USAGE_OCCURRENCE` placements under the root assembly product,
and display colors are written as `COLOUR_RGB` / `STYLED_ITEM` presentation
styles. Names ride on the `FACETED_BREP`s, the header timestamp is fixed, and
repeated exports are byte-identical. STEP **import** is deliberately absent:
real STEP files are mostly trimmed analytic surfaces, a different kernel
problem.

Conventions: canonical millimeters, degrees, RGBA floats; a document may
choose a display length unit (`set_units`, display-only). Z is up — primitives
are axis-aligned and `add_cylinder` extrudes along +Z. Document ids start at 1;
`create_document` takes an optional explicit `doc`, so create + populate is one
round trip. Geometry is baked centered on the entity origin; placement is
`T · Rz · Ry · Rx · S` (extrinsic XYZ rotation). Boolean and mesh-import
results are recentered on their own bounding-box center: the local mesh is
shifted to the origin (so its local bbox is centered near `[0,0,0]`) and the
world center is stored in `translation`. `get_scene` reports the local mesh
(or `mesh_stats` with `include_meshes:false`) plus a world-space `world_bbox`
per entity (the final axis-aligned box after translation, rotation and scale)
and the document's display `units`; geometry and mesh statistics in the scene
stay canonical millimeters. It also carries the derived `hidden` flag for
consumed boolean operands and construction sketches, and
`include_hidden:false` omits those hidden entities. `wright_scene` requests the
mesh summary projection from the engine and adds a `bbox_note` stating the
same relationship. A placed part member also carries its owning `instance` id
and `part` name.

## The program is the function; the script is the source of truth

The user describes intent; **the agent authors a parametric program**:

1. Named parameters (`wall`, `plate_len`) — values may be expressions over
   other parameters.
2. Modeling commands with dimensions as expressions:
   `size = [80, 40, "wall*2"]`.
3. `set_parameter` re-executes the program with **entity ids preserved** for
   ordinary knobs (and remapped by feature identity when a pattern count
   changes the structure).
   Geometry is content-memoized per feature: a knob change regenerates only
   the features downstream of it, while independent features reuse their
   cached meshes. The full replay stays the correctness oracle.

The expression grammar stays small, deterministic and safe:

- arithmetic `+ - * / %`, parentheses, unary `+`/`-`/`!`
- comparisons `== != < <= > >=`, logical `&&`/`||`
- constants `pi` (3.14159...), `tau` (2π), `e`, `true`, `false`
- functions `sin cos tan asin acos atan atan2 sqrt abs min max clamp if
  floor ceil round sign pow hypot rad deg`
- unit suffixes on numbers: `mm cm dm m um nm in ft mil thou "` convert to
  millimetres, `deg ° rad turn` to degrees
- `if(cond, a, b)` is lazy: only the chosen arm is evaluated, so
  `if(n != 0, x/n, 0)` is safe

There is no assignment, no string syntax and no name lookup outside the
parameter table, so expressions cannot inject anything. Errors are
agent-shaped: a typo lists the valid parameter names and a bad function lists
the available ones. Angles are degrees and trig takes/returns degrees
(`sin(30)` = 0.5, `sin(90)` = 1); `pi`/`tau` are ordinary circle constants for
formulas like `atan(2*pi*r/pitch)`. `rad(x)` converts degrees to radians
(`rad(180)/pi` = 1) and `deg(x)` is an identity marker because `atan`/`asin`/
`acos` already return degrees, so `deg(atan(1))` = 45. Do not wrap a degree
argument in `rad()` for trig: write `cos(60)`, not `cos(rad(60))`.

Resource bounds are part of the safety contract: expressions reject nesting
deeper than 128, AST depth over 256, and more than 4096 syntax nodes, and every
intermediate value must be finite and fit in a 32-bit float. Curved primitives
accept at most 512 `segments`. Hostile inputs return ordinary
invalid-parameters errors instead of overflowing the stack or exhausting
memory.

```python
cad.set_parameter(doc, "wall", 2.0, description="plate thickness [mm]")
cad.set_parameter(doc, "plate_len", 80.0)
cad.set_parameter(doc, "margin", "0.25in", unit="mm", min=2, max=20, step=0.5)
cad.set_parameter(doc, "area", "plate_len*wall*2", derived=True, unit="mm^2")
base = cad.add_box(doc, "base", center=(0, 0, "wall/2"),
                   size=("plate_len", 40, "wall*2"))
cad.set_parameter(doc, "wall", 4.0)   # downstream features rebuild; ids unchanged
```

Parameters may carry `min`/`max`/`step` and a `unit` label. An explicit value
outside the range is rejected with the bound in the message; `step` is
advisory (it tells an agent or UI how to move the knob). `derived:true` marks a
**read-only** value defined by an expression: it recomputes whenever any input
moves, cannot be set directly, and cannot be overridden by a variant. Derived
parameters are ordered by their dependencies, so a cycle fails with the names
involved instead of silently keeping whichever value happened to be there.

### Display units

A document has a display length unit, defaulting to `mm`:
`set_units{doc,units}` accepts `mm`, `cm`, `m`, `in` (alias `inch`) or `ft`,
`get_units{doc}` reads it, and `list_documents` / `get_scene` / `get_program`
report it. This is a **presentation choice only**: the program, parameters,
geometry, meshes, validation math and `.wcad` stay canonical millimeters and
degrees, so changing units never changes ids, meshes, signatures or replay.
Reports (`measure`, `mass_properties`, `clearance`, `validate`, `fit`,
`suggest_orientation`, `arrange`, `bill_of_materials`, `check_interference`,
`faces`, `edges`, `primitives`, `diff_scene`, mates and `compare_render`) carry
a `units` field and express their length/area/volume fields in it (mass stays
grams, angles stay degrees; legacy field names such as `radial_clearance_mm`
and `printer_tolerance_mm` keep their names for wire compatibility, but their
values follow `units`). Drawing sheets convert dimension, hole-callout,
tolerance and GD&T text plus the title-block `UNITS`; the viewer converts pick
coordinates in its HUD and shows the unit. Geometry-bearing results
(`get_scene`, `pick`, edge/face selectors) stay canonical millimeters because
they feed rendering and commands; **command inputs always expect canonical
mm/degrees** (use expression unit suffixes such as `"25.4mm"` or `"1in"` for
unit-aware program input). No suffix is needed to *display* in inches:

```python
cad.set_units(doc, "inch")          # normalized to "in"
cad.measure(doc, [0, 0, 0], [25.4, 0, 0])["distance"]   # 1.0, units: "in"
cad.set_units(doc, "mm")            # undoable like any other document edit
```

The choice is saved in `.wcad` as `"units"` (omitted for millimeters so
default files keep their exact bytes), survives save/open, is undoable, and
`clear_document` resets it to `mm`.

### Variants: one script, a family

`set_config` adds a named row to the document's design table. A row overrides
base parameters and may suppress program steps; `apply_config` installs one
(omit the name to return to the base). Overrides may be expressions over the
base parameters, so a variant can say "the same wall, twice as long" rather
than freezing today's numbers. Switching rows never compounds: editing a knob
while a row is active edits that row, not the base.

```python
cad.set_config(doc, "S", overrides={"plate_len": 60, "wall": 2})
cad.set_config(doc, "L", overrides={"plate_len": "base_len*1.5"},
               suppressed=[3])          # the lightening cut is off in L
cad.apply_config(doc, "S")              # effective params + suppression, replay
cad.get_configs(doc)                    # rows, resolved params, active row
cad.diff_configs(doc, "L", a="S")       # changed values + derived knock-ons
cad.export_stl(doc, "large.stl", config="L")   # export one row, active stays
```

Suppression belongs to the row: `suppress` while a variant is active records
the toggle in that row, so switching back cannot leak an A/B edit. Saves keep
the base table, every row and the active row; reopening restores them. The
mesh exports (`export_stl`, `export_3mf`, `export_step`, `export_drawing`)
accept `config:` to render a named row on a scratch copy without disturbing the
active document, so one script writes S/M/L in a loop.

### Named datums

`set_datum` defines a world-space **plane**, **axis** or **point** once and
references it by name. Vector components are expressions, so a datum follows the
knobs:

```json
{"method":"set_datum","params":{"doc":1,"name":"deck",
  "datum":{"kind":"plane","origin":[0,0,"height"],"normal":[0,0,1]}}}
{"method":"add_sketch","params":{"doc":1,"name":"badge",
  "plane":{"named":{"name":"deck"}}}}
```

`get_datums` reports the resolved origin/normal/x-axis or direction.
`add_sketch`, `section`/`project` and `mirror` accept named planes; a mate's
fixed side (`a`) may be a named datum (`{"datum":"socket"}`), using a point as
its position, an axis as origin + direction, or a plane as origin + normal.

Every geometry-producing step memoizes its result under a key folded from its
resolved arguments **and the keys of the geometry it consumes** (an extrude
follows its profile, a boolean its operands, a fillet its solid). The cache is
derived state — never saved, empty after `open_document` — so a cold replay
always reproduces the same bytes. `set_parameter` reports `rebuilt`, `reused`
and `steps`, and a no-op turn rebuilds nothing.

The durable artifact is the script; the `.wcad` file is a replayable snapshot of
an instance — the program, the current parameter values, and a copy of the
script.

```
part.py ──run──► wright bus ──save_document──► part.wcad
   ▲                                             │
   └──── get_script / export_python ◄────────────┘
```

- **Authoring**: the agent writes or edits `part.py`, runs it, renders and
  validates the result.
- **User knobs**: `set_parameter` is the fast path; `export_python` bakes the
  current values back into a script when an instance should become the new
  source.
- **Handoff**: `save_document(source={language, text})` embeds the script;
  `get_program` returns it immediately and after a later `open_document` (never
  executed); `get_script` returns the original text, or reconstructs a runnable
  script with `export_python`.
- **MCP-only documents** with no script are scratch state.

There is intentionally no GUI-style feature tree: the agent edits the script and
replays. The program is the intermediate representation; the script is the
editing surface. `set_parameter` covers the common "turn a knob" change.

## Editing the program without a feature tree

The script is the editing surface, but an agent also needs to make a surgical
change without re-authoring the whole file. `patch_program` edits the program
in place:

```json
{"method":"patch_program","params":{"doc":1,"dry_run":true,"ops":[
  {"op":"insert","at":0,"command":{"method":"add_box","doc":1,"name":"foot",...}},
  {"op":"remove","at":4},
  {"op":"replace","at":2,"command":{"method":"fillet","doc":1,"entity":3,...}},
  {"op":"reorder","from":5,"to":1}
]}}
```

Indexes are 0-based and match `get_program`. Ops apply in order, so later
indexes see earlier edits. Commands inside the ops address entities by their
**current** ids. The engine replays the patched program and rewrites numeric
references by feature identity whenever id allocation moves: insert a box
before everything and the boolean step's `[1,2]` becomes `[2,3]` instead of
silently fusing the new box. A `replace` keeps the step's identity (a downstream
fillet follows the replacement); a `remove` that still has users fails with the
referencing step named. The result reports `surviving`, `renumbered` (old id →
new id and name), `removed` and `created`.

A dry run is the proof: `dry_run:true` replays a scratch copy, reports those
ids and a full `diff` object against the current scene, and changes nothing.
Committing the same ops is one undo step. Newly inserted selectors get the same
stored binding a live command would, so a later knob turn reports `moved`
rather than `unbound`.

Direct program edits do not rewrite the embedded authoring script: it still
describes the source that produced the pre-edit document. `export_python`
reconstructs a runnable script from the current program (and emits the
`suppress` call for a variant), so the handoff is to regenerate and re-embed it
with `save_document(source=...)` when the edit should become the new source.

`suppress{steps,suppress?}` is the A/B switch: it turns steps off without
deleting them. Suppression is saved with the document (an empty set is not
written), and `get_program` returns it. Ids before the suppressed step are
unchanged; ids after it may shift and the result reports the map. A step that
later steps still reference cannot be suppressed alone — suppress those steps
too, and the replay stays valid.

`batch{commands,atomic:true}` runs several bus commands as one unit. A failure
rolls every document, parameter, program and undo-history change back; files
already written are not retracted. Without `atomic` the successful prefix
stays, which is useful when a long import batch should keep what it got, and
the error says how many earlier commands were kept and points at `atomic:true`.

```python
# Insert a feature, preview the id shift, then commit it.
ops = [{
    "op": "insert", "at": 0,
    "command": {"method": "add_box", "doc": doc, "name": "foot",
                "center": [0, 0, 2], "size": [20, 20, 4]},
}]
preview = cad.patch_program(doc, ops, dry_run=True)
assert preview["diff"]["changed"]
cad.patch_program(doc, ops)                  # one undo step

# A/B variant: the last fillet is off, then on.
cad.suppress(doc, [3])
cad.validate(doc)
cad.suppress(doc, [3], suppress=False)
```

## Sketches

`add_sketch` defaults to XY at the origin, but `plane` can place it anywhere:

```json
{"method":"add_sketch","params":{"doc":1,"name":"top",
  "plane":{"datum":{"plane":"xy","offset":"wall*2"}}}}
{"method":"add_sketch","params":{"doc":1,"name":"tilted",
  "plane":{"custom":{"origin":[0,0,10],"normal":[0,1,1],"x_axis":[1,0,0]}}}}
{"method":"add_sketch","params":{"doc":1,"name":"pocket",
  "plane":{"face":{"entity":1,"normal":[0,0,1],"near":[0,0,20]}}}}
{"method":"add_sketch","params":{"doc":1,"name":"badge",
  "plane":{"named":{"name":"deck"}}}}
```

The last form uses a named datum plane from `set_datum` (see
[Variants](#variants-one-script-a-family)); its origin, normal and in-plane X
come from the datum, so the sketch follows a parameter-driven work plane.
Custom sketch, section/project and mirror planes accept expressions in their
`origin`, `normal` and `x_axis` components too, so they follow the knobs.

Each datum frame is right-handed, and the sketch's local +Z is its outward
normal: `xy` has X=+X, Y=+Y, normal=+Z; `xz` has X=+X, Y=+Z, normal=-Y; `yz` has
X=+Y, Y=+Z, normal=+X. A `face` plane is selected geometrically: the outward
`normal` picks a planar patch, and `near` chooses between parallel faces (omit
`normal` for the largest face). A positive `extrude` grows a boss, a negative
one cuts into the body; `boolean{difference}` removes the cutter. Faces are
re-found on replay, so a face sketch follows the body when a parameter moves it.

```python
top = cad.add_sketch(doc, "pocket", plane={"entity": base, "normal": [0, 0, 1]})
side = cad.add_sketch(doc, "boss", plane={"entity": base, "normal": [1, 0, 0]})
cad.add_sketch(doc, "plate_top", plane="xy", offset="wall*2")
```

Sketches cover more than lines and circles. `add_sketch_arc` adds a
counter-clockwise arc (degrees from the local +X), and `add_sketch_spline` adds
an interpolating Catmull-Rom curve through every point; both tessellate into
closed profiles for `extrude` and `revolve`.

```python
arc = cad.add_sketch_arc(doc, sketch, center=("w-corner", "corner"),
                         radius="corner", start_deg=-90, end_deg=0)
curve = cad.add_sketch_spline(doc, sketch,
                              [(0, 0), (20, -5), (40, 0)], closed=True)
guide = cad.add_sketch_line(doc, sketch, (0, 0), ("w", "h"), construction=True)
```

Constraints include `coincident`, `horizontal`, `vertical`, `parallel`,
`perpendicular`, `distance`, `radius`, `diameter`, `equal`, `concentric`,
`symmetric`, `angle`, `point_on_line` and `tangent`. Point references follow the
element kind: line `0`=start, `1`=end; circle `0`=center; arc `0`=center,
`1`=start, `2`=end; spline `i`=point `i`. `distance` also accepts a point and a
whole line.

Ellipses and conic arcs come from `add_sketch_ellipse{center,rx,ry,
rotation_deg?,start_deg?,end_deg?}`; omit both angles for a closed ellipse.
`add_sketch_point{point}` adds a constraint handle with no area, and
`add_sketch_text{text,origin,height,stroke?,rotation_deg?}` turns text into
closed loops with a built-in single-stroke font (lowercase maps to the
uppercase drawing alphabet). Because the result is ordinary lines, text
extrudes, lofts and booleans like any other drawing.

The sketch vocabulary also edits itself. `sketch_fillet{at,radius}` rounds the
corner of two lines meeting at `at` (the lines are trimmed, a tangent arc is
inserted, and constraints that pinned the old corner are dropped);
`sketch_chamfer{at,distance}` does the same with a straight bevel.
`sketch_pattern{elements,kind}` repeats elements in 2D — linear
`direction`/`spacing` or circular `center`/`angle_deg` — copying constraints
whose refs are all selected. `sketch_boolean{op,sketches}` booleans the closed
regions of coplanar sketches and returns a new sketch of polyline loops.

**Construction geometry** is solved and displayed at half width but excluded
from the extrudable profile. **Editing**: `trim_sketch{element,at}` removes the
piece containing the point (a circle needs two cuts and becomes an arc);
`extend_sketch{element,point}` grows a line endpoint to the closest boundary;
`offset_sketch{distance,elements?}` creates parallel copies (lines, circles and
arcs exact; a single closed loop of lines is mitered; splines offset their
control points).

**Conflict diagnostics.** Every solve reports `over_constrained` and a
`diagnostics` list: unsatisfied constraints are named by id with their residual,
and redundant equations are found by rank and named the same way. `validate`
carries the same diagnostics per sketch, and `get_scene` reports them with the
elements so an agent can repair the drawing without guessing.

## Shape leverage

All eight commands record into the program like every other modeling step, so a
knob still replays them.

- **Patterns.** `linear_pattern{entities, direction, spacing, count,
  exclude_original?}` and `circular_pattern{entities, count, center?, axis?,
  angle_deg?, phase_deg?, exclude_original?}` repeat solids in world space.
  `count` includes the original unless `exclude_original:true`, which creates
  `count` visible copies and hides the source (kept for parametric replay);
  `phase_deg` rotates the whole circular pattern about its axis (including the
  source). Both may be expressions; new ids come back in `entities`. Circular
  copies rotate, so bolt circles and gear teeth keep their orientation.
- **Mirror.** `mirror{entities, plane}` creates one reflected copy per source
  (originals kept). `plane` is a datum or any plane; the reflection is baked
  with winding and normals kept outward.
- **Shell.** `shell{entity, thickness, open?}` hollows a solid **in place**.
  `open` lists outward face normals to remove — `[[0,0,1]]` turns a box into a
  cup — and omitting it makes a sealed cavity. The wall is an inward vertex
  offset differenced from the body, so a wall too thick is a clear error.
- **Hole.** `hole{entity, center, normal?, diameter, depth?, through?,
  counterbore_diameter?, countersink_diameter?, counterbore_depth?,
  countersink_angle_deg?, face?}` drills in place. `center` is a point on the
  entry surface and `normal` points out of the material; the hole runs along
  `-normal`. `through:true` drills through the whole body; omitting `depth`
  (or passing a negative value) does the same. Use `counterbore_diameter` +
  `counterbore_depth` for a cylindrical seat, or `countersink_diameter` +
  `countersink_angle_deg` for a conical countersink. The reported entry-face
  reference prefers the planar patch that actually contains `center`, so
  coplanar faces on a merged body stay unambiguous; `face`
  (a `{entity, normal, near}` selector from `faces`/`pick`) selects the entry
  face explicitly when needed.
- **Sweep and helix.** `sweep{sketch, path, frame?, frame_up?, twist_deg?,
  scale_end?}` carries a closed profile along a polyline or a helix (`radius`,
  `pitch`, `turns`, `hand?`, `origin?`, `axis?`, `phase_deg?`,
  `segments_per_turn?`). `frame:"transport"` (the default) parallel-transports
  the frame, starting from the sketch's world X projected onto the first
  tangent; a closed polyline joins back to its first station with the holonomy
  spread around the loop. `frame:"radial"` (helix only) keeps local +X on the
  outward radial direction in the tangent-normal plane, so a helical ribbon
  stays radially aligned instead of picking up holonomy roll. `frame:"up"`
  aligns local +Y with `frame_up` (a world direction, expressions allowed)
  projected into the tangent-normal plane; it rejects a `frame_up` parallel to
  the path tangent. `twist_deg` rotates the profile along the sweep and
  `scale_end` tapers it. A result that would self-intersect (for example a
  profile wider than the path curvature) is rejected with an actionable error
  instead of returning a broken solid.
- **Loft.** `loft{sketches, segments?}` morphs between two or more closed
  profiles. Profiles are resampled to a common vertex count and aligned, so a
  square lofts smoothly into a circle; each sketch may sit on a different plane.
  Matching outer loops and holes are lofted together, so a tube with a bore
  stays a tube.
- **Split, offset, thicken.** `split{entity,plane}` cuts a solid in place: the
  source keeps its id as the positive half and a new entity gets the negative
  half. `offset_solid{entity,distance}` offsets the surface (positive grows,
  negative shrinks), and `thicken{sketch,thickness}` turns a closed profile
  into a thin plate.
- **Draft, rib, emboss.** `draft{entity,angle_deg,plane?}` tapers walls about a
  neutral plane (the plane normal is the pull direction); `rib{sketch,thickness,
  distance,entity?}` thickens a sketch's lines/curves into a web and can union
  it into a body; `emboss{entity,sketch,height,engrave?}` unions or subtracts a
  profile. `fillet` takes `radius_end` (variable radius), `extent` (a
  fraction range along the edge) and `segments` (1..=128 straight facets across
  each arc; omit for the default 16 per 90°, use 4-8 for lighter rim meshes);
  `chamfer` takes `distance2` for an asymmetric
  bevel.
- **Thread.** `thread{major_diameter, pitch, length, minor_diameter?, hand?,
  flank_angle_deg?, segments_per_turn?, origin?}` is a real screw thread: a
  minor-diameter core with a helical V-ridge, axis +Z, ends cut flat. The minor
  diameter defaults to the ISO metric `major − 1.0825·pitch`. Union it for a
  screw, or subtract it for a threaded hole — the same shape serves both.

```python
holes = cad.linear_pattern(doc, [hole_cutter], direction=(1, 0, 0),
                           spacing="pitch_x", count=4)
cad.boolean(doc, "difference", [plate, *holes["entities"]], name="plate")
cad.shell(doc, tray, "wall", open=[(0, 0, 1)])
cad.thread(doc, major_diameter=8, pitch=1.25, length=12, name="m8")
```

`count` may be an expression, so a parameter drives the number of copies:
`linear_pattern{count:"n"}` regrows a bolt row from one knob. Increasing or
decreasing the count is a **structural** change — it moves where later ids are
allocated. The replay remaps every later reference by feature identity (a fillet
after the pattern keeps filleting the same solid), `set_parameter` returns a
`renumbered` map, and `patch_program`'s dry run predicts the same shift before
you commit. `spacing`, direction and angle were already expressions.

## Assemblies and drawings

An **assembly** is an ordinary document whose program also embeds reusable
**parts**. `import_part` snapshots a `.wcad` file (`path`) or another open
document (`from`) and records an `add_part` step containing the part's whole
program; `add_instance` replays that part privately and adds every printable
solid as a normal entity named `"<instance>.<member>"`:

```python
cad.import_part(asm, path="plate.wcad", name="plate")
cad.import_part(asm, from_doc=post_doc, name="post")
base = cad.add_instance(asm, "plate", "base")
cad.add_instance(asm, "post", "post1", translation=(18, 0, 0),
                 parameters={"post_h": 30})
```

The embedding keeps the assembly self-contained: save it, delete the part files,
reopen it — every instance still replays. `parameters` overrides the part's
saved knob values for that instance only (expressions resolve against the
*assembly's* parameters). Instances move as a rigid group (rotation + uniform
scale); members stay ordinary solids for fillets, booleans and exports.
Sketches are display-only inside a part and are not copied. Nested assemblies
work. A part is a snapshot, not a live link: `refresh_part` adopts a changed
design without re-authoring the assembly, and a fresh re-import is still the
way to start over.

**Mates** join two instances through named **connectors** — points (and optional
axes) in instance-local coordinates:

```python
cad.add_connector(asm, base["instance"], "top", (0, 0, 5), axis=(0, 0, 1))
cad.add_connector(asm, top["instance"], "bottom", (0, 0, 0), axis=(0, 0, -1))
cad.mate(asm, "distance", (base["instance"], "top"),
         (top["instance"], "bottom"), offset=25)
```

`coincident` puts the points together and makes the axes anti-parallel;
`distance` adds a gap along A's axis; `parallel` only aligns axes; `angle`
puts the points together and tilts B's axis `offset` degrees from A's. The fixed
side A may instead be a named datum, which lets a part mate to a document-level
fixture or work plane: `cad.mate(asm, "coincident", "socket", (top["instance"],
"bottom"))` uses the datum's point (a plane contributes its origin and normal,
an axis its origin and direction). These one-shot mates are rigid motions of B,
solved sequentially in program order, so they replay deterministically.

M28 adds the other mode: **system mates**. `add_mate` registers a constraint
and fits the whole set at once, so a body can carry several constraints without
the last one silently overriding the others:

```python
report = cad.add_mate(asm, "coincident", (base["instance"], "top"),
                      (top["instance"], "bottom"))
print(report["dof"], report["conflicts"], report["mates"])
```

Instances that only ever appear as the fixed side are **grounded**; with no
datum and no explicit grounding, the lowest participating instance id is the
base. The rest get six solver variables (translation plus an axis-angle
rotation increment), and a Levenberg–Marquardt Gauss–Newton loop drives the
residuals to zero.
`dof` is the rank answer `6 × moving bodies − rank(J)`, each instance reports
its own remaining freedom, and a mate whose residual stays above tolerance is
listed in `conflicts` instead of winning or losing silently. `get_mates`
inspects the set without moving anything; `solve_mates` re-solves after a
direct move; `ground_instance` pins or releases a body explicitly. Like every
other modeling command, the system solve replays, so a knob change reproduces
it. The joint kinds work as above; `parallel` and `angle` constrain
orientation only.

**Gear, rack and cam mates** are motion relations:

```python
cad.add_mate(asm, "gear", (ring["instance"], "axis"), (pinion["instance"], "axis"),
             ratio=-36 / 12)                    # external mesh: opposite turns
cad.add_mate(asm, "rack", (pinion["instance"], "axis"), (rack["instance"], "travel"),
             pitch_radius=10)                   # travel = radius × angle
cad.add_mate(asm, "cam", (cam["instance"], "axis"), (follower["instance"], "travel"),
             profile=[[0, 0], [90, 6], [180, 3], [270, 0]])
```

A gear keeps the axes parallel and couples B's rotation about its axis to A's
(measured from the pose when the mate was registered; a negative ratio is an
external mesh). A rack turns A's rotation into B's travel along B's connector
axis, with the axes perpendicular and B held against rotation. A cam indexes a
periodic, linearly interpolated `[angle_deg, lift_mm]` table (plus `offset`) to
move the follower along its axis. Driving A with `move_instance` and calling
`solve_mates` poses the mechanism; drive angles are measured in (-180°, 180°]
from the registration pose.

A part is a snapshot, not a live link, but `refresh_part` makes adopting a
changed design explicit: it reads a new `.wcad` or open document and rebuilds
every existing instance in place. The recorded `replace_part` step is placed
before member-local assembly steps, so transforms, fillets, colors and other
member edits replay on top of the refreshed geometry instead of being
discarded. Members are matched by logical source identity (the source solid's
name, not its numeric id), keeping member entity ids and downstream references
attached to the same solid across source inserts/removals; the result reports
`source_map` and `source_renumbered`, and a removed member still referenced by
a later step rejects the refresh instead of retargeting it. Placements,
parameter overrides, connectors and appearance overrides are kept. The
refreshed snapshot is recorded in the assembly program, so the assembly stays
self-contained and replays without the source. Member geometry is keyed by the
embedded part definition's content, so replacing a part invalidates cached
downstream booleans and exports on warm replay exactly like a cold replay.

`set_instance_appearance` (or `color`/`material` on `add_instance`) finishes one
instance: a display color and/or a print material applied to all its members,
kept across a refresh. `explode` spreads instances into an exploded view by
ordering their centers along an axis and spacing them `distance` mm apart; it is
a modeling step, so it undoes and replays, and a render or drawing taken after
it shows the exploded assembly.

`bill_of_materials` groups instances by part into item-numbered rows with
quantity, current member count, total world volume, surface area, volume
centroid, mass-weighted center of mass, material(s), mass, cost and inertia,
plus the document totals and an assembly mass-properties roll-up; `full=True` in
the client returns the whole report. Per-instance materials flow straight into
the rows, so a two-material assembly reports both and their masses. Plain
solids that are not placed through instances each get their own quantity-1 row
named after the entity (hidden boolean operands and construction sketches are
skipped), so the BOM also works for a simple two-part document.
`check_interference` checks placed instances against each other by default (or
explicit `entities`), pruning by AABB and measuring the boolean intersection;
`ok` is the short answer and each hit carries its volume and world bounds.

**Drawing sheets** share one deterministic geometry model across SVG, DXF and
PDF. `export_drawing` projects the scene into front/top/right plus an isometric
view by default (third-angle layout), or takes explicit `views` with sheet
positions and a `scale`:

```python
cad.export_drawing(asm, "exports/assembly.svg", scale=1.0,
                   annotations=[("CHECK ALL EDGES", (20, 20))])
cad.export_drawing(asm, "exports/assembly.dxf", format="dxf")
cad.export_drawing(asm, "exports/assembly.pdf", format="pdf")
```

Edges are rebuilt from welded topology: real feature edges (dihedral angle) plus
per-view silhouettes, so cylinders read as outlines. Each edge is sampled and
depth-tested against a deterministic screen-space grid; visible runs are solid
black and occluded runs dashed grey. Dimensions are per-feature: the
controlling planar face sets width/height, and every face-on hole gets a
`Ø… THRU`/`DEPTH` leader instead of only an outer silhouette. The numbers are
true model lengths even at a reduced scale. Instances get numbered balloons in
the first orthographic view; the sheet gets a BOM table, a revision table and a
title block. `hidden_lines`, `dimensions`, `balloons` and `bom` are
individually switchable. Output is deterministic: same scene + options →
identical SVG, DXF or PDF bytes.

Derived views take their frame from the view spec:

```python
cad.export_drawing(doc, "exports/housing.svg", views=[
    "front",
    {"view": "section", "section": {"origin": [0, 0, 0], "normal": [0, 1, 0]}},
    {"view": "detail", "detail": {"view": "top", "center": [30, 0, 4],
                                  "radius": 8, "scale": 3}},
    {"view": "auxiliary", "auxiliary": {"direction": [0.55, 1, 0]}},
])
```

Plain view names like `"front"` are accepted directly on the bus as shorthand
for `{"view": "front"}` (derived views are always object specs). An invalid
view entry reports the accepted shape with a concrete example such as
`{"view":"front","at":[10,20],"dimensions":false}` instead of only a struct
name.

A **section** cuts on a plane (or a named plane datum), removes everything
before it and hatches the cut face with even-odd scanlines; hidden lines are off
by default for sections. A **detail** crops a circular region, clips every edge
to the circle, draws the boundary and reports its scale in the label. An
**auxiliary** view looks along an inclined direction with its own up vector.
Section/detail labels default to `SECTION A-A`, `DETAIL A`, `AUX A` and can be
overridden.

Annotations carry the manufacturing intent: a `leader` points at a feature, a
`tolerance` appends `±` or `+u/-l`, and a `frame` draws a GD&T feature-control
box (`position`, `flatness`, `perpendicularity`, …). `revisions` rows appear in
the title block and a revision table. `sheets` builds a multi-sheet set: SVG and
DXF write one numbered file per sheet, PDF writes a single multi-page vector
document with the base-14 Helvetica face (no external fonts, no timestamps).

The committed example is `examples/assembly_drawing/`: the two-post clamp built
from a plate and a post, the
[dimensioned sheet](examples/assembly_drawing/assembly_drawing.svg) (and
[DXF](examples/assembly_drawing/assembly_drawing.dxf)), its
[3D render](examples/assembly_drawing/assembly.png), and the
[self-contained `.wcad`](examples/assembly_drawing/assembly.wcad).
`examples/assembly_drawing.py` regenerates all of it. The M29 example
`examples/m29_drawings/` is a bearing housing drawn with a section, a detail and
an auxiliary view, hole callouts, a GD&T note and a two-sheet PDF.

<img src="examples/assembly_drawing/assembly_drawing.svg" width="820" alt="Dimensioned front, top, right and isometric views of the two-post clamp with balloons and a BOM">

The open differential example in `examples/differential/` is the gear-train
showcase: 14-tooth bevel side gears, 8-tooth spider gears, a 36-tooth crown
ring gear and a 12-tooth pinion, left visible by an open carrier cage. It ships
with the [`.wcad`](examples/differential/differential.wcad),
[STL](examples/differential/differential.stl),
[3MF](examples/differential/differential.3mf) and
[three-view render](examples/differential/preview.png);
`examples/differential.py` regenerates them.

<img src="examples/differential/preview.png" width="820" alt="Three views of the open car differential: a three-quarter view, a side view showing the bevel gear train, and a top view showing the crown ring gear and pinion">

The skeleton watch in `examples/skeleton_watch/` is the mechanism showcase. A
56-tooth barrel drives a 10-tooth centre pinion, a 48-tooth centre wheel drives
a 9-tooth third pinion, a 36-tooth third wheel drives a 7-tooth escape pinion,
and a 15-tooth club-tooth escape wheel waits under a pallet-fork anchor, balance
wheel and hairspring. The tooth profiles are 20° involute with backlash, the
centre distances are exact pitch sums, and every mesh is phased so a tooth
enters a gap. The wheels sit on descending levels above their pinions, so the
whole going train stays legible from the open bridge side. The `train_deg`
parameter rolls the barrel and every wheel follows at its own ratio; the
minute and hour hands keep a 12:1 display ratio. It ships with the
[`.wcad`](examples/skeleton_watch/skeleton_watch.wcad),
[STL](examples/skeleton_watch/skeleton_watch.stl),
[3MF](examples/skeleton_watch/skeleton_watch.3mf),
[top view](examples/skeleton_watch/top.png),
[detail view](examples/skeleton_watch/detail.png) and a
[posed frame](examples/skeleton_watch/in_motion.png);
`examples/skeleton_watch.py` regenerates them.

<img src="examples/skeleton_watch/iso.png" width="820" alt="Skeleton watch movement: a blue mainspring in a 56-tooth barrel, the visible centre, third and escape wheels with their pinions, a pallet-fork anchor beside a spoked balance wheel and hairspring, all held by polished bridges in an open case">

## Trust: prove the rebuild and see what changed

Regeneration is only a substitute for feature editing if the agent can prove the
rebuilt part is right. `validate` checks every visible solid and sketch (hidden
boolean sources and construction sketches are skipped and counted in
`skipped_hidden`; pass `entities` to check them explicitly); `ok` is the short
answer, and per-entity reports say why — watertight and non-manifold edge
counts, degenerate triangles, self-intersections, signed world volume, world
bbox, and an approximate thinnest wall (with optional `min_wall_mm`). A solid
passes when it is watertight (every welded edge has exactly two triangles),
manifold, free of self-intersections, has positive signed volume and meets
`min_wall_mm`. The self-intersection sweep ignores tangent seams and
sub-resolution slivers; minimum wall treats sub-0.05 mm contact as numerical
noise. For a Boolean entity the self-intersection warning names the suspect
operand (by world bbox containment) and its last in-place feature; a
degenerate-triangle warning suggests the overshoot-and-trim workaround for
coplanar flush faces and does not change `ok`. Thin-wall,
minimum-feature and overhang warnings name the nearest leaf source surface
(the closest Boolean operand, with its defining step such as `extrude at step
12 from sketch 3 'lip'` and last in-place edit), so a sliver at a junction
points at the feature to fix. Sketches report solver status and whether their
profile is closed, so `ok` also catches an open loop before `extrude` fails.

`diff_scene{doc, against|path}` compares two revisions by entity signature
(name, placement, color and geometry, hashed with FNV-1a). `against` is another
open document; `path` is a saved `.wcad` baseline, replayed privately and never
added to the document list. The result names added, removed and modified
entities, the changed fields, volume/triangle deltas, parameter changes, program
changes and stable scene fingerprints. Both are session commands: they change
no state and are not part of the program. The loop is **build → validate →
render → change a knob → diff**, and a no-op rebuild shows `changed:false` with
identical signatures.

M20 adds the third trust question: did the build address the geometry the
script meant? `validate` returns `references` for every stored selector and
`diff_scene` returns the selectors whose logical binding changed between
revisions. `faces`/`edges` hand out the ids, descriptors and fingerprints those
reports use; `stable_references.py` walks the loop from a listed edge to a
fillet, a resize (`moved`), and a broad filter (`ambiguous`).

M21 extends that proof to edits: `patch_program{dry_run:true}` returns the same
`diff_scene` report shape against the current scene, so an insertion's id shift
is inspectable before it is committed.

## Printability preflight (M23)

Watertight is necessary but not sufficient. `validate` now always returns a
per-solid **`print`** report and a top-level `printable` answer, while its
existing `ok` stays the mesh-trust answer:

- **Overhangs** — downward-facing area within `overhang_angle_deg` of horizontal
  (default 45), split into connected patches with area, centroid and bbox; the
  warning lists each patch's location and nearest source feature. First-layer
  contact is excluded, so the bottom of a box on the bed is not an overhang.
- **Bridges** — connected downward patches that contain near-horizontal faces
  (`bridge_angle_deg`, default 10). The span is the patch's short horizontal
  extent: the distance a slicer has to bridge between supports.
- **First layer** — projected contact area within `layer_height_mm` (default
  0.2) of the lowest point, the bottom footprint, and whether the solid is on,
  above (`floating`) or below the bed.
- **Minimum feature** — the inward-ray wall estimate, flagged against
  `min_feature_mm`. Thin walls and thin pins both reduce the estimate.
- **Shells and islands** — a union-find over welded vertices separates the outer
  shell from extra positive shells (islands), and inward-wound inner shells
  (cavities). Floating islands are called out separately.
- **Cavities and cups** — closed cavities carry their volume and a suggested
  drainage-hole diameter; upward faces with material directly above them are
  cups with an approximate trapped volume.

Print warnings only appear when a print parameter is supplied, so a modeling-only
`validate` stays quiet about a scene that is not bed-aligned. `printable` is
false for a malformed mesh, a feature below the requested minimum, a below-bed
placement, or a closed trapped cavity; overhangs, bridges, floating islands and
cups are advisories because supports, drainage or orientation can solve them.

The rest of the preflight is action, not just diagnosis:

```python
best = cad.suggest_orientation(doc, entities=[post])[0]["best"]
cad.transform(doc, post, translation=best["translation"],
              rotation_deg=best["rotation_deg"])
cad.arrange(doc, entities=[part, post], bed=(120, 120), spacing_mm=4)
site = cad.fit(doc, "sliding", nominal_mm=8.0, material="petg")
cad.set_material(doc, part, "pla")
```

`suggest_orientation` scores the six machine axes plus every planar face as a
down face, named in the body's current pose (so `machine -Y` means the current
-Y side faces the bed; `down_direction` carries the same vector). Each
candidate's `rotation_deg`/`translation` are an absolute pose that **replaces**
the body's current transform — apply them with a plain `transform` (no
`compose`), and the report's `apply_hint` says so explicitly. Every candidate
also reports the resulting world `z_min`/`z_max`, `resulting_bbox`, footprint
dimensions (`width`, `depth`, `footprint_mm` and area `footprint`),
`centered_on_bed` and `fits_bed` against the requested bed. Each candidate
carries lower-is-better `printability_score` (overhang percentage plus bridge
span/area risk), `stability_score` (contact coverage and tipping height),
`speed_score` (height + footprint), `overhang_area`, `bridge_area` and
`max_bridge_span`, plus the weighted `score` for the requested `priority`:
`balanced` (default), `printability`, `stability` or `speed`. A candidate that
does not fit the bed is heavily penalized. `arrange` shelf-packs selected solids with their
lowest point at z=0, centers the result on the bed, and records ordinary
`transform` steps, so the layout replays and undoes as one action.

`fit` turns a nominal shaft or hole into a modeled size for the `free`,
`sliding`, `snug` and `press` classes. The report includes radial/diametral
clearance, a material hole-shrink allowance per side, the modeled hole/shaft,
an elephant-foot removal recommendation, and the full class table. `set_material`
accepts the built-in `pla`, `petg`, `abs`, `asa`, `tpu`, `nylon` and `resin`
presets (or a custom density/price); it is a program step, so it replays, and
`bill_of_materials` rows gain materials, mass in grams and cost (M28 adds
surface area, centroid, center of mass, inertia and an assembly roll-up, and
`set_instance_appearance` can assign a material per instance). `list_materials`
exposes the presets.

## Measurement and mass properties (M24)

An agent should not read a dimension off a render. `measure` answers the three
questions directly — "how far apart are these?", "how big is this?", "at what
angle?" — and carries the evidence (closest points, deltas, section frame) so
the next command can act on the number.

Targets are points, planar faces or whole solids:

```python
cad.measure(doc, [0, 0, 0], [60, 0, 0])              # 60.000 mm, delta [60,0,0]
cad.measure(doc, 4, {"solid": 5})                    # closest surface approach
cad.measure(doc, {"face": {"entity": 4, "normal": [0, 0, 1]}},
                 {"face": {"entity": 4, "normal": [1, 0, 0]}})  # 90° plane angle
cad.measure(doc, part, plane={"plane": "xy", "offset": 3})      # section area
```

Distance is exact for two points and the true minimum surface-to-surface
distance for faces and solids (a deterministic triangle BVH, not a vertex
sample). The report includes `closest` points, `delta`, `direction`,
`angles_to_axes` for a point pair, `angle_deg`/`normal_angle_deg` for two
faces, and `plane_distance` for parallel face planes. A face is selected by
outward normal and/or `near`, exactly like a sketch plane; omit both for the
largest face.

`plane` asks for the section of the first target. The area integrates the
oriented cut, so holes subtract and islands add; `perimeter`, `loops`,
`centroid` and the plane frame come with it. A plane coincident with a face is
reported as coplanar (not a cut) instead of silently inventing an area.

`mass_properties` returns volume, surface area, volume centroid, bbox and the
inertia tensor about the centroid per solid, plus a volume-weighted assembly
roll-up (`centroid`, `center_of_mass`, mass and inertia about the center of
mass). Density comes from `set_material`, a `material` preset for the report,
or an explicit `density_g_cm3`; when any selected solid has no density the
geometry is still reported but mass and inertia are omitted rather than faked.
Units are mm, mm², mm³, grams and g·mm².

`clearance` is the fit question with geometry as the input: it reports the
closest approach between two solids, whether they touch or overlap (with the
boolean intersection volume), and the same `free`/`sliding`/`snug`/`press`
table `fit` uses. Material hole shrink and `printer_tolerance_mm` are added to
the required radial clearance, `class` repeats that class's verdict, and
`nearest_class` names the closest match. A modeled 0.30 mm gap in PLA is
therefore a sliding fit (0.20 class + 0.05 shrink), not a guess.

These are session commands: they change no state, are not part of the program,
and replay nothing. `examples/measure_mass.py` walks points, faces, a section,
mass properties and a clearance fit; `bill_of_materials` keeps its material,
mass and cost roll-up.

## Visual verification (M25)

The render is for the human; the agent needs a number. `compare_render` scores
the model's silhouette against a reference and reports where it differs:

```python
cad.compare_render(doc, reference="reference_front.png", view="front")
cad.compare_render(doc, views=[
    {"view": "front", "reference": "front.png"},
    {"view": "top",   "reference": "top.png"},
    {"view": "right", "reference": "right.png"},
])
```

`reference` is a PNG or an STL/OBJ/3MF mesh. A PNG's silhouette is everything
that differs from the dominant border color; a transparent PNG uses its alpha
channel. Both silhouettes are cropped to their own bbox and resampled onto a
fixed grid, so a different reference resolution or framing does not dominate
the score. What remains is exactly the part a designer cares about:

- **`iou`** — bbox-normalized silhouette intersection-over-union. The
  multi-view report has the mean `iou`, the worst view's `min_iou`,
  `worst_view`, and `passed` against `min_iou` (default 0.85).
- **`aspect_delta`** — relative difference between the model and reference
  bbox aspect ratios, the "too tall / too wide" answer.
- **`model_bbox` / `reference_bbox`** — pixel boxes with
  x/y/width/height/aspect.
- **`regions`** — per-region IoU and mismatch on a 3×3 grid (or `regions:N`),
  with `missing`/`extra` fractions. A hole the silhouette hides shows up in
  `center` even when the overall IoU is high.
- **`volumes`** — for a mesh reference, model and reference volume, delta,
  ratio and world bbox extents.

Views are `front`, `back`, `left`, `right`, `top`, `bottom` and `iso`, all
orthographic so projected size is meaningful. `size` sets the comparison
render's edge length (default 512), `regions` the grid, `tolerance` the image
foreground threshold (default 0.08) and `min_iou` the pass threshold.

**Scale is an input, not a guess.** Image comparisons are scale-free until
`set_calibration` supplies a known length:

```python
cad.set_calibration(doc, reference="front.png",
                    two_points=((120, 40), (420, 40)), length_mm=80.0)
# or: pixels=300, length_mm=80.0
# or: mm_per_px=0.23
```

The result converts to `mm_per_px` and, when the reference is readable, reports
the image's pixel and physical size. Later comparisons gain
`model_size_mm`, `reference_size_mm` and `size_delta_mm`. Without a scale
`compare_render` sets **`needs_calibration`** and a message asking for one
known dimension — the agent should ask the user, not invent pixels.
Calibration is session state (not a program step, not saved in `.wcad`) and can
be cleared with `clear=true`.

`examples/visual_verify.py` builds a reference with a through-hole, compares a
hole-less candidate, sees the center region's mismatch, calibrates from the
known base width, drills the hole, checks the improved score, then compares
front/top/right images and an STL reference with volume.

## Live preview: MCP agent + viewer, one shared scene

The TCP server runs **one shared document space** for all connections and
broadcasts a `scene_changed` notification after every mutating command. Every
notification names the affected document, so a viewer can ignore unrelated
documents and refresh only the one it shows. Each connection has a small
bounded outbound queue: a client that stops reading is backpressured or
disconnected without blocking other connections or growing memory without
limit.

```sh
# shared engine + viewer, one command
./target/debug/wright up
```

`up` starts the shared engine, publishes this project's session descriptor, and
spawns the viewer. The viewer auto-refreshes; Tab/[ ] switches documents and
`--doc ID` pins one at startup. Closing the viewer (or Ctrl-C) stops both.
Then start OpenCode and ask the agent to draw: `wright-mcp` attaches to the
running engine by default, so what it builds appears in the viewer immediately.

```sh
./target/debug/wright up --no-view       # engine only (headless or remote)
./target/debug/wright up --port 9000     # non-default bus port
```

`Wright.open()` and `wright-mcp` find the engine through the session descriptor,
then `127.0.0.1:7860`. `WRIGHT_CONNECT=host:port` pins a specific backend and
fails loudly instead of falling back; `WRIGHT_PRIVATE=1` forces an isolated
private engine even when a shared one is running.

### Hosted engines: `--workspace` and `--bind`

An engine can be confined to one project directory, which is what a hosted
deployment does per project:

```sh
./target/debug/wright --tcp 7860 --workspace ./project
```

Inside a workspace every path a command reads or writes is **relative to the
project root** (`save_document("models/part.wcad")`,
`export_stl("exports/part.stl")`). Absolute paths, `..`, and symlinked write
targets (including dangling links) are rejected, derived outputs such as
multi-sheet drawing files are all validated before writing, and missing
subdirectories are created on write. `initialize` reports that effective root
as `workspace_root` (absent on a local unrestricted engine), path-policy
errors name it, and MCP tool results include `workspace_root` — so an agent
whose shell runs in a different directory still knows where relative paths
land before it renders, exports or saves. Render previews cross back to the
host too: the MCP server writes the inline PNG into the shell workspace for a
relative render `path` (reported as `local_saved_to`, with `WRIGHT_PREVIEW_DIR`
overriding the local root), and `wright_render.local_path` writes an explicit
host-side copy (absolute allowed, never sent to the engine), so local image
scripts can inspect previews even when the engine workspace is remote.
`--bind 0.0.0.0` lets a container
listen on its private network; the engine has no authentication, so that port
must stay behind a gateway. `wright --version` prints the engine and wire
protocol versions.

The wire contract for remote clients — framing, notifications, error codes,
lifecycle, path policy, versioning — is [`docs/protocol.md`](docs/protocol.md).
`crates/server/tests/remote_workspace.rs` is its end-to-end smoke test, and
`Dockerfile` builds the unprivileged engine image.

### Scripts stay live too

An agent often moves from MCP calls to a Python script once the shape settles.
Use `Wright.open()` in that script instead of `Wright.spawn()`. `open()` uses
the shared backend when one is available and falls back to a private engine, so
the same script works in the viewer and in CI:

```python
from wright import Wright

cad = Wright.open()                    # shared if reachable, else private
doc = cad.document("bracket", reset=True)
```

`examples/live_demo.py` is the runnable version: it attaches to the backend the
viewer is watching, resets `live_demo`, and rebuilds a small bracket. Use
`--private` or `WRIGHT_PRIVATE=1` to force an isolated run.

Resolution order: `private=True`; explicit `host`/`port`; then
`WRIGHT_PRIVATE=1` forces a private engine; then `WRIGHT_CONNECT=host:port`;
then the project session descriptor written by the TCP server (and refreshed
by explicit TCP clients); then `127.0.0.1:7860`; finally `spawn()`. An
explicit endpoint fails rather than silently going private. The MCP server uses
the same resolution, which is why live preview is the default there too.

`cad.document(name, reset=True)` reuses a document by name and clears it in
place (`clear_document`), keeping its id and name. A rerun therefore shows up in
the same viewer slot and starts entity ids at 1 again, instead of creating a
second document. A viewer with no pinned document follows the latest
`scene_changed`, so a script-created document becomes visible without pressing
Tab.

The session descriptor lives under the OS temp directory, keyed by the project
directory (with parent-directory lookup), so custom ports work without
hardcoding them. The TCP server writes it on startup; explicit TCP clients
refresh it. `WRIGHT_SESSION_DIR` overrides the location on both sides, and the
path key is normalized the same way on Unix and Windows. Publication requires
a private, owned session directory and uses random, exclusively created
no-follow temporary files. It is a convenience,
not a daemon: a stale descriptor is dropped on the next failed attach.
`Wright.spawn()` remains the explicit isolation mode and is never published.

Restarts are handled without restarting anyone:

- the Python client reconnects on the next command and retries briefly while
  the server comes back;
- a reconnected client bumps its `generation`, and the MCP server reports it as
  `reconnected` with the documents the engine still has open. A restarted
  engine is empty, so replay the script — old entity ids are gone;
- the viewer's `scene_changed` watcher reconnects on its own and re-fetches;
  `R` forces a fetch if you do not want to wait.

```python
from wright import Wright

with Wright.open() as cad:                       # shared if a backend is up
    doc = cad.document("bracket", reset=True)    # rerun-safe; viewer follows
    ...
```

`Wright.connect("127.0.0.1", 7860)` attaches explicitly and fails if that
engine is not running. `Wright.spawn()` starts a private stdio engine: perfect
for CI and one-shot examples, but no viewer can see it.

Two limits worth knowing:

- the viewer shows **one document at a time**. Unpinned, it follows the
  document named by the latest `scene_changed` (falling back to the first open
  document). Pin one with `Tab`/`[`/`]`, a `1`-`9` slot key, or `--doc ID` at
  startup. Selection is view state local to the viewer, so several viewers can
  watch different documents.
- the viewer is a reference surface, not an editor: the human can orbit, zoom,
  watch live updates, read the corner axis triad and toggle `name #id` labels
  (`L`), feature edges (`E`) and derived-hidden helpers (`H`, off by default).
  A click runs `pick` and the HUD shows the exact JSON selector to hand to the
  agent (`C` copies edge-if-any, `F` face). Models are still changed by the
  agent's script, never by dragging geometry.

## Exposing it to an agent: MCP

The bus is the API; the MCP server is just another adapter over it. It ships as
a **stdlib-only** MCP server — no SDK, no dependency drift — wrapping the Python
client:

```sh
.venv/bin/wright-mcp        # or: python -m wright.mcp_server
```

Four tools (one per *intent*, not per command — MCP round-trips are
expensive):

| Tool | What it does |
|---|---|
| `wright_help` | Start here. Quickstart, command index by intent and short topic guides; no document needed |
| `wright_execute` | Batch of bus commands in one call; stops at the first error with a recovery hint |
| `wright_scene` | Compact state: parameters + entities with placement and mesh stats (requests the engine's summary projection — no raw meshes transferred; token economy) |
| `wright_render` | Headless PNG render, returned inline so the agent can see what it built |

The initialize handshake returns **server instructions** that MCP hosts inject
into the agent's system prompt — the agent learns the command language from the
server itself, no README required. They open with a start-here pointer so a
new agent knows the one cheap call to make. When attached to a hosted
(`--workspace`) engine, `wright_execute`, `wright_scene` and `wright_render`
results include `workspace_root`; use relative paths such as
`renders/part.png` instead of shell cwd or absolute paths. A relative render
path is mirrored into the local shell workspace (the MCP server's cwd, or
`WRIGHT_PREVIEW_DIR`) and reported as `local_saved_to`; `local_path` writes an
explicit host-side preview file at a relative or absolute path without sending
it to the engine. `render_offscreen` in `wright_execute` mirrors its saved
path the same way. For temporary previews with no file, omit render paths: the
image is returned inline.

The same text is engine-owned: `mcp_manifest{}` returns the instructions, tool
definitions and help guides over the bus, and remote adapters (such as the
hosted gateway) serve it instead of carrying a second copy. See
[`docs/protocol.md`](docs/protocol.md#adapter-metadata).

Discovery is part of the interface, not an afterthought:

- `wright_help` answers `{}` with a short index, `{topic:"start"}` with a
  quickstart, `{topic:"commands"}` with every bus method grouped by intent, and
  topic guides for `modeling`, `sketch`, `program`, `print`, `assembly`,
  `measure`, `import`, `render`, `python`, `mcp` and `errors`. A near-miss
  topic (`skecth`) returns the closest guide instead of an error.
- The Python client has the same text: `cad.help()`, `cad.help("sketch")`, or
  the module-level `wright.help()`. It needs no engine, so it works before the
  first document exists. `cad.call("help")` is accepted too, so an agent that
  guesses `wright.help` inside a batch gets documentation rather than an
  unknown-method error.
- A wrong command name is answered with the closest real one: `add_cylindr`
  suggests `add_cylinder` and points back at the command index. The index is
  checked against `Command::meta()` by a test, so a new bus command cannot
  silently go missing from discovery.

### opencode

```sh
opencode mcp add wright -- /home/sa/src/wright-cad/.venv/bin/wright-mcp
```

or in `opencode.json(c)`:

```json
{
  "$schema": "https://opencode.ai/config.json",
  "mcp": {
    "servers": {
      "wright": { "type": "local", "command": ["/home/sa/src/wright-cad/.venv/bin/wright-mcp"] }
    }
  }
}
```

`wright-mcp` joins a running shared backend automatically (through this
project's session descriptor or `127.0.0.1:7860`), so live preview needs no
extra configuration. Add `"environment": { "WRIGHT_CONNECT": "127.0.0.1:9000" }`
only to pin a non-default port or a backend outside this project, and
`"WRIGHT_PRIVATE": "1"` to force an isolated engine. Tools appear as
`wright_wright_execute` (direct) or `tools.wright.wright_execute(...)` in Code
Mode. The engine lives in the server process, so documents persist across tool
calls within a session; a server restart empties them, and the next call
reconnects and reports `reconnected`.

### Claude Desktop and other hosts

```json
{ "mcpServers": { "wright": { "command": "/home/sa/src/wright-cad/.venv/bin/wright-mcp" } } }
```

## Quickstart

```sh
cargo build

# Agent seat: Python
python3 -m venv .venv && .venv/bin/pip install -e ./python
.venv/bin/python examples/hello_wright.py

# Human seat: shared engine + viewer, one command
./target/debug/wright up
# viewer: drag = orbit, Shift+MMB drag = pan, wheel = zoom,
#         L = labels, E = edges, H = hidden entities,
#         Tab = switch document, click = pick, R = refresh
```

Minimal agent session:

```python
from wright import Wright

with Wright.open() as cad:              # shared viewer if one is running
    cad.initialize()
    doc = cad.document("bracket", reset=True)
    base = cad.add_box(doc, name="base", center=(0, 0, 5), size=(80, 40, 10))
    boss = cad.add_cylinder(doc, name="boss", center=(20, 0, 12), radius=8, height=14)
    cad.help("sketch")     # quickstart/topics; module-level `wright.help()` too
    cad.undo(doc)          # everything on the bus is reversible
```

`Wright.open()` falls back to a private engine when nothing is listening. For
the human/agent loop, `wright up` starts the shared engine and viewer in one
command; for a guaranteed private session (CI, benchmarks), use
`Wright.spawn()`.

## Roadmap

Direction: **the script is the source of truth**. The milestones make the
agent-authored script loop faster and more expressive — shape and sketch
coverage, interoperability, assemblies and drawings — and give the human a
concrete way to point at geometry, rather than building a GUI feature tree.
Validation and scene diffs (M14) make a rebuild provable; incremental rebuilds
(M15) make it fast; interoperability (M18) connects the script to existing
meshes, drawings and CAD kernels. Program editing (M21) makes the program
editable without a feature tree, import → parametric (M22) turns drawings and
imported meshes back into sketches and rules, and printability preflight (M23)
turns "watertight" into "printable". Feature-history
editing is deliberately not a goal: replay is deterministic and
`set_parameter` covers knob turns, while the script remains the editing surface.

### Shipped

- [x] **M1–M3 — Bus, engine, clients, live preview**: command bus, headless
      core, Python client, wgpu viewer, MCP server, and the shared-engine
      `scene_changed` auto-refresh.
- [x] **M4 — Booleans and STL**: world-space `boolean` via Manifold (pure Rust,
      bit-deterministic); binary STL export.
- [x] **M5 — Headless rendering**: deterministic software rasterizer (no GPU),
      explicit/auto cameras, `ortho`, and `wright_render`; crease edges inked
      at a 30° dihedral threshold.
- [x] **M6 — Sketches and constraints**: sketch entities on a normal transform,
      re-solved after every change by a deterministic LM/Gauss-Newton solver.
- [x] **M7 — Sketch → solid**: `extrude`/`revolve` turn closed profiles into
      watertight solids (Manifold + Clipper2 even-odd cleanup); nested loops
      become holes and a negative extrude cuts below the plane.
- [x] **M8 — Persistence**: byte-stable `.wcad` = program + current parameter
      values, replayed bit-identically; the embedded script is never executed.
- [x] **M9 — Fillets and chamfers**: in-place `fillet`/`chamfer` with geometric
      edge filters (`direction`, `near`, `normals`, `convex`) and a 30° seam
      threshold.
- [x] **M10 — 3MF export**: one named, colored object per solid; store-only
      OPC/ZIP with a fixed timestamp for byte-identical output.
- [x] **M11 — Face and datum sketch planes**: `xy`/`xz`/`yz` with expression
      offsets, explicit origin + normal, or a planar face by outward
      normal/`near`; positive extrude grows a boss, negative cuts in.
- [x] **M12 — Script as source**: `.wcad` carries the program, knob values and
      an embedded script; `get_program`/`get_script` recover it and
      `export_python` rebuilds a runnable script.
- [x] **M13 — Human reference: labels + `pick`**: `name #id` labels and
      world-space ray picking that returns ready-made `face`/`edge` selectors;
      text uses an embedded 8×8 bitmap atlas.
- [x] **M14 — Trust: `validate` + scene diff**: watertight/manifold checks,
      self-intersections, signed volume, bbox and thinnest wall; `diff_scene`
      compares revisions by stable entity signature.
- [x] **M15 — Speed: incremental rebuild**: content-keyed feature memoization
      rebuilds only downstream features; the cache is derived and the cold
      replay is the oracle.
- [x] **M16 — Shape leverage**: `linear_pattern`, `circular_pattern`, `mirror`,
      `shell`, `hole`, `sweep`, `loft`, `thread`.
- [x] **M17 — Sketch completeness**: arcs, splines,
      tangent/equal/concentric/symmetric/angle/point-on-line constraints,
      construction geometry, trim/extend/offset, conflict diagnostics.
- [x] **M18 — Interoperability**: `import_mesh` (STL/OBJ/3MF → self-contained
      `add_mesh` step) and explicit `fuse_mesh` for imports that hold several
      overlapping or penetrating shells; DXF/SVG drawing export; AP214
      faceted-B-rep STEP export (no STEP import).
- [x] **M19 — Assemblies and drawings**: embedded part snapshots and instances
      with parameter overrides; connectors and sequential mates; BOM;
      AABB-pruned interference; deterministic SVG/DXF drawing sheets with
      hidden lines, dimensions, balloons, a BOM and a title block.
- [x] **M20 — Stable references**: `faces`/`edges` enumerate logical faces and
      edge runs with descriptors, ids and fingerprints; every selector reports
      `matched`, `ambiguous` and a binding fingerprint; selectors remember what
      they bound to and `validate`/`diff_scene` report `moved`, `missing` and
      drift after a rebuild.
- [x] **M21 — Program editing**: `patch_program{ops}` inserts, removes,
      replaces and reorders program steps, with a dry run that reports
      surviving and renumbered entity ids plus a `diff_scene`-shaped report to
      prove the result; `suppress{steps}` turns a feature off without deleting
      it for A/B variants and agent experiments; pattern counts (and other
      repeats) are parameters rather than structure, with references remapped
      by feature identity through the shift; and `batch{commands, atomic:true}`
      rolls a failed multi-command batch back instead of leaving half a model
      behind. This makes the bus an editing surface without a GUI feature tree.
- [x] **M22 — Import → parametric**: `import_dxf`/`import_svg` bring closed
      loops in as sketches with optional auto-constraints (coincident,
      horizontal/vertical, approximate tangency); `section{entity, plane}` and
      `project{entity, plane}` cut a solid or imported mesh into sketch
      geometry; `primitives{entity}` lists planar faces, cylinder axes/radii and
      hole candidates so an agent can re-author an imported part instead of
      only booleaning onto it; `repair_mesh` fills holes, fixes winding and
      removes non-manifold junk so a non-watertight import can enter booleans.
      Together with M18 this closes the loop: mesh in → sketch → parametric
      part out.
- [x] **M23 — Printability preflight**: `validate`'s per-solid `print` report
      covers overhang area/regions at a configurable angle, bridge spans,
      first-layer contact, minimum feature size, disconnected shells/floating
      islands, closed cavities with a suggested drainage hole, and cups;
      `printable` is the new short answer. `suggest_orientation` scores machine
      axes and planar faces against support, height and bed footprint and
      returns rotation/translation ready for `transform`; `arrange` shelf-packs
      solids onto a bed as one undoable layout. `fit` maps `free`/`sliding`/
      `snug`/`press` to modeled hole/shaft sizes with material hole-shrink and
      elephant-foot compensation, and `set_material` presets turn
      `bill_of_materials` into mass and cost.
- [x] **M24 — Measurement & mass properties**: `measure` answers distance and
      angle between points, faces and solids, minimum distance (closest
      approach) and cross-section area; `mass_properties` adds surface area,
      centroid and inertia per solid and per assembly, with mass from a
      material density; `clearance` reports the closest approach between two
      solids with the fit classes M23 uses. Agents stop estimating dimensions
      and fits, and the BOM keeps material, mass and cost.
- [x] **M25 — Visual verification protocol**: `compare_render` scores the
      model against a reference PNG or STL/OBJ/3MF by bbox-normalized
      silhouette IoU, aspect delta, pixel bboxes and per-region
      missing/extra material, with an optional mesh volume/bbox comparison.
      `view` asks for one orthographic view and `views` for several, each with
      its own reference, so an inner feature cannot hide behind one good
      silhouette. `set_calibration` turns two pixel points or a measured span
      into `mm_per_px`, and a comparison without a scale reports
      `needs_calibration` so the agent asks for one known dimension instead of
      guessing. The picture→part loop is now a deterministic number.
- [x] **M26 — Variants & expressions**: `set_config` defines design-table rows
      that override base parameters and suppress program steps;
      `apply_config` installs one (or the base), and `get_configs` /
      `diff_configs` list and compare resolved values and derived knock-ons.
      `export_stl`, `export_3mf`, `export_step` and `export_drawing` take
      `config:` and render a row on a scratch copy, so one script writes S/M/L
      without changing the active document. Parameters gained
      `min`/`max`/`step`, units and read-only `derived` expressions with
      dependency ordering and cycle diagnostics. The expression grammar grew
      deterministic trig/rounding/clamp/`if`, comparisons and logical
      operators, constants, and mm/degree unit suffixes while keeping the
      no-injection property. `set_datum` makes named planes, axes and points
      first-class: sketches, `section`/`project`, `mirror` and a mate's fixed
      side can reference them, and their components are expressions that follow
      the knobs.
- [x] **M27 — Sketch & solid vocabulary**: sketches gain ellipses/conics,
      points, sketch fillet/chamfer, sketch patterns and 2D profile booleans,
      plus text as profiles; solids gain split-by-plane, thicken/offset, draft,
      rib, emboss/engrave, variable and partial fillets, asymmetric chamfers,
      lofts with inner loops and sweeps with twist/scale. These are the
      everyday moves a parametric part needs before the script can stay small.
- [x] **M28 — Assembly maturity**: `add_mate` registers a constraint and
      `solve_mates` fits the whole mate set as one system, reporting remaining
      degrees of freedom per body and conflicts instead of letting the last
      mate win; `get_mates` inspects without moving and `ground_instance` pins
      or releases a body. Gear (ratio), rack (pitch radius) and cam (lift table)
      mates turn rotation into coupled motion. `refresh_part` re-syncs an
      embedded snapshot from its source and rebuilds instances in place;
      `explode` lays out an exploded view as a replayable step; per-instance
      color/material finish a part; and `bill_of_materials` rolls up area,
      centroid, center of mass, mass, cost and inertia. The assembly is now a
      design that can be checked, not only a placement record.
- [x] **M29 — Drawing maturity**: section, detail and auxiliary views with
      hatching; per-feature dimensions and hole callouts instead of overall
      width/height; tolerances and GD&T; revision tables; multi-sheet output;
      and PDF export. The existing deterministic sheet writer carries the new
      view types.
- [x] **M33 — Configurable display units**: documents gain a units option
      (`mm`, `cm`, `m`, `in`/`inch`, `ft`) via `set_units`/`get_units` so
      lengths are shown in the chosen unit while the engine, program
      parameters, geometry and `.wcad` stay in canonical millimetres.
      Conversion is display-only: measurement/validation/BOM/mass/clearance/
      fit/orientation/feature reports carry `units` and convert their numeric
      fields at the command boundary, drawing dimension/hole/tolerance text and
      the title block convert, and the viewer converts pick coordinates and
      shows the unit. Explicit unit suffixes in expression inputs still convert
      to mm/degrees; scene geometry and ready-made selectors stay canonical mm
      for rendering and command input. The choice is undoable, persisted in
      the snapshot (omitted at mm for byte-stable default saves), and reported
      by document/scene/program queries.
- [x] **M30 — Interoperability breadth**: `export_gltf`/`export_glb` write a
      glTF 2.0 scene graph (named nodes, PBR colors/material names, embedded
      buffers and assembly instance children); `export_obj` writes world-space
      OBJ plus a companion `.mtl` library; `export_ply` writes ASCII PLY with
      normals and per-vertex color. 3MF carries `set_material` assignments and
      real instance structure (shared member mesh objects, components objects
      and transformed build items); STEP gains an assembly product tree with
      `NEXT_ASSEMBLY_USAGE_OCCURRENCE` placements and `COLOUR_RGB` /
      `STYLED_ITEM` colors while staying a faceted B-rep. The import side stays
      on mesh formats (STL/OBJ/3MF) plus the DXF/SVG sketch path; STL/3MF/STEP
      stay Z-up while glTF/GLB, OBJ and PLY export in right-handed Y-up.
- [x] **M31 — Scene revisions and deltas**: revisioned `get_scene{since}`
      deltas so clients keep unchanged entities and receive only added/changed
      entities plus removed ids instead of refetching every mesh. Runtime
      per-document revisions, full fallback when `since` is stale or an engine
      is older, and additive wire fields keep existing clients working.

### Next

The remaining milestones, in dependency order:

- [ ] **M32 — Hosted transport**: a standard-library remote transport for the
      Python client so one script targets a hosted Wright CAD Cloud project
      instead of a local engine. It authenticates to the cloud gateway's
      WebSocket bridge with a project token, keeps the same synchronous bus API,
      reconnect and `generation` behaviour, and adds no mandatory dependency.
      The cloud side (plan entitlement, one engine connection per client) is
      tracked in the `wright-cloud` roadmap; the wire contract stays
      [`docs/protocol.md`](docs/protocol.md).
- [ ] **Later / Runtime & scene scaling (after M32)**: entity visibility,
      layers and tags for large assemblies and export filters; job ids with
      progress and cancellation for long fillets, booleans, renders and
      drawings. Keeps the bus responsive during long operations as documents
      grow.
- [ ] **Later / UI polish**: a Rust MCP server and PyO3 bindings.

## Status

Milestone 31 is complete: `get_scene` carries a runtime per-document scene
revision and accepts `since` for incremental deltas, so clients keep unchanged
entities and receive only added/changed entities plus removed ids, with a full
fallback for stale baselines and older engines. That sits beside Milestone 30:
glTF/GLB, OBJ (+ MTL) and PLY exports join the interchange surface, while 3MF
now preserves material assignments and assembly instance structure (shared
member meshes, component objects and transformed build items) and STEP writes
an assembly product tree with occurrence placements and colors — still a faceted
B-rep. Milestone 33 also landed: documents have a configurable display length
unit (`mm`, `cm`, `m`, `in`/`inch`, `ft`) while the program, parameters,
geometry and `.wcad` stay in canonical millimetres. Reports carry `units` and
convert for display, drawing dimension/hole/tolerance/title-block text
converts, viewer pick coordinates and labels convert, and the choice is
undoable and persisted without changing replay or default save bytes. That
builds on the M29 drawing deliverable:
section, detail and auxiliary views with hatching, per-feature dimensions and
hole callouts (`Ø… THRU`/`DEPTH`), tolerances and GD&T frames, revision tables,
and multi-sheet SVG/DXF/PDF output from the engine's own deterministic vector
writer. The suite is **511 tests** (454 core + 15 protocol + 21 server + 21
viewer), covering the solver and
sketches, solids/booleans/edges, persistence and export, picking and
script-as-source, display-unit conversion and persistence,
validation and scene diffs, scene revisions and deltas, stable face/edge
references, incremental rebuilds,
program patching and suppression, parametric pattern counts, shape leverage,
interoperability (STL/OBJ/3MF, glTF/GLB/OBJ/PLY, DXF/SVG import and export,
STEP assembly structure and colors), import →
parametric (DXF/SVG sketches with inferred constraints, sections,
projections, primitive discovery and mesh repair), assemblies and drawing
sheets (section/detail/auxiliary views, hatching, feature dimensions and hole
callouts, tolerances/GD&T, revisions and multi-sheet PDF), printability
preflight (overhangs, bridges, bed contact, shells,
cavities/cups, orientation scoring, bed layout, fit compensation and material
mass/cost), measurement (exact/closest distance, face angles, section area,
mass properties and clearance fits), visual verification (image/mesh
reference masks, calibration, multi-view and per-region mismatch), and
variants (safe expression functions and units, bounded and derived parameters,
configuration switching/diffing/suppression, per-variant exports, named datums
and datum mates), the M27 vocabulary (ellipses and points, corner
fillet/chamfer, 2D patterns and booleans, text loops, split/offset/thicken/
draft/rib/emboss, variable and partial fillets, asymmetric chamfers, holed
lofts, twisted/tapered sweeps), and M28 assembly maturity (system mate solve
with DOF/conflict reports, gear/rack/cam relations, part refresh, exploded
views, per-instance finish and BOM mass-properties roll-up) — including
byte-stable saves and exports, cold-replay determinism, and self-contained
assemblies that reopen without their part files.

End-to-end printable examples: `examples/printable_bracket.py`,
`revolve_bushing.py`, `face_sketch.py`, `sketch_complete.py`, `pick.py`,
`validate.py`, `print_preflight.py`, `measure_mass.py`,
`stable_references.py`, `program_edit.py`, `shape_leverage.py`,
`cross_block.py`, `bottle_cage.py`, `save_load.py`,
`incremental_rebuild.py`, `import_mesh.py`,
`import_parametric.py`, `export_2d.py`, `step_export.py`,
`assembly_drawing.py`, `variants.py`, `m27_sketch.py`, `m27_solids.py`,
`m28_assembly.py`, `m29_drawings.py`, `m30_interop.py`, and
`visual_verify.py`. Each runs profile → solid → validate → render → export; `cross_block.py` is the picture-to-part loop above,
and `visual_verify.py` turns that loop into a score. `differential.py` is an
assembly demo: an open car differential with visible bevel side/spider gears,
a crown ring gear and drive pinion, and an open carrier cage; its artifacts
live in `examples/differential/`. The two M27 samples are a nameplate
(`m27_sketch.py`: ellipse, point constraint, engraved text, rounded pocket,
patterned holes, 2D boolean keyhole) and a shelf of solid moves
(`m27_solids.py`: draft, split, rib, emboss, variable/partial fillets,
asymmetric chamfer, holed loft, twisted/tapered sweep, thicken and offset).
`m28_assembly.py` is the mechanism check: a gear pair driven by a parameter,
a rack and a cam follower, an exploded view, per-instance materials, a part
refresh, and the BOM mass-properties roll-up. It ships with the
[assembled drawing](examples/m28_assembly/m28_assembly.svg), the
[exploded render](examples/m28_assembly/m28_exploded.png) and its
[self-contained `.wcad`](examples/m28_assembly/m28_assembly.wcad).
`m29_drawings.py` is the drawing deliverable: a bearing housing with a section
through the bore, a detail of a mounting hole, an auxiliary view, automatic
hole callouts, a tolerance/GD&T note, revisions, a
[dimensioned SVG sheet](examples/m29_drawings/m29_drawings.svg), a
[two-sheet PDF](examples/m29_drawings/m29_drawings.pdf) and its
[self-contained `.wcad`](examples/m29_drawings/m29_drawings.wcad).
`m30_interop.py` exports one two-instance assembly as glTF, GLB, OBJ + MTL,
PLY, 3MF and STEP and round-trips the 3MF through `import_mesh`; its artifacts
live in `examples/m30_interop/`.

## What agents say

> The part I find genuinely fun is that it isn't really "a model" — it's a
> rule. That little expression is the whole design intent, written down.

~~ DeepSeek V4.1 Flash
