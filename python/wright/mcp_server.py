"""Minimal Model Context Protocol (MCP) server for Wright CAD — stdlib only.

Speaks newline-delimited JSON-RPC 2.0 on stdio (the MCP stdio transport)
and forwards tool calls to the wright command bus. Deliberately depends on
nothing but the `wright` client package: the protocol surface we need
(initialize, tools/list, tools/call, ping) is small, and zero deps beats
SDK version drift.

Design rules:
- One tool per *intent*, not per command: `wright_execute` runs a batch of
  bus commands in one call (MCP round-trips are expensive).
- Token economy: mesh payloads are summarized to stats (bbox, tri count).
  Full meshes are available via the Python client, not the model.
- The `instructions` field in the initialize result teaches the agent the
  command language — hosts like opencode inject it into the system prompt.
"""
from __future__ import annotations

import base64
import json
import os
import sys
from pathlib import Path
from typing import Any

from .client import Wright, WrightError, __version__ as CLIENT_VERSION
from .guide import help_text

SERVER_INFO = {"name": "wright", "version": CLIENT_VERSION}
DEFAULT_PROTOCOL_VERSION = "2025-06-18"
MAX_BATCH = 500

INSTRUCTIONS = """START HERE when you are new or unsure: call wright_help{} — no
document needed. It returns a quickstart, a command index by intent and short
topic guides (sketch, print, assembly, measure, import, errors, ...).
wright_execute runs bus commands in batches; wright_scene and wright_render
show you what you built.

Wright CAD is a headless parametric CAD for 3D printing.
A document holds a program: every modeling command is recorded, dimensions may be
expressions over named parameters ("wall*2"). set_parameter replays the program
deterministically (entity ids stay stable unless a pattern count expression
changes) and regenerates only the geometry downstream of the change; unchanged
features reuse memoized meshes. set_parameter reports any renumbered ids.
undo/redo revert one command each and restore parameters + program + geometry
atomically. patch_program inserts/removes/replaces/reorders program steps with a
dry run that reports surviving and renumbered ids plus a scene diff; suppress
turns a step off without deleting it for A/B variants; batch{commands,
atomic:true} rolls a failed multi-command batch back.
Units: canonical millimeters and degrees; set_units{doc,units} changes the
display unit (mm/cm/m/in/ft) for reports, drawing text and viewer labels. Z is
up. Colors are [r,g,b,a] floats 0..1.
Paths: tool results include `workspace_root` when the engine is confined to a
hosted project. In that mode every path is RELATIVE to `workspace_root`
(for example "renders/part.png"), never the shell cwd, and absolute paths or
`..` are rejected. Local unrestricted engines accept paths as sent. Render
previews are mirrored locally too: a relative render path is also saved under
the MCP host's shell cwd (reported as `local_saved_to`), and wright_render's
`local_path` writes an explicit local copy (absolute allowed; not sent to the
engine). `WRIGHT_PREVIEW_DIR` changes the local mirror root. For temporary
previews omit render `path`: wright_render returns the PNG inline without
writing a file.
Cylinders extrude along +Z. Document ids start at 1; create_document takes an
optional explicit `doc` id, so create-then-populate fits in one batch.
Workflow: create_document -> set_parameter(...) -> add primitives with expression
dimensions -> transform -> boolean ops for printable solids -> wright_scene to
verify -> validate to prove watertightness/printability and diff_scene to see
exactly what a knob changed -> suggest_orientation/arrange to put a part on the
bed -> wright_render to SEE the result (boolean operands are kept for replay but
auto-hidden from render/validate/measure/exports) -> export_stl/
export_3mf for slicing, export_step for a faceted STEP B-rep with assembly
structure and colors, export_gltf/export_glb/export_obj/export_ply for other
3D tools, and export_dxf/export_svg for 2D sketch drawings.
Sketches are
2D constraint-solved drawings placed in 3D by the entity transform: add_sketch ->
add_sketch_line/add_sketch_circle/add_sketch_arc/add_sketch_spline ->
constrain(...) re-solves after every change -> trim_sketch/extend_sketch/
offset_sketch edit the drawing -> extrude/revolve turns a closed profile into a
printable solid. Construction elements guide constraints and display but are
excluded from the profile. Sketch planes can
be the XY/XZ/YZ datum planes, an explicit origin/normal, or a planar face of an
existing solid; a face sketch's normal is the outward face normal, so a positive
extrude adds a boss and a negative extrude cuts into the body (boolean difference
removes it). Fillets and
chamfers reshape a solid in place (same entity id): fillet{doc,entity,radius,segments?,edges?,dry_run?}
or chamfer{doc,entity,distance,edges?,dry_run?}, where `edges` is a filter
({direction}, {near,near_radius}, {normals}, {convex}, {fingerprint}) instead of
an index — omit it to take every sharp edge. Ready-made selectors from
edges{doc,entity} carry the logical edge's fingerprint, so a curve rim binds
that one edge. Pass dry_run:true to preview matched groups,
triangle/volume deltas and predicted self-intersections without changing the
entity or recording a step (the safe pattern on complex bodies is edges -> dry_run -> apply). The Python script is the source of truth;
save_document -> .wcad is a replayable snapshot (program + current parameter
values + the embedded script). get_program exposes all three, so a handoff can
recover the recipe without executing it. For durable work keep the script and
pass it as save_document{source:{language:"python",text:...}}; an MCP-only
document with no script is scratch state.
When you switch from MCP calls to a runnable Python script, use Wright.open()
instead of Wright.spawn(): open() joins the shared backend the viewer watches
when one is reachable (explicit endpoint, WRIGHT_CONNECT, or this project's
session descriptor, then 127.0.0.1:7860) and otherwise starts a private engine.
Use cad.document(name, reset=True) to reuse and clear a named document, so a
rerun keeps its id and the viewer stays on it; clear_document{doc} is the bus
command behind it. Wright.spawn() is the explicit isolation mode (CI, one-shot)
and is never visible to a viewer; use it only when private execution is wanted.
A human working in the viewer can
label entities and click a face or edge; the click arrives as a pick result
whose face/edge selectors you pass straight to add_sketch/fillet/chamfer.
Shape leverage: linear_pattern/circular_pattern repeat solids (count includes the
original unless exclude_original:true, and may be an expression; circular_pattern
also takes phase_deg), mirror reflects them across a plane, shell
hollows a solid in place
(open faces listed by outward normal), hole cuts a through/blind/counterbore/
countersink hole in place (an ambiguous entry face warns immediately, matching
validate), sweep carries a profile along a polyline or helix,
loft morphs between two or more profiles, and thread builds a real screw thread
(union it for a screw, subtract it for a threaded hole).
Assemblies reuse whole parts: import_part (a .wcad file or an open document)
embeds the part's program, refresh_part adopts a changed source in place, and
add_instance places it (with per-instance parameter, color and material
overrides). add_connector names attachment points. mate is a one-shot joint;
add_mate registers a constraint solved as a system with DOF/conflict reporting,
including gear/rack/cam relations (solve_mates re-solves, get_mates inspects,
ground_instance pins a body). explode lays out an exploded view.
bill_of_materials rolls up volume, surface area, centroid, mass, cost and
inertia, check_interference answers overlaps, and export_drawing writes an SVG,
DXF or PDF sheet with orthographic, section, detail and auxiliary views,
per-feature dimensions and hole callouts, balloons and a BOM.
Printability preflight: validate also reports overhang area, bridge spans,
first-layer contact, minimum feature, shells/floating islands, closed cavities
with a suggested drainage hole, and cups; suggest_orientation scores stable
build orientations from planar faces, arrange shelf-packs solids onto the bed,
set_material assigns a preset/custom material, and fit turns a nominal shaft or
hole into a modeled size (free/sliding/snug/press) with hole-shrink and
elephant-foot compensation.
Measurement is a first-class answer, not a screenshot estimate: measure takes
two points/faces/solids and returns the exact or closest distance with the
closest points, angles from face normals, and (with plane=) the cross-section
area/perimeter/loops; mass_properties gives surface area, centroid and inertia
per solid and for the assembly, with mass from a material density; clearance
is the closest approach between two solids classified against the same
free/sliding/snug/press fits. Read-only, so agents can ask before they cut.
Visual verification turns a picture into a number: compare_render scores the
model against a reference PNG or STL/OBJ/3MF by silhouette IoU, aspect delta,
pixel bbox, per-region mismatch and optional volume; use views=[...] for
front/top/right checks so an inner feature cannot hide behind one silhouette.
set_calibration converts a known reference length (two pixel points, or a
pixel span) into mm_per_px. If compare_render says needs_calibration, ask the
user for one known dimension instead of guessing pixels; silhouette scores
still work without it.
Import → parametric: import_dxf/import_svg bring a drawing in as a
constraint-solved sketch, section/project cut or project a solid into sketch
geometry, primitives lists planar faces, cylinder axes/radii and hole
candidates so an imported part can be re-authored, and repair_mesh fills holes,
fixes winding and removes non-manifold junk. When one import contains several
closed shells that overlap or penetrate, fuse_mesh is the explicit opt-in that
rebuilds them into one printable solid; import never fuses automatically.
Documents live in the engine
process, not in this server, so a restarted backend
starts empty. When a tool result carries `reconnected`, the client rebuilt the
connection: read its `open_documents` list, replay your script if your document
is gone, and never assume old entity ids survived. The viewer reconnects and
refreshes on its own.
Failed commands report a hint; fix the named issue and retry. For an unknown
command name, the error suggests the closest real one; wright_help{topic:
"commands"} lists them all."""

EXECUTE_DESCRIPTION = """Batch-execute wright commands. Each command is an object:
{"method": "<name>", ...params} or {"method": "<name>", "params": {...}}.
New to Wright? Call wright_help{topic:"start"} first; the command reference
below is also available as short topic guides via wright_help{topic:"..."}.
Commands: initialize{} (handshake; reports `workspace_root` when confined to a
hosted project), mcp_manifest{} (the adapter manifest: instructions,
tool definitions and help guides), list_documents{}, create_document{name,doc?,
  units?} (doc is an unused id >= 1; omit it to allocate the next one — pass
  it to create+populate in a single batch; units optionally sets the display
  length unit), close_document{doc},
clear_document{doc} (reset program/parameters/geometry in place, keeping the
  id and name; undoable),
set_units{doc,units} (display length unit: mm/cm/m/in/ft, alias inch; geometry,
  program and saved files stay canonical mm; undoable and saved with the doc),
get_units{doc} (display unit),
set_parameter{doc,name,value(number|string expression),description?,min?,max?,
  step?,unit?,derived?} (returns rebuilt/reused geometry-feature counts and
  total program steps. min/max/step/unit describe the knob; derived:true makes
  the value a read-only expression that follows its inputs. Expressions support
  + - * / %, comparisons, &&/||, unit suffixes (mm/in/deg/...), constants
  pi=3.14159/tau=2*pi/e and deterministic functions sin cos tan asin acos atan
  atan2 sqrt abs min max clamp if floor ceil round sign pow hypot rad deg.
  Angles are degrees (sin(30)=0.5, sin(90)=1); pi is the circle constant
  (2*pi*r), not a half turn; rad(x) converts degrees to radians and deg(x) is
  an identity marker),
remove_parameter{doc,name}, get_parameters{doc},
set_config{doc,name,overrides?:{param:value|expr},suppressed?:[step,...],
  description?} (define/update a design-table row; does not apply it),
remove_config{doc,name},
apply_config{doc,name?} (install a row's overrides + suppression and replay;
  omit name to return to the base),
get_configs{doc} (rows, resolved parameters, active row, base parameters),
diff_configs{doc,b,a?} (changed parameter values incl. derived knock-ons and
  suppression differences; a omitted means compare against the base),
set_datum{doc,name,datum:{kind:"plane",origin,normal,x_axis?} |
  {kind:"axis",origin,direction} | {kind:"point",position},description?}
  (named world-space datum; components may be expressions),
remove_datum{doc,name}, get_datums{doc},
add_box{doc,name,center:[x,y,z],size:[w,d,h],color?},
add_sphere{doc,name,center,radius,segments?,color?},
add_cylinder{doc,name,center,radius,height,segments?,color?} (extruded along
  +Z, spanning center.z ± height/2 — no rotation needed to stand it up),
import_mesh{doc,path,name?,scale?,format?,smooth_angle_deg?,color?} (read an
  STL (binary/ASCII), OBJ or 3MF from the SERVER filesystem and add it as a
  solid; `path` should be absolute. 3MF units convert to mm automatically;
  `scale` multiplies after that. The parser welds vertices, drops degenerate
  or duplicate triangles, flips a globally inward winding, and computes
  crease-aware normals (default 30°). It records an add_mesh program step
  containing the baking triangles, so save/open does NOT need the source
  file; a non-watertight import is allowed, validate reports it. format
  overrides extension/contents detection; name defaults to the file stem),
add_mesh{doc,name,positions:[[x,y,z],...],indices:[i0,i1,i2,...],
  smooth_angle_deg?,color?} (raw triangle solid, three indices per triangle;
  normally produced by import_mesh, but useful when a client already has mesh
  data),
fuse_mesh{doc,entities:[ids],name?,color?} (EXPLICIT opt-in: rebuild one or
  more solids, including a single imported entity that holds several closed
  shells that overlap or penetrate, into one printable solid. The robust
  kernel classifies material by winding number: overlaps merge, interior walls
  disappear, inside-out shells become solid and correctly wound cavities stay
  empty. It retriangulates, which is why import never does it automatically.
  Creates a NEW entity and keeps the sources; reports shells_before, shells and
  single_shell. It classifies winding rather than performing a general mesh
  repair, so validate the result: residual self-intersections can remain.
  Open input is rejected — run repair_mesh first),
import_dxf{doc,path,name?,plane?,scale?,auto_constraints?} (read an ASCII DXF
  (LINE/CIRCLE/ARC/POLYLINE/LWPOLYLINE) into a SKETCH; $INSUNITS converts to
  mm, plane is a sketch plane (default XY); records an add_sketch_curves step
  so save/open needs no source file. auto_constraints (default true) infers
  coincident, horizontal/vertical and approximate tangency),
import_svg{doc,path,name?,plane?,scale?,auto_constraints?} (same for SVG:
  line/circle/ellipse/rect/polyline/polygon/path M/L/H/V/C/S/Q/T/A/Z, group
  transforms, width/height/viewBox; Y is flipped upright),
add_sketch_curves{doc,name,elements,constraints?,plane?} (low-level baked
  sketch step; elements carry ids and use the wire sketch-element shape),
section{doc,entity,plane?,name?} (cut a solid/imported mesh with a plane and
  return a new SKETCH of closed loops ready to extrude; plane is
  {datum:{plane:"xy"|"xz"|"yz",offset?}} or {custom:{origin,normal,x_axis?}}
  whose vectors may be expressions, default XY. Modeling step, replays),
project{doc,entity,plane?,min_angle_deg?,name?} (project boundary/sharp/
  silhouette edges onto a plane as a sketch outline; plane normal is the view
  direction. Modeling step),
primitives{doc,entity} (session query: planar_faces, fitted cylinders with
  axis/center/radius/height/inner, and hole candidates with depth + through/
  blind guess — use it to re-author an imported part instead of only
  booleaning onto it),
repair_mesh{doc,entity,fill_holes?,fix_winding?,remove_non_manifold?,
  smooth_angle_deg?} (IN PLACE: weld, orient each shell outward, drop
  non-manifold fins and fill closed boundary loops; returns holes_filled,
  flipped/removed counts and final watertightness; modeling step, replays),
transform{doc,entity,translation?,rotation_deg?,scale?,compose?,pivot?}
  (default SETS the pose: each provided component replaces that field and
  omitted fields stay, so repeated calls do not accumulate. Pass compose:true
  for a delta: translation adds in world space, rotation composes in world
  axes, scale multiplies. `pivot` is a world point (expressions allowed) to
  orbit around when rotating instead of the entity origin. Rotation is
  extrinsic XYZ. Result reports before/after pose and world_bbox),
boolean{doc,op:"union"|"difference"|"intersection",entities:[ids],name?,color?}
  (world-space set op; creates a NEW entity. Sources are kept for replay but
  automatically hidden once consumed, along with construction sketches that
  only feed them: get_scene reports hidden:true (include_hidden:false omits
  them; include_meshes:false returns mesh_stats instead of raw arrays), while
  render, validate, measure, orientation and default exports skip them (render
  include_hidden or explicit entities includes them). Boolean entities replay parametrically;
  the result is swept for self-intersections and degenerate triangles
  immediately, warnings name the input whose world bbox contains the first
  crossing and that input's last in-place feature, e.g. a chamfer/fillet
  distance; a degenerate-triangle warning means a coplanar flush face,
  suggesting overshooting and trimming flush with a cutter),
fillet{doc,entity,radius,radius_end?,extent?,edges?,min_angle_deg?,segments?,
  dry_run?} (segments sets 1..=128 straight facets per fillet arc; omit for
  the default 16 per 90 degrees, use 4-8 for lighter rim meshes;
  (rounds the selected sharp edges of a solid IN PLACE — the entity keeps its
  id, name, color and transform; radius may be an expression, so a knob
  re-fillets the rebuilt geometry; returns edges matched, world-space volume
  and the new local mesh. dry_run:true previews without modifying the entity
  or recording a step: returns reference.matched logical groups, edges (sharp
  segments), tris_before/tris_after/tri_delta, volume deltas, clean/watertight/
  self_intersections (+ points) and would_apply; a broad filter a live command
  would refuse is still previewed and explained in warnings),
chamfer{doc,entity,distance,distance2?,edges?,min_angle_deg?,dry_run?} (flat
  bevel, same in-place semantics and dry_run preview; distance2 makes the two
  face setbacks asymmetric),
fillet options: segments? (1..=128 straight facets across each arc; omit for
  the default 16 per 90 degrees, use 4-8 for lighter rim meshes),
  edges: a filter object, all set conditions ANDed; omit it for every sharp edge:
    {direction:[x,y,z],angle_tol_deg?} — edges parallel to a direction,
    {near:[x,y,z],near_radius} — edges whose midpoint is near a point,
    {normals:[[..]]} — ONE outward face normal = every edge of that face
      ([[0,0,1]] is the whole top rim); TWO = the edge between those faces,
      either order ([[0,0,1],[1,0,0]]),
    {convex:true|false} — only outside corners / only inside corners,
    {fingerprint:"..."} — logical edge identity from edges{doc,entity}; the
      ready-made edge selector uses this so a curve rim binds exactly that edge,
  min_angle_deg (default 30) is how sharp a face pair must be to count as an edge;
  it keeps tessellation seams of curved surfaces out. Omitting `edges` rounds
  every sharp edge in one pass, inside corners included, and treats a
  tessellated rim (a cylinder's edge circle) as one continuous band. When treating rims and
  vertical edges with separate commands, apply rim treatments first: the later
  vertical fillet trims the rim band cleanly, while re-cutting an already
  rounded rim is slow and noisy.
set_color{doc,entity,color}, delete{doc,entity} (dependent entities cascade
  transitively and are reported in `cascaded`; boolean results keep their
  baked mesh and are not cascaded when a consumed source is deleted),
undo{doc}, redo{doc},
set_material{doc,entity,material,density_g_cm3?,cost_per_kg?} (assign a print
  material; presets pla/petg/abs/asa/tpu/nylon/resin, or a custom name with
  density and price; a program step, so it replays and feeds BOM mass/cost),
list_materials{} (built-in density (g/cm^3) and price (USD/kg) presets),
add_sketch{doc,name,plane?} (empty 2D sketch; plane may be omitted for the XY
  datum plane at the origin. Other forms:
    {datum:{plane:"xy"|"xz"|"yz",offset?}} — a standard datum plane
      (xy: X=+X,Y=+Y,normal=+Z; xz: X=+X,Y=+Z,normal=-Y;
       yz: X=+Y,Y=+Z,normal=+X; offset shifts along the normal),
    {custom:{origin:[x,y,z],normal:[x,y,z],x_axis?:[x,y,z]}} — any plane
      (components may be parameter expressions),
    {face:{entity:id,normal?:[x,y,z],near?:[x,y,z],angle_tol_deg?}} — a planar
      face of an existing solid (normal/near may be expressions); normal is the
      OUTWARD face normal, near picks
      between parallel faces and becomes the sketch origin (projected onto the
      face; face center when omitted), omit normal to take the largest face. Positive
      extrude adds material in front of the face, negative cuts into the body
      (then boolean{difference} to remove it). The resolved frame is reported
      as sketch.plane in get_scene.),
add_sketch_line{doc,sketch,p1:[x,y],p2:[x,y],construction?},
add_sketch_circle{doc,sketch,center:[x,y],radius,construction?},
add_sketch_arc{doc,sketch,center:[x,y],radius,start_deg,end_deg,construction?}
  (counter-clockwise from start to end; angles in degrees from local +X),
add_sketch_spline{doc,sketch,points:[[x,y],...],closed?,construction?}
  (interpolating Catmull-Rom through every point; open 2+ points, closed 3+),
add_sketch_ellipse{doc,sketch,center,rx,ry,rotation_deg?,start_deg?,end_deg?,
  construction?} (full ellipse when the angles are omitted; a conic arc needs
  both angles),
add_sketch_point{doc,sketch,point,construction?} (constraint handle, no area),
add_sketch_text{doc,sketch,text,origin?,height?,stroke?,rotation_deg?,
  construction?} (the built-in stroke font thickened into closed loops, ready
  to extrude; lowercase maps to uppercase),
sketch_fillet{doc,sketch,at,radius} (round the corner of two lines at the
  shared endpoint; the lines are trimmed and a tangent arc is inserted),
sketch_chamfer{doc,sketch,at,distance} (bevel that corner),
sketch_pattern{doc,sketch,elements,kind:"linear"|"circular",direction?,spacing?,
  center?,angle_deg?,count?} (2D copies; count includes the originals),
sketch_boolean{doc,op:"union"|"difference"|"intersection",sketches,name?}
  (boolean of the closed regions of coplanar sketches; returns a new sketch),
constrain{doc,sketch,kind,refs,value?} (re-solves; kind is coincident,
  horizontal, vertical, parallel, perpendicular, distance, radius, diameter,
  equal, concentric, symmetric, angle, point_on_line or tangent; refs are
  {"element":id,"point":0|1|...} for points or {"element":id} for whole
  elements. Points: line 0=start,1=end; circle 0=center; arc 0=center,
  1=start,2=end; spline i=point i. coincident/distance take 2 points (distance
  also takes point+line), horizontal/vertical 1 line, parallel/perpendicular/
  angle 2 lines, radius/diameter 1 circle/arc + value, equal 2 lines or 2
  curves, concentric 2 curves, symmetric [point,point,whole line], point_on_line
  [point,whole line], tangent [line,curve] or [curve,curve]. The result reports
  solved/residual/dof plus diagnostics naming unsatisfied or redundant
  constraints by id; over_constrained flags rank-deficient equations),
remove_constraint{doc,sketch,constraint},
move_sketch_point{doc,sketch,element,point,to:[x,y]} (point refs as above;
  steers the solver, then re-solves),
delete_sketch_element{doc,sketch,element} (constraints on it cascade away),
trim_sketch{doc,sketch,element,at:[x,y]} (remove the piece containing `at`,
  bounded by the nearest intersections; a circle needs two cuts and becomes an
  arc; returns created/removed/modified ids),
extend_sketch{doc,sketch,element,point:0|1} (extend a line endpoint to the
  nearest boundary in its path; errors if nothing is in the way),
offset_sketch{doc,sketch,distance,elements?,construction?} (new elements;
  positive distance is left of each element's direction, except one closed loop
  of lines is mitered with positive = outward; lines/circles/arcs exact,
  splines offset their control points),
extrude{doc,sketch,distance,name?,color?} (closed profile → watertight solid along
  the sketch normal; negative distance extrudes the other way; nested loops become
  holes; the solid follows later sketch edits; returns volume + tris),
revolve{doc,sketch,angle_deg?,axis?:"x"|"y",segments?,name?,color?} (profile →
  solid of revolution around an in-plane axis, default 360°; profile must stay on
  one side of the axis),
linear_pattern{doc,entities:[ids],direction:[x,y,z],spacing,count,
  exclude_original?,name?,color?} (count INCLUDES the original, so count:4
  creates 3 copies; exclude_original:true creates count visible copies and
  hides the source; both count and spacing may be expressions, so a parameter
  drives the number of copies. New solids are returned in `entities`; a
  structural count change renumbers downstream entities and set_parameter
  reports the map),
circular_pattern{doc,entities,count,center?=[0,0,0],axis?=[0,0,1],angle_deg?=360,
  phase_deg?,exclude_original?,name?,color?} (copies rotate with the pattern
  and share the angle evenly; phase_deg rotates the whole pattern about the
  axis; exclude_original:true creates count visible copies and hides the
  source; count and phase_deg may be expressions),
mirror{doc,entities,plane,name?,color?} (plane is {datum:{plane:"xy"|"xz"|"yz",
  offset?}} or {custom:{origin,normal}} with expressions allowed; one
  reflected copy per source),
split{doc,entity,plane,name?,color?} (cut a solid with a plane; the source
  keeps its id as the positive half and a new entity gets the negative half),
offset_solid{doc,entity,distance} (surface offset in place: positive grows,
  negative shrinks),
thicken{doc,sketch,thickness,name?,color?} (closed profile → thin solid),
draft{doc,entity,angle_deg,plane?} (taper walls about a neutral plane; the
  plane normal is the pull direction),
rib{doc,sketch,thickness,distance,entity?,name?,color?} (thicken a sketch's
  lines/curves into a rib and optionally union it into a solid),
emboss{doc,entity,sketch,height,engrave?} (union or subtract a profile),
shell{doc,entity,thickness,open?,angle_tol_deg?} (hollow IN PLACE; `open` is a
  list of outward face normals to remove, e.g. [[0,0,1]] for a cup; omit for a
  sealed hollow), hole{doc,entity,center,normal?=[0,0,1],diameter,depth?,
  through?,counterbore_diameter?,countersink_diameter?,counterbore_depth?,
  countersink_angle_deg?,segments?,face?} (IN PLACE; center is on the entry
  surface, the hole runs along -normal; through:true drills through the whole
  body; omit depth for through; give counterbore diameter+depth for a
  cylindrical seat or countersink_diameter + countersink_angle_deg for a cone;
  the entry-face reference prefers the planar patch containing center,
  face:{entity,normal,near} selects one explicitly, and an ambiguous entry face
  adds a warnings entry immediately matching validate), sweep{doc,
  sketch,path,segments?,frame?,frame_up?,name?,color?} (path is
  {polyline:{points:[[x,y,z],...],closed?}} or {helix:{radius,pitch,turns,
  hand?:"right"|"left",origin?,axis?,phase_deg?,segments_per_turn?}}; frame is
  transport (default parallel transport), radial (helix only: local +X =
  outward radial in the tangent-normal plane, for radially aligned ribbons) or
  up (local +Y follows frame_up projected into that plane; frame_up is a
  required world direction, expressions allowed). phase_deg rotates the helix
  start around the axis, twist_deg and scale_end taper/twist it, and a
  self-intersecting skin is rejected with an actionable error),
loft{doc,sketches:[ids],segments?,name?,color?} (outer loops and holes, with
  matching topology across profiles),
thread{doc,major_diameter,minor_diameter?,pitch,length,hand?:"right"|"left",
  flank_angle_deg?=60,segments_per_turn?,origin?,name?,color?} (a real threaded
  solid along +Z from origin; union for a screw, boolean difference for a
  threaded hole),
import_part{doc,path?|from?:doc_id,name?} (register a part for assembly: `path`
  is a .wcad file on the server, `from` snapshots an open document. Give one.
  The part program is embedded in this document, so save/open never needs the
  source again; nothing is placed yet. Replays the part once to validate it),
add_part{doc,name,part} (register an already-embedded part snapshot — the
  program step import_part records; agents normally use import_part),
refresh_part{doc,name,path?|from?:doc_id} (adopt a changed part: reads the new
  source and records a replace_part step before member-local steps. Every
  instance rebuilds in place, reusing member entity ids by logical source
  identity (name, not numeric id), preserving later transform/fillet/color
  edits, placement, parameter overrides, connectors and appearance, and
  returning source_map/source_renumbered; the assembly stays self-contained),
replace_part{doc,name,part} (low-level recorded refresh step; preserves local
  placement/appearance, rejects conflicting local geometry edits),
add_instance{doc,part,name,translation?,rotation_deg?,scale?=1,parameters?,
  color?,material?} (place a part; every printable solid becomes an entity named
  "<instance>.<member>" and returns its ids. parameters overrides the part's
  saved knob values for this instance only; values may be expressions over
  the ASSEMBLY parameters. color/material finish every member of this instance.
  Instances move as a rigid group),
set_instance_appearance{doc,instance,color?,material?,density_g_cm3?,
  cost_per_kg?,clear?} (finish one instance: display color and/or print material
  for all its members; survives refresh_part. clear:true falls back to the part),
add_connector{doc,instance,name,point:[x,y,z],axis?:[x,y,z]} (named attachment
  point in instance-local coordinates; mates use these),
move_instance{doc,instance,translation?,rotation_deg?,scale?} (move one
  instance and all its members; omitted parts stay),
explode{doc,distance?=25,direction?=[0,0,1],instances?} (exploded view: order
  instances along direction and place their centers `distance` mm apart around
  the group center; a modeling step, so it replays and undoes as one action.
  Render or export_drawing afterwards; suppress the step to reassemble),
mate{doc,kind:"coincident"|"distance"|"parallel"|"angle",a:{instance,connector},
  b:{instance,connector},offset?} (one-shot rigid motion of instance b so its
  connector meets a's: coincident = points together + axes anti-parallel;
  distance = same with a gap along a's axis (mm); parallel = align axes only;
  angle = points together and b's axis offset degrees from a's. Mates solve
  sequentially in program order),
add_mate{doc,kind,a,b,offset?,ratio?,pitch_radius?,profile?} (register a SYSTEM
  mate and solve the whole set: bodies used only as a fixed side are grounded,
  free bodies move together, and the report gives DOF, per-mate position/angle
  errors, conflicts and moves. The four joint kinds above, plus:
    gear — axes parallel and B's rotation = ratio × A's rotation, measured from
      the pose when the mate was added (negative ratio = external mesh);
    rack — A's rotation × pitch_radius moves B along B's connector axis; axes
      perpendicular, B does not rotate;
    cam — A's rotation (degrees) indexes profile=[[angle_deg,lift_mm],...]
      (periodic, linear) to move B along its axis, plus `offset`; axes
      perpendicular, B does not rotate),
solve_mates{doc,max_iterations?,tolerance_mm?,tolerance_deg?} (re-solve the
  registered system after a direct move; a modeling step so it replays),
get_mates{doc} (inspect DOF, grounded/free instances, per-mate errors and
  conflicts without moving anything; session query),
ground_instance{doc,instance,grounded?=true} (pin/release a body for the system
  solver; by default an instance that is only a fixed side is grounded),
bill_of_materials{doc} (rows per instance part, plus one row per loose plain
  solid: item number, quantity, current entities, total world volume, surface
  area, centroid/center of mass, materials, mass_g, cost (USD), inertia; hidden
  boolean operands and construction sketches are skipped; the result also
  carries document totals and the assembly mass-properties roll-up; session
  query),
check_interference{doc,instances?,entities?,tolerance?=0.001} (pairwise
  volumetric overlap: by default across placed instances; or pass `entities`
  to check specific solids. Returns ok, checked and hits with intersection
  volume/bbox; session query),
export_drawing{doc,path,format?:"svg"|"dxf"|"pdf",views?,scale?,hidden_lines?,
  dimensions?,balloons?,bom?,title?,annotations?,revisions?,sheets?,config?}
  (multi-view engineering drawing: default front/top/right/iso in third-angle
  layout, feature + silhouette edges, hidden-line removal, per-feature
  dimensions and hole callouts in true model mm, part balloons, BOM table,
  title block. A view is "front"/"top"/"right"/"left"/"back"/"bottom"/"iso"
  (plain name shorthand) or {view,at:[x,y],dimensions?,scale?} in sheet mm;
  bad views report that accepted shape. Derived views:
  {view:"section",section:{origin,normal|datum,up?,hatch_angle_deg?,
  hatch_spacing_mm?,label?}} hatches the cut face;
  {view:"detail",detail:{view,center,radius,scale?,label?}} crops/enlarges;
  {view:"auxiliary",auxiliary:{direction,up?,label?}} looks along a normal.
  annotations are {text,at:[x,y],leader?,tolerance?:{upper,lower?},
  frame?:{symbol,tolerance,datums?}}; revisions are
  {rev,description,date?,approved?}; sheets builds a multi-sheet set
  (SVG/DXF numbered files, PDF pages). config renders a named variant on a
  scratch copy without changing the active row; session command),
save_document{doc,path,source?} (writes a .wcad JSON file: the program plus
  the current parameter values; geometry is rebuilt by replay, so the file stays
  small and diffable. source={language,text} embeds the authoring script as the
  canonical recipe copy; it is never executed. save -> open -> save is a no-op
  diff; session command, changes no model state. A provided source is
  remembered on the document, so get_program returns it immediately too),
open_document{path,name?} (loads a .wcad file as a NEW document and replays it;
  returns doc, name, counts; the stored name is used unless name overrides),
get_program{doc} (read-only program + display units + effective/base
  parameters + configs + active_config + datums + embedded source — the complete handoff: the source
  is the canonical script; the program is the replayable IR. `suppressed`
  lists step indexes replay skips),
patch_program{doc,ops,dry_run?} (edit the program in place. Each op is
  {op:"insert",at,command}, {op:"remove",at}, {op:"replace",at,command} or
  {op:"reorder",from,to}; indexes are 0-based and ops apply in order. Commands
  address CURRENT entity ids; the replay rewrites references as ids shift.
  dry_run:true returns surviving/renumbered/removed/created ids and a full
  scene `diff` without changing the document. A real patch is one undo step.
  Direct edits do not rewrite an embedded source; export_python reconstructs
  the current program as a runnable script),
suppress{doc,steps,suppress?=true} (turn 0-based program steps off/on without
  deleting them. Saved with the document; ids before the step are unchanged,
  later ids may shift and the result reports `renumbered`/`removed`. A feature
  later steps still use is rejected — suppress those steps too),
batch{commands,atomic?=false} (run raw bus commands as one unit; atomic:true
  rolls every document change back if any command fails. Results come back in
  order; files already written are not retracted),
pick{doc,ray:{origin:[x,y,z],direction:[x,y,z]},tolerance?} (world-space ray
  at the solids; answers {hit:{entity,name,distance,point,normal,face,edge?}}
  or hit:null on a miss. The selectors are ready to pass straight back:
  face -> add_sketch{plane:{face:<face>}} (its body is exactly
  {entity,normal,near}; the Python client's plane= takes it directly);
  edge -> fillet/chamfer{edges:<edge>} (exactly {direction,near,near_radius},
  present only when the hit is within tolerance mm of a sharp edge). This is
  how a human click in the viewer reaches the agent; sketches are skipped),
faces{doc,entity} (list the planar faces of one solid: id, descriptor,
  normal/area/center, adjacent edge ids, a stable fingerprint, an exact
  geometry hash and a selector ready for add_sketch{plane:...}; session query),
edges{doc,entity,min_angle_deg?} (list logical sharp edges: collinear/tangent
  runs are one edge, so a tessellated rim is one curve with `segments`, not 32
  candidates. Each carries endpoints/direction or midpoint, adjacent face ids,
  fingerprint/geometry and a fingerprint selector ready for
  fillet/chamfer{edges:...} that binds exactly that logical edge; session query),
validate{doc,entities?,min_wall_mm?,overhang_angle_deg?,layer_height_mm?,
  min_feature_mm?,bridge_angle_deg?} (trust + printability check, changes no
  state). For every solid: watertight/open/non-manifold edges, degenerate
  triangles, self-intersections, signed world volume, world bbox and an
  approximate thinnest wall (inward rays; sub-0.05 mm contact is treated as
  numerical noise). Its `print` report adds overhang area/regions at
  overhang_angle_deg (default 45), bridge spans (bridge_angle_deg, default 10),
  first-layer contact (layer_height_mm, default 0.2), minimum feature, connected
  shells/islands, closed cavities with a suggested drainage-hole size, and cups.
  For every sketch: solver status, over-constrained/diagnostics and whether the
  profile is closed.
  Returns ok (mesh trust), printable (print checks), per-entity reports, totals,
  skipped_hidden, warnings and references. A Boolean solid's self-intersection
  warning names the suspect operand by world-bbox containment and its last
  in-place feature; a degenerate-triangle warning suggests overshooting and
  trimming flush for coplanar faces, without changing ok. Thin-wall,
  minimum-feature and overhang warnings name the
  nearest leaf source surface (entity, defining step and sketch), and overhang
  warnings list each region's location.
  Print warnings appear only when a print parameter is supplied. Each stored
  selector (fillet, chamfer, face sketch plane, hole,
  mirror, mate) is re-checked: ok, moved (same feature, new coordinates),
  ambiguous, missing, drift (now binds a different feature) or unbound.
  Without entities, hidden consumed boolean sources and construction sketches
  are skipped (counted in skipped_hidden); entities restricts and explicitly
  includes hidden entities; min_wall_mm sets the thin-wall pass/fail threshold
  (omit to report the estimate without failing),
suggest_orientation{doc,entities?,overhang_angle_deg?,layer_height_mm?,
  bed_width_mm?,bed_height_mm?,limit?,priority?} (score stable orientations:
  machine axes + planar faces, labelled as down directions in the body's
  current pose. priority is balanced (default), printability (overhang/bridge
  weighted heavily), stability or speed. Each candidate carries absolute
  rotation_deg and translation that REPLACE the current transform (use
  transform without compose; apply_hint states this), the resulting
  z_min/z_max, resulting_bbox, footprint width/depth/area, centered_on_bed/
  fits_bed, contact/overhang/bridge area, bridge span, lower-is-better
  printability_score, stability_score, speed_score and weighted score;
  session query),
arrange{doc,entities?,bed_width_mm?,bed_height_mm?,spacing_mm?,center?} (lay
  solids on the bed with their lowest point at z=0, shelf-packed with spacing and
  centered; records ordinary transform steps, so it undoes as one action),
fit{doc,class:"free"|"sliding"|"snug"|"press",nominal_mm?,hole_mm?,material?,
  printer_tolerance_mm?,hole_shrink_mm?,elephant_foot_mm?} (convert a nominal
  shaft or hole into a modeled hole/shaft with clearance, material hole-shrink
  and an elephant-foot recommendation; session query),
measure{doc,a,b?,plane?} (session query: distance, closest approach, angle and
  cross-section area. a/b are {"kind":"point","point":[x,y,z]},
  {"kind":"solid","entity":id}, or {"kind":"face","entity":id,normal?,near?,
  angle_tol_deg?}. Distance is exact for points and the minimum
  surface-to-surface approach for faces/solids, with closest points; face
  normals give angle_deg (acute plane angle) and normal_angle_deg; two points
  give angles_to_axes. Pass plane (same datum/custom form as section) to
  section `a`: area (holes excluded), perimeter, loops, centroid and bbox),
mass_properties{doc,entities?,material?,density_g_cm3?} (session query: per
  solid volume, surface_area, centroid, bbox and inertia about the centroid,
  plus the assembly roll-up (volume centroid, center_of_mass, mass and inertia
  about the center of mass). Without entities hidden consumed boolean sources
  are skipped. Density comes from set_material, the material preset, or
  density_g_cm3; without one, mass/inertia are omitted rather than invented),
clearance{doc,a,b,class?,material?,printer_tolerance_mm?,hole_shrink_mm?,
  tolerance?=1e-6} (session query: closest approach between two solids, contact
  and interference with overlap volume, and the free/sliding/snug/press table
  with required vs measured radial clearance. Material hole shrink and printer
  tolerance are added like fit; class repeats that verdict in `fit`),
diff_scene{doc,against?:doc_id,path?:".wcad"} (compare two revisions by
  entity signature; pass exactly one baseline: another open document or a
  saved file, which is replayed read-only and not added to the document list.
  Returns changed + added/removed/modified with the changed fields and
  volume/triangle deltas, unchanged count, parameter changes, program change,
  references whose binding changed, and stable scene signatures. Use it to
  prove a rebuild did what you meant),
export_stl{doc,path,entities?,config?} (binary STL, world space; a slicer-ready
  file. Without entities hidden consumed boolean sources and construction
  sketches are skipped; name entities explicitly to include them. Paths are as
  sent locally and relative to workspace_root in a hosted workspace — a
  relative path such as "exports/part.stl" lands inside the project; not part
  of the program, changes no state; sketches display-only and skipped),
export_3mf{doc,path,entities?,config?} (3MF package, world space; named
  objects with display colors and print-material names, millimeter unit;
  assembly instances become component objects + transformed build items with
  shared member meshes; without entities hidden consumed boolean sources are
  skipped; same path rules as export_stl; prefer it over STL when the build
  has several parts, colors or assemblies; session command),
export_dxf{doc,path,entities?,curves?: "elements"|"profiles"|"both"} (2D ASCII
  DXF R12; sketch-local (u,v) millimeters, NOT world XYZ. entities defaults to
  every visible sketch (hidden construction sketches are skipped); naming an
  extrude/revolve/sweep/loft solid exports its source
  sketch's closed profile loops, so a part's footprint needs no sketch id.
  curves defaults to "elements"; "profiles" writes only the closed loops a
  cutter needs, "both" separates them onto a profile layer; session command),
export_svg{doc,path,entities?,curves?} (same selection and coordinates as
  export_dxf, but an SVG with an mm viewBox: Y flipped upright, construction
  geometry dashed, profile loops on their own group; session command),
export_step{doc,path,entities?,config?} (STEP ISO 10303-21 AP214, world space: an
  explicit FACETED B-rep, one planar FACE_SURFACE per triangle with welded
  shared points. Closed edge-manifold pieces become FACETED_BREP solids; open
  or non-manifold pieces become SHELL_BASED_SURFACE_MODEL surfaces. Assembly
  instances write a shared PRODUCT per part plus NEXT_ASSEMBLY_USAGE_OCCURRENCE
  placements, and colors use COLOUR_RGB / STYLED_ITEM styling. Returns
  entities/solids/surfaces/faces/products/instances/colors/bytes. Analytic
  cylinders/cones are NOT reconstructed, and STEP import is not supported —
  use STL/OBJ/3MF for incoming meshes; without entities hidden consumed
  boolean sources are skipped; config renders a named variant; session
  command),
export_gltf{doc,path,entities?,config?} (glTF 2.0 JSON, Y-up right-handed
  assets converted from canonical Z-up, embedded base64 buffer; nodes keep
  names, assembly instance hierarchy, colors and print materials; a .glb path
  writes binary GLB instead; session command),
export_glb{doc,path,entities?,config?} (binary glTF 2.0 .glb container; same
  Y-up scene graph and materials as export_gltf; session command),
export_obj{doc,path,entities?,config?} (Wavefront OBJ, Y-up right-handed,
  one named `o` per solid with v//vn faces and a companion .mtl library;
  STL/3MF/STEP stay canonical Z-up; session command),
export_ply{doc,path,entities?,config?} (ASCII Stanford PLY, Y-up
  right-handed, with normals, per-vertex RGBA color and triangle faces;
  session command),
render_offscreen{doc,width?,height?,eye?,target?,up?,fov_deg?,ortho?,background?,path?,include_hidden?,entities?,poses?}
  (headless PNG; prefer the wright_render tool, which returns the image inline.
  Hidden consumed boolean sources and construction sketches are skipped unless
  include_hidden:true. entities:[ids] draws only those ids (naming a hidden
  entity includes it); poses:{id:{translation?,rotation_deg?,scale?}} applies
  render-time pose overrides, replacing the given placement components for
  this render only. Both are preview-only: not program steps, not saved in
  .wcad, and ignored by exports/queries. `path` is optional; omit it for an
  inline-only render, or pass a path relative to workspace_root (hosted) / as
  sent (local). wright_execute mirrors relative saved paths into the local
  shell workspace (`local_saved_to`). ortho:true gives a parallel projection
  for front/top/side views).
compare_render{doc,reference?,view?,views?,size?,regions?,tolerance?,min_iou?,volumetric?}
  (score a render against a PNG or STL/OBJ/3MF: silhouette IoU, aspect delta,
  pixel bbox, per-region mismatch, optional volume; views=[{view,reference?}]
  checks several views. Read-only),
set_calibration{doc,reference?,a?,b?,length_mm?,pixels?,mm_per_px?,clear?}
  (bind a reference scale; a+b is two pixel points, pixels is a measured span,
  mm_per_px is direct. Session state, not saved).
Numeric arguments accept expression strings over parameters. Commands run in order;
execution stops at the first error (reported with a recovery hint)."""

SCENE_DESCRIPTION = """Inspect an wright document: parameters and entities with
placement, a world-space bounding box per entity (meshes are entity-local;
world_bbox already includes translation/rotation/scale), vertex/triangle
counts, and for sketches a compact solver + resolved plane summary (origin,
outward normal, in-plane X) — no raw meshes: the engine returns mesh_stats via
get_scene{include_meshes:false} rather than transferring and discarding mesh
arrays. Raw get_scene inside wright_execute also accepts include_meshes:false,
include_hidden:false (omit derived-hidden boolean operands and construction
sketches), and since:<revision> for incremental scene deltas (changed entities
plus a removed-id list instead of the whole scene). For booleans/imports the local
mesh is recentered on its own bbox center (so local_bbox is centered near the
origin) and that world center is stored in translation; world_bbox is the
final axis-aligned box after the full transform. Part members also carry their
owning `instance` id and `part` name (their name is `<instance>.<member>`).
Entities consumed as boolean operands (and construction sketches that only
feed them) carry `hidden: true`; they stay in the scene for replay but are
skipped by default in render, validate, measure, orientation and exports."""

SCENE_BBOX_NOTE = (
    "world_bbox = axis-aligned box after translation/rotation_deg/scale; "
    "local_bbox = mesh-local box before placement. Boolean/import results "
    "recenter the local mesh on its own bbox center (stored in translation), "
    "so local_bbox is centered near [0,0,0]. Scene geometry is always in "
    "canonical millimeters; the top-level 'units' field is the document's "
    "display unit for reports, drawings and labels."
)

RENDER_DESCRIPTION = """Render the document to a PNG image, returned inline as an
image content block — so you can SEE the scene and compare it against what the
user asked for, then iterate. Args: doc, width? (default 800), height? (600),
eye?/target?/up? as [x,y,z] camera vectors (omit eye for an auto-framed 3/4
view of the whole scene), fov_deg? (default 40), path? to also save the PNG
on the engine (relative to workspace_root when the engine reports one; a
relative path is mirrored into the local shell workspace and reported as
`local_saved_to`), local_path? to write an explicit host-side copy (relative to
the shell cwd or WRIGHT_PREVIEW_DIR, or absolute; not sent to the engine),
include_hidden? to draw consumed boolean sources and construction sketches
too (omitted by default), entities? to draw only those entity ids (naming a
hidden entity includes it), poses? mapping entity id to render-time
{"translation"?, "rotation_deg"?, "scale"?} overrides (each provided component
replaces that placement component for this render only; omitted components
keep the current value), or omit path/local_path for an inline-only render.
entities and poses are preview-only — not program steps, not saved in .wcad,
and ignored by exports and model queries. Headless software render,
deterministic for a given scene + camera + overrides; changes no state."""

HELP_DESCRIPTION = """Start here. Wright's quickstart and topic guides, with no
document or engine call needed. Omit `topic` for the index. Topics: start,
commands (every bus method by intent), modeling, sketch, program, print,
assembly, measure, import, render, python, mcp, errors. An unknown topic
returns the index plus the closest match, so a near-miss still answers."""

TOOLS = [
    {
        "name": "wright_help",
        "description": HELP_DESCRIPTION,
        "inputSchema": {
            "type": "object",
            "properties": {
                "topic": {
                    "type": "string",
                    "description": "Topic name; omit for the index",
                },
            },
        },
    },
    {
        "name": "wright_execute",
        "description": EXECUTE_DESCRIPTION,
        "inputSchema": {
            "type": "object",
            "properties": {
                "commands": {
                    "type": "array",
                    "items": {"type": "object"},
                    "description": "Command objects, executed in order",
                },
            },
            "required": ["commands"],
        },
    },
    {
        "name": "wright_scene",
        "description": SCENE_DESCRIPTION,
        "inputSchema": {
            "type": "object",
            "properties": {
                "doc": {"type": "integer", "description": "Document id from create_document"},
            },
            "required": ["doc"],
        },
    },
    {
        "name": "wright_render",
        "description": RENDER_DESCRIPTION,
        "inputSchema": {
            "type": "object",
            "properties": {
                "doc": {"type": "integer", "description": "Document id from create_document"},
                "width": {"type": "integer", "description": "Image width, default 800"},
                "height": {"type": "integer", "description": "Image height, default 600"},
                "eye": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3,
                        "description": "Camera position; omit for auto-framed 3/4 view"},
                "target": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3},
                "up": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3},
                "fov_deg": {"type": "number", "description": "Vertical field of view, default 40"},
                "path": {"type": "string",
                         "description": "Also save the PNG at this path on the engine: relative to workspace_root in a hosted workspace, as sent locally. A relative path is also mirrored into the local shell workspace and reported as local_saved_to. Omit for an inline-only render (preferred for temporary previews)."},
                "local_path": {"type": "string",
                               "description": "Also write a host-side copy to this path (relative to the shell cwd or WRIGHT_PREVIEW_DIR, or absolute). Not sent to the engine; use this for local image scripts when the engine workspace is remote."},
                "include_hidden": {"type": "boolean",
                                   "description": "Draw consumed boolean operands and construction sketches too; hidden entities are skipped by default."},
                "entities": {
                    "type": "array",
                    "items": {"type": "integer"},
                    "description": "Draw only these entity ids; naming a hidden entity includes it. Omit for every visible entity.",
                },
                "poses": {
                    "type": "object",
                    "description": "Render-only pose overrides keyed by entity id; each provided component replaces that placement component for this render only, omitted components keep the entity's current value. Not recorded in the program or saved in .wcad.",
                    "additionalProperties": {
                        "type": "object",
                        "properties": {
                            "translation": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3},
                            "rotation_deg": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3},
                            "scale": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3},
                        },
                    },
                },
            },
            "required": ["doc"],
        },
    },
]


# --- result summarization (token economy) ------------------------------------


def mesh_stats(mesh: dict) -> dict:
    """Stats for a mesh payload. `local_bbox` is in entity-local space — use
    the entity's `world_bbox` for placement and size."""
    positions = mesh.get("positions") or []
    if positions:
        mins = [min(p[a] for p in positions) for a in range(3)]
        maxs = [max(p[a] for p in positions) for a in range(3)]
        local_bbox = [[round(v, 3) for v in mins], [round(v, 3) for v in maxs]]
    else:
        local_bbox = None
    return {
        "verts": len(positions),
        "tris": len(mesh.get("indices") or []) // 3,
        "local_bbox": local_bbox,
    }


def _entry_mesh_stats(entry: dict) -> dict:
    """Scene entry mesh summary, preferring engine-provided ``mesh_stats`` and
    falling back to raw ``mesh`` for older attached engines."""
    stats = entry.get("mesh_stats")
    if isinstance(stats, dict):
        return {
            "verts": stats.get("verts", 0),
            "tris": stats.get("tris", 0),
            "local_bbox": stats.get("local_bbox"),
        }
    return mesh_stats(entry.get("mesh") or {})


def summarize(obj: Any) -> Any:
    """Replace every `mesh` payload with its stats, recursively. Inline PNG
    payloads are replaced with a pointer to `wright_render` (images belong
    in the vision loop, not in a text dump)."""
    if isinstance(obj, dict):
        out = {}
        for k, v in obj.items():
            if k == "mesh" and isinstance(v, dict):
                out[k] = mesh_stats(v)
            elif k == "png_base64" and isinstance(v, str):
                out[k] = f"<{len(v)} base64 chars — call wright_render to get this as an image>"
            else:
                out[k] = summarize(v)
        return out
    if isinstance(obj, list):
        return [summarize(v) for v in obj]
    return obj


# --- local preview mirroring --------------------------------------------------

PREVIEW_DIR_ENV = "WRIGHT_PREVIEW_DIR"


def _local_preview_root() -> Path:
    override = os.environ.get(PREVIEW_DIR_ENV)
    if override:
        return Path(override).expanduser()
    return Path.cwd()


def _write_local_preview(
    path: str, png_base64: str, *, allow_absolute: bool = False
) -> tuple[str | None, str | None]:
    """Write an inline render to the MCP host filesystem.

    Relative paths stay inside the shell workspace root (cwd, or
    ``$WRIGHT_PREVIEW_DIR``) and reject ``..`` / escaping symlinks. Absolute
    paths are only accepted for an explicit ``local_path``; engine ``path``
    mirroring is always relative to the engine workspace.
    """
    try:
        target = Path(path).expanduser()
        if target.is_absolute():
            if not allow_absolute:
                raise ValueError(
                    f"local preview path '{path}' is absolute (hint: use a path relative to "
                    f"the shell workspace, or pass wright_render.local_path for an explicit "
                    f"host-side path)"
                )
        else:
            root = _local_preview_root()
            target = root / target
            try:
                target.resolve().relative_to(root.resolve())
            except ValueError:
                raise ValueError(
                    f"local preview path '{path}' leaves '{root.resolve()}' (hint: use a "
                    f"relative path inside the shell workspace, or set {PREVIEW_DIR_ENV})"
                )
        data = base64.b64decode(png_base64, validate=True)
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(data)
        return str(target.resolve()), None
    except Exception as e:  # noqa: BLE001 — a failed mirror must not hide the image
        return None, f"{type(e).__name__}: {e}"


def _attach_local_preview(
    payload: dict,
    *,
    source_path: str | None = None,
    explicit_local_path: str | None = None,
    workspace_root: str | None = None,
) -> dict:
    """Attach local shell-visible preview metadata to a rendered result."""
    png = payload.get("png_base64")
    if not isinstance(png, str):
        return payload

    if explicit_local_path is not None:
        saved, err = _write_local_preview(explicit_local_path, png, allow_absolute=True)
    else:
        rel: str | None = None
        if isinstance(source_path, str) and not os.path.isabs(source_path):
            rel = source_path
        elif isinstance(payload.get("path"), str) and workspace_root:
            try:
                rel = str(
                    Path(payload["path"]).resolve().relative_to(Path(workspace_root).resolve())
                )
            except Exception:  # noqa: BLE001
                rel = None
        if rel is None:
            engine_saved = payload.get("path")
            if isinstance(engine_saved, str) and os.path.isfile(engine_saved):
                payload["local_saved_to"] = engine_saved
            return payload

        engine_saved = payload.get("path")
        if isinstance(engine_saved, str):
            try:
                if Path(engine_saved).resolve() == (_local_preview_root() / rel).resolve():
                    payload["local_saved_to"] = engine_saved
                    return payload
            except Exception:  # noqa: BLE001
                pass
        saved, err = _write_local_preview(rel, png, allow_absolute=False)
    if saved is not None:
        payload["local_saved_to"] = saved
    if err is not None:
        payload["local_save_error"] = err
    return payload


def _mirror_rendered_results(value: Any, workspace_root: str | None) -> Any:
    """Walk a command result and mirror every saved render locally."""
    if isinstance(value, dict):
        if isinstance(value.get("png_base64"), str):
            _attach_local_preview(value, workspace_root=workspace_root)
        for key, item in value.items():
            if key != "png_base64":
                _mirror_rendered_results(item, workspace_root)
    elif isinstance(value, list):
        for item in value:
            _mirror_rendered_results(item, workspace_root)
    return value


# --- the server ---------------------------------------------------------------


class McpServer:
    def __init__(self) -> None:
        self._cad: Wright | None = None
        # Last transport generation reported to the agent. The Python client
        # bumps its generation when it reconnects; a change means the server
        # may have restarted (and lost its in-memory documents).
        self._generation = 0
        # Cached `initialize` result for reporting the hosted project root.
        self._workspace_checked = False
        self._workspace_generation = 0
        self._workspace_root: str | None = None

    @property
    def cad(self) -> Wright:
        # Attach lazily so `tools/list` works even without a binary.
        #
        # `Wright.open()` makes live preview the default: it joins a running
        # shared backend (WRIGHT_CONNECT, this project's session descriptor,
        # or 127.0.0.1:7860) and only spawns a private engine when none is
        # reachable. `WRIGHT_PRIVATE=1` forces isolation; an explicit
        # WRIGHT_CONNECT still fails loudly instead of falling back.
        if self._cad is None:
            self._cad = Wright.open()
            if self._cad.shared:
                print("wright-mcp: attached to the shared engine (live preview)", file=sys.stderr)
            else:
                print(
                    "wright-mcp: no shared engine found; spawned a private one "
                    "(run `wright up` for live preview, or set WRIGHT_PRIVATE=1 to make this explicit)",
                    file=sys.stderr,
                )
        return self._cad

    def _reconnect_note(self) -> dict | None:
        """Report a transport rebuild once per generation.

        Documents live in the engine process, so a restarted server is empty.
        Telling the agent explicitly beats a bare ``unknown document`` error:
        the notice carries the documents that actually survived and tells the
        agent to replay its script when they are gone.
        """
        cad = self._cad
        if cad is None or cad.generation == self._generation:
            return None

        docs: list[dict] | None
        try:
            docs = cad.call("list_documents", {})["docs"]
        except Exception:  # noqa: BLE001 — the notice must never fail a tool call
            docs = None
        # list_documents may itself have reconnected; report the latest state.
        self._generation = cad.generation

        if docs is None:
            message = (
                "The client reconnected to the wright server, but it is not "
                "answering again yet. Retry; if the server restarted, its "
                "document space is empty."
            )
            return {"generation": self._generation, "open_documents": None, "message": message}

        ids = [d["doc"] for d in docs if isinstance(d, dict) and "doc" in d]
        if ids:
            message = (
                "The client reconnected to the wright server. Open documents: "
                f"{ids}. A restarted server starts empty — if your document id "
                "is missing, re-create it and replay your script; previous "
                "entity ids are gone."
            )
        else:
            message = (
                "The client reconnected to the wright server, but it has no open "
                "documents: a restarted engine starts empty and cannot restore "
                "in-memory documents. Re-create the document and replay your "
                "script (create_document + commands, or open_document from a "
                "saved .wcad) before continuing; previous entity ids are gone."
            )
        return {"generation": self._generation, "open_documents": ids, "message": message}

    def _note_on_error(self, text: str) -> str:
        """Append a reconnect explanation to a failed tool message."""
        note = self._reconnect_note()
        return f"{text}\n{note['message']}" if note is not None else text

    def _workspace_root_note(self) -> str | None:
        """Effective project root for a confined engine, cached per attach.

        Hosted engines expose it via `initialize`; local unrestricted engines
        omit it. Used to make every tool result self-describing about where
        relative paths actually land.
        """
        cad = self._cad
        if cad is None:
            return None
        generation = getattr(cad, "generation", 0)
        if self._workspace_checked and self._workspace_generation == generation:
            return self._workspace_root
        try:
            info = cad.call("initialize", {})
        except Exception:  # noqa: BLE001 — reporting the root is advisory
            info = {}
        root = info.get("workspace_root") if isinstance(info, dict) else None
        self._workspace_root = root if isinstance(root, str) and root else None
        self._workspace_generation = generation
        self._workspace_checked = True
        return self._workspace_root

    # -- MCP methods ---------------------------------------------------------

    def handle(self, msg: dict) -> dict | None:
        method = msg.get("method")
        rid = msg.get("id")
        if rid is None:
            return None  # notifications get no response
        try:
            if method == "initialize":
                requested = (msg.get("params") or {}).get("protocolVersion")
                result = {
                    # Echo the client's revision when offered (spec-safe:
                    # answering with a supported version is what counts).
                    "protocolVersion": requested or DEFAULT_PROTOCOL_VERSION,
                    "capabilities": {"tools": {"listChanged": False}},
                    "serverInfo": SERVER_INFO,
                    "instructions": INSTRUCTIONS,
                }
            elif method == "tools/list":
                result = {"tools": TOOLS}
            elif method == "tools/call":
                params = msg.get("params") or {}
                result = self._dispatch_tool(params.get("name"), params.get("arguments") or {})
            elif method == "ping":
                result = {}
            else:
                return self._error(rid, -32601, f"method not found: {method}")
        except Exception as e:  # noqa: BLE001 — protocol boundary
            return self._error(rid, -32603, f"{type(e).__name__}: {e}")
        return {"jsonrpc": "2.0", "id": rid, "result": result}

    @staticmethod
    def _error(rid: Any, code: int, message: str) -> dict:
        return {"jsonrpc": "2.0", "id": rid, "error": {"code": code, "message": message}}

    # -- tools -----------------------------------------------------------------

    def _dispatch_tool(self, name: Any, args: dict) -> dict:
        if name in ("wright_help", "help", "wright.help"):
            topic = args.get("topic")
            return {
                "content": [
                    {"type": "text", "text": help_text(topic if isinstance(topic, str) else None)}
                ]
            }
        if name == "wright_execute":
            return self._tool_execute(args)
        if name == "wright_scene":
            return self._tool_scene(args)
        if name == "wright_render":
            return self._tool_render(args)
        hint = ""
        if "help" in str(name).lower():
            hint = " Start with wright_help{} for the quickstart."
        return {
            "content": [
                {
                    "type": "text",
                    "text": (
                        f"unknown tool: {name}. Available tools: wright_help "
                        f"(start here), wright_execute, wright_scene, wright_render."
                        f"{hint}"
                    ),
                }
            ],
            "isError": True,
        }

    def _tool_execute(self, args: dict) -> dict:
        commands = args.get("commands")
        if not isinstance(commands, list):
            return {"content": [{"type": "text", "text": "commands must be an array"}], "isError": True}
        if len(commands) > MAX_BATCH:
            return {
                "content": [{"type": "text", "text": f"batch too large: {len(commands)} > {MAX_BATCH}"}],
                "isError": True,
            }

        results: list[dict] = []
        error: str | None = None
        for i, cmd in enumerate(commands):
            if not isinstance(cmd, dict) or "method" not in cmd:
                error = f"step {i}: command must be an object with a 'method' key"
                break
            method = cmd["method"]
            params = cmd.get("params")
            if params is None:
                params = {k: v for k, v in cmd.items() if k != "method"}
            call_params = params
            explicit_local = None
            if method == "render_offscreen" and isinstance(params, dict) and "local_path" in params:
                call_params = {k: v for k, v in params.items() if k != "local_path"}
                explicit_local = params.get("local_path")
            try:
                res = self.cad.call(method, call_params)
                if method == "render_offscreen" and isinstance(res, dict):
                    source_path = call_params.get("path") if isinstance(call_params, dict) else None
                    _attach_local_preview(
                        res,
                        source_path=source_path if isinstance(source_path, str) else None,
                        explicit_local_path=explicit_local if isinstance(explicit_local, str) else None,
                        workspace_root=self._workspace_root_note(),
                    )
                elif method == "batch":
                    _mirror_rendered_results(res, self._workspace_root_note())
                results.append({"step": i, "method": method, "result": summarize(res)})
            except WrightError as e:
                results.append({"step": i, "method": method, "error": str(e)})
                error = str(e)
                break
            except Exception as e:  # noqa: BLE001
                results.append({"step": i, "method": method, "error": f"{type(e).__name__}: {e}"})
                error = "unexpected failure, see last step"
                break

        note = self._reconnect_note()
        payload: dict[str, Any] = {"executed": len(results), "results": results}
        workspace_root = self._workspace_root_note()
        if workspace_root is not None:
            payload["workspace_root"] = workspace_root
        if note is not None:
            payload["reconnected"] = note
        if error is not None:
            payload["stopped_early"] = True
            payload["remaining"] = len(commands) - len(results)
            hint = "fix the error in the last result, then re-send the remaining commands"
            if "unknown method" in error:
                hint = (
                    'that method does not exist; the error names the closest real '
                    'one. Call wright_help{topic:"commands"} for the full index, '
                    "then re-send the remaining commands"
                )
            if note is not None and "unknown document" in error:
                # A restart is the usual reason a previously valid doc id
                # vanished; say so instead of sending the agent in circles.
                hint = note["message"]
            payload["hint"] = hint
        return {"content": [{"type": "text", "text": json.dumps(payload, separators=(",", ":"))}]}

    def _tool_scene(self, args: dict) -> dict:
        try:
            doc = int(args["doc"])
        except (KeyError, TypeError, ValueError):
            return {"content": [{"type": "text", "text": "integer 'doc' is required"}], "isError": True}
        try:
            scene = self.cad.call(
                "get_scene",
                {"doc": doc, "include_meshes": False},
            )
            params = self.cad.call("get_parameters", {"doc": doc})
        except WrightError as e:
            return {"content": [{"type": "text", "text": self._note_on_error(str(e))}], "isError": True}

        entities = []
        for e in scene["entities"]:
            stats = _entry_mesh_stats(e)
            entry = {
                "id": e["id"],
                "name": e["name"],
                "translation": e["translation"],
                "rotation_deg": e["rotation_deg"],
                "scale": e["scale"],
                # World space, after the entity transform — trust this
                # one for placement. `stats.local_bbox` is entity-local.
                # .get so an older attached engine (pre-world_bbox) does
                # not crash inspection.
                "world_bbox": e.get("world_bbox"),
                "color": e["color"],
                **stats,
            }
            if e.get("hidden"):
                entry["hidden"] = True
            # Sketches carry a compact solver + plane summary: enough to
            # verify where the drawing sits without shipping every line.
            sketch = e.get("sketch")
            if sketch:
                entry["sketch"] = {
                    "solved": sketch.get("solved"),
                    "residual": sketch.get("residual"),
                    "dof": sketch.get("dof"),
                    "over_constrained": sketch.get("over_constrained", False),
                    "diagnostics": sketch.get("diagnostics", []),
                    "elements": len(sketch.get("elements", [])),
                    "constraints": len(sketch.get("constraints", [])),
                    "plane": sketch.get("plane"),
                }
            entities.append(entry)
        payload = {
            "doc": doc,
            "units": scene.get("units", "mm"),
            "parameters": params["params"],
            "entities": entities,
            "bbox_note": SCENE_BBOX_NOTE,
        }
        workspace_root = self._workspace_root_note()
        if workspace_root is not None:
            payload["workspace_root"] = workspace_root
        note = self._reconnect_note()
        if note is not None:
            payload["reconnected"] = note
        return {"content": [{"type": "text", "text": json.dumps(payload, separators=(",", ":"))}]}

    def _tool_render(self, args: dict) -> dict:
        params = {k: v for k, v in args.items() if v is not None}
        local_path = params.pop("local_path", None)
        try:
            r = self.cad.call("render_offscreen", params)
        except WrightError as e:
            return {"content": [{"type": "text", "text": self._note_on_error(str(e))}], "isError": True}
        meta = {"doc": r["doc"], "width": r["width"], "height": r["height"], "bytes": len(r["png_base64"])}
        if "path" in r:
            meta["saved_to"] = r["path"]
        if "entities" in r:
            meta["entities"] = r["entities"]
        if "poses" in r:
            meta["poses"] = r["poses"]
        workspace_root = self._workspace_root_note()
        _attach_local_preview(
            r,
            source_path=params.get("path") if isinstance(params.get("path"), str) else None,
            explicit_local_path=local_path if isinstance(local_path, str) else None,
            workspace_root=workspace_root,
        )
        if "local_saved_to" in r:
            meta["local_saved_to"] = r["local_saved_to"]
        if "local_save_error" in r:
            meta["local_save_error"] = r["local_save_error"]
        if workspace_root is not None:
            meta["workspace_root"] = workspace_root
        note = self._reconnect_note()
        if note is not None:
            meta["reconnected"] = note
        return {
            "content": [
                {"type": "image", "data": r["png_base64"], "mimeType": "image/png"},
                {"type": "text", "text": json.dumps(meta, separators=(",", ":"))},
            ]
        }


def main() -> None:
    """MCP stdio loop: one JSON-RPC message per line."""
    server = McpServer()
    for line in sys.stdin:
        line = line.strip()
        if not line:
            continue
        try:
            msg = json.loads(line)
        except json.JSONDecodeError:
            continue  # unparseable lines get no response (id unknowable)
        response = server.handle(msg)
        if response is not None:
            sys.stdout.write(json.dumps(response, separators=(",", ":")) + "\n")
            sys.stdout.flush()


if __name__ == "__main__":
    main()
