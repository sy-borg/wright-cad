"""Agent-facing help: the discovery layer for Wright, shipped with the client.

The full command reference lives in ``README.md`` and in the MCP
``wright_execute`` description. Both are long, and an agent that does not yet
know the vocabulary has no cheap way to look something up. This module is the
answer to "``wright.help``": a short quickstart, a command index grouped by
intent, and topic guides short enough to read in one go.

It is stdlib-only and needs no engine, so it works before the first document
exists. The MCP server exposes it as the ``wright_help`` tool; the Python
client exposes it as ``Wright.help()`` and ``wright.help()``; and the
``unknown method`` error hint points back here.
"""
from __future__ import annotations

import difflib
import re

__all__ = [
    "TOPICS",
    "TOPIC_ORDER",
    "COMMAND_GROUPS",
    "COMMANDS",
    "help_text",
    "help_payload",
    "suggest_error",
    "suggest_command",
]


# --- command index -----------------------------------------------------------
#
# Keep this in step with `Command::meta()` in crates/protocol/src/lib.rs.
# python/tests/test_help.py parses the Rust source and fails when the two
# disagree, so a new bus command cannot silently go missing from discovery.

COMMAND_GROUPS: "dict[str, tuple[str, ...]]" = {
    "discovery": (
        "initialize", "mcp_manifest",
    ),
    "documents and history": (
        "list_documents", "create_document", "close_document",
        "clear_document", "set_units", "get_units", "get_scene",
        "get_parameters", "get_program", "list_materials", "undo", "redo",
    ),
    "parameters, variants and datums": (
        "set_parameter", "remove_parameter", "set_config", "remove_config",
        "apply_config", "get_configs", "diff_configs", "set_datum",
        "remove_datum", "get_datums",
    ),
    "primitives and modelling": (
        "add_box", "add_sphere", "add_cylinder", "boolean", "transform",
        "set_color", "set_material", "delete", "fillet", "chamfer", "split",
        "offset_solid", "draft", "emboss",
    ),
    "shape leverage": (
        "linear_pattern", "circular_pattern", "mirror", "shell", "hole",
        "sweep", "loft", "thread", "thicken", "rib",
    ),
    "sketches and solids": (
        "add_sketch", "add_sketch_line", "add_sketch_circle", "add_sketch_arc",
        "add_sketch_spline", "add_sketch_ellipse", "add_sketch_point",
        "add_sketch_text", "constrain", "remove_constraint",
        "move_sketch_point", "delete_sketch_element", "trim_sketch",
        "extend_sketch", "offset_sketch", "sketch_fillet", "sketch_chamfer",
        "sketch_pattern", "sketch_boolean", "extrude", "revolve",
    ),
    "assemblies and drawings": (
        "import_part", "add_part", "refresh_part", "replace_part",
        "add_instance", "set_instance_appearance", "add_connector",
        "move_instance", "explode", "mate", "add_mate", "solve_mates",
        "get_mates", "ground_instance", "bill_of_materials",
        "check_interference", "export_drawing",
    ),
    "interoperability and import": (
        "import_mesh", "add_mesh", "import_dxf", "import_svg",
        "add_sketch_curves", "section", "project", "primitives", "repair_mesh",
        "fuse_mesh",
    ),
    "queries, measurement and export": (
        "pick", "faces", "edges", "validate", "suggest_orientation", "arrange",
        "fit", "measure", "mass_properties", "clearance", "diff_scene",
        "export_stl", "export_3mf", "export_step", "export_dxf", "export_svg",
        "export_gltf", "export_glb", "export_obj", "export_ply",
        "render_offscreen", "compare_render", "set_calibration",
        "save_document", "open_document",
    ),
    "program editing": ("patch_program", "suppress", "batch"),
}

COMMANDS: "tuple[str, ...]" = tuple(
    name for group in COMMAND_GROUPS.values() for name in group
)

# Common guesses that are not bus methods. Mapping them to the real command
# makes the first mistake cheap, which is the whole point of this module.
ALIASES = {
    "help": "help",
    "docs": "help",
    "documentation": "help",
    "wright.help": "help",
    "wright_help": "help",
    "add_cube": "add_box",
    "add_rect": "add_box",
    "cube": "add_box",
    "box": "add_box",
    "cylinder": "add_cylinder",
    "sphere": "add_sphere",
    "union": "boolean",
    "subtract": "boolean",
    "difference": "boolean",
    "combine": "boolean",
    "merge": "boolean",
    "move": "transform",
    "rotate": "transform",
    "scale": "transform",
    "round": "fillet",
    "bevel": "chamfer",
    "mirror_entity": "mirror",
    "pattern": "linear_pattern",
    "revolve_solid": "revolve",
    "render": "render_offscreen",
    "scene": "get_scene",
    "params": "get_parameters",
    "list_params": "get_parameters",
    "save": "save_document",
    "open": "open_document",
    "load": "open_document",
    "export": "export_stl",
    "stl": "export_stl",
    "3mf": "export_3mf",
    "step": "export_step",
    "svg": "export_svg",
    "dxf": "export_dxf",
    "gltf": "export_gltf",
    "glb": "export_glb",
    "obj": "export_obj",
    "wavefront": "export_obj",
    "ply": "export_ply",
    "stanford": "export_ply",
    "clean": "repair_mesh",
    "repair": "repair_mesh",
    "fuse": "fuse_mesh",
    "merge_shells": "fuse_mesh",
    "weld_shells": "fuse_mesh",
    "measure_distance": "measure",
    "mass": "mass_properties",
    "interference": "check_interference",
    "bom": "bill_of_materials",
    "explode_view": "explode",
    "gear_mate": "add_mate",
    "rack_mate": "add_mate",
    "cam_mate": "add_mate",
    "reload_part": "refresh_part",
    "table": "get_configs",
    "variant": "set_config",
    "units": "set_units",
    "unit": "set_units",
    "display_units": "set_units",
}


# --- topic guides ------------------------------------------------------------

START = """\
WRIGHT: START HERE
==================
Wright CAD is a headless parametric CAD for 3D printing. You drive it with
bus commands; every command is recorded in a document's program and can be
replayed. Internally lengths are millimeters and angles degrees; set_units
selects display units (mm/cm/m/in/ft), and Z is up.

The 90% path
1. create_document{name, doc?, units?} (doc is an explicit unused id >= 1)
2. add primitives or sketch -> extrude, with expression dimensions
3. set_parameter{doc,name,value}     to turn a knob; geometry rebuilds
4. boolean{doc,op,entities}          to fuse/cut solids (sources kept, auto-hidden)
5. wright_scene{doc}                 to check ids, placement and bboxes
6. wright_render{doc}                to SEE the result
7. validate{doc}                     to prove watertight/printable
8. export_stl / export_3mf / export_glb / export_obj / export_ply / save_document

MCP: one wright_execute batch, then look and check
{"commands":[
  {"method":"create_document","name":"bracket","doc":1},
  {"method":"add_box","doc":1,"name":"base","center":[0,0,5],"size":[40,20,10]},
  {"method":"add_cylinder","doc":1,"name":"boss","center":[10,0,12],
   "radius":6,"height":14},
  {"method":"boolean","doc":1,"op":"union","entities":[1,2],"name":"body"}
]}
-> wright_scene{doc:1}
-> wright_render{doc:1}

Python (same bus, typed wrappers)
from wright import Wright
cad = Wright.open()                  # join a running viewer, else private
doc = cad.document("bracket", reset=True)
base = cad.add_box(doc, name="base", center=(0, 0, 5), size=(40, 20, 10))
cad.help("sketch")                   # same text as this tool

Verify instead of guessing: wright_scene for ids/placement, wright_render for
shape, validate for printability, measure for exact dimensions.
Deeper: wright_help{topic:"commands"} lists every method by intent.
"""

INDEX = """\
WRIGHT HELP
===========
Wright CAD: headless parametric CAD for 3D printing, driven by a JSON-RPC
command bus. Documents hold a replayable program; parameters turn knobs.

Start with: wright_help{topic:"start"}       quickstart + one MCP batch
Then:       wright_help{topic:"commands"}    every bus method by intent
Topics:     modeling, sketch, program, print, assembly, measure, import,
            render, python, mcp, errors

Workflow in one line: create_document -> add geometry -> set_parameter ->
wright_scene -> wright_render -> validate -> export_stl / save_document.

First calls that always work: {"method":"initialize"} and
{"method":"list_documents"}. A document id comes from create_document.
"""

MODELING = """\
MODELING
========
Primitives (world-space placement, all sizes in mm):
  add_box{doc,name,center,size}
  add_sphere{doc,name,center,radius,segments?}
  add_cylinder{doc,name,center,radius,height,segments?}   extrudes along +Z
Every numeric field accepts an expression over parameters: "wall*2", "r*pi".

Combine: boolean{doc,op:"union"|"difference"|"intersection",entities:[ids],
name?,color?}. It creates a NEW entity; sources are kept for replay but
automatically hidden once consumed (along with sketches that only feed them).
get_scene reports hidden:true (get_scene include_hidden:false omits hidden
entities; include_meshes:false swaps raw mesh arrays for mesh_stats; pass a
previous revision as since to get a delta instead of the whole scene); validate,
render, measure, orientation and default exports skip hidden entities, while
render_offscreen include_hidden or explicit entities includes them. For
difference the first entity is the base. A boolean result is swept for self-intersections and degenerate triangles
immediately; a crossing warning names the input whose bbox contains the first
crossing point and its last in-place feature (for example a chamfer/fillet
distance), while a degenerate-triangle warning usually means a coplanar flush
face (extend the feature past the surface and trim it flush with a cutter;
validate tolerates it and leaves ok true). delete removes
dependents transitively and reports their ids in `cascaded`; boolean results
are not cascaded when a source is deleted.

Place and adjust: transform{doc,entity,translation?,rotation_deg?,scale?,
compose?,pivot?}. By default this SETS the pose: each field you pass replaces
that component and omitted fields stay, so a later transform with translation
or rotation_deg discards the earlier value for that field. Pass compose:true to
apply a delta: translation adds in world space, rotation composes in world
axes, scale multiplies component-wise. `pivot` is a world point (expressions
allowed) to orbit around when rotating instead of the entity's own origin.
Rotation is extrinsic XYZ. The result reports before/after pose and world_bbox.

Edges: fillet{doc,entity,radius,segments?,edges?,dry_run?} and chamfer{doc,
entity,distance,edges?,dry_run?} reshape IN PLACE (same id/name/color) and
replay with the program. fillet `segments` (1..=128) sets facets per arc
(omit for the default 16 per 90°); use 4-8 for lighter rim meshes.
`edges` is a filter, not an index: {direction},
{near,near_radius}, {normals:[[..]]} (one face normal = all its edges, two =
the edge between them), {convex:true|false}, {fingerprint} (identity from
edges{doc,entity}). Omit it to take every sharp edge.
Use faces{doc,entity} and edges{doc,entity} to list features and get ready-made
selectors; edge selectors carry the group's fingerprint, so a curve rim binds
that one logical edge. Prefer one-edge selectors over broad face-normal/convex filters.
A multi-group filter returns a warning; more than 16 groups or 256 segments is
refused before changing geometry unless edges.allow_broad=true. The reference
reports matched vs expected_matched groups. Treat rims before vertical edges.
Safer pattern on a complex body: edges{doc,entity} -> call with dry_run:true
first. A dry run resolves the selector and cuts a scratch copy without changing
the entity or recording a program step; it returns reference.matched groups,
edges (sharp segments), exact tris_before/tris_after/tri_delta and volume
deltas, clean/watertight/self_intersections (+ points) and would_apply. A broad
filter that a real command would refuse is still previewed and explained in
warnings, so narrow the selector (or confirm allow_broad) before applying.

Other shape tools: shell (hollow in place), hole (through/blind/counterbore/
countersink; through:true drills through the whole body; countersink_diameter
+ countersink_angle_deg gives a conical seat; the entry-face reference prefers
the planar face containing center, and face:{entity,normal,near} selects one
explicitly; an ambiguous entry face adds a warnings entry immediately, matching
validate), split, offset_solid, draft, emboss, thicken, rib.
Repeat: linear_pattern/circular_pattern (count INCLUDES the original unless
exclude_original:true hides the source and creates count visible copies; the
circular pattern takes phase_deg to rotate the whole pattern), mirror.
Carry a profile: sweep (polyline or helix; frame transport|radial|up, with
frame_up for up; radial keeps helix local +X outward-radial; twist/taper; a
self-intersecting skin is rejected with a hint); blend profiles: loft; cut
threads: thread.

Undo the last command with undo{doc}; redo{doc} restores it.
"""

SKETCH = """\
SKETCHES
========
A sketch is a 2D constraint-solved drawing placed in 3D by its entity
transform. Create it with add_sketch{doc,name,plane?}; plane may be omitted
(XY at the origin) or:
  {datum:{plane:"xy"|"xz"|"yz",offset?}}   standard datum plane
  {custom:{origin,normal,x_axis?}}          any plane (components may be expressions)
  {face:{entity:id,normal?,near?}}          a planar face of a solid
A face sketch's normal is the OUTWARD face normal: positive extrude adds a
boss, negative extrude cuts into the body (then boolean difference removes it).

Draw: add_sketch_line{doc,sketch,p1,p2}, add_sketch_circle{center,radius},
add_sketch_arc{center,radius,start_deg,end_deg} (CCW), add_sketch_spline{
points,closed?}, add_sketch_ellipse, add_sketch_point, add_sketch_text.
Construction geometry guides constraints but is excluded from the profile.

Constrain{doc,sketch,kind,refs,value?}: coincident, horizontal, vertical,
parallel, perpendicular, distance, radius, diameter, equal, concentric,
symmetric, angle, point_on_line, tangent. Point refs are
{"element":id,"point":i}; whole-element refs are {"element":id}. The result
reports solved/residual/dof and names unsatisfied or redundant constraints.
Edit with move_sketch_point, delete_sketch_element, trim_sketch, extend_sketch,
offset_sketch, sketch_fillet, sketch_chamfer, sketch_pattern, sketch_boolean.

Solid: extrude{doc,sketch,distance,name?,color?} needs a CLOSED profile; nested
loops become holes; a negative distance extrudes the other way. revolve{doc,
sketch,angle_deg?,axis?:"x"|"y"} sweeps a profile around an in-plane axis.
Later sketch edits rebuild the solid.
"""

PROGRAM = """\
PROGRAM, PARAMETERS AND SAVING
==============================
The program is the function; your script is the source of truth. Every
modeling command is a step in it, so save/open replays deterministically.

Display units: set_units{doc,units:"mm"|"cm"|"m"|"in"|"ft"} (alias "inch")
changes how measurements, validation/BOM reports, viewer labels and drawing
text display lengths; get_units{doc} reads it. The program, parameters,
geometry and .wcad remain canonical millimeters — use unit suffixes in
expressions ("2in") for unit-aware input.

Parameters: set_parameter{doc,name,value,description?,min?,max?,step?,unit?,
derived?}. `value` may be a number or an expression ("wall*2", "width/3").
Expressions support + - * / %, comparisons, &&/||, unit suffixes (mm/in/deg),
constants pi=3.14159 and tau=2*pi, e, and sin cos tan asin acos atan atan2
sqrt abs min max clamp if floor ceil round sign pow hypot rad deg. Angles are
degrees: sin(30)=0.5, sin(90)=1; pi is the circle constant (2*pi*r), not a
half turn. rad(180)/pi=1; deg(x) is an identity marker (deg(atan(1))=45).
derived:true makes a read-only value that follows its inputs. set_parameter reports rebuilt vs reused features and any
renumbered entity ids.

Variants: set_config{doc,name,overrides:{param:value|expr},suppressed?:[step]}
defines a row; apply_config{doc,name?} installs it (omit the name to return to
base); get_configs/diff_configs inspect it.

Save: save_document{doc,path,source:{language:"python",text:...}}. The .wcad is
the program plus current parameter values; the source is embedded as the
canonical recipe and never executed. save -> open -> save is byte-stable.
open_document{path} replays it as a NEW document. get_program{doc} returns
program + parameters + configs + datums + source: the complete handoff.

Edit the program without a feature tree:
  patch_program{doc,ops,dry_run?}  insert/remove/replace/reorder steps;
                                   dry_run reports surviving/renumbered ids
  suppress{doc,steps,suppress?}    turn steps off without deleting them
  batch{commands,atomic?}          run commands as one unit, optionally
                                   atomic (a failure rolls everything back)

Scripts: use Wright.open() (join a running viewer) and
cad.document(name, reset=True) to rerun in place with the same document id.
Wright.spawn() is the isolated/CI mode.
"""

PRINT = """\
PRINTABILITY AND DELIVERY
=========================
Trust first: validate{doc,entities?,min_wall_mm?} checks watertight, open and
non-manifold edges, degenerate triangles, self-intersections, signed volume,
bbox and thinnest wall. Without entities it skips hidden consumed boolean
sources/construction sketches (reported as skipped_hidden); naming entities
checks them explicitly. A Boolean solid's self-intersection warning names the
suspect operand (world-bbox containment) and its last in-place feature; a
degenerate-triangle warning points at coplanar flush faces and suggests
overshooting then trimming flush, without changing ok.
Thin-wall, minimum-feature and overhang warnings name the nearest leaf source
surface (entity, defining step and sketch). Add print parameters to get a
printability report: overhang_angle_deg, layer_height_mm, min_feature_mm,
bridge_angle_deg. `ok` is mesh trust; `printable` is the print answer.

Preflight actions:
  suggest_orientation{doc,entities?,overhang_angle_deg?,layer_height_mm?,
    bed_width_mm?,bed_height_mm?,priority?} scores stable orientations; labels
                                    are down directions in the current pose;
                                    each candidate's rotation_deg + translation
                                    are absolute and REPLACE the current
                                    transform (transform without compose).
                                    priority is balanced (default),
                                    printability (overhang/bridge weighted
                                    heavily), stability or speed. Reports
                                    printability/stability/speed sub-scores,
                                    overhang/bridge area and span, resulting
                                    z_min, resulting_bbox, footprint dimensions,
                                    bed centering/fit and apply_hint
  arrange{doc,entities?,bed_width_mm?,bed_height_mm?,spacing_mm?,center?}
                                    shelf-pack onto the bed, one undo step
  fit{doc,class:"free"|"sliding"|"snug"|"press",nominal_mm?|hole_mm?,
    material?,hole_shrink_mm?,elephant_foot_mm?}
                                    nominal size -> modeled hole/shaft
  set_material{doc,entity,material}  pla/petg/abs/asa/tpu/nylon/resin, or a
                                    custom density/price; feeds BOM mass/cost
  list_materials{}                  built-in presets

Deliver: export_stl{doc,path,entities?,config?} (binary, world space),
export_3mf{doc,path,entities?,config?} (named, colored/material objects with
assembly components and instance build transforms), export_step{doc,path}
(faceted B-rep with assembly product structure, occurrence placements and
colors), export_gltf / export_glb{doc,path,entities?,config?} (glTF 2.0 scene
graph with names, materials and instance hierarchy; .gltf embeds its buffer,
.glb is binary; Y-up), export_obj{doc,path} (OBJ + companion .mtl; Y-up),
export_ply{doc,path} (ASCII PLY with normals and per-vertex color; Y-up), and
export_drawing{doc,path,format?,views?,dimensions?,balloons?,
bom?,title?,revisions?,sheets?} (engineering sheet: SVG/DXF/PDF, orthographic,
section, detail and auxiliary views). Mesh exports default to visible solids
and skip hidden consumed boolean sources and construction sketches. STL/3MF/
STEP stay canonical Z-up millimeters; glTF/GLB, OBJ and PLY rotate to Y-up for
their viewers. Paths are on the server: absolute locally,
relative to `workspace_root` in a hosted workspace (which rejects absolute
paths and `..`). wright_render also mirrors a relative path into the local
shell workspace (`local_saved_to`) and accepts `local_path` for an explicit
host-side copy, so previews stay visible to local image scripts. Preferred for
temporary previews with no file: omit wright_render's path/local_path.
"""

ASSEMBLY = """\
ASSEMBLIES AND DRAWINGS
=======================
Reuse whole parts instead of copying geometry:
  import_part{doc,path?|from?:doc_id}   register a .wcad file or a snapshot of
                                        an open document; nothing is placed yet
  refresh_part{doc,name,path?|from?:id} adopt a changed part; instances rebuild
                                        in place before member-local steps, keeping
                                        logical member ids, edits/placement/connectors
  add_instance{doc,part,name,translation?,rotation_deg?,scale?,parameters?,
               color?,material?}
                                        place it; members become
                                        "<instance>.<member>" entities and
                                        are returned with their ids
  set_instance_appearance{doc,instance,color?,material?,clear?}
                                        finish one instance (all its members)
  add_connector{doc,instance,name,point,axis?}
                                        named attachment point (instance-local)
  move_instance{doc,instance,translation?,rotation_deg?,scale?}
  explode{doc,distance?,direction?,instances?}
                                        exploded view: centers `distance` apart
                                        along +Z (or direction); a modeling
                                        step, so it replays and undoes
Instances are rigid (rotation + uniform scale); parameter overrides apply to
one instance only and may be expressions over assembly parameters.

Mates, two modes:
  mate{doc,kind:"coincident"|"distance"|"parallel"|"angle",
       a:{instance,connector}|"datum",b:{instance,connector},offset?}
       one-shot rigid motion of B, solved in program order
  add_mate{doc,kind,a,b,offset?,ratio?,pitch_radius?,profile?}
       register a constraint and solve the WHOLE set; kinds add
       "gear" (ratio = B rotation / A rotation, negative external),
       "rack" (travel = pitch_radius × A rotation, along B's axis) and
       "cam" (profile=[[angle_deg,lift_mm],...] indexes B's travel; axes
       perpendicular). Returns solved, dof, per-instance freedom,
       per-mate errors, conflicts and moves.
  solve_mates{doc}    re-solve after a direct move; a program step
  get_mates{doc}      inspect DOF/errors/conflicts without moving anything
  ground_instance{doc,instance,grounded?}
                      pin/release a body; by default the fixed side is grounded
A and B may both move; ground one body or use a datum for a fixed reference.
Conflicts are reported, never silently won: both mates stay satisfiable-or-not
in the report.

Ask: bill_of_materials{doc} (rows per part or per loose plain solid: quantity,
volume, surface area, centroid, materials, mass, cost, inertia, plus document
totals and an assembly roll-up),
check_interference{doc,
instances?,entities?,tolerance?} (pairwise overlap with volume/bbox),
export_drawing{doc,path,format?:"svg"|"dxf"|"pdf",views?,scale?,
hidden_lines?,dimensions?,balloons?,bom?,title?,annotations?,revisions?,
sheets?,config?} (engineering sheet). Views are "front"/"top"/"right"/"left"/
"back"/"bottom"/"iso" (plain names or {view:"front",at?,...}) plus:
  section{view:"section",section:{origin,normal|datum,up?,hatch_angle_deg?,
    hatch_spacing_mm?,label?}} cuts at the plane and hatches the cut face;
  detail{view:"detail",detail:{view,center,radius,scale?,label?}} crops and
    enlarges a circular region with a boundary and scale note;
  auxiliary{view:"auxiliary",auxiliary:{direction,up?,label?}} looks along an
  inclined direction.
Dimensions are per-feature: the controlling planar face sets width/height and
every face-on hole gets a "Ø8 THRU" (or DEPTH) leader. annotations are
{text,at,leader?,tolerance?:{upper,lower?},frame?:{symbol,tolerance,datums?}}
for tolerances and GD&T boxes; revisions are {rev,description,date?,approved?};
sheets makes a multi-sheet set (SVG/DXF numbered files, PDF pages). Render or
export after explode for an exploded view.
Session queries leave the scene alone.
"""

MEASURE = """\
MEASUREMENT
===========
Do not read dimensions off a render; ask.
  measure{doc,a,b?,plane?}
    a/b are {"kind":"point","point":[x,y,z]}, {"kind":"solid","entity":id}, or
    {"kind":"face","entity":id,normal?,near?}. Exact for points, minimum
    surface-to-surface approach for faces/solids, plus closest points, deltas,
    angles and (with plane) cross-section area/perimeter/loops/centroid.
  mass_properties{doc,entities?,material?,density_g_cm3?}
    volume, surface area, centroid, bbox, inertia per solid + assembly roll-up;
    mass comes from set_material / a preset / explicit density. Without
    entities, hidden consumed boolean sources are skipped.
  clearance{doc,a,b,class?,material?,printer_tolerance_mm?,hole_shrink_mm?}
    closest approach, contact/interference volume, and the free/sliding/snug/
    press table with required vs measured radial clearance.

These change no state and are not program steps, so ask freely before cutting.
Numeric fields are reported in the document's display unit and carry `units`
(default mm; set_units changes it); command inputs remain canonical mm/degrees,
so suffix values ("1in") or convert before feeding a report back in.
"""

IMPORT = """\
IMPORT AND RE-AUTHOR
====================
Meshes: import_mesh{doc,path,name?,scale?,format?,smooth_angle_deg?,color?}
reads STL (binary/ASCII), OBJ or 3MF from the SERVER filesystem. Pass an
absolute path on a local engine, or a path relative to `workspace_root` when
the engine reports one (hosted workspaces reject absolute paths and `..`).
3MF units convert to mm; `scale` multiplies after. The cleaned
triangles become an add_mesh program step, so save/open needs no source file.
A non-watertight import is allowed: validate reports it and booleans reject
it. repair_mesh{doc,entity,fill_holes?,fix_winding?,remove_non_manifold?} welds,
orients shells outward, drops bad triangles and fills closed loops IN PLACE.

Overlapping shells: an STL/3MF may contain several closed shells that overlap
or penetrate, and a single imported entity can hold them all. boolean is the
wrong tool for that (it needs separate, closed operands) and import never
changes the geometry. fuse_mesh{doc,entities:[ids],name?,color?} is the
explicit opt-in: it robustly rebuilds the material by winding number, so
overlaps merge into one shell, interior walls vanish, inside-out shells become
solid and correctly wound cavities stay empty. It creates a NEW entity and
keeps the sources; delete them once the fused result is right. Open input is
rejected — run repair_mesh first. The result reports shells_before, shells and
single_shell, so check that the overlap actually collapsed. It is a
winding-number reclassification, not a general repairer: validate the result
because residual self-intersections inside a self-crossing shell may remain.

2D drawings: import_dxf / import_svg{doc,path,name?,plane?,scale?,
auto_constraints?} bring LINE/CIRCLE/ARC/POLYLINE (or SVG paths) in as a
constraint-solved sketch; $INSUNITS / viewBox convert to mm. auto_constraints
infers coincident, horizontal/vertical and approximate tangency.

Drawing -> solid: section{doc,entity,plane?,name?} cuts a solid/mesh into a
closed-loop sketch; project{doc,entity,plane?,name?} projects edges onto a
plane. Then extrude the sketch.

Re-author an imported part: primitives{doc,entity} lists planar faces, fitted
cylinders (axis/center/radius/height/inner) and hole candidates, so you can
rebuild it as a parametric sketch instead of only booleaning onto it.
"""

RENDER = """\
SEE AND VERIFY
==============
wright_render{doc,width?,height?,eye?,target?,up?,fov_deg?,path?,local_path?,include_hidden?,entities?,poses?}
returns a PNG inline; omit eye for an auto-framed 3/4 view. Hidden consumed
boolean sources and construction sketches are skipped unless
include_hidden:true. entities:[ids] draws only those ids (naming a hidden
entity includes it); poses:{id:{translation?,rotation_deg?,scale?}} applies
render-time pose overrides, replacing the given placement components for this
render only (omitted components keep the current value). Both are preview-only:
not program steps, not saved in .wcad, and ignored by exports/model queries.
`path` is optional:
omit it for temporary previews — the PNG is returned inline without writing a
file. In a hosted workspace engine paths are relative to `workspace_root`
(reported in tool results and `initialize`), never the shell cwd; absolute
paths and `..` are rejected. A relative engine path is also mirrored into the
MCP host's shell workspace at the same relative path and reported as
`local_saved_to`; pass `local_path` for an explicit host-side copy (absolute
allowed, relative to the shell cwd or WRIGHT_PREVIEW_DIR; never sent to the
engine). `render_offscreen` via wright_execute mirrors too. Orthographic views
come from render_offscreen (ortho:true) or compare_render's `view`.

wright_scene{doc} is the cheap text check: display units, parameters plus each
entity's id, name, placement, world_bbox and mesh stats (no raw meshes — it asks
the engine for the summary projection, and older engines still work). Raw
get_scene inside wright_execute can pass include_meshes:false for the same
summary, include_hidden:false to omit derived-hidden boolean operands and
construction sketches, and since:<revision> for an incremental delta
(unchanged entities are omitted; removed ids are listed separately). Use it
before referencing ids or positions. Scene geometry is canonical millimeters;
world_bbox is the final world AABB after translation/rotation_deg/scale and
local_bbox is the mesh-local box before placement. Boolean/import results recenter the local mesh on its own bbox
center (stored in translation), so local_bbox is centered near [0,0,0] even
when world_bbox is offset or rotated.

compare_render{doc,reference?,view?,views?,size?,regions?,tolerance?,min_iou?,
volumetric?} scores a render against a reference PNG or STL/OBJ/3MF by
silhouette IoU, aspect delta, pixel bbox and per-region mismatch. views=[...]
checks several views so an inner feature cannot hide behind one silhouette.
If it says needs_calibration, ask the user for one known length;
set_calibration{doc,reference?,a?,b?,length_mm?,pixels?,mm_per_px?} binds the
scale (silhouette scores still work without it).

A human click in the viewer arrives as pick{doc,ray,tolerance?}; its `face`
or `edge` selector is ready to pass to add_sketch/fillet/chamfer.
"""

PYTHON = """\
PYTHON CLIENT
=============
from wright import Wright

cad = Wright.open()        # join a running shared engine/viewer, else private
cad = Wright.spawn()       # always private (CI, benchmarks)
cad = Wright.connect()     # attach to a TCP engine at 127.0.0.1:7860

doc = cad.document("bracket", reset=True)   # reuse the id, clear + rebuild
box = cad.add_box(doc, name="base", center=(0, 0, 5), size=(10, 10, 10))
print(box["entity"])                          # typed calls return result dicts

cad.help()                 # this quickstart
cad.help("sketch")         # a topic
cad.call("measure", {"doc": doc, "a": [0, 0, 0], "b": [10, 0, 0]})
                            # raw bus method + params, for anything not typed

Every typed method maps 1:1 to a bus command. Errors are WrightError with an
agent-readable hint. `cad.generation` changes when the client reconnected (a
restarted engine is empty — replay your script). The client is stdlib-only.
"""

MCP = """\
MCP TOOLS
=========
wright_help     this guide (no document needed); topic is optional
wright_execute  batch of bus commands: {"commands":[{"method":...}, ...]}
wright_scene    compact document state: parameters, entities, placement, bbox
wright_render   deterministic PNG returned inline

Rules that save round trips:
- One execute call can create the document and populate it: pass an explicit
  `doc` to create_document and use it in the same batch.
- Commands run in order and stop at the first error. The result names the
  failing step and a hint; fix it and send the remaining commands.
- Mesh payloads are summarized (verts/tris/local_bbox); wright_scene asks the
  engine for mesh_stats directly via include_meshes:false, and raw get_scene
  inside wright_execute can pass include_meshes:false (and include_hidden:false
  to omit hidden operands, or since:<revision> for deltas) to avoid transferring
  raw meshes. Use wright_scene's
  world_bbox for placement; entity meshes are entity-local. Boolean/import
  results recenter local geometry on its bbox center (stored in translation),
  so local_bbox can sit near [0,0,0] while world_bbox carries the offset and
  rotation; wright_scene also includes a bbox_note saying this.
- A hosted workspace reports `workspace_root` in tool results. Paths such as
  wright_render's path or export_stl's path are relative to that root, not the
  shell cwd; check it before writing files. Render previews are mirrored into
  the local shell workspace and reported as `local_saved_to`; pass
  wright_render.local_path for an explicit host-side path. For temporary
  previews omit render paths (inline-only, no file).
- Results are engine state, so a server restart empties documents. A result
  carrying `reconnected` lists the documents that survived; if yours is gone,
  recreate it and replay the script.
- wright_help{topic:"commands"} is the full method index.
"""

ERRORS = """\
ERRORS AND RECOVERY
===================
"unknown method: X"      X is not a bus method. Check
                         wright_help{topic:"commands"}; the closest real name
                         is usually the fix (e.g. add_cylindr -> add_cylinder).
"unknown document N"     Ids start at 1 and live in the engine. Run
                         list_documents, then create_document or open_document.
"stopped_early": true    The batch stopped at the failed step. Errors are
                         reported with a hint; fix that step and resend the
                         remaining commands (they did not run).
"reconnected": {...}     The client rebuilt the transport. A restarted engine
                         starts empty; if your doc id is missing, recreate it
                         and replay your script. Old entity ids are gone.
path rejected / outside workspace
                         A hosted engine confines paths to its `workspace_root`
                         (reported in results and initialize). Use a relative
                         path like "renders/part.png"; the error names the
                         effective root. Render paths are mirrored locally as
                         `local_saved_to`; wright_render.local_path writes a
                         host-side path. Omit both for inline-only images.
non-watertight / boolean rejected
                         validate{doc} names the defect; repair_mesh can weld,
                         orient, drop fins and fill closed loops. For several
                         overlapping shells in one import, repair_mesh first,
                         then fuse_mesh (explicit; import never fuses).
sketch profile is not closed
                         Extrude needs a closed loop (or nested loops for
                         holes). Check validate{doc} on the sketch, then
                         constrain/trim the gap.
selector ambiguous / missing / drift
                         Re-list with faces{doc,entity} / edges{doc,entity} and
                         pass a fresh selector; immediate command results warn
                         when a hole entry face or edge filter is ambiguous and
                         validate reports all bindings.
Empty or unparseable result
                         Send {"method":"initialize"} then
                         {"method":"list_documents"} to confirm the engine.
"""

TOPICS = {
    "start": START,
    "commands": "",  # filled below: generated from COMMAND_GROUPS
    "modeling": MODELING,
    "sketch": SKETCH,
    "program": PROGRAM,
    "print": PRINT,
    "assembly": ASSEMBLY,
    "measure": MEASURE,
    "import": IMPORT,
    "render": RENDER,
    "python": PYTHON,
    "mcp": MCP,
    "errors": ERRORS,
}

TOPIC_ORDER = tuple(TOPICS)


def _command_text() -> str:
    lines = [
        "COMMAND INDEX",
        "=============",
        "Every bus method, grouped by intent. Method names are the JSON-RPC",
        "`method` tag; parameters are documented in README.md (and in the MCP",
        "wright_execute tool description). All numeric fields accept expressions.",
        "",
    ]
    for group, names in COMMAND_GROUPS.items():
        lines.append(f"{group}:")
        lines.append("  " + ", ".join(names))
        lines.append("")
    lines.append(
        'Call wright_help{topic:"start"} for the quickstart, or a topic name '
        "for a focused guide."
    )
    return "\n".join(lines) + "\n"


TOPICS["commands"] = _command_text()


# --- lookup ------------------------------------------------------------------


def _norm(topic: str) -> str:
    return re.sub(r"[\s_]+", "-", topic.strip().lower())


def _topic_map() -> "dict[str, str]":
    """Topic keys plus a few obvious synonyms."""
    mapping = {_norm(key): key for key in TOPIC_ORDER}
    mapping.update({
        "quickstart": "start",
        "getting-started": "start",
        "intro": "start",
        "solid": "modeling",
        "primitives": "modeling",
        "sketches": "sketch",
        "constraints": "sketch",
        "parameters": "program",
        "save": "program",
        "variants": "program",
        "printing": "print",
        "printability": "print",
        "export": "print",
        "assemblies": "assembly",
        "drawing": "assembly",
        "measurement": "measure",
        "mass": "measure",
        "imports": "import",
        "mesh": "import",
        "verification": "render",
        "view": "render",
        "api": "python",
        "client": "python",
        "tools": "mcp",
        "troubleshooting": "errors",
        "recovery": "errors",
    })
    return mapping


def suggest_command(name: str) -> str | None:
    """Best real command (or "help") for a guessed name, or None."""
    key = name.strip().lower()
    if key in ALIASES:
        return ALIASES[key]
    if key in COMMANDS:
        return key
    # Normalize separators: add-cylinder / addCylinder / add cylinder.
    candidate = re.sub(r"[\s.\-]+", "_", key)
    if candidate in ALIASES:
        return ALIASES[candidate]
    if candidate in COMMANDS:
        return candidate
    matches = difflib.get_close_matches(candidate, COMMANDS, n=1, cutoff=0.6)
    if matches:
        return matches[0]
    # Last resort: a guessed family name such as "sketch_line" -> add_sketch_line.
    prefixed = [f"add_{candidate}", f"{candidate}_properties"]
    for name in prefixed:
        if name in COMMANDS:
            return name
    return None


def _topic_suggestion(key: str) -> str | None:
    mapping = _topic_map()
    if key in mapping:
        return mapping[key]
    matches = difflib.get_close_matches(key, list(mapping), n=1, cutoff=0.6)
    if matches:
        return mapping[matches[0]]
    return None


def help_text(topic: str | None = None) -> str:
    """Return the quickstart (no topic), a topic guide, or the index.

    An unknown topic falls back to the index with the closest topic's guide
    appended, so a near-miss still answers the question.
    """
    if topic is None or not str(topic).strip():
        return INDEX
    key = _norm(str(topic))
    resolved = _topic_suggestion(key)
    if resolved is None:
        return (
            f"No help topic named {str(topic)!r}.\n\n"
            f"{INDEX}\n"
            f"Topics: {', '.join(TOPIC_ORDER)}\n"
        )
    body = TOPICS[resolved]
    if key not in _topic_map():
        return f"(Showing topic {resolved!r}.)\n\n{body}"
    return body


def help_payload(topic: str | None = None) -> dict:
    """The bus-result-shaped form: {"result":"help", ...}.

    `Wright.call("help")` returns this, so a help request travelling through
    wright_execute looks like any other command result.
    """
    text = help_text(topic)
    resolved = None
    if topic is not None and str(topic).strip():
        resolved = _topic_suggestion(_norm(str(topic)))
    return {
        "result": "help",
        "topic": resolved,
        "topics": list(TOPIC_ORDER),
        "text": text,
    }


def suggest_error(message: str) -> str:
    """Enrich a bus error with the nearest real command name.

    Only the unknown-method case is handled here; the engine already writes
    recovery hints for unknown documents and modeling failures.
    """
    match = re.search(r"unknown method:\s*([A-Za-z0-9_.\-]+)", message)
    if match is None:
        return message
    guessed = match.group(1)
    # The Rust server adds its own generic pointer; replace it with the
    # specific suggestion so the agent sees one hint, not two.
    base = re.sub(r"\s*\(hint:.*\)\s*$", "", message, flags=re.S)
    suggestion = suggest_command(guessed)
    if suggestion is None:
        return (
            f"{base}\n"
            'hint: call wright_help{topic:"commands"} for the method index'
        )
    if suggestion == "help":
        return (
            f"{base}\n"
            'hint: call wright_help{} for the quickstart '
            "(in Python: cad.help())"
        )
    return (
        f"{base}\n"
        f"hint: did you mean `{suggestion}`? "
        'Call wright_help{topic:"commands"} for the method index'
    )
