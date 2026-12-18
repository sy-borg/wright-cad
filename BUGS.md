# Wright CAD — Critical Bug Audit

Audit date: 2026-12-17  
Audited commit: `5b59660` (`v1.1.0`)

This document records reproduced correctness, filesystem-containment, and
availability bugs. **The sections are numbered in the recommended remediation
order.** No source files were modified during the audit.

## Executive summary

The most urgent problems are:

1. Valid concave OBJ files can become overlapping solids while `validate`
   reports them as printable.
2. Assembly updates can produce stale warm exports, erase member edits, and
   retarget downstream entity references.
3. Live documents can disagree with their saved replay, and non-finite
   geometry can be exported successfully as corrupt or empty files.
4. Hosted workspace writes can escape the workspace, and session publication
   can overwrite files through temporary-file symlinks.
5. Several small inputs or one non-reading TCP client can terminate the entire
   engine process.

Until these are fixed, do not trust warm assembly exports, OBJ validation, or
hosted workspace containment.

---

## 1. Fix OBJ triangulation and self-intersection validation

**Severity: Critical — silently wrong printable geometry**

### 1.1 Concave OBJ polygons are triangulated incorrectly

**Location:** `crates/core/src/mesh_import.rs:585-625`

Every OBJ polygon is fan-triangulated from its first vertex. A fan is not a
valid triangulation for a general concave polygon: it can create triangles
outside the source face and overlapping triangles inside it.

A valid unit-high prism with this CCW U-shaped cap was used as the repro:

```python
poly = [(0,0), (3,0), (3,3), (2,3), (2,1), (1,1), (1,3), (0,3)]
```

The imported top cap included triangles that cover `(1.5, 2, 1)`, which lies in
the U-shaped void. The exported surface therefore contains material absent
from the valid source OBJ.

### 1.2 `validate` misses the resulting overlaps

**Locations:**

- `crates/core/src/validate.rs:203-244`, especially `:231-236`
- `crates/core/src/queries.rs:22-34`

The intersection sweep skips every triangle pair sharing a vertex. Fan
triangles all share the fan origin, so the exact overlaps introduced by the
importer are never tested, including by `coplanar_overlap`.

The same U-prism returned:

```text
ok=true
printable=true
self_intersections=0
surface_area=40         # correct: 30
first_layer_contact=10  # correct: 7
volume=7
```

The correct U-prism surface area is `2*7 + 16*1 = 30`.

**Impact:** imported parts can acquire additional material and still pass the
advertised printability/trust check.

**Required remediation:**

- Replace fan triangulation with deterministic triangulation that supports
  simple concave polygons, rejecting inputs it cannot triangulate safely.
- Check vertex-adjacent triangle pairs for intersections or positive-area
  coplanar overlap without reporting ordinary shared-point/shared-edge contact.
- Add the U-prism as an end-to-end import → export → validate regression test.

---

## 2. Fix assembly cache identity and `refresh_part` semantics

**Severity: Critical — stale exports, persistent edit loss, and retargeted
references**

### 2.1 Embedded-part changes do not invalidate downstream geometry caches

**Locations:**

- `crates/core/src/rebuild.rs:607-625`
- Callers in `crates/core/src/assembly.rs:383` and `:824`
- Downstream consumer example: `crates/core/src/exec/solid.rs:28-46`

`part_member_key` hashes only the part name, numeric source entity ID, and
instance overrides. It omits the embedded part snapshot/program and saved base
parameter values. Replacing a part definition can therefore leave the member's
geometry key unchanged, allowing downstream features to reuse stale meshes.

Repro:

1. Create a part containing a `10×10×10` box.
2. Import and instance it in an assembly.
3. Add a contained cutter and union it with the member.
4. Replace the `add_part` step with a snapshot whose first box dimension is 30.

Observed:

```text
                         member max X   union max X
warm patched scene            15             5   # stale union
after save/open               15            15
```

**Impact:** warm exports can contain old geometry, and merely reopening the
same saved document changes the model. This violates the cold-replay
correctness invariant.

### 2.2 `refresh_part` permanently wipes earlier member edits

**Locations:**

- `crates/core/src/engine.rs:309-334`
- `crates/core/src/assembly.rs:739-867`, especially `:779-839`

Refresh appends `replace_part` at the end of the program and reconstructs each
member directly from the part's raw mesh and combined instance placement.
Earlier member `transform`, `fillet`, color, and similar steps are neither
preserved nor moved after the refresh; replay executes the refresh after them
and overwrites their results again.

Observed even when the source part was unchanged:

```text
before refresh: translation=[100,0,0], triangles=478
after refresh:  translation=[0,0,0],   triangles=12
program: add_part, add_instance, transform, fillet, replace_part
```

**Impact:** a no-op refresh causes persistent user-work loss.

### 2.3 Structural source edits retarget member IDs to different solids

**Location:** `crates/core/src/assembly.rs:798-824`

Member identity is matched exclusively through numeric `Member.source` IDs.
Those IDs can legitimately change when the source part is patched. Reusing an
assembly ID solely because the numeric source ID matches silently transfers it
to a different logical solid, without repairing downstream assembly references.

Observed after inserting `intruder` before source solids `A` and `B`:

```text
source after insert:       1=intruder, 2=A, 3=B
assembly after refresh:    1=one.intruder, 2=one.A, 3=one.B
```

An existing assembly step targeting entity `2` as `B` now addresses `A`.

**Required remediation:**

- Include part-definition content in member geometry identity and prove warm
  replay is byte/scene-identical to cold replay after part changes.
- Define refresh behavior for member-local edits: preserve/reapply them, or
  reject refresh with explicit dependency diagnostics rather than silently
  discarding them.
- Track logical source-member identity across source patches and return an ID
  mapping; do not treat a bare numeric source ID as stable identity.
- Add regressions for all three repros above.

---

## 3. Restore replay invariants and reject non-finite exports

**Severity: Critical — live/saved model divergence and corrupt manufacturing
artifacts**

### 3.1 Updating or removing a named datum does not update the live scene

**Location:** `crates/core/src/engine.rs:727-771`

`set_datum` changes the durable datum table but does not replay dependent
sketches, solids, sections, mirrors, or mates. `remove_datum` likewise performs
no dependency validation or replay.

Observed after moving a named plane from Z=0 to Z=25:

```text
live sketch translation:      [0,0,0]
reopened sketch translation:  [0,0,25]
```

Saving therefore preserves a model different from the one the client sees.

### 3.2 Reopening a document without configurations loses base suppression

**Locations:**

- `crates/core/src/document.rs:1051`
- `crates/core/src/document.rs:1077-1081`
- `crates/core/src/document.rs:1138-1142`
- Triggered by `crates/core/src/engine.rs:479-488`

`base_suppressed` is serialized as empty whenever `configs` is empty, even when
steps are suppressed. `from_snapshot` restores that empty base set alongside
the correct effective `suppressed` set. The next `set_parameter` resolves the
base configuration and installs the empty set.

Observed:

```text
before save suppressed:          [1]
after open suppressed:           [1]
after unrelated parameter edit:  []
```

The fillet silently returns. Structural suppression can likewise restore
entities and renumber downstream references.

### 3.3 Finite inputs produce non-finite meshes and successful corrupt exports

**Locations:**

- `crates/core/src/exec/primitives.rs:15-21`
- `crates/core/src/geo.rs:14-16`
- `crates/core/src/mat4.rs:230-236`
- `crates/core/src/stl.rs:19-29`
- `crates/core/src/threemf.rs:199-205`
- `crates/core/src/step.rs:493-499`
- Export dispatch: `crates/core/src/engine.rs:1445-1584`

Primitive validation checks positivity but not finiteness or whether the
`f64`→`f32` conversion overflows. Transforming infinity also creates NaNs.
Expression evaluation has another entry point: non-finite literal and binary
arithmetic results are not rejected centrally (`crates/core/src/expr.rs`), and
primitive/transform paths accept them.

This succeeds with plain finite JSON input:

```json
{"doc":1,"name":"huge","center":[0,0,0],"size":[1e308,1,1]}
```

Observed after `add_box`:

- STL export wrote infinite and NaN coordinates verbatim.
- 3MF export silently replaced non-finite values with zero, producing only two
  unique `(0,0,0)` vertices and degenerate triangles.
- STEP export reported success with `solids:0`, `surfaces:0`, and `faces:0` for
  the 12-triangle source box.

A second repro used the expression `"1e999"` as a box size. `add_box` succeeded,
the JSON mesh contained `null` coordinates, and STL export succeeded with 17 of
36 vertex coordinates non-finite. A transform scale of
`"1e999-1e999"` was also accepted and caused `get_scene` to emit `null` values.

**Required remediation:**

- Replay or otherwise rebuild dependents after datum updates/removals, with
  rollback on failure.
- Restore `base_suppressed` correctly when loading snapshots without configs.
- Enforce finite values centrally during scalar resolution and expression
  evaluation, and enforce `f32` representability at mesh boundaries.
- Reject non-finite or empty/collapsed geometry before every export; never
  convert invalid coordinates to zero or return a successful empty STEP.
- Add save → open → edit and warm-vs-cold scene/export regression tests.

---

## 4. Close filesystem containment and temporary-file holes

**Severity: High — writes outside the requested workspace and arbitrary-file
overwrite under local/shared-directory preconditions**

### 4.1 Dangling symlinks bypass workspace write containment

**Location:** `crates/core/src/workspace.rs:123-128`

`Workspace::write` checks the final target only when `canonicalize(&target)`
succeeds. For a symlink pointing to a not-yet-existing outside file,
canonicalization fails and the lexical in-workspace path is accepted. The
subsequent write follows the symlink and creates the outside file.

Repro:

```text
workspace/dangling.wcad -> outside/created-by-save.wcad
```

The outside destination initially did not exist. This command succeeded and
created it:

```json
{"jsonrpc":"2.0","id":3,"method":"save_document",
 "params":{"doc":1,"path":"dangling.wcad"}}
```

This affects `save_document`, exports, `render_offscreen`, and other
`Workspace::write` callers.

### 4.2 Multi-sheet SVG/DXF exports write unchecked derived paths

**Locations:**

- `crates/core/src/engine.rs:852-871`
- `crates/core/src/drawing_sheet.rs:1912-1923`
- `crates/core/src/drawing_sheet.rs:1967-1978`

The engine applies `Workspace::write` only to the user-supplied base path, such
as `sheet.svg`. Multi-sheet export actually writes `sheet-1.svg`,
`sheet-2.svg`, etc. directly through `write_svg`/`write_dxf`. None of those
actual output paths undergo workspace or symlink validation.

With:

```text
workspace/sheet-2.svg -> outside/victim.svg
```

a two-sheet SVG export succeeded and replaced the outside victim's original
contents. The returned path list explicitly contained the outside target.

### 4.3 Predictable session temporary files allow symlink arbitrary-file overwrite

**Locations:**

- Rust server: `crates/server/src/session.rs:44-76`
- Python client: `python/wright/client.py:424-435`

The Rust server writes a predictable `session-<hash>.tmp<PID>` using
`std::fs::write`, which follows symlinks. The Python client similarly writes a
predictable `session-<hash>.tmp` with `Path.write_text`.

An attacker able to pre-create the shared session directory as writable, or
otherwise write `WRIGHT_SESSION_DIR`, can pre-place the temporary symlink and
truncate/replace any file writable by the server/client user. Both Rust and
Python variants were reproduced against outside sentinel files. `--workspace`
does not cover these writes.

**Required remediation:**

- Validate every actual output path, including all derived multi-sheet paths,
  before writing any of them.
- Handle dangling final-component symlinks explicitly and use no-follow or
  equivalent safe-open semantics; lexical checks alone are insufficient.
- Use a private, correctly owned session directory and random, exclusively
  created no-follow temporary files in both Rust and Python.
- Add hosted integration tests for dangling links, existing links, derived
  sheet paths, and session temporary links.

---

## 5. Add hard complexity limits and TCP backpressure

**Severity: High — one client can abort the entire engine and lose every
unsaved document in the process**

Memory-limit reproductions below demonstrate unbounded allocation or work;
larger input reaches the same failure on hosts with larger limits. Allocation
failure aborts the Rust process rather than returning a JSON-RPC error.

### 5.1 Expression parser/evaluator stack overflow

**Location:** `crates/core/src/expr.rs:44-58`, `:351-565`

Parentheses and unary operators recurse without a nesting limit. In addition,
left-associative operator chains create left-deep ASTs, and `eval_node`
recurses through them. Therefore a nesting-only check is insufficient.

Both of these aborted the release binary with stack overflow and exit `-6`:

- Approximately 100 KB containing 50,000 nested parentheses.
- Approximately 100 KB containing a flat 50,000-term addition.

A nesting limit plus a total AST node/complexity limit is required, together
with public-bus regression tests for nested and flat expressions.

### 5.2 Unbounded sphere/cylinder tessellation

**Locations:**

- `crates/core/src/exec/primitives.rs:24-50`
- `crates/core/src/geo.rs:74-191`

`segments` has only a lower bound. Sphere tessellation creates
`(segments-1)*segments` ring vertices, so memory and work grow quadratically;
cylinders perform unbounded linear allocation.

A 143-byte request with `segments:10000` aborted under a 128 MiB address-space
limit after attempting a 100,663,296-byte allocation. A separate repro with
`segments:100000000` also aborted during `ring_start` allocation.

Add a hard upper bound and return an ordinary invalid-parameters error instead
of attempting the allocation.

### 5.3 3MF ZIP metadata and decompression are unbounded

**Location:** `crates/core/src/mesh_import.rs:1105-1164`

`inflate` reserves the attacker-declared uncompressed size with no limit and
then uses unbounded `read_to_end`. Actual deflate expansion is also uncapped.

A 273-byte file whose central-directory uncompressed-size field was changed to
`0x40000000` aborted under a 256 MiB limit while attempting a 1,073,741,824-byte
allocation.

Do not trust the metadata hint for large reservations. Bound decompressed bytes
per entry and in total, and fail cleanly when exceeded.

### 5.4 Tiny 3MF component DAGs expand exponentially

**Location:** `crates/core/src/mesh_import.rs:835-880`

The depth and cycle checks do not limit repeated expansion of shared component
subtrees. Each component instance recursively duplicates all descendant
geometry.

A 2,430-byte stored ZIP used one triangle in object 1, then two references to
the previous object in each of objects 2 through 21. Building object 21 expands
to `2^20` triangles and aborted under a 128 MiB limit.

Cap expanded instances/triangles and use checked arithmetic before allocating
or appending transformed geometry.

### 5.5 Unbounded response channels let a non-reading TCP client exhaust memory

**Locations:**

- Response queue: `crates/server/src/main.rs:477-504`
- Broadcast queue: `crates/server/src/main.rs:331-335`

Each connection uses `mpsc::channel`, which is unbounded. Once a client stops
reading, the writer thread blocks on the socket while the read loop continues
executing pipelined requests and enqueueing arbitrarily large responses.

A client sent only 7,623 bytes—one reasonable sphere with `segments:150`
followed by 100 `get_scene` requests—and never read a response. Under a 128 MiB
limit, the server aborted with an allocation failure.

Use bounded queues with an explicit slow-client policy, such as disconnecting
lagging clients or applying controlled backpressure. Do not allow one blocked
connection to block every other client indefinitely.

**Required remediation across this section:**

- Return protocol errors for excessive complexity/size instead of panicking or
  aborting.
- Apply limits consistently to direct commands and file-based imports.
- Add process-level regression tests proving the engine survives hostile input
  and continues serving subsequent requests.

---

## Audit verification

The existing suites were run before reporting these bugs:

- **415 Rust tests passed** (`cargo test`).
- **68 Python tests passed** (`.venv/bin/python -m unittest discover -s python/tests`).
- `cargo build` succeeded.
- The repository working tree remained clean during the audit.

The green suites demonstrate coverage gaps: none of the repros above was
covered by an existing test.

## Remediation checklist

- [x] **1:** Concave OBJ triangulation and vertex-adjacent overlap validation.
- [x] **2:** Assembly cache identity, refresh edit preservation, and stable member identity.
- [x] **3:** Datum/suppression replay invariants and finite/representable export geometry.
- [x] **4:** Workspace write containment and safe session temporary files.
- [ ] **5:** Expression, tessellation, 3MF, and TCP resource bounds.
