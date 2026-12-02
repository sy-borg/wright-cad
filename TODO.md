# Cleanup backlog

Status after the first consolidation pass (hygiene, shared math, hash layer):
the items below are the remaining opportunities from the review. Keep the
determinism guarantees in `AGENTS.md` in mind: any change that touches
geometry, default appearance or export bytes may require regenerating the
committed example artifacts.

## Next, low risk

- [ ] **Reuse `new_sketch_entity` in `AddSketch`.** `crates/core/src/exec/sketch.rs`
      builds the same empty `Shape::Sketch` literal that
      `sketch_ops::new_sketch_entity` already owns. Use the helper so sketch
      creation has one implementation.
- [ ] **Consolidate assembly instance/connector plumbing.**
      `Document` has no `instance()` accessor, so `assembly.rs` and
      `assembly_solve.rs` repeat the unknown-instance error (14 copies) and the
      no-connector error (3 copies). Add `Document::instance()` and
      `Instance::connector()` / `Instance::connector_world()`, then share the
      common two-side mate validation between `assembly::mate` and
      `assembly_solve::register`.
- [ ] **Finish the `edges` → `vecmath` migration.** `crates/core/src/edges.rs:66`
      still re-exports `cross/dot/normalize/scale/sub` from `vecmath`, and seven
      core modules call them as `edges::dot` etc. Import from `vecmath`
      directly and delete the shim.
- [ ] **Share the Python plane normalizers.** `_mirror_plane_payload` and
      `_work_plane_payload` in `python/wright/client.py` are nearly identical.
      Give them one normalizer with flags for `None`, face and offset handling.
- [ ] **One Python version source.** The version is hardcoded in
      `Cargo.toml`, `python/pyproject.toml`, `client.py.__version__` and
      `mcp_server.SERVER_INFO`. At minimum make the MCP server import
      `client.__version__` instead of carrying its own string.
- [ ] **`primitives` fallback geometry hash.** The fingerprint now uses the
      shared FNV, but `primitives::simple_faces` still serializes welded
      vertices differently from `refs::topology` (`u32` bits vs `u64` bits).
      Consider sharing the exact-geometry hash too so an open-mesh fallback and
      a closed-mesh reference describe the same face identically.
- [ ] **Small math leftovers:** `validate::is_degenerate` duplicates the
      `Tri::degenerate` field; `pdf::number` and `drawing::number` differ only
      in precision; `aabb_overlap(&Tri)` has a single caller. Fold these only
      if the next change already touches those files.

## Medium refactors

- [ ] **Remove the remaining entity-creation boilerplate.** The “unwrap cached
      volume, count triangles, allocate id, insert `Entity`” block appears
      about 15 times in `crates/core/src/exec/`. A helper taking the shape,
      cached geometry, placement and color would remove roughly 100 lines and
      keep default color/name behaviour consistent.
- [ ] **Make `exec` exhaustive or self-checking.** `Command::meta()` is
      exhaustive, but `crates/core/src/exec.rs` has a `_ => "not a modeling
      command"` catch-all. A new modeling command compiles and then fails at
      runtime. Add a test that every `CommandClass::Modeling` tag is handled,
      or restructure the dispatch so omission is a compile error.
- [ ] **Default solid color is inconsistent.** Primitives/boolean paths use
      `[0.7, 0.72, 0.75, 1.0]`; extrude/features use `[0.72, 0.74, 0.78, 1.0]`.
      Decide whether that is intentional. If not, introduce
      `DEFAULT_SOLID_COLOR` / `DEFAULT_SKETCH_COLOR` constants and regenerate
      committed renders/drawings affected by the change.
- [ ] **Docs consistency test.** Every bus command currently appears in the
      README and in `mcp_server.EXECUTE_DESCRIPTION`, but nothing enforces it.
      Add a test (next to `python/tests/test_help.py`) that parses
      `Command::meta()` and checks both documents.

## Larger / optional

- [ ] **Split `crates/core/src/engine_tests.rs`** (8.5k lines) into an
      `engine_tests/` module tree by family (booleans, sketches, solids,
      assemblies, drawings, persistence, ...). The top-level `mod engine_tests;`
      does not need to change.
- [ ] **Split `crates/protocol/src/lib.rs`** (5.7k lines) into command, result
      and report modules with a re-export facade. Note:
      `python/tests/test_help.py` parses `CommandMeta` from that exact file, so
      it must be updated first or in the same change.
- [ ] **Split `crates/core/src/engine.rs`** (1.9k lines) by session-command
      family, mirroring `exec/`.
- [ ] **Split `crates/core/src/drawing_sheet.rs`** (2.7k lines) into views,
      dimensions/callouts and annotations/sheets. Be careful with byte-stable
      SVG/PDF output.
- [ ] **Box `CommandResult::Measured(MeasureReport)`.** Clippy's
      `large_enum_variant` notes the enum is at least 896 bytes; boxing the
      report is a size/API trade-off, not a correctness issue.

## Housekeeping decisions

- [ ] **Review unreferenced examples.** `examples/draw_snowman.py` is
      superseded by `draw_snowman_family.py` (README calls the latter “the
      living version”). `parametric_bracket.py`, `sketch_bracket.py` and
      `hello_wright.py` are also not linked from README/index. Keep them as
      standalone demos or move/remove them deliberately.
- [ ] **Do not “deduplicate” the viewer math.** `crates/viewer/src/cam.rs`
      deliberately depends only on `wright-protocol` and owns its own camera
      math; sharing `mat4` would couple the viewer to core.
- [ ] **Do not force one topology pass.** `render::display_edges`,
      `edges::sharp_edges` and `drawing_sheet::build_topo` each weld and pair
      edges for different outputs (sharp only, all manifold edges, hidden-line
      topology). A shared pass is possible but likely not worth the extra
      abstraction unless hidden-line performance becomes a problem.
