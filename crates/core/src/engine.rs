//! The engine: the session command surface above documents.
//!
//! [`Engine`] owns the open documents and the session-only state that is not
//! part of a document program (reference-image calibration). Command arms
//! here are the bus API; modeling commands are recorded and delegated to
//! [`Document`] / `exec`.

use std::collections::{BTreeMap, BTreeSet};

use wright_protocol::{
    Arrangement, Command, CommandResult, DocId, DocInfo, DrawingFormat, EntityId, IdChange,
    ReferenceImage, RenderPose, Scalar, PROTOCOL_VERSION, SERVER_NAME,
};

use crate::document::{Config, Document, Param, Shape};
use crate::{
    append_modeling, arrange_plans, assembly, assembly_solve, check_bounds,
    collect_drawing, compare, diff_documents, drawing_sheet, dxf, exec, execute_modeling,
    ensure_solid, expr, finish_curve_import, fmt_num, gltf, import2d, interchange,
    intersection_sources, mat4, measure, mesh_import, meshutil, obj, patch_program, pick, ply,
    primitives, print, read_snapshot, reference_checks, refresh_part_program, refs, render,
    resolve_work_plane, selected_solids, sketch_validation, solid_validation, step, stl,
    suggest_for_entity, surface_sources, svg, threemf, transform_mesh, union_bbox, validate,
    validate_param_meta, validate_positive, validate_print_angle, validation_totals,
    Error, Result,
};

/// The engine. Deterministic: identical command sequences produce
/// identical ids, meshes and results — safe to replay in tests.
#[derive(Debug, Default, Clone)]
pub struct Engine {
    pub(crate) docs: BTreeMap<DocId, Document>,
    pub(crate) next_doc: DocId,
    /// Reference-image scales bound with `set_calibration`. Session state:
    /// not part of a document program, not saved in `.wcad`, and dropped
    /// when the document closes.
    pub(crate) calibrations: BTreeMap<DocId, compare::Calibration>,
    /// Filesystem policy for command paths. Unrestricted locally; a hosted
    /// engine is confined to its project directory (see [`crate::Workspace`]).
    pub(crate) workspace: crate::Workspace,
}

impl Engine {
    pub fn new() -> Self {
        Self {
            docs: BTreeMap::new(),
            next_doc: 1,
            calibrations: BTreeMap::new(),
            workspace: crate::Workspace::unrestricted(),
        }
    }

    /// Confine this engine's file reads and writes to `workspace`.
    pub fn with_workspace(mut self, workspace: crate::Workspace) -> Self {
        self.workspace = workspace;
        self
    }

    /// The current filesystem policy.
    pub fn workspace(&self) -> &crate::Workspace {
        &self.workspace
    }

    fn doc(&self, id: DocId) -> Result<&Document> {
        self.docs.get(&id).ok_or(Error::UnknownDocument(id))
    }

    /// Test-only view of a document, for module tests that build drawing
    /// topology directly instead of going through the bus.
    #[cfg(test)]
    pub(crate) fn doc_for_test(&self, id: DocId) -> &Document {
        self.docs.get(&id).expect("test document exists")
    }

    pub(crate) fn doc_mut(&mut self, id: DocId) -> Result<&mut Document> {
        self.docs.get_mut(&id).ok_or(Error::UnknownDocument(id))
    }

    /// Borrow the document, or a scratch copy with `config` applied so an
    /// export can write one variant without disturbing the active one.
    fn doc_for_export(
        &self,
        doc: DocId,
        config: &Option<String>,
    ) -> Result<std::borrow::Cow<'_, Document>> {
        match config {
            None => Ok(std::borrow::Cow::Borrowed(self.doc(doc)?)),
            Some(name) => {
                let mut scratch = self.doc(doc)?.clone();
                scratch.apply_config_state(Some(name))?;
                Ok(std::borrow::Cow::Owned(scratch))
            },
        }
    }

    /// Execute one command and produce its result.
    ///
    /// Report results are post-processed at this boundary: lengths, areas and
    /// volumes are converted to the document's display unit and the report's
    /// `units` field is filled in. Document state, geometry and the program
    /// remain canonical millimeters.
    pub fn execute(&mut self, command: Command) -> Result<CommandResult> {
        let doc = command.doc();
        // `batch` expands into nested commands that bump their own target
        // documents; bumping again for the wrapper would create empty
        // revisions.
        let bump_revision =
            command.is_mutating() && !matches!(command, Command::Batch { .. });
        let mut result = self.execute_command(command)?;
        if bump_revision {
            if let Some(doc) = doc {
                if let Some(d) = self.docs.get_mut(&doc) {
                    d.bump_scene_revision();
                }
            }
        }
        if let Some(doc) = doc {
            if let Some(d) = self.docs.get(&doc) {
                crate::display::convert_result(&mut result, d.units());
            }
        }
        Ok(result)
    }

    fn execute_command(&mut self, command: Command) -> Result<CommandResult> {
        match &command {
            Command::Initialize => Ok(CommandResult::Initialized {
                protocol_version: PROTOCOL_VERSION,
                server: SERVER_NAME.to_string(),
                workspace_root: self
                    .workspace
                    .root()
                    .map(|root| root.to_string_lossy().into_owned()),
            }),

            Command::McpManifest => Ok(CommandResult::McpManifest {
                manifest: wright_protocol::mcp_manifest(),
            }),

            Command::ListDocuments => Ok(CommandResult::Documents {
                docs: self
                    .docs
                    .values()
                    .map(|d| DocInfo {
                        doc: d.id,
                        name: d.name.clone(),
                        entity_count: d.state.entities.len(),
                        units: d.units(),
                    })
                    .collect(),
            }),

            Command::ListMaterials => Ok(CommandResult::Materials {
                materials: print::material_presets(),
                currency: print::CURRENCY.to_string(),
            }),

            Command::CreateDocument { name, doc: wanted, units } => {
                let doc = match wanted {
                    Some(id) => {
                        if *id == 0 {
                            return Err(Error::Invalid(
                                "document ids start at 1 (hint: omit `doc` to allocate the next id)".into(),
                            ));
                        }
                        if self.docs.contains_key(id) {
                            return Err(Error::Invalid(format!(
                                "document {id} already exists (hint: list_documents shows allocated ids, or omit `doc` to allocate the next one)"
                            )));
                        }
                        // Keep automatic allocation clear of explicit ids.
                        self.next_doc = self.next_doc.max(*id + 1);
                        *id
                    },
                    None => {
                        let id = self.next_doc;
                        self.next_doc += 1;
                        id
                    },
                };
                let mut document = Document::new(doc, name.clone());
                if let Some(unit) = units {
                    document.state.units = *unit;
                }
                self.docs.insert(doc, document);
                Ok(CommandResult::DocumentCreated { doc })
            },

            Command::CloseDocument { doc } => {
                self.docs.remove(doc).ok_or(Error::UnknownDocument(*doc))?;
                self.calibrations.remove(doc);
                Ok(CommandResult::Closed { doc: *doc })
            },

            Command::ClearDocument { doc } => {
                {
                    let d = self.doc_mut(*doc)?;
                    d.checkpoint();
                    d.clear();
                }
                self.calibrations.remove(doc);
                Ok(CommandResult::Cleared { doc: *doc })
            },

            Command::SetUnits { doc, units } => {
                let d = self.doc_mut(*doc)?;
                d.checkpoint();
                d.state.units = *units;
                Ok(CommandResult::UnitsSet { doc: *doc, units: *units })
            },

            Command::GetUnits { doc } => {
                let d = self.doc(*doc)?;
                Ok(CommandResult::Units { doc: *doc, units: d.units() })
            },

            // --- mesh import: parse now, record the baked triangles -----
            Command::ImportMesh {
                doc,
                path,
                name,
                scale,
                format,
                smooth_angle_deg,
                color,
            } => {
                // Fail on a bad document before touching the filesystem.
                self.doc(*doc)?;
                let scale = scale.unwrap_or(1.0);
                let source = self.workspace.read(path)?;
                let imported = mesh_import::import_file(&source, *format, scale)?;
                let entity_name = name
                    .clone()
                    .filter(|n| !n.trim().is_empty())
                    .unwrap_or(imported.name);
                let add = Command::AddMesh {
                    doc: *doc,
                    name: entity_name.clone(),
                    positions: imported.positions,
                    indices: imported.indices,
                    smooth_angle_deg: *smooth_angle_deg,
                    color: *color,
                };
                match self.execute(add)? {
                    CommandResult::EntityCreated { entity, .. } => {
                        let resolved = std::fs::canonicalize(&source)
                            .map(|p| p.to_string_lossy().into_owned())
                            .unwrap_or_else(|_| source.clone());
                        Ok(CommandResult::MeshImported {
                            doc: *doc,
                            entity,
                            name: entity_name,
                            format: imported.format,
                            path: resolved,
                            bytes: imported.bytes,
                            vertices: imported.vertices,
                            triangles: imported.triangles,
                            dropped: imported.dropped,
                        })
                    },
                    other => Err(Error::Document(format!(
                        "mesh import produced an unexpected result: {other:?}"
                    ))),
                }
            },

            // --- 2D import: parse now, record the baked sketch -------------
            Command::ImportDxf { doc, path, name, plane, scale, auto_constraints } => {
                self.doc(*doc)?;
                let source = self.workspace.read(path)?;
                let imported = import2d::import_dxf(&source, scale.unwrap_or(1.0))?;
                finish_curve_import(
                    self,
                    *doc,
                    imported,
                    DrawingFormat::Dxf,
                    &source,
                    name.clone(),
                    plane.clone(),
                    auto_constraints.unwrap_or(true),
                )
            },

            Command::ImportSvg { doc, path, name, plane, scale, auto_constraints } => {
                self.doc(*doc)?;
                let source = self.workspace.read(path)?;
                let imported = import2d::import_svg(&source, scale.unwrap_or(1.0))?;
                finish_curve_import(
                    self,
                    *doc,
                    imported,
                    DrawingFormat::Svg,
                    &source,
                    name.clone(),
                    plane.clone(),
                    auto_constraints.unwrap_or(true),
                )
            },

            // --- parts: snapshot now, record the embedded definition --------
            Command::ImportPart { doc, name, path, from } => {
                self.doc(*doc)?;
                let snapshot = match (path, from) {
                    (Some(path), None) => read_snapshot(&self.workspace.read(path)?)?,
                    (None, Some(source)) => {
                        let source_doc = self.doc(*source)?;
                        source_doc.snapshot(None)
                    }
                    (Some(_), Some(_)) => {
                        return Err(Error::Invalid(
                            "import_part takes either `path` or `from`, not both (hint: use \
                             `from` for an open document, `path` for a saved .wcad)"
                                .into(),
                        ))
                    }
                    (None, None) => {
                        return Err(Error::Invalid(
                            "import_part needs a source: `path` to a .wcad file or `from` an \
                             open document id"
                                .into(),
                        ))
                    }
                };
                let part_name = name
                    .clone()
                    .filter(|n| !n.trim().is_empty())
                    .unwrap_or_else(|| snapshot.name.clone());
                let bytes = serde_json::to_vec(&snapshot).map(|v| v.len()).unwrap_or(0);
                let add = Command::AddPart {
                    doc: *doc,
                    name: part_name.clone(),
                    part: snapshot,
                };
                let (solids, parameters, description) = match self.execute(add)? {
                    CommandResult::PartDefined { solids, parameters, .. } => {
                        let description = self
                            .doc(*doc)?
                            .parts()
                            .get(&part_name)
                            .map(|p| p.description.clone())
                            .unwrap_or_default();
                        (solids, parameters, description)
                    }
                    other => {
                        return Err(Error::Invalid(format!(
                            "part import produced an unexpected result: {other:?}"
                        )))
                    }
                };
                Ok(CommandResult::PartImported {
                    doc: *doc,
                    name: part_name,
                    description,
                    solids,
                    parameters,
                    bytes,
                })
            },

            // --- part refresh: read the new source, record a replace step ----
            Command::RefreshPart { doc, name, path, from } => {
                self.doc(*doc)?;
                let snapshot = match (path, from) {
                    (Some(path), None) => read_snapshot(&self.workspace.read(path)?)?,
                    (None, Some(source)) => self.doc(*source)?.snapshot(None),
                    (Some(_), Some(_)) => {
                        return Err(Error::Invalid(
                            "refresh_part takes either `path` or `from`, not both (hint: use \
                             `from` for an open document, `path` for a saved .wcad)"
                                .into(),
                        ))
                    },
                    (None, None) => {
                        return Err(Error::Invalid(
                            "refresh_part needs a source: `path` to a .wcad file or `from` an \
                             open document id"
                                .into(),
                        ))
                    },
                };
                let d = self.doc_mut(*doc)?;
                refresh_part_program(d, name, snapshot)
            },

            // Fillet/chamfer dry run: resolve and preview without recording,
            // checkpointing or touching the entity (their meta class is
            // Query when dry_run is set, so the modeling arm below skips them).
            Command::Fillet { doc, dry_run: true, .. }
            | Command::Chamfer { doc, dry_run: true, .. } => {
                let d = self.doc_mut(*doc)?;
                exec(d, &command)
            },

            // --- modeling: record into the program, then execute --------
            // The class lives on `Command`, so this group cannot drift from
            // `doc()` or from the program bookkeeping.
            _ if command.is_modeling() => {
                let doc = command.doc().expect("modeling commands always carry a doc");
                let d = self.doc_mut(doc)?;
                execute_modeling(d, &command)
            },

            // --- parameters: change value, replay the program -----------
            Command::SetParameter {
                doc,
                name,
                value,
                description,
                min,
                max,
                step,
                unit,
                derived,
            } => {
                let d = self.doc_mut(*doc)?;
                let existing = d.state.base_params.get(name).cloned();
                let active = d.state.active_config.clone();
                if active.is_some() && existing.is_none() {
                    return Err(Error::Invalid(format!(
                        "configuration '{}' cannot define a new parameter '{name}' (hint: return \
                         to the base configuration with apply_config, define the parameter, then \
                         override it in the variant)",
                        active.unwrap()
                    )));
                }
                if existing.as_ref().is_some_and(Param::is_derived) && !*derived {
                    return Err(Error::Invalid(format!(
                        "parameter '{name}' is derived and read-only (hint: pass derived:true with \
                         a new expression to change its definition, or set the parameters it \
                         reads)"
                    )));
                }
                if *derived && !matches!(value, Scalar::Expression(_)) {
                    return Err(Error::Invalid(format!(
                        "derived parameter '{name}' needs an expression (hint: \
                         set_parameter(derived:true, value:\"wall*2\")), not a plain number"
                    )));
                }
                if *derived {
                    if let Some(config) = d
                        .state
                        .configs
                        .iter()
                        .find(|(_, config)| config.overrides.contains_key(name))
                        .map(|(name, _)| name.clone())
                    {
                        return Err(Error::Invalid(format!(
                            "configuration '{config}' overrides '{name}' (hint: remove that \
                             override before making the parameter derived)"
                        )));
                    }
                }
                // A knob turn must not erase the label or the range: omitted
                // metadata keeps the existing values.
                let description = description
                    .clone()
                    .or_else(|| existing.as_ref().and_then(|p| p.description.clone()));
                let min = min.or(existing.as_ref().and_then(|p| p.min));
                let max = max.or(existing.as_ref().and_then(|p| p.max));
                let step = step.or(existing.as_ref().and_then(|p| p.step));
                let unit = unit.clone().or_else(|| existing.as_ref().and_then(|p| p.unit.clone()));
                validate_param_meta(name, min, max, step)?;
                if let Scalar::Expression(expression) = value {
                    let deps = expr::dependencies(expression).map_err(Error::Invalid)?;
                    if deps.contains(name) {
                        return Err(Error::Invalid(format!(
                            "parameter '{name}' cannot reference itself in its expression \
                             (hint: use another parameter or make it derived from a different \
                             value)"
                        )));
                    }
                }
                let plain_value = if !*derived && active.is_none() {
                    // The value may reference other parameters, but not
                    // itself. Resolve against the base table before touching
                    // any state.
                    let mut without_self = d.state.base_params.clone();
                    without_self.remove(name);
                    Some(match value {
                        Scalar::Number(v) => *v,
                        Scalar::Expression(e) => {
                            expr::eval(e, &without_self).map_err(Error::Invalid)?
                        },
                    })
                } else {
                    None
                };
                d.checkpoint();
                let mut param = existing.unwrap_or_else(|| Param::plain(0.0, None));
                param.description = description;
                param.min = min;
                param.max = max;
                param.step = step;
                param.unit = unit;
                let mut resolved = 0.0;
                if *derived {
                    let Scalar::Expression(expression) = value else { unreachable!() };
                    param.expression = Some(expression.clone());
                    // The value is filled in by recompute_derived below.
                } else if active.is_none() {
                    resolved = plain_value.expect("resolved before the checkpoint");
                    param.expression = None;
                    param.value = resolved;
                } else {
                    // A variant owns its value: keep the base value intact so
                    // returning to the base cannot inherit a variant tweak.
                    param.expression = None;
                }
                {
                    let mut base = d.state.base_params.clone();
                    base.insert(name.clone(), param);
                    if let Err(e) = Document::recompute_derived(&mut base) {
                        d.rollback();
                        return Err(e);
                    }
                    let p = base.get(name).expect("inserted above");
                    if let Err(e) = check_bounds(name, p.value, p) {
                        d.rollback();
                        return Err(e);
                    }
                    d.state.base_params = base;
                }
                if let Some(config_name) = &active {
                    if !*derived {
                        // Tweak the variant, not the base, so switching
                        // configurations cannot compound.
                        d.state
                            .configs
                            .get_mut(config_name)
                            .expect("active config exists")
                            .overrides
                            .insert(name.clone(), value.clone());
                    }
                }
                let active = d.state.active_config.clone();
                let (params, suppressed) = match d.resolve_config(active.as_deref()) {
                    Ok(v) => v,
                    Err(e) => {
                        d.rollback();
                        return Err(e);
                    },
                };
                d.state.params = params;
                d.state.suppressed = suppressed;
                match d.replay_with_report() {
                    Ok(report) => {
                        let references_drifted = reference_checks(d)
                            .iter()
                            .filter(|check| check.status == "drift")
                            .count();
                        Ok(CommandResult::ParameterSet {
                            doc: *doc,
                            name: name.clone(),
                            value: d
                                .state
                                .params
                                .get(name)
                                .map(|p| p.value)
                                .unwrap_or(resolved),
                            rebuilt: d.cache.rebuilt,
                            reused: d.cache.reused,
                            steps: d.state.program.len(),
                            references_drifted,
                            renumbered: report.renumbered,
                            created: report.created,
                            removed: report.removed,
                        })
                    },
                    Err(e) => {
                        d.rollback();
                        Err(e)
                    },
                }
            },

            Command::RemoveParameter { doc, name } => {
                let d = self.doc_mut(*doc)?;
                d.checkpoint();
                d.state.base_params.remove(name);
                for config in d.state.configs.values_mut() {
                    config.overrides.remove(name);
                }
                // A configuration expression may still read the removed
                // parameter; fail now rather than when that variant is next
                // applied.
                for config_name in d.state.configs.keys().cloned().collect::<Vec<_>>() {
                    if let Err(e) = d.resolve_config(Some(&config_name)) {
                        d.rollback();
                        return Err(Error::Invalid(format!(
                            "cannot remove parameter '{name}': configuration '{config_name}' \
                             still needs it ({e})"
                        )));
                    }
                }
                let active = d.state.active_config.clone();
                let (params, suppressed) = match d.resolve_config(active.as_deref()) {
                    Ok(v) => v,
                    Err(e) => {
                        d.rollback();
                        return Err(e);
                    },
                };
                d.state.params = params;
                d.state.suppressed = suppressed;
                match d.replay() {
                    Ok(()) => Ok(CommandResult::ParameterRemoved { doc: *doc, name: name.clone() }),
                    Err(e) => {
                        d.rollback();
                        Err(e)
                    },
                }
            },

            Command::GetParameters { doc } => {
                let d = self.doc(*doc)?;
                Ok(CommandResult::Parameters { doc: *doc, params: d.param_infos() })
            },

            Command::SetConfig { doc, name, description, overrides, suppressed } => {
                let d = self.doc_mut(*doc)?;
                if name.trim().is_empty() {
                    return Err(Error::Invalid("configuration name must not be empty".into()));
                }
                for (param_name, _) in overrides {
                    let Some(p) = d.state.base_params.get(param_name) else {
                        return Err(Error::Invalid(format!(
                            "configuration '{name}' overrides unknown parameter '{param_name}' \
                             (hint: set_parameter defines parameters on the base first)"
                        )));
                    };
                    if p.is_derived() {
                        return Err(Error::Invalid(format!(
                            "configuration '{name}' cannot override derived parameter \
                             '{param_name}' (hint: derived values are read-only; override the \
                             parameters they read)"
                        )));
                    }
                }
                for step in suppressed {
                    if *step >= d.state.program.len() {
                        return Err(Error::Invalid(format!(
                            "configuration '{name}' suppresses program step {step}, but the \
                             program has {} steps (0..{}; hint: get_program lists the current \
                             steps)",
                            d.state.program.len(),
                            d.state.program.len()
                        )));
                    }
                }
                d.checkpoint();
                let previous_description = d
                    .state
                    .configs
                    .get(name)
                    .and_then(|config| config.description.clone());
                d.state.configs.insert(
                    name.clone(),
                    Config {
                        description: description.clone().or(previous_description),
                        overrides: overrides.clone(),
                        suppressed: suppressed.clone(),
                    },
                );
                let active = d.state.active_config.clone();
                // Validate the definition immediately, even when it is not
                // the active row.
                if let Err(e) = d.resolve_config(Some(name)) {
                    d.rollback();
                    return Err(e);
                }
                if active.as_deref() == Some(name.as_str()) {
                    if let Err(e) = d.apply_config_state(Some(name)) {
                        d.rollback();
                        return Err(e);
                    }
                }
                Ok(CommandResult::ConfigSet {
                    doc: *doc,
                    name: name.clone(),
                    active: active.as_deref() == Some(name.as_str()),
                    overrides: overrides.len(),
                    suppressed: suppressed.len(),
                })
            },

            Command::RemoveConfig { doc, name } => {
                let d = self.doc_mut(*doc)?;
                if !d.state.configs.contains_key(name) {
                    let valid: Vec<&str> =
                        d.state.configs.keys().map(String::as_str).collect();
                    return Err(Error::Invalid(format!(
                        "no configuration '{name}' (defined: {})",
                        if valid.is_empty() { "none".to_string() } else { valid.join(", ") }
                    )));
                }
                d.checkpoint();
                let was_active = d.state.active_config.as_deref() == Some(name.as_str());
                d.state.configs.remove(name);
                if was_active {
                    if let Err(e) = d.apply_config_state(None) {
                        d.rollback();
                        return Err(e);
                    }
                }
                Ok(CommandResult::ConfigRemoved { doc: *doc, name: name.clone() })
            },

            Command::ApplyConfig { doc, name } => {
                let d = self.doc_mut(*doc)?;
                d.checkpoint();
                match d
                    .install_config_state(name.as_deref())
                    .and_then(|()| d.replay_with_report())
                {
                    Ok(report) => Ok(CommandResult::ConfigApplied {
                        doc: *doc,
                        config: name.clone(),
                        params: d.param_infos(),
                        suppressed: d.state.suppressed.iter().copied().collect(),
                        rebuilt: d.cache.rebuilt,
                        reused: d.cache.reused,
                        steps: d.state.program.len(),
                        renumbered: report.renumbered,
                        created: report.created,
                        removed: report.removed,
                    }),
                    Err(e) => {
                        d.rollback();
                        Err(e)
                    },
                }
            },

            Command::GetConfigs { doc } => {
                let d = self.doc(*doc)?;
                Ok(CommandResult::Configs {
                    doc: *doc,
                    active: d.state.active_config.clone(),
                    configs: d.config_infos()?,
                    parameters: d
                        .state
                        .base_params
                        .iter()
                        .map(|(name, p)| Document::param_info(name, p))
                        .collect(),
                    suppressed: d.state.base_suppressed.iter().copied().collect(),
                })
            },

            Command::DiffConfigs { doc, a, b } => {
                let d = self.doc(*doc)?;
                let (params_a, suppressed_a) = d.resolve_config(a.as_deref())?;
                let (params_b, suppressed_b) = d.resolve_config(Some(b))?;
                let names: BTreeSet<&String> =
                    params_a.keys().chain(params_b.keys()).collect();
                let mut parameters = Vec::new();
                for name in names {
                    let va = params_a.get(name).map(|p| p.value);
                    let vb = params_b.get(name).map(|p| p.value);
                    if va != vb {
                        parameters.push(wright_protocol::ConfigParameterDiff {
                            name: name.clone(),
                            a: va,
                            b: vb,
                            derived: params_a
                                .get(name)
                                .or_else(|| params_b.get(name))
                                .is_some_and(Param::is_derived),
                        });
                    }
                }
                let only = |left: &BTreeSet<usize>, right: &BTreeSet<usize>| {
                    left.difference(right).copied().collect::<Vec<_>>()
                };
                Ok(CommandResult::ConfigCompared(wright_protocol::ConfigDiff {
                    a: a.clone().unwrap_or_else(|| "base".into()),
                    b: b.clone(),
                    parameters,
                    suppressed_only_a: only(&suppressed_a, &suppressed_b),
                    suppressed_only_b: only(&suppressed_b, &suppressed_a),
                }))
            },

            Command::SetDatum { doc, name, description, datum } => {
                let d = self.doc_mut(*doc)?;
                if name.trim().is_empty() {
                    return Err(Error::Invalid("datum name must not be empty".into()));
                }
                d.checkpoint();
                let kind_name = Document::datum_kind_name(datum);
                let description = description.clone().or_else(|| {
                    d.state.datums.get(name).and_then(|datum| datum.description.clone())
                });
                d.state.datums.insert(
                    name.clone(),
                    wright_protocol::Datum { kind: datum.clone(), description },
                );
                // Resolve once now so a typo in an expression or a degenerate
                // normal fails at definition time, not on the next replay.
                let checked = match datum {
                    wright_protocol::DatumKind::Plane { .. } => {
                        d.resolve_datum_frame(name).map(|_| ())
                    },
                    _ => d.resolve_datum_reference(name).map(|_| ()),
                };
                if let Err(e) = checked {
                    d.rollback();
                    return Err(e);
                }
                // Named datums are geometry inputs for sketches, sections,
                // mirrors and mates. Replay so dependents move with the
                // updated definition and the live scene matches a reopened
                // document; roll back the datum change if replay fails.
                if let Err(e) = d.replay() {
                    d.rollback();
                    return Err(e);
                }
                Ok(CommandResult::DatumSet {
                    doc: *doc,
                    name: name.clone(),
                    kind: kind_name.to_string(),
                })
            },

            Command::RemoveDatum { doc, name } => {
                let d = self.doc_mut(*doc)?;
                if !d.state.datums.contains_key(name) {
                    let valid: Vec<&str> = d.state.datums.keys().map(String::as_str).collect();
                    return Err(Error::Invalid(format!(
                        "no datum '{name}' (defined: {})",
                        if valid.is_empty() { "none".to_string() } else { valid.join(", ") }
                    )));
                }
                d.checkpoint();
                d.state.datums.remove(name);
                // Fail and restore the datum if any program step still needs
                // it; otherwise replay so dependents update and the live
                // scene matches a reopened document.
                if let Err(e) = d.replay() {
                    d.rollback();
                    return Err(e);
                }
                Ok(CommandResult::DatumRemoved { doc: *doc, name: name.clone() })
            },

            Command::GetDatums { doc } => {
                let d = self.doc(*doc)?;
                Ok(CommandResult::Datums { doc: *doc, datums: d.datum_infos()? })
            },

            Command::Undo { doc } => {
                let d = self.doc_mut(*doc)?;
                let snap = d.undo_stack.pop().ok_or(Error::NothingToUndo(*doc))?;
                d.redo_stack.push(std::mem::replace(&mut d.state, snap));
                Ok(CommandResult::Undone { doc: *doc })
            },

            Command::Redo { doc } => {
                let d = self.doc_mut(*doc)?;
                let snap = d.redo_stack.pop().ok_or(Error::NothingToRedo(*doc))?;
                d.undo_stack.push(std::mem::replace(&mut d.state, snap));
                Ok(CommandResult::Redone { doc: *doc })
            },

            Command::GetScene { doc, include_meshes, include_hidden, since } => {
                let d = self.doc(*doc)?;
                let hidden = d.hidden_entities();
                let revision = d.scene_revision();
                let current = d.scene_fingerprints(&hidden);
                let previous = since.and_then(|at| {
                    d.scene_history.get(&(at, *include_hidden)).cloned()
                });
                let mut removed = Vec::new();
                let mut entities = Vec::new();
                let delta = previous.is_some();
                match previous {
                    Some(previous) => {
                        for (id, entry) in &current {
                            let projected = *include_hidden || !entry.hidden;
                            if !projected {
                                continue;
                            }
                            let changed = previous.get(id).is_none_or(|old| {
                                old.hidden != entry.hidden
                                    || old.signature != entry.signature
                            });
                            if changed {
                                let entity = &d.state.entities[id];
                                entities.push(entity.snapshot_projected(
                                    hidden.contains(id),
                                    *include_meshes,
                                ));
                            }
                        }
                        for id in previous.keys() {
                            let still_projected = current
                                .get(id)
                                .is_some_and(|entry| *include_hidden || !entry.hidden);
                            if !still_projected {
                                removed.push(*id);
                            }
                        }
                        removed.sort_unstable();
                    },
                    None => {
                        entities = d
                            .state
                            .entities
                            .values()
                            .filter(|e| *include_hidden || !hidden.contains(&e.id))
                            .map(|e| {
                                e.snapshot_projected(hidden.contains(&e.id), *include_meshes)
                            })
                            .collect();
                    },
                }
                let units = d.units();
                let remembered: BTreeMap<EntityId, crate::document::SceneEntry> = current
                    .into_iter()
                    .filter(|(_, entry)| *include_hidden || !entry.hidden)
                    .collect();
                let d = self.doc_mut(*doc)?;
                d.remember_scene(revision, *include_hidden, remembered);
                Ok(CommandResult::Scene {
                    doc: *doc,
                    entities,
                    units,
                    revision: Some(revision),
                    delta,
                    removed,
                })
            },

            Command::BillOfMaterials { doc } => {
                let d = self.doc(*doc)?;
                let (rows, assembly) = assembly::bill_of_materials(d);
                let total_volume = rows.iter().map(|r| r.volume).sum();
                let total_surface_area = rows.iter().map(|r| r.surface_area).sum();
                let total_mass_g = rows.iter().map(|r| r.mass_g).sum();
                let total_cost = rows.iter().map(|r| r.cost).sum();
                Ok(CommandResult::Bom {
                    doc: *doc,
                    units: d.units(),
                    rows,
                    total_volume,
                    total_surface_area,
                    total_mass_g,
                    total_cost,
                    currency: print::CURRENCY.to_string(),
                    assembly,
                })
            },

            Command::GetMates { doc } => {
                let d = self.doc(*doc)?;
                assembly_solve::report(d, *doc)
            },

            Command::CheckInterference { doc, instances, entities, tolerance } => {
                let d = self.doc(*doc)?;
                assembly::check_interference(
                    d,
                    *doc,
                    instances.as_deref(),
                    entities.as_deref(),
                    *tolerance,
                )
            },

            Command::ExportDrawing {
                doc,
                path,
                format,
                views,
                scale,
                hidden_lines,
                dimensions,
                balloons,
                bom,
                title,
                annotations,
                revisions,
                sheets,
                config,
            } => {
                let d = self.doc_for_export(*doc, config)?;
                drawing_sheet::export(
                    &self.workspace,
                    &d,
                    *doc,
                    path,
                    *format,
                    drawing_sheet::SheetOptions {
                        title: title.as_deref(),
                        views: views.as_deref(),
                        scale: *scale,
                        hidden_lines: *hidden_lines,
                        dimensions: *dimensions,
                        balloons: *balloons,
                        bom: *bom,
                        annotations: annotations.as_deref().unwrap_or(&[]),
                        revisions: revisions.as_deref().unwrap_or(&[]),
                    },
                    sheets.as_deref(),
                )
            },

            Command::Pick { doc, ray, tolerance } => {
                let d = self.doc(*doc)?;
                let hidden = d.hidden_entities();
                let hit = pick::pick(&d.state.entities, &hidden, ray, *tolerance)?;
                Ok(CommandResult::Picked { doc: *doc, hit })
            },

            Command::Faces { doc, entity } => {
                let d = self.doc(*doc)?;
                let e = d.state.entities.get(entity).ok_or(Error::UnknownEntity { doc: *doc, entity: *entity })?;
                ensure_solid(e, "faces")?;
                let world = transform_mesh(&e.mesh, &e.transform());
                let topology = refs::topology(&world, *entity, 30.0)?;
                Ok(CommandResult::FacesResolved {
                    doc: *doc,
                    units: d.units(),
                    entity: *entity,
                    name: e.name.clone(),
                    faces: refs::face_groups(&topology),
                })
            },

            Command::Edges { doc, entity, min_angle_deg } => {
                let d = self.doc(*doc)?;
                let e = d.state.entities.get(entity).ok_or(Error::UnknownEntity { doc: *doc, entity: *entity })?;
                ensure_solid(e, "edges")?;
                let min_angle = min_angle_deg.unwrap_or(30.0);
                if !(min_angle > 0.0 && min_angle < 180.0) {
                    return Err(Error::Invalid(
                        "min_angle_deg must be in (0, 180) (hint: omit it for 30°)"
                            .into(),
                    ));
                }
                let world = transform_mesh(&e.mesh, &e.transform());
                let topology = refs::topology(&world, *entity, min_angle)?;
                Ok(CommandResult::EdgesResolved {
                    doc: *doc,
                    units: d.units(),
                    entity: *entity,
                    name: e.name.clone(),
                    min_angle_deg: min_angle,
                    edges: refs::edge_groups(&topology),
                })
            },

            Command::Primitives { doc, entity } => {
                let d = self.doc(*doc)?;
                let e = d
                    .state.entities
                    .get(entity)
                    .ok_or(Error::UnknownEntity { doc: *doc, entity: *entity })?;
                ensure_solid(e, "primitives")?;
                let world = transform_mesh(&e.mesh, &e.transform());
                let report = primitives::primitives(&world, *entity)?;
                Ok(CommandResult::Primitives {
                    doc: *doc,
                    units: d.units(),
                    entity: *entity,
                    name: e.name.clone(),
                    planar_faces: report.planar_faces,
                    cylinders: report.cylinders,
                    holes: report.holes,
                })
            },

            Command::Validate {
                doc,
                entities,
                min_wall_mm,
                overhang_angle_deg,
                layer_height_mm,
                min_feature_mm,
                bridge_angle_deg,
            } => {
                if let Some(threshold) = min_wall_mm {
                    if !threshold.is_finite() || *threshold <= 0.0 {
                        return Err(Error::Invalid(
                            "min_wall_mm must be a finite value > 0 (hint: omit it to report the \
                             estimate without a pass/fail threshold)"
                                .into(),
                        ));
                    }
                }
                let settings = print::Settings {
                    overhang_angle_deg: validate_print_angle(
                        "overhang_angle_deg",
                        *overhang_angle_deg,
                        print::DEFAULT_OVERHANG_DEG,
                    )?,
                    bridge_angle_deg: validate_print_angle(
                        "bridge_angle_deg",
                        *bridge_angle_deg,
                        print::DEFAULT_BRIDGE_DEG,
                    )?,
                    layer_height_mm: validate_positive(
                        "layer_height_mm",
                        *layer_height_mm,
                        print::DEFAULT_LAYER_MM,
                    )?,
                    min_feature_mm: *min_feature_mm,
                };
                if let Some(t) = min_feature_mm {
                    if !t.is_finite() || *t <= 0.0 {
                        return Err(Error::Invalid(
                            "min_feature_mm must be a finite value > 0 (hint: omit it to report \
                             the estimate without a pass/fail threshold)"
                                .into(),
                        ));
                    }
                }
                let print_requested = overhang_angle_deg.is_some()
                    || layer_height_mm.is_some()
                    || min_feature_mm.is_some()
                    || bridge_angle_deg.is_some();
                let d = self.doc(*doc)?;
                let hidden = d.hidden_entities();
                let (ids, skipped_hidden): (Vec<EntityId>, usize) = match entities {
                    Some(ids) => (ids.clone(), 0),
                    None => (
                        d.state
                            .entities
                            .keys()
                            .filter(|id| !hidden.contains(id))
                            .copied()
                            .collect(),
                        hidden
                            .iter()
                            .filter(|id| d.state.entities.contains_key(id))
                            .count(),
                    ),
                };
                let mut solids = Vec::new();
                let mut sketches = Vec::new();
                let mut warnings = Vec::new();
                for id in ids {
                    let e = d.state.entities.get(&id).ok_or(Error::UnknownEntity { doc: *doc, entity: id })?;
                    if matches!(e.shape, Shape::Sketch { .. }) {
                        let report = sketch_validation(e);
                        if !report.solved {
                            warnings.push(format!(
                                "sketch {} '{}': solver reports residual {:.3e} (hint: inspect \
                                 its constraints with get_scene)",
                                report.entity, report.name, report.residual
                            ));
                        }
                        if report.profile_error.is_some() {
                            warnings.push(format!(
                                "sketch {} '{}': {}",
                                report.entity,
                                report.name,
                                report.profile_error.as_deref().unwrap_or_default()
                            ));
                        }
                        sketches.push(report);
                    } else {
                        let report = solid_validation(e, *min_wall_mm, &settings);
                        let mut attach_sources: Option<Vec<validate::SurfaceSource>> = None;
                        if !report.watertight {
                            warnings.push(format!(
                                "solid {} '{}' is not watertight ({} open, {} non-manifold \
                                 edge(s); hint: a closed solid has exactly two triangles per edge)",
                                report.entity,
                                report.name,
                                report.open_edges,
                                report.non_manifold_edges
                            ));
                        }
                        if report.self_intersections > 0 {
                            let detail = match &e.shape {
                                Shape::Boolean { entities, .. } => {
                                    let sources = intersection_sources(d, entities);
                                    format!(
                                        "; {}",
                                        validate::describe_self_intersections(
                                            &report.self_intersection_points,
                                            &sources
                                        )
                                    )
                                }
                                _ => report
                                    .self_intersection_points
                                    .first()
                                    .map(|p| {
                                        format!(
                                            "; the first is near ({:.2}, {:.2}, {:.2})",
                                            p[0], p[1], p[2]
                                        )
                                    })
                                    .unwrap_or_default(),
                            };
                            warnings.push(format!(
                                "solid {} '{}' self-intersects in {} triangle pair(s){} (hint: the \
                                 surfaces cross; boolean the overlapping pieces instead of \
                                 leaving them in one mesh)",
                                report.entity,
                                report.name,
                                report.self_intersections,
                                detail
                            ));
                        }
                        if report.degenerate_tris > 0 && matches!(e.shape, Shape::Boolean { .. }) {
                            warnings.push(format!(
                                "solid {} '{}' has {}",
                                report.entity,
                                report.name,
                                validate::describe_degenerate_triangles(report.degenerate_tris)
                            ));
                        }
                        if report.volume <= 0.0 {
                            warnings.push(format!(
                                "solid {} '{}' has non-positive signed volume ({:.3} mm^3; hint: \
                                 the winding is inward)",
                                report.entity, report.name, report.volume
                            ));
                        }
                        if report.thin {
                            let mut where_at = report
                                .min_wall_at
                                .map(|p| format!("({:.2}, {:.2}, {:.2})", p[0], p[1], p[2]))
                                .unwrap_or_else(|| "an unsampled location".into());
                            if let Some(p) = report.min_wall_at {
                                let sources = attach_sources
                                    .get_or_insert_with(|| surface_sources(d, id));
                                if let Some(near) = validate::describe_nearest_surface(p, sources) {
                                    where_at.push_str(&format!("; {near}"));
                                }
                            }
                            warnings.push(format!(
                                "solid {} '{}' is thinner than {} mm (estimated wall {:.3} mm \
                                 near {}; hint: thicken that feature or lower min_wall_mm)",
                                report.entity,
                                report.name,
                                min_wall_mm.unwrap_or(0.0),
                                report.min_wall.unwrap_or(0.0),
                                where_at
                            ));
                        } else if min_wall_mm.is_some() && report.min_wall.is_none() && report.watertight {
                            warnings.push(format!(
                                "solid {} '{}': no wall estimate (the sampled inward rays found \
                                 no opposite surface; hint: the mesh may be too coarse or \
                                 disconnected)",
                                report.entity, report.name
                            ));
                        }
                        if print_requested {
                            let p = &report.print;
                            if p.overhang_area > 0.0 {
                                let mut regions = String::new();
                                for (index, region) in p.overhang_regions.iter().enumerate() {
                                    let mut part = format!(
                                        "region {}: {:.2} mm^2 near ({:.2}, {:.2}, {:.2})",
                                        index + 1,
                                        region.area,
                                        region.at[0],
                                        region.at[1],
                                        region.at[2]
                                    );
                                    let sources = attach_sources
                                        .get_or_insert_with(|| surface_sources(d, id));
                                    if let Some(near) =
                                        validate::describe_nearest_surface(region.at, sources)
                                    {
                                        part.push_str(&format!("; {near}"));
                                    }
                                    if !regions.is_empty() {
                                        regions.push_str("; ");
                                    }
                                    regions.push_str(&part);
                                }
                                let regions = if regions.is_empty() {
                                    String::new()
                                } else {
                                    format!("; {regions}")
                                };
                                warnings.push(format!(
                                    "solid {} '{}': {:.2} mm^2 of overhang at {} deg in {} \
                                     region(s) ({:.1}% of the surface){}; hint: reorient with \
                                     suggest_orientation or add supports",
                                    report.entity,
                                    report.name,
                                    p.overhang_area,
                                    fmt_num(p.overhang_angle_deg),
                                    p.overhang_region_count,
                                    p.overhang_fraction * 100.0,
                                    regions
                                ));
                            }
                            if let Some(span) = p.max_bridge_span {
                                warnings.push(format!(
                                    "solid {} '{}': bridge span {:.2} mm across {:.2} mm^2 of \
                                     ceiling (hint: keep it below the printer's bridging limit or \
                                     add supports)",
                                    report.entity, report.name, span, p.bridge_area
                                ));
                            }
                            if p.first_layer.below_bed {
                                warnings.push(format!(
                                    "solid {} '{}': lowest point is {:.2} mm below the bed (hint: \
                                     translate it up, or arrange it on the bed)",
                                    report.entity,
                                    report.name,
                                    -p.first_layer.z_min
                                ));
                            } else if p.first_layer.floating {
                                warnings.push(format!(
                                    "solid {} '{}': floats {:.2} mm above the bed with no first-layer \
                                     contact (hint: supports, or arrange it on the bed)",
                                    report.entity, report.name, p.first_layer.z_min
                                ));
                            } else if p.first_layer.contact_area <= 0.0 {
                                warnings.push(format!(
                                    "solid {} '{}': no downward first-layer area; it meets the bed \
                                     only at an edge or point",
                                    report.entity, report.name
                                ));
                            }
                            if p.island_count > 0 {
                                warnings.push(format!(
                                    "solid {} '{}': {} extra shell(s), {} floating island(s) \
                                     (hint: boolean the pieces together, or orient so each island \
                                     is supported)",
                                    report.entity,
                                    report.name,
                                    p.island_count,
                                    p.floating_island_count
                                ));
                            }
                            if p.trapped_volume > 0.0 {
                                let hole = p
                                    .cavities
                                    .iter()
                                    .filter_map(|c| c.drain_hole_mm)
                                    .fold(0.0_f64, f64::max);
                                warnings.push(format!(
                                    "solid {} '{}': {:.2} mm^3 trapped in a closed cavity (hint: \
                                     add a drainage hole, about {:.1} mm diameter, to the cavity \
                                     wall)",
                                    report.entity, report.name, p.trapped_volume, hole
                                ));
                            }
                            if p.cupped_volume > 0.0 {
                                warnings.push(format!(
                                    "solid {} '{}': {:.2} mm^3 sits in {} cup(s) (hint: for resin, \
                                     add drainage or reorient; FDM can print cups)",
                                    report.entity,
                                    report.name,
                                    p.cupped_volume,
                                    p.cups.len()
                                ));
                            }
                            if p.small_feature {
                                let at = p.min_feature_at.or(report.min_wall_at);
                                let mut where_at = at
                                    .map(|q| format!(" near ({:.2}, {:.2}, {:.2})", q[0], q[1], q[2]))
                                    .unwrap_or_default();
                                if let Some(q) = at {
                                    let sources = attach_sources
                                        .get_or_insert_with(|| surface_sources(d, id));
                                    if let Some(near) =
                                        validate::describe_nearest_surface(q, sources)
                                    {
                                        where_at.push_str(&format!("; {near}"));
                                    }
                                }
                                warnings.push(format!(
                                    "solid {} '{}' has a feature thinner than {} mm (estimated \
                                     {:.3} mm{}; hint: thicken that feature or lower \
                                     min_feature_mm)",
                                    report.entity,
                                    report.name,
                                    fmt_num(min_feature_mm.unwrap_or(0.0)),
                                    p.min_feature.unwrap_or(0.0),
                                    where_at
                                ));
                            }
                        }
                        solids.push(report);
                    }
                }

                let totals = validation_totals(&solids, &sketches);
                let references = reference_checks(d);
                for check in &references {
                    if let Some(message) = &check.message {
                        warnings.push(format!("reference {}: {message}", check.status));
                    }
                }
                let ok = solids.iter().all(|s| s.ok) && sketches.iter().all(|s| s.ok);
                let printable = solids.iter().all(|s| s.printable);
                Ok(CommandResult::Validated {
                    doc: *doc,
                    units: d.units(),
                    ok,
                    printable,
                    solids,
                    sketches,
                    totals,
                    skipped_hidden,
                    warnings,
                    references,
                })
            },

            Command::SuggestOrientation {
                doc,
                entities,
                overhang_angle_deg,
                layer_height_mm,
                bed_width_mm,
                bed_height_mm,
                limit,
                priority,
            } => {
                let priority = priority.unwrap_or_default();
                let settings = print::Settings {
                    overhang_angle_deg: validate_print_angle(
                        "overhang_angle_deg",
                        *overhang_angle_deg,
                        print::DEFAULT_OVERHANG_DEG,
                    )?,
                    layer_height_mm: validate_positive(
                        "layer_height_mm",
                        *layer_height_mm,
                        print::DEFAULT_LAYER_MM,
                    )?,
                    ..print::Settings::default()
                };
                let bed = [
                    validate_positive(
                        "bed_width_mm",
                        *bed_width_mm,
                        print::DEFAULT_BED_MM[0],
                    )?,
                    validate_positive(
                        "bed_height_mm",
                        *bed_height_mm,
                        print::DEFAULT_BED_MM[1],
                    )?,
                ];
                let limit = limit.unwrap_or(8);
                if limit == 0 {
                    return Err(Error::Invalid(
                        "limit must be at least 1 (hint: 8 shows the useful alternatives)"
                            .into(),
                    ));
                }
                let limit = limit.min(32);
                let d = self.doc(*doc)?;
                let ids = selected_solids(d, *doc, entities.as_deref())?;
                let mut reports = Vec::with_capacity(ids.len());
                let mut warnings = Vec::new();
                for id in ids {
                    let e = d
                        .state.entities
                        .get(&id)
                        .ok_or(Error::UnknownEntity { doc: *doc, entity: id })?;
                    if matches!(e.shape, Shape::PartMember { .. }) {
                        warnings.push(format!(
                            "entity {id} '{}' is an instance member; transform the instance with \
                             move_instance instead of applying this orientation directly",
                            e.name
                        ));
                    }
                    reports.push(suggest_for_entity(e, &settings, bed, limit, priority));
                }
                Ok(CommandResult::OrientationSuggested {
                    doc: *doc,
                    units: d.units(),
                    bed,
                    overhang_angle_deg: settings.overhang_angle_deg,
                    layer_height_mm: settings.layer_height_mm,
                    priority,
                    reports,
                    warnings,
                })
            },

            Command::Arrange {
                doc,
                entities,
                bed_width_mm,
                bed_height_mm,
                spacing_mm,
                center,
            } => {
                let bed = [
                    validate_positive(
                        "bed_width_mm",
                        *bed_width_mm,
                        print::DEFAULT_BED_MM[0],
                    )?,
                    validate_positive(
                        "bed_height_mm",
                        *bed_height_mm,
                        print::DEFAULT_BED_MM[1],
                    )?,
                ];
                let spacing = spacing_mm.unwrap_or(2.0);
                if !spacing.is_finite() || spacing < 0.0 {
                    return Err(Error::Invalid(
                        "spacing_mm must be a finite value >= 0".into(),
                    ));
                }
                let center = center.unwrap_or(true);
                let plans = {
                    let d = self.doc(*doc)?;
                    arrange_plans(
                        d,
                        *doc,
                        entities.as_deref(),
                        bed,
                        spacing,
                        center,
                    )?
                };
                if !plans.is_empty() {
                    let d = self.doc_mut(*doc)?;
                    d.checkpoint();
                    for plan in &plans {
                        append_modeling(
                            d,
                            &Command::Transform {
                                doc: *doc,
                                entity: plan.entity,
                                translation: Some([
                                    Scalar::Number(plan.translation[0]),
                                    Scalar::Number(plan.translation[1]),
                                    Scalar::Number(plan.translation[2]),
                                ]),
                                rotation_deg: None,
                                scale: None,
                                compose: false,
                            pivot: None,
                            },
                        )?;
                    }
                }
                let placements: Vec<Arrangement> = plans
                    .iter()
                    .map(|p| Arrangement {
                        entity: p.entity,
                        name: p.name.clone(),
                        from: p.from,
                        to: p.to,
                        translation: p.translation,
                    })
                    .collect();
                let used_bbox = union_bbox(placements.iter().map(|p| p.to));
                let fits = used_bbox.is_none_or(|b| {
                    b.min[0] >= -1e-6
                        && b.min[1] >= -1e-6
                        && b.max[0] <= bed[0] + 1e-6
                        && b.max[1] <= bed[1] + 1e-6
                        && b.min[2] >= -1e-6
                });
                Ok(CommandResult::Arranged {
                    doc: *doc,
                    units: self.doc(*doc)?.units(),
                    bed,
                    spacing_mm: spacing,
                    placements,
                    used_bbox,
                    fits,
                })
            },

            Command::Fit {
                doc,
                class,
                nominal_mm,
                hole_mm,
                material,
                printer_tolerance_mm,
                hole_shrink_mm,
                elephant_foot_mm,
            } => {
                let report = print::fit(
                    *class,
                    *nominal_mm,
                    *hole_mm,
                    material.as_deref(),
                    *printer_tolerance_mm,
                    *hole_shrink_mm,
                    *elephant_foot_mm,
                )?;
                Ok(CommandResult::FitComputed { doc: *doc, report })
            },

            Command::Measure { doc, a, b, plane } => {
                let d = self.doc(*doc)?;
                let frame = plane
                    .as_ref()
                    .map(|p| resolve_work_plane(d, Some(p)))
                    .transpose()?;
                measure::measure(d, *doc, a, b.as_ref(), frame.as_ref())
            },

            Command::MassProperties {
                doc,
                entities,
                material,
                density_g_cm3,
            } => {
                let d = self.doc(*doc)?;
                measure::mass_properties(
                    d,
                    *doc,
                    entities.as_deref(),
                    material.as_deref(),
                    *density_g_cm3,
                )
            },

            Command::Clearance {
                doc,
                a,
                b,
                class,
                material,
                printer_tolerance_mm,
                hole_shrink_mm,
                tolerance,
            } => {
                let d = self.doc(*doc)?;
                measure::clearance(
                    d,
                    *doc,
                    *a,
                    *b,
                    *class,
                    material.as_deref(),
                    *printer_tolerance_mm,
                    *hole_shrink_mm,
                    *tolerance,
                )
            },

            Command::DiffScene { doc, against, path } => {
                if against.is_some() == path.is_some() {
                    return Err(Error::Invalid(
                        "diff_scene needs exactly one baseline: `against` (an open document id) \
                         or `path` (a saved .wcad file)"
                            .into(),
                    ));
                }
                let d = self.doc(*doc)?;
                let loaded;
                let (baseline, against_id, against_name): (&Document, Option<DocId>, String) =
                    match (against, path) {
                        (Some(id), None) => {
                            if *id == *doc {
                                return Err(Error::Invalid(
                                    "diff_scene needs two revisions (hint: the baseline is this \
                                     same document; compare with another doc or a saved file)"
                                        .into(),
                                ));
                            }
                            let base = self.doc(*id)?;
                            (base, Some(*id), base.name.clone())
                        },
                        (None, Some(p)) => {
                            let source = self.workspace.read(p)?;
                            let snap = read_snapshot(&source)?;
                            let stored_name = if snap.name.trim().is_empty() {
                                p.clone()
                            } else {
                                snap.name.clone()
                            };
                            loaded = Document::from_snapshot(snap, 0, stored_name).map_err(|e| {
                                Error::Document(format!(
                                    "baseline '{p}' failed to replay ({e}; hint: the file may \
                                     use features this build lacks, or reference an undefined \
                                     parameter)"
                                ))
                            })?;
                            (&loaded, None, p.clone())
                        },
                        _ => unreachable!("validated exactly one baseline above"),
                    };

                Ok(CommandResult::SceneDiff(diff_documents(*doc, d, baseline, against_id, against_name)))
            },

            Command::ExportStl { doc, path, entities, config } => {
                let d = self.doc_for_export(*doc, config)?;
                let ids: Vec<EntityId> = match entities {
                    Some(ids) => ids.clone(),
                    None => {
                        let hidden = d.hidden_entities();
                        d.state
                            .entities
                            .keys()
                            .filter(|id| !hidden.contains(id))
                            .copied()
                            .collect()
                    },
                };
                // Sketches are drawings, not printable geometry — skip them.
                let mut entries = Vec::new();
                for id in ids {
                    let e = d.state.entities.get(&id).ok_or(Error::UnknownEntity { doc: *doc, entity: id })?;
                    if matches!(e.shape, Shape::Sketch { .. }) {
                        continue;
                    }
                    let transform = e.transform();
                    meshutil::validate_export_mesh(
                        &e.mesh,
                        &transform,
                        &format!("entity '{}'", e.name.trim()),
                    )?;
                    entries.push((e.mesh.clone(), transform));
                }
                if entries.is_empty() {
                    return Err(Error::Invalid(
                        "nothing to export: no solid entities (hint: sketches are not meshes — extrude them into solids first)".into(),
                    ));
                }
                let (resolved, tris) = stl::write_stl_in(&self.workspace, path, &entries)?;
                Ok(CommandResult::StlExported {
                    doc: *doc,
                    path: resolved,
                    tris,
                    bytes: 84 + tris * 50,
                })
            },

            Command::Export3mf { doc, path, entities, config } => {
                let d = self.doc_for_export(*doc, config)?;
                let scene = interchange::collect_scene(&d, *doc, entities.as_deref())?;
                let (resolved, stats, len) =
                    threemf::write_scene_3mf_in(&self.workspace, path, &scene, &d.name)?;
                Ok(CommandResult::ThreeMfExported {
                    doc: *doc,
                    path: resolved,
                    objects: stats.objects,
                    instances: stats.instances,
                    materials: stats.materials,
                    tris: stats.tris,
                    bytes: len,
                })
            },

            Command::ExportDxf { doc, path, entities, curves } => {
                let d = self.doc(*doc)?;
                let (drawing, sources) = collect_drawing(*doc, d, entities.as_deref(), *curves)?;
                let (resolved, bytes) = dxf::write_dxf_in(&self.workspace, path, &drawing)?;
                Ok(CommandResult::DxfExported {
                    doc: *doc,
                    path: resolved,
                    entities: sources,
                    curves: drawing.curves.len(),
                    bytes,
                })
            },

            Command::ExportSvg { doc, path, entities, curves } => {
                let d = self.doc(*doc)?;
                let (drawing, sources) = collect_drawing(*doc, d, entities.as_deref(), *curves)?;
                let (resolved, bytes) = svg::write_svg_in(&self.workspace, path, &drawing)?;
                Ok(CommandResult::SvgExported {
                    doc: *doc,
                    path: resolved,
                    entities: sources,
                    curves: drawing.curves.len(),
                    bytes,
                })
            },

            Command::ExportStep { doc, path, entities, config } => {
                let d = self.doc_for_export(*doc, config)?;
                let scene = interchange::collect_scene(&d, *doc, entities.as_deref())?;
                let entity_count = scene.entity_count();
                let (resolved, export) =
                    step::write_scene_step_in(&self.workspace, path, &scene, &d.name)?;
                Ok(CommandResult::StepExported {
                    doc: *doc,
                    path: resolved,
                    entities: entity_count,
                    solids: export.solids,
                    surfaces: export.surfaces,
                    faces: export.faces,
                    products: export.products,
                    instances: export.instances,
                    colors: export.colors,
                    bytes: export.bytes,
                })
            },

            Command::ExportGltf { doc, path, entities, config } => {
                let d = self.doc_for_export(*doc, config)?;
                let scene = interchange::collect_scene(&d, *doc, entities.as_deref())?;
                let binary = path.to_ascii_lowercase().ends_with(".glb");
                let (resolved, stats, is_binary, bytes) =
                    gltf::write_gltf_in(&self.workspace, path, &scene, &d.name, Some(binary))?;
                Ok(CommandResult::GltfExported {
                    doc: *doc,
                    path: resolved,
                    format: if is_binary { "glb".into() } else { "gltf".into() },
                    nodes: stats.nodes,
                    meshes: stats.meshes,
                    materials: stats.materials,
                    tris: stats.tris,
                    bytes,
                })
            },

            Command::ExportGlb { doc, path, entities, config } => {
                let d = self.doc_for_export(*doc, config)?;
                let scene = interchange::collect_scene(&d, *doc, entities.as_deref())?;
                let (resolved, stats, bytes) =
                    gltf::write_gltf_in(&self.workspace, path, &scene, &d.name, Some(true))
                        .map(|(p, s, _, b)| (p, s, b))?;
                Ok(CommandResult::GlbExported {
                    doc: *doc,
                    path: resolved,
                    nodes: stats.nodes,
                    meshes: stats.meshes,
                    materials: stats.materials,
                    tris: stats.tris,
                    bytes,
                })
            },

            Command::ExportObj { doc, path, entities, config } => {
                let d = self.doc_for_export(*doc, config)?;
                let scene = interchange::collect_scene(&d, *doc, entities.as_deref())?;
                let (resolved, materials_path, stats, bytes) =
                    obj::write_obj_in(&self.workspace, path, &scene)?;
                Ok(CommandResult::ObjExported {
                    doc: *doc,
                    path: resolved,
                    entities: stats.entities,
                    vertices: stats.vertices,
                    tris: stats.tris,
                    bytes,
                    materials_path: Some(materials_path),
                })
            },

            Command::ExportPly { doc, path, entities, config } => {
                let d = self.doc_for_export(*doc, config)?;
                let scene = interchange::collect_scene(&d, *doc, entities.as_deref())?;
                let (resolved, stats, bytes) =
                    ply::write_ply_in(&self.workspace, path, &scene)?;
                Ok(CommandResult::PlyExported {
                    doc: *doc,
                    path: resolved,
                    entities: stats.entities,
                    vertices: stats.vertices,
                    tris: stats.tris,
                    bytes,
                })
            },

            Command::SaveDocument { doc, path, source } => {
                self.workspace.write(path)?;
                let d = self.doc_mut(*doc)?;
                // Remember the recipe so `get_program` reflects what a
                // reopen would recover. This is metadata, not model state.
                if let Some(source) = source {
                    d.state.source = Some(source.clone());
                }
                let snapshot = d.snapshot(None);
                // Pretty + sorted keys + trailing newline: stable bytes, so
                // two saves of the same model produce identical files.
                let json = serde_json::to_string_pretty(&snapshot).map_err(|e| {
                    Error::Document(format!("cannot serialize document {doc}: {e}"))
                })?;
                let json = format!("{json}\n");
                let resolved = self.workspace.write_bytes(path, json.as_bytes())?;
                Ok(CommandResult::DocumentSaved {
                    doc: *doc,
                    path: resolved,
                    bytes: json.len(),
                    commands: snapshot.program.len(),
                    params: snapshot.parameters.len(),
                })
            },

            Command::OpenDocument { path, name } => {
                let path = self.workspace.read(path)?;
                let snap = read_snapshot(&path)?;
                let doc = self.next_doc;
                let stored_name = if snap.name.trim().is_empty() {
                    std::path::Path::new(&path)
                        .file_stem()
                        .map(|s| s.to_string_lossy().into_owned())
                        .unwrap_or_else(|| "document".into())
                } else {
                    snap.name.clone()
                };
                // Rebuild geometry from the program. If it fails, nothing is
                // inserted, so the engine never holds a half-open document.
                let d = Document::from_snapshot(snap, doc, name.clone().unwrap_or(stored_name))
                    .map_err(|e| {
                        Error::Document(format!(
                            "document '{path}' failed to replay ({e}; hint: the file may use \
                             features this build lacks, or reference an undefined parameter)"
                        ))
                    })?;

                let result = CommandResult::DocumentOpened {
                    doc,
                    name: d.name.clone(),
                    commands: d.state.program.len(),
                    params: d.state.params.len(),
                    entities: d.state.entities.len(),
                    units: d.units(),
                };
                self.next_doc += 1;
                self.docs.insert(doc, d);
                Ok(result)
            },

            Command::GetProgram { doc } => {
                let d = self.doc(*doc)?;
                Ok(CommandResult::Program {
                    doc: *doc,
                    name: d.name.clone(),
                    units: d.units(),
                    params: d.param_infos(),
                    program: d.state.program.clone(),
                    suppressed: d.state.suppressed.iter().copied().collect(),
                    source: d.state.source.clone(),
                    base_params: d
                        .state
                        .base_params
                        .iter()
                        .map(|(name, p)| Document::param_info(name, p))
                        .collect(),
                    configs: d.config_infos()?,
                    active_config: d.state.active_config.clone(),
                    datums: d.datum_infos()?,
                })
            },

            Command::Batch { commands, atomic } => {
                let backup = if *atomic { Some(self.clone()) } else { None };
                let mut results = Vec::with_capacity(commands.len());
                for (index, nested) in commands.iter().enumerate() {
                    match self.execute(nested.clone()) {
                        Ok(result) => results.push(result),
                        Err(e) => {
                            if let Some(backup) = backup {
                                *self = backup;
                            }
                            let label = format!("`{}`", nested.tag());
                            let applied = if *atomic {
                                " (hint: atomic:true rolled every document change in this batch back)".to_string()
                            } else if index > 0 {
                                format!(
                                    " ({} earlier command(s) in this non-atomic batch were kept; hint: use atomic:true to roll the whole batch back on failure)",
                                    index
                                )
                            } else {
                                " (hint: use atomic:true to roll the whole batch back on failure)".to_string()
                            };
                            return Err(Error::Invalid(format!(
                                "batch stopped at {label} (index {index}): {e}{applied}"
                            )));
                        },
                    }
                }
                Ok(CommandResult::BatchExecuted {
                    commands: commands.len(),
                    atomic: *atomic,
                    results,
                })
            },

            Command::PatchProgram { doc, ops, dry_run } => {
                let d = self.doc_mut(*doc)?;
                patch_program(d, ops, *dry_run)
            },

            Command::Suppress { doc, steps, suppress } => {
                let d = self.doc_mut(*doc)?;
                if steps.is_empty() {
                    return Err(Error::Invalid(
                        "suppress needs at least one step (hint: get_program lists the 0-based \
                         indexes; suppress:false turns a step back on)"
                            .into(),
                    ));
                }
                for step in steps {
                    if *step >= d.state.program.len() {
                        return Err(Error::Invalid(format!(
                            "program step {step} does not exist (0..{}; hint: get_program lists \
                             the current steps)",
                            d.state.program.len()
                        )));
                    }
                }
                d.checkpoint();
                let original_ids: Vec<EntityId> = d.state.entities.keys().copied().collect();
                let mut current: BTreeMap<EntityId, EntityId> =
                    original_ids.iter().map(|id| (*id, *id)).collect();
                let mut order: Vec<usize> = steps.iter().copied().collect();
                order.sort_unstable();
                order.dedup();
                // Suppress dependents before their sources; restore sources
                // before dependents. One replay per step keeps every
                // intermediate state valid, so an A/B chain can be toggled as
                // one command.
                if *suppress {
                    order.reverse();
                }
                for step in order {
                    if *suppress {
                        d.state.suppressed.insert(step);
                    } else {
                        d.state.suppressed.remove(&step);
                    }
                    match d.replay_with_report() {
                        Ok(report) => {
                            let mut next = BTreeMap::new();
                            for (original, now) in current {
                                if let Some(new) = report.surviving_map.get(&now) {
                                    next.insert(original, *new);
                                }
                            }
                            current = next;
                        },
                        Err(e) => {
                            d.rollback();
                            let hint = if *suppress {
                                "a later step still uses the suppressed feature; suppress that \
                                 step too, or delete it"
                            } else {
                                "a step that creates this entity is still suppressed; restore \
                                 it too"
                            };
                            return Err(Error::Invalid(format!(
                                "cannot {} steps {steps:?}: {e} (hint: {hint})",
                                if *suppress { "suppress" } else { "restore" }
                            )));
                        },
                    }
                }
                let final_ids: std::collections::BTreeSet<EntityId> =
                    d.state.entities.keys().copied().collect();
                let mapped: std::collections::BTreeSet<EntityId> =
                    current.values().copied().collect();
                let mut renumbered = Vec::new();
                for (from, to) in &current {
                    if from != to {
                        renumbered.push(IdChange {
                            from: *from,
                            to: *to,
                            name: d.state.entities.get(to).map(|e| e.name.clone()).unwrap_or_default(),
                        });
                    }
                }
                let removed: Vec<EntityId> = original_ids
                    .iter()
                    .copied()
                    .filter(|id| !current.contains_key(id))
                    .collect();
                let created: Vec<EntityId> =
                    final_ids.iter().copied().filter(|id| !mapped.contains(id)).collect();
                // Suppression belongs to the active configuration when one is
                // applied, so switching variants cannot leak an A/B toggle.
                if let Some(active) = d.state.active_config.clone() {
                    d.state
                        .configs
                        .get_mut(&active)
                        .expect("active config exists")
                        .suppressed = d.state.suppressed.clone();
                } else {
                    d.state.base_suppressed = d.state.suppressed.clone();
                }
                Ok(CommandResult::SuppressionChanged {
                    doc: *doc,
                    suppressed: d.state.suppressed.iter().copied().collect(),
                    steps: d.state.program.len(),
                    removed,
                    renumbered,
                    created,
                })
            },

            Command::RenderOffscreen { doc, width, height, eye, target, up, fov_deg, ortho, background, path, include_hidden, entities, poses } => {
                let d = self.doc(*doc)?;
                let (w, h) = (
                    width.unwrap_or(800).clamp(16, 4096),
                    height.unwrap_or(600).clamp(16, 4096),
                );
                let bg = background.unwrap_or([0.92, 0.93, 0.96, 1.0]);
                let hidden = if *include_hidden {
                    BTreeSet::new()
                } else {
                    d.hidden_entities()
                };
                let selected: Option<BTreeSet<EntityId>> = match entities {
                    Some(ids) => {
                        let mut set = BTreeSet::new();
                        for id in ids {
                            if !d.state.entities.contains_key(id) {
                                return Err(Error::UnknownEntity { doc: *doc, entity: *id });
                            }
                            set.insert(*id);
                        }
                        Some(set)
                    },
                    None => None,
                };
                let mut pose_models: BTreeMap<EntityId, wright_protocol::Mat4> = BTreeMap::new();
                let mut resolved_poses: Option<BTreeMap<EntityId, RenderPose>> = None;
                if let Some(overrides) = poses {
                    let mut resolved = BTreeMap::new();
                    for (id, pose) in overrides {
                        let e = d
                            .state
                            .entities
                            .get(id)
                            .ok_or(Error::UnknownEntity { doc: *doc, entity: *id })?;
                        let translation = pose.translation.unwrap_or(e.translation);
                        let rotation_deg = pose.rotation_deg.unwrap_or(e.rotation_deg);
                        let scale = pose.scale.unwrap_or(e.scale);
                        for (label, value) in [
                            ("translation", translation),
                            ("rotation_deg", rotation_deg),
                            ("scale", scale),
                        ] {
                            if value.iter().any(|v| !v.is_finite()) {
                                return Err(Error::Invalid(format!(
                                    "render pose for entity {id} has a non-finite {label} (hint: translation, rotation_deg and scale must be finite numbers)"
                                )));
                            }
                        }
                        let model = mat4::compose(translation, rotation_deg, scale);
                        meshutil::validate_placed_mesh(
                            &e.mesh,
                            &model,
                            &format!("render pose for entity {id} ('{}')", e.name.trim()),
                        )?;
                        pose_models.insert(*id, model);
                        resolved.insert(
                            *id,
                            RenderPose {
                                translation: Some(translation),
                                rotation_deg: Some(rotation_deg),
                                scale: Some(scale),
                            },
                        );
                    }
                    resolved_poses = Some(resolved);
                }

                let items: Vec<render::RenderItem<'_>> = d
                    .state
                    .entities
                    .iter()
                    .filter(|(id, _)| match &selected {
                        Some(ids) => ids.contains(id),
                        None => !hidden.contains(id),
                    })
                    .map(|(id, e)| render::RenderItem {
                        mesh: &e.mesh,
                        model: pose_models.get(id).copied().unwrap_or_else(|| e.transform()),
                        color: e.color,
                    })
                    .collect();

                // Camera: explicit eye wins; otherwise auto-frame the
                // scene. Explicit eye without target aims at the scene
                // center — the least-surprising default for agents.
                let (center, _) = render::scene_bounds(&items);
                let camera = match eye {
                    Some(eye) => render::Camera {
                        eye: *eye,
                        target: target.map_or(center, |t| t),
                        up: up.map_or([0.0, 0.0, 1.0], |u| u),
                        fov_y_deg: fov_deg.unwrap_or(40.0).clamp(5.0, 150.0),
                        ortho: ortho.unwrap_or(false),
                    },
                    None => {
                        let mut cam = render::Camera::auto(&items, w, h);
                        if let Some(t) = target {
                            cam.target = *t;
                        }
                        if let Some(u) = up {
                            cam.up = *u;
                        }
                        if let Some(f) = fov_deg {
                            cam.fov_y_deg = f.clamp(5.0, 150.0);
                        }
                        if let Some(o) = ortho {
                            cam.ortho = *o;
                        }
                        cam
                    },
                };

                let (png, width, height) = render::render_png(&items, camera, w, h, bg)?;
                let resolved = match path {
                    Some(p) => Some(self.workspace.write_bytes(p, &png)?),
                    None => None,
                };
                let echoed_entities = entities.as_ref().map(|_| {
                    selected
                        .as_ref()
                        .map(|ids| ids.iter().copied().collect())
                        .unwrap_or_default()
                });
                Ok(CommandResult::Rendered {
                    doc: *doc,
                    width,
                    height,
                    png_base64: render::base64_encode(&png),
                    path: resolved,
                    entities: echoed_entities,
                    poses: resolved_poses,
                })
            },

            Command::SetCalibration {
                doc,
                reference,
                a,
                b,
                length_mm,
                pixels,
                mm_per_px,
                clear,
            } => {
                self.doc(*doc)?;
                if *clear {
                    self.calibrations.remove(doc);
                    return Ok(CommandResult::Calibrated {
                        doc: *doc,
                        cleared: true,
                        reference: None,
                        mm_per_px: None,
                        pixels_per_mm: None,
                        source: None,
                        image: None,
                    });
                }
                let (scale, source) =
                    compare::compute_calibration(*a, *b, *length_mm, *pixels, *mm_per_px)?;
                let reference = match reference.as_deref() {
                    Some(p) => Some(compare::canonical_path(&self.workspace.read(p)?)),
                    None => None,
                };
                let image = match reference.as_deref() {
                    Some(path) => {
                        let (w, h) = compare::image_dimensions(path)?;
                        Some(ReferenceImage {
                            width: w,
                            height: h,
                            width_mm: w as f64 * scale,
                            height_mm: h as f64 * scale,
                        })
                    },
                    None => None,
                };
                self.calibrations.insert(
                    *doc,
                    compare::Calibration {
                        mm_per_px: scale,
                        reference: reference.clone(),
                        source: source.to_string(),
                    },
                );
                Ok(CommandResult::Calibrated {
                    doc: *doc,
                    cleared: false,
                    reference,
                    mm_per_px: Some(scale),
                    pixels_per_mm: Some(1.0 / scale),
                    source: Some(source.to_string()),
                    image,
                })
            },

            Command::CompareRender {
                doc,
                reference,
                view,
                views,
                size,
                regions,
                tolerance,
                min_iou,
                volumetric,
            } => {
                let d = self.doc(*doc)?;
                let hidden = d.hidden_entities();
                let items: Vec<render::RenderItem<'_>> = d
                    .state
                    .entities
                    .iter()
                    .filter(|(id, _)| !hidden.contains(id))
                    .map(|(_, e)| render::RenderItem {
                        mesh: &e.mesh,
                        model: e.transform(),
                        color: e.color,
                    })
                    .collect();
                let options = compare::CompareOptions {
                    reference: match reference.as_deref() {
                        Some(p) => Some(self.workspace.read(p)?),
                        None => None,
                    },
                    view: view.clone(),
                    views: match views {
                        Some(list) => Some(
                            list.iter()
                                .map(|entry| {
                                    let mut entry = entry.clone();
                                    if let Some(p) = entry.reference.as_deref() {
                                        entry.reference = Some(self.workspace.read(p)?);
                                    }
                                    Ok(entry)
                                })
                                .collect::<Result<Vec<_>>>()?,
                        ),
                        None => None,
                    },
                    size: *size,
                    regions: *regions,
                    tolerance: *tolerance,
                    min_iou: *min_iou,
                    volumetric: *volumetric,
                };
                let report =
                    compare::compare(&items, &options, self.calibrations.get(doc))?;
                Ok(CommandResult::RenderCompared {
                    doc: *doc,
                    units: d.units(),
                    views: report.views,
                    iou: report.iou,
                    min_iou: report.min_iou,
                    worst_view: report.worst_view,
                    aspect_delta: report.aspect_delta,
                    passed: report.passed,
                    threshold: report.threshold,
                    needs_calibration: report.needs_calibration,
                    message: report.message,
                    volumes: report.volumes,
                })
            },
            // Every non-modeling variant has an explicit arm above and the
            // guard covers the modeling group, so this is unreachable; it
            // only satisfies the compiler's guard analysis.
            _ => unreachable!("unclassified command: {}", command.tag()),
        }
    }
}
