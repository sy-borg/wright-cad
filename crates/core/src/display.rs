//! Display-unit conversion for report results.
//!
//! The document, program, geometry and `.wcad` are always canonical
//! millimeters/degrees. A document's `LengthUnit` is purely a presentation
//! choice, applied to measurement/validation/BOM reports and drawing text.
//! Conversion happens at the engine's command boundary so internal math never
//! sees display units and replay stays bit-identical.

use wright_protocol::{
    Arrangement, AssemblyMassProperties, Bbox, BomRow, CavityReport, ClearanceClassInfo,
    ClearanceReport, ClosestApproach, CommandResult, CupReport, CylinderInfo, EdgeGroupInfo,
    EntityChange, EntitySummary, FaceGroupInfo, FirstLayerReport, FitClassInfo, FitReport,
    HoleCandidate, InterferenceHit, LengthUnit, MassPropertiesReport, MateInfo, MateSystemReport,
    MeasureReport, MeasureTargetInfo, OrientationCandidate, OrientationReport, OverhangRegion,
    PrintReport, RenderViewScore, SceneDiffReport, SectionReport, Size3Mm, SizeMm,
    SolidMassProperties, SolidValidation, ValidationTotals, Vec3, VolumeComparison,
};

pub(crate) fn convert_result(result: &mut CommandResult, unit: LengthUnit) {
    if unit == LengthUnit::Millimeter {
        return;
    }
    match result {
        CommandResult::Scene { units, .. } => *units = unit,
        CommandResult::Program { units, .. } => *units = unit,
        CommandResult::Validated { units, solids, totals, .. } => {
            *units = unit;
            for solid in solids {
                convert_solid_validation(solid, unit);
            }
            convert_totals(totals, unit);
        },
        CommandResult::OrientationSuggested { units, bed, layer_height_mm, reports, .. } => {
            *units = unit;
            convert_slice(bed, unit);
            len(layer_height_mm, unit);
            for report in reports {
                convert_orientation_report(report, unit);
            }
        },
        CommandResult::Arranged { units, bed, spacing_mm, placements, used_bbox, .. } => {
            *units = unit;
            convert_slice(bed, unit);
            len(spacing_mm, unit);
            for placement in placements {
                convert_arrangement(placement, unit);
            }
            if let Some(bbox) = used_bbox {
                convert_bbox(bbox, unit);
            }
        },
        CommandResult::Bom {
            units,
            rows,
            total_volume,
            total_surface_area,
            assembly,
            ..
        } => {
            *units = unit;
            for row in rows {
                convert_bom_row(row, unit);
            }
            vol(total_volume, unit);
            area(total_surface_area, unit);
            convert_assembly_mass(assembly, unit);
        },
        CommandResult::Interference { units, tolerance, hits, .. } => {
            *units = unit;
            len(tolerance, unit);
            for hit in hits {
                convert_interference_hit(hit, unit);
            }
        },
        CommandResult::FacesResolved { units, faces, .. } => {
            *units = unit;
            for face in faces {
                convert_face(face, unit);
            }
        },
        CommandResult::EdgesResolved { units, edges, .. } => {
            *units = unit;
            for edge in edges {
                convert_edge(edge, unit);
            }
        },
        CommandResult::Primitives { units, planar_faces, cylinders, holes, .. } => {
            *units = unit;
            for face in planar_faces {
                convert_face(face, unit);
            }
            for cylinder in cylinders {
                convert_cylinder(cylinder, unit);
            }
            for hole in holes {
                convert_hole(hole, unit);
            }
        },
        CommandResult::FitComputed { report, .. } => convert_fit_report(report, unit),
        CommandResult::Measured(report) => convert_measure_report(report, unit),
        CommandResult::MassPropertiesMeasured(report) => {
            convert_mass_properties_report(report, unit)
        },
        CommandResult::ClearanceMeasured(report) => convert_clearance_report(report, unit),
        CommandResult::SceneDiff(report) => convert_scene_diff(report, unit),
        CommandResult::ProgramPatched { diff: Some(diff), .. } => convert_scene_diff(diff, unit),
        CommandResult::MatesReported(report) => convert_mates_report(report, unit),
        CommandResult::RenderCompared { units, views, volumes, .. } => {
            *units = unit;
            for view in views {
                convert_render_view(view, unit);
            }
            for volume in volumes {
                convert_volume_comparison(volume, unit);
            }
        },
        CommandResult::BatchExecuted { results, .. } => {
            // Nested commands ran through `Engine::execute`, so their reports
            // were already converted for their own document's units.
            let _ = results;
        },
        _ => {},
    }
}

fn len(value: &mut f64, unit: LengthUnit) {
    *value = unit.from_mm(*value);
}

fn opt_len(value: &mut Option<f64>, unit: LengthUnit) {
    if let Some(v) = value {
        len(v, unit);
    }
}

fn area(value: &mut f64, unit: LengthUnit) {
    *value = unit.area_from_mm2(*value);
}

fn opt_area(value: &mut Option<f64>, unit: LengthUnit) {
    if let Some(v) = value {
        area(v, unit);
    }
}

fn vol(value: &mut f64, unit: LengthUnit) {
    *value = unit.volume_from_mm3(*value);
}

fn inertia(value: &mut f64, unit: LengthUnit) {
    *value = unit.inertia_from_mm2(*value);
}

fn convert_slice<const N: usize>(values: &mut [f64; N], unit: LengthUnit) {
    for value in values.iter_mut() {
        len(value, unit);
    }
}

fn convert_vec3(value: &mut Vec3, unit: LengthUnit) {
    for component in value.iter_mut() {
        len(component, unit);
    }
}

fn opt_vec3(value: &mut Option<Vec3>, unit: LengthUnit) {
    if let Some(v) = value {
        convert_vec3(v, unit);
    }
}

fn convert_bbox(value: &mut Bbox, unit: LengthUnit) {
    convert_vec3(&mut value.min, unit);
    convert_vec3(&mut value.max, unit);
}

fn opt_bbox(value: &mut Option<Bbox>, unit: LengthUnit) {
    if let Some(v) = value {
        convert_bbox(v, unit);
    }
}

fn convert_slice_vec3(values: &mut [Vec3], unit: LengthUnit) {
    for value in values {
        convert_vec3(value, unit);
    }
}

fn convert_matrix(value: &mut [[f64; 3]; 3], unit: LengthUnit) {
    for row in value.iter_mut() {
        for entry in row.iter_mut() {
            inertia(entry, unit);
        }
    }
}

fn convert_opt_matrix(value: &mut Option<[[f64; 3]; 3]>, unit: LengthUnit) {
    if let Some(matrix) = value {
        convert_matrix(matrix, unit);
    }
}

// --- validation / printability ---------------------------------------------------

fn convert_solid_validation(solid: &mut SolidValidation, unit: LengthUnit) {
    convert_slice_vec3(&mut solid.self_intersection_points, unit);
    vol(&mut solid.volume, unit);
    convert_bbox(&mut solid.bbox, unit);
    opt_len(&mut solid.min_wall, unit);
    opt_vec3(&mut solid.min_wall_at, unit);
    convert_print_report(&mut solid.print, unit);
}

fn convert_totals(totals: &mut ValidationTotals, unit: LengthUnit) {
    vol(&mut totals.volume, unit);
    opt_len(&mut totals.min_wall, unit);
    opt_bbox(&mut totals.bbox, unit);
}

fn convert_print_report(print: &mut PrintReport, unit: LengthUnit) {
    len(&mut print.layer_height_mm, unit);
    area(&mut print.surface_area, unit);
    area(&mut print.overhang_area, unit);
    for region in &mut print.overhang_regions {
        convert_overhang_region(region, unit);
    }
    area(&mut print.bridge_area, unit);
    opt_len(&mut print.max_bridge_span, unit);
    for bridge in &mut print.bridges {
        area(&mut bridge.area, unit);
        len(&mut bridge.span, unit);
        len(&mut bridge.length, unit);
        convert_vec3(&mut bridge.at, unit);
        convert_bbox(&mut bridge.bbox, unit);
    }
    convert_first_layer(&mut print.first_layer, unit);
    opt_len(&mut print.min_feature, unit);
    opt_vec3(&mut print.min_feature_at, unit);
    for shell in &mut print.shells {
        vol(&mut shell.volume, unit);
        convert_bbox(&mut shell.bbox, unit);
    }
    for cavity in &mut print.cavities {
        convert_cavity(cavity, unit);
    }
    vol(&mut print.trapped_volume, unit);
    for cup in &mut print.cups {
        convert_cup(cup, unit);
    }
    vol(&mut print.cupped_volume, unit);
}

fn convert_overhang_region(region: &mut OverhangRegion, unit: LengthUnit) {
    area(&mut region.area, unit);
    convert_vec3(&mut region.at, unit);
    convert_bbox(&mut region.bbox, unit);
}

fn convert_first_layer(layer: &mut FirstLayerReport, unit: LengthUnit) {
    len(&mut layer.z_min, unit);
    len(&mut layer.layer_height_mm, unit);
    area(&mut layer.contact_area, unit);
    area(&mut layer.bottom_area, unit);
    area(&mut layer.footprint_area, unit);
    convert_bbox(&mut layer.bbox, unit);
}

fn convert_cavity(cavity: &mut CavityReport, unit: LengthUnit) {
    vol(&mut cavity.volume, unit);
    convert_bbox(&mut cavity.bbox, unit);
    opt_len(&mut cavity.drain_hole_mm, unit);
}

fn convert_cup(cup: &mut CupReport, unit: LengthUnit) {
    area(&mut cup.area, unit);
    len(&mut cup.depth, unit);
    vol(&mut cup.volume, unit);
    convert_vec3(&mut cup.at, unit);
    convert_bbox(&mut cup.bbox, unit);
}

// --- orientation / arrangement / fit --------------------------------------------

fn convert_orientation_report(report: &mut OrientationReport, unit: LengthUnit) {
    if let Some(candidate) = &mut report.best {
        convert_orientation_candidate(candidate, unit);
    }
    for candidate in &mut report.candidates {
        convert_orientation_candidate(candidate, unit);
    }
}

fn convert_orientation_candidate(candidate: &mut OrientationCandidate, unit: LengthUnit) {
    convert_vec3(&mut candidate.translation, unit);
    len(&mut candidate.height, unit);
    area(&mut candidate.footprint, unit);
    convert_slice(&mut candidate.footprint_mm, unit);
    len(&mut candidate.width, unit);
    len(&mut candidate.depth, unit);
    convert_bbox(&mut candidate.resulting_bbox, unit);
    len(&mut candidate.z_min, unit);
    len(&mut candidate.z_max, unit);
    area(&mut candidate.contact_area, unit);
    area(&mut candidate.overhang_area, unit);
    area(&mut candidate.bridge_area, unit);
    opt_len(&mut candidate.max_bridge_span, unit);
}

fn convert_arrangement(placement: &mut Arrangement, unit: LengthUnit) {
    convert_bbox(&mut placement.from, unit);
    convert_bbox(&mut placement.to, unit);
    convert_vec3(&mut placement.translation, unit);
}

fn convert_fit_report(report: &mut FitReport, unit: LengthUnit) {
    report.units = unit;
    len(&mut report.radial_clearance_mm, unit);
    len(&mut report.diametral_clearance_mm, unit);
    len(&mut report.printer_tolerance_mm, unit);
    len(&mut report.hole_shrink_mm, unit);
    len(&mut report.elephant_foot_mm, unit);
    opt_len(&mut report.modeled_hole_mm, unit);
    opt_len(&mut report.modeled_shaft_mm, unit);
    for class in &mut report.classes {
        convert_fit_class(class, unit);
    }
    // Keep the prose notes consistent with the converted numbers.
    let fmt = |v: f64| {
        let s = format!("{v:.3}");
        s.trim_end_matches('0').trim_end_matches('.').to_string()
    };
    let mut notes = vec![
        format!(
            "modeled hole = nominal + 2 * ({} clearance + {} printer tolerance + {} shrink)",
            report.class.as_str(),
            fmt(report.printer_tolerance_mm),
            fmt(report.hole_shrink_mm)
        ),
        format!(
            "remove the elephant foot with a {} {} bottom chamfer or negative first-layer offset",
            fmt(report.elephant_foot_mm),
            unit.as_str()
        ),
    ];
    if report.class == wright_protocol::FitClass::Press {
        notes.push(
            "press fits are material- and printer-dependent; test a coupon before committing"
                .into(),
        );
    }
    report.notes = notes;
}

fn convert_fit_class(class: &mut FitClassInfo, unit: LengthUnit) {
    len(&mut class.radial_clearance_mm, unit);
    len(&mut class.diametral_clearance_mm, unit);
}

fn convert_clearance_class(class: &mut ClearanceClassInfo, unit: LengthUnit) {
    len(&mut class.required_radial_mm, unit);
    len(&mut class.measured_radial_mm, unit);
    len(&mut class.delta_mm, unit);
}

// --- measure / mass / clearance --------------------------------------------------

fn convert_closest(closest: &mut ClosestApproach, unit: LengthUnit) {
    convert_vec3(&mut closest.a, unit);
    convert_vec3(&mut closest.b, unit);
    len(&mut closest.distance, unit);
}

fn convert_measure_target(info: &mut MeasureTargetInfo, unit: LengthUnit) {
    convert_vec3(&mut info.point, unit);
    opt_area(&mut info.area, unit);
    opt_len(&mut info.volume, unit);
    opt_bbox(&mut info.bbox, unit);
}

fn convert_section(section: &mut SectionReport, unit: LengthUnit) {
    convert_vec3(&mut section.origin, unit);
    area(&mut section.area, unit);
    len(&mut section.perimeter, unit);
    opt_vec3(&mut section.centroid, unit);
    opt_bbox(&mut section.bbox, unit);
}

fn convert_measure_report(report: &mut MeasureReport, unit: LengthUnit) {
    report.units = unit;
    convert_measure_target(&mut report.a, unit);
    if let Some(b) = &mut report.b {
        convert_measure_target(b, unit);
    }
    opt_len(&mut report.distance, unit);
    opt_vec3(&mut report.delta, unit);
    if let Some(closest) = &mut report.closest {
        convert_closest(closest, unit);
    }
    opt_len(&mut report.plane_distance, unit);
    if let Some(section) = &mut report.section {
        convert_section(section, unit);
    }
}

fn convert_solid_mass(solid: &mut SolidMassProperties, unit: LengthUnit) {
    vol(&mut solid.volume, unit);
    area(&mut solid.surface_area, unit);
    convert_vec3(&mut solid.centroid, unit);
    convert_bbox(&mut solid.bbox, unit);
    convert_opt_matrix(&mut solid.inertia, unit);
}

fn convert_assembly_mass(assembly: &mut AssemblyMassProperties, unit: LengthUnit) {
    vol(&mut assembly.volume, unit);
    area(&mut assembly.surface_area, unit);
    convert_bbox(&mut assembly.bbox, unit);
    opt_vec3(&mut assembly.centroid, unit);
    opt_vec3(&mut assembly.center_of_mass, unit);
    convert_opt_matrix(&mut assembly.inertia, unit);
}

fn convert_mass_properties_report(report: &mut MassPropertiesReport, unit: LengthUnit) {
    report.units = unit;
    for solid in &mut report.solids {
        convert_solid_mass(solid, unit);
    }
    convert_assembly_mass(&mut report.assembly, unit);
}

fn convert_clearance_report(report: &mut ClearanceReport, unit: LengthUnit) {
    report.units = unit;
    len(&mut report.distance, unit);
    if let Some(closest) = &mut report.closest {
        convert_closest(closest, unit);
    }
    vol(&mut report.overlap_volume, unit);
    if let Some(fit) = &mut report.fit {
        convert_clearance_class(fit, unit);
    }
    for class in &mut report.classes {
        convert_clearance_class(class, unit);
    }
    len(&mut report.printer_tolerance_mm, unit);
    len(&mut report.hole_shrink_mm, unit);
    len(&mut report.elephant_foot_mm, unit);
}

// --- assembly / BOM / interference ----------------------------------------------

fn convert_bom_row(row: &mut BomRow, unit: LengthUnit) {
    vol(&mut row.volume, unit);
    area(&mut row.surface_area, unit);
    opt_vec3(&mut row.centroid, unit);
    opt_vec3(&mut row.center_of_mass, unit);
    if let Some(inertia_matrix) = &mut row.inertia {
        convert_matrix(inertia_matrix, unit);
    }
}

fn convert_interference_hit(hit: &mut InterferenceHit, unit: LengthUnit) {
    vol(&mut hit.volume, unit);
    convert_bbox(&mut hit.bbox, unit);
}

fn convert_mates_report(report: &mut MateSystemReport, unit: LengthUnit) {
    report.units = unit;
    len(&mut report.tolerance_mm, unit);
    for mate in &mut report.mates {
        convert_mate(mate, unit);
    }
    for mv in &mut report.moves {
        convert_vec3(&mut mv.from, unit);
        convert_vec3(&mut mv.to, unit);
    }
}

fn convert_mate(mate: &mut MateInfo, unit: LengthUnit) {
    len(&mut mate.offset, unit);
    opt_len(&mut mate.pitch_radius, unit);
    for point in &mut mate.profile {
        // Rows are [angle_deg, lift_mm]: the angle stays in degrees.
        len(&mut point[1], unit);
    }
    len(&mut mate.position_error_mm, unit);
}

// --- feature enumeration ---------------------------------------------------------

fn convert_face(face: &mut FaceGroupInfo, unit: LengthUnit) {
    convert_vec3(&mut face.center, unit);
    area(&mut face.area, unit);
    convert_bbox(&mut face.bbox, unit);
    // `selector` is a ready-made command input in canonical millimeters; do
    // not convert it or chaining `faces` -> `add_sketch{plane: selector}` would
    // misplace the sketch after a unit switch.
}

fn convert_edge(edge: &mut EdgeGroupInfo, unit: LengthUnit) {
    if let Some(a) = &mut edge.a {
        convert_vec3(a, unit);
    }
    if let Some(b) = &mut edge.b {
        convert_vec3(b, unit);
    }
    convert_vec3(&mut edge.midpoint, unit);
    len(&mut edge.length, unit);
    // `selector` stays canonical millimeters for the same reason as faces.
}

fn convert_cylinder(cylinder: &mut CylinderInfo, unit: LengthUnit) {
    convert_vec3(&mut cylinder.center, unit);
    len(&mut cylinder.radius, unit);
    len(&mut cylinder.height, unit);
    area(&mut cylinder.area, unit);
    convert_bbox(&mut cylinder.bbox, unit);
}

fn convert_hole(hole: &mut HoleCandidate, unit: LengthUnit) {
    convert_vec3(&mut hole.center, unit);
    len(&mut hole.radius, unit);
    len(&mut hole.depth, unit);
}

// --- diff / render comparison ----------------------------------------------------

fn convert_entity_summary(summary: &mut EntitySummary, unit: LengthUnit) {
    opt_len(&mut summary.volume, unit);
    convert_bbox(&mut summary.world_bbox, unit);
}

fn convert_entity_change(change: &mut EntityChange, unit: LengthUnit) {
    convert_entity_summary(&mut change.from, unit);
    convert_entity_summary(&mut change.to, unit);
}

fn convert_scene_diff(report: &mut SceneDiffReport, unit: LengthUnit) {
    report.units = unit;
    for summary in &mut report.added {
        convert_entity_summary(summary, unit);
    }
    for summary in &mut report.removed {
        convert_entity_summary(summary, unit);
    }
    for change in &mut report.modified {
        convert_entity_change(change, unit);
    }
}

fn convert_size_mm(size: &mut SizeMm, unit: LengthUnit) {
    len(&mut size.width, unit);
    len(&mut size.height, unit);
}

fn convert_size3_mm(size: &mut Size3Mm, unit: LengthUnit) {
    len(&mut size.x, unit);
    len(&mut size.y, unit);
    len(&mut size.z, unit);
}

fn convert_render_view(view: &mut RenderViewScore, unit: LengthUnit) {
    if let Some(size) = &mut view.model_size_mm {
        convert_size_mm(size, unit);
    }
    if let Some(size) = &mut view.reference_size_mm {
        convert_size_mm(size, unit);
    }
    if let Some(size) = &mut view.size_delta_mm {
        convert_size_mm(size, unit);
    }
}

fn convert_volume_comparison(comparison: &mut VolumeComparison, unit: LengthUnit) {
    vol(&mut comparison.model_mm3, unit);
    vol(&mut comparison.reference_mm3, unit);
    vol(&mut comparison.delta_mm3, unit);
    convert_size3_mm(&mut comparison.model_size_mm, unit);
    convert_size3_mm(&mut comparison.reference_size_mm, unit);
}
