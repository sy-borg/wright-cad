use super::*;
use wright_protocol::*;
use std::collections::{BTreeMap, BTreeSet};
use std::path::Path;
use wright_protocol::{
    CompareView, EntitySnapshot, Hand, MeasureTarget, ProgramOp, SVec3, Scalar, SourceDoc,
    SweepPath,
};

fn engine() -> Engine {
    let mut e = Engine::new();
    match e.execute(Command::CreateDocument { name: "test".into(), doc: None, units: None }).unwrap() {
        CommandResult::DocumentCreated { doc } => assert_eq!(doc, 1),
        r => panic!("unexpected result {r:?}"),
    }
    e
}

fn num(v: f64) -> Scalar {
    Scalar::Number(v)
}

fn set_num(e: &mut Engine, name: &str, value: f64) -> CommandResult {
    e.execute(Command::SetParameter {
        doc: 1,
        name: name.into(),
        value: num(value),
        description: None,
        min: None,
        max: None,
        step: None,
        unit: None,
        derived: false,
    })
    .unwrap()
}

fn set_derived(e: &mut Engine, name: &str, value: &str) -> CommandResult {
    e.execute(Command::SetParameter {
        doc: 1,
        name: name.into(),
        value: Scalar::Expression(value.into()),
        description: None,
        min: None,
        max: None,
        step: None,
        unit: None,
        derived: true,
    })
    .unwrap()
}

fn param_value(e: &mut Engine, name: &str) -> f64 {
    match e.execute(Command::GetParameters { doc: 1 }).unwrap() {
        CommandResult::Parameters { params, .. } => {
            params.iter().find(|p| p.name == name).unwrap().value
        },
        r => panic!("unexpected result {r:?}"),
    }
}

fn vec3(v: f64) -> SVec3 {
    [Scalar::Number(v), Scalar::Number(v), Scalar::Number(v)]
}

/// Mesh bounding-box extent along one axis.
fn extent(e: &mut Engine, entity: EntityId, axis: usize) -> f64 {
    match e.execute(Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { entities, .. } => {
            let mesh = entities.iter().find(|x| x.id == entity).unwrap().mesh.as_ref().unwrap();
            let values: Vec<f64> = mesh.positions.iter().map(|p| p[axis] as f64).collect();
            values.iter().cloned().fold(f64::MIN, f64::max)
                - values.iter().cloned().fold(f64::MAX, f64::min)
        },
        r => panic!("unexpected result {r:?}"),
    }
}

#[test]
fn ids_are_deterministic() {
    let mut a = engine();
    let mut b = engine();
    let cmd = Command::AddBox {
        doc: 1,
        name: "box".into(),
        center: vec3(0.0),
        size: vec3(10.0),
        color: None,
    };
    let id_a = match a.execute(cmd.clone()).unwrap() {
        CommandResult::EntityCreated { entity, mesh, .. } => {
            assert_eq!(mesh.positions.len(), 24);
            entity
        },
        r => panic!("unexpected result {r:?}"),
    };
    let id_b = match b.execute(cmd).unwrap() {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    assert_eq!(id_a, id_b);
}

#[test]
fn parametric_rebuild_regenerates_geometry() {
    let mut e = engine();
    e.execute(Command::SetParameter {
        doc: 1,
        name: "wall".into(),
        value: num(2.0),
        description: Some("plate thickness".into()),
                min: None,
        max: None,
        step: None,
        unit: None,
        derived: false,
    })
    .unwrap();
    let id = match e
        .execute(Command::AddBox {
            doc: 1,
            name: "plate".into(),
            center: [num(0.0), num(0.0), Scalar::Expression("wall/2".into())],
            size: [num(80.0), num(40.0), Scalar::Expression("wall*2".into())],
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };

    let before = extent(&mut e, id, 2);
    assert!((before - 4.0).abs() < 1e-5, "expected z extent 4, got {before}");

    // Change the parameter: geometry regenerates, id stays.
    e.execute(Command::SetParameter {
        doc: 1,
        name: "wall".into(),
        value: Scalar::Expression("3".into()), // even parameter values may be expressions
        description: None,
                min: None,
        max: None,
        step: None,
        unit: None,
        derived: false,
    })
    .unwrap();
    let after = extent(&mut e, id, 2);
    assert!((after - 6.0).abs() < 1e-5, "expected z extent 6, got {after}");

    // Undo restores both geometry and the parameter value.
    e.execute(Command::Undo { doc: 1 }).unwrap();
    assert!((extent(&mut e, id, 2) - 4.0).abs() < 1e-5);
    match e.execute(Command::GetParameters { doc: 1 }).unwrap() {
        CommandResult::Parameters { params, .. } => {
            assert_eq!(params[0].value, 2.0);
        },
        r => panic!("unexpected result {r:?}"),
    }
}

#[test]
fn ids_stable_across_parameter_changes() {
    let mut e = engine();
    e.execute(Command::SetParameter {
        doc: 1,
        name: "wall".into(),
        value: num(2.0),
        description: None,
                min: None,
        max: None,
        step: None,
        unit: None,
        derived: false,
    })
    .unwrap();
    let a = match e
        .execute(Command::AddBox {
            doc: 1,
            name: "a".into(),
            center: vec3(0.0),
            size: vec3(10.0),
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    let b = match e
        .execute(Command::AddCylinder {
            doc: 1,
            name: "b".into(),
            center: vec3(0.0),
            radius: Scalar::Expression("wall".into()),
            height: Scalar::Expression("wall*5".into()),
            segments: None,
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    e.execute(Command::SetParameter {
        doc: 1,
        name: "wall".into(),
        value: num(4.0),
        description: None,
                min: None,
        max: None,
        step: None,
        unit: None,
        derived: false,
    })
    .unwrap();
    match e.execute(Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { entities, .. } => {
            let ids: Vec<u64> = entities.iter().map(|x| x.id).collect();
            assert_eq!(ids, vec![a, b], "replay must reuse identical ids");
            // Cylinder regenerated with the new wall: height = 20 along Z.
            let cyl = entities.iter().find(|x| x.id == b).unwrap();
            let max_z = cyl.mesh.as_ref().unwrap().positions.iter().map(|p| p[2]).fold(f32::MIN, f32::max);
            assert!((max_z - 10.0).abs() < 1e-4, "expected height 20 (±10), got {max_z}");
        },
        r => panic!("unexpected result {r:?}"),
    }
}

#[test]
fn failed_commands_leave_no_trace() {
    let mut e = engine();
    let id = match e
        .execute(Command::AddBox {
            doc: 1,
            name: "a".into(),
            center: vec3(0.0),
            size: vec3(10.0),
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    // Reference an undefined parameter: rejected, not recorded.
    assert!(matches!(
        e.execute(Command::AddBox {
            doc: 1,
            name: "bad".into(),
            center: vec3(0.0),
            size: [Scalar::Expression("nope*2".into()), num(1.0), num(1.0)],
            color: None,
        }),
        Err(Error::Invalid(msg)) if msg.contains("'nope'") && msg.contains("no parameters defined"),
    ));
    // Now define the parameter and change it: the program still replays
    // cleanly with just the original box.
    e.execute(Command::SetParameter {
        doc: 1,
        name: "wall".into(),
        value: num(3.0),
        description: None,
                min: None,
        max: None,
        step: None,
        unit: None,
        derived: false,
    })
    .unwrap();
    match e.execute(Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { entities, .. } => {
            assert_eq!(entities.len(), 1);
            assert_eq!(entities[0].id, id);
        },
        r => panic!("unexpected result {r:?}"),
    }
}

#[test]
fn undo_restores_state() {
    let mut e = engine();
    let id = match e
        .execute(Command::AddBox {
            doc: 1,
            name: "box".into(),
            center: vec3(0.0),
            size: vec3(10.0),
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    e.execute(Command::Delete { doc: 1, entity: id }).unwrap();
    e.execute(Command::Undo { doc: 1 }).unwrap();
    match e.execute(Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { entities, .. } => {
            assert_eq!(entities.len(), 1);
            assert_eq!(entities[0].id, id);
        },
        r => panic!("unexpected result {r:?}"),
    }
    e.execute(Command::Redo { doc: 1 }).unwrap();
    match e.execute(Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { entities, .. } => assert!(entities.is_empty()),
        r => panic!("unexpected result {r:?}"),
    }
}

#[test]
fn transform_composes_correctly() {
    let mut e = engine();
    let id = match e
        .execute(Command::AddBox {
            doc: 1,
            name: "box".into(),
            center: vec3(0.0),
            size: vec3(10.0),
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    e.execute(Command::Transform {
        doc: 1,
        entity: id,
        translation: Some([num(1.0), num(2.0), num(3.0)]),
        rotation_deg: Some([num(0.0), num(0.0), num(90.0)]),
        scale: Some(vec3(2.0)),
        compose: false,
    pivot: None,
    })
    .unwrap();
    match e.execute(Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { entities, .. } => {
            let m = entities[0].transform;
            assert_eq!(m[3], [1.0, 2.0, 3.0, 1.0]);
            let x = [m[0][0], m[0][1], m[0][2]];
            assert!((x[0] - 0.0).abs() < 1e-5 && (x[1] - 2.0).abs() < 1e-5, "got {x:?}");
        },
        r => panic!("unexpected result {r:?}"),
    }
}

#[test]
fn transform_reports_before_after_and_compose_accumulates() {
    let mut e = engine();
    let id = match e
        .execute(Command::AddBox {
            doc: 1,
            name: "box".into(),
            center: vec3(0.0),
            size: vec3(10.0),
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };

    let result = e
        .execute(Command::Transform {
            doc: 1,
            entity: id,
            translation: Some([num(10.0), num(0.0), num(0.0)]),
            rotation_deg: Some([num(0.0), num(0.0), num(45.0)]),
            scale: Some([num(2.0), num(1.0), num(1.0)]),
            compose: false,
        pivot: None,
        })
        .unwrap();
    match result {
        CommandResult::Transformed { before: Some(before), after: Some(after), .. } => {
            assert_eq!(before.translation, [0.0, 0.0, 0.0]);
            assert_eq!(before.rotation_deg, [0.0, 0.0, 0.0]);
            assert_eq!(before.scale, [1.0, 1.0, 1.0]);
            assert!((before.world_bbox.min[2] + 5.0).abs() < 1e-4);
            assert_eq!(after.translation, [10.0, 0.0, 0.0]);
            assert!((after.rotation_deg[2] - 45.0).abs() < 1e-4);
            assert_eq!(after.scale, [2.0, 1.0, 1.0]);
            assert!((after.world_bbox.min[2] + 5.0).abs() < 1e-4);
            assert!((after.world_bbox.min[0] - (10.0 - 7.5 * 2.0f64.sqrt())).abs() < 1e-3);
        },
        r => panic!("unexpected result {r:?}"),
    }

    // compose:true applies a delta instead of replacing the pose.
    let result = e
        .execute(Command::Transform {
            doc: 1,
            entity: id,
            translation: Some([num(0.0), num(5.0), num(0.0)]),
            rotation_deg: Some([num(0.0), num(0.0), num(45.0)]),
            scale: Some([num(1.0), num(2.0), num(1.0)]),
            compose: true,
        pivot: None,
        })
        .unwrap();
    match result {
        CommandResult::Transformed { before: Some(before), after: Some(after), .. } => {
            assert_eq!(before.translation, [10.0, 0.0, 0.0]);
            assert_eq!(after.translation, [10.0, 5.0, 0.0]);
            assert!((after.rotation_deg[2] - 90.0).abs() < 1e-4);
            assert_eq!(after.scale, [2.0, 2.0, 1.0]);
        },
        r => panic!("unexpected result {r:?}"),
    }

    // A plain transform still replaces only the provided components.
    let result = e
        .execute(Command::Transform {
            doc: 1,
            entity: id,
            translation: Some([num(1.0), num(2.0), num(3.0)]),
            rotation_deg: None,
            scale: None,
            compose: false,
        pivot: None,
        })
        .unwrap();
    match result {
        CommandResult::Transformed { after: Some(after), .. } => {
            assert_eq!(after.translation, [1.0, 2.0, 3.0]);
            assert!((after.rotation_deg[2] - 90.0).abs() < 1e-4);
            assert_eq!(after.scale, [2.0, 2.0, 1.0]);
        },
        r => panic!("unexpected result {r:?}"),
    }

    // Compose rotation pre-multiplies in world axes.
    let id2 = add_box(&mut e, [0.0; 3], [10.0; 3]);
    e.execute(Command::Transform {
        doc: 1,
        entity: id2,
        translation: None,
        rotation_deg: Some([num(90.0), num(0.0), num(0.0)]),
        scale: None,
        compose: false,
    pivot: None,
    })
    .unwrap();
    e.execute(Command::Transform {
        doc: 1,
        entity: id2,
        translation: None,
        rotation_deg: Some([num(0.0), num(0.0), num(90.0)]),
        scale: None,
        compose: true,
    pivot: None,
    })
    .unwrap();
    let expected = mat4::mul(
        &mat4::rotation_xyz_deg([0.0, 0.0, 90.0]),
        &mat4::rotation_xyz_deg([90.0, 0.0, 0.0]),
    );
    let snap = entity_snapshot(&mut e, id2);
    for col in 0..4 {
        for row in 0..4 {
            assert!(
                (snap.transform[col][row] - expected[col][row]).abs() < 1e-5,
                "col {col} row {row}: {:?} vs {:?}",
                snap.transform,
                expected
            );
        }
    }
}

#[test]
fn transform_pivot_orbits_about_a_world_point() {
    let mut e = engine();
    let id = add_box(&mut e, [10.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    e.execute(Command::Transform {
        doc: 1,
        entity: id,
        translation: None,
        rotation_deg: Some([num(0.0), num(0.0), num(90.0)]),
        scale: None,
        compose: true,
        pivot: Some([num(0.0), num(0.0), num(0.0)]),
    })
    .unwrap();
    let snap = entity_snapshot(&mut e, id);
    assert!((snap.translation[0]).abs() < 1e-4, "{:?}", snap.translation);
    assert!((snap.translation[1] - 10.0).abs() < 1e-4, "{:?}", snap.translation);
    assert!((snap.rotation_deg[2] - 90.0).abs() < 1e-4, "{:?}", snap.rotation_deg);

    // Absolute rotation from 90 to 180 orbits by the 90 degree difference.
    e.execute(Command::Transform {
        doc: 1,
        entity: id,
        translation: None,
        rotation_deg: Some([num(0.0), num(0.0), num(180.0)]),
        scale: None,
        compose: false,
        pivot: Some([num(0.0), num(0.0), num(0.0)]),
    })
    .unwrap();
    let snap = entity_snapshot(&mut e, id);
    assert!((snap.translation[0] + 10.0).abs() < 1e-4, "{:?}", snap.translation);
    assert!((snap.translation[1]).abs() < 1e-4, "{:?}", snap.translation);
    assert!((snap.rotation_deg[2] - 180.0).abs() < 1e-4, "{:?}", snap.rotation_deg);

    // Pivot may be driven by expressions.
    set_param(&mut e, "px", 30.0);
    e.execute(Command::Transform {
        doc: 1,
        entity: id,
        translation: None,
        rotation_deg: Some([num(0.0), num(0.0), num(-90.0)]),
        scale: None,
        compose: true,
        pivot: Some([Scalar::Expression("px".into()), num(0.0), num(0.0)]),
    })
    .unwrap();
    let snap = entity_snapshot(&mut e, id);
    // Orbit (-10,0) around (30,0) by -90 degrees -> (30,40).
    assert!((snap.translation[0] - 30.0).abs() < 1e-4, "{:?}", snap.translation);
    assert!((snap.translation[1] - 40.0).abs() < 1e-4, "{:?}", snap.translation);
}

#[test]
fn errors_are_helpful() {
    let mut e = engine();
    assert!(matches!(
        e.execute(Command::AddBox {
            doc: 99,
            name: "x".into(),
            center: vec3(0.0),
            size: vec3(1.0),
            color: None,
        }),
        Err(Error::UnknownDocument(99))
    ));
    assert!(matches!(
        e.execute(Command::AddBox {
            doc: 1,
            name: "x".into(),
            center: vec3(0.0),
            size: [num(0.0), num(1.0), num(1.0)],
            color: None,
        }),
        Err(Error::Invalid(_))
    ));
}

// --- M4: booleans + export -------------------------------------------------

/// Two overlapping unit boxes fused: volume must be less than the sum,
/// result placed at its bbox center, sources kept.
#[test]
fn boolean_union_fuses_overlapping_solids() {
    let mut e = engine();
    let a = match e.execute(Command::AddBox {
        doc: 1, name: "a".into(), center: vec3(0.0), size: vec3(10.0), color: None,
    }).unwrap() {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    let b = match e.execute(Command::AddBox {
        doc: 1, name: "b".into(), center: [num(5.0), num(0.0), num(0.0)], size: vec3(10.0), color: None,
    }).unwrap() {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    let u = match e.execute(Command::Boolean {
        doc: 1,
        op: wright_protocol::BooleanOp::Union,
        entities: vec![a, b],
        name: Some("fused".into()),
        color: None,
    }).unwrap() {
        CommandResult::EntityCreated { entity, mesh, .. } => (entity, mesh),
        r => panic!("unexpected result {r:?}"),
    };
    let (uid, mesh) = u;
    assert_eq!(uid, 3, "deterministic: next id after two boxes");
    assert!(!mesh.positions.is_empty());
    assert!(!mesh.indices.is_empty());
    // Bounding box: two 10mm boxes offset by 5 on x → x extent 15.
    let xs: Vec<f64> = mesh.positions.iter().map(|p| p[0] as f64).collect();
    let xext = xs.iter().cloned().fold(f64::MIN, f64::max) - xs.iter().cloned().fold(f64::MAX, f64::min);
    assert!((xext - 15.0).abs() < 1e-4, "expected x extent 15, got {xext}");
    // Sources still exist.
    match e.execute(Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { entities, .. } => assert_eq!(entities.len(), 3),
        r => panic!("unexpected result {r:?}"),
    }
}

/// Box minus overlapping sphere: a carved pocket, watertight, smaller.
#[test]
fn boolean_difference_carves() {
    let mut e = engine();
    let a = match e.execute(Command::AddBox {
        doc: 1, name: "block".into(), center: vec3(0.0), size: vec3(20.0), color: None,
    }).unwrap() {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    let b = match e.execute(Command::AddSphere {
        doc: 1, name: "ball".into(), center: [num(0.0), num(0.0), num(10.0)], radius: num(6.0), segments: None, color: None,
    }).unwrap() {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    match e.execute(Command::Boolean {
        doc: 1,
        op: wright_protocol::BooleanOp::Difference,
        entities: vec![a, b],
        name: None,
        color: None,
    }).unwrap() {
        CommandResult::EntityCreated { mesh, .. } => {
            assert!(!mesh.positions.is_empty());
            // Top face must be carved open: some vertex below z=5 would
            // be wrong, but a hole means the max z < 10 (flat top) for
            // interior verts. Simplest robust check: fewer triangles
            // than the plain box would have after a full union, and the
            // result has more tris than a bare box (carved surfaces).
            assert!(mesh.indices.len() / 3 > 12, "carving must add surface");
        },
        r => panic!("unexpected result {r:?}"),
    }
}

/// The parametric payoff: parameters flow *through* boolean results.
#[test]
fn boolean_replays_parametrically() {
    let mut e = engine();
    e.execute(Command::SetParameter {
        doc: 1, name: "wall".into(), value: num(2.0), description: None,
                min: None,
        max: None,
        step: None,
        unit: None,
        derived: false,
    }).unwrap();
    let a = match e.execute(Command::AddBox {
        doc: 1, name: "outer".into(), center: vec3(0.0), size: [Scalar::Expression("wall*10".into()), num(10.0), num(10.0)], color: None,
    }).unwrap() {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    let b = match e.execute(Command::AddBox {
        doc: 1, name: "inner".into(), center: vec3(0.0), size: [num(6.0), num(6.0), num(6.0)], color: None,
    }).unwrap() {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    // Hollow the wall: difference → a tube with wall thickness.
    let uid = match e.execute(Command::Boolean {
        doc: 1,
        op: wright_protocol::BooleanOp::Difference,
        entities: vec![a, b],
        name: Some("tube".into()),
        color: None,
    }).unwrap() {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    // Grow the wall: replay re-runs the boolean with new operand sizes.
    e.execute(Command::SetParameter {
        doc: 1, name: "wall".into(), value: num(4.0), description: None,
                min: None,
        max: None,
        step: None,
        unit: None,
        derived: false,
    }).unwrap();
    match e.execute(Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { entities, .. } => {
            let ids: Vec<u64> = entities.iter().map(|x| x.id).collect();
            assert_eq!(ids, vec![a, b, uid], "replay must reuse identical ids through booleans");
            let tube = entities.iter().find(|x| x.id == uid).unwrap();
            let xs: Vec<f64> = tube.mesh.as_ref().unwrap().positions.iter().map(|p| p[0] as f64).collect();
            let xext = xs.iter().cloned().fold(f64::MIN, f64::max) - xs.iter().cloned().fold(f64::MAX, f64::min);
            assert!((xext - 40.0).abs() < 1e-4, "tube regenerated with wall=4 → x extent 40, got {xext}");
        },
        r => panic!("unexpected result {r:?}"),
    }
}

/// Undo after a boolean restores the exact pre-boolean scene.
#[test]
fn undo_restores_boolean() {
    let mut e = engine();
    let ids: Vec<u64> = [(0.0, "a"), (3.0, "b")]
        .iter()
        .map(|&(x, n)| match e.execute(Command::AddBox {
            doc: 1, name: n.into(), center: [num(x), num(0.0), num(0.0)], size: vec3(10.0), color: None,
        }).unwrap() {
            CommandResult::EntityCreated { entity, .. } => entity,
            r => panic!("unexpected result {r:?}"),
        })
        .collect();
    let [a, b] = [ids[0], ids[1]];
    let uid = match e.execute(Command::Boolean {
        doc: 1, op: wright_protocol::BooleanOp::Union, entities: vec![a, b],
        name: None, color: None,
    }).unwrap() {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    e.execute(Command::Undo { doc: 1 }).unwrap();
    match e.execute(Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { entities, .. } => {
            assert_eq!(entities.len(), 2, "undo must remove the boolean entity");
            assert!(entities.iter().all(|x| x.id != uid));
        },
        r => panic!("unexpected result {r:?}"),
    }
    e.execute(Command::Redo { doc: 1 }).unwrap();
    match e.execute(Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { entities, .. } => assert_eq!(entities.len(), 3),
        r => panic!("unexpected result {r:?}"),
    }
}

/// Same program, two engines → identical boolean meshes (kernel
/// determinism, the property the parametric replay depends on).
#[test]
fn boolean_results_are_deterministic() {
    let build = |e: &mut Engine| {
        let a = match e.execute(Command::AddSphere {
            doc: 1, name: "a".into(), center: vec3(0.0), radius: num(10.0), segments: None, color: None,
        }).unwrap() {
            CommandResult::EntityCreated { entity, .. } => entity,
            r => panic!("unexpected result {r:?}"),
        };
        let b = match e.execute(Command::AddCylinder {
            doc: 1, name: "b".into(), center: vec3(0.0), radius: num(3.0), height: num(30.0), segments: None, color: None,
        }).unwrap() {
            CommandResult::EntityCreated { entity, .. } => entity,
            r => panic!("unexpected result {r:?}"),
        };
        match e.execute(Command::Boolean {
            doc: 1, op: wright_protocol::BooleanOp::Union, entities: vec![a, b],
            name: None, color: None,
        }).unwrap() {
            CommandResult::EntityCreated { mesh, .. } => mesh,
            r => panic!("unexpected result {r:?}"),
        }
    };
    let mut e1 = engine();
    let mut e2 = engine();
    let m1 = build(&mut e1);
    let m2 = build(&mut e2);
    assert_eq!(m1.positions, m2.positions, "bit-identical positions");
    assert_eq!(m1.indices, m2.indices, "bit-identical topology");
}

#[test]
fn boolean_warns_about_a_self_intersecting_result_and_names_the_suspect_input() {
    let mut e = engine();
    let plate = match e
        .execute(Command::AddBox {
            doc: 1,
            name: "plate".into(),
            center: vec3(0.0),
            size: [num(20.0), num(20.0), num(5.0)],
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    let arm = match e
        .execute(Command::AddBox {
            doc: 1,
            name: "arm".into(),
            center: [num(15.0), num(0.0), num(0.0)],
            size: [num(20.0), num(20.0), num(5.0)],
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    e.execute(Command::Chamfer {
        doc: 1,
        entity: plate,
        distance: num(0.4),
        distance2: None,
        edges: None,
        min_angle_deg: None,
        dry_run: false,
    })
    .unwrap();

    // Seed the boolean's feature-cache slot with a crossing result so this
    // test exercises the warning path deterministically, without depending on
    // the kernel stumbling into a particular degenerate union.
    let (key, step) = {
        let d = e.doc_for_test(1);
        let inputs: Vec<_> = [plate, arm]
            .iter()
            .map(|&id| {
                let ent = d.state.entities.get(&id).unwrap();
                (ent.geom_key, ent.translation, ent.rotation_deg, ent.scale)
            })
            .collect();
        (crate::rebuild::boolean_key(BooleanOp::Union, &inputs), d.state.program.len())
    };
    let a = geo::box_mesh([4.0, 4.0, 2.0]);
    let mut b = a.clone();
    for p in &mut b.positions {
        p[0] += 1.0;
    }
    let base = a.positions.len() as u32;
    let mut crossing = a;
    crossing.positions.extend_from_slice(&b.positions);
    crossing.normals.extend_from_slice(&b.normals);
    crossing.indices.extend(b.indices.iter().map(|&i| i + base));
    e.docs.get_mut(&1).unwrap().cache.put(
        Some(step),
        key,
        crate::rebuild::CachedGeometry {
            mesh: crossing,
            volume: None,
            edges: None,
            center: Some([0.0; 3]),
        },
    );

    let union = e
        .execute(Command::Boolean {
            doc: 1,
            op: BooleanOp::Union,
            entities: vec![plate, arm],
            name: Some("body".into()),
            color: None,
        })
        .unwrap();
    match union {
        CommandResult::EntityCreated { warnings, .. } => {
            assert_eq!(warnings.len(), 1, "{warnings:?}");
            let w = &warnings[0];
            assert!(w.contains("self-intersects"), "{w}");
            assert!(w.contains("input 1 (entity 1 'plate', box; chamfer at step 2"), "{w}");
            assert!(w.contains("distance=0.4"), "{w}");
            assert!(w.contains("only"), "{w}");
            assert!(!w.contains("'arm'"), "{w}");
        },
        r => panic!("unexpected result {r:?}"),
    }

    // `validate` repeats the attribution for an existing Boolean entity.
    match e
        .execute(Command::Validate {
            doc: 1,
            entities: None,
            min_wall_mm: None,
            overhang_angle_deg: None,
            layer_height_mm: None,
            min_feature_mm: None,
            bridge_angle_deg: None,
        })
        .unwrap()
    {
        CommandResult::Validated { warnings, .. } => {
            assert!(
                warnings.iter().any(|w| w.contains("'body'")
                    && w.contains("input 1")
                    && w.contains("'plate'")
                    && w.contains("chamfer at step 2")),
                "{warnings:?}"
            );
        },
        r => panic!("unexpected result {r:?}"),
    }
}

#[test]
fn boolean_warns_about_degenerate_result_triangles_and_validate_repeats_it() {
    let mut e = engine();
    let plate = match e
        .execute(Command::AddBox {
            doc: 1,
            name: "plate".into(),
            center: vec3(0.0),
            size: [num(20.0), num(20.0), num(5.0)],
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    let arm = match e
        .execute(Command::AddBox {
            doc: 1,
            name: "arm".into(),
            center: [num(15.0), num(0.0), num(0.0)],
            size: [num(20.0), num(20.0), num(5.0)],
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };

    // Seed the boolean's feature-cache slot with a clean box plus one
    // collapsed triangle so this test exercises the warning path
    // deterministically, without depending on the kernel stumbling into a
    // particular coplanar union.
    let (key, step) = {
        let d = e.doc_for_test(1);
        let inputs: Vec<_> = [plate, arm]
            .iter()
            .map(|&id| {
                let ent = d.state.entities.get(&id).unwrap();
                (ent.geom_key, ent.translation, ent.rotation_deg, ent.scale)
            })
            .collect();
        (crate::rebuild::boolean_key(BooleanOp::Union, &inputs), d.state.program.len())
    };
    let mut degenerate = geo::box_mesh([4.0, 4.0, 2.0]);
    degenerate.indices.extend_from_slice(&[0, 0, 1]);
    e.docs.get_mut(&1).unwrap().cache.put(
        Some(step),
        key,
        crate::rebuild::CachedGeometry {
            mesh: degenerate,
            volume: None,
            edges: None,
            center: Some([0.0; 3]),
        },
    );

    let union = e
        .execute(Command::Boolean {
            doc: 1,
            op: BooleanOp::Union,
            entities: vec![plate, arm],
            name: Some("body".into()),
            color: None,
        })
        .unwrap();
    match union {
        CommandResult::EntityCreated { warnings, .. } => {
            assert_eq!(warnings.len(), 1, "{warnings:?}");
            let w = &warnings[0];
            assert!(w.contains("boolean result has 1 degenerate triangle(s)"), "{w}");
            assert!(w.contains("coplanar/coincident face"), "{w}");
            assert!(w.contains("trim it flush with a cutter"), "{w}");
        },
        r => panic!("unexpected result {r:?}"),
    }

    // `validate` repeats the warning for an existing Boolean entity.
    match e
        .execute(Command::Validate {
            doc: 1,
            entities: None,
            min_wall_mm: None,
            overhang_angle_deg: None,
            layer_height_mm: None,
            min_feature_mm: None,
            bridge_angle_deg: None,
        })
        .unwrap()
    {
        CommandResult::Validated { warnings, .. } => {
            assert!(
                warnings.iter().any(|w| w.contains("'body'")
                    && w.contains("1 degenerate triangle(s)")
                    && w.contains("trim it flush with a cutter")),
                "{warnings:?}"
            );
        },
        r => panic!("unexpected result {r:?}"),
    }
}

/// Headless render: valid PNG bytes, echoed dimensions, deterministic.
#[test]
fn render_offscreen_produces_valid_deterministic_png() {
    let mut e = engine();
    e.execute(Command::AddBox {
        doc: 1, name: "cube".into(), center: vec3(0.0), size: vec3(10.0), color: None,
    }).unwrap();

    let render = |e: &mut Engine, path: Option<String>| {
        match e.execute(Command::RenderOffscreen {
            doc: 1,
            width: Some(160),
            height: Some(120),
            eye: Some([40.0, -60.0, 50.0]),
            target: Some([0.0, 0.0, 0.0]),
            up: None,
            fov_deg: None,
            ortho: None,
            background: None,
            path,
            include_hidden: false,
            entities: None,
            poses: None,
        }).unwrap() {
            CommandResult::Rendered { width, height, png_base64, path, .. } => (width, height, png_base64, path),
            r => panic!("unexpected result {r:?}"),
        }
    };
    let (w, h, b64_1, _) = render(&mut e, None);
    assert_eq!((w, h), (160, 120));
    assert!(!b64_1.is_empty());

    // File write: parse the PNG structure straight off disk.
    let path = std::env::temp_dir().join("wright_test_render.png");
    let (_, _, _, written) = render(&mut e, Some(path.to_string_lossy().into_owned()));
    let bytes = std::fs::read(&path).unwrap();
    assert_eq!(written.as_deref(), Some(path.to_string_lossy().as_ref()));
    assert!(bytes.starts_with(&[0x89, b'P', b'N', b'G', 0x0D, 0x0A, 0x1A, 0x0A]), "missing PNG signature");
    // IHDR width/height: big-endian u32 at offsets 16 and 20.
    let iw = u32::from_be_bytes([bytes[16], bytes[17], bytes[18], bytes[19]]);
    let ih = u32::from_be_bytes([bytes[20], bytes[21], bytes[22], bytes[23]]);
    assert_eq!((iw, ih), (160, 120));

    // Same scene + camera → bit-identical output.
    let (_, _, b64_2, _) = render(&mut e, None);
    assert_eq!(b64_1, b64_2, "renders must be bit-identical");
    let _ = std::fs::remove_file(&path);
}

/// Auto-framed camera on an empty document must not panic.
#[test]
fn render_offscreen_empty_scene_is_fine() {
    let mut e = engine();
    match e.execute(Command::RenderOffscreen {
        doc: 1, width: None, height: None, eye: None, target: None,
        up: None, fov_deg: None, ortho: None, background: None, path: None,
        include_hidden: false, entities: None, poses: None,
    }).unwrap() {
        CommandResult::Rendered { width, height, .. } => {
            assert_eq!((width, height), (800, 600));
        },
        r => panic!("unexpected result {r:?}"),
    }
}

#[test]
fn render_offscreen_entity_filter_and_pose_overrides_are_render_only() {
    let mut e = engine();
    let a = add_box(&mut e, [0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let b = add_box(&mut e, [30.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    e.execute(Command::Transform {
        doc: 1,
        entity: b,
        translation: Some([num(30.0), num(0.0), num(0.0)]),
        rotation_deg: Some([num(0.0), num(0.0), num(90.0)]),
        scale: Some([num(1.0), num(1.0), num(1.0)]),
        compose: false,
    pivot: None,
    })
    .unwrap();
    let program_len = match e.execute(Command::GetProgram { doc: 1 }).unwrap() {
        CommandResult::Program { program, .. } => program.len(),
        r => panic!("unexpected result {r:?}"),
    };
    let before_b = entity_snapshot(&mut e, b);
    let render = |e: &mut Engine,
                  entities: Option<Vec<EntityId>>,
                  poses: Option<BTreeMap<EntityId, RenderPose>>| {
        e.execute(Command::RenderOffscreen {
            doc: 1,
            width: Some(160),
            height: Some(120),
            eye: Some([15.0, -80.0, 25.0]),
            target: Some([15.0, 0.0, 0.0]),
            up: None,
            fov_deg: None,
            ortho: Some(true),
            background: Some([1.0, 1.0, 1.0, 1.0]),
            path: None,
            include_hidden: false,
            entities,
            poses,
        })
        .unwrap()
    };
    let rendered = |result: CommandResult| match result {
        CommandResult::Rendered { png_base64, entities, poses, .. } => {
            (png_base64, entities, poses)
        },
        r => panic!("unexpected result {r:?}"),
    };

    let (all_png, all_entities, all_poses) = rendered(render(&mut e, None, None));
    assert!(all_entities.is_none());
    assert!(all_poses.is_none());

    // Entity filter: draw one box, and echo the requested ids in sorted order.
    let (a_png, a_entities, _) = rendered(render(&mut e, Some(vec![a]), None));
    assert_eq!(a_entities, Some(vec![a]));
    assert_ne!(a_png, all_png, "entity filter must change the image");
    let (a_png_2, _, _) = rendered(render(&mut e, Some(vec![a]), None));
    assert_eq!(a_png, a_png_2, "filtered renders are deterministic");
    let (both_png, both_entities, _) =
        rendered(render(&mut e, Some(vec![b, a, a]), None));
    assert_eq!(both_entities, Some(vec![a, b]));
    assert_eq!(both_png, all_png, "naming both boxes matches the full render");

    // Pose override: translation replaces only that component; rotation and
    // scale keep the entity's values. The result echoes the resolved pose.
    let mut poses = BTreeMap::new();
    poses.insert(
        b,
        RenderPose {
            translation: Some([0.0, 0.0, 0.0]),
            rotation_deg: None,
            scale: None,
        },
    );
    let (posed_png, _, echoed) = rendered(render(&mut e, None, Some(poses)));
    assert_ne!(posed_png, all_png, "pose override must change the image");
    let applied = echoed.expect("resolved poses are echoed").remove(&b).unwrap();
    assert_eq!(applied.translation, Some([0.0, 0.0, 0.0]));
    assert_eq!(applied.rotation_deg, Some([0.0, 0.0, 90.0]));
    assert_eq!(applied.scale, Some([1.0, 1.0, 1.0]));

    // Render overrides change no model state or program steps.
    let (all_again, _, _) = rendered(render(&mut e, None, None));
    assert_eq!(all_again, all_png, "render must not leave a pose behind");
    let after_b = entity_snapshot(&mut e, b);
    assert_eq!(after_b.translation, before_b.translation);
    assert_eq!(after_b.rotation_deg, before_b.rotation_deg);
    assert_eq!(after_b.transform, before_b.transform);
    let program_len_after = match e.execute(Command::GetProgram { doc: 1 }).unwrap() {
        CommandResult::Program { program, .. } => program.len(),
        r => panic!("unexpected result {r:?}"),
    };
    assert_eq!(program_len_after, program_len);

    // Errors name the bad id / field.
    let missing = e
        .execute(Command::RenderOffscreen {
            doc: 1,
            width: None,
            height: None,
            eye: None,
            target: None,
            up: None,
            fov_deg: None,
            ortho: None,
            background: None,
            path: None,
            include_hidden: false,
            entities: Some(vec![999]),
            poses: None,
        })
        .unwrap_err()
        .to_string();
    assert!(missing.contains("has no entity 999"), "{missing}");
    let mut bad_poses = BTreeMap::new();
    bad_poses.insert(
        b,
        RenderPose {
            translation: Some([f64::NAN, 0.0, 0.0]),
            rotation_deg: None,
            scale: None,
        },
    );
    let bad = e
        .execute(Command::RenderOffscreen {
            doc: 1,
            width: None,
            height: None,
            eye: None,
            target: None,
            up: None,
            fov_deg: None,
            ortho: None,
            background: None,
            path: None,
            include_hidden: false,
            entities: None,
            poses: Some(bad_poses),
        })
        .unwrap_err()
        .to_string();
    assert!(bad.contains("non-finite translation"), "{bad}");
}

// --- M25: visual verification -------------------------------------------

fn render_reference(e: &mut Engine, doc: DocId, view: &str, path: &Path) {
    let (eye, up) = match view {
        "front" => ([0.0, -200.0, 10.0], [0.0, 0.0, 1.0]),
        "top" => ([0.0, 0.0, 210.0], [0.0, 1.0, 0.0]),
        "right" => ([200.0, 0.0, 10.0], [0.0, 0.0, 1.0]),
        _ => panic!("test view {view}"),
    };
    e.execute(Command::RenderOffscreen {
        doc,
        width: Some(256),
        height: Some(256),
        eye: Some(eye),
        target: Some([0.0, 0.0, 10.0]),
        up: Some(up),
        fov_deg: None,
        ortho: Some(true),
        background: None,
        path: Some(path.to_string_lossy().into_owned()),
        include_hidden: false,
        entities: None,
        poses: None,
    })
    .unwrap();
}

#[test]
fn compare_render_image_score_and_calibration() {
    let mut e = engine();
    e.execute(Command::AddBox {
        doc: 1,
        name: "plate".into(),
        center: [num(0.0), num(0.0), num(10.0)],
        size: [num(40.0), num(30.0), num(20.0)],
        color: None,
    })
    .unwrap();
    let path = std::env::temp_dir().join("wright_m25_front.png");
    render_reference(&mut e, 1, "front", &path);
    let reference = path.to_string_lossy().into_owned();

    let report = match e
        .execute(Command::CompareRender {
            doc: 1,
            reference: Some(reference.clone()),
            view: Some("front".into()),
            views: None,
            size: Some(256),
            regions: None,
            tolerance: None,
            min_iou: None,
            volumetric: None,
        })
        .unwrap()
    {
        CommandResult::RenderCompared {
            views,
            iou,
            passed,
            needs_calibration,
            min_iou,
            worst_view,
            volumes,
            ..
        } => {
            assert_eq!(views.len(), 1);
            assert_eq!(views[0].reference_kind, "image");
            assert_eq!(views[0].reference_width, Some(256));
            assert!(views[0].iou > 0.97, "same render should match: {}", views[0].iou);
            assert!(iou > 0.97);
            assert!(min_iou > 0.97);
            assert_eq!(worst_view, "front");
            assert!(passed);
            assert!(needs_calibration, "an image reference has no scale yet");
            assert!(volumes.is_empty());
            let size = views[0].model_size_mm.expect("ortho model size");
            assert!((size.width - 40.0).abs() < 0.5, "{size:?}");
            assert!((size.height - 20.0).abs() < 0.5, "{size:?}");
            assert!(views[0].reference_size_mm.is_none());
            views
        },
        r => panic!("unexpected result {r:?}"),
    };
    assert!(e.calibrations.get(&1).is_none());

    // Use the silhouette's known 40 mm width as the two calibration points.
    let bbox = &report[0].reference_bbox;
    let a = [bbox.x as f64, bbox.y as f64];
    let b = [(bbox.x + bbox.width) as f64, bbox.y as f64];
    let calibrated = match e
        .execute(Command::SetCalibration {
            doc: 1,
            reference: Some(reference.clone()),
            a: Some(a),
            b: Some(b),
            length_mm: Some(40.0),
            pixels: None,
            mm_per_px: None,
            clear: false,
        })
        .unwrap()
    {
        CommandResult::Calibrated { cleared, mm_per_px, image, source, .. } => {
            assert!(!cleared);
            let scale = mm_per_px.expect("scale");
            assert!((scale - 40.0 / bbox.width as f64).abs() < 1e-12);
            assert_eq!(source.as_deref(), Some("two_points"));
            let image = image.expect("reference image info");
            assert_eq!((image.width, image.height), (256, 256));
            image
        },
        r => panic!("unexpected result {r:?}"),
    };
    assert!(calibrated.width_mm > 0.0);

    let report = match e
        .execute(Command::CompareRender {
            doc: 1,
            reference: Some(reference),
            view: Some("front".into()),
            views: None,
            size: Some(256),
            regions: None,
            tolerance: None,
            min_iou: None,
            volumetric: None,
        })
        .unwrap()
    {
        CommandResult::RenderCompared { views, needs_calibration, .. } => {
            assert!(!needs_calibration);
            let size = views[0].reference_size_mm.expect("calibrated reference size");
            assert!((size.width - 40.0).abs() < 0.5, "{size:?}");
            let delta = views[0].size_delta_mm.expect("delta");
            assert!(delta.width.abs() < 0.5, "{delta:?}");
            views
        },
        r => panic!("unexpected result {r:?}"),
    };
    assert_eq!(report[0].reference_kind, "image");

    // Clearing forgets the scale again.
    match e
        .execute(Command::SetCalibration {
            doc: 1,
            reference: None,
            a: None,
            b: None,
            length_mm: None,
            pixels: None,
            mm_per_px: None,
            clear: true,
        })
        .unwrap()
    {
        CommandResult::Calibrated { cleared, mm_per_px, .. } => {
            assert!(cleared);
            assert!(mm_per_px.is_none());
        },
        r => panic!("unexpected result {r:?}"),
    }
    assert!(e.calibrations.get(&1).is_none());
    let _ = std::fs::remove_file(&path);
}

#[test]
fn compare_render_multi_view_and_mesh_volume() {
    let mut e = engine();
    let id = match e
        .execute(Command::AddBox {
            doc: 1,
            name: "plate".into(),
            center: [num(0.0), num(0.0), num(10.0)],
            size: [num(40.0), num(30.0), num(20.0)],
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    let front = std::env::temp_dir().join("wright_m25_multi_front.png");
    let top = std::env::temp_dir().join("wright_m25_multi_top.png");
    render_reference(&mut e, 1, "front", &front);
    render_reference(&mut e, 1, "top", &top);

    match e
        .execute(Command::CompareRender {
            doc: 1,
            reference: None,
            view: None,
            views: Some(vec![
                CompareView {
                    view: "front".into(),
                    reference: Some(front.to_string_lossy().into_owned()),
                },
                CompareView {
                    view: "top".into(),
                    reference: Some(top.to_string_lossy().into_owned()),
                },
            ]),
            size: Some(192),
            regions: Some(4),
            tolerance: None,
            min_iou: Some(0.9),
            volumetric: None,
        })
        .unwrap()
    {
        CommandResult::RenderCompared { views, iou, min_iou, passed, .. } => {
            assert_eq!(views.len(), 2);
            assert!(views.iter().all(|v| v.iou > 0.97));
            assert!(views[0].regions.len() == 16);
            assert!(iou >= min_iou);
            assert!(passed);
        },
        r => panic!("unexpected result {r:?}"),
    }

    // A mesh reference is compared by silhouette *and* volume.
    let stl = std::env::temp_dir().join("wright_m25_reference.stl");
    match e
        .execute(Command::ExportStl {
            doc: 1,
            path: stl.to_string_lossy().into_owned(),
            entities: Some(vec![id]),
                        config: None,
        })
        .unwrap()
    {
        CommandResult::StlExported { tris, .. } => assert_eq!(tris, 12),
        r => panic!("unexpected result {r:?}"),
    }
    match e
        .execute(Command::CompareRender {
            doc: 1,
            reference: Some(stl.to_string_lossy().into_owned()),
            view: Some("front".into()),
            views: None,
            size: Some(192),
            regions: None,
            tolerance: None,
            min_iou: None,
            volumetric: None,
        })
        .unwrap()
    {
        CommandResult::RenderCompared { views, volumes, needs_calibration, .. } => {
            assert_eq!(views[0].reference_kind, "mesh");
            assert!(!needs_calibration, "a mesh reference carries its own scale");
            assert_eq!(volumes.len(), 1);
            let volume = &volumes[0];
            assert!((volume.model_mm3 - 40.0 * 30.0 * 20.0).abs() < 1.0);
            assert!((volume.reference_mm3 - volume.model_mm3).abs() < 1.0);
            assert!((volume.ratio.unwrap() - 1.0).abs() < 1e-6);
            assert!((volume.reference_size_mm.x - 40.0).abs() < 0.01);
            let size = views[0].reference_size_mm.expect("mesh reference size");
            assert!((size.width - 40.0).abs() < 0.5, "{size:?}");
        },
        r => panic!("unexpected result {r:?}"),
    }
    match e
        .execute(Command::CompareRender {
            doc: 1,
            reference: Some(stl.to_string_lossy().into_owned()),
            view: Some("front".into()),
            views: None,
            size: Some(96),
            regions: None,
            tolerance: None,
            min_iou: None,
            volumetric: Some(false),
        })
        .unwrap()
    {
        CommandResult::RenderCompared { volumes, views, .. } => {
            assert!(volumes.is_empty(), "volumetric:false skips the volume table");
            assert_eq!(views[0].reference_kind, "mesh");
        },
        r => panic!("unexpected result {r:?}"),
    }
    let _ = std::fs::remove_file(&front);
    let _ = std::fs::remove_file(&top);
    let _ = std::fs::remove_file(&stl);
}
#[test]
fn compare_render_rejects_blank_references_and_bad_views() {
    let mut e = engine();
    e.execute(Command::AddBox {
        doc: 1,
        name: "plate".into(),
        center: vec3(0.0),
        size: vec3(20.0),
        color: None,
    })
    .unwrap();
    let empty = std::env::temp_dir().join("wright_m25_empty.png");
    match e.execute(Command::RenderOffscreen {
        doc: 1,
        width: Some(128),
        height: Some(128),
        eye: Some([0.0, 0.0, 200.0]),
        target: Some([0.0, 0.0, 0.0]),
        up: Some([0.0, 1.0, 0.0]),
        fov_deg: None,
        ortho: Some(true),
        background: None,
        path: Some(empty.to_string_lossy().into_owned()),
        include_hidden: false,
        entities: None,
        poses: None,
    }) {
        Ok(_) => {},
        Err(_) => panic!("render failed"),
    }
    // The render above has the box; make a truly blank one from a second
    // document instead.
    e.execute(Command::CreateDocument { name: "empty".into(), doc: None, units: None }).unwrap();
    let blank = std::env::temp_dir().join("wright_m25_blank.png");
    e.execute(Command::RenderOffscreen {
        doc: 2,
        width: Some(64),
        height: Some(64),
        eye: None,
        target: None,
        up: None,
        fov_deg: None,
        ortho: Some(true),
        background: None,
        path: Some(blank.to_string_lossy().into_owned()),
        include_hidden: false,
        entities: None,
        poses: None,
    })
    .unwrap();
    let err = e
        .execute(Command::CompareRender {
            doc: 1,
            reference: Some(blank.to_string_lossy().into_owned()),
            view: Some("front".into()),
            views: None,
            size: None,
            regions: None,
            tolerance: None,
            min_iou: None,
            volumetric: None,
        })
        .unwrap_err()
        .to_string();
    assert!(err.contains("no foreground"), "{err}");

    let err = e
        .execute(Command::CompareRender {
            doc: 1,
            reference: Some(empty.to_string_lossy().into_owned()),
            view: Some("diagonal".into()),
            views: None,
            size: None,
            regions: None,
            tolerance: None,
            min_iou: None,
            volumetric: None,
        })
        .unwrap_err()
        .to_string();
    assert!(err.contains("unknown view"), "{err}");
    let _ = std::fs::remove_file(&empty);
    let _ = std::fs::remove_file(&blank);
}

/// The STL test from M4, kept near the render tests for symmetry.
#[test]
fn stl_export_writes_valid_binary() {


    let mut e = engine();
    let id = match e.execute(Command::AddBox {
        doc: 1, name: "cube".into(), center: vec3(0.0), size: vec3(10.0), color: None,
    }).unwrap() {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    // Move it so world-space export must apply the transform.
    e.execute(Command::Transform {
        doc: 1, entity: id, translation: Some([num(100.0), num(0.0), num(0.0)]),
        rotation_deg: None, scale: None,
        compose: false,
    pivot: None,
    }).unwrap();

    let path = std::env::temp_dir().join("wright_test_export.stl");
    let path_str = path.to_string_lossy().into_owned();
    match e.execute(Command::ExportStl { doc: 1, path: path_str.clone(), entities: None, config: None }).unwrap() {
        CommandResult::StlExported { tris, bytes, path: resolved, .. } => {
            assert_eq!(tris, 12);
            assert_eq!(bytes, 84 + 12 * 50);
            assert!(resolved.ends_with("wright_test_export.stl"));
        },
        r => panic!("unexpected result {r:?}"),
    }
    let data = std::fs::read(&path).unwrap();
    assert_eq!(data.len(), 84 + 12 * 50);
    assert!(!data.starts_with(b"solid"), "binary STL must not start with 'solid'");
    let count = u32::from_le_bytes([data[80], data[81], data[82], data[83]]);
    assert_eq!(count, 12);
    // First triangle's first vertex: 84-byte header + 12-byte face
    // normal → x at byte 96. Must be in world space (x ≈ 95..105).
    let x = f32::from_le_bytes([data[96], data[97], data[98], data[99]]);
    assert!((95.0..=105.0).contains(&x), "expected world-space x near 100, got {x}");
    let _ = std::fs::remove_file(&path);
}

/// 3MF is the multi-object format: names, colors and millimeters survive.
#[test]
fn threemf_export_writes_a_multi_object_package() {
    let mut e = engine();
    let base = match e
        .execute(Command::AddBox {
            doc: 1,
            name: "red base".into(),
            center: vec3(0.0),
            size: vec3(10.0),
            color: Some([1.0, 0.0, 0.0, 1.0]),
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    e.execute(Command::Transform {
        doc: 1,
        entity: base,
        translation: Some([num(100.0), num(0.0), num(0.0)]),
        rotation_deg: None,
        scale: None,
        compose: false,
    pivot: None,
    })
    .unwrap();
    e.execute(Command::AddBox {
        doc: 1,
        name: "grey boss".into(),
        center: vec3(0.0),
        size: vec3(10.0),
        color: None,
    })
    .unwrap();

    let path = std::env::temp_dir().join("wright_test_export.3mf");
    let path_str = path.to_string_lossy().into_owned();
    match e
        .execute(Command::Export3mf { doc: 1, path: path_str.clone(), entities: None, config: None })
        .unwrap()
    {
        CommandResult::ThreeMfExported { objects, tris, bytes, path: resolved, .. } => {
            assert_eq!(objects, 2);
            assert_eq!(tris, 24);
            assert!(resolved.ends_with("wright_test_export.3mf"));
            let data = std::fs::read(&path).unwrap();
            assert_eq!(bytes, data.len());
        },
        r => panic!("unexpected result {r:?}"),
    }
    let data = std::fs::read(&path).unwrap();
    assert!(data.starts_with(b"PK\x03\x04"), "3MF is a ZIP package");
    // Stored entries make the model XML visible in the raw package.
    let text = String::from_utf8_lossy(&data);
    assert!(text.contains("3D/3dmodel.model"));
    assert!(text.contains("unit=\"millimeter\""));
    assert!(text.contains("<metadata name=\"Application\">wright</metadata>"));
    assert_eq!(text.matches("<object ").count(), 2);
    assert_eq!(text.matches("<item ").count(), 2);
    assert!(text.contains("name=\"red base\""));
    assert!(text.contains("name=\"grey boss\""));
    assert!(text.contains("displaycolor=\"#FF0000FF\""));
    // World-space geometry, like STL: the translated base is at x≈100.
    assert!(text.contains("x=\"95\"") && text.contains("x=\"105\""));
    let _ = std::fs::remove_file(&path);
}

/// Sketches are skipped by 3MF too; sketch-only documents are an error,
/// not an empty package.
#[test]
fn threemf_skips_sketches() {
    let mut e = engine();
    let s = add_sketch(&mut e, "profile");
    add_line(&mut e, s, [0.0, 0.0], [10.0, 0.0]);
    let path = std::env::temp_dir().join("wright_sketch_only.3mf");
    let path_str = path.to_string_lossy().to_string();
    let err = e.execute(Command::Export3mf { doc: 1, path: path_str, entities: None, config: None });
    assert!(err.is_err(), "sketch-only export must fail with a hint");

    e.execute(Command::AddBox {
        doc: 1,
        name: "plate".into(),
        center: vec3(0.0),
        size: vec3(10.0),
        color: None,
    })
    .unwrap();
    let path = std::env::temp_dir().join("wright_sketch_and_box.3mf");
    let path_str = path.to_string_lossy().to_string();
    match e.execute(Command::Export3mf { doc: 1, path: path_str, entities: None, config: None }).unwrap() {
        CommandResult::ThreeMfExported { objects, tris, .. } => {
            assert_eq!(objects, 1);
            assert_eq!(tris, 12, "only the box's 12 triangles");
        },
        r => panic!("unexpected result {r:?}"),
    }
    let _ = std::fs::remove_file(&path);
}

// --- M18b: DXF / SVG 2D drawing export --------------------------------------

fn add_circle(
    e: &mut Engine,
    sketch: EntityId,
    center: [f64; 2],
    radius: f64,
    construction: bool,
) -> u64 {
    match e
        .execute(Command::AddSketchCircle {
            doc: 1,
            sketch,
            center: [num(center[0]), num(center[1])],
            radius: num(radius),
            construction,
        })
        .unwrap()
    {
        CommandResult::SketchElementCreated { element, .. } => element,
        r => panic!("unexpected result {r:?}"),
    }
}

fn add_arc(
    e: &mut Engine,
    sketch: EntityId,
    center: [f64; 2],
    radius: f64,
    start_deg: f64,
    end_deg: f64,
) -> u64 {
    match e
        .execute(Command::AddSketchArc {
            doc: 1,
            sketch,
            center: [num(center[0]), num(center[1])],
            radius: num(radius),
            start_deg: num(start_deg),
            end_deg: num(end_deg),
            construction: false,
        })
        .unwrap()
    {
        CommandResult::SketchElementCreated { element, .. } => element,
        r => panic!("unexpected result {r:?}"),
    }
}

fn add_construction_line(e: &mut Engine, sketch: EntityId, p1: [f64; 2], p2: [f64; 2]) {
    e.execute(Command::AddSketchLine {
        doc: 1,
        sketch,
        p1: [num(p1[0]), num(p1[1])],
        p2: [num(p2[0]), num(p2[1])],
        construction: true,
    })
    .unwrap();
}

#[test]
fn dxf_export_writes_layers_and_editable_curves() {
    let mut e = engine();
    let s = add_sketch(&mut e, "plate");
    add_line(&mut e, s, [0.0, 0.0], [40.0, 0.0]);
    add_line(&mut e, s, [40.0, 0.0], [40.0, 20.0]);
    add_line(&mut e, s, [40.0, 20.0], [0.0, 20.0]);
    add_line(&mut e, s, [0.0, 20.0], [0.0, 0.0]);
    add_construction_line(&mut e, s, [0.0, 0.0], [40.0, 20.0]);
    add_circle(&mut e, s, [10.0, 10.0], 3.0, false);
    add_arc(&mut e, s, [30.0, 10.0], 5.0, 0.0, 90.0);

    let (path, path_s) = temp_file("wright_dxf_sketch.dxf");
    match e
        .execute(Command::ExportDxf {
            doc: 1,
            path: path_s.clone(),
            entities: None,
            curves: CurveMode::Elements,
        })
        .unwrap()
    {
        CommandResult::DxfExported { entities, curves, bytes, path: resolved, .. } => {
            assert_eq!(entities, 1);
            assert_eq!(curves, 7, "4 lines + construction line + circle + arc");
            assert!(resolved.ends_with("wright_dxf_sketch.dxf"));
            assert_eq!(bytes, std::fs::read(&path).unwrap().len());
        },
        r => panic!("unexpected result {r:?}"),
    }

    let text = std::fs::read_to_string(&path).unwrap();
    assert!(text.starts_with("0\nSECTION\n2\nHEADER\n"));
    assert!(text.contains("9\n$ACADVER\n1\nAC1009\n"), "R12 header");
    assert!(text.contains("9\n$INSUNITS\n70\n4\n"), "millimeter units");
    assert!(text.contains("2\nplate_1\n"), "sketch layer");
    assert!(text.contains("2\nplate_1_construction\n"), "construction layer");
    assert!(text.contains("6\nDASHED\n"), "construction linetype");
    assert!(text.contains("2\nplate_1\n70\n0\n62\n7\n6\nCONTINUOUS\n"));
    assert_eq!(text.matches("\nLINE\n").count(), 5);
    assert_eq!(text.matches("\nARC\n").count(), 1);
    assert_eq!(text.matches("\nCIRCLE\n").count(), 1);
    assert_eq!(text.matches("\nPOLYLINE\n").count(), 0);
    assert!(text.trim_end().ends_with("EOF"));

    // Deterministic: a second export produces the same bytes.
    let (path2, path2_s) = temp_file("wright_dxf_sketch_2.dxf");
    e.execute(Command::ExportDxf {
        doc: 1,
        path: path2_s,
        entities: None,
        curves: CurveMode::Elements,
    })
    .unwrap();
    assert_eq!(std::fs::read(&path).unwrap(), std::fs::read(&path2).unwrap());
    let _ = std::fs::remove_file(path);
    let _ = std::fs::remove_file(path2);
}

#[test]
fn profiles_export_closed_loops_only() {
    let mut e = engine();
    let s = add_sketch(&mut e, "plate");
    add_line(&mut e, s, [0.0, 0.0], [40.0, 0.0]);
    add_line(&mut e, s, [40.0, 0.0], [40.0, 20.0]);
    add_line(&mut e, s, [40.0, 20.0], [0.0, 20.0]);
    add_line(&mut e, s, [0.0, 20.0], [0.0, 0.0]);
    add_circle(&mut e, s, [20.0, 10.0], 4.0, false);
    add_construction_line(&mut e, s, [0.0, 0.0], [40.0, 20.0]);

    let (path, path_s) = temp_file("wright_dxf_profile.dxf");
    match e
        .execute(Command::ExportDxf {
            doc: 1,
            path: path_s,
            entities: None,
            curves: CurveMode::Profiles,
        })
        .unwrap()
    {
        CommandResult::DxfExported { entities, curves, .. } => {
            assert_eq!(entities, 1);
            assert_eq!(curves, 2, "outer rectangle plus the hole");
        },
        r => panic!("unexpected result {r:?}"),
    }

    let text = std::fs::read_to_string(&path).unwrap();
    assert_eq!(text.matches("\nPOLYLINE\n").count(), 2);
    assert_eq!(text.matches("\nLINE\n").count(), 0);
    assert_eq!(text.matches("\nCIRCLE\n").count(), 0);
    assert!(text.contains("POLYLINE\n8\nplate_1_profile\n66\n1\n70\n1\n"));
    assert!(!text.contains("plate_1_construction\n70"), "construction is not a profile");
    let _ = std::fs::remove_file(&path);
}

#[test]
fn svg_export_flips_y_and_marks_construction() {
    let mut e = engine();
    let s = add_sketch(&mut e, "tile");
    add_line(&mut e, s, [0.0, 0.0], [10.0, 0.0]);
    add_line(&mut e, s, [10.0, 0.0], [10.0, 5.0]);
    add_line(&mut e, s, [10.0, 5.0], [0.0, 5.0]);
    add_line(&mut e, s, [0.0, 5.0], [0.0, 0.0]);
    add_construction_line(&mut e, s, [0.0, 0.0], [10.0, 5.0]);

    let (path, path_s) = temp_file("wright_export.svg");
    match e
        .execute(Command::ExportSvg {
            doc: 1,
            path: path_s,
            entities: None,
            curves: CurveMode::Elements,
        })
        .unwrap()
    {
        CommandResult::SvgExported { entities, curves, bytes, .. } => {
            assert_eq!(entities, 1);
            assert_eq!(curves, 5);
            assert_eq!(bytes, std::fs::read(&path).unwrap().len());
        },
        r => panic!("unexpected result {r:?}"),
    }

    let text = std::fs::read_to_string(&path).unwrap();
    assert!(text.starts_with("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<svg "));
    assert!(text.contains("width=\"12mm\" height=\"7mm\" viewBox=\"-1 -1 12 7\""),
        "1 mm padding and a millimeter viewBox:\n{text}");
    assert!(text.contains("<title>test</title>"));
    // Y is flipped: the bottom edge y=0 sits at the bottom of the viewBox.
    assert!(text.contains("<line x1=\"0\" y1=\"5\" x2=\"10\" y2=\"5\"/>"));
    assert!(text.contains("<line x1=\"10\" y1=\"0\" x2=\"0\" y2=\"0\"/>"));
    assert!(text.contains("data-layer=\"tile_1\" class=\"drawing\""));
    assert!(text.contains("data-layer=\"tile_1_construction\" class=\"construction\""));
    assert!(text.contains("stroke-dasharray=\"1 0.6\""));
    assert!(!text.contains("NaN"));
    let _ = std::fs::remove_file(&path);
}

#[test]
fn svg_arc_keeps_its_orientation_after_the_y_flip() {
    let mut e = engine();
    let s = add_sketch(&mut e, "arc");
    add_arc(&mut e, s, [0.0, 0.0], 10.0, 0.0, 270.0);

    let (path, path_s) = temp_file("wright_arc.svg");
    e.execute(Command::ExportSvg {
        doc: 1,
        path: path_s,
        entities: None,
        curves: CurveMode::Elements,
    })
    .unwrap();
    let text = std::fs::read_to_string(&path).unwrap();
    // 270° is the large arc; the math-CCW sweep becomes SVG sweep-flag 0.
    assert!(text.contains("<path d=\"M 10 0 A 10 10 0 1 0 0 10\"/>"), "{text}");
    let _ = std::fs::remove_file(&path);
}

#[test]
fn selecting_a_solid_exports_its_source_profile() {
    let mut e = engine();
    let s = add_sketch(&mut e, "outline");
    add_line(&mut e, s, [0.0, 0.0], [30.0, 0.0]);
    add_line(&mut e, s, [30.0, 0.0], [30.0, 10.0]);
    add_line(&mut e, s, [30.0, 10.0], [0.0, 10.0]);
    add_line(&mut e, s, [0.0, 10.0], [0.0, 0.0]);
    let solid = match e
        .execute(Command::Extrude {
            doc: 1,
            sketch: s,
            distance: num(5.0),
            name: Some("plate solid".into()),
            color: None,
        })
        .unwrap()
    {
        CommandResult::SolidCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };

    let (path, path_s) = temp_file("wright_solid_profile.dxf");
    match e
        .execute(Command::ExportDxf {
            doc: 1,
            path: path_s,
            entities: Some(vec![solid]),
            curves: CurveMode::Elements,
        })
        .unwrap()
    {
        CommandResult::DxfExported { entities, curves, .. } => {
            assert_eq!(entities, 1);
            assert_eq!(curves, 1, "the solid's one closed source loop");
        },
        r => panic!("unexpected result {r:?}"),
    }
    let text = std::fs::read_to_string(&path).unwrap();
    assert!(text.contains("POLYLINE\n8\nplate solid_2_profile\n66\n1\n70\n1\n"));
    assert_eq!(text.matches("\nLINE\n").count(), 0, "profiles, not raw elements");
    let _ = std::fs::remove_file(&path);

    // Solids with no sketch ancestry fail with an actionable hint.
    let box_id = match e
        .execute(Command::AddBox {
            doc: 1,
            name: "block".into(),
            center: vec3(0.0),
            size: vec3(10.0),
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    let err = e
        .execute(Command::ExportSvg {
            doc: 1,
            path: "/tmp/wright_never_written.svg".into(),
            entities: Some(vec![box_id]),
            curves: CurveMode::Elements,
        })
        .unwrap_err();
    assert!(err.to_string().contains("no 2D sketch profile"), "{err}");
    assert!(!std::path::Path::new("/tmp/wright_never_written.svg").exists());
}

#[test]
fn two_d_export_is_a_session_command() {
    let mut e = engine();
    let s = add_sketch(&mut e, "plate");
    add_line(&mut e, s, [0.0, 0.0], [10.0, 0.0]);
    add_line(&mut e, s, [10.0, 0.0], [10.0, 10.0]);
    add_line(&mut e, s, [10.0, 10.0], [0.0, 10.0]);
    add_line(&mut e, s, [0.0, 10.0], [0.0, 0.0]);

    let before = match e.execute(Command::GetProgram { doc: 1 }).unwrap() {
        CommandResult::Program { program, params, .. } => (program.len(), params.len()),
        r => panic!("unexpected result {r:?}"),
    };
    let (path, path_s) = temp_file("wright_session.svg");
    e.execute(Command::ExportSvg {
        doc: 1,
        path: path_s,
        entities: None,
        curves: CurveMode::Profiles,
    })
    .unwrap();
    let after = match e.execute(Command::GetProgram { doc: 1 }).unwrap() {
        CommandResult::Program { program, params, .. } => (program.len(), params.len()),
        r => panic!("unexpected result {r:?}"),
    };
    assert_eq!(before, after, "export must not enter the program");
    match e.execute(Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { entities, .. } => assert_eq!(entities.len(), 1),
        r => panic!("unexpected result {r:?}"),
    }
    let _ = std::fs::remove_file(&path);
}

#[test]
fn two_d_export_defaults_to_elements_and_supports_both() {
    // The raw bus may omit `curves`; serde defaults it to elements.
    let cmd: Command = serde_json::from_str(
        r#"{"method":"export_dxf","doc":1,"path":"/tmp/wright_default.dxf"}"#,
    )
    .unwrap();
    match cmd {
        Command::ExportDxf { doc, curves, entities, .. } => {
            assert_eq!(doc, 1);
            assert_eq!(curves, CurveMode::Elements);
            assert!(entities.is_none());
        },
        other => panic!("unexpected command {other:?}"),
    }

    let mut e = engine();
    let s = add_sketch(&mut e, "both");
    add_line(&mut e, s, [0.0, 0.0], [10.0, 0.0]);
    add_line(&mut e, s, [10.0, 0.0], [10.0, 10.0]);
    add_line(&mut e, s, [10.0, 10.0], [0.0, 10.0]);
    add_line(&mut e, s, [0.0, 10.0], [0.0, 0.0]);
    add_construction_line(&mut e, s, [0.0, 0.0], [10.0, 10.0]);

    let (path, path_s) = temp_file("wright_both.dxf");
    match e
        .execute(Command::ExportDxf {
            doc: 1,
            path: path_s,
            entities: None,
            curves: CurveMode::Both,
        })
        .unwrap()
    {
        CommandResult::DxfExported { curves, .. } => assert_eq!(curves, 6),
        r => panic!("unexpected result {r:?}"),
    }
    let text = std::fs::read_to_string(&path).unwrap();
    assert!(text.contains("2\nboth_1\n"));
    assert!(text.contains("2\nboth_1_construction\n"));
    assert!(text.contains("2\nboth_1_profile\n"));
    assert_eq!(text.matches("\nLINE\n").count(), 5);
    assert_eq!(text.matches("\nPOLYLINE\n").count(), 1);
    let _ = std::fs::remove_file(&path);
}

#[test]
fn splines_export_as_polylines() {
    let mut e = engine();
    let s = add_sketch(&mut e, "spline");
    e.execute(Command::AddSketchSpline {
        doc: 1,
        sketch: s,
        points: vec![
            [num(0.0), num(0.0)],
            [num(10.0), num(6.0)],
            [num(20.0), num(0.0)],
            [num(10.0), num(-6.0)],
        ],
        closed: true,
        construction: false,
    })
    .unwrap();

    let (dxf_path, dxf_s) = temp_file("wright_spline.dxf");
    let got = e
        .execute(Command::ExportDxf {
            doc: 1,
            path: dxf_s,
            entities: None,
            curves: CurveMode::Elements,
        })
        .unwrap();
    assert!(matches!(got, CommandResult::DxfExported { curves: 1, .. }));
    let text = std::fs::read_to_string(&dxf_path).unwrap();
    assert_eq!(text.matches("\nPOLYLINE\n").count(), 1);
    assert!(text.contains("POLYLINE\n8\nspline_1\n66\n1\n70\n1\n"));
    assert!(text.matches("\nVERTEX\n").count() > 10);

    let (svg_path, svg_s) = temp_file("wright_spline.svg");
    e.execute(Command::ExportSvg {
        doc: 1,
        path: svg_s,
        entities: None,
        curves: CurveMode::Profiles,
    })
    .unwrap();
    let svg = std::fs::read_to_string(&svg_path).unwrap();
    assert_eq!(svg.matches("<path d=").count(), 1);
    assert!(svg.contains(" Z\"/>"), "{svg}");
    let _ = std::fs::remove_file(&dxf_path);
    let _ = std::fs::remove_file(&svg_path);
}

#[test]
fn two_d_export_errors_are_actionable() {
    let mut e = engine();
    let err = e
        .execute(Command::ExportDxf {
            doc: 1,
            path: "/tmp/wright_empty.dxf".into(),
            entities: None,
            curves: CurveMode::Elements,
        })
        .unwrap_err();
    assert!(err.to_string().contains("no sketches"), "{err}");

    let s = add_sketch(&mut e, "only construction");
    add_construction_line(&mut e, s, [0.0, 0.0], [10.0, 0.0]);
    let err = e
        .execute(Command::ExportSvg {
            doc: 1,
            path: "/tmp/wright_construction_only.svg".into(),
            entities: None,
            curves: CurveMode::Profiles,
        })
        .unwrap_err();
    assert!(err.to_string().contains("only construction"), "{err}");

    let err = e
        .execute(Command::ExportDxf {
            doc: 1,
            path: "/tmp/wright_unknown.dxf".into(),
            entities: Some(vec![99]),
            curves: CurveMode::Elements,
        })
        .unwrap_err();
    assert!(matches!(err, Error::UnknownEntity { entity: 99, .. }), "{err:?}");
}

#[test]
fn step_export_writes_a_world_space_faceted_brep() {
    let mut e = engine();
    let id = match e
        .execute(Command::AddBox {
            doc: 1,
            name: "base".into(),
            center: vec3(0.0),
            size: vec3(10.0),
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    e.execute(Command::Transform {
        doc: 1,
        entity: id,
        translation: Some([num(100.0), num(0.0), num(0.0)]),
        rotation_deg: None,
        scale: None,
        compose: false,
    pivot: None,
    })
    .unwrap();

    let (path, path_s) = temp_file("wright_export.step");
    match e
        .execute(Command::ExportStep { doc: 1, path: path_s, entities: None, config: None })
        .unwrap()
    {
        CommandResult::StepExported {
            entities,
            solids,
            surfaces,
            faces,
            bytes,
            path: resolved,
            ..
        } => {
            assert_eq!(entities, 1);
            assert_eq!(solids, 1);
            assert_eq!(surfaces, 0);
            assert_eq!(faces, 12);
            assert_eq!(bytes, std::fs::metadata(&path).unwrap().len() as usize);
            assert!(resolved.ends_with("wright_export.step"));
        },
        r => panic!("unexpected result {r:?}"),
    }
    let text = std::fs::read_to_string(&path).unwrap();
    assert!(text.contains("FACETED_BREP('base'"));
    assert!(text.contains("FACETED_BREP_SHAPE_REPRESENTATION('test'"));
    // World-space vertices, not the entity-local 5 mm cube.
    assert!(text.contains("(95.,-5.,-5.)"));
    assert!(text.contains("(105.,5.,5.)"));

    // Exporting is a session command: two identical writes are identical
    // and neither changes the document.
    let (first_path, first_s) = temp_file("wright_export_a.step");
    let (second_path, second_s) = temp_file("wright_export_b.step");
    for target in [first_s, second_s] {
        e.execute(Command::ExportStep { doc: 1, path: target, entities: None, config: None }).unwrap();
    }
    assert_eq!(
        std::fs::read(&first_path).unwrap(),
        std::fs::read(&second_path).unwrap()
    );
    match e.execute(Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { entities, .. } => assert_eq!(entities.len(), 1),
        r => panic!("unexpected result {r:?}"),
    }
    let _ = std::fs::remove_file(&path);
    let _ = std::fs::remove_file(&first_path);
    let _ = std::fs::remove_file(&second_path);
}

#[test]
fn step_export_marks_open_meshes_as_surfaces() {
    let mut e = engine();
    e.execute(Command::AddMesh {
        doc: 1,
        name: "sheet".into(),
        positions: vec![[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 10.0, 0.0]],
        indices: vec![0, 1, 2],
        smooth_angle_deg: None,
        color: None,
    })
    .unwrap();
    let (path, path_s) = temp_file("wright_sheet.step");
    match e
        .execute(Command::ExportStep { doc: 1, path: path_s, entities: None, config: None })
        .unwrap()
    {
        CommandResult::StepExported { entities: 1, solids: 0, surfaces: 1, faces: 1, .. } => {},
        r => panic!("unexpected result {r:?}"),
    }
    let text = std::fs::read_to_string(&path).unwrap();
    assert!(text.contains("SHELL_BASED_SURFACE_MODEL('sheet'"));
    assert!(text.contains("MANIFOLD_SURFACE_SHAPE_REPRESENTATION('test surfaces'"));
    assert!(!text.contains("FACETED_BREP("));
    let _ = std::fs::remove_file(&path);
}

#[test]
fn step_export_skips_sketches_and_rejects_empty_selection() {
    let mut e = engine();
    let s = add_sketch(&mut e, "drawing only");
    add_line(&mut e, s, [0.0, 0.0], [10.0, 0.0]);
    let err = e
        .execute(Command::ExportStep {
            doc: 1,
            path: "/tmp/wright_sketch_only.step".into(),
            entities: None,
                        config: None,
        })
        .unwrap_err();
    assert!(err.to_string().contains("no solid entities"), "{err}");
}

// --- sketches -----------------------------------------------------------

use wright_protocol::ConstraintKind as K;

fn pref(element: u64, point: u8) -> wright_protocol::SketchRef {
    wright_protocol::SketchRef { element, point: Some(point) }
}

fn wref(element: u64) -> wright_protocol::SketchRef {
    wright_protocol::SketchRef { element, point: None }
}

fn add_line(e: &mut Engine, sketch: EntityId, p1: [f64; 2], p2: [f64; 2]) -> u64 {
    match e
        .execute(Command::AddSketchLine {
            doc: 1,
            sketch,
            p1: [num(p1[0]), num(p1[1])],
            p2: [num(p2[0]), num(p2[1])],
            construction: false,
        })
        .unwrap()
    {
        CommandResult::SketchElementCreated { element, .. } => element,
        r => panic!("unexpected result {r:?}"),
    }
}

fn constrain(
    e: &mut Engine,
    sketch: EntityId,
    kind: K,
    refs: Vec<wright_protocol::SketchRef>,
    value: Option<Scalar>,
) -> (u64, bool, f64, i64) {
    match e
        .execute(Command::Constrain { doc: 1, sketch, kind, refs, value })
        .unwrap()
    {
        CommandResult::ConstraintCreated { constraint, solved, residual, dof, .. } => {
            (constraint, solved, residual, dof)
        },
        r => panic!("unexpected result {r:?}"),
    }
}

fn sketch_snapshot(e: &mut Engine, sketch: EntityId) -> wright_protocol::SketchSnapshot {
    match e.execute(Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { entities, .. } => entities
            .iter()
            .find(|x| x.id == sketch)
            .expect("sketch in scene")
            .sketch
            .clone()
            .expect("sketch data in snapshot"),
        r => panic!("unexpected result {r:?}"),
    }
}

fn add_sketch(e: &mut Engine, name: &str) -> EntityId {
    match e.execute(Command::AddSketch { doc: 1, name: name.into(), plane: None }).unwrap() {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    }
}

fn add_sketch_on(e: &mut Engine, name: &str, plane: SketchPlane) -> EntityId {
    match e
        .execute(Command::AddSketch {
            doc: 1,
            name: name.into(),
            plane: Some(plane),
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    }
}

fn face_plane(entity: EntityId, normal: [f64; 3]) -> SketchPlane {
    SketchPlane::Face {
        entity,
        near: None,
        normal: Some([num(normal[0]), num(normal[1]), num(normal[2])]),
        angle_tol_deg: None,
        expect: None,
    }
}

fn sketch_frame(e: &mut Engine, sketch: EntityId) -> wright_protocol::SketchPlaneFrame {
    sketch_snapshot(e, sketch)
        .plane
        .expect("sketch snapshots carry the resolved plane")
}

fn close_to(a: [f64; 3], b: [f64; 3], tol: f64) -> bool {
    (0..3).all(|i| (a[i] - b[i]).abs() <= tol)
}

/// Rectangle profile built purely through the bus: the solver must
/// square it up and report the remaining degrees of freedom.
#[test]
fn sketch_rectangle_via_commands() {
    let mut e = engine();
    let s = add_sketch(&mut e, "profile");
    let (a, b, c, d) = (
        add_line(&mut e, s, [0.0, 0.0], [38.0, 3.0]),
        add_line(&mut e, s, [38.0, 3.0], [41.0, 31.0]),
        add_line(&mut e, s, [41.0, 31.0], [-2.0, 28.0]),
        add_line(&mut e, s, [-2.0, 28.0], [0.0, 0.0]),
    );
    constrain(&mut e, s, K::Coincident, vec![pref(a, 1), pref(b, 0)], None);
    constrain(&mut e, s, K::Coincident, vec![pref(b, 1), pref(c, 0)], None);
    constrain(&mut e, s, K::Coincident, vec![pref(c, 1), pref(d, 0)], None);
    constrain(&mut e, s, K::Coincident, vec![pref(d, 1), pref(a, 0)], None);
    constrain(&mut e, s, K::Horizontal, vec![wref(a)], None);
    constrain(&mut e, s, K::Horizontal, vec![wref(c)], None);
    constrain(&mut e, s, K::Vertical, vec![wref(b)], None);
    constrain(&mut e, s, K::Vertical, vec![wref(d)], None);
    let (_, solved, residual, _) =
        constrain(&mut e, s, K::Distance, vec![pref(a, 0), pref(a, 1)], Some(num(40.0)));
    assert!(solved, "residual {residual}");
    let (_, solved, _, _) =
        constrain(&mut e, s, K::Distance, vec![pref(b, 0), pref(b, 1)], Some(num(30.0)));
    assert!(solved);

    let snap = sketch_snapshot(&mut e, s);
    assert!(snap.solved);
    assert_eq!(snap.elements.len(), 4);
    assert_eq!(snap.constraints.len(), 10);
    assert_eq!(snap.dof, 16 - 14);
    let line_len = |id: u64| match snap.elements.iter().find(|x| matches!(x, SketchElement::Line { id: i, .. } if *i == id)).unwrap() {
        SketchElement::Line { p1, p2, .. } => ((p2[0] - p1[0]).powi(2) + (p2[1] - p1[1]).powi(2)).sqrt(),
        _ => unreachable!(),
    };
    assert!((line_len(a) - 40.0).abs() < 1e-5);
    assert!((line_len(b) - 30.0).abs() < 1e-5);
    // Sketches contribute display ribbons, never empty geometry.
    match e.execute(Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { entities, .. } => {
            assert!(!entities[0].mesh.as_ref().unwrap().positions.is_empty());
            assert!(entities[0].mesh.as_ref().unwrap().positions.iter().all(|p| p[2] == 0.0));
        },
        r => panic!("unexpected result {r:?}"),
    }
}

/// Arcs, splines and construction geometry extrude through the bus, and
/// the whole sketch replays after save/open.
#[test]
fn arc_spline_and_construction_extrude_through_the_bus() {
    let mut e = engine();
    let s = add_sketch(&mut e, "quarter");
    e.execute(Command::AddSketchArc {
        doc: 1,
        sketch: s,
        center: [num(0.0), num(0.0)],
        radius: num(10.0),
        start_deg: num(0.0),
        end_deg: num(90.0),
        construction: false,
    })
    .unwrap();
    add_line(&mut e, s, [0.0, 10.0], [0.0, 0.0]);
    add_line(&mut e, s, [0.0, 0.0], [10.0, 0.0]);
    // A construction diagonal guides constraints but must not split the
    // quarter-disc profile into two faces.
    e.execute(Command::AddSketchLine {
        doc: 1,
        sketch: s,
        p1: [num(0.0), num(0.0)],
        p2: [num(6.0), num(6.0)],
        construction: true,
    })
    .unwrap();
    let (_, volume, _) = extrude(&mut e, s, num(4.0));
    let expected = std::f64::consts::PI * 10.0f64.powi(2) / 4.0 * 4.0;
    assert!((volume - expected).abs() / expected < 0.02, "quarter-disc volume {volume}");

    let sp = add_sketch(&mut e, "rounded");
    e.execute(Command::AddSketchSpline {
        doc: 1,
        sketch: sp,
        points: vec![
            [num(0.0), num(0.0)],
            [num(20.0), num(0.0)],
            [num(20.0), num(20.0)],
            [num(0.0), num(20.0)],
        ],
        closed: true,
        construction: false,
    })
    .unwrap();
    let (_, spline_volume, _) = extrude(&mut e, sp, num(2.0));
    assert!(spline_volume > 400.0, "closed spline volume {spline_volume}");

    // Save → open replays arcs, splines, construction flags and the
    // generated solids byte-for-byte.
    let path = std::env::temp_dir().join("wright_m17_sketch.wcad");
    let path_str = path.to_string_lossy().to_string();
    e.execute(Command::SaveDocument { doc: 1, path: path_str.clone(), source: None }).unwrap();
    let mut reopened = engine();
    let new_doc = match reopened
        .execute(Command::OpenDocument { path: path_str.clone(), name: None })
        .unwrap()
    {
        CommandResult::DocumentOpened { doc, .. } => doc,
        r => panic!("unexpected result {r:?}"),
    };
    assert_eq!(new_doc, 2);
    let scene = match reopened.execute(Command::GetScene { doc: new_doc, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { entities, .. } => entities,
        r => panic!("unexpected result {r:?}"),
    };
    assert!(scene.iter().any(|x| x.name == "quarter" && x.sketch.as_ref().is_some_and(|s| s.elements.len() == 4)));
    assert!(scene.iter().any(|x| x.name == "rounded"));

    // Save → open → save is a no-op: new curve commands round-trip
    // byte-identically through the program.
    let path2 = std::env::temp_dir().join("wright_m17_sketch_roundtrip.wcad");
    let path2_str = path2.to_string_lossy().to_string();
    reopened
        .execute(Command::SaveDocument { doc: new_doc, path: path2_str.clone(), source: None })
        .unwrap();
    let a = std::fs::read(&path).unwrap();
    let b = std::fs::read(&path2).unwrap();
    assert_eq!(a, b, "save → open → save must be byte-identical");
    let _ = std::fs::remove_file(&path);
    let _ = std::fs::remove_file(&path2);
}

/// Moving an arc endpoint changes its angle and moving a spline point
/// moves that control point — the new element kinds are draggable.
#[test]
fn move_arc_and_spline_points_through_the_bus() {
    let mut e = engine();
    let s = add_sketch(&mut e, "curves");
    let arc = match e
        .execute(Command::AddSketchArc {
            doc: 1,
            sketch: s,
            center: [num(0.0), num(0.0)],
            radius: num(10.0),
            start_deg: num(0.0),
            end_deg: num(90.0),
            construction: false,
        })
        .unwrap()
    {
        CommandResult::SketchElementCreated { element, .. } => element,
        r => panic!("unexpected result {r:?}"),
    };
    e.execute(Command::MoveSketchPoint {
        doc: 1,
        sketch: s,
        element: arc,
        point: 1,
        to: [0.0, 10.0],
    })
    .unwrap();
    let sp = match e
        .execute(Command::AddSketchSpline {
            doc: 1,
            sketch: s,
            points: vec![
                [num(0.0), num(0.0)],
                [num(5.0), num(5.0)],
                [num(10.0), num(0.0)],
            ],
            closed: false,
            construction: false,
        })
        .unwrap()
    {
        CommandResult::SketchElementCreated { element, .. } => element,
        r => panic!("unexpected result {r:?}"),
    };
    e.execute(Command::MoveSketchPoint {
        doc: 1,
        sketch: s,
        element: sp,
        point: 1,
        to: [6.0, 7.0],
    })
    .unwrap();
    let snap = sketch_snapshot(&mut e, s);
    match snap.elements.iter().find(|x| matches!(x, SketchElement::Arc { id, .. } if *id == arc)).unwrap() {
        SketchElement::Arc { start_deg, .. } => {
            assert!((start_deg - 90.0).abs() < 1e-6, "arc start angle {start_deg}");
        },
        _ => unreachable!(),
    }
    match snap.elements.iter().find(|x| matches!(x, SketchElement::Spline { id, .. } if *id == sp)).unwrap() {
        SketchElement::Spline { points, .. } => {
            assert!((points[1][0] - 6.0).abs() < 1e-9 && (points[1][1] - 7.0).abs() < 1e-9);
        },
        _ => unreachable!(),
    }
}

/// Trim, extend, offset and conflict diagnostics work through commands.
#[test]
fn sketch_edit_commands_and_diagnostics() {
    let mut e = engine();
    let s = add_sketch(&mut e, "edits");
    let a = add_line(&mut e, s, [0.0, 0.0], [20.0, 0.0]);
    add_line(&mut e, s, [20.0, 0.0], [20.0, 10.0]);
    add_line(&mut e, s, [20.0, 10.0], [0.0, 10.0]);
    add_line(&mut e, s, [0.0, 10.0], [0.0, 0.0]);

    // Offset the rectangle outward: four new lines, mitered corners.
    match e.execute(Command::OffsetSketch {
        doc: 1,
        sketch: s,
        elements: None,
        distance: num(2.0),
        construction: None,
    })
    .unwrap()
    {
        CommandResult::SketchEdited { created, solved, .. } => {
            assert_eq!(created.len(), 4);
            assert!(solved);
        },
        r => panic!("unexpected result {r:?}"),
    }
    let snap = sketch_snapshot(&mut e, s);
    assert_eq!(snap.elements.len(), 8, "four original + four offset lines");

    // Extend line a's free endpoint? It is a closed loop, so trim first.
    let err = e
        .execute(Command::TrimSketch { doc: 1, sketch: s, element: a, at: [10.0, 0.0] })
        .unwrap_err();
    assert!(err.to_string().contains("no intersection"), "{err}");
    // Add a crossing line and trim between the two intersections.
    add_line(&mut e, s, [5.0, -5.0], [5.0, 5.0]);
    match e.execute(Command::TrimSketch { doc: 1, sketch: s, element: a, at: [3.0, 0.0] }).unwrap() {
        CommandResult::SketchEdited { modified, created, .. } => {
            assert_eq!(modified, vec![a]);
            assert!(created.is_empty(), "one cut keeps the far piece as the original");
        },
        r => panic!("unexpected result {r:?}"),
    }

    // A line that stops short of a boundary extends to it.
    let ext = add_line(&mut e, s, [30.0, 20.0], [33.0, 20.0]);
    add_line(&mut e, s, [36.0, 15.0], [36.0, 25.0]);
    match e.execute(Command::ExtendSketch { doc: 1, sketch: s, element: ext, point: 1 }).unwrap() {
        CommandResult::SketchEdited { modified, .. } => assert_eq!(modified, vec![ext]),
        r => panic!("unexpected result {r:?}"),
    }

    // Two contradictory distances are named by id.
    let ds = add_sketch(&mut e, "conflict");
    let d = add_line(&mut e, ds, [0.0, 0.0], [10.0, 0.0]);
    constrain(&mut e, ds, K::Distance, vec![pref(d, 0), pref(d, 1)], Some(num(40.0)));
    let (_, solved, _, _) =
        constrain(&mut e, ds, K::Distance, vec![pref(d, 0), pref(d, 1)], Some(num(50.0)));
    assert!(!solved);
    let snap = sketch_snapshot(&mut e, ds);
    assert!(
        snap.diagnostics.iter().any(|m| m.contains("constraint 1 (distance) is unsatisfied")),
        "{:?}",
        snap.diagnostics
    );
    assert!(
        snap.diagnostics.iter().any(|m| m.contains("contradictory")),
        "{:?}",
        snap.diagnostics
    );
}

/// A distance constraint whose value is an expression re-solves when
/// the parameter changes — parametric sketches, not baked drawings.
#[test]
fn sketch_replays_parametrically() {
    let mut e = engine();
    e.execute(Command::SetParameter {
        doc: 1,
        name: "w".into(),
        value: num(40.0),
        description: None,
                min: None,
        max: None,
        step: None,
        unit: None,
        derived: false,
    })
    .unwrap();
    let s = add_sketch(&mut e, "profile");
    let a = add_line(&mut e, s, [0.0, 0.0], [10.0, 0.0]);
    constrain(&mut e, s, K::Horizontal, vec![wref(a)], None);
    constrain(
        &mut e,
        s,
        K::Distance,
        vec![pref(a, 0), pref(a, 1)],
        Some(Scalar::Expression("w".into())),
    );
    let len_of = |e: &mut Engine, s: EntityId| match sketch_snapshot(e, s).elements[0] {
        SketchElement::Line { p1, p2, .. } => {
            ((p2[0] - p1[0]).powi(2) + (p2[1] - p1[1]).powi(2)).sqrt()
        },
        _ => unreachable!(),
    };
    assert!((len_of(&mut e, s) - 40.0).abs() < 1e-5);

    e.execute(Command::SetParameter { doc: 1, name: "w".into(), value: num(65.0), description: None, min: None, max: None, step: None, unit: None, derived: false })
        .unwrap();
    let after = len_of(&mut e, s);
    assert!((after - 65.0).abs() < 1e-5, "expected re-solved length 65, got {after}");
}

/// Undo/redo must move constraints and solved geometry atomically.
#[test]
fn undo_restores_sketch_constraint() {
    let mut e = engine();
    let s = add_sketch(&mut e, "profile");
    let a = add_line(&mut e, s, [0.0, 0.0], [10.0, 0.0]);
    assert_eq!(sketch_snapshot(&mut e, s).constraints.len(), 0);
    constrain(&mut e, s, K::Distance, vec![pref(a, 0), pref(a, 1)], Some(num(25.0)));
    assert_eq!(sketch_snapshot(&mut e, s).constraints.len(), 1);

    e.execute(Command::Undo { doc: 1 }).unwrap();
    assert_eq!(sketch_snapshot(&mut e, s).constraints.len(), 0, "undo must remove the constraint");
    e.execute(Command::Redo { doc: 1 }).unwrap();
    assert_eq!(sketch_snapshot(&mut e, s).constraints.len(), 1, "redo must restore it");
}

/// Deleting an element also drops the constraints that referenced it.
#[test]
fn delete_sketch_element_cascades() {
    let mut e = engine();
    let s = add_sketch(&mut e, "profile");
    let a = add_line(&mut e, s, [0.0, 0.0], [10.0, 0.0]);
    let b = add_line(&mut e, s, [10.0, 0.0], [10.0, 5.0]);
    constrain(&mut e, s, K::Coincident, vec![pref(a, 1), pref(b, 0)], None);
    constrain(&mut e, s, K::Horizontal, vec![wref(a)], None);
    constrain(&mut e, s, K::Vertical, vec![wref(b)], None);
    assert_eq!(sketch_snapshot(&mut e, s).constraints.len(), 3);

    e.execute(Command::DeleteSketchElement { doc: 1, sketch: s, element: a }).unwrap();
    let snap = sketch_snapshot(&mut e, s);
    assert_eq!(snap.elements.len(), 1);
    assert_eq!(snap.constraints.len(), 1, "constraints on the deleted line must cascade");
    assert_eq!(snap.constraints[0].kind, K::Vertical);
}

/// STL export ignores sketches; a document with only sketches is not
/// silently exported as an empty file.
#[test]
fn stl_skips_sketches() {
    let mut e = engine();
    let s = add_sketch(&mut e, "profile");
    add_line(&mut e, s, [0.0, 0.0], [10.0, 0.0]);
    let path = std::env::temp_dir().join("wright_sketch_only.stl");
    let path_str = path.to_string_lossy().to_string();
    let err = e.execute(Command::ExportStl { doc: 1, path: path_str, entities: None, config: None });
    assert!(err.is_err(), "sketch-only export must fail with a hint");

    e.execute(Command::AddBox {
        doc: 1,
        name: "plate".into(),
        center: vec3(0.0),
        size: vec3(10.0),
        color: None,
    })
    .unwrap();
    let path = std::env::temp_dir().join("wright_sketch_and_box.stl");
    let path_str = path.to_string_lossy().to_string();
    match e.execute(Command::ExportStl { doc: 1, path: path_str, entities: None, config: None }).unwrap() {
        CommandResult::StlExported { tris, .. } => assert_eq!(tris, 12, "only the box's 12 triangles"),
        r => panic!("unexpected result {r:?}"),
    }
    let _ = std::fs::remove_file(&path);
}

/// Two engines fed the same sketch program must agree bit-for-bit.
#[test]
fn sketch_is_deterministic_across_engines() {
    let build = || {
        let mut e = engine();
        let s = add_sketch(&mut e, "profile");
        let a = add_line(&mut e, s, [0.0, 0.0], [38.0, 3.0]);
        let b = add_line(&mut e, s, [38.0, 3.0], [41.0, 31.0]);
        constrain(&mut e, s, K::Coincident, vec![pref(a, 1), pref(b, 0)], None);
        constrain(&mut e, s, K::Horizontal, vec![wref(a)], None);
        constrain(&mut e, s, K::Perpendicular, vec![wref(a), wref(b)], None);
        constrain(&mut e, s, K::Distance, vec![pref(a, 0), pref(a, 1)], Some(num(25.0)));
        (sketch_snapshot(&mut e, s), sketch_snapshot(&mut e, s))
    };
    let (a, _) = build();
    let (b, _) = build();
    assert_eq!(a.elements, b.elements);
    assert_eq!(a.constraints, b.constraints);
    assert_eq!(a.residual.to_bits(), b.residual.to_bits());
}

// --- sketch → solid -----------------------------------------------------

/// Add the four lines and constraints of an axis-aligned rectangle to an
/// existing sketch. The loop starts at the sketch origin and runs into
/// +X/+Y, so its placement is predictable on a face.
fn rect_in_sketch(e: &mut Engine, s: EntityId, w: f64, h: f64) -> [u64; 4] {
    let a = add_line(e, s, [0.0, 0.0], [w, 0.0]);
    let b = add_line(e, s, [w, 0.0], [w, h]);
    let c = add_line(e, s, [w, h], [0.0, h]);
    let d = add_line(e, s, [0.0, h], [0.0, 0.0]);
    for (p, q) in [(a, b), (b, c), (c, d), (d, a)] {
        constrain(e, s, K::Coincident, vec![pref(p, 1), pref(q, 0)], None);
    }
    constrain(e, s, K::Horizontal, vec![wref(a)], None);
    constrain(e, s, K::Horizontal, vec![wref(c)], None);
    constrain(e, s, K::Vertical, vec![wref(b)], None);
    constrain(e, s, K::Vertical, vec![wref(d)], None);
    [a, b, c, d]
}

/// A properly constrained rectangle profile (closed loop, axis-aligned),
/// so later constraints edit it without tearing the loop apart.
fn rect_sketch(e: &mut Engine, w: f64, h: f64) -> (EntityId, [u64; 4]) {
    let s = add_sketch(e, "profile");
    (s, rect_in_sketch(e, s, w, h))
}

fn extrude(e: &mut Engine, sketch: EntityId, distance: Scalar) -> (EntityId, f64, usize) {
    match e
        .execute(Command::Extrude { doc: 1, sketch, distance, name: None, color: None })
        .unwrap()
    {
        CommandResult::SolidCreated { entity, volume, tris, .. } => (entity, volume, tris),
        r => panic!("unexpected result {r:?}"),
    }
}

fn entity_snapshot(e: &mut Engine, id: EntityId) -> EntitySnapshot {
    match e.execute(Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { entities, .. } => entities.into_iter().find(|x| x.id == id).unwrap(),
        r => panic!("unexpected result {r:?}"),
    }
}

#[test]
fn extrude_sketch_creates_printable_solid() {
    let mut e = engine();
    let (s, _) = rect_sketch(&mut e, 40.0, 30.0);
    let (id, volume, tris) = extrude(&mut e, s, num(5.0));
    assert!((volume - 40.0 * 30.0 * 5.0).abs() < 1e-6, "volume {volume}");
    assert_eq!(tris, 12, "a rectangle extrusion is a box");
    let z = extent(&mut e, id, 2);
    assert!((z - 5.0).abs() < 1e-6, "z extent {z}");
    // The solid inherits the sketch placement (base on the sketch plane).
    let snap = entity_snapshot(&mut e, id);
    let sketch = entity_snapshot(&mut e, s);
    assert_eq!(snap.translation, sketch.translation);
    assert_eq!(snap.rotation_deg, sketch.rotation_deg);
}

#[test]
fn extrude_turns_nested_circle_into_a_hole() {
    let mut e = engine();
    let (s, _) = rect_sketch(&mut e, 40.0, 30.0);
    let c = match e
        .execute(Command::AddSketchCircle {
            doc: 1,
            sketch: s,
            center: [num(20.0), num(15.0)],
            radius: num(5.0),
            construction: false,
        })
        .unwrap()
    {
        CommandResult::SketchElementCreated { element, .. } => element,
        r => panic!("unexpected result {r:?}"),
    };
    constrain(&mut e, s, K::Radius, vec![wref(c)], Some(num(5.0)));
    let (_, volume, _) = extrude(&mut e, s, num(2.0));
    let expected = (40.0 * 30.0 - std::f64::consts::PI * 25.0) * 2.0;
    assert!((volume - expected).abs() / expected < 0.01, "volume {volume} vs {expected}");
}

/// Adding a constraint *after* the extrude must update the solid now,
/// not only on the next full replay.
#[test]
fn solid_follows_later_sketch_edits() {
    let mut e = engine();
    let (s, [bottom, ..]) = rect_sketch(&mut e, 40.0, 30.0);
    let (id, volume, _) = extrude(&mut e, s, num(5.0));
    assert!((volume - 6000.0).abs() < 1e-6);
    constrain(&mut e, s, K::Distance, vec![pref(bottom, 0), pref(bottom, 1)], Some(num(60.0)));
    let snap = entity_snapshot(&mut e, id);
    let xs: Vec<f64> = snap.mesh.as_ref().unwrap().positions.iter().map(|p| p[0] as f64).collect();
    let width = xs.iter().cloned().fold(f64::MIN, f64::max) - xs.iter().cloned().fold(f64::MAX, f64::min);
    assert!((width - 60.0).abs() < 1e-4, "solid width {width} did not follow the constraint");
    // Volume follows too: 60 × 30 × 5.
    let zs: Vec<f64> = snap.mesh.as_ref().unwrap().positions.iter().map(|p| p[2] as f64).collect();
    let depth = zs.iter().cloned().fold(f64::MIN, f64::max) - zs.iter().cloned().fold(f64::MAX, f64::min);
    assert!((width * 30.0 * depth - 9000.0).abs() < 1.0, "volume {:.1}", width * 30.0 * depth);
}

#[test]
fn extrude_replays_parametrically() {
    let mut e = engine();
    e.execute(Command::SetParameter { doc: 1, name: "thickness".into(), value: num(4.0), description: None, min: None, max: None, step: None, unit: None, derived: false })
        .unwrap();
    let (s, _) = rect_sketch(&mut e, 20.0, 20.0);
    let (id, before, _) = extrude(&mut e, s, Scalar::Expression("thickness".into()));
    assert!((before - 1600.0).abs() < 1e-6, "volume {before}");
    e.execute(Command::SetParameter { doc: 1, name: "thickness".into(), value: num(10.0), description: None, min: None, max: None, step: None, unit: None, derived: false })
        .unwrap();
    let snap = entity_snapshot(&mut e, id);
    let zs: Vec<f64> = snap.mesh.as_ref().unwrap().positions.iter().map(|p| p[2] as f64).collect();
    let z = zs.iter().cloned().fold(f64::MIN, f64::max) - zs.iter().cloned().fold(f64::MAX, f64::min);
    assert!((z - 10.0).abs() < 1e-6, "z extent after parameter change: {z}");
}

#[test]
fn negative_extrude_builds_below_the_sketch_plane() {
    let mut e = engine();
    let (s, _) = rect_sketch(&mut e, 10.0, 10.0);
    let (id, volume, _) = extrude(&mut e, s, num(-3.0));
    assert!((volume - 300.0).abs() < 1e-6);
    let snap = entity_snapshot(&mut e, id);
    let zs: Vec<f64> = snap.mesh.as_ref().unwrap().positions.iter().map(|p| p[2] as f64).collect();
    let (lo, hi) = (
        zs.iter().cloned().fold(f64::MAX, f64::min),
        zs.iter().cloned().fold(f64::MIN, f64::max),
    );
    assert!((lo + 3.0).abs() < 1e-6 && hi.abs() < 1e-6, "z {lo}..{hi}");
}

#[test]
fn revolve_sketch_makes_a_tube() {
    let mut e = engine();
    let s = add_sketch(&mut e, "profile");
    add_line(&mut e, s, [0.0, 5.0], [20.0, 5.0]);
    add_line(&mut e, s, [20.0, 5.0], [20.0, 10.0]);
    add_line(&mut e, s, [20.0, 10.0], [0.0, 10.0]);
    add_line(&mut e, s, [0.0, 10.0], [0.0, 5.0]);
    match e
        .execute(Command::Revolve {
            doc: 1,
            sketch: s,
            angle_deg: None,
            axis: None,
            segments: Some(256),
            name: None,
            color: None,
        })
        .unwrap()
    {
        CommandResult::SolidCreated { volume, tris, .. } => {
            let expected = std::f64::consts::PI * (100.0 - 25.0) * 20.0;
            assert!((volume - expected).abs() / expected < 0.005, "volume {volume} vs {expected}");
            assert!(tris > 100);
        },
        r => panic!("unexpected result {r:?}"),
    }
}

#[test]
fn open_profile_is_rejected_with_a_hint() {
    let mut e = engine();
    let s = add_sketch(&mut e, "profile");
    add_line(&mut e, s, [0.0, 0.0], [10.0, 0.0]);
    add_line(&mut e, s, [10.0, 0.0], [10.0, 10.0]);
    let err = e
        .execute(Command::Extrude { doc: 1, sketch: s, distance: num(5.0), name: None, color: None })
        .unwrap_err();
    let msg = err.to_string();
    assert!(msg.contains("profile is open"), "{msg}");
    // The failed command must not leave a program entry behind.
    assert_eq!(entity_snapshot(&mut e, s).id, s);
}

#[test]
fn revolve_rejects_a_profile_crossing_the_axis() {
    let mut e = engine();
    let s = add_sketch(&mut e, "profile");
    add_line(&mut e, s, [0.0, -5.0], [20.0, -5.0]);
    add_line(&mut e, s, [20.0, -5.0], [20.0, 10.0]);
    add_line(&mut e, s, [20.0, 10.0], [0.0, 10.0]);
    add_line(&mut e, s, [0.0, 10.0], [0.0, -5.0]);
    let err = e
        .execute(Command::Revolve {
            doc: 1,
            sketch: s,
            angle_deg: None,
            axis: None,
            segments: None,
            name: None,
            color: None,
        })
        .unwrap_err();
    assert!(err.to_string().contains("crosses the revolve axis"), "{err}");
}

#[test]
fn deleting_a_sketch_cascades_to_its_solids() {
    let mut e = engine();
    let (s, _) = rect_sketch(&mut e, 10.0, 10.0);
    let (solid, _, _) = extrude(&mut e, s, num(2.0));
    match e.execute(Command::Delete { doc: 1, entity: s }).unwrap() {
        CommandResult::Deleted { entity, cascaded, .. } => {
            assert_eq!(entity, s);
            assert_eq!(cascaded, vec![solid], "the solid created from the sketch cascades");
        },
        r => panic!("unexpected result {r:?}"),
    }
    match e.execute(Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { entities, .. } => assert!(entities.is_empty(), "solid should cascade"),
        r => panic!("unexpected result {r:?}"),
    }
}

#[test]
fn delete_reports_transitive_cascades_but_keeps_boolean_results() {
    let mut e = engine();
    let (s, _) = rect_sketch(&mut e, 10.0, 10.0);
    let (solid, _, _) = extrude(&mut e, s, num(2.0));
    let copy = match e
        .execute(Command::LinearPattern {
            doc: 1,
            entities: vec![solid],
            direction: [num(1.0), num(0.0), num(0.0)],
            spacing: num(20.0),
            count: num(2.0),
            name: None,
            color: None,
        exclude_original: false,
        })
        .unwrap()
    {
        CommandResult::EntitiesCreated { entities, .. } => entities[0],
        r => panic!("unexpected result {r:?}"),
    };
    // Deleting the sketch removes the extrude and transitively its copy.
    match e.execute(Command::Delete { doc: 1, entity: s }).unwrap() {
        CommandResult::Deleted { cascaded, .. } => {
            assert_eq!(cascaded, vec![solid, copy]);
        },
        r => panic!("unexpected result {r:?}"),
    }

    // A boolean source is consumed, not a dependent: deleting it leaves the
    // boolean result in place and does not report a cascade.
    let mut e = engine();
    let a = add_box(&mut e, [0.0; 3], [10.0; 3]);
    let b = add_box(&mut e, [5.0, 0.0, 0.0], [10.0; 3]);
    let union = match e
        .execute(Command::Boolean {
            doc: 1,
            op: BooleanOp::Union,
            entities: vec![a, b],
            name: None,
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    match e.execute(Command::Delete { doc: 1, entity: a }).unwrap() {
        CommandResult::Deleted { cascaded, .. } => assert!(cascaded.is_empty()),
        r => panic!("unexpected result {r:?}"),
    }
    let ids = entity_ids(&mut e);
    assert!(ids.contains(&union), "boolean result must survive deleting its source");
}

#[test]
fn replay_tolerates_explicit_delete_of_a_cascade_removed_copy() {
    let mut e = engine();
    let (s, _) = rect_sketch(&mut e, 10.0, 10.0);
    let (solid, _, _) = extrude(&mut e, s, num(2.0));
    let copy = match e
        .execute(Command::LinearPattern {
            doc: 1,
            entities: vec![solid],
            direction: [num(1.0), num(0.0), num(0.0)],
            spacing: num(20.0),
            count: num(2.0),
            name: None,
            color: None,
        exclude_original: false,
        })
        .unwrap()
    {
        CommandResult::EntitiesCreated { entities, .. } => entities[0],
        r => panic!("unexpected result {r:?}"),
    };
    match e.execute(Command::Delete { doc: 1, entity: s }).unwrap() {
        CommandResult::Deleted { cascaded, .. } => {
            assert_eq!(cascaded, vec![solid, copy]);
        },
        r => panic!("unexpected result {r:?}"),
    }
    // Older programs saved before transitive cascades also explicitly delete
    // the copy afterwards; replaying that cleanup step must be a no-op.
    match e.execute(Command::Delete { doc: 1, entity: copy }).unwrap() {
        CommandResult::Deleted { cascaded, .. } => assert!(cascaded.is_empty()),
        r => panic!("unexpected result {r:?}"),
    }
    assert!(matches!(
        e.execute(Command::Delete { doc: 1, entity: 999 }).unwrap_err(),
        Error::UnknownEntity { entity: 999, .. }
    ));

    let (path, path_s) = temp_file("wright_replay_cascade_delete.wcad");
    e.execute(Command::SaveDocument { doc: 1, path: path_s.clone(), source: None }).unwrap();
    e.execute(Command::OpenDocument { path: path_s, name: None }).unwrap();
    assert!(path.exists());
}

#[test]
fn consumed_boolean_sources_are_hidden_from_queries_and_exports() {
    let mut e = engine();
    let a = add_box(&mut e, [0.0; 3], [10.0; 3]);
    let b = add_box(&mut e, [5.0, 0.0, 0.0], [10.0; 3]);
    let (union, union_tris) = match e
        .execute(Command::Boolean {
            doc: 1,
            op: BooleanOp::Union,
            entities: vec![a, b],
            name: Some("fused".into()),
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, mesh, .. } => (entity, mesh.indices.len() / 3),
        r => panic!("unexpected result {r:?}"),
    };

    // get_scene still lists everything, flagging consumed sources.
    match e.execute(Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { entities, .. } => {
            for entity in &entities {
                let expected_hidden = entity.id != union;
                assert_eq!(entity.hidden, expected_hidden, "entity {} hidden flag", entity.id);
            }
        },
        r => panic!("unexpected result {r:?}"),
    }

    // Whole-document validation focuses on the finished solid.
    match e
        .execute(Command::Validate {
            doc: 1,
            entities: None,
            min_wall_mm: None,
            overhang_angle_deg: None,
            layer_height_mm: None,
            min_feature_mm: None,
            bridge_angle_deg: None,
        })
        .unwrap()
    {
        CommandResult::Validated { solids, sketches, skipped_hidden, .. } => {
            assert_eq!(solids.len(), 1);
            assert_eq!(solids[0].entity, union);
            assert!(sketches.is_empty());
            assert_eq!(skipped_hidden, 2);
        },
        r => panic!("unexpected result {r:?}"),
    }
    // Explicit entities still validate hidden sources.
    match e
        .execute(Command::Validate {
            doc: 1,
            entities: Some(vec![a]),
            min_wall_mm: None,
            overhang_angle_deg: None,
            layer_height_mm: None,
            min_feature_mm: None,
            bridge_angle_deg: None,
        })
        .unwrap()
    {
        CommandResult::Validated { solids, skipped_hidden, .. } => {
            assert_eq!(solids.len(), 1);
            assert_eq!(solids[0].entity, a);
            assert_eq!(skipped_hidden, 0);
        },
        r => panic!("unexpected result {r:?}"),
    }

    // Default STL export writes only the finished solid.
    let (path, path_s) = temp_file("wright_hidden_sources.stl");
    match e
        .execute(Command::ExportStl {
            doc: 1,
            path: path_s,
            entities: None,
            config: None,
        })
        .unwrap()
    {
        CommandResult::StlExported { tris, .. } => {
            assert_eq!(tris, union_tris, "default export must skip hidden sources");
        },
        r => panic!("unexpected result {r:?}"),
    }
    let _ = std::fs::remove_file(&path);

    // Default mass properties measures only the visible result.
    match e
        .execute(Command::MassProperties {
            doc: 1,
            entities: None,
            material: None,
            density_g_cm3: None,
        })
        .unwrap()
    {
        CommandResult::MassPropertiesMeasured(report) => {
            assert_eq!(report.solids.len(), 1);
            assert_eq!(report.solids[0].entity, union);
        },
        r => panic!("unexpected result {r:?}"),
    }

    // Rendering skips hidden sources by default; include_hidden shows them,
    // and deleting them leaves the default render bit-identical.
    let render = |e: &mut Engine, include_hidden: bool| -> String {
        match e
            .execute(Command::RenderOffscreen {
                doc: 1,
                width: Some(120),
                height: Some(90),
                eye: None,
                target: None,
                up: None,
                fov_deg: None,
                ortho: None,
                background: None,
                path: None,
                include_hidden,
                entities: None,
                poses: None,
            })
            .unwrap()
        {
            CommandResult::Rendered { png_base64, .. } => png_base64,
            r => panic!("unexpected result {r:?}"),
        }
    };
    let default_png = render(&mut e, false);
    let all_png = render(&mut e, true);
    assert_ne!(default_png, all_png, "include_hidden must show the operands");
    // Naming a hidden operand explicitly draws it without include_hidden.
    let explicit_png = match e
        .execute(Command::RenderOffscreen {
            doc: 1,
            width: Some(120),
            height: Some(90),
            eye: None,
            target: None,
            up: None,
            fov_deg: None,
            ortho: None,
            background: None,
            path: None,
            include_hidden: false,
            entities: Some(vec![a]),
            poses: None,
        })
        .unwrap()
    {
        CommandResult::Rendered { png_base64, entities, .. } => {
            assert_eq!(entities, Some(vec![a]));
            png_base64
        },
        r => panic!("unexpected result {r:?}"),
    };
    assert_ne!(explicit_png, default_png, "explicit entities include hidden sources");
    e.execute(Command::Delete { doc: 1, entity: a }).unwrap();
    e.execute(Command::Delete { doc: 1, entity: b }).unwrap();
    assert_eq!(render(&mut e, false), default_png);

    // Deleting the boolean unhides its sources; hidden is derived, not stored.
    let mut e = engine();
    let a = add_box(&mut e, [0.0; 3], [10.0; 3]);
    let b = add_box(&mut e, [5.0, 0.0, 0.0], [10.0; 3]);
    let union = match e
        .execute(Command::Boolean {
            doc: 1,
            op: BooleanOp::Union,
            entities: vec![a, b],
            name: None,
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    e.execute(Command::Delete { doc: 1, entity: union }).unwrap();
    assert!(!entity_snapshot(&mut e, a).hidden);
    assert!(!entity_snapshot(&mut e, b).hidden);
}

#[test]
fn construction_sketches_behind_consumed_solids_are_hidden() {
    let mut e = engine();
    let (s, _) = rect_sketch(&mut e, 20.0, 20.0);
    let (solid, _, _) = extrude(&mut e, s, num(5.0));
    let cutter = add_box(&mut e, [0.0, 0.0, 2.5], [10.0, 10.0, 10.0]);
    let result = match e
        .execute(Command::Boolean {
            doc: 1,
            op: BooleanOp::Difference,
            entities: vec![solid, cutter],
            name: None,
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    assert!(entity_snapshot(&mut e, s).hidden, "construction sketch hides with its solid");
    assert!(entity_snapshot(&mut e, solid).hidden);
    assert!(entity_snapshot(&mut e, cutter).hidden);
    assert!(!entity_snapshot(&mut e, result).hidden);
    match e
        .execute(Command::Validate {
            doc: 1,
            entities: None,
            min_wall_mm: None,
            overhang_angle_deg: None,
            layer_height_mm: None,
            min_feature_mm: None,
            bridge_angle_deg: None,
        })
        .unwrap()
    {
        CommandResult::Validated { solids, sketches, skipped_hidden, .. } => {
            assert_eq!(solids.len(), 1);
            assert_eq!(solids[0].entity, result);
            assert!(sketches.is_empty());
            assert_eq!(skipped_hidden, 3);
        },
        r => panic!("unexpected result {r:?}"),
    }
}

#[test]
fn extruded_solid_exports_to_stl() {
    let mut e = engine();
    let (s, _) = rect_sketch(&mut e, 10.0, 10.0);
    extrude(&mut e, s, num(5.0));
    let path = std::env::temp_dir().join("wright_extrude.stl");
    let path_str = path.to_string_lossy().to_string();
    match e.execute(Command::ExportStl { doc: 1, path: path_str, entities: None, config: None }).unwrap() {
        CommandResult::StlExported { tris, bytes, .. } => {
            assert_eq!(tris, 12);
            assert_eq!(bytes, 84 + 12 * 50);
        },
        r => panic!("unexpected result {r:?}"),
    }
    let _ = std::fs::remove_file(&path);
}

#[test]
fn extrude_is_deterministic_across_engines() {
    let build = || {
        let mut e = engine();
        let (s, _) = rect_sketch(&mut e, 33.0, 17.0);
        let (id, volume, _) = extrude(&mut e, s, num(4.5));
        let snap = entity_snapshot(&mut e, id);
        let mesh = snap.mesh.unwrap(); (mesh.positions, mesh.indices, volume.to_bits())
    };
    assert_eq!(build(), build());
}

#[test]
fn undo_restores_extrude() {
    let mut e = engine();
    let (s, _) = rect_sketch(&mut e, 10.0, 10.0);
    let (id, volume, _) = extrude(&mut e, s, num(2.0));
    e.execute(Command::Undo { doc: 1 }).unwrap();
    match e.execute(Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { entities, .. } => {
            assert_eq!(entities.len(), 1, "undo removes the solid");
            assert_eq!(entities[0].id, s);
        },
        r => panic!("unexpected result {r:?}"),
    }
    e.execute(Command::Redo { doc: 1 }).unwrap();
    match e.execute(Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { entities, .. } => {
            let solid = entities.iter().find(|x| x.id == id).expect("solid restored");
            let zs: Vec<f64> = solid.mesh.as_ref().unwrap().positions.iter().map(|p| p[2] as f64).collect();
            let z = zs.iter().cloned().fold(f64::MIN, f64::max) - zs.iter().cloned().fold(f64::MAX, f64::min);
            assert!((z - 2.0).abs() < 1e-6);
        },
        r => panic!("unexpected result {r:?}"),
    }
    assert!((volume - 200.0).abs() < 1e-6);
}

#[test]
fn transforming_a_sketch_moves_its_solids() {
    let mut e = engine();
    let (s, _) = rect_sketch(&mut e, 10.0, 10.0);
    let (id, _, _) = extrude(&mut e, s, num(2.0));
    e.execute(Command::Transform {
        doc: 1,
        entity: s,
        translation: Some([num(0.0), num(0.0), num(10.0)]),
        rotation_deg: None,
        scale: None,
        compose: false,
    pivot: None,
    })
    .unwrap();
    let snap = entity_snapshot(&mut e, id);
    assert_eq!(snap.translation, [0.0, 0.0, 10.0], "solid must follow the sketch placement");
}

// --- sketches on faces and datum planes ----------------------------------

#[test]
fn datum_planes_place_the_sketch_frame() {
    use wright_protocol::DatumPlane;

    let mut e = engine();
    // Default: XY at the origin.
    let xy = add_sketch(&mut e, "xy");
    let f = sketch_frame(&mut e, xy);
    assert!(close_to(f.origin, [0.0; 3], 1e-9));
    assert!(close_to(f.normal, [0.0, 0.0, 1.0], 1e-9));
    assert!(close_to(f.x_axis, [1.0, 0.0, 0.0], 1e-9));

    // Offset along the normal, right-handed local axes.
    let xz = add_sketch_on(
        &mut e,
        "front",
        SketchPlane::Datum { plane: DatumPlane::Xz, offset: Some(num(7.0)) },
    );
    let f = sketch_frame(&mut e, xz);
    assert!(close_to(f.origin, [0.0, -7.0, 0.0], 1e-9), "{:?}", f.origin);
    assert!(close_to(f.normal, [0.0, -1.0, 0.0], 1e-9));
    assert!(close_to(f.x_axis, [1.0, 0.0, 0.0], 1e-9));

    let yz = add_sketch_on(
        &mut e,
        "right",
        SketchPlane::Datum { plane: DatumPlane::Yz, offset: Some(num(3.0)) },
    );
    let f = sketch_frame(&mut e, yz);
    assert!(close_to(f.origin, [3.0, 0.0, 0.0], 1e-9), "{:?}", f.origin);
    assert!(close_to(f.normal, [1.0, 0.0, 0.0], 1e-9));
    assert!(close_to(f.x_axis, [0.0, 1.0, 0.0], 1e-9));

    // The plane offset may be an expression and follows a knob.
    e.execute(Command::SetParameter {
        doc: 1,
        name: "plate".into(),
        value: num(2.0),
        description: None,
                min: None,
        max: None,
        step: None,
        unit: None,
        derived: false,
    })
    .unwrap();
    let param = add_sketch_on(
        &mut e,
        "param",
        SketchPlane::Datum {
            plane: DatumPlane::Xy,
            offset: Some(Scalar::Expression("plate*3".into())),
        },
    );
    assert!((sketch_frame(&mut e, param).origin[2] - 6.0).abs() < 1e-9);
    e.execute(Command::SetParameter { doc: 1, name: "plate".into(), value: num(4.0), description: None, min: None, max: None, step: None, unit: None, derived: false })
        .unwrap();
    assert!((sketch_frame(&mut e, param).origin[2] - 12.0).abs() < 1e-9);
}

#[test]
fn custom_plane_projects_an_in_plane_x_axis() {
    let mut e = engine();
    let s = add_sketch_on(
        &mut e,
        "tilted",
        SketchPlane::Custom {
            origin: [num(1.0), num(2.0), num(3.0)],
            normal: [num(1.0), num(0.0), num(1.0)],
            x_axis: Some([num(2.0), num(0.0), num(-2.0)]),
        },
    );
    let f = sketch_frame(&mut e, s);
    assert!(close_to(f.origin, [1.0, 2.0, 3.0], 1e-9));
    let inv = 1.0 / 2.0f64.sqrt();
    assert!(close_to(f.normal, [inv, 0.0, inv], 1e-9), "{:?}", f.normal);
    assert!(close_to(f.x_axis, [inv, 0.0, -inv], 1e-9), "{:?}", f.x_axis);
}

#[test]
fn custom_plane_vectors_accept_expressions_and_follow_knobs() {
    let mut e = engine();
    set_param(&mut e, "h", 3.0);
    set_param(&mut e, "tilt", 1.0);
    let s = add_sketch_on(
        &mut e,
        "parametric",
        SketchPlane::Custom {
            origin: [num(0.0), num(0.0), Scalar::Expression("h".into())],
            normal: [
                Scalar::Expression("tilt".into()),
                num(0.0),
                num(1.0),
            ],
            x_axis: Some([
                Scalar::Expression("2*tilt".into()),
                num(0.0),
                Scalar::Expression("-2*tilt".into()),
            ]),
        },
    );
    let f = sketch_frame(&mut e, s);
    assert!(close_to(f.origin, [0.0, 0.0, 3.0], 1e-9), "{:?}", f.origin);
    let inv = 1.0 / 2.0f64.sqrt();
    assert!(close_to(f.normal, [inv, 0.0, inv], 1e-9), "{:?}", f.normal);
    assert!(close_to(f.x_axis, [inv, 0.0, -inv], 1e-9), "{:?}", f.x_axis);

    set_param(&mut e, "h", 7.0);
    let f = sketch_frame(&mut e, s);
    assert!(close_to(f.origin, [0.0, 0.0, 7.0], 1e-9), "{:?}", f.origin);
}

#[test]
fn sketch_on_the_top_face_extrudes_outward_or_into_the_body() {
    let mut e = engine();
    // Base spans z = 0..10; its top face is z = 10.
    let base = add_box(&mut e, [0.0, 0.0, 5.0], [40.0, 30.0, 10.0]);
    let top = add_sketch_on(&mut e, "top", face_plane(base, [0.0, 0.0, 1.0]));
    let f = sketch_frame(&mut e, top);
    assert!(close_to(f.origin, [0.0, 0.0, 10.0], 1e-6), "{:?}", f.origin);
    assert!(close_to(f.normal, [0.0, 0.0, 1.0], 1e-9));
    assert!(close_to(f.x_axis, [1.0, 0.0, 0.0], 1e-9));
    rect_in_sketch(&mut e, top, 10.0, 8.0);

    // Positive: material in front of the face.
    let (boss, volume, _) = extrude(&mut e, top, num(4.0));
    assert!((volume - 320.0).abs() < 1e-6, "volume {volume}");
    let bb = entity_snapshot(&mut e, boss).world_bbox;
    assert!((bb.min[2] - 10.0).abs() < 1e-5 && (bb.max[2] - 14.0).abs() < 1e-5, "{bb:?}");

    // Negative: the same profile goes into the body instead.
    let mut into = engine();
    let base = add_box(&mut into, [0.0, 0.0, 5.0], [40.0, 30.0, 10.0]);
    let top = add_sketch_on(&mut into, "top", face_plane(base, [0.0, 0.0, 1.0]));
    rect_in_sketch(&mut into, top, 10.0, 8.0);
    let (cutter, _, _) = extrude(&mut into, top, num(-3.0));
    let bb = entity_snapshot(&mut into, cutter).world_bbox;
    assert!((bb.min[2] - 7.0).abs() < 1e-5 && (bb.max[2] - 10.0).abs() < 1e-5, "{bb:?}");
}

#[test]
fn a_planar_cap_is_one_face_even_when_tessellated() {
    let mut e = engine();
    // A 32-facet cylinder's top cap: the fan's triangles are coplanar,
    // so they must group into one face, not 32 slivers.
    let post = match e
        .execute(Command::AddCylinder {
            doc: 1,
            name: "post".into(),
            center: [num(0.0), num(0.0), num(10.0)],
            radius: num(10.0),
            height: num(20.0),
            segments: Some(32),
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    let top = add_sketch_on(&mut e, "cap", face_plane(post, [0.0, 0.0, 1.0]));
    let f = sketch_frame(&mut e, top);
    assert!(close_to(f.origin, [0.0, 0.0, 20.0], 1e-5), "{:?}", f.origin);
    assert!(close_to(f.normal, [0.0, 0.0, 1.0], 1e-9));
    assert!(close_to(f.x_axis, [1.0, 0.0, 0.0], 1e-9));
}

#[test]
fn a_face_sketch_pocket_cuts_the_body() {
    let mut e = engine();
    let base = add_box(&mut e, [0.0, 0.0, 5.0], [40.0, 30.0, 10.0]);
    let top = add_sketch_on(&mut e, "pocket", face_plane(base, [0.0, 0.0, 1.0]));

    // A 10 x 8 rectangle around the face origin.
    let pts = [[-5.0, -4.0], [5.0, -4.0], [5.0, 4.0], [-5.0, 4.0]];
    for i in 0..4 {
        add_line(&mut e, top, pts[i], pts[(i + 1) % 4]);
    }
    let (cutter, cutter_volume, _) = extrude(&mut e, top, num(-3.0));
    assert!((cutter_volume - 240.0).abs() < 1e-6);

    let result = match e
        .execute(Command::Boolean {
            doc: 1,
            op: BooleanOp::Difference,
            entities: vec![base, cutter],
            name: Some("pocketed".into()),
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    let snap = entity_snapshot(&mut e, result);
    let volume = crate::fillet::signed_volume(snap.mesh.as_ref().unwrap());
    assert!((volume - (12000.0 - 240.0)).abs() < 1e-3, "volume {volume}");
    // The pocket is open at the top, so the world bbox is unchanged.
    assert!((snap.world_bbox.max[2] - 10.0).abs() < 1e-5);
}

#[test]
fn a_face_sketch_follows_a_parameter_change() {
    let mut e = engine();
    e.execute(Command::SetParameter { doc: 1, name: "h".into(), value: num(10.0), description: None, min: None, max: None, step: None, unit: None, derived: false })
        .unwrap();
    let base = match e
        .execute(Command::AddBox {
            doc: 1,
            name: "base".into(),
            center: [num(0.0), num(0.0), Scalar::Expression("h/2".into())],
            size: [num(40.0), num(30.0), Scalar::Expression("h".into())],
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    // No `near`: the +Z normal alone is unambiguous, so the sketch
    // follows the top face as the body grows.
    let top = add_sketch_on(&mut e, "top", face_plane(base, [0.0, 0.0, 1.0]));
    rect_in_sketch(&mut e, top, 10.0, 8.0);
    let (boss, _, _) = extrude(&mut e, top, num(2.0));

    let bb = entity_snapshot(&mut e, boss).world_bbox;
    assert!((bb.min[2] - 10.0).abs() < 1e-5 && (bb.max[2] - 12.0).abs() < 1e-5, "{bb:?}");

    e.execute(Command::SetParameter { doc: 1, name: "h".into(), value: num(25.0), description: None, min: None, max: None, step: None, unit: None, derived: false })
        .unwrap();
    assert!((sketch_frame(&mut e, top).origin[2] - 25.0).abs() < 1e-5);
    let bb = entity_snapshot(&mut e, boss).world_bbox;
    assert!((bb.min[2] - 25.0).abs() < 1e-5 && (bb.max[2] - 27.0).abs() < 1e-5, "{bb:?}");
}

#[test]
fn near_selects_between_parallel_faces() {
    let mut e = engine();
    let base = add_box(&mut e, [0.0, 0.0, 5.0], [40.0, 40.0, 10.0]);
    let boss = add_box(&mut e, [0.0, 0.0, 10.0], [10.0, 10.0, 20.0]);
    let fused = match e
        .execute(Command::Boolean {
            doc: 1,
            op: BooleanOp::Union,
            entities: vec![base, boss],
            name: None,
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };

    // Largest +Z face (the base shoulder at z = 10) when no point is given.
    let shoulder = add_sketch_on(&mut e, "shoulder", face_plane(fused, [0.0, 0.0, 1.0]));
    assert!((sketch_frame(&mut e, shoulder).origin[2] - 10.0).abs() < 1e-5);

    let boss_top = add_sketch_on(
        &mut e,
        "boss_top",
        SketchPlane::Face {
            entity: fused,
            near: Some([num(0.0), num(0.0), num(20.0)]),
            normal: Some([num(0.0), num(0.0), num(1.0)]),
            angle_tol_deg: None,
            expect: None,
        },
    );
    let f = sketch_frame(&mut e, boss_top);
    assert!((f.origin[2] - 20.0).abs() < 1e-5, "{:?}", f.origin);
}

#[test]
fn a_face_sketch_uses_the_world_aligned_frame_of_a_rotated_entity() {
    let mut e = engine();
    let base = add_box(&mut e, [0.0, 0.0, 0.0], [40.0, 20.0, 10.0]);
    // Tip the box onto its side: the original top face now points -Y, so
    // its plane is world XZ. The sketch X stays world +X (a plane has no
    // intrinsic X) and the extrude normal follows the face.
    e.execute(Command::Transform {
        doc: 1,
        entity: base,
        translation: None,
        rotation_deg: Some([num(90.0), num(0.0), num(0.0)]),
        scale: None,
        compose: false,
    pivot: None,
    })
    .unwrap();
    let side = add_sketch_on(&mut e, "side", face_plane(base, [0.0, -1.0, 0.0]));
    let f = sketch_frame(&mut e, side);
    assert!(close_to(f.normal, [0.0, -1.0, 0.0], 1e-6), "{:?}", f.normal);
    assert!(close_to(f.x_axis, [1.0, 0.0, 0.0], 1e-5), "{:?}", f.x_axis);
    assert!(close_to(f.origin, [0.0, -5.0, 0.0], 1e-5), "{:?}", f.origin);
}

#[test]
fn bad_sketch_planes_are_rejected_with_hints() {
    let mut e = engine();
    let box_id = add_box(&mut e, [0.0; 3], [10.0; 3]);
    let sketch = add_sketch(&mut e, "s");

    let err = e
        .execute(Command::AddSketch {
            doc: 1,
            name: "bad".into(),
            plane: Some(face_plane(sketch, [0.0, 0.0, 1.0])),
        })
        .unwrap_err();
    assert!(err.to_string().contains("is a sketch"), "{err}");
    assert!(err.to_string().contains("datum plane"), "{err}");

    let err = e
        .execute(Command::AddSketch {
            doc: 1,
            name: "bad".into(),
            plane: Some(face_plane(box_id, [1.0, 1.0, 0.0])),
        })
        .unwrap_err();
    assert!(err.to_string().contains("no face with outward normal"), "{err}");
    assert!(err.to_string().contains("available face normals"), "{err}");

    let err = e
        .execute(Command::AddSketch {
            doc: 1,
            name: "bad".into(),
            plane: Some(SketchPlane::Custom {
                origin: [num(0.0), num(0.0), num(0.0)],
                normal: [num(0.0), num(0.0), num(0.0)],
                x_axis: None,
            }),
        })
        .unwrap_err();
    assert!(err.to_string().contains("normal must be a non-zero vector"), "{err}");

    let err = e
        .execute(Command::AddSketch {
            doc: 1,
            name: "bad".into(),
            plane: Some(SketchPlane::Face {
                entity: box_id,
                near: None,
                normal: Some([num(0.0), num(0.0), num(1.0)]),
                angle_tol_deg: Some(0.0),
                expect: None,
            }),
        })
        .unwrap_err();
    assert!(err.to_string().contains("angle_tol_deg"), "{err}");

    // None of the failures left a program entry behind.
    let program_len = match e.execute(Command::GetProgram { doc: 1 }).unwrap() {
        CommandResult::Program { program, .. } => program.len(),
        r => panic!("unexpected result {r:?}"),
    };
    assert_eq!(program_len, 2, "box + the good sketch only");
}

#[test]
fn face_sketch_round_trips_through_save_open() {
    let (path, path_s) = temp_file("wright_face_sketch.wcad");
    let mut a = engine();
    a.execute(Command::SetParameter { doc: 1, name: "h".into(), value: num(10.0), description: None, min: None, max: None, step: None, unit: None, derived: false })
        .unwrap();
    let base = match a
        .execute(Command::AddBox {
            doc: 1,
            name: "base".into(),
            center: [num(0.0), num(0.0), Scalar::Expression("h/2".into())],
            size: [num(40.0), num(30.0), Scalar::Expression("h".into())],
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    let top = add_sketch_on(&mut a, "top", face_plane(base, [0.0, 0.0, 1.0]));
    rect_in_sketch(&mut a, top, 10.0, 8.0);
    extrude(&mut a, top, num(3.0));
    let before = entities_json(&mut a, 1);

    a.execute(Command::SaveDocument { doc: 1, path: path_s.clone(), source: None }).unwrap();
    let text = std::fs::read_to_string(&path).unwrap();
    assert!(text.contains("\"face\""), "the plane reference is part of the program");
    assert!(text.contains("\"normal\""), "{text}");

    let mut b = Engine::new();
    b.execute(Command::OpenDocument { path: path_s.clone(), name: None }).unwrap();
    assert_eq!(before, entities_json(&mut b, 1), "replay must reproduce the face placement");

    // A plane reference must round-trip byte-for-byte too.
    let (path2, path2_s) = temp_file("wright_face_sketch_2.wcad");
    b.execute(Command::SaveDocument { doc: 1, path: path2_s, source: None }).unwrap();
    assert_eq!(
        std::fs::read(&path).unwrap(),
        std::fs::read(&path2).unwrap(),
        "save -> open -> save must be a no-op diff with a plane reference"
    );

    // And the opened document still follows its knob.
    b.execute(Command::SetParameter { doc: 1, name: "h".into(), value: num(20.0), description: None, min: None, max: None, step: None, unit: None, derived: false })
        .unwrap();
    let bb = entity_snapshot(&mut b, 3).world_bbox;
    assert!((bb.min[2] - 20.0).abs() < 1e-5 && (bb.max[2] - 23.0).abs() < 1e-5, "{bb:?}");

    let _ = std::fs::remove_file(&path);
    let _ = std::fs::remove_file(&path2);
}

/// Turning a knob (no description passed) must keep the label the
/// author wrote — the whole point of "the user only turns parameters".
#[test]
fn changing_a_parameter_keeps_its_description() {
    let mut e = engine();
    e.execute(Command::SetParameter {
        doc: 1,
        name: "wall".into(),
        value: num(2.0),
        description: Some("wall thickness".into()),
                min: None,
        max: None,
        step: None,
        unit: None,
        derived: false,
    })
    .unwrap();
    e.execute(Command::SetParameter {
        doc: 1,
        name: "wall".into(),
        value: num(3.0),
        description: None,
                min: None,
        max: None,
        step: None,
        unit: None,
        derived: false,
    })
    .unwrap();
    match e.execute(Command::GetParameters { doc: 1 }).unwrap() {
        CommandResult::Parameters { params, .. } => {
            assert_eq!(params.len(), 1);
            assert_eq!(params[0].value, 3.0);
            assert_eq!(params[0].description.as_deref(), Some("wall thickness"));
        },
        r => panic!("unexpected result {r:?}"),
    }
}

// --- save / open ---------------------------------------------------------

/// Deterministic signature of a document's entities: ids, names, exact
/// placement and mesh bits. Comparing the serialized snapshots catches
/// any drift in replay.
fn entities_json(e: &mut Engine, doc: DocId) -> String {
    match e.execute(Command::GetScene { doc, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { entities, .. } => serde_json::to_string(&entities).unwrap(),
        r => panic!("unexpected result {r:?}"),
    }
}

/// Z extent of the whole scene (solids and sketch ribbons both sit at
/// z = 0..height, so this measures the extrusion).
fn scene_z_extent(e: &mut Engine, doc: DocId) -> f64 {
    match e.execute(Command::GetScene { doc, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { entities, .. } => {
            let zs: Vec<f64> = entities
                .iter()
                .flat_map(|x| x.mesh.as_ref().unwrap().positions.iter().map(|p| p[2] as f64))
                .collect();
            let hi = zs.iter().cloned().fold(f64::MIN, f64::max);
            let lo = zs.iter().cloned().fold(f64::MAX, f64::min);
            hi - lo
        },
        r => panic!("unexpected result {r:?}"),
    }
}

fn temp_file(name: &str) -> (std::path::PathBuf, String) {
    let path = std::env::temp_dir().join(name);
    let s = path.to_string_lossy().into_owned();
    (path, s)
}

#[test]
fn save_open_round_trips_a_parametric_document() {
    let (path, path_s) = temp_file("wright_roundtrip.wcad");

    let mut a = engine();
    a.execute(Command::SetParameter {
        doc: 1,
        name: "thickness".into(),
        value: num(5.0),
        description: Some("plate".into()),
                min: None,
        max: None,
        step: None,
        unit: None,
        derived: false,
    })
    .unwrap();
    let (sketch, _) = rect_sketch(&mut a, 30.0, 20.0);
    let (_, volume, _) = extrude(&mut a, sketch, Scalar::Expression("thickness".into()));
    assert!((volume - 3000.0).abs() < 1e-6);
    let before = entities_json(&mut a, 1);

    match a
        .execute(Command::SaveDocument { doc: 1, path: path_s.clone(), source: None })
        .unwrap()
    {
        CommandResult::DocumentSaved { bytes, commands, params, path, .. } => {
            assert!(bytes > 0);
            // add_sketch + 4 lines + 8 constraints + extrude
            assert_eq!(commands, 14);
            assert_eq!(params, 1);
            assert!(path.ends_with("wright_roundtrip.wcad"), "{path}");
        },
        r => panic!("unexpected result {r:?}"),
    }

    let mut b = Engine::new();
    match b
        .execute(Command::OpenDocument { path: path_s.clone(), name: None })
        .unwrap()
    {
        CommandResult::DocumentOpened { doc, name, commands, params, entities, units } => {
            assert_eq!(units, wright_protocol::LengthUnit::Millimeter);
            assert_eq!(doc, 1, "a fresh engine allocates id 1");
            assert_eq!(name, "test");
            assert_eq!(commands, 14);
            assert_eq!(params, 1);
            assert_eq!(entities, 2, "sketch + solid");
        },
        r => panic!("unexpected result {r:?}"),
    }
    // Replay must reproduce ids, placement and every mesh bit.
    assert_eq!(before, entities_json(&mut b, 1));

    let _ = std::fs::remove_file(&path);
}

#[test]
fn save_is_byte_stable_across_reopen() {
    let (p1, p1s) = temp_file("wright_stable_a.wcad");
    let (p2, p2s) = temp_file("wright_stable_b.wcad");

    let mut a = engine();
    rect_sketch(&mut a, 10.0, 10.0);
    let source = SourceDoc { language: "python".into(), text: "print('hi')\n".into() };
    a.execute(Command::SaveDocument {
        doc: 1,
        path: p1s.clone(),
        source: Some(source),
    })
    .unwrap();

    // Open in a fresh engine, then save again without passing a source:
    // the recipe stored on the document must come back out.
    let mut b = Engine::new();
    b.execute(Command::OpenDocument { path: p1s.clone(), name: None }).unwrap();
    b.execute(Command::SaveDocument { doc: 1, path: p2s.clone(), source: None }).unwrap();

    let first = std::fs::read(&p1).unwrap();
    let second = std::fs::read(&p2).unwrap();
    assert_eq!(first, second, "save -> open -> save must be a no-op diff");

    let text = String::from_utf8(first).unwrap();
    assert!(text.contains("\"format\": \"wright-document\""));
    assert!(text.contains("\"version\": 13"));
    assert!(text.contains("print('hi')"), "the embedded source is preserved");
    // The file is the program, not the geometry.
    assert!(!text.contains("\"mesh\""));
    assert!(!text.contains("positions"));

    let _ = std::fs::remove_file(&p1);
    let _ = std::fs::remove_file(&p2);
}

#[test]
fn open_rejects_bad_files_with_actionable_hints() {
    let (path, path_s) = temp_file("wright_bad.wcad");

    std::fs::write(&path, "{ not json").unwrap();
    let err = Engine::new()
        .execute(Command::OpenDocument { path: path_s.clone(), name: None })
        .unwrap_err();
    assert!(err.to_string().contains("cannot parse document"), "{err}");
    assert!(err.to_string().contains("save_document"), "{err}");

    std::fs::write(&path, r#"{"format":"something-else","version":1,"name":"x"}"#).unwrap();
    let err = Engine::new()
        .execute(Command::OpenDocument { path: path_s.clone(), name: None })
        .unwrap_err();
    assert!(err.to_string().contains("not an wright document"), "{err}");

    std::fs::write(&path, r#"{"format":"wright-document","version":99,"name":"x"}"#).unwrap();
    let err = Engine::new()
        .execute(Command::OpenDocument { path: path_s.clone(), name: None })
        .unwrap_err();
    assert!(err.to_string().contains("version 99"), "{err}");

    let err = Engine::new()
        .execute(Command::OpenDocument {
            path: "/nonexistent/nope.wcad".into(),
            name: None,
        })
        .unwrap_err();
    assert!(err.to_string().contains("cannot read document"), "{err}");

    let _ = std::fs::remove_file(&path);
}

/// The file's commands are normalized to doc 1 so saves are stable; on
/// open they must be rebound to the id the engine actually allocated,
/// or replay would target a document that does not exist.
#[test]
fn open_rebinds_doc_ids_so_the_program_still_replays() {
    let (path, path_s) = temp_file("wright_rebind.wcad");

    let mut a = engine();
    a.execute(Command::SetParameter {
        doc: 1,
        name: "h".into(),
        value: num(4.0),
        description: None,
                min: None,
        max: None,
        step: None,
        unit: None,
        derived: false,
    })
    .unwrap();
    let (sketch, _) = rect_sketch(&mut a, 20.0, 20.0);
    extrude(&mut a, sketch, Scalar::Expression("h".into()));
    a.execute(Command::SaveDocument { doc: 1, path: path_s.clone(), source: None })
        .unwrap();

    // The fresh engine already owns doc 1, so the opened file lands on 2.
    let mut b = engine();
    match b
        .execute(Command::OpenDocument { path: path_s.clone(), name: Some("copy".into()) })
        .unwrap()
    {
        CommandResult::DocumentOpened { doc, name, .. } => {
            assert_eq!(doc, 2);
            assert_eq!(name, "copy");
        },
        r => panic!("unexpected result {r:?}"),
    }
    assert!((scene_z_extent(&mut b, 2) - 4.0).abs() < 1e-6);

    // A parameter change replays the whole program against doc 2.
    b.execute(Command::SetParameter {
        doc: 2,
        name: "h".into(),
        value: num(9.0),
        description: None,
                min: None,
        max: None,
        step: None,
        unit: None,
        derived: false,
    })
    .unwrap();
    assert!((scene_z_extent(&mut b, 2) - 9.0).abs() < 1e-6);

    // The original document is untouched.
    assert!((scene_z_extent(&mut a, 1) - 4.0).abs() < 1e-6);

    let _ = std::fs::remove_file(&path);
}

#[test]
fn get_program_exposes_params_and_expression_arguments() {
    let mut e = engine();
    e.execute(Command::SetParameter {
        doc: 1,
        name: "thickness".into(),
        value: num(6.0),
        description: Some("plate".into()),
                min: None,
        max: None,
        step: None,
        unit: None,
        derived: false,
    })
    .unwrap();
    let (sketch, _) = rect_sketch(&mut e, 10.0, 10.0);
    extrude(&mut e, sketch, Scalar::Expression("thickness".into()));

    match e.execute(Command::GetProgram { doc: 1 }).unwrap() {
        CommandResult::Program { name, params, program, .. } => {
            assert_eq!(name, "test");
            assert_eq!(params.len(), 1);
            assert_eq!(params[0].name, "thickness");
            assert_eq!(params[0].value, 6.0);
            assert_eq!(params[0].description.as_deref(), Some("plate"));

            let distances: Vec<_> = program
                .iter()
                .filter_map(|c| match c {
                    Command::Extrude { distance, .. } => Some(distance.clone()),
                    _ => None,
                })
                .collect();
            assert_eq!(distances.len(), 1);
            assert!(
                matches!(&distances[0], Scalar::Expression(s) if s == "thickness"),
                "the program keeps the expression, not the resolved number"
            );
        },
        r => panic!("unexpected result {r:?}"),
    }
}

/// The script is the source of truth: a saved `.wcad` carries the
/// recipe, and `get_program` hands it back after a reopen so a handoff
/// can recover the source without executing it.
#[test]
fn get_program_recovers_the_embedded_script() {
    let (path, path_s) = temp_file("wright_program_source.wcad");
    let (path2, path2_s) = temp_file("wright_program_source_2.wcad");
    let source = SourceDoc {
        language: "python".into(),
        text: "print('the recipe')\n".into(),
    };

    let mut a = engine();
    rect_sketch(&mut a, 10.0, 10.0);
    match a.execute(Command::GetProgram { doc: 1 }).unwrap() {
        CommandResult::Program { source: None, .. } => {},
        r => panic!("a fresh document has no embedded source: {r:?}"),
    }
    a.execute(Command::SaveDocument {
        doc: 1,
        path: path_s.clone(),
        source: Some(source.clone()),
    })
    .unwrap();
    // The live document remembers what it just wrote.
    match a.execute(Command::GetProgram { doc: 1 }).unwrap() {
        CommandResult::Program { source: Some(s), .. } => assert_eq!(s.text, source.text),
        r => panic!("save_document must remember the provided source: {r:?}"),
    }

    let mut b = Engine::new();
    b.execute(Command::OpenDocument { path: path_s.clone(), name: None }).unwrap();
    match b.execute(Command::GetProgram { doc: 1 }).unwrap() {
        CommandResult::Program { source: Some(s), .. } => {
            assert_eq!(s.language, "python");
            assert_eq!(s.text, source.text);
        },
        r => panic!("opened document must expose the embedded source: {r:?}"),
    }

    // A save without a source argument keeps the stored recipe.
    b.execute(Command::SaveDocument { doc: 1, path: path2_s.clone(), source: None }).unwrap();
    let mut c = Engine::new();
    c.execute(Command::OpenDocument { path: path2_s.clone(), name: None }).unwrap();
    match c.execute(Command::GetProgram { doc: 1 }).unwrap() {
        CommandResult::Program { source: Some(s), .. } => assert_eq!(s.text, source.text),
        r => panic!("save -> open -> save must keep the source: {r:?}"),
    }

    let _ = std::fs::remove_file(&path);
    let _ = std::fs::remove_file(&path2);
}

#[test]
fn save_empty_document_round_trips() {
    let (path, path_s) = temp_file("wright_empty.wcad");
    let mut a = engine();
    a.execute(Command::SaveDocument { doc: 1, path: path_s.clone(), source: None })
        .unwrap();

    let mut b = Engine::new();
    match b.execute(Command::OpenDocument { path: path_s.clone(), name: None }).unwrap() {
        CommandResult::DocumentOpened { commands, params, entities, .. } => {
            assert_eq!((commands, params, entities), (0, 0, 0));
        },
        r => panic!("unexpected result {r:?}"),
    }
    let _ = std::fs::remove_file(&path);
}

// --- feedback-driven fixes ------------------------------------------------

/// Explicit ids let one batch create a document and then address it —
/// the "create then populate costs two round trips" friction.
#[test]
fn create_document_accepts_an_explicit_id() {
    let mut e = Engine::new();
    match e.execute(Command::CreateDocument { name: "first".into(), doc: Some(10), units: None }).unwrap() {
        CommandResult::DocumentCreated { doc } => assert_eq!(doc, 10),
        r => panic!("unexpected result {r:?}"),
    }
    // Automatic allocation must stay clear of explicit ids.
    match e.execute(Command::CreateDocument { name: "next".into(), doc: None, units: None }).unwrap() {
        CommandResult::DocumentCreated { doc } => assert_eq!(doc, 11),
        r => panic!("unexpected result {r:?}"),
    }
    let err = e
        .execute(Command::CreateDocument { name: "dup".into(), doc: Some(10), units: None })
        .unwrap_err();
    assert!(err.to_string().contains("already exists"), "{err}");
    assert!(err.to_string().contains("list_documents"), "{err}");
    let err = e
        .execute(Command::CreateDocument { name: "zero".into(), doc: Some(0), units: None })
        .unwrap_err();
    assert!(err.to_string().contains("start at 1"), "{err}");

    // Both documents are usable.
    e.execute(Command::AddBox {
        doc: 10, name: "a".into(), center: vec3(0.0), size: vec3(1.0), color: None,
    })
    .unwrap();
    e.execute(Command::AddBox {
        doc: 11, name: "b".into(), center: vec3(0.0), size: vec3(1.0), color: None,
    })
    .unwrap();
}

/// A script that attaches to a shared engine reruns in place: clear keeps
/// the id/name, drops the program and geometry, and can be undone.
#[test]
fn clear_document_resets_in_place_and_undoes() {
    let mut e = engine();
    e.execute(Command::SetParameter {
        doc: 1, name: "w".into(), value: num(10.0), description: None,
                min: None,
        max: None,
        step: None,
        unit: None,
        derived: false,
    })
    .unwrap();
    e.execute(Command::AddBox {
        doc: 1, name: "base".into(), center: vec3(0.0), size: vec3(1.0), color: None,
    })
    .unwrap();

    match e.execute(Command::ClearDocument { doc: 1 }).unwrap() {
        CommandResult::Cleared { doc } => assert_eq!(doc, 1),
        r => panic!("unexpected result {r:?}"),
    }
    match e.execute(Command::ListDocuments).unwrap() {
        CommandResult::Documents { docs } => {
            assert_eq!(docs.len(), 1);
            assert_eq!(docs[0].doc, 1);
            assert_eq!(docs[0].name, "test");
            assert_eq!(docs[0].entity_count, 0);
        },
        r => panic!("unexpected result {r:?}"),
    }
    match e.execute(Command::GetProgram { doc: 1 }).unwrap() {
        CommandResult::Program { name, params, program, .. } => {
            assert_eq!(name, "test");
            assert!(params.is_empty());
            assert!(program.is_empty());
        },
        r => panic!("unexpected result {r:?}"),
    }

    // Fresh ids start at 1 again: a rerun is indistinguishable from a
    // new document, apart from the stable id/name.
    match e
        .execute(Command::AddBox {
            doc: 1, name: "again".into(), center: vec3(0.0), size: vec3(1.0), color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => assert_eq!(entity, 1),
        r => panic!("unexpected result {r:?}"),
    }

    // The clear is one undo step (the box added after it is another).
    e.execute(Command::Undo { doc: 1 }).unwrap();
    e.execute(Command::Undo { doc: 1 }).unwrap();
    match e.execute(Command::GetProgram { doc: 1 }).unwrap() {
        CommandResult::Program { params, program, .. } => {
            assert_eq!(params.len(), 1);
            assert_eq!(program.len(), 1);
        },
        r => panic!("unexpected result {r:?}"),
    }
}

/// The scene reports a world-space bbox alongside the local mesh, so a
/// transform is visible in inspection (not only in the render).
#[test]
fn scene_reports_a_world_space_bbox() {
    let mut e = engine();
    let id = match e
        .execute(Command::AddCylinder {
            doc: 1, name: "post".into(),
            center: [num(0.0), num(0.0), num(10.0)],
            radius: num(5.0), height: num(20.0), segments: Some(32), color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };

    let snap = entity_snapshot(&mut e, id);
    let bb = snap.world_bbox;
    // +Z cylinder, centered at z = 10, so it stands on the plane.
    assert!((bb.min[0] + 5.0).abs() < 1e-4 && (bb.max[0] - 5.0).abs() < 1e-4, "{bb:?}");
    assert!((bb.min[2] - 0.0).abs() < 1e-4 && (bb.max[2] - 20.0).abs() < 1e-4, "{bb:?}");

    // Lay it down along Y: the world bbox follows the transform while
    // the local mesh (and its bbox) is untouched.
    e.execute(Command::Transform {
        doc: 1, entity: id, translation: None,
        rotation_deg: Some([num(90.0), num(0.0), num(0.0)]), scale: None,
        compose: false,
    pivot: None,
    })
    .unwrap();
    let snap = entity_snapshot(&mut e, id);
    let bb = snap.world_bbox;
    let (z, y) = (bb.max[2] - bb.min[2], bb.max[1] - bb.min[1]);
    assert!((z - 10.0).abs() < 0.2, "world z extent {z} ({bb:?})");
    assert!((y - 20.0).abs() < 0.2, "world y extent {y} ({bb:?})");

    let local_z = snap.mesh.as_ref().unwrap().positions.iter().map(|p| p[2]).fold(f32::MIN, f32::max)
        - snap.mesh.as_ref().unwrap().positions.iter().map(|p| p[2]).fold(f32::MAX, f32::min);
    assert!((local_z - 20.0).abs() < 1e-4, "local mesh must stay axis-aligned ({local_z})");
}

// --- fillets and chamfers ------------------------------------------------

fn add_box(e: &mut Engine, center: [f64; 3], size: [f64; 3]) -> EntityId {
    match e
        .execute(Command::AddBox {
            doc: 1,
            name: "box".into(),
            center: [num(center[0]), num(center[1]), num(center[2])],
            size: [num(size[0]), num(size[1]), num(size[2])],
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    }
}

fn modified(result: CommandResult) -> (EntityId, u32, f64, Mesh) {
    match result {
        CommandResult::EntityModified { entity, edges, volume, mesh, .. } => {
            (entity, edges, volume, mesh)
        },
        r => panic!("unexpected result {r:?}"),
    }
}

/// A star-shaped prism with `points` spikes: 2×points vertical sharp edges.
fn star_prism(e: &mut Engine, points: usize, height: f64) -> EntityId {
    let n = points * 2;
    let pts: Vec<[f64; 2]> = (0..n)
        .map(|i| {
            let angle = i as f64 * std::f64::consts::TAU / n as f64;
            let radius = if i % 2 == 0 { 10.0 } else { 6.0 };
            [radius * angle.cos(), radius * angle.sin()]
        })
        .collect();
    let elements: Vec<SketchElement> = (0..n)
        .map(|i| SketchElement::Line {
            id: (i + 1) as u64,
            p1: pts[i],
            p2: pts[(i + 1) % n],
            construction: false,
        })
        .collect();
    let s = match e
        .execute(Command::AddSketchCurves {
            doc: 1,
            name: "star".into(),
            plane: None,
            elements,
            constraints: vec![],
        })
        .unwrap()
    {
        CommandResult::SketchBuilt { sketch, .. } => sketch,
        r => panic!("unexpected result {r:?}"),
    };
    extrude(e, s, num(height)).0
}

fn volume_of(e: &mut Engine, id: EntityId) -> f64 {
    fillet::signed_volume(entity_snapshot(e, id).mesh.as_ref().unwrap())
}

#[test]
fn fillet_rounds_edges_in_place_and_keeps_the_placement() {
    let mut e = engine();
    let id = add_box(&mut e, [0.0, 0.0, 5.0], [20.0, 20.0, 10.0]);
    e.execute(Command::Transform {
        doc: 1,
        entity: id,
        translation: None,
        rotation_deg: Some([num(0.0), num(0.0), num(45.0)]),
        scale: None,
        compose: false,
    pivot: None,
    })
    .unwrap();
    let before = entity_snapshot(&mut e, id);

    let (entity, edges, volume, mesh) = modified(
        e.execute(Command::Fillet {
            doc: 1,
            entity: id,
            radius: num(2.0),
            radius_end: None,
            extent: None,
            edges: None,
            min_angle_deg: None, segments: None, dry_run: false})
        .unwrap(),
    );
    assert_eq!(entity, id, "the entity is reshaped, not replaced");
    assert_eq!(edges, 12);
    // `volume` is world-space, `mesh` local; a rotation preserves volume
    // (up to the f32 round trip through the inverse transform).
    let local = fillet::signed_volume(&mesh);
    assert!((volume - local).abs() / volume < 1e-4, "{volume} vs {local}");
    assert!(volume < 4000.0, "filleting removes material ({volume})");

    let after = entity_snapshot(&mut e, id);
    assert_eq!(after.translation, before.translation);
    assert_eq!(after.rotation_deg, before.rotation_deg);
    assert_eq!(after.scale, before.scale);
    assert_eq!(after.name, before.name);
    // The fillet is tangent to the faces, so the *local* mesh bounds are
    // unchanged: the rounding happens inside them. (The tight world bbox
    // of a rotated box does shrink — its extreme point was the very
    // corner the fillet rounded — so that is not the invariant to check.)
    let local_bbox = |m: &Mesh| {
        let mut lo = [f64::MAX; 3];
        let mut hi = [f64::MIN; 3];
        for p in &m.positions {
            for k in 0..3 {
                lo[k] = lo[k].min(p[k] as f64);
                hi[k] = hi[k].max(p[k] as f64);
            }
        }
        (lo, hi)
    };
    let (blo, bhi) = local_bbox(before.mesh.as_ref().unwrap());
    let (alo, ahi) = local_bbox(after.mesh.as_ref().unwrap());
    for k in 0..3 {
        assert!((alo[k] - blo[k]).abs() < 1e-3, "{alo:?} vs {blo:?}");
        assert!((ahi[k] - bhi[k]).abs() < 1e-3, "{ahi:?} vs {bhi:?}");
    }
    // The local mesh is still a watertight solid.
    assert!(fillet::signed_volume(after.mesh.as_ref().unwrap()) > 0.0);
}

#[test]
fn fillet_replays_with_the_parameters() {
    let mut e = engine();
    e.execute(Command::SetParameter {
        doc: 1,
        name: "r".into(),
        value: num(2.0),
        description: Some("edge radius".into()),
                min: None,
        max: None,
        step: None,
        unit: None,
        derived: false,
    })
    .unwrap();
    let id = add_box(&mut e, [0.0, 0.0, 5.0], [20.0, 20.0, 10.0]);
    let (_, edges, v2, _) = modified(
        e.execute(Command::Fillet {
            doc: 1,
            entity: id,
            radius: Scalar::Expression("r".into()),
            radius_end: None,
            extent: None,
            edges: Some(EdgeFilter { direction: Some([0.0, 0.0, 1.0]), ..Default::default() }),
            min_angle_deg: None,
            segments: None,
            dry_run: false,})
        .unwrap(),
    );
    assert_eq!(edges, 4, "only the vertical corners");

    // Turning the knob re-runs the program: same id, new fillet.
    e.execute(Command::SetParameter {
        doc: 1,
        name: "r".into(),
        value: num(5.0),
        description: None,
                min: None,
        max: None,
        step: None,
        unit: None,
        derived: false,
    })
    .unwrap();
    let v5 = volume_of(&mut e, id);
    assert!(v5 < v2, "a larger radius removes more ({v5} vs {v2})");

    // ... and back again is deterministic.
    e.execute(Command::SetParameter {
        doc: 1,
        name: "r".into(),
        value: num(2.0),
        description: None,
                min: None,
        max: None,
        step: None,
        unit: None,
        derived: false,
    })
    .unwrap();
    assert!((volume_of(&mut e, id) - v2).abs() < 1e-6);
    let ids: Vec<EntityId> = match e.execute(Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { entities, .. } => entities.iter().map(|x| x.id).collect(),
        r => panic!("unexpected result {r:?}"),
    };
    assert_eq!(ids, vec![id], "replay keeps the entity id");
}

#[test]
fn chamfer_bevels_only_the_selected_edges() {
    let mut e = engine();
    let id = add_box(&mut e, [0.0, 0.0, 5.0], [20.0, 20.0, 10.0]);
    let (_, edges, volume, _) = modified(
        e.execute(Command::Chamfer {
            doc: 1,
            entity: id,
            distance: num(2.0),
            distance2: None,
            edges: Some(EdgeFilter { direction: Some([0.0, 0.0, 1.0]), ..Default::default() }),
            min_angle_deg: None,
            dry_run: false,})
        .unwrap(),
    );
    assert_eq!(edges, 4);
    // Four bevels of area r²/2 × height, no corner overlaps (they are
    // at different corners).
    let expected = 4000.0 - 4.0 * (0.5 * 2.0 * 2.0 * 10.0);
    assert!((volume - expected).abs() / expected < 0.01, "{volume} vs {expected}");

    // The 45° bevel is itself a sharp face pair, so the solid gains
    // edges rather than losing them — but the sharp 90° corner is gone.
    let snap = entity_snapshot(&mut e, id);
    let left = edges::sharp_edges(snap.mesh.as_ref().unwrap(), 30.0).unwrap();
    assert!(left.len() > 12, "a bevel adds edges ({})", left.len());
    assert!(
        left.iter().any(|x| (x.dihedral_deg() - 135.0).abs() < 1e-3),
        "the bevel meets each face at 135°"
    );
}

#[test]
fn fillet_rejects_sketches_and_bad_sizes() {
    let mut e = engine();
    let s = add_sketch(&mut e, "profile");
    let err = e
        .execute(Command::Fillet {
            doc: 1,
            entity: s,
            radius: num(1.0),
            radius_end: None,
            extent: None,
            edges: None,
            min_angle_deg: None, segments: None, dry_run: false})
        .unwrap_err();
    assert!(err.to_string().contains("sketch"), "{err}");

    let id = add_box(&mut e, [0.0, 0.0, 5.0], [10.0, 10.0, 10.0]);
    let err = e
        .execute(Command::Fillet {
            doc: 1,
            entity: id,
            radius: num(0.0),
            radius_end: None,
            extent: None,
            edges: None,
            min_angle_deg: None, segments: None, dry_run: false})
        .unwrap_err();
    assert!(err.to_string().contains("positive"), "{err}");

    let err = e
        .execute(Command::Fillet {
            doc: 1,
            entity: id,
            radius: num(1.0),
            radius_end: None,
            extent: None,
            edges: Some(EdgeFilter { near: Some([0.0, 0.0, 0.0]), ..Default::default() }),
            min_angle_deg: None,
            segments: None,
            dry_run: false,})
        .unwrap_err();
    assert!(err.to_string().contains("near_radius"), "{err}");

    // A failed fillet leaves the document untouched (rollback).
    let snap = entity_snapshot(&mut e, id);
    assert_eq!(snap.mesh.as_ref().unwrap().indices.len(), 36, "box is still a box");
    assert!(e.execute(Command::GetProgram { doc: 1 }).is_ok());
}

#[test]
fn a_broad_multi_group_fillet_is_refused_unless_confirmed() {
    let mut e = engine();
    let id = star_prism(&mut e, 10, 5.0);
    let before = entity_snapshot(&mut e, id).mesh.unwrap();
    let program_before = match e.execute(Command::GetProgram { doc: 1 }).unwrap() {
        CommandResult::Program { program, .. } => program.len(),
        r => panic!("unexpected result {r:?}"),
    };
    let broad = |allow_broad| EdgeFilter {
        direction: Some([0.0, 0.0, 1.0]),
        allow_broad,
        ..Default::default()
    };
    let err = e
        .execute(Command::Fillet {
            doc: 1,
            entity: id,
            radius: num(0.4),
            radius_end: None,
            extent: None,
            edges: Some(broad(false)),
            min_angle_deg: None,
            segments: None,
            dry_run: false,
        })
        .unwrap_err();
    let msg = err.to_string();
    assert!(msg.contains("too broad to apply safely"), "{msg}");
    assert!(msg.contains("20 logical edge groups"), "{msg}");
    assert!(msg.contains("allow_broad=true"), "{msg}");
    // Refused before geometry or program state changed.
    let after = entity_snapshot(&mut e, id).mesh.unwrap();
    assert_eq!(after.indices, before.indices, "mesh must be untouched");
    assert_eq!(
        match e.execute(Command::GetProgram { doc: 1 }).unwrap() {
            CommandResult::Program { program, .. } => program.len(),
            r => panic!("unexpected result {r:?}"),
        },
        program_before,
        "a rejected fillet is not recorded"
    );

    // The explicit opt-in applies the fillet and still reports the breadth.
    let result = e
        .execute(Command::Fillet {
            doc: 1,
            entity: id,
            radius: num(0.4),
            radius_end: None,
            extent: None,
            edges: Some(broad(true)),
            min_angle_deg: None,
            segments: None,
            dry_run: false,
        })
        .unwrap();
    match result {
        CommandResult::EntityModified { reference, warnings, edges, .. } => {
            let report = reference.expect("broad fillet reports its reference");
            assert_eq!(report.matched, 20);
            assert!(report.ambiguous);
            assert_eq!(report.expected_matched, None);
            assert_eq!(edges, 20);
            assert!(
                warnings.iter().any(|w| w.contains("20 logical edge groups")
                    && w.contains("confirmed with allow_broad")),
                "{warnings:?}"
            );
        },
        r => panic!("unexpected result {r:?}"),
    }
}

#[test]
fn fillet_dry_run_previews_groups_triangles_and_volumes_without_mutating() {
    let mut e = engine();
    let id = add_box(&mut e, [0.0, 0.0, 5.0], [20.0, 20.0, 10.0]);
    let before = entity_snapshot(&mut e, id);
    let program_before = match e.execute(Command::GetProgram { doc: 1 }).unwrap() {
        CommandResult::Program { program, .. } => program.len(),
        r => panic!("unexpected result {r:?}"),
    };
    let vertical = EdgeFilter { direction: Some([0.0, 0.0, 1.0]), ..Default::default() };
    let preview = e
        .execute(Command::Fillet {
            doc: 1,
            entity: id,
            radius: num(2.0),
            radius_end: None,
            extent: None,
            edges: Some(vertical.clone()),
            min_angle_deg: None,
            segments: None,
            dry_run: true,
        })
        .unwrap();
    let (
        preview_edges,
        preview_tris_after,
        preview_volume_after,
    ) = match preview {
        CommandResult::ReshapePreview {
            doc,
            entity,
            operation,
            would_apply,
            clean,
            edges,
            reference,
            tris_before,
            tris_after,
            tri_delta,
            volume_before,
            volume_after,
            volume_delta,
            watertight,
            open_edges,
            non_manifold_edges,
            degenerate_tris,
            self_intersections,
            warnings,
            ..
        } => {
            assert_eq!(doc, 1);
            assert_eq!(entity, id);
            assert_eq!(operation, "fillet");
            assert!(would_apply, "a narrow 4-edge selector is accepted");
            assert!(clean, "a 2 mm fillet on a box is clean");
            assert!(watertight);
            assert_eq!(open_edges, 0);
            assert_eq!(non_manifold_edges, 0);
            assert_eq!(degenerate_tris, 0);
            assert_eq!(self_intersections, 0);
            assert_eq!(edges, 4);
            assert_eq!(reference.matched, 4);
            assert_eq!(reference.elements, 4);
            assert_eq!(tris_before, 12, "a box is 12 triangles");
            assert_eq!(tri_delta, tris_after as i64 - tris_before as i64);
            assert!(tri_delta > 0, "the fillet adds surface triangles");
            assert!(volume_delta < 0.0, "a convex fillet removes material");
            assert!((volume_after - volume_before - volume_delta).abs() < 1e-6);
            assert!(
                warnings.iter().any(|w| w.contains("4 logical edge groups")),
                "{warnings:?}"
            );
            (edges, tris_after, volume_after)
        },
        r => panic!("unexpected result {r:?}"),
    };
    // Preview touches neither the mesh nor the program.
    let after = entity_snapshot(&mut e, id);
    assert_eq!(after.mesh.as_ref().unwrap().indices, before.mesh.as_ref().unwrap().indices, "the entity is untouched");
    assert_eq!(
        match e.execute(Command::GetProgram { doc: 1 }).unwrap() {
            CommandResult::Program { program, .. } => program.len(),
            r => panic!("unexpected result {r:?}"),
        },
        program_before,
        "a dry-run fillet is not recorded"
    );

    // Applying the same command reproduces the previewed counts and volume.
    let (_, edges, volume, mesh) = modified(
        e.execute(Command::Fillet {
            doc: 1,
            entity: id,
            radius: num(2.0),
            radius_end: None,
            extent: None,
            edges: Some(vertical),
            min_angle_deg: None,
            segments: None,
            dry_run: false,
        })
        .unwrap(),
    );
    assert_eq!(edges, preview_edges);
    assert_eq!(mesh.indices.len() / 3, preview_tris_after);
    assert!((volume - preview_volume_after).abs() < 1e-3);
}

#[test]
fn fillet_dry_run_previews_a_broad_filter_that_the_live_command_refuses() {
    let mut e = engine();
    let id = star_prism(&mut e, 10, 5.0);
    let before = entity_snapshot(&mut e, id).mesh.unwrap();
    let program_before = match e.execute(Command::GetProgram { doc: 1 }).unwrap() {
        CommandResult::Program { program, .. } => program.len(),
        r => panic!("unexpected result {r:?}"),
    };
    let broad = |allow_broad| EdgeFilter {
        direction: Some([0.0, 0.0, 1.0]),
        allow_broad,
        ..Default::default()
    };
    match e
        .execute(Command::Fillet {
            doc: 1,
            entity: id,
            radius: num(0.4),
            radius_end: None,
            extent: None,
            edges: Some(broad(false)),
            min_angle_deg: None,
            segments: None,
            dry_run: true,
        })
        .unwrap()
    {
        CommandResult::ReshapePreview {
            would_apply,
            edges,
            reference,
            tri_delta,
            warnings,
            ..
        } => {
            assert!(!would_apply, "the live guard would refuse 20 groups");
            assert_eq!(edges, 20);
            assert_eq!(reference.matched, 20);
            assert_eq!(reference.elements, 20);
            assert!(reference.ambiguous);
            assert!(tri_delta > 0);
            assert!(
                warnings.iter().any(|w| w.contains("preview only")
                    && w.contains("would refuse")
                    && w.contains("20 logical edge groups")),
                "{warnings:?}"
            );
        },
        r => panic!("unexpected result {r:?}"),
    }
    assert_eq!(entity_snapshot(&mut e, id).mesh.unwrap().indices, before.indices);
    assert_eq!(
        match e.execute(Command::GetProgram { doc: 1 }).unwrap() {
            CommandResult::Program { program, .. } => program.len(),
            r => panic!("unexpected result {r:?}"),
        },
        program_before,
        "preview must not record a step"
    );
    // The live command still refuses the same filter.
    let err = e
        .execute(Command::Fillet {
            doc: 1,
            entity: id,
            radius: num(0.4),
            radius_end: None,
            extent: None,
            edges: Some(broad(false)),
            min_angle_deg: None,
            segments: None,
            dry_run: false,
        })
        .unwrap_err();
    assert!(err.to_string().contains("too broad to apply safely"), "{err}");

    // With the opt-in the same preview reports it would apply.
    match e
        .execute(Command::Fillet {
            doc: 1,
            entity: id,
            radius: num(0.4),
            radius_end: None,
            extent: None,
            edges: Some(broad(true)),
            min_angle_deg: None,
            segments: None,
            dry_run: true,
        })
        .unwrap()
    {
        CommandResult::ReshapePreview { would_apply, .. } => assert!(would_apply),
        r => panic!("unexpected result {r:?}"),
    }
}

#[test]
fn fillet_dry_run_reports_potential_self_intersections() {
    let mut e = engine();
    // A 2.5 mm fillet on all 20 edges of this 10-point star prism overlaps at
    // the tight corners: the preview flags the crossings without reshaping it.
    let id = star_prism(&mut e, 10, 5.0);
    let before = entity_snapshot(&mut e, id).mesh.unwrap();
    match e
        .execute(Command::Fillet {
            doc: 1,
            entity: id,
            radius: num(2.5),
            radius_end: None,
            extent: None,
            edges: None,
            min_angle_deg: None,
            segments: None,
            dry_run: true,
        })
        .unwrap()
    {
        CommandResult::ReshapePreview {
            clean,
            watertight,
            self_intersections,
            self_intersection_points,
            warnings,
            ..
        } => {
            assert!(!clean, "overlapping corner tools are not clean");
            assert!(watertight);
            assert!(self_intersections > 0, "the preview must flag the crossings");
            assert!(!self_intersection_points.is_empty());
            assert!(
                warnings.iter().any(|w| w.contains("self-intersection")),
                "{warnings:?}"
            );
        },
        r => panic!("unexpected result {r:?}"),
    }
    assert_eq!(entity_snapshot(&mut e, id).mesh.unwrap().indices, before.indices);
}

#[test]
fn fillet_reports_expected_vs_matched_group_count() {
    let mut e = engine();
    let a = add_box(&mut e, [0.0, 0.0, 5.0], [20.0, 20.0, 10.0]);
    let vertical = EdgeFilter { direction: Some([0.0, 0.0, 1.0]), ..Default::default() };
    let first = e
        .execute(Command::Fillet {
            doc: 1,
            entity: a,
            radius: num(1.0),
            radius_end: None,
            extent: None,
            edges: Some(vertical),
            min_angle_deg: None,
            segments: None,
            dry_run: false,
        })
        .unwrap();
    match first {
        CommandResult::EntityModified { reference, warnings, .. } => {
            let report = reference.expect("fillet reports its reference");
            assert_eq!(report.matched, 4);
            assert!(report.ambiguous);
            assert_eq!(report.expected_matched, None);
            assert_eq!(warnings.len(), 1, "{warnings:?}");
            assert!(warnings[0].contains("4 logical edge groups"), "{warnings:?}");
        },
        r => panic!("unexpected result {r:?}"),
    }

    // The stored binding now carries matched = 4; address another identical
    // box with it and compare expected vs live groups.
    let stored = match e.execute(Command::GetProgram { doc: 1 }).unwrap() {
        CommandResult::Program { program, .. } => program
            .into_iter()
            .find_map(|c| match c {
                Command::Fillet { edges: Some(filter), .. } => Some(filter),
                _ => None,
            })
            .expect("stored fillet filter"),
        r => panic!("unexpected result {r:?}"),
    };
    assert_eq!(stored.expect.as_ref().unwrap().matched, 4);
    let b = add_box(&mut e, [40.0, 0.0, 5.0], [20.0, 20.0, 10.0]);
    match e
        .execute(Command::Fillet {
            doc: 1,
            entity: b,
            radius: num(1.0),
            radius_end: None,
            extent: None,
            edges: Some(stored.clone()),
            min_angle_deg: None,
            segments: None,
            dry_run: false,
        })
        .unwrap()
    {
        CommandResult::EntityModified { reference, .. } => {
            let report = reference.expect("fillet reports its reference");
            assert_eq!(report.matched, 4);
            assert_eq!(report.expected_matched, Some(4));
            assert!(report.drift.is_none());
        },
        r => panic!("unexpected result {r:?}"),
    }

    // A stored expectation with a different group count is called out in the
    // immediate result, even when the identity fingerprint still agrees.
    let mut stale = stored;
    stale.expect.as_mut().unwrap().matched = 1;
    let c = add_box(&mut e, [80.0, 0.0, 5.0], [20.0, 20.0, 10.0]);
    match e
        .execute(Command::Fillet {
            doc: 1,
            entity: c,
            radius: num(1.0),
            radius_end: None,
            extent: None,
            edges: Some(stale),
            min_angle_deg: None,
            segments: None,
            dry_run: false,
        })
        .unwrap()
    {
        CommandResult::EntityModified { reference, warnings, .. } => {
            let report = reference.expect("fillet reports its reference");
            assert_eq!(report.matched, 4);
            assert_eq!(report.expected_matched, Some(1));
            assert!(
                warnings.iter().any(|w| w.contains("expected 1 logical edge group")
                    && w.contains("matched 4")),
                "{warnings:?}"
            );
        },
        r => panic!("unexpected result {r:?}"),
    }
}

#[test]
fn a_fillet_survives_a_sketch_edit() {
    let mut e = engine();
    let (s, lines) = rect_sketch(&mut e, 40.0, 30.0);
    let (id, _, _) = extrude(&mut e, s, num(5.0));
    let (_, edges, filleted, _) = modified(
        e.execute(Command::Fillet {
            doc: 1,
            entity: id,
            radius: num(1.0),
            radius_end: None,
            extent: None,
            edges: None,
            min_angle_deg: None, segments: None, dry_run: false})
        .unwrap(),
    );
    assert_eq!(edges, 12);
    assert!(filleted < 40.0 * 30.0 * 5.0);

    // Drag a corner: the profile widens, the extrude rebuilds, and the
    // fillet must be re-applied to the new solid (not silently dropped).
    e.execute(Command::MoveSketchPoint {
        doc: 1,
        sketch: s,
        element: lines[0],
        point: 1,
        to: [50.0, 0.0],
    })
    .unwrap();
    let after = volume_of(&mut e, id);
    // The sharp box would be 50×30×5 = 7500; the fillet must still be
    // cutting the edges.
    assert!(after < 7480.0, "fillet was lost after the sketch edit: {after}");
}

#[test]
fn a_fillet_survives_save_and_open() {
    let (path, path_s) = temp_file("wright_fillet.wcad");
    let mut a = engine();
    let id = add_box(&mut a, [0.0, 0.0, 5.0], [20.0, 20.0, 10.0]);
    a.execute(Command::Fillet {
        doc: 1,
        entity: id,
        radius: num(2.0),
            radius_end: None,
            extent: None,
        edges: Some(EdgeFilter { direction: Some([0.0, 0.0, 1.0]), ..Default::default() }),
        min_angle_deg: None,
        segments: None,
        dry_run: false,})
    .unwrap();
    let saved = entity_snapshot(&mut a, id).mesh.unwrap();
    a.execute(Command::SaveDocument { doc: 1, path: path_s.clone(), source: None }).unwrap();

    let mut b = Engine::new();
    b.execute(Command::OpenDocument { path: path_s.clone(), name: None }).unwrap();
    let reopened = entity_snapshot(&mut b, id).mesh.unwrap();
    assert_eq!(reopened.indices, saved.indices);
    assert_eq!(reopened.positions, saved.positions);
    let _ = std::fs::remove_file(&path);
}

#[test]
fn validate_reports_a_printable_box() {
    let mut e = engine();
    let id = add_box(&mut e, [0.0, 0.0, 0.0], [10.0, 20.0, 30.0]);
    let program_before = match e.execute(Command::GetProgram { doc: 1 }).unwrap() {
        CommandResult::Program { program, .. } => program.len(),
        r => panic!("unexpected result {r:?}"),
    };

    match e
        .execute(Command::Validate { doc: 1, entities: None, min_wall_mm: Some(5.0), overhang_angle_deg: None, layer_height_mm: None, min_feature_mm: None, bridge_angle_deg: None })
        .unwrap()
    {
        CommandResult::Validated { ok, solids, sketches, totals, warnings, .. } => {
            assert!(ok, "box should pass: {warnings:?}");
            assert!(warnings.is_empty());
            assert!(sketches.is_empty());
            assert_eq!(solids.len(), 1);
            let s = &solids[0];
            assert_eq!(s.entity, id);
            assert_eq!(s.kind, "box");
            assert!(s.ok && s.watertight);
            assert_eq!(s.open_edges, 0);
            assert_eq!(s.non_manifold_edges, 0);
            assert_eq!(s.self_intersections, 0);
            assert_eq!(s.tris, 12);
            assert!((s.volume - 6000.0).abs() < 1e-6, "volume {}", s.volume);
            let wall = s.min_wall.expect("box has a wall estimate");
            assert!((wall - 10.0).abs() < 0.01, "min wall {wall}");
            assert!(!s.thin);
            assert_eq!(s.signature.len(), 16);
            assert_eq!(totals.solids, 1);
            assert!((totals.volume - 6000.0).abs() < 1e-6);
        },
        r => panic!("unexpected result {r:?}"),
    }

    // Validation is a query: it does not touch the program or history.
    let program_after = match e.execute(Command::GetProgram { doc: 1 }).unwrap() {
        CommandResult::Program { program, .. } => program.len(),
        r => panic!("unexpected result {r:?}"),
    };
    assert_eq!(program_after, program_before);
    e.execute(Command::Undo { doc: 1 }).unwrap();
    assert!(matches!(
        e.execute(Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }).unwrap(),
        CommandResult::Scene { entities, .. } if entities.is_empty()
    ));
}

#[test]
fn validate_flags_a_thin_solid_and_reports_the_wall() {
    let mut e = engine();
    let id = add_box(&mut e, [0.0, 0.0, 0.0], [20.0, 20.0, 1.0]);
    match e
        .execute(Command::Validate { doc: 1, entities: None, min_wall_mm: Some(2.0), overhang_angle_deg: None, layer_height_mm: None, min_feature_mm: None, bridge_angle_deg: None })
        .unwrap()
    {
        CommandResult::Validated { ok, solids, warnings, .. } => {
            assert!(!ok);
            let s = &solids[0];
            assert_eq!(s.entity, id);
            assert!(s.ok == false && s.thin);
            let wall = s.min_wall.expect("thin plate has a wall estimate");
            assert!((wall - 1.0).abs() < 0.01, "min wall {wall}");
            assert!(
                warnings.iter().any(|w| w.contains("thinner than 2 mm")),
                "{warnings:?}"
            );
        },
        r => panic!("unexpected result {r:?}"),
    }

    let err = e
        .execute(Command::Validate { doc: 1, entities: None, min_wall_mm: Some(0.0), overhang_angle_deg: None, layer_height_mm: None, min_feature_mm: None, bridge_angle_deg: None })
        .unwrap_err();
    assert!(err.to_string().contains("min_wall_mm"), "{err}");
}

#[test]
fn validate_attributes_a_thin_wall_to_the_nearest_source_feature() {
    let mut e = engine();
    let plate = match e
        .execute(Command::AddBox {
            doc: 1,
            name: "plate".into(),
            center: [num(0.0), num(0.0), num(0.5)],
            size: [num(20.0), num(20.0), num(1.0)],
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    let boss = match e
        .execute(Command::AddBox {
            doc: 1,
            name: "boss".into(),
            center: [num(0.0), num(0.0), num(2.5)],
            size: [num(4.0), num(4.0), num(4.0)],
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    let body = match e
        .execute(Command::Boolean {
            doc: 1,
            op: BooleanOp::Union,
            entities: vec![plate, boss],
            name: Some("body".into()),
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    match e
        .execute(Command::Validate {
            doc: 1,
            entities: Some(vec![body]),
            min_wall_mm: Some(2.0),
            overhang_angle_deg: None,
            layer_height_mm: None,
            min_feature_mm: Some(2.0),
            bridge_angle_deg: None,
        })
        .unwrap()
    {
        CommandResult::Validated { ok, solids, warnings, .. } => {
            assert!(!ok);
            assert!(solids[0].thin);
            let thin = warnings
                .iter()
                .find(|w| w.contains("thinner than 2 mm"))
                .unwrap_or_else(|| panic!("missing thin warning: {warnings:?}"));
            assert!(thin.contains("nearest source"), "{thin}");
            assert!(thin.contains("entity 1 'plate'"), "{thin}");
            assert!(thin.contains("box at step 0"), "{thin}");
            assert!(!thin.contains("'boss'"), "{thin}");
            let feature = warnings
                .iter()
                .find(|w| w.contains("has a feature thinner than"))
                .unwrap_or_else(|| panic!("missing min-feature warning: {warnings:?}"));
            assert!(feature.contains("entity 1 'plate'"), "{feature}");
        },
        r => panic!("unexpected result {r:?}"),
    }
}

#[test]
fn validate_names_the_extrude_and_sketch_at_a_thin_wall() {
    let mut e = engine();
    let sketch = add_sketch(&mut e, "lip_profile");
    rect_in_sketch(&mut e, sketch, 20.0, 20.0);
    let lip = match e
        .execute(Command::Extrude {
            doc: 1,
            sketch,
            distance: num(1.0),
            name: Some("lip".into()),
            color: None,
        })
        .unwrap()
    {
        CommandResult::SolidCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    match e
        .execute(Command::Validate {
            doc: 1,
            entities: Some(vec![lip]),
            min_wall_mm: Some(2.0),
            overhang_angle_deg: None,
            layer_height_mm: None,
            min_feature_mm: None,
            bridge_angle_deg: None,
        })
        .unwrap()
    {
        CommandResult::Validated { warnings, .. } => {
            let thin = warnings
                .iter()
                .find(|w| w.contains("thinner than 2 mm"))
                .unwrap_or_else(|| panic!("missing thin warning: {warnings:?}"));
            assert!(thin.contains("entity 2 'lip'"), "{thin}");
            assert!(thin.contains("extrude at step"), "{thin}");
            assert!(thin.contains("sketch 1 'lip_profile'"), "{thin}");
        },
        r => panic!("unexpected result {r:?}"),
    }
}

#[test]
fn validate_names_the_source_feature_of_an_overhang_region() {
    let mut e = engine();
    let post = add_box(&mut e, [0.0, 0.0, 2.0], [4.0, 4.0, 4.0]);
    let cap = match e
        .execute(Command::AddBox {
            doc: 1,
            name: "cap".into(),
            center: [num(4.0), num(0.0), num(3.0)],
            size: [num(8.0), num(4.0), num(2.0)],
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    let body = match e
        .execute(Command::Boolean {
            doc: 1,
            op: BooleanOp::Union,
            entities: vec![post, cap],
            name: Some("body".into()),
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    match e
        .execute(Command::Validate {
            doc: 1,
            entities: Some(vec![body]),
            min_wall_mm: None,
            overhang_angle_deg: Some(45.0),
            layer_height_mm: Some(0.2),
            min_feature_mm: None,
            bridge_angle_deg: None,
        })
        .unwrap()
    {
        CommandResult::Validated { solids, warnings, .. } => {
            assert!(solids[0].print.overhang_area > 0.0);
            let w = warnings
                .iter()
                .find(|w| w.contains("of overhang at"))
                .unwrap_or_else(|| panic!("missing overhang warning: {warnings:?}"));
            assert!(w.contains("region 1:"), "{w}");
            assert!(w.contains("nearest source"), "{w}");
            assert!(w.contains("entity 2 'cap'"), "{w}");
            assert!(w.contains("box at step 1"), "{w}");
        },
        r => panic!("unexpected result {r:?}"),
    }
}

#[test]
fn validate_checks_sketch_solver_and_profile() {
    let mut e = engine();
    let (sketch, lines) = rect_sketch(&mut e, 40.0, 30.0);
    match e
        .execute(Command::Validate { doc: 1, entities: None, min_wall_mm: None, overhang_angle_deg: None, layer_height_mm: None, min_feature_mm: None, bridge_angle_deg: None })
        .unwrap()
    {
        CommandResult::Validated { ok, solids, sketches, .. } => {
            assert!(ok, "a closed, solved rectangle is valid");
            assert!(solids.is_empty());
            let s = &sketches[0];
            assert_eq!(s.entity, sketch);
            assert!(s.ok && s.solved && s.closed_profile);
            assert_eq!(s.elements, 4);
            assert_eq!(s.loops, 1);
            assert!(s.profile_error.is_none());
        },
        r => panic!("unexpected result {r:?}"),
    }

    // Open the loop: the sketch is still solvable but cannot be extruded.
    e.execute(Command::DeleteSketchElement { doc: 1, sketch, element: lines[2] })
        .unwrap();
    match e
        .execute(Command::Validate { doc: 1, entities: None, min_wall_mm: None, overhang_angle_deg: None, layer_height_mm: None, min_feature_mm: None, bridge_angle_deg: None })
        .unwrap()
    {
        CommandResult::Validated { ok, sketches, warnings, .. } => {
            assert!(!ok);
            let s = &sketches[0];
            assert!(!s.ok && !s.closed_profile);
            assert!(s.profile_error.as_deref().unwrap_or("").contains("open"), "{s:?}");
            assert!(warnings.iter().any(|w| w.contains("sketch")), "{warnings:?}");
        },
        r => panic!("unexpected result {r:?}"),
    }
}

#[test]
fn validate_accepts_a_filleted_boolean() {
    // A rounded union is the shape that used to trip a naive
    // self-intersection test: tangent seams and sub-micron slivers are
    // not crossings, and the thin fin they make is not a printable wall.
    let mut e = engine();
    let base = add_box(&mut e, [0.0, 0.0, 5.0], [40.0, 40.0, 10.0]);
    let boss = match e
        .execute(Command::AddCylinder {
            doc: 1,
            name: "boss".into(),
            center: vec3(0.0),
            radius: num(8.0),
            height: num(14.0),
            segments: Some(24),
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    let fused = match e
        .execute(Command::Boolean {
            doc: 1,
            op: BooleanOp::Union,
            entities: vec![base, boss],
            name: Some("fused".into()),
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    e.execute(Command::Fillet {
        doc: 1,
        entity: fused,
        radius: num(1.0),
            radius_end: None,
            extent: None,
        edges: Some(EdgeFilter { normals: Some(vec![[0.0, 0.0, 1.0]]), ..Default::default() }),
        min_angle_deg: None,
        segments: None,
        dry_run: false,})
    .unwrap();

    match e
        .execute(Command::Validate { doc: 1, entities: Some(vec![fused]), min_wall_mm: Some(1.5), overhang_angle_deg: None, layer_height_mm: None, min_feature_mm: None, bridge_angle_deg: None })
        .unwrap()
    {
        CommandResult::Validated { ok, solids, warnings, .. } => {
            let s = &solids[0];
            assert!(s.watertight && s.ok, "{warnings:?}");
            assert_eq!(s.self_intersections, 0, "tangent seams are not crossings");
            let wall = s.min_wall.expect("rounded union has a wall estimate");
            assert!(wall > 1.5, "min wall {wall} should ignore fin slivers");
            assert!(!s.thin);
            assert!(ok, "{warnings:?}");
        },
        r => panic!("unexpected result {r:?}"),
    }
}

#[test]
fn validate_reports_print_preflight_for_a_bed_aligned_box() {
    let mut e = engine();
    let id = add_box(&mut e, [0.0, 0.0, 5.0], [20.0, 20.0, 10.0]);
    match e
        .execute(Command::Validate {
            doc: 1,
            entities: None,
            min_wall_mm: None,
            overhang_angle_deg: Some(45.0),
            layer_height_mm: Some(0.2),
            min_feature_mm: Some(5.0),
            bridge_angle_deg: None,
        })
        .unwrap()
    {
        CommandResult::Validated { ok, printable, solids, warnings, .. } => {
            assert!(ok && printable, "{warnings:?}");
            let s = &solids[0];
            assert_eq!(s.entity, id);
            assert!(s.print.first_layer.on_bed);
            assert!((s.print.first_layer.contact_area - 400.0).abs() < 0.01);
            assert_eq!(s.print.overhang_area, 0.0);
            assert_eq!(s.print.trapped_volume, 0.0);
            assert!(warnings.is_empty(), "{warnings:?}");
        },
        r => panic!("unexpected result {r:?}"),
    }
}

#[test]
fn orientation_prefers_the_largest_face_and_applies_with_transform() {
    let mut e = engine();
    let id = add_box(&mut e, [0.0, 0.0, 15.0], [10.0, 20.0, 30.0]);
    // Move the body far away first so replacing the pose is observable.
    e.execute(Command::Transform {
        doc: 1,
        entity: id,
        translation: Some([num(500.0), num(-300.0), num(250.0)]),
        rotation_deg: None,
        scale: None,
        compose: false,
    pivot: None,
    })
    .unwrap();
    let best = match e
        .execute(Command::SuggestOrientation {
            doc: 1,
            entities: None,
            overhang_angle_deg: None,
            layer_height_mm: None,
            bed_width_mm: None,
            bed_height_mm: None,
            limit: None,
        priority: None,
        })
        .unwrap()
    {
        CommandResult::OrientationSuggested { bed, reports, .. } => {
            assert_eq!(bed, [220.0, 220.0]);
            let report = &reports[0];
            assert_eq!(report.entity, id);
            assert!(report.candidates.len() > 1);
            assert!(report.apply_hint.contains("replace"), "{}", report.apply_hint);
            assert!(report.apply_hint.contains("compose"), "{}", report.apply_hint);
            let best = report.best.clone().expect("at least one candidate");
            assert!(best.stable);
            assert!((best.height - 10.0).abs() < 1e-3, "{best:?}");
            assert!((best.contact_area - 600.0).abs() < 0.1, "{best:?}");
            assert!(best.z_min.abs() < 1e-6, "{best:?}");
            assert!((best.z_max - best.height).abs() < 1e-3, "{best:?}");
            assert!((best.width - 20.0).abs() < 1e-3 || (best.width - 30.0).abs() < 1e-3);
            assert!((best.depth - 20.0).abs() < 1e-3 || (best.depth - 30.0).abs() < 1e-3);
            assert!((best.footprint_mm[0] - best.width).abs() < 1e-9);
            assert!((best.footprint_mm[1] - best.depth).abs() < 1e-9);
            assert!((best.width * best.depth - best.footprint).abs() < 1e-3);
            assert!(best.centered_on_bed, "{best:?}");
            assert!(best.fits_bed);
            let d = best.down_direction;
            assert!((d[0] * d[0] + d[1] * d[1] + d[2] * d[2] - 1.0).abs() < 1e-6);
            assert!(((best.resulting_bbox.min[0] + best.resulting_bbox.max[0]) / 2.0 - 110.0).abs() < 1e-3);
            assert!(((best.resulting_bbox.min[1] + best.resulting_bbox.max[1]) / 2.0 - 110.0).abs() < 1e-3);
            best
        },
        r => panic!("unexpected result {r:?}"),
    };
    e.execute(Command::Transform {
        doc: 1,
        entity: id,
        translation: Some([
            num(best.translation[0]),
            num(best.translation[1]),
            num(best.translation[2]),
        ]),
        rotation_deg: Some([
            num(best.rotation_deg[0]),
            num(best.rotation_deg[1]),
            num(best.rotation_deg[2]),
        ]),
        scale: None,
        compose: false,
    pivot: None,
    })
    .unwrap();
    assert!(best.printability_score.is_finite());
    assert!(best.stability_score.is_finite());
    assert!(best.speed_score.is_finite());
    assert_eq!(best.bridge_area, 0.0);
    let snap = entity_snapshot(&mut e, id);
    let height = snap.world_bbox.max[2] - snap.world_bbox.min[2];
    assert!((height - 10.0).abs() < 1e-2, "{:?}", snap.world_bbox);
    assert!(snap.world_bbox.min[2].abs() < 1e-2);
    for (got, want) in snap.world_bbox.min.iter().zip(best.resulting_bbox.min) {
        assert!((got - want).abs() < 1e-2, "{:?} vs {:?}", snap.world_bbox, best.resulting_bbox);
    }
    for (got, want) in snap.world_bbox.max.iter().zip(best.resulting_bbox.max) {
        assert!((got - want).abs() < 1e-2, "{:?} vs {:?}", snap.world_bbox, best.resulting_bbox);
    }
}

#[test]
fn hole_through_and_countersink_diameter_options_work() {
    let mut e = engine();
    let body = add_box(&mut e, [0.0, 0.0, 0.0], [20.0, 20.0, 10.0]);
    let err = e
        .execute(Command::Hole {
            doc: 1,
            entity: body,
            center: [num(0.0), num(0.0), num(5.0)],
            normal: [0.0, 0.0, 1.0],
            diameter: num(4.0),
            depth: Some(num(5.0)),
            through: true,
            counterbore_diameter: None,
            countersink_diameter: None,
            counterbore_depth: None,
            countersink_angle_deg: None,
            segments: Some(32),
            face: None,
        })
        .unwrap_err();
    assert!(err.to_string().contains("through:true"), "{err}");
    let err = e
        .execute(Command::Hole {
            doc: 1,
            entity: body,
            center: [num(0.0), num(0.0), num(5.0)],
            normal: [0.0, 0.0, 1.0],
            diameter: num(4.0),
            depth: None,
            through: true,
            counterbore_diameter: None,
            countersink_diameter: Some(num(8.0)),
            counterbore_depth: None,
            countersink_angle_deg: None,
            segments: Some(32),
            face: None,
        })
        .unwrap_err();
    assert!(err.to_string().contains("countersink_angle_deg"), "{err}");
    let err = e
        .execute(Command::Hole {
            doc: 1,
            entity: body,
            center: [num(0.0), num(0.0), num(5.0)],
            normal: [0.0, 0.0, 1.0],
            diameter: num(4.0),
            depth: None,
            through: true,
            counterbore_diameter: Some(num(8.0)),
            countersink_diameter: Some(num(8.0)),
            counterbore_depth: None,
            countersink_angle_deg: Some(num(90.0)),
            segments: Some(32),
            face: None,
        })
        .unwrap_err();
    assert!(err.to_string().contains("not both"), "{err}");

    let through = match e
        .execute(Command::Hole {
            doc: 1,
            entity: body,
            center: [num(0.0), num(0.0), num(5.0)],
            normal: [0.0, 0.0, 1.0],
            diameter: num(4.0),
            depth: None,
            through: true,
            counterbore_diameter: None,
            countersink_diameter: None,
            counterbore_depth: None,
            countersink_angle_deg: None,
            segments: Some(48),
            face: None,
        })
        .unwrap()
    {
        CommandResult::EntityReshaped { volume, .. } => volume,
        r => panic!("unexpected result {r:?}"),
    };
    assert!(through < 4000.0 - 120.0 && through > 4000.0 - 130.0, "through volume {through}");
    match e.execute(Command::Validate { doc: 1, entities: Some(vec![body]), min_wall_mm: None, overhang_angle_deg: None, layer_height_mm: None, min_feature_mm: None, bridge_angle_deg: None }).unwrap() {
        CommandResult::Validated { ok, solids, .. } => assert!(ok, "{:?}", solids[0]),
        r => panic!("unexpected result {r:?}"),
    }

    let mut e2 = engine();
    let body2 = add_box(&mut e2, [0.0, 0.0, 0.0], [20.0, 20.0, 10.0]);
    let sunk = match e2
        .execute(Command::Hole {
            doc: 1,
            entity: body2,
            center: [num(0.0), num(0.0), num(5.0)],
            normal: [0.0, 0.0, 1.0],
            diameter: num(4.0),
            depth: None,
            through: true,
            counterbore_diameter: None,
            countersink_diameter: Some(num(8.0)),
            counterbore_depth: None,
            countersink_angle_deg: Some(num(90.0)),
            segments: Some(48),
            face: None,
        })
        .unwrap()
    {
        CommandResult::EntityReshaped { volume, .. } => volume,
        r => panic!("unexpected result {r:?}"),
    };
    assert!(sunk < through - 1.0, "countersink should remove extra material: {sunk} vs {through}");
}

#[test]
fn fillet_segments_change_tessellation_and_replay_cleanly() {
    let mut e = engine();
    let id = add_box(&mut e, [0.0, 0.0, 5.0], [20.0, 20.0, 10.0]);
    let filter = Some(EdgeFilter { direction: Some([0.0, 0.0, 1.0]), ..Default::default() });
    let err = e
        .execute(Command::Fillet {
            doc: 1,
            entity: id,
            radius: num(2.0),
            radius_end: None,
            extent: None,
            edges: filter.clone(),
            min_angle_deg: None,
            segments: Some(0),
            dry_run: false,
        })
        .unwrap_err();
    assert!(err.to_string().contains("1 and 128"), "{err}");
    let err = e
        .execute(Command::Fillet {
            doc: 1,
            entity: id,
            radius: num(2.0),
            radius_end: None,
            extent: None,
            edges: filter.clone(),
            min_angle_deg: None,
            segments: Some(500),
            dry_run: false,
        })
        .unwrap_err();
    assert!(err.to_string().contains("1 and 128"), "{err}");

    let coarse = Command::Fillet {
        doc: 1,
        entity: id,
        radius: num(2.0),
        radius_end: None,
        extent: None,
        edges: filter.clone(),
        min_angle_deg: None,
        segments: Some(4),
        dry_run: false,
    };
    match e.execute(coarse.clone()).unwrap() {
        CommandResult::EntityModified { edges, volume, mesh, .. } => {
            assert_eq!(edges, 4);
            assert!(volume > 0.0 && !mesh.indices.is_empty());
        },
        r => panic!("unexpected result {r:?}"),
    }
    match e.execute(Command::Validate { doc: 1, entities: Some(vec![id]), min_wall_mm: None, overhang_angle_deg: None, layer_height_mm: None, min_feature_mm: None, bridge_angle_deg: None }).unwrap() {
        CommandResult::Validated { ok, solids, .. } => assert!(ok, "{:?}", solids[0]),
        r => panic!("unexpected result {r:?}"),
    }
    let coarse_tris = entity_tris(&mut e, id);
    let coarse_sig = scene_sig(&e);

    let fine = Command::Fillet {
        doc: 1,
        entity: id,
        radius: num(2.0),
        radius_end: None,
        extent: None,
        edges: filter,
        min_angle_deg: None,
        segments: Some(12),
        dry_run: false,
    };
    e.execute(Command::PatchProgram {
        doc: 1,
        ops: vec![ProgramOp::Replace { at: 1, command: fine }],
        dry_run: false,
    })
    .unwrap();
    assert_ne!(coarse_sig, scene_sig(&e), "changing segments must change the mesh");
    assert!(entity_tris(&mut e, id) > coarse_tris);
    let meshes = scene_meshes(&e);
    cold_replay(&mut e);
    assert_same_meshes(&meshes, &scene_meshes(&e));
}

#[test]
fn arrange_packs_the_bed_and_undoes_as_one_action() {
    let mut e = engine();
    let ids = [
        add_box(&mut e, [0.0, 0.0, 5.0], [10.0, 10.0, 10.0]),
        add_box(&mut e, [0.0, 0.0, 5.0], [10.0, 10.0, 10.0]),
        add_box(&mut e, [0.0, 0.0, 5.0], [10.0, 10.0, 10.0]),
    ];
    let before: Vec<_> = ids.iter().map(|&id| entity_snapshot(&mut e, id).world_bbox).collect();
    let placements = match e
        .execute(Command::Arrange {
            doc: 1,
            entities: None,
            bed_width_mm: Some(100.0),
            bed_height_mm: Some(100.0),
            spacing_mm: Some(2.0),
            center: Some(true),
        })
        .unwrap()
    {
        CommandResult::Arranged { placements, fits, used_bbox, .. } => {
            assert!(fits, "{used_bbox:?}");
            assert_eq!(placements.len(), 3);
            placements
        },
        r => panic!("unexpected result {r:?}"),
    };
    for p in &placements {
        assert!(p.to.min[2].abs() < 1e-6, "{p:?}");
    }
    for (i, a) in placements.iter().enumerate() {
        for b in &placements[i + 1..] {
            let overlap = a.to.min[0] < b.to.max[0] - 1e-6
                && b.to.min[0] < a.to.max[0] - 1e-6
                && a.to.min[1] < b.to.max[1] - 1e-6
                && b.to.min[1] < a.to.max[1] - 1e-6;
            assert!(!overlap, "{a:?} overlaps {b:?}");
        }
    }
    e.execute(Command::Undo { doc: 1 }).unwrap();
    for (id, want) in ids.iter().zip(before) {
        let got = entity_snapshot(&mut e, *id).world_bbox;
        assert!((got.min[0] - want.min[0]).abs() < 1e-6, "{got:?} vs {want:?}");
        assert!((got.min[1] - want.min[1]).abs() < 1e-6, "{got:?} vs {want:?}");
    }
}

#[test]
fn validate_finds_a_closed_cavity_and_suggests_drainage() {
    let mut e = engine();
    let outer = add_box(&mut e, [0.0, 0.0, 20.0], [40.0, 40.0, 40.0]);
    let inner = add_box(&mut e, [0.0, 0.0, 20.0], [20.0, 20.0, 20.0]);
    let hollow = match e
        .execute(Command::Boolean {
            doc: 1,
            op: BooleanOp::Difference,
            entities: vec![outer, inner],
            name: Some("hollow".into()),
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    match e
        .execute(Command::Validate {
            doc: 1,
            entities: Some(vec![hollow]),
            min_wall_mm: None,
            overhang_angle_deg: Some(45.0),
            layer_height_mm: None,
            min_feature_mm: None,
            bridge_angle_deg: None,
        })
        .unwrap()
    {
        CommandResult::Validated { ok, printable, solids, warnings, .. } => {
            assert!(ok);
            assert!(!printable, "a closed cavity needs a drainage hole");
            let p = &solids[0].print;
            assert_eq!(p.shells.len(), 2, "{p:?}");
            assert_eq!(p.cavities.len(), 1, "{p:?}");
            assert!((p.trapped_volume - 8000.0).abs() < 1.0, "{p:?}");
            assert!(p.cavities[0].drain_hole_mm.is_some());
            assert!(warnings.iter().any(|w| w.contains("trapped")), "{warnings:?}");
            assert!(p.cupped_volume > 0.0, "the inner floor is a cup: {p:?}");
        },
        r => panic!("unexpected result {r:?}"),
    }
}

#[test]
fn set_material_feeds_bom_mass_and_cost() {
    let mut e = engine();
    e.execute(Command::CreateDocument { name: "cube".into(), doc: Some(2), units: None }).unwrap();
    let cube = match e
        .execute(Command::AddBox {
            doc: 2,
            name: "cube".into(),
            center: [num(0.0), num(0.0), num(5.0)],
            size: [num(10.0), num(10.0), num(10.0)],
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    match e
        .execute(Command::SetMaterial {
            doc: 2,
            entity: cube,
            material: "pla".into(),
            density_g_cm3: None,
            cost_per_kg: None,
        })
        .unwrap()
    {
        CommandResult::MaterialSet { material, .. } => {
            assert!((material.density_g_cm3 - 1.24).abs() < 1e-9);
        },
        r => panic!("unexpected result {r:?}"),
    }
    // A replay (any parameter change) re-runs the set_material step.
    e.execute(Command::SetParameter {
        doc: 2,
        name: "unused".into(),
        value: num(1.0),
        description: None,
                min: None,
        max: None,
        step: None,
        unit: None,
        derived: false,
    })
    .unwrap();
    assert_eq!(
        e.doc_for_test(2).materials().get(&cube).map(|m| m.name.as_str()),
        Some("pla")
    );
    e.execute(Command::ImportPart {
        doc: 1,
        name: Some("cube".into()),
        path: None,
        from: Some(2),
    })
    .unwrap();
    e.execute(Command::AddInstance {
        doc: 1,
        part: "cube".into(),
        name: "c1".into(),
        translation: None,
        rotation_deg: None,
        scale: None,
        parameters: None,
        color: None,
        material: None,
    })
    .unwrap();
    match e.execute(Command::BillOfMaterials { doc: 1 }).unwrap() {
        CommandResult::Bom { rows, total_mass_g, total_cost, currency, .. } => {
            assert_eq!(currency, "USD");
            assert_eq!(rows.len(), 1);
            assert_eq!(rows[0].material.as_deref(), Some("pla"));
            assert_eq!(rows[0].materials, vec!["pla".to_string()]);
            assert!((rows[0].mass_g - 1.24).abs() < 1e-6, "{rows:?}");
            assert!((rows[0].cost - 0.0248).abs() < 1e-9, "{rows:?}");
            assert!((total_mass_g - 1.24).abs() < 1e-6);
            assert!((total_cost - 0.0248).abs() < 1e-9);
        },
        r => panic!("unexpected result {r:?}"),
    }
}

#[test]
fn fit_and_material_presets_are_agent_readable() {
    let mut e = engine();
    match e.execute(Command::ListMaterials).unwrap() {
        CommandResult::Materials { materials, currency } => {
            assert_eq!(currency, "USD");
            assert!(materials.iter().any(|m| m.name == "pla"));
            assert!(materials.iter().any(|m| m.name == "resin"));
        },
        r => panic!("unexpected result {r:?}"),
    }
    match e
        .execute(Command::Fit {
            doc: 1,
            class: wright_protocol::FitClass::Free,
            nominal_mm: Some(10.0),
            hole_mm: None,
            material: Some("pla".into()),
            printer_tolerance_mm: None,
            hole_shrink_mm: None,
            elephant_foot_mm: None,
        })
        .unwrap()
    {
        CommandResult::FitComputed { report, .. } => {
            assert_eq!(report.classes.len(), 4);
            assert!((report.radial_clearance_mm - 0.40).abs() < 1e-9);
            assert!((report.hole_shrink_mm - 0.05).abs() < 1e-9);
            assert!((report.modeled_hole_mm.unwrap() - 10.9).abs() < 1e-9);
            assert!((report.elephant_foot_mm - 0.20).abs() < 1e-9);
        },
        r => panic!("unexpected result {r:?}"),
    }
}

#[test]
fn measure_answers_points_faces_solids_and_sections() {
    let mut e = engine();
    let cube = add_box(&mut e, [0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);

    match e
        .execute(Command::Measure {
            doc: 1,
            a: MeasureTarget::Point { point: [-20.0, 0.0, 0.0] },
            b: Some(MeasureTarget::Point { point: [-10.0, 0.0, 0.0] }),
            plane: None,
        })
        .unwrap()
    {
        CommandResult::Measured(report) => {
            assert!((report.distance.unwrap() - 10.0).abs() < 1e-9);
            assert_eq!(report.delta, Some([10.0, 0.0, 0.0]));
            assert_eq!(report.angles_to_axes, Some([0.0, 90.0, 90.0]));
        },
        r => panic!("unexpected result {r:?}"),
    }

    // Point to the solid's nearest face: the box is 10 mm wide, so a point
    // at x=20 is 15 mm from its +X surface.
    match e
        .execute(Command::Measure {
            doc: 1,
            a: MeasureTarget::Point { point: [20.0, 0.0, 0.0] },
            b: Some(MeasureTarget::Solid { entity: cube }),
            plane: None,
        })
        .unwrap()
    {
        CommandResult::Measured(report) => {
            assert!((report.distance.unwrap() - 15.0).abs() < 1e-9);
            let closest = report.closest.unwrap();
            assert!((closest.b[0] - 5.0).abs() < 1e-9, "{closest:?}");
        },
        r => panic!("unexpected result {r:?}"),
    }

    // The +X and +Z faces of a box are perpendicular.
    let face = |normal: [f64; 3]| MeasureTarget::Face {
        entity: cube,
        normal: Some(normal),
        near: None,
        angle_tol_deg: None,
    };
    match e
        .execute(Command::Measure {
            doc: 1,
            a: face([1.0, 0.0, 0.0]),
            b: Some(face([0.0, 0.0, 1.0])),
            plane: None,
        })
        .unwrap()
    {
        CommandResult::Measured(report) => {
            assert!((report.angle_deg.unwrap() - 90.0).abs() < 1e-9);
            assert!((report.normal_angle_deg.unwrap() - 90.0).abs() < 1e-9);
            assert!((report.distance.unwrap() - 0.0).abs() < 1e-9);
        },
        r => panic!("unexpected result {r:?}"),
    }

    // The XY section through the center of a 10 mm cube is 100 mm².
    match e
        .execute(Command::Measure {
            doc: 1,
            a: MeasureTarget::Solid { entity: cube },
            b: None,
            plane: Some(wright_protocol::WorkPlane::Datum {
                plane: wright_protocol::DatumPlane::Xy,
                offset: None,
            }),
        })
        .unwrap()
    {
        CommandResult::Measured(report) => {
            let section = report.section.unwrap();
            assert!((section.area - 100.0).abs() < 1e-9, "{section:?}");
            assert!((section.perimeter - 40.0).abs() < 1e-9);
            assert_eq!(section.loops, 1);
        },
        r => panic!("unexpected result {r:?}"),
    }
}

#[test]
fn mass_properties_report_area_centroid_mass_and_inertia() {
    let mut e = engine();
    let cube = add_box(&mut e, [0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    match e
        .execute(Command::MassProperties {
            doc: 1,
            entities: None,
            material: Some("pla".into()),
            density_g_cm3: None,
        })
        .unwrap()
    {
        CommandResult::MassPropertiesMeasured(report) => {
            assert_eq!(report.solids.len(), 1);
            let solid = &report.solids[0];
            assert_eq!(solid.entity, cube);
            assert!((solid.volume - 1000.0).abs() < 1e-9);
            assert!((solid.surface_area - 600.0).abs() < 1e-9);
            assert_eq!(solid.centroid, [0.0, 0.0, 0.0]);
            assert!((solid.mass_g.unwrap() - 1.24).abs() < 1e-9);
            let inertia = solid.inertia.unwrap();
            for i in 0..3 {
                let want = 1.24 * 100.0 / 6.0;
                assert!((inertia[i][i] - want).abs() < 1e-9, "{inertia:?}");
            }
            assert!((report.assembly.volume - 1000.0).abs() < 1e-9);
            assert!((report.assembly.mass_g.unwrap() - 1.24).abs() < 1e-9);
            assert_eq!(report.assembly.materials, vec!["pla".to_string()]);
            assert_eq!(report.assembly.unassigned, 0);
        },
        r => panic!("unexpected result {r:?}"),
    }

    // Without a density the geometry is still there; mass and inertia are
    // honestly absent instead of zero.
    match e
        .execute(Command::MassProperties {
            doc: 1,
            entities: Some(vec![cube]),
            material: None,
            density_g_cm3: None,
        })
        .unwrap()
    {
        CommandResult::MassPropertiesMeasured(report) => {
            assert!(report.solids[0].mass_g.is_none());
            assert!(report.solids[0].inertia.is_none());
            assert!(report.assembly.mass_g.is_none());
            assert_eq!(report.assembly.unassigned, 1);
        },
        r => panic!("unexpected result {r:?}"),
    }

    // Two identical cubes at x=0 and x=20: the assembly centroid is the
    // midpoint, and the parallel-axis term moves the inertia outward.
    add_box(&mut e, [20.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    match e
        .execute(Command::MassProperties {
            doc: 1,
            entities: None,
            material: Some("pla".into()),
            density_g_cm3: None,
        })
        .unwrap()
    {
        CommandResult::MassPropertiesMeasured(report) => {
            assert_eq!(report.solids.len(), 2);
            assert!((report.assembly.volume - 2000.0).abs() < 1e-9);
            assert!((report.assembly.mass_g.unwrap() - 2.48).abs() < 1e-9);
            let centroid = report.assembly.centroid.unwrap();
            assert!((centroid[0] - 10.0).abs() < 1e-9, "{centroid:?}");
            let com = report.assembly.center_of_mass.unwrap();
            assert!((com[0] - 10.0).abs() < 1e-9, "{com:?}");
            let inertia = report.assembly.inertia.unwrap();
            let own = 1.24 * 100.0 / 6.0;
            let shifted = own + 1.24 * 100.0;
            assert!((inertia[0][0] - 2.0 * own).abs() < 1e-9, "{inertia:?}");
            assert!((inertia[1][1] - 2.0 * shifted).abs() < 1e-9, "{inertia:?}");
            assert!((inertia[2][2] - 2.0 * shifted).abs() < 1e-9, "{inertia:?}");
        },
        r => panic!("unexpected result {r:?}"),
    }

    // A set_material assignment supplies the density without an override.
    e.execute(Command::SetMaterial {
        doc: 1,
        entity: cube,
        material: "petg".into(),
        density_g_cm3: None,
        cost_per_kg: None,
    })
    .unwrap();
    match e
        .execute(Command::MassProperties {
            doc: 1,
            entities: Some(vec![cube]),
            material: None,
            density_g_cm3: None,
        })
        .unwrap()
    {
        CommandResult::MassPropertiesMeasured(report) => {
            assert_eq!(report.solids[0].material.as_deref(), Some("petg"));
            assert!((report.solids[0].mass_g.unwrap() - 1.27).abs() < 1e-9);
            assert_eq!(report.assembly.materials, vec!["petg".to_string()]);
        },
        r => panic!("unexpected result {r:?}"),
    }
}

#[test]
fn clearance_reports_the_gap_and_fit_classes() {
    let mut e = engine();
    let a = add_box(&mut e, [0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let b = add_box(&mut e, [13.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    match e
        .execute(Command::Clearance {
            doc: 1,
            a,
            b,
            class: Some(wright_protocol::FitClass::Sliding),
            material: Some("petg".into()),
            printer_tolerance_mm: Some(0.0),
            hole_shrink_mm: None,
            tolerance: None,
        })
        .unwrap()
    {
        CommandResult::ClearanceMeasured(report) => {
            assert!((report.distance - 3.0).abs() < 1e-9, "{report:?}");
            assert!(!report.contact && !report.interference);
            let fit = report.fit.unwrap();
            assert!((fit.required_radial_mm - 0.25).abs() < 1e-9);
            assert!((fit.delta_mm - 2.75).abs() < 1e-9);
            assert!(fit.fits);
            assert_eq!(report.classes.len(), 4);
        },
        r => panic!("unexpected result {r:?}"),
    }

    // Overlapping boxes touch at distance 0 and report the intersection
    // volume, so a clearance query cannot call an interference fit "fine".
    let c = add_box(&mut e, [8.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    match e
        .execute(Command::Clearance {
            doc: 1,
            a,
            b: c,
            class: None,
            material: None,
            printer_tolerance_mm: None,
            hole_shrink_mm: None,
            tolerance: None,
        })
        .unwrap()
    {
        CommandResult::ClearanceMeasured(report) => {
            assert!(report.distance.abs() < 1e-9);
            assert!(report.contact && report.interference);
            assert!((report.overlap_volume - 200.0).abs() < 1e-6, "{report:?}");
        },
        r => panic!("unexpected result {r:?}"),
    }
}

#[test]
fn diff_scene_detects_a_parameter_driven_rebuild() {
    let (path, path_s) = temp_file("wright_diff_scene.wcad");
    let mut e = engine();
    e.execute(Command::SetParameter {
        doc: 1,
        name: "t".into(),
        value: num(4.0),
        description: Some("plate thickness".into()),
                min: None,
        max: None,
        step: None,
        unit: None,
        derived: false,
    })
    .unwrap();
    let id = match e
        .execute(Command::AddBox {
            doc: 1,
            name: "plate".into(),
            center: [num(0.0), num(0.0), Scalar::Expression("t/2".into())],
            size: [num(20.0), num(20.0), Scalar::Expression("t".into())],
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    e.execute(Command::SaveDocument { doc: 1, path: path_s.clone(), source: None }).unwrap();

    e.execute(Command::SetParameter {
        doc: 1,
        name: "t".into(),
        value: num(0.8),
        description: None,
                min: None,
        max: None,
        step: None,
        unit: None,
        derived: false,
    })
    .unwrap();
    match e
        .execute(Command::DiffScene { doc: 1, against: None, path: Some(path_s.clone()) })
        .unwrap()
    {
        CommandResult::SceneDiff(report) => {
            let (changed, added, removed, modified, unchanged, parameters, program_changed) = (
                report.changed,
                report.added,
                report.removed,
                report.modified,
                report.unchanged,
                report.parameters,
                report.program_changed,
            );
            assert!(changed);
            assert!(added.is_empty() && removed.is_empty());
            assert_eq!(unchanged, 0);
            assert_eq!(modified.len(), 1);
            let m = &modified[0];
            assert_eq!(m.entity, id);
            assert!(m.changed.iter().any(|c| c == "mesh"), "{:?}", m.changed);
            assert!(m.changed.iter().any(|c| c == "translation"), "{:?}", m.changed);
            assert!((m.from.volume.unwrap() - 1600.0).abs() < 1e-6);
            assert!((m.to.volume.unwrap() - 320.0).abs() < 1e-3);
            assert_ne!(m.from.signature, m.to.signature);
            assert_eq!(parameters.len(), 1);
            assert_eq!(parameters[0].name, "t");
            assert_eq!(parameters[0].from, Some(4.0));
            assert_eq!(parameters[0].to, Some(0.8));
            assert!(!program_changed);
            assert_eq!(report.commands_from, report.commands_to);
            assert_ne!(report.scene_signature, report.against_signature);
        },
        r => panic!("unexpected result {r:?}"),
    }

    // Back to the baseline: nothing changed, and the program is intact.
    e.execute(Command::SetParameter {
        doc: 1,
        name: "t".into(),
        value: num(4.0),
        description: None,
                min: None,
        max: None,
        step: None,
        unit: None,
        derived: false,
    })
    .unwrap();
    match e
        .execute(Command::DiffScene { doc: 1, against: None, path: Some(path_s) })
        .unwrap()
    {
        CommandResult::SceneDiff(report) => {
            assert!(!report.changed);
            assert!(report.added.is_empty()
                && report.removed.is_empty()
                && report.modified.is_empty());
            assert_eq!(report.unchanged, 1);
            assert!(report.parameters.is_empty());
            assert!(!report.program_changed);
            assert_eq!(report.scene_signature, report.against_signature);
        },
        r => panic!("unexpected result {r:?}"),
    }
    let _ = std::fs::remove_file(&path);
}

#[test]
fn diff_scene_compares_two_open_documents() {
    let mut e = engine();
    add_box(&mut e, [0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);

    e.execute(Command::CreateDocument { name: "baseline".into(), doc: Some(2), units: None }).unwrap();
    match e
        .execute(Command::AddBox {
            doc: 2,
            name: "box".into(),
            center: vec3(0.0),
            size: vec3(20.0),
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => assert_eq!(entity, 1),
        r => panic!("unexpected result {r:?}"),
    }
    // The baseline has one extra solid, so the current revision is
    // missing it.
    e.execute(Command::AddBox {
        doc: 2,
        name: "extra".into(),
        center: vec3(50.0),
        size: vec3(2.0),
        color: None,
    })
    .unwrap();

    match e
        .execute(Command::DiffScene { doc: 1, against: Some(2), path: None })
        .unwrap()
    {
        CommandResult::SceneDiff(report) => {
            assert!(report.changed);
            assert!(report.added.is_empty());
            assert_eq!(report.removed.len(), 1);
            assert_eq!(report.removed[0].entity, 2);
            assert_eq!(report.modified.len(), 1);
            assert!(report.modified[0].changed.iter().any(|c| c == "mesh"));
            assert_eq!(report.unchanged, 0);
        },
        r => panic!("unexpected result {r:?}"),
    }

    // Identical revisions compare clean, including the params/program.
    e.execute(Command::CreateDocument { name: "copy".into(), doc: Some(3), units: None }).unwrap();
    e.execute(Command::AddBox {
        doc: 3,
        name: "box".into(),
        center: vec3(0.0),
        size: vec3(10.0),
        color: None,
    })
    .unwrap();
    match e
        .execute(Command::DiffScene { doc: 1, against: Some(3), path: None })
        .unwrap()
    {
        CommandResult::SceneDiff(report) => {
            assert!(!report.changed);
            assert_eq!(report.unchanged, 1);
            assert!(report.modified.is_empty() && report.parameters.is_empty());
        },
        r => panic!("unexpected result {r:?}"),
    }

    let err = e
        .execute(Command::DiffScene { doc: 1, against: None, path: None })
        .unwrap_err();
    assert!(err.to_string().contains("exactly one baseline"), "{err}");
    let err = e
        .execute(Command::DiffScene { doc: 1, against: Some(1), path: None })
        .unwrap_err();
    assert!(err.to_string().contains("same document"), "{err}");
}

// --- incremental rebuild (M15) -------------------------------------------

/// Turn a knob and return `(rebuilt, reused, steps)` from the result.
fn set_param(e: &mut Engine, name: &str, value: f64) -> (usize, usize, usize) {
    match e
        .execute(Command::SetParameter {
            doc: 1,
            name: name.into(),
            value: num(value),
            description: None,
                        min: None,
            max: None,
            step: None,
            unit: None,
            derived: false,
        })
        .unwrap()
    {
        CommandResult::ParameterSet { rebuilt, reused, steps, .. } => (rebuilt, reused, steps),
        r => panic!("unexpected result {r:?}"),
    }
}

fn add_box_expr(e: &mut Engine, center: [f64; 3], size: [Scalar; 3]) -> EntityId {
    match e
        .execute(Command::AddBox {
            doc: 1,
            name: "box".into(),
            center: [num(center[0]), num(center[1]), num(center[2])],
            size,
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    }
}

fn union(e: &mut Engine, ids: &[EntityId]) -> EntityId {
    match e
        .execute(Command::Boolean {
            doc: 1,
            op: BooleanOp::Union,
            entities: ids.to_vec(),
            name: None,
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    }
}

fn round_all(e: &mut Engine, id: EntityId, radius: f64) -> EntityId {
    match e
        .execute(Command::Fillet {
            doc: 1,
            entity: id,
            radius: num(radius),
            radius_end: None,
            extent: None,
            edges: None,
            min_angle_deg: None, segments: None, dry_run: false})
        .unwrap()
    {
        CommandResult::EntityModified { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    }
}

fn scene_sig(e: &Engine) -> String {
    validate::scene_signature(e.docs[&1].entities())
}

fn scene_meshes(e: &Engine) -> Vec<(EntityId, Mesh)> {
    e.docs[&1].entities().iter().map(|(id, x)| (*id, x.mesh.clone())).collect()
}

/// Drop the memo and replay cold: the correctness oracle for the cache.
fn cold_replay(e: &mut Engine) {
    let d = e.docs.get_mut(&1).unwrap();
    d.cache.clear();
    d.replay().unwrap();
}

fn assert_same_meshes(a: &[(EntityId, Mesh)], b: &[(EntityId, Mesh)]) {
    assert_eq!(a.len(), b.len());
    for ((ida, ma), (idb, mb)) in a.iter().zip(b) {
        assert_eq!(ida, idb);
        assert!(mesh_eq(ma, mb), "entity {ida} mesh differs after a cold replay");
    }
}

#[test]
fn a_knob_change_rebuilds_only_downstream_features() {
    let mut e = engine();
    set_param(&mut e, "a", 10.0);
    set_param(&mut e, "b", 8.0);

    let left = add_box_expr(
        &mut e,
        [0.0, 0.0, 0.0],
        [Scalar::Expression("a".into()), num(10.0), num(10.0)],
    );
    let cap = add_box(&mut e, [0.0, 0.0, 8.0], [6.0, 6.0, 6.0]);
    let fused = union(&mut e, &[left, cap]);
    let rounded = round_all(&mut e, fused, 0.4);
    assert_eq!(rounded, fused, "a fillet reshapes in place");
    let _right = add_box_expr(
        &mut e,
        [30.0, 0.0, 0.0],
        [Scalar::Expression("b".into()), num(10.0), num(10.0)],
    );

    // a → left box, the union and its fillet. The cap and the independent
    // right box keep their cached bytes.
    assert_eq!(set_param(&mut e, "a", 12.0), (3, 2, 5));

    // b only reaches the right box.
    assert_eq!(set_param(&mut e, "b", 9.0), (1, 4, 5));

    // A no-op knob turn rebuilds nothing.
    assert_eq!(set_param(&mut e, "a", 12.0), (0, 5, 5));

    // The cached meshes are exactly the cold-replay bytes.
    let sig = scene_sig(&e);
    let meshes = scene_meshes(&e);
    cold_replay(&mut e);
    assert_eq!(scene_sig(&e), sig);
    assert_same_meshes(&meshes, &scene_meshes(&e));
    assert_eq!(e.docs[&1].cache.rebuilt, 5);
    assert_eq!(e.docs[&1].cache.reused, 0);
}

#[test]
fn a_sketch_parameter_rebuilds_its_extrude_and_downstream_fillet() {
    let mut e = engine();
    set_param(&mut e, "w", 12.0);
    set_param(&mut e, "d", 6.0);

    let sketch = add_sketch(&mut e, "profile");
    let z = || num(0.0);
    let x = || Scalar::Expression("w".into());
    let y = || num(8.0);
    for (p1, p2) in [
        ([z(), z()], [x(), z()]),
        ([x(), z()], [x(), y()]),
        ([x(), y()], [z(), y()]),
        ([z(), y()], [z(), z()]),
    ] {
        e.execute(Command::AddSketchLine { doc: 1, sketch, p1, p2, construction: false }).unwrap();
    }
    let swept = extrude(&mut e, sketch, Scalar::Expression("d".into())).0;
    round_all(&mut e, swept, 0.3);

    // An independent solid whose inputs never move.
    let (other_sketch, _) = rect_sketch(&mut e, 6.0, 6.0);
    extrude(&mut e, other_sketch, num(4.0));

    // w moves the profile: the extrude and its fillet rebuild, the other
    // extrude does not.
    assert_eq!(set_param(&mut e, "w", 15.0), (2, 1, 21));

    // d moves only the swept distance, same two features.
    assert_eq!(set_param(&mut e, "d", 9.0), (2, 1, 21));

    let sig = scene_sig(&e);
    let meshes = scene_meshes(&e);
    cold_replay(&mut e);
    assert_eq!(scene_sig(&e), sig);
    assert_same_meshes(&meshes, &scene_meshes(&e));
}

#[test]
fn undo_and_redo_leave_the_incremental_cache_honest() {
    let mut e = engine();
    set_param(&mut e, "h", 10.0);
    let a = add_box_expr(
        &mut e,
        [0.0, 0.0, 0.0],
        [num(10.0), num(10.0), Scalar::Expression("h".into())],
    );
    let b = add_box(&mut e, [0.0, 0.0, 6.0], [6.0, 6.0, 6.0]);
    union(&mut e, &[a, b]);

    let original_sig = scene_sig(&e);
    assert_eq!(set_param(&mut e, "h", 14.0), (2, 1, 3));
    let taller_sig = scene_sig(&e);
    assert_ne!(taller_sig, original_sig);

    e.execute(Command::Undo { doc: 1 }).unwrap();
    assert_eq!(scene_sig(&e), original_sig, "undo restores the old geometry");
    e.execute(Command::Redo { doc: 1 }).unwrap();
    assert_eq!(scene_sig(&e), taller_sig);

    // A later change after the undo/redo pair must not inherit stale
    // meshes from either revision.
    assert_eq!(set_param(&mut e, "h", 18.0), (2, 1, 3));
    let sig = scene_sig(&e);
    let meshes = scene_meshes(&e);
    cold_replay(&mut e);
    assert_eq!(scene_sig(&e), sig);
    assert_same_meshes(&meshes, &scene_meshes(&e));
}

// --- rebuild cache-key guard ---------------------------------------------

/// Every scalar leaf of `value` as a mutated copy of the whole subtree,
/// paired with the JSON path that changed. Arrays of scalars yield one
/// mutation per element (up to a small cap); arrays of objects/vectors
/// contribute only their first element, which keeps an imported mesh from
/// enumerating every coordinate.
fn scalar_mutations(
    value: &serde_json::Value,
    path: &str,
    out: &mut Vec<(String, serde_json::Value)>,
) {
    match value {
        serde_json::Value::Object(map) => {
            for (key, child) in map {
                let child_path = format!("{path}.{key}");
                let mut mutations = Vec::new();
                scalar_mutations(child, &child_path, &mut mutations);
                for (leaf, mutated) in mutations {
                    let mut copy = map.clone();
                    copy.insert(key.clone(), mutated);
                    out.push((leaf, serde_json::Value::Object(copy)));
                }
            }
        },
        serde_json::Value::Array(items) => {
            let scalars = items
                .iter()
                .all(|item| !matches!(item, serde_json::Value::Object(_) | serde_json::Value::Array(_)));
            let count = if scalars { items.len().min(4) } else { items.len().min(1) };
            for index in 0..count {
                let mut mutations = Vec::new();
                scalar_mutations(&items[index], &format!("{path}[{index}]"), &mut mutations);
                for (leaf, mutated) in mutations {
                    let mut copy = items.clone();
                    copy[index] = mutated;
                    out.push((leaf, serde_json::Value::Array(copy)));
                }
            }
        },
        serde_json::Value::Number(n) => {
            let bumped = if let Some(v) = n.as_u64() {
                v.checked_add(1).map(serde_json::Number::from)
            } else if let Some(v) = n.as_i64() {
                v.checked_add(1).map(serde_json::Number::from)
            } else {
                n.as_f64().and_then(|v| serde_json::Number::from_f64(v + 1.0))
            };
            if let Some(bumped) = bumped {
                out.push((path.to_string(), serde_json::Value::Number(bumped)));
            }
        },
        serde_json::Value::Bool(v) => {
            out.push((path.to_string(), serde_json::Value::Bool(!v)));
        },
        serde_json::Value::Null => {
            // Turn an omitted option into a present one. Commands that
            // expect something other than a scalar reject the patch.
            out.push((path.to_string(), serde_json::Value::from(4)));
        },
        serde_json::Value::String(v) => {
            if let Some(other) = alternative_value(v) {
                out.push((path.to_string(), serde_json::Value::String(other.into())));
            }
        },
    }
}

/// The other valid spelling of an enum string that steers geometry. Names
/// and free-form strings deliberately have no alternative.
fn alternative_value(value: &str) -> Option<&'static str> {
    Some(match value {
        "union" => "difference",
        "difference" => "union",
        "intersection" => "union",
        "x" => "y",
        "y" => "x",
        "z" => "x",
        "right" => "left",
        "left" => "right",
        "xy" => "xz",
        "xz" => "xy",
        "yz" => "xy",
        _ => return None,
    })
}

/// One program per geometry-producing command. The last step is the
/// feature under test; everything before it is setup. Every scalar field
/// of that last step is mutated by the guard below, so the list is the
/// contract: a new command (or a new option on one) must be added here.
fn cache_key_cases() -> Vec<(&'static str, Vec<Command>)> {
    let line = |sketch: EntityId, p1: [f64; 2], p2: [f64; 2]| Command::AddSketchLine {
        doc: 1,
        sketch,
        p1: [num(p1[0]), num(p1[1])],
        p2: [num(p2[0]), num(p2[1])],
        construction: false,
    };
    let square = |sketch: EntityId, x0: f64, y0: f64, x1: f64, y1: f64| {
        vec![
            line(sketch, [x0, y0], [x1, y0]),
            line(sketch, [x1, y0], [x1, y1]),
            line(sketch, [x1, y1], [x0, y1]),
            line(sketch, [x0, y1], [x0, y0]),
        ]
    };
    let box_cmd = Command::AddBox {
        doc: 1,
        name: "box".into(),
        center: [num(0.0), num(0.0), num(0.0)],
        size: [num(10.0), num(10.0), num(10.0)],
        color: None,
    };

    let mut cases: Vec<(&'static str, Vec<Command>)> = Vec::new();

    cases.push((
        "add_box",
        vec![Command::AddBox {
            doc: 1,
            name: "box".into(),
            center: [num(1.0), num(2.0), num(3.0)],
            size: [num(10.0), num(20.0), num(30.0)],
            color: None,
        }],
    ));
    cases.push((
        "add_sphere",
        vec![Command::AddSphere {
            doc: 1,
            name: "ball".into(),
            center: [num(1.0), num(2.0), num(3.0)],
            radius: num(6.0),
            segments: Some(16),
            color: None,
        }],
    ));
    cases.push((
        "add_cylinder",
        vec![Command::AddCylinder {
            doc: 1,
            name: "post".into(),
            center: [num(1.0), num(2.0), num(3.0)],
            radius: num(4.0),
            height: num(12.0),
            segments: Some(24),
            color: None,
        }],
    ));
    cases.push((
        "add_mesh",
        vec![Command::AddMesh {
            doc: 1,
            name: "patch".into(),
            positions: vec![
                [0.0, 0.0, 0.0],
                [10.0, 0.0, 0.0],
                [10.0, 10.0, 0.0],
                [0.0, 10.0, 0.0],
            ],
            indices: vec![0, 1, 2, 0, 2, 3],
            smooth_angle_deg: Some(30.0),
            color: None,
        }],
    ));
    cases.push((
        "boolean",
        vec![
            box_cmd.clone(),
            Command::AddCylinder {
                doc: 1,
                name: "post".into(),
                center: [num(2.0), num(2.0), num(0.0)],
                radius: num(3.0),
                height: num(20.0),
                segments: Some(24),
                color: None,
            },
            Command::Boolean {
                doc: 1,
                op: BooleanOp::Union,
                entities: vec![1, 2],
                name: None,
                color: None,
            },
        ],
    ));
    let edge_filter = || EdgeFilter {
        direction: Some([1.0, 0.0, 0.0]),
        angle_tol_deg: Some(1.0),
        near: Some([0.0, 0.0, 5.0]),
        near_radius: Some(100.0),
        normals: Some(vec![[0.0, 0.0, 1.0]]),
        convex: Some(true),
        fingerprint: None,
        allow_broad: false,
        expect: None,
    };
    cases.push((
        "fillet",
        vec![
            box_cmd.clone(),
            Command::Fillet {
                doc: 1,
                entity: 1,
                radius: num(1.5),
            radius_end: None,
            extent: None,
                edges: Some(edge_filter()),
                min_angle_deg: Some(30.0), segments: None, dry_run: false},
        ],
    ));
    cases.push((
        "chamfer",
        vec![
            box_cmd.clone(),
            Command::Chamfer {
                doc: 1,
                entity: 1,
                distance: num(1.0),
            distance2: None,
                edges: Some(edge_filter()),
                min_angle_deg: Some(30.0), dry_run: false},
        ],
    ));
    cases.push((
        "extrude",
        {
            let mut program = vec![Command::AddSketch {
                doc: 1,
                name: "profile".into(),
                plane: None,
            }];
            program.extend(square(1, 1.0, 1.0, 9.0, 9.0));
            program.push(Command::Extrude {
                doc: 1,
                sketch: 1,
                distance: num(5.0),
                name: None,
                color: None,
            });
            program
        },
    ));
    cases.push((
        "revolve",
        {
            let mut program = vec![Command::AddSketch {
                doc: 1,
                name: "profile".into(),
                plane: None,
            }];
            program.extend(square(1, 4.0, 0.0, 8.0, 6.0));
            program.push(Command::Revolve {
                doc: 1,
                sketch: 1,
                angle_deg: Some(num(270.0)),
                axis: Some(RevolveAxis::X),
                segments: Some(32),
                name: None,
                color: None,
            });
            program
        },
    ));
    cases.push((
        "linear_pattern",
        vec![
            box_cmd.clone(),
            Command::LinearPattern {
                doc: 1,
                entities: vec![1],
                direction: [num(1.0), num(0.0), num(0.0)],
                spacing: num(20.0),
                count: num(3.0),
                name: None,
                color: None,
            exclude_original: false,
            },
        ],
    ));
    cases.push((
        "circular_pattern",
        vec![
            box_cmd.clone(),
            Command::CircularPattern {
                doc: 1,
                entities: vec![1],
                center: Some([num(0.0), num(0.0), num(0.0)]),
                axis: Some([0.0, 0.0, 1.0]),
                angle_deg: Some(num(270.0)),
                count: num(3.0),
                name: None,
                color: None,
            phase_deg: None,
            exclude_original: false,
            },
        ],
    ));
    cases.push((
        "mirror",
        vec![
            box_cmd.clone(),
            Command::Mirror {
                doc: 1,
                entities: vec![1],
                plane: MirrorPlane::Custom {
                    origin: [num(0.0), num(0.0), num(0.0)],
                    normal: [num(1.0), num(0.0), num(0.0)],
                },
                name: None,
                color: None,
            },
        ],
    ));
    cases.push((
        "shell",
        vec![
            box_cmd.clone(),
            Command::Shell {
                doc: 1,
                entity: 1,
                thickness: num(1.5),
                open: vec![[0.0, 0.0, 1.0]],
                angle_tol_deg: Some(1.0),
            },
        ],
    ));
    cases.push((
        "hole",
        vec![
            box_cmd.clone(),
            Command::Hole {
                doc: 1,
                entity: 1,
                center: [num(0.0), num(0.0), num(5.0)],
                normal: [0.0, 0.0, 1.0],
                diameter: num(3.0),
                depth: Some(num(6.0)),
                counterbore_diameter: None,
                counterbore_depth: None,
                countersink_angle_deg: None,
                segments: Some(16),
                face: None,
            through: false,
            countersink_diameter: None,
            },
        ],
    ));
    cases.push((
        "sweep",
        vec![
            Command::AddSketch { doc: 1, name: "wire".into(), plane: None },
            Command::AddSketchCircle {
                doc: 1,
                sketch: 1,
                center: [num(0.0), num(0.0)],
                radius: num(2.0),
                construction: false,
            },
            Command::Sweep {
                doc: 1,
                sketch: 1,
                path: SweepPath::Helix {
                    origin: Some([num(0.0), num(0.0), num(0.0)]),
                    axis: Some([0.0, 0.0, 1.0]),
                    radius: num(6.0),
                    pitch: num(4.0),
                    turns: num(1.0),
                    hand: Hand::Right,
                    phase_deg: None,
                    segments_per_turn: Some(6),
                },
                segments: Some(6),
                frame: SweepFrame::Transport,
                frame_up: None,
                twist_deg: None,
                scale_end: None,
                name: None,
                color: None,
            },
        ],
    ));
    cases.push((
        "loft",
        {
            let mut program = vec![Command::AddSketch {
                doc: 1,
                name: "square".into(),
                plane: None,
            }];
            program.extend(square(1, -8.0, -8.0, 8.0, 8.0));
            program.push(Command::AddSketch {
                doc: 1,
                name: "round".into(),
                plane: Some(SketchPlane::Datum {
                    plane: wright_protocol::DatumPlane::Xy,
                    offset: Some(num(20.0)),
                }),
            });
            program.push(Command::AddSketchCircle {
                doc: 1,
                sketch: 2,
                center: [num(0.0), num(0.0)],
                radius: num(6.0),
                construction: false,
            });
            program.push(Command::Loft {
                doc: 1,
                sketches: vec![1, 2],
                segments: Some(24),
                name: None,
                color: None,
            });
            program
        },
    ));
    cases.push((
        "thread",
        vec![Command::Thread {
            doc: 1,
            major_diameter: num(6.0),
            minor_diameter: Some(num(5.0)),
            pitch: num(1.0),
            length: num(4.0),
            hand: Hand::Right,
            flank_angle_deg: Some(num(60.0)),
            segments_per_turn: Some(8),
            origin: Some([num(0.0), num(0.0), num(0.0)]),
            name: None,
            color: None,
        }],
    ));

    cases
}

/// Replace step `target` with `command`, replay against the warm cache and
/// then cold; a key builder that forgot a geometry-relevant field reuses
/// the stale mesh on the warm pass and the scenes diverge. Returns `false`
/// when the mutation makes the command invalid — that proves nothing.
fn assert_parameter_replay(
    base: &Engine,
    name: &str,
    field: &str,
    target: usize,
    command: Command,
) -> bool {
    let mut warm = base.clone();
    let patched = Command::PatchProgram {
        doc: 1,
        ops: vec![ProgramOp::Replace { at: target, command }],
        dry_run: false,
    };
    if warm.execute(patched).is_err() {
        return false;
    }
    let sig = scene_sig(&warm);
    let meshes = scene_meshes(&warm);
    cold_replay(&mut warm);
    assert_eq!(
        sig,
        scene_sig(&warm),
        "{name}: changing {field} left a stale scene after a warm replay"
    );
    assert_same_meshes(&meshes, &scene_meshes(&warm));
    true
}

/// Mutate every scalar field of step `target`, one at a time, and count
/// the mutations that produced a valid command. Zero means the case (or
/// the walker) is broken.
fn exercise_scalar_mutations(base: &Engine, name: &str, target: usize) -> usize {
    let encoded = serde_json::to_value(&base.docs[&1].state.program[target])
        .expect("command serializes");
    let mut mutations = Vec::new();
    scalar_mutations(&encoded, "$", &mut mutations);
    let mut exercised = 0;
    for (field, mutated) in mutations {
        let Ok(command) = serde_json::from_value(mutated) else { continue };
        if assert_parameter_replay(base, name, &field, target, command) {
            exercised += 1;
        }
    }
    exercised
}

/// The cold-replay oracle applied to *every* scalar argument. For each
/// geometry command the target step is replaced once per scalar field,
/// replayed against the warm cache, then replayed cold. Mutations that
/// make the command invalid (an unknown id, an impossible dimension) prove
/// nothing and are skipped.
#[test]
fn every_parameter_change_matches_a_cold_replay() {
    for (name, program) in cache_key_cases() {
        let target = program.len() - 1;
        let mut base = engine();
        for command in &program {
            base.execute(command.clone())
                .unwrap_or_else(|e| panic!("{name}: setup failed: {e}"));
        }

        let exercised = exercise_scalar_mutations(&base, name, target);
        assert!(exercised > 0, "{name}: no valid scalar mutation was found");
    }
}

/// Assembly member geometry is keyed by the part name, source entity and
/// resolved overrides — not by the instance placement. The generic case
/// table cannot build a part inline, so cover that key builder here.
#[test]
fn instance_override_change_matches_a_cold_replay() {
    let mut base = engine();
    base.execute(Command::CreateDocument { name: "part".into(), doc: Some(2), units: None }).unwrap();
    base.execute(Command::SetParameter {
        doc: 2,
        name: "w".into(),
        value: num(10.0),
        description: None,
                min: None,
        max: None,
        step: None,
        unit: None,
        derived: false,
    })
    .unwrap();
    base.execute(Command::AddBox {
        doc: 2,
        name: "blank".into(),
        center: vec3(0.0),
        size: [Scalar::Expression("w".into()), num(10.0), num(12.0)],
        color: None,
    })
    .unwrap();
    base.execute(Command::ImportPart {
        doc: 1,
        name: Some("block".into()),
        path: None,
        from: Some(2),
    })
    .unwrap();
    let member = match base
        .execute(Command::AddInstance {
            doc: 1,
            part: "block".into(),
            name: "block_1".into(),
            translation: None,
            rotation_deg: None,
            scale: None,
            parameters: Some(BTreeMap::from([("w".to_string(), num(10.0))])),
            color: None,
            material: None,
        })
        .unwrap()
    {
        CommandResult::InstanceCreated { entities, .. } => entities[0],
        r => panic!("unexpected result {r:?}"),
    };
    // A downstream feature makes a stale member key observable: the
    // member mesh itself is rebuilt directly, but the boolean result is
    // cached under the member's key.
    let cutter = match base
        .execute(Command::AddBox {
            doc: 1,
            name: "cutter".into(),
            center: vec3(0.0),
            size: [num(2.0), num(2.0), num(2.0)],
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    base.execute(Command::Boolean {
        doc: 1,
        op: BooleanOp::Union,
        entities: vec![member, cutter],
        name: None,
        color: None,
    })
    .unwrap();

    // The AddInstance step is followed by the cutter and the boolean; the
    // boolean must follow a changed override through the member key.
    let target = base.docs[&1].state.program.len() - 3;
    let exercised = exercise_scalar_mutations(&base, "add_instance", target);
    assert!(exercised > 0, "add_instance: no valid scalar mutation was found");
}

// --- shape leverage (M16) -------------------------------------------------

fn entity_translation(e: &mut Engine, id: EntityId) -> Vec3 {
    match e.execute(Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { entities, .. } => {
            entities.iter().find(|x| x.id == id).unwrap().translation
        },
        r => panic!("unexpected result {r:?}"),
    }
}

fn entity_tris(e: &mut Engine, id: EntityId) -> usize {
    entity_snapshot(e, id).mesh.as_ref().unwrap().indices.len() / 3
}

#[test]
fn patterns_and_mirror_create_the_expected_copies() {
    let mut e = engine();
    let source = add_box(&mut e, [10.0, 0.0, 0.0], [10.0, 10.0, 10.0]);

    let copies_of = |result: CommandResult| match result {
        CommandResult::EntitiesCreated { entities, tris, .. } => {
            assert!(tris > 0);
            entities
        },
        r => panic!("unexpected result {r:?}"),
    };

    // Linear: count includes the original, so 3 instances = 2 copies.
    let line = copies_of(
        e.execute(Command::LinearPattern {
            doc: 1,
            entities: vec![source],
            direction: [num(1.0), num(0.0), num(0.0)],
            spacing: num(20.0),
            count: num(3.0),
            exclude_original: false,
            name: None,
            color: None,
        })
        .unwrap(),
    );
    assert_eq!(line.len(), 2);
    assert!((entity_translation(&mut e, line[0])[0] - 30.0).abs() < 1e-6);
    assert!((entity_translation(&mut e, line[1])[0] - 50.0).abs() < 1e-6);
    assert_eq!(entity_tris(&mut e, line[0]), entity_tris(&mut e, source));

    let mut excluded = engine();
    let seed = add_box(&mut excluded, [10.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let copies = copies_of(
        excluded
            .execute(Command::LinearPattern {
                doc: 1,
                entities: vec![seed],
                direction: [num(1.0), num(0.0), num(0.0)],
                spacing: num(20.0),
                count: num(3.0),
                exclude_original: true,
                name: None,
                color: None,
            })
            .unwrap(),
    );
    assert_eq!(copies.len(), 3);
    for (i, id) in copies.iter().enumerate() {
        assert!((entity_translation(&mut excluded, *id)[0] - (10.0 + 20.0 * i as f64)).abs() < 1e-6);
    }
    match excluded.execute(Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { entities, .. } => {
            assert!(entities.iter().find(|x| x.id == seed).unwrap().hidden);
        },
        r => panic!("unexpected result {r:?}"),
    }
    match e.execute(Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { entities, .. } => {
            assert_eq!(entities.iter().find(|x| x.id == line[0]).unwrap().name, "box 1");
        },
        r => panic!("unexpected result {r:?}"),
    }

    // Circular: the source sits 10 mm out on +X, so quarter turns land on
    // +Y, -X and -Y with no change in radius.
    let circular = copies_of(
        e.execute(Command::CircularPattern {
            doc: 1,
            entities: vec![source],
            center: Some(vec3(0.0)),
            axis: Some([0.0, 0.0, 1.0]),
            angle_deg: Some(num(360.0)),
            count: num(4.0),
            phase_deg: None,
            exclude_original: false,
            name: Some("hole".into()),
            color: None,
        })
        .unwrap(),
    );
    assert_eq!(circular.len(), 3);
    let expected = [[0.0, 10.0, 0.0], [-10.0, 0.0, 0.0], [0.0, -10.0, 0.0]];
    for (id, want) in circular.iter().zip(expected) {
        let got = entity_translation(&mut e, *id);
        for k in 0..3 {
            assert!((got[k] - want[k]).abs() < 1e-4, "{id}: {got:?} vs {want:?}");
        }
    }

    // Circular phase rotates the source as part of the pattern; copies keep
    // their even spacing from the rotated original.
    let mut phased = engine();
    let src = add_box(&mut phased, [10.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let copies = copies_of(
        phased
            .execute(Command::CircularPattern {
                doc: 1,
                entities: vec![src],
                center: Some(vec3(0.0)),
                axis: Some([0.0, 0.0, 1.0]),
                angle_deg: Some(num(360.0)),
                count: num(4.0),
                phase_deg: Some(num(90.0)),
                exclude_original: false,
                name: Some("hole".into()),
                color: None,
            })
            .unwrap(),
    );
    assert_eq!(copies.len(), 3);
    let src_pos = entity_translation(&mut phased, src);
    assert!(src_pos[0].abs() < 1e-4 && (src_pos[1] - 10.0).abs() < 1e-4, "{src_pos:?}");
    let expected = [[-10.0, 0.0, 0.0], [0.0, -10.0, 0.0], [10.0, 0.0, 0.0]];
    for (id, want) in copies.iter().zip(expected) {
        let got = entity_translation(&mut phased, *id);
        for k in 0..3 {
            assert!((got[k] - want[k]).abs() < 1e-4, "{id}: {got:?} vs {want:?}");
        }
    }
    match phased.execute(Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { entities, .. } => {
            assert!(!entities.iter().find(|x| x.id == src).unwrap().hidden);
        },
        r => panic!("unexpected result {r:?}"),
    }

    // exclude_original:true creates count visible copies and hides the source.
    let mut excluded = engine();
    let seed = add_box(&mut excluded, [10.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let copies = copies_of(
        excluded
            .execute(Command::CircularPattern {
                doc: 1,
                entities: vec![seed],
                center: Some(vec3(0.0)),
                axis: Some([0.0, 0.0, 1.0]),
                angle_deg: Some(num(360.0)),
                count: num(4.0),
                phase_deg: None,
                exclude_original: true,
                name: Some("hole".into()),
                color: None,
            })
            .unwrap(),
    );
    assert_eq!(copies.len(), 4, "count is all visible copies when the source is excluded");
    let expected = [[10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [-10.0, 0.0, 0.0], [0.0, -10.0, 0.0]];
    for (id, want) in copies.iter().zip(expected) {
        let got = entity_translation(&mut excluded, *id);
        for k in 0..3 {
            assert!((got[k] - want[k]).abs() < 1e-4, "{id}: {got:?} vs {want:?}");
        }
    }
    match excluded.execute(Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { entities, .. } => {
            assert!(entities.iter().find(|x| x.id == seed).unwrap().hidden);
            for id in &copies {
                assert!(!entities.iter().find(|x| x.id == *id).unwrap().hidden);
            }
        },
        r => panic!("unexpected result {r:?}"),
    }

    // Mirror across the YZ plane: the reflection lands at -10 on X.
    let mirrored = copies_of(
        e.execute(Command::Mirror {
            doc: 1,
            entities: vec![source],
            plane: MirrorPlane::Custom {
                origin: [num(0.0), num(0.0), num(0.0)],
                normal: [num(1.0), num(0.0), num(0.0)],
            },
            name: None,
            color: None,
        })
        .unwrap(),
    );
    assert_eq!(mirrored.len(), 1);
    assert!((entity_translation(&mut e, mirrored[0])[0] + 10.0).abs() < 1e-4);
    assert!(volume_of(&mut e, mirrored[0]) > 0.0, "mirrored winding is outward");

    // The copies are ordinary solids: a union of the pattern is printable.
    let union_id = union(&mut e, &[source, line[0], line[1]]);
    match e.execute(Command::Validate { doc: 1, entities: Some(vec![union_id]), min_wall_mm: None, overhang_angle_deg: None, layer_height_mm: None, min_feature_mm: None, bridge_angle_deg: None }).unwrap() {
        CommandResult::Validated { ok, solids, .. } => {
            assert!(ok, "{:?}", solids[0]);
        },
        r => panic!("unexpected result {r:?}"),
    }
}

#[test]
fn patterns_replay_with_the_program_and_follow_the_source() {
    let mut e = engine();
    set_param(&mut e, "w", 10.0);
    let source = add_box_expr(
        &mut e,
        [0.0, 0.0, 0.0],
        [Scalar::Expression("w".into()), num(10.0), num(10.0)],
    );
    e.execute(Command::LinearPattern {
        doc: 1,
        entities: vec![source],
        direction: [num(1.0), num(0.0), num(0.0)],
        spacing: num(20.0),
        count: num(3.0),
        name: None,
        color: None,
    exclude_original: false,
    })
    .unwrap();
    let before = scene_sig(&e);

    // A knob change replays the pattern; the copy at x = 20 grows with its
    // source, and the ids stay stable.
    set_param(&mut e, "w", 14.0);
    match e.execute(Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { entities, .. } => {
            let ids: Vec<u64> = entities.iter().map(|x| x.id).collect();
            assert_eq!(ids, vec![1, 2, 3]);
            let copy = entities.iter().find(|x| x.id == 2).unwrap();
            let xs: Vec<f32> = copy.mesh.as_ref().unwrap().positions.iter().map(|p| p[0]).collect();
            let width = xs.iter().cloned().fold(f32::MIN, f32::max)
                - xs.iter().cloned().fold(f32::MAX, f32::min);
            assert!((width - 14.0).abs() < 1e-4, "copy width {width}");
            assert!((copy.translation[0] - 20.0).abs() < 1e-6);
        },
        r => panic!("unexpected result {r:?}"),
    }
    assert_ne!(scene_sig(&e), before);

    // Deleting the source takes its copies with it (no dangling refs on
    // replay).
    e.execute(Command::Delete { doc: 1, entity: source }).unwrap();
    match e.execute(Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { entities, .. } => assert!(entities.is_empty()),
        r => panic!("unexpected result {r:?}"),
    }
    let meshes = scene_meshes(&e);
    cold_replay(&mut e);
    assert_same_meshes(&meshes, &scene_meshes(&e));
}

#[test]
fn shell_and_hole_reshape_in_place_and_replay() {
    let mut e = engine();
    set_param(&mut e, "wall", 2.0);
    let body = add_box(&mut e, [0.0, 0.0, 0.0], [40.0, 30.0, 20.0]);

    let shelled = match e
        .execute(Command::Shell {
            doc: 1,
            entity: body,
            thickness: Scalar::Expression("wall".into()),
            open: vec![[0.0, 0.0, 1.0]],
            angle_tol_deg: None,
        })
        .unwrap()
    {
        CommandResult::EntityReshaped { entity, volume, tris, .. } => {
            assert_eq!(entity, body);
            assert!(tris > 0);
            volume
        },
        r => panic!("unexpected result {r:?}"),
    };
    let expected = 40.0 * 30.0 * 20.0 - 36.0 * 26.0 * 18.0;
    assert!((shelled - expected).abs() / expected < 0.01, "volume {shelled} vs {expected}");
    // The entity keeps its id and gains a cavity, not a second entity.
    match e.execute(Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { entities, .. } => assert_eq!(entities.len(), 1),
        r => panic!("unexpected result {r:?}"),
    }
    match e.execute(Command::Validate { doc: 1, entities: None, min_wall_mm: Some(1.0), overhang_angle_deg: None, layer_height_mm: None, min_feature_mm: None, bridge_angle_deg: None }).unwrap() {
        CommandResult::Validated { ok, solids, .. } => assert!(ok, "{:?}", solids[0]),
        r => panic!("unexpected result {r:?}"),
    }

    // A hole in the floor, with a counterbore, cuts in place too.
    let drilled = match e
        .execute(Command::Hole {
            doc: 1,
            entity: body,
            center: [num(0.0), num(0.0), num(-10.0)],
            normal: [0.0, 0.0, -1.0],
            diameter: num(6.0),
            depth: Some(num(8.0)),
            counterbore_diameter: Some(num(11.0)),
            counterbore_depth: Some(num(2.0)),
            countersink_angle_deg: None,
            segments: Some(48),
            face: None,
        through: false,
        countersink_diameter: None,
        })
        .unwrap()
    {
        CommandResult::EntityReshaped { entity, volume, .. } => {
            assert_eq!(entity, body);
            volume
        },
        r => panic!("unexpected result {r:?}"),
    };
    assert!(drilled < shelled, "the hole must remove material: {drilled} vs {shelled}");

    // The wall knob replays shell, then the hole, in order.
    set_param(&mut e, "wall", 3.0);
    let thicker = volume_of(&mut e, body);
    assert!(thicker > drilled, "a thicker wall leaves more material: {thicker} vs {drilled}");
    match e.execute(Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { entities, .. } => assert_eq!(entities.len(), 1),
        r => panic!("unexpected result {r:?}"),
    }
    let sig = scene_sig(&e);
    let meshes = scene_meshes(&e);
    cold_replay(&mut e);
    assert_eq!(scene_sig(&e), sig);
    assert_same_meshes(&meshes, &scene_meshes(&e));

    // A wall that cannot fit is an actionable error, not a broken solid.
    let err = e
        .execute(Command::Shell {
            doc: 1,
            entity: body,
            thickness: num(20.0),
            open: vec![],
            angle_tol_deg: None,
        })
        .unwrap_err();
    assert!(err.to_string().contains("too thick"), "{err}");
}

#[test]
fn a_thin_helical_ribbon_sweep_validates_clean() {
    let mut e = engine();
    let s = new_sketch(&mut e, "ribbon");
    for (p, q) in [
        ((-1.0, -4.0), (1.0, -4.0)),
        ((1.0, -4.0), (1.0, 4.0)),
        ((1.0, 4.0), (-1.0, 4.0)),
        ((-1.0, 4.0), (-1.0, -4.0)),
    ] {
        line(&mut e, s, p, q);
    }
    let ribbon = match e
        .execute(Command::Sweep {
            doc: 1,
            sketch: s,
            path: SweepPath::Helix {
                origin: None,
                axis: None,
                radius: num(39.8),
                pitch: num(250.0),
                turns: num(0.54),
                hand: Hand::Right,
                segments_per_turn: Some(144),
            phase_deg: None,
            },
            segments: None,
            frame: SweepFrame::Transport,
            frame_up: None,
            twist_deg: None,
            scale_end: None,
            name: Some("ribbon".into()),
            color: None,
        })
        .unwrap()
    {
        CommandResult::SolidBuilt { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    match e
        .execute(Command::Validate {
            doc: 1,
            entities: Some(vec![ribbon]),
            min_wall_mm: None,
            overhang_angle_deg: None,
            layer_height_mm: None,
            min_feature_mm: None,
            bridge_angle_deg: None,
        })
        .unwrap()
    {
        CommandResult::Validated { ok, solids, .. } => {
            assert!(ok, "{:?}", solids[0]);
            assert_eq!(solids[0].self_intersections, 0);
            assert_eq!(solids[0].non_manifold_edges, 0);
        },
        r => panic!("unexpected result {r:?}"),
    }
}

#[test]
fn sweep_frame_modes_control_orientation_and_replay() {
    let mut e = engine();
    let s = new_sketch(&mut e, "ribbon");
    for (p, q) in [
        ((-1.0, -4.0), (1.0, -4.0)),
        ((1.0, -4.0), (1.0, 4.0)),
        ((1.0, 4.0), (-1.0, 4.0)),
        ((-1.0, 4.0), (-1.0, -4.0)),
    ] {
        line(&mut e, s, p, q);
    }
    let helix = SweepPath::Helix {
        origin: None,
        axis: None,
        radius: num(39.8),
        pitch: num(250.0),
        turns: num(0.54),
        hand: Hand::Right,
        phase_deg: None,
        segments_per_turn: Some(144),
    };
    let sweep_cmd = |frame, frame_up| Command::Sweep {
        doc: 1,
        sketch: s,
        path: helix.clone(),
        segments: None,
        frame,
        frame_up,
        twist_deg: None,
        scale_end: None,
        name: Some("ribbon".into()),
        color: None,
    };
    let entity = match e.execute(sweep_cmd(SweepFrame::Radial, None)).unwrap() {
        CommandResult::SolidBuilt { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    match e.execute(Command::Validate { doc: 1, entities: Some(vec![entity]), min_wall_mm: None, overhang_angle_deg: None, layer_height_mm: None, min_feature_mm: None, bridge_angle_deg: None }).unwrap() {
        CommandResult::Validated { ok, solids, .. } => {
            assert!(ok, "{:?}", solids[0]);
            assert_eq!(solids[0].self_intersections, 0);
        },
        r => panic!("unexpected result {r:?}"),
    }
    let radial_sig = scene_sig(&e);
    let step = match e.execute(Command::GetProgram { doc: 1 }).unwrap() {
        CommandResult::Program { program, .. } => program.len() - 1,
        r => panic!("unexpected result {r:?}"),
    };
    e.execute(Command::PatchProgram {
        doc: 1,
        ops: vec![ProgramOp::Replace {
            at: step,
            command: sweep_cmd(SweepFrame::Transport, None),
        }],
        dry_run: false,
    })
    .unwrap();
    assert_ne!(scene_sig(&e), radial_sig, "frame mode must reach the cache key");
    let meshes = scene_meshes(&e);
    cold_replay(&mut e);
    assert_same_meshes(&meshes, &scene_meshes(&e));

    // Option validation is explicit.
    let polyline = SweepPath::Polyline {
        points: vec![
            [num(0.0), num(0.0), num(0.0)],
            [num(0.0), num(0.0), num(20.0)],
        ],
        closed: false,
    };
    let cmd_with_path = |path, frame, frame_up| Command::Sweep {
        doc: 1,
        sketch: s,
        path,
        segments: None,
        frame,
        frame_up,
        twist_deg: None,
        scale_end: None,
        name: None,
        color: None,
    };
    let err = e.execute(cmd_with_path(polyline.clone(), SweepFrame::Radial, None)).unwrap_err();
    assert!(err.to_string().contains("only valid for helix"), "{err}");
    let err = e.execute(cmd_with_path(helix.clone(), SweepFrame::Up, None)).unwrap_err();
    assert!(err.to_string().contains("needs frame_up"), "{err}");
    let err = e
        .execute(cmd_with_path(helix, SweepFrame::Transport, Some([num(0.0), num(0.0), num(1.0)])))
        .unwrap_err();
    assert!(err.to_string().contains("only applies"), "{err}");
    let err = e
        .execute(cmd_with_path(polyline.clone(), SweepFrame::Up, Some([num(0.0), num(0.0), num(1.0)])))
        .unwrap_err();
    assert!(err.to_string().contains("parallel"), "{err}");
    e.execute(cmd_with_path(polyline, SweepFrame::Up, Some([num(1.0), num(0.0), num(0.0)])))
        .unwrap();
}

#[test]
fn sweep_loft_and_thread_build_printable_solids() {
    let mut e = engine();
    set_param(&mut e, "r", 2.0);

    let spring_profile = add_sketch(&mut e, "wire");
    e.execute(Command::AddSketchCircle {
        doc: 1,
        sketch: spring_profile,
        center: [num(0.0), num(0.0)],
        radius: Scalar::Expression("r".into()),
        construction: false,
    })
    .unwrap();
    let spring = match e
        .execute(Command::Sweep {
            doc: 1,
            sketch: spring_profile,
            path: SweepPath::Helix {
                origin: None,
                axis: None,
                radius: num(12.0),
                pitch: num(8.0),
                turns: num(1.0),
                hand: Hand::Right,
                phase_deg: None,
                segments_per_turn: Some(16),
            },
            segments: None,
            frame: SweepFrame::Transport,
            frame_up: None,
            twist_deg: None,
            scale_end: None,
            name: Some("spring".into()),
            color: None,
        })
        .unwrap()
    {
        CommandResult::SolidBuilt { entity, kind, volume, tris, .. } => {
            assert_eq!(kind, "sweep");
            assert!(volume > 0.0 && tris > 0);
            entity
        },
        r => panic!("unexpected result {r:?}"),
    };
    match e.execute(Command::Validate { doc: 1, entities: Some(vec![spring]), min_wall_mm: None, overhang_angle_deg: None, layer_height_mm: None, min_feature_mm: None, bridge_angle_deg: None }).unwrap() {
        CommandResult::Validated { ok, solids, .. } => assert!(ok, "{:?}", solids[0]),
        r => panic!("unexpected result {r:?}"),
    }

    // Loft a square into a circle 20 mm up.
    let lower = add_sketch(&mut e, "square");
    for (p1, p2) in [
        ([-8.0, -8.0], [8.0, -8.0]),
        ([8.0, -8.0], [8.0, 8.0]),
        ([8.0, 8.0], [-8.0, 8.0]),
        ([-8.0, 8.0], [-8.0, -8.0]),
    ] {
        e.execute(Command::AddSketchLine {
            doc: 1,
            sketch: lower,
            p1: [num(p1[0]), num(p1[1])],
            p2: [num(p2[0]), num(p2[1])],
            construction: false,
        })
        .unwrap();
    }
    let upper = add_sketch_on(&mut e, "round", SketchPlane::Datum {
        plane: wright_protocol::DatumPlane::Xy,
        offset: Some(num(20.0)),
    });
    e.execute(Command::AddSketchCircle {
        doc: 1,
        sketch: upper,
        center: [num(0.0), num(0.0)],
        radius: num(6.0),
        construction: false,
    })
    .unwrap();
    let lofted = match e
        .execute(Command::Loft {
            doc: 1,
            sketches: vec![lower, upper],
            segments: Some(32),
            name: None,
            color: None,
        })
        .unwrap()
    {
        CommandResult::SolidBuilt { entity, kind, volume, .. } => {
            assert_eq!(kind, "loft");
            assert!(volume > 0.0);
            entity
        },
        r => panic!("unexpected result {r:?}"),
    };
    match e.execute(Command::Validate { doc: 1, entities: Some(vec![lofted]), min_wall_mm: None, overhang_angle_deg: None, layer_height_mm: None, min_feature_mm: None, bridge_angle_deg: None }).unwrap() {
        CommandResult::Validated { ok, solids, .. } => assert!(ok, "{:?}", solids[0]),
        r => panic!("unexpected result {r:?}"),
    }

    // A real thread, and the radius knob replays the swept spring.
    let threaded = match e
        .execute(Command::Thread {
            doc: 1,
            major_diameter: num(8.0),
            minor_diameter: None,
            pitch: num(1.25),
            length: num(10.0),
            hand: Hand::Right,
            flank_angle_deg: None,
            segments_per_turn: Some(32),
            origin: Some([num(0.0), num(0.0), num(0.0)]),
            name: Some("m8".into()),
            color: None,
        })
        .unwrap()
    {
        CommandResult::SolidBuilt { entity, kind, volume, .. } => {
            assert_eq!(kind, "thread");
            assert!(volume > 0.0);
            entity
        },
        r => panic!("unexpected result {r:?}"),
    };
    match e.execute(Command::Validate { doc: 1, entities: Some(vec![threaded]), min_wall_mm: None, overhang_angle_deg: None, layer_height_mm: None, min_feature_mm: None, bridge_angle_deg: None }).unwrap() {
        CommandResult::Validated { ok, solids, .. } => assert!(ok, "{:?}", solids[0]),
        r => panic!("unexpected result {r:?}"),
    }

    let before = scene_sig(&e);
    set_param(&mut e, "r", 3.0);
    assert_ne!(scene_sig(&e), before);
    let meshes = scene_meshes(&e);
    cold_replay(&mut e);
    assert_same_meshes(&meshes, &scene_meshes(&e));
}

#[test]
fn shape_leverage_commands_round_trip_through_save_open() {
    let mut e = engine();
    e.execute(Command::SetParameter {
        doc: 1,
        name: "wall".into(),
        value: num(2.0),
        description: Some("case wall".into()),
                min: None,
        max: None,
        step: None,
        unit: None,
        derived: false,
    })
    .unwrap();
    let body = add_box(&mut e, [0.0, 0.0, 0.0], [40.0, 30.0, 20.0]);
    e.execute(Command::Shell {
        doc: 1,
        entity: body,
        thickness: Scalar::Expression("wall".into()),
        open: vec![[0.0, 0.0, 1.0]],
        angle_tol_deg: None,
    })
    .unwrap();
    e.execute(Command::Hole {
        doc: 1,
        entity: body,
        center: [num(0.0), num(0.0), num(-10.0)],
        normal: [0.0, 0.0, -1.0],
        diameter: num(5.0),
        depth: None,
        counterbore_diameter: None,
        counterbore_depth: None,
        countersink_angle_deg: None,
        segments: Some(32),
        face: None,
    through: false,
    countersink_diameter: None,
    })
    .unwrap();
    e.execute(Command::LinearPattern {
        doc: 1,
        entities: vec![body],
        direction: [num(1.0), num(0.0), num(0.0)],
        spacing: num(50.0),
        count: num(2.0),
        name: None,
        color: None,
    exclude_original: false,
    })
    .unwrap();
    e.execute(Command::Thread {
        doc: 1,
        major_diameter: num(6.0),
        minor_diameter: None,
        pitch: num(1.0),
        length: num(8.0),
        hand: Hand::Left,
        flank_angle_deg: None,
        segments_per_turn: Some(24),
        origin: Some([num(0.0), num(0.0), num(20.0)]),
        name: None,
        color: None,
    })
    .unwrap();

    let (p1, p1s) = temp_file("wright_shape_leverage.wcad");
    let (p2, p2s) = temp_file("wright_shape_leverage_again.wcad");
    e.execute(Command::SaveDocument { doc: 1, path: p1s.clone(), source: None }).unwrap();
    let mut b = Engine::new();
    b.execute(Command::OpenDocument { path: p1s.clone(), name: None }).unwrap();
    b.execute(Command::SaveDocument { doc: 1, path: p2s.clone(), source: None }).unwrap();
    let first = std::fs::read(&p1).unwrap();
    let second = std::fs::read(&p2).unwrap();
    assert_eq!(first, second, "save -> open -> save must stay a no-op");
    let text = String::from_utf8(first).unwrap();
    for method in ["shell", "hole", "linear_pattern", "thread"] {
        assert!(text.contains(&format!("\"method\": \"{method}\"")), "missing {method}");
    }
    // Geometry is rebuilt on open, so the entities and ids match.
    let a = scene_sig(&e);
    let bb = scene_sig(&b);
    assert_eq!(a, bb);

    let _ = std::fs::remove_file(&p1);
    let _ = std::fs::remove_file(&p2);
}

#[test]
fn import_mesh_is_a_self_contained_program_step() {
    let (stl_path, stl_s) = temp_file("wright_import_source.stl");
    let (doc_path, doc_s) = temp_file("wright_import_replay.wcad");
    let (doc2_path, doc2_s) = temp_file("wright_import_replay_again.wcad");
    let mesh = geo::box_mesh([10.0, 20.0, 30.0]);
    let (bytes, _) = stl::stl_bytes(&[(mesh, mat4::identity())]);
    std::fs::write(&stl_path, bytes).unwrap();

    let mut e = engine();
    match e
        .execute(Command::ImportMesh {
            doc: 1,
            path: stl_s.clone(),
            name: None,
            scale: None,
            format: None,
            smooth_angle_deg: None,
            color: None,
        })
        .unwrap()
    {
        CommandResult::MeshImported {
            entity, name, format, triangles, vertices, dropped, ..
        } => {
            assert_eq!(entity, 1);
            assert_eq!(name, "wright_import_source");
            assert_eq!(format, wright_protocol::MeshFormat::Stl);
            assert_eq!(triangles, 12);
            assert_eq!(vertices, 8);
            assert_eq!(dropped, 0);
        },
        r => panic!("unexpected result {r:?}"),
    }

    let bbox = match e.execute(Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { entities, .. } => entities[0].world_bbox,
        r => panic!("unexpected result {r:?}"),
    };
    assert_eq!(bbox.min, [-5.0, -10.0, -15.0]);
    assert_eq!(bbox.max, [5.0, 10.0, 15.0]);

    match e.execute(Command::Validate { doc: 1, entities: None, min_wall_mm: None, overhang_angle_deg: None, layer_height_mm: None, min_feature_mm: None, bridge_angle_deg: None }).unwrap() {
        CommandResult::Validated { ok, solids, .. } => {
            assert!(ok, "welded STL box must validate: {solids:?}");
        },
        r => panic!("unexpected result {r:?}"),
    }

    // The program stores the baked triangles, not a file reference.
    match e.execute(Command::GetProgram { doc: 1 }).unwrap() {
        CommandResult::Program { program, .. } => {
            assert_eq!(program.len(), 1);
            assert!(matches!(program[0], Command::AddMesh { .. }), "got {program:?}");
        },
        r => panic!("unexpected result {r:?}"),
    }

    // Imported meshes take part in the incremental-rebuild cache too: a
    // knob turn replays the program but reuses the welded mesh.
    e.execute(Command::SetParameter {
        doc: 1,
        name: "unused".into(),
        value: num(1.0),
        description: None,
                min: None,
        max: None,
        step: None,
        unit: None,
        derived: false,
    })
    .unwrap();
    match e
        .execute(Command::SetParameter {
            doc: 1,
            name: "unused".into(),
            value: num(2.0),
            description: None,
                        min: None,
            max: None,
            step: None,
            unit: None,
            derived: false,
        })
        .unwrap()
    {
        CommandResult::ParameterSet { rebuilt, reused, .. } => {
            assert_eq!(rebuilt, 0, "the import is not downstream of a knob");
            assert_eq!(reused, 1, "the imported mesh came from the cache");
        },
        r => panic!("unexpected result {r:?}"),
    }

    // Undo/redo treat the import like any other modeling step. Two knob
    // turns sit on top of it, so rewind three checkpoints.
    for _ in 0..3 {
        e.execute(Command::Undo { doc: 1 }).unwrap();
    }
    match e.execute(Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { entities, .. } => assert!(entities.is_empty()),
        r => panic!("unexpected result {r:?}"),
    }
    for _ in 0..3 {
        e.execute(Command::Redo { doc: 1 }).unwrap();
    }

    let before = scene_meshes(&e);
    e.execute(Command::SaveDocument { doc: 1, path: doc_s.clone(), source: None }).unwrap();
    // The .wcad must not need the STL: delete it before opening.
    std::fs::remove_file(&stl_path).unwrap();
    let mut b = Engine::new();
    b.execute(Command::OpenDocument { path: doc_s.clone(), name: None }).unwrap();
    assert_eq!(scene_sig(&e), scene_sig(&b));
    assert_same_meshes(&before, &scene_meshes(&b));
    b.execute(Command::SaveDocument { doc: 1, path: doc2_s.clone(), source: None }).unwrap();
    assert_eq!(
        std::fs::read(&doc_path).unwrap(),
        std::fs::read(&doc2_path).unwrap(),
        "imported triangles must serialize byte-stably"
    );
    let _ = std::fs::remove_file(doc_path);
    let _ = std::fs::remove_file(doc2_path);
}

#[test]
fn concave_obj_prism_imports_exports_and_validates() {
    let poly = [
        (0.0, 0.0),
        (3.0, 0.0),
        (3.0, 3.0),
        (2.0, 3.0),
        (2.0, 1.0),
        (1.0, 1.0),
        (1.0, 3.0),
        (0.0, 3.0),
    ];
    let mut obj = String::from("o u_prism\n");
    for z in [0.0, 1.0] {
        for (x, y) in poly {
            obj.push_str(&format!("v {x} {y} {z}\n"));
        }
    }
    // Bottom cap reversed, top cap CCW, then outward side quads.
    obj.push_str("f 8 7 6 5 4 3 2 1\n");
    obj.push_str("f 9 10 11 12 13 14 15 16\n");
    for i in 0..8 {
        let j = (i + 1) % 8;
        obj.push_str(&format!("f {} {} {} {}\n", i + 1, j + 1, 9 + j, 9 + i));
    }

    let (obj_path, obj_s) = temp_file("wright_concave_u_prism.obj");
    let (stl_path, stl_s) = temp_file("wright_concave_u_prism.stl");
    std::fs::write(&obj_path, obj).unwrap();

    let mut e = engine();
    e.execute(Command::ImportMesh {
        doc: 1,
        path: obj_s,
        name: None,
        scale: None,
        format: None,
        smooth_angle_deg: None,
        color: None,
    })
    .unwrap();

    let meshes = scene_meshes(&e);
    let mut area = 0.0f64;
    for (_, mesh) in &meshes {
        for tri in mesh.indices.chunks_exact(3) {
            let a = mesh.positions[tri[0] as usize];
            let b = mesh.positions[tri[1] as usize];
            let c = mesh.positions[tri[2] as usize];
            let ab = [b[0] as f64 - a[0] as f64, b[1] as f64 - a[1] as f64, b[2] as f64 - a[2] as f64];
            let ac = [c[0] as f64 - a[0] as f64, c[1] as f64 - a[1] as f64, c[2] as f64 - a[2] as f64];
            let n = [
                ab[1] * ac[2] - ab[2] * ac[1],
                ab[2] * ac[0] - ab[0] * ac[2],
                ab[0] * ac[1] - ab[1] * ac[0],
            ];
            area += 0.5 * (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
        }
    }
    assert!((area - 30.0).abs() < 1e-4, "expected surface area 30, got {area}");

    match e.execute(Command::ExportStl { doc: 1, path: stl_s, entities: None, config: None }).unwrap() {
        CommandResult::StlExported { tris, .. } => assert_eq!(tris, 28),
        r => panic!("unexpected result {r:?}"),
    }
    assert!(std::fs::metadata(&stl_path).unwrap().len() > 0);

    match e
        .execute(Command::Validate {
            doc: 1,
            entities: None,
            min_wall_mm: None,
            overhang_angle_deg: None,
            layer_height_mm: None,
            min_feature_mm: None,
            bridge_angle_deg: None,
        })
        .unwrap()
    {
        CommandResult::Validated { ok, solids, warnings, .. } => {
            assert!(ok, "concave OBJ prism must validate: {warnings:?}");
            let s = &solids[0];
            assert!(s.watertight);
            assert_eq!(s.open_edges, 0);
            assert_eq!(s.non_manifold_edges, 0);
            assert_eq!(s.self_intersections, 0);
            assert!((s.volume - 7.0).abs() < 1e-5, "volume {}", s.volume);
        },
        r => panic!("unexpected result {r:?}"),
    }

    let _ = std::fs::remove_file(obj_path);
    let _ = std::fs::remove_file(stl_path);
}

#[test]
fn imported_mesh_participates_in_booleans_and_transforms() {
    let (stl_path, stl_s) = temp_file("wright_import_editable.stl");
    let mesh = geo::box_mesh([20.0, 20.0, 10.0]);
    let (bytes, _) = stl::stl_bytes(&[(mesh, mat4::identity())]);
    std::fs::write(&stl_path, bytes).unwrap();

    let mut e = engine();
    e.execute(Command::ImportMesh {
        doc: 1,
        path: stl_s.clone(),
        name: Some("imported base".into()),
        scale: None,
        format: None,
        smooth_angle_deg: None,
        color: None,
    })
    .unwrap();
    e.execute(Command::AddCylinder {
        doc: 1,
        name: "cutter".into(),
        center: [num(0.0), num(0.0), num(0.0)],
        radius: num(3.0),
        height: num(40.0),
        segments: Some(32),
        color: None,
    })
    .unwrap();
    match e.execute(Command::Boolean {
        doc: 1,
        op: BooleanOp::Difference,
        entities: vec![1, 2],
        name: None,
        color: None,
    }) {
        Ok(CommandResult::EntityCreated { entity, mesh, .. }) => {
            assert_eq!(entity, 3);
            assert!(!mesh.indices.is_empty());
        },
        other => panic!("boolean on an imported mesh failed: {other:?}"),
    }
    match e.execute(Command::Validate { doc: 1, entities: Some(vec![3]), min_wall_mm: None, overhang_angle_deg: None, layer_height_mm: None, min_feature_mm: None, bridge_angle_deg: None }).unwrap() {
        CommandResult::Validated { ok, .. } => assert!(ok, "boolean result must stay printable"),
        r => panic!("unexpected result {r:?}"),
    }
    e.execute(Command::Transform {
        doc: 1,
        entity: 3,
        translation: Some([num(5.0), num(0.0), num(0.0)]),
        rotation_deg: Some([num(0.0), num(0.0), num(45.0)]),
        scale: None,
        compose: false,
    pivot: None,
    })
    .unwrap();
    let _ = std::fs::remove_file(stl_path);
}

#[test]
fn fuse_mesh_merges_overlapping_solids_and_replays() {
    let mut e = engine();
    let base = add_box(&mut e, [0.0, 0.0, 5.0], [10.0; 3]);
    let other = add_box(&mut e, [5.0, 0.0, 5.0], [10.0; 3]);

    let fused = match e
        .execute(Command::FuseMesh {
            doc: 1,
            entities: vec![base, other],
            name: Some("body".into()),
            color: None,
        })
        .unwrap()
    {
        CommandResult::MeshFused {
            entity,
            shells_before,
            shells,
            single_shell,
            volume,
            ..
        } => {
            assert_eq!(entity, 3);
            assert_eq!(shells_before, 2);
            assert_eq!(shells, 1);
            assert!(single_shell);
            assert!((volume - 1500.0).abs() < 1e-6, "{volume}");
            entity
        },
        r => panic!("unexpected result {r:?}"),
    };

    match e
        .execute(Command::Validate {
            doc: 1,
            entities: Some(vec![fused]),
            min_wall_mm: None,
            overhang_angle_deg: None,
            layer_height_mm: None,
            min_feature_mm: None,
            bridge_angle_deg: None,
        })
        .unwrap()
    {
        CommandResult::Validated { ok, solids, .. } => {
            assert!(ok, "{solids:?}");
            assert!(solids[0].watertight, "{solids:?}");
            assert_eq!(solids[0].self_intersections, 0, "{solids:?}");
            assert!((solids[0].volume - 1500.0).abs() < 1e-6, "{solids:?}");
        },
        r => panic!("unexpected result {r:?}"),
    }

    // The fuse is a program step: save/open must replay the same scene.
    let before = scene_meshes(&e);
    let (_, wcad_s) = temp_file("wright_fuse.wcad");
    e.execute(Command::SaveDocument { doc: 1, path: wcad_s.clone(), source: None }).unwrap();
    let mut b = Engine::new();
    b.execute(Command::OpenDocument { path: wcad_s, name: None }).unwrap();
    assert_same_meshes(&before, &scene_meshes(&b));
}

#[test]
fn fuse_mesh_rebuilds_multiple_shells_inside_one_entity() {
    let mut e = engine();
    let a = geo::box_mesh([10.0; 3]);
    let mut b = geo::box_mesh([10.0; 3]);
    for p in &mut b.positions {
        p[0] += 5.0;
    }
    let mut positions = a.positions.clone();
    positions.extend_from_slice(&b.positions);
    let base = a.positions.len() as u32;
    let mut indices = a.indices.clone();
    indices.extend(b.indices.iter().map(|&i| i + base));
    let imported = match e
        .execute(Command::AddMesh {
            doc: 1,
            name: "overlapping shells".into(),
            positions,
            indices,
            smooth_angle_deg: None,
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };

    match e
        .execute(Command::FuseMesh {
            doc: 1,
            entities: vec![imported],
            name: None,
            color: None,
        })
        .unwrap()
    {
        CommandResult::MeshFused { shells_before, shells, single_shell, volume, .. } => {
            assert_eq!(shells_before, 2);
            assert_eq!(shells, 1);
            assert!(single_shell);
            assert!((volume - 1500.0).abs() < 1e-6, "{volume}");
        },
        r => panic!("unexpected result {r:?}"),
    }
}

#[test]
fn fuse_mesh_keeps_a_correctly_wound_cavity() {
    let mut e = engine();
    let outer = geo::box_mesh([10.0; 3]);
    let mut inner = geo::box_mesh([4.0; 3]);
    for t in inner.indices.chunks_exact_mut(3) {
        t.swap(1, 2);
    }
    let mut positions = outer.positions.clone();
    positions.extend_from_slice(&inner.positions);
    let base = outer.positions.len() as u32;
    let mut indices = outer.indices.clone();
    indices.extend(inner.indices.iter().map(|&i| i + base));
    let hollow = match e
        .execute(Command::AddMesh {
            doc: 1,
            name: "hollow".into(),
            positions,
            indices,
            smooth_angle_deg: None,
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    match e
        .execute(Command::FuseMesh {
            doc: 1,
            entities: vec![hollow],
            name: None,
            color: None,
        })
        .unwrap()
    {
        CommandResult::MeshFused { volume, .. } => {
            assert!((volume - 936.0).abs() < 1e-6, "cavity was filled: {volume}");
        },
        r => panic!("unexpected result {r:?}"),
    }
}

#[test]
fn fuse_mesh_rejects_an_open_mesh_with_a_repair_hint() {
    let mut e = engine();
    let full = geo::box_mesh([10.0; 3]);
    let mut indices = full.indices.clone();
    indices.drain(0..3);
    let broken = match e
        .execute(Command::AddMesh {
            doc: 1,
            name: "open".into(),
            positions: full.positions,
            indices,
            smooth_angle_deg: None,
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    let err = e
        .execute(Command::FuseMesh {
            doc: 1,
            entities: vec![broken],
            name: None,
            color: None,
        })
        .unwrap_err()
        .to_string();
    assert!(err.contains("repair_mesh"), "{err}");
}

#[test]
fn import_mesh_applies_scale_and_rejects_bad_meshes() {
    let (stl_path, stl_s) = temp_file("wright_import_scale.stl");
    let mesh = geo::box_mesh([10.0, 10.0, 10.0]);
    let (bytes, _) = stl::stl_bytes(&[(mesh, mat4::identity())]);
    std::fs::write(&stl_path, bytes).unwrap();

    let mut e = engine();
    e.execute(Command::ImportMesh {
        doc: 1,
        path: stl_s.clone(),
        name: Some("scaled".into()),
        scale: Some(2.5),
        format: None,
        smooth_angle_deg: None,
        color: None,
    })
    .unwrap();
    match e.execute(Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { entities, .. } => {
            assert_eq!(entities[0].name, "scaled");
            assert_eq!(entities[0].world_bbox.min, [-12.5, -12.5, -12.5]);
            assert_eq!(entities[0].world_bbox.max, [12.5, 12.5, 12.5]);
        },
        r => panic!("unexpected result {r:?}"),
    }
    // An offset source keeps its world position but is baked around its
    // own center, so later rotations pivot on the part.
    let (offset_path, offset_s) = temp_file("wright_import_offset.stl");
    let offset = mat4::compose([100.0, 20.0, 5.0], [0.0; 3], [1.0; 3]);
    let (bytes, _) = stl::stl_bytes(&[(geo::box_mesh([10.0, 10.0, 10.0]), offset)]);
    std::fs::write(&offset_path, bytes).unwrap();
    e.execute(Command::ImportMesh {
        doc: 1,
        path: offset_s.clone(),
        name: Some("offset".into()),
        scale: None,
        format: None,
        smooth_angle_deg: None,
        color: None,
    })
    .unwrap();
    match e.execute(Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { entities, .. } => {
            let ent = entities.iter().find(|x| x.name == "offset").unwrap();
            assert_eq!(ent.translation, [100.0, 20.0, 5.0]);
            assert_eq!(ent.world_bbox.min, [95.0, 15.0, 0.0]);
            assert_eq!(ent.world_bbox.max, [105.0, 25.0, 10.0]);
            let lo = ent.mesh.as_ref().unwrap().positions.iter().fold([f32::MAX; 3], |mut lo, p| {
                for i in 0..3 {
                    lo[i] = lo[i].min(p[i]);
                }
                lo
            });
            assert_eq!(lo, [-5.0, -5.0, -5.0], "mesh is baked around its center");
        },
        r => panic!("unexpected result {r:?}"),
    }
    let _ = std::fs::remove_file(offset_path);

    let err = e
        .execute(Command::AddMesh {
            doc: 1,
            name: "bad".into(),
            positions: vec![[0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
            indices: vec![0, 1, 9],
            smooth_angle_deg: None,
            color: None,
        })
        .unwrap_err()
        .to_string();
    assert!(err.contains("out of range"), "{err}");
    let _ = std::fs::remove_file(stl_path);
}

#[test]
fn faces_and_edges_enumerate_a_box() {
    let mut e = engine();
    let id = add_box(&mut e, [0.0; 3], [10.0; 3]);

    let faces = match e.execute(Command::Faces { doc: 1, entity: id }).unwrap() {
        CommandResult::FacesResolved { name, faces, .. } => {
            assert_eq!(name, "box");
            faces
        },
        r => panic!("unexpected result {r:?}"),
    };
    assert_eq!(faces.len(), 6);
    assert!(faces.iter().all(|f| f.kind == "planar" && f.tris == 2));
    assert!(faces.iter().all(|f| (f.area - 100.0).abs() < 1e-5));
    assert!(faces.iter().all(|f| f.edges.len() == 4));
    assert!(faces.iter().all(|f| f.selector.entity == id));

    let edges = match e
        .execute(Command::Edges { doc: 1, entity: id, min_angle_deg: None })
        .unwrap()
    {
        CommandResult::EdgesResolved { edges, min_angle_deg, .. } => {
            assert_eq!(min_angle_deg, 30.0);
            edges
        },
        r => panic!("unexpected result {r:?}"),
    };
    assert_eq!(edges.len(), 12);
    assert!(edges.iter().all(|x| x.kind == "line" && x.segments == 1));
    assert!(edges.iter().all(|x| x.faces.len() == 2));
    assert!(edges.iter().all(|x| x.direction.is_some_and(|d| {
        (d.iter().map(|v| v * v).sum::<f64>() - 1.0).abs() < 1e-9
    })));
}

#[test]
fn a_ready_made_curve_selector_binds_exactly_one_rim() {
    let mut e = engine();
    let id = match e
        .execute(Command::AddCylinder {
            doc: 1,
            name: "post".into(),
            center: [num(0.0), num(0.0), num(4.0)],
            radius: num(5.0),
            height: num(8.0),
            segments: Some(24),
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    let curves = match e.execute(Command::Edges { doc: 1, entity: id, min_angle_deg: None }).unwrap() {
        CommandResult::EdgesResolved { edges, .. } => edges
            .into_iter()
            .filter(|edge| edge.kind == "curve")
            .collect::<Vec<_>>(),
        r => panic!("unexpected result {r:?}"),
    };
    assert_eq!(curves.len(), 2, "one curve per cap rim");
    let rim = &curves[0];
    assert_eq!(
        rim.selector.fingerprint.as_deref(),
        Some(rim.fingerprint.as_str()),
        "ready-made selectors bind the logical edge by identity"
    );

    let result = e
        .execute(Command::Fillet {
            doc: 1,
            entity: id,
            radius: num(0.4),
            radius_end: None,
            extent: None,
            edges: Some(rim.selector.clone()),
            min_angle_deg: None,
            segments: None,
            dry_run: false,
        })
        .unwrap();
    match result {
        CommandResult::EntityModified { edges, reference, warnings, .. } => {
            assert_eq!(edges, rim.segments as u32, "only that rim's facets");
            let report = reference.expect("fillet reports its reference");
            assert_eq!(report.matched, 1);
            assert!(!report.ambiguous);
            assert!(warnings.is_empty(), "a ready-made selector is never broad: {warnings:?}");
        },
        r => panic!("unexpected result {r:?}"),
    }
}

#[test]
fn a_fillet_binds_its_selector_and_reports_movement_not_drift() {
    let mut e = engine();
    e.execute(Command::SetParameter {
        doc: 1,
        name: "side".into(),
        value: num(10.0),
        description: None,
                min: None,
        max: None,
        step: None,
        unit: None,
        derived: false,
    })
    .unwrap();
    let id = match e
        .execute(Command::AddBox {
            doc: 1,
            name: "block".into(),
            center: [num(0.0), num(0.0), num(0.0)],
            size: [Scalar::Expression("side".into()), num(10.0), num(10.0)],
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    let vertical = match e
        .execute(Command::Edges { doc: 1, entity: id, min_angle_deg: None })
        .unwrap()
    {
        CommandResult::EdgesResolved { edges, .. } => edges
            .into_iter()
            .find(|edge| edge.direction.is_some_and(|d| d[2].abs() > 0.9))
            .expect("a box has vertical edges"),
        r => panic!("unexpected result {r:?}"),
    };

    let first = e
        .execute(Command::Fillet {
            doc: 1,
            entity: id,
            radius: num(1.0),
            radius_end: None,
            extent: None,
            edges: Some(vertical.selector.clone()),
            min_angle_deg: None, segments: None, dry_run: false})
        .unwrap();
    let reference = match first {
        CommandResult::EntityModified { reference, .. } => {
            reference.expect("fillet reports its reference")
        },
        r => panic!("unexpected result {r:?}"),
    };
    assert_eq!(reference.matched, 1);
    assert!(!reference.ambiguous);
    assert!(reference.drift.is_none());
    assert!(reference.fingerprint.is_some());

    // The binding is stored in the program, not just the live result.
    let doc = e.doc_for_test(1);
    let step = doc
        .state.program
        .iter()
        .position(|c| matches!(c, Command::Fillet { .. }))
        .unwrap();
    match &doc.state.program[step] {
        Command::Fillet { edges: Some(filter), .. } => {
            assert!(filter.expect.is_some(), "the live command binds");},
        other => panic!("unexpected program step {other:?}"),
    }

    let ok = match e.execute(Command::Validate { doc: 1, entities: None, min_wall_mm: None, overhang_angle_deg: None, layer_height_mm: None, min_feature_mm: None, bridge_angle_deg: None }).unwrap() {
        CommandResult::Validated { references, .. } => references,
        r => panic!("unexpected result {r:?}"),
    };
    let fillet = ok.iter().find(|r| r.method == "fillet").expect("fillet reference");
    assert_eq!(fillet.status, "ok", "{fillet:?}");

    // Resizing keeps the same logical edge; it moved, but did not drift.
    e.execute(Command::SetParameter {
        doc: 1,
        name: "side".into(),
        value: num(11.0),
        description: None,
                min: None,
        max: None,
        step: None,
        unit: None,
        derived: false,
    })
    .unwrap();
    let moved = match e.execute(Command::Validate { doc: 1, entities: None, min_wall_mm: None, overhang_angle_deg: None, layer_height_mm: None, min_feature_mm: None, bridge_angle_deg: None }).unwrap() {
        CommandResult::Validated { references, .. } => references,
        r => panic!("unexpected result {r:?}"),
    };
    let fillet = moved.iter().find(|r| r.method == "fillet").expect("fillet reference");
    assert_eq!(fillet.status, "moved", "{fillet:?}");
    assert!(fillet.expected.is_some(), "the original expectation is kept");
}

#[test]
fn a_stale_selector_expectation_is_reported_as_drift() {
    let mut e = engine();
    let id = add_box(&mut e, [0.0; 3], [10.0; 3]);
    let edge = match e
        .execute(Command::Edges { doc: 1, entity: id, min_angle_deg: None })
        .unwrap()
    {
        CommandResult::EdgesResolved { edges, .. } => edges[0].selector.clone(),
        r => panic!("unexpected result {r:?}"),
    };
    e.execute(Command::Fillet {
        doc: 1,
        entity: id,
        radius: num(1.0),
            radius_end: None,
            extent: None,
        edges: Some(edge),
        min_angle_deg: None, segments: None, dry_run: false})
    .unwrap();

    // Simulate a document whose recorded binding no longer describes the
    // geometry: change the expectation, then replay.
    {
        let d = e.doc_mut(1).unwrap();
        let step = d.state.program.iter().position(|c| matches!(c, Command::Fillet { .. })).unwrap();
        if let Command::Fillet { edges: Some(filter), .. } = &mut d.state.program[step] {
            filter.expect.as_mut().unwrap().fingerprint = "0".repeat(16);}
        d.replay().unwrap();
    }
    let checks = match e.execute(Command::Validate { doc: 1, entities: None, min_wall_mm: None, overhang_angle_deg: None, layer_height_mm: None, min_feature_mm: None, bridge_angle_deg: None }).unwrap() {
        CommandResult::Validated { references, .. } => references,
        r => panic!("unexpected result {r:?}"),
    };
    let fillet = checks.iter().find(|r| r.method == "fillet").expect("fillet reference");
    assert_eq!(fillet.status, "drift", "{fillet:?}");
    assert!(fillet.expected.as_deref() == Some("0000000000000000"), "{fillet:?}");
    assert!(fillet.message.as_deref().unwrap_or_default().contains("now binds to"));
}

#[test]
fn diff_scene_names_a_selector_that_binds_differently() {
    let mut e = engine();
    let mut build = |doc: DocId, center: [f64; 3]| {
        e.execute(Command::CreateDocument { name: format!("doc{doc}"), doc: Some(doc), units: None }).unwrap();
        let id = match e
            .execute(Command::AddBox {
                doc,
                name: "block".into(),
                center: [num(center[0]), num(center[1]), num(center[2])],
                size: [num(10.0), num(10.0), num(10.0)],
                color: None,
            })
            .unwrap()
        {
            CommandResult::EntityCreated { entity, .. } => entity,
            r => panic!("unexpected result {r:?}"),
        };
        let selector = EdgeFilter {
            direction: Some([0.0, 0.0, 1.0]),
            near: Some([5.0, 5.0, 0.0]),
            near_radius: Some(2.5),
            ..Default::default()
        };
        e.execute(Command::Fillet {
            doc,
            entity: id,
            radius: num(1.0),
            radius_end: None,
            extent: None,
            edges: Some(selector),
            min_angle_deg: None, segments: None, dry_run: false})
        .unwrap();
    };
    build(2, [0.0, 0.0, 0.0]);
    build(3, [10.0, 10.0, 0.0]);

    match e.execute(Command::DiffScene { doc: 2, against: Some(3), path: None }).unwrap() {
        CommandResult::SceneDiff(report) => {
            assert!(report.changed);
            assert_eq!(report.references.len(), 1, "{:?}", report.references);
            let change = &report.references[0];
            assert_eq!(change.method, "fillet");
            assert_eq!(change.matched_from, 1);
            assert_eq!(change.matched_to, 1);
            assert_ne!(change.from_fingerprint, change.to_fingerprint);
        },
        r => panic!("unexpected result {r:?}"),
    }
}

#[test]
fn hole_mirror_and_face_sketch_report_references() {
    let mut e = engine();
    let id = add_box(&mut e, [0.0; 3], [10.0; 3]);

    let hole = e
        .execute(Command::Hole {
            doc: 1,
            entity: id,
            center: [num(0.0), num(0.0), num(5.0)],
            normal: [0.0, 0.0, 1.0],
            diameter: num(4.0),
            depth: None,
            counterbore_diameter: None,
            counterbore_depth: None,
            countersink_angle_deg: None,
            segments: None,
            face: None,
        through: false,
        countersink_diameter: None,
        })
        .unwrap();
    match hole {
        CommandResult::EntityReshaped { reference, .. } => {
            let report = reference.expect("hole reports its entry face");
            assert!(report.matched >= 1);
            assert!(report.fingerprint.is_some());
            assert!(report.chosen.is_some());
        },
        r => panic!("unexpected result {r:?}"),
    }

    let mirrored = e
        .execute(Command::Mirror {
            doc: 1,
            entities: vec![id],
            plane: MirrorPlane::Custom {
                origin: [num(20.0), num(0.0), num(0.0)],
                normal: [num(1.0), num(0.0), num(0.0)],
            },
            name: None,
            color: None,
        })
        .unwrap();
    match mirrored {
        CommandResult::EntitiesCreated { reference, .. } => {
            let report = reference.expect("mirror reports its plane");
            assert_eq!(report.matched, 1);
            assert!(report.descriptors[0].contains("mirror plane"));
        },
        r => panic!("unexpected result {r:?}"),
    }

    let sketch = e
        .execute(Command::AddSketch {
            doc: 1,
            name: "top".into(),
            plane: Some(SketchPlane::Face {
                entity: id,
                near: None,
                normal: Some([num(0.0), num(0.0), num(1.0)]),
                angle_tol_deg: None,
                expect: None,
            }),
        })
        .unwrap();
    match sketch {
        CommandResult::EntityCreated { reference, .. } => {
            let report = reference.expect("face sketch reports its plane");
            assert!(report.chosen.is_some());
            assert!(report.fingerprint.is_some());
        },
        r => panic!("unexpected result {r:?}"),
    }
    let checks = match e.execute(Command::Validate { doc: 1, entities: None, min_wall_mm: None, overhang_angle_deg: None, layer_height_mm: None, min_feature_mm: None, bridge_angle_deg: None }).unwrap() {
        CommandResult::Validated { references, .. } => references,
        r => panic!("unexpected result {r:?}"),
    };
    assert!(checks.iter().any(|c| c.method == "add_sketch" && c.status == "ok"), "{checks:?}");
    assert!(checks.iter().any(|c| c.method == "hole"), "{checks:?}");
}

#[test]
fn hole_entry_face_is_unambiguous_on_coplanar_union_faces() {
    let mut e = engine();
    let base = add_box(&mut e, [0.0; 3], [20.0, 10.0, 10.0]);
    let ear_left = add_box(&mut e, [-6.0, 6.0, 0.0], [4.0, 2.0, 4.0]);
    let ear_right = add_box(&mut e, [6.0, 6.0, 0.0], [4.0, 2.0, 4.0]);
    let body = match e
        .execute(Command::Boolean {
            doc: 1,
            op: BooleanOp::Union,
            entities: vec![base, ear_left, ear_right],
            name: Some("eared".into()),
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    let faces = match e
        .execute(Command::Faces { doc: 1, entity: body })
        .unwrap()
    {
        CommandResult::FacesResolved { faces, .. } => faces,
        r => panic!("unexpected result {r:?}"),
    };
    let ear_faces: Vec<_> = faces
        .iter()
        .filter(|f| f.normal[1] > 0.99 && f.center[1] > 6.5)
        .collect();
    assert_eq!(ear_faces.len(), 2, "two coplanar +Y ear faces: {faces:?}");
    let right = ear_faces
        .iter()
        .copied()
        .max_by(|a, b| a.center[0].total_cmp(&b.center[0]))
        .expect("right patch")
        .clone();

    // The left hole finds its entry face automatically from the center point.
    let left_report = match e
        .execute(Command::Hole {
            doc: 1,
            entity: body,
            center: [num(-6.0), num(7.0), num(0.0)],
            normal: [0.0, 1.0, 0.0],
            diameter: num(1.2),
            depth: None,
            counterbore_diameter: None,
            counterbore_depth: None,
            countersink_angle_deg: None,
            segments: None,
            face: None,
        through: false,
        countersink_diameter: None,
        })
        .unwrap()
    {
        CommandResult::EntityReshaped { reference, .. } => {
            reference.expect("hole reports its entry face")
        },
        r => panic!("unexpected result {r:?}"),
    };
    assert_eq!(left_report.matched, 1, "{left_report:?}");
    assert!(!left_report.ambiguous, "{left_report:?}");
    assert!(left_report.fingerprint.is_some());
    assert!(left_report.descriptors[0].contains("normal +Y"), "{left_report:?}");

    // The right hole takes the explicit face selector from `faces` even
    // though its center point sits on the same +Y plane.
    let right_report = match e
        .execute(Command::Hole {
            doc: 1,
            entity: body,
            center: [num(6.0), num(7.0), num(0.0)],
            normal: [0.0, 1.0, 0.0],
            diameter: num(1.2),
            depth: None,
            counterbore_diameter: None,
            counterbore_depth: None,
            countersink_angle_deg: None,
            segments: None,
            face: Some(right.selector),
        through: false,
        countersink_diameter: None,
        })
        .unwrap()
    {
        CommandResult::EntityReshaped { reference, .. } => {
            reference.expect("hole reports its entry face")
        },
        r => panic!("unexpected result {r:?}"),
    };
    assert_eq!(right_report.matched, 1, "{right_report:?}");
    assert!(!right_report.ambiguous, "{right_report:?}");
    assert_eq!(right_report.fingerprint.as_deref(), Some(right.fingerprint.as_str()));

    let checks = match e
        .execute(Command::Validate {
            doc: 1,
            entities: None,
            min_wall_mm: None,
            overhang_angle_deg: None,
            layer_height_mm: None,
            min_feature_mm: None,
            bridge_angle_deg: None,
        })
        .unwrap()
    {
        CommandResult::Validated { references, .. } => references,
        r => panic!("unexpected result {r:?}"),
    };
    let holes: Vec<_> = checks.iter().filter(|c| c.method == "hole").collect();
    assert_eq!(holes.len(), 2, "{checks:?}");
    for hole in holes {
        assert_eq!(hole.status, "ok", "{hole:?}");
        assert_eq!(hole.matched, 1, "{hole:?}");
        assert!(!hole.ambiguous, "{hole:?}");
    }

    // A face selector must name the solid the hole targets.
    let other = add_box(&mut e, [50.0, 0.0, 0.0], [10.0; 3]);
    let err = e
        .execute(Command::Hole {
            doc: 1,
            entity: body,
            center: [num(6.0), num(7.0), num(0.0)],
            normal: [0.0, 1.0, 0.0],
            diameter: num(1.0),
            depth: None,
            counterbore_diameter: None,
            counterbore_depth: None,
            countersink_angle_deg: None,
            segments: None,
            face: Some(FaceSelector { entity: other, normal: right.normal, near: right.center }),
        through: false,
        countersink_diameter: None,
        })
        .unwrap_err();
    assert!(err.to_string().contains("face selector names entity"), "{err}");
}

#[test]
fn hole_ambiguous_entry_face_warns_immediately_like_validate() {
    let mut e = engine();
    let base = add_box(&mut e, [0.0; 3], [20.0, 10.0, 10.0]);
    let ear_left = add_box(&mut e, [-6.0, 6.0, 0.0], [4.0, 2.0, 4.0]);
    let ear_right = add_box(&mut e, [6.0, 6.0, 0.0], [4.0, 2.0, 4.0]);
    let body = match e
        .execute(Command::Boolean {
            doc: 1,
            op: BooleanOp::Union,
            entities: vec![base, ear_left, ear_right],
            name: Some("eared".into()),
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    // Both ear +Y patches lie on y=7; this point is in the gap between them,
    // so neither patch contains it and both remain candidates.
    let result = e
        .execute(Command::Hole {
            doc: 1,
            entity: body,
            center: [num(0.0), num(7.0), num(0.0)],
            normal: [0.0, 1.0, 0.0],
            diameter: num(1.0),
            depth: None,
            counterbore_diameter: None,
            counterbore_depth: None,
            countersink_angle_deg: None,
            segments: None,
            face: None,
        through: false,
        countersink_diameter: None,
        })
        .unwrap();
    let first_descriptor = match result {
        CommandResult::EntityReshaped { reference, warnings, .. } => {
            let report = reference.expect("hole reports its entry face");
            assert_eq!(report.matched, 2, "{report:?}");
            assert!(report.ambiguous, "{report:?}");
            assert_eq!(warnings.len(), 1, "{warnings:?}");
            let warning = &warnings[0];
            assert!(warning.contains("ambiguous"), "{warning}");
            assert!(warning.contains("2 face group"), "{warning}");
            assert!(
                warning.contains(&report.descriptors[0]),
                "warning should name the first matched face: {warning}"
            );
            report.descriptors[0].clone()
        },
        r => panic!("unexpected result {r:?}"),
    };

    let checks = match e
        .execute(Command::Validate {
            doc: 1,
            entities: None,
            min_wall_mm: None,
            overhang_angle_deg: None,
            layer_height_mm: None,
            min_feature_mm: None,
            bridge_angle_deg: None,
        })
        .unwrap()
    {
        CommandResult::Validated { references, .. } => references,
        r => panic!("unexpected result {r:?}"),
    };
    let hole = checks
        .iter()
        .find(|c| c.method == "hole")
        .expect("validate reports the hole reference");
    assert_eq!(hole.status, "ambiguous", "{hole:?}");
    assert_eq!(hole.matched, 2, "{hole:?}");
    assert_eq!(hole.actual_descriptor.as_deref(), Some(first_descriptor.as_str()));
}

#[test]
fn reference_bindings_survive_save_and_open() {
    let (p1, p1s) = temp_file("wright_refs_a.wcad");
    let (p2, p2s) = temp_file("wright_refs_b.wcad");

    let mut a = engine();
    let id = add_box(&mut a, [0.0; 3], [10.0; 3]);
    let edge = match a
        .execute(Command::Edges { doc: 1, entity: id, min_angle_deg: None })
        .unwrap()
    {
        CommandResult::EdgesResolved { edges, .. } => edges[0].selector.clone(),
        r => panic!("unexpected result {r:?}"),
    };
    a.execute(Command::Fillet {
        doc: 1,
        entity: id,
        radius: num(1.0),
            radius_end: None,
            extent: None,
        edges: Some(edge),
        min_angle_deg: None, segments: None, dry_run: false})
    .unwrap();
    a.execute(Command::SaveDocument { doc: 1, path: p1s.clone(), source: None }).unwrap();

    let mut b = Engine::new();
    b.execute(Command::OpenDocument { path: p1s.clone(), name: None }).unwrap();
    match b.execute(Command::Validate { doc: 1, entities: None, min_wall_mm: None, overhang_angle_deg: None, layer_height_mm: None, min_feature_mm: None, bridge_angle_deg: None }).unwrap() {
        CommandResult::Validated { references, .. } => {
            let fillet = references.iter().find(|r| r.method == "fillet").expect("reference");
            assert_eq!(fillet.status, "ok", "{fillet:?}");
        },
        r => panic!("unexpected result {r:?}"),
    }
    b.execute(Command::SaveDocument { doc: 1, path: p2s.clone(), source: None }).unwrap();
    assert_eq!(
        std::fs::read(&p1).unwrap(),
        std::fs::read(&p2).unwrap(),
        "a bound reference must save -> open -> save byte-identically"
    );

    let _ = std::fs::remove_file(&p1);
    let _ = std::fs::remove_file(&p2);
}

// --- program editing (M21) ----------------------------------------------

fn program_of(e: &mut Engine) -> (Vec<Command>, Vec<usize>) {
    match e.execute(Command::GetProgram { doc: 1 }).unwrap() {
        CommandResult::Program { program, suppressed, .. } => (program, suppressed),
        r => panic!("unexpected result {r:?}"),
    }
}

fn entity_ids(e: &mut Engine) -> Vec<EntityId> {
    match e.execute(Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { entities, .. } => entities.into_iter().map(|x| x.id).collect(),
        r => panic!("unexpected result {r:?}"),
    }
}

fn patch(e: &mut Engine, ops: Vec<ProgramOp>, dry_run: bool) -> CommandResult {
    e.execute(Command::PatchProgram { doc: 1, ops, dry_run }).unwrap()
}

fn insert_box(at: usize, name: &str, size: f64) -> ProgramOp {
    ProgramOp::Insert {
        at,
        command: Command::AddBox {
            doc: 1,
            name: name.into(),
            center: [num(50.0), num(0.0), num(0.0)],
            size: [num(size), num(size), num(size)],
            color: None,
        },
    }
}

#[test]
fn patch_dry_run_reports_the_id_shift_and_commits_cleanly() {
    let mut e = engine();
    let a = add_box(&mut e, [0.0; 3], [10.0; 3]);
    let b = match e
        .execute(Command::AddCylinder {
            doc: 1,
            name: "post".into(),
            center: vec3(0.0),
            radius: num(3.0),
            height: num(20.0),
            segments: Some(16),
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    let fused = union(&mut e, &[a, b]);
    assert_eq!((a, b, fused), (1, 2, 3));

    let (surviving, created, renumbered, diff, steps) =
        match patch(&mut e, vec![insert_box(0, "inserted", 2.0)], true) {
            CommandResult::ProgramPatched {
                surviving,
                created,
                renumbered,
                diff,
                steps,
                ..
            } => (surviving, created, renumbered, diff.expect("dry run diff"), steps),
            r => panic!("unexpected result {r:?}"),
        };
    assert_eq!(steps, 4);
    assert_eq!(surviving, 3);
    assert_eq!(created, vec![1]);
    assert_eq!(
        renumbered.iter().map(|c| (c.from, c.to)).collect::<Vec<_>>(),
        vec![(1, 2), (2, 3), (3, 4)]
    );
    assert!(diff.changed);
    assert_eq!((diff.commands_from, diff.commands_to), (3, 4));
    // The dry run changed nothing.
    assert_eq!(entity_ids(&mut e), vec![1, 2, 3]);
    assert_eq!(program_of(&mut e).0.len(), 3);

    // Commit: the boolean step must now address the old box and cylinder
    // under their new ids, not whatever id 1 happens to be.
    match patch(&mut e, vec![insert_box(0, "inserted", 2.0)], false) {
        CommandResult::ProgramPatched { dry_run: false, created, surviving: 3, .. } => {
            assert_eq!(created, vec![1]);
        },
        r => panic!("unexpected result {r:?}"),
    }
    let (program, suppressed) = program_of(&mut e);
    assert_eq!(program.len(), 4);
    assert!(suppressed.is_empty());
    match &program[3] {
        Command::Boolean { entities, .. } => assert_eq!(entities, &vec![2, 3]),
        other => panic!("step 3 should be the boolean, got {other:?}"),
    }
    assert_eq!(entity_ids(&mut e), vec![1, 2, 3, 4]);

    // One undo step puts the old program and ids back.
    e.execute(Command::Undo { doc: 1 }).unwrap();
    assert_eq!(entity_ids(&mut e), vec![1, 2, 3]);
    match &program_of(&mut e).0[2] {
        Command::Boolean { entities, .. } => assert_eq!(entities, &vec![1, 2]),
        other => panic!("step 2 should be the boolean, got {other:?}"),
    }
}

#[test]
fn patch_remove_and_replace_keep_or_reject_references() {
    let mut e = engine();
    let a = add_box(&mut e, [0.0; 3], [10.0; 3]);
    let b = add_box(&mut e, [20.0, 0.0, 0.0], [10.0; 3]);
    let fused = union(&mut e, &[a, b]);

    // Removing a source the boolean still uses must fail without
    // touching the document.
    let before = scene_sig(&e);
    let err = e
        .execute(Command::PatchProgram {
            doc: 1,
            ops: vec![ProgramOp::Remove { at: 0 }],
            dry_run: false,
        })
        .unwrap_err();
    assert!(err.to_string().contains("no longer creates"), "{err}");
    assert_eq!(scene_sig(&e), before);
    assert_eq!(program_of(&mut e).0.len(), 3);

    // Replacing a source keeps its identity, so the boolean and ids stay.
    let (surviving, removed, renumbered, diff) = match patch(
        &mut e,
        vec![ProgramOp::Replace {
            at: 0,
            command: Command::AddBox {
                doc: 1,
                name: "wider".into(),
                center: [num(0.0), num(0.0), num(0.0)],
                size: [num(16.0), num(10.0), num(10.0)],
                color: None,
            },
        }],
        false,
    ) {
        CommandResult::ProgramPatched { surviving, removed, renumbered, diff, .. } => {
            (surviving, removed, renumbered, diff)
        },
        r => panic!("unexpected result {r:?}"),
    };
    assert_eq!(surviving, 3);
    assert!(removed.is_empty() && renumbered.is_empty());
    assert!(diff.is_none(), "a commit has no dry-run diff");
    assert_eq!(entity_ids(&mut e), vec![1, 2, 3]);
    let _ = fused;
    match &program_of(&mut e).0[2] {
        Command::Boolean { entities, .. } => assert_eq!(entities, &vec![1, 2]),
        other => panic!("step 2 should be the boolean, got {other:?}"),
    }
    // Reordering steps still remaps their references.
    match patch(&mut e, vec![ProgramOp::Reorder { from: 0, to: 1 }], false) {
        CommandResult::ProgramPatched { surviving: 3, .. } => {},
        r => panic!("unexpected result {r:?}"),
    }
    let (program, _) = program_of(&mut e);
    match &program[2] {
        Command::Boolean { entities, .. } => assert_eq!(entities, &vec![2, 1]),
        other => panic!("step 2 should be the boolean, got {other:?}"),
    }
    assert_eq!(entity_ids(&mut e), vec![1, 2, 3]);
    let first = entity_snapshot(&mut e, 1);
    let second = entity_snapshot(&mut e, 2);
    assert!((first.translation[0] - 20.0).abs() < 1e-9);
    assert!((second.translation[0] - 0.0).abs() < 1e-9);

    // Session commands are not program steps.
    let err = e
        .execute(Command::PatchProgram {
            doc: 1,
            ops: vec![ProgramOp::Insert {
                at: 0,
                command: Command::GetProgram { doc: 1 },
            }],
            dry_run: true,
        })
        .unwrap_err();
    assert!(err.to_string().contains("modeling command"), "{err}");
}

#[test]
fn suppress_turns_a_feature_off_without_deleting_the_step() {
    let mut e = engine();
    let a = add_box(&mut e, [0.0; 3], [20.0; 3]);
    let b = match e
        .execute(Command::AddCylinder {
            doc: 1,
            name: "post".into(),
            center: vec3(0.0),
            radius: num(4.0),
            height: num(20.0),
            segments: Some(16),
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    let fused = union(&mut e, &[a, b]);
    e.execute(Command::Fillet {
        doc: 1,
        entity: fused,
        radius: num(1.5),
            radius_end: None,
            extent: None,
        edges: Some(EdgeFilter { convex: Some(true), ..Default::default() }),
        min_angle_deg: None,
        segments: None,
        dry_run: false,})
    .unwrap();
    assert_eq!(program_of(&mut e).0.len(), 4);
    let filleted_volume = volume_of(&mut e, fused);

    // Suppressing the union while the fillet still uses it is rejected.
    let err = e
        .execute(Command::Suppress { doc: 1, steps: vec![2], suppress: true })
        .unwrap_err();
    assert!(err.to_string().contains("suppress that step too"), "{err}");
    assert!(program_of(&mut e).1.is_empty());

    // Steps 0/1 make solids, 2 is the union, 3 the fillet.
    match e
        .execute(Command::Suppress { doc: 1, steps: vec![3], suppress: true })
        .unwrap()
    {
        CommandResult::SuppressionChanged { suppressed, steps, removed, .. } => {
            assert_eq!(suppressed, vec![3]);
            assert_eq!(steps, 4);
            assert!(removed.is_empty());
        },
        r => panic!("unexpected result {r:?}"),
    }
    assert_eq!(entity_ids(&mut e), vec![1, 2, 3]);
    let plain_volume = volume_of(&mut e, fused);
    assert!(plain_volume > filleted_volume, "{plain_volume} vs {filleted_volume}");
    // The step is still there, just skipped.
    assert_eq!(program_of(&mut e).0.len(), 4);
    assert_eq!(program_of(&mut e).1, vec![3]);

    // Back on: same feature, same ids, same volume.
    match e
        .execute(Command::Suppress { doc: 1, steps: vec![3], suppress: false })
        .unwrap()
    {
        CommandResult::SuppressionChanged { suppressed, .. } => assert!(suppressed.is_empty()),
        r => panic!("unexpected result {r:?}"),
    }
    assert!((volume_of(&mut e, fused) - filleted_volume).abs() < 1e-6);
}

#[test]
fn suppress_renumbers_and_restores_later_entities() {
    let mut e = engine();
    let src = add_box(&mut e, [0.0; 3], [10.0; 3]);
    match e
        .execute(Command::LinearPattern {
            doc: 1,
            entities: vec![src],
            direction: [num(1.0), num(0.0), num(0.0)],
            spacing: num(20.0),
            count: num(3.0),
            name: None,
            color: None,
        exclude_original: false,
        })
        .unwrap()
    {
        CommandResult::EntitiesCreated { entities, .. } => assert_eq!(entities, vec![2, 3]),
        r => panic!("unexpected result {r:?}"),
    }
    let last = add_box(&mut e, [100.0, 0.0, 0.0], [5.0; 3]);
    assert_eq!(last, 4);

    match e
        .execute(Command::Suppress { doc: 1, steps: vec![1], suppress: true })
        .unwrap()
    {
        CommandResult::SuppressionChanged { removed, renumbered, .. } => {
            assert_eq!(removed, vec![2, 3]);
            assert_eq!(
                renumbered.iter().map(|c| (c.from, c.to)).collect::<Vec<_>>(),
                vec![(4, 2)]
            );
        },
        r => panic!("unexpected result {r:?}"),
    }
    assert_eq!(entity_ids(&mut e), vec![1, 2]);

    e.execute(Command::Suppress { doc: 1, steps: vec![1], suppress: false }).unwrap();
    assert_eq!(entity_ids(&mut e), vec![1, 2, 3, 4]);
    // The independent box came back under its original id.
    let snap = entity_snapshot(&mut e, 4);
    assert!((snap.translation[0] - 100.0).abs() < 1e-9);
}

#[test]
fn suppress_handles_a_dependency_chain_as_one_toggle() {
    let mut e = engine();
    let src = add_box(&mut e, [0.0; 3], [10.0; 3]);
    let copies = match e
        .execute(Command::LinearPattern {
            doc: 1,
            entities: vec![src],
            direction: [num(1.0), num(0.0), num(0.0)],
            spacing: num(20.0),
            count: num(3.0),
            name: None,
            color: None,
        exclude_original: false,
        })
        .unwrap()
    {
        CommandResult::EntitiesCreated { entities, .. } => entities,
        r => panic!("unexpected result {r:?}"),
    };
    assert_eq!(copies, vec![2, 3]);
    let fused = union(&mut e, &[src, copies[0]]);
    assert_eq!(fused, 4);
    let before = scene_sig(&e);

    // The union uses a pattern copy, so both steps form one variant.
    match e
        .execute(Command::Suppress { doc: 1, steps: vec![1, 2], suppress: true })
        .unwrap()
    {
        CommandResult::SuppressionChanged { suppressed, removed, .. } => {
            assert_eq!(suppressed, vec![1, 2]);
            assert_eq!(removed, vec![2, 3, 4]);
        },
        r => panic!("unexpected result {r:?}"),
    }
    assert_eq!(entity_ids(&mut e), vec![1]);

    // Restoring both in one command restores the whole chain, ids and all.
    match e
        .execute(Command::Suppress { doc: 1, steps: vec![1, 2], suppress: false })
        .unwrap()
    {
        CommandResult::SuppressionChanged { suppressed, created, .. } => {
            assert!(suppressed.is_empty());
            assert_eq!(created, vec![2, 3, 4]);
        },
        r => panic!("unexpected result {r:?}"),
    }
    assert_eq!(scene_sig(&e), before);
    assert_eq!(entity_ids(&mut e), vec![1, 2, 3, 4]);
}

#[test]
fn pattern_count_is_a_parameter_and_downstream_refs_follow() {
    let mut e = engine();
    e.execute(Command::SetParameter {
        doc: 1,
        name: "n".into(),
        value: num(3.0),
        description: None,
                min: None,
        max: None,
        step: None,
        unit: None,
        derived: false,
    })
    .unwrap();
    let src = add_box(&mut e, [0.0; 3], [10.0; 3]);
    match e
        .execute(Command::LinearPattern {
            doc: 1,
            entities: vec![src],
            direction: [num(1.0), num(0.0), num(0.0)],
            spacing: num(20.0),
            count: Scalar::Expression("n".into()),
            name: None,
            color: None,
        exclude_original: false,
        })
        .unwrap()
    {
        CommandResult::EntitiesCreated { entities, .. } => assert_eq!(entities, vec![2, 3]),
        r => panic!("unexpected result {r:?}"),
    }
    let plate = add_box(&mut e, [200.0, 0.0, 0.0], [10.0; 3]);
    assert_eq!(plate, 4);
    e.execute(Command::Fillet {
        doc: 1,
        entity: plate,
        radius: num(1.0),
            radius_end: None,
            extent: None,
        edges: None,
        min_angle_deg: None, segments: None, dry_run: false})
    .unwrap();
    let rounded = volume_of(&mut e, plate);

    // Fewer copies: the plate (4) becomes 3 and the fillet follows it.
    match e
        .execute(Command::SetParameter {
            doc: 1,
            name: "n".into(),
            value: num(2.0),
            description: None,
                        min: None,
            max: None,
            step: None,
            unit: None,
            derived: false,
        })
        .unwrap()
    {
        CommandResult::ParameterSet { renumbered, .. } => {
            assert_eq!(
                renumbered.iter().map(|c| (c.from, c.to)).collect::<Vec<_>>(),
                vec![(4, 3)]
            );
        },
        r => panic!("unexpected result {r:?}"),
    }
    assert_eq!(entity_ids(&mut e), vec![1, 2, 3]);
    assert!((volume_of(&mut e, 3) - rounded).abs() < 1e-6);
    match &program_of(&mut e).0[3] {
        Command::Fillet { entity, .. } => assert_eq!(*entity, 3),
        other => panic!("step 3 should be the fillet, got {other:?}"),}

    // More copies: everything downstream renumbers again.
    e.execute(Command::SetParameter {
        doc: 1,
        name: "n".into(),
        value: num(4.0),
        description: None,
                min: None,
        max: None,
        step: None,
        unit: None,
        derived: false,
    })
    .unwrap();
    assert_eq!(entity_ids(&mut e), vec![1, 2, 3, 4, 5]);
    assert!((volume_of(&mut e, 5) - rounded).abs() < 1e-6);
    match &program_of(&mut e).0[3] {
        Command::Fillet { entity, .. } => assert_eq!(*entity, 5),
        other => panic!("step 3 should be the fillet, got {other:?}"),}
}

#[test]
fn a_suppressed_patch_round_trips_through_save_and_open() {
    let (p1, p1s) = temp_file("wright_patch_a.wcad");
    let (p2, p2s) = temp_file("wright_patch_b.wcad");

    let mut a = engine();
    let box_id = add_box(&mut a, [0.0; 3], [10.0; 3]);
    a.execute(Command::Fillet {
        doc: 1,
        entity: box_id,
        radius: num(1.0),
            radius_end: None,
            extent: None,
        edges: None,
        min_angle_deg: None, segments: None, dry_run: false})
    .unwrap();
    patch(&mut a, vec![insert_box(0, "extra", 4.0)], false);
    a.execute(Command::Suppress { doc: 1, steps: vec![0], suppress: true }).unwrap();
    // Suppressing the inserted box shifts the others; the fillet step is
    // still valid and now addresses the box under its new id.
    let (program, suppressed) = program_of(&mut a);
    assert_eq!(suppressed, vec![0]);
    assert_eq!(program.len(), 3);
    match &program[2] {
        Command::Fillet { entity, .. } => assert_eq!(*entity, 1),
        other => panic!("step 2 should be the fillet, got {other:?}"),}
    let signature = scene_sig(&a);
    a.execute(Command::SaveDocument { doc: 1, path: p1s.clone(), source: None }).unwrap();

    let mut b = Engine::new();
    b.execute(Command::OpenDocument { path: p1s.clone(), name: None }).unwrap();
    assert_eq!(scene_sig(&b), signature);
    assert_eq!(program_of(&mut b).1, vec![0]);
    b.execute(Command::SaveDocument { doc: 1, path: p2s.clone(), source: None }).unwrap();
    assert_eq!(
        std::fs::read(&p1).unwrap(),
        std::fs::read(&p2).unwrap(),
        "suppression and patched references must survive a round trip"
    );

    let _ = std::fs::remove_file(&p1);
    let _ = std::fs::remove_file(&p2);
}

#[test]
fn atomic_batch_rolls_back_every_command() {
    let mut e = engine();
    add_box(&mut e, [0.0; 3], [10.0; 3]);
    let before = scene_sig(&e);

    let err = e
        .execute(Command::Batch {
            commands: vec![
                Command::AddBox {
                    doc: 1,
                    name: "ok".into(),
                    center: [num(30.0), num(0.0), num(0.0)],
                    size: vec3(5.0),
                    color: None,
                },
                Command::AddBox {
                    doc: 1,
                    name: "bad".into(),
                    center: [num(60.0), num(0.0), num(0.0)],
                    size: vec3(0.0),
                    color: None,
                },
            ],
            atomic: true,
        })
        .unwrap_err();
    assert!(err.to_string().contains("index 1"), "{err}");
    assert_eq!(scene_sig(&e), before);
    assert_eq!(program_of(&mut e).0.len(), 1);
    // The failed batch left no half-undo either: undo removes the box
    // that existed before it.
    e.execute(Command::Undo { doc: 1 }).unwrap();
    assert_eq!(program_of(&mut e).0.len(), 0);
    assert!(entity_ids(&mut e).is_empty());

    // Non-atomic stops on the error but keeps what already ran.
    let err = e
        .execute(Command::Batch {
            commands: vec![
                Command::AddBox {
                    doc: 1,
                    name: "ok".into(),
                    center: [num(0.0), num(0.0), num(0.0)],
                    size: vec3(5.0),
                    color: None,
                },
                Command::AddBox {
                    doc: 1,
                    name: "bad".into(),
                    center: [num(60.0), num(0.0), num(0.0)],
                    size: vec3(0.0),
                    color: None,
                },
            ],
            atomic: false,
        })
        .unwrap_err();
    assert!(err.to_string().contains("earlier command(s)"), "{err}");
    assert_eq!(program_of(&mut e).0.len(), 1);
    assert_eq!(entity_ids(&mut e), vec![1]);
}

// --- M22: import → parametric -------------------------------------------

const DXF_RECT: &str = "\
0\nSECTION\n2\nHEADER\n9\n$INSUNITS\n70\n4\n0\nENDSEC\n\
0\nSECTION\n2\nENTITIES\n\
0\nLINE\n10\n0\n20\n0\n11\n20\n21\n0\n\
0\nLINE\n10\n20\n20\n0\n11\n20\n21\n10\n\
0\nLINE\n10\n20\n20\n10\n11\n0\n21\n10\n\
0\nLINE\n10\n0\n20\n10\n11\n0\n21\n0\n\
0\nENDSEC\n0\nEOF\n";

#[test]
fn dxf_import_bakes_a_sketch_and_extrudes() {
    let (path, path_s) = temp_file("wright_import_rect.dxf");
    std::fs::write(&path, DXF_RECT).unwrap();
    let mut e = engine();
    let imported = e
        .execute(Command::ImportDxf {
            doc: 1,
            path: path_s.clone(),
            name: None,
            plane: None,
            scale: None,
            auto_constraints: None,
        })
        .unwrap();
    let (sketch, elements, constraints, loops) = match imported {
        CommandResult::CurveImported {
            sketch,
            elements,
            constraints,
            closed_loops,
            solved,
            ..
        } => {
            assert!(solved);
            (sketch, elements, constraints, closed_loops)
        },
        r => panic!("unexpected result {r:?}"),
    };
    assert_eq!(elements, 4);
    assert!(constraints >= 8, "inferred {constraints} constraints");
    assert_eq!(loops, 1);
    // The import is data: one add_sketch_curves program step.
    let program = program_of(&mut e).0;
    assert_eq!(program.len(), 1);
    assert!(matches!(program[0], Command::AddSketchCurves { .. }), "{program:?}");

    let (solid, volume, _) = extrude(&mut e, sketch, num(5.0));
    assert!((volume - 1000.0).abs() < 1e-6, "{volume}");
    let trust = match e.execute(Command::Validate { doc: 1, entities: None, min_wall_mm: None, overhang_angle_deg: None, layer_height_mm: None, min_feature_mm: None, bridge_angle_deg: None }).unwrap() {
        CommandResult::Validated { solids, sketches, .. } => (solids, sketches),
        r => panic!("unexpected result {r:?}"),
    };
    assert!(trust.0.iter().any(|s| s.entity == solid && s.ok), "{trust:?}");

    // Save/open replays the baked curves without the DXF.
    let (wcad, wcad_s) = temp_file("wright_import_rect.wcad");
    e.execute(Command::SaveDocument { doc: 1, path: wcad_s.clone(), source: None }).unwrap();
    std::fs::remove_file(&path).unwrap();
    let mut b = Engine::new();
    let opened = b.execute(Command::OpenDocument { path: wcad_s.clone(), name: None }).unwrap();
    assert!(matches!(opened, CommandResult::DocumentOpened { .. }), "{opened:?}");
    let trust = match b.execute(Command::Validate { doc: 1, entities: None, min_wall_mm: None, overhang_angle_deg: None, layer_height_mm: None, min_feature_mm: None, bridge_angle_deg: None }).unwrap() {
        CommandResult::Validated { solids, .. } => solids,
        r => panic!("unexpected result {r:?}"),
    };
    assert!(trust.iter().any(|s| s.ok), "{trust:?}");
    let _ = wcad;
}

#[test]
fn svg_import_reads_a_nested_rect_and_circle() {
    let (path, path_s) = temp_file("wright_import_nested.svg");
    std::fs::write(
        &path,
        "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"20mm\" height=\"10mm\" \
         viewBox=\"0 0 20 10\"><rect x=\"0\" y=\"0\" width=\"20\" height=\"10\"/>\
         <circle cx=\"10\" cy=\"5\" r=\"3\"/></svg>",
    )
    .unwrap();
    let mut e = engine();
    let imported = e
        .execute(Command::ImportSvg {
            doc: 1,
            path: path_s.clone(),
            name: Some("plate".into()),
            plane: None,
            scale: None,
            auto_constraints: Some(false),
        })
        .unwrap();
    let (sketch, elements, loops) = match imported {
        CommandResult::CurveImported { sketch, elements, closed_loops, .. } => {
            (sketch, elements, closed_loops)
        },
        r => panic!("unexpected result {r:?}"),
    };
    assert_eq!(elements, 5, "four edges plus one circle");
    assert_eq!(loops, 2, "the circle is a nested hole loop");
    let (_, volume, _) = extrude(&mut e, sketch, num(2.0));
    let expected = (20.0 * 10.0 - std::f64::consts::PI * 9.0) * 2.0;
    // The circle is tessellated when extruded, so the volume is a hair
    // below the analytic ring.
    assert!((volume - expected).abs() < 1.0, "{volume} vs {expected}");
}

#[test]
fn section_and_project_replay_with_a_parameter() {
    let mut e = engine();
    e.execute(Command::SetParameter {
        doc: 1,
        name: "w".into(),
        value: num(20.0),
        description: None,
                min: None,
        max: None,
        step: None,
        unit: None,
        derived: false,
    })
    .unwrap();
    let box_id = match e
        .execute(Command::AddBox {
            doc: 1,
            name: "body".into(),
            center: vec3(0.0),
            size: [Scalar::Expression("w".into()), num(10.0), num(6.0)],
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    let plane = Some(WorkPlane::Datum {
        plane: wright_protocol::DatumPlane::Xy,
        offset: Some(num(0.0)),
    });
    let sketch = match e
        .execute(Command::Section {
            doc: 1,
            entity: box_id,
            name: None,
            plane: plane.clone(),
        })
        .unwrap()
    {
        CommandResult::SketchBuilt { sketch, .. } => sketch,
        r => panic!("unexpected result {r:?}"),
    };
    let (solid, volume, _) = extrude(&mut e, sketch, num(5.0));
    assert!((volume - 1000.0).abs() < 1e-6, "{volume}");

    e.execute(Command::SetParameter {
        doc: 1,
        name: "w".into(),
        value: num(40.0),
        description: None,
                min: None,
        max: None,
        step: None,
        unit: None,
        derived: false,
    })
    .unwrap();
    let report = match e
        .execute(Command::Validate { doc: 1, entities: Some(vec![solid]), min_wall_mm: None, overhang_angle_deg: None, layer_height_mm: None, min_feature_mm: None, bridge_angle_deg: None })
        .unwrap()
    {
        CommandResult::Validated { solids, .. } => solids[0].volume,
        r => panic!("unexpected result {r:?}"),
    };
    assert!((report - 2000.0).abs() < 1e-6, "{report}");

    // project is also a replayable step, and its outline follows w.
    let projected = e
        .execute(Command::Project {
            doc: 1,
            entity: box_id,
            name: None,
            plane: Some(WorkPlane::Datum {
                plane: wright_protocol::DatumPlane::Xy,
                offset: Some(num(100.0)),
            }),
            min_angle_deg: None,
        })
        .unwrap();
    let (outline, elements, loops) = match projected {
        CommandResult::SketchBuilt { sketch, elements, closed_loops, .. } => {
            (sketch, elements, closed_loops)
        },
        r => panic!("unexpected result {r:?}"),
    };
    assert_eq!(elements, 4);
    assert_eq!(loops, 1);
    let (_, volume, _) = extrude(&mut e, outline, num(1.0));
    assert!((volume - 400.0).abs() < 1e-6, "{volume}");
}

#[test]
fn section_cuts_a_box_into_an_extrudable_sketch() {
    let mut e = engine();
    let box_id = add_box(&mut e, [0.0, 0.0, 0.0], [20.0, 10.0, 6.0]);
    let result = e
        .execute(Command::Section {
            doc: 1,
            entity: box_id,
            name: Some("mid".into()),
            plane: Some(WorkPlane::Datum {
                plane: wright_protocol::DatumPlane::Xy,
                offset: Some(num(0.0)),
            }),
        })
        .unwrap();
    let (sketch, elements, loops) = match result {
        CommandResult::SketchBuilt { sketch, elements, closed_loops, .. } => {
            (sketch, elements, closed_loops)
        },
        r => panic!("unexpected result {r:?}"),
    };
    assert_eq!(elements, 4);
    assert_eq!(loops, 1);
    let (_, volume, _) = extrude(&mut e, sketch, num(5.0));
    assert!((volume - 1000.0).abs() < 1e-6, "{volume}");
    // Section is a program step, so it survives save/open.
    let methods: Vec<String> = program_of(&mut e)
        .0
        .iter()
        .map(|c| c.tag().to_string())
        .collect();
    assert_eq!(methods, vec!["add_box", "section", "extrude"], "{methods:?}");
}

#[test]
fn project_traces_the_visible_outline_of_a_box() {
    let mut e = engine();
    let box_id = add_box(&mut e, [0.0, 0.0, 0.0], [20.0, 10.0, 6.0]);
    let result = e
        .execute(Command::Project {
            doc: 1,
            entity: box_id,
            name: None,
            plane: Some(WorkPlane::Datum {
                plane: wright_protocol::DatumPlane::Xy,
                offset: Some(num(100.0)),
            }),
            min_angle_deg: None,
        })
        .unwrap();
    let (sketch, elements, loops) = match result {
        CommandResult::SketchBuilt { sketch, elements, closed_loops, .. } => {
            (sketch, elements, closed_loops)
        },
        r => panic!("unexpected result {r:?}"),
    };
    assert_eq!(elements, 4);
    assert_eq!(loops, 1);
    let (_, volume, _) = extrude(&mut e, sketch, num(2.0));
    assert!((volume - 400.0).abs() < 1e-6, "{volume}");
}

#[test]
fn primitives_find_the_hole_in_a_boolean() {
    let mut e = engine();
    let plate = add_box(&mut e, [0.0, 0.0, 0.0], [40.0, 40.0, 10.0]);
    let pin = match e
        .execute(Command::AddCylinder {
            doc: 1,
            name: "pin".into(),
            center: vec3(0.0),
            radius: num(5.0),
            height: num(20.0),
            segments: Some(48),
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    let cut = match e
        .execute(Command::Boolean {
            doc: 1,
            op: BooleanOp::Difference,
            entities: vec![plate, pin],
            name: Some("ring".into()),
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    let report = e.execute(Command::Primitives { doc: 1, entity: cut }).unwrap();
    match report {
        CommandResult::Primitives { planar_faces, cylinders, holes, .. } => {
            assert!(!planar_faces.is_empty());
            assert!(
                cylinders.iter().any(|c| c.inner && (c.radius - 5.0).abs() < 0.1),
                "{cylinders:?}"
            );
            assert_eq!(holes.len(), 1, "{holes:?}");
            assert!((holes[0].radius - 5.0).abs() < 0.1, "{holes:?}");
            assert!(holes[0].depth > 9.9, "{holes:?}");
        },
        r => panic!("unexpected result {r:?}"),
    }
}

#[test]
fn repair_mesh_fills_a_hole_and_replays() {
    let mut e = engine();
    // Use a box mesh with one triangle removed.
    let full = geo::box_mesh([20.0, 10.0, 6.0]);
    let positions = full.positions.clone();
    let mut indices = full.indices.clone();
    indices.drain(0..3);
    let mesh_id = match e
        .execute(Command::AddMesh {
            doc: 1,
            name: "broken".into(),
            positions,
            indices,
            smooth_angle_deg: None,
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    let before = match e.execute(Command::Validate { doc: 1, entities: Some(vec![mesh_id]), min_wall_mm: None, overhang_angle_deg: None, layer_height_mm: None, min_feature_mm: None, bridge_angle_deg: None }).unwrap() {
        CommandResult::Validated { solids, .. } => solids[0].clone(),
        r => panic!("unexpected result {r:?}"),
    };
    assert!(!before.watertight && before.open_edges > 0, "{before:?}");

    let repaired = e
        .execute(Command::RepairMesh {
            doc: 1,
            entity: mesh_id,
            fill_holes: None,
            fix_winding: None,
            remove_non_manifold: None,
            smooth_angle_deg: None,
        })
        .unwrap();
    match repaired {
        CommandResult::MeshRepaired { report, volume, .. } => {
            assert!(report.watertight, "{report:?}");
            assert!(report.holes_filled >= 1, "{report:?}");
            assert!(volume > 0.0, "{volume}");
        },
        r => panic!("unexpected result {r:?}"),
    }
    let after = match e.execute(Command::Validate { doc: 1, entities: Some(vec![mesh_id]), min_wall_mm: None, overhang_angle_deg: None, layer_height_mm: None, min_feature_mm: None, bridge_angle_deg: None }).unwrap() {
        CommandResult::Validated { solids, .. } => solids[0].clone(),
        r => panic!("unexpected result {r:?}"),
    };
    assert!(after.watertight && after.ok, "{after:?}");

    // The repair is a program step and replays after save/open.
    let (_, wcad_s) = temp_file("wright_repair.wcad");
    e.execute(Command::SaveDocument { doc: 1, path: wcad_s.clone(), source: None }).unwrap();
    let mut b = Engine::new();
    b.execute(Command::OpenDocument { path: wcad_s, name: None }).unwrap();
    let trust = match b.execute(Command::Validate { doc: 1, entities: None, min_wall_mm: None, overhang_angle_deg: None, layer_height_mm: None, min_feature_mm: None, bridge_angle_deg: None }).unwrap() {
        CommandResult::Validated { solids, .. } => solids,
        r => panic!("unexpected result {r:?}"),
    };
    assert!(trust.iter().all(|s| s.ok), "{trust:?}");
}

#[test]
fn parameter_metadata_bounds_and_derived_values() {
    let mut e = engine();
    match e
        .execute(Command::SetParameter {
            doc: 1,
            name: "w".into(),
            value: num(10.0),
            description: Some("width".into()),
            min: Some(0.0),
            max: Some(100.0),
            step: Some(0.5),
            unit: Some("mm".into()),
            derived: false,
        })
        .unwrap()
    {
        CommandResult::ParameterSet { value, .. } => assert_eq!(value, 10.0),
        r => panic!("unexpected result {r:?}"),
    }
    let params = match e.execute(Command::GetParameters { doc: 1 }).unwrap() {
        CommandResult::Parameters { params, .. } => params,
        r => panic!("unexpected result {r:?}"),
    };
    let w = &params[0];
    assert_eq!(w.description.as_deref(), Some("width"));
    assert_eq!((w.min, w.max, w.step), (Some(0.0), Some(100.0), Some(0.5)));
    assert_eq!(w.unit.as_deref(), Some("mm"));
    assert!(!w.derived);

    let err = e
        .execute(Command::SetParameter {
            doc: 1,
            name: "w".into(),
            value: num(200.0),
            description: None,
            min: None,
            max: None,
            step: None,
            unit: None,
            derived: false,
        })
        .unwrap_err();
    assert!(err.to_string().contains("above its maximum 100"), "{err}");

    // A derived value is read-only and follows its inputs.
    set_derived(&mut e, "h", "w*2");
    assert_eq!(param_value(&mut e, "h"), 20.0);
    set_num(&mut e, "w", 12.0);
    assert_eq!(param_value(&mut e, "h"), 24.0);
    let err = e
        .execute(Command::SetParameter {
            doc: 1,
            name: "h".into(),
            value: num(5.0),
            description: None,
            min: None,
            max: None,
            step: None,
            unit: None,
            derived: false,
        })
        .unwrap_err();
    assert!(err.to_string().contains("derived and read-only"), "{err}");

    // A cycle is reported and rolled back, not left half-applied.
    set_num(&mut e, "a", 1.0);
    set_num(&mut e, "b", 2.0);
    set_derived(&mut e, "a", "b");
    let err = e
        .execute(Command::SetParameter {
            doc: 1,
            name: "b".into(),
            value: Scalar::Expression("a".into()),
            description: None,
            min: None,
            max: None,
            step: None,
            unit: None,
            derived: true,
        })
        .unwrap_err();
    assert!(err.to_string().contains("cycle"), "{err}");
    let params = match e.execute(Command::GetParameters { doc: 1 }).unwrap() {
        CommandResult::Parameters { params, .. } => params,
        r => panic!("unexpected result {r:?}"),
    };
    let b = params.iter().find(|p| p.name == "b").unwrap();
    assert!(!b.derived, "failed derivation must roll back");
    assert_eq!(b.value, 2.0);

    // Metadata and derived expressions survive save/open.
    let (_, wcad) = temp_file("wright_param_meta.wcad");
    e.execute(Command::SaveDocument { doc: 1, path: wcad.clone(), source: None })
        .unwrap();
    let mut b = Engine::new();
    b.execute(Command::OpenDocument { path: wcad, name: None }).unwrap();
    let params = match b.execute(Command::GetParameters { doc: 1 }).unwrap() {
        CommandResult::Parameters { params, .. } => params,
        r => panic!("unexpected result {r:?}"),
    };
    let h = params.iter().find(|p| p.name == "h").unwrap();
    assert_eq!(h.value, 24.0);
    assert!(h.derived);
    assert_eq!(h.expression.as_deref(), Some("w*2"));
    let w = params.iter().find(|p| p.name == "w").unwrap();
    assert_eq!(w.unit.as_deref(), Some("mm"));
    assert_eq!(w.step, Some(0.5));
}

#[test]
fn configurations_apply_overrides_and_switch_without_compounding() {
    let mut e = engine();
    set_num(&mut e, "w", 10.0);
    set_num(&mut e, "h", 4.0);
    set_derived(&mut e, "area", "w*h");
    let part = match e
        .execute(Command::AddBox {
            doc: 1,
            name: "part".into(),
            center: vec3(0.0),
            size: [
                Scalar::Expression("w".into()),
                num(10.0),
                Scalar::Expression("h".into()),
            ],
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };

    e.execute(Command::SetConfig {
        doc: 1,
        name: "large".into(),
        description: Some("L".into()),
        overrides: [("w".to_string(), num(20.0)), ("h".to_string(), num(8.0))]
            .into_iter()
            .collect(),
        suppressed: BTreeSet::new(),
    })
    .unwrap();
    e.execute(Command::SetConfig {
        doc: 1,
        name: "small".into(),
        description: None,
        overrides: [("w".to_string(), num(5.0)), ("h".to_string(), num(2.0))]
            .into_iter()
            .collect(),
        suppressed: BTreeSet::new(),
    })
    .unwrap();

    e.execute(Command::ApplyConfig { doc: 1, name: Some("large".into()) }).unwrap();
    assert_eq!(param_value(&mut e, "w"), 20.0);
    assert_eq!(param_value(&mut e, "area"), 160.0);
    let bbox = match e.execute(Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { entities, .. } => entities
            .iter()
            .find(|s| s.id == part)
            .unwrap()
            .world_bbox,
        r => panic!("unexpected result {r:?}"),
    };
    assert!((bbox.max[0] - 10.0).abs() < 1e-5);

    e.execute(Command::ApplyConfig { doc: 1, name: Some("small".into()) }).unwrap();
    assert_eq!(param_value(&mut e, "w"), 5.0);
    assert_eq!(param_value(&mut e, "area"), 10.0);

    // Tweaking a knob while a variant is active edits that variant, not
    // the base, so switching back and forth cannot compound.
    e.execute(Command::ApplyConfig { doc: 1, name: Some("large".into()) }).unwrap();
    set_num(&mut e, "w", 30.0);
    assert_eq!(param_value(&mut e, "w"), 30.0);
    e.execute(Command::ApplyConfig { doc: 1, name: None }).unwrap();
    assert_eq!(param_value(&mut e, "w"), 10.0);
    assert_eq!(param_value(&mut e, "area"), 40.0);
    e.execute(Command::ApplyConfig { doc: 1, name: Some("large".into()) }).unwrap();
    assert_eq!(param_value(&mut e, "w"), 30.0);

    let listing = match e.execute(Command::GetConfigs { doc: 1 }).unwrap() {
        CommandResult::Configs { active, configs, parameters, .. } => {
            assert_eq!(active.as_deref(), Some("large"));
            assert_eq!(parameters.iter().find(|p| p.name == "w").unwrap().value, 10.0);
            (configs, parameters)
        },
        r => panic!("unexpected result {r:?}"),
    };
    assert_eq!(listing.0.len(), 2);
    let large = listing.0.iter().find(|c| c.name == "large").unwrap();
    assert!(large.active);
    assert_eq!(large.parameters["w"], 30.0);
    assert_eq!(large.parameters["area"], 240.0);

    match e
        .execute(Command::DiffConfigs {
            doc: 1,
            a: Some("small".into()),
            b: "large".into(),
        })
        .unwrap()
    {
        CommandResult::ConfigCompared(diff) => {
            assert_eq!(diff.parameters.len(), 3, "{diff:?}");
            let area = diff.parameters.iter().find(|p| p.name == "area").unwrap();
            assert_eq!((area.a, area.b), (Some(10.0), Some(240.0)));
            assert!(area.derived);
        },
        r => panic!("unexpected result {r:?}"),
    }
}

#[test]
fn configurations_suppress_steps_and_survive_save_open() {
    let mut e = engine();
    add_box(&mut e, [0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    add_box(&mut e, [20.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    e.execute(Command::SetConfig {
        doc: 1,
        name: "one".into(),
        description: None,
        overrides: BTreeMap::new(),
        suppressed: [1].into_iter().collect(),
    })
    .unwrap();
    e.execute(Command::ApplyConfig { doc: 1, name: Some("one".into()) }).unwrap();
    assert_eq!(entity_ids(&mut e), vec![1]);

    // One variant at a time: the export applies the configuration to a
    // scratch copy, so the active document is untouched.
    let (_, stl_small) = temp_file("wright_variant_small.stl");
    match e
        .execute(Command::ExportStl {
            doc: 1,
            path: stl_small,
            entities: None,
            config: Some("one".into()),
        })
        .unwrap()
    {
        CommandResult::StlExported { tris, .. } => assert_eq!(tris, 12),
        r => panic!("unexpected result {r:?}"),
    }
    assert_eq!(entity_ids(&mut e), vec![1], "export left the active config alone");
    let (_, stl_all) = temp_file("wright_variant_all.stl");
    match e
        .execute(Command::ExportStl {
            doc: 1,
            path: stl_all,
            entities: None,
            config: None,
        })
        .unwrap()
    {
        CommandResult::StlExported { tris, .. } => assert_eq!(tris, 12),
        r => panic!("unexpected result {r:?}"),
    }

    // Saving keeps the rows, the base suppression set and the active row.
    let (_, wcad) = temp_file("wright_configs.wcad");
    e.execute(Command::SaveDocument { doc: 1, path: wcad.clone(), source: None })
        .unwrap();
    let mut b = Engine::new();
    b.execute(Command::OpenDocument { path: wcad.clone(), name: None }).unwrap();
    match b.execute(Command::GetConfigs { doc: 1 }).unwrap() {
        CommandResult::Configs { active, configs, .. } => {
            assert_eq!(active.as_deref(), Some("one"));
            assert_eq!(configs.len(), 1);
            assert_eq!(configs[0].suppressed, vec![1]);
        },
        r => panic!("unexpected result {r:?}"),
    }
    assert_eq!(entity_ids(&mut b), vec![1]);

    // save -> open -> save is still byte-identical with variants.
    let (_, again) = temp_file("wright_configs_again.wcad");
    b.execute(Command::SaveDocument { doc: 1, path: again.clone(), source: None })
        .unwrap();
    let first = std::fs::read(&wcad).unwrap();
    let second = std::fs::read(&again).unwrap();
    assert_eq!(first, second, "configuration save must be byte-stable");

    b.execute(Command::ApplyConfig { doc: 1, name: None }).unwrap();
    assert_eq!(entity_ids(&mut b), vec![1, 2]);
}

#[test]
fn named_datums_place_sketches_and_follow_parameters() {
    let mut e = engine();
    set_num(&mut e, "h", 10.0);
    e.execute(Command::SetDatum {
        doc: 1,
        name: "top".into(),
        description: Some("work top".into()),
        datum: wright_protocol::DatumKind::Plane {
            origin: [num(0.0), num(0.0), Scalar::Expression("h".into())],
            normal: [num(0.0), num(0.0), num(1.0)],
            x_axis: Some([num(1.0), num(0.0), num(0.0)]),
        },
    })
    .unwrap();
    e.execute(Command::SetDatum {
        doc: 1,
        name: "pin".into(),
        description: None,
        datum: wright_protocol::DatumKind::Axis {
            origin: [num(0.0), num(0.0), num(0.0)],
            direction: [num(0.0), num(0.0), num(1.0)],
        },
    })
    .unwrap();
    e.execute(Command::SetDatum {
        doc: 1,
        name: "origin".into(),
        description: None,
        datum: wright_protocol::DatumKind::Point {
            position: [num(1.0), num(2.0), num(3.0)],
        },
    })
    .unwrap();
    match e.execute(Command::GetDatums { doc: 1 }).unwrap() {
        CommandResult::Datums { datums, .. } => {
            assert_eq!(datums.len(), 3);
            let top = datums.iter().find(|d| d.name == "top").unwrap();
            assert_eq!(top.kind, "plane");
            assert_eq!(top.origin, [0.0, 0.0, 10.0]);
            let pin = datums.iter().find(|d| d.name == "pin").unwrap();
            assert_eq!(pin.direction, Some([0.0, 0.0, 1.0]));
            let origin = datums.iter().find(|d| d.name == "origin").unwrap();
            assert_eq!(origin.origin, [1.0, 2.0, 3.0]);
        },
        r => panic!("unexpected result {r:?}"),
    }

    let s = add_sketch_on(
        &mut e,
        "on-top",
        SketchPlane::Named { name: "top".into() },
    );
    add_line(&mut e, s, [-5.0, -5.0], [5.0, -5.0]);
    add_line(&mut e, s, [5.0, -5.0], [5.0, 5.0]);
    add_line(&mut e, s, [5.0, 5.0], [-5.0, 5.0]);
    add_line(&mut e, s, [-5.0, 5.0], [-5.0, -5.0]);
    let solid = match e
        .execute(Command::Extrude {
            doc: 1,
            sketch: s,
            distance: num(2.0),
            name: Some("tab".into()),
            color: None,
        })
        .unwrap()
    {
        CommandResult::SolidCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    let bbox = |e: &mut Engine| match e.execute(Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { entities, .. } => {
            entities.iter().find(|s| s.id == solid).unwrap().world_bbox
        },
        r => panic!("unexpected result {r:?}"),
    };
    let b = bbox(&mut e);
    assert!((b.min[2] - 10.0).abs() < 1e-5 && (b.max[2] - 12.0).abs() < 1e-5, "{b:?}");
    set_num(&mut e, "h", 20.0);
    let b = bbox(&mut e);
    assert!((b.min[2] - 20.0).abs() < 1e-5 && (b.max[2] - 22.0).abs() < 1e-5, "{b:?}");

    // Datums are saved with the document and resolve after reopen.
    let (_, wcad) = temp_file("wright_datums.wcad");
    e.execute(Command::SaveDocument { doc: 1, path: wcad.clone(), source: None })
        .unwrap();
    let mut b = Engine::new();
    b.execute(Command::OpenDocument { path: wcad, name: None }).unwrap();
    let bbox = match b.execute(Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { entities, .. } => {
            entities.iter().find(|s| s.id == solid).unwrap().world_bbox
        },
        r => panic!("unexpected result {r:?}"),
    };
    assert!((bbox.min[2] - 20.0).abs() < 1e-5, "{bbox:?}");
}

#[test]
fn patching_the_program_remaps_configuration_suppression() {
    let mut e = engine();
    add_box(&mut e, [0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    add_box(&mut e, [20.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    add_box(&mut e, [40.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    e.execute(Command::SetConfig {
        doc: 1,
        name: "last-off".into(),
        description: None,
        overrides: BTreeMap::new(),
        suppressed: [2].into_iter().collect(),
    })
    .unwrap();
    // Inserting a step shifts the row's index with the step it names.
    e.execute(Command::PatchProgram {
        doc: 1,
        dry_run: false,
        ops: vec![ProgramOp::Insert {
            at: 0,
            command: Command::AddBox {
                doc: 1,
                name: "foot".into(),
                center: vec3(0.0),
                size: vec3(1.0),
                color: None,
            },
        }],
    })
    .unwrap();
    match e.execute(Command::GetConfigs { doc: 1 }).unwrap() {
        CommandResult::Configs { configs, .. } => {
            assert_eq!(configs[0].suppressed, vec![3]);
        },
        r => panic!("unexpected result {r:?}"),
    }
    e.execute(Command::ApplyConfig { doc: 1, name: Some("last-off".into()) }).unwrap();
    assert_eq!(entity_ids(&mut e), vec![1, 2, 3]);
}
// --- M27 sketch & solid vocabulary ---------------------------------

fn new_sketch(e: &mut Engine, name: &str) -> EntityId {
    match e.execute(Command::AddSketch { doc: 1, name: name.into(), plane: None }).unwrap() {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    }
}

fn line(e: &mut Engine, sketch: EntityId, a: (f64, f64), b: (f64, f64)) -> u64 {
    match e
        .execute(Command::AddSketchLine {
            doc: 1,
            sketch,
            p1: [num(a.0), num(a.1)],
            p2: [num(b.0), num(b.1)],
            construction: false,
        })
        .unwrap()
    {
        CommandResult::SketchElementCreated { element, .. } => element,
        r => panic!("unexpected result {r:?}"),
    }
}

fn sketch_extrude(e: &mut Engine, sketch: EntityId, distance: f64) -> (EntityId, f64) {
    match e
        .execute(Command::Extrude {
            doc: 1,
            sketch,
            distance: num(distance),
            name: None,
            color: None,
        })
        .unwrap()
    {
        CommandResult::SolidCreated { entity, volume, .. } => (entity, volume),
        r => panic!("unexpected result {r:?}"),
    }
}

#[test]
fn ellipse_and_point_are_first_class_sketch_geometry() {
    let mut e = engine();
    let s = new_sketch(&mut e, "disc");
    match e
        .execute(Command::AddSketchEllipse {
            doc: 1,
            sketch: s,
            center: [num(0.0), num(0.0)],
            rx: num(20.0),
            ry: num(10.0),
            rotation_deg: Some(num(0.0)),
            start_deg: None,
            end_deg: None,
            construction: false,
        })
        .unwrap()
    {
        CommandResult::SketchElementCreated { element, .. } => assert_eq!(element, 1),
        r => panic!("unexpected result {r:?}"),
    }
    let p = match e
        .execute(Command::AddSketchPoint {
            doc: 1,
            sketch: s,
            point: [num(0.0), num(0.0)],
            construction: true,
        })
        .unwrap()
    {
        CommandResult::SketchElementCreated { element, .. } => element,
        r => panic!("unexpected result {r:?}"),
    };
    match e
        .execute(Command::Constrain {
            doc: 1,
            sketch: s,
            kind: wright_protocol::ConstraintKind::Coincident,
            refs: vec![
                wright_protocol::SketchRef { element: 1, point: Some(0) },
                wright_protocol::SketchRef { element: p, point: Some(0) },
            ],
            value: None,
        })
        .unwrap()
    {
        CommandResult::ConstraintCreated { solved, .. } => assert!(solved),
        r => panic!("unexpected result {r:?}"),
    }
    let (_, v) = sketch_extrude(&mut e, s, 5.0);
    let expected = std::f64::consts::PI * 20.0 * 10.0 * 5.0;
    assert!((v - expected).abs() / expected < 0.01, "volume {v} vs {expected}");
}

#[test]
fn sketch_fillet_and_chamfer_close_the_corner() {
    let mut e = engine();
    let s = new_sketch(&mut e, "plate");
    for (a, b) in [
        ((0.0, 0.0), (40.0, 0.0)),
        ((40.0, 0.0), (40.0, 40.0)),
        ((40.0, 40.0), (0.0, 40.0)),
        ((0.0, 40.0), (0.0, 0.0)),
    ] {
        line(&mut e, s, a, b);
    }
    match e
        .execute(Command::SketchFillet {
            doc: 1,
            sketch: s,
            at: [num(0.0), num(0.0)],
            radius: num(5.0),
        })
        .unwrap()
    {
        CommandResult::SketchEdited { created, modified, .. } => {
            assert_eq!(created.len(), 1);
            assert_eq!(modified.len(), 2);
        },
        r => panic!("unexpected result {r:?}"),
    }
    let (_, v) = sketch_extrude(&mut e, s, 10.0);
    let area = 40.0 * 40.0 - (25.0 - std::f64::consts::PI * 25.0 / 4.0);
    assert!((v - area * 10.0).abs() / (area * 10.0) < 0.01, "volume {v}");

    // A chamfer on a fresh square keeps a closed profile with the same
    // corner treatment, just without the arc.
    let s2 = new_sketch(&mut e, "plate2");
    for (a, b) in [
        ((0.0, 0.0), (40.0, 0.0)),
        ((40.0, 0.0), (40.0, 40.0)),
        ((40.0, 40.0), (0.0, 40.0)),
        ((0.0, 40.0), (0.0, 0.0)),
    ] {
        line(&mut e, s2, a, b);
    }
    e.execute(Command::SketchChamfer {
        doc: 1,
        sketch: s2,
        at: [num(40.0), num(40.0)],
        distance: num(5.0),
    })
    .unwrap();
    let (_, v2) = sketch_extrude(&mut e, s2, 10.0);
    let area2 = 40.0 * 40.0 - 12.5;
    assert!((v2 - area2 * 10.0).abs() / (area2 * 10.0) < 0.01, "volume {v2}");
}

#[test]
fn sketch_pattern_repeats_elements_and_their_constraints() {
    let mut e = engine();
    let s = new_sketch(&mut e, "rows");
    let a = line(&mut e, s, (0.0, 0.0), (10.0, 0.0));
    line(&mut e, s, (10.0, 0.0), (10.0, 10.0));
    match e
        .execute(Command::SketchPattern {
            doc: 1,
            sketch: s,
            elements: vec![a],
            kind: wright_protocol::SketchPatternKind::Linear {
                direction: [num(1.0), num(0.0)],
                spacing: num(20.0),
                count: num(3.0),
            },
        })
        .unwrap()
    {
        CommandResult::SketchEdited { created, .. } => assert_eq!(created.len(), 2),
        r => panic!("unexpected result {r:?}"),
    }
    let snap = match e.execute(Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { mut entities, .. } => entities.remove(0),
        r => panic!("unexpected result {r:?}"),
    };
    let sketch = snap.sketch.unwrap();
    assert_eq!(sketch.elements.len(), 4);
}

#[test]
fn sketch_boolean_unions_and_subtracts_regions() {
    let mut e = engine();
    let a = new_sketch(&mut e, "a");
    e.execute(Command::AddSketchCircle {
        doc: 1,
        sketch: a,
        center: [num(0.0), num(0.0)],
        radius: num(10.0),
        construction: false,
    })
    .unwrap();
    let b = new_sketch(&mut e, "b");
    e.execute(Command::AddSketchCircle {
        doc: 1,
        sketch: b,
        center: [num(10.0), num(0.0)],
        radius: num(10.0),
        construction: false,
    })
    .unwrap();
    let union = match e
        .execute(Command::SketchBoolean {
            doc: 1,
            op: BooleanOp::Union,
            sketches: vec![a, b],
            name: Some("both".into()),
        })
        .unwrap()
    {
        CommandResult::SketchBuilt { sketch, closed_loops, .. } => {
            assert_eq!(closed_loops, 1);
            sketch
        },
        r => panic!("unexpected result {r:?}"),
    };
    let (_, v) = sketch_extrude(&mut e, union, 2.0);
    let overlap = 200.0 * (0.5f64).acos() - 5.0 * 300.0f64.sqrt();
    let expected = (2.0 * std::f64::consts::PI * 100.0 - overlap) * 2.0;
    assert!((v - expected).abs() / expected < 0.02, "union volume {v} vs {expected}");
    let diff = match e
        .execute(Command::SketchBoolean {
            doc: 1,
            op: BooleanOp::Difference,
            sketches: vec![a, b],
            name: Some("left".into()),
        })
        .unwrap()
    {
        CommandResult::SketchBuilt { sketch, .. } => sketch,
        r => panic!("unexpected result {r:?}"),
    };
    let (_, vd) = sketch_extrude(&mut e, diff, 2.0);
    assert!(vd > 100.0 && vd < v, "difference volume {vd}");
}

#[test]
fn text_becomes_extrudable_profiles() {
    let mut e = engine();
    let s = new_sketch(&mut e, "label");
    match e
        .execute(Command::AddSketchText {
            doc: 1,
            sketch: s,
            text: "HI".into(),
            origin: [num(0.0), num(0.0)],
            height: num(10.0),
            stroke: Some(num(1.2)),
            rotation_deg: None,
            construction: false,
        })
        .unwrap()
    {
        CommandResult::SketchEdited { created, .. } => assert!(!created.is_empty()),
        r => panic!("unexpected result {r:?}"),
    }
    let (_, v) = sketch_extrude(&mut e, s, 2.0);
    assert!(v > 0.0 && v < 200.0, "text volume {v}");
}

#[test]
fn split_halves_sum_to_the_original_volume() {
    let mut e = engine();
    let b = add_box(&mut e, [0.0, 0.0, 5.0], [40.0, 20.0, 10.0]);
    let (other, va, vb) = match e
        .execute(Command::Split {
            doc: 1,
            entity: b,
            plane: WorkPlane::Datum {
                plane: wright_protocol::DatumPlane::Yz,
                offset: Some(num(0.0)),
            },
            name: None,
            color: None,
        })
        .unwrap()
    {
        CommandResult::SolidSplit { other, volume, other_volume, .. } => {
            (other, volume, other_volume)
        },
        r => panic!("unexpected result {r:?}"),
    };
    assert!((va - 4000.0).abs() < 20.0, "{va}");
    assert!((vb - 4000.0).abs() < 20.0, "{vb}");
    assert_eq!(entity_ids(&mut e), vec![b, other]);
}

#[test]
fn offset_draft_thicken_rib_and_emboss_change_the_body() {
    let mut e = engine();
    let b = add_box(&mut e, [0.0, 0.0, 10.0], [40.0, 40.0, 20.0]);
    let base = volume_of(&mut e, b);
    match e
        .execute(Command::OffsetSolid { doc: 1, entity: b, distance: num(2.0) })
        .unwrap()
    {
        CommandResult::SolidModified { volume, .. } => assert!(volume > base, "{volume} vs {base}"),
        r => panic!("unexpected result {r:?}"),
    }
    e.execute(Command::Undo { doc: 1 }).unwrap();
    match e
        .execute(Command::Draft {
            doc: 1,
            entity: b,
            angle_deg: num(-10.0),
            plane: Some(WorkPlane::Datum {
                plane: wright_protocol::DatumPlane::Xy,
                offset: Some(num(0.0)),
            }),
        })
        .unwrap()
    {
        CommandResult::SolidModified { volume, .. } => assert!(volume < base, "{volume} vs {base}"),
        r => panic!("unexpected result {r:?}"),
    }
    e.execute(Command::Undo { doc: 1 }).unwrap();

    // Thicken a profile into a plate.
    let s = new_sketch(&mut e, "gasket");
    e.execute(Command::AddSketchCircle {
        doc: 1,
        sketch: s,
        center: [num(0.0), num(0.0)],
        radius: num(10.0),
        construction: false,
    })
    .unwrap();
    match e
        .execute(Command::Thicken {
            doc: 1,
            sketch: s,
            thickness: num(2.0),
            name: None,
            color: None,
        })
        .unwrap()
    {
        CommandResult::SolidBuilt { volume, kind, .. } => {
            assert_eq!(kind, "thicken");
            assert!(volume > 600.0, "{volume}");
        },
        r => panic!("unexpected result {r:?}"),
    }

    // Rib along a line on the top face, unioned into the box.
    let r = new_sketch(&mut e, "web");
    match e
        .execute(Command::AddSketch {
            doc: 1,
            name: "web".into(),
            plane: Some(SketchPlane::Datum {
                plane: wright_protocol::DatumPlane::Xy,
                offset: Some(num(20.0)),
            }),
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => {
            line(&mut e, entity, (-10.0, 0.0), (10.0, 0.0));
            match e
                .execute(Command::Rib {
                    doc: 1,
                    sketch: entity,
                    thickness: num(2.0),
                    distance: num(5.0),
                    entity: Some(b),
                    name: None,
                    color: None,
                })
                .unwrap()
            {
                CommandResult::SolidModified { volume, operation, .. } => {
                    assert_eq!(operation, "rib");
                    assert!(volume > base, "{volume}");
                },
                r => panic!("unexpected result {r:?}"),
            }
        },
        r => panic!("unexpected result {r:?}"),
    }
    e.execute(Command::Undo { doc: 1 }).unwrap();
    let _ = r;

    // Emboss a disc on the top face, then engrave it.
    let top = new_sketch(&mut e, "badge");
    match e
        .execute(Command::AddSketch {
            doc: 1,
            name: "badge".into(),
            plane: Some(SketchPlane::Datum {
                plane: wright_protocol::DatumPlane::Xy,
                offset: Some(num(20.0)),
            }),
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => {
            e.execute(Command::AddSketchCircle {
                doc: 1,
                sketch: entity,
                center: [num(0.0), num(0.0)],
                radius: num(5.0),
                construction: false,
            })
            .unwrap();
            match e
                .execute(Command::Emboss {
                    doc: 1,
                    entity: b,
                    sketch: entity,
                    height: num(3.0),
                    engrave: false,
                })
                .unwrap()
            {
                CommandResult::SolidModified { volume, operation, .. } => {
                    assert_eq!(operation, "emboss");
                    assert!(volume > base, "{volume} vs {base}");
                },
                r => panic!("unexpected result {r:?}"),
            }
            match e
                .execute(Command::Emboss {
                    doc: 1,
                    entity: b,
                    sketch: entity,
                    height: num(3.0),
                    engrave: true,
                })
                .unwrap()
            {
                CommandResult::SolidModified { volume, operation, .. } => {
                    assert_eq!(operation, "engrave");
                    assert!(volume < base, "{volume} vs {base}");
                },
                r => panic!("unexpected result {r:?}"),
            }
        },
        r => panic!("unexpected result {r:?}"),
    }
    let _ = top;
}

#[test]
fn variable_partial_fillets_and_asymmetric_chamfers_build_solids() {
    let mut e = engine();
    let b = add_box(&mut e, [0.0, 0.0, 5.0], [40.0, 40.0, 10.0]);
    match e
        .execute(Command::Fillet {
            doc: 1,
            entity: b,
            radius: num(2.0),
            radius_end: Some(num(4.0)),
            extent: None,
            edges: None,
            min_angle_deg: None,
            segments: None,
            dry_run: false,
        })
        .unwrap()
    {
        CommandResult::EntityModified { volume, .. } => assert!(volume > 0.0),
        r => panic!("unexpected result {r:?}"),
    }
    let check = e.execute(Command::Validate { doc: 1, entities: None, min_wall_mm: None, overhang_angle_deg: None, layer_height_mm: None, min_feature_mm: None, bridge_angle_deg: None }).unwrap();
    let _ = check;

    let b2 = add_box(&mut e, [80.0, 0.0, 5.0], [40.0, 40.0, 10.0]);
    match e
        .execute(Command::Chamfer {
            doc: 1,
            entity: b2,
            distance: num(2.0),
            distance2: Some(num(5.0)),
            edges: None,
            min_angle_deg: None,
            dry_run: false,
        })
        .unwrap()
    {
        CommandResult::EntityModified { volume, .. } => assert!(volume > 0.0),
        r => panic!("unexpected result {r:?}"),
    }

    let b3 = add_box(&mut e, [160.0, 0.0, 5.0], [40.0, 40.0, 10.0]);
    match e
        .execute(Command::Fillet {
            doc: 1,
            entity: b3,
            radius: num(2.0),
            radius_end: None,
            extent: Some([0.0, 0.5]),
            edges: Some(EdgeFilter { direction: Some([0.0, 0.0, 1.0]), ..Default::default() }),
            min_angle_deg: None,
        
            segments: None,
            dry_run: false,})
        .unwrap()
    {
        CommandResult::EntityModified { edges, volume, .. } => {
            assert_eq!(edges, 4);
            assert!(volume > 0.0);
        },
        r => panic!("unexpected result {r:?}"),
    }
}

#[test]
fn loft_through_profiles_with_holes_keeps_the_hole() {
    let mut e = engine();
    let a = new_sketch(&mut e, "a");
    for (p, q) in [
        ((-20.0, -20.0), (20.0, -20.0)),
        ((20.0, -20.0), (20.0, 20.0)),
        ((20.0, 20.0), (-20.0, 20.0)),
        ((-20.0, 20.0), (-20.0, -20.0)),
    ] {
        line(&mut e, a, p, q);
    }
    e.execute(Command::AddSketchCircle {
        doc: 1,
        sketch: a,
        center: [num(0.0), num(0.0)],
        radius: num(6.0),
        construction: false,
    })
    .unwrap();
    let b = match e
        .execute(Command::AddSketch {
            doc: 1,
            name: "b".into(),
            plane: Some(SketchPlane::Datum {
                plane: wright_protocol::DatumPlane::Xy,
                offset: Some(num(20.0)),
            }),
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    for (p, q) in [
        ((-20.0, -20.0), (20.0, -20.0)),
        ((20.0, -20.0), (20.0, 20.0)),
        ((20.0, 20.0), (-20.0, 20.0)),
        ((-20.0, 20.0), (-20.0, -20.0)),
    ] {
        line(&mut e, b, p, q);
    }
    e.execute(Command::AddSketchCircle {
        doc: 1,
        sketch: b,
        center: [num(0.0), num(0.0)],
        radius: num(6.0),
        construction: false,
    })
    .unwrap();
    let volume = match e
        .execute(Command::Loft {
            doc: 1,
            sketches: vec![a, b],
            segments: Some(48),
            name: None,
            color: None,
        })
        .unwrap()
    {
        CommandResult::SolidBuilt { volume, .. } => volume,
        r => panic!("unexpected result {r:?}"),
    };
    let solid = 40.0 * 40.0 * 20.0;
    assert!(volume > solid * 0.7 && volume < solid, "loft volume {volume}");
}

#[test]
fn sweep_twist_and_taper_are_deterministic_solids() {
    let mut e = engine();
    let s = new_sketch(&mut e, "profile");
    for (p, q) in [
        ((-5.0, -5.0), (5.0, -5.0)),
        ((5.0, -5.0), (5.0, 5.0)),
        ((5.0, 5.0), (-5.0, 5.0)),
        ((-5.0, 5.0), (-5.0, -5.0)),
    ] {
        line(&mut e, s, p, q);
    }
    let path = wright_protocol::SweepPath::Polyline {
        points: vec![
            [num(0.0), num(0.0), num(0.0)],
            [num(0.0), num(0.0), num(20.0)],
        ],
        closed: false,
    };
    let volume = match e
        .execute(Command::Sweep {
            doc: 1,
            sketch: s,
            path: path.clone(),
            segments: None,
            frame: SweepFrame::Transport,
            frame_up: None,
            twist_deg: Some(num(90.0)),
            scale_end: Some(num(0.5)),
            name: None,
            color: None,
        })
        .unwrap()
    {
        CommandResult::SolidBuilt { volume, .. } => volume,
        r => panic!("unexpected result {r:?}"),
    };
    assert!(volume > 600.0 && volume < 1500.0, "tapered volume {volume}");
    let again = match e
        .execute(Command::Sweep {
            doc: 1,
            sketch: s,
            path,
            segments: None,
            frame: SweepFrame::Transport,
            frame_up: None,
            twist_deg: Some(num(90.0)),
            scale_end: Some(num(0.5)),
            name: None,
            color: None,
        })
        .unwrap()
    {
        CommandResult::SolidBuilt { volume, .. } => volume,
        r => panic!("unexpected result {r:?}"),
    };
    assert!((again - volume).abs() < 1e-6, "replay must be deterministic");
}

#[test]
fn the_m27_vocabulary_survives_save_and_replay() {
    let mut e = engine();
    let plate = add_box(&mut e, [0.0, 0.0, 5.0], [40.0, 40.0, 10.0]);
    let s = new_sketch(&mut e, "cap");
    e.execute(Command::AddSketchEllipse {
        doc: 1,
        sketch: s,
        center: [num(0.0), num(0.0)],
        rx: num(12.0),
        ry: num(7.0),
        rotation_deg: Some(num(20.0)),
        start_deg: None,
        end_deg: None,
        construction: false,
    })
    .unwrap();
    e.execute(Command::AddSketchText {
        doc: 1,
        sketch: s,
        text: "OK".into(),
        origin: [num(-10.0), num(-12.0)],
        height: num(5.0),
        stroke: None,
        rotation_deg: None,
        construction: true,
    })
    .unwrap();
    e.execute(Command::Extrude {
        doc: 1,
        sketch: s,
        distance: num(4.0),
        name: None,
        color: None,
    })
    .unwrap();
    e.execute(Command::Split {
        doc: 1,
        entity: plate,
        plane: WorkPlane::Datum {
            plane: wright_protocol::DatumPlane::Yz,
            offset: Some(num(0.0)),
        },
        name: None,
        color: None,
    })
    .unwrap();
    e.execute(Command::Draft {
        doc: 1,
        entity: plate,
        angle_deg: num(-3.0),
        plane: None,
    })
    .unwrap();

    let before = entity_ids(&mut e);
    let snapshots: Vec<EntitySnapshot> =
        before.iter().map(|id| entity_snapshot(&mut e, *id)).collect();
    let (path, path_s) = temp_file("wright_m27.wcad");
    e.execute(Command::SaveDocument { doc: 1, path: path_s.clone(), source: None }).unwrap();

    let mut reopened = Engine::new();
    reopened
        .execute(Command::OpenDocument { path: path_s.clone(), name: None })
        .unwrap();
    assert_eq!(entity_ids(&mut reopened), before);
    for (id, old) in before.iter().zip(snapshots) {
        let new = entity_snapshot(&mut reopened, *id);
        assert_eq!(new.mesh.as_ref().unwrap().indices, old.mesh.as_ref().unwrap().indices, "entity {id} replayed differently");
        for (a, b) in new.mesh.as_ref().unwrap().positions.iter().zip(&old.mesh.as_ref().unwrap().positions) {
            assert_eq!(a, b, "entity {id} moved on reopen");
        }
    }
    let _ = std::fs::remove_file(&path);
}


#[test]
fn workspace_engine_confines_file_commands() {
    let root = std::env::temp_dir().join(format!("wright-engine-workspace-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&root);
    let ws = crate::Workspace::rooted(&root).unwrap();

    let mut e = Engine::new().with_workspace(ws);
    match e.execute(Command::Initialize).unwrap() {
        wright_protocol::CommandResult::Initialized { workspace_root, .. } => {
            assert_eq!(
                workspace_root.as_deref(),
                Some(root.canonicalize().unwrap().to_string_lossy().as_ref())
            );
        },
        other => panic!("unexpected initialize result: {other:?}"),
    }
    e.execute(Command::CreateDocument { name: "confined".into(), doc: None, units: None }).unwrap();
    e.execute(Command::AddBox {
        doc: 1,
        name: "box".into(),
        center: vec3(0.0),
        size: vec3(10.0),
        color: None,
    })
    .unwrap();

    // Relative save lands in the workspace (and creates the directory).
    e.execute(Command::SaveDocument {
        doc: 1,
        path: "models/part.wcad".into(),
        source: None,
    })
    .unwrap();
    assert!(root.join("models/part.wcad").is_file());

    // Relative open round-trips through the same policy.
    e.execute(Command::OpenDocument { path: "models/part.wcad".into(), name: None })
        .unwrap();

    // Exports use the same policy and create their directory.
    e.execute(Command::ExportStl {
        doc: 1,
        path: "exports/part.stl".into(),
        entities: None,
        config: None,
    })
    .unwrap();
    assert!(root.join("exports/part.stl").is_file());

    // Anything that leaves the project is rejected before I/O.
    for path in ["../escape.wcad", "/tmp/escape.wcad", "models/../../escape.wcad"] {
        assert!(
            e.execute(Command::SaveDocument { doc: 1, path: path.into(), source: None }).is_err(),
            "save accepted '{path}'"
        );
        assert!(
            e.execute(Command::ExportStl {
                doc: 1,
                path: path.into(),
                entities: None,
                config: None,
            })
            .is_err(),
            "export accepted '{path}'"
        );
    }
    assert!(!std::path::Path::new("/tmp/escape.wcad").exists());

    let _ = std::fs::remove_dir_all(&root);
}

#[test]
fn updating_or_removing_a_named_datum_replays_dependents() {
    let mut e = engine();
    let top_plane = |z: f64| wright_protocol::DatumKind::Plane {
        origin: [num(0.0), num(0.0), num(z)],
        normal: [num(0.0), num(0.0), num(1.0)],
        x_axis: Some([num(1.0), num(0.0), num(0.0)]),
    };
    e.execute(Command::SetDatum {
        doc: 1,
        name: "top".into(),
        description: None,
        datum: top_plane(0.0),
    })
    .unwrap();
    let s = add_sketch_on(&mut e, "on-top", SketchPlane::Named { name: "top".into() });
    add_line(&mut e, s, [-5.0, -5.0], [5.0, -5.0]);
    add_line(&mut e, s, [5.0, -5.0], [5.0, 5.0]);
    add_line(&mut e, s, [5.0, 5.0], [-5.0, 5.0]);
    add_line(&mut e, s, [-5.0, 5.0], [-5.0, -5.0]);
    let solid = match e
        .execute(Command::Extrude {
            doc: 1,
            sketch: s,
            distance: num(2.0),
            name: Some("tab".into()),
            color: None,
        })
        .unwrap()
    {
        CommandResult::SolidCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    let bbox_z = |e: &mut Engine| match e.execute(Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { entities, .. } => {
            let b = entities.iter().find(|x| x.id == solid).unwrap().world_bbox;
            (b.min[2], b.max[2])
        },
        r => panic!("unexpected result {r:?}"),
    };
    let before = bbox_z(&mut e);
    assert!((before.0 - 0.0).abs() < 1e-5 && (before.1 - 2.0).abs() < 1e-5, "{before:?}");

    // A live datum update must move the sketch and everything built from it.
    e.execute(Command::SetDatum {
        doc: 1,
        name: "top".into(),
        description: None,
        datum: top_plane(25.0),
    })
    .unwrap();
    let moved = bbox_z(&mut e);
    assert!((moved.0 - 25.0).abs() < 1e-5 && (moved.1 - 27.0).abs() < 1e-5, "{moved:?}");
    let live_sig = scene_sig(&e);
    let (_, wcad) = temp_file("wright_datum_update.wcad");
    e.execute(Command::SaveDocument { doc: 1, path: wcad.clone(), source: None })
        .unwrap();
    let mut opened = Engine::new();
    opened.execute(Command::OpenDocument { path: wcad, name: None }).unwrap();
    let opened_sig = validate::scene_signature(opened.docs[&1].entities());
    assert_eq!(live_sig, opened_sig, "live scene and reopened replay must agree");
    let opened_z = bbox_z(&mut opened);
    assert!((opened_z.0 - 25.0).abs() < 1e-5 && (opened_z.1 - 27.0).abs() < 1e-5, "{opened_z:?}");

    // Removing a datum that dependent geometry still needs fails cleanly and
    // leaves both the datum and the scene unchanged.
    let err = e
        .execute(Command::RemoveDatum { doc: 1, name: "top".into() })
        .unwrap_err();
    assert!(err.to_string().contains("no datum 'top'"), "{err}");
    assert_eq!(scene_sig(&e), live_sig);
    match e.execute(Command::GetDatums { doc: 1 }).unwrap() {
        CommandResult::Datums { datums, .. } => assert!(datums.iter().any(|d| d.name == "top")),
        r => panic!("unexpected result {r:?}"),
    }

    // An unreferenced datum can be removed, and removal replays cleanly.
    e.execute(Command::SetDatum {
        doc: 1,
        name: "unused".into(),
        description: None,
        datum: wright_protocol::DatumKind::Point {
            position: [num(1.0), num(2.0), num(3.0)],
        },
    })
    .unwrap();
    e.execute(Command::RemoveDatum { doc: 1, name: "unused".into() }).unwrap();
    assert_eq!(scene_sig(&e), live_sig);
}

#[test]
fn base_suppression_survives_save_open_without_configs_and_parameter_edit() {
    let mut e = engine();
    let id = add_box(&mut e, [0.0; 3], [10.0; 3]);
    e.execute(Command::Fillet {
        doc: 1,
        entity: id,
        radius: num(1.0),
        radius_end: None,
        extent: None,
        edges: None,
        min_angle_deg: None,
        segments: None,
        dry_run: false,
    })
    .unwrap();
    match e
        .execute(Command::Suppress { doc: 1, steps: vec![1], suppress: true })
        .unwrap()
    {
        CommandResult::SuppressionChanged { suppressed, .. } => assert_eq!(suppressed, vec![1]),
        r => panic!("unexpected result {r:?}"),
    }
    let volume = volume_of(&mut e, id);
    let sig = scene_sig(&e);
    let (_, wcad) = temp_file("wright_base_suppressed.wcad");
    e.execute(Command::SaveDocument { doc: 1, path: wcad.clone(), source: None })
        .unwrap();

    let mut opened = Engine::new();
    opened.execute(Command::OpenDocument { path: wcad.clone(), name: None }).unwrap();
    assert_eq!(program_of(&mut opened).1, vec![1]);
    assert_eq!(validate::scene_signature(opened.docs[&1].entities()), sig);
    assert!((volume_of(&mut opened, id) - volume).abs() < 1e-6);

    // An unrelated parameter edit triggers a replay; the suppressed fillet
    // must stay suppressed instead of silently coming back.
    opened
        .execute(Command::SetParameter {
            doc: 1,
            name: "unused".into(),
            value: num(42.0),
            description: None,
            min: None,
            max: None,
            step: None,
            unit: None,
            derived: false,
        })
        .unwrap();
    assert_eq!(program_of(&mut opened).1, vec![1]);
    assert!((volume_of(&mut opened, id) - volume).abs() < 1e-6);
    assert_eq!(validate::scene_signature(opened.docs[&1].entities()), sig);

    // The suppressed base set also persists through another save/open.
    let (_, wcad2) = temp_file("wright_base_suppressed_again.wcad");
    opened.execute(Command::SaveDocument { doc: 1, path: wcad2.clone(), source: None })
        .unwrap();
    let mut reopened = Engine::new();
    reopened.execute(Command::OpenDocument { path: wcad2, name: None }).unwrap();
    assert_eq!(program_of(&mut reopened).1, vec![1]);
    assert!((volume_of(&mut reopened, id) - volume).abs() < 1e-6);
}

#[test]
fn non_finite_scalars_and_expressions_are_rejected() {
    let mut e = engine();
    let err = e
        .execute(Command::AddBox {
            doc: 1,
            name: "huge".into(),
            center: vec3(0.0),
            size: [num(1e308), num(1.0), num(1.0)],
            color: None,
        })
        .unwrap_err();
    assert!(err.to_string().contains("32-bit float"), "{err}");
    match e.execute(Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { entities, .. } => assert!(entities.is_empty()),
        r => panic!("unexpected result {r:?}"),
    }

    let err = e
        .execute(Command::AddBox {
            doc: 1,
            name: "overflow".into(),
            center: vec3(0.0),
            size: [Scalar::Expression("1e999".into()), num(1.0), num(1.0)],
            color: None,
        })
        .unwrap_err();
    assert!(
        err.to_string().contains("non-finite") || err.to_string().contains("not finite"),
        "{err}"
    );

    let id = add_box(&mut e, [0.0; 3], [10.0; 3]);
    // A binary arithmetic overflow/NaN must be rejected centrally too.
    set_num(&mut e, "huge", 1e308);
    for expr in ["huge*2", "huge+huge", "1e999-1e999"] {
        let err = e
            .execute(Command::Transform {
                doc: 1,
                entity: id,
                translation: None,
                rotation_deg: None,
                scale: Some(vec3_expr(expr)),
                compose: false,
            pivot: None,
            })
            .unwrap_err();
        assert!(
            err.to_string().contains("non-finite") || err.to_string().contains("not finite"),
            "{expr}: {err}"
        );
    }
    match e.execute(Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { entities, .. } => {
            let e = entities.iter().find(|x| x.id == id).unwrap();
            assert_eq!(e.scale, [1.0, 1.0, 1.0], "failed transforms must not stick");
            assert!(e.mesh.as_ref().unwrap().positions.iter().flatten().all(|v| v.is_finite()));
            assert!(e.world_bbox.min.iter().chain(&e.world_bbox.max).all(|v| v.is_finite()));
        },
        r => panic!("unexpected result {r:?}"),
    }
}

fn vec3_expr(expr: &str) -> SVec3 {
    [
        Scalar::Expression(expr.into()),
        Scalar::Expression(expr.into()),
        Scalar::Expression(expr.into()),
    ]
}

#[test]
fn exports_reject_non_finite_empty_or_collapsed_geometry_without_files() {
    // Non-finite geometry, even if it reaches an entity (e.g. from a crafted
    // snapshot or a direct state mutation), must fail every 3D export before
    // any output file is written.
    let mut e = engine();
    let id = add_box(&mut e, [0.0; 3], [10.0; 3]);
    e.docs
        .get_mut(&1)
        .unwrap()
        .state
        .entities
        .get_mut(&id)
        .unwrap()
        .mesh
        .positions[0][0] = f32::INFINITY;
    let stl_path = temp_file("wright_reject_inf.stl").0;
    let three_path = temp_file("wright_reject_inf.3mf").0;
    let step_path = temp_file("wright_reject_inf.step").0;
    for p in [&stl_path, &three_path, &step_path] {
        let _ = std::fs::remove_file(p);
    }
    assert!(e
        .execute(Command::ExportStl {
            doc: 1,
            path: stl_path.to_string_lossy().into_owned(),
            entities: None,
            config: None,
        })
        .is_err());
    assert!(e
        .execute(Command::Export3mf {
            doc: 1,
            path: three_path.to_string_lossy().into_owned(),
            entities: None,
            config: None,
        })
        .is_err());
    assert!(e
        .execute(Command::ExportStep {
            doc: 1,
            path: step_path.to_string_lossy().into_owned(),
            entities: None,
            config: None,
        })
        .is_err());
    assert!(!stl_path.exists() && !three_path.exists() && !step_path.exists());

    // Empty geometry is rejected too.
    let mut empty = engine();
    let id = add_box(&mut empty, [0.0; 3], [10.0; 3]);
    empty
        .docs
        .get_mut(&1)
        .unwrap()
        .state
        .entities
        .get_mut(&id)
        .unwrap()
        .mesh
        .indices
        .clear();
    let path = temp_file("wright_reject_empty.stl").0;
    let _ = std::fs::remove_file(&path);
    assert!(empty
        .execute(Command::ExportStl {
            doc: 1,
            path: path.to_string_lossy().into_owned(),
            entities: None,
            config: None,
        })
        .is_err());
    assert!(!path.exists());

    // Collapsed geometry (a zero-area triangle / zero scale) is rejected by
    // STL, 3MF and STEP rather than succeeding with an empty/broken file.
    let mut collapsed = engine();
    collapsed
        .execute(Command::AddMesh {
            doc: 1,
            name: "line".into(),
            positions: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]],
            indices: vec![0, 1, 2],
            smooth_angle_deg: None,
            color: None,
        })
        .unwrap();
    for suffix in ["stl", "3mf", "step"] {
        let path = temp_file(&format!("wright_reject_collapsed.{suffix}")).0;
        let _ = std::fs::remove_file(&path);
        let path_s = path.to_string_lossy().into_owned();
        let result = match suffix {
            "stl" => collapsed.execute(Command::ExportStl {
                doc: 1,
                path: path_s,
                entities: None,
                config: None,
            }),
            "3mf" => collapsed.execute(Command::Export3mf {
                doc: 1,
                path: path_s,
                entities: None,
                config: None,
            }),
            _ => collapsed.execute(Command::ExportStep {
                doc: 1,
                path: path_s,
                entities: None,
                config: None,
            }),
        };
        let err = result.expect_err(suffix);
        assert!(err.to_string().contains("collapsed"), "{suffix}: {err}");
        assert!(!path.exists(), "{suffix} wrote a file for collapsed geometry");
    }
}

#[test]
fn hostile_expressions_and_tessellation_return_errors_without_poisoning_the_engine() {
    let mut e = engine();
    let nested = format!("{}1{}", "(".repeat(50_000), ")".repeat(50_000));
    let flat = format!("{}1", "1+".repeat(50_000));
    for expression in [nested, flat, "1e999".into()] {
        let err = e
            .execute(Command::AddBox {
                doc: 1,
                name: "bad".into(),
                center: vec3(0.0),
                size: [Scalar::Expression(expression), num(1.0), num(1.0)],
                color: None,
            })
            .unwrap_err();
        assert!(err.to_string().contains("invalid parameters"), "{err}");
    }
    for (sphere, segments) in [(true, 100_000u32), (false, 100_000u32)] {
        let command = if sphere {
            Command::AddSphere {
                doc: 1,
                name: "big".into(),
                center: vec3(0.0),
                radius: num(5.0),
                segments: Some(segments),
                color: None,
            }
        } else {
            Command::AddCylinder {
                doc: 1,
                name: "big".into(),
                center: vec3(0.0),
                radius: num(5.0),
                height: num(10.0),
                segments: Some(segments),
                color: None,
            }
        };
        let err = e.execute(command).unwrap_err().to_string();
        assert!(err.contains("segments") && err.contains("limit"), "{err}");
    }
    // The document is still healthy and serves ordinary commands.
    let id = add_box(&mut e, [0.0; 3], [10.0; 3]);
    assert!(id > 0);
}

#[test]
fn default_solid_and_sketch_colors_are_consistent_across_paths() {
    let mut e = engine();
    let primitive = add_box(&mut e, [0.0; 3], [10.0; 3]);
    let sketch = add_sketch(&mut e, "disc");
    e.execute(Command::AddSketchCircle {
        doc: 1,
        sketch,
        center: [num(0.0), num(0.0)],
        radius: num(5.0),
        construction: false,
    })
    .unwrap();
    let extruded = match e
        .execute(Command::Extrude {
            doc: 1,
            sketch,
            distance: num(4.0),
            name: Some("cylinder".into()),
            color: None,
        })
        .unwrap()
    {
        CommandResult::SolidCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    let imported = match e
        .execute(Command::AddMesh {
            doc: 1,
            name: "tetra".into(),
            positions: vec![
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.0, 0.0, 1.0],
            ],
            indices: vec![0, 1, 2, 0, 3, 1, 0, 2, 3, 1, 3, 2],
            smooth_angle_deg: None,
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };

    match e.execute(Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { entities, .. } => {
            let color_of = |id: EntityId| {
                entities.iter().find(|x| x.id == id).expect("entity in scene").color
            };
            assert_eq!(color_of(primitive), DEFAULT_SOLID_COLOR);
            assert_eq!(color_of(extruded), DEFAULT_SOLID_COLOR);
            assert_eq!(color_of(imported), DEFAULT_SOLID_COLOR);
            assert_eq!(color_of(sketch), DEFAULT_SKETCH_COLOR);
        },
        r => panic!("unexpected result {r:?}"),
    }
}

#[test]
fn display_units_convert_reports_but_not_geometry_or_program() {
    let mut e = engine();
    let id = add_box(&mut e, [0.0, 0.0, 12.7], [25.4, 25.4, 25.4]);

    // Default is millimeters.
    match e.execute(Command::GetUnits { doc: 1 }).unwrap() {
        CommandResult::Units { doc, units } => {
            assert_eq!(doc, 1);
            assert_eq!(units, LengthUnit::Millimeter);
        },
        r => panic!("unexpected result {r:?}"),
    }
    match e.execute(Command::ListDocuments).unwrap() {
        CommandResult::Documents { docs } => {
            assert_eq!(docs[0].units, LengthUnit::Millimeter);
        },
        r => panic!("unexpected result {r:?}"),
    }

    let before = match e.execute(Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { entities, .. } => serde_json::to_string(&entities).unwrap(),
        r => panic!("unexpected result {r:?}"),
    };

    match e.execute(Command::SetUnits { doc: 1, units: LengthUnit::Inch }).unwrap() {
        CommandResult::UnitsSet { doc, units } => {
            assert_eq!(doc, 1);
            assert_eq!(units, LengthUnit::Inch);
        },
        r => panic!("unexpected result {r:?}"),
    }
    match e.execute(Command::GetUnits { doc: 1 }).unwrap() {
        CommandResult::Units { units, .. } => assert_eq!(units, LengthUnit::Inch),
        r => panic!("unexpected result {r:?}"),
    }
    match e.execute(Command::GetScene { doc: 1, include_meshes: true, include_hidden: true, since: None }).unwrap() {
        CommandResult::Scene { units, entities, .. } => {
            assert_eq!(units, LengthUnit::Inch);
            assert_eq!(
                serde_json::to_string(&entities).unwrap(),
                before,
                "scene geometry must stay canonical millimeters"
            );
        },
        r => panic!("unexpected result {r:?}"),
    }
    match e.execute(Command::ListDocuments).unwrap() {
        CommandResult::Documents { docs } => assert_eq!(docs[0].units, LengthUnit::Inch),
        r => panic!("unexpected result {r:?}"),
    }
    match e.execute(Command::GetProgram { doc: 1 }).unwrap() {
        CommandResult::Program { units, program, .. } => {
            assert_eq!(units, LengthUnit::Inch);
            match &program[0] {
                Command::AddBox { size, .. } => match &size[0] {
                    Scalar::Number(v) => assert_eq!(*v, 25.4),
                    other => panic!("unexpected program scalar {other:?}"),
                },
                other => panic!("unexpected program step {other:?}"),
            }
        },
        r => panic!("unexpected result {r:?}"),
    }

    // Distance 25.4 mm = 1 in; positions and delta convert too.
    match e
        .execute(Command::Measure {
            doc: 1,
            a: MeasureTarget::Point { point: [0.0, 0.0, 0.0] },
            b: Some(MeasureTarget::Point { point: [25.4, 0.0, 0.0] }),
            plane: None,
        })
        .unwrap()
    {
        CommandResult::Measured(report) => {
            assert_eq!(report.units, LengthUnit::Inch);
            assert!((report.distance.unwrap() - 1.0).abs() < 1e-12);
            assert_eq!(report.delta.unwrap(), [1.0, 0.0, 0.0]);
        },
        r => panic!("unexpected result {r:?}"),
    }

    // Validation: 25.4 mm cube = 1 in³ and ±0.5 in bbox.
    match e.execute(Command::Validate { doc: 1, entities: None, min_wall_mm: None, overhang_angle_deg: None, layer_height_mm: None, min_feature_mm: None, bridge_angle_deg: None }).unwrap() {
        CommandResult::Validated { units, totals, solids, .. } => {
            assert_eq!(units, LengthUnit::Inch);
            assert!((totals.volume - 1.0).abs() < 1e-5, "{}", totals.volume);
            assert!((solids[0].volume - 1.0).abs() < 1e-5);
            let bbox = solids[0].bbox;
            assert!((bbox.min[2] - 0.0).abs() < 1e-5, "{bbox:?}");
            assert!((bbox.max[2] - 1.0).abs() < 1e-5, "{bbox:?}");
        },
        r => panic!("unexpected result {r:?}"),
    }

    // Mass properties: volume 1 in³, surface area 6 in², centroid inches.
    match e
        .execute(Command::MassProperties {
            doc: 1,
            entities: Some(vec![id]),
            material: None,
            density_g_cm3: None,
        })
        .unwrap()
    {
        CommandResult::MassPropertiesMeasured(report) => {
            assert_eq!(report.units, LengthUnit::Inch);
            assert!((report.solids[0].volume - 1.0).abs() < 1e-5);
            assert!((report.solids[0].surface_area - 6.0).abs() < 1e-5);
            assert!(report.solids[0].mass_g.is_none());
        },
        r => panic!("unexpected result {r:?}"),
    }

    // BOM converts volume/area but keeps mass and cost untouched.
    match e.execute(Command::BillOfMaterials { doc: 1 }).unwrap() {
        CommandResult::Bom { units, total_volume, total_surface_area, .. } => {
            assert_eq!(units, LengthUnit::Inch);
            assert!((total_volume - 1.0).abs() < 1e-5);
            assert!((total_surface_area - 6.0).abs() < 1e-5);
        },
        r => panic!("unexpected result {r:?}"),
    }

    // Fit table (0.40 mm free clearance) displays in inches.
    match e
        .execute(Command::Fit {
            doc: 1,
            class: FitClass::Free,
            nominal_mm: Some(25.4),
            hole_mm: None,
            material: None,
            printer_tolerance_mm: None,
            hole_shrink_mm: Some(0.0),
            elephant_foot_mm: None,
        })
        .unwrap()
    {
        CommandResult::FitComputed { report, .. } => {
            assert_eq!(report.units, LengthUnit::Inch);
            assert!((report.classes[0].radial_clearance_mm - 0.4 / 25.4).abs() < 1e-12);
            assert!((report.modeled_hole_mm.unwrap() - (25.4 + 0.8) / 25.4).abs() < 1e-12);
        },
        r => panic!("unexpected result {r:?}"),
    }

    // Undo restores the unit choice without touching the model.
    e.execute(Command::Undo { doc: 1 }).unwrap();
    match e.execute(Command::GetUnits { doc: 1 }).unwrap() {
        CommandResult::Units { units, .. } => assert_eq!(units, LengthUnit::Millimeter),
        r => panic!("unexpected result {r:?}"),
    }
    // Clear resets units too.
    e.execute(Command::SetUnits { doc: 1, units: LengthUnit::Centimeter }).unwrap();
    e.execute(Command::ClearDocument { doc: 1 }).unwrap();
    match e.execute(Command::GetUnits { doc: 1 }).unwrap() {
        CommandResult::Units { units, .. } => assert_eq!(units, LengthUnit::Millimeter),
        r => panic!("unexpected result {r:?}"),
    }
}

#[test]
fn display_units_round_trip_in_wcad_and_drive_drawing_text() {
    let mut e = engine();
    add_box(&mut e, [0.0, 0.0, 12.7], [25.4, 25.4, 25.4]);
    e.execute(Command::SetUnits { doc: 1, units: LengthUnit::Inch }).unwrap();

    let dir = std::env::temp_dir();
    let stem = format!("wright_units_{}", std::process::id());
    let path = dir.join(format!("{stem}.wcad")).to_string_lossy().into_owned();
    let path2 = dir.join(format!("{stem}_2.wcad")).to_string_lossy().into_owned();
    let svg = dir.join(format!("{stem}.svg")).to_string_lossy().into_owned();

    e.execute(Command::SaveDocument { doc: 1, path: path.clone(), source: None }).unwrap();
    let text = std::fs::read_to_string(&path).unwrap();
    assert!(text.contains("\"units\": \"in\""), "{text}");

    let mut reopened = Engine::new();
    match reopened.execute(Command::OpenDocument { path: path.clone(), name: None }).unwrap() {
        CommandResult::DocumentOpened { doc, units, commands, .. } => {
            assert_eq!(doc, 1);
            assert_eq!(units, LengthUnit::Inch);
            assert_eq!(commands, 1);
        },
        r => panic!("unexpected result {r:?}"),
    }
    match reopened.execute(Command::GetUnits { doc: 1 }).unwrap() {
        CommandResult::Units { units, .. } => assert_eq!(units, LengthUnit::Inch),
        r => panic!("unexpected result {r:?}"),
    }
    // Save -> open -> save is byte-identical with a non-mm unit.
    reopened.execute(Command::SaveDocument { doc: 1, path: path2.clone(), source: None }).unwrap();
    assert_eq!(std::fs::read(&path).unwrap(), std::fs::read(&path2).unwrap());

    // Drawing labels use inches and the title block names the unit.
    reopened
        .execute(Command::ExportDrawing {
            doc: 1,
            path: svg.clone(),
            format: DrawingFormat::Svg,
            views: None,
            scale: None,
            hidden_lines: None,
            dimensions: None,
            balloons: None,
            bom: None,
            title: Some("inch block".into()),
            annotations: None,
            revisions: None,
            sheets: None,
            config: None,
        })
        .unwrap();
    let sheet = std::fs::read_to_string(&svg).unwrap();
    assert!(sheet.contains("UNITS in"), "{sheet}");
    assert!(!sheet.contains("UNITS mm"), "{sheet}");
    assert!(sheet.contains(">1</text>"), "25.4 mm must dimension as 1 in");

    let _ = std::fs::remove_file(path);
    let _ = std::fs::remove_file(path2);
    let _ = std::fs::remove_file(svg);
}

#[test]
fn length_unit_aliases_and_invalid_units() {
    assert_eq!(LengthUnit::parse("inch").unwrap(), LengthUnit::Inch);
    assert_eq!(LengthUnit::parse(" Inches ").unwrap(), LengthUnit::Inch);
    assert_eq!(LengthUnit::parse("millimeters").unwrap(), LengthUnit::Millimeter);
    assert_eq!(LengthUnit::parse("metre").unwrap(), LengthUnit::Meter);
    assert_eq!(LengthUnit::parse("feet").unwrap(), LengthUnit::Foot);
    assert!(LengthUnit::parse("furlong").unwrap_err().contains("valid: mm"));

    let parsed: Command =
        serde_json::from_str(r#"{"method":"set_units","doc":1,"units":"inch"}"#).unwrap();
    match parsed {
        Command::SetUnits { doc, units } => {
            assert_eq!(doc, 1);
            assert_eq!(units, LengthUnit::Inch);
        },
        other => panic!("unexpected command {other:?}"),
    }
    // Serialization normalizes to the canonical short string.
    assert_eq!(serde_json::to_value(LengthUnit::Inch).unwrap(), serde_json::json!("in"));
    let alias: Command =
        serde_json::from_str(r#"{"method":"set_units","doc":1,"unit":"inch"}"#).unwrap();
    match alias {
        Command::SetUnits { units, .. } => assert_eq!(units, LengthUnit::Inch),
        other => panic!("unexpected command {other:?}"),
    }
    let err = serde_json::from_str::<Command>(
        r#"{"method":"set_units","doc":1,"units":"furlong"}"#,
    )
    .unwrap_err()
    .to_string();
    assert!(err.contains("unknown length unit"), "{err}");

    let mut e = Engine::new();
    e.execute(Command::CreateDocument {
        name: "inch sheet".into(),
        doc: Some(5),
        units: Some(LengthUnit::Inch),
    })
    .unwrap();
    match e.execute(Command::GetUnits { doc: 5 }).unwrap() {
        CommandResult::Units { units, .. } => assert_eq!(units, LengthUnit::Inch),
        r => panic!("unexpected result {r:?}"),
    }
}


#[test]
fn get_scene_summary_projection_matches_full_scene_metadata() {
    let mut e = engine();
    let box_id = add_box(&mut e, [0.0, 0.0, 5.0], [10.0, 20.0, 30.0]);
    let (sketch_id, _) = rect_sketch(&mut e, 12.0, 14.0);

    let full = match e
        .execute(Command::GetScene {
            doc: 1,
            include_meshes: true,
            include_hidden: true,
            since: None,
        })
        .unwrap()
    {
        CommandResult::Scene { entities, .. } => entities,
        r => panic!("unexpected result {r:?}"),
    };
    let summary = match e
        .execute(Command::GetScene {
            doc: 1,
            include_meshes: false,
            include_hidden: true,
            since: None,
        })
        .unwrap()
    {
        CommandResult::Scene { entities, .. } => entities,
        r => panic!("unexpected result {r:?}"),
    };
    assert_eq!(summary.len(), full.len());
    assert!(summary.iter().any(|x| x.id == box_id && x.sketch.is_none()));
    assert!(summary.iter().any(|x| x.id == sketch_id && x.sketch.is_some()));

    for full_entity in &full {
        let entity = summary
            .iter()
            .find(|x| x.id == full_entity.id)
            .expect("summary entity matches full scene id");
        assert!(entity.mesh.is_none(), "summary must not ship raw mesh");
        let stats = entity.mesh_stats.as_ref().expect("summary carries mesh_stats");
        let full_mesh = full_entity.mesh.as_ref().expect("full scene carries mesh");
        assert_eq!(stats.verts, full_mesh.positions.len());
        assert_eq!(stats.tris, full_mesh.indices.len() / 3);
        let mut lo = [f32::MAX; 3];
        let mut hi = [f32::MIN; 3];
        for p in &full_mesh.positions {
            for i in 0..3 {
                lo[i] = lo[i].min(p[i]);
                hi[i] = hi[i].max(p[i]);
            }
        }
        let bbox = stats.local_bbox.expect("non-empty mesh has local_bbox");
        assert_eq!(bbox.min, [lo[0] as f64, lo[1] as f64, lo[2] as f64]);
        assert_eq!(bbox.max, [hi[0] as f64, hi[1] as f64, hi[2] as f64]);

        let mut full_json = serde_json::to_value(full_entity).unwrap();
        let mut summary_json = serde_json::to_value(entity).unwrap();
        let full_map = full_json.as_object_mut().unwrap();
        let summary_map = summary_json.as_object_mut().unwrap();
        full_map.remove("mesh");
        full_map.remove("mesh_stats");
        summary_map.remove("mesh");
        summary_map.remove("mesh_stats");
        assert_eq!(summary_json, full_json, "metadata drifted for entity {}", entity.id);
    }
}

#[test]
fn get_scene_hidden_filtering_uses_derived_hidden_entities() {
    let mut e = engine();
    let a = add_box(&mut e, [0.0, 0.0, 5.0], [10.0, 10.0, 10.0]);
    let b = add_box(&mut e, [5.0, 0.0, 5.0], [10.0, 10.0, 10.0]);
    let result = match e
        .execute(Command::Boolean {
            doc: 1,
            op: wright_protocol::BooleanOp::Union,
            entities: vec![a, b],
            name: Some("fused".into()),
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };

    let all = match e
        .execute(Command::GetScene {
            doc: 1,
            include_meshes: true,
            include_hidden: true,
            since: None,
        })
        .unwrap()
    {
        CommandResult::Scene { entities, .. } => entities,
        r => panic!("unexpected result {r:?}"),
    };
    assert_eq!(all.len(), 3);
    for entity in &all {
        assert_eq!(entity.hidden, entity.id != result, "entity {} hidden flag", entity.id);
    }

    let visible = match e
        .execute(Command::GetScene {
            doc: 1,
            include_meshes: true,
            include_hidden: false,
            since: None,
        })
        .unwrap()
    {
        CommandResult::Scene { entities, .. } => entities,
        r => panic!("unexpected result {r:?}"),
    };
    assert_eq!(visible.len(), 1);
    assert_eq!(visible[0].id, result);
    assert!(!visible[0].hidden);
    assert!(visible[0].mesh.is_some());

    let visible_summary = match e
        .execute(Command::GetScene {
            doc: 1,
            include_meshes: false,
            include_hidden: false,
            since: None,
        })
        .unwrap()
    {
        CommandResult::Scene { entities, .. } => entities,
        r => panic!("unexpected result {r:?}"),
    };
    assert_eq!(visible_summary.len(), 1);
    assert_eq!(visible_summary[0].id, result);
    assert!(visible_summary[0].mesh.is_none());
    assert!(visible_summary[0].mesh_stats.is_some());
}

#[test]
fn get_scene_default_projection_is_still_the_full_scene() {
    let mut e = engine();
    let a = add_box(&mut e, [0.0, 0.0, 5.0], [10.0, 10.0, 10.0]);
    let b = add_box(&mut e, [5.0, 0.0, 5.0], [10.0, 10.0, 10.0]);
    let result = match e
        .execute(Command::Boolean {
            doc: 1,
            op: wright_protocol::BooleanOp::Union,
            entities: vec![a, b],
            name: Some("fused".into()),
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    let entities = match e
        .execute(Command::GetScene {
            doc: 1,
            include_meshes: true,
            include_hidden: true,
            since: None,
        })
        .unwrap()
    {
        CommandResult::Scene { entities, .. } => entities,
        r => panic!("unexpected result {r:?}"),
    };
    assert_eq!(entities.len(), 3);
    assert!(entities.iter().any(|x| x.id == result && !x.hidden));
    for entity in &entities {
        assert!(entity.mesh.is_some(), "default scene must carry full meshes");
        assert!(entity.mesh_stats.is_none());
        let json = serde_json::to_value(entity).unwrap();
        assert!(json.get("mesh").is_some());
        assert!(json.get("mesh_stats").is_none());
    }
}

// --- M31 scene revisions and deltas -----------------------------------------

fn scene_delta(
    e: &mut Engine,
    since: Option<u64>,
    include_hidden: bool,
) -> (Vec<EntitySnapshot>, u64, bool, Vec<EntityId>) {
    match e
        .execute(Command::GetScene {
            doc: 1,
            include_meshes: true,
            include_hidden,
            since,
        })
        .unwrap()
    {
        CommandResult::Scene { entities, revision, delta, removed, .. } => (
            entities,
            revision.expect("new engines always report a revision"),
            delta,
            removed,
        ),
        r => panic!("unexpected result {r:?}"),
    }
}

#[test]
fn scene_delta_reports_added_changed_and_removed_entities() {
    let mut e = engine();
    let (entities, rev, delta, removed) = scene_delta(&mut e, None, true);
    assert_eq!(rev, 0);
    assert!(!delta);
    assert!(entities.is_empty());
    assert!(removed.is_empty());

    let a = add_box(&mut e, [0.0, 0.0, 5.0], [10.0, 10.0, 10.0]);
    let (entities, rev, delta, removed) = scene_delta(&mut e, None, true);
    assert_eq!(rev, 1);
    assert!(!delta, "omitting since is always a full snapshot");
    assert_eq!(entities.iter().map(|x| x.id).collect::<Vec<_>>(), vec![a]);
    assert!(removed.is_empty());

    // A baseline at the same revision has nothing to report.
    let (entities, rev, delta, removed) = scene_delta(&mut e, Some(rev), true);
    assert_eq!(rev, 1);
    assert!(delta);
    assert!(entities.is_empty());
    assert!(removed.is_empty());

    // Adding an entity yields only that entity.
    let b = add_box(&mut e, [20.0, 0.0, 5.0], [10.0, 10.0, 10.0]);
    let (entities, rev, delta, removed) = scene_delta(&mut e, Some(1), true);
    assert_eq!(rev, 2);
    assert!(delta);
    assert_eq!(entities.iter().map(|x| x.id).collect::<Vec<_>>(), vec![b]);
    assert!(removed.is_empty());

    // Changing a property resends that entity without touching the other.
    e.execute(Command::SetColor {
        doc: 1,
        entity: a,
        color: [1.0, 0.0, 0.0, 1.0],
    })
    .unwrap();
    let (entities, rev, delta, removed) = scene_delta(&mut e, Some(2), true);
    assert_eq!(rev, 3);
    assert!(delta);
    assert_eq!(entities.iter().map(|x| x.id).collect::<Vec<_>>(), vec![a]);
    assert_eq!(entities[0].color, [1.0, 0.0, 0.0, 1.0]);
    assert!(removed.is_empty());

    // Deleting reports the id in removed and omits it from entities.
    e.execute(Command::Delete { doc: 1, entity: b }).unwrap();
    let (entities, rev, delta, removed) = scene_delta(&mut e, Some(3), true);
    assert_eq!(rev, 4);
    assert!(delta);
    assert!(entities.is_empty());
    assert_eq!(removed, vec![b]);

    // A failed mutation does not advance the revision.
    assert!(e.execute(Command::Delete { doc: 1, entity: 999 }).is_err());
    let (_, rev_after_error, _, _) = scene_delta(&mut e, Some(4), true);
    assert_eq!(rev_after_error, 4);
}

#[test]
fn scene_delta_tracks_hidden_projection_changes() {
    let mut e = engine();
    let a = add_box(&mut e, [0.0, 0.0, 5.0], [10.0, 10.0, 10.0]);
    let b = add_box(&mut e, [5.0, 0.0, 5.0], [10.0, 10.0, 10.0]);
    // Baseline with hidden entities hidden (the renderer's default view).
    let (entities, rev, delta, _) = scene_delta(&mut e, None, false);
    assert!(!delta);
    assert_eq!(entities.len(), 2);

    let fused = union(&mut e, &[a, b]);
    // Asking from that baseline removes the newly hidden operands and adds
    // the boolean result.
    let (entities, rev2, delta, removed) = scene_delta(&mut e, Some(rev), false);
    assert!(rev2 > rev);
    assert!(delta);
    assert_eq!(entities.iter().map(|x| x.id).collect::<Vec<_>>(), vec![fused]);
    assert_eq!(removed, vec![a, b]);

    // A baseline served with a different include_hidden projection is not
    // mixed with this one: the engine falls back to a full snapshot.
    let (entities, rev3, delta, removed) = scene_delta(&mut e, Some(rev2), true);
    assert_eq!(rev3, rev2);
    assert!(!delta);
    assert_eq!(entities.len(), 3);
    assert!(removed.is_empty());
    assert!(entities.iter().filter(|x| x.id != fused).all(|x| x.hidden));
}

#[test]
fn scene_delta_falls_back_to_full_for_unknown_or_evicted_revisions() {
    let mut e = engine();
    let a = add_box(&mut e, [0.0, 0.0, 5.0], [10.0, 10.0, 10.0]);
    let (_, rev, _, _) = scene_delta(&mut e, None, true);
    let (entities, rev2, delta, removed) = scene_delta(&mut e, Some(rev + 1000), true);
    assert_eq!(rev2, rev);
    assert!(!delta, "unknown baseline must return a full snapshot");
    assert_eq!(entities.iter().map(|x| x.id).collect::<Vec<_>>(), vec![a]);
    assert!(removed.is_empty());

    // Serve enough revisions to evict the original baseline; the old `since`
    // must then fall back to full instead of guessing a partial diff.
    for i in 0..crate::document::SCENE_HISTORY_LIMIT + 2 {
        e.execute(Command::SetColor {
            doc: 1,
            entity: a,
            color: [(i % 2) as f32, 0.5, 0.5, 1.0],
        })
        .unwrap();
        let _ = scene_delta(&mut e, None, true);
    }
    let (entities, _, delta, _) = scene_delta(&mut e, Some(rev), true);
    assert!(!delta);
    assert_eq!(entities.len(), 1);
}

// --- M30 interoperability breadth -------------------------------------------

/// Check every `#id` reference in a STEP DATA section resolves to a defined
/// entity, so tests catch malformed assembly/color relationships.
fn assert_step_refs_resolve(text: &str) {
    let data = text.split("DATA;\n").nth(1).unwrap();
    let data = data.split("ENDSEC;").next().unwrap();
    let mut defined = BTreeSet::new();
    for line in data.lines() {
        let line = line.trim();
        if let Some(rest) = line.strip_prefix('#') {
            let id: usize = rest
                .split('=')
                .next()
                .unwrap()
                .parse()
                .expect("entity id");
            assert!(defined.insert(id), "duplicate entity #{id}");
            assert!(line.ends_with(';'), "unterminated entity: {line}");
        }
    }
    let bytes = data.as_bytes();
    let mut i = 0;
    while i < bytes.len() {
        if bytes[i] == b'#' && i + 1 < bytes.len() && bytes[i + 1].is_ascii_digit() {
            let start = i + 1;
            let mut end = start;
            while end < bytes.len() && bytes[end].is_ascii_digit() {
                end += 1;
            }
            let id: usize = std::str::from_utf8(&bytes[start..end])
                .unwrap()
                .parse()
                .unwrap();
            assert!(defined.contains(&id), "reference without definition: #{id}");
            i = end;
        } else {
            i += 1;
        }
    }
}

#[test]
fn m30_gltf_glb_obj_and_ply_export_world_geometry_and_materials() {
    let mut e = engine();
    let id = match e
        .execute(Command::AddBox {
            doc: 1,
            name: "red box".into(),
            center: vec3(0.0),
            size: vec3(10.0),
            color: Some([1.0, 0.0, 0.0, 1.0]),
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    e.execute(Command::SetMaterial {
        doc: 1,
        entity: id,
        material: "pla".into(),
        density_g_cm3: None,
        cost_per_kg: None,
    })
    .unwrap();
    e.execute(Command::Transform {
        doc: 1,
        entity: id,
        translation: Some([num(100.0), num(0.0), num(0.0)]),
        rotation_deg: None,
        scale: None,
        compose: false,
        pivot: None,
    })
    .unwrap();

    // glTF (.gltf): embedded buffer, node name/matrix, material name.
    let (gltf_path, gltf_s) = temp_file("wright_m30.gltf");
    match e
        .execute(Command::ExportGltf {
            doc: 1,
            path: gltf_s,
            entities: None,
            config: None,
        })
        .unwrap()
    {
        CommandResult::GltfExported { format, nodes, meshes, materials, tris, bytes, path, .. } => {
            assert_eq!(format, "gltf");
            assert_eq!(nodes, 1);
            assert_eq!(meshes, 1);
            assert_eq!(materials, 1);
            assert_eq!(tris, 12);
            assert_eq!(bytes, std::fs::metadata(&gltf_path).unwrap().len() as usize);
            assert!(path.ends_with("wright_m30.gltf"));
        },
        r => panic!("unexpected result {r:?}"),
    }
    let gltf_text = std::fs::read_to_string(&gltf_path).unwrap();
    let gltf: serde_json::Value = serde_json::from_str(&gltf_text).unwrap();
    assert_eq!(gltf["asset"]["version"], "2.0");
    assert_eq!(gltf["nodes"][0]["name"], "red box");
    assert_eq!(gltf["materials"][0]["name"], "pla");
    assert!(gltf["buffers"][0]["uri"]
        .as_str()
        .unwrap()
        .starts_with("data:application/octet-stream;base64,"));
    assert_eq!(gltf["accessors"][0]["min"][0].as_f64().unwrap(), -5.0);
    let _ = std::fs::remove_file(&gltf_path);

    // GLB by path extension through export_gltf and through export_glb.
    let (glb_path, glb_s) = temp_file("wright_m30.glb");
    match e
        .execute(Command::ExportGlb {
            doc: 1,
            path: glb_s,
            entities: None,
            config: None,
        })
        .unwrap()
    {
        CommandResult::GlbExported { nodes, meshes, tris, bytes, .. } => {
            assert_eq!(nodes, 1);
            assert_eq!(meshes, 1);
            assert_eq!(tris, 12);
            assert_eq!(bytes, std::fs::metadata(&glb_path).unwrap().len() as usize);
        },
        r => panic!("unexpected result {r:?}"),
    }
    let glb = std::fs::read(&glb_path).unwrap();
    assert_eq!(&glb[0..4], b"glTF");
    assert_eq!(u32::from_le_bytes(glb[4..8].try_into().unwrap()), 2);
    assert_eq!(&glb[16..20], b"JSON");
    let _ = std::fs::remove_file(&glb_path);

    // OBJ with companion MTL.
    let (obj_path, obj_s) = temp_file("wright_m30.obj");
    match e
        .execute(Command::ExportObj {
            doc: 1,
            path: obj_s,
            entities: None,
            config: None,
        })
        .unwrap()
    {
        CommandResult::ObjExported { entities, vertices, tris, bytes, materials_path, .. } => {
            assert_eq!(entities, 1);
            assert_eq!(vertices, 24);
            assert_eq!(tris, 12);
            assert_eq!(bytes, std::fs::metadata(&obj_path).unwrap().len() as usize);
            assert!(materials_path.unwrap().ends_with("wright_m30.mtl"));
        },
        r => panic!("unexpected result {r:?}"),
    }
    let obj_text = std::fs::read_to_string(&obj_path).unwrap();
    assert!(obj_text.contains("mtllib wright_m30.mtl"));
    assert!(obj_text.contains("o red box"));
    assert!(obj_text.contains("usemtl pla"));
    assert!(obj_text.contains("v 95 "));
    let mtl_text =
        std::fs::read_to_string(obj_path.with_extension("mtl")).unwrap();
    assert!(mtl_text.contains("newmtl pla"));
    assert!(mtl_text.contains("Kd 1 0 0"));
    // Roundtrip through the OBJ importer.
    e.execute(Command::CreateDocument { name: "roundtrip".into(), doc: None, units: None }).unwrap();
    match e
        .execute(Command::ImportMesh {
            doc: 2,
            path: obj_path.to_string_lossy().into_owned(),
            name: Some("imported".into()),
            scale: None,
            format: None,
            smooth_angle_deg: None,
            color: None,
        })
        .unwrap()
    {
        CommandResult::MeshImported { triangles, .. } => assert_eq!(triangles, 12),
        r => panic!("unexpected result {r:?}"),
    }
    let _ = std::fs::remove_file(&obj_path);
    let _ = std::fs::remove_file(obj_path.with_extension("mtl"));

    // PLY ASCII.
    let (ply_path, ply_s) = temp_file("wright_m30.ply");
    match e
        .execute(Command::ExportPly {
            doc: 1,
            path: ply_s,
            entities: None,
            config: None,
        })
        .unwrap()
    {
        CommandResult::PlyExported { entities, vertices, tris, bytes, .. } => {
            assert_eq!(entities, 1);
            assert_eq!(vertices, 24);
            assert_eq!(tris, 12);
            assert_eq!(bytes, std::fs::metadata(&ply_path).unwrap().len() as usize);
        },
        r => panic!("unexpected result {r:?}"),
    }
    let ply_text = std::fs::read_to_string(&ply_path).unwrap();
    assert!(ply_text.starts_with("ply\nformat ascii 1.0\n"));
    assert!(ply_text.contains("element vertex 24\n"));
    assert!(ply_text.contains("element face 12\n"));
    assert!(ply_text.contains("\n95 -5 -5 "));
    let _ = std::fs::remove_file(&ply_path);
}

#[test]
fn m30_assembly_instances_survive_3mf_step_and_gltf() {
    // A small part with a named material, imported and placed twice.
    let mut e = engine();
    e.execute(Command::CreateDocument { name: "link".into(), doc: None, units: None }).unwrap();
    let part_box = match e
        .execute(Command::AddBox {
            doc: 2,
            name: "body".into(),
            center: vec3(0.0),
            size: vec3(10.0),
            color: Some([0.2, 0.4, 0.6, 1.0]),
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    e.execute(Command::SetMaterial {
        doc: 2,
        entity: part_box,
        material: "petg".into(),
        density_g_cm3: None,
        cost_per_kg: None,
    })
    .unwrap();
    e.execute(Command::ImportPart {
        doc: 1,
        name: Some("link".into()),
        path: None,
        from: Some(2),
    })
    .unwrap();
    for (name, x) in [("i1", 0.0), ("i2", 30.0)] {
        e.execute(Command::AddInstance {
            doc: 1,
            part: "link".into(),
            name: name.into(),
            translation: Some([num(x), num(0.0), num(0.0)]),
            rotation_deg: None,
            scale: None,
            parameters: None,
            color: None,
            material: None,
        })
        .unwrap();
    }

    // 3MF: shared mesh object, component assembly objects, transformed build
    // items, material name, and a successful import roundtrip.
    let (p3, p3s) = temp_file("wright_m30_assembly.3mf");
    match e
        .execute(Command::Export3mf {
            doc: 1,
            path: p3s,
            entities: None,
            config: None,
        })
        .unwrap()
    {
        CommandResult::ThreeMfExported {
            objects,
            instances,
            materials,
            tris,
            bytes,
            ..
        } => {
            assert_eq!(objects, 2, "two build items");
            assert_eq!(instances, 2);
            assert_eq!(materials, 1);
            assert_eq!(tris, 24, "both placed boxes");
            assert_eq!(bytes, std::fs::metadata(&p3).unwrap().len() as usize);
        },
        r => panic!("unexpected result {r:?}"),
    }
    let data = std::fs::read(&p3).unwrap();
    let text = String::from_utf8_lossy(&data);
    assert!(text.contains("name=\"petg\""));
    assert!(text.contains("displaycolor=\"#336699FF\""));
    assert_eq!(text.matches("<components>").count(), 2);
    assert_eq!(text.matches("<component objectid=").count(), 2);
    assert_eq!(text.matches("<item ").count(), 2);
    assert_eq!(text.matches("<vertex ").count(), 8, "shared member mesh");
    assert!(text.contains("transform=\"1 0 0 0 1 0 0 0 1 30 0 0\""));
    // Import resolves components and item transforms to two world boxes.
    match e
        .execute(Command::ImportMesh {
            doc: 2,
            path: p3.to_string_lossy().into_owned(),
            name: Some("both".into()),
            scale: None,
            format: None,
            smooth_angle_deg: None,
            color: None,
        })
        .unwrap()
    {
        CommandResult::MeshImported { triangles, .. } => assert_eq!(triangles, 24),
        r => panic!("unexpected result {r:?}"),
    }
    match e
        .execute(Command::GetScene { doc: 2, include_meshes: true, include_hidden: true, since: None })
        .unwrap()
    {
        CommandResult::Scene { entities, .. } => {
            let bbox = entities.iter().find(|x| x.name == "both").unwrap().world_bbox;
            assert!((bbox.min[0] + 5.0).abs() < 1e-3, "{bbox:?}");
            assert!((bbox.max[0] - 35.0).abs() < 1e-3, "{bbox:?}");
        },
        r => panic!("unexpected result {r:?}"),
    }
    let _ = std::fs::remove_file(&p3);

    // STEP: root assembly + one shared part product, two occurrences, color.
    let (ps, pss) = temp_file("wright_m30_assembly.step");
    match e
        .execute(Command::ExportStep {
            doc: 1,
            path: pss,
            entities: None,
            config: None,
        })
        .unwrap()
    {
        CommandResult::StepExported {
            entities,
            solids,
            faces,
            products,
            instances,
            colors,
            ..
        } => {
            assert_eq!(entities, 2);
            assert_eq!(solids, 1, "the shared part product has one closed brep");
            assert_eq!(faces, 12);
            assert_eq!(products, 2, "assembly root + one shared part product");
            assert_eq!(instances, 2);
            assert_eq!(colors, 1);
        },
        r => panic!("unexpected result {r:?}"),
    }
    let step_text = std::fs::read_to_string(&ps).unwrap();
    assert_eq!(step_text.matches("NEXT_ASSEMBLY_USAGE_OCCURRENCE(").count(), 2);
    assert_eq!(step_text.matches("FACETED_BREP('body'").count(), 1);
    assert!(step_text.contains("COLOUR_RGB('',0.2,0.4,0.6)"));
    assert!(step_text.contains("MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION("));
    assert!(step_text.contains("NEXT_ASSEMBLY_USAGE_OCCURRENCE('1','i1'"));
    assert!(step_text.contains("NEXT_ASSEMBLY_USAGE_OCCURRENCE('2','i2'"));
    assert_step_refs_resolve(&step_text);
    let _ = std::fs::remove_file(&ps);

    // glTF: two instance parent nodes each with one member child, shared mesh.
    let (pg, pgs) = temp_file("wright_m30_assembly.gltf");
    match e
        .execute(Command::ExportGltf {
            doc: 1,
            path: pgs,
            entities: None,
            config: None,
        })
        .unwrap()
    {
        CommandResult::GltfExported { nodes, meshes, materials, tris, .. } => {
            assert_eq!(nodes, 4, "two instance parents + two member children");
            assert_eq!(meshes, 1, "shared member mesh");
            assert_eq!(materials, 1);
            assert_eq!(tris, 24);
        },
        r => panic!("unexpected result {r:?}"),
    }
    let gltf: serde_json::Value =
        serde_json::from_slice(&std::fs::read(&pg).unwrap()).unwrap();
    let root_nodes = gltf["scenes"][0]["nodes"].as_array().unwrap();
    assert_eq!(root_nodes.len(), 2);
    let names: Vec<_> = gltf["nodes"]
        .as_array()
        .unwrap()
        .iter()
        .map(|n| n["name"].as_str().unwrap())
        .collect();
    assert!(names.contains(&"i1") && names.contains(&"i2"));
    assert!(gltf["nodes"].as_array().unwrap().iter().any(|n| n["matrix"][12] == 30.0));
    let _ = std::fs::remove_file(&pg);
}

#[test]
fn m30_asset_exports_are_y_up_while_print_and_cad_stay_z_up() {
    let mut e = engine();
    let id = match e
        .execute(Command::AddBox {
            doc: 1,
            name: "tall".into(),
            center: vec3(0.0),
            size: [num(10.0), num(20.0), num(30.0)],
            color: None,
        })
        .unwrap()
    {
        CommandResult::EntityCreated { entity, .. } => entity,
        r => panic!("unexpected result {r:?}"),
    };
    e.execute(Command::Transform {
        doc: 1,
        entity: id,
        translation: Some([num(0.0), num(0.0), num(100.0)]),
        rotation_deg: None,
        scale: None,
        compose: false,
        pivot: None,
    })
    .unwrap();

    // glTF/GLB: spec +Y up. Box 10x20x30 becomes x±5, y±15, z±10 and the
    // world translation (0, 0, 100) becomes (0, 100, 0).
    let (gltf_path, gltf_s) = temp_file("wright_m30_yup.gltf");
    e.execute(Command::ExportGltf {
        doc: 1,
        path: gltf_s,
        entities: None,
        config: None,
    })
    .unwrap();
    let gltf: serde_json::Value =
        serde_json::from_slice(&std::fs::read(&gltf_path).unwrap()).unwrap();
    assert_eq!(gltf["asset"]["extras"]["up_axis"], "Y");
    assert_eq!(gltf["accessors"][0]["min"], serde_json::json!([-5.0, -15.0, -10.0]));
    assert_eq!(gltf["accessors"][0]["max"], serde_json::json!([5.0, 15.0, 10.0]));
    assert_eq!(gltf["nodes"][0]["matrix"][12], 0.0);
    assert_eq!(gltf["nodes"][0]["matrix"][13], 100.0);
    assert_eq!(gltf["nodes"][0]["matrix"][14], 0.0);
    let _ = std::fs::remove_file(&gltf_path);

    let (glb_path, glb_s) = temp_file("wright_m30_yup.glb");
    e.execute(Command::ExportGlb {
        doc: 1,
        path: glb_s,
        entities: None,
        config: None,
    })
    .unwrap();
    let glb = std::fs::read(&glb_path).unwrap();
    let json_len = u32::from_le_bytes(glb[12..16].try_into().unwrap()) as usize;
    let glb_json: serde_json::Value =
        serde_json::from_slice(&glb[20..20 + json_len]).unwrap();
    assert_eq!(glb_json["accessors"][0]["max"], serde_json::json!([5.0, 15.0, 10.0]));
    assert_eq!(glb_json["nodes"][0]["matrix"][13], 100.0);
    let _ = std::fs::remove_file(&glb_path);

    // OBJ: first box corner local (5, -10, -15) -> world (5, -10, 85) ->
    // Y-up (5, 85, 10); bounds stay centered at (0, 100, 0).
    let (obj_path, obj_s) = temp_file("wright_m30_yup.obj");
    e.execute(Command::ExportObj {
        doc: 1,
        path: obj_s,
        entities: None,
        config: None,
    })
    .unwrap();
    let obj_text = std::fs::read_to_string(&obj_path).unwrap();
    assert!(obj_text.contains("Y-up"));
    assert!(obj_text.lines().any(|l| l == "v 5 85 10"), "{obj_text}");
    let _ = std::fs::remove_file(&obj_path);
    let _ = std::fs::remove_file(obj_path.with_extension("mtl"));

    // PLY: same Y-up world coordinates.
    let (ply_path, ply_s) = temp_file("wright_m30_yup.ply");
    e.execute(Command::ExportPly {
        doc: 1,
        path: ply_s,
        entities: None,
        config: None,
    })
    .unwrap();
    let ply_text = std::fs::read_to_string(&ply_path).unwrap();
    assert!(ply_text.contains("Y-up"));
    assert!(ply_text.lines().any(|l| l == "5 85 10 1 0 0 179 184 191 255"));
    let _ = std::fs::remove_file(&ply_path);

    // 3MF and STEP remain canonical Z-up / millimeters.
    let (mf_path, mf_s) = temp_file("wright_m30_zup.3mf");
    e.execute(Command::Export3mf {
        doc: 1,
        path: mf_s,
        entities: None,
        config: None,
    })
    .unwrap();
    let mf = String::from_utf8_lossy(&std::fs::read(&mf_path).unwrap()).into_owned();
    assert!(mf.contains("x=\"5\" y=\"-10\" z=\"85\""), "{mf}");
    let _ = std::fs::remove_file(&mf_path);

    let (step_path, step_s) = temp_file("wright_m30_zup.step");
    e.execute(Command::ExportStep {
        doc: 1,
        path: step_s,
        entities: None,
        config: None,
    })
    .unwrap();
    let step_text = std::fs::read_to_string(&step_path).unwrap();
    assert!(step_text.contains("(5.,-10.,85.)"), "{step_text}");
    let _ = std::fs::remove_file(&step_path);
}
