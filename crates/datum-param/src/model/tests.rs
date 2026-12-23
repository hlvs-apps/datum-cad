//! The neutral model: building, validation, ranges, evaluation.

use std::collections::BTreeMap;

use super::*;

fn mm(v: f64) -> Quantity {
    Quantity::mm(v)
}

/// A plate `w × d × t` with a derived `t`, a pocket at `(w / 2, d / 2)`, a guard.
fn plate() -> ParamModel {
    let mut b = ModelBuilder::new("plate");
    b.param("w", mm(60.0)).unwrap();
    b.param("d", mm(40.0)).unwrap();
    b.derived("t", "w / 10 + 2mm").unwrap();
    b.guard("d", CmpOp::Lt, "w").unwrap();
    b.guard("w", CmpOp::Le, "200mm").unwrap();
    b.guard("w", CmpOp::Gt, "10mm").unwrap();
    b.guard("w", CmpOp::Ge, "5mm").unwrap();
    let c = b.component("plate", ComponentRole::Made);
    let body = b.body(c, "plate");
    let corner = b.p2("0mm", "0mm").unwrap();
    let (width, height) = (b.e("w").unwrap(), b.e("d").unwrap());
    let sk = b.sketch(
        c,
        "outline",
        SketchPlane::Base(BasePlane::XY),
        vec![Curve::Rect {
            corner,
            width,
            height,
        }],
    );
    let distance = b.e("t").unwrap();
    b.feature(
        c,
        "extrude",
        FeatureKind::Extrude {
            profile: sk,
            distance,
            direction: ExtentDirection::Positive,
            op: BodyOp::New(body),
        },
    );
    let id = b.identity().unwrap();
    b.occurrence(None, "plate", c, id);
    b.finish().unwrap()
}

#[test]
fn evaluate_reproduces_the_defaults_and_follows_a_change() {
    let m = plate();
    let at_default = m.evaluate(&BTreeMap::new());
    assert!(at_default.is_valid(), "{:?}", at_default.issues);
    assert_eq!(at_default.params["t"], mm(8.0));
    assert_eq!(
        at_default.number("plate/extrude", "distance"),
        Some(mm(8.0))
    );
    assert_eq!(
        at_default.number("plate/outline", "curves[0].width"),
        Some(mm(60.0))
    );
    assert_eq!(
        at_default.number("occurrence plate", "translation.x"),
        Some(mm(0.0))
    );
    let moved = m.evaluate(&[("w".to_string(), mm(100.0))].into_iter().collect());
    assert!(moved.is_valid());
    assert_eq!(moved.params["t"], mm(12.0));
    assert_eq!(moved.number("plate/extrude", "distance"), Some(mm(12.0)));
    // Every number is listed, in walk order.
    let all: Vec<String> = moved.numbers().map(|(s, _)| s).collect();
    assert_eq!(all[0], "plate/outline:curves[0].corner.u");
    assert!(all.contains(&"plate/extrude:distance".to_string()));
}

#[test]
fn guards_report_a_point_outside_the_described_region() {
    let m = plate();
    let ev = m.evaluate(&[("d".to_string(), mm(70.0))].into_iter().collect());
    assert_eq!(ev.guards[0], GuardStatus::Violated);
    assert!(ev.guards[1..].iter().all(|g| *g == GuardStatus::Holds));
    assert!(!ev.is_valid());
}

#[test]
fn a_point_may_set_only_free_parameters() {
    let m = plate();
    let ev = m.evaluate(
        &[("t".to_string(), mm(9.0)), ("zz".to_string(), mm(1.0))]
            .into_iter()
            .collect(),
    );
    let sites: Vec<&str> = ev.issues.iter().map(|i| i.site.as_str()).collect();
    assert_eq!(sites, vec!["point t", "point zz"]);
    // The derived value is still computed from its drivers.
    assert_eq!(ev.params["t"], mm(8.0));
}

#[test]
fn ranges_come_from_constant_guards_and_keep_the_tightest_bound() {
    let m = plate();
    let w = m.param("w").unwrap();
    let min = w.range.min.unwrap();
    let max = w.range.max.unwrap();
    // `w > 10mm` is tighter than `w >= 5mm`.
    assert_eq!((min.value, min.inclusive), (mm(10.0), false));
    assert_eq!((max.value, max.inclusive), (mm(200.0), true));
    // `d < w` relates two parameters: a guard, no range.
    assert_eq!(m.param("d").unwrap().range, ParamRange::default());
}

#[test]
fn validation_rejects_broken_references_dimensions_and_order() {
    let mut b = ModelBuilder::new("bad");
    b.param("w", mm(10.0)).unwrap();
    b.param("a", Quantity::rad(0.5)).unwrap();
    let c = b.component("bad", ComponentRole::Made);
    let body = b.body(c, "bad");
    let tool = b.body(c, "tool");
    let (w, a) = (b.e("w").unwrap(), b.e("a").unwrap());
    // An extrude whose profile is no earlier sketch and whose distance is an angle.
    b.feature(
        c,
        "extrude",
        FeatureKind::Extrude {
            profile: FeatureId(5),
            distance: a,
            direction: ExtentDirection::Positive,
            op: BodyOp::New(body),
        },
    );
    // A fillet of a slot no feature made.
    b.feature(
        c,
        "fillet",
        FeatureKind::Fillet {
            body: tool,
            edges: EdgeSelection::All,
            radius: w,
        },
    );
    let id = b.identity().unwrap();
    b.occurrence(None, "bad", c, id);
    let errs = match b.finish() {
        Err(BuildError::Invalid(e)) => e,
        other => panic!("{other:?}"),
    };
    let msgs: Vec<String> = errs.iter().map(|e| e.to_string()).collect();
    assert!(
        msgs.iter()
            .any(|m| m.contains("bad/extrude.distance: must be a Length")),
        "{msgs:?}"
    );
    assert!(
        msgs.iter().any(|m| m.contains("not an earlier one")),
        "{msgs:?}"
    );
    assert!(
        msgs.iter().any(|m| m.contains("used before it is made")),
        "{msgs:?}"
    );
}

#[test]
fn a_component_may_not_contain_itself() {
    let mut b = ModelBuilder::new("loop");
    let a = b.component("a", ComponentRole::Made);
    let c = b.component("b", ComponentRole::Made);
    let id = b.identity().unwrap();
    b.occurrence(Some(a), "x", c, id);
    b.occurrence(Some(c), "y", a, id);
    b.occurrence(None, "top", a, id);
    match b.finish() {
        Err(BuildError::Invalid(e)) => {
            assert!(e.iter().any(|e| e.message == "contains itself"), "{e:?}")
        }
        other => panic!("{other:?}"),
    }
}

#[test]
fn occurrences_walk_depth_first_with_member_paths() {
    let mut b = ModelBuilder::new("asm");
    let plate = b.component("plate", ComponentRole::Made);
    let br = b.component("bracket", ComponentRole::Made);
    let screw = b.component(
        "screw",
        ComponentRole::Purchased {
            designation: "ISO 4762 M3x10".to_string(),
        },
    );
    let id = b.identity().unwrap();
    b.occurrence(Some(br), "a", plate, id);
    b.occurrence(Some(br), "b", plate, id);
    b.occurrence(None, "br", br, id);
    b.occurrence(None, "s", screw, id);
    let m = b.finish().unwrap();
    let names: Vec<(Vec<usize>, String)> = walk_occurrences(&m, MAX_OCCURRENCES)
        .into_iter()
        .map(|(p, n, _)| (p.0, n))
        .collect();
    assert_eq!(
        names,
        vec![
            (vec![0], "br".to_string()),
            (vec![0, 0], "br/a".to_string()),
            (vec![0, 1], "br/b".to_string()),
            (vec![1], "s".to_string()),
        ]
    );
    assert_eq!(
        m.occurrence(&OccPath(vec![0, 1])).map(|o| o.component),
        Some(plate)
    );
}

#[test]
fn the_expression_parser_builds_the_tree_it_reads() {
    let mut b = ModelBuilder::new("p");
    b.param("w", mm(10.0)).unwrap();
    b.param("a", Quantity::rad(0.5)).unwrap();
    let e = b
        .e("-(w + 2mm) * cos(a) / 4 + max(w, 3cm) - -1.5mm")
        .unwrap();
    let m = b.model();
    assert_eq!(
        m.arena.display(e),
        "-(w + 2mm) * cos(a) / 4 + max(w, 30mm) - -1.5mm"
    );
    let v = m.arena.value(e).unwrap().value;
    assert!((v - (-(12.0) * 0.5f64.cos() / 4.0 + 30.0 + 1.5)).abs() < 1e-12);
    let mut b2 = b.clone();
    assert!(matches!(b2.e("w +"), Err(BuildError::Parse { .. })));
    assert!(matches!(b2.e("zz * 2"), Err(BuildError::Unknown(_))));
    assert!(matches!(b2.e("3 parsecs"), Err(BuildError::Parse { .. })));
    assert!(matches!(b2.e("w / (w - 10mm)"), Err(BuildError::Expr(_))));
}

/// A base, a lever jointed to it by a revolute joint (frame `(px, 0, 5)` on the base,
/// `(0, 0, 2)` on the lever, turned `30°`), a cap rigid on the lever, nested in `asm`.
fn hinged() -> ParamModel {
    hinged_at("30deg", "-30deg", "60deg")
}

/// [`hinged`] with the lever's turn at the pose and its limits.
fn hinged_at(turn: &str, lo: &str, hi: &str) -> ParamModel {
    let mut b = ModelBuilder::new("hinged");
    b.param("px", mm(10.0)).unwrap();
    let base = b.component("base", ComponentRole::Made);
    let lever = b.component("lever", ComponentRole::Made);
    let asm = b.component("asm", ComponentRole::Made);
    let id = b.identity().unwrap();
    b.occurrence(None, "base", base, id);
    b.occurrence(Some(asm), "lever", lever, id);
    b.occurrence(Some(asm), "cap", lever, id);
    b.occurrence(None, "asm", asm, id);
    let frame = |b: &mut ModelBuilder, x: &str, y: &str, z: &str| MateFrame {
        origin: b.v3(x, y, z).unwrap(),
        z: b.v3("0", "0", "1").unwrap(),
        x: b.v3("1", "0", "0").unwrap(),
    };
    let fb = frame(&mut b, "px", "0mm", "5mm");
    let fp = frame(&mut b, "0mm", "0mm", "2mm");
    let (angle, offset) = (b.e(turn).unwrap(), b.e("0mm").unwrap());
    let (lo, hi) = (b.e(lo).unwrap(), b.e(hi).unwrap());
    b.joint(Joint {
        name: "lever".into(),
        kind: JointKind::Revolute { axis: Axis::Z },
        base: OccPath(vec![0]),
        placed: OccPath(vec![1, 0]),
        frame_base: fb,
        frame_placed: fp,
        angle,
        offset,
        limits: Some(JointLimits { lo, hi }),
        connector: None,
        note: String::new(),
        anchors: [None, None],
        labels: Default::default(),
    });
    let f0 = frame(&mut b, "0mm", "0mm", "0mm");
    let f1 = frame(&mut b, "0mm", "0mm", "0mm");
    let (zero_a, lift) = (b.e("0deg").unwrap(), b.e("4mm").unwrap());
    b.joint(Joint {
        name: "cap".into(),
        kind: JointKind::Rigid,
        base: OccPath(vec![1, 0]),
        placed: OccPath(vec![1, 1]),
        frame_base: f0,
        frame_placed: f1,
        angle: zero_a,
        offset: lift,
        limits: None,
        connector: None,
        note: String::new(),
        anchors: [None, None],
        labels: Default::default(),
    });
    b.finish().unwrap()
}

// Value: protects=the pose a joint gives (frames coincide, then K = T(offset·z)·Rz(angle),
// the placed frame undone), chained base-first through nested occurrences, following a
// parameter; fails_when=the composition order, the turn sense or the chain changes;
// why_new=Phase 6 joints; seam=none; no_claim=a target's own joint (the Fusion acceptance)
#[test]
fn joints_place_occurrences_and_follow_the_parameters() {
    let m = hinged();
    let ev = m.evaluate(&BTreeMap::new());
    assert!(ev.issues.is_empty(), "{:?}", ev.issues);
    let pose = |ev: &EvaluatedModel, name: &str| {
        ev.poses
            .iter()
            .find(|p| p.name == name)
            .map(|p| p.pose)
            .unwrap()
    };
    let close = |a: [f64; 3], b: [f64; 3]| (0..3).all(|i| (a[i] - b[i]).abs() < 1e-12);
    // The lever: its frame (z 2) onto the base's (10, 0, 5), turned 30° about z.
    let l = pose(&ev, "asm/lever");
    assert!(close(l.trans, [10.0, 0.0, 3.0]), "{:?}", l.trans);
    let c30 = 30f64.to_radians().cos();
    assert!((l.rot[0][0] - c30).abs() < 1e-12 && (l.rot[1][0] - 0.5).abs() < 1e-12);
    // The cap rides on the lever, 4 mm up its z.
    assert!(close(pose(&ev, "asm/cap").trans, [10.0, 0.0, 7.0]));
    assert_eq!(ev.poses.iter().filter(|p| p.jointed).count(), 2);
    // px follows.
    let moved = m.evaluate(&[("px".to_string(), mm(15.0))].into_iter().collect());
    assert!(close(pose(&moved, "asm/lever").trans, [15.0, 0.0, 3.0]));
    assert!(close(pose(&moved, "asm/cap").trans, [15.0, 0.0, 7.0]));
    // The joint's numbers are evaluated like every other site.
    assert_eq!(
        moved.number("joint[0] lever", "frame_base.origin.x"),
        Some(mm(15.0))
    );
}

// Value: protects=the joint rules writers rely on (solve order, one joint per occurrence,
// limits only on a limited kind, the slot dimensions); fails_when=a cyclic or doubly placed
// joint validates; why_new=Phase 6; seam=none; no_claim=-
#[test]
fn joints_validate_their_order_and_kinds() {
    let good = hinged();
    assert!(good.validate().is_ok());
    // The cap joint before the lever's: its base is placed by a LATER joint.
    let mut m = good.clone();
    m.joints.swap(0, 1);
    let e = m.validate().unwrap_err();
    assert!(e.iter().any(|e| e.message.contains("LATER joint")), "{e:?}");
    // Placed twice.
    let mut m = good.clone();
    let mut again = m.joints[1].clone();
    again.name = "again".into();
    m.joints.push(again);
    let e = m.validate().unwrap_err();
    assert!(
        e.iter().any(|e| e.message.contains("another joint")),
        "{e:?}"
    );
    // Limits on a rigid joint, an angle in a length slot.
    let mut m = good.clone();
    m.joints[1].limits = m.joints[0].limits;
    m.joints[1].offset = m.joints[0].angle;
    let e = m.validate().unwrap_err();
    assert!(
        e.iter()
            .any(|e| e.message.contains("no limited coordinate")),
        "{e:?}"
    );
    assert!(e.iter().any(|e| e.site.ends_with(".offset")), "{e:?}");
    // Its base inside the occurrence it places.
    let mut m = good;
    m.joints[0].base = OccPath(vec![1, 0]);
    m.joints[0].placed = OccPath(vec![1]);
    assert!(m.validate().is_err());
}

// Value: protects=a turn limit relative to the pose's turn INSIDE the range;
// fails_when=the principal atan2 angle is subtracted (250°…290° at 270° → 340°…380°);
// why_new=review finding joints.rs:493; seam=none; no_claim=Fusion's own limit semantics
#[test]
fn turn_limits_are_relative_to_the_pose_inside_the_range() {
    let deg = |d: f64| d.to_radians();
    let close = |a: f64, b: f64| (a - b).abs() < 1e-12;
    assert!(close(
        turn_within(deg(-90.0), deg(250.0), deg(290.0)),
        deg(270.0)
    ));
    assert!(close(
        turn_within(deg(30.0), deg(-30.0), deg(60.0)),
        deg(30.0)
    ));
    assert!(close(
        turn_within(deg(170.0), deg(-200.0), deg(-150.0)),
        deg(-190.0)
    ));
    // On an end (float noise included) it stays there.
    assert!(close(
        turn_within(deg(-110.0), deg(250.0), deg(290.0)),
        deg(250.0)
    ));
    // Outside a short range: the nearest whole-turn shift.
    assert!(close(turn_within(deg(0.0), deg(10.0), deg(20.0)), deg(0.0)));
    assert!(close(
        turn_within(deg(350.0), deg(10.0), deg(20.0)),
        deg(-10.0)
    ));
    // The Fusion joint's limits: −20° … 20° about the exported pose.
    let m = hinged_at("-90deg", "250deg", "290deg");
    let script = crate::target::ParamTarget::emit(
        &crate::targets::fusion::FusionTarget,
        &m,
        &crate::target::EmitOptions::default(),
    )
    .unwrap()
    .remove(0)
    .contents;
    let line = script
        .lines()
        .find(|l| l.contains("rotationLimits"))
        .expect("a limited revolute joint");
    let value = |key: &str| -> f64 {
        let at = line.find(key).unwrap() + key.len();
        line[at..]
            .split(';')
            .next()
            .unwrap()
            .trim()
            .parse()
            .unwrap()
    };
    assert!(close(value("minimumValue = "), deg(-20.0)), "{line}");
    assert!(close(value("maximumValue = "), deg(20.0)), "{line}");
}

// Value: protects=a turn already inside its range is never moved (a range wider than a turn:
// 400° in 0° … 720° stays 400°; a full-turn pivot at its upper stop, 360° in 0° … 360°, stays
// there, so its Fusion limits are −360° … 0°, never 0° … 360°); fails_when=turn_within shifts
// to the lowest whole-turn copy again; why_new=review finding eval.rs:374; seam=turn_within +
// the writer's limits; no_claim=the lowering's turn (datum-occt tests/param_assembly.rs)
#[test]
fn a_turn_inside_its_range_stays_where_it_is() {
    let deg = |d: f64| d.to_radians();
    let close = |a: f64, b: f64| (a - b).abs() < 1e-12;
    assert!(close(
        turn_within(deg(400.0), deg(0.0), deg(720.0)),
        deg(400.0)
    ));
    assert!(close(
        turn_within(deg(360.0), deg(0.0), deg(360.0)),
        deg(360.0)
    ));
    assert!(close(turn_within(deg(0.0), deg(0.0), deg(360.0)), deg(0.0)));
    // Float noise past an end is still inside.
    let noisy = deg(360.0) + 1e-12;
    assert!(close(turn_within(noisy, deg(0.0), deg(360.0)), noisy));
    let m = hinged_at("360deg", "0deg", "360deg");
    let script = crate::target::ParamTarget::emit(
        &crate::targets::fusion::FusionTarget,
        &m,
        &crate::target::EmitOptions::default(),
    )
    .unwrap()
    .remove(0)
    .contents;
    let line = script
        .lines()
        .find(|l| l.contains("rotationLimits"))
        .expect("a limited revolute joint");
    let value = |key: &str| -> f64 {
        let at = line.find(key).unwrap() + key.len();
        line[at..]
            .split(';')
            .next()
            .unwrap()
            .trim()
            .parse()
            .unwrap()
    };
    assert!(close(value("minimumValue = "), deg(-360.0)), "{line}");
    assert!(close(value("maximumValue = "), 0.0), "{line}");
}

/// A field (REFERENCE) the base is jointed to, a sub-assembly holding a lever jointed to the
/// base and a reference plug, a connector to each.
fn with_environment() -> ParamModel {
    let mut b = ModelBuilder::new("env");
    let field = b.component("field", ComponentRole::Reference);
    let base = b.component("base", ComponentRole::Made);
    let plug = b.component("plug", ComponentRole::Reference);
    let lever = b.component("lever", ComponentRole::Made);
    let asm = b.component("asm", ComponentRole::Made);
    let id = b.identity().unwrap();
    b.occurrence(None, "field", field, id);
    b.occurrence(None, "base", base, id);
    b.occurrence(Some(asm), "plug", plug, id);
    b.occurrence(Some(asm), "lever", lever, id);
    b.occurrence(None, "asm", asm, id);
    let frame = |b: &mut ModelBuilder| MateFrame {
        origin: b.v3("0mm", "0mm", "0mm").unwrap(),
        z: b.v3("0", "0", "1").unwrap(),
        x: b.v3("1", "0", "0").unwrap(),
    };
    let connector = |b: &mut ModelBuilder, a: Vec<usize>, c: Vec<usize>, kind: &str| Connector {
        kind: kind.into(),
        a: OccPath(a),
        b: OccPath(c),
        frame_a: frame(b),
        frame_b: frame(b),
        free: Vec::new(),
        note: String::new(),
    };
    let c0 = connector(&mut b, vec![0], vec![1], "rest");
    b.connector(c0);
    let c1 = connector(&mut b, vec![1], vec![2, 1], "pivot");
    b.connector(c1);
    for (name, base_p, placed_p, conn) in [
        ("base", vec![0], vec![1], 0),
        ("lever", vec![1], vec![2, 1], 1),
    ] {
        let (fb, fp) = (frame(&mut b), frame(&mut b));
        let (angle, offset) = (b.e("0deg").unwrap(), b.e("0mm").unwrap());
        b.joint(Joint {
            name: name.into(),
            kind: JointKind::Rigid,
            base: OccPath(base_p),
            placed: OccPath(placed_p),
            frame_base: fb,
            frame_placed: fp,
            angle,
            offset,
            limits: None,
            connector: Some(conn),
            note: String::new(),
            anchors: [None, None],
            labels: Default::default(),
        });
    }
    b.finish().unwrap()
}

// Value: protects=`--no-references` leaves only made parts, every path / id renumbered and
// the jointed part whose base was the environment grounded at its pose; fails_when=a path,
// component id or connector index is not remapped, or a reference survives;
// why_new=`datum export --target fusion --no-references`; seam=none; no_claim=the writer
#[test]
fn dropping_the_references_renumbers_paths_components_and_connectors() {
    let mut m = with_environment();
    let removed = m.drop_references();
    assert_eq!(removed, ["field", "asm/plug"]);
    m.validate().expect("still a valid model");
    let names: Vec<&str> = m.components.iter().map(|c| c.name.as_str()).collect();
    assert_eq!(names, ["base", "lever", "asm"]);
    let walked: Vec<(Vec<usize>, String, usize)> = walk_occurrences(&m, MAX_OCCURRENCES)
        .into_iter()
        .map(|(p, n, o)| (p.0, n, o.component.0))
        .collect();
    assert_eq!(
        walked,
        [
            (vec![0], "base".to_string(), 0),
            (vec![1], "asm".to_string(), 2),
            (vec![1, 0], "asm/lever".to_string(), 1),
        ]
    );
    // The field's connector and the joint based on it are gone: `base` is grounded.
    assert_eq!(m.connectors.len(), 1);
    assert_eq!(m.connectors[0].a, OccPath(vec![0]));
    assert_eq!(m.connectors[0].b, OccPath(vec![1, 0]));
    assert_eq!(m.joints.len(), 1);
    let j = &m.joints[0];
    assert_eq!(
        (j.base.clone(), j.placed.clone()),
        (OccPath(vec![0]), OccPath(vec![1, 0]))
    );
    assert_eq!(j.connector, Some(0));
    // Nothing more to drop.
    assert!(m.drop_references().is_empty());
}

/// A closed `a × a × a` cube as a kernel mesh: each face its own four corners (repeated per
/// face, as a kernel mesh does), two triangles per face.
fn cube_mesh(a: f64) -> (Vec<[f64; 3]>, Vec<[u32; 3]>) {
    let mut pos: Vec<[f64; 3]> = Vec::new();
    let mut tris: Vec<[u32; 3]> = Vec::new();
    // Each face: an outward normal axis k and sign s, its corners counter-clockwise from out.
    for k in 0..3 {
        for s in [0.0, a] {
            let (u, v) = ((k + 1) % 3, (k + 2) % 3);
            let mut c = Vec::new();
            for (du, dv) in [(0.0, 0.0), (a, 0.0), (a, a), (0.0, a)] {
                let mut p = [0.0; 3];
                p[k] = s;
                p[u] = du;
                p[v] = dv;
                c.push(p);
            }
            if s == 0.0 {
                c.reverse();
            }
            let b = pos.len() as u32;
            pos.extend(c);
            tris.push([b, b + 1, b + 2]);
            tris.push([b, b + 2, b + 3]);
        }
    }
    (pos, tris)
}

#[test]
fn a_cubes_turning_is_its_edges_times_a_right_angle() {
    let (pos, tris) = cube_mesh(10.0);
    // 12 edges of 10 mm, each turning π/2; the face diagonals are flat (0).
    let t = mesh_turning(&pos, &tris);
    assert!(
        (t - 12.0 * 10.0 * std::f64::consts::FRAC_PI_2).abs() < 1e-9,
        "{t}"
    );
}

#[test]
fn a_cylinders_turning_is_2_pi_its_length_at_any_resolution() {
    for n in [8, 64] {
        let (r, l) = (3.0, 10.0);
        let mut pos: Vec<[f64; 3]> = Vec::new();
        let mut tris: Vec<[u32; 3]> = Vec::new();
        let ring = |z: f64| -> Vec<[f64; 3]> {
            (0..n)
                .map(|i| {
                    let a = std::f64::consts::TAU * i as f64 / n as f64;
                    [r * a.cos(), r * a.sin(), z]
                })
                .collect()
        };
        pos.extend(ring(0.0));
        pos.extend(ring(l));
        let n32 = n as u32;
        for i in 0..n32 {
            let j = (i + 1) % n32;
            tris.push([i, j, n32 + j]);
            tris.push([i, n32 + j, n32 + i]);
        }
        // The caps: a centre point each.
        pos.push([0.0, 0.0, 0.0]);
        pos.push([0.0, 0.0, l]);
        for i in 0..n32 {
            let j = (i + 1) % n32;
            tris.push([2 * n32, j, i]);
            tris.push([2 * n32 + 1, n32 + i, n32 + j]);
        }
        // The side: 2π L; the two rim edges turn π/2 each over the polygon's perimeter.
        let perim = 2.0 * n as f64 * r * (std::f64::consts::PI / n as f64).sin();
        let want = std::f64::consts::TAU * l + 2.0 * perim * std::f64::consts::FRAC_PI_2;
        let t = mesh_turning(&pos, &tris);
        assert!((t - want).abs() < 1e-7 * want, "n {n}: {t} vs {want}");
    }
}

#[test]
fn the_check_bounds_are_the_surface_tolerance_times_area_and_turning() {
    let e = PartExpect {
        solids: 1,
        volume: 1000.0,
        area: 600.0,
        min: [0.0; 3],
        max: [10.0; 3],
        turning: 60.0 * std::f64::consts::PI,
        threads: 0,
    };
    let (dv, da) = e.tolerances(SURFACE_TOL_MM);
    // |ΔV| ≤ ε A: a 10 mm cube offset by 1e-4 mm gains 6 · 100 · 1e-4 = 0.06 mm³.
    assert!((dv - (0.06 + 1e-6 + 1e-6)).abs() < 1e-12, "{dv}");
    // |ΔA| ≤ ε · turning: offset by ε its area grows by ε · 12 · 10 · π/2 (+ O(ε²)).
    assert!(
        (da - (1e-4 * 60.0 * std::f64::consts::PI + 1e-6 + 6e-7)).abs() < 1e-12,
        "{da}"
    );
    // The real offset cube is inside both bounds.
    let eps = SURFACE_TOL_MM;
    let a = 10.0 + 2.0 * eps;
    let grown_v = a * a * a
        - 4.0 * 3.0 * 10.0 * eps * eps * (1.0 - std::f64::consts::FRAC_PI_4)
        - 8.0 * eps.powi(3) * (1.0 - std::f64::consts::PI / 6.0);
    assert!((grown_v - 1000.0).abs() <= dv * 1.001, "{grown_v}");
    let grown_a = 600.0
        + 12.0 * 10.0 * std::f64::consts::FRAC_PI_2 * eps
        + 4.0 * std::f64::consts::PI * eps * eps;
    assert!((grown_a - 600.0) <= da, "{grown_a}");
}

/// A sketch of `areas`, each its loops as squares `(corner, size)` (mm, a corner on the
/// diagonal), moved along u by parameter `x`, and an extrude of it.
fn squares(areas: &[&[(f64, f64)]], x: f64) -> (ModelBuilder, ComponentId, FeatureId) {
    let mut b = ModelBuilder::new("t");
    b.param("x", mm(x)).unwrap();
    let c = b.component("t", ComponentRole::Made);
    let body = b.body(c, "t");
    let areas = areas
        .iter()
        .map(|loops| {
            loops
                .iter()
                .map(|(at, size)| Curve::Rect {
                    corner: b.p2(&format!("{at}mm + x"), &format!("{at}mm")).unwrap(),
                    width: b.e(&format!("{size}mm")).unwrap(),
                    height: b.e(&format!("{size}mm")).unwrap(),
                })
                .collect()
        })
        .collect();
    let profile = b.sketch_areas(c, "s", SketchPlane::Base(BasePlane::XZ), areas);
    let distance = b.e("2mm").unwrap();
    b.feature(
        c,
        "e",
        FeatureKind::Extrude {
            profile,
            distance,
            direction: ExtentDirection::Positive,
            op: BodyOp::New(body),
        },
    );
    (b, c, profile)
}

fn refusals(b: ModelBuilder) -> Vec<String> {
    match b.finish() {
        Err(BuildError::Invalid(errs)) => errs.iter().map(|e| e.to_string()).collect(),
        other => panic!("{other:?}"),
    }
}

// Value: protects=a sketch of several areas is refused where its areas touch, a hole is outside
// its area or an area has no curve, and by every feature but an extrude; fails_when=Fusion or the
// replay fills other areas than the model says; seam=ParamModel::validate; no_claim=a sketch of
// one area, whose holes are not checked here
#[test]
fn a_sketch_of_several_areas_keeps_them_apart() {
    // A ring, and in its hole another area with a hole of its own.
    let nested: &[&[(f64, f64)]] = &[&[(0.0, 20.0), (1.0, 18.0)], &[(5.0, 8.0), (6.0, 2.0)]];
    let m = squares(nested, 0.0).0.finish().unwrap();
    let FeatureKind::Sketch(s) = &m.components[0].features[0].kind else {
        panic!("a sketch");
    };
    assert_eq!(s.area_starts, [2]);
    let loops: Vec<usize> = s.by_area(&s.curves).iter().map(|a| a.len()).collect();
    assert_eq!(loops, [2, 2]);
    for (areas, says) in [
        (
            &[&[(0.0, 5.0)][..], &[(5.0, 5.0)]] as &[&[(f64, f64)]],
            "t/s: area 2 touches or overlaps area 1",
        ),
        (
            &[&[(0.0, 5.0)], &[(10.0, 5.0), (30.0, 1.0)]],
            "t/s: hole 1 of area 2 is not inside its area, clear of its other holes",
        ),
        (
            &[&[(0.0, 5.0)], &[]],
            "t/s: every area needs an outer boundary of its own",
        ),
    ] {
        assert_eq!(refusals(squares(areas, 0.0).0), [says]);
    }
    let (mut b, c, profile) = squares(nested, 5.0);
    let body = b.body(c, "r");
    let angle = b.e("90deg").unwrap();
    let revolve = FeatureKind::Revolve {
        profile,
        axis: Axis::Z,
        angle,
        op: BodyOp::New(body),
    };
    b.feature(c, "r", revolve);
    let says = "t/r: sketch #0 holds 2 areas: only an extrude takes several";
    assert_eq!(refusals(b), [says]);
}

// Value: protects=areas that touch at another parameter value are an issue there, so no replay
// builds them; fails_when=only the defaults are checked; seam=ParamModel::evaluate
#[test]
fn areas_that_a_parameter_brings_together_are_an_issue_at_that_point() {
    let mut b = ModelBuilder::new("t");
    b.param("gap", mm(2.0)).unwrap();
    let c = b.component("t", ComponentRole::Made);
    let circle = |b: &mut ModelBuilder, u: &str| {
        vec![Curve::Circle {
            center: b.p2(u, "0mm").unwrap(),
            diameter: b.e("4mm").unwrap(),
        }]
    };
    let areas = vec![circle(&mut b, "0mm"), circle(&mut b, "4mm + gap")];
    b.sketch_areas(c, "s", SketchPlane::Base(BasePlane::XY), areas);
    let m = b.finish().unwrap();
    let at = |gap: f64| m.evaluate(&[("gap".to_string(), mm(gap))].into()).issues;
    assert_eq!(at(0.001), []);
    for gap in [0.0, -1.0] {
        let issue = EvalIssue {
            site: "t/s".to_string(),
            error: "area 2 touches or overlaps area 1".to_string(),
        };
        assert_eq!(at(gap), [issue]);
    }
}

// Value: protects=a sketch of letters is refused where it holds something else too, letters touch,
// one has no shape or a curve no writer draws, and by every feature but an extrude; fails_when=Fusion
// draws a Bézier curve as a line or makes one area of two letters; seam=ParamModel::validate;
// no_claim=the letters of a font, which the lowering freezes
#[test]
fn a_sketch_of_letters_holds_letters_that_are_apart() {
    use datum_core::text::{Edge, LetterSource, PlacedLetter, Technical};
    let pen = Technical {
        height: 5.0,
        stroke: 0.7,
    };
    let letter = |shape: usize, x: f64| PlacedLetter {
        ch: 'I',
        shape,
        at: (x, 0.0),
    };
    let text = TextProfile {
        content: "II".to_string(),
        shapes: vec![pen.shape(u32::from('I'))],
        letters: vec![letter(0, 0.0), letter(0, 2.0)],
    };
    let made = |text: &TextProfile, plane: SketchPlane, curve: bool, revolve: bool| {
        let mut b = ModelBuilder::new("t");
        let c = b.component("t", ComponentRole::Made);
        let body = b.body(c, "t");
        let mut sketch = Sketch::of_letters(plane, text.clone());
        if curve {
            let circle = Curve::Circle {
                center: b.p2("50mm", "0mm").unwrap(),
                diameter: b.e("4mm").unwrap(),
            };
            sketch.curves.push(circle);
        }
        let profile = b.feature(c, "s", FeatureKind::Sketch(sketch));
        let op = BodyOp::New(body);
        let kind = if revolve {
            FeatureKind::Revolve {
                profile,
                axis: Axis::Z,
                angle: b.e("90deg").unwrap(),
                op,
            }
        } else {
            FeatureKind::Extrude {
                profile,
                distance: b.e("1mm").unwrap(),
                direction: ExtentDirection::Positive,
                op,
            }
        };
        b.feature(c, "f", kind);
        b
    };
    let xz = SketchPlane::Base(BasePlane::XZ);
    assert!(made(&text, xz, false, false).finish().is_ok());
    let changed = |change: &dyn Fn(&mut TextProfile)| {
        let mut text = text.clone();
        change(&mut text);
        refusals(made(&text, xz, false, false))
    };
    for (found, says) in [
        (
            refusals(made(&text, xz, true, false)),
            "t/s: a sketch of letters holds nothing else",
        ),
        (
            refusals(made(&text, xz, false, true)),
            "t/f: sketch #0 holds letters: only an extrude takes them",
        ),
        (
            changed(&|t| t.letters[1] = letter(0, 0.5)),
            "t/s: area 2 touches or overlaps area 1",
        ),
        (
            changed(&|t| t.letters[1] = letter(1, 2.0)),
            "t/s: letter 1 has no shape",
        ),
        (
            changed(&|t| t.letters.clear()),
            "t/s: the sketch holds no letter",
        ),
        (
            changed(&|t| {
                let vertex = &mut t.shapes[0].areas[0].outer.vertices[0];
                vertex.edge = Edge::Quad { control: vertex.at };
            }),
            "t/s: letter 0 has a curve that is neither a line nor an arc",
        ),
    ] {
        assert_eq!(found, [says]);
    }
}
