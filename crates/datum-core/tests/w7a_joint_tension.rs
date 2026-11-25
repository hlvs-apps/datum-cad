//! W7a — JOINT-DERIVED FEM load cases, kernel-free: `joint_tension(part, a, b, tension)`
//! lowers to the same `FemLoadCase` as a hand-written `load_case` (a fixture on joint `a`'s
//! bearing patch, the force `tension · (centre_b − centre_a)/|…|` on joint `b`'s), the
//! patches lie on the SIDE the partner presses (a socket's far wall, a ball's near side) and
//! on the rigid seat only, and every misuse is a localized E-code (`E0803`, `E0813`,
//! `E0814`, typeck `E0100`). The regions against the real kernel (non-empty, right side,
//! exact area) are `datum-occt/tests/joint_bearing.rs`; the FEM run on a link is the W7 gate
//! (`datum-cli/tests/cli_w7_gate.rs`).

use datum_core::ir::{Design, ShapeKind};
use datum_core::joint::{seat_top, tension_bearings, JointSide, BEARING_HALF_ANGLE_DEG};
use datum_core::pipeline::{compile, CompileResult};
use datum_core::span::Span;

/// A cup link (a snap socket at each end, its joint centres 26 mm apart on X) and a ball
/// link (a ball hanging at each end) — the stand-in's two link kinds — built from one Ø14 mm
/// snap ball joint; `extra` is spliced into `main` before the emits.
fn links(joint: &str, extra: &str) -> String {
    format!(
        r#"
fn main() {{
    process fdm {{ infill: 1.0 }};
    let j = {joint};
    let zc = 6mm + j.receiver_bottom;
    let cr = move(j.socket, 0mm, 0mm, zc);
    let cf = move(j.socket, 26mm, 0mm, zc);
    let cup = fuse(fuse(move(box(40mm, 12mm, 6mm), -7mm, -6mm, 0mm), cr), cf);
    cup.material = pla;
    let br = move(j.ball, 0mm, 0mm, 0mm);
    let bf = move(j.ball, 26mm, 0mm, 0mm);
    let hanger = fuse(fuse(move(box(40mm, 14mm, 8mm), -7mm, -7mm, j.mover_top), br), bf);
    hanger.material = pla;
    {extra}
    emit cup;
    emit hanger;
}}
"#
    )
}

const SNAP: &str = "ball_joint(14mm, 10deg, 80deg, snap, pla, 0.5N, 80N)";

fn accepted(src: &str) -> Design {
    let r = compile(src);
    assert!(
        r.accepted(),
        "rejected:\n{src}\n{:#?}",
        r.diagnostics
            .iter()
            .filter(|d| d.code.as_deref().is_some_and(|c| c.starts_with('E')))
            .collect::<Vec<_>>()
    );
    r.design.expect("a design")
}

fn codes(r: &CompileResult) -> Vec<String> {
    r.diagnostics
        .iter()
        .filter_map(|d| d.code.clone())
        .collect()
}

/// The error diagnostic with `code`, or a panic listing what was reported.
fn error_with(src: &str, code: &str) -> String {
    let r = compile(src);
    assert!(!r.accepted(), "accepted, expected {code}:\n{src}");
    r.diagnostics
        .iter()
        .find(|d| d.code.as_deref() == Some(code))
        .map(|d| d.message.clone())
        .unwrap_or_else(|| panic!("expected {code}, got {:?}:\n{src}", codes(&r)))
}

fn near(a: [f64; 3], b: [f64; 3]) -> bool {
    (0..3).all(|i| (a[i] - b[i]).abs() < 1e-9)
}

#[test]
fn a_joint_tension_case_is_an_ordinary_load_case_named_after_its_joints() {
    let d = accepted(&links(
        SNAP,
        "let pull = joint_tension(cup, cr, cf, 40N);\n    let hang = joint_tension(hanger, br, bf, 25N, 1.2mm);",
    ));
    assert_eq!(d.fem_cases.len(), 2);
    let pull = &d.fem_cases[0];
    assert_eq!(pull.name, "pull");
    assert_eq!(pull.part_label, "cup");
    assert_eq!(pull.fixtures.len(), 1);
    assert_eq!(pull.forces.len(), 1);
    assert_eq!(pull.fixtures[0].name, "cr");
    assert_eq!(pull.forces[0].name, "cf");
    // The tension runs joint centre a → joint centre b: +X here.
    assert!(
        near(pull.forces[0].force, [40.0, 0.0, 0.0]),
        "{:?}",
        pull.forces[0].force
    );
    assert_eq!(pull.mesh_size, None);
    let hang = &d.fem_cases[1];
    assert_eq!(
        (hang.name.as_str(), hang.part_label.as_str()),
        ("hang", "hanger")
    );
    assert!(near(hang.forces[0].force, [25.0, 0.0, 0.0]));
    assert_eq!(hang.mesh_size, Some(1.2));
    // Same IR: the regions are plain solids (an intersect of a shell, a cap and the seat
    // half-space, then the feature's own placement) — nothing FEM-specific in the shapes.
    for r in [pull.fixtures[0].region, pull.forces[0].region] {
        assert!(
            matches!(d.shapes[r.0].kind, ShapeKind::Translate { .. }),
            "the region is placed like its feature: {:?}",
            d.shapes[r.0].kind
        );
        let inner = d.shapes[r.0].inputs[0];
        assert!(matches!(d.shapes[inner.0].kind, ShapeKind::Intersect));
    }
}

/// Re-derive the bearings of `(part, a, b)` named by bindings in a compiled design: the
/// joint_tension case `case` (index) records the part and the region spans; the feature
/// ids are found as the placed features whose joint frame origin is the case's centre.
fn bearings_of(d: &Design, case: usize) -> datum_core::joint::TensionBearings {
    let lc = &d.fem_cases[case];
    // The placed features: every shape traced to a joint feature that is material of the
    // part, in creation order (rear first: it is bound first in the sources above).
    let feats: Vec<_> = d
        .shapes
        .iter()
        .filter(|s| {
            matches!(
                s.kind,
                ShapeKind::Translate { .. } | ShapeKind::Rotate { .. }
            ) && datum_core::joint::trace_feature(d, s.id).is_some()
                && datum_core::joint::part_contains(d, lc.part, s.id)
        })
        .map(|s| s.id)
        .collect();
    // Outermost placements only (a `rotate` then `move` traces twice).
    let feats: Vec<_> = feats
        .iter()
        .copied()
        .filter(|f| {
            !feats
                .iter()
                .any(|g| g != f && d.shapes[g.0].inputs.first() == Some(f))
        })
        .collect();
    assert_eq!(feats.len(), 2, "two placed features in the part");
    let mut d2 = d.clone();
    tension_bearings(
        &mut d2,
        lc.part,
        feats[0],
        feats[1],
        10.0,
        ("a", "b"),
        Span::new(0, 0),
    )
    .expect("derivable")
}

#[test]
fn a_socket_bears_on_its_far_wall_and_a_ball_on_its_near_side() {
    let d = accepted(&links(
        SNAP,
        "let pull = joint_tension(cup, cr, cf, 40N);\n    let hang = joint_tension(hanger, br, bf, 40N);",
    ));
    let spec = &d.joints[0];
    let rcav = spec.dims.cavity_d / 2.0;
    let zc = 6.0 + spec.dims.receiver_bottom;
    // Cup link (two receivers): held at the rear socket's REAR wall, pulled at the front
    // socket's FRONT wall — each ball presses outward on its socket.
    let cup = bearings_of(&d, 0);
    assert!(near(cup.direction, [1.0, 0.0, 0.0]));
    assert_eq!(cup.fixture.side, JointSide::Receiver);
    assert!(near(cup.fixture.centre, [0.0, 0.0, zc]));
    assert!(
        near(cup.fixture.contact_part, [-1.0, 0.0, 0.0]),
        "{:?}",
        cup.fixture
    );
    assert!(near(cup.force.centre, [26.0, 0.0, zc]));
    assert!(
        near(cup.force.contact_part, [1.0, 0.0, 0.0]),
        "{:?}",
        cup.force
    );
    assert!((cup.fixture.radius - rcav).abs() < 1e-12);
    // Ball link (two movers): each socket pulls its ball by the ball's INNER side.
    let ball = bearings_of(&d, 1);
    assert_eq!(ball.force.side, JointSide::Mover);
    assert!(
        near(ball.fixture.contact_part, [1.0, 0.0, 0.0]),
        "{:?}",
        ball.fixture
    );
    assert!(
        near(ball.force.contact_part, [-1.0, 0.0, 0.0]),
        "{:?}",
        ball.force
    );
    assert!((ball.force.radius - spec.dims.d / 2.0).abs() < 1e-12);
    assert!(near(ball.force_vector, [10.0, 0.0, 0.0]));
    // The half-angle is the documented 45°; the stand-in's seat rim is the equator.
    assert_eq!(BEARING_HALF_ANGLE_DEG, 45.0);
    assert_eq!(seat_top(spec.style, &spec.dims, &spec.sizing), 0.0);
}

#[test]
fn a_rotated_joint_frame_carries_its_bearing_patch_with_it() {
    // Sockets lying on their side (opening axis −Y): the tension along X still pulls ACROSS
    // the opening axis, and the patch is placed with the feature's own rotate + move.
    let src = links(
        SNAP,
        "let sr = move(rotate(j.socket, 1, 0, 0, 90deg), 0mm, 0mm, 40mm);
    let sf = move(rotate(j.socket, 1, 0, 0, 90deg), 26mm, 0mm, 40mm);
    let side = fuse(fuse(move(box(40mm, 6mm, 20mm), -7mm, j.receiver_bottom, 30mm), sr), sf);
    side.material = pla;
    let lying = joint_tension(side, sr, sf, 30N);",
    )
    .replace("    emit hanger;", "    emit hanger;\n    emit side;");
    let d = accepted(&src);
    let lc = &d.fem_cases[0];
    assert!(near(lc.forces[0].force, [30.0, 0.0, 0.0]));
    let b = bearings_of(&d, 0);
    assert!(near(b.force.contact_part, [1.0, 0.0, 0.0]), "{:?}", b.force);
    // In the joint frame the contact is still horizontal: +X.
    assert!(near(b.force.contact, [1.0, 0.0, 0.0]), "{:?}", b.force);
    let region = &d.shapes[lc.forces[0].region.0];
    assert!(matches!(region.kind, ShapeKind::Translate { .. }));
    assert!(matches!(
        d.shapes[region.inputs[0].0].kind,
        ShapeKind::Rotate { .. }
    ));
}

#[test]
fn a_tension_through_a_snap_opening_has_no_bearing_surface() {
    // Two sockets stacked on one column, the tension pulling the upper one UP — out
    // through its hooks, which hold only the snap pull-out force.
    let src = links(
        SNAP,
        "let low = move(j.socket, 60mm, 0mm, zc);
    let high = move(j.socket, 60mm, 0mm, zc + 2 * j.receiver_bottom + 20mm);
    let column = fuse(fuse(move(box(10mm, 10mm, 90mm), 55mm, -5mm, 0mm), low), high);
    column.material = pla;
    let up = joint_tension(column, low, high, 40N);",
    );
    let msg = error_with(&src, "E0814");
    assert!(
        msg.contains("`high`") && msg.contains("OPENING") && msg.contains("hold"),
        "{msg}"
    );
    // The other way round the low socket is pulled DOWN into its seat — fine — but the
    // high one is now the held joint, pulled up at its hooks: still E0814, naming it.
    let msg = error_with(
        &src.replace(
            "joint_tension(column, low, high",
            "joint_tension(column, high, low",
        ),
        "E0814",
    );
    assert!(msg.contains("`high`"), "{msg}");
}

#[test]
fn a_keyed_joint_bears_below_its_slot() {
    let d = accepted(&links(
        "ball_joint(12mm, 20deg, 30deg, keyed)",
        "let pull = joint_tension(cup, cr, cf, 40N);",
    ));
    let spec = &d.joints[0];
    assert_eq!(seat_top(spec.style, &spec.dims, &spec.sizing), 0.0);
    let b = bearings_of(&d, 0);
    assert!(near(b.force.contact_part, [1.0, 0.0, 0.0]));
}

#[test]
fn a_hinge_bears_across_its_pin_never_along_it() {
    let hinge = r#"
fn main() {
    process fdm;
    let j = hinge_joint(8mm, 12mm, -30deg, 30deg, keyed);
    let zc = 4mm + j.receiver_bottom;
    let r0 = move(j.barrel, 0mm, 0mm, zc);
    let r1 = move(j.barrel, 0mm, 30mm, zc);
    let strap = fuse(fuse(move(box(14mm, 44mm, 4mm), -7mm, -7mm, 0mm), r0), r1);
    strap.material = pla;
    let across = joint_tension(strap, r0, r1, 40N);
    emit strap;
}
"#;
    let d = accepted(hinge);
    assert!(near(d.fem_cases[0].forces[0].force, [0.0, 40.0, 0.0]));
    let b = bearings_of(&d, 0);
    assert!(near(b.force.contact_part, [0.0, 1.0, 0.0]), "{:?}", b.force);
    // Barrels side by side along their own axis (X): the pull is along the pin.
    let along = hinge
        .replace(
            "move(j.barrel, 0mm, 30mm, zc)",
            "move(j.barrel, 30mm, 0mm, zc)",
        )
        .replace(
            "box(14mm, 44mm, 4mm), -7mm, -7mm",
            "box(44mm, 14mm, 4mm), -7mm, -7mm",
        );
    let msg = error_with(&along, "E0814");
    assert!(msg.contains("along its axis"), "{msg}");
}

#[test]
fn misused_features_are_e0813_naming_the_argument() {
    let msg = error_with(
        &links(SNAP, "let c = joint_tension(cup, cup, cf, 40N);"),
        "E0813",
    );
    assert!(msg.contains("`cup` is not a joint feature"), "{msg}");
    let msg = error_with(
        &links(SNAP, "let c = joint_tension(cup, br, cf, 40N);"),
        "E0813",
    );
    assert!(
        msg.contains("`br` is not material of the loaded part"),
        "{msg}"
    );
    let msg = error_with(
        &links(SNAP, "let c = joint_tension(cup, cf, cf, 40N);"),
        "E0813",
    );
    assert!(msg.contains("share one joint centre"), "{msg}");
    // A part moved after fusing: its features are in another frame.
    let msg = error_with(
        &links(
            SNAP,
            "let shifted = move(cup, 5mm, 0mm, 0mm);\n    shifted.material = pla;\n    let c = joint_tension(shifted, cr, cf, 40N);",
        ),
        "E0813",
    );
    assert!(msg.contains("not material of the loaded part"), "{msg}");
    // A cut's TOOL is not material either.
    let msg = error_with(
        &links(
            SNAP,
            "let holed = cut(move(box(40mm, 12mm, 6mm), -7mm, -6mm, 0mm), cr);\n    holed.material = pla;\n    let c = joint_tension(holed, cr, cf, 40N);",
        ),
        "E0813",
    );
    assert!(msg.contains("`cr` is not material"), "{msg}");
}

#[test]
fn a_tension_must_be_a_positive_force() {
    for t in ["0N", "-5N"] {
        let msg = error_with(
            &links(SNAP, &format!("let c = joint_tension(cup, cr, cf, {t});")),
            "E0803",
        );
        assert!(msg.contains("positive force"), "{msg}");
    }
    // The shapes are typeck's E0100 like every builtin.
    let r = compile(&links(SNAP, "let c = joint_tension(cup, cr, cf, 40mm);"));
    assert!(codes(&r).contains(&"E0100".to_string()), "{:?}", codes(&r));
    let r = compile(&links(SNAP, "let c = joint_tension(cup, cr, 40N);"));
    assert!(codes(&r).contains(&"E0100".to_string()), "{:?}", codes(&r));
}

#[test]
fn a_joint_tension_case_feeds_the_fem_obligations() {
    let d = accepted(&links(
        SNAP,
        "let pull = joint_tension(hanger, br, bf, 40N);\n    obligation(safety_factor(hanger, pull) >= 2, fdm);\n    obligation(max_deflection(hanger, pull) <= 1mm, fdm);",
    ));
    assert_eq!(d.fem_cases.len(), 1);
    assert_eq!(
        d.obligations
            .iter()
            .filter(|o| o
                .predicate
                .as_ref()
                .is_some_and(|p| p.metric.fem_case().is_some()))
            .count(),
        2
    );
}

#[test]
fn the_derivation_is_deterministic() {
    let src = links(SNAP, "let pull = joint_tension(cup, cr, cf, 40N);");
    let a = accepted(&src);
    let b = accepted(&src);
    assert_eq!(a.fem_cases, b.fem_cases);
    assert_eq!(a.shapes, b.shapes);
}
