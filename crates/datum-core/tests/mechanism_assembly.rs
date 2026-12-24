//! Mechanism assemblies (kernel-free): printed screws, pivots, slides, rails, rests, the loop
//! solver, poses, and every new diagnostic. Geometry-free: placements, coordinates and
//! codes only (the kernel checks live in the CLI tests).

use datum_core::assembly::{build_graph, solve};
use datum_core::pipeline::compile;

fn codes(src: &str) -> Vec<String> {
    compile(src)
        .diagnostics
        .iter()
        .filter_map(|d| d.code.clone())
        .collect()
}

fn accepted(src: &str) -> datum_core::ir::Design {
    let r = compile(src);
    let errors: Vec<_> = r
        .diagnostics
        .iter()
        .filter(|d| d.severity == datum_core::diag::Severity::Error)
        .map(|d| format!("{:?} {}", d.code, d.message))
        .collect();
    assert!(
        errors.is_empty(),
        "expected the design to compile: {errors:?}"
    );
    r.design.expect("a design")
}

/// A parallelogram four-bar: two cranks on ground pins at (0,0) and (40,0), a coupler on
/// their far pins. `PIVOT1` / `PIVOT2` / `COUPLER2` are substituted per test.
const FOURBAR: &str = r#"
struct Pin { d: Length }

fn crank() -> (Solid, Solid, Solid) {
    let bore = move(cylinder(6.4mm, 5mm, datum_z()), 0mm, 0mm, -0.5mm);
    let pin = move(rotate(cylinder(6mm, 4mm, datum_z()), 0, 0, 1, -90deg), 30mm, 0mm, 4mm);
    let bar = cut(move(box(40mm, 10mm, 4mm), -5mm, -5mm, 0mm), bore);
    return (fuse(bar, pin), bore, pin);
}

fn main() {
    process fdm;
    let pin1 = rotate(cylinder(6mm, 9mm, datum_z()), 0, 0, 1, 90deg);
    let pin2 = move(rotate(cylinder(6mm, 9mm, datum_z()), 0, 0, 1, 90deg), 40mm, 0mm, 0mm);
    let base = fuse(move(box(60mm, 20mm, 3mm), -10mm, -10mm, -3mm), pin1, pin2);
    let (k1, b1, p1) = crank();
    let (k2, b2, p2) = crank();
    let c1 = move(cylinder(6.4mm, 5mm, datum_z()), 0mm, 0mm, -0.5mm);
    let c2 = move(cylinder(6.4mm, 5mm, datum_z()), COUPLER2, 0mm, -0.5mm);
    let koppel = cut(cut(move(box(50mm, 10mm, 4mm), -5mm, -5mm, 0mm), c1), c2);
    pivot(provide(base.pin1, Pin { d: 6mm }, pin1), provide(k1.bore, Pin { d: 6.4mm }, b1)PIVOT1);
    pivot(provide(base.pin2, Pin { d: 6mm }, pin2), provide(k2.bore, Pin { d: 6.4mm }, b2)PIVOT2);
    pivot(provide(k1.pin, Pin { d: 6mm }, p1), provide(koppel.b1, Pin { d: 6.4mm }, c1));
    pivot(provide(k2.pin, Pin { d: 6mm }, p2), provide(koppel.b2, Pin { d: 6.4mm }, c2));
    let linkage = assembly(base, k1, k2, koppel);
    emit linkage;
}
"#;

fn fourbar(p1: &str, p2: &str, coupler2: &str) -> String {
    FOURBAR
        .replace("PIVOT1", p1)
        .replace("PIVOT2", p2)
        .replace("COUPLER2", coupler2)
}

#[test]
fn parallelogram_is_solved_at_the_driven_angle() {
    let d = accepted(&fourbar(", -30deg, 60deg, 20deg", "", "40mm"));
    let g = build_graph(&d);
    let s = solve(&d, &g);
    // Every crank turned by the driver; the coupler stays level, translated by the crank tip.
    let k1 = s.placement(1).expect("crank 1 placed");
    let k2 = s.placement(2).expect("crank 2 placed");
    for k in [k1, k2] {
        let ang = k.rot[1][0].atan2(k.rot[0][0]).to_degrees();
        assert!(
            (ang - 110.0).abs() < 1e-6,
            "crank at 90° + 20°, found {ang}"
        );
    }
    let c = s.placement(3).expect("coupler placed");
    assert!(c.rot_is_identity_within(1e-9), "the coupler stays level");
    let tip = [
        -30.0 * 20f64.to_radians().sin(),
        30.0 * 20f64.to_radians().cos(),
    ];
    assert!(
        (c.trans[0] - tip[0]).abs() < 1e-6 && (c.trans[1] - tip[1]).abs() < 1e-6,
        "{:?}",
        c.trans
    );
    assert!(datum_core::assembly::frame_diagnostics(&d, &g, &s).is_empty());
}

#[test]
fn the_solve_is_deterministic() {
    let src = fourbar(", -30deg, 60deg, 37deg", "", "40mm");
    let a = solve(&accepted(&src), &build_graph(&accepted(&src)));
    let b = solve(&accepted(&src), &build_graph(&accepted(&src)));
    assert_eq!(a, b);
}

#[test]
fn a_loop_that_cannot_close_is_e0776() {
    // A coupler 120 mm between its bores cannot span cranks 40 mm apart.
    assert!(codes(&fourbar("", "", "120mm")).contains(&"E0776".to_string()));
}

#[test]
fn a_joint_pushed_past_its_range_is_e0777() {
    let c = codes(&fourbar(
        ", -30deg, 60deg, 20deg",
        ", -10deg, 10deg",
        "40mm",
    ));
    assert!(c.contains(&"E0777".to_string()), "{c:?}");
}

// Value: protects=a pose override on a LOOP-CLOSING (cut) joint drives the loop exactly like
// that joint's own `at` (the motion sweep drives a ranged joint this way); fails_when=the
// override reaches only the spanning-tree drivers, so a sweep of a ranged cut joint moves
// nothing and every sample passes at the modeled pose; why_new=only `at` drivers and tree-joint
// overrides were solved; seam=none; no_claim=the kernel collision sweep (motion_check) itself,
// only the solved coordinates
#[test]
fn an_override_on_a_loop_closing_joint_drives_the_loop() {
    // The walk reaches the coupler through crank 1 first, so the crank-2 / coupler pivot
    // (joint 3) closes the loop. Its own `at` is the oracle for the override.
    let free = fourbar("", "", "40mm");
    let driven = free.replacen("c2));", "c2), -30deg, 30deg, 15deg);", 1);
    assert_ne!(free, driven, "the fourth pivot got a pose");
    let d = accepted(&driven);
    let want = solve(&d, &build_graph(&d)).coords;
    assert!(
        want[0][0].abs() > 0.1,
        "the cut joint's `at` turns the cranks: {want:?}"
    );
    let f = accepted(&free);
    let got =
        datum_core::mechanism::solve_pose(&f, &build_graph(&f), &[(3, 0, 15f64.to_radians())]);
    assert!(got.converged, "{got:?}");
    for j in 0..4 {
        assert!(
            (got.coords[j][0] - want[j][0]).abs() < 1e-6,
            "joint {j}: override {:?} vs `at` {want:?}",
            got.coords
        );
    }
}

#[test]
fn bad_ranges_and_poses_are_e0773() {
    for p1 in [
        ", 10deg, -10deg",
        ", -10deg, 10deg, 30deg",
        ", 10deg, 20deg",
        ", -200deg, 200deg",
    ] {
        let c = codes(&fourbar(p1, "", "40mm"));
        assert!(c.contains(&"E0773".to_string()), "{p1}: {c:?}");
    }
}

#[test]
fn a_bore_not_larger_than_its_pin_is_e0774_and_tight_play_is_w0770() {
    let tight = fourbar("", "", "40mm").replacen(
        "provide(k1.bore, Pin { d: 6.4mm }",
        "provide(k1.bore, Pin { d: 6mm }",
        1,
    );
    assert!(codes(&tight).contains(&"E0774".to_string()));
    // 0.2 mm radial play is below the default 0.3 mm running clearance.
    assert!(codes(&fourbar("", "", "40mm")).contains(&"W0770".to_string()));
}

const SCREW: &str = r#"
struct Axle { d: Length }
fn main() {
    process fdm;
    let hole = move(rotate(printed_thread_hole(HOLE), 1, 0, 0, 180deg), 10mm, 10mm, 12mm);
    let block = cut(box(20mm, 20mm, 12mm), hole);
    let thread = printed_thread(THREAD);
    let shoulder = move(cylinder(7mm, 4.2mm, datum_z()), 0mm, 0mm, -4.2mm);
    let bolt = fuse(move(extrude(regular_profile(6, 10mm), 4mm, datum_z()), 0mm, 0mm, -8.2mm), shoulder, thread);
    screw(OPS);
    let demo = assembly(block, bolt);
    emit demo;
}
"#;

fn screw_src(hole: &str, thread: &str, ops: &str) -> String {
    SCREW
        .replace("HOLE", hole)
        .replace("THREAD", thread)
        .replace("OPS", ops)
}

#[test]
fn a_printed_screw_is_seated_on_its_hole() {
    let d = accepted(&screw_src("6mm, 1mm, 8mm", "6mm, 1mm, 5mm", "hole, thread"));
    let g = build_graph(&d);
    let s = solve(&d, &g);
    let p = s.placement(1).expect("the screw is placed");
    // Turned to point down into the hole, its thread start on the block top at (10, 10, 12).
    assert!(
        (p.trans[0] - 10.0).abs() < 1e-9
            && (p.trans[1] - 10.0).abs() < 1e-9
            && (p.trans[2] - 12.0).abs() < 1e-9
    );
    assert!((p.z_axis()[2] + 1.0).abs() < 1e-9);
    assert_eq!(d.screws.len(), 1);
    assert!((d.screws[0].engaged - 5.0).abs() < 1e-12);
    // Either operand order.
    accepted(&screw_src("6mm, 1mm, 8mm", "6mm, 1mm, 5mm", "thread, hole"));
}

// Value: protects=a printed screw's three-turn requirement and its engaged length (the
// mounting instructions' turns, the rigid screw the assembly takes it for) are bounded by
// the material the hole part has along the thread; fails_when=the engaged length is
// `min(thread length, cutter depth)` alone, so a 6 mm cutter through a 2 mm plate claims six
// turns and passes; why_new=every screw test cut its hole into a block deeper than the
// thread; seam=a hole part the IR bound cannot trace (a sweep, an import) keeps
// `min(length, depth)`; no_claim=material removed inside the traced extent (a slot cut
// through the thread) is not seen
#[test]
fn a_printed_screw_engages_only_the_material_its_hole_part_has() {
    let plate = |thick: f64| {
        screw_src("6mm, 1mm, 6mm", "6mm, 1mm, 6mm", "hole, thread").replace(
            "box(20mm, 20mm, 12mm)",
            &format!(
                "move(box(20mm, 20mm, {thick}mm), 0mm, 0mm, {}mm)",
                12.0 - thick
            ),
        )
    };
    let r = compile(&plate(2.0));
    let e: Vec<&datum_core::diag::Diagnostic> = r
        .diagnostics
        .iter()
        .filter(|d| d.code.as_deref() == Some("E0772"))
        .collect();
    assert_eq!(e.len(), 1, "{:?}", r.diagnostics);
    assert!(
        e[0].message
            .contains("only 2mm of thread engage (2 turns of M6 x 1)")
            && e[0].message.contains("holds at most 2mm of material"),
        "{}",
        e[0].message
    );
    // A 4 mm plate: four of the six turns engage.
    let d = accepted(&plate(4.0));
    assert!(
        (d.screws[0].engaged - 4.0).abs() < 1e-9,
        "{}",
        d.screws[0].engaged
    );
    // A part deeper than the thread: the thread length.
    let d = accepted(&screw_src("6mm, 1mm, 8mm", "6mm, 1mm, 5mm", "hole, thread"));
    assert!((d.screws[0].engaged - 5.0).abs() < 1e-12);
}

#[test]
fn screw_errors() {
    assert!(
        codes(&screw_src("6mm, 1mm, 8mm", "6mm, 1mm, 5mm", "hole, hole"))
            .contains(&"E0770".to_string())
    );
    assert!(codes(&screw_src(
        "6mm, 1mm, 8mm",
        "6mm, 1mm, 5mm",
        "block, thread"
    ))
    .contains(&"E0770".to_string()));
    assert!(codes(&screw_src(
        "8mm, 1.25mm, 8mm",
        "6mm, 1mm, 5mm",
        "hole, thread"
    ))
    .contains(&"E0771".to_string()));
    assert!(
        codes(&screw_src("6mm, 1mm, 2mm", "6mm, 1mm, 5mm", "hole, thread"))
            .contains(&"E0772".to_string())
    );
}

#[test]
fn a_rest_must_face_up_and_attach_needs_a_reference() {
    let base = r#"
struct S { d: Length }
fn main() {
    process fdm;
    let table = box(50mm, 50mm, 5mm);
    let cup = move(cylinder(10mm, 10mm, datum_z()), 0mm, 0mm, 0mm);
    rest(provide(table.top, S { d: 1mm }, SUPPORT), provide(cup.foot, S { d: 1mm }, cylinder(1mm, 0.2mm, datum_z())));
    ATTACH
    let demo = assembly(table, cup, NOTE);
    emit demo;
}
"#;
    let up = base
        .replace("SUPPORT", "move(cylinder(1mm, 0.2mm, datum_z()), 25mm, 25mm, 5mm)")
        .replace("ATTACH", "let note = reference(box(1mm, 1mm, 1mm)); attach(provide(cup.tag, S { d: 1mm }, cylinder(1mm, 0.2mm, datum_z())), provide(note.at, S { d: 1mm }, cylinder(1mm, 0.2mm, datum_z())));")
        .replace("NOTE", "note");
    accepted(&up);
    let side = up.replace(
        "move(cylinder(1mm, 0.2mm, datum_z()), 25mm, 25mm, 5mm)",
        "move(rotate(cylinder(1mm, 0.2mm, datum_z()), 1, 0, 0, 90deg), 25mm, 0mm, 2mm)",
    );
    assert!(codes(&side).contains(&"E0775".to_string()));
    let made = base
        .replace("SUPPORT", "move(cylinder(1mm, 0.2mm, datum_z()), 25mm, 25mm, 5mm)")
        .replace("ATTACH", "let note = box(1mm, 1mm, 1mm); attach(provide(cup.tag, S { d: 1mm }, cylinder(1mm, 0.2mm, datum_z())), provide(note.at, S { d: 1mm }, cylinder(1mm, 0.2mm, datum_z())));")
        .replace("NOTE", "note");
    assert!(codes(&made).contains(&"E0782".to_string()));
}

#[test]
fn repeated_located_interfaces_on_one_face() {
    let src = r#"
struct S { d: Length }
fn post() -> Solid { return cylinder(4mm, 10mm, datum_z()); }
fn main() {
    process fdm;
    let plate = box(60mm, 10mm, 3mm);
    let posts = [post() for i in 0..3];
    for i in 0..3 {
        let seat = provide(plate.seat, S { d: 1mm }, move(cylinder(1mm, 0.2mm, datum_z()), 10mm + i * 20mm, 5mm, 3mm));
        rest(seat, provide(posts[i].foot, S { d: 1mm }, cylinder(1mm, 0.2mm, datum_z())));
    }
    let demo = assembly(plate, ..posts);
    emit demo;
}
"#;
    let d = accepted(src);
    let s = solve(&d, &build_graph(&d));
    for i in 0..3 {
        let p = s.placement(i + 1).expect("placed");
        assert!(
            (p.trans[0] - (10.0 + 20.0 * i as f64)).abs() < 1e-9 && (p.trans[2] - 3.0).abs() < 1e-9
        );
    }
    // Naming the face that carries three interfaces is ambiguous.
    let ambiguous = src.replace("rest(seat,", "rest(plate.seat,");
    assert!(codes(&ambiguous).contains(&"E0332".to_string()));
}

#[test]
fn a_slide_pose_moves_the_carriage() {
    let src = r#"
struct S { d: Length }
fn main() {
    process fdm;
    let rod = cylinder(10mm, 80mm, datum_z());
    let sleeve = cut(cylinder(20mm, 10mm, datum_z()), cylinder(10.8mm, 30mm, datum_z()));
    let g = provide(rod.guide, S { d: 10mm }, fuse(cylinder(10mm, 0.2mm, datum_z()), cylinder(10mm, 80mm, datum_z())));
    let c = provide(sleeve.bore, S { d: 10.8mm }, cylinder(10.8mm, 10mm, datum_z()));
    slide(g, c, 0mm, 60mm, 25mm);
    let demo = assembly(rod, sleeve);
    emit demo;
}
"#;
    let d = accepted(src);
    let s = solve(&d, &build_graph(&d));
    assert!((s.placement(1).unwrap().trans[2] - 25.0).abs() < 1e-9);
}

#[test]
fn turn_envelope_and_core_of_a_hex_screw() {
    let d = accepted(&screw_src("6mm, 1mm, 8mm", "6mm, 1mm, 5mm", "hole, thread"));
    let g = build_graph(&d);
    let bolt = g.parts[1].shape;
    let id = datum_core::assembly::Transform::IDENTITY;
    let env = datum_core::mechanism::turn_envelope_bands(&d, bolt, &id).expect("traceable");
    let r_max = env.iter().map(|b| b.r).fold(0.0, f64::max);
    // The hex head's corner circle: 10 / cos 30° / 2.
    assert!(
        (r_max - 10.0 / 30f64.to_radians().cos() / 2.0).abs() < 1e-9,
        "{r_max}"
    );
    let (keep, _) = datum_core::mechanism::turn_core_bands(&d, bolt, &id);
    let r_core = keep.iter().map(|b| b.r).fold(0.0, f64::max);
    // Its core keeps the inscribed circle: half the width across flats.
    assert!((r_core - 5.0).abs() < 1e-9, "{r_core}");
}

/// Whether the point at radius `r`, height `z` of the turn frame lies in the turn core
/// (`keep` minus `remove`).
fn in_core(
    keep: &[datum_core::mechanism::EnvelopeBand],
    remove: &[datum_core::mechanism::EnvelopeBand],
    r: f64,
    z: f64,
) -> bool {
    let inside = |b: &datum_core::mechanism::EnvelopeBand| b.z0 <= z && z <= b.z1 && r <= b.r;
    keep.iter().any(inside) && !remove.iter().any(inside)
}

// Value: protects=the turn core (the retention view's SUBSET) keeps nothing of a cut whose tool
// cannot be bounded, and still keeps the sibling features; fails_when=the cut's base is traced
// although its tool could remove anything, so the full shoulder survives in the subset and a
// retention proof can pass on material the part may not have; why_new=only a traceable hex
// screw was tested; seam=none; no_claim=the kernel build of the core (build_bands)
#[test]
fn an_unboundable_cut_keeps_no_turn_core() {
    let shoulder = "let shoulder = move(cylinder(7mm, 4.2mm, datum_z()), 0mm, 0mm, -4.2mm);";
    for tool in [
        "mirror(move(cylinder(1mm, 10mm, datum_z()), 3.5mm, 0mm, -6mm), 1, 0, 0)",
        "move(circular_pattern(cylinder(1mm, 10mm, datum_z()), 6, 3.5mm, datum_z()), 0mm, 0mm, -6mm)",
    ] {
        let src = screw_src("6mm, 1mm, 8mm", "6mm, 1mm, 5mm", "hole, thread").replace(
            shoulder,
            &format!("let shoulder = cut(move(cylinder(7mm, 4.2mm, datum_z()), 0mm, 0mm, -4.2mm), {tool});"),
        );
        let d = accepted(&src);
        let g = build_graph(&d);
        let id = datum_core::assembly::Transform::IDENTITY;
        let (keep, remove) = datum_core::mechanism::turn_core_bands(&d, g.parts[1].shape, &id);
        // Nothing of the knurled shoulder (z −4.2 .. 0) is kept.
        assert!(
            keep.iter().all(|b| b.z1 <= -4.2 + 1e-9 || b.z0 >= -1e-9),
            "{tool}: the shoulder is not in the core: {keep:?}"
        );
        // The hex head (its inscribed circle) and the thread core stay.
        assert!(in_core(&keep, &remove, 4.9, -6.0), "{tool}: the head stays: {keep:?}");
        assert!(in_core(&keep, &remove, 2.0, 2.5), "{tool}: the thread core stays: {keep:?}");
    }
}

// Value: protects=a `bore_hole` removes its coaxial bore from the turn core; fails_when=the
// bore's axis datum is taken for a cutter (or the bore ignored), so the subset keeps the bore's
// material and a retention proof can pass on a stop inside the hole; why_new=no bored screwed
// part was traced; seam=none; no_claim=the kernel build of the core (build_bands)
#[test]
fn a_bored_screw_head_keeps_its_bore_out_of_the_turn_core() {
    let src = screw_src("6mm, 1mm, 8mm", "6mm, 1mm, 5mm", "hole, thread").replace(
        "move(extrude(regular_profile(6, 10mm), 4mm, datum_z()), 0mm, 0mm, -8.2mm)",
        "move(bore_hole(cylinder(10mm, 4mm, datum_z()), 3mm, datum_z()), 0mm, 0mm, -8.2mm)",
    );
    let d = accepted(&src);
    let g = build_graph(&d);
    let id = datum_core::assembly::Transform::IDENTITY;
    let (keep, remove) = datum_core::mechanism::turn_core_bands(&d, g.parts[1].shape, &id);
    // The head (z −8.2 .. −4.2): its wall stays, its Ø3 bore does not.
    assert!(
        in_core(&keep, &remove, 3.0, -6.0),
        "the head's wall: {keep:?} − {remove:?}"
    );
    for z in [-8.1, -6.0, -4.3] {
        assert!(
            !in_core(&keep, &remove, 1.4, z),
            "the bore at z {z}: {keep:?} − {remove:?}"
        );
    }
}

// Value: protects=raised letters count with the box of their ink, wherever they stand, in the turn
// envelope of a screwed part and in the length its thread engages; fails_when=a text is left out (letters
// that hit something as the screw turns pass), is not traced, or its box is about another point or has
// another height; why_new=no other test of either has a text; seam=none; no_claim=a tighter outline than
// the box
#[test]
fn a_text_counts_with_the_box_of_its_letters() {
    let text = "extrude(text_profile(\"MM\", 3mm, stroke: 0.5mm), 1mm, datum_z())";
    // The ink of an M is as high as the letter, and the profile is centred.
    let block = "move(box(text_width(\"MM\", 3mm, stroke: 0.5mm), 3mm, 1mm), \
                 -text_width(\"MM\", 3mm, stroke: 0.5mm) / 2, -1.5mm, 0mm)";
    // Leaning on the shank, below the head's rim.
    let bands = |mark: &str| {
        let src = screw_src("6mm, 1mm, 8mm", "6mm, 1mm, 5mm", "hole, thread").replace(
            "let bolt = fuse(",
            &format!("let bolt = fuse(move(rotate({mark}, 1, 2, 3, 40deg), 7mm, 1mm, -6mm), "),
        );
        let d = accepted(&src);
        let g = build_graph(&d);
        let id = datum_core::assembly::Transform::IDENTITY;
        datum_core::mechanism::turn_envelope_bands(&d, g.parts[1].shape, &id).expect("traceable")
    };
    let [of_text, of_block, without] = [
        bands(text),
        bands(block),
        bands("cylinder(0.1mm, 0.1mm, datum_z())"),
    ];
    assert_eq!(of_text.len(), of_block.len());
    for (a, b) in of_text.iter().zip(&of_block) {
        for (a, b) in [(a.z0, b.z0), (a.z1, b.z1), (a.r, b.r), (a.r_in, b.r_in)] {
            assert!((a - b).abs() < 1e-9, "{of_text:?}\n{of_block:?}");
        }
    }
    let widest = |bands: &[datum_core::mechanism::EnvelopeBand]| {
        bands.iter().map(|b| b.r).fold(0.0, f64::max)
    };
    assert!(widest(&of_text) > widest(&without) + 1.0, "{of_text:?}");

    // A plate of 2.5 mm with the letters standing on it, 3 mm high, their depth along the plate.
    let engaged = |mark: &str| {
        let src = screw_src("6mm, 1mm, 6mm", "6mm, 1mm, 6mm", "hole, thread").replace(
            "box(20mm, 20mm, 12mm)",
            &format!(
                "fuse(move(box(20mm, 20mm, 2.5mm), 0mm, 0mm, 6.5mm), \
                 move(rotate({mark}, 1, 0, 0, 90deg), 10mm, 10mm, 10.5mm))"
            ),
        );
        accepted(&src).screws[0].engaged
    };
    for mark in [text, block] {
        let mm = engaged(mark);
        assert!((mm - 5.5).abs() < 1e-9, "{mark}: {mm} mm engaged");
    }
}

// Generated by the ship-workflow test coverage audit.
// Value: protects=a screwed part with geometry the tracer cannot bound is refused (Err with a
// reason, the W0771 source), never an Ok envelope; fails_when=an unknown shape kind is skipped
// or traced as empty bands, so the turn check silently passes; why_new=only the traceable hex
// screw is tested; seam=none; no_claim=the W0771 warning text and the kernel substitution in
// geom.rs (kernel-free, IR trace only)
#[test]
fn an_untraceable_screwed_part_has_no_turn_envelope() {
    let src = screw_src("6mm, 1mm, 8mm", "6mm, 1mm, 5mm", "hole, thread").replace(
        "let bolt = fuse(move(extrude",
        "let bolt = fuse(mirror(cylinder(7mm, 1mm, datum_z()), 0, 0, 1), move(extrude",
    );
    let d = accepted(&src);
    let g = build_graph(&d);
    let bolt = g.parts[1].shape;
    let id = datum_core::assembly::Transform::IDENTITY;
    let why = datum_core::mechanism::turn_envelope_bands(&d, bolt, &id)
        .expect_err("a mirror cannot be bounded");
    assert!(why.contains("mirror"), "the reason names the shape: {why}");
}

// Generated by the ship-workflow test coverage audit.
// Value: protects=the words of a mounting step's direction (axis, face diagonal, else numeric);
// fails_when=the diagonal or tolerance branch is dropped or a sign flips, so instructions name
// the wrong way in; why_new=only one diagonal (+X -Y) is seen, via a slow CLI test;
// seam=none; no_claim=that the insertion search records these directions (pure function)
#[test]
fn mounting_directions_are_named_in_words() {
    use datum_core::mounting::direction_words as w;
    let h = std::f64::consts::FRAC_1_SQRT_2;
    assert_eq!(w([0.0, 0.0, -1.0]), "down (−Z)");
    assert_eq!(w([0.0, 0.0, 1.0]), "up (+Z)");
    assert_eq!(w([-1.0, 0.0, 0.0]), "toward −X");
    assert_eq!(w([0.0, 1.0, 0.0]), "toward +Y");
    // Within tolerance of an axis is that axis.
    assert_eq!(w([1e-7, 0.0, -1.0]), "down (−Z)");
    assert_eq!(w([h, -h, 0.0]), "diagonally toward +X −Y");
    assert_eq!(w([0.0, h, -h]), "diagonally toward +Y −Z");
    // Not an axis nor a face diagonal: the vector itself.
    assert_eq!(w([0.6, 0.0, 0.8]), "along (0.600, 0.000, 0.800)");
    let s = 1.0 / 3f64.sqrt();
    assert_eq!(w([s, s, s]), "along (0.577, 0.577, 0.577)");
}

/// A bracket keyed in the square hole of a plate (the ground) by `panel_mount`, an M8 printed
/// stud up, and a printed hex nut (13 across flats, 7 high) screwed onto the stud. `TURNING` is
/// the screw's optional third argument (with its comma).
const NUT_ON_STUD: &str = r#"
struct Panel { d: Length, t: Length }
fn main() {
    process fdm;
    let z: Axis = datum_z();
    let plate = cut(box(40mm, 40mm, 2mm), move(box(8.4mm, 8.4mm, 4mm), 15.8mm, 15.8mm, -1mm));
    provide(plate.hole, Panel { d: 8.4mm, t: 2mm }, move(cylinder(2mm, 1mm, z), 20mm, 20mm, 2mm));
    let stud = move(printed_thread(8mm, 1.25mm, 10mm), 0mm, 0mm, 3mm);
    let bracket = fuse(cylinder(12mm, 3mm, z), move(box(8mm, 8mm, 2mm), -4mm, -4mm, -2mm), stud);
    provide(bracket.flange, Panel { d: 8.4mm, t: 2mm }, cylinder(12mm, 3mm, z));
    panel_mount(plate.hole, bracket.flange);
    let hole = printed_thread_hole(8mm, 1.25mm, 7mm);
    let nut = cut(extrude(regular_profile(6, 13mm), 7mm, z), hole);
    screw(hole, stud TURNING);
    emit assembly(plate, bracket, nut);
}
"#;

fn nut_on_stud(turning: &str) -> String {
    NUT_ON_STUD.replace(" TURNING", turning)
}

/// The `W0772` messages of `src`.
fn w0772(src: &str) -> Vec<String> {
    compile(src)
        .diagnostics
        .iter()
        .filter(|d| d.code.as_deref() == Some("W0772"))
        .map(|d| d.message.clone())
        .collect()
}

// Value: protects=the part the assembly views turn is the one `screw(…, turning(…))` declares —
// the thread's by default, the hole's for a nut on a stud, both when either may turn — with
// that side's own interface as the turn axis; fails_when=`screwed_members` picks the thread side
// whatever was declared (the bracket swept round its stud, the nut checked at one angle);
// why_new=the turning part was not declarable; seam=none; no_claim=the kernel envelopes (CLI
// tests)
#[test]
fn a_screw_turns_the_part_it_declares() {
    use datum_core::ir::ScrewTurning;
    for (turning, want, declared) in [
        ("", vec![1], None),
        (", turning(stud)", vec![1], Some(ScrewTurning::Thread)),
        (", turning(hole)", vec![2], Some(ScrewTurning::Hole)),
        (
            ", turning(hole, stud)",
            vec![1, 2],
            Some(ScrewTurning::Both),
        ),
        (
            ", turning(stud, hole)",
            vec![1, 2],
            Some(ScrewTurning::Both),
        ),
    ] {
        // The operands in either order: `turning` matches the traced roles, not positions.
        let reversed = nut_on_stud(turning).replace("screw(hole, stud", "screw(stud, hole");
        let d = accepted(&reversed);
        assert_eq!(d.screws[0].turning, declared, "reversed {turning}");
        let g = build_graph(&d);
        let members: Vec<usize> = datum_core::mechanism::screwed_members(&d, &g)
            .iter()
            .map(|t| t.0)
            .collect();
        assert_eq!(members, want, "reversed {turning}");
        let d = accepted(&nut_on_stud(turning));
        assert_eq!(d.screws[0].turning, declared, "{turning}");
        let g = build_graph(&d);
        let turned = datum_core::mechanism::screwed_members(&d, &g);
        let members: Vec<usize> = turned.iter().map(|t| t.0).collect();
        assert_eq!(members, want, "{turning}");
        for (m, iface, ci) in turned {
            // The bracket turns about its thread, the nut about its hole.
            let conn = &d.connectors[ci];
            assert_eq!(iface, if m == 2 { conn.a } else { conn.b }, "{turning}");
        }
    }
}

// Value: protects=a turning nut's envelope keeps its threaded bore empty (the cutter holds it
// at every angle), so the stud inside it is no collision, while an off-axis hole empties
// nothing; fails_when=the envelope of a cut is its base alone (the nut's band solid: the swept
// nut fills its own bore and "collides" with the stud core), or any hole is emptied off its
// axis; why_new=only thread-side parts were ever turned; seam=none; no_claim=the kernel build of
// the annulus (build_bands, CLI tests)
#[test]
fn a_turning_nut_keeps_its_threaded_bore_empty() {
    let d = accepted(&nut_on_stud(", turning(hole)"));
    let g = build_graph(&d);
    let nut = g.parts[2].shape;
    let id = datum_core::assembly::Transform::IDENTITY;
    let env = datum_core::mechanism::turn_envelope_bands(&d, nut, &id).expect("traceable");
    let corner = 6.5 / 30f64.to_radians().cos();
    let bore =
        datum_core::printed_thread::radii(datum_core::printed_thread::Kind::Hole, 8.0, 1.25).bottom;
    assert_eq!(env.len(), 1, "{env:?}");
    let b = env[0];
    assert!(
        (b.z0 - 0.0).abs() < 1e-9 && (b.z1 - 7.0).abs() < 1e-9,
        "{b:?}"
    );
    assert!((b.r - corner).abs() < 1e-9, "out to the hex corners: {b:?}");
    // The bore, shrunk by the 1e-4 mm on-axis margin.
    assert!(
        (b.r_in - (bore - 1e-4)).abs() < 1e-9,
        "empty inside the minor bore {bore}: {b:?}"
    );
    // About an axis 1 mm off the hole, the hole is no bore of the turn: the band is solid.
    let off = datum_core::assembly::Transform::translation(1.0, 0.0, 0.0);
    let env = datum_core::mechanism::turn_envelope_bands(&d, nut, &off).expect("traceable");
    assert!(env.iter().all(|b| b.r_in == 0.0), "{env:?}");
}

// Value: protects=only the length the thread hole holds is kept empty — a nut taller than its
// hole stays solid above it, and a fillet above the cut shrinks the empty bore by its radius
// (it may fill a corner next to the bore) while growing the band; fails_when=`empty_bore`
// empties the whole band, drops its solid ends, or the fillet growth is ignored or has its
// sign flipped (the envelope smaller than the nut: a missed collision); why_new=the only nut
// test's band matched the bore exactly; seam=none; no_claim=the kernel annulus (CLI tests)
#[test]
fn a_turning_nut_keeps_only_its_threaded_length_empty() {
    let id = datum_core::assembly::Transform::IDENTITY;
    let bore = datum_core::printed_thread::radii(datum_core::printed_thread::Kind::Hole, 8.0, 1.25)
        .bottom
        - 1e-4;
    let bands = |src: String| {
        let d = accepted(&src);
        let g = build_graph(&d);
        datum_core::mechanism::turn_envelope_bands(&d, g.parts[2].shape, &id).expect("traceable")
    };
    let near = |a: f64, b: f64| (a - b).abs() < 1e-9;
    // A 10 mm nut on its 7 mm hole: hollow along the hole, solid above it.
    let tall = nut_on_stud(", turning(hole)").replace(
        "regular_profile(6, 13mm), 7mm, z)",
        "regular_profile(6, 13mm), 10mm, z)",
    );
    let env = bands(tall);
    assert_eq!(env.len(), 2, "{env:?}");
    assert!(
        near(env[0].z0, 0.0) && near(env[0].z1, 7.0) && near(env[0].r_in, bore),
        "{env:?}"
    );
    assert!(
        near(env[1].z0, 7.0) && near(env[1].z1, 10.0) && env[1].r_in == 0.0,
        "{env:?}"
    );
    assert!(
        near(env[0].r, env[1].r),
        "both out to the hex corners: {env:?}"
    );
    // A 0.5 mm fillet over the nut: the band grows by 0.5 at both ends, the bore shrinks by it.
    let filleted = nut_on_stud(", turning(hole)").replace(
        "let nut = cut(extrude(regular_profile(6, 13mm), 7mm, z), hole);",
        "let nut = fillet(cut(extrude(regular_profile(6, 13mm), 7mm, z), hole), 0.5mm);",
    );
    let env = bands(filleted);
    assert_eq!(env.len(), 3, "{env:?}");
    assert!(
        near(env[0].z0, -0.5) && near(env[0].z1, 0.5) && env[0].r_in == 0.0,
        "{env:?}"
    );
    assert!(
        near(env[1].z0, 0.5) && near(env[1].z1, 6.5) && near(env[1].r_in, bore - 0.5),
        "{env:?}"
    );
    assert!(
        near(env[2].z0, 6.5) && near(env[2].z1, 7.5) && env[2].r_in == 0.0,
        "{env:?}"
    );
}

// Value: protects=W0772 points at `turning(hole)` exactly when the default turns a part that is
// held (the ground, or fixed to it by a six-DOF connector) while the hole's part is free, and
// never once the turning part is declared; fails_when=the hint is missing for the keyed bracket
// (the false collisions arrive unexplained), or fires on an ordinary screw into a block / after
// a declaration; why_new=W0772 is new; seam=a part held only through a chain the six-DOF rule
// does not see (two bolts) gets no hint; no_claim=which part really turns (only a hint)
#[test]
fn w0772_hints_a_nut_on_a_held_stud() {
    let w = w0772(&nut_on_stud(""));
    assert_eq!(w.len(), 1, "{w:?}");
    assert!(
        w[0].contains("`bracket` is fixed to the ground part (by its panel mount)")
            && w[0].contains("the hole's part `nut` is not held against turning")
            && w[0].contains("`screw(hole, thread, turning(hole))`"),
        "{}",
        w[0]
    );
    for t in [
        ", turning(stud)",
        ", turning(hole)",
        ", turning(hole, stud)",
    ] {
        assert!(w0772(&nut_on_stud(t)).is_empty(), "{t}");
    }
    // The stud's part IS the ground.
    let ground = nut_on_stud("")
        .replace("    panel_mount(plate.hole, bracket.flange);\n", "")
        .replace(
            "emit assembly(plate, bracket, nut);",
            "emit assembly(bracket, nut);",
        );
    let w = w0772(&ground);
    assert_eq!(w.len(), 1, "{w:?}");
    assert!(w[0].contains("`bracket` is the ground part"), "{}", w[0]);
    // A bolt screwed into the ground block: the hole's part is held — no hint.
    assert!(w0772(&screw_src("6mm, 1mm, 8mm", "6mm, 1mm, 5mm", "hole, thread")).is_empty());
    // The mirror case: `turning(hole)` on that held block never sweeps the free bolt.
    let w = w0772(&screw_src(
        "6mm, 1mm, 8mm",
        "6mm, 1mm, 5mm",
        "hole, thread, turning(hole)",
    ));
    assert_eq!(w.len(), 1, "{w:?}");
    assert!(
        w[0].contains("turns the hole's part") && w[0].contains("drop `turning(hole)`"),
        "{}",
        w[0]
    );
    assert!(w0772(&screw_src(
        "6mm, 1mm, 8mm",
        "6mm, 1mm, 5mm",
        "hole, thread, turning(hole, thread)"
    ))
    .is_empty());
}

// Value: protects=`turning(…)` accepts only the screw's own operands, each once, and only as
// `screw`'s third argument; a user `fn turning` still wins (it came after user programs);
// fails_when=a part, a repeated operand or a stray value is silently read as some default;
// why_new=`turning` is new; seam=none; no_claim=the messages' wording
#[test]
fn turning_names_the_screws_own_operands() {
    for third in [
        ", turning(nut)",
        ", turning(hole, hole)",
        ", turning()",
        ", turning(hole, stud, hole)",
        ", 5mm",
    ] {
        let c = codes(&nut_on_stud(third));
        assert!(c.contains(&"E0770".to_string()), "{third}: {c:?}");
    }
    let own = r#"
fn turning(x: Length) -> Length { return 2 * x; }
fn main() {
    process fdm;
    emit cylinder(turning(5mm), 3mm, datum_z());
}
"#;
    accepted(own);
}
