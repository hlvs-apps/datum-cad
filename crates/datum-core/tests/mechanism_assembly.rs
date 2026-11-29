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
    assert!(errors.is_empty(), "expected the design to compile: {errors:?}");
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
        assert!((ang - 110.0).abs() < 1e-6, "crank at 90° + 20°, found {ang}");
    }
    let c = s.placement(3).expect("coupler placed");
    assert!(c.rot_is_identity_within(1e-9), "the coupler stays level");
    let tip = [-30.0 * 20f64.to_radians().sin(), 30.0 * 20f64.to_radians().cos()];
    assert!((c.trans[0] - tip[0]).abs() < 1e-6 && (c.trans[1] - tip[1]).abs() < 1e-6, "{:?}", c.trans);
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
    let c = codes(&fourbar(", -30deg, 60deg, 20deg", ", -10deg, 10deg", "40mm"));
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
    assert!(want[0][0].abs() > 0.1, "the cut joint's `at` turns the cranks: {want:?}");
    let f = accepted(&free);
    let got = datum_core::mechanism::solve_pose(&f, &build_graph(&f), &[(3, 0, 15f64.to_radians())]);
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
    for p1 in [", 10deg, -10deg", ", -10deg, 10deg, 30deg", ", 10deg, 20deg", ", -200deg, 200deg"] {
        let c = codes(&fourbar(p1, "", "40mm"));
        assert!(c.contains(&"E0773".to_string()), "{p1}: {c:?}");
    }
}

#[test]
fn a_bore_not_larger_than_its_pin_is_e0774_and_tight_play_is_w0770() {
    let tight = fourbar("", "", "40mm").replacen("provide(k1.bore, Pin { d: 6.4mm }", "provide(k1.bore, Pin { d: 6mm }", 1);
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
    SCREW.replace("HOLE", hole).replace("THREAD", thread).replace("OPS", ops)
}

#[test]
fn a_printed_screw_is_seated_on_its_hole() {
    let d = accepted(&screw_src("6mm, 1mm, 8mm", "6mm, 1mm, 5mm", "hole, thread"));
    let g = build_graph(&d);
    let s = solve(&d, &g);
    let p = s.placement(1).expect("the screw is placed");
    // Turned to point down into the hole, its thread start on the block top at (10, 10, 12).
    assert!((p.trans[0] - 10.0).abs() < 1e-9 && (p.trans[1] - 10.0).abs() < 1e-9 && (p.trans[2] - 12.0).abs() < 1e-9);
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
            &format!("move(box(20mm, 20mm, {thick}mm), 0mm, 0mm, {}mm)", 12.0 - thick),
        )
    };
    let r = compile(&plate(2.0));
    let e: Vec<&datum_core::diag::Diagnostic> =
        r.diagnostics.iter().filter(|d| d.code.as_deref() == Some("E0772")).collect();
    assert_eq!(e.len(), 1, "{:?}", r.diagnostics);
    assert!(
        e[0].message.contains("only 2mm of thread engage (2 turns of M6 x 1)")
            && e[0].message.contains("holds at most 2mm of material"),
        "{}",
        e[0].message
    );
    // A 4 mm plate: four of the six turns engage.
    let d = accepted(&plate(4.0));
    assert!((d.screws[0].engaged - 4.0).abs() < 1e-9, "{}", d.screws[0].engaged);
    // A part deeper than the thread: the thread length.
    let d = accepted(&screw_src("6mm, 1mm, 8mm", "6mm, 1mm, 5mm", "hole, thread"));
    assert!((d.screws[0].engaged - 5.0).abs() < 1e-12);
}

#[test]
fn screw_errors() {
    assert!(codes(&screw_src("6mm, 1mm, 8mm", "6mm, 1mm, 5mm", "hole, hole")).contains(&"E0770".to_string()));
    assert!(codes(&screw_src("6mm, 1mm, 8mm", "6mm, 1mm, 5mm", "block, thread")).contains(&"E0770".to_string()));
    assert!(codes(&screw_src("8mm, 1.25mm, 8mm", "6mm, 1mm, 5mm", "hole, thread")).contains(&"E0771".to_string()));
    assert!(codes(&screw_src("6mm, 1mm, 2mm", "6mm, 1mm, 5mm", "hole, thread")).contains(&"E0772".to_string()));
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
        assert!((p.trans[0] - (10.0 + 20.0 * i as f64)).abs() < 1e-9 && (p.trans[2] - 3.0).abs() < 1e-9);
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
    assert!((r_max - 10.0 / 30f64.to_radians().cos() / 2.0).abs() < 1e-9, "{r_max}");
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
    assert!(in_core(&keep, &remove, 3.0, -6.0), "the head's wall: {keep:?} − {remove:?}");
    for z in [-8.1, -6.0, -4.3] {
        assert!(!in_core(&keep, &remove, 1.4, z), "the bore at z {z}: {keep:?} − {remove:?}");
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
