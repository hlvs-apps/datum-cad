//! A boolean never returns a solid that contradicts its operands.
//!
//! `fuse` of two lofts that overlap by 0.2 mm end to end returned one of the two, or nothing,
//! and reported success. Where the lofts overlap, the end edge of a twisted wall of one lies
//! in a flat wall of the other. The two walls meet in that edge and in a second line that
//! branches off from it, and OCCT's surface intersection loses the branch. Two things keep
//! that from happening again, and both are tested here:
//!
//! * the shim draws the branch into the twisted wall before the boolean, so the result is the
//!   right solid;
//! * every boolean is compared with its operands, so a wrong solid is `E0417` at the
//!   expression that asked for it. The tests switch the drawing off to get the kernel's own
//!   wrong results.
//!
//! The comparison is only as good as the volumes it compares: OCCT's own were off by up to
//! 300 mm^3 on a BANKED RAIL, a sweep along a point path that rolls about it, so a right solid was
//! `E0417`. The rails at the end of this file measure the volumes, the check, and the wrong
//! solids OCCT really makes of one.

use std::path::Path;

use datum_core::geom::{
    lower, BooleanOp, BrepCurve, BrepSurface, GeometryBackend, GeometryResult, Handle,
};
use datum_core::inspect::Survey;
use datum_core::pipeline::compile;
use datum_occt::OcctBackend;

/// A 20 x 20 bar standing on z = 0, and a 40 mm loft on it that starts with the bar's own
/// section at z = 30 and turns by `ROLL`. The bar reaches `lap` into the loft.
const BAR: &str = "fn bar(lap: Length) -> Solid { return move(box(20mm, 20mm, 30mm + lap), -10mm, -10mm, 0mm); }
fn twist(roll: Angle) -> Solid {
    let s = polygon_profile([(-10mm, -10mm), (10mm, -10mm), (10mm, 10mm), (-10mm, 10mm)]);
    return loft_sections([(s, (0mm, 0mm, 30mm), (0deg, 0deg, 0deg)), (s, (0mm, 0mm, 70mm), (0deg, 0deg, roll))]);
}
";

/// The two pieces of the lane this was found on: a straight loft (a six-sided trough that
/// rises by 24.6 deg) and the first piece of a bend, which starts with nearly the same section
/// `lap` before the straight one ends. All walls are B-spline patches, the flat ones too.
const LANE: &str = "fn section(zf: Length, fi: Length, fo: Length) -> Profile {
    let zb = zf + 31.2mm * tan(9deg);
    let uo = 17.6mm + 16mm * tan(9deg);
    return polygon_profile([(-15.6mm, zb), (15.6mm, zf), (uo, zf + 16mm), (uo + fo, zf + 50mm),
        (-18.6mm - fi, zf + 50mm), (-18.6mm, zb + 14.5mm)]);
}
fn straight(lap: Length) -> Solid {
    return loft_sections([
        (section(49.15671mm, 1.67413mm, 2.97462mm), (0mm, 20mm, 0mm), (90deg, 0deg, 0deg)),
        (section(49.15671mm + (21mm + lap) * tan(24.6deg), 1.67413mm, 2.97462mm), (0mm, 41mm + lap, 0mm), (90deg, 0deg, 0deg))]);
}
fn bend() -> Solid {
    let turn = 16deg / 3;
    let zs = 49.15671mm + 21mm * tan(24.6deg);
    return loft_sections([
        (section(zs, 1mm, 1mm), (0mm, 41mm, 0mm), (90deg, 0deg, 0deg)),
        (section(zs + 14.8934mm * tan(24.6deg), 2.375mm, 2.375mm), (-160mm + 160mm * cos(turn), 41mm + 160mm * sin(turn), 0mm), (90deg, 0deg, turn))]);
}
";

/// The kernel's own booleans while this lives: without the lines the shim draws first.
struct KernelAlone;

impl KernelAlone {
    fn new() -> Self {
        datum_occt::imprint_boolean_crossings(false);
        KernelAlone
    }
}

impl Drop for KernelAlone {
    fn drop(&mut self) {
        datum_occt::imprint_boolean_crossings(true);
    }
}

fn source(functions: &str, expr: &str) -> String {
    format!(
        "fn main() {{ process fdm; emit part(); }}\n{functions}fn part() -> Solid {{ return {expr}; }}\n"
    )
}

fn backend() -> OcctBackend {
    let mut b = OcctBackend::new();
    // Measure the kernel, not a disk-cache hit.
    b.set_geom_cache_dir(None);
    b
}

fn build(b: &mut OcctBackend, functions: &str, expr: &str) -> Handle {
    let design = compile(&source(functions, expr));
    assert!(design.accepted(), "{expr}: {:?}", design.diagnostics);
    lower(design.design.as_ref().expect("a design"), b).unwrap_or_else(|e| panic!("{expr}: {e:?}"))
}

/// The volume of the one valid solid `expr` builds.
fn volume_of(functions: &str, expr: &str) -> f64 {
    let mut b = backend();
    let h = build(&mut b, functions, expr);
    assert!(
        b.valid_single_solid(h).expect("solid check"),
        "{expr}: one valid solid"
    );
    b.volume(h).expect("volume")
}

fn close(got: f64, want: f64, rel: f64, what: &str) {
    assert!(
        (got - want).abs() <= rel * want.abs(),
        "{what}: got {got}, want {want} (±{rel:.0e})"
    );
}

/// The volumes of the loft of `BAR` and of what the bar and the loft share, in closed form.
/// At the fraction t of its height the loft's section is the square scaled by
/// s = |(1-t) + t e^(i roll)| and turned by phi. It lies in the bar's square but for its four
/// corners, each a right triangle e beyond the side: e^2 / (2 sin phi cos phi).
fn twist_volumes(lap: f64, roll_deg: f64) -> (f64, f64) {
    let roll = roll_deg.to_radians();
    let shared_area = |t: f64| {
        let (x, y) = (1.0 - t + t * roll.cos(), t * roll.sin());
        let (s, phi) = (x.hypot(y), y.atan2(x));
        let corner = if t > 0.0 {
            let e = 10.0 * s * (phi.cos() + phi.sin()) - 10.0;
            2.0 * e * e / (phi.sin() * phi.cos())
        } else {
            0.0
        };
        400.0 * s * s - corner
    };
    let n = 2000;
    let dt = lap / 40.0 / n as f64;
    let shared = (0..n)
        .map(|i| {
            let t = i as f64 * dt;
            (shared_area(t) + 4.0 * shared_area(t + dt / 2.0) + shared_area(t + dt)) * dt / 6.0
        })
        .sum::<f64>()
        * 40.0;
    (16000.0 * (2.0 + roll.cos()) / 3.0, shared)
}

#[test]
fn a_fuse_of_a_bar_and_a_twisted_loft_keeps_both_over_every_overlap() {
    for roll in [3.0, 8.0, 20.0] {
        for lap in [0.05, 0.1, 0.2, 0.5, 1.0] {
            let (loft, shared) = twist_volumes(lap, roll);
            let want = 400.0 * (30.0 + lap) + loft - shared;
            let (bar, twist) = (format!("bar({lap}mm)"), format!("twist({roll}deg)"));
            for expr in [
                format!("fuse({bar}, {twist})"),
                format!("fuse({twist}, {bar})"),
            ] {
                close(volume_of(BAR, &expr), want, 1e-7, &expr);
            }
        }
    }
}

#[test]
fn cut_and_intersect_of_the_same_pair_are_right_too() {
    for lap in [0.05, 0.2, 1.0] {
        let (loft, shared) = twist_volumes(lap, 8.0);
        let (bar, twist) = (format!("bar({lap}mm)"), "twist(8deg)");
        for (expr, want) in [
            (format!("intersect({bar}, {twist})"), shared),
            (format!("intersect({twist}, {bar})"), shared),
            (
                format!("cut({bar}, {twist})"),
                400.0 * (30.0 + lap) - shared,
            ),
            (format!("cut({twist}, {bar})"), loft - shared),
        ] {
            let mut b = backend();
            let h = build(&mut b, BAR, &expr);
            close(b.volume(h).expect("volume"), want, 1e-6, &expr);
        }
        let mut b = backend();
        let (x, y) = (build(&mut b, BAR, &bar), build(&mut b, BAR, twist));
        close(
            b.common_volume(x, y).expect("common"),
            shared,
            1e-6,
            "common_volume",
        );
    }
}

#[test]
fn a_fuse_of_three_operands_keeps_every_one() {
    let lap = 0.2;
    let (loft, shared) = twist_volumes(lap, 8.0);
    // A 5 x 5 x 5 block that stands 2 mm out of the bar's side.
    let block = "move(box(5mm, 5mm, 5mm), -12mm, -2mm, 10mm)";
    let want = 400.0 * (30.0 + lap) + loft - shared + 50.0;
    for expr in [
        format!("fuse(bar({lap}mm), twist(8deg), {block})"),
        format!("fuse({block}, twist(8deg), bar({lap}mm))"),
        format!("fuse(fuse(bar({lap}mm), {block}), twist(8deg))"),
    ] {
        close(volume_of(BAR, &expr), want, 1e-7, &expr);
    }
}

#[test]
fn two_pieces_of_a_lane_that_overlap_end_to_end_weld_into_one() {
    for lap in [0.05, 0.1, 0.2, 0.5, 1.0] {
        let straight = format!("straight({lap}mm)");
        let mut b = backend();
        let (x, y) = (
            build(&mut b, LANE, &straight),
            build(&mut b, LANE, "bend()"),
        );
        let (vx, vy) = (b.volume(x).expect("straight"), b.volume(y).expect("bend"));
        let shared = b.common_volume(x, y).expect("common");
        // The shared slab is the trough's section (about 1820 mm^2) times the overlap.
        close(shared, 1820.0 * lap, 2e-3, "the shared slab");
        for expr in [
            format!("fuse({straight}, bend())"),
            format!("fuse(bend(), {straight})"),
        ] {
            close(volume_of(LANE, &expr), vx + vy - shared, 1e-7, &expr);
        }
    }
}

/// The kernel alone loses the branch on every one of these pairs. Whatever it makes of them,
/// the check lets only the right volume through.
// (Not with the Rust kernel: nothing there draws lines into the operands, so nothing can be switched off to get
// a wrong solid.)
#[cfg(not(feature = "rust-kernel"))]
#[test]
fn a_wrong_solid_from_the_kernel_is_an_error_and_never_a_result() {
    type Boolean = fn(&mut OcctBackend, Handle, Handle) -> GeometryResult<Handle>;
    let ops: [(&str, Boolean); 3] = [
        ("fuse", |b, x, y| b.fuse(x, y)),
        ("cut", |b, x, y| b.cut(x, y)),
        ("intersect", |b, x, y| b.intersect(x, y)),
    ];
    let mut caught = 0;
    for (functions, first, second) in [
        (BAR, "bar(@mm)", "twist(8deg)"),
        (BAR, "bar(@mm)", "twist(20deg)"),
        (LANE, "straight(@mm)", "bend()"),
    ] {
        for lap in ["0.05", "0.2", "1"] {
            let mut b = backend();
            let x = build(&mut b, functions, &first.replace('@', lap));
            let y = build(&mut b, functions, second);
            for (name, op) in ops {
                for (p, q) in [(x, y), (y, x)] {
                    let right = op(&mut b, p, q).expect("the right solid");
                    let right = b.volume(right).expect("volume");
                    let _alone = KernelAlone::new();
                    match op(&mut b, p, q) {
                        Ok(h) => {
                            let got = b.volume(h).expect("volume");
                            let size = b.volume(p).unwrap() + b.volume(q).unwrap();
                            assert!(
                                (got - right).abs() < 2e-5 * size,
                                "{name} of {first} and {second} at {lap}: {got} for {right}"
                            );
                        }
                        Err(e) => {
                            assert_eq!(e.code.as_deref(), Some("E0417"), "{}", e.message);
                            caught += 1;
                        }
                    }
                }
            }
        }
    }
    assert!(caught >= 27, "the check fired on {caught} of 54 booleans");
}

// (Not with the Rust kernel: nothing there draws lines into the operands, so nothing can be switched off to get
// a wrong solid.)
#[cfg(not(feature = "rust-kernel"))]
#[test]
fn the_error_points_at_the_expression_that_asked_for_the_solid() {
    let _alone = KernelAlone::new();
    for expr in [
        "fuse(straight(0.2mm), bend())",
        "fuse(bend(), straight(0.2mm))",
        "intersect(straight(0.2mm), bend())",
        "cut(bend(), straight(0.2mm))",
        "fuse(straight(0.2mm), bend(), box(1mm, 1mm, 1mm))",
    ] {
        let src = source(LANE, expr);
        let design = compile(&src);
        assert!(design.accepted(), "{:?}", design.diagnostics);
        let errors = lower(design.design.as_ref().unwrap(), &mut backend())
            .expect_err("the kernel's wrong solid");
        let d = errors
            .iter()
            .find(|d| d.code.as_deref() == Some("E0417"))
            .unwrap_or_else(|| panic!("{expr}: {errors:?}"));
        assert_eq!(&src[d.span.start..d.span.end], expr);
        assert!(d.message.contains("wrong solid"), "{}", d.message);
        assert!(!d.message.contains("E0417"), "{}", d.message);
    }
}

#[test]
fn a_common_volume_the_kernel_loses_is_never_measured_as_clear() {
    let mut b = backend();
    let x = build(&mut b, LANE, "straight(0.2mm)");
    let y = build(&mut b, LANE, "bend()");
    let right = b.common_volume(x, y).expect("common");
    let _alone = KernelAlone::new();
    for (p, q) in [(x, y), (y, x)] {
        if let Ok(v) = b.common_volume(p, q) {
            close(v, right, 1e-2, "a common volume that was let through");
        }
    }
}

// (Not with the Rust kernel: nothing there draws lines into the operands, so nothing can be switched off to get
// a wrong solid.)
#[cfg(not(feature = "rust-kernel"))]
#[test]
fn the_batches_report_a_wrong_solid_with_the_same_code() {
    let mut b = backend();
    let x = build(&mut b, LANE, "straight(0.2mm)");
    let y = build(&mut b, LANE, "bend()");
    let _alone = KernelAlone::new();
    let serial = b.cut(y, x).expect_err("a wrong cut");
    assert_eq!(serial.code.as_deref(), Some("E0417"), "{}", serial.message);
    let batch = b.booleans_on(&[(BooleanOp::Cut, y, x)], 1);
    assert_eq!(batch[0].as_ref().err(), Some(&serial));
    let measured = b.cut_measures_on(&[(y, x)], 1);
    assert_eq!(measured[0].as_ref().err(), Some(&serial));
}

/// OpenCASCADE does not split the solids of ONE operand against each other: a fuse with a
/// `union` of two overlapping boxes returned the other operand alone. The Rust side gives it every
/// solid by itself, and what they share counts once.
#[test]
fn an_operand_whose_parts_overlap_is_right_or_an_error_that_names_it() {
    const PARTS: &str = "fn a() -> Solid { return box(20mm, 20mm, 20mm); }
fn b() -> Solid { return move(box(20mm, 20mm, 20mm), 10mm, 5mm, 5mm); }
fn c() -> Solid { return move(box(20mm, 20mm, 20mm), 20mm, 0mm, 0mm); }
fn pin() -> Solid { return move(cylinder(6mm, 60mm, datum_z()), 14mm, 10mm, -10mm); }
";
    let pin = 9.0 * std::f64::consts::PI;
    let welded = 16000.0 - 10.0 * 15.0 * 15.0;
    // The pin is 60 mm long, 25 mm of it in the boxes.
    for (expr, operand, volume) in [
        (
            "fuse(union(a(), b()), pin())",
            "Operand 1",
            welded + pin * 35.0,
        ),
        (
            "fuse(pin(), union(a(), b()))",
            "Operand 2",
            welded + pin * 35.0,
        ),
        ("cut(pin(), union(a(), b()))", "Operand 2", pin * 35.0),
        ("intersect(union(a(), b()), pin())", "Operand 1", pin * 25.0),
    ] {
        if cfg!(feature = "rust-kernel") {
            let mut b = backend();
            let h = build(&mut b, PARTS, expr);
            close(b.volume(h).expect("volume"), volume, 1e-9, expr);
            continue;
        }
        let design = compile(&source(PARTS, expr));
        assert!(design.accepted(), "{:?}", design.diagnostics);
        let errors =
            lower(design.design.as_ref().unwrap(), &mut backend()).expect_err("a wrong solid");
        assert_eq!(errors[0].code.as_deref(), Some("E0417"), "{errors:?}");
        assert!(
            errors[0].message.contains(operand) && errors[0].message.contains("weld"),
            "{expr}: {}",
            errors[0].message
        );
    }
    // Welded first, parts that only touch, and the same part twice are all fine.
    for (expr, want) in [
        ("fuse(fuse(a(), b()), pin())", welded + pin * 35.0),
        ("fuse(union(a(), c()), pin())", 16000.0 + pin * 40.0),
        ("fuse(union(a(), a()), pin())", 8000.0 + pin * 40.0),
    ] {
        let mut b = backend();
        let h = build(&mut b, PARTS, expr);
        close(b.volume(h).expect("volume"), want, 1e-9, expr);
    }
}

/// `prism_solid` sweeps a body by welding the prisms of its faces. The prism of a curved face
/// along a slanted direction runs through itself, and the kernel then drops walls: the swept
/// 10 x 10 cylinder measured 1267 mm^3 for 1539, the rounded box 50 for more than 1000. A
/// clearance measured on such a sweep proves nothing, so it has to be an error.
#[test]
fn a_swept_body_that_lost_walls_is_an_error() {
    let mut b = backend();
    let post = b.cylinder(10.0, 10.0).unwrap();
    let cube = b.box3(10.0, 10.0, 10.0).unwrap();
    let rounded = b.fillet(cube, 2.0).unwrap();
    // The volume grows by the body's shadow along the sweep times its length.
    let base = 25.0 * std::f64::consts::PI;
    for (body, along, want) in [
        (post, [0.0, 0.0, 5.0], base * 15.0),
        (cube, [3.0, 2.0, 5.0], 1000.0 + 100.0 * (3.0 + 2.0 + 5.0)),
    ] {
        let h = b
            .prism_solid(body, along[0], along[1], along[2])
            .expect("a right sweep");
        close(b.volume(h).unwrap(), want, 1e-9, "the swept volume");
    }
    for body in [post, rounded] {
        let e = b
            .prism_solid(body, 3.0, 2.0, 5.0)
            .expect_err("a sweep that lost walls");
        assert_eq!(e.code.as_deref(), Some("E0417"), "{}", e.message);
    }
}

/// A 6 x 10 bar swept 1200 mm along +Y, upright for `level` mm and then rolling +-`roll` about
/// its path `turns` times: each long wall is one twisted B-spline face of 120 spans.
const RAIL: &str = "fn smooth(t: Dimensionless) -> Dimensionless {
    if t < 0.0 { return 0.0; }
    return t * t * t * (10.0 - 15.0 * t + 6.0 * t * t);
}
fn bank(i: Dimensionless, roll: Angle, level: Length, turns: Dimensionless) -> Angle {
    return roll * sin(turns * 360deg * smooth((10.0mm * i - level) / 1130.0mm));
}
fn rail(roll: Angle, level: Length, turns: Dimensionless) -> Solid {
    let path = point_path([(0mm, -30.0mm + 10.0mm * i, 0mm) for i in 0..121],
        [(sin(bank(i, roll, level, turns)), 0.0, cos(bank(i, roll, level, turns))) for i in 0..121]);
    return sweep(polygon_profile([(0mm, 0mm), (6mm, 0mm), (6mm, 10mm), (0mm, 10mm)]), path);
}
fn curved(roll: Angle, turns: Dimensionless) -> Solid {
    let path = point_path(
        [(300mm * smooth(i / 120.0), 10.0mm * i, 100mm * smooth(i / 120.0)) for i in 0..121],
        [(sin(bank(i * 113.0 / 120.0, roll, 0mm, turns)), 0.0,
          cos(bank(i * 113.0 / 120.0, roll, 0mm, turns))) for i in 0..121]);
    return sweep(polygon_profile([(0mm, 0mm), (6mm, 0mm), (6mm, 10mm), (0mm, 10mm)]), path);
}
fn block() -> Solid { return move(box(10mm, 10mm, 10mm), 40mm, 0mm, 0mm); }
fn half() -> Solid { return move(box(100mm, 600mm, 100mm), -50mm, 570mm, -50mm); }
fn hole() -> Solid { return move(cylinder(3mm, 40mm, datum_z()), -3mm, 500mm, -20mm); }
fn tail() -> Solid { return move(dovetail_joint(10mm, 9mm, 10mm, 14deg, 80N).tail, 0mm, 0mm, 0mm); }
";

/// Every section stands square on the straight path, so the rail holds 60 mm^2 x 1200 mm
/// whatever its roll; the sweep itself is off by up to 0.02 mm^3.
const RAIL_VOLUME: f64 = 72000.0;

/// Rolls the fixed rule of OCCT measured wrong by up to 300 mm^3.
const ROLLS: [&str; 4] = [
    "rail(15deg, 40mm, 4.0)",
    "rail(15deg, 40mm, 7.0)",
    "rail(25deg, 40mm, 7.0)",
    "rail(30deg, 0mm, 4.0)",
];

// Value: protects=a banked rail welds with a part that stands clear of it, in both orders; fails_when=a boolean's volumes are measured worse than the 1e-6 it is checked to, so the right solid is a spurious E0417 (OCCT's fixed-order rule was off by 0.6 to 300 mm^3 against 0.07 allowed); why_new=no boolean test had a twisted sweep; seam=none; no_claim=a rail and a part that overlap (the wrong-solid test below).
#[test]
fn a_banked_rail_fuses_with_a_part_beside_it() {
    for rail in ROLLS {
        for expr in [
            format!("fuse({rail}, block())"),
            format!("fuse(block(), {rail})"),
        ] {
            let mut b = backend();
            let h = build(&mut b, RAIL, &expr);
            close(
                b.volume(h).expect("volume"),
                RAIL_VOLUME + 1000.0,
                1e-6,
                &expr,
            );
        }
    }
}

// Value: protects=a rail whose path curves welds with a part that stands clear of it, wherever that part stands, and its volume adds up over a cut; fails_when=the volume of a shape depends on the point it is taken about, because its faces meet at an edge only to within a tolerance (a gear pulled that point along the rail: 0.12 to 0.16 mm^3 of the 0.08 allowed, a spurious E0417), or an error leaves that out; why_new=the rails above run straight, and their walls meet exactly; seam=OcctBackend::volume_error; no_claim=the volume of such a rail against a closed form (it has none).
#[test]
fn a_curved_rail_fuses_with_a_part_wherever_it_stands() {
    for (turns, teeth, at) in [
        ("2.0", 40, "190mm, 600mm, 110mm"),
        ("2.0", 40, "150mm, 600mm, 120mm"),
        ("2.0", 20, "40mm, 0mm, 110mm"),
        ("1.0", 40, "200mm, 0mm, 100mm"),
    ] {
        let mut b = backend();
        let rail = build(&mut b, RAIL, &format!("curved(15deg, {turns})"));
        let gear = format!("move(spur_gear(1mm, {teeth}, 20deg, 6mm), {at})");
        let gear = build(&mut b, RAIL, &gear);
        let sum = b.volume(rail).unwrap() + b.volume(gear).unwrap();
        for (p, q) in [(rail, gear), (gear, rail)] {
            let both = b.fuse(p, q).unwrap_or_else(|e| panic!("{at}: {e:?}"));
            close(b.volume(both).unwrap(), sum, 1e-9, at);
            assert!(b.volume_error(both).unwrap() < 1e-9 * sum, "{at}");
        }
    }
    let mut b = backend();
    let rail = build(&mut b, RAIL, "curved(15deg, 2.0)");
    let half = build(&mut b, RAIL, "move(half(), 150mm, 0mm, 0mm)");
    let left = b.cut(rail, half).expect("cut");
    let taken = b.intersect(rail, half).expect("intersect");
    let sum = b.volume(left).unwrap() + b.volume(taken).unwrap();
    close(sum, b.volume(rail).unwrap(), 1e-7, "the halves");
}

/// A bent track, and a wall flush with its sides whose corners end up to 0.034 mm apart there.
const TRACK: &str = "fn bend() -> Path {
    return segment_path((0mm, 0mm, 0mm), 0deg, [path_turn(40mm, 90deg)]);
}
fn track() -> Solid {
    let slot = polygon_profile([(-1.7mm, 0mm), (1.7mm, 0mm), (1.7mm, 6mm), (-1.7mm, 6mm)]);
    return cut(sweep(rect_profile(14mm, 8mm), bend()),
        fuse(sweep(circle_profile(4.5mm), bend()), sweep(slot, bend())));
}
fn wall(at: Length) -> Solid {
    return on_path(move(box(14mm, 14mm, 2mm), -7mm, -4mm, -1mm), bend(), at);
}";

// Value: protects=a wall flush with the sides of a bent track is fused to it, and weighs what the track, the wall and what they share say; fails_when=a corner of a face whose edges end apart by the vertex's own tolerance (0.034 mm here, on a face 0.029 mm wide: the wall's side only just touches the curved one) is left open, the volume is 1.3 mm^3 off, known to 4 mm^3, and a right solid is refused; why_new=every solid measured before had corners good to a micron; seam=none
#[test]
fn a_wall_flush_with_a_bent_track_is_fused_to_it() {
    for at in ["3mm", "31mm", "58mm"] {
        let mut b = backend();
        let [track, wall, shared] = ["track()", "wall(AT)", "intersect(track(), wall(AT))"]
            .map(|part| build(&mut b, TRACK, &part.replace("AT", at)));
        let want = b.volume(track).unwrap() + b.volume(wall).unwrap() - b.volume(shared).unwrap();
        for (p, q) in [(track, wall), (wall, track)] {
            let both = b.fuse(p, q).unwrap_or_else(|e| panic!("{at}: {e:?}"));
            close(b.volume(both).unwrap(), want, 1e-6, at);
            let off = b.volume_error(both).unwrap();
            assert!(off < 1e-6 * want, "{at}: known to {off} mm^3");
        }
    }
}

// Value: protects=the centroid and the inertia of a body are those of the closed surface its volume is, so that they are the same whatever stands beside it; fails_when=the moments leave out a gap between a face and its edges, a jump of its boundary at a corner or what is open between there and the vertex, though the volume counts it (a body beside it moves the point they are taken about); why_new=the parts of a cut rail are compared to 1e-4 mm, which no gap reaches; seam=none; no_claim=the inertia about each axis (their sum here).
#[test]
fn the_moments_of_a_body_do_not_change_with_what_stands_beside_it() {
    let mut b = backend();
    let beside = b.box3(10.0, 20.0, 30.0).expect("box");
    let beside = b.translate(beside, 400.0, -300.0, 500.0).expect("move");
    // A block whose faces, edges and corners only meet to within 0.1 mm.
    let block = b.box3(30.0, 20.0, 10.0).expect("box");
    let mut loose = b.describe_brep(block).expect("describe");
    for (i, face) in loose.faces.iter_mut().enumerate() {
        if let BrepSurface::Plane { frame } = &mut face.surface {
            for (at, normal) in frame.origin.iter_mut().zip(frame.z) {
                *at += 0.01 * (1 + i) as f64 * normal;
            }
        }
    }
    for (i, edge) in loose.edges.iter_mut().enumerate() {
        if let Some(BrepCurve::Line { origin, .. }) = &mut edge.curve {
            origin[i % 3] += 0.01 * (1 + i % 4) as f64;
        }
        edge.tolerance = 0.1;
    }
    for vertex in &mut loose.vertices {
        vertex.tolerance = 0.1;
    }
    for (what, body) in [
        ("a rail", build(&mut b, RAIL, "curved(15deg, 2.0)")),
        (
            "a track and a wall",
            build(&mut b, TRACK, "fuse(track(), wall(3mm))"),
        ),
        ("a loose block", b.brep_rebuild(&loose).expect("rebuild")),
    ] {
        let both = b.compound(&[body, beside]).expect("compound");
        let [one, other, both] = [body, beside, both].map(|h| b.survey(h).expect("survey"));
        // The volume and its moments: the first ones, and the second about `both`'s centroid,
        // summed over the axes.
        let moments = |s: &Survey| {
            let arm: [f64; 3] = std::array::from_fn(|i| s.centroid[i] - both.centroid[i]);
            let far: f64 = arm.iter().map(|v| v * v).sum();
            let second = s.moments.iter().sum::<f64>() / 2.0 + s.volume * far;
            [
                s.volume,
                arm[0] * s.volume,
                arm[1] * s.volume,
                arm[2] * s.volume,
                second,
            ]
        };
        let [one, other, all] = [&one, &other, &both].map(moments);
        for i in 0..5 {
            let what = format!("{what}: moment {i}");
            close(all[i] - other[i], one[i], 1e-11, &what);
        }
    }
}

// Value: protects=a large group (a banked rail and 60 threads) weighs the sum of its parts, with an error as small as theirs; fails_when=the points a measure may take are counted over the whole shape, so that the group is left to a rule of the kernel that is off on the rail and takes minutes on others (a fuse with 24 imported M5 threads did not end in 10 minutes); why_new=the groups measured elsewhere are small; seam=OcctBackend::volume_error; no_claim=a single face too dense to refine (its error says so).
#[test]
fn a_large_group_weighs_the_sum_of_its_parts() {
    let (rail, thread) = (ROLLS[0], "printed_thread(6mm, 1mm, 20mm)");
    let mut b = backend();
    let [one, other] = [rail, thread].map(|part| build(&mut b, RAIL, part));
    let all = format!(
        "union({rail}, move(linear_pattern({thread}, 60, 30mm, datum_z()), 50mm, 0mm, 0mm))"
    );
    let all = build(&mut b, RAIL, &all);
    let sum = b.volume(one).unwrap() + 60.0 * b.volume(other).unwrap();
    close(b.volume(all).unwrap(), sum, 1e-10, "the group");
    assert!(b.volume_error(all).unwrap() < 1e-9 * sum);
}

/// `solid_and_sheet.step`: a 20 mm cube at the origin and, 60 mm along +X, half the wall of a
/// O30 x 20 cylinder, a face that belongs to no solid.
// Value: protects=a boolean on an import that brought a sheet along beside its solid is not refused over the sheet; fails_when=the volume check counts the flux through an open face, which changes with the point it is taken about (the pocket moved that point: a spurious E0417); why_new=every other operand is made of solids; seam=none; no_claim=the volume of a sheet (it has none), booleans on the sheet itself.
#[test]
fn a_sheet_beside_a_solid_is_no_volume_to_compare() {
    let file = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/tests/fixtures/solid_and_sheet.step"
    );
    let mut b = OcctBackend::new();
    let (part, _) = b.import_step(Path::new(file)).expect("import");
    let tool = b.box3(10.0, 10.0, 8.5).expect("tool");
    let tool = b.translate(tool, 5.0, 5.0, 12.0).expect("place the tool");
    let pocket = b.cut(part, tool).expect("cut");
    let solids = b.solids_of(pocket).expect("solids");
    assert_eq!(solids.len(), 1);
    close(
        b.volume(solids[0]).unwrap(),
        8000.0 - 800.0,
        1e-12,
        "pocket",
    );
}

// Value: protects=the volume, area and centroid of a banked rail, whole and cut, are those of its geometry: every obligation, mass and verdict reads them; fails_when=a face is integrated without ending at its knots (the halves missed the whole by 0.5 to 30 mm^3, their centroids its own by up to 0.01 mm), or a boundary is left out; why_new=volumes were compared to closed forms on untwisted parts only; seam=none; no_claim=the moments of inertia (survey_volume.rs).
#[test]
fn what_a_cut_takes_and_leaves_of_a_banked_rail_adds_up_to_it() {
    for rail in [ROLLS[0], ROLLS[3]] {
        let mut b = backend();
        let whole = build(&mut b, RAIL, rail);
        let (volume, area) = (b.volume(whole).unwrap(), b.surface_area(whole).unwrap());
        close(volume, RAIL_VOLUME, 1e-6, rail);
        for tool in ["half()", "hole()"] {
            let tool = build(&mut b, RAIL, tool);
            let left = b.cut(whole, tool).expect("cut");
            let taken = b.intersect(whole, tool).expect("intersect");
            let sum = b.volume(left).unwrap() + b.volume(taken).unwrap();
            // The section curve is the kernel's, exact to its tolerance.
            assert!(
                (sum - volume).abs() < 1e-2,
                "{rail}: {sum} of {volume} mm^3"
            );
            let [all, some, rest] = [whole, taken, left].map(|h| b.centroid(h).unwrap());
            for i in 0..3 {
                let put = (some[i] * b.volume(taken).unwrap() + rest[i] * b.volume(left).unwrap())
                    / volume;
                assert!((put - all[i]).abs() < 1e-4, "{rail}: {put} for {all:?}");
            }
            // The new faces of the two are the same section, once on each.
            let extra = b.surface_area(left).unwrap() + b.surface_area(taken).unwrap() - area;
            let joined = b.fuse(left, taken).expect("fuse");
            close(b.volume(joined).unwrap(), volume, 1e-6, rail);
            assert!(extra > 0.0, "{rail}: {extra} mm^2");
        }
    }
}

// Value: protects=a FEM region on the walls of a banked rail has the area they have there: a region and the rest of the space hold the rail's surface between them; fails_when=the walls are integrated across their knots by one rule (OCCT's own: up to 11 mm^2 off where the region cuts them at a slant, 0.4 % of a wall); why_new=the regions of region_overlap.rs lie on walls of a few spans; seam=none; no_claim=the area the mesh selects.
#[test]
fn a_region_and_the_rest_hold_the_surface_of_a_banked_rail() {
    const SLAB: &str = "move(rotate(box(60mm, 700mm, 60mm), 0, 0, 1, 1deg), -30mm, 160mm, 3mm)";
    for rail in ROLLS {
        let mut b = backend();
        let whole = build(&mut b, RAIL, rail);
        let area = b.surface_area(whole).unwrap();
        let rest = format!("cut(move(box(100mm, 1400mm, 100mm), -50mm, -100mm, -50mm), {SLAB})");
        let [some, rest] = [SLAB, &rest].map(|region| {
            let region = build(&mut b, RAIL, region);
            b.region_overlap(whole, region).expect("overlap").0
        });
        assert!(some > 1000.0 && rest > 1000.0, "{some} + {rest} mm^2");
        close(some + rest, area, 1e-6, rail);
    }
}

/// OCCT itself fails on a tail whose root lies in a wall that rolls away under it: the "union" is
/// the rail alone, or nothing, and the common is empty, though the root reaches 1 mm in.
// Value: protects=a wrong solid made from a twisted sweep is still E0417, and what the two share is never measured as nothing; fails_when=the volume check is loosened (or the face check dropped) to let the banked rails through; why_new=the wrong solids of this file come from two lofts; seam=none; no_claim=which pairs the kernel gets wrong (another OCCT may get them right: then the volume must be).
#[test]
fn a_wrong_solid_of_a_banked_rail_is_still_an_error() {
    let mut caught = 0;
    for rail in [
        "rail(15deg, 40mm, 4.0)",
        "rail(25deg, 0mm, 7.0)",
        "rail(40deg, 0mm, 4.0)",
        "rail(40deg, 20mm, 7.0)",
    ] {
        let mut b = backend();
        let (x, y) = (build(&mut b, RAIL, rail), build(&mut b, RAIL, "tail()"));
        let sum = b.volume(x).unwrap() + b.volume(y).unwrap();
        for (p, q) in [(x, y), (y, x)] {
            let shared = b.common_volume(p, q);
            if let Ok(v) = &shared {
                assert!(
                    *v > 50.0,
                    "{rail}: the root is in the rail, yet they share {v} mm^3"
                );
            }
            match b.fuse(p, q) {
                Ok(h) => {
                    let shared = shared.expect("a right fuse has a right common");
                    close(b.volume(h).unwrap(), sum - shared, 1e-6, rail);
                }
                Err(e) => {
                    assert_eq!(e.code.as_deref(), Some("E0417"), "{rail}: {}", e.message);
                    caught += 1;
                }
            }
        }
    }
    // (OpenCASCADE gets some of them wrong. The Rust kernel has to get none.)
    assert!(
        caught > 0 || cfg!(feature = "rust-kernel"),
        "the kernel got every one right: no wrong solid was tested"
    );
}

// Value: protects=the three answers of the volume check: a result outside the bounds by more than the volumes may be off is E0417, one inside them is let through, and one whose volumes are not known that closely is an error that does not claim a wrong solid; fails_when=the error of a volume widens the bound without limit (a silent pass) or is left out of it (a spurious E0417); why_new=no real solid measures that badly; seam=check_boolean_volume; no_claim=how the volumes and their errors are measured (the tests above).
// (Not with the Rust kernel: `check_boolean_volume` is a function of the C++ side alone.)
#[cfg(not(feature = "rust-kernel"))]
#[test]
fn a_volume_that_is_not_known_closely_enough_is_neither_passed_nor_called_wrong() {
    let check = |kind, operands: &[(f64, f64)], result| {
        datum_occt::check_boolean_volume(kind, operands, result).map_err(|e| e.code)
    };
    let wrong = Err(Some("E0417".to_string()));
    let undecided = Err(None);
    let (cut, fuse, common) = (0, 1, 2);
    // The rail and the part beside it. The bound: 0.073 mm^3 beyond the sum.
    let pair = [(72000.0, 0.0), (1000.0, 0.0)];
    assert_eq!(check(fuse, &pair, (73000.0, 0.0)), Ok(()));
    assert_eq!(check(fuse, &pair, (73000.07, 0.0)), Ok(()));
    assert_eq!(check(fuse, &pair, (73000.08, 0.0)), wrong);
    assert_eq!(check(fuse, &pair, (71999.9, 0.0)), wrong);
    assert_eq!(check(cut, &pair, (72000.08, 0.0)), wrong);
    assert_eq!(check(cut, &pair, (70999.9, 0.0)), wrong);
    assert_eq!(check(common, &pair, (1000.08, 0.0)), wrong);
    // An error counts wherever it was made, and it is no licence: far outside is wrong all the
    // same, and what the bound cannot tell is not passed.
    for (off, off_result) in [(0.05, 0.0), (0.0, 0.05), (0.025, 0.025)] {
        let pair = [(72000.0, off), (1000.0, 0.0)];
        assert_eq!(check(fuse, &pair, (73000.0, off_result)), Ok(()));
        assert_eq!(check(fuse, &pair, (73000.1, off_result)), undecided);
        assert_eq!(check(fuse, &pair, (73000.13, off_result)), wrong);
    }
    for off in [0.08, 30.0, f64::INFINITY, f64::NAN] {
        assert_eq!(check(fuse, &pair, (73000.0, off)), undecided, "{off}");
    }
    assert_eq!(check(fuse, &pair, (73100.0, 30.0)), wrong);
    assert_eq!(check(fuse, &pair, (73020.0, 30.0)), undecided);
}

// Value: protects=a boolean on a banked rail and its volume are the same bits on any number of threads, in any order, and whether or not the operands were measured before; fails_when=a measure made for the check of one boolean replaces a volume another reads; why_new=boolean_batch.rs and measure_batch.rs compare untwisted shapes; seam=none; no_claim=none.
#[test]
fn the_volumes_of_a_banked_rail_depend_on_no_thread_and_no_order() {
    let run = |threads: usize, backwards: bool, measured: bool| {
        let mut b = backend();
        let rail = build(&mut b, RAIL, ROLLS[0]);
        let tools = ["half()", "hole()", "block()"].map(|t| build(&mut b, RAIL, t));
        let mut jobs = Vec::new();
        for tool in tools {
            jobs.extend([(BooleanOp::Cut, rail, tool), (BooleanOp::Cut, tool, rail)]);
        }
        if backwards {
            jobs.reverse();
        }
        if measured {
            b.volume(rail).unwrap();
        }
        let made = b.booleans_on(&jobs, threads);
        let mut out: Vec<Result<[u64; 2], String>> = made
            .into_iter()
            .map(|h| {
                h.map(|h| [b.volume(h).unwrap(), b.surface_area(h).unwrap()].map(f64::to_bits))
                    .map_err(|e| e.message)
            })
            .collect();
        if backwards {
            out.reverse();
        }
        out.push(Ok([
            b.volume(rail).unwrap().to_bits(),
            b.surface_area(rail).unwrap().to_bits(),
        ]));
        out
    };
    let want = run(1, false, false);
    assert!(want.iter().filter(|r| r.is_ok()).count() >= 5, "{want:?}");
    for (threads, backwards, measured) in [(8, false, false), (8, true, true), (3, true, false)] {
        assert_eq!(run(threads, backwards, measured), want, "{threads} threads");
    }
}
