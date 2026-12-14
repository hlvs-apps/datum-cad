//! A boolean never returns a solid that contradicts its operands.
//!
//! `fuse` of two lofts that overlap by 0.2 mm end to end returned one of the two, or nothing,
//! and reported success. Where the lofts overlap, the end edge of a twisted wall of one lies
//! in a flat wall of the other. The two walls meet in that edge and in a second line that
//! branches off from it, and OCCT's surface intersection loses the branch.
//!
//! The shim draws the branch into the twisted wall before the boolean, so the result is the right
//! solid.

use datum_core::geom::{lower, GeometryBackend, Handle};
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
