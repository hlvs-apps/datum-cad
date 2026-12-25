//! Faces and edges that are proven apart are left out of a common volume (`near_filler.cpp`) and of
//! the separation (`LongShapes`): on a part that stands on a long swept floor, each small face and
//! edge of the part lies in the box around the whole floor, and the kernel followed every one of them
//! along it. What is left out must change no answer, and finding it must cost next to nothing where
//! there is nothing to find. Held here against:
//!
//! - the exact answer: a stop swept along the SAME path as the track it stands on, a given depth
//!   into the floor, on it or above it, with small pockets, some right through the bottom. What the
//!   two share is itself a sweep along that path, whose volume needs no boolean;
//! - the kernel's own answer with every pair whose boxes meet
//!   (`measure_commons_by_reference`), bit for bit;
//! - the measured `separation`;
//! - points of the splines themselves (`spline_outside`).

mod common;

use common::letters::{font_text, raised};
use datum_core::assembly::{build_graph_for, solve};
use datum_core::geom::{
    lower, lower_shape_to, GeometryBackend, GeometryResult, Handle, PathUp, PointPathSpec,
    ProfileAxis,
};
use datum_core::ir::Design;
use datum_core::pipeline::compile;
use datum_core::route::Route;
use datum_core::spring_pose::{pose_geometry, resolve_poses};
use datum_occt::{
    common_pairs_left_out, measure_commons_by_reference, measure_gaps_by_reference, piece_looks,
    separation_pairs_measured, OcctBackend,
};
#[cfg(not(feature = "rust-kernel"))]
use datum_occt::{spline_outside, TestSpline};

/// xorshift64*.
struct Dice(u64);

impl Dice {
    fn new(seed: u64) -> Self {
        Self(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1)
    }

    /// In `[lo, hi)`.
    fn within(&mut self, lo: f64, hi: f64) -> f64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        let x = self.0.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 11;
        lo + (hi - lo) * x as f64 / (1_u64 << 53) as f64
    }

    fn below(&mut self, n: usize) -> usize {
        self.within(0.0, n as f64) as usize
    }
}

/// A curved, climbing path of 120 mm as a design writes it: 12 to 40 points.
fn path(dice: &mut Dice) -> PointPathSpec {
    let n = 12 + dice.below(29);
    let (side, climb, bow) = (
        dice.within(-30.0, 30.0),
        dice.within(-20.0, 20.0),
        dice.within(-6.0, 6.0),
    );
    let points = (0..=n)
        .map(|i| {
            let t = i as f64 / n as f64;
            let s = t * t * t * (10.0 - 15.0 * t + 6.0 * t * t);
            let wave = bow * (std::f64::consts::PI * t).sin();
            (120.0 * t, side * s + wave, climb * s - 0.4 * wave)
        })
        .collect();
    PointPathSpec {
        points,
        closed: false,
        up: PathUp::Fixed((0.0, 0.0, 1.0)),
    }
}

/// The rectangle `[x0, x1] x [y0, y1]` (x to the left of travel, y up) swept over `[s0, s1]` mm.
fn bar(
    b: &mut OcctBackend,
    path: &PointPathSpec,
    [x0, x1, y0, y1]: [f64; 4],
    [s0, s1]: [f64; 2],
) -> Handle {
    let route = Route::from_point_path(path).expect("route");
    let face = b
        .profile(&[(x0, y0), (x1, y0), (x1, y1), (x0, y1)])
        .expect("profile");
    b.sweep_point_path_range(face, path, route.param_at_arc(s0), route.param_at_arc(s1))
        .expect("swept")
}

/// A track, a stop on it, and what they share.
struct Stand {
    track: Handle,
    stop: Handle,
    shared: f64,
    /// How much (mm³) that is off where the swept walls are 1e-4 mm off.
    unsure: f64,
}

/// A stop whose bottom lies `above` the track's floor, `pockets` small ones cut into it.
fn stand(b: &mut OcctBackend, dice: &mut Dice, above: f64, pockets: usize) -> Stand {
    let path = path(dice);
    let track = bar(b, &path, [-14.0, 14.0, -8.0, 0.0], [0.5, 118.0]);
    let from = dice.within(4.0, 100.0);
    let long = dice.within(5.0, 9.0);
    let half = dice.within(5.0, 12.0);
    let mut stop = bar(b, &path, [-half, half, above, 4.0], [from, from + long]);
    let volume = |b: &mut OcctBackend, x: [f64; 2], s: [f64; 2]| {
        if above < 0.0 {
            let shared = bar(b, &path, [x[0], x[1], above, 0.0], s);
            b.volume(shared).expect("volume")
        } else {
            0.0
        }
    };
    let mut shared = volume(b, [-half, half], [from, from + long]);
    let step = 2.0 * half / pockets as f64;
    for k in 0..pockets {
        let x = -half + step * (k as f64 + 0.2);
        let x = [x, x + step * dice.within(0.3, 0.6)];
        let s = from + dice.within(0.5, long - 2.0);
        let s = [s, s + dice.within(0.4, 1.4)];
        let through = dice.below(3) == 0;
        let bottom = if through {
            above - 0.5
        } else {
            dice.within(1.5, 3.5)
        };
        let pocket = bar(b, &path, [x[0], x[1], bottom, 5.0], s);
        stop = b.cut(stop, pocket).expect("pocket");
        if through {
            shared -= volume(b, x, s);
        }
    }
    // Both lie anywhere, as an assembly places its parts.
    let axis = [
        dice.within(-1.0, 1.0),
        dice.within(-1.0, 1.0),
        dice.within(0.2, 1.0),
    ];
    let angle = dice.within(-3.0, 3.0);
    let to = [dice.within(-50.0, 50.0), dice.within(-50.0, 50.0), 7.0];
    Stand {
        track: b.locate(track, axis, angle, to).expect("placed"),
        stop: b.locate(stop, axis, angle, to).expect("placed"),
        shared,
        unsure: 2.0 * half * long * 1e-4,
    }
}

fn by_reference(b: &mut OcctBackend, one: Handle, other: Handle) -> GeometryResult<f64> {
    measure_commons_by_reference(true);
    let v = b.common_volume(one, other);
    measure_commons_by_reference(false);
    v
}

fn bits(v: &GeometryResult<f64>) -> Result<u64, String> {
    v.as_ref().map(|v| v.to_bits()).map_err(|e| e.to_string())
}

/// How far the bottom of the stop lies above the floor.
const ABOVE: [f64; 6] = [-0.6, -0.03, 0.0, 0.004, 0.05, 0.7];

// Value: protects=a common volume and a separation in which the faces and edges proven apart are left out are the exact ones, whether the bodies overlap, touch or stand apart, on curved swept faces with many small faces beside and in the contact, and take little work; fails_when=a pair that meets is left out (an overlap reads less or 0: a false pass), one more or less changes any bit of the kernel's result, or every small face is followed along the whole floor again; why_new=no test held a common of swept faces against an answer that needs no boolean; seam=measure_commons_by_reference, common_pairs_left_out, separation_pairs_measured; no_claim=the time itself.
#[test]
fn what_a_stop_shares_with_a_curved_track_is_exact() {
    let (mut left_out, mut measured) = (0, 0);
    for (seed, above) in ABOVE.into_iter().enumerate() {
        let mut b = OcctBackend::new();
        let mut dice = Dice::new(seed as u64 + 1);
        let s = stand(&mut b, &mut dice, above, 3);
        let case = format!("seed {seed}, {above} mm above the floor");

        let before = common_pairs_left_out();
        let got = b.common_volume(s.track, s.stop);
        left_out += common_pairs_left_out() - before;
        let want = by_reference(&mut b, s.track, s.stop);
        assert_eq!(
            bits(&got),
            bits(&want),
            "{case}: {got:?}, the kernel {want:?}"
        );
        let got = got.expect("measured");
        assert!(
            (got - s.shared).abs() <= s.unsure,
            "{case}: {got} mm³, exactly {}",
            s.shared
        );
        assert!(
            above >= 0.0 || got > 0.0,
            "{case}: an overlap reads as clear"
        );

        let before = separation_pairs_measured();
        let apart = b
            .separation_exceeds(s.track, s.stop, 1e-6)
            .expect("decided");
        measured += separation_pairs_measured() - before;
        let gap = b.separation(s.track, s.stop).expect("measured");
        assert_eq!(apart, gap > 1e-6, "{case}: {gap} mm apart");
        if above != 0.0 {
            assert_eq!(apart, above > 0.0, "{case}: {gap} mm apart");
        }
    }
    // (The Rust kernel has no such counters: its search leaves out what its bounds say.)
    assert!(
        cfg!(feature = "rust-kernel") || left_out > 500,
        "only {left_out} pairs were left out"
    );
    assert!(
        measured < 600,
        "the kernel measured {measured} pairs for the separations"
    );
}

/// A closed smooth outline round (`x`, 0), some `radius` mm from there.
fn ring(dice: &mut Dice, x: f64, radius: f64) -> Vec<(f64, f64)> {
    let n = 6 + dice.below(5);
    (0..n)
        .map(|k| {
            let a = std::f64::consts::TAU * k as f64 / n as f64;
            let r = radius * dice.within(0.75, 1.25);
            (x + r * a.cos(), r * a.sin())
        })
        .collect()
}

/// A body with a curved wall round the origin: extruded, turned about the Y axis, or swept.
fn curved(b: &mut OcctBackend, dice: &mut Dice, kind: usize) -> Handle {
    match kind {
        0 => {
            let face = b.profile_spline(&ring(dice, 0.0, 30.0)).expect("outline");
            let solid = b.extrude(face, 40.0).expect("extruded");
            b.translate(solid, 0.0, 0.0, -20.0).expect("moved")
        }
        1 => {
            let face = b.profile_spline(&ring(dice, 40.0, 10.0)).expect("outline");
            let turn = dice.within(2.0, std::f64::consts::TAU);
            b.revolve_profile(face, ProfileAxis::Y, turn)
                .expect("turned")
        }
        _ => {
            let path = path(dice);
            let solid = bar(b, &path, [-14.0, 14.0, -8.0, 0.0], [0.5, 118.0]);
            b.translate(solid, -60.0, 0.0, 0.0).expect("moved")
        }
    }
}

// Value: protects=`separation_exceeds` decides as the measured separation on curved walls that are extruded, turned or swept from splines, closed ones too, from any side and down to near contact; fails_when=a box of a piece of a curve or face does not hold it (two bodies nearer than `eps` are proven apart: a false pass) or a pair that is apart is taken for a contact; why_new=the other tests decide at one gap, along one axis; seam=none; no_claim=the kernel's own distance is the smallest there is.
#[test]
fn a_block_nearing_a_curved_wall_is_apart_until_it_is_near() {
    let mut nearest = f64::INFINITY;
    for seed in 0..6 {
        let mut b = OcctBackend::new();
        let mut dice = Dice::new(seed as u64 + 77);
        let wall = curved(&mut b, &mut dice, seed % 3);
        let mut block = b.box3(6.0, 4.0, 3.0).expect("block");
        for x in [1.0, 2.5, 4.0] {
            let hole = b.cylinder(0.8, 2.0).expect("pocket");
            let hole = b.translate(hole, x, 2.0, 2.5).expect("moved");
            block = b.cut(block, hole).expect("drilled");
        }
        let block = b
            .rotate(
                block,
                dice.within(-1.0, 1.0),
                dice.within(-1.0, 1.0),
                0.3,
                dice.within(-3.0, 3.0),
            )
            .expect("turned");
        // Straight at a place near the middle, each time by almost the gap that is left.
        let way = [
            dice.within(-1.0, 1.0),
            dice.within(-1.0, 1.0),
            dice.within(-1.0, 1.0),
        ];
        let length = way.iter().map(|x| x * x).sum::<f64>().sqrt().max(1e-3);
        let aim = [dice.within(-20.0, 20.0), dice.within(-5.0, 5.0), 0.0];
        let mut far = 120.0;
        for step in 0..6 {
            let at = |k: usize| aim[k] + way[k] / length * far;
            let placed = b
                .locate(block, [0.0, 0.0, 1.0], 0.0, [at(0), at(1), at(2)])
                .expect("placed");
            let gap = b.separation(wall, placed).expect("measured");
            let case = format!("seed {seed}, step {step}, {gap} mm apart");
            let exceeds = |b: &mut OcctBackend, eps: f64| {
                let one = b.separation_exceeds(wall, placed, eps).expect("decided");
                let other = b.separation_exceeds(placed, wall, eps).expect("decided");
                assert_eq!(one, other, "{case}: at {eps}");
                one
            };
            assert!(!exceeds(&mut b, gap + 1e-6), "{case}: proven farther");
            if gap < 1e-5 {
                break;
            }
            assert!(exceeds(&mut b, 0.95 * gap), "{case}: taken for nearer");
            nearest = nearest.min(gap);
            far -= gap * dice.within(0.9, 1.0);
        }
    }
    assert!(nearest < 0.05, "the nearest was {nearest} mm away");
}

/// A plate with a rod, and the coil spring that stands on it round the rod. With `letters`, twelve are
/// engraved beside the coil.
fn coil_round_a_rod(b: &mut OcctBackend, letters: bool) -> [Handle; 2] {
    let plate = if letters {
        "cut(fuse(box(24mm, 24mm, 4mm), rod), move(extrude(text_profile(\"DATUM1234567\", 2mm), 1mm, datum_z()), 12mm, 1.5mm, 3.4mm))"
    } else {
        "fuse(box(24mm, 24mm, 4mm), rod)"
    };
    let source = format!(
        "struct Seat {{ d: Length }}
        fn main() {{
            let rod = move(cylinder(13mm, 32.5mm, datum_z()), 12mm, 12mm, 3.5mm);
            let base = {plate};
            let cap = box(24mm, 24mm, 4mm);
            let marker = cylinder(1mm, 1mm, datum_z());
            glue(provide(base.deck, Seat {{ d: 1mm }}, move(marker, 0mm, 0mm, 36mm)),
                 provide(cap.deck, Seat {{ d: 1mm }}, marker));
            let a = provide(base.spring_seat, Seat {{ d: 18mm }}, move(marker, 12mm, 12mm, 4mm));
            let b = provide(cap.spring_seat, Seat {{ d: 18mm }}, move(marker, 12mm, 12mm, 0mm));
            let guide = provide(base.spring_guide, Seat {{ d: 13mm }}, rod);
            spring(a, b, compression_spring(2mm, 16mm, 38mm, 6, spring_wire_dh), spring_rod(guide, 0.7mm));
            emit assembly(base, cap);
        }}"
    );
    let result = compile(&source);
    assert!(result.accepted(), "{:?}", result.diagnostics);
    let root = result.emits[0].shape.expect("a shape");
    let design = result.design.expect("a design").scoped_to(root);
    let graph = build_graph_for(&design, root);
    let solved = solve(&design, &graph);
    let poses = resolve_poses(&design, &graph, &solved);
    let pose = &poses.elements[0];
    let base = graph.parts[pose.members.a].shape;
    let (base, _) = lower_shape_to(&design, b, base).expect("the base");
    let mut scratch = Design::default();
    let coil = pose_geometry(&mut scratch, pose).expect("a coil");
    let (coil, _) = lower_shape_to(&scratch, b, coil).expect("the coil");
    let coil = b.translate(coil, 12.0, 12.0, 4.0).expect("placed");
    [base, coil]
}

// Value: protects=a coil round a rod is measured without a search among the pieces of its long wall, which finds nothing there and once took three quarters of the time, and letters beside it cost no more than a few looks each; fails_when=the search is tried on pairs it cannot tell apart, or its limit is lost; why_new=every spring machine became a third slower, and ten times in the tests; seam=piece_looks; no_claim=the time itself.
#[test]
fn a_coil_round_a_rod_needs_no_search() {
    for (letters, most) in [(false, 2500), (true, 6000)] {
        let mut b = OcctBackend::new();
        let [base, coil] = coil_round_a_rod(&mut b, letters);
        let before = piece_looks();
        let got = b.common_volume(base, coil);
        let want = by_reference(&mut b, base, coil);
        assert_eq!(bits(&got), bits(&want), "{got:?}, the kernel {want:?}");
        for up in [0.0, 1e-3, 0.5] {
            let coil = b.translate(coil, 0.0, 0.0, up).expect("lifted");
            let apart = b.separation_exceeds(base, coil, 1e-6).expect("decided");
            assert_eq!(apart, up > 0.0, "{up} mm above its seat");
        }
        let looks = piece_looks() - before;
        assert!(looks <= most, "letters {letters}: {looks} looks at pieces");
    }
}

// Value: protects=the box of every piece of a Bézier or B-spline curve and surface, with weights or
// without, whole or a part of it, extruded and turned, holds the piece; fails_when=the poles of a part
// (`part_poles`), the knots of a Bézier one (`bezier_knots`) or the weights are wrong: a pair that meets
// is then proven apart; why_new=no other test has a curve or surface with weights, and an answer that is
// wrong by a box is rare; seam=spline_outside; no_claim=that the boxes are tight.
// The hook reads the boxes of the C++ side (bounds.cpp). The Rust kernel bounds pieces in occt_classify::pieces.
#[cfg(not(feature = "rust-kernel"))]
#[test]
fn the_boxes_of_spline_pieces_hold_them() {
    let mut dice = Dice::new(5);
    let mut seen = [0; 4];
    for case in 0..600 {
        let rational = dice.below(2) == 1;
        let bezier = dice.below(2) == 1;
        let columns = [1, 2 + dice.below(4)][dice.below(2)];
        let rows = 2 + dice.below(6);
        let form = if columns == 1 { dice.below(3) as u8 } else { 0 };
        // Beside the Z axis, where a curve can be turned about it.
        let poles = (0..rows * columns)
            .map(|k| {
                let (i, j) = ((k / columns) as f64, (k % columns) as f64);
                let weight = if rational { dice.within(0.1, 6.0) } else { 1.0 };
                [
                    20.0 + 5.0 * i + dice.within(-4.0, 4.0),
                    8.0 * j + dice.within(-4.0, 4.0),
                    dice.within(-10.0, 10.0),
                    weight,
                ]
            })
            .collect();
        // Up to all but one of the poles there are knots inside, which leaves degree 1.
        let mut inner = |poles: usize| -> Vec<f64> {
            let n = if bezier { 0 } else { dice.below(poles - 1) };
            (0..n)
                .map(|i| (i as f64 + dice.within(0.1, 0.9)) / n as f64)
                .collect()
        };
        let inner = [
            inner(rows),
            if columns == 1 {
                Vec::new()
            } else {
                inner(columns)
            },
        ];
        let mut part = |end: f64| {
            let from = [0.0, dice.within(0.0, 0.6)][dice.below(2)];
            let to = [1.0, dice.within(from + 0.05, 1.0)][dice.below(2)];
            [end * from, end * to]
        };
        let part = match form {
            1 => [part(1.0), part(30.0)],
            2 => [part(6.0), part(1.0)],
            _ => [part(1.0), part(1.0)],
        };
        seen[usize::from(rational) + 2 * usize::from(inner.iter().all(Vec::is_empty))] += 1;
        let spline = TestSpline {
            poles,
            columns,
            inner,
            part,
            form,
        };
        let outside = spline_outside(&spline, 40).expect("measured");
        assert!(
            outside < 1e-9,
            "case {case}: {outside} mm outside: {spline:?}"
        );
    }
    assert!(seen.iter().all(|n| *n > 50), "{seen:?}");
}

/// `body` walked up to `wall` from above until it nearly touches, and then pushed into it a little: what
/// the two share and how far they are apart, bit for bit as the kernel says where no pair is left out.
/// How many pairs were left out.
fn as_by_reference(
    b: &mut OcctBackend,
    dice: &mut Dice,
    [wall, body]: [Handle; 2],
    aim: [f64; 3],
    what: &str,
) -> u64 {
    let way = [dice.within(-0.3, 0.3), dice.within(-0.3, 0.3), 1.0];
    let axis = [dice.within(-1.0, 1.0), dice.within(-1.0, 1.0), 0.3];
    let angle = dice.within(-0.4, 0.4);
    let place = |b: &mut OcctBackend, far: f64| {
        let at = [0, 1, 2].map(|k| aim[k] + way[k] * far);
        b.locate(body, axis, angle, at).expect("placed")
    };
    let mut far = 60.0;
    for _ in 0..12 {
        let placed = place(b, far);
        let gap = b.separation(wall, placed).expect("measured");
        if gap < 0.05 {
            break;
        }
        far -= 0.97 * gap;
    }
    let mut left_out = 0;
    for (into, meets) in [(0.0, false), (0.6, true)] {
        let placed = place(b, far - into);
        let case = format!("{what}, {into} mm on");
        let before = common_pairs_left_out();
        let got = b.common_volume(wall, placed);
        left_out += common_pairs_left_out() - before;
        let want = by_reference(b, wall, placed);
        assert_eq!(
            bits(&got),
            bits(&want),
            "{case}: {got:?}, the kernel {want:?}"
        );
        assert_eq!(got.expect("measured") > 1e-3, meets, "{case}");

        let got = b.separation(wall, placed);
        measure_gaps_by_reference(true);
        let want = b.separation(wall, placed);
        measure_gaps_by_reference(false);
        assert_eq!(
            bits(&got),
            bits(&want),
            "{case}: {got:?}, the kernel {want:?}"
        );
        let gap = got.expect("measured");
        let mut exceeds = |eps| b.separation_exceeds(wall, placed, eps).expect("decided");
        assert!(!exceeds(gap + 1e-6), "{case}: {gap} mm apart");
        assert_eq!(meets, gap < 1e-9, "{case}: {gap} mm apart");
        assert!(meets || exceeds(0.95 * gap), "{case}: {gap} mm apart");
    }
    left_out
}

// Value: protects=a letter of a font (walls over Bézier curves) on a long swept face, and small faces at
// a surface with weights, have the volume and the distance that the kernel gives with every pair;
// fails_when=a box of such a face does not hold it, so that a pair that meets is left out; why_new=the
// other tests here have neither a Bézier curve nor a weight; seam=measure_commons_by_reference,
// measure_gaps_by_reference, common_pairs_left_out; no_claim=the kernel's own answers.
#[test]
fn letters_and_rational_faces_are_measured_as_by_the_kernel() {
    let dir = common::scratch("near_pairs");
    let mut left_out = [0, 0];
    for seed in 0..2 {
        let mut b = OcctBackend::new();
        let mut dice = Dice::new(seed + 31);
        let path = path(&mut dice);
        let track = bar(&mut b, &path, [-14.0, 14.0, -8.0, 0.0], [0.5, 118.0]);
        let file = ["NotoSans-subset.ttf", "NotoSans-subset.otf"][seed as usize];
        let letter = raised(font_text(file, 6.0, "O"), 2.0);
        let letter = lower(&letter, &mut b).expect("a letter");
        let on = path.points[path.points.len() / 2];
        left_out[0] +=
            as_by_reference(&mut b, &mut dice, [track, letter], [on.0, on.1, on.2], file);

        // The rounds along the edges of this block have weights.
        let face = b
            .profile_spline(&ring(&mut dice, 0.0, 30.0))
            .expect("outline");
        let block = b.extrude(face, 20.0).expect("extruded");
        let round = b.fillet(block, 3.0).expect("rounded");
        let step = dir.join("round.step");
        b.write_step(round, &step).expect("a STEP file");
        let step = std::fs::read_to_string(&step).expect("read back");
        assert!(step.contains("RATIONAL_B_SPLINE_SURFACE"));
        let mut small = b.box3(6.0, 4.0, 3.0).expect("block");
        for x in [1.0, 2.5, 4.0] {
            let hole = b.cylinder(0.8, 4.0).expect("pocket");
            let hole = b.translate(hole, x, 2.0, -0.5).expect("moved");
            small = b.cut(small, hole).expect("drilled");
        }
        let edge = b.measure_bbox(round).expect("a box").max[0];
        left_out[1] += as_by_reference(
            &mut b,
            &mut dice,
            [round, small],
            [edge - 4.0, -2.0, 16.0],
            "rounded block",
        );
    }
    std::fs::remove_dir_all(&dir).expect("clean up");
    // (The Rust kernel does not count them.)
    assert!(
        cfg!(feature = "rust-kernel") || (left_out[0] > 300 && left_out[1] > 50),
        "{left_out:?}"
    );
}
