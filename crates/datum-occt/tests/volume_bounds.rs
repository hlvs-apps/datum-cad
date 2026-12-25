//! The volume check of the booleans a part is built with. The lowering's booleans
//! (`GeometryBackend::construct`) do not measure the volume of every intermediate solid: they
//! bound it from the shares of its faces, most of which were taken over from an operand. The
//! verdict has to be the one the measured volumes give, and `volume` has to return what it always
//! did, bit for bit.

use datum_core::geom::{lower, BooleanOp, GeometryBackend, Handle};
use datum_core::pipeline::compile;
use datum_occt::OcctBackend;
#[cfg(not(feature = "rust-kernel"))]
use datum_occt::{boolean_volume_allowed, check_boolean_volume};

fn backend() -> OcctBackend {
    let mut b = OcctBackend::new();
    b.set_geom_cache_dir(None);
    b.set_parallel_lowering(false);
    b
}

/// The solid `expression` builds.
fn solid(b: &mut OcctBackend, expression: &str) -> Handle {
    let r = compile(&format!("fn main() {{ process fdm; emit {expression}; }}"));
    assert!(r.accepted(), "{:?}", r.diagnostics);
    lower(&r.design.expect("a design"), b).expect("lowered")
}

/// The volume of `h` lies within its bounds, which are narrow, and is the integral over the shape
/// alone, bit for bit (a batch measures its shapes anew).
fn check(b: &mut OcctBackend, h: Handle, what: &str) {
    let (low, high) = b
        .volume_bounds(h)
        .unwrap_or_else(|| panic!("{what}: no bounds"));
    assert!(high - low <= 1e-6 * high, "{what}: {low} to {high}");
    let volume = b.volume(h).expect("volume");
    assert!(
        low <= volume && volume <= high,
        "{what}: {volume} of {low} to {high}"
    );
    // (A bound is twice its error to either side: the integral is not off by more than that. A
    // volume that was measured already is its own bound.)
    let off = b.volume_error(h).expect("error");
    assert!(
        low == high || off <= (high - low) / 4.0,
        "{what}: {off} of {}",
        high - low
    );
    let again = b.shape_measures_on(&[h], 1)[0]
        .volume
        .clone()
        .expect("volume");
    assert_eq!(
        volume.to_bits(),
        again.to_bits(),
        "{what}: {volume} or {again}"
    );
}

// Value: protects=the bounds hold and `volume` returns the bits it always did, through chains of cuts and fuses whose operands are primitives, printed threads, moved, turned, mirrored and copied shapes, lofts and sweeps: a face's share is reused only where the face is the same one; fails_when=a share is taken for another face or moved wrongly (the volume leaves its bounds), or the bound is stored as the volume (other bits); why_new=the volume used to be measured after every boolean; seam=GeometryBackend::construct / volume_bounds; no_claim=none
#[test]
fn a_bounded_volume_is_the_measured_one() {
    let b = &mut backend();
    let mut body = solid(b, "box(60mm, 40mm, 12mm)");
    let thread = solid(b, "printed_thread_hole(8mm, 1.25mm, 14mm)");
    let round = solid(b, "sphere(9mm)");
    let loft = solid(
        b,
        "loft([rect_profile(12mm, 6mm), circle_profile(5mm)], 16mm, datum_z())",
    );
    let bend = solid(b, "sweep(circle_profile(4mm), arc_path(12mm, 90deg))");
    let step = |b: &mut OcctBackend, op, parts: &[Handle], what: &str| {
        let built = b.construct(op, parts).expect(what);
        for &h in parts[1..].iter().chain([&built]) {
            check(b, h, what);
        }
        built
    };
    for k in 0..2 {
        let x = 10.0 + 18.0 * f64::from(k);
        let at = b.translate(thread, x, 12.0, -1.0).expect("move");
        body = step(b, BooleanOp::Cut, &[body, at], "a thread hole");
        let turned = b.rotate(at, 0.0, 0.0, 1.0, 0.3).expect("turn");
        let turned = b.translate(turned, 3.0, 13.0, 0.0).expect("move");
        body = step(b, BooleanOp::Cut, &[body, turned], "a turned thread hole");
    }
    let boss = b.translate(round, 5.0, 35.0, 12.0).expect("move");
    let ridge = b.translate(loft, 30.0, 3.0, 5.0).expect("move");
    let handle = b.translate(bend, 40.0, 35.0, 10.0).expect("move");
    body = step(b, BooleanOp::Fuse, &[body, boss, ridge, handle], "a weld");
    // The faces of a mirror image are turned inside out.
    let other = b.mirror(body, 1.0, 0.0, 0.0).expect("mirror");
    let other = b.translate(other, 10.0, 0.0, 0.0).expect("move");
    let both = step(b, BooleanOp::Fuse, &[body, other], "with its mirror image");
    let window = b.box3(50.0, 60.0, 9.0).expect("box");
    let window = b
        .locate(window, [0.0, 0.0, 1.0], 0.2, [-20.0, -5.0, 2.0])
        .expect("locate");
    step(b, BooleanOp::Intersect, &[both, window], "a clip");
}

// Value: protects=`construct` returns the shape and the error of the boolean it stands for; fails_when=it builds, names or refuses anything else; why_new=new; seam=GeometryBackend::construct; no_claim=none
#[test]
fn a_construction_is_the_boolean_it_stands_for() {
    let b = &mut backend();
    let plate = b.box3(20.0, 20.0, 5.0).expect("box");
    let pin = b.cylinder(6.0, 9.0).expect("cylinder");
    let pin = b.translate(pin, 9.0, 9.0, -1.0).expect("move");
    for (op, plain) in [
        (BooleanOp::Cut, b.cut(plate, pin)),
        (BooleanOp::Intersect, b.intersect(plate, pin)),
        (BooleanOp::Fuse, b.fuse_many(&[plate, pin])),
    ] {
        let plain = plain.expect("plain");
        let built = b.construct(op, &[plate, pin]).expect("built");
        assert_eq!(
            b.exact_brep_bytes(built).expect("bytes"),
            b.exact_brep_bytes(plain).expect("bytes"),
            "{op:?}"
        );
        assert_eq!(
            b.volume(built).map(f64::to_bits).ok(),
            b.volume(plain).map(f64::to_bits).ok(),
            "{op:?}"
        );
    }
    let gone = Handle(1 << 20);
    assert_eq!(
        b.construct(BooleanOp::Cut, &[plate, gone])
            .map_err(|e| e.message),
        b.cut(plate, gone).map_err(|e| e.message)
    );
}

// Value: protects=the bounds never pass a result that the measured volumes refuse, whatever those are within the bounds, on 200 000 made-up booleans near the limits; fails_when=a margin of `volume_allowed` is dropped or the allowed range differs from `require_volume`'s; why_new=new; seam=boolean_volume_allowed / check_boolean_volume; no_claim=that the bounds hold (the test above)
// (The Rust side measures the volume of each result and bounds none.)
#[cfg(not(feature = "rust-kernel"))]
#[test]
fn bounds_pass_nothing_that_the_volumes_refuse() {
    let mut state = 0x2545_f491_4f6c_dd1d_u64;
    // In [0, 1).
    let mut random = move || {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        (state >> 11) as f64 / (1u64 << 53) as f64
    };
    let (mut passed, mut refused) = (0, 0);
    for _ in 0..200_000 {
        let kind = (random() * 3.0) as u8;
        let operands = [100.0 * random(), 100.0 * random()];
        let sum: f64 = operands.iter().sum();
        // At one of the two limits, or anywhere, off by up to a few tolerances.
        let limits = match kind {
            0 => [(operands[0] - operands[1]).max(0.0), operands[0]],
            1 => [operands[0].max(operands[1]), sum],
            _ => [0.0, operands[0].min(operands[1])],
        };
        let off = 4e-6 * sum * (random() - 0.5);
        let result = limits[usize::from(random() < 0.5)] + off;
        let error = 1e-6 * sum * random() * random() * random();
        let bounds = |v: f64| (v, error);
        let given = [bounds(operands[0]), bounds(operands[1])];
        if !boolean_volume_allowed(kind, &given, bounds(result)) {
            refused += 1;
            continue;
        }
        passed += 1;
        for corner in 0..8 {
            let at = |v: f64, bit: i32| {
                let side = if corner >> bit & 1 == 1 { 2.0 } else { -2.0 };
                (v + side * error, error)
            };
            let measured = check_boolean_volume(
                kind,
                &[at(operands[0], 0), at(operands[1], 1)],
                at(result, 2),
            );
            assert!(
                measured.is_ok(),
                "{kind} {operands:?} {result} within {error}: {measured:?}"
            );
        }
    }
    assert!(
        passed > 20_000 && refused > 20_000,
        "{passed} and {refused}"
    );
}
