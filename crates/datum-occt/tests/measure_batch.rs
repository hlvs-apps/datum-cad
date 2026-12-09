//! The kernel's MEASUREMENT BATCHES (`cut_measures`, `shape_measures`) against the calls they
//! stand for, made one by one: the same values bit for bit and the same errors, on any
//! number of threads, and the arena left as it was.

use datum_core::geom::{cut_measure_serial, GeometryBackend, GeometryResult, Handle, VolumeArea};
use datum_occt::OcctBackend;

/// A measurement as exact bits (or its error text): `PartialEq` on `f64` would let `0.0`
/// stand for `-0.0`.
type Bits = Result<u64, String>;

fn bits(r: &GeometryResult<f64>) -> Bits {
    r.as_ref().map(|v| v.to_bits()).map_err(|e| e.to_string())
}

fn measure_bits(m: &VolumeArea) -> (Bits, Bits) {
    (bits(&m.volume), bits(&m.area))
}

fn cut_bits(r: &[GeometryResult<VolumeArea>]) -> Vec<Result<(Bits, Bits), String>> {
    r.iter()
        .map(|m| m.as_ref().map(measure_bits).map_err(|e| e.to_string()))
        .collect()
}

/// Shapes with curved faces, overlapping, apart and nested, plus one STALE handle (released
/// by a truncate): every way a measurement can come out.
fn shapes(b: &mut OcctBackend) -> (Vec<Handle>, Handle) {
    let block = b.box3(30.0, 20.0, 10.0).expect("box");
    let rod = b.cylinder(8.0, 40.0).expect("cylinder");
    let rod = b.translate(rod, 10.0, 10.0, -5.0).expect("move");
    let ball = b.sphere(12.0).expect("sphere");
    let ball = b.translate(ball, 28.0, 18.0, 9.0).expect("move");
    let far = b.box3(5.0, 5.0, 5.0).expect("box");
    let far = b.translate(far, 100.0, 0.0, 0.0).expect("move");
    let inner = b.box3(2.0, 2.0, 2.0).expect("box");
    let inner = b.translate(inner, 4.0, 4.0, 4.0).expect("move");
    let holed = b.cut(block, rod).expect("cut");
    let mark = b.arena_mark();
    let gone = b.box3(1.0, 1.0, 1.0).expect("box");
    b.arena_truncate(mark).expect("truncate");
    (vec![block, rod, ball, far, inner, holed], gone)
}

#[test]
fn cut_measures_are_the_serial_calls_bit_for_bit() {
    let mut b = OcctBackend::new();
    let (s, gone) = shapes(&mut b);
    let [block, rod, ball, far, inner, holed] = s[..] else {
        unreachable!()
    };
    let pairs = vec![
        (block, rod),
        (block, ball),
        (ball, block),
        (block, far),
        (block, inner),
        (inner, block), // nothing left: whatever the kernel says, the batch says too
        (holed, ball),
        (block, block),
        (gone, block),
        (block, gone),
        (rod, holed),
    ];
    let serial: Vec<_> = pairs
        .iter()
        .map(|&(x, y)| cut_measure_serial(&mut b, x, y))
        .collect();
    assert!(serial.iter().any(|m| m.is_err()), "a stale operand fails");
    let len = b.arena_len();
    for threads in [1, 2, 8] {
        let batch = b.cut_measures_on(&pairs, threads);
        assert_eq!(cut_bits(&batch), cut_bits(&serial), "{threads} threads");
        assert_eq!(b.arena_len(), len, "the batch keeps no shape");
    }
    // The trait method (on the process's threads) and an empty batch.
    assert_eq!(cut_bits(&b.cut_measures(&pairs)), cut_bits(&serial));
    assert!(b.cut_measures(&[]).is_empty());
}

#[test]
fn shape_measures_are_the_serial_calls_bit_for_bit() {
    let mut b = OcctBackend::new();
    let (mut s, gone) = shapes(&mut b);
    s.push(gone);
    s.push(s[0]); // a shape twice
    let serial: Vec<_> = s
        .iter()
        .map(|&h| VolumeArea {
            volume: b.volume(h),
            area: b.surface_area(h),
        })
        .collect();
    assert!(
        serial.iter().any(|m| m.volume.is_err()),
        "a stale shape fails"
    );
    let want: Vec<_> = serial.iter().map(measure_bits).collect();
    let len = b.arena_len();
    for threads in [1, 3, 8] {
        let batch = b.shape_measures_on(&s, threads);
        let got: Vec<_> = batch.iter().map(measure_bits).collect();
        assert_eq!(got, want, "{threads} threads");
        assert_eq!(b.arena_len(), len);
    }
    let got: Vec<_> = b.shape_measures(&s).iter().map(measure_bits).collect();
    assert_eq!(got, want);
    assert!(b.shape_measures(&[]).is_empty());
}
