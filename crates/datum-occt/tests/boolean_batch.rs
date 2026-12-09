//! The kernel's CONSTRUCTION BATCH (`GeometryBackend::booleans`) against the calls it stands
//! for (`cut` / `intersect`, made one by one): the same shapes BIT FOR BIT (their exact BRep
//! bytes), pushed into the same arena slots in the same order, and the same error messages,
//! on any number of threads — the booleans run concurrently on shapes they share.

use datum_core::geom::{boolean_serial, BooleanOp, GeometryBackend, GeometryResult, Handle};
use datum_occt::OcctBackend;

/// Shapes with curved faces, overlapping, apart, nested and sharing one operand, plus one
/// STALE handle (released by a truncate): every way a boolean can come out.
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

fn jobs(s: &[Handle], gone: Handle) -> Vec<(BooleanOp, Handle, Handle)> {
    let [block, rod, ball, far, inner, holed] = s[..] else {
        unreachable!()
    };
    use BooleanOp::{Cut, Intersect};
    vec![
        (Cut, block, rod),
        (Intersect, block, ball),
        (Cut, ball, block),
        (Intersect, block, far), // nothing in common: whatever the kernel says, the batch too
        (Cut, block, inner),
        (Intersect, inner, block),
        (Cut, inner, block),
        (Intersect, holed, ball),
        (Cut, block, block),
        (Cut, gone, block),
        (Intersect, block, gone),
        (Cut, rod, holed),
        (Intersect, rod, holed),
        (Cut, block, rod), // a pair twice
    ]
}

/// Each result as its arena slot and exact BRep bytes, or its error message.
type Outcome = Vec<Result<(usize, Vec<u8>), String>>;

fn outcome(b: &mut OcctBackend, r: &[GeometryResult<Handle>]) -> Outcome {
    r.iter()
        .map(|h| match h {
            Ok(h) => Ok((
                h.0 & 0xFFFF_FFFF,
                b.exact_brep_bytes(*h)
                    .unwrap_or_else(|e| e.message.into_bytes()),
            )),
            Err(e) => Err(e.message.clone()),
        })
        .collect()
}

#[test]
fn booleans_are_the_serial_calls_bit_for_bit() {
    // The serial calls on one backend…
    let mut serial_b = OcctBackend::new();
    let (s, gone) = shapes(&mut serial_b);
    let jobs_s = jobs(&s, gone);
    let serial: Vec<_> = jobs_s
        .iter()
        .map(|&(op, x, y)| boolean_serial(&mut serial_b, op, x, y))
        .collect();
    let want = outcome(&mut serial_b, &serial);
    assert!(want.iter().any(Result::is_err), "a stale operand fails");
    assert!(want.iter().filter(|r| r.is_ok()).count() >= 8);
    let len = serial_b.arena_len();
    // …and the batch on a backend built the same way, its operands fresh as the serial
    // calls found theirs, then again on any number of threads.
    let mut b = OcctBackend::new();
    let (s, gone) = shapes(&mut b);
    let jobs_b = jobs(&s, gone);
    let mark = b.arena_mark();
    let before = b.arena_len();
    for threads in [8, 1, 2, 3] {
        let got = b.booleans_on(&jobs_b, threads);
        assert_eq!(outcome(&mut b, &got), want, "{threads} threads");
        assert_eq!(
            b.arena_len(),
            len,
            "{threads} threads: one shape per success"
        );
        b.arena_truncate(mark).expect("truncate");
    }
    // The trait method (on the process's threads) and an empty batch.
    let got = b.booleans(&jobs_b);
    assert_eq!(outcome(&mut b, &got), want);
    b.arena_truncate(mark).expect("truncate");
    assert!(b.booleans(&[]).is_empty());
    assert_eq!(b.arena_len(), before, "an empty batch builds nothing");
}
