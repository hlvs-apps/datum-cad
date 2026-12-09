//! BATCHED pair queries (`GeometryBackend::pair_queries` / `pair_queries_until`) against the
//! real kernel. The OCCT backend answers a batch CONCURRENTLY — every query on a worker
//! thread, reading one context whose shapes share their TShapes (a placed operand is a
//! location on the arena shape, never a copy) — and every answer must be what the serial
//! calls give (`pair_query_serial`: `locate`, the measurement, the release) BIT FOR BIT, with
//! the same error messages, whatever thread computed it and in whatever order the threads
//! finished. A data race on a shared shape, a kernel result that depends on which threads are
//! free, or an answer stored at the wrong index shows up here as a differing answer.

use datum_core::geom::{
    pair_query_serial, GeometryBackend, GeometryResult, Handle, PairAnswer, PairMeasure, PairQuery,
    Placement,
};
use datum_occt::OcctBackend;

/// An answer as exact text: every value by its bits, every error by its message.
fn key(a: &PairAnswer) -> String {
    let f = |r: &GeometryResult<f64>| match r {
        Ok(v) => format!("{:016x}", v.to_bits()),
        Err(e) => format!("error: {}", e.message),
    };
    format!(
        "{} / {}",
        f(&a.first),
        a.then.as_ref().map_or("-".to_string(), f)
    )
}

fn block(b: &mut OcctBackend, at: [f64; 3], size: [f64; 3]) -> Handle {
    let h = b.box3(size[0], size[1], size[2]).expect("box");
    b.translate(h, at[0], at[1], at[2]).expect("move")
}

/// A scene of curved, B-spline, boolean and compound bodies, and a MIXED batch over it:
/// every measurement, placed and unplaced operands, poses apart, touching, overlapping and
/// nested, and queries that fail (a stale handle, one out of range, a placement that is no
/// rigid motion).
fn mixed_batch(b: &mut OcctBackend) -> Vec<PairQuery> {
    let cube = block(b, [0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let rod = b.cylinder(8.0, 20.0).expect("cylinder");
    let ball = b.sphere(12.0).expect("sphere");
    let bore = b.cylinder(4.0, 30.0).expect("bore");
    let bore = b.translate(bore, 5.0, 5.0, -5.0).expect("move");
    let tube = b.cut(cube, bore).expect("cut");
    let left = block(b, [0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let right = block(b, [5.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let pair = b.compound(&[left, right]).expect("compound");
    let wave = b
        .profile_spline(&[
            (0.0, 0.0),
            (8.0, 3.0),
            (16.0, -2.0),
            (24.0, 4.0),
            (12.0, 12.0),
        ])
        .expect("spline profile");
    let wave = b.extrude(wave, 6.0).expect("B-spline body");
    let big = block(b, [-40.0, -40.0, -40.0], [80.0, 80.0, 80.0]);
    // A handle released again (stale), and one past the arena's end.
    let mark = b.arena_mark();
    let gone = b.box3(1.0, 1.0, 1.0).expect("box");
    b.arena_truncate(mark).expect("truncate");
    let out_of_range = Handle((1 << 40) | 0xFFFF_FFF0);

    let bodies = [cube, rod, ball, tube, pair, wave, big];
    let poses = [
        None,
        Some(Placement {
            axis: [0.0, 0.0, 1.0],
            angle: 0.0,
            trans: [0.0, 0.0, 0.0],
        }),
        Some(Placement {
            axis: [0.0, 0.0, 1.0],
            angle: 0.0,
            trans: [10.0, 0.0, 0.0], // a face contact for the cube
        }),
        Some(Placement {
            axis: [1.0, 1.0, 0.0],
            angle: 0.7,
            trans: [3.0, -2.0, 4.0],
        }),
        Some(Placement {
            axis: [0.2, -1.0, 0.5],
            angle: 2.9,
            trans: [30.0, 25.0, -12.0],
        }),
        Some(Placement {
            axis: [0.0, 1.0, 0.0],
            angle: -1.3,
            trans: [12.0, 0.5, 2.0],
        }),
    ];
    let measures = [
        PairMeasure::Distance,
        PairMeasure::Separation,
        PairMeasure::CommonVolume,
        PairMeasure::SeparationThenCommon { apart_above: 1e-6 },
    ];
    let mut out = Vec::new();
    for (i, &a) in bodies.iter().enumerate() {
        for (j, &bb) in bodies.iter().enumerate() {
            // Not every combination: enough to cover every pair kind at every pose once.
            let a_at = poses[(i + 2 * j) % poses.len()];
            let b_at = if (i + j) % 3 == 0 {
                poses[(i * 5 + j) % poses.len()]
            } else {
                None
            };
            let measure = measures[(i + j) % measures.len()];
            out.push(PairQuery {
                a,
                a_at,
                b: bb,
                b_at,
                measure,
            });
            out.push(PairQuery {
                a,
                a_at: poses[(i + j + 3) % poses.len()],
                b: bb,
                b_at: None,
                measure: PairMeasure::SeparationThenCommon { apart_above: 1e-6 },
            });
        }
    }
    let rigid = poses[3];
    for measure in measures {
        out.push(PairQuery {
            a: gone,
            a_at: None,
            b: cube,
            b_at: None,
            measure,
        });
        out.push(PairQuery {
            a: cube,
            a_at: rigid,
            b: out_of_range,
            b_at: None,
            measure,
        });
        out.push(PairQuery {
            a: gone,
            a_at: rigid,
            b: cube,
            b_at: None,
            measure,
        });
        out.push(PairQuery {
            a: cube,
            a_at: Some(Placement {
                axis: [0.0, 0.0, 1.0],
                angle: f64::NAN,
                trans: [0.0; 3],
            }),
            b: rod,
            b_at: None,
            measure,
        });
        out.push(PairQuery {
            a: cube,
            a_at: None,
            b: rod,
            b_at: Some(Placement {
                axis: [0.0, 0.0, 0.0],
                angle: 0.5,
                trans: [1.0, 2.0, 3.0],
            }),
            measure,
        });
    }
    out
}

// Value: protects=a batch answered on the kernel's worker threads is the serial calls' answer
// bit for bit (values, which measurement ran, error messages), in input order, every time,
// and leaves the arena as it was; fails_when=two workers race on a shared TShape (a boolean
// or a classifier that writes into its operands), a result depends on which threads were
// free, an answer lands at another query's index, or the batch pushes placed copies it never
// releases; why_new=no kernel query ran concurrently on one context before; seam=OcctCtx::
// pair_query; no_claim=the speed of a batch.
#[test]
fn a_concurrent_batch_answers_exactly_as_the_serial_calls() {
    let mut b = OcctBackend::new();
    let queries = mixed_batch(&mut b);
    assert!(queries.len() > 100, "{}", queries.len());
    let len = b.arena_len();
    let serial: Vec<String> = queries
        .iter()
        .map(|q| key(&pair_query_serial(&mut b, q)))
        .collect();
    assert_eq!(
        b.arena_len(),
        len,
        "the serial calls release their placed copies"
    );
    // Some of every kind: apart, touching, overlapping, and errors of each operand.
    assert!(serial
        .iter()
        .any(|k| k.starts_with("error: geometry handle is stale")));
    assert!(serial
        .iter()
        .any(|k| k.starts_with("error: geometry handle out of range")));
    assert!(serial
        .iter()
        .any(|k| k.contains("locate: arguments must be finite")));
    assert!(serial
        .iter()
        .any(|k| k.contains("rotation axis must be non-zero")));
    assert!(serial
        .iter()
        .any(|k| k.ends_with(" / -") && !k.starts_with("error")));
    let overlapping = queries
        .iter()
        .zip(&serial)
        .filter(|(q, k)| {
            matches!(q.measure, PairMeasure::SeparationThenCommon { .. })
                && !k.ends_with(" / -")
                && !k.ends_with("0000000000000000")
        })
        .count();
    assert!(overlapping >= 5, "overlapping probes: {overlapping}");
    // Many rounds: a race shows as a differing answer in some round.
    for round in 0..8 {
        let batch: Vec<String> = b.pair_queries(&queries).iter().map(key).collect();
        for (i, (s, c)) in serial.iter().zip(&batch).enumerate() {
            assert_eq!(s, c, "round {round}, query {i}: {:?}", queries[i]);
        }
        assert_eq!(batch.len(), serial.len());
        assert_eq!(b.arena_len(), len, "a batch adds nothing to the arena");
    }
}

// Value: protects=a batch read up to its first stopping answer (the first collision) answers
// every query up to and including that one exactly as the serial calls, and anything it
// answers after it too; fails_when=the batch skips or mis-orders a query before the first
// stop (a collision found later than the serial loop finds it), or answers a query after it
// differently; why_new=the early stop is new; seam=pair_batch::answer_until; no_claim=how
// many queries after the stop are left unmeasured (scheduling).
#[test]
fn a_batch_read_until_the_first_collision_answers_everything_before_it() {
    let mut b = OcctBackend::new();
    let still = block(&mut b, [0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let moving = b.sphere(4.0).expect("sphere");
    // The ball approaches the block along x: apart, apart, …, then inside it (a collision
    // at x = 9), then more poses after it.
    let xs = [
        -20.0, -16.0, -12.0, -8.0, -5.0, -3.0, -2.5, -2.1, 9.0, 5.0, 2.0, -1.0, -30.0, 40.0,
    ];
    let queries: Vec<PairQuery> = xs
        .iter()
        .map(|&x| PairQuery {
            a: moving,
            a_at: Some(Placement {
                axis: [0.0, 0.0, 1.0],
                angle: 0.0,
                trans: [x, 5.0, 5.0],
            }),
            b: still,
            b_at: None,
            measure: PairMeasure::SeparationThenCommon { apart_above: 1e-6 },
        })
        .collect();
    let collides = |a: &PairAnswer| matches!(a.then, Some(Ok(v)) if v > 0.01);
    let serial: Vec<PairAnswer> = queries
        .iter()
        .map(|q| pair_query_serial(&mut b, q))
        .collect();
    let first = serial.iter().position(collides).expect("a collision");
    assert_eq!(first, 8);
    for _ in 0..8 {
        let batch = b.pair_queries_until(&queries, &collides);
        assert_eq!(batch.len(), queries.len());
        for (i, a) in batch.iter().enumerate() {
            match a {
                Some(a) => assert_eq!(key(a), key(&serial[i]), "query {i}"),
                None => assert!(i > first, "query {i} before the first collision skipped"),
            }
        }
    }
}
