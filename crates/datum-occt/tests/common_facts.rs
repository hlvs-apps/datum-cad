//! The shim's OPERAND FACTS for common volumes (`SolidFacts` in `shim.cpp`) against measuring
//! every common without them: the same volumes, bit for bit, with the same errors.
//!
//! A common's boolean classifies an infinite point against every solid of its arguments
//! (OCCT's inverted-solid check), and its B16 test measures both operands' volumes. The facts
//! keep both per exact shape — for one `common_volume` call, one batch of pair queries and one
//! `exact_pairs` batch — and switch the boolean's own check off when every argument solid is
//! known not to be inverted. Here every measurement is made twice: with the facts (the
//! default) and without them (`datum_occt::measure_commons_by_reference`), over overlapping
//! (the B16 path: an overlap of at least half the smaller operand), touching, apart and nested
//! pairs of planar, curved and B-spline solids, compounds (solid by solid, overlapping members
//! fused first), placed operands, and an INVERTED solid (every face reversed), whose check the
//! facts must leave to the boolean.

#[macro_use]
#[path = "../../datum-cli/tests/in_parts/mod.rs"]
mod in_parts;

use datum_core::geom::{
    pair_query_serial, GeometryBackend, GeometryResult, Handle, PairAnswer, PairMeasure, PairQuery,
    Placement,
};
use datum_occt::OcctBackend;

/// A measurement's exact outcome: the value's bits, or the error message.
fn bits(r: &GeometryResult<f64>) -> Result<u64, String> {
    r.as_ref().map(|v| v.to_bits()).map_err(|e| e.to_string())
}

/// A pair answer as exact text.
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

/// `h` turned inside out: every face of its description reversed (its loops run the other
/// way round, so each face keeps its boundary), rebuilt.
fn inverted(b: &mut OcctBackend, h: Handle) -> Handle {
    let mut d = b.describe_brep(h).expect("describe");
    for f in &mut d.faces {
        f.reversed = !f.reversed;
        for l in &mut f.loops {
            l.coedges.reverse();
            for c in &mut l.coedges {
                c.reversed = !c.reversed;
            }
        }
    }
    b.brep_rebuild(&d).expect("rebuild")
}

/// The bodies measured against each other, each within ~20 mm of the origin.
fn bodies(b: &mut OcctBackend) -> Vec<(&'static str, Handle)> {
    let cube = block(b, [0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let rod = b.cylinder(8.0, 20.0).expect("cylinder");
    let ball = b.sphere(12.0).expect("sphere");
    let bore = b.cylinder(4.0, 30.0).expect("bore");
    let bore = b.translate(bore, 5.0, 5.0, -5.0).expect("move");
    let tube = b.cut(cube, bore).expect("cut");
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
    // A compound of members that overlap each other (fused before they are summed) and one of
    // members apart from each other (solid by solid).
    let left = block(b, [0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let right = block(b, [5.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let union = b.compound(&[left, right]).expect("compound");
    let a = block(b, [-6.0, 0.0, 0.0], [4.0, 4.0, 4.0]);
    let c = block(b, [2.0, 2.0, 2.0], [3.0, 3.0, 3.0]);
    let d = b.cylinder(3.0, 6.0).expect("cylinder");
    let d = b.translate(d, 12.0, 4.0, 1.0).expect("move");
    let spread = b.compound(&[a, c, d]).expect("compound");
    let inside_out = inverted(b, cube);
    vec![
        ("cube", cube),
        ("rod", rod),
        ("ball", ball),
        ("tube", tube),
        ("wave", wave),
        ("union", union),
        ("spread", spread),
        ("inside-out cube", inside_out),
    ]
}

/// The poses a moving body is measured at: none, a face contact, overlapping turns, apart.
fn poses() -> Vec<Option<Placement>> {
    vec![
        None,
        Some(Placement {
            axis: [0.0, 0.0, 1.0],
            angle: 0.0,
            trans: [10.0, 0.0, 0.0],
        }),
        Some(Placement {
            axis: [1.0, 1.0, 0.0],
            angle: 0.7,
            trans: [3.0, -2.0, 4.0],
        }),
        Some(Placement {
            axis: [0.0, 1.0, 0.0],
            angle: -1.3,
            trans: [2.0, 0.5, 2.0],
        }),
        Some(Placement {
            axis: [0.2, -1.0, 0.5],
            angle: 2.9,
            trans: [30.0, 25.0, -12.0],
        }),
    ]
}

/// `common_volume` of `a` (placed at `at`) and `b` on this thread, with the facts or not.
fn common(
    b: &mut OcctBackend,
    a: Handle,
    at: Option<Placement>,
    o: Handle,
    reference: bool,
) -> Result<u64, String> {
    let mark = b.arena_mark();
    let a = match at {
        Some(p) => b.locate(a, p.axis, p.angle, p.trans).expect("placed"),
        None => a,
    };
    datum_occt::measure_commons_by_reference(reference);
    let v = bits(&b.common_volume(a, o));
    datum_occt::measure_commons_by_reference(false);
    b.arena_truncate(mark).expect("release");
    v
}

// Value: protects=a common volume measured with the operand facts (the boolean's inverted-solid
// check switched off when every argument solid is known not to be inverted, operand volumes
// kept) is the value measured without them, bit for bit, also for an inverted solid and for
// compounds whose solids meet in several pairs; fails_when=the facts skip the check of a solid
// that IS inverted, key a fact by less than the exact shape (a placed operand answered by the
// unplaced one's volume), or the switched-off check changes anything else in the boolean;
// why_new=the facts are new; seam=OcctCtx::common_volume; no_claim=the batches (the tests
// below).
#[test]
fn a_common_measured_with_the_facts_is_the_common_measured_without() {
    let mut b = OcctBackend::new();
    let bodies = bodies(&mut b);
    let poses = poses();
    let (mut skipped, mut overlaps, mut measured) = (0u64, 0usize, 0usize);
    for &(na, a) in &bodies {
        for &(nb, o) in &bodies {
            for &at in &poses {
                let before = datum_occt::common_checks_skipped();
                let with = common(&mut b, a, at, o, false);
                let used = datum_occt::common_checks_skipped() - before;
                let without = common(&mut b, a, at, o, true);
                assert_eq!(with, without, "{na} at {at:?} against {nb}");
                // Every boolean of a single solid against the inverted one keeps its check (a
                // compound's overlapping members are fused by booleans of their own first).
                let single = |n: &str| n != "union" && n != "spread";
                if (na == "inside-out cube" || nb == "inside-out cube") && single(na) && single(nb)
                {
                    assert_eq!(
                        used, 0,
                        "{na} against {nb}: an inverted solid's check skipped"
                    );
                }
                skipped += used;
                measured += 1;
                if matches!(with, Ok(v) if f64::from_bits(v) > 1e-6) {
                    overlaps += 1;
                }
            }
        }
    }
    // The facts were used, and the measurements cover real overlaps (the B16 path).
    // (The Rust kernel checks no boolean against its operands, so there is none to skip.)
    assert!(
        !cfg!(feature = "opencascade") || skipped > 100,
        "{skipped} of {measured} booleans skipped the check"
    );
    assert!(overlaps > 40, "{overlaps} overlaps of {measured}");
}

// Value: protects=a batch of pair queries over one still body, whose facts its queries share
// (the still body's solids checked and measured once for the batch), answers exactly as the
// serial calls measured without facts; fails_when=a fact from one query leaks into another
// whose operand differs (a placed copy answered by the unplaced shape's fact), or a fact is
// read before it is computed; why_new=the batch's facts are new; seam=pair_batch::answer_until;
// no_claim=the speed of a batch.
check_in_parts!(
    a_batch_sharing_its_facts_answers_as_the_serial_calls_without_them,
    batch_answers_as_serial
);

/// The moving bodies at two poses each (a placed copy never answered by the other's facts)
/// against a quarter of the still ones: a batch per part, each with facts of its own to compute
/// while its first queries already wait for them.
fn batch_answers_as_serial(part: usize, parts: usize) {
    const PAIRS: usize = 12;
    let mut b = OcctBackend::new();
    let bodies = bodies(&mut b);
    let quarters: Vec<_> = bodies.chunks(bodies.len().div_ceil(4)).collect();
    assert_eq!(parts, PAIRS * quarters.len(), "one batch per part");
    let (k, still) = (part % PAIRS, quarters[part / PAIRS]);
    let mut queries = Vec::new();
    for &(_, still) in still {
        for &(_, moving) in &bodies {
            for pose in [k, k + PAIRS] {
                let t = 0.5 * pose as f64;
                queries.push(PairQuery {
                    a: moving,
                    a_at: Some(Placement {
                        axis: [0.3, 1.0, 0.2],
                        angle: 0.15 * t,
                        trans: [-8.0 + 1.5 * t, 0.5, 1.0],
                    }),
                    b: still,
                    b_at: None,
                    measure: if k.is_multiple_of(3) {
                        PairMeasure::CommonVolume
                    } else {
                        PairMeasure::SeparationThenCommon { apart_above: 1e-6 }
                    },
                });
            }
        }
    }
    datum_occt::measure_commons_by_reference(true);
    let serial: Vec<String> = queries
        .iter()
        .map(|q| key(&pair_query_serial(&mut b, q)))
        .collect();
    datum_occt::measure_commons_by_reference(false);
    // (A common that was measured: alone, or after a separation that did not decide.)
    let common = |answer: &String| {
        let alone = k.is_multiple_of(3);
        let common = if alone {
            answer.strip_suffix(" / -")
        } else {
            answer.split(" / ").nth(1)
        };
        common.is_some_and(|c| c != "-" && c != "0000000000000000")
    };
    let overlapping = serial.iter().filter(|a| common(a)).count();
    assert!(overlapping > 10, "overlapping probes: {overlapping}");
    let batch: Vec<String> = b.pair_queries(&queries).iter().map(key).collect();
    for (i, (s, c)) in serial.iter().zip(&batch).enumerate() {
        assert_eq!(s, c, "pose {k}, query {i}: {:?}", queries[i]);
    }
}

// Value: protects=an exact-pairs batch, whose facts its pairs share (a body in several pairs
// checked once), measures every common as the serial calls without facts, on one thread and on
// several; fails_when=the batch's facts mix up two operands, or a pair reads a fact another
// thread is still computing; why_new=the batch's facts are new; seam=OcctCtx::exact_pairs;
// no_claim=the separations (not changed).
#[test]
fn an_exact_pairs_batch_sharing_its_facts_measures_as_the_serial_calls_without_them() {
    let mut b = OcctBackend::new();
    // The kernel batch itself, not the exact-pair memo: no persistent cache answers a pair.
    b.set_geom_cache_dir(None);
    let bodies = bodies(&mut b);
    let mut pairs = Vec::new();
    for &(_, x) in &bodies {
        for &(_, y) in &bodies {
            pairs.push((x, y, false));
        }
    }
    datum_occt::measure_commons_by_reference(true);
    let serial: Vec<Result<u64, String>> = pairs
        .iter()
        .map(|&(x, y, _)| bits(&b.common_volume(x, y)))
        .collect();
    datum_occt::measure_commons_by_reference(false);
    for threads in [1, 4] {
        let batch = b.exact_pairs_on(&pairs, 1e-6, threads);
        for (i, (s, p)) in serial.iter().zip(&batch).enumerate() {
            let c = p.common.as_ref().map(bits).expect("measured");
            assert_eq!(s, &c, "{threads} threads, pair {i}");
        }
    }
}

// Value: protects=the interference of a compound's solids (every pair, a solid in many pairs)
// measured with the call's facts is the interference without them; fails_when=the facts answer
// one solid's check or volume for another; why_new=the facts are new; seam=OcctCtx::
// interference_within; no_claim=the centres' use upstream.
#[test]
fn an_interference_measured_with_the_facts_is_the_interference_without() {
    let mut b = OcctBackend::new();
    let bodies = bodies(&mut b);
    // The inverted solid is left out: its common with the pile's other solids is an error.
    let all: Vec<Handle> = bodies
        .iter()
        .filter(|&&(n, _)| n != "inside-out cube")
        .map(|&(_, h)| h)
        .collect();
    let pile = b.compound(&all).expect("compound");
    let text = |r: GeometryResult<Vec<datum_core::geom::SolidOverlap>>| match r {
        Ok(v) => v
            .iter()
            .map(|o| {
                format!(
                    "{:016x} {:016x} {:016x} {:016x} {:?} {:?}",
                    o.volume.to_bits(),
                    o.at[0].to_bits(),
                    o.at[1].to_bits(),
                    o.at[2].to_bits(),
                    o.a,
                    o.b
                )
            })
            .collect::<Vec<_>>(),
        Err(e) => vec![format!("error: {e}")],
    };
    let with = text(b.interference_within(pile));
    datum_occt::measure_commons_by_reference(true);
    let without = text(b.interference_within(pile));
    datum_occt::measure_commons_by_reference(false);
    assert!(with.len() > 5, "{with:?}");
    assert_eq!(with, without);
}

/// An imported STL mesh of a ball of radius 12 (a compound of triangle faces, no solid:
/// measured by the solid its faces bound, which `common_volume` builds anew on every call), a
/// box cutting into one side of it and a rod through the other.
fn mesh_scene(b: &mut OcctBackend) -> (Handle, Handle, Handle) {
    let ball = b.sphere(24.0).expect("sphere");
    let path = std::env::temp_dir().join(format!(
        "datum_common_facts_ball_{}.stl",
        std::process::id()
    ));
    b.write_stl(ball, &path, 0.5).expect("stl");
    let mesh = b.import_stl(&path).map(|(h, _)| h);
    let _ = std::fs::remove_file(&path);
    let cube = block(b, [6.0, -5.0, -5.0], [10.0, 10.0, 10.0]);
    let rod = b.cylinder(6.0, 30.0).expect("rod");
    let rod = b.translate(rod, -10.0, 0.0, -15.0).expect("move");
    (mesh.expect("imported mesh"), cube, rod)
}

// Value: protects=a batch's facts hold only the shapes its queries share — a mesh's solids
// (new on every call) and an operand placed for one query go into that call's own facts — so a
// batch over an imported STL keeps no solid per query alive until it ends, and answers exactly
// as the serial calls without facts; fails_when=a query's mesh solids or placed operand land in
// the batch's facts (their number then grows with the batch), or the call's own facts change an
// answer; why_new=the batch facts kept every query's mesh solids (review: about 1.1 MB per query
// for a 20k-triangle STL); seam=pair_batch::answer_until, OcctCtx::exact_pairs;
// no_claim=the memory of the call's own facts (dropped with the call).
#[test]
fn a_batch_over_a_mesh_keeps_only_the_shapes_its_queries_share() {
    let mut b = OcctBackend::new();
    // The kernel batch itself, not the exact-pair memo: no persistent cache answers a pair
    // (a remembered pair is not measured, and its batch's facts are then the last batch's).
    b.set_geom_cache_dir(None);
    let (mesh, cube, rod) = mesh_scene(&mut b);
    let at = |k: usize| {
        Some(Placement {
            axis: [0.0, 0.0, 1.0],
            angle: 0.05 * k as f64,
            trans: [0.25 * k as f64, 0.0, 0.0],
        })
    };
    let queries = |n: usize| -> Vec<PairQuery> {
        (0..n)
            .flat_map(|k| {
                [
                    // the mesh placed, against the box and the rod as they are
                    PairQuery {
                        a: mesh,
                        a_at: at(k),
                        b: cube,
                        b_at: None,
                        measure: PairMeasure::CommonVolume,
                    },
                    PairQuery {
                        a: mesh,
                        a_at: at(k),
                        b: rod,
                        b_at: None,
                        measure: PairMeasure::SeparationThenCommon { apart_above: 1e-6 },
                    },
                    // the mesh as it is, against the box placed and as it is
                    PairQuery {
                        a: cube,
                        a_at: at(k),
                        b: mesh,
                        b_at: None,
                        measure: PairMeasure::CommonVolume,
                    },
                    PairQuery {
                        a: mesh,
                        a_at: None,
                        b: cube,
                        b_at: None,
                        measure: PairMeasure::CommonVolume,
                    },
                ]
            })
            .collect()
    };
    let all = queries(8);
    datum_occt::measure_commons_by_reference(true);
    let serial: Vec<String> = all
        .iter()
        .map(|q| key(&pair_query_serial(&mut b, q)))
        .collect();
    datum_occt::measure_commons_by_reference(false);
    let overlapping = serial
        .iter()
        .filter(|k| !k.contains("error") && !k.starts_with("0000000000000000"))
        .count();
    assert!(overlapping >= 16, "{serial:?}");
    let mut held = Vec::new();
    for n in [1, 8] {
        let batch: Vec<String> = b.pair_queries(&all[..4 * n]).iter().map(key).collect();
        held.push(datum_occt::last_operand_facts_shapes());
        for (i, (s, c)) in serial.iter().zip(&batch).enumerate() {
            assert_eq!(s, c, "{n} rounds, query {i}: {:?}", all[i]);
        }
    }
    // The batch's facts hold the box's and the rod's solids, whatever the number of queries.
    // (The Rust kernel has no facts of a batch.)
    if !!cfg!(feature = "opencascade") {
        assert_eq!(held, [2, 2], "shapes the batch's facts held");
    }
    // An exact-pairs batch over the mesh likewise: the box's solid only.
    let pairs: Vec<(Handle, Handle, bool)> = (0..6).map(|_| (mesh, cube, false)).collect();
    datum_occt::measure_commons_by_reference(true);
    let one = bits(&b.common_volume(mesh, cube));
    datum_occt::measure_commons_by_reference(false);
    assert!(matches!(one, Ok(v) if f64::from_bits(v) > 1.0), "{one:?}");
    for threads in [1, 4] {
        for p in b.exact_pairs_on(&pairs, 1e-6, threads) {
            assert_eq!(p.common.as_ref().map(bits).expect("measured"), one);
        }
        // (The Rust kernel has no facts of a batch: the context keeps what it knows of a shape.)
        assert!(
            !cfg!(feature = "opencascade") || datum_occt::last_operand_facts_shapes() == 1,
            "{threads} threads"
        );
    }
}
