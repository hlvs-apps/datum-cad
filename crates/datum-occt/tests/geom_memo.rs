//! P2 backend geometry memoization against the real kernel (plan W3 perf bullet P2,
//! Outside Voice OV7). The memo must be INVISIBLE in every result: the same lowering
//! outcome, placements, volumes, bounding boxes, centroids, warnings, obligation
//! verdicts, collision verdicts, channel verdicts, and byte-identical STEP / STL files —
//! with it on (the OCCT default) and off (`DATUM_GEOM_MEMO=off`, here
//! `OcctBackend::set_geom_memo(false)`). Checked on EVERY example by `build_ways.rs`, and here
//! on the many-identical-parts fixture (`tests/fixtures/link_chain.datum`), whose 128 links
//! must stay 128 members with their own placements (OV7). Plus the arena interaction:
//! a kept shape lives outside the truncatable arena, so no stale handle ever comes back.

mod common;

use std::path::PathBuf;
use std::time::{Duration, Instant};

use common::observe::{bits, measure, observe};
use common::scratch;
use datum_core::assembly::{build_graph, solve};
use datum_core::geom::{lower_shape_to, lower_with_placements_with_warnings, GeometryBackend};
use datum_core::ir::Design;
use datum_core::pipeline::compile;
use datum_occt::OcctBackend;

fn backend(memo: bool) -> OcctBackend {
    let mut b = OcctBackend::new();
    b.set_geom_memo(memo);
    // The persistent geometry cache would serve whole subtrees from disk and shift the
    // memo's counters; it has its own equivalence gate (tests/geom_cache.rs).
    b.set_geom_cache_dir(None);
    // The lowering memo would serve the discharge / collision / channel re-lowerings whole,
    // so they would never reach the P2 memo across lowerings; it has its own gate
    // (cli_lowering_memo).
    b.set_lowering_memo(false);
    b
}

// Value: protects=this gate's re-lowerings (discharge, collisions, channels, a second
// lowering) build again on the P2 memo instead of being served whole by the lowering memo;
// fails_when=backend() leaves the lowering memo on (the second lowering returns the first's
// handle, the P2 memo is never hit across lowerings); why_new=the gate silently stopped
// exercising the P2 memo when the lowering memo landed; seam=none; no_claim=the lowering
// memo itself (cli_lowering_memo, geom::lowering_memo_tests).
#[test]
fn a_second_lowering_reaches_the_geometry_memo() {
    let d = link_chain(4);
    let mut b = backend(true);
    let first = lower_with_placements_with_warnings(&d, &mut b).expect("lowers");
    let hits = b.geom_memo_stats().hits;
    let second = lower_with_placements_with_warnings(&d, &mut b).expect("lowers again");
    assert_ne!(second.handle, first.handle, "built again, not served whole");
    let s = b.geom_memo_stats();
    assert!(
        s.hits >= hits + 4,
        "every link is a P2 memo instance: {s:?}"
    );
    assert_eq!(
        b.volume(second.handle).expect("live").to_bits(),
        b.volume(first.handle).expect("live").to_bits()
    );
}

#[test]
fn repeated_booleans_keep_fuse_member_placements() {
    let result = compile(
        "
        fn part() -> Solid {
            let a = box(10mm, 9mm, 4mm);
            let b = move(box(6mm, 8mm, 4mm), 7mm, 0mm, 0mm);
            let joined = fuse(a, b);
            let tool = move(cylinder(2mm, 4mm, datum_z()), 5mm, 5mm, 0mm);
            return cut(joined, tool);
        }
        fn main() {
            let a = part();
            let b = move(part(), 20mm, 0mm, 0mm);
            emit assembly(a, b);
        }
        ",
    );
    assert!(result.accepted(), "{:?}", result.diagnostics);
    let design = result.design.expect("evaluated");
    let mut b = backend(true);
    let lowered = lower_with_placements_with_warnings(&design, &mut b).expect("lowered");
    assert_eq!(lowered.placements.len(), 7); // Four fuse operands, two members, one root.
    let stats = b.geom_memo_stats();
    assert!(
        stats.hits >= 5,
        "the second copy reuses both booleans: {stats:?}"
    );
    let dir = scratch("booleans");
    let off = observe(&design, &mut backend(false), &dir.join("off"), false);
    let on = observe(&design, &mut backend(true), &dir.join("on"), false);
    assert_eq!(on, off);

    let cache_path = dir.join("cache");
    let mut cold = backend(false);
    cold.set_geom_cache_dir(Some(cache_path.clone()));
    cold.set_geom_cache_min_build(Duration::ZERO);
    lower_with_placements_with_warnings(&design, &mut cold).expect("cold lowering");

    let mut warm = backend(false);
    warm.set_geom_cache_dir(Some(cache_path));
    let lowered = lower_with_placements_with_warnings(&design, &mut warm).expect("warm lowering");
    let root = format!("root {}", measure(&mut warm, lowered.handle));
    let placed = lowered.placements.into_iter();
    let placed: Vec<_> = placed.map(|(id, h)| (id, measure(&mut warm, h))).collect();
    let stats = warm.geom_cache_stats();
    assert!(
        stats.hits >= 10,
        "both copies read their cached booleans: {stats:?}"
    );
    assert_eq!(root, off.lowering[0]);
    assert_eq!(placed, off.placements);
    std::fs::remove_dir_all(dir).expect("remove scratch");
}

#[test]
fn connector_placements_do_not_reuse_unplaced_boolean_results() {
    let source = "
        struct Pad { d: Length }
        fn main() {
            let a = box(10mm, 9mm, 4mm);
            let b = box(6mm, 8mm, 4mm);
            let marker = box(1mm, 1mm, 1mm);
            glue(provide(a.head, Pad { d: 1mm }, move(marker, OFFSET, 0mm, 0mm)),
                 provide(b.tail, Pad { d: 1mm }, marker));
            let cutter = move(cylinder(2mm, 4mm, datum_z()), 3mm, 3mm, 0mm);
            emit cut(COMBINE(a, b), cutter);
            emit assembly(a, b);
        }
    ";
    let build = |b: &mut OcctBackend, combine: &str, offset: &str| {
        let compiled = compile(&source.replace("COMBINE", combine).replace("OFFSET", offset));
        assert!(compiled.accepted(), "{:?}", compiled.diagnostics);
        let design = compiled.design.expect("evaluated");
        let root = compiled.emits[0].shape.expect("made deliverable");
        // The global graph is the second deliverable, so its glue places b in the fuse.
        let (h, _) = lower_shape_to(&design, b, root).expect("lowered");
        b.measure_bbox_tight(h).expect("bounds").max[0]
    };
    for combine in ["fuse", "union"] {
        let dir = scratch(combine);
        let mut cached = backend(true);
        cached.set_geom_cache_dir(Some(dir.clone()));
        cached.set_geom_cache_min_build(Duration::ZERO);
        let identity = build(&mut cached, combine, "0mm");
        let placed = build(&mut cached, combine, "8mm");
        let expect = build(&mut backend(false), combine, "8mm");
        std::fs::remove_dir_all(dir).expect("remove scratch");
        assert!((identity - 10.0).abs() < 1e-6);
        assert!((expect - 14.0).abs() < 1e-6);
        assert_eq!(placed, expect);
    }
}

#[test]
fn cached_cut_keeps_each_nested_union_operand_placement() {
    let compiled = compile(
        "
        fn drill(x: Length) -> Solid {
            return move(cylinder(2mm, 6mm, datum_z()), x, 4mm, -1mm);
        }
        fn main() {
            let a = drill(3mm);
            let b = drill(7mm);
            let c = drill(12mm);
            let inner = union(b, c);
            let tool = union(a, inner);
            let part = cut(box(16mm, 8mm, 4mm), tool);
            let other = move(box(5mm, 5mm, 5mm), 20mm, 0mm, 0mm);
            emit assembly(part, other);
        }
        ",
    );
    assert!(compiled.accepted(), "{:?}", compiled.diagnostics);
    let design = compiled.design.expect("evaluated");
    let dir = scratch("nested_union");
    let build = |cached: bool| {
        let mut b = backend(false);
        if cached {
            b.set_geom_cache_dir(Some(dir.clone()));
            b.set_geom_cache_min_build(Duration::ZERO);
        }
        let lowered = lower_with_placements_with_warnings(&design, &mut b).expect("lowered");
        let mut geometry = vec![measure(&mut b, lowered.handle)];
        geometry.extend(
            lowered
                .placements
                .iter()
                .map(|(id, h)| format!("{id:?} {}", measure(&mut b, *h))),
        );
        (geometry, b.geom_cache_stats())
    };
    let (fresh, _) = build(false);
    assert_eq!(fresh.len(), 8); // Result, four nested members, two assembly members, root.
    let (cold, _) = build(true);
    let (warm, stats) = build(true);
    std::fs::remove_dir_all(dir).expect("remove scratch");
    assert_eq!(cold, fresh);
    assert_eq!(warm, fresh);
    assert_eq!(stats.hits, 6, "five ordinary hits and the cached cut");
}

/// The committed fixture with `n` links.
fn link_chain(n: usize) -> Design {
    let src = std::fs::read_to_string(
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/link_chain.datum"),
    )
    .expect("read the fixture");
    assert!(
        src.contains("n: Count = 128"),
        "the fixture's default changed"
    );
    let r = compile(&src.replace("n: Count = 128", &format!("n: Count = {n}")));
    assert!(r.accepted(), "{:#?}", r.diagnostics);
    r.design.expect("an evaluated design")
}

#[test]
fn one_hundred_twenty_eight_identical_links_stay_128_placed_members() {
    // OV7: identical links are NOT merged. 128 members, 128 placements, each link one
    // pitch (+ gap) further along +X, the same solid every time — and the memo builds the
    // link geometry once instead of 128 times.
    let d = link_chain(128);
    let graph = build_graph(&d);
    assert_eq!(graph.parts.len(), 128);
    let solved = solve(&d, &graph);
    let members: Vec<_> = graph.parts.iter().map(|p| p.shape).collect();

    let run = |memo: bool| {
        let mut b = backend(memo);
        let started = Instant::now();
        let l = lower_with_placements_with_warnings(&d, &mut b).expect("the chain lowers");
        let took = started.elapsed();
        let placed: Vec<(datum_core::ir::ShapeId, f64, [f64; 3])> = l
            .placements
            .iter()
            .filter(|(id, _)| members.contains(id))
            .map(|(id, h)| {
                (
                    *id,
                    b.volume(*h).expect("volume"),
                    b.centroid(*h).expect("centroid"),
                )
            })
            .collect();
        (placed, b.geom_memo_stats(), took)
    };
    let (on, stats, t_on) = run(true);
    let (off, stats_off, t_off) = run(false);
    eprintln!("link_chain(128) lowering: memo off {t_off:?}, memo on {t_on:?}; {stats:?}");

    assert_eq!(on.len(), 128, "128 placed members, none merged");
    assert_eq!(
        stats_off,
        Default::default(),
        "the switch really turns it off"
    );
    assert!(stats.hits >= 127, "{stats:?}");
    assert_eq!(stats.fallbacks, 0);
    let (v0, c0) = (on[0].1, on[0].2);
    for (k, (id, v, c)) in on.iter().enumerate() {
        assert_eq!(*id, members[k], "member order");
        // (A translated solid's volume integral may round differently in the last ulp.)
        assert!((v - v0).abs() <= 1e-12 * v0, "link {k}: the same solid");
        let t = solved.placement(k).expect("placed").trans;
        for a in 0..3 {
            assert!(
                (c[a] - c0[a] - t[a]).abs() < 1e-9,
                "link {k} sits at its own placement"
            );
        }
        assert!((t[0] - 20.0 * k as f64).abs() < 1e-12);
    }
    for (a, b) in on.iter().zip(off.iter()) {
        assert_eq!(a.0, b.0);
        assert_eq!(a.1.to_bits(), b.1.to_bits(), "{:?}: same volume", a.0);
        assert_eq!(bits(&a.2), bits(&b.2), "{:?}: same centroid", a.0);
    }
}

#[test]
fn the_memo_never_hands_out_a_stale_handle_after_an_arena_truncate() {
    let d = link_chain(4);
    let mut b = backend(true);
    let mark = b.arena_mark();
    let first = lower_with_placements_with_warnings(&d, &mut b).expect("lowers");
    let reference = b.volume(first.handle).expect("volume");
    assert!(
        b.geom_memo_stats().kept > 0,
        "the shared link structure was kept"
    );
    // Release EVERYTHING built so far — including the original link shapes the kept
    // copies were taken from.
    b.arena_truncate(mark).expect("truncate");
    let stale = b.volume(first.handle).unwrap_err().message;
    assert!(stale.contains("stale"), "{stale}");

    let hits = b.geom_memo_stats().hits;
    let second = lower_with_placements_with_warnings(&d, &mut b).expect("lowers again");
    assert_eq!(
        b.volume(second.handle).expect("a live root").to_bits(),
        reference.to_bits()
    );
    for (id, h) in &second.placements {
        assert!(b.volume(*h).is_ok(), "{id:?}: a live handle");
    }
    let s = b.geom_memo_stats();
    assert!(s.hits >= hits + 4, "every link is now an instance: {s:?}");
    assert_eq!(s.fallbacks, 0);

    // A mark taken with the memo warm: instances above it are released, the kept shapes
    // are not.
    let mark2 = b.arena_mark();
    lower_with_placements_with_warnings(&d, &mut b).expect("lowers");
    b.arena_truncate(mark2).expect("truncate again");
    let third = lower_with_placements_with_warnings(&d, &mut b).expect("lowers a third time");
    assert_eq!(
        b.volume(third.handle).expect("live").to_bits(),
        reference.to_bits()
    );

    // And the geometry is still the memo-off geometry, byte for byte.
    let dir = scratch("truncate");
    b.write_step(third.handle, &dir.join("on").with_extension("step"))
        .expect("write on");
    let mut off = backend(false);
    let l_off = lower_with_placements_with_warnings(&d, &mut off).expect("lowers");
    std::fs::create_dir_all(dir.join("x")).expect("dir");
    off.write_step(l_off.handle, &dir.join("x/on.step"))
        .expect("write off");
    assert_eq!(
        std::fs::read(dir.join("on.step")).expect("read"),
        std::fs::read(dir.join("x/on.step")).expect("read"),
        "STEP bytes"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn a_cut_opt_miss_warns_once_per_instance_with_the_memo_on() {
    // `cut_opt` is never served from the memo: each instance keeps its own W0491.
    let src = "struct Pad { w: Length }\n\
        fn thing() -> Solid {\n\
            let body = cut_opt(box(30.0mm, 10.0mm, 4.0mm), move(box(2.0mm, 2.0mm, 2.0mm), 100.0mm, 0.0mm, 0.0mm));\n\
            provide(body.tail, Pad { w: 2.0mm }, box(2.0mm, 2.0mm, 1.0mm));\n\
            provide(body.head, Pad { w: 2.0mm }, move(box(2.0mm, 2.0mm, 1.0mm), 40.0mm, 0.0mm, 0.0mm));\n\
            return body;\n\
        }\n\
        fn twins() -> Part {\n\
            let a = thing();\n\
            let b = thing();\n\
            glue(a.head, b.tail);\n\
            return assembly(a, b);\n\
        }\n\
        fn main() { process fdm; emit twins(); }\n";
    let r = compile(src);
    assert!(r.accepted(), "{:#?}", r.diagnostics);
    let d = r.design.expect("design");
    let warnings = |memo: bool| {
        let mut b = backend(memo);
        lower_with_placements_with_warnings(&d, &mut b)
            .expect("lowers")
            .warnings
    };
    let on = warnings(true);
    assert_eq!(on.len(), 2, "{on:#?}");
    assert!(on.iter().all(|w| w.code.as_deref() == Some("W0491")));
    assert_eq!(on, warnings(false));
}
