//! OCCT's splines write a value into themselves when they are first used, without a lock
//! (`src/splines.cpp`). Every shape that other threads may read has it already.
// The Rust kernel's splines compute nothing when first read, so there is nothing to settle.
#![cfg(not(feature = "rust-kernel"))]

mod common;

use std::path::{Path, PathBuf};
use std::time::Duration;

use common::scratch;
use datum_core::geom::{lower, BooleanOp, GeometryBackend, Handle};
use datum_core::pipeline::compile;
use datum_occt::OcctBackend;

/// How many splines the shapes of the arena hold together; each of them must have its value.
fn settled(b: &OcctBackend, what: &str) -> usize {
    let len = b.arena_len().expect("an arena");
    let mut splines = 0;
    for slot in 0..len {
        // A slot that was filled again after a truncate has another handle.
        let Ok((all, unsettled)) = b.spline_counts(Handle(slot)) else {
            continue;
        };
        assert_eq!(unsettled, 0, "{what}: shape {slot} of {len}, {all} splines");
        splines += all;
    }
    splines
}

fn backend(cache: Option<&Path>) -> OcctBackend {
    let mut b = OcctBackend::new();
    b.set_geom_cache_dir(cache.map(Path::to_path_buf));
    b.set_geom_cache_min_build(Duration::ZERO);
    b
}

fn solid(b: &mut OcctBackend, expression: &str) -> Handle {
    let r = compile(&format!("fn main() {{ process fdm; emit {expression}; }}"));
    assert!(r.accepted(), "{expression}: {:?}", r.diagnostics);
    lower(&r.design.expect("a design"), b).expect(expression)
}

/// Solids whose faces are splines, trimmed splines and swept ones, with curves on all of them.
const SOLIDS: [&str; 7] = [
    "printed_thread(8mm, 1.25mm, 9mm)",
    "loft([rect_profile(9mm, 7mm), circle_profile(8mm)], 8mm, datum_z())",
    "sweep(circle_profile(3mm), helix_path(6mm, 5mm, 2))",
    "extrude(spline_profile([(0mm, 0mm), (8mm, 3mm), (16mm, -2mm), (24mm, 4mm), (12mm, 12mm)]), 6mm, datum_z())",
    "fillet(cut(box(20mm, 20mm, 8mm), move(rotate(cylinder(6mm, 30mm, datum_z()), 1, 0, 0, 30deg), 10mm, 16mm, -8mm)), 0.5mm)",
    "cut(sphere(14mm), move(rotate(cylinder(6mm, 30mm, datum_z()), 1, 1, 0, 40deg), 2mm, 1mm, -9mm))",
    "union(printed_thread(6mm, 1mm, 6mm), move(mirror(printed_thread(6mm, 1mm, 6mm), 1, 0, 0), 20mm, 0mm, 0mm))",
];

// Value: protects=no spline of a shape in the arena is still to compute its parameter resolution, whichever way the shape came in (built, moved, mirrored, cut on several threads, lowered by workers, read from a STEP file or the geometry cache); fails_when=a new way into the arena goes past `OcctCtx::push`, or `settle_splines` misses a kind of geometry; why_new=two threads used to write that value into one spline at the same time; seam=spline_counts; no_claim=the private copies that a mesh is made of on several threads (they are settled where they are meshed)
#[test]
fn every_spline_of_the_arena_is_settled() {
    let base = scratch("splines");
    let cache = base.join("cache");
    for mode in ["alone", "cold cache", "warm cache"] {
        for expression in SOLIDS {
            let mut b = backend((mode != "alone").then_some(&cache));
            b.set_parallel_lowering(mode != "alone");
            let h = solid(&mut b, expression);
            let what = format!("{mode}: {expression}");
            assert!(settled(&b, &what) > 0, "{what}: no spline to look at");
            if mode == "warm cache" {
                assert!(b.geom_cache_stats().hits > 0, "{what}: nothing read back");
            }
            if mode != "alone" {
                continue;
            }
            // The other ways a shape comes into the arena.
            let ball = b.sphere(9.0).expect("sphere");
            let turned = b.rotate(h, 1.0, 2.0, 3.0, 0.4).expect("rotate");
            let placed = b
                .locate(h, [0.0, 0.0, 1.0], 0.3, [1.0, 0.5, 2.0])
                .expect("locate");
            let other = b.mirror(turned, 1.0, 1.0, 0.0).expect("mirror");
            let jobs = [placed, turned, other]
                .map(|x| [(BooleanOp::Cut, x, ball), (BooleanOp::Intersect, ball, x)])
                .concat();
            let built = b.booleans_on(&jobs, 4);
            assert!(built.iter().any(Result::is_ok), "{what}: {built:?}");
            settled(&b, &what);
        }
    }

    let fixtures = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures");
    for name in ["offset_spline_wall.step", "periodic_bspline_cylinder.step"] {
        let mut b = backend(None);
        let path = fixtures.join(name);
        b.import_step(&path).expect(name);
        b.import_step_bodies(&path).expect(name);
        assert!(settled(&b, name) > 0, "{name}: no spline to look at");
    }
    let _ = std::fs::remove_dir_all(&base);
}
