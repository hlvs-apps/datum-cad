//! What a backend makes of a design, for the tests that hold two ways of building it against
//! each other: the geometry memo, the persistent geometry cache, the parallel lowering.
#![allow(dead_code)]

use std::path::Path;

use datum_core::assembly::build_graph;
use datum_core::assembly_collision::{check_collisions, CollisionReport};
use datum_core::channel::check_channels;
use datum_core::discharge::discharge;
use datum_core::geom::{lower_with_placements_with_warnings, GeometryBackend, Handle};
use datum_core::ir::{Design, ShapeId, ShapeKind};
use datum_occt::OcctBackend;

/// `f64`s compared by BIT PATTERN: no way of building may move a single ulp.
pub fn bits(v: &[f64]) -> Vec<u64> {
    v.iter().map(|x| x.to_bits()).collect()
}

/// A shape's volume, bounding box and centroid, each as bits (or the error text).
pub fn measure(b: &mut OcctBackend, h: Handle) -> String {
    let v = b.volume(h).map(|v| bits(&[v]));
    let bb = b.measure_bbox(h).map(|bb| {
        bits(&[
            bb.min[0], bb.min[1], bb.min[2], bb.max[0], bb.max[1], bb.max[2],
        ])
    });
    let c = b.centroid(h).map(|c| bits(&c));
    format!("{v:?} {bb:?} {c:?}")
}

/// Everything observable about one design, built on one backend.
#[derive(Debug, PartialEq)]
pub struct Observed {
    /// The root, the warnings and the untraced parts — or the error diagnostics — a line each.
    pub lowering: Vec<String>,
    /// Every placement in the order it was recorded: the shape and its measurements.
    pub placements: Vec<(ShapeId, String)>,
    pub step: Option<Vec<u8>>,
    pub stl: Option<Vec<u8>>,
    /// The obligation, collision and channel reports ([`observe`]'s `checks`).
    pub discharge: String,
    pub collisions: CollisionReport,
    pub channels: String,
}

/// Lower `design` on `b` and record what it hands out; the files go to `dir`. `checks` also
/// runs the obligation, collision and channel checks, which lower the design again on `b`.
pub fn observe(design: &Design, b: &mut OcctBackend, dir: &Path, checks: bool) -> Observed {
    let mut seen = Observed {
        lowering: Vec::new(),
        placements: Vec::new(),
        step: None,
        stl: None,
        discharge: String::new(),
        collisions: CollisionReport::default(),
        channels: String::new(),
    };
    match lower_with_placements_with_warnings(design, b) {
        Ok(l) => {
            seen.lowering.push(format!("root {}", measure(b, l.handle)));
            for w in &l.warnings {
                let line = format!("warning {:?} {:?} {}", w.code, w.span, w.message);
                seen.lowering.push(line);
            }
            seen.lowering.push(format!("untraced {:?}", l.untraced));
            for &(id, h) in &l.placements {
                seen.placements.push((id, measure(b, h)));
            }
            std::fs::create_dir_all(dir).expect("mode dir");
            // The same file NAME in every mode: it is pinned into the STEP header.
            let (step, stl) = (dir.join("part.step"), dir.join("part.stl"));
            let written = b.write_step(l.handle, &step).ok();
            seen.step = written.and_then(|_| std::fs::read(&step).ok());
            let written = b.write_stl(l.handle, &stl, 0.1).ok();
            seen.stl = written.and_then(|_| std::fs::read(&stl).ok());
        }
        Err(diags) => {
            let line = |d: &datum_core::Diagnostic| {
                format!("error {:?} {:?} {}", d.code, d.span, d.message)
            };
            seen.lowering = diags.iter().map(line).collect();
        }
    }
    if checks {
        seen.discharge = format!("{:?}", discharge(design, b));
        seen.collisions = check_collisions(design, &build_graph(design), b);
        seen.channels = format!("{:?}", check_channels(design, b));
    }
    seen
}

/// The first entry two lists differ on, if any.
fn first_difference<T: PartialEq + std::fmt::Debug>(a: &[T], b: &[T]) -> Option<String> {
    let mut pairs = a.iter().zip(b);
    if let Some((x, y)) = pairs.find(|(x, y)| x != y) {
        return Some(format!("{x:?}, not {y:?}"));
    }
    (a.len() != b.len()).then(|| format!("{} entries, not {}", a.len(), b.len()))
}

impl Observed {
    /// What differs from `want` (empty = nothing).
    pub fn differences(&self, want: &Observed) -> Vec<String> {
        let mut out = self.differences_but_placements(want);
        if let Some(d) = first_difference(&self.placements, &want.placements) {
            out.push(format!("placements: {d}"));
        }
        out
    }

    /// What differs from `want` when this one was built through the persistent geometry cache:
    /// only the placements a consumer READS (`geom::placement_of`: the first one of a shape) are
    /// compared — every union member's (the assembly analyses' parts) and every obligation
    /// operand's. A `fuse` read back records none for its own inputs, and nothing reads those
    /// (`leaf_members` stops at a fuse; a fuse whose members an obligation measures is never
    /// cached).
    pub fn differences_through_a_cache(&self, want: &Observed, design: &Design) -> Vec<String> {
        let unions = design.shapes.iter();
        let unions = unions.filter(|s| matches!(s.kind, ShapeKind::Union));
        let mut read: std::collections::BTreeSet<ShapeId> =
            unions.flat_map(|s| s.inputs.iter().copied()).collect();
        let predicates = design.obligations.iter();
        for p in predicates.filter_map(|o| o.predicate.as_ref()) {
            read.extend([p.a, p.b]);
        }
        let first = |seen: &Observed| -> Vec<(ShapeId, Option<String>)> {
            let placed = |id| seen.placements.iter().find(|(p, _)| *p == id);
            let read = read.iter().map(|&id| (id, placed(id).map(|p| p.1.clone())));
            read.collect()
        };
        let mut out = self.differences_but_placements(want);
        if let Some(d) = first_difference(&first(self), &first(want)) {
            out.push(format!("placements that are read: {d}"));
        }
        out
    }

    fn differences_but_placements(&self, want: &Observed) -> Vec<String> {
        let mut out = Vec::new();
        if let Some(d) = first_difference(&self.lowering, &want.lowering) {
            out.push(format!("lowering: {d}"));
        }
        for (file, a, b) in [
            ("STEP", &self.step, &want.step),
            ("STL", &self.stl, &want.stl),
        ] {
            if a != b {
                out.push(format!("{file} bytes"));
            }
        }
        let collisions = |seen: &Observed| format!("{:?}", seen.collisions);
        for (report, a, b) in [
            ("discharge", &self.discharge, &want.discharge),
            ("collisions", &collisions(self), &collisions(want)),
            ("channels", &self.channels, &want.channels),
        ] {
            if a != b {
                out.push(format!("{report}: `{a}`, not `{b}`"));
            }
        }
        out
    }
}
