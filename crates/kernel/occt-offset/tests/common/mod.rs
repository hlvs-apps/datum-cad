// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The parallel with round corners by its definition, without a kernel: a point of the parallel has the distance from
//! the contour, and a point at the distance from the contour that lies on the right side is on the parallel.

use occt_brepadaptor::BRepAdaptorCurve;
use occt_geom::CurveType;
use occt_gp::{Pnt, Vec3};
use occt_offset::api::MakeWireOffset;
use occt_offset::JoinType;
use occt_topo::{topods, Explorer, Face, Orientation, Shape, ShapeEnum, Wire};

/// Points of the edges of a shape with the tangents, in the sense of the wires: `n` steps on each curve, and on a line
/// `n_line`.
pub fn sample(s: &Shape, n: usize, n_line: usize) -> Vec<Vec<(Pnt, Vec3)>> {
    let mut r = Vec::new();
    for e in Explorer::find(s, ShapeEnum::Edge) {
        let c = BRepAdaptorCurve::new(&topods::edge(&e).unwrap()).unwrap();
        let (f, l) = (c.first_parameter(), c.last_parameter());
        let back = e.orientation() == Orientation::Reversed;
        let n = if c.get_type() == CurveType::Line { n_line } else { n };
        r.push(
            (0..=n)
                .map(|i| {
                    let d = c.d1(f + (l - f) * i as f64 / n as f64).unwrap();
                    (d.p, if back { d.d1.reversed() } else { d.d1 })
                })
                .collect(),
        );
    }
    r
}

/// The distance of a point from the polylines.
pub fn distance(p: &Pnt, lines: &[Vec<(Pnt, Vec3)>]) -> f64 {
    let mut best = f64::MAX;
    for l in lines {
        for w in l.windows(2) {
            let (a, b) = (w[0].0, w[1].0);
            let ab = b.xyz() - a.xyz();
            let ap = p.xyz() - a.xyz();
            let t = (ap.dot(ab) / ab.square_modulus()).clamp(0.0, 1.0);
            best = best.min((ap - ab * t).square_modulus());
        }
    }
    best.sqrt()
}

/// What is wrong with the parallel of a face at a distance; None when it is right. `tol`: how far a point may be off.
pub fn fault(f: &Face, d: f64, tol: f64) -> Option<String> {
    let mut m = MakeWireOffset::from_face(f, JoinType::Arc, false);
    m.perform(d, 0.0).unwrap();
    // The inside is on the left of the wires.
    fault_shape(m.shape(), f.as_shape(), &[d], tol).map(|e| format!("{e}; {:?}", m.error()))
}

/// The same for the parallel round an open wire, which runs along both sides.
#[allow(dead_code)]
pub fn fault_open(w: &Wire, d: f64, tol: f64) -> Option<String> {
    let mut m = MakeWireOffset::from_wire(w, JoinType::Arc, false);
    m.perform(d, 0.0).unwrap();
    fault_shape(m.shape(), w.as_shape(), &[d, -d], tol).map(|e| format!("{e}; {:?}", m.error()))
}

/// `sides`: how far to the right of the wires their parallel is.
#[allow(dead_code)]
pub fn fault_shape(parallel: &Shape, spine: &Shape, sides: &[f64], tol: f64) -> Option<String> {
    fault_of(parallel, spine, sides, tol, false)
}

/// The same for sharp corners, whose points are farther away.
#[allow(dead_code)]
pub fn fault_sharp(parallel: &Shape, spine: &Shape, sides: &[f64], tol: f64) -> Option<String> {
    fault_of(parallel, spine, sides, tol, true)
}

fn fault_of(parallel: &Shape, spine: &Shape, sides: &[f64], tol: f64, sharp: bool) -> Option<String> {
    let contour = sample(spine, 1000, 1);
    let mut result = Vec::new();
    if !parallel.is_null() {
        for (p, _) in sample(parallel, 40, 20).iter().flatten() {
            let x = distance(p, &contour);
            if x < sides[0].abs() - tol || !sharp && x > sides[0].abs() + tol {
                return Some(format!("({}, {}) of the result is {x} away", p.x(), p.y()));
            }
        }
        result = sample(parallel, 1000, 1);
    }
    let (mut missing, mut n) = (0, 0);
    for (p, t) in sample(spine, 40, 40).iter().flatten() {
        let t = t.normalized().unwrap();
        for d in sides {
            let q = Pnt::new(p.x() + t.y() * d, p.y() - t.x() * d, p.z());
            if distance(&q, &contour) > d.abs() - 1e-4 {
                n += 1;
                if result.is_empty() || distance(&q, &result) > tol {
                    missing += 1;
                }
            }
        }
    }
    (missing > 0).then(|| format!("{missing} of {n} points are missing"))
}
