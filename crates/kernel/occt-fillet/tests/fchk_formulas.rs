// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Fillets of parts of everyday sizes against volumes by formula: a plate with a round end, put together of a box and a
//! cylinder whose seam lies anywhere, as a designer writes it.

use std::f64::consts::PI;

use occt_bop::Fuse;
use occt_check::Analyzer;
use occt_fillet::{FilletShape, LocalOperation, MakeFillet};
use occt_gp::{Ax2, Dir, Pnt};
use occt_gprop::brep_gprop;
use occt_prim::api::{MakeBox, MakeOneAxis};
use occt_topo::brep::tool;
use occt_topo::{top_exp, topods, Edge, IndexedMapOfShape, Shape, ShapeEnum};

/// A box from x = 0 to `l` and half a cylinder of radius `r` in front of it, `h` high. The seam lies at the angle `seam`.
fn plate(l: f64, r: f64, h: f64, seam: f64) -> Shape {
    let b = MakeBox::from_pnt(&Pnt::new(0.0, -r, 0.0), l, 2.0 * r, h).solid().unwrap().as_shape().clone();
    let at = Ax2::new(Pnt::new(0.0, 0.0, 0.0), Dir::DZ, Dir::new(seam.cos(), seam.sin(), 0.0).unwrap()).unwrap();
    let c = MakeOneAxis::cylinder_axes(at, r, h).solid().unwrap().as_shape().clone();
    Fuse::new(b, c).shape().clone()
}

/// The upper edge of the wall at y = -r.
fn upper_edge(s: &Shape, r: f64, h: f64) -> Edge {
    let mut m = IndexedMapOfShape::new();
    top_exp::map_shapes(s, ShapeEnum::Edge, &mut m);
    let at = |v: &occt_topo::Vertex| tool::pnt(v);
    m.iter()
        .map(|e| topods::edge(e).unwrap())
        .find(|e| {
            let (a, b) = top_exp::vertices(e, false);
            [&a, &b].iter().all(|v| (at(v).y() + r).abs() < 1.0e-6 && (at(v).z() - h).abs() < 1.0e-6)
        })
        .unwrap()
}

/// The rounds of the upper rim, from one corner of the box round the end to the other: `f` takes away
/// `(2 l + pi r) a - pi m`, where `a` is the area between a square corner and its round, and `m` the moment of that.
fn volume(l: f64, r: f64, h: f64, f: f64) -> f64 {
    let (a, m) = (f * f * (1.0 - PI / 4.0), f * f * f * (5.0 / 6.0 - PI / 4.0));
    (2.0 * l * r + PI * r * r / 2.0) * h - (2.0 * l + PI * r) * a + PI * m
}

fn sized(repaired: bool) -> (usize, Vec<String>) {
    let mut bad = vec![];
    let mut n = 0;
    for (l, r, h) in [(30.0, 10.0, 8.0), (60.0, 20.0, 10.0), (110.0, 55.0, 44.0), (150.0, 40.0, 12.0), (300.0, 60.0, 20.0)] {
        for seam in [0.0, 0.7, 1.6, 2.9, 3.2, 4.0, 4.7] {
            let s = plate(l, r, h, seam);
            for f in [0.3, 0.5, 0.8, 1.0, 1.5, 2.0, 3.0] {
                n += 1;
                let what = format!("l {l} r {r} h {h} seam {seam}, fillet {f}");
                let mut m = MakeFillet::new(&s, FilletShape::Rational);
                m.base_mut().repair(repaired);
                m.add_radius(f, &upper_edge(&s, r, h)).unwrap();
                if let Err(e) = m.build() {
                    bad.push(format!("{what}: {e}"));
                    continue;
                }
                if !m.is_done() {
                    bad.push(format!("{what}: not done, {} faulty contours", m.nb_faulty_contours()));
                    continue;
                }
                let made = m.shape().unwrap();
                assert!(Analyzer::new(&made, true).unwrap().is_valid(&made).unwrap());
                let v = brep_gprop::volume_properties(&made, false, false).unwrap().mass();
                let right = volume(l, r, h, f);
                if (v - right).abs() > 1.0e-3 * (2.0 * l + PI * r) * f {
                    bad.push(format!("{what}: {v} instead of {right}"));
                }
            }
        }
    }
    (n, bad)
}

/// As the operation is given out, and as the plain port of OCCT.
#[test]
fn the_rim_of_a_plate_with_a_round_end_can_be_rounded() {
    for repaired in [true, false] {
        let (n, bad) = sized(repaired);
        assert!(bad.is_empty(), "{} of {n}:\n{}", bad.len(), bad.join("\n"));
    }
}
