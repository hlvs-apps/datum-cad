// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Drawings whose lengths follow from the shape and the view alone.

use occt_gp::{Ax2, Dir, Pnt, Pnt2d};
use occt_hlr::hlralgo::Projector;
use occt_hlr::hlrbrep::{compound_of_edges, Algo, TypeOfResultingEdge as Kind};
use occt_brepadaptor::BRepAdaptorCurve;
use occt_prim::api::{MakeBox, MakeOneAxis};
use occt_topo::{Builder, Edge, Explorer, Shape, ShapeEnum};
use std::f64::consts::FRAC_1_SQRT_2 as S;

/// The length of all seen and of all hidden lines, sharp and outline.
fn lengths(s: &Shape, ax: &Ax2) -> [f64; 2] {
    let mut a = Algo::new();
    a.add(s, 0);
    a.set_projector(Projector::from_ax2(ax));
    a.update().unwrap();
    a.hide().unwrap();
    assert!(a.failures().is_empty(), "{:?}", a.failures());
    [true, false].map(|visible| {
        [Kind::Sharp, Kind::OutLine].iter().filter_map(|k| compound_of_edges(&mut a, None, *k, visible, false).unwrap()).map(|c| length(&c)).sum()
    })
}

fn length(c: &Shape) -> f64 {
    let edges = Explorer::find(c, ShapeEnum::Edge).map(Edge::from_shape_unchecked);
    edges
        .map(|e| {
            let c = BRepAdaptorCurve::new(&e).unwrap();
            let (a, b) = (c.first_parameter(), c.last_parameter());
            let at = |i: i32| c.d0(a + (b - a) * i as f64 / 2000.0).unwrap();
            (0..2000).map(|i| at(i).distance(&at(i + 1))).sum::<f64>()
        })
        .sum()
}

fn dir(x: f64, y: f64, z: f64) -> Dir {
    Dir::new(x, y, z).unwrap()
}

/// The frame of the third standard view of HLRAlgo_Projector, for which OCCT forgets to set the projected point.
fn standard_axonometry() -> Ax2 {
    Ax2::new(Pnt::new(0.0, 0.0, 0.0), dir(0.0, S, S), dir(S, -0.5, 0.5)).unwrap()
}

#[test]
fn projected_points_follow_the_transformation() {
    let ax = standard_axonometry();
    let p = Projector::from_ax2(&ax);
    assert_eq!(p.trsf_type(), 0);
    for q in [Pnt::new(1.0, 2.0, 3.0), Pnt::new(-7.0, 0.5, 11.0)] {
        let along = |d: &Dir| q.x() * d.x() + q.y() * d.y() + q.z() * d.z();
        let want = Pnt2d::new(along(ax.x_direction()), along(ax.y_direction()));
        assert!(p.project_2d(&q).distance(&want) < 1e-14);
    }
}

#[test]
fn lengths_do_not_change_when_the_page_is_turned() {
    let box_ = MakeBox::new(10.0, 20.0, 30.0).solid().unwrap().into_shape();
    let cylinder = MakeOneAxis::cylinder(5.0, 12.0).solid().unwrap().into_shape();
    // Two faces are seen, two from the side, two are hidden: three edges of 10 and the outline of the side faces are in
    // front, one edge of 10 and the outline again behind.
    let side = 2.0 * (20.0 + 30.0) * S;
    // The rims are ellipses of 5 and 5 / sqrt(2), the outlines two lines of 12 / sqrt(2); half of the lower rim is hidden.
    let ellipse: f64 = (0..100000).map(|i| (i as f64 + 0.5) * std::f64::consts::TAU / 1e5).map(|t| (5.0 * t.sin()).hypot(5.0 * S * t.cos())).sum::<f64>()
        * std::f64::consts::TAU
        / 1e5;
    let turned = Ax2::from_pnt_dir(Pnt::new(0.0, 0.0, 0.0), dir(0.0, S, S));
    for ax in [standard_axonometry(), turned] {
        for (s, want) in [(&box_, [30.0 + side, 10.0 + side]), (&cylinder, [1.5 * ellipse + 24.0 * S, 0.5 * ellipse])] {
            let got = lengths(s, &ax);
            assert!((got[0] - want[0]).abs() < 1e-3 && (got[1] - want[1]).abs() < 1e-3, "{got:?} for {want:?}");
        }
    }
}

/// OCCT reads an edge that is not there where a face has a wire without edges.
#[test]
fn a_wire_without_edges_changes_nothing() {
    let ax = Ax2::from_pnt_dir(Pnt::new(0.0, 0.0, 0.0), dir(0.3, 0.5, 0.7));
    let plain = MakeBox::new(10.0, 20.0, 30.0).solid().unwrap().into_shape();
    let with_wire = MakeBox::new(10.0, 20.0, 30.0).solid().unwrap().into_shape();
    for f in Explorer::find(&with_wire, ShapeEnum::Face) {
        f.set_free(true);
        Builder.add(&f, Builder.make_wire().as_shape()).unwrap();
    }
    assert_eq!(lengths(&with_wire, &ax), lengths(&plain, &ax));
}
