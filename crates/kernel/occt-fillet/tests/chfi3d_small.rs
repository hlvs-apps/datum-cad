// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! The parts of `ChFi3d` and `BRepFilletAPI` that need none of the unported functions.

use std::sync::Arc;

use occt_fillet::brep_fillet_api::{LocalOperation, MakeChamfer, MakeFillet};
use occt_fillet::chfi3d::{FilletShape, SearchSing};
use occt_fillet::Error;
use occt_geom::{Circle, Curve, Line};
use occt_gp::{Ax1, Ax2, Circ, Dir, Lin, Pnt};
use occt_math::function::{Function, FunctionWithDerivative};
use occt_prim::api::MakeBox;
use occt_topo::{topods, Explorer, Shape, ShapeEnum};

fn a_box() -> Shape {
    MakeBox::new(10.0, 20.0, 30.0).solid().unwrap().as_shape().clone()
}

/// The derivative of the function is that of its values.
#[test]
fn search_sing() {
    let z = Dir::new(0.0, 0.0, 1.0).unwrap();
    let c1 = Circ::new(Ax2::from_pnt_dir(Pnt::new(0.0, 0.0, 0.0), z), 2.0).unwrap();
    let c1 = Arc::new(Curve::Circle(Circle::from_circ(&c1)));
    let c2 = Lin::new(Ax1::new(Pnt::new(1.0, 2.0, 3.0), Dir::new(1.0, 1.0, 0.0).unwrap()));
    let c2 = Arc::new(Curve::Line(Line::from_lin(&c2)));
    let mut s = SearchSing::new(&c1, &c2);
    for x in [0.1, 0.7, 2.3, 4.0] {
        let (mut f, mut d, mut lo, mut hi, mut only) = (0.0, 0.0, 0.0, 0.0, 0.0);
        assert!(s.values(x, &mut f, &mut d) && s.derivative(x, &mut only));
        assert!(s.value(x - 1e-5, &mut lo) && s.value(x + 1e-5, &mut hi));
        assert_eq!(d, only);
        assert!(((hi - lo) / 2e-5 - d).abs() < 1e-6, "{x}: {d}");
    }
}

/// A builder without contours answers as the C++ does, and says which function it lacks.
#[test]
fn no_contours() {
    let s = a_box();
    let e = topods::edge(Explorer::new(&s, ShapeEnum::Edge, ShapeEnum::Shape).current()).unwrap();
    let mut m = MakeFillet::new(&s, FilletShape::Rational);
    assert_eq!((m.nb_contours(), m.contour(&e), m.nb_faulty_contours(), m.nb_faulty_vertices()), (0, 0, 0, 0));
    assert_eq!(m.length(1).unwrap(), -1.0);
    assert!(m.first_vertex(1).unwrap().as_shape().is_null());
    assert!(!m.closed(1).unwrap() && !m.has_result() && m.bad_shape().is_err());
    assert_eq!(m.get_fillet_shape(), FilletShape::Rational);
    assert!(matches!(m.add_radius(1.0, &e), Err(Error::NotImplemented("ChFi3d_FilBuilder::Add"))));
    let mut c = MakeChamfer::new(&s);
    assert!(!c.is_done() && c.nb_edges(1).is_err());
    assert!(matches!(c.shape(), Err(Error::NotImplemented("ChFi3d_Builder::Compute"))));
}
