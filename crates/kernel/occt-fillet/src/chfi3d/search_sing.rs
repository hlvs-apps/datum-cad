// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFi3d_SearchSing.{hxx,cxx}`.

use occt_geom::{GeomCurve, HCurve};
use occt_gp::Vec3;
use occt_math::function::{Function, FunctionWithDerivative};

/// `ChFi3d_SearchSing`: F(t) = (C1(t) - C2(t)) . (C1'(t) - C2'(t)). It is zero where two curves come nearest at the same
/// parameter.
pub struct SearchSing {
    c1: HCurve,
    c2: HCurve,
}

impl SearchSing {
    /// `ChFi3d_SearchSing(C1, C2)`.
    pub fn new(c1: &HCurve, c2: &HCurve) -> Self {
        SearchSing { c1: c1.clone(), c2: c2.clone() }
    }
}

impl Function for SearchSing {
    /// `Value(X, F)`.
    fn value(&mut self, x: f64, f: &mut f64) -> bool {
        let (Ok(a), Ok(b)) = (self.c1.d1(x), self.c2.d1(x)) else { return false };
        *f = Vec3::from_points(&a.p, &b.p).dot(&b.d1.subtracted(&a.d1));
        true
    }
}

impl FunctionWithDerivative for SearchSing {
    /// `Derivative(X, D)`.
    fn derivative(&mut self, x: f64, d: &mut f64) -> bool {
        self.values(x, &mut 0.0, d)
    }

    /// `Values(X, F, D)`.
    fn values(&mut self, x: f64, f: &mut f64, d: &mut f64) -> bool {
        let (Ok(a), Ok(b)) = (self.c1.d2(x), self.c2.d2(x)) else { return false };
        let v = Vec3::from_points(&a.p, &b.p);
        let v_prim = b.d1.subtracted(&a.d1);
        *f = v.dot(&v_prim);
        *d = v_prim.square_magnitude() + v.dot(&b.d2.subtracted(&a.d2));
        true
    }
}
