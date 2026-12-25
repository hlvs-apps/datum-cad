// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepTool_CORRISO.{hxx,cxx}`: the functions of the class that `HBuilder` reaches.

use std::sync::Arc;

use occt_bnd::geom_bnd_lib2d::add_curve2d;
use occt_bnd::BndBox2d;
use occt_geom::geom2d::GeomCurve2d;
use occt_geom::{Geom2dAdaptorCurve, GeomAdaptorSurface};
use occt_gp::{Dir2d, Pnt2d};
use occt_topo::brep::tool as bt;
use occt_topo::{topods, Edge, Explorer, Face, IndexedDataMapOfShape, Shape, ShapeEnum};

use crate::error::{Error, Result};
use crate::tool::{
    fc2d_add_new_curve_on_surface, fc2d_editable_curve_on_surface, fc2d_has_old_curve_on_surface_of,
    fun_tool_closed_s_periods, uviso, C2DF,
};

/// What an edge needs to lie in the period of a closed surface.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Recadre {
    /// `SPLITEDGE`: to be split where it crosses the end of the period.
    SplitEdge,
    /// `INCREASE`: to be moved one period up.
    Increase,
    /// `DECREASE`: to be moved one period down.
    Decrease,
    /// 10 in the C++.
    Nothing,
}

/// The edges of a wire or face on a reference face, to correct those that lie on the wrong side of a closed surface.
#[derive(Clone)]
pub struct Corriso {
    fref: Face,
    gas: GeomAdaptorSurface,
    u_closed: bool,
    v_closed: bool,
    u_per: f64,
    v_per: f64,
    s: Shape,
    eds: Vec<Shape>,
    /// Keyed by `IsEqual`.
    e_rep2d: Vec<(Shape, C2DF)>,
    v_eds: IndexedDataMapOfShape<Vec<Shape>>,
}

impl Corriso {
    /// `TopOpeBRepTool_CORRISO(Fref)`.
    pub fn new(fref: &Face) -> Result<Self> {
        let (mut u_closed, mut v_closed, mut u_per, mut v_per) = (false, false, 0.0, 0.0);
        fun_tool_closed_s_periods(fref, &mut u_closed, &mut u_per, &mut v_closed, &mut v_per)?;
        let su = bt::surface_transformed(fref)?.ok_or(Error::NullObject("TopOpeBRepTool_CORRISO"))?;
        Ok(Self {
            fref: fref.clone(),
            gas: GeomAdaptorSurface::new(&su)?,
            u_closed,
            v_closed,
            u_per,
            v_per,
            s: Shape::default(),
            eds: Vec::new(),
            e_rep2d: Vec::new(),
            v_eds: IndexedDataMapOfShape::new(),
        })
    }

    pub fn fref(&self) -> &Face {
        &self.fref
    }

    pub fn gas_ref(&self) -> &GeomAdaptorSurface {
        &self.gas
    }

    /// `Refclosed(x, xperiod)`: is the reference surface closed in u (1) or v (2)? With the period.
    pub fn refclosed(&self, x: i32) -> (bool, f64) {
        match x {
            1 => (self.u_closed, self.u_per),
            2 => (self.v_closed, self.v_per),
            _ => (false, 0.0),
        }
    }

    /// `Init(S)`: takes the edges of `S` with their curves on the reference face. False when one has none.
    pub fn init(&mut self, s: &Shape) -> Result<bool> {
        self.e_rep2d.clear();
        self.eds.clear();
        self.v_eds.clear();
        if s.is_null() {
            return Ok(false);
        }
        self.s = s.clone();
        for e in Explorer::find(s, ShapeEnum::Edge) {
            let edge = topods::edge(&e)?;
            self.eds.push(e.clone());
            let hasold = fc2d_has_old_curve_on_surface_of(&edge, &self.fref, &mut None)?;
            let (mut f, mut l, mut tol) = (0.0, 0.0, 0.0);
            let pc = fc2d_editable_curve_on_surface(&edge, &self.fref, &mut f, &mut l, &mut tol, false)?;
            if !hasold {
                fc2d_add_new_curve_on_surface(pc.as_ref(), &edge, &self.fref, f, l, tol);
            }
            if pc.is_none() {
                return Ok(false);
            }
            let c2df = C2DF::new(pc, f, l, tol, &self.fref);
            match self.e_rep2d.iter_mut().find(|(k, _)| k.is_equal(&e)) {
                Some(known) => known.1 = c2df,
                None => self.e_rep2d.push((e.clone(), c2df)),
            }
            for v in Explorer::find(&e, ShapeEnum::Vertex) {
                let i = self.v_eds.add(&v, Vec::new());
                self.v_eds.change_from_index(i).push(e.clone());
            }
        }
        Ok(true)
    }

    /// `S()`: the shape given to `init`.
    pub fn s(&self) -> &Shape {
        &self.s
    }

    /// `Eds()`: its edges.
    pub fn eds(&self) -> &[Shape] {
        &self.eds
    }

    /// `UVRep(E, C2DF)`: the curve of an edge on the reference face.
    pub fn uv_rep(&self, e: &Edge) -> Option<&C2DF> {
        self.e_rep2d.iter().find(|(k, _)| k.is_equal(e)).map(|(_, c)| c)
    }

    /// `Connexity(V, Eds)`: the edges with the vertex.
    pub fn connexity(&self, v: &Shape) -> Option<&Vec<Shape>> {
        self.v_eds.seek(v)
    }

    /// `Tol(I, tol3d)`: a length in space as a step in u (1) or v.
    pub fn tol(&self, i: i32, tol3d: f64) -> f64 {
        if i == 1 {
            self.gas.u_resolution(tol3d)
        } else {
            self.gas.v_resolution(tol3d)
        }
    }

    /// `EdgeOUTofBoundsUV(E, onU, tolx, parspE)`: what the edge needs to lie in the period in u (`on_u`) or v, and the
    /// parameter where it is to be split (-1e7 when it is not). An edge that `init` did not take gives 0 in the C++,
    /// which is `SPLITEDGE`.
    pub fn edge_out_of_bounds_uv(&self, e: &Edge, on_u: bool, tolx: f64) -> Result<(Recadre, f64)> {
        const NO_PARAMETER: f64 = -1.0e7;
        let Some(c2df) = self.uv_rep(e) else {
            return Ok((Recadre::SplitEdge, NO_PARAMETER));
        };
        let (pc, f, l, tol) = c2df.pc();
        let pc = pc.ok_or(Error::NullObject("TopOpeBRepTool_CORRISO::EdgeOUTofBoundsUV"))?;
        let (xfirst, xlast, xperiod) = if on_u {
            (self.gas.first_u_parameter(), self.gas.last_u_parameter(), self.u_per)
        } else {
            (self.gas.first_v_parameter(), self.gas.last_v_parameter(), self.v_per)
        };
        let x_of = |p: &Pnt2d| if on_u { p.x() } else { p.y() };

        let (mut isou, mut isov, mut d2d, mut o2d) = (false, false, Dir2d::DX, Pnt2d::default());
        if uviso(Some(&pc), &mut isou, &mut isov, &mut d2d, &mut o2d) {
            if (on_u && isou) || (!on_u && isov) {
                // A line along the end of the period.
                let xpar = x_of(&o2d);
                let recadre = if xpar > xfirst + xperiod + tolx {
                    Recadre::Decrease
                } else if xpar < xfirst - tolx {
                    Recadre::Increase
                } else {
                    Recadre::Nothing
                };
                return Ok((recadre, NO_PARAMETER));
            }
            // A line across it.
            let reverse = (if on_u { d2d.y() } else { d2d.x() }) < 0.0;
            let xfactor = if reverse { -1.0 } else { 1.0 };
            let (min, max) = if reverse { (l, f) } else { (f, l) };
            let maxx = x_of(&pc.d0(max)?);
            let minx = x_of(&pc.d0(min)?);
            let (recadre, maxsup) = fun_tool_recadre(minx, maxx, xfirst, xlast, tolx);
            let mut parsp_e = NO_PARAMETER;
            if recadre == Recadre::SplitEdge {
                let xbound = if maxsup { xperiod } else { 0.0 };
                parsp_e = max - xfactor * (maxx - xbound);
            }
            return Ok((recadre, parsp_e));
        }

        let gc2d = Geom2dAdaptorCurve::with_bounds(&Arc::clone(&pc), f, l)?;
        let mut bn2d = BndBox2d::default();
        add_curve2d(&gc2d, bt::tolerance_edge(e).max(tol), &mut bn2d)?;
        let (umin, vmin, umax, vmax) = bn2d.get().map_err(|_| Error::Construction("Bnd_Box is void"))?;
        let (xmin, xmax) = if on_u { (umin, umax) } else { (vmin, vmax) };
        let (recadre, _) = fun_tool_recadre(xmin, xmax, xfirst, xlast, tolx);
        // The C++ does not find where a curve that is no line crosses the end of the period.
        Ok((if recadre == Recadre::SplitEdge { Recadre::Nothing } else { recadre }, NO_PARAMETER))
    }
}

/// `FUN_tool_recadre(minx, maxx, xfirst, xlast, tolx, maxsup)`, and whether the end lies above the period.
fn fun_tool_recadre(minx: f64, maxx: f64, xfirst: f64, xlast: f64, tolx: f64) -> (Recadre, bool) {
    let maxinf = maxx < xfirst + tolx;
    let mininf = minx < xfirst - tolx;
    let maxsup = maxx > xlast + tolx;
    let minsup = minx > xlast - tolx;
    let maxok = xfirst - tolx < maxx && maxx < xlast + tolx;
    let minok = xfirst - tolx < minx && minx < xlast + tolx;
    let recadre = if maxinf {
        Recadre::Increase
    } else if minsup {
        Recadre::Decrease
    } else if (mininf && maxok) || (minok && maxsup) {
        Recadre::SplitEdge
    } else {
        Recadre::Nothing
    };
    (recadre, maxsup)
}
