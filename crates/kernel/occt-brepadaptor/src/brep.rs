// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepAdaptor_Curve, BRepAdaptor_Curve2d and BRepAdaptor_Surface.
//!
//! Port of BRepAdaptor_Curve.cxx, BRepAdaptor_Curve2d.cxx and BRepAdaptor_Surface.cxx (TKBRep). In OCCT 8 these are
//! GeomAdaptor_TransformedCurve / Geom2dAdaptor_Curve / GeomAdaptor_TransformedSurface with the edge or face kept
//! beside; they deref to those.

use std::ops::{Deref, DerefMut};

use crate::adaptor2d::Curve2dAdaptor;
use crate::curve::TransformedCurve;
use crate::curve_on_surface::CurveOnSurface;
use crate::error::{Error, Result};
use crate::surface::{SurfaceAdaptor, TransformedSurface};
use occt_geom::{CurveD1, CurveD2, CurveD3, Geom2dAdaptorCurve, GeomAdaptorCurve, GeomAdaptorSurface, HSurface};
use occt_gp::Pnt;
use occt_topo::brep::tool as bt;
use occt_topo::{Edge, Face};

/// BRepAdaptor_Curve: the 3D curve of an edge (or its first pcurve on its surface when it has none), or the
/// pcurve of an edge on a face, in the edge's or face's location.
#[derive(Clone, Debug, Default)]
pub struct BRepAdaptorCurve {
    tc: TransformedCurve,
    edge: Edge,
}

impl Deref for BRepAdaptorCurve {
    type Target = TransformedCurve;
    fn deref(&self) -> &TransformedCurve {
        &self.tc
    }
}
impl DerefMut for BRepAdaptorCurve {
    fn deref_mut(&mut self) -> &mut TransformedCurve {
        &mut self.tc
    }
}

impl BRepAdaptorCurve {
    /// BRepAdaptor_Curve(E).
    pub fn new(e: &Edge) -> Result<BRepAdaptorCurve> {
        let mut c = BRepAdaptorCurve::default();
        c.initialize(e)?;
        Ok(c)
    }
    /// BRepAdaptor_Curve(E, F).
    pub fn on_face(e: &Edge, f: &Face) -> Result<BRepAdaptorCurve> {
        let mut c = BRepAdaptorCurve::default();
        c.initialize_on_face(e, f)?;
        Ok(c)
    }
    /// Reset.
    pub fn reset(&mut self) {
        *self = BRepAdaptorCurve::default();
    }
    /// Initialize(E): the 3D curve, else the first curve on surface (Standard_NullObject "No geometry" when the
    /// edge has neither).
    pub fn initialize(&mut self, e: &Edge) -> Result<()> {
        self.tc.con_surf = None;
        self.edge = e.clone();
        let (c, l, pf, pl) = bt::curve(e);
        let loc;
        if let Some(c) = c {
            self.tc.curve.load_with_bounds(&c, pf, pl)?;
            loc = l;
        } else {
            let (pc, s, l2, pf, pl) = bt::curve_on_surface_first(e);
            match (pc, s) {
                (Some(pc), Some(s)) => {
                    let hs = GeomAdaptorSurface::new(&s)?;
                    let hc = Geom2dAdaptorCurve::with_bounds(&pc, pf, pl)?;
                    self.tc.con_surf =
                        Some(Box::new(CurveOnSurface::new(Curve2dAdaptor::Geom(hc), SurfaceAdaptor::Geom(hs))?));
                    loc = l2;
                }
                _ => return Err(Error::NullObject("BRepAdaptor_Curve::No geometry")),
            }
        }
        self.tc.trsf = *loc.transformation();
        Ok(())
    }
    /// Initialize(E, F): the pcurve of E on F, on F's surface, in F's location.
    pub fn initialize_on_face(&mut self, e: &Edge, f: &Face) -> Result<()> {
        self.tc.con_surf = None;
        self.edge = e.clone();
        let (s, l) = bt::surface(f);
        let (pc, pf, pl, _) = bt::curve_on_surface(e, f);
        let s = s.ok_or(Error::NullObject("BRepAdaptor_Curve: face without surface"))?;
        let pc = pc.ok_or(Error::NullObject("BRepAdaptor_Curve: edge without pcurve on the face"))?;
        let hs = GeomAdaptorSurface::new(&s)?;
        let hc = Geom2dAdaptorCurve::with_bounds(&pc, pf, pl)?;
        self.tc.con_surf = Some(Box::new(CurveOnSurface::new(Curve2dAdaptor::Geom(hc), SurfaceAdaptor::Geom(hs))?));
        self.tc.trsf = *l.transformation();
        Ok(())
    }
    /// Edge().
    pub fn edge(&self) -> &Edge {
        &self.edge
    }
    /// Tolerance(): the edge's tolerance.
    pub fn tolerance(&self) -> f64 {
        bt::tolerance_edge(&self.edge)
    }
    /// Is3DCurve / IsCurveOnSurface are on the transformed curve; the GeomAdaptor_Curve is `curve()`.
    pub fn geom_curve(&self) -> &GeomAdaptorCurve {
        self.tc.curve()
    }
    /// Trim: a copy keeping the edge and the transformation.
    pub fn trim(&self, first: f64, last: f64, tol: f64) -> Result<BRepAdaptorCurve> {
        Ok(BRepAdaptorCurve { tc: self.tc.trim(first, last, tol)?, edge: self.edge.clone() })
    }
}

/// For BRepLProp_CLProps.
impl occt_geom::LPropCurve for BRepAdaptorCurve {
    fn first_parameter(&self) -> f64 {
        self.tc.first_parameter()
    }
    fn last_parameter(&self) -> f64 {
        self.tc.last_parameter()
    }
    fn d0(&self, u: f64) -> occt_geom::Result<Pnt> {
        self.tc.d0(u).map_err(of_geom)
    }
    fn d1(&self, u: f64) -> occt_geom::Result<CurveD1> {
        self.tc.d1(u).map_err(of_geom)
    }
    fn d2(&self, u: f64) -> occt_geom::Result<CurveD2> {
        self.tc.d2(u).map_err(of_geom)
    }
    fn d3(&self, u: f64) -> occt_geom::Result<CurveD3> {
        self.tc.d3(u).map_err(of_geom)
    }
}

fn of_geom(e: Error) -> occt_geom::Error {
    match e {
        Error::Geom(e) => e,
        _ => occt_geom::Error::Failure("BRepAdaptor_Curve"),
    }
}

/// BRepAdaptor_Curve2d: the pcurve of an edge on a face (a Geom2dAdaptor_Curve).
#[derive(Clone, Debug, Default)]
pub struct BRepAdaptorCurve2d {
    curve: Geom2dAdaptorCurve,
    edge: Edge,
    face: Face,
}

impl Deref for BRepAdaptorCurve2d {
    type Target = Geom2dAdaptorCurve;
    fn deref(&self) -> &Geom2dAdaptorCurve {
        &self.curve
    }
}

impl BRepAdaptorCurve2d {
    /// BRepAdaptor_Curve2d(E, F).
    pub fn new(e: &Edge, f: &Face) -> Result<BRepAdaptorCurve2d> {
        let mut c = BRepAdaptorCurve2d::default();
        c.initialize(e, f)?;
        Ok(c)
    }
    /// Initialize(E, F): loads the pcurve when there is one (else the adaptor stays empty, as in OCCT).
    pub fn initialize(&mut self, e: &Edge, f: &Face) -> Result<()> {
        self.edge = e.clone();
        self.face = f.clone();
        let (pc, first, last, _) = bt::curve_on_surface(e, f);
        if let Some(pc) = pc {
            self.curve.load_with_bounds(&pc, first, last)?;
        } else if let (s @ Some(_), l) = bt::surface(f) {
            // `curve_on_surface` gives no curve also where the projection on a plane is not ported: that is an error.
            if let Err(e) = bt::curve_on_plane(e, s.as_ref(), &l) {
                if let occt_extrema::Error::NotImplemented(m) = e {
                    return Err(Error::NotImplemented(m));
                }
            }
        }
        Ok(())
    }
    pub fn edge(&self) -> &Edge {
        &self.edge
    }
    pub fn face(&self) -> &Face {
        &self.face
    }
    /// The Geom2dAdaptor_Curve.
    pub fn adaptor(&self) -> &Geom2dAdaptorCurve {
        &self.curve
    }
    /// As an Adaptor2d_Curve2d.
    pub fn to_curve2d(&self) -> Curve2dAdaptor {
        Curve2dAdaptor::Geom(self.curve.clone())
    }
    /// As an Adaptor2d_Curve2d that still knows its edge and face (`Curve2dAdaptor::as_brep`).
    pub fn to_curve2d_of_edge(&self) -> Curve2dAdaptor {
        Curve2dAdaptor::BRep(Box::new(self.clone()))
    }
}

/// BRepAdaptor_Surface: the surface of a face in the face's location, bounded by the face's UV box (restriction
/// on) or by the surface's own bounds.
#[derive(Clone, Debug, Default)]
pub struct BRepAdaptorSurface {
    ts: TransformedSurface,
    face: Face,
}

impl Deref for BRepAdaptorSurface {
    type Target = TransformedSurface;
    fn deref(&self) -> &TransformedSurface {
        &self.ts
    }
}

impl BRepAdaptorSurface {
    /// BRepAdaptor_Surface(F, R = true).
    pub fn new(f: &Face, restriction: bool) -> Result<BRepAdaptorSurface> {
        let mut s = BRepAdaptorSurface::default();
        s.initialize(f, restriction)?;
        Ok(s)
    }
    /// Initialize(F, Restriction): with Restriction the bounds are BRepTools::UVBounds(F).
    pub fn initialize(&mut self, f: &Face, restriction: bool) -> Result<()> {
        if f.is_null() {
            return Ok(());
        }
        self.face = f.clone();
        let (s, l) = bt::surface(f);
        let Some(s) = s else { return Ok(()) };
        if restriction {
            let (umin, umax, vmin, vmax) = occt_bndbase::uv_bounds::uv_bounds(f)?;
            self.ts.load_with_bounds(&s, umin, umax, vmin, vmax, l.transformation(), 0., 0.)?;
        } else {
            self.ts.load(&s, l.transformation())?;
        }
        Ok(())
    }
    /// Load(S, UFirst, ULast, VFirst, VLast, Trsf(), ToleranceU(), ToleranceV()): another surface or other bounds for the
    /// same face.
    pub fn load_with_bounds(&mut self, s: &HSurface, u1: f64, u2: f64, v1: f64, v2: f64) -> Result<()> {
        let (trsf, tol_u, tol_v) = (*self.ts.trsf(), self.ts.tolerance_u(), self.ts.tolerance_v());
        self.ts.load_with_bounds(s, u1, u2, v1, v2, &trsf, tol_u, tol_v)
    }
    pub fn face(&self) -> &Face {
        &self.face
    }
    /// Tolerance(): the face's tolerance.
    pub fn tolerance(&self) -> f64 {
        bt::tolerance_face(&self.face)
    }
    /// The transformed-surface adaptor.
    pub fn transformed(&self) -> &TransformedSurface {
        &self.ts
    }
    /// As an Adaptor3d_Surface, which still knows its face (`SurfaceAdaptor::brep_face`).
    pub fn to_surface(&self) -> SurfaceAdaptor {
        SurfaceAdaptor::Transformed(Box::new(self.ts.clone().of_face(&self.face)))
    }
    /// `occ::down_cast<BRepAdaptor_Surface>`: `None` when the surface is not that of a face.
    pub fn from_surface(s: &SurfaceAdaptor) -> Option<BRepAdaptorSurface> {
        match s {
            SurfaceAdaptor::Transformed(ts) => s.brep_face().map(|f| BRepAdaptorSurface { ts: (**ts).clone(), face: f.clone() }),
            _ => None,
        }
    }
}
