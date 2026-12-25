// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `Draft_Modification.{hxx,cxx}`: the new surfaces, curves and points of a shape whose faces are tilted. The
//! computation is in `modification_1` (`Draft_Modification_1.cxx`).

use std::sync::Arc;

use occt_brepadaptor::{Curve2dAdaptor, CurveAdaptor, CurveOnSurface, SurfaceAdaptor};
use occt_brepbuilder2::modifier::{Modification, NewSurface};
use occt_brepbuilder2::Error as ModError;
use occt_geom::geom2d::{GeomCurve2d, HCurve2d};
use occt_geom::{
    Curve, Geom2dAdaptorCurve, GeomAdaptorCurve, GeomAdaptorSurface, GeomCurve, GeomSurface, HCurve, HSurface, Surface,
    TrimmedCurve,
};
use occt_gp::{precision, Dir, Pln, Pnt, Vec2d};
use occt_projapprox::check_curve_on_surface::CheckCurveOnSurface;
use occt_topo::brep::{tool as bt, Continuity};
use occt_topo::{
    top_exp, Builder, Edge, Face, IndexedDataMapOfShape, IndexedDataMapOfShapeListOfShape, Location,
    Shape, ShapeEnum, Vertex,
};

use super::{DraftErrorStatus, EdgeInfo, FaceInfo, VertexInfo};
use crate::error::{Error, Result};

/// `Draft_Modification`
#[derive(Clone, Default)]
pub struct DraftModification {
    pub(super) f_map: IndexedDataMapOfShape<FaceInfo>,
    pub(super) e_map: IndexedDataMapOfShape<EdgeInfo>,
    pub(super) v_map: IndexedDataMapOfShape<VertexInfo>,
    pub(super) comp: bool,
    pub(super) shape: Shape,
    pub(super) bad_shape: Shape,
    pub(super) err_stat: DraftErrorStatus,
    pub(super) cur_face: Face,
    pub(super) conne_f: Vec<Shape>,
    pub(super) ef_map: IndexedDataMapOfShapeListOfShape,
}

impl DraftModification {
    pub fn new(s: &Shape) -> Self {
        let mut m = Self::default();
        m.init(s);
        m
    }

    /// Removes all faces, and the shape's faces round each edge.
    pub fn clear(&mut self) {
        self.comp = false;
        self.f_map.clear();
        self.e_map.clear();
        self.v_map.clear();
        self.ef_map.clear();
        self.bad_shape = Shape::default();
        self.err_stat = DraftErrorStatus::NoError;
    }

    /// Changes the shape and removes all faces.
    pub fn init(&mut self, s: &Shape) {
        self.shape = s.clone();
        self.clear();
        top_exp::map_shapes_and_ancestors(&self.shape, ShapeEnum::Edge, ShapeEnum::Face, &mut self.ef_map);
    }

    /// Adds the face `f` and the faces tangent to it. `angle`: the draft angle; `direction`: that of pulling;
    /// `neutral_plane`: where the faces keep their place; `flag`: which side of it grows (C++ default: true). False
    /// when the face cannot be drafted; `problematic_shape` says where.
    pub fn add(&mut self, f: &Face, direction: &Dir, angle: f64, neutral_plane: &Pln, flag: bool) -> Result<bool> {
        if !self.bad_shape.is_null() {
            return Err(Error::Construction("Draft_Modification::Add"));
        }
        if self.comp {
            self.clear();
        }
        self.cur_face = f.clone();
        self.internal_add(f, direction, angle, neutral_plane, flag)
    }

    /// Removes the face `f` and those that were added with it.
    pub fn remove(&mut self, f: &Face) -> Result<()> {
        let Some(info) = self.f_map.seek(f).filter(|_| !self.comp) else {
            return Err(Error::NoSuchObject("Draft_Modification::Remove"));
        };
        self.cur_face = info.root_face().clone();
        self.conne_f = self.faces_of_root();
        if self.conne_f.iter().any(|f| f.is_same(&self.bad_shape)) {
            self.bad_shape = Shape::default();
        }
        for f in &self.conne_f {
            self.f_map.remove_from_index(self.f_map.find_index(f));
        }
        let of_root = |(e, i): (&Shape, &EdgeInfo)| i.root_face().is_same(&self.cur_face).then(|| e.clone());
        self.conne_f = self.e_map.iter().filter_map(of_root).collect();
        for e in &self.conne_f {
            self.e_map.remove_from_index(self.e_map.find_index(e));
        }
        Ok(())
    }

    /// The faces that were added with `cur_face`.
    fn faces_of_root(&self) -> Vec<Shape> {
        let of_root = |(f, i): (&Shape, &FaceInfo)| i.root_face().is_same(&self.cur_face).then(|| f.clone());
        self.f_map.iter().filter_map(of_root).collect()
    }

    /// Whether `perform` has computed all new surfaces, curves and points.
    pub fn is_done(&self) -> bool {
        self.comp && self.bad_shape.is_null()
    }

    pub fn error(&self) -> DraftErrorStatus {
        self.err_stat
    }

    /// The face, edge or vertex that could not be computed. Null when there is none.
    pub fn problematic_shape(&self) -> &Shape {
        &self.bad_shape
    }

    /// All faces that were added with `f`, `f` among them.
    pub fn connected_faces(&mut self, f: &Face) -> Result<&[Shape]> {
        let info = self.f_map.seek(f).ok_or(Error::NoSuchObject("Draft_Modification::ConnectedFaces"))?;
        if !self.is_done() {
            return Err(Error::NotDone("Draft_Modification::ConnectedFaces"));
        }
        self.cur_face = info.root_face().clone();
        self.conne_f = self.faces_of_root();
        Ok(&self.conne_f)
    }

    /// All faces that were added.
    pub fn modified_faces(&mut self) -> Result<&[Shape]> {
        if !self.bad_shape.is_null() {
            return Err(Error::NotDone("Draft_Modification::ModifiedFaces"));
        }
        let of_draft = |(f, i): (&Shape, &FaceInfo)| (!i.root_face().is_null()).then(|| f.clone());
        self.conne_f = self.f_map.iter().filter_map(of_draft).collect();
        Ok(&self.conne_f)
    }

    fn check_done(&self) -> occt_brepbuilder2::Result<()> {
        if self.is_done() {
            Ok(())
        } else {
            Err(ModError::Domain("Draft_Modification"))
        }
    }
}

impl Modification for DraftModification {
    fn new_surface(&self, f: &Face) -> occt_brepbuilder2::Result<Option<NewSurface>> {
        self.check_done()?;
        Ok(self.f_map.seek(f).filter(|i| i.new_geometry()).map(|i| NewSurface {
            surface: i.geometry.clone(),
            loc: Location::default(),
            tol: bt::tolerance_face(f),
            rev_wires: false,
            rev_face: false,
        }))
    }

    fn new_curve(&self, e: &Edge) -> occt_brepbuilder2::Result<Option<(Option<HCurve>, Location, f64)>> {
        self.check_done()?;
        Ok(self.e_map.seek(e).filter(|i| i.new_geometry()).map(|i| {
            let (tol, tol_e) = (i.tolerance(), bt::tolerance_edge(e));
            (i.geometry.clone(), Location::default(), if tol < tol_e { tol_e } else { tol })
        }))
    }

    fn new_point(&self, v: &Vertex) -> occt_brepbuilder2::Result<Option<(Pnt, f64)>> {
        self.check_done()?;
        self.v_map.seek(v).map(|i| Ok((i.geometry, bt::try_tolerance_vertex(v)?))).transpose()
    }

    fn new_curve2d(
        &self,
        e: &Edge,
        f: &Face,
        new_e: &Edge,
        _new_f: Option<&Face>,
    ) -> occt_brepbuilder2::Result<Option<(Option<HCurve2d>, f64)>> {
        self.check_done()?;
        self.compute_curve2d(e, f, new_e).map_err(mod_error)
    }

    fn new_parameter(&self, v: &Vertex, e: &Edge) -> occt_brepbuilder2::Result<Option<(f64, f64)>> {
        self.check_done()?;
        self.compute_parameter(v, e).map_err(mod_error)
    }

    fn continuity(
        &self,
        e: &Edge,
        f1: &Face,
        f2: &Face,
        _new_e: &Edge,
        _new_f1: &Face,
        _new_f2: &Face,
    ) -> occt_brepbuilder2::Result<Continuity> {
        Ok(bt::continuity_faces(e, f1, f2))
    }
}

/// The error as one of the crate that calls a `Modification`.
fn mod_error(e: Error) -> ModError {
    match e {
        Error::BRepBuilder2(e) => e,
        Error::Geom(e) => ModError::Geom(e),
        Error::Gp(e) => ModError::Gp(e),
        Error::Topo(e) => ModError::Topo(e),
        Error::BRepAdaptor(e) => ModError::Adaptor(e),
        Error::NullObject(m) => ModError::NullObject(m),
        Error::NoSuchObject(m) => ModError::NoSuchObject(m),
        Error::NotImplemented(m) => ModError::NotImplemented(m),
        Error::Domain(m) => ModError::Domain(m),
        _ => ModError::Failure("Draft_Modification"),
    }
}

impl DraftModification {
    /// `Draft_Modification::NewCurve2d`: the pcurve of the new edge `new_e` on the new surface of `f`.
    fn compute_curve2d(&self, e: &Edge, f: &Face, new_e: &Edge) -> Result<Option<(Option<HCurve2d>, f64)>> {
        const NAME: &str = "Draft_Modification::NewCurve2d";
        let Some(einf) = self.e_map.seek(e) else {
            return Ok(None);
        };
        let (mut fp, mut lp) = bt::range(new_e);
        let mut sb = self.f_map.seek(f).ok_or(Error::NoSuchObject(NAME))?.geometry.clone();
        let mut c = if einf.first_face().is_same(f) && einf.first_pc.is_some() {
            einf.first_pc.clone()
        } else if einf.second_face().is_same(f) && einf.second_pc.is_some() {
            einf.second_pc.clone()
        } else {
            if !einf.new_geometry() {
                let (fpi, lpi) = bt::range(e);
                if fpi <= fp && fp <= lpi && fpi <= lp && lp <= lpi {
                    return Ok(None);
                }
            }
            let geometry = einf.geometry.clone().ok_or(Error::NullObject(NAME))?;
            let tc = Curve::Trimmed(TrimmedCurve::new(geometry, fp, lp, true, true)?);
            fp = tc.first_parameter();
            lp = tc.last_parameter();
            Builder.range(new_e, fp, lp, false)?;
            let s = sb.as_ref().ok_or(Error::NullObject(NAME))?;
            let tol = bt::tolerance_edge(e);
            occt_projapprox::geom_proj_lib::curve2d_range(&Arc::new(tc), fp, lp, s, tol)?.0
        }
        .ok_or(Error::NullObject(NAME))?;

        if let Some(Surface::RectangularTrimmed(t)) = sb.as_deref() {
            sb = Some(t.basis_surface().clone());
        }
        let sb = sb.ok_or(Error::NullObject(NAME))?;
        let je_recadre = match sb.as_ref() {
            Surface::LinearExtrusion(s) => matches!(s.basis_curve().as_ref(), Curve::Circle(_)),
            Surface::Cylinder(_) | Surface::Sphere(_) | Surface::Cone(_) => true,
            _ => false,
        };
        if je_recadre {
            // Put the pcurve where the old one is, not a turn beside it.
            let vectra = Vec2d::new(2.0 * std::f64::consts::PI, 0.0);
            let (a_c2de, a_t1, a_t2, _) = bt::curve_on_surface(e, f);
            let pf = a_c2de.ok_or(Error::NullObject(NAME))?.value(0.5 * (a_t1 + a_t2))?;
            let new_pf = c.value(0.5 * (fp + lp))?;
            let a_d2 = new_pf.square_distance(&pf);
            for v in [vectra, vectra.reversed()] {
                if new_pf.translated(&v).square_distance(&pf) < a_d2 {
                    let mut moved = c.as_ref().clone();
                    moved.translate(&v)?;
                    c = Arc::new(moved);
                    break;
                }
            }
        }
        let (a_c3d, fp, lp) = bt::curve_transformed(new_e)?;
        let a_c3d = a_c3d.ok_or(Error::NullObject(NAME))?;
        let tol = eval_and_update_tol(new_e, &a_c3d, &c, &sb, fp, lp)?;
        Ok(Some((Some(c), tol)))
    }

    /// `Draft_Modification::NewParameter`: the parameter of the new vertex of `v` on the new edge of `e`.
    fn compute_parameter(&self, v: &Vertex, e: &Edge) -> Result<Option<(f64, f64)>> {
        const NAME: &str = "Draft_Modification::NewParameter";
        let Some(info) = self.v_map.seek(v) else {
            return Ok(None);
        };
        let mut p = info.parameter(e)?;
        let gc = &self.e_map.seek(e).ok_or(Error::NoSuchObject(NAME))?.geometry;
        let gc = gc.as_ref().ok_or(Error::NullObject(NAME))?;
        if gc.is_closed() {
            let fv = top_exp::first_vertex(e, false);
            let mut paramf = match self.v_map.seek(&fv) {
                Some(info) => info.parameter(e)?,
                None => bt::parameter(&fv, e)?,
            };
            let (first_par, last_par) = (gc.first_parameter(), gc.last_parameter());
            let is_first = v.is_equal(&fv.oriented(e.orientation()));
            if (paramf - last_par).abs() <= precision::p_confusion() {
                paramf = first_par;
                if is_first {
                    p = paramf;
                }
            }
            if !is_first && p <= paramf {
                if gc.is_periodic() {
                    p += gc.period()?;
                } else {
                    p = gc.last_parameter();
                }
            }
        }
        Ok(Some((p, bt::try_tolerance_vertex(v)?.max(bt::tolerance_edge(e)))))
    }
}

/// `BRepTools::EvalAndUpdateTol`: raises the tolerance of the edge to the largest distance between the curve and the
/// pcurve on the surface, and gives the tolerance.
pub fn eval_and_update_tol(
    the_e: &Edge,
    c3d: &HCurve,
    c2d: &HCurve2d,
    s: &HSurface,
    f: f64,
    l: f64,
) -> Result<f64> {
    let (mut first, mut last) = (f, l);
    if !c3d.is_periodic() {
        first = first.max(c3d.first_parameter());
        last = last.min(c3d.last_parameter());
    }
    if !c2d.is_periodic() {
        first = first.max(c2d.first_parameter());
        last = last.min(c2d.last_parameter());
    }
    let curve = CurveAdaptor::from(GeomAdaptorCurve::with_bounds(c3d, first, last)?);
    let pcurve = Curve2dAdaptor::Geom(Geom2dAdaptorCurve::with_bounds(c2d, first, last)?);
    let on_surface = CurveOnSurface::new(pcurve, SurfaceAdaptor::Geom(GeomAdaptorSurface::new(s)?))?;
    let mut ct = CheckCurveOnSurface::new(&curve, precision::p_confusion());
    ct.perform(&on_surface);
    let mut newtol = 0.0;
    if ct.is_done() {
        newtol = ct.max_distance();
    } else if ct.error_status() == 3 || ct.error_status() == 2 && (c3d.is_periodic() || c2d.is_periodic()) {
        // Measure at some points.
        const NBINT: i32 = 22;
        let dt = ((last - first) / f64::from(NBINT)).max(precision::confusion());
        let square_distance = |t: f64| -> Result<f64> {
            let p2d = c2d.d0(t)?;
            Ok(s.d0(p2d.x(), p2d.y())?.square_distance(&c3d.d0(t)?))
        };
        let mut dmax = 0.0;
        let mut cnt = 0;
        let mut t = first;
        while t <= last {
            occt_parallel::tick();
            cnt += 1;
            dmax = f64::max(dmax, square_distance(t)?);
            t += dt;
        }
        if cnt < NBINT + 1 {
            dmax = f64::max(dmax, square_distance(last)?);
        }
        newtol = 1.2 * dmax.sqrt();
    }
    let mut tol = bt::tolerance_edge(the_e);
    if newtol > tol {
        tol = newtol;
        Builder.update_edge_tol(the_e, tol)?;
    }
    Ok(tol)
}
