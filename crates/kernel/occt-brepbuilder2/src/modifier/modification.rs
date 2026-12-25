// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepTools_Modification (the interface BRepTools_Modifier calls) and two of its subclasses:
//! BRepTools_TrsfModification and BRepTools_CopyModification.

use std::sync::Arc;

use occt_geom::geom2d::{Curve2d, GeomCurve2d, HCurve2d, TrimmedCurve2d};
use occt_classify::ext_pc2d::ExtPC2d;
use occt_geom::{Geom2dAdaptorCurve, GeomAdaptorSurface, GeomCurve, GeomSurface, HCurve, HSurface, SurfaceType};
use occt_gp::{precision, Dir, Pnt, Pnt2d, Trsf, TrsfForm};
use occt_topo::brep::tool as bt;
use occt_topo::brep::Continuity;
use occt_topo::poly::{HTriangulation, Polygon3D, PolygonOnTriangulation, Triangulation};
use occt_topo::{Edge, Face, Location, Orientation, Vertex};

use super::gtransform::gtransform;
use crate::{Error, Result};

/// TopLoc_Location::ScalePrec().
pub(super) const SCALE_PREC: f64 = 1.0e-14;

/// NewSurface's answer: (surface, location, tolerance, RevWires, RevFace).
pub struct NewSurface {
    pub surface: Option<HSurface>,
    pub loc: Location,
    pub tol: f64,
    pub rev_wires: bool,
    pub rev_face: bool,
}

/// BRepTools_Modification: `Ok(None)` is `false` (no new geometry).
pub trait Modification {
    fn new_surface(&self, f: &Face) -> Result<Option<NewSurface>>;
    /// (curve, location, tolerance); the curve may be null.
    fn new_curve(&self, e: &Edge) -> Result<Option<(Option<HCurve>, Location, f64)>>;
    fn new_point(&self, v: &Vertex) -> Result<Option<(Pnt, f64)>>;
    /// (pcurve, tolerance). `new_f` is None for OCCT's null TopoDS_Face.
    fn new_curve2d(&self, e: &Edge, f: &Face, new_e: &Edge, new_f: Option<&Face>) -> Result<Option<(Option<HCurve2d>, f64)>>;
    /// (parameter, tolerance).
    fn new_parameter(&self, v: &Vertex, e: &Edge) -> Result<Option<(f64, f64)>>;
    fn continuity(&self, e: &Edge, f1: &Face, f2: &Face, new_e: &Edge, new_f1: &Face, new_f2: &Face) -> Result<Continuity>;
    fn new_triangulation(&self, _f: &Face) -> Result<Option<HTriangulation>> {
        Ok(None)
    }
    fn new_polygon(&self, _e: &Edge) -> Result<Option<Arc<Polygon3D>>> {
        Ok(None)
    }
    fn new_polygon_on_triangulation(&self, _e: &Edge, _f: &Face) -> Result<Option<Arc<PolygonOnTriangulation>>> {
        Ok(None)
    }
}

/// The polygon of the edge on the triangulation of the face.
pub(super) fn polygon_of(e: &Edge, f: &Face) -> Option<Arc<PolygonOnTriangulation>> {
    let (t, loc) = bt::triangulation(f);
    bt::polygon_on_triangulation(e, Some(&t?), &loc)
}

/// The triangles of a mirrored face go around the other way.
pub(super) fn reverse_triangles(t: &mut Triangulation) {
    t.triangles.iter_mut().for_each(|n| n.swap(1, 2));
}

/// The direction of a stored normal.
pub(super) fn normal_dir(n: [f32; 3]) -> Result<Dir> {
    Ok(Dir::new(n[0] as f64, n[1] as f64, n[2] as f64)?)
}

/// GeomLib_Tool::Parameter(Curve, Point, MaxDist, U) of a curve in the plane: 0 where there is none within MaxDist.
fn geomlib_tool_parameter_2d(c: &HCurve2d, p: &Pnt2d, max_dist: f64) -> Result<f64> {
    let gac = Geom2dAdaptorCurve::new(c)?;
    let ext = ExtPC2d::new(p, &gac, 1.0e-10)?;
    if !ext.is_done() {
        return Ok(0.0);
    }
    let mut best: Option<(f64, i32)> = None;
    for i in 1..=ext.nb_ext()? {
        let d = ext.square_distance(i)?;
        if d < best.map_or(f64::MAX, |b| b.0) {
            best = Some((d, i));
        }
    }
    match best {
        Some((d, i)) if d <= max_dist * max_dist => Ok(ext.point(i)?.parameter()),
        _ => Ok(0.0),
    }
}

/// representationTransformation (anonymous namespace of BRepTools_TrsfModification.cxx).
fn representation(t: &Trsf, src: &Location, dst: &Location) -> Result<Trsf> {
    if src.is_identity() && dst.is_identity() {
        return Ok(*t);
    }
    Ok(dst.transformation().inverted()? * *t * *src.transformation())
}

/// BRepTools_TrsfModification
pub struct TrsfModification {
    pub trsf: Trsf,
    /// IsCopyMesh
    pub copy_mesh: bool,
}

impl TrsfModification {
    pub fn new(t: &Trsf) -> Self {
        TrsfModification { trsf: *t, copy_mesh: false }
    }
    fn ascale(&self) -> f64 {
        self.trsf.scale_factor().abs()
    }
}

impl Modification for TrsfModification {
    fn new_surface(&self, f: &Face) -> Result<Option<NewSurface>> {
        let (s, l) = bt::surface(f);
        let s = match s {
            Some(s) => s,
            None => return Ok(None),
        };
        let mut tol = bt::tolerance_face(f);
        tol *= self.ascale();
        let rev_face = self.trsf.is_negative();
        let lt = representation(&self.trsf, &l, &l)?;
        let s = Arc::new(s.transformed(&lt)?);
        Ok(Some(NewSurface { surface: Some(s), loc: l, tol, rev_wires: false, rev_face }))
    }
    fn new_curve(&self, e: &Edge) -> Result<Option<(Option<HCurve>, Location, f64)>> {
        let (c, l, _, _) = bt::curve(e);
        let mut tol = bt::tolerance_edge(e);
        tol *= self.ascale();
        let c = match c {
            Some(c) => {
                let lt = representation(&self.trsf, &l, &l)?;
                Some(Arc::new(c.transformed(&lt)?))
            }
            None => None,
        };
        Ok(Some((c, l, tol)))
    }
    fn new_point(&self, v: &Vertex) -> Result<Option<(Pnt, f64)>> {
        let mut p = bt::pnt(v);
        let mut tol = bt::tolerance_vertex(v);
        tol *= self.ascale();
        p.transform(&self.trsf);
        Ok(Some((p, tol)))
    }
    fn new_curve2d(&self, e: &Edge, f: &Face, _: &Edge, _: Option<&Face>) -> Result<Option<(Option<HCurve2d>, f64)>> {
        let mut tol = bt::tolerance_edge(e);
        let scale = self.trsf.scale_factor();
        tol *= scale.abs();
        let (s, loc) = bt::surface(f);
        let s = match s {
            Some(s) => s,
            None => return Ok(None),
        };
        if GeomAdaptorSurface::new(&s)?.get_type() == SurfaceType::Plane {
            return Ok(None);
        }
        let (newc, mut fp, mut lp, _) = bt::curve_on_surface(e, f);
        let mut newc = match newc {
            Some(c) => c,
            None => return Ok(None),
        };
        if let Curve2d::Trimmed(tc) = newc.as_ref() {
            newc = tc.basis_curve().clone();
        }
        let (fc, lc) = (newc.first_parameter(), newc.last_parameter());
        if !newc.is_periodic() {
            let pc = precision::p_confusion();
            if fc - fp > pc {
                fp = fc;
            }
            if lp - lc > pc {
                lp = lc;
            }
            if (lp - fp).abs() < pc {
                if (fp - fc).abs() < pc && !precision::is_infinite(lc) {
                    lp = lc;
                } else if !precision::is_infinite(fc) {
                    fp = fc;
                }
            }
        }
        let (mut newf, mut newl) = (fp, lp);
        if scale.abs() != 1.0 {
            newc = Arc::new(Curve2d::Trimmed(TrimmedCurve2d::with_defaults(newc, fp, lp)?));
            let lt = representation(&self.trsf, &loc, &loc)?;
            let gtrsf = s.parametric_transformation(&lt);
            if gtrsf.form() != TrsfForm::Identity {
                newc = match gtransform(&newc, &gtrsf)? {
                    Some(c) => c,
                    None => return Err(Error::Domain("TrsfModification:Error in NewCurve2d")),
                };
                newf = newc.first_parameter();
                newl = newc.last_parameter();
            }
        }
        let (v1, v2) = occt_topo::top_exp::vertices(e, false);
        let efor = e.oriented(Orientation::Forward);
        if let Some((p, _)) = self.new_parameter(&v1, &efor)? {
            fp = p;
        }
        if let Some((p, _)) = self.new_parameter(&v2, &efor)? {
            lp = p;
        }
        let c = occt_approx2::geomlib::same_range(precision::p_confusion(), &newc, newf, newl, fp, lp)?;
        Ok(Some((c, tol)))
    }
    fn new_parameter(&self, v: &Vertex, e: &Edge) -> Result<Option<(f64, f64)>> {
        if v.is_null() {
            return Ok(None);
        }
        let mut tol = bt::tolerance_vertex(v);
        tol *= self.ascale();
        let mut p = bt::parameter(v, e)?;
        let (c, loc, _, _) = bt::curve(e);
        if let Some(c) = c {
            let lt = representation(&self.trsf, &loc, &loc)?;
            p = c.transformed_parameter(p, &lt);
        }
        Ok(Some((p, tol)))
    }
    fn continuity(&self, e: &Edge, f1: &Face, f2: &Face, _: &Edge, _: &Face, _: &Face) -> Result<Continuity> {
        Ok(bt::continuity_faces(e, f1, f2))
    }
    fn new_triangulation(&self, f: &Face) -> Result<Option<HTriangulation>> {
        let (Some(t), loc) = bt::triangulation(f) else { return Ok(None) };
        if !self.copy_mesh {
            return Ok(None);
        }
        let trsf = representation(&self.trsf, &loc, f.location())?;
        let new = t.copy();
        {
            let mut t = new.write();
            t.cached_min_max = None;
            t.deflection *= self.ascale();
            t.nodes.iter_mut().for_each(|p| p.transform(&trsf));
            if let (Some(s), loc) = bt::surface(f) {
                let trsf = representation(&self.trsf, &loc, &loc)?;
                for p in &mut t.uv_nodes {
                    let (mut u, mut v) = (p.x(), p.y());
                    s.transform_parameters(&mut u, &mut v, &trsf);
                    *p = Pnt2d::new(u, v);
                }
            }
            if self.trsf.scale_factor() < 0.0 {
                reverse_triangles(&mut t);
            }
            for i in 1..=t.normals.len() {
                let mut d = normal_dir(t.normals[i - 1])?;
                d.transform(&trsf);
                t.set_normal(i, &d)?;
            }
        }
        Ok(Some(new))
    }
    fn new_polygon(&self, e: &Edge) -> Result<Option<Arc<Polygon3D>>> {
        let (Some(p), loc) = bt::polygon3d(e) else { return Ok(None) };
        if !self.copy_mesh {
            return Ok(None);
        }
        let trsf = representation(&self.trsf, &loc, e.location())?;
        let mut p = (*p).clone();
        p.deflection *= self.ascale();
        p.nodes.iter_mut().for_each(|n| n.transform(&trsf));
        if p.has_parameters() {
            if let (Some(c), loc, _, _) = bt::curve(e) {
                let by = c.parametric_transformation(&representation(&self.trsf, &loc, &loc)?);
                if (by - 1.0).abs() > precision::p_confusion() {
                    p.parameters.iter_mut().for_each(|u| *u *= by);
                }
            }
        }
        Ok(Some(Arc::new(p)))
    }
    fn new_polygon_on_triangulation(&self, e: &Edge, f: &Face) -> Result<Option<Arc<PolygonOnTriangulation>>> {
        if !self.copy_mesh {
            return Ok(None);
        }
        let Some(p) = polygon_of(e, f) else { return Ok(None) };
        let mut p = (*p).clone();
        p.deflection *= self.ascale();
        if p.has_parameters() && (self.ascale() - 1.0).abs() > SCALE_PREC {
            if let ((Some(s), loc), Some(c)) = (bt::surface(f), bt::curve_on_surface(e, f).0) {
                let g = s.parametric_transformation(&representation(&self.trsf, &loc, &loc)?);
                if g.form() != TrsfForm::Identity {
                    let new_c = gtransform(&c, &g)?;
                    for u in &mut p.parameters {
                        let mut uv = c.value(*u)?.xy();
                        g.transforms(&mut uv);
                        if let Some(new_c) = &new_c {
                            *u = geomlib_tool_parameter_2d(new_c, &Pnt2d(uv), p.deflection)?;
                        }
                    }
                }
            }
        }
        Ok(Some(Arc::new(p)))
    }
}

/// BRepTools_CopyModification. A mesh is copied where the geometry is, else the new shape shares it. What has no
/// geometry keeps its mesh also without `copy_mesh`.
pub struct CopyModification {
    pub copy_geom: bool,
    pub copy_mesh: bool,
}

impl Modification for CopyModification {
    fn new_surface(&self, f: &Face) -> Result<Option<NewSurface>> {
        let (s, loc) = bt::surface(f);
        let tol = bt::tolerance_face(f);
        let s = match s {
            Some(s) if self.copy_geom => Some(Arc::new((*s).clone())),
            s => s,
        };
        Ok(Some(NewSurface { surface: s, loc, tol, rev_wires: false, rev_face: false }))
    }
    fn new_curve(&self, e: &Edge) -> Result<Option<(Option<HCurve>, Location, f64)>> {
        let (c, loc, _, _) = bt::curve(e);
        let tol = bt::tolerance_edge(e);
        let c = match c {
            Some(c) if self.copy_geom => Some(Arc::new((*c).clone())),
            c => c,
        };
        Ok(Some((c, loc, tol)))
    }
    fn new_point(&self, v: &Vertex) -> Result<Option<(Pnt, f64)>> {
        Ok(Some((bt::pnt(v), bt::tolerance_vertex(v))))
    }
    fn new_curve2d(&self, e: &Edge, f: &Face, _: &Edge, _: Option<&Face>) -> Result<Option<(Option<HCurve2d>, f64)>> {
        let tol = bt::tolerance_edge(e);
        let (c, _, _, _) = bt::curve_on_surface(e, f);
        let c = match c {
            Some(c) if self.copy_geom => Some(Arc::new((*c).clone())),
            c => c,
        };
        Ok(Some((c, tol)))
    }
    fn new_parameter(&self, v: &Vertex, e: &Edge) -> Result<Option<(f64, f64)>> {
        if v.is_null() {
            return Ok(None);
        }
        Ok(Some((bt::parameter(v, e)?, bt::tolerance_vertex(v))))
    }
    fn continuity(&self, e: &Edge, f1: &Face, f2: &Face, _: &Edge, _: &Face, _: &Face) -> Result<Continuity> {
        Ok(bt::continuity_faces(e, f1, f2))
    }
    fn new_triangulation(&self, f: &Face) -> Result<Option<HTriangulation>> {
        if !self.copy_mesh && bt::is_geometric_face(f) {
            return Ok(None);
        }
        Ok(bt::triangulation(f).0.map(|t| if self.copy_geom { t.copy() } else { t }))
    }
    fn new_polygon(&self, e: &Edge) -> Result<Option<Arc<Polygon3D>>> {
        if !self.copy_mesh && bt::is_geometric_edge(e) {
            return Ok(None);
        }
        Ok(bt::polygon3d(e).0.map(|p| if self.copy_geom { Arc::new((*p).clone()) } else { p }))
    }
    fn new_polygon_on_triangulation(&self, e: &Edge, f: &Face) -> Result<Option<Arc<PolygonOnTriangulation>>> {
        if !self.copy_mesh && bt::is_geometric_edge(e) {
            return Ok(None);
        }
        Ok(polygon_of(e, f).map(|p| if self.copy_geom { Arc::new((*p).clone()) } else { p }))
    }
}
