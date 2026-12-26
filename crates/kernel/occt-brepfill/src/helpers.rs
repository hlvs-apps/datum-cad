// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Private helper ports used by `occt-brepfill`.
//!
//! SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0
//!
//! - `remove_locations_compound`: port of `ShapeUpgrade_RemoveLocations.cxx`
//! - `edge_to_bspline`: shared helper from `BRepFill_NSections.cxx` / `BRepOffsetAPI_ThruSections.cxx`
//! - `brep_lprop_continuity`: port of `BRepLProp::Continuity` for two `BRepAdaptorCurve`s
//! - `GcBRepCurve`: `GcCurve` adapter wrapping `BRepAdaptorCurve` (follow-up: move to `occt-brepbuilder2`)

use std::sync::Arc;

use occt_brepadaptor::brep::BRepAdaptorCurve;
use occt_brepbuilder2::gcpnts::curve::{GcCurve, PolyFacts};
use occt_bspl::bsplclib::reparametrize;
use occt_convert::conic::ParameterisationType;
use occt_convert::geom_convert::curve_to_bspline_curve;
use occt_geomfill::geom_convert_approx::GeomConvertApproxCurve;
use occt_geom::geom2d::{Curve2d, HCurve2d, TrimmedCurve2d};
use occt_geom::{
    BSplineCurve, Curve, CurveType, GeomCurve, HCurve, Shape as GeomShape,
    Surface, TrimmedCurve,
};
use occt_gp::precision::{confusion, p_confusion};
use occt_gp::{Pnt, Trsf, Vec3};
use occt_topo::brep::tool;
use occt_topo::top_abs::{Orientation, ShapeEnum};
use occt_topo::top_exp;
use occt_topo::top_loc::Location;
use occt_topo::top_tools::IndexedDataMapOfShape;
use occt_topo::topods::{Builder, Edge, Face, Iterator as TIterator, Shape, Vertex, Wire};

use crate::{Error, Result};

/// `NCollection_DataMap::Bound`: an empty list for `key`, whatever was there.
pub(crate) fn bound<'a>(map: &'a mut IndexedDataMapOfShape<Vec<Shape>>, key: &Shape) -> &'a mut Vec<Shape> {
    let i = map.add(key, Vec::new());
    let l = map.change_from_index(i);
    l.clear();
    l
}

/// `NCollection_DataMap::Bind`: a key that is there gets the new value.
pub(crate) fn bind<V>(map: &mut IndexedDataMapOfShape<V>, key: &Shape, v: V) {
    match map.change_seek(key) {
        Some(x) => *x = v,
        None => {
            map.add(key, v);
        }
    }
}

/// The shape, or an error where OCCT follows a null pointer.
pub(crate) fn not_null(s: &Shape) -> Result<&Shape> {
    if s.is_null() {
        return Err(Error::NullObject("BRepFill: a shape without geometry and without parts"));
    }
    Ok(s)
}

/// `BRep_Tool::Pnt`, which throws for a null vertex.
pub(crate) fn point(v: &Vertex) -> Result<Pnt> {
    if v.is_null() {
        return Err(NO_VERTEX);
    }
    Ok(tool::pnt(v))
}

/// `BRep_Tool::Tolerance`, which throws for a null vertex.
pub(crate) fn vertex_tolerance(v: &Vertex) -> Result<f64> {
    if v.is_null() {
        return Err(NO_VERTEX);
    }
    Ok(tool::tolerance_vertex(v))
}

const NO_VERTEX: Error = Error::NullObject("BRep_Tool:: TopoDS_Vertex hasn't gp_Pnt");

/// What the shape is made of directly.
pub(crate) fn children(s: &Shape) -> Vec<Shape> {
    let mut v = Vec::new();
    let mut it = TIterator::of(s);
    while it.more() {
        occt_parallel::tick();
        v.push(it.value().clone());
        it.next();
    }
    v
}

// ---------------------------------------------------------------------------
// GcCurve wrapper for BRepAdaptorCurve (delegates to GeomAdaptorCurve)
// ---------------------------------------------------------------------------

/// Wraps a `BRepAdaptorCurve` so it implements `occt_brepbuilder2::gcpnts::curve::GcCurve`.
pub(crate) struct GcBRepCurve(pub(crate) BRepAdaptorCurve);

impl GcCurve for GcBRepCurve {
    const IS_3D: bool = true;
    #[inline]
    fn first_parameter(&self) -> f64 {
        self.0.first_parameter()
    }
    #[inline]
    fn last_parameter(&self) -> f64 {
        self.0.last_parameter()
    }
    #[inline]
    fn get_type(&self) -> CurveType {
        self.0.get_type()
    }
    fn nb_intervals(&self, s: GeomShape) -> occt_extrema::Result<i32> {
        self.0.nb_intervals(s).map_err(occt_extrema::Error::from)
    }
    fn intervals(&self, s: GeomShape) -> occt_extrema::Result<Vec<f64>> {
        self.0.intervals(s).map_err(occt_extrema::Error::from)
    }
    fn resolution(&self, r: f64) -> occt_extrema::Result<f64> {
        self.0.resolution(r).map_err(occt_extrema::Error::from)
    }
    fn is_periodic(&self) -> occt_extrema::Result<bool> {
        self.0.is_periodic().map_err(occt_extrema::Error::from)
    }
    fn is_rational(&self) -> occt_extrema::Result<bool> {
        if self.0.is_3d_curve() {
            GcCurve::is_rational(self.0.curve())
        } else {
            Ok(false)
        }
    }
    fn degree(&self) -> occt_extrema::Result<i32> {
        if self.0.is_3d_curve() {
            GcCurve::degree(self.0.curve())
        } else {
            self.0.degree().map_err(occt_extrema::Error::from)
        }
    }
    fn nb_poles(&self) -> occt_extrema::Result<i32> {
        if self.0.is_3d_curve() {
            GcCurve::nb_poles(self.0.curve())
        } else {
            self.0.nb_poles().map_err(occt_extrema::Error::from)
        }
    }
    fn circle_radius(&self) -> occt_extrema::Result<f64> {
        self.0.circle().map(|c| c.radius()).map_err(occt_extrema::Error::from)
    }
    fn d0(&self, u: f64) -> occt_extrema::Result<Pnt> {
        self.0.d0(u).map_err(occt_extrema::Error::from)
    }
    fn d1(&self, u: f64) -> occt_extrema::Result<(Pnt, Vec3)> {
        let d = self.0.d1(u).map_err(occt_extrema::Error::from)?;
        Ok((d.p, d.d1))
    }
    fn d2(&self, u: f64) -> occt_extrema::Result<(Pnt, Vec3, Vec3)> {
        let d = self.0.d2(u).map_err(occt_extrema::Error::from)?;
        Ok((d.p, d.d1, d.d2))
    }
    fn dn(&self, u: f64, n: i32) -> occt_extrema::Result<Vec3> {
        self.0.dn(u, n).map_err(occt_extrema::Error::from)
    }
    fn bezier_facts(&self) -> occt_extrema::Result<PolyFacts> {
        if self.0.is_3d_curve() {
            GcCurve::bezier_facts(self.0.curve())
        } else {
            let bz = self.0.bezier().map_err(occt_extrema::Error::from)?;
            Ok(PolyFacts {
                nb_poles: bz.nb_poles(),
                degree: bz.degree(),
                rational: bz.is_rational(),
                first_parameter: 0.0,
            })
        }
    }
    fn bspline_facts(&self) -> occt_extrema::Result<PolyFacts> {
        if self.0.is_3d_curve() {
            GcCurve::bspline_facts(self.0.curve())
        } else {
            let bs = self.0.bspline().map_err(occt_extrema::Error::from)?;
            Ok(PolyFacts {
                nb_poles: bs.nb_poles(),
                degree: bs.degree(),
                rational: bs.is_rational(),
                first_parameter: bs.first_parameter(),
            })
        }
    }
    fn bezier_dn(&self, u: f64, n: i32) -> occt_extrema::Result<Vec3> {
        if self.0.is_3d_curve() {
            GcCurve::bezier_dn(self.0.curve(), u, n)
        } else {
            let bz = self.0.bezier().map_err(occt_extrema::Error::from)?;
            bz.dn(u, n).map_err(occt_extrema::Error::from)
        }
    }
    fn bspline_dn(&self, u: f64, n: i32) -> occt_extrema::Result<Vec3> {
        if self.0.is_3d_curve() {
            GcCurve::bspline_dn(self.0.curve(), u, n)
        } else {
            let bs = self.0.bspline().map_err(occt_extrema::Error::from)?;
            bs.dn(u, n).map_err(occt_extrema::Error::from)
        }
    }
}

// ---------------------------------------------------------------------------
// ShapeUpgrade_RemoveLocations (for TopAbs_COMPOUND level)
// ---------------------------------------------------------------------------

/// Port of `ShapeUpgrade_RemoveLocations` with `SetRemoveLevel(TopAbs_COMPOUND)`.
pub(crate) fn remove_locations_compound(shape: &Shape) -> Result<Shape> {
    if shape.is_null() {
        return Ok(shape.clone());
    }
    let mut map = IndexedDataMapOfShape::new();
    let st = shape.shape_type();
    let is_remove_loc = ShapeEnum::Compound as i32 <= st as i32;
    let (_, res) = make_new_shape_no_loc(shape, None, is_remove_loc, &mut map)?;
    Ok(res)
}

fn make_new_shape_no_loc(
    shape: &Shape,
    anc_shape: Option<&Face>,
    the_remove_loc: bool,
    map: &mut IndexedDataMapOfShape<Shape>,
) -> Result<(bool, Shape)> {
    if shape.is_null() {
        return Ok((false, shape.clone()));
    }
    let b = Builder;
    let shtype = shape.shape_type();
    let mut a_shape = shape.clone();
    if !the_remove_loc && !shape.location().is_identity() {
        a_shape = shape.located(Location::default());
    }
    let known = map.seek(&a_shape).cloned();
    let is_bound = known.is_some();
    let mut a_new_shape = if let Some(s) = known {
        let mut s = s.oriented(shape.orientation());
        if !the_remove_loc && !shape.location().is_identity() {
            s = s.located(shape.location().clone());
        }
        if shtype != ShapeEnum::Edge {
            return Ok((true, s));
        }
        s
    } else {
        Shape::default()
    };

    let mut is_remove_loc = the_remove_loc;
    if !the_remove_loc {
        is_remove_loc = ShapeEnum::Compound as i32 <= shtype as i32;
    }

    let mut a_rebuild = false;
    let face_holder: Option<Face>;
    let anc_for_children: Option<&Face> = if shtype == ShapeEnum::Face {
        face_holder = occt_topo::topods::face(&a_shape).ok();
        face_holder.as_ref()
    } else {
        anc_shape
    };

    if is_remove_loc
        && (!a_shape.location().is_identity()
            || shtype == ShapeEnum::Edge
            || shtype == ShapeEnum::Face)
    {
        if shtype == ShapeEnum::Face {
            let old_face = occt_topo::topods::face(&a_shape)?;
            let (surf_opt, loc) = tool::surface(&old_face);
            if !loc.is_identity() {
                if let Some(surf) = surf_opt {
                    let new_surf = surf.transformed(loc.transformation())?;
                    let nf = b.make_face(Some(Arc::new(new_surf)), tool::tolerance_face(&old_face));
                    a_new_shape = nf.into_shape();
                    bind(map, &a_shape, a_new_shape.clone());
                    a_rebuild = true;
                }
            }
        } else if shtype == ShapeEnum::Edge {
            let old_edge = occt_topo::topods::edge(&a_shape)?;
            let anew_edge = if is_bound {
                occt_topo::topods::edge(&a_new_shape)?
            } else {
                let (c3d_opt, loc, f3d, l3d) = tool::curve(&old_edge);
                let ne = b.make_edge_empty();
                if let Some(c3d) = c3d_opt {
                    let c_final = if !loc.is_identity() {
                        Arc::new(c3d.transformed(loc.transformation())?)
                    } else {
                        c3d
                    };
                    b.update_edge_curve(
                        &ne,
                        Some(c_final),
                        &Location::default(),
                        tool::tolerance_edge(&old_edge),
                    )?;
                    b.range(&ne, f3d, l3d, false)?;
                }
                let ne = ne.oriented(old_edge.orientation());
                if tool::degenerated(&old_edge) {
                    b.degenerated(&ne, true)?;
                }
                a_rebuild = true;
                ne
            };
            if let Some(f) = anc_for_children {
                let new_face = map.seek(f.as_shape()).and_then(|s| occt_topo::topods::face(s).ok()).unwrap_or_else(|| f.clone());
                let (surf_opt, _) = tool::surface(f);
                let is_plane = matches!(surf_opt.as_deref(), Some(Surface::Plane(_)));
                if !is_plane {
                    let (c2d, f2d, l2d, has_pc) = tool::curve_on_surface(&old_edge, f);
                    let mut c2d1: Option<HCurve2d> = None;
                    let mut rf2d = f2d;
                    let mut rl2d = l2d;
                    if tool::is_closed_on_face(&old_edge, f) {
                        if !tool::is_closed_on_face(&anew_edge, &new_face) {
                            let tmp_e = old_edge.reversed();
                            let (rc, rf, rl, _) = tool::curve_on_surface(&tmp_e, f);
                            c2d1 = rc;
                            rf2d = rf;
                            rl2d = rl;
                            let mut or_e = anew_edge.orientation();
                            if f.orientation() == Orientation::Reversed {
                                or_e = if or_e == Orientation::Forward {
                                    Orientation::Reversed
                                } else {
                                    Orientation::Forward
                                };
                            }
                            if or_e == Orientation::Forward {
                                b.update_edge_pcurves_face(&anew_edge, c2d.clone(), c2d1.clone(), &new_face, 0.0)?;
                            } else {
                                b.update_edge_pcurves_face(&anew_edge, c2d1.clone(), c2d.clone(), &new_face, 0.0)?;
                            }
                        }
                    } else if has_pc {
                        b.update_edge_pcurve_face(&anew_edge, c2d.clone(), &new_face, 0.0)?;
                    }
                    if c2d.is_some() || c2d1.is_some() {
                        b.range_face(&anew_edge, &new_face, rf2d, rl2d)?;
                    }
                }
            }
            a_new_shape = anew_edge.into_shape();
        } else if shtype == ShapeEnum::Vertex {
            let old_v = occt_topo::topods::vertex(&a_shape)?;
            let p = point(&old_v)?;
            let nv = b
                .make_vertex(&p, vertex_tolerance(&old_v)?)
                .oriented(old_v.orientation());
            a_new_shape = nv.into_shape();
            a_rebuild = true;
        }
    }

    let mut is_done = a_rebuild;
    if !is_bound {
        if !a_rebuild {
            a_new_shape = shape.empty_copied();
            a_new_shape.set_closed(shape.closed());
        }
        let old_loc = shape.location().clone();
        if !old_loc.is_identity() {
            a_new_shape = a_new_shape.located(Location::default());
        }
        let orient = shape.orientation();
        a_new_shape = a_new_shape.oriented(Orientation::Forward);
        let mut it = TIterator::new(&a_shape, false, is_remove_loc);
        while it.more() {
            occt_parallel::tick();
            let sub = it.value();
            let (sub_done, new_sub) = make_new_shape_no_loc(sub, anc_for_children, is_remove_loc, map)?;
            is_done = is_done || sub_done;
            b.add(&a_new_shape, &new_sub)?;
            it.next();
        }
        if is_done {
            a_new_shape = a_new_shape.oriented(orient);
        } else {
            a_new_shape = a_shape.clone();
        }
        bind(map, &a_shape, a_new_shape.clone());
        if !the_remove_loc && !old_loc.is_identity() {
            a_new_shape = a_new_shape.located(old_loc);
        }
    }
    Ok((is_done || is_bound, a_new_shape))
}

// ---------------------------------------------------------------------------
// EdgeToBSpline (from BRepFill_NSections.cxx & BRepOffsetAPI_ThruSections.cxx)
// ---------------------------------------------------------------------------

/// `EdgeToBSpline`, as `BRepFill_NSections` has it (every curve is approximated) or as `BRepOffsetAPI_ThruSections` has
/// it (`only_conics`; other curves are converted). None: the edge has no curve.
pub(crate) fn edge_to_bspline(edge: &Edge, only_conics: bool) -> Result<Option<BSplineCurve>> {
    let mut bs = if tool::degenerated(edge) {
        let knots = vec![0.0, 1.0];
        let mults = vec![2, 2];
        let (vl, vf) = top_exp::vertices(edge, false);
        let poles = vec![point(&vf)?, point(&vl)?];
        BSplineCurve::new(poles, knots, mults, 1, false)?
    } else {
        let (c_opt, loc, first, last) = tool::curve(edge);
        let Some(c) = c_opt else { return Ok(None) };
        let trimmed = TrimmedCurve::new(c, first, last, true, true)?;
        let conic = matches!(&**trimmed.basis_curve(), Curve::Circle(_) | Curve::Ellipse(_) | Curve::Hyperbola(_) | Curve::Parabola(_));
        let trim_c: HCurve = Arc::new(Curve::Trimmed(trimmed));
        let mut near = None;
        if conic || !only_conics {
            near = GeomConvertApproxCurve::from_curve(&trim_c, confusion(), GeomShape::C1, 16, 14)?.curve().cloned();
        }
        let mut b = match near {
            Some(c) => c,
            None => curve_to_bspline_curve(&trim_c, ParameterisationType::TgtThetaOver2)?,
        };
        if !loc.is_identity() {
            b.transform(loc.transformation())?;
        }
        let mut knots = b.knots().to_vec();
        reparametrize(0.0, 1.0, &mut knots);
        b.set_knots(&knots)?;
        b
    };

    if edge.orientation() == Orientation::Reversed {
        bs.reverse();
    }
    Ok(Some(bs))
}

// ---------------------------------------------------------------------------
// Trsf from (Mat, Vec3) helper (used in LocationLaw::D0, Pipe, PipeShell)
// ---------------------------------------------------------------------------

#[inline]
pub(crate) fn trsf_from_mat_vec(m: &occt_gp::Mat, v: &Vec3) -> Result<Trsf> {
    let mut t = Trsf::default();
    t.set_values(
        m.value(1, 1)?,
        m.value(1, 2)?,
        m.value(1, 3)?,
        v.x(),
        m.value(2, 1)?,
        m.value(2, 2)?,
        m.value(2, 3)?,
        v.y(),
        m.value(3, 1)?,
        m.value(3, 2)?,
        m.value(3, 3)?,
        v.z(),
    )?;
    Ok(t)
}

/// `BRepLProp::Continuity` as a `GeomAbs_Shape`.
pub(crate) fn brep_lprop_continuity(e1: &Edge, e2: &Edge, u1: f64, u2: f64, tl: f64, ta: f64) -> Result<GeomShape> {
    Ok(geom_shape(occt_prim::sweep::continuity(e1, e2, u1, u2, tl, ta).map_err(|_| Error::Failure("Courbes non jointives"))?))
}

fn geom_shape(c: occt_topo::brep::Continuity) -> GeomShape {
    use occt_topo::brep::Continuity as C;
    match c {
        C::C0 => GeomShape::C0,
        C::G1 => GeomShape::G1,
        C::C1 => GeomShape::C1,
        C::G2 => GeomShape::G2,
        C::C2 => GeomShape::C2,
        C::C3 => GeomShape::C3,
        C::CN => GeomShape::CN,
    }
}

// ---------------------------------------------------------------------------
// Curve copy & trim helpers (used in BRepFill::Face/Shell, ShapeLaw, NSections)
// ---------------------------------------------------------------------------

pub(crate) fn curve_copy_trimmed(c: &HCurve, f: f64, l: f64) -> Result<HCurve> {
    if (f - c.first_parameter()).abs() > p_confusion()
        || (l - c.last_parameter()).abs() > p_confusion()
    {
        Ok(Arc::new(Curve::Trimmed(TrimmedCurve::new(
            Arc::clone(c),
            f,
            l,
            true,
            true,
        )?)))
    } else {
        Ok(Arc::new((**c).clone()))
    }
}

pub(crate) fn curve_transform_inplace(c: &mut HCurve, trsf: &Trsf) -> Result<()> {
    *c = Arc::new(c.transformed(trsf)?);
    Ok(())
}

pub(crate) fn curve_reverse_inplace(c: &mut HCurve) {
    *c = Arc::new(c.reversed());
}

#[allow(dead_code)]
pub(crate) fn curve2d_copy_trimmed(c: &HCurve2d, f: f64, l: f64) -> Result<HCurve2d> {
    use occt_geom::geom2d::GeomCurve2d;
    if (f - c.first_parameter()).abs() > p_confusion()
        || (l - c.last_parameter()).abs() > p_confusion()
    {
        Ok(Arc::new(Curve2d::Trimmed(TrimmedCurve2d::new(
            Arc::clone(c),
            f,
            l,
            true,
            true,
        )?)))
    } else {
        Ok(Arc::new((**c).clone()))
    }
}

pub(crate) fn wire_edges(w: &Wire) -> Result<Vec<Edge>> {
    let mut exp = occt_brepadaptor::wire_explorer::WireExplorer::new(w)?;
    let mut res = Vec::new();
    while exp.more() {
        occt_parallel::tick();
        res.push(exp.current().clone());
        exp.next()?;
    }
    Ok(res)
}

pub(crate) fn wire_edges_and_vertices(w: &Wire) -> Result<Vec<(Edge, Vertex)>> {
    let mut exp = occt_brepadaptor::wire_explorer::WireExplorer::new(w)?;
    let mut res = Vec::new();
    while exp.more() {
        occt_parallel::tick();
        res.push((exp.current().clone(), exp.current_vertex().clone()));
        exp.next()?;
    }
    Ok(res)
}

/// A solid of a closed shell, the shell turned when its inside is out. Where that is a matter of the last digit (a path that
/// goes back along itself makes a wall twice), the volume decides.
pub(crate) fn orient_closed_solid_shell(shell: &Shape) -> Result<Shape> {
    let bb = Builder;
    let mut solid = bb.make_solid();
    bb.add(solid.as_shape(), shell)?;
    let mut sc = occt_classify::brep_class3d::SolidClassifier::new(solid.as_shape())?;
    sc.perform_infinite_point()?;
    let mut inside_out = sc.state() == occt_topo::top_abs::State::In;
    if sc.is_doubled() {
        let volume = occt_gprop::volume_properties(solid.as_shape(), false, false).map(|g| g.mass());
        let area = occt_gprop::surface_properties(solid.as_shape(), false).map(|g| g.mass());
        if let (Ok(volume), Ok(area)) = (volume, area) {
            // (A body as thin as nothing has no side to turn out.)
            if volume.abs() > occt_gp::precision::confusion() * area {
                inside_out = volume < 0.0;
            }
        }
    }
    if inside_out {
        solid = bb.make_solid();
        bb.add(solid.as_shape(), &shell.reversed())?;
    }
    Ok(solid.into_shape())
}
