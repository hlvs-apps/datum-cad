// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of `BOPTools_AlgoTools3D.{hxx,cxx}` (OCCT 8.0.2).
//!
//! Licensed under LGPL-2.1-only WITH OCCT-exception-1.0, following OCCT 8.0.2.

use crate::shape_ext::ShapeExt;
use std::sync::Arc;

use occt_extrema2::extrema2d::ProjectPointOnCurve2d;
use occt_geom::geom2d::{Curve2d, GeomCurve2d, HCurve2d, Line2d, TrimmedCurve2d};
use occt_geom::{Geom2dAdaptorCurve, GeomSurface, HSurface, Surface, SurfaceType};
use occt_gp::{precision, Dir, Dir2d, Pnt, Pnt2d, Vec2d};
use occt_inttools::hatch::Domain;
use occt_inttools::tools::Tools as IntTools;
use occt_inttools::Context;
use occt_topo::brep::tool as bt;
use occt_topo::Builder;
use occt_topo::{Edge, Explorer, Face, MapOfShape, Orientation, Shape, ShapeEnum};

use crate::boptools::algo_tools_2d::AlgoTools2D;
use crate::error::Result;

/// What `BOPTools_AlgoTools3D::PointNearEdge` finds: its error codes 1, 0 and 2.
pub enum NearEdge {
    /// The edge has no curve on the face.
    NoCurve,
    /// A point in the face.
    In(Pnt2d, Pnt),
    /// No point in the face was found; this one is beside the edge.
    Out(Pnt2d, Pnt),
}

/// 3D normal/seam/orientation helpers (`BOPTools_AlgoTools3D`).
pub struct AlgoTools3D;

impl AlgoTools3D {
    #[inline]
    pub fn min_step_in_2d() -> f64 {
        1.0e-5
    }

    /// `BOPTools_AlgoTools3D::SenseFlag`.
    pub fn sense_flag(dnf1: &Dir, dnf2: &Dir) -> i32 {
        if !IntTools::is_dirs_coinside(dnf1, dnf2) {
            return 0;
        }
        let sc = dnf1.dot(dnf2);
        if sc < 0.0 {
            -1
        } else if sc > 0.0 {
            1
        } else {
            -1
        }
    }

    /// `BOPTools_AlgoTools3D::GetNormalToSurface`.
    ///
    /// Faithful quirk preserved from `BOPTools_AlgoTools3D.cxx:431`:
    /// checks `IsDirsCoinside(aDD1U, aDD1U)` instead of `(aDD1U, aDD1V)`.
    pub fn get_normal_to_surface(s: &HSurface, u: f64, v: f64) -> Option<Dir> {
        let d1 = s.d1(u, v).ok()?;
        let (d1u, d1v) = (d1.d1u, d1.d1v);
        if d1u.square_magnitude() < precision::REAL_SMALL {
            return None;
        }
        if d1v.square_magnitude() < precision::REAL_SMALL {
            return None;
        }
        let dd1u = Dir::from_vec(d1u).ok()?;
        let dd1v = Dir::from_vec(d1v).ok()?;
        let flag = IntTools::is_dirs_coinside(&dd1u, &dd1u);
        if !flag {
            return None;
        }
        dd1u.crossed(&dd1v).ok()
    }

    /// `BOPTools_AlgoTools3D::GetNormalToFaceOnEdge` (with explicit parameter).
    pub fn get_normal_to_face_on_edge_at(
        e: &Edge,
        f1: &Face,
        t: f64,
        ctx: &mut Context,
    ) -> Result<Dir> {
        let Some(s1) = bt::surface_transformed(f1)? else {
            return Err(crate::error::Error::Construction("face has no surface"));
        };
        let (c2d, _) = AlgoTools2D::curve_on_surface_simple(e, f1, ctx)?;
        let p2d = c2d.value(t)?;
        let d1 = s1.d1(p2d.x(), p2d.y())?;
        let (d1u, d1v) = (d1.d1u, d1.d1v);
        let dd1u = Dir::from_vec(d1u)?;
        let dd1v = Dir::from_vec(d1v)?;
        Ok(dd1u.crossed(&dd1v)?)
    }

    /// `BOPTools_AlgoTools3D::GetNormalToFaceOnEdge` (at intermediate parameter).
    pub fn get_normal_to_face_on_edge(e: &Edge, f: &Face, ctx: &mut Context) -> Result<Dir> {
        let (_, t1, t2, _) = bt::curve_on_surface(e, f);
        let t = AlgoTools2D::intermediate_point(t1, t2);
        let mut dnf = Self::get_normal_to_face_on_edge_at(e, f, t, ctx)?;
        if f.orientation() == Orientation::Reversed {
            dnf.reverse();
        }
        Ok(dnf)
    }

    /// `BOPTools_AlgoTools3D::DoSplitSEAMOnFace(split, face)`.
    pub fn do_split_seam_on_face(split: &Edge, f: &Face) -> Result<bool> {
        let mut sp = split.clone();
        sp.set_orientation(Orientation::Forward);
        let tol = bt::tolerance_edge(&sp);
        let Some(s) = bt::surface_transformed(f)? else {
            return Ok(false);
        };
        let (umin, umax, vmin, vmax) = s.bounds();
        let mut is_u_per = s.is_u_closed();
        let mut is_v_per = s.is_v_closed();
        let mut u_period = if is_u_per { umax - umin } else { 0.0 };
        let mut v_period = if is_v_per { vmax - vmin } else { 0.0 };

        if !is_u_per && !is_v_per {
            let Surface::RectangularTrimmed(rts) = s.as_ref() else {
                return Ok(false);
            };
            let sb = rts.basis_surface();
            is_u_per = sb.is_u_periodic();
            is_v_per = sb.is_v_periodic();
            if is_u_per || is_v_per {
                u_period = if is_u_per {
                    sb.u_period().unwrap_or(0.0)
                } else {
                    0.0
                };
                v_period = if is_v_per {
                    sb.v_period().unwrap_or(0.0)
                } else {
                    0.0
                };
            } else {
                let (gumin, gumax, gvmin, gvmax) = sb.bounds();
                if sb.is_u_closed() && (umin - gumin).abs() < tol && (umax - gumax).abs() < tol {
                    is_u_per = true;
                    u_period = umax - umin;
                }
                if sb.is_v_closed() && (vmin - gvmin).abs() < tol && (vmax - gvmax).abs() < tol {
                    is_v_per = true;
                    v_period = vmax - vmin;
                }
            }
            if !(is_u_per || is_v_per) {
                return Ok(false);
            }
        }

        let (Some(c2d1), a, b, _) = bt::curve_on_surface(&sp, f) else {
            return Ok(false);
        };
        let t = AlgoTools2D::intermediate_point(a, b);
        let d1 = c2d1.d1(t)?;
        let (p2d, v2d) = (d1.p, d1.d1);
        let dir2d = Dir2d::from_vec(&v2d)?;
        let dox = Dir2d::new(-1.0, 0.0)?;
        let doy = Dir2d::new(0.0, 1.0)?;

        let u = p2d.x();
        let v = p2d.y();
        let mut u1 = u;
        let mut v1 = v;
        let mut is_left = false;

        let gas = occt_geom::GeomAdaptorSurface::new(&s)?;
        let du = gas.u_resolution(tol);
        let dv = gas.v_resolution(tol);

        if u_period > 0.0 {
            if (u - umin).abs() < du {
                is_left = true;
                u1 = u + u_period;
            } else if (u - umax).abs() < du {
                is_left = false;
                u1 = u - u_period;
            }
        }
        if v_period > 0.0 {
            if (v - vmin).abs() < dv {
                is_left = true;
                v1 = v + v_period;
            } else if (v - vmax).abs() < dv {
                is_left = false;
                v1 = v - v_period;
            }
        }
        if u1 == u && v1 == v {
            return Ok(false);
        }

        let sc_pr = if u1 == u {
            dir2d.dot(&dox)
        } else {
            dir2d.dot(&doy)
        };
        let c1: HCurve2d = Arc::new(Curve2d::Trimmed(TrimmedCurve2d::new(
            Arc::new((*c2d1).clone()),
            a,
            b,
            true,
            false,
        )?));
        let mut tmp2 = (*c2d1).clone();
        tmp2.translate(&Vec2d::new(u1 - u, v1 - v))?;
        let c2: HCurve2d = Arc::new(Curve2d::Trimmed(TrimmedCurve2d::new(
            Arc::new(tmp2),
            a,
            b,
            true,
            false,
        )?));

        let bb = Builder;
        if !is_left {
            if sc_pr < 0.0 {
                bb.update_edge_pcurves_face(&sp, Some(c2), Some(c1), f, tol)?;
            } else {
                bb.update_edge_pcurves_face(&sp, Some(c1), Some(c2), f, tol)?;
            }
        } else if sc_pr < 0.0 {
            bb.update_edge_pcurves_face(&sp, Some(c1), Some(c2), f, tol)?;
        } else {
            bb.update_edge_pcurves_face(&sp, Some(c2), Some(c1), f, tol)?;
        }
        Ok(true)
    }

    /// `BOPTools_AlgoTools3D::DoSplitSEAMOnFace(origin, split, face)`: the second curve of a split, from the edge it is
    /// a part of.
    pub fn do_split_seam_on_face_by_origin(origin: &Edge, split: &Edge, f: &Face) -> Result<bool> {
        if !bt::is_closed_on_face(origin, f) {
            return Ok(false);
        }
        if bt::is_closed_on_face(split, f) {
            return Ok(true);
        }
        let mut split = split.clone();
        split.set_orientation(Orientation::Forward);
        let mut f = f.clone();
        f.set_orientation(Orientation::Forward);
        let (Some(c2d_split), ts1, ts2, _) = bt::curve_on_surface(&split, &f) else {
            return Ok(false);
        };
        let mut origin = origin.clone();
        origin.set_orientation(Orientation::Forward);
        let (Some(c2d1), _, _, _) = bt::curve_on_surface(&origin, &f) else { return Ok(false) };
        origin.set_orientation(Orientation::Reversed);
        let (Some(c2d2), t1, t2, _) = bt::curve_on_surface(&origin, &f) else { return Ok(false) };

        let mid = c2d_split.d1(AlgoTools2D::intermediate_point(ts1, ts2))?;
        let (p_mid, v_tgt) = (mid.p, mid.d1);
        let near = |c: &HCurve2d| -> Result<Option<(f64, f64)>> {
            let proj = ProjectPointOnCurve2d::init(&p_mid, c, t1, t2)?;
            Ok(match proj.lower_distance_parameter().ok() {
                Some(t) => Some((proj.lower_distance()?, t)),
                None => None,
            })
        };
        let (near1, near2) = (near(&c2d1)?, near(&c2d2)?);
        let dist1 = near1.map_or(f64::MAX, |n| n.0);
        let dist2 = near2.map_or(f64::MAX, |n| n.0);
        // The split lies on one of the two curves of the seam, or it is not a part of it.
        let first = dist1 < dist2;
        let (Some((dist, t)), here, other) = (if first { (near1, &c2d1, &c2d2) } else { (near2, &c2d2, &c2d1) }) else {
            return Ok(false);
        };
        if dist > precision::p_confusion() {
            return Ok(false);
        }
        let c1: HCurve2d = Arc::new(Curve2d::Trimmed(TrimmedCurve2d::new(c2d_split.clone(), ts1, ts2, true, true)?));
        let mut moved = (*c2d_split).clone();
        moved.translate(&Vec2d::from_points(&p_mid, &other.value(t)?))?;
        let c2: HCurve2d = Arc::new(Curve2d::Trimmed(TrimmedCurve2d::new(Arc::new(moved), ts1, ts2, true, true)?));
        let same_direction = v_tgt.dot(&here.d1(t)?.d1) > 0.0;
        let (c1, c2) = if first == same_direction { (c1, c2) } else { (c2, c1) };
        Builder.update_edge_pcurves_face(&split, Some(c1), Some(c2), &f, bt::tolerance_edge(&split))?;
        Ok(true)
    }

    /// `BOPTools_AlgoTools3D::PointNearEdge(E, F, T, DT2D)`: a point beside the edge, on the face's side of it. `None`
    /// when the edge has no curve on the face.
    fn point_beside_edge(e: &Edge, f: &Face, t: f64, dt2d: f64) -> Result<Option<(Pnt2d, Pnt)>> {
        let (Some(c2d), _, _, _) = bt::curve_on_surface(e, f) else {
            return Ok(None);
        };
        let Some(s) = bt::surface_transformed(f)? else {
            return Ok(None);
        };
        let d1 = c2d.d1(t)?;
        let (p2d, dx2d) = (d1.p, Dir2d::from_vec(&d1.d1)?);
        let mut dp = Dir2d::new(-dx2d.y(), dx2d.x())?;
        if e.orientation() == Orientation::Reversed {
            dp.reverse();
        }
        if f.orientation() == Orientation::Reversed {
            dp.reverse();
        }
        let etol = bt::tolerance_edge(e);
        let mut ftol = bt::tolerance_face(f);
        let gas = occt_geom::GeomAdaptorSurface::new(&s)?;
        let kind = gas.get_type();
        if kind == SurfaceType::BSplineSurface && etol > 1.0e-5 {
            ftol = etol;
        }
        let mut step = dt2d;
        if (etol > 1.0e-5 || ftol > 1.0e-5) && kind != SurfaceType::Sphere {
            step = dt2d + etol + ftol;
            if kind == SurfaceType::Cylinder {
                let c = 1.0 - step / gas.cylinder()?.radius();
                if (-1.0..=1.0).contains(&c) {
                    step = c.acos();
                }
            }
        }
        let near = Pnt2d::new(p2d.x() + step * dp.x(), p2d.y() + step * dp.y());
        Ok(Some((near, s.value(near.x(), near.y())?)))
    }

    /// `BOPTools_AlgoTools3D::PointNearEdge(E, F, T, Step, Context)`: a point in the face near the edge.
    pub fn point_near_edge_step(e: &Edge, f: &Face, t: f64, step: f64, ctx: &mut Context) -> Result<NearEdge> {
        let Some((p2d, p)) = Self::point_beside_edge(e, f, t, step)? else {
            return Ok(NearEdge::NoCurve);
        };
        if ctx.is_point_in_on_face(f, &p2d)? {
            return Ok(NearEdge::In(p2d, p));
        }
        Ok(match Self::point_in_face_from_edge(f, e, t, step, ctx)? {
            Some((p, p2d)) => NearEdge::In(p2d, p),
            None => NearEdge::Out(p2d, p),
        })
    }

    /// `BOPTools_AlgoTools3D::PointNearEdge(E, F, T, Context)`.
    pub fn point_near_edge_at(e: &Edge, f: &Face, t: f64, ctx: &mut Context) -> Result<NearEdge> {
        let mut dt2d = 10.0 * Self::min_step_in_2d();
        if let Some(s) = bt::surface_transformed(f)? {
            if matches!(occt_geom::GeomAdaptorSurface::new(&s)?.get_type(), SurfaceType::Cylinder | SurfaceType::Sphere) {
                dt2d *= 10.0;
            }
        }
        let dtx = 2.0 * (bt::tolerance_edge(e) + bt::tolerance_face(f));
        if dtx > dt2d {
            dt2d = dtx;
        }
        Self::point_near_edge_step(e, f, t, dt2d, ctx)
    }

    /// `BOPTools_AlgoTools3D::PointNearEdge(E, F, Context)`: a point in the face near the middle of the edge.
    pub fn point_near_edge(e: &Edge, f: &Face, ctx: &mut Context) -> Result<NearEdge> {
        let (t1, t2) = bt::range(e);
        let t = AlgoTools2D::intermediate_point(t1, t2);
        let mut ff = f.clone();
        ff.set_orientation(Orientation::Forward);
        let e = Self::orient_edge_on_face(e, &ff);
        Self::point_near_edge_at(&e, &ff, t, ctx)
    }

    /// `BOPTools_AlgoTools3D::GetApproxNormalToFaceOnEdge(E, F, T, Step, Context)`: a point near the edge and the normal
    /// there, and whether the point is in the face. The normal is missing where the surface has none.
    pub fn approx_normal_to_face_on_edge(
        e: &Edge,
        f: &Face,
        t: f64,
        step: f64,
        ctx: &mut Context,
    ) -> Result<(Option<Pnt>, Option<Dir>, bool)> {
        let (p2d, p, inside) = match Self::point_near_edge_step(e, f, t, step, ctx)? {
            NearEdge::NoCurve => return Ok((None, None, false)),
            NearEdge::In(p2d, p) => (p2d, p, true),
            NearEdge::Out(p2d, p) => (p2d, p, false),
        };
        let mut dn = match bt::surface_transformed(f)? {
            Some(s) => Self::get_normal_to_surface(&s, p2d.x(), p2d.y()),
            None => None,
        };
        if f.orientation() == Orientation::Reversed {
            if let Some(d) = &mut dn {
                d.reverse();
            }
        }
        Ok((Some(p), dn, inside))
    }

    /// `BOPTools_AlgoTools3D::PointInFace(F, Context)`: a point inside the face, on a line across the middle of it.
    pub fn point_in_face(f: &Face, ctx: &mut Context) -> Result<Option<(Pnt, Pnt2d)>> {
        let (umin, umax, _, _) = ctx.uv_bounds(f)?;
        let mut ux = IntTools::intermediate_point(umin, umax);
        for _ in 0..2 {
            let found = Self::point_in_face_at(f, ux, ctx)?;
            if found.is_some() {
                return Ok(found);
            }
            ux = umax - (ux - umin);
        }
        Ok(None)
    }

    /// A point inside the face with the first parameter `u`.
    fn point_in_face_at(f: &Face, u: f64, ctx: &mut Context) -> Result<Option<(Pnt, Pnt2d)>> {
        let line = Arc::new(Curve2d::Line(Line2d::from_pnt_dir(Pnt2d::new(u, 0.0), Dir2d::new(0.0, 1.0)?)));
        Self::point_in_face_on(f, &line, Geom2dAdaptorCurve::new(&line)?, 0.0, ctx)
    }

    /// Not in OCCT: points inside the face, away from the one of `point_in_face`.
    pub fn more_points_in_face(f: &Face, ctx: &mut Context) -> Result<Vec<Pnt>> {
        let (umin, umax, _, _) = ctx.uv_bounds(f)?;
        let mut points = Vec::new();
        for part in [0.17, 0.71, 0.93] {
            points.extend(Self::point_in_face_at(f, umin + part * (umax - umin), ctx)?.map(|(p, _)| p));
        }
        Ok(points)
    }

    /// `BOPTools_AlgoTools3D::PointInFace(F, E, T, DT2D, Context)`: a point inside the face, on the normal to the edge.
    fn point_in_face_from_edge(
        f: &Face,
        e: &Edge,
        t: f64,
        dt2d: f64,
        ctx: &mut Context,
    ) -> Result<Option<(Pnt, Pnt2d)>> {
        let (Some(c2d), _, _, _) = bt::curve_on_surface(e, f) else {
            return Ok(None);
        };
        let d1 = c2d.d1(t)?;
        let along = Dir2d::from_vec(&d1.d1)?;
        let mut d = Dir2d::new(-along.y(), along.x())?;
        if e.orientation() == Orientation::Reversed {
            d.reverse();
        }
        if f.orientation() == Orientation::Reversed {
            d.reverse();
        }
        let line = Arc::new(Curve2d::Line(Line2d::from_pnt_dir(d1.p, d)));
        let ray = Geom2dAdaptorCurve::with_bounds(&line, 0.0, precision::infinite())?;
        Self::point_in_face_on(f, &line, ray, dt2d, ctx)
    }

    /// `BOPTools_AlgoTools3D::PointInFace(F, L2D, Context, DT2D)`: a point of the line in the first piece of it that lies
    /// in the face, `dt2d` behind its start, or in the middle of it when it is shorter.
    fn point_in_face_on(
        f: &Face,
        line: &HCurve2d,
        hatching: Geom2dAdaptorCurve,
        dt2d: f64,
        ctx: &mut Context,
    ) -> Result<Option<(Pnt, Pnt2d)>> {
        let hatcher = ctx.hatcher(f)?;
        hatcher.clear_hatchings();
        let ih = hatcher.add_hatching(hatching);
        hatcher.trim_all()?;
        let mut ends = None;
        if hatcher.trim_done(ih) {
            hatcher.compute_domains(ih)?;
            if hatcher.is_done(ih) {
                if let Some(Domain { first_point: Some(a), second_point: Some(b) }) = hatcher.domains(ih).first() {
                    ends = Some((a.parameter(), b.parameter()));
                }
            }
        }
        hatcher.remove_hatching(ih);
        let (Some((v1, v2)), Some(s)) = (ends, bt::surface_transformed(f)?) else {
            return Ok(None);
        };
        let vx =
            if dt2d > 0.0 && (v2 - v1) > dt2d { v1 + dt2d } else { IntTools::intermediate_point(v1, v2) };
        let p2d = line.value(vx)?;
        Ok(Some((s.value(p2d.x(), p2d.y())?, p2d)))
    }

    /// `BOPTools_AlgoTools3D::OrientEdgeOnFace`.
    pub fn orient_edge_on_face(e: &Edge, f: &Face) -> Edge {
        if bt::is_closed_on_face(e, f) {
            let mut er = e.clone();
            let mut found_count = 0;
            let mut last_edge = e.clone();
            let mut exp = Explorer::new(f.as_shape(), ShapeEnum::Edge, ShapeEnum::Shape);
            while exp.more() {
                occt_parallel::tick();
                if exp.current().is_same(e.as_shape()) {
                    if let Some(ed) = exp.current().as_edge() {
                        last_edge = ed.clone();
                        found_count += 1;
                    }
                }
                exp.next();
            }
            if found_count == 1 {
                er = last_edge;
            }
            return er;
        }
        let mut exp = Explorer::new(f.as_shape(), ShapeEnum::Edge, ShapeEnum::Shape);
        while exp.more() {
            occt_parallel::tick();
            if exp.current().is_same(e.as_shape()) {
                let mut er = e.clone();
                er.set_orientation(exp.current().orientation());
                return er;
            }
            exp.next();
        }
        e.clone()
    }

    /// `BOPTools_AlgoTools3D::IsEmptyShape`.
    pub fn is_empty_shape(s: &Shape) -> bool {
        let mut visited = MapOfShape::new();
        let mut has_geom = false;
        add_has_geom(s, &mut visited, &mut has_geom);
        !has_geom
    }
}

fn add_has_geom(s: &Shape, visited: &mut MapOfShape, has_geom: &mut bool) {
    if *has_geom || s.is_null() {
        return;
    }
    if !visited.contains(s) {
        if shape_has_geometry(s) {
            *has_geom = true;
            return;
        }
        for child in s.children(false, false) {
            add_has_geom(&child, visited, has_geom);
            if *has_geom {
                return;
            }
        }
        visited.add(s);
    }
}

fn shape_has_geometry(s: &Shape) -> bool {
    match s.shape_type() {
        ShapeEnum::Vertex => true,
        ShapeEnum::Edge => s.as_edge().is_some_and(|e| bt::is_geometric_edge(&e) || bt::has_continuity(&e)),
        ShapeEnum::Face => s.as_face().is_some_and(|f| bt::surface(&f).0.is_some()),
        _ => false,
    }
}
