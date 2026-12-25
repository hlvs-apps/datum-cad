// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The corners of `BRepFill_Sweep`: two pieces of a pipe are cut against each other, and a round corner is filled with
//! faces of revolution.

use std::f64::consts::PI;
use std::sync::Arc;

use occt_bopds::boptools::algo_tools::AlgoTools;
use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface};
use occt_brepbuilder::make_edge::MakeEdge;
use occt_geom::geom2d::{Curve2d, GeomCurve2d, HCurve2d, Line2d, TrimmedCurve2d};
use occt_geom::{GeomCurve, GeomSurface, HCurve, HSurface, RectangularTrimmedSurface, Surface, SurfaceOfRevolution};
use occt_gp::precision::{confusion, p_confusion, square_confusion, REAL_SMALL};
use occt_gp::{Ax1, Ax2, Ax2d, Ax3, Dir, Dir2d, Pnt, Pnt2d, Trsf, Vec2d, Vec3};
use occt_topo::brep::{tool, Continuity};
use occt_topo::top_abs::{Orientation, ShapeEnum};
use occt_topo::top_exp::{self, Explorer};
use occt_topo::top_loc::Location;
use occt_topo::top_tools::IndexedDataMapOfShape;
use occt_topo::topods::{self, Builder, Edge, Face, Shape, Vertex};

use super::{box_of_section, build_face, geomlib_same_range, ShapeGrid, Sweep};
use crate::enums::TransitionStyle;
use crate::helpers::{point, vertex_tolerance};
use crate::trim_shell_corner::TrimShellCorner;
use crate::{Error, Result};

/// `Translate`: one column of a grid is copied into a column of another.
pub(super) fn translate(from: &ShapeGrid, in_col: usize, to: &mut ShapeGrid, out_col: usize) {
    for r in 1..=from.nb_rows() {
        to.set(r, out_col, from.get(r, in_col).clone());
    }
}

/// `KeepEdge`: the edges of the face that lie on the same curve as `edge`.
fn keep_edge(face: &Shape, edge: &Shape) -> Result<Vec<Shape>> {
    let (cref, lref, _, _) = tool::curve(&topods::edge(edge)?);
    let mut list = Vec::new();
    let mut exp = Explorer::new(face, ShapeEnum::Edge, ShapeEnum::Shape);
    while exp.more() {
        occt_parallel::tick();
        let (c, l, _, _) = tool::curve(&topods::edge(exp.current())?);
        let same = match (&cref, &c) {
            (Some(a), Some(b)) => Arc::ptr_eq(a, b),
            (None, None) => true,
            _ => false,
        };
        if same && l == lref {
            list.push(exp.current().clone());
        }
        exp.next();
    }
    Ok(list)
}

/// Sets the tolerance, also to a smaller one.
fn set_vertex_tolerance(v: &Vertex, tol: f64) {
    if let Some(mut t) = v.as_shape().tshape().and_then(|t| t.vertex_data_mut()) {
        t.tolerance = tol;
    }
}

/// `BuildEdge(C3d, C2d, S, VF, VL, f, l, Tol3d)`.
#[allow(clippy::too_many_arguments)]
fn build_edge(c3d: &HCurve, c2d: &HCurve2d, s: &HSurface, vf: &Vertex, vl: &Vertex, f: f64, l: f64, tol3d: f64) -> Result<Edge> {
    let bb = Builder;
    let (p1, p2) = (point(vf)?, point(vl)?);
    let (tol1, tol2) = (vertex_tolerance(vf)?, vertex_tolerance(vl)?);
    let mut tol = tol1.max(tol2);
    let flat = |tol: f64, a: &Vertex, b: &Vertex| -> Result<Edge> {
        let e = bb.make_edge_empty();
        bb.update_edge_pcurve(&e, Some(c2d.clone()), Some(s), &Location::default(), tol)?;
        bb.add(e.as_shape(), a.as_shape())?;
        bb.add(e.as_shape(), b.as_shape())?;
        bb.range(&e, f, l, false)?;
        bb.degenerated(&e, true)?;
        Ok(e)
    };
    if vf.is_same(vl) || p1.distance(&p2) < tol {
        for (t, p) in [(f, &p1), (l, &p2)] {
            let uv = c2d.d0(t)?;
            let d = p.distance(&s.d0(uv.x(), uv.y())?);
            if d > tol {
                tol = d;
            }
        }
        bb.update_vertex_tol(vf, tol)?;
        bb.update_vertex_tol(vl, tol)?;
        return flat(tol, vf, vl);
    }
    for (t, p, v, vtol) in [(f, &p1, vf, tol1), (l, &p2, vl, tol2)] {
        let d = p.distance(&c3d.d0(t)?);
        if d > vtol {
            bb.update_vertex_tol(v, d)?;
        }
    }
    let mk = MakeEdge::curve_vertices_params(c3d, vf, vl, f, l)?;
    let e = mk.edge()?.clone();
    bb.update_edge_pcurve(&e, Some(c2d.clone()), Some(s), &Location::default(), tol3d)?;
    if AlgoTools::is_micro_edge(&e, true).map_err(occt_bop::Error::from)? {
        bb.update_vertex_tol(vf, p1.distance(&p2))?;
        let at = |o| topods::vertex(&vf.as_shape().oriented(o));
        return flat(tol, &at(Orientation::Forward)?, &at(Orientation::Reversed)?);
    }
    Ok(e)
}

fn iso_line(at: Pnt2d, dir: Dir2d, f: f64, l: f64) -> Result<HCurve2d> {
    let line = Curve2d::Line(Line2d::new(Ax2d::new(at, dir)));
    Ok(Arc::new(Curve2d::Trimmed(TrimmedCurve2d::new(Arc::new(line), f, l, true, true)?)))
}

/// A border that was made for the filling before may be too short for this one.
fn lengthen_border(e: &Edge, angle: f64) -> Result<()> {
    if angle > BRepAdaptorCurve::new(e)?.last_parameter() {
        Builder.range(e, 0.0, angle, false)?;
        set_vertex_tolerance(&top_exp::last_vertex(e, false), confusion());
    }
    Ok(())
}

/// `Filling`: the face of revolution between the edge `ef` of the face `f1` and its image `el` on `f2`. `aux` are the
/// borders that the neighbours have made already, and then the two borders of this face.
#[allow(clippy::too_many_arguments)]
fn filling(
    ef: &Shape,
    f1: &Face,
    el: &Shape,
    f2: &Face,
    ee_map: &mut IndexedDataMapOfShape<Shape>,
    tol: f64,
    axe: &Ax2,
    tangent_on_part1: &Vec3,
    aux: &mut [Edge; 2],
) -> Result<Option<Face>> {
    let bb = Builder;
    let (e1, e2) = (topods::edge(ef)?, topods::edge(el)?);
    let (vf, vl) = top_exp::vertices(&e1, false);
    let oriented = |v: &Vertex, o| topods::vertex(&v.as_shape().oriented(o));
    let vf = oriented(&vf, Orientation::Forward)?;
    let vl = oriented(&vl, Orientation::Forward)?;
    let (v1, v2) = top_exp::vertices(&e2, false);
    let mut v1 = oriented(&v1, Orientation::Reversed)?;
    let mut v2 = oriented(&v2, Orientation::Reversed)?;

    let mut e3 = (!aux[0].is_null() && !vf.is_same(&v1)).then(|| aux[0].clone());
    let closed = vf.is_same(&vl);
    let mut e4 = if closed {
        e3.as_ref().map(|e| e.reversed())
    } else {
        (!aux[1].is_null() && !vl.is_same(&v2)).then(|| aux[1].clone())
    };

    let null = || Error::Failure("Filling: edge without curve");
    let (prof1, p_f1, p_l1) = tool::curve_transformed(&e1)?;
    let (prof2, p_f2, p_l2) = tool::curve_transformed(&e2)?;
    let (prof1, prof2) = (prof1.ok_or_else(null)?, prof2.ok_or_else(null)?);
    // The two are the same curve in two positions; one of them may run the other way.
    let same_domain = ef.orientation() != el.orientation();

    // The angle is measured at the point farthest from the axis.
    let mut to_axe = Trsf::default();
    to_axe.set_transformation_to(&Ax3::from_ax2(axe));
    let prm = [p_f1, 0.5 * (p_f1 + p_l1), p_l1];
    let mut far = (0, Pnt::default(), f64::MIN);
    for (i, t) in prm.iter().enumerate() {
        let p = prof1.value(*t)?.transformed(&to_axe);
        let d = p.x() * p.x() + p.z() * p.z();
        if d > far.2 {
            far = (i, p, d);
        }
    }
    let (max_idx, a1, _) = far;
    let prm2 = [p_f2, 0.5 * (p_f2 + p_l2), p_l2];
    let a2 = prof2.value(prm2[if same_domain { max_idx } else { 2 - max_idx }])?.transformed(&to_axe);
    let (w1, w2) = (Vec2d::new(a1.z(), a1.x()), Vec2d::new(a2.z(), a2.x()));
    if w1.square_magnitude() <= REAL_SMALL || w2.square_magnitude() <= REAL_SMALL {
        return Ok(None);
    }
    let mut angle = w1.angle(&w2)?;
    let mut axis = Ax1::new(*axe.location(), *axe.y_direction());
    if angle < 0.0 {
        angle = -angle;
        axis.reverse();
    }
    let rev: HSurface = Arc::new(Surface::Revolution(SurfaceOfRevolution::new(prof1, &axis)));
    let surf: HSurface =
        Arc::new(Surface::RectangularTrimmed(RectangularTrimmedSurface::new(rev, 0.0, angle, p_f1, p_l1, true, true)?));
    let to_reverse = surf.dn(0.0, prm[max_idx], 1, 0)?.angle(tangent_on_part1)? > PI / 2.0;

    let c1 = iso_line(Pnt2d::new(0.0, 0.0), Dir2d::DY, p_f1, p_l1)?;
    let mut c2 = iso_line(Pnt2d::new(angle, 0.0), Dir2d::DY, p_f1, p_l1)?;
    let on = |c: &HCurve2d, t: f64| -> Result<Pnt> {
        let uv = c.d0(t)?;
        Ok(surf.d0(uv.x(), uv.y())?)
    };
    let (p1, p2) = (on(&c2, p_f1)?, on(&c2, p_l1)?);
    let p = point(&v1)?;
    if p.distance(&p2) + tol < p.distance(&p1) {
        c2 = Arc::new(c2.reversed());
        std::mem::swap(&mut v1, &mut v2);
    }
    let c2 = geomlib_same_range(p_confusion(), &c2, c2.first_parameter(), c2.last_parameter(), p_f2, p_l2)?
        .ok_or(Error::Failure("GeomLib::SameRange"))?;
    let c3 = iso_line(Pnt2d::new(0.0, p_f1), Dir2d::DX, 0.0, angle)?;
    let c4 = iso_line(Pnt2d::new(0.0, p_l1), Dir2d::DX, 0.0, angle)?;

    let loc = Location::default();
    bb.update_edge_pcurve(&e1, Some(c1.clone()), Some(&surf), &loc, confusion())?;
    bb.update_edge_pcurve(&e2, Some(c2), Some(&surf), &loc, confusion())?;
    let border = |v: f64, c: &HCurve2d, a: &Vertex, b: &Vertex| -> Result<Edge> {
        build_edge(&Arc::new(surf.v_iso(v)?), c, &surf, a, b, 0.0, angle, confusion())
    };
    let one_border = closed || matches!((&e3, &e4), (Some(a), Some(b)) if a.is_same(b.as_shape()));
    let (e3, e4) = if one_border {
        let e = match e3.take() {
            None => border(p_f1, &c3, &vf, &v1)?,
            Some(e) => {
                lengthen_border(&e, angle)?;
                e
            }
        };
        bb.update_edge_pcurves(&e, Some(c3), Some(c4), Some(&surf), &loc, confusion())?;
        let r = e.reversed();
        (e, r)
    } else {
        let side = |have: Option<Edge>, v: f64, c: HCurve2d, a: &Vertex, b: &Vertex| -> Result<Edge> {
            match have {
                None => border(v, &c, a, b),
                Some(e) => {
                    lengthen_border(&e, angle)?;
                    bb.update_edge_pcurve(&e, Some(c), Some(&surf), &loc, confusion())?;
                    Ok(e)
                }
            }
        };
        let e = side(e3.take(), p_f1, c3, &vf, &v1)?;
        (e, side(e4.take(), p_l1, c4, &vl, &v2)?)
    };

    let mut result = build_face(&surf, [&e1, &e3, &e2, &e4], ee_map, false, false)?;
    bb.continuity_faces(&e1, f1, &result, Continuity::G1)?;
    bb.continuity_faces(&e2, f2, &result, Continuity::G1)?;
    *aux = [e3, e4].map(|e| if tool::degenerated(&e) { bb.make_edge_empty() } else { e });

    // The normals are compared at a point where both faces have one.
    let mut between = None;
    let mut c1 = c1;
    for t in prm {
        let uv = c1.d0(t)?;
        let d = surf.d1(uv.x(), uv.y())?;
        let n1 = d.d1u.crossed(&d.d1v);
        if n1.square_magnitude() < square_confusion() {
            continue;
        }
        let (c, _, _, _) = tool::curve_on_surface(&e1, f1);
        c1 = c.ok_or(Error::Failure("Filling: edge without pcurve"))?;
        let uv = c1.d0(t)?;
        let d = BRepAdaptorSurface::new(f1, true)?.d1(uv.x(), uv.y())?;
        let n2 = d.d1u.crossed(&d.d1v);
        if n2.square_magnitude() < square_confusion() {
            continue;
        }
        between = Some(n1.angle(&n2)?);
        break;
    }
    let Some(between) = between else {
        return Ok(None);
    };
    let reversed = (f1.orientation() == Orientation::Reversed) ^ (between > PI / 2.0) ^ to_reverse;
    result = topods::face(&result.as_shape().oriented(if reversed { Orientation::Reversed } else { Orientation::Forward }))?;
    Ok(Some(result))
}

impl Sweep<'_> {
    /// `EvalExtrapol`: how far the pieces must go beyond a corner so that they cross completely.
    pub(super) fn eval_extrapol(&mut self, index: usize, transition: TransitionStyle) -> Result<f64> {
        if transition != TransitionStyle::Right {
            return Ok(0.0);
        }
        let nb = self.loc.nb_law();
        let (i1, i2) = if index == 1 || index == nb + 1 {
            if !self.loc.is_closed() || !self.sec.is_v_closed() {
                return Ok(0.0);
            }
            (nb, 1)
        } else {
            (index - 1, index)
        };
        let (t1, t2) = (self.frame_tangent(i1, false)?, self.frame_tangent(i2, true)?);
        let alpha = t1.angle(&t2)?;
        if alpha > self.my_ang_max || alpha < self.my_ang_min {
            return Ok(0.0);
        }
        let mut sec = self.sec.concatened_law()?;
        let (_, length) = self.loc.curvilinear_bounds(nb)?;
        let (sec_first, sec_last) = self.sec.law(1)?.get_domain();
        let sec_len = sec_last - sec_first;
        let (_, ll) = self.loc.curvilinear_bounds(i1)?;
        let u = sec_first + (ll / length) * sec_len;
        let b = box_of_section(sec.as_mut(), u)?;
        let (xmin, ymin, zmin, xmax, ymax, zmax) = b.get().map_err(|_| Error::Failure("Bnd_Box::Get: void box"))?;
        let mut r = (xmin.abs().max(xmax.abs())).max(ymin.abs().max(ymax.abs()));
        r *= 2.0;
        let mut extrap = zmin.abs().max(zmax.abs()) + 100.0 * self.my_tol3d;
        extrap += r * (alpha / 2.0).tan();
        Ok(extrap)
    }

    /// The tangent of the frame at the start or the end of one piece of the path.
    fn frame_tangent(&mut self, index: usize, at_start: bool) -> Result<Vec3> {
        let law = self.loc.law_mut(index)?;
        let (f, l) = law.get_domain();
        let (m, _) = law.d0(if at_start { f } else { l })?.ok_or(Error::Failure("GeomFill_LocationLaw::D0"))?;
        Ok(Vec3::from_xyz(m.column(3)?))
    }

    fn path_end(&self, index: usize, at_start: bool) -> Result<(Pnt, Vec3)> {
        let law = self.loc.law(index)?;
        let (f, l) = law.get_domain();
        let c = law.get_curve().ok_or(Error::Failure("GeomFill_LocationLaw::GetCurve"))?;
        let d = c.d1(if at_start { f } else { l })?;
        Ok((d.p, d.d1.normalized()?))
    }

    /// `PerformCorner`: `bounds` are the end edges of the two pieces before they are trimmed.
    pub(super) fn perform_corner(&mut self, index: usize, transition: TransitionStyle, bounds: &ShapeGrid) -> Result<bool> {
        if transition == TransitionStyle::Modified {
            return Ok(true);
        }
        let mut the_transition = transition;
        let (i1, i2) = if index > 1 { (index - 1, index) } else { (self.loc.nb_law(), 1) };
        let (mut p1, t1) = self.path_end(i1, false)?;
        let (p2, t2) = self.path_end(i2, true)?;
        let turn = t1.angle(&t2)?;
        let mut sortant = None;
        if turn < self.my_ang_min {
            // OCCT looks at the end of the second piece too, not at its start: a path of one piece has no corner here.
            let (f1, f2) = (self.frame_tangent(i1, false)?, self.frame_tangent(i2, false)?);
            if f1.angle(&f2)? < self.my_ang_min {
                return Ok(true);
            }
            sortant = Some(f2.subtracted(&f1));
        }
        if turn >= PI - 0.025 {
            return Ok(false);
        }
        if the_transition == TransitionStyle::Right && turn > self.my_ang_max {
            the_transition = TransitionStyle::Round;
        }
        let mut tang = t1.added(&t2);
        let normal_of_bis_plane = Dir::from_vec(tang)?;
        let cross_direction = t1.crossed(&t2);
        let sortant = match sortant {
            Some(s) => s.subtracted(&tang.multiplied(tang.dot(&tang))),
            None => {
                let s = t2.subtracted(&t1).multiplied(-1.0);
                tang = tang.subtracted(&t2.multiplied(tang.dot(&t2)));
                s
            }
        };
        p1.bary_center(0.5, &p2, 0.5);
        let axe = Ax2::new(p1, Dir::from_vec(sortant)?, Dir::from_vec(tang)?)?;
        let axe_of_bis_plane = Ax2::from_pnt_dir(p1, normal_of_bis_plane);

        let pair = |g: &ShapeGrid| {
            let mut two = ShapeGrid::new(g.nb_rows(), 2);
            translate(g, i1, &mut two, 1);
            translate(g, i2, &mut two, 2);
            two
        };
        let nb_law = self.sec.nb_law();
        let v_edges = (1..=nb_law).map(|r| self.my_v_edges.get(r, index).clone()).collect();
        let mut trim = TrimShellCorner::new(
            pair(&self.my_faces),
            transition,
            axe_of_bis_plane,
            cross_direction,
            bounds.clone(),
            pair(&self.my_u_edges),
            v_edges,
        );
        trim.perform()?;
        if trim.is_done() {
            for ii in 1..=nb_law {
                let e = trim.modified(self.my_v_edges.get(ii, index)).first().cloned().unwrap_or_default();
                self.my_v_edges.set(ii, index, e);
            }
            for col in [i1, i2] {
                for grid in [&mut self.my_faces, &mut self.my_u_edges] {
                    for ii in 1..=grid.nb_rows() {
                        if let Some(s) = trim.modified(grid.get(ii, col)).first() {
                            grid.set(ii, col, s.clone());
                        }
                    }
                }
            }
        } else if the_transition == TransitionStyle::Right {
            return Ok(true);
        }

        if self.sec.is_u_closed() {
            for col in [i1, i2] {
                let e = self.my_u_edges.get(nb_law + 1, col).clone();
                self.my_u_edges.set(1, col, e);
            }
        }
        if the_transition == TransitionStyle::Round {
            self.fill_corner([i1, i2], bounds, &axe, &t1)?;
        }
        Ok(true)
    }

    fn fill_corner(&mut self, [i1, i2]: [usize; 2], bounds: &ShapeGrid, axe: &Ax2, t1: &Vec3) -> Result<()> {
        let bb = Builder;
        let mut borders = [Edge::default(), Edge::default()];
        let mut first = Edge::default();
        let mut has_filling = false;
        for ii in 1..=self.sec.nb_law() {
            let list1 = keep_edge(self.my_faces.get(ii, i1), bounds.get(ii, 1))?;
            let list2 = keep_edge(self.my_faces.get(ii, i2), bounds.get(ii, 2))?;
            if list1.len() != list2.len() {
                continue;
            }
            for (a, b) in list1.iter().zip(&list2) {
                if has_filling {
                    // The borders that this filling shares with the one before and with the first one.
                    let e = topods::edge(a)?;
                    let (vf, _) = top_exp::vertices(&e, false);
                    let mut next = [Edge::default(), Edge::default()];
                    for made in [&borders[0], &borders[1], &first] {
                        if made.is_null() {
                            continue;
                        }
                        if let Some(vc) = top_exp::common_vertex(&e, made) {
                            next[usize::from(!vc.is_same(&vf))] = made.clone();
                        }
                    }
                    borders = next;
                }
                let (f1, f2) = (topods::face(self.my_faces.get(ii, i1))?, topods::face(self.my_faces.get(ii, i2))?);
                let ff = filling(a, &f1, b, &f2, &mut self.my_v_edges_modified, self.my_tol3d, axe, t1, &mut borders)?;
                if let Some(ff) = ff {
                    self.my_aux_shape.push(ff.as_shape().clone());
                    let comp = bb.make_compound();
                    let v = self.my_v_edges.get(ii, i2);
                    if !v.is_null() {
                        bb.add(comp.as_shape(), v)?;
                    }
                    bb.add(comp.as_shape(), ff.as_shape())?;
                    self.my_v_edges.set(ii, i2, comp.into_shape());
                    bb.add(self.my_tapes[ii - 1].as_shape(), ff.as_shape())?;
                    has_filling = true;
                }
                if ii == 1 {
                    first = borders[0].clone();
                }
            }
        }
        Ok(())
    }
}
