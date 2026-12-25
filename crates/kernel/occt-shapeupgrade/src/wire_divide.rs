// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeUpgrade_WireDivide: cuts the edges of a wire, and gives the pieces their curves, ranges and vertices.

use occt_brepadaptor::{Curve2dAdaptor, CurveAdaptor, CurveOnSurface, SurfaceAdaptor};
use occt_brepbuilder2::brep_lib::make_face;
use occt_brepbuilder::MakeWire;
use occt_geom::{Geom2dAdaptorCurve, GeomAdaptorSurface};
use occt_shapeanalysis::prelude::*;
use occt_shapeanalysis::shape_analysis::curve::AdaptorCurveTool;
use occt_shapeanalysis::shape_analysis::{ShapeAnalysisCurve, ShapeAnalysisEdge, TransferParametersProj};
use occt_shapefix::compose_shell::TransferParamTool;

use crate::edge_divide::{split_curve2d, split_curve3d, EdgeDivide, HSplitCurve2d, HSplitCurve3d};
use crate::fix_small_curves::SmallCurves;
use crate::split_curve::{Split2d, Split3d};
use crate::tool::ShapeUpgradeTool;
use crate::{Error, Result};

pub struct WireDivide {
    pub tool: ShapeUpgradeTool,
    pub face: Face,
    pub wire: Wire,
    pub split3d: HSplitCurve3d,
    pub split2d: HSplitCurve2d,
    pub edge_divide: EdgeDivide,
    pub transfer: TransferParamTool,
    /// 0: only curves in the parameters, 1: only curves in space, 2: both.
    pub edge_mode: i32,
    /// The tool for small curves is ShapeUpgrade_FixSmallBezierCurves.
    pub small_bezier: bool,
    pub(crate) status: i32,
}

impl Default for WireDivide {
    fn default() -> Self {
        WireDivide {
            tool: ShapeUpgradeTool::default(),
            face: Face::default(),
            wire: Wire::default(),
            split3d: split_curve3d(Split3d::Plain),
            split2d: split_curve2d(Split2d::Plain),
            edge_divide: EdgeDivide::new(false),
            transfer: TransferParamTool::Proj(Box::default()),
            edge_mode: 2,
            small_bezier: false,
            status: 0,
        }
    }
}

/// CorrectSplitValues: the values moved from one curve to the other are set on the ones that are there, and kept in order.
fn correct_split_values(orig3d: &[f64], orig2d: &[f64], new2d: &mut [f64], new3d: &mut [f64]) {
    let (mut fix2d, mut fix3d) = (vec![false; orig3d.len()], vec![false; orig2d.len()]);
    fn take(from: &[f64], other: &[f64], new: &mut [f64], back: &mut [f64], fixed: &mut [bool], fixed_back: &mut [bool]) {
        for i in 0..other.len() {
            let found = from.iter().position(|v| (new[i] - v).abs() < P_CONFUSION);
            if let Some(k) = found.filter(|&k| !fixed_back[k]) {
                new[i] = from[k];
                fixed[i] = true;
                back[k] = other[i];
                fixed_back[k] = true;
            }
        }
    }
    take(orig2d, orig3d, new2d, new3d, &mut fix2d, &mut fix3d);
    take(orig3d, orig2d, new3d, new2d, &mut fix3d, &mut fix2d);
    in_order(new2d, &mut fix2d, orig3d[orig3d.len() - 1]);
    in_order(new3d, &mut fix3d, orig2d[orig2d.len() - 1]);
}

/// Values closer together than the precision are moved apart. `end` is the last value of the other curve, as in OCCT.
fn in_order(v: &mut [f64], fixed: &mut [bool], end: f64) {
    const STEP: f64 = 2. * P_CONFUSION;
    let n = v.len();
    for i in 0..n - 1 {
        if v[i + 1] - v[i] < P_CONFUSION {
            if fixed[i + 1] {
                let tmp = v[i + 1];
                v[i + 1] = v[i] + STEP;
                v[i] = tmp;
                fixed[i] = true;
                fixed[i + 1] = false;
            } else {
                v[i + 1] = v[i] + STEP;
            }
        }
    }
    if v[n - 1] > end {
        let mut ind = n - 1;
        while ind > 0 && !fixed[ind] {
            occt_parallel::tick();
            ind -= 1;
        }
        let mut last = v[ind];
        for x in v[ind..].iter_mut().rev() {
            *x = last;
            last -= STEP;
        }
    }
}

fn is_bounded(c: &Curve) -> bool {
    matches!(c, Curve::BSpline(_) | Curve::Bezier(_) | Curve::Trimmed(_))
}

fn is_bounded_2d(c: &Curve2d) -> bool {
    matches!(c, Curve2d::BSpline(_) | Curve2d::Bezier(_) | Curve2d::Trimmed(_))
}

/// The pieces of the curves of an edge, and the values at their ends.
struct Pieces {
    curves3d: Vec<HCurve>,
    curves2d: Vec<HCurve2d>,
    /// For a seam: the pieces of the second curve.
    reversed: Option<Vec<HCurve2d>>,
    knots3d: Vec<f64>,
    knots2d: Vec<f64>,
    same_range: bool,
}

/// Vertices inside an edge, with their parameters.
type InnerVertices = Vec<(Vertex, f64)>;

impl WireDivide {
    pub fn load_wire(&mut self, w: &Wire) {
        self.wire = w.clone();
    }

    pub fn load_edge(&mut self, e: &Edge) -> Result<()> {
        if let Ok(w) = MakeWire::from_edges(std::slice::from_ref(e))?.wire() {
            self.wire = w.clone();
        }
        Ok(())
    }

    pub fn set_surface(&mut self, s: &HSurface) -> Result<()> {
        self.face = make_face(s, CONFUSION)?.face_result()?.clone();
        Ok(())
    }

    pub fn status(&self, s: Status) -> bool {
        decode_status(self.status, s)
    }

    pub fn perform(&mut self) -> Result<()> {
        self.status = encode_status(Status::Ok);
        let ctx = self.tool.context();
        let new_wire = Builder.make_wire();
        let is_split3d = match self.edge_mode {
            0 => self.face.is_null(),
            1 => !self.face.is_null(),
            _ => true,
        };
        self.edge_divide.face = self.face.clone();
        if is_split3d {
            self.edge_divide.split3d = self.split3d.clone();
        }
        self.edge_divide.split2d = self.split2d.clone();
        for x in TIter::new(&self.wire, false, true) {
            for e in Explorer::find(&ctx.apply(&x), ShapeEnum::Edge) {
                let edge = as_e(&e);
                let bounds = matches!(e.orientation(), Orientation::Forward | Orientation::Reversed);
                if !bounds || !self.edge_divide.compute(&edge)? {
                    Builder.add(&new_wire, &e)?;
                    continue;
                }
                let pieces = self.cut(&edge)?;
                self.make_edges(&edge, pieces, &new_wire, &ctx)?;
            }
        }
        if self.status(Status::Done) {
            new_wire.set_closed(bt::is_closed(&new_wire));
            self.wire = as_w(&ctx.apply(&new_wire).oriented(self.wire.orientation()));
        }
        Ok(())
    }

    /// The values of both curves put together, and the curves cut at them.
    fn cut(&mut self, e: &Edge) -> Result<Pieces> {
        self.transfer.set_max_tolerance(self.tool.max_tolerance());
        self.transfer.init(e, &self.face)?;
        let same_range = self.transfer.is_same_range();
        let d = &self.edge_divide;
        let (mut knots3d, mut knots2d) = (d.knots3d.clone(), d.knots2d.clone());
        let (mut values2d, mut values3d) = (vec![], vec![]);
        if d.has_curve2d && d.has_curve3d {
            values2d = self.transfer.perform_seq(&knots3d, true)?;
            values3d = self.transfer.perform_seq(&knots2d, false)?;
            correct_split_values(&knots3d, &knots2d, &mut values2d, &mut values3d);
        }
        let inner = |v: &[f64]| if v.len() > 2 { v[1..v.len() - 1].to_vec() } else { vec![] };
        let (mut curves3d, mut curves2d) = (vec![], vec![]);
        if d.has_curve2d {
            let mut t = d.split2d.borrow_mut();
            t.set_split_values(&inner(&values2d));
            t.build(true)?;
            curves2d = t.curves().to_vec();
            knots2d = t.split_values().to_vec();
        }
        if d.has_curve3d {
            let mut t = d.split3d.borrow_mut();
            t.set_split_values(&inner(&values3d));
            t.build(true)?;
            curves3d = t.curves().to_vec();
            knots3d = t.split_values().to_vec();
        }
        let mut reversed = None;
        if !self.face.is_null() && bt::is_closed_on_face(e, &self.face) {
            let back = as_e(&e.as_shape().reversed());
            if let (Some(c), f, l) = ShapeAnalysisEdge::new().pcurve_face(&back, &self.face, false) {
                let mut t = d.split2d.borrow_mut();
                t.init(&c, f, l);
                t.set_split_values(&knots2d);
                t.perform(true)?;
                if t.split_values().len() == knots2d.len() {
                    reversed = Some(t.curves().to_vec());
                }
            }
        }
        Ok(Pieces { curves3d, curves2d, reversed, knots3d, knots2d, same_range })
    }

    /// The vertices inside an edge, projected on its curve.
    fn inner_vertices(&self, e: &Edge) -> Result<InnerVertices> {
        let sae = ShapeAnalysisEdge::new();
        let d = &self.edge_divide;
        let (mut c3, mut on_surface, mut af, mut al) = (None, None, 0., 0.);
        if d.has_curve3d {
            (c3, af, al) = sae.curve3d(e, false);
        } else if let (true, Some(s)) = (d.has_curve2d && !self.face.is_null(), bt::surface(&self.face).0) {
            if let (Some(c), f, l) = sae.pcurve_face(e, &self.face, false) {
                let c2 = Curve2dAdaptor::Geom(Geom2dAdaptorCurve::with_bounds(&c, f, l)?);
                let c = CurveOnSurface::new(c2, SurfaceAdaptor::Geom(GeomAdaptorSurface::new(&s)?))?;
                on_surface = Some(AdaptorCurveTool::new(CurveAdaptor::OnSurface(Box::new(c))));
            }
        }
        let mut found = vec![];
        for x in TIter::new(e, false, true) {
            if matches!(x.orientation(), Orientation::Forward | Orientation::Reversed) {
                continue;
            }
            let v = as_v(&x);
            let (p, sac) = (point_of(&v)?, ShapeAnalysisCurve::new());
            let par = match (&c3, &on_surface) {
                (Some(c), _) => sac.project_range(c, &p, self.tool.precision(), af, al, false)?.2,
                (None, Some(c)) => sac.project_adaptor(c, &p, self.tool.precision(), true)?.2,
                _ => return Err(Error::InvalidInput("ShapeUpgrade_WireDivide: an edge without curves")),
            };
            found.push((v, par));
        }
        Ok(found)
    }

    fn make_edges(&mut self, e: &Edge, mut p: Pieces, new_wire: &Wire, ctx: &HReShape) -> Result<()> {
        let sae = ShapeAnalysisEdge::new();
        let sbe = ShapeBuildEdge::new();
        let min_tol = self.tool.min_tolerance();
        let has_curve3d = self.edge_divide.has_curve3d;
        let (surf, loc) = if self.face.is_null() { (None, Location::default()) } else { bt::surface(&self.face) };
        let (v1o, v2o) = (top_exp::first_vertex(e, false), top_exp::last_vertex(e, false));
        if v1o.is_null() || v2o.is_null() {
            return Err(Error::InvalidInput("ShapeUpgrade_WireDivide: an edge without vertices"));
        }
        let is_forward = e.orientation() == Orientation::Forward;
        let tol_edge = bt::tolerance_edge(e);
        let is_deg = bt::degenerated(e);
        let mut v1 = as_v(&v1o.empty_copied());
        ctx.replace(&v1o, &v1);
        let v2 = if v1o.is_same(&v2o) {
            as_v(&v1.oriented(v2o.orientation()))
        } else {
            let v2 = as_v(&v2o.empty_copied());
            ctx.replace(&v2o, &v2);
            v2
        };
        let mut inner = self.inner_vertices(e)?;
        let nbc = match (p.curves3d.len(), p.curves2d.len()) {
            (0, n) | (n, 0) => n,
            (a, b) => a.min(b),
        };
        let (split3d, split2d) = (self.edge_divide.split3d.clone(), self.edge_divide.split2d.clone());
        if nbc <= 1 && !split3d.borrow().status(Status::Done) && !split2d.borrow().status(Status::Done) {
            Builder.add(new_wire, e)?;
            return Ok(());
        }
        self.status |= encode_status(Status::Done1);
        let res_wire = Builder.make_wire();
        let mut nb_edges = 0;
        let mut pnt_v1 = point_of(&v1)?;
        let small = SmallCurves { edge: e, face: &self.face, precision: min_tol, split3d: &split3d, split2d: &split2d };
        // The first piece of a run of small ones: its number and its first parameter.
        let mut run: Option<(usize, f64)> = None;
        let mut start = None;
        for i in 0..nbc {
            let mut curve3 = p.curves3d.get(i).cloned();
            let mut curve2 = p.curves2d.get(i).cloned();
            let mut rev = p.reversed.as_ref().and_then(|r| r.get(i).cloned());
            let mut v = Vertex::default();
            if nbc != 1 && !is_deg {
                let (parf, par, [pf, pm, pl]) = ends(&curve3, &curve2, &p, i, surf.as_ref(), &loc)?;
                if pl.distance(&pnt_v1) < min_tol && pl.distance(&pm) < min_tol && !self.face.is_null() {
                    if run.is_none() {
                        run = Some((i, parf));
                        start = Some(i);
                    }
                    if i == nbc - 1 {
                        ctx.replace(&v2, &v1.oriented(v2.orientation()));
                    }
                    continue;
                }
                if let Some((_, from)) = run.take() {
                    let is_small = pl.distance(&pf) <= min_tol && pl.distance(&pm) <= min_tol;
                    let joined = if is_small && self.small_bezier { small.approx_bezier(from, par)? } else { None };
                    match joined {
                        Some(j) => (curve3, curve2, rev) = (j.curve3d, j.curve2d, j.reversed),
                        None => Builder.update_vertex(&v1, &Pnt::from_xyz(pnt_v1.xyz().added(pf.xyz()).multiplied(0.5)), 0.)?,
                    }
                }
                if i != nbc - 1 {
                    v = Builder.make_vertex(&pl, tol_edge);
                    pnt_v1 = pl;
                } else {
                    v = v2.clone();
                }
            }
            let (o1, o) = if is_forward { (Orientation::Forward, Orientation::Reversed) } else { (Orientation::Reversed, Orientation::Forward) };
            v1.set_orientation(o1);
            v.set_orientation(o);
            let new_edge = if is_forward { sbe.copy_replace_vertices(e, &v1, &v) } else { sbe.copy_replace_vertices(e, &v, &v1) };
            sbe.copy_pcurves(&new_edge, e);
            if curve3.is_some() {
                Builder.update_edge_curve(&new_edge, curve3.clone(), &Location::default(), 0.)?;
            } else if is_deg {
                Builder.degenerated(&new_edge, true)?;
            }
            let from = start.take().unwrap_or(i);
            let mut same_range = true;
            let mut range = |bounded: bool, f: f64, l: f64, knots: &[f64]| {
                let (a, b) = (knots[from], knots[i + 1]);
                if !bounded {
                    return (a, b);
                }
                same_range &= f == a && l == b;
                (f, l)
            };
            let (f3, l3) = curve3.as_ref().map_or((0., 0.), |c| range(is_bounded(c), c.first_parameter(), c.last_parameter(), &p.knots3d));
            let (f2, l2) = curve2.as_ref().map_or((0., 0.), |c| range(is_bounded_2d(c), c.first_parameter(), c.last_parameter(), &p.knots2d));
            let knots = if curve3.is_some() { &p.knots3d } else { &p.knots2d };
            self.transfer.transfer_range(&new_edge, knots[from], knots[i + 1], curve3.is_none())?;
            if !self.face.is_null() {
                if let (Some(_), f, l) = sae.pcurve_face(&new_edge, &self.face, false) {
                    same_range &= f == f2 && l == l2;
                }
                if p.reversed.is_some() {
                    let (a, b) = if new_edge.orientation() == Orientation::Forward { (curve2.clone(), rev) } else { (rev, curve2.clone()) };
                    Builder.update_edge_pcurves_face(&new_edge, a, b, &self.face, 0.)?;
                } else {
                    Builder.update_edge_pcurve_face(&new_edge, curve2.clone(), &self.face, 0.)?;
                }
            }
            if curve3.is_some() {
                sbe.set_range_3d(&new_edge, f3, l3);
            }
            if curve2.is_some() {
                Builder.range_face(&new_edge, &self.face, f2, l2)?;
            }
            if (!p.same_range || !same_range) && !bt::degenerated(&new_edge) {
                Builder.same_range(&new_edge, false)?;
            }
            let (a, b) = if has_curve3d { (f3, l3) } else { (f2, l2) };
            let mut kept = InnerVertices::new();
            for (old, par) in inner {
                let new = TransferParametersProj::copy_nm_vertex_edge(&old, &new_edge, e)?;
                ctx.replace(&old, &new);
                if (par - a).abs() <= P_CONFUSION {
                    ctx.replace(&new, &v1);
                } else if (par - b).abs() <= P_CONFUSION {
                    ctx.replace(&new, &v);
                } else if par > a && par < b {
                    Builder.add(&new_edge, &new)?;
                } else {
                    kept.push((old, par));
                }
            }
            inner = kept;
            Builder.add(&res_wire, &new_edge)?;
            Builder.add(new_wire, &new_edge)?;
            nb_edges += 1;
            v1 = v;
        }
        p.curves3d.clear();
        if nb_edges > 0 {
            res_wire.set_closed(bt::is_closed(&res_wire));
            ctx.replace(e, &res_wire);
        } else {
            ctx.remove(e);
        }
        Ok(())
    }
}

/// The range of a piece, and its first point, the one in the middle and the last one.
fn ends(c3: &Option<HCurve>, c2: &Option<HCurve2d>, p: &Pieces, i: usize, s: Option<&HSurface>, l: &Location) -> Result<(f64, f64, [Pnt; 3])> {
    let at = |a: f64, b: f64| [a, (a + b) / 2., b];
    if let Some(c) = c3 {
        let (a, b) = if is_bounded(c) { (c.first_parameter(), c.last_parameter()) } else { (p.knots3d[i], p.knots3d[i + 1]) };
        let [x, y, z] = at(a, b);
        return Ok((a, b, [c.value(x)?, c.value(y)?, c.value(z)?]));
    }
    let (Some(c), Some(s)) = (c2, s) else { return Err(Error::InvalidInput("ShapeUpgrade_WireDivide: an edge without curves")) };
    let (a, b) = if is_bounded_2d(c) { (c.first_parameter(), c.last_parameter()) } else { (p.knots2d[i], p.knots2d[i + 1]) };
    let point = |t: f64| -> Result<Pnt> {
        let q = c.value(t)?;
        Ok(s.value(q.x(), q.y())?.transformed(l.transformation()))
    };
    let [x, y, z] = at(a, b);
    Ok((a, b, [point(x)?, point(y)?, point(z)?]))
}
