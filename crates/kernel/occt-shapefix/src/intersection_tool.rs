// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeFix_IntersectionTool: edges of one wire, or of two wires of a face, that cross each other are split, cut at a
//! vertex, or joined there.

use occt_bnd::{geom_bnd_lib2d, BndBox2d};
use occt_geom::Geom2dAdaptorCurve;
use occt_int2d::ginter::GInter;
use occt_int2d::intres2d::{Domain, IntersectionPoint, Position};
use occt_shapeanalysis::prelude::*;
use occt_shapeanalysis::shape_analysis::{ShapeAnalysisEdge, ShapeAnalysisSurface, TransferParametersProj};

use crate::Result;

type Boxes = IndexedDataMapOfShape<BndBox2d>;

pub struct ShapeFixIntersectionTool {
    context: Option<HReShape>,
    preci: f64,
    max_tol: f64,
}

/// An edge with its pcurve, as the intersections use it.
struct Side {
    edge: Edge,
    a: f64,
    b: f64,
    curve: Geom2dAdaptorCurve,
}

impl Side {
    fn new(edge: &Edge, face: &Face) -> Result<Option<Side>> {
        let (Some(c), a, b) = ShapeAnalysisEdge::new().pcurve_face(edge, face, false) else { return Ok(None) };
        Ok(Some(Side { edge: edge.clone(), a, b, curve: Geom2dAdaptorCurve::new(&c)? }))
    }
    fn domain(&self) -> Result<Domain> {
        const TOLINT: f64 = 1.0e-10;
        Ok(Domain::new(&self.curve.value(self.a)?, self.a, TOLINT, &self.curve.value(self.b)?, self.b, TOLINT))
    }
    fn point(&self, surf: &ShapeAnalysisSurface, param: f64) -> Result<Pnt> {
        point_on_edge(&self.edge, surf, &self.curve, param)
    }
    fn intersect(&self, other: &Side) -> Result<Option<GInter>> {
        const TOLINT: f64 = 1.0e-10;
        let mut inter = GInter::new();
        inter.perform_domains(&self.curve, &self.domain()?, &other.curve, &other.domain()?, TOLINT, TOLINT)?;
        Ok(inter.is_done().then_some(inter))
    }
    /// The end that a common piece from `p1` to `p2` reaches: the vertex, how far it is, the end of the edge to keep and
    /// where to cut.
    fn end_at(&self, p1: f64, p2: f64, pnt1: &Pnt, pnt2: &Pnt, max_tol_vert: f64) -> Result<Option<(Vertex, f64, f64, f64)>> {
        let sae = ShapeAnalysisEdge::new();
        let (a, b) = (self.a, self.b);
        let reversed = self.edge.orientation() == Orientation::Reversed;
        let mut found: Option<(Vertex, f64)> = None;
        for (v, at_start) in [(sae.first_vertex(&self.edge), true), (sae.last_vertex(&self.edge), false)] {
            let pv = point_of(&v)?;
            let maxdist = max(pnt1.distance(&pv), pnt2.distance(&pv));
            let end = if reversed == at_start { b } else { a };
            let pdist = max((end - p1).abs(), (end - p2).abs());
            if (maxdist < max_tol_vert || pdist < (b - a).abs() * 0.01) && found.as_ref().is_none_or(|f| maxdist < f.1) {
                found = Some((v, maxdist));
            }
        }
        let Some((v, newtol)) = found else { return Ok(None) };
        let dista = (a - p1).abs() + (a - p2).abs();
        let distb = (b - p1).abs() + (b - p2).abs();
        let pend = if dista > distb { a } else { b };
        let cut = if (pend - p1).abs() > (pend - p2).abs() { p2 } else { p1 };
        Ok(Some((v, newtol, pend, cut)))
    }
}

/// std::max: the first when they are equal.
fn max(a: f64, b: f64) -> f64 {
    if a < b {
        b
    } else {
        a
    }
}

fn middle(a: &Pnt, b: &Pnt) -> Pnt {
    Pnt::new((a.x() + b.x()) / 2., (a.y() + b.y()) / 2., (a.z() + b.z()) / 2.)
}

/// GetPointOnEdge: on the 3D curve when the edge has the same parameters everywhere, else on the surface.
pub(crate) fn point_on_edge(edge: &Edge, surf: &ShapeAnalysisSurface, c: &Geom2dAdaptorCurve, param: f64) -> Result<Pnt> {
    if bt::same_parameter(edge) {
        let (cons, l, _, _) = bt::curve(edge);
        if let Some(cons) = cons {
            return Ok(cons.value(param)?.transformed(l.transformation()));
        }
    }
    let p = c.value(param)?;
    Ok(surf.adaptor3d().value(p.x(), p.y())?)
}

/// The box around the pcurve of an edge.
fn box_of(edge: &Edge, face: &Face) -> Result<Option<BndBox2d>> {
    let (Some(c), cf, cl) = ShapeAnalysisEdge::new().pcurve_face(edge, face, false) else { return Ok(None) };
    let outside = matches!(&*c, Curve2d::BSpline(_)) && (cf < c.first_parameter() || cl > c.last_parameter());
    let gac = if outside { Geom2dAdaptorCurve::new(&c) } else { Geom2dAdaptorCurve::with_bounds(&c, cf, cl) };
    let mut b = BndBox2d::new();
    geom_bnd_lib2d::add_curve2d(&gac?, CONFUSION, &mut b)?;
    Ok(Some(b))
}

/// CreateBoxes2d: a box for each edge, and one around them all.
fn create_boxes_2d(sewd: &WireData, face: &Face, boxes: &mut Boxes) -> Result<BndBox2d> {
    let mut total = BndBox2d::new();
    for i in 1..=sewd.nb_edges() {
        let e = sewd.edge(i);
        if let Some(b) = box_of(&e, face)? {
            bind(boxes, &e, b);
            total.add(&b);
        }
    }
    Ok(total)
}

/// SelectIntPnt: of two points the one that lies inside more curves. With it, whether it lies inside each.
fn select_int_pnt(inter: &GInter) -> Result<(IntersectionPoint, bool, bool)> {
    let look = |i: i32| -> Result<(IntersectionPoint, bool, bool)> {
        let ip = *inter.point(i)?;
        let mid1 = ip.transition_of_first().position_on_curve() == Position::Middle;
        let mid2 = ip.transition_of_second().position_on_curve() == Position::Middle;
        Ok((ip, mid1, mid2))
    };
    let one = look(1)?;
    if inter.nb_points()? == 2 {
        let two = look(2)?;
        let status = |p: &(IntersectionPoint, bool, bool)| i32::from(p.1) + 2 * i32::from(p.2);
        if status(&two) > status(&one) {
            return Ok(two);
        }
    }
    Ok(one)
}

/// What to do after a pair of edges was looked at.
enum Step {
    /// The next second edge.
    Next,
    /// The next first edge.
    Break,
}

impl ShapeFixIntersectionTool {
    pub fn new(context: Option<HReShape>, preci: f64, maxtol: f64) -> Self {
        ShapeFixIntersectionTool { context, preci, max_tol: maxtol }
    }
    pub fn context(&self) -> Option<&HReShape> {
        self.context.as_ref()
    }
    pub fn precision(&self) -> f64 {
        self.preci
    }

    /// SplitEdge: two edges that meet in `vert`, or None when `param` is too near to an end.
    pub fn split_edge(&self, edge: &Edge, param: f64, vert: &Vertex, face: &Face, preci: f64) -> Result<Option<(Edge, Edge)>> {
        let sae = ShapeAnalysisEdge::new();
        if sae.first_vertex(edge).is_same(vert) || sae.last_vertex(edge).is_same(vert) {
            return Ok(None);
        }
        let (c2d, a, b) = sae.pcurve_face(edge, face, true);
        if (a - param).abs() < 0.01 * preci || (b - param).abs() < 0.01 * preci {
            return Ok(None);
        }
        let mut p1;
        if bt::same_parameter(edge) && !bt::degenerated(edge) {
            let (c3d, l, _, _) = bt::curve(edge);
            let Some(c3d) = c3d else { return Ok(None) };
            p1 = c3d.value(param)?;
            if !l.is_identity() {
                p1.transform(l.transformation());
            }
        } else {
            let (Some(surf), l) = bt::surface(face) else { return Ok(None) };
            let Some(c2d) = c2d else { return Ok(None) };
            p1 = ShapeAnalysisSurface::new(surf)?.value_pnt2d(c2d.value(param)?)?;
            if !l.is_identity() {
                p1.transform(l.transformation());
            }
        }
        let b_ = Builder;
        let dist = p1.distance(&point_of(vert)?);
        if dist > preci {
            b_.update_vertex_tol(vert, dist)?;
        }
        let mut transfer = TransferParametersProj::new();
        transfer.set_max_tolerance(preci);
        transfer.init(edge, face)?;
        let (first, last) = if a < b { (a, b) } else { (b, a) };
        let sbe = ShapeBuildEdge;
        let we = edge.oriented(Orientation::Forward);
        let new_e1 = sbe.copy_replace_vertices(&we, &sae.first_vertex(&we), &vert.oriented(Orientation::Reversed));
        sbe.copy_pcurves(&new_e1, &we);
        transfer.transfer_range(&new_e1, first, param, true)?;
        b_.same_range(&new_e1, false)?;
        b_.same_parameter(&new_e1, false)?;
        let new_e2 = sbe.copy_replace_vertices(&we, &vert.oriented(Orientation::Forward), &sae.last_vertex(&we));
        sbe.copy_pcurves(&new_e2, &we);
        transfer.transfer_range(&new_e2, param, last, true)?;
        b_.same_range(&new_e2, false)?;
        b_.same_parameter(&new_e2, false)?;
        let orient = edge.orientation();
        let (new_e1, new_e2) = (new_e1.oriented(orient), new_e2.oriented(orient));
        Ok(Some(if orient == Orientation::Reversed { (new_e2, new_e1) } else { (new_e1, new_e2) }))
    }

    /// CutEdge: the edge ends at `cut` instead of at the end that is not `pend`.
    pub fn cut_edge(&self, edge: &Edge, pend: f64, cut: f64, face: &Face) -> Result<bool> {
        let range = (cut - pend).abs();
        if range < 10. * P_CONFUSION {
            return Ok(false);
        }
        let b_ = Builder;
        let (a, b) = bt::range(edge);
        let (low, high) = if cut < pend { (cut, pend) } else { (pend, cut) };
        if !bt::same_parameter(edge) {
            if let (Some(c), fp, lp) = ShapeAnalysisEdge::new().pcurve_face(edge, face, false) {
                if let Curve2d::Trimmed(tc) = &*c {
                    if matches!(&**tc.basis_curve(), Curve2d::Line(_)) {
                        b_.range(edge, low, high, false)?;
                        if (pend - lp).abs() < P_CONFUSION {
                            let cut3d = (cut - fp) * (b - a) / (lp - fp);
                            b_.range(edge, a + cut3d, b, true)?;
                        } else if (pend - fp).abs() < P_CONFUSION {
                            let cut3d = (lp - cut) * (b - a) / (lp - fp);
                            b_.range(edge, a, b - cut3d, true)?;
                        }
                    }
                    return Ok(true);
                }
            }
            return Ok(false);
        }
        if ((a - b).abs() - range).abs() < P_CONFUSION {
            return Ok(false);
        }
        b_.range(edge, low, high, false)?;
        Ok(true)
    }

    fn replace(&self, old: &Shape, new: &Shape) {
        if let Some(c) = &self.context {
            c.replace(old, new);
        }
    }

    /// Puts two edges into the wire in place of edge `num`.
    fn set_split(&self, sewd: &mut WireData, face: &Face, num: i32, edge: &Edge, parts: (Edge, Edge), boxes: &mut Boxes) -> Result<()> {
        let mut wd = WireData::new();
        wd.add_edge(&parts.0, 0);
        wd.add_edge(&parts.1, 0);
        self.replace(edge, &wd.wire());
        sewd.set(&parts.0, num);
        sewd.add_edge(&parts.1, if num == sewd.nb_edges() { 0 } else { num + 1 });
        let i = boxes.find_index(edge);
        if i > 0 {
            boxes.remove_from_index(i);
        }
        for e in [&parts.0, &parts.1] {
            if let Some(b) = box_of(e, face)? {
                bind(boxes, e, b);
            }
        }
        Ok(())
    }

    /// SplitEdge1: splits edge `num` of the wire at a parameter.
    fn split_edge1(&self, sewd: &mut WireData, face: &Face, num: i32, param: f64, vert: &Vertex, preci: f64, boxes: &mut Boxes) -> Result<bool> {
        if num <= 0 || num > sewd.nb_edges() {
            return Ok(false);
        }
        let edge = sewd.edge(num);
        let Some(parts) = self.split_edge(&edge, param, vert, face, preci)? else { return Ok(false) };
        self.set_split(sewd, face, num, &edge, parts, boxes)?;
        Ok(true)
    }

    /// SplitEdge2: splits edge `num` in the middle of a range and takes the range out.
    fn split_edge2(&self, sewd: &mut WireData, face: &Face, num: i32, param1: f64, param2: f64, vert: &Vertex, preci: f64, boxes: &mut Boxes) -> Result<bool> {
        let edge = sewd.edge(num);
        let param = (param1 + param2) / 2.;
        let Some(parts) = self.split_edge(&edge, param, vert, face, preci)? else { return Ok(false) };
        let sae = ShapeAnalysisEdge::new();
        let (c1, fp1, lp1) = sae.pcurve_face(&parts.0, face, false);
        let (c2, fp2, lp2) = sae.pcurve_face(&parts.1, face, false);
        if c1.is_some() && c2.is_some() {
            let (keep1, at1, keep2) = if lp1 == param { (fp1, lp1, lp2) } else { (lp1, fp1, fp2) };
            let straight = (at1 - keep1) * (at1 - param1) > 0.;
            let (cut1, cut2) = if straight { (param1, param2) } else { (param2, param1) };
            self.cut_edge(&parts.0, keep1, cut1, face)?;
            self.cut_edge(&parts.1, keep2, cut2, face)?;
        }
        self.set_split(sewd, face, num, &edge, parts, boxes)?;
        Ok(true)
    }

    /// UnionVertexes: the vertices of two edges that lie nearest to each other become one.
    fn union_vertexes(&self, sewd: &mut WireData, edge1: &Edge, edge2: &mut Edge, num2: i32, boxes: &mut Boxes, b2: &BndBox2d) -> Result<bool> {
        let sbe = ShapeBuildEdge;
        let sae = ShapeAnalysisEdge::new();
        let (v1f, v1l) = (sae.first_vertex(edge1), sae.last_vertex(edge1));
        let (v2f, v2l) = (sae.first_vertex(edge2), sae.last_vertex(edge2));
        let d = |a: &Vertex, b: &Vertex| -> Result<f64> { Ok(point_of(a)?.distance(&point_of(b)?)) };
        let (d11, d12, d21, d22) = (d(&v1f, &v2f)?, d(&v1f, &v2l)?, d(&v1l, &v2f)?, d(&v1l, &v2l)?);
        // The vertex that stays, the one it replaces, and whether that is the first of the second edge.
        let (stays, goes, dist, first) = if d11 < d12 && d11 < d21 && d11 < d22 {
            (&v1f, &v2f, d11, true)
        } else if d12 < d21 && d12 < d22 {
            (&v1f, &v2l, d12, false)
        } else if d21 < d22 {
            (&v1l, &v2f, d21, true)
        } else {
            (&v1l, &v2l, d22, false)
        };
        let tolv = max(tol_of(stays)?, tol_of(goes)?);
        if goes.is_same(stays) || dist >= tolv {
            return Ok(false);
        }
        Builder.update_vertex_tol(stays, tolv)?;
        let new_e = if first { sbe.copy_replace_vertices(edge2, stays, &v2l) } else { sbe.copy_replace_vertices(edge2, &v2f, stays) };
        self.replace(edge2, &new_e);
        sewd.set(&new_e, num2);
        *edge2 = new_e.clone();
        bind(boxes, &new_e, *b2);
        // The neighbours of the second edge get the vertex too.
        let nb = sewd.nb_edges();
        let num21 = if num2 > 1 { num2 - 1 } else { nb };
        let num22 = if num2 < nb { num2 + 1 } else { 1 };
        let beside = [(num21, sewd.edge(num21)), (num22, sewd.edge(num22))];
        let ends: Vec<_> = beside.iter().map(|(_, e)| (sae.first_vertex(e), sae.last_vertex(e))).collect();
        for ((num, e), (vf, vl)) in beside.iter().zip(&ends) {
            for at_first in [true, false] {
                if !(if at_first { vf } else { vl }).is_same(goes) {
                    continue;
                }
                let new_e = if at_first { sbe.copy_replace_vertices(e, stays, vl) } else { sbe.copy_replace_vertices(e, vf, stays) };
                if let Some(b) = boxes.seek(e).copied() {
                    bind(boxes, &new_e, b);
                }
                self.replace(e, &new_e);
                sewd.set(&new_e, *num);
            }
        }
        Ok(true)
    }

    /// FindVertAndSplitEdge: the first edge is split at the nearer vertex of the second.
    #[allow(clippy::too_many_arguments)]
    fn find_vert_and_split_edge(&self, param1: f64, side1: &Side, edge2: &Edge, max_tol_vert: &mut f64, num1: &mut i32, sewd: &mut WireData, face: &Face, sas: &ShapeAnalysisSurface, boxes: &mut Boxes, always: bool) -> Result<bool> {
        let sae = ShapeAnalysisEdge::new();
        let pi1 = side1.point(sas, param1)?;
        let (v1, v2) = (sae.first_vertex(edge2), sae.last_vertex(edge2));
        let (d1, d2) = (pi1.distance(&point_of(&v1)?), pi1.distance(&point_of(&v2)?));
        let (v, dist) = if d1 < d2 { (v1, d1) } else { (v2, d2) };
        let need_split = !(v.is_same(&sae.first_vertex(&side1.edge)) || v.is_same(&sae.last_vertex(&side1.edge)));
        let tol_v = max((dist / 2.) * 1.00001, tol_of(&v)?);
        if (need_split || always) && self.split_edge1(sewd, face, *num1, param1, &v, tol_v, boxes)? {
            Builder.update_vertex_tol(&v, tol_v)?;
            *max_tol_vert = max(*max_tol_vert, tol_v);
            *num1 -= 1;
            return Ok(true);
        }
        Ok(false)
    }

    /// FixSelfIntersectWire: the numbers of edges that were split, cut and removed are added up.
    pub fn fix_self_intersect_wire(&self, sewd: &mut WireData, face: &Face, nb_split: &mut i32, nb_cut: &mut i32, nb_removed: &mut i32) -> Result<bool> {
        let Some(ctx) = self.context.clone() else { return Ok(false) };
        if face.is_null() {
            return Ok(false);
        }
        let sf = ctx.apply(face);
        let mut max_tol_vert = 0.0;
        for v in Explorer::find(&sf, ShapeEnum::Vertex) {
            max_tol_vert = max(max_tol_vert, tol_of(&as_v(&v))?);
        }
        if self.max_tol < max_tol_vert {
            max_tol_vert = self.max_tol;
        }
        let mut boxes = Boxes::new();
        create_boxes_2d(sewd, face, &mut boxes)?;
        let Some(surf) = surface_of(face) else { return Ok(false) };
        let sas = ShapeAnalysisSurface::new(surf)?;
        *nb_split = 0;
        *nb_cut = 0;
        let mut nb_replaced = 0;
        let mut num1 = 1;
        while num1 < sewd.nb_edges() && *nb_split < 30 {
            occt_parallel::tick();
            let mut num2 = num1 + 2;
            while num2 <= sewd.nb_edges() && *nb_split < 30 {
                occt_parallel::tick();
                let Some(step) = self.self_pair(&ctx, sewd, face, &sas, &mut boxes, &mut num1, &mut num2, &mut max_tol_vert, nb_split, nb_cut, nb_removed, &mut nb_replaced)? else {
                    return Ok(false);
                };
                if matches!(step, Step::Break) {
                    break;
                }
                num2 += 1;
            }
            num1 += 1;
        }
        Ok(*nb_split != 0 || *nb_cut != 0 || nb_replaced != 0 || *nb_removed != 0)
    }

    /// One pair of edges of a wire. None: an edge has no pcurve, and nothing more is done.
    #[allow(clippy::too_many_arguments)]
    fn self_pair(&self, ctx: &HReShape, sewd: &mut WireData, face: &Face, sas: &ShapeAnalysisSurface, boxes: &mut Boxes, num1: &mut i32, num2: &mut i32, max_tol_vert: &mut f64, nb_split: &mut i32, nb_cut: &mut i32, nb_removed: &mut i32, nb_replaced: &mut i32) -> Result<Option<Step>> {
        const NEXT: Result<Option<Step>> = Ok(Some(Step::Next));
        const BREAK: Result<Option<Step>> = Ok(Some(Step::Break));
        let sae = ShapeAnalysisEdge::new();
        let b_ = Builder;
        if *num1 == 1 && *num2 == sewd.nb_edges() {
            return NEXT;
        }
        let (edge1, mut edge2) = (sewd.edge(*num1), sewd.edge(*num2));
        if edge1.is_same(&edge2) || bt::degenerated(&edge1) || bt::degenerated(&edge2) {
            return NEXT;
        }
        let (Some(b1), Some(b2)) = (boxes.seek(&edge1).copied(), boxes.seek(&edge2).copied()) else { return NEXT };
        if b1.is_out(&b2) {
            return NEXT;
        }
        let (Some(s1), Some(s2)) = (Side::new(&edge1, face)?, Side::new(&edge2, face)?) else { return Ok(None) };
        let Some(inter) = s1.intersect(&s2)? else { return NEXT };
        let nb_points = inter.nb_points()?;
        if nb_points > 0 && nb_points < 3 {
            let (ip, mid1, mid2) = select_int_pnt(&inter)?;
            let (param1, param2) = (ip.param_on_first(), ip.param_on_second());
            match (mid1, mid2) {
                (true, true) => {
                    let pi1 = s1.point(sas, param1)?;
                    let pi2 = s2.point(sas, param2)?;
                    let mut v = Vertex::default();
                    let mut tol_v = 0.;
                    // An edge that crosses near one of its ends is cut there.
                    let mut cut_near_end = |s: &Side, p: &Pnt, param: f64| -> Result<bool> {
                        let (vf, vl) = (sae.first_vertex(&s.edge), sae.last_vertex(&s.edge));
                        let (dist1, dist2) = (p.distance(&point_of(&vf)?), p.distance(&point_of(&vl)?));
                        let distmin = if dist2 < dist1 { dist2 } else { dist1 };
                        if dist1 == dist2 || distmin >= *max_tol_vert {
                            return Ok(false);
                        }
                        v = if dist1 < dist2 { vf } else { vl };
                        tol_v = max(distmin * 1.00001, tol_of(&v)?);
                        b_.update_vertex_tol(&v, tol_v)?;
                        let pend = if (s.a - param).abs() > (s.b - param).abs() { s.a } else { s.b };
                        let modif = self.cut_edge(&s.edge, pend, param, face)?;
                        if modif {
                            *nb_cut += 1;
                        }
                        Ok(modif || distmin < CONFUSION)
                    };
                    let modif_e1 = cut_near_end(&s1, &pi1, param1)?;
                    let modif_e2 = cut_near_end(&s2, &pi2, param2)?;
                    if modif_e1 && !modif_e2 && self.split_edge1(sewd, face, *num2, param2, &v, tol_v, boxes)? {
                        *nb_split += 1;
                        *num2 -= 1;
                        return NEXT;
                    }
                    if !modif_e1 && modif_e2 && self.split_edge1(sewd, face, *num1, param1, &v, tol_v, boxes)? {
                        *nb_split += 1;
                        *num1 -= 1;
                        return BREAK;
                    }
                    if !modif_e1 && !modif_e2 {
                        tol_v = max((pi1.distance(&pi2) / 2.) * 1.00001, CONFUSION);
                        v = b_.make_vertex(&middle(&pi1, &pi2), tol_v);
                        *max_tol_vert = max(*max_tol_vert, tol_v);
                        let split2 = self.split_edge1(sewd, face, *num2, param2, &v, tol_v, boxes)?;
                        if split2 {
                            *nb_split += 1;
                            *num2 -= 1;
                        }
                        if self.split_edge1(sewd, face, *num1, param1, &v, tol_v, boxes)? {
                            *nb_split += 1;
                            *num1 -= 1;
                            return BREAK;
                        }
                        if split2 {
                            return NEXT;
                        }
                    }
                }
                (true, false) => {
                    if self.find_vert_and_split_edge(param1, &s1, &edge2, max_tol_vert, num1, sewd, face, sas, boxes, false)? {
                        *nb_split += 1;
                        return BREAK;
                    }
                }
                (false, true) => {
                    if self.find_vert_and_split_edge(param2, &s2, &edge1, max_tol_vert, num2, sewd, face, sas, boxes, false)? {
                        *nb_split += 1;
                        return NEXT;
                    }
                }
                (false, false) => {
                    if self.union_vertexes(sewd, &edge1, &mut edge2, *num2, boxes, &b2)? {
                        *nb_replaced += 1;
                    }
                }
            }
        }
        if inter.nb_segments()? != 1 {
            return NEXT;
        }
        let is = inter.segment(1)?;
        if !is.has_first_point() || !is.has_last_point() {
            return NEXT;
        }
        let (ipf, ipl) = (*is.first_point()?, *is.last_point()?);
        let (p11, p21) = (ipf.param_on_first(), ipf.param_on_second());
        let (p12, p22) = (ipl.param_on_first(), ipl.param_on_second());
        let (pnt11, pnt12) = (s1.point(sas, p11)?, s1.point(sas, p12)?);
        let s2 = Side { edge: edge2.clone(), ..s2 };
        let (pnt21, pnt22) = (s2.point(sas, p21)?, s2.point(sas, p22)?);
        if pnt11.distance(&pnt21) > *max_tol_vert || pnt12.distance(&pnt22) > *max_tol_vert {
            return NEXT;
        }
        let (v1, v2) = (sae.first_vertex(&edge1), sae.last_vertex(&edge1));
        let mut new_v = Vertex::default();
        let mut newtol = 0.0;
        // The common piece reaches an end: the edge is cut back to it.
        let mut cut_at_end = |s: &Side, p1: f64, p2: f64, pnt1: &Pnt, pnt2: &Pnt| -> Result<bool> {
            let Some((v, tol, pend, cut)) = s.end_at(p1, p2, pnt1, pnt2, *max_tol_vert)? else { return Ok(false) };
            if self.cut_edge(&s.edge, pend, cut, face)? {
                *nb_cut += 1;
            }
            newtol = tol;
            if newtol > tol_of(&v)? {
                b_.update_vertex_tol(&v, newtol)?;
            } else {
                newtol = tol_of(&v)?;
            }
            new_v = v;
            Ok(true)
        };
        let is_modified1 = cut_at_end(&s1, p11, p12, &pnt11, &pnt12)?;
        let is_modified2 = cut_at_end(&s2, p21, p22, &pnt21, &pnt22)?;
        if is_modified1 && !is_modified2 && self.split_edge2(sewd, face, *num2, p21, p22, &new_v, newtol, boxes)? {
            *nb_split += 1;
            *num2 -= 1;
            return NEXT;
        }
        if !is_modified1 && is_modified2 && self.split_edge2(sewd, face, *num1, p11, p12, &new_v, newtol, boxes)? {
            *nb_split += 1;
            *num1 -= 1;
            return BREAK;
        }
        if is_modified1 || is_modified2 {
            return NEXT;
        }
        let pnt10 = s1.point(sas, (p11 + p12) / 2.)?;
        let pnt20 = s2.point(sas, (p21 + p22) / 2.)?;
        let p0 = middle(&pnt10, &pnt20);
        let dist1 = max(pnt11.distance(&p0), pnt12.distance(&p0));
        let dist2 = max(pnt21.distance(&p0), pnt22.distance(&p0));
        let tol_v = max(max(dist1, dist2), pnt10.distance(&pnt20)) * 1.00001;
        if tol_v < *max_tol_vert {
            // A short common piece shrinks to a vertex.
            let new_v = b_.make_vertex(&pnt10, tol_v);
            if self.split_edge2(sewd, face, *num2, p21, p22, &new_v, tol_v, boxes)? {
                *nb_split += 1;
                *num2 -= 1;
            }
            if self.split_edge2(sewd, face, *num1, p11, p12, &new_v, tol_v, boxes)? {
                *nb_split += 1;
                *num1 -= 1;
                return BREAK;
            }
            return NEXT;
        }
        // A long one is cut out of both edges, which then are removed from the wire.
        let p01 = middle(&pnt11, &pnt21);
        let p02 = middle(&pnt12, &pnt22);
        let mut tol_v1 = max(max(pnt11.distance(&p01), pnt21.distance(&p01)), CONFUSION) * 1.00001;
        let mut tol_v2 = max(max(pnt12.distance(&p02), pnt22.distance(&p02)), CONFUSION) * 1.00001;
        if tol_v1 > *max_tol_vert || tol_v2 > *max_tol_vert {
            return NEXT;
        }
        let at_vertex = |p: &Pnt, tol: f64| -> Result<(i32, Vertex)> {
            let mut n = 0;
            let mut new = Vertex::default();
            for v in [&v1, &v2] {
                let t = max(tol, tol_of(v)?);
                if p.distance(&point_of(v)?) < t {
                    new = b_.make_vertex(&point_of(v)?, t).oriented(v.orientation());
                    n += 1;
                }
            }
            Ok((n, new))
        };
        let (key1, mut new_v1) = at_vertex(&p01, tol_v1)?;
        let (key2, mut new_v2) = at_vertex(&p02, tol_v2)?;
        if key1 > 1 || key2 > 1 {
            return NEXT;
        }
        if key1 == 0 {
            new_v1 = b_.make_vertex(&p01, tol_v1);
        }
        if key2 == 0 {
            new_v2 = b_.make_vertex(&p02, tol_v2);
        }
        let (n1, n2) = (*num1, *num2);
        let mut dnum1 = 0;
        let mut numseg1 = n1;
        if key1 == 0 && key2 > 0 && self.split_edge1(sewd, face, n1, p11, &new_v1, tol_v1, boxes)? {
            *nb_split += 1;
            dnum1 = 1;
            numseg1 = n1 + 1;
        }
        if key1 > 0 && key2 == 0 && self.split_edge1(sewd, face, n1, p12, &new_v2, tol_v2, boxes)? {
            *nb_split += 1;
            dnum1 = 1;
            numseg1 = n1;
        }
        if key1 == 0 && key2 == 0 {
            if self.split_edge1(sewd, face, n1, p11, &new_v1, tol_v1, boxes)? {
                *nb_split += 1;
                dnum1 = 1;
            }
            let (_, a, b) = sae.pcurve_face(&sewd.edge(n1), face, false);
            let at = if (a - p12) * (b - p12) > 0. { n1 + 1 } else { n1 };
            if self.split_edge1(sewd, face, at, p12, &new_v2, tol_v2, boxes)? {
                *nb_split += 1;
                dnum1 += 1;
                numseg1 = n1 + 1;
            }
        }
        // Ends of the second edge that lie in the new vertices take them over.
        let mut ends = [sae.first_vertex(&edge2), sae.last_vertex(&edge2)];
        let points = [point_of(&ends[0])?, point_of(&ends[1])?];
        let mut keys = [0, 0];
        for (k, (p, new_v, tol)) in [(&p01, &new_v1, &mut tol_v1), (&p02, &new_v2, &mut tol_v2)].into_iter().enumerate() {
            for i in 0..2 {
                let d = p.distance(&points[i]);
                if d >= *tol {
                    continue;
                }
                *tol += d;
                b_.update_vertex_tol(new_v, *tol)?;
                let turned = if ends[i].orientation() == new_v.orientation() { new_v.clone() } else { new_v.reversed() };
                ctx.replace(&ends[i], &turned);
                ends[i] = turned;
                *nb_replaced += 1;
                let new_e = if i == 0 {
                    ShapeBuildEdge.copy_replace_vertices(&edge2, new_v, &ends[1])
                } else {
                    ShapeBuildEdge.copy_replace_vertices(&edge2, &ends[0], new_v)
                };
                ctx.replace(&edge2, &new_e);
                sewd.set(&new_e, n2 + dnum1);
                bind(boxes, &new_e, b2);
                edge2 = new_e;
                keys[k] = i + 1;
            }
        }
        let at = n2 + dnum1;
        let mut numseg2 = at;
        if keys[0] == 0 && keys[1] > 0 && self.split_edge1(sewd, face, at, p21, &new_v1, tol_v1, boxes)? {
            *nb_split += 1;
            numseg2 = at;
        }
        if keys[0] > 0 && keys[1] == 0 && self.split_edge1(sewd, face, at, p22, &new_v2, tol_v2, boxes)? {
            *nb_split += 1;
            numseg2 = at + 1;
        }
        if keys[0] == 0 && keys[1] == 0 {
            let mut dnum2 = 0;
            if self.split_edge1(sewd, face, at, p21, &new_v1, tol_v1, boxes)? {
                *nb_split += 1;
                dnum2 = 1;
            }
            let (_, a, b) = sae.pcurve_face(&sewd.edge(at), face, false);
            if (a - p22) * (b - p22) > 0. {
                if self.split_edge1(sewd, face, at + dnum2, p22, &new_v2, tol_v2, boxes)? {
                    *nb_split += 1;
                    numseg2 = at + dnum2;
                }
            } else if self.split_edge1(sewd, face, at, p22, &new_v2, tol_v2, boxes)? {
                *nb_split += 1;
                numseg2 = at + 1;
            }
        }
        if numseg2 <= sewd.nb_edges() {
            sewd.remove(numseg2);
        }
        if numseg1 <= sewd.nb_edges() {
            sewd.remove(numseg1);
        }
        *nb_removed += 2;
        NEXT
    }

    /// FixIntersectingWires: the face gets wires without crossings.
    pub fn fix_intersecting_wires(&self, face: &mut Face) -> Result<bool> {
        let Some(ctx) = self.context.clone() else { return Ok(false) };
        if face.is_null() {
            return Ok(false);
        }
        let mut wires: Vec<Shape> = Vec::new();
        let mut others: Vec<Shape> = Vec::new();
        for s in TIter::new(face, false, true) {
            if s.shape_type() != ShapeEnum::Wire || !matches!(s.orientation(), Orientation::Forward | Orientation::Reversed) {
                others.push(s);
            } else {
                wires.push(s);
            }
        }
        if wires.len() < 2 {
            return Ok(false);
        }
        let mut max_tol_vert = 0.0;
        for v in Explorer::find(face, ShapeEnum::Vertex) {
            max_tol_vert = max(max_tol_vert, tol_of(&as_v(&v))?);
        }
        let Some(surf) = surface_of(face) else { return Ok(false) };
        let sas = ShapeAnalysisSurface::new(surf)?;
        let mut edge_boxes: Vec<Boxes> = Vec::new();
        let mut wire_boxes: Vec<BndBox2d> = Vec::new();
        for w in &wires {
            let mut boxes = Boxes::new();
            wire_boxes.push(create_boxes_2d(&WireData::from_wire(&as_w(w), true, true).0, face, &mut boxes)?);
            edge_boxes.push(boxes);
        }
        let mut is_done = false;
        for n1 in 0..wires.len() - 1 {
            let mut wire1 = wires[n1].clone();
            let mut sewd1 = WireData::from_wire(&as_w(&wire1), true, true).0;
            // The box of the first wire is the one it had before its first change.
            let box1 = wire_boxes[n1];
            for n2 in n1 + 1..wires.len() {
                let wire2 = wires[n2].clone();
                let mut sewd2 = WireData::from_wire(&as_w(&wire2), true, true).0;
                let box2 = wire_boxes[n2];
                if !box1.is_void() && !box2.is_void() && box1.is_out(&box2) {
                    continue;
                }
                let (left, right) = edge_boxes.split_at_mut(n2);
                let (boxes1, boxes2) = (&mut left[n1], &mut right[0]);
                let mut pair = WirePair { nb_modif: 0, nb_replaced: 0, has_modif: false, max_tol_vert };
                let mut num1 = 1;
                while num1 <= sewd1.nb_edges() && pair.nb_modif < 30 {
                    occt_parallel::tick();
                    let edge1 = sewd1.edge(num1);
                    let mut num2 = 1;
                    while num2 <= sewd2.nb_edges() && pair.nb_modif < 30 {
                        occt_parallel::tick();
                        if let Step::Break = self.wires_pair(&ctx, &mut sewd1, &mut sewd2, face, &sas, boxes1, boxes2, &edge1, &mut num1, &mut num2, &mut pair)? {
                            break;
                        }
                        num2 += 1;
                    }
                    num1 += 1;
                }
                max_tol_vert = pair.max_tol_vert;
                if pair.has_modif {
                    is_done = true;
                    let new1 = sewd1.wire().into_shape();
                    ctx.replace(&wire1, &new1);
                    wires[n1] = new1.clone();
                    wire1 = new1;
                    boxes1.clear();
                    wire_boxes[n1] = create_boxes_2d(&sewd1, face, boxes1)?;
                    let new2 = sewd2.wire().into_shape();
                    ctx.replace(&wire2, &new2);
                    wires[n2] = new2;
                    boxes2.clear();
                    wire_boxes[n2] = create_boxes_2d(&sewd2, face, boxes2)?;
                }
            }
        }
        if is_done {
            let newface = face.empty_copied().oriented(Orientation::Forward);
            for s in wires.iter().chain(&others) {
                Builder.add(&newface, s)?;
            }
            let newface = newface.oriented(face.orientation());
            ctx.replace(face, &newface);
            *face = newface;
        }
        Ok(is_done)
    }

    /// One edge of the first wire against one of the second.
    #[allow(clippy::too_many_arguments)]
    fn wires_pair(&self, ctx: &HReShape, sewd1: &mut WireData, sewd2: &mut WireData, face: &Face, sas: &ShapeAnalysisSurface, boxes1: &mut Boxes, boxes2: &mut Boxes, edge1: &Edge, num1: &mut i32, num2: &mut i32, pair: &mut WirePair) -> Result<Step> {
        const NEXT: Result<Step> = Ok(Step::Next);
        const BREAK: Result<Step> = Ok(Step::Break);
        let sae = ShapeAnalysisEdge::new();
        let b_ = Builder;
        let mut edge2 = sewd2.edge(*num2);
        if edge1.is_same(&edge2) || bt::degenerated(edge1) || bt::degenerated(&edge2) {
            return NEXT;
        }
        let (Some(b1), Some(b2)) = (boxes1.seek(edge1).copied(), boxes2.seek(&edge2).copied()) else { return NEXT };
        if b1.is_out(&b2) {
            return NEXT;
        }
        let (Some(s1), Some(s2)) = (Side::new(edge1, face)?, Side::new(&edge2, face)?) else { return NEXT };
        let Some(inter) = s1.intersect(&s2)? else { return NEXT };
        let nb_points = inter.nb_points()?;
        if nb_points > 0 && nb_points < 3 {
            let (ip, mid1, mid2) = select_int_pnt(&inter)?;
            let (param1, param2) = (ip.param_on_first(), ip.param_on_second());
            match (mid1, mid2) {
                (true, true) => {
                    let pi1 = s1.point(sas, param1)?;
                    let pi2 = s2.point(sas, param2)?;
                    let tol_v = max((pi1.distance(&pi2) / 2.) * 1.00001, CONFUSION);
                    let v = b_.make_vertex(&middle(&pi1, &pi2), tol_v);
                    pair.max_tol_vert = max(pair.max_tol_vert, tol_v);
                    let split2 = self.split_edge1(sewd2, face, *num2, param2, &v, tol_v, boxes2)?;
                    if split2 {
                        pair.nb_modif += 1;
                        *num2 -= 1;
                    }
                    if self.split_edge1(sewd1, face, *num1, param1, &v, tol_v, boxes1)? {
                        pair.nb_modif += 1;
                        *num1 -= 1;
                        return BREAK;
                    }
                    if split2 {
                        return NEXT;
                    }
                }
                (true, false) => {
                    if self.find_vert_and_split_edge(param1, &s1, &edge2, &mut pair.max_tol_vert, num1, sewd1, face, sas, boxes1, true)? {
                        pair.nb_modif += 1;
                        return BREAK;
                    }
                }
                (false, true) => {
                    if self.find_vert_and_split_edge(param2, &s2, edge1, &mut pair.max_tol_vert, num2, sewd2, face, sas, boxes2, true)? {
                        pair.nb_modif += 1;
                        return NEXT;
                    }
                }
                (false, false) => {
                    if self.union_vertexes(sewd2, edge1, &mut edge2, *num2, boxes2, &b2)? {
                        pair.nb_replaced += 1;
                    }
                }
            }
        }
        // A split before this pair counts here; one of the pair itself left the loop above.
        pair.has_modif = pair.has_modif || pair.nb_modif != 0 || pair.nb_replaced != 0;
        if inter.nb_segments()? != 1 {
            return NEXT;
        }
        let is = inter.segment(1)?;
        if !is.has_first_point() || !is.has_last_point() {
            return NEXT;
        }
        let (ipf, ipl) = (*is.first_point()?, *is.last_point()?);
        let (p11, p21) = (ipf.param_on_first(), ipf.param_on_second());
        let (p12, p22) = (ipl.param_on_first(), ipl.param_on_second());
        let (pnt11, pnt12) = (s1.point(sas, p11)?, s1.point(sas, p12)?);
        let s2 = Side { edge: edge2.clone(), ..s2 };
        let (pnt21, pnt22) = (s2.point(sas, p21)?, s2.point(sas, p22)?);
        let (v1, v2) = (sae.first_vertex(edge1), sae.last_vertex(edge1));
        let mut is_modified = false;
        for (s, p1, p2, pnt1, pnt2) in [(&s1, p11, p12, &pnt11, &pnt12), (&s2, p21, p22, &pnt21, &pnt22)] {
            let Some((v, newtol, pend, cut)) = s.end_at(p1, p2, pnt1, pnt2, pair.max_tol_vert)? else { continue };
            if !self.cut_edge(&s.edge, pend, cut, face)? {
                return NEXT;
            }
            if newtol > tol_of(&v)? {
                b_.update_vertex_tol(&v, newtol * 1.00001)?;
            }
            is_modified = true;
        }
        if is_modified {
            *num2 -= 1;
            pair.has_modif = true;
            return NEXT;
        }
        let half = |p: f64, q: f64, s: &Side| (q - p).abs() > (s.b - s.a).abs() / 2.;
        if !(half(p11, p12, &s1) || half(p21, p22, &s2)) {
            // A short common piece shrinks to a vertex.
            let p0 = middle(&pnt11, &pnt12);
            let pnt10 = s1.point(sas, (p11 + p12) / 2.)?;
            let pnt20 = s2.point(sas, (p21 + p22) / 2.)?;
            let dist1 = max(pnt11.distance(&p0), pnt12.distance(&pnt10));
            let dist2 = max(pnt21.distance(&p0), pnt22.distance(&pnt10));
            let tol_v = max(max(dist1, dist2), pnt10.distance(&pnt20)) * 1.00001;
            let new_v = b_.make_vertex(&pnt10, tol_v);
            pair.max_tol_vert = max(pair.max_tol_vert, tol_v);
            pair.has_modif = true;
            if self.split_edge2(sewd2, face, *num2, p21, p22, &new_v, tol_v, boxes2)? {
                pair.nb_modif += 1;
                *num2 -= 1;
            }
            if self.split_edge2(sewd1, face, *num1, p11, p12, &new_v, tol_v, boxes1)? {
                pair.nb_modif += 1;
                *num1 -= 1;
                return BREAK;
            }
            return NEXT;
        }
        // A long one becomes one edge in both wires.
        let p01 = middle(&pnt11, &pnt21);
        let p02 = middle(&pnt12, &pnt22);
        let mut tol_v1 = max(max(pnt11.distance(&p01), pnt21.distance(&p01)), CONFUSION) * 1.00001;
        let mut tol_v2 = max(max(pnt12.distance(&p02), pnt22.distance(&p02)), CONFUSION) * 1.00001;
        if tol_v1 > pair.max_tol_vert || tol_v2 > pair.max_tol_vert {
            return NEXT;
        }
        pair.has_modif = true;
        let at_vertex = |p: &Pnt, tol: f64| -> Result<(i32, Vertex)> {
            let mut n = 0;
            let mut new = Vertex::default();
            for v in [&v1, &v2] {
                if p.distance(&point_of(v)?) < max(tol, tol_of(v)?) {
                    new = v.clone();
                    if tol > tol_of(v)? {
                        b_.update_vertex_tol(&new, tol)?;
                    }
                    n += 1;
                }
            }
            Ok((n, new))
        };
        let (key1, mut new_v1) = at_vertex(&p01, tol_v1)?;
        let (key2, mut new_v2) = at_vertex(&p02, tol_v2)?;
        if key1 > 1 || key2 > 1 {
            return NEXT;
        }
        if key1 == 0 {
            new_v1 = b_.make_vertex(&p01, tol_v1);
        }
        if key2 == 0 {
            new_v2 = b_.make_vertex(&p02, tol_v2);
        }
        let n1 = *num1;
        let mut numseg1 = n1;
        if key1 == 0 && key2 > 0 && self.split_edge1(sewd1, face, n1, p11, &new_v1, tol_v1, boxes1)? {
            pair.nb_modif += 1;
            numseg1 = n1 + 1;
        }
        if key1 > 0 && key2 == 0 && self.split_edge1(sewd1, face, n1, p12, &new_v2, tol_v2, boxes1)? {
            pair.nb_modif += 1;
            numseg1 = n1;
        }
        if key1 == 0 && key2 == 0 {
            let mut at = n1;
            if self.split_edge1(sewd1, face, n1, p11, &new_v1, tol_v1, boxes1)? {
                pair.nb_modif += 1;
                let (_, a, b) = sae.pcurve_face(&sewd1.edge(n1), face, false);
                if (a - p12) * (b - p12) > 0. {
                    at += 1;
                }
            }
            if self.split_edge1(sewd1, face, at, p12, &new_v2, tol_v2, boxes1)? {
                pair.nb_modif += 1;
                numseg1 = n1 + 1;
            }
        }
        let mut seg_e = sewd1.edge(numseg1);
        let mut ends = [sae.first_vertex(&edge2), sae.last_vertex(&edge2)];
        let points = [point_of(&ends[0])?, point_of(&ends[1])?];
        let mut keys = [0, 0];
        for (k, (p, new_v, tol)) in [(&p01, &new_v1, &mut tol_v1), (&p02, &new_v2, &mut tol_v2)].into_iter().enumerate() {
            for i in 0..2 {
                let d = p.distance(&points[i]);
                if d >= *tol {
                    continue;
                }
                *tol += d;
                b_.update_vertex_tol(new_v, *tol)?;
                ends[i] = new_v.clone();
                let new_e = if i == 0 {
                    ShapeBuildEdge.copy_replace_vertices(&edge2, new_v, &ends[1])
                } else {
                    ShapeBuildEdge.copy_replace_vertices(&edge2, &ends[0], new_v)
                };
                ctx.replace(&edge2, &new_e);
                sewd2.set(&new_e, *num2);
                bind(boxes2, &new_e, b2);
                edge2 = new_e;
                keys[k] = i + 1;
            }
        }
        let n2 = *num2;
        let mut numseg2 = n2;
        if keys[0] == 0 && keys[1] > 0 && self.split_edge1(sewd2, face, n2, p21, &new_v1, tol_v1, boxes2)? {
            pair.nb_modif += 1;
            numseg2 = n2 + 1;
        }
        if keys[0] > 0 && keys[1] == 0 && self.split_edge1(sewd2, face, n2, p22, &new_v2, tol_v2, boxes2)? {
            pair.nb_modif += 1;
            numseg2 = n2;
        }
        if keys[0] == 0 && keys[1] == 0 {
            let mut at = n2;
            if self.split_edge1(sewd2, face, n2, p21, &new_v1, tol_v1, boxes2)? {
                pair.nb_modif += 1;
                numseg2 = n2 + 1;
                let (_, a, b) = sae.pcurve_face(&sewd2.edge(n2), face, false);
                if (a - p22) * (b - p22) > 0. {
                    at += 1;
                }
            }
            if self.split_edge1(sewd2, face, at, p22, &new_v2, tol_v2, boxes2)? {
                pair.nb_modif += 1;
                numseg2 = n2 + 1;
            }
        }
        let tmp_e = sewd2.edge(numseg2);
        if let Some(b) = boxes1.seek(&seg_e).copied() {
            bind(boxes2, &tmp_e, b);
        }
        if !sae.first_vertex(&seg_e).is_same(&sae.first_vertex(&tmp_e)) {
            seg_e = seg_e.reversed();
        }
        ctx.replace(&tmp_e, &seg_e);
        sewd2.set(&seg_e, numseg2);
        *num1 -= 1;
        BREAK
    }
}

/// What was done to a pair of wires so far.
struct WirePair {
    nb_modif: i32,
    nb_replaced: i32,
    has_modif: bool,
    max_tol_vert: f64,
}
