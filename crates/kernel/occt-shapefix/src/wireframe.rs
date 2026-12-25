// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeFix_Wireframe: closes the gaps in all wires of a shape, and joins small edges with their neighbours or drops
//! them.

use std::f64::consts::PI;

use occt_shapeanalysis::prelude::*;
use occt_shapeanalysis::shape_analysis::{ShapeAnalysisEdge, ShapeAnalysisWire, TransferParametersProj};
use occt_shapeanalysis::shape_construct::{join_curves, join_curves_2d};

use crate::edge::ShapeFixEdge;
use crate::root::ShapeFixRoot;
use crate::shapefix::same_parameter;
use crate::wire::ShapeFixWire;
use crate::{Error, Result};

#[derive(Clone)]
pub struct ShapeFixWireframe {
    pub root: ShapeFixRoot,
    /// ModeDropSmallEdges: small edges that cannot be joined are taken out.
    pub mode_drop_small_edges: bool,
    limit_angle: f64,
    shape: Shape,
    status_wire_gaps: i32,
    status_small_edges: i32,
}

/// What CheckSmallEdges finds and MergeSmallEdges works on.
#[derive(Default)]
pub struct SmallEdges {
    pub small: MapOfShape,
    pub edge_to_faces: IndexedDataMapOfShape<Vec<Shape>>,
    pub face_with_small: IndexedDataMapOfShape<Vec<Shape>>,
    /// Edges that a wire holds more than once.
    pub multi: MapOfShape,
}

const SMALL_EDGE: &str = "FixWireframe.FixSmallEdges.MSG0";

fn is_manifold(e: &Shape) -> bool {
    matches!(e.orientation(), Orientation::Forward | Orientation::Reversed)
}
fn ori(fwd: bool) -> Orientation {
    if fwd {
        Orientation::Forward
    } else {
        Orientation::Reversed
    }
}
/// std::max and std::min: the first when they are equal.
fn max(a: f64, b: f64) -> f64 {
    if a < b {
        b
    } else {
        a
    }
}
fn min(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}

/// JoinEdges: one edge of two, on all the faces, or none. The first value says which of the two it stands for; it holds
/// also when nothing came of it.
fn join_edges(e1: &Edge, e2: &Edge, faces: &[Shape]) -> (bool, Option<Edge>) {
    let mut replace_first = true;
    let e = try_join_edges(e1, e2, faces, &mut replace_first).unwrap_or(None);
    (replace_first, e)
}

fn try_join_edges(e1: &Edge, e2: &Edge, faces: &[Shape], replace_first: &mut bool) -> Result<Option<Edge>> {
    let sae = ShapeAnalysisEdge::new();
    let b = Builder;
    let (v11, v12) = (sae.first_vertex(e1), sae.last_vertex(e1));
    let (v21, v22) = (sae.first_vertex(e2), sae.last_vertex(e2));
    let is_same = v11.is_same(&v12) || v22.is_same(&v21);
    let mut newedge = b.make_edge_empty();
    let (Some(c3d1), cf1, cl1) = sae.curve3d(e1, false) else { return Ok(None) };
    let (Some(c3d2), cf2, cl2) = sae.curve3d(e2, false) else { return Ok(None) };
    b.add(&newedge, &v11.oriented(Orientation::Forward))?;
    b.add(&newedge, &v22.oriented(Orientation::Reversed))?;
    let (mut r1, mut r2) = ((cf1, cl1), (cf2, cl2));
    let Some(res) = join_curves(&c3d1, &c3d2, e1.orientation(), e2.orientation(), &mut r1, &mut r2)? else { return Ok(None) };
    let (is_rev1, is_rev2) = (res.is_rev1, res.is_rev2);
    if !is_same && (is_rev1 || is_rev2) {
        return Ok(None);
    }
    *replace_first = !is_rev1;
    let mut newf = r1.0;
    let mut newl = r1.1 + r2.1 - r2.0;
    let (mut or1, mut or2) = (e1.orientation(), e2.orientation());
    let ismanifold = is_manifold(e1);
    if ismanifold != is_manifold(e2) {
        return Ok(None);
    }
    if ismanifold {
        or1 = ori(is_rev1 != (or1 == Orientation::Forward));
        or2 = ori(is_rev2 != (or2 == Orientation::Forward));
    }
    let (fp, lp) = (res.curve.first_parameter(), res.curve.last_parameter());
    b.update_edge_curve(&newedge, Some(res.curve), &Location::default(), max(bt::tolerance_edge(e1), bt::tolerance_edge(e2)))?;
    if fp > newf {
        newf = fp;
    }
    if lp < newl {
        newl = lp;
    }
    b.range(&newedge, newf, newl, false)?;

    for f in faces {
        let face = as_f(f);
        let (Some(c2d1), first1, last1) = sae.pcurve_face(e1, &face, false) else { return Ok(None) };
        let (Some(c2d2), first2, last2) = sae.pcurve_face(e2, &face, false) else { return Ok(None) };
        let (mut r1, mut r2) = ((first1, last1), (first2, last2));
        let Some(res) = join_curves_2d(&c2d1, &c2d2, or1, or2, &mut r1, &mut r2, is_same)? else { return Ok(None) };
        if ismanifold && !is_same && (res.is_rev1 || res.is_rev2) {
            return Ok(None);
        }
        if res.is_rev1 {
            *replace_first = false;
        }
        let mut newf1 = r1.0;
        let mut newl1 = r1.1 + (r2.1 - r2.0);
        if res.curve.first_parameter() > newf1 {
            newf1 = res.curve.first_parameter();
        }
        if res.curve.last_parameter() < newl1 {
            newl1 = res.curve.last_parameter();
        }
        match (sae.is_seam_face(e1, &face), sae.is_seam_face(e2, &face)) {
            (true, true) => {
                let (Some(c12), a1, b1) = sae.pcurve_face(&as_e(&e1.reversed()), &face, false) else { return Ok(None) };
                let (Some(c22), a2, b2) = sae.pcurve_face(&as_e(&e2.reversed()), &face, false) else { return Ok(None) };
                let Some(res2) = join_curves_2d(&c12, &c22, or1, or2, &mut (a1, b1), &mut (a2, b2), is_same)? else { return Ok(None) };
                if !is_same && (is_rev1 || is_rev2) {
                    return Ok(None);
                }
                b.update_edge_pcurves_face(&newedge, Some(res.curve), Some(res2.curve), &face, 0.)?;
            }
            (false, false) => b.update_edge_pcurve_face(&newedge, Some(res.curve), &face, 0.)?,
            _ => return Ok(None),
        }
        b.range_face(&newedge, &face, newf1, newl1)?;
        if !ismanifold {
            newedge.set_orientation(if *replace_first { or1 } else { or2 });
        }
    }
    b.same_range(&newedge, false)?;
    Ok(Some(newedge))
}

/// The angle between the ends of two edges, a right one when an end has no direction.
fn angle_between(c1: &HCurve, par1: f64, rev1: bool, c2: &HCurve, par2: f64, rev2: bool) -> Result<f64> {
    let mut v1 = c1.d1(par1)?.d1;
    let mut v2 = c2.d1(par2)?.d1;
    if rev1 {
        v1.reverse();
    }
    if rev2 {
        v2.reverse();
    }
    let tol2 = precision::square_confusion();
    if v1.square_magnitude() < tol2 || v2.square_magnitude() < tol2 {
        return Ok(PI / 2.);
    }
    Ok(v1.angle(&v2)?.abs())
}

impl Default for ShapeFixWireframe {
    fn default() -> Self {
        ShapeFixWireframe {
            root: ShapeFixRoot::new(),
            mode_drop_small_edges: false,
            limit_angle: -1.,
            shape: Shape::default(),
            status_wire_gaps: encode_status(Status::Ok),
            status_small_edges: encode_status(Status::Ok),
        }
    }
}

impl ShapeFixWireframe {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn from_shape(shape: &Shape) -> Self {
        ShapeFixWireframe { shape: shape.clone(), ..Self::default() }
    }
    pub fn load(&mut self, shape: &Shape) {
        self.clear_statuses();
        self.shape = shape.clone();
    }
    pub fn clear_statuses(&mut self) {
        self.status_wire_gaps = encode_status(Status::Ok);
        self.status_small_edges = encode_status(Status::Ok);
    }
    pub fn shape(&self) -> Shape {
        self.shape.clone()
    }
    /// SetLimitAngle: edges that meet at a larger angle are not joined; negative means no limit.
    pub fn set_limit_angle(&mut self, angle: f64) {
        self.limit_angle = angle;
    }
    pub fn limit_angle(&self) -> f64 {
        self.limit_angle
    }
    pub fn status_wire_gaps(&self, s: Status) -> bool {
        decode_status(self.status_wire_gaps, s)
    }
    pub fn status_small_edges(&self, s: Status) -> bool {
        decode_status(self.status_small_edges, s)
    }

    /// The context, and the shape as it is there now.
    fn start(&mut self) -> HReShape {
        match self.root.context() {
            Some(c) => {
                let c = c.clone();
                self.shape = c.apply(&self.shape);
                c
            }
            None => {
                let c = HReShape::new();
                self.root.set_context(Some(c.clone()));
                c
            }
        }
    }

    /// Works on each part of a compound; a part that is there several times once.
    fn each_part(&mut self, ctx: &HReShape, f: fn(&mut Self) -> Result<bool>) -> Result<()> {
        let mut known: IndexedDataMapOfShape<Shape> = IndexedDataMapOfShape::new();
        let mut modified = false;
        let comp = Builder.make_compound();
        let sav = self.shape.clone();
        for part in TIter::new(&sav, true, true) {
            let loc = part.location().clone();
            let part = part.located(Location::default());
            let res = match known.seek(&part) {
                Some(r) => r.oriented(part.orientation()),
                None => {
                    self.shape = part.clone();
                    f(self)?;
                    let res = self.shape.clone();
                    if !res.is_null() {
                        bind(&mut known, &self.shape, res.clone());
                    }
                    res
                }
            };
            if !res.is_same(&part) {
                modified = true;
            }
            if !res.is_null() {
                Builder.add(&comp, &res.located(loc))?;
            }
        }
        if modified {
            ctx.replace(&sav, &comp.oriented(sav.orientation()));
        }
        self.shape = ctx.apply(&sav);
        Ok(())
    }

    /// FixWireGaps: closes the gaps between the curves of neighbouring edges, in space and on the faces.
    pub fn fix_wire_gaps(&mut self) -> Result<bool> {
        self.status_wire_gaps = encode_status(Status::Ok);
        if self.shape.is_null() {
            return Ok(false);
        }
        let ctx = self.start();
        if self.shape.is_null() {
            return Ok(false);
        }
        let prec = if self.root.precision() > 0. { self.root.precision() } else { CONFUSION };
        if self.shape.shape_type() == ShapeEnum::Compound {
            self.each_part(&ctx, Self::fix_wire_gaps)?;
            return Ok(self.status_wire_gaps(Status::Done));
        }
        let mut sfw = ShapeFixWire::new();
        sfw.set_context(Some(ctx.clone()));
        sfw.set_precision(prec);
        for x in Explorer::find(&self.shape, ShapeEnum::Face) {
            let mut face = as_f(&ctx.apply(&x));
            if face.orientation() == Orientation::Reversed {
                face.set_orientation(Orientation::Forward);
            }
            for w in TIter::new(&face, true, true) {
                if w.shape_type() != ShapeEnum::Wire {
                    continue;
                }
                sfw.init(&as_w(&ctx.apply(&w)), &face, prec)?;
                sfw.fix_reorder(false)?;
                sfw.fix_gaps3d()?;
                self.note_gaps(sfw.statuses.gaps3d, Status::Done1, Status::Fail1);
                sfw.fix_gaps2d()?;
                self.note_gaps(sfw.statuses.gaps2d, Status::Done2, Status::Fail2);
                if decode_status(sfw.statuses.gaps3d | sfw.statuses.gaps2d, Status::Done) {
                    self.root.warn(&w, "FixWireframe.FixFixWireGaps.MSG0");
                }
            }
        }
        for w in Explorer::new(&self.shape, ShapeEnum::Wire, ShapeEnum::Face) {
            sfw.load(&as_w(&ctx.apply(&w)));
            sfw.set_precision(prec);
            sfw.fix_reorder(false)?;
            sfw.fix_gaps3d()?;
            self.note_gaps(sfw.statuses.gaps3d, Status::Done1, Status::Fail1);
            if decode_status(sfw.statuses.gaps3d, Status::Done) {
                self.root.warn(&w, "FixWireframe.FixFixWireGaps.MSG0");
            }
        }
        if !self.status_wire_gaps(Status::Done) {
            return Ok(false);
        }

        self.shape = ctx.apply(&self.shape);
        same_parameter(&self.shape, false, 0., None)?;
        let mut sfe = ShapeFixEdge::new();
        let mut finish = |sfw: &mut ShapeFixWire, wire: &Shape| -> Result<()> {
            sfw.fix_reorder(false)?;
            sfw.fix_self_intersection()?;
            for e in TIter::new(wire, true, true) {
                sfe.fix_vertex_tolerance(&as_e(&e))?;
            }
            Ok(())
        };
        for x in Explorer::find(&self.shape, ShapeEnum::Face) {
            let mut face = as_f(&x);
            if face.orientation() == Orientation::Reversed {
                face.set_orientation(Orientation::Forward);
            }
            for w in TIter::new(&face, true, true) {
                if w.shape_type() != ShapeEnum::Wire {
                    continue;
                }
                sfw.init(&as_w(&w), &face, prec)?;
                finish(&mut sfw, &w)?;
            }
        }
        for w in Explorer::new(&self.shape, ShapeEnum::Wire, ShapeEnum::Face) {
            sfw.load(&as_w(&w));
            sfw.set_precision(prec);
            finish(&mut sfw, &w)?;
        }
        Ok(true)
    }

    fn note_gaps(&mut self, status: i32, done: Status, fail: Status) {
        if decode_status(status, Status::Done) {
            self.status_wire_gaps |= encode_status(done);
        }
        if decode_status(status, Status::Fail) {
            self.status_wire_gaps |= encode_status(fail);
        }
    }

    /// FixSmallEdges: joins or drops the edges shorter than the precision.
    pub fn fix_small_edges(&mut self) -> Result<bool> {
        self.status_small_edges = encode_status(Status::Ok);
        if self.shape.is_null() {
            return Ok(false);
        }
        let ctx = self.start();
        if self.shape.is_null() {
            return Ok(false);
        }
        if self.shape.shape_type() == ShapeEnum::Compound {
            self.each_part(&ctx, Self::fix_small_edges)?;
            return Ok(self.status_small_edges(Status::Done));
        }
        let mut found = SmallEdges::default();
        self.check_small_edges(&mut found)?;
        self.merge_small_edges(&mut found, false, -1.)?;
        Ok(self.status_small_edges(Status::Done))
    }

    /// CheckSmallEdges: which edges are small, and which faces lie at each edge.
    pub fn check_small_edges(&self, found: &mut SmallEdges) -> Result<bool> {
        let prec = self.root.precision();
        for facet in Explorer::find(&self.shape, ShapeEnum::Face) {
            let mut edge_list: Vec<Shape> = Vec::new();
            let mut face = as_f(&facet);
            if facet.orientation() == Orientation::Reversed {
                face.set_orientation(Orientation::Forward);
            }
            for w in TIter::new(&face, true, true) {
                if w.shape_type() == ShapeEnum::Wire {
                    let (wd, _) = WireData::from_wire(&as_w(&w), true, false);
                    let saw = ShapeAnalysisWire::from_wire_data_face(wd, &face, prec)?;
                    check_wire(saw, Some(&facet), prec, found, &mut edge_list)?;
                }
            }
            if !edge_list.is_empty() {
                bind(&mut found.face_with_small, &facet, edge_list);
            }
        }
        for w in Explorer::new(&self.shape, ShapeEnum::Wire, ShapeEnum::Face) {
            let mut saw = ShapeAnalysisWire::new();
            saw.set_precision(prec);
            saw.load_wire(&as_w(&w));
            check_wire(saw, None, prec, found, &mut Vec::new())?;
        }
        Ok(!found.small.is_empty())
    }

    /// MergeSmallEdges: joins each small edge with the neighbour it meets more smoothly, when both lie on the same faces;
    /// else drops it, when `mode_drop` or the mode of the tool says so.
    pub fn merge_small_edges(&mut self, found: &mut SmallEdges, mode_drop: bool, limit_angle: f64) -> Result<bool> {
        if found.small.is_empty() {
            return Ok(false);
        }
        let ctx = self.start_context();
        let limit = (limit_angle > -1.0 || self.limit_angle > -1.0).then(|| max(limit_angle, self.limit_angle));
        let drop = mode_drop || self.mode_drop_small_edges;
        let mut new_vertices: IndexedDataMapOfShape<Shape> = IndexedDataMapOfShape::new();
        let mut sfw = ShapeFixWire::new();
        sfw.set_context(Some(ctx.clone()));
        for x in Explorer::find(&self.shape, ShapeEnum::Face) {
            if found.face_with_small.seek(&x).is_none_or(|l| l.is_empty()) {
                continue;
            }
            let facet = as_f(&ctx.apply(&x));
            if !facet.is_same(&x) {
                // What was changed with a neighbour is known here by its new edges.
                for e in Explorer::find(&x, ShapeEnum::Edge) {
                    let (stat, new_edge) = ctx.status_shape(&e, true);
                    if stat > 0 {
                        if found.small.remove(&e) {
                            found.small.add(&new_edge);
                        }
                        if let Some(l) = found.edge_to_faces.seek(&e).cloned() {
                            unbind(&mut found.edge_to_faces, &e);
                            bind(&mut found.edge_to_faces, &new_edge, l);
                        }
                    }
                }
            }
            if facet.is_null() {
                continue;
            }
            let mut face = facet.clone();
            for w in TIter::new(&facet, true, true) {
                if w.shape_type() != ShapeEnum::Wire {
                    continue;
                }
                if face.orientation() == Orientation::Reversed {
                    face.set_orientation(Orientation::Forward);
                }
                let (wd, _) = WireData::from_wire(&as_w(&w), true, false);
                sfw.load_wire_data(wd);
                self.merge_in_wire(&ctx, &mut sfw, &w, Some((&x, &face)), found, drop, limit, &mut new_vertices)?;
            }
            face.set_orientation(facet.orientation());
            let new_shape = ctx.apply(&face);
            if !new_shape.is_null() && first_child(&new_shape).is_none() {
                ctx.remove(&new_shape);
                self.root.warn(&face, "FixWireframe.FixSmallEdges.MSG2");
            }
        }
        for w in Explorer::new(&self.shape, ShapeEnum::Wire, ShapeEnum::Face) {
            sfw.load(&as_w(&w));
            self.merge_in_wire(&ctx, &mut sfw, &w, None, found, drop, limit, &mut new_vertices)?;
        }
        for (v, n) in new_vertices.iter() {
            ctx.replace(v, n);
        }
        self.shape = ctx.apply(&self.shape);
        same_parameter(&self.shape, false, 0., None)?;
        Ok(self.status_small_edges(Status::Done))
    }

    fn start_context(&mut self) -> HReShape {
        match self.root.context() {
            Some(c) => c.clone(),
            None => {
                let c = HReShape::new();
                self.root.set_context(Some(c.clone()));
                c
            }
        }
    }

    /// The part of MergeSmallEdges for one wire, of a face or free.
    #[allow(clippy::too_many_arguments)]
    fn merge_in_wire(
        &mut self,
        ctx: &HReShape,
        sfw: &mut ShapeFixWire,
        wire: &Shape,
        face: Option<(&Shape, &Face)>,
        found: &mut SmallEdges,
        drop: bool,
        limit: Option<f64>,
        new_vertices: &mut IndexedDataMapOfShape<Shape>,
    ) -> Result<()> {
        let prec = self.root.precision();
        let sae = ShapeAnalysisEdge::new();
        sfw.fix_reorder(false)?;
        let mut index = 1;
        while index <= sfw.nb_edges() && sfw.nb_edges() > 1 {
            occt_parallel::tick();
            let nb = sfw.nb_edges();
            let prev = if index == 1 { nb } else { index - 1 };
            let next = if index == nb { 1 } else { index + 1 };
            let wd = sfw.wire_data();
            let (mut edge1, mut edge2, edge3) = (wd.edge(prev), wd.edge(index), wd.edge(next));
            if edge2.is_same(&edge1) || edge2.is_same(&edge3) || !found.small.contains(&edge2) {
                index += 1;
                continue;
            }
            let (is_seam, is_seam1, is_seam2) = (wd.is_seam(index), wd.is_seam(prev), wd.is_seam(next));
            let mut take_next = edge1.is_same(&edge3);
            let (mut ang1, mut ang2) = (0., 0.);
            if let ((Some(c1), _, last1), (Some(c2), first2, last2), (Some(c3), first3, _)) =
                (sae.curve3d(&edge1, true), sae.curve3d(&edge2, true), sae.curve3d(&edge3, true))
            {
                let rev = |e: &Edge| e.orientation() == Orientation::Reversed;
                ang1 = angle_between(&c1, last1, rev(&edge1), &c2, first2, rev(&edge2))?;
                ang2 = angle_between(&c2, last2, rev(&edge2), &c3, first3, rev(&edge3))?;
            }
            if found.multi.contains(&edge1) || found.multi.contains(&edge2) {
                index += 1;
                continue;
            }

            // With which neighbour does the edge share its faces?
            let faces_at = |e: &Edge| found.edge_to_faces.seek(e).cloned().unwrap_or_default();
            let (list1, list2, list3) = (faces_at(&edge1), faces_at(&edge2), faces_at(&edge3));
            let same = |l: &[Shape], seam: bool| l.len() == list2.len() && is_seam == seam && l.iter().all(|f| list2.iter().any(|g| g.is_same(f)));
            let same_set1 = same(&list1, is_seam1);
            let same_set2 = same(&list3, is_seam2);
            let too_sharp = |a: f64| limit.is_some_and(|l| a > l);
            let mut is_lim_angle = false;
            let join_next = if same_set1 && same_set2 {
                if (ang2 - ang1).abs() > precision::angular() {
                    take_next = ang2 < ang1;
                }
                is_lim_angle = too_sharp(min(ang1, ang2));
                take_next
            } else if same_set1 {
                is_lim_angle = too_sharp(ang1);
                false
            } else if same_set2 {
                is_lim_angle = too_sharp(ang2);
                take_next = true;
                true
            } else {
                false
            };
            if join_next {
                edge1 = edge2;
                edge2 = edge3;
            }

            if (same_set1 || same_set2) && !is_lim_angle {
                let joined = if self.is_need_join(ctx, &list2, face.map(|f| f.0), &edge1, &edge2)? {
                    let faces: Vec<Shape> = list2.iter().map(|f| ctx.apply(f)).collect();
                    join_edges(&edge1, &edge2, &faces)
                } else {
                    (true, None)
                };
                let (replace_first, Some(edge3)) = joined else {
                    index += 1;
                    self.status_small_edges |= encode_status(Status::Fail1);
                    continue;
                };
                for v in [sae.first_vertex(&edge3), sae.last_vertex(&edge3)] {
                    if !new_vertices.contains(&v) {
                        new_vertices.add(&v, v.as_shape().empty_copied());
                    }
                }
                // Vertices inside the two edges come along.
                for from in [&edge1, &edge2] {
                    for v in TIter::new(from, false, true).filter(|v| !is_manifold(v)) {
                        let new_v = TransferParametersProj::copy_nm_vertex_edge(&as_v(&v), &edge3, from)?;
                        Builder.add(&edge3, &new_v)?;
                        ctx.replace(&v, &new_v);
                    }
                }
                let (stays, goes) = if replace_first { (&edge1, &edge2) } else { (&edge2, &edge1) };
                ctx.replace(stays, &edge3);
                ctx.remove(goes);
                self.root.warn(goes, SMALL_EDGE);
                let place = if take_next { next } else { prev };
                sfw.wire_data().set(&edge3, place);
                let mut saw = match face {
                    Some((_, f)) => ShapeAnalysisWire::from_wire_data_face(sfw.wire_data().clone(), f, prec)?,
                    None => {
                        let mut s = ShapeAnalysisWire::new();
                        s.load(sfw.wire_data().clone());
                        s.set_precision(prec);
                        s
                    }
                };
                let newsmall = saw.check_small_edge(place, prec)?;
                sfw.wire_data().remove(index);
                unbind(&mut found.edge_to_faces, &edge1);
                unbind(&mut found.edge_to_faces, &edge2);
                bind(&mut found.edge_to_faces, &edge3, list2.clone());
                found.small.remove(&edge1);
                found.small.remove(&edge2);
                if newsmall {
                    found.small.add(&edge3);
                }
                for f in &list2 {
                    let Some(edges) = found.face_with_small.change_seek(f) else { continue };
                    if newsmall {
                        edges.push(edge3.as_shape().clone());
                    }
                    edges.retain(|e| !e.is_same(&edge1) && !e.is_same(&edge2));
                    if edges.is_empty() {
                        unbind(&mut found.face_with_small, f);
                    }
                }
                self.status_small_edges |= encode_status(Status::Done1);
            } else if drop {
                let mut temp_wire = WireData::new();
                temp_wire.add_wire(&sfw.wire(), 0);
                temp_wire.remove(index);
                let removed = if take_next { edge1 } else { edge2 };
                let mut temp_saw = ShapeAnalysisWire::new();
                temp_saw.load(temp_wire.clone());
                let nb = temp_saw.nb_edges();
                let newindex = if index <= nb { index } else { 1 };
                temp_saw.check_connected_edge(newindex, prec)?;
                if temp_saw.last_check_status(Status::Fail) {
                    index += 1;
                    continue;
                }
                sfw.wire_data().remove(index);
                let tmp1 = temp_wire.edge(newindex);
                let tmp2 = temp_wire.edge(if newindex == 1 { nb } else { newindex - 1 });
                let (l1, l2) = {
                    let faces_at = |e: &Edge| found.edge_to_faces.seek(e).cloned().unwrap_or_default();
                    (faces_at(&tmp1), faces_at(&tmp2))
                };
                let at = if newindex <= sfw.nb_edges() { newindex } else { 1 };
                sfw.fix_connected_edge(at, prec, true)?;
                let at = if newindex <= sfw.nb_edges() { newindex } else { 1 };
                sfw.fix_degenerated_edge(at)?;
                let (new1, new2) = (ctx.apply(&tmp1), ctx.apply(&tmp2));
                ctx.remove(&removed);
                self.root.warn(&removed, SMALL_EDGE);
                found.small.remove(&removed);
                for e in [&removed, &tmp1, &tmp2] {
                    unbind(&mut found.edge_to_faces, e);
                }
                bind(&mut found.edge_to_faces, &new1, l1.clone());
                bind(&mut found.edge_to_faces, &new2, l2.clone());
                for (old, new, faces) in [(&tmp1, &new1, &l1), (&tmp2, &new2, &l2)] {
                    if !found.small.remove(old) {
                        continue;
                    }
                    found.small.add(new);
                    for f in faces {
                        let edges = found
                            .face_with_small
                            .change_seek(f)
                            .ok_or(Error::NullObject("ShapeFix_Wireframe::MergeSmallEdges: face without small edges"))?;
                        let n = edges.len();
                        edges.retain(|e| !e.is_same(old));
                        let gone = n - edges.len();
                        edges.extend(std::iter::repeat_n(new.clone(), gone));
                    }
                }
                self.status_small_edges |= encode_status(Status::Done3);
            } else {
                // Only a closed edge on one face can go without a neighbour, when it is no loop.
                let ed = if take_next { &edge1 } else { &edge2 };
                if let (Some(c), f1, l1) = sae.curve3d(ed, false) {
                    let (p1, p2, p3) = (c.value(f1)?, c.value(l1)?, c.value((f1 + l1) * 0.5)?);
                    if p1.distance(&p3) > p1.distance(&p2) {
                        index += 1;
                        continue;
                    }
                }
                if list2.len() == 1 && sae.first_vertex(ed).is_same(&sae.last_vertex(ed)) {
                    sfw.wire_data().remove(index);
                    ctx.remove(ed);
                    self.root.warn(ed, SMALL_EDGE);
                    found.small.remove(ed);
                    unbind(&mut found.edge_to_faces, ed);
                    self.status_small_edges |= encode_status(Status::Done2);
                } else {
                    index += 1;
                }
            }
        }
        if sfw.nb_edges() == 1 && drop {
            let edge = sfw.wire_data().edge(1);
            if found.small.contains(&edge) {
                sfw.wire_data().remove(1);
                ctx.remove(&edge);
                self.root.warn(&edge, SMALL_EDGE);
                found.small.remove(&edge);
                unbind(&mut found.edge_to_faces, &edge);
                ctx.remove(wire);
                self.root.warn(wire, "FixWireframe.FixSmallEdges.MSG1");
                self.status_small_edges |= encode_status(Status::Done2);
            }
        } else {
            sfw.fix_connected(-1.)?;
            ctx.replace(wire, &sfw.wire());
        }
        Ok(())
    }

    /// Do the two edges follow each other also in the wires of the other faces?
    fn is_need_join(&self, ctx: &HReShape, faces: &[Shape], current: Option<&Shape>, edge1: &Edge, edge2: &Edge) -> Result<bool> {
        for f in faces {
            if current.is_some_and(|c| f.is_same(c)) {
                continue;
            }
            let f = ctx.apply(f);
            if f.is_null() {
                continue;
            }
            for w in TIter::new(&f, true, true) {
                if w.shape_type() != ShapeEnum::Wire {
                    continue;
                }
                let mut sfw = ShapeFixWire::new();
                sfw.load(&as_w(&w));
                sfw.fix_reorder(false)?;
                let nb = sfw.nb_edges();
                let (ind1, ind2) = (sfw.wire_data().index(edge1), sfw.wire_data().index(edge2));
                if ind1 != 0 && ind2 != 0 {
                    if !(ind1 - ind2 == 1 || (ind2 == nb && ind1 == 1)) {
                        return Ok(false);
                    }
                    break;
                }
            }
        }
        Ok(true)
    }
}

/// The part of CheckSmallEdges for one wire.
fn check_wire(mut saw: ShapeAnalysisWire, facet: Option<&Shape>, prec: f64, found: &mut SmallEdges, edge_list: &mut Vec<Shape>) -> Result<()> {
    let edges: Vec<Edge> = (1..=saw.nb_edges()).map(|i| saw.data().edge(i)).collect();
    let mut count: IndexedDataMapOfShape<i32> = IndexedDataMapOfShape::new();
    for e in &edges {
        let i = count.add(e, 0);
        *count.change_from_index(i) += 1;
    }
    for (i, e) in edges.iter().enumerate() {
        let num = i as i32 + 1;
        if count.seek(e) != Some(&1) {
            if !saw.data().is_seam(num) {
                found.multi.add(e);
            }
            continue;
        }
        if let Some(f) = facet {
            bound_list(&mut found.edge_to_faces, e).push(f.clone());
        }
        if found.small.contains(e) {
            edge_list.push(e.as_shape().clone());
        } else if saw.check_small_edge(num, prec)? {
            found.small.add(e);
            edge_list.push(e.as_shape().clone());
        }
    }
    Ok(())
}
