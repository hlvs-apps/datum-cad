// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeUpgrade_UnifySameDomain, the static functions: which surfaces are the same, pcurves on the common surface, the
//! place of the faces on a closed surface, and wires.

use std::f64::consts::PI;
use std::sync::Arc;

use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface, SurfaceAdaptor};
use occt_classify::fclass2d::FClass2d;
use occt_geom::geom2d::{Line2d, TrimmedCurve2d};
use occt_geom::{CurveType, GeomAdaptorSurface, SurfaceType, TrimmedCurve};
use occt_gp::{elclib, gp2d, Ax3, Cylinder, Dir, Dir2d, Lin2d};
use occt_intss::adaptor::topol_tool::TopolTool;
use occt_intss::intpatch::impimp::ImpImpIntersection;
use occt_shapeanalysis::prelude::*;
use occt_topo::State;

use crate::{Error, Result};

pub(super) type Lists = IndexedDataMapOfShape<Vec<Shape>>;

pub(super) fn max(a: f64, b: f64) -> f64 {
    if a < b {
        b
    } else {
        a
    }
}
pub(super) fn min(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}
pub(super) fn is_forward(e: &Shape) -> bool {
    e.orientation() == Orientation::Forward
}
/// NCollection_IndexedDataMap::FindFromKey.
pub(super) fn find<'a, V>(m: &'a IndexedDataMapOfShape<V>, k: &Shape) -> Result<&'a V> {
    m.seek(k).ok_or(Error::InvalidInput("ShapeUpgrade_UnifySameDomain: shape not in a map"))
}
/// The pcurve of an edge that must have one.
pub(super) fn need_pcurve(e: &Edge, f: &Face) -> Result<(HCurve2d, f64, f64)> {
    let (c, a, b) = pcurve(e, f);
    Ok((c.ok_or(Error::InvalidInput("ShapeUpgrade_UnifySameDomain: an edge has no pcurve"))?, a, b))
}
/// The pcurve of an edge as BRepAdaptor_Curve2d takes it. An edge whose curve cannot be laid on the plane of the face, or
/// whose range runs backwards, is an error.
fn try_adapted_pcurve(e: &Edge, f: &Face) -> Result<Option<(HCurve2d, f64, f64)>> {
    let (Some(c), a, b) = pcurve(e, f) else {
        let (s, l) = bt::surface(f);
        bt::curve_on_plane(e, s.as_ref(), &l).map_err(occt_extrema2::Error::from)?;
        return Ok(None);
    };
    if a > b + CONFUSION {
        return Err(Error::InvalidInput("Geom2dAdaptor_Curve::Load: the range runs backwards"));
    }
    Ok(Some((c, a, b)))
}
/// `try_adapted_pcurve` of an edge that must have a pcurve.
fn adapted_pcurve(e: &Edge, f: &Face) -> Result<(HCurve2d, f64, f64)> {
    try_adapted_pcurve(e, f)?.ok_or(Error::InvalidInput("ShapeUpgrade_UnifySameDomain: an edge has no pcurve"))
}
/// The X or Y of a point: 0 and 1.
pub(super) fn coord(p: &Pnt2d, i: usize) -> f64 {
    if i == 0 {
        p.x()
    } else {
        p.y()
    }
}
/// MapShapesAndUniqueAncestors of each shape, all in one map.
pub(super) fn unique_ancestors(shapes: &[Shape], ts: ShapeEnum, ta: ShapeEnum) -> Lists {
    let mut m = Lists::new();
    for s in shapes {
        top_exp::map_shapes_and_unique_ancestors(s, ts, ta, &mut m, false);
    }
    m
}

/// IsUiso: does the pcurve begin more along V than along U?
pub(super) fn is_uiso(e: &Edge, f: &Face) -> Result<bool> {
    let (c, a, _) = adapted_pcurve(e, f)?;
    let v = c.d1(a)?.d1;
    Ok(v.y().abs() > v.x().abs())
}

/// A vector divided by its length without a check, as OCCT's library does it: one without length becomes a direction
/// that is not a number, and no comparison with its angle holds.
pub(super) fn unit_or_nan(v: &Vec3) -> Vec3 {
    let mut v = *v;
    v.divide(v.magnitude());
    v
}

/// Whether two vectors differ by more than an angle; never when one has no direction.
pub(super) fn turns_more(a: &Vec3, b: &Vec3, ang_tol: f64) -> bool {
    a.angle(b).is_ok_and(|angle| angle > ang_tol)
}

/// IsLinear: the direction of a straight edge.
pub(super) fn is_linear(c: &BRepAdaptorCurve) -> Result<Option<Dir>> {
    let ty = c.get_type();
    if ty == CurveType::Line {
        return Ok(Some(*c.line()?.position().direction()));
    }
    if matches!(ty, CurveType::BezierCurve | CurveType::BSplineCurve) && c.nb_poles()? == 2 {
        let (a, b) = (c.d0(c.first_parameter())?, c.d0(c.last_parameter())?);
        return Ok(Some(Dir::from_xyz_unchecked(unit_or_nan(&Vec3::from_points(&a, &b)).xyz())));
    }
    Ok(None)
}

/// GetFaceFromSeq: the next face of a group, a neighbour of those used; over a seam only when there is no other way.
fn face_from_seq(faces: &[Shape], ref_face: &Face, map_ef: &Lists, used: &mut IndexedMapOfShape, ind: &mut usize) -> Result<Option<Face>> {
    if used.is_empty() {
        *ind = 1;
        used.add(&faces[0]);
        return Ok(Some(as_f(&faces[0])));
    }
    let mut seam: Option<Edge> = None;
    let mut target: Option<Shape> = None;
    for used_face in used.iter() {
        let other = |l: &[Shape]| -> Option<Shape> { if l.first()?.is_same(used_face) { l.last().cloned() } else { l.first().cloned() } };
        for x in Explorer::find(used_face, ShapeEnum::Edge) {
            let l = find(map_ef, &x)?;
            if l.len() < 2 {
                continue;
            }
            let Some(face) = other(l) else { continue };
            if used.contains(&face) {
                continue;
            }
            if bt::is_closed_on_face(&as_e(&x), ref_face) {
                seam = Some(as_e(&x));
                continue;
            }
            target = Some(face);
            break;
        }
        if let (None, Some(s)) = (&target, &seam) {
            target = other(find(map_ef, s)?);
        }
        if target.is_some() {
            break;
        }
    }
    let Some(target) = target else { return Ok(None) };
    used.add(&target);
    for (i, f) in faces.iter().enumerate().skip(1) {
        if f.is_same(&target) {
            *ind = i + 1;
            break;
        }
    }
    Ok(Some(as_f(&target)))
}

/// UpdateBoundaries: the range of one coordinate along a pcurve.
pub(super) fn update_boundaries(c: &HCurve2d, first: f64, last: f64, ind: usize, lo: &mut f64, hi: &mut f64) -> Result<()> {
    const NB: i32 = 4;
    let delta = (last - first) / f64::from(NB);
    for i in 0..=NB {
        let x = coord(&c.value(first + f64::from(i) * delta)?, ind);
        if x < *lo {
            *lo = x;
        }
        if x > *hi {
            *hi = x;
        }
    }
    Ok(())
}

/// TryMakeLine: the line that a spline runs along with the same parameters.
pub(super) fn try_make_line(c: &HCurve2d, first: f64, last: f64) -> Result<Option<Line2d>> {
    let (p1, p2) = (c.value(first)?, c.value(last)?);
    let v = Vec2d::from_points(&p1, &p2);
    if (v.square_magnitude() - (last - first) * (last - first)).abs() > CONFUSION {
        return Ok(None);
    }
    // A pcurve without length stays as it is; OCCT makes a line of it that has no direction.
    let Ok(dir) = Dir2d::from_vec(&v) else { return Ok(None) };
    let mut offset = Vec2d::from_dir(&dir.reversed());
    offset.multiply(first);
    let lin = Lin2d::new(p1.translated(&offset), dir);
    const NB: i32 = 10;
    let delta = (last - first) / f64::from(NB);
    for i in 1..NB {
        if lin.distance(&c.value(first + f64::from(i) * delta)?) > CONFUSION {
            return Ok(None);
        }
    }
    Ok(Some(Line2d::from_lin2d(&lin)))
}

/// RemoveEdgeFromMap
pub(super) fn remove_edge_from_map(e: &Shape, map: &mut Lists) -> bool {
    let mut removed = false;
    let (v1, v2) = top_exp::vertices(&as_e(e), false);
    for v in [v1, v2] {
        if let Some(l) = map.change_seek(&v) {
            let n = l.len();
            l.retain(|x| !x.is_same(e));
            removed |= l.len() != n;
        }
    }
    removed
}

/// ComputeMinEdgeSize: the shortest way from end to end in the parameters.
pub(super) fn min_edge_size(edges: &[Shape], ref_face: &Face, edges_map: &mut MapOfShape) -> Result<f64> {
    let mut size = precision::REAL_LAST;
    for x in edges {
        let e = as_e(x);
        edges_map.add(x);
        let (v1, v2) = top_exp::vertices(&e, false);
        let Some((c, a, b)) = try_adapted_pcurve(&e, ref_face)? else { continue };
        let first = c.value(a)?;
        let to = if v1.is_same(&v2) && !bt::degenerated(&e) { c.value((a + b) / 2.)? } else { c.value(b)? };
        size = min(size, first.square_distance(&to));
    }
    Ok(size.sqrt())
}

/// Where the faces lie along a closed direction.
pub(super) struct CoordBounds {
    pub min: f64,
    pub max: f64,
    pub intervals: usize,
    /// The face that reaches furthest, from 1.
    pub face_max: usize,
}

/// FindCoordBounds
pub(super) fn find_coord_bounds(
    faces: &[Shape],
    ref_face: &Face,
    map_ef: &Lists,
    edges_map: &MapOfShape,
    ind: usize,
    period: f64,
) -> Result<Option<CoordBounds>> {
    let mut pairs: Vec<(f64, f64)> = Vec::new();
    let mut simple_max = precision::REAL_FIRST;
    let mut face_max = 0;
    let mut used = IndexedMapOfShape::new();
    for _ in faces {
        let mut i = 0;
        let Some(face) = face_from_seq(faces, ref_face, map_ef, &mut used, &mut i)? else { continue };
        let (mut lo, mut hi) = (precision::REAL_LAST, precision::REAL_FIRST);
        for e in Explorer::find(&face, ShapeEnum::Edge).filter(|e| edges_map.contains(e)) {
            let (Some(c), a, b) = pcurve(&as_e(&e), ref_face) else { return Ok(None) };
            update_boundaries(&c, a, b, ind, &mut lo, &mut hi)?;
        }
        if precision::is_infinite(lo) || precision::is_infinite(hi) {
            continue;
        }
        if hi > simple_max {
            simple_max = hi;
            face_max = i;
        }
        let mut inside = false;
        for p in &mut pairs {
            let lo_in = lo >= p.0 && lo <= p.1;
            let hi_in = hi >= p.0 && hi <= p.1;
            if !(lo_in && hi_in) {
                if lo < p.0 && hi_in {
                    p.0 = lo;
                } else if lo < p.0 && hi > p.1 {
                    *p = (lo, hi);
                } else if lo_in && hi > p.1 {
                    p.1 = hi;
                } else {
                    continue;
                }
            }
            inside = true;
            break;
        }
        if !inside {
            if pairs.first().is_some_and(|p| hi < p.0) {
                pairs.insert(0, (lo, hi));
            } else {
                pairs.push((lo, hi));
            }
        }
    }
    let Some(first) = pairs.first() else { return Ok(None) };
    Ok(Some(CoordBounds { min: if pairs.len() == 2 { pairs[1].0 - period } else { first.0 }, max: first.1, intervals: pairs.len(), face_max }))
}

fn trimmed2d(c: &HCurve2d, a: f64, b: f64) -> Result<HCurve2d> {
    Ok(Arc::new(Curve2d::Trimmed(TrimmedCurve2d::new(c.clone(), a, b, true, true)?)))
}
pub(super) fn trimmed_pcurve(e: &Edge, f: &Face) -> Result<Option<(HCurve2d, f64, f64)>> {
    let (Some(c), a, b) = pcurve(e, f) else { return Ok(None) };
    Ok(Some((trimmed2d(&c, a, b)?, a, b)))
}

/// Puts pcurves on a face, a single one if both are the same.
pub(super) fn put_pcurves(e: &Shape, [a, b]: [HCurve2d; 2], face: &Face) -> Result<()> {
    let e = as_e(&e.oriented(Orientation::Forward));
    if Arc::ptr_eq(&a, &b) {
        Ok(Builder.update_edge_pcurve_face(&e, Some(a), face, 0.)?)
    } else {
        Ok(Builder.update_edge_pcurves_face(&e, Some(a), Some(b), face, 0.)?)
    }
}

/// Where an edge lies in one of the faces, oriented as in the common face.
struct Place {
    face: usize,
    edge: Edge,
}

/// Which of the faces have to be moved on a closed surface, by how many periods, so that neighbours lie beside each other.
/// Where the faces go all the way round, there are edges left whose two faces lie apart: the seam.
pub(super) struct Shifts {
    places: IndexedDataMapOfShape<Vec<Place>>,
    periods: [f64; 2],
    of_face: Vec<[i32; 2]>,
    /// Along which direction the faces go round.
    pub round: [bool; 2],
}

impl Shifts {
    pub fn new(faces: &[Shape], ref_face: &Face, periods: [f64; 2]) -> Result<Shifts> {
        let common = as_f(&ref_face.oriented(Orientation::Forward));
        let mut places: IndexedDataMapOfShape<Vec<Place>> = IndexedDataMapOfShape::new();
        for (face, f) in faces.iter().enumerate() {
            for x in Explorer::find(f, ShapeEnum::Edge) {
                let edge = as_e(&if ref_face.orientation() == Orientation::Reversed { x.reversed() } else { x });
                let i = places.add(&edge, Vec::new());
                places.change_from_index(i).push(Place { face, edge });
            }
        }
        // From one face to the next over an edge: by how many periods its two pcurves lie apart.
        let mut ways: Vec<Vec<(usize, [i32; 2])>> = faces.iter().map(|_| Vec::new()).collect();
        let mut round = [false; 2];
        if periods != [0.; 2] {
            for (e, l) in places.iter() {
                let [p, q] = &l[..] else { continue };
                if bt::degenerated(&as_e(e)) {
                    continue;
                }
                let (Some(c), a, b) = pcurve(&p.edge, &common) else { continue };
                let Some(d) = pcurve(&q.edge, &common).0 else { continue };
                let (u, v) = (c.value((a + b) / 2.)?, d.value((a + b) / 2.)?);
                let apart = [0, 1].map(|i| if periods[i] == 0. { 0 } else { ((coord(&u, i) - coord(&v, i)) / periods[i]).round() as i32 });
                if p.face == q.face {
                    round = [0, 1].map(|i| round[i] || apart[i] != 0);
                } else {
                    ways[p.face].push((q.face, apart));
                    ways[q.face].push((p.face, apart.map(|x| -x)));
                }
            }
        }
        let mut of_face: Vec<Option<[i32; 2]>> = vec![None; faces.len()];
        for start in 0..faces.len() {
            // As far as the faces lie beside each other already, they stay so.
            let mut beside = vec![(start, [0; 2])];
            let mut apart = std::collections::VecDeque::new();
            while let Some((f, at)) = beside.pop().or_else(|| apart.pop_front()) {
                occt_parallel::tick();
                if of_face[f].is_some() {
                    continue;
                }
                of_face[f] = Some(at);
                for &(g, way) in &ways[f] {
                    if way == [0; 2] {
                        beside.push((g, at));
                    } else {
                        apart.push_back((g, [at[0] + way[0], at[1] + way[1]]));
                    }
                }
            }
        }
        let of_face: Vec<[i32; 2]> = of_face.into_iter().map(Option::unwrap_or_default).collect();
        for (f, l) in ways.iter().enumerate() {
            for (g, way) in l {
                round = [0, 1].map(|i| round[i] || of_face[*g][i] != of_face[f][i] + way[i]);
            }
        }
        Ok(Shifts { places, periods, of_face, round })
    }

    /// Whether faces have to be moved along a direction.
    pub fn moves(&self, ind: usize) -> bool {
        self.of_face.iter().any(|x| x[ind] != self.of_face[0][ind])
    }
    pub fn edges(&self) -> &[Shape] {
        self.places.keys()
    }
    /// Moves everything so that a face stays where it is.
    pub fn keep_in_place(&mut self, face: usize, ind: usize) {
        let by = self.of_face[face][ind];
        self.of_face.iter_mut().for_each(|x| x[ind] -= by);
    }

    /// The pcurves of an edge in its place, as the common face has it forward and reversed.
    pub fn pcurves(&self, e: &Shape, ref_face: &Face, moved: [bool; 2]) -> Result<Option<[HCurve2d; 2]>> {
        let common = as_f(&ref_face.oriented(Orientation::Forward));
        let mut new: [Option<HCurve2d>; 2] = [None, None];
        for p in find(&self.places, e)? {
            let Some((mut c, _, _)) = trimmed_pcurve(&p.edge, &common)? else { return Ok(None) };
            let by = [0, 1].map(|i| if moved[i] { f64::from(self.of_face[p.face][i]) * self.periods[i] } else { 0. });
            if by != [0.; 2] {
                let mut n = (*c).clone();
                n.translate(&Vec2d::new(by[0], by[1]))?;
                c = Arc::new(n);
            }
            new[usize::from(!is_forward(&p.edge))] = Some(c);
        }
        Ok(match new {
            [Some(a), Some(b)] => {
                let t = (a.first_parameter() + a.last_parameter()) / 2.;
                let (u, v) = (a.value(t)?, b.value(t)?);
                let apart = (0..2).any(|i| self.periods[i] != 0. && (coord(&u, i) - coord(&v, i)).abs() > self.periods[i] / 2.);
                Some(if apart { [a, b] } else { [a.clone(), a] })
            }
            [Some(a), None] | [None, Some(a)] => Some([a.clone(), a]),
            [None, None] => None,
        })
    }
}

/// The repair of a face lays each wire for itself into the middle of a closed surface. Holes of an outline that begins
/// elsewhere are then a period beside it, and are brought back.
pub(super) fn lay_holes_into_outline(face: &Face) -> Result<()> {
    let Some(surf) = surface_of(face).map(clear_rts) else { return Ok(()) };
    let periods = [if surf.is_u_periodic() { surf.u_period()? } else { 0. }, if surf.is_v_periodic() { surf.v_period()? } else { 0. }];
    let wires: Vec<Wire> = TIter::of(face).filter(|w| w.shape_type() == ShapeEnum::Wire).map(|w| as_w(&w)).collect();
    if periods == [0.; 2] || wires.len() < 2 {
        return Ok(());
    }
    let mut boxes = Vec::with_capacity(wires.len());
    for w in &wires {
        let (u1, u2, v1, v2) = occt_brepbuilder::tools::uv_bounds_wire(face, w)?;
        boxes.push([(u1, u2), (v1, v2)]);
    }
    let size = |b: &[(f64, f64); 2]| (b[0].1 - b[0].0) * (b[1].1 - b[1].0);
    let Some(outline) = boxes.iter().copied().max_by(|a, b| size(a).total_cmp(&size(b))) else { return Ok(()) };
    for (w, b) in wires.iter().zip(&boxes) {
        let by = [0, 1].map(|i| {
            let ((lo, hi), (a, b), period) = (outline[i], b[i], periods[i]);
            let within = |by: f64| a + by >= lo - P_CONFUSION && b + by <= hi + P_CONFUSION;
            let by = if period == 0. { 0. } else { -period * (((a + b) / 2. - lo) / period).floor() };
            if !within(0.) && within(by) { by } else { 0. }
        });
        if by == [0.; 2] || Explorer::find(w, ShapeEnum::Edge).any(|e| bt::is_closed_on_face(&as_e(&e), face)) {
            continue;
        }
        let mut seen = MapOfShape::new();
        for e in Explorer::find(w, ShapeEnum::Edge).filter(|e| seen.add(e)) {
            let (Some(c), a, b) = pcurve(&as_e(&e), face) else { continue };
            let mut n = (*c).clone();
            n.translate(&Vec2d::new(by[0], by[1]))?;
            Builder.update_edge_pcurve_face(&as_e(&e), Some(Arc::new(n)), face, 0.)?;
            Builder.range_face(&as_e(&e), face, a, b)?;
        }
    }
    Ok(())
}

/// InsertWiresIntoFaces: puts each wire into the face it lies in.
pub(super) fn insert_wires_into_faces(wires: &[Shape], faces: &[Shape], ref_face: &Face) -> Result<()> {
    for w in wires {
        let Some(e) = first_child(w) else { continue };
        let (c, a, b) = adapted_pcurve(&as_e(&e), ref_face)?;
        let p = c.value((a + b) / 2.)?;
        for f in faces {
            if FClass2d::new(&as_f(f), CONFUSION)?.perform(&p, true)? == State::In {
                Builder.add(&f.oriented(Orientation::Forward), w)?;
                break;
            }
        }
    }
    Ok(())
}

/// ReconstructMissedSeam: looks among the removed edges for a seam that leads on from a point; also its other end.
pub(super) fn reconstruct_missed_seam(
    removed: &[Shape],
    ref_face: &Face,
    cur_edge: &Edge,
    cur_vertex: &Vertex,
    cur_point: &Pnt2d,
    (uperiod, vperiod): (f64, f64),
) -> Result<Option<(Edge, Pnt2d)>> {
    let begin_of = |e: &Edge| -> Result<Pnt2d> {
        let (c, a, b) = need_pcurve(e, ref_face)?;
        Ok(c.value(if is_forward(e) { a } else { b })?)
    };
    // One that begins at the point as it is.
    let near = |(du, dv): (f64, f64)| (uperiod == 0. || du < uperiod / 2.) && (vperiod == 0. || dv < vperiod / 2.);
    let diff = |p: Pnt2d| ((p.x() - cur_point.x()).abs(), (p.y() - cur_point.y()).abs());
    for x in removed.iter().filter(|x| !x.is_same(cur_edge) && bt::is_closed_on_face(&as_e(x), ref_face)) {
        for e in [as_e(x), as_e(&x.reversed())] {
            if top_exp::first_vertex(&e, true).is_same(cur_vertex) && near(diff(begin_of(&e)?)) {
                let (c, a, b) = need_pcurve(&e, ref_face)?;
                let next = c.value(if is_forward(&e) { b } else { a })?;
                return Ok(Some((e, next)));
            }
        }
    }
    for x in removed {
        let mut e = as_e(x);
        if e.is_same(cur_edge) || pcurve(&e, ref_face).0.is_none() {
            continue;
        }
        let (first, last) = top_exp::vertices(&e, true);
        if !(first.is_same(cur_vertex) || last.is_same(cur_vertex)) || !bt::is_closed_on_face(&e, ref_face) {
            continue;
        }
        let (mut du, mut dv) = diff(begin_of(&e)?);
        if (uperiod != 0. && du > uperiod / 2.) || (vperiod != 0. && dv > vperiod / 2.) {
            if last.is_same(cur_vertex) || (uperiod != 0. && vperiod != 0.) {
                e.reverse();
            } else {
                // Its two pcurves change places.
                let fwd = as_e(&e.oriented(Orientation::Forward));
                let c1 = need_pcurve(&fwd, ref_face)?.0;
                let c2 = need_pcurve(&as_e(&fwd.reversed()), ref_face)?.0;
                Builder.update_edge_pcurves_face(&fwd, Some(c2), Some(c1), ref_face, bt::tolerance_edge(&fwd))?;
            }
            (du, dv) = diff(begin_of(&e)?);
        }
        if near((du, dv)) && top_exp::first_vertex(&e, true).is_same(cur_vertex) {
            let (c, a, b) = need_pcurve(&e, ref_face)?;
            let next = c.value(if is_forward(&e) { b } else { a })?;
            return Ok(Some((e, next)));
        }
    }
    Ok(None)
}

/// SameSurf: equal bounds, and equal points at four places.
fn same_surf(s1: &Surface, s2: &Surface) -> Result<bool> {
    const COEFS: [f64; 2] = [0.3399811, 0.7745966];
    let (mut uf1, mut ul1, mut vf1, mut vl1) = s1.bounds();
    let (uf2, ul2, vf2, vl2) = s2.bounds();
    let tol = P_CONFUSION;
    let below = precision::is_negative_infinite;
    let above = precision::is_positive_infinite;
    let same_end = |a: f64, b: f64, inf: fn(f64) -> bool| if inf(a) { inf(b) } else { !inf(b) && !((a - b).abs() > tol) };
    if !same_end(uf1, uf2, below) || !same_end(vf1, vf2, below) || !same_end(ul1, ul2, above) || !same_end(vl1, vl2, above) {
        return Ok(false);
    }
    if below(uf1) {
        uf1 = min(-1., ul1 - 1.);
    }
    if below(vf1) {
        vf1 = min(-1., vl1 - 1.);
    }
    if above(ul1) {
        ul1 = max(1., uf1 + 1.);
    }
    if above(vl1) {
        vl1 = max(1., vf1 + 1.);
    }
    let (du, dv) = (ul1 - uf1, vl1 - vf1);
    for cu in COEFS {
        let u = uf1 + cu * du;
        for cv in COEFS {
            let v = vf1 + cv * dv;
            if !s1.value(u, v)?.is_equal(&s2.value(u, v)?, tol) {
                return Ok(false);
            }
        }
    }
    Ok(true)
}

/// Geom_ElementarySurface::Position.
fn elementary_position(s: &Surface) -> Option<Ax3> {
    Some(match s {
        Surface::Plane(x) => *x.position(),
        Surface::Cylinder(x) => *x.position(),
        Surface::Cone(x) => *x.position(),
        Surface::Sphere(x) => *x.position(),
        Surface::Torus(x) => *x.position(),
        _ => return None,
    })
}

/// ClearRts: the surface under a trimmed one.
pub(super) fn clear_rts(s: HSurface) -> HSurface {
    match &*s {
        Surface::RectangularTrimmed(t) => t.basis_surface().clone(),
        _ => s,
    }
}
fn base_surface(f: &Face) -> Result<HSurface> {
    Ok(clear_rts(surface_of(f).ok_or(Error::InvalidInput("ShapeUpgrade_UnifySameDomain: a face without surface"))?))
}

/// How the parameters of one elementary surface become those of an equal one.
#[derive(Default)]
struct UvChange {
    translation: f64,
    angle: f64,
    x_reverse: bool,
    y_reverse: bool,
    to_rotate: bool,
    to_translate: bool,
}

impl UvChange {
    /// `None` when no such change leads from one surface to the other: two equal balls whose axes point elsewhere.
    fn between(surf: &Surface, ax: &Ax3, surf_ref: &Surface, ax_ref: &Ax3) -> Result<Option<UvChange>> {
        let mut c = UvChange::default();
        let par = elclib::line_parameter(ax.axis(), ax_ref.location());
        if par.abs() > P_CONFUSION {
            c.translation = -par;
        }
        let cross_ref = ax_ref.x_direction().crossed(ax_ref.y_direction())?;
        let cross = ax.x_direction().crossed(ax.y_direction())?;
        c.x_reverse = cross_ref.dot(&cross) < 0.;
        c.y_reverse = ax.direction().dot(ax_ref.direction()) < 0.;
        let (x, x_ref) = (ax.x_direction(), ax_ref.x_direction());
        // Seen from the reference surface, also when the other one is mirrored or turned round.
        let mut dir = *ax_ref.direction();
        if !ax_ref.direct() {
            dir.reverse();
        }
        c.angle = x_ref.angle_with_ref(x, &dir);
        if (c.x_reverse || c.y_reverse) && PI + c.angle < precision::angular() {
            // Half a turn is the same to both sides.
            c.angle = x_ref.angle(x);
        }
        match (surf, surf_ref) {
            (Surface::Sphere(_), Surface::Sphere(_)) if !ax.direction().is_parallel(ax_ref.direction(), precision::angular()) => return Ok(None),
            (Surface::Cone(s), Surface::Cone(r)) => {
                // V runs along the slant. Behind the tip the same angle lies on the other side.
                c.translation /= s.semi_angle().cos();
                let same_side = (s.semi_angle() < 0.) == (r.semi_angle() < 0.);
                if same_side == c.y_reverse {
                    c.angle += if c.angle > 0. { -PI } else { PI };
                }
            }
            _ => {}
        }
        c.to_rotate = c.angle.abs() > P_CONFUSION;
        c.to_translate = c.translation.abs() > P_CONFUSION;
        Ok(Some(c))
    }
    fn is_change(&self) -> bool {
        self.to_translate || self.to_rotate || self.x_reverse || self.y_reverse
    }
    fn apply(&self, c: &mut Curve2d) -> Result<()> {
        if self.to_translate {
            c.translate(&Vec2d::new(0., self.translation))?;
        }
        if self.y_reverse {
            c.mirror_ax2d(&gp2d::OX2D)?;
        }
        if self.x_reverse {
            c.mirror_ax2d(&gp2d::OY2D)?;
            c.translate(&Vec2d::new(2. * PI, 0.))?;
        }
        if self.to_rotate {
            c.translate(&Vec2d::new(self.angle, 0.))?;
        }
        Ok(())
    }
}

/// The pcurves that edges had on the common surface before they got others there for a while.
#[derive(Default)]
pub(super) struct Temporary {
    edges: MapOfShape,
    before: Vec<(Edge, Option<[HCurve2d; 2]>)>,
}

impl Temporary {
    /// To be called before an edge gets a pcurve on the common face.
    fn note(&mut self, e: &Edge, ref_face: &Face) {
        if self.edges.add(e) {
            let e = as_e(&e.oriented(Orientation::Forward));
            let old = pcurve(&e, ref_face).0.zip(pcurve(&as_e(&e.reversed()), ref_face).0);
            self.before.push((e, old.map(|(a, b)| [a, b])));
        }
    }
    /// The edges get back what they had on the common surface, except those that are still needed there.
    pub fn take_back(&self, ref_face: &Face, needed: Option<&MapOfShape>) -> Result<()> {
        for (e, old) in self.before.iter().filter(|(e, _)| !needed.is_some_and(|m| m.contains(e))) {
            Builder.update_edge_pcurve_face(e, None, ref_face, 0.)?;
            if let Some(c) = old {
                put_pcurves(e, c.clone(), ref_face)?;
            }
        }
        Ok(())
    }
}

/// TransformPCurves: gives the edges of a face pcurves on the common face. `turned`: the face is oriented against it.
fn transform_pcurves(ref_face: &Face, face: &Face, turned: bool, temporary: &mut Temporary) -> Result<()> {
    let b = Builder;
    let ref_surf = base_surface(ref_face)?;
    let surf = base_surface(face)?;
    let change = match (elementary_position(&surf), elementary_position(&ref_surf)) {
        (Some(ax), Some(ax_ref)) => UvChange::between(&surf, &ax, &ref_surf, &ax_ref)?,
        _ if same_surf(&ref_surf, &surf)? => Some(UvChange::default()),
        _ => None,
    };
    let to_project = change.is_none();
    let change = change.unwrap_or_default();
    let mut seen = MapOfShape::new();
    for x in Explorer::find(face, ShapeEnum::Edge) {
        let mut e = as_e(&x);
        if (bt::degenerated(&e) && change.is_change()) || (to_project && bt::is_closed_on_face(&e, face)) || !seen.add(&e) {
            continue;
        }
        let forward = is_forward(&e) != turned;
        // On the common face already?
        let on_ref = pcurve(&e, ref_face).0;
        if let Some(c) = &on_ref {
            e.reverse();
            if !pcurve(&e, ref_face).0.is_some_and(|c2| Arc::ptr_eq(&c2, c)) {
                continue;
            }
        }
        e.set_orientation(Orientation::Forward);
        let (Some(c1), _, _) = pcurve(&e, face) else { continue };
        let (Some(c2), mut fpar, mut lpar) = pcurve(&as_e(&e.reversed()), face) else { continue };
        let old = if Arc::ptr_eq(&c1, &c2) { vec![c1] } else { vec![c1, c2] };
        let mut new: Vec<HCurve2d> = Vec::with_capacity(2);
        for c in &old {
            let mut n = if to_project {
                let (Some(c3d), a, l) = curve3d(&e) else {
                    return Err(Error::InvalidInput("ShapeUpgrade_UnifySameDomain: an edge has no curve"));
                };
                (fpar, lpar) = (a, l);
                let c3d: HCurve = Arc::new(Curve::Trimmed(TrimmedCurve::new(c3d, a, l, true, true)?));
                let c = occt_projapprox::geom_proj_lib::curve2d(&c3d, &ref_surf)?;
                (*c.ok_or(Error::Construction("GeomProjLib::Curve2d"))?).clone()
            } else {
                (**c).clone()
            };
            change.apply(&mut n)?;
            new.push(Arc::new(n));
        }
        if let [c1, c2] = &new[..] {
            let (c1, c2) = if turned { (c2, c1) } else { (c1, c2) };
            temporary.note(&e, ref_face);
            b.update_edge_pcurves_face(&e, Some(c1.clone()), Some(c2.clone()), ref_face, 0.)?;
        } else {
            let c = new.remove(0);
            match &on_ref {
                Some(old) if ref_surf.is_u_closed() || ref_surf.is_v_closed() => {
                    // The edge may lie on the other side of the seam too: then it is one.
                    let (umin, umax, vmin, vmax) = ref_surf.bounds();
                    let uperiod = if ref_surf.is_u_closed() { umax - umin } else { 0. };
                    let vperiod = if ref_surf.is_v_closed() { vmax - vmin } else { 0. };
                    let (p1, p2) = (old.value(fpar)?, c.value(fpar)?);
                    if (uperiod != 0. && (p1.x() - p2.x()).abs() > uperiod / 2.) || (vperiod != 0. && (p1.y() - p2.y()).abs() > vperiod / 2.) {
                        temporary.note(&e, ref_face);
                        b.update_edge_pcurve_face(&e, None, ref_face, 0.)?;
                        let (c1, c2) = if forward { (c, old.clone()) } else { (old.clone(), c) };
                        b.update_edge_pcurves_face(&e, Some(c1), Some(c2), ref_face, 0.)?;
                    }
                }
                _ => {
                    temporary.note(&e, ref_face);
                    b.update_edge_pcurve_face(&e, Some(c), ref_face, 0.)?;
                }
            }
        }
        b.range(&e, fpar, lpar, false)?;
    }
    Ok(())
}

/// AddPCurves: pcurves on the common face for all edges of the faces. Planes need none.
pub(super) fn add_pcurves(faces: &[Shape], ref_face: &Face, g_edge_faces: &Lists, temporary: &mut Temporary) -> Result<()> {
    if BRepAdaptorSurface::new(ref_face, false)?.get_type() == SurfaceType::Plane {
        return Ok(());
    }
    // Edges may still have pcurves there from a time when the same faces were joined before. Only those of faces that lie
    // on the common surface itself count.
    let common = as_f(&ref_face.oriented(Orientation::Forward));
    let (surf, loc) = bt::surface(&common);
    let is_common = |f: &Shape| matches!((bt::surface(&as_f(f)), &surf), ((Some(s), l), Some(t)) if Arc::ptr_eq(&s, t) && l == loc);
    for x in faces.iter().flat_map(|f| Explorer::find(f, ShapeEnum::Edge)) {
        let e = as_e(&x);
        if pcurve(&e, &common).0.is_some() && !find(g_edge_faces, &e)?.iter().any(is_common) {
            temporary.note(&e, &common);
            Builder.update_edge_pcurve_face(&e, None, &common, 0.)?;
        }
    }
    for f in faces.iter().filter(|f| !f.is_same(ref_face)) {
        transform_pcurves(&common, &as_f(&f.oriented(Orientation::Forward)), f.orientation() != ref_face.orientation(), temporary)?;
    }
    Ok(())
}

/// AddOrdinaryEdges: the edges of a shape join the others; an edge that is there already goes with its twin. The result
/// is where the first one went.
pub(super) fn add_ordinary_edges(edges: &mut Vec<Shape>, shape: &Shape, removed: &mut Vec<Shape>) -> Option<usize> {
    let mut new_edges = IndexedMapOfShape::new();
    for e in Explorer::find(shape, ShapeEnum::Edge) {
        if new_edges.remove_key(&e) {
            removed.push(e);
        } else {
            new_edges.add(&e);
        }
    }
    let mut dropped = None;
    let mut i = 0;
    while i < edges.len() {
        occt_parallel::tick();
        if new_edges.remove_key(&edges[i]) {
            removed.push(edges.remove(i));
            dropped.get_or_insert(i);
        } else {
            i += 1;
        }
    }
    edges.extend(new_edges.iter().cloned());
    dropped
}

/// getCylinder: the cylinder of a cylindrical surface, also of a line turned or a circle drawn along its axis.
fn cylinder_of(s: &Surface) -> Result<Option<Cylinder>> {
    fn basis(c: &Curve) -> &Curve {
        match c {
            Curve::Trimmed(t) => basis(t.basis_curve()),
            _ => c,
        }
    }
    Ok(match s {
        Surface::Cylinder(c) => Some(c.cylinder()),
        Surface::Revolution(r) => match basis(r.basis_curve()) {
            Curve::Line(l) if l.position().direction().is_parallel(r.direction(), precision::angular()) => {
                let loc = *r.location();
                Some(Cylinder::new(Ax3::from_pnt_dir(loc, *r.direction()), l.lin().distance(&loc))?)
            }
            _ => None,
        },
        Surface::LinearExtrusion(e) => match basis(e.basis_curve()) {
            Curve::Circle(c) if c.circ().axis().direction().is_parallel(e.direction(), precision::angular()) => {
                Some(Cylinder::new(Ax3::from_pnt_dir(*c.circ().location(), *e.direction()), c.circ().radius())?)
            }
            _ => None,
        },
        _ => None,
    })
}

/// GetNormalToSurface: the normal of the face at a parameter of the edge.
pub(super) fn normal_to_surface(face: &Face, edge: &Edge, p: f64) -> Result<Option<Dir>> {
    let c = if bt::is_closed_on_face(edge, face) {
        let f = as_f(&face.oriented(Orientation::Forward));
        let e = Explorer::find(&f, ShapeEnum::Edge).find(|e| e.is_same(edge));
        let Some(e) = e else { return Ok(None) };
        pcurve(&as_e(&e), &f).0
    } else {
        pcurve(edge, face).0
    };
    let Some(c) = c else { return Ok(None) };
    let uv = c.value(p)?;
    let (Some(s), loc) = bt::surface(face) else { return Ok(None) };
    let d = s.d1(uv.x(), uv.y())?;
    let mut n = d.d1u.crossed(&d.d1v);
    if n.magnitude() < CONFUSION {
        return Ok(None);
    }
    if face.orientation() == Orientation::Reversed {
        n.reverse();
    }
    n.transform(loc.transformation());
    Ok(Some(Dir::from_vec(n)?))
}

/// IsSameDomain: do two faces lie on one surface? Faces that are plane within the tolerance are noted with their plane.
pub(super) fn is_same_domain(face: &Face, checked: &Face, lin_tol: f64, ang_tol: f64, planes: &mut IndexedDataMapOfShape<HSurface>) -> Result<bool> {
    let ((s1, l1), (s2, l2)) = (bt::surface(face), bt::surface(checked));
    if let (Some(a), Some(b)) = (&s1, &s2) {
        if Arc::ptr_eq(a, b) && l1 == l2 {
            return Ok(true);
        }
    }
    let (s1, s2) = (base_surface(face)?, base_surface(checked)?);
    let planar = |s: &HSurface| occt_geomfill::geomlib::planar_surface(s, lin_tol);
    if let Some(p1) = planar(&s1)? {
        if let Some(p2) = planar(&s2)? {
            if p1.position().direction().is_parallel(p2.position().direction(), ang_tol) && p1.distance_pln(&p2) < lin_tol {
                let plane = match (planes.seek(face), planes.seek(checked)) {
                    (Some(p), _) | (None, Some(p)) => p.clone(),
                    _ => Arc::new(Surface::Plane(occt_geom::Plane::from_pln(&p1))),
                };
                bind(planes, face, plane.clone());
                bind(planes, checked, plane);
                return Ok(true);
            }
        }
    }
    if elementary_position(&s1).is_some() && elementary_position(&s2).is_some() {
        let same = || -> Result<bool> {
            let a1 = SurfaceAdaptor::Geom(GeomAdaptorSurface::new(&s1)?);
            let a2 = SurfaceAdaptor::Geom(GeomAdaptorSurface::new(&s2)?);
            let (mut t1, mut t2) = (TopolTool::without_face(&a1), TopolTool::without_face(&a2));
            let i = ImpImpIntersection::with(&a1, &mut t1, &a2, &mut t2, lin_tol, lin_tol, false)?;
            Ok(i.is_done() && !i.is_empty()? && i.tangent_faces()?)
        };
        // What the intersection cannot do counts as different, as the C++ catches the exception.
        return Ok(same().unwrap_or(false));
    }
    if let (Some(c1), Some(c2)) = (cylinder_of(&s1)?, cylinder_of(&s2)?) {
        if (c1.radius() - c2.radius()).abs() < lin_tol {
            let (d1, d2) = (c1.position().direction(), c2.position().direction());
            if d1.is_parallel(d2, precision::angular()) {
                let v = Vec3::from_points(c1.location(), c2.location());
                if v.square_magnitude() < lin_tol * lin_tol || v.is_parallel(&Vec3::from_dir(d1), precision::angular())? {
                    return Ok(true);
                }
            }
        }
    }
    Ok(false)
}

/// isSameSets
pub(super) fn is_same_sets(a: Option<&MapOfShape>, b: Option<&MapOfShape>) -> bool {
    match (a, b) {
        (None, None) => true,
        (Some(a), Some(b)) => a.extent() == b.extent() && a.iter().all(|x| b.contains(x)),
        _ => false,
    }
}

/// The direction of a pcurve at the begin or the end of its edge, as the edge runs; not a number where it stands still.
pub(super) fn direction_at(e: &Edge, f: &Face, at_end: bool) -> Result<Option<(Pnt2d, Vec2d)>> {
    let (Some(c), a, b) = pcurve(e, f) else { return Ok(None) };
    let mut d = c.d1(if is_forward(e) == at_end { b } else { a })?;
    d.d1.divide(d.d1.magnitude());
    if e.orientation() == Orientation::Reversed {
        d.d1.reverse();
    }
    Ok(Some((d.p, d.d1)))
}

/// SplitWire: cuts a wire at the vertices that it passes more than once.
pub(super) fn split_wire(wire: &Shape, face: &Face, vmap: &IndexedMapOfShape, out: &mut Vec<Shape>) -> Result<()> {
    let mut ve_map = Lists::new();
    let mut seen = MapOfShape::new();
    for e in TIter::new(wire, true, true) {
        if seen.add(&e) && matches!(e.orientation(), Orientation::Forward | Orientation::Reversed) {
            bound_list(&mut ve_map, &top_exp::first_vertex(&as_e(&e), true)).push(e);
        }
    }
    for origin in vmap.iter() {
        loop {
            occt_parallel::tick();
            let Some(branches) = ve_map.change_seek(origin) else {
                return Err(Error::InvalidInput("ShapeUpgrade_UnifySameDomain: SplitWire"));
            };
            if branches.is_empty() {
                break;
            }
            let mut cur = as_e(&branches.remove(0));
            let new_wire = Builder.make_wire();
            loop {
                occt_parallel::tick();
                Builder.add(&new_wire, &cur)?;
                let v = top_exp::last_vertex(&cur, true);
                if v.is_same(origin) {
                    break;
                }
                let Some(list) = ve_map.change_seek(&v) else { break };
                if list.is_empty() {
                    break;
                }
                // Where several edges go on, the one furthest to the right.
                let mut next = 0;
                if list.len() > 1 {
                    if let Some((_, dir)) = direction_at(&cur, face, true)? {
                        let mut min_angle = precision::REAL_LAST;
                        for (i, e) in list.iter().enumerate() {
                            let Some((_, d)) = direction_at(&as_e(e), face, false)? else { continue };
                            let angle = dir.angle(&d)?;
                            if angle < min_angle {
                                min_angle = angle;
                                next = i;
                            }
                        }
                    }
                }
                cur = as_e(&list.remove(next));
            }
            out.push(new_wire.as_shape().clone());
        }
    }
    Ok(())
}
