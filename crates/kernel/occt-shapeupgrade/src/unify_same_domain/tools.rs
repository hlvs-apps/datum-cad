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

/// A map from shapes with their orientation to pcurves: NCollection_DataMap with the hasher of TopoDS_Shape.
#[derive(Default)]
pub(super) struct PCurveMap {
    map: IndexedDataMapOfShape<Vec<(Orientation, HCurve2d)>>,
    extent: usize,
}

impl PCurveMap {
    pub fn bind(&mut self, k: &Shape, c: HCurve2d) {
        let i = self.map.add(k, Vec::new());
        let l = self.map.change_from_index(i);
        match l.iter_mut().find(|x| x.0 == k.orientation()) {
            Some(x) => x.1 = c,
            None => {
                l.push((k.orientation(), c));
                self.extent += 1;
            }
        }
    }
    pub fn get(&self, k: &Shape) -> Result<&HCurve2d> {
        let l = find(&self.map, k)?;
        let x = l.iter().find(|x| x.0 == k.orientation());
        Ok(&x.ok_or(Error::InvalidInput("ShapeUpgrade_UnifySameDomain: no new pcurve"))?.1)
    }
    pub fn extent(&self) -> usize {
        self.extent
    }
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

/// getCurveParams: begin and end of an edge on the face, as the edge runs.
fn curve_ends(e: &Edge, f: &Face) -> Result<(Pnt2d, Pnt2d)> {
    let (c, a, b) = adapted_pcurve(e, f)?;
    let (a, b) = if is_forward(e) { (a, b) } else { (b, a) };
    Ok((c.value(a)?, c.value(b)?))
}

fn trimmed2d(c: &HCurve2d, a: f64, b: f64) -> Result<HCurve2d> {
    Ok(Arc::new(Curve2d::Trimmed(TrimmedCurve2d::new(c.clone(), a, b, true, true)?)))
}
pub(super) fn trimmed_pcurve(e: &Edge, f: &Face) -> Result<Option<(HCurve2d, f64, f64)>> {
    let (Some(c), a, b) = pcurve(e, f) else { return Ok(None) };
    Ok(Some((trimmed2d(&c, a, b)?, a, b)))
}

/// RelocatePCurvesToNewUorigin: moves the pcurves of edges that hang together with the first face by a period, so that
/// they lie beside each other. `false` when an edge has no pcurve.
#[allow(clippy::too_many_arguments)]
pub(super) fn relocate_pcurves(
    edges: &[Shape],
    first_face: &Shape,
    ref_face: &Face,
    coord_tol: f64,
    ind: usize,
    period: f64,
    ve_map: &mut Lists,
    new_pcurves: &mut PCurveMap,
    used: &mut MapOfShape,
) -> Result<bool> {
    let mut of_first = MapOfShape::new();
    top_exp::map_shapes_set(first_face, &mut of_first, true, true);
    loop {
        // Of the edges left, the one that begins lowest.
        let mut start: Option<Edge> = None;
        let mut fwd = true;
        let mut lowest = precision::REAL_LAST;
        for x in edges {
            if used.contains(x) || !of_first.contains(x) {
                continue;
            }
            let e = as_e(x);
            let (a, b) = curve_ends(&e, ref_face)?;
            let (a, b) = (coord(&a, ind), coord(&b, ind));
            if start.is_none() {
                (lowest, fwd) = if a < b { (a, true) } else { (b, false) };
                start = Some(e);
                continue;
            }
            if a < lowest {
                (start, lowest, fwd) = (Some(e.clone()), a, true);
            }
            if b < lowest {
                (start, lowest, fwd) = (Some(e), b, false);
            }
        }
        let Some(mut current) = start else { return Ok(true) };
        let Some((c, a, b)) = trimmed_pcurve(&current, ref_face)? else { return Ok(false) };
        new_pcurves.bind(&current, c.clone());
        let (a, b) = if current.orientation() == Orientation::Reversed { (b, a) } else { (a, b) };
        let mut cur_point = c.value(if fwd { b } else { a })?;
        let nb_used = used.extent();
        while remove_edge_from_map(&current, ve_map) {
            used.add(&current);
            let vertex = if fwd { top_exp::last_vertex(&current, true) } else { top_exp::first_vertex(&current, true) };
            for x in find(ve_map, &vertex)?.clone() {
                let e = as_e(&x);
                if e.is_same(&current) {
                    continue;
                }
                let v = if fwd { top_exp::first_vertex(&e, true) } else { top_exp::last_vertex(&e, true) };
                if !v.is_same(&vertex) {
                    continue;
                }
                let Some((mut c, a, b)) = trimmed_pcurve(&e, ref_face)? else { return Ok(false) };
                let (a, b) = if e.orientation() == Orientation::Reversed { (b, a) } else { (a, b) };
                let point = c.value(if fwd { a } else { b })?;
                let mut offset = coord(&cur_point, ind) - coord(&point, ind);
                if offset.abs() >= coord_tol && (offset.abs() - period).abs() >= coord_tol {
                    continue;
                }
                if offset.abs() > period / 2. {
                    offset = if offset > 0. { period } else { -period };
                    let mut moved = (*c).clone();
                    moved.translate(&if ind == 0 { Vec2d::new(offset, 0.) } else { Vec2d::new(0., offset) })?;
                    c = Arc::new(moved);
                }
                new_pcurves.bind(&e, c.clone());
                current = e;
                let o = if fwd { Orientation::Forward } else { Orientation::Reversed }.compose(current.orientation());
                cur_point = c.value(if o == Orientation::Forward { c.last_parameter() } else { c.first_parameter() })?;
                break;
            }
        }
        if used.extent() == nb_used {
            // An edge that no vertex leads to would be taken again and again, as OCCT does.
            return Err(Error::InvalidInput("ShapeUpgrade_UnifySameDomain: an edge without vertices"));
        }
    }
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
    for x in removed {
        let mut e = as_e(x);
        if e.is_same(cur_edge) || pcurve(&e, ref_face).0.is_none() {
            continue;
        }
        let (first, last) = top_exp::vertices(&e, true);
        if !(first.is_same(cur_vertex) || last.is_same(cur_vertex)) || !bt::is_closed_on_face(&e, ref_face) {
            continue;
        }
        let diff = |p: Pnt2d| ((p.x() - cur_point.x()).abs(), (p.y() - cur_point.y()).abs());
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
        if (uperiod == 0. || du < uperiod / 2.) && (vperiod == 0. || dv < vperiod / 2.) && top_exp::first_vertex(&e, true).is_same(cur_vertex) {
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
    fn between(ax: &Ax3, ax_ref: &Ax3) -> Result<UvChange> {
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
        c.angle = if !c.x_reverse && !c.y_reverse {
            let mut dir = *ax_ref.direction();
            if !ax_ref.direct() {
                dir.reverse();
            }
            x_ref.angle_with_ref(x, &dir)
        } else {
            x_ref.angle(x)
        };
        c.to_rotate = c.angle.abs() > P_CONFUSION;
        c.to_translate = c.translation.abs() > P_CONFUSION;
        Ok(c)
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

/// TransformPCurves: gives the edges of a face pcurves on the common face.
fn transform_pcurves(ref_face: &Face, face: &Face, with_temporary: &mut MapOfShape) -> Result<()> {
    let b = Builder;
    let ref_surf = base_surface(ref_face)?;
    let surf = base_surface(face)?;
    let mut to_project = false;
    let mut change = UvChange::default();
    if let (Some(ax), Some(ax_ref)) = (elementary_position(&surf), elementary_position(&ref_surf)) {
        change = UvChange::between(&ax, &ax_ref)?;
    } else if !same_surf(&ref_surf, &surf)? {
        to_project = true;
    }
    let mut seen = MapOfShape::new();
    for x in Explorer::find(face, ShapeEnum::Edge) {
        let mut e = as_e(&x);
        if (bt::degenerated(&e) && change.is_change()) || (to_project && bt::is_closed_on_face(&e, face)) || !seen.add(&e) {
            continue;
        }
        let was_forward = is_forward(&e);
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
            b.update_edge_pcurves_face(&e, Some(c1.clone()), Some(c2.clone()), ref_face, 0.)?;
            with_temporary.add(&e);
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
                        b.update_edge_pcurve_face(&e, None, ref_face, 0.)?;
                        let (c1, c2) = if was_forward { (c, old.clone()) } else { (old.clone(), c) };
                        b.update_edge_pcurves_face(&e, Some(c1), Some(c2), ref_face, 0.)?;
                        with_temporary.add(&e);
                    }
                }
                _ => {
                    b.update_edge_pcurve_face(&e, Some(c), ref_face, 0.)?;
                    with_temporary.add(&e);
                }
            }
        }
        b.range(&e, fpar, lpar, false)?;
    }
    Ok(())
}

/// AddPCurves: pcurves on the common face for all edges of the faces. Planes need none.
pub(super) fn add_pcurves(faces: &[Shape], ref_face: &Face, with_temporary: &mut MapOfShape) -> Result<()> {
    if BRepAdaptorSurface::new(ref_face, false)?.get_type() == SurfaceType::Plane {
        return Ok(());
    }
    for f in faces {
        let f = as_f(&f.oriented(Orientation::Forward));
        if !f.is_same(ref_face) {
            transform_pcurves(ref_face, &f, with_temporary)?;
        }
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
            let Some(branches) = ve_map.change_seek(origin) else {
                return Err(Error::InvalidInput("ShapeUpgrade_UnifySameDomain: SplitWire"));
            };
            if branches.is_empty() {
                break;
            }
            let mut cur = as_e(&branches.remove(0));
            let new_wire = Builder.make_wire();
            loop {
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
