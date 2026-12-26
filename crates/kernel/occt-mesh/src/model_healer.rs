// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepMesh_FaceChecker and BRepMesh_ModelHealer (ModelingAlgorithms/TKMesh/BRepMesh): joins the ends of the edges
//! around a face in its parameters, and makes edges finer that cross each other there.
//!
//! OCCT finds the segments whose boxes meet with a tree of boxes for each wire. Here one sweep along X does it for all
//! wires: the edges that cross are the same.

use occt_parallel::work;
use crate::data::{
    EdgeData, FaceData, ModelData, PCurveData, Parameters, WireData, STATUS_FAILURE, STATUS_OPEN_WIRE, STATUS_OUTDATED,
    STATUS_SELF_INTERSECTING_WIRE,
};
use crate::edge_discret::amplify_edge;
use crate::error::Result;
use crate::geom_tool::{int_seg_seg, IntFlag};
use crate::mesh_algo::{is_outline_filled, wire_points};
use crate::shape_tool::{compute_face_deflection, compute_wire_deflection};
use occt_bnd::BndBox2d;
use occt_gp::{gp, precision, Pnt, Pnt2d, Vec2d, XY};
use occt_geom::geom2d::GeomCurve2d;
use occt_topo::brep::tool as bt;
use occt_topo::top_exp;
use occt_topo::topods::Vertex;
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::PI;

const MAX_TANGENT_ANGLE: f64 = 5.0 * PI / 180.0;

/// BRepMesh_FaceChecker::Segment, with its box.
struct Segment {
    edge_idx: usize,
    p1: Pnt2d,
    p2: Pnt2d,
    b: BndBox2d,
}

/// Where a segment lies along X, the wire it is in, and its place there.
struct Swept {
    min: f64,
    max: f64,
    wire: usize,
    at: usize,
}

/// collectSegments: those of each wire of the face.
fn collect_segments(face: &FaceData, face_idx: usize, edges: &[EdgeData]) -> Vec<Vec<Segment>> {
    let of_edge = |&(edge_idx, orientation): &(usize, _)| {
        let side = edges[edge_idx].find_pcurve_index(face_idx, orientation).map(|i| &edges[edge_idx].pcurves[i]);
        side.into_iter().flat_map(|s| s.points.windows(2)).map(move |w| {
            let mut b = BndBox2d::new();
            b.add_pnt(&w[0]);
            b.add_pnt(&w[1]);
            b.enlarge(precision::confusion());
            Segment { edge_idx, p1: w[0], p2: w[1], b }
        })
    };
    face.wires.iter().map(|w| w.edges.iter().flat_map(of_edge).collect()).collect()
}

/// The edges of a face to be made finer.
#[derive(Clone, Default)]
pub struct Crossing {
    /// These cross another one, or themselves. The face gets no mesh where they still do in the end.
    pub must: BTreeSet<usize>,
    /// OCCT lets these pass: they cross another one at a small angle, as the coarse polygons of two curves do that run beside
    /// each other, or make a small loop. The face gets a mesh in any case.
    pub may: BTreeSet<usize>,
}

/// BRepMesh_FaceChecker::Perform: the edges that cross another one, or themselves, on the face.
pub fn intersecting_edges(face: &FaceData, face_idx: usize, edges: &[EdgeData]) -> Crossing {
    let mut found = Crossing::default();
    let wires = collect_segments(face, face_idx, edges);
    // (OCCT takes twice the deflection, to fit its regressions.)
    let tolerance = 2.0 * face.deflection;
    let max_loop_size = PI * tolerance * tolerance;
    let mut sweep: Vec<Swept> = Vec::with_capacity(wires.iter().map(Vec::len).sum());
    for (wire, segments) in wires.iter().enumerate() {
        for (at, s) in segments.iter().enumerate() {
            sweep.push(Swept { min: s.p1.x().min(s.p2.x()), max: s.p1.x().max(s.p2.x()), wire, at });
        }
    }
    sweep.sort_by(|a, b| a.min.total_cmp(&b.min));
    for (i, a) in sweep.iter().enumerate() {
        // Every later segment starts even further to the right.
        for b in sweep[i + 1..].iter().take_while(|b| b.min - a.max <= 2.0 * precision::confusion()) {
            // Segments on top of each other are all paired, as many as their square.
            work::tick();
            let (first, second) = if (a.wire, a.at) < (b.wire, b.at) { (a, b) } else { (b, a) };
            let (s1, s2) = (&wires[first.wire][first.at], &wires[second.wire][second.at]);
            if s1.b.is_out(&s2.b) {
                continue;
            }
            let (flag, at) = int_seg_seg(&s1.p1.xy(), &s1.p2.xy(), &s2.p1.xy(), &s2.p2.xy(), false, false);
            if flag != IntFlag::Cross {
                continue;
            }
            // (No segment that crosses another one has no length.)
            let angle = Vec2d::from_points(&s1.p1, &s1.p2).angle(&Vec2d::from_points(&s2.p1, &s2.p2)).unwrap_or(0.0);
            let is_passed = angle.abs() < MAX_TANGENT_ANGLE
                || first.wire == second.wire && loop_size(&wires[first.wire][first.at..second.at], &at.xy()) < max_loop_size;
            let to = if is_passed { &mut found.may } else { &mut found.must };
            to.insert(s1.edge_idx);
            to.insert(s2.edge_idx);
        }
    }
    found
}

/// Whether a closed row of points runs back on itself.
fn is_without_area(points: &[Pnt2d]) -> bool {
    let Some(first) = points.first() else { return true };
    let sides = || points.iter().zip(points.iter().skip(1).chain([first]));
    let length: f64 = sides().map(|(a, b)| a.distance(b)).sum();
    let double: f64 = sides().map(|(a, b)| a.xy().subtracted(first.xy()).crossed(b.xy().subtracted(first.xy()))).sum();
    double.abs() <= 2.0 * precision::p_confusion() * length
}

/// Points on the curves of a wire themselves, as many on each.
fn places_on_curves(wire: &WireData, face: &FaceData, face_idx: usize, edges: &[EdgeData]) -> Vec<Pnt2d> {
    const NB: usize = 16;
    let mut places = Vec::new();
    for &(e, orientation) in &wire.edges {
        let Some(p) = edges[e].find_pcurve_index(face_idx, orientation) else { continue };
        let side = &edges[e].pcurves[p];
        let (Some(curve), first, last, _) = bt::curve_on_surface(&edges[e].edge.oriented(side.orientation), &face.face) else { continue };
        let at = |i: usize| curve.d0(first + (last - first) * i as f64 / NB as f64).ok();
        if side.is_forward() {
            places.extend((0..NB).filter_map(at));
        } else {
            places.extend((1..=NB).rev().filter_map(at));
        }
    }
    places
}

/// The area that a wire runs round between the two segments where it crosses itself.
fn loop_size(segments: &[Segment], at: &XY) -> f64 {
    let mut prev = XY::new(0.0, 0.0);
    let mut sum = 0.0;
    work::ticks(segments.len());
    for s in segments {
        let cur = s.p2.xy().subtracted(*at);
        if cur.square_modulus() < gp::resolution() {
            continue;
        }
        if prev.square_modulus() > gp::resolution() {
            sum += prev.crossed(cur);
        }
        prev = cur;
    }
    (sum / 2.0_f64).abs()
}

/// getCommonVertex: whether the two edges have a vertex in common, or two within their tolerances.
fn have_common_vertex(e1: &EdgeData, e2: &EdgeData) -> bool {
    let (v11, v12) = top_exp::vertices(&e1.edge, false);
    if v11.is_null() || v12.is_null() {
        return false;
    }
    if e1.edge.is_same(&e2.edge) {
        return v11.is_same(&v12);
    }
    let (v21, v22) = top_exp::vertices(&e2.edge, false);
    if v21.is_null() || v22.is_null() {
        return false;
    }
    if [&v11, &v12].iter().any(|v| v.is_same(&v21) || v.is_same(&v22)) {
        return true;
    }
    let (p21, p22): (Pnt, Pnt) = (bt::pnt(&v21), bt::pnt(&v22));
    let tol2 = bt::tolerance_vertex(&v21).max(bt::tolerance_vertex(&v22));
    let is_near = |v: &Vertex| {
        let (p, tol) = (bt::pnt(v), bt::tolerance_vertex(v) + tol2);
        p.square_distance(&p21) < tol * tol || p.square_distance(&p22) < tol * tol
    };
    is_near(&v11) || is_near(&v12)
}

/// An end of a pcurve: the edge, the pcurve, and whether it is the last point.
#[derive(Clone, Copy, PartialEq, Eq)]
struct End {
    side: (usize, usize),
    is_last: bool,
}

impl End {
    fn both(side: (usize, usize)) -> [End; 2] {
        [End { side, is_last: false }, End { side, is_last: true }]
    }
    fn at<'a>(&self, edges: &'a mut [EdgeData]) -> &'a mut Pnt2d {
        let points = &mut edges[self.side.0].pcurves[self.side.1].points;
        let last = points.len() - 1;
        &mut points[if self.is_last { last } else { 0 }]
    }
    fn get(&self, edges: &[EdgeData]) -> Pnt2d {
        let points = &edges[self.side.0].pcurves[self.side.1].points;
        points[if self.is_last { points.len() - 1 } else { 0 }]
    }
    /// Moves this end to where the other one is.
    fn join(&self, to: End, edges: &mut [EdgeData]) {
        *self.at(edges) = to.get(edges);
    }
}

/// closestPoint: the end nearest to `to`, and the square of its distance.
fn closest_point(edges: &[EdgeData], to: End, ends: [End; 2]) -> (End, f64) {
    let [d1, d2] = ends.map(|e| to.get(edges).square_distance(&e.get(edges)));
    if d1 < d2 {
        (ends[0], d1)
    } else {
        (ends[1], d2)
    }
}

/// closestPoints: one end of each pair such that they are the nearest ones, and the square of their distance.
fn closest_points(edges: &[EdgeData], ends1: [End; 2], ends2: [End; 2]) -> (End, End, f64) {
    let (near1, d1) = closest_point(edges, ends1[0], ends2);
    let (near2, d2) = closest_point(edges, ends1[1], ends2);
    if d1 - d2 < gp::resolution() {
        (ends1[0], near1, d1)
    } else {
        (ends1[1], near2, d2)
    }
}

/// adjustSamePoints: joins two ends of the major curve to their neighbours. Where both neighbours are nearest to the same
/// end, the second one gets the other end.
fn adjust_same_points(edges: &mut [EdgeData], (major1, minor1): (End, End), (mut major2, mut minor2): (End, End), major: [End; 2], minor: [End; 2]) {
    if major2 == major1 {
        major2 = if major2 == major[0] { major[1] } else { major[0] };
        minor2 = closest_point(edges, major2, minor).0;
    }
    major1.join(minor1, edges);
    major2.join(minor2, edges);
}

/// connectClosestPoints: joins the ends of a pcurve to those of its neighbours in the wire.
fn connect_closest_points(edges: &mut [EdgeData], prev: (usize, usize), curr: (usize, usize), next: (usize, usize)) {
    // (OCCT reads past the ends of a pcurve without points, which a failed edge has.)
    if [prev, curr, next].iter().any(|&(e, p)| edges[e].pcurves[p].is_internal() || edges[e].pcurves[p].is_empty()) {
        return;
    }
    let prev_ends = End::both(prev);
    if prev == curr {
        // A wire of a single edge.
        prev_ends[0].join(prev_ends[1], edges);
        return;
    }
    let curr_ends = End::both(curr);
    let (prev_uv, curr_prev_uv, prev_sq_dist) = closest_points(edges, prev_ends, curr_ends);
    if prev == next {
        // A wire of two edges: both ends.
        let other = |ends: [End; 2], uv: End| if uv == ends[0] { ends[1] } else { ends[0] };
        other(prev_ends, prev_uv).join(other(curr_ends, curr_prev_uv), edges);
        prev_uv.join(curr_prev_uv, edges);
        return;
    }
    let next_ends = End::both(next);
    let (next_uv, curr_next_uv, next_sq_dist) = closest_points(edges, next_ends, curr_ends);
    // The closest ones first: that may tell which ends belong together where there is a gap.
    if prev_sq_dist - next_sq_dist > gp::resolution() {
        adjust_same_points(edges, (curr_next_uv, next_uv), (curr_prev_uv, prev_uv), curr_ends, prev_ends);
    } else {
        adjust_same_points(edges, (curr_prev_uv, prev_uv), (curr_next_uv, next_uv), curr_ends, next_ends);
    }
}

/// fixFaceBoundaries
pub(crate) fn fix_face_boundaries(face: &mut FaceData, face_idx: usize, edges: &mut [EdgeData], params: &Parameters) -> Result<()> {
    for w in 0..face.wires.len() {
        compute_wire_deflection(&mut face.wires[w], edges, params);
        let nb = face.wires[w].edges.len();
        for i in 0..nb {
            let near = [(i + nb - 1) % nb, i, (i + 1) % nb].map(|k| face.wires[w].edges[k]);
            let [prev, curr, next] = near.map(|(e, _)| e);
            let mut is_connected =
                have_common_vertex(&edges[curr], &edges[next]) && have_common_vertex(&edges[prev], &edges[curr]);
            if is_connected {
                let side = |(e, o): (usize, _)| edges[e].find_pcurve_index(face_idx, o).map(|p| (e, p));
                if let (Some(prev), Some(curr), Some(next)) = (side(near[0]), side(near[1]), side(near[2])) {
                    connect_closest_points(edges, prev, curr, next);
                } else {
                    is_connected = false;
                }
            }
            if !is_connected || edges[curr].is_set(STATUS_OUTDATED) {
                face.set_status(STATUS_OUTDATED);
                if !is_connected {
                    // It may do for a mesh nevertheless.
                    face.wires[w].set_status(STATUS_OPEN_WIRE);
                }
            }
        }
    }
    compute_face_deflection(face, params)
}

/// process, but for fixFaceBoundaries: the edges to be made finer, None where there are none.
fn edges_to_amplify(face: &FaceData, face_idx: usize, edges: &[EdgeData], params: &Parameters) -> Option<Crossing> {
    if face.is_set(STATUS_FAILURE) {
        return None;
    }
    let mut crossing = intersecting_edges(face, face_idx, edges);
    if !crossing.must.is_empty() {
        crossing.may.clear();
        return Some(crossing);
    }
    // Other than OCCT (DEPARTURES.md): these are made finer too, where there are triangles missing or too many.
    if !crossing.may.is_empty() && !crate::as_occt() {
        return (!is_outline_filled(face, face_idx, edges, params)).then_some(crossing);
    }
    // A face without area as yet: one wire of two edges, both without a point between their ends.
    let [wire] = &face.wires[..] else { return None };
    let nb_points = |&(e, o): &(usize, _)| edges[e].find_pcurve_index(face_idx, o).map_or(0, |p| edges[e].pcurves[p].len());
    if matches!(&wire.edges[..], [one, other] if nb_points(one) == 2 && nb_points(other) == 2) {
        return Some(Crossing { must: wire.edges.iter().map(|&(e, _)| e).collect(), ..Crossing::default() });
    }
    // Other than OCCT (DEPARTURES.md): any edges, and any number of points on one line. The face would stay without triangles.
    if crate::as_occt()
        || !is_without_area(&wire_points(wire, face_idx, edges))
        || is_without_area(&places_on_curves(wire, face, face_idx, edges))
    {
        return None;
    }
    let curved = wire.edges.iter().map(|&(e, _)| e).filter(|&e| !edges[e].degenerated);
    Some(Crossing { may: curved.collect(), ..Crossing::default() })
}

/// An edge that was made finer though it did not have to.
struct Attempt {
    before: EdgeData,
    /// The faces that it was done for.
    faces: BTreeSet<usize>,
    /// Another face cannot do without.
    is_needed: bool,
}

/// Which faces have one of the edges.
fn faces_of<'a>(which: impl Iterator<Item = &'a usize>, edges: &[EdgeData], nb: usize) -> Vec<bool> {
    let mut found = vec![false; nb];
    which.flat_map(|&e| &edges[e].pcurves).for_each(|p| found[p.face_idx] = true);
    found
}

/// BRepMesh_ModelHealer::performInternal
pub fn heal_model(model: &mut ModelData, given: &Parameters) -> bool {
    // MinSize is as small as can be: a rude discretization may cross itself, and then could not be mended.
    let params = Parameters { min_size: precision::confusion(), ..given.clone() };
    let topo_faces = model.topo_faces();
    let ModelData { faces, edges, .. } = model;
    let mut crossing: Vec<Option<Crossing>> = vec![None; faces.len()];
    let process = |faces: &mut [FaceData], edges: &mut [EdgeData], which: &[bool], crossing: &mut [Option<Crossing>]| {
        for (i, face) in faces.iter_mut().enumerate().filter(|(i, _)| which[*i]) {
            if fix_face_boundaries(face, i, edges, &params).is_err() {
                face.set_status(STATUS_FAILURE);
            }
        }
        let edges: &[EdgeData] = edges;
        let found = occt_parallel::map_mut(params.in_parallel, false, faces, &mut (), || (), |_, i, face| {
            which[i].then(|| edges_to_amplify(face, i, edges, given))
        });
        for (to, found) in crossing.iter_mut().zip(found) {
            if let Some(found) = found {
                *to = found;
            }
        }
    };
    let all = vec![true; faces.len()];
    process(faces, edges, &all, &mut crossing);

    // amplifyEdges
    const ITER_NB: usize = 5;
    // Other than OCCT (DEPARTURES.md), whose rounds are over after as many: the edges that may be made finer have their turn
    // after those that must. An edge with many points is not coarse, and it is another fault that it crosses one.
    const MORE_ITER_NB: usize = 8;
    const MOST_POINTS: usize = 300;
    let rounds_nb = if crate::as_occt() { ITER_NB } else { ITER_NB + MORE_ITER_NB };
    let mut times = vec![0; edges.len()];
    let mut attempts: BTreeMap<usize, Attempt> = BTreeMap::new();
    for _ in 0..rounds_nb {
        // popEdgesToUpdate
        let must = crossing.iter().flatten().flat_map(|c| &c.must).copied().filter(|&e| times[e] < ITER_NB);
        let mut to_update: BTreeSet<usize> = must.collect();
        for (face_idx, c) in crossing.iter().enumerate().filter_map(|(i, c)| Some((i, c.as_ref()?))) {
            for e in &c.must {
                attempts.entry(*e).and_modify(|a| a.is_needed = true);
            }
            for &e in c.may.iter().filter(|&&e| times[e] < MORE_ITER_NB && edges[e].curve.len() < MOST_POINTS) {
                let new = || Attempt { before: edges[e].clone(), faces: BTreeSet::new(), is_needed: to_update.contains(&e) };
                attempts.entry(e).or_insert_with(new).faces.insert(face_idx);
                to_update.insert(e);
            }
        }
        if to_update.is_empty() {
            break;
        }
        for &e in &to_update {
            times[e] += 1;
            let edge = &mut edges[e];
            let is_short = |p: &PCurveData| faces[p.face_idx].wires.first().is_some_and(|w| w.edges.len() <= 2);
            let has_short_wire = edge.pcurves.iter().any(is_short);
            // Other than in OCCT (DEPARTURES.md), which lets an error out of here and ends without a mesh.
            if amplify_edge(edge, has_short_wire, &topo_faces, &params).is_err() {
                edge.set_status(STATUS_FAILURE);
            }
        }
        let which = faces_of(to_update.iter(), edges, faces.len());
        process(faces, edges, &which, &mut crossing);
    }
    // Where it was no use the edges get their points back, unless they cross others then.
    let is_in_vain = |i: &usize| crossing[*i].as_ref().is_some_and(|c| c.must.is_empty());
    attempts.retain(|_, a| !a.is_needed && a.faces.iter().all(is_in_vain));
    if !attempts.is_empty() {
        let which = faces_of(attempts.keys(), edges, faces.len());
        let nb_failed = |crossing: &[Option<Crossing>]| crossing.iter().flatten().filter(|c| !c.must.is_empty()).count();
        let before = nb_failed(&crossing);
        attempts.iter_mut().for_each(|(&e, a)| std::mem::swap(&mut edges[e], &mut a.before));
        process(faces, edges, &which, &mut crossing);
        if nb_failed(&crossing) > before {
            attempts.iter_mut().for_each(|(&e, a)| std::mem::swap(&mut edges[e], &mut a.before));
            process(faces, edges, &which, &mut crossing);
        }
    }
    for (face, _) in faces.iter_mut().zip(&crossing).filter(|(_, c)| c.as_ref().is_some_and(|c| !c.must.is_empty())) {
        face.set_status(STATUS_SELF_INTERSECTING_WIRE | STATUS_FAILURE);
    }
    true
}
