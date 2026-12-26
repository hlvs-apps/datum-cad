//! Exact distances between sub-shapes, and exact points of them.
//!
//! `point_on` gives the one exact point of an edge or a face that a point of the mesh stands for, when somebody
//! measures from there: half way along a spline, where an edge goes through a cut, the foot of a perpendicular
//! on a thread's flank. `near` comes from the mesh, so it lies within the mesh's tolerance of what is meant. It
//! says which of several such points that is, and where the walk on the exact geometry starts. A walk that does
//! not arrive is an error, never a guess.

// `!(a > b)` holds for a NaN too, which is meant.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface, CurveAdaptor};
use occt_brepbuilder::MakeVertex;
use occt_classify::fclass2d::FClass2d;
use occt_extrema::gcpnts::AbscissaPoint;
use occt_geom::Shape as Continuity;
use occt_gp::{precision, Pnt, Pnt2d, XY, XYZ};
use occt_mesh::IncrementalMesh;
use occt_parallel::work;
use occt_topo::brep::tool::{self, degenerated};
use occt_topo::{top_exp, Edge, Explorer, Face, IndexedMapOfShape, Shape, ShapeEnum, State};

use super::{ClosestRaw, OcctCtx, PointKindRaw, PointRaw, PointRuleRaw, SubKindRaw, SubShapeRaw};
use crate::context::private_copy;
use crate::error::{called, fail, Answer, Failure, Result};
use crate::operands::Operands;

/// A walk has arrived when its last step was shorter than this, mm.
const ARRIVED: f64 = 1e-10;

/// The shape that `s` names.
fn sub_shape(ctx: &OcctCtx, s: &SubShapeRaw) -> Answer<Shape> {
    if s.kind == SubKindRaw::Point {
        if !s.point.iter().all(|v| v.is_finite()) {
            fail!("the point is not finite");
        }
        let [x, y, z] = s.point;
        return Ok(MakeVertex::new(&Pnt::new(x, y, z)).as_shape().clone());
    }
    let shape = ctx.shape(s.handle)?;
    if s.kind == SubKindRaw::Whole {
        return Ok(shape.clone());
    }
    let (kind, many) = match s.kind {
        SubKindRaw::Face => (ShapeEnum::Face, "faces"),
        _ => (ShapeEnum::Edge, "edges"),
    };
    let mut map = IndexedMapOfShape::default();
    top_exp::map_shapes(shape, kind, &mut map);
    if s.ordinal as usize >= map.extent() {
        fail!(
            "the shape has {} {many}, none with number {}",
            map.extent(),
            s.ordinal
        );
    }
    Ok(map.find_key(s.ordinal as usize + 1).clone())
}

/// A point of `inner` inside a solid of `outer`, once their surfaces are known to be apart.
fn point_inside(kept: &Operands, outer: &Shape, inner: &Shape) -> Answer<Option<Pnt>> {
    let outer = kept.of(outer)?;
    if !kept.holds(&outer, &kept.of(inner)?)? {
        return Ok(None);
    }
    for vertex in Explorer::find(inner, ShapeEnum::Vertex) {
        work::tick();
        if kept.holds(&outer, &kept.of(&vertex)?)? {
            return Ok(Some(tool::pnt(&occt_topo::Vertex::from_shape_unchecked(
                vertex,
            ))));
        }
    }
    Ok(None)
}

/// The nearest points of `a` and `b`, and how far they are apart (mm). A body wholly inside a solid has
/// distance 0.
pub fn closest_points(ctx: &OcctCtx, a: &SubShapeRaw, b: &SubShapeRaw) -> Result<ClosestRaw> {
    called("closest_points", || {
        let (sa, sb) = (sub_shape(ctx, a)?, sub_shape(ctx, b)?);
        let kept = Operands::default();
        let (pa, pb) = (kept.of(&sa)?, kept.of(&sb)?);
        let Some(place) =
            occt_brepextrema::nearest::nearest(&pa.known.body, &pb.known.body, &pa.towards(&pb))?
        else {
            fail!("a shape without a vertex cannot be measured");
        };
        // (The places are told in the frame of the first.)
        let stands = sa.location().transformation();
        let [mut p, mut q] = place.points.map(|p| p.transformed(stands));
        let mut distance = place.distance;
        if distance > precision::confusion() {
            let mut inside = None;
            if a.kind == SubKindRaw::Whole {
                inside = point_inside(&kept, &sa, &sb)?;
            }
            if inside.is_none() && b.kind == SubKindRaw::Whole {
                inside = point_inside(&kept, &sb, &sa)?;
            }
            if let Some(at) = inside {
                (distance, p, q) = (0.0, at, at);
            }
        }
        Ok(ClosestRaw {
            distance,
            a: [p.x(), p.y(), p.z()],
            b: [q.x(), q.y(), q.z()],
        })
    })
}

fn xyz(v: [f64; 3]) -> XYZ {
    XYZ::new(v[0], v[1], v[2])
}

fn value(c: &CurveAdaptor, t: f64) -> Answer<XYZ> {
    Ok(c.d0(t)?.xyz())
}

/// The parameters at which an edge is looked at: so close that between two of them it does not bend back.
fn places(c: &CurveAdaptor) -> Answer<Vec<f64>> {
    let ends = c.spans(Continuity::CN)?;
    let spans = ends.len().saturating_sub(1);
    let parts = 16.max(64 / spans.max(1));
    let mut out = vec![ends[0]];
    for two in ends.windows(2) {
        work::tick();
        for k in 1..=parts {
            work::tick();
            out.push(two[0] + (two[1] - two[0]) * k as f64 / parts as f64);
        }
    }
    Ok(out)
}

/// The place nearest to `near` at which `f(t)` is 0, if there is any.
fn root_near(c: &CurveAdaptor, near: XYZ, f: impl Fn(f64) -> Answer<f64>) -> Answer<Option<XYZ>> {
    let ts = places(c)?;
    let mut best = f64::INFINITY;
    let mut out = None;
    let mut offer = |t: f64| -> Answer<()> {
        let p = value(c, t)?;
        let d = (p - near).square_modulus();
        if d < best {
            best = d;
            out = Some(p);
        }
        Ok(())
    };
    let mut before = f(ts[0])?;
    for two in ts.windows(2) {
        work::tick();
        let after = f(two[1])?;
        if before == 0.0 {
            offer(two[0])?;
        }
        if after == 0.0 {
            offer(two[1])?;
        } else if before * after < 0.0 {
            let (mut lo, mut hi) = (two[0], two[1]);
            for _ in 0..200 {
                let mid = 0.5 * (lo + hi);
                if !(mid > lo && mid < hi) {
                    break;
                }
                if f(mid)? * before > 0.0 {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            offer(0.5 * (lo + hi))?;
        }
        before = after;
    }
    Ok(out)
}

fn nearest_place(c: &CurveAdaptor, near: XYZ) -> Answer<f64> {
    let (mut best, mut at) = (f64::INFINITY, c.first_parameter());
    for t in places(c)? {
        work::tick();
        let d = (value(c, t)? - near).square_modulus();
        if d < best {
            (best, at) = (d, t);
        }
    }
    Ok(at)
}

/// Where two edges meet. They are walked towards each other from the places nearest to `near`.
fn crossing(a: &CurveAdaptor, b: &CurveAdaptor, near: XYZ) -> Answer<XYZ> {
    let (mut s, mut t) = (nearest_place(a, near)?, nearest_place(b, near)?);
    for _ in 0..100 {
        let (p, q) = (a.d1(s)?, b.d1(t)?);
        let (dp, dq, r) = (p.d1.xyz(), q.d1.xyz(), q.p.xyz() - p.p.xyz());
        let (aa, bb, ab) = (dp.dot(dp), dq.dot(dq), dp.dot(dq));
        let det = aa * bb - ab * ab;
        if !(det > 1e-12 * aa * bb) {
            fail!("the two edges run along each other there");
        }
        let ds = (bb * dp.dot(r) - ab * dq.dot(r)) / det;
        let dt = (ab * dp.dot(r) - aa * dq.dot(r)) / det;
        s = (s + ds).clamp(a.first_parameter(), a.last_parameter());
        t = (t + dt).clamp(b.first_parameter(), b.last_parameter());
        if ds.abs() * aa.sqrt() + dt.abs() * bb.sqrt() < ARRIVED {
            break;
        }
    }
    let (p, q) = (value(a, s)?, value(b, t)?);
    if !((p - q).modulus() < 1e-4) {
        fail!("the two edges do not meet there, they pass each other");
    }
    Ok((p + q) * 0.5)
}

/// The shares of the corners of `c` at its point nearest to `p` (Ericson, Real-Time Collision Detection,
/// 5.1.5).
fn on_triangle(p: XYZ, c: &[XYZ; 3]) -> [f64; 3] {
    let (ab, ac) = (c[1] - c[0], c[2] - c[0]);
    let (ap, bp, cp) = (p - c[0], p - c[1], p - c[2]);
    let (d1, d2, d3) = (ab.dot(ap), ac.dot(ap), ab.dot(bp));
    let (d4, d5, d6) = (ac.dot(bp), ab.dot(cp), ac.dot(cp));
    if d1 <= 0.0 && d2 <= 0.0 {
        return [1.0, 0.0, 0.0];
    }
    if d3 >= 0.0 && d4 <= d3 {
        return [0.0, 1.0, 0.0];
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return [1.0 - v, v, 0.0];
    }
    if d6 >= 0.0 && d5 <= d6 {
        return [0.0, 0.0, 1.0];
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return [1.0 - w, 0.0, w];
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && d4 - d3 >= 0.0 && d5 - d6 >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return [0.0, 1.0 - w, w];
    }
    let sum = va + vb + vc;
    [va / sum, vb / sum, vc / sum]
}

/// The parameters of `face` about where its mesh is nearest to `p`.
fn start_on(face: &Shape, p: XYZ) -> Answer<XY> {
    let copy = private_copy(face)?;
    let mesher = IncrementalMesh::new(&copy, 0.05, false, 0.5);
    let (mesh, place) = tool::triangulation(&Face::from_shape_unchecked(copy.clone()));
    drop(mesher);
    let Some(mesh) = mesh else {
        fail!("the face could not be meshed");
    };
    let (mesh, place) = (mesh.read(), place.transformation());
    if !mesh.has_uv_nodes() {
        fail!("the face could not be meshed");
    }
    let mut best = f64::INFINITY;
    let mut out = XY::new(0.0, 0.0);
    for i in 1..=mesh.nb_triangles() {
        work::tick();
        let mut c = [XYZ::new(0.0, 0.0, 0.0); 3];
        let mut uv = [(0.0, 0.0); 3];
        let Some(corners) = mesh.triangle(i) else {
            fail!("the face could not be meshed");
        };
        for k in 0..3 {
            let (Some(node), Some(at)) = (mesh.node(corners[k]), mesh.uv_node(corners[k])) else {
                fail!("a triangle has a corner that is not there");
            };
            c[k] = node.transformed(place).xyz();
            uv[k] = (at.x(), at.y());
        }
        let w = on_triangle(p, &c);
        let d = (c[0] * w[0] + c[1] * w[1] + c[2] * w[2] - p).square_modulus();
        if d < best {
            best = d;
            out = XY::new(
                uv[0].0 * w[0] + uv[1].0 * w[1] + uv[2].0 * w[2],
                uv[0].1 * w[0] + uv[1].1 * w[1] + uv[2].1 * w[2],
            );
        }
    }
    Ok(out)
}

/// What two conditions say at a place of a surface, and how they change along its parameters.
struct Conditions {
    f: [f64; 2],
    d: [[f64; 2]; 2],
}

/// The point of a surface and its derivatives there.
struct SurfacePoint {
    p: XYZ,
    u: XYZ,
    v: XYZ,
    uu: XYZ,
    vv: XYZ,
    uv: XYZ,
}

/// Walks on the surface from `x` to where both conditions of `at` hold (Newton).
fn walk(
    s: &BRepAdaptorSurface,
    x: &mut XY,
    at: impl Fn(&SurfacePoint) -> Conditions,
) -> Answer<XYZ> {
    for _ in 0..60 {
        let d = s.d2(x.x(), x.y())?;
        let here = SurfacePoint {
            p: d.p.xyz(),
            u: d.d1u.xyz(),
            v: d.d1v.xyz(),
            uu: d.d2u.xyz(),
            vv: d.d2v.xyz(),
            uv: d.d2uv.xyz(),
        };
        let c = at(&here);
        let det = c.d[0][0] * c.d[1][1] - c.d[0][1] * c.d[1][0];
        let size = c.d[0][0].hypot(c.d[0][1]) * c.d[1][0].hypot(c.d[1][1]);
        if !(det.abs() > 1e-12 * size) {
            fail!("there is no single such point there, the surface only touches");
        }
        let u = -(c.f[0] * c.d[1][1] - c.f[1] * c.d[0][1]) / det;
        let v = -(c.f[1] * c.d[0][0] - c.f[0] * c.d[1][0]) / det;
        *x = XY::new(x.x() + u, x.y() + v);
        if (here.u * u + here.v * v).modulus() < ARRIVED {
            return Ok(s.d1(x.x(), x.y())?.p.xyz());
        }
    }
    fail!("no such point was found there");
}

fn on_edge(ctx: &OcctCtx, edge: &Edge, rule: &PointRuleRaw, near: XYZ) -> Answer<XYZ> {
    if degenerated(edge) {
        fail!("the edge is a single point");
    }
    let c = CurveAdaptor::from(BRepAdaptorCurve::new(edge)?);
    match rule.kind {
        PointKindRaw::Middle => {
            let spans = c.spans(Continuity::CN)?;
            let length = |s: &[f64]| AbscissaPoint::length_over(&c, s, s[0], s[1], None);
            let lengths = spans
                .windows(2)
                .map(length)
                .collect::<std::result::Result<Vec<f64>, _>>()?;
            // The span with the middle, and how far behind its start that lies.
            let (mut start, mut left) = (spans[0], 0.5 * lengths.iter().sum::<f64>());
            for (length, &next) in lengths.iter().zip(&spans[1..spans.len() - 1]) {
                if left < *length {
                    break;
                }
                left -= length;
                start = next;
            }
            let there = AbscissaPoint::new(&c, left, start)?.parameter()?;
            value(&c, there)
        }
        PointKindRaw::Plane => {
            let n = xyz(rule.normal);
            let above = |t: f64| Ok(value(&c, t)?.dot(n) - rule.offset);
            match root_near(&c, near, above)? {
                Some(p) => Ok(p),
                None => fail!("the edge does not go through the plane"),
            }
        }
        PointKindRaw::Foot => {
            let from = xyz(rule.from);
            let square = |t: f64| {
                let d = c.d1(t)?;
                Ok((d.p.xyz() - from).dot(d.d1.xyz()))
            };
            match root_near(&c, near, square)? {
                Some(p) => Ok(p),
                None => fail!("no perpendicular from there meets the edge"),
            }
        }
        PointKindRaw::Crossing => {
            let other = sub_shape(ctx, &rule.other)?;
            if other.shape_type() != ShapeEnum::Edge {
                fail!("only two edges cross");
            }
            let other = Edge::from_shape_unchecked(other);
            if degenerated(&other) {
                fail!("only two edges cross");
            }
            let other = CurveAdaptor::from(BRepAdaptorCurve::new(&other)?);
            crossing(&c, &other, near)
        }
        _ => fail!("an edge has no such point"),
    }
}

/// Where the border of a face goes through the plane, nearest to `near`.
fn border_on_plane(face: &Shape, n: XYZ, offset: f64, near: XYZ) -> Answer<XYZ> {
    let mut best = f64::INFINITY;
    let mut out = None;
    for edge in Explorer::find(face, ShapeEnum::Edge) {
        work::tick();
        let edge = Edge::from_shape_unchecked(edge);
        if degenerated(&edge) {
            continue;
        }
        let c = CurveAdaptor::from(BRepAdaptorCurve::new(&edge)?);
        let above = |t: f64| Ok(value(&c, t)?.dot(n) - offset);
        if let Some(p) = root_near(&c, near, above)? {
            if (p - near).square_modulus() < best {
                best = (p - near).square_modulus();
                out = Some(p);
            }
        }
    }
    match out {
        Some(p) => Ok(p),
        None => fail!("the plane does not cut the face there"),
    }
}

fn on_face(face: &Shape, rule: &PointRuleRaw, near: XYZ) -> Answer<XYZ> {
    let typed = Face::from_shape_unchecked(face.clone());
    let s = BRepAdaptorSurface::new(&typed, false)?;
    let (from, n) = (xyz(rule.from), xyz(rule.normal));
    let mut x = start_on(face, near)?;
    // On the plane, and square to the line in which it cuts the surface seen from `of`.
    let along_the_cut = |of: XYZ| {
        move |p: &SurfacePoint| {
            let r = p.p - of;
            let t = p.u.crossed(p.v).crossed(n);
            let tu = (p.uu.crossed(p.v) + p.u.crossed(p.uv)).crossed(n);
            let tv = (p.uv.crossed(p.v) + p.u.crossed(p.vv)).crossed(n);
            Conditions {
                f: [p.p.dot(n) - rule.offset, t.dot(r)],
                d: [
                    [p.u.dot(n), p.v.dot(n)],
                    [t.dot(p.u) + tu.dot(r), t.dot(p.v) + tv.dot(r)],
                ],
            }
        }
    };
    let out = match rule.kind {
        PointKindRaw::Plane => walk(&s, &mut x, along_the_cut(near))?,
        PointKindRaw::FootOnPlane => walk(&s, &mut x, along_the_cut(from))?,
        PointKindRaw::Foot => walk(&s, &mut x, |p| {
            let r = p.p - from;
            let uv = p.uv.dot(r) + p.u.dot(p.v);
            Conditions {
                f: [p.u.dot(r), p.v.dot(r)],
                d: [
                    [p.uu.dot(r) + p.u.dot(p.u), uv],
                    [uv, p.vv.dot(r) + p.v.dot(p.v)],
                ],
            }
        })?,
        _ => fail!("a face has no such point"),
    };
    let inside = FClass2d::new(&typed, precision::confusion())?;
    if inside.perform(&Pnt2d::new(x.x(), x.y()), true)? == State::Out {
        if rule.kind == PointKindRaw::Plane {
            // The triangles go a little beyond the border, so this is its very end.
            return border_on_plane(face, n, rule.offset, near);
        }
        fail!("the perpendicular from there meets the surface beside the face");
    }
    Ok(out)
}

/// The point of `on` that `rule` means, the nearest one to `near` where there are several.
pub fn point_on(
    ctx: &OcctCtx,
    on: &SubShapeRaw,
    rule: &PointRuleRaw,
    near: &[f64; 3],
) -> Result<PointRaw> {
    let asked = || -> Answer<PointRaw> {
        for v in [*near, rule.from, rule.normal] {
            if !v.iter().all(|c| c.is_finite()) {
                fail!("the point is not finite");
            }
        }
        let shape = sub_shape(ctx, on)?;
        let near = xyz(*near);
        let p = match shape.shape_type() {
            ShapeEnum::Edge => on_edge(ctx, &Edge::from_shape_unchecked(shape), rule, near)?,
            ShapeEnum::Face => on_face(&shape, rule, near)?,
            _ => fail!("only an edge or a face can be asked for a point"),
        };
        if !(p.x().is_finite() && p.y().is_finite() && p.z().is_finite()) {
            fail!("no such point was found there");
        }
        Ok(PointRaw {
            at: [p.x(), p.y(), p.z()],
        })
    };
    // (Its messages are told as they are.)
    called("point_on", || {
        asked().map_err(|failure| match failure {
            Failure::Said(what) => Failure::Whole(what),
            other => other,
        })
    })
}
