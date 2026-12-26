//! How far a face and its triangles can be apart, proven.
//!
//! The mesher measures its triangles at a few points and tells the distance between points of the same parameters. On a
//! patch whose parameters run askew that is no distance between surface and triangles but one along the surface. What is
//! here comes from the geometry alone, both ways: from every point of the face to its triangles and back.

use occt_brepadaptor::BRepAdaptorCurve;
use occt_convert::geom_convert::curve_to_bspline_curve;
use occt_convert::ParameterisationType;
use occt_geom::{BSplineSurface, Curve, GeomCurve, GeomSurface, HCurve, HSurface, Surface};
use occt_geomfill::geomlib::planar_surface;
use occt_gp::{Pnt2d, XYZ};
use occt_parallel::work;
use occt_topo::brep::tool;
use occt_topo::poly::{PolygonOnTriangulation, Triangulation};
use occt_topo::{Edge, Explorer, Location, ShapeEnum, Vertex};

use crate::error::Answer;
use crate::meshed::MeshedFace;

/// A plane face and its triangles, by direction (mm).
#[derive(Clone, Copy, Debug)]
pub(crate) struct Flat {
    /// Both lie within so much of one plane.
    pub normal: f64,
    /// The outline of the face is so close to that of the triangles, in the plane.
    pub inplane: f64,
}

/// A patch whose poles leave one plane by more than this (mm) is not taken for a plane.
const PLANE: f64 = 1e-3;

/// `None` where the face is not shown to be plane, or its triangles do not cover it once.
///
/// The surface is a plane, or a spline that lies within the hull of its poles. All triangles look to the same side of the
/// plane, so they cover what their outline encloses, once: the lines of the edges. A point of the face outside of that lies
/// between a line and its edge.
pub(crate) fn flat(face: &MeshedFace) -> Answer<Option<Flat>> {
    let Some(surface) = face.surface.as_ref().map(untrimmed) else {
        return Ok(None);
    };
    let poles = match &**surface {
        Surface::Plane(_) => &[][..],
        Surface::BSpline(s) => s.poles(),
        Surface::Bezier(s) => s.poles(),
        _ => return Ok(None),
    };
    let Some(plane) = planar_surface(surface, PLANE)? else {
        return Ok(None);
    };
    let (origin, normal) = (plane.location().xyz(), plane.axis().direction().xyz());
    let off = |p: XYZ| (p - origin).dot(normal).abs();
    let poles = poles.iter().map(|p| off(p.xyz())).fold(0.0, f64::max);
    if poles.is_nan() || poles > PLANE {
        return Ok(None);
    }
    let mesh = face.mesh.read();
    let mut side = 0.0;
    for t in &mesh.triangles {
        work::tick();
        let [a, b, c] = t.map(|n| mesh.nodes[n - 1].xyz());
        let across = (b - a).crossed(c - a);
        let (size, along) = (across.modulus(), across.dot(normal));
        // (None may be folded over, nor without area.)
        let is_flat = size > 1e-300 && along.abs() >= 0.9 * size && along * side >= 0.0;
        if !is_flat {
            return Ok(None);
        }
        side = along;
    }
    let nodes = mesh.nodes.iter().map(|p| off(p.xyz())).fold(0.0, f64::max);
    let inplane = match outline(face, &mesh)? {
        Some(proven) => proven,
        None => match outline_measured(face, &mesh)? {
            Some(measured) => measured,
            None => return Ok(None),
        },
    };
    let found = Flat {
        normal: poles + nodes,
        inplane,
    };
    Ok((found.normal + found.inplane).is_finite().then_some(found))
}

/// The largest tolerance of a face, of its edges and of its vertices.
pub(crate) fn tolerance(face: &MeshedFace) -> f64 {
    let edges = Explorer::find(&face.face, ShapeEnum::Edge)
        .map(|e| tool::tolerance_edge(&Edge::from_shape_unchecked(e)));
    let vertices = Explorer::find(&face.face, ShapeEnum::Vertex)
        .map(|v| tool::tolerance_vertex(&Vertex::from_shape_unchecked(v)));
    edges
        .chain(vertices)
        .fold(tool::tolerance_face(&face.face), f64::max)
}

fn untrimmed(mut surface: &HSurface) -> &HSurface {
    while let Surface::RectangularTrimmed(t) = &**surface {
        work::tick();
        surface = t.basis_surface();
    }
    surface
}

// ---- the outline ---------------------------------------------------------------------------------------

/// The edges of a face that have a curve, each with its line on the triangles.
fn lines(
    face: &MeshedFace,
) -> impl Iterator<Item = (Edge, Option<std::sync::Arc<PolygonOnTriangulation>>)> + '_ {
    Explorer::find(&face.face, ShapeEnum::Edge)
        .map(Edge::from_shape_unchecked)
        .filter(|e| !tool::degenerated(e))
        .map(|e| {
            let here = Location::default();
            let line = tool::polygon_on_triangulation(&e, Some(&face.mesh), &here)
                .filter(|line| line.parameters.len() == line.nodes.len() && line.nodes.len() > 1);
            (e, line)
        })
}

/// How far the edges of a face and their lines can be apart, with the tolerance of the edges. `None` where that is not
/// known: no line, no curve, or one whose chords prove nothing.
///
/// Over each chord the curve is shown never to turn back along it. So its points match those of the chord one by one, and
/// each lies as far from its own as from the line through the chord, at most.
fn outline(face: &MeshedFace, mesh: &Triangulation) -> Answer<Option<f64>> {
    let mut worst = 0.0_f64;
    for (edge, line) in lines(face) {
        work::tick();
        let (Some(line), Some(curve)) = (line, tool::curve_transformed(&edge)?.0) else {
            return Ok(None);
        };
        let corners: Vec<XYZ> = line
            .nodes
            .iter()
            .map(|&n| mesh.nodes[n - 1].xyz())
            .collect();
        let Some(off) = off_the_chords(&curve, &line.parameters, &corners)? else {
            return Ok(None);
        };
        worst = worst.max(off + tool::tolerance_edge(&edge));
    }
    Ok(worst.is_finite().then_some(worst))
}

/// How far `curve` is from the line of `corners`, which it passes at `places`.
fn off_the_chords(curve: &HCurve, places: &[f64], corners: &[XYZ]) -> Answer<Option<f64>> {
    let mut curve = curve;
    while let Curve::Trimmed(t) = &**curve {
        work::tick();
        curve = t.basis_curve();
    }
    let on: Vec<XYZ> = (places.iter())
        .map(|&t| Ok(curve.d0(t)?.xyz()))
        .collect::<Answer<_>>()?;
    // How far each piece of the curve can be from the chord of its own ends; the rest is what those are off.
    let own: Vec<f64> = match &**curve {
        Curve::Line(_) => vec![0.0; places.len() - 1],
        Curve::Circle(c) => {
            let turns: Vec<f64> = places.windows(2).map(|t| (t[1] - t[0]).abs()).collect();
            if turns.iter().any(|&turn| turn >= std::f64::consts::PI) {
                return Ok(None);
            }
            let sagitta = |turn: &f64| c.radius() * (1.0 - (0.5 * turn).cos());
            turns.iter().map(sagitta).collect()
        }
        Curve::BSpline(_) | Curve::Bezier(_) => match hulls(curve, places, &on)? {
            Some(own) => own,
            None => return Ok(None),
        },
        _ => return Ok(None),
    };
    let ends = |k: usize| (on[k] - corners[k]).modulus();
    let off = (own.iter().enumerate()).map(|(k, own)| own + ends(k).max(ends(k + 1)));
    // (The rounding of what is computed here.)
    Ok(Some(off.fold(0.0, f64::max) + 1e-9))
}

/// By piece of a spline between two of `places`, how far its poles are from the chord between its ends `on` the curve. The
/// piece lies within the hull of its poles. `None` where they turn back along the chord: then the curve may do so too.
fn hulls(curve: &HCurve, places: &[f64], on: &[XYZ]) -> Answer<Option<Vec<f64>>> {
    /// Each piece is cut into so many first: the poles of a short one are close to it.
    const CUTS: usize = 4;
    let mut spline = curve_to_bspline_curve(curve, ParameterisationType::TgtThetaOver2)?;
    if spline.is_rational() || spline.is_periodic() {
        return Ok(None);
    }
    let forward = places[0] < places[1];
    let mut cuts: Vec<f64> = places
        .windows(2)
        .flat_map(|t| (0..CUTS).map(|k| t[0] + (t[1] - t[0]) * k as f64 / CUTS as f64))
        .chain([places[places.len() - 1]])
        .chain(spline.knots().iter().copied())
        .collect();
    cuts.sort_unstable_by(f64::total_cmp);
    cuts.dedup();
    let (first, last) = (spline.knots()[0], spline.knots()[spline.knots().len() - 1]);
    let (from, to) = (
        places[0].min(places[places.len() - 1]),
        places[0].max(places[places.len() - 1]),
    );
    let inside = |t: &f64| first <= *t && *t <= last;
    if !inside(&from) || !inside(&to) {
        return Ok(None);
    }
    cuts.retain(|&t| first < t && t < last);
    let degree = spline.degree();
    spline.insert_knots(&cuts, &vec![degree; cuts.len()], 0.0, false)?;
    // (A knot next to another one may have been taken for it.)
    let knots = spline.knots();
    let nearest = |t: f64| {
        let k = knots.partition_point(|&knot| knot < t);
        if k > 0 && (k == knots.len() || t - knots[k - 1] < knots[k] - t) {
            k - 1
        } else {
            k
        }
    };
    let (degree, poles) = (degree as usize, spline.poles());
    if poles.len() != degree * (knots.len() - 1) + 1 {
        return Ok(None);
    }
    let mut out = Vec::with_capacity(places.len() - 1);
    for (t, ends) in places.windows(2).zip(on.windows(2)) {
        work::tick();
        let (low, high) = (nearest(t[0].min(t[1])), nearest(t[0].max(t[1])));
        let piece = &poles[degree * low..=degree * high];
        let along = ends[1] - ends[0];
        let length = along.modulus();
        if length <= 1e-9 || (t[0] < t[1]) != forward {
            return Ok(None);
        }
        let along = along * (1.0 / length);
        let across = |p: XYZ| (p - ends[0]).cross_magnitude(along);
        out.push(piece.iter().map(|p| across(p.xyz())).fold(0.0, f64::max));
        let way = if forward { along } else { -along };
        if piece
            .windows(2)
            .any(|p| (p[1].xyz() - p[0].xyz()).dot(way) < 0.0)
        {
            return Ok(None);
        }
    }
    Ok(Some(out))
}

/// The same measured, at three points over each chord, with what the mesher says of the edge on top.
fn outline_measured(face: &MeshedFace, mesh: &Triangulation) -> Answer<Option<f64>> {
    let mut worst = 0.0_f64;
    for (edge, line) in lines(face) {
        work::tick();
        let Some(line) = line else {
            return Ok(None);
        };
        let curve = BRepAdaptorCurve::new(&edge)?;
        let mut off = line.deflection;
        for (n, t) in line.nodes.windows(2).zip(line.parameters.windows(2)) {
            work::tick();
            let (a, b) = (mesh.nodes[n[0] - 1].xyz(), mesh.nodes[n[1] - 1].xyz());
            for part in [0.25, 0.5, 0.75] {
                let p = curve.d0(t[0] + part * (t[1] - t[0]))?.xyz();
                off = off.max((nearest_on(a, b, p) - p).modulus());
            }
        }
        worst = worst.max(off + tool::tolerance_edge(&edge));
    }
    Ok(worst.is_finite().then_some(worst))
}

/// The point between `a` and `b` that is nearest to `p`.
fn nearest_on(a: XYZ, b: XYZ, p: XYZ) -> XYZ {
    let along = b - a;
    let size = along.square_modulus();
    let t = if size > 0.0 {
        (along.dot(p - a) / size).clamp(0.0, 1.0)
    } else {
        0.5
    };
    a + along * t
}

// ---- curved faces --------------------------------------------------------------------------------------

/// How much larger the second derivatives of a surface can be over a part of its parameters: by `u` twice, by both, by `v`
/// twice.
type Bend = [f64; 3];

/// Bounds of the second derivatives of a surface.
pub(crate) enum Bends {
    /// A torus, a sphere or a cylinder: the same everywhere.
    Even(Bend),
    /// A cone: the radius at `v = 0`, and by how much it grows with `v`.
    Cone(f64, f64),
    Spline(Net),
}

/// A spline cut into patches of one polynomial each. The second derivatives of a patch are such polynomials again, and
/// within the hull of their poles, which are differences of its own.
pub(crate) struct Net {
    /// Where the patches meet.
    u: Vec<f64>,
    v: Vec<f64>,
    /// By patch, those of the next `v` first.
    bends: Vec<Bend>,
}

/// A face has at most so many patches.
const PATCHES: usize = 16384;
/// A span is cut into at most so many.
const CUTS: usize = 64;

impl Bends {
    /// Of a surface under triangles that are about `du` and `dv` wide. `None` where nothing is proven: for splines with
    /// weights, and for the kinds that are not listed here.
    pub(crate) fn of(surface: &HSurface, du: f64, dv: f64) -> Answer<Option<Bends>> {
        Ok(Some(match &**untrimmed(surface) {
            Surface::Cylinder(s) => Bends::Even([s.radius(), 0.0, 0.0]),
            Surface::Cone(s) => Bends::Cone(s.ref_radius(), s.semi_angle().sin()),
            Surface::Sphere(s) => Bends::Even([s.radius(); 3]),
            Surface::Torus(s) => {
                let (major, minor) = (s.major_radius(), s.minor_radius());
                Bends::Even([major + minor, minor, minor])
            }
            Surface::BSpline(s) if !s.is_u_rational() && !s.is_v_rational() => {
                return Ok(Net::of(s, du, dv)?.map(Bends::Spline));
            }
            _ => return Ok(None),
        }))
    }

    /// Over the parameters from `low` to `high`.
    fn over(&self, low: (f64, f64), high: (f64, f64)) -> Option<Bend> {
        match self {
            Bends::Even(bend) => Some(*bend),
            Bends::Cone(radius, growth) => {
                let at = |v: f64| (radius + v * growth).abs();
                Some([at(low.1).max(at(high.1)), growth.abs(), 0.0])
            }
            Bends::Spline(net) => {
                let us = patches(&net.u, low.0, high.0)?;
                let vs = patches(&net.v, low.1, high.1)?;
                let mut most = [0.0_f64; 3];
                for i in us {
                    work::tick();
                    for bend in &net.bends[i * (net.v.len() - 1)..][vs.clone()] {
                        work::tick();
                        most = std::array::from_fn(|k| most[k].max(bend[k]));
                    }
                }
                Some(most)
            }
        }
    }
}

/// The patches between `from` and `to`; `None` where that reaches past the end of the surface.
fn patches(ends: &[f64], from: f64, to: f64) -> Option<std::ops::Range<usize>> {
    let room = occt_gp::precision::p_confusion();
    let last = ends.len() - 2;
    if !(from >= ends[0] - room && to <= ends[last + 1] + room) {
        return None;
    }
    let first = ends.partition_point(|&t| t <= from).clamp(1, last + 1) - 1;
    // (What ends where a patch does needs only the one before.)
    let end = ends.partition_point(|&t| t < to).clamp(first + 1, last + 1);
    Some(first..end)
}

impl Net {
    fn of(s: &BSplineSurface, du: f64, dv: f64) -> Answer<Option<Net>> {
        let mut s = s.clone();
        if s.is_u_periodic() {
            s.set_u_not_periodic();
        }
        if s.is_v_periodic() {
            s.set_v_not_periodic();
        }
        let mut cuts = CUTS;
        let (u, v) = loop {
            let (u, v) = (cut(s.u_knots(), du, cuts), cut(s.v_knots(), dv, cuts));
            if u.len() * v.len() <= PATCHES || cuts == 1 {
                break (u, v);
            }
            cuts /= 2;
        };
        let (p, q) = (s.u_degree(), s.v_degree());
        let inner = |ends: &[f64]| ends[1..ends.len() - 1].to_vec();
        s.insert_u_knots(&inner(&u), &vec![p; u.len() - 2], 0.0, false)?;
        s.insert_v_knots(&inner(&v), &vec![q; v.len() - 2], 0.0, false)?;
        let (p, q) = (p as usize, q as usize);
        let wide = q * (v.len() - 1) + 1;
        // (A knot next to another one may have been taken for it.)
        if s.poles().len() != wide * (p * (u.len() - 1) + 1) {
            return Ok(None);
        }
        let pole = |i: usize, j: usize| s.poles()[i * wide + j].xyz();
        let mut bends = Vec::with_capacity((u.len() - 1) * (v.len() - 1));
        for (i, du) in u.windows(2).map(|t| t[1] - t[0]).enumerate() {
            work::tick();
            for (j, dv) in v.windows(2).map(|t| t[1] - t[0]).enumerate() {
                work::tick();
                let at = |a: usize, b: usize| pole(i * p + a, j * q + b);
                let mut most = [0.0_f64; 3];
                let mut see = |k: usize, d: XYZ| most[k] = most[k].max(d.square_modulus());
                for a in 0..=p {
                    work::tick();
                    for b in 0..=q {
                        work::tick();
                        if a + 2 <= p {
                            see(0, at(a + 2, b) - at(a + 1, b) * 2.0 + at(a, b));
                        }
                        if a < p && b < q {
                            see(1, at(a + 1, b + 1) - at(a + 1, b) - at(a, b + 1) + at(a, b));
                        }
                        if b + 2 <= q {
                            see(2, at(a, b + 2) - at(a, b + 1) * 2.0 + at(a, b));
                        }
                    }
                }
                let (p, q) = (p as f64, q as f64);
                bends.push([
                    most[0].sqrt() * p * (p - 1.0) / (du * du),
                    most[1].sqrt() * p * q / (du * dv),
                    most[2].sqrt() * q * (q - 1.0) / (dv * dv),
                ]);
            }
        }
        Ok(Some(Net { u, v, bends }))
    }
}

/// The knots, and between them as many places as make pieces of about `size`, `most` for each span.
fn cut(knots: &[f64], size: f64, most: usize) -> Vec<f64> {
    let mut out = vec![knots[0]];
    for span in knots.windows(2) {
        work::tick();
        let long = span[1] - span[0];
        let finest = long / (1e3 * occt_gp::precision::p_confusion());
        let pieces = (long / size).ceil().min(finest).clamp(1.0, most as f64) as usize;
        out.extend((1..pieces).map(|k| span[0] + long * k as f64 / pieces as f64));
        out.push(span[1]);
    }
    out
}

/// A corner of a triangle, or of a piece of one: the parameters of a point of the surface, a point of the triangle, and
/// how far the two are apart.
#[derive(Clone, Copy)]
struct Corner {
    at: (f64, f64),
    on: XYZ,
    off: f64,
}

/// What is needed to bound how far a curved face is from its triangles.
pub(crate) struct Curved<'a> {
    face: &'a MeshedFace,
    surface: &'a HSurface,
    bends: Bends,
    /// How far the edges are from their lines, with the tolerance of the face.
    around: f64,
}

/// A piece of a triangle is halved at most so often.
const DEPTH: u32 = 6;

impl<'a> Curved<'a> {
    /// `None` where nothing is proven for this face.
    pub(crate) fn of(face: &'a MeshedFace) -> Answer<Option<Curved<'a>>> {
        let mesh = face.mesh.read();
        let (Some(surface), true) = (&face.surface, mesh.has_uv_nodes()) else {
            return Ok(None);
        };
        // The middle one of the widths of all triangles.
        let width = |of: fn(&Pnt2d) -> f64| {
            let wide = |t: &[usize; 3]| {
                let [a, b, c] = t.map(|n| of(&mesh.uv_nodes[n - 1]));
                a.max(b).max(c) - a.min(b).min(c)
            };
            let mut all: Vec<f64> = mesh.triangles.iter().map(wide).collect();
            let middle = all.len() / 2;
            *all.select_nth_unstable_by(middle, f64::total_cmp).1
        };
        let Some(bends) = Bends::of(surface, width(Pnt2d::x), width(Pnt2d::y))? else {
            return Ok(None);
        };
        let Some(outline) = outline(face, &mesh)? else {
            return Ok(None);
        };
        Ok(Some(Curved {
            face,
            surface,
            bends,
            around: outline + tool::tolerance_face(&face.face),
        }))
    }

    /// By triangle, how far it and the surface over its parameters are apart at most, both ways, with what the edges are
    /// off on top. Each is looked at no closer than it takes to see that it is well within `limit` (mm).
    ///
    /// Let `S` be the surface, `w` a point of the parameter triangle with the weights `k_i` of its corners `w_i`, and `M`
    /// the point of the triangle with the same weights. By Taylor about `w`, `S(w_i) = S(w) + S'(w) (w_i - w) + R_i`, and
    /// the sum of `k_i (w_i - w)` is 0. So `|S(w) - M|` is at most the sum of `k_i |R_i|` and what the corners are off. With
    /// the bounds A, B and C of the second derivatives, `|R_i| <= (A du_i^2 + 2 B |du_i dv_i| + C dv_i^2) / 2`. The sum of
    /// `k_i du_i^2` is the variance of three numbers within a width `du`, at most `du^2 / 4`, and with Cauchy-Schwarz that of
    /// `k_i |du_i dv_i|` is at most `du dv / 4`.
    ///
    /// Where that is too much, the triangle of the parameters is divided into four at the middles of its sides, and the flat
    /// one at the points of its sides that are nearest to the surface there. The four pieces of each cover it.
    pub(crate) fn bounds(&self, limit: f64) -> Answer<Option<Vec<f64>>> {
        let mesh = self.face.mesh.read();
        let corners: Vec<Corner> = (mesh.nodes.iter().zip(&mesh.uv_nodes))
            .map(|(p, uv)| self.corner((uv.x(), uv.y()), |_| p.xyz()))
            .collect::<Answer<_>>()?;
        let mut out = Vec::with_capacity(mesh.triangles.len());
        for t in &mesh.triangles {
            work::tick();
            let room = limit - self.around;
            let Some(off) = self.piece(t.map(|n| corners[n - 1]), room, DEPTH)? else {
                return Ok(None);
            };
            out.push(off + self.around);
        }
        Ok(Some(out))
    }

    fn corner(&self, at: (f64, f64), on: impl Fn(XYZ) -> XYZ) -> Answer<Corner> {
        let there = self.surface.d0(at.0, at.1)?.xyz();
        let on = on(there);
        let off = (there - on).modulus();
        Ok(Corner { at, on, off })
    }

    fn piece(&self, t: [Corner; 3], room: f64, depth: u32) -> Answer<Option<f64>> {
        let [a, b, c] = t;
        let least = |x: f64, y: f64, z: f64| x.min(y).min(z);
        let most = |x: f64, y: f64, z: f64| x.max(y).max(z);
        let low = (least(a.at.0, b.at.0, c.at.0), least(a.at.1, b.at.1, c.at.1));
        let high = (most(a.at.0, b.at.0, c.at.0), most(a.at.1, b.at.1, c.at.1));
        let Some([uu, uv, vv]) = self.bends.over(low, high) else {
            return Ok(None);
        };
        let (du, dv) = (high.0 - low.0, high.1 - low.1);
        let bent = 0.125 * (uu * du * du + 2.0 * uv * du * dv + vv * dv * dv);
        let off = most(a.off, b.off, c.off);
        let own = off + bent;
        if !own.is_finite() {
            return Ok(None);
        }
        // Near enough, no better by looking closer, or beyond the limit whatever the pieces say.
        if own <= 0.25 * room || bent <= off || off > room || depth == 0 {
            return Ok(Some(own));
        }
        let between = |x: Corner, y: Corner| {
            let at = (0.5 * (x.at.0 + y.at.0), 0.5 * (x.at.1 + y.at.1));
            self.corner(at, |p| nearest_on(x.on, y.on, p))
        };
        let (ab, bc, ca) = (between(a, b)?, between(b, c)?, between(c, a)?);
        let mut worst = 0.0_f64;
        for piece in [[a, ab, ca], [b, bc, ab], [c, ca, bc], [ab, bc, ca]] {
            match self.piece(piece, room, depth - 1)? {
                Some(off) => worst = worst.max(off),
                None => return Ok(None),
            }
        }
        Ok(Some(worst.min(own)))
    }
}
