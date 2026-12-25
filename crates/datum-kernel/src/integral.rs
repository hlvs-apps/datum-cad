//! The volume and the area of a shape and their moments, integrated from knot to knot over a closed surface, with how
//! far each may be off.
//!
//! The integrals of the kernel tell no error. Its rule of fixed points is off by per cents where a surface has many
//! spans; its rule with a tolerance tells the largest estimate for one face. Neither closes the gaps between faces.
//!
//! Here every piece ends at the knots. The integrand is analytic on it, and a piece is halved until a Kronrod rule and
//! the Gauss rule inside it agree. The error is the SUM of what the two still differ by, which is far more than the
//! Kronrod value is really off: over the 3000 solids of the examples it is below 1e-9 of the volume.
//!
//! The integrand of a volume never has a kink inside a piece. That of an area has one where the normal of the surface
//! turns over between two knots: on a torus that crosses itself, for one, whose area can be 2e-5 of itself off with an
//! error of 1e-12 mm², since the kink lies between the nodes of both rules. No face of a valid solid crosses itself.
//! Where the normal only nearly vanishes (walls on ellipses 400 to 2000 times as long as they are wide) the area can be
//! off by 100 times its error, but was within 1e-6 of itself wherever that error was.
//!
//! The faces of a solid meet at their edges only to within a tolerance, and the flux through a surface with gaps depends
//! on the point it is taken about. So the gap between the boundary of each face and the edge itself is integrated too
//! ([`FaceIntegral::gap`]), and at each corner the jump from where one boundary curve ends to where the next begins,
//! with what is open between the two, the ends of their edges and the vertex ([`FaceIntegral::jumps`]). Both faces of an
//! edge reach the same edge and the same vertices, so the surface is closed and its volume the same about every point.
//! What still is open (a shell with a face missing) shows in the integral of the normal, which is 0 over a closed
//! surface; it counts as error.
//!
//! The centre of mass and the inertia are fluxes through the same closed surface, with the arm times itself and times
//! its products: they are those of the volume that is told with them. Each term has an error of its own.

use std::array::from_fn;
use std::cell::Cell;
use std::sync::OnceLock;

use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface};
use occt_geom::geom2d::{Curve2d, HCurve2d, Line2d};
use occt_geom::{CurveType, Geom2dAdaptorCurve, GeomSurface, Shape as Continuity};
use occt_gp::{precision, Dir2d, Pnt2d, XYZ};
use occt_gprop::{surface_properties_eps, volume_properties_eps};
use occt_math::{kronrod_points_and_weights, ordered_gauss_points_and_weights, Vector};
use occt_parallel::work;
use occt_topo::brep::tool;
use occt_topo::top_exp::{first_vertex, last_vertex};
use occt_topo::{Edge, Explorer, Face, IndexedMapOfShape, Orientation, Shape, ShapeEnum, Vertex};

use crate::error::{fail, Answer};

/// An integral over the faces of a shape, and how far it may be off (infinite: nobody knows).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct Integral {
    pub value: f64,
    pub error: f64,
}

/// A volume (mm³) or an area (mm²), its centre of mass, and its inertia about there at unit density (mm⁵ or mm⁴;
/// negative with the volume of an inside-out solid), with how far each may be off.
#[derive(Clone, Debug)]
pub(crate) struct MassProperties {
    pub mass: Integral,
    pub centre: XYZ,
    pub centre_error: f64,
    pub inertia: [[f64; 3]; 3],
    /// Of each entry.
    pub inertia_error: f64,
}

/// The error of what is not known.
const UNKNOWN: f64 = f64::INFINITY;
/// Two rules that agree to this part of the integrand's size agree.
const AGREE: f64 = 1e-11;
/// The same for the integral of the normal, which only has to show a surface that is open.
const AGREE_NORMAL: f64 = 1e-10;
/// A piece is halved at most this often.
const DEPTH: u32 = 6;
/// The points one face may be evaluated at before its pieces are no longer halved. What the rules then differ by is in
/// the error.
const POINTS: i64 = 20_000_000;
/// The places of a kernel's integral that is told only because this one cannot be made.
const KERNEL: f64 = 1e-9;

/// What is integrated: a volume or an area, and the point its moments are taken about (for a volume, the arm of the flux
/// as well), with how far the shape reaches from it.
#[derive(Clone, Copy)]
struct About {
    volume: bool,
    point: XYZ,
    reach: f64,
}

impl About {
    /// The middle of `corners` and how far they reach from there.
    fn middle_of(volume: bool, corners: &[XYZ]) -> About {
        let sum = corners.iter().fold(XYZ::default(), |sum, p| sum + *p);
        let point = sum * (1.0 / corners.len().max(1) as f64);
        let far = corners.iter().map(|p| (*p - point).modulus());
        About {
            volume,
            point,
            reach: far.fold(0.0, f64::max),
        }
    }

    /// What the flux of the arm is divided by to be a volume, that of the arm times itself to be the volume's first
    /// moment, and that of the arm times its products to be the second.
    fn share(&self, order: i32) -> f64 {
        match self.volume {
            true => 3.0 + f64::from(order),
            false => 1.0,
        }
    }

    /// What a surface may lack or have too much, as volume or moment, when its normal does not add up to 0.
    fn open(&self, normal: XYZ, order: i32) -> f64 {
        normal.modulus() * self.reach.powi(order + 1) / self.share(order)
    }
}

/// The terms of an integral: the volume or area alone, or with its first moments x, y, z and its second ones xx, yy, zz,
/// xy, yz, zx.
const MASS: usize = 1;
const MOMENTS: usize = 10;

fn order_of(term: usize) -> i32 {
    match term {
        0 => 0,
        1..=3 => 1,
        _ => 2,
    }
}

/// The terms with the size of what each added up, which says when a difference is rounding, and for a volume the
/// integral of the normal beside them.
#[derive(Clone, Copy)]
struct Terms<const T: usize> {
    value: [f64; T],
    error: [f64; T],
    size: [f64; T],
    normal: XYZ,
}

impl<const T: usize> Terms<T> {
    const NONE: Terms<T> = Terms {
        value: [0.0; T],
        error: [0.0; T],
        size: [0.0; T],
        normal: XYZ::new(0.0, 0.0, 0.0),
    };

    fn add(&mut self, part: &Terms<T>, times: f64) {
        for k in 0..T {
            work::tick();
            self.value[k] += times * part.value[k];
            self.error[k] += times.abs() * part.error[k];
            self.size[k] += times.abs() * part.size[k];
        }
        self.normal += part.normal * times;
    }

    fn times(&self, by: f64) -> Terms<T> {
        let mut out = Terms::NONE;
        out.add(self, by);
        out
    }

    /// What a piece of surface at `arm` from the point adds. `by` is its area or the flux of the arm through it, and
    /// `size` that of what `by` was added up from.
    fn at(about: &About, arm: XYZ, by: f64, size: f64, normal: XYZ) -> Terms<T> {
        let mut out = Terms::NONE;
        out.normal = normal;
        out.value[0] = by / about.share(0);
        out.size[0] = size / about.share(0);
        if T > MASS {
            let (x, y, z) = arm.coord();
            let far = arm.modulus();
            let times: [f64; MOMENTS] = [1.0, x, y, z, x * x, y * y, z * z, x * y, y * z, z * x];
            for k in 1..T {
                work::tick();
                let order = order_of(k);
                out.value[k] = by * times[k] / about.share(order);
                out.size[k] = size * far.powi(order) / about.share(order);
            }
        }
        out
    }

    /// The terms of a triangle. Exact: the middles of its sides are a rule for all that is of the second degree in the
    /// place.
    fn triangle(about: &About, corners: [XYZ; 3]) -> Terms<T> {
        let [p, q, r] = corners;
        let normal = (q - p).crossed(r - q) * 0.5;
        let [a, b, c] = corners.map(|corner| corner - about.point);
        let by = match about.volume {
            true => a.dot(normal),
            false => normal.modulus(),
        };
        if T == MASS {
            return Terms::at(about, a, by, 0.0, normal);
        }
        let mut out = Terms::NONE;
        for side in [a + b, b + c, c + a] {
            out.add(&Terms::at(about, side * 0.5, by, 0.0, normal), 1.0 / 3.0);
        }
        out
    }
}

/// A Kronrod rule on [-1, 1] and the Gauss rule inside it: each node with its Kronrod and its Gauss weight (0 at the
/// nodes that only the Kronrod rule has).
type Rule = Vec<[f64; 3]>;

fn rule_of(points: i32) -> Rule {
    let mut lists: [Vector; 4] =
        [points, points, points / 2, points / 2].map(|n| Vector::new(1, n));
    let [x, k, gx, g] = &mut lists;
    // (There is one for every odd number of points.)
    kronrod_points_and_weights(points, x, k);
    ordered_gauss_points_and_weights(points / 2, gx, g);
    let gauss = |i: i32| if i % 2 == 0 { g[i / 2] } else { 0.0 };
    (1..=points).map(|i| [x[i], k[i], gauss(i)]).collect()
}

/// Most pieces are short, or flat.
static SHORT: OnceLock<Rule> = OnceLock::new();
static LONG: OnceLock<Rule> = OnceLock::new();

/// Where the boundary curves that end at a vertex stop, and those from it start; and whether an edge without length is
/// one of them, which lies at a pole of the surface.
#[derive(Default)]
struct Corner {
    starts: Vec<Pnt2d>,
    stops: Vec<Pnt2d>,
    pole: bool,
}

/// The integral over one face, by Green's theorem: the integrand along one surface parameter (the INNER one) up to the
/// boundary, and that along the boundary over the other (the OUTER one).
struct FaceIntegral<'a, const T: usize> {
    surface: BRepAdaptorSurface,
    about: &'a About,
    /// How many more points may be evaluated.
    left: Cell<i64>,
    v_inside: bool,
    /// The knots of the two parameters.
    inner: Vec<f64>,
    outer: Vec<f64>,
}

impl<'a, const T: usize> FaceIntegral<'a, T> {
    fn new(face: &Face, about: &'a About) -> Answer<Self> {
        let surface = BRepAdaptorSurface::new(face, true)?;
        let (u, v) = (
            surface.u_intervals(Continuity::CN)?,
            surface.v_intervals(Continuity::CN)?,
        );
        // The parameter with fewer spans inside.
        let v_inside = u.len() > v.len();
        let (inner, outer) = if v_inside { (v, u) } else { (u, v) };
        Ok(FaceIntegral {
            surface,
            about,
            left: Cell::new(POINTS),
            v_inside,
            inner,
            outer,
        })
    }

    /// The area of the face, or the flux through it and through the gap to its edges: its share of the solid's volume.
    fn over(&self, face: &Face) -> Answer<Terms<T>> {
        let forward = face.oriented(Orientation::Forward);
        let mut out = Terms::NONE;
        let mut edges = Explorer::find(forward.as_shape(), ShapeEnum::Edge).peekable();
        if edges.peek().is_none() {
            // The whole of its surface.
            for ends in self.outer.windows(2) {
                work::tick();
                out.add(
                    &self.piece(ends[0], ends[1], &|t| self.up_to(self.end(), t), 0)?,
                    1.0,
                );
            }
            return Ok(out);
        }
        let mut vertices = IndexedMapOfShape::new();
        let mut corners: Vec<Corner> = Vec::new();
        for edge in edges {
            work::tick();
            let sign = match edge.orientation() {
                Orientation::Forward => 1.0,
                Orientation::Reversed => -1.0,
                _ => continue,
            };
            let edge = Edge::from_shape_unchecked(edge);
            let (Some(on_face), first, last, _) = tool::curve_on_surface(&edge, &forward) else {
                fail!("a boundary edge has no curve on its face");
            };
            let curve = Geom2dAdaptorCurve::with_bounds(&on_face, first, last)?;
            let ends = self.breaks(&curve)?;
            out.add(&self.along(&curve, &ends)?, sign * self.turn());
            let (from, to) = (first_vertex(&edge, true), last_vertex(&edge, true));
            if from.is_null() || to.is_null() {
                continue;
            }
            let (start, stop) = match sign > 0.0 {
                true => (curve.value(first)?, curve.value(last)?),
                false => (curve.value(last)?, curve.value(first)?),
            };
            let pole = tool::degenerated(&edge);
            if self.about.volume && pole {
                out.add(&self.fan(&curve, &ends, place_of(&from))?, sign);
            } else if self.about.volume {
                let line = BRepAdaptorCurve::new(&edge)?;
                out.add(&self.gap(&curve, &ends, &line)?, sign);
                let mut tips = [
                    line.d0(line.first_parameter())?.xyz(),
                    line.d0(line.last_parameter())?.xyz(),
                ];
                if sign < 0.0 {
                    tips.reverse();
                }
                let (from, to) = (place_of(&from), place_of(&to));
                for corners in [
                    [self.on_surface(start)?, from, tips[0]],
                    [self.on_surface(stop)?, tips[1], to],
                ] {
                    out.add(&Terms::triangle(self.about, corners), 1.0);
                }
            }
            for (vertex, starts) in [(from, true), (to, false)] {
                let at = vertices.add(vertex.as_shape()) - 1;
                corners.resize_with(corners.len().max(at + 1), Corner::default);
                match starts {
                    true => corners[at].starts.push(start),
                    false => corners[at].stops.push(stop),
                }
                corners[at].pole |= pole;
            }
        }
        for (at, corner) in corners.into_iter().enumerate() {
            work::tick();
            let vertex = Vertex::from_shape_unchecked(vertices.find_key(at + 1).clone());
            out.add(&self.jumps(place_of(&vertex), corner)?, 1.0);
        }
        Ok(out)
    }

    /// Along v, a boundary runs once round the face the other way than along u.
    fn turn(&self) -> f64 {
        if self.v_inside {
            -1.0
        } else {
            1.0
        }
    }

    fn end(&self) -> f64 {
        self.inner[self.inner.len() - 1]
    }

    /// `f` over [mid - half, mid + half] by `rule`, and whether the Gauss rule inside it agrees. What they differ by is
    /// in the error (for the normal, what is left of it in the sum over the shape is).
    fn by_rule(
        &self,
        rule: &Rule,
        (mid, half): (f64, f64),
        f: &impl Fn(f64) -> Answer<Terms<T>>,
    ) -> Answer<(Terms<T>, bool)> {
        let (mut kronrod, mut gauss) = (Terms::NONE, Terms::NONE);
        for &[node, weight, inside] in rule {
            work::tick();
            let y = f(mid + half * node)?;
            kronrod.add(&y, weight);
            if inside != 0.0 {
                gauss.add(&y, inside);
            }
        }
        let mut agree = !self.about.volume
            || self.about.open(kronrod.normal - gauss.normal, 0) <= AGREE_NORMAL * kronrod.size[0];
        for k in 0..T {
            work::tick();
            let differ = (kronrod.value[k] - gauss.value[k]).abs();
            kronrod.error[k] += differ;
            agree &= differ <= AGREE * kronrod.size[k];
        }
        Ok((kronrod.times(half), agree))
    }

    /// `f` over [lo, hi], no knot between them.
    fn piece(
        &self,
        lo: f64,
        hi: f64,
        f: &impl Fn(f64) -> Answer<Terms<T>>,
        depth: u32,
    ) -> Answer<Terms<T>> {
        let mid = 0.5 * (lo + hi);
        let place = (mid, 0.5 * (hi - lo));
        if depth == 0 {
            let (out, agree) = self.by_rule(SHORT.get_or_init(|| rule_of(7)), place, f)?;
            if agree {
                return Ok(out);
            }
        }
        let (mut out, agree) = self.by_rule(LONG.get_or_init(|| rule_of(15)), place, f)?;
        if !agree && depth < DEPTH && self.left.get() > 0 {
            out = self.piece(lo, mid, f, depth + 1)?;
            out.add(&self.piece(mid, hi, f, depth + 1)?, 1.0);
        }
        Ok(out)
    }

    fn integrand(&self, inner: f64, outer: f64) -> Answer<Terms<T>> {
        self.left.set(self.left.get() - 1);
        let (u, v) = if self.v_inside {
            (outer, inner)
        } else {
            (inner, outer)
        };
        let d = self.surface.d1(u, v)?;
        let normal = d.d1u.xyz().crossed(d.d1v.xyz());
        let arm = d.p.xyz() - self.about.point;
        let area = normal.modulus();
        Ok(match self.about.volume {
            true => Terms::at(
                self.about,
                arm,
                arm.dot(normal),
                arm.modulus() * area,
                normal,
            ),
            false => Terms::at(self.about, arm, area, area, XYZ::default()),
        })
    }

    /// The integrand along the inner parameter, from its first knot to `end`, at the outer `t`.
    fn up_to(&self, end: f64, t: f64) -> Answer<Terms<T>> {
        let at = |s: f64| self.integrand(s, t);
        let mut out = Terms::NONE;
        let mut from = self.inner[0];
        for &knot in self.inner[1..].iter().take_while(|knot| **knot < end) {
            work::tick();
            out.add(&self.piece(from, knot, &at, 0)?, 1.0);
            from = knot;
        }
        if from != end {
            out.add(&self.piece(from, end, &at, 0)?, 1.0);
        }
        Ok(out)
    }

    fn inner_of(&self, p: Pnt2d) -> f64 {
        if self.v_inside {
            p.y()
        } else {
            p.x()
        }
    }

    fn outer_of(&self, p: Pnt2d) -> f64 {
        if self.v_inside {
            p.x()
        } else {
            p.y()
        }
    }

    /// Where a boundary curve has a knot of its own or crosses one of the surface.
    fn breaks(&self, curve: &Geom2dAdaptorCurve) -> Answer<Vec<f64>> {
        let own = curve.intervals(Continuity::CN)?;
        let mut out = own.clone();
        let line = curve.get_type() == CurveType::Line;
        let steps = if line { 1 } else { 16 };
        for ends in own.windows(2) {
            work::tick();
            let mut lo = ends[0];
            let mut p = curve.value(lo)?;
            for step in 1..=steps {
                work::tick();
                let hi = ends[0] + (ends[1] - ends[0]) * f64::from(step) / f64::from(steps);
                let q = curve.value(hi)?;
                // The knots between the two ends of a step.
                for (knots, of) in [
                    (
                        &self.inner,
                        &(|p| self.inner_of(p)) as &dyn Fn(Pnt2d) -> f64,
                    ),
                    (&self.outer, &|p| self.outer_of(p)),
                ] {
                    let (a, b) = (of(p), of(q));
                    let from = knots.partition_point(|knot| *knot < a.min(b));
                    for &knot in knots[from..].iter().take_while(|knot| **knot <= a.max(b)) {
                        work::tick();
                        if b == knot {
                            out.push(hi);
                        } else if a != knot && line {
                            out.push(lo + (hi - lo) * (knot - a) / (b - a));
                        } else if a != knot {
                            let (mut x, mut y) = (lo, hi);
                            for _ in 0..50 {
                                let mid = 0.5 * (x + y);
                                match (of(curve.value(mid)?) > knot) == (a > knot) {
                                    true => x = mid,
                                    false => y = mid,
                                }
                            }
                            out.push(x);
                        }
                    }
                }
                (lo, p) = (hi, q);
            }
        }
        out.sort_by(f64::total_cmp);
        Ok(out)
    }

    /// `f` along a curve from break to break.
    fn over_all(&self, ends: &[f64], f: &impl Fn(f64) -> Answer<Terms<T>>) -> Answer<Terms<T>> {
        let length = ends[ends.len() - 1] - ends[0];
        let mut out = Terms::NONE;
        for ends in ends
            .windows(2)
            .filter(|ends| ends[1] - ends[0] > 1e-12 * length)
        {
            out.add(&self.piece(ends[0], ends[1], f, 0)?, 1.0);
        }
        Ok(out)
    }

    /// `up_to` along one boundary curve over the outer parameter.
    fn along(&self, curve: &Geom2dAdaptorCurve, ends: &[f64]) -> Answer<Terms<T>> {
        // A curve along the inner parameter has no share but its rounding.
        let still = 1e-14 * (self.outer[self.outer.len() - 1] - self.outer[0])
            / (ends[ends.len() - 1] - ends[0]);
        self.over_all(ends, &|t| {
            let d = curve.d1(t)?;
            let speed = if self.v_inside { d.d1.x() } else { d.d1.y() };
            if speed.abs() <= still {
                return Ok(Terms::NONE);
            }
            Ok(self
                .up_to(self.inner_of(d.p), self.outer_of(d.p))?
                .times(speed))
        })
    }

    /// The place of a boundary curve on the surface at `t`, and its speed there.
    fn boundary(&self, curve: &Geom2dAdaptorCurve, t: f64) -> Answer<(XYZ, XYZ)> {
        let on = curve.d1(t)?;
        let d = self.surface.d1(on.p.x(), on.p.y())?;
        Ok((d.p.xyz(), d.d1u.xyz() * on.d1.x() + d.d1v.xyz() * on.d1.y()))
    }

    /// The flux through the gap between a boundary curve and the curve of its edge: the straight lines from each point
    /// of the one to the point of the other at the same parameter.
    fn gap(
        &self,
        curve: &Geom2dAdaptorCurve,
        ends: &[f64],
        line: &BRepAdaptorCurve,
    ) -> Answer<Terms<T>> {
        let (first, last) = (curve.first_parameter(), curve.last_parameter());
        let start = line.first_parameter();
        let rate = (line.last_parameter() - start) / (last - first);
        let mut ends = ends.to_vec();
        for t in line.intervals(Continuity::CN)? {
            work::tick();
            ends.push((first + (t - start) / rate).max(first).min(last));
        }
        ends.sort_by(f64::total_cmp);
        self.over_all(&ends, &|t| {
            let on = line.d1(start + (t - first) * rate)?;
            Ok(self.across(self.boundary(curve, t)?, (on.p.xyz(), on.d1.xyz() * rate)))
        })
    }

    /// The flux through the straight line from the point p of one curve to the point q of another, which move by dp and
    /// dq. Exact: by the Gauss rule of one point along the line for the volume, of two for the moments.
    fn across(&self, (p, dp): (XYZ, XYZ), (q, dq): (XYZ, XYZ)) -> Terms<T> {
        let (arm, line) = (p - self.about.point, q - p);
        // Most gaps are nothing but the rounding of p and q, so that the rules need not agree on more than 1e-2 * AGREE
        // of these.
        let size = 1e-2 * p.modulus() * arm.modulus() * dp.modulus();
        let at = |s: f64| {
            let normal = line.crossed(dp * (1.0 - s) + dq * s);
            Terms::at(self.about, arm + line * s, arm.dot(normal), size, normal)
        };
        if T == MASS {
            return at(0.5);
        }
        let off = 0.5 / 3f64.sqrt();
        let mut out = Terms::NONE;
        out.add(&at(0.5 - off), 0.5);
        out.add(&at(0.5 + off), 0.5);
        out
    }

    fn on_surface(&self, at: Pnt2d) -> Answer<XYZ> {
        Ok(self.surface.d0(at.x(), at.y())?.xyz())
    }

    /// The flux through the straight lines from a curve on the surface to the point `q`.
    fn fan(&self, curve: &Geom2dAdaptorCurve, ends: &[f64], q: XYZ) -> Answer<Terms<T>> {
        self.over_all(ends, &|t| {
            Ok(self.across(self.boundary(curve, t)?, (q, XYZ::default())))
        })
    }

    /// Whether the surface is one point all the way from `a` to `b`, like at the tip of a cone.
    fn at_a_pole(&self, a: Pnt2d, b: Pnt2d) -> Answer<bool> {
        let there = self.on_surface(a)?;
        for part in [0.2, 0.5, 0.7] {
            let between = Pnt2d::new(
                a.x() + part * (b.x() - a.x()),
                a.y() + part * (b.y() - a.y()),
            );
            if (self.on_surface(between)? - there).modulus() > precision::confusion() {
                return Ok(false);
            }
        }
        Ok(true)
    }

    /// How far apart two points of the boundary at one vertex are, in parts of the surface's parameters; infinite where
    /// they are a turn of a closed surface apart: a boundary once round a cylinder stops there from its start, and that
    /// is no jump.
    fn apart(&self, a: Pnt2d, b: Pnt2d) -> f64 {
        let mut far = 0.0f64;
        for u in [true, false] {
            let range = if u != self.v_inside {
                &self.inner
            } else {
                &self.outer
            };
            let jump = if u { a.x() - b.x() } else { a.y() - b.y() }.abs();
            let part = jump / (range[range.len() - 1] - range[0]);
            if part > 0.25 {
                if let Some(all) = self.surface.geom_surface() {
                    let (u0, u1, v0, v1) = all.bounds();
                    let (closed, turn) = match u {
                        true => (all.is_u_closed() || all.is_u_periodic(), u1 - u0),
                        false => (all.is_v_closed() || all.is_v_periodic(), v1 - v0),
                    };
                    if closed && jump > 0.5 * turn {
                        return f64::INFINITY;
                    }
                }
            }
            far = far.max(part);
        }
        far
    }

    /// The jumps at the vertex `v` from where one boundary curve stops to where the next one starts, the nearest two
    /// first: straight on the surface, which the boundary needs to be closed, and what is open between that and the
    /// vertex.
    fn jumps(&self, v: XYZ, mut at: Corner) -> Answer<Terms<T>> {
        let mut out = Terms::NONE;
        while !at.starts.is_empty() && !at.stops.is_empty() {
            work::tick();
            let (mut least, mut from, mut to) = (f64::INFINITY, 0, 0);
            for (i, stop) in at.stops.iter().enumerate() {
                work::tick();
                for (j, start) in at.starts.iter().enumerate() {
                    work::tick();
                    let mut far = self.apart(*stop, *start);
                    if far.is_infinite() && !at.pole && self.at_a_pole(*stop, *start)? {
                        far = 1.0; // the edge that should lie there is missing
                    }
                    if far < least {
                        (least, from, to) = (far, i, j);
                    }
                }
            }
            if least.is_infinite() {
                break;
            }
            let (p, q) = (at.stops.remove(from), at.starts.remove(to));
            if least <= 1e-9 {
                // Rounding.
                let jump = self.outer_of(q) - self.outer_of(p);
                if jump != 0.0 {
                    let middle = Pnt2d::new(0.5 * (p.x() + q.x()), 0.5 * (p.y() + q.y()));
                    let there = self.up_to(self.inner_of(middle), self.outer_of(middle))?;
                    out.add(&there.times(jump), self.turn());
                }
                continue;
            }
            let line = Line2d::from_pnt_dir(p, Dir2d::new(q.x() - p.x(), q.y() - p.y())?);
            let line = HCurve2d::new(Curve2d::Line(line));
            let length = (q.x() - p.x()).hypot(q.y() - p.y());
            let line = Geom2dAdaptorCurve::with_bounds(&line, 0.0, length)?;
            let ends = self.breaks(&line)?;
            out.add(&self.along(&line, &ends)?, self.turn());
            if self.about.volume {
                out.add(&self.fan(&line, &ends, v)?, 1.0);
            }
        }
        // What is left is a turn apart, without the seam that would close the boundary, or has nothing to go to at all.
        // What the missing edge adds is not known.
        if !at.starts.is_empty() || !at.stops.is_empty() {
            out.error = [UNKNOWN; T];
        }
        Ok(out)
    }
}

fn place_of(vertex: &Vertex) -> XYZ {
    tool::pnt(vertex).xyz()
}

/// The same of a face that has no surface, only triangles.
fn over_triangles<const T: usize>(face: &Face, about: &About) -> Answer<Terms<T>> {
    let (Some(mesh), place) = tool::triangulation(face) else {
        fail!("a face has neither a surface nor triangles");
    };
    let (mesh, place) = (mesh.read(), place.transformation());
    let nodes: Vec<XYZ> = mesh
        .nodes
        .iter()
        .map(|p| p.transformed(place).xyz())
        .collect();
    let mut out = Terms::NONE;
    for triangle in &mesh.triangles {
        work::tick();
        let corners = triangle.map(|n| nodes.get(n.wrapping_sub(1)).copied());
        let [Some(a), Some(b), Some(c)] = corners else {
            fail!("a triangle has a corner that is not there");
        };
        out.add(&Terms::triangle(about, [a, b, c]), 1.0);
    }
    Ok(out)
}

/// The integral over some faces, and the point its moments are taken about.
struct Part<const T: usize> {
    about: About,
    sum: Terms<T>,
}

/// `faces` together: their area or their volume, about the middle of their vertices. What is open counts by its distance
/// from there.
fn together<const T: usize>(faces: Vec<Shape>, volume: bool) -> Answer<Part<T>> {
    let mut corners = Vec::new();
    if volume || T > MASS {
        for vertex in faces
            .iter()
            .flat_map(|face| Explorer::find(face, ShapeEnum::Vertex))
        {
            corners.push(place_of(&Vertex::from_shape_unchecked(vertex)));
        }
    }
    let about = About::middle_of(volume, &corners);
    let mut sum = Terms::NONE;
    for face in faces {
        work::tick();
        // A face with material on both sides or on none bounds no volume.
        let side = match face.orientation() {
            Orientation::Reversed if volume => -1.0,
            Orientation::Internal | Orientation::External if volume => continue,
            _ => 1.0,
        };
        let face = Face::from_shape_unchecked(face);
        let share = match tool::surface(&face).0 {
            Some(_) => FaceIntegral::new(&face, &about)?.over(&face)?,
            None => over_triangles(&face, &about)?,
        };
        sum.add(&share, side);
    }
    for k in 0..T {
        work::tick();
        sum.error[k] += about.open(sum.normal, order_of(k));
    }
    Ok(Part { about, sum })
}

/// Every solid of `s` about its own middle, and the faces outside them together. An error where a face cannot be
/// integrated from knot to knot, such as one whose edge has no curve on it.
fn parts<const T: usize>(s: &Shape, volume: bool) -> Answer<Vec<Part<T>>> {
    let mut out = Vec::new();
    for solid in Explorer::find(s, ShapeEnum::Solid) {
        work::tick();
        out.push(together(
            Explorer::find(&solid, ShapeEnum::Face).collect(),
            volume,
        )?);
    }
    out.push(together(
        Explorer::new(s, ShapeEnum::Face, ShapeEnum::Solid).collect(),
        volume,
    )?);
    let known = |part: &Part<T>| {
        part.sum
            .value
            .iter()
            .chain(&part.sum.error)
            .all(|x| x.is_finite())
    };
    if !out.iter().all(known) {
        fail!("the boundary of a face lacks an edge");
    }
    Ok(out)
}

fn measure(s: &Shape, volume: bool) -> Answer<Integral> {
    if s.is_null() {
        return Ok(Integral::default());
    }
    let Ok(parts) = parts::<MASS>(s, volume) else {
        // The kernel's own, which does not say how far it is off.
        let value = match volume {
            true => volume_properties_eps(s, KERNEL, false, false)?.0.mass(),
            false => surface_properties_eps(s, KERNEL, false)?.0.mass(),
        };
        return Ok(Integral {
            value,
            error: UNKNOWN,
        });
    };
    let mut out = Integral::default();
    for part in &parts {
        work::tick();
        out.value += part.sum.value[0];
        out.error += part.sum.error[0];
    }
    Ok(out)
}

fn properties(s: &Shape, volume: bool) -> Answer<MassProperties> {
    let mut out = MassProperties {
        mass: Integral::default(),
        centre: XYZ::default(),
        centre_error: UNKNOWN,
        inertia: [[0.0; 3]; 3],
        inertia_error: UNKNOWN,
    };
    if s.is_null() {
        return Ok(out);
    }
    let Ok(parts) = parts::<MOMENTS>(s, volume) else {
        let (kernel, _) = match volume {
            true => volume_properties_eps(s, KERNEL, false, false)?,
            false => surface_properties_eps(s, KERNEL, false)?,
        };
        out.mass = Integral {
            value: kernel.mass(),
            error: UNKNOWN,
        };
        out.centre = kernel.centre_of_mass().xyz();
        let inertia = kernel.matrix_of_inertia().to_array();
        out.inertia = from_fn(|i| from_fn(|j| inertia[3 * i + j]));
        return Ok(out);
    };
    let mut first = XYZ::default();
    for Part { about, sum } in &parts {
        work::tick();
        let v = &sum.value;
        out.mass.value += v[0];
        out.mass.error += sum.error[0];
        first += about.point * v[0] + XYZ::new(v[1], v[2], v[3]);
    }
    if out.mass.value.abs() <= out.mass.error {
        out.centre = parts[0].about.point;
        return Ok(out); // nothing that has a middle
    }
    out.centre = first * (1.0 / out.mass.value);
    // Every part moved to there (Steiner), so that far parts do not cancel.
    let (mut first_error, mut second_error) = (0.0, 0.0);
    let mut second = [[0.0; 3]; 3];
    for Part { about, sum } in &parts {
        work::tick();
        let (v, e) = (&sum.value, &sum.error);
        let to = about.point - out.centre;
        let far = to.modulus();
        let to = to.to_array();
        let own = [[v[4], v[7], v[9]], [v[7], v[5], v[8]], [v[9], v[8], v[6]]];
        for i in 0..3 {
            for j in 0..3 {
                second[i][j] +=
                    own[i][j] + v[1 + i] * to[j] + to[i] * v[1 + j] + v[0] * to[i] * to[j];
            }
        }
        let e1 = XYZ::new(e[1], e[2], e[3]).modulus();
        first_error += e1 + e[0] * far;
        second_error +=
            e[4..].iter().copied().fold(0.0, f64::max) + 2.0 * e1 * far + e[0] * far * far;
    }
    out.centre_error = first_error / (out.mass.value.abs() - out.mass.error);
    let trace = second[0][0] + second[1][1] + second[2][2];
    out.inertia = from_fn(|i| from_fn(|j| if i == j { trace } else { 0.0 } - second[i][j]));
    out.inertia_error =
        2.0 * second_error + out.mass.value.abs() * out.centre_error * out.centre_error;
    Ok(out)
}

/// The volume (mm³) that the faces of `s` bound: negative for an inside-out solid, 0 for a null shape. It does not
/// depend on where the shape stands or what stands beside it. A surface that is open has no volume: its error says so.
pub(crate) fn volume_integral(s: &Shape) -> Answer<Integral> {
    measure(s, true)
}

/// The area (mm²) of the faces of `s`. Its error is infinite where the boundary of a face lacks an edge.
pub(crate) fn area_integral(s: &Shape) -> Answer<Integral> {
    measure(s, false)
}

/// The volume with its moments. A shape without volume has no centre: the error of that is infinite.
pub(crate) fn volume_properties(s: &Shape) -> Answer<MassProperties> {
    properties(s, true)
}

/// The area with its moments.
pub(crate) fn area_properties(s: &Shape) -> Answer<MassProperties> {
    properties(s, false)
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;
    use std::sync::Arc;

    use occt_brepbuilder::MakeFace;
    use occt_geom::{BSplineCurve, Curve, HSurface, Surface, SurfaceOfLinearExtrusion};
    use occt_gp::{Dir, Pnt};

    use super::*;
    use crate::context::{empty_ctx, OcctCtx};

    /// #162: the kernel took a spline of degree 5 for one polynomial and said 600 mm², without an error.
    #[test]
    fn a_wall_on_a_spline_of_degree_five_has_the_area_of_its_outline() {
        let (degree, poles) = (5, 300);
        let spans = poles - degree;
        let knots = (0..=spans)
            .map(|k| f64::from(k) / f64::from(spans))
            .collect();
        let mut mults = vec![1; spans as usize + 1];
        mults[0] = degree + 1;
        mults[spans as usize] = degree + 1;
        let pole = |k: i32| {
            Pnt::new(
                60.0 * f64::from(k) / f64::from(poles - 1),
                if k == 80 { 2.0 } else { 0.0 },
                0.0,
            )
        };
        let curve =
            BSplineCurve::new((0..poles).map(pole).collect(), knots, mults, degree, false).unwrap();
        let curve = Arc::new(Curve::from(curve));
        // Chords are too short: by a quarter as much with twice as many.
        let long = |n: i32| {
            let at =
                |k: i32| occt_geom::GeomCurve::d0(&*curve, f64::from(k) / f64::from(n)).unwrap();
            (0..n).map(|k| at(k).distance(&at(k + 1))).sum::<f64>()
        };
        let (coarse, fine) = (long(200_000), long(400_000));
        let area = 10.0 * (fine + (fine - coarse) / 3.0);
        let wall = SurfaceOfLinearExtrusion::new(curve.clone(), Dir::new(0.0, 0.0, 1.0).unwrap());
        let wall: HSurface = Arc::new(Surface::from(wall));
        let face = MakeFace::surface_bounds(&wall, 0.0, 1.0, 0.0, 10.0, 1e-7).unwrap();
        let measured = area_integral(face.face_result().unwrap().as_shape()).unwrap();
        assert!(
            (measured.value - area).abs() < 1e-6,
            "{measured:?} for {area}"
        );
        assert!(measured.error < 1e-6, "{measured:?}");
    }

    /// Bodies with their volumes.
    fn known(ctx: &mut OcctCtx) -> Vec<(&'static str, usize, f64)> {
        let ball = ctx.sphere(20.0).unwrap();
        let block = ctx.box3(30.0, 30.0, 30.0).unwrap();
        let block = ctx.translate(block, -15.0, -15.0, 4.0).unwrap();
        let pin = ctx.cylinder(10.0, 40.0).unwrap();
        let pin = ctx.translate(pin, 0.0, 0.0, -20.0).unwrap();
        let across = ctx.rotate(pin, 1.0, 0.0, 0.0, PI / 2.0).unwrap();
        vec![
            ("a ball", ball, 4000.0 * PI / 3.0),
            // h = 6 of r = 10.
            (
                "the cap of a ball",
                ctx.intersect(ball, block).unwrap(),
                PI * 36.0 * 24.0 / 3.0,
            ),
            (
                "the rest of it",
                ctx.cut(ball, block).unwrap(),
                PI * (4000.0 - 864.0) / 3.0,
            ),
            (
                "a cone",
                ctx.cone(6.0, 2.0, 9.0).unwrap(),
                PI * 9.0 * (36.0 + 12.0 + 4.0) / 3.0,
            ),
            (
                "two pins in common",
                ctx.intersect(pin, across).unwrap(),
                16.0 / 3.0 * 125.0,
            ),
            (
                "two pins",
                ctx.fuse(pin, across).unwrap(),
                2.0 * PI * 25.0 * 40.0 - 16.0 / 3.0 * 125.0,
            ),
        ]
    }

    #[test]
    fn a_volume_lies_within_its_error_wherever_the_body_stands() {
        let mut ctx = empty_ctx();
        let ctx = &mut *ctx.pin_mut();
        for (what, h, volume) in known(ctx) {
            work::tick();
            let turned = ctx.rotate(h, 1.0, 0.3, -0.5, 0.6).unwrap();
            let far = ctx.translate(turned, 900.0, -700.0, 500.0).unwrap();
            for h in [h, turned, far] {
                let s = ctx.at(h).unwrap();
                let measured = volume_integral(s).unwrap();
                // (Rounding is not in the error. The boolean's edges are good to 1e-7.)
                let room = measured.error + 1e-9 * volume;
                assert!(
                    (measured.value - volume).abs() <= room,
                    "{what}: {measured:?} for {volume}"
                );
                assert!(measured.error < 1e-6 * volume, "{what}: {measured:?}");
                assert_eq!(
                    volume_integral(s).unwrap(),
                    measured,
                    "{what}: another time"
                );
                let all = volume_properties(s).unwrap();
                assert!(
                    (all.mass.value - measured.value).abs() <= room,
                    "{what}: {all:?}"
                );
                assert!(all.centre_error < 1e-6, "{what}: {all:?}");
            }
        }
    }
}
