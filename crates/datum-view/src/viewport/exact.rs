//! Exact points of the scene's curves and surfaces.
//!
//! The triangles and polylines on screen are up to 0.05 mm beside the real thing, and `f32`. What
//! one measures from comes from the exact facts in the scene instead: here in closed form, for
//! lines, circles, planes, cylinders, cones, spheres and tori. [`solve`] says [`Solved::Ask`] for
//! everything else, and the kernel answers the same question.

use datum_view_proto::{Curve, PointOn, PointRule, Scene, SectionPlane, Surface, Target};

use super::math::*;

/// Two edges nearer than this (mm) meet. Parts of an assembly are placed with rounding.
const MEET: f64 = 1e-4;

/// Directions closer than this (rad) are parallel.
const PARALLEL: f64 = 1e-9;

const ROUNDS: usize = 40;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Solved {
    At(Vec3),
    /// There is no such point.
    Nowhere,
    /// It has no formula here.
    Ask,
}

impl From<Option<Vec3>> for Solved {
    fn from(p: Option<Vec3>) -> Self {
        p.filter(|p| finite(*p)).map_or(Solved::Nowhere, Solved::At)
    }
}

/// A circle, or the arc that starts at `from` and goes counter-clockwise about `axis`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Circle {
    pub center: Vec3,
    pub axis: Vec3,
    pub radius: f64,
    /// Where an arc begins, and its angle.
    arc: Option<(Vec3, f64)>,
}

impl Circle {
    /// How long it is, mm.
    pub fn length(&self) -> f64 {
        self.radius * self.sweep()
    }

    pub fn sweep(&self) -> f64 {
        self.arc.map_or(std::f64::consts::TAU, |a| a.1)
    }

    /// Whether a point of the whole circle belongs to the arc.
    fn holds(&self, p: Vec3) -> bool {
        let Some((from, sweep)) = self.arc else {
            return true;
        };
        let (a, b) = (sub(from, self.center), sub(p, self.center));
        let angle = dot(cross(a, b), self.axis).atan2(dot(a, b));
        let hair = 1e-9;
        angle.rem_euclid(std::f64::consts::TAU) <= sweep + hair || angle.abs() <= hair
    }

    fn held(&self, points: impl IntoIterator<Item = Vec3>) -> Vec<Vec3> {
        points.into_iter().filter(|p| self.holds(*p)).collect()
    }

    /// The two points in the plane of the circle towards and away from `p`; none from its axis.
    fn towards(&self, p: Vec3) -> Vec<Vec3> {
        let d = sub(p, self.center);
        let flat = along(d, self.axis, -dot(d, self.axis));
        // On the axis every direction is as good, and what is left of `flat` is rounding.
        match unit(flat).filter(|_| length(flat) > 1e-7) {
            Some(u) => [self.radius, -self.radius]
                .map(|r| along(self.center, u, r))
                .into(),
            None => vec![],
        }
    }

    /// The points that lie farthest along X, Y and Z.
    pub fn quadrants(&self) -> Vec<Vec3> {
        let mut out: Vec<Vec3> = Vec::with_capacity(6);
        for k in 0..3 {
            let mut d = [0.0; 3];
            d[k] = 1.0;
            let flat = along(d, self.axis, -dot(d, self.axis));
            // All but along the axis: no point of the circle stands out.
            let Some(u) = unit(flat).filter(|_| length(flat) > 1e-6) else {
                continue;
            };
            for r in [self.radius, -self.radius] {
                let p = along(self.center, u, r);
                if !out.iter().any(|q| length(sub(*q, p)) < 1e-6 * self.radius) {
                    out.push(p);
                }
            }
        }
        self.held(out)
    }

    /// Where a line from `from` touches it. It can only do that in the circle's own plane.
    pub fn tangents(&self, from: Vec3) -> Vec<Vec3> {
        let d = sub(from, self.center);
        let (up, far) = (dot(d, self.axis), length(d));
        if up.abs() > 1e-6 || far <= self.radius * (1.0 + 1e-9) {
            return vec![];
        }
        let Some(u) = unit(along(d, self.axis, -up)) else {
            return vec![];
        };
        let side = cross(self.axis, u);
        let (x, y) = (
            self.radius / far,
            (1.0 - (self.radius / far).powi(2)).sqrt(),
        );
        self.held([y, -y].map(|y| {
            along(
                along(self.center, u, self.radius * x),
                side,
                self.radius * y,
            )
        }))
    }

    /// Where it goes through a plane.
    fn on_plane(&self, plane: &SectionPlane) -> Vec<Vec3> {
        let n = plane.normal;
        let flat = along(n, self.axis, -dot(n, self.axis));
        let steep = length(flat);
        let Some(u) = unit(flat).filter(|_| steep > PARALLEL) else {
            return vec![];
        };
        let h = (plane.offset - dot(n, self.center)) / steep;
        let left = self.radius * self.radius - h * h;
        // Touching it: rounding must not decide whether that is a point.
        if left < -1e-9 * self.radius * self.radius {
            return vec![];
        }
        let w = left.max(0.0).sqrt();
        let (foot, side) = (along(self.center, u, h), cross(self.axis, u));
        self.held([w, -w].map(|w| along(foot, side, w)))
    }
}

/// The circle an edge lies on.
pub fn circle_of(scene: &Scene, edge: u32) -> Option<Circle> {
    let e = scene.edges.get(edge as usize)?;
    let Curve::Circle {
        center,
        axis,
        radius,
        full,
    } = &e.curve
    else {
        return None;
    };
    if *radius <= 0.0 {
        return None;
    }
    let ends = scene.mesh.edge_ends.get(edge as usize);
    Some(Circle {
        center: *center,
        axis: *axis,
        radius: *radius,
        arc: match ends {
            Some(ends) if !full => Some((ends[0], e.length / radius)),
            _ => None,
        },
    })
}

/// Both ends of a straight edge.
pub fn line_of(scene: &Scene, edge: u32) -> Option<[Vec3; 2]> {
    let e = scene.edges.get(edge as usize)?;
    match e.curve {
        Curve::Line { .. } => scene.mesh.edge_ends.get(edge as usize).copied(),
        _ => None,
    }
}

/// Both ends of an edge that has any: a closed one has none.
pub fn ends_of(scene: &Scene, edge: u32) -> Option<[Vec3; 2]> {
    let ends = *scene.mesh.edge_ends.get(edge as usize)?;
    let e = scene.edges.get(edge as usize)?;
    let closed = length(sub(ends[0], ends[1])) <= 1e-9 + 1e-6 * e.length;
    (!closed && e.count > 0).then_some(ends)
}

/// The circle in which a plane cuts a round surface, if it is one.
pub fn cut_circle(surface: &Surface, plane: &SectionPlane) -> Option<Circle> {
    let n = plane.normal;
    let across = |axis: Vec3| length(cross(axis, n)) < PARALLEL;
    // Along the axis from `origin` to the plane.
    let up = |origin: Vec3, axis: Vec3| (plane.offset - dot(n, origin)) / dot(n, axis);
    let (center, radius) = match surface {
        Surface::Cylinder {
            origin,
            axis,
            radius,
            ..
        } if across(*axis) => (along(*origin, *axis, up(*origin, *axis)), *radius),
        Surface::Cone {
            origin,
            axis,
            radius,
            half_angle_deg,
            ..
        } if across(*axis) => {
            let h = up(*origin, *axis);
            let r = radius + h * half_angle_deg.to_radians().tan();
            (along(*origin, *axis, h), r.abs())
        }
        Surface::Sphere { center, radius, .. } => {
            let h = plane.offset - dot(n, *center);
            let r = (radius * radius - h * h).max(0.0).sqrt();
            (along(*center, n, h), r)
        }
        _ => return None,
    };
    (radius > 1e-6).then_some(Circle {
        center,
        axis: n,
        radius,
        arc: None,
    })
}

/// How far `p` is from a surface (negative on the side of its axis or middle), and the
/// direction in which that grows. `None` for a free-form surface, and where there is no one
/// direction.
fn field(surface: &Surface, p: Vec3) -> Option<(f64, Vec3)> {
    match surface {
        Surface::Plane { origin, normal } => Some((dot(sub(p, *origin), *normal), *normal)),
        Surface::Cylinder {
            origin,
            axis,
            radius,
            ..
        } => {
            let out = off_axis(p, *origin, *axis);
            Some((length(out) - radius, unit(out)?))
        }
        Surface::Cone {
            origin,
            axis,
            radius,
            half_angle_deg,
            ..
        } => {
            let out = off_axis(p, *origin, *axis);
            let (s, c) = half_angle_deg.to_radians().sin_cos();
            let wall = radius + dot(sub(p, *origin), *axis) * s / c;
            // Beyond the tip the cone goes on with a negative radius.
            let (rho, u) = (length(out).copysign(wall), unit(out)?);
            let u = scale(u, 1.0_f64.copysign(wall));
            Some(((rho - wall) * c, along(scale(u, c), *axis, -s)))
        }
        Surface::Sphere { center, radius, .. } => {
            let out = sub(p, *center);
            Some((length(out) - radius, unit(out)?))
        }
        Surface::Torus {
            center,
            axis,
            major_radius,
            minor_radius,
        } => {
            let ring = along(*center, unit(off_axis(p, *center, *axis))?, *major_radius);
            let out = sub(p, ring);
            Some((length(out) - minor_radius, unit(out)?))
        }
        Surface::Other { .. } => None,
    }
}

/// The direction out of the surface at a point of it. `None` for a free-form surface, and on an
/// axis.
pub fn normal(surface: &Surface, p: Vec3) -> Option<Vec3> {
    field(surface, p).map(|(_, up)| up)
}

/// Whether [`field`] knows this kind of surface.
pub fn has_formula(surface: &Surface) -> bool {
    !matches!(surface, Surface::Other { .. })
}

fn off_axis(p: Vec3, origin: Vec3, axis: Vec3) -> Vec3 {
    let d = sub(p, origin);
    along(d, axis, -dot(d, axis))
}

/// Straight down to the surface.
fn onto(surface: &Surface, mut p: Vec3) -> Option<Vec3> {
    // Once is enough but for rounding.
    for _ in 0..3 {
        let (f, g) = field(surface, p)?;
        p = along(p, g, -f);
    }
    Some(p)
}

/// Where a line of sight meets the surface, from a point of the mesh it meets. Where it only
/// grazes the surface: the nearest point of that.
pub fn under(surface: &Surface, dir: Vec3, near: Vec3) -> Option<Vec3> {
    let mut p = near;
    for _ in 0..ROUNDS {
        let (f, g) = field(surface, p)?;
        let steep = dot(g, dir);
        if steep.abs() < 0.02 {
            break;
        }
        let step = -f / steep;
        p = along(p, dir, step);
        if step.abs() < 1e-11 * (1.0 + length(p)) {
            return Some(p);
        }
    }
    onto(surface, near)
}

/// A point of the line along which the plane cuts the surface, close to `near`.
fn onto_both(surface: &Surface, plane: &SectionPlane, near: Vec3) -> Option<Vec3> {
    let n = plane.normal;
    let mut p = near;
    for _ in 0..ROUNDS {
        let (f, g) = field(surface, p)?;
        let h = dot(n, p) - plane.offset;
        // The smallest step that puts both right.
        let gn = dot(g, n);
        let det = 1.0 - gn * gn;
        if det < 1e-12 {
            return None;
        }
        let (a, b) = ((f - gn * h) / det, (h - gn * f) / det);
        p = along(along(p, g, -a), n, -b);
        if a.abs() + b.abs() < 1e-11 * (1.0 + length(p)) {
            return Some(p);
        }
    }
    None
}

/// The foot of a perpendicular from `from` on that line.
fn foot_on_both(surface: &Surface, plane: &SectionPlane, from: Vec3, near: Vec3) -> Option<Vec3> {
    let way = |p: Vec3| unit(cross(field(surface, p)?.1, plane.normal));
    let mut p = onto_both(surface, plane, near)?;
    for _ in 0..ROUNDS {
        let t = way(p)?;
        let r = sub(p, from);
        // How the direction of the line turns, from a point a little further along.
        let hair = 1e-4;
        let next = way(onto_both(surface, plane, along(p, t, hair))?)?;
        let slope = 1.0 + dot(r, scale(sub(next, t), 1.0 / hair));
        if slope.abs() < 1e-9 {
            return None;
        }
        // Not over the far side at once, where the line turned back.
        let reach = 0.5 * length(r) + 1e-3;
        let step = (-dot(r, t) / slope).clamp(-reach, reach);
        p = onto_both(surface, plane, along(p, t, step))?;
        if step.abs() < 1e-11 * (1.0 + length(p)) {
            return Some(p);
        }
    }
    None
}

/// Every foot of a perpendicular from `from`.
fn feet(surface: &Surface, from: Vec3) -> Vec<Vec3> {
    let round = |center: Vec3, out: Vec3, r: f64| match unit(out).filter(|_| length(out) > 1e-7) {
        Some(u) => [r, -r].map(|r| along(center, u, r)).to_vec(),
        None => vec![],
    };
    match surface {
        Surface::Plane { origin, normal } => {
            vec![along(from, *normal, -dot(sub(from, *origin), *normal))]
        }
        Surface::Cylinder {
            origin,
            axis,
            radius,
            ..
        } => {
            let out = off_axis(from, *origin, *axis);
            round(sub(from, out), out, *radius)
        }
        Surface::Sphere { center, radius, .. } => round(*center, sub(from, *center), *radius),
        Surface::Cone {
            origin,
            axis,
            radius,
            half_angle_deg,
            ..
        } => {
            let out = off_axis(from, *origin, *axis);
            let Some(u) = unit(out).filter(|_| length(out) > 1e-7) else {
                return vec![];
            };
            let (s, c) = half_angle_deg.to_radians().sin_cos();
            // On the line of the cone on this side of the axis, and on the one opposite.
            [1.0, -1.0]
                .into_iter()
                .filter_map(|side| {
                    let at = along(*origin, u, side * radius);
                    let way = along(scale(*axis, c), u, side * s);
                    let p = along(at, way, dot(sub(from, at), way));
                    // Beyond the tip is the other half, which no face has.
                    (dot(sub(p, *origin), scale(u, side)) >= 0.0).then_some(p)
                })
                .collect()
        }
        Surface::Torus {
            center,
            axis,
            major_radius,
            minor_radius,
        } => {
            let Some(u) = unit(off_axis(from, *center, *axis)) else {
                return vec![];
            };
            [*major_radius, -*major_radius]
                .into_iter()
                .flat_map(|r| {
                    let ring = along(*center, u, r);
                    round(ring, sub(from, ring), *minor_radius)
                })
                .collect()
        }
        Surface::Other { .. } => vec![],
    }
}

fn nearest(points: impl IntoIterator<Item = Vec3>, near: Vec3) -> Option<Vec3> {
    let far = |p: &Vec3| length(sub(*p, near));
    points.into_iter().min_by(|a, b| far(a).total_cmp(&far(b)))
}

/// The plane with a normal of length 1.
fn even(plane: &SectionPlane) -> Option<SectionPlane> {
    let l = length(plane.normal);
    Some(SectionPlane {
        normal: unit(plane.normal)?,
        offset: plane.offset / l,
    })
}

/// The point a question means, or who can tell.
pub fn solve(scene: &Scene, q: &PointOn) -> Solved {
    match q.on {
        Target::Edge { edge } => on_edge(scene, edge, &q.rule, q.near),
        Target::Face { face } => match scene.faces.get(face as usize) {
            Some(f) => on_face(&f.surface, &q.rule, q.near),
            None => Solved::Nowhere,
        },
        _ => Solved::Nowhere,
    }
}

fn on_face(s: &Surface, rule: &PointRule, near: Vec3) -> Solved {
    if !has_formula(s) {
        return Solved::Ask;
    }
    // A walk that does not arrive (a plane that only touches a cylinder) is left to the kernel,
    // which says why.
    let walked = |p: Option<Vec3>| p.map_or(Solved::Ask, Solved::At);
    match rule {
        PointRule::Nearest => onto(s, near).into(),
        // The nearest point is the foot of a perpendicular from there.
        PointRule::OnPlane { plane } => {
            walked(even(plane).and_then(|p| foot_on_both(s, &p, near, near)))
        }
        PointRule::Foot { from } => nearest(feet(s, *from), near).into(),
        PointRule::FootOnPlane { from, plane } => {
            walked(even(plane).and_then(|p| foot_on_both(s, &p, *from, near)))
        }
        PointRule::Middle | PointRule::Crossing { .. } => Solved::Nowhere,
    }
}

fn on_edge(scene: &Scene, edge: u32, rule: &PointRule, near: Vec3) -> Solved {
    if let Some(line) = line_of(scene, edge) {
        return on_line(scene, line, rule, near);
    }
    let Some(c) = circle_of(scene, edge) else {
        let known = scene.edges.get(edge as usize).is_some();
        return if known { Solved::Ask } else { Solved::Nowhere };
    };
    match rule {
        PointRule::Nearest => {
            let on = c.towards(near).first().copied().filter(|p| c.holds(*p));
            match (on, ends_of(scene, edge)) {
                (Some(p), _) => Solved::At(p),
                (None, Some(ends)) => nearest(ends, near).into(),
                (None, None) => Solved::Nowhere,
            }
        }
        PointRule::Middle => match c.arc {
            Some((from, sweep)) => {
                let out = sub(from, c.center);
                let (s, w) = (0.5 * sweep).sin_cos();
                let turned = along(scale(out, w), cross(c.axis, out), s);
                Solved::At(add(c.center, turned))
            }
            // All the way round there is no middle.
            None => Solved::Nowhere,
        },
        PointRule::OnPlane { plane } => {
            nearest(even(plane).map_or(vec![], |p| c.on_plane(&p)), near).into()
        }
        PointRule::Foot { from } => nearest(c.held(c.towards(*from)), near).into(),
        PointRule::FootOnPlane { .. } => Solved::Nowhere,
        PointRule::Crossing { edge: other } => {
            if let Some(line) = line_of(scene, *other) {
                line_and_circle(line, &c, near).into()
            } else if let Some(d) = circle_of(scene, *other) {
                circles(&c, &d, near).into()
            } else {
                Solved::Ask
            }
        }
    }
}

fn on_line(scene: &Scene, [a, b]: [Vec3; 2], rule: &PointRule, near: Vec3) -> Solved {
    let d = sub(b, a);
    let len2 = dot(d, d);
    if len2 <= 0.0 {
        return Solved::Nowhere;
    }
    // A hair beyond an end is still the end.
    let hair = 1e-9 + 1e-9 / len2.sqrt();
    let inside = |t: f64| {
        (-hair..=1.0 + hair)
            .contains(&t)
            .then(|| along(a, d, t.clamp(0.0, 1.0)))
    };
    let share = |p: Vec3| dot(sub(p, a), d) / len2;
    match rule {
        PointRule::Nearest => Solved::At(along(a, d, share(near).clamp(0.0, 1.0))),
        PointRule::Middle => Solved::At(lerp(a, b, 0.5)),
        PointRule::OnPlane { plane } => {
            let h = [a, b].map(|p| dot(plane.normal, p) - plane.offset);
            match h[0] == h[1] {
                true => Solved::Nowhere,
                false => inside(h[0] / (h[0] - h[1])).into(),
            }
        }
        PointRule::Foot { from } => inside(share(*from)).into(),
        PointRule::FootOnPlane { .. } => Solved::Nowhere,
        PointRule::Crossing { edge } => {
            if let Some(line) = line_of(scene, *edge) {
                lines([a, b], line).into()
            } else if let Some(c) = circle_of(scene, *edge) {
                line_and_circle([a, b], &c, near).into()
            } else {
                Solved::Ask
            }
        }
    }
}

fn lines([a, b]: [Vec3; 2], [p, q]: [Vec3; 2]) -> Option<Vec3> {
    let (d, e, r) = (sub(b, a), sub(q, p), sub(a, p));
    let (dd, ee, de) = (dot(d, d), dot(e, e), dot(d, e));
    let det = dd * ee - de * de;
    // Along each other: they meet nowhere, or all along.
    if det <= 1e-16 * dd * ee {
        return None;
    }
    let s = (de * dot(e, r) - ee * dot(d, r)) / det;
    let t = (dd * dot(e, r) - de * dot(d, r)) / det;
    let (x, y) = (along(a, d, s), along(p, e, t));
    let within = |t: f64, l2: f64| (-MEET..=l2.sqrt() + MEET).contains(&(t * l2.sqrt()));
    (within(s, dd) && within(t, ee) && length(sub(x, y)) <= MEET).then(|| lerp(x, y, 0.5))
}

fn line_and_circle([a, b]: [Vec3; 2], c: &Circle, near: Vec3) -> Option<Vec3> {
    let d = unit(sub(b, a))?;
    let l = length(sub(b, a));
    let steep = dot(d, c.axis);
    let high = dot(sub(a, c.center), c.axis);
    // Through the plane of the circle, or lying in it.
    let at: Vec<f64> = if steep.abs() > 1e-6 {
        vec![-high / steep]
    } else if high.abs() <= MEET {
        let mid = dot(sub(c.center, a), d);
        let off = length(sub(along(a, d, mid), c.center));
        let half = (c.radius * c.radius - off * off).max(0.0).sqrt();
        vec![mid - half, mid + half]
    } else {
        vec![]
    };
    let met = at
        .into_iter()
        .filter(|t| (-MEET..=l + MEET).contains(t))
        .filter_map(|t| {
            let p = along(a, d, t);
            let q = *c.towards(p).first()?;
            (length(sub(p, q)) <= MEET && c.holds(q)).then(|| lerp(p, q, 0.5))
        });
    nearest(met, near)
}

fn circles(c: &Circle, d: &Circle, near: Vec3) -> Option<Vec3> {
    let on_both = |p: &Vec3| {
        let other = d.towards(*p).first().copied();
        other.is_some_and(|q| length(sub(*p, q)) <= MEET && d.holds(q))
    };
    if length(cross(c.axis, d.axis)) > 1e-6 {
        let plane = SectionPlane {
            normal: d.axis,
            offset: dot(d.axis, d.center),
        };
        return nearest(c.on_plane(&plane).into_iter().filter(on_both), near);
    }
    // In one plane: on the line square to the one between the middles.
    let between = sub(d.center, c.center);
    let far = length(between);
    let u = unit(between)?;
    let x = (far * far + c.radius * c.radius - d.radius * d.radius) / (2.0 * far);
    let y = (c.radius * c.radius - x * x).max(0.0).sqrt();
    let side = cross(c.axis, u);
    let both = [y, -y].map(|y| along(along(c.center, u, x), side, y));
    nearest(c.held(both).into_iter().filter(on_both), near)
}
