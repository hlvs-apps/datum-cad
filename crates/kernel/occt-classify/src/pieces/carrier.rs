//! How far a piece is from a whole plane, cylinder, cone, ball or ring.
//!
//! Two walls that are as near all along (a pin in its hole, a ball in its socket) bend alike. Each piece on its own only
//! knows how much it is bent, and so two of them are told apart only when they are tiny. The distance from a surface with a
//! formula changes by what both bends differ.

use occt_geom::Surface;
use occt_gp::{Ax3, Vec3};
use occt_topo::Location;

use super::body::{Node, Piece};
use super::vec3::{along, dot, length, sub, times, Move, V};

/// A surface of which every point in space knows how far it is.
#[derive(Clone, Copy, Debug)]
pub enum Carrier {
    /// Through the point, square to the direction.
    Plane(V, V),
    /// Around the point.
    Ball(V, f64),
    /// Around the line.
    Cylinder(V, V, f64),
    /// Around the line, with this radius where the line starts, and the slope of the wall (sine and cosine).
    Cone(V, V, f64, [f64; 2]),
    /// Around the line, and around a circle of the first radius in the plane through its start.
    Ring(V, V, f64, f64),
}

/// The distance of a point, less than 0 on the inner side; which way it grows; and how that turns: by 1 over the length for
/// each direction, which are square to each other. Nothing at the middle of the surface.
struct Seen {
    distance: f64,
    way: V,
    turns: [(V, f64); 2],
    /// Over ways that are short against this (mm) all of that holds nearly.
    scale: f64,
}

impl Carrier {
    pub fn new(s: &Surface, place: &Location) -> Option<Carrier> {
        let place = Move::new(place.transformation());
        let frame = |a: &Ax3| {
            let p = a.location();
            let d = Vec3::from_dir(a.direction());
            (place.point([p.x(), p.y(), p.z()]), place.turned([d.x(), d.y(), d.z()]))
        };
        Some(match s {
            Surface::Plane(p) => {
                let (p, z) = frame(p.position());
                Carrier::Plane(p, z)
            }
            Surface::Sphere(b) => Carrier::Ball(frame(b.position()).0, b.radius()),
            Surface::Cylinder(c) => {
                let (p, z) = frame(c.position());
                Carrier::Cylinder(p, z, c.radius())
            }
            Surface::Cone(c) => {
                let (p, z) = frame(c.position());
                let (sin, cos) = c.semi_angle().sin_cos();
                Carrier::Cone(p, z, c.ref_radius(), [sin, cos])
            }
            Surface::Torus(t) => {
                let (p, z) = frame(t.position());
                Carrier::Ring(p, z, t.major_radius(), t.minor_radius())
            }
            Surface::RectangularTrimmed(t) => return Carrier::new(t.basis_surface(), &Location::default()).map(|c| c.moved(&place)),
            _ => return None,
        })
    }

    fn moved(self, by: &Move) -> Carrier {
        let (p, z) = (|p: V| by.point(p), |z: V| by.turned(z));
        match self {
            Carrier::Plane(a, d) => Carrier::Plane(p(a), z(d)),
            Carrier::Ball(a, r) => Carrier::Ball(p(a), r),
            Carrier::Cylinder(a, d, r) => Carrier::Cylinder(p(a), z(d), r),
            Carrier::Cone(a, d, r, slope) => Carrier::Cone(p(a), z(d), r, slope),
            Carrier::Ring(a, d, r, tube) => Carrier::Ring(p(a), z(d), r, tube),
        }
    }

    fn seen(&self, q: V) -> Option<Seen> {
        // From the axis: how far, which way, and round it.
        let around = |p: V, z: V| {
            let out = sub(q, p);
            let high = dot(out, z);
            let out = along(out, -high, z);
            let far = length(out);
            (far > 1e-9).then(|| {
                let out = times(out, 1.0 / far);
                (far, high, out, super::vec3::cross(z, out))
            })
        };
        Some(match *self {
            Carrier::Plane(p, n) => {
                Seen { distance: dot(sub(q, p), n), way: n, turns: [([0.0; 3], 0.0); 2], scale: f64::INFINITY }
            }
            Carrier::Ball(p, r) => {
                let out = sub(q, p);
                let far = length(out);
                if far <= 1e-9 {
                    return None;
                }
                let way = times(out, 1.0 / far);
                // Any two directions square to that.
                let k = (0..3).min_by(|&i, &j| way[i].abs().total_cmp(&way[j].abs())).unwrap_or(0);
                let mut other = [0.0; 3];
                other[k] = 1.0;
                let u = super::vec3::cross(way, other);
                let u = times(u, 1.0 / length(u));
                Seen { distance: far - r, way, turns: [(u, 1.0 / far), (super::vec3::cross(way, u), 1.0 / far)], scale: far }
            }
            Carrier::Cylinder(p, z, r) => {
                let (far, _, out, round) = around(p, z)?;
                Seen { distance: far - r, way: out, turns: [(round, 1.0 / far), ([0.0; 3], 0.0)], scale: far }
            }
            Carrier::Cone(p, z, r, [sin, cos]) => {
                let (far, high, out, round) = around(p, z)?;
                // (Beyond the tip that is the distance from the line of the wall, and the tip is farther.)
                let way = along(times(out, cos), -sin, z);
                let distance = (far - r) * cos - high * sin;
                Seen { distance, way, turns: [(round, cos / far), ([0.0; 3], 0.0)], scale: far }
            }
            Carrier::Ring(p, z, r, tube) => {
                let (far, high, out, round) = around(p, z)?;
                let from_circle = (far - r).hypot(high);
                if from_circle <= 1e-9 {
                    return None;
                }
                let (c, s) = ((far - r) / from_circle, high / from_circle);
                let way = along(times(out, c), s, z);
                let over = along(times(out, -s), c, z);
                let turns = [(round, c / far), (over, 1.0 / from_circle)];
                Seen { distance: from_circle - tube, way, turns, scale: far.min(from_circle) }
            }
        })
    }

    /// No point of the piece is nearer to this surface than what comes back. `to`: from the frame of the piece into that of
    /// this one.
    pub fn least(&self, node: &Node, piece: &Piece, point: impl Fn(V) -> V, turned: impl Fn(V) -> V, limit: f64) -> f64 {
        let Some(seen) = self.seen(point(node.centre)) else { return 0.0 };
        let far = seen.distance.abs();
        let reach = node.reach;
        if far < limit || reach > 0.25 * seen.scale {
            return 0.0;
        }
        let side = seen.distance.signum();
        let axes = [0, 1].map(|k| if k < node.count { turned(node.axes[k]) } else { [0.0; 3] });
        let slope: f64 = axes.iter().map(|a| dot(seen.way, *a).abs()).sum();
        // How the distance is bent along the piece: by its own bend, and by that of this surface.
        let bent = |k: usize, i: usize, j: usize| {
            let own = dot(seen.way, turned(piece.second[k]));
            let other: f64 = seen.turns.iter().map(|(d, turn)| turn * dot(*d, axes[i]) * dot(*d, axes[j])).sum();
            side * (own + other)
        };
        let bent = [bent(0, 0, 0), bent(1, 0, 1), bent(2, 1, 1)];
        let falls = 0.5 * (-bent[0]).max(0.0) + bent[1].abs() + 0.5 * (-bent[2]).max(0.0);
        // What that leaves out: how the bend of the piece changes, and the terms of the third order. The turns of the way are
        // no more than 1 over the scale, and theirs no more than 3 over its square.
        let [uu, uv, vv] = piece.bend.change;
        let turn = seen.turns.iter().map(|t| t.1.abs()).fold(0.0, f64::max);
        let near = seen.scale - reach;
        let rest = 0.5 * uu + uv + 0.5 * vv + turn * (reach * node.off + 0.5 * node.off * node.off) + 0.5 * reach.powi(3) / (near * near);
        far - slope - falls - rest
    }
}
