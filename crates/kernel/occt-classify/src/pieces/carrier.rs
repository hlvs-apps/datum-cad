//! How far a piece is from a whole plane, cylinder, cone, ball or ring.
//!
//! Two walls that are as near all along (a pin in its hole, a ball in its socket) bend alike. Each piece on its own only
//! knows how much it is bent, and so two of them are told apart only when they are tiny. The distance from a surface with a
//! formula changes by what both bends differ.

use occt_geom::Surface;
use occt_gp::{Ax3, Vec3};
use occt_topo::Location;

use super::body::{Node, Piece, Sheet};
use super::geometry::{At, Jet, UNSEEN};
use crate::Result;
use super::vec3::{add, along, cross, dot, length, sub, times, Move, V};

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
pub struct Seen {
    distance: f64,
    way: V,
    turns: [(V, f64); 2],
    /// Over ways that are short against this (mm) all of that holds nearly.
    scale: f64,
}

/// The way from the frame of one body into that of the other, or back.
pub enum Side<'a> {
    There(&'a Move),
    Back(&'a Move),
}

impl Side<'_> {
    fn point(&self, p: V) -> V {
        match self {
            Side::There(m) => m.point(p),
            Side::Back(m) => m.point_back(p),
        }
    }
    fn turned(&self, v: V) -> V {
        match self {
            Side::There(m) => m.turned(v),
            Side::Back(m) => m.turned_back(v),
        }
    }
}

/// The corners of a piece, or the ends of one of a curve.
fn ends(piece: &Piece) -> &'static [At] {
    if piece.half[1] > 0.0 { &[[-1.0, -1.0], [1.0, -1.0], [-1.0, 1.0], [1.0, 1.0]] } else { &[[-1.0, 0.0], [1.0, 0.0]] }
}

/// How a piece leans against something.
#[derive(Clone, Copy, Debug)]
pub struct Lean {
    /// The sines of the least and of the largest angle between the two within the piece.
    pub least: f64,
    pub most: f64,
    /// Across which parameter to cut the piece to bring them together.
    pub across: usize,
}

impl Lean {
    fn unknown(across: usize) -> Lean {
        Lean { least: 0.0, most: f64::INFINITY, across }
    }

    /// From how much the piece moves away from the other over half of its parameter `k`: in its middle, and what is to add to
    /// that or to take away from it elsewhere, first by that parameter itself and then by the other one.
    fn new(node: &Node, piece: &Piece, slope: impl Fn(usize) -> [f64; 3]) -> Lean {
        let (mut level, mut room) = ([0.0; 2], 1.0);
        let (mut change, mut cut) = ([0.0; 2], [0.0; 2]);
        for k in 0..node.count.min(2) {
            let (size, own) = (length(node.axes[k]), piece.bend.turn(k));
            if own >= size {
                return Lean::unknown(piece.across_the_turn(node));
            }
            let [middle, own_rest, other_rest] = slope(k).map(|x| x / (size - own));
            (level[k], change[k]) = (middle, own_rest + other_rest);
            cut[k] += own_rest;
            cut[1 - k] += other_rest;
            room -= own / size;
        }
        // (The two ways along the parameters need not be square to each other.)
        if node.count == 2 {
            room += length(cross(node.axes[0], node.axes[1])) / (length(node.axes[0]) * length(node.axes[1])) - 1.0;
        }
        if room <= 0.0 {
            return Lean::unknown(piece.across_the_turn(node));
        }
        let least = f64::max(level[0] - 2.0 * change[0], level[1] - 2.0 * change[1]).max(0.0) * room;
        Lean { least, most: (level[0] + level[1] + change[0] + change[1]) / room, across: usize::from(node.count == 2 && cut[1] > cut[0]) }
    }
}

impl Seen {
    /// The surface around the place nearest to `p`, sought from the middle of `piece`, one of this `sheet`, up to `wide` times
    /// its size from there. (Past an end of the sheet the surface goes on: what holds for that holds for the piece.)
    pub fn around(sheet: &Sheet, piece: &Piece, wide: f64, p: V) -> Result<Option<Seen>> {
        if sheet.geometry.parameters() != 2 {
            return Ok(None);
        }
        let mut at = piece.middle;
        let mut foot = None;
        for _ in 0..10 {
            let Ok(jet) = sheet.geometry.jet(at) else { return Ok(None) };
            let from = sub(jet.p, p);
            let [u, v] = jet.d;
            let (g, h) = (dot(from, u), dot(from, v));
            let (a, b, c) = (dot(u, u) + dot(from, jet.dd[0]), dot(u, v) + dot(from, jet.dd[1]), dot(v, v) + dot(from, jet.dd[2]));
            let det = a * c - b * b;
            if !(a > 0.0 && det > 1e-3 * dot(u, u) * dot(v, v)) {
                return Ok(None);
            }
            let step = [(b * h - c * g) / det, (b * g - a * h) / det];
            at = [at[0] + step[0], at[1] + step[1]];
            if (0..2).any(|k| (at[k] - piece.middle[k]).abs() > wide * piece.half[k]) {
                return Ok(None);
            }
            if step[0].abs() * length(u) + step[1].abs() * length(v) < 1e-9 {
                foot = Some(jet);
                break;
            }
        }
        let Some(jet) = foot else { return Ok(None) };
        let [u, v] = jet.d;
        let square = cross(u, v);
        let (lu, area) = (length(u), length(square));
        let way = times(square, 1.0 / area);
        let distance = dot(sub(p, jet.p), way);
        // The bends of the surface towards `way` for the directions `x` along `u` and `y` square to it.
        let (x, y) = (times(u, 1.0 / lu), cross(way, times(u, 1.0 / lu)));
        let [l, m, n] = jet.dd.map(|dd| dot(dd, way));
        let (along, over) = (dot(v, x), area / lu);
        let (xx, xy) = (l / (lu * lu), (m - l * along / lu) / (lu * over));
        let yy = (n - 2.0 * m * along / lu + l * along * along / (lu * lu)) / (over * over);
        let angle = 0.5 * (2.0 * xy).atan2(xx - yy);
        let (sin, cos) = angle.sin_cos();
        let one = (add(times(x, cos), times(y, sin)), xx * cos * cos + 2.0 * xy * sin * cos + yy * sin * sin);
        let other = (add(times(y, cos), times(x, -sin)), xx * sin * sin - 2.0 * xy * sin * cos + yy * cos * cos);
        if [one.1, other.1].iter().any(|bend| 1.0 - bend * distance < 0.25) {
            return Ok(None);
        }
        let turns = [one, other].map(|(way, bend)| (way, -bend / (1.0 - bend * distance)));
        let steepest = turns[0].1.abs().max(turns[1].1.abs());
        Ok(Some(Seen { distance, way, turns, scale: 1.0 / steepest.max(1e-300) }))
    }

    /// The second derivatives of the distance along something with these derivatives (by `uu`, `uv`, `vv`): by its own bend, and
    /// by that of the surface.
    fn bends(&self, d: [V; 2], dd: [V; 3]) -> [f64; 3] {
        let bent = |k: usize, i: usize, j: usize| {
            let other: f64 = self.turns.iter().map(|(way, turn)| turn * dot(*way, d[i]) * dot(*way, d[j])).sum();
            dot(self.way, dd[k]) + other
        };
        [bent(0, 0, 0), bent(1, 0, 1), bent(2, 1, 1)]
    }

    /// The same at a place of `piece`, from another frame.
    fn bends_at(&self, jet: &Jet, piece: &Piece, place: &Side) -> [f64; 3] {
        let [a, b] = piece.half;
        let d = [times(place.turned(jet.d[0]), a), times(place.turned(jet.d[1]), b)];
        let dd = [a * a, a * b, b * b];
        self.bends(d, [0, 1, 2].map(|k| times(place.turned(jet.dd[k]), dd[k])))
    }

    /// Whether no point of the `piece` of the sheet `on` is nearer than `limit` to the piece `other` of the sheet `to`. How the
    /// distance is bent is taken from the middle and the ends, with room for what lies between them, like the bends of the
    /// pieces. `place`: from the frame of the one into that of the other.
    pub fn is_beside(on: &Sheet, node: &Node, piece: &Piece, to: &Sheet, other: (&Node, &Piece), place: &Side, limit: f64) -> Result<bool> {
        let wide = 3.0 * (1.0 + node.reach / other.0.reach.max(1e-300));
        let Some(seen) = Seen::around(to, other.1, wide, place.point(node.centre))? else { return Ok(false) };
        if seen.distance.abs() < limit || node.reach.max(0.5 * other.0.reach) > 0.25 * seen.scale {
            return Ok(false);
        }
        let side = seen.distance.signum();
        let axes = [0, 1].map(|k| if k < node.count { place.turned(node.axes[k]) } else { [0.0; 3] });
        let slope: f64 = axes.iter().map(|a| dot(seen.way, *a).abs()).sum();
        let bent = seen.bends(axes, piece.second.map(|v| place.turned(v))).map(|b| side * b);
        let least = |change: [f64; 3]| {
            let falls = 0.5 * (change[0] - bent[0]).max(0.0) + bent[1].abs() + change[1] + 0.5 * (change[2] - bent[2]).max(0.0);
            seen.distance.abs() - slope - falls
        };
        if least([0.0; 3]) < limit {
            return Ok(false);
        }
        let mut change = [0.0f64; 3];
        for end in ends(piece) {
            let jet = on.geometry.jet([0, 1].map(|k| piece.middle[k] + end[k] * piece.half[k]))?;
            let Some(there) = Seen::around(to, other.1, wide, place.point(jet.p))? else { return Ok(false) };
            if side * there.distance < limit {
                return Ok(false);
            }
            let now = there.bends_at(&jet, piece, place);
            for k in 0..3 {
                change[k] = change[k].max(UNSEEN * (side * now[k] - bent[k]).abs());
            }
        }
        Ok(least(change) >= limit)
    }

    /// How the piece leans against the surface. `turned`: from the frame of the piece into that of the surface.
    fn lean(&self, node: &Node, piece: &Piece, turned: impl Fn(V) -> V) -> Lean {
        let reach = node.reach;
        if reach > 0.25 * self.scale {
            return Lean::unknown(piece.across(node, false));
        }
        // How the distance changes along each parameter: in the middle, by the bends, and by what those leave out.
        let axes = [0, 1].map(|k| if k < node.count { turned(node.axes[k]) } else { [0.0; 3] });
        let bent = self.bends(axes, piece.second.map(turned));
        let turn = self.turns.iter().map(|t| t.1.abs()).fold(0.0, f64::max);
        let part = reach / (self.scale - reach);
        Lean::new(node, piece, |k| {
            let (size, own) = (length(axes[k]), piece.bend.turn(k));
            let change = piece.bend.change;
            let rest = turn * (reach * own + node.off * size) + 1.5 * part * part * (size + own);
            [dot(self.way, axes[k]).abs(), bent[2 * k].abs() + change[2 * k] + rest, bent[1].abs() + change[1]]
        })
    }

    /// The same for the surface around the piece `other` of the sheet `to`, up to `most`: whether no angle is larger. Taken from
    /// a few places like [`Seen::is_beside`].
    pub fn is_along(on: &Sheet, node: &Node, piece: &Piece, to: &Sheet, other: (&Node, &Piece), place: &Side, most: f64) -> Result<bool> {
        let wide = 3.0 * (1.0 + node.reach / other.0.reach.max(1e-300));
        let Some(seen) = Seen::around(to, other.1, wide, place.point(node.centre))? else { return Ok(false) };
        if node.reach.max(0.5 * other.0.reach) > 0.25 * seen.scale {
            return Ok(false);
        }
        let axes = [0, 1].map(|k| if k < node.count { place.turned(node.axes[k]) } else { [0.0; 3] });
        let bent = seen.bends(axes, piece.second.map(|v| place.turned(v)));
        let steepest = |change: [f64; 3]| {
            Lean::new(node, piece, |k| [dot(seen.way, axes[k]).abs(), bent[2 * k].abs() + change[2 * k], bent[1].abs() + change[1]]).most
        };
        if steepest([0.0; 3]) >= most {
            return Ok(false);
        }
        let mut change = [0.0f64; 3];
        for end in ends(piece) {
            let jet = on.geometry.jet([0, 1].map(|k| piece.middle[k] + end[k] * piece.half[k]))?;
            let Some(there) = Seen::around(to, other.1, wide, place.point(jet.p))? else { return Ok(false) };
            let now = there.bends_at(&jet, piece, place);
            for k in 0..3 {
                change[k] = change[k].max(UNSEEN * (now[k] - bent[k]).abs());
            }
        }
        Ok(steepest(change) < most)
    }

    /// No point of the piece is nearer to the surface than what comes back. `turned`: from the frame of the piece into that of
    /// the surface.
    pub fn least(&self, node: &Node, piece: &Piece, turned: impl Fn(V) -> V, limit: f64) -> f64 {
        let far = self.distance.abs();
        let reach = node.reach;
        if far < limit || reach > 0.25 * self.scale {
            return 0.0;
        }
        let side = self.distance.signum();
        let axes = [0, 1].map(|k| if k < node.count { turned(node.axes[k]) } else { [0.0; 3] });
        let slope: f64 = axes.iter().map(|a| dot(self.way, *a).abs()).sum();
        let bent = self.bends(axes, piece.second.map(turned)).map(|b| side * b);
        let falls = 0.5 * (-bent[0]).max(0.0) + bent[1].abs() + 0.5 * (-bent[2]).max(0.0);
        // What that leaves out: how the bend of the piece changes, and the terms of the third order. The turns of the way are
        // no more than 1 over the scale, and theirs no more than 3 over its square.
        let [uu, uv, vv] = piece.bend.change;
        let turn = self.turns.iter().map(|t| t.1.abs()).fold(0.0, f64::max);
        let near = self.scale - reach;
        let rest = 0.5 * uu + uv + 0.5 * vv + turn * (reach * node.off + 0.5 * node.off * node.off) + 0.5 * reach.powi(3) / (near * near);
        far - slope - falls - rest
    }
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

    /// How far `q` is from it.
    pub fn distance(&self, q: V) -> f64 {
        self.seen(q).map_or(f64::INFINITY, |seen| seen.distance.abs())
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
                (far, high, out, cross(z, out))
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
                let u = cross(way, other);
                let u = times(u, 1.0 / length(u));
                Seen { distance: far - r, way, turns: [(u, 1.0 / far), (cross(way, u), 1.0 / far)], scale: far }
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

    /// The point it starts at, its direction, the radius there, and the slope of the wall, of a cylinder or a cone.
    fn wall(&self) -> Option<(V, V, f64, [f64; 2])> {
        match *self {
            Carrier::Cylinder(p, z, r) => Some((p, z, r, [0.0, 1.0])),
            Carrier::Cone(p, z, r, slope) => Some((p, z, r, slope)),
            _ => None,
        }
    }

    /// No point of `node`, which lies on this surface, is nearer to the surface `other` than what comes back. That is exact for
    /// a pin in its hole, a ball in its socket and rings on one axis, and 0 for most others. `point`, `turned`: from the frame
    /// of `other` into this one.
    pub fn apart(&self, node: &Node, other: &Carrier, point: impl Fn(V) -> V, turned: impl Fn(V) -> V) -> f64 {
        if let (Some((p, z, r, [sin, cos])), Some((q, y, w, [sinus, cosine]))) = (self.wall(), other.wall()) {
            let (q, y) = (point(q), turned(y));
            let middle = dot(sub(node.centre, p), z);
            let half = node.axes[..node.count].iter().map(|a| dot(*a, z).abs()).sum::<f64>() + node.off;
            let (tilt, upright) = (length(cross(z, y)), dot(z, y).abs());
            // How far the wall of this one, around each place of its axis, lies outside of the other one: it is farthest in and
            // farthest out at an end.
            let (mut least, mut most) = (f64::INFINITY, f64::NEG_INFINITY);
            for s in [middle - half, middle + half] {
                let from = sub(along(p, s, z), q);
                let high = dot(from, y);
                let aside = length(along(from, -high, y));
                let round = r + s * sin / cos;
                if round < 0.0 {
                    return 0.0;
                }
                let lean = round * tilt * sinus.abs();
                least = least.min((round * upright - aside - w) * cosine - high * sinus - lean);
                most = most.max((round + aside - w) * cosine - high * sinus + lean);
            }
            return least.max(-most).max(0.0);
        }
        match (self, other) {
            (Carrier::Ball(p, r), Carrier::Ball(q, w)) => {
                let aside = length(sub(*p, point(*q)));
                ((r - w).abs() - aside).max(aside - r - w).max(0.0)
            }
            (Carrier::Ring(p, z, r, tube), Carrier::Ring(q, y, w, other)) => {
                // Every place of the one circle is no farther than this from the other one.
                let (q, y) = (point(*q), turned(*y));
                let lean = (2.0 - 2.0 * dot(*z, y).abs()).max(0.0).sqrt();
                let aside = length(sub(*p, q)) + (r - w).abs() + r * lean;
                ((tube - other).abs() - aside).max(0.0)
            }
            _ => 0.0,
        }
    }

    /// Where a face on this surface, with all of it in `node`, meets the surface `other` of the same kind, the sine of the angle
    /// between the two is no more than this: little for a pin in its hole, even if it leans or is a little too thick. `point`,
    /// `turned`: from the frame of `other` into this one.
    pub fn steepest(&self, node: &Node, other: &Carrier, point: impl Fn(V) -> V, turned: impl Fn(V) -> V) -> f64 {
        // (At a place in both the ways to the two middles differ by the angle at which these are seen from there.)
        match (self, other) {
            (Carrier::Ball(p, r), Carrier::Ball(q, w)) => length(sub(*p, point(*q))) / r.max(*w),
            (Carrier::Cylinder(p, z, r), Carrier::Cylinder(q, y, w)) => {
                let (q, y) = (point(*q), turned(*y));
                let tilt = length(cross(*z, y));
                let from = sub(node.centre, q);
                let aside = length(sub(cross(sub(node.centre, *p), *z), cross(from, *z)));
                let far = length(from) + node.reach;
                (aside + 2.0 * tilt * far) / r.max(*w) + tilt
            }
            (Carrier::Ring(p, z, r, tube), Carrier::Ring(q, y, w, other)) => {
                let (q, y) = (point(*q), turned(*y));
                let lean = (2.0 - 2.0 * dot(*z, y).abs()).max(0.0).sqrt();
                (length(sub(*p, q)) + (r - w).abs() + r * lean) / tube.max(*other)
            }
            (Carrier::Cone(p, z, r, [sin, cos]), Carrier::Cone(q, y, _, [sinus, cosine])) => {
                let (q, y) = (point(*q), turned(*y));
                let tilt = length(cross(*z, y));
                let middle = dot(sub(node.centre, *p), *z);
                let half = node.axes[..node.count].iter().map(|a| dot(*a, *z).abs()).sum::<f64>() + node.off;
                let round = (r + middle * sin / cos).abs() - half * (sin / cos).abs();
                if round <= 0.0 {
                    return f64::INFINITY;
                }
                let from = sub(node.centre, q);
                let aside = length(sub(cross(sub(node.centre, *p), *z), cross(from, *z)));
                let open = (sin * cosine - cos * sinus * dot(*z, y).signum()).abs();
                (aside + 2.0 * tilt * (length(from) + node.reach)) / round + tilt + open
            }
            _ => f64::INFINITY,
        }
    }

    /// The sine of the angle between this surface and `other` is no more than this at a place in both that is no farther than
    /// `reach` from `middle`. `back`: from this frame into that of `other`; `turned`: from there into this one.
    pub fn steepest_around(&self, other: &Carrier, middle: V, reach: f64, back: impl Fn(V) -> V, turned: impl Fn(V) -> V) -> f64 {
        let (Some(one), Some(two)) = (self.seen(middle), other.seen(back(middle))) else { return f64::INFINITY };
        let turn = |seen: &Seen| if reach < 0.5 * seen.scale { reach / (seen.scale - reach) } else { f64::INFINITY };
        length(cross(one.way, turned(two.way))) + turn(&one) + turn(&two)
    }

    /// How the piece leans against this surface. `point`, `turned`: from the frame of the piece into that of this one.
    pub fn lean(&self, node: &Node, piece: &Piece, point: impl Fn(V) -> V, turned: impl Fn(V) -> V) -> Lean {
        self.seen(point(node.centre)).map_or_else(|| Lean::unknown(piece.across(node, false)), |seen| seen.lean(node, piece, turned))
    }

    /// No point of the piece is nearer to this surface than what comes back. `point`, `turned`: from the frame of the piece
    /// into that of this one.
    pub fn least(&self, node: &Node, piece: &Piece, point: impl Fn(V) -> V, turned: impl Fn(V) -> V, limit: f64) -> f64 {
        let deep = self.around_its_middle(node, piece, &point, &turned);
        deep.max(self.seen(point(node.centre)).map_or(0.0, |seen| seen.least(node, piece, turned, limit)))
    }

    /// The same for a piece about the middle of a round surface: a sharp edge in a rounded corner is as near to it all round.
    fn around_its_middle(&self, node: &Node, piece: &Piece, point: impl Fn(V) -> V, turned: impl Fn(V) -> V) -> f64 {
        let centre = point(node.centre);
        let axes = || node.axes[..node.count].iter().map(|a| turned(*a));
        match *self {
            Carrier::Ball(p, r) => r - length(sub(centre, p)) - node.reach,
            Carrier::Cylinder(p, z, r) => {
                let aside = |v: V| length(along(v, -dot(v, z), z));
                r - aside(sub(centre, p)) - axes().map(aside).sum::<f64>() - node.off
            }
            Carrier::Ring(p, z, r, tube) => {
                let from = sub(centre, p);
                let high = dot(from, z);
                let out = along(from, -high, z);
                let far = length(out);
                if (far - r).hypot(high) > 0.5 * tube || node.reach > 0.25 * far {
                    return 0.0;
                }
                // How far it is from the circle in the middle, how that grows, and how it is bent.
                let (out, round) = (times(out, 1.0 / far), cross(z, times(out, 1.0 / far)));
                let grows: f64 = axes().map(|a| dot(a, out).hypot(dot(a, z))).sum();
                let bent = |k: usize, a: V, b: V| {
                    let own = turned(piece.second[k]);
                    (dot(own, out) + dot(a, round) * dot(b, round) / far).hypot(dot(own, z))
                };
                let [a, b] = [0, 1].map(|k| if k < node.count { turned(node.axes[k]) } else { [0.0; 3] });
                let bends = 0.5 * bent(0, a, a) + bent(1, a, b) + 0.5 * bent(2, b, b);
                let [uu, uv, vv] = piece.bend.change;
                let near = far - node.reach;
                let rest = 0.5 * uu + uv + 0.5 * vv + node.reach * node.off / far + 0.5 * node.reach.powi(3) / (near * near);
                tube - (far - r).hypot(high) - grows - bends - rest
            }
            _ => 0.0,
        }
    }
}
