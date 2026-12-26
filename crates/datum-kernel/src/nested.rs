//! How closed surfaces made of triangles stand to one another.
//!
//! A mesh is told from its surfaces: one inside another is a hollow in it, one beside it a body of its own. One corner
//! does not tell which. Where two surfaces run through one another it depends on the corner, and then the mesh is no
//! body at all. So two things are asked, and both have to agree: whether any two triangles cross, and on which side of
//! the other surface every corner and every triangle lies.
//!
//! Surfaces may touch: a hollow may reach up to the wall, and a body may stand on another. What reaches no further than
//! [`TOUCH`] through the other touches it, and does not cross it.
//!
//! One surface may run through itself: a top that is drawn in below the bottom. Every edge of it still has two
//! triangles, but some places are in it twice, or in it the wrong way round. Those lie beside the lines where triangles
//! that are no neighbours cross, or where an edge of one lies on another. So those lines are looked for, and the places
//! around each are asked how often the surface goes round them. Most of them need not be asked, however many there
//! are: [`Doubts`] tells where nothing can be wrong.

use std::cell::OnceCell;
use std::f64::consts::PI;

use occt_gp::XYZ;
use occt_parallel::work;

use crate::boxes::{Aabb, Boxes, UP};
use crate::doubts::{Doubts, Flat};

/// The places of the corners of a triangle in a list, counterclockwise as its front is seen.
pub(crate) type Triangle = [usize; 3];

type Corners = [XYZ; 3];

/// How two closed surfaces stand to one another.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Stand {
    /// Nothing is inside both; they may touch.
    Apart,
    /// The first is inside the second, where it may touch the wall.
    Inside,
    /// The second is inside the first.
    Around,
    /// They run through one another, or lie on one another.
    Unclear,
}

/// How far (mm) two surfaces that touch may reach through one another: files round their corners, and a wall that
/// stands askew is then in two places.
const TOUCH: f64 = 1e-4;

/// How far (mm) beside a line where triangles meet the places are that are asked about: near enough that nothing else is
/// there, or far enough where two planes are nearly one.
const NEAR: f64 = 50.0 * TOUCH;
const FAR: f64 = 1000.0 * TOUCH;

pub(crate) fn normal_of(t: &Corners) -> XYZ {
    (t[1] - t[0]).crossed(t[2] - t[0])
}

/// `v` with the length 1.
pub(crate) fn unit(v: XYZ) -> XYZ {
    v * (1.0 / v.modulus())
}

pub(crate) fn least_and_most(x: [f64; 3]) -> (f64, f64) {
    (x[0].min(x[1]).min(x[2]), x[0].max(x[1]).max(x[2]))
}

/// Whether every corner of a triangle that lies at `heights` above a plane is on one side of it, or on it.
fn on_one_side(heights: [f64; 3]) -> bool {
    let (least, most) = least_and_most(heights);
    least >= -TOUCH || most <= TOUCH
}

/// How far the corners of `t` lie above the plane through `from` with this normal of length 1.
fn above(t: &Corners, from: XYZ, normal: XYZ) -> [f64; 3] {
    t.map(|p| (p - from).dot(normal))
}

/// A piece of a straight line: its middle, and where it goes (of length 1).
struct Line {
    middle: XYZ,
    along: XYZ,
}

/// Where two triangles run through one another, by more than [`TOUCH`].
fn crossing(a: &Corners, b: &Corners) -> Option<Line> {
    let (na, nb) = (normal_of(a), normal_of(b));
    let (la, lb) = (na.modulus(), nb.modulus());
    if !(la > 0.0 && lb > 0.0) {
        return None; // a line: those beside it tell
    }
    // The corners of each lie on both sides of the plane of the other.
    let da = above(a, b[0], nb * (1.0 / lb));
    let db = above(b, a[0], na * (1.0 / la));
    if on_one_side(da) || on_one_side(db) {
        return None;
    }
    // Each covers a stretch of the line that the two planes meet in.
    let along = na.crossed(nb);
    let sine = along.modulus() / (la * lb);
    // (Not a number, or none.)
    if sine.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater) {
        return None;
    }
    let along = unit(along);
    let mut on = a[0]; // a point of that line
    let mut stretch = |t: &Corners, d: [f64; 3]| {
        let mut out = (f64::INFINITY, f64::NEG_INFINITY);
        for k in 0..3 {
            let l = (k + 1) % 3;
            if (d[k] < 0.0) != (d[l] < 0.0) {
                let p = t[k] + (t[l] - t[k]) * (d[k] / (d[k] - d[l]));
                let s = (p - a[0]).dot(along);
                out = (out.0.min(s), out.1.max(s));
                on = p - along * s;
            }
        }
        out
    };
    let ((a0, a1), (b0, b1)) = (stretch(a, da), stretch(b, db));
    let (from, to) = (a0.max(b0), a1.min(b1));
    // (Two ridges that touch crosswise share a stretch too, as short as they are deep in one another.)
    ((to - from) * sine > TOUCH).then(|| Line {
        middle: on + along * (0.5 * (from + to)),
        along,
    })
}

/// The piece of the edge from `p` to `q` that lies on `t`, where it is longer than `least`.
fn edge_on(p: XYZ, q: XYZ, t: &Corners, least: f64) -> Option<Line> {
    let normal = normal_of(t);
    let length = (q - p).modulus();
    if !(normal.modulus() > 0.0 && length > least) {
        return None;
    }
    let normal = unit(normal);
    let (mut from, mut to) = (0.0f64, 1.0f64);
    // Keeps the part where something that is `at_p` at the one end, and `at_q` at the other, is positive.
    let mut keep = |at_p: f64, at_q: f64| {
        if at_p < 0.0 && at_q < 0.0 {
            to = -1.0;
        } else if at_p < 0.0 {
            from = from.max(at_p / (at_p - at_q));
        } else if at_q < 0.0 {
            to = to.min(at_p / (at_p - at_q));
        }
    };
    let (hp, hq) = ((p - t[0]).dot(normal), (q - t[0]).dot(normal));
    keep(TOUCH - hp, TOUCH - hq);
    keep(TOUCH + hp, TOUCH + hq);
    for k in 0..3 {
        let inwards = unit(normal.crossed(t[(k + 1) % 3] - t[k]));
        keep(
            (p - t[k]).dot(inwards) + TOUCH,
            (q - t[k]).dot(inwards) + TOUCH,
        );
    }
    ((to - from) * length > least).then(|| Line {
        middle: p + (q - p) * (0.5 * (from + to)),
        along: (q - p) * (1.0 / length),
    })
}

/// The square of the distance from a point to a triangle.
fn square_distance(p: XYZ, &[a, b, c]: &Corners) -> f64 {
    let to_edge = |from: XYZ, to: XYZ| {
        let side = to - from;
        let at = (p - from).dot(side) / side.square_modulus();
        // (Two corners in one place: `at` is not a number.)
        let at = if at.is_nan() { 0.0 } else { at.clamp(0.0, 1.0) };
        (p - from - side * at).square_modulus()
    };
    let normal = normal_of(&[a, b, c]);
    let is_over = |from: XYZ, to: XYZ| normal.dot((to - from).crossed(p - from)) >= 0.0;
    if normal.square_modulus() > 0.0 && is_over(a, b) && is_over(b, c) && is_over(c, a) {
        let height = (p - a).dot(normal);
        return height * height / normal.square_modulus();
    }
    to_edge(a, b).min(to_edge(b, c)).min(to_edge(c, a))
}

/// A closed surface whose triangles all face the same way, outwards or inwards.
pub(crate) struct ClosedMesh<'a> {
    corners: &'a [XYZ],
    triangles: &'a [Triangle],
    volume: f64,
    area: f64,
    around: Aabb,
    /// The triangles by their boxes, made when first asked for.
    boxes: OnceCell<Boxes>,
}

/// Where corners and triangles of a surface lie, seen from another.
#[derive(Default)]
struct Places {
    /// Some are inside of it, or outside, and not on it.
    inside: bool,
    outside: bool,
    /// Some are on it, with their inside where its is, or not.
    along: bool,
    against: bool,
    /// Some are on it, whichever way.
    on: bool,
}

impl<'a> ClosedMesh<'a> {
    /// Triangles by their places in `corners`.
    pub(crate) fn new(corners: &'a [XYZ], triangles: &'a [Triangle]) -> Self {
        let mut out = ClosedMesh {
            corners,
            triangles,
            volume: 0.0,
            area: 0.0,
            around: Aabb::of(&[]),
            boxes: OnceCell::new(),
        };
        // (About a corner of it: far from the origin the volume would be lost in the rounding.)
        let from = triangles
            .first()
            .map_or(XYZ::new(0.0, 0.0, 0.0), |t| corners[t[0]]);
        for i in 0..triangles.len() {
            work::tick();
            let t = out.at(i);
            let normal = normal_of(&t);
            out.volume += (t[0] - from).dot(normal) / 6.0;
            out.area += normal.modulus() / 2.0;
            out.around = out.around.with(&Aabb::of(&t));
        }
        out
    }

    /// What it bounds (mm³): negative where it faces inwards.
    pub(crate) fn volume(&self) -> f64 {
        self.volume
    }

    /// Whether nothing is between its triangles, a sheet with a front and a back.
    pub(crate) fn is_flat(&self) -> bool {
        // (A corner is known to within 1e-6.)
        self.volume.abs() <= 0.5e-6 * self.area
    }

    /// Whether it runs through itself: then some places are in it twice, or in it the wrong way round, and nobody knows
    /// what is in the body.
    pub(crate) fn runs_through_itself(&self) -> bool {
        Itself::new(self).is_double()
    }

    /// How this one stands to `other`, and whether they touch: a corner or the middle of a triangle of one lies on the
    /// other.
    pub(crate) fn to(&self, other: &ClosedMesh) -> (Stand, bool) {
        if !self.around.meets(&other.around, 0.0) {
            return (Stand::Apart, false);
        }
        if self.runs_through(other) {
            return (Stand::Unclear, false);
        }
        let (here, there) = (self.places_in(other), other.places_in(self));
        let touching = here.on || there.on;
        let within = |inner: &Places, outer: &Places| {
            !inner.outside && !inner.against && !outer.inside && !outer.against
        };
        let apart = !here.inside && !here.along && !there.inside && !there.along;
        let stand = match (apart, within(&here, &there), within(&there, &here)) {
            (true, false, false) => Stand::Apart,
            (false, true, false) => Stand::Inside,
            (false, false, true) => Stand::Around,
            _ => Stand::Unclear,
        };
        (stand, touching)
    }

    fn at(&self, triangle: usize) -> Corners {
        self.triangles[triangle].map(|corner| self.corners[corner])
    }

    fn boxes(&self) -> &Boxes {
        self.boxes.get_or_init(|| {
            let boxes = (0..self.triangles.len()).map(|i| Aabb::of(&self.at(i)));
            Boxes::new(&boxes.collect::<Vec<_>>())
        })
    }

    /// The way in which it faces: 1 outwards, -1 inwards.
    fn sense(&self) -> i32 {
        if self.volume < 0.0 {
            -1
        } else {
            1
        }
    }

    fn runs_through(&self, other: &ClosedMesh) -> bool {
        let cross = |i: usize, j: usize| {
            let (a, b) = (self.at(i), other.at(j));
            Aabb::of(&a).meets(&Aabb::of(&b), 0.0) && crossing(&a, &b).is_some()
        };
        self.boxes().any_pair(other.boxes(), 0.0, cross)
    }

    /// The triangles that `p` lies on.
    fn close_to(&self, p: XYZ) -> Vec<usize> {
        let (mut out, here) = (Vec::new(), Aabb::of(&[p]));
        self.boxes().visit(
            |b| b.meets(&here, TOUCH),
            |i| {
                if square_distance(p, &self.at(i)) <= TOUCH * TOUCH {
                    out.push(i);
                }
            },
        );
        out
    }

    /// How often the surface goes round `p`, which lies on none of its triangles but `on`: so many more triangles above
    /// it face out than in. Nothing where the line up goes along a side of one.
    fn turns_above(&self, p: XYZ, on: Option<usize>) -> Option<i32> {
        let (mut turns, mut told) = (0, true);
        // The sides of a triangle as seen from `p`, turned by `UP`: all to one side where it is above or below. (Two
        // triangles see their common side as the same number, so no gap is between them.)
        let look = |i: usize| {
            if Some(i) == on {
                return;
            }
            let t = self.at(i).map(|q| q - p);
            let size = t.iter().map(|q| q.square_modulus()).fold(0.0, f64::max);
            let side = [0, 1, 2].map(|k| UP.dot(t[k].crossed(t[(k + 1) % 3])));
            let (least, most) = least_and_most(side);
            let room = 1e-12 * size;
            if least < -room && most > room {
                return;
            }
            let facing = side[0] + side[1] + side[2];
            let height = t[0].dot(normal_of(&t));
            if least <= room && most >= -room {
                told = false; // the line goes along its side
            } else if (height > 0.0) == (facing > 0.0) {
                turns += if facing > 0.0 { 1 } else { -1 };
            }
        };
        self.boxes().visit(|b| b.is_above(&p, 0.0), look);
        told.then_some(turns)
    }

    /// How often the surface goes round `p`, which does not lie on it.
    fn turns_round(&self, p: XYZ) -> i32 {
        if let Some(turns) = self.turns_above(p, None) {
            return turns;
        }
        // By the angle that each triangle is seen under, then.
        let seen = (0..self.triangles.len()).map(|i| {
            let [a, b, c] = self.at(i).map(|q| q - p);
            let (la, lb, lc) = (a.modulus(), b.modulus(), c.modulus());
            let across = la * lb * lc + a.dot(b) * lc + b.dot(c) * la + c.dot(a) * lb;
            a.dot(b.crossed(c)).atan2(across)
        });
        (seen.sum::<f64>() / (2.0 * PI)).round() as i32
    }

    fn places_in(&self, other: &ClosedMesh) -> Places {
        let mut places = Places::default();
        let look = |places: &mut Places, p: XYZ| {
            if other.turns_round(p) != 0 {
                places.inside = true;
            } else {
                places.outside = true;
            }
        };
        // What is outside of its box is outside.
        let (own, its) = (&self.around, &other.around);
        places.outside =
            (0..3).any(|k| own.low[k] < its.low[k] - TOUCH || own.high[k] > its.high[k] + TOUCH);
        let same_way = self.volume * other.volume > 0.0;
        let mut corners = Vec::new();
        self.boxes().visit(
            |b| b.meets(its, TOUCH),
            |i| {
                corners.extend(self.triangles[i]);
                let t = self.at(i);
                let (middle, normal) = ((t[0] + t[1] + t[2]) * (1.0 / 3.0), normal_of(&t));
                let on = other.close_to(middle);
                if on.is_empty() {
                    look(&mut places, middle);
                }
                places.on |= !on.is_empty();
                for k in on {
                    work::tick();
                    let its = normal_of(&other.at(k));
                    let same = normal.dot(its) * if same_way { 1.0 } else { -1.0 };
                    // (Askew, on an edge of it, nothing is told.)
                    if same.abs() > (1.0 - 1e-6) * normal.modulus() * its.modulus() {
                        if same > 0.0 {
                            places.along = true;
                        } else {
                            places.against = true;
                        }
                    }
                }
            },
        );
        corners.sort_unstable();
        corners.dedup();
        for p in corners.iter().map(|&i| self.corners[i]) {
            work::tick();
            if other.close_to(p).is_empty() {
                look(&mut places, p);
            } else {
                places.on = true;
            }
        }
        places
    }
}

/// The search for a place that shows that a surface runs through itself.
struct Itself<'m> {
    mesh: &'m ClosedMesh<'m>,
    /// The triangles, and how each faces.
    flats: Vec<Flat>,
    /// How many places have been asked about.
    asked: usize,
    /// Where it may be, once so many were asked that this is worth it.
    doubts: Option<Doubts>,
    /// By triangle: none in doubt is above the places around it.
    quiet: Vec<bool>,
}

impl<'m> Itself<'m> {
    fn new(mesh: &'m ClosedMesh<'m>) -> Self {
        let flat = |i: usize| {
            let at = mesh.at(i);
            let normal = normal_of(&at);
            let normal = if normal.modulus() > 0.0 {
                unit(normal)
            } else {
                XYZ::new(0.0, 0.0, 0.0)
            };
            Flat { at, normal }
        };
        Itself {
            mesh,
            flats: (0..mesh.triangles.len()).map(flat).collect(),
            asked: 0,
            doubts: None,
            quiet: Vec::new(),
        }
    }

    fn is_double(&mut self) -> bool {
        let passes = |d: [f64; 3]| {
            let (least, most) = least_and_most(d);
            least <= TOUCH && most >= -TOUCH && (least < -TOUCH || most > TOUCH)
        };
        self.mesh.boxes().any_two(TOUCH, |k, l| {
            // (Two that cross are both in doubt. Else the places are around an edge of one of them.)
            if self.doubts.is_some() && self.quiet[k] && self.quiet[l] {
                return false;
            }
            // Most lie beside one another, or in one plane: where that ends, one that leaves it meets the other.
            let (a, b) = (self.flats[k], self.flats[l]);
            let da = above(&a.at, b.at[0], b.normal);
            if !passes(da) {
                return false;
            }
            let db = above(&b.at, a.at[0], a.normal);
            if !passes(db) {
                return false;
            }
            // (It takes as long as to ask about one or two places for each triangle.)
            if self.doubts.is_none() && 4 * self.asked > self.flats.len() {
                self.look_for_doubts();
            }
            self.is_double_at(&a, &b, da, db)
        })
    }

    fn look_for_doubts(&mut self) {
        let mesh = self.mesh;
        let flats = &self.flats;
        let right = if mesh.volume < 0.0 { -1 } else { 0 };
        let before = |k: usize, p: XYZ| {
            let turns = mesh.turns_above(p, Some(k))?;
            let up = UP.dot(flats[k].normal);
            // (`UP` goes off behind it: there it is once more.)
            (up != 0.0).then_some(if up > 0.0 { turns } else { turns - 1 })
        };
        let doubts = Doubts::new(flats, mesh.boxes(), right, before);
        let quiet = |t: &Flat| {
            let middle = (t.at[0] + t.at[1] + t.at[2]) * (1.0 / 3.0);
            let reach =
                t.at.iter()
                    .map(|&p| (p - middle).modulus())
                    .fold(0.0, f64::max);
            !doubts.above(middle, reach + FAR)
        };
        self.quiet = flats.iter().map(quiet).collect();
        self.doubts = Some(doubts);
    }

    /// Whether `p` shows it: it lies beside the surface, in it twice or in it the wrong way round.
    fn shows(&mut self, p: XYZ) -> bool {
        if self
            .doubts
            .as_ref()
            .is_some_and(|doubts| !doubts.above(p, 0.0))
        {
            return false;
        }
        self.asked += 1;
        let turns = self.mesh.turns_round(p);
        turns != 0 && turns != self.mesh.sense() && self.mesh.close_to(p).is_empty()
    }

    /// Whether a place around `line`, where triangles meet, shows it.
    fn shows_around(&mut self, line: &Line) -> bool {
        let Line { middle, along } = *line;
        if self
            .doubts
            .as_ref()
            .is_some_and(|doubts| !doubts.above(middle, FAR))
        {
            return false;
        }
        let off = if along.z().abs() < 0.7 {
            XYZ::new(0.0, 0.0, 1.0)
        } else {
            XYZ::new(1.0, 0.0, 0.0)
        };
        let x = unit(along.crossed(off));
        let y = along.crossed(x);
        // The planes of the triangles, by their angle round the line: between two of them it is one place.
        let inwards = |k: usize| normal_of(&self.mesh.at(k)).crossed(along);
        let planes = self.mesh.close_to(middle).into_iter().map(inwards);
        let angle = |v: XYZ| v.dot(y).atan2(v.dot(x));
        let planes = planes.filter(|v| v.modulus() > 0.0).map(angle);
        let mut planes: Vec<f64> = planes.map(|a| if a < 0.0 { a + PI } else { a }).collect();
        planes.sort_by(f64::total_cmp);
        for k in 0..planes.len() {
            work::tick();
            let next = planes.get(k + 1).copied().unwrap_or(planes[0] + PI);
            let (angle, narrow) = (0.5 * (planes[k] + next), (0.5 * (next - planes[k])).sin());
            let to = x * angle.cos() + y * angle.sin();
            for far in [NEAR, FAR] {
                if far * narrow > TOUCH
                    && (self.shows(middle + to * far) || self.shows(middle - to * far))
                {
                    return true;
                }
            }
        }
        false
    }

    /// Whether a place beside two triangles that cross, or of which an edge of one lies on the other, shows it. `da`,
    /// `db`: how far the corners of each lie above the plane of the other.
    fn is_double_at(&mut self, a: &Flat, b: &Flat, da: [f64; 3], db: [f64; 3]) -> bool {
        let shared = a.at.iter().filter(|p| b.at.contains(p)).count();
        if shared > 1 {
            return false; // neighbours
        }
        if let Some(line) = crossing(&a.at, &b.at) {
            // (Of two that are nearly in one plane, between a corner of the one and the other.)
            return self.shows_around(&line)
                || (0..3).any(|k| {
                    self.shows(a.at[k] - b.normal * (0.5 * da[k]))
                        || self.shows(b.at[k] - a.normal * (0.5 * db[k]))
                });
        }
        let mut on = |one: &Corners, other: &Corners| {
            (0..3).any(|k| {
                let (p, q) = (one[k], one[(k + 1) % 3]);
                // (Near a corner that they share they are close, whichever way they go from there.)
                let mut least = 10.0 * TOUCH;
                if shared > 0 {
                    let size = normal_of(other).modulus().sqrt();
                    least = least.max(0.1 * (q - p).modulus().min(size));
                }
                edge_on(p, q, other, least).is_some_and(|line| self.shows_around(&line))
            })
        };
        on(&a.at, &b.at) || on(&b.at, &a.at)
    }
}
