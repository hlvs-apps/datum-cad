//! Where ALONG a bolt's line the material of a part closes round it.
//!
//! What stands at different heights is no thread together: a lip on one side at the mouth of a
//! recess, and the bore in its floor. So a part is looked at height by height ([`along`]): cut square to
//! the line, is its material round that, is the line itself in it, or neither? The section changes its
//! kind at the corners of the triangles and where they meet the footprint; between two of those a few
//! heights are looked at, and where they differ the change is halved down to.

use super::{area, crossings, dot, over, plane, solids_in, Footprint, CHORD_MM};
use crate::geom::{GeometryBackend, GeometryError, GeometryResult, Handle};
use std::f64::consts::{PI, TAU};

/// Heights nearer to each other than this (mm) are one: the kernel's noise on a flat face.
const SAME_MM: f64 = 2e-6;

/// Between two corners a section with a face that leans is looked at once in so many mm at least.
const STEP_MM: f64 = 0.25;

/// A line right beside the axis, seen along it (mm): on that itself the triangles have their corners.
pub(crate) const ON_THE_LINE: [f64; 2] = [1.1e-6, 0.7e-6];

/// From where to where (mm) a part has the same round the line. (None: nothing within the footprint, or
/// only material on one side.)
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Stretch {
    /// Its material is round the line, or the line in it.
    pub round: bool,
    /// It is not, but there is some on two sides that face each other: two ribs, the walls of a slot that
    /// is as wide as the footprint.
    pub facing: bool,
    /// Nothing of it is within the inner width.
    pub free: bool,
    pub low: f64,
    pub high: f64,
}

impl Stretch {
    /// Nothing gets on through it. (What only reaches in on one side is no end of a hole.)
    pub(crate) fn floor(&self) -> bool {
        (self.round || self.facing) && !self.free
    }
}

/// The [`Stretch`]es of `body` between the heights `low` and `high` (mm), the highest first, of what it
/// has within the outer width.
pub(crate) fn along(
    backend: &mut impl GeometryBackend,
    body: Handle,
    within: Footprint,
    [low, high]: [f64; 2],
) -> GeometryResult<Vec<Stretch>> {
    let bounds = backend.measure_bbox(body)?;
    let [low, high] = [low.max(bounds.min[2] - 1.0), high.min(bounds.max[2] + 1.0)];
    if high - low <= SAME_MM {
        return Ok(Vec::new());
    }
    let mesh = backend.mesh_triangles(body)?;
    let solids = solids_in(backend, body, &mesh, Some(within.outer), [low, high])?;
    // (The triangles of a whole solid are those of a solid, too: its round walls are no chords that count as such.)
    let shown = [solids.cut, solids.whole].concat();
    let found = of_triangles(&mesh, &shown, within, [low, high]);
    // (Its faces may be farther from the line than those, or nearer: that must not matter.)
    let differs = |by: f64| {
        let within = Footprint {
            inner: within.inner - 2.0 * by,
            outer: within.outer + 2.0 * by,
        };
        let other = of_triangles(&mesh, &shown, within, [low, high]);
        let alike = |(a, b): (&Stretch, &Stretch)| {
            let near = |a: f64, b: f64| (a - b).abs() < CHORD_MM;
            [a.round, a.facing, a.free] == [b.round, b.facing, b.free]
                && near(a.low, b.low)
                && near(a.high, b.high)
        };
        other.len() != found.len() || !found.iter().zip(&other).all(alike)
    };
    if solids.off > 0.0 && (differs(solids.off) || differs(-solids.off)) {
        return Err(GeometryError::new(
            "the material round a bolt's line could not be meshed closely enough",
        ));
    }
    Ok(found)
}

/// [`along`] of these triangles: those of a `mesh`, and what a cut through `solids` left.
pub(crate) fn of_triangles(
    mesh: &[[[f64; 3]; 3]],
    solids: &[[[f64; 3]; 3]],
    within: Footprint,
    heights: [f64; 2],
) -> Vec<Stretch> {
    Section::of(mesh, solids, within).stretches(heights)
}

/// Whether [`of_triangles`] finds any stretch: most often one look at a part tells.
pub(crate) fn any_of_triangles(
    mesh: &[[[f64; 3]; 3]],
    solids: &[[[f64; 3]; 3]],
    within: Footprint,
    heights: [f64; 2],
) -> bool {
    let section = Section::of(mesh, solids, within);
    section.is_there(heights) || !section.stretches(heights).is_empty()
}

/// A triangle near the line, and how far from that it counts.
struct Piece {
    t: [[f64; 3]; 3],
    /// It has the same section at every height, as far as it goes.
    upright: bool,
    radius: f64,
    low: f64,
    high: f64,
}

impl Piece {
    fn of(t: &[[f64; 3]; 3], radius: f64) -> Option<Piece> {
        let z = t.map(|p| p[2]);
        let near = over(t, [0.0; 2]).is_some()
            || (0..3).any(|k| from_axis(t[k], t[(k + 1) % 3]) <= radius);
        let long = |k: usize| (0..3).map(|i| (t[k][i] - t[0][i]).powi(2)).sum::<f64>();
        near.then(|| Piece {
            t: *t,
            upright: area(t).abs() <= 1e-9 * long(1).max(long(2)),
            radius,
            low: z.into_iter().fold(f64::INFINITY, f64::min),
            high: z.into_iter().fold(f64::NEG_INFINITY, f64::max),
        })
    }

    /// The heights at which the section through it changes its kind within the radius `r`.
    fn heights(&self, r: f64) -> impl Iterator<Item = f64> + '_ {
        let edges = (0..3).map(move |k| (self.t[k], self.t[(k + 1) % 3]));
        let crossed = edges.flat_map(move |(p, q)| {
            let at = crossings(p, q, r).into_iter().flatten();
            at.map(move |s| p[2] + s * (q[2] - p[2]))
        });
        // (Where a section inside it only touches the circle.)
        let touched = plane(&self.t).into_iter().flat_map(move |(z, slope)| {
            let up = r * dot(slope, slope).sqrt();
            [z - up, z + up]
        });
        crossed.chain(touched.filter(|z| (self.low..=self.high).contains(z)))
    }

    /// Where the plane at the height `z` cuts it.
    fn cut(&self, z: f64) -> Option<[[f64; 3]; 2]> {
        let mut ends = (0..3).filter_map(|k| {
            let (p, q) = (self.t[k], self.t[(k + 1) % 3]);
            let s = (z - p[2]) / (q[2] - p[2]);
            ((p[2] < z) != (q[2] < z)).then(|| std::array::from_fn(|i| p[i] + s * (q[i] - p[i])))
        });
        Some([ends.next()?, ends.next()?])
    }
}

/// Where material is round the axis at one height ([`sides`]).
#[derive(Clone, Copy, Debug, PartialEq)]
enum Sides {
    /// On one side of it at most.
    One,
    Two,
    All,
}

/// What a section is: its [`Sides`], and [`Stretch::free`].
type Kind = (Sides, bool);

struct Section {
    pieces: Vec<Piece>,
    core: f64,
}

impl Section {
    fn of(mesh: &[[[f64; 3]; 3]], solids: &[[[f64; 3]; 3]], within: Footprint) -> Section {
        let radius = 0.5 * within.outer;
        // (A round wall of a mesh stands a little inside its circle.)
        let each = (mesh.iter().map(|t| (t, radius - CHORD_MM)))
            .chain(solids.iter().map(|t| (t, radius)))
            .filter_map(|(t, radius)| Piece::of(t, radius));
        let mut pieces: Vec<Piece> = each.collect();
        pieces.sort_by(|a, b| a.low.total_cmp(&b.low));
        Section {
            pieces,
            core: 0.5 * within.inner - CHORD_MM,
        }
    }

    /// The heights between which its kind stays, but for faces that lean.
    fn heights(&self, [low, high]: [f64; 2]) -> Vec<f64> {
        let mut heights = vec![low, high];
        for p in &self.pieces {
            heights.extend(p.t.map(|c| c[2]));
            heights.extend(p.heights(p.radius));
            heights.extend(p.heights(self.core));
        }
        heights.retain(|z| (low..=high).contains(z));
        heights.sort_by(f64::total_cmp);
        heights.dedup_by(|b, a| *b - *a < SAME_MM);
        heights
    }

    /// Where the line goes into the material, and out of it.
    fn crossed(&self) -> Vec<(f64, f64)> {
        let crossed = self.pieces.iter().filter_map(|p| {
            let z = over(&p.t, ON_THE_LINE)?;
            Some((z, area(&p.t).signum()))
        });
        crossed.collect()
    }

    /// Whether there is anything on two sides of the line right in the middle between the heights `low` and `high`,
    /// or of two between which the kind stays.
    fn is_there(&self, ends: [f64; 2]) -> bool {
        let crossed = self.crossed();
        let at = |z: f64| {
            let there = (self.pieces.iter().enumerate())
                .take_while(|(_, p)| p.low <= z)
                .filter(|(_, p)| p.high > z);
            let there: Vec<usize> = there.map(|(k, _)| k).collect();
            self.at(z, &there, &crossed) != (Sides::One, true)
        };
        // (Its middle first: a plate.)
        let lowest = self.pieces.iter().map(|p| p.low).fold(ends[1], f64::min);
        let highest = self.pieces.iter().map(|p| p.high).fold(ends[0], f64::max);
        at(0.5 * (lowest.max(ends[0]) + highest.min(ends[1]))) || {
            let heights = self.heights(ends);
            let between = heights.windows(2).filter(|w| w[1] - w[0] > 5.0 * SAME_MM);
            between.map(|w| 0.5 * (w[0] + w[1])).any(at)
        }
    }

    fn stretches(&self, ends: [f64; 2]) -> Vec<Stretch> {
        let (heights, crossed) = (self.heights(ends), self.crossed());
        let mut found: Vec<Stretch> = Vec::new();
        let mut add = |(sides, free): Kind, low: f64, high: f64| {
            let next = Stretch {
                round: sides == Sides::All,
                facing: sides == Sides::Two,
                free,
                low,
                high,
            };
            let alike = |s: &Stretch| {
                [s.round, s.facing, s.free] == [next.round, next.facing, free]
                    && low - s.high < 2.0 * SAME_MM
            };
            match found.last_mut().filter(|s| alike(s)) {
                Some(s) => s.high = high,
                None if free && sides == Sides::One => {}
                None => found.push(next),
            }
        };
        let (mut next, mut there) = (0, Vec::new());
        for ends in heights.windows(2) {
            let [from, to] = [ends[0], ends[1]];
            there.retain(|&k: &usize| self.pieces[k].high > from + 0.5 * SAME_MM);
            while (self.pieces.get(next)).is_some_and(|p| p.low <= from + 0.5 * SAME_MM) {
                if self.pieces[next].high > from + 0.5 * SAME_MM {
                    there.push(next);
                }
                next += 1;
            }
            let at = |z: f64| self.at(z, &there, &crossed);
            let inset = (0.25 * (to - from)).min(1e-5);
            let steps = match there.iter().all(|&k| self.pieces[k].upright) {
                true => 2.0,
                false => ((to - from) / STEP_MM).ceil().clamp(2.0, 1e4),
            };
            let looked = (0..=steps as usize)
                .map(|k| from + inset + (to - from - 2.0 * inset) * k as f64 / steps);
            let looked: Vec<(f64, Kind)> = looked.map(|z| (z, at(z))).collect();
            let mut begun = from;
            for pair in looked.windows(2) {
                let [(mut a, of_a), (mut b, of_b)] = [pair[0], pair[1]];
                if of_a == of_b {
                    continue;
                }
                while b - a > 1e-7 {
                    let middle = 0.5 * (a + b);
                    match at(middle) == of_a {
                        true => a = middle,
                        false => b = middle,
                    }
                }
                add(of_a, begun, a);
                begun = a;
            }
            looked.last().into_iter().for_each(|l| add(l.1, begun, to));
        }
        found.retain(|s| s.high - s.low > 4.0 * SAME_MM);
        found.reverse();
        found
    }

    /// The [`Kind`] at the height `z`, where the pieces `there` are.
    fn at(&self, z: f64, there: &[usize], crossed: &[(f64, f64)]) -> Kind {
        // (In the material as often as the surfaces over it lead in and not out again.)
        let into: f64 = crossed.iter().filter(|c| c.0 > z).map(|c| c.1).sum();
        if into != 0.0 {
            return (Sides::All, false);
        }
        let mut free = true;
        let mut walls = Vec::new();
        for piece in there.iter().map(|&k| &self.pieces[k]) {
            if let Some([p, q]) = piece.cut(z) {
                free &= turned_over(p, q, self.core).is_none();
                walls.extend(turned_over(p, q, piece.radius));
            }
        }
        (sides(walls), free)
    }
}

/// From where to where (radians, the second one the larger, less than half a turn on) what the line from
/// `p` to `q` has within the radius `r` lies, seen from the axis. `None`: it has nothing there.
fn turned_over(p: [f64; 3], q: [f64; 3], r: f64) -> Option<[f64; 2]> {
    let ends = [p, q].map(|p| [p[0], p[1]]);
    let inside = ends.into_iter().filter(|p| p[0].hypot(p[1]) <= r);
    let cut = crossings(p, q, r).into_iter().flatten();
    let cut = cut.map(|s| [p[0] + s * (q[0] - p[0]), p[1] + s * (q[1] - p[1])]);
    let mut turns = inside.chain(cut).map(|p| p[1].atan2(p[0]));
    let first = turns.next()?;
    let [mut low, mut high] = [0.0_f64; 2];
    for turn in turns {
        let by = (turn - first + PI).rem_euclid(TAU) - PI;
        (low, high) = (low.min(by), high.max(by));
    }
    let start = (first + low).rem_euclid(TAU);
    Some([start, start + high - low])
}

/// On how many sides of the axis walls are that lie so ([`turned_over`]): on two, where nowhere half a turn
/// is open, and all round it, where no two gaps are three quarters of one together either. (So two ribs that
/// face each other are no hole; the walls of a slot are one, as long as they reach well into the footprint.)
fn sides(mut walls: Vec<[f64; 2]>) -> Sides {
    walls.sort_by(|a, b| a[0].total_cmp(&b[0]));
    // (What goes on past a whole turn is at its beginning, too.)
    let last = walls.iter().map(|w| w[1]).reduce(f64::max);
    let Some(mut to) = last.map(|end| end - TAU) else {
        return Sides::One;
    };
    let [mut widest, mut second] = [0.0_f64; 2];
    for [start, end] in walls {
        let open = start - to;
        if open > widest {
            (widest, second) = (open, widest);
        } else {
            second = second.max(open);
        }
        to = to.max(end);
    }
    if widest >= PI - 1e-6 {
        Sides::One
    } else if widest + second >= 1.5 * PI {
        Sides::Two
    } else {
        Sides::All
    }
}

/// How near the line from `p` to `q` comes to the axis.
fn from_axis(p: [f64; 3], q: [f64; 3]) -> f64 {
    let d = [q[0] - p[0], q[1] - p[1]];
    let long = dot(d, d);
    let s = match long > 0.0 {
        true => (-dot([p[0], p[1]], d) / long).clamp(0.0, 1.0),
        false => 0.0,
    };
    (p[0] + s * d[0]).hypot(p[1] + s * d[1])
}
