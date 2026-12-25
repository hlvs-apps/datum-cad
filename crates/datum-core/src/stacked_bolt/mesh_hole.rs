//! The round holes of a mesh.
//!
//! An STL lists none. The facets of a round wall tell its axis exactly, though: each stands square to the
//! line from its own middle to that. What is not round, or has a draft, is not found.

use std::collections::BTreeMap;

/// Two facets whose corners are nearer than this (mm) meet there.
const SAME_CORNER_MM: f64 = 1e-4;

/// A facet that leans by more than this (its rise over its run) is of no upright wall. (One between two rims
/// that are divided differently leans a little.)
const UPRIGHT: f64 = 0.03;

/// Facets of one wall agree on its axis to this (mm).
const SAME_AXIS_MM: f64 = 5e-3;

/// So many facets are kept in one cell of a [`Net`]: a wall has far fewer. (What stands closer is not read.)
const MAX_IN_A_CELL: usize = 500;

/// An upright facet, seen along the axis: its two ends, and which way it looks (out of the material).
#[derive(Clone, Copy)]
struct Facet {
    ends: [[f64; 2]; 2],
    out: [f64; 2],
}

fn dot(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

fn less(a: [f64; 2], b: [f64; 2]) -> [f64; 2] {
    [a[0] - b[0], a[1] - b[1]]
}

fn far(a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

impl Facet {
    /// `None`: `t` does not stand upright.
    fn of(t: &[[f64; 3]; 3]) -> Option<Facet> {
        let [u, v] = [1, 2].map(|k| -> [f64; 3] { std::array::from_fn(|i| t[k][i] - t[0][i]) });
        let out = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2]];
        let (level, up) = (out[0].hypot(out[1]), u[0] * v[1] - u[1] * v[0]);
        if level <= 0.0 || up.abs() > UPRIGHT * level {
            return None;
        }
        let mut corners = t.map(|p| [p[0], p[1]]);
        let along = |p: &[f64; 2]| dot(*p, [-out[1], out[0]]);
        corners.sort_by(|a, b| along(a).total_cmp(&along(b)));
        // (Its corners are on the wall, so what is square to the line between two of them goes to the axis,
        // also where the third one is a little beside that line.)
        let ends = [corners[0], corners[2]];
        let line = less(ends[1], ends[0]);
        let long = dot(line, line).sqrt();
        (long > SAME_CORNER_MM).then(|| Facet {
            ends,
            out: [line[1] / long, -line[0] / long],
        })
    }

    fn middle(&self) -> [f64; 2] {
        let [a, b] = self.ends;
        [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])]
    }

    /// Whether it is of a round wall of this `radius` about `axis`, to `off` (mm).
    fn is_round(&self, axis: [f64; 2], radius: f64, off: f64) -> bool {
        let ends = self
            .ends
            .iter()
            .all(|e| (far(*e, axis) - radius).abs() < off);
        ends && dot(less(axis, self.middle()), self.out) > 0.0
    }

    /// The axis of the round wall this one and the one beside it are of.
    fn axis_with(&self, other: &Facet) -> Option<[f64; 2]> {
        let meet = |a: &[f64; 2]| other.ends.iter().any(|b| far(*a, *b) < SAME_CORNER_MM);
        let turn = self.out[0] * other.out[1] - self.out[1] * other.out[0];
        if turn.abs() < 1e-6 || !self.ends.iter().any(meet) {
            return None;
        }
        let between = less(other.middle(), self.middle());
        let to = (between[0] * other.out[1] - between[1] * other.out[0]) / turn;
        let middle = self.middle();
        Some([0, 1].map(|k| middle[k] + to * self.out[k]))
    }
}

/// The point nearest to the lines on which the axis of a round wall is by each of its `facets`.
fn axis_of<'a>(facets: impl Iterator<Item = &'a Facet>) -> Option<[f64; 2]> {
    let (mut a, mut b) = ([0.0; 3], [0.0; 2]);
    for f in facets {
        let along = [-f.out[1], f.out[0]];
        let on = dot(along, f.middle());
        a[0] += along[0] * along[0];
        a[1] += along[0] * along[1];
        a[2] += along[1] * along[1];
        (b[0], b[1]) = (b[0] + on * along[0], b[1] + on * along[1]);
    }
    let whole = a[0] * a[2] - a[1] * a[1];
    let at = [a[2] * b[0] - a[1] * b[1], a[0] * b[1] - a[1] * b[0]];
    (whole > 1e-6).then(|| at.map(|x| x / whole))
}

/// The facets of a mesh by where they are, seen along the axis.
struct Net {
    cell: f64,
    facets: Vec<Facet>,
    of: BTreeMap<[i64; 2], Vec<usize>>,
}

impl Net {
    /// Of the upright facets of `mesh` that are no longer than `cell` (mm).
    fn new(mesh: &[[[f64; 3]; 3]], cell: f64) -> Net {
        let mut net = Net {
            cell,
            facets: Vec::new(),
            of: BTreeMap::new(),
        };
        for facet in mesh.iter().filter_map(Facet::of) {
            // (Two triangles make one, and a wall may be of several storeys.)
            let known = |k: &usize| {
                let f = &net.facets[*k];
                (0..2).all(|k| far(f.ends[k], facet.ends[k]) < SAME_CORNER_MM)
                    && dot(f.out, facet.out) > 0.0
            };
            let at = facet.middle();
            if far(facet.ends[0], facet.ends[1]) <= cell && !net.near(at).any(|k| known(&k)) {
                let cell = net.of.entry(net.cell_of(at)).or_default();
                if cell.len() < MAX_IN_A_CELL {
                    cell.push(net.facets.len());
                    net.facets.push(facet);
                }
            }
        }
        net
    }

    fn cell_of(&self, at: [f64; 2]) -> [i64; 2] {
        at.map(|x| (x / self.cell).floor() as i64)
    }

    /// Those that have their middle within a cell of `at`, and some more.
    fn near(&self, at: [f64; 2]) -> impl Iterator<Item = usize> + '_ {
        let [x, y] = self.cell_of(at);
        let cells = (-1..=1)
            .flat_map(move |i| (-1..=1).map(move |j| [x.saturating_add(i), y.saturating_add(j)]));
        cells.filter_map(|c| self.of.get(&c)).flatten().copied()
    }

    /// The round wall of this `radius` about `axis`, to `off` (mm).
    fn wall(&self, axis: [f64; 2], radius: f64, off: f64) -> Vec<usize> {
        let near = self.near(axis);
        near.filter(|&k| self.facets[k].is_round(axis, radius, off))
            .collect()
    }
}

/// The axes of the round holes along `+Z` between the widths `least` and `most` (mm) that `mesh` has.
pub(super) fn all(mesh: &[[[f64; 3]; 3]], [least, most]: [f64; 2]) -> Vec<[f64; 2]> {
    let net = Net::new(mesh, most);
    let mut done = vec![false; net.facets.len()];
    let mut found: Vec<[f64; 2]> = Vec::new();
    for (k, one) in net.facets.iter().enumerate() {
        if done[k] {
            continue;
        }
        let hole = net.near(one.middle()).find_map(|j| {
            // (Two narrow ones side by side tell it roughly, the whole wall well.)
            let rough = one.axis_with(&net.facets[j])?;
            let radius = far(rough, one.ends[0]);
            if !(0.9 * least..=1.1 * most).contains(&(2.0 * radius)) {
                return None;
            }
            let wall = net.wall(rough, radius, 10.0 * SAME_AXIS_MM);
            let axis = axis_of(wall.iter().map(|&k| &net.facets[k]))?;
            let radius = far(axis, one.ends[0]);
            let wall = net.wall(axis, radius, SAME_AXIS_MM);
            let corners = wall.iter().flat_map(|&k| net.facets[k].ends);
            let corners: Vec<[f64; 2]> = corners.map(|e| less(e, axis)).collect();
            let round = (least..=most).contains(&(2.0 * radius))
                && crate::bearing::round(&corners) == Some(crate::bearing::Lies::Round);
            round.then_some((axis, wall))
        });
        if let Some((axis, wall)) = hole {
            wall.into_iter().for_each(|k| done[k] = true);
            // (A recess, and the hole in its floor.)
            if !found.iter().any(|f| far(*f, axis) < SAME_AXIS_MM) {
                found.push(axis);
            }
        }
    }
    found
}
