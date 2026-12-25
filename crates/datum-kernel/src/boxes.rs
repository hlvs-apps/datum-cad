//! The parts of a surface by their boxes: which lie near one another, or above a place.

use occt_gp::XYZ;
use occt_parallel::work;

/// A direction in which no wall of a usual part stands.
pub(crate) const UP: XYZ = XYZ::new(0.38196601, 0.27639320, 0.88167787);

/// A box along the axes.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Aabb {
    pub(crate) low: [f64; 3],
    pub(crate) high: [f64; 3],
}

impl Aabb {
    /// The box of nothing.
    const NONE: Aabb = Aabb {
        low: [f64::INFINITY; 3],
        high: [f64::NEG_INFINITY; 3],
    };

    pub(crate) fn of(points: &[XYZ]) -> Aabb {
        points.iter().fold(Aabb::NONE, |b, p| {
            let p = [p.x(), p.y(), p.z()];
            b.with(&Aabb { low: p, high: p })
        })
    }

    pub(crate) fn with(&self, other: &Aabb) -> Aabb {
        Aabb {
            low: std::array::from_fn(|k| self.low[k].min(other.low[k])),
            high: std::array::from_fn(|k| self.high[k].max(other.high[k])),
        }
    }

    /// Whether the two come within `room` of each other.
    pub(crate) fn meets(&self, other: &Aabb, room: f64) -> bool {
        (0..3).all(|k| self.low[k] <= other.high[k] + room && other.low[k] <= self.high[k] + room)
    }

    /// Whether the line from `p` along [`UP`] comes within `room` of the box.
    pub(crate) fn is_above(&self, p: &XYZ, room: f64) -> bool {
        let (p, up) = ([p.x(), p.y(), p.z()], [UP.x(), UP.y(), UP.z()]);
        let (mut from, mut to) = (0.0f64, f64::INFINITY);
        for k in 0..3 {
            let all = room + 1e-9 * (1.0 + p[k].abs());
            from = from.max((self.low[k] - all - p[k]) / up[k]);
            to = to.min((self.high[k] + all - p[k]) / up[k]);
        }
        from <= to
    }
}

/// Boxes in a tree. A part is named by its place in the list that the tree was made of.
pub(crate) struct Boxes {
    nodes: Vec<Node>,
    /// The parts in the order of the leaves.
    parts: Vec<usize>,
}

struct Node {
    around: Aabb,
    below: Below,
}

#[derive(Clone, Copy)]
enum Below {
    /// Two nodes.
    Nodes([usize; 2]),
    /// The parts between two places of `Boxes::parts`.
    Parts(usize, usize),
}

/// So many parts are looked at one by one.
const LEAF: usize = 4;

impl Boxes {
    pub(crate) fn new(boxes: &[Aabb]) -> Boxes {
        let mut tree = Boxes {
            nodes: Vec::new(),
            parts: (0..boxes.len()).collect(),
        };
        if !boxes.is_empty() {
            tree.add(boxes, 0, boxes.len());
        }
        tree
    }

    /// Adds the node over the parts from `from` to `to`, and those below it; its place.
    fn add(&mut self, boxes: &[Aabb], from: usize, to: usize) -> usize {
        let parts = &mut self.parts[from..to];
        let around = parts.iter().fold(Aabb::NONE, |b, &i| b.with(&boxes[i]));
        let place = self.nodes.len();
        let below = Below::Parts(from, to);
        self.nodes.push(Node { around, below });
        if parts.len() > LEAF {
            let long = |k: &usize| around.high[*k] - around.low[*k];
            let axis = (0..3)
                .max_by(|a, b| long(a).total_cmp(&long(b)))
                .unwrap_or(0);
            // In two halves by where the parts are along the longest side. (Of two in one place the first one in the
            // list comes first, so the tree is always the same.)
            let at = |i: usize| boxes[i].low[axis] + boxes[i].high[axis];
            let half = parts.len() / 2;
            parts.select_nth_unstable_by(half, |&a, &b| at(a).total_cmp(&at(b)).then(a.cmp(&b)));
            let halves = [
                self.add(boxes, from, from + half),
                self.add(boxes, from + half, to),
            ];
            self.nodes[place].below = Below::Nodes(halves);
        }
        place
    }

    /// Calls `look` with the parts in the boxes that `meets` takes, and maybe with others beside them.
    pub(crate) fn visit(&self, mut meets: impl FnMut(&Aabb) -> bool, mut look: impl FnMut(usize)) {
        let mut todo = Vec::from_iter((!self.nodes.is_empty()).then_some(0));
        while let Some(node) = todo.pop() {
            work::tick();
            let node = &self.nodes[node];
            if !meets(&node.around) {
                continue;
            }
            match node.below {
                Below::Nodes(two) => todo.extend(two),
                Below::Parts(from, to) => self.parts[from..to].iter().for_each(|&i| look(i)),
            }
        }
    }

    /// Whether `is` holds for a part of this tree and one of `other` that may be within `room` of each other.
    pub(crate) fn any_pair(
        &self,
        other: &Boxes,
        room: f64,
        mut is: impl FnMut(usize, usize) -> bool,
    ) -> bool {
        let both = !self.nodes.is_empty() && !other.nodes.is_empty();
        let mut todo = Vec::from_iter(both.then_some((0, 0)));
        while let Some((a, b)) = todo.pop() {
            work::tick();
            let (one, two) = (&self.nodes[a], &other.nodes[b]);
            if !one.around.meets(&two.around, room) {
                continue;
            }
            match (one.below, two.below) {
                (Below::Parts(from, to), Below::Parts(from_b, to_b)) => {
                    let theirs = &other.parts[from_b..to_b];
                    if (self.parts[from..to].iter()).any(|&i| theirs.iter().any(|&j| is(i, j))) {
                        return true;
                    }
                }
                (Below::Nodes(x), Below::Nodes(y)) => {
                    todo.extend(x.iter().flat_map(|&x| y.map(|y| (x, y))));
                }
                (Below::Nodes(x), Below::Parts(..)) => todo.extend(x.map(|x| (x, b))),
                (Below::Parts(..), Below::Nodes(y)) => todo.extend(y.map(|y| (a, y))),
            }
        }
        false
    }

    /// The same for any two parts of this tree, i < j, each two once.
    pub(crate) fn any_two(&self, room: f64, mut is: impl FnMut(usize, usize) -> bool) -> bool {
        let mut todo = Vec::from_iter((!self.nodes.is_empty()).then_some((0, 0)));
        while let Some((a, b)) = todo.pop() {
            work::tick();
            let (one, two) = (&self.nodes[a], &self.nodes[b]);
            if a == b {
                if let Below::Nodes([x, y]) = one.below {
                    todo.extend([(x, x), (y, y), (x, y)]);
                    continue;
                }
            } else if !one.around.meets(&two.around, room) {
                continue;
            }
            match (one.below, two.below) {
                (Below::Parts(from, to), Below::Parts(from_b, to_b)) => {
                    for i in from..to {
                        work::tick();
                        for j in if a == b { i + 1..to } else { from_b..to_b } {
                            work::tick();
                            let (i, j) = (self.parts[i], self.parts[j]);
                            if is(i.min(j), i.max(j)) {
                                return true;
                            }
                        }
                    }
                }
                (Below::Nodes(x), Below::Nodes(y)) => {
                    todo.extend(x.iter().flat_map(|&x| y.map(|y| (x, y))));
                }
                (Below::Nodes(x), Below::Parts(..)) => todo.extend(x.map(|x| (x, b))),
                (Below::Parts(..), Below::Nodes(y)) => todo.extend(y.map(|y| (a, y))),
            }
        }
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeSet;

    fn some_boxes(n: usize, mut seed: u64) -> Vec<Aabb> {
        let mut random = || {
            seed = seed
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            (seed >> 40) as f64 / (1u64 << 24) as f64
        };
        let mut one = || {
            let low = [random(), random(), random()].map(|x| (8.0 * x).floor());
            let size = [random(), random(), random()];
            let high = std::array::from_fn(|k| low[k] + size[k]);
            Aabb { low, high }
        };
        (0..n).map(|_| one()).collect()
    }

    /// Whatever the tree looks like, it leaves out none that every box asked for itself would give.
    #[test]
    fn a_tree_finds_all_that_is_there() {
        for n in [0, 1, 4, 5, 300] {
            let (a, b) = (some_boxes(n, 1), some_boxes(200, 2));
            let (tree, other) = (Boxes::new(&a), Boxes::new(&b));
            let mut found = BTreeSet::new();
            assert!(!tree.any_two(0.1, |i, j| {
                assert!(i < j && (found.insert((i, j)) || !a[i].meets(&a[j], 0.1)));
                false
            }));
            let two = |(i, j): &(usize, usize)| i < j && a[*i].meets(&a[*j], 0.1);
            let all = (0..n).flat_map(|i| (0..n).map(move |j| (i, j))).filter(two);
            assert_eq!(all.filter(|pair| !found.contains(pair)).count(), 0);

            let mut found = BTreeSet::new();
            tree.any_pair(&other, 0.0, |i, j| {
                found.insert((i, j));
                false
            });
            for (i, a) in a.iter().enumerate() {
                work::tick();
                assert!((0..b.len()).all(|j| !a.meets(&b[j], 0.0) || found.contains(&(i, j))));
            }
            let mut seen = BTreeSet::new();
            let p = XYZ::new(1.0, 1.5, -2.0);
            tree.visit(|b| b.is_above(&p, 0.0), |i| assert!(seen.insert(i)));
            assert!((0..n).all(|i| !a[i].is_above(&p, 0.0) || seen.contains(&i)));
        }
    }
}
