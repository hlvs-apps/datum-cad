// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of the parts of TKMath's `BVH` that find boxes: `BVH_Box<double, 3>`, `BVH_BoxSet` with
//! `BVH_LinearBuilder` (`BVH_RadixSorter`), `BVH_Traverse` and `BVH_PairTraverse`.
//!
//! The order in which a traversal meets the elements is OCCT's: algorithms give their results in that order.

use crate::BndBox;

/// `BVH_Box<double, 3>`; a box that holds nothing is not valid.
#[derive(Debug, Clone, Copy)]
pub struct BvhBox3 {
    pub cmin: [f64; 3],
    pub cmax: [f64; 3],
    pub is_valid: bool,
}

impl Default for BvhBox3 {
    fn default() -> Self {
        Self::invalid()
    }
}

impl BvhBox3 {
    #[inline]
    pub const fn invalid() -> Self {
        Self { cmin: [f64::MAX; 3], cmax: [-f64::MAX; 3], is_valid: false }
    }

    #[inline]
    pub fn from_minmax(cmin: [f64; 3], cmax: [f64; 3]) -> Self {
        Self { cmin, cmax, is_valid: true }
    }

    /// `Bnd_Tools::Bnd2BVH(const Bnd_Box&)`.
    #[inline]
    pub fn from_bnd(bx: &BndBox) -> Option<Self> {
        let (x0, y0, z0, x1, y1, z1) = bx.get().ok()?;
        Some(Self::from_minmax([x0, y0, z0], [x1, y1, z1]))
    }

    #[inline]
    pub fn combine(&mut self, other: &Self) {
        if other.is_valid {
            for i in 0..3 {
                self.cmin[i] = min(self.cmin[i], other.cmin[i]);
                self.cmax[i] = max(self.cmax[i], other.cmax[i]);
            }
            self.is_valid = true;
        }
    }

    /// `IsOut(theMinPoint, theMaxPoint)`.
    #[inline]
    pub fn is_out_minmax(&self, omin: [f64; 3], omax: [f64; 3]) -> bool {
        !self.is_valid || (0..3).any(|i| self.cmin[i] > omax[i] || self.cmax[i] < omin[i])
    }

    #[inline]
    pub fn is_out(&self, other: &Self) -> bool {
        !other.is_valid || self.is_out_minmax(other.cmin, other.cmax)
    }

    /// `Contains(theMinPoint, theMaxPoint, hasOverlap)`: whether the other box is inside, and whether they overlap.
    #[inline]
    pub fn contains_minmax(&self, omin: [f64; 3], omax: [f64; 3]) -> (bool, bool) {
        if !self.is_valid {
            return (false, false);
        }
        let mut inside = true;
        for i in 0..3 {
            if !(self.cmin[i] <= omax[i] && self.cmax[i] >= omin[i]) {
                return (false, false);
            }
            inside = inside && self.cmin[i] <= omin[i] && self.cmax[i] >= omax[i];
        }
        (inside, true)
    }

    #[inline]
    fn center(&self) -> [f64; 3] {
        [0, 1, 2].map(|i| (self.cmin[i] + self.cmax[i]) * 0.5)
    }
}

#[inline]
fn min(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}
#[inline]
fn max(a: f64, b: f64) -> f64 {
    if a < b {
        b
    } else {
        a
    }
}

/// A node of a `BVH_Tree<double, 3>`: two children, or the primitives from `first` to `last`.
#[derive(Debug, Clone, Copy)]
enum Kind {
    Inner { left: u32, right: u32 },
    Leaf { first: u32, last: u32 },
}

#[derive(Debug, Clone, Copy)]
struct Node {
    kind: Kind,
    cmin: [f64; 3],
    cmax: [f64; 3],
}

/// `BVH_BoxSet<double, 3, D>` with a `BVH_LinearBuilder`, which sorts the elements when it builds the tree.
#[derive(Debug, Clone)]
pub struct BoxSet<D> {
    elements: Vec<D>,
    boxes: Vec<BvhBox3>,
    nodes: Vec<Node>,
    leaf_node_size: usize,
}

impl<D> Default for BoxSet<D> {
    fn default() -> Self {
        Self::with_capacity(0)
    }
}

/// Elements in a leaf (`BVH_Constants_LeafNodeSizeDefault`).
const LEAF_NODE_SIZE: usize = 5;

impl<D> BoxSet<D> {
    pub fn with_capacity(n: usize) -> Self {
        Self::with_leaf_size(n, LEAF_NODE_SIZE)
    }

    /// `BVH_LinearBuilder(theLeafNodeSize)`: up to this many elements in a leaf.
    pub fn with_leaf_size(n: usize, leaf_node_size: usize) -> Self {
        Self { elements: Vec::with_capacity(n), boxes: Vec::with_capacity(n), nodes: Vec::new(), leaf_node_size }
    }

    pub fn clear(&mut self) {
        self.elements.clear();
        self.boxes.clear();
        self.nodes.clear();
    }

    pub fn add(&mut self, element: D, bx: BvhBox3) {
        self.elements.push(element);
        self.boxes.push(bx);
    }

    pub fn len(&self) -> usize {
        self.boxes.len()
    }

    pub fn is_empty(&self) -> bool {
        self.boxes.is_empty()
    }

    pub fn element(&self, index: usize) -> &D {
        &self.elements[index]
    }

    pub fn bvh_box(&self, index: usize) -> &BvhBox3 {
        &self.boxes[index]
    }

    /// `BVH_LinearBuilder::Build`.
    pub fn build(&mut self) {
        self.nodes.clear();
        if self.boxes.is_empty() {
            return;
        }
        let codes = self.sort();
        self.emit_hierarchy(&codes, 29, 0, codes.len());
        self.update_bounds(0);
    }

    /// `BVH_RadixSorter::Perform`: the elements along the Morton curve; their codes.
    fn sort(&mut self) -> Vec<u32> {
        let mut all = BvhBox3::invalid();
        self.boxes.iter().for_each(|b| all.combine(b));
        const DIMENSION: f64 = 1024.0;
        let scale = [0, 1, 2].map(|i| DIMENSION / max(1e-5, all.cmax[i] - all.cmin[i]));
        let mut links: Vec<(u32, u32)> = self
            .boxes
            .iter()
            .enumerate()
            .map(|(k, b)| {
                let c = b.center();
                let v = [0, 1, 2].map(|i| (((c[i] - all.cmin[i]) * scale[i]).floor() as i32).clamp(0, 1023) as u32);
                (spread(v[0]) | spread(v[1]) << 1 | spread(v[2]) << 2, k as u32)
            })
            .collect();
        radix(&mut links, 29);
        let mut place = vec![0usize; links.len()];
        links.iter().enumerate().for_each(|(at, l)| place[l.1 as usize] = at);
        let mut i = 0;
        while i < place.len() {
            occt_parallel::tick();
            let to = place[i];
            if to == i {
                i += 1;
            } else {
                self.elements.swap(i, to);
                self.boxes.swap(i, to);
                place.swap(i, to);
            }
        }
        links.into_iter().map(|l| l.0).collect()
    }

    /// `emitHierachy`: the node over the elements from `start` to `end`.
    fn emit_hierarchy(&mut self, codes: &[u32], digit: i32, start: usize, end: usize) -> u32 {
        let at = self.nodes.len() as u32;
        let node = |kind| Node { kind, cmin: [0.0; 3], cmax: [0.0; 3] };
        if end - start <= self.leaf_node_size {
            self.nodes.push(node(Kind::Leaf { first: start as u32, last: end as u32 - 1 }));
            return at;
        }
        let middle = if digit < 0 {
            (start + end) / 2
        } else {
            start + codes[start..end].partition_point(|c| c & (1 << digit) == 0)
        };
        if middle == start || middle == end {
            return self.emit_hierarchy(codes, digit - 1, start, end);
        }
        self.nodes.push(node(Kind::Inner { left: 0, right: 0 }));
        let left = self.emit_hierarchy(codes, digit - 1, start, middle);
        let right = self.emit_hierarchy(codes, digit - 1, middle, end);
        self.nodes[at as usize].kind = Kind::Inner { left, right };
        at
    }

    /// `BVH::UpdateBounds`.
    fn update_bounds(&mut self, at: usize) -> BvhBox3 {
        let mut b = BvhBox3::invalid();
        match self.nodes[at].kind {
            Kind::Inner { left, right } => {
                b.combine(&self.update_bounds(left as usize));
                b.combine(&self.update_bounds(right as usize));
            }
            Kind::Leaf { first, last } => {
                (first..=last).for_each(|i| b.combine(&self.boxes[i as usize]));
            }
        }
        (self.nodes[at].cmin, self.nodes[at].cmax) = (b.cmin, b.cmax);
        b
    }

    /// `BVH_Traverse::Select`: how many elements the visitor has accepted.
    pub fn select<V: Traverse>(&self, v: &mut V) -> usize {
        let (mut stack, mut accepted) = (Vec::with_capacity(32), 0);
        if self.nodes.is_empty() {
            return 0;
        }
        let (mut at, mut metric) = (0u32, V::Metric::default());
        loop {
            occt_parallel::tick();
            let mut next = None;
            match self.nodes[at as usize].kind {
                Kind::Inner { left, right } if v.accept_metric(&metric) => {
                    next = Some((left, metric));
                    stack.push((right, metric));
                }
                Kind::Inner { left, right } => {
                    let (l, r) = (&self.nodes[left as usize], &self.nodes[right as usize]);
                    let l = v.look(&l.cmin, &l.cmax).map(|m| (left, m));
                    if v.stop() {
                        return accepted;
                    }
                    let r = v.look(&r.cmin, &r.cmax).map(|m| (right, m));
                    if v.stop() {
                        return accepted;
                    }
                    next = match (l, r) {
                        (Some(l), Some(r)) => {
                            let left_first = v.is_metric_better(&l.1, &r.1);
                            stack.push(if left_first { r } else { l });
                            Some(if left_first { l } else { r })
                        }
                        (l, r) => l.or(r),
                    };
                }
                Kind::Leaf { first, last } => {
                    for i in first..=last {
                        accepted += usize::from(v.accept(i as usize, &metric));
                        if v.stop() {
                            return accepted;
                        }
                    }
                }
            }
            (at, metric) = match next {
                Some(n) => n,
                None => loop {
                    occt_parallel::tick();
                    let Some(n) = stack.pop() else { return accepted };
                    if !v.reject_metric(&n.1) {
                        break n;
                    }
                },
            };
        }
    }

    /// `BVH_PairTraverse::Select`: how many pairs the visitor has accepted.
    pub fn select_pairs<E, V: PairTraverse>(&self, other: &BoxSet<E>, v: &mut V) -> usize {
        let (mut stack, mut accepted) = (Vec::with_capacity(96), 0);
        if self.nodes.is_empty() || other.nodes.is_empty() {
            return 0;
        }
        let look = |v: &mut V, a: u32, b: u32| {
            let (p, q) = (&self.nodes[a as usize], &other.nodes[b as usize]);
            v.look(&p.cmin, &p.cmax, &q.cmin, &q.cmax)
        };
        let mut at = (0u32, 0u32);
        loop {
            occt_parallel::tick();
            let mut kept: Vec<(u32, u32, V::Metric)> = Vec::new();
            let mut children = |v: &mut V, a: u32, b: u32| {
                if let Some(m) = look(v, a, b) {
                    let mut to = kept.len();
                    while to > 0 && v.is_metric_better(&m, &kept[to - 1].2) {
                        occt_parallel::tick();
                        to -= 1;
                    }
                    kept.insert(to, (a, b, m));
                }
            };
            match (self.nodes[at.0 as usize].kind, other.nodes[at.1 as usize].kind) {
                (Kind::Leaf { first: a, last: b }, Kind::Leaf { first: c, last: d }) => {
                    if look(v, at.0, at.1).is_some() {
                        for i in a..=b {
                            for j in c..=d {
                                accepted += usize::from(v.accept(i as usize, j as usize));
                                if v.stop() {
                                    return accepted;
                                }
                            }
                        }
                    }
                }
                (Kind::Inner { left: a, right: b }, Kind::Inner { left: c, right: d }) => {
                    children(v, a, c);
                    children(v, a, d);
                    children(v, b, c);
                    children(v, b, d);
                }
                (Kind::Inner { left, right }, _) => {
                    children(v, left, at.1);
                    children(v, right, at.1);
                }
                (_, Kind::Inner { left, right }) => {
                    children(v, at.0, left);
                    children(v, at.0, right);
                }
            }
            let first = (!kept.is_empty()).then(|| kept.remove(0));
            stack.extend(kept);
            let next = match first {
                Some(n) => n,
                None => loop {
                    occt_parallel::tick();
                    let Some(n) = stack.pop() else { return accepted };
                    if !v.reject_metric(&n.2) {
                        break n;
                    }
                },
            };
            at = (next.0, next.1);
        }
    }
}

/// `BVH_Traverse<double, 3, Set, Metric>`.
pub trait Traverse {
    type Metric: Copy + Default;
    /// `RejectNode`: nothing if the box is out of question, else its metric.
    fn look(&mut self, cmin: &[f64; 3], cmax: &[f64; 3]) -> Option<Self::Metric>;
    /// `Accept` for the element at a place in the set.
    fn accept(&mut self, index: usize, metric: &Self::Metric) -> bool;
    /// `AcceptMetric`: both children are taken without a look.
    fn accept_metric(&self, _: &Self::Metric) -> bool {
        false
    }
    fn is_metric_better(&self, _left: &Self::Metric, _right: &Self::Metric) -> bool {
        true
    }
    fn reject_metric(&self, _: &Self::Metric) -> bool {
        false
    }
    fn stop(&self) -> bool {
        false
    }
}

/// `BVH_PairTraverse<double, 3, Set, Metric>`.
pub trait PairTraverse {
    type Metric: Copy + Default;
    fn look(&mut self, amin: &[f64; 3], amax: &[f64; 3], bmin: &[f64; 3], bmax: &[f64; 3]) -> Option<Self::Metric>;
    fn accept(&mut self, first: usize, second: usize) -> bool;
    fn is_metric_better(&self, _left: &Self::Metric, _right: &Self::Metric) -> bool {
        true
    }
    fn reject_metric(&self, _: &Self::Metric) -> bool {
        false
    }
    fn stop(&self) -> bool {
        false
    }
}

/// Ten bits, each followed by two zeros (`BVH::THE_MORTON_LUT`).
fn spread(v: u32) -> u32 {
    (0..10).fold(0, |s, i| s | (v >> i & 1) << (3 * i))
}

/// `BVH::RadixSorter`: sorted by the bits from `digit` down, in the way of libstdc++'s `std::partition`.
fn radix(links: &mut [(u32, u32)], digit: i32) {
    if links.is_empty() || digit < 0 {
        return;
    }
    let left = |l: &(u32, u32)| l.0 & (1 << digit) == 0;
    let (mut first, mut last) = (0, links.len());
    loop {
        occt_parallel::tick();
        while first != last && left(&links[first]) {
            occt_parallel::tick();
            first += 1;
        }
        if first == last {
            break;
        }
        last -= 1;
        while first != last && !left(&links[last]) {
            occt_parallel::tick();
            last -= 1;
        }
        if first == last {
            break;
        }
        links.swap(first, last);
        first += 1;
    }
    let (a, b) = links.split_at_mut(first);
    radix(a, digit - 1);
    radix(b, digit - 1);
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Hits(BvhBox3, Vec<usize>);
    impl Traverse for Hits {
        type Metric = ();
        fn look(&mut self, a: &[f64; 3], b: &[f64; 3]) -> Option<()> {
            (!self.0.is_out_minmax(*a, *b)).then_some(())
        }
        fn accept(&mut self, i: usize, _: &()) -> bool {
            self.1.push(i);
            true
        }
    }

    /// Every box that meets the query is found, whatever the tree looks like.
    #[test]
    fn finds_what_a_plain_loop_finds() {
        let mut x = 7u64;
        let mut next = || {
            x = x.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            (x >> 40) as f64 / (1u64 << 24) as f64
        };
        let mut set = BoxSet::with_capacity(500);
        for i in 0..500 {
            let c = [next() * 100.0, next() * 100.0, if i % 3 == 0 { 0.0 } else { next() }];
            let r = next() * 3.0;
            set.add(i, BvhBox3::from_minmax(c.map(|v| v - r), c.map(|v| v + r)));
        }
        let plain = set.clone();
        set.build();
        for _ in 0..200 {
            let c = [next() * 100.0, next() * 100.0, next()];
            let q = BvhBox3::from_minmax(c.map(|v| v - 2.0), c.map(|v| v + 2.0));
            let mut h = Hits(q, vec![]);
            set.select(&mut h);
            let mut got: Vec<i32> =
                h.1.iter().filter(|&&i| !q.is_out(set.bvh_box(i))).map(|&i| *set.element(i)).collect();
            got.sort();
            let want: Vec<i32> =
                (0..500).filter(|&i| !q.is_out(plain.bvh_box(i))).map(|i| *plain.element(i)).collect();
            assert_eq!(got, want);
        }
    }
}
