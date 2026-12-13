//! A bounding volume hierarchy over boxes: which items may a ray, or a plane, meet.

use super::camera::Ray;
use super::math::*;

/// Items per leaf at most.
const LEAF: usize = 4;
const BINS: usize = 12;

struct Node {
    min: [f32; 3],
    /// The first item of a leaf, or the left child (the right one follows it).
    first: u32,
    max: [f32; 3],
    /// 0 for an inner node.
    count: u32,
}

impl Node {
    fn bounds(&self) -> Aabb {
        Aabb {
            min: self.min,
            max: self.max,
        }
    }
}

/// Built once per scene; holds indices into the list of boxes it was built from.
#[derive(Default)]
pub struct Bvh {
    nodes: Vec<Node>,
    items: Vec<u32>,
}

#[derive(Clone, Copy)]
struct Item {
    bounds: Aabb,
    center: [f32; 3],
    index: u32,
}

fn half_area(b: &Aabb) -> f32 {
    if b.is_empty() {
        return 0.0;
    }
    let d: [f32; 3] = std::array::from_fn(|k| b.max[k] - b.min[k]);
    d[0] * d[1] + d[1] * d[2] + d[2] * d[0]
}

impl Bvh {
    /// Binned surface-area splits. Empty boxes are left out.
    pub fn build(boxes: &[Aabb]) -> Bvh {
        let mut items: Vec<Item> = boxes
            .iter()
            .enumerate()
            .filter(|(_, b)| !b.is_empty())
            .map(|(i, b)| Item {
                // A hair of room, so a ray along a flat box is not lost to rounding.
                bounds: Aabb {
                    min: b.min.map(|x| x - x.abs() * 1e-6 - 1e-6),
                    max: b.max.map(|x| x + x.abs() * 1e-6 + 1e-6),
                },
                center: std::array::from_fn(|k| 0.5 * (b.min[k] + b.max[k])),
                index: i as u32,
            })
            .collect();
        if items.is_empty() {
            return Bvh::default();
        }
        let mut nodes = vec![Node {
            min: [0.0; 3],
            first: 0,
            max: [0.0; 3],
            count: 0,
        }];
        let mut todo = vec![(0usize, 0usize, items.len())];
        while let Some((at, from, to)) = todo.pop() {
            let slice = &mut items[from..to];
            let mut bounds = Aabb::EMPTY;
            let mut centers = Aabb::EMPTY;
            for it in slice.iter() {
                bounds.merge(&it.bounds);
                centers.grow(it.center);
            }
            nodes[at].min = bounds.min;
            nodes[at].max = bounds.max;
            let split = if slice.len() <= LEAF {
                None
            } else {
                split(slice, &centers)
            };
            match split {
                Some(mid) => {
                    let left = nodes.len();
                    nodes[at].first = left as u32;
                    for _ in 0..2 {
                        nodes.push(Node {
                            min: [0.0; 3],
                            first: 0,
                            max: [0.0; 3],
                            count: 0,
                        });
                    }
                    todo.push((left + 1, from + mid, to));
                    todo.push((left, from, from + mid));
                }
                None => {
                    nodes[at].first = from as u32;
                    nodes[at].count = (to - from) as u32;
                }
            }
        }
        Bvh {
            nodes,
            items: items.iter().map(|i| i.index).collect(),
        }
    }

    /// Visit the items whose box the ray meets before `reach`, roughly nearest first.
    /// `hit` may shorten `reach` to skip what lies behind.
    pub fn cast(&self, ray: &Ray, reach: &mut f64, mut hit: impl FnMut(u32, &mut f64)) {
        let Some(root) = self.nodes.first() else {
            return;
        };
        let Some(t) = enter(&root.bounds(), ray, 0.0) else {
            return;
        };
        let mut todo = vec![(t, 0usize)];
        while let Some((t, at)) = todo.pop() {
            if t > *reach {
                continue;
            }
            let n = &self.nodes[at];
            if n.count > 0 {
                let from = n.first as usize;
                for i in &self.items[from..from + n.count as usize] {
                    hit(*i, reach);
                }
                continue;
            }
            let l = n.first as usize;
            let a = enter(&self.nodes[l].bounds(), ray, 0.0).map(|t| (t, l));
            let b = enter(&self.nodes[l + 1].bounds(), ray, 0.0).map(|t| (t, l + 1));
            match (a, b) {
                (Some(a), Some(b)) => {
                    // The nearer one is taken off the stack first.
                    let (near, far) = if a.0 <= b.0 { (a, b) } else { (b, a) };
                    todo.push(far);
                    todo.push(near);
                }
                (Some(x), None) | (None, Some(x)) => todo.push(x),
                (None, None) => {}
            }
        }
    }

    /// Visit the items that may come within `radius(box)` of the ray.
    pub fn around(&self, ray: &Ray, radius: impl Fn(&Aabb) -> f64, mut visit: impl FnMut(u32)) {
        let mut todo = Vec::new();
        if !self.nodes.is_empty() {
            todo.push(0usize);
        }
        while let Some(at) = todo.pop() {
            let n = &self.nodes[at];
            let b = n.bounds();
            if enter(&b, ray, radius(&b)).is_none() {
                continue;
            }
            if n.count > 0 {
                let from = n.first as usize;
                self.items[from..from + n.count as usize]
                    .iter()
                    .for_each(|i| visit(*i));
            } else {
                todo.push(n.first as usize + 1);
                todo.push(n.first as usize);
            }
        }
    }

    /// Visit the items whose box reaches from below `offset` to above it along `normal`.
    pub fn crossing(&self, normal: Vec3, offset: f64, mut visit: impl FnMut(u32)) {
        let mut todo = Vec::new();
        if !self.nodes.is_empty() {
            todo.push(0usize);
        }
        while let Some(at) = todo.pop() {
            let n = &self.nodes[at];
            let (lo, hi) = n.bounds().range_along(normal);
            if lo > offset || hi < offset {
                continue;
            }
            if n.count > 0 {
                let from = n.first as usize;
                self.items[from..from + n.count as usize]
                    .iter()
                    .for_each(|i| visit(*i));
            } else {
                todo.push(n.first as usize + 1);
                todo.push(n.first as usize);
            }
        }
    }
}

/// Sort `items` into two halves and return where the second starts; `None` when splitting
/// does not pay.
fn split(items: &mut [Item], centers: &Aabb) -> Option<usize> {
    let mut best: Option<(f32, usize, usize)> = None;
    for axis in 0..3 {
        let lo = centers.min[axis];
        let width = centers.max[axis] - lo;
        // Also false for a box that is not finite.
        if !(width > 0.0 && width.is_finite()) {
            continue;
        }
        let scale = BINS as f32 / width;
        let mut bins = [(Aabb::EMPTY, 0usize); BINS];
        for it in items.iter() {
            let b = &mut bins[(((it.center[axis] - lo) * scale) as usize).min(BINS - 1)];
            b.0.merge(&it.bounds);
            b.1 += 1;
        }
        // Cost of everything right of each boundary, then sweep from the left.
        let mut right = [(0.0_f32, 0usize); BINS];
        let mut acc = (Aabb::EMPTY, 0usize);
        for k in (1..BINS).rev() {
            acc.0.merge(&bins[k].0);
            acc.1 += bins[k].1;
            right[k] = (half_area(&acc.0) * acc.1 as f32, acc.1);
        }
        let mut acc = (Aabb::EMPTY, 0usize);
        for k in 1..BINS {
            acc.0.merge(&bins[k - 1].0);
            acc.1 += bins[k - 1].1;
            if acc.1 == 0 || right[k].1 == 0 {
                continue;
            }
            let cost = half_area(&acc.0) * acc.1 as f32 + right[k].0;
            if best.is_none_or(|b| cost < b.0) {
                best = Some((cost, axis, k));
            }
        }
    }
    let Some((_, axis, k)) = best else {
        // All centers in one place: halve the list, so leaves stay small.
        return (items.len() > 4 * LEAF).then_some(items.len() / 2);
    };
    let lo = centers.min[axis];
    let scale = BINS as f32 / (centers.max[axis] - lo);
    let mut mid = 0;
    for i in 0..items.len() {
        let bin = (((items[i].center[axis] - lo) * scale) as usize).min(BINS - 1);
        if bin < k {
            items.swap(i, mid);
            mid += 1;
        }
    }
    (mid > 0 && mid < items.len()).then_some(mid)
}

/// Where the ray enters the box grown by `pad`; `None` if it misses it.
fn enter(b: &Aabb, ray: &Ray, pad: f64) -> Option<f64> {
    let (mut t0, mut t1) = (ray.t_min, f64::INFINITY);
    for k in 0..3 {
        let (lo, hi) = (f64::from(b.min[k]) - pad, f64::from(b.max[k]) + pad);
        let (o, d) = (ray.origin[k], ray.dir[k]);
        if d == 0.0 {
            if o < lo || o > hi {
                return None;
            }
            continue;
        }
        let inv = 1.0 / d;
        let (a, c) = ((lo - o) * inv, (hi - o) * inv);
        t0 = t0.max(a.min(c));
        t1 = t1.min(a.max(c));
        if t0 > t1 {
            return None;
        }
    }
    Some(t0)
}
