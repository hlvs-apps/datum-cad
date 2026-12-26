//! Which triangles of a closed surface may have something else at them than the body on the one side and nothing on the
//! other.
//!
//! How often a surface goes round a place changes only on the way through the surface. So it is the same all along the
//! front of a triangle that no other one touches, and beyond its edges along the next one. For a whole patch of such
//! triangles one place tells.
//!
//! The places that a surface goes round twice, or the wrong way, make up spaces that end at triangles. None of those is
//! in a patch that was found right: they are all in doubt. And whichever way is up, one of them is above each such
//! place.

use occt_gp::XYZ;
use occt_parallel::work;

use crate::boxes::{Aabb, Boxes, UP};
use crate::nested::{least_and_most, normal_of, unit};

type Corners = [XYZ; 3];

/// A triangle, and how it faces.
#[derive(Clone, Copy)]
pub(crate) struct Flat {
    pub(crate) at: Corners,
    /// Of length 1, or 0 where the triangle is a line.
    pub(crate) normal: XYZ,
}

pub(crate) struct Doubts {
    /// The triangles in doubt as they are seen along [`UP`], and their boxes. `None`: so many are in doubt that nobody
    /// looks.
    covers: Option<(Vec<Cover>, Boxes)>,
}

/// A rectangle around a triangle as it is seen along [`UP`].
struct Cover {
    middle: XYZ,
    /// Its directions, of length 1, and how far it goes to each side in them.
    along: [(XYZ, f64); 2],
}

impl Cover {
    fn of(t: &Corners) -> Cover {
        let up = unit(UP);
        // Along its longest side: a narrow one has a narrow rectangle.
        let side = |k: usize| {
            let side = t[(k + 1) % 3] - t[k];
            side - up * side.dot(up)
        };
        let longer = |a: XYZ, b: XYZ| {
            if b.square_modulus() > a.square_modulus() {
                b
            } else {
                a
            }
        };
        let mut x = longer(longer(side(0), side(1)), side(2));
        if x.square_modulus() == 0.0 {
            x = up.crossed(XYZ::new(1.0, 0.0, 0.0));
        }
        let x = unit(x);
        let mut middle = XYZ::new(0.0, 0.0, 0.0);
        let along = [x, up.crossed(x)].map(|way| {
            let (low, high) = least_and_most(t.map(|p| p.dot(way)));
            middle += way * (0.5 * (low + high));
            (way, 0.5 * (high - low))
        });
        Cover { middle, along }
    }
}

/// Whether all of `t` lies on one side of the plane of `other`, more than `room` away from it.
fn is_beside(t: &Flat, other: &Flat, room: f64) -> bool {
    let above = t.at.map(|p| (p - other.at[0]).dot(other.normal));
    above.iter().all(|&h| h > room) || above.iter().all(|&h| h < -room)
}

/// Whether it is certain that two triangles have nothing in common but the corners that are the `same`, and the edge
/// between two of them. Then a plane goes through those and between the others, which lie more than `room` away from it.
/// `same`: which corner of `b` each one of `a` is.
fn are_apart(a: &Flat, b: &Flat, same: &[Option<usize>; 3], room: f64) -> bool {
    // The corners that they do not share, from one that they do.
    let mut along = XYZ::new(0.0, 0.0, 0.0);
    let mut from = a.at[0];
    for k in (0..3).filter(|&k| same[k].is_some()) {
        along = a.at[k] - from;
        from = a.at[k];
    }
    let of_a = (0..3)
        .filter(|&k| same[k].is_none())
        .map(|k| a.at[k] - from);
    let of_b = (0..3)
        .filter(|&k| !same.contains(&Some(k)))
        .map(|k| b.at[k] - from);
    let (of_a, of_b): (Vec<XYZ>, Vec<XYZ>) = (of_a.collect(), of_b.collect());
    let stretch = |of: &[XYZ], normal: XYZ| {
        of.iter()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(low, high), p| {
                let at = p.dot(normal);
                (at.min(low), at.max(high))
            })
    };
    let between = |normal: XYZ| {
        let least = room * normal.modulus();
        let ((low_a, high_a), (low_b, high_b)) = (stretch(&of_a, normal), stretch(&of_b, normal));
        if of_a.len() == 3 {
            return low_a > high_b + least || low_b > high_a + least;
        }
        (low_a > least && high_b < -least) || (low_b > least && high_a < -least)
    };
    match (&of_a[..], &of_b[..]) {
        ([a], [b]) => {
            // Half way between the two, as they go off from the edge.
            let along = unit(along);
            let off = |p: XYZ| unit(p - along * p.dot(along));
            between(off(*a) - off(*b))
        }
        ([a0, a1], [b0, b1]) => {
            let (x, y) = ([unit(*a0), unit(*a1)], [unit(*b0), unit(*b1)]);
            if between(x[0] + x[1] - y[0] - y[1]) {
                return true;
            }
            // Half way between the planes that touch both.
            let mut sum = XYZ::new(0.0, 0.0, 0.0);
            let mut touch = |normal: XYZ| {
                let size = normal.modulus();
                let least = 1e-9 * size;
                let ((low_a, high_a), (low_b, high_b)) = (stretch(&x, normal), stretch(&y, normal));
                if size > 0.0 && low_a >= -least && high_b <= least {
                    sum += normal * (1.0 / size);
                }
                if size > 0.0 && low_b >= -least && high_a <= least {
                    sum -= normal * (1.0 / size);
                }
            };
            for (x, y) in x.iter().flat_map(|x| y.iter().map(move |y| (x, y))) {
                work::tick();
                touch(x.crossed(*y));
            }
            touch(a.normal);
            touch(b.normal);
            for k in 0..2 {
                touch(a.normal.crossed(x[k]));
                touch(b.normal.crossed(y[k]));
            }
            between(sum)
        }
        ([_, _, _], [_, _, _]) => {
            let side = |t: &Flat, k: usize| t.at[(k + 1) % 3] - t.at[k];
            (0..9).any(|k| between(side(a, k / 3).crossed(side(b, k % 3))))
                || (0..3).any(|k| {
                    between(a.normal.crossed(side(a, k))) || between(b.normal.crossed(side(b, k)))
                })
        }
        _ => false,
    }
}

/// One side of a triangle: how many others have it too, the same way or the other way, and one of those.
#[derive(Clone, Copy, Default)]
struct Side {
    along: usize,
    against: usize,
    next: Option<usize>,
}

/// The triangles that may have something in common with another one but a corner or a side; and who has the sides of
/// each.
fn touched(flats: &[Flat], boxes: &Boxes) -> (Vec<bool>, Vec<[Side; 3]>) {
    let corners = flats.iter().flat_map(|t| t.at);
    let size = corners.map(|p| p.modulus()).fold(0.0, f64::max);
    let room = 1e-9 + 1e-13 * size;
    let mut out = vec![false; flats.len()];
    let mut sides = vec![[Side::default(); 3]; flats.len()];
    boxes.any_two(room, |i, j| {
        let (a, b) = (&flats[i], &flats[j]);
        if is_beside(a, b, room) || is_beside(b, a, room) {
            return false;
        }
        let same = a.at.map(|p| b.at.iter().position(|q| *q == p));
        for k in 0..3 {
            let (Some(from), Some(to)) = (same[k], same[(k + 1) % 3]) else {
                continue;
            };
            if from == to {
                continue;
            }
            let along = to == (from + 1) % 3;
            let mut has = |triangle: usize, side: usize, next: usize| {
                let side = &mut sides[triangle][side];
                *(if along {
                    &mut side.along
                } else {
                    &mut side.against
                }) += 1;
                side.next = Some(next);
            };
            has(i, k, j);
            has(j, if along { from } else { to }, i);
        }
        if !are_apart(a, b, &same, room) {
            (out[i], out[j]) = (true, true);
        }
        false
    });
    (out, sides)
}

impl Doubts {
    /// `flats`: the triangles of the surface, whose boxes are in `boxes`. `before(i, p)`: how often the surface goes round
    /// the places before triangle i (where its normal points to), beside `p`, which lies in it; nothing where that is not
    /// told. `right`: what that is for a triangle with the body behind it, 0, or for one with the body before it, -1.
    pub(crate) fn new(
        flats: &[Flat],
        boxes: &Boxes,
        right: i32,
        before: impl Fn(usize, XYZ) -> Option<i32>,
    ) -> Doubts {
        let everywhere = Doubts { covers: None };
        let (mut doubted, sides) = touched(flats, boxes);
        // (Only what closes goes round a place a whole number of times.)
        if sides
            .iter()
            .flatten()
            .any(|side| side.against != side.along + 1)
        {
            return everywhere;
        }
        // Patch by patch, each by the largest of its triangles.
        let area = |k: usize| normal_of(&flats[k].at).square_modulus();
        let mut seen = doubted.clone();
        for first in 0..flats.len() {
            work::tick();
            if seen[first] {
                continue;
            }
            seen[first] = true;
            let mut patch = vec![first];
            let mut at = 0;
            while let Some(&k) = patch.get(at) {
                work::tick();
                at += 1;
                for side in sides[k].iter().filter(|side| side.along == 0) {
                    work::tick();
                    if let Some(next) = side.next.filter(|&next| !seen[next]) {
                        seen[next] = true;
                        patch.push(next);
                    }
                }
            }
            let largest = patch
                .iter()
                .copied()
                .max_by(|&k, &l| area(k).total_cmp(&area(l)));
            let largest = largest.unwrap_or(first);
            let turns = (0..3).find_map(|k| {
                let t = &flats[largest].at;
                before(
                    largest,
                    t[k] * 0.5 + t[(k + 1) % 3] * 0.3 + t[(k + 2) % 3] * 0.2,
                )
            });
            if turns != Some(right) {
                patch.iter().for_each(|&k| doubted[k] = true);
            }
        }
        // (To look for one of many takes as long as to ask how often the surface goes round the place.)
        if doubted.iter().filter(|d| **d).count() > flats.len() / 8 {
            return everywhere;
        }
        let doubted = flats
            .iter()
            .zip(&doubted)
            .filter(|(_, d)| **d)
            .map(|(t, _)| &t.at);
        let boxes: Vec<Aabb> = doubted.clone().map(|t| Aabb::of(t)).collect();
        Doubts {
            covers: Some((doubted.map(Cover::of).collect(), Boxes::new(&boxes))),
        }
    }

    /// Whether a triangle in doubt is above a place within `room` of `p`, or may be. Where none is, the surface does not
    /// go round `p`, or once and the right way.
    pub(crate) fn above(&self, p: XYZ, room: f64) -> bool {
        let Some((covers, boxes)) = &self.covers else {
            return true;
        };
        let all = room + 1e-9 * (1.0 + p.modulus());
        let found = std::cell::Cell::new(false);
        boxes.visit(
            |b| !found.get() && b.is_above(&p, room),
            |i| {
                let off = p - covers[i].middle;
                let within = |(way, half): &(XYZ, f64)| off.dot(*way).abs() <= half + all;
                if covers[i].along.iter().all(within) {
                    found.set(true);
                }
            },
        );
        found.get()
    }
}
