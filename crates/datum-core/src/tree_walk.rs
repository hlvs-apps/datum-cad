//! The walk down the tree of a part that knows where each shape stands: through `move`, `rotate`,
//! `mirror` and every copy of a pattern.

use std::collections::BTreeSet;
use std::ops::Range;

use crate::assembly::Transform;
use crate::ir::{Design, Shape, ShapeId, ShapeKind};

/// The most copies of one pattern that are followed.
const MAX_COPIES: usize = 200_000;

/// What a walk knows about a place in the tree: the whole [`Transform`] into the frame of the root,
/// or only as much of it as is asked for.
pub trait Frame: Copy {
    /// Places with the same key are one place.
    type Key: Ord;
    /// The key of this place.
    fn key(&self) -> Self::Key;
    /// The place of the input of `shape`, which a `move`, `rotate`, `mirror` or pattern `shape` puts
    /// at `step` (one copy of it); `None` where that cannot be told.
    fn below(&self, shape: &Shape, step: Option<Transform>) -> Self;
    /// The place of input number `input` of a `shape` that leaves its inputs where they are.
    fn within(&self, _shape: &Shape, _input: usize) -> Self {
        *self
    }
}

/// The whole transform into the frame of the root, `None` once a step cannot be told.
impl Frame for Option<Transform> {
    type Key = Option<[u64; 12]>;

    fn key(&self) -> Self::Key {
        self.map(|t| {
            let mut bits = [0; 12];
            let values = t.rot.iter().flatten().chain(&t.trans);
            for (bits, v) in bits.iter_mut().zip(values) {
                *bits = v.to_bits();
            }
            bits
        })
    }

    fn below(&self, _shape: &Shape, step: Option<Transform>) -> Self {
        self.zip(step).map(|(at, step)| at.compose(&step))
    }
}

/// What a walk still has to do: a shape at its place, or the next copies of a pattern at its place.
enum Next<'a, F> {
    Shape(ShapeId, F),
    Copies(&'a Shape, F, Range<usize>),
}

/// Walk the tree of `root`, which stands at `start`, in source order and each shape once per place.
/// `visit` says whether to go on below a shape. `false` once `budget`, a step per shape and per copy of
/// one, is spent: nothing is done that it does not count.
pub fn walk<F: Frame>(
    design: &Design,
    root: ShapeId,
    start: F,
    budget: &mut usize,
    mut visit: impl FnMut(ShapeId, &F) -> bool,
) -> bool {
    let mut seen: BTreeSet<(ShapeId, F::Key)> = BTreeSet::new();
    let mut stack = vec![Next::Shape(root, start)];
    while let Some(next) = stack.pop() {
        let (id, at) = match next {
            Next::Shape(id, at) => (id, at),
            Next::Copies(shape, at, mut left) => {
                let (Some(k), Some(&input)) = (left.next(), shape.inputs.first()) else {
                    continue;
                };
                let below = at.below(shape, step(shape, k));
                stack.push(Next::Copies(shape, at, left));
                (input, below)
            }
        };
        if *budget == 0 {
            return false;
        }
        *budget -= 1;
        if !seen.insert((id, at.key())) || !visit(id, &at) {
            continue;
        }
        let Some(shape) = design.shapes.get(id.0) else {
            continue;
        };
        let Some(count) = copies(shape) else {
            let inputs = shape.inputs.iter().enumerate().rev();
            stack.extend(inputs.map(|(k, &input)| Next::Shape(input, at.within(shape, k))));
            continue;
        };
        // All copies are at one place if the first and the last are.
        let key = |k| at.below(shape, step(shape, k)).key();
        let count = if count > 1 && key(0) == key(count - 1) {
            1
        } else {
            count
        };
        stack.push(Next::Copies(shape, at, 0..count));
    }
    true
}

/// How many copies of its input `shape` puts somewhere (a `move` one); `None` for a shape that leaves
/// its inputs where they are.
pub(crate) fn copies(shape: &Shape) -> Option<usize> {
    match &shape.kind {
        ShapeKind::Translate { .. } | ShapeKind::Rotate { .. } | ShapeKind::Mirror { .. } => {
            Some(1)
        }
        ShapeKind::LinearPattern { count, .. } | ShapeKind::CircularPattern { count, .. } => {
            Some(followed(count.value).map_or(1, |n| n as usize))
        }
        _ => None,
    }
}

/// Where `shape` puts copy `k` of its input, `None` where that cannot be told.
pub(crate) fn step(shape: &Shape, k: usize) -> Option<Transform> {
    let k = k as f64;
    match &shape.kind {
        ShapeKind::Translate { dx, dy, dz } => {
            Some(Transform::translation(dx.value, dy.value, dz.value))
        }
        ShapeKind::Rotate { ax, ay, az, angle } => {
            Transform::rotation(ax.value, ay.value, az.value, angle.value)
        }
        ShapeKind::Mirror { nx, ny, nz } => Transform::mirror(nx.value, ny.value, nz.value),
        ShapeKind::LinearPattern { count, spacing } => {
            followed(count.value).map(|_| Transform::translation(0.0, 0.0, k * spacing.value))
        }
        // Out by the radius along +X, then turned about Z.
        ShapeKind::CircularPattern { count, radius } => {
            let turn = std::f64::consts::TAU * k / followed(count.value)?;
            let out = Transform::translation(radius.value, 0.0, 0.0);
            Transform::rotation(0.0, 0.0, 1.0, turn).map(|turn| turn.compose(&out))
        }
        _ => None,
    }
}

/// The `count` of a pattern whose copies are followed. Any other has one copy at an unknown place.
fn followed(count: f64) -> Option<f64> {
    let n = count.round();
    (1.0..=MAX_COPIES as f64).contains(&n).then_some(n)
}

#[cfg(test)]
mod tests {
    use std::cell::Cell;

    use super::*;
    use crate::pipeline::compile;

    /// A corner and the x axis of a box, in thousandths.
    type Place = ([i64; 3], [i64; 3]);

    /// The places of the box of `body` below its emitted shape, and whether they are all.
    fn places(body: &str, mut budget: usize) -> (Vec<Place>, bool) {
        let source = format!("fn main() {{ process fdm; let b = box(1mm, 1mm, 1mm); {body} }}");
        let result = compile(&source);
        assert!(!result.has_errors(), "{:?}", result.diagnostics);
        let root = result.emits[0].shape.expect("a shape");
        let design = result.design.expect("a design");
        let mut found = Vec::new();
        let start = Some(Transform::IDENTITY);
        let whole = walk(&design, root, start, &mut budget, |id, at| {
            let is_box = matches!(design.shapes[id.0].kind, ShapeKind::Box { .. });
            if let (true, Some(at)) = (is_box, at) {
                let round = |v: [f64; 3]| v.map(|c| (1000.0 * c).round() as i64);
                found.push((round(at.trans), round(at.apply_dir([1.0, 0.0, 0.0]))));
            }
            !is_box
        });
        (found, whole)
    }

    // Value: protects=where the walk puts a shape is where the kernel builds it, copies in order, a
    // shape in two places twice and in one place once; fails_when=a step is composed from the wrong
    // side, a mirror is no reflection, or a budget that ran out looks like the end; why_new=three
    // checks share this walk; seam=none; no_claim=a pattern of more copies than MAX_COPIES
    #[test]
    fn every_place_of_a_shape_is_found() {
        let x = [1000, 0, 0];
        for (body, want) in [
            (
                "emit rotate(move(b, 5mm, 0mm, 0mm), 0, 0, 1, 90deg);",
                vec![([0, 5000, 0], [0, 1000, 0])],
            ),
            (
                "emit mirror(move(b, 5mm, 1mm, 0mm), 1, 0, 0);",
                vec![([-5000, 1000, 0], [-1000, 0, 0])],
            ),
            (
                "emit move(linear_pattern(b, 2, 3mm, datum_z()), 0mm, 1mm, 0mm);",
                vec![([0, 1000, 0], x), ([0, 1000, 3000], x)],
            ),
            (
                "emit circular_pattern(b, 2, 4mm, datum_z());",
                vec![([4000, 0, 0], x), ([-4000, 0, 0], [-1000, 0, 0])],
            ),
            (
                "emit cut(fuse(b, move(b, 0.5mm, 0mm, 0mm)), move(b, 0.5mm, 0mm, 0mm));",
                vec![([0, 0, 0], x), ([500, 0, 0], x)],
            ),
        ] {
            assert_eq!(places(body, 100), (want, true), "{body}");
        }
        let (some, whole) = places("emit linear_pattern(b, 9, 3mm, datum_z());", 4);
        assert_eq!((some.len(), whole), (3, false));
        // One step for the pattern and one for each copy.
        assert!(!places("emit linear_pattern(b, 9, 3mm, datum_z());", 9).1);
        assert!(places("emit linear_pattern(b, 9, 3mm, datum_z());", 10).1);
    }

    /// Counts how often a place is asked for. Every place is another one, or all are one.
    #[derive(Clone, Copy)]
    struct Counting<'a> {
        asked: &'a Cell<usize>,
        place: usize,
        differ: bool,
    }

    impl Frame for Counting<'_> {
        type Key = usize;

        fn key(&self) -> usize {
            self.place
        }

        fn below(&self, _shape: &Shape, _step: Option<Transform>) -> Self {
            self.asked.set(self.asked.get() + 1);
            let place = if self.differ { self.asked.get() } else { 0 };
            Counting { place, ..*self }
        }
    }

    // Value: protects=a walk does no work that its budget does not count, however large the patterns
    // in it are; fails_when=the copies of a pattern are listed before the first is visited, or all are
    // followed where they are one place; why_new=the budget counted visits only; seam=none; no_claim=
    // what callers do when it is spent
    #[test]
    fn a_walk_does_what_its_budget_counts() {
        let mut shape = "b".to_string();
        for _ in 0..5 {
            shape = format!("circular_pattern({shape}, 200000, 9mm, datum_z())");
        }
        let source = format!("fn main() {{ let b = box(1mm, 1mm, 1mm); emit {shape}; }}");
        let result = compile(&source);
        let root = result.emits[0].shape.expect("a shape");
        let design = result.design.expect("a design");
        for (differ, visits, ended) in [(true, 1000, false), (false, 6, true)] {
            let asked = Cell::new(0);
            let start = Counting {
                asked: &asked,
                place: 0,
                differ,
            };
            let (mut budget, mut visited) = (1000, 0);
            let whole = walk(&design, root, start, &mut budget, |_, _| {
                visited += 1;
                true
            });
            assert_eq!((visited, whole), (visits, ended));
            assert!(asked.get() <= 3 * visits, "{} places", asked.get());
        }
    }
}
