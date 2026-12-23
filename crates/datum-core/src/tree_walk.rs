//! The walk down the tree of a part that knows where each shape stands: through `move`, `rotate`,
//! `mirror` and every copy of a pattern.

use std::collections::BTreeSet;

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

/// Walk the tree of `root`, which stands at `start`, in source order and each shape once per place.
/// `visit` says whether to go on below a shape. `false` once `budget`, a step per shape, is spent.
pub fn walk<F: Frame>(
    design: &Design,
    root: ShapeId,
    start: F,
    budget: &mut usize,
    mut visit: impl FnMut(ShapeId, &F) -> bool,
) -> bool {
    let mut seen: BTreeSet<(ShapeId, F::Key)> = BTreeSet::new();
    let mut stack = vec![(root, start)];
    while let Some((id, at)) = stack.pop() {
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
        let steps = match &shape.kind {
            ShapeKind::Translate { dx, dy, dz } => {
                vec![Some(Transform::translation(dx.value, dy.value, dz.value))]
            }
            ShapeKind::Rotate { ax, ay, az, angle } => {
                vec![Transform::rotation(
                    ax.value,
                    ay.value,
                    az.value,
                    angle.value,
                )]
            }
            ShapeKind::Mirror { nx, ny, nz } => {
                vec![Transform::mirror(nx.value, ny.value, nz.value)]
            }
            ShapeKind::LinearPattern { count, spacing } => copies(count.value, |k, _| {
                Some(Transform::translation(0.0, 0.0, k * spacing.value))
            }),
            // Out by the radius along +X, then turned about Z.
            ShapeKind::CircularPattern { count, radius } => copies(count.value, |k, n| {
                Transform::rotation(0.0, 0.0, 1.0, std::f64::consts::TAU * k / n)
                    .map(|turn| turn.compose(&Transform::translation(radius.value, 0.0, 0.0)))
            }),
            // Everything else leaves its inputs where they are.
            _ => {
                stack.extend(shape.inputs.iter().rev().map(|&i| (i, at)));
                continue;
            }
        };
        let Some(&input) = shape.inputs.first() else {
            continue;
        };
        let mut last = None;
        for step in steps.into_iter().rev() {
            let below = at.below(shape, step);
            let key = Some(below.key());
            if key != last {
                stack.push((input, below));
                last = key;
            }
        }
    }
    true
}

/// The step of each of `count` copies; a count that is none has one copy at an unknown place.
fn copies(count: f64, step: impl Fn(f64, f64) -> Option<Transform>) -> Vec<Option<Transform>> {
    let n = count.round();
    if !(1.0..=MAX_COPIES as f64).contains(&n) {
        return vec![None];
    }
    (0..n as usize).map(|k| step(k as f64, n)).collect()
}

#[cfg(test)]
mod tests {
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
    }
}
