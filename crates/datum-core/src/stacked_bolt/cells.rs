//! What a part has round the lines a bolt may be on: all that is measured there.

use super::Shank;
use crate::geom::{holds_nothing, BBox, GeometryBackend, GeometryResult, Handle};

/// How far round a line a part is looked at, in widths of the bolt's head: all that a bolt meets, its
/// washer too, is well within. (No round number: a cut that only touches the wall of a hole can go wrong, and
/// holes stand at round distances.)
const AROUND: f64 = 4.0637;

/// A piece with so many faces is as quick to measure as a smaller one.
const FEW_FACES: usize = 40;

/// How much farther (mm) a piece with several lines reaches than what is cut out of it. (No round number
/// either.)
const MARGIN_MM: f64 = 0.9173;

/// `part` near the line along `+Z` through `at`. `None`: there is nothing of it. (Of a plate with many
/// holes one is much quicker to measure. A mesh is no solid that could be cut, and quick as it is.)
pub(super) fn near(
    backend: &mut impl GeometryBackend,
    part: Handle,
    at: [f64; 2],
    bolt: Shank,
) -> GeometryResult<Option<Handle>> {
    if !backend.mesh_triangles(part)?.is_empty() {
        return Ok(Some(part));
    }
    let bounds = backend.measure_bbox(part)?;
    within(backend, (part, bounds), &[at], AROUND * bolt.head)
}

/// What to measure of `part` at each of the `lines`: all that is [`near`] it, and maybe more. A cut costs as
/// much as the part has holes, and one for each line costs more than all else: the part is halved again and
/// again until a piece has [`FEW_FACES`], which then serves all of its lines.
pub(super) fn near_each(
    backend: &mut impl GeometryBackend,
    part: Handle,
    lines: &[[f64; 2]],
    bolt: Shank,
) -> GeometryResult<Vec<GeometryResult<Option<Handle>>>> {
    let mut out: Vec<_> = lines.iter().map(|_| Ok(Some(part))).collect();
    if !lines.is_empty() && backend.mesh_triangles(part)?.is_empty() {
        let bounds = backend.measure_bbox(part)?;
        let all = lines.iter().copied().enumerate().collect();
        let whole = (part, bounds);
        halve(backend, whole, whole.0, all, AROUND * bolt.head, &mut out);
    }
    Ok(out)
}

/// [`near_each`] of the `lines`, by where they are in `out`, off a `piece` of the `whole` part. Where a cut of
/// the piece fails, the whole one is cut: the fault may be in the piece.
fn halve(
    backend: &mut impl GeometryBackend,
    whole: (Handle, BBox),
    piece: Handle,
    mut lines: Vec<(usize, [f64; 2])>,
    across: f64,
    out: &mut [GeometryResult<Option<Handle>>],
) {
    let faces = backend.face_count(piece).unwrap_or(usize::MAX);
    if faces <= FEW_FACES || lines.len() <= 1 {
        for (k, at) in lines {
            out[k] = match faces <= FEW_FACES {
                true => Ok(Some(piece)),
                false => within(backend, (piece, whole.1), &[at], across)
                    .or_else(|_| within(backend, whole, &[at], across)),
            };
        }
        return;
    }
    let wide = [0, 1].map(|k| {
        let x = || lines.iter().map(|l| l.1[k]);
        x().fold(f64::NEG_INFINITY, f64::max) - x().fold(f64::INFINITY, f64::min)
    });
    let k = usize::from(wide[1] > wide[0]);
    lines.sort_by(|a, b| a.1[k].total_cmp(&b.1[k]).then(a.0.cmp(&b.0)));
    let others = lines.split_off(lines.len() / 2);
    for half in [lines, others] {
        let at: Vec<[f64; 2]> = half.iter().map(|l| l.1).collect();
        match within(backend, (piece, whole.1), &at, across + 2.0 * MARGIN_MM) {
            Ok(Some(piece)) => halve(backend, whole, piece, half, across, out),
            Ok(None) => half.iter().for_each(|l| out[l.0] = Ok(None)),
            // (What fails for all of them may be measured at each.)
            Err(_) => {
                for (k, at) in half {
                    out[k] = within(backend, whole, &[at], across);
                }
            }
        }
    }
}

/// What `part`, which has the height of `bounds`, has in the box round these lines that reaches half of
/// `across` beyond them. `None`: nothing.
fn within(
    backend: &mut impl GeometryBackend,
    (part, bounds): (Handle, BBox),
    lines: &[[f64; 2]],
    across: f64,
) -> GeometryResult<Option<Handle>> {
    let end = |k: usize, by: fn(f64, f64) -> f64| lines.iter().map(|l| l[k]).reduce(by);
    let [low, high] = [f64::min, f64::max].map(|by| [0, 1].map(|k| end(k, by).unwrap_or(0.0)));
    let [x, y] = [0, 1].map(|k| high[k] - low[k] + across);
    let around = backend.box3(x, y, bounds.max[2] - bounds.min[2] + 2.0)?;
    let [x, y] = low.map(|x| x - 0.5 * across);
    let around = backend.translate(around, x, y, bounds.min[2] - 1.0)?;
    let there = backend.intersect(part, around)?;
    Ok((!holds_nothing(backend, there)).then_some(there))
}
