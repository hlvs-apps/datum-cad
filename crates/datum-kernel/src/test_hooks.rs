//! What the tests of `datum-occt` look at inside the C++ kernel's side.
//!
//! Most of it watches code that goes round faults of the C++ kernel, or checks what that kernel returns. This
//! side has none of it, so a switch does nothing, a counter stays 0 and a check is an error. Each goes away
//! with the C++ side, and its tests with it.

use occt_brepextrema::nearest::{crossing, nearest};

use crate::context::OcctCtx;
use crate::error::{called, fail, not_yet, Result};

fn gone<T>(op: &str) -> Result<T> {
    called(op, || {
        fail!("a check of the C++ kernel, which the Rust kernel does not have")
    })
}

/// Distances by the kernel's own function: there is no other here.
pub fn set_gap_reference(_on: bool) {}
/// Common volumes without what is known of the operands: nothing is kept here.
pub fn set_common_reference(_on: bool) {}
/// Section lines drawn into the operands of a boolean: none are here.
pub fn set_imprint_crossings(_on: bool) {}
/// A limit for the search for crossings: there is no such search here.
pub fn set_crossing_looks(_most: usize) {}

/// Distances measured without the kernel's own function.
pub fn gap_engine_queries() -> u64 {
    0
}
/// Shells whose outside was known without the kernel.
pub fn outer_shells_known() -> u64 {
    0
}
/// Points that a boolean was checked with.
pub fn boolean_witnesses() -> u64 {
    0
}
/// Booleans that did not look whether a solid is inside out.
pub fn common_checks_skipped() -> u64 {
    0
}
/// Pairs of faces and edges that a common left out.
pub fn common_pairs_left_out() -> u64 {
    0
}
/// Pairs of faces and edges that `separation_exceeds` measured.
pub fn separation_pairs_measured() -> u64 {
    0
}
/// Looks at pairs of pieces in the search for what is apart.
pub fn piece_looks() -> u64 {
    0
}
/// Shapes that the facts of the last batch held.
pub fn last_facts_shapes() -> u64 {
    0
}

/// Whether a boolean of two cones that are parallel along a line comes back. The kernel leaves out the
/// pieces of their crossing that have no length (`DEPARTURES.md`, `int_quad_quad.rs`).
pub fn cone_crossings_end() -> bool {
    true
}

/// The check of a boolean's volume against those of its operands.
pub fn check_boolean_volume(_kind: u8, _values: &[f64], _errors: &[f64]) -> Result<()> {
    gone("check_boolean_volume")
}
/// The same by bounds of the volumes.
pub fn boolean_volume_allowed(_kind: u8, _values: &[f64], _errors: &[f64]) -> Result<bool> {
    gone("boolean_volume_allowed")
}

/// How many splines shape `h` has, and how many of these would still write into themselves when they are
/// first used. None does that here: a spline keeps its value behind a `OnceLock`.
pub fn spline_counts(_ctx: &OcctCtx, _h: usize) -> Result<Vec<usize>> {
    not_yet("spline_counts")
}

/// How far (mm) samples of a spline lie outside the boxes that are proven to hold its pieces.
pub fn spline_outside(
    _poles: &[f64],
    _columns: usize,
    _inner_u: &[f64],
    _inner_v: &[f64],
    _part: &[f64],
    _form: u8,
    _most: i32,
) -> Result<f64> {
    not_yet("spline_outside")
}

/// How far (mm) a spline lies beside its chord at most.
pub fn beside_chord(
    _poles: &[f64],
    _inner: &[f64],
    _from: f64,
    _to: f64,
    _aside: f64,
) -> Result<f64> {
    not_yet("beside_chord")
}

impl OcctCtx {
    /// The volume that two shapes share, measured without a boolean, and how far that may be off.
    pub fn overlap(&self, a: usize, b: usize, error: &mut f64) -> Result<f64> {
        let volume = self.common_volume(a, b)?;
        // (That is not for sums to the last digit.)
        *error = 1e-9 * volume;
        Ok(volume)
    }
    /// A place where faces of two shapes cross, if there is one (three numbers).
    pub fn face_crossings(&self, a: usize, b: usize) -> Result<Vec<f64>> {
        called("face_crossings", || {
            let (a, b) = (self.operand(a)?, self.operand(b)?);
            let place = crossing(&a.known.body, &b.known.body, &a.towards(&b), &|_, _| false)?;
            let here = a.place().transformation();
            let points = place.place().map(|p| p.points[0].transformed(here));
            Ok(points.map_or(Vec::new(), |p| vec![p.x(), p.y(), p.z()]))
        })
    }
    /// How near two shapes come if that is within `gap` (mm), else -1.
    pub fn nearer_than(&self, a: usize, b: usize, gap: f64) -> Result<f64> {
        called("nearer_than", || {
            let (a, b) = (self.operand(a)?, self.operand(b)?);
            let place = nearest(&a.known.body, &b.known.body, &a.towards(&b))?;
            let near = place.filter(|p| p.distance <= gap);
            Ok(near.map_or(-1.0, |p| p.distance))
        })
    }
}

/// Every operation may do `steps` of work, and `per_piece` more for each face and edge of what it takes. For the tests of
/// what is left behind by an operation that was stopped.
pub fn set_work_limit(steps: u64, per_piece: u64) {
    crate::error::set_limit(steps, per_piece);
}
