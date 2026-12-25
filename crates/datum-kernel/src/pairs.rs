//! How far two shapes are apart, and what they share.
//!
//! The three measurements are [`distance_of`], [`separation_of`] and [`common_volume_of`]. The functions of
//! the bridge ask for one pair, a batch of pairs or all pairs within a shape, with the same answers.

// Gone with the last function that is only declared.
#![allow(unused_variables, clippy::ptr_arg)]

use occt_topo::Shape;

use crate::batch::side_by_side;
use crate::context::{OcctCtx, UniquePtr};
use crate::error::{called, fail, message, not_yet, Answer, Result};
use crate::transforms::{placed, placement};
use crate::types::PairAnswerRaw;

/// What the queries of one batch learn about the operands they share, for as long as nobody changes them.
/// (Nothing yet: the volume of a shape of the arena is kept with the shape. What is worth keeping here is
/// for a measurement to show.)
#[derive(Debug, Default)]
pub struct SolidFacts {}

pub fn new_solid_facts() -> UniquePtr<SolidFacts> {
    UniquePtr::new(SolidFacts::default())
}

/// How far (mm) `a` and `b` are apart. 0 when their surfaces touch or cross.
fn distance_of(_a: &Shape, _b: &Shape) -> Answer<f64> {
    fail!("not yet written for the Rust kernel")
}

/// [`distance_of`], and 0 also when one lies inside a solid of the other.
fn separation_of(_a: &Shape, _b: &Shape) -> Answer<f64> {
    fail!("not yet written for the Rust kernel")
}

/// Whether [`separation_of`] is more than `eps`. That can be told from the parts alone whose boxes come
/// within `eps` of each other.
fn separation_exceeds_of(a: &Shape, b: &Shape, eps: f64) -> Answer<bool> {
    Ok(separation_of(a, b)? > eps)
}

/// The volume (mm³) that `a` and `b` share. Two solids of one operand that overlap count once.
fn common_volume_of(_a: &Shape, _b: &Shape, _facts: &SolidFacts) -> Answer<f64> {
    fail!("not yet written for the Rust kernel")
}

impl OcctCtx {
    /// How far (mm) two shapes are apart; 0 when they touch or overlap.
    pub fn distance(&mut self, a: usize, b: usize) -> Result<f64> {
        called("distance", || distance_of(self.shape(a)?, self.shape(b)?))
    }

    /// The same, and also 0 when one lies inside of the other. So above 0 they share nothing.
    pub fn separation(&mut self, a: usize, b: usize) -> Result<f64> {
        called("separation", || {
            separation_of(self.shape(a)?, self.shape(b)?)
        })
    }

    /// Whether `separation` is more than `eps` (mm, at least 1e-7).
    pub fn separation_exceeds(&mut self, a: usize, b: usize, eps: f64) -> Result<bool> {
        called("separation", || {
            separation_exceeds_of(self.shape(a)?, self.shape(b)?, eps)
        })
    }

    /// The volume (mm³) that two shapes share.
    pub fn common_volume(&self, a: usize, b: usize) -> Result<f64> {
        called("common_volume", || {
            common_volume_of(self.shape(a)?, self.shape(b)?, &SolidFacts::default())
        })
    }

    /// One query of a batch, which only reads the arena: `a` and `b`, each moved as by `locate` when the
    /// first of its eight numbers in `place` is not 0, measured by `measure`: 0 `distance`, 1
    /// `separation`, 2 `common_volume`, 3 `separation` and then, unless that is above `apart_above`,
    /// `common_volume`. The answer is that of these calls.
    ///
    /// `_inner_parallel` is for the C++ kernel. The loops of this one take the cores that are free.
    pub fn pair_query(
        &self,
        a: usize,
        b: usize,
        place: &[f64],
        measure: u8,
        apart_above: f64,
        _inner_parallel: bool,
        facts: &SolidFacts,
    ) -> PairAnswerRaw {
        let mut out = PairAnswerRaw::default();
        let operands = message("locate", || {
            let ([at_a, at_b], []) = place.as_chunks::<8>() else {
                fail!("a malformed query");
            };
            let moved = |h: usize, at: &[f64; 8]| -> Answer<Shape> {
                let &[moves, ax, ay, az, angle, dx, dy, dz] = at;
                let s = self.shape(h)?;
                if moves == 0.0 {
                    return Ok(s.clone());
                }
                Ok(placed(s, &placement([ax, ay, az], angle, [dx, dy, dz])?))
            };
            Ok((moved(a, at_a)?, moved(b, at_b)?))
        });
        let (a, b) = match operands {
            Ok(operands) => operands,
            Err(why) => {
                out.first_error = why;
                return out;
            }
        };
        let common = || message("common_volume", || common_volume_of(&a, &b, facts));
        let first = match measure {
            0 => message("distance", || distance_of(&a, &b)),
            1 | 3 => message("separation", || separation_of(&a, &b)),
            2 => common(),
            _ => Err("pair_query: a malformed query".to_string()),
        };
        let apart = matches!(first, Ok(gap) if gap.is_finite() && gap > apart_above);
        if measure == 3 && !apart {
            match common() {
                Ok(volume) => (out.then_state, out.then) = (1, volume),
                Err(why) => (out.then_state, out.then_error) = (2, why),
            }
        }
        match first {
            Ok(value) => (out.first_ok, out.first) = (true, value),
            Err(why) => out.first_error = why,
        }
        out
    }

    /// `separation_exceeds` (where `apart_first`) and then, unless that says yes, `common_volume` of every
    /// pair, on up to `threads` threads. By pair, `codes` gets `[0 not asked, 1 no, 2 yes, 3 failed; 0 not
    /// measured, 1 measured, 3 failed; the volume]`, and `errors` two messages.
    pub fn exact_pairs(
        &mut self,
        a: &[usize],
        b: &[usize],
        apart_first: &[u8],
        eps: f64,
        threads: usize,
        codes: &mut Vec<f64>,
        errors: &mut Vec<String>,
    ) -> Result<()> {
        called("exact_pairs", || {
            if a.len() != b.len() || a.len() != apart_first.len() {
                fail!("the pair lists differ in length");
            }
            let this = &*self;
            let facts = SolidFacts::default();
            let costs: Vec<usize> = a.iter().zip(b).map(|(&a, &b)| this.cost(&[a, b])).collect();
            let measured = side_by_side(&costs, threads, |k| {
                let apart = (apart_first[k] != 0).then(|| {
                    message("separation", || {
                        separation_exceeds_of(this.shape(a[k])?, this.shape(b[k])?, eps)
                    })
                });
                let common = (apart != Some(Ok(true))).then(|| {
                    message("common_volume", || {
                        common_volume_of(this.shape(a[k])?, this.shape(b[k])?, &facts)
                    })
                });
                (apart, common)
            });
            for (apart, common) in measured {
                let (code, why) = match apart {
                    None => (0.0, String::new()),
                    Some(Ok(apart)) => (if apart { 2.0 } else { 1.0 }, String::new()),
                    Some(Err(why)) => (3.0, why),
                };
                codes.push(code);
                errors.push(why);
                let (code, volume, why) = match common {
                    None => (0.0, 0.0, String::new()),
                    Some(Ok(volume)) => (1.0, volume, String::new()),
                    Some(Err(why)) => (3.0, 0.0, why),
                };
                codes.extend([code, volume]);
                errors.push(why);
            }
            Ok(())
        })
    }

    /// Every two solids of `h` that share volume. (`lib.rs`, `decode_overlaps` reads the numbers.)
    pub fn interference_within(&mut self, h: usize) -> Result<Vec<f64>> {
        not_yet("interference_within")
    }

    /// The same for all that `volume` of `h` adds up, the bodies of a mesh as well, however little
    /// they share. `unknown`: why a pair could not be measured, else empty.
    pub fn volume_overlaps(&self, h: usize, unknown: &mut Vec<String>) -> Result<Vec<f64>> {
        not_yet("volume_overlaps")
    }
}

/// Between which volumes (mm³) lies what two solids share for certain: the least, and `most`.
pub fn least_shared(ctx: &OcctCtx, a: usize, b: usize, most: &mut f64) -> Result<f64> {
    not_yet("least_shared")
}
