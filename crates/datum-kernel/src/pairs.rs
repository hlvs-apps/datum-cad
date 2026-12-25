//! How far two shapes are apart, and what they share.
//!
//! The three measurements are [`distance_of`], [`separation_of`] and [`common_volume_of`]. The functions of
//! the bridge ask for one pair, a batch of pairs or all pairs within a shape, with the same answers.

// Gone with the last function that is only declared.
#![allow(unused_variables, clippy::ptr_arg)]

use std::slice::from_ref;

use occt_bop::Operation;
use occt_brepextrema::nearest::{nearest, within};
use occt_topo::topods::Iterator as Children;
use occt_topo::{Shape, ShapeEnum};

use crate::batch::side_by_side;
use crate::booleans::boolean_of_groups;
use crate::context::{OcctCtx, UniquePtr};
use crate::error::{called, fail, message, not_yet, Answer, Result};
use crate::operands::{Operands, Placed};
use crate::transforms::{placed, placement};
use crate::types::PairAnswerRaw;
use crate::volumes::volume_of;

/// What the queries of one batch learn about the operands they share. (Nothing: the context keeps that in its
/// [`Operands`], for all queries.)
#[derive(Debug, Default)]
pub struct SolidFacts {}

pub fn new_solid_facts() -> UniquePtr<SolidFacts> {
    UniquePtr::new(SolidFacts::default())
}

/// Below this (mm) two surfaces touch.
const TOUCHING: f64 = 1e-7;

/// Two solids that share no more than this (mm³) only touch.
const NOTHING_SHARED: f64 = 1e-6;

/// How far (mm) the surfaces of `a` and `b` are apart, one inside the other or not. 0 when they touch or
/// cross.
fn gap_of(a: &Placed, b: &Placed) -> Answer<f64> {
    match nearest(&a.known.body, &b.known.body, &a.towards(b))? {
        Some(place) => Ok(place.distance),
        None => fail!("there is nothing to measure from"),
    }
}

/// Whether the surfaces of `a` and `b` are farther apart than `reach` (mm).
fn apart(a: &Placed, b: &Placed, reach: f64) -> Answer<bool> {
    Ok(within(&a.known.body, &b.known.body, &a.towards(b), reach)?.is_none())
}

fn one_in_the_other(a: &Placed, b: &Placed) -> Answer<bool> {
    Ok(a.holds(b)? || b.holds(a)?)
}

/// How far (mm) `a` and `b` are apart. 0 when their surfaces touch or cross, and when one is a solid with the
/// other inside. (Inside of a solid in a compound it is the distance to the wall.)
fn distance_of(a: &Placed, b: &Placed) -> Answer<f64> {
    let gap = gap_of(a, b)?;
    let solid = |s: &Placed| {
        s.shape.shape_type() <= ShapeEnum::Solid && s.shape.shape_type() > ShapeEnum::Compound
    };
    if gap > TOUCHING && ((solid(a) && a.holds(b)?) || (solid(b) && b.holds(a)?)) {
        return Ok(0.0);
    }
    Ok(gap)
}

/// How far (mm) `a` and `b` are apart, and 0 also when one lies inside a solid of the other.
fn separation_of(a: &Placed, b: &Placed) -> Answer<f64> {
    let gap = gap_of(a, b)?;
    if gap > TOUCHING && one_in_the_other(a, b)? {
        return Ok(0.0);
    }
    Ok(gap)
}

/// Whether [`separation_of`] is more than `eps` (mm). That is known from the parts alone that come so near.
fn separation_exceeds_of(a: &Placed, b: &Placed, eps: f64) -> Answer<bool> {
    if eps < TOUCHING {
        return Ok(separation_of(a, b)? > eps);
    }
    Ok(apart(a, b, eps)? && !one_in_the_other(a, b)?)
}

/// One of the solids that a shape is made of.
struct Piece {
    /// Where it lies in the shape: the numbers of the children on the way to it.
    path: Vec<usize>,
    solid: Placed,
}

fn add_pieces(
    kept: &Operands,
    s: &Shape,
    path: &mut Vec<usize>,
    pieces: &mut Vec<Piece>,
) -> Answer<()> {
    match s.shape_type() {
        ShapeEnum::Solid => pieces.push(Piece {
            path: path.clone(),
            solid: kept.of(s)?,
        }),
        ShapeEnum::Compound | ShapeEnum::CompSolid => {
            for (k, part) in Children::of(s).enumerate() {
                path.push(k);
                add_pieces(kept, &part, path, pieces)?;
                path.pop();
            }
        }
        ShapeEnum::Shell | ShapeEnum::Face => {
            fail!("not yet written for the Rust kernel, for a shape with faces outside its solids")
        }
        // (Wires, edges and corners hold no volume.)
        _ => {}
    }
    Ok(())
}

/// The volume (mm³) in one of `xs` and one of `ys`. All go into one boolean, which crosses those of one
/// side with each other too, so that a place in two of `xs` counts once.
fn volume_in_both(xs: &[Placed], ys: &[Placed]) -> Answer<f64> {
    let solids = |of: &[Placed]| of.iter().map(|p| p.shape.clone()).collect();
    let made = boolean_of_groups(Operation::Common, solids(xs), solids(ys))?;
    volume_of(made.shape())
}

/// The volume (mm³) that two solids share.
fn volume_shared(x: &Piece, y: &Piece) -> Answer<f64> {
    let (a, b) = (&x.solid, &y.solid);
    if apart(a, b, TOUCHING)? {
        // One of them is wholly in the other or has all of the other around it. (Where each holds a part of
        // the surface of the other, one lies around a hollow of the other.)
        match (a.holds(b)?, b.holds(a)?) {
            (false, false) => return Ok(0.0),
            (true, false) => return b.known.volume(),
            (false, true) => return a.known.volume(),
            (true, true) => {}
        }
    }
    volume_in_both(from_ref(a), from_ref(b))
}

/// The volume (mm³) that `a` and `b` share. Two solids of one operand that overlap count once.
fn common_volume_of(kept: &Operands, a: &Shape, b: &Shape) -> Answer<f64> {
    let pieces = |s: &Shape| -> Answer<Vec<Piece>> {
        let mut pieces = Vec::new();
        add_pieces(kept, s, &mut Vec::new(), &mut pieces)?;
        Ok(pieces)
    };
    let (xs, ys) = (pieces(a)?, pieces(b)?);
    // Solid by solid: one boolean of two compounds of many solids takes far more memory.
    let mut total = 0.0;
    let (mut of_x, mut of_y) = (vec![Vec::new(); xs.len()], vec![Vec::new(); ys.len()]);
    for (i, x) in xs.iter().enumerate() {
        for (j, y) in ys.iter().enumerate() {
            let shared = volume_shared(x, y)?;
            total += shared;
            if shared > NOTHING_SHARED {
                of_x[i].push(j);
                of_y[j].push(i);
            }
        }
    }
    // That counts a place twice that lies in two solids of one operand. Those both meet the same solid of
    // the other one.
    let (groups_x, some_x) = overlapping(&xs, &of_y)?;
    let (groups_y, some_y) = overlapping(&ys, &of_x)?;
    if !some_x && !some_y {
        return Ok(total);
    }
    // By piece the number of its group.
    let mut in_group = vec![0; ys.len()];
    for (g, group) in groups_y.iter().enumerate() {
        group.iter().for_each(|&j| in_group[j] = g);
    }
    total = 0.0;
    for x in &groups_x {
        let mut met: Vec<usize> = x
            .iter()
            .flat_map(|&i| &of_x[i])
            .map(|&j| in_group[j])
            .collect();
        met.sort_unstable();
        met.dedup();
        for y in met {
            let of = |pieces: &'_ [Piece], group: &[usize]| -> Vec<Placed> {
                group.iter().map(|&k| pieces[k].solid.clone()).collect()
            };
            total += volume_in_both(&of(&xs, x), &of(&ys, &groups_y[y]))?;
        }
    }
    Ok(total)
}

/// `pieces` by their numbers in groups, so that no two groups share volume where the other operand is; and
/// whether any group has more than one. `partners`: for each solid of the other operand, those it shares
/// volume with.
fn overlapping(pieces: &[Piece], partners: &[Vec<usize>]) -> Answer<(Vec<Vec<usize>>, bool)> {
    // By piece the first one of its group.
    let mut first: Vec<usize> = (0..pieces.len()).collect();
    let mut some = false;
    for (n, of_one) in partners.iter().enumerate() {
        for (at, &i) in of_one.iter().enumerate() {
            for &j in &of_one[..at] {
                let together = |of: &Vec<usize>| of.contains(&i) && of.contains(&j);
                if first[i] == first[j]
                    || partners[..n].iter().any(together)
                    || volume_shared(&pieces[i], &pieces[j])? <= NOTHING_SHARED
                {
                    continue;
                }
                let (from, to) = (first[i].max(first[j]), first[i].min(first[j]));
                first
                    .iter_mut()
                    .filter(|f| **f == from)
                    .for_each(|f| *f = to);
                some = true;
            }
        }
    }
    let group = |k| (0..pieces.len()).filter(|&i| first[i] == k).collect();
    let groups = (0..pieces.len())
        .map(group)
        .filter(|g: &Vec<_>| !g.is_empty());
    Ok((groups.collect(), some))
}

impl OcctCtx {
    fn operand(&self, h: usize) -> Answer<Placed> {
        self.operands.of(self.shape(h)?)
    }

    /// How far (mm) two shapes are apart; 0 when they touch or overlap.
    pub fn distance(&mut self, a: usize, b: usize) -> Result<f64> {
        called("distance", || {
            distance_of(&self.operand(a)?, &self.operand(b)?)
        })
    }

    /// The same, and also 0 when one lies inside of the other. So above 0 they share nothing.
    pub fn separation(&mut self, a: usize, b: usize) -> Result<f64> {
        called("separation", || {
            separation_of(&self.operand(a)?, &self.operand(b)?)
        })
    }

    /// Whether `separation` is more than `eps` (mm, at least 1e-7).
    pub fn separation_exceeds(&mut self, a: usize, b: usize, eps: f64) -> Result<bool> {
        called("separation", || {
            separation_exceeds_of(&self.operand(a)?, &self.operand(b)?, eps)
        })
    }

    /// The volume (mm³) that two shapes share.
    pub fn common_volume(&self, a: usize, b: usize) -> Result<f64> {
        called("common_volume", || {
            common_volume_of(&self.operands, self.shape(a)?, self.shape(b)?)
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
        _facts: &SolidFacts,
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
        let kept = &self.operands;
        let common = || message("common_volume", || common_volume_of(kept, &a, &b));
        let first = match measure {
            0 => message("distance", || distance_of(&kept.of(&a)?, &kept.of(&b)?)),
            1 | 3 => message("separation", || separation_of(&kept.of(&a)?, &kept.of(&b)?)),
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
            let costs: Vec<usize> = a.iter().zip(b).map(|(&a, &b)| this.cost(&[a, b])).collect();
            let measured = side_by_side(&costs, threads, |k| {
                let apart = (apart_first[k] != 0).then(|| {
                    message("separation", || {
                        separation_exceeds_of(&this.operand(a[k])?, &this.operand(b[k])?, eps)
                    })
                });
                let common = (apart != Some(Ok(true))).then(|| {
                    message("common_volume", || {
                        common_volume_of(&this.operands, this.shape(a[k])?, this.shape(b[k])?)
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
