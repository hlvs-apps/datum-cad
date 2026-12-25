//! How far two shapes are apart, and what they share.
//!
//! The three measurements are [`distance_of`], [`separation_of`] and [`common_volume_of`]. The functions of
//! the bridge ask for one pair, a batch of pairs or all pairs within a shape, with the same answers.

// Gone with the last function that is only declared.
#![allow(unused_variables, clippy::ptr_arg)]

use occt_bndbase::BndBox;
use occt_bop::Operation;
use occt_brepextrema::DistShapeShape;
use occt_classify::brep_class3d::SolidClassifier;
use occt_extrema2::gen_ext_ps::{ExtAlgo, ExtFlag};
use occt_gp::Pnt;
use occt_topo::brep::tool::pnt;
use occt_topo::topods::Iterator as Children;
use occt_topo::{Explorer, Shape, ShapeEnum, State, Vertex};

use crate::batch::side_by_side;
use crate::booleans::{boolean_of_groups, compound_of};
use crate::bounds::wide_box;
use crate::context::{OcctCtx, UniquePtr};
use crate::error::{called, fail, message, not_yet, Answer, Result};
use crate::transforms::{placed, placement};
use crate::types::PairAnswerRaw;
use crate::volumes::volume_of;

/// What the queries of one batch learn about the operands they share, for as long as nobody changes them.
/// (Nothing yet: the volume of a shape of the arena is kept with the shape. What is worth keeping here is
/// for a measurement to show.)
#[derive(Debug, Default)]
pub struct SolidFacts {}

pub fn new_solid_facts() -> UniquePtr<SolidFacts> {
    UniquePtr::new(SolidFacts::default())
}

/// Below this (mm) two boundaries touch.
const TOUCHING: f64 = 1e-7;

/// Two solids that share no more than this (mm³) only touch.
const NOTHING_SHARED: f64 = 1e-6;

/// How far (mm) `a` and `b` are apart. 0 when their surfaces touch or cross.
fn distance_of(a: &Shape, b: &Shape) -> Answer<f64> {
    let found = DistShapeShape::new(a, b, ExtFlag::MinMax, ExtAlgo::Grad, 1)?;
    Ok(found.value()?)
}

/// How far (mm) the boundaries of `a` and `b` are apart, one inside the other or not. (The kernel looks
/// for each corner of the one in the other if that is a solid itself, but not if a compound holds it.)
fn gap_of(a: &Shape, b: &Shape) -> Answer<f64> {
    distance_of(&compound_of([a.clone()])?, &compound_of([b.clone()])?)
}

/// [`distance_of`], and 0 also when one lies inside a solid of the other.
fn separation_of(a: &Shape, b: &Shape) -> Answer<f64> {
    let gap = gap_of(a, b)?;
    if gap > TOUCHING && (holds(a, b)? || holds(b, a)?) {
        return Ok(0.0);
    }
    Ok(gap)
}

/// Whether [`separation_of`] is more than `eps`. That can be told from the parts alone whose boxes come
/// within `eps` of each other.
fn separation_exceeds_of(a: &Shape, b: &Shape, eps: f64) -> Answer<bool> {
    Ok(separation_of(a, b)? > eps)
}

/// Whether a solid of `outer` holds a piece of `inner`. Their boundaries are apart, so that one corner of
/// each piece tells.
fn holds(outer: &Shape, inner: &Shape) -> Answer<bool> {
    let mut corners = Vec::new();
    a_corner_of_each_piece(inner, &mut corners);
    let around = wide_box(outer)?;
    corners.retain(|p| !around.is_out_pnt(p));
    if corners.is_empty() {
        return Ok(false);
    }
    for solid in Explorer::find(outer, ShapeEnum::Solid) {
        let mut side = SolidClassifier::new(&solid)?;
        for p in &corners {
            side.perform(p, TOUCHING)?;
            if side.state() != State::Out {
                return Ok(true);
            }
        }
    }
    if Explorer::new(outer, ShapeEnum::Face, ShapeEnum::Solid).more() {
        fail!("not yet written for the Rust kernel, for a shape with faces outside its solids");
    }
    Ok(false)
}

/// A corner of every solid of `s`, and of every shell, face, wire or edge that no solid holds.
fn a_corner_of_each_piece(s: &Shape, corners: &mut Vec<Pnt>) {
    match s.shape_type() {
        ShapeEnum::Compound | ShapeEnum::CompSolid => {
            for part in Children::of(s) {
                a_corner_of_each_piece(&part, corners);
            }
        }
        _ => {
            let vertices = Explorer::find(s, ShapeEnum::Vertex);
            corners.extend(
                vertices
                    .take(1)
                    .map(|v| pnt(&Vertex::from_shape_unchecked(v))),
            );
        }
    }
}

/// One of the solids that a shape is made of.
struct Piece {
    /// Where it lies in the shape: the numbers of the children on the way to it.
    path: Vec<usize>,
    solid: Shape,
    around: BndBox,
}

/// The solids of `s`, in order.
fn pieces_of(s: &Shape) -> Answer<Vec<Piece>> {
    let mut pieces = Vec::new();
    add_pieces(s, &mut Vec::new(), &mut pieces)?;
    Ok(pieces)
}

fn add_pieces(s: &Shape, path: &mut Vec<usize>, pieces: &mut Vec<Piece>) -> Answer<()> {
    match s.shape_type() {
        ShapeEnum::Solid => pieces.push(Piece {
            path: path.clone(),
            solid: s.clone(),
            around: wide_box(s)?,
        }),
        ShapeEnum::Compound | ShapeEnum::CompSolid => {
            for (k, part) in Children::of(s).enumerate() {
                path.push(k);
                add_pieces(&part, path, pieces)?;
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
fn volume_in_both(xs: &[&Piece], ys: &[&Piece]) -> Answer<f64> {
    let solids = |of: &[&Piece]| of.iter().map(|p| p.solid.clone()).collect();
    let made = boolean_of_groups(Operation::Common, solids(xs), solids(ys))?;
    volume_of(made.shape())
}

/// The volume (mm³) that `a` and `b` share. Two solids of one operand that overlap count once.
fn common_volume_of(a: &Shape, b: &Shape, _facts: &SolidFacts) -> Answer<f64> {
    let (xs, ys) = (pieces_of(a)?, pieces_of(b)?);
    // Solid by solid: one boolean of two compounds of many solids takes far more memory.
    let mut total = 0.0;
    let (mut of_x, mut of_y) = (vec![Vec::new(); xs.len()], vec![Vec::new(); ys.len()]);
    for (i, x) in xs.iter().enumerate() {
        for (j, y) in ys.iter().enumerate() {
            if x.around.is_out(&y.around) {
                continue;
            }
            let shared = volume_in_both(&[x], &[y])?;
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
    total = 0.0;
    for x in &groups_x {
        for y in &groups_y {
            let meet = |p: &&Piece| y.iter().any(|q| !p.around.is_out(&q.around));
            if x.iter().any(meet) {
                total += volume_in_both(x, y)?;
            }
        }
    }
    Ok(total)
}

/// `pieces` in groups, so that no two groups share volume where the other operand is; and whether any
/// group has more than one. `partners`: for each solid of the other operand, those it shares volume with.
fn overlapping<'a>(
    pieces: &'a [Piece],
    partners: &[Vec<usize>],
) -> Answer<(Vec<Vec<&'a Piece>>, bool)> {
    // By piece the first one of its group.
    let mut first: Vec<usize> = (0..pieces.len()).collect();
    let mut some = false;
    for (n, of_one) in partners.iter().enumerate() {
        for (at, &i) in of_one.iter().enumerate() {
            for &j in &of_one[..at] {
                let together = |of: &[usize]| of.contains(&i) && of.contains(&j);
                if first[i] == first[j]
                    || pieces[i].around.is_out(&pieces[j].around)
                    || partners[..n].iter().any(|of| together(of))
                    || volume_in_both(&[&pieces[i]], &[&pieces[j]])? <= NOTHING_SHARED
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
    let group = |k| {
        (0..pieces.len())
            .filter(|&i| first[i] == k)
            .map(|i| &pieces[i])
            .collect()
    };
    let groups = (0..pieces.len())
        .map(group)
        .filter(|g: &Vec<_>| !g.is_empty());
    Ok((groups.collect(), some))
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
