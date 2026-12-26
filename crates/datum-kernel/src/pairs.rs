//! How far two shapes are apart, and what they share.
//!
//! The three measurements are [`distance_of`], [`separation_of`] and [`common_volume_of`]. The functions of
//! the bridge ask for one pair, a batch of pairs or all pairs within a shape, with the same answers.

use std::collections::BTreeSet;
use std::f64::consts::PI;
use std::slice::from_ref;

use occt_bndbase::BndBox;
use occt_bop::{BooleanOperation, Operation};
use occt_brepextrema::nearest::{crossing, nearest, within, Crossing};
use occt_parallel::work;
use occt_topo::brep::tool::{degenerated, tolerance_edge};
use occt_topo::top_exp::map_shapes;
use occt_topo::{Edge, Explorer, IndexedMapOfShape, Shape, ShapeEnum};

use crate::batch::side_by_side;
use crate::booleans::boolean_of_groups;
use crate::bounds::wide_box;
use crate::context::{OcctCtx, UniquePtr};
use crate::error::{called, fail, message, Answer, Failure, Result};
use crate::integral::Integral;
use crate::operands::{Operands, Piece, Placed};
use crate::skins::remedy_for;
use crate::transforms::{placed, placement};
use crate::types::PairAnswerRaw;
use crate::volumes::{area_of, centre_of, measured_volume_of};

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
pub(crate) fn apart(a: &Placed, b: &Placed, reach: f64) -> Answer<bool> {
    Ok(within(&a.known.body, &b.known.body, &a.towards(b), reach)?.is_none())
}

/// Whether a solid of one holds a piece of the other. Their surfaces must be apart.
fn one_in_the_other(kept: &Operands, a: &Placed, b: &Placed) -> Answer<bool> {
    Ok(kept.holds(a, b)? || kept.holds(b, a)?)
}

/// How far (mm) `a` and `b` are apart. 0 when their surfaces touch or cross, and when one is a solid with the
/// other inside. (Inside of a solid in a compound it is the distance to the wall.)
fn distance_of(a: &Placed, b: &Placed) -> Answer<f64> {
    let gap = gap_of(a, b)?;
    let is_solid = |s: &Placed| s.shape.shape_type() == ShapeEnum::Solid;
    if gap > TOUCHING && ((is_solid(a) && a.holds(b)?) || (is_solid(b) && b.holds(a)?)) {
        return Ok(0.0);
    }
    Ok(gap)
}

/// How far (mm) `a` and `b` are apart, and 0 also when one lies inside a solid of the other.
fn separation_of(kept: &Operands, a: &Placed, b: &Placed) -> Answer<f64> {
    let gap = gap_of(a, b)?;
    if gap > TOUCHING && one_in_the_other(kept, a, b)? {
        return Ok(0.0);
    }
    Ok(gap)
}

/// Whether [`separation_of`] is more than `eps` (mm). That is known from the parts alone that come so near.
fn separation_exceeds_of(kept: &Operands, a: &Placed, b: &Placed, eps: f64) -> Answer<bool> {
    if eps < TOUCHING {
        return Ok(separation_of(kept, a, b)? > eps);
    }
    Ok(apart(a, b, eps)? && !one_in_the_other(kept, a, b)?)
}

/// What two bodies share: its volume (mm³), and itself if there is anything.
struct Shared {
    volume: Integral,
    body: Option<Shape>,
}

/// So many pairs of faces a boolean may cross. A million takes seconds and hundreds of megabytes. (The long triangles of
/// a round end face all meet in one corner: each meets every other.)
const MOST_FACE_PAIRS: usize = 5_000_000;

/// An error where a boolean of the two would take forever.
fn require_few_faces(a: &Placed, b: &Placed) -> Answer<()> {
    let faces = |s: &Placed| -> Answer<Vec<BndBox>> {
        let faces = Explorer::find(&s.shape, ShapeEnum::Face);
        faces.map(|f| wide_box(&f)).collect()
    };
    let count = |s: &Placed| Explorer::find(&s.shape, ShapeEnum::Face).count();
    let (n, m) = (count(a), count(b));
    if (n + m) * (n + m) / 2 < MOST_FACE_PAIRS {
        return Ok(());
    }
    // All faces near the other body with one another: those of one side share edges.
    let (around_a, around_b) = (wide_box(&a.shape)?, wide_box(&b.shape)?);
    let mut near = faces(a)?;
    near.retain(|f| !f.is_out(&around_b));
    let mut others = faces(b)?;
    others.retain(|f| !f.is_out(&around_a));
    near.append(&mut others);
    let start = |b: &BndBox| b.get().map_or(f64::INFINITY, |b| b.0);
    near.sort_by(|a, b| start(a).total_cmp(&start(b)));
    let mut pairs = 0;
    for (k, one) in near.iter().enumerate() {
        work::tick();
        let end = one.get().map_or(f64::INFINITY, |b| b.3);
        let beside = near[k + 1..].iter().take_while(|other| start(other) <= end);
        pairs += beside.filter(|other| !other.is_out(one)).count();
        if pairs > MOST_FACE_PAIRS {
            fail!("too many faces (or long triangles of a mesh) lie where the two meet to intersect them");
        }
    }
    Ok(())
}

/// What lies in one of `xs` and in one of `ys`. All go into one boolean, which crosses those of one side with
/// each other too, so that a place in two of `xs` counts once.
fn in_both(xs: &[Placed], ys: &[Placed]) -> Answer<(Shared, BooleanOperation)> {
    let solids = |of: &[Placed]| of.iter().map(|p| p.shape.clone()).collect();
    let made = boolean_of_groups(Operation::Common, solids(xs), solids(ys))
        .map_err(Failure::without_code)?;
    let shared = Shared {
        volume: measured_volume_of(made.shape())?,
        body: Some(made.shape().clone()),
    };
    Ok((shared, made))
}

/// What two solids share.
fn shared_by(a: &Placed, b: &Placed) -> Answer<Shared> {
    // (Where that cannot be told the boolean has to say it.)
    if apart(a, b, TOUCHING).unwrap_or(false) {
        // One of them is wholly in the other or has all of the other around it. (Where each holds a part of
        // the surface of the other, one lies around a hollow of the other.)
        let whole = |s: &Placed| -> Answer<Shared> {
            let body = Some(s.shape.clone());
            Ok(Shared {
                volume: s.known.volume()?,
                body,
            })
        };
        match (a.holds(b)?, b.holds(a)?) {
            (false, false) => {
                return Ok(Shared {
                    volume: Integral::default(),
                    body: None,
                })
            }
            (true, false) => return whole(b),
            (false, true) => return whole(a),
            (true, true) => {}
        }
    }
    require_few_faces(a, b)?;
    let (shared, made) = in_both(from_ref(a), from_ref(b))?;
    let volume = shared.volume.value;
    let remedy = || remedy_for(&[&a.shape, &b.shape]);
    let most = f64::min(a.known.volume()?.value, b.known.volume()?.value);
    if volume > most * (1.0 + 1e-6) + NOTHING_SHARED {
        fail!(
            "the boolean says that they share {volume} mm3, and one of them has only {most}{}",
            remedy()
        );
    }
    let least = shared_at_least(a, b, volume)?;
    if volume < 0.99 * least {
        fail!(
            "the boolean says that they share {volume} mm3, and it is more than {least:.3}{}",
            remedy()
        );
    }
    // (Else a collision would pass for none.)
    if volume <= NOTHING_SHARED {
        if let Some(doubt) = doubt_of_nothing(a, b, &made)? {
            fail!(
                "the boolean says that they share nothing, but their faces {doubt}{}",
                remedy()
            );
        }
    }
    Ok(shared)
}

/// A volume (mm³) that two solids share for certain and that is cheap to see: the largest ball in both around the middle
/// of one of them. A boolean that takes one for apart from the other says far less. 0 where `volume`, what a boolean
/// says, is most of one of them: then nobody has to look.
fn shared_at_least(a: &Placed, b: &Placed, volume: f64) -> Answer<f64> {
    if volume >= 0.5 * f64::min(a.known.volume()?.value, b.known.volume()?.value) {
        return Ok(0.0);
    }
    let mut least = 0.0f64;
    for (solid, other) in [(a, b), (b, a)] {
        let there = other.towards(solid);
        for p in solid.known.middles()? {
            work::tick();
            let room = other.known.room_around(&p.transformed(&there))?;
            if room > 0.0 {
                let room = room.min(solid.known.room_around(&p)?);
                least = least.max(4.0 / 3.0 * PI * room.powi(3));
            }
        }
    }
    Ok(least)
}

/// Where two solids seem to cross though a boolean says that they share nothing.
pub(crate) enum Doubt {
    /// There a face of the one goes through the other.
    Crossing([f64; 3]),
    /// Their faces lie side by side so long that nobody can tell.
    Unknown,
}

impl std::fmt::Display for Doubt {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Doubt::Crossing([x, y, z]) => write!(f, "cross at ({x:.4}, {y:.4}, {z:.4})"),
            Doubt::Unknown => write!(f, "lie along each other so far that they may cross"),
        }
    }
}

/// Whether a face of the one goes through the other, by a search of its own. What the boolean of the two took for one is left
/// out: faces that lie on each other all along have no end of places to look at.
fn doubt_of_nothing(a: &Placed, b: &Placed, made: &BooleanOperation) -> Answer<Option<Doubt>> {
    let (numbers, others) = (a.numbers(), b.numbers());
    let mut as_one = BTreeSet::new();
    for (one, two) in made.in_one_place() {
        for (x, y) in [(&one, &two), (&two, &one)] {
            // (An index of 0 is that of no part.)
            as_one.insert((numbers.find_index(x), others.find_index(y)));
        }
    }
    let as_one = |x: usize, y: usize| as_one.contains(&(x + 1, y + 1));
    Ok(
        match crossing(&a.known.body, &b.known.body, &a.towards(b), &as_one)? {
            Crossing::At(place) => {
                let p = place.points[0].transformed(a.place().transformation());
                Some(Doubt::Crossing([p.x(), p.y(), p.z()]))
            }
            Crossing::Nowhere => None,
            Crossing::Unknown => Some(Doubt::Unknown),
        },
    )
}

/// For a boolean of two solids that says that they share `volume`: a volume (mm³) that they share for certain, and what
/// speaks against it if it says that they share nothing. (Nothing is said of other shapes than solids.)
pub(crate) fn seen_shared(
    kept: &Operands,
    a: &Shape,
    b: &Shape,
    volume: f64,
    made: &BooleanOperation,
) -> Answer<(f64, Option<Doubt>)> {
    if a.shape_type() != ShapeEnum::Solid || b.shape_type() != ShapeEnum::Solid {
        return Ok((0.0, None));
    }
    let (a, b) = (kept.of(a)?, kept.of(b)?);
    let least = shared_at_least(&a, &b, volume)?;
    let cross = if volume > NOTHING_SHARED {
        None
    } else {
        doubt_of_nothing(&a, &b, made)?
    };
    Ok((least, cross))
}

/// What two bodies share. An error of `what` where one is no body and may meet the other.
fn share(x: &Piece, y: &Piece, what: &str) -> Answer<Shared> {
    if x.body.is_err() || y.body.is_err() {
        let around = |p: &Piece| wide_box(&p.shape().shape);
        if around(x)?.is_out(&around(y)?) {
            return Ok(Shared {
                volume: Integral::default(),
                body: None,
            });
        }
    }
    shared_by(x.solid(what)?, y.solid(what)?)
}

/// The volume (mm³) that `a` and `b` share. Two solids of one operand that overlap count once.
fn common_volume_of(kept: &Operands, a: &Shape, b: &Shape) -> Answer<f64> {
    let pieces = |s: &Shape| kept.pieces(&kept.of(s)?);
    let (xs, ys) = (pieces(a)?, pieces(b)?);
    // Solid by solid: one boolean of two compounds of many solids takes far more memory.
    let mut total = 0.0;
    let (mut of_x, mut of_y) = (vec![Vec::new(); xs.len()], vec![Vec::new(); ys.len()]);
    for (i, x) in xs.iter().enumerate() {
        work::tick();
        for (j, y) in ys.iter().enumerate() {
            work::tick();
            let shared = share(x, y, "common_volume")?.volume.value;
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
        work::tick();
        group.iter().for_each(|&j| in_group[j] = g);
    }
    total = 0.0;
    for x in &groups_x {
        work::tick();
        let mut met: Vec<usize> = x
            .iter()
            .flat_map(|&i| &of_x[i])
            .map(|&j| in_group[j])
            .collect();
        met.sort_unstable();
        met.dedup();
        for y in met {
            work::tick();
            let of = |pieces: &[Piece], group: &[usize]| -> Answer<Vec<Placed>> {
                let solid = |&k: &usize| Ok(pieces[k].solid("common_volume")?.clone());
                group.iter().map(solid).collect()
            };
            total += in_both(&of(&xs, x)?, &of(&ys, &groups_y[y])?)?
                .0
                .volume
                .value;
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
        work::tick();
        for (at, &i) in of_one.iter().enumerate() {
            work::tick();
            for &j in &of_one[..at] {
                work::tick();
                let together = |of: &Vec<usize>| of.contains(&i) && of.contains(&j);
                if first[i] == first[j]
                    || partners[..n].iter().any(together)
                    || share(&pieces[i], &pieces[j], "common_volume")?.volume.value
                        <= NOTHING_SHARED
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
    pub(crate) fn operand(&self, h: usize) -> Answer<Placed> {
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
            separation_of(&self.operands, &self.operand(a)?, &self.operand(b)?)
        })
    }

    /// Whether `separation` is more than `eps` (mm, at least 1e-7).
    pub fn separation_exceeds(&mut self, a: usize, b: usize, eps: f64) -> Result<bool> {
        called("separation", || {
            separation_exceeds_of(&self.operands, &self.operand(a)?, &self.operand(b)?, eps)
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
        let ([at_a, at_b], []) = place.as_chunks::<8>() else {
            out.first_error = "pair_query: a malformed query".to_string();
            return out;
        };
        let moves = |at: &[f64; 8]| at[0] != 0.0;
        let operand = |h: usize, at: &[f64; 8]| {
            message("locate", || {
                let &[_, ax, ay, az, angle, dx, dy, dz] = at;
                let s = self.shape(h)?;
                if !moves(at) {
                    return Ok(s.clone());
                }
                Ok(placed(s, &placement([ax, ay, az], angle, [dx, dy, dz])?))
            })
        };
        // (Told as if each was asked for on its own: a move that fails ends it all, and a shape that is not there is told by
        // each measurement.)
        let (a, b) = match (operand(a, at_a), operand(b, at_b)) {
            (Ok(a), Ok(b)) => (a, b),
            (Err(why), _) if moves(at_a) => {
                return PairAnswerRaw {
                    first_error: why,
                    ..out
                }
            }
            (_, Err(why)) if moves(at_b) => {
                return PairAnswerRaw {
                    first_error: why,
                    ..out
                }
            }
            (Err(why), _) | (_, Err(why)) => {
                if measure == 3 {
                    (out.then_state, out.then_error) = (2, why.clone());
                }
                return PairAnswerRaw {
                    first_error: why,
                    ..out
                };
            }
        };
        let kept = &self.operands;
        let common = || message("common_volume", || common_volume_of(kept, &a, &b));
        let first = match measure {
            0 => message("distance", || distance_of(&kept.of(&a)?, &kept.of(&b)?)),
            1 | 3 => message("separation", || {
                separation_of(kept, &kept.of(&a)?, &kept.of(&b)?)
            }),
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
                        separation_exceeds_of(
                            &this.operands,
                            &this.operand(a[k])?,
                            &this.operand(b[k])?,
                            eps,
                        )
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
                work::tick();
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
        called("interference", || {
            let pieces = self.operands.pieces(&self.operand(h)?)?;
            let mut told = Vec::new();
            for (x, y) in pairs_of(&pieces).filter(|(x, y)| x.path != y.path) {
                work::tick();
                let shared = share(x, y, "interference")?;
                if shared.volume.value > NOTHING_SHARED {
                    let overlap = Overlap {
                        error: 0.0,
                        ..Overlap::of(&shared)?
                    };
                    overlap.tell([&x.path, &y.path], [0.0; 2], &mut told);
                }
            }
            Ok(told)
        })
    }

    /// The same for all that `volume` of `h` adds up, the bodies of a mesh as well, however little
    /// they share. `unknown`: why a pair could not be measured, else empty.
    pub fn volume_overlaps(&self, h: usize, unknown: &mut Vec<String>) -> Result<Vec<f64>> {
        called("volume_overlaps", || {
            let whole = self.shape(h)?;
            let loose = Explorer::new(whole, ShapeEnum::Face, ShapeEnum::Solid).more();
            if !loose && Explorer::find(whole, ShapeEnum::Solid).take(2).count() < 2 {
                return Ok(Vec::new());
            }
            let pieces = self.operands.bodies_that_add_up(whole)?;
            let mut told = Vec::new();
            for (x, y) in pairs_of(&pieces) {
                work::tick();
                let (Ok(a), Ok(b)) = (&x.body, &y.body) else {
                    continue;
                };
                let measured = message("volume", || {
                    let shared = shared_by(a, b)?;
                    Ok(if shared.volume.value > 0.0 {
                        Some(Overlap::of(&shared)?)
                    } else {
                        None
                    })
                });
                let volumes =
                    || Ok::<_, Failure>([a.known.volume()?.value, b.known.volume()?.value]);
                let (overlap, why) = match measured {
                    Ok(None) => continue,
                    Ok(Some(overlap)) => (overlap, String::new()),
                    // Anything from nothing to all of the smaller one.
                    Err(why) => {
                        let [a, b] = volumes()?;
                        (Overlap::unknown(0.5 * a.min(b)), why)
                    }
                };
                unknown.push(why);
                overlap.tell([&x.own_path, &y.own_path], volumes()?, &mut told);
            }
            Ok(told)
        })
    }
}

/// Every two of `pieces`.
fn pairs_of(pieces: &[Piece]) -> impl Iterator<Item = (&Piece, &Piece)> {
    let after = |(k, x)| pieces[k + 1..].iter().map(move |y| (x, y));
    pieces.iter().enumerate().flat_map(after)
}

/// What two bodies share, as it is told.
struct Overlap {
    volume: f64,
    /// How far (mm³) that may be off.
    error: f64,
    centre: [f64; 3],
    /// From where to where (mm).
    around: [f64; 6],
}

/// A body that is thinner than this (mm) may be what is left between two faces in one place, and nothing at all.
const SLIVER: f64 = 1e-3;

/// No more than this part of a volume was ever seen to hide in the tolerances of the edges.
const MOST_IN_TOLERANCES: f64 = 1.0 / 2000.0;

/// The volume (mm³) of the tubes around the edges of `s` in which its faces need not meet.
fn in_tolerances(s: &Shape) -> Answer<f64> {
    let mut edges = IndexedMapOfShape::new();
    map_shapes(s, ShapeEnum::Edge, &mut edges);
    let mut hidden = 0.0;
    for k in 1..=edges.extent() {
        work::tick();
        let edge = Edge::from_shape_unchecked(edges.find_key(k).clone());
        if !degenerated(&edge) {
            let length = occt_gprop::linear_properties(&edge, false)?.mass();
            hidden += PI * tolerance_edge(&edge).powi(2) * length;
        }
    }
    Ok(hidden)
}

impl Overlap {
    fn of(shared: &Shared) -> Answer<Overlap> {
        let Some(body) = &shared.body else {
            return Ok(Overlap::unknown(shared.volume.value));
        };
        let centre = centre_of(body)?;
        let (x0, y0, z0, x1, y1, z1) = wide_box(body)?.get()?;
        let Integral { value, error } = shared.volume;
        let thin = value <= 0.5 * SLIVER * area_of(body)?;
        Ok(Overlap {
            volume: value,
            // (An edge that a boolean made may be no better than its tolerance.)
            error: if thin {
                value
            } else {
                error + f64::min(in_tolerances(body)?, MOST_IN_TOLERANCES * value)
            },
            centre: [centre.x(), centre.y(), centre.z()],
            around: [x0, y0, z0, x1, y1, z1],
        })
    }

    /// `half`, give or take as much, anywhere.
    fn unknown(half: f64) -> Overlap {
        let far = f64::INFINITY;
        Overlap {
            volume: half,
            error: half,
            centre: [0.0; 3],
            around: [-far, -far, -far, far, far, far],
        }
    }

    /// Its numbers, those of the two bodies (their volumes), and their paths, each with its length before it.
    fn tell(&self, paths: [&[usize]; 2], volumes: [f64; 2], told: &mut Vec<f64>) {
        told.extend([self.volume, self.error]);
        told.extend(self.centre);
        told.extend(self.around);
        told.extend(volumes);
        for path in paths {
            work::tick();
            told.push(path.len() as f64);
            told.extend(path.iter().map(|&k| k as f64));
        }
    }
}

/// Between which volumes (mm³) lies what two solids share for certain: the least, and `most`.
pub fn least_shared(ctx: &OcctCtx, a: usize, b: usize, most: &mut f64) -> Result<f64> {
    *most = ctx.common_volume(a, b)?;
    Ok(*most)
}
