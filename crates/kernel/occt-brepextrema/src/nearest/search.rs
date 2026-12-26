//! The search over pairs of pieces.

use std::cmp::Ordering;
use std::collections::BinaryHeap;

use occt_gp::{Pnt, Trsf};
use occt_classify::pieces::vec3::{along, cross, dot, length, sub, times, Move, V};
use occt_classify::pieces::{point_of, At, Bend, Body, Jet, Lean, Node, Part, Piece, Range, Seen, Sheet, Side, What};

use crate::{Error, Result};

/// Two points of two bodies.
#[derive(Clone, Copy, Debug)]
pub struct Place {
    pub distance: f64,
    /// One on each body, both in the frame of the first.
    pub points: [Pnt; 2],
    /// Which corner, edge or face each lies on ([`Body::part`]).
    pub parts: [usize; 2],
    /// The parameters there: none on a corner, one on an edge and two on a face.
    pub parameters: [[f64; 2]; 2],
}

/// The nearest place of `a` and `b`, which stands moved by `place` in the frame of `a`. Nothing if one has no corner, edge
/// or face. It is the distance of two real points; nowhere are the bodies nearer by more than a ten thousandth of it, or
/// than 0.0001 mm. (Of two that are as near all along, such as a pin in its hole, that is known to 0.001 mm.) An error where
/// that is not certain after [`MOST`] pairs of pieces.
///
/// This is about the surfaces of the bodies: of two that lie one in the other it is the distance to the wall.
pub fn nearest(a: &Body, b: &Body, place: &Trsf) -> Result<Option<Place>> {
    let mut search = Search::new(a, b, place, f64::INFINITY, 0.0);
    let found = search.run()?;
    if search.unsettled() {
        return Err(Error::NotDone("how far two shapes are apart could not be told"));
    }
    Ok(found)
}

/// A place where `a` and `b` are no farther than `reach` apart, if there is one. It need not be the nearest. An error where
/// that cannot be told: the two are just as far apart all along.
pub fn within(a: &Body, b: &Body, place: &Trsf, reach: f64) -> Result<Option<Place>> {
    Ok(within_counted(a, b, place, reach)?.0)
}

/// [`within`], and how many pairs of pieces it took: the measure of its work, for tests.
#[doc(hidden)]
pub fn within_counted(a: &Body, b: &Body, place: &Trsf, reach: f64) -> Result<(Option<Place>, usize)> {
    // (The first number above it: two that are just as far apart as it are within it.)
    let mut search = Search::new(a, b, place, reach.next_up(), reach);
    let found = search.run()?;
    if found.is_none() && search.unsettled() {
        return Err(Error::NotDone("whether two shapes come so near could not be told"));
    }
    Ok((found, search.count))
}

/// Where a face of the one goes through a face or an edge of the other, well within both.
#[derive(Clone, Copy, Debug)]
pub enum Crossing {
    /// There the insides of two solids overlap for certain.
    At(Place),
    /// There is no such place. One may still be in the other, or they overlap by less than about 0.00005 of their size.
    Nowhere,
    /// The search ended before all of the two was looked at: they run side by side so long.
    Unknown,
}

impl Crossing {
    /// The place, if one is known.
    pub fn place(self) -> Option<Place> {
        match self {
            Crossing::At(place) => Some(place),
            _ => None,
        }
    }
}

/// Whether `a` and `b` cross, and where. Two parts by whose numbers `as_one` says so lie in one place, where they do not cross.
pub fn crossing(a: &Body, b: &Body, place: &Trsf, as_one: &dyn Fn(usize, usize) -> bool) -> Result<Crossing> {
    let mut search = Search::new(a, b, place, CROSS, 0.0);
    search.through = Some(as_one);
    let found = search.run()?;
    let known = if search.unsettled() { Crossing::Unknown } else { Crossing::Nowhere };
    Ok(found.map_or(known, Crossing::At))
}

/// Two points no farther apart than this (mm) are one place where two faces cross.
pub(super) const CROSS: f64 = 1e-9;
/// Two faces cross where the sine of the angle between them is more than this. (A cylinder that is pressed 1e-9 mm into a
/// plane crosses it too, at a smaller one.)
const STEEP: f64 = 0.01;
/// So far (mm) from its ends and its outline a crossing lies well within an edge or a face.
pub(super) const WELL_WITHIN: f64 = 1e-3;
/// So many pairs of pieces are looked at for a crossing.
const FOR_A_CROSSING: usize = 30_000;

/// So many pairs of pieces are looked at with full care. Bodies that are as near all along (a pin in its hole) have no end
/// of pairs that may be nearest; from here on ever less is taken for no difference: 0.001 mm after ten times as many.
const CAREFUL: usize = 5_000;
/// From so many pairs on it is worth to ask how surfaces without a formula are bent, and the search takes for no difference
/// what it may.
const FOR_SHEETS: usize = 500;
/// The same for how often Newton's method ends in a place that is just as near as the best one.
const AS_NEAR: usize = 50;
/// But never more than this (mm), or this part of the distance.
const LOOSE: f64 = 1e-3;
const LOOSE_PART: f64 = 1e-4;
/// After so many pairs the search ends, and nothing is known but the places it found.
const MOST: usize = 1_000_000;
/// For pieces of two parts that come for the first time.
const TRY_NOW: u8 = u8::MAX;
/// Pieces smaller than this (mm) are points.
const POINT: f64 = 1e-8;
/// The distances that may come nearer to a place than this are the same (mm).
const SAME: f64 = 1e-7;
/// So much (mm) a bound may be off, for the numbers are only so exact.
const ROUNDING: f64 = 1e-12;

struct Search<'a> {
    a: &'a Body,
    b: &'a Body,
    place: Move,
    /// Only what is nearer counts, and once it is as near as `enough` that is all.
    best: f64,
    enough: f64,
    found: Option<Place>,
    /// How many pairs of bent pieces were looked at, and how many pairs came at all.
    looks: usize,
    count: usize,
    as_near: usize,
    /// Only places count where they go through one another, of parts that are not one by their numbers.
    through: Option<&'a dyn Fn(usize, usize) -> bool>,
    pairs: BinaryHeap<Pair<'a>>,
}

struct Pair<'a> {
    a: &'a Node,
    b: &'a Node,
    /// They are at least so far apart, and the flat pieces in their middle just so far.
    least: f64,
    flat: f64,
    /// Where on the axes of both those are the nearest.
    at: [f64; 6],
    /// The size of both, and whether one is more than a piece of a part.
    size: f64,
    whole: bool,
    /// Where a reach is asked for, the distance of the flat pieces, else 0: of those that may be as near as that, those that
    /// look nearest come first.
    hope: f64,
    number: usize,
    /// So many cuts to wait before Newton's method is tried again.
    wait: u8,
    holds: Holds,
}

/// What two pieces may hold: places from which it goes up either way, or on a line that is as near all along.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Holds {
    Unknown,
    /// One such place at most.
    One,
    /// Only places where the two cross, all on one line. (Two faces that are nowhere side by side.)
    Crossing,
}

impl Ord for Pair<'_> {
    fn cmp(&self, o: &Self) -> Ordering {
        // (The heap gives the greatest first.)
        let nearer = o.least.total_cmp(&self.least);
        // Bodies that overlap have many pairs that may be at one place. First comes what holds several parts, and of that the
        // smallest: it leads straight down to two faces that may cross. Of two pieces the larger come first, so that no corner
        // is left out if the search has to end early.
        let size = match (self.whole, o.whole) {
            (true, true) => o.size.total_cmp(&self.size),
            (false, false) => o.hope.total_cmp(&self.hope).then(self.size.total_cmp(&o.size)),
            (whole, _) => whole.cmp(&!whole),
        };
        nearer.then(size).then(o.number.cmp(&self.number))
    }
}
impl PartialOrd for Pair<'_> {
    fn partial_cmp(&self, o: &Self) -> Option<Ordering> {
        Some(self.cmp(o))
    }
}
impl PartialEq for Pair<'_> {
    fn eq(&self, o: &Self) -> bool {
        self.cmp(o) == Ordering::Equal
    }
}
impl Eq for Pair<'_> {}

/// Two parts with their sheets, as Newton's method takes them.
pub(super) type Sides<'a> = [(&'a Part, &'a Sheet, &'a Piece); 2];

impl<'a> Search<'a> {
    fn new(a: &'a Body, b: &'a Body, place: &Trsf, best: f64, enough: f64) -> Search<'a> {
        Search { a, b, place: Move::new(place), best, enough, found: None, looks: 0, count: 0, as_near: 0, through: None, pairs: BinaryHeap::new() }
    }

    fn run(&mut self) -> Result<Option<Place>> {
        let (Some(a), Some(b)) = (self.a.root(), self.b.root()) else {
            return Ok(None);
        };
        let most = if self.through.is_some() { FOR_A_CROSSING } else { MOST };
        self.consider(a, b, TRY_NOW)?;
        while let Some(pair) = self.pairs.peek() {
            occt_parallel::tick();
            if self.is_enough() || pair.least >= self.limit() || self.looks > most {
                break;
            }
            let Some(pair) = self.pairs.pop() else { break };
            self.look_into(pair)?;
        }
        Ok(self.found)
    }

    fn is_enough(&self) -> bool {
        self.found.is_some() && (self.through.is_some() || self.best <= self.enough)
    }

    /// What cannot come nearer than this is left out.
    fn limit(&self) -> f64 {
        // (As long as there is no place nothing is left out that may be one.)
        if self.found.is_none() {
            return self.best;
        }
        let tired = (self.looks as f64 / CAREFUL as f64).max(self.as_near as f64 / AS_NEAR as f64);
        let same = SAME.max(1e-4 * self.best.min(1.0));
        let loose = if tired > 1.0 { 1e-6 * tired * tired * tired } else { 0.0 };
        self.best - (same + loose).min(self.loosest().max(same))
    }

    /// The bodies may be nearer than the place that was found by no more than this.
    fn loosest(&self) -> f64 {
        LOOSE.max(LOOSE_PART * self.best)
    }

    /// Whether the search has ended though something that was left may be nearer than what was found.
    fn unsettled(&self) -> bool {
        let left = self.pairs.peek().map_or(f64::INFINITY, |pair| pair.least);
        !self.is_enough() && left < self.limit()
    }

    /// Two pieces, or whole parts: worth a look?
    fn consider(&mut self, a: &'a Node, b: &'a Node, wait: u8) -> Result<()> {
        if let (Some(p), Some(q)) = (self.a.part_of(a), self.b.part_of(b)) {
            // Only an edge or a face goes through a face.
            if let Some(as_one) = self.through {
                if p.parameters + q.parameters < 3 || a.part().zip(b.part()).is_some_and(|(x, y)| as_one(x, y)) {
                    return Ok(());
                }
                if let (Some(c), Some(d)) = (&p.carrier, &q.carrier) {
                    if c.steepest(a, d, |v| self.place.point(v), |v| self.place.turned(v)) < STEEP {
                        return Ok(());
                    }
                }
            }
            // Of two flat faces the nearest place always lies on an edge too.
            if p.flat && q.flat && p.parameters + q.parameters == 4 {
                return Ok(());
            }
            // An edge as high above a plane face all along is nearest at one of its ends or above an edge of the face.
            if p.parameters + q.parameters == 3 {
                if let (Some(n), Some(m)) = (p.square, q.square) {
                    if length(cross(n, self.place.turned(m))) < 1e-9 {
                        return Ok(());
                    }
                }
            }
        }
        self.count += 1;
        let between = sub(a.centre, self.place.point(b.centre));
        let limit = self.limit();
        if length(between) - a.reach - b.reach >= limit {
            return Ok(());
        }
        if let (Some(c), Some(d)) = (self.a.part_of(a).and_then(|p| p.carrier.as_ref()), self.b.part_of(b).and_then(|p| p.carrier.as_ref())) {
            let place = &self.place;
            if c.apart(a, d, |v| place.point(v), |v| place.turned(v)) >= limit
                || d.apart(b, c, |v| place.point_back(v), |v| place.turned_back(v)) >= limit
            {
                return Ok(());
            }
        }
        let gap = Gap::new(a, b, &self.place, between);
        if let (Some(p), Some(q)) = (a.piece(), b.piece()) {
            if gap.off == 0.0 {
                return self.meet_flat(a, b, &gap);
            }
            self.looks += 1;
            if gap.falls_across(0, p, limit) || gap.falls_across(a.count, q, limit) {
                return Ok(());
            }
        }
        let (least, flat, at) = gap.measured(limit);
        if least < limit && self.through.is_some() && (self.meet_at_an_end(a, b, &gap, limit) || self.run_along(a, b, &gap)) {
            return Ok(());
        }
        if least < limit && !self.beside_a_carrier(a, b, limit) && !self.beside_a_sheet(a, b, limit)? {
            let holds = match (a.piece(), b.piece()) {
                (Some(p), Some(q)) => gap.holds([p, q], a.count, &self.place, limit),
                _ => Holds::Unknown,
            };
            let number = self.count;
            let whole = a.piece().is_none() || b.piece().is_none();
            let hope = if self.enough > 0.0 { flat } else { 0.0 };
            let pair = Pair { a, b, least, flat, at, size: a.reach + b.reach, whole, hope, number, wait, holds };
            // The first pieces of two parts are tried at once: where the bodies cross that is often all.
            if !whole && wait == TRY_NOW {
                if let Some(pair) = self.solve(pair)? {
                    self.pairs.push(pair);
                }
                return Ok(());
            }
            self.pairs.push(pair);
        }
        Ok(())
    }

    /// Whether one of two bent pieces is as far as `limit` from all of the surface of the other.
    fn beside_a_carrier(&self, a: &'a Node, b: &'a Node, limit: f64) -> bool {
        let (Some(p), Some(q)) = (a.piece(), b.piece()) else { return false };
        // (Where nothing is known yet every place counts. Pieces as flat as that tell it themselves.)
        if limit == f64::INFINITY || a.off + b.off < 0.25 * (self.best - limit) {
            return false;
        }
        // (What is left out here is not looked into again, so hardly anything counts as no difference as long as that is cheap.)
        let limit = if self.looks > FOR_SHEETS { limit } else { self.best - 0.01 * (self.best - limit) };
        let carrier = |body: &'a Body, node| body.part_of(node).and_then(|part| part.carrier);
        let place = &self.place;
        carrier(self.a, a).is_some_and(|c| c.least(b, q, |v| place.point(v), |v| place.turned(v), limit) >= limit)
            || carrier(self.b, b).is_some_and(|c| c.least(a, p, |v| place.point_back(v), |v| place.turned_back(v), limit) >= limit)
    }

    /// The same for surfaces without a formula, by how each is bent where the middle of the other is nearest to it. Two that
    /// run beside each other are told apart by that long before their pieces are flat.
    fn beside_a_sheet(&self, a: &'a Node, b: &'a Node, limit: f64) -> Result<bool> {
        if self.looks < FOR_SHEETS || limit == f64::INFINITY || a.off + b.off < 0.25 * (self.best - limit) {
            return Ok(false);
        }
        let Some([(p, on, x), (q, to, y)]) = self.sides(a, b) else { return Ok(false) };
        let (there, back) = (Side::There(&self.place), Side::Back(&self.place));
        Ok(q.carrier.is_none() && x.half[0] > 0.0 && Seen::is_beside(on, a, x, to, (b, y), &back, limit)?
            || p.carrier.is_none() && y.half[0] > 0.0 && Seen::is_beside(to, b, y, on, (a, x), &there, limit)?)
    }

    /// How each piece leans against the whole surface of the other, if that has a formula.
    fn leans(&self, a: &'a Node, b: &'a Node) -> [Option<Lean>; 2] {
        let place = &self.place;
        let (Some(p), Some(q)) = (a.piece(), b.piece()) else { return [None; 2] };
        let carrier = |body: &'a Body, node| body.part_of(node).and_then(|part| part.carrier);
        [
            carrier(self.b, b).map(|c| c.lean(a, p, |v| place.point_back(v), |v| place.turned_back(v))),
            carrier(self.a, a).map(|c| c.lean(b, q, |v| place.point(v), |v| place.turned(v))),
        ]
    }

    /// Which of two pieces that may meet to cut (whether the first), and across what, so that it is told whether they run along
    /// each other. Nothing if that is not the question.
    fn cut_for_the_turn(&self, a: &'a Node, b: &'a Node) -> Option<(bool, usize)> {
        let (p, q) = (a.piece()?, b.piece()?);
        let gap = Gap::new(a, b, &self.place, sub(a.centre, self.place.point(b.centre)));
        let angle = gap.angle([p, q], a.count);
        if angle.is_some_and(|(angle, [turn, other])| angle - turn - other >= STEEP || turn + other <= 0.5 * STEEP) {
            return None;
        }
        let leans = self.leans(a, b);
        if leans.iter().flatten().any(|lean| lean.least >= STEEP) {
            return None;
        }
        let known = |lean: Option<Lean>| lean.filter(|lean| lean.most.is_finite());
        match leans.map(known) {
            [Some(one), two] if two.is_none_or(|two| one.most <= two.most) => Some((true, one.across)),
            [_, Some(two)] => Some((false, two.across)),
            // (At the pole of a ball the parameters tell nothing. There it is the size that counts.)
            _ if leans.iter().all(Option::is_some) && angle.is_none() => {
                Some(if a.reach >= b.reach { (true, p.across(a, false)) } else { (false, q.across(b, false)) })
            }
            _ => angle.map(|(_, [turn, other])| if turn >= other { (true, p.across_the_turn(a)) } else { (false, q.across_the_turn(b)) }),
        }
    }

    /// Whether two pieces come together only where one of them ends, like a wall and the floor that it stands on: nowhere
    /// where [`goes_through`] would count it.
    fn meet_at_an_end(&self, a: &'a Node, b: &'a Node, gap: &Gap, limit: f64) -> bool {
        let Some(sides) = self.sides(a, b) else { return false };
        let mut ends = [[-1.0, 1.0]; 6];
        for ((node, from), (_, sheet, piece)) in [(a, 0), (b, a.count)].into_iter().zip(sides) {
            for k in 0..node.count {
                let room = WELL_WITHIN / (length(node.axes[k]) + piece.bend.turn(k)).max(1e-300);
                let [low, high] = sheet.range[k].map(|end| (end - piece.middle[k]) / piece.half[k]);
                ends[from + k] = [f64::max(-1.0, low + room), f64::min(1.0, high - room)];
            }
        }
        let ends = &ends[..gap.count];
        ends.iter().any(|[low, high]| low >= high)
            || ends.iter().any(|e| *e != [-1.0, 1.0]) && gap.within(ends).measured(limit).0 >= limit
    }

    /// Whether two pieces that may meet are nowhere askew by more than [`STEEP`].
    fn run_along(&self, a: &'a Node, b: &'a Node, gap: &Gap) -> bool {
        let (Some(p), Some(q)) = (a.piece(), b.piece()) else { return false };
        let place = &self.place;
        let carrier = |body: &'a Body, node| body.part_of(node).and_then(|part| part.carrier);
        let round = carrier(self.a, a).zip(carrier(self.b, b)).is_some_and(|(c, d)| {
            let (middle, reach) = if a.reach < b.reach { (a.centre, a.reach) } else { (place.point(b.centre), b.reach) };
            c.steepest_around(&d, middle, reach, |v| place.point_back(v), |v| place.turned(v)) < STEEP
        });
        round || gap.runs_along([p, q], a.count) || self.leans(a, b).iter().flatten().any(|lean| lean.most < STEEP)
    }

    fn sides(&self, a: &'a Node, b: &'a Node) -> Option<Sides<'a>> {
        let side = |body: &'a Body, node: &'a Node| {
            let (part, piece) = (body.part_of(node)?, node.piece()?);
            Some((part, part.sheet(piece)?, piece))
        };
        Some([side(self.a, a)?, side(self.b, b)?])
    }

    /// Two that are flat: the one place where the line between them stands square on both, if there is one. (Where they run
    /// side by side it lies on an end too.)
    fn meet_flat(&mut self, a: &'a Node, b: &'a Node, gap: &Gap) -> Result<()> {
        let Some(sides) = self.sides(a, b) else { return Ok(()) };
        let Some(s) = gap.square() else { return Ok(()) };
        if s[..gap.count].iter().any(|s| s.abs() > 1.0 + 1e-9) {
            return Ok(());
        }
        let points = [point_of(a, &s[..a.count]), self.place.point(point_of(b, &s[a.count..gap.count]))];
        let at = [at_of(sides[0].2, &s[..a.count]), at_of(sides[1].2, &s[a.count..gap.count])];
        self.offer(&sides, at, points)
    }

    /// `points` at the parameters `at`, if they are nearer than all before and belong to the parts.
    fn offer(&mut self, sides: &Sides<'a>, at: [At; 2], points: [V; 2]) -> Result<()> {
        let distance = length(sub(points[0], points[1]));
        if !(distance < self.best) {
            return Ok(());
        }
        for ((part, sheet, _), at) in sides.iter().zip(at) {
            if !part.has(sheet, at)? {
                return Ok(());
            }
        }
        if self.through.is_some() && !goes_through(sides, &self.place, at)? {
            return Ok(());
        }
        self.best = distance;
        self.found = Some(Place {
            distance,
            points: points.map(|[x, y, z]| Pnt::new(x, y, z)),
            parts: [sides[0].2.part, sides[1].2.part],
            parameters: at,
        });
        Ok(())
    }

    /// Looks for the nearest place from where the flat pieces in the middle of two pieces are nearest. Nothing if that is all
    /// that the two may hold.
    fn solve(&mut self, mut pair: Pair<'a>) -> Result<Option<Pair<'a>>> {
        let Some(sides) = self.sides(pair.a, pair.b) else { return Ok(None) };
        let from = [at_of(sides[0].2, &pair.at[..pair.a.count]), at_of(sides[1].2, &pair.at[pair.a.count..])];
        let (at, points) = descend(&sides, &self.place, from)?;
        self.offer(&sides, at, points)?;
        let distance = length(sub(points[0], points[1]));
        self.as_near += usize::from((distance - self.best).abs() < SAME);
        let told = match pair.holds {
            Holds::Unknown => false,
            Holds::One => true,
            // Where they cross is known by one place: if the line went into both faces from there it would cross an edge of one
            // of them, and that is found with the edge.
            Holds::Crossing => distance < 1e-10 && sides.iter().zip(at).all(|(side, at)| is_beside(side.2, at)),
        };
        pair.wait = (pair.a.count + pair.b.count) as u8;
        Ok(if told { None } else { Some(pair) })
    }

    fn look_into(&mut self, mut pair: Pair<'a>) -> Result<()> {
        if !pair.whole {
            if pair.wait == 0 || pair.holds != Holds::Unknown {
                match self.solve(pair)? {
                    Some(unsolved) => pair = unsolved,
                    None => return Ok(()),
                }
                if self.is_enough() || pair.least >= self.limit() {
                    return Ok(());
                }
            }
            // (Where two faces cross in a line that goes on for a while it is found beside this place too.)
            let faces = self.through.is_some() && pair.a.count + pair.b.count == 4;
            if pair.size < if faces { 0.5 * WELL_WITHIN } else { POINT } {
                return Ok(());
            }
        }
        // (A pair of two parts leads to their first pieces.)
        let wait = if pair.whole { TRY_NOW } else { pair.wait.saturating_sub(1) };
        // The flat pieces are far enough apart, only their bends are not: the one that is bent more is cut. Else the larger.
        let limit = self.limit();
        let off = pair.a.off + pair.b.off;
        // (Beside each other on two round walls the flat pieces lean and meet though the walls do not: then that and the size
        // take turns.)
        let lean = pair.flat < limit && off > 0.5 * limit && wait % 2 == 0;
        let (a, b) = (pair.a, pair.b);
        // (Where two may run along each other for long that is told by how little they turn: which to cut, and across what.)
        let turns = if self.through.is_some() { self.cut_for_the_turn(a, b) } else { None };
        let bent = lean || turns.is_some() || (pair.flat >= limit && pair.flat - off < limit);
        let rank = |n: &Node| match n.what {
            What::Piece(_) if bent => n.off,
            _ => n.reach,
        };
        let whole = |n: &Node| n.piece().is_none();
        let first = match (whole(a), whole(b)) {
            (true, false) if !bent || a.reach > 0.0 => true,
            (false, true) => false,
            _ => turns.map_or_else(|| rank(a) >= rank(b), |(first, _)| first),
        };
        let across = |n: &Node| turns.map_or_else(|| n.piece().map_or(0, |p| p.across(n, bent)), |(_, across)| across);
        if first {
            for a in self.a.below(a, across(a))? {
                self.consider(a, b, wait)?;
            }
        } else {
            for b in self.b.below(b, across(b))? {
                self.consider(a, b, wait)?;
            }
        }
        Ok(())
    }
}

/// Whether the two go through one another at a place where they meet.
pub(super) fn goes_through(sides: &Sides, place: &Move, at: [At; 2]) -> Result<bool> {
    let mut ways = Vec::with_capacity(4);
    for (k, ((part, sheet, _), at)) in sides.iter().zip(at).enumerate() {
        let jet = sheet.geometry.jet(at)?;
        // (On the outline: at a corner of a pocket the face goes on every way along its edges.)
        if !part.is_within(sheet, at)? {
            return Ok(false);
        }
        for i in 0..sheet.geometry.parameters() {
            let size = length(jet.d[i]);
            if size < 1e-12 {
                return Ok(false);
            }
            for off in [-WELL_WITHIN / size, WELL_WITHIN / size] {
                let mut beside = at;
                beside[i] += off;
                let [from, to] = sheet.range[i];
                if beside[i] < from || beside[i] > to || !part.is_within(sheet, beside)? {
                    return Ok(false);
                }
            }
            let way = times(jet.d[i], 1.0 / size);
            ways.push(if k == 0 { way } else { place.turned(way) });
        }
    }
    // An edge that goes through a face, or two faces that are not side by side.
    Ok(match (&ways[..], sides[0].0.parameters) {
        ([e, u, v], 1) | ([u, v, e], 2) => dot(*e, cross(*u, *v)).abs() > STEEP * length(cross(*u, *v)),
        ([u, v, w, x], _) => {
            let (n, m) = (cross(*u, *v), cross(*w, *x));
            length(cross(n, m)) > STEEP * length(n) * length(m)
        }
        _ => false,
    })
}

/// Whether `at` is in the piece or not far from it.
fn is_beside(piece: &Piece, at: At) -> bool {
    (0..2).all(|i| (at[i] - piece.middle[i]).abs() <= 2.0 * piece.half[i])
}

pub(super) fn at_of(piece: &Piece, s: &[f64]) -> At {
    let mut at = piece.middle;
    for (i, s) in s.iter().enumerate().take(2) {
        at[i] += s * piece.half[i];
    }
    at
}

/// The way from a point of one node to one of another: `between + sum of s_i axes_i`, give or take `off`.
pub(super) struct Gap {
    between: V,
    axes: [V; 6],
    count: usize,
    off: f64,
    /// The products of the axes with each other, and with `between`.
    products: [[f64; 6]; 6],
    towards: [f64; 6],
}

impl Gap {
    pub(super) fn new(a: &Node, b: &Node, place: &Move, between: V) -> Gap {
        let count = a.count + b.count;
        let mut axes = [[0.0; 3]; 6];
        axes[..a.count].copy_from_slice(&a.axes[..a.count]);
        for (to, axis) in axes[a.count..].iter_mut().zip(&b.axes[..b.count]) {
            *to = times(place.turned(*axis), -1.0);
        }
        Gap::along(between, axes, count, a.off + b.off)
    }

    /// The same between two parts of the nodes: those where `s_i` lies between these ends.
    fn within(&self, ends: &[[f64; 2]]) -> Gap {
        let (mut between, mut axes) = (self.between, self.axes);
        for (axis, [low, high]) in axes.iter_mut().zip(ends) {
            between = along(between, 0.5 * (low + high), *axis);
            *axis = times(*axis, 0.5 * (high - low));
        }
        Gap::along(between, axes, self.count, self.off)
    }

    fn along(between: V, axes: [V; 6], count: usize, off: f64) -> Gap {
        let mut products = [[0.0; 6]; 6];
        let mut towards = [0.0; 6];
        for i in 0..count {
            towards[i] = dot(between, axes[i]);
            for j in 0..=i {
                let p = dot(axes[i], axes[j]);
                (products[i][j], products[j][i]) = (p, p);
            }
        }
        Gap { between, axes, count, off, products, towards }
    }

    /// Whether the distance keeps falling along a parameter of `piece`, whose axes start at `from`, over all pairs of points
    /// that are no farther than `limit` apart: then the nearest place is not within the piece.
    fn falls_across(&self, from: usize, piece: &Piece, limit: f64) -> bool {
        let sum: f64 = (0..self.count).map(|i| self.products[i][i].sqrt()).sum();
        let far = (length(self.between) + sum + self.off).min(limit);
        // (A curve has no second parameter, and a corner none.)
        (0..2).filter(|&k| piece.half[k] > 0.0).any(|k| {
            let i = from + k;
            let spread: f64 = self.products[i][..self.count].iter().map(|p| p.abs()).sum();
            let room = spread + self.off * self.products[i][i].sqrt() + far * piece.bend.turn(k);
            self.towards[i].abs() > room * (1.0 + 1e-12) + 1e-300
        })
    }

    /// The sine of the angle between two faces, or an edge and a face, in the middle of two pieces, and how far that may turn
    /// within them. The axes of the second piece start at `split`.
    fn angle(&self, pieces: [&Piece; 2], split: usize) -> Option<(f64, [f64; 2])> {
        // The way of an edge or the normal of a face in the middle, and by how much it may turn from there.
        let way = |s: usize| {
            let turn = |k: usize| pieces[s].bend.turn(k);
            let u = self.axes[s * split];
            let (way, off) = match if s == 0 { split } else { self.count - split } {
                1 => (u, turn(0)),
                2 => {
                    let v = self.axes[s * split + 1];
                    (cross(u, v), turn(0) * length(v) + turn(1) * length(u) + turn(0) * turn(1))
                }
                _ => return None,
            };
            let size = length(way);
            (off < 0.5 * size).then(|| (times(way, 1.0 / size), (off / size).asin()))
        };
        let ((v, turn), (w, other)) = (way(0)?, way(1)?);
        let sine = match self.count {
            4 => length(cross(v, w)),
            3 => dot(v, w).abs(),
            _ => return None,
        };
        Some((sine.min(1.0).asin(), [turn, other]))
    }

    /// Whether the two run along each other in all of the two pieces: nowhere is the angle more than [`STEEP`].
    pub(super) fn runs_along(&self, pieces: [&Piece; 2], split: usize) -> bool {
        self.angle(pieces, split).is_some_and(|(angle, [turn, other])| angle + turn + other < STEEP)
    }

    /// What the two pieces hold of the places that are no farther than `limit` apart; the axes of the second start at
    /// `split`.
    fn holds(&self, pieces: [&Piece; 2], split: usize, place: &Move, limit: f64) -> Holds {
        let n = self.count;
        let side = |i: usize| if i < split { (0, i) } else { (1, i - split) };
        // How much the derivative along each axis changes, as a part of itself.
        let mut size = [0.0; 6];
        let mut turns = [0.0; 6];
        let mut sum = 0.0;
        for i in 0..n {
            let (s, k) = side(i);
            size[i] = self.products[i][i].sqrt();
            if size[i] <= 0.0 {
                return Holds::Unknown;
            }
            turns[i] = pieces[s].bend.turn(k) / size[i];
            sum += size[i];
        }
        if turns[..n].iter().any(|t| *t > 0.5) {
            return Holds::Unknown;
        }
        let shift = sum + self.off;
        let far = (length(self.between) + shift).min(limit);
        // The way in the frame of either piece, as it enters the second derivatives.
        let between = [self.between, times(place.turned_back(self.between), -1.0)];
        // The second derivatives of half the square of the distance, for axes of length 1, and how far they change. Where they
        // are positive throughout there is one place at most.
        let mut m = [[0.0; 7]; 6];
        let mut change: f64 = 0.0;
        for i in 0..n {
            let mut row = 0.0;
            for j in 0..n {
                m[i][j] = self.products[i][j] / (size[i] * size[j]);
                row += turns[i] + turns[j] + turns[i] * turns[j];
                let ((s, k), (t, l)) = (side(i), side(j));
                if s == t {
                    let Bend { most, change } = pieces[s].bend;
                    m[i][j] += dot(between[s], pieces[s].second[k + l]) / (size[i] * size[j]);
                    row += (shift * most[k + l] + far * change[k + l]) / (size[i] * size[j]);
                }
            }
            change = change.max(row);
        }
        for (i, row) in m.iter_mut().enumerate().take(n) {
            row[i] -= change;
        }
        if solve(m, n).is_some() {
            return Holds::One;
        }
        if n == 4 && split == 2 {
            // Where the way between them stands square on both faces they lie side by side.
            let normal = |i: usize| {
                let [a, b] = [i, i + 1].map(|k| times(self.axes[k], 1.0 / size[k]));
                let n = cross(a, b);
                (n, length(n), turns[i] + turns[i + 1])
            };
            let ((p, a, x), (q, b, y)) = (normal(0), normal(2));
            if a > 0.0 && b > 0.0 && length(cross(p, q)) / (a * b) > 2.0 * (x / a + y / b) {
                return Holds::Crossing;
            }
        }
        Holds::Unknown
    }

    /// The least distance, that of the flat pieces, and where on the axes that is. (It is not sought to the end once it is
    /// known not to be below `limit`.)
    pub(super) fn measured(&self, limit: f64) -> (f64, f64, [f64; 6]) {
        let n = self.count;
        let mut s = [0.0; 6];
        let mut least: f64 = 0.0;
        let mut flat = f64::INFINITY;
        for round in 0..30 {
            // Step by step along the axes, and then at once along all that are not at their ends: axes that lie nearly along
            // one line need many small steps.
            let mut moved = if round > 0 { self.all_at_once(&mut s) } else { 0.0 };
            for i in 0..n {
                let own = self.products[i][i];
                if own <= 0.0 {
                    continue;
                }
                let others: f64 = (0..n).filter(|&j| j != i).map(|j| self.products[i][j] * s[j]).sum();
                let to = (-(self.towards[i] + others) / own).clamp(-1.0, 1.0);
                moved = moved.max((to - s[i]).abs());
                s[i] = to;
            }
            let way = (0..n).fold(self.between, |w, i| along(w, s[i], self.axes[i]));
            flat = length(way);
            if flat <= self.off || flat < 1e-300 {
                break;
            }
            // Seen along the way between the two points nothing comes nearer than this.
            let near = dot(way, self.between) - (0..n).map(|i| dot(way, self.axes[i]).abs()).sum::<f64>();
            least = least.max(near / flat - self.off - ROUNDING);
            if least >= limit || moved < 1e-6 || (round > 1 && least >= 0.999 * (flat - self.off)) {
                break;
            }
        }
        (least, flat, s)
    }

    /// Moves `s` to where the way is shortest over all axes that may still move, or towards there until one ends. How far.
    fn all_at_once(&self, s: &mut [f64; 6]) -> f64 {
        let n = self.count;
        let mut free = [0; 6];
        let mut count = 0;
        let mut slope = [0.0; 6];
        for i in 0..n {
            if self.products[i][i] <= 0.0 {
                continue;
            }
            slope[i] = self.towards[i] + (0..n).map(|j| self.products[i][j] * s[j]).sum::<f64>();
            if !(s[i] >= 1.0 && slope[i] <= 0.0 || s[i] <= -1.0 && slope[i] >= 0.0) {
                free[count] = i;
                count += 1;
            }
        }
        let size = |i: usize| self.products[i][i].sqrt();
        let mut m = [[0.0; 7]; 6];
        for (r, &i) in free[..count].iter().enumerate() {
            for (c, &j) in free[..count].iter().enumerate() {
                m[r][c] = self.products[i][j] / (size(i) * size(j));
            }
            m[r][r] += 1e-9;
            m[r][6] = -slope[i] / size(i);
        }
        let Some(step) = solve(m, count) else { return 0.0 };
        let step = |r: usize| step[r] / size(free[r]);
        // Up to the first end.
        let mut part: f64 = 1.0;
        for (r, &i) in free[..count].iter().enumerate() {
            let to = s[i] + step(r);
            if to.abs() > 1.0 {
                part = part.min((to.signum() - s[i]) / step(r)).max(0.0);
            }
        }
        let mut moved: f64 = 0.0;
        for (r, &i) in free[..count].iter().enumerate() {
            let to = (s[i] + part * step(r)).clamp(-1.0, 1.0);
            moved = moved.max((to - s[i]).abs());
            s[i] = to;
        }
        moved
    }

    /// Where the way stands square on every axis. Nothing where that is no one place.
    fn square(&self) -> Option<[f64; 6]> {
        let n = self.count;
        let mut m = [[0.0; 7]; 6];
        for i in 0..n {
            let size = self.products[i][i].sqrt();
            if size <= 0.0 {
                return None;
            }
            for j in 0..n {
                m[i][j] = self.products[i][j] / size / self.products[j][j].sqrt();
            }
            m[i][6] = -self.towards[i] / size;
        }
        let x = solve(m, n)?;
        let mut s = [0.0; 6];
        for i in 0..n {
            s[i] = x[i] / self.products[i][i].sqrt();
        }
        Some(s)
    }
}

/// `m x = m[..][6]` for a symmetric `m` of `n` rows that are about as large as each other, if it is positive for certain.
fn solve(mut m: [[f64; 7]; 6], n: usize) -> Option<[f64; 6]> {
    for k in 0..n {
        let pivot = m[k][k];
        if !(pivot > 1e-14) {
            return None;
        }
        for i in k + 1..n {
            let f = m[i][k] / pivot;
            for j in k..n {
                m[i][j] -= f * m[k][j];
            }
            m[i][6] -= f * m[k][6];
        }
    }
    let mut x = [0.0; 6];
    for i in (0..n).rev() {
        x[i] = (m[i][6] - (i + 1..n).map(|j| m[i][j] * x[j]).sum::<f64>()) / m[i][i];
    }
    Some(x)
}

/// From the parameters `at` downhill to where the two sheets are nearest within their ranges.
pub(super) fn descend(sides: &Sides, place: &Move, at: [At; 2]) -> Result<([At; 2], [V; 2])> {
    let geometry = [&sides[0].1.geometry, &sides[1].1.geometry];
    let ranges: [Range; 2] = [sides[0].1.range, sides[1].1.range];
    let count = [geometry[0].parameters(), geometry[1].parameters()];
    let n = count[0] + count[1];
    // Parameter `i` of both, one after the other.
    let of = |i: usize| if i < count[0] { (0, i) } else { (1, i - count[0]) };
    let bound = |i: usize, x: f64| {
        let (side, k) = of(i);
        x.clamp(ranges[side][k][0], ranges[side][k][1].max(ranges[side][k][0]))
    };
    let look = |x: &[f64; 4]| -> Result<[Jet; 2]> {
        let mut at = [[0.0; 2]; 2];
        for i in 0..n {
            let (side, k) = of(i);
            at[side][k] = x[i];
        }
        let mut b = geometry[1].jet(at[1])?;
        b.p = place.point(b.p);
        b.d = b.d.map(|d| place.turned(d));
        b.dd = b.dd.map(|d| place.turned(d));
        Ok([geometry[0].jet(at[0])?, b])
    };
    let mut x = [0.0; 4];
    for (i, x) in x.iter_mut().enumerate().take(n) {
        let (side, k) = of(i);
        *x = bound(i, at[side][k]);
    }
    let mut jets = look(&x)?;
    let mut damping = 0.0;
    for _ in 0..60 {
        let way = sub(jets[0].p, jets[1].p);
        let value = dot(way, way);
        let derivative = |i: usize| {
            let (side, k) = of(i);
            times(jets[side].d[k], if side == 0 { 1.0 } else { -1.0 })
        };
        let mut slope = [0.0; 4];
        let mut size = [0.0; 4];
        let mut free = [0; 4];
        let mut m = 0;
        for i in 0..n {
            slope[i] = dot(way, derivative(i));
            size[i] = length(derivative(i));
            let stuck = (slope[i] > 0.0 && bound(i, x[i] - 1.0) == x[i]) || (slope[i] < 0.0 && bound(i, x[i] + 1.0) == x[i]);
            if size[i] > 1e-12 && !stuck {
                free[m] = i;
                m += 1;
            }
        }
        // The way stands square on both: how far it leans enters the distance by the square only.
        let steep = free[..m].iter().map(|&i| slope[i].abs() / size[i]).fold(0.0, f64::max);
        if m == 0 || steep <= 1e-8 * value.sqrt() || value < 1e-26 {
            break;
        }
        let mut matrix = [[0.0; 7]; 6];
        for (r, &i) in free[..m].iter().enumerate() {
            for (c, &j) in free[..m].iter().enumerate() {
                let mut h = dot(derivative(i), derivative(j));
                let ((s, k), (t, l)) = (of(i), of(j));
                if s == t {
                    h += dot(way, jets[s].dd[k + l]) * if s == 0 { 1.0 } else { -1.0 };
                }
                matrix[r][c] = h / (size[i] * size[j]);
            }
            matrix[r][6] = -slope[i] / size[i];
        }
        let mut better = false;
        for _ in 0..24 {
            let mut damped = matrix;
            for (r, row) in damped.iter_mut().enumerate().take(m) {
                row[r] += damping;
            }
            if let Some(step) = solve(damped, m) {
                let mut to = x;
                for (r, &i) in free[..m].iter().enumerate() {
                    to[i] = bound(i, x[i] + step[r] / size[i]);
                }
                let there = look(&to)?;
                let w = sub(there[0].p, there[1].p);
                if dot(w, w) < value {
                    better = value - dot(w, w) > 1e-15 * value;
                    (x, jets) = (to, there);
                    damping = if damping < 1e-6 { 0.0 } else { damping * 0.1 };
                    break;
                }
            }
            damping = (damping * 4.0).max(1e-3);
            if damping > 1e12 {
                break;
            }
        }
        if !better {
            break;
        }
    }
    let mut at = [[0.0; 2]; 2];
    for i in 0..n {
        let (side, k) = of(i);
        at[side][k] = x[i];
    }
    Ok((at, [jets[0].p, jets[1].p]))
}
