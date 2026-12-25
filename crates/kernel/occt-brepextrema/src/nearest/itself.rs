//! Where one face goes through itself.
//!
//! The kernel's check of a body looks for faces that cross each other. The wall of a smooth loft or of a sweep around a tight
//! bend may fold and go through itself within one face: it is closed and valid, and its volume is counted with signs.

use std::collections::VecDeque;

use occt_classify::pieces::vec3::{cross, length, sub, times, Move, V};
use occt_classify::pieces::{Node, Part, Piece, Sheet};
use occt_gp::{Pnt, Trsf};
use occt_topo::Face;

use super::search::{at_of, descend, goes_through, Crossing, Gap, Place, Sides, CROSS, WELL_WITHIN};
use crate::Result;

/// So many pairs of pieces are looked at.
const MOST: usize = 50_000;

/// Whether `face` goes through itself, and where: at a place well within it, by more than about 0.001 mm.
pub fn crossing_itself(face: &Face) -> Result<Crossing> {
    let part = Part::of_face(face)?;
    // (None with a formula does.)
    if part.carrier.is_some() {
        return Ok(Crossing::Nowhere);
    }
    let place = Move::new(&Trsf::default());
    let sheets = part.sheets(0)?;
    let closed = sheets.iter().map(closed).collect::<Result<Vec<_>>>()?;
    let mut pairs: VecDeque<(&Node, &Node, u8)> = VecDeque::new();
    let mut pieces = Vec::new();
    let mut nodes: Vec<&Node> = part.pieces(0)?.iter().collect();
    while let Some(node) = nodes.pop() {
        match node.piece() {
            Some(_) if node.count == 2 => pieces.push(node),
            // (A kink within the face.)
            Some(_) => {}
            None => nodes.extend(part.below(node, 0)?),
        }
    }
    for (k, a) in pieces.iter().enumerate() {
        pairs.extend(pieces[k..].iter().map(|b| (*a, *b, 0)));
    }
    let mut looks = 0;
    while let Some((a, b, wait)) = pairs.pop_front() {
        looks += 1;
        if looks > MOST {
            return Ok(Crossing::Unknown);
        }
        let (Some(p), Some(q)) = (a.piece(), b.piece()) else { continue };
        if std::ptr::eq(a, b) {
            if stays_open(a, a, p, p) {
                continue;
            }
            let across = p.across_the_turn(a);
            let halves = part.below(a, across)?;
            for (k, x) in halves.iter().enumerate() {
                pairs.extend(halves[k..].iter().map(|y| (x, y, 0)));
            }
            continue;
        }
        let gap = Gap::new(a, b, &place, sub(a.centre, b.centre));
        let (least, _, at) = gap.measured(CROSS);
        if least >= CROSS || a.reach + b.reach < WELL_WITHIN || gap.runs_along([p, q], a.count) {
            continue;
        }
        let beside = p.sheet == q.sheet && side_by_side(p, q, &sheets[p.sheet], closed[p.sheet]);
        if beside && stays_open(a, b, p, q) {
            continue;
        }
        if wait == 0 {
            let sides: Sides = [(&part, &sheets[p.sheet], p), (&part, &sheets[q.sheet], q)];
            let from = [at_of(p, &at[..a.count]), at_of(q, &at[a.count..])];
            let (at, points) = descend(&sides, &place, from)?;
            let distance = length(sub(points[0], points[1]));
            if distance < CROSS && goes_through(&sides, &place, at)? && part.has(sides[0].1, at[0])? && part.has(sides[1].1, at[1])? {
                return Ok(Crossing::At(Place {
                    distance,
                    points: points.map(|[x, y, z]| Pnt::new(x, y, z)),
                    parts: [0, 0],
                    parameters: at,
                }));
            }
        }
        let wait = if wait == 0 { 3 } else { wait - 1 };
        // Side by side it is the turn that has to become small, else the size.
        let first = if beside { turn(a, p) >= turn(b, q) } else { a.reach >= b.reach };
        let (cut, piece) = if first { (a, p) } else { (b, q) };
        let across = if beside { piece.across_the_turn(cut) } else { piece.across(cut, false) };
        for half in part.below(cut, across)? {
            pairs.push_back(if first { (half, b, wait) } else { (a, half, wait) });
        }
    }
    Ok(Crossing::Nowhere)
}

/// In which parameters the end of a sheet is its beginning.
fn closed(sheet: &Sheet) -> Result<[bool; 2]> {
    let mut closed = [false; 2];
    if sheet.geometry.parameters() == 2 {
        for k in 0..2 {
            let [low, high] = sheet.range[1 - k];
            closed[k] = true;
            for part in [0.0, 0.3, 0.6, 1.0] {
                let ends = sheet.range[k].map(|x| {
                    let mut at = [x; 2];
                    at[1 - k] = low + part * (high - low);
                    sheet.geometry.jet(at).map(|jet| jet.p)
                });
                let [from, to] = ends;
                closed[k] &= length(sub(from?, to?)) < 1e-7;
            }
        }
    }
    Ok(closed)
}

/// Whether two pieces of a sheet touch each other in its parameters.
fn side_by_side(p: &Piece, q: &Piece, sheet: &Sheet, closed: [bool; 2]) -> bool {
    (0..2).all(|k| {
        let [from, to] = sheet.range[k];
        let apart = (p.middle[k] - q.middle[k]).abs();
        let touch = (p.half[k] + q.half[k]) * (1.0 + 1e-9);
        apart <= touch || closed[k] && (to - from) - apart <= touch
    })
}

/// How far the ways along the parameters turn within a piece, each as a part of itself.
fn turns(node: &Node, piece: &Piece) -> [f64; 2] {
    [0, 1].map(|k| piece.bend.turn(k) / length(node.axes[k]).max(1e-300))
}
fn turn(node: &Node, piece: &Piece) -> f64 {
    let [u, v] = turns(node, piece);
    u + v
}
/// Whether the ways along the parameters turn so little in two pieces that touch each other (or in one) that they lead from
/// no point of the two back to the same place.
///
/// From one point to another there is a way within both pieces on which each parameter only grows or only falls. If the
/// derivatives were the same everywhere the points would be `x u + y v` apart, and that is at least the sine of the angle
/// between `u` and `v` times the longer of the two. The derivatives differ from `u` and `v` by the turns.
fn stays_open(a: &Node, b: &Node, p: &Piece, q: &Piece) -> bool {
    let mut ways: [V; 2] = [[0.0; 3]; 2];
    let mut turns = 0.0;
    for k in 0..2 {
        let (d, e) = (times(a.axes[k], 1.0 / p.half[k]), times(b.axes[k], 1.0 / q.half[k]));
        ways[k] = times([0, 1, 2].map(|i| d[i] + e[i]), 0.5);
        let off = 0.5 * length(sub(d, e)) + f64::max(p.bend.turn(k) / p.half[k], q.bend.turn(k) / q.half[k]);
        turns += off / length(ways[k]).max(1e-300);
    }
    let [u, v] = ways;
    turns < length(cross(u, v)) / (length(u) * length(v)).max(1e-300)
}
