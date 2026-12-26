//! Where one face goes through itself.
//!
//! The kernel's check of a body looks for faces that cross each other. The wall of a smooth loft or of a sweep around a tight
//! bend may fold and go through itself within one face: it is closed and valid, and its volume is counted with signs.

use std::collections::VecDeque;

use occt_classify::pieces::vec3::{cross, length, sub, times, Move, V};
use occt_classify::pieces::{Geometry, Node, Part, Piece, Sheet};
use occt_geom::{GeomAdaptorSurface, SurfaceType};
use occt_gp::{Pnt, Trsf};
use occt_topo::Face;

use super::search::{at_of, descend, goes_through, Gap, Place, Sides, CROSS, WELL_WITHIN};
use crate::Result;

/// So many pairs of pieces are looked at, in all the faces of one call together: about 0.1 s of computing at most.
const MOST: usize = 30_000;

/// A look at a spline surface counts for so many: its points take longer to compute.
const SPLINE: usize = 3;

/// So many looks in one face before the next one has its turn.
const TURN: usize = 500;

/// A place where one of `faces` goes through itself, well within it and by more than about 0.001 mm. That there is none is
/// not certain: the search ends after so many looks.
pub fn crossing_itself(faces: &[Face]) -> Result<Option<Place>> {
    let mut parts = Vec::new();
    for face in faces {
        let part = Part::of_face(face)?;
        // (None with a formula does.)
        if part.carrier.is_none() {
            parts.push(part);
        }
    }
    // Turn by turn, so that a face that is hard to tell does not take the looks of the others.
    let mut turns: VecDeque<(&Part, Option<Walk>)> = parts.iter().map(|part| (part, None)).collect();
    let mut looks = 0;
    while looks < MOST {
        let Some((part, walk)) = turns.pop_front() else { break };
        let mut walk = match walk {
            Some(walk) => walk,
            None => Walk::new(part)?,
        };
        match walk.go(TURN.min(MOST - looks), &mut looks)? {
            Told::At(place) => return Ok(Some(place)),
            Told::Nowhere => {}
            Told::NotYet => turns.push_back((part, Some(walk))),
        }
    }
    Ok(None)
}

/// What is known of a face so far.
enum Told {
    At(Place),
    Nowhere,
    NotYet,
}

/// The way through one face: what is still to be looked at.
struct Walk<'a> {
    part: &'a Part,
    /// What a look counts for.
    cost: usize,
    place: Move,
    sheets: &'a [Sheet],
    closed: Vec<[bool; 2]>,
    /// From the tree of groups down to the pairs of pieces.
    groups: VecDeque<(&'a Node, &'a Node)>,
    pairs: VecDeque<(&'a Node, &'a Node, u8)>,
}

impl<'a> Walk<'a> {
    fn new(part: &'a Part) -> Result<Walk<'a>> {
        let sheets = part.sheets(0)?;
        let closed = sheets.iter().map(closed).collect::<Result<Vec<_>>>()?;
        let mut cost = 1;
        if let Some(Geometry::Surface(surface)) = sheets.first().map(|sheet| &sheet.geometry) {
            let kind = GeomAdaptorSurface::new(surface)?.get_type();
            if matches!(kind, SurfaceType::BSplineSurface | SurfaceType::BezierSurface | SurfaceType::OffsetSurface) {
                cost = SPLINE;
            }
        }
        let top = part.pieces(0)?;
        let mut groups = VecDeque::new();
        for (k, a) in top.iter().enumerate() {
            groups.extend(top[k..].iter().map(|b| (a, b)));
        }
        Ok(Walk { part, cost, place: Move::new(&Trsf::default()), sheets, closed, groups, pairs: VecDeque::new() })
    }

    /// Takes looks that count for about `most` and adds that to `looks`.
    fn go(&mut self, most: usize, looks: &mut usize) -> Result<Told> {
        let Walk { part, cost, place, sheets, closed, groups, pairs } = self;
        let (part, cost): (&'a Part, usize) = (part, *cost);
        let end = *looks + most;
        // (Groups that are apart are left at once.)
        while *looks < end {
            let Some((a, b)) = groups.pop_front() else { break };
            let group = |node: &Node| node.piece().is_none();
            // (A piece of less than two parameters is a kink within the face.)
            if !group(a) && a.count != 2 || !group(b) && b.count != 2 {
                continue;
            }
            if !group(a) && !group(b) {
                pairs.push_back((a, b, 0));
                continue;
            }
            *looks += cost;
            if std::ptr::eq(a, b) {
                let below = part.below(a, 0)?;
                for (k, x) in below.iter().enumerate() {
                    groups.extend(below[k..].iter().map(|y| (x, y)));
                }
            } else if Gap::new(a, b, place, sub(a.centre, b.centre)).measured(CROSS).0 < CROSS {
                if group(a) && (!group(b) || a.reach >= b.reach) {
                    groups.extend(part.below(a, 0)?.iter().map(|x| (x, b)));
                } else {
                    groups.extend(part.below(b, 0)?.iter().map(|y| (a, y)));
                }
            }
        }
        while *looks < end && groups.is_empty() {
            let Some((a, b, wait)) = pairs.pop_front() else { return Ok(Told::Nowhere) };
            *looks += cost;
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
            let gap = Gap::new(a, b, place, sub(a.centre, b.centre));
            let (least, _, at) = gap.measured(CROSS);
            if least >= CROSS || a.reach + b.reach < WELL_WITHIN || gap.runs_along([p, q], a.count) {
                continue;
            }
            let beside = p.sheet == q.sheet && side_by_side(p, q, &sheets[p.sheet], closed[p.sheet]);
            if beside && stays_open(a, b, p, q) {
                continue;
            }
            if wait == 0 {
                let sides: Sides = [(part, &sheets[p.sheet], p), (part, &sheets[q.sheet], q)];
                let from = [at_of(p, &at[..a.count]), at_of(q, &at[a.count..])];
                let (at, points) = descend(&sides, place, from)?;
                let distance = length(sub(points[0], points[1]));
                if distance < CROSS && goes_through(&sides, place, at)? && part.has(sides[0].1, at[0])? && part.has(sides[1].1, at[1])? {
                    let points = points.map(|[x, y, z]| Pnt::new(x, y, z));
                    return Ok(Told::At(Place { distance, points, parts: [0, 0], parameters: at }));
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
        Ok(if groups.is_empty() && pairs.is_empty() { Told::Nowhere } else { Told::NotYet })
    }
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
