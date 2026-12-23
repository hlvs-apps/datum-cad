//! Where the balloons of an exploded sheet go: near their parts, on a grid whose places are clear
//! of each other, of the parts and of the part list, so that the lines to the parts are short and
//! cross as little as can be. Everything is searched in a fixed order: the same picture gives the
//! same places.

use super::plane::{along, cross, distance, length, Line, Outline, Point, Rect};

/// Between a balloon and whatever is beside it, mm.
pub(super) const CLEAR: f64 = 2.5;

/// So many places are weighed for each balloon.
const OPTIONS: usize = 40;

/// No more points of a part are tried as the end of its line.
const ENDS: usize = 200;

/// What a balloon costs besides the length of its line, all in mm of line.
const OVER_A_PART: f64 = 8.0;
const OVER_A_WAY: f64 = 2.0;
/// Its line ends where another part is behind or in front of its own.
const DOUBTFUL_END: f64 = 12.0;
const CROSSED_LINES: f64 = 100.0;
const THROUGH_A_BALLOON: f64 = 100.0;

/// What is on the sheet already, mm, y down.
pub(super) struct Field<'a> {
    /// The balloons stay in it.
    pub area: Rect,
    pub list: Rect,
    /// Of every body.
    pub outlines: &'a [Outline],
    /// The ways of the parts to their seats.
    pub ways: &'a [Line],
    /// Of a balloon.
    pub radius: f64,
    /// One with no place left near its part may have any other.
    pub anywhere: bool,
}

/// The lines one balloon may lead to, those of each body with the number of the body.
pub(super) type Leads = Vec<(usize, Vec<Line>)>;

/// A balloon at `at`; its line ends at `end`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Balloon {
    pub at: Point,
    pub end: Point,
}

impl Balloon {
    fn line(&self) -> Line {
        [self.at, self.end]
    }
}

/// A place for one balloon and what it costs.
struct Choice {
    place: usize,
    balloon: Balloon,
    cost: f64,
}

/// A place for each of `leads`. `rings`: how many balloons deep they may stand around the parts.
/// `None`: there are too few places.
pub(super) fn place(field: &Field<'_>, leads: &[Leads], rings: usize) -> Option<Vec<Balloon>> {
    let places = places(field, rings);
    let none = vec![false; places.len()];
    let near = |l: &Leads| options(field, &places, &none, l);
    let mut options_of: Vec<Vec<Choice>> = leads.iter().map(near).collect();
    let mut taken = none.clone();
    let mut chosen: Vec<usize> = Vec::with_capacity(leads.len());
    for (own, leads) in options_of.iter_mut().zip(leads) {
        let free = |all: &[Choice]| all.iter().position(|o| !taken[o.place]);
        if field.anywhere && free(own).is_none() {
            own.extend(options(field, &places, &taken, leads));
        }
        let free = free(own)?;
        taken[own[free].place] = true;
        chosen.push(free);
    }
    let options = options_of;
    improve(field, &options, &mut chosen);
    let at = |(options, c): (&Vec<Choice>, usize)| options[c].balloon;
    Some(options.iter().zip(chosen).map(at).collect())
}

/// The free places of the grid.
fn places(field: &Field<'_>, rings: usize) -> Vec<Point> {
    let step = 2.0 * field.radius + CLEAR;
    let near = field.radius + CLEAR;
    // The outermost places are as far from a part as they have to be, to the last digit or not.
    let ring = near - 1e-6..=near + rings as f64 * step;
    let area = field.area.grown(-near);
    let list = field.list.grown(near);
    // From one edge to the other, at least a step apart.
    let ticks = |from: f64, room: f64| {
        let count = (room / step).floor().max(0.0);
        let step = if count > 0.0 { room / count } else { 0.0 };
        (0..=count as usize).map(move |i| from + i as f64 * step)
    };
    let free = |p: &Point| {
        let far = field.outlines.iter().map(|o| o.distance(*p));
        let way = |w: &Line| distance(*p, *w) < near;
        ring.contains(&far.fold(f64::INFINITY, f64::min))
            && !list.contains(*p)
            && !field.ways.iter().any(way)
    };
    ticks(area.y, area.h)
        .flat_map(|y| ticks(area.x, area.w).map(move |x| (x, y)))
        .filter(free)
        .collect()
}

/// The best places for one balloon that are not `taken`, the best first.
fn options(field: &Field<'_>, places: &[Point], taken: &[bool], leads: &Leads) -> Vec<Choice> {
    struct End {
        at: Point,
        own: usize,
        /// The other bodies there.
        others: Vec<usize>,
    }
    let ends: Vec<(usize, Point)> = (leads.iter())
        .flat_map(|(body, lines)| spread_out(lines).into_iter().map(|p| (*body, p)))
        .collect();
    let every = ends.len().div_ceil(ENDS).max(1);
    let ends: Vec<End> = (ends.into_iter().step_by(every))
        .map(|(own, at)| End {
            at,
            own,
            others: (0..field.outlines.len())
                .filter(|o| *o != own && field.outlines[*o].distance(at) == 0.0)
                .collect(),
        })
        .collect();
    let doubt = |e: &End| {
        if e.others.is_empty() {
            0.0
        } else {
            DOUBTFUL_END
        }
    };
    let mut near: Vec<(f64, usize, &End)> = (places.iter().enumerate())
        .filter(|(i, _)| !taken[*i])
        .filter_map(|(i, p)| {
            let far = |e: &End| length([*p, e.at]) + doubt(e);
            let of = ends.iter().map(|e| (far(e), i, e));
            of.min_by(|a, b| a.0.total_cmp(&b.0))
        })
        .collect();
    near.sort_by(|a, b| a.0.total_cmp(&b.0));
    near.truncate(3 * OPTIONS);
    let mut out: Vec<Choice> = (near.into_iter())
        .map(|(cost, place, end)| {
            let balloon = Balloon {
                at: places[place],
                end: end.at,
            };
            let line = balloon.line();
            let known = |o: usize| o == end.own || end.others.contains(&o);
            let over = (field.outlines.iter().enumerate())
                .filter(|(i, o)| !known(*i) && o.meets(line))
                .count();
            let ways = field.ways.iter().filter(|w| cross(**w, line)).count();
            Choice {
                place,
                balloon,
                cost: cost + OVER_A_PART * over as f64 + OVER_A_WAY * ways as f64,
            }
        })
        .collect();
    out.sort_by(|a, b| a.cost.total_cmp(&b.cost));
    out.truncate(OPTIONS);
    out
}

/// Points along the lines, not at their ends, where two of them meet, and never two close together.
fn spread_out(lines: &[Line]) -> Vec<Point> {
    const APART: f64 = 2.0;
    let mut cells = std::collections::BTreeSet::new();
    let mut out = Vec::new();
    for line in lines {
        let count = (length(*line) / (2.0 * APART)).ceil().clamp(1.0, 50.0) as u32;
        for i in 0..count {
            let p = along(*line, (f64::from(i) + 0.5) / f64::from(count));
            let cell = |v: f64| (v / APART).floor() as i64;
            if cells.insert((cell(p.0), cell(p.1))) {
                out.push(p);
            }
        }
    }
    out
}

/// Move a balloon to a better place, together with the one that stands there, until that helps no
/// more.
fn improve(field: &Field<'_>, options: &[Vec<Choice>], chosen: &mut [usize]) {
    let pair = |a: &Balloon, b: &Balloon| {
        let through = |a: &Balloon, b: &Balloon| distance(a.at, b.line()) < field.radius + 0.5;
        let crossed = f64::from(u8::from(cross(a.line(), b.line())));
        let hit = f64::from(u8::from(through(a, b)) + u8::from(through(b, a)));
        CROSSED_LINES * crossed + THROUGH_A_BALLOON * hit
    };
    // What balloon `i` costs with this choice, seen together with all but `but`.
    let cost = |chosen: &[usize], i: usize, c: usize, but: usize| {
        let own = &options[i][c];
        let others = (0..chosen.len()).filter(|j| *j != i && *j != but);
        let pairs = others.map(|j| pair(&own.balloon, &options[j][chosen[j]].balloon));
        own.cost + pairs.sum::<f64>()
    };
    const ENOUGH: f64 = 1e-6;
    for _ in 0..50 {
        let mut better = false;
        for i in 0..options.len() {
            let place = |k: usize, c: usize| options[k][c].place;
            let holder = |chosen: &[usize], place_: usize| {
                (0..chosen.len()).find(|k| place(*k, chosen[*k]) == place_)
            };
            let now = cost(chosen, i, chosen[i], i);
            // What the best choices for it, and for who has to go for that, gain.
            let mut most = ENOUGH;
            let mut best: Vec<(usize, usize)> = Vec::new();
            let mut offer = |gain: f64, moves: &[(usize, usize)]| {
                if gain > most {
                    most = gain;
                    best = moves.to_vec();
                }
            };
            for c in 0..options[i].len() {
                let wanted = place(i, c);
                match holder(chosen, wanted) {
                    None => offer(now - cost(chosen, i, c, i), &[(i, c)]),
                    Some(k) if k == i => {}
                    // Only who is in trouble sends another one away.
                    Some(_) if now < options[i][chosen[i]].cost + CROSSED_LINES => {}
                    Some(k) => {
                        let both = |a: usize, b: usize| {
                            let together = pair(&options[i][a].balloon, &options[k][b].balloon);
                            cost(chosen, i, a, k) + cost(chosen, k, b, i) + together
                        };
                        let before = both(chosen[i], chosen[k]);
                        for b in 0..options[k].len() {
                            let to = place(k, b);
                            let free = holder(chosen, to).is_none_or(|h| h == i);
                            if to != wanted && free {
                                offer(before - both(c, b), &[(i, c), (k, b)]);
                            }
                        }
                    }
                }
            }
            better |= !best.is_empty();
            for (k, c) in best {
                chosen[k] = c;
            }
        }
        if !better {
            break;
        }
    }
}
