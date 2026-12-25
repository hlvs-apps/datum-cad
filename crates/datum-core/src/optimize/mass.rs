//! The value of the range at which a design is the lightest, or the heaviest.
//!
//! What the design weighs need not rise or fall with the parameter all the way. So it is weighed at
//! every feasible one of the evenly spaced values and at both ends of the feasible range, and then
//! closer and closer beside the best of these. A valley that lies between two of the values, neither of
//! them the best one, or close to an end that is, is not seen: the outcome says how many there were
//! ([`Searched`]).

use std::collections::BTreeMap;

use super::{
    also, far_ones_first, feasibility, is_open, mass_at, optimum, refine_lower_boundary,
    refine_upper_boundary, unknown_beside, Asked, Direction, Feasibility, Figure, NoFeasibleReason,
    NoVolume, OpenValue, OptimizeConfig, OptimizeOutcome, OptimumPoint, Score, Searched,
    DEFAULT_TOLERANCE, MAX_BISECTION_STEPS,
};
use crate::discharge::is_alike;
use crate::geom::GeometryBackend;
use crate::material::Material;

/// What the design weighs at the values (their bits) where it was weighed. It is built for that, so each
/// value is weighed once.
pub(super) type Masses = BTreeMap<u64, Result<Score, NoVolume>>;

/// How far from the best value towards the next one the next value to weigh lies: with a third of the
/// way (the golden section) each step narrows the place where the best one can be by as much.
const GOLDEN: f64 = 0.381_966_011_250_105;

/// How far from an end of the range that is the best value the one beside it is weighed, in parts of the
/// way to the next one. If it is no better there, the end is the answer.
const BESIDE_AN_END: f64 = 1.0 / 16.0;

/// The part of the mass by which a value beside the best one may be better without being asked for. Two
/// solids that enter each other by less than a micrometre share something between nothing and that, so
/// where the best value is the one at which they just touch, no closer answer can be proven.
const NO_MATTER: f64 = 1e-4;

/// A value and what the design weighs there, turned around for the heaviest: less is better.
#[derive(Clone, Copy, Debug)]
struct Point {
    at: f64,
    mass: Figure,
}

impl Point {
    /// Whether it is the better one, or as good, wherever between their bounds the two masses lie.
    fn beats(&self, other: &Point) -> bool {
        self.mass.high <= other.mass.low || self.mass.is_like(other.mass)
    }

    /// Whether `other` can be the better one by so little that it does not matter which of them is told
    /// ([`NO_MATTER`]).
    fn nearly_beats(&self, other: &Point) -> bool {
        self.mass.high - other.mass.low <= NO_MATTER * self.mass.high.abs()
    }

    /// Whether neither of the two bounds speaks for `other`. What nobody knows of a mass is mostly the same
    /// at two values that are near each other, so this is enough between an end of the range, which was
    /// held against the other end by [`Self::beats`], and what lies between them.
    fn holds_against(&self, other: &Point) -> bool {
        let no_more = |a: f64, b: f64| a <= b || is_alike(a, b);
        no_more(self.mass.low, other.mass.low) && no_more(self.mass.high, other.mass.high)
    }
}

/// Why there is no best value.
#[derive(Debug, PartialEq)]
enum Open {
    /// Which of these two values is the better one is not known.
    Between(f64, f64),
    /// What the design weighs at this one is not known.
    NoMass(f64, NoVolume),
}

/// Which of the `points`, at least one and in the order of their values, is the best. An end of the range
/// if it is as good as any, and the lower one of two that are as good.
fn best_of(points: &[Point]) -> Result<usize, Open> {
    let last = points.len() - 1;
    let (low, high) = (&points[0], &points[last]);
    let end = if last == 0 || low.mass.high <= high.mass.low {
        Some(0)
    } else if high.mass.high < low.mass.low {
        Some(last)
    } else {
        low.beats(high).then_some(0)
    };
    if let Some(end) = end {
        if points.iter().all(|p| points[end].holds_against(p)) {
            return Ok(end);
        }
    }
    let mut best = 0;
    for (i, p) in points.iter().enumerate() {
        if p.mass.high < points[best].mass.high {
            best = i;
        }
    }
    let best_one = &points[best];
    let others = points.iter().enumerate().filter(|(i, _)| *i != best);
    let others: Vec<&Point> = others.map(|(_, p)| p).collect();
    // (Told is one that a bound speaks for, if there is any.)
    let open = others.iter().find(|p| !best_one.holds_against(p));
    match open.or(others.iter().find(|p| !best_one.beats(p))) {
        Some(p) => Err(Open::Between(best_one.at.min(p.at), best_one.at.max(p.at))),
        None => Ok(best),
    }
}

/// Look closer beside the `best` one of the `points`, up to those next to it. `weigh` says what the design
/// weighs at a value, or `None` where that is not feasible. The best value, and at how many it was
/// weighed for that.
fn closer(
    points: &[Point],
    best: usize,
    mut weigh: impl FnMut(f64) -> Result<Option<Figure>, NoVolume>,
) -> Result<(f64, usize), Open> {
    let mut weighed = 0;
    let mut look = |at: f64| -> Result<Option<Point>, Open> {
        weighed += 1;
        match weigh(at) {
            Ok(mass) => Ok(mass.map(|mass| Point { at, mass })),
            Err(why) => Err(Open::NoMass(at, why)),
        }
    };
    let last = points.len() - 1;
    let mut best_one = points[best];
    let mut sides = [points[best.saturating_sub(1)], points[(best + 1).min(last)]];
    if best == 0 || best == last {
        let next = sides[usize::from(best == 0)];
        let at = towards(best_one.at, next.at, BESIDE_AN_END);
        let Some(at) = at else {
            return Ok((best_one.at, weighed));
        };
        let beside = match look(at)? {
            Some(beside) => beside,
            None => {
                // The feasible values end before that: at the last of them.
                let (mut inside, mut outside) = (best_one, at);
                for _ in 0..MAX_BISECTION_STEPS {
                    let Some(at) = towards(inside.at, outside, 0.5) else {
                        break;
                    };
                    match look(at)? {
                        Some(p) => inside = p,
                        None => outside = at,
                    }
                }
                inside
            }
        };
        if best_one.holds_against(&beside) {
            return Ok((best_one.at, weighed));
        }
        if !beside.beats(&best_one) {
            let (a, b) = (beside.at, best_one.at);
            return Err(Open::Between(a.min(b), a.max(b)));
        }
        sides[usize::from(best != 0)] = best_one;
        best_one = beside;
    }
    for _ in 0..MAX_BISECTION_STEPS {
        if sides.iter().all(|side| side.mass.is_like(best_one.mass)) {
            break;
        }
        let far = sides.map(|side| (side.at - best_one.at).abs());
        let side = usize::from(far[1] >= far[0]);
        let Some(at) = towards(best_one.at, sides[side].at, GOLDEN) else {
            break;
        };
        let p = look(at)?.unwrap_or(Point {
            at,
            mass: Figure::one(f64::INFINITY),
        });
        if best_one.beats(&p) {
            sides[side] = p;
        } else if p.beats(&best_one) {
            sides[1 - side] = best_one;
            best_one = p;
        } else if best_one.nearly_beats(&p) {
            sides[side] = p;
        } else {
            return Err(Open::Between(at.min(best_one.at), at.max(best_one.at)));
        }
    }
    Ok((best_one.at, weighed))
}

/// The value that lies this `share` of the way from `a` to `b`, as a multiple of the tolerance of the
/// search, so that it is a short number. `None` if there is none between the two.
fn towards(a: f64, b: f64, share: f64) -> Option<f64> {
    let per_unit = (1.0 / DEFAULT_TOLERANCE).round();
    let at = ((a + share * (b - a)) * per_unit).round() / per_unit;
    (a.min(b) < at && at < a.max(b)).then_some(at)
}

/// The search of one [`super::optimize`] for the best mass.
pub(super) struct MassSearch<'a, 'c, F> {
    pub config: &'a OptimizeConfig<'c>,
    pub material: &'a Material,
    /// What a value has to pass for the search, and what for `datum verify`.
    pub asked: Asked<'a>,
    pub all: Asked<'a>,
    pub masses: &'a mut Masses,
    pub make_backend: &'a mut F,
}

impl<B, F> MassSearch<'_, '_, F>
where
    B: GeometryBackend,
    F: FnMut() -> B,
{
    /// The best feasible value: `feasible` are the places of the feasible ones of the `samples`. If the
    /// mass cannot be measured there is none, rather than a fabricated one.
    /// Of the samples `unknown` it is not known whether they are.
    pub fn best(
        &mut self,
        samples: &[f64],
        feasible: &[usize],
        unknown: Vec<f64>,
    ) -> OptimizeOutcome {
        match self.search(samples, feasible, unknown) {
            Ok(point) => OptimizeOutcome::Found(point),
            Err(why) => OptimizeOutcome::NoFeasible(why),
        }
    }

    fn search(
        &mut self,
        samples: &[f64],
        feasible: &[usize],
        mut unknown: Vec<f64>,
    ) -> Result<OptimumPoint, NoFeasibleReason> {
        let (Some(&first), Some(&last)) = (feasible.first(), feasible.last()) else {
            return Err(NoFeasibleReason::NoneInRange {
                any_indeterminate: false,
            });
        };
        let (config, asked) = (self.config, self.asked);
        let open = &mut unknown;
        let low = refine_lower_boundary(config, asked, samples, first, open, self.make_backend);
        let high = refine_upper_boundary(config, asked, samples, last, open, self.make_backend);
        let inside = feasible.iter().map(|&i| samples[i]);
        let mut values = vec![low];
        values.extend(inside.filter(|v| low < *v && *v < high));
        if low < high {
            values.push(high);
        }

        let points = values.iter().map(|&at| match self.weigh(at) {
            Ok(mass) => Ok(Point { at, mass }),
            Err(why) => Err(Open::NoMass(at, why)),
        });
        let found = points.collect::<Result<Vec<Point>, Open>>();
        let found = found.and_then(|points| {
            let best = best_of(&points)?;
            closer(&points, best, |at| {
                match feasibility(config, at, asked, self.make_backend) {
                    Feasibility::Feasible => return self.weigh(at).map(Some),
                    Feasibility::Indeterminate => unknown.push(at),
                    Feasibility::Infeasible => {}
                }
                Ok(None)
            })
        });
        let (value, beside) = found.map_err(|open| self.why(open))?;
        for (end, of_range) in [(low, config.lo), (high, config.hi)] {
            let beside = unknown_beside(config, asked, end, of_range, self.make_backend);
            unknown.extend(beside);
        }
        let told = self.weigh(value).ok().map(|mass| Point { at: value, mass });
        let ends = [low, high, value];
        far_ones_first(&mut unknown, &ends);
        let mut open = None;
        for at in unknown {
            let there = self.weigh(at).ok().map(|mass| Point { at, mass });
            let known = told.zip(there);
            if known.is_some_and(|(told, there)| told.beats(&there))
                || !is_open(config, asked, self.all, at, &ends, self.make_backend)
            {
                continue;
            }
            open = Some(OpenValue {
                value: at,
                better: known.is_some_and(|(told, there)| there.beats(&told)),
            });
            break;
        }
        let mass = self.score(value).ok();
        Ok(OptimumPoint {
            searched: Some(Searched {
                values: values.len(),
                beside,
            }),
            open,
            // (No value is weighed here that did not come out feasible.)
            ..optimum(value, mass, Feasibility::Feasible)
        })
    }

    /// What the design weighs at this value.
    fn score(&mut self, at: f64) -> Result<Score, NoVolume> {
        if let Some(known) = self.masses.get(&at.to_bits()) {
            return known.clone();
        }
        let score = mass_at(self.config, at, self.material, self.make_backend);
        self.masses.insert(at.to_bits(), score.clone());
        score
    }

    /// The mass there as a [`Point`] has it.
    fn weigh(&mut self, at: f64) -> Result<Figure, NoVolume> {
        let mass = self.score(at)?.figure;
        Ok(match self.config.objective.direction {
            Direction::Minimize => mass,
            Direction::Maximize => Figure {
                low: -mass.high,
                high: -mass.low,
            },
        })
    }

    /// Why no best value can be told. A mass that could not be measured leaves it open, unless there is
    /// no kernel.
    fn why(&mut self, open: Open) -> NoFeasibleReason {
        let show = crate::ir::format_value;
        let name = &self.config.variable;
        match open {
            Open::NoMass(at, NoVolume::Unavailable) => NoFeasibleReason::InvalidConfig(format!(
                "the mass objective is unavailable: at {name} = {} the geometry backend could not \
                 measure a volume (build without OCCT). Mass is never fabricated.",
                show(at)
            )),
            Open::NoMass(at, NoVolume::BuildFailed(why)) => NoFeasibleReason::Undecided(format!(
                "at {name} = {} the design could not be built: {why}",
                show(at)
            )),
            Open::NoMass(at, NoVolume::Unmeasured(why)) => NoFeasibleReason::Undecided(format!(
                "at {name} = {} the mass could not be measured: {why}",
                show(at)
            )),
            Open::Between(a, b) => {
                let mut weighed = None;
                let [first, second] = [a, b].map(|at| match self.score(at) {
                    Ok(score) => {
                        weighed = score.weighed;
                        score.figure.describe_exactly("g")
                    }
                    Err(_) => "not known".to_string(),
                });
                NoFeasibleReason::Undecided(format!(
                    "the mass at {name} = {} is {first}, at {} it is {second}{}",
                    show(a),
                    show(b),
                    also(&weighed),
                ))
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::super::{sample_points, COARSE_SAMPLES};
    use super::*;

    /// The answer for a design that weighs `mass` over this range, as the command searches it.
    fn best(range: [f64; 2], mass: impl Fn(f64) -> Option<Figure>) -> Result<(f64, usize), Open> {
        let samples = sample_points(range[0], range[1], COARSE_SAMPLES);
        let points = samples.iter().filter_map(|&at| {
            let mass = mass(at)?;
            Some(Point { at, mass })
        });
        let points: Vec<Point> = points.collect();
        closer(&points, best_of(&points)?, |at| Ok(mass(at)))
    }

    fn exact(mass: f64) -> Option<Figure> {
        Some(Figure::one(mass))
    }

    // Value: protects=the best value is found wherever in the range the mass is least, at a kink or at a
    // smooth place, and where the mass rises or falls all the way the end is the answer to the last digit
    // after one more weighing; fails_when=only the ends are compared (issue #97), an end is moved by the
    // search beside it, or the search stops short; why_new=the kernel tests have a handful of masses;
    // seam=best_of, closer; no_claim=a valley between two of the 16 values
    #[test]
    fn the_least_mass_is_found_wherever_it_is() {
        let mut state = 97_u64;
        let mut random = |low: f64, high: f64| {
            state = state
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            low + (high - low) * ((state >> 11) as f64 / (1_u64 << 53) as f64)
        };
        for case in 0..2000 {
            let low = random(-50.0, 50.0);
            let range = [low, low + random(0.5, 200.0)];
            let step = (range[1] - range[0]) / 15.0;
            let least = random(1.0, 500.0);
            let slope = least * random(0.001, 1.0) / step;
            let (at, more) = best(range, |w| exact(least + slope * (w - low))).unwrap();
            assert_eq!((at, more), (range[0], 1), "{case}");
            let (at, more) = best(range, |w| exact(least - slope * (w - low))).unwrap();
            assert_eq!((at, more), (range[1], 1), "{case}");
            assert_eq!(best(range, |_| exact(least)).unwrap().0, range[0]);

            // (Nearer to an end than that it is not looked for.)
            let valley = random(range[0] + step / 16.0, range[1] - step / 16.0);
            let other = random(0.05, 20.0);
            let kink = |w: f64| {
                let slope = if w < valley { slope } else { slope * other };
                least + slope * (w - valley).abs()
            };
            let smooth = |w: f64| least + slope / step * (w - valley).powi(2);
            for mass in [&kink as &dyn Fn(f64) -> f64, &smooth] {
                let (at, more) = best(range, |w| exact(mass(w))).unwrap();
                let near = 2.0 * DEFAULT_TOLERANCE * slope * (1.0 + other) + 3e-6 * least;
                assert!(mass(at) - least <= near, "{case}: {at}, not {valley}");
                assert!((2..=MAX_BISECTION_STEPS).contains(&more), "{case}: {more}");
                // Not feasible from the middle of the slope on.
                let limit = 0.5 * (valley + range[1]);
                let (at, _) = best(range, |w| exact(mass(w)).filter(|_| w < limit)).unwrap();
                assert!(at < limit, "{case}: {at}, not {valley}");
            }
        }
    }

    // Value: protects=with several valleys the best of the values and what is beside it is the answer;
    // fails_when=the search ends beside another one, or at a value that is worse than one it has seen;
    // why_new=there is one valley above; seam=as above; no_claim=the least mass of all
    #[test]
    fn no_value_that_was_weighed_is_better_than_the_answer() {
        for turns in 1..12 {
            for shift in 0..10 {
                let mass =
                    |w: f64| 9.0 + 0.01 * w + (0.1 * f64::from(turns) * w + f64::from(shift)).sin();
                let seen = std::cell::RefCell::new(Vec::new());
                let (at, _) = best([0.0, 40.0], |w| {
                    seen.borrow_mut().push(mass(w));
                    exact(mass(w))
                })
                .unwrap();
                let least = seen.borrow().iter().copied().fold(f64::INFINITY, f64::min);
                assert!(mass(at) <= least * (1.0 + 1e-6), "{turns} {shift}");
            }
        }
    }

    // Value: protects=masses that are known only between two bounds: an end of the range stays the answer
    // where both bounds rise from it, and an answer in between needs a mass that is the least for sure;
    // fails_when=the overlap of the bounds of two near values takes away an answer that there was, or a
    // value is told as the best that need not be it; why_new=the bounds above are one number; seam=as
    // above; no_claim=how far apart the kernel leaves them
    #[test]
    fn bounds_that_leave_the_best_value_open_give_none() {
        let between = |low: f64, high: f64| Some(Figure { low, high });
        let range = [5.0, 20.0];
        let rising = |w: f64| between(6.0 + w, 7.5 + w);
        assert_eq!(best(range, rising).unwrap().0, 5.0);
        assert_eq!(best(range, |w| rising(25.0 - w)).unwrap().0, 20.0);
        let valley = |w: f64| (w - 10.3).abs();
        let open = best(range, |w| between(6.0 + valley(w), 7.5 + valley(w)));
        assert!(
            matches!(open, Err(Open::Between(a, b)) if a < b),
            "{open:?}"
        );
        // Lighter by one of its bounds.
        let open = best(range, |w| match w == 9.0 {
            true => between(1.0, 40.0),
            false => rising(w),
        });
        assert_eq!(open, Err(Open::Between(5.0, 9.0)));
        // The ends are open, and a value between them is the lightest for sure.
        let sure = best(range, |w| match (w - 10.0).abs() < 0.5 {
            true => exact(3.0 + (w - 10.0).abs()),
            false => between(6.0, 7.0),
        });
        assert_eq!(sure.unwrap().0, 10.0);
        // Not known beside the best one.
        let samples = [
            Point {
                at: 5.0,
                mass: Figure::one(2.0),
            },
            Point {
                at: 6.0,
                mass: Figure::one(3.0),
            },
        ];
        // The feasible values end between the two, and the last one is lighter or heavier: named are the two
        // that cannot be told apart, not one that is no answer.
        let gap = |w: f64| match w {
            w if w < 5.03 => between(1.9 - (w - 5.0), 2.1 + (w - 5.0)),
            _ => None,
        };
        let points = [5.0, 6.0].map(|at| Point {
            at,
            mass: Figure::one(at - 3.0),
        });
        let open = closer(&points, 0, |w| Ok(gap(w)));
        assert!(
            matches!(open, Err(Open::Between(a, b)) if a == 5.0 && (5.029..5.03).contains(&b)),
            "{open:?}"
        );
        let why = NoVolume::Unmeasured("why".to_string());
        let open = closer(&samples, 0, |_| Err(why.clone()));
        assert_eq!(open, Err(Open::NoMass(5.0625, why)));
    }
}
