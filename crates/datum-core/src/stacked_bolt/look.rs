//! What a bolt has at a place, read off the triangles of the two parts, and which places are of one kind.
//!
//! Only some places are measured by the kernel, and those speak for the others. So a kind is no list of heights:
//! it holds which way every comparison goes that [`crate::insertion`] makes for the reach of a bolt (its tip
//! against each end of the thread, the depth of a hole over its floor, ...). How far the bolt gets in is kept beside
//! that, and where a comparison is too near to call ([`NEAR_MM`]), how near it is: of each kind the places at both
//! ends of that are measured ([`super::openings`]). That none is worse than those is for [`super::proof`] to show.

use super::seen::{outwards, Seen, Triangle, Work};
use super::{falls_beside, hole, under_the_head, Shank};
use crate::bearing::{
    any_of_triangles, highest_of_all, highest_of_mesh, of_triangles, round, seen_between,
    washer_seat, Footprint, Lies, Of, Stretch, CHORD_MM,
};
use crate::collide::closest_pt_tri;

/// Two measures nearer to each other than this (mm) may be the other way round in the kernel, whose round faces
/// are no facets.
pub(super) const NEAR_MM: f64 = 0.05;

/// So much farther (mm) than its triangles say a wall of a solid may be from a line, or nearer.
const FACET_MM: f64 = 0.015;

/// How far (mm) over the tip of a bolt it is looked at what is beside that.
const TIP_MM: f64 = 0.01;

/// What a bolt has at a place.
#[derive(Clone)]
pub(super) struct Look {
    /// Whether the lower part has a hole of the thread's width there, or may have.
    pub threaded: bool,
    /// Whether the triangles tell it for sure: nothing that makes it a place is too near to call.
    pub sure: bool,
    /// How high its head sits.
    pub seat: f64,
    /// How high the hole's floor is.
    pub floor: f64,
    /// Whether the lower part is all round it, at every height that was asked for.
    pub inside: bool,
    /// Which way each comparison goes.
    pub kind: Vec<i64>,
    /// How far (mm) the bolt gets into the thread, or the hole (less than 0: how far it is from there): the less of
    /// two, where it depends on walls that are too near to call.
    pub gets: f64,
    /// The same, and how near those are that are too near to call: as many as any other of its kind has.
    pub numbers: Vec<f64>,
}

impl Look {
    /// Whether it is of the same kind, and has the same in it.
    pub(super) fn is_like(&self, other: &Look) -> bool {
        let of = |look: &Look| std::iter::once(look.seat).chain(look.numbers.clone());
        self.kind == other.kind && of(self).zip(of(other)).all(|(a, b)| (a - b).abs() < 1e-5)
    }

    fn new() -> Look {
        Look {
            threaded: false,
            sure: true,
            seat: f64::NEG_INFINITY,
            floor: f64::NEG_INFINITY,
            inside: true,
            kind: Vec::new(),
            gets: 0.0,
            numbers: Vec::new(),
        }
    }

    /// Which way it is that one thing is so much more than another.
    fn compare(&mut self, more: f64) {
        self.kind.push(match more {
            x if x.abs() < NEAR_MM => {
                self.numbers.push(x);
                0
            }
            x if x > 0.0 => 1,
            _ => -1,
        });
    }

    /// [`Self::compare`], where there may be nothing.
    fn compare_any(&mut self, more: Option<f64>) {
        match more {
            Some(more) => self.compare(more),
            None => self.kind.push(2),
        }
    }

    fn is(&mut self, so: bool) {
        self.kind.push(i64::from(so));
    }
}

/// The upper and the lower part.
pub(super) struct Two {
    pub upper: Seen,
    pub lower: Seen,
    pub bolt: Shank,
    /// Whether they are nothing but a mesh: then what their triangles say is all there is.
    pub is_mesh: [bool; 2],
    /// Whether the lower one ends before the upper one begins.
    pub apart: bool,
    /// Whether only a hole of the thread's width counts.
    pub threads_only: bool,
    pub work: Work,
}

/// What of the two is near a line, seen from there.
struct Around {
    parts: [Vec<Triangle>; 2],
    /// How far each of them is from the line.
    far: [Vec<f64>; 2],
    /// Whether a wall counts that is only just within a width, and only just not in the way of the core: once more,
    /// for a solid. (A round one may stand outside of it where its chords do not.)
    all: [bool; 2],
}

impl Around {
    fn highest(&self, part: usize, within: Footprint, below: f64) -> Option<f64> {
        let highest = if self.all[part] {
            highest_of_all
        } else {
            highest_of_mesh
        };
        highest(&self.parts[part], within, below)
    }

    /// The triangles of a part as [`of_triangles`] takes them, within what the core and the width `outer` leave.
    fn between(&self, part: usize, bolt: Shank, outer: f64) -> ([&[Triangle]; 2], Footprint) {
        let near = self.parts[part].as_slice();
        let core = bolt.core();
        match self.all[part] {
            true => {
                // (As narrow as the core is, and not as what is let through as such.)
                let inner = core + 2.0 * (CHORD_MM + FACET_MM);
                let outer = outer + 2.0 * FACET_MM;
                ([&[], near], Footprint { inner, outer })
            }
            false => ([near, &[]], Footprint { inner: core, outer }),
        }
    }

    fn along(&self, part: usize, bolt: Shank, outer: f64, ends: [f64; 2]) -> Vec<Stretch> {
        let ([mesh, solids], within) = self.between(part, bolt, outer);
        of_triangles(mesh, solids, within, ends)
    }

    /// How far the wall that is the nearest to being just as far away as `width` is from that. `None`: none is
    /// near it.
    fn on_the_edge(&self, part: usize, width: f64) -> Option<f64> {
        let walls = self.parts[part].iter().zip(&self.far[part]);
        let off = walls.filter_map(|(t, far)| {
            let off = far - width;
            let [x, y] = outwards(t).filter(|_| off.abs() < CHORD_MM + FACET_MM)?;
            (x.hypot(y) > 0.3).then_some(off)
        });
        off.reduce(f64::min)
    }

    /// Whether the upper part lets the shank through and has something under the head on both sides.
    fn holds(&self, bolt: Shank) -> bool {
        let Some(ends) = self.ends(0) else {
            return false;
        };
        let ([mesh, solids], within) = self.between(0, bolt, bolt.bears);
        let nearest = self.far[0].iter().copied().fold(f64::INFINITY, f64::min);
        if nearest > 0.5 * within.inner - CHORD_MM {
            return any_of_triangles(mesh, solids, within, ends);
        }
        let over = of_triangles(mesh, solids, within, ends);
        !over.is_empty() && over.iter().all(|s| s.free)
    }

    /// From a little below to a little over a part. `None`: there is nothing of it.
    fn ends(&self, part: usize) -> Option<[f64; 2]> {
        let z = || self.parts[part].iter().flatten().map(|p| p[2]);
        Some([z().reduce(f64::min)? - 1.0, z().reduce(f64::max)? + 1.0])
    }

    /// How far a part is from the tip of a bolt, at most `most`.
    fn off_the_tip(&self, part: usize, tip: f64, most: f64) -> f64 {
        let each = self.parts[part].iter().map(|[a, b, c]| {
            let [x, y, z] = closest_pt_tri([0.0, 0.0, tip], *a, *b, *c);
            x.hypot(y).hypot(z - tip)
        });
        each.fold(most, f64::min)
    }
}

impl Two {
    /// How far round a line all is that a bolt on it meets.
    pub(super) fn reach(&self) -> f64 {
        0.5 * self.bolt.bears.max(self.bolt.head) + 0.1
    }

    /// Less than this between the walls of a part and a line, and the bolt does not get through.
    pub(super) fn least_room(&self, part: usize) -> f64 {
        let facet = if self.is_mesh[part] { 0.0 } else { FACET_MM };
        0.5 * self.bolt.core() - CHORD_MM - facet
    }

    /// Farther than this from a line a wall is of no hole of the thread's width.
    pub(super) fn of_a_thread(&self) -> f64 {
        0.5 * self.bolt.thread() + CHORD_MM + FACET_MM
    }

    fn around(&self, at: [f64; 2]) -> Around {
        let [upper, lower] =
            [&self.upper, &self.lower].map(|part| part.round(at, self.reach(), &self.work));
        // (Each of them is cut at many heights.)
        self.work.add(50 * (upper.0.len() + lower.0.len()));
        Around {
            parts: [upper.0, lower.0],
            far: [upper.1, lower.1],
            all: [false; 2],
        }
    }

    /// Whether the upper part lets a bolt through at `at` and holds its head.
    pub(super) fn holds(&self, at: [f64; 2]) -> bool {
        self.around(at).holds(self.bolt)
    }

    /// What a bolt has at `at`. `None`: it cannot stand there. (As [`super::place_on`] has it.)
    pub(super) fn look(&self, at: [f64; 2]) -> Option<Look> {
        let bolt = self.bolt;
        // (Most of what is under an opening is no hole.)
        if self.apart {
            let floor = self.lower.top_at(at, &self.work);
            let hole = floor.map(|z| z + bolt.least_hole() - NEAR_MM);
            if hole.is_some_and(|z| z >= self.lower.top) {
                return None;
            }
        }
        let mut here = self.around(at);
        let nearest = here.far[0].iter().copied().reduce(f64::min)?;
        if nearest < self.least_room(0) {
            return None;
        }
        if self.threads_only {
            let mut lower = here.parts[1].iter().zip(&here.far[1]);
            if !lower.any(|(t, far)| *far <= self.of_a_thread() && outwards(t).is_some()) {
                return None;
            }
        }
        if !self.threads_only && self.apart && self.keeps_it_out(&here) {
            return None;
        }
        // (Nothing holds it right beside a spot where its head falls through.)
        let far = 0.5 * bolt.bears + bolt.beside_a_fall();
        let (upper, _) = self.upper.round(at, far, &self.work);
        if falls_beside(upper.iter().map(|t| (t, 0.0)), bolt, 0.0) {
            return None;
        }
        let found = self.read(at, &here);
        // Walls that are in one of the widths that count by their triangles, and by the kernel maybe not.
        let core = 0.5 * bolt.core() - CHORD_MM;
        let [thread, head, bears] = [bolt.thread(), bolt.head, bolt.bears].map(|d| 0.5 * d);
        let edges = [(0, core), (0, head), (0, bears)]
            .into_iter()
            .chain([(1, core), (1, thread), (1, head)])
            .map(|(part, width)| {
                here.on_the_edge(part, width)
                    .filter(|_| !self.is_mesh[part])
            });
        let edges: Vec<Option<f64>> = edges.collect();
        if edges.iter().all(Option::is_none) {
            return found;
        }
        here.all = self.is_mesh.map(|mesh| !mesh);
        let with_all = self.read(at, &here);
        let kind = |look: &Option<Look>| look.as_ref().map(|look| look.kind.clone());
        if kind(&found) == kind(&with_all) {
            return found;
        }
        // It depends on that: then it is one for the kernel, and how near those walls are is a part of the kind.
        let each = [&found, &with_all].map(|look| look.is_some());
        let of_both = [found, with_all].into_iter().flatten();
        let mut both = of_both.reduce(|mut a, b| {
            a.threaded |= b.threaded;
            a.inside &= b.inside;
            a.gets = a.gets.min(b.gets);
            a.kind.extend(b.kind);
            a.numbers.extend(b.numbers);
            a
        })?;
        both.sure = false;
        each.into_iter().for_each(|there| both.is(there));
        edges.into_iter().for_each(|off| both.compare_any(off));
        Some(both)
    }

    /// Whether the core of a bolt would cut into the lower part before its tip is in place, and there is no thread over
    /// that: then it does not stand there. (Most of what is under a slot is a floor or a wall.)
    fn keeps_it_out(&self, here: &Around) -> bool {
        let Some(seat) = self.seat(here, &mut Look::new()) else {
            return false;
        };
        let under = seat + self.bolt.washer;
        let core = Footprint {
            inner: 0.0,
            outer: 2.0 * self.least_room(1),
        };
        let floor = highest_of_all(&here.parts[1], core, under);
        let Some(floor) = floor.filter(|z| *z > under - self.bolt.length + NEAR_MM) else {
            return false;
        };
        let walls = here.parts[1].iter().zip(&here.far[1]);
        let near = walls.filter(|(_, far)| **far <= self.of_a_thread());
        let near: Vec<Triangle> = near.map(|(t, _)| *t).collect();
        round(&seen_between(&near, [floor - NEAR_MM, under])) != Some(Lies::Round)
    }

    /// How high the head of a bolt on the line sits, or its washer ([`crate::bearing::bearing_face`]).
    fn seat(&self, here: &Around, found: &mut Look) -> Option<f64> {
        let bolt = self.bolt;
        if bolt.washer <= 0.0 {
            let on = here.highest(0, bolt.seats.ring, f64::INFINITY);
            return Some(on.unwrap_or(self.upper.top));
        }
        let mut asked: Vec<f64> = Vec::new();
        let seat = washer_seat(&bolt.seats, |part, within, below| {
            let found = match part {
                Of::Clamped => here.highest(0, within, below),
                Of::Into => Some((here.highest(1, within, below)).unwrap_or(self.lower.top)),
            };
            asked.push(found.unwrap_or(f64::NEG_INFINITY));
            Ok(found)
        });
        // (Under a roof or on it: that depends on how far it gets from there.)
        found.kind.push(asked.len() as i64);
        if let [on_top, under, begins, ..] = asked[..] {
            [on_top, under]
                .into_iter()
                .for_each(|z| found.compare(z + bolt.washer - bolt.length - begins));
        }
        if let [_, under, _, over] = asked[..] {
            found.compare(over - under);
        }
        seat.ok()?
    }

    /// [`Self::look`], of what is near the line.
    fn read(&self, at: [f64; 2], here: &Around) -> Option<Look> {
        let bolt = self.bolt;
        let mut found = Look::new();
        if !here.holds(bolt) {
            return None;
        }
        let seat = self.seat(here, &mut found)?;
        found.seat = seat;
        let under = seat + bolt.washer;
        let tip = under - bolt.length;
        let has = |outer: f64| -> Vec<Stretch> {
            let ends = here.ends(1).map(|[low, high]| [low, high.min(under)]);
            let ends = ends.filter(|[low, high]| high - low > 1e-5);
            ends.map_or(Vec::new(), |ends| here.along(1, bolt, outer, ends))
        };
        let thread = has(bolt.thread());
        // How much deeper than none its hole is, all of it and what is below the tip.
        let [deep, below_the_tip] = [under, tip].map(|below| {
            let (from, floor) = hole(&thread, below)?;
            Some(floor.map_or(f64::INFINITY, |floor| from - floor - bolt.least_hole()))
        });
        found.threaded = deep.is_some_and(|deep| deep > -NEAR_MM);
        let floor = thread.iter().find(|s| s.floor()).map(|s| s.high);
        found.floor = floor.unwrap_or(f64::NEG_INFINITY);
        let near = here.parts[1].as_slice();
        let round = |heights: [f64; 2]| self.lower.is_round(at, near, heights, &self.work);
        if !found.threaded {
            if self.threads_only {
                return None;
            }
            let hole = found.floor + bolt.least_hole();
            if self.lower.top <= hole - NEAR_MM || !round([hole - NEAR_MM, under]) {
                return None;
            }
            let round = round([hole, under]);
            found.is(round);
            found.inside &= round;
            found.sure = round && self.lower.top > hole + NEAR_MM;
        } else {
            found.sure = deep.is_some_and(|deep| deep > NEAR_MM);
        }
        found.compare_any(deep);
        found.compare_any(below_the_tip);
        let wide = has(bolt.head);
        let gets = [&thread, &wide].map(|stretches| {
            let round = || stretches.iter().filter(|s| s.round);
            let in_it: f64 = round().map(|s| (s.high - s.low.max(tip)).max(0.0)).sum();
            Some(if in_it > 0.0 {
                in_it
            } else {
                round().next()?.high - tip
            })
        });
        found.gets = gets.into_iter().flatten().next().unwrap_or(0.0);
        found.numbers.push(found.gets);
        for stretches in [thread, wide] {
            found.kind.push(stretches.len() as i64);
            for s in stretches {
                [s.round, s.facing, s.free]
                    .into_iter()
                    .for_each(|so| found.is(so));
                [s.low, s.high]
                    .into_iter()
                    .for_each(|z| found.compare(z - tip));
            }
        }
        for [low, high] in [
            [tip, under],
            [f64::NEG_INFINITY, tip],
            [f64::NEG_INFINITY, under],
        ] {
            let nothing = high <= self.lower.bottom || low >= self.lower.top;
            let round = !nothing && round([low, high]);
            found.is(round);
            found.inside &= round || nothing;
        }
        found.compare(self.lower.bottom - under);
        // What is beside it on one side alone, and what of the upper part goes down to its tip.
        let disc = |outer: f64| Footprint { inner: 0.0, outer };
        for (part, width, below) in [
            (1, bolt.thread(), under),
            (0, bolt.core(), under),
            (0, bolt.head, tip + TIP_MM),
        ] {
            let highest = here.highest(part, disc(width), below);
            found.compare_any(highest.map(|z| z - tip));
        }
        if here
            .highest(0, disc(bolt.head), tip + TIP_MM)
            .is_some_and(|z| z > tip - NEAR_MM)
        {
            let [upper, lower] = [0, 1].map(|part| here.off_the_tip(part, tip, self.reach()));
            found.compare(upper - lower);
        }
        if !self.apart {
            found.kind.push(self.order(at));
        }
        Some(found)
    }

    /// Whether the upper part is the upper one under the head of a bolt at `at` ([`super::orders`]): 1, or -1.
    /// 0: they are not over each other there.
    fn order(&self, at: [f64; 2]) -> i64 {
        let over = |p: [f64; 2]| {
            let [upper, lower] = [&self.upper, &self.lower].map(|part| part.top_at(p, &self.work));
            let over = upper? - lower?;
            (over.abs() > 1e-6).then_some(over.signum() as i64)
        };
        under_the_head(self.bolt, at)
            .into_iter()
            .find_map(over)
            .unwrap_or(0)
    }
}
