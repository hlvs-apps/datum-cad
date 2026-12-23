//! A group on the BENCH: what goes into the machine as one unit is put together on its own first,
//! with nothing else there. As everywhere it is taken apart here, piece by piece, its base last.
//!
//! The hardware between its parts is there like on the machine ([`super::hardware`]): it holds
//! them, it is in the way of the others, and a bolt needs its tool there. What was BOUGHT and
//! hangs on the parts ([`Bought`]) is on them from the start, in the way of everything that goes
//! on after it.

use super::advanced::{plain, remaining, solids};
use super::rigid_path::Solid;
use super::{Handle, LocatedGeom};
use crate::discharge::Status;
use crate::geom::{BBox, GeometryBackend};

/// A piece taken off a group on the bench.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Piece {
    /// A member, along one of its candidate ways; `None`: along the path of a `rail_along`.
    Member(usize, Option<usize>),
    /// Hardware, along one of its candidate ways.
    Hardware(usize, usize),
}

/// What is no part of the order but was on the group before the rest of it was put together:
/// environment geometry, and hardware that fastens it and is not in the order there.
pub(super) struct Bought {
    /// Its index among the search's bodies.
    pub body: usize,
    /// The members it hangs on: it is there as long as one of them is, and goes along with the
    /// last one.
    pub holders: Vec<usize>,
}

pub(super) struct Workbench<'a, 'g> {
    pub geom: &'a LocatedGeom<'g>,
    /// The member that stays.
    pub base: usize,
    /// What is still there: the members, then the hardware.
    pub present: Vec<bool>,
    pub bought: Vec<Bought>,
    /// What has been taken off, in that order.
    pub off: Vec<Piece>,
}

impl<'a, 'g> Workbench<'a, 'g> {
    /// `unit`: the members of the group and the hardware between them.
    pub(super) fn new(
        geom: &'a LocatedGeom<'g>,
        base: usize,
        unit: &[usize],
        bought: Vec<Bought>,
    ) -> Self {
        let bodies = geom.graph.parts.len() + geom.items.len();
        Workbench {
            geom,
            base,
            present: (0..bodies).map(|x| unit.contains(&x)).collect(),
            bought,
            off: Vec::new(),
        }
    }

    /// The members still on the base.
    pub(super) fn left(&self) -> Vec<usize> {
        let mut left = self.geom.steps(&self.present);
        left.retain(|&m| m != self.base);
        left
    }

    pub(super) fn take(&mut self, piece: Piece) {
        let (Piece::Member(x, _) | Piece::Hardware(x, _)) = piece;
        self.present = self.geom.without(x, &self.present);
        self.off.push(piece);
    }

    /// Take everything off the base that comes off along its ways.
    pub(super) fn take_apart(&mut self, backend: &mut impl GeometryBackend) -> bool {
        while self.member_off(backend) || self.hardware_off(backend) {}
        !self.geom.without(self.base, &self.present).contains(&true)
    }

    /// Take the next member off, the hardware first that holds it, or else is in its way.
    pub(super) fn member_off(&mut self, backend: &mut impl GeometryBackend) -> bool {
        if self.left().is_empty() {
            return false;
        }
        let pieces = self.next_member(backend, &self.present).or_else(|| {
            self.free_hardware(backend).into_iter().find_map(|(h, k)| {
                let mut without = self.present.clone();
                without[h] = false;
                self.next_member(backend, &without)?;
                Some(vec![Piece::Hardware(h, k)])
            })
        });
        let pieces = pieces.unwrap_or_default();
        pieces.iter().for_each(|&p| self.take(p));
        !pieces.is_empty()
    }

    /// Take a piece of hardware off, whether that helps a member or not.
    pub(super) fn hardware_off(&mut self, backend: &mut impl GeometryBackend) -> bool {
        let free = self.free_hardware(backend).into_iter().next();
        free.is_some_and(|(h, k)| {
            self.take(Piece::Hardware(h, k));
            true
        })
    }

    /// The hardware that comes off as it is, each with its way.
    fn free_hardware(&self, backend: &mut impl GeometryBackend) -> Vec<(usize, usize)> {
        let there = self.geom.hardware().filter(|&h| self.present[h]);
        there
            .filter_map(|h| Some((h, self.way(backend, h, &self.present)?)))
            .collect()
    }

    /// The first member that comes off the state `present`, and before it its hardware. The parts
    /// that hold no other are tried first: mounted the other way round, a part goes onto the one
    /// that holds it.
    fn next_member(
        &self,
        backend: &mut impl GeometryBackend,
        present: &[bool],
    ) -> Option<Vec<Piece>> {
        let geom = self.geom;
        let parents = crate::assembly::parent_edges(geom.graph);
        let mut left = geom.steps(present);
        let mut members = vec![false; geom.graph.parts.len()];
        left.iter().for_each(|&m| members[m] = true);
        left.retain(|&m| m != self.base);
        left.sort_by_key(|&m| super::has_dependents(geom.graph, &parents, &members, m));
        left.into_iter().find_map(|m| {
            let mut ways: Vec<(usize, usize)> = Vec::new();
            let leave = geom.leave(
                m,
                present,
                &mut |x, state| match self.way(backend, x, state) {
                    Some(k) => {
                        ways.push((x, k));
                        Status::Pass
                    }
                    None => Status::Fail,
                },
            );
            let way = |x: usize| ways.iter().find(|w| w.0 == x).map(|w| w.1);
            let first = leave
                .first
                .iter()
                .map(|&h| Some(Piece::Hardware(h, way(h)?)));
            let last = way(m).map(|k| Piece::Member(m, Some(k)));
            (leave.status == Status::Pass)
                .then(|| first.chain([last]).collect())
                .flatten()
        })
    }

    /// The first way `x` leaves the state `present` on the bench. A part with a motion of its own
    /// (a snap, a keyed turn, a lock collar's slide) has none here.
    pub(super) fn way(
        &self,
        backend: &mut impl GeometryBackend,
        x: usize,
        present: &[bool],
    ) -> Option<usize> {
        let geom = self.geom;
        let held = |b: &&Bought, by: &dyn Fn(usize) -> bool| {
            b.holders.iter().any(|&p| present[p] && by(p))
        };
        let on_others = |b: &&Bought| held(b, &|p| p != x);
        let on_it = |b: &&Bought| held(b, &|p| p == x) && !on_others(b);
        let standing = self.bought.iter().filter(on_others).map(|b| b.body);
        let mover = geom.mover(backend, x);
        if geom.item(x).is_some() {
            let mut there = geom.with_own_reference(x, present);
            standing.for_each(|b| there[b] = true);
            return (0..geom.cands[x].len()).find(|&k| {
                !geom.on_its_thread(x, k, &there)
                    && remaining(&there, &[x])
                        .all(|o| geom.pair_pruned(backend, &mover, x, k, o) == Status::Pass)
            });
        }
        if !plain(geom, x) || geom.aboard.turns(x, present) {
            return None;
        }
        // It moves with what goes along with it, past the others with what is on them.
        let along = self.bought.iter().filter(on_it).map(|b| b.body);
        let load = geom.along(x, present).into_iter().chain(along);
        let moving: Vec<usize> = std::iter::once(x).chain(load).collect();
        let there = geom.without(x, present);
        let others: Vec<usize> = remaining(&there, &[])
            .filter(|&o| !geom.unjudged(x, o))
            .collect();
        let obstacles: Vec<usize> = others.iter().copied().chain(standing).collect();
        let ours: Vec<Solid> = solids(geom, moving.iter().copied())?;
        let theirs: Vec<Solid> = solids(geom, obstacles.iter().copied())?;
        let pairs = || {
            let moving = moving.iter().zip(&ours);
            moving.flat_map(|m| obstacles.iter().zip(&theirs).map(move |o| (m, o)))
        };
        // Clear on the samples and, like a group's own way in, continuously between them.
        (0..geom.cands[x].len()).find(|&k| {
            let way = geom.cands[x][k];
            let leg = way.pre.unwrap_or((way.axis, way.retraction));
            // Out of its seat, where an engaged thread is no obstacle and a coaxial seat is excused,
            // as on the samples; round the corner nothing is.
            let whole = |cut: Option<(Handle, Option<BBox>)>, body: Solid| match cut {
                Some((h, b)) => Some((h, b?)),
                None => Some(body),
            };
            let back = leg.0.map(|v| -v);
            // (Each pair judged as the pruned search judges it, whichever search asks.)
            others
                .iter()
                .all(|&o| geom.pair_pruned(backend, &mover, x, k, o) == Status::Pass)
                && pairs().all(|((&m, &own), (&o, &its))| {
                    let cut = geom.threaded(o, m).or_else(|| geom.hole_cut(o, m, leg.0));
                    whole(cut, its)
                        .zip(whole(geom.hole_cut(m, o, back), own))
                        .is_some_and(|(its, own)| {
                            slides_clear(backend, own, its, leg, geom.coax.contains(m, o))
                        })
                })
                && way.pre.is_none_or(|(axis, travel)| {
                    let on = (way.axis, way.retraction);
                    ours.iter().all(|&(body, bounds)| {
                        let corner = super::translate_sample(backend, body, axis, travel);
                        corner.is_ok_and(|h| {
                            let at_corner = (h, super::shifted_box(&bounds, axis, travel));
                            let mut there = theirs.iter();
                            there.all(|&s| slides_clear(backend, at_corner, s, on, false))
                        })
                    })
                })
        })
    }
}

/// Whether `body` moved along `axis` by `travel` is certified clear of `other` all the way
/// ([`super::continuous_slide_status`]).
fn slides_clear(
    backend: &mut impl GeometryBackend,
    (body, bounds): Solid,
    (other, its): Solid,
    (axis, travel): ([f64; 3], f64),
    excused: bool,
) -> bool {
    super::continuous_slide_status(
        backend,
        body,
        &bounds,
        other,
        &its,
        axis,
        travel,
        super::PRESS_FIT_ALLOWANCE,
        excused,
    ) == Status::Pass
}
