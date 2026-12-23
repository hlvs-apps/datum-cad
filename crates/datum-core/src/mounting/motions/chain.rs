//! The chain of a ride: from a straight line beside the machine into its track.

use std::collections::BTreeMap;

use super::super::moves::{
    part_way, sampled, scale, shift, sub, Item, Key, Move, Samples, Vec3, Wait,
};
use super::{norm, rolled_in, Motions};
use crate::assembly::Transform;
use crate::insertion::HardwareStep;
use crate::ride::RideSetup;
use crate::ride_assembly::{straight, ChainInto, ChainWay, LinkWay};
use crate::ride_motion::{Carrier, ThreadedChain};
use crate::route::cross;

impl Motions<'_> {
    /// The open chain of ride `way.ride` into its track.
    pub fn chain(&self, way: &ChainWay) -> ChainMoves {
        match &way.into {
            ChainInto::Lowered(links) => {
                let moves = links.iter().map(|link| {
                    let items = self.with_hardware(&link.members, |h| h.bench);
                    Move::along(items, Some(link.out), [0.0; 3], vec![Transform::IDENTITY])
                });
                let mut moves: Vec<Move> = moves.collect();
                let bent = self.bent(way.ride, links).unwrap_or_default();
                for (m, (pivot, waits)) in moves.iter_mut().zip(bent) {
                    (m.pivot, m.waits) = (pivot, waits);
                }
                ChainMoves {
                    into: vec![moves],
                    on: None,
                }
            }
            ChainInto::Threaded {
                entry,
                out,
                travel,
                window,
            } => {
                let found = self.threaded_chain(way.ride, (*entry, *travel), *out, *window);
                found.unwrap_or_default()
            }
        }
    }

    /// The setup of a ride with the poses of its links in the assembly, two at least.
    fn ride(&self, ride: usize) -> Option<(RideSetup, Vec<Transform>)> {
        let setups = crate::ride::setups(self.design, self.graph);
        let setup = setups.into_iter().nth(ride)?.ok()?;
        let placed = setup.links.iter().map(|&l| self.solved.placement(l));
        let placed = placed.collect::<Option<Vec<Transform>>>()?;
        (placed.len() > 1).then_some((setup, placed))
    }

    /// From a straight line beside the machine over the track, bent there joint by joint until every
    /// one of the `links` is over its place: their pivots with where they are until then.
    fn bent(&self, ride: usize, links: &[LinkWay]) -> Option<Vec<(Vec3, Vec<Wait>)>> {
        /// When the line is out of the way, over the track, and bent: shares of the step.
        const LINE: [f64; 3] = [0.15, 0.35, 0.75];
        /// So many poses on the way there keep neighbours together to a few hundredths of a mm.
        const BENDS: usize = 64;
        let (setup, placed) = self.ride(ride)?;
        // Every joint but the open one, and how it is turned in the track.
        let joints = setup.joints.iter().skip(1).zip(placed.windows(2));
        let joints = joints.map(|(joint, pair)| {
            let before = pair[0].compose(&joint.prev_member_frame);
            let after = pair[1].compose(&joint.next_member_frame);
            (joint, before.inverse().compose(&after))
        });
        let joints: Vec<_> = joints.collect();
        let poses = |bent: f64| -> Vec<Transform> {
            let mut last = placed[0];
            let next = joints.iter().map(|(joint, turned)| {
                let turned = part_way([0.0; 3], &Transform::IDENTITY, turned, bent);
                let next = joint.next_member_frame.inverse();
                last = (last.compose(&joint.prev_member_frame)).compose(&turned.compose(&next));
                last
            });
            let at: Vec<Transform> = std::iter::once(placed[0]).chain(next).collect();
            // The one in the middle is held, and both ends come round.
            let held = placed[at.len() / 2].compose(&at[at.len() / 2].inverse());
            let motions = at.iter().zip(&placed);
            let motions = motions.map(|(a, p)| held.compose(a).compose(&p.inverse()));
            motions.collect()
        };
        let frames = placed.iter().zip(&setup.link_frames);
        let pivots: Vec<Vec3> = frames.map(|(p, f)| p.compose(f).trans).collect();
        let shares = (0..=BENDS).map(|i| i as f64 / BENDS as f64);
        let bends: Samples = shares.map(|t| (t, poses(t))).collect();
        let line = &bends.first()?.1;
        let mut at = line.iter().zip(&pivots).map(|(l, p)| l.apply(*p));
        let (first, second) = (at.next()?, at.next()?);
        let along = sub(second, first);
        let one_way = links.iter().all(|l| l.out == links[0].out);
        let beside = unit(cross(links.first()?.out, along))?;
        let waits = links.iter().map(|link| {
            let k = setup.links.iter().position(|l| link.members.contains(l))?;
            // Over the track is over each link's own place where that is not one way for all.
            let wait = |at: f64, pose: Transform, is_out: bool, is_beside: bool| Wait {
                at,
                pose,
                out: is_out.then(|| match one_way {
                    true => link.out,
                    false => pose.apply_dir(link.out),
                }),
                beside: is_beside.then_some(beside),
            };
            let [risen, over, bent] = LINE;
            let mut waits = vec![
                wait(0.0, line[k], false, true),
                wait(risen, line[k], true, true),
            ];
            let bends = bends.iter();
            waits.extend(bends.map(|(t, p)| wait(over + t * (bent - over), p[k], true, false)));
            Some((pivots[k], waits))
        });
        waits.collect()
    }

    /// The links put in at the entry one after the other, each pulled on along the track. Until then
    /// the chain is pulled on in a straight line beside the machine, and each goes over from there
    /// when it is next to the entry.
    fn threaded_chain(
        &self,
        ride: usize,
        held: (f64, f64),
        out: Option<Vec3>,
        window: (f64, f64),
    ) -> Option<ChainMoves> {
        let (setup, placed) = self.ride(ride)?;
        let chain = ThreadedChain::new(self.design, self.graph, self.solved, &setup, held)?;
        let movers = chain.movers();
        let up = |k: usize, pose: &Transform| {
            let z = placed[k].compose(&setup.link_frames[k]).z_axis();
            out.unwrap_or_else(|| pose.apply_dir(z))
        };
        // Before that a link is over the entry, as far out as it still has to go.
        let enters: BTreeMap<usize, f64> = (0..setup.links.len())
            .filter_map(|k| Some((k, chain.enters(k)?)))
            .collect();
        let poses = |phase: f64| -> Option<Vec<Transform>> {
            let now = chain.at(phase)?;
            let of = |(c, members, _): &(Carrier, Vec<usize>, Vec3)| {
                let first = *members.first()?;
                let Carrier::Link(k) = c else {
                    return now.get(first).copied();
                };
                let begin = *enters.get(k)?;
                if phase >= begin {
                    return now.get(first).copied();
                }
                let there = *chain.at(begin)?.get(first)?;
                let to_go = scale(up(*k, &there), begin - phase);
                Some(shift(to_go).compose(&there))
            };
            movers.iter().map(of).collect()
        };
        let pivots: Vec<Vec3> = movers.iter().map(|x| x.2).collect();
        let mut samples = sampled(&pivots, window, &poses)?;
        // (What the chain would be in the way of goes in after it.)
        let is_in = |h: &HardwareStep| h.bench || h.after < self.order.order.len();
        let items: Vec<Vec<Item>> = movers
            .iter()
            .map(|(_, members, _)| self.with_hardware(members, is_in))
            .collect();
        let links = movers.iter().filter(|x| matches!(x.0, Carrier::Link(_)));
        let home = vec![Transform::IDENTITY; movers.len()];
        let slack = samples.last()?.1.clone();
        // The first link needs as long to come as the others.
        let begins = window.0 - setup.chain.pitch;
        samples.insert(0, (begins, samples[0].1.clone()));
        // (The wheels turn the shorter way round to where it begins.)
        let turned = |stands: &[Transform], samples: &Samples, coming: usize| {
            let begins = samples.first().map(|x| x.1.clone()).unwrap_or_default();
            let both = stands.iter().zip(begins).skip(coming);
            both.map(|(a, b)| vec![*a, b]).collect::<Vec<_>>()
        };
        let before = turned(&home, &samples, links.count());
        let mut into = rolled_in(&items, &pivots, before, samples);
        let mover_of = |k: usize| movers.iter().position(|x| x.0 == Carrier::Link(k));
        let track = Track {
            setup: &setup,
            placed: &placed,
            window: (begins, window.1),
            enters: &enters,
            at: &|k, phase| Some(poses(phase)?[mover_of(k)?]),
            up: &up,
        };
        for (k, waits, entry) in track.out_of_the_line()? {
            let link = into.last_mut()?.get_mut(mover_of(k)?)?;
            link.way.retain(|key| key.at > entry.at + 1e-9);
            link.way.insert(0, entry);
            link.from = waits.last()?.out;
            link.waits = waits;
        }
        // Closed and tensioned it is certified all the way round.
        let run = chain.on();
        let closed = |phase: f64| {
            let now = chain.closed(phase)?;
            let of = |(_, members, _): &(Carrier, Vec<usize>, Vec3)| now.get(*members.first()?);
            movers.iter().map(|x| of(x).copied()).collect()
        };
        let mut samples = sampled(&pivots, run, &closed)?;
        samples.last_mut()?.1 = home;
        let before = turned(&slack, &samples, 0);
        let on = rolled_in(&items, &pivots, before, samples);
        let far = (run.1 - run.0).abs();
        Some(ChainMoves {
            into,
            on: Some((far, on)),
        })
    }
}

/// The track a chain is put into link after link.
struct Track<'a> {
    setup: &'a RideSetup,
    placed: &'a [Transform],
    /// Joint 0's phase when the first link leaves the line, and at the end of it.
    window: (f64, f64),
    /// Joint 0's phase when each link is in at the entry.
    enters: &'a BTreeMap<usize, f64>,
    /// Where a link is by then or later, and which way it came in.
    at: &'a dyn Fn(usize, f64) -> Option<Transform>,
    up: &'a dyn Fn(usize, &Transform) -> Vec3,
}

impl Track<'_> {
    /// Every link in the order they enter: where it is until it is over the entry, and where its way
    /// in the track begins.
    fn out_of_the_line(&self) -> Option<Vec<(usize, Vec<Wait>, Key)>> {
        let Track { setup, placed, .. } = self;
        let (begins, ends) = self.window;
        let time = |phase: f64| (phase - begins) / (ends - begins);
        let mut in_turn: Vec<(f64, usize)> = self.enters.iter().map(|(k, at)| (*at, *k)).collect();
        in_turn.sort_by(|a, b| a.0.total_cmp(&b.0));

        // The line is along the track where the links go in, and is pulled on like the chain in it.
        let (first, head) = *in_turn.first()?;
        let at_entry = (self.at)(head, first)?;
        let link = at_entry.compose(&placed[head]);
        let along = link.compose(&setup.link_frames[head]);
        let along = along.apply_dir([1.0, 0.0, 0.0]);
        let beside = unit(cross((self.up)(head, &at_entry), along))?;
        let line = straight(setup, placed[0]);
        let own = |k: usize| line[k].compose(&placed[k].inverse());
        // So that the head comes next to the entry when it goes over.
        let to_line = shift(scale(along, -setup.chain.pitch))
            .compose(&at_entry)
            .compose(&own(head).inverse());

        let mut leaves = begins;
        let links = in_turn.into_iter().map(|(at, k)| {
            let in_line = |phase: f64| Wait {
                at: time(phase),
                pose: shift(scale(along, phase - begins)).compose(&to_line.compose(&own(k))),
                out: None,
                beside: Some(beside),
            };
            // (The last one stays over the entry until the chain is closed.)
            let there = at.min(ends);
            let over = |share: f64, is_beside: bool| {
                let pose = (self.at)(k, at)?;
                Some(Wait {
                    at: time(leaves + share * (there - leaves)),
                    pose,
                    out: Some((self.up)(k, &pose)),
                    beside: is_beside.then_some(beside),
                })
            };
            let mut waits = vec![in_line(begins)];
            waits.extend((leaves > begins).then(|| in_line(leaves)));
            waits.extend([over(0.35, true)?, over(0.65, false)?]);
            let entry = Key {
                at: time(there),
                pose: (self.at)(k, there)?,
            };
            leaves = there;
            Some((k, waits, entry))
        });
        links.collect()
    }
}

fn unit(v: Vec3) -> Option<Vec3> {
    let length = norm(v);
    (length > 1e-9).then(|| scale(v, 1.0 / length))
}

/// How a ride's chain goes into its track.
#[derive(Default)]
pub(in crate::mounting) struct ChainMoves {
    pub into: Vec<Vec<Move>>,
    /// How far (mm) and how it runs on to its place once it is closed, where it was closed
    /// somewhere else.
    pub on: Option<(f64, Vec<Vec<Move>>)>,
}
