//! What is known of the mounting of one build, for the next one. With another value somewhere most
//! bodies still come off the way they did, but nobody has looked: these ways are for a picture that
//! does not jump, and never a proof.

use std::collections::{BTreeMap, BTreeSet};

use super::{Assembly, Group, Mounting, Mountings, Moved, Way};
use crate::{ChainStep, Scene, SourceRef};

/// Two ways whose directions are farther apart than that (the cosine) are not the same one.
const ALIKE: f64 = 0.9;

impl Mountings {
    /// The ways of `before`, which this is about, for the same bodies in `now`. None of them is
    /// checked, and there are no steps. A body that cannot be told for certain, or that the
    /// connectors hold in another way now, is not in it, nor is what goes onto it: for those
    /// [`super::Explosion`] takes the connectors. `None` when nothing is left.
    pub fn carried(&self, before: &Scene, now: &Scene) -> Option<Mountings> {
        let again = found_again(before, now);
        let ways = |a: &Assembly| self.ways_for(a, before, &again);
        let assemblies: Vec<Mounting> = now.assemblies.iter().filter_map(ways).collect();
        (!assemblies.is_empty()).then_some(Mountings {
            nodes: now.nodes.len() as u32,
            assemblies,
        })
    }

    fn ways_for(
        &self,
        now: &Assembly,
        before: &Scene,
        again: &BTreeMap<u32, u32>,
    ) -> Option<Mounting> {
        let base = now.ways.first()?.node;
        let same_base = |a: &&Assembly| {
            let was = a.ways.first().and_then(|w| again.get(&w.node));
            was == Some(&base)
        };
        let was = before.assemblies.iter().find(same_base)?;
        let known = self.proven(was.node)?;

        let held =
            |a: &Assembly| -> BTreeMap<u32, Way> { a.ways.iter().map(|w| (w.node, *w)).collect() };
        let (held_before, held_now) = (held(was), held(now));
        let stays = |node: u32| {
            let same = *again.get(&node)?;
            let (was, is) = (held_before.get(&node)?, held_now.get(&same)?);
            held_alike(was, is, again).then_some(same)
        };
        let mut taken: BTreeMap<u32, u32> = BTreeMap::new();
        let mut ways: Vec<Way> = Vec::new();
        for w in &known.ways {
            let way = stays(w.node).and_then(|node| on_the_same(w, node, &taken));
            match way {
                Some(way) => {
                    taken.insert(w.node, way.node);
                    ways.push(way);
                }
                // All else stands on the first.
                None if ways.is_empty() => return None,
                None => {}
            }
        }
        let group = |w: &Way| {
            let bodies = &was.groups.iter().find(|g| g.node == w.node)?.bodies;
            let bodies = bodies.iter().map(|b| taken.get(b).copied());
            let bodies = bodies.collect::<Option<BTreeSet<u32>>>()?;
            let same = |g: &&Group| g.bodies.iter().copied().collect::<BTreeSet<u32>>() == bodies;
            on_the_same(w, now.groups.iter().find(same)?.node, &taken)
        };
        let home = |h: &Moved| {
            let node = *taken.get(&h.node)?;
            Some(Moved { node, ..*h })
        };
        Some(Mounting {
            assembly: now.node,
            group_ways: known.group_ways.iter().filter_map(group).collect(),
            homes: known.homes.iter().filter_map(home).collect(),
            ways,
            ..Mounting::default()
        })
    }
}

/// `way` for this `node`, if what it goes onto is `taken` over too.
fn on_the_same(way: &Way, node: u32, taken: &BTreeMap<u32, u32>) -> Option<Way> {
    let on = |body: Option<u32>| match body {
        None => Some(None),
        Some(body) => taken.get(&body).copied().map(Some),
    };
    Some(Way {
        node,
        onto: on(way.onto)?,
        bench: on(way.bench)?,
        checked: false,
        ..*way
    })
}

/// Whether the connectors say the same of a body in both builds: it is on the same one, and comes
/// off about the same way.
fn held_alike(was: &Way, is: &Way, again: &BTreeMap<u32, u32>) -> bool {
    let onto = was.onto.map(|o| again.get(&o).copied());
    let out = match (was.out, is.out) {
        (Some(a), Some(b)) => (0..3).map(|k| a[k] * b[k]).sum::<f64>() >= ALIKE,
        (a, b) => a.is_none() && b.is_none(),
    };
    onto == is.onto.map(Some) && out
}

/// Which mounted body of `now` is which of `before`: made at the same place of the source, in the
/// same call and pass of a loop. Several from one place come in the same order, but only if they are
/// as many as before. Names do not help: they count ("bolt-2"), so with one bolt less they are those
/// of other bolts.
fn found_again(before: &Scene, now: &Scene) -> BTreeMap<u32, u32> {
    if edited(before, now) {
        return BTreeMap::new();
    }
    let mut now = made(now);
    let pairs = made(before).into_iter().filter_map(|(place, was)| {
        let is = now.remove(&place)?;
        (was.len() == is.len()).then(|| was.into_iter().zip(is))
    });
    pairs.flatten().collect()
}

/// Whether the source is another one. Then its lines are too, and what is made on one of them now may
/// be what was made on the one above. Other values add places or take some away, but not both.
fn edited(before: &Scene, now: &Scene) -> bool {
    let [before, now] = [before, now].map(|s| {
        let chain = s
            .nodes
            .iter()
            .flat_map(|n| &n.chain)
            .map(|step| match step {
                ChainStep::Call { at, .. } | ChainStep::Loop { at, .. } => at,
            });
        let places = s.nodes.iter().filter_map(|n| n.source.as_ref());
        places.chain(chain).collect::<BTreeSet<&SourceRef>>()
    });
    !before.is_subset(&now) && !now.is_subset(&before)
}

type Place<'s> = (Option<u32>, Option<&'s SourceRef>, Vec<ChainStep>);

/// The mounted bodies by where the source makes them.
fn made(scene: &Scene) -> BTreeMap<Place<'_>, Vec<u32>> {
    let ways = scene.assemblies.iter().flat_map(|a| &a.ways);
    let bodies: BTreeSet<u32> = ways.map(|w| w.node).collect();
    let mut made: BTreeMap<Place<'_>, Vec<u32>> = BTreeMap::new();
    for body in bodies {
        let Some(node) = scene.nodes.get(body as usize) else {
            continue;
        };
        let mut chain = node.chain.clone();
        for step in &mut chain {
            // It can follow the values.
            if let ChainStep::Loop { value, .. } = step {
                *value = None;
            }
        }
        let place = (node.copy, node.source.as_ref(), chain);
        made.entry(place).or_default().push(body);
    }
    made
}
