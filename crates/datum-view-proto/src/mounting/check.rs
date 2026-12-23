//! What is refused when it arrives, so that whoever uses it need not look again.

use std::collections::{BTreeMap, BTreeSet};

use super::pose::likeness;
use super::{
    Apart, ApartWhy, Arrangement, Assembly, Mounting, Mountings, Moved, Pose, Step, Track, Way,
    END_MM, MAX_KEYS, MAX_STEPS,
};
use crate::codec::bad;
use crate::ProtoError;

type Checked = Result<(), ProtoError>;

/// A unit vector or quaternion is as long as one to this.
const UNIT: f64 = 1e-6;

/// Nothing is farther from anything than this, mm.
const FARTHEST: f64 = 1e12;

fn need(holds: bool, what: &str) -> Checked {
    match holds {
        true => Ok(()),
        false => bad(what),
    }
}

fn near(v: &[f64; 3]) -> bool {
    v.iter().all(|x| x.abs() <= FARTHEST)
}

fn unit(v: &[f64]) -> bool {
    (v.iter().map(|x| x * x).sum::<f64>().sqrt() - 1.0).abs() <= UNIT
}

fn rigid(p: &Pose) -> bool {
    unit(&p.turn) && near(&p.shift)
}

/// Whether they are all nodes, each once and in order.
fn listed(nodes: impl IntoIterator<Item = u32>, count: usize) -> bool {
    let mut next = 0;
    nodes.into_iter().all(|n| {
        let fits = n >= next && (n as usize) < count;
        next = n.saturating_add(1);
        fits
    })
}

/// Whether they are all nodes, each once.
fn distinct(nodes: &[u32], count: usize) -> bool {
    let known: BTreeSet<u32> = nodes.iter().copied().collect();
    known.len() == nodes.len() && listed(known, count)
}

fn way(w: &Way, count: usize) -> bool {
    (w.node as usize) < count && near(&w.first) && w.out.is_none_or(|out| unit(&out))
}

/// The bodies of an assembly, in order.
fn bodies(ways: &[Way], count: usize) -> Result<BTreeSet<u32>, ProtoError> {
    // Each with what it was put together with.
    let mut before: BTreeMap<u32, Option<u32>> = BTreeMap::new();
    for w in ways {
        need(way(w, count), "the way of a body")?;
        need(
            w.onto.is_none_or(|o| before.contains_key(&o)),
            "what a body goes onto",
        )?;
        // On the bench there is only what is put together there.
        let with = |b: u32| {
            let mut up = std::iter::successors(w.onto, |o| before.get(o).copied().flatten());
            up.any(|o| o == b)
        };
        need(w.bench.is_none_or(with), "what a body is put together with")?;
        let twice = before.insert(w.node, w.bench).is_some();
        need(!twice, "a body that is there twice")?;
    }
    Ok(before.into_keys().collect())
}

impl Assembly {
    pub(crate) fn check(&self, count: usize) -> Checked {
        need((self.node as usize) < count, "an assembly's node")?;
        let bodies = bodies(&self.ways, count)?;
        need(!bodies.is_empty(), "the number of an assembly's bodies")?;
        need(listed_once(&self.groups), "a body of two groups")?;
        for g in &self.groups {
            let own = distinct(&g.bodies, count) && g.bodies.iter().all(|b| bodies.contains(b));
            need((g.node as usize) < count && own, "a group's bodies")?;
        }
        need(distinct(&self.references, count), "a reference's node")
    }
}

fn listed_once(groups: &[super::Group]) -> bool {
    let mut seen = BTreeSet::new();
    groups
        .iter()
        .flat_map(|g| &g.bodies)
        .all(|b| seen.insert(b))
}

impl Mountings {
    /// Whether all of it can be shown. Reading one from the wire asks this too.
    pub fn check(&self) -> Checked {
        let mut seen = BTreeSet::new();
        for m in &self.assemblies {
            need(seen.insert(m.assembly), "an assembly that is there twice")?;
            m.check(self.nodes as usize)?;
        }
        Ok(())
    }
}

impl Mounting {
    /// `count`: the nodes of its scene. Every body comes exactly once, goes on from where it was
    /// left, and after the last step it is where the scene has it. So does a reference that comes
    /// with a step.
    pub fn check(&self, count: usize) -> Checked {
        need((self.assembly as usize) < count, "an assembly's node")?;
        let bodies = bodies(&self.ways, count)?;
        if let Some(none) = &self.no_order {
            let nothing = self.steps.is_empty()
                && bodies.is_empty()
                && self.group_ways.is_empty()
                && self.homes.is_empty();
            need(nothing, "steps without a proven order: their number")?;
            return need(distinct(&none.stuck, count), "a stuck body's node");
        }
        let steps = self.steps.len();
        need((1..=MAX_STEPS).contains(&steps), "the number of steps")?;
        let keys = |s: &Step| s.tracks.iter().map(|t| t.keys.len()).sum::<usize>();
        let keys: usize = self.steps.iter().map(keys).sum();
        need(keys <= MAX_KEYS, "the number of keys")?;
        for w in &self.group_ways {
            let onto = w.onto.is_none_or(|o| bodies.contains(&o));
            need(way(w, count) && onto, "the way of a group")?;
        }
        let references = self.steps.iter().flat_map(|s| &s.references);
        let references: Vec<u32> = references.copied().collect();
        let mounted = references.iter().any(|r| bodies.contains(r));
        need(
            distinct(&references, count) && !mounted,
            "a reference of a step",
        )?;
        moved(&self.homes, count)?;
        let known = |n: &u32| bodies.contains(n) || references.contains(n);
        need(
            self.homes.iter().all(|h| known(&h.node)),
            "where a body is mounted",
        )?;

        let mut there = BTreeSet::new();
        // Where the last track of each body has left it.
        let mut left: BTreeMap<u32, Pose> = BTreeMap::new();
        for step in &self.steps {
            for b in &step.brings {
                need(bodies.contains(b), "a body of a step")?;
                need(there.insert(*b), "a body that comes twice")?;
            }
            there.extend(&step.references);
            let comes: BTreeSet<u32> = step.comes().collect();
            let mut moving = BTreeSet::new();
            for track in &step.tracks {
                track.check()?;
                for n in &track.nodes {
                    need(there.contains(n), "a body that moves before it comes")?;
                    need(moving.insert(*n), "a body with two ways at once")?;
                    // One that was there cannot begin somewhere else. Its home is the same for
                    // both, so that makes no difference.
                    let was = left.insert(*n, track.at(1.0)).unwrap_or(Pose::STILL);
                    let jump = was.inverse().then(&track.at(0.0));
                    let goes_on = comes.contains(n) || jump.is_near(END_MM, UNIT);
                    need(goes_on, "the place a body goes on from")?;
                }
            }
        }
        need(bodies.is_subset(&there), "a body that never comes")?;
        let ends: BTreeMap<u32, Pose> = self.motions(steps - 1, 1.0);
        let home = ends.values().all(|p| p.is_near(END_MM, UNIT));
        need(home, "the place of a body after the last step")
    }
}

impl Track {
    /// Whether two keys are the same place.
    fn same(&self, a: &super::Key, b: &super::Key) -> bool {
        let [a, b] = [a, b].map(|k| Pose::about(self.pivot, k.pose.turn, k.pose.shift));
        a.inverse().then(&b).is_near(END_MM, UNIT)
    }

    fn check(&self) -> Checked {
        need(!self.keys.is_empty(), "the number of keys")?;
        let pivot = near(&self.pivot);
        need(
            pivot && self.keys.iter().all(|k| rigid(&k.pose)),
            "a key's pose",
        )?;
        let mut before = 0.0;
        let in_order = self.keys.iter().all(|k| {
            let fits = (before..=1.0).contains(&k.at);
            before = k.at;
            fits
        });
        need(in_order, "a key's moment")?;
        let mut pairs = self.keys.windows(2);
        let still = pairs.all(|k| k[0].at < k[1].at || self.same(&k[0], &k[1]));
        need(still, "a key's moment, which is another's too: its pose")?;
        let quarter = std::f64::consts::FRAC_1_SQRT_2 - UNIT;
        let far = |k: &[super::Key]| likeness(k[0].pose.turn, k[1].pose.turn) >= quarter;
        need(self.keys.windows(2).all(far), "the turn between two keys")
    }
}

fn moved(all: &[Moved], count: usize) -> Checked {
    let fits = listed(all.iter().map(|m| m.node), count);
    need(fits && all.iter().all(|m| rigid(&m.pose)), "a moved body")
}

impl Arrangement {
    /// Whether it can be drawn. `count`: the nodes of its scene.
    pub fn check(&self, count: usize) -> Checked {
        moved(&self.moved, count)?;
        let known = [&self.hidden, &self.marked];
        let known = known.iter().all(|n| listed(n.iter().copied(), count));
        need(known, "a hidden or a marked body")
    }
}

impl Apart {
    /// Like [`Arrangement::check`].
    pub fn check(&self, count: usize) -> Checked {
        let share = |x: f64| (0.0..=1.0).contains(&x);
        match &self.why {
            ApartWhy::Explode { explode, .. } => need(share(explode.amount), "how far apart")?,
            ApartWhy::Step {
                assembly,
                step,
                of,
                done,
                ..
            } => {
                need((*assembly as usize) < count, "an assembly's node")?;
                need(step < of && share(*done), "a step")?;
            }
        }
        self.arrangement.check(count)
    }
}
