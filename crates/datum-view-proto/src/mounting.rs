//! How an assembly goes together and how it comes apart: what the server knows of it, and where
//! every body stands at any moment. The viewer, the pictures for the agent and the exploded sheet
//! all ask here, so they all show the same.
//!
//! ```text
//! Scene::assemblies   ways along the connectors ─┐
//!                                                ├─► Explosion ─► at(amount) ─┐
//! Mounting            the checked ways ──────────┘                            ├─► Arrangement
//!                     steps, tracks ────────────────► pose_at(step, u) ───────┘
//! ```
//!
//! A "body" is what moves as one: a part, a bolt, a washer, a nut, a spring. It is named by its
//! node, and everything below that node goes with it.

mod carry;
mod check;
mod explode;
mod pose;

use std::collections::{BTreeMap, BTreeSet};

use serde::{Deserialize, Serialize};

pub use explode::{clear_along, clear_beyond, explode, Explosion, GROUPS_APART};
pub use pose::Pose;

use crate::{NodeRole, ProtoError, Scene};

/// The most steps the mounting of one assembly may have.
pub const MAX_STEPS: usize = 20_000;

/// The most keys all of them together may have.
pub const MAX_KEYS: usize = 200_000;

/// How far (mm) a body may be from its place after the last step.
pub const END_MM: f64 = 1e-3;

// ---------------------------------------------------------------------------
// In the scene
// ---------------------------------------------------------------------------

/// One emitted assembly of more than one body.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Assembly {
    /// The group all of it is below.
    pub node: u32,
    /// Every body that is mounted: the base first, each after the one it goes onto. These ways
    /// are read off the connectors, nothing has checked them.
    pub ways: Vec<Way>,
    /// The groups the source makes, each of more than one body and none of all of them. Without
    /// one there is nothing to move apart but parts.
    pub groups: Vec<Group>,
    /// What stands there and is not mounted (`reference(…)`).
    pub references: Vec<u32>,
}

/// A group of the source. A group within a group is part of the outer one.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Group {
    pub node: u32,
    /// Its bodies, and the bolts, nuts and springs between two of them.
    pub bodies: Vec<u32>,
}

/// Which way a body comes off; it goes in the other way round.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Way {
    /// The body, or the group in [`Mounting::group_ways`].
    pub node: u32,
    /// The body it goes onto, and moves along with. `None` for the base, and for one that
    /// nothing connects to a body before it.
    pub onto: Option<u32>,
    /// By this much first, where the way out has a corner; mm.
    #[serde(default, skip_serializing_if = "is_nothing")]
    pub first: [f64; 3],
    /// Then straight on in this direction. `None` for the base, and for one that is of a piece
    /// with `onto` and never leaves it. One without either goes away from the others.
    pub out: Option<[f64; 3]>,
    /// The body it was put together with on the bench, before that went in with all that was on it:
    /// the first one of such a group. That goes the way of the group, and has no `bench` itself
    /// unless its group was put onto another one there.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bench: Option<u32>,
    /// datum has checked that it goes in this way.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub checked: bool,
}

fn is_nothing(v: &[f64; 3]) -> bool {
    *v == [0.0; 3]
}

// ---------------------------------------------------------------------------
// The mounting
// ---------------------------------------------------------------------------

/// The answer to [`crate::Query::Mounting`]: every assembly of the scene. Reading one checks it
/// ([`Mounting::check`]).
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "Unchecked")]
pub struct Mountings {
    /// How many nodes the scene has that it is about.
    pub nodes: u32,
    /// One for each of [`Scene::assemblies`], in the same order.
    pub assemblies: Vec<Mounting>,
}

#[derive(Deserialize)]
struct Unchecked {
    nodes: u32,
    assemblies: Vec<Mounting>,
}

impl TryFrom<Unchecked> for Mountings {
    type Error = ProtoError;

    fn try_from(raw: Unchecked) -> Result<Self, ProtoError> {
        let Unchecked { nodes, assemblies } = raw;
        let out = Mountings { nodes, assemblies };
        out.check()?;
        Ok(out)
    }
}

impl Mountings {
    pub fn of(&self, assembly: u32) -> Option<&Mounting> {
        self.assemblies.iter().find(|m| m.assembly == assembly)
    }

    /// The same, if it has an order.
    pub fn proven(&self, assembly: u32) -> Option<&Mounting> {
        self.of(assembly)
            .filter(|m| m.no_order.is_none() && !m.ways.is_empty())
    }

    /// Whether it is about this scene: it answers for every assembly, and an order brings in all
    /// that is mounted there. A body it does not know would be away in every step and never come.
    /// What it shows besides is a reference there.
    pub fn fits(&self, scene: &Scene) -> bool {
        let bodies = |ways: &[Way]| ways.iter().map(|w| w.node).collect::<BTreeSet<u32>>();
        let whole = |a: &Assembly| {
            let known = self.of(a.node);
            known.is_some_and(|m| {
                let mut references = m.steps.iter().flat_map(|s| &s.references);
                m.no_order.is_some()
                    || bodies(&m.ways) == bodies(&a.ways)
                        && references.all(|r| a.references.contains(r))
            })
        };
        self.nodes as usize == scene.nodes.len() && scene.assemblies.iter().all(whole)
    }
}

/// How one assembly is mounted: the order datum has proven, or why there is none. Then there are
/// neither steps nor ways: what was not checked is not shown as a way to build it.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Mounting {
    /// [`Assembly::node`].
    pub assembly: u32,
    pub no_order: Option<NoOrder>,
    /// As [`Assembly::ways`], in the order they are mounted and along the ways they go in.
    pub ways: Vec<Way>,
    /// The groups of the source that go in as one.
    pub group_ways: Vec<Way>,
    /// Where bodies are while they are mounted, if not where the scene has them: the assembly is
    /// put together in another pose, and its last step is the travel to this one.
    pub homes: Vec<Moved>,
    pub steps: Vec<Step>,
    /// What datum has checked for it, in a few words each (`the way in of every part`), and what
    /// it has not (`joints`).
    pub checked: Vec<String>,
    pub not_checked: Vec<String>,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct NoOrder {
    pub why: String,
    /// The bodies that cannot go in.
    pub stuck: Vec<u32>,
}

/// One step of the mounting.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Step {
    /// What to do, in the words of `datum assembly`.
    pub text: String,
    /// The bodies that are there from this step on. Every body comes exactly once.
    pub brings: Vec<u32>,
    /// Those of [`Assembly::references`] that are there from this step on, the first that fixes
    /// something to them: it would end in empty air without. They are not what the step is about,
    /// but may be on a body and move with it. The others come when the last step is done.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub references: Vec<u32>,
    /// What moves, all at the same time. A body stays where its last track left it, and its next
    /// one begins there; only when it comes it may begin anywhere.
    pub tracks: Vec<Track>,
}

impl Step {
    /// What moves in it or comes with it, references too.
    fn moves(&self) -> impl Iterator<Item = u32> + '_ {
        let moved = self.tracks.iter().flat_map(|t| &t.nodes);
        self.brings.iter().chain(moved).copied()
    }

    /// What is there from it on.
    fn comes(&self) -> impl Iterator<Item = u32> + '_ {
        self.brings.iter().chain(&self.references).copied()
    }
}

/// How bodies move together during a step.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Track {
    pub nodes: Vec<u32>,
    /// The point they turn about, mm.
    pub pivot: [f64; 3],
    /// In the order of time. From one to the next they turn the shorter way round and shift in a
    /// straight line; a quarter turn is the most between two, so five turns of a screw stay five.
    pub keys: Vec<Key>,
}

/// Where the bodies of a [`Track`] are at one moment, seen from where they are when mounted: first
/// turned about the pivot, then shifted.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Key {
    /// When, from 0, the beginning of the step, to 1, its end.
    pub at: f64,
    #[serde(flatten)]
    pub pose: Pose,
}

impl Track {
    /// Where its bodies are at the moment `u`. Before the first key as in the first, after the
    /// last as in the last.
    pub fn at(&self, u: f64) -> Pose {
        let next = self.keys.partition_point(|k| k.at <= u);
        let pose = match (
            next.checked_sub(1).map(|i| self.keys[i]),
            self.keys.get(next),
        ) {
            (Some(a), Some(b)) => a.pose.toward(&b.pose, (u - a.at) / (b.at - a.at)),
            (Some(k), None) => k.pose,
            (None, Some(k)) => k.pose,
            (None, None) => return Pose::STILL,
        };
        Pose::about(self.pivot, pose.turn, pose.shift)
    }
}

// ---------------------------------------------------------------------------
// One moment
// ---------------------------------------------------------------------------

/// How the bodies stand at one moment, as far as that is not as the scene has them.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Arrangement {
    /// Ascending by node.
    pub moved: Vec<Moved>,
    /// Not there yet, ascending.
    pub hidden: Vec<u32>,
    /// What the step is about, ascending.
    pub marked: Vec<u32>,
}

/// A body away from its place, with everything below its node.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Moved {
    pub node: u32,
    pub pose: Pose,
}

impl Arrangement {
    /// Whether anything is away from its place. Where a face or an edge lies in the picture is
    /// then not where it is in the design.
    pub fn displaces(&self) -> bool {
        !self.moved.is_empty()
    }

    /// Where `node` itself was moved to; [`Self::by_node`] knows about those above it too.
    pub fn pose(&self, node: u32) -> Option<&Pose> {
        let at = self.moved.binary_search_by_key(&node, |m| m.node).ok()?;
        Some(&self.moved[at].pose)
    }

    /// For every node of the scene where it was moved to, itself or one above it.
    pub fn by_node(&self, scene: &Scene) -> Vec<Option<Pose>> {
        scene.nearest(|n| self.pose(n).copied())
    }

    /// On the way to another one, from 0 to 1: the poses glide, what is hidden and marked is
    /// already as there.
    pub fn toward(&self, to: &Arrangement, t: f64) -> Arrangement {
        if t >= 1.0 {
            return to.clone();
        }
        let all: BTreeSet<u32> = (self.moved.iter().chain(&to.moved))
            .map(|m| m.node)
            .collect();
        let of = |a: &Arrangement, node| a.pose(node).copied().unwrap_or(Pose::STILL);
        let moved = all.into_iter().map(|node| Moved {
            node,
            pose: of(self, node).toward(&of(to, node), t),
        });
        Arrangement {
            moved: moved.filter(|m| !m.pose.is_still()).collect(),
            hidden: to.hidden.clone(),
            marked: to.marked.clone(),
        }
    }
}

/// How everything stands during step `step` (from 0) of a mounting, at the moment `u` from 0 to 1.
/// A step past the last is the last. What is not in yet is hidden, and so is all that does not
/// belong to this assembly. A reference comes with the step that first fixes something to it
/// ([`Step::references`]), else when the last step is done; it is never marked.
pub fn pose_at(scene: &Scene, mounting: &Mounting, step: usize, u: f64) -> Arrangement {
    let Some(last) = mounting.steps.len().checked_sub(1) else {
        return Arrangement::default();
    };
    let step = step.min(last);
    let u = if u.is_nan() { 0.0 } else { u.clamp(0.0, 1.0) };
    let done = step == last && u >= 1.0;

    let steps = &mounting.steps[..=step];
    let mut there: BTreeSet<u32> = steps.iter().flat_map(Step::comes).collect();
    let references: BTreeSet<u32> = (steps.iter().flat_map(|s| &s.references))
        .copied()
        .collect();
    let marked: BTreeSet<u32> = mounting.steps[step].moves().collect();
    // At its end everything is where the scene has it, to the last digit.
    let moved = match done {
        true => Vec::new(),
        false => (mounting.motions(step, u).into_iter())
            .filter(|(node, pose)| there.contains(node) && !pose.is_still())
            .map(|(node, pose)| Moved { node, pose })
            .collect(),
    };
    if done {
        let own = scene
            .assemblies
            .iter()
            .find(|a| a.node == mounting.assembly);
        there.extend(own.into_iter().flat_map(|a| &a.references));
    }
    let known = scene.nearest(|n| there.contains(&n).then_some(()));
    let hidden = scene.bodies().filter(|n| known[*n as usize].is_none());
    Arrangement {
        moved,
        hidden: hidden.collect(),
        marked: marked.difference(&references).copied().collect(),
    }
}

impl Mounting {
    /// Every body where it comes from: so much room its steps take.
    pub fn beginnings(&self) -> Arrangement {
        let mut from: BTreeMap<u32, Pose> = BTreeMap::new();
        for s in &self.steps {
            for track in &s.tracks {
                let pose = track.at(0.0);
                let come = s.comes().filter(|n| track.nodes.contains(n));
                from.extend(come.map(|n| (n, pose)));
            }
        }
        let from = self.seen_from_home(from).into_iter();
        let moved = from.map(|(node, pose)| Moved { node, pose });
        Arrangement {
            moved: moved.filter(|m| !m.pose.is_still()).collect(),
            ..Arrangement::default()
        }
    }

    /// Where every body with a track or another home is, seen from where the scene has it.
    fn motions(&self, step: usize, u: f64) -> BTreeMap<u32, Pose> {
        let mut out: BTreeMap<u32, Pose> = BTreeMap::new();
        for (i, s) in self.steps.iter().enumerate().take(step + 1) {
            for track in &s.tracks {
                let pose = track.at(if i == step { u } else { 1.0 });
                out.extend(track.nodes.iter().map(|n| (*n, pose)));
            }
        }
        self.seen_from_home(out)
    }

    /// The same motions, seen from where the scene has the bodies and not from where they are
    /// mounted.
    fn seen_from_home(&self, mut motions: BTreeMap<u32, Pose>) -> BTreeMap<u32, Pose> {
        for home in &self.homes {
            let motion = motions.get(&home.node).copied().unwrap_or(Pose::STILL);
            motions.insert(home.node, home.pose.then(&motion));
        }
        motions
    }
}

// ---------------------------------------------------------------------------
// What a view shows, and what the agent asks for
// ---------------------------------------------------------------------------

/// What is moved apart.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Units {
    /// Everything at once.
    #[default]
    Parts,
    /// First the groups of the source, in the first half of the way; then they open.
    Groups,
}

/// How far the assemblies are pulled apart.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Explode {
    /// From 0, assembled, to 1.
    pub amount: f64,
    pub by: Units,
}

/// How much datum knows of the ways in an explosion.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Standing {
    /// Read off the connectors, and nobody has looked further yet.
    #[default]
    NotChecked,
    /// Those of an earlier build with other values ([`Mountings::carried`]). Nobody has looked yet
    /// whether they still hold.
    Earlier,
    /// Everything leaves the way it goes in.
    Proven,
    /// Not everything does: there is no mounting order, or a group does not go in as one.
    NotProven,
}

/// What [`crate::Layout`] asks for.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "show", rename_all = "snake_case")]
pub enum ApartSpec {
    Explode(Explode),
    /// The end of step `step` (from 0) of the mounting of this assembly ([`Assembly::node`]).
    Step {
        assembly: u32,
        step: u32,
    },
}

/// Why the bodies stood as they did in a [`crate::ViewState`], and how: enough to draw it again
/// and to say so, without looking for the mounting order a second time.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Apart {
    pub why: ApartWhy,
    pub arrangement: Arrangement,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "show", rename_all = "snake_case")]
pub enum ApartWhy {
    Explode {
        explode: Explode,
        standing: Standing,
    },
    Step {
        assembly: u32,
        /// From 0, of so many.
        step: u32,
        of: u32,
        /// How far it was, from 0 to 1.
        done: f64,
        /// [`Step::text`].
        text: String,
    },
}

impl Scene {
    /// The nodes of its parts, bolts, nuts and springs.
    pub fn bodies(&self) -> impl Iterator<Item = u32> + '_ {
        let all = (0u32..).zip(&self.nodes);
        all.filter(|(_, n)| n.role == NodeRole::Part)
            .map(|(i, _)| i)
    }

    /// For every node what `known` says of it, or of the nearest one above it that it knows.
    pub fn nearest<T: Copy>(&self, known: impl Fn(u32) -> Option<T>) -> Vec<Option<T>> {
        let mut out: Vec<Option<T>> = Vec::with_capacity(self.nodes.len());
        for (i, n) in (0u32..).zip(&self.nodes) {
            let above = n
                .parent
                .and_then(|p| out.get(p as usize).copied().flatten());
            out.push(known(i).or(above));
        }
        out
    }
}
