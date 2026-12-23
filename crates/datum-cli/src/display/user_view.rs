//! What the user saw when they clicked: one picture per pick of a message, from the camera of
//! that click, with what they picked in colours nothing else has, and one of a build that they
//! measured on when no other shows it.
//!
//! The pictures of one message are coloured together, so the same thing has the same colour in
//! all of them, also when a rebuild lies between two clicks and it is found again ([`same`]).

use std::collections::{BTreeMap, BTreeSet};
use std::ops::Range;
use std::sync::Arc;

use datum_view_proto::{
    ColorBy, Face, MeasureContext, NodeRole, PickContext, PickScope, Scene, SectionPlane,
    ViewState, ViewerMessage,
};

use super::paint::{hex, Canvas, Rgb, LINE, NOTHING, PALETTE};
use super::raster::{Draw, Model, View};
use super::same;

/// What was picked, first pick first. Strong, and for nothing else.
const PICKS: [(&str, Rgb); 6] = [
    ("red", [224, 32, 32]),
    ("blue", [24, 80, 240]),
    ("green", [0, 140, 32]),
    ("magenta", [236, 32, 208]),
    ("orange", [255, 128, 0]),
    ("purple", [112, 24, 152]),
];

/// The other steps of a picked part.
const STEPS: [(&str, Rgb); 7] = [
    ("light yellow", [255, 244, 112]),
    ("light green", [164, 244, 148]),
    ("light blue", [144, 212, 255]),
    ("light pink", [255, 188, 224]),
    ("peach", [255, 216, 168]),
    ("lavender", [184, 172, 255]),
    ("mint", [132, 248, 220]),
];

/// Every other part.
const PARTS: [(&str, Rgb); 6] = [
    ("gray", [160, 160, 160]),
    ("tan", [188, 140, 88]),
    ("blue gray", [84, 126, 156]),
    ("sage green", [116, 156, 112]),
    ("brown", [112, 72, 40]),
    ("dusty rose", [188, 112, 128]),
];

/// Where the cut plane goes through material.
const CUT: (&str, Rgb) = ("dark gray", [78, 78, 78]);

/// The longer side of a picture, pixels: what a vision model takes without shrinking it.
const LONG: f64 = 1500.0;

/// Whom a face belongs to. Nodes and faces are, here and below, those of the picture's scene.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) enum Owner {
    /// The picks, from 0.
    Pick(usize),
    /// Another step of a part that something was picked in.
    Step(u32),
    Part(u32),
    /// The cut surfaces, of whatever part.
    Cut,
}

/// The pictures of a message.
pub(crate) struct Drawn {
    pub pictures: Vec<Result<Seen, NoPicture>>,
    /// The builds in them, in order.
    pub builds: Vec<u64>,
    /// What is in one of them and was not found in every other of these builds: its build and
    /// node. It may have another colour there.
    pub not_in_all: BTreeSet<(u64, u32)>,
}

/// One picture.
pub(crate) struct Seen {
    pub scene: Arc<Scene>,
    pub canvas: Canvas,
    /// The pixel that was clicked.
    pub clicked: Option<[usize; 2]>,
    /// The parts that are cut there and elsewhere in the picture, biggest cut first.
    pub cut: Vec<u32>,
    /// The part whose cut surface was clicked.
    pub on_cut_of: Option<u32>,
    /// What can be seen: the picks in their order, then the biggest first.
    pub legend: Vec<Entry>,
    /// Picks that are not in the picture.
    pub missing: Vec<(usize, Why)>,
    /// Picks that are in the picture, but the user could not see them.
    pub uncovered: Vec<(usize, Why)>,
    /// The measurements of the message whose line is in the picture, from 0.
    pub measured: Vec<usize>,
    /// What the step of the mounting is about, as far as it can be seen: with a thick outline.
    pub marked: Vec<u32>,
}

pub(crate) struct Entry {
    pub color: &'static str,
    pub hex: String,
    pub owner: Owner,
    /// The node it is; for the cut surfaces that of the first part.
    pub node: u32,
    /// The face it is, where a single one was picked.
    pub face: Option<u32>,
    pub pixels: u64,
    /// It is drawn wider than it is, or it could hardly be found.
    pub wider: bool,
    /// Others in this picture with the same colour.
    pub same_color_as: Vec<u32>,
}

/// Why a pick cannot be seen.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) enum Why {
    /// It was clicked on this other build, and the picture's has nothing that surely is the same.
    NotThere(u64),
    /// It was clicked on this other build, which is not kept any more: nobody can look for it.
    Gone(u64),
    /// Another pick is the same thing, or everything in it, and has the colour.
    Same(usize),
    HiddenByUser,
    /// The view shows a step of the mounting before it comes.
    NotInYet,
    CutAway,
    OutsideTheView,
    /// Its faces are seen from the side, or are smaller than a pixel.
    EdgeOn,
    /// No face of it is left in the finished part.
    Nothing,
    /// Behind these nodes: other parts, or other steps of its own part.
    Behind(Vec<u32>),
}

/// Why there is no picture for a pick.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum NoPicture {
    /// The geometry of this build is not kept any more.
    Gone(u64),
    /// The 3D view showed nothing yet.
    Empty,
}

/// A picture on its way.
struct Shot<'a> {
    scene: &'a Arc<Scene>,
    /// What each node is, by a number that is the same in every build.
    things: &'a [usize],
    model: Model<'a>,
    view: View,
    /// Every pick in this scene, or why it is not there.
    picks: Vec<Result<Place, Why>>,
    /// Per pixel, as [`Model::look`] gives it.
    shown: Vec<u32>,
    /// By the numbers in `shown`.
    owner: Vec<Owner>,
    /// What the user had hidden, by node.
    hidden_by_user: Vec<bool>,
    /// What the view marked, likewise.
    marked: Vec<bool>,
    pixels: BTreeMap<Owner, u64>,
    missing: Vec<(usize, Why)>,
    uncovered: Vec<(usize, Why)>,
}

/// Where a pick is in a scene.
#[derive(Clone, Copy)]
struct Place {
    node: u32,
    /// The single face that was picked.
    face: Option<u32>,
}

/// What a picture is of.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Moment {
    /// The click of this pick, from 0.
    Pick(usize),
    /// Nothing was picked: when the message was sent.
    Send,
    /// When this measurement was attached, from 0. No other picture shows the build it is of.
    Measured(usize),
}

/// What there are pictures of, and the build and the view of each.
pub(crate) fn moments(message: &ViewerMessage) -> Vec<(Moment, u64, Option<&ViewState>)> {
    let m = message;
    let mut out: Vec<_> = (m.picks.iter().enumerate())
        .map(|(i, p)| (Moment::Pick(i), p.generation, p.view.as_ref()))
        .collect();
    if out.is_empty() {
        out.push((Moment::Send, m.view.generation, Some(&m.view)));
    }
    for (i, d) in m.measurements.iter().enumerate() {
        // One of an earlier session is of a build nobody has any more, and a size has no line.
        let drawn = d.generation > 0 && !d.line.is_empty() && !displaced(d.view.as_ref());
        let shows_it = |(_, build, view): &(_, u64, Option<&ViewState>)| {
            *build == d.generation && !displaced(*view)
        };
        if drawn && !out.iter().any(shows_it) {
            out.push((Moment::Measured(i), d.generation, d.view.as_ref()));
        }
    }
    out
}

/// Whether the user saw parts away from their places. No measurement is drawn then: its line would
/// lead through places where nothing is.
pub(crate) fn displaced(view: Option<&ViewState>) -> bool {
    let apart = view.and_then(|v| v.apart.as_deref());
    apart.is_some_and(|a| a.arrangement.displaces())
}

/// Those pictures of `message` that are in `which`, counted from 0. `scenes` has the builds it
/// speaks of, as far as there are any left. `others`: draw everything the user saw, not only the
/// parts that were picked. Who measured has not picked what they measured, so there it all is
/// drawn anyway.
pub(crate) fn draw(
    message: &ViewerMessage,
    scenes: &BTreeMap<u64, Arc<Scene>>,
    others: bool,
    which: Range<usize>,
) -> Drawn {
    let things = same::things(scenes);
    let picks = &message.picks;
    let moments: Vec<_> = (moments(message).into_iter())
        .skip(which.start)
        .take(which.len())
        .collect();
    let shots: Vec<Result<Shot, NoPicture>> = (moments.iter())
        .map(|(moment, generation, view)| {
            let others = others || matches!(moment, Moment::Measured(_));
            if *generation == 0 && picks.is_empty() {
                return Err(NoPicture::Empty);
            }
            let gone = NoPicture::Gone(*generation);
            let scene = scenes.get(generation).ok_or(gone)?;
            let picks = (picks.iter()).map(|p| place(p, scene, scenes, &things));
            let view = view.ok_or(NoPicture::Empty)?;
            Shot::new(scene, &things[generation], view, picks.collect(), others)
                .ok_or(NoPicture::Empty)
        })
        .collect();

    let mut builds: Vec<u64> = (shots.iter().flatten())
        .map(|s| s.scene.generation)
        .collect();
    builds.sort_unstable();
    builds.dedup();
    let known: Vec<BTreeSet<usize>> = (builds.iter())
        .map(|b| things[b].iter().copied().collect())
        .collect();
    let mut not_in_all = BTreeSet::new();
    for shot in shots.iter().flatten() {
        for owner in shot.pixels.keys() {
            // Where a pick is not found is said with the pictures.
            if let Owner::Step(n) | Owner::Part(n) = owner {
                if !known.iter().all(|k| k.contains(&shot.things[*n as usize])) {
                    not_in_all.insert((shot.scene.generation, *n));
                }
            }
        }
    }

    let colors = Colors::new(shots.iter().flatten(), picks.is_empty());
    let pictures = (shots.into_iter().zip(&moments))
        .map(|(shot, (moment, ..))| {
            let pick = match moment {
                Moment::Pick(i) => picks.get(*i),
                _ => None,
            };
            shot.map(|s| s.paint(&colors, pick, &message.measurements))
        })
        .collect();
    Drawn {
        pictures,
        builds,
        not_in_all,
    }
}

/// Find a pick in `scene`, which may be of another build than it was clicked on.
fn place(
    p: &PickContext,
    scene: &Scene,
    scenes: &BTreeMap<u64, Arc<Scene>>,
    things: &BTreeMap<u64, Vec<usize>>,
) -> Result<Place, Why> {
    let Some(its_scene) = scenes.get(&p.generation) else {
        return Err(Why::Gone(p.generation));
    };
    let found = || {
        let thing = things[&p.generation].get(p.node as usize)?;
        let here = things[&scene.generation].iter().position(|t| t == thing)?;
        let node = u32::try_from(here).ok()?;
        let face = match p.scope {
            PickScope::Part | PickScope::Feature => None,
            PickScope::Face if p.generation == scene.generation => {
                Some((p.face_index).filter(|f| (*f as usize) < scene.faces.len())?)
            }
            PickScope::Face => Some(same::face(its_scene, p.face_index?, p.point, scene, node)?),
        };
        Some(Place { node, face })
    };
    found().ok_or(Why::NotThere(p.generation))
}

impl<'a> Shot<'a> {
    /// `None` when the view showed nothing.
    fn new(
        scene: &'a Arc<Scene>,
        things: &'a [usize],
        state: &ViewState,
        picks: Vec<Result<Place, Why>>,
        others: bool,
    ) -> Option<Self> {
        let view = View::new(state.camera.as_ref()?, size(state.size)?);
        let model = Model::new(scene);
        let apart = state.apart.as_deref().map(|a| &a.arrangement);
        let model = match apart {
            Some(arrangement) => model.standing(arrangement),
            None => model,
        };
        // As in the viewer: while parts are apart nothing is cut open.
        let cut = (state.section.as_ref()).filter(|_| !displaced(Some(state)));
        let nodes = scene.nodes.len();
        let below = |wanted: &dyn Fn(u32) -> bool| -> Vec<bool> {
            let mut out: Vec<bool> = Vec::with_capacity(nodes);
            for (n, i) in scene.nodes.iter().zip(0u32..) {
                let above = n.parent.is_some_and(|p| out[p as usize]);
                out.push(above || wanted(i));
            }
            out
        };
        let all_below = |some: &[u32]| {
            let some: BTreeSet<u32> = some.iter().copied().collect();
            below(&|n| some.contains(&n))
        };
        let hidden_by_user = all_below(&state.hidden_nodes);
        let not_in_yet = all_below(apart.map_or(&[], |a| &a.hidden));
        let marked = all_below(apart.map_or(&[], |a| &a.marked));
        let hidden: Vec<bool> = (hidden_by_user.iter().zip(&not_in_yet))
            .map(|(a, b)| *a || *b)
            .collect();

        // The pick a node belongs to: of one in the other the inner one, of equal ones the first.
        let mut picked: Vec<Option<usize>> = Vec::with_capacity(nodes);
        for (n, i) in scene.nodes.iter().zip(0u32..) {
            let is_it =
                |p: &Result<Place, Why>| matches!(p, Ok(p) if p.face.is_none() && p.node == i);
            let own = picks.iter().position(is_it);
            picked.push(own.or(n.parent.and_then(|p| picked[p as usize])));
        }
        // Everything below a picked group, or the part a pick is in.
        let about: Vec<u32> = (picks.iter().flatten())
            .map(|p| match scene.nodes[p.node as usize].role {
                NodeRole::Group => p.node,
                _ => model.body[p.node as usize],
            })
            .collect();
        let about = below(&|n| about.contains(&n));
        let by_step = picks.is_empty() && state.color_by == ColorBy::Feature;

        let mut owner: Vec<Owner> = (scene.faces.iter())
            .map(|f| {
                let n = f.node as usize;
                match picked[n] {
                    Some(i) => Owner::Pick(i),
                    None if about[n] || by_step => Owner::Step(f.node),
                    None => Owner::Part(model.body[n]),
                }
            })
            .collect();
        for (i, p) in picks.iter().enumerate().rev() {
            if let Some(face) = p.as_ref().ok().and_then(|p| p.face) {
                owner[face as usize] = Owner::Pick(i);
            }
        }
        // Who picks a whole part means what is inside it too.
        owner.extend((picked.iter()).map(|p| p.map_or(Owner::Cut, Owner::Pick)));

        let seen_by_user: Vec<Draw> = (scene.faces.iter().zip(&owner))
            .map(|(f, o)| match (hidden[f.node as usize], o) {
                (true, _) => Draw::No,
                (false, Owner::Pick(_)) => Draw::First,
                (false, _) => Draw::Yes,
            })
            .collect();
        let all_about = picks.is_empty() || others || {
            let drawn = |(f, d): (&Face, &Draw)| *d == Draw::No || about[f.node as usize];
            scene.faces.iter().zip(&seen_by_user).all(drawn)
        };
        let only_about = (!all_about).then(|| {
            (scene.faces.iter().zip(&seen_by_user))
                .map(|(f, d)| if about[f.node as usize] { *d } else { Draw::No })
                .collect::<Vec<Draw>>()
        });

        let mut shot = Shot {
            scene,
            things,
            view,
            picks,
            shown: Vec::new(),
            owner,
            hidden_by_user,
            marked,
            pixels: BTreeMap::new(),
            missing: Vec::new(),
            uncovered: Vec::new(),
            model,
        };
        let everything = shot.model.look(&shot.view, &seen_by_user, cut);
        // A pick between the middles of two pixels is looked for at more places in each.
        let slips: Vec<bool> = (0..shot.picks.len())
            .map(|i| !shot.has(i, &everything) && shot.slips_through(i, &hidden, cut))
            .collect();
        let finer = |mut shown: Vec<u32>, draw: &[Draw]| {
            for view in (shot.view.finer()).filter(|_| slips.contains(&true)) {
                let more = shot.model.look(&view, draw, cut);
                for (at, f) in more.into_iter().enumerate() {
                    if shot.pick_of(f).is_some_and(|i| slips[i]) {
                        shown[at] = f;
                    }
                }
            }
            shown
        };
        let everything = finer(everything, &seen_by_user);
        let shown = match only_about {
            Some(draw) => finer(shot.model.look(&shot.view, &draw, cut), &draw),
            None => everything.clone(),
        };
        shot.pixels = shot.count(&shown);
        let by_user = shot.count(&everything);
        for i in 0..shot.picks.len() {
            let place = match &shot.picks[i] {
                Ok(place) => *place,
                Err(why) => {
                    shot.missing.push((i, why.clone()));
                    continue;
                }
            };
            let pick = Owner::Pick(i);
            let (here, there) = (shot.pixels.contains_key(&pick), by_user.contains_key(&pick));
            if !here {
                let why = shot.why_not(i, place, &hidden, cut, &shown, &|_| true);
                shot.missing.push((i, why));
            } else if !there {
                // What the user had in front of it and this picture leaves out.
                let left_out = |n: u32| !about[n as usize];
                let why = shot.why_not(i, place, &hidden, cut, &everything, &left_out);
                shot.uncovered.push((i, why));
            }
        }
        shot.shown = shown;
        Some(shot)
    }

    /// Which pick has this face, or this cut surface.
    fn pick_of(&self, face: u32) -> Option<usize> {
        match self.owner.get(face as usize) {
            Some(Owner::Pick(i)) => Some(*i),
            _ => None,
        }
    }

    /// Whether `shown` has a pixel of pick `i`.
    fn has(&self, i: usize, shown: &[u32]) -> bool {
        shown.iter().any(|f| self.pick_of(*f) == Some(i))
    }

    /// Whether pick `i` has no pixel because it is so thin that it lies between their middles.
    fn slips_through(&self, i: usize, hidden: &[bool], cut: Option<&SectionPlane>) -> bool {
        let alone = self.alone(i, hidden);
        let seen = |view: &View| self.has(i, &self.model.look(view, &alone, cut));
        alone.contains(&Draw::Yes) && !seen(&self.view) && self.view.finer().any(|v| seen(&v))
    }

    /// Pick `i` with nothing around it.
    fn alone(&self, i: usize, hidden: &[bool]) -> Vec<Draw> {
        (self.scene.faces.iter().zip(0u32..))
            .map(
                |(f, n)| match self.pick_of(n) == Some(i) && !hidden[f.node as usize] {
                    true => Draw::Yes,
                    false => Draw::No,
                },
            )
            .collect()
    }

    fn count(&self, shown: &[u32]) -> BTreeMap<Owner, u64> {
        let mut per_face: BTreeMap<u32, u64> = BTreeMap::new();
        for f in shown.iter().filter(|f| **f != NOTHING) {
            *per_face.entry(*f).or_default() += 1;
        }
        let mut out = BTreeMap::new();
        for (f, n) in per_face {
            *out.entry(self.owner[f as usize]).or_default() += n;
        }
        out
    }

    /// What keeps pick `i` from being seen, when `shown` is what is in front. Only the nodes
    /// that `counts` takes are named.
    fn why_not(
        &self,
        i: usize,
        place: Place,
        hidden: &[bool],
        cut: Option<&SectionPlane>,
        shown: &[u32],
        counts: &dyn Fn(u32) -> bool,
    ) -> Why {
        const NAMED: usize = 3;
        let scene = self.scene;
        let faces = scene.faces.len();
        if !(0..faces as u32).any(|f| self.pick_of(f) == Some(i)) {
            // Another pick has what would be its faces.
            let of_it = |(f, n): &(&Face, u32)| match place.face {
                Some(face) => *n == face,
                None => scene.is_below(f.node, place.node),
            };
            let whose = scene.faces.iter().zip(0u32..).find(of_it);
            return match whose.and_then(|(_, n)| self.pick_of(n)) {
                Some(other) => Why::Same(other),
                None => Why::Nothing,
            };
        }
        let alone = self.alone(i, hidden);
        if !alone.contains(&Draw::Yes) {
            let not_in_yet = self.alone(i, &self.hidden_by_user).contains(&Draw::Yes);
            return match not_in_yet {
                true => Why::NotInYet,
                false => Why::HiddenByUser,
            };
        }
        let its_part = self.model.body[place.node as usize];
        let mut in_front: BTreeMap<u32, u64> = BTreeMap::new();
        let mut somewhere = false;
        for (f, front) in self.model.look(&self.view, &alone, cut).iter().zip(shown) {
            // A cut surface there is not the pick's, but its part's.
            if *f as usize >= faces {
                continue;
            }
            somewhere = true;
            if *front != NOTHING {
                let node = match (*front as usize).checked_sub(faces) {
                    Some(body) => body as u32,
                    None => scene.faces[*front as usize].node,
                };
                let part = self.model.body[node as usize];
                let name = if part == its_part { node } else { part };
                if counts(name) {
                    *in_front.entry(name).or_default() += 1;
                }
            }
        }
        if somewhere {
            let mut names: Vec<(u32, u64)> = in_front.into_iter().collect();
            names.sort_by_key(|(node, n)| (std::cmp::Reverse(*n), *node));
            return Why::Behind(names.into_iter().take(NAMED).map(|(n, _)| n).collect());
        }
        let uncut = || self.model.look(&self.view, &alone, None);
        if cut.is_some() && uncut().iter().any(|f| *f != NOTHING) {
            return Why::CutAway;
        }
        let m = &scene.mesh;
        let in_view = (m.triangles.iter().zip(&m.triangle_face))
            .filter(|(_, f)| alone[**f as usize] == Draw::Yes)
            .flat_map(|(t, f)| t.map(|v| (*f, m.positions[v as usize].map(f64::from))))
            .any(|(f, p)| self.pixel(f, p).is_some());
        if in_view {
            Why::EdgeOn
        } else {
            Why::OutsideTheView
        }
    }

    /// The pixel of a point of `face`.
    fn pixel(&self, face: u32, p: [f64; 3]) -> Option<[usize; 2]> {
        let node = self.scene.faces.get(face as usize)?.node;
        self.view.pixel(self.model.place(node, p))
    }

    /// What to paint: a pick that is nowhere three pixels wide is one wider to every side, or it
    /// could hardly be found in the picture. Also which picks those are.
    fn widened(&self) -> (Vec<u32>, Vec<bool>) {
        let [width, height] = self.view.size;
        let mut thin = vec![true; self.picks.len()];
        for at in (0..self.shown.len()).filter(|at| at % width + 2 < width) {
            let whose = |at: usize| self.pick_of(*self.shown.get(at)?);
            if let Some(i) = whose(at).filter(|i| thin[*i]) {
                let mut block = (0..9).map(|k| at + k / 3 * width + k % 3);
                thin[i] = !block.all(|at| whose(at) == Some(i));
            }
        }
        let is_thin = |f: u32| self.pick_of(f).is_some_and(|i| thin[i]);
        let mut wide = self.shown.clone();
        for (at, f) in (self.shown.iter().enumerate()).filter(|(_, f)| is_thin(**f)) {
            let (x, y) = (at % width, at / width);
            for y in y.saturating_sub(1)..(y + 2).min(height) {
                for beside in y * width + x.saturating_sub(1)..y * width + (x + 2).min(width) {
                    if !is_thin(self.shown[beside]) {
                        wide[beside] = *f;
                    }
                }
            }
        }
        (wide, thin)
    }

    fn paint(
        self,
        colors: &Colors,
        pick: Option<&PickContext>,
        measurements: &[MeasureContext],
    ) -> Seen {
        let [width, height] = self.view.size;
        let (wide, thin) = self.widened();
        let mut canvas = Canvas::new(width as u32, height as u32);
        let color = |o: Owner| colors.of(o, self.things).1;
        let owner = |f: u32| self.owner.get(f as usize).copied();
        let picked = |o| matches!(o, Owner::Pick(_));
        let painted = canvas.faces([0, 0, width, height], &wide, owner, color, picked);
        let marked = self.outline(&mut canvas, &wide);
        let measured = (0..measurements.len())
            .filter(|i| measurements[*i].generation == self.scene.generation)
            .filter(|_| !self.model.displaced())
            .filter(|i| self.measure(&mut canvas, &measurements[*i]))
            .collect();
        let clicked = pick.and_then(|p| match (p.point?, p.face_index) {
            (point, Some(face)) => self.pixel(face, point),
            (point, None) => self.view.pixel(self.model.place(p.node, point)),
        });
        if let Some(at) = clicked {
            mark(&mut canvas, at);
        }

        let faces = self.scene.faces.len();
        let mut cut: BTreeMap<u32, u64> = BTreeMap::new();
        for f in self.shown.iter().filter(|f| **f != NOTHING) {
            if let Some(body) = (*f as usize).checked_sub(faces) {
                *cut.entry(body as u32).or_default() += 1;
            }
        }
        let mut cut: Vec<(u32, u64)> = cut.into_iter().collect();
        cut.sort_by_key(|(node, n)| (std::cmp::Reverse(*n), *node));
        let cut: Vec<u32> = cut.into_iter().map(|(node, _)| node).collect();

        // A cut surface in a pick's colour is that pick's.
        let not_picked = |body: &&u32| self.owner[faces + **body as usize] == Owner::Cut;
        let first_cut = cut.iter().find(not_picked).copied();
        // What is all under the lines has no colour to explain.
        let mut seen: Vec<(Owner, u64)> = painted.into_iter().collect();
        let rank = |o: Owner| match o {
            Owner::Pick(i) => i,
            _ => usize::MAX,
        };
        seen.sort_by_key(|(o, n)| (rank(*o), std::cmp::Reverse(*n), *o));
        let node = |o: Owner| match o {
            Owner::Pick(i) => self.picks[i].as_ref().map_or(0, |p| p.node),
            Owner::Step(n) | Owner::Part(n) => n,
            Owner::Cut => first_cut.unwrap_or(0),
        };
        let legend = (seen.iter())
            .map(|(owner, pixels)| {
                let (name, rgb) = colors.of(*owner, self.things);
                let same =
                    |(o, _): &&(Owner, u64)| o != owner && colors.of(*o, self.things).0 == name;
                Entry {
                    color: name,
                    hex: hex(rgb),
                    owner: *owner,
                    node: node(*owner),
                    face: match owner {
                        Owner::Pick(i) => self.picks[*i].as_ref().ok().and_then(|p| p.face),
                        _ => None,
                    },
                    pixels: *pixels,
                    wider: matches!(owner, Owner::Pick(i) if thin[*i]),
                    same_color_as: seen.iter().filter(same).map(|(o, _)| node(*o)).collect(),
                }
            })
            .collect();
        Seen {
            on_cut_of: clicked
                .and_then(|[x, y]| (self.shown[y * width + x] as usize).checked_sub(faces))
                .filter(|body| *body < self.scene.nodes.len())
                .map(|body| body as u32),
            scene: self.scene.clone(),
            canvas,
            clicked,
            cut,
            legend,
            missing: self.missing,
            uncovered: self.uncovered,
            measured,
            marked,
        }
    }

    /// The thick outline of what the view marked, beside it and beside the picks, so that it
    /// takes no pixel of them. The bodies that have one.
    fn outline(&self, canvas: &mut Canvas, shown: &[u32]) -> Vec<u32> {
        let node = |f: u32| self.scene.faces.get(f as usize).map(|f| f.node as usize);
        let is_marked = |f: &u32| node(*f).is_some_and(|n| self.marked[n]);
        let inside: Vec<bool> = shown.iter().map(is_marked).collect();
        canvas.outline(&inside, |at| self.pick_of(shown[at]).is_none());
        let bodies: BTreeSet<u32> = (shown.iter().filter(|f| is_marked(f)))
            .filter_map(|f| Some(self.model.body[node(*f)?]))
            .collect();
        bodies.into_iter().collect()
    }

    /// The line of a measurement, black with a white rim, over everything as in the viewer.
    /// Whether any of it is in the picture.
    fn measure(&self, canvas: &mut Canvas, m: &MeasureContext) -> bool {
        // Enough that no pixel of the widest picture is left out.
        const STEPS: usize = 4000;
        let mut line: Vec<[usize; 2]> = Vec::new();
        for w in m.line.windows(2) {
            for k in 0..=STEPS {
                let t = k as f64 / STEPS as f64;
                let p = std::array::from_fn(|i| w[0][i] + t * (w[1][i] - w[0][i]));
                line.extend(self.view.pixel(p));
            }
        }
        line.dedup();
        let ends: Vec<[usize; 2]> = m.line.iter().filter_map(|p| self.view.pixel(*p)).collect();
        for (color, thin, thick) in [(super::paint::BACKGROUND, 3, 8), (LINE, 1, 5)] {
            line.iter().for_each(|at| dot(canvas, *at, thin, color));
            ends.iter().for_each(|at| dot(canvas, *at, thick, color));
        }
        !line.is_empty()
    }
}

/// Which colour everything has, in all pictures of a message.
struct Colors {
    /// By what the nodes are ([`Shot::things`]), because they are counted anew in every build.
    steps: BTreeMap<usize, usize>,
    parts: BTreeMap<usize, usize>,
    /// Nothing was picked: the colours `render` has for everything.
    plain: bool,
}

impl Colors {
    /// The biggest things get the colours that are told apart best.
    fn new<'a>(shots: impl Iterator<Item = &'a Shot<'a>>, plain: bool) -> Self {
        let mut sizes: BTreeMap<(bool, usize), u64> = BTreeMap::new();
        for shot in shots {
            for (owner, pixels) in &shot.pixels {
                let key = match owner {
                    Owner::Step(n) => (true, shot.things[*n as usize]),
                    Owner::Part(n) => (false, shot.things[*n as usize]),
                    Owner::Pick(_) | Owner::Cut => continue,
                };
                *sizes.entry(key).or_default() += pixels;
            }
        }
        let mut ranked: Vec<((bool, usize), u64)> = sizes.into_iter().collect();
        ranked.sort_by_key(|(key, pixels)| (std::cmp::Reverse(*pixels), *key));
        let of = |step: bool| {
            (ranked.iter().filter(|((s, _), _)| *s == step))
                .zip(0usize..)
                .map(|(((_, thing), _), i)| (*thing, i))
                .collect()
        };
        Colors {
            steps: of(true),
            parts: of(false),
            plain,
        }
    }

    fn of(&self, owner: Owner, things: &[usize]) -> (&'static str, Rgb) {
        let nth = |all: &BTreeMap<usize, usize>, node: u32, colors: &[(&'static str, Rgb)]| {
            let i = things.get(node as usize).and_then(|t| all.get(t));
            colors[i.copied().unwrap_or(0) % colors.len()]
        };
        match owner {
            Owner::Pick(i) => PICKS[i % PICKS.len()],
            Owner::Cut => CUT,
            Owner::Step(n) if self.plain => nth(&self.steps, n, &PALETTE),
            Owner::Part(n) if self.plain => nth(&self.parts, n, &PALETTE),
            Owner::Step(n) => nth(&self.steps, n, &STEPS),
            Owner::Part(n) => nth(&self.parts, n, &PARTS),
        }
    }
}

/// The colour of the `i`-th pick, in words.
pub(crate) fn pick_color(i: usize) -> &'static str {
    PICKS[i % PICKS.len()].0
}

/// As wide and high in proportion as the user's 3D view. `None` when that had no room.
fn size([width, height]: [f64; 2]) -> Option<[usize; 2]> {
    let long = width.max(height);
    (width >= 1.0 && height >= 1.0)
        .then(|| [width, height].map(|s| ((s * LONG / long).round() as usize).max(1)))
}

fn dot(canvas: &mut Canvas, [x, y]: [usize; 2], radius: usize, color: Rgb) {
    for dy in 0..=2 * radius {
        for dx in 0..=2 * radius {
            let (Some(px), Some(py)) = ((x + dx).checked_sub(radius), (y + dy).checked_sub(radius))
            else {
                continue;
            };
            let off = px.abs_diff(x).pow(2) + py.abs_diff(y).pow(2);
            if off <= radius * radius {
                canvas.put(px, py, color);
            }
        }
    }
}

/// A ring with a cross, black with a white rim so it shows on every colour. Its middle stays
/// free: there is what was clicked.
fn mark(canvas: &mut Canvas, [x, y]: [usize; 2]) {
    const RING: f64 = 18.0;
    const CROSS: std::ops::RangeInclusive<f64> = 10.0..=30.0;
    let reach = 33i64;
    let line = |dx: f64, dy: f64, wide: f64| {
        let ring = (dx.hypot(dy) - RING).abs() <= wide;
        let arm = |along: f64, beside: f64| {
            let grown = wide - 1.0;
            let long = CROSS.start() - grown..=CROSS.end() + grown;
            long.contains(&along.abs()) && beside.abs() <= wide
        };
        ring || arm(dx, dy) || arm(dy, dx)
    };
    for dy in -reach..=reach {
        for dx in -reach..=reach {
            let (Ok(px), Ok(py)) = (
                usize::try_from(x as i64 + dx),
                usize::try_from(y as i64 + dy),
            ) else {
                continue;
            };
            let (fx, fy) = (dx as f64, dy as f64);
            if line(fx, fy, 1.0) {
                canvas.put(px, py, LINE);
            } else if line(fx, fy, 2.5) {
                canvas.put(px, py, super::paint::BACKGROUND);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::super::paint::tests::look_different;
    use super::*;

    /// Also from the cut surfaces, which are in both kinds of pictures.
    #[test]
    fn every_two_colours_of_a_picture_look_different() {
        look_different(&[&PICKS[..], &STEPS, &PARTS, &[CUT]].concat());
        look_different(&[&PALETTE[..], &[CUT]].concat());
    }
}
