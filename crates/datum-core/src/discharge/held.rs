//! Whether the emitted deliverables hold an operand of an obligation AS IT IS, and where they put it: the one
//! rule for what an obligation is measured on, asked for two parts, for one alone and for a volume or a mass.
//! An obligation speaks about what is emitted. So a copy that is cut or moved and not emitted, the blank that a
//! deliverable was cut from, or a part that a deliverable moves away from the other operand is not measured
//! where it was built.

use std::borrow::Cow;
use std::collections::BTreeSet;

use super::bodies;
use crate::assembly::leaf_members;
use crate::ir::{Design, Obligation, ObligationPredicate, Shape, ShapeId, ShapeKind};

/// The detail of an obligation whose two operands the emitted deliverable moves differently.
const UNFRAMED_OPERANDS: &str = "the emitted deliverable places the two operands differently (a `move` / `rotate` / `mirror` or a pattern applies to one and not to the other), and each is measured where it was before that: not measured; left indeterminate, never reported where they are not";

/// The detail of an obligation on one operand, a `union` whose members the emitted deliverable moves
/// differently.
const UNFRAMED_MEMBERS: &str = "the emitted deliverable places the members of the operand differently (a `move` / `rotate` / `mirror` or a pattern applies to one and not to the other), and it is measured where they were before that: not measured; left indeterminate, never reported where they are not (name the emitted shape instead)";

/// How an emitted deliverable holds a shape that it is made from. As it is, it is at one place relative
/// to where it was built, or to where the connectors of its union put it: the chain of PLACING shapes
/// above it on its way down from the deliverable roots.
#[derive(Clone, Debug, PartialEq)]
pub(super) enum Frame {
    /// Not in it at all, only cut away from it.
    Cutter,
    /// Not as it is: something has been cut from it, it is fused with something, rounded, …
    Changed,
    /// Under this one chain of `move` / `rotate` / `mirror` shapes (outermost first)
    /// wherever it occurs.
    One(Vec<ShapeId>),
    /// Under different chains, or copied by a pattern: no one frame.
    Many,
    /// Under none: a member of the deliverable. Copies of it that the deliverable also moves
    /// (`assembly(a, move(a, …))`) are parts of their own.
    Member,
}

impl Frame {
    /// Of two ways to hold one shape the higher one counts. (Two different chains are no one frame.)
    fn rank(&self) -> u8 {
        match self {
            Frame::Cutter => 0,
            Frame::Changed => 1,
            Frame::One(_) => 2,
            Frame::Many => 3,
            Frame::Member => 4,
        }
    }
}

/// The [`Frame`]s of all shapes that a deliverable is made from.
pub(super) type Frames = std::collections::BTreeMap<ShapeId, Frame>;

/// Whether the shape is another one, put somewhere else.
pub(super) fn moves(kind: &ShapeKind) -> bool {
    matches!(
        kind,
        ShapeKind::Translate { .. } | ShapeKind::Rotate { .. } | ShapeKind::Mirror { .. }
    )
}

/// Whether the shape is another one several times.
pub(super) fn copies(kind: &ShapeKind) -> bool {
    matches!(
        kind,
        ShapeKind::LinearPattern { .. } | ShapeKind::CircularPattern { .. }
    )
}

/// What the shape is made from. The foreign part that a pocket, a bevel or a channel is made FOR is no
/// piece of it, but a body of its own that goes in there.
fn made_from(shape: &Shape) -> &[ShapeId] {
    match shape.kind {
        ShapeKind::PocketToFit { .. }
        | ShapeKind::InsertionBevel { .. }
        | ShapeKind::InsertionChannel { .. } => shape.inputs.get(..1).unwrap_or_default(),
        _ => &shape.inputs,
    }
}

/// How the deliverables `roots` hold the shapes they are made from, without what only the shapes
/// `but` are made from. The [`Frame::rank`] of a shape only ever rises, so the walk ends; deterministic.
pub(super) fn deliverable_frames(design: &Design, roots: &[ShapeId], but: &[ShapeId]) -> Frames {
    let mut frames = Frames::new();
    let mut members: Vec<ShapeId> = roots.to_vec();
    let mut work: Vec<ShapeId> = Vec::new();
    while let Some(id) = members.pop() {
        let Some(shape) = design.shapes.get(id.0) else {
            continue;
        };
        if frames.insert(id, Frame::Member).is_some() {
            continue;
        }
        match shape.kind {
            ShapeKind::Union => members.extend(&shape.inputs),
            _ => work.push(id),
        }
    }
    while let Some(id) = work.pop() {
        let (Some(shape), Some(frame)) = (design.shapes.get(id.0), frames.get(&id)) else {
            continue;
        };
        if but.contains(&id) {
            continue;
        }
        let child = match (&shape.kind, frame) {
            (_, Frame::Cutter | Frame::Changed) => frame.clone(),
            (ShapeKind::Union, frame) => frame.clone(),
            (kind, _) if copies(kind) => Frame::Many,
            (kind, Frame::Member) if moves(kind) => Frame::One(vec![id]),
            (kind, Frame::One(chain)) if moves(kind) => {
                Frame::One(chain.iter().copied().chain([id]).collect())
            }
            (kind, _) if moves(kind) => Frame::Many,
            _ => Frame::Changed,
        };
        let cuts = matches!(shape.kind, ShapeKind::Cut | ShapeKind::CutOpt);
        for (place, &input) in made_from(shape).iter().enumerate() {
            let child = match cuts && place > 0 {
                true => &Frame::Cutter,
                false => &child,
            };
            let next = match frames.get(&input) {
                Some(Frame::One(chain)) if matches!(child, Frame::One(c) if c != chain) => {
                    Frame::Many
                }
                Some(there) if there.rank() >= child.rank() => continue,
                _ => child.clone(),
            };
            frames.insert(input, next);
            work.push(input);
        }
    }
    frames
}

/// Whether `is` says so of the shape `id` or of one that it is made from.
fn any_below(design: &Design, id: ShapeId, mut is: impl FnMut(ShapeId) -> bool) -> bool {
    let mut open = vec![id];
    let mut seen = BTreeSet::new();
    while let Some(id) = open.pop() {
        if !seen.insert(id) {
            continue;
        }
        if is(id) {
            return true;
        }
        if let Some(shape) = design.shapes.get(id.0) {
            open.extend(made_from(shape));
        }
    }
    false
}

/// Whether these pieces, each with the chain that it stands under, are moved alike: under the same chain,
/// or all one shape, which is as it is wherever it stands.
fn stands_alike(stand: &[(ShapeId, Option<&[ShapeId]>)]) -> bool {
    let Some(&(first, chain)) = stand.first() else {
        return false;
    };
    stand.iter().all(|(piece, _)| *piece == first)
        || chain.is_some() && stand.iter().all(|(_, other)| *other == chain)
}

/// What of an operand has to stand in the deliverable with these `frames`: the shape itself, or the leaf
/// members of a `union` that the deliverable does not hold as such.
fn pieces(design: &Design, frames: &Frames, id: ShapeId) -> Vec<ShapeId> {
    match frames.get(&id) {
        Some(Frame::One(_) | Frame::Many | Frame::Member) => vec![id],
        None | Some(Frame::Cutter | Frame::Changed) => leaf_members(design, id),
    }
}

/// Whether the deliverable with these `frames` is made from the operand, or from a member of it. (One that
/// it is only cut with is a body of its own.)
pub(super) fn holds_some_of(design: &Design, frames: &Frames, id: ShapeId) -> bool {
    let pieces = pieces(design, frames, id);
    let mut held = pieces.iter().filter_map(|piece| frames.get(piece));
    held.any(|frame| *frame != Frame::Cutter)
}

/// How the deliverables `roots`, with these `frames`, hold operand `id` beside the operand `other`. A shape
/// that `other` is made from (`a` of `b = move(a, …)`) is `other` there, and no second part.
pub(super) fn beside<'f>(
    design: &Design,
    roots: &[ShapeId],
    frames: &'f Frames,
    [id, other]: [ShapeId; 2],
) -> Cow<'f, Frames> {
    let own = leaf_members(design, id);
    let mut others = leaf_members(design, other);
    others.retain(|leaf| !own.contains(leaf) && any_below(design, *leaf, |s| own.contains(&s)));
    match others.is_empty() {
        true => Cow::Borrowed(frames),
        false => Cow::Owned(deliverable_frames(design, roots, &others)),
    }
}

/// Why an obligation is not measured on a deliverable.
pub(super) enum NotHeld {
    /// It moves the operands, or the members of one, differently.
    Apart,
    /// This operand is not in it as it is.
    NotAsItIs(ShapeId),
    /// This operand has nothing to do with any of them, and nothing says where it stands.
    Nowhere(ShapeId),
}

/// The chain that a piece of an operand stands under; `None` if there is no such one, but several.
type Place<'f> = Option<&'f [ShapeId]>;

/// What the emitted deliverables hold.
pub(super) struct Held {
    /// Their shapes, and how they hold together what they are made from.
    roots: Vec<ShapeId>,
    all: Frames,
    /// Whether a shape that no deliverable has anything to do with is measured where it was built: in a
    /// mechanism design, and where nothing is put together. (In any other design with an `assembly` or a
    /// connector nothing says where such a one stands.)
    free: bool,
    /// Whether every shape stays where it was built, so that all deliverables have it at one place, but for
    /// their `move`s: no connector places anything.
    pub built: bool,
}

impl Held {
    pub fn new(design: &Design, roots: Vec<ShapeId>, mechanism: bool) -> Held {
        let connected = !design.connectors.is_empty()
            || !design.connections.is_empty()
            || !design.joints.is_empty()
            || !design.rides.is_empty();
        Held {
            all: deliverable_frames(design, &roots, &[]),
            roots,
            free: mechanism || crate::geom::design_is_unplaced(design),
            built: !mechanism && !connected,
        }
    }

    /// Whether no deliverable has anything to do with the shape: none is made from it, or from
    /// something it is made from itself.
    fn is_unrelated(&self, design: &Design, id: ShapeId) -> bool {
        !any_below(design, id, |shape| self.all.contains_key(&shape))
    }

    /// Whether the operand is a body of its own, such as a keep-out room or a reference, that is measured
    /// where it was built although no deliverable holds it.
    pub fn is_free(&self, design: &Design, id: ShapeId) -> bool {
        let mut leaves = leaf_members(design, id).into_iter();
        self.free && leaves.all(|leaf| self.is_unrelated(design, leaf))
    }

    /// Where the `piece` of operand `id` stands in the deliverable with these `frames`.
    fn place<'f>(
        &self,
        design: &Design,
        frames: &'f Frames,
        piece: ShapeId,
        id: ShapeId,
    ) -> Result<Place<'f>, NotHeld> {
        match frames.get(&piece) {
            Some(Frame::Member) => Ok(Some(&[])),
            Some(Frame::One(chain)) => Ok(Some(chain)),
            Some(Frame::Many) => Ok(None),
            None if self.is_unrelated(design, piece) => Err(NotHeld::Nowhere(id)),
            None | Some(Frame::Cutter | Frame::Changed) => Err(NotHeld::NotAsItIs(id)),
        }
    }

    /// Whether the two operands stand to each other as they are measured, in the deliverable that holds
    /// each of them with its `frames` ([`beside`]).
    fn standing(
        &self,
        design: &Design,
        frames: [&Frames; 2],
        pred: &ObligationPredicate,
    ) -> Result<(), NotHeld> {
        let mut stand: Vec<(ShapeId, Place<'_>)> = Vec::new();
        for (id, frames) in [pred.a, pred.b].into_iter().zip(frames) {
            for piece in pieces(design, frames, id) {
                let place = match self.place(design, frames, piece, id) {
                    Err(NotHeld::Nowhere(_)) if self.free => Some(&[][..]),
                    place => place?,
                };
                stand.push((piece, place));
            }
        }
        match stands_alike(&stand) {
            true => Ok(()),
            false => Err(NotHeld::Apart),
        }
    }

    /// [`Self::standing`] in one deliverable; `None` where it says nothing of the obligation: it has nothing of
    /// one of the operands, or one solid of the two alone (`emit machine; emit lid;`). Of a union it may have
    /// some members. They have to stand to each other as they are measured with the rest of them, which nothing
    /// says where connectors place them.
    pub fn standing_in(
        &self,
        design: &Design,
        frames: [&Frames; 2],
        pred: &ObligationPredicate,
    ) -> Option<Result<(), NotHeld>> {
        let mut there: Vec<(ShapeId, Result<Place<'_>, NotHeld>)> = Vec::new();
        let mut partly = None;
        for (id, frames) in [pred.a, pred.b].into_iter().zip(frames) {
            let before = there.len();
            for piece in pieces(design, frames, id) {
                match frames.get(&piece) {
                    None if self.free && self.is_unrelated(design, piece) => {
                        there.push((piece, Ok(Some(&[]))));
                    }
                    None | Some(Frame::Cutter) => partly = Some(id),
                    Some(_) => there.push((piece, self.place(design, frames, piece, id))),
                }
            }
            if there.len() == before {
                return None;
            }
        }
        let Some(partly) = partly else {
            return Some(self.standing(design, frames, pred));
        };
        if there.iter().all(|(piece, _)| *piece == there[0].0) {
            return None;
        }
        let stand: Result<Vec<_>, NotHeld> = there
            .into_iter()
            .map(|(piece, place)| Ok((piece, place?)))
            .collect();
        match stand {
            Err(why) => Some(Err(why)),
            Ok(stand) if !stands_alike(&stand) => Some(Err(NotHeld::Apart)),
            Ok(_) if self.built => None,
            Ok(_) => Some(Err(NotHeld::NotAsItIs(partly))),
        }
    }

    /// [`Self::standing`] where no one deliverable holds both operands: in all of them together. With it,
    /// whether each of the two is in one of them.
    pub fn standing_anywhere(
        &self,
        design: &Design,
        pred: &ObligationPredicate,
    ) -> (bool, Result<(), NotHeld>) {
        let of = |ids| beside(design, &self.roots, &self.all, ids);
        let [a, b] = [of([pred.a, pred.b]), of([pred.b, pred.a])];
        let held = holds_some_of(design, &a, pred.a) && holds_some_of(design, &b, pred.b);
        (held, self.standing(design, [&a, &b], pred))
    }

    /// Whether the volume of the operand is that of something emitted, `each` being the frames of the
    /// deliverables one by one. It is the same wherever the operand stands. Of one that is not emitted as such
    /// every member has to be, and those of one body, which counts once what they share, have to stand to
    /// each other as they are measured.
    pub fn volume<'f>(
        &'f self,
        design: &Design,
        each: impl Iterator<Item = &'f Frames> + Clone,
        id: ShapeId,
    ) -> Result<(), NotHeld> {
        if pieces(design, &self.all, id) == [id] {
            return self.place(design, &self.all, id, id).map(|_| ());
        }
        for body in bodies(design, &[id]) {
            for &piece in &body {
                self.place(design, &self.all, piece, id)?;
            }
            for frames in each.clone().chain([&self.all]) {
                let there = body.iter().filter_map(|&piece| {
                    let place = self.place(design, frames, piece, id).ok()?;
                    Some((piece, place))
                });
                let stand: Vec<_> = there.collect();
                if !stand.is_empty() && !stands_alike(&stand) {
                    return Err(NotHeld::Apart);
                }
            }
        }
        Ok(())
    }

    /// Why an obligation is not measured, in words: which operand it is, and what to name instead.
    pub fn explain(
        &self,
        design: &Design,
        obligation: &Obligation,
        pred: &ObligationPredicate,
        why: NotHeld,
    ) -> String {
        let operand = |id: ShapeId| match operand_texts(obligation, pred) {
            Some([a, b]) => format!("`{}`", if id == pred.a { a } else { b }),
            None if id == pred.a => "the first operand".to_string(),
            None => "the second operand".to_string(),
        };
        match why {
            NotHeld::Apart if pred.a == pred.b => UNFRAMED_MEMBERS.to_string(),
            NotHeld::Apart => UNFRAMED_OPERANDS.to_string(),
            NotHeld::Nowhere(id) => format!(
                "{} is in no emitted deliverable: not measured; left indeterminate, never reported of a \
                 shape that nobody emits",
                operand(id)
            ),
            NotHeld::NotAsItIs(id) => format!(
                "{} is not in the emitted deliverable as it is, only something that has a shape in common \
                 with it (cut, fused, rounded or moved on the way): not measured; left indeterminate, never \
                 reported of a shape that nobody emits (name {} instead)",
                operand(id),
                match self.emitted_instead(design, id) {
                    Some(name) => format!("`{name}`, which is emitted,"),
                    None => "the emitted shape".to_string(),
                }
            ),
        }
    }

    /// The name of a shape that is emitted as it is and has something in common with `id`: made from it
    /// if there is such a one. Only where there is one name.
    fn emitted_instead(&self, design: &Design, id: ShapeId) -> Option<String> {
        let mut own = BTreeSet::new();
        any_below(design, id, |shape| !own.insert(shape));
        let name = |shape: ShapeId| {
            let part = design.part_name(shape).map(str::to_string);
            let member = || design.member_names.iter().find(|(id, _)| *id == shape);
            part.or_else(|| member().map(|(_, name)| name.clone()))
        };
        let (mut made_from_it, mut related) = (BTreeSet::new(), BTreeSet::new());
        for (&shape, frame) in &self.all {
            let kind = design.shapes.get(shape.0).map(|s| &s.kind);
            let as_it_is = !matches!(frame, Frame::Cutter | Frame::Changed);
            if !as_it_is || matches!(kind, Some(ShapeKind::Union)) {
                continue;
            }
            if any_below(design, shape, |s| s == id) {
                made_from_it.extend(name(shape));
            } else if any_below(design, shape, |s| own.contains(&s)) {
                related.extend(name(shape));
            }
        }
        let names = match made_from_it.is_empty() {
            true => related,
            false => made_from_it,
        };
        names.first().filter(|_| names.len() == 1).cloned()
    }
}

/// The two operands as the obligation has them in words: `[a, b]` of `clearance(a, b) >= 5mm`.
fn operand_texts<'o>(
    obligation: &'o Obligation,
    pred: &ObligationPredicate,
) -> Option<[&'o str; 2]> {
    let (_, call) = obligation
        .description
        .split_once(&format!("{}(", pred.metric.name()))?;
    let (mut depth, mut from) = (0_usize, 0);
    let mut texts: Vec<&str> = Vec::new();
    for (at, c) in call.char_indices() {
        match c {
            '(' | '[' | '{' => depth += 1,
            ',' if depth == 0 => {
                texts.push(call[from..at].trim());
                from = at + 1;
            }
            ')' | ']' | '}' if depth > 0 => depth -= 1,
            ')' => {
                texts.push(call[from..at].trim());
                break;
            }
            _ => {}
        }
    }
    match texts[..] {
        [a] => Some([a, a]),
        [a, b] => Some([a, b]),
        _ => None,
    }
}
