//! Whether the emitted deliverables hold an operand of an obligation, how much of it, and where they put it:
//! the one rule for what an obligation is measured on, asked for two parts, for one alone and for a volume or
//! a mass. An obligation speaks about what is emitted, and an operand is measured as it was built. That says
//!
//! - all of the emitted shape, where the operand is in it with all its material ([`Kept::Whole`]: a member, a
//!   piece of a `fuse`), or is the tool of a `cut` ([`Kept::Tool`]: a hole is where the tool stood);
//! - something, where the operand is a body that something is cut from on the way ([`Kept::Part`]). What is
//!   emitted is a part of it, so only what holds the more the less there is of it is proven ([`Sure`]);
//! - nothing, where the emitted shape was made from it in another way ([`Kept::Changed`]), and for a copy that
//!   nobody emits.
//!
//! And a part that a deliverable moves away from the other operand is not measured where it was built.

use std::borrow::Cow;
use std::collections::{BTreeMap, BTreeSet};

use super::bodies;
use crate::assembly::leaf_members;
use crate::geom::MemberTransforms;
use crate::ir::{Design, Obligation, ObligationPredicate, Shape, ShapeId, ShapeKind};

/// The detail of an obligation whose two operands the emitted deliverable moves differently.
const UNFRAMED_OPERANDS: &str = "the emitted deliverable places the two operands differently (a `move` / `rotate` / `mirror` or a pattern applies to one and not to the other), and each is measured where it was before that: not measured; left indeterminate, never reported where they are not";

/// The detail of an obligation on one operand, a `union` whose members the emitted deliverable moves
/// differently.
const UNFRAMED_MEMBERS: &str = "the emitted deliverable places the members of the operand differently (a `move` / `rotate` / `mirror` or a pattern applies to one and not to the other), and it is measured where they were before that: not measured; left indeterminate, never reported where they are not (name the emitted shape instead)";

/// How much of a shape is in a deliverable that is made from it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Kept {
    /// All of it.
    Whole,
    /// Some of it: something is cut from it on the way.
    Part,
    /// None. It is the tool of a `cut`, and the room that it takes is empty.
    Tool,
    /// Something that was made from it in another way (rounded, hollowed out, …).
    Changed,
    /// None, and the tool was made from it in another way.
    ChangedTool,
}

/// What puts a shape somewhere else than where it was built, on the way from a deliverable down to it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Step {
    /// This `move` / `rotate` / `mirror`.
    Move(ShapeId),
    /// A connector, which places this member.
    Connector(ShapeId),
}

/// One way in which a deliverable holds a shape, or all of them together ([`Frame::of`]).
#[derive(Clone, Debug, PartialEq)]
pub(super) struct Frame {
    kept: Kept,
    /// Where it stands: the steps above it (outermost first). `None`: at several places.
    place: Option<Vec<Step>>,
    /// Whether it is a member of the deliverable, below nothing but unions and moves. The lowering tells where
    /// connectors put a member, and nothing of a piece of one.
    pub member: bool,
}

/// How a deliverable holds the shapes that it is made from.
pub(super) type Frames = BTreeMap<ShapeId, Frame>;

impl Frame {
    /// Whether no `move` of the deliverable is above it. (Copies that the deliverable moves elsewhere are parts
    /// of their own.)
    fn is_home(&self) -> bool {
        let moved = |step: &Step| matches!(step, Step::Move(_));
        self.place.as_ref().is_some_and(|at| !at.iter().any(moved))
    }

    /// Whether it is all there, and not moved.
    pub fn is_whole_at_home(&self) -> bool {
        self.kept == Kept::Whole && self.is_home()
    }

    /// Of several `ways` to hold one shape the one that an obligation on it is about: as it is and not moved, as
    /// a member before a piece of one; else all of them, which have to be at one place. A tool comes last: it
    /// is not what the deliverable is made of.
    fn of(ways: &[Frame]) -> Option<Frame> {
        let all = |is: &dyn Fn(&Frame) -> bool| {
            let mut ways = ways.iter().filter(|way| is(way));
            let mut all = ways.next()?.clone();
            for way in ways {
                if way.place != all.place {
                    all.place = None;
                }
                if way.kept != all.kept {
                    all.kept = Kept::Part;
                }
                all.member &= way.member;
            }
            Some(all)
        };
        let is = |kept: Kept| move |way: &Frame| way.kept == kept;
        let moved = ways.iter().any(is(Kept::Whole));
        all(&|way| way.is_whole_at_home() && way.member)
            .or_else(|| all(&Frame::is_whole_at_home))
            .or_else(|| all(&|way| moved && matches!(way.kept, Kept::Whole | Kept::Part)))
            .or_else(|| all(&is(Kept::Changed)))
            .or_else(|| all(&is(Kept::Part)))
            .or_else(|| all(&is(Kept::Tool)))
            .or_else(|| all(&is(Kept::ChangedTool)))
    }
}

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

/// An emitted deliverable.
struct Root {
    shape: ShapeId,
    /// The members that connectors put somewhere else in it (where that is asked for: [`Held::new`]).
    connected: BTreeSet<ShapeId>,
}

/// So many ways to hold one shape are told apart; of more only that it stands at several places
/// ([`Frame::place`]).
const WAYS: usize = 8;

/// Add this `way` to those that are `known`. `false` if it is.
fn add_way(known: &mut Vec<Frame>, way: &mut Frame) -> bool {
    if known.len() >= WAYS && !(way.member && way.is_whole_at_home()) {
        way.place = None;
    }
    let new = !known.contains(way);
    if new {
        known.push(way.clone());
    }
    new
}

/// How the deliverables `roots` hold the shapes they are made from, without what only the shapes
/// `but` are made from. Every way to hold a shape is gone down once, and there are no more than [`WAYS`]
/// and a few of them, so the walk ends; deterministic.
fn deliverable_frames(design: &Design, roots: &[Root], but: &[ShapeId]) -> Frames {
    let mut all: BTreeMap<ShapeId, Vec<Frame>> = BTreeMap::new();
    for root in roots {
        let member = Frame {
            kept: Kept::Whole,
            place: Some(Vec::new()),
            member: true,
        };
        let mut here: BTreeMap<ShapeId, Vec<Frame>> = BTreeMap::new();
        let mut open: Vec<(ShapeId, Frame)> = vec![(root.shape, member)];
        while let Some((id, mut way)) = open.pop() {
            let Some(shape) = design.shapes.get(id.0) else {
                continue;
            };
            if add_way(here.entry(id).or_default(), &mut way) && !but.contains(&id) {
                let inputs = made_from(shape).iter().enumerate();
                open.extend(inputs.map(|(i, &x)| (x, one_down(shape, i, &way, root))));
            }
        }
        for (id, ways) in here {
            let known = all.entry(id).or_default();
            for mut way in ways {
                add_way(known, &mut way);
            }
        }
    }
    let frames = all.into_iter();
    frames
        .filter_map(|(id, ways)| Some((id, Frame::of(&ways)?)))
        .collect()
}

/// How the `i`-th input of a shape is held that is held like this `way` itself.
fn one_down(shape: &Shape, i: usize, way: &Frame, root: &Root) -> Frame {
    let mut way = way.clone();
    let input = shape.inputs.get(i);
    way.kept = match (&shape.kind, way.kept) {
        (_, kept @ (Kept::Changed | Kept::ChangedTool)) => kept,
        (kind, kept) if matches!(kind, ShapeKind::Fuse) || is_group(kind) => kept,
        (ShapeKind::Cut | ShapeKind::CutOpt, Kept::Whole | Kept::Part) if i > 0 => Kept::Tool,
        (ShapeKind::Cut | ShapeKind::CutOpt | ShapeKind::Intersect, Kept::Whole | Kept::Part) => {
            Kept::Part
        }
        (_, Kept::Tool) => Kept::ChangedTool,
        _ => Kept::Changed,
    };
    way.member &= is_group(&shape.kind);
    match (&shape.kind, &mut way.place, input) {
        (_, place, _) if matches!(way.kept, Kept::Changed | Kept::ChangedTool) => {
            *place = Some(Vec::new());
        }
        (kind, place, _) if copies(kind) => *place = None,
        (kind, Some(at), _) if moves(kind) => at.push(Step::Move(shape.id)),
        (ShapeKind::Union | ShapeKind::Fuse, Some(at), Some(x)) if root.connected.contains(x) => {
            at.push(Step::Connector(*x));
        }
        _ => {}
    }
    way
}

/// Whether the shape is others as they are: next to each other, moved or copied.
pub(super) fn is_group(kind: &ShapeKind) -> bool {
    matches!(kind, ShapeKind::Union) || moves(kind) || copies(kind)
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

/// What a measurement of the operands as they were built says of what a deliverable holds.
#[derive(Clone, Copy)]
pub(super) enum Sure {
    /// All: it is the same.
    Exactly,
    /// Something is cut from this operand on the way. So it says only what holds the more the less there is of
    /// it.
    ForLess(ShapeId),
}

/// Why an obligation is not measured on a deliverable.
pub(super) enum NotHeld {
    /// It moves the operands, or the members of one, differently.
    Apart,
    /// This operand is not in it as it is.
    NotAsItIs(ShapeId),
    /// This operand is only a piece of a member, and nothing says where connectors put it.
    Piece(ShapeId),
    /// This operand has nothing to do with any of them, and nothing says where it stands.
    Nowhere(ShapeId),
}

/// A piece of an operand as a deliverable holds it.
struct Stand<'f> {
    /// The operand.
    of: ShapeId,
    piece: ShapeId,
    kept: Kept,
    place: Option<&'f [Step]>,
    member: bool,
}

impl Stand<'_> {
    /// Whether a connector puts the member that it is a piece of somewhere else.
    fn is_connected(&self) -> bool {
        let connector = |step: &Step| matches!(step, Step::Connector(_));
        self.place.is_none_or(|at| at.iter().any(connector))
    }

    /// Whether the deliverable moves the two alike, wherever connectors put them.
    fn is_moved_like(&self, other: &Stand<'_>) -> bool {
        let moves = |at: &[Step]| -> Vec<Step> {
            let moved = |step: &&Step| matches!(step, Step::Move(_));
            at.iter().filter(moved).copied().collect()
        };
        self.place.map(moves) == other.place.map(moves) && self.place.is_some()
    }
}

/// What the emitted deliverables hold.
pub(super) struct Held {
    roots: Vec<Root>,
    /// How they hold together what they are made from.
    all: Frames,
    /// Whether a shape that no deliverable has anything to do with is measured where it was built: in a
    /// mechanism design, and where nothing is put together. (In any other design with an `assembly` or a
    /// connector nothing says where such a one stands.)
    free: bool,
    /// Whether every shape stays where it was built, so that all deliverables have it at one place, but for
    /// their `move`s: no connector places anything.
    pub built: bool,
    /// Printed screws, mechanism joints or printed springs: members may stand at several angles, and on a view
    /// that has them simpler than they are.
    mechanism: bool,
}

impl Held {
    /// What the deliverables `roots` hold.
    pub fn new(design: &Design, roots: Vec<ShapeId>, mechanism: bool) -> Held {
        let connected = !design.connectors.is_empty()
            || !design.connections.is_empty()
            || !design.joints.is_empty()
            || !design.rides.is_empty();
        let roots = roots.into_iter().map(|shape| Root {
            shape,
            connected: BTreeSet::new(),
        });
        let mut held = Held {
            roots: roots.collect(),
            all: Frames::new(),
            free: mechanism || crate::geom::design_is_unplaced(design),
            built: !mechanism && !connected,
            mechanism,
        };
        held.all = deliverable_frames(design, &held.roots, &[]);
        let operands = design
            .obligations
            .iter()
            .filter_map(|o| o.predicate.as_ref());
        let mut operands = operands.flat_map(|p| [p.a, p.b]);
        let is_piece = |id| {
            let pieces = held.pieces(design, &held.all, id);
            let mut frames = pieces.iter().filter_map(|piece| held.all.get(piece));
            frames.any(|frame| !frame.member)
        };
        // (Only for a piece of a member it matters whether connectors move the member.)
        if connected && !mechanism && operands.any(is_piece) {
            let mut scoped = Cow::Borrowed(design);
            for root in &mut held.roots {
                if crate::history::assembly_root(&scoped) != Some(root.shape) {
                    scoped.to_mut().scope_root = Some(root.shape);
                }
                let at = MemberTransforms::new(&scoped, Some(root.shape), false);
                root.connected = at.moved().collect();
            }
            held.all = deliverable_frames(design, &held.roots, &[]);
        }
        held
    }

    /// How the deliverable `root` holds the shapes that it is made from.
    pub fn frames(&self, design: &Design, root: Option<ShapeId>) -> Frames {
        deliverable_frames(design, self.root(root), &[])
    }

    fn root(&self, shape: Option<ShapeId>) -> &[Root] {
        let at = self.roots.iter().position(|root| Some(root.shape) == shape);
        at.map_or(&[], |at| &self.roots[at..=at])
    }

    /// Whether some deliverable has material of the shape.
    fn is_material(&self, id: ShapeId) -> bool {
        let frame = self.all.get(&id);
        frame.is_some_and(|frame| !matches!(frame.kept, Kept::Tool | Kept::ChangedTool))
    }

    /// How the deliverable with these `frames` holds the shape. One that is only cut with it says nothing of a
    /// shape that another one has as material (a jig with an impression of the part).
    pub fn frame<'f>(&self, frames: &'f Frames, id: ShapeId) -> Option<&'f Frame> {
        let frame = frames.get(&id)?;
        let tool = matches!(frame.kept, Kept::Tool | Kept::ChangedTool);
        (!tool || !self.is_material(id)).then_some(frame)
    }

    /// What of an operand has to stand in the deliverable with these `frames`: the shape itself, or the leaf
    /// members of a `union` that the deliverable does not hold as such.
    fn pieces(&self, design: &Design, frames: &Frames, id: ShapeId) -> Vec<ShapeId> {
        let leaves = leaf_members(design, id);
        let whole = |leaf: &ShapeId| {
            let frame = self.frame(frames, *leaf);
            frame.is_some_and(|frame| frame.kept == Kept::Whole)
        };
        let as_such = match self.frame(frames, id).map(|frame| frame.kept) {
            Some(Kept::Whole) => true,
            Some(Kept::Part) => !leaves.iter().all(whole),
            Some(Kept::Tool) => !leaves.iter().any(|&leaf| self.is_material(leaf)),
            None | Some(Kept::Changed | Kept::ChangedTool) => false,
        };
        match as_such {
            true => vec![id],
            false => leaves,
        }
    }

    /// Whether the deliverable with these `frames` is made from the operand, or from a member of it.
    pub fn holds_some_of(&self, design: &Design, frames: &Frames, id: ShapeId) -> bool {
        let pieces = self.pieces(design, frames, id);
        let mut held = pieces.iter().filter_map(|&piece| self.frame(frames, piece));
        held.any(|frame| frame.kept != Kept::ChangedTool)
    }

    /// How the deliverables `roots`, with these `frames`, hold the operands beside each other. A shape that
    /// another one of them, or of their members, is made from (`a` of `b = move(a, …)`) is that other one there,
    /// and no second part.
    fn beside<'f>(
        &self,
        design: &Design,
        roots: &[Root],
        frames: &'f Frames,
        pred: &ObligationPredicate,
    ) -> Cow<'f, Frames> {
        let all: BTreeSet<ShapeId> = [pred.a, pred.b]
            .into_iter()
            .flat_map(|id| leaf_members(design, id))
            .collect();
        let of_another = |leaf: &ShapeId| {
            any_below(design, *leaf, |shape| {
                shape != *leaf && all.contains(&shape)
            })
        };
        let but: Vec<ShapeId> = all.iter().copied().filter(of_another).collect();
        match but.is_empty() {
            true => Cow::Borrowed(frames),
            false => Cow::Owned(deliverable_frames(design, roots, &but)),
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

    /// How the `piece` of operand `of` stands in the deliverable with these `frames`.
    fn stand<'f>(
        &self,
        design: &Design,
        frames: &'f Frames,
        piece: ShapeId,
        of: ShapeId,
    ) -> Result<Stand<'f>, NotHeld> {
        match self.frame(frames, piece) {
            Some(frame) if !matches!(frame.kept, Kept::Changed | Kept::ChangedTool) => Ok(Stand {
                of,
                piece,
                kept: frame.kept,
                place: frame.place.as_deref(),
                member: frame.member,
            }),
            None if self.is_unrelated(design, piece) => match self.free {
                true => Ok(Stand {
                    of,
                    piece,
                    kept: Kept::Whole,
                    place: Some(&[]),
                    member: true,
                }),
                false => Err(NotHeld::Nowhere(of)),
            },
            _ => Err(NotHeld::NotAsItIs(of)),
        }
    }

    /// Whether these pieces stand to each other as they are measured: the members where the lowering puts them,
    /// all else where it was built. One shape by itself does, wherever it is.
    fn together(&self, design: &Design, stand: &[Stand<'_>]) -> Result<Sure, NotHeld> {
        let Some(first) = stand.first() else {
            return Err(NotHeld::Apart);
        };
        let bits: Vec<&Stand<'_>> = stand.iter().filter(|s| !s.member).collect();
        if let Some(piece) = bits
            .iter()
            .find(|s| self.mechanism || !self.built && has_loose_members(design, s.piece))
        {
            return Err(NotHeld::Piece(piece.of));
        }
        if stand.iter().any(|s| s.piece != first.piece) {
            let one_place = stand.iter().all(|s| s.place == first.place) && first.place.is_some();
            let alike = stand.iter().all(|s| s.is_moved_like(first));
            // (Pieces of one member stay together wherever connectors put it.)
            let together = one_place && (self.built || bits.len() == stand.len());
            if !together && !alike {
                return Err(NotHeld::Apart);
            }
            if let Some(piece) = bits.iter().find(|s| !together && s.is_connected()) {
                return Err(NotHeld::Piece(piece.of));
            }
        }
        Ok(sure(stand))
    }

    /// Whether the two operands stand to each other as they are measured, in the deliverable that holds
    /// them with these `frames` ([`Self::beside`]).
    fn standing(
        &self,
        design: &Design,
        frames: &Frames,
        pred: &ObligationPredicate,
    ) -> Result<Sure, NotHeld> {
        let mut stand = Vec::new();
        for id in [pred.a, pred.b] {
            for piece in self.pieces(design, frames, id) {
                stand.push(self.stand(design, frames, piece, id)?);
            }
        }
        self.together(design, &stand)
    }

    /// [`Self::standing`] in one deliverable, `root` with these `frames`; `None` where it says nothing of the
    /// obligation: it has nothing of one of the operands, or one solid of the two alone (`emit machine; emit
    /// lid;`). Of a union it may have some members. They have to stand to each other as they are measured with
    /// the rest of them, which nothing says where connectors place them.
    pub fn standing_in(
        &self,
        design: &Design,
        root: Option<ShapeId>,
        frames: &Frames,
        pred: &ObligationPredicate,
    ) -> Option<Result<Sure, NotHeld>> {
        let frames = &*self.beside(design, self.root(root), frames, pred);
        let mut there: Vec<(ShapeId, Result<Stand<'_>, NotHeld>)> = Vec::new();
        let mut partly = None;
        for id in [pred.a, pred.b] {
            let before = there.len();
            for piece in self.pieces(design, frames, id) {
                let kept = self.frame(frames, piece).map(|frame| frame.kept);
                let free = self.free && self.is_unrelated(design, piece);
                match kept {
                    None if free => {}
                    None | Some(Kept::ChangedTool) => {
                        partly = Some(id);
                        continue;
                    }
                    Some(_) => {}
                }
                there.push((piece, self.stand(design, frames, piece, id)));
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
        let stand: Result<Vec<_>, NotHeld> = there.into_iter().map(|(_, stand)| stand).collect();
        match stand.and_then(|stand| self.together(design, &stand)) {
            Err(why) => Some(Err(why)),
            Ok(_) if !self.built => Some(Err(NotHeld::NotAsItIs(partly))),
            Ok(Sure::Exactly) => None,
            Ok(sure) => Some(Ok(sure)),
        }
    }

    /// [`Self::standing`] where no one deliverable holds both operands: in all of them together. With it,
    /// whether each of the two is in one of them.
    pub fn standing_anywhere(
        &self,
        design: &Design,
        pred: &ObligationPredicate,
    ) -> (bool, Result<Sure, NotHeld>) {
        let all = &*self.beside(design, &self.roots, &self.all, pred);
        let held = [pred.a, pred.b].map(|id| self.holds_some_of(design, all, id));
        (held == [true; 2], self.standing(design, all, pred))
    }

    /// Whether the volume of the operand is that of something emitted, `each` being the deliverables one by one
    /// and their frames. It is the same wherever the operand stands. Of one that is not emitted as such every
    /// member has to be, and those of one body, which counts once what they share, have to stand to each other
    /// as they are measured. Where one deliverable has them all, that is what is asked for; else each as any of
    /// them has it.
    pub fn volume<'f>(
        &self,
        design: &Design,
        each: impl Iterator<Item = (Option<ShapeId>, &'f Frames)>,
        pred: &ObligationPredicate,
    ) -> Result<Sure, NotHeld> {
        let id = pred.a;
        let all = &*self.beside(design, &self.roots, &self.all, pred);
        if self.pieces(design, all, id) == [id] {
            return Ok(sure(&[self.emitted(design, all, id, id)?]));
        }
        let bodies = bodies(design, &[id]);
        let mut told = Vec::new();
        for body in &bodies {
            for &piece in body {
                told.push(self.emitted(design, all, piece, id)?);
            }
            self.is_one_body(design, all, body, id)?;
        }
        let mut at_once: Option<Sure> = None;
        for (root, frames) in each {
            let frames = &*self.beside(design, self.root(root), frames, pred);
            for body in &bodies {
                self.is_one_body(design, frames, body, id)?;
            }
            let pieces = bodies.iter().flatten();
            let stand = pieces.map(|&piece| self.emitted(design, frames, piece, id));
            let stand: Result<Vec<_>, NotHeld> = stand.collect();
            if let (Ok(stand), None | Some(Sure::ForLess(_))) = (stand, at_once) {
                at_once = Some(sure(&stand));
            }
        }
        Ok(at_once.unwrap_or_else(|| sure(&told)))
    }

    /// [`Self::stand`] of a piece whose volume is asked for: no body of its own, which nobody emits.
    fn emitted<'f>(
        &self,
        design: &Design,
        frames: &'f Frames,
        piece: ShapeId,
        of: ShapeId,
    ) -> Result<Stand<'f>, NotHeld> {
        match self.frame(frames, piece) {
            None if self.is_unrelated(design, piece) => Err(NotHeld::Nowhere(of)),
            _ => self.stand(design, frames, piece, of),
        }
    }

    /// Whether those of the members of a `body` that a deliverable with these `frames` holds stand to each other
    /// as they are measured. (Where connectors put the members of a deliverable the measurement asks itself.)
    fn is_one_body(
        &self,
        design: &Design,
        frames: &Frames,
        body: &[ShapeId],
        of: ShapeId,
    ) -> Result<(), NotHeld> {
        let there = body.iter();
        let there = there.filter_map(|&piece| self.emitted(design, frames, piece, of).ok());
        let there: Vec<Stand<'_>> = there.collect();
        let Some((first, others)) = there.split_first() else {
            return Ok(());
        };
        let members = !self.built && there.iter().all(|s| s.member);
        let alike = |s: &Stand<'_>| match members {
            true => s.is_moved_like(first),
            false => s.place.is_some() && s.place == first.place,
        };
        if !others.is_empty() && self.mechanism && !members {
            return Err(NotHeld::Piece(of));
        }
        match others.iter().all(alike) {
            true => Ok(()),
            false => Err(NotHeld::Apart),
        }
    }

    /// Why an obligation is not measured, in words: which operand it is, and what to name instead.
    pub fn explain(
        &self,
        design: &Design,
        obligation: &Obligation,
        pred: &ObligationPredicate,
        why: NotHeld,
    ) -> String {
        let operand = |id| operand(obligation, pred, id);
        match why {
            NotHeld::Apart if pred.a == pred.b => UNFRAMED_MEMBERS.to_string(),
            NotHeld::Apart => UNFRAMED_OPERANDS.to_string(),
            NotHeld::Nowhere(id) => format!(
                "{} is in no emitted deliverable: not measured; left indeterminate, never reported of a \
                 shape that nobody emits",
                operand(id)
            ),
            NotHeld::Piece(id) => format!(
                "{} is only a piece of an emitted part, and a connector may put or turn that part somewhere \
                 else: not measured; left indeterminate, never reported where it is not (name {} instead)",
                operand(id),
                self.emitted_instead(design, id)
            ),
            NotHeld::NotAsItIs(id) => format!(
                "{} is not in the emitted deliverable as it is, only something that has a shape in common \
                 with it (made from it by rounding, hollowing out, …, or another copy): not measured; left \
                 indeterminate, never reported of a shape that nobody emits (name {} instead)",
                operand(id),
                self.emitted_instead(design, id)
            ),
        }
    }

    /// What to say of an obligation that was measured on operand `id` as it was before something is cut from it
    /// on the way to the deliverable: that this proves it, or that it does not.
    pub fn before_the_cut(
        &self,
        design: &Design,
        obligation: &Obligation,
        pred: &ObligationPredicate,
        id: ShapeId,
        proven: bool,
    ) -> String {
        let operand = operand(obligation, pred, id);
        match proven {
            true => format!(
                "; measured on {operand} as it was before the cut: what is emitted is a part of it, so it holds \
                 for that, too"
            ),
            false => format!(
                "; but that is {operand} as it was before the cut, and what is emitted is only a part of it: not \
                 proven, left indeterminate (name {} instead)",
                self.emitted_instead(design, id)
            ),
        }
    }

    /// The shape that is emitted and has something in common with `id`, in words: made from it if there is such
    /// a one. By its name only where there is one name.
    fn emitted_instead(&self, design: &Design, id: ShapeId) -> String {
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
            if shape == id || !frame.member || matches!(kind, Some(ShapeKind::Union)) {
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
        match names.first() {
            Some(name) if names.len() == 1 => format!("`{name}`, which is emitted,"),
            _ => "the emitted shape".to_string(),
        }
    }
}

/// What a measurement of these pieces as they were built is sure of.
fn sure(stand: &[Stand<'_>]) -> Sure {
    let cut = stand.iter().find(|s| s.kept == Kept::Part);
    cut.map_or(Sure::Exactly, |s| Sure::ForLess(s.of))
}

/// Whether connectors may put something in the shape somewhere else when it is lowered by itself: it has
/// members, and interfaces.
fn has_loose_members(design: &Design, id: ShapeId) -> bool {
    let joins = |shape: ShapeId| {
        let kind = design.shapes.get(shape.0).map(|s| &s.kind);
        matches!(kind, Some(ShapeKind::Union | ShapeKind::Fuse))
    };
    let interface = |shape| design.interfaces.iter().any(|i| i.face.shape == shape);
    any_below(design, id, joins) && any_below(design, id, interface)
}

/// The operand `id` of the obligation in words.
fn operand(obligation: &Obligation, pred: &ObligationPredicate, id: ShapeId) -> String {
    match operand_texts(obligation, pred) {
        Some([a, b]) => format!("`{}`", if id == pred.a { a } else { b }),
        None if id == pred.a => "the first operand".to_string(),
        None => "the second operand".to_string(),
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
