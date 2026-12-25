//! What of an operand is measured, and where: the one answer for an obligation on two parts, on one alone and on a
//! volume or a mass. An obligation speaks about what is emitted. So this tells, for one deliverable or for all of
//! them together, which pieces of the operands they hold and where each of them is measured ([`Told`]), or why
//! that cannot be told ([`NotHeld`]). A measurement has no other way to a shape. It says
//!
//! - all of the emitted shape, where the operand is in it with all its material ([`Kept::Whole`]: a member, a
//!   piece of a `fuse`), or is the tool of a `cut` ([`Kept::Tool`]: a hole is where the tool stood);
//! - something, where the operand is a body that something is cut from on the way ([`Kept::Part`]). What is
//!   emitted is a part of it, so only what is so the more the less there is of it is proven ([`Sure`]);
//! - nothing, where the emitted shape was made from it in another way ([`Kept::Changed`]), and for a copy that
//!   nobody emits.
//!
//! And a part that a deliverable moves away from the other operand is not measured where it was built.
//!
//! The part that a pocket is made for is where each deliverable has it, by itself: one that has the pocket and not
//! the part has the part seated in its pocket, where it puts the pocket; one that has the part has it where it puts
//! it; one that has neither says nothing about it ([`seat_parts`]).

use std::borrow::Cow;
use std::collections::{BTreeMap, BTreeSet};

use super::{bodies, Status};
use crate::assembly::{leaf_members, parts_of};
use crate::geom::MemberTransforms;
use crate::ir::{
    Design, ManufacturingResolver, Metric, Obligation, ObligationPredicate, PartManufacturing,
    Shape, ShapeId, ShapeKind,
};

mod fit;
pub(super) use fit::moved_with;
use fit::{frames_in, is_material_of};

/// The detail of an obligation whose two operands the emitted deliverable moves differently.
const UNFRAMED_OPERANDS: &str = "the emitted deliverable places the two operands differently (a `move` / `rotate` / `mirror` or a pattern applies to one and not to the other), and each is measured where it was before that: not measured; left indeterminate, never reported where they are not";

/// The detail of an obligation on one operand, a `union` whose members the emitted deliverable moves
/// differently.
const UNFRAMED_MEMBERS: &str = "the emitted deliverable places the members of the operand differently (a `move` / `rotate` / `mirror` or a pattern applies to one and not to the other), and it is measured where they were before that: not measured; left indeterminate, never reported where they are not";

/// The detail of an obligation whose two operands are members of different emitted deliverables and of no one
/// deliverable together, where connectors place them.
const NO_COMMON_POSE: &str = "the two operands are members of different emitted deliverables and of no one deliverable together, so they never stand together: not measured; left indeterminate, never reported between two poses (emit an assembly that holds both)";

/// [`NO_COMMON_POSE`] of the members of one operand.
const NO_COMMON_POSE_OF_ONE: &str = "the members of the operand are in different emitted deliverables and in no one deliverable together, so they never stand together: not measured; left indeterminate, never reported between two poses (emit an assembly that holds all of them)";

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
    /// Whether it is a member of the deliverable, below nothing but unions and moves.
    member: bool,
    /// Whether the lowering tells where it puts it: it is the deliverable, or directly in a `union` or `fuse`.
    pub placed: bool,
    /// A further copy of a linear pattern: its name means the first one.
    further: bool,
    /// The pocket that it is seated in, a part that the deliverable does not have itself ([`seat_parts`]).
    seat: Option<ShapeId>,
    /// How others of the deliverables have it seated, where some have it themselves.
    also: Option<Box<Frame>>,
}

/// The `move`s, `rotate`s and `mirror`s above a shape that stands there.
fn moves_of(place: &Option<Vec<Step>>) -> Option<Vec<Step>> {
    let moved = |step: &&Step| matches!(step, Step::Move(_));
    let place = place.as_ref()?;
    Some(place.iter().filter(moved).copied().collect())
}

/// Whether a connector places something above a shape that stands there.
fn is_connected(place: &Option<Vec<Step>>) -> bool {
    let connector = |step: &Step| matches!(step, Step::Connector(_));
    place.as_ref().is_none_or(|at| at.iter().any(connector))
}

/// How a deliverable holds the shapes that it is made from.
pub(super) type Frames = BTreeMap<ShapeId, Frame>;

impl Frame {
    /// Whether no `move` of the deliverable is above it. (Copies that the deliverable moves elsewhere are parts
    /// of their own.)
    pub fn is_home(&self) -> bool {
        moves_of(&self.place).is_some_and(|moves| moves.is_empty())
    }

    /// Whether it is all there, and not moved.
    fn is_whole_at_home(&self) -> bool {
        self.kept == Kept::Whole && self.is_home()
    }

    /// Whether the deliverable has material of it, and is not only cut with it.
    fn is_material(&self) -> bool {
        !matches!(self.kept, Kept::Tool | Kept::ChangedTool)
    }

    /// All of these ways to hold one shape together: at one place, or at several.
    fn all<'w>(mut ways: impl Iterator<Item = &'w Frame>) -> Option<Frame> {
        let mut all = ways.next()?.clone();
        for way in ways {
            // (Where a connector puts a member the lowering tells.)
            let members = way.member && all.member;
            if members && moves_of(&way.place) == moves_of(&all.place) {
                if is_connected(&way.place) {
                    all.place.clone_from(&way.place);
                }
            } else if (&way.place, way.seat) != (&all.place, all.seat) {
                all.place = None;
            }
            if way.kept != all.kept {
                all.kept = Kept::Part;
            }
            all.member &= way.member;
            all.placed &= way.placed;
        }
        Some(all)
    }

    /// Of several `ways` to hold one shape the one that an obligation on it is about. A part that is seated in a pocket
    /// is in every copy of that, so all of these have to be at one place.
    fn of(ways: &[Frame]) -> Option<Frame> {
        let seats = || ways.iter().filter(|way| way.seat.is_some());
        let seated = Frame::all(seats().filter(|way| way.is_material()));
        let seated = seated.or_else(|| Frame::all(seats()));
        match (Frame::of_own(ways), seated) {
            (Some(own), Some(seated)) if own.is_material() == seated.is_material() => Some(Frame {
                also: Some(Box::new(seated)),
                ..own
            }),
            (Some(own), Some(_)) if own.is_material() => Some(own),
            (own, seated) => seated.or(own),
        }
    }

    /// [`Self::of`] of what the deliverables have themselves: the one that is not moved, or the first of a linear
    /// pattern, a member before a piece of one, and as it is before a part of it; else all of them, which have to be at
    /// one place. A tool comes last: it is not what the deliverable is made of.
    fn of_own(ways: &[Frame]) -> Option<Frame> {
        let own = |way: &&Frame| way.seat.is_none() && !way.further;
        let first = || ways.iter().filter(own);
        let all = |is: &dyn Fn(&Frame) -> bool| Frame::all(first().filter(|way| is(way)));
        let is = |kept: Kept| move |way: &Frame| way.kept == kept;
        let at_home = |kept: Kept| move |way: &Frame| way.kept == kept && way.is_home();
        let moved = first().any(is(Kept::Whole));
        let changed = first().any(at_home(Kept::Changed));
        all(&|way| way.is_whole_at_home() && way.member && way.placed)
            .or_else(|| all(&|way| way.is_whole_at_home() && way.member))
            .or_else(|| all(&Frame::is_whole_at_home))
            .or_else(|| all(&at_home(Kept::Part)).filter(|_| !changed))
            .or_else(|| all(&|way| moved && matches!(way.kept, Kept::Whole | Kept::Part)))
            .or_else(|| all(&is(Kept::Changed)))
            .or_else(|| all(&is(Kept::Part)))
            .or_else(|| all(&at_home(Kept::Tool)))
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
    /// The members that connectors put somewhere else in it (not known of a mechanism).
    connected: BTreeSet<ShapeId>,
}

/// So many ways to hold one shape are told apart; of more only that it stands at several places
/// ([`Frame::place`]).
const WAYS: usize = 8;

/// Add this `way` to those that are `known`. `false` if it is.
fn add_way(known: &mut Vec<Frame>, way: &mut Frame) -> bool {
    let is_built = matches!(&way.place, Some(place) if place.is_empty());
    if known.len() >= WAYS && !is_built && !(way.member && way.is_whole_at_home()) {
        way.place = None;
    }
    let new = !known.contains(way);
    if new {
        known.push(way.clone());
    }
    new
}

/// The ways in which the deliverable `root` holds the shapes it is made from, without what only the shapes
/// `but` are made from. Every way to hold a shape is gone down once, and there are no more than [`WAYS`]
/// and a few of them, so the walk ends; deterministic.
fn ways_in(design: &Design, root: &Root, but: &[ShapeId]) -> BTreeMap<ShapeId, Vec<Frame>> {
    let member = Frame {
        kept: Kept::Whole,
        place: Some(Vec::new()),
        member: true,
        placed: true,
        further: false,
        seat: None,
        also: None,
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
            // (The first copy of a linear pattern is where its input was built.)
            if let (ShapeKind::LinearPattern { .. }, Some(&x)) = (&shape.kind, shape.inputs.first())
            {
                way.placed = false;
                open.push((x, way));
            }
        }
    }
    seat_parts(design, &mut here, but);
    here
}

/// The part that a pocket is made for, in a deliverable that holds shapes in these ways: one that has the pocket
/// and not the part has the part seated in its pocket, where it puts the pocket. (One that has the part has it where
/// it puts it, and one that has neither says nothing about it.) The shapes `but` were not gone down.
fn seat_parts(design: &Design, here: &mut BTreeMap<ShapeId, Vec<Frame>>, but: &[ShapeId]) {
    let mut seated: BTreeMap<ShapeId, Vec<Frame>> = BTreeMap::new();
    for (&pocket, ways) in here.iter() {
        let Some(part) = part_of_pocket(design, pocket) else {
            continue;
        };
        let mut hidden = but.iter().filter(|id| here.contains_key(id));
        if hidden.any(|&id| any_below(design, id, |shape| shape == part)) {
            continue;
        }
        // (One that is only cut with the pocket, or with the part, has neither, unless there is nothing else.)
        let own = here.get(&part);
        let is_seat = |way: &&Frame| match own {
            Some(own) => way.is_material() && !own.iter().any(Frame::is_material),
            None => true,
        };
        let seat = |way: &Frame| Frame {
            kept: match way.is_material() {
                true => Kept::Whole,
                false => Kept::Tool,
            },
            member: false,
            placed: false,
            seat: Some(pocket),
            ..way.clone()
        };
        let seats = ways.iter().filter(is_seat).map(seat);
        seated.entry(part).or_default().extend(seats);
    }
    for (part, mut ways) in seated {
        here.entry(part).or_default().append(&mut ways);
    }
}

/// The part that the shape is a pocket for, if it is one.
fn part_of_pocket(design: &Design, pocket: ShapeId) -> Option<ShapeId> {
    let shape = design.shapes.get(pocket.0)?;
    let is_pocket = matches!(shape.kind, ShapeKind::PocketToFit { .. });
    shape.inputs.get(1).copied().filter(|_| is_pocket)
}

/// How the deliverables `roots` together hold the shapes they are made from ([`ways_in`]).
fn deliverable_frames<'r>(
    design: &Design,
    roots: impl Iterator<Item = &'r Root>,
    but: &[ShapeId],
) -> Frames {
    let mut all: BTreeMap<ShapeId, Vec<Frame>> = BTreeMap::new();
    for root in roots {
        for (id, ways) in ways_in(design, root, but) {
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
    let is_group = !shape.grouped().is_empty();
    way.kept = match (&shape.kind, way.kept) {
        (_, kept @ (Kept::Changed | Kept::ChangedTool)) => kept,
        (ShapeKind::Fuse, kept) => kept,
        (_, kept) if is_group => kept,
        (ShapeKind::Cut | ShapeKind::CutOpt, Kept::Whole | Kept::Part) if i > 0 => Kept::Tool,
        (ShapeKind::Cut | ShapeKind::CutOpt | ShapeKind::Intersect, Kept::Whole | Kept::Part) => {
            Kept::Part
        }
        (_, Kept::Tool) => Kept::ChangedTool,
        _ => Kept::Changed,
    };
    way.member &= is_group;
    way.placed = matches!(shape.kind, ShapeKind::Union | ShapeKind::Fuse);
    way.further |= matches!(shape.kind, ShapeKind::LinearPattern { .. });
    match (&shape.kind, &mut way.place, input) {
        (kind, place, _) if copies(kind) => *place = None,
        (kind, Some(at), _) if moves(kind) => at.push(Step::Move(shape.id)),
        (ShapeKind::Union | ShapeKind::Fuse, Some(at), Some(x)) if root.connected.contains(x) => {
            at.push(Step::Connector(*x));
        }
        _ => {}
    }
    way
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

/// Whether the shape is a `union`.
pub(super) fn is_union(design: &Design, id: ShapeId) -> bool {
    let shape = design.shapes.get(id.0);
    shape.is_some_and(|shape| matches!(shape.kind, ShapeKind::Union))
}

/// The operands of an obligation: two, or the one that it is about.
fn operands(pred: &ObligationPredicate) -> Vec<ShapeId> {
    match pred.a == pred.b {
        true => vec![pred.a],
        false => vec![pred.a, pred.b],
    }
}

/// What a measurement of the operands says of what a deliverable holds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Sure {
    /// All: it is the same.
    Exactly,
    /// Something is cut from this operand on the way. So it says only what is so the more the less there is of
    /// it.
    ForLess(ShapeId),
    /// The deliverable holds several copies of this operand, and it is of all of them together: of so many pairs with
    /// the other one.
    ForAll(ShapeId, usize),
    /// This pocket is cut or rounded with something else in one body, and it is measured as it was before that. What
    /// fails counts, and only that passes which is so the more the less there is of it.
    AsItWas(ShapeId),
}

/// Where a piece of an operand is measured.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub(super) enum At {
    /// Where the lowering of the deliverable puts this member, or the members of this `union`.
    Placed,
    /// Where it was built, lowered by itself.
    Built,
    /// In this pocket, which is made for it, or the pocket itself; both where the pocket was built.
    Seated(ShapeId),
    /// Where the moves in this member of a deliverable put it, which has it in one body with something else
    /// ([`moved_with`]).
    With(ShapeId),
}

/// A piece of an operand that is measured: a leaf member of it, or all of it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub(super) struct Piece {
    /// The operand.
    of: ShapeId,
    pub shape: ShapeId,
    pub at: At,
}

impl Piece {
    /// The members of a `union` that the deliverable places one by one; else itself.
    pub fn members(self, design: &Design) -> Vec<Piece> {
        let members = match self.at {
            At::Placed => leaf_members(design, self.shape),
            At::Built | At::Seated(_) | At::With(_) => vec![self.shape],
        };
        let members = members.into_iter();
        members.map(|shape| Piece { shape, ..self }).collect()
    }
}

/// What an obligation is measured on. Nothing but [`Held`] can make one.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(super) struct Told {
    /// The deliverable that puts the pieces where they are ([`At::Placed`]). `None`: none of them does.
    pub root: Option<ShapeId>,
    pub sure: Sure,
    /// The deliverables have the members of an operand elsewhere to each other than they are measured, so only what
    /// they hold whatever they share is known (of a volume).
    pub apart: bool,
    pieces: Vec<Piece>,
}

impl Told {
    /// Whether the two are the same shapes in the same places.
    pub fn is_measured_like(&self, other: &Told) -> bool {
        self.root == other.root && self.pieces == other.pieces
    }

    /// The pieces of this operand, in the order of its leaf members.
    pub fn of(&self, id: ShapeId) -> Vec<Piece> {
        let mut pieces = self.pieces.clone();
        pieces.retain(|piece| piece.of == id);
        pieces
    }
}

/// What one deliverable says of an obligation.
pub(super) struct Answer {
    /// It has only some of the members of an operand. What these violate is violated; else it decides nothing.
    pub some: bool,
    pub told: Result<Told, NotHeld>,
}

/// Why an obligation is not measured on a deliverable.
pub(super) enum NotHeld {
    /// It moves the operands, or the members of one, differently.
    Apart,
    /// Each of the two is in another one, and connectors place them there.
    NoCommonPose,
    /// This operand is not in it as it is.
    NotAsItIs(ShapeId),
    /// This operand is only a piece of a member, and nothing says where connectors put it.
    Piece(ShapeId),
    /// This operand has nothing to do with any of them, and nothing says where it stands.
    Nowhere(ShapeId),
    /// This operand is made of another material there than by itself, so its mass says nothing.
    MadeOtherwise(ShapeId),
}

/// How a piece of an operand stands in a deliverable.
struct Stand<'f> {
    piece: Piece,
    kept: Kept,
    place: Cow<'f, Option<Vec<Step>>>,
    member: bool,
    /// It is measured as it was built although connectors place something in the design: a piece of a member, or a
    /// member that the lowering does not name.
    loose: bool,
}

impl Stand<'_> {
    /// Whether the deliverable moves the two alike, wherever connectors put them.
    fn is_moved_like(&self, other: &Stand<'_>) -> bool {
        self.place.is_some() && moves_of(&self.place) == moves_of(&other.place)
    }
}

/// What a measurement of these pieces is sure of.
fn sure(stand: &[Stand<'_>]) -> Sure {
    let cut = stand.iter().find(|s| s.kept == Kept::Part);
    cut.map_or(Sure::Exactly, |s| Sure::ForLess(s.piece.of))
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
    /// The parts that the design has a pocket for.
    fitted: BTreeSet<ShapeId>,
    /// Whether every shape stays where it was built, so that all deliverables have it at one place, but for
    /// their `move`s: no connector places anything.
    pub built: bool,
    /// Printed screws, mechanism joints or printed springs: members may stand at several angles, and on a view
    /// that has them simpler than they are.
    pub mechanism: bool,
}

impl Held {
    /// What the deliverables `roots` hold.
    pub fn new(design: &Design, roots: Vec<ShapeId>, mechanism: bool) -> Held {
        let connected = !design.connectors.is_empty()
            || !design.connections.is_empty()
            || !design.joints.is_empty()
            || !design.rides.is_empty();
        let mut scoped = Cow::Borrowed(design);
        let mut root = |shape: ShapeId| {
            let mut root = Root {
                shape,
                connected: BTreeSet::new(),
            };
            if connected && !mechanism {
                if crate::history::assembly_root(&scoped) != Some(shape) {
                    scoped.to_mut().scope_root = Some(shape);
                }
                let at = MemberTransforms::new(&scoped, Some(shape), false);
                root.connected = at.moved().collect();
            }
            root
        };
        let roots: Vec<Root> = roots.into_iter().map(&mut root).collect();
        Held {
            all: deliverable_frames(design, roots.iter(), &[]),
            roots,
            free: mechanism || crate::geom::design_is_unplaced(design),
            fitted: (0..design.shapes.len())
                .filter_map(|id| part_of_pocket(design, ShapeId(id)))
                .collect(),
            built: !mechanism && !connected,
            mechanism,
        }
    }

    /// How the deliverable `root` holds the shapes that it is made from.
    pub fn frames(&self, design: &Design, root: Option<ShapeId>) -> Frames {
        deliverable_frames(design, self.root(root), &[])
    }

    fn root(&self, shape: Option<ShapeId>) -> impl Iterator<Item = &Root> {
        self.roots
            .iter()
            .filter(move |root| Some(root.shape) == shape)
    }

    /// Whether some deliverable has material of the shape.
    fn is_material(&self, id: ShapeId) -> bool {
        self.all.get(&id).is_some_and(Frame::is_material)
    }

    /// How the deliverable with these `frames` holds the shape. One that is only cut with it says nothing of a
    /// shape that another one has as material (a jig with an impression of the part).
    fn frame<'f>(&self, frames: &'f Frames, id: ShapeId) -> Option<&'f Frame> {
        let frame = frames.get(&id)?;
        (frame.is_material() || !self.is_material(id)).then_some(frame)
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
    /// and no second part. And the part that is seated in the pocket of the other operand is the one in there,
    /// whatever copies of the pocket there are.
    fn beside<'f, 'r>(
        &self,
        design: &Design,
        roots: impl Iterator<Item = &'r Root>,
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
        let mut frames = match but.is_empty() {
            true => Cow::Borrowed(frames),
            false => Cow::Owned(deliverable_frames(design, roots, &but)),
        };
        for &part in all.intersection(&self.fitted) {
            if frames.get(&part).is_some_and(|frame| frame.seat.is_none()) {
                continue;
            }
            let others = all.iter().filter(|other| **other != part);
            let seats = others.map(|&other| self.seat_in(design, &frames, part, other));
            let seats: Option<Vec<Frame>> = seats.collect();
            if let Some(seat) = seats.and_then(|seats| Frame::all(seats.iter())) {
                frames.to_mut().insert(part, seat);
            }
        }
        frames
    }

    /// How a deliverable with these `frames` has the `part` that is seated at one place in the shape `of`, which has the
    /// pocket.
    fn seat_in(
        &self,
        design: &Design,
        frames: &Frames,
        part: ShapeId,
        of: ShapeId,
    ) -> Option<Frame> {
        let outside = match frames.get(&of) {
            Some(frame) => frame.place.clone()?,
            None if self.is_free(design, of) => Vec::new(),
            None => return None,
        };
        let inside = frames_in(design, of).remove(&part)?;
        let place = Some([outside, inside.place.clone()?].concat());
        let is_seated = inside.seat.is_some() && inside.is_material();
        is_seated.then_some(Frame { place, ..inside })
    }

    /// Whether no deliverable has anything to do with the shape: none is made from it, or from
    /// something it is made from itself. (A copy of a part that is only seated somewhere is a body of its own.)
    fn is_unrelated(&self, design: &Design, id: ShapeId) -> bool {
        let is_seated = |shape| self.is_seated(shape) && shape != id;
        !any_below(design, id, |shape| {
            self.all.contains_key(&shape) && !is_seated(shape)
        })
    }

    /// Whether the shape is a body of its own that is measured where it was built although no deliverable holds it,
    /// such as a keep-out room or a reference.
    fn is_free(&self, design: &Design, id: ShapeId) -> bool {
        self.free && self.is_unrelated(design, id)
    }

    /// Whether no deliverable has the shape itself, a part, but one has the pocket that it is seated in.
    fn is_seated(&self, id: ShapeId) -> bool {
        self.all.get(&id).is_some_and(|frame| frame.seat.is_some())
    }

    /// How the piece `shape` of operand `of` stands in the deliverable with these `frames`.
    fn stand<'f>(
        &'f self,
        design: &Design,
        frames: &'f Frames,
        shape: ShapeId,
        of: ShapeId,
    ) -> Result<Stand<'f>, NotHeld> {
        match self.frame(frames, shape) {
            Some(frame) if !matches!(frame.kept, Kept::Changed | Kept::ChangedTool) => {
                Ok(self.held(design, frame, shape, of))
            }
            None if self.is_free(design, shape) => Ok(Stand {
                piece: Piece {
                    of,
                    shape,
                    at: At::Built,
                },
                kept: Kept::Whole,
                place: Cow::Owned(Some(Vec::new())),
                member: true,
                loose: false,
            }),
            None if self.is_unrelated(design, shape) => Err(NotHeld::Nowhere(of)),
            _ => Err(NotHeld::NotAsItIs(of)),
        }
    }

    /// [`Self::stand`] of a piece that a deliverable holds like this.
    fn held<'f>(
        &self,
        design: &Design,
        frame: &'f Frame,
        shape: ShapeId,
        of: ShapeId,
    ) -> Stand<'f> {
        let told = frame.member && (frame.placed || is_union(design, shape));
        let at = match frame.seat {
            Some(pocket) => At::Seated(pocket),
            None if told && !self.built => At::Placed,
            None => At::Built,
        };
        Stand {
            piece: Piece { of, shape, at },
            kept: frame.kept,
            place: Cow::Borrowed(&frame.place),
            member: frame.member,
            loose: at == At::Built && !self.built,
        }
    }

    /// What is measured where the pieces of the operands stand like this in the deliverable `root`, or in several
    /// (`None`). They have to stand to each other as they are measured: the members where the lowering puts them,
    /// all else where it was built. One shape by itself does, wherever it is.
    fn together(
        &self,
        design: &Design,
        root: Option<ShapeId>,
        stand: &[Stand<'_>],
    ) -> Result<Told, NotHeld> {
        let Some(first) = stand.first() else {
            return Err(NotHeld::Apart);
        };
        let mut loose = stand.iter().filter(|s| s.loose);
        let unknown = |s: &&Stand<'_>| self.mechanism || has_loose_members(design, s.piece.shape);
        if let Some(s) = loose.clone().find(unknown) {
            return Err(NotHeld::Piece(s.piece.of));
        }
        if stand.iter().any(|s| s.piece.shape != first.piece.shape) {
            if !stand.iter().all(|s| s.is_moved_like(first)) {
                return Err(NotHeld::Apart);
            }
            // (Pieces of one member stay together wherever connectors put it.)
            let one_member = stand.iter().all(|s| s.loose && s.place == first.place);
            if let Some(s) = loose.find(|s| !one_member && is_connected(&s.place)) {
                return Err(NotHeld::Piece(s.piece.of));
            }
            // (Where connectors put a pocket nothing says here.)
            let seated = |s: &&Stand<'_>| matches!(s.piece.at, At::Seated(_));
            if let Some(s) = stand.iter().find(|s| !self.built && seated(s)) {
                return Err(NotHeld::Nowhere(s.piece.of));
            }
        }
        Ok(Told {
            root: root.filter(|_| !self.built),
            sure: sure(stand),
            apart: false,
            pieces: stand.iter().map(|s| s.piece).collect(),
        })
    }

    /// The pieces with each operand in one, where all of them are where they were built: then so is the operand.
    fn joined(&self, pieces: &[Piece]) -> Vec<Piece> {
        let mut joined: Vec<Piece> = Vec::new();
        for piece in pieces {
            let mut siblings = pieces.iter().filter(|other| other.of == piece.of);
            let whole = self.built && siblings.all(|other| other.at == At::Built);
            let shape = if whole { piece.of } else { piece.shape };
            let piece = Piece { shape, ..*piece };
            if !joined.contains(&piece) {
                joined.push(piece);
            }
        }
        joined
    }

    /// What is measured of the operands in the deliverable `root` with these `frames`, or in several (`None`).
    fn told(
        &self,
        design: &Design,
        root: Option<ShapeId>,
        frames: &Frames,
        pred: &ObligationPredicate,
    ) -> Result<Told, NotHeld> {
        let mut stand = Vec::new();
        for id in operands(pred) {
            for shape in self.pieces(design, frames, id) {
                stand.push(self.stand(design, frames, shape, id)?);
            }
        }
        let told = self.together(design, root, &stand)?;
        Ok(Told {
            pieces: self.joined(&told.pieces),
            ..told
        })
    }

    /// What is measured of an obligation in one deliverable, `root` with these `frames`; `None` where it says
    /// nothing of it: it has nothing of one of the operands, or one solid of the two alone (`emit machine; emit
    /// lid;`), or some members of a union as they were built, where another deliverable measures them with the rest.
    pub fn told_in(
        &self,
        design: &Design,
        root: Option<ShapeId>,
        frames: &Frames,
        pred: &ObligationPredicate,
    ) -> Option<Answer> {
        if let Some(fit) = design.fit_pair(pred.a, pred.b) {
            let told = self.fit_in(design, root, frames, fit)?;
            return Some(Answer { some: false, told });
        }
        let frames = &*self.beside(design, self.root(root), frames, pred);
        let mut there: Vec<(ShapeId, Result<Stand<'_>, NotHeld>)> = Vec::new();
        let (mut held, mut partly) = (false, false);
        let mut all: Vec<Piece> = Vec::new();
        for id in operands(pred) {
            let before = there.len();
            for shape in self.pieces(design, frames, id) {
                match self.frame(frames, shape).map(|frame| frame.kept) {
                    None if self.is_free(design, shape) => {}
                    None | Some(Kept::ChangedTool) => {
                        partly = true;
                        let seat = self.all.get(&shape).and_then(|frame| frame.seat);
                        let at = seat.map_or(At::Built, At::Seated);
                        all.push(Piece { of: id, shape, at });
                        continue;
                    }
                    Some(_) => held = true,
                }
                let stand = self.stand(design, frames, shape, id);
                all.extend(stand.as_ref().map(|stand| stand.piece));
                there.push((shape, stand));
            }
            if there.len() == before {
                return None;
            }
        }
        let one_solid = there.iter().all(|(shape, _)| *shape == there[0].0);
        if !held || partly && one_solid {
            return None;
        }
        let stand: Result<Vec<_>, NotHeld> = there.into_iter().map(|(_, stand)| stand).collect();
        let told = stand.and_then(|stand| self.together(design, root, &stand));
        if partly && self.built && matches!(&told, Ok(told) if told.sure == Sure::Exactly) {
            return None;
        }
        Some(Answer {
            some: partly,
            told: told.map(|told| Told {
                pieces: match self.built {
                    true => self.joined(&all),
                    false => self.joined(&told.pieces),
                },
                ..told
            }),
        })
    }

    /// [`Self::told_in`] where no one deliverable holds both operands: in all of them together. A part that some of
    /// them have themselves, and of which others have only the pocket, is told in both places.
    pub fn told_of_all(
        &self,
        design: &Design,
        pred: &ObligationPredicate,
    ) -> Vec<Result<Told, NotHeld>> {
        if let Some(fit @ (pocket, _)) = design.fit_pair(pred.a, pred.b) {
            // (No deliverable has the pocket.)
            let stand = self.stand(design, &self.all, pocket, pocket);
            return vec![stand.map(|_| self.seated(design, pocket, fit))];
        }
        let mut all = self.beside(design, self.roots.iter(), &self.all, pred);
        let told = |frames: &Frames| {
            let told = self.told(design, None, frames, pred);
            let known = !matches!(told, Err(NotHeld::NotAsItIs(_) | NotHeld::Nowhere(_)));
            let held = |&id: &ShapeId| self.holds_some_of(design, frames, id);
            match !self.built && known && [pred.a, pred.b].iter().all(held) {
                true => Err(NotHeld::NoCommonPose),
                false => told,
            }
        };
        let mut each = vec![told(&all)];
        let mut both = 0;
        for id in operands(pred) {
            for leaf in leaf_members(design, id) {
                if let Some(also) = all.get(&leaf).and_then(|frame| frame.also.clone()) {
                    all.to_mut().insert(leaf, *also);
                    both += 1;
                }
            }
        }
        if both > 0 {
            each.push(told(&all));
        }
        // (Of several such parts not every one is told with every other.)
        if both > 1 {
            each.push(Err(NotHeld::Apart));
        }
        each
    }

    /// [`Self::volume`] for a `volume`, `mass` or `weight`. The last two say nothing where what is emitted of the operand
    /// is of another material. (A process or an infill makes no part heavier than the solid one of that material.)
    pub fn told_of_volume(
        &self,
        design: &Design,
        each: &[(Option<ShapeId>, &Frames)],
        all: bool,
        pred: &ObligationPredicate,
        resolver: &ManufacturingResolver<'_>,
    ) -> Result<Told, NotHeld> {
        let told = self.volume(design, each, all, pred)?;
        let roots: Vec<ShapeId> = each.iter().filter_map(|(root, _)| *root).collect();
        let is_other = |piece: &Piece| {
            let own = resolver.part(piece.shape).material;
            let made = emitted_of(design, &roots, piece.shape, resolver);
            let mut made = made.iter().filter_map(|part| part.material);
            own.is_some_and(|own| made.any(|made| own != made))
        };
        match pred.metric != Metric::Volume && told.pieces.iter().any(is_other) {
            true => Err(NotHeld::MadeOtherwise(pred.a)),
            false => Ok(told),
        }
    }

    /// What is measured of the volume of the operand: every leaf member by itself, `each` being the deliverables
    /// one by one that can be built (`all`: every one can) and their frames. It is the same wherever the operand
    /// stands. Of one that is not emitted as such every member has to be, and what those of one body share, which
    /// counts once, is known where they stand to each other as they are measured. Where one deliverable has them
    /// all, that is what is asked for; else each as any of them has it.
    fn volume(
        &self,
        design: &Design,
        each: &[(Option<ShapeId>, &Frames)],
        all: bool,
        pred: &ObligationPredicate,
    ) -> Result<Told, NotHeld> {
        let id = pred.a;
        let roots = || each.iter().flat_map(|(root, _)| self.root(*root));
        let frames = match all {
            true => Cow::Borrowed(&self.all),
            false => Cow::Owned(deliverable_frames(design, roots(), &[])),
        };
        let all = &*self.beside(design, roots(), &frames, pred);
        let told = |sure, apart| {
            let leaves = leaf_members(design, id).into_iter();
            let at = At::Built;
            Told {
                root: None,
                sure,
                apart,
                pieces: leaves.map(|shape| Piece { of: id, shape, at }).collect(),
            }
        };
        if self.pieces(design, all, id) == [id] {
            return Ok(told(sure(&[self.emitted(design, all, id, id)?]), false));
        }
        let bodies = bodies(design, &[id]);
        let is_apart = |frames: &Frames| {
            let mut bodies = bodies.iter();
            bodies.any(|body| !self.is_one_body(design, frames, body, id))
        };
        let mut apart = is_apart(all);
        let mut stand = Vec::new();
        for &piece in bodies.iter().flatten() {
            stand.push(self.emitted(design, all, piece, id)?);
        }
        let mut at_once: Option<Sure> = None;
        for (root, frames) in each {
            let frames = &*self.beside(design, self.root(*root), frames, pred);
            apart |= is_apart(frames);
            let pieces = bodies.iter().flatten();
            let stand = pieces.map(|&piece| self.emitted(design, frames, piece, id));
            let stand: Result<Vec<_>, NotHeld> = stand.collect();
            if let (Ok(stand), None | Some(Sure::ForLess(_))) = (stand, at_once) {
                at_once = Some(sure(&stand));
            }
        }
        Ok(told(at_once.unwrap_or_else(|| sure(&stand)), apart))
    }

    /// [`Self::stand`] of a piece whose volume is asked for: no body of its own, which nobody emits.
    fn emitted<'f>(
        &'f self,
        design: &Design,
        frames: &'f Frames,
        piece: ShapeId,
        of: ShapeId,
    ) -> Result<Stand<'f>, NotHeld> {
        let made_from_it = |root: &Root| any_below(design, root.shape, |shape| shape == piece);
        let is_guest = self.is_seated(piece) && !self.roots.iter().any(made_from_it);
        match is_guest || self.is_unrelated(design, piece) {
            true => Err(NotHeld::Nowhere(of)),
            false => self.stand(design, frames, piece, of),
        }
    }

    /// Whether those of the members of a `body` that a deliverable with these `frames` holds stand to each other
    /// as they are measured. (Where connectors put the members of a deliverable the measurement asks itself.)
    fn is_one_body(&self, design: &Design, frames: &Frames, body: &[ShapeId], of: ShapeId) -> bool {
        let there = body.iter();
        let there = there.filter_map(|&piece| self.emitted(design, frames, piece, of).ok());
        let there: Vec<Stand<'_>> = there.collect();
        let Some((first, others)) = there.split_first() else {
            return true;
        };
        let members = !self.built && there.iter().all(|s| s.member);
        let mut others = others.iter();
        others.all(|s| match members {
            true => s.is_moved_like(first),
            false => !self.mechanism && s.place.is_some() && s.place == first.place,
        })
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
            NotHeld::Apart => {
                let moved = |id: &ShapeId| !self.all.get(id).is_some_and(Frame::is_home);
                let ids = operands(pred).into_iter();
                let instead = ids.filter(|id| pred.a == pred.b || moved(id));
                let elsewhere = |id| self.is_free(design, id) || self.is_seated(id);
                let instead = instead.map(|id| match elsewhere(id) {
                    true => format!("{} after it is put into the deliverable, too", operand(id)),
                    false => {
                        let emitted = self.emitted_instead(design, &operand(id), id);
                        format!("{emitted} instead of {}", operand(id))
                    }
                });
                let instead: Vec<String> = instead.collect();
                let what = match pred.a == pred.b {
                    true => UNFRAMED_MEMBERS,
                    false => UNFRAMED_OPERANDS,
                };
                match instead.is_empty() {
                    true => what.to_string(),
                    false => format!("{what} (name {})", instead.join(" and ")),
                }
            }
            NotHeld::NoCommonPose if pred.a == pred.b => NO_COMMON_POSE_OF_ONE.to_string(),
            NotHeld::NoCommonPose => NO_COMMON_POSE.to_string(),
            NotHeld::Nowhere(id) => format!(
                "{}{} is in no emitted deliverable, and nothing says where it stands: not measured; left \
                 indeterminate, never reported of a shape that nobody emits (put it into the deliverable, as \
                 `reference(…)` if it is not made)",
                if is_union(design, id) { "a member of " } else { "" },
                operand(id)
            ),
            NotHeld::MadeOtherwise(id) => format!(
                "what is emitted of {} is of another material: not measured; left indeterminate, never reported \
                 of a part that nobody makes (name {} instead)",
                operand(id),
                self.emitted_instead(design, &operand(id), id)
            ),
            NotHeld::Piece(id) => format!(
                "{} is only a piece of an emitted part, and a connector may put or turn that part somewhere \
                 else: not measured; left indeterminate, never reported where it is not (name {} instead)",
                operand(id),
                self.emitted_instead(design, &operand(id), id)
            ),
            NotHeld::NotAsItIs(id) => format!(
                "{} is not in the emitted deliverable as it is, only something that has a shape in common \
                 with it (made from it by rounding, hollowing out, …, or another copy): not measured; left \
                 indeterminate, never reported of a shape that nobody emits (name {} instead)",
                operand(id),
                self.emitted_instead(design, &operand(id), id)
            ),
        }
    }

    /// Which deliverable it is, in words, that has only some members of the operands ([`Answer::some`]), and which.
    pub fn some_in(
        &self,
        design: &Design,
        root: Option<ShapeId>,
        frames: &Frames,
        pred: &ObligationPredicate,
    ) -> String {
        let number = self.roots.iter().position(|x| Some(x.shape) == root);
        let number = number.map_or(String::new(), |at| format!(" #{}", at + 1));
        let leaves = operands(pred)
            .into_iter()
            .flat_map(|id| leaf_members(design, id));
        let there = leaves.filter(|&leaf| self.frame(frames, leaf).is_some());
        let names: BTreeSet<String> = there.filter_map(|leaf| name_of(design, leaf)).collect();
        let names: Vec<String> = names.iter().map(|name| format!("`{name}`")).collect();
        let has = match &names[..] {
            [] => "some members".to_string(),
            names => names.join(", "),
        };
        format!(
            "; that is in emitted deliverable{number}, which has only {has} of what is asked for"
        )
    }

    /// What to say of an obligation that was measured on something else than the operand as the deliverable has it
    /// ([`Sure`]): that this proves the verdict (`proven`), or that it does not.
    pub fn how_sure(
        &self,
        design: &Design,
        obligation: &Obligation,
        pred: &ObligationPredicate,
        sure: Sure,
        proven: Option<Status>,
    ) -> String {
        let operand = |id| operand(obligation, pred, id);
        let (on, id) = match sure {
            Sure::Exactly => return String::new(),
            Sure::ForLess(id) => return self.before_the_cut(design, operand(id), id, proven),
            Sure::ForAll(id, _) => (
                format!(
                    "all copies of {} that the deliverable holds, together",
                    operand(id)
                ),
                id,
            ),
            Sure::AsItWas(id) => (
                format!(
                    "{} as it was before it was cut or rounded with something else in one body",
                    operand(id)
                ),
                id,
            ),
        };
        match proven {
            Some(_) => format!("; measured on {on}"),
            None => format!(
                "; but measured on {on}: not proven, left indeterminate (name {} instead)",
                self.emitted_instead(design, &operand(id), id)
            ),
        }
    }

    /// [`Self::how_sure`] of an `operand` that something is cut from on the way to the deliverable.
    fn before_the_cut(
        &self,
        design: &Design,
        operand: String,
        id: ShapeId,
        proven: Option<Status>,
    ) -> String {
        let proven = proven.map(|status| match status {
            Status::Fail => "is violated by",
            _ => "holds for",
        });
        match proven {
            Some(so) => format!(
                "; measured on {operand} as it was before the cut: what is emitted is a part of it, so it {so} \
                 that, too"
            ),
            None => format!(
                "; but that is {operand} as it was before the cut, and what is emitted is only a part of it: not \
                 proven, left indeterminate (name {} instead)",
                self.emitted_instead(design, &operand, id)
            ),
        }
    }

    /// What is emitted and has something in common with `id`, in words: made from it if there is such a shape. By
    /// name where there is one. (Not what is in `id` itself: naming that says no more.)
    fn emitted_instead(&self, design: &Design, operand: &str, id: ShapeId) -> String {
        let mut own = BTreeSet::new();
        any_below(design, id, |shape| !own.insert(shape));
        let name = |shape| name_of(design, shape);
        let (mut made_from_it, mut related) = (BTreeSet::new(), BTreeSet::new());
        for (&shape, frame) in &self.all {
            let kind = design.shapes.get(shape.0).map(|s| &s.kind);
            let is_union = matches!(kind, Some(ShapeKind::Union));
            if own.contains(&shape) || !frame.member || is_union {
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
        let mut names: Vec<String> = names.iter().map(|name| format!("`{name}`")).collect();
        // (`move(a, …)` in a `union` goes by the name of `a`.)
        names.retain(|name| name != operand);
        match &names[..] {
            [] => "the emitted shape, which may need a `let` of its own,".to_string(),
            [name] => format!("{name}, which is emitted,"),
            names => format!("one of {}, which are emitted,", names.join(", ")),
        }
    }
}

/// The name that a design can use for the shape: the one it has as a member, else that of the part.
fn name_of(design: &Design, shape: ShapeId) -> Option<String> {
    // (A member that is written as a call has the name of the function, one of a list its number, and one of a
    // group the names above it.)
    let is_name = |name: &String| {
        let letters = name.chars().all(|c| c.is_alphanumeric() || c == '_');
        letters && !crate::eval::is_builtin(name)
    };
    let names = design.member_names.iter().filter(|(id, _)| *id == shape);
    let in_assembly = names.map(|(_, name)| name.clone()).find(is_name);
    let in_union = || {
        let unions = design.shapes.iter().filter(|s| s.inputs.contains(&shape));
        let mut names = unions.filter_map(|s| {
            let at = s.inputs.iter().position(|input| *input == shape)?;
            design.union_member_names(s.id)?.get(at)?.clone()
        });
        names.find(is_name)
    };
    let of_part = || design.part_name(shape).map(str::to_string);
    in_assembly.or_else(in_union).or_else(of_part)
}

/// How the parts are made that the deliverables `roots` have of this `piece`: itself, or where it is no member of any of
/// them, the members that are made from it. (One of those that has no material of its own is of that of the piece.)
pub(super) fn emitted_of(
    design: &Design,
    roots: &[ShapeId],
    piece: ShapeId,
    resolver: &ManufacturingResolver<'_>,
) -> Vec<PartManufacturing> {
    let mut members = parts_of(design, roots);
    match members.contains(&piece) {
        true => members = vec![piece],
        false => members.retain(|&member| is_material_of(design, member, piece)),
    }
    members.iter().map(|&x| resolver.part(x)).collect()
}

/// Whether connectors may put something in the shape somewhere else when it is lowered by itself: it has
/// members, and interfaces.
pub(super) fn has_loose_members(design: &Design, id: ShapeId) -> bool {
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
