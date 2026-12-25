//! What of an operand is measured, and where: the one answer for an obligation on two parts, on one alone and on a
//! volume or a mass. An obligation speaks about what is emitted. So this tells, for one deliverable or for all of
//! them together, which pieces of the operands they hold and where each of them is measured ([`Told`]), or why
//! that cannot be told ([`NotHeld`]). A measurement has no other way to a shape. It says
//!
//! - all of the emitted shape, where the operand is in it with all its material ([`Kept::Whole`]: a member, a
//!   piece of a `fuse`, a slice that is cut out of one of these to measure it, [`add_pieces`]), or is the tool of a
//!   `cut` ([`Kept::Tool`]: a hole is where the tool stood);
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

use super::{bodies, sparse_infill, Status};
use crate::assembly::{leaf_members, parts_of};
use crate::geom::MemberTransforms;
use crate::ir::{
    Design, ManufacturingResolver, Metric, Obligation, ObligationPredicate, PartManufacturing,
    Shape, ShapeId, ShapeKind, ThreadKind,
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
    /// A piece of several members that do not stand to each other as they were built, or of a part that is only
    /// seated there ([`add_pieces`]).
    Apart,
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
    /// The shapes of the deliverable that it is a piece of, or the same as, where it is none of them itself
    /// ([`add_pieces`]).
    pub from: BTreeSet<ShapeId>,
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

    /// Whether there is material of it as it is: all of it, or a part.
    fn is_as_it_is(&self) -> bool {
        matches!(self.kept, Kept::Whole | Kept::Part)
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
            all.from.extend(&way.from);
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
            .or_else(|| all(&is(Kept::Apart)))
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
        from: BTreeSet::new(),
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

/// The leaf members of the operands that the obligations of a design ask for.
#[derive(Default)]
struct Wanted {
    /// Those that are looked for among the shapes of a deliverable, and among what is cut out of these.
    leaves: BTreeSet<ShapeId>,
    /// Those that no deliverable has like that. They are looked for among the shapes that are the same by construction
    /// as well, such as a part function that is called once more with the same numbers. (So the parts of a machine in
    /// one pose are not looked for in another one.)
    lost: BTreeSet<ShapeId>,
    /// Equal numbers for shapes that are the same by construction, where there are lost ones.
    same: Vec<Option<usize>>,
}

impl Wanted {
    fn new(design: &Design) -> Wanted {
        let predicates = design.obligations.iter();
        let predicates = predicates.filter_map(|o| o.predicate.as_ref());
        let leaves = predicates.flat_map(|pred| parts_of(design, &[pred.a, pred.b]));
        Wanted {
            leaves: leaves.collect(),
            ..Wanted::default()
        }
    }

    /// Put aside those that the deliverables with these `frames` have nothing to do with. Whether there are any.
    fn put_aside(&mut self, design: &Design, frames: &Frames) -> bool {
        let kept = |id: &ShapeId| frames.get(id).map(|frame| frame.kept);
        let is_lost = |id: &ShapeId| matches!(kept(id), None | Some(Kept::Apart));
        self.lost = self.leaves.iter().copied().filter(is_lost).collect();
        self.leaves.retain(|id| !self.lost.contains(id));
        if !self.lost.is_empty() {
            let canon = crate::joint::Canon::new(design);
            let ids = (0..design.shapes.len()).map(ShapeId);
            self.same = ids.map(|id| canon.id(id)).collect();
        }
        !self.lost.is_empty()
    }
}

/// Add to the shapes that a deliverable holds (`here`) the pieces of them that are `wanted`: what is cut out of one of
/// them, or of several, to measure it is all there, where that one is. These members of it are `connected`.
fn add_pieces(
    design: &Design,
    connected: &BTreeSet<ShapeId>,
    here: &mut BTreeMap<ShapeId, Vec<Frame>>,
    wanted: &Wanted,
) {
    let mut found: Vec<(ShapeId, Vec<Frame>)> = Vec::new();
    for (leaves, with_twins) in [(&wanted.leaves, false), (&wanted.lost, true)] {
        let is_missing = |id: &&ShapeId| {
            here.get(id)
                .is_none_or(|ways| !ways.iter().any(Frame::is_as_it_is))
        };
        let missing: Vec<ShapeId> = leaves.iter().filter(is_missing).copied().collect();
        let mut twins: BTreeMap<usize, Vec<ShapeId>> = BTreeMap::new();
        for &id in here.keys().filter(|_| with_twins && !missing.is_empty()) {
            if let Some(&Some(same)) = wanted.same.get(id.0) {
                twins.entry(same).or_default().push(id);
            }
        }
        let twins_of = |id: ShapeId| {
            let same = wanted.same.get(id.0).copied().flatten();
            let twins = same.and_then(|same| twins.get(&same)).into_iter().flatten();
            twins.filter(|of| !is_joined_by(design, **of, connected))
        };
        let mut pieces: BTreeMap<ShapeId, Vec<Frame>> = BTreeMap::new();
        for id in missing {
            let mut below = BTreeSet::new();
            any_below(design, id, |shape| !below.insert(shape));
            // (The inputs of a shape come before it.)
            for x in below {
                if let Some(shape) = design.shapes.get(x.0).filter(|_| !pieces.contains_key(&x)) {
                    let mut ways: Vec<Frame> = ways_of_piece(here, x).collect();
                    if !ways.iter().any(Frame::is_as_it_is) {
                        ways.extend(twins_of(x).flat_map(|&of| ways_of_piece(here, of)));
                    }
                    if !ways.iter().any(Frame::is_as_it_is) {
                        ways.extend(cut_out_of(shape, &pieces));
                    }
                    let mut known = Vec::new();
                    for mut way in ways {
                        add_way(&mut known, &mut way);
                    }
                    pieces.insert(x, known);
                }
            }
            let mut ways = pieces.get(&id).cloned().unwrap_or_default();
            // (A plain box of the same size is a body of its own, unless it is in the same place.)
            let is_plain = |shape: &Shape| {
                let kind = &shape.kind;
                shape.inputs.is_empty() && !matches!(kind, ShapeKind::ImportedSolid { .. })
            };
            if with_twins && design.shapes.get(id.0).is_some_and(is_plain) {
                ways.retain(|way| way.place.as_ref().is_some_and(Vec::is_empty));
            }
            found.push((id, ways));
        }
    }
    // (What is there in another way stays that, if it is no piece as it is.)
    found.retain(|(id, ways)| {
        ways.iter().any(Frame::is_as_it_is) || !ways.is_empty() && !here.contains_key(id)
    });
    here.extend(found);
}

/// The ways to hold the shape `of` in a deliverable (`here`) as those of a piece of it.
fn ways_of_piece(
    here: &BTreeMap<ShapeId, Vec<Frame>>,
    of: ShapeId,
) -> impl Iterator<Item = Frame> + '_ {
    let ways = here.get(&of).into_iter().flatten();
    ways.map(move |way| Frame {
        kept: way.seat.map_or(way.kept, |_| Kept::Apart),
        member: false,
        placed: false,
        seat: None,
        from: BTreeSet::from([of]),
        ..way.clone()
    })
}

/// The ways in which a deliverable holds what is cut out of its shapes, given those of the inputs.
fn cut_out_of(shape: &Shape, pieces: &BTreeMap<ShapeId, Vec<Frame>>) -> Vec<Frame> {
    let of = |input: &ShapeId| pieces.get(input).map_or(&[][..], |ways| ways);
    let inputs = shape.inputs.iter();
    match shape.kind {
        ShapeKind::Cut | ShapeKind::CutOpt => inputs.take(1).flat_map(of).cloned().collect(),
        ShapeKind::Intersect => inputs.flat_map(of).cloned().collect(),
        // Of several members, where they stand to each other as they were built.
        ShapeKind::Union | ShapeKind::Fuse => {
            let each = inputs.filter_map(|input| Frame::of(of(input)));
            let each: Vec<Frame> = each.filter(Frame::is_material).collect();
            let are_all = each.len() == shape.inputs.len();
            // (With one that is not in the deliverable it is no piece of that.)
            let all = Frame::all(each.iter()).filter(|all| are_all || !all.is_home());
            let all = all.map(|all| Frame {
                kept: match all.kept {
                    kept if are_all && all.place.is_some() => kept,
                    Kept::Whole | Kept::Apart => Kept::Apart,
                    _ => Kept::Changed,
                },
                ..all
            });
            all.into_iter().collect()
        }
        _ => Vec::new(),
    }
}

/// Whether connectors put something in the shape somewhere else, where these members are `connected`.
fn is_joined_by(design: &Design, id: ShapeId, connected: &BTreeSet<ShapeId>) -> bool {
    !connected.is_empty()
        && any_below(design, id, |shape| {
            let shape = design.shapes.get(shape.0);
            shape.is_some_and(|shape| {
                matches!(shape.kind, ShapeKind::Union | ShapeKind::Fuse)
                    && shape.inputs.iter().any(|x| connected.contains(x))
            })
        })
}

/// The part that the shape is a pocket for, if it is one.
fn part_of_pocket(design: &Design, pocket: ShapeId) -> Option<ShapeId> {
    let shape = design.shapes.get(pocket.0)?;
    let is_pocket = matches!(shape.kind, ShapeKind::PocketToFit { .. });
    shape.inputs.get(1).copied().filter(|_| is_pocket)
}

/// How the deliverables `roots` together hold the shapes they are made from ([`ways_in`]), and the pieces of them that
/// are `wanted`.
fn deliverable_frames<'r>(
    design: &Design,
    roots: impl Iterator<Item = &'r Root>,
    but: &[ShapeId],
    wanted: &Wanted,
) -> Frames {
    let mut all: BTreeMap<ShapeId, Vec<Frame>> = BTreeMap::new();
    let mut connected = BTreeSet::new();
    for root in roots {
        let mut here = ways_in(design, root, but);
        add_pieces(design, &root.connected, &mut here, wanted);
        connected.extend(&root.connected);
        for (id, ways) in here {
            let known = all.entry(id).or_default();
            for mut way in ways {
                add_way(known, &mut way);
            }
        }
    }
    // (One of several members that are in different deliverables.)
    add_pieces(design, &connected, &mut all, wanted);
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
        (_, kept @ (Kept::Apart | Kept::Changed | Kept::ChangedTool)) => kept,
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
    /// No deliverable holds this shape, so its volume is that of the shape that was named, and is told so.
    Alone(ShapeId),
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
#[derive(Clone, Debug, PartialEq)]
pub(super) struct Told {
    /// The deliverable that puts the pieces where they are ([`At::Placed`]). `None`: none of them does.
    pub root: Option<ShapeId>,
    pub sure: Sure,
    /// The deliverables have the members of an operand elsewhere to each other than they are measured, so only what
    /// they hold whatever they share is known (of a volume).
    pub apart: bool,
    /// The least infill that what is emitted of a piece is printed with, where that is a sparse one (of a mass).
    pub infill: BTreeMap<ShapeId, f64>,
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
    wanted: Wanted,
    /// The members that connectors move where a shape is lowered by itself.
    moved: BTreeSet<ShapeId>,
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
        let mut connected_in = |root: Option<ShapeId>| {
            if !connected && !mechanism {
                return BTreeSet::new();
            }
            if crate::history::assembly_root(&scoped) != root {
                scoped.to_mut().scope_root = root;
            }
            let mut moved = turned(&scoped, root);
            moved.extend(MemberTransforms::new(&scoped, root, false).moved());
            moved
        };
        let own_root = crate::history::assembly_root(design);
        let moved = connected_in(own_root);
        let roots = roots.into_iter().map(|shape| Root {
            shape,
            connected: match Some(shape) == own_root {
                true => moved.clone(),
                false => connected_in(Some(shape)),
            },
        });
        let roots: Vec<Root> = roots.collect();
        let mut wanted = Wanted::new(design);
        let mut all = deliverable_frames(design, roots.iter(), &[], &wanted);
        if wanted.put_aside(design, &all) {
            all = deliverable_frames(design, roots.iter(), &[], &wanted);
        }
        Held {
            all,
            roots,
            wanted,
            moved,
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
        deliverable_frames(design, self.root(root), &[], &self.wanted)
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
            None | Some(Kept::Apart | Kept::Changed | Kept::ChangedTool) => false,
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
            false => Cow::Owned(deliverable_frames(design, roots, &but, &self.wanted)),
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
            Some(frame) if matches!(frame.kept, Kept::Whole | Kept::Part | Kept::Tool) => {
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
        let in_question = |x: &&Root| root.is_none_or(|root| x.shape == root);
        let unknown = |s: &&Stand<'_>| {
            let is_joined = |by: &BTreeSet<ShapeId>| is_joined_by(design, s.piece.shape, by);
            let mut roots = self.roots.iter().filter(in_question);
            // (A `union` by itself is put together by its own connectors.)
            let by_itself = || MemberTransforms::of_unions(design, Some(s.piece.shape));
            let own = is_union(design, s.piece.shape).then(by_itself);
            is_joined(&self.moved)
                || own.is_some_and(|own| own.map_or(true, |own| is_joined(&own.moved().collect())))
                || roots.any(|root| is_joined(&root.connected))
                || is_less_on_view(design, s.piece.shape)
        };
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
            infill: BTreeMap::new(),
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
            // (No deliverable has this pocket.)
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
        let mut told = self.volume(design, each, all, pred)?;
        if pred.metric == Metric::Volume {
            return Ok(told);
        }
        let roots: Vec<ShapeId> = each.iter().filter_map(|(root, _)| *root).collect();
        for piece in &told.pieces {
            let own = resolver.part(piece.shape);
            let made = self.emitted_of(design, &roots, piece.shape, resolver);
            let mut materials = made.iter().filter_map(|part| part.material);
            if own
                .material
                .is_some_and(|own| materials.any(|made| own != made))
            {
                return Err(NotHeld::MadeOtherwise(pred.a));
            }
            let made = if made.is_empty() { vec![own] } else { made };
            let infill = made.iter().filter_map(sparse_infill).reduce(f64::min);
            told.infill
                .extend(infill.map(|infill| (piece.shape, infill)));
        }
        Ok(told)
    }

    /// How the parts are made that the deliverables `roots` have of this `piece`: itself, or where it is no member of
    /// any of them, the members that have material of it, or of what it is a piece of. (One of those that has no
    /// material of its own is of that of the piece.)
    fn emitted_of(
        &self,
        design: &Design,
        roots: &[ShapeId],
        piece: ShapeId,
        resolver: &ManufacturingResolver<'_>,
    ) -> Vec<PartManufacturing> {
        let mut members = parts_of(design, roots);
        let from = self.all.get(&piece).map(|frame| &frame.from);
        let from = from.filter(|from| !from.is_empty()).cloned();
        let from = from.unwrap_or_else(|| BTreeSet::from([piece]));
        match members.contains(&piece) {
            true => members = vec![piece],
            false => members.retain(|&member| {
                let mut from = from.iter();
                from.any(|&of| is_material_of(design, member, of))
            }),
        }
        members.iter().map(|&x| resolver.part(x)).collect()
    }

    /// What is measured of the volume of the operand: every leaf member by itself, `each` being the deliverables
    /// one by one that can be built (`all`: every one can) and their frames. It is the same wherever the operand
    /// stands. Of one that is not emitted as such every member has to be, and what those of one body share, which
    /// counts once, is known where they stand to each other as they are measured. Where one deliverable has them
    /// all, that is what is asked for; else each as any of them has it. The volume of a shape that nobody emits is
    /// told of that shape ([`Sure::Alone`]).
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
            false => Cow::Owned(deliverable_frames(design, roots(), &[], &self.wanted)),
        };
        let all = &*self.beside(design, roots(), &frames, pred);
        let told = |sure, apart| {
            let leaves = leaf_members(design, id).into_iter();
            let at = At::Built;
            Told {
                root: None,
                sure,
                apart,
                infill: BTreeMap::new(),
                pieces: leaves.map(|shape| Piece { of: id, shape, at }).collect(),
            }
        };
        let is_alone = |piece| pred.metric == Metric::Volume && self.is_nobodys(design, piece);
        if self.pieces(design, all, id) == [id] {
            let sure = match is_alone(id) {
                true => Sure::Alone(id),
                false => sure(&[self.emitted(design, all, id, id)?]),
            };
            return Ok(told(sure, false));
        }
        let bodies = bodies(design, &[id]);
        let is_apart = |frames: &Frames| {
            let mut bodies = bodies.iter();
            bodies.any(|body| !self.is_one_body(design, frames, body, id))
        };
        let mut apart = is_apart(all);
        let mut stand = Vec::new();
        let mut leaves = bodies.iter().flatten();
        for &piece in leaves.clone().filter(|&&piece| !is_alone(piece)) {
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
        let sure = match at_once.unwrap_or_else(|| sure(&stand)) {
            Sure::Exactly if leaves.any(|&piece| is_alone(piece)) => Sure::Alone(id),
            sure => sure,
        };
        Ok(told(sure, apart))
    }

    /// Whether no deliverable has the shape, or something that is made from it: none has anything to do with it, or only
    /// the pocket that this part is seated in, or with some of what it is cut out of.
    fn is_nobodys(&self, design: &Design, piece: ShapeId) -> bool {
        let made_from_it = |root: &Root| any_below(design, root.shape, |shape| shape == piece);
        let is_guest = self.is_seated(piece) && !self.roots.iter().any(made_from_it);
        let kept = self.all.get(&piece).map(|frame| frame.kept);
        is_guest || matches!(kept, None | Some(Kept::Apart)) && !self.is_copy(design, piece)
    }

    /// Whether the shape is a copy of something that a deliverable has to do with, which is moved, rounded or hollowed
    /// out, or a piece of such a copy or of a blank.
    fn is_copy(&self, design: &Design, id: ShapeId) -> bool {
        let mut open = vec![id];
        let mut seen = BTreeSet::new();
        while let Some(id) = open.pop() {
            let kept = self.all.get(&id).map(|frame| frame.kept);
            if kept == Some(Kept::Whole) || self.is_unrelated(design, id) || !seen.insert(id) {
                continue;
            }
            let inputs = design.shapes.get(id.0).map(|shape| match shape.kind {
                ShapeKind::Cut | ShapeKind::CutOpt => shape.inputs.get(..1).unwrap_or_default(),
                ShapeKind::Intersect | ShapeKind::Union | ShapeKind::Fuse => &shape.inputs[..],
                _ => &[],
            });
            match inputs {
                Some(inputs @ [_, ..]) if matches!(kept, None | Some(Kept::Apart)) => {
                    open.extend(inputs);
                }
                _ => return true,
            }
        }
        false
    }

    /// [`Self::stand`] of a piece whose volume is asked for: no body of its own, which nobody emits.
    fn emitted<'f>(
        &'f self,
        design: &Design,
        frames: &'f Frames,
        piece: ShapeId,
        of: ShapeId,
    ) -> Result<Stand<'f>, NotHeld> {
        match self.is_nobodys(design, piece) {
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
                let is_piece = |id| self.all.get(&id).is_some_and(|x| !x.from.is_empty());
                let instead = instead.map(|id| match elsewhere(id) {
                    true => format!("{} after it is put into the deliverable, too", operand(id)),
                    false => {
                        let emitted = self.emitted_instead(design, &operand(id), id);
                        match is_piece(id) {
                            true => format!("{} after it is cut out of {emitted}", operand(id)),
                            false => format!("{emitted} instead of {}", operand(id)),
                        }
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
            Sure::Alone(id) => return format!("; of {}, which no deliverable holds", operand(id)),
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

/// The members of the deliverable `root` whose angle nothing tells (that turn in a `screw`), and those that a spring
/// bends.
fn turned(design: &Design, root: Option<ShapeId>) -> BTreeSet<ShapeId> {
    let graph = crate::assembly::build_graph(design);
    let screwed = crate::mechanism::screwed_members(design, &graph).into_iter();
    let screwed = screwed.filter_map(|(member, ..)| Some(graph.parts.get(member)?.shape));
    let members = root.map_or_else(Vec::new, |root| leaf_members(design, root));
    let is_spring = |shape| design.printed_leaves.contains_key(&shape);
    let bent = members
        .into_iter()
        .filter(|_| !design.printed_leaves.is_empty());
    let bent = bent.filter(|&member| any_below(design, member, is_spring));
    screwed.chain(bent).collect()
}

/// Whether the shape may have less material on the check view of a mechanism than it really has: the cutter of a
/// printed thread is narrower there, and the thread that something is cut with wider.
fn is_less_on_view(design: &Design, id: ShapeId) -> bool {
    let mut open = vec![(id, true)];
    let mut seen = BTreeSet::new();
    while let Some((id, is_kept)) = open.pop().filter(|_| design.check_view) {
        let thread = design.threads.iter().find(|thread| thread.shape == id);
        if let Some(thread) = thread {
            if is_kept != (thread.kind == ThreadKind::Screw) {
                return true;
            }
        } else if let Some(shape) = design
            .shapes
            .get(id.0)
            .filter(|_| seen.insert((id, is_kept)))
        {
            let is_cut = matches!(shape.kind, ShapeKind::Cut | ShapeKind::CutOpt);
            let inputs = shape.inputs.iter().enumerate();
            open.extend(inputs.map(|(i, &x)| (x, is_kept != (is_cut && i > 0))));
        }
    }
    false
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
