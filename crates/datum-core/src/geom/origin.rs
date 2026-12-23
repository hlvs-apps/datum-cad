//! FACE ORIGINS: which construction node made each face of a built shape.
//!
//! A click in the viewer must name ONE boolean piece of a part (the bore, not the plate it
//! was cut from). The kernel knows, per operation, which result face came from which
//! operand face; this module is the vocabulary that knowledge leaves the geometry layer in.
//!
//! An origin is a PATH through the IR's construction tree, from the shape that was lowered
//! down to the node whose surface the face lies on:
//!
//! ```text
//! cut ── plate                      face on the bore wall:
//!  └──── bore_hole (cylinder)       path = [cut, bore_hole], exact = true
//! ```
//!
//! ## How a path comes about
//!
//! 1. Every kernel operation records which operand face each face of its result was taken
//!    over from ([`FaceHistory`], asked with [`GeometryBackend::face_history`]).
//! 2. The lowering MARKS a shape as the result of the construction node it finished
//!    ([`mark`], one place: `Lowerer::lower_shape`, whether the node was built, copied by the
//!    memo, read from the cache or adopted from a worker).
//! 3. Asked for a node's faces ([`OriginTable`]), the recorded operations are followed back
//!    from the node's result to the first marked shape. One that is the result of the node's
//!    input `k`: the face is that input's, so its path is step `k` in front of the input's own
//!    path. None on the way: the face was made by an operation of this node (the cutter of a
//!    `bore_hole` among them), and the path is the node itself.
//!
//! Steps 1 and 2 are all a build without a viewer pays; step 3 runs when a table is asked for
//! or has to outlive the arena.
//!
//! ## Why a table is relative
//!
//! The geometry memo and the geometry cache hand one kernel shape to every node with the same
//! CONTENT, so a table that named [`ShapeId`]s would name the first link of a chain for all of
//! them. An [`OriginTable`] holds input positions instead, which equal content shares, and they
//! are turned into nodes of the instance at hand when [`face_origins`](super::face_origins) is
//! asked. The table travels with the shape: in the cache entry, the memo slot and the bundle a
//! lowering worker hands over ([`OriginStore`]).
//!
//! ## Several designs on one backend
//!
//! The checks lower more than the design they are about: a spring at its working length, a seal,
//! a copy of the design with one part changed. Those have nodes with the same numbers, and
//! their shapes can end up inside a part of the real design. So a mark names its design too
//! ([`ShapesId`]), and only the marks of the design that is asked about are read. A lowering that
//! stands in for a node of the real design has to say so (`carry_over`, `reshaped`); left
//! out, its faces end at the node that took them in, approximately.
//!
//! Whatever is not known ends the path at the node it is known for, with
//! [`FaceOrigin::exact`] false.

use std::collections::btree_map::Entry;
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use super::{GeometryBackend, GeometryResult, Handle, MemoSlot};
use crate::ir::{Design, ShapeId, ShapeKind, ShapesId};

/// One node on the way from the lowered root to the node that made a face.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct OriginStep {
    /// The construction node.
    pub shape: ShapeId,
    /// Which copy of this node the face belongs to, when the step ABOVE repeats its input
    /// (a linear / circular pattern): 0-based, in the pattern's own order. `None` where
    /// nothing repeats. (A part joined with its mirror image needs no copy: the two sides
    /// reach it through different inputs of the join.)
    pub copy: Option<u32>,
}

/// Where one face of a lowered shape comes from.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FaceOrigin {
    /// Root first, the node that made the face's surface last. Never empty.
    pub path: Vec<OriginStep>,
    /// `true`: the kernel's own history names this node. `false`: an operation without
    /// face history stands between (an imported STEP body, a rebuilt thread), so the path
    /// stops at THAT operation's node. Shown as "approximate", never hidden.
    pub exact: bool,
}

impl FaceOrigin {
    /// A face known only to be part of `shape`.
    pub fn approximate(shape: ShapeId) -> Self {
        FaceOrigin {
            path: vec![OriginStep { shape, copy: None }],
            exact: false,
        }
    }

    /// The node that made the face (`None` only for a malformed, empty path).
    pub fn node(&self) -> Option<ShapeId> {
        self.path.last().map(|s| s.shape)
    }
}

/// Where the faces of one shape come from, as the operation that built it recorded it.
/// Faces are named by their ordinal in their shape's face map.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub enum FaceHistory {
    /// The operation keeps no history (an imported body), or the backend does not.
    #[default]
    Unknown,
    /// Every face was made by the operation (a primitive, an extrusion).
    New,
    /// The faces of this shape, in its order (a move, a mirror image).
    Same(Handle),
    /// Per face the `(position in operands, face)` it was taken over from, whole, trimmed or
    /// split; `None`: made by the operation.
    From {
        operands: Vec<Handle>,
        faces: Vec<Option<(u32, u32)>>,
    },
}

/// "No copy" in a [`RelStep`].
const NO_COPY: u32 = u32::MAX;

/// One node of an [`OriginTable`]'s tree: input `input` of the node `parent` (a position in
/// the table, always an earlier one).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
struct RelStep {
    parent: u32,
    input: u32,
    copy: u32,
}

/// The maker of every face of a node's result, relative to that node: a tree of input
/// positions (entry 0 is the node itself) and, per face, the tree entry that made it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct OriginTable {
    steps: Vec<RelStep>,
    faces: Vec<(u32, bool)>,
}

const ROOT: RelStep = RelStep {
    parent: 0,
    input: 0,
    copy: NO_COPY,
};

impl OriginTable {
    /// How many faces the table describes.
    pub fn len(&self) -> usize {
        self.faces.len()
    }

    /// Whether the shape has no face.
    pub fn is_empty(&self) -> bool {
        self.faces.is_empty()
    }

    /// `faces` faces that are the node's as a whole, and nothing more is known.
    fn vague(faces: usize) -> OriginTable {
        OriginTable {
            steps: vec![ROOT],
            faces: vec![(0, false); faces],
        }
    }

    /// The table as bytes, for a cache entry.
    pub fn to_bytes(&self) -> Vec<u8> {
        let mut out = Vec::with_capacity(8 + 12 * self.steps.len() + 4 * self.faces.len());
        let mut put = |v: u32| out.extend_from_slice(&v.to_le_bytes());
        put(self.steps.len() as u32);
        put(self.faces.len() as u32);
        for s in &self.steps {
            put(s.parent);
            put(s.input);
            put(s.copy);
        }
        for &(step, exact) in &self.faces {
            put(step << 1 | u32::from(exact));
        }
        out
    }

    /// The table [`to_bytes`](Self::to_bytes) wrote, or `None` for anything else.
    pub fn from_bytes(bytes: &[u8]) -> Option<OriginTable> {
        let words = bytes.as_chunks::<4>().0;
        let mut words = words.iter().map(|w| u32::from_le_bytes(*w));
        let (n, m) = (words.next()? as usize, words.next()? as usize);
        if n == 0 || bytes.len() != 8 + 12 * n + 4 * m {
            return None;
        }
        let mut steps = Vec::with_capacity(n);
        for i in 0..n {
            let s = RelStep {
                parent: words.next()?,
                input: words.next()?,
                copy: words.next()?,
            };
            // Parents come first, so a path always ends at the node.
            if (i == 0 && s != ROOT) || (i > 0 && s.parent as usize >= i) {
                return None;
            }
            steps.push(s);
        }
        let mut faces = Vec::with_capacity(m);
        for _ in 0..m {
            let code = words.next()?;
            if (code >> 1) as usize >= n {
                return None;
            }
            faces.push((code >> 1, code & 1 == 1));
        }
        Some(OriginTable { steps, faces })
    }

    /// The table as paths of `design`, whose shape `node` it describes. A step that does not
    /// exist there ends the path, approximately.
    pub(super) fn resolve(&self, design: &Design, node: ShapeId) -> Vec<FaceOrigin> {
        // One path per tree entry, each extending its parent's.
        let mut paths: Vec<(Vec<OriginStep>, bool)> = Vec::with_capacity(self.steps.len());
        for (i, s) in self.steps.iter().enumerate() {
            if i == 0 {
                let shape = node;
                paths.push((vec![OriginStep { shape, copy: None }], true));
                continue;
            }
            let (mut path, whole) = paths[s.parent as usize].clone();
            let input = path
                .last()
                .filter(|_| whole)
                .and_then(|last| design.shapes.get(last.shape.0))
                .and_then(|shape| shape.inputs.get(s.input as usize));
            if let Some(&shape) = input {
                let copy = (s.copy != NO_COPY).then_some(s.copy);
                path.push(OriginStep { shape, copy });
            }
            paths.push((path, input.is_some()));
        }
        self.faces
            .iter()
            .map(|&(step, exact)| {
                let (path, whole) = &paths[step as usize];
                FaceOrigin {
                    path: path.clone(),
                    exact: exact && *whole,
                }
            })
            .collect()
    }
}

/// Builds an [`OriginTable`]: tree entries are shared, and only those a face needs exist.
struct TableBuilder {
    steps: Vec<RelStep>,
    at: BTreeMap<RelStep, u32>,
}

impl TableBuilder {
    fn child(&mut self, step: RelStep) -> u32 {
        *self.at.entry(step).or_insert_with(|| {
            self.steps.push(step);
            (self.steps.len() - 1) as u32
        })
    }
}

/// One node a shape is the result of, with the node's table once it was asked for.
#[derive(Clone, Debug)]
struct Mark {
    /// The design `node` is a node of.
    design: ShapesId,
    node: ShapeId,
    table: Option<Arc<OriginTable>>,
}

/// A backend's record of which construction node each of its shapes is the result of, and of
/// the tables that travel with shapes. The backend owns one
/// ([`GeometryBackend::origin_store`]) and keeps it in step with its arena: it forgets what a
/// truncate releases and moves what a bundle moves.
#[derive(Debug, Default)]
pub struct OriginStore {
    /// Innermost node first: a node that adds nothing to its input (a union of one part, a
    /// `cut_opt` that missed) has the input's own shape as its result.
    marks: BTreeMap<Handle, Vec<Mark>>,
    /// The table a copied or read-back shape came with, until the lowering marks it.
    given: BTreeMap<Handle, Arc<OriginTable>>,
    kept: BTreeMap<MemoSlot, Arc<OriginTable>>,
    /// Designs that were found to be equal though they were made apart: each leads to one
    /// made before it ([`same_shapes`]).
    same: BTreeMap<ShapesId, ShapesId>,
}

/// What a bundle of moved shapes takes along, by position in the bundle.
#[derive(Debug, Default)]
pub struct MovedOrigins {
    marks: Vec<(usize, Vec<Mark>)>,
    given: Vec<(usize, Arc<OriginTable>)>,
}

impl OriginStore {
    fn mark(&mut self, design: &Design, node: ShapeId, h: Handle) {
        let table = self.given.remove(&h);
        self.add(design, node, h, table);
    }

    fn add(&mut self, design: &Design, node: ShapeId, h: Handle, table: Option<Arc<OriginTable>>) {
        if self.of(design, h).all(|m| m.node != node) {
            let design = design.shapes.identity();
            let mark = Mark {
                design,
                node,
                table,
            };
            self.marks.entry(h).or_default().push(mark);
        }
    }

    /// Whether `h` is the result of a construction node (of any design): the shape as the source
    /// describes it, before an assembly puts it in its place.
    pub fn is_result(&self, h: Handle) -> bool {
        self.marks.contains_key(&h)
    }

    /// The oldest design known to be equal to `design`.
    fn first_of(&self, mut design: ShapesId) -> ShapesId {
        while let Some(&older) = self.same.get(&design) {
            design = older;
        }
        design
    }

    /// What `h` is the result of in `design`, innermost node first. The other designs lowered
    /// on this backend have nodes with the same numbers; theirs are not told.
    fn of(&self, design: &Design, h: Handle) -> impl Iterator<Item = &Mark> {
        let design = self.first_of(design.shapes.identity());
        let marks = self.marks.get(&h).into_iter().flatten();
        marks.filter(move |m| self.first_of(m.design) == design)
    }

    fn table(&self, design: &Design, node: ShapeId, h: Handle) -> Option<&Arc<OriginTable>> {
        let mut marks = self.of(design, h);
        marks.find(|m| m.node == node)?.table.as_ref()
    }

    /// Keep `table` with the mark of `h` as the result of `node`, if it has one.
    fn set_table(&mut self, design: &Design, node: ShapeId, h: Handle, table: Arc<OriginTable>) {
        let design = self.first_of(design.shapes.identity());
        let Some(marks) = self.marks.get(&h) else {
            return;
        };
        let at = marks
            .iter()
            .position(|m| m.node == node && self.first_of(m.design) == design);
        if let Some(mark) = at.and_then(|i| self.marks.get_mut(&h)?.get_mut(i)) {
            mark.table = Some(table);
        }
    }

    /// The table of the node that finished last with shape `h`: what the backend stores with a
    /// kept copy or a cache entry of `h`.
    pub fn current(&self, h: Handle) -> Option<&Arc<OriginTable>> {
        self.marks.get(&h)?.last()?.table.as_ref()
    }

    /// `h` is a copy of a shape `table` describes (read back, or copied by the memo).
    pub fn give(&mut self, h: Handle, table: Arc<OriginTable>) {
        self.given.insert(h, table);
    }

    /// `slot` keeps a copy of `h`.
    pub fn keep(&mut self, slot: MemoSlot, h: Handle) {
        if let Some(table) = self.current(h).cloned() {
            self.kept.insert(slot, table);
        }
    }

    /// The table of the shape kept in `slot`.
    pub fn kept(&self, slot: MemoSlot) -> Option<Arc<OriginTable>> {
        self.kept.get(&slot).cloned()
    }

    /// Forget every shape for which `live` is false. Shapes are released newest first, so
    /// this stops at the first live one: a truncate that releases nothing costs nothing.
    pub fn release(&mut self, live: impl Fn(Handle) -> bool) {
        while self.marks.last_key_value().is_some_and(|(h, _)| !live(*h)) {
            self.marks.pop_last();
        }
        while self.given.last_key_value().is_some_and(|(h, _)| !live(*h)) {
            self.given.pop_last();
        }
    }

    /// Take what is known about the shapes of a bundle, `handles` in bundle order.
    pub fn take(&mut self, handles: &[Handle]) -> MovedOrigins {
        let mut moved = MovedOrigins::default();
        for (i, h) in handles.iter().enumerate() {
            if let Some(m) = self.marks.remove(h) {
                moved.marks.push((i, m));
            }
            if let Some(g) = self.given.remove(h) {
                moved.given.push((i, g));
            }
        }
        moved
    }

    /// Put what [`take`](Self::take) took under the shapes' handles here.
    pub fn put(&mut self, moved: MovedOrigins, handles: &[Handle]) {
        for (i, m) in moved.marks {
            if let Some(&h) = handles.get(i) {
                self.marks.insert(h, m);
            }
        }
        for (i, g) in moved.given {
            if let Some(&h) = handles.get(i) {
                self.given.insert(h, g);
            }
        }
    }
}

/// `h` is the result of construction node `node` of `design`.
pub(super) fn mark<B: GeometryBackend + ?Sized>(
    design: &Design,
    backend: &mut B,
    node: ShapeId,
    h: Handle,
) {
    if let Some(store) = backend.origin_store() {
        store.mark(design, node, h);
    }
}

/// `design` equals the design whose shapes are `other`, so the shapes made for one are the
/// other's too.
pub(super) fn same_shapes<B: GeometryBackend + ?Sized>(
    design: &Design,
    backend: &mut B,
    other: ShapesId,
) {
    if let Some(store) = backend.origin_store() {
        let a = store.first_of(design.shapes.identity());
        let b = store.first_of(other);
        if a != b {
            store.same.insert(a.max(b), a.min(b));
        }
    }
}

/// `copy` is `design` with some nodes changed and some added, and `backend` just lowered it to
/// build a node of `design` in another way. Its shapes become results in `design` as well: of
/// the node with the same number and, for each `(a, b)` of `stands_for`, what the copy's `a`
/// gave is the result of `b`.
///
/// The caller answers for the paths: a step from a node to an input in `copy` has to be one to
/// the same input in `design`, down to every node that makes a face.
pub(crate) fn carry_over<B: GeometryBackend + ?Sized>(
    copy: &Design,
    design: &Design,
    backend: &mut B,
    stands_for: &[(ShapeId, ShapeId)],
) {
    let Some(store) = backend.origin_store() else {
        return;
    };
    let from = copy.shapes.identity();
    // Nothing was built since, so the copy's shapes are the newest ones.
    let made: Vec<(Handle, Vec<Mark>)> = (store.marks.iter().rev())
        .map(|(&h, marks)| (h, marks.iter().filter(|m| m.design == from)))
        .map(|(h, marks)| (h, marks.cloned().collect::<Vec<_>>()))
        .take_while(|(_, marks)| !marks.is_empty())
        .collect();
    for (h, marks) in made {
        for m in marks {
            if m.node.0 < design.shapes.len() {
                store.add(design, m.node, h, m.table);
            }
            for &(_, b) in stands_for.iter().filter(|(a, _)| *a == m.node) {
                store.add(design, b, h, None);
            }
        }
    }
}

/// `h` is what became of the result of `path[0]`, a node of `design`, when it was bent or
/// squeezed into another shape; every later node of `path` has the one before it as an input.
/// Each of them then has the faces of `h` in its result. They are known to be `path[0]`'s and
/// no more than that: as built, that node has other surfaces.
pub(crate) fn reshaped<B: GeometryBackend + ?Sized>(
    design: &Design,
    backend: &mut B,
    path: &[ShapeId],
    h: Handle,
) {
    let Ok(faces) = backend.face_count(h) else {
        return;
    };
    if let Some(store) = backend.origin_store() {
        for (i, &node) in path.iter().enumerate() {
            let table = (i == 0).then(|| Arc::new(OriginTable::vague(faces)));
            store.add(design, node, h, table);
        }
    }
}

/// The table of `node` whose result `h` is about to be kept or cached: marks `h` and works the
/// table out, so that the backend finds it ([`OriginStore::current`]).
pub(super) fn settle<B: GeometryBackend + ?Sized>(
    design: &Design,
    backend: &mut B,
    node: ShapeId,
    h: Handle,
) {
    mark(design, backend, node, h);
    // Best effort, like the stores it serves: without a table the origins are approximate.
    let _ = table_of(design, backend, node, h);
}

/// How a marked shape relates to the node whose table is being worked out.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Link {
    /// The node's own result, moved since.
    Own,
    /// The result of its input at this position (and which copy of it, under a pattern).
    Input { input: u32, copy: u32 },
    /// The result of a node this one is part of: a member handed out of a union that was
    /// read back whole.
    Part,
}

/// Where one face leads when the recorded operations are followed back.
#[derive(Clone, Copy, Debug)]
enum Found {
    /// Made by an operation of the node itself; `true`: the kernel says so.
    Here(bool),
    /// Face `face` of `h`, the result of `node`.
    In {
        node: ShapeId,
        h: Handle,
        link: Link,
        face: u32,
    },
}

/// What following a face back meets at one shape.
enum Stop {
    /// The result of a node (the copy of a [`Link::Input`] is not known here).
    Node(ShapeId, Link),
    /// A shape in between: on to its operands.
    Between(FaceHistory),
}

/// Where every face of `h` leads, seen from `node` (see the module docs).
fn trace<B: GeometryBackend + ?Sized>(
    design: &Design,
    backend: &mut B,
    node: ShapeId,
    h: Handle,
) -> GeometryResult<Vec<Found>> {
    let shape = design.shapes.get(node.0);
    let inputs = shape.map_or(&[][..], |s| s.inputs.as_slice());
    let repeats = shape.is_some_and(|s| {
        matches!(
            s.kind,
            ShapeKind::LinearPattern { .. } | ShapeKind::CircularPattern { .. }
        )
    });
    let nodes = |backend: &mut B, at: Handle| -> Vec<ShapeId> {
        let store = backend.origin_store();
        store.map_or_else(Vec::new, |s| s.of(design, at).map(|m| m.node).collect())
    };
    // Whether `h` is known to be the node's result (not a move of it, nor some other shape):
    // only then is a face without a source one the node made.
    let own = nodes(backend, h).contains(&node);
    let stop_at = |backend: &mut B, at: Handle| -> GeometryResult<Stop> {
        let nodes = nodes(backend, at);
        if at != h && nodes.contains(&node) {
            return Ok(Stop::Node(node, Link::Own));
        }
        if let Some(k) = inputs.iter().position(|i| nodes.contains(i)) {
            let (input, copy) = (k as u32, NO_COPY);
            return Ok(Stop::Node(inputs[k], Link::Input { input, copy }));
        }
        match nodes.last() {
            Some(&other) if !(own && at == h) => Ok(Stop::Node(other, Link::Part)),
            _ => Ok(Stop::Between(backend.face_history(at))),
        }
    };
    let mut stops: BTreeMap<Handle, Stop> = BTreeMap::new();
    let mut out = Vec::new();
    for face in 0..backend.face_count(h)? {
        let (mut at, mut face, mut copy) = (h, face as u32, NO_COPY);
        out.push(loop {
            let stop = match stops.entry(at) {
                Entry::Occupied(e) => e.into_mut(),
                Entry::Vacant(e) => e.insert(stop_at(backend, at)?),
            };
            let history = match stop {
                Stop::Node(node, link) => {
                    let link = match *link {
                        Link::Input { input, .. } => Link::Input { input, copy },
                        other => other,
                    };
                    let node = *node;
                    break Found::In {
                        node,
                        h: at,
                        link,
                        face,
                    };
                }
                Stop::Between(history) => history,
            };
            match history {
                FaceHistory::Unknown => break Found::Here(false),
                FaceHistory::New => break Found::Here(own),
                FaceHistory::Same(of) => at = *of,
                FaceHistory::From { operands, faces } => match faces.get(face as usize) {
                    Some(Some((operand, operand_face))) => {
                        // A pattern's result is the compound of its copies, in its order.
                        if repeats && at == h {
                            copy = *operand;
                        }
                        let Some(of) = operands.get(*operand as usize) else {
                            break Found::Here(false);
                        };
                        (at, face) = (*of, *operand_face);
                    }
                    Some(None) => break Found::Here(own),
                    None => break Found::Here(false),
                },
            }
        });
    }
    Ok(out)
}

/// The table of the faces of `h` relative to `node`: `h` is `node`'s result, or that result
/// moved rigidly. `None` when the backend keeps no origins.
pub(super) fn table_of<B: GeometryBackend + ?Sized>(
    design: &Design,
    backend: &mut B,
    node: ShapeId,
    h: Handle,
) -> GeometryResult<Option<Arc<OriginTable>>> {
    let known = |backend: &mut B, (node, h): (ShapeId, Handle)| {
        backend.origin_store()?.table(design, node, h).cloned()
    };
    if backend.origin_store().is_none() {
        return Ok(None);
    }
    if let Some(table) = known(backend, (node, h)) {
        return Ok(Some(table));
    }
    // A node's table needs its inputs' tables first. An own stack, not recursion: a design may
    // be thousands of nodes deep, and this may run on a thread with a small stack.
    let mut open = vec![((node, h), None::<Vec<Found>>)];
    // The nodes on the way down from the first one: each waits for the next. A node that only
    // lies on the stack beside them waits for nobody, so whoever needs it asks for it again.
    let mut waiting: BTreeSet<(ShapeId, Handle)> = BTreeSet::new();
    while let Some((at, traced)) = open.pop() {
        if !open.is_empty() && known(backend, at).is_some() {
            continue;
        }
        let found = match traced {
            Some(found) => {
                waiting.remove(&at);
                found
            }
            None => {
                let found = trace(design, backend, at.0, at.1)?;
                let mut needed: BTreeSet<(Handle, ShapeId)> = BTreeSet::new();
                for f in &found {
                    if let Found::In { node, h, .. } = *f {
                        needed.insert((h, node));
                    }
                }
                // Were the records ever inconsistent (a node waiting for itself), what cannot
                // be worked out stays approximate. This ends: a node is traced once, because
                // it waits until it has its table.
                let needed: Vec<_> = needed
                    .into_iter()
                    .map(|(h, node)| (node, h))
                    .filter(|d| *d != at && !waiting.contains(d))
                    .filter(|d| known(backend, *d).is_none())
                    .collect();
                if !needed.is_empty() {
                    waiting.insert(at);
                    open.push((at, Some(found)));
                    open.extend(needed.into_iter().map(|d| (d, None)));
                    continue;
                }
                found
            }
        };
        let table = Arc::new(compose(design, backend, at.0, &found));
        if let Some(store) = backend.origin_store() {
            store.set_table(design, at.0, at.1, Arc::clone(&table));
        }
        if open.is_empty() {
            return Ok(Some(table));
        }
    }
    Ok(None)
}

/// Where an entry of another node's table is in the table being built.
#[derive(Clone, Copy, Debug)]
enum Entered {
    /// This entry of it.
    At(u32),
    /// Above its node still: this node of the design ([`Link::Part`]).
    Above(ShapeId),
    /// Nowhere.
    Lost,
}

/// `node`'s table from where its faces lead.
fn compose<B: GeometryBackend + ?Sized>(
    design: &Design,
    backend: &mut B,
    node: ShapeId,
    found: &[Found],
) -> OriginTable {
    let mut out = TableBuilder {
        steps: vec![ROOT],
        at: BTreeMap::new(),
    };
    // The tables entered so far, each entry of them placed once. Only those on the way to a
    // face of this node: a union's table is entered for every one of its members.
    type Entries = Option<(Arc<OriginTable>, BTreeMap<u32, Entered>)>;
    let mut entered: BTreeMap<(Handle, ShapeId, Link), Entries> = BTreeMap::new();
    let mut faces = Vec::with_capacity(found.len());
    for f in found {
        let (other, h, link, face) = match *f {
            Found::Here(exact) => {
                faces.push((0, exact));
                continue;
            }
            Found::In {
                node,
                h,
                link,
                face,
            } => (node, h, link, face),
        };
        let entries = entered.entry((h, other, link)).or_insert_with(|| {
            let store = backend.origin_store()?;
            let table = store.table(design, other, h)?.clone();
            let top = match link {
                Link::Own => Entered::At(0),
                Link::Part => Entered::Above(other),
                Link::Input { input, copy } => Entered::At(out.child(RelStep {
                    parent: 0,
                    input,
                    copy,
                })),
            };
            Some((table, BTreeMap::from([(0, top)])))
        });
        let maker = entries.as_mut().and_then(|(table, placed)| {
            let &(step, exact) = table.faces.get(face as usize)?;
            // Up to an entry placed before (the first one always is), then down again.
            let mut way = Vec::new();
            let mut at = step;
            let mut here = loop {
                if let Some(&here) = placed.get(&at) {
                    break here;
                }
                way.push(at);
                at = table.steps[at as usize].parent;
            };
            for i in way.into_iter().rev() {
                let s = table.steps[i as usize];
                here = match here {
                    Entered::At(parent) => Entered::At(out.child(RelStep { parent, ..s })),
                    Entered::Above(above) => {
                        let shape = design.shapes.get(above.0);
                        match shape.and_then(|shape| shape.inputs.get(s.input as usize)) {
                            Some(&next) if next == node => Entered::At(0),
                            Some(&next) => Entered::Above(next),
                            None => Entered::Lost,
                        }
                    }
                    Entered::Lost => Entered::Lost,
                };
                placed.insert(i, here);
            }
            match here {
                Entered::At(entry) => Some((entry, exact)),
                Entered::Above(_) | Entered::Lost => None,
            }
        });
        faces.push(maker.unwrap_or((0, false)));
    }
    OriginTable {
        steps: out.steps,
        faces,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn table() -> OriginTable {
        let step = |parent, input, copy| RelStep {
            parent,
            input,
            copy,
        };
        OriginTable {
            steps: vec![
                ROOT,
                step(0, 1, NO_COPY),
                step(1, 0, 3),
                step(0, 0, NO_COPY),
            ],
            faces: vec![(2, true), (0, true), (3, false), (2, true)],
        }
    }

    // Value: protects=a cache entry whose table is damaged or not a table never panics, never
    // loops on a parent cycle and never names a wrong node: it is no table at all;
    // fails_when=the reader trusts an index; why_new=new format; seam=from_bytes; no_claim=a
    // wrong but well-formed table (the entry's checksum covers that)
    #[test]
    fn a_table_reads_back_and_anything_else_is_refused() {
        let bytes = table().to_bytes();
        assert_eq!(OriginTable::from_bytes(&bytes), Some(table()));
        for n in 0..bytes.len() {
            assert_eq!(OriginTable::from_bytes(&bytes[..n]), None, "{n} bytes");
        }
        let with = |word: usize, value: u32| {
            let mut b = bytes.clone();
            b[4 * word..4 * word + 4].copy_from_slice(&value.to_le_bytes());
            OriginTable::from_bytes(&b)
        };
        assert_eq!(with(0, u32::MAX), None, "more steps than bytes");
        assert_eq!(with(1, u32::MAX), None, "more faces than bytes");
        // Words 2..5 are entry 0, 5..8 entry 1, 8..11 entry 2: a parent must come first.
        assert_eq!(with(8, 2), None, "its own parent");
        assert_eq!(with(5, 2), None, "a cycle");
        assert_eq!(with(2 + 12, 99 << 1), None, "a face made by no entry");
    }

    // Value: protects=a table applied to a design it does not fit ends the path where the two
    // part and says so; fails_when=an input position out of range is skipped over or panics;
    // why_new=new; seam=resolve; no_claim=none
    #[test]
    fn a_step_the_design_does_not_have_ends_the_path() {
        let r = crate::pipeline::compile(
            "fn main() { process fdm; emit cut(box(9mm, 9mm, 9mm), box(1mm, 1mm, 20mm)); }",
        );
        let design = r.design.expect("a design");
        let cut = design.shapes.last().expect("the cut");
        let found = table().resolve(&design, cut.id);
        // Input 1 is the tool; the tool (a box) has no input 0.
        let tool = vec![
            OriginStep {
                shape: cut.id,
                copy: None,
            },
            OriginStep {
                shape: cut.inputs[1],
                copy: None,
            },
        ];
        assert_eq!((&found[0].path, found[0].exact), (&tool, false));
        assert_eq!((found[1].path.len(), found[1].exact), (1, true));
        assert_eq!((found[2].path.len(), found[2].exact), (2, false));
    }
}
