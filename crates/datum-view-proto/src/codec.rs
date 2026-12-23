//! How a scene travels: in pieces, of which a browser gets only those it does not hold.
//!
//! ```text
//! frame   u8 PROTO_VERSION · u8 1 · 16 bytes the name of a chunk · the chunk
//!         u8 PROTO_VERSION · u8 2 · JSON: a [`SceneWord`]
//! file    u8 PROTO_VERSION · frames, each after its length as a little-endian u32:
//!         [`SceneWord::Scene`] and then the chunks of that scene
//! ```
//!
//! A scene is its [`Table`] and the bodies the table names. The bodies are chunks
//! ([`crate::chunk`]) and so is the table, as JSON. A build that changes nothing is one short
//! frame, one that changes a part is a table and that part. A frame is one binary message of
//! the WebSocket; the file is what the display build writes.
//!
//! The server knows what a browser holds: what it sent on this connection and has not taken
//! back ([`SceneWord::Forget`]), and what the browser said when it connected. What turns out to
//! be of no use there the browser does not hold, and says so ([`crate::ClientMsg::Unusable`]).
//! The [`Assembler`] is the browser's side of this.

use std::borrow::Cow;
use std::collections::{BTreeMap, BTreeSet};
use std::sync::{Arc, Weak};

use serde::{Deserialize, Serialize};

use crate::chunk::unpacked;
use crate::{
    Assembly, Body, ChunkId, FaceRun, Node, Placed, Placement, Scene, Shape, PROTO_VERSION,
};

/// Why a frame was refused.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ProtoError {
    /// The other end speaks another protocol version.
    Version { theirs: u8, ours: u8 },
    /// Not a frame of this protocol, with the reason.
    Decode(String),
}

impl std::fmt::Display for ProtoError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            ProtoError::Version { theirs, ours } => {
                write!(f, "protocol version {theirs}, this side speaks {ours}")
            }
            ProtoError::Decode(why) => write!(f, "malformed frame: {why}"),
        }
    }
}

impl std::error::Error for ProtoError {}

fn wrong(why: impl Into<String>) -> ProtoError {
    ProtoError::Decode(why.into())
}

/// Refuses a value that does not fit the rest.
pub(crate) fn bad(what: &str) -> Result<(), ProtoError> {
    Err(wrong(format!("{what} out of range")))
}

const CHUNK: u8 = 1;
const WORD: u8 = 2;
/// Of a chunk's frame, what is before the chunk.
const HEAD: usize = 18;

/// What a frame is.
#[derive(Clone, Debug, PartialEq)]
pub enum Frame<'a> {
    Chunk(ChunkId, &'a [u8]),
    Word(SceneWord),
}

/// What is said about chunks.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "word", rename_all = "snake_case")]
pub enum SceneWord {
    /// The scene of build `generation` comes: the chunk `table` is its [`Table`]. What the viewer
    /// does not hold of it follows, the table first and then the bodies as the table has them, so
    /// that the viewer can begin while the rest is on its way. In another order it only waits.
    Scene { generation: u64, table: ChunkId },
    /// The build that runs has finished a body.
    Early { generation: u64, body: Early },
    /// Nobody will ask for these chunks again.
    Forget { chunks: Vec<ChunkId> },
}

/// A body of a build that still runs: enough to draw it, and not what one picks from. There is no
/// node yet that it could be, and the build may still fail.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Early {
    /// The [`Node::name`] of the part it is, which no other part has.
    pub part: String,
    pub chunk: ChunkId,
    #[serde(default, skip_serializing_if = "Placement::is_here")]
    pub placement: Placement,
}

impl Frame<'_> {
    pub fn read(frame: &[u8]) -> Result<Frame<'_>, ProtoError> {
        let rest = after_version(frame)?;
        match rest.split_first() {
            Some((&CHUNK, rest)) => {
                let (id, chunk) = rest.split_first_chunk().ok_or_else(|| wrong("truncated"))?;
                Ok(Frame::Chunk(ChunkId(*id), chunk))
            }
            Some((&WORD, json)) => serde_json::from_slice(json)
                .map(Frame::Word)
                .map_err(|e| wrong(e.to_string())),
            Some((kind, _)) => Err(wrong(format!("a frame of kind {kind}"))),
            None => Err(wrong("truncated")),
        }
    }

    pub fn bytes(&self) -> Result<Vec<u8>, ProtoError> {
        let mut out = vec![PROTO_VERSION];
        match self {
            Frame::Chunk(id, chunk) => {
                out.reserve_exact(HEAD + chunk.len() - 1);
                out.push(CHUNK);
                out.extend_from_slice(&id.0);
                out.extend_from_slice(chunk);
            }
            Frame::Word(word) => {
                out.push(WORD);
                serde_json::to_writer(&mut out, word).map_err(|e| wrong(e.to_string()))?;
            }
        }
        Ok(out)
    }
}

fn after_version(bytes: &[u8]) -> Result<&[u8], ProtoError> {
    match bytes.split_first() {
        Some((&PROTO_VERSION, rest)) => Ok(rest),
        Some((&theirs, _)) => Err(ProtoError::Version {
            theirs,
            ours: PROTO_VERSION,
        }),
        None => Err(wrong("empty")),
    }
}

/// Everything of a scene but the geometry of its bodies and the number of its build.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Table {
    pub title: String,
    pub nodes: Vec<Node>,
    pub assemblies: Vec<Assembly>,
    pub bodies: Vec<Placed>,
    /// How many faces, edges, vertices, triangles and points of edges all bodies have together.
    /// Only so that room for them is made once.
    pub sizes: [u32; 5],
}

impl Table {
    /// What is in its chunk.
    fn read(raw: &[u8]) -> Result<Table, ProtoError> {
        serde_json::from_slice(raw).map_err(|e| wrong(e.to_string()))
    }

    /// Of a scene that is cut into bodies with a name each.
    pub fn of(scene: &Scene) -> Table {
        let bodies = scene.bodies.iter().map(|b| {
            let faces = b.faces.start as usize..b.faces.end as usize;
            let faces = scene.faces.get(faces).unwrap_or(&[]);
            let boxes = faces.iter().filter(|_| !b.placement.keeps_boxes());
            Placed {
                chunk: b.chunk,
                node: b.node,
                placement: b.placement,
                faces: FaceRun::of(faces.iter().map(|f| (f.node, f.exact))),
                boxes: boxes.map(|f| f.bbox).collect(),
            }
        });
        let m = &scene.mesh;
        Table {
            title: scene.title.clone(),
            nodes: scene.nodes.clone(),
            assemblies: scene.assemblies.clone(),
            bodies: bodies.collect(),
            sizes: [
                scene.faces.len(),
                scene.edges.len(),
                m.positions.len(),
                m.triangles.len(),
                m.edge_points.len(),
            ]
            .map(|n| n as u32),
        }
    }

    /// The chunks of its bodies, each once, in the order they are first needed.
    pub fn chunks(&self) -> Vec<ChunkId> {
        let mut seen = BTreeSet::new();
        let all = self.bodies.iter().map(|b| b.chunk);
        all.filter(|id| seen.insert(*id)).collect()
    }
}

/// A scene that is being put together, body by body in the order of its table.
struct Growing {
    scene: Scene,
    bodies: std::iter::Peekable<std::vec::IntoIter<Placed>>,
    /// The scene of an earlier build: what has not changed is taken from there.
    before: Option<Arc<Scene>>,
    /// How many of the bodies still to come have this shape.
    uses: BTreeMap<ChunkId, usize>,
    /// Unpacked already.
    shapes: BTreeMap<ChunkId, Shape>,
}

impl Growing {
    fn new(
        generation: u64,
        table: Table,
        before: Option<Arc<Scene>>,
    ) -> Result<Growing, ProtoError> {
        let nodes = &table.nodes;
        let parent = |(i, n): (usize, &Node)| n.parent.is_none_or(|p| (p as usize) < i);
        if !nodes.iter().enumerate().all(parent) {
            return Err(wrong("a node's parent out of range"));
        }
        let known = |n: u32| (n as usize) < nodes.len();
        if !(table.bodies.iter()).all(|b| known(b.node) && b.faces.iter().all(|r| known(r.0))) {
            return Err(wrong("a face's node out of range"));
        }
        for assembly in &table.assemblies {
            assembly.check(nodes.len())?;
        }
        let mut uses = BTreeMap::new();
        for b in &table.bodies {
            *uses.entry(b.chunk).or_default() += 1;
        }
        let mut scene = Scene {
            generation,
            title: table.title,
            nodes: table.nodes,
            assemblies: table.assemblies,
            ..Scene::default()
        };
        // Where there is no room for so many it is found out later, by those that come.
        let [faces, edges, vertices, triangles, points] = table.sizes.map(|n| n as usize);
        let m = &mut scene.mesh;
        let _ = scene.faces.try_reserve_exact(faces);
        let _ = scene.edges.try_reserve_exact(edges);
        let _ = m.edge_ends.try_reserve_exact(edges);
        let _ = m.positions.try_reserve_exact(vertices);
        let _ = m.normals.try_reserve_exact(vertices);
        let _ = m.triangles.try_reserve_exact(triangles);
        let _ = m.triangle_face.try_reserve_exact(triangles);
        let _ = m.edge_points.try_reserve_exact(points);
        Ok(Growing {
            scene,
            bodies: table.bodies.into_iter().peekable(),
            before,
            uses,
            shapes: BTreeMap::new(),
        })
    }

    /// Add the next bodies, as long as `find` finds their shapes. The name of the one it did not
    /// find; `None` when the scene is complete. After an error the body with it is still the next.
    fn grow(
        &mut self,
        find: impl Fn(ChunkId) -> Result<Option<Shape>, ProtoError>,
    ) -> Result<Option<ChunkId>, ProtoError> {
        while let Some(body) = self.bodies.peek() {
            let id = body.chunk;
            let old = self.before.as_ref().and_then(|before| {
                let same = |b: &&Body| b.chunk == id && b.placement == body.placement;
                Some((before, before.bodies.iter().find(same)?))
            });
            let left = self.uses.get(&id).map_or(0, |n| n - 1);
            if let Some((before, old)) = old {
                self.scene.take_over(before, old, body)?;
            } else {
                let known = self.shapes.remove(&id);
                let Some(shape) = known.map_or_else(|| find(id), |shape| Ok(Some(shape)))? else {
                    return Ok(Some(id));
                };
                if left > 0 {
                    self.shapes.insert(id, shape.clone());
                }
                self.scene.add(shape, body)?;
            }
            self.uses.insert(id, left);
            self.bodies.next();
        }
        Ok(None)
    }
}

/// Unpack `chunks` and see that they are what they are called, on all cores.
#[cfg(feature = "pack")]
fn unpack_all(chunks: &BTreeMap<ChunkId, &[u8]>) -> Result<BTreeMap<ChunkId, Shape>, ProtoError> {
    use std::sync::atomic::{AtomicUsize, Ordering};
    let all: Vec<(ChunkId, &[u8])> = chunks.iter().map(|(id, c)| (*id, *c)).collect();
    let next = AtomicUsize::new(0);
    let work = || -> Result<Vec<(ChunkId, Shape)>, ProtoError> {
        let mine = std::iter::from_fn(|| all.get(next.fetch_add(1, Ordering::Relaxed)));
        mine.map(|(id, chunk)| Ok((*id, Shape::read(&id.open(chunk)?)?)))
            .collect()
    };
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get());
    std::thread::scope(|scope| {
        // A thread that cannot be started leaves its share to the others.
        let others = (1..threads.min(all.len()))
            .filter_map(|_| std::thread::Builder::new().spawn_scoped(scope, work).ok());
        let others: Vec<_> = others.collect();
        let mut made = work()?;
        for other in others {
            match other.join() {
                Ok(more) => made.extend(more?),
                Err(panic) => std::panic::resume_unwind(panic),
            }
        }
        Ok(made.into_iter().collect())
    })
}

// ---------------------------------------------------------------------------
// The file
// ---------------------------------------------------------------------------

/// The frames of a scene file: just those that a browser gets which holds nothing.
#[cfg(feature = "pack")]
pub fn frames(file: &[u8]) -> Result<Vec<&[u8]>, ProtoError> {
    let mut rest = after_version(file)?;
    let mut out = Vec::new();
    while !rest.is_empty() {
        let (length, after) = rest.split_first_chunk().ok_or_else(|| wrong("truncated"))?;
        let length = u32::from_le_bytes(*length) as usize;
        let (frame, after) = after
            .split_at_checked(length)
            .ok_or_else(|| wrong("truncated"))?;
        out.push(frame);
        rest = after;
    }
    Ok(out)
}

/// A scene in pieces: what a file has, or what is still to be sent of a build.
#[cfg(feature = "pack")]
pub struct Pieces<'a> {
    pub generation: u64,
    pub table: ChunkId,
    pub chunks: BTreeMap<ChunkId, &'a [u8]>,
}

#[cfg(feature = "pack")]
impl<'a> Pieces<'a> {
    pub fn of_file(file: &'a [u8]) -> Result<Self, ProtoError> {
        let mut frames = frames(file)?.into_iter().map(Frame::read);
        let Some(Frame::Word(SceneWord::Scene { generation, table })) =
            frames.next().transpose()?
        else {
            return Err(wrong("no scene"));
        };
        let chunks = frames.map(|frame| match frame? {
            Frame::Chunk(id, chunk) => Ok((id, chunk)),
            Frame::Word(_) => Err(wrong("not a word for a file")),
        });
        let chunks = chunks.collect::<Result<_, _>>()?;
        Ok(Pieces {
            generation,
            table,
            chunks,
        })
    }

    /// The scene, and the chunks of its bodies in their order. Every index in it is checked, and
    /// that every chunk is what it is called.
    pub fn scene(&self) -> Result<(Scene, Vec<ChunkId>), ProtoError> {
        let missing = |id: ChunkId| wrong(format!("the chunk {id} is missing"));
        let table = self
            .chunks
            .get(&self.table)
            .ok_or_else(|| missing(self.table))?;
        let table = Table::read(&self.table.open(table)?)?;
        let ids = table.chunks();
        let find = |id: &ChunkId| {
            self.chunks
                .get(id)
                .map(|c| (*id, *c))
                .ok_or_else(|| missing(*id))
        };
        let shapes = ids.iter().map(find).collect::<Result<_, _>>()?;
        let mut growing = Growing::new(self.generation, table, None)?;
        growing.shapes = unpack_all(&shapes)?;
        match growing.grow(|_| Ok(None))? {
            Some(id) => Err(missing(id)),
            None => Ok((growing.scene, ids)),
        }
    }
}

/// The scene in a file.
#[cfg(feature = "pack")]
pub fn decode_scene(file: &[u8]) -> Result<Scene, ProtoError> {
    Ok(Pieces::of_file(file)?.scene()?.0)
}

/// A scene as a file. Deterministic: equal scenes give equal bytes. Each body is packed as it
/// stands; one that has a place of its own already has its chunk, see [`scene_file`].
#[cfg(feature = "pack")]
pub fn encode_scene(scene: &Scene) -> Result<Vec<u8>, ProtoError> {
    check(scene)?;
    let mut scene = scene.clone();
    if scene.bodies.is_empty() && !scene.nodes.is_empty() {
        let m = &scene.mesh;
        scene.bodies = vec![Body {
            faces: 0..scene.faces.len() as u32,
            edges: 0..scene.edges.len() as u32,
            vertices: 0..m.positions.len() as u32,
            triangles: 0..m.triangles.len() as u32,
            points: 0..m.edge_points.len() as u32,
            ..Default::default()
        }];
    }
    let mut chunks = BTreeMap::new();
    for i in 0..scene.bodies.len() {
        let packed = scene.cut_out(&scene.bodies[i]).pack()?;
        scene.bodies[i].chunk = packed.id;
        scene.bodies[i].placement = Placement::HERE;
        chunks.insert(packed.id, packed.bytes);
    }
    scene_file(&scene, &chunks)
}

/// The file of a scene whose bodies are packed: `chunks` has them all.
#[cfg(feature = "pack")]
pub fn scene_file(
    scene: &Scene,
    chunks: &BTreeMap<ChunkId, Vec<u8>>,
) -> Result<Vec<u8>, ProtoError> {
    let table = Table::of(scene);
    let json = serde_json::to_vec(&table).map_err(|e| wrong(e.to_string()))?;
    let packed = crate::Packed::new(&json)?;
    let mut out = vec![PROTO_VERSION];
    let mut put = |frame: Frame<'_>| -> Result<(), ProtoError> {
        let frame = frame.bytes()?;
        let length = u32::try_from(frame.len()).map_err(|_| wrong("a frame of over 4 GB"))?;
        out.extend_from_slice(&length.to_le_bytes());
        out.extend_from_slice(&frame);
        Ok(())
    };
    put(Frame::Word(SceneWord::Scene {
        generation: scene.generation,
        table: packed.id,
    }))?;
    put(Frame::Chunk(packed.id, &packed.bytes))?;
    for id in table.chunks() {
        let chunk = chunks
            .get(&id)
            .ok_or_else(|| wrong(format!("the chunk {id} is missing")))?;
        put(Frame::Chunk(id, chunk))?;
    }
    Ok(out)
}

/// What is wrong with a scene nobody received, before it is cut into bodies.
#[cfg(feature = "pack")]
fn check(s: &Scene) -> Result<(), ProtoError> {
    let m = &s.mesh;
    if m.normals.len() != m.positions.len() {
        return bad("the number of normals");
    }
    if m.triangle_face.len() != m.triangles.len() {
        return bad("the number of triangle faces");
    }
    if m.edge_ends.len() != s.edges.len() {
        return bad("the number of edge ends");
    }
    let end = |e: &crate::Edge| u64::from(e.points) + u64::from(e.count);
    if s.edges.iter().any(|e| end(e) > m.edge_points.len() as u64) {
        return bad("an edge's points");
    }
    if s.nodes.is_empty() && !s.faces.is_empty() {
        return bad("a face's node");
    }
    s.assemblies.iter().try_for_each(|a| a.check(s.nodes.len()))
}

// ---------------------------------------------------------------------------
// The browser's side
// ---------------------------------------------------------------------------

/// Puts scenes together from the frames of a connection, and keeps their chunks for the next
/// scene and the next connection: packed, so that they are small beside the scene itself.
#[derive(Default)]
pub struct Assembler {
    /// Their frames.
    chunks: BTreeMap<ChunkId, Vec<u8>>,
    /// The one that came last, unpacked: what it was sent for mostly follows at once.
    newest: Option<(ChunkId, Vec<u8>)>,
    /// Those that were of no use and have not come again since.
    unusable: BTreeSet<ChunkId>,
    due: Option<Due>,
    /// The last scene, as long as somebody shows it.
    last: Option<(u64, ChunkId, Weak<Scene>)>,
}

/// A scene of which not everything is here yet.
struct Due {
    generation: u64,
    table: ChunkId,
    /// It goes on when this one comes.
    lacks: ChunkId,
    /// From when the table is here.
    growing: Option<Growing>,
}

/// What a frame completed.
#[derive(Clone, Debug, PartialEq)]
pub enum Arrived {
    Scene(Arc<Scene>),
    /// A body of the build `generation`, which still runs.
    Early {
        generation: u64,
        body: Early,
        shape: Box<Shape>,
    },
}

impl Assembler {
    /// The chunks that need not be sent again: for [`crate::ClientMsg::Hello`].
    pub fn holds(&self) -> Vec<ChunkId> {
        self.chunks.keys().copied().collect()
    }

    /// The chunks that were sent and are not held, because nothing could be done with them: for
    /// [`crate::ClientMsg::Unusable`], after an error of [`Self::take`].
    pub fn unusable(&self) -> Vec<ChunkId> {
        self.unusable.iter().copied().collect()
    }

    /// What is half here will not be completed: the connection is lost, or nobody wants it now.
    pub fn stop(&mut self) {
        self.due = None;
        self.newest = None;
    }

    /// After an error [`Self::unusable`] names what has to be sent again, and so has the word of
    /// the scene.
    pub fn take(&mut self, frame: Vec<u8>) -> Result<Option<Arrived>, ProtoError> {
        match Frame::read(&frame)? {
            Frame::Chunk(id, chunk) => {
                let raw = unpacked(chunk).map_err(|why| self.refuse([id], why))?;
                self.newest = Some((id, raw));
                self.unusable.remove(&id);
                self.chunks.insert(id, frame);
                match self.due.take_if(|due| due.lacks == id) {
                    Some(due) => self.go_on(due),
                    None => Ok(None),
                }
            }
            Frame::Word(SceneWord::Scene { generation, table }) => {
                // The same one again, after the connection came back.
                if let Some((g, t, scene)) = &self.last {
                    let same = scene.upgrade().filter(|_| (*g, *t) == (generation, table));
                    if let Some(scene) = same {
                        self.due = None;
                        return Ok(Some(Arrived::Scene(scene)));
                    }
                }
                self.go_on(Due {
                    generation,
                    table,
                    lacks: table,
                    growing: None,
                })
            }
            // Said already, and the scene has the body too.
            Frame::Word(SceneWord::Early { body, .. }) if self.unusable.contains(&body.chunk) => {
                Ok(None)
            }
            Frame::Word(SceneWord::Early { generation, body }) => {
                let shape = self
                    .shape(body.chunk)
                    .and_then(|shape| shape.ok_or_else(|| wrong("a body before its chunk")));
                let shape = shape.map_err(|why| self.refuse([body.chunk], why))?.into();
                Ok(Some(Arrived::Early {
                    generation,
                    body,
                    shape,
                }))
            }
            Frame::Word(SceneWord::Forget { chunks }) => {
                chunks.iter().for_each(|id| {
                    self.chunks.remove(id);
                });
                Ok(None)
            }
        }
    }

    /// These are of no use, or one of them is.
    fn refuse(&mut self, chunks: impl IntoIterator<Item = ChunkId>, why: ProtoError) -> ProtoError {
        for id in chunks {
            self.chunks.remove(&id);
            self.unusable.insert(id);
        }
        why
    }

    /// What is in a chunk, if that is here.
    fn open(&self, id: ChunkId) -> Result<Option<Cow<'_, [u8]>>, ProtoError> {
        let Some(chunk) = self.chunks.get(&id).and_then(|frame| frame.get(HEAD..)) else {
            return Ok(None);
        };
        Ok(Some(match &self.newest {
            Some((newest, raw)) if *newest == id => raw.into(),
            _ => unpacked(chunk)?.into(),
        }))
    }

    fn shape(&self, id: ChunkId) -> Result<Option<Shape>, ProtoError> {
        let raw = self.open(id)?;
        raw.map(|raw| Shape::read(&raw)).transpose()
    }

    /// As far as the chunks reach.
    fn go_on(&mut self, mut due: Due) -> Result<Option<Arrived>, ProtoError> {
        let table = due.table;
        let mut growing = match due.growing.take() {
            Some(growing) => growing,
            None => {
                let before = self.last.as_ref().and_then(|(_, _, scene)| scene.upgrade());
                let begin =
                    |raw: Cow<[u8]>| Growing::new(due.generation, Table::read(&raw)?, before);
                match self.open(table).and_then(|raw| raw.map(begin).transpose()) {
                    Ok(Some(growing)) => growing,
                    Ok(None) => {
                        self.due = Some(due);
                        return Ok(None);
                    }
                    Err(why) => return Err(self.refuse([table], why)),
                }
            }
        };
        let lacks = growing.grow(|id| self.shape(id)).map_err(|why| {
            // They do not fit together, and which of the two is wrong cannot be told.
            let body = growing.bodies.peek().map(|b| b.chunk);
            self.refuse(body.into_iter().chain([table]), why)
        })?;
        if let Some(lacks) = lacks {
            due.lacks = lacks;
            due.growing = Some(growing);
            self.due = Some(due);
            return Ok(None);
        }
        let scene = Arc::new(growing.scene);
        self.last = Some((due.generation, due.table, Arc::downgrade(&scene)));
        self.newest = None;
        Ok(Some(Arrived::Scene(scene)))
    }
}
