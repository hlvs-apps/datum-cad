//! A scene as the tabs get it: frames, made once for all of them. Which of them a tab needs is the
//! business of its [`super::outbox`].

use std::collections::BTreeMap;
use std::path::Path;

use axum::body::Bytes;
use datum_view_proto::{
    ChunkId, Early, Frame, NodeRole, Pieces, Placement, ProtoError, Scene, SceneWord,
};

use crate::display::protocol::chunk_file;

/// The frame of a chunk.
pub(super) type Chunk = (ChunkId, Bytes);

/// All of one scene.
#[derive(Debug, PartialEq)]
pub(super) struct Parcel {
    /// The word that it comes.
    pub word: Bytes,
    /// In the order they are sent: its table, then its bodies.
    pub chunks: Vec<Chunk>,
}

/// A body of the build that runs.
#[derive(Debug, PartialEq)]
pub(super) struct EarlyBody {
    pub chunk: Chunk,
    /// The word that it is there, for after the chunk.
    pub word: Bytes,
}

fn word(word: SceneWord) -> Result<Bytes, ProtoError> {
    Frame::Word(word).bytes().map(Bytes::from)
}

/// `chunk`, if it is the one of this name: a tab could not tell, and would show a wrong body or
/// none.
fn checked(id: ChunkId, chunk: &[u8]) -> Result<Bytes, ProtoError> {
    id.open(chunk)?;
    Frame::Chunk(id, chunk).bytes().map(Bytes::from)
}

/// The word that a tab may drop these.
pub(super) fn forget(chunks: Vec<ChunkId>) -> Option<Bytes> {
    word(SceneWord::Forget { chunks }).ok()
}

impl Parcel {
    /// The scene the build child wrote as build `generation`: every chunk [`checked`], and ready to
    /// be sent. Chunks that `known` has are taken from there, so that what does not change from build to build is in
    /// memory once, also while a slow tab is still being sent an older scene.
    pub fn open(
        file: &[u8],
        generation: u64,
        known: &BTreeMap<ChunkId, Bytes>,
    ) -> Result<(Scene, Parcel), ProtoError> {
        // The child counts nothing: only the session knows which build this is.
        let pieces = Pieces {
            generation,
            ..Pieces::of_file(file)?
        };
        let (scene, bodies) = pieces.scene()?;
        let table = pieces.table;
        let frame = |id: ChunkId| match (known.get(&id), pieces.chunks.get(&id)) {
            (Some(frame), _) => Ok((id, frame.clone())),
            (None, Some(chunk)) => Ok((id, Frame::Chunk(id, chunk).bytes()?.into())),
            // The scene was put together from them.
            (None, None) => Err(ProtoError::Decode(format!("the chunk {id} is missing"))),
        };
        let parcel = Parcel {
            word: word(SceneWord::Scene { generation, table })?,
            chunks: std::iter::once(table)
                .chain(bodies)
                .map(frame)
                .collect::<Result<_, _>>()?,
        };
        Ok((scene, parcel))
    }
}

/// What the tabs show while a build runs.
pub(super) struct Before {
    /// By the part: what it is and where it stands.
    bodies: BTreeMap<String, (ChunkId, Placement)>,
    /// The frames of the scene.
    pub chunks: BTreeMap<ChunkId, Bytes>,
}

impl Before {
    pub fn of(scene: &Scene, parcel: &Parcel) -> Self {
        let bodies = scene.bodies.iter().filter_map(|b| {
            let node = scene.nodes.get(b.node as usize)?;
            let part = node.role == NodeRole::Part;
            part.then(|| (node.name.clone(), (b.chunk, b.placement)))
        });
        Before {
            bodies: bodies.collect(),
            chunks: parcel.chunks.iter().cloned().collect(),
        }
    }

    /// The body the build child says is finished, if the tabs show another one in its place.
    pub async fn news(
        &self,
        line: &str,
        out: &Path,
        generation: u64,
    ) -> Result<Option<EarlyBody>, String> {
        let body: Early = serde_json::from_str(line).map_err(|e| e.to_string())?;
        if self.bodies.get(&body.part) == Some(&(body.chunk, body.placement)) {
            return Ok(None);
        }
        let id = body.chunk;
        let frame = match self.chunks.get(&id) {
            // It has only moved.
            Some(frame) => frame.clone(),
            None => {
                let file = out.join(chunk_file(id));
                let read = move || {
                    let chunk = std::fs::read(file).map_err(|e| e.to_string())?;
                    checked(id, &chunk).map_err(|e| e.to_string())
                };
                let read = tokio::task::spawn_blocking(read).await;
                let read = read.map_err(|e| e.to_string()).flatten();
                read.map_err(|e| format!("{}: {e}", chunk_file(id)))?
            }
        };
        let word = word(SceneWord::Early { generation, body }).map_err(|e| e.to_string())?;
        Ok(Some(EarlyBody {
            chunk: (id, frame),
            word,
        }))
    }
}
