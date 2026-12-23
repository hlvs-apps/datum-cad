//! The viewer's meshes ([`GeometryBackend::display_meshes_as_made`]), kept between builds.
//!
//! Every display build is a process of its own, and meshing a big machine takes it as long as
//! building it. So a mesh is kept in the persistent geometry cache (`geom_cache`, *Auxiliary
//! entries*: its trust model, its size cap, its eviction) and read back by the next build.
//!
//! ## The own frame
//!
//! A body is meshed in its OWN FRAME: the shape as its construction node made it, before the
//! assembly put it in its place. Changing a value moves many bodies and changes few, and a
//! machine has the same screw many times: all of these are one mesh in several places
//! ([`PlacedMesh`]). A move of the kernel copies the geometry and rounds it anew, so where a
//! body came from is not read from its geometry but remembered with its handle
//! ([`OcctBackend::own_frame`]). The remembered moves end at a construction node, whose shape
//! is the same whether it was built or read from the cache; so the mesh, too, does not depend
//! on what the cache held.
//!
//! ## Face by face
//!
//! A changed part keeps most of its faces, and those are not meshed again. The edges of the part
//! are discretised first, which is quick; that settles the points neighbouring faces share. What
//! is left is a function of one face and its border ([`FacePart`]): the triangles, and the exact
//! area, centroid and box, which take as long. It is made as seen from the face's ANCHOR, a point
//! that moves with the face, with all coordinates on a grid of 2^-24 mm (`viewer_faces.cpp`, *the
//! local face*). So a threaded hole that a change shifts within the part is found again, and so is
//! the same hole beside it, though every number of it was rounded differently where it stands. The
//! points of the border are the edges' own: neighbours meet without a gap whichever of them was
//! made anew.
//!
//! A face is held to the tolerance it is asked for, MEASURED as an export's faces are, and one that
//! misses it is split where it does. An export meshes the whole part finer instead, and its meshes
//! are its own (`mesh_for_export`).
//!
//! ## What is kept
//!
//! All of it is a function of its key alone, so a mesh put together from kept faces is bit for bit
//! the one made from nothing.
//!
//! - A BODY ([`Body`]), under the content of the shape in its own frame (the SHA-256 of its exact
//!   bytes, as the collision meshes' keys: `shared_meshes`, *The keys*) and the deflection: the
//!   parts of its faces, each different one once and with its key, and the edges.
//! - The BOXES of the faces of a turned body, under the body's key and the rotation. A box turned
//!   with its face is not the box of the turned face, so they are measured. Only a quarter turn
//!   takes boxes to boxes, and no translation needs new ones.
//! - The FACE INDEX, one entry: which of the bodies made last have which faces. A face is not
//!   stored a second time for the bodies to come; they find it in the body it was made for. An
//!   index that is lost or out of date costs time and changes nothing.

use std::collections::{BTreeMap, BTreeSet};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, OnceLock};

use datum_core::assembly::Transform;
use datum_core::geom::display::{DisplayEdge, DisplayFace, DisplayMesh, FaceSurface, PlacedMesh};
use datum_core::geom::{BBox, GeometryError, GeometryResult, Handle};
use serde::de::DeserializeOwned;
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};

use crate::geom_cache::GeomCache;
use crate::viewer::{self, Model, OcctCtx};
use crate::OcctBackend;

/// Counters of one backend's display meshes, for tests and timing reports: each distinct mesh
/// counts once, however many bodies have it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct DisplayMeshStats {
    /// Read back from the persistent geometry cache.
    pub kept: u64,
    /// Made anew.
    pub made: u64,
    /// The faces that were meshed for those made anew. The rest of theirs were kept from other
    /// bodies, or are there several times.
    pub faces_made: u64,
}

pub(crate) type Key = [u8; 32];

const MESH_DOMAIN: &[u8] = b"datum display mesh 2\n";
const FACE_DOMAIN: &[u8] = b"datum display face 1\n";
const INDEX_DOMAIN: &[u8] = b"datum display face index 1\n";
const UNKEYED_DOMAIN: &[u8] = b"datum display mesh without content 1\n";
const BOXES_DOMAIN: &[u8] = b"datum display boxes 1\n";

fn key_of(domain: &[u8], parts: &[&[u8]]) -> Key {
    let mut h = Sha256::new();
    h.update(domain);
    for part in parts {
        h.update((part.len() as u64).to_le_bytes());
        h.update(part);
    }
    h.finalize().into()
}

/// A mesh in the shape's own frame, with its key.
type Made = (Arc<DisplayMesh>, Key);

/// What a build added to the cache's holdings, written when all of it is there.
type Fresh = Vec<(Key, Vec<u8>)>;

/// The entry of `value` under `key`, which it names itself: an entry that got under another
/// one's name is none.
fn encode(key: &Key, value: &impl Serialize) -> Option<Vec<u8>> {
    postcard::to_stdvec(&(key, value)).ok()
}

/// The value of an entry [`encode`] wrote under `key`; `None` for any other bytes.
fn decode<T: DeserializeOwned>(key: &Key, bytes: &[u8]) -> Option<T> {
    match postcard::take_from_bytes::<(Key, T)>(bytes) {
        Ok(((named, value), [])) if named == *key => Some(value),
        _ => None,
    }
}

/// The key of a face from everything its part is made of.
pub(crate) fn face_key(bytes: &[u8]) -> Key {
    key_of(FACE_DOMAIN, &[bytes])
}

/// The mesh and the facts of a face as seen from its anchor.
#[derive(Debug, PartialEq, Serialize, Deserialize)]
pub(crate) struct FacePart {
    /// How many points its border has.
    pub border: u32,
    /// By vertex: the point of the border it is, or `border` + the number of an inner one.
    pub nodes: Vec<u32>,
    pub inner: Vec<[f32; 3]>,
    pub normals: Vec<[f32; 3]>,
    pub tris: Vec<[u32; 3]>,
    pub facts: DisplayFace,
}

/// A face of a [`Body`].
#[derive(Debug, PartialEq, Serialize, Deserialize)]
pub(crate) struct BodyFace {
    /// Which of the body's parts it is.
    pub part: u32,
    pub anchor: [f64; 3],
    /// The edges around it: their points, in this order, are the points of its border.
    pub border: Vec<u32>,
}

/// A body as it is kept: enough to put its mesh together, and to find its faces again.
#[derive(Debug, PartialEq, Serialize, Deserialize)]
pub(crate) struct Body {
    #[serde(with = "shared_parts")]
    pub parts: Vec<(Key, Arc<FacePart>)>,
    pub faces: Vec<BodyFace>,
    /// Each with all its points, also those that are not drawn.
    pub edges: Vec<DisplayEdge>,
    pub drawn: Vec<bool>,
}

mod shared_parts {
    use super::{Arc, FacePart, Key};
    use serde::{Deserialize, Deserializer, Serializer};

    pub fn serialize<S: Serializer>(v: &[(Key, Arc<FacePart>)], s: S) -> Result<S::Ok, S::Error> {
        s.collect_seq(v.iter().map(|(key, part)| (key, part.as_ref())))
    }

    pub fn deserialize<'de, D: Deserializer<'de>>(
        d: D,
    ) -> Result<Vec<(Key, Arc<FacePart>)>, D::Error> {
        let parts = Vec::<(Key, FacePart)>::deserialize(d)?;
        Ok(parts.into_iter().map(|(k, p)| (k, Arc::new(p))).collect())
    }
}

impl Body {
    fn face_names(&self) -> Vec<FaceName> {
        self.parts.iter().map(|(key, _)| name_of(key)).collect()
    }

    /// The mesh of the body; `None` when it does not fit together.
    fn mesh(&self) -> Option<DisplayMesh> {
        let mut out = DisplayMesh::default();
        for (k, face) in (0u32..).zip(&self.faces) {
            let (_, part) = self.parts.get(face.part as usize)?;
            let mut border: Vec<[f32; 3]> = Vec::with_capacity(part.border as usize);
            for &e in &face.border {
                border.extend(&self.edges.get(e as usize)?.points);
            }
            if border.len() != part.border as usize || part.nodes.len() != part.normals.len() {
                return None;
            }
            let at = Transform::translation(face.anchor[0], face.anchor[1], face.anchor[2]);
            let first = u32::try_from(out.positions.len()).ok()?;
            for &node in &part.nodes {
                let node = node as usize;
                out.positions.push(match node.checked_sub(border.len()) {
                    None => border[node],
                    Some(inner) => {
                        let p = part.inner.get(inner)?.map(f64::from);
                        at.apply(p).map(|v| v as f32)
                    }
                });
            }
            out.normals.extend(&part.normals);
            for t in &part.tris {
                if t.iter().any(|&v| v as usize >= part.nodes.len()) {
                    return None;
                }
                out.tris.push(t.map(|v| v + first));
                out.tri_face.push(k);
            }
            out.faces.push(shifted(&part.facts, &at));
        }
        if self.drawn.len() != self.edges.len() {
            return None;
        }
        for (e, drawn) in self.edges.iter().zip(&self.drawn) {
            if e.faces.iter().any(|&f| f as usize >= self.faces.len()) {
                return None;
            }
            out.edges.push(DisplayEdge {
                points: if *drawn { e.points.clone() } else { Vec::new() },
                curve: e.curve.clone(),
                faces: e.faces.clone(),
                ..*e
            });
        }
        Some(out)
    }
}

fn kept_body(cache: &GeomCache, key: &Key) -> Option<Body> {
    decode(key, &cache.load_aux(key)?)
}

/// `face` moved by `by`, a translation.
fn shifted(face: &DisplayFace, by: &Transform) -> DisplayFace {
    let mut face = face.clone();
    if let FaceSurface::Plane { origin: at, .. }
    | FaceSurface::Cylinder { origin: at, .. }
    | FaceSurface::Cone { origin: at, .. }
    | FaceSurface::Sphere { center: at, .. }
    | FaceSurface::Torus { center: at, .. } = &mut face.surface
    {
        *at = by.apply(*at);
    }
    for p in [&mut face.centroid, &mut face.bbox_min, &mut face.bbox_max] {
        *p = by.apply(*p);
    }
    face
}

/// Which faces the bodies made last have, the latest first: the first bytes of their keys.
type FaceIndex = Vec<(Key, Vec<FaceName>)>;
type FaceName = [u8; 8];

/// How many faces the index names at most (4 MB).
const INDEXED_FACES: usize = 500_000;

fn name_of(key: &Key) -> FaceName {
    std::array::from_fn(|i| key[i])
}

/// `rot` without what rounding leaves of a cosine of 90 degrees, when it is made of quarter turns.
/// Such a turn takes boxes to boxes.
fn straightened(rot: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let straight = rot.map(|row| row.map(f64::round));
    let off = (rot.iter().flatten().zip(straight.iter().flatten())).map(|(a, b)| (a - b).abs());
    if off.fold(0.0, f64::max) <= 1e-15 {
        straight.map(|row| row.map(|v| v + 0.0)) // no negative zero
    } else {
        rot
    }
}

fn is_straight(rot: &[[f64; 3]; 3]) -> bool {
    (rot.iter().flatten()).all(|v| *v == 0.0 || v.abs() == 1.0)
}

fn box_of(face: &DisplayFace) -> BBox {
    BBox {
        min: face.bbox_min,
        max: face.bbox_max,
    }
}

impl OcctBackend {
    /// `to` is `from` moved rigidly by `by` (`None`: by nothing that can be told).
    pub(crate) fn note_move(&mut self, from: Handle, to: Handle, by: Option<Transform>) {
        if let Some(by) = by {
            self.moves.insert(to.0, (from, by));
        }
        self.alias_mesh(from, to, by);
    }

    /// The shape `h` was before it was put in its place, and the move from there.
    fn own_frame(&self, h: Handle) -> (Handle, Transform) {
        let (mut own, mut at) = (h, Transform::IDENTITY);
        while !self.origins.is_result(own) {
            let Some((from, by)) = self.moves.get(&own.0) else {
                break;
            };
            at = at.compose(by);
            own = *from;
        }
        (own, at)
    }

    /// [`GeometryBackend::display_meshes_as_made`](datum_core::geom::GeometryBackend).
    pub(crate) fn make_display_meshes(
        &mut self,
        bodies: &[Handle],
        deflection: &dyn Fn(f64) -> f64,
        made: &(dyn Fn(usize, GeometryResult<PlacedMesh>) + Sync),
    ) {
        let jobs = self.mesh_jobs(bodies, deflection, made);
        let cache = &self.geom_cache;
        let kept = viewer::on_all_cores(&self.ctx, &vec![0; jobs.len()], |ctx, i| {
            let job = &jobs[i];
            let mut fresh = Fresh::new();
            let body = job.key.and_then(|key| {
                let body = kept_body(cache, &key)?;
                let mesh = Arc::new(body.mesh()?);
                job.hand_out(ctx, cache, Ok((mesh, key)), made, &mut fresh);
                Some((key, body))
            });
            Ok((body, fresh))
        });
        let mut known: BTreeMap<Key, Arc<FacePart>> = BTreeMap::new();
        let mut index: FaceIndex = Vec::new();
        let mut fresh = Fresh::new();
        let mut missing: Vec<&Job> = Vec::new();
        for (job, kept) in jobs.iter().zip(kept) {
            match kept {
                Ok((Some((key, body)), boxes)) => {
                    index.push((key, body.face_names()));
                    known.extend(body.parts);
                    fresh.extend(boxes);
                }
                _ => missing.push(job),
            }
        }
        if !missing.is_empty() {
            let mut new = self.make_bodies(&missing, known, made, &mut fresh);
            new.extend(index);
            fresh.extend(self.grown_index(new));
        }
        let stats = &mut self.display_mesh_stats;
        stats.kept += (jobs.len() - missing.len()) as u64;
        stats.made += missing.len() as u64;
        self.geom_cache.store_aux_many(&fresh);
    }

    /// Every mesh the `bodies` need, once, with the bodies that have it. A body that cannot be
    /// looked at is told of at once.
    fn mesh_jobs(
        &self,
        bodies: &[Handle],
        deflection: &dyn Fn(f64) -> f64,
        made: &(dyn Fn(usize, GeometryResult<PlacedMesh>) + Sync),
    ) -> Vec<Job> {
        let own: Vec<(Handle, Transform)> = bodies.iter().map(|&h| self.own_frame(h)).collect();
        let mut shapes: Vec<Handle> = own.iter().map(|(shape, _)| *shape).collect();
        shapes.sort_unstable();
        shapes.dedup();
        let handles: Vec<usize> = shapes.iter().map(|h| h.0).collect();
        let threads = std::thread::available_parallelism().map_or(1, |n| n.get());
        let contents = self.mesh_keys(&shapes, false, threads);
        let frames = viewer::side_by_side(&self.ctx, &handles, |ctx, i| {
            viewer::own_frame(ctx, handles[i])
        });
        let mut jobs: Vec<Job> = Vec::new();
        let mut by_key: BTreeMap<Key, usize> = BTreeMap::new();
        let mut by_shape: BTreeMap<Handle, usize> = BTreeMap::new();
        for (i, (shape, at)) in own.into_iter().enumerate() {
            let Ok(nth) = shapes.binary_search(&shape) else {
                continue; // it is there: `shapes` are the same ones
            };
            let (pose, diagonal) = match &frames[nth] {
                Ok(frame) => frame,
                Err(e) => {
                    made(i, Err(e.clone()));
                    continue;
                }
            };
            let job = *by_shape.entry(shape).or_insert_with(|| {
                let deflection = deflection(*diagonal);
                let key = contents[nth].as_ref().map(|c| {
                    let bits = deflection.to_bits().to_le_bytes();
                    key_of(MESH_DOMAIN, &[&c.content, &bits])
                });
                let new = jobs.len();
                let job = key.map_or(new, |key| *by_key.entry(key).or_insert(new));
                if job == new {
                    jobs.push(Job {
                        handle: shape.0,
                        key,
                        deflection,
                        bodies: Vec::new(),
                    });
                }
                job
            });
            let mut at = at.compose(pose);
            at.rot = straightened(at.rot);
            jobs[job].bodies.push((i, at));
        }
        jobs
    }

    /// Make the bodies of `jobs` of the faces that are `known`, those found in the cache and new
    /// ones, and hand each out as soon as its last face is there. Returns the faces of each, and
    /// adds what the cache should keep to `fresh`.
    fn make_bodies(
        &mut self,
        jobs: &[&Job],
        mut known: BTreeMap<Key, Arc<FacePart>>,
        made: &(dyn Fn(usize, GeometryResult<PlacedMesh>) + Sync),
        fresh: &mut Fresh,
    ) -> FaceIndex {
        let handles: Vec<usize> = jobs.iter().map(|j| j.handle).collect();
        let models: Vec<GeometryResult<(Model, Vec<Key>)>> =
            viewer::side_by_side(&self.ctx, &handles, |ctx, i| {
                let model = Model::new(ctx, handles[i], jobs[i].deflection)?;
                let keys = model.face_keys()?;
                Ok((model, keys))
            });
        self.find_faces(&models, &mut known);

        // Every face that is not known yet, once, and the bodies that wait for it.
        let mut todo: Vec<Todo> = Vec::new();
        let mut nth: BTreeMap<Key, usize> = BTreeMap::new();
        let mut waits: Vec<AtomicUsize> = Vec::with_capacity(jobs.len());
        for (i, model) in models.iter().enumerate() {
            let mut count = 0;
            for (k, key) in (0u32..).zip(model.iter().flat_map(|(_, keys)| keys)) {
                if known.contains_key(key) {
                    continue;
                }
                let t = *nth.entry(*key).or_insert_with(|| {
                    todo.push(Todo {
                        face: (i, k),
                        for_bodies: Vec::new(),
                        part: OnceLock::new(),
                    });
                    todo.len() - 1
                });
                if todo[t].for_bodies.last() != Some(&i) {
                    todo[t].for_bodies.push(i);
                    count += 1;
                }
            }
            waits.push(AtomicUsize::new(count));
        }
        self.display_mesh_stats.faces_made += todo.len() as u64;

        let part_of = |key: &Key| -> GeometryResult<Arc<FacePart>> {
            let new = || nth.get(key).and_then(|&t| todo[t].part.get());
            match known.get(key) {
                Some(part) => Ok(Arc::clone(part)),
                None => new().cloned().unwrap_or_else(|| {
                    Err(GeometryError::new("display_mesh: a face was left out"))
                }),
            }
        };
        let cache = &self.geom_cache;
        let finish = |ctx: &OcctCtx, i: usize| -> (Fresh, Option<(Key, Vec<FaceName>)>) {
            let mut fresh = Fresh::new();
            let done = models[i]
                .as_ref()
                .map_err(Clone::clone)
                .and_then(|(model, keys)| {
                    let parts = keys.iter().map(|key| Ok((*key, part_of(key)?)));
                    new_body(
                        model,
                        &parts.collect::<GeometryResult<Vec<_>>>()?,
                        jobs[i].key,
                    )
                });
            let (mesh, index) = match done {
                Ok((mesh, key, entry)) => {
                    let index = entry.map(|(names, bytes)| {
                        fresh.push((key, bytes));
                        (key, names)
                    });
                    (Ok((Arc::new(mesh), key)), index)
                }
                Err(e) => (Err(e), None),
            };
            jobs[i].hand_out(ctx, cache, mesh, made, &mut fresh);
            (fresh, index)
        };
        // First what waits for nothing, then the faces, body by body.
        let ready: Vec<usize> = (0..jobs.len())
            .filter(|&i| waits[i].load(Ordering::Relaxed) == 0)
            .collect();
        let steps =
            viewer::on_all_cores(&self.ctx, &vec![0; ready.len() + todo.len()], |ctx, n| {
                let Some(t) = n.checked_sub(ready.len()) else {
                    return Ok(vec![finish(ctx, ready[n])]);
                };
                let (i, k) = todo[t].face;
                let part = models[i].as_ref().map_err(Clone::clone);
                let part = part.and_then(|(model, _)| model.part(k)).map(Arc::new);
                let _ = todo[t].part.set(part); // nobody else sets it
                let last = |i: &&usize| waits[**i].fetch_sub(1, Ordering::AcqRel) == 1;
                let done = todo[t].for_bodies.iter().filter(last);
                Ok(done.map(|&i| finish(ctx, i)).collect())
            });
        let mut index = FaceIndex::new();
        for (entries, faces) in steps.into_iter().flatten().flatten() {
            fresh.extend(entries);
            index.extend(faces);
        }
        // In the order of the keys, not in the one they were finished in.
        index.sort_unstable();
        index
    }

    /// Read back the bodies that have faces of `models` which are not `known` yet.
    fn find_faces(
        &self,
        models: &[GeometryResult<(Model, Vec<Key>)>],
        known: &mut BTreeMap<Key, Arc<FacePart>>,
    ) {
        let keys = models.iter().flatten().flat_map(|(_, keys)| keys);
        let mut wanted: BTreeSet<FaceName> = (keys.filter(|key| !known.contains_key(*key)))
            .map(name_of)
            .collect();
        if wanted.is_empty() {
            return;
        }
        for (body, faces) in self.face_index() {
            // Not a big body for a few faces that happen to be like some of its own.
            let found = faces.iter().filter(|f| wanted.contains(*f)).count();
            if found == 0 || (found < 50 && found * 10 < faces.len()) {
                continue;
            }
            if let Some(body) = kept_body(&self.geom_cache, &body) {
                for (key, part) in body.parts {
                    wanted.remove(&name_of(&key));
                    known.insert(key, part);
                }
            }
        }
    }

    fn face_index(&self) -> FaceIndex {
        let key = key_of(INDEX_DOMAIN, &[]);
        (self.geom_cache.load_aux(&key))
            .and_then(|bytes| decode(&key, &bytes))
            .unwrap_or_default()
    }

    /// The entry of the face index with the bodies of this build, `now`, before those it has.
    fn grown_index(&self, now: FaceIndex) -> Option<(Key, Vec<u8>)> {
        let mut bodies: BTreeSet<Key> = BTreeSet::new();
        let mut faces = 0;
        let mut index = now;
        index.extend(self.face_index());
        index.retain(|(body, names)| {
            faces += names.len();
            bodies.insert(*body) && faces <= INDEXED_FACES
        });
        let key = key_of(INDEX_DOMAIN, &[]);
        Some((key, encode(&key, &index)?))
    }
}

/// A mesh to make or to find, and the bodies that have it.
struct Job {
    /// One of the shapes with this mesh.
    handle: usize,
    /// `None` for a shape whose content cannot be told.
    key: Option<Key>,
    deflection: f64,
    /// By place in the caller's list, with where each stands.
    bodies: Vec<(usize, Transform)>,
}

impl Job {
    /// Give every body of the job its mesh.
    fn hand_out(
        &self,
        ctx: &OcctCtx,
        cache: &GeomCache,
        mesh: GeometryResult<Made>,
        made: &(dyn Fn(usize, GeometryResult<PlacedMesh>) + Sync),
        fresh: &mut Fresh,
    ) {
        // Equal parts often stand the same way round.
        let mut turned: BTreeMap<[u64; 9], GeometryResult<Vec<BBox>>> = BTreeMap::new();
        for (i, at) in &self.bodies {
            let placed = mesh.as_ref().map_err(Clone::clone).and_then(|(mesh, key)| {
                let mut bits = [0; 9];
                for (to, v) in bits.iter_mut().zip(at.rot.iter().flatten()) {
                    *to = v.to_bits();
                }
                let boxes = turned.entry(bits).or_insert_with(|| {
                    self.turned_boxes(ctx, cache, mesh, key, &at.rot, &bits, fresh)
                });
                let shift = |p: [f64; 3]| std::array::from_fn(|k| at.trans[k] + p[k]);
                let boxes = boxes.as_ref().map_err(Clone::clone)?.iter().map(|b| BBox {
                    min: shift(b.min),
                    max: shift(b.max),
                });
                Ok(PlacedMesh {
                    mesh: Arc::clone(mesh),
                    key: *key,
                    at: *at,
                    boxes: boxes.collect(),
                })
            });
            made(*i, placed);
        }
    }

    /// The box of every face of `mesh` turned by `rot` (`bits`: the same).
    #[allow(clippy::too_many_arguments)]
    fn turned_boxes(
        &self,
        ctx: &OcctCtx,
        cache: &GeomCache,
        mesh: &DisplayMesh,
        key: &Key,
        rot: &[[f64; 3]; 3],
        bits: &[u64; 9],
        fresh: &mut Fresh,
    ) -> GeometryResult<Vec<BBox>> {
        if is_straight(rot) {
            let turn = Transform {
                rot: *rot,
                trans: [0.0; 3],
            };
            let turned = mesh.faces.iter().map(|f| {
                let b = box_of(f);
                let (p, q) = (turn.apply_dir(b.min), turn.apply_dir(b.max));
                BBox {
                    min: std::array::from_fn(|k| p[k].min(q[k])),
                    max: std::array::from_fn(|k| p[k].max(q[k])),
                }
            });
            return Ok(turned.collect());
        }
        let bytes: Vec<u8> = bits.iter().flat_map(|b| b.to_le_bytes()).collect();
        let key = key_of(BOXES_DOMAIN, &[key, &bytes]);
        let kept = (cache.load_aux(&key)).and_then(|bytes| decode::<Vec<BBox>>(&key, &bytes));
        if let Some(boxes) = kept.filter(|b| b.len() == mesh.faces.len()) {
            return Ok(boxes);
        }
        let boxes = viewer::turned_face_boxes(ctx, self.handle, rot)?;
        fresh.extend(encode(&key, &boxes).map(|bytes| (key, bytes)));
        Ok(boxes)
    }
}

/// A face to mesh.
struct Todo {
    /// Which model has it, and as which face.
    face: (usize, u32),
    /// The models that have it.
    for_bodies: Vec<usize>,
    part: OnceLock<GeometryResult<Arc<FacePart>>>,
}

/// The mesh of a body made of `parts`, with its key (`None`: its content cannot be told) and, if it
/// can be kept, its faces and its entry for the cache.
#[allow(clippy::type_complexity)]
fn new_body(
    model: &Model,
    parts: &[(Key, Arc<FacePart>)],
    key: Option<Key>,
) -> GeometryResult<(DisplayMesh, Key, Option<(Vec<FaceName>, Vec<u8>)>)> {
    let body = model.body(parts)?;
    let mesh = body.mesh().ok_or_else(|| {
        GeometryError::new("display_mesh: the faces and edges do not fit together")
    })?;
    if let Some(key) = key {
        let entry = encode(&key, &body).map(|bytes| (body.face_names(), bytes));
        return Ok((mesh, key, entry));
    }
    // A shape that cannot be written has no content to go by, but its mesh has.
    let bytes =
        postcard::to_stdvec(&mesh).map_err(|e| GeometryError::new(format!("display_mesh: {e}")))?;
    Ok((mesh, key_of(UNKEYED_DOMAIN, &[&bytes]), None))
}

#[cfg(test)]
mod tests {
    use super::*;
    use datum_core::geom::display::EdgeCurve;

    /// A triangle of three edges around one inner point, twice: at home and 5 mm up.
    fn body() -> Body {
        let corners = [[0.0f32, 0.0, 0.0], [3.0, 0.0, 0.0], [0.0, 3.0, 0.0]];
        let up = |p: [f32; 3], z: f32| [p[0], p[1], p[2] + z];
        let edge = |face: u32, k: usize| DisplayEdge {
            curve: EdgeCurve::Line {
                direction: [1.0, 0.0, 0.0],
            },
            length: 3.0,
            ends: [[0.0; 3]; 2],
            points: vec![
                up(corners[k], 5.0 * face as f32),
                up(corners[(k + 1) % 3], 5.0 * face as f32),
            ],
            faces: vec![face],
            smooth: false,
        };
        let part = FacePart {
            border: 6,
            nodes: vec![0, 2, 4, 6],
            inner: vec![[1.0, 1.0, 0.0]],
            normals: vec![[0.0, 0.0, 1.0]; 4],
            tris: vec![[0, 1, 3], [1, 2, 3], [2, 0, 3]],
            facts: DisplayFace {
                surface: FaceSurface::Plane {
                    origin: [0.0; 3],
                    normal: [0.0, 0.0, 1.0],
                },
                area: 4.5,
                centroid: [1.0, 1.0, 0.0],
                bbox_min: [0.0; 3],
                bbox_max: [3.0, 3.0, 0.0],
            },
        };
        let face = |k: u32| BodyFace {
            part: 0,
            anchor: [0.0, 0.0, 5.0 * f64::from(k)],
            border: vec![3 * k, 3 * k + 1, 3 * k + 2],
        };
        Body {
            parts: vec![([7; 32], Arc::new(part))],
            faces: vec![face(0), face(1)],
            edges: (0..6).map(|i| edge(i / 3, i as usize % 3)).collect(),
            drawn: vec![true, true, true, true, true, false],
        }
    }

    // Value: protects=a kept body gives the mesh it was kept with, and one that does not fit
    // together is made anew; fails_when=the reader trusts a number in it, or an entry is taken for
    // another key's; why_new=new format; seam=Body::mesh, encode, decode; no_claim=numbers that
    // are wrong and still fit (the entry's checksum covers those)
    #[test]
    fn a_kept_body_reads_back_and_a_broken_one_is_refused() {
        let mesh = body().mesh().expect("it fits");
        assert_eq!(mesh.positions.len(), 8);
        assert_eq!(mesh.positions[7], [1.0, 1.0, 5.0]);
        assert_eq!(mesh.positions[4], mesh.edges[3].points[0]);
        assert_eq!((mesh.tris[3], mesh.tri_face[3]), ([4, 5, 7], 1));
        assert_eq!(mesh.faces[1].centroid, [1.0, 1.0, 5.0]);
        assert_eq!(mesh.faces[1].bbox_max, [3.0, 3.0, 5.0]);
        assert!(mesh.edges[5].points.is_empty() && !mesh.edges[4].points.is_empty());

        let key = [3; 32];
        let bytes = encode(&key, &body()).expect("bytes");
        let back: Body = decode(&key, &bytes).expect("a body");
        assert_eq!(back, body());
        assert_eq!(decode::<Body>(&[4; 32], &bytes), None);
        for n in 0..bytes.len() {
            assert_eq!(decode::<Body>(&key, &bytes[..n]), None, "{n} bytes");
        }

        let broken = |change: &dyn Fn(&mut Body, &mut FacePart)| {
            let mut b = body();
            let (key, part) = b.parts.remove(0);
            let mut part = Arc::into_inner(part).expect("its only one");
            change(&mut b, &mut part);
            b.parts.push((key, Arc::new(part)));
            b.mesh()
        };
        assert_eq!(broken(&|_, _| {}), Some(mesh));
        type Change = dyn Fn(&mut Body, &mut FacePart);
        let changes: [(&str, &Change); 8] = [
            ("part", &|b, _| b.faces[1].part = 1),
            ("edge", &|b, _| b.faces[0].border[1] = 6),
            ("border", &|_, p| p.border = 5),
            ("inner point", &|_, p| p.nodes[3] = 7),
            ("normals", &|_, p| p.normals.truncate(3)),
            ("corner", &|_, p| p.tris[2] = [2, 0, 4]),
            ("face of an edge", &|b, _| b.edges[0].faces[0] = 2),
            ("lines drawn", &|b, _| b.drawn.truncate(5)),
        ];
        for (what, change) in changes {
            assert_eq!(broken(change), None, "{what}");
        }
    }

    // Value: protects=a body turned by quarters has whole numbers for its rotation, and any other
    // rotation is left as it is; fails_when=what is left of a cosine of 90 degrees stays (the boxes
    // are then measured and sent), or a small angle is taken away; why_new=new; seam=straightened;
    // no_claim=none
    #[test]
    fn quarter_turns_are_straight() {
        let quarter = std::f64::consts::FRAC_PI_2;
        let mut turn = Transform::IDENTITY;
        for (x, y, z) in [
            (1.0, 0.0, 0.0),
            (0.0, 1.0, 0.0),
            (0.0, 0.0, 1.0),
            (1.0, 0.0, 0.0),
        ] {
            let next = Transform::rotation(x, y, z, quarter).expect("a turn");
            turn = next.compose(&turn);
            assert!(!is_straight(&turn.rot) && is_straight(&straightened(turn.rot)));
            let p = [3.0, -5.0, 7.0];
            let straight = Transform {
                rot: straightened(turn.rot),
                ..turn
            };
            let (a, b) = (straight.apply(p), turn.apply(p));
            assert!((0..3).all(|k| (a[k] - b[k]).abs() < 1e-13), "{a:?} {b:?}");
        }
        for angle in [quarter / 2.0, 1e-9, quarter + 1e-9] {
            let t = Transform::rotation(0.0, 0.0, 1.0, angle).expect("a turn");
            assert_eq!(straightened(t.rot), t.rot, "{angle}");
        }
    }
}
