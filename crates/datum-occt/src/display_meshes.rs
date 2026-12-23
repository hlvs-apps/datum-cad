//! The viewer's meshes ([`GeometryBackend::display_meshes`]), kept between builds.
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
use std::sync::Arc;

use datum_core::assembly::Transform;
use datum_core::geom::display::{DisplayEdge, DisplayFace, DisplayMesh, PlacedMesh};
use datum_core::geom::{BBox, GeometryError, GeometryResult, Handle};
use serde::de::DeserializeOwned;
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};

use crate::geom_cache::GeomCache;
use crate::viewer::{self, Model};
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

/// A shape to mesh in its own frame.
#[derive(Clone, Copy)]
struct Job {
    handle: usize,
    /// `None` for a shape whose content cannot be told.
    key: Option<Key>,
    deflection: f64,
}

/// A body that was not kept.
struct NewBody {
    body: Body,
    mesh: DisplayMesh,
    key: Key,
    /// Its entry for the cache, if it can have one.
    entry: Option<Vec<u8>>,
}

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
            let mut facts = part.facts.clone();
            facts.move_by(&at);
            facts.bbox_min = at.apply(facts.bbox_min);
            facts.bbox_max = at.apply(facts.bbox_max);
            out.faces.push(facts);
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

/// Which faces the bodies made last have, the latest first: the first bytes of their keys.
type FaceIndex = Vec<(Key, Vec<FaceName>)>;
type FaceName = [u8; 8];

/// How many faces the index names at most (4 MB).
const INDEXED_FACES: usize = 500_000;

fn name_of(key: &Key) -> FaceName {
    std::array::from_fn(|i| key[i])
}

/// Where each axis goes and with which sign, when `rot` is made of quarter turns (up to what
/// rounding leaves of a cosine of 90 degrees).
fn quarter_turns(rot: &[[f64; 3]; 3]) -> Option<[(usize, f64); 3]> {
    const ROUNDING: f64 = 1e-15;
    let mut axes = [(0, 1.0); 3];
    for (row, axis) in rot.iter().zip(&mut axes) {
        let along = (0..3).find(|&c| (row[c].abs() - 1.0).abs() <= ROUNDING)?;
        if (0..3).any(|c| c != along && row[c].abs() > ROUNDING) {
            return None;
        }
        *axis = (along, row[along].signum());
    }
    Some(axes)
}

fn quarter_turned(b: &BBox, axes: &[(usize, f64); 3]) -> BBox {
    let side = |k: usize, low: bool| {
        let (from, sign) = axes[k];
        if low == (sign > 0.0) {
            sign * b.min[from]
        } else {
            sign * b.max[from]
        }
    };
    BBox {
        min: std::array::from_fn(|k| side(k, true)),
        max: std::array::from_fn(|k| side(k, false)),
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

    /// [`GeometryBackend::display_meshes`](datum_core::geom::GeometryBackend::display_meshes).
    pub(crate) fn kept_display_meshes(
        &mut self,
        bodies: &[Handle],
        deflection: &dyn Fn(f64) -> f64,
    ) -> Vec<GeometryResult<PlacedMesh>> {
        let own: Vec<(Handle, Transform)> = bodies.iter().map(|&h| self.own_frame(h)).collect();
        // Every shape once, in the order of the bodies.
        let mut nth: BTreeMap<Handle, usize> = BTreeMap::new();
        let mut shapes: Vec<Handle> = Vec::new();
        for (shape, _) in &own {
            nth.entry(*shape).or_insert_with(|| {
                shapes.push(*shape);
                shapes.len() - 1
            });
        }
        let handles: Vec<usize> = shapes.iter().map(|h| h.0).collect();
        let threads = std::thread::available_parallelism().map_or(1, |n| n.get());
        let contents = self.mesh_keys(&shapes, false, threads);
        let frames = viewer::side_by_side(&self.ctx, &handles, |ctx, i| {
            viewer::own_frame(ctx, handles[i])
        });

        let mut fresh = Fresh::new();
        let wanted: Vec<GeometryResult<(Option<Key>, f64)>> = (frames.iter().zip(&contents))
            .map(|(frame, content)| {
                let (_, diagonal) = frame.as_ref().map_err(Clone::clone)?;
                let deflection = deflection(*diagonal);
                let key = content.as_ref().map(|c| {
                    let bits = deflection.to_bits().to_le_bytes();
                    key_of(MESH_DOMAIN, &[&c.content, &bits])
                });
                Ok((key, deflection))
            })
            .collect();
        let made = self.made_meshes(&handles, &wanted, &mut fresh);
        let placed: Vec<GeometryResult<(usize, Transform)>> = (own.iter())
            .map(|(shape, at)| {
                let shape = nth[shape];
                let (pose, _) = frames[shape].as_ref().map_err(Clone::clone)?;
                Ok((shape, at.compose(pose)))
            })
            .collect();
        let turned = self.turned_boxes(&handles, &made, &placed, &mut fresh);
        self.geom_cache.store_aux_many(&fresh);

        (placed.into_iter().zip(turned))
            .map(|(placed, turned)| {
                let (shape, at) = placed?;
                let (mesh, key) = made[shape].clone()?;
                let mut boxes = match turned? {
                    Some(boxes) => Vec::clone(&boxes),
                    None => (mesh.faces.iter())
                        .map(|f| BBox {
                            min: f.bbox_min,
                            max: f.bbox_max,
                        })
                        .collect(),
                };
                for corner in boxes.iter_mut().flat_map(|b| [&mut b.min, &mut b.max]) {
                    *corner = std::array::from_fn(|k| corner[k] + at.trans[k]);
                }
                Ok(PlacedMesh {
                    mesh,
                    key,
                    at,
                    boxes,
                })
            })
            .collect()
    }

    /// The mesh of each of the shapes `handles` in its own frame, from the cache or made now;
    /// shapes with the same key are meshed once. What is made is added to `fresh`.
    fn made_meshes(
        &mut self,
        handles: &[usize],
        wanted: &[GeometryResult<(Option<Key>, f64)>],
        fresh: &mut Fresh,
    ) -> Vec<GeometryResult<Made>> {
        // The jobs, and which one gives each shape its mesh.
        let mut by_key: BTreeMap<Key, usize> = BTreeMap::new();
        let mut jobs: Vec<Job> = Vec::new();
        let job_of: Vec<GeometryResult<usize>> = (handles.iter().zip(wanted))
            .map(|(&handle, want)| {
                let (key, deflection) = want.clone()?;
                let mut add = || {
                    jobs.push(Job {
                        handle,
                        key,
                        deflection,
                    });
                    jobs.len() - 1
                };
                Ok(match key {
                    Some(key) => *by_key.entry(key).or_insert_with(add),
                    None => add(),
                })
            })
            .collect();
        let cache = &self.geom_cache;
        let kept = viewer::on_all_cores(&vec![0; jobs.len()], |i| {
            Ok(jobs[i].key.and_then(|key| {
                let body = kept_body(cache, &key)?;
                let mesh = body.mesh()?;
                Some((body, mesh))
            }))
        });
        let mut done: Vec<Option<GeometryResult<Made>>> = Vec::with_capacity(jobs.len());
        let mut known: BTreeMap<Key, Arc<FacePart>> = BTreeMap::new();
        let mut index: FaceIndex = Vec::new();
        let mut missing: Vec<Job> = Vec::new();
        for (job, kept) in jobs.iter().zip(kept) {
            let (Some(key), Ok(Some((body, mesh)))) = (job.key, kept) else {
                missing.push(*job);
                done.push(None);
                continue;
            };
            index.push((key, body.parts.iter().map(|(k, _)| name_of(k)).collect()));
            known.extend(body.parts);
            done.push(Some(Ok((Arc::new(mesh), key))));
        }
        self.display_mesh_stats.kept += (jobs.len() - missing.len()) as u64;
        self.display_mesh_stats.made += missing.len() as u64;
        if !missing.is_empty() {
            let mut bodies = self.make_bodies(&missing, known).into_iter();
            let mut made: FaceIndex = Vec::new();
            for slot in done.iter_mut().filter(|d| d.is_none()) {
                let body = bodies.next().unwrap_or_else(|| {
                    Err(GeometryError::new("display_mesh: a body was left out"))
                });
                *slot = Some(body.map(|new| {
                    if let Some(entry) = new.entry {
                        let names = new.body.parts.iter().map(|(k, _)| name_of(k));
                        made.push((new.key, names.collect()));
                        fresh.push((new.key, entry));
                    }
                    (Arc::new(new.mesh), new.key)
                }));
            }
            made.extend(index);
            fresh.extend(self.grown_index(made));
        }
        (job_of.into_iter())
            .map(|job| match &done[job?] {
                Some(made) => made.clone(),
                None => Err(GeometryError::new("display_mesh: a body was left out")),
            })
            .collect()
    }

    /// The bodies of `jobs`, made of the faces that are `known`, those found in the cache and new
    /// ones.
    fn make_bodies(
        &mut self,
        jobs: &[Job],
        mut known: BTreeMap<Key, Arc<FacePart>>,
    ) -> Vec<GeometryResult<NewBody>> {
        let handles: Vec<usize> = jobs.iter().map(|j| j.handle).collect();
        let models: Vec<GeometryResult<(Model, Vec<Key>)>> =
            viewer::side_by_side(&self.ctx, &handles, |ctx, i| {
                let model = Model::new(ctx, handles[i], jobs[i].deflection)?;
                let keys = model.face_keys()?;
                Ok((model, keys))
            });
        self.find_faces(&models, &mut known);
        // Every face that is not known yet, once.
        let mut todo: BTreeMap<Key, (&Model, u32)> = BTreeMap::new();
        for (model, keys) in models.iter().flatten() {
            for (k, key) in (0u32..).zip(keys) {
                if !known.contains_key(key) {
                    todo.entry(*key).or_insert((model, k));
                }
            }
        }
        let todo: Vec<(Key, (&Model, u32))> = todo.into_iter().collect();
        let made = viewer::on_all_cores(&vec![0; todo.len()], |t| {
            let (_, (model, k)) = todo[t];
            model.part(k)
        });
        self.display_mesh_stats.faces_made += todo.len() as u64;
        let mut failed: BTreeMap<Key, GeometryError> = BTreeMap::new();
        for ((key, _), part) in todo.into_iter().zip(made) {
            match part {
                Ok(part) => drop(known.insert(key, Arc::new(part))),
                Err(e) => drop(failed.insert(key, e)),
            }
        }
        viewer::on_all_cores(&vec![0; jobs.len()], |i| {
            let (model, keys) = models[i].as_ref().map_err(Clone::clone)?;
            let parts = (keys.iter())
                .map(|key| match (known.get(key), failed.get(key)) {
                    (Some(part), _) => Ok((*key, Arc::clone(part))),
                    (None, Some(e)) => Err(e.clone()),
                    (None, None) => Err(GeometryError::new("display_mesh: a face was left out")),
                })
                .collect::<GeometryResult<Vec<_>>>()?;
            let body = model.body(&parts)?;
            let mesh = body.mesh().ok_or_else(|| {
                GeometryError::new("display_mesh: the faces and edges do not fit together")
            })?;
            let (key, entry) = match jobs[i].key {
                Some(key) => (key, encode(&key, &body)),
                // A shape that cannot be written has no content to go by, but its mesh has.
                None => {
                    let bytes = postcard::to_stdvec(&mesh)
                        .map_err(|e| GeometryError::new(format!("display_mesh: {e}")))?;
                    (key_of(UNKEYED_DOMAIN, &[&bytes]), None)
                }
            };
            Ok(NewBody {
                body,
                mesh,
                key,
                entry,
            })
        })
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

    /// For each body (`placed`: its shape among `handles`, and where it stands) the boxes of its
    /// faces turned as the body is, in face order; `None` when it is not turned.
    fn turned_boxes(
        &self,
        handles: &[usize],
        made: &[GeometryResult<Made>],
        placed: &[GeometryResult<(usize, Transform)>],
        fresh: &mut Fresh,
    ) -> Vec<GeometryResult<Option<Arc<Vec<BBox>>>>> {
        let mut by_key: BTreeMap<Key, usize> = BTreeMap::new();
        let mut jobs: Vec<(Key, usize, [[f64; 3]; 3])> = Vec::new();
        let job_of: Vec<Option<usize>> = (placed.iter())
            .map(|placed| {
                let (shape, at) = placed.as_ref().ok()?;
                let (_, mesh_key) = made[*shape].as_ref().ok()?;
                if at.rot == Transform::IDENTITY.rot {
                    return None;
                }
                let rot: Vec<u8> = (at.rot.iter().flatten())
                    .flat_map(|v| v.to_bits().to_le_bytes())
                    .collect();
                let key = key_of(BOXES_DOMAIN, &[mesh_key, &rot]);
                Some(*by_key.entry(key).or_insert_with(|| {
                    jobs.push((key, *shape, at.rot));
                    jobs.len() - 1
                }))
            })
            .collect();
        let job_handles: Vec<usize> = jobs.iter().map(|(_, shape, _)| handles[*shape]).collect();
        let cache = &self.geom_cache;
        let done = viewer::side_by_side(&self.ctx, &job_handles, |ctx, i| {
            let (key, shape, rot) = &jobs[i];
            let (mesh, _) = made[*shape].as_ref().map_err(Clone::clone)?;
            if let Some(axes) = quarter_turns(rot) {
                let turned = mesh.faces.iter().map(|f| {
                    let own = BBox {
                        min: f.bbox_min,
                        max: f.bbox_max,
                    };
                    quarter_turned(&own, &axes)
                });
                return Ok((turned.collect::<Vec<BBox>>(), None));
            }
            let kept = (cache.load_aux(key)).and_then(|bytes| decode::<Vec<BBox>>(key, &bytes));
            if let Some(boxes) = kept.filter(|b| b.len() == mesh.faces.len()) {
                return Ok((boxes, None));
            }
            let boxes = viewer::turned_face_boxes(ctx, job_handles[i], rot)?;
            let bytes = encode(key, &boxes);
            Ok((boxes, bytes))
        });
        let done: Vec<GeometryResult<Arc<Vec<BBox>>>> = (done.into_iter().zip(&jobs))
            .map(|(boxes, (key, ..))| {
                let (boxes, bytes) = boxes?;
                fresh.extend(bytes.map(|b| (*key, b)));
                Ok(Arc::new(boxes))
            })
            .collect();
        (job_of.into_iter())
            .map(|job| job.map(|job| done[job].clone()).transpose())
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use datum_core::geom::display::{EdgeCurve, FaceSurface};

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

    // Value: protects=a box under a quarter turn is the box of the turned face; fails_when=an axis
    // or a sign is swapped, or a turn that is none of these is taken for one; why_new=new;
    // seam=quarter_turns; no_claim=other rotations (measured, tests/viewer.rs)
    #[test]
    fn quarter_turns_take_boxes_to_boxes() {
        let b = BBox {
            min: [1.0, -2.0, 3.0],
            max: [4.0, 5.0, 9.0],
        };
        let quarter = std::f64::consts::FRAC_PI_2;
        let mut turn = Transform::IDENTITY;
        for (x, y, z) in [
            (1.0, 0.0, 0.0),
            (0.0, 1.0, 0.0),
            (0.0, 0.0, 1.0),
            (1.0, 0.0, 0.0),
        ] {
            turn = Transform::rotation(x, y, z, quarter)
                .expect("a turn")
                .compose(&turn);
            let axes = quarter_turns(&turn.rot).expect("quarter turns");
            let got = quarter_turned(&b, &axes);
            let (p, q) = (turn.apply(b.min), turn.apply(b.max));
            for k in 0..3 {
                assert!((got.min[k] - p[k].min(q[k])).abs() < 1e-12, "{got:?}");
                assert!((got.max[k] - p[k].max(q[k])).abs() < 1e-12, "{got:?}");
            }
        }
        for angle in [quarter / 2.0, 1e-9, quarter + 1e-9] {
            let t = Transform::rotation(0.0, 0.0, 1.0, angle).expect("a turn");
            assert_eq!(quarter_turns(&t.rot), None, "{angle}");
        }
    }
}
