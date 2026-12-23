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
//! ## The keys
//!
//! - A MESH: the content of the shape in its own frame (the SHA-256 of its exact bytes, as the
//!   collision meshes' keys: `shared_meshes`, *The keys*) and the deflection. It is a function
//!   of these alone. Triangles, facts and edges are kept together, for the exact facts take as
//!   long as the triangles.
//! - The BOXES of the faces of a turned body: the mesh's key and the rotation. A box turned with
//!   its face is not the box of the turned face, so they are measured. Only a quarter turn takes
//!   boxes to boxes, and no translation needs new ones.

use std::collections::BTreeMap;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;

use datum_core::assembly::Transform;
use datum_core::geom::display::{DisplayMesh, PlacedMesh};
use datum_core::geom::{BBox, GeometryError, GeometryResult, Handle};
use serde::de::DeserializeOwned;
use serde::Serialize;
use sha2::{Digest, Sha256};

use crate::viewer;
use crate::OcctBackend;

/// Counters of one backend's display meshes, for tests and timing reports: each distinct mesh
/// counts once, however many bodies have it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct DisplayMeshStats {
    /// Read back from the persistent geometry cache.
    pub kept: u64,
    /// Made anew.
    pub made: u64,
}

type Key = [u8; 32];

const MESH_DOMAIN: &[u8] = b"datum display mesh 1\n";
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

/// Whether every index of `mesh` names something in it.
fn well_formed(mesh: &DisplayMesh) -> bool {
    let (vertices, faces) = (mesh.positions.len(), mesh.faces.len());
    mesh.normals.len() == vertices
        && mesh.tri_face.len() == mesh.tris.len()
        && (mesh.tris.iter().flatten()).all(|&v| (v as usize) < vertices)
        && (mesh.tri_face.iter()).all(|&f| (f as usize) < faces)
        && (mesh.edges.iter().flat_map(|e| &e.faces)).all(|&f| (f as usize) < faces)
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
        let mut jobs: Vec<(Option<Key>, f64)> = Vec::new();
        let mut job_handles: Vec<usize> = Vec::new();
        let job_of: Vec<GeometryResult<usize>> = (handles.iter().zip(wanted))
            .map(|(&h, want)| {
                let (key, deflection) = want.clone()?;
                let mut add = || {
                    jobs.push((key, deflection));
                    job_handles.push(h);
                    jobs.len() - 1
                };
                Ok(match key {
                    Some(key) => *by_key.entry(key).or_insert_with(add),
                    None => add(),
                })
            })
            .collect();
        let cache = &self.geom_cache;
        let kept_count = AtomicU64::new(0);
        let done = viewer::side_by_side(&self.ctx, &job_handles, |ctx, i| {
            let (key, deflection) = jobs[i];
            let kept = key.and_then(|k| decode::<DisplayMesh>(&k, &cache.load_aux(&k)?));
            if let (Some(key), Some(mesh)) = (key, kept.filter(well_formed)) {
                kept_count.fetch_add(1, Ordering::Relaxed);
                return Ok((mesh, key, None));
            }
            let mesh = viewer::display_mesh(ctx, job_handles[i], deflection)?;
            if let Some(key) = key {
                let bytes = encode(&key, &mesh);
                return Ok((mesh, key, bytes));
            }
            // A shape that cannot be written has no content to go by, but its mesh has.
            let bytes = postcard::to_stdvec(&mesh)
                .map_err(|e| GeometryError::new(format!("the mesh cannot be named: {e}")))?;
            Ok((mesh, key_of(UNKEYED_DOMAIN, &[&bytes]), None))
        });
        let kept = kept_count.into_inner();
        self.display_mesh_stats.kept += kept;
        self.display_mesh_stats.made += jobs.len() as u64 - kept;
        let done: Vec<GeometryResult<Made>> = (done.into_iter())
            .map(|made| {
                let (mesh, key, bytes) = made?;
                fresh.extend(bytes.map(|b| (key, b)));
                Ok((Arc::new(mesh), key))
            })
            .collect();
        (job_of.into_iter()).map(|job| done[job?].clone()).collect()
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
