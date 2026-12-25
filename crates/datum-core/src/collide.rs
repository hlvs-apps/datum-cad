//! MESH COLLISION for the assembly sweeps — the insertion-order search, its maneuvers, a
//! keyed joint's turn and the motion check measure each sample against triangle meshes
//! instead of an exact kernel boolean. The joint proofs ([`crate::joint`]) take certificates
//! from the same meshes: [`proves_overlap`], [`clear_of_region`] and [`starts_outside`].
//!
//! ## Why
//!
//! A sweep sample used to be a kernel boolean (`common_volume`, plus a `separation` and a
//! deep copy of the moving part): tenths of a second for a threaded part against a big
//! frame, and the insertion search of a machine needs hundreds of thousands of samples.
//! Here every part is triangulated ONCE ([`crate::geom::GeometryBackend::collision_mesh`])
//! and each sample is a query on two bounding-volume hierarchies — microseconds.
//!
//! ## The judge and its tolerance
//!
//! Every mesh lies within its measured DEVIATION of the real surface (the backend meshes
//! at [`MESH_DEFLECTION_MM`] and measures the result, a mesh off by more than
//! [`MAX_MESH_DEVIATION_MM`] once more at a quarter of it; one still off is not used at all
//! — the sample goes to the kernel). A flat
//! face meshes exactly. So the mesh and the real geometry can only disagree for two
//! surfaces within about twice the deviation of each other — a fit no printed part
//! achieves (the process clearances are tenths of a millimetre). Each sample is judged:
//!
//! - [`Verdict::Apart`] — the meshes are farther apart than both deviations together and
//!   neither lies inside the other: no common volume. The distance reported is the REAL
//!   solids' lower bound, the meshes' gap minus both deviations; it also proves every pose
//!   within it apart (a rigid motion moving no point farther than the distance cannot
//!   close the gap). Meshes closer than their deviations prove nothing (two nearly tangent
//!   cylinders: disjoint inscribed meshes, overlapping real surfaces) — [`Verdict::Unsure`].
//! - [`Verdict::Touch`] — the surfaces meet or cross, the region the meshes' overlap is
//!   confined to is bounded — flooded from the crossing triangles AND from the degenerate
//!   contacts (faces flush the other way, edges ending on faces: two solids can overlap with
//!   no triangle pair crossing properly) whose triangles may enter the other solid — and the
//!   PROVEN bound of the REAL solids' overlap is within the
//!   allowance: that region grown by the deviations plus the deviation band of every
//!   triangle within both deviations of the other mesh (exact meshes — flat parts — add
//!   nothing; two near-coincident bodies cross only within the contact band too, yet
//!   overlap almost wholly). A component lying wholly within the band of the other surface
//!   (a part nested in another with a gap of a few hundredths) cannot be told inside from
//!   outside: [`Verdict::Unsure`].
//! - [`Verdict::Collide`] — PROVEN overlap above the allowance: disjoint balls, each
//!   inside both meshes by more than their deviation, whose volume exceeds the allowance
//!   (or a whole closed component inside the other body).
//! - When neither is proven, the overlap VOLUME of the meshes is estimated (parallel rays
//!   through the region the overlap is confined to, each adding its length inside both):
//!   at least twice the allowance is a [`Verdict::Collide`] (a wide, thin overlap — a
//!   thread sitting in its proxy, a grazing scrape — is failed without the kernel). An
//!   estimate is no bound: it never passes a pose.
//! - [`Verdict::Unsure`] — none of these: the caller decides that sample with the exact
//!   kernel boolean, as before.
//!
//! ## Face bands
//!
//! A pose the mesh-wide band leaves undecided may still be a contact on the planar faces'
//! own PROVEN bands ([`FaceBand`], [`fine_touch`]): two flat faces resting flush on each
//! other differ from their meshes only by the thin slabs of those bands. Asked only where the
//! verdict would be [`Verdict::Unsure`], so every other verdict stands as before — and a
//! contact only where the REAL bodies provably touch too ([`real_contact`]): the kernel would
//! have read that pose as a contact as well, never as apart.
//!
//! ## Determinism
//!
//! Pure `f64` arithmetic in fixed orders; `Vec`s and `BTreeSet`s, never a hash map. The
//! same meshes and poses give the same verdict.

use std::collections::{BTreeSet, VecDeque};
use std::sync::Arc;

use crate::assembly::Transform;
use crate::geom::BBox;

/// The linear deflection (mm) the backend meshes a part at for collision queries.
pub const MESH_DEFLECTION_MM: f64 = 0.005;

/// A collision mesh whose MEASURED deviation from the real surface exceeds this (mm) is
/// not used; the queries fall back to the exact kernel.
pub const MAX_MESH_DEVIATION_MM: f64 = 0.0125;

/// How deep (mm) one surface may reach into the other and still count as a CONTACT
/// ([`Verdict::Touch`]) — twice the largest allowed mesh deviation: below any printable
/// clearance.
pub const CONTACT_TOLERANCE_MM: f64 = 2.0 * MAX_MESH_DEVIATION_MM;

/// The environment variable that switches the mesh collision off (`off` / `0` / `false`
/// / `no`, case-insensitive): every sweep sample is then measured with the exact kernel
/// boolean, as before. Read by [`enabled`].
pub const MESH_ENV: &str = "DATUM_MESH_COLLISION";

/// Whether the mesh collision is on ([`MESH_ENV`]; default on).
pub fn enabled() -> bool {
    enabled_from(std::env::var(MESH_ENV).ok().as_deref())
}

/// [`enabled`] for an explicit [`MESH_ENV`] value (`None` = unset).
pub fn enabled_from(value: Option<&str>) -> bool {
    !value.is_some_and(|v| {
        matches!(
            v.trim().to_ascii_lowercase().as_str(),
            "off" | "0" | "false" | "no"
        )
    })
}

/// Profiling counters (`DATUM_ASSEMBLY_PROFILE=1` prints them): judged poses by verdict.
/// Counters only — never read by a decision, so they cannot change a result.
pub mod stats {
    use std::sync::atomic::{AtomicU64, Ordering};
    pub static APART: AtomicU64 = AtomicU64::new(0);
    pub static TOUCH: AtomicU64 = AtomicU64::new(0);
    pub static COLLIDE: AtomicU64 = AtomicU64::new(0);
    pub static UNSURE: AtomicU64 = AtomicU64::new(0);
    pub static KERNEL: AtomicU64 = AtomicU64::new(0);
    pub static DEEP: AtomicU64 = AtomicU64::new(0);
    pub static ESTIMATED: AtomicU64 = AtomicU64::new(0);
    pub static MESHED: AtomicU64 = AtomicU64::new(0);
    pub static TRIANGLES: AtomicU64 = AtomicU64::new(0);
    pub static MESH_MICROS: AtomicU64 = AtomicU64::new(0);
    /// Meshes a backend took from the process-wide share instead of building them.
    pub static SHARED: AtomicU64 = AtomicU64::new(0);
    /// Time spent computing the share's content keys.
    pub static KEY_MICROS: AtomicU64 = AtomicU64::new(0);
    /// Shapes settled as refused from a record of an earlier run instead of being meshed.
    pub static REMEMBERED: AtomicU64 = AtomicU64::new(0);

    /// One line: the verdict counts and the meshing work so far.
    pub fn summary() -> String {
        let g = |a: &AtomicU64| a.load(Ordering::Relaxed);
        format!(
            "mesh judge: {} apart, {} touch, {} deep, {} collide, {} unsure, {} by volume estimate; {} kernel sweeps; {} meshes, {} triangles, {:.1} s meshing; {} shared, {} refusals remembered, {:.1} s keys",
            g(&APART),
            g(&TOUCH),
            g(&DEEP),
            g(&COLLIDE),
            g(&UNSURE),
            g(&ESTIMATED),
            g(&KERNEL),
            g(&MESHED),
            g(&TRIANGLES),
            g(&MESH_MICROS) as f64 * 1e-6,
            g(&SHARED),
            g(&REMEMBERED),
            g(&KEY_MICROS) as f64 * 1e-6
        )
    }

    pub(crate) fn bump(a: &AtomicU64) {
        a.fetch_add(1, Ordering::Relaxed);
    }
}

/// `DATUM_MESH_DEBUG=1`: why a pose was left to the kernel ([`Verdict::Unsure`]), the
/// first few hundred times, on stderr.
fn unsure_note(why: impl FnOnce() -> String) {
    use std::sync::atomic::{AtomicU64, Ordering};
    static N: AtomicU64 = AtomicU64::new(0);
    if std::env::var("DATUM_MESH_DEBUG").is_ok_and(|v| v == "1")
        && N.fetch_add(1, Ordering::Relaxed) < 300
    {
        eprintln!("[mesh-unsure] {}", why());
    }
}

/// Coordinates closer than this (mm) are one vertex when the per-face meshes are welded.
const WELD_MM: f64 = 1.0e-6;
/// Signed plane distances within this (mm) count as ON the plane (coplanar contact).
const PLANE_EPS: f64 = 1.0e-6;
/// At most this many crossing triangle pairs are collected per sample.
const MAX_CROSSINGS: usize = 4096;
/// At most this many vertices are visited by one penetration flood.
const MAX_FLOOD: usize = 20_000;
/// At most this many ball probes certify one collision.
const MAX_PROBES: usize = 512;

type V = [f64; 3];

#[inline]
fn sub(a: V, b: V) -> V {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
#[inline]
fn add(a: V, b: V) -> V {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
#[inline]
fn scale(a: V, s: f64) -> V {
    [a[0] * s, a[1] * s, a[2] * s]
}
#[inline]
fn dot(a: V, b: V) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
#[inline]
fn cross(a: V, b: V) -> V {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
#[inline]
fn norm2(a: V) -> f64 {
    dot(a, a)
}
#[inline]
fn unit(a: V) -> Option<V> {
    let n = norm2(a).sqrt();
    (n.is_finite() && n > 1e-300).then(|| scale(a, 1.0 / n))
}

/// An axis-aligned box.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Aabb {
    min: V,
    max: V,
}

impl Aabb {
    const EMPTY: Aabb = Aabb {
        min: [f64::INFINITY; 3],
        max: [f64::NEG_INFINITY; 3],
    };

    fn grow(&mut self, p: V) {
        for k in 0..3 {
            self.min[k] = self.min[k].min(p[k]);
            self.max[k] = self.max[k].max(p[k]);
        }
    }

    fn union(&self, o: &Aabb) -> Aabb {
        Aabb {
            min: std::array::from_fn(|k| self.min[k].min(o.min[k])),
            max: std::array::from_fn(|k| self.max[k].max(o.max[k])),
        }
    }

    /// The squared distance between two boxes (0 when they overlap).
    fn dist2(&self, o: &Aabb) -> f64 {
        let mut s = 0.0;
        for k in 0..3 {
            let g = (o.min[k] - self.max[k])
                .max(self.min[k] - o.max[k])
                .max(0.0);
            s += g * g;
        }
        s
    }

    /// The squared distance from a point to the box.
    fn point_dist2(&self, p: V) -> f64 {
        let mut s = 0.0;
        for k in 0..3 {
            let g = (self.min[k] - p[k]).max(p[k] - self.max[k]).max(0.0);
            s += g * g;
        }
        s
    }

    /// The box enclosing this box moved by `t` (exact for a translation).
    fn moved(&self, t: &Transform) -> Aabb {
        let c: V = std::array::from_fn(|k| 0.5 * (self.min[k] + self.max[k]));
        let h: V = std::array::from_fn(|k| 0.5 * (self.max[k] - self.min[k]));
        let c2 = t.apply(c);
        let h2: V = std::array::from_fn(|r| (0..3).map(|k| t.rot[r][k].abs() * h[k]).sum());
        Aabb {
            min: std::array::from_fn(|k| c2[k] - h2[k]),
            max: std::array::from_fn(|k| c2[k] + h2[k]),
        }
    }

    fn surface(&self) -> f64 {
        let d: V = std::array::from_fn(|k| (self.max[k] - self.min[k]).max(0.0));
        d[0] * d[1] + d[1] * d[2] + d[2] * d[0]
    }

    /// Whether the ray `o + t d` (t in `[0, tmax]`) meets the box (`inv` = `1 / d`).
    fn ray_hits(&self, o: V, inv: V, tmax: f64) -> bool {
        let mut t0 = 0.0_f64;
        let mut t1 = tmax;
        for k in 0..3 {
            let a = (self.min[k] - o[k]) * inv[k];
            let b = (self.max[k] - o[k]) * inv[k];
            let (lo, hi) = if a <= b { (a, b) } else { (b, a) };
            // NaN (0 * inf: the ray lies in a slab plane) keeps the slab open.
            if lo.is_finite() || lo == f64::INFINITY {
                t0 = t0.max(lo);
            }
            if hi.is_finite() || hi == f64::NEG_INFINITY {
                t1 = t1.min(hi);
            }
            if t0 > t1 {
                return false;
            }
        }
        true
    }
}

/// A bounding-volume hierarchy node: a leaf (`count > 0`) holds `count` triangles from
/// `start` in [`Bvh::idx`]; an inner node's children are `start` and `start + 1`.
#[derive(Clone, Copy, Debug)]
struct Node {
    bb: Aabb,
    start: u32,
    count: u32,
}

/// A median-split bounding-volume hierarchy over a mesh's triangles.
#[derive(Clone, Debug, Default)]
struct Bvh {
    nodes: Vec<Node>,
    idx: Vec<u32>,
}

const LEAF: usize = 4;

impl Bvh {
    fn of(triangles: impl Iterator<Item = [V; 3]>) -> Bvh {
        let boxes = triangles.map(|t| {
            let mut bb = Aabb::EMPTY;
            t.into_iter().for_each(|p| bb.grow(p));
            bb
        });
        let boxes: Vec<Aabb> = boxes.collect();
        let cent = boxes
            .iter()
            .map(|b| std::array::from_fn(|k| 0.5 * (b.min[k] + b.max[k])));
        let cent: Vec<V> = cent.collect();
        Bvh::build(&boxes, &cent)
    }

    fn build(boxes: &[Aabb], cent: &[V]) -> Bvh {
        let n = boxes.len();
        let mut idx: Vec<u32> = (0..n as u32).collect();
        let mut nodes = vec![Node {
            bb: Aabb::EMPTY,
            start: 0,
            count: 0,
        }];
        // (node, range start, range end)
        let mut stack = vec![(0usize, 0usize, n)];
        while let Some((ni, s, e)) = stack.pop() {
            let mut bb = Aabb::EMPTY;
            let mut cb = Aabb::EMPTY;
            for &t in &idx[s..e] {
                bb = bb.union(&boxes[t as usize]);
                cb.grow(cent[t as usize]);
            }
            nodes[ni].bb = bb;
            if e - s <= LEAF {
                nodes[ni].start = s as u32;
                nodes[ni].count = (e - s) as u32;
                continue;
            }
            let ext: V = std::array::from_fn(|k| cb.max[k] - cb.min[k]);
            let axis = if ext[0] >= ext[1] && ext[0] >= ext[2] {
                0
            } else if ext[1] >= ext[2] {
                1
            } else {
                2
            };
            let mid = s + (e - s) / 2;
            idx[s..e].select_nth_unstable_by(mid - s, |&x, &y| {
                cent[x as usize][axis]
                    .total_cmp(&cent[y as usize][axis])
                    .then(x.cmp(&y))
            });
            let left = nodes.len();
            nodes.push(Node {
                bb: Aabb::EMPTY,
                start: 0,
                count: 0,
            });
            nodes.push(Node {
                bb: Aabb::EMPTY,
                start: 0,
                count: 0,
            });
            nodes[ni].start = left as u32;
            nodes[ni].count = 0;
            stack.push((left, s, mid));
            stack.push((left + 1, mid, e));
        }
        Bvh { nodes, idx }
    }
}

/// Triangles in a tree of their boxes, for a search that can say of a box how near what it looks for may be
/// in there.
pub(crate) struct BoxTree(Bvh);

impl BoxTree {
    pub(crate) fn of(triangles: &[[V; 3]]) -> BoxTree {
        BoxTree(match triangles.is_empty() {
            true => Bvh::default(),
            false => Bvh::of(triangles.iter().copied()),
        })
    }

    /// Calls `each` with the number of every triangle in a box whose `key` (of its lowest and its highest
    /// corner) is not over `most`, which `each` may lower on the way; the box with the lower key first. How many
    /// boxes and triangles it looked at.
    pub(crate) fn search(
        &self,
        key: impl Fn(V, V) -> f64,
        most: &std::cell::Cell<f64>,
        mut each: impl FnMut(u32),
    ) -> usize {
        let of = |k: u32| {
            let node = self.0.nodes.get(k as usize)?;
            Some((key(node.bb.min, node.bb.max), node))
        };
        let mut looked = 0;
        let mut stack: Vec<(f64, &Node)> = of(0).into_iter().collect();
        while let Some((key, node)) = stack.pop() {
            looked += 1;
            if key > most.get() {
                continue;
            }
            let own = node.start as usize..(node.start + node.count) as usize;
            if node.count > 0 {
                looked += own.len();
                self.0.idx[own].iter().for_each(|&t| each(t));
                continue;
            }
            let mut both = [of(node.start), of(node.start + 1)];
            if let [Some(a), Some(b)] = both {
                if a.0 < b.0 {
                    both.swap(0, 1);
                }
            }
            stack.extend(both.into_iter().flatten().filter(|c| c.0 <= most.get()));
        }
        looked
    }
}

/// One connected surface component of a mesh (a solid's outer shell, a void, a separate
/// solid of a compound).
#[derive(Clone, Debug)]
struct Component {
    /// A few vertices spread over it (its extreme vertices along the axes).
    reps: Vec<u32>,
    /// Its enclosed volume (negative for an inward-facing shell: a void).
    volume: f64,
    /// Its area.
    area: f64,
    bb: Aabb,
}

/// The PROVEN band of one PLANAR face of a part around its triangles (the kernel's
/// `planar_face_bound`, split by direction): the face's real surface and its triangles lie
/// within `normal` mm of one plane (the farthest B-spline pole, or `0` for a true plane, plus
/// the farthest mesh node), the real face's boundary lies within `inplane` mm (in that plane)
/// of the triangles' boundary (the edge polygons against their edges), and the face's
/// geometry is exact up to its B-rep tolerance `tol` (the largest of its face, edge and vertex
/// tolerances) — which blurs only its boundary (its edges and vertices), never the plane.
///
/// What it bounds ([`CollisionMesh::with_bands`], [`fine_overlap_bound`]): the real surface
/// and the mesh are joined by a straight-line HOMOTOPY, face by face — each point of a planar
/// face's triangles moved ALONG THE PLANE'S NORMAL onto the real face (both lie over the same
/// region of the plane, as `planar_face_bound` measures them — its mesh-wide figure rests on
/// the same), only a triangle along the face's boundary also moved IN the plane, by a cone
/// from its far vertex onto the real edge (both faces of an edge move it the same way, so the
/// pieces glue). The set it sweeps holds every point where the real solid and the mesh solid
/// differ (a point it never meets keeps its winding number). For a triangle of a planar face
/// that set lies within `normal` of the plane and within `inplane` (in the plane) of the
/// triangle, plus the `tol` tube round its edges, so its VOLUME is at most
/// `2·normal·(A + inplane·P + π·inplane²) + π·tol²·P + 4/3·π·tol³` (area `A`, perimeter `P`):
/// a flat face's in-plane offset sweeps no volume. A triangle of any other face takes the
/// mesh-wide [`CollisionMesh::deviation`] all round (its Steiner volume), as every triangle
/// did before. Every point of a planar face's triangle moves by at most `normal + inplane +
/// tol` ([`CollisionMesh::reach`]) on its way to the real face.
///
/// The band is measured on the kernel's nodes; the mesh's welding ([`WELD_MM`]) then snaps a
/// node to the first node of its weld cell, up to `√3·WELD_MM` away. That displacement — the
/// largest of the face's own nodes, as welded — is added to `normal` and to `inplane` when the
/// mesh is built ([`CollisionMesh::with_bands`]): the welded triangles lie within it of the
/// kernel's (a straight-line homotopy between the two moves no point farther).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FaceBand {
    pub normal: f64,
    pub inplane: f64,
    pub tol: f64,
}

/// A triangle without a [`FaceBand`]: the mesh-wide deviation bounds it.
const NO_BAND: u32 = u32::MAX;

/// A part's collision mesh: welded vertices, outward-wound triangles, a BVH and the
/// measured deviation from the real surface. In the part's own frame (a
/// [`MeshInstance`] places it).
#[derive(Clone, Debug)]
pub struct CollisionMesh {
    verts: Vec<V>,
    tris: Vec<[u32; 3]>,
    normals: Vec<V>,
    vnormals: Vec<V>,
    bvh: Bvh,
    vt_off: Vec<u32>,
    vt: Vec<u32>,
    comps: Vec<Component>,
    tri_comp: Vec<u32>,
    /// The largest distance (mm) between the mesh and the real surface, as measured.
    pub deviation: f64,
    bb: Aabb,
    /// Each triangle's [`FaceBand`] (an index into `bands`), or [`NO_BAND`].
    tri_band: Vec<u32>,
    bands: Vec<FaceBand>,
    /// The largest [`Self::reach`] of any triangle.
    max_reach: f64,
}

/// A mesh at a pose: `pose` maps the mesh's frame to the world.
#[derive(Clone, Debug)]
pub struct MeshInstance {
    pub mesh: Arc<CollisionMesh>,
    pub pose: Transform,
}

impl MeshInstance {
    /// The same mesh moved by `t` (applied after the current pose).
    pub fn moved(&self, t: &Transform) -> MeshInstance {
        MeshInstance {
            mesh: self.mesh.clone(),
            pose: t.compose(&self.pose),
        }
    }

    /// The triangles at the mesh's pose, carried on by `to`.
    pub(crate) fn triangles(&self, to: &Transform) -> Vec<[V; 3]> {
        let at = to.compose(&self.pose);
        (0..self.mesh.tris.len() as u32)
            .map(|t| self.mesh.tri(t).map(|p| at.apply(p)))
            .collect()
    }

    /// The world box of the mesh at its pose (conservative for a rotation).
    pub fn world_box(&self) -> BBox {
        let b = self.mesh.bb.moved(&self.pose);
        BBox {
            min: b.min,
            max: b.max,
        }
    }
}

/// The collision mesh of a part's SOLIDS alone, for a part that also holds NON-SOLID
/// geometry (free shells — open or closed —, loose faces, free edges or vertices), which
/// therefore has no collision mesh of its own
/// ([`crate::geom::GeometryBackend::solids_collision_mesh`]). The mesh says nothing of that
/// geometry; it lies inside `loose`, a PROVEN box (every atom of it boxed by its geometry and
/// grown by its tolerance), so the mesh stands for the whole part only in a region provably
/// apart from `loose` — where a boolean of the part with that region keeps pieces of its
/// solids alone (the motion check's clip of a still body).
#[derive(Clone, Debug)]
pub struct SolidsMesh {
    pub mesh: MeshInstance,
    /// World box enclosing all of the part's non-solid geometry.
    pub loose: BBox,
}

impl CollisionMesh {
    /// Build a collision mesh from raw per-face triangles (`positions`, `tris` wound
    /// counter-clockwise seen from outside) and the measured `deviation` (mm). Coincident
    /// vertices are welded, degenerate triangles dropped. `None` for an empty mesh,
    /// non-finite input or an OPEN surface (an edge not crossed as often one way as the
    /// other: no inside to judge — the kernel measures such a part).
    pub fn new(positions: &[V], tris: &[[u32; 3]], deviation: f64) -> Option<CollisionMesh> {
        Self::with_bands(positions, tris, deviation, &[], &[])
    }

    /// [`Self::new`], with the PROVEN [`FaceBand`] of each planar face: `bands[f]` is face
    /// `f`'s (`None`: the mesh-wide deviation bounds it) and `tri_face[k]` input triangle `k`'s
    /// face. A band that is no measurement (negative or not finite) and a face index out of
    /// range give their triangles the mesh-wide deviation; `tri_face` not one per triangle
    /// gives it every triangle. Each band grows by its face's weld displacement ([`FaceBand`]).
    /// The triangles, the welding, the `deviation`, the refusal of an open surface and every
    /// query but [`fine_overlap_bound`] and [`fine_touch`] are exactly [`Self::new`]'s.
    pub fn with_bands(
        positions: &[V],
        tris: &[[u32; 3]],
        deviation: f64,
        bands: &[Option<FaceBand>],
        tri_face: &[u32],
    ) -> Option<CollisionMesh> {
        if positions.is_empty()
            || tris.is_empty()
            || !deviation.is_finite()
            || positions.iter().any(|p| p.iter().any(|c| !c.is_finite()))
        {
            return None;
        }
        // Weld: sort by quantized coordinates, one id per distinct key.
        let key = |p: &V| -> [i64; 3] { std::array::from_fn(|k| (p[k] / WELD_MM).round() as i64) };
        let mut order: Vec<u32> = (0..positions.len() as u32).collect();
        order.sort_by(|&a, &b| {
            key(&positions[a as usize])
                .cmp(&key(&positions[b as usize]))
                .then(a.cmp(&b))
        });
        let mut remap = vec![0u32; positions.len()];
        let mut verts: Vec<V> = Vec::new();
        let mut last: Option<[i64; 3]> = None;
        for &i in &order {
            let k = key(&positions[i as usize]);
            if last != Some(k) {
                verts.push(positions[i as usize]);
                last = Some(k);
            }
            remap[i as usize] = (verts.len() - 1) as u32;
        }
        if tris
            .iter()
            .any(|t| t.iter().any(|&i| i as usize >= positions.len()))
        {
            return None;
        }
        // The surface must be CLOSED: every edge crossed as often one way as the other (each
        // shell's edges pair up; touching member shells of a union may share an edge four
        // times). An open surface (a tray without its lid) has no inside — its winding number
        // reads the tray's contents as outside, so a pose would be judged apart without the
        // kernel: it is not meshed at all (the kernel measures it). That holds for a part with
        // a loose face or a free shell beside its solids too: what the kernel measures of
        // those (a closed group as a solid, an open one not at all — it fails a measurement
        // whose boxes meet it) is no mesh query.
        let mut edges: Vec<(u32, u32, i8)> = Vec::with_capacity(3 * tris.len());
        for t in tris {
            let w = [
                remap[t[0] as usize],
                remap[t[1] as usize],
                remap[t[2] as usize],
            ];
            for k in 0..3 {
                let (u, v) = (w[k], w[(k + 1) % 3]);
                if u != v {
                    edges.push((u.min(v), u.max(v), if u < v { 1 } else { -1 }));
                }
            }
        }
        edges.sort_unstable();
        let mut k = 0;
        while k < edges.len() {
            let (u, v) = (edges[k].0, edges[k].1);
            let mut balance = 0i64;
            while k < edges.len() && (edges[k].0, edges[k].1) == (u, v) {
                balance += i64::from(edges[k].2);
                k += 1;
            }
            if balance != 0 {
                return None;
            }
        }
        // The faces with a band that is a measurement, compacted, each grown by the weld
        // displacement of its own nodes ([`FaceBand`]); each input triangle's.
        let banded = tri_face.len() == tris.len();
        let mut face_band: Vec<u32> = vec![NO_BAND; if banded { bands.len() } else { 0 }];
        let mut kept: Vec<FaceBand> = Vec::new();
        for (f, band) in bands.iter().enumerate().filter(|_| banded) {
            if let Some(b) = band.filter(|b| {
                [b.normal, b.inplane, b.tol]
                    .iter()
                    .all(|v| v.is_finite() && *v >= 0.0)
            }) {
                face_band[f] = kept.len() as u32;
                kept.push(b);
            }
        }
        let tri_band_of = |k: usize| -> u32 {
            if banded {
                face_band
                    .get(tri_face[k] as usize)
                    .copied()
                    .unwrap_or(NO_BAND)
            } else {
                NO_BAND
            }
        };
        if !kept.is_empty() {
            let mut moved = vec![0.0_f64; kept.len()];
            for (k, t) in tris.iter().enumerate() {
                let b = tri_band_of(k);
                if b == NO_BAND {
                    continue;
                }
                for &i in t {
                    let welded = verts[remap[i as usize] as usize];
                    let d = norm2(sub(welded, positions[i as usize])).sqrt();
                    moved[b as usize] = moved[b as usize].max(d);
                }
            }
            for (b, d) in kept.iter_mut().zip(&moved) {
                b.normal += d;
                b.inplane += d;
            }
        }
        let mut out_tris: Vec<[u32; 3]> = Vec::with_capacity(tris.len());
        let mut normals: Vec<V> = Vec::with_capacity(tris.len());
        let mut tri_band: Vec<u32> = Vec::with_capacity(tris.len());
        for (k, t) in tris.iter().enumerate() {
            let w = [
                remap[t[0] as usize],
                remap[t[1] as usize],
                remap[t[2] as usize],
            ];
            if w[0] == w[1] || w[1] == w[2] || w[0] == w[2] {
                continue;
            }
            let (a, b, c) = (
                verts[w[0] as usize],
                verts[w[1] as usize],
                verts[w[2] as usize],
            );
            let Some(n) = unit(cross(sub(b, a), sub(c, a))) else {
                continue;
            };
            out_tris.push(w);
            normals.push(n);
            tri_band.push(tri_band_of(k));
        }
        let bands = kept;
        if out_tris.is_empty() {
            return None;
        }
        let nv = verts.len();
        // Vertex → incident triangles (CSR).
        let mut cnt = vec![0u32; nv + 1];
        for t in &out_tris {
            for &v in t {
                cnt[v as usize + 1] += 1;
            }
        }
        for i in 0..nv {
            cnt[i + 1] += cnt[i];
        }
        let mut fill = cnt.clone();
        let mut vt = vec![0u32; cnt[nv] as usize];
        for (ti, t) in out_tris.iter().enumerate() {
            for &v in t {
                vt[fill[v as usize] as usize] = ti as u32;
                fill[v as usize] += 1;
            }
        }
        // Angle-free vertex normals (area-weighted face normals).
        let mut vnormals = vec![[0.0; 3]; nv];
        for (ti, t) in out_tris.iter().enumerate() {
            let (a, b, c) = (
                verts[t[0] as usize],
                verts[t[1] as usize],
                verts[t[2] as usize],
            );
            let area2 = norm2(cross(sub(b, a), sub(c, a))).sqrt();
            for &v in t {
                vnormals[v as usize] = add(vnormals[v as usize], scale(normals[ti], area2));
            }
        }
        for n in vnormals.iter_mut() {
            *n = unit(*n).unwrap_or([0.0, 0.0, 0.0]);
        }
        // Components: union-find over shared vertices.
        let mut parent: Vec<u32> = (0..nv as u32).collect();
        fn find(p: &mut [u32], mut x: u32) -> u32 {
            while p[x as usize] != x {
                p[x as usize] = p[p[x as usize] as usize];
                x = p[x as usize];
            }
            x
        }
        for t in &out_tris {
            let r0 = find(&mut parent, t[0]);
            for &v in &t[1..] {
                let r = find(&mut parent, v);
                if r != r0 {
                    let (lo, hi) = if r < r0 { (r, r0) } else { (r0, r) };
                    parent[hi as usize] = lo;
                }
            }
        }
        let mut comp_of_root: std::collections::BTreeMap<u32, u32> = Default::default();
        let mut tri_comp = Vec::with_capacity(out_tris.len());
        let mut comps: Vec<Component> = Vec::new();
        // The volume is summed about a vertex of the component itself: about an origin far away
        // (a part modelled a kilometre off) its terms cancel down to noise.
        let mut about: Vec<V> = Vec::new();
        for t in &out_tris {
            let r = find(&mut parent, t[0]);
            let c = *comp_of_root.entry(r).or_insert_with(|| {
                about.push(verts[t[0] as usize]);
                comps.push(Component {
                    reps: Vec::new(),
                    volume: 0.0,
                    area: 0.0,
                    bb: Aabb::EMPTY,
                });
                (comps.len() - 1) as u32
            });
            tri_comp.push(c);
            let (a, b, cc) = (
                verts[t[0] as usize],
                verts[t[1] as usize],
                verts[t[2] as usize],
            );
            let comp = &mut comps[c as usize];
            let [u, v, w] = [a, b, cc].map(|p| sub(p, about[c as usize]));
            comp.volume += dot(u, cross(v, w)) / 6.0;
            comp.area += 0.5 * norm2(cross(sub(b, a), sub(cc, a))).sqrt();
            for p in [a, b, cc] {
                comp.bb.grow(p);
            }
        }
        // Representative vertices: each component's extreme vertices along ±x, ±y, ±z.
        let mut best: Vec<[(f64, u32); 6]> = vec![[(f64::INFINITY, u32::MAX); 6]; comps.len()];
        for (ti, t) in out_tris.iter().enumerate() {
            let c = tri_comp[ti] as usize;
            for &v in t {
                let p = verts[v as usize];
                for (k, &pk) in p.iter().enumerate() {
                    for (j, s) in [(2 * k, 1.0), (2 * k + 1, -1.0)] {
                        let val = s * pk;
                        if val < best[c][j].0 || (val == best[c][j].0 && v < best[c][j].1) {
                            best[c][j] = (val, v);
                        }
                    }
                }
            }
        }
        for (c, b) in best.iter().enumerate() {
            let mut reps: Vec<u32> = b.iter().map(|x| x.1).filter(|&v| v != u32::MAX).collect();
            reps.sort_unstable();
            reps.dedup();
            comps[c].reps = reps;
        }
        let bvh = Bvh::of(out_tris.iter().map(|t| t.map(|v| verts[v as usize])));
        let bb = bvh.nodes[0].bb;
        let mut mesh = CollisionMesh {
            verts,
            tris: out_tris,
            normals,
            vnormals,
            bvh,
            vt_off: cnt,
            vt,
            comps,
            tri_comp,
            deviation: deviation.max(0.0),
            bb,
            tri_band,
            bands,
            max_reach: 0.0,
        };
        mesh.max_reach = (0..mesh.tris.len() as u32)
            .map(|t| mesh.reach(t))
            .fold(0.0, f64::max);
        Some(mesh)
    }

    /// Whether some triangle has a [`FaceBand`] of its own.
    fn has_bands(&self) -> bool {
        !self.bands.is_empty()
    }

    /// How far (mm) the real surface swept from triangle `t` ([`FaceBand`]) can lie from it:
    /// its band's `normal + inplane + tol`, else the mesh-wide deviation.
    pub(crate) fn reach(&self, t: u32) -> f64 {
        match self.bands.get(self.tri_band[t as usize] as usize) {
            Some(b) => b.normal + b.inplane + b.tol,
            None => self.deviation,
        }
    }

    /// As much of [`Self::reach`] as is no way along a plane face (that ends a little beside its triangles at a round
    /// edge, but is as high).
    pub(crate) fn off_the_plane(&self, t: u32) -> f64 {
        match self.bands.get(self.tri_band[t as usize] as usize) {
            Some(b) => b.normal + b.tol,
            None => self.deviation,
        }
    }

    /// A bound (mm³) on the volume swept between triangle `t` and its piece of the real
    /// surface ([`FaceBand`]): for a planar face's triangle the slab of its band, for any
    /// other the Steiner volume of the triangle grown by the mesh-wide deviation.
    fn band_volume(&self, t: u32) -> f64 {
        let tri = self.tri(t);
        let area = 0.5 * norm2(cross(sub(tri[1], tri[0]), sub(tri[2], tri[0]))).sqrt();
        let perimeter = (0..3)
            .map(|i| norm2(sub(tri[(i + 1) % 3], tri[i])).sqrt())
            .sum::<f64>();
        let pi = std::f64::consts::PI;
        match self.bands.get(self.tri_band[t as usize] as usize) {
            Some(b) => {
                2.0 * b.normal * (area + b.inplane * perimeter + pi * b.inplane * b.inplane)
                    + pi * b.tol * b.tol * perimeter
                    + 4.0 / 3.0 * pi * b.tol * b.tol * b.tol
            }
            None => {
                let r = self.deviation;
                2.0 * r * area
                    + std::f64::consts::FRAC_PI_2 * r * r * perimeter
                    + 4.0 / 3.0 * pi * r * r * r
            }
        }
    }

    /// The number of triangles.
    pub fn triangle_count(&self) -> usize {
        self.tris.len()
    }

    /// The mesh's box in its own frame.
    pub fn local_box(&self) -> BBox {
        BBox {
            min: self.bb.min,
            max: self.bb.max,
        }
    }

    fn tri(&self, t: u32) -> [V; 3] {
        let [a, b, c] = self.tris[t as usize];
        [
            self.verts[a as usize],
            self.verts[b as usize],
            self.verts[c as usize],
        ]
    }

    /// The distance from `p` (mesh frame) to the surface, or `cap` when it is farther.
    fn point_distance(&self, p: V, cap: f64) -> f64 {
        let mut best2 = cap * cap;
        let mut stack = vec![0u32];
        while let Some(ni) = stack.pop() {
            let node = self.bvh.nodes[ni as usize];
            if node.bb.point_dist2(p) >= best2 {
                continue;
            }
            if node.count > 0 {
                for &t in &self.bvh.idx[node.start as usize..(node.start + node.count) as usize] {
                    let [a, b, c] = self.tri(t);
                    let q = closest_pt_tri(p, a, b, c);
                    best2 = best2.min(norm2(sub(p, q)));
                }
            } else {
                let (l, r) = (node.start, node.start + 1);
                let dl = self.bvh.nodes[l as usize].bb.point_dist2(p);
                let dr = self.bvh.nodes[r as usize].bb.point_dist2(p);
                if dl <= dr {
                    stack.push(r);
                    stack.push(l);
                } else {
                    stack.push(l);
                    stack.push(r);
                }
            }
        }
        best2.sqrt()
    }

    /// Whether `p` (mesh frame) lies inside the closed mesh: the WINDING number of ray
    /// crossings (exits minus entries — a union's overlapping member shells count twice,
    /// never cancel out as a crossing parity would), voted over several directions (a ray
    /// grazing an edge is discarded). `None` when no clear majority.
    fn inside(&self, p: V) -> Option<bool> {
        // Directions off every axis and diagonal (a ray along a face or an edge of an
        // axis-aligned part would graze), normalized below.
        const DIRS: [V; 5] = [
            [0.571, 0.613, 0.539],
            [-0.387, 0.263, 0.881],
            [0.703, -0.451, -0.547],
            [-0.6, -0.48, 0.64],
            [0.239, -0.921, 0.307],
        ];
        if self.bb.point_dist2(p) > 0.0 {
            return Some(false);
        }
        let (mut yes, mut no) = (0, 0);
        for d in DIRS {
            let Some(d) = unit(d) else { continue };
            match self.ray_winding(p, d) {
                Some(true) => yes += 1,
                Some(false) => no += 1,
                None => {}
            }
            if yes >= 2 && no == 0 {
                return Some(true);
            }
            if no >= 2 && yes == 0 {
                return Some(false);
            }
        }
        if yes >= no + 2 {
            Some(true)
        } else if no >= yes + 2 {
            Some(false)
        } else {
            None
        }
    }

    /// Whether the WINDING number of the ray from `o` along `d` is positive (`o` inside):
    /// every exit through an outward-wound triangle counts +1, every entry −1. `None` when
    /// it grazes an edge or vertex (ambiguous) or the winding is negative (no closed,
    /// outward-wound shell around `o`).
    fn ray_winding(&self, o: V, d: V) -> Option<bool> {
        let inv: V = std::array::from_fn(|k| 1.0 / d[k]);
        let reach = {
            let far: V = std::array::from_fn(|k| {
                (self.bb.max[k] - o[k])
                    .abs()
                    .max((self.bb.min[k] - o[k]).abs())
            });
            norm2(far).sqrt() + 1.0
        };
        let mut winding = 0i64;
        let mut stack = vec![0u32];
        while let Some(ni) = stack.pop() {
            let node = self.bvh.nodes[ni as usize];
            if !node.bb.ray_hits(o, inv, reach) {
                continue;
            }
            if node.count > 0 {
                for &t in &self.bvh.idx[node.start as usize..(node.start + node.count) as usize] {
                    let [a, b, c] = self.tri(t);
                    match ray_tri(o, d, a, b, c) {
                        RayHit::Miss => {}
                        RayHit::Hit(_, sign) => winding += i64::from(sign),
                        RayHit::Graze => return None,
                    }
                }
            } else {
                stack.push(node.start);
                stack.push(node.start + 1);
            }
        }
        match winding {
            w if w > 0 => Some(true),
            0 => Some(false),
            _ => None,
        }
    }

    /// The depth (mm) of `p` (mesh frame) inside the mesh: its distance to the surface
    /// when inside, `0` when outside, `None` when the side is undecided.
    fn depth(&self, p: V, cap: f64) -> Option<f64> {
        match self.inside(p)? {
            true => Some(self.point_distance(p, cap)),
            false => Some(0.0),
        }
    }
}

enum RayHit {
    Miss,
    /// A clean crossing at this ray parameter: `+1` leaving the triangle's (outward-wound)
    /// solid, `−1` entering it.
    Hit(f64, i8),
    Graze,
}

/// Möller–Trumbore for the ray `o + t d` (`t > 0`); [`RayHit::Graze`] when it passes
/// within round-off of an edge or the triangle's plane holds the ray.
fn ray_tri(o: V, d: V, a: V, b: V, c: V) -> RayHit {
    let e1 = sub(b, a);
    let e2 = sub(c, a);
    let p = cross(d, e2);
    let det = dot(e1, p);
    let scale_ = (norm2(e1) * norm2(e2)).sqrt();
    if det.abs() <= 1e-12 * scale_ {
        // Parallel: a miss unless the ray lies in the plane through the triangle.
        let n = cross(e1, e2);
        if dot(n, sub(o, a)).abs() <= 1e-9 * norm2(n).sqrt() {
            return RayHit::Graze;
        }
        return RayHit::Miss;
    }
    let inv = 1.0 / det;
    let s = sub(o, a);
    let u = dot(s, p) * inv;
    let q = cross(s, e1);
    let v = dot(d, q) * inv;
    let t = dot(e2, q) * inv;
    const E: f64 = 1e-9;
    if u < -E || v < -E || u + v > 1.0 + E {
        return RayHit::Miss;
    }
    if t < -E {
        return RayHit::Miss;
    }
    if t <= E || u <= E || v <= E || u + v >= 1.0 - E {
        return RayHit::Graze;
    }
    // `det = e1 · (d × e2) = −d · (e1 × e2)`: negative when the ray runs along the outward
    // normal, i.e. leaves the solid.
    RayHit::Hit(t, if det < 0.0 { 1 } else { -1 })
}

/// The closest point of triangle `abc` to `p` (Ericson, Real-Time Collision Detection 5.1.5).
pub(crate) fn closest_pt_tri(p: V, a: V, b: V, c: V) -> V {
    let ab = sub(b, a);
    let ac = sub(c, a);
    let ap = sub(p, a);
    let d1 = dot(ab, ap);
    let d2 = dot(ac, ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return a;
    }
    let bp = sub(p, b);
    let d3 = dot(ab, bp);
    let d4 = dot(ac, bp);
    if d3 >= 0.0 && d4 <= d3 {
        return b;
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return add(a, scale(ab, v));
    }
    let cp = sub(p, c);
    let d5 = dot(ab, cp);
    let d6 = dot(ac, cp);
    if d6 >= 0.0 && d5 <= d6 {
        return c;
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return add(a, scale(ac, w));
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return add(b, scale(sub(c, b), w));
    }
    let denom = 1.0 / (va + vb + vc);
    let v = vb * denom;
    let w = vc * denom;
    add(a, add(scale(ab, v), scale(ac, w)))
}

/// The squared distance between segments `p1q1` and `p2q2` (Ericson 5.1.9).
fn seg_seg_dist2(p1: V, q1: V, p2: V, q2: V) -> f64 {
    let d1 = sub(q1, p1);
    let d2 = sub(q2, p2);
    let r = sub(p1, p2);
    let a = dot(d1, d1);
    let e = dot(d2, d2);
    let f = dot(d2, r);
    const E: f64 = 1e-300;
    let (s, t);
    if a <= E && e <= E {
        return norm2(r);
    }
    if a <= E {
        s = 0.0;
        t = (f / e).clamp(0.0, 1.0);
    } else {
        let c = dot(d1, r);
        if e <= E {
            t = 0.0;
            s = (-c / a).clamp(0.0, 1.0);
        } else {
            let b = dot(d1, d2);
            let denom = a * e - b * b;
            let mut ss = if denom > 0.0 {
                ((b * f - c * e) / denom).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let mut tt = (b * ss + f) / e;
            if tt < 0.0 {
                tt = 0.0;
                ss = (-c / a).clamp(0.0, 1.0);
            } else if tt > 1.0 {
                tt = 1.0;
                ss = ((b - c) / a).clamp(0.0, 1.0);
            }
            s = ss;
            t = tt;
        }
    }
    let c1 = add(p1, scale(d1, s));
    let c2 = add(p2, scale(d2, t));
    norm2(sub(c1, c2))
}

/// Whether segment `pq` meets triangle `abc` (closed, with round-off slack).
fn seg_tri(p: V, q: V, a: V, b: V, c: V) -> bool {
    let n = cross(sub(b, a), sub(c, a));
    let dp = dot(n, sub(p, a));
    let dq = dot(n, sub(q, a));
    if (dp > 0.0 && dq > 0.0) || (dp < 0.0 && dq < 0.0) {
        return false;
    }
    if dp == dq {
        return false; // in the plane: caught by the edge-edge distances
    }
    let t = dp / (dp - dq);
    let x = add(p, scale(sub(q, p), t));
    // Inside test by edge orientation.
    let s1 = dot(cross(sub(b, a), sub(x, a)), n);
    let s2 = dot(cross(sub(c, b), sub(x, b)), n);
    let s3 = dot(cross(sub(a, c), sub(x, c)), n);
    (s1 >= 0.0 && s2 >= 0.0 && s3 >= 0.0) || (s1 <= 0.0 && s2 <= 0.0 && s3 <= 0.0)
}

/// The squared distance between two triangles (0 when they meet).
fn tri_tri_dist2(ta: &[V; 3], tb: &[V; 3]) -> f64 {
    for i in 0..3 {
        let (p, q) = (ta[i], ta[(i + 1) % 3]);
        if seg_tri(p, q, tb[0], tb[1], tb[2]) {
            return 0.0;
        }
        let (p, q) = (tb[i], tb[(i + 1) % 3]);
        if seg_tri(p, q, ta[0], ta[1], ta[2]) {
            return 0.0;
        }
    }
    let mut best = f64::INFINITY;
    for i in 0..3 {
        best = best.min(norm2(sub(
            ta[i],
            closest_pt_tri(ta[i], tb[0], tb[1], tb[2]),
        )));
        best = best.min(norm2(sub(
            tb[i],
            closest_pt_tri(tb[i], ta[0], ta[1], ta[2]),
        )));
        for j in 0..3 {
            best = best.min(seg_seg_dist2(
                ta[i],
                ta[(i + 1) % 3],
                tb[j],
                tb[(j + 1) % 3],
            ));
        }
    }
    best
}

fn moved_tri(t: &Transform, tri: [V; 3]) -> [V; 3] {
    [t.apply(tri[0]), t.apply(tri[1]), t.apply(tri[2])]
}

/// The smallest distance between mesh `a` and mesh `b` placed in `a`'s frame by `rel`, or
/// `cap` when it is at least that; `0` when they touch or cross.
///
/// With `slack > 0` it is a LOWER BOUND within a factor `1 + slack` of the distance: a
/// branch nearer than the best pair found by less than that factor is not refined, which
/// spares enumerating every close triangle pair of a uniform clearance (a thread in its
/// zone). A touch or crossing is still found exactly (overlapping boxes are never pruned).
fn mesh_distance(
    a: &CollisionMesh,
    b: &CollisionMesh,
    rel: &Transform,
    cap: f64,
    slack: f64,
) -> f64 {
    let shrink2 = 1.0 / ((1.0 + slack) * (1.0 + slack));
    let mut best2 = cap * cap;
    let mut stack: Vec<(u32, u32)> = vec![(0, 0)];
    while let Some((ia, ib)) = stack.pop() {
        let na = a.bvh.nodes[ia as usize];
        let nb = b.bvh.nodes[ib as usize];
        let bbb = nb.bb.moved(rel);
        if na.bb.dist2(&bbb) >= best2 * shrink2 {
            continue;
        }
        match (na.count > 0, nb.count > 0) {
            (true, true) => {
                for &tb in &b.bvh.idx[nb.start as usize..(nb.start + nb.count) as usize] {
                    let tbw = moved_tri(rel, b.tri(tb));
                    let mut tbb = Aabb::EMPTY;
                    for p in tbw {
                        tbb.grow(p);
                    }
                    for &ta in &a.bvh.idx[na.start as usize..(na.start + na.count) as usize] {
                        let taw = a.tri(ta);
                        let mut tab = Aabb::EMPTY;
                        for p in taw {
                            tab.grow(p);
                        }
                        if tab.dist2(&tbb) >= best2 * shrink2 {
                            continue;
                        }
                        let d2 = tri_tri_dist2(&taw, &tbw);
                        if d2 < best2 {
                            best2 = d2;
                            if best2 <= 0.0 {
                                return 0.0;
                            }
                        }
                    }
                }
            }
            (a_leaf, b_leaf) => {
                // Split the bigger inner node; visit the nearer child pair first.
                let split_a = !a_leaf && (b_leaf || na.bb.surface() >= bbb.surface());
                let (p, q) = if split_a {
                    ((na.start, ib), (na.start + 1, ib))
                } else {
                    ((ia, nb.start), (ia, nb.start + 1))
                };
                let d = |(x, y): (u32, u32)| {
                    a.bvh.nodes[x as usize]
                        .bb
                        .dist2(&b.bvh.nodes[y as usize].bb.moved(rel))
                };
                let (dp, dq) = (d(p), d(q));
                let lim = best2 * shrink2;
                if dp <= dq {
                    if dq < lim {
                        stack.push(q);
                    }
                    if dp < lim {
                        stack.push(p);
                    }
                } else {
                    if dp < lim {
                        stack.push(p);
                    }
                    if dq < lim {
                        stack.push(q);
                    }
                }
            }
        }
    }
    best2.sqrt() / (1.0 + slack)
}

/// One properly crossing triangle pair: how deep each reaches behind the other's plane,
/// and a point of their intersection segment (in `a`'s frame).
#[derive(Clone, Copy, Debug)]
struct Crossing {
    ta: u32,
    tb: u32,
    /// The depth of `ta`'s vertices behind `tb`'s plane (into `b`).
    dab: f64,
    /// The depth of `tb`'s vertices behind `ta`'s plane (into `a`).
    dba: f64,
    mid: V,
    nb: V,
}

/// The extreme points of triangle `t` cut by the plane with signed vertex distances `d`
/// (`PLANE_EPS` on-plane), as the segment of the cut.
fn plane_cut(t: &[V; 3], d: &[f64; 3]) -> Vec<V> {
    let mut pts = Vec::with_capacity(3);
    for i in 0..3 {
        if d[i].abs() <= PLANE_EPS {
            pts.push(t[i]);
        }
        let j = (i + 1) % 3;
        if (d[i] > PLANE_EPS && d[j] < -PLANE_EPS) || (d[i] < -PLANE_EPS && d[j] > PLANE_EPS) {
            let s = d[i] / (d[i] - d[j]);
            pts.push(add(t[i], scale(sub(t[j], t[i]), s)));
        }
    }
    pts
}

/// Whether two triangles CROSS properly (each straddles the other's plane beyond
/// round-off and their cuts overlap along the common line), with the crossing data.
fn crossing(ta: &[V; 3], na: V, tb: &[V; 3], nb: V) -> Option<(f64, f64, V)> {
    let da: [f64; 3] = std::array::from_fn(|i| dot(nb, sub(ta[i], tb[0])));
    let db: [f64; 3] = std::array::from_fn(|i| dot(na, sub(tb[i], ta[0])));
    let straddles = |d: &[f64; 3]| {
        d.iter().copied().fold(f64::NEG_INFINITY, f64::max) > PLANE_EPS
            && d.iter().copied().fold(f64::INFINITY, f64::min) < -PLANE_EPS
    };
    if !straddles(&da) || !straddles(&db) {
        return None;
    }
    let u = unit(cross(na, nb))?;
    let ca = plane_cut(ta, &da);
    let cb = plane_cut(tb, &db);
    if ca.len() < 2 || cb.len() < 2 {
        return None;
    }
    let span = |pts: &[V]| -> (f64, V, f64, V) {
        let mut lo = (f64::INFINITY, pts[0]);
        let mut hi = (f64::NEG_INFINITY, pts[0]);
        for &p in pts {
            let s = dot(u, p);
            if s < lo.0 {
                lo = (s, p);
            }
            if s > hi.0 {
                hi = (s, p);
            }
        }
        (lo.0, lo.1, hi.0, hi.1)
    };
    let (a0, pa0, a1, pa1) = span(&ca);
    let (b0, _, b1, _) = span(&cb);
    let lo = a0.max(b0);
    let hi = a1.min(b1);
    if hi - lo <= PLANE_EPS {
        return None;
    }
    let sm = 0.5 * (lo + hi);
    let mid = if a1 - a0 > 1e-300 {
        add(pa0, scale(sub(pa1, pa0), (sm - a0) / (a1 - a0)))
    } else {
        pa0
    };
    let dab = -da.iter().copied().fold(f64::INFINITY, f64::min);
    let dba = -db.iter().copied().fold(f64::INFINITY, f64::min);
    Some((dab.max(0.0), dba.max(0.0), mid))
}

/// A patch where a face of `a` and a face of `b` lie in one plane facing the SAME way
/// and share area: both bodies' material lies behind it, so they overlap there (unless
/// one is thinner than the contact band). The patch's centroid and the outward normal,
/// in `a`'s frame.
#[derive(Clone, Copy, Debug)]
struct CoFace {
    p: V,
    n: V,
}

/// The overlap of coplanar triangles `ta` and `tb` (both with normal `n`): the centroid of
/// their common polygon when its area exceeds round-off.
fn coplanar_overlap(ta: &[V; 3], tb: &[V; 3], n: V) -> Option<V> {
    let mut poly: Vec<V> = ta.to_vec();
    for i in 0..3 {
        let (b0, b1) = (tb[i], tb[(i + 1) % 3]);
        let inward = cross(n, sub(b1, b0));
        let side = |x: V| dot(inward, sub(x, b0));
        let mut out = Vec::with_capacity(poly.len() + 1);
        for k in 0..poly.len() {
            let (p, q) = (poly[k], poly[(k + 1) % poly.len()]);
            let (sp, sq) = (side(p), side(q));
            if sp >= 0.0 {
                out.push(p);
            }
            if (sp >= 0.0) != (sq >= 0.0) {
                let t = sp / (sp - sq);
                out.push(add(p, scale(sub(q, p), t)));
            }
        }
        poly = out;
        if poly.len() < 3 {
            return None;
        }
    }
    let mut area = 0.0;
    let mut c = [0.0; 3];
    for k in 1..poly.len() - 1 {
        let a2 = dot(cross(sub(poly[k], poly[0]), sub(poly[k + 1], poly[0])), n);
        area += 0.5 * a2;
        let cen = scale(add(add(poly[0], poly[k]), poly[k + 1]), 1.0 / 3.0);
        c = add(c, scale(cen, 0.5 * a2));
    }
    (area > 1.0e-6).then(|| scale(c, 1.0 / area))
}

/// The surfaces' contacts of two meshes ([`crossings`]): the properly crossing triangle
/// pairs, their co-oriented coplanar overlaps and — when asked for — every other pair within
/// round-off of each other, each list at most [`MAX_CROSSINGS`] long.
struct Contacts {
    xs: Vec<Crossing>,
    cofaces: Vec<CoFace>,
    /// The DEGENERATE contacts: triangle pairs within [`PLANE_EPS`] of each other that do not
    /// cross properly (a face flush on a face facing the other way, an edge or a corner
    /// ending exactly on a face). Two solids can overlap with only such contacts between
    /// their surfaces (a slider flush in its slot pushed past the slot's end), so a contact
    /// is only passed once the overlap is flooded from them too ([`degenerate_region`]).
    touching: Vec<(u32, u32)>,
    /// Whether a list reached [`MAX_CROSSINGS`] (the contacts are then not all known).
    capped: bool,
}

/// The [`Contacts`] of `a` and `b` (placed by `rel`); the degenerate ones only `with_touching`.
fn crossings(
    a: &CollisionMesh,
    b: &CollisionMesh,
    rel: &Transform,
    with_touching: bool,
) -> Contacts {
    let mut out = Vec::new();
    let mut cofaces: Vec<CoFace> = Vec::new();
    let mut touching: Vec<(u32, u32)> = Vec::new();
    let mut capped = false;
    let eps2 = PLANE_EPS * PLANE_EPS;
    let mut stack: Vec<(u32, u32)> = vec![(0, 0)];
    while let Some((ia, ib)) = stack.pop() {
        if out.len() >= MAX_CROSSINGS || touching.len() >= MAX_CROSSINGS {
            capped = true;
            break;
        }
        let na = a.bvh.nodes[ia as usize];
        let nb = b.bvh.nodes[ib as usize];
        let bbb = nb.bb.moved(rel);
        if na.bb.dist2(&bbb) > eps2 {
            continue;
        }
        match (na.count > 0, nb.count > 0) {
            (true, true) => {
                for &ta in &a.bvh.idx[na.start as usize..(na.start + na.count) as usize] {
                    let taw = a.tri(ta);
                    for &tb in &b.bvh.idx[nb.start as usize..(nb.start + nb.count) as usize] {
                        let tbw = moved_tri(rel, b.tri(tb));
                        let nbw = rel.apply_dir(b.normals[tb as usize]);
                        let naw = a.normals[ta as usize];
                        if dot(naw, nbw) > 0.999 && cofaces.len() < MAX_CROSSINGS {
                            let on_plane = taw
                                .iter()
                                .all(|&p| dot(nbw, sub(p, tbw[0])).abs() <= PLANE_EPS);
                            if on_plane {
                                if let Some(p) = coplanar_overlap(&taw, &tbw, nbw) {
                                    cofaces.push(CoFace { p, n: naw });
                                } else if with_touching && tri_tri_dist2(&taw, &tbw) <= eps2 {
                                    touching.push((ta, tb));
                                }
                                continue;
                            }
                        }
                        if let Some((dab, dba, mid)) = crossing(&taw, naw, &tbw, nbw) {
                            out.push(Crossing {
                                ta,
                                tb,
                                dab,
                                dba,
                                mid,
                                nb: nbw,
                            });
                        } else if with_touching && tri_tri_dist2(&taw, &tbw) <= eps2 {
                            touching.push((ta, tb));
                        }
                    }
                }
            }
            (false, true) => {
                stack.push((na.start + 1, ib));
                stack.push((na.start, ib));
            }
            (true, false) => {
                stack.push((ia, nb.start + 1));
                stack.push((ia, nb.start));
            }
            (false, false) => {
                if na.bb.surface() >= bbb.surface() {
                    stack.push((na.start + 1, ib));
                    stack.push((na.start, ib));
                } else {
                    stack.push((ia, nb.start + 1));
                    stack.push((ia, nb.start));
                }
            }
        }
    }
    Contacts {
        xs: out,
        cofaces,
        touching,
        capped,
    }
}

/// The part of the convex polygon `poly` where `side` is not negative.
fn clip_polygon(poly: &[V], side: impl Fn(V) -> f64) -> Vec<V> {
    let mut out = Vec::with_capacity(poly.len() + 1);
    for k in 0..poly.len() {
        let (p, q) = (poly[k], poly[(k + 1) % poly.len()]);
        let (sp, sq) = (side(p), side(q));
        if sp >= 0.0 {
            out.push(p);
        }
        if (sp >= 0.0) != (sq >= 0.0) {
            let t = sp / (sp - sq);
            out.push(add(p, scale(sub(q, p), t)));
        }
    }
    out
}

/// The area of the planar polygon `poly` (normal `n`).
fn polygon_area(poly: &[V], n: V) -> f64 {
    let mut area = 0.0;
    for k in 1..poly.len().saturating_sub(1) {
        area += 0.5 * dot(cross(sub(poly[k], poly[0]), sub(poly[k + 1], poly[0])), n);
    }
    area.abs()
}

/// The area of the part of triangle `t` inside the box `bb`.
fn area_in_box(t: &[V; 3], bb: &Aabb) -> f64 {
    let Some(n) = unit(cross(sub(t[1], t[0]), sub(t[2], t[0]))) else {
        return 0.0;
    };
    let mut poly: Vec<V> = t.to_vec();
    for k in 0..3 {
        poly = clip_polygon(&poly, |x| bb.max[k] - x[k]);
        poly = clip_polygon(&poly, |x| x[k] - bb.min[k]);
        if poly.len() < 3 {
            return 0.0;
        }
    }
    polygon_area(&poly, n)
}

/// What the overlap is flooded from besides the crossings ([`degenerate_seeds`]).
#[derive(Clone, Debug)]
struct Seeds {
    /// The touching triangles of `a` and of `b` whose vertices start the flood, ascending.
    a: Vec<u32>,
    b: Vec<u32>,
    /// Where the surfaces meet (frame of `a`): the box of every touching pair's contact
    /// (their boxes' common part, grown by round-off) but the flush ones.
    contacts: Aabb,
}

/// The DEGENERATE contacts ([`Contacts::touching`]) the overlap is flooded from. The part of
/// a touching triangle inside the other solid is bounded, in the triangle, by the other's
/// surface meeting it — within the boxes of their contacts — and by its own edges, whose
/// pieces inside end at its vertices inside the other one (flooded) or on that surface: so
/// the flood starts at every touching triangle's vertices but those of one that meets the
/// other mesh's box in no area (it touches it along an edge or a corner only: nothing of it
/// is inside) and of one FLUSH with a triangle of the other facing the other way (a face
/// resting on a face: covered, it lies on the other's surface, not in it, and a part of it
/// the other solid does hold is bounded by the other's non-flush surface meeting its
/// plane), and the region holds the box of every contact but the flush ones.
fn degenerate_seeds(
    ma: &CollisionMesh,
    mb: &CollisionMesh,
    rel: &Transform,
    touching: &[(u32, u32)],
) -> Seeds {
    let inv = rel.inverse();
    let mut seeds = Seeds {
        a: Vec::new(),
        b: Vec::new(),
        contacts: Aabb::EMPTY,
    };
    let flush_pair = |ta: u32, tb: u32| {
        let (na, a) = (ma.normals[ta as usize], ma.tri(ta));
        let (nb, b) = (
            rel.apply_dir(mb.normals[tb as usize]),
            moved_tri(rel, mb.tri(tb)),
        );
        dot(na, nb) < -0.999 && b.iter().all(|&q| dot(na, sub(q, a[0])).abs() <= PLANE_EPS)
    };
    for &(ta, tb) in touching {
        if flush_pair(ta, tb) {
            continue;
        }
        let (mut x, mut y) = (Aabb::EMPTY, Aabb::EMPTY);
        for p in ma.tri(ta) {
            x.grow(p);
        }
        for p in moved_tri(rel, mb.tri(tb)) {
            y.grow(p);
        }
        let common = Aabb {
            min: std::array::from_fn(|k| x.min[k].max(y.min[k]) - PLANE_EPS),
            max: std::array::from_fn(|k| x.max[k].min(y.max[k]) + PLANE_EPS),
        };
        seeds.contacts = seeds.contacts.union(&common);
    }
    for on_a in [true, false] {
        // Each touching triangle of this side, with its partners of the other one.
        let mut pairs: Vec<(u32, u32)> = touching
            .iter()
            .map(|&(a, b)| if on_a { (a, b) } else { (b, a) })
            .collect();
        pairs.sort_unstable();
        let (me, other, to_other) = if on_a { (ma, mb, &inv) } else { (mb, ma, rel) };
        let out = if on_a { &mut seeds.a } else { &mut seeds.b };
        let mut k = 0;
        while k < pairs.len() {
            let t = pairs[k].0;
            let start = k;
            while k < pairs.len() && pairs[k].0 == t {
                k += 1;
            }
            let tri = moved_tri(to_other, me.tri(t));
            let area = 0.5 * norm2(cross(sub(tri[1], tri[0]), sub(tri[2], tri[0]))).sqrt();
            if area_in_box(&tri, &other.bb) <= 1e-9 * area.max(1.0) {
                continue;
            }
            let flush = pairs[start..k].iter().any(|p| {
                if on_a {
                    flush_pair(t, p.1)
                } else {
                    flush_pair(p.1, t)
                }
            });
            if !flush {
                out.push(t);
            }
        }
    }
    seeds
}

/// What the DEGENERATE contacts add to a pose the crossings alone would pass as a contact
/// ([`degenerate_region`]).
enum Degenerate {
    /// None of them may enter the other solid: the crossings' region stands.
    None,
    /// The region (frame of `a`, clipped to both meshes' boxes) flooded from them and the
    /// crossings: the overlap's bound must hold over it too.
    Region(Aabb),
    /// They cannot be bounded (too many to list, a side undecided, the flood cut short): the
    /// kernel's.
    Unbounded,
}

/// The overlap of two meshes reached from their DEGENERATE contacts ([`Contacts::touching`])
/// as well as from their crossings `xs`. Asked only for a pose about to be passed as a
/// contact on the crossings' flood (rare): a flood seeded from the crossings alone misses an
/// overlap whose surfaces only meet flush or edge-on (a slider flush in its slot pushed past
/// the slot's end), so the contact stands only once the bound holds over the region of the
/// seeds that may enter the other solid ([`degenerate_seeds`]) too.
fn degenerate_region(
    ma: &CollisionMesh,
    mb: &CollisionMesh,
    rel: &Transform,
    inv: &Transform,
    xs: &[Crossing],
) -> Degenerate {
    let c = crossings(ma, mb, rel, true);
    if c.capped {
        unsure_note(|| {
            format!(
                "contact: {} degenerate contacts (cap {MAX_CROSSINGS})",
                c.touching.len()
            )
        });
        return Degenerate::Unbounded;
    }
    let seeds = degenerate_seeds(ma, mb, rel, &c.touching);
    if seeds.a.is_empty() && seeds.b.is_empty() {
        return Degenerate::None;
    }
    match overlap_region(ma, mb, rel, inv, xs, Some(&seeds)) {
        Some(region) => Degenerate::Region(region),
        None => {
            unsure_note(|| {
                "contact: the overlap flooded from the degenerate contacts cannot be bounded"
                    .to_string()
            });
            Degenerate::Unbounded
        }
    }
}

/// The rays [`estimate_in`] integrates over (at most).
const ESTIMATE_RAYS: usize = 4096;

/// How far the estimated overlap volume must clear the allowance — above it by this
/// factor for a collision, below it by this factor for a pass — to replace the kernel.
const ESTIMATE_MARGIN: f64 = 2.0;

impl CollisionMesh {
    /// The intervals `[t0, t1]` (ascending, disjoint) in which the LINE `o + t d` (unit `d`,
    /// any sign of `t`) lies inside the mesh — where its winding number is positive, so a
    /// union's overlapping member shells are inside once, not cancelled; `None` when it
    /// grazes an edge or vertex, or the crossings do not close (a negative or non-zero
    /// final winding).
    fn line_inside(&self, o: V, d: V) -> Option<Vec<[f64; 2]>> {
        let far: V = std::array::from_fn(|k| {
            (self.bb.max[k] - o[k])
                .abs()
                .max((self.bb.min[k] - o[k]).abs())
        });
        let back = norm2(far).sqrt() + 1.0;
        let start = sub(o, scale(d, back));
        let inv: V = std::array::from_fn(|k| 1.0 / d[k]);
        let mut ts: Vec<(f64, i8)> = Vec::new();
        let mut stack = vec![0u32];
        while let Some(ni) = stack.pop() {
            let node = self.bvh.nodes[ni as usize];
            if !node.bb.ray_hits(start, inv, 2.0 * back) {
                continue;
            }
            if node.count > 0 {
                for &t in &self.bvh.idx[node.start as usize..(node.start + node.count) as usize] {
                    let [a, b, c] = self.tri(t);
                    match ray_tri(start, d, a, b, c) {
                        RayHit::Miss => {}
                        RayHit::Hit(t, sign) => ts.push((t - back, sign)),
                        RayHit::Graze => return None,
                    }
                }
            } else {
                stack.push(node.start);
                stack.push(node.start + 1);
            }
        }
        // An exit and an entry at the same parameter (two shells touching) leave the
        // winding unchanged either way: exits first keep it from ever reading negative.
        ts.sort_by(|x, y| x.0.total_cmp(&y.0).then(y.1.cmp(&x.1)));
        let mut out: Vec<[f64; 2]> = Vec::new();
        let (mut winding, mut start) = (0i64, 0.0_f64);
        for (t, sign) in ts {
            // The line starts outside the mesh's box: an exit before an entry is no shell.
            let next = winding - i64::from(sign);
            if next < 0 {
                return None;
            }
            if winding == 0 && next > 0 {
                start = t;
            } else if winding > 0 && next == 0 {
                out.push([start, t]);
            }
            winding = next;
        }
        (winding == 0).then_some(out)
    }
}

/// The triangles the overlap is flooded from: on each side, the crossing triangles and the
/// degenerate-contact `seeds`, with the region they span (frame of `a`: the crossing
/// triangles and the degenerate contacts' boxes): the boundary of `a ∩ b` lies on the
/// surface pieces of each mesh inside the other, and every such piece either reaches one of
/// these triangles through vertices inside the other mesh or lies within that region.
fn flood_seeds(
    ma: &CollisionMesh,
    mb: &CollisionMesh,
    rel: &Transform,
    xs: &[Crossing],
    seeds: Option<&Seeds>,
) -> ([Vec<u32>; 2], Aabb) {
    let mut region = Aabb::EMPTY;
    for x in xs {
        for p in ma.tri(x.ta) {
            region.grow(p);
        }
        for p in moved_tri(rel, mb.tri(x.tb)) {
            region.grow(p);
        }
    }
    let none = Seeds {
        a: Vec::new(),
        b: Vec::new(),
        contacts: Aabb::EMPTY,
    };
    let seeds = seeds.unwrap_or(&none);
    // (No seed: no degenerate contact bounds a piece inside the other solid.)
    if !seeds.a.is_empty() || !seeds.b.is_empty() {
        region = region.union(&seeds.contacts);
    }
    let mut a: Vec<u32> = xs
        .iter()
        .map(|x| x.ta)
        .chain(seeds.a.iter().copied())
        .collect();
    let mut b: Vec<u32> = xs
        .iter()
        .map(|x| x.tb)
        .chain(seeds.b.iter().copied())
        .collect();
    // (Each crossing pair in order, then the seeds: the flood visits them in that order.)
    let dedup = |v: &mut Vec<u32>| {
        let mut seen: BTreeSet<u32> = BTreeSet::new();
        v.retain(|t| seen.insert(*t));
    };
    dedup(&mut a);
    dedup(&mut b);
    ([a, b], region)
}

/// Whether point `q` (frame of `other`) lies ON the other mesh's surface (within round-off):
/// a boundary point of the overlap, inside neither — the flood neither counts nor passes it
/// (every triangle through it touches the other surface, so it is a seed itself).
fn on_surface(other: &CollisionMesh, q: V) -> bool {
    other.point_distance(q, 2.0 * PLANE_EPS) <= PLANE_EPS
}

/// The region (frame of `a`) that holds all of the overlap `a ∩ b` reached from the
/// crossings (and the degenerate-contact `seeds`, when given): the boxes of those triangles
/// ([`flood_seeds`]) and every surface vertex of either mesh inside the other (flooded from
/// them — the boundary of the overlap is made of exactly those surfaces; with `seeds`, a
/// vertex ON the other surface is a boundary point, not passed on). `None` when it cannot
/// be bounded (the flood was cut short, a side undecided, an overlap with nothing to start
/// from).
fn overlap_region(
    ma: &CollisionMesh,
    mb: &CollisionMesh,
    rel: &Transform,
    inv: &Transform,
    xs: &[Crossing],
    seeds: Option<&Seeds>,
) -> Option<Aabb> {
    let seeded = seeds.is_some_and(|s| !s.a.is_empty() || !s.b.is_empty());
    if (xs.is_empty() && !seeded) || xs.len() >= MAX_CROSSINGS {
        return None;
    }
    let (from, mut region) = flood_seeds(ma, mb, rel, xs, seeds);
    for on_a in [true, false] {
        let (me, other, to_other) = if on_a { (ma, mb, inv) } else { (mb, ma, rel) };
        let mut seen: BTreeSet<u32> = BTreeSet::new();
        let mut queue: VecDeque<u32> = VecDeque::new();
        for &t in &from[usize::from(!on_a)] {
            for &v in &me.tris[t as usize] {
                if seen.insert(v) {
                    queue.push_back(v);
                }
            }
        }
        let mut visited = 0usize;
        while let Some(v) = queue.pop_front() {
            visited += 1;
            if visited > MAX_FLOOD {
                return None;
            }
            let p = me.verts[v as usize];
            let q = to_other.apply(p);
            if (seeds.is_some() && on_surface(other, q)) || !other.inside(q)? {
                continue;
            }
            region.grow(if on_a { p } else { rel.apply(p) });
            let (s, e) = (
                me.vt_off[v as usize] as usize,
                me.vt_off[v as usize + 1] as usize,
            );
            for &t in &me.vt[s..e] {
                for &w in &me.tris[t as usize] {
                    if seen.insert(w) {
                        queue.push_back(w);
                    }
                }
            }
        }
    }
    Some(clip_to_both(ma, mb, rel, &region))
}

/// `region` (frame of `a`) clipped to both meshes' boxes: the overlap lies inside both.
fn clip_to_both(ma: &CollisionMesh, mb: &CollisionMesh, rel: &Transform, region: &Aabb) -> Aabb {
    let bb = mb.bb.moved(rel);
    Aabb {
        min: std::array::from_fn(|k| region.min[k].max(ma.bb.min[k]).max(bb.min[k])),
        max: std::array::from_fn(|k| region.max[k].min(ma.bb.max[k]).min(bb.max[k])),
    }
}

/// The volume of a box; `0` for an empty (inverted) one.
fn box_volume(b: &Aabb) -> f64 {
    (0..3).map(|k| (b.max[k] - b.min[k]).max(0.0)).product()
}

/// An ESTIMATE of the volume of `a ∩ b` (the meshes) over a region (frame of `a`, clipped,
/// e.g. the [`overlap_region`]) already known to hold all of it: parallel rays along its
/// thinnest axis, each adding its length inside both meshes × its cell. Not a bound — it
/// may only call a far larger overlap a collision ([`real_overlap_bound`] passes a pose).
/// `None` when too many rays graze an edge.
fn estimate_in(
    ma: &CollisionMesh,
    mb: &CollisionMesh,
    inv: &Transform,
    region: &Aabb,
) -> Option<f64> {
    let region = *region;
    let ext: V = std::array::from_fn(|k| region.max[k] - region.min[k]);
    if ext.iter().any(|&e| e.is_nan() || e <= 0.0) {
        return Some(0.0);
    }
    let k = if ext[0] <= ext[1] && ext[0] <= ext[2] {
        0
    } else if ext[1] <= ext[2] {
        1
    } else {
        2
    };
    let (u, w) = ((k + 1) % 3, (k + 2) % 3);
    let h = (ext[u] * ext[w] / ESTIMATE_RAYS as f64).sqrt();
    let nu = ((ext[u] / h).ceil() as usize).clamp(1, ESTIMATE_RAYS);
    let nw = ((ext[w] / h).ceil() as usize).clamp(1, ESTIMATE_RAYS);
    let (du, dw) = (ext[u] / nu as f64, ext[w] / nw as f64);
    let mut d: V = [0.0; 3];
    d[k] = 1.0;
    let db = inv.apply_dir(d);
    let (mut total, mut valid, mut grazed) = (0.0_f64, 0usize, 0usize);
    for i in 0..nu {
        for j in 0..nw {
            let mut o: V = [0.0; 3];
            o[k] = region.min[k];
            o[u] = region.min[u] + (i as f64 + 0.5) * du;
            o[w] = region.min[w] + (j as f64 + 0.5) * dw;
            let (Some(ta), Some(tb)) = (ma.line_inside(o, d), mb.line_inside(inv.apply(o), db))
            else {
                grazed += 1;
                continue;
            };
            valid += 1;
            // Both lines share the parameter (a rigid map keeps lengths): intersect the
            // inside intervals, clipped to the region.
            let mut len = 0.0;
            for a in &ta {
                for b in &tb {
                    let lo = a[0].max(b[0]).max(0.0);
                    let hi = a[1].min(b[1]).min(ext[k]);
                    if hi > lo {
                        len += hi - lo;
                    }
                }
            }
            total += len;
        }
    }
    if valid == 0 || grazed * 20 > nu * nw {
        return None;
    }
    // Grazing rays are left out: scale up to the full grid (a mean over the valid ones).
    Some(total * du * dw * (nu * nw) as f64 / valid as f64)
}

/// The verdict on one pose of two meshes (see the module docs).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Verdict {
    /// The REAL solids are apart by at least this distance (mm): the meshes' gap (the
    /// query's cap when farther) minus both meshes' deviations.
    Apart(f64),
    /// In contact within [`CONTACT_TOLERANCE_MM`].
    Touch,
    /// Proven overlap above the allowance.
    Collide,
    /// Deeper than the contact band, but not proven above the allowance: decide exactly.
    Unsure,
}

/// A deep point of one mesh's surface inside the other: the point (frame of `a`), the
/// outward normal of the surface it lies on (frame of `a`) and its depth.
#[derive(Clone, Copy, Debug)]
struct Deep {
    p: V,
    n: V,
    depth: f64,
}

/// Judge `a` against `b` at their poses (see the module docs). `allowance` is the overlap
/// volume (mm³) still accepted; `cap` bounds the distance reported for an
/// [`Verdict::Apart`] pair.
pub fn judge(a: &MeshInstance, b: &MeshInstance, allowance: f64, cap: f64) -> Verdict {
    judge_overlap(a, b, allowance, cap).0
}

/// [`judge`], with the PROVEN bound (mm³) of the real solids' common volume that passed a
/// [`Verdict::Touch`] (at most the allowance; `0` for any other verdict).
pub fn judge_overlap(
    a: &MeshInstance,
    b: &MeshInstance,
    allowance: f64,
    cap: f64,
) -> (Verdict, f64) {
    let mut touch = 0.0;
    let v = match judge_inner(a, b, allowance, cap, Ask::Verdict, &mut touch) {
        Quick::Done(v) => v,
        // (Only a quick question is answered by a depth.)
        Quick::Deep(_) => Verdict::Unsure,
    };
    stats::bump(match v {
        Verdict::Apart(_) => &stats::APART,
        Verdict::Touch => &stats::TOUCH,
        Verdict::Collide => &stats::COLLIDE,
        Verdict::Unsure => &stats::UNSURE,
    });
    (v, if v == Verdict::Touch { touch } else { 0.0 })
}

/// The plane a moving body rests on a still one in, as `(n, c)` in the world frame of the
/// instances, `n` the still mesh's outward normal there and `n · x = c` the plane. Of the still
/// mesh's triangles within both deviations of the moving mesh (its contact), grouped by plane:
/// the plane the moving body lies FLUSH in — the moving mesh has near triangles there too,
/// facing the other way within both deviations (a key on its tunnel's floor) — holding the
/// most area of both bodies (the smaller of their near areas in it); without one, the plane
/// holding the most of the still body's near area (a shoulder's cylinder resting on a support
/// touches it in a line only). So a plane that meets the moving body along an edge only (a
/// slot's tall wall under a key spanning the slot) never beats one it lies flush in, however
/// large its triangles. Planes in `exclude` (world `(n, c)`, the same within `1e-6` per normal
/// component and `1e-3` mm: the planes a contact split already cut at, whose cut faces lie a
/// hair off the faces they were cut at) are never picked. `None` when nothing else of the
/// still mesh is that near (or the near triangle pairs are too many to enumerate). The plane
/// only chooses WHERE a contact split cuts: the split's certificate holds at any plane.
pub fn contact_plane(
    moving: &MeshInstance,
    still: &MeshInstance,
    exclude: &[([f64; 3], f64)],
) -> Option<([f64; 3], f64)> {
    let rel = still.pose.inverse().compose(&moving.pose); // moving's frame → still's frame
    let (ms, mm) = (&*still.mesh, &*moving.mesh);
    let reach = ms.deviation + mm.deviation + PLANE_EPS;
    let near = near_triangles(ms, mm, &rel, reach)?;
    let area = |tri: [V; 3]| 0.5 * norm2(cross(sub(tri[1], tri[0]), sub(tri[2], tri[0]))).sqrt();
    // Into the world frame.
    let world = |n: V, off: f64| {
        let nw = still.pose.apply_dir(n);
        let p = still.pose.apply(scale(n, off));
        (nw, dot(nw, p))
    };
    // The near triangles grouped by their plane (normal and offset, in the still mesh's
    // frame), in triangle order: the still body's near area there, the moving body's flush in it.
    let mut planes: Vec<(V, f64, f64, f64)> = Vec::new();
    for t in (0..ms.tris.len()).filter(|&t| near[t]) {
        let (n, tri) = (ms.normals[t], ms.tri(t as u32));
        let off = dot(n, tri[0]);
        match planes
            .iter_mut()
            .find(|(m, o, _, _)| dot(*m, n) > 1.0 - 1e-9 && (*o - off).abs() <= PLANE_EPS)
        {
            Some(p) => p.2 += area(tri),
            None => planes.push((n, off, area(tri), 0.0)),
        }
    }
    planes.retain(|&(n, off, _, _)| {
        let (nw, c) = world(n, off);
        !exclude
            .iter()
            .any(|(m, k)| (0..3).all(|i| (nw[i] - m[i]).abs() <= 1e-6) && (c - k).abs() <= 1e-3)
    });
    // The moving mesh's near triangles that face a plane's normal the other way and lie in it
    // (within both deviations): the area the moving body lies flush in there. Too many near
    // triangle pairs to enumerate: no plane is known flush.
    if !planes.is_empty() {
        if let Some(near_m) = near_triangles(mm, ms, &rel.inverse(), reach) {
            for t in (0..mm.tris.len()).filter(|&t| near_m[t]) {
                let tri = moved_tri(&rel, mm.tri(t as u32));
                let n = rel.apply_dir(mm.normals[t]);
                if let Some(p) = planes.iter_mut().find(|(m, o, _, _)| {
                    dot(*m, n) < -1.0 + 1e-6 && tri.iter().all(|&v| (dot(*m, v) - o).abs() <= reach)
                }) {
                    p.3 += area(tri);
                }
            }
        }
    }
    // Flush planes first, by the area of both bodies there; then by the still body's area.
    let rank = |p: &(V, f64, f64, f64)| (p.3 > 0.0, if p.3 > 0.0 { p.2.min(p.3) } else { p.2 });
    let (n, off, _, _) = planes
        .into_iter()
        .fold(None, |best: Option<(V, f64, f64, f64)>, p| match best {
            Some(b) if rank(&b) >= rank(&p) => Some(b),
            _ => Some(p),
        })?;
    Some(world(n, off))
}

/// Which triangles of `ma` lie within `reach` mm of `mb` (placed in `ma`'s frame by `rel`):
/// a dual BVH descent; `None` when the near triangle pairs are too many to enumerate.
fn near_triangles(
    ma: &CollisionMesh,
    mb: &CollisionMesh,
    rel: &Transform,
    reach: f64,
) -> Option<Vec<bool>> {
    let r2 = reach * reach;
    let mut near = vec![false; ma.tris.len()];
    let mut tested = 0usize;
    let mut stack: Vec<(u32, u32)> = vec![(0, 0)];
    while let Some((ia, ib)) = stack.pop() {
        let na = ma.bvh.nodes[ia as usize];
        let nb = mb.bvh.nodes[ib as usize];
        let bbb = nb.bb.moved(rel);
        if na.bb.dist2(&bbb) > r2 {
            continue;
        }
        match (na.count > 0, nb.count > 0) {
            (true, true) => {
                for &tb in &mb.bvh.idx[nb.start as usize..(nb.start + nb.count) as usize] {
                    let tbw = moved_tri(rel, mb.tri(tb));
                    for &ta in &ma.bvh.idx[na.start as usize..(na.start + na.count) as usize] {
                        if near[ta as usize] {
                            continue;
                        }
                        tested += 1;
                        if tested > MAX_BAND_PAIRS {
                            return None;
                        }
                        if tri_tri_dist2(&ma.tri(ta), &tbw) <= r2 {
                            near[ta as usize] = true;
                        }
                    }
                }
            }
            (a_leaf, b_leaf) => {
                if !a_leaf && (b_leaf || na.bb.surface() >= bbb.surface()) {
                    stack.push((na.start, ib));
                    stack.push((na.start + 1, ib));
                } else {
                    stack.push((ia, nb.start));
                    stack.push((ia, nb.start + 1));
                }
            }
        }
    }
    Some(near)
}

/// A bound (mm²) on the area of the REAL surface of `a` within `reach` mm of the real solid
/// `b`: the area of `a`'s triangles within `reach` plus both deviations of `b`'s, doubled (a
/// curved surface meshed within its deviation has about its mesh's area). `None` when the
/// near triangle pairs are too many to enumerate.
pub fn near_area(a: &MeshInstance, b: &MeshInstance, reach: f64) -> Option<f64> {
    let rel = a.pose.inverse().compose(&b.pose); // b's frame → a's frame
    let ma = &*a.mesh;
    let near = near_triangles(
        ma,
        &b.mesh,
        &rel,
        reach.max(0.0) + ma.deviation + b.mesh.deviation + PLANE_EPS,
    )?;
    let area: f64 = (0..ma.tris.len())
        .filter(|&t| near[t])
        .map(|t| {
            let [p, q, s] = ma.tri(t as u32);
            0.5 * norm2(cross(sub(q, p), sub(s, p))).sqrt()
        })
        .sum();
    Some(2.0 * area)
}

/// A pose judged by [`judge_quick`]: decided, or deeper than the contact band with the
/// proof of an overlap not yet tried.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Quick {
    /// What [`judge`] says (an apart pose, a contact, or undecided without depth).
    Done(Verdict),
    /// One surface reaches about this deep (mm) into the other: [`judge`] would now try to
    /// prove an overlap above the allowance. A sweep proves its deepest pose first.
    Deep(f64),
}

/// The factor by which [`judge_quick`]'s reported gap may undershoot the true one
/// ([`Verdict::Apart`] is then a lower bound within `1 +` this).
pub const QUICK_DISTANCE_SLACK: f64 = 1.0;

/// The verdict alone (no distance needed): [`judge_quick`], and [`judge`] only for a pose
/// deeper than the contact band. [`Verdict::Apart`] carries the quick lower bound.
pub fn judge_verdict(a: &MeshInstance, b: &MeshInstance, allowance: f64, cap: f64) -> Verdict {
    match judge_quick(a, b, allowance, cap) {
        Quick::Done(v) => v,
        Quick::Deep(_) => judge(a, b, allowance, cap),
    }
}

/// [`judge`] without the proof of an overlap: a pose deeper than the contact band comes
/// back as [`Quick::Deep`] with how deep it reaches, so a sweep certifies only its deepest
/// poses ([`judge`] on them) instead of every one. Its [`Verdict::Apart`] distance is a
/// lower bound within a factor `1 + `[`QUICK_DISTANCE_SLACK`] of the gap.
pub fn judge_quick(a: &MeshInstance, b: &MeshInstance, allowance: f64, cap: f64) -> Quick {
    let q = judge_inner(a, b, allowance, cap, Ask::Quick, &mut 0.0);
    match q {
        Quick::Done(v) => stats::bump(match v {
            Verdict::Apart(_) => &stats::APART,
            Verdict::Touch => &stats::TOUCH,
            Verdict::Collide => &stats::COLLIDE,
            Verdict::Unsure => &stats::UNSURE,
        }),
        Quick::Deep(_) => stats::bump(&stats::DEEP),
    }
    q
}

/// Whether the REAL solids PROVABLY share more than `allowance` (mm³): only a certificate
/// (disjoint balls inside both, or a whole component), never the volume ESTIMATE that may
/// also make a pose a [`Verdict::Collide`] — for a caller to whom an overlap is the proof it
/// is after (the joint cross-check: a lifted ball held by its socket). `false` proves
/// nothing.
pub fn proves_overlap(a: &MeshInstance, b: &MeshInstance, allowance: f64) -> bool {
    judge_inner(a, b, allowance, 1.0, Ask::Proof, &mut 0.0) == Quick::Done(Verdict::Collide)
}

/// At most this many boxes and triangle pieces are measured by one [`clear_of_region`].
const MAX_REGION_PROBES: usize = 400_000;

/// Whether the REAL solid of `a` PROVABLY keeps more than `margin` (mm) from a CONNECTED
/// region of the world: `distance(p)` is a lower bound of the distance of the world point `p`
/// from the region, `witness` a point of the region. `false` proves nothing.
///
/// Every point of a ball about `c` of radius `ρ` is at least `distance(c) − ρ` from the region:
/// a box of the mesh's hierarchy, or a triangle, is clear when that exceeds the margin and the
/// mesh's deviation — a triangle that is not is halved across its longest edge, until its
/// centre itself is too near. With the whole surface clear, the region (connected) lies wholly
/// inside or wholly outside the solid, and the witness tells which.
pub fn clear_of_region(
    a: &MeshInstance,
    margin: f64,
    witness: V,
    distance: impl Fn(V) -> f64,
) -> bool {
    let m = &*a.mesh;
    let need = margin + m.deviation;
    let mut probes = 0usize;
    let mut nodes = vec![0u32];
    while let Some(ni) = nodes.pop() {
        let node = m.bvh.nodes[ni as usize];
        let centre = scale(add(node.bb.min, node.bb.max), 0.5);
        let rho = 0.5 * norm2(sub(node.bb.max, node.bb.min)).sqrt();
        probes += 1;
        if distance(a.pose.apply(centre)) - rho > need {
            continue;
        }
        if node.count == 0 {
            nodes.extend([node.start, node.start + 1]);
            continue;
        }
        let mut pieces: Vec<[V; 3]> = m.bvh.idx
            [node.start as usize..(node.start + node.count) as usize]
            .iter()
            .map(|&t| m.tri(t))
            .collect();
        while let Some([p, q, s]) = pieces.pop() {
            probes += 1;
            let centre = scale(add(add(p, q), s), 1.0 / 3.0);
            let rho = [p, q, s]
                .map(|v| norm2(sub(v, centre)))
                .into_iter()
                .fold(0.0, f64::max)
                .sqrt();
            let d = distance(a.pose.apply(centre));
            if d - rho > need {
                continue;
            }
            // (An undefined distance proves nothing either.)
            if d.is_nan() || d <= need || probes > MAX_REGION_PROBES {
                return false;
            }
            pieces.extend(halved([p, q, s]));
        }
    }
    m.inside(a.pose.inverse().apply(witness)) == Some(false)
}

/// A triangle halved across its longest edge.
pub(crate) fn halved([p, q, s]: [V; 3]) -> [[V; 3]; 2] {
    let (pq, qs, sp) = (norm2(sub(p, q)), norm2(sub(q, s)), norm2(sub(s, p)));
    let [u, v, tip] = if pq >= qs && pq >= sp {
        [p, q, s]
    } else if qs >= sp {
        [q, s, p]
    } else {
        [s, p, q]
    };
    let mid = scale(add(u, v), 0.5);
    [[u, mid, tip], [mid, v, tip]]
}

/// Whether every connected piece of the REAL solid of `a` PROVABLY has a point outside that of
/// `b`: where the two surfaces are apart, `a` and `b` then share nothing. `false` proves nothing.
///
/// A piece's outer shell is a component of the mesh. A vertex of it is within `a`'s deviation of
/// a real point of the piece, and one farther than both deviations from `b`'s mesh lies on the
/// same side of `b`'s real surface as that point, and on the side `b`'s mesh says.
pub fn starts_outside(a: &MeshInstance, b: &MeshInstance) -> bool {
    let (ma, mb) = (&*a.mesh, &*b.mesh);
    let rel = b.pose.inverse().compose(&a.pose);
    let band = ma.deviation + mb.deviation;
    ma.comps.iter().all(|comp| {
        comp.reps.iter().any(|&v| {
            let p = rel.apply(ma.verts[v as usize]);
            mb.inside(p) == Some(false) && mb.point_distance(p, f64::INFINITY) > band
        })
    })
}

/// What a caller of [`judge_inner`] wants to know.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Ask {
    /// [`judge_quick`]: no proof of an overlap tried.
    Quick,
    /// [`judge`]: the whole verdict.
    Verdict,
    /// [`proves_overlap`]: a [`Verdict::Collide`] by proof alone.
    Proof,
}

fn judge_inner(
    a: &MeshInstance,
    b: &MeshInstance,
    allowance: f64,
    cap: f64,
    ask: Ask,
    touch: &mut f64,
) -> Quick {
    use Quick::Done;
    let quick = ask == Ask::Quick;
    let rel = a.pose.inverse().compose(&b.pose); // b's frame → a's frame
    let ma = &*a.mesh;
    let mb = &*b.mesh;
    let tol = CONTACT_TOLERANCE_MM;
    // The quick judgement needs only a lower bound of the gap (it certifies the poses
    // within it); the full one reports a true distance.
    let d = mesh_distance(
        ma,
        mb,
        &rel,
        cap.max(0.0),
        if quick { QUICK_DISTANCE_SLACK } else { 0.0 },
    );
    let inv = rel.inverse(); // a's frame → b's frame
    let bbox_b_in_a = mb.bb.moved(&rel);
    let bbox_a_in_b = ma.bb.moved(&inv);
    let mut deep: Vec<Deep> = Vec::new();
    // Whole components inside the other mesh, and the most of what one of them PROVABLY shares
    // with it: only while the surfaces keep apart by more than round-off. In contact, a
    // component that no triangle crosses may still leave the other body where its edges end
    // exactly on that one's surface.
    let mut contained = false;
    let mut contained_volume = 0.0_f64;
    // What a shell encloses is not all material: the voids of either body may lie in it.
    // (All of them are taken off, wherever they are: too much never proves too much.)
    let band = ma.deviation + mb.deviation;
    let voids: f64 = (ma.comps.iter().chain(&mb.comps))
        .filter(|c| c.volume < 0.0)
        .map(|c| c.volume.abs() + c.area * band)
        .sum();
    let mut unknown = false;
    let (xs, cofaces) = if d > 0.0 {
        (Vec::new(), Vec::new())
    } else {
        let c = crossings(ma, mb, &rel, false);
        (c.xs, c.cofaces)
    };
    let crossed_a: BTreeSet<u32> = xs.iter().map(|x| ma.tri_comp[x.ta as usize]).collect();
    let crossed_b: BTreeSet<u32> = xs.iter().map(|x| mb.tri_comp[x.tb as usize]).collect();
    // Components: a's in b, then b's in a.
    for (on_a, me, other, to_other, other_box, crossed) in [
        (true, ma, mb, &inv, &bbox_b_in_a, &crossed_a),
        (false, mb, ma, &rel, &bbox_a_in_b, &crossed_b),
    ] {
        for (ci, comp) in me.comps.iter().enumerate() {
            // A component can lie inside the other mesh only within its box; one that
            // crosses the other surface is flooded instead.
            let within = (0..3)
                .all(|k| comp.bb.min[k] >= other_box.min[k] && comp.bb.max[k] <= other_box.max[k]);
            if !within || crossed.contains(&(ci as u32)) {
                continue;
            }
            // Whether some representative decided the side (inside or outside, beyond the
            // band). A component whose every representative lies within the band of the
            // other surface (a part nested inside another with a gap of a few hundredths)
            // is undecided: inside or outside, the mesh cannot tell — the kernel decides.
            let mut decided = false;
            for &v in &comp.reps {
                let p = me.verts[v as usize];
                let q = to_other.apply(p);
                // A point on (or within the band of) the other surface decides nothing.
                let depth = other.point_distance(q, f64::INFINITY);
                if depth <= tol {
                    continue;
                }
                match other.inside(q) {
                    Some(true) => {
                        decided = true;
                        {
                            // In a's frame: a's own point, or b's point carried over.
                            let (pa, na) = if on_a {
                                (p, me.vnormals[v as usize])
                            } else {
                                (q, rel.apply_dir(me.vnormals[v as usize]))
                            };
                            deep.push(Deep {
                                p: pa,
                                n: na,
                                depth,
                            });
                            if !crossed.contains(&(ci as u32)) && comp.volume > 0.0 {
                                contained = true;
                                if d > PLANE_EPS {
                                    contained_volume = contained_volume
                                        .max(comp.volume - comp.area * band - voids);
                                }
                            }
                            break;
                        }
                    }
                    Some(false) => decided = true,
                    None => unknown = true,
                }
            }
            if !decided {
                unknown = true;
            }
        }
    }
    let depth_of = |deep: &[Deep], extra: f64| deep.iter().map(|x| x.depth).fold(extra, f64::max);
    if d > 0.0 {
        if deep.is_empty() {
            if unknown {
                unsure_note(|| format!("apart by {d:.4} but a component's side is undecided"));
                return Done(Verdict::Unsure);
            }
            // Each mesh lies within its deviation of the real surface, so the real solids
            // are at least `d − (dev_a + dev_b)` apart — and only a gap wider than both
            // proves them apart at all: two nearly tangent cylinders have disjoint
            // inscribed meshes while their real surfaces overlap, by a volume that grows
            // with their length. A closer pair is the kernel's.
            if d <= band {
                unsure_note(|| {
                    format!("meshes apart by {d:.5}, within the deviation band {band:.5}")
                });
                return Done(Verdict::Unsure);
            }
            return Done(Verdict::Apart(d - band));
        }
        if quick && contained_volume <= allowance {
            return Quick::Deep(depth_of(&deep, 0.0));
        }
        return Done(certify(
            ma,
            mb,
            &inv,
            &deep,
            &[],
            &[],
            allowance,
            contained_volume,
        ));
    }
    // Contact or crossing: how deep does either surface reach into the other?
    let mut deepest_local = 0.0_f64;
    for x in &xs {
        deepest_local = deepest_local.max(x.dab.min(x.dba));
    }
    let mut region = Aabb::EMPTY;
    let flood_unknown = flood(
        ma,
        mb,
        &rel,
        &inv,
        &xs,
        None,
        tol,
        if quick { 1 } else { 16 },
        &mut deep,
        &mut region,
    );
    if (xs.len() >= MAX_CROSSINGS || flood_unknown || unknown)
        && deep.is_empty()
        && deepest_local <= tol
        && cofaces.is_empty()
    {
        unsure_note(|| {
            format!(
                "contact: {} crossings (cap {}), flood undecided {flood_unknown}, side undecided {unknown}",
                xs.len(),
                MAX_CROSSINGS
            )
        });
        return Done(Verdict::Unsure);
    }
    let shallow = deep.is_empty() && deepest_local <= tol && cofaces.is_empty();
    if shallow && ask == Ask::Proof {
        return Done(Verdict::Unsure); // nothing deep enough to prove an overlap from
    }
    if shallow && !unknown && !flood_unknown {
        // Nothing reaches deeper than the band — but two near-coincident bodies (two
        // spheres a hundredth apart) cross only within the band too, and overlap almost
        // wholly. The flood ran to its end, so its region holds all of the meshes' overlap
        // reached from a crossing: a contact only when the PROVEN bound of the real overlap
        // is within the allowance — over the region of the degenerate contacts too
        // ([`degenerate_region`]); a far larger ESTIMATE is a collision, anything else the
        // kernel's.
        //
        // A pose the mesh-wide band leaves to the kernel may still be a contact on the face
        // bands ([`fine_touch`]: a flat face resting on a flat face) — asked only where the
        // verdict would be UNSURE, so every other verdict stands as before.
        let crossed = if xs.is_empty() { Aabb::EMPTY } else { region };
        let crossed = clip_to_both(ma, mb, &rel, &crossed);
        let bound = real_overlap_bound(ma, mb, &rel, &crossed);
        let mut seeded: Option<Aabb> = None;
        let region = if bound <= allowance {
            match degenerate_region(ma, mb, &rel, &inv, &xs) {
                Degenerate::None => {
                    *touch = bound;
                    return Done(Verdict::Touch);
                }
                Degenerate::Region(region) => {
                    let bound = real_overlap_bound(ma, mb, &rel, &region);
                    if bound <= allowance {
                        *touch = bound;
                        return Done(Verdict::Touch);
                    }
                    seeded = Some(region);
                    region
                }
                Degenerate::Unbounded => return Done(Verdict::Unsure),
            }
        } else if xs.is_empty() {
            if let Some(v) = fine_touch(ma, mb, &rel, &inv, &xs, &crossed, None, allowance) {
                *touch = v;
                return Done(Verdict::Touch);
            }
            unsure_note(|| {
                format!("contact without a crossing, real overlap bound {bound:.4} mm³ over {allowance} mm³")
            });
            return Done(Verdict::Unsure);
        } else {
            crossed
        };
        return Done(match estimate_in(ma, mb, &inv, &region) {
            Some(est)
                if est
                    > ESTIMATE_MARGIN * (allowance + crate::discharge::NEAR_BOUNDARY_EPSILON) =>
            {
                stats::bump(&stats::ESTIMATED);
                Verdict::Collide
            }
            est => {
                if let Some(v) = fine_touch(
                    ma,
                    mb,
                    &rel,
                    &inv,
                    &xs,
                    &crossed,
                    seeded.as_ref(),
                    allowance,
                ) {
                    *touch = v;
                    return Done(Verdict::Touch);
                }
                unsure_note(|| {
                    format!("shallow contact, estimate {est:?} mm³, bound {bound:.4} mm³, allowance {allowance} mm³")
                });
                Verdict::Unsure
            }
        });
    }
    if quick {
        let coface_depth = if cofaces.is_empty() { 0.0 } else { 1.0 };
        return Quick::Deep(depth_of(&deep, deepest_local.max(coface_depth)));
    }
    let wedges: Vec<&Crossing> = xs.iter().filter(|x| x.dab.min(x.dba) > tol).collect();
    let v = certify(
        ma,
        mb,
        &inv,
        &deep,
        &wedges,
        &cofaces,
        allowance,
        contained_volume,
    );
    // (The overlap's region below is sought from the crossings: a component that lies wholly
    // inside is the kernel's.)
    if v != Verdict::Unsure || !cofaces.is_empty() || contained || ask == Ask::Proof {
        return Done(v);
    }
    // No proof either way. The overlap's region (when it can be bounded) passes the pose
    // only by the PROVEN bound of the real overlap; an ESTIMATED overlap volume far above
    // the allowance (a wide, thin overlap — a thread sitting in its proxy, a grazing
    // scrape) is a collision; anything else is the kernel's. The region covers the
    // crossing surfaces only: a component whose side is undecided may add to it, so then
    // it never passes.
    let Some(mut region) = overlap_region(ma, mb, &rel, &inv, &xs, None) else {
        unsure_note(|| "deep contact, the overlap region cannot be bounded".to_string());
        return Done(Verdict::Unsure);
    };
    let crossed = region;
    let mut seeded: Option<Aabb> = None;
    let bound = if unknown {
        f64::INFINITY
    } else {
        real_overlap_bound(ma, mb, &rel, &region)
    };
    if bound <= allowance {
        // A contact only once the degenerate contacts' region is within the bound too.
        match degenerate_region(ma, mb, &rel, &inv, &xs) {
            Degenerate::None => {
                *touch = bound;
                return Done(Verdict::Touch);
            }
            Degenerate::Region(more) => {
                region = more;
                seeded = Some(more);
                let bound = real_overlap_bound(ma, mb, &rel, &region);
                if bound <= allowance {
                    *touch = bound;
                    return Done(Verdict::Touch);
                }
            }
            Degenerate::Unbounded => return Done(Verdict::Unsure),
        }
    }
    match estimate_in(ma, mb, &inv, &region) {
        Some(est)
            if est > ESTIMATE_MARGIN * (allowance + crate::discharge::NEAR_BOUNDARY_EPSILON) =>
        {
            stats::bump(&stats::ESTIMATED);
            Done(Verdict::Collide)
        }
        est => {
            // (A component whose side is undecided may add to the region: never passed.)
            if !unknown {
                if let Some(v) = fine_touch(
                    ma,
                    mb,
                    &rel,
                    &inv,
                    &xs,
                    &crossed,
                    seeded.as_ref(),
                    allowance,
                ) {
                    *touch = v;
                    return Done(Verdict::Touch);
                }
            }
            unsure_note(|| {
                format!("estimate {est:?} mm³, bound {bound:.4} mm³, allowance {allowance} mm³")
            });
            Done(Verdict::Unsure)
        }
    }
}

/// The CONTACT certificate on the face bands ([`FaceBand`], [`fine_overlap_bound`]) of a pose
/// the mesh-wide band leaves to the kernel: the proven bound over `crossed` (frame of `a`,
/// clipped: the region holding all of the meshes' overlap reached from the crossings) within
/// `allowance`, and — as for every contact ([`degenerate_region`]) — over the region the
/// degenerate contacts add (`seeded` when already flooded) too. That bound, or `None` (no
/// face bands on both meshes, a bound above the allowance, degenerate contacts that cannot be
/// bounded, or real bodies not proven to touch).
///
/// A contact here is the kernel's reading of the pose too, never an apart one: the REAL
/// bodies provably come within [`REAL_CONTACT_MM`] of each other ([`real_contact`]) — below
/// any separation a caller reads as apart (the motion check's `1e-6` mm) — so the kernel
/// measures their common volume, a contact by the bound (the real overlap is at most the
/// bound, which keeps clear of the allowance by twice the motion check's knife-edge margin,
/// [`crate::discharge::NEAR_BOUNDARY_EPSILON`]). Meshes that touch while the real bodies may
/// not (a chord of a bore standing out of its wall; two flat faces meeting only at their
/// edges) stay the kernel's.
#[allow(clippy::too_many_arguments)]
fn fine_touch(
    ma: &CollisionMesh,
    mb: &CollisionMesh,
    rel: &Transform,
    inv: &Transform,
    xs: &[Crossing],
    crossed: &Aabb,
    seeded: Option<&Aabb>,
    allowance: f64,
) -> Option<f64> {
    if !(ma.has_bands() && mb.has_bands()) {
        return None;
    }
    let within = |bound: f64| bound <= allowance - 2.0 * crate::discharge::NEAR_BOUNDARY_EPSILON;
    let bound = fine_overlap_bound(ma, mb, rel, crossed);
    if !within(bound) {
        return None;
    }
    let region = match seeded {
        Some(r) => Some(*r),
        None => match degenerate_region(ma, mb, rel, inv, xs) {
            Degenerate::None => None,
            Degenerate::Region(r) => Some(r),
            Degenerate::Unbounded => return None,
        },
    };
    let bound = match region {
        None => bound,
        Some(region) => fine_overlap_bound(ma, mb, rel, &region),
    };
    (within(bound) && real_contact(ma, mb, rel)).then_some(bound)
}

/// How near (mm) the REAL bodies must provably come for a contact on the face bands
/// ([`fine_touch`]): the kernel's own point tolerance (`Precision::Confusion`), a tenth of the
/// separation above which a caller reads two bodies as apart (the motion check's and the
/// collision table's `1e-6` mm).
const REAL_CONTACT_MM: f64 = 1.0e-7;

/// Whether the REAL bodies of `ma` and `mb` (`rel`: `mb`'s frame → `ma`'s) provably come
/// within [`REAL_CONTACT_MM`] of each other: two triangles of planar faces with a band
/// ([`FaceBand`]) lying flush — `tb` within `g` of `ta`'s plane — with a point `x` of `ta`
/// over a point `x'` of `tb` (`|x − x'| ≤ g`, `x` the projection of `x'` onto `ta`'s plane)
/// deeper inside both triangles than their faces' `inplane + tol + normal`, and
/// `normal_a + normal_b + g` within [`REAL_CONTACT_MM`].
///
/// Why that is a real contact: `x` lies farther than `inplane + tol` from the boundary of its
/// face's triangles (a point of a triangle is at least as far from the boundary of the region
/// the face's triangles tile — they never fold, `planar_face_bound` — as from the triangle's
/// own edges). The real face's boundary loops lie within `inplane + tol` of the triangles'
/// (the edge polygons against their edges): the straight-line homotopy taking each real edge
/// point to its nearest polygon point never passes `x`, so `x` has the same winding number
/// for both loops — inside the triangles' region, so inside the real face's. The real face
/// lies within `normal` of the plane over all of its region, the triangles too, so the real
/// face has a point within `normal_a` of `x`; likewise within `normal_b` of `x'` (projecting
/// onto `ta`'s plane moves no point farther from `tb`'s edges: `x` deep inside `tb`'s
/// projection is as deep inside `tb`). The real faces — and the bodies — are then within
/// `normal_a + g + normal_b`. (The faces' `normal`, a few ulps for a true plane, also absorbs
/// the slight tilt of a triangle against its face's plane in the in-plane margins.) At most
/// [`MAX_BAND_PAIRS`] triangle pairs are tried: past that, not proven.
fn real_contact(ma: &CollisionMesh, mb: &CollisionMesh, rel: &Transform) -> bool {
    let reach2 = REAL_CONTACT_MM * REAL_CONTACT_MM;
    let mut tested = 0usize;
    let mut stack: Vec<(u32, u32)> = vec![(0, 0)];
    while let Some((ia, ib)) = stack.pop() {
        let na = ma.bvh.nodes[ia as usize];
        let nb = mb.bvh.nodes[ib as usize];
        let bbb = nb.bb.moved(rel);
        if na.bb.dist2(&bbb) > reach2 {
            continue;
        }
        match (na.count > 0, nb.count > 0) {
            (true, true) => {
                for &tb in &mb.bvh.idx[nb.start as usize..(nb.start + nb.count) as usize] {
                    let Some(band_b) = mb.bands.get(mb.tri_band[tb as usize] as usize) else {
                        continue;
                    };
                    let tbw = moved_tri(rel, mb.tri(tb));
                    for &ta in &ma.bvh.idx[na.start as usize..(na.start + na.count) as usize] {
                        let Some(band_a) = ma.bands.get(ma.tri_band[ta as usize] as usize) else {
                            continue;
                        };
                        tested += 1;
                        if tested > MAX_BAND_PAIRS {
                            return false;
                        }
                        if flush_inside(&ma.tri(ta), ma.normals[ta as usize], band_a, &tbw, band_b)
                        {
                            return true;
                        }
                    }
                }
            }
            (a_leaf, b_leaf) => {
                if !a_leaf && (b_leaf || na.bb.surface() >= bbb.surface()) {
                    stack.push((na.start, ib));
                    stack.push((na.start + 1, ib));
                } else {
                    stack.push((ia, nb.start));
                    stack.push((ia, nb.start + 1));
                }
            }
        }
    }
    false
}

/// [`real_contact`]'s test of one triangle pair: `ta` (unit normal `n`, band `band_a`) and
/// `tb` (band `band_b`, in `ta`'s frame).
fn flush_inside(ta: &[V; 3], n: V, band_a: &FaceBand, tb: &[V; 3], band_b: &FaceBand) -> bool {
    // Rounding: a margin far above the arithmetic's error at these coordinates, far below
    // any band that matters.
    let scale = ta
        .iter()
        .chain(tb)
        .flat_map(|p| p.iter())
        .fold(1.0_f64, |m, c| m.max(c.abs()));
    let fuzz = 1e-12 * scale;
    let off: [f64; 3] = std::array::from_fn(|i| dot(n, sub(tb[i], ta[0])));
    let g = off.iter().fold(0.0_f64, |m, d| m.max(d.abs()));
    // (NaN-safe: a value that is no number proves nothing.)
    let close = band_a.normal + band_b.normal + g + fuzz <= REAL_CONTACT_MM;
    if !close {
        return false;
    }
    // In `ta`'s plane: `e1` along its first edge, `e2 = n × e1`.
    let Some(e1) = unit(sub(ta[1], ta[0])) else {
        return false;
    };
    let e2 = cross(n, e1);
    let flat = |p: V| -> [f64; 2] {
        let d = sub(p, ta[0]);
        [dot(d, e1), dot(d, e2)]
    };
    let a2: [[f64; 2]; 3] = std::array::from_fn(|i| flat(ta[i]));
    let b2: [[f64; 2]; 3] = std::array::from_fn(|i| flat(tb[i]));
    let (Some(a2), Some(b2)) = (
        shrink2(&a2, band_a.inplane + band_a.tol + band_a.normal + fuzz),
        shrink2(&b2, band_b.inplane + band_b.tol + band_b.normal + fuzz),
    ) else {
        return false;
    };
    overlap2(&a2, &b2, fuzz)
}

/// The points of the plane triangle `t` farther than `r` from its edges — the triangle shrunk
/// about its incentre by `(ρ − r)/ρ` (`ρ` its inradius) —, or `None` when none are.
fn shrink2(t: &[[f64; 2]; 3], r: f64) -> Option<[[f64; 2]; 3]> {
    let len = |p: [f64; 2], q: [f64; 2]| ((p[0] - q[0]).powi(2) + (p[1] - q[1]).powi(2)).sqrt();
    // Side lengths opposite each vertex.
    let s = [len(t[1], t[2]), len(t[2], t[0]), len(t[0], t[1])];
    let perimeter = s[0] + s[1] + s[2];
    let area2 = ((t[1][0] - t[0][0]) * (t[2][1] - t[0][1])
        - (t[1][1] - t[0][1]) * (t[2][0] - t[0][0]))
        .abs();
    if !(perimeter > 0.0 && area2.is_finite()) {
        return None;
    }
    let rho = area2 / perimeter;
    let room = rho > r;
    if !room {
        return None;
    }
    let inc: [f64; 2] =
        std::array::from_fn(|k| (s[0] * t[0][k] + s[1] * t[1][k] + s[2] * t[2][k]) / perimeter);
    let f = (rho - r) / rho;
    Some(std::array::from_fn(|i| {
        std::array::from_fn(|k| inc[k] + (t[i][k] - inc[k]) * f)
    }))
}

/// Whether the plane triangles `a` and `b` share a point, proven with `margin` to spare: no
/// edge direction of either separates them (convex sets apart are separated by one), each
/// projection overlapping by more than `margin` times the axis' length.
fn overlap2(a: &[[f64; 2]; 3], b: &[[f64; 2]; 3], margin: f64) -> bool {
    for t in [a, b] {
        for i in 0..3 {
            let (p, q) = (t[i], t[(i + 1) % 3]);
            let axis = [q[1] - p[1], p[0] - q[0]];
            let span = |u: &[[f64; 2]; 3]| -> (f64, f64) {
                u.iter()
                    .map(|v| v[0] * axis[0] + v[1] * axis[1])
                    .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), x| {
                        (lo.min(x), hi.max(x))
                    })
            };
            let ((alo, ahi), (blo, bhi)) = (span(a), span(b));
            let pad = margin * (axis[0] * axis[0] + axis[1] * axis[1]).sqrt();
            let overlaps = ahi.min(bhi) - alo.max(blo) > pad;
            if !overlaps {
                return false;
            }
        }
    }
    true
}

/// At most this many triangle pairs are tested by one [`real_overlap_bound`] (a bound
/// that would need more is not proven: [`f64::INFINITY`]).
const MAX_BAND_PAIRS: usize = 1 << 20;

/// A PROVEN upper bound (mm³) of the REAL solids' common volume, given `region` (frame of
/// `a`, clipped) that holds all of the MESHES' common volume (empty when they share none).
///
/// Each real solid lies within its mesh grown by the mesh's deviation, so a real common
/// point outside one mesh lies within that mesh's deviation of a point of its surface
/// which is either inside the other mesh — on the meshes' overlap, so in `region` — or
/// within both deviations of the other mesh's surface. The bound is therefore the region
/// grown by the larger deviation (clipped to both meshes' boxes grown by theirs), plus
/// the deviation band (Steiner volume) of every triangle within both deviations of the
/// other mesh. Exact meshes (deviation 0) add nothing. [`f64::INFINITY`] when the near
/// triangle pairs are too many to enumerate.
fn real_overlap_bound(
    ma: &CollisionMesh,
    mb: &CollisionMesh,
    rel: &Transform,
    region: &Aabb,
) -> f64 {
    let (ea, eb) = (ma.deviation, mb.deviation);
    let grow = ea.max(eb);
    let held = if box_volume(region) > 0.0 {
        let bb = mb.bb.moved(rel);
        let grown = Aabb {
            min: std::array::from_fn(|k| {
                (region.min[k] - grow)
                    .max(ma.bb.min[k] - ea)
                    .max(bb.min[k] - eb)
            }),
            max: std::array::from_fn(|k| {
                (region.max[k] + grow)
                    .min(ma.bb.max[k] + ea)
                    .min(bb.max[k] + eb)
            }),
        };
        box_volume(&grown)
    } else {
        0.0
    };
    let reach = ea + eb;
    if reach <= 0.0 {
        return held;
    }
    // Every triangle of either mesh within `reach` of the other: a dual BVH descent.
    let (mut near_a, mut near_b) = (vec![false; ma.tris.len()], vec![false; mb.tris.len()]);
    let reach2 = reach * reach;
    let mut tested = 0usize;
    let mut stack: Vec<(u32, u32)> = vec![(0, 0)];
    while let Some((ia, ib)) = stack.pop() {
        let na = ma.bvh.nodes[ia as usize];
        let nb = mb.bvh.nodes[ib as usize];
        let bbb = nb.bb.moved(rel);
        if na.bb.dist2(&bbb) > reach2 {
            continue;
        }
        match (na.count > 0, nb.count > 0) {
            (true, true) => {
                for &tb in &mb.bvh.idx[nb.start as usize..(nb.start + nb.count) as usize] {
                    let tbw = moved_tri(rel, mb.tri(tb));
                    for &ta in &ma.bvh.idx[na.start as usize..(na.start + na.count) as usize] {
                        if near_a[ta as usize] && near_b[tb as usize] {
                            continue;
                        }
                        tested += 1;
                        if tested > MAX_BAND_PAIRS {
                            return f64::INFINITY;
                        }
                        if tri_tri_dist2(&ma.tri(ta), &tbw) <= reach2 {
                            near_a[ta as usize] = true;
                            near_b[tb as usize] = true;
                        }
                    }
                }
            }
            (a_leaf, b_leaf) => {
                if !a_leaf && (b_leaf || na.bb.surface() >= bbb.surface()) {
                    stack.push((na.start, ib));
                    stack.push((na.start + 1, ib));
                } else {
                    stack.push((ia, nb.start));
                    stack.push((ia, nb.start + 1));
                }
            }
        }
    }
    // The Steiner volume of a flat triangle grown by `r`: 2·r·area + π/2·r²·perimeter +
    // 4/3·π·r³.
    let steiner = |t: [V; 3], r: f64| {
        let area = 0.5 * norm2(cross(sub(t[1], t[0]), sub(t[2], t[0]))).sqrt();
        let perimeter = (0..3)
            .map(|i| norm2(sub(t[(i + 1) % 3], t[i])).sqrt())
            .sum::<f64>();
        2.0 * r * area
            + std::f64::consts::FRAC_PI_2 * r * r * perimeter
            + 4.0 / 3.0 * std::f64::consts::PI * r * r * r
    };
    let band_a: f64 = (0..ma.tris.len())
        .filter(|&t| near_a[t])
        .map(|t| steiner(ma.tri(t as u32), ea))
        .sum();
    let band_b: f64 = (0..mb.tris.len())
        .filter(|&t| near_b[t])
        .map(|t| steiner(mb.tri(t as u32), eb))
        .sum();
    held + band_a + band_b
}

/// [`real_overlap_bound`] with each triangle's own band ([`FaceBand`]): a PROVEN upper bound
/// (mm³) of the REAL solids' common volume, given `region` (frame of `a`, clipped) that holds
/// all of the MESHES' common volume (empty when they share none).
///
/// Each triangle `t` of either mesh sweeps, joining it to its piece of the real surface, a
/// set `S(t)` within [`CollisionMesh::reach`] `r(t)` of it and of volume at most
/// [`CollisionMesh::band_volume`] `V(t)`; the real solid differs from its mesh solid only
/// inside the union of its triangles' `S(t)` ([`FaceBand`]). So a real common point `p`
/// outside mesh `A` lies in `S(t)` of some triangle `t` of `A` that the real solid `B`
/// reaches; `B` lies within mesh `B` and the sets `S(t')` of `B`'s triangles, so either `t`
/// comes within `r(t) + r(t')` of a triangle `t'` of `B` (they are NEAR), or `t` lies inside
/// mesh `B` — in the meshes' overlap, so it meets `region`. The same for `p` outside mesh `B`.
/// The bound is therefore the region's volume (the meshes' overlap) plus `V(t)` of every
/// triangle of either mesh that is near the other or meets the region. [`f64::INFINITY`]
/// when the near triangle pairs are too many to enumerate.
fn fine_overlap_bound(
    ma: &CollisionMesh,
    mb: &CollisionMesh,
    rel: &Transform,
    region: &Aabb,
) -> f64 {
    let (mut near_a, mut near_b) = (vec![false; ma.tris.len()], vec![false; mb.tris.len()]);
    let reach = ma.max_reach + mb.max_reach;
    let reach2 = reach * reach;
    let mut tested = 0usize;
    let mut stack: Vec<(u32, u32)> = vec![(0, 0)];
    while let Some((ia, ib)) = stack.pop() {
        let na = ma.bvh.nodes[ia as usize];
        let nb = mb.bvh.nodes[ib as usize];
        let bbb = nb.bb.moved(rel);
        if na.bb.dist2(&bbb) > reach2 {
            continue;
        }
        match (na.count > 0, nb.count > 0) {
            (true, true) => {
                for &tb in &mb.bvh.idx[nb.start as usize..(nb.start + nb.count) as usize] {
                    let tbw = moved_tri(rel, mb.tri(tb));
                    let rb = mb.reach(tb);
                    for &ta in &ma.bvh.idx[na.start as usize..(na.start + na.count) as usize] {
                        if near_a[ta as usize] && near_b[tb as usize] {
                            continue;
                        }
                        tested += 1;
                        if tested > MAX_BAND_PAIRS {
                            return f64::INFINITY;
                        }
                        let r = ma.reach(ta) + rb;
                        if tri_tri_dist2(&ma.tri(ta), &tbw) <= r * r {
                            near_a[ta as usize] = true;
                            near_b[tb as usize] = true;
                        }
                    }
                }
            }
            (a_leaf, b_leaf) => {
                if !a_leaf && (b_leaf || na.bb.surface() >= bbb.surface()) {
                    stack.push((na.start, ib));
                    stack.push((na.start + 1, ib));
                } else {
                    stack.push((ia, nb.start));
                    stack.push((ia, nb.start + 1));
                }
            }
        }
    }
    let non_empty = (0..3).all(|k| region.min[k] <= region.max[k]);
    if non_empty {
        // The triangles meeting the region (their boxes do: a superset).
        let inv = rel.inverse();
        for (me, box_in_me, near) in [
            (ma, *region, &mut near_a),
            (mb, region.moved(&inv), &mut near_b),
        ] {
            let mut stack = vec![0u32];
            while let Some(ni) = stack.pop() {
                let node = me.bvh.nodes[ni as usize];
                if node.bb.dist2(&box_in_me) > 0.0 {
                    continue;
                }
                if node.count > 0 {
                    for &t in &me.bvh.idx[node.start as usize..(node.start + node.count) as usize] {
                        let mut tb = Aabb::EMPTY;
                        for p in me.tri(t) {
                            tb.grow(p);
                        }
                        if tb.dist2(&box_in_me) <= 0.0 {
                            near[t as usize] = true;
                        }
                    }
                } else {
                    stack.push(node.start);
                    stack.push(node.start + 1);
                }
            }
        }
    }
    let band = |me: &CollisionMesh, near: &[bool]| -> f64 {
        (0..me.tris.len() as u32)
            .filter(|&t| near[t as usize])
            .map(|t| me.band_volume(t))
            .sum()
    };
    box_volume(region) + band(ma, &near_a) + band(mb, &near_b)
}

/// Flood the surface of each mesh from its crossing and degenerate-contact seed triangles
/// ([`flood_seeds`]) into the other mesh: every reached vertex inside the other one, and
/// the centroids of triangles wholly inside, are measured; deeper than `tol` is recorded in
/// `deep`. A vertex ON the other surface is a boundary point (neither inside nor passed
/// on). `true` when some side could not be decided or the flood was cut short.
///
/// `region` (frame of `a`) grows by the seed triangles and every reached vertex inside the
/// other mesh — [`overlap_region`]'s box, before its clip. It bounds the overlap only when
/// the flood ran to its end (no deep point stopped it, nothing undecided).
#[allow(clippy::too_many_arguments)]
fn flood(
    ma: &CollisionMesh,
    mb: &CollisionMesh,
    rel: &Transform,
    inv: &Transform,
    xs: &[Crossing],
    seeds: Option<&Seeds>,
    tol: f64,
    enough: usize,
    deep: &mut Vec<Deep>,
    region: &mut Aabb,
) -> bool {
    let mut unknown = false;
    let (from, spanned) = flood_seeds(ma, mb, rel, xs, seeds);
    *region = region.union(&spanned);
    for on_a in [true, false] {
        let (me, other, to_other) = if on_a { (ma, mb, inv) } else { (mb, ma, rel) };
        let mut seen: BTreeSet<u32> = BTreeSet::new();
        let mut inside: BTreeSet<u32> = BTreeSet::new();
        let mut queue: VecDeque<u32> = VecDeque::new();
        for &t in &from[usize::from(!on_a)] {
            for &v in &me.tris[t as usize] {
                if seen.insert(v) {
                    queue.push_back(v);
                }
            }
        }
        let mut visited = 0usize;
        let mut found_deep = false;
        while let Some(v) = queue.pop_front() {
            visited += 1;
            if visited > MAX_FLOOD {
                unknown = true;
                break;
            }
            let p = me.verts[v as usize];
            let q = to_other.apply(p);
            if seeds.is_some() && on_surface(other, q) {
                continue;
            }
            match other.inside(q) {
                Some(true) => {}
                Some(false) => continue,
                None => {
                    unknown = true;
                    continue;
                }
            }
            inside.insert(v);
            region.grow(if on_a { p } else { rel.apply(p) });
            let depth = other.point_distance(q, f64::INFINITY);
            if depth > tol {
                push_deep(deep, on_a, p, q, me.vnormals[v as usize], rel, depth);
                found_deep = true;
                if deep.len() >= enough {
                    break;
                }
            }
            let (s, e) = (
                me.vt_off[v as usize] as usize,
                me.vt_off[v as usize + 1] as usize,
            );
            for &t in &me.vt[s..e] {
                for &w in &me.tris[t as usize] {
                    if seen.insert(w) {
                        queue.push_back(w);
                    }
                }
            }
        }
        if found_deep {
            continue;
        }
        // Triangles wholly inside: their interior may reach deeper than their corners.
        let mut tris_done: BTreeSet<u32> = BTreeSet::new();
        for &v in &inside {
            let (s, e) = (
                me.vt_off[v as usize] as usize,
                me.vt_off[v as usize + 1] as usize,
            );
            for &t in &me.vt[s..e] {
                if !tris_done.insert(t) {
                    continue;
                }
                let tv = me.tris[t as usize];
                if !tv.iter().all(|w| inside.contains(w)) {
                    continue;
                }
                let [a, b, c] = me.tri(t);
                for p in sub_points(a, b, c) {
                    let q = to_other.apply(p);
                    if let Some(depth) = other.depth(q, f64::INFINITY) {
                        if depth > tol {
                            push_deep(deep, on_a, p, q, me.normals[t as usize], rel, depth);
                        }
                    }
                }
            }
        }
    }
    unknown
}

/// Interior sample points of a triangle: its centroid and, for a large one, the
/// centroids of its four and sixteen sub-triangles.
fn sub_points(a: V, b: V, c: V) -> Vec<V> {
    let cen = |a: V, b: V, c: V| scale(add(add(a, b), c), 1.0 / 3.0);
    let mut out = vec![cen(a, b, c)];
    let area = 0.5 * norm2(cross(sub(b, a), sub(c, a))).sqrt();
    if area > 0.01 {
        let ab = scale(add(a, b), 0.5);
        let bc = scale(add(b, c), 0.5);
        let ca = scale(add(c, a), 0.5);
        for (x, y, z) in [(a, ab, ca), (ab, b, bc), (ca, bc, c), (ab, bc, ca)] {
            out.push(cen(x, y, z));
            if area > 1.0 {
                let xy = scale(add(x, y), 0.5);
                let yz = scale(add(y, z), 0.5);
                let zx = scale(add(z, x), 0.5);
                for (u, v, w) in [(x, xy, zx), (xy, y, yz), (zx, yz, z), (xy, yz, zx)] {
                    out.push(cen(u, v, w));
                }
            }
        }
    }
    out
}

fn push_deep(deep: &mut Vec<Deep>, on_a: bool, p: V, q: V, n: V, rel: &Transform, depth: f64) {
    // Everything in a's frame: a point of b's surface is `rel` of its own coordinates.
    let (pa, na) = if on_a {
        (p, n)
    } else {
        (rel.apply(p), rel.apply_dir(n))
    };
    let _ = q;
    deep.push(Deep {
        p: pa,
        n: na,
        depth,
    });
}

/// Certify an overlap above `allowance`: disjoint balls inside both meshes by more than
/// their deviations, grown from the deep points and the deep crossings (or a whole
/// component inside the other mesh). [`Verdict::Collide`] when their volume exceeds the
/// allowance (beyond the decision band), else [`Verdict::Unsure`].
#[allow(clippy::too_many_arguments)]
fn certify(
    ma: &CollisionMesh,
    mb: &CollisionMesh,
    inv: &Transform,
    deep: &[Deep],
    wedges: &[&Crossing],
    cofaces: &[CoFace],
    allowance: f64,
    contained_volume: f64,
) -> Verdict {
    let budget = allowance + crate::discharge::NEAR_BOUNDARY_EPSILON + 1e-9;
    if contained_volume > budget {
        return Verdict::Collide;
    }
    let (ea, eb) = (ma.deviation, mb.deviation);
    let ball = |q: V| -> Option<f64> {
        let da = ma.depth(q, f64::INFINITY)?;
        let db = mb.depth(inv.apply(q), f64::INFINITY)?;
        let r = (da - ea).min(db - eb);
        (r > 0.0).then_some(r)
    };
    // Probe points, each with an a-priori promise (how deep its source reaches): the most
    // promising are measured first, in chunks, and the packing stops once it proves enough.
    let mut candidates: Vec<(f64, V)> = Vec::new();
    for dp in deep {
        // Step from the surface point into its own body by half its depth in the other.
        for f in [0.5_f64, 0.25, 0.75] {
            candidates.push((
                dp.depth * f.min(1.0 - f),
                sub(dp.p, scale(dp.n, dp.depth * f)),
            ));
        }
    }
    for x in wedges {
        let na = ma.normals[x.ta as usize];
        let nb = x.nb;
        let Some(w) = unit(scale(add(na, nb), -1.0)) else {
            continue;
        };
        let c = dot(na, nb);
        let k = ((1.0 + c) / 2.0).max(1e-6).sqrt();
        let pen = x.dab.min(x.dba);
        for f in [0.5, 0.25, 1.0] {
            candidates.push((pen * f * 0.5, add(x.mid, scale(w, (pen * f).min(5.0) / k))));
        }
    }
    for cf in cofaces {
        // Behind a shared co-oriented face: both bodies' material, as thick as they are.
        for depth in [0.1, 0.5, 2.0] {
            candidates.push((depth, sub(cf.p, scale(cf.n, depth))));
        }
    }
    let mut order: Vec<usize> = (0..candidates.len()).collect();
    order.sort_by(|&x, &y| candidates[y].0.total_cmp(&candidates[x].0).then(x.cmp(&y)));
    order.truncate(MAX_PROBES);
    // Pack the measured balls largest first (a small ball near the surface must not block
    // a big one behind it).
    let pack = |measured: &[(f64, usize, V)]| -> (f64, usize) {
        let mut sorted: Vec<&(f64, usize, V)> = measured.iter().collect();
        sorted.sort_by(|x, y| y.0.total_cmp(&x.0).then(x.1.cmp(&y.1)));
        let mut balls: Vec<(V, f64)> = Vec::new();
        let mut volume = 0.0_f64;
        for &&(r, _, q) in &sorted {
            if balls
                .iter()
                .any(|&(c, rc)| norm2(sub(c, q)) < (r + rc) * (r + rc))
            {
                continue;
            }
            balls.push((q, r));
            volume += 4.0 / 3.0 * std::f64::consts::PI * r * r * r;
            if volume > budget {
                break;
            }
        }
        (volume, balls.len())
    };
    let mut measured: Vec<(f64, usize, V)> = Vec::new();
    let (mut volume, mut nballs) = (0.0, 0);
    for chunk in order.chunks(16) {
        for &k in chunk {
            let q = candidates[k].1;
            if let Some(r) = ball(q) {
                measured.push((r, k, q));
            }
        }
        (volume, nballs) = pack(&measured);
        if volume > budget {
            return Verdict::Collide;
        }
    }
    let balls_len = nballs;
    unsure_note(|| {
        let deepest = deep.iter().map(|d| d.depth).fold(0.0, f64::max);
        let pen = wedges.iter().map(|x| x.dab.min(x.dba)).fold(0.0, f64::max);
        format!(
            "not certified: {} deep points (deepest {deepest:.4}), {} wedges (deepest {pen:.4}), {} co-faces, {} balls = {volume:.4} mm³ of {budget:.4}, contained {contained_volume:.4}",
            deep.len(),
            wedges.len(),
            cofaces.len(),
            balls_len
        )
    });
    Verdict::Unsure
}

#[cfg(test)]
mod tests {
    use super::*;

    /// An axis-aligned box mesh `[x0, x1] × [y0, y1] × [z0, z1]`, outward-wound.
    fn boxm(lo: V, hi: V) -> CollisionMesh {
        let (pos, tris) = box_raw(lo, hi);
        CollisionMesh::new(&pos, &tris, 0.0).expect("box mesh")
    }

    /// [`boxm`]'s raw input: its corners and triangles (face `k` is triangles `2k`, `2k + 1`).
    fn box_raw(lo: V, hi: V) -> (Vec<V>, Vec<[u32; 3]>) {
        let p = |i: usize| -> V {
            [
                if i & 1 == 0 { lo[0] } else { hi[0] },
                if i & 2 == 0 { lo[1] } else { hi[1] },
                if i & 4 == 0 { lo[2] } else { hi[2] },
            ]
        };
        let pos: Vec<V> = (0..8).map(p).collect();
        let quads = [
            [0, 2, 3, 1], // z = lo (normal -z)
            [4, 5, 7, 6], // z = hi
            [0, 1, 5, 4], // y = lo
            [2, 6, 7, 3], // y = hi
            [0, 4, 6, 2], // x = lo
            [1, 3, 7, 5], // x = hi
        ];
        let mut tris = Vec::new();
        for q in quads {
            tris.push([q[0], q[1], q[2]]);
            tris.push([q[0], q[2], q[3]]);
        }
        (pos, tris)
    }

    fn inst(m: CollisionMesh) -> MeshInstance {
        MeshInstance {
            mesh: Arc::new(m),
            pose: Transform::IDENTITY,
        }
    }

    #[test]
    fn a_box_mesh_is_closed_and_outward() {
        let m = boxm([0.0; 3], [10.0, 20.0, 30.0]);
        assert_eq!(m.comps.len(), 1);
        assert!((m.comps[0].volume - 6000.0).abs() < 1e-9);
        assert_eq!(m.inside([5.0, 5.0, 5.0]), Some(true));
        assert_eq!(m.inside([15.0, 5.0, 5.0]), Some(false));
        assert!((m.point_distance([5.0, 5.0, 5.0], f64::INFINITY) - 5.0).abs() < 1e-12);
    }

    #[test]
    fn apart_boxes_report_their_gap() {
        let a = inst(boxm([0.0; 3], [10.0; 3]));
        let b = inst(boxm([12.5, 0.0, 0.0], [20.0, 10.0, 10.0]));
        assert_eq!(judge(&a, &b, 1.0, 100.0), Verdict::Apart(2.5));
        // The cap bounds the reported distance.
        assert_eq!(judge(&a, &b, 1.0, 1.0), Verdict::Apart(1.0));
    }

    #[test]
    fn face_contact_is_a_touch() {
        let a = inst(boxm([0.0; 3], [10.0; 3]));
        let b = inst(boxm([10.0, 2.0, 2.0], [20.0, 8.0, 8.0]));
        assert_eq!(judge(&a, &b, 1.0, 100.0), Verdict::Touch);
        // Sliding contact, offset faces of different size.
        let c = inst(boxm([-5.0, 3.0, 10.0], [4.0, 30.0, 12.0]));
        assert_eq!(judge(&a, &c, 1.0, 100.0), Verdict::Touch);
    }

    #[test]
    fn a_shallow_overlap_is_a_touch_and_a_deep_one_collides() {
        let a = inst(boxm([0.0; 3], [10.0; 3]));
        let shallow = inst(boxm([9.99, 2.0, 2.0], [20.0, 8.0, 8.0]));
        assert_eq!(judge(&a, &shallow, 1.0, 100.0), Verdict::Touch);
        let deep = inst(boxm([8.0, 2.0, 2.0], [20.0, 8.0, 8.0]));
        assert_eq!(judge(&a, &deep, 1.0, 100.0), Verdict::Collide);
    }

    #[test]
    fn crossing_beams_collide_without_any_vertex_inside() {
        // Two long beams crossing at right angles: no vertex of either inside the other.
        let a = inst(boxm([-50.0, -2.0, -2.0], [50.0, 2.0, 2.0]));
        let b = inst(boxm([-2.0, -50.0, -1.0], [2.0, 50.0, 1.0]));
        assert_eq!(judge(&a, &b, 1.0, 100.0), Verdict::Collide);
    }

    #[test]
    fn a_part_inside_another_collides() {
        let a = inst(boxm([0.0; 3], [100.0; 3]));
        let b = inst(boxm([40.0; 3], [50.0; 3]));
        assert_eq!(judge(&a, &b, 1.0, 100.0), Verdict::Collide);
        assert_eq!(judge(&b, &a, 1.0, 100.0), Verdict::Collide);
    }

    // Value: protects=an overlap is called PROVEN only by a certificate, so a joint probe never passes on an estimate or on an overlap within the allowance; fails_when=proves_overlap accepts a volume at or below the allowance, ignores a mesh's deviation, or takes judge's ray estimate for a proof; why_new=proves_overlap is new and reads an overlap as the GOOD outcome, where judge reads it as the bad one; seam=none; no_claim=how thin an overlap it still proves
    #[test]
    fn an_overlap_is_proven_only_by_a_certificate_above_the_allowance() {
        let block = inst(boxm([0.0; 3], [30.0; 3]));
        // A cube wholly inside: its volume is the overlap.
        let cube = |volume: f64, deviation: f64| {
            let (pos, tris) = box_raw([4.0; 3], [4.0 + volume.cbrt(); 3]);
            inst(CollisionMesh::new(&pos, &tris, deviation).expect("cube"))
        };
        for (volume, deviation, proven) in [
            (0.999, 0.0, false),
            (1.0, 0.0, false),
            (1.001, 0.0, true),
            // The real cube may lie 0.01 mm inside its mesh all round: 0.06 mm³ less.
            (1.05, 0.01, false),
            (1.08, 0.01, true),
        ] {
            let cube = cube(volume, deviation);
            assert_eq!(proves_overlap(&cube, &block, 1.0), proven, "{volume}");
            assert_eq!(proves_overlap(&block, &cube, 1.0), proven, "{volume}");
        }
        // A wide, thin overlap (16 mm³, 0.04 mm deep): `judge` fails it on an ESTIMATE; no
        // ball proves it.
        let sunk = |depth: f64| inst(boxm([5.0, 5.0, 30.0 - depth], [25.0, 25.0, 40.0]));
        assert_eq!(judge(&block, &sunk(0.04), 1.0, 1.0), Verdict::Collide);
        assert!(!proves_overlap(&block, &sunk(0.04), 1.0));
        assert!(proves_overlap(&block, &sunk(1.0), 1.0));
        // In contact, and apart: no overlap at all.
        assert!(!proves_overlap(&block, &sunk(0.0), 1.0));
        assert!(!proves_overlap(&block, &sunk(-2.0), 1.0));
        // Corners sunk into the block's corner by every depth: what is proven is there.
        let mut proven = 0;
        for i in 1..200 {
            let d = [0.7, 0.9, 1.1].map(|k| k * 0.02 * f64::from(i));
            let corner = inst(boxm(d.map(|d| 30.0 - d), [50.0; 3]));
            if proves_overlap(&block, &corner, 1.0) {
                proven += 1;
                assert!(d.iter().product::<f64>() > 1.0, "{d:?}");
            }
        }
        assert!(proven > 20, "{proven}");
    }

    /// The mesh of the boxes `solid`, with the cavities `voids`.
    fn boxes(solid: &[(V, V)], voids: &[(V, V)]) -> MeshInstance {
        let (mut pos, mut tris) = (Vec::new(), Vec::new());
        for (k, &(lo, hi)) in solid.iter().chain(voids).enumerate() {
            let (p, t) = box_raw(lo, hi);
            let n = pos.len() as u32;
            pos.extend(p);
            tris.extend(t.iter().map(|&[a, b, c]| {
                if k < solid.len() {
                    [n + a, n + b, n + c]
                } else {
                    [n + a, n + c, n + b]
                }
            }));
        }
        inst(CollisionMesh::new(&pos, &tris, 0.0).expect("boxes"))
    }

    // Value: protects=a part that lies wholly inside another shares only its MATERIAL with it, less the other's cavities; fails_when=the volume a shell encloses is taken for material (a joint probe passes on a hollow part, or on a cavity in the part around it); why_new=proves_overlap makes the contained volume a PASS; seam=none; no_claim=how much of an overlap with cavities is still proven
    #[test]
    fn a_contained_part_shares_its_material_not_what_its_shell_encloses() {
        let block = boxes(&[([0.0; 3], [30.0; 3])], &[]);
        let hollow = |size: V, wall: f64| {
            let (lo, hi) = ([4.0; 3], add([4.0; 3], size));
            let w = [wall; 3];
            boxes(&[(lo, hi)], &[(add(lo, w), sub(hi, w))])
        };
        let both = |a: &MeshInstance, b: &MeshInstance| {
            let proven = proves_overlap(a, b, 1.0);
            assert_eq!(proves_overlap(b, a, 1.0), proven);
            proven
        };
        // 0.46 mm³ of material in a shell round 2 mm³; 488 mm³ in one round 1000.
        assert!(!both(&hollow([1.0, 1.0, 2.0], 0.05), &block));
        assert!(both(&hollow([10.0; 3], 1.0), &block));
        // A cube of 1.73 mm³ round a cavity of 1.33 mm³ of the block it lies in.
        let cube = boxes(&[([4.0; 3], [5.2; 3])], &[]);
        let cavity = boxes(&[([0.0; 3], [30.0; 3])], &[([4.05; 3], [5.15; 3])]);
        assert!(both(&cube, &block));
        assert!(!both(&cube, &cavity));
    }

    // Value: protects=a part that only dips into another is never taken for one that lies wholly inside it; fails_when=a component with a vertex inside and no PROPER crossing counts as contained although its edges end exactly on the other's surface; why_new=proves_overlap makes the contained volume a PASS; seam=none; no_claim=how small an overlap is still proven
    #[test]
    fn a_part_whose_edges_end_on_the_others_surface_is_not_contained() {
        // A bar of 2 x 2 x 10 with a ring of edges round it, sunk in a block as far as the ring:
        // that lies in the block's top face, so no triangle crosses it. The tower beside it is
        // the block's too: the bar is within its box.
        let other = boxes(
            &[
                ([0.0; 3], [30.0; 3]),
                ([20.0, 0.0, 31.0], [30.0, 30.0, 60.0]),
            ],
            &[],
        );
        let bar = |sunk: f64| {
            let ring = (30.0 - sunk + 0.1).max(30.0 * f64::from(sunk < 10.0));
            let z = [30.0 - sunk, ring, 40.0 - sunk];
            let corner = [[5.0, 5.0], [7.0, 5.0], [7.0, 7.0], [5.0, 7.0]];
            let pos: Vec<V> = (0..12)
                .map(|n| [corner[n % 4][0], corner[n % 4][1], z[n / 4]])
                .collect();
            let mut tris = vec![[0, 2, 1], [0, 3, 2], [8, 9, 10], [8, 10, 11]];
            for k in [0, 4] {
                for i in 0..4 {
                    let (a, b) = (k + i, k + (i + 1) % 4);
                    tris.extend([[a, b, b + 4], [a, b + 4, a + 4]]);
                }
            }
            inst(CollisionMesh::new(&pos, &tris, 0.0).expect("bar"))
        };
        for (a, b) in [(&bar(0.1), &other), (&other, &bar(0.1))] {
            assert!(!proves_overlap(a, b, 1.0), "0.4 mm³");
            assert_ne!(judge(a, b, 1.0, 1.0), Verdict::Collide, "0.4 mm³");
        }
        // Nor when round-off takes the ring off the face, whichever way both are turned.
        let mut turned = 0;
        for k in 0..400 {
            let t = f64::from(k);
            let axis = [t.sin(), (2.0 * t).cos(), (3.0 * t).sin()];
            let Some(mut at) = Transform::rotation(axis[0], axis[1], axis[2], 0.7 + t) else {
                continue;
            };
            at.trans = [37.3 * t, -11.7, 0.1 * t];
            for depth in [0.1, 0.02] {
                let (bar, other) = (bar(depth).moved(&at), other.moved(&at));
                assert!(!proves_overlap(&bar, &other, 1.0), "turn {k}");
                assert!(!proves_overlap(&other, &bar, 1.0), "turn {k}");
                turned += 1;
            }
        }
        assert!(turned > 700, "{turned}");
        // Deeper it is no contact either; wholly inside, the surfaces apart, it is proven.
        for (a, b) in [(&bar(2.0), &other), (&other, &bar(2.0))] {
            let verdict = judge(a, b, 1.0, 1.0);
            assert!(
                matches!(verdict, Verdict::Collide | Verdict::Unsure),
                "{verdict:?}"
            );
        }
        for (a, b) in [(&bar(15.0), &other), (&other, &bar(15.0))] {
            assert!(proves_overlap(a, b, 1.0));
        }
    }

    // Value: protects=what proves_overlap proves is there, measured exactly on solids whose edges lie on each other's faces almost everywhere (hollow ones, several pieces, one inside the other); fails_when=any rule that makes an overlap PROVEN counts more than the bodies share: a cavity, a part that only dips in, a ball that leaves one of them; why_new=two reviews each found one such rule by thinking of the shape; seam=none; no_claim=curved bodies and their deviation
    #[test]
    fn no_overlap_of_cube_solids_is_proven_that_is_not_there() {
        use rayon::prelude::*;
        let proven: usize = (1..=16_u64).into_par_iter().map(cube_solids).sum();
        assert!(proven > 100, "{proven} proven to two fifths");
    }

    /// 125 pairs of solids drawn from `seed`: how many overlaps are proven to two fifths.
    fn cube_solids(seed: u64) -> usize {
        const N: usize = 4;
        type Cubes = [[[bool; N]; N]; N];
        let mut state = seed.wrapping_mul(0x9E37_79B9_7F4A_7C15);
        let mut random = move |n: u64| {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            state % n
        };
        // The faces between a cube that is there and one that is not, two triangles each.
        let mesh = |cubes: &Cubes| {
            let there = |c: [i32; 3]| {
                let at = c.map(|x| usize::try_from(x).ok().filter(|&x| x < N));
                matches!(at, [Some(x), Some(y), Some(z)] if cubes[x][y][z])
            };
            let (mut pos, mut tris): (Vec<V>, Vec<[u32; 3]>) = (Vec::new(), Vec::new());
            for n in 0..(N * N * N) as i32 {
                let n3 = N as i32;
                let c = [n % n3, n / n3 % n3, n / n3 / n3];
                for (axis, up) in (0..3).flat_map(|axis| [(axis, 0), (axis, 1)]) {
                    let mut beside = c;
                    beside[axis] += 2 * up - 1;
                    if !there(c) || there(beside) {
                        continue;
                    }
                    let (u, v) = ((axis + 1) % 3, (axis + 2) % 3);
                    let first = pos.len() as u32;
                    for (du, dv) in [(0, 0), (1, 0), (1, 1), (0, 1)] {
                        let mut p = c;
                        p[axis] += up;
                        p[u] += du;
                        p[v] += dv;
                        pos.push(p.map(f64::from));
                    }
                    let [a, b, c, d] = [0, 1, 2, 3].map(|k| first + k);
                    if up == 1 {
                        tris.extend([[a, b, c], [a, c, d]]);
                    } else {
                        tris.extend([[a, c, b], [a, d, c]]);
                    }
                }
            }
            CollisionMesh::new(&pos, &tris, 0.0)
        };
        let mut proven = 0;
        for _ in 0..125 {
            // A box of cubes, half of them whole; from the others some are taken out, mostly from
            // the inside.
            let mut solid = || {
                let whole = random(2) == 0;
                let lo = [0, 1, 2].map(|_| if whole { 0 } else { random(2) as usize });
                let hi = [0, 1, 2].map(|k| match whole {
                    true => N,
                    false => lo[k] + 1 + random((N - lo[k]) as u64) as usize,
                });
                let holes = random(2) * random(8);
                let mut cubes = [[[false; N]; N]; N];
                for (x, y, z) in (lo[0]..hi[0]).flat_map(|x| {
                    (lo[1]..hi[1]).flat_map(move |y| (lo[2]..hi[2]).map(move |z| (x, y, z)))
                }) {
                    let inner = [x, y, z].iter().all(|&c| c == 1 || c == 2);
                    cubes[x][y][z] = random(8) >= holes / if inner { 1 } else { 4 };
                }
                cubes
            };
            let (a, b) = (solid(), solid());
            let (Some(ma), Some(mb)) = (mesh(&a), mesh(&b)) else {
                continue; // (cubes that meet in an edge alone: no solid's surface)
            };
            // b moved by thirds of a cube and made smaller or not: 1/3 fits into a cavity. Both
            // as they are, or modelled a kilometre from the origin.
            let scale = [1.0, 1.0 / 3.0][random(2) as usize];
            let by = [0, 1, 2].map(|_| (random(13) as f64 - 3.0) / 3.0);
            let off = [0.0, 1.0e6][random(2) as usize];
            let placed = |mesh: &CollisionMesh, scale: f64| {
                let verts: Vec<V> = (mesh.verts.iter())
                    .map(|p| p.map(|c| c * scale + off))
                    .collect();
                CollisionMesh::new(&verts, &mesh.tris, 0.0).map(inst)
            };
            let (Some(ma), Some(mb)) = (placed(&ma, 1.0), placed(&mb, scale)) else {
                continue;
            };
            let mb = mb.moved(&Transform {
                trans: by,
                ..Transform::IDENTITY
            });
            let cells = |cubes: &Cubes| -> Vec<V> {
                (0..N * N * N)
                    .map(|n| [n % N, n / N % N, n / N / N])
                    .filter(|&[x, y, z]| cubes[x][y][z])
                    .map(|c| c.map(|x| x as f64))
                    .collect()
            };
            let shared: f64 = cells(&a)
                .iter()
                .flat_map(|p| cells(&b).into_iter().map(move |q| (*p, q)))
                .map(|(p, q)| {
                    (0..3)
                        .map(|k| {
                            let lo = q[k] * scale + by[k];
                            ((p[k] + 1.0).min(lo + scale) - p[k].max(lo)).max(0.0)
                        })
                        .product::<f64>()
                })
                .sum();
            for (x, y) in [(&ma, &mb), (&mb, &ma)] {
                let all = (1.000_001 * shared).max(1.0e-3);
                assert!(
                    !proves_overlap(x, y, all),
                    "more than {shared}: {a:?} {b:?} {scale} {by:?} {off}"
                );
                proven += usize::from(shared > 0.0 && proves_overlap(x, y, 0.4 * shared));
            }
        }
        proven
    }

    // Value: protects=a mesh proves a body clear of a swept envelope only when the REAL body keeps the margin from it; fails_when=clear_of_region forgets the mesh's deviation or the margin, ignores the mesh's pose, reads a region wholly inside the solid as clear (no surface near it), or an undefined distance as far; why_new=clear_of_region is new; seam=none; no_claim=the lower bounds of the envelopes themselves (joint.rs)
    #[test]
    fn a_body_is_clear_of_a_region_only_beyond_the_margin_and_its_deviation() {
        let (pos, tris) = box_raw([0.0; 3], [10.0; 3]);
        let block = inst(CollisionMesh::new(&pos, &tris, 0.01).expect("block"));
        // Moved: the region is of the world, not of the mesh's frame.
        let mut at = Transform::rotation(0.0, 0.0, 1.0, 0.7).expect("rotation");
        at.trans = [100.0, -20.0, 5.0];
        let (margin, radius) = (1.0e-3, 1.0);
        // The region: a ball about `q` (block's frame).
        let clear = |q: V| {
            let q = at.apply(q);
            clear_of_region(&block.moved(&at), margin, q, |p| {
                norm2(sub(p, q)).sqrt() - radius
            })
        };
        // Over a face, an edge and a corner, `gap` away: clear above 0.011 mm.
        let d2 = std::f64::consts::FRAC_1_SQRT_2;
        let d3 = 3.0_f64.sqrt().recip();
        for dir in [[0.0, 0.0, 1.0], [0.0, d2, d2], [d3, d3, d3]] {
            let base = dir.map(|d| if d > 0.0 { 10.0 } else { 5.0 });
            let q = |gap: f64| add(base, scale(dir, radius + gap));
            assert!(clear(q(0.012)), "{dir:?}");
            assert!(!clear(q(0.0105)), "{dir:?}");
            assert!(!clear(q(-0.5)), "{dir:?}");
        }
        // Wholly inside the solid, far from its surface.
        assert!(!clear([5.0; 3]));
        // The solid wholly inside the region.
        let centre = at.apply([5.0; 3]);
        assert!(!clear_of_region(&block.moved(&at), margin, centre, |p| {
            norm2(sub(p, centre)).sqrt() - 50.0
        }));
        // A distance that is undefined, everywhere or in one place, proves nothing.
        let far = [200.0; 3];
        assert!(clear_of_region(&block, margin, far, |_| 100.0));
        assert!(!clear_of_region(&block, margin, far, |_| f64::NAN));
        assert!(!clear_of_region(&block, margin, far, |p| {
            if p[0] > 9.9 {
                f64::NAN
            } else {
                0.02
            }
        }));
    }

    #[test]
    fn a_tiny_deep_poke_passes_on_its_proven_volume() {
        // A 0.2 mm cube 0.1 mm deep into a face: deeper than the band, no ball proves an
        // overlap, and its volume (0.004 mm³, proven: exact meshes, the overlap's region is
        // the overlap) is far below the allowance (1 mm³) — and still within 0.005 mm³.
        let a = inst(boxm([0.0; 3], [10.0; 3]));
        let b = inst(boxm([4.9, 4.9, 9.9], [5.1, 5.1, 10.1]));
        assert_eq!(judge(&a, &b, 1.0, 100.0), Verdict::Touch);
        assert_eq!(judge(&a, &b, 0.005, 100.0), Verdict::Touch);
        // Against an allowance below its bound (and not far below its estimate), it is the
        // kernel's.
        assert_eq!(judge(&a, &b, 0.003, 100.0), Verdict::Unsure);
    }

    #[test]
    fn a_pose_moves_the_mesh() {
        let a = inst(boxm([0.0; 3], [10.0; 3]));
        let b = inst(boxm([20.0, 0.0, 0.0], [30.0, 10.0, 10.0]));
        let moved = b.moved(&Transform::translation(-15.0, 0.0, 0.0));
        assert_eq!(judge(&a, &moved, 1.0, 100.0), Verdict::Collide);
        let back = b.moved(&Transform::translation(-9.0, 0.0, 0.0));
        assert_eq!(judge(&a, &back, 1.0, 100.0), Verdict::Apart(1.0));
    }

    #[test]
    fn the_switch_reads_off_values() {
        assert!(enabled_from(None));
        assert!(enabled_from(Some("1")));
        assert!(!enabled_from(Some("off")));
        assert!(!enabled_from(Some(" NO ")));
    }

    /// An icosphere of radius `r` about `c` (`level` subdivisions), outward-wound.
    fn sphere(c: V, r: f64, level: usize) -> CollisionMesh {
        let t = (1.0 + 5.0_f64.sqrt()) / 2.0;
        let mut pos: Vec<V> = [
            [-1.0, t, 0.0],
            [1.0, t, 0.0],
            [-1.0, -t, 0.0],
            [1.0, -t, 0.0],
            [0.0, -1.0, t],
            [0.0, 1.0, t],
            [0.0, -1.0, -t],
            [0.0, 1.0, -t],
            [t, 0.0, -1.0],
            [t, 0.0, 1.0],
            [-t, 0.0, -1.0],
            [-t, 0.0, 1.0],
        ]
        .iter()
        .map(|p| unit(*p).unwrap())
        .collect();
        let mut tris: Vec<[u32; 3]> = vec![
            [0, 11, 5],
            [0, 5, 1],
            [0, 1, 7],
            [0, 7, 10],
            [0, 10, 11],
            [1, 5, 9],
            [5, 11, 4],
            [11, 10, 2],
            [10, 7, 6],
            [7, 1, 8],
            [3, 9, 4],
            [3, 4, 2],
            [3, 2, 6],
            [3, 6, 8],
            [3, 8, 9],
            [4, 9, 5],
            [2, 4, 11],
            [6, 2, 10],
            [8, 6, 7],
            [9, 8, 1],
        ];
        for _ in 0..level {
            let mut mids: std::collections::BTreeMap<(u32, u32), u32> = Default::default();
            let mut mid = |a: u32, b: u32, pos: &mut Vec<V>| -> u32 {
                let k = (a.min(b), a.max(b));
                *mids.entry(k).or_insert_with(|| {
                    pos.push(unit(scale(add(pos[a as usize], pos[b as usize]), 0.5)).unwrap());
                    (pos.len() - 1) as u32
                })
            };
            let mut next = Vec::new();
            for [a, b, cc] in tris {
                let ab = mid(a, b, &mut pos);
                let bc = mid(b, cc, &mut pos);
                let ca = mid(cc, a, &mut pos);
                next.extend([[a, ab, ca], [b, bc, ab], [cc, ca, bc], [ab, bc, ca]]);
            }
            tris = next;
        }
        let pos: Vec<V> = pos.iter().map(|p| add(c, scale(*p, r))).collect();
        CollisionMesh::new(&pos, &tris, 0.0).expect("sphere mesh")
    }

    #[test]
    fn identical_coincident_parts_collide() {
        // Every face coplanar with a same-facing face and no proper crossing at all.
        let a = inst(boxm([0.0; 3], [10.0; 3]));
        let b = inst(boxm([0.0; 3], [10.0; 3]));
        assert_eq!(judge(&a, &b, 1.0, 100.0), Verdict::Collide);
    }

    #[test]
    fn flush_neighbours_only_touch() {
        // Side by side on one base plane: coplanar same-facing faces sharing only an edge.
        let a = inst(boxm([0.0; 3], [10.0; 3]));
        let b = inst(boxm([10.0, 0.0, 0.0], [20.0, 10.0, 10.0]));
        assert_eq!(judge(&a, &b, 1.0, 100.0), Verdict::Touch);
    }

    #[test]
    fn a_rotated_pose_is_judged_in_its_own_frame() {
        let a = inst(boxm([-5.0; 3], [5.0; 3]));
        let b = boxm([-5.0; 3], [5.0; 3]);
        // Turned 45° about z and moved so its edge sits 2 mm off a's face.
        let turn = Transform::rotation(0.0, 0.0, 1.0, std::f64::consts::FRAC_PI_4).unwrap();
        let half_diag = 5.0 * 2.0_f64.sqrt();
        let apart = MeshInstance {
            mesh: Arc::new(b.clone()),
            pose: Transform::translation(5.0 + half_diag + 2.0, 0.0, 0.0).compose(&turn),
        };
        match judge(&a, &apart, 1.0, 100.0) {
            Verdict::Apart(d) => assert!((d - 2.0).abs() < 1e-9, "{d}"),
            v => panic!("{v:?}"),
        }
        let into = MeshInstance {
            mesh: Arc::new(b),
            pose: Transform::translation(5.0 + half_diag - 3.0, 0.0, 0.0).compose(&turn),
        };
        assert_eq!(judge(&a, &into, 1.0, 100.0), Verdict::Collide);
    }

    #[test]
    fn a_ball_pressed_into_a_face_is_found_by_the_flood() {
        // The crossing triangles at the rim are shallow; the depth is in the middle.
        let plate = inst(boxm([-20.0, -20.0, -10.0], [20.0, 20.0, 0.0]));
        let deep = inst(sphere([0.0, 0.0, 9.0], 10.0, 4));
        assert_eq!(judge(&plate, &deep, 1.0, 100.0), Verdict::Collide);
        assert_eq!(judge(&deep, &plate, 1.0, 100.0), Verdict::Collide);
        // Resting 1 µm into the face: a contact.
        let resting = inst(sphere([0.0, 0.0, 9.999], 10.0, 4));
        assert_eq!(judge(&plate, &resting, 1.0, 100.0), Verdict::Touch);
    }

    #[test]
    fn a_sphere_mesh_classifies_points() {
        let s = sphere([1.0, 2.0, 3.0], 5.0, 3);
        assert_eq!(s.inside([1.0, 2.0, 3.0]), Some(true));
        assert_eq!(s.inside([1.0, 2.0, 9.0]), Some(false));
        assert_eq!(s.comps.len(), 1);
        assert!(s.comps[0].volume > 0.0);
    }

    #[test]
    fn judging_is_deterministic() {
        let plate = inst(boxm([-20.0, -20.0, -10.0], [20.0, 20.0, 0.0]));
        let ball = inst(sphere([0.3, -0.2, 9.5], 10.0, 3));
        let first = judge(&plate, &ball, 1.0, 100.0);
        for _ in 0..5 {
            assert_eq!(judge(&plate, &ball, 1.0, 100.0), first);
        }
    }

    #[test]
    fn a_wide_thin_overlap_is_decided_by_its_estimated_volume() {
        let a = inst(boxm([0.0; 3], [10.0; 3]));
        // 0.1 mm deep over 8 × 8 mm: 6.4 mm³, far above 1 mm³ — no ball proves it.
        let wide = inst(boxm([9.9, 1.0, 1.0], [20.0, 9.0, 9.0]));
        assert_eq!(judge(&a, &wide, 1.0, 100.0), Verdict::Collide);
        // 0.05 mm deep over 2 × 2 mm: 0.2 mm³, well within 1 mm³.
        let small = inst(boxm([9.95, 4.0, 4.0], [20.0, 6.0, 6.0]));
        assert_eq!(judge(&a, &small, 1.0, 100.0), Verdict::Touch);
        // 0.1 mm deep over 3.2 × 3.2 mm: 1.02 mm³ — too close to the allowance to estimate.
        let close = inst(boxm([9.9, 3.4, 3.4], [20.0, 6.6, 6.6]));
        assert_eq!(judge(&a, &close, 1.0, 100.0), Verdict::Unsure);
    }

    // Value: protects=a part nested in another within the contact band is never judged apart; fails_when=judge_inner skips every band-depth representative of an uncrossed component and reports Apart; why_new=no test nested a part closer than the band; seam=none; no_claim=does not check what the kernel then decides
    #[test]
    fn a_part_nested_within_the_band_is_left_to_the_kernel() {
        // A box 0.01 mm inside a box on every side: ~970 mm³ of overlap, yet every vertex
        // of the inner one lies within the band of the outer surface.
        let outer = inst(boxm([0.0; 3], [10.0; 3]));
        let inner = inst(boxm([0.01; 3], [9.99; 3]));
        assert_eq!(judge(&outer, &inner, 1.0, 100.0), Verdict::Unsure);
        assert_eq!(judge(&inner, &outer, 1.0, 100.0), Verdict::Unsure);
        assert_eq!(
            judge_quick(&outer, &inner, 1.0, 1.0),
            Quick::Done(Verdict::Unsure)
        );
        assert_eq!(judge_verdict(&inner, &outer, 1.0, 1.0), Verdict::Unsure);
        // Outside by the same gap it stays a proven gap (its far corners decide the side).
        let beside = inst(boxm([10.01, 0.0, 0.0], [20.0, 10.0, 10.0]));
        assert!(
            matches!(judge(&outer, &beside, 1.0, 100.0), Verdict::Apart(d) if (d - 0.01).abs() < 1e-9)
        );
    }

    // Value: protects=near-coincident curved bodies are never a contact; fails_when=the shallow branch returns Touch without bounding the overlap of band-depth crossings; why_new=no test overlapped two bodies by less than the band everywhere; seam=none; no_claim=does not pin the estimate's accuracy
    #[test]
    fn near_coincident_spheres_are_not_a_touch() {
        // Two balls of radius 2 (finely meshed: the facets lie within 0.002 mm of the
        // sphere) offset by less than the band: every crossing and every flooded vertex is
        // band-deep, yet they overlap by almost the whole ball (~33 mm³).
        let a = inst(sphere([0.0; 3], 2.0, 4));
        for off in [0.002, 0.005, 0.01, 0.02] {
            let b = inst(sphere(scale([0.6, 0.0, 0.8], off), 2.0, 4));
            assert_eq!(judge(&a, &b, 1.0, 100.0), Verdict::Collide, "offset {off}");
            assert_eq!(
                judge_verdict(&a, &b, 1.0, 100.0),
                Verdict::Collide,
                "offset {off}"
            );
        }
        // A ball resting a micrometre into a plate still only touches (its region is tiny).
        let plate = inst(boxm([-20.0, -20.0, -10.0], [20.0, 20.0, 0.0]));
        let resting = inst(sphere([0.0, 0.0, 9.999], 10.0, 4));
        assert_eq!(
            judge_quick(&plate, &resting, 1.0, 100.0),
            Quick::Done(Verdict::Touch)
        );
    }

    /// A cylinder of radius `r` about the z axis through `(cx, 0)`, `z ∈ [0, h]`, meshed as
    /// an `n`-gon prism INSCRIBED in it (every vertex on the real surface, a flat facing
    /// ±x), with its true deviation `r·(1 − cos(π/n))` — as the kernel meshes a cylinder.
    fn cylinder_mesh(cx: f64, r: f64, h: f64, n: usize) -> CollisionMesh {
        let mut pos: Vec<V> = Vec::new();
        for z in [0.0, h] {
            for k in 0..n {
                let a = (k as f64 + 0.5) * std::f64::consts::TAU / n as f64;
                pos.push([cx + r * a.cos(), r * a.sin(), z]);
            }
        }
        pos.push([cx, 0.0, 0.0]);
        pos.push([cx, 0.0, h]);
        let (n32, lo, hi) = (n as u32, 2 * n as u32, 2 * n as u32 + 1);
        let mut tris: Vec<[u32; 3]> = Vec::new();
        for k in 0..n32 {
            let k1 = (k + 1) % n32;
            tris.push([k, k1, n32 + k1]);
            tris.push([k, n32 + k1, n32 + k]);
            tris.push([lo, k1, k]);
            tris.push([hi, n32 + k, n32 + k1]);
        }
        let dev = r * (1.0 - (std::f64::consts::PI / n as f64).cos());
        CollisionMesh::new(&pos, &tris, dev).expect("cylinder mesh")
    }

    // Value: protects=two nearly tangent curved solids whose real surfaces overlap are never judged apart; fails_when=judge_inner returns the raw mesh gap as Apart without subtracting both meshes' deviations; why_new=every Apart test used exact (zero-deviation) box meshes; seam=none; no_claim=does not check what the kernel then decides
    #[test]
    fn nearly_tangent_tall_cylinders_are_not_apart() {
        let (r, h, n) = (5.0, 2000.0, 64);
        // Axes 0.008 mm closer than tangent: the real solids overlap 0.008 mm deep over the
        // whole height, while the inscribed meshes (flats facing each other, each 0.006 mm
        // inside its surface) stay 0.004 mm apart.
        let gap = 2.0 * r - 0.008;
        let a = inst(cylinder_mesh(0.0, r, h, n));
        let b = inst(cylinder_mesh(gap, r, h, n));
        let band = a.mesh.deviation + b.mesh.deviation;
        assert!(band < 2.0 * MAX_MESH_DEVIATION_MM, "{band}");
        let raw = mesh_distance(&a.mesh, &b.mesh, &Transform::IDENTITY, 100.0, 0.0);
        assert!(
            raw > 0.0 && raw < band,
            "the meshes are apart, within their deviations: {raw}"
        );
        // The exact overlap: the lens of two circles, times the height — far above 1 mm³.
        let lens =
            2.0 * r * r * (gap / (2.0 * r)).acos() - 0.5 * gap * (4.0 * r * r - gap * gap).sqrt();
        assert!(lens * h > 2.0, "{}", lens * h);
        assert_eq!(judge(&a, &b, 1.0, 100.0), Verdict::Unsure);
        assert_eq!(
            judge_quick(&a, &b, 1.0, 100.0),
            Quick::Done(Verdict::Unsure)
        );
        assert_eq!(judge_verdict(&b, &a, 1.0, 100.0), Verdict::Unsure);
        // Moved 0.1 mm apart they are proven apart, by the gap less both deviations.
        let far = inst(cylinder_mesh(gap + 0.1, r, h, n));
        match judge(&a, &far, 1.0, 100.0) {
            Verdict::Apart(d) => assert!((d - (raw + 0.1 - band)).abs() < 1e-9, "{d}"),
            v => panic!("{v:?}"),
        }
    }

    // Value: protects=a long shallow contact of curved solids whose real overlap exceeds the allowance is never passed on an estimate; fails_when=a ray-grid estimate of the MESHES' overlap below half the allowance passes the pose (Touch) although the real surfaces, up to both deviations outside the inscribed meshes, overlap far more; why_new=every estimate test used exact box meshes; seam=none; no_claim=does not check what the kernel then decides
    #[test]
    fn a_long_shallow_curved_contact_is_not_passed_on_an_estimate() {
        let (r, h, n) = (5.0, 2000.0, 64);
        // Axes 0.0125 mm closer than tangent: the inscribed meshes cross by only ~0.0005 mm
        // (their overlap ~0.45 mm³ over the whole height), the real solids by 0.0125 mm
        // (~8 mm³) — far above the 1 mm³ allowance.
        // (B is raised 0.5 mm: no end cap shares a plane with the other's.)
        let gap = 2.0 * r - 0.0125;
        let up = Transform::translation(0.0, 0.0, 0.5);
        let a = inst(cylinder_mesh(0.0, r, h, n));
        let b = inst(cylinder_mesh(gap, r, h, n)).moved(&up);
        assert_eq!(
            mesh_distance(&a.mesh, &b.mesh, &up, 100.0, 0.0),
            0.0,
            "the meshes cross"
        );
        let lens =
            2.0 * r * r * (gap / (2.0 * r)).acos() - 0.5 * gap * (4.0 * r * r - gap * gap).sqrt();
        assert!(lens * h > 4.0, "{}", lens * h);
        assert_eq!(judge(&a, &b, 1.0, 100.0), Verdict::Unsure);
        assert_eq!(judge_verdict(&b, &a, 1.0, 100.0), Verdict::Unsure);
        // The same contact over 2 mm (~0.008 mm³ real overlap) is proven within 1 mm³.
        let (sa, sb) = (
            inst(cylinder_mesh(0.0, r, 2.0, n)),
            inst(cylinder_mesh(gap, r, 2.0, n)).moved(&up),
        );
        assert_eq!(judge(&sa, &sb, 1.0, 100.0), Verdict::Touch);
    }

    /// One mesh of several closed shells (a `union`'s members, overlapping or not).
    fn union_mesh(parts: &[CollisionMesh]) -> CollisionMesh {
        let (mut pos, mut tris): (Vec<V>, Vec<[u32; 3]>) = (Vec::new(), Vec::new());
        for m in parts {
            let base = pos.len() as u32;
            pos.extend_from_slice(&m.verts);
            tris.extend(m.tris.iter().map(|t| t.map(|v| v + base)));
        }
        CollisionMesh::new(&pos, &tris, 0.0).expect("union mesh")
    }

    // Value: protects=a point inside two overlapping member shells of one mesh (a union) reads inside; fails_when=the inside test counts ray crossings by parity, so the doubly covered region reads outside and a part lying wholly in it is judged Apart; why_new=every mesh so far was one shell per solid; seam=none; no_claim=does not check the kernel's own union handling
    #[test]
    fn a_part_inside_two_overlapping_union_members_collides() {
        // Two boxes overlapping in x ∈ [5, 10], one mesh; a block wholly inside the overlap.
        let u = union_mesh(&[
            boxm([0.0; 3], [10.0; 3]),
            boxm([5.0, 0.0, 0.0], [15.0, 10.0, 10.0]),
        ]);
        assert_eq!(u.comps.len(), 2);
        assert_eq!(
            u.inside([7.5, 5.0, 5.0]),
            Some(true),
            "the doubly covered region is inside"
        );
        assert_eq!(u.inside([2.0, 5.0, 5.0]), Some(true));
        assert_eq!(u.inside([20.0, 5.0, 5.0]), Some(false));
        let hits = u
            .line_inside([7.5, 5.0, -5.0], [1.0, 0.0, 0.0])
            .map(|h| h.len());
        assert_eq!(hits, Some(0), "a line beside both boxes is inside nowhere");
        let along = u
            .line_inside([-5.0, 4.0, 3.0], [1.0, 0.0, 0.0])
            .expect("clean line");
        assert_eq!(along.len(), 1, "{along:?}");
        assert!(
            (along[0][0] - 5.0).abs() < 1e-9 && (along[0][1] - 20.0).abs() < 1e-9,
            "{along:?}"
        );
        let a = inst(u);
        let block = inst(boxm([6.0, 2.0, 2.0], [9.0, 8.0, 8.0]));
        assert_eq!(judge(&a, &block, 1.0, 100.0), Verdict::Collide);
        assert_eq!(judge(&block, &a, 1.0, 100.0), Verdict::Collide);
        assert_ne!(judge_verdict(&a, &block, 1.0, 100.0), Verdict::Apart(1.0));
    }

    // Value: protects=an OPEN surface (a tray without its lid) is never meshed, so the mesh
    // path cannot judge its contents apart; fails_when=CollisionMesh::new accepts a surface
    // with unpaired edges: the winding number reads a block lying in the tray as outside and
    // judge returns Apart (sweeps and the static pre-check skip the kernel); why_new=every mesh
    // so far was closed; seam=the backend's collision_mesh returns None for it (the kernel
    // measures the part); no_claim=does not check how the kernel then measures it
    #[test]
    fn an_open_tray_is_not_meshed() {
        let closed = boxm([0.0, 0.0, 0.0], [100.0, 100.0, 10.0]);
        // The same box without its lid (the two z = hi triangles): a shallow tray.
        let lid: Vec<[u32; 3]> = closed
            .tris
            .iter()
            .zip(&closed.normals)
            .filter(|(_, n)| n[2] < 0.5)
            .map(|(t, _)| *t)
            .collect();
        assert_eq!(lid.len(), closed.tris.len() - 2);
        assert!(
            CollisionMesh::new(&closed.verts, &lid, 0.0).is_none(),
            "an open tray has no inside"
        );
        assert!(CollisionMesh::new(&closed.verts, &closed.tris, 0.0).is_some());
        // Read as closed, its lidless winding would put a block lying in it outside: apart.
        let block = boxm([45.0, 45.0, 1.0], [55.0, 55.0, 2.0]);
        assert_eq!(
            judge(&inst(closed), &inst(block.clone()), 1.0, 100.0),
            Verdict::Collide
        );
        // Two closed boxes sharing a face (a union's touching members): every edge still
        // pairs up, so the union is meshed.
        let u = union_mesh(&[
            boxm([0.0; 3], [10.0; 3]),
            boxm([10.0, 0.0, 0.0], [20.0, 10.0, 10.0]),
        ]);
        assert_eq!(u.comps.len(), 1, "welded into one surface");
        assert_eq!(u.inside([15.0, 5.0, 5.0]), Some(true));
    }

    /// A solid made of the filled cells of the grid `xs × ys × zs` (coordinates ascending):
    /// one face per grid cell face between a filled and an empty cell, outward-wound — every
    /// face corner a grid point, so the surface is closed and has no T-junctions.
    fn grid_mesh(
        xs: &[f64],
        ys: &[f64],
        zs: &[f64],
        filled: impl Fn(usize, usize, usize) -> bool,
    ) -> CollisionMesh {
        let (nx, ny) = (xs.len(), ys.len());
        let mut pos: Vec<V> = Vec::new();
        for z in zs {
            for y in ys {
                for x in xs {
                    pos.push([*x, *y, *z]);
                }
            }
        }
        let id = |i: usize, j: usize, k: usize| (i + nx * (j + ny * k)) as u32;
        let (cx, cy, cz) = (xs.len() - 1, ys.len() - 1, zs.len() - 1);
        let full = |i: isize, j: isize, k: isize| {
            i >= 0
                && j >= 0
                && k >= 0
                && (i as usize) < cx
                && (j as usize) < cy
                && (k as usize) < cz
                && filled(i as usize, j as usize, k as usize)
        };
        // The box quads of `boxm` (corner bit 0 = x, 1 = y, 2 = z) and the neighbour each
        // faces.
        let quads: [([usize; 4], [isize; 3]); 6] = [
            ([0, 2, 3, 1], [0, 0, -1]),
            ([4, 5, 7, 6], [0, 0, 1]),
            ([0, 1, 5, 4], [0, -1, 0]),
            ([2, 6, 7, 3], [0, 1, 0]),
            ([0, 4, 6, 2], [-1, 0, 0]),
            ([1, 3, 7, 5], [1, 0, 0]),
        ];
        let mut tris = Vec::new();
        for k in 0..cz {
            for j in 0..cy {
                for i in 0..cx {
                    if !filled(i, j, k) {
                        continue;
                    }
                    let corner = |b: usize| id(i + (b & 1), j + ((b >> 1) & 1), k + ((b >> 2) & 1));
                    for (q, d) in quads {
                        if full(i as isize + d[0], j as isize + d[1], k as isize + d[2]) {
                            continue;
                        }
                        tris.push([corner(q[0]), corner(q[1]), corner(q[2])]);
                        tris.push([corner(q[0]), corner(q[2]), corner(q[3])]);
                    }
                }
            }
        }
        CollisionMesh::new(&pos, &tris, 0.0).expect("grid mesh")
    }

    // Value: protects=an overlap bounded only by DEGENERATE contacts (faces flush the opposite
    // way, edges ending exactly on faces — no triangle pair crossing properly) is never a
    // contact; fails_when=the flood and the overlap region seed only from proper crossings,
    // so with none the region stays empty, the real-overlap bound of exact meshes reads 0 and
    // judge returns Touch for 6 mm³ of overlap (a T-slot slider driven past the end of its
    // slot passes the motion check); why_new=every contact test had a proper crossing or none
    // at all; seam=none; no_claim=does not check what the kernel then decides
    #[test]
    fn a_slider_flush_in_its_slot_past_the_slot_end_is_not_a_touch() {
        // A plate 12 × 10 × 4 with a slot 2 wide and 3 deep running from x = 0 to x = 10.
        let plate = grid_mesh(
            &[0.0, 10.0, 12.0],
            &[-5.0, -1.0, 1.0, 5.0],
            &[-4.0, -3.0, 0.0],
            |i, j, k| !(i == 0 && j == 1 && k == 1),
        );
        // A T-slider: its stem fills the slot's cross-section exactly, its head sits flush on
        // the plate; the stem reaches 1 mm past the slot's end (x = 10..11): 6 mm³ of overlap.
        let slider = grid_mesh(
            &[7.0, 8.0, 11.0, 12.0],
            &[-3.0, -1.0, 1.0, 3.0],
            &[-3.0, 0.0, 1.0],
            |i, j, k| k == 1 || (i == 1 && j == 1),
        );
        let (p, s) = (inst(plate.clone()), inst(slider.clone()));
        let contacts = crossings(&p.mesh, &s.mesh, &Transform::IDENTITY, true);
        assert!(
            contacts.xs.is_empty() && contacts.cofaces.is_empty(),
            "no proper crossing"
        );
        assert!(!contacts.touching.is_empty());
        for (a, b) in [(&p, &s), (&s, &p)] {
            assert_eq!(judge(a, b, 1.0, 100.0), Verdict::Collide);
            assert_eq!(judge_verdict(a, b, 1.0, 100.0), Verdict::Collide);
        }
        // Inside its slot (the stem's end flush with the slot's end) it overlaps nothing, but
        // its stem fills the slot of the plate's box: the meshes cannot bound the overlap of
        // such a flush fit, so it is the kernel's — never apart, never a collision.
        let inside = s.moved(&Transform::translation(-1.0, 0.0, 0.0));
        for (a, b) in [(&p, &inside), (&inside, &p)] {
            assert!(matches!(
                judge(a, b, 1.0, 100.0),
                Verdict::Touch | Verdict::Unsure
            ));
        }
        // Lifted off the floor and the walls by 0.1 mm (a printed clearance) it is apart.
        let free = grid_mesh(
            &[7.0, 8.0, 9.9, 12.0],
            &[-3.0, -0.9, 0.9, 3.0],
            &[-2.9, 0.1, 1.1],
            |i, j, k| k == 1 || (i == 1 && j == 1),
        );
        assert!(
            matches!(judge(&p, &inst(free), 1.0, 100.0), Verdict::Apart(d) if (d - 0.1).abs() < 1e-9)
        );
    }

    #[test]
    fn the_line_hits_of_a_box_pair_up() {
        let m = boxm([0.0; 3], [10.0; 3]);
        let hits = m
            .line_inside([3.3, 4.4, -5.0], [0.0, 0.0, 1.0])
            .expect("clean line");
        assert_eq!(hits.len(), 1);
        assert!(
            (hits[0][0] - 5.0).abs() < 1e-9 && (hits[0][1] - 15.0).abs() < 1e-9,
            "{hits:?}"
        );
    }

    /// A box mesh of `deviation` (as if its part had curved faces elsewhere) whose six flat
    /// faces carry `band` (`None`: none).
    fn banded_box(lo: V, hi: V, deviation: f64, band: Option<FaceBand>) -> CollisionMesh {
        let (pos, tris) = box_raw(lo, hi);
        let tri_face: Vec<u32> = (0..12).map(|k| k / 2).collect();
        CollisionMesh::with_bands(&pos, &tris, deviation, &[band; 6], &tri_face).expect("box mesh")
    }

    const EXACT: FaceBand = FaceBand {
        normal: 0.0,
        inplane: 0.0,
        tol: 1e-7,
    };

    /// The poses of a box against `(0..10)³` the face-band tests judge: apart, flush,
    /// sliding, shallow, deep, nested, stacked.
    fn probe_boxes() -> Vec<(V, V)> {
        vec![
            ([12.5, 0.0, 0.0], [20.0, 10.0, 10.0]),
            ([10.0, 2.0, 2.0], [20.0, 8.0, 8.0]),
            ([-5.0, 3.0, 10.0], [4.0, 30.0, 12.0]),
            ([9.99, 2.0, 2.0], [20.0, 8.0, 8.0]),
            ([8.0, 2.0, 2.0], [20.0, 8.0, 8.0]),
            ([2.0, 2.0, 2.0], [8.0, 8.0, 8.0]),
            ([0.0, 0.0, 10.0], [10.0, 10.0, 20.0]),
        ]
    }

    // Faces given without a band build the very mesh `new` builds: every
    // verdict and every touch bound bit for bit, the undecided ones too.
    #[test]
    fn faces_without_bands_judge_exactly_as_new() {
        for dev in [0.0, 0.005] {
            let (pos, tris) = box_raw([0.0; 3], [10.0; 3]);
            let plain = inst(CollisionMesh::new(&pos, &tris, dev).expect("box"));
            let faced = inst(banded_box([0.0; 3], [10.0; 3], dev, None));
            for (lo, hi) in probe_boxes() {
                let (pb, tb) = box_raw(lo, hi);
                let other = inst(CollisionMesh::new(&pb, &tb, dev).expect("box"));
                let other_faced = inst(banded_box(lo, hi, dev, None));
                for allowance in [1.0, 1e-2] {
                    let x = judge_overlap(&plain, &other, allowance, 2.0);
                    let y = judge_overlap(&faced, &other_faced, allowance, 2.0);
                    assert_eq!(x.0, y.0, "{lo:?}..{hi:?} at {dev}");
                    assert_eq!(x.1.to_bits(), y.1.to_bits(), "{lo:?}..{hi:?} at {dev}");
                    assert_eq!(
                        judge_quick(&plain, &other, allowance, 2.0),
                        judge_quick(&faced, &other_faced, allowance, 2.0)
                    );
                }
            }
        }
    }

    // The face bands only ever turn an UNSURE pose into a contact: every verdict the
    // mesh-wide deviation decides stands, with its touch bound, bit for bit.
    #[test]
    fn face_bands_change_no_decided_verdict() {
        for dev in [0.0, 0.002, 0.005] {
            let (pos, tris) = box_raw([0.0; 3], [10.0; 3]);
            let plain = inst(CollisionMesh::new(&pos, &tris, dev).expect("box"));
            let banded = inst(banded_box([0.0; 3], [10.0; 3], dev, Some(EXACT)));
            for (lo, hi) in probe_boxes() {
                let (pb, tb) = box_raw(lo, hi);
                let other = inst(CollisionMesh::new(&pb, &tb, dev).expect("box"));
                let other_banded = inst(banded_box(lo, hi, dev, Some(EXACT)));
                for allowance in [1.0, 1e-2] {
                    let x = judge_overlap(&plain, &other, allowance, 2.0);
                    let y = judge_overlap(&banded, &other_banded, allowance, 2.0);
                    if x.0 == Verdict::Unsure {
                        assert!(matches!(y.0, Verdict::Unsure | Verdict::Touch));
                        assert!(y.1 <= allowance);
                    } else {
                        assert_eq!(x.0, y.0, "{lo:?}..{hi:?} at {dev}");
                        assert_eq!(x.1.to_bits(), y.1.to_bits(), "{lo:?}..{hi:?} at {dev}");
                    }
                }
            }
        }
    }

    // Two big flat faces resting flush on each other (a board on its head): the mesh-wide
    // deviation band over their whole area is far above the motion check's allowance, so
    // the pose was the kernel's; the faces' own proven bands bound the overlap by the
    // contact's slab alone — a contact. A band that is no exact plane still leaves it
    // undecided.
    #[test]
    fn flush_planar_faces_touch_on_their_bands() {
        let allowance = 1e-2;
        let dev = 0.005;
        let (lo_a, hi_a) = ([0.0, 0.0, 0.0], [100.0, 100.0, 10.0]);
        let (lo_b, hi_b) = ([10.0, 10.0, 10.0], [90.0, 90.0, 20.0]);
        let (pa, ta) = box_raw(lo_a, hi_a);
        let (pb, tb) = box_raw(lo_b, hi_b);
        let a = inst(CollisionMesh::new(&pa, &ta, dev).expect("box"));
        let b = inst(CollisionMesh::new(&pb, &tb, dev).expect("box"));
        assert_eq!(judge(&a, &b, allowance, 2.0), Verdict::Unsure);
        let a = inst(banded_box(lo_a, hi_a, dev, Some(EXACT)));
        let b = inst(banded_box(lo_b, hi_b, dev, Some(EXACT)));
        let (v, bound) = judge_overlap(&a, &b, allowance, 2.0);
        assert_eq!(v, Verdict::Touch);
        assert!(bound <= allowance, "{bound}");
        assert_eq!(judge_overlap(&b, &a, allowance, 2.0).0, Verdict::Touch);
        // Lifted 0.1 mm it is apart, as before.
        let up = b.moved(&Transform::translation(0.0, 0.0, 0.1));
        assert!(matches!(judge(&a, &up, allowance, 2.0), Verdict::Apart(_)));
        // A face only known within 5 µm of its plane: 2 · 5 µm over 6400 mm² is no contact.
        let loose = FaceBand {
            normal: dev,
            ..EXACT
        };
        let a = inst(banded_box(lo_a, hi_a, dev, Some(loose)));
        let b = inst(banded_box(lo_b, hi_b, dev, Some(loose)));
        assert_eq!(judge(&a, &b, allowance, 2.0), Verdict::Unsure);
    }

    /// A face-band contact asks for REAL contact ([`real_contact`]): a board whose bottom
    /// overlaps the top of a plate only in a 0.01 mm strip along the plate's edge touches it
    /// on the meshes, but the plate's real edge may lie up to its band's `inplane` inside the
    /// mesh's — 0.02 mm leaves the real faces maybe apart (the kernel's), exact edges a contact.
    /// A board meeting the plate along one edge only proves no contact either.
    #[test]
    fn face_band_contact_needs_real_contact() {
        let allowance = 1e-2;
        let dev = 0.005;
        let plate = |band| inst(banded_box([0.0; 3], [100.0, 100.0, 10.0], dev, Some(band)));
        let board = |x0: f64, band| {
            inst(banded_box(
                [x0, 10.0, 10.0],
                [x0 + 20.0, 90.0, 20.0],
                dev,
                Some(band),
            ))
        };
        let strip = 100.0 - 0.01;
        // Exact edges: the strip is a real contact.
        let (v, bound) = judge_overlap(&plate(EXACT), &board(strip, EXACT), allowance, 2.0);
        assert_eq!(v, Verdict::Touch);
        assert!(bound <= allowance, "{bound}");
        // Real edges up to 0.02 mm inside the mesh's: not proven.
        let blurred = FaceBand {
            inplane: 0.02,
            ..EXACT
        };
        for (p, q) in [
            (plate(blurred), board(strip, blurred)),
            (board(strip, blurred), plate(blurred)),
        ] {
            assert_eq!(
                judge_overlap(&p, &q, allowance, 2.0),
                (Verdict::Unsure, 0.0)
            );
        }
        // The plate's top edge against the board's bottom edge only: not proven.
        for (p, q) in [
            (plate(EXACT), board(100.0, EXACT)),
            (board(100.0, EXACT), plate(EXACT)),
        ] {
            assert_eq!(judge_overlap(&p, &q, allowance, 2.0).0, Verdict::Unsure);
        }
        // Flush but lifted 2e-7 mm: the meshes are apart, within the band — the kernel's.
        let up = board(50.0, EXACT).moved(&Transform::translation(0.0, 0.0, 2e-7));
        assert_eq!(judge(&plate(EXACT), &up, allowance, 2.0), Verdict::Unsure);
    }

    // The contact test of one triangle pair ([`flush_inside`]): flush and overlapping deep
    // inside both is a contact; off the plane by more than [`REAL_CONTACT_MM`], overlapping
    // only within the bands' margins, or the bands too loose along the normal, is not.
    #[test]
    fn flush_triangles_prove_contact_only_deep_inside() {
        let ta = [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 10.0, 0.0]];
        let n = [0.0, 0.0, 1.0];
        let tb =
            |dx: f64, dz: f64| -> [V; 3] { [[dx, 0.0, dz], [dx, 10.0, dz], [dx + 10.0, 0.0, dz]] };
        let band = |inplane: f64, normal: f64| FaceBand {
            normal,
            inplane,
            tol: 1e-7,
        };
        let exact = band(0.0, 0.0);
        assert!(flush_inside(&ta, n, &exact, &tb(1.0, 0.0), &exact));
        assert!(flush_inside(&ta, n, &exact, &tb(1.0, 5e-8), &exact));
        assert!(!flush_inside(&ta, n, &exact, &tb(1.0, 2e-7), &exact));
        assert!(!flush_inside(
            &ta,
            n,
            &band(0.0, 6e-8),
            &tb(1.0, 0.0),
            &band(0.0, 6e-8)
        ));
        // `tb` reaches 1 mm into `ta` (its corner at x = 9): deep enough for 0.1 mm bands,
        // not for 0.4 mm ones (each triangle shrinks by its own).
        assert!(flush_inside(
            &ta,
            n,
            &band(0.1, 0.0),
            &tb(9.0, 0.0),
            &band(0.1, 0.0)
        ));
        assert!(!flush_inside(
            &ta,
            n,
            &band(0.4, 0.0),
            &tb(9.0, 0.0),
            &band(0.4, 0.0)
        ));
        // Apart in the plane.
        assert!(!flush_inside(&ta, n, &exact, &tb(10.5, 0.0), &exact));
    }

    // The weld snaps a node to the first of its weld cell: the face whose node moved takes the
    // move into its band (along the normal and in the plane), every other face keeps its own.
    #[test]
    fn weld_displacement_grows_the_bands() {
        let (mut pos, mut tris) = box_raw([0.0; 3], [10.0; 3]);
        // A second copy of the corner (10, 10, 10), 4e-7 mm higher (one weld cell), used by
        // the face x = 10 (face 5: triangles 10 and 11).
        let corner = pos
            .iter()
            .position(|p| *p == [10.0, 10.0, 10.0])
            .expect("corner") as u32;
        let copy = pos.len() as u32;
        pos.push([10.0, 10.0, 10.0 + 4e-7]);
        for t in tris.iter_mut().skip(10) {
            for v in t.iter_mut() {
                if *v == corner {
                    *v = copy;
                }
            }
        }
        let tri_face: Vec<u32> = (0..12).map(|k| k / 2).collect();
        let m = CollisionMesh::with_bands(&pos, &tris, 0.0, &[Some(EXACT); 6], &tri_face)
            .expect("box mesh");
        assert_eq!(m.verts.len(), 8);
        for t in 0..12u32 {
            let b = m.bands[m.tri_band[t as usize] as usize];
            let moved = if t >= 10 { 4e-7 } else { 0.0 };
            assert!((b.normal - moved).abs() < 1e-12, "{t}: {b:?}");
            assert!((b.inplane - moved).abs() < 1e-12, "{t}: {b:?}");
            assert_eq!(b.tol, EXACT.tol);
        }
    }

    /// The cube `(0..10)³` (faces 0..6) and `extra` more faces as `(corners, face)` quads.
    fn cube_and(extra: &[[V; 4]]) -> (Vec<V>, Vec<[u32; 3]>, Vec<u32>) {
        let (mut pos, mut tris) = box_raw([0.0; 3], [10.0; 3]);
        let mut tri_face: Vec<u32> = (0..12).map(|k| k / 2).collect();
        for (f, q) in extra.iter().enumerate() {
            let n = pos.len() as u32;
            pos.extend(q);
            tris.push([n, n + 1, n + 2]);
            tris.push([n, n + 2, n + 3]);
            tri_face.extend([6 + f as u32; 2]);
        }
        (pos, tris, tri_face)
    }

    // A part whose surface is open anywhere — a loose face beside its solid, an open tray, a
    // closed free shell next to an open face — has no collision mesh, face bands or not: what
    // the kernel measures of such pieces (a closed group as a solid, an open one not at all)
    // is no mesh query, so every pose of it is the kernel's.
    #[test]
    fn an_open_surface_has_no_mesh_even_with_bands() {
        let quad = |x0: f64, x1: f64, z: f64| -> [V; 4] {
            [[x0, 0.0, z], [x1, 0.0, z], [x1, 10.0, z], [x0, 10.0, z]]
        };
        // A loose face beside the cube.
        let loose = cube_and(&[quad(12.0, 14.0, 5.0)]);
        // An open tray (a floor and two walls) beside it.
        let tray = cube_and(&[
            quad(20.0, 30.0, 0.0),
            [
                [20.0, 0.0, 0.0],
                [20.0, 0.0, 10.0],
                [20.0, 10.0, 10.0],
                [20.0, 10.0, 0.0],
            ],
            [
                [30.0, 0.0, 0.0],
                [30.0, 10.0, 0.0],
                [30.0, 10.0, 10.0],
                [30.0, 0.0, 10.0],
            ],
        ]);
        // A closed box surface (no solid of its own) beside it, and one loose face more.
        let (mut pos, mut tris) = box_raw([20.0, 0.0, 0.0], [50.0, 30.0, 30.0]);
        let (pc, tc, _) = cube_and(&[quad(60.0, 62.0, 5.0)]);
        let n = pos.len() as u32;
        pos.extend(&pc);
        tris.extend(tc.iter().map(|t| t.map(|v| v + n)));
        let tri_face: Vec<u32> = (0..tris.len() as u32).map(|k| k / 2).collect();
        let shell = (pos, tris, tri_face);
        for (pos, tris, tri_face) in [loose, tray, shell] {
            let faces = tri_face.iter().max().map_or(0, |f| *f as usize + 1);
            assert!(CollisionMesh::new(&pos, &tris, 0.0).is_none());
            for band in [None, Some(EXACT)] {
                let bands = vec![band; faces];
                assert!(CollisionMesh::with_bands(&pos, &tris, 0.0, &bands, &tri_face).is_none());
            }
        }
    }

    // Value: protects=a contact split cuts a T-key at the floor it lies flush on, not at a tall slot wall that meets the key's underside along its top edge only, and never at a plane it was already cut at; fails_when=contact_plane ranks the still planes by their near triangles' whole area (a 50 mm² wall triangle beats the 26 mm² floor strips) or ignores the planes to skip, so the split dead-ends on its own cut face (issue #28: the board keys stayed INDETERMINATE); why_new=no test pinned which plane a contact splits at; seam=motion_check::Split::runs passes the planes split at before; no_claim=does not claim the split's verdict, which holds at any plane
    #[test]
    fn the_contact_plane_is_one_the_moving_body_lies_flush_in() {
        // The floor strips beside a 2.9 mm slot (top at y = 0, 1.3 mm wide), whose walls are
        // 10 mm deep, and a 5 mm key lying on them across the slot.
        let still = inst(union_mesh(&[
            boxm([-2.75, -10.0, 0.0], [-1.45, 0.0, 10.0]),
            boxm([1.45, -10.0, 0.0], [2.75, 0.0, 10.0]),
        ]));
        let key = inst(boxm([-2.5, 0.0, 1.0], [2.5, 2.3, 9.0]));
        let same = |got: Option<([f64; 3], f64)>, want: ([f64; 3], f64)| {
            let (n, c) = got.expect("a contact plane");
            assert!(
                (0..3).all(|i| (n[i] - want.0[i]).abs() < 1e-9) && (c - want.1).abs() < 1e-9,
                "{n:?} {c} (want {want:?})"
            );
        };
        let floor = ([0.0, 1.0, 0.0], 0.0);
        same(contact_plane(&key, &still, &[]), floor);
        // Without the floor: the walls the key's edge rests on, by their near area (first the
        // left one), each skipped once split at.
        let (left, right) = (([1.0, 0.0, 0.0], -1.45), ([-1.0, 0.0, 0.0], -1.45));
        same(contact_plane(&key, &still, &[floor]), left);
        same(contact_plane(&key, &still, &[floor, left]), right);
        assert!(contact_plane(&key, &still, &[floor, left, right]).is_none());
        // Moved as a whole, the same planes in the world frame.
        let up = Transform::translation(3.0, 4.0, 5.0);
        same(
            contact_plane(&key.moved(&up), &still.moved(&up), &[]),
            ([0.0, 1.0, 0.0], 4.0),
        );
    }
}
