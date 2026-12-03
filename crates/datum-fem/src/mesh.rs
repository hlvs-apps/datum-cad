//! Geometry input, the gmsh meshing run, the `.msh` v4.1 parser, and the
//! derived boundary-facet / connectivity data.
//!
//! The gmsh run is fully pinned (determinism invariant): one thread, fixed
//! 2D/3D algorithms, fixed random seed, second-order tetrahedra with
//! straight-sided (linear-placed) mid-edge nodes, ASCII msh 4.1, and only the
//! tetrahedra of a single physical volume are written. EVERY option that
//! shapes the mesh is written explicitly, defaults included
//! (`PINNED_IMPORT_OPTIONS`, `PINNED_MESH_OPTIONS`), so a changed gmsh
//! default can never change a mesh silently, and gmsh runs with
//! `GMSH_HOME` set to the work dir, so a user's `~/.gmshrc` /
//! `~/.gmsh-options` (saved GUI options) cannot inject any either.
//!
//! Pinned options make the run deterministic per gmsh build, not identical
//! across builds: gmsh 4.12.1 and 4.14.0 have the same defaults for every
//! pinned option and write byte-identical 1D meshes of the same STEP, but
//! their 2D Frontal-Delaunay places nodes differently on a few curved faces,
//! and the 3D Delaunay carries that through the volume (tet counts differ by
//! ≈ 0.1 %). A resolved stress does not notice; a peak at a feature smaller
//! than the elements on it is mesh noise (a 1.4 mm fillet meshed at h = 2 mm
//! without the curvature refinement below: ±10 % between builds or random
//! seeds), which the convergence gate rightly refuses. The gmsh version is
//! part of the result-cache key, and every analysis reports it.
//!
//! Why straight-sided `Mesh.SecondOrderLinear = 1`: curved mid-edge nodes on
//! a coarse mesh of a curved surface can invert an element (non-positive
//! Jacobian → CalculiX abort). Straight quadratic tetrahedra are always valid
//! when the linear mesh is, keep Tet10 stress accuracy, and make the facet
//! areas / consistent loads exact. The cost is the same faceting of curved
//! surfaces a linear mesh has, which refinement removes.
//!
//! ## Curvature refinement (small fillets)
//!
//! A fillet, hole or round of radius `R` well below h is a stress
//! concentration the base size cannot resolve (one or two elements across a
//! 1.4 mm fillet at h = 2 mm), so the gate refuses it although it has a finite
//! answer. Every run therefore sizes curved surfaces and curves from their
//! curvature (gmsh `Mesh.MeshSizeFromCurvature`, [`CurvatureSizing`]): about
//! `2πR / n` with `n` elements per full turn, never above h and never below
//! a floor (`Mesh.MeshSizeMin`, a fixed fraction of h) that keeps the element
//! count and the run time bounded. Plain gmsh curvature sizing does not scale
//! with h, so the convergence gate's `h → h × r` step would leave exactly
//! those faces unrefined and could pass a peak it never tested; the levels of
//! an analysis therefore use `n / r` elements per turn and a floor of `r` × the
//! base floor ([`CurvatureRefinement::at`]): EVERY size in the mesh — h, the
//! local boxes, the curvature sizes, the floor — shrinks by the same `r`.

use std::collections::BTreeMap;
use std::path::Path;
use std::process::Command;
use std::time::Duration;

use crate::error::{FemError, Stage};
use crate::geom::{cross, dot, norm, sub, Vec3};
use crate::process::run_bounded;
use crate::tools::Toolchain;

/// Pre-mesh estimate of gmsh tetrahedra per unit `volume / h³`.
///
/// Measured on gmsh 4.12.1 (Delaunay 3D, uniform size h) for boxes: about
/// 5.1 tets per h³ of solid volume. The estimate uses a slightly lower value
/// so the pre-check only rejects requests that are certainly over the cap;
/// the exact post-mesh count catches the rest.
pub const TETS_PER_CUBIC_SIZE: f64 = 4.0;

/// The geometry to mesh.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Geometry {
    /// A STEP file's bytes (production path: datum's byte-deterministic STEP
    /// export). Units are millimetres (gmsh `Geometry.OCCTargetUnit = "MM"`).
    /// Every solid is meshed on its own: touching solids are NOT glued, so
    /// each one needs its own fixture ([`FemError::Unconstrained`] otherwise).
    /// Pass one part (one solid) per analysis.
    Step(Vec<u8>),
    /// A gmsh `.geo` script that builds the solid(s) with the OpenCASCADE
    /// kernel (`SetFactory("OpenCASCADE"); Box(1) = {...};`). Test-only
    /// (feature `geo-script`, off by default): the `.geo` language can run
    /// shell commands (`System`), so untrusted text must never reach it.
    /// The script must only build geometry: no `Mesh`, `Save`, or physical
    /// groups (the driver adds those). Units are millimetres.
    #[cfg(feature = "geo-script")]
    GeoScript(String),
}

impl Geometry {
    /// Read a STEP file from disk.
    pub fn step_file(path: impl AsRef<Path>) -> Result<Geometry, FemError> {
        let path = path.as_ref();
        std::fs::read(path)
            .map(Geometry::Step)
            .map_err(|e| FemError::io(format!("read STEP {}", path.display()), e))
    }

    /// The bytes that identify this geometry (STEP bytes or script text);
    /// hashed into the result-cache key.
    pub fn content_bytes(&self) -> &[u8] {
        match self {
            Geometry::Step(b) => b,
            #[cfg(feature = "geo-script")]
            Geometry::GeoScript(s) => s.as_bytes(),
        }
    }

    fn file_name(&self) -> &'static str {
        match self {
            Geometry::Step(_) => "model.step",
            #[cfg(feature = "geo-script")]
            Geometry::GeoScript(_) => "model.geo",
        }
    }
}

/// A local element size inside an axis-aligned box (a gmsh `Box` size field):
/// elements inside `[min, max]` are at most `size`, with a transition of one
/// base size outside. Used to resolve small load / fixture regions without
/// refining the whole part.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct LocalSize {
    /// Lower box corner, mm.
    pub min: Vec3,
    /// Upper box corner, mm.
    pub max: Vec3,
    /// The element size inside, mm (> 0).
    pub size: f64,
}

/// Default elements per full turn (2π) of a curved surface or curve at the
/// base mesh level ([`CurvatureRefinement::elements_per_turn`]): 12 = three
/// quadratic elements across a quarter-round fillet, element size ≈ `0.52 R`.
/// See [`CurvatureRefinement`] for how the defaults were measured.
pub const DEFAULT_CURVATURE_ELEMENTS: u32 = 12;

/// Default floor of the curvature sizing, as a fraction of the level's h
/// ([`CurvatureRefinement::min_size_fraction`]): no curvature-sized element
/// is smaller than h / 4, so the refinement adds at most `(h / floor)²` = 16×
/// the surface elements on a curved face and the element cap / timeout keep
/// their meaning. With 12 elements per turn, faces of radius `R ≥ 0.48 h`
/// get the full `2πR / 12`; smaller ones are meshed at the floor.
pub const DEFAULT_CURVATURE_MIN_FRACTION: f64 = 0.25;

/// Curvature sizing of ONE gmsh run: gmsh `Mesh.MeshSizeFromCurvature` =
/// `elements_per_turn` and `Mesh.MeshSizeMin` = `min_size` (or the smallest
/// [`LocalSize::size`] when that is smaller, so the floor never coarsens a
/// local box). A curved face of radius `R` gets elements of about
/// `max(2πR / elements_per_turn, min_size)`, capped at h.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct CurvatureSizing {
    /// Target elements per full turn (2π) of curvature, ≥ 1.
    pub elements_per_turn: u32,
    /// The smallest element size, mm (finite, > 0, ≤ h).
    pub min_size: f64,
}

/// The curvature refinement of an analysis (part of
/// [`crate::Settings`] and so of the cache key): the base level's elements
/// per turn and floor fraction, scaled per level by [`CurvatureRefinement::at`]
/// so the refined level refines curved faces by the same factor as h.
///
/// The defaults ([`DEFAULT_CURVATURE_ELEMENTS`],
/// [`DEFAULT_CURVATURE_MIN_FRACTION`]) were chosen by measurement (gmsh 4.14,
/// CalculiX 2.21, changes relative to the governing utilization):
///
/// * Planes and straight edges have no curvature: the box / L-bracket
///   benchmarks (analytic cantilever and tension bar, box beam, interlayer
///   shear bar, fixture rim) mesh BYTE-IDENTICALLY, and the sharp L bracket is
///   still NON-CONVERGED (a sharp edge has nothing to refine — fillet it).
/// * The locked Ø18 socket link of `datum-cli`'s `cli_simulate` (its peak on a
///   1.4 mm foot fillet, h = 2 mm): without curvature sizing +10.7 %
///   (NON-CONVERGED, 48 405 + 129 702 tets); 6 per turn +13.1 %; 9, 12, 15 and
///   18 per turn settle (12: +5.1 % von Mises, +4.4 % interlayer, 80 738 +
///   241 154 tets). The floor sets the cost: h / 2 → 58 k + 158 k tets, h / 3
///   → 76 k + 199 k, h / 4 → 81 k + 241 k, h / 8 → 146 k + 421 k.
/// * The W7 gate's stand-in ball link (a 1.5 mm neck fillet at the automatic
///   h = 2.45 mm): with a floor of h / 3 the fillet sits ON the floor and
///   grows +10.2 % (NON-CONVERGED); h / 4 resolves it at 2π·1.5/12 = 0.79 mm
///   and settles at +0.6 % (7 910 + 30 310 tets; it was a −17 % mesh-limited
///   upper bound at 4 374 + 14 738 without curvature sizing).
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct CurvatureRefinement {
    /// Elements per full turn at the base level; `0` disables curvature sizing.
    pub elements_per_turn: u32,
    /// The floor as a fraction of each level's h, in `(0, 1]`.
    pub min_size_fraction: f64,
}

impl Default for CurvatureRefinement {
    fn default() -> CurvatureRefinement {
        CurvatureRefinement {
            elements_per_turn: DEFAULT_CURVATURE_ELEMENTS,
            min_size_fraction: DEFAULT_CURVATURE_MIN_FRACTION,
        }
    }
}

impl CurvatureRefinement {
    /// No curvature sizing (sizes from h and the local boxes only).
    pub const OFF: CurvatureRefinement = CurvatureRefinement {
        elements_per_turn: 0,
        min_size_fraction: 1.0,
    };

    /// The sizing of a level meshed at `h` that is `scale` × the base size
    /// (`1` for the base level, the refinement factor `r` for the refined
    /// one): `elements_per_turn / scale` elements per turn (rounded; exact for
    /// the default 12 and `r = 0.6`: 20) and a floor of `min_size_fraction ×
    /// h`. `None` when disabled.
    pub fn at(&self, h: f64, scale: f64) -> Option<CurvatureSizing> {
        if self.elements_per_turn == 0 {
            return None;
        }
        let n = (f64::from(self.elements_per_turn) / scale).round();
        let n = if n.is_finite() && n >= 1.0 {
            n.min(f64::from(u32::MAX)) as u32
        } else {
            self.elements_per_turn
        };
        Some(CurvatureSizing {
            elements_per_turn: n,
            min_size: self.min_size_fraction * h,
        })
    }

    /// Validate: a floor fraction in `(0, 1]` (only checked when enabled).
    pub(crate) fn check(&self) -> Result<(), FemError> {
        let f = self.min_size_fraction;
        if self.elements_per_turn > 0 && !(f.is_finite() && f > 0.0 && f <= 1.0) {
            return Err(FemError::invalid(format!(
                "curvature refinement floor fraction must be in (0, 1], got {f}"
            )));
        }
        Ok(())
    }
}

/// Mesh size and resource bounds for one gmsh run.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct MeshOptions {
    /// Target (maximum) element edge length h, mm. Must be finite and > 0.
    pub size: f64,
    /// Local refinement boxes (each `size` ≤ h is meaningful; larger is a no-op).
    pub local: Vec<LocalSize>,
    /// Curvature sizing (`None`: sizes from h and `local` only).
    pub curvature: Option<CurvatureSizing>,
    /// Maximum number of tetrahedra (A4). Checked twice: before 3D meshing
    /// from the solid volume ([`TETS_PER_CUBIC_SIZE`]), and exactly on the
    /// written mesh before it is parsed.
    pub element_cap: u64,
    /// Wall-clock limit of the gmsh process (A4).
    pub timeout: Duration,
}

/// A second-order tetrahedral mesh.
///
/// Element node order is the CalculiX `C3D10` / VTK `QUADRATIC_TETRA` order:
/// corners `0..4`, then mid-edge nodes on edges (0,1), (1,2), (2,0), (0,3),
/// (1,3), (2,3). Every element is positively oriented (corner `3` lies on the
/// positive side of the `0,1,2` plane). Nodes are dense, every node is used
/// by some element, ordered by gmsh node tag.
#[derive(Debug, Clone, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct TetMesh {
    /// Node coordinates, mm.
    pub nodes: Vec<Vec3>,
    /// Tet10 connectivity (indices into `nodes`).
    pub elements: Vec<[u32; 10]>,
}

/// One boundary triangle of the mesh (a Tet10 face seen by exactly one element).
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct BoundaryFacet {
    /// The element that owns this face.
    pub element: u32,
    /// Face nodes: corners `0..3` counter-clockwise seen from outside, then
    /// mid-edge nodes on (0,1), (1,2), (2,0).
    pub nodes: [u32; 6],
    /// Centroid of the corner triangle, mm.
    pub centroid: Vec3,
    /// Outward unit normal.
    pub normal: Vec3,
    /// Area, mm².
    pub area: f64,
}

/// Local corner triples of the four Tet10 faces with their mid-edge nodes
/// (indices into the element's 10 nodes), and the opposite corner.
const FACES: [([usize; 3], [usize; 3], usize); 4] = [
    ([0, 1, 2], [4, 5, 6], 3),
    ([0, 3, 1], [7, 8, 4], 2),
    ([1, 3, 2], [8, 9, 5], 0),
    ([2, 3, 0], [9, 7, 6], 1),
];

impl TetMesh {
    /// Signed volume of the corner tetrahedron of element `e`, mm³.
    pub fn corner_volume(&self, e: usize) -> f64 {
        let n = &self.elements[e];
        let p = |i: usize| self.nodes[n[i] as usize];
        let a = sub(p(1), p(0));
        let b = sub(p(2), p(0));
        let c = sub(p(3), p(0));
        dot(cross(a, b), c) / 6.0
    }

    /// Centroid of element `e` (mean of its corners), mm.
    pub fn centroid(&self, e: usize) -> Vec3 {
        let n = &self.elements[e];
        let mut c = [0.0; 3];
        for &i in &n[..4] {
            let p = self.nodes[i as usize];
            for k in 0..3 {
                c[k] += p[k] / 4.0;
            }
        }
        c
    }

    /// Faces that belong to exactly one element, in a deterministic order
    /// (sorted by their sorted corner-node triple).
    pub fn boundary_facets(&self) -> Vec<BoundaryFacet> {
        let mut faces: Vec<([u32; 3], u32, u8)> = Vec::with_capacity(self.elements.len() * 4);
        for (e, el) in self.elements.iter().enumerate() {
            for (f, (corners, _, _)) in FACES.iter().enumerate() {
                let mut key = [el[corners[0]], el[corners[1]], el[corners[2]]];
                key.sort_unstable();
                faces.push((key, e as u32, f as u8));
            }
        }
        faces.sort_unstable();
        let mut out = Vec::new();
        let mut i = 0;
        while i < faces.len() {
            let mut j = i + 1;
            while j < faces.len() && faces[j].0 == faces[i].0 {
                j += 1;
            }
            if j - i == 1 {
                let (_, e, f) = faces[i];
                out.push(self.facet(e as usize, f as usize));
            }
            i = j;
        }
        out
    }

    /// The CalculiX face number (`1..=4`, the `S1`..`S4` of a `C3D10`) of boundary facet
    /// `f` on its element: the face whose three corners are the facet's corners. `None`
    /// when the facet is not a face of its element.
    pub fn facet_face_number(&self, f: &BoundaryFacet) -> Option<u8> {
        let el = self.elements.get(f.element as usize)?;
        let mut want = [f.nodes[0], f.nodes[1], f.nodes[2]];
        want.sort_unstable();
        FACES
            .iter()
            .position(|(c, _, _)| {
                let mut have = [el[c[0]], el[c[1]], el[c[2]]];
                have.sort_unstable();
                have == want
            })
            .map(|i| i as u8 + 1)
    }

    fn facet(&self, e: usize, f: usize) -> BoundaryFacet {
        let el = &self.elements[e];
        let (corners, mids, opposite) = FACES[f];
        let mut c = [el[corners[0]], el[corners[1]], el[corners[2]]];
        let mut m = [el[mids[0]], el[mids[1]], el[mids[2]]];
        let p = |i: u32| self.nodes[i as usize];
        let mut n = cross(sub(p(c[1]), p(c[0])), sub(p(c[2]), p(c[0])));
        let to_opp = sub(p(el[opposite]), p(c[0]));
        if dot(n, to_opp) > 0.0 {
            // Normal points into the element: flip the winding so it points out.
            c.swap(1, 2);
            // Mid-edge nodes follow: (0,1)->(0,2)=old m[2], (1,2) stays, (2,0)->(1,0)=old m[0].
            m = [m[2], m[1], m[0]];
            n = [-n[0], -n[1], -n[2]];
        }
        let len = norm(n);
        let area = len / 2.0;
        let normal = if len > 0.0 {
            [n[0] / len, n[1] / len, n[2] / len]
        } else {
            [0.0; 3]
        };
        let (a, b, cc) = (p(c[0]), p(c[1]), p(c[2]));
        let centroid = [
            (a[0] + b[0] + cc[0]) / 3.0,
            (a[1] + b[1] + cc[1]) / 3.0,
            (a[2] + b[2] + cc[2]) / 3.0,
        ];
        BoundaryFacet {
            element: e as u32,
            nodes: [c[0], c[1], c[2], m[0], m[1], m[2]],
            centroid,
            normal,
            area,
        }
    }

    /// Connected components (pieces sharing at least one node). Returns, per
    /// node, the component index; components are numbered in order of their
    /// lowest node index. Only element-referenced nodes form components: a node
    /// no element uses (never produced by [`parse_msh`], which compacts the
    /// nodes) is labelled [`usize::MAX`] and counts as no piece.
    pub fn node_components(&self) -> (Vec<usize>, usize) {
        let n = self.nodes.len();
        let mut parent: Vec<u32> = (0..n as u32).collect();
        fn find(parent: &mut [u32], mut x: u32) -> u32 {
            while parent[x as usize] != x {
                let up = parent[parent[x as usize] as usize];
                parent[x as usize] = up;
                x = up;
            }
            x
        }
        let mut used = vec![false; n];
        for el in &self.elements {
            for &v in el {
                used[v as usize] = true;
            }
            for &v in &el[1..] {
                // Both ends re-resolved to their CURRENT roots on every union: a
                // stale root (one already linked below another) must never be
                // re-parented, or the subtree it led is cut off as a phantom piece.
                let a = find(&mut parent, el[0]);
                let b = find(&mut parent, v);
                if a != b {
                    let (lo, hi) = if a < b { (a, b) } else { (b, a) };
                    parent[hi as usize] = lo;
                }
            }
        }
        let mut label = vec![usize::MAX; n];
        let mut root_label: BTreeMap<u32, usize> = BTreeMap::new();
        for (v, slot) in label.iter_mut().enumerate() {
            if !used[v] {
                continue;
            }
            let r = find(&mut parent, v as u32);
            let next = root_label.len();
            *slot = *root_label.entry(r).or_insert(next);
        }
        (label, root_label.len())
    }
}

/// Options the driver pins BEFORE the geometry is loaded: threads, verbosity
/// and the OpenCASCADE STEP import (unit, scale, no healing).
///
/// Every value is written explicitly, even where it equals the gmsh default,
/// so a gmsh upgrade that changes a default cannot silently change datum's
/// meshes (the result-cache key covers this source through
/// [`crate::cache::SOURCE_HASH`]). The values are the defaults of both gmsh
/// 4.12.1 and 4.14.0 (`gmsh -help_options`) except where datum needs another
/// (one thread, millimetres, Tet10 with straight mid-edge nodes, msh 4.1 of
/// the physical volume). Each name exists in both versions — gmsh 4.14 renamed
/// e.g. `Mesh.MinimumCircleNodes` to `Mesh.MinCircleNodes` but keeps the old
/// name, which 4.12 needs. A future gmsh that drops a pinned option prints
/// `Error : Unknown number option`, which [`mesh_geometry`] reports as
/// [`FemError::MeshFailed`]: a removed option fails loudly, it never drifts.
const PINNED_IMPORT_OPTIONS: &[(&str, &str)] = &[
    ("General.Terminal", "1"),
    ("General.Verbosity", "4"),
    ("General.NumThreads", "1"),
    ("Mesh.MaxNumThreads1D", "1"),
    ("Mesh.MaxNumThreads2D", "1"),
    ("Mesh.MaxNumThreads3D", "1"),
    ("Geometry.OCCTargetUnit", "\"MM\""),
    ("Geometry.OCCScaling", "1"),
    // datum's STEP is already a valid solid: no import-time healing (it would
    // change the geometry the analysis sees, and differently per OCC version).
    ("Geometry.OCCFixDegenerated", "0"),
    ("Geometry.OCCFixSmallEdges", "0"),
    ("Geometry.OCCFixSmallFaces", "0"),
    ("Geometry.OCCSewFaces", "0"),
    ("Geometry.OCCMakeSolids", "0"),
    ("Geometry.OCCImportLabels", "1"),
    ("Geometry.OCCAutoFix", "1"),
    ("Geometry.OCCAutoEmbed", "1"),
    ("Geometry.OCCParallel", "0"),
    ("Geometry.OCCBoundsUseStl", "0"),
    ("Geometry.OCCUseGenericClosestPoint", "0"),
    ("Geometry.Tolerance", "1e-08"),
    ("Geometry.ToleranceBoolean", "0"),
];

/// Mesh options the driver pins before `Mesh 3` (after the size options,
/// which depend on h). Same policy as [`PINNED_IMPORT_OPTIONS`].
///
/// * Sizes come only from `Mesh.MeshSizeMax` = h, the local-size fields and
///   the curvature sizing (`Mesh.MeshSizeFromCurvature` / `Mesh.MeshSizeMin`,
///   written per run from [`MeshOptions::curvature`] — scaled with h, see the
///   module docs; `Mesh.MeshSizeFromCurvatureIsotropic` pinned to its default),
///   no size factor, the default minimum node counts on curves.
/// * 2D Frontal-Delaunay, 3D Delaunay, fixed seed, gmsh's own tet optimizer
///   (Netgen is not part of every gmsh build — Debian's 4.14 has none).
/// * Complete second-order tetrahedra with straight (linear-placed) mid-edge
///   nodes (see the module docs), no recombination / subdivision (only Tet10
///   is accepted by [`parse_msh`]), unscaled ASCII msh 4.1 of the physical
///   volume only.
const PINNED_MESH_OPTIONS: &[(&str, &str)] = &[
    ("Mesh.MeshSizeFactor", "1"),
    ("Mesh.MeshSizeFromPoints", "1"),
    ("Mesh.MeshSizeFromParametricPoints", "0"),
    ("Mesh.MeshSizeFromCurvatureIsotropic", "0"),
    ("Mesh.MeshSizeExtendFromBoundary", "1"),
    ("Mesh.MinimumCircleNodes", "7"),
    ("Mesh.MinimumCurveNodes", "3"),
    ("Mesh.MinimumLineNodes", "2"),
    ("Mesh.LcIntegrationPrecision", "1e-09"),
    ("Mesh.ToleranceEdgeLength", "0"),
    ("Mesh.Algorithm", "6"),
    ("Mesh.Algorithm3D", "1"),
    ("Mesh.AlgorithmSwitchOnFailure", "1"),
    ("Mesh.MaxRetries", "10"),
    ("Mesh.RandomSeed", "1"),
    ("Mesh.AllowSwapAngle", "10"),
    ("Mesh.ToleranceInitialDelaunay", "1e-12"),
    ("Mesh.MaxIterDelaunay3D", "0"),
    ("Mesh.AngleToleranceFacetOverlap", "0.1"),
    ("Mesh.RecombineAll", "0"),
    ("Mesh.Recombine3DAll", "0"),
    ("Mesh.SubdivisionAlgorithm", "0"),
    ("Mesh.Smoothing", "1"),
    ("Mesh.Optimize", "1"),
    ("Mesh.OptimizeThreshold", "0.3"),
    ("Mesh.OptimizeNetgen", "0"),
    ("Mesh.ElementOrder", "2"),
    ("Mesh.SecondOrderLinear", "1"),
    ("Mesh.SecondOrderIncomplete", "0"),
    ("Mesh.HighOrderOptimize", "0"),
    ("Mesh.Renumber", "1"),
    ("Mesh.ScalingFactor", "1"),
    ("Mesh.SaveAll", "0"),
    ("Mesh.SaveParametric", "0"),
    ("Mesh.MshFileVersion", "4.1"),
    ("Mesh.Binary", "0"),
];

/// `Name = value;` lines of a pinned option list.
fn option_lines(options: &[(&str, &str)]) -> String {
    options
        .iter()
        .map(|(name, value)| format!("{name} = {value};\n"))
        .collect()
}

/// The gmsh driver script (pinned options, geometry load, cap pre-check,
/// size options, mesh, save).
fn driver_script(geometry: &Geometry, opts: &MeshOptions) -> String {
    let load = match geometry {
        Geometry::Step(_) => "Merge \"model.step\";".to_string(),
        #[cfg(feature = "geo-script")]
        Geometry::GeoScript(_) => "Include \"model.geo\";".to_string(),
    };
    let h = opts.size;
    // Curvature sizing (0 = off) and its floor; the floor never exceeds a
    // local box's size, so it can only bound the curvature sizes.
    let (per_turn, floor) = match opts.curvature {
        Some(c) => (
            c.elements_per_turn,
            opts.local.iter().map(|l| l.size).fold(c.min_size, f64::min),
        ),
        None => (0, 0.0),
    };
    // Local refinement: one Box field per box, combined with Min as the
    // background size (the global MeshSizeMax still caps everything at h).
    let mut fields = String::new();
    if !opts.local.is_empty() {
        for (i, l) in opts.local.iter().enumerate() {
            let f = i + 1;
            fields.push_str(&format!(
                "Field[{f}] = Box;\nField[{f}].VIn = {:e};\nField[{f}].VOut = {h:e};\n\
                 Field[{f}].XMin = {:e};\nField[{f}].XMax = {:e};\n\
                 Field[{f}].YMin = {:e};\nField[{f}].YMax = {:e};\n\
                 Field[{f}].ZMin = {:e};\nField[{f}].ZMax = {:e};\n\
                 Field[{f}].Thickness = {h:e};\n",
                l.size, l.min[0], l.max[0], l.min[1], l.max[1], l.min[2], l.max[2]
            ));
        }
        let n = opts.local.len();
        let list: Vec<String> = (1..=n).map(|i| i.to_string()).collect();
        fields.push_str(&format!(
            "Field[{m}] = Min;\nField[{m}].FieldsList = {{{}}};\nBackground Field = {m};\n",
            list.join(", "),
            m = n + 1
        ));
    }
    format!(
        r#"// datum-fem gmsh driver (generated; options pinned for determinism)
{import}SetFactory("OpenCASCADE");
{load}
datum_vols() = Volume "*";
If (#datum_vols() == 0)
  Printf("DATUM_NO_VOLUME");
  Exit;
EndIf
datum_volume = 0;
For datum_i In {{0:#datum_vols()-1}}
  datum_volume += Mass Volume{{datum_vols(datum_i)}};
EndFor
datum_estimate = {k:e} * datum_volume / ({h:e} * {h:e} * {h:e});
Printf("DATUM_VOLUME %.17g", datum_volume);
Printf("DATUM_ESTIMATE %.17g", datum_estimate);
If (datum_estimate > {cap})
  Printf("DATUM_CAP_EXCEEDED %.17g", datum_estimate);
  Exit;
EndIf
Physical Volume(1) = {{datum_vols()}};
Mesh.MeshSizeMax = {h:e};
Mesh.MeshSizeMin = {floor:e};
Mesh.MeshSizeFromCurvature = {per_turn};
{fields}{mesh}Mesh 3;
Save "mesh.msh";
Printf("DATUM_SAVED");
"#,
        import = option_lines(PINNED_IMPORT_OPTIONS),
        mesh = option_lines(PINNED_MESH_OPTIONS),
        k = TETS_PER_CUBIC_SIZE,
        cap = opts.element_cap,
    )
}

/// Validate mesh options.
pub(crate) fn check_options(opts: &MeshOptions) -> Result<(), FemError> {
    if !(opts.size.is_finite() && opts.size > 0.0) {
        return Err(FemError::invalid(format!(
            "mesh size must be a finite length > 0 mm, got {}",
            opts.size
        )));
    }
    if opts.element_cap == 0 {
        return Err(FemError::invalid("element cap must be at least 1"));
    }
    if opts.timeout.is_zero() {
        return Err(FemError::invalid("mesh timeout must be > 0"));
    }
    if let Some(c) = &opts.curvature {
        let m = c.min_size;
        if c.elements_per_turn == 0 || !(m.is_finite() && m > 0.0 && m <= opts.size) {
            return Err(FemError::invalid(format!(
                "curvature sizing needs >= 1 element per turn and a floor in (0, h = {}] mm, \
                 got {} and {m}",
                opts.size, c.elements_per_turn
            )));
        }
    }
    for l in &opts.local {
        let finite = l.min.iter().chain(&l.max).all(|v| v.is_finite());
        if !(finite && (0..3).all(|k| l.min[k] <= l.max[k]) && l.size.is_finite() && l.size > 0.0) {
            return Err(FemError::invalid(format!(
                "local mesh size box {:?}..{:?} with size {} is malformed",
                l.min, l.max, l.size
            )));
        }
    }
    Ok(())
}

/// Mesh `geometry` with gmsh inside `work_dir` (files: `model.*`,
/// `driver.geo`, `mesh.msh`, `gmsh.stdout/stderr`).
///
/// Errors: [`FemError::InvalidInput`] (bad options), [`FemError::Timeout`]
/// (stage [`Stage::Mesh`]), [`FemError::ElementCapExceeded`] (estimated or
/// counted), [`FemError::MeshFailed`], [`FemError::Parse`], [`FemError::Io`].
pub fn mesh_geometry(
    tools: &Toolchain,
    geometry: &Geometry,
    opts: &MeshOptions,
    work_dir: &Path,
) -> Result<TetMesh, FemError> {
    check_options(opts)?;
    let model = work_dir.join(geometry.file_name());
    std::fs::write(&model, geometry.content_bytes())
        .map_err(|e| FemError::io(format!("write {}", model.display()), e))?;
    let driver = work_dir.join("driver.geo");
    std::fs::write(&driver, driver_script(geometry, opts))
        .map_err(|e| FemError::io(format!("write {}", driver.display()), e))?;
    let msh = work_dir.join("mesh.msh");
    let _ = std::fs::remove_file(&msh);

    let mut cmd = Command::new(&tools.gmsh.path);
    cmd.arg("driver.geo").arg("-nt").arg("1").arg("-");
    // gmsh reads `$GMSH_HOME` (else `$HOME`) `/.gmshrc` and, when the user ever
    // ticked "save options", `/.gmsh-options` at startup — even in batch runs.
    // Point it at the fresh work dir (`run_bounded` runs gmsh there), which
    // holds neither: a user's saved GUI options never reach datum's meshes.
    cmd.env("GMSH_HOME", ".");
    let out = run_bounded(cmd, work_dir, "gmsh", Stage::Mesh, opts.timeout)?;
    let log = format!("{}\n{}", out.stdout, out.stderr);

    if let Some(est) = marker_value(&log, "DATUM_CAP_EXCEEDED") {
        return Err(FemError::ElementCapExceeded {
            count: est.ceil().max(0.0) as u64,
            cap: opts.element_cap,
            estimated: true,
        });
    }
    if log.contains("DATUM_NO_VOLUME") {
        return Err(FemError::MeshFailed {
            detail: "the geometry contains no solid volume".into(),
        });
    }
    let errors: Vec<&str> = log
        .lines()
        .filter(|l| l.trim_start().starts_with("Error"))
        .collect();
    if !log.contains("DATUM_SAVED") || !msh.exists() || !errors.is_empty() {
        let detail = if errors.is_empty() {
            format!(
                "gmsh exited with {:?} without writing a mesh (see {})",
                out.code,
                work_dir.join("gmsh.stdout").display()
            )
        } else {
            errors.join("; ")
        };
        return Err(FemError::MeshFailed { detail });
    }
    let text = std::fs::read_to_string(&msh)
        .map_err(|e| FemError::io(format!("read {}", msh.display()), e))?;
    parse_msh(&text, opts.element_cap)
}

fn marker_value(log: &str, marker: &str) -> Option<f64> {
    log.lines().find_map(|l| {
        let rest = l.trim().strip_prefix(marker)?;
        rest.trim().parse::<f64>().ok()
    })
}

/// Whitespace token cursor over one msh section.
struct Tokens<'a> {
    it: std::str::SplitAsciiWhitespace<'a>,
    section: &'static str,
}

impl<'a> Tokens<'a> {
    fn next_str(&mut self) -> Result<&'a str, FemError> {
        self.it.next().ok_or_else(|| {
            FemError::parse("mesh.msh", format!("{} section ends early", self.section))
        })
    }
    fn next_u64(&mut self) -> Result<u64, FemError> {
        let t = self.next_str()?;
        t.parse::<u64>().map_err(|_| {
            FemError::parse(
                "mesh.msh",
                format!("{}: expected an integer, got {t:?}", self.section),
            )
        })
    }
    fn next_i64(&mut self) -> Result<i64, FemError> {
        let t = self.next_str()?;
        t.parse::<i64>().map_err(|_| {
            FemError::parse(
                "mesh.msh",
                format!("{}: expected an integer, got {t:?}", self.section),
            )
        })
    }
    fn next_f64(&mut self) -> Result<f64, FemError> {
        let t = self.next_str()?;
        match t.parse::<f64>() {
            Ok(v) if v.is_finite() => Ok(v),
            _ => Err(FemError::parse(
                "mesh.msh",
                format!("{}: expected a finite number, got {t:?}", self.section),
            )),
        }
    }
}

fn section<'a>(text: &'a str, name: &str) -> Option<&'a str> {
    let start_tag = format!("${name}");
    let end_tag = format!("$End{name}");
    let start = text.find(&start_tag)? + start_tag.len();
    let end = start + text[start..].find(&end_tag)?;
    Some(&text[start..end])
}

/// Parse an ASCII gmsh msh 4.1 file holding Tet10 elements (type 11).
///
/// Node tags are kept explicitly (they may be sparse or unordered); nodes are
/// compacted to those used by a tetrahedron, ordered by tag. Elements of
/// dimension < 3 are ignored; any other 3D element type is an error. The tet
/// count is checked against `element_cap` from the section header before any
/// element is read. Inverted elements are re-oriented; degenerate ones are an
/// error.
pub fn parse_msh(text: &str, element_cap: u64) -> Result<TetMesh, FemError> {
    let fmt = section(text, "MeshFormat")
        .ok_or_else(|| FemError::parse("mesh.msh", "no $MeshFormat section"))?;
    let mut ft = fmt.split_ascii_whitespace();
    let version = ft.next().unwrap_or("");
    let file_type = ft.next().unwrap_or("");
    if !version.starts_with("4.1") || file_type != "0" {
        return Err(FemError::parse(
            "mesh.msh",
            format!("expected ASCII msh 4.1, got version {version:?} type {file_type:?}"),
        ));
    }

    // Elements first: the cap check must happen before the big allocations.
    let el_text = section(text, "Elements")
        .ok_or_else(|| FemError::parse("mesh.msh", "no $Elements section"))?;
    let mut et = Tokens {
        it: el_text.split_ascii_whitespace(),
        section: "$Elements",
    };
    let n_blocks = et.next_u64()?;
    let n_elements = et.next_u64()?;
    let _min_tag = et.next_u64()?;
    let _max_tag = et.next_u64()?;
    if n_elements > element_cap {
        return Err(FemError::ElementCapExceeded {
            count: n_elements,
            cap: element_cap,
            estimated: false,
        });
    }
    let mut raw_elements: Vec<[u64; 10]> = Vec::with_capacity(n_elements as usize);
    for _ in 0..n_blocks {
        let dim = et.next_i64()?;
        let _entity = et.next_i64()?;
        let etype = et.next_i64()?;
        let count = et.next_u64()?;
        let nodes_per = match etype {
            11 => 10usize,
            // Lower-dimensional element types gmsh may emit: point, line(2/3),
            // triangle(3/6), quad(4/8/9).
            15 => 1,
            1 => 2,
            8 => 3,
            2 => 3,
            9 => 6,
            3 => 4,
            16 => 8,
            10 => 9,
            _ => {
                return Err(FemError::parse(
                    "mesh.msh",
                    format!("unsupported element type {etype} in a dimension-{dim} block (expected Tet10 = 11)"),
                ))
            }
        };
        if dim == 3 && etype != 11 {
            return Err(FemError::parse(
                "mesh.msh",
                format!("3D element type {etype} is not a second-order tetrahedron (Tet10 = 11)"),
            ));
        }
        for _ in 0..count {
            let _tag = et.next_u64()?;
            let mut nodes = [0u64; 10];
            for slot in nodes.iter_mut().take(nodes_per) {
                *slot = et.next_u64()?;
            }
            if etype == 11 {
                raw_elements.push(nodes);
            }
        }
    }
    if raw_elements.is_empty() {
        return Err(FemError::MeshFailed {
            detail: "the mesh contains no second-order tetrahedra".into(),
        });
    }

    let node_text =
        section(text, "Nodes").ok_or_else(|| FemError::parse("mesh.msh", "no $Nodes section"))?;
    let mut nt = Tokens {
        it: node_text.split_ascii_whitespace(),
        section: "$Nodes",
    };
    let n_node_blocks = nt.next_u64()?;
    let _n_nodes = nt.next_u64()?;
    let _min = nt.next_u64()?;
    let _max = nt.next_u64()?;
    let mut coords: BTreeMap<u64, Vec3> = BTreeMap::new();
    for _ in 0..n_node_blocks {
        let _dim = nt.next_i64()?;
        let _entity = nt.next_i64()?;
        let parametric = nt.next_i64()?;
        let count = nt.next_u64()? as usize;
        if parametric != 0 {
            return Err(FemError::parse(
                "mesh.msh",
                "parametric node coordinates are not supported",
            ));
        }
        let mut tags = Vec::with_capacity(count);
        for _ in 0..count {
            tags.push(nt.next_u64()?);
        }
        for tag in tags {
            let p = [nt.next_f64()?, nt.next_f64()?, nt.next_f64()?];
            if coords.insert(tag, p).is_some() {
                return Err(FemError::parse(
                    "mesh.msh",
                    format!("node tag {tag} defined twice"),
                ));
            }
        }
    }

    // Compact to used nodes, ordered by tag.
    let mut used: BTreeMap<u64, u32> = BTreeMap::new();
    for el in &raw_elements {
        for &t in el {
            used.insert(t, 0);
        }
    }
    let mut nodes = Vec::with_capacity(used.len());
    for (i, (tag, slot)) in used.iter_mut().enumerate() {
        let p = coords.get(tag).ok_or_else(|| {
            FemError::parse(
                "mesh.msh",
                format!("element references undefined node tag {tag}"),
            )
        })?;
        *slot = i as u32;
        nodes.push(*p);
    }
    // gmsh Tet10 order: corners, then edges (0,1),(1,2),(2,0),(3,0),(3,2),(3,1).
    // CalculiX / VTK order: ... (0,3),(1,3),(2,3) — swap the last two.
    const GMSH_TO_CCX: [usize; 10] = [0, 1, 2, 3, 4, 5, 6, 7, 9, 8];
    let mut elements = Vec::with_capacity(raw_elements.len());
    for el in &raw_elements {
        let mut c = [0u32; 10];
        for (k, &src) in GMSH_TO_CCX.iter().enumerate() {
            c[k] = used[&el[src]];
        }
        elements.push(c);
    }
    let mut mesh = TetMesh { nodes, elements };
    // Orientation fix (gmsh already writes positive tets; this is a guard).
    for e in 0..mesh.elements.len() {
        let v = mesh.corner_volume(e);
        if v == 0.0 || !v.is_finite() {
            let c = mesh.centroid(e);
            return Err(FemError::MeshFailed {
                detail: format!(
                    "degenerate (zero-volume) tetrahedron near ({:.3}, {:.3}, {:.3}) mm",
                    c[0], c[1], c[2]
                ),
            });
        }
        if v < 0.0 {
            // Swap corners 1 and 2: edges (0,1)<->(0,2)=(2,0), (1,2) stays, (1,3)<->(2,3).
            let el = &mut mesh.elements[e];
            el.swap(1, 2);
            el.swap(4, 6);
            el.swap(8, 9);
        }
    }
    Ok(mesh)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// One unit Tet10, written the way gmsh writes it (gmsh mid-edge order).
    fn one_tet_msh(swap_orientation: bool) -> String {
        let (c1, c2) = if swap_orientation { (3, 2) } else { (2, 3) };
        format!(
            "$MeshFormat\n4.1 0 8\n$EndMeshFormat\n$Nodes\n1 10 1 10\n3 1 0 10\n1\n2\n3\n4\n5\n6\n7\n8\n9\n10\n\
             0 0 0\n1 0 0\n0 1 0\n0 0 1\n0.5 0 0\n0.5 0.5 0\n0 0.5 0\n0 0 0.5\n0 0.5 0.5\n0.5 0 0.5\n$EndNodes\n\
             $Elements\n1 1 1 1\n3 1 11 1\n1 1 {c1} {c2} 4 {m01} 6 {m20} 8 {t1} {t2}\n$EndElements\n",
            m01 = if swap_orientation { 7 } else { 5 },
            m20 = if swap_orientation { 5 } else { 7 },
            t1 = if swap_orientation { 10 } else { 9 },
            t2 = if swap_orientation { 9 } else { 10 },
        )
    }

    /// A mesh with the given 10-node connectivity (coordinates irrelevant).
    fn topo(n: usize, elements: Vec<[u32; 10]>) -> TetMesh {
        TetMesh {
            nodes: vec![[0.0; 3]; n],
            elements,
        }
    }

    #[test]
    fn node_components_never_split_a_connected_piece() {
        // Regression (review W4b #1): element 2 first links its corner 5 under
        // node 3's root, then — with a stale root — re-parented 5 under 2, cutting
        // {3, 4} off as a phantom piece with no element of its own.
        let e1 = [3, 4, 4, 4, 4, 4, 4, 4, 4, 4];
        let e2 = [5, 4, 2, 2, 2, 2, 2, 2, 2, 2];
        let (labels, n) = topo(6, vec![e1, e2]).node_components();
        assert_eq!(n, 1, "{labels:?}");
        for v in [2, 3, 4, 5] {
            assert_eq!(labels[v], 0);
        }
        // Nodes no element references (0, 1) form no piece.
        assert_eq!(labels[0], usize::MAX);
        assert_eq!(labels[1], usize::MAX);
        // Two genuinely separate pieces stay two, numbered by lowest node.
        let a = [0, 1, 1, 1, 1, 1, 1, 1, 1, 1];
        let b = [3, 2, 2, 2, 2, 2, 2, 2, 2, 2];
        let (labels, n) = topo(4, vec![b, a]).node_components();
        assert_eq!(n, 2);
        assert_eq!((labels[0], labels[1], labels[2], labels[3]), (0, 0, 1, 1));
    }

    #[test]
    fn parses_one_tet10_and_reorders_mid_nodes() {
        let m = parse_msh(&one_tet_msh(false), 10).unwrap();
        assert_eq!(m.nodes.len(), 10);
        assert_eq!(m.elements.len(), 1);
        // gmsh node 9 is on edge (3,2) and 10 on (3,1): CalculiX wants (1,3) then (2,3).
        let el = m.elements[0];
        assert_eq!(m.nodes[el[8] as usize], [0.5, 0.0, 0.5]);
        assert_eq!(m.nodes[el[9] as usize], [0.0, 0.5, 0.5]);
        assert!(m.corner_volume(0) > 0.0);
        let f = m.boundary_facets();
        assert_eq!(f.len(), 4);
        let area: f64 = f.iter().map(|f| f.area).sum();
        assert!((area - (1.5 + 3f64.sqrt() / 2.0)).abs() < 1e-12);
        for facet in &f {
            // Outward: the normal points away from the element centroid.
            let c = m.centroid(0);
            assert!(dot(facet.normal, sub(facet.centroid, c)) > 0.0);
            // Mid-edge nodes sit between their corners.
            let p = |i: u32| m.nodes[i as usize];
            for (k, (a, b)) in [(0, 1), (1, 2), (2, 0)].iter().enumerate() {
                let mid = p(facet.nodes[3 + k]);
                let (pa, pb) = (p(facet.nodes[*a]), p(facet.nodes[*b]));
                for (d, md) in mid.iter().enumerate() {
                    assert!((md - (pa[d] + pb[d]) / 2.0).abs() < 1e-12);
                }
            }
        }
    }

    #[test]
    fn inverted_tet_is_reoriented() {
        let m = parse_msh(&one_tet_msh(true), 10).unwrap();
        assert!(m.corner_volume(0) > 0.0);
        let el = m.elements[0];
        let p = |i: usize| m.nodes[el[i] as usize];
        let pairs = [(0, 1), (1, 2), (2, 0), (0, 3), (1, 3), (2, 3)];
        for (k, (a, b)) in pairs.iter().enumerate() {
            let mid = p(4 + k);
            for (d, md) in mid.iter().enumerate() {
                assert!((md - (p(*a)[d] + p(*b)[d]) / 2.0).abs() < 1e-12, "edge {k}");
            }
        }
    }

    #[test]
    fn element_cap_checked_from_header() {
        assert!(matches!(
            parse_msh(&one_tet_msh(false), 0),
            Err(FemError::ElementCapExceeded {
                count: 1,
                cap: 0,
                estimated: false
            })
        ));
    }

    #[test]
    fn rejects_non_ascii_and_bad_types() {
        let bin = one_tet_msh(false).replace("4.1 0 8", "4.1 1 8");
        assert!(matches!(parse_msh(&bin, 10), Err(FemError::Parse { .. })));
        let lin = one_tet_msh(false).replace("3 1 11 1", "3 1 4 1");
        assert!(parse_msh(&lin, 10).is_err());
    }

    #[test]
    fn driver_pins_every_option_once_in_place() {
        let opts = MeshOptions {
            size: 2.0,
            local: vec![LocalSize {
                min: [0.0; 3],
                max: [1.0; 3],
                size: 0.5,
            }],
            curvature: Some(CurvatureSizing {
                elements_per_turn: 12,
                min_size: 0.75,
            }),
            element_cap: 1000,
            timeout: Duration::from_secs(60),
        };
        let script = driver_script(&Geometry::Step(Vec::new()), &opts);
        let line_of = |needle: &str| {
            let hits: Vec<usize> = script
                .lines()
                .enumerate()
                .filter(|(_, l)| l.trim() == needle)
                .map(|(i, _)| i)
                .collect();
            assert_eq!(hits.len(), 1, "`{needle}` must appear once:\n{script}");
            hits[0]
        };
        let load = line_of("Merge \"model.step\";");
        let mesh = line_of("Mesh 3;");
        let fields = line_of("Background Field = 2;");
        let mut names = std::collections::BTreeSet::new();
        for (list, before) in [(PINNED_IMPORT_OPTIONS, load), (PINNED_MESH_OPTIONS, mesh)] {
            for (name, value) in list {
                assert!(names.insert(*name), "{name} pinned twice");
                // Every assignment of the option is this one line.
                let set = script
                    .lines()
                    .filter(|l| l.trim_start().starts_with(&format!("{name} =")))
                    .count();
                assert_eq!(set, 1, "{name} assigned {set} times");
                let at = line_of(&format!("{name} = {value};"));
                assert!(at < before, "{name} must be set before line {before}");
            }
        }
        // The h-dependent sizes and the refinement fields come before meshing too,
        // each assigned once; the floor is the smaller of the curvature floor and
        // the local box size (0.5 < 0.75), so it never coarsens the box.
        for (name, line) in [
            ("Mesh.MeshSizeMax", "Mesh.MeshSizeMax = 2e0;"),
            ("Mesh.MeshSizeMin", "Mesh.MeshSizeMin = 5e-1;"),
            (
                "Mesh.MeshSizeFromCurvature",
                "Mesh.MeshSizeFromCurvature = 12;",
            ),
        ] {
            assert!(names.insert(name), "{name} pinned twice");
            let set = script
                .lines()
                .filter(|l| l.trim_start().starts_with(&format!("{name} =")))
                .count();
            assert_eq!(set, 1, "{name} assigned {set} times");
            assert!(line_of(line) < mesh, "{line}");
        }
        assert!(fields < mesh);
        // Off: no curvature sizing and no floor.
        let off = driver_script(
            &Geometry::Step(Vec::new()),
            &MeshOptions {
                curvature: None,
                ..opts.clone()
            },
        );
        assert!(off.contains("Mesh.MeshSizeMin = 0e0;\n"), "{off}");
        assert!(off.contains("Mesh.MeshSizeFromCurvature = 0;\n"), "{off}");
        // Names gmsh 4.12 does not know (4.14-only spellings) would fail there.
        for name in [
            "Mesh.MinCircleNodes",
            "Mesh.MinCurveNodes",
            "Mesh.MinLineNodes",
        ] {
            assert!(!names.contains(name), "{name} is unknown to gmsh 4.12");
        }
    }

    #[test]
    fn curvature_refinement_scales_with_the_level_like_h() {
        let c = CurvatureRefinement::default();
        assert_eq!(
            c.at(2.0, 1.0),
            Some(CurvatureSizing {
                elements_per_turn: 12,
                min_size: 0.5,
            })
        );
        // The refined level (r = 0.6): 12 / 0.6 = 20 per turn, the floor 1.2 / 4 mm —
        // every curvature size and the floor shrink by r, like h.
        let r = c.at(1.2, 0.6).unwrap();
        assert_eq!(r.elements_per_turn, 20);
        assert!((r.min_size - 0.3).abs() < 1e-12);
        assert_eq!(CurvatureRefinement::OFF.at(2.0, 1.0), None);
        assert!(CurvatureRefinement::OFF.check().is_ok());
        for bad in [0.0, -0.1, 1.5, f64::NAN] {
            let c = CurvatureRefinement {
                min_size_fraction: bad,
                ..CurvatureRefinement::default()
            };
            assert!(c.check().is_err(), "{bad}");
        }
        // A level's floor above h, or zero elements per turn, is malformed.
        let mut opts = MeshOptions {
            size: 1.0,
            local: Vec::new(),
            curvature: Some(CurvatureSizing {
                elements_per_turn: 12,
                min_size: 2.0,
            }),
            element_cap: 10,
            timeout: Duration::from_secs(1),
        };
        assert!(check_options(&opts).is_err());
        opts.curvature = Some(CurvatureSizing {
            elements_per_turn: 0,
            min_size: 0.25,
        });
        assert!(check_options(&opts).is_err());
        opts.curvature = c.at(1.0, 1.0);
        assert!(check_options(&opts).is_ok());
    }

    #[test]
    fn components_split_disjoint_pieces() {
        let mut m = parse_msh(&one_tet_msh(false), 10).unwrap();
        let shift = m.nodes.len() as u32;
        let extra: Vec<Vec3> = m.nodes.iter().map(|p| [p[0] + 5.0, p[1], p[2]]).collect();
        m.nodes.extend(extra);
        let mut el2 = m.elements[0];
        for v in el2.iter_mut() {
            *v += shift;
        }
        m.elements.push(el2);
        let (labels, n) = m.node_components();
        assert_eq!(n, 2);
        assert_eq!(labels[0], 0);
        assert_eq!(labels[shift as usize], 1);
    }
}
