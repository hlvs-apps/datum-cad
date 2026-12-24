//! The kernel-agnostic geometry backend interface and generic IR lowering.
//!
//! Milestone 1 replaces the symbolic geometry stub ([`crate::geom_stub`]) with a
//! *real* b-rep kernel — but the kernel stays behind this trait so `datum-core`
//! never depends on OpenCascade. Two implementations exist:
//!
//!  - [`StubBackend`] (this module): a dependency-free backend that records the
//!    construction graph as a tree of [`StubNode`]s. It needs NO OCCT, so
//!    `datum-core` builds and tests on any machine. Its exporters write a tiny,
//!    valid placeholder file (so the `-o` path still produces *something*), but
//!    it cannot produce real geometry.
//!  - `OcctBackend` (the `datum-occt` crate, behind the optional `occt` CLI
//!    feature): lowers the same calls to a real OpenCascade b-rep and exports
//!    valid STL / STEP.
//!
//! ## The arena-`Handle` pattern
//!
//! A [`Handle`] is an opaque index into a `Vec` the *backend* owns. The backend
//! never hands a kernel pointer across the API; the caller only ever names a
//! prior result by its `Handle`. This sidesteps all the cxx ownership/lifetime
//! pain (no `&TopoDS_Shape` escaping the FFI) and keeps the trait object-safe and
//! `dyn`-compatible.
//!
//! ## What lowering does
//!
//! [`lower`] walks the evaluated [`Design`] IR and issues backend calls,
//! computing PART PLACEMENTS:
//!  - `cylinder` -> [`GeometryBackend::cylinder`],
//!  - `bore_hole(blank, d)` -> a coaxial [`GeometryBackend::cut`] of a smaller
//!    cylinder out of the blank (`blank − bore`),
//!  - `union` -> a [`GeometryBackend::compound`] of its placed inputs: the members
//!    stay SEPARABLE (many bodies, exported as many solids), which multi-body
//!    deliverables need. To WELD overlapping solids into ONE cuttable body use `fuse`
//!    -> a folded [`GeometryBackend::fuse`] (a boolean weld),
//!  - `cut` / `cut_opt` -> a [`GeometryBackend::cut`] whose effect is MEASURED
//!    ([`cut_effect`]): one that removes nothing is the hard error `E0468`, never a
//!    silent copy of the base.
//!  - A STRUCTURALLY identical unplaced subtree (128 links from the same call) is built
//!    once per backend and every other instance is a private copy of it — the backend
//!    geometry memo ([`memo`], P2). The IR and every instance's identity and placement
//!    are untouched; `DATUM_GEOM_MEMO=off` turns it off with identical results.
//!  - Each union member's PLACEMENT is the connector-derived solve, not a local
//!    heuristic: [`crate::assembly::build_graph`] + [`crate::assembly::solve`] are
//!    the AUTHORITATIVE positioner. Every member's frame is DERIVED from the
//!    connector graph by propagation from the ground member, with a closed form per
//!    connector kind (the assembly solver's `relative_transform`): a gear mesh
//!    places the mated gear at the center distance `module*(z1+z2)/2`, a bolted/face mate
//!    stacks the part flush along the shared axis, a coaxial seat is identity. The
//!    union lowering simply applies those solved transforms (the OLD per-member `+X`
//!    running-offset heuristic is gone).
//!
//! Determinism caveat (design doc): the DSL/IR are deterministic, but the kernel
//! geometry/meshing is not guaranteed bit-reproducible across platforms. Tests
//! assert *structural* properties (file exists, non-empty, valid header, counts
//! > 0), never byte-identity.

use crate::diag::Diagnostic;
use crate::ir::{
    Design, Envelope, Profile, ProfileId, Quantity, ShapeId, ShapeKind, StandardPart, SubShapeKind,
    SubShapeRef,
};
use crate::span::Span;
use crate::text::centres;

pub mod asset;
pub mod brep;
pub mod display;
pub mod fem;
pub mod memo;
pub mod origin;
pub mod parallel;

pub use parallel::{ArenaBundle, LoweringFork, PARALLEL_LOWERING_ENV};

pub use brep::{
    BSplineCurve2, BSplineCurve3, BSplineSurface, BrepCoedge, BrepCurve, BrepCurve2d, BrepDesc,
    BrepEdge, BrepFace, BrepFrame, BrepLoop, BrepPcurve, BrepShell, BrepSolid, BrepSurface,
    BrepVertex,
};

pub use fem::{
    FemAssemblyCase, FemAssemblyReport, FemBound, FemCase, FemChanges, FemEdgeKind, FemEdgePeak,
    FemExtremum, FemFastener, FemFastenerKind, FemFastenerReport, FemFixture, FemFixtureReport,
    FemForce, FemForceReport, FemGoverningEdge, FemIndeterminate, FemInterfaceModel, FemInvalid,
    FemJointReport, FemLayerPeak, FemLeafGauge, FemLeafLevel, FemLeafRun, FemLevel, FemLimits,
    FemMaterial, FemMember, FemMemberReport, FemMeshSpec, FemOutcome, FemPeakSurface, FemPrint,
    FemQuantity, FemRegionKind, FemReport, FemRun, FemSafetyFactor, FemStage, FemStressMode,
    FemTimings, FemTool, FemVtu, FemZone, FEM_DEFLECTION_TOLERANCE,
};
pub use memo::{GeomMemo, MemoSlot, MemoStats, StructId, GEOM_MEMO_ENV};

/// An opaque handle to a shape owned by a [`GeometryBackend`]. It is an index
/// into a backend-private arena; it is only meaningful to the backend that
/// produced it. Newtyped so it cannot be confused with a [`ShapeId`] (an IR
/// node) or any other index.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Handle(pub usize);

/// A DETERMINISTIC, dependency-free content hash (FNV-1a, 64-bit) of `bytes`,
/// rendered as a fixed 16-char lowercase-hex string (Pillar 5 §4.2). It is a
/// per-build DETERMINISM GUARD: every build re-reads the asset bytes and recomputes
/// this hash, and a hash that cannot be taken is the hard error `E0457` — so a build
/// never silently proceeds on bytes it could not pin. It is a stable, reproducible
/// hash (NEVER a randomly-seeded / SipHash-default hasher, which would break
/// determinism). The OCCT backend hashes the asset's file bytes with this; the
/// dependency-free [`StubBackend`] hashes the asset PATH with it (it does no file
/// I/O), so both record a stable, reproducible hash.
///
/// (A persisted build-fingerprint *layer* that records this hash across runs to
/// reject a stale build is future work — the Approach-C asset manifest, §4.2/§6
/// Phase 4. Today the guard is per-build: the bytes are re-read and re-hashed every
/// build, so practical determinism — same bytes ⇒ same geometry — already holds.)
pub fn fnv1a_hex(bytes: &[u8]) -> String {
    let mut hash = Fnv1a::new();
    hash.update(bytes);
    hash.hex()
}

/// [`fnv1a_hex`] of bytes that come in pieces.
struct Fnv1a(u64);

impl Fnv1a {
    // FNV-1a 64-bit: offset basis 0xcbf29ce484222325, prime 0x100000001b3.
    fn new() -> Fnv1a {
        Fnv1a(0xcbf2_9ce4_8422_2325)
    }

    fn update(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.0 ^= b as u64;
            self.0 = self.0.wrapping_mul(0x0000_0100_0000_01b3);
        }
    }

    fn hex(&self) -> String {
        format!("{:016x}", self.0)
    }
}

/// A RESOLVED reference to a single concrete face of a solid, as a geometric KEY
/// the backend can match a kernel face against. It is the **outward** normal
/// direction plus a representative point ON the face (mm), both computed by the
/// LOWERER (`datum-core`) from the IR — never by the backend. The §3 determinism
/// contract lives entirely on the `datum-core` side: the lowerer SELECTS which
/// faces a tag names and canonically tie-breaks them, then hands the backend these
/// keys; the backend does a pure, order-independent nearest-match lookup (the face
/// whose own centroid is closest to `point` and whose outward normal agrees with
/// `normal`). So the SAME SOURCE names the SAME faces across OCCT versions — the
/// kernel/`TopExp` iteration order never enters the selection.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FaceKey {
    /// A representative point on the face (its centroid), in mm.
    pub point: (f64, f64, f64),
    /// The face's outward unit normal.
    pub normal: (f64, f64, f64),
}

/// A RESOLVED reference to a single concrete edge of a solid, as a geometric KEY the
/// backend can match a kernel edge against (Pillar 2 Phase 2). It is the edge's
/// MIDPOINT (a representative point, mm) plus its LENGTH (mm) — the §3 edge geometric
/// key — both computed by the LOWERER (`datum-core`) from the IR, never by the
/// backend. As with [`FaceKey`], the determinism-critical SELECTION (which tag names
/// which edges, canonically tie-broken per §3) happens upstream in `datum-core`; the
/// backend does a pure, order-independent nearest-midpoint lookup. So the SAME SOURCE
/// names the SAME edges across OCCT versions — the kernel/`TopExp` iteration order
/// never enters the selection.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EdgeKey {
    /// A representative point on the edge (its midpoint), in mm.
    pub point: (f64, f64, f64),
    /// The edge's length, in mm (the last §3 tie-break term, and a disambiguator the
    /// backend can use when two edges' midpoints coincide).
    pub length: f64,
}

/// The MEASURED characteristic of a foreign part's resolved MATE feature (Pillar 5
/// Phase 3). The backend resolves the dominant cylindrical/planar feature by the
/// deterministic §3 rule and measures it; the lowerer reads `diameter` to size a pocket
/// (via [`crate::fit`]) and an insertion bevel — the author never types the foreign
/// part's size (it is a fact of the file, and typing it would let source and file
/// silently disagree).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MateMeasurement {
    /// The feature's characteristic DIAMETER (mm): the cylinder diameter for a
    /// `mate_outer`/`mate_bore`, or the inscribed-circle diameter of a planar
    /// `mate_face`. The pocket nominal Ø is derived from this + the fit clearance band.
    pub diameter: f64,
    /// The feature's axial EXTENT (mm) along the mate axis — the depth the part inserts
    /// to (a cylinder's height; a planar face's `0`). Used to bound the lead-in (E0453:
    /// the lead-in may not exceed the engagement depth).
    pub depth: f64,
    /// The mate AXIS DIRECTION (unit vector): the cylinder's axis for a
    /// `mate_outer`/`mate_bore`, the plane NORMAL for a `mate_face`. It is UNORIENTED as
    /// the kernel returns it — the sign has no physical meaning until it is pinned from
    /// geometry (see [`crate::motion_infer::canonicalize_axis_sign`], which orients it
    /// static→moving for assembly-motion inference). `[0, 0, 0]` only if the backend has
    /// no real axis (the dependency-free stub's placeholder).
    pub axis_dir: [f64; 3],
    /// A point ON the mate axis (mm) — a location the axis line passes through (the
    /// cylinder-axis / plane location). Together with [`Self::axis_dir`] this fixes the
    /// mate axis as a LINE, which the coaxiality test compares between two parts.
    pub axis_loc: [f64; 3],
}

/// The axis-aligned bounding box (mm) of a solid — its `min` and `max` corners in
/// world coordinates. The OCCT backend measures it with `Bnd_Box` +
/// `BRepBndLib::Add` (the same exact-geometry box `bounding_extent` uses). Holds
/// `f64` corners, so it matches the [`MateMeasurement`] derive set (`PartialEq`, NOT
/// `Eq`/`Hash`). A backend that cannot measure returns an `Err`, never a fabricated
/// box.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct BBox {
    /// The corner with the minimum `(x, y, z)`.
    pub min: [f64; 3],
    /// The corner with the maximum `(x, y, z)`.
    pub max: [f64; 3],
}

/// A finished full-circumference cylindrical surface relative to a guide
/// locator. The origin lies at locator Z = 0 and the axis points towards +Z.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CylindricalSpan {
    pub radius: f64,
    pub origin: [f64; 3],
    pub axis: [f64; 3],
    pub axial: [f64; 2],
}

/// A finished full-ring CONICAL surface relative to a guide locator — the lead-in
/// ([`GeometryBackend::conical_spans`]). The origin lies at locator Z = 0 and the axis
/// points towards +Z; `radius[k]` is the cone's radius at `axial[k]`, and `axial` is
/// ascending. A cone face that does not cover a complete ring is not reported at all.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ConicalSpan {
    /// The axial limits (mm) of the ring, ascending.
    pub axial: [f64; 2],
    /// The radius (mm) at `axial[0]` and at `axial[1]`.
    pub radius: [f64; 2],
    pub origin: [f64; 3],
    pub axis: [f64; 3],
}

/// One component of an assembled STEP export
/// ([`GeometryBackend::write_step_assembly`]): a placed solid, its product name, and
/// its display colour (linear RGB in `0..=1`).
#[derive(Clone, Debug, PartialEq)]
pub struct AssemblyStepItem {
    /// The solid, already at its assembled pose.
    pub handle: Handle,
    /// The STEP product / instance name.
    pub name: String,
    /// The colour, `[r, g, b]` in `0..=1`.
    pub rgb: [f64; 3],
}

/// The result of [`GeometryBackend::section`]: an axis-aligned SECTION of a solid (the
/// `datum draw --section` view).
///
/// `remainder` is the kept half of the solid (the material on the requested side of the
/// cut plane), a new arena handle the drawing HLR-projects like any solid. `faces` are the
/// CUT faces — the new material exposed on the plane, the region a section view hatches —
/// each as the 3D segments (mm) of its boundary loops (outer + holes), ORIENTED along the
/// face's wires (so a shoelace / Green's-theorem sum over a face gives its signed area).
/// Curved boundary edges are tessellated deterministically by the backend; segment
/// endpoints at shared vertices are bit-identical, so every loop closes exactly.
#[derive(Clone, Debug, PartialEq)]
pub struct SectionCut {
    /// The kept half of the sectioned solid.
    pub remainder: Handle,
    /// The cut faces, each as its oriented boundary segments `[a, b]` in 3D (mm).
    pub faces: Vec<Vec<[[f64; 3]; 2]>>,
}

/// A triangulated surface mesh of a built solid, as data instead of an STL file: the
/// export's 3MF file and the parametric export's turning check read it. (The viewer's mesh
/// is [`display::DisplayMesh`].) Positions are in mm; `tris` indexes into `positions`
/// (3 indices per triangle).
///
/// It is a plain data type — `datum-core` stays OCCT-free — produced by
/// [`GeometryBackend::triangulate`], which meshes the shape with the SAME
/// deflection-based tessellation as [`GeometryBackend::write_stl`] (so it matches
/// the STL). The vertex/triangle ordering is deterministic for a given
/// deflection (faces and per-face triangulation are walked in kernel index order).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TriMesh {
    /// The mesh vertices, each `[x, y, z]` in mm.
    pub positions: Vec<[f64; 3]>,
    /// The triangles, each a triple of indices into `positions` (counter-clockwise
    /// when viewed from outside, after applying face orientation).
    pub tris: Vec<[u32; 3]>,
}

/// Whether a projected drawing edge is directly VISIBLE or HIDDEN behind material.
/// Hidden edges (a through-bore seen edge-on, the back corners of an iso box) are drawn
/// DASHED — the engineering convention — so an occluded feature is shown, never dropped.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EdgeKind {
    /// Directly visible from the view direction — drawn solid.
    Visible,
    /// Occluded behind material — drawn dashed.
    Hidden,
}

/// One straight 2D segment of a projected drawing view, in the view's own 2D frame
/// (mm, the HLR projector's XY plane). Curved projected edges are pre-tessellated into
/// these by the backend with FIXED point-count constants (determinism). Holds `f64`
/// coordinates, so it matches the [`MateMeasurement`]/[`EdgeKey`] derive set
/// (`PartialEq`, NOT `Eq`/`Hash`). `kind` tags it visible (solid) or hidden (dashed).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Segment2D {
    /// One endpoint `(x, y)` of the segment, in mm on the projection plane.
    pub a: (f64, f64),
    /// The other endpoint `(x, y)` of the segment, in mm on the projection plane.
    pub b: (f64, f64),
    /// Whether this edge is directly visible (solid) or hidden behind material (dashed).
    pub kind: EdgeKind,
}

/// What [`GeometryBackend::project_hlr_bodies`] draws, all in one 2D frame.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct BodyDrawing {
    /// The segments of every body, in the order they were asked for.
    pub bodies: Vec<Vec<Segment2D>>,
    /// Those of all lines together.
    pub lines: Vec<Segment2D>,
}

/// THE determinism knob for projected-drawing coordinates: round `v` to 1e-4 mm
/// (0.1 µm — finer than any drawing needs, coarser than kernel ULP noise) and
/// normalize `-0.0 → 0.0`.
///
/// A real kernel emits projected vertices that differ by sub-ULP noise across runs /
/// OCCT versions; quantizing every coordinate at the source (the `OcctBackend`
/// wrapper, before [`canonicalize_segments`] orders them) collapses that noise so the
/// same solid yields a byte-identical SVG on a fixed platform. The `-0.0 → 0.0`
/// normalization keeps `f64::total_cmp` and `format_value` from distinguishing the two
/// zeros.
pub fn quantize(v: f64) -> f64 {
    let q = (v * 1.0e4).round() / 1.0e4;
    // Normalize signed zero so total_cmp / formatting never split -0.0 from 0.0.
    if q == 0.0 {
        0.0
    } else {
        q
    }
}

/// Canonicalize a freshly-projected segment list into the determinism-critical order
/// the writer relies on. The kernel emits segments in whatever `TopExp` order it
/// pleases (NOT stable across runs / OCCT versions), so this — NOT the backend — fixes
/// the order, kernel-free and unit-tested:
///
///  1. [`quantize`] every coordinate (collapse sub-ULP noise to 1e-4 mm).
///  2. Canonicalize each segment so `a <= b`, comparing the `(x, y)` tuples with
///     [`f64::total_cmp`] (swap the endpoints when `b < a`), so a segment and its
///     reverse become identical. `kind` rides along unchanged.
///  3. Sort the Vec by `f64::total_cmp` over the full tuple `(a.0, a.1, b.0, b.1)` —
///     full precision AFTER quantize, a collision-free TOTAL order (NOT rounded keys) —
///     with `kind` as a FINAL tiebreaker where `Visible` sorts BEFORE `Hidden`.
///  4. Dedup by GEOMETRY only (ignoring `kind`), keeping the FIRST of each equal-geometry
///     run. Because Visible sorts first, an edge that is visible in one HLR set and hidden
///     in another renders ONCE, as Visible — "visible wins", so an occluded duplicate of a
///     visible edge never also draws dashed.
///
/// The result is a deterministic function of the (quantized) segment SET, so two runs
/// over the same solid produce the same Vec and hence the same SVG.
pub fn canonicalize_segments(segs: Vec<Segment2D>) -> Vec<Segment2D> {
    // Quantize every coordinate, then orient each segment canonically (a <= b). `kind`
    // is preserved on each segment.
    let mut out: Vec<Segment2D> = segs
        .into_iter()
        .map(|s| {
            let a = (quantize(s.a.0), quantize(s.a.1));
            let b = (quantize(s.b.0), quantize(s.b.1));
            // total_cmp gives a total order even in the presence of NaN/-0.0; orient
            // so the smaller endpoint is `a` and a reversed duplicate collapses.
            if point_total_cmp(b, a) == std::cmp::Ordering::Less {
                Segment2D {
                    a: b,
                    b: a,
                    kind: s.kind,
                }
            } else {
                Segment2D { a, b, kind: s.kind }
            }
        })
        .collect();

    // A total order over the full (quantized, full-precision) geometry tuple —
    // collision-free — then `kind` as a FINAL tiebreaker (Visible < Hidden), so among
    // equal-geometry duplicates the Visible one sorts first.
    out.sort_by(|x, y| {
        point_total_cmp(x.a, y.a)
            .then_with(|| point_total_cmp(x.b, y.b))
            .then_with(|| edge_kind_ord(x.kind).cmp(&edge_kind_ord(y.kind)))
    });
    // Dedup by GEOMETRY only (ignoring `kind`): the kept first-of-run is the Visible one
    // if any duplicate was Visible (visible wins). PartialEq on the endpoints is exact
    // f64 equality, which is fine post-quantize.
    out.dedup_by(|x, y| x.a == y.a && x.b == y.b);
    out
}

/// Sort rank for [`EdgeKind`] so `Visible` orders before `Hidden` (visible-wins dedup).
fn edge_kind_ord(k: EdgeKind) -> u8 {
    match k {
        EdgeKind::Visible => 0,
        EdgeKind::Hidden => 1,
    }
}

/// A total order over a 2D point, comparing `x` then `y` with [`f64::total_cmp`] (a
/// NaN-safe, signed-zero-safe total order — never `partial_cmp().unwrap()`).
fn point_total_cmp(p: (f64, f64), q: (f64, f64)) -> std::cmp::Ordering {
    p.0.total_cmp(&q.0).then_with(|| p.1.total_cmp(&q.1))
}

/// The DERIVED geometry of a `pocket_to_fit` node (Pillar 5 Phase 3): its computed
/// pocket diameter and the placement (centre + top-Z + engagement depth) the cutter and
/// the bevel-mouth both read, so they agree exactly. Kept as a named struct (not a wide
/// tuple) for clarity.
#[derive(Clone, Copy, Debug, PartialEq)]
struct PocketGeometry {
    /// The DERIVED pocket diameter (mm): the measured mate Ø + the fit band.
    diameter: f64,
    /// The pocket centre on the base footprint (mm).
    cx: f64,
    cy: f64,
    /// The top-Z (mm) the pocket sinks from (the base's top face).
    top_z: f64,
    /// The pocket depth (mm) — the base height.
    depth: f64,
}

/// A RESOLVED sweep path — the EXACT, fully-parameterized spine the backend threads
/// a profile along (Pillar 2 Phase 3). The lowerer (`datum-core`) VALIDATES the path
/// (E0440 on a degenerate one) and hands the backend the canonical parameters; the
/// backend builds the EXACT analytic curve (a true circular arc / a B-spline helix
/// through fixed sample points), NOT a polyline. This is BOTH determinism-correct
/// (the curve is fully determined by the parameters — there is no kernel-order or
/// segment-count freedom, the §3 contract) AND geometry-correct (a true arc sweeps a
/// true torus segment; a polyline spine would mis-measure on the kinks). The path
/// STARTS at the local origin (where the profile's `Z = 0` section sits), so the
/// swept solid begins at the profile plane.
///
/// The `points` field carries a deterministic, FIXED-resolution sampling of the
/// spine that the lowerer also computes (for the stub backend, which records the
/// point count, and as the helix sample set the OCCT backend interpolates). The
/// `kind` carries the exact analytic parameters the OCCT backend uses to build the
/// precise curve.
#[derive(Clone, Debug, PartialEq)]
pub struct PathSpec {
    /// The exact analytic shape of the spine (an arc or a helix), with its canonical
    /// parameters, so the OCCT backend can build the PRECISE curve.
    pub kind: PathSpecKind,
    /// A deterministic, FIXED-resolution `(x, y, z)` mm sampling of the spine, the
    /// first AT the origin. Used by the stub backend (records the count) and as the
    /// helix interpolation points the OCCT backend builds a B-spline through. At least
    /// two points (a degenerate single-point path is rejected upstream as E0440).
    pub points: Vec<(f64, f64, f64)>,
}

/// The exact analytic shape + parameters of a resolved sweep [`PathSpec`], so the
/// backend builds the PRECISE spine curve (not a polyline). All lengths/angles are
/// the validated, canonical values the lowerer computed from the IR.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PathSpecKind {
    /// A circular arc of `radius` (mm) swept through `angle` (rad), in the X-Z plane,
    /// starting at the origin tangent to `+Z`, curving toward `+X` (centre at
    /// `(radius, 0, 0)`). The OCCT backend builds it as a single exact circular-arc
    /// edge.
    Arc { radius: f64, angle: f64 },
    /// A helix about an axis parallel to `+Z` through `(-radius, 0, 0)`: `radius`
    /// (mm), axial rise `pitch` (mm) per turn, for `turns` revolutions, starting at
    /// the origin. The OCCT backend builds it as a B-spline through the sampled
    /// `points` (a helix is not a single analytic OCCT edge primitive, but its sample
    /// set is exact and fixed-resolution, so it stays deterministic).
    Helix { radius: f64, pitch: f64, turns: f64 },
}

/// An axis in a profile's own `Z = 0` section plane — the line a
/// [`GeometryBackend::revolve_profile`] spins the profile about. `point` is a point on the
/// axis and `dir` its direction (need not be unit length; MUST be non-zero), both in the
/// profile's `(x, y)` coordinates (mm).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ProfileAxis {
    /// A point on the axis, `(x, y)` mm in the profile plane.
    pub point: (f64, f64),
    /// The axis direction `(dx, dy)` in the profile plane (non-zero; normalized by the
    /// backend).
    pub dir: (f64, f64),
}

impl ProfileAxis {
    /// The profile's own `+Y` axis through its origin — draw the section as
    /// `(x = radius, y = height)` and it revolves exactly like the rectangular
    /// [`GeometryBackend::revolve`] section (radial `+X`, axial `+Z`).
    pub const Y: ProfileAxis = ProfileAxis {
        point: (0.0, 0.0),
        dir: (0.0, 1.0),
    };
}

/// Why a [`GeometryBackend::revolve_profile`] request is degenerate, decided WITHOUT
/// geometry by [`validate_revolve_profile`] (both backends run it first, so the front-end
/// can run it too and map each variant to its own E-code). The one geometric defect — a
/// profile that crosses its axis — needs the kernel and comes back as a backend `Err`
/// (see [`GeometryBackend::revolve_profile`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum RevolveDefect {
    /// The axis point or direction has a non-finite component.
    NonFiniteAxis,
    /// The axis direction is (numerically) zero — there is no axis to spin about.
    ZeroAxis,
    /// The angle is non-finite, `<= 0`, or more than a full turn (`2π`).
    AngleOutOfRange {
        /// The offending angle (radians).
        angle: f64,
    },
}

impl std::fmt::Display for RevolveDefect {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            RevolveDefect::NonFiniteAxis => {
                f.write_str("the revolve axis point and direction must be finite")
            }
            RevolveDefect::ZeroAxis => f.write_str("the revolve axis direction must be non-zero"),
            RevolveDefect::AngleOutOfRange { angle } => write!(
                f,
                "the revolve angle must be greater than 0 and at most 2π (got {angle} rad)"
            ),
        }
    }
}

/// Validate the geometry-free half of a [`GeometryBackend::revolve_profile`] request: a
/// finite, non-zero axis and an angle in `(0, 2π]` (a hair of float slack above `2π` is
/// accepted as a full turn). The single source of truth both backends run.
pub fn validate_revolve_profile(axis: ProfileAxis, angle: f64) -> Result<(), RevolveDefect> {
    let (px, py) = axis.point;
    let (dx, dy) = axis.dir;
    if ![px, py, dx, dy].iter().all(|v| v.is_finite()) {
        return Err(RevolveDefect::NonFiniteAxis);
    }
    if dx.hypot(dy) <= 1e-12 {
        return Err(RevolveDefect::ZeroAxis);
    }
    if !angle.is_finite() || angle <= 0.0 || angle > std::f64::consts::TAU + 1e-9 {
        return Err(RevolveDefect::AngleOutOfRange { angle });
    }
    Ok(())
}

/// The hard ceiling on a [`PointPathSpec`]'s point count. The point list is an UNTRUSTED,
/// computed input (a list comprehension) that drives non-fuel-limited backend work (the
/// spline fit, the per-station frame / fold checks), so it is bounded like
/// [`MAX_PATH_SEGMENTS`]. 10 000 points samples a 2.4 m conveyor loop every 0.25 mm.
pub const MAX_POINT_PATH_POINTS: usize = 10_000;

/// Two consecutive [`PointPathSpec`] points closer than this (mm) COINCIDE — a repeated
/// point, which leaves the spline fit undefined (a zero-length span). Also the floor below
/// which a loop's points count as collinear.
pub const POINT_PATH_MIN_SPACING: f64 = 1e-4;

/// The `up` control of a [`PointPathSpec`]: which way the swept profile's local `+Y`
/// points at every station of the spine.
#[derive(Clone, Debug, PartialEq)]
pub enum PathUp {
    /// One direction for the whole path (need not be unit length; MUST be non-zero) — a
    /// flat or gently ramped track with the profile kept upright.
    Fixed((f64, f64, f64)),
    /// One direction PER POINT (same count and order as the points; each non-zero; two
    /// consecutive ones — and a loop's last and first — at most 90° apart), blended
    /// smoothly between the points (a C1 cubic on the spine's own point parameters). For a
    /// path that turns toward vertical (a tower), or a banked one: the profile's `+Y`
    /// follows the given directions instead of one fixed axis.
    PerPoint(Vec<(f64, f64, f64)>),
}

/// A resolved POINT-PATH sweep request (W3 `point_path(points)` + `up`): the ordered spine
/// points, whether the spine closes into a loop, and the `up` control that keeps the swept
/// profile upright. Consumed by [`GeometryBackend::sweep_point_path`].
///
/// The SPINE is a C2 cubic B-spline INTERPOLATING every point at its chord-length
/// parameter (it passes exactly through each point); for a `closed` loop it is periodic —
/// smooth through the seam as well — and the closing span runs from the last point back to
/// the first, which must NOT be repeated. At every station the profile's local `+Z` runs
/// along the TRUE spine tangent (each section is perpendicular to the path) and its local
/// `+Y` along the `up` direction there with its tangential part removed; local `+X` is
/// `Y × Z` (to the LEFT of travel for an upward `up`). The section therefore never twists
/// or flips — unlike a Frenet frame, which flips at every inflection and is undefined on
/// straights.
#[derive(Clone, Debug, PartialEq)]
pub struct PointPathSpec {
    /// The ordered spine points `(x, y, z)` mm. Open: at least 2; closed: at least 3,
    /// the first NOT repeated at the end. At most [`MAX_POINT_PATH_POINTS`].
    pub points: Vec<(f64, f64, f64)>,
    /// Whether the spine is a closed loop (last point joins the first smoothly).
    pub closed: bool,
    /// The `up` control. The path must never run within 1° of the `up` in force at that
    /// station (the frame `(tangent, up)` degenerates there).
    pub up: PathUp,
}

/// A resolved SEGMENT-PATH sweep request ([`crate::segment_path::SegmentPath::sweep_spec`]):
/// the exact pieces of the spine between consecutive `joints`, each joint the frame the
/// profile is seated in there (local `+Z` along the tangent). Consumed by
/// [`GeometryBackend::sweep_segment_path`].
#[derive(Clone, Debug, PartialEq)]
pub struct SegmentSweepSpec {
    /// The section frames at both ends of every piece: one more than the pieces.
    pub joints: Vec<crate::path_frame::PathFrame>,
    /// The pieces, in order.
    pub pieces: Vec<SweepPiece>,
}

/// One piece of a [`SegmentSweepSpec`], from its joint to the next.
#[derive(Clone, Debug, PartialEq)]
pub enum SweepPiece {
    /// Straight: the section is carried along without turning.
    Line,
    /// A circular arc: the section turns as a rigid body about the axis through `centre`.
    Arc {
        /// The arc's centre (mm).
        centre: [f64; 3],
        /// The unit axis; the turn is right-handed about it.
        axis: [f64; 3],
        /// The angle turned (rad, positive).
        angle: f64,
    },
    /// A stretch of the C2 cubic through `points` at the parameters `params` with the unit
    /// tangents `tangents` at its ends, kept upright (`+Z`).
    Spline {
        /// The points (mm).
        points: Vec<[f64; 3]>,
        /// Their parameters, ascending from `0`.
        params: Vec<f64>,
        /// The curve's derivative at its first and last point.
        tangents: [[f64; 3]; 2],
        /// The stretch's start (a parameter).
        from: f64,
        /// The stretch's end (a parameter).
        to: f64,
    },
}

impl SegmentSweepSpec {
    /// What is malformed in the request, if anything: both backends run this first.
    pub fn defect(&self) -> Option<&'static str> {
        if self.pieces.is_empty() || self.joints.len() != self.pieces.len() + 1 {
            return Some("a segment path needs one piece between every two joints");
        }
        let finite = |v: &[f64]| v.iter().all(|x| x.is_finite());
        let framed = self
            .joints
            .iter()
            .all(|f| finite(&f.origin) && finite(&f.x) && finite(&f.y) && finite(&f.z));
        let sound = self.pieces.iter().all(|p| match p {
            SweepPiece::Line => true,
            SweepPiece::Arc {
                centre,
                axis,
                angle,
            } => {
                finite(centre)
                    && finite(axis)
                    && *angle > 0.0
                    && *angle <= std::f64::consts::TAU + 1e-9
            }
            SweepPiece::Spline {
                points,
                params,
                tangents,
                from,
                to,
            } => {
                points.len() >= 2
                    && points.len() == params.len()
                    && points.iter().all(|p| finite(p))
                    && tangents.iter().all(|t| finite(t))
                    && params.windows(2).all(|w| w[1] > w[0])
                    && params[0] <= *from
                    && from < to
                    && *to <= params[params.len() - 1]
            }
        });
        (!(framed && sound)).then_some("a segment path's piece is degenerate")
    }
}

/// One sample of a point-path spine (see
/// [`GeometryBackend::sample_point_path_spine`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SpineSample {
    /// The spine point (mm).
    pub point: [f64; 3],
    /// The first derivative `dP/du` there (not normalized).
    pub derivative: [f64; 3],
}

/// Why a [`PointPathSpec`] is degenerate, decided WITHOUT geometry by
/// [`validate_point_path`] (both backends run it first, so the front-end can run it too
/// and map each variant to its own E-code). Geometric defects found while sweeping
/// (`up` along the path, a fold, a self-intersection) come back as backend `Err`s — see
/// [`GeometryBackend::sweep_point_path`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PointPathDefect {
    /// Fewer points than the path kind needs (open: 2, closed: 3).
    TooFewPoints {
        /// How many points were given.
        got: usize,
        /// How many this path kind needs.
        min: usize,
    },
    /// More points than [`MAX_POINT_PATH_POINTS`].
    TooManyPoints {
        /// How many points were given.
        got: usize,
        /// The cap.
        max: usize,
    },
    /// Point `index` has a non-finite coordinate.
    NonFinitePoint {
        /// The 0-based index of the bad point.
        index: usize,
    },
    /// Consecutive points `first` and `second` are closer than
    /// [`POINT_PATH_MIN_SPACING`] (for a loop this includes the last point and the
    /// first, i.e. a repeated closing point).
    DuplicatePoint {
        /// The 0-based index of the earlier point.
        first: usize,
        /// The 0-based index of the later point (`0` for a loop's closing pair).
        second: usize,
    },
    /// Every point of a CLOSED path lies on one line: the loop encloses nothing and
    /// folds back on itself. (An open collinear path is a valid straight sweep.)
    CollinearLoop,
    /// An `up` direction is zero or has a non-finite component (`index` = the point for a
    /// [`PathUp::PerPoint`], `0` for a [`PathUp::Fixed`]).
    DegenerateUp {
        /// The 0-based index of the bad direction.
        index: usize,
    },
    /// A [`PathUp::PerPoint`] does not give exactly one direction per point.
    UpCountMismatch {
        /// How many directions were given.
        got: usize,
        /// How many points the path has.
        points: usize,
    },
    /// Two consecutive [`PathUp::PerPoint`] directions (a loop's last and first included)
    /// are more than 90° apart — too sharp to blend into a smooth up field.
    UpTurnTooSharp {
        /// The 0-based index of the earlier point.
        first: usize,
        /// The 0-based index of the later point (`0` for a loop's closing pair).
        second: usize,
    },
}

impl std::fmt::Display for PointPathDefect {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            PointPathDefect::TooFewPoints { got, min } => write!(
                f,
                "a point path needs at least {min} points here (got {got})"
            ),
            PointPathDefect::TooManyPoints { got, max } => {
                write!(f, "a point path may have at most {max} points (got {got})")
            }
            PointPathDefect::NonFinitePoint { index } => {
                write!(f, "point path point {index} is not finite")
            }
            PointPathDefect::DuplicatePoint { first, second } => write!(
                f,
                "point path points {first} and {second} coincide (closer than \
                 {POINT_PATH_MIN_SPACING} mm)"
            ),
            PointPathDefect::CollinearLoop => {
                f.write_str("the points of a closed point path are all collinear")
            }
            PointPathDefect::DegenerateUp { index } => write!(
                f,
                "a point path's `up` must be a finite, non-zero direction (direction {index})"
            ),
            PointPathDefect::UpCountMismatch { got, points } => write!(
                f,
                "a per-point `up` needs one direction per point ({got} directions for \
                 {points} points)"
            ),
            PointPathDefect::UpTurnTooSharp { first, second } => write!(
                f,
                "the `up` directions at points {first} and {second} differ by more than 90°"
            ),
        }
    }
}

/// Validate the geometry-free rules of a [`PointPathSpec`] (see [`PointPathDefect`]), in
/// a fixed order: point count, finiteness, `up` count / degeneracy / turn (index order),
/// consecutive duplicate points (index order), then — for a loop — collinearity. The
/// single source of truth both backends run first.
pub fn validate_point_path(spec: &PointPathSpec) -> Result<(), PointPathDefect> {
    let n = spec.points.len();
    let min = if spec.closed { 3 } else { 2 };
    if n < min {
        return Err(PointPathDefect::TooFewPoints { got: n, min });
    }
    if n > MAX_POINT_PATH_POINTS {
        return Err(PointPathDefect::TooManyPoints {
            got: n,
            max: MAX_POINT_PATH_POINTS,
        });
    }
    for (index, (x, y, z)) in spec.points.iter().enumerate() {
        if !x.is_finite() || !y.is_finite() || !z.is_finite() {
            return Err(PointPathDefect::NonFinitePoint { index });
        }
    }
    let ups: &[(f64, f64, f64)] = match &spec.up {
        PathUp::Fixed(u) => std::slice::from_ref(u),
        PathUp::PerPoint(v) => {
            if v.len() != n {
                return Err(PointPathDefect::UpCountMismatch {
                    got: v.len(),
                    points: n,
                });
            }
            v
        }
    };
    let norm = |u: (f64, f64, f64)| (u.0 * u.0 + u.1 * u.1 + u.2 * u.2).sqrt();
    for (index, &u) in ups.iter().enumerate() {
        let m = norm(u);
        if !m.is_finite() || m <= 1e-12 {
            return Err(PointPathDefect::DegenerateUp { index });
        }
    }
    let pairs = if spec.closed { n } else { n - 1 };
    if ups.len() > 1 {
        for i in 0..pairs {
            let (a, b) = (ups[i], ups[(i + 1) % n]);
            if a.0 * b.0 + a.1 * b.1 + a.2 * b.2 < 0.0 {
                return Err(PointPathDefect::UpTurnTooSharp {
                    first: i,
                    second: (i + 1) % n,
                });
            }
        }
    }
    let dist = |a: (f64, f64, f64), b: (f64, f64, f64)| {
        ((a.0 - b.0).powi(2) + (a.1 - b.1).powi(2) + (a.2 - b.2).powi(2)).sqrt()
    };
    for i in 0..pairs {
        let j = (i + 1) % n;
        if dist(spec.points[i], spec.points[j]) < POINT_PATH_MIN_SPACING {
            return Err(PointPathDefect::DuplicatePoint {
                first: i,
                second: j,
            });
        }
    }
    if spec.closed {
        // The farthest point from the first fixes a line; a loop needs a point off it.
        let a = spec.points[0];
        let mut far = a;
        for &p in &spec.points {
            if dist(a, p) > dist(a, far) {
                far = p;
            }
        }
        let axis = (far.0 - a.0, far.1 - a.1, far.2 - a.2);
        let alen = (axis.0 * axis.0 + axis.1 * axis.1 + axis.2 * axis.2).sqrt();
        let off = spec
            .points
            .iter()
            .map(|p| {
                let v = (p.0 - a.0, p.1 - a.1, p.2 - a.2);
                let c = (
                    v.1 * axis.2 - v.2 * axis.1,
                    v.2 * axis.0 - v.0 * axis.2,
                    v.0 * axis.1 - v.1 * axis.0,
                );
                (c.0 * c.0 + c.1 * c.1 + c.2 * c.2).sqrt() / alen
            })
            .fold(0.0_f64, f64::max);
        if off.is_nan() || off < POINT_PATH_MIN_SPACING {
            return Err(PointPathDefect::CollinearLoop);
        }
    }
    Ok(())
}

/// Where a point lies relative to a region solid — the result of
/// [`GeometryBackend::classify_points`]. Ordered `Outside < OnBoundary < Inside`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum PointClass {
    /// Strictly outside every region solid (farther than the tolerance from it).
    Outside,
    /// Within the tolerance of a region solid's boundary (and inside none).
    OnBoundary,
    /// Strictly inside a region solid.
    Inside,
}

/// One face of a shape selected by [`GeometryBackend::faces_in_region`]: its index in the
/// shape's canonical face map plus its GEOMETRIC key (area centroid + area) — the key a
/// mesher's surface entities are matched on (gmsh reports the same two quantities per
/// surface), since an index can renumber across a STEP round trip.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RegionFace {
    /// The face's 0-based position in the shape's face map (OCCT:
    /// `TopExp::MapShapes(shape, FACE)` order — deterministic for a given shape).
    pub index: usize,
    /// The face's area centroid `[x, y, z]` (mm).
    pub centroid: [f64; 3],
    /// The face's area (mm²).
    pub area: f64,
}

/// A position in a backend's shape arena, taken by [`GeometryBackend::arena_mark`] and
/// handed back to [`GeometryBackend::arena_truncate`]. The fields are backend-defined
/// (the arena length and its truncation epoch); callers treat a mark as opaque.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ArenaMark {
    /// The arena length (shape count) when the mark was taken.
    pub len: usize,
    /// The arena's truncation epoch when the mark was taken.
    pub epoch: u64,
}

/// The boolean one job of a [`GeometryBackend::booleans`] batch, or a
/// [`GeometryBackend::construct`], builds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BooleanOp {
    /// [`GeometryBackend::cut`]: `a` with `b` removed.
    Cut,
    /// [`GeometryBackend::intersect`]: the material inside both.
    Intersect,
    /// [`GeometryBackend::fuse`]: the two welded into one.
    Fuse,
}

/// The REFERENCE result of one [`GeometryBackend::booleans`] job: the serial call.
pub fn boolean_serial<B: GeometryBackend + ?Sized>(
    backend: &mut B,
    op: BooleanOp,
    a: Handle,
    b: Handle,
) -> GeometryResult<Handle> {
    match op {
        BooleanOp::Cut => backend.cut(a, b),
        BooleanOp::Intersect => backend.intersect(a, b),
        BooleanOp::Fuse => backend.fuse(a, b),
    }
}

/// One pair's results from [`GeometryBackend::exact_pairs`].
#[derive(Clone, Debug, PartialEq)]
pub struct ExactPair {
    /// [`GeometryBackend::separation_exceeds`] of the pair, when it was asked for.
    pub apart: Option<GeometryResult<bool>>,
    /// [`GeometryBackend::common_volume`] of the pair — `None` only when `apart` proved the
    /// pair apart (`Some(Ok(true))`).
    pub common: Option<GeometryResult<f64>>,
}

/// A shape's [`GeometryBackend::volume`] and [`GeometryBackend::surface_area`]: one shape's
/// results from [`GeometryBackend::shape_measures`], or one pair's difference from
/// [`GeometryBackend::cut_measures`].
#[derive(Clone, Debug, PartialEq)]
pub struct VolumeArea {
    /// [`GeometryBackend::volume`] of the shape.
    pub volume: GeometryResult<f64>,
    /// [`GeometryBackend::surface_area`] of the shape.
    pub area: GeometryResult<f64>,
}

/// [`GeometryBackend::cut`]`(a, b)` and, when it succeeded, the [`GeometryBackend::volume`]
/// and the [`GeometryBackend::surface_area`] of that difference, released again
/// ([`GeometryBackend::arena_truncate`]). [`GeometryBackend::cut_measures`] measures each
/// pair exactly like this (the same values bit for bit, the same errors) — the default
/// implementation IS this, one pair after the other.
pub fn cut_measure_serial<B: GeometryBackend + ?Sized>(
    backend: &mut B,
    a: Handle,
    b: Handle,
) -> GeometryResult<VolumeArea> {
    let mark = backend.arena_mark();
    let out = backend.cut(a, b).map(|rest| VolumeArea {
        volume: backend.volume(rest),
        area: backend.surface_area(rest),
    });
    // Only the difference made here is released (an older mark of the caller's stays valid);
    // a refused truncate only keeps it alive — the measurements stand either way.
    let _ = backend.arena_truncate(mark);
    out
}

/// A failure from a geometry backend (a kernel error, an unsupported operation,
/// or an export I/O failure).
///
/// The backend cannot always construct a fully-localized [`Diagnostic`] (it does
/// not own the source spans), so it returns this lightweight carrier. [`lower`]
/// attaches the relevant IR span and turns it into a `Diagnostic`. A backend may
/// also supply a span itself when it has one.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct GeometryError {
    /// A human-readable description of what failed (e.g. an OCCT
    /// `Standard_Failure` message, or "built without OCCT").
    pub message: String,
    /// An optional source span, if the backend knows where the failure
    /// originates. Lowering supplies one when the backend does not.
    pub span: Option<Span>,
    /// An optional stable error code.
    pub code: Option<String>,
}

impl GeometryError {
    /// A bare error with just a message (no span/code yet).
    pub fn new(message: impl Into<String>) -> Self {
        GeometryError {
            message: message.into(),
            span: None,
            code: None,
        }
    }

    /// Attach (or replace) the source span (builder style).
    pub fn with_span(mut self, span: Span) -> Self {
        self.span = Some(span);
        self
    }

    /// Attach a stable error code (builder style).
    pub fn with_code(mut self, code: impl Into<String>) -> Self {
        self.code = Some(code.into());
        self
    }

    /// Turn this error into a localized [`Diagnostic`]. If no span is attached,
    /// `fallback` is used so the diagnostic still points *somewhere* in source.
    pub fn into_diagnostic(self, fallback: Span) -> Diagnostic {
        let span = self.span.unwrap_or(fallback);
        let mut d = Diagnostic::error(self.message, span);
        if let Some(code) = self.code {
            d = d.with_code(code);
        }
        d
    }
}

impl std::fmt::Display for GeometryError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.message)
    }
}

impl std::error::Error for GeometryError {}

/// The result type every [`GeometryBackend`] operation returns.
pub type GeometryResult<T> = Result<T, GeometryError>;

/// A RIGID placement of an operand of a [`PairQuery`]: rotated by `angle` (rad) about
/// `axis` through the origin, then translated by `trans` — exactly the arguments of
/// [`GeometryBackend::locate`] (what [`crate::mechanism::place`] hands it for a
/// [`crate::assembly::Transform`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Placement {
    pub axis: [f64; 3],
    pub angle: f64,
    pub trans: [f64; 3],
}

/// What a [`PairQuery`] measures between its two (placed) operands.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PairMeasure {
    /// [`GeometryBackend::distance`].
    Distance,
    /// [`GeometryBackend::separation`].
    Separation,
    /// [`GeometryBackend::common_volume`].
    CommonVolume,
    /// [`GeometryBackend::separation`], and — unless it is a finite value above
    /// `apart_above` (the pair is proven apart) — then [`GeometryBackend::common_volume`]
    /// ([`PairAnswer::then`]): the motion check's probe ("how far apart, else how much do
    /// they share").
    SeparationThenCommon { apart_above: f64 },
}

/// One INDEPENDENT kernel query of a batch ([`GeometryBackend::pair_queries`]): operand
/// `a`, placed by `a_at` when given (as [`GeometryBackend::locate`] places it), against `b`
/// (placed by `b_at`), measured by `measure`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PairQuery {
    pub a: Handle,
    pub a_at: Option<Placement>,
    pub b: Handle,
    pub b_at: Option<Placement>,
    pub measure: PairMeasure,
}

/// The answer to a [`PairQuery`]: exactly what the serial calls return
/// ([`pair_query_serial`]).
#[derive(Clone, Debug, PartialEq)]
pub struct PairAnswer {
    /// The first measurement — or the error of placing an operand (then nothing was
    /// measured and [`Self::then`] is `None`).
    pub first: GeometryResult<f64>,
    /// [`PairMeasure::SeparationThenCommon`]'s common volume, when the separation did not
    /// prove the pair apart; `None` otherwise.
    pub then: Option<GeometryResult<f64>>,
}

/// The REFERENCE answer to `q`: the serial calls on `backend` — each placed operand
/// [`GeometryBackend::locate`]d (`a` first), the measurement(s), and the placed copies
/// released again ([`GeometryBackend::arena_truncate`] to the mark taken first). Every
/// [`GeometryBackend::pair_queries_until`] answers each query exactly like this (the same
/// values bit for bit, the same errors) — the default implementation IS this, one query
/// after the other.
pub fn pair_query_serial<B: GeometryBackend + ?Sized>(
    backend: &mut B,
    q: &PairQuery,
) -> PairAnswer {
    let mark = backend.arena_mark();
    let place = |backend: &mut B, h: Handle, at: Option<Placement>| match at {
        Some(p) => backend.locate(h, p.axis, p.angle, p.trans),
        None => Ok(h),
    };
    let placed = place(backend, q.a, q.a_at).and_then(|a| Ok((a, place(backend, q.b, q.b_at)?)));
    let answer = match placed {
        Err(e) => PairAnswer {
            first: Err(e),
            then: None,
        },
        Ok((a, b)) => {
            let first = match q.measure {
                PairMeasure::Distance => backend.distance(a, b),
                PairMeasure::Separation | PairMeasure::SeparationThenCommon { .. } => {
                    backend.separation(a, b)
                }
                PairMeasure::CommonVolume => backend.common_volume(a, b),
            };
            // The common volume, unless the separation proved the pair apart.
            let then = match q.measure {
                PairMeasure::SeparationThenCommon { apart_above } => {
                    let apart = matches!(first, Ok(d) if d.is_finite() && d > apart_above);
                    (!apart).then(|| backend.common_volume(a, b))
                }
                _ => None,
            };
            PairAnswer { first, then }
        }
    };
    let _ = backend.arena_truncate(mark);
    answer
}

/// One kernel MEASUREMENT of a batch ([`GeometryBackend::measure_chains`]): a call that only
/// reads its operands and builds nothing the caller keeps, answered exactly as the method
/// it names answers it ([`measure_job_serial`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum MeasureJob {
    /// [`GeometryBackend::volume`] of the shape.
    Volume(Handle),
    /// [`GeometryBackend::common_volume`] of the two shapes.
    CommonVolume(Handle, Handle),
    /// [`GeometryBackend::cylindrical_spans`] of `member`.
    CylindricalSpans {
        member: Handle,
        nominal_radius: f64,
        bore: bool,
    },
    /// [`GeometryBackend::planar_bearing`]'s area and offset: its mask is not kept.
    PlanarBearing {
        coil: Handle,
        seat: Handle,
        center: [f64; 3],
        coil_outward: [f64; 3],
        seat_inward: [f64; 3],
        tolerance: f64,
    },
}

/// The answer to a [`MeasureJob`]: exactly what its method returns (the same values bit for
/// bit, the same errors).
#[derive(Clone, Debug, PartialEq)]
pub enum MeasureAnswer {
    /// [`MeasureJob::Volume`] and [`MeasureJob::CommonVolume`].
    Value(GeometryResult<f64>),
    /// [`MeasureJob::CylindricalSpans`].
    Spans(GeometryResult<Vec<CylindricalSpan>>),
    /// [`MeasureJob::PlanarBearing`]: `(area, offset)` of a bearing, `None` for none.
    Bearing(GeometryResult<Option<(f64, f64)>>),
}

/// The REFERENCE answer to `job`: its method called on `backend` — a planar bearing's mask
/// released again ([`GeometryBackend::arena_truncate`] to the mark taken first). Every
/// [`GeometryBackend::measure_chains`] answers each job exactly like this; the default
/// implementation IS this, one job after the other.
pub fn measure_job_serial<B: GeometryBackend + ?Sized>(
    backend: &mut B,
    job: &MeasureJob,
) -> MeasureAnswer {
    match *job {
        MeasureJob::Volume(h) => MeasureAnswer::Value(backend.volume(h)),
        MeasureJob::CommonVolume(a, b) => MeasureAnswer::Value(backend.common_volume(a, b)),
        MeasureJob::CylindricalSpans {
            member,
            nominal_radius,
            bore,
        } => MeasureAnswer::Spans(backend.cylindrical_spans(member, nominal_radius, bore)),
        MeasureJob::PlanarBearing {
            coil,
            seat,
            center,
            coil_outward,
            seat_inward,
            tolerance,
        } => {
            let mark = backend.arena_mark();
            let bearing = backend
                .planar_bearing(coil, seat, center, coil_outward, seat_inward, tolerance)
                .map(|b| b.map(|(area, _, offset)| (area, offset)));
            // Releasing the mask can only fail on an exhausted arena generation counter; then
            // the job answers with that error (after the bearing's own, should it have one).
            let released = backend.arena_truncate(mark);
            MeasureAnswer::Bearing(bearing.and_then(|b| released.map(|()| b)))
        }
    }
}

/// INDEPENDENT jobs at once, each a chain of its own ([`GeometryBackend::measure_chains`]):
/// one answer per job, in order (exactly [`measure_job_serial`]'s).
pub fn measure_jobs<B: GeometryBackend + ?Sized>(
    backend: &mut B,
    jobs: &[MeasureJob],
) -> Vec<MeasureAnswer> {
    if jobs.is_empty() {
        return Vec::new();
    }
    let chains: Vec<Vec<MeasureJob>> = jobs.iter().map(|&job| vec![job]).collect();
    backend
        .measure_chains(&chains, &|_| false)
        .into_iter()
        .zip(jobs)
        .map(|(mut answers, job)| {
            // One job, no stop: exactly one answer (an error stands in should a batch fail).
            answers.pop().unwrap_or_else(|| {
                let e = || GeometryError::new("the measurement batch left this job unanswered");
                match job {
                    MeasureJob::Volume(_) | MeasureJob::CommonVolume(..) => {
                        MeasureAnswer::Value(Err(e()))
                    }
                    MeasureJob::CylindricalSpans { .. } => MeasureAnswer::Spans(Err(e())),
                    MeasureJob::PlanarBearing { .. } => MeasureAnswer::Bearing(Err(e())),
                }
            })
        })
        .collect()
}

/// Whether NOTHING of a body is left in `h`, what an intersection with it made. No volume alone does
/// not say so: a sheet that an import brought along has none either, and is still in the way.
/// `false` where it could not be told.
pub(crate) fn holds_nothing(backend: &mut impl GeometryBackend, h: Handle) -> bool {
    backend.volume(h).is_ok_and(|v| v == 0.0) && backend.has_open_surface(h).is_ok_and(|open| !open)
}

/// A kernel-agnostic geometry backend.
///
/// Every method returns a [`Handle`] (an index into the backend's own arena) or
/// a [`GeometryError`] — no kernel pointer crosses the API. All operations are
/// fallible: a backend MUST surface a kernel failure (e.g. an OCCT
/// `Standard_Failure`) as `Err`, never a panic and never UB across the FFI.
///
/// Lengths are in millimetres (the canonical [`Dimension::Length`] unit), matching
/// the IR. Diameters are diameters (not radii); the backend converts as needed.
///
/// This trait is FROZEN: the `datum-occt` `OcctBackend` and the in-tree
/// [`StubBackend`] both implement exactly this surface, and [`lower`] is written
/// against it generically.
pub trait GeometryBackend {
    /// A solid right circular cylinder of the given `diameter` and `height`
    /// (both in mm), its axis along `+Z`, its base on the `Z = 0` plane.
    fn cylinder(&mut self, diameter: f64, height: f64) -> GeometryResult<Handle>;

    /// A solid right circular cone/frustum: `base_diameter` at the `Z = 0` base,
    /// `top_diameter` at `Z = height` (all in mm), its axis along `+Z`. An
    /// ANALYTIC primitive (the OCCT backend lowers it to `BRepPrimAPI_MakeCone`),
    /// so its tapered side is a true smooth surface, not a faceted loft — the
    /// lean analog of [`cylinder`](Self::cylinder) for countersinks/tapers. One
    /// diameter may be `0` (a point-tipped cone) but not both, and the two
    /// diameters must differ (equal diameters is a cylinder); the lowerer rejects
    /// the degenerate cases (E0469) before this is called.
    fn cone(
        &mut self,
        base_diameter: f64,
        top_diameter: f64,
        height: f64,
    ) -> GeometryResult<Handle>;

    /// A solid axis-aligned box of the given extents (mm) with one corner at the
    /// origin. (Not used by the M1 examples, but part of the frozen surface so
    /// later builders have a primitive to lower to.)
    fn box3(&mut self, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle>;

    /// A solid of revolution: a `width` x `height` rectangular section (mm) revolved
    /// about the global `+Z` axis by `angle` radians. The section sits in the X-Z
    /// half-plane with its inner edge on the axis, so a full `2π` revolution is a
    /// solid disc/cylinder of radius `width` and height `height` (volume
    /// `π·width²·height`); a partial angle is a wedge of it. Used to build
    /// shafts/discs/cones from a single rectangular section, with no sketch grammar.
    ///
    /// The real backends ([`StubBackend`] and the OCCT backend) implement this; the
    /// default errors so a focused test mock that builds no revolves need not provide
    /// it — a `revolve` it never calls surfaces as a clean `Err`, never a panic.
    fn revolve(&mut self, _width: f64, _height: f64, _angle: f64) -> GeometryResult<Handle> {
        Err(GeometryError::new(
            "this backend does not build revolutions (revolve unimplemented)",
        ))
    }

    /// A solid SPHERE of the given `diameter` (mm), centred on the ORIGIN (unlike
    /// [`cylinder`](Self::cylinder), whose base sits on `Z = 0`, a sphere has no base —
    /// the caller places it). The OCCT backend builds it with `BRepPrimAPI_MakeSphere`;
    /// its volume is `π·d³/6`.
    ///
    /// Errors: a non-finite or non-positive `diameter` is an `Err` (message
    /// `sphere: the diameter must be positive and finite` — the front-end should reject it
    /// first with its own E-code); a kernel failure is an `Err` prefixed `sphere:` /
    /// `OCCT sphere:`. The default errors so focused test mocks need not provide it.
    fn sphere(&mut self, _diameter: f64) -> GeometryResult<Handle> {
        Err(GeometryError::new(
            "this backend does not build spheres (sphere unimplemented)",
        ))
    }

    /// GENERAL revolve: spin the planar profile FACE `profile` (built by
    /// [`profile`](Self::profile) / [`offset_profile`](Self::offset_profile) /
    /// [`fillet_profile`](Self::fillet_profile) — a single outline in the `Z = 0` plane)
    /// about `axis` (a line in that plane, see [`ProfileAxis`]) by `angle` radians in
    /// `(0, 2π]`, producing a solid of revolution.
    ///
    /// The result is RE-SEATED so the revolve axis is the global `+Z` axis: the axis point
    /// maps to the origin, the axis direction to `+Z`, and the direction's right-hand
    /// perpendicular `(dy, -dx)` to `+X` (radial). With [`ProfileAxis::Y`] a profile
    /// drawn as `(x = radius, y = height)` therefore lands in the X-Z half-plane exactly
    /// like the rectangular [`revolve`](Self::revolve) section, and `revolve(w, h, a)`
    /// equals `revolve_profile(rect (0,0)-(w,h), ProfileAxis::Y, a)`. A profile drawn on the
    /// OTHER side of its axis (the `-X` half-plane after re-seating) is first turned half a
    /// revolution about the axis, so a partial angle ALWAYS starts at the `+X` half-plane
    /// and turns counter-clockwise about `+Z` (right-hand rule).
    /// The solid is returned VALID with positive volume (Pappus: `2π·r̄·A` for a full turn,
    /// `angle·r̄·A` for a partial one, `r̄` the profile centroid's distance from the axis).
    ///
    /// Errors (each an `Err` whose message is prefixed `revolve_profile:`):
    ///  - the geometry-free defects of [`validate_revolve_profile`] (non-finite / zero
    ///    axis, angle outside `(0, 2π]`) — the message is the [`RevolveDefect`] text;
    ///  - `the profile crosses the revolve axis …` — the profile reaches more than 1e-6 mm
    ///    to BOTH sides of the axis (touching or lying along it is fine): it would sweep
    ///    through itself;
    ///  - `the profile is not a face` / `… is not planar` / `… does not lie in the z = 0
    ///    plane`, a stale/unknown handle, or a kernel failure / invalid / empty result.
    ///
    /// The default errors so focused test mocks need not provide it.
    fn revolve_profile(
        &mut self,
        _profile: Handle,
        _axis: ProfileAxis,
        _angle: f64,
    ) -> GeometryResult<Handle> {
        Err(GeometryError::new(
            "this backend does not revolve profiles (revolve_profile unimplemented)",
        ))
    }

    /// Extrude a closed 2D `profile` polygon (`(x, y)` mm vertices in the `Z = 0`
    /// plane, CCW) by `height` mm along `+Z`. A non-zero `twist` (radians, total
    /// over the height) produces a HELICAL solid (a lofted, progressively-rotated
    /// sweep); zero twist is a straight prism. This is how a real involute gear
    /// (spur or helical) is built from [`crate::gear::involute_profile`].
    ///
    /// The real backends ([`StubBackend`] and the OCCT backend) implement this; the
    /// default errors so a backend that builds no gears (e.g. a focused test mock)
    /// need not provide it — a `gear_prism` it never calls surfaces as a clean `Err`,
    /// never a panic.
    fn gear_prism(
        &mut self,
        _profile: &[(f64, f64)],
        _height: f64,
        _twist: f64,
    ) -> GeometryResult<Handle> {
        Err(GeometryError::new(
            "this backend does not build gears (gear_prism unimplemented)",
        ))
    }

    /// Boolean difference `a − b`: the solid `a` with the solid `b` removed.
    fn cut(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle>;

    /// Boolean union `a ∪ b`: the solids fused into one.
    fn fuse(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle>;

    /// Boolean union of every part (at least two) in ONE operation. The default folds
    /// [`Self::fuse`] (`acc = fuse(acc, next)`); the OCCT backend runs a single n-ary
    /// General Fuse, which intersects each pair of overlapping faces once instead of
    /// re-intersecting the growing accumulator against every later operand. Its result is
    /// the same union the fold builds (nothing is checked or re-done afterwards): like any
    /// boolean it relies on every operand declaring its real tolerances, which the OCCT
    /// backend's sweeps do (their B-spline faces carry the approximation error).
    fn fuse_many(&mut self, parts: &[Handle]) -> GeometryResult<Handle> {
        let (first, rest) = parts
            .split_first()
            .ok_or_else(|| GeometryError::new("fuse_many: needs at least two parts"))?;
        let mut acc = *first;
        for &next in rest {
            acc = self.fuse(acc, next)?;
        }
        Ok(acc)
    }

    /// Boolean intersection `a ∩ b`: only the material inside both solids. The OCCT
    /// backend builds it with `BRepAlgoAPI_Common`, REQUIRING the operation report
    /// success and a non-null result. An EMPTY result is not an `Err` here — the
    /// lowerer measures it and raises E0490.
    ///
    /// The default errors so a focused test mock need not provide it.
    fn intersect(&mut self, _a: Handle, _b: Handle) -> GeometryResult<Handle> {
        Err(GeometryError::new(
            "this backend does not support intersect (intersect unimplemented)",
        ))
    }

    /// A boolean the LOWERING builds a part with: the first of `parts` against the rest, exactly
    /// as [`Self::cut`] / [`Self::intersect`] (two parts) or [`Self::fuse_many`] return it, the
    /// same shape and the same error.
    ///
    /// A part is often a long chain of booleans, and all that each of them needs is that its
    /// volume is one its operands allow. A backend that can tell without measuring may leave the
    /// volume unmeasured and give its bounds ([`Self::volume_bounds`]); [`Self::volume`] then
    /// measures it when somebody asks.
    fn construct(&mut self, op: BooleanOp, parts: &[Handle]) -> GeometryResult<Handle> {
        match (op, parts) {
            (BooleanOp::Fuse, _) => self.fuse_many(parts),
            (_, &[a, b]) => boolean_serial(self, op, a, b),
            _ => Err(GeometryError::new(
                "a cut or an intersection takes two parts",
            )),
        }
    }

    /// Bounds `(low, high)` of what [`Self::volume`] returns for `h`, when the backend knows
    /// some without measuring it. The default knows none.
    fn volume_bounds(&mut self, _h: Handle) -> Option<(f64, f64)> {
        None
    }

    /// MANY INDEPENDENT booleans at once (a construction batch): for each `(op, a, b)`, in
    /// order, exactly what [`Self::cut`] / [`Self::intersect`] of `a` and `b` returns — the
    /// same shape, the same error — each result added to the arena IN INPUT ORDER, as the
    /// calls made one after the other add them. Each job reads only its two operands (a job
    /// never sees another's result), so the caller's later operations on the results are
    /// those of the serial calls whatever the backend runs concurrently. The default makes
    /// the calls one by one ([`boolean_serial`]); the OCCT backend runs them on its kernel
    /// pool.
    fn booleans(&mut self, jobs: &[(BooleanOp, Handle, Handle)]) -> Vec<GeometryResult<Handle>> {
        jobs.iter()
            .map(|&(op, a, b)| boolean_serial(self, op, a, b))
            .collect()
    }

    /// A copy of `h` translated by `(dx, dy, dz)` mm.
    fn translate(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle>;

    /// A copy of `h` rotated about the global Z axis (through the origin) by `angle`
    /// radians. Used to PHASE a meshing gear so a tooth seats into the mate's gap
    /// (a part built on the Z axis rotates about its own axis). The default errors so
    /// a backend that cannot rotate need not implement it; the real backends do.
    fn rotate_z(&mut self, _h: Handle, _angle: f64) -> GeometryResult<Handle> {
        Err(GeometryError::new(
            "this backend does not support rotation (rotate_z unimplemented)",
        ))
    }

    /// A copy of `h` rotated about the arbitrary axis direction `(ax, ay, az)`
    /// passing through the origin by `angle` radians. The general-axis counterpart
    /// of [`rotate_z`](Self::rotate_z): `rotate_z(h, a)` equals `rotate(h, 0, 0, 1, a)`.
    ///
    /// The axis direction need not be unit length — the backend normalizes it — but
    /// it MUST be non-zero (a zero direction has no rotation axis and is a clean
    /// `Err`, never a panic). The operation is DETERMINISTIC: the same source and
    /// arguments always produce the same shape.
    ///
    /// The default errors so a backend that cannot rotate need not implement it; the
    /// real backends do.
    fn rotate(
        &mut self,
        _h: Handle,
        _ax: f64,
        _ay: f64,
        _az: f64,
        _angle: f64,
    ) -> GeometryResult<Handle> {
        Err(GeometryError::new(
            "this backend does not support rotation (rotate unimplemented)",
        ))
    }

    /// `h` moved RIGIDLY: rotated by `angle` (rad) about `axis` through the origin, then
    /// translated by `trans` — for QUERIES (distance, common volume), not for building:
    /// the OCCT backend shares the geometry under a location (no copy, cheap). The default
    /// copies through [`Self::rotate`] + [`Self::translate`] (the same rigid motion).
    fn locate(
        &mut self,
        h: Handle,
        axis: [f64; 3],
        angle: f64,
        trans: [f64; 3],
    ) -> GeometryResult<Handle> {
        let r = if angle == 0.0 {
            h
        } else {
            self.rotate(h, axis[0], axis[1], axis[2], angle)?
        };
        if trans == [0.0; 3] {
            Ok(r)
        } else {
            self.translate(r, trans[0], trans[1], trans[2])
        }
    }

    /// A copy of `h` REFLECTED across the plane through the origin with normal
    /// `(nx, ny, nz)` (need not be unit length; MUST be non-zero). The OCCT backend uses
    /// `gp_Trsf::SetMirror(gp_Ax2)` + `BRepBuilderAPI_Transform(copy)` and REQUIRES a
    /// VALID solid of positive volume (an inside-out result is re-oriented, never
    /// returned). Deterministic.
    ///
    /// The default errors so a focused test mock need not provide it.
    fn mirror(&mut self, _h: Handle, _nx: f64, _ny: f64, _nz: f64) -> GeometryResult<Handle> {
        Err(GeometryError::new(
            "this backend does not support mirroring (mirror unimplemented)",
        ))
    }

    /// Round ALL edges of solid `h` with a single uniform `radius` (mm). The OCCT
    /// backend builds it with `BRepFilletAPI_MakeFillet`, adding every edge of the
    /// solid at the given radius and REQUIRING the operation report success before
    /// returning. A non-positive/non-finite radius, or a radius too large for the
    /// smallest edge (the kernel fillet fails to converge), surfaces as a clean
    /// `Err`, never a panic. The result has STRICTLY LESS volume than the input
    /// (material is removed at the rounded edges).
    ///
    /// The default errors so a focused test mock that builds no fillets need not
    /// provide it — a `fillet` it never calls surfaces as a clean `Err`, never a
    /// panic. The real backends ([`StubBackend`] and the OCCT backend) implement it.
    fn fillet(&mut self, _h: Handle, _radius: f64) -> GeometryResult<Handle> {
        Err(GeometryError::new(
            "this backend does not support filleting (fillet unimplemented)",
        ))
    }

    /// Bevel ALL edges of solid `h` with a single uniform setback `distance` (mm).
    /// The OCCT backend builds it with `BRepFilletAPI_MakeChamfer`, adding every
    /// edge of the solid at the given distance and REQUIRING the operation report
    /// success before returning. A non-positive/non-finite distance, or a distance
    /// too large for the smallest edge (the kernel chamfer fails to converge),
    /// surfaces as a clean `Err`, never a panic. The result has STRICTLY LESS volume
    /// than the input (material is removed at the bevelled edges).
    ///
    /// The default errors so a focused test mock that builds no chamfers need not
    /// provide it — a `chamfer` it never calls surfaces as a clean `Err`, never a
    /// panic. The real backends ([`StubBackend`] and the OCCT backend) implement it.
    fn chamfer(&mut self, _h: Handle, _distance: f64) -> GeometryResult<Handle> {
        Err(GeometryError::new(
            "this backend does not support chamfering (chamfer unimplemented)",
        ))
    }

    /// Build a planar FACE from a closed 2D `profile` polygon — `(x, y)` mm vertices
    /// in the `Z = 0` plane, in CCW order, NOT repeating the first point (the wire is
    /// closed by the builder). The OCCT backend builds it with a
    /// `BRepBuilderAPI_MakePolygon` (closed) → `BRepBuilderAPI_MakeFace`, REQUIRING
    /// success before returning. This is the kernel face an `extrude`/`sweep`/`loft`
    /// drags. The polygon is computed by the lowerer (`datum-core`), NOT here, so the
    /// same source yields the same polygon across OCCT versions. (A circle, a rounded
    /// rectangle and a builder outline are exact: [`Self::profile_outline`].)
    ///
    /// The default errors so a focused test mock that builds no profiles need not
    /// provide it — a `profile` it never calls surfaces as a clean `Err`, never a
    /// panic. The real backends ([`StubBackend`] and the OCCT backend) implement it.
    fn profile(&mut self, _polygon: &[(f64, f64)]) -> GeometryResult<Handle> {
        Err(GeometryError::new(
            "this backend does not build profiles (profile unimplemented)",
        ))
    }

    /// Restrict a rectangular surface to a fraction of its present U and V ranges.
    fn trim_surface(&mut self, _surface: Handle, _bounds: [f64; 4]) -> GeometryResult<Handle> {
        Err(GeometryError::new("this backend does not trim surfaces"))
    }

    /// Build a clamped, non-rational tensor-product B-spline face from row-major poles.
    /// Both parameter intervals are [0,1], with degree min(3,count-1) per direction.
    fn surface_patch(&mut self, _cols: usize, _points: &[[f64; 3]]) -> GeometryResult<Handle> {
        Err(GeometryError::new(
            "this backend does not build B-spline surface patches",
        ))
    }

    /// Build an ellipse face with semi-axes along X/Y. The stub uses a display polygon.
    fn profile_ellipse(&mut self, rx: f64, ry: f64) -> GeometryResult<Handle> {
        self.profile(&ellipse_polygon(rx, ry))
    }

    /// Build the face of a closed spline through ordered CCW landmarks.
    /// The stub uses the landmark polygon.
    fn profile_spline(&mut self, points: &[(f64, f64)]) -> GeometryResult<Handle> {
        self.profile(points)
    }

    /// Build a planar FACE from a closed builder OUTLINE of straight segments and EXACT
    /// circular arcs ([`crate::ir::Profile::Outline`], a `circle_profile` as its two
    /// half arcs — [`circle_outline`] — and a `rounded_rect_profile` as its lines and
    /// quarter arcs — [`rounded_rect_outline`]) in the `Z = 0` plane, CCW, the first vertex NOT
    /// repeated. The OCCT backend builds every arc as a true circle edge
    /// (`GC_MakeArcOfCircle` through the three points), so a revolve / extrude of it has
    /// true toroidal / spherical / cylindrical faces; it REQUIRES a valid face of
    /// positive area.
    ///
    /// The default builds [`Self::profile`] of the outline's DETERMINISTIC polygon
    /// ([`outline_polygon`]) — the approximation a backend without arcs (a focused test
    /// mock, the stub) falls back to.
    fn profile_outline(&mut self, outline: &[OutlinePoint]) -> GeometryResult<Handle> {
        let polygon = outline_polygon(outline).map_err(GeometryError::new)?;
        self.profile(&polygon)
    }

    /// Build a planar FACE in the `Z = 0` plane from one area of a `text_profile`: its outer
    /// loop with its holes, every edge exact (a line, a circular arc, a Bézier curve). The OCCT
    /// backend REQUIRES a valid face of positive area. The default errors: a polygon without
    /// the holes would be another shape.
    fn profile_area(&mut self, _area: &crate::text::Area) -> GeometryResult<Handle> {
        Err(GeometryError::new(
            "this backend does not build letters (profile_area unimplemented)",
        ))
    }

    /// Offset the planar profile FACE `face` by `distance` mm in its own plane —
    /// OUTWARD for a positive distance (convex corners become ROUND arcs), inward for a
    /// negative one — returning a new planar face. The OCCT backend uses
    /// `BRepOffsetAPI_MakeOffset(face, GeomAbs_Arc)` and REQUIRES exactly one closed
    /// result wire, a valid face and a positive area, so an inward offset that
    /// collapses (no loop) or splits the outline (several loops) is a clean `Err`
    /// (the lowerer's E0487), never a silently-different section.
    ///
    /// The default errors so a focused test mock need not provide it.
    fn offset_profile(&mut self, _face: Handle, _distance: f64) -> GeometryResult<Handle> {
        Err(GeometryError::new(
            "this backend does not offset profiles (offset_profile unimplemented)",
        ))
    }

    /// Round corners of the planar profile FACE `face` with exact tangent arcs,
    /// returning a new planar face. `corners` is the explicit `(x, y, r)` list the
    /// lowerer decided (a vertex at `(x, y)` rounded at `r`); when it is EMPTY, every
    /// NON-TANGENT vertex is rounded at the uniform `radius`. The OCCT backend uses
    /// `BRepFilletAPI_MakeFillet2d` and REQUIRES every requested fillet to succeed and
    /// the result to be a valid face with a positive area (the lowerer's E0488).
    ///
    /// The default errors so a focused test mock need not provide it.
    fn fillet_profile(
        &mut self,
        _face: Handle,
        _radius: f64,
        _corners: &[(f64, f64, f64)],
    ) -> GeometryResult<Handle> {
        Err(GeometryError::new(
            "this backend does not fillet profiles (fillet_profile unimplemented)",
        ))
    }

    /// Extrude a planar profile face `h` straight along `+Z` by `height` mm,
    /// producing a prism. The OCCT backend builds it with `BRepPrimAPI_MakePrism`,
    /// REQUIRING a non-null solid before returning. A non-positive/non-finite height
    /// is rejected by the lowerer (E0441) before this is called; a kernel build
    /// failure surfaces as a clean `Err` (mapped to E0443), never a panic.
    ///
    /// The default errors so a focused test mock that extrudes nothing need not
    /// provide it — an `extrude` it never calls surfaces as a clean `Err`, never a
    /// panic. The real backends ([`StubBackend`] and the OCCT backend) implement it.
    fn extrude(&mut self, _h: Handle, _height: f64) -> GeometryResult<Handle> {
        Err(GeometryError::new(
            "this backend does not extrude profiles (extrude unimplemented)",
        ))
    }

    /// Sweep the SOLID `h` along the vector `(dx, dy, dz)` (mm) — the swept-channel
    /// cutter. Unlike [`GeometryBackend::extrude`] (which prisms a profile FACE),
    /// this prisms a SOLID, producing the volume the insert sweeps out along the
    /// insertion axis. The OCCT backend builds it with `BRepPrimAPI_MakePrism` on the
    /// solid and REQUIRES: a finite, non-degenerate sweep vector (length `>= 1e-9`); a
    /// non-null result; a VALID solid (`BRepCheck_Analyzer` — a self-intersecting
    /// sweep is rejected); and a positive volume. Any failure surfaces as a clean
    /// `Err`, never a panic.
    ///
    /// The default errors so a focused test mock that sweeps nothing need not provide
    /// it — a `prism_solid` it never calls surfaces as a clean `Err`, never a panic.
    /// The real backends ([`StubBackend`] and the OCCT backend) implement it.
    fn prism_solid(&mut self, _h: Handle, _dx: f64, _dy: f64, _dz: f64) -> GeometryResult<Handle> {
        Err(GeometryError::new(
            "this backend does not sweep solids (prism_solid unimplemented)",
        ))
    }

    /// The volume solid `h` passes through on a straight move of `travel` mm along
    /// `direction` (not normalized): `h` summed with that segment. Unlike
    /// [`Self::swept_outline`], which extrudes one outline, a ledge under a wider part of
    /// `h` stays outside. The OCCT backend keeps the part's own surfaces: every face seen
    /// against the move, every face seen along it (moved by `travel`), and ruled walls at
    /// the outline; nothing is triangulated. With a `clearance` (mm, 0 for none) `h` is
    /// grown by it on every side first: its faces move out and its sharp outer edges get
    /// roundings. It fails when `travel` does not close a gap that `h` has along the move
    /// (the message names the travel that does).
    ///
    /// The default errors so a focused test mock need not provide it.
    fn swept_volume(
        &mut self,
        _h: Handle,
        _direction: [f64; 3],
        _travel: f64,
        _clearance: f64,
    ) -> GeometryResult<Handle> {
        Err(GeometryError::new(
            "this backend does not build swept volumes (swept_volume unimplemented)",
        ))
    }

    /// The EXACT swept SILHOUETTE of solid `h` along the unit direction `(dx, dy, dz)`,
    /// grown by `clearance` (mm) and extruded by `length` (mm) — the insertion-channel
    /// cutter. The swept volume of a solid along an axis equals the SHADOW of the solid
    /// on the plane ⊥ the axis, extruded along the axis, so a CYLINDER insert yields a
    /// ROUND channel and a spool its exact square — never a bounding box. The OCCT
    /// backend computes the outer outline via EXACT Hidden-Line-Removal (`HLRBRep_Algo`,
    /// collecting the visible sharp contour AND the smooth silhouette), assembles the
    /// edges into wires, picks the largest-area OUTER wire, grows it outward by
    /// `clearance` (a 2D offset on the projection plane), builds a planar face, seats it
    /// at the insert's DEEP end along `d`, and prisms it by `length`. It REQUIRES a
    /// finite non-zero direction, `length > 0`, `clearance >= 0`, a closed silhouette, a
    /// VALID solid (`BRepCheck_Analyzer`), and positive volume. ONE projection + ONE
    /// prism — no loop of booleans, so it runs well under a second on a real B-rep.
    ///
    /// The default errors so a focused test mock need not provide it. The real backends
    /// ([`StubBackend`] and the OCCT backend) implement it.
    fn swept_outline(
        &mut self,
        _h: Handle,
        _dx: f64,
        _dy: f64,
        _dz: f64,
        _length: f64,
        _clearance: f64,
    ) -> GeometryResult<Handle> {
        Err(GeometryError::new(
            "this backend does not project swept silhouettes (swept_outline unimplemented)",
        ))
    }

    /// HLR-project solid `h` along view direction `(dx, dy, dz)` and return its VISIBLE
    /// edges as 2D segments in the projector's XY plane (the projected Z≈0, so each
    /// segment's `(x, y)` IS the 2D drawing coordinate — no re-projection needed).
    /// `(ux, uy, uz)` is the page-UP vector that fixes the projector's 2D orientation:
    /// the page-X is `up × dir` and the page-up is `up` (when `up ⊥ dir`), so the views
    /// orient consistently and third-angle alignment is real. A backend whose `up` is
    /// ~parallel to `dir` (or degenerate) falls back to its default x-reference.
    /// Curved edges are tessellated with fixed constants; the segment order is canonical
    /// (kernel-iteration-order independent, via [`canonicalize_segments`]) so the same
    /// solid yields the same Vec. Hidden edges are NOT returned in Phase 1.
    ///
    /// The real backends (the OCCT backend) implement it; the [`StubBackend`] returns a
    /// coded Err (no real kernel). The default errors so focused test mocks need not
    /// implement it.
    #[allow(clippy::too_many_arguments)]
    fn project_hlr(
        &mut self,
        _h: Handle,
        _dx: f64,
        _dy: f64,
        _dz: f64,
        _ux: f64,
        _uy: f64,
        _uz: f64,
    ) -> GeometryResult<Vec<Segment2D>> {
        Err(GeometryError::new(
            "this backend does not project drawings (project_hlr unimplemented)",
        ))
    }

    /// [`project_hlr`](GeometryBackend::project_hlr) of several solids that hide each other,
    /// the segments of each told apart, and of straight `lines` (both ends of each) that the
    /// solids hide: the ways between the parts of an exploded view.
    fn project_hlr_bodies(
        &mut self,
        _bodies: &[Handle],
        _lines: &[[[f64; 3]; 2]],
        _dir: [f64; 3],
        _up: [f64; 3],
    ) -> GeometryResult<BodyDrawing> {
        Err(GeometryError::new(
            "this backend does not project drawings (project_hlr_bodies unimplemented)",
        ))
    }

    /// Render solid `h` as a SHADED raster image (M11 — `datum draw --color`): an
    /// offscreen, white-background, orthographic shaded render `w × hgt` pixels, returned
    /// as `w * hgt * 3` RGB bytes (top-down rows). `(dx, dy, dz)` is the view DIRECTION and
    /// `(ux, uy, uz)` the page-UP vector — the same convention as
    /// [`project_hlr`](GeometryBackend::project_hlr) — so the render frames the part the
    /// way the line drawing does. Each solid is shaded its own palette color with crisp
    /// black face boundaries, and holes/HSR come free (it's a real render), so this replaces
    /// the broken painter's-fill path: surfaces are shaded AND bores cut through.
    ///
    /// The real OCCT backend implements it (a GPU render — deterministic per-machine, NOT
    /// guaranteed byte-identical across platforms, the same category as OCCT-measured
    /// geometry). The [`StubBackend`] returns a coded Err (no real kernel); the default
    /// errors so focused test mocks need not implement it (it is only called when `--color`
    /// is set), mirroring [`project_hlr`](GeometryBackend::project_hlr).
    #[allow(clippy::too_many_arguments)]
    fn render_shaded(
        &mut self,
        _h: Handle,
        _dx: f64,
        _dy: f64,
        _dz: f64,
        _ux: f64,
        _uy: f64,
        _uz: f64,
        _w: u32,
        _hgt: u32,
    ) -> GeometryResult<Vec<u8>> {
        Err(GeometryError::new(
            "this backend does not render shaded images (render_shaded unimplemented)",
        ))
    }

    /// SECTION solid `h` by the axis-aligned plane `p[axis] = offset` (`axis` 0/1/2 =
    /// X/Y/Z) for `datum draw --section`: keep the material at `p[axis] >= offset` when
    /// `keep_above`, else at `p[axis] <= offset`, and report the CUT faces (see
    /// [`SectionCut`]). The OCCT backend Commons each solid of `h` separately with a
    /// half-space box (compound-safe, non-destructive), takes the cut faces from the
    /// boolean history of the box face lying on the plane, and tessellates their
    /// boundaries deterministically.
    ///
    /// Errors carry code `E0484` when the plane cuts no material (it misses every solid,
    /// or passes through a gap between bodies) or coincides with a planar face of the part
    /// (an ambiguous cut — move the plane off the face); any other `Err` is a kernel
    /// failure. The default errors so focused test mocks need not implement it; only the
    /// OCCT backend implements it (the [`StubBackend`] has no geometry to cut).
    fn section(
        &mut self,
        _h: Handle,
        _axis: usize,
        _offset: f64,
        _keep_above: bool,
    ) -> GeometryResult<SectionCut> {
        Err(GeometryError::new(
            "this backend does not section solids (section unimplemented)",
        ))
    }

    /// Whether the axis-aligned plane `p[axis] = offset` lies ON a planar face of solid
    /// `h` (the face's trimmed extent sits on the plane within 1e-6 mm) — the probe
    /// `datum draw --section` uses to NUDGE such a plane off the face (see
    /// [`crate::draw::project_sections`]) instead of failing. A measurement: it builds
    /// nothing. The default answers `false`, which is safe — [`section`](Self::section)
    /// itself still refuses an on-face plane with `E0484`, never cutting ambiguously.
    fn section_plane_on_face(
        &mut self,
        _h: Handle,
        _axis: usize,
        _offset: f64,
    ) -> GeometryResult<bool> {
        Ok(false)
    }

    /// Triangulate solid `h` into a [`TriMesh`], WITHOUT round-tripping through an STL file
    /// on disk. The mesh uses the SAME deflection-based tessellation as
    /// [`write_stl`](GeometryBackend::write_stl) (`deflection` mm, smaller is finer), so
    /// it matches the STL. Vertex/triangle ordering is deterministic for a
    /// given deflection (faces and per-face triangulation are walked in kernel index
    /// order, never a hash map).
    ///
    /// The real OCCT backend implements it (meshing the shape and assembling the
    /// triangles as data instead of writing an STL); the [`StubBackend`] has no real
    /// kernel and the default errors so focused test mocks need not implement it,
    /// mirroring [`project_hlr`](GeometryBackend::project_hlr) /
    /// [`render_shaded`](GeometryBackend::render_shaded).
    fn triangulate(&mut self, _h: Handle, _deflection: f64) -> GeometryResult<TriMesh> {
        Err(GeometryError::new(
            "this backend does not triangulate solids (triangulate unimplemented)",
        ))
    }

    /// The meshes of many bodies for the viewer, in order
    /// ([`display_meshes_as_made`](Self::display_meshes_as_made)).
    fn display_meshes(
        &mut self,
        bodies: &[Handle],
        deflection: &dyn Fn(f64) -> f64,
    ) -> Vec<GeometryResult<display::PlacedMesh>> {
        use std::sync::{Mutex, PoisonError};
        let slots: Vec<_> = bodies.iter().map(|_| Mutex::new(None)).collect();
        self.display_meshes_as_made(bodies, deflection, &|i, mesh| {
            *slots[i].lock().unwrap_or_else(PoisonError::into_inner) = Some(mesh);
        });
        let taken = slots.into_iter().map(|slot| {
            let made = slot.into_inner().unwrap_or_else(PoisonError::into_inner);
            made.unwrap_or_else(|| Err(GeometryError::new("a shape was not meshed")))
        });
        taken.collect()
    }

    /// The meshes of many bodies for the viewer, each in its own frame with the place where it
    /// stands ([`display::PlacedMesh`]). `deflection` tells how far (mm) the triangles may lie from
    /// a body whose box in its own frame has the given diagonal (mm). A mesh is a function of the
    /// body's geometry and its deflection alone: not of where the body stands, of what was meshed
    /// before or of how many are made at once. Each is handed to `made` with its place in `bodies`
    /// as soon as it is there: once, in any order and from any thread. The default errors.
    fn display_meshes_as_made(
        &mut self,
        bodies: &[Handle],
        _deflection: &dyn Fn(f64) -> f64,
        made: &(dyn Fn(usize, GeometryResult<display::PlacedMesh>) + Sync),
    ) {
        let none = "this backend does not mesh shapes for display (display_meshes_as_made)";
        (0..bodies.len()).for_each(|i| made(i, Err(GeometryError::new(none))));
    }

    /// The smallest exact distance between two sub-shapes (faces and edges by the ordinals
    /// of [`display_meshes`](Self::display_meshes)). A distance that cannot be told to within
    /// 0.001 mm is an error, never a longer one. The default errors.
    fn closest_points(
        &mut self,
        _a: display::SubShape,
        _b: display::SubShape,
    ) -> GeometryResult<display::ClosestPoints> {
        Err(GeometryError::new(
            "this backend does not measure sub-shapes (closest_points unimplemented)",
        ))
    }

    /// One exact point of an edge or a face `on`: the one of those `rule` allows that is
    /// nearest to `near`, which need not lie on it exactly (a point of the mesh). The default
    /// errors.
    fn point_on(
        &mut self,
        _on: display::SubShape,
        _rule: display::PointRule,
        _near: [f64; 3],
    ) -> GeometryResult<[f64; 3]> {
        Err(GeometryError::new(
            "this backend gives no points of sub-shapes (point_on unimplemented)",
        ))
    }

    /// Write shape `h` exactly (no mesh) to `path`, so another process can measure it.
    /// [`load_shape`](Self::load_shape) gives the same faces and edges under the same
    /// ordinals. The default errors.
    fn save_shape(&mut self, _h: Handle, _path: &std::path::Path) -> GeometryResult<()> {
        Err(GeometryError::new(
            "this backend does not save shapes (save_shape unimplemented)",
        ))
    }

    /// [`save_shape`](Self::save_shape) of many shapes, each to its path: the same files,
    /// written side by side where the backend can. A failure is that of its shape alone.
    fn save_shapes(&mut self, shapes: &[(Handle, std::path::PathBuf)]) -> Vec<GeometryResult<()>> {
        let save = |(h, path): &(Handle, std::path::PathBuf)| self.save_shape(*h, path);
        shapes.iter().map(save).collect()
    }

    /// Read a shape [`save_shape`](Self::save_shape) wrote. The default errors.
    fn load_shape(&mut self, _path: &std::path::Path) -> GeometryResult<Handle> {
        Err(GeometryError::new(
            "this backend does not load shapes (load_shape unimplemented)",
        ))
    }

    /// Render shapes with a colour per face into a `w` x `hgt` RGB raster (row-major,
    /// top-down): pictures whose colours a legend names. The default errors.
    fn render_ids(
        &mut self,
        _items: &[display::IdColored],
        _view: &display::RenderView,
        _w: u32,
        _hgt: u32,
    ) -> GeometryResult<Vec<u8>> {
        Err(GeometryError::new(
            "this backend does not render (render_ids unimplemented)",
        ))
    }

    /// The EXACT boundary representation of shape `h` as kernel-neutral data
    /// ([`BrepDesc`]): every vertex, edge (exact curve + range), face (exact surface +
    /// orientation + loops of coedges with their pcurves), shell and solid, with shared
    /// edges and vertices referenced by index. A frozen body of a parametric export (a
    /// gear, a printed thread, an imported part) is rebuilt from it in the target
    /// (`docs/targets/FUSION.md`). Deterministic for a given shape (kernel traversal
    /// order). A surface or curve kind with no exact description is an error with code
    /// `E0511` naming the kind — never an approximation.
    ///
    /// The default errors (the [`StubBackend`] has no B-rep); the OCCT backend implements
    /// it.
    fn describe_brep(&mut self, _h: Handle) -> GeometryResult<BrepDesc> {
        Err(GeometryError::new(
            "this backend does not describe B-reps (describe_brep unimplemented)",
        ))
    }

    /// BUILD the shape a [`BrepDesc`] describes (the inverse of
    /// [`describe_brep`](Self::describe_brep)): the frozen bodies of a parametric model
    /// replayed through a backend (`datum_param::replay`). The topology is rebuilt as
    /// described (shared edges and vertices, the tolerances); a description that fails
    /// [`BrepDesc::validate`] is an `Err`.
    ///
    /// The default errors (the [`StubBackend`] has no B-rep); the OCCT backend implements
    /// it.
    fn build_brep(&mut self, _desc: &BrepDesc) -> GeometryResult<Handle> {
        Err(GeometryError::new(
            "this backend does not build B-reps (build_brep unimplemented)",
        ))
    }

    /// The COLLISION MESH of solid `h` at its pose ([`crate::collide`]): meshed once at
    /// [`crate::collide::MESH_DEFLECTION_MM`] with its MEASURED deviation (once more at a
    /// quarter of it when that deviation is too large), cached per handle; a handle made by
    /// moving a meshed one (`translate`, `rotate`, `locate`) reuses that mesh at the moved
    /// pose. `None` when the backend has no meshes, the shape cannot be meshed, or its
    /// measured deviation exceeds [`crate::collide::MAX_MESH_DEVIATION_MM`] — the caller
    /// then measures with the exact kernel. Never changes the shape itself (a later export meshes as before).
    fn collision_mesh(&mut self, _h: Handle) -> Option<crate::collide::MeshInstance> {
        None
    }

    /// The collision mesh of the SOLIDS of `h` alone, with a PROVEN box of all of its
    /// non-solid geometry ([`crate::collide::SolidsMesh`]): only for a shape that HAS
    /// non-solid geometry (so [`Self::collision_mesh`] refuses it as an open surface) and
    /// whose every non-solid atom has a proven box; meshed and measured as
    /// [`Self::collision_mesh`] meshes a shape, cached per handle. `None` (the default)
    /// otherwise. Never changes the shape itself.
    fn solids_collision_mesh(&mut self, _h: Handle) -> Option<crate::collide::SolidsMesh> {
        None
    }

    /// [`Self::collision_mesh`] of every handle of `hs`, in order: the same meshes, which a
    /// backend may build in parallel. The default builds them one by one.
    fn collision_meshes(&mut self, hs: &[Handle]) -> Vec<Option<crate::collide::MeshInstance>> {
        hs.iter().map(|&h| self.collision_mesh(h)).collect()
    }

    /// The backend's LOWERING MEMO ([`LoweringMemo`]): a design lowered on this backend
    /// before is not lowered again while its shapes are still in the arena. `None` (the
    /// default) lowers every time.
    fn lowering_memo(&mut self) -> Option<&mut LoweringMemo> {
        None
    }

    /// Whether every shape created before `mark` is still in the arena (no truncate has
    /// released part of it since). The default `false` makes the [`LoweringMemo`] unusable.
    fn arena_mark_live(&self, _mark: ArenaMark) -> bool {
        false
    }

    /// Grow solid `h` OUTWARD by a uniform 3D skin offset of `dist` (mm) — adds the
    /// fit clearance. The OCCT backend builds it with
    /// `BRepOffsetAPI_MakeOffsetShape::PerformByJoin` (a positive/outward skin
    /// offset) and REQUIRES: `dist` finite and `> 0`; a non-null, single VALID solid
    /// (`BRepCheck_Analyzer`); a finite volume; and an output volume STRICTLY GREATER
    /// than the input (an outward offset MUST add material — a no-op/collapse is
    /// rejected, mirroring the `shell` volume-sanity guard). A geometry too complex to
    /// offset surfaces as a clean `Err`, never a panic.
    ///
    /// The default errors so a focused test mock that offsets nothing need not provide
    /// it — an `offset_shape` it never calls surfaces as a clean `Err`, never a panic.
    /// The real backends ([`StubBackend`] and the OCCT backend) implement it.
    fn offset_shape(&mut self, _h: Handle, _dist: f64) -> GeometryResult<Handle> {
        Err(GeometryError::new(
            "this backend does not offset solids (offset_shape unimplemented)",
        ))
    }

    /// HOLLOW solid `h` to a uniform wall `thickness` (mm), removing the faces named
    /// by `open_faces` so the cavity opens to the outside (an open-top cup, a tray).
    /// The OCCT backend builds it with `BRepOffsetAPI_MakeThickSolid`, locating each
    /// open face by a pure, kernel-order-INDEPENDENT match against the resolved
    /// [`FaceKey`]s (nearest centroid + agreeing outward normal) the lowerer computed,
    /// and REQUIRING the operation report success before returning. A thickness that
    /// the kernel cannot offset (too thick for the wall) surfaces as a clean `Err`,
    /// never a panic. The result has STRICTLY LESS volume than the input (the
    /// interior is hollowed out).
    ///
    /// The DETERMINISM-CRITICAL SELECTION (which tag → which faces, canonically
    /// tie-broken per §3) is done by the lowerer in `datum-core`, NOT here — the
    /// backend only matches the resolved keys to its kernel faces. The default errors
    /// so a focused test mock that builds no shells need not provide it — a `shell` it
    /// never calls surfaces as a clean `Err`, never a panic. The real backends
    /// ([`StubBackend`] and the OCCT backend) implement it.
    fn shell(
        &mut self,
        _h: Handle,
        _open_faces: &[FaceKey],
        _thickness: f64,
    ) -> GeometryResult<Handle> {
        Err(GeometryError::new(
            "this backend does not support shelling (shell unimplemented)",
        ))
    }

    /// Round ONLY the edges named by `edges` of solid `h` with a uniform `radius`
    /// (mm) — the SELECTIVE fillet (Pillar 2 Phase 2). The OCCT backend builds it with
    /// the SAME `BRepFilletAPI_MakeFillet` the all-edges [`GeometryBackend::fillet`]
    /// uses, but adds ONLY the resolved keyed edges (the smallest possible kernel
    /// delta). Each [`EdgeKey`] is matched to its kernel edge by a pure,
    /// kernel-order-INDEPENDENT nearest-midpoint lookup; the determinism-critical
    /// SELECTION (which tag → which edges, canonically tie-broken per §3) was already
    /// done by the lowerer in `datum-core`. A radius too large for the smallest
    /// SELECTED edge (the kernel fillet fails to converge) surfaces as a clean `Err`
    /// (mapped to E0436 upstream), never a panic. The result has STRICTLY LESS volume
    /// than the input but MORE than the all-edges fillet (fewer edges rounded removes
    /// less material).
    ///
    /// The default errors so a focused test mock need not provide it. The real
    /// backends ([`StubBackend`] and the OCCT backend) implement it.
    fn fillet_edges(
        &mut self,
        _h: Handle,
        _edges: &[EdgeKey],
        _radius: f64,
    ) -> GeometryResult<Handle> {
        Err(GeometryError::new(
            "this backend does not support selective filleting (fillet_edges unimplemented)",
        ))
    }

    /// Bevel ONLY the edges named by `edges` of solid `h` with a uniform setback
    /// `distance` (mm) — the SELECTIVE chamfer (Pillar 2 Phase 2). The OCCT backend
    /// builds it with the SAME `BRepFilletAPI_MakeChamfer` the all-edges
    /// [`GeometryBackend::chamfer`] uses, but adds ONLY the resolved keyed edges. Edge
    /// matching and the determinism contract are exactly as for
    /// [`GeometryBackend::fillet_edges`]. A distance too large for the smallest
    /// SELECTED edge surfaces as a clean `Err` (mapped to E0436 upstream), never a
    /// panic.
    ///
    /// The default errors so a focused test mock need not provide it. The real
    /// backends ([`StubBackend`] and the OCCT backend) implement it.
    fn chamfer_edges(
        &mut self,
        _h: Handle,
        _edges: &[EdgeKey],
        _distance: f64,
    ) -> GeometryResult<Handle> {
        Err(GeometryError::new(
            "this backend does not support selective chamfering (chamfer_edges unimplemented)",
        ))
    }

    /// Round the edges of solid `h` that lie ENTIRELY inside-or-on the `region` solid
    /// with a uniform `radius` (mm) — the REGION-SELECTED fillet (`fillet_in`). Unlike
    /// [`fillet_edges`](Self::fillet_edges) (resolved construction tags of a primitive
    /// box), the selection is GEOMETRIC, so it works on any solid, including the result
    /// of booleans. The containment rule (implemented by the OCCT backend, documented in
    /// LANGUAGE.md): an edge is selected iff it is non-degenerate, is a SHARP manifold
    /// edge (exactly two distinct adjacent faces whose normals differ by more than
    /// ~0.1 rad at t = 1/4, 1/2, 3/4 — seams, already-smooth edges and shallow ridges the
    /// kernel would decline are skipped), and it lies IN or ON ONE solid of `region`
    /// (tolerance 1e-4 mm): 9 (straight) / 33 (curved) evenly spaced samples, endpoints
    /// included, plus the midpoint of every sub-interval between the edge's crossings with
    /// that solid's boundary. Edges are visited in the kernel's deterministic map order for
    /// the given shape.
    ///
    /// Errors: an `Err` with code `E0483` when the region selects NO edge (never a
    /// silent no-op), when the kernel declines a selected edge as too smooth, or when the
    /// round would propagate along a tangent chain to edges OUTSIDE the region (the kernel
    /// rounds whole tangent chains; it cannot stop part-way). The E0483 message is
    /// COMPLETE — the caller only prefixes the op — and names the edges involved by
    /// midpoint + length (for an empty selection, the sharp edges poking out of the
    /// region; for an escape, where the chain leaves it). Any other `Err` is a kernel
    /// fillet failure (mapped to E0430 upstream), its message naming the selected edge
    /// count and edges plus the diagnosis: the fillet builder's faulty tangent chains and
    /// problem corners, else — for several chains — which chain fails on its own (or that
    /// each works alone and they fail where they meet). The default errors so focused test
    /// mocks need not provide it; the real backends implement it.
    fn fillet_in(&mut self, _h: Handle, _region: Handle, _radius: f64) -> GeometryResult<Handle> {
        Err(GeometryError::new(
            "this backend does not support region-selected filleting (fillet_in unimplemented)",
        ))
    }

    /// Bevel the edges of solid `h` lying ENTIRELY inside-or-on the `region` solid with
    /// a uniform setback `distance` (mm) — the REGION-SELECTED chamfer (`chamfer_in`).
    /// The selection rule and error contract are exactly those of
    /// [`fillet_in`](Self::fillet_in) (`E0483` for an empty selection; any other `Err`
    /// maps to E0433 upstream).
    fn chamfer_in(
        &mut self,
        _h: Handle,
        _region: Handle,
        _distance: f64,
    ) -> GeometryResult<Handle> {
        Err(GeometryError::new(
            "this backend does not support region-selected chamfering (chamfer_in unimplemented)",
        ))
    }

    /// Drag profile face `h` along `path` (a deterministic polyline computed by the
    /// lowerer), producing a swept solid — a pipe / elbow / spring (Pillar 2 Phase
    /// 3). The OCCT backend builds the path WIRE through the [`PathSpec`] points and
    /// runs `BRepOffsetAPI_MakePipeShell` (with `MakeSolid`), REQUIRING `IsDone()`
    /// before returning. A self-intersecting sweep (a path that bends tighter than the
    /// section) surfaces as a clean `Err` (mapped to E0443 upstream), never a panic.
    ///
    /// The DETERMINISM-CRITICAL path discretization is done by the lowerer
    /// (`datum-core`), NOT here. The default errors so a focused test mock that sweeps
    /// nothing need not provide it — a `sweep` it never calls surfaces as a clean
    /// `Err`. The real backends ([`StubBackend`] and the OCCT backend) implement it.
    fn sweep(&mut self, _h: Handle, _path: &PathSpec) -> GeometryResult<Handle> {
        Err(GeometryError::new(
            "this backend does not support sweeping (sweep unimplemented)",
        ))
    }

    /// POINT-PATH sweep: drag the planar profile FACE `profile` (a single outline in the
    /// `Z = 0` plane, no holes) along the smooth spine of `path` (see [`PointPathSpec`]),
    /// keeping it UPRIGHT relative to `path.up` — the conveyor track / chain-guide channel
    /// primitive. Existing [`sweep`](Self::sweep)s keep their Frenet frame unchanged.
    ///
    /// Placement: the profile's origin rides the spine, its local `+Z` along the TRUE
    /// tangent (so every section is perpendicular to the path, and the profile's `+Z` face
    /// normal points in the travel direction, as for [`sweep`](Self::sweep)) and its local
    /// `+Y` along the `up` in force there minus its tangential part; its local `+X` is
    /// `Y × Z`. The OCCT backend runs `BRepOffsetAPI_MakePipeShell` with an AUXILIARY SPINE
    /// (the spine shifted along that projected `up`) in normal-plane mode, which yields
    /// exactly this frame — it never twists or flips. A closed loop yields a closed tube
    /// with no end caps. The result is a VALID solid with positive volume; for a section
    /// whose centroid is on the spine its volume is `A·L` (A = profile area, L = spine
    /// length, Pappus), on a 3D path too.
    ///
    /// Errors (each an `Err` whose message is prefixed `sweep_point_path:`):
    ///  - the geometry-free defects of [`validate_point_path`] (the [`PointPathDefect`]
    ///    text — run it first in the front-end to map each to an E-code);
    ///  - `the path runs parallel to \`up\` near (x, y, z) …` — the tangent comes within 1°
    ///    of the `up` in force somewhere (use a [`PathUp::PerPoint`] for a path that turns
    ///    vertical); `the \`up\` directions turn too fast near …` — a per-point blend
    ///    collapsed between two points;
    ///  - `the sweep folds on itself near (x, y, z): the path bends at radius R mm there but
    ///    the profile reaches E mm toward the bend` — a LOCAL self-intersection;
    ///  - `the swept solid intersects itself near (x, y, z): …` — a GLOBAL one (two
    ///    non-adjacent stretches of the sweep touch or overlap);
    ///  - `the spine has a cusp …`, `could not fit a smooth spine …`, a bad profile (`not
    ///    a face` / `not planar` / `not in the z = 0 plane` / `must be a single closed
    ///    outline (no holes)`), a stale/unknown handle, or a kernel failure / invalid
    ///    result.
    ///
    /// The default errors so focused test mocks need not provide it.
    fn sweep_point_path(
        &mut self,
        _profile: Handle,
        _path: &PointPathSpec,
    ) -> GeometryResult<Handle> {
        Err(GeometryError::new(
            "this backend does not sweep along point paths (sweep_point_path unimplemented)",
        ))
    }

    /// [`sweep_point_path`](Self::sweep_point_path) over only the stretch `[u_from, u_to]`
    /// of the spine PARAMETER (the chord-length parameter of [`PointPathSpec`]'s spine; on a
    /// closed loop `u_from` in `[0, U)` and `u_to` up to one lap past it, crossing the seam).
    /// The SAME spine and `up` field as the whole sweep — the stretch of the very curve, not
    /// a re-fitted one — so every section sits in exactly the frame the whole sweep gives it
    /// there; the stretch is an OPEN tube capped at both ends. The `sub_path` sweep (and
    /// `rack_along`'s band). Errors as [`sweep_point_path`](Self::sweep_point_path), plus a
    /// range outside the spine or `u_to <= u_from`. The default errors.
    fn sweep_point_path_range(
        &mut self,
        _profile: Handle,
        _path: &PointPathSpec,
        _u_from: f64,
        _u_to: f64,
    ) -> GeometryResult<Handle> {
        Err(GeometryError::new(
            "this backend does not sweep along point-path stretches (sweep_point_path_range \
             unimplemented)",
        ))
    }

    /// SEGMENT-PATH sweep: drag the planar profile FACE `profile` (a single outline in the
    /// `Z = 0` plane, no holes) through the frames of `path` (see [`SegmentSweepSpec`]). The
    /// faces along a line are those of a prism and round an arc those of a solid of revolution
    /// — true planes, cylinders, cones and tori where the outline is lines and arcs; only a
    /// spline piece is approximated as [`sweep_point_path`](Self::sweep_point_path)'s walls
    /// are. One solid, capped at both ends, with a seam at every joint.
    ///
    /// Errors (prefixed `sweep_segment_path:`) in the words of
    /// [`sweep_point_path`](Self::sweep_point_path): `the sweep folds on itself near …`, `the
    /// swept solid intersects itself near …`, a bad profile or handle, a kernel failure; plus a
    /// malformed request ([`SegmentSweepSpec::defect`]). The default errors.
    fn sweep_segment_path(
        &mut self,
        _profile: Handle,
        _path: &SegmentSweepSpec,
    ) -> GeometryResult<Handle> {
        Err(GeometryError::new(
            "this backend does not sweep along segment paths (sweep_segment_path unimplemented)",
        ))
    }

    /// Sweep sections at equally spaced angles on an analytic arc or helix.
    fn analytic_sweep_sections(
        &mut self,
        _faces: &[Handle],
        _path: &PathSpecKind,
    ) -> GeometryResult<Handle> {
        Err(GeometryError::new(
            "this backend does not support varying analytic sweeps",
        ))
    }

    /// Sweep one section per path point, pinning each in the point's tangent/up frame.
    fn sweep_sections(
        &mut self,
        _faces: &[Handle],
        _path: &PointPathSpec,
    ) -> GeometryResult<Handle> {
        Err(GeometryError::new(
            "this backend does not support varying sweeps",
        ))
    }

    /// SAMPLE the spine [`sweep_point_path`](Self::sweep_point_path) fits for `path`: the
    /// point and first derivative (`dP/du`) at each spine parameter in `params` (the
    /// spine's own chord-length parameter, `0 ..= U`; a loop's `U` includes the closing
    /// chord). A read-only query — nothing is built or pushed. It lets a test assert that
    /// [`crate::route::Route`] (the pure-Rust copy of this spine the `ride` kinematics run
    /// on) matches the kernel's curve within a stated tolerance.
    ///
    /// Errors (prefixed `sample_point_path_spine:`): the [`PointPathDefect`]s of
    /// [`validate_point_path`], a parameter outside `[0, U]` or non-finite, a failed fit.
    /// The default (and the stub, which has no kernel curve) errors.
    fn sample_point_path_spine(
        &mut self,
        _path: &PointPathSpec,
        _params: &[f64],
    ) -> GeometryResult<Vec<SpineSample>> {
        Err(GeometryError::new(
            "this backend does not sample point-path spines (sample_point_path_spine \
             unimplemented)",
        ))
    }

    /// Blend between the ordered profile-face `sections` (each already placed at its
    /// own height by the lowerer), producing a lofted solid — a smoothly
    /// transitioning horn (Pillar 2 Phase 3). The OCCT backend runs
    /// `BRepOffsetAPI_ThruSections` (with `isSolid`) over the section wires, REQUIRING
    /// `IsDone()` before returning. Needs ≥ 2 sections (enforced upstream as E0442);
    /// incompatible/non-coplanar sections surface as a clean `Err` (mapped to E0443
    /// upstream), never a panic.
    ///
    /// The default errors so a focused test mock that lofts nothing need not provide
    /// it — a `loft` it never calls surfaces as a clean `Err`. The real backends
    /// ([`StubBackend`] and the OCCT backend) implement it.
    fn loft(&mut self, _sections: &[Handle]) -> GeometryResult<Handle> {
        Err(GeometryError::new(
            "this backend does not support lofting (loft unimplemented)",
        ))
    }

    /// Sew the supplied faces into one closed, manifold solid.
    fn stitch(&mut self, _faces: &[Handle]) -> GeometryResult<Handle> {
        Err(GeometryError::new("this backend does not stitch surfaces"))
    }

    /// Build a solid by offsetting a face along its normal and closing the sides.
    fn thicken(&mut self, _face: Handle, _distance: f64) -> GeometryResult<Handle> {
        Err(GeometryError::new("this backend does not thicken surfaces"))
    }

    /// Loft arbitrarily placed sections. A measuring kernel also checks the result for
    /// self-intersection, since the section planes can turn back through the solid.
    fn loft_placed(&mut self, sections: &[Handle]) -> GeometryResult<Handle> {
        self.loft(sections)
    }

    /// Read a foreign STEP B-rep from `path` (Pillar 5), returning the imported
    /// solid's [`Handle`] AND a deterministic content hash of the file BYTES (so the
    /// same bytes always yield the same geometry — the determinism / content-
    /// addressing rule §4.2). The OCCT backend reads it with `STEPControl_Reader`
    /// (`ReadFile` -> gate on `IFSelect_RetDone` -> `TransferRoots` -> `OneShape`,
    /// REQUIRING a non-null solid), so a missing/unreadable file, a malformed STEP, or
    /// a reader that yields no solid surfaces as a clean `Err` (mapped to E0445/E0446
    /// upstream), never a panic or half/null shape. This is the ONLY place the asset
    /// file is read — never in the fuel-limited evaluator (the no-I/O-in-eval rule).
    ///
    /// The default errors so a backend that imports nothing need not provide it — an
    /// `import_step` it never calls surfaces as a clean `Err`. The real backends
    /// ([`StubBackend`] and the OCCT backend) implement it.
    fn import_step(&mut self, _path: &std::path::Path) -> GeometryResult<(Handle, String)> {
        Err(GeometryError::new(
            "this backend does not support importing STEP (import_step unimplemented)",
        ))
    }

    /// Read ONE product of a STEP file (`import_geometry x "f.stp#name";`): the first
    /// product or sub-assembly named `product` (an instance's name or its product's, in
    /// the file's assembly order), with every solid under it at its place in the file,
    /// plus the file's content hash like [`Self::import_step`]. A file with no such
    /// product is an `Err` whose message holds `no product named`. The default errors.
    fn import_step_product(
        &mut self,
        _path: &std::path::Path,
        _product: &str,
    ) -> GeometryResult<(Handle, String)> {
        Err(GeometryError::new(
            "this backend does not import a STEP product (import_step_product unimplemented)",
        ))
    }

    /// [`Self::import_step_product`] of `product`, told the OTHER products of the same
    /// file the design reads (`others`): a backend with a persistent geometry cache may
    /// read them all from the one transfer of the file this import makes, and keep each
    /// where its own later import finds it (the cache entry that import would write), so a
    /// file with several imported products is transferred once, not once per product. The
    /// result is that of [`Self::import_step_product`]; the default is exactly that.
    fn import_step_product_among(
        &mut self,
        path: &std::path::Path,
        product: &str,
        _others: &[String],
    ) -> GeometryResult<(Handle, String)> {
        self.import_step_product(path, product)
    }

    /// Read a foreign STL mesh from `path` (Pillar 5), returning the imported solid's
    /// [`Handle`] AND a deterministic content hash of the file BYTES (§4.2). The OCCT
    /// backend reads it with `RWStl::ReadFile` (gated on success), so a missing/
    /// unreadable/malformed file surfaces as a clean `Err` (E0445/E0446 upstream),
    /// never a panic. Like [`GeometryBackend::import_step`] this is the ONLY place the
    /// asset is read — never in the evaluator.
    ///
    /// The default errors so a backend that imports nothing need not provide it. The
    /// real backends ([`StubBackend`] and the OCCT backend) implement it.
    fn import_stl(&mut self, _path: &std::path::Path) -> GeometryResult<(Handle, String)> {
        Err(GeometryError::new(
            "this backend does not support importing STL (import_stl unimplemented)",
        ))
    }

    /// Read a foreign MULTI-BODY STEP from `path` (assembly-motion inference M0) and
    /// EXPLODE it into its N DISTINCT, NON-FUSED solids, returning each solid's [`Handle`]
    /// in a STABLE CANONICAL order (sorted by centroid, then volume as tie-break — never
    /// the kernel's `TopExp` order, so the SAME file yields the SAME order across OCCT
    /// versions / re-exports) PLUS a deterministic content hash of the file BYTES (§4.2).
    /// This is the inverse of the compound export: `assembly(...)`/`import_assembly` group
    /// separable members, so re-importing that STEP recovers exactly those members with
    /// the inter-part clearance gap intact.
    ///
    /// A STEP that reads but contains NO separable `TopAbs_SOLID` (or an STL mesh) is an
    /// `Err` with code `E0448`; a pair of symmetric twins that share an equal canonical key
    /// (so they cannot be deterministically ordered) is `E0466`; a malformed read is
    /// E0446 upstream. The lowerer maps each to its localized diagnostic.
    ///
    /// The default errors so a backend that imports nothing need not provide it. The real
    /// backends ([`StubBackend`] and the OCCT backend) implement it.
    fn import_assembly(
        &mut self,
        _path: &std::path::Path,
    ) -> GeometryResult<(Vec<Handle>, String)> {
        Err(GeometryError::new(
            "this backend does not support importing a multi-body assembly \
             (import_assembly unimplemented)",
        ))
    }

    /// Resolve + MEASURE the dominant MATE feature of imported solid `h` (Pillar 5
    /// Phase 3). `mate_code` selects which feature (0 = `mate_outer`, the largest
    /// analytic OUTER cylinder; 1 = `mate_bore`, the dominant INNER cylinder; 2 =
    /// `mate_face`, the largest planar SEATING face), matching [`crate::ir::MateKind`].
    /// Returns the feature's [`MateMeasurement`] — chiefly its characteristic DIAMETER
    /// (mm, the across-feature size the pocket/bevel are sized to) plus the seating-face
    /// depth datum — MEASURED off the real B-rep, so the author never types the foreign
    /// part's size.
    ///
    /// The resolution is the DETERMINISTIC §3 rule (the largest feature by area, an
    /// ε-tie-broken canonical ordering, never OCCT iteration order). A tag that resolves
    /// to ZERO features returns an `Err` with code `E0450`; an AMBIGUOUS one (two equally
    /// dominant features within ε) returns `E0451`; an STL mesh, which has no clean
    /// analytic feature, returns `E0448`. The lowerer maps each to its localized
    /// diagnostic.
    ///
    /// The default errors so a backend that measures no mates need not provide it — a
    /// `measure_mate` it never calls surfaces as a clean `Err`. The real backends
    /// ([`StubBackend`] and the OCCT backend) implement it.
    fn measure_mate(&mut self, _h: Handle, _mate_code: u8) -> GeometryResult<MateMeasurement> {
        Err(GeometryError::new(
            "this backend does not support mate-feature measurement (measure_mate unimplemented)",
        ))
    }

    /// A compound assembly of `parts` — a single shape grouping several solids
    /// without a boolean merge. Exports validly even when the parts are merely
    /// tangent (touching, not overlapping), which a boolean `fuse` is not robust
    /// against.
    fn compound(&mut self, parts: &[Handle]) -> GeometryResult<Handle>;

    /// The minimal distance (mm) between solids `a` and `b`. `0.0` when the two
    /// solids touch or overlap — but it is the gap between their BOUNDARIES, so a solid
    /// wholly inside another can read positive: never take it as proof that two bodies
    /// are apart (that is [`Self::separation`]).
    ///
    /// A backend that cannot measure (e.g. the dependency-free stub) returns an
    /// `Err`, which the M2 discharge engine maps to an *indeterminate* result —
    /// never a silent pass.
    fn distance(&mut self, a: Handle, b: Handle) -> GeometryResult<f64>;

    /// The SEPARATION (mm) of solids `a` and `b`: [`Self::distance`], but `0.0` also when
    /// one lies wholly INSIDE the other, so a positive value PROVES the two share no volume.
    /// EVERY reading that takes a positive value as "apart" uses it — the insertion sweep's
    /// skipped booleans, the collision pass's shortcut, the joint proofs' swept envelopes
    /// and certified poses, the ride / threading clearances and the `clearance` obligation.
    /// OCCT's distance is the gap between the boundaries — a solid nested inside a COMPOUND
    /// (a boolean result) reads as apart — so its backend overrides this; the default is
    /// the distance.
    fn separation(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
        self.distance(a, b)
    }

    /// Whether the [`Self::separation`] of `a` and `b` is finite and above `eps` (mm) — the
    /// proof that the two share no volume, without the distance itself. Exactly that
    /// decision; a backend may reach it without measuring the whole distance (OCCT measures
    /// only the sub-shape pairs whose boxes come within `eps`). The default measures it.
    fn separation_exceeds(&mut self, a: Handle, b: Handle, eps: f64) -> GeometryResult<bool> {
        let d = self.separation(a, b)?;
        Ok(d.is_finite() && d > eps)
    }

    /// The exact measurements of many pairs, in order. For each `(a, b, apart_first)`:
    /// [`Self::separation_exceeds`]`(a, b, eps)` when `apart_first`, then — unless that
    /// proved the pair apart — [`Self::common_volume`]`(a, b)`. Exactly the results of those
    /// calls made one by one (each reads only its two shapes), so a backend may measure the
    /// pairs in parallel; the default makes the calls one by one.
    fn exact_pairs(&mut self, pairs: &[(Handle, Handle, bool)], eps: f64) -> Vec<ExactPair> {
        pairs
            .iter()
            .map(|&(a, b, apart_first)| {
                let apart = apart_first.then(|| self.separation_exceeds(a, b, eps));
                let common = (!matches!(apart, Some(Ok(true)))).then(|| self.common_volume(a, b));
                ExactPair { apart, common }
            })
            .collect()
    }

    /// What [`Self::cut`]`(a, b)` leaves of `a`, measured, for many pairs in order: exactly
    /// [`cut_measure_serial`] of each (each reads only its two shapes, and no difference is
    /// kept), so a backend may measure the pairs in parallel; the default measures them one
    /// by one.
    fn cut_measures(&mut self, pairs: &[(Handle, Handle)]) -> Vec<GeometryResult<VolumeArea>> {
        pairs
            .iter()
            .map(|&(a, b)| cut_measure_serial(self, a, b))
            .collect()
    }

    /// [`Self::volume`] and then [`Self::surface_area`] of many shapes, in order: exactly the
    /// results of those calls made one by one (each reads only its shape), so a backend may
    /// measure the shapes in parallel; the default measures them one by one.
    fn shape_measures(&mut self, shapes: &[Handle]) -> Vec<VolumeArea> {
        shapes
            .iter()
            .map(|&h| VolumeArea {
                volume: self.volume(h),
                area: self.surface_area(h),
            })
            .collect()
    }

    /// The volume (mm³) of the boolean intersection (common part) of solids `a`
    /// and `b`. `0.0` (or a value within a small epsilon of it) when the two
    /// solids do not interpenetrate. A positive value means they interfere. This
    /// is the measurement that discharges a `no_interference` /
    /// `interference(a, b) <= 0` obligation.
    ///
    /// A backend that cannot measure returns an `Err`, which the discharge engine
    /// maps to an *indeterminate* result — never a silent pass.
    fn common_volume(&mut self, a: Handle, b: Handle) -> GeometryResult<f64>;

    /// MANY INDEPENDENT kernel queries at once, answered in INPUT ORDER — each exactly as
    /// [`pair_query_serial`] answers it (the same values bit for bit, the same errors), so a
    /// caller's decisions are those of the serial calls whatever the backend runs
    /// concurrently and in whatever order its threads finish. The placed operands are
    /// released again: the arena is left as it was (a concurrent backend never adds them).
    ///
    /// For the queries a loop would make one after another when each is independent of the
    /// answers before it: the motion check's probes of a pair's samples, a retention sweep's
    /// booleans at its distances, the collision pass's pairs, an insertion path's steps.
    /// The default answers them one by one ([`Self::pair_queries_until`]); the OCCT backend
    /// runs them on the rayon pool.
    fn pair_queries(&mut self, queries: &[PairQuery]) -> Vec<PairAnswer> {
        self.pair_queries_until(queries, &|_| false)
            .into_iter()
            .map(|a| {
                a.unwrap_or_else(|| PairAnswer {
                    first: Err(GeometryError::new("the batch left this query unanswered")),
                    then: None,
                })
            })
            .collect()
    }

    /// [`Self::pair_queries`] for a caller that reads the answers in order only up to the
    /// FIRST one `stop` holds for (the first colliding sample, the first blocked step): every
    /// answer up to and including that one is `Some` (exactly [`pair_query_serial`]'s), an
    /// answer after it may be `None` (left unmeasured — work saved, never a different
    /// decision). `stop` must be a pure function of the answer. The default answers the
    /// queries one by one and stops there.
    fn pair_queries_until(
        &mut self,
        queries: &[PairQuery],
        stop: &(dyn Fn(&PairAnswer) -> bool + Sync),
    ) -> Vec<Option<PairAnswer>> {
        let mut out = Vec::with_capacity(queries.len());
        let mut stopped = false;
        for q in queries {
            if stopped {
                out.push(None);
                continue;
            }
            let a = pair_query_serial(self, q);
            stopped = stop(&a);
            out.push(Some(a));
        }
        out
    }

    /// INDEPENDENT CHAINS of kernel measurements at once: each chain's jobs in its order,
    /// stopping after the first answer `stop` holds for (the later jobs of that chain are
    /// left out: its answers are a prefix of it), every answer exactly
    /// [`measure_job_serial`]'s — so the caller's decisions are those of the serial calls
    /// whatever the backend runs concurrently. A chain is for jobs on the same shapes where
    /// a later one is only asked when the earlier ones passed (a spring's two ground ends);
    /// jobs of different chains must not depend on one another. The arena is left as it
    /// was. `stop` must be a pure function of the answer.
    ///
    /// The default answers the chains one after the other; the OCCT backend runs them on
    /// its kernel pool, one chain per worker.
    fn measure_chains(
        &mut self,
        chains: &[Vec<MeasureJob>],
        stop: &(dyn Fn(&MeasureAnswer) -> bool + Sync),
    ) -> Vec<Vec<MeasureAnswer>> {
        chains
            .iter()
            .map(|chain| {
                let mut out = Vec::with_capacity(chain.len());
                for job in chain {
                    let a = measure_job_serial(self, job);
                    let done = stop(&a);
                    out.push(a);
                    if done {
                        break;
                    }
                }
                out
            })
            .collect()
    }

    /// Validate that a derived body is one closed, positive-volume solid.
    fn valid_single_solid(&mut self, _body: Handle) -> GeometryResult<bool> {
        Err(GeometryError::new("this backend cannot validate a solid"))
    }

    /// Measure overlap of a ground pad with finished planar seat material.
    /// `coil_outward` faces the seat and `seat_inward` points into it. A
    /// positive result returns the area, its localized mask and the signed
    /// offset along `coil_outward`. The mask spans `tolerance` on either side
    /// of the finished plane. Only a single parallel bearing plane is measurable.
    fn planar_bearing(
        &mut self,
        _coil: Handle,
        _seat: Handle,
        _center: [f64; 3],
        _coil_outward: [f64; 3],
        _seat_inward: [f64; 3],
        _tolerance: f64,
    ) -> GeometryResult<Option<(f64, Handle, f64)>> {
        Err(GeometryError::new(
            "this backend cannot measure planar spring bearings",
        ))
    }

    /// Find a finished, continuously cylindrical guide in the locator frame.
    /// An empty result means no cylindrical guide matches the locator.
    fn cylindrical_spans(
        &mut self,
        _member: Handle,
        _nominal_radius: f64,
        _bore: bool,
    ) -> GeometryResult<Vec<CylindricalSpan>> {
        Err(GeometryError::new(
            "this backend cannot measure cylindrical spring guides",
        ))
    }

    /// The finished, FULL-RING conical surfaces of `member` in the locator frame — the
    /// LEAD-INS of a guide (`spring_mount/carry.rs` NO CATCH): each a coaxial frustum with
    /// its axial limits and the radius at each of them. `bore` asks for the faces whose
    /// material lies outside them (a bore) instead of inside (a rod), exactly like
    /// [`Self::cylindrical_spans`]; `nominal_radius` only orders the result. A cone face
    /// that covers less than a complete ring (a trimmed, keyed or flattened taper) is NOT
    /// reported, so a caller measures nothing for it and claims nothing.
    ///
    /// An empty result means the member has no such cone. A backend that cannot measure
    /// (the dependency-free [`StubBackend`]) returns an `Err`, never a fabricated span.
    fn conical_spans(
        &mut self,
        _member: Handle,
        _nominal_radius: f64,
        _bore: bool,
    ) -> GeometryResult<Vec<ConicalSpan>> {
        Err(GeometryError::new(
            "this backend cannot measure conical spring guides",
        ))
    }

    /// The volume (mm³) of a single solid `h`. This is the measurement the
    /// Milestone-5 optimizer turns into a MASS objective (`mass = volume *
    /// density`), so it can search a design param for the lightest / least-material
    /// feasible value.
    ///
    /// The OCCT backend integrates it over the exact faces, from knot to knot, and closes the
    /// gaps they leave at their edges (the shim's `measure.cpp`, like
    /// [`GeometryBackend::common_volume`]). A backend that cannot measure
    /// (the dependency-free [`StubBackend`]) returns an `Err`, which the optimizer must
    /// treat as the mass being UNAVAILABLE / indeterminate — never a fabricated
    /// number. The returned value is guaranteed finite and non-negative.
    fn volume(&mut self, h: Handle) -> GeometryResult<f64>;

    /// Whether `h` has an OPEN surface beside its solids or instead of one: a sheet that an import
    /// brought along, a mesh with a hole. It encloses nothing, and what
    /// [`GeometryBackend::volume`] reads for it depends on where that volume is taken about. The
    /// default is for backends whose shapes are solids.
    fn has_open_surface(&mut self, _h: Handle) -> GeometryResult<bool> {
        Ok(false)
    }

    /// How far (mm³) [`GeometryBackend::volume`] of `h` may be off; infinite where the backend could
    /// measure it but not say how well. The default is for backends whose volumes are exact.
    fn volume_error(&mut self, _h: Handle) -> GeometryResult<f64> {
        Ok(0.0)
    }

    /// An error where [`GeometryBackend::volume`] of `h` is no sum over its bodies: a mesh in it whose
    /// surface faces inwards and is no cavity takes its volume off the others'.
    /// [`GeometryBackend::volume_overlaps`] says the same; this is for who does not ask what the bodies
    /// share. The default is for backends whose shapes are solids.
    fn volume_adds_up(&mut self, _h: Handle) -> GeometryResult<()> {
        Ok(())
    }

    /// The total face area (mm²) of shape `h`, over the exact faces (as
    /// [`GeometryBackend::volume`]), no meshing. The retained-joint ATTACHMENT proof reads the
    /// contact area of a feature with the rest of its part from it (`(A(f) + A(rest) −
    /// A(part)) / 2`). A backend that cannot measure returns an `Err` (the default; the
    /// [`StubBackend`] inherits it) — mapped to *indeterminate*, never a fabricated area.
    fn surface_area(&mut self, _h: Handle) -> GeometryResult<f64> {
        Err(GeometryError::new(
            "this backend does not support area measurement (surface_area unimplemented)",
        ))
    }

    /// The number of separate PIECES of material in `h`: solids that overlap or share a
    /// face count as one (they are fused first), a solid counts once per outer shell (an
    /// enclosed void is no piece), a free shell / face counts as a piece; solids touching
    /// only along an edge or at a point stay separate. A part that prints as two pieces
    /// reads `2` — the retained-joint attachment proof (`E0740`). A backend that cannot
    /// measure returns an `Err` (the default; the [`StubBackend`] inherits it).
    fn connected_pieces(&mut self, _h: Handle) -> GeometryResult<usize> {
        Err(GeometryError::new(
            "this backend does not support connectivity measurement (connected_pieces \
             unimplemented)",
        ))
    }

    /// The extent (mm) of solid `h` along the unit direction `(dx, dy, dz)` — the
    /// sweep length `L` for the swept-channel cutter. The OCCT backend builds the
    /// axis-aligned bounding box (`Bnd_Box` + `BRepBndLib::Add`), projects its 8
    /// corners onto the (normalized) direction, and returns `(max - min)`. The
    /// direction must be finite and non-zero; the shape must have a non-void box.
    ///
    /// This is a MEASUREMENT (like [`GeometryBackend::volume`]): a backend that
    /// cannot measure (the dependency-free [`StubBackend`]) returns an `Err`, never a
    /// fabricated number. The returned value is guaranteed finite and non-negative.
    ///
    /// The box is CONSERVATIVE, not tight: `BRepBndLib::Add` boxes B-spline control
    /// poles, a planar face's UV rectangle and the shape tolerances, so on filleted /
    /// tilted / post-boolean geometry it can over-state the extent by millimetres. That
    /// is the safe direction for the ALGORITHMIC callers (sweep, insertion and retraction
    /// lengths); a REPORTED dimension uses [`GeometryBackend::measure_bbox_tight`].
    fn bounding_extent(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> GeometryResult<f64>;

    /// The axis-aligned bounding box (mm) of solid `h`. The OCCT backend builds the
    /// exact-geometry box (`Bnd_Box` + `BRepBndLib::Add`, like
    /// [`GeometryBackend::bounding_extent`]) and returns its `min`/`max` corners. Like
    /// `bounding_extent` it is a fast CONSERVATIVE enclosure (it may be looser than the
    /// part) — right for safety bounds (motion-inference radii); a dimension shown to
    /// the user, or a point placed ON the part (the robot-plan grip), comes from
    /// [`GeometryBackend::measure_bbox_tight`].
    ///
    /// The default errors so a backend that measures no boxes need not provide it — an
    /// unmeasurable `measure_bbox` surfaces as a clean `Err` (mapped to *indeterminate*
    /// by the caller), never a fabricated box. Only the OCCT backend implements it; the
    /// dependency-free [`StubBackend`] inherits this `Err`.
    fn measure_bbox(&mut self, _h: Handle) -> GeometryResult<BBox> {
        Err(GeometryError::new(
            "this backend does not support bounding-box measurement (measure_bbox unimplemented)",
        ))
    }

    /// The TIGHT axis-aligned bounding box (mm) of solid `h` — the box a REPORTED
    /// dimension uses (the `datum draw` title block's `overall`, the `--section` extent
    /// check). The OCCT backend uses `BRepBndLib::AddOptimal` on the exact geometry with
    /// no tolerance inflation (a mesh-only shape such as an imported STL falls back to
    /// its triangulation), so a filleted or tilted part reports its true extent instead of
    /// [`measure_bbox`](Self::measure_bbox)'s conservative one. Deterministic for a given
    /// shape; callers quantize before display.
    ///
    /// The default delegates to [`measure_bbox`](Self::measure_bbox), so a backend (or a
    /// focused test mock) with a single box notion need not provide both; an
    /// unmeasurable box is an `Err`, never a fabricated one.
    fn measure_bbox_tight(&mut self, h: Handle) -> GeometryResult<BBox> {
        self.measure_bbox(h)
    }

    /// The world-space VOLUMETRIC centroid (mm) — the true center of mass — of solid `h`.
    /// The OCCT backend measures it over the same closed surface as [`GeometryBackend::volume`]
    /// (the shim's `measure.cpp`), so it is the geometry's real centroid, NOT the AABB midpoint.
    /// A shape with an open surface ([`GeometryBackend::has_open_surface`]) has none, and one
    /// that is not known to 1e-4 mm is none: an `Err`.
    ///
    /// This is the reference assembly-motion inference pins the mating-axis SIGN from (the
    /// moving centroid projected on the axis relative to the static one). The AABB midpoint is
    /// WRONG for an asymmetric part — its box center can sit on the far side of the static from
    /// the true centroid, flipping the extraction / +θ-vs-−θ direction — so the sign must use
    /// this volumetric centroid.
    ///
    /// The default errors so a backend that measures no centroids need not provide it — an
    /// unmeasurable `centroid` surfaces as a clean `Err` (mapped to *indeterminate* by the
    /// caller), never a fabricated point. Only the OCCT backend implements it; the
    /// dependency-free [`StubBackend`] inherits this `Err`. The returned components are
    /// guaranteed finite.
    fn centroid(&mut self, _h: Handle) -> GeometryResult<[f64; 3]> {
        Err(GeometryError::new(
            "this backend does not support centroid measurement (centroid unimplemented)",
        ))
    }

    /// `datum inspect`: every SOLID of a STEP file at its place in the file, in file order
    /// (free shapes, then depth first through the assembly tree), each with the path of
    /// instance / product names above it (`asm/part`; `part #2` for a product's second
    /// solid). A surface model's faces come as one body. Measurement only. The default
    /// errors.
    fn import_step_bodies(
        &mut self,
        _path: &std::path::Path,
    ) -> GeometryResult<Vec<(Handle, String)>> {
        Err(GeometryError::new(
            "this backend does not inspect STEP files (import_step_bodies unimplemented)",
        ))
    }

    /// The solids of `h`, each as a fresh handle, in kernel order; a shape without a solid
    /// (an imported STL shell) is itself. The default errors.
    fn solids_of(&mut self, _h: Handle) -> GeometryResult<Vec<Handle>> {
        Err(GeometryError::new(
            "this backend does not list solids (solids_of unimplemented)",
        ))
    }

    /// Mass properties (unit density), tight box, topology and face kinds of `h` — the
    /// `datum inspect` body table ([`crate::inspect::Survey`]). The default errors.
    fn survey(&mut self, _h: Handle) -> GeometryResult<crate::inspect::Survey> {
        Err(GeometryError::new(
            "this backend does not survey shapes (survey unimplemented)",
        ))
    }

    /// For each ray `[ox, oy, oz, dx, dy, dz]` (direction non-zero) the ray parameters
    /// `t >= 0` (mm along the normalised direction) of every crossing with a face of `h`,
    /// exact (no mesh), however narrow the opening it leads into; a ray through an edge may
    /// report the crossing once per face. A ray that runs along a free-form face or only touches
    /// one is answered as one right beside it (some 1e-6 mm, 1e-5 mm at an offset surface); so is
    /// one through the tip of a dome that its surface does not quite close (three times as far as
    /// the hole reaches). Where that does not tell the crossings either, the whole call is an
    /// error. The default errors.
    fn ray_hits(&mut self, _h: Handle, _rays: &[[f64; 6]]) -> GeometryResult<Vec<Vec<f64>>> {
        Err(GeometryError::new(
            "this backend does not cast rays (ray_hits unimplemented)",
        ))
    }

    /// Closed cutter centerlines of a constant-section plate oriented in XY.
    fn laser_profile(
        &mut self,
        _h: Handle,
        _kerf: f64,
    ) -> GeometryResult<crate::laser::CutProfile> {
        Err(GeometryError::new(
            "laser profile requires a geometry kernel",
        ))
    }

    /// The curves where the axis-aligned plane `p[axis] = offset` (0/1/2 = X/Y/Z) cuts `h`
    /// ([`crate::inspect::SectionCurve`]: lines and circles exact, other curves sampled
    /// within 1e-4 mm). A plane that misses `h` gives none. The default errors.
    fn section_curves(
        &mut self,
        _h: Handle,
        _axis: usize,
        _offset: f64,
    ) -> GeometryResult<Vec<crate::inspect::SectionCurve>> {
        Err(GeometryError::new(
            "this backend does not section shapes (section_curves unimplemented)",
        ))
    }

    /// Batch POINT-IN-SOLID classification (FEM load / fixture regions): classify every
    /// point of `points` (mm) against the region solid(s) `region` — `Inside`, `OnBoundary`
    /// (within `tolerance` mm of a region boundary), or `Outside` — returned in input order,
    /// one entry per point. Over a region of several solids `Inside` wins over `OnBoundary`
    /// over `Outside`. The OCCT backend reuses the `fillet_in` region classifier
    /// (`BRepClass3d_SolidClassifier`, a bbox prefilter per region solid); that one can miss an
    /// opening in a free-form face, so in a solid with such a face [`ray_hits`](Self::ray_hits)
    /// in several directions must agree. Deterministic.
    ///
    /// Errors (each prefixed `classify_points:`): `tolerance` not finite and `> 0`; a
    /// non-finite point; a region with no solid, or a solid without positive volume (open
    /// / inverted); a point the classifier cannot decide (a malformed region); a
    /// stale/unknown handle. The stub cannot classify (no geometry): it returns an `Err`
    /// that callers treat as INDETERMINATE. The default errors likewise.
    fn classify_points(
        &mut self,
        _region: Handle,
        _points: &[[f64; 3]],
        _tolerance: f64,
    ) -> GeometryResult<Vec<PointClass>> {
        Err(GeometryError::new(
            "this backend does not classify points (classify_points unimplemented)",
        ))
    }

    /// The FACES of solid `h` lying inside-or-on ONE solid of `region` by a SAMPLED test (FEM
    /// load / fixture face selection), in ascending [`RegionFace::index`] order. A face is
    /// selected iff every boundary edge passes the `fillet_in` edge containment rule (9 / 33
    /// samples IN/ON plus the midpoint of every piece between the edge's exact crossings
    /// with the region boundary, tolerance 1e-4 mm) AND a 9×9 grid of interior `(u, v)`
    /// samples on the face is IN/ON. The boundary test is exact at region-boundary
    /// crossings, the INTERIOR test is not: a region hole or notch that the face's interior
    /// passes over between grid samples (e.g. a 4 mm hole under a 100 mm face) is missed,
    /// so the face is still selected. Use whole-face regions here; facet-level selection
    /// (the FEM path) should classify facet centroids with
    /// [`classify_points`](Self::classify_points). Each selection carries the face's
    /// centroid + area so a mesher's surfaces can be matched GEOMETRICALLY (see
    /// [`RegionFace`]).
    ///
    /// An EMPTY selection is `Ok(vec![])`, NOT an error: the caller (the FEM layer) must
    /// reject an empty load / fixture region with its own E-code. Errors (prefixed
    /// `faces_in_region:`): a null / face-less shape, an unusable region (as
    /// [`classify_points`](Self::classify_points)), a stale/unknown handle, a selected face
    /// whose area is not known to a part in a million. The stub cannot select (no geometry) and
    /// returns an `Err` (INDETERMINATE); the default errors likewise.
    fn faces_in_region(&mut self, _h: Handle, _region: Handle) -> GeometryResult<Vec<RegionFace>> {
        Err(GeometryError::new(
            "this backend does not select faces by region (faces_in_region unimplemented)",
        ))
    }

    /// STRUCTURAL ANALYSIS (FEM, wave W4b): solve the static load `case` on
    /// `case.part` — fixtures and forces on the boundary facets selected by REGION
    /// SOLIDS, the print-aware two-zone material model, a base and a refined mesh with
    /// the one-sided convergence gate — and return the gated measurement, or why there
    /// is none. See [`fem`] for the data, the frames, the region rule (facet centroid
    /// inside-or-on the region solid) and the outcome lattice.
    ///
    /// * `Ok(FemOutcome::Measured)` — real, convergence-gated values (never below the
    ///   refined value: a mesh-limited value is reported as an upper bound).
    /// * `Ok(FemOutcome::Indeterminate)` — not measurable: no kernel, Gmsh
    ///   missing (with the install hint), NOT CONVERGED (with the location), timeout,
    ///   element cap, tool failure. INDETERMINATE (exit 3), never a number.
    /// * `Ok(FemOutcome::Invalid)` — the case is defective (empty region, no fixture,
    ///   no load, load absorbed by a fixture, unconstrained piece, a region that is not
    ///   a solid, out-of-range numbers): a source error, never a ~0 MPa false PASS.
    /// * `Err` — a backend failure (stale handle, kernel export): INDETERMINATE, like
    ///   every other measurement.
    ///
    /// External tools run only here, in the backend layer — never from the evaluator.
    /// Deterministic: the same case on the same geometry gives the same numbers.
    ///
    /// The default (a backend without FEM) validates the case data
    /// ([`FemCase::precheck`] → `Invalid`) and otherwise answers
    /// [`FemIndeterminate::NoKernel`] — never a panic, never a number.
    fn structural(&mut self, case: &FemCase) -> GeometryResult<FemOutcome> {
        if let Err(invalid) = case.precheck() {
            return Ok(FemOutcome::Invalid(invalid));
        }
        Ok(FemOutcome::Indeterminate(Box::new(
            FemIndeterminate::NoKernel {
                detail: "this backend does not run FEM; FEM needs the OCCT backend".to_string(),
            },
        )))
    }

    /// Compute the two mesh levels of a printed leaf's nominal bending strain.
    /// The caller checks convergence of this gauge and the deflection, and
    /// reports [`FemLeafRun::vtu`] (written from [`FemCase::vtu`]).
    fn structural_leaf(
        &mut self,
        _case: &FemCase,
        _gauge: FemLeafGauge,
    ) -> GeometryResult<FemLeafRun> {
        Err(GeometryError::new(
            "printed leaf FEM needs the OCCT backend",
        ))
    }

    /// Run an ASSEMBLY load case ([`FemAssemblyCase`]): the members meshed separately
    /// and joined by contact / tied interfaces and fasteners. The same outcome lattice as
    /// [`GeometryBackend::structural`]; a measured report carries
    /// [`FemReport::assembly`]. The default (no FEM): the case data checked, else
    /// [`FemIndeterminate::NoKernel`].
    fn structural_assembly(&mut self, case: &FemAssemblyCase) -> GeometryResult<FemOutcome> {
        if let Err(invalid) = case.precheck() {
            return Ok(FemOutcome::Invalid(invalid));
        }
        Ok(FemOutcome::Indeterminate(Box::new(
            FemIndeterminate::NoKernel {
                detail: "this backend does not run FEM; FEM needs the OCCT backend".to_string(),
            },
        )))
    }

    /// Mark the current END of the shape arena (P3 — bounded memory in long sampling
    /// loops: kinematic phase sweeps, joint proofs). Hand the mark to
    /// [`arena_truncate`](Self::arena_truncate) to release every shape created after it.
    /// One mark may be truncated to repeatedly (mark once before a loop, truncate at the end
    /// of every iteration). The default returns a dummy mark (its truncate is a no-op).
    fn arena_mark(&self) -> ArenaMark {
        ArenaMark { len: 0, epoch: 0 }
    }

    /// RELEASE every shape created after `mark` (their kernel memory is freed); shapes
    /// created before it are untouched. Afterwards every [`Handle`] to a released shape is
    /// STALE: any operation on it is an `Err` (`… stale …` / `… out of range …`), even once
    /// the arena has grown past the mark again — a stale handle can never silently name a
    /// newer shape (handles carry a generation). Deterministic: the same call sequence
    /// yields the same handles.
    ///
    /// Errors: a STALE mark — an earlier truncate already released part of the arena the
    /// mark names (e.g. an inner mark after its enclosing mark was truncated) — is an `Err`
    /// and releases nothing. The default is a no-op `Ok(())` (a backend that cannot release
    /// simply keeps every shape — correct, only unbounded).
    fn arena_truncate(&mut self, _mark: ArenaMark) -> GeometryResult<()> {
        Ok(())
    }

    /// The number of shapes the arena currently holds (live + not yet released), for
    /// tests and diagnostics; `None` when the backend does not track it (the default).
    fn arena_len(&self) -> Option<usize> {
        None
    }

    /// Where the faces of `h` come from, as the operation that built it recorded it (by
    /// face ordinal). The default knows nothing; [`origin`] turns the answers into
    /// [`face_origins`].
    fn face_history(&mut self, _h: Handle) -> origin::FaceHistory {
        origin::FaceHistory::Unknown
    }

    /// The number of faces of `h` (the faces its ordinals count).
    fn face_count(&mut self, h: Handle) -> GeometryResult<usize> {
        Ok(self.survey(h)?.faces)
    }

    /// The backend's record of the construction nodes its shapes are the results of
    /// ([`origin::OriginStore`]). `None` (the default): the backend records no face history,
    /// and every origin is approximate. A backend that returns `Some` keeps the store in step
    /// with its arena, its memo slots and its cache entries.
    fn origin_store(&mut self) -> Option<&mut origin::OriginStore> {
        None
    }

    /// P2 — the backend's geometry MEMO ([`memo`]: the structural intern table, the
    /// kept-shape index and its counters), consulted by the lowering to reuse identical
    /// unplaced geometry instead of rebuilding it. `None` (the default) means the backend
    /// does not memoize and the lowering builds every shape. A backend that returns
    /// `Some` must also implement [`memo_keep`](Self::memo_keep) and
    /// [`memo_instance`](Self::memo_instance).
    fn geom_memo(&mut self) -> Option<&mut GeomMemo> {
        None
    }

    /// P4 — whether this backend keeps a PERSISTENT geometry cache (on disk, across
    /// processes) that the lowering should consult. When `true`, the lowering computes a
    /// content digest of every cacheable shape ([`memo::GeomDigest`]), asks
    /// [`geom_cache_load`](Self::geom_cache_load) BEFORE building one (a hit skips its
    /// whole subtree), and hands every expensive shape it did build to
    /// [`geom_cache_store`](Self::geom_cache_store). The default has none.
    fn geom_cache_enabled(&self) -> bool {
        false
    }

    /// P4 — the shortest build the geometry cache stores (default 40 ms: cheaper shapes are
    /// simply rebuilt). A test sets it to zero so every cacheable shape is stored and read
    /// back.
    fn geom_cache_min_build(&self) -> std::time::Duration {
        GEOM_CACHE_MIN_BUILD
    }

    /// P4 — the shape cached under `key`, read back as a fresh handle, or `None` (a miss,
    /// a corrupt or foreign entry, a cache that cannot be read: the shape is built). Never
    /// an error — the cache only ever saves work. The origins stored with the shape are given
    /// to [`origin_store`](Self::origin_store) for the new handle.
    fn geom_cache_load(&mut self, _key: &memo::GeomDigest) -> Option<Handle> {
        None
    }

    /// P4 — whether an entry is stored under `key`. (Whether it reads back shows in
    /// [`geom_cache_load`](Self::geom_cache_load).)
    fn geom_cache_contains(&self, _key: &memo::GeomDigest) -> bool {
        false
    }

    /// P4 — store shape `h` (just built, before any consumer saw it) under `key`, with the
    /// origins of its faces ([`origin::OriginStore::current`]). Best effort: a failed store is
    /// ignored.
    fn geom_cache_store(&mut self, _key: &memo::GeomDigest, _h: Handle) {}

    /// The direct children of compound `h`, in order, each as a fresh handle — how a union
    /// read back from the geometry cache hands out its members' placements (the compound a
    /// union lowers to holds its placed members in input order). The default errors (the
    /// union is then built instead).
    fn compound_children(&mut self, _h: Handle) -> GeometryResult<Vec<Handle>> {
        Err(GeometryError::new(
            "this backend does not list compound children (compound_children unimplemented)",
        ))
    }

    /// P2 — KEEP a pristine deep copy of shape `h` OUTSIDE the truncatable shape arena
    /// and return its slot. The copy shares no kernel topology with `h`, and no
    /// [`arena_truncate`](Self::arena_truncate) ever releases it, so a memo slot can never
    /// go stale. The origins of its faces are kept with it, for the instances. The default
    /// refuses (the lowering then simply builds every instance).
    fn memo_keep(&mut self, _h: Handle) -> GeometryResult<MemoSlot> {
        Err(GeometryError::new(
            "this backend has no geometry memo storage (memo_keep unimplemented)",
        ))
    }

    /// P2 — a FRESH arena handle holding a private deep copy of the kept shape `slot`
    /// (from [`memo_keep`](Self::memo_keep)). Each call copies again, so two instances
    /// never share kernel topology — exactly like two independent builds. The default
    /// refuses.
    fn memo_instance(&mut self, _slot: MemoSlot) -> GeometryResult<Handle> {
        Err(GeometryError::new(
            "this backend has no geometry memo storage (memo_instance unimplemented)",
        ))
    }

    /// PARALLEL LOWERING ([`parallel`]): a factory of fresh, empty backends configured like
    /// this one (geometry memo, persistent cache), each made ON the worker thread that uses
    /// it, which lowers independent sub-trees of a design concurrently; their shapes then
    /// move into this backend ([`arena_export`](Self::arena_export) /
    /// [`arena_import`](Self::arena_import)). `None` (the default): every lowering is serial.
    fn lowering_fork(&self) -> Option<LoweringFork<Self>>
    where
        Self: Sized,
    {
        None
    }

    /// PARALLEL LOWERING: MOVE every shape created after `mark` out of this backend's arena,
    /// in arena order, together with the handles they had here (every one of them is stale
    /// here afterwards: the arena is truncated to `mark`). The default refuses.
    fn arena_export(&mut self, _mark: ArenaMark) -> GeometryResult<(ArenaBundle, Vec<Handle>)> {
        Err(GeometryError::new(
            "this backend cannot move shapes to another (arena_export unimplemented)",
        ))
    }

    /// PARALLEL LOWERING: push every shape of `bundle` (from another backend of the same
    /// kind's [`arena_export`](Self::arena_export)) into this arena, in order; their new
    /// handles. The default refuses.
    fn arena_import(&mut self, _bundle: ArenaBundle) -> GeometryResult<Vec<Handle>> {
        Err(GeometryError::new(
            "this backend cannot adopt shapes from another (arena_import unimplemented)",
        ))
    }

    /// Export shape `h` to a STEP file at `path` (an ISO-10303-21 part file).
    fn write_step(&mut self, h: Handle, path: &std::path::Path) -> GeometryResult<()>;

    /// Export an ASSEMBLY to ONE STEP file: a top assembly product named `top_name`
    /// with one component per item — each a separate solid at its assembled pose, a
    /// NAMED product carrying its colour. The OCCT backend writes it through XCAF
    /// (`STEPCAFControl_Writer`) with the FILE_NAME header pinned, so the same items
    /// write byte-identical files.
    ///
    /// The default errors so a backend without an assembly writer need not provide it
    /// (the dependency-free stub cannot write STEP at all).
    fn write_step_assembly(
        &mut self,
        _items: &[AssemblyStepItem],
        _top_name: &str,
        _path: &std::path::Path,
    ) -> GeometryResult<()> {
        Err(GeometryError::new(
            "this backend cannot write an assembled STEP (write_step_assembly unimplemented)",
        ))
    }

    /// Export a UNION deliverable `h` to ONE STEP whose product tree mirrors `tree`
    /// ([`crate::step_names::named_tree`]): each nested union a named sub-assembly, each
    /// other member a named component, rigid copies one product placed several times,
    /// one colour per distinct product. The default writes the plain [`Self::write_step`].
    fn write_step_named(
        &mut self,
        h: Handle,
        _tree: &crate::step_names::NamedNode,
        path: &std::path::Path,
    ) -> GeometryResult<()> {
        self.write_step(h, path)
    }

    /// `interference(x)`: every pair of distinct SOLIDS of `h` that share volume (a
    /// touching contact is none), each with the common's volume and centre and the two
    /// solids' compound paths (child indices from `h`, which
    /// [`crate::step_names::NamedNode::path_name`] turns into member names), in pair order.
    /// The default errors (the obligation is then INDETERMINATE, never a pass).
    fn interference_within(&mut self, _h: Handle) -> GeometryResult<Vec<SolidOverlap>> {
        Err(GeometryError::new(
            "this backend does not measure interference within a shape (interference_within \
             unimplemented)",
        ))
    }

    /// Every pair of closed bodies in `h` that share volume, which [`Self::volume`] of `h`
    /// therefore counts more than once: as [`Self::interference_within`], but however little
    /// they share, and with the pairs that could not be measured ([`SolidOverlap::unknown`]). An
    /// error where that volume is no sum over bodies (a mesh whose surface faces inwards and is no
    /// cavity). The default errors: a backend that cannot tell must not pass for one whose solids
    /// are apart.
    fn volume_overlaps(&mut self, _h: Handle) -> GeometryResult<Vec<SolidOverlap>> {
        Err(GeometryError::new(
            "this backend does not measure what the solids of a shape share (volume_overlaps \
             unimplemented)",
        ))
    }

    /// Export shape `h` to an STL file at `path`, meshing with the given linear
    /// deflection (mm) — smaller is finer. Returns the number of triangles
    /// written when the backend can cheaply report it, else `0`.
    fn write_stl(
        &mut self,
        h: Handle,
        path: &std::path::Path,
        linear_deflection: f64,
    ) -> GeometryResult<usize>;
}

// ---------------------------------------------------------------------------
// The dependency-free stub backend
// ---------------------------------------------------------------------------

/// One node in the [`StubBackend`]'s recorded construction tree. Mirrors the
/// backend API so tests can assert exactly which calls lowering made, in order.
#[derive(Clone, Debug, PartialEq)]
pub enum StubNode {
    /// `cylinder(diameter, height)`.
    Cylinder {
        diameter: f64,
        height: f64,
    },
    /// `cone(base_diameter, top_diameter, height)` — an analytic frustum.
    Cone {
        base_diameter: f64,
        top_diameter: f64,
        height: f64,
    },
    /// `box3(dx, dy, dz)`.
    Box {
        dx: f64,
        dy: f64,
        dz: f64,
    },
    /// `revolve(width, height, angle)` — a rectangular section revolved about `+Z`.
    Revolve {
        width: f64,
        height: f64,
        angle: f64,
    },
    /// One rectangular subdomain of a surface.
    TrimSurface {
        face: Handle,
        bounds: [f64; 4],
    },
    /// A tensor-product patch with the given pole counts.
    SurfacePatch {
        rows: usize,
        cols: usize,
    },
    /// `sphere(diameter)` — a sphere centred on the origin.
    Sphere {
        diameter: f64,
    },
    /// `revolve_profile(profile, axis, angle)` — a profile face revolved about an
    /// in-plane axis (re-seated onto `+Z`).
    RevolveProfile {
        profile: Handle,
        axis: ProfileAxis,
        angle: f64,
    },
    /// `sweep_point_path(profile, path)` — a profile face swept along a point-path spine
    /// (the stub records the point count and closure, not the geometry).
    PointPathSweep {
        inner: Handle,
        path_points: usize,
        closed: bool,
    },
    /// `sweep_segment_path(profile, path)`: the request, as asked.
    SegmentPathSweep {
        inner: Handle,
        path: SegmentSweepSpec,
    },
    /// One profile at each authored point, on its tangent/up frame.
    SweepSections {
        faces: Vec<Handle>,
        closed: bool,
    },
    /// `cut(a, b)`.
    Cut {
        a: Handle,
        b: Handle,
    },
    /// `fuse(a, b)`.
    Fuse {
        a: Handle,
        b: Handle,
    },
    /// `intersect(a, b)`.
    Intersect {
        a: Handle,
        b: Handle,
    },
    /// `mirror(h, nx, ny, nz)` — reflection across the plane with normal `n`.
    Mirror {
        inner: Handle,
        nx: f64,
        ny: f64,
        nz: f64,
    },
    /// `translate(h, dx, dy, dz)`.
    Translate {
        inner: Handle,
        dx: f64,
        dy: f64,
        dz: f64,
    },
    /// `rotate_z(h, angle)`.
    RotateZ {
        inner: Handle,
        angle: f64,
    },
    /// `rotate(h, ax, ay, az, angle)` — rotation about the arbitrary axis direction
    /// `(ax, ay, az)` through the origin.
    Rotate {
        inner: Handle,
        ax: f64,
        ay: f64,
        az: f64,
        angle: f64,
    },
    /// `fillet(h, radius)` — all edges of `inner` rounded at `radius`.
    Fillet {
        inner: Handle,
        radius: f64,
    },
    /// `chamfer(h, distance)` — all edges of `inner` bevelled at `distance`.
    Chamfer {
        inner: Handle,
        distance: f64,
    },
    /// `profile(polygon)` — a planar face from a closed 2D polygon (the stub records
    /// the vertex count, not the geometry).
    Profile {
        points: usize,
    },
    /// `offset_profile(face, distance)` — the profile face offset in its plane.
    OffsetProfile {
        inner: Handle,
        distance: f64,
    },
    /// `fillet_profile(face, radius, corners)` — the profile face's corners rounded
    /// (the stub records the explicit corner count; `0` = every non-tangent vertex at
    /// the uniform `radius`).
    FilletProfile {
        inner: Handle,
        radius: f64,
        corners: usize,
    },
    /// `extrude(profile, height)` — the profile face prismed `height` along `+Z`.
    Extrude {
        profile: Handle,
        height: f64,
    },
    /// `prism_solid(h, dx, dy, dz)` — the SOLID `inner` swept along the vector
    /// `(dx, dy, dz)` (the swept-channel cutter).
    PrismSolid {
        inner: Handle,
        dx: f64,
        dy: f64,
        dz: f64,
    },
    /// `swept_outline(h, dx, dy, dz, length, clearance)` — the EXACT swept SILHOUETTE
    /// of `inner` along the direction `(dx, dy, dz)`, grown by `clearance` and extruded
    /// by `length` (the insertion-channel cutter; round for a cylinder, exact for a
    /// spool — not a bounding box).
    SweptOutline {
        inner: Handle,
        dx: f64,
        dy: f64,
        dz: f64,
        length: f64,
        clearance: f64,
    },
    /// `swept_volume(h, direction, travel, clearance)` — the volume `inner` passes through.
    SweptVolume {
        inner: Handle,
        direction: [f64; 3],
        travel: f64,
        clearance: f64,
    },
    /// `offset_shape(h, dist)` — the solid `inner` grown OUTWARD by a uniform 3D skin
    /// offset of `dist` (the fit clearance).
    OffsetSolid {
        inner: Handle,
        dist: f64,
    },
    /// `shell(h, open_faces, thickness)` — `inner` hollowed to `thickness`, with
    /// `open_faces` faces removed (the stub records the RESOLVED open-face-key count
    /// the §3 rule selected, not the geometry).
    Shell {
        inner: Handle,
        open_faces: usize,
        thickness: f64,
    },
    /// `fillet_edges(h, edges, radius)` — ONLY the named edges of `inner` rounded at
    /// `radius` (the stub records the RESOLVED edge-key count the §3 rule selected,
    /// not the geometry).
    FilletEdges {
        inner: Handle,
        edges: usize,
        radius: f64,
    },
    /// `chamfer_edges(h, edges, distance)` — ONLY the named edges of `inner` bevelled
    /// at `distance` (the stub records the RESOLVED edge-key count, not the geometry).
    ChamferEdges {
        inner: Handle,
        edges: usize,
        distance: f64,
    },
    /// `fillet_in(h, region, radius)` — the edges of `inner` inside `region` rounded at
    /// `radius` (the stub has no geometry, so it records the call, not a selection).
    FilletIn {
        inner: Handle,
        region: Handle,
        radius: f64,
    },
    /// `chamfer_in(h, region, distance)` — the edges of `inner` inside `region` bevelled
    /// at `distance` (recorded, not selected).
    ChamferIn {
        inner: Handle,
        region: Handle,
        distance: f64,
    },
    /// `sweep(profile, path)` — the profile face `inner` swept along a path (the stub
    /// records the path polyline's point count, not the geometry).
    Sweep {
        inner: Handle,
        path_points: usize,
    },
    /// `loft(sections)` — the ordered profile-face sections blended (the stub records
    /// the section count, not the geometry).
    Loft {
        sections: Vec<Handle>,
    },
    Stitch {
        faces: Vec<Handle>,
    },
    Thicken {
        face: Handle,
        distance: f64,
    },
    /// `compound(parts)`.
    Compound {
        parts: Vec<Handle>,
    },
    /// `gear_prism(profile, height, twist)` — an extruded gear (the stub records
    /// the point count + height + twist, not the geometry).
    GearPrism {
        points: usize,
        height: f64,
        twist: f64,
    },
    /// `import_step(path)` / `import_stl(path)` (Pillar 5) — a foreign B-rep brought
    /// in from `path`. The dependency-free stub does NO file read; it records the
    /// path + the deterministic placeholder content hash it synthesized (so
    /// `datum-core` builds/tests with NO OCCT, and the determinism of the recorded
    /// hash is exercised without a kernel). The real OCCT backend reads the file.
    Imported {
        path: String,
        hash: String,
    },
    /// `memo_instance(slot)` (P2) — a private copy of the shape kept in memo `slot`
    /// (recorded only when a test opts the stub into the geometry memo,
    /// [`StubBackend::with_geom_memo`]).
    MemoInstance {
        slot: usize,
    },
}

/// A dependency-free [`GeometryBackend`] that records the construction graph
/// instead of building real geometry. It is the M0 stub promoted to the M1 trait:
/// `datum-core` builds and tests with NO OCCT.
///
/// Every operation simply pushes a [`StubNode`] and returns its arena index as a
/// [`Handle`], so unit tests can replay the exact backend call sequence lowering
/// produced. The exporters write a tiny, valid placeholder file so the `-o` path
/// still yields *a* file, but the stub cannot produce real geometry.
#[derive(Debug, Default)]
pub struct StubBackend {
    /// The recorded construction nodes, indexed by a handle's SLOT. Insertion-ordered
    /// (deterministic), never a `HashMap`.
    nodes: Vec<StubNode>,
    /// Per-slot generation: the arena epoch current when the slot was filled.
    gens: Vec<u32>,
    /// Advances once per (non-empty) [`GeometryBackend::arena_truncate`].
    epoch: u32,
    /// The P2 geometry memo — OFF unless a test opts in ([`StubBackend::with_geom_memo`]),
    /// so the recorded call sequence stays the historical one by default.
    memo: GeomMemo,
    /// The kept memo nodes ([`GeometryBackend::memo_keep`]), OUTSIDE the truncatable
    /// node arena — an arena truncate never touches them.
    memo_store: Vec<StubNode>,
    /// What [`GeometryBackend::volume`] answers for every shape, if a test says so
    /// ([`StubBackend::with_volume`]).
    volume: Option<f64>,
}

/// The stub's handle encoding — the same scheme as the OCCT shim: a handle is
/// `(generation << STUB_SLOT_BITS) | slot`. Before the first arena truncate every
/// generation is 0, so a handle IS the node index (the historical numbering).
const STUB_SLOT_BITS: u32 = usize::BITS / 2;

impl StubBackend {
    /// A fresh, empty stub backend.
    pub fn new() -> Self {
        StubBackend::default()
    }

    /// A fresh stub backend with the P2 geometry memo switched ON (it is off by
    /// default): a repeated structure is then recorded as a [`StubNode::MemoInstance`]
    /// of the node kept at its first build. For the memo's own tests.
    pub fn with_geom_memo() -> Self {
        StubBackend {
            memo: GeomMemo::new(true),
            ..StubBackend::default()
        }
    }

    /// A fresh stub backend that says every shape has `volume` mm³. For the tests of what checks
    /// one.
    pub fn with_volume(volume: f64) -> Self {
        StubBackend {
            volume: Some(volume),
            ..StubBackend::default()
        }
    }

    /// The kept memo nodes, by [`MemoSlot`] index. For tests/inspection.
    pub fn memo_nodes(&self) -> &[StubNode] {
        &self.memo_store
    }

    /// The recorded construction nodes, in creation order (only the live ones after an
    /// arena truncate). For tests/inspection.
    pub fn nodes(&self) -> &[StubNode] {
        &self.nodes
    }

    /// The node a handle refers to, if it is in range and not stale.
    pub fn node(&self, h: Handle) -> Option<&StubNode> {
        self.slot(h).map(|i| &self.nodes[i])
    }

    /// The node slot a handle names, or `None` when it is out of range or STALE (its node
    /// was released by an arena truncate).
    fn slot(&self, h: Handle) -> Option<usize> {
        let slot = h.0 & ((1usize << STUB_SLOT_BITS) - 1);
        let gen = h.0 >> STUB_SLOT_BITS;
        (slot < self.nodes.len() && self.gens[slot] as usize == gen).then_some(slot)
    }

    /// Push a node and return its handle.
    fn push(&mut self, node: StubNode) -> Handle {
        let slot = self.nodes.len();
        debug_assert!(
            slot < (1usize << STUB_SLOT_BITS),
            "stub arena slot overflow"
        );
        self.nodes.push(node);
        self.gens.push(self.epoch);
        Handle(((self.epoch as usize) << STUB_SLOT_BITS) | slot)
    }

    /// Validate that a handle is in range (and not stale), or return a backend error
    /// (never a panic / out-of-bounds).
    fn require(&self, h: Handle) -> GeometryResult<()> {
        if self.slot(h).is_some() {
            Ok(())
        } else if (h.0 & ((1usize << STUB_SLOT_BITS) - 1)) < self.nodes.len() {
            Err(GeometryError::new(format!(
                "stub backend: handle {} is stale (released by an arena truncate)",
                h.0
            )))
        } else {
            Err(GeometryError::new(format!(
                "stub backend: handle {} is out of range",
                h.0
            )))
        }
    }

    /// Record an imported foreign B-rep (Pillar 5) WITHOUT reading the file — the
    /// dependency-free stub does no I/O. It synthesizes a DETERMINISTIC content hash
    /// from the asset PATH (so the same source always records the same hash, exercising
    /// the determinism contract kernel-free), and pushes a placeholder node. The real
    /// OCCT backend reads the bytes and hashes those; here the path is a stable,
    /// reproducible stand-in.
    fn import_stub(&mut self, path: &std::path::Path) -> (Handle, String) {
        let path_str = path.to_string_lossy().into_owned();
        let hash = fnv1a_hex(path_str.as_bytes());
        let h = self.push(StubNode::Imported {
            path: path_str,
            hash: hash.clone(),
        });
        (h, hash)
    }
}

impl GeometryBackend for StubBackend {
    fn cylinder(&mut self, diameter: f64, height: f64) -> GeometryResult<Handle> {
        Ok(self.push(StubNode::Cylinder { diameter, height }))
    }

    fn cone(
        &mut self,
        base_diameter: f64,
        top_diameter: f64,
        height: f64,
    ) -> GeometryResult<Handle> {
        Ok(self.push(StubNode::Cone {
            base_diameter,
            top_diameter,
            height,
        }))
    }

    fn box3(&mut self, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
        Ok(self.push(StubNode::Box { dx, dy, dz }))
    }

    fn revolve(&mut self, width: f64, height: f64, angle: f64) -> GeometryResult<Handle> {
        Ok(self.push(StubNode::Revolve {
            width,
            height,
            angle,
        }))
    }

    fn sphere(&mut self, diameter: f64) -> GeometryResult<Handle> {
        // Mirror the kernel floor so a direct caller cannot record a degenerate sphere.
        if !diameter.is_finite() || diameter <= 0.0 {
            return Err(GeometryError::new(
                "stub backend: sphere: the diameter must be positive and finite",
            ));
        }
        Ok(self.push(StubNode::Sphere { diameter }))
    }

    fn revolve_profile(
        &mut self,
        profile: Handle,
        axis: ProfileAxis,
        angle: f64,
    ) -> GeometryResult<Handle> {
        self.require(profile)?;
        // The geometry-free rules are shared with the kernel; the axis-crossing check
        // needs real geometry, so the stub cannot make it (it records the call).
        validate_revolve_profile(axis, angle)
            .map_err(|d| GeometryError::new(format!("stub backend: revolve_profile: {d}")))?;
        Ok(self.push(StubNode::RevolveProfile {
            profile,
            axis,
            angle,
        }))
    }

    fn gear_prism(
        &mut self,
        profile: &[(f64, f64)],
        height: f64,
        twist: f64,
    ) -> GeometryResult<Handle> {
        if profile.len() < 3 {
            return Err(GeometryError::new(
                "stub backend: gear_prism() needs at least 3 profile points",
            ));
        }
        Ok(self.push(StubNode::GearPrism {
            points: profile.len(),
            height,
            twist,
        }))
    }

    fn cut(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
        self.require(a)?;
        self.require(b)?;
        Ok(self.push(StubNode::Cut { a, b }))
    }

    fn fuse(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
        self.require(a)?;
        self.require(b)?;
        Ok(self.push(StubNode::Fuse { a, b }))
    }

    fn intersect(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
        self.require(a)?;
        self.require(b)?;
        Ok(self.push(StubNode::Intersect { a, b }))
    }

    fn mirror(&mut self, h: Handle, nx: f64, ny: f64, nz: f64) -> GeometryResult<Handle> {
        self.require(h)?;
        Ok(self.push(StubNode::Mirror {
            inner: h,
            nx,
            ny,
            nz,
        }))
    }

    fn translate(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
        self.require(h)?;
        Ok(self.push(StubNode::Translate {
            inner: h,
            dx,
            dy,
            dz,
        }))
    }

    fn rotate_z(&mut self, h: Handle, angle: f64) -> GeometryResult<Handle> {
        self.require(h)?;
        Ok(self.push(StubNode::RotateZ { inner: h, angle }))
    }

    fn rotate(
        &mut self,
        h: Handle,
        ax: f64,
        ay: f64,
        az: f64,
        angle: f64,
    ) -> GeometryResult<Handle> {
        self.require(h)?;
        Ok(self.push(StubNode::Rotate {
            inner: h,
            ax,
            ay,
            az,
            angle,
        }))
    }

    fn fillet(&mut self, h: Handle, radius: f64) -> GeometryResult<Handle> {
        self.require(h)?;
        Ok(self.push(StubNode::Fillet { inner: h, radius }))
    }

    fn chamfer(&mut self, h: Handle, distance: f64) -> GeometryResult<Handle> {
        self.require(h)?;
        Ok(self.push(StubNode::Chamfer { inner: h, distance }))
    }

    fn trim_surface(&mut self, face: Handle, bounds: [f64; 4]) -> GeometryResult<Handle> {
        self.require(face)?;
        if !valid_trim(bounds) {
            return Err(GeometryError::new("invalid UV domain"));
        }
        Ok(self.push(StubNode::TrimSurface { face, bounds }))
    }

    fn surface_patch(&mut self, cols: usize, points: &[[f64; 3]]) -> GeometryResult<Handle> {
        if !(2..=MAX_PATCH_SIDE).contains(&cols)
            || !points.len().is_multiple_of(cols)
            || !(2..=MAX_PATCH_SIDE).contains(&(points.len() / cols))
        {
            return Err(GeometryError::new("invalid patch control net"));
        }
        Ok(self.push(StubNode::SurfacePatch {
            rows: points.len() / cols,
            cols,
        }))
    }

    fn profile(&mut self, polygon: &[(f64, f64)]) -> GeometryResult<Handle> {
        // A closed planar polygon needs at least 3 distinct vertices. The lowerer
        // already enforces this (E0439), but the backend mirrors the kernel's own
        // floor so a direct caller cannot build a degenerate face.
        if polygon.len() < 3 {
            return Err(GeometryError::new(
                "stub backend: profile() needs at least 3 polygon points",
            ));
        }
        Ok(self.push(StubNode::Profile {
            points: polygon.len(),
        }))
    }

    fn profile_area(&mut self, area: &crate::text::Area) -> GeometryResult<Handle> {
        Ok(self.push(StubNode::Profile {
            points: area.loops().map(|l| l.vertices.len()).sum(),
        }))
    }

    fn offset_profile(&mut self, face: Handle, distance: f64) -> GeometryResult<Handle> {
        self.require(face)?;
        Ok(self.push(StubNode::OffsetProfile {
            inner: face,
            distance,
        }))
    }

    fn fillet_profile(
        &mut self,
        face: Handle,
        radius: f64,
        corners: &[(f64, f64, f64)],
    ) -> GeometryResult<Handle> {
        self.require(face)?;
        Ok(self.push(StubNode::FilletProfile {
            inner: face,
            radius,
            corners: corners.len(),
        }))
    }

    fn extrude(&mut self, h: Handle, height: f64) -> GeometryResult<Handle> {
        self.require(h)?;
        Ok(self.push(StubNode::Extrude { profile: h, height }))
    }

    fn prism_solid(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
        self.require(h)?;
        Ok(self.push(StubNode::PrismSolid {
            inner: h,
            dx,
            dy,
            dz,
        }))
    }

    fn swept_outline(
        &mut self,
        h: Handle,
        dx: f64,
        dy: f64,
        dz: f64,
        length: f64,
        clearance: f64,
    ) -> GeometryResult<Handle> {
        self.require(h)?;
        // Mirror the kernel boundary guards so a direct caller cannot record a
        // degenerate silhouette sweep (the stub has no geometry to project, but it
        // records the call the lowerer made, in order).
        let dlen = (dx * dx + dy * dy + dz * dz).sqrt();
        if !dlen.is_finite() || dlen < 1e-9 {
            return Err(GeometryError::new(
                "stub backend: swept_outline() direction must be finite and non-zero",
            ));
        }
        if !length.is_finite() || length <= 0.0 {
            return Err(GeometryError::new(
                "stub backend: swept_outline() length must be positive and finite",
            ));
        }
        if !clearance.is_finite() || clearance < 0.0 {
            return Err(GeometryError::new(
                "stub backend: swept_outline() clearance must be non-negative and finite",
            ));
        }
        Ok(self.push(StubNode::SweptOutline {
            inner: h,
            dx,
            dy,
            dz,
            length,
            clearance,
        }))
    }

    fn swept_volume(
        &mut self,
        h: Handle,
        direction: [f64; 3],
        travel: f64,
        clearance: f64,
    ) -> GeometryResult<Handle> {
        self.require(h)?;
        Ok(self.push(StubNode::SweptVolume {
            inner: h,
            direction,
            travel,
            clearance,
        }))
    }

    fn offset_shape(&mut self, h: Handle, dist: f64) -> GeometryResult<Handle> {
        self.require(h)?;
        Ok(self.push(StubNode::OffsetSolid { inner: h, dist }))
    }

    fn shell(
        &mut self,
        h: Handle,
        open_faces: &[FaceKey],
        thickness: f64,
    ) -> GeometryResult<Handle> {
        self.require(h)?;
        // The lowerer already rejected a zero-resolved open set (E0438) and a
        // degenerate thickness (E0437); the stub mirrors the kernel floor so a direct
        // caller cannot record a degenerate shell. It records the RESOLVED key count
        // (what the §3 rule selected), not the geometry.
        if open_faces.is_empty() {
            return Err(GeometryError::new(
                "stub backend: shell() needs at least one open face",
            ));
        }
        if !thickness.is_finite() || thickness <= 0.0 {
            return Err(GeometryError::new(
                "stub backend: shell() thickness must be positive and finite",
            ));
        }
        Ok(self.push(StubNode::Shell {
            inner: h,
            open_faces: open_faces.len(),
            thickness,
        }))
    }

    fn fillet_edges(
        &mut self,
        h: Handle,
        edges: &[EdgeKey],
        radius: f64,
    ) -> GeometryResult<Handle> {
        self.require(h)?;
        // The lowerer already rejected a zero-resolved edge set (E0434) and a
        // degenerate radius (E0435); the stub mirrors the kernel floor so a direct
        // caller cannot record a degenerate selective fillet. It records the RESOLVED
        // key count (what the §3 rule selected), not the geometry.
        if edges.is_empty() {
            return Err(GeometryError::new(
                "stub backend: fillet_edges() needs at least one edge",
            ));
        }
        if !radius.is_finite() || radius <= 0.0 {
            return Err(GeometryError::new(
                "stub backend: fillet_edges() radius must be positive and finite",
            ));
        }
        Ok(self.push(StubNode::FilletEdges {
            inner: h,
            edges: edges.len(),
            radius,
        }))
    }

    fn chamfer_edges(
        &mut self,
        h: Handle,
        edges: &[EdgeKey],
        distance: f64,
    ) -> GeometryResult<Handle> {
        self.require(h)?;
        if edges.is_empty() {
            return Err(GeometryError::new(
                "stub backend: chamfer_edges() needs at least one edge",
            ));
        }
        if !distance.is_finite() || distance <= 0.0 {
            return Err(GeometryError::new(
                "stub backend: chamfer_edges() distance must be positive and finite",
            ));
        }
        Ok(self.push(StubNode::ChamferEdges {
            inner: h,
            edges: edges.len(),
            distance,
        }))
    }

    fn fillet_in(&mut self, h: Handle, region: Handle, radius: f64) -> GeometryResult<Handle> {
        self.require(h)?;
        self.require(region)?;
        // The lowerer already rejected a degenerate radius (E0429); the stub mirrors the
        // kernel floor so a direct caller cannot record a degenerate round. With no
        // geometry it cannot SELECT edges, so it records the call (the E0483 empty-
        // selection guard is a real-kernel check).
        if !radius.is_finite() || radius <= 0.0 {
            return Err(GeometryError::new(
                "stub backend: fillet_in() radius must be positive and finite",
            ));
        }
        Ok(self.push(StubNode::FilletIn {
            inner: h,
            region,
            radius,
        }))
    }

    fn chamfer_in(&mut self, h: Handle, region: Handle, distance: f64) -> GeometryResult<Handle> {
        self.require(h)?;
        self.require(region)?;
        if !distance.is_finite() || distance <= 0.0 {
            return Err(GeometryError::new(
                "stub backend: chamfer_in() distance must be positive and finite",
            ));
        }
        Ok(self.push(StubNode::ChamferIn {
            inner: h,
            region,
            distance,
        }))
    }

    fn sweep(&mut self, h: Handle, path: &PathSpec) -> GeometryResult<Handle> {
        self.require(h)?;
        // The lowerer already rejected a degenerate path (E0440); the stub mirrors the
        // kernel floor so a direct caller cannot record a degenerate sweep. A path
        // needs at least two points (a segment to sweep along). It records the path's
        // point count, not the geometry.
        if path.points.len() < 2 {
            return Err(GeometryError::new(
                "stub backend: sweep() path needs at least two points",
            ));
        }
        for (x, y, z) in &path.points {
            if !x.is_finite() || !y.is_finite() || !z.is_finite() {
                return Err(GeometryError::new(
                    "stub backend: sweep() path has a non-finite point",
                ));
            }
        }
        Ok(self.push(StubNode::Sweep {
            inner: h,
            path_points: path.points.len(),
        }))
    }

    fn sweep_point_path(
        &mut self,
        profile: Handle,
        path: &PointPathSpec,
    ) -> GeometryResult<Handle> {
        self.require(profile)?;
        // The geometry-free rules are shared with the kernel; the geometric ones (`up`
        // along the path, a fold, a self-intersection) need a real spine, so the stub
        // records the call.
        validate_point_path(path)
            .map_err(|d| GeometryError::new(format!("stub backend: sweep_point_path: {d}")))?;
        Ok(self.push(StubNode::PointPathSweep {
            inner: profile,
            path_points: path.points.len(),
            closed: path.closed,
        }))
    }

    fn sweep_point_path_range(
        &mut self,
        profile: Handle,
        path: &PointPathSpec,
        u_from: f64,
        u_to: f64,
    ) -> GeometryResult<Handle> {
        self.require(profile)?;
        validate_point_path(path).map_err(|d| {
            GeometryError::new(format!("stub backend: sweep_point_path_range: {d}"))
        })?;
        if !(u_from.is_finite() && u_to.is_finite() && u_to > u_from) {
            return Err(GeometryError::new(
                "stub backend: sweep_point_path_range: an empty or non-finite range",
            ));
        }
        // A stretch is an open tube whatever the base.
        Ok(self.push(StubNode::PointPathSweep {
            inner: profile,
            path_points: path.points.len(),
            closed: false,
        }))
    }

    fn sweep_segment_path(
        &mut self,
        profile: Handle,
        path: &SegmentSweepSpec,
    ) -> GeometryResult<Handle> {
        self.require(profile)?;
        if let Some(why) = path.defect() {
            return Err(GeometryError::new(format!(
                "stub backend: sweep_segment_path: {why}"
            )));
        }
        Ok(self.push(StubNode::SegmentPathSweep {
            inner: profile,
            path: path.clone(),
        }))
    }

    fn stitch(&mut self, faces: &[Handle]) -> GeometryResult<Handle> {
        for &face in faces {
            self.require(face)?;
        }
        Ok(self.push(StubNode::Stitch {
            faces: faces.to_vec(),
        }))
    }

    fn thicken(&mut self, face: Handle, distance: f64) -> GeometryResult<Handle> {
        self.require(face)?;
        Ok(self.push(StubNode::Thicken { face, distance }))
    }

    fn analytic_sweep_sections(
        &mut self,
        faces: &[Handle],
        path: &PathSpecKind,
    ) -> GeometryResult<Handle> {
        for h in faces {
            self.require(*h)?;
        }
        let closed = matches!(path, PathSpecKind::Arc { angle, .. } if (*angle - std::f64::consts::TAU).abs() < 1e-12);
        Ok(self.push(StubNode::SweepSections {
            faces: faces.to_vec(),
            closed,
        }))
    }

    fn sweep_sections(&mut self, faces: &[Handle], path: &PointPathSpec) -> GeometryResult<Handle> {
        validate_point_path(path).map_err(|d| GeometryError::new(d.to_string()))?;
        if faces.len() != path.points.len() || faces.len() > MAX_PROFILE_SECTIONS {
            return Err(GeometryError::new("invalid varying sweep station count"));
        }
        for h in faces {
            self.require(*h)?;
        }
        Ok(self.push(StubNode::SweepSections {
            faces: faces.to_vec(),
            closed: path.closed,
        }))
    }

    fn loft(&mut self, sections: &[Handle]) -> GeometryResult<Handle> {
        // The lowerer already rejected a <2-section loft (E0442); the stub mirrors the
        // kernel floor so a direct caller cannot record a degenerate loft. It records
        // the section count, not the geometry.
        if sections.len() < 2 {
            return Err(GeometryError::new(
                "stub backend: loft() needs at least two sections",
            ));
        }
        for s in sections {
            self.require(*s)?;
        }
        Ok(self.push(StubNode::Loft {
            sections: sections.to_vec(),
        }))
    }

    fn import_step(&mut self, path: &std::path::Path) -> GeometryResult<(Handle, String)> {
        Ok(self.import_stub(path))
    }

    fn import_step_product(
        &mut self,
        path: &std::path::Path,
        _product: &str,
    ) -> GeometryResult<(Handle, String)> {
        // No file read here (like `import_step`): one opaque import node.
        Ok(self.import_stub(path))
    }

    fn import_stl(&mut self, path: &std::path::Path) -> GeometryResult<(Handle, String)> {
        Ok(self.import_stub(path))
    }

    fn import_assembly(&mut self, path: &std::path::Path) -> GeometryResult<(Vec<Handle>, String)> {
        // The dependency-free stub does NO file read, so it cannot know the assembly's
        // member arity (the count is a kernel measurement). It records ONE opaque
        // placeholder member so the no-OCCT `build` path still lowers to *a* handle
        // without crashing; anything that needs the REAL member count (the M1+ inference)
        // is Indeterminate on the no-OCCT path. The real OCCT backend explodes the STEP.
        let (h, hash) = self.import_stub(path);
        Ok((vec![h], hash))
    }

    fn measure_mate(&mut self, h: Handle, mate_code: u8) -> GeometryResult<MateMeasurement> {
        // The dependency-free stub has no real geometry to resolve a mate feature on,
        // so it synthesizes a DETERMINISTIC placeholder measurement from the imported
        // node's recorded content hash (so the same source always measures the same Ø,
        // exercising pocket_to_fit / insertion_bevel kernel-free — the real OCCT backend
        // resolves + measures the actual B-rep). The handle MUST name a recorded import
        // node; anything else is a clean Err (never a fabricated number on a non-import).
        self.require(h)?;
        // A mate feature is invariant under rigid motion: a `move`d / `rotate`d
        // import is still that import (the real OCCT backend measures the baked-in
        // transformed B-rep). Peel any Translate/Rotate wrappers to the underlying
        // recorded import node, bounded by the arena length so it never loops.
        let Some(mut cur) = self.slot(h) else {
            return Err(GeometryError::new(
                "stub backend: measure_mate() requires an imported solid handle",
            ));
        };
        let mut guard = self.nodes.len() + 1;
        while let StubNode::Translate { inner, .. }
        | StubNode::RotateZ { inner, .. }
        | StubNode::Rotate { inner, .. } = &self.nodes[cur]
        {
            let Some(next) = self.slot(*inner) else {
                break;
            };
            cur = next;
            guard -= 1;
            if guard == 0 {
                break;
            }
        }
        let StubNode::Imported { hash, .. } = &self.nodes[cur] else {
            return Err(GeometryError::new(
                "stub backend: measure_mate() requires an imported solid handle",
            ));
        };
        // Derive a stable, deterministic diameter in a realistic band [8, 24) mm from the
        // first hex digits of the content hash; vary it slightly per mate kind so the
        // three tags do not collide. This is a reproducible stand-in, not a measurement.
        let seed = u64::from_str_radix(&hash[..hash.len().min(8)], 16).unwrap_or(0);
        let base = 8.0 + (seed % 16_000) as f64 / 1000.0;
        let diameter = base + mate_code as f64 * 0.001;
        Ok(MateMeasurement {
            diameter,
            // A deterministic engagement depth proportional to the diameter (a plug is
            // roughly as deep as it is wide); zero for a planar seating face.
            depth: if mate_code == 2 { 0.0 } else { diameter * 1.5 },
            // A PLACEHOLDER axis: the dependency-free stub has no real B-rep to resolve a
            // cylinder axis on, so it reports a canonical +Z axis through the origin. This
            // never feeds a real inference — the no-OCCT motion path is Indeterminate (the
            // stub cannot measure `distance`/`common_volume` either).
            axis_dir: [0.0, 0.0, 1.0],
            axis_loc: [0.0, 0.0, 0.0],
        })
    }

    fn compound(&mut self, parts: &[Handle]) -> GeometryResult<Handle> {
        if parts.is_empty() {
            return Err(GeometryError::new(
                "stub backend: compound() needs at least one part",
            ));
        }
        for &p in parts {
            self.require(p)?;
        }
        Ok(self.push(StubNode::Compound {
            parts: parts.to_vec(),
        }))
    }

    fn distance(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
        // Validate the handles so a bad reference is still a clean error, but the
        // stub has no real geometry to measure: report it as unmeasurable so the
        // discharge engine yields Indeterminate (never a silent pass/fail).
        self.require(a)?;
        self.require(b)?;
        Err(GeometryError::new(
            "stub backend: distance() is unmeasurable without a real kernel (built without OCCT)",
        )
        .with_code("E0410"))
    }

    fn common_volume(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
        self.require(a)?;
        self.require(b)?;
        Err(GeometryError::new(
            "stub backend: common_volume() is unmeasurable without a real kernel (built without OCCT)",
        )
        .with_code("E0411"))
    }

    fn volume(&mut self, h: Handle) -> GeometryResult<f64> {
        // Validate the handle (a bad reference is a clean error, not a panic), but
        // the stub has no real geometry to measure: report it unmeasurable so the
        // optimizer treats the mass objective as UNAVAILABLE (indeterminate), never
        // a fabricated number.
        self.require(h)?;
        self.volume.ok_or_else(|| {
            GeometryError::new(
                "stub backend: volume() is unmeasurable without a real kernel (built without OCCT)",
            )
            .with_code("E0412")
        })
    }

    fn bounding_extent(&mut self, h: Handle, _dx: f64, _dy: f64, _dz: f64) -> GeometryResult<f64> {
        // Validate the handle (a bad reference is a clean error, not a panic), but the
        // stub has no real geometry to measure: report it unmeasurable so callers see
        // an indeterminate measure, never a fabricated number — exactly like volume()
        // / distance() / common_volume().
        self.require(h)?;
        Err(GeometryError::new(
            "stub backend: bounding_extent() is unmeasurable without a real kernel (built without OCCT)",
        )
        .with_code("E0413"))
    }

    fn classify_points(
        &mut self,
        region: Handle,
        _points: &[[f64; 3]],
        _tolerance: f64,
    ) -> GeometryResult<Vec<PointClass>> {
        // No geometry to classify against: unmeasurable (INDETERMINATE upstream), never a
        // fabricated classification. A query, so no node is pushed.
        self.require(region)?;
        Err(GeometryError::new(
            "stub backend: classify_points() is unmeasurable without a real kernel (built without OCCT)",
        ))
    }

    fn faces_in_region(&mut self, h: Handle, region: Handle) -> GeometryResult<Vec<RegionFace>> {
        self.require(h)?;
        self.require(region)?;
        Err(GeometryError::new(
            "stub backend: faces_in_region() is unmeasurable without a real kernel (built without OCCT)",
        ))
    }

    fn structural(&mut self, case: &FemCase) -> GeometryResult<FemOutcome> {
        // Validate every handle (a bad reference is a clean error, not a panic), then
        // the case data (a defective case is reported as such even without a kernel);
        // otherwise there is no geometry to mesh: INDETERMINATE, never a number. A
        // query, so no node is pushed.
        self.require(case.part)?;
        for region in case
            .fixtures
            .iter()
            .map(|f| f.region)
            .chain(case.forces.iter().map(|f| f.region))
        {
            self.require(region)?;
        }
        if let Err(invalid) = case.precheck() {
            return Ok(FemOutcome::Invalid(invalid));
        }
        Ok(FemOutcome::Indeterminate(Box::new(
            FemIndeterminate::NoKernel {
                detail: "stub backend: FEM needs the OCCT backend (built without OCCT)".to_string(),
            },
        )))
    }

    fn arena_mark(&self) -> ArenaMark {
        ArenaMark {
            len: self.nodes.len(),
            epoch: u64::from(self.epoch),
        }
    }

    fn arena_truncate(&mut self, mark: ArenaMark) -> GeometryResult<()> {
        // Stale when an earlier truncate already released part of the prefix the mark
        // names (the arena is shorter, or the slot below `len` was refilled later).
        let stale = mark.epoch > u64::from(self.epoch)
            || mark.len > self.nodes.len()
            || (mark.len > 0 && u64::from(self.gens[mark.len - 1]) > mark.epoch);
        if stale {
            return Err(GeometryError::new(
                "stub backend: arena_truncate: the mark is stale (an earlier truncate already \
                 released part of the arena it names)",
            ));
        }
        if mark.len == self.nodes.len() {
            return Ok(());
        }
        let max_epoch = (1u64 << (usize::BITS - STUB_SLOT_BITS)) - 1;
        if u64::from(self.epoch) >= max_epoch.min(u64::from(u32::MAX)) {
            return Err(GeometryError::new(
                "stub backend: arena_truncate: the arena generation counter is exhausted",
            ));
        }
        self.nodes.truncate(mark.len);
        self.gens.truncate(mark.len);
        self.epoch += 1;
        Ok(())
    }

    fn arena_len(&self) -> Option<usize> {
        Some(self.nodes.len())
    }

    fn geom_memo(&mut self) -> Option<&mut GeomMemo> {
        Some(&mut self.memo)
    }

    fn memo_keep(&mut self, h: Handle) -> GeometryResult<MemoSlot> {
        self.require(h)?;
        let node = self
            .node(h)
            .cloned()
            .ok_or_else(|| GeometryError::new("stub backend: memo_keep: no such node"))?;
        self.memo_store.push(node);
        Ok(MemoSlot(self.memo_store.len() - 1))
    }

    fn memo_instance(&mut self, slot: MemoSlot) -> GeometryResult<Handle> {
        if slot.0 >= self.memo_store.len() {
            return Err(GeometryError::new(format!(
                "stub backend: memo slot {} is out of range",
                slot.0
            )));
        }
        Ok(self.push(StubNode::MemoInstance { slot: slot.0 }))
    }

    #[allow(clippy::too_many_arguments)]
    fn project_hlr(
        &mut self,
        h: Handle,
        _dx: f64,
        _dy: f64,
        _dz: f64,
        _ux: f64,
        _uy: f64,
        _uz: f64,
    ) -> GeometryResult<Vec<Segment2D>> {
        // Validate the handle (a bad reference is a clean error, not a panic), but the
        // stub has no real kernel to project: report it unmeasurable so callers see a
        // coded error, never a fabricated (blank) drawing — exactly like volume() /
        // distance() / common_volume() / bounding_extent(). Push NO node: this is a
        // query, not a construction.
        self.require(h)?;
        Err(GeometryError::new(
            "stub backend: project_hlr() is unmeasurable without a real kernel (built without OCCT)",
        )
        .with_code("E0414"))
    }

    #[allow(clippy::too_many_arguments)]
    fn render_shaded(
        &mut self,
        h: Handle,
        _dx: f64,
        _dy: f64,
        _dz: f64,
        _ux: f64,
        _uy: f64,
        _uz: f64,
        _w: u32,
        _hgt: u32,
    ) -> GeometryResult<Vec<u8>> {
        // Validate the handle (a bad reference is a clean error, not a panic), but the
        // stub has no real kernel to render: report it unrenderable so the caller sees a
        // coded error, never a fabricated (blank) raster — exactly like project_hlr().
        // E0416 is the next free stub-measurement code after E0415. Push NO node: this is
        // a query, not a construction.
        self.require(h)?;
        Err(GeometryError::new(
            "stub backend: render_shaded() is unrenderable without a real kernel (built without OCCT)",
        )
        .with_code("E0416"))
    }

    fn write_step(&mut self, h: Handle, path: &std::path::Path) -> GeometryResult<()> {
        self.require(h)?;
        // The stub cannot produce real geometry, but it still writes a tiny,
        // syntactically-valid STEP placeholder so the `-o` path yields a file and
        // structural assertions (the `ISO-10303-21` header) hold. Real geometry
        // requires the OCCT backend.
        let body = format!(
            "ISO-10303-21;\n\
             HEADER;\n\
             FILE_DESCRIPTION(('datum cad stub placeholder — no OCCT'),'2;1');\n\
             FILE_NAME('{}','',(''),(''),'datum-cad-stub','datum-cad','');\n\
             FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));\n\
             ENDSEC;\n\
             DATA;\n\
             ENDSEC;\n\
             END-ISO-10303-21;\n",
            path.display()
        );
        write_file(path, body.as_bytes())
    }

    fn write_stl(
        &mut self,
        h: Handle,
        path: &std::path::Path,
        _linear_deflection: f64,
    ) -> GeometryResult<usize> {
        self.require(h)?;
        // A minimal but VALID ASCII STL: one zero-area placeholder triangle so
        // the file begins with `solid`, parses, and has a triangle count of 1.
        // The stub cannot mesh real geometry; the OCCT backend does that.
        let body = "solid datum_stub\n\
             facet normal 0 0 0\n\
             \x20outer loop\n\
             \x20\x20vertex 0 0 0\n\
             \x20\x20vertex 0 0 0\n\
             \x20\x20vertex 0 0 0\n\
             \x20endloop\n\
             endfacet\n\
             endsolid datum_stub\n";
        write_file(path, body.as_bytes())?;
        Ok(1)
    }
}

/// Write bytes to `path`, mapping any I/O error to a [`GeometryError`] (never a
/// panic). Shared by the stub exporters.
fn write_file(path: &std::path::Path, bytes: &[u8]) -> GeometryResult<()> {
    std::fs::write(path, bytes)
        .map_err(|e| GeometryError::new(format!("cannot write `{}`: {}", path.display(), e)))
}

// ---------------------------------------------------------------------------
// Generic IR lowering
// ---------------------------------------------------------------------------

/// Defense-in-depth: reject a non-finite (`inf`/`NaN`) geometry parameter at the
/// lowering boundary, BEFORE it reaches a backend.
///
/// The [`units`](crate::units) arithmetic already keeps every dimensioned value
/// finite, so this should be unreachable in practice; it exists because a
/// non-finite value handed to a real kernel can FAULT (an OS signal that bypasses
/// the FFI's exception handling) — by the time it reaches the backend it is too
/// late to recover into an `Err`. Catching it here turns it into a clean,
/// localized lowering diagnostic (and hence an *indeterminate* discharge) instead
/// of a process crash. The shim's own `isfinite` guards remain the authoritative
/// defense for any other trait caller.
/// Which edge treatment a region-selected `fillet_in` / `chamfer_in` applies — picks the
/// backend op and the E-code family (E0429/E0430 vs E0432/E0433) in
/// [`Lowerer::lower_round_in`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum RoundKind {
    Fillet,
    Chamfer,
}

fn finite_param(value: f64, what: &str, span: Span) -> Result<(), Diagnostic> {
    if value.is_finite() {
        Ok(())
    } else {
        Err(Diagnostic::error(
            format!("non-finite {what} ({value}); cannot build geometry"),
            span,
        )
        .with_code("E0408"))
    }
}

/// The value rules of a primitive (`cylinder`, `cone`, `box`, `revolve(width, height, …)`,
/// `gear`) and of a `bore_hole`'s diameter: what a kernel could only build as a degenerate or
/// inverted solid is rejected at the call that asks for it. It reads nothing but the shape's
/// own numbers, so `datum check` ([`crate::check`]) and the lowering of every build ask this
/// ONE function and cannot disagree. (`sphere` and `revolve(profile, …)` are held to theirs by
/// the evaluator already, through the same functions of [`crate::modeling`] as here.)
///
/// `Ok` for every other kind: those are guarded where they are lowered.
pub(crate) fn check_dimensions(kind: &ShapeKind, span: Span) -> Result<(), Diagnostic> {
    let reject = |message: &str, code: &str| {
        Err(Diagnostic::error(message.to_string(), span).with_code(code))
    };
    match kind {
        ShapeKind::Cylinder { diameter, height } => {
            finite_param(diameter.value, "cylinder diameter", span)?;
            finite_param(height.value, "cylinder height", span)?;
            if diameter.value <= 0.0 || height.value <= 0.0 {
                return reject(
                    "a cylinder's diameter and height must both be positive",
                    "E0422",
                );
            }
        }
        ShapeKind::BoreHole { bore } => {
            finite_param(bore.value, "bore diameter", span)?;
            if bore.value <= 0.0 {
                return reject("a bore_hole's diameter must be positive", "E0422");
            }
        }
        ShapeKind::Box { dx, dy, dz } => {
            finite_param(dx.value, "box x extent", span)?;
            finite_param(dy.value, "box y extent", span)?;
            finite_param(dz.value, "box z extent", span)?;
            if dx.value <= 0.0 || dy.value <= 0.0 || dz.value <= 0.0 {
                return reject("a box's x, y and z extents must all be positive", "E0422");
            }
        }
        // One diameter may be 0 (a point-tipped cone, e.g. a 90° countersink tip). Equal
        // diameters are rejected so that authors reach for `cylinder`.
        ShapeKind::Cone {
            base_diameter,
            top_diameter,
            height,
        } => {
            finite_param(base_diameter.value, "cone base diameter", span)?;
            finite_param(top_diameter.value, "cone top diameter", span)?;
            finite_param(height.value, "cone height", span)?;
            if height.value <= 0.0 {
                return reject("a cone's height must be positive", "E0469");
            }
            if base_diameter.value < 0.0 || top_diameter.value < 0.0 {
                return reject(
                    "a cone's base and top diameters must both be non-negative",
                    "E0469",
                );
            }
            if base_diameter.value == 0.0 && top_diameter.value == 0.0 {
                return reject(
                    "a cone's base and top diameters cannot both be zero (it would have no volume)",
                    "E0469",
                );
            }
            if base_diameter.value == top_diameter.value {
                return reject(
                    "a cone with equal base and top diameters is a cylinder — use `cylinder` instead",
                    "E0469",
                );
            }
        }
        ShapeKind::Revolve {
            width,
            height,
            angle,
        } => {
            finite_param(width.value, "revolve width", span)?;
            finite_param(height.value, "revolve height", span)?;
            finite_param(angle.value, "revolve angle", span)?;
            if width.value <= 0.0 || height.value <= 0.0 {
                return reject(
                    "a revolve's width and height must both be positive",
                    "E0427",
                );
            }
            // The angle must be in (0, 2π]: a non-positive angle revolves nothing, and beyond
            // a full turn the section self-overlaps into a non-manifold solid. `TAU` is
            // exactly one full revolution (a solid disc).
            if angle.value <= 0.0 || angle.value > std::f64::consts::TAU {
                return reject(
                    "a revolve's angle must be greater than 0 and at most 2π (a full turn)",
                    "E0428",
                );
            }
        }
        ShapeKind::Gear {
            module,
            teeth,
            pressure_angle,
            width,
            helix_angle,
        } => {
            finite_param(module.value, "gear module", span)?;
            finite_param(width.value, "gear width", span)?;
            finite_param(pressure_angle.value, "gear pressure angle", span)?;
            finite_param(helix_angle.value, "gear helix angle", span)?;
            if !teeth.value.is_finite() || teeth.value < 1.0 {
                return reject("a gear needs at least one tooth", "E0404");
            }
            // A non-positive module/width (or an out-of-range pressure angle) would build a
            // degenerate/inverted profile and silently poison pitch_diameter /
            // center_distance.
            if module.value <= 0.0 || width.value <= 0.0 {
                return reject("a gear's module and width must be positive", "E0404");
            }
            // Pressure angle in (0°, 85°): at 0 the base = pitch (no involute), near 90° the
            // base → 0 and the flank degenerates.
            if pressure_angle.value <= 0.0 || pressure_angle.value >= 85.0_f64.to_radians() {
                return reject(
                    "a gear's pressure angle must be between 0° and 85°",
                    "E0404",
                );
            }
            // Cap the helix angle: twist = width·tan(β)/r grows without bound as β → 90°, and
            // a steep helix makes the lofted sweep explosive. 45° is already beyond any
            // practical helical gear.
            if helix_angle.value.abs() > 45.0_f64.to_radians() {
                return reject(
                    "a gear's helix angle must be at most 45° (a steeper helix makes \
                     the tooth sweep impractical and the loft prohibitively large)",
                    "E0421",
                );
            }
        }
        _ => {}
    }
    Ok(())
}

/// What a boolean `base − tool` did to its base: [`cut_effect`].
#[derive(Clone, Debug, PartialEq)]
pub enum CutEffect {
    /// It removed material. Also the answer of a backend without a kernel (the stub), which
    /// builds nothing that could be judged.
    Removed,
    /// It removed everything: the tool swallows the base.
    Everything,
    /// It removed nothing: the tool and the base share no material.
    Missed,
    /// It removed nothing (or less than half of what it had to) although the tool overlaps the
    /// base: the kernel handed the base back.
    Ignored,
    /// It cannot be told, and why.
    Unknown(String),
}

/// Judge the `result` of `cut(base, tool)` by measuring: the ONE decision of
/// `cut`, `cut_opt` and the parametric export's `cut_opt`.
///
/// The volumes of the base and the result are compared first, and a difference above a
/// millionth of the base settles it: no further boolean for an ordinary cut, and not even the
/// volumes where the backend knows their bounds ([`GeometryBackend::volume_bounds`]). Below that the
/// cut is in DOUBT, never refused: a millionth of a 1 m block is 1000 mm³, a Ø10 mm hole 10 mm
/// deep only 785. The OVERLAP of tool and base, measured on its own, then says what the cut had
/// to remove, and the difference of the volumes whether it did. Where even that difference is
/// lost in what the two volumes may be off by (a much larger base), it is not read at all: the
/// tool's overlap with the RESULT says how much of it is still there.
pub fn cut_effect<B: GeometryBackend + ?Sized>(
    backend: &mut B,
    base: Handle,
    tool: Handle,
    result: Handle,
) -> CutEffect {
    /// The part of a volume its floating-point sum may be off by, beside the error of its
    /// integration ([`GeometryBackend::volume_error`]).
    const ROUND_OFF: f64 = 1e-11;

    if removed_some(backend, base, result) {
        return CutEffect::Removed;
    }
    let unknown = |what: &str, e: GeometryError| {
        CutEffect::Unknown(format!("{what} could not be measured ({})", e.message))
    };
    let common = |backend: &mut B, a: Handle| match backend.common_volume(a, tool) {
        Ok(v) if v.is_finite() => Ok(v),
        Ok(v) => Err(GeometryError::new(format!("the kernel measured {v} mm³"))),
        Err(e) => Err(e),
    };

    let (after, before) = match (backend.volume(result), backend.volume(base)) {
        (Ok(after), Ok(before)) => (after, before),
        // No kernel at all (E0412): nothing was built.
        (Err(e), _) | (_, Err(e)) if e.code.as_deref() == Some("E0412") => {
            return CutEffect::Removed;
        }
        (Err(e), _) => return unknown("the volume of the result", e),
        (_, Err(e)) => return unknown("the volume of the base", e),
    };
    if after <= EMPTY_VOLUME {
        return CutEffect::Everything;
    }
    let removed = before - after;
    if removed > clear_cut(before) {
        return CutEffect::Removed;
    }
    let overlap = match common(backend, base) {
        Ok(v) => v,
        Err(e) => return unknown("the overlap of the tool and the base", e),
    };
    if overlap <= EMPTY_VOLUME {
        return CutEffect::Missed;
    }
    let off = [base, result]
        .into_iter()
        .map(|h| backend.volume_error(h).unwrap_or(f64::INFINITY))
        .sum::<f64>()
        + ROUND_OFF * (before + after);
    let removed = if off <= overlap / 4.0 {
        removed
    } else {
        match common(backend, result) {
            Ok(kept) => overlap - kept,
            Err(e) => return unknown("the overlap of the tool and the result", e),
        }
    };
    if removed >= overlap / 2.0 {
        CutEffect::Removed
    } else {
        CutEffect::Ignored
    }
}

/// The error of a `cut` or `cut_opt` (`name`) whose [`CutEffect`] is not
/// [`CutEffect::Removed`]: E0467 when everything went, else E0468 with its cause.
fn cut_refused(name: &str, effect: CutEffect, span: Span) -> Diagnostic {
    let (message, code) = match effect {
        CutEffect::Everything => (
            format!("{name} removed all material: the tool fully contains the base (empty result)"),
            "E0467",
        ),
        CutEffect::Missed => (
            format!(
                "{name} removed no material: the tool does not reach the base, they share no \
                 volume. Move the tool so that it overlaps what it has to remove, or use \
                 `cut_opt` where a miss is fine."
            ),
            "E0468",
        ),
        CutEffect::Unknown(why) => (
            format!(
                "{name} removed no measurable material, and whether the tool reaches the base \
                 cannot be told: {why}"
            ),
            "E0468",
        ),
        CutEffect::Ignored | CutEffect::Removed => (
            format!(
                "{name} removed no material although the tool overlaps the base: the kernel \
                 handed the base back unchanged. If an operand is a group of solids (a \
                 `union` or a pattern), weld it into one solid with `fuse` first, or cut one \
                 solid at a time."
            ),
            "E0468",
        ),
    };
    Diagnostic::error(message, span).with_code(code)
}

/// The E0457 content-hash determinism-guard diagnostic, shared by the imported-solid and
/// imported-assembly lowerings (§4.2): a hash that cannot be taken means the asset's bytes
/// are not reproducibly pinned, so the build is not deterministic — a hard error, never a
/// silent skip.
fn hash_guard_diag(desc_path: &str, span: Span) -> Diagnostic {
    Diagnostic::error(
        format!(
            "could not compute a content hash for imported geometry `{desc_path}`: the asset's \
             bytes are not reproducibly pinned, so the build is not deterministic"
        ),
        span,
    )
    .with_code("E0457")
}

/// A finished body below this volume (mm³) is treated as null material (`E0467`, `E0490`). A tiny
/// absolute epsilon: a real part is never a fraction of a cubic micron.
const EMPTY_VOLUME: f64 = 1e-6;

/// The difference of the volumes above which a cut of a base of volume `base` removed something
/// without a second look ([`cut_effect`]).
fn clear_cut(base: f64) -> f64 {
    f64::max(EMPTY_VOLUME, base.abs() * 1e-6)
}

/// Whether the bounds the backend knows of both volumes say that a cut of `base` left something
/// and removed something, so that neither has to be measured. `false` when they do not say.
fn removed_some(
    backend: &mut (impl GeometryBackend + ?Sized),
    base: Handle,
    result: Handle,
) -> bool {
    let (Some(base), Some(result)) = (backend.volume_bounds(base), backend.volume_bounds(result))
    else {
        return false;
    };
    result.0 > EMPTY_VOLUME && base.0 - result.1 > clear_cut(base.1)
}

/// The hard ceiling on how many copies a single pattern builder
/// (`linear_pattern` / `circular_pattern`) may instantiate.
///
/// This is the lowering-time analogue of the evaluator's [`crate::eval::DEFAULT_FUEL`]
/// step budget. The fuel limiter bounds *evaluation* steps, but a pattern node costs
/// only ~1 fuel to evaluate and store in the IR: a literal like
/// `linear_pattern(boss, 1_000_000_000, 1mm, axis)` evaluates cheaply, yet `lower()`
/// (which is NOT fuel-limited) would then loop a billion times, each iteration
/// building a real b-rep copy — exactly the untrusted-AI sandbox runaway the fuel
/// invariant exists to prevent, but living *below* the fuel boundary. A deterministic
/// const cap turns that runaway into a clean, localized E-code (E0431) instead of a
/// hang. 10_000 copies is far beyond any plausible real bolt circle / row while still
/// bounding the lowering cost.
pub const MAX_PATTERN_COPIES: u64 = 10_000;

/// Guard a pattern's copy count at the kernel boundary. Returns the integer copy
/// count (`count.round() as u64`) when it is at least 1 and at most
/// [`MAX_PATTERN_COPIES`]; otherwise a localized diagnostic:
///  - `count < 1` (or non-finite) => `empty_code` (a pattern needs ≥ 1 copy),
///  - `count > MAX_PATTERN_COPIES` => E0431 (the runaway guard).
///
/// `builder` names the builder for the message (e.g. `"linear_pattern"`). This is the
/// single chokepoint for both pattern builders so the runaway guard cannot be
/// re-introduced piecemeal: the count is validated and clamped to a bounded `u64`
/// BEFORE any `Vec::with_capacity` / loop, so no caller can allocate or iterate an
/// attacker-chosen number of copies.
fn pattern_count(
    count: f64,
    builder: &str,
    empty_code: &str,
    span: Span,
) -> Result<u64, Diagnostic> {
    // count < 1 (or NaN/Inf) is degenerate: a pattern needs at least one copy.
    if !count.is_finite() || count < 1.0 {
        return Err(
            Diagnostic::error(format!("a {builder} needs a count of at least 1"), span)
                .with_code(empty_code),
        );
    }
    let n = count.round() as u64;
    // The fuel limiter does not reach lowering; cap the copy count here so an
    // attacker-supplied huge count cannot make `lower()` allocate/loop unboundedly.
    if n > MAX_PATTERN_COPIES {
        return Err(Diagnostic::error(
            format!("a {builder}'s count ({n}) exceeds the maximum of {MAX_PATTERN_COPIES} copies"),
            span,
        )
        .with_code("E0431"));
    }
    Ok(n)
}

/// The number of straight segments per full turn used to discretize a curved profile
/// arc where a POLYGON is wanted: the deterministic approximation of an exact outline —
/// a builder outline's arcs, a `circle_profile`, a `rounded_rect_profile`'s corners —
/// for a backend without arcs ([`outline_polygon`]; the OCCT kernel builds those as true
/// circle edges). Fixed and
/// deterministic so the SAME source yields the SAME polygon across OCCT versions and
/// re-evaluations (§3 determinism contract).
pub const PROFILE_ARC_SEGMENTS: u32 = 64;

/// One vertex of a builder outline handed to [`GeometryBackend::profile_outline`] (the
/// plain-`f64` form of [`crate::ir::OutlineVertex`]): the vertex and, when the edge to
/// the next vertex is a circular arc, a point that arc passes through.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OutlinePoint {
    /// The vertex `(x, y)` (mm).
    pub at: (f64, f64),
    /// `None`: a straight edge to the next vertex; `Some(p)`: the circular arc through `p`.
    pub arc_through: Option<(f64, f64)>,
}

/// The EXACT outline of a circle of radius `r` about `c`: two half arcs, CCW, from
/// `(c.x + r, c.y)` through `(c.x, c.y + r)` to `(c.x − r, c.y)` and back through
/// `(c.x, c.y − r)`. `circle_profile`'s kernel face ([`GeometryBackend::profile_outline`]
/// builds each half as a true circle edge) and the parametric replay's circle are this
/// one outline, so both build the same face.
pub fn circle_outline(c: (f64, f64), r: f64) -> [OutlinePoint; 2] {
    [
        OutlinePoint {
            at: (c.0 + r, c.1),
            arc_through: Some((c.0, c.1 + r)),
        },
        OutlinePoint {
            at: (c.0 - r, c.1),
            arc_through: Some((c.0, c.1 - r)),
        },
    ]
}

/// The straight run (mm) up to which a `rounded_rect_profile`'s side is no edge at all:
/// at `2r == w` (or `h`) the two corner arcs meet tangentially and the outline drops that
/// side (a stadium; a circle at `2r == w == h`). It is the kernel's `Precision::Confusion`
/// (1e-7 mm): OCCT's outline builder refuses two consecutive vertices closer than that, so
/// a shorter side kept as an edge would be `E0443` on a valid profile. The parametric
/// export drops the same sides at the same threshold.
pub const ROUNDED_RECT_MIN_SIDE: f64 = 1e-7;

/// The EXACT outline of a `rounded_rect_profile(w, h, r)` (validated by the caller: `r > 0`,
/// `2r <= w`, `2r <= h`), centred on the origin, CCW from the bottom side's right end: per
/// corner one true quarter arc (through its 45° point) followed by the straight side to the
/// next corner — a side no longer than [`ROUNDED_RECT_MIN_SIDE`] (`2r == w` or `h`) is
/// dropped, so the arcs meet tangentially. Its kernel face
/// ([`GeometryBackend::profile_outline`]) is this outline — the four lines and four quarter
/// arcs the parametric export sketches.
pub fn rounded_rect_outline(w: f64, h: f64, r: f64) -> Vec<OutlinePoint> {
    let (hw, hh) = (w / 2.0, h / 2.0);
    let (a, b) = (hw - r, hh - r);
    let m = r * std::f64::consts::FRAC_PI_4.cos();
    // (arc start, the arc's 45° point, arc end = the side's start, the side's length).
    let corners = [
        ((a, -hh), (a + m, -b - m), (hw, -b), 2.0 * b),
        ((hw, b), (a + m, b + m), (a, hh), 2.0 * a),
        ((-a, hh), (-a - m, b + m), (-hw, b), 2.0 * b),
        ((-hw, -b), (-a - m, -b - m), (-a, -hh), 2.0 * a),
    ];
    let mut out = Vec::with_capacity(8);
    for (start, mid, end, side) in corners {
        out.push(OutlinePoint {
            at: start,
            arc_through: Some(mid),
        });
        if side > ROUNDED_RECT_MIN_SIDE {
            out.push(OutlinePoint {
                at: end,
                arc_through: None,
            });
        }
    }
    out
}

/// The circle through three points `(centre, radius)`, `None` when they are (nearly)
/// collinear or coincide (no circle — a degenerate arc).
pub fn circle_through(a: (f64, f64), b: (f64, f64), c: (f64, f64)) -> Option<((f64, f64), f64)> {
    let (bx, by) = (b.0 - a.0, b.1 - a.1);
    let (cx, cy) = (c.0 - a.0, c.1 - a.1);
    let d = 2.0 * (bx * cy - by * cx);
    let scale = (bx * bx + by * by).max(cx * cx + cy * cy);
    if !scale.is_finite() || !d.is_finite() || d.abs() <= 1e-12 * scale {
        return None;
    }
    let b2 = bx * bx + by * by;
    let c2 = cx * cx + cy * cy;
    let ux = (cy * b2 - by * c2) / d;
    let uy = (bx * c2 - cx * b2) / d;
    Some(((a.0 + ux, a.1 + uy), ux.hypot(uy)))
}

/// The arc from `p` through `t` to `q`: `(centre, radius, start angle, signed sweep)` —
/// the sweep positive counter-clockwise; `None` for a degenerate arc (collinear points).
pub fn arc_through(
    p: (f64, f64),
    t: (f64, f64),
    q: (f64, f64),
) -> Option<((f64, f64), f64, f64, f64)> {
    use std::f64::consts::TAU;
    let (c, r) = circle_through(p, t, q)?;
    let ang = |v: (f64, f64)| (v.1 - c.1).atan2(v.0 - c.0);
    let (a0, at, a1) = (ang(p), ang(t), ang(q));
    let ccw = (a1 - a0).rem_euclid(TAU);
    let sweep = if (at - a0).rem_euclid(TAU) < ccw {
        ccw
    } else {
        ccw - TAU
    };
    Some((c, r, a0, sweep))
}

/// The DETERMINISTIC polygon of a builder outline (the approximation for a backend
/// without arcs, and the validation of the loop): each arc sampled at a FIXED count of
/// segments, [`PROFILE_ARC_SEGMENTS`] per full turn (at least 2 per arc), every vertex
/// kept exactly. `Err` for fewer than 2 vertices, a non-finite point or a degenerate arc.
pub fn outline_polygon(outline: &[OutlinePoint]) -> Result<Vec<(f64, f64)>, String> {
    let n = outline.len();
    if n < 2 {
        return Err(format!(
            "a builder outline needs at least 2 vertices (got {n})"
        ));
    }
    let finite = |p: (f64, f64)| p.0.is_finite() && p.1.is_finite();
    let mut pts = Vec::new();
    for (i, v) in outline.iter().enumerate() {
        if !finite(v.at) || v.arc_through.is_some_and(|t| !finite(t)) {
            return Err(format!("vertex {i} of a builder outline is not finite"));
        }
        pts.push(v.at);
        let Some(t) = v.arc_through else {
            continue;
        };
        let q = outline[(i + 1) % n].at;
        let (c, r, a0, sweep) = arc_through(v.at, t, q).ok_or_else(|| {
            format!("the arc leaving vertex {i} of a builder outline is degenerate")
        })?;
        // Concentric arcs of a thin sector must use the same angular grid.
        // Roundoff in the two independently recovered sweeps can otherwise
        // put one just above an integer and make the validation chords cross.
        let steps = sweep.abs() / std::f64::consts::TAU * PROFILE_ARC_SEGMENTS as f64;
        let k = ((steps - 1e-10).ceil() as u32).clamp(2, PROFILE_ARC_SEGMENTS);
        for j in 1..k {
            let a = a0 + sweep * j as f64 / k as f64;
            pts.push((c.0 + r * a.cos(), c.1 + r * a.sin()));
        }
    }
    Ok(pts)
}

/// A builder outline validated (its [`outline_polygon`] a simple loop of non-zero area —
/// [`polygon_points`]) and wound COUNTER-CLOCKWISE (a clockwise loop reversed, each arc
/// keeping its through point).
pub fn outline_ccw(outline: &[OutlinePoint]) -> Result<Vec<OutlinePoint>, String> {
    let poly = outline_polygon(outline)?;
    polygon_points(&poly)?;
    let area2: f64 = (0..poly.len())
        .map(|i| {
            let (a, b) = (poly[i], poly[(i + 1) % poly.len()]);
            a.0 * b.1 - b.0 * a.1
        })
        .sum();
    if area2 > 0.0 {
        return Ok(outline.to_vec());
    }
    // Reversed: vertex k is the old n−1−k; the edge from it to the next is the old edge
    // into it, so it takes that edge's through point.
    let n = outline.len();
    Ok((0..n)
        .map(|k| OutlinePoint {
            at: outline[n - 1 - k].at,
            arc_through: outline[(2 * n - 2 - k) % n].arc_through,
        })
        .collect())
}

/// The hard ceiling on a `regular_profile`'s side count. A regular polygon's side
/// count `n` is an UNTRUSTED input that drives a `lower()`-time loop (one polygon
/// vertex per side), and `lower()` is NOT fuel-limited — so `regular_profile(2_000_000_000, …)`
/// would allocate/iterate billions of vertices, the same below-the-fuel-boundary
/// runaway [`MAX_PATTERN_COPIES`] guards for patterns. A deterministic const cap
/// turns it into a clean E0439 instead of a hang. 4096 sides is far beyond any real
/// n-gon (a polygon that fine is indistinguishable from the `circle_profile` the
/// author should use instead) while bounding the lowering cost.
pub const MAX_PROFILE_SIDES: u32 = 4096;

/// The hard ceiling on a `loft`'s section count (Pillar 2 Phase 3). A loft's
/// profile list is an UNTRUSTED input that drives a `lower()`-time loop (one face
/// built + placed per section), and `lower()` is NOT fuel-limited — so a list of a
/// billion profiles would allocate/iterate without bound, exactly the
/// below-the-fuel-boundary runaway [`MAX_PATTERN_COPIES`] guards for patterns. A
/// deterministic const cap turns it into a clean E0442 instead of a hang. 256
/// sections is far beyond any real loft (a transition that needs more than a handful
/// of stages is better modeled another way) while bounding the lowering cost.
pub const MAX_PROFILE_SECTIONS: usize = 256;

/// Upper bound on the number of faces sewn in a single kernel operation.
pub const MAX_STITCH_PATCHES: usize = 256;

/// The number of straight segments used to discretize a sweep PATH per quarter-turn
/// (a 90° arc, or one quarter of a helix turn). Fixed and deterministic so the SAME
/// source yields the SAME path wire — and therefore the same swept geometry — across
/// OCCT versions and re-evaluations (§3 determinism contract). 16 segments per
/// quarter-turn (64 per full turn) tracks a circular arc to well under meshing
/// tolerance at any practical bend radius.
pub const PATH_ARC_SEGMENTS_PER_QUARTER: u32 = 16;

/// The hard ceiling on a discretized path's segment count. A `helix_path`'s `turns`
/// is an UNTRUSTED input that drives a `lower()`-time loop (one polyline point per
/// path segment), and `lower()` is NOT fuel-limited — so `helix_path(…, 1e9)` would
/// allocate/iterate billions of points. A deterministic const cap turns it into a
/// clean E0440 instead of a hang, the same below-the-fuel-boundary runaway guard as
/// patterns/profiles. 100 000 segments is far beyond any real spring/thread (a
/// helix that long is better split) while bounding the lowering cost.
pub const MAX_PATH_SEGMENTS: u32 = 100_000;

/// The hard ceiling on a `polygon_profile`'s point count. The self-intersection test
/// is `O(n²)` and runs at evaluation AND at (non-fuel-limited) lowering, so an
/// untrusted outline is capped: 1024 points is far beyond any hand-authored or
/// computed section while bounding the check to ~0.5 M segment pairs.
pub const MAX_POLYGON_POINTS: usize = 1024;

/// Maximum number of control poles per direction of a surface patch.
pub const MAX_PATCH_SIDE: usize = 64;

/// Validate a `polygon_profile` outline and normalize it to CCW winding — THE single
/// source of truth used by the evaluator (so `datum check` reports `E0486` at the
/// call) and by lowering (defense in depth). `points` are section-local `(x, y)` mm in
/// AUTHORED order, the first point NOT repeated at the end.
///
/// Rejected (the `Err` message names the offending point/edge index, 0-based like
/// list indexing):
///  - fewer than 3 or more than [`MAX_POLYGON_POINTS`] points, or a non-finite point;
///  - two consecutive points that coincide (a zero-length edge) — including the last
///    point repeating the first;
///  - a zero-area outline (all points collinear);
///  - a self-intersection: two non-adjacent edges that cross OR touch (a pinch), or
///    two adjacent edges that fold back over each other (a zero-width spike).
///
/// Tolerances are RELATIVE to the outline's bounding-box diagonal (`1e-9` of it for
/// lengths, `1e-12` of its square for areas/orientations), so the verdict does not
/// depend on the units' scale. A CW outline is reversed KEEPING point 0 first
/// (`[p0, p(n-1), …, p1]`), so every authored vertex keeps its coordinates.
pub fn polygon_points(points: &[(f64, f64)]) -> Result<Vec<(f64, f64)>, String> {
    landmark_polygon(points, "polygon_profile")
}

pub(crate) fn landmark_polygon(
    points: &[(f64, f64)],
    kind: &str,
) -> Result<Vec<(f64, f64)>, String> {
    let n = points.len();
    if n < 3 {
        return Err(format!(
            "a {kind} needs at least 3 points (got {n}): an outline is a triangle or more"
        ));
    }
    if n > MAX_POLYGON_POINTS {
        return Err(format!(
            "a {kind} has {n} points, more than the maximum of {MAX_POLYGON_POINTS}"
        ));
    }
    if let Some(i) = points
        .iter()
        .position(|(x, y)| !x.is_finite() || !y.is_finite())
    {
        return Err(format!("point {i} of the {kind} is not finite"));
    }
    let (mut minx, mut maxx) = (f64::INFINITY, f64::NEG_INFINITY);
    let (mut miny, mut maxy) = (f64::INFINITY, f64::NEG_INFINITY);
    for &(x, y) in points {
        minx = minx.min(x);
        maxx = maxx.max(x);
        miny = miny.min(y);
        maxy = maxy.max(y);
    }
    let scale = (maxx - minx).hypot(maxy - miny);
    let len_eps = 1e-9 * scale;
    let area_eps = 1e-12 * scale * scale;
    let dist = |a: (f64, f64), b: (f64, f64)| (b.0 - a.0).hypot(b.1 - a.1);

    for i in 0..n {
        let j = (i + 1) % n;
        if dist(points[i], points[j]) <= len_eps {
            if j == 0 {
                return Err(format!(
                    "the last point (point {i}) repeats the first: a {kind} closes \
                     itself — do not repeat the first point at the end"
                ));
            }
            return Err(format!(
                "points {i} and {j} of the {kind} coincide (a zero-length edge)"
            ));
        }
    }

    // Twice the signed (shoelace) area: positive = CCW.
    let mut area2 = 0.0;
    for i in 0..n {
        let (a, b) = (points[i], points[(i + 1) % n]);
        area2 += a.0 * b.1 - b.0 * a.1;
    }
    if area2.abs() <= 2.0 * area_eps {
        return Err(format!(
            "the {kind} has zero area (its points are collinear)"
        ));
    }

    // Self-intersection: every edge pair. Edge `i` runs point i -> point i+1.
    let edge = |i: usize| (points[i], points[(i + 1) % n]);
    let name = |i: usize| format!("{i}–{}", (i + 1) % n);
    for i in 0..n {
        for j in (i + 1)..n {
            let adjacent = j == i + 1 || (i == 0 && j == n - 1);
            if adjacent {
                // The two edges share one vertex; they overlap only if they leave it
                // in the SAME direction (a fold-back spike).
                let (shared, p, q) = if j == i + 1 {
                    (points[j], points[i], points[(j + 1) % n])
                } else {
                    (points[0], points[1], points[n - 1])
                };
                let u = (p.0 - shared.0, p.1 - shared.1);
                let w = (q.0 - shared.0, q.1 - shared.1);
                let cross = u.0 * w.1 - u.1 * w.0;
                let dot = u.0 * w.0 + u.1 * w.1;
                if dot > 0.0 && cross.abs() <= 1e-9 * u.0.hypot(u.1) * w.0.hypot(w.1) {
                    return Err(format!(
                        "edges {} and {} of the {kind} fold back over each other \
                         (a zero-width spike at point {})",
                        name(i),
                        name(j),
                        if j == i + 1 { j } else { 0 }
                    ));
                }
                continue;
            }
            let (a, b) = edge(i);
            let (c, d) = edge(j);
            if segments_touch(a, b, c, d, area_eps) {
                return Err(format!(
                    "edges {} and {} of the {kind} cross or touch (the outline \
                     self-intersects; a profile must be one simple closed loop)",
                    name(i),
                    name(j)
                ));
            }
        }
    }

    if area2 < 0.0 {
        let mut out = Vec::with_capacity(n);
        out.push(points[0]);
        out.extend(points[1..].iter().rev().copied());
        Ok(out)
    } else {
        Ok(points.to_vec())
    }
}

/// Whether segments `a–b` and `c–d` cross or touch, with an orientation tolerance
/// `eps` (an area, like the cross products it bounds).
fn segments_touch(a: (f64, f64), b: (f64, f64), c: (f64, f64), d: (f64, f64), eps: f64) -> bool {
    let orient = |p: (f64, f64), q: (f64, f64), r: (f64, f64)| {
        (q.0 - p.0) * (r.1 - p.1) - (q.1 - p.1) * (r.0 - p.0)
    };
    // `p` (already ~collinear with `s–e`) lies within the segment's extent.
    let within = |s: (f64, f64), e: (f64, f64), p: (f64, f64)| {
        let len2 = (e.0 - s.0).powi(2) + (e.1 - s.1).powi(2);
        let t = ((p.0 - s.0) * (e.0 - s.0) + (p.1 - s.1) * (e.1 - s.1)) / len2;
        let slack = eps.sqrt() / len2.sqrt();
        (-slack..=1.0 + slack).contains(&t)
    };
    let d1 = orient(c, d, a);
    let d2 = orient(c, d, b);
    let d3 = orient(a, b, c);
    let d4 = orient(a, b, d);
    let opposite = |x: f64, y: f64| (x > eps && y < -eps) || (x < -eps && y > eps);
    if opposite(d1, d2) && opposite(d3, d4) {
        return true;
    }
    (d1.abs() <= eps && within(c, d, a))
        || (d2.abs() <= eps && within(c, d, b))
        || (d3.abs() <= eps && within(a, b, c))
        || (d4.abs() <= eps && within(a, b, d))
}

/// One explicitly rounded profile corner: the vertex `(x, y)` (mm) and its radius `r`.
pub type FilletCorner = (f64, f64, f64);

/// Decide the corners a `fillet_profile(base, radii)` rounds — THE single source of
/// truth used by the evaluator (`datum check` reports a misfit at the call) and by
/// lowering. Returns:
///  - `Ok(Some(corners))` — `(x, y, r)` per rounded corner when `base` is a
///    corner-addressable primitive (`polygon_profile` in authored order, `rect_profile`
///    CCW from the lower-left, `regular_profile` CCW from the `+Y` vertex). The FIT is
///    exact here: a corner whose two edges meet at angle `α` needs a setback
///    `t = r / tan(α/2)` along both edges, and every edge must hold the setbacks of
///    both its ends;
///  - `Ok(None)` — for an outline or offset/fillet result, a UNIFORM radius rounds
///    every non-tangent vertex the kernel finds (and the kernel reports a misfit).
///
/// Every rejection is `E0488`: a non-positive uniform / negative per-corner radius,
/// all-zero per-corner radii, a per-corner list whose length is not the corner count
/// (or on a base that is not corner-addressable), a positive radius on a collinear
/// (straight-through) vertex, an already-round base (`circle_profile`,
/// `rounded_rect_profile`, or an `offset_profile` chain of one that stays round —
/// [`round_offset_chain`]), no sharp corner at all, or a radius that does not fit.
/// A degenerate primitive base is its own `E0439` (from [`profile_polygon`]).
pub fn fillet_corners(
    design: &Design,
    base: ProfileId,
    radii: &crate::ir::FilletRadii,
    span: Span,
) -> Result<Option<Vec<FilletCorner>>, Diagnostic> {
    use crate::ir::FilletRadii;
    let fail = |m: String| Diagnostic::error(m, span).with_code("E0488");
    match radii {
        FilletRadii::Uniform(r) if r.value <= 0.0 => {
            return Err(fail(format!(
                "a fillet_profile radius must be positive (got {}mm)",
                r.value
            )));
        }
        FilletRadii::PerCorner(rs) => {
            if let Some(k) = rs.iter().position(|r| r.value < 0.0) {
                return Err(fail(format!(
                    "fillet_profile corner {k}'s radius is negative ({}mm); use 0mm to keep a \
                     corner sharp",
                    rs[k].value
                )));
            }
            if rs.iter().all(|r| r.value == 0.0) {
                return Err(fail(
                    "every fillet_profile corner radius is 0mm: nothing to round".to_string(),
                ));
            }
        }
        FilletRadii::Uniform(_) => {}
    }
    let profile = design.profiles.get(base.0).ok_or_else(|| {
        Diagnostic::error(
            format!("internal error: dangling profile id {}", base.0),
            span,
        )
        .with_code("E0439")
    })?;
    let corners: Vec<(f64, f64)> = match profile {
        Profile::Polygon { points } => points.iter().map(|(x, y)| (x.value, y.value)).collect(),
        Profile::Rect { .. } | Profile::Regular { .. } => profile_polygon(profile, span)?,
        Profile::Ellipse { .. } | Profile::Spline { .. } => {
            return Err(fail(
                "fillet_profile's base is a smooth closed curve with no sharp corners".into(),
            ));
        }
        Profile::Text(_) => return Err(crate::text::needs_one_outline("fillet_profile", span)),
        Profile::Outline { .. } => {
            if matches!(radii, FilletRadii::PerCorner(_)) {
                return Err(fail(
                    "fillet_profile on a line/arc outline or sector needs one uniform radius"
                        .into(),
                ));
            }
            return Ok(None);
        }
        Profile::Circle { .. } | Profile::RoundedRect { .. } => {
            return Err(fail(
                "fillet_profile's base is already round (a circle_profile / \
                 rounded_rect_profile has no sharp corner to fillet)"
                    .to_string(),
            ));
        }
        Profile::Offset { .. } | Profile::Fillet { .. } => {
            if let Some(what) = round_offset_chain(design, base) {
                return Err(fail(format!(
                    "fillet_profile's base is already round ({what}; no sharp corner to \
                     fillet)"
                )));
            }
            if matches!(radii, FilletRadii::PerCorner(_)) {
                return Err(fail(
                    "per-corner fillet_profile radii need a corner-addressable base \
                     (polygon_profile, rect_profile or regular_profile); this base is an \
                     offset/fillet result — give one radius for every sharp corner"
                        .to_string(),
                ));
            }
            return Ok(None);
        }
    };
    let n = corners.len();
    let rs: Vec<f64> = match radii {
        FilletRadii::Uniform(r) => vec![r.value; n],
        FilletRadii::PerCorner(rs) => {
            if rs.len() != n {
                return Err(fail(format!(
                    "fillet_profile got {} radii but its base profile has {n} corners \
                     (one radius per corner, in order; 0mm keeps a corner sharp)",
                    rs.len()
                )));
            }
            rs.iter().map(|r| r.value).collect()
        }
    };
    let uniform = matches!(radii, FilletRadii::Uniform(_));
    let mut setback = vec![0.0; n];
    let mut out = Vec::new();
    for k in 0..n {
        let r = rs[k];
        if r == 0.0 {
            continue;
        }
        let (p, v, q) = (corners[(k + n - 1) % n], corners[k], corners[(k + 1) % n]);
        let u = (p.0 - v.0, p.1 - v.1);
        let w = (q.0 - v.0, q.1 - v.1);
        // The angle between the two edges AT the vertex, in [0, π]. π = collinear.
        let alpha = (u.0 * w.1 - u.1 * w.0).abs().atan2(u.0 * w.0 + u.1 * w.1);
        if std::f64::consts::PI - alpha < 1e-9 {
            if uniform {
                continue;
            }
            return Err(fail(format!(
                "fillet_profile corner {k} is not a corner (its two edges are collinear); \
                 give it 0mm"
            )));
        }
        setback[k] = r / (alpha / 2.0).tan();
        out.push((v.0, v.1, r));
    }
    if out.is_empty() {
        return Err(fail(
            "fillet_profile's base has no sharp corner to round".to_string(),
        ));
    }
    for k in 0..n {
        let j = (k + 1) % n;
        let len = (corners[j].0 - corners[k].0).hypot(corners[j].1 - corners[k].1);
        if setback[k] + setback[j] > len * (1.0 + 1e-9) {
            return Err(fail(format!(
                "the fillet_profile radius does not fit: the rounds at corners {k} and {j} \
                 need {:.4}mm + {:.4}mm of their {:.4}mm edge — reduce the radius",
                setback[k], setback[j], len
            )));
        }
    }
    Ok(Some(out))
}

/// Whether the `offset_profile` chain `pid` is ALREADY ROUND — no sharp corner for a
/// `fillet_profile` to find — decided on the IR: `Some(what it is)` for an offset (of an
/// offset …) of a `circle_profile` (a concentric circle) or of a `rounded_rect_profile`
/// whose corner radius stays positive (each offset `d` turns the corner radius `ρ` into
/// `max(ρ + d, 0)`: an inward offset past the radius leaves sharp corners, an outward one
/// rounds them again). Only when every offset of the chain leaves a profile at all: an
/// inward offset that collapses it (a circle's radius, a rounded rectangle's half-width
/// down to `0`) is `None`, so the offset's own `E0487` surfaces at lowering, never a
/// misleading "already round". `None` — the kernel finds the corners — for any other base,
/// or a chain through a `fillet_profile`. Bounded by the arena size (a malformed cycle
/// cannot loop); the evaluator charges the walk to fuel ([`offset_chain_len`]).
fn round_offset_chain(design: &Design, pid: ProfileId) -> Option<&'static str> {
    let mut offsets = Vec::new();
    let mut cur = pid;
    for _ in 0..=design.profiles.len() {
        match design.profiles.get(cur.0)? {
            Profile::Offset { base, distance } => {
                offsets.push(distance.value);
                cur = *base;
            }
            Profile::Circle { d } => {
                // Innermost first: the radius after every offset stays positive.
                let mut rho = d.value / 2.0;
                for dd in offsets.iter().rev() {
                    rho += dd;
                    if rho.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater) {
                        return None;
                    }
                }
                return Some("an offset_profile of a circle_profile is a circle");
            }
            Profile::RoundedRect { w, h, r } => {
                let (mut half, mut rho) = (w.value.min(h.value) / 2.0, r.value);
                for dd in offsets.iter().rev() {
                    half += dd;
                    if half.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater) {
                        return None;
                    }
                    rho = (rho + dd).max(0.0);
                }
                return (rho > ROUNDED_RECT_MIN_SIDE).then_some(
                    "an offset_profile of a rounded_rect_profile keeps its corners round",
                );
            }
            _ => return None,
        }
    }
    None
}

/// How many `offset_profile` links a [`fillet_corners`] call on `pid` walks
/// ([`round_offset_chain`]): `0` for any other base, else the offsets down to the profile
/// the chain ends at (at most the arena size). The evaluator charges them to fuel, so
/// repeated fillets of one deep chain cannot outrun the budget.
pub fn offset_chain_len(design: &Design, pid: ProfileId) -> u64 {
    let mut n = 0u64;
    let mut cur = pid;
    for _ in 0..design.profiles.len() {
        match design.profiles.get(cur.0) {
            Some(Profile::Offset { base, .. }) => {
                n += 1;
                cur = *base;
            }
            _ => break,
        }
    }
    n
}

pub(crate) fn valid_trim([u0, u1, v0, v1]: [f64; 4]) -> bool {
    0.0 <= u0 && u0 < u1 && u1 <= 1.0 && 0.0 <= v0 && v0 < v1 && v1 <= 1.0
}

pub(crate) fn ellipse_radii(w: f64, h: f64, span: Span) -> Result<(f64, f64), Diagnostic> {
    finite_param(w, "ellipse_profile width", span)?;
    finite_param(h, "ellipse_profile height", span)?;
    if w <= 0.0 || h <= 0.0 {
        return Err(
            Diagnostic::error("ellipse_profile needs positive X and Y diameters", span)
                .with_code("E0439"),
        );
    }
    Ok((w / 2.0, h / 2.0))
}

fn ellipse_polygon(rx: f64, ry: f64) -> Vec<(f64, f64)> {
    (0..64)
        .map(|i| {
            let angle = std::f64::consts::TAU * f64::from(i) / 64.0;
            (rx * angle.cos(), ry * angle.sin())
        })
        .collect()
}

/// A `circle_profile`'s radius, its diameter validated: a non-finite or non-positive
/// diameter is `E0439` (a degenerate profile has no area).
fn circle_radius(d: f64, span: Span) -> Result<f64, Diagnostic> {
    finite_param(d, "circle_profile diameter", span)?;
    if d <= 0.0 {
        return Err(Diagnostic::error(
            "a profile's diameter must be positive (a degenerate profile has no area)",
            span,
        )
        .with_code("E0439"));
    }
    Ok(d / 2.0)
}

/// A `rounded_rect_profile`'s `(w, h, r)`, validated: a non-finite dimension is `E0408`, a
/// non-positive one or a corner radius that does not fit (`2r > w` or `2r > h`: the corners
/// would overlap) `E0439`.
fn rounded_rect_dims(w: f64, h: f64, r: f64, span: Span) -> Result<(f64, f64, f64), Diagnostic> {
    finite_param(w, "rounded_rect_profile width", span)?;
    finite_param(h, "rounded_rect_profile height", span)?;
    finite_param(r, "rounded_rect_profile corner radius", span)?;
    if w <= 0.0 || h <= 0.0 || r <= 0.0 {
        return Err(Diagnostic::error(
            "a profile's width, height and corner radius must be positive (a degenerate \
             profile has no area)",
            span,
        )
        .with_code("E0439"));
    }
    if 2.0 * r > w || 2.0 * r > h {
        return Err(Diagnostic::error(
            "a rounded_rect_profile's corner radius is too large for its width/height \
             (the rounded corners would overlap)",
            span,
        )
        .with_code("E0439"));
    }
    Ok((w, h, r))
}

/// The plain-`f64` points of an IR builder outline.
pub(crate) fn outline_points(vertices: &[crate::ir::OutlineVertex]) -> Vec<OutlinePoint> {
    vertices
        .iter()
        .map(|v| OutlinePoint {
            at: (v.at.0.value, v.at.1.value),
            arc_through: v.arc_through.as_ref().map(|(x, y)| (x.value, y.value)),
        })
        .collect()
}

/// Discretize a 2D [`Profile`] into a CLOSED polygon — a CCW list of `(x, y)` mm
/// vertices in the local `Z = 0` plane, centred on the origin, with the first point
/// NOT repeated (the backend closes the wire). This is the DETERMINISM-CRITICAL step
/// (§3): it lives here in `datum-core`, NOT the backend, so the same source yields
/// the same polygon across OCCT versions. Curved profiles are approximated with a
/// FIXED [`PROFILE_ARC_SEGMENTS`] count (never a kernel default) so the result is
/// reproducible. For a `circle_profile`, a `rounded_rect_profile` and a builder outline
/// this polygon is only the deterministic APPROXIMATION (validation, a backend without
/// arcs): their kernel
/// face is exact (`Lowerer::profile_face` → [`GeometryBackend::profile_outline`]).
///
/// Degeneracy is rejected with E0439 (mirroring the box E0422 positivity guard):
///  - any non-positive / non-finite dimension (`rect_profile(0mm, …)`),
///  - a `regular_profile` with `< 3` sides (a polygon needs at least a triangle) or
///    more than [`MAX_PROFILE_SIDES`] (the lowering runaway guard),
///  - a `rounded_rect_profile` whose corner radius does not fit (`2r > w` or `2r > h`).
pub fn profile_polygon(profile: &Profile, span: Span) -> Result<Vec<(f64, f64)>, Diagnostic> {
    let degenerate = |what: &str| {
        Diagnostic::error(
            format!("a profile's {what} must be positive (a degenerate profile has no area)"),
            span,
        )
        .with_code("E0439")
    };
    match profile {
        Profile::Rect { w, h } => {
            finite_param(w.value, "rect_profile width", span)?;
            finite_param(h.value, "rect_profile height", span)?;
            if w.value <= 0.0 || h.value <= 0.0 {
                return Err(degenerate("width and height"));
            }
            let (hw, hh) = (w.value / 2.0, h.value / 2.0);
            // CCW from the lower-left corner, centred on the origin.
            Ok(vec![(-hw, -hh), (hw, -hh), (hw, hh), (-hw, hh)])
        }
        Profile::Ellipse { w, h } => {
            let (rx, ry) = ellipse_radii(w.value, h.value, span)?;
            Ok(ellipse_polygon(rx, ry))
        }
        Profile::Spline { points } => {
            // Validate and orient the landmark loop. The geometry path interpolates
            // these landmarks with one periodic curve.
            let raw: Vec<_> = points.iter().map(|(x, y)| (x.value, y.value)).collect();
            landmark_polygon(&raw, "spline_profile")
                .map_err(|m| Diagnostic::error(m, span).with_code("E0486"))
        }
        // A circle's polygon is its deterministic approximation (the kernel face is the
        // EXACT circle — `Lowerer::profile_face` builds [`circle_outline`]).
        Profile::Circle { d } => {
            let r = circle_radius(d.value, span)?;
            outline_polygon(&circle_outline((0.0, 0.0), r)).map_err(|m| {
                Diagnostic::error(format!("internal error: invalid circle outline: {m}"), span)
                    .with_code("E0439")
            })
        }
        Profile::Regular { n, across_flats } => {
            finite_param(across_flats.value, "regular_profile across-flats", span)?;
            if across_flats.value <= 0.0 {
                return Err(degenerate("across-flats distance"));
            }
            // A polygon needs at least 3 sides; cap the side count so an untrusted
            // huge `n` cannot make this (non-fuel-limited) loop run away.
            if !n.value.is_finite() || n.value < 3.0 {
                return Err(Diagnostic::error(
                    "a regular_profile needs at least 3 sides (a polygon is a triangle or more)",
                    span,
                )
                .with_code("E0439"));
            }
            let sides = n.value.round() as u32;
            if sides > MAX_PROFILE_SIDES {
                return Err(Diagnostic::error(
                    format!(
                        "a regular_profile's side count ({sides}) exceeds the maximum of \
                         {MAX_PROFILE_SIDES} (use circle_profile for a near-circular section)"
                    ),
                    span,
                )
                .with_code("E0439"));
            }
            // `across_flats` is the inscribed-circle DIAMETER (flat-to-flat). The
            // circumradius is apothem / cos(π/sides); the apothem is across_flats/2.
            let apothem = across_flats.value / 2.0;
            let circumradius = apothem / (std::f64::consts::PI / sides as f64).cos();
            // Place a vertex pointing +Y (a flat at the bottom), CCW.
            let mut pts = Vec::with_capacity(sides as usize);
            let offset = std::f64::consts::FRAC_PI_2;
            for i in 0..sides {
                let theta = offset + std::f64::consts::TAU * (i as f64) / (sides as f64);
                pts.push((circumradius * theta.cos(), circumradius * theta.sin()));
            }
            Ok(pts)
        }
        // A rounded rectangle's polygon is its deterministic approximation (the kernel
        // face is the EXACT outline — `Lowerer::profile_face` builds
        // [`rounded_rect_outline`]).
        Profile::RoundedRect { w, h, r } => {
            let (w, h, r) = rounded_rect_dims(w.value, h.value, r.value, span)?;
            outline_polygon(&rounded_rect_outline(w, h, r)).map_err(|m| {
                Diagnostic::error(
                    format!("internal error: invalid rounded rectangle outline: {m}"),
                    span,
                )
                .with_code("E0439")
            })
        }
        Profile::Polygon { points } => {
            let raw: Vec<(f64, f64)> = points.iter().map(|(x, y)| (x.value, y.value)).collect();
            polygon_points(&raw).map_err(|m| {
                Diagnostic::error(format!("invalid polygon_profile: {m}"), span).with_code("E0486")
            })
        }
        // A builder outline's polygon is its deterministic approximation (the kernel
        // face is built from the exact arcs — `Lowerer::profile_face`).
        Profile::Outline { vertices } => outline_ccw(&outline_points(vertices))
            .and_then(|o| outline_polygon(&o))
            .map_err(|m| {
                Diagnostic::error(
                    format!("internal error: invalid builder outline: {m}"),
                    span,
                )
                .with_code("E0439")
            }),
        Profile::Text(_) => Err(crate::text::needs_one_outline("this operation", span)),
        // An offset/fillet is an OPERATION on a face, not a polygon: the lowerer walks
        // the chain in `Lowerer::profile_face` and only ever asks for a primitive here.
        Profile::Offset { .. } | Profile::Fillet { .. } => Err(Diagnostic::error(
            "internal error: an offset/fillet profile has no direct polygon",
            span,
        )
        .with_code("E0439")),
    }
}

/// The [`PathSpec`] datum's lowering hands the backend for a `helix_path` of `radius`
/// and `pitch` (mm) over `turns` turns: the exact helix and its fixed-resolution sampling,
/// what a replay of a sweep along a helix must build to be datum's own sweep.
pub fn helix_path_spec(radius: f64, pitch: f64, turns: f64) -> Result<PathSpec, Diagnostic> {
    let path = crate::ir::Path::Helix {
        radius: Quantity::mm(radius),
        pitch: Quantity::mm(pitch),
        turns: Quantity::count(turns),
    };
    path_wire(&path, Span::new(0, 0))
}

/// Discretize a sweep [`Path`] into a polyline of `(x, y, z)` mm points — the spine
/// wire a profile is dragged along. This is the DETERMINISM-CRITICAL step (§3): it
/// lives here in `datum-core`, NOT the backend, with a FIXED segment count (never a
/// kernel default), so the same source yields the same path wire across OCCT
/// versions. The path STARTS at the local origin (where the profile's `Z = 0`
/// section sits), so the swept solid begins at the profile plane; the backend
/// (`MakePipeShell`) orients the section along the spine automatically.
///
/// Degeneracy is rejected with E0440 (mirroring the revolve E0427/E0428 guards):
///  - `arc_path`: a non-positive/non-finite `radius`, or an `angle` outside
///    `(0, 2π]` (a non-positive arc sweeps nothing; beyond a full turn self-overlaps),
///  - `helix_path`: a non-positive/non-finite `radius`, `pitch`, or `turns`,
///  - a path whose segment count would exceed [`MAX_PATH_SEGMENTS`] (the lowering
///    runaway guard — a `helix_path(…, 1e9)` cannot make this loop hang).
fn path_wire(path: &crate::ir::Path, span: Span) -> Result<PathSpec, Diagnostic> {
    use crate::ir::Path;
    let degenerate = |what: &str| {
        Diagnostic::error(
            format!("a path's {what} must be positive (a degenerate path sweeps nothing)"),
            span,
        )
        .with_code("E0440")
    };
    match path {
        Path::Arc { radius, angle } => {
            finite_param(radius.value, "arc_path radius", span)?;
            finite_param(angle.value, "arc_path angle", span)?;
            if radius.value <= 0.0 {
                return Err(degenerate("radius"));
            }
            // The arc must sweep a real angle in (0, 2π]: ≤ 0 sweeps nothing; beyond a
            // full turn the spine would self-overlap (an invalid sweep). Mirrors the
            // revolve E0428 angle guard.
            if angle.value <= 0.0 || angle.value > std::f64::consts::TAU + 1e-9 {
                return Err(Diagnostic::error(
                    "an arc_path's angle must be greater than 0 and at most 2π (a full turn)",
                    span,
                )
                .with_code("E0440"));
            }
            // One segment per (1/quarter-turn) slice of the arc, with a fixed
            // resolution; at least 2 points (a segment). The arc lies in the X-Z plane,
            // starting at the origin heading +Z, curving toward +X (an elbow): centre
            // at (radius, 0, 0), position (radius·(1−cos t), 0, radius·sin t). The OCCT
            // backend builds an EXACT arc edge from `kind`; these points are the stub's
            // record + a fixed sampling.
            let quarters = angle.value / std::f64::consts::FRAC_PI_2;
            let segs = ((quarters * PATH_ARC_SEGMENTS_PER_QUARTER as f64).ceil() as u32).max(2);
            let r = radius.value;
            let mut pts = Vec::with_capacity(segs as usize + 1);
            for i in 0..=segs {
                let t = angle.value * (i as f64) / (segs as f64);
                pts.push((r * (1.0 - t.cos()), 0.0, r * t.sin()));
            }
            Ok(PathSpec {
                kind: PathSpecKind::Arc {
                    radius: r,
                    angle: angle.value,
                },
                points: pts,
            })
        }
        // A point path is never discretized here: `lower_sweep` hands it to the
        // backend's `sweep_point_path` before reaching this function.
        Path::Points { .. } => Err(Diagnostic::error(
            "internal error: a point path has no fixed-resolution wire (it is swept by \
             sweep_point_path)",
            span,
        )
        .with_code("E0440")),
        Path::Sub { .. } | Path::Segments { .. } => Err(Diagnostic::error(
            "a sub_path or segment_path can only be swept with `sweep` (one profile along it), \
             not with `sweep_sections`",
            span,
        )
        .with_code("E0520")),
        Path::Helix {
            radius,
            pitch,
            turns,
        } => {
            finite_param(radius.value, "helix_path radius", span)?;
            finite_param(pitch.value, "helix_path pitch", span)?;
            finite_param(turns.value, "helix_path turns", span)?;
            if radius.value <= 0.0 || pitch.value <= 0.0 || turns.value <= 0.0 {
                return Err(degenerate("radius, pitch and turns"));
            }
            // A helix about the +Z axis, starting at the origin and rising `pitch` per
            // turn for `turns` revolutions (a spring / thread). Position:
            // (radius·(cos θ − 1), radius·sin θ, pitch·θ/2π), θ ∈ [0, turns·2π].
            // BOUND the segment count: `turns` is untrusted and drives this loop, and
            // lowering is not fuel-limited (E0440 runaway guard, like MAX_PROFILE_SIDES).
            // The OCCT backend builds an EXACT B-spline through these fixed-resolution
            // sample points (a helix is not a single OCCT edge primitive, but its
            // fixed sampling is deterministic).
            let total_segs = (turns.value * PATH_ARC_SEGMENTS_PER_QUARTER as f64 * 4.0).ceil();
            if !total_segs.is_finite() || total_segs > MAX_PATH_SEGMENTS as f64 {
                return Err(Diagnostic::error(
                    format!(
                        "a helix_path's segment count exceeds the maximum of {MAX_PATH_SEGMENTS} \
                         (too many turns — split the helix or reduce `turns`)"
                    ),
                    span,
                )
                .with_code("E0440"));
            }
            let segs = (total_segs as u32).max(2);
            let r = radius.value;
            let rise = pitch.value / std::f64::consts::TAU;
            let theta_max = turns.value * std::f64::consts::TAU;
            let mut pts = Vec::with_capacity(segs as usize + 1);
            for i in 0..=segs {
                let theta = theta_max * (i as f64) / (segs as f64);
                pts.push((r * (theta.cos() - 1.0), r * theta.sin(), rise * theta));
            }
            Ok(PathSpec {
                kind: PathSpecKind::Helix {
                    radius: r,
                    pitch: pitch.value,
                    turns: turns.value,
                },
                points: pts,
            })
        }
    }
}

/// The fixed ε (mm) used to ROUND a face centroid into the canonical tie-break key
/// of the §3 determinism contract. It is chosen WELL ABOVE OCCT's meshing/centroid
/// jitter (sub-micron) yet far below any real feature size, so two OCCT builds that
/// emit the same faces in a different order round to the SAME canonical key and
/// therefore sort to the same canonical sequence — the single line that makes the
/// whole tag scheme OCCT-version-stable (§3, design risk #2). `1e-6` mm = 1 nm.
pub const FACE_KEY_EPS: f64 = 1e-6;

/// Round a point to the canonical tie-break grid (§3): quantize each coordinate to
/// [`FACE_KEY_EPS`] so re-evaluation / OCCT-version jitter below ε collapses to the
/// SAME integer key. Used both to CANONICALLY ORDER resolved faces and to
/// deduplicate them — so the same source always names the same faces, in the same
/// order, across kernels.
fn canonical_point(p: (f64, f64, f64)) -> (i64, i64, i64) {
    let q = |v: f64| (v / FACE_KEY_EPS).round() as i64;
    (q(p.0), q(p.1), q(p.2))
}

/// Build the E0449 "illegal in-place edit of an imported solid" diagnostic (Pillar 5
/// §2.1, §4.6). An `import_geometry` solid is a FOREIGN, already-manufactured B-rep
/// with NO construction history, so it exposes only the universal `all` tag (and,
/// from Phase 3, the `mate_*` tags) — never a named box edge/face tag it never built.
/// Using it as the base of a tagged in-place editor (selective `fillet_edges` /
/// `chamfer_edges`, or `shell`) that references such a tag is rejected HERE with a
/// clear "you cannot edit a bought part's construction history" message — never the
/// generic zero-match E0434 (which would read as "wrong tag" rather than "wrong
/// operand"). `is_edge` selects the edge vs face wording; `tag` is the offending
/// construction tag (already prefix-stripped). The legal moves are spelled out so the
/// fix is obvious: a boolean (`union`/`bore_hole`) makes a NEW derived solid, and the
/// all-edges `fillet`/`chamfer` (or `.edge_all`) round the whole foreign part.
fn imported_in_place_edit_error(tag: &str, is_edge: bool, span: Span) -> Diagnostic {
    let (kind, sub, allset) = if is_edge {
        ("edge", "edge", "edge_all")
    } else {
        ("face", "face", "face_all")
    };
    Diagnostic::error(
        format!(
            "`.{sub}_{tag}` names a construction {kind} of an IMPORTED solid, but an imported \
             solid is a foreign, already-manufactured part with no construction history to \
             reference — you cannot edit a bought part in place. Derive a NEW solid instead: \
             boolean it (`union`/`bore_hole`/`cut`) or round its whole body with the all-edges \
             `fillet`/`chamfer` (or `.{allset}`)."
        ),
        span,
    )
    .with_code("E0449")
}

/// Resolve a `box`-face construction TAG to its concrete [`FaceKey`]s — THE §3
/// canonical resolution rule, owned by `datum-core` (never OCCT, never `TopExp`
/// order). Given the box's extents `(dx, dy, dz)` (one corner at the origin, so the
/// box spans `[0,dx]×[0,dy]×[0,dz]`), it returns each named planar face as its
/// outward normal + centroid, CANONICALLY ORDERED by the §3 tie-break key
/// `(centroid.z, centroid.y, centroid.x, area)` rounded to [`FACE_KEY_EPS`]. The
/// catalog (§5) is: `top` `bottom` `xmin` `xmax` `ymin` `ymax`, plus the universal
/// `all` (every face). An UNKNOWN tag, or a non-box base (`extents == None`), yields
/// the EMPTY set — which the caller turns into E0434 (a zero-match tag is never a
/// silent empty set).
///
/// Determinism is STRUCTURAL: this function depends ONLY on the IR extents and the
/// tag string, so the same source yields the same keys on every machine and every
/// OCCT version. The kernel's face order never enters.
pub fn resolve_box_face_tag(extents: Option<(f64, f64, f64)>, tag: &str) -> Vec<FaceKey> {
    /// One entry of the box face-tag catalog (§5): the tag name, the face key
    /// (centroid + outward normal), and the face area (the last §3 tie-break term).
    struct CatalogFace {
        name: &'static str,
        key: FaceKey,
        area: f64,
    }
    let Some((dx, dy, dz)) = extents else {
        return Vec::new();
    };
    let face = |name, point, normal, area| CatalogFace {
        name,
        key: FaceKey { point, normal },
        area,
    };
    // The six planar faces of the origin-cornered box. Built in a FIXED order; the
    // canonical sort below makes the RESULT order independent of this order.
    let faces = [
        face(
            "bottom",
            (dx / 2.0, dy / 2.0, 0.0),
            (0.0, 0.0, -1.0),
            dx * dy,
        ),
        face("top", (dx / 2.0, dy / 2.0, dz), (0.0, 0.0, 1.0), dx * dy),
        face("xmin", (0.0, dy / 2.0, dz / 2.0), (-1.0, 0.0, 0.0), dy * dz),
        face("xmax", (dx, dy / 2.0, dz / 2.0), (1.0, 0.0, 0.0), dy * dz),
        face("ymin", (dx / 2.0, 0.0, dz / 2.0), (0.0, -1.0, 0.0), dx * dz),
        face("ymax", (dx / 2.0, dy, dz / 2.0), (0.0, 1.0, 0.0), dx * dz),
    ];
    let mut selected: Vec<CatalogFace> = faces
        .into_iter()
        .filter(|f| tag == "all" || tag == f.name)
        .collect();
    // CANONICAL TIE-BREAK (§3): sort by (centroid.z, centroid.y, centroid.x, area),
    // each rounded to FACE_KEY_EPS so ε-equal faces order identically across kernels.
    // This is the load-bearing line — never the kernel's iteration order.
    let r = |v: f64| (v / FACE_KEY_EPS).round() as i64;
    selected.sort_by_key(|f| {
        let (x, y, z) = f.key.point;
        (r(z), r(y), r(x), r(f.area))
    });
    selected.into_iter().map(|f| f.key).collect()
}

/// One edge of the box edge catalog (§5): its midpoint key (an [`EdgeKey`]), the set
/// of FACE tags that border it (an edge is the intersection of two faces), and which
/// edge GROUP tags it belongs to. Used by both [`resolve_box_edge_tag`] (tag → edges)
/// and [`resolve_box_edge_between`] (two faces → the shared edge).
struct CatalogEdge {
    key: EdgeKey,
    /// The face tags this edge borders (exactly two, e.g. `top` + `xmin`).
    bordering_faces: [&'static str; 2],
    /// The edge group tags this edge belongs to (e.g. `top`, plus `all`).
    groups: &'static [&'static str],
}

/// Build the 12-edge catalog of an origin-cornered box spanning `[0,dx]×[0,dy]×[0,dz]`.
/// Each edge records its midpoint + length, the two faces it borders, and its group
/// tags (`top` = the 4 top-rim edges at `z = dz`, `bottom` = the 4 at `z = 0`,
/// `vertical` = the 4 uprights along `+Z`, `all` = every edge). This is the SINGLE
/// source of truth the tag and `edge_between` resolvers both read, so they cannot
/// disagree.
fn box_edge_catalog(dx: f64, dy: f64, dz: f64) -> Vec<CatalogEdge> {
    const TOP: &[&str] = &["top", "all"];
    const BOTTOM: &[&str] = &["bottom", "all"];
    const VERTICAL: &[&str] = &["vertical", "all"];
    let edge =
        |point: (f64, f64, f64), length: f64, faces: [&'static str; 2], groups| CatalogEdge {
            key: EdgeKey { point, length },
            bordering_faces: faces,
            groups,
        };
    vec![
        // --- 4 bottom-rim edges (z = 0) ---
        edge((dx / 2.0, 0.0, 0.0), dx, ["bottom", "ymin"], BOTTOM), // along X at y=0
        edge((dx / 2.0, dy, 0.0), dx, ["bottom", "ymax"], BOTTOM),  // along X at y=dy
        edge((0.0, dy / 2.0, 0.0), dy, ["bottom", "xmin"], BOTTOM), // along Y at x=0
        edge((dx, dy / 2.0, 0.0), dy, ["bottom", "xmax"], BOTTOM),  // along Y at x=dx
        // --- 4 top-rim edges (z = dz) ---
        edge((dx / 2.0, 0.0, dz), dx, ["top", "ymin"], TOP), // along X at y=0
        edge((dx / 2.0, dy, dz), dx, ["top", "ymax"], TOP),  // along X at y=dy
        edge((0.0, dy / 2.0, dz), dy, ["top", "xmin"], TOP), // along Y at x=0
        edge((dx, dy / 2.0, dz), dy, ["top", "xmax"], TOP),  // along Y at x=dx
        // --- 4 vertical edges (along Z) at the 4 (x, y) corners ---
        edge((0.0, 0.0, dz / 2.0), dz, ["xmin", "ymin"], VERTICAL),
        edge((dx, 0.0, dz / 2.0), dz, ["xmax", "ymin"], VERTICAL),
        edge((0.0, dy, dz / 2.0), dz, ["xmin", "ymax"], VERTICAL),
        edge((dx, dy, dz / 2.0), dz, ["xmax", "ymax"], VERTICAL),
    ]
}

/// Sort resolved edge keys by the §3 canonical tie-break — lexicographic on
/// `(midpoint.z, midpoint.y, midpoint.x, length)`, each rounded to [`FACE_KEY_EPS`] —
/// so ε-equal edges order identically across kernels. This is the load-bearing line
/// that makes edge selection OCCT-version-stable; NEVER the kernel's iteration order.
fn canonical_sort_edges(edges: &mut [EdgeKey]) {
    let r = |v: f64| (v / FACE_KEY_EPS).round() as i64;
    edges.sort_by_key(|e| {
        let (x, y, z) = e.point;
        (r(z), r(y), r(x), r(e.length))
    });
}

/// Resolve a `box`-edge construction TAG to its concrete [`EdgeKey`]s — THE §3
/// canonical resolution rule for EDGES, owned by `datum-core` (never OCCT, never
/// `TopExp` order). Given the box's extents `(dx, dy, dz)`, it returns each named
/// edge as its midpoint + length, CANONICALLY ORDERED by the §3 tie-break key
/// `(midpoint.z, midpoint.y, midpoint.x, length)` rounded to [`FACE_KEY_EPS`]. The
/// catalog (§5) is: `top` (4 top-rim) `bottom` (4 bottom-rim) `vertical` (4 uprights)
/// `all` (all 12). An UNKNOWN tag, or a non-box base (`extents == None`), yields the
/// EMPTY set — which the caller turns into E0434 (a zero-match tag is never a silent
/// empty set).
///
/// Determinism is STRUCTURAL: this depends ONLY on the IR extents and the tag string,
/// so the same source yields the same keys on every machine and every OCCT version.
pub fn resolve_box_edge_tag(extents: Option<(f64, f64, f64)>, tag: &str) -> Vec<EdgeKey> {
    let Some((dx, dy, dz)) = extents else {
        return Vec::new();
    };
    // A derived `edge_between(faceA, faceB)` tag (Approach C) is resolved by the
    // dedicated function, which finds the unique shared edge.
    if let Some(rest) = tag.strip_prefix("between:") {
        if let Some((a, b)) = rest.split_once(',') {
            // edge_between returns the shared edge(s); on success its result is already
            // canonical. (The E0444 ambiguity check is in resolve_box_edge_between; for
            // the tag-resolution path we just return whatever it finds, and the
            // zero-match becomes E0434 like any other empty resolution.)
            return resolve_box_edge_between(extents, a, b).unwrap_or_default();
        }
        return Vec::new();
    }
    let mut selected: Vec<EdgeKey> = box_edge_catalog(dx, dy, dz)
        .into_iter()
        .filter(|e| e.groups.contains(&tag))
        .map(|e| e.key)
        .collect();
    canonical_sort_edges(&mut selected);
    selected
}

/// Resolve `edge_between(face_a, face_b)` (Approach C) to the box edge(s) shared by
/// the two named FACES — the §3 canonical rule for the derived edge reference. An
/// edge borders a face when that face's tag is in the edge's `bordering_faces`; the
/// shared edge is the one bordering BOTH. Returns the matching edge keys
/// (canonically ordered), or `None` if the two faces share ZERO or MORE THAN ONE edge
/// (the ambiguous/empty case the caller maps to E0444). A non-box base yields `None`.
pub fn resolve_box_edge_between(
    extents: Option<(f64, f64, f64)>,
    face_a: &str,
    face_b: &str,
) -> Option<Vec<EdgeKey>> {
    let (dx, dy, dz) = extents?;
    let mut shared: Vec<EdgeKey> = box_edge_catalog(dx, dy, dz)
        .into_iter()
        .filter(|e| e.bordering_faces.contains(&face_a) && e.bordering_faces.contains(&face_b))
        .map(|e| e.key)
        .collect();
    canonical_sort_edges(&mut shared);
    // Exactly one shared edge is the well-defined case. Zero (e.g. two opposite faces
    // like top/bottom) or more than one is ambiguous/empty → the caller raises E0444.
    if shared.len() == 1 {
        Some(shared)
    } else {
        None
    }
}

/// Whether a 3×3 rotation matrix is (within a tight tolerance) the identity. The
/// connector-derived solver only ever produces pure-translation placements in the
/// current surface, so this should always hold; lowering rejects a non-identity
/// rotation explicitly rather than silently dropping it (the backend trait has no
/// `rotate`). Tolerance, never exact float `==`.
/// If `rot` is a pure rotation about the Z axis, return its angle (radians);
/// otherwise `None`. The identity returns `Some(0.0)`. A general (out-of-plane) 3D
/// rotation returns `None` — the backend can only apply a Z rotation (gear phasing).
fn z_rotation_angle(rot: &[[f64; 3]; 3]) -> Option<f64> {
    const EPS: f64 = 1e-9;
    // The Z basis vector must be unchanged (no tilt out of the XY plane).
    let z_fixed = (rot[2][2] - 1.0).abs() < EPS
        && rot[0][2].abs() < EPS
        && rot[1][2].abs() < EPS
        && rot[2][0].abs() < EPS
        && rot[2][1].abs() < EPS;
    if !z_fixed {
        return None;
    }
    // The top-left 2×2 must be a proper rotation [[c, -s], [s, c]].
    let (c, s) = (rot[0][0], rot[1][0]);
    if (rot[1][1] - c).abs() > EPS
        || (rot[0][1] + s).abs() > EPS
        || (c * c + s * s - 1.0).abs() > EPS
    {
        return None;
    }
    Some(s.atan2(c))
}

/// Lower an evaluated [`Design`] into a single backend [`Handle`], issuing the
/// geometry calls that build the part / assembly.
///
/// Walks the IR shape graph from the assembly *root* (the last shape that no
/// other shape consumes as an input — the entry-point's return value) and maps
/// each [`ShapeKind`] to backend calls, computing part placements:
///
///  - [`ShapeKind::Cylinder`] -> [`GeometryBackend::cylinder`].
///  - [`ShapeKind::BoreHole`] -> [`GeometryBackend::cut`] of a smaller coaxial
///    cylinder out of the blank (a tube). The cutter is as tall as the blank
///    plus a small margin so it punches cleanly through both faces.
///  - [`ShapeKind::Cut`] -> [`GeometryBackend::cut`] (`base − tool`): the tool
///    solid (`inputs[1]`) subtracted from the base solid (`inputs[0]`), the same
///    kernel op `bore_hole` drives. A cut that removes ALL material is E0467; a cut
///    that removes NOTHING (a no-op) is E0468.
///  - [`ShapeKind::Fuse`] -> a folded [`GeometryBackend::fuse`] of its placed
///    inputs into ONE welded solid (a single connected body), distinct from
///    `union`'s connector-derived member placement. A degenerate fuse (fewer than
///    two solids / a null result) is E0480.
///  - [`ShapeKind::Union`] -> [`GeometryBackend::compound`] of its placed inputs.
///    Each member is placed by the CONNECTOR-DERIVED solve
///    ([`crate::assembly::build_graph`] + [`crate::assembly::solve`]) — the
///    authoritative positioner — not a local heuristic: a gear-mesh union sits its
///    mated gear at the derived `center_distance = module*(z1+z2)/2`, a bolted/face
///    mate stacks the part flush along the shared axis, all read from the IR. A
///    compound (not a boolean fuse) is used because the members stay SEPARABLE for
///    multi-body export (many bodies) — to weld overlapping solids into ONE cuttable
///    body use [`ShapeKind::Fuse`] instead.
///  - [`ShapeKind::Axis`] is a construction datum, not geometry — it lowers to
///    nothing (an axis handle is never produced).
///
/// Returns the root [`Handle`], or one or more [`Diagnostic`]s on failure. Every
/// failure path (an unsupported shape, an axis used as a solid, a kernel error)
/// is a localized diagnostic — never a panic.
pub fn lower(
    design: &Design,
    backend: &mut impl GeometryBackend,
) -> Result<Handle, Vec<Diagnostic>> {
    lower_with_placements(design, backend).map(|(root, _)| root)
}

/// The placed backend handle of each top-level assembly member, by the IR
/// [`ShapeId`] the member was built from.
///
/// When the assembly root is a `union`, lowering places each member at the
/// connector-derived solved transform (the meshed gear at its center distance, a
/// bolted/face mate stacked flush along the shared axis), via
/// [`crate::assembly::solve`] — not a local `+X` heuristic. [`Placements`] records
/// the *placed* handle for each such member so a post-build measurement (the M2
/// discharge engine) can measure parts in their assembled positions, not at the
/// origin. Insertion-ordered for determinism (never a `HashMap`).
pub type Placements = Vec<(ShapeId, Handle)>;

/// The shared build products of ONE `insertion_channel` node — produced by the same
/// `channel_build` derivation the lowering uses, so the build-time channel check
/// ([`crate::channel`]) verifies EXACTLY the geometry the lowering carved (no second,
/// drift-prone copy of the seat/axis math).
///
/// The lowering takes only [`ChannelBuild::carved`]; the check uses all four: it sweeps
/// the [`ChannelBuild::seated_insert`] along [`ChannelBuild::axis`] from
/// [`ChannelBuild::retraction`] mm back down to the seat against the carved body
/// (path clearance), and measures the seated-insert/carved-body overlap at the seat.
#[derive(Clone, Copy, Debug)]
pub struct ChannelBuild {
    /// The carved base body (`cut(base, swept-insert)`) — the channel itself. This is
    /// the handle the lowering returns.
    pub carved: Handle,
    /// The insert seated in its final pose (rotated onto the entry normal, sunk to the
    /// seat depth), the body the check sweeps along the insertion axis.
    pub seated_insert: Handle,
    /// The UNIT insertion–withdrawal axis (the entry face's outward normal `d`): the
    /// insert is withdrawn along `+axis` and inserted along `−axis`.
    pub axis: [f64; 3],
    /// How far back along `axis` (mm) the seated insert starts FULLY CLEAR of the carved
    /// body — the insert's own axial extent along `axis` plus the seat depth — so the
    /// path sweep covers the entire approach down to the seat.
    pub retraction: f64,
}

/// Build the [`ChannelBuild`] for ONE [`ShapeKind::InsertionChannel`] shape, lowering
/// its base + insert with `backend` and running the SAME `channel_build` derivation the
/// lowering uses. The build-time channel check ([`crate::channel`]) calls this per
/// channel node so it verifies exactly the geometry the lowering carved.
///
/// Returns a localized diagnostic (the same E-codes the lowering raises) if `root` is
/// not an `insertion_channel`, or its geometry could not be built. Generic over any
/// [`GeometryBackend`]; with the dependency-free [`crate::geom::StubBackend`] the
/// kernel ops error and the build fails — the check then reports the channel
/// indeterminate (never a silent pass).
pub fn build_channel(
    design: &Design,
    backend: &mut impl GeometryBackend,
    root: ShapeId,
) -> Result<ChannelBuild, Diagnostic> {
    let shape = design.shapes.get(root.0).ok_or_else(|| {
        Diagnostic::error(
            format!("internal error: dangling channel shape id {}", root.0),
            Span::new(0, 0),
        )
        .with_code("E0402")
    })?;
    let ShapeKind::InsertionChannel {
        entry,
        clearance,
        mate,
        depth,
        through,
    } = &shape.kind
    else {
        return Err(Diagnostic::error(
            "internal error: build_channel called on a non-channel shape",
            shape.span,
        )
        .with_code("E0402"));
    };
    let mut lowerer = Lowerer::new(design, backend);
    lowerer.channel_build(
        shape,
        entry,
        clearance.clone(),
        *mate,
        depth.value,
        *through,
        shape.span,
    )
}

/// EXPLODE an emitted [`ShapeKind::ImportedAssembly`] deliverable into its N DISTINCT,
/// NON-FUSED member handles — the assembly-motion inference entry point (M4).
///
/// `root` must be the [`ShapeId`] of an `ImportedAssembly` leaf (e.g. the shape an
/// `emit asm;` recorded for an `import_assembly asm "…";` binding). The members come back
/// in the backend's STABLE CANONICAL order (centroid, then volume) — the SAME order the
/// compound export/round-trip uses — never `TopExp` order, so the inference is
/// deterministic across OCCT versions / re-exports. This is the ONLY place the asset file is
/// read (the no-I/O-in-eval rule), reusing `import_assembly`'s exact read gate
/// (E0402/E0445/E0448/E0457/E0458/E0466).
///
/// Returns a localized diagnostic if `root` is not an `ImportedAssembly` shape, or its asset
/// cannot be read / exploded. Generic over any [`GeometryBackend`]; with the dependency-free
/// [`StubBackend`] the explode errors (it cannot open a file), so the inference is
/// Indeterminate — never a fabricated member set.
pub fn explode_imported_assembly(
    design: &Design,
    backend: &mut impl GeometryBackend,
    root: ShapeId,
) -> Result<Vec<Handle>, Diagnostic> {
    let shape = design.shapes.get(root.0).ok_or_else(|| {
        Diagnostic::error(
            format!("internal error: dangling assembly shape id {}", root.0),
            Span::new(0, 0),
        )
        .with_code("E0402")
    })?;
    let ShapeKind::ImportedAssembly { asset } = shape.kind else {
        return Err(Diagnostic::error(
            "the emitted deliverable is not an `import_assembly` — assembly-motion inference \
             (`robot-plan --infer`) needs a multi-body imported assembly to infer the motion from",
            shape.span,
        )
        .with_code("E0402"));
    };
    let mut lowerer = Lowerer::new(design, backend);
    let (members, _) = lowerer.explode_assembly_members(asset, shape.span)?;
    Ok(members)
}

/// Look up the placed handle recorded for `id` in a [`Placements`] list. Linear
/// scan over the (small) member list; returns the FIRST match in insertion order
/// (deterministic).
pub fn placement_of(placements: &Placements, id: ShapeId) -> Option<Handle> {
    placements
        .iter()
        .find(|(sid, _)| *sid == id)
        .map(|(_, h)| *h)
}

/// Lower the design and ALSO return the [`Placements`] of its top-level assembly
/// members (their placed handles). Used by the discharge engine, which needs each
/// referenced part's geometry in its assembled position; ordinary export uses
/// [`lower`], which discards the placement map.
///
/// Like every lowering it also records which node each shape it made is the result of, so
/// that [`face_origins`] can name the node behind any face: of the returned root (asked as
/// the design's root) and of each placed member (asked as the member's shape). The record
/// covers shapes copied by the memos, read from the geometry cache and lowered by workers,
/// and it lasts as long as the backend keeps the shape.
pub fn lower_with_placements(
    design: &Design,
    backend: &mut impl GeometryBackend,
) -> Result<(Handle, Placements), Vec<Diagnostic>> {
    lower_with_placements_with_warnings(design, backend).map(|l| (l.handle, l.placements))
}

/// The [`origin::FaceOrigin`] of every face of `h`, by face ordinal
/// ([`display::DisplayMesh::tri_face`] uses the same ordinals). `h` is what lowering `root`
/// gave, as it is or moved rigidly ([`GeometryBackend::locate`] and the like keep faces).
///
/// Nothing is missing and nothing is guessed: a face whose maker is not known for certain (an
/// imported body, a backend without face history, an `h` that `root` does not explain) ends
/// at the node it is known for, with [`origin::FaceOrigin::exact`] false.
pub fn face_origins(
    design: &Design,
    backend: &mut impl GeometryBackend,
    root: ShapeId,
    h: Handle,
) -> GeometryResult<Vec<origin::FaceOrigin>> {
    if let Some(table) = origin::table_of(design, backend, root, h)? {
        return Ok(table.resolve(design, root));
    }
    let faces = backend.face_count(h)?;
    Ok(vec![origin::FaceOrigin::approximate(root); faces])
}

/// The environment variable that switches the [`LoweringMemo`] off (`off` / `0` / `false`
/// / `no`, case-insensitive): every lowering then builds its design again. Results are
/// identical either way; only the kernel time differs. Read when a backend creates its
/// memo ([`LoweringMemo::default`]) — never by the evaluator.
pub const LOWERING_MEMO_ENV: &str = "DATUM_LOWERING_MEMO";

/// A backend's memo of lowerings keyed by design value and deliverable root, each with
/// the arena mark right after its lowering. An entry is served only while that mark is
/// live ([`GeometryBackend::arena_mark_live`]), i.e. its shapes are all still there — so
/// the checks of one `datum assembly` that share a backend lower their view once. Their
/// face origins are served with them: the record of both is the backend's, by handle. At most
/// [`CAPACITY`](Self::CAPACITY) designs are kept (the oldest stored goes first). Off when
/// [`LOWERING_MEMO_ENV`] says so.
pub struct LoweringMemo {
    enabled: bool,
    entries: Vec<(Design, Option<ShapeId>, ArenaMark, Lowered)>,
}

impl Default for LoweringMemo {
    /// The memo a backend creates: on unless [`LOWERING_MEMO_ENV`] switches it off
    /// ([`LoweringMemo::from_env`]).
    fn default() -> Self {
        LoweringMemo::from_env()
    }
}

impl LoweringMemo {
    /// How many designs one memo keeps (the oldest goes first).
    pub const CAPACITY: usize = 4;

    /// An empty memo, on or off (off: nothing is kept, every lowering builds).
    pub fn new(enabled: bool) -> Self {
        LoweringMemo {
            enabled,
            entries: Vec::new(),
        }
    }

    /// An empty memo that is ON unless [`LOWERING_MEMO_ENV`] says `off` / `0` / `false` /
    /// `no` (case-insensitive).
    pub fn from_env() -> Self {
        LoweringMemo::from_env_value(std::env::var(LOWERING_MEMO_ENV).ok().as_deref())
    }

    /// [`from_env`](Self::from_env) for an explicit [`LOWERING_MEMO_ENV`] value (`None` =
    /// unset).
    pub fn from_env_value(value: Option<&str>) -> Self {
        LoweringMemo::new(memo::env_enables(value))
    }

    /// Whether the lowering consults this memo.
    pub fn enabled(&self) -> bool {
        self.enabled
    }

    /// How many designs the memo holds.
    pub fn len(&self) -> usize {
        self.entries.len()
    }

    /// Whether the memo holds no design.
    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    /// The lowering kept for `design` (or one equal to it) and the shapes it was made from.
    fn find(
        &self,
        design: &Design,
        root: Option<ShapeId>,
    ) -> Option<(ArenaMark, Lowered, crate::ir::ShapesId)> {
        if !self.enabled {
            return None;
        }
        self.entries
            .iter()
            .find(|(d, r, _, _)| *r == root && d == design)
            .map(|(d, _, m, l)| (*m, l.clone(), d.shapes.identity()))
    }

    fn store(
        &mut self,
        design: &Design,
        root: Option<ShapeId>,
        mark: ArenaMark,
        lowered: &Lowered,
    ) {
        if !self.enabled {
            return;
        }
        self.entries
            .retain(|(d, r, _, _)| *r != root || d != design);
        if self.entries.len() >= Self::CAPACITY {
            self.entries.remove(0);
        }
        self.entries
            .push((design.clone(), root, mark, lowered.clone()));
    }
}

#[cfg(test)]
mod lowering_memo_tests {
    use super::*;

    /// The stub backend with a [`LoweringMemo`] (the stub itself has none, so every other
    /// test keeps its historical call sequence), counting the boxes it builds. Its marks are
    /// live exactly when the stub's `arena_truncate` would accept them (no truncate has
    /// released any part of the prefix they name).
    struct MemoStub {
        inner: StubBackend,
        memo: LoweringMemo,
        boxes: usize,
        /// `Some`: a geometry cache that lists the keys it is given and serves none.
        stored: Option<Vec<memo::GeomDigest>>,
        /// What `import_step` says the bytes it read hash to (`None`: the stub's own hash).
        read: Option<String>,
    }

    impl MemoStub {
        fn new(memo: LoweringMemo) -> Self {
            MemoStub {
                inner: StubBackend::new(),
                memo,
                boxes: 0,
                stored: None,
                read: None,
            }
        }
    }

    impl GeometryBackend for MemoStub {
        fn cylinder(&mut self, diameter: f64, height: f64) -> GeometryResult<Handle> {
            self.inner.cylinder(diameter, height)
        }
        fn cone(&mut self, base: f64, top: f64, height: f64) -> GeometryResult<Handle> {
            self.inner.cone(base, top, height)
        }
        fn box3(&mut self, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
            self.boxes += 1;
            self.inner.box3(dx, dy, dz)
        }
        fn import_step(&mut self, path: &std::path::Path) -> GeometryResult<(Handle, String)> {
            let (h, hash) = self.inner.import_step(path)?;
            Ok((h, self.read.clone().unwrap_or(hash)))
        }
        fn geom_cache_enabled(&self) -> bool {
            self.stored.is_some()
        }
        fn geom_cache_min_build(&self) -> std::time::Duration {
            std::time::Duration::ZERO
        }
        fn geom_cache_store(&mut self, key: &memo::GeomDigest, _h: Handle) {
            self.stored.iter_mut().for_each(|keys| keys.push(*key));
        }
        fn cut(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
            self.inner.cut(a, b)
        }
        fn fuse(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
            self.inner.fuse(a, b)
        }
        fn translate(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
            self.inner.translate(h, dx, dy, dz)
        }
        fn compound(&mut self, parts: &[Handle]) -> GeometryResult<Handle> {
            self.inner.compound(parts)
        }
        fn distance(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
            self.inner.distance(a, b)
        }
        fn common_volume(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
            self.inner.common_volume(a, b)
        }
        fn volume(&mut self, h: Handle) -> GeometryResult<f64> {
            self.inner.volume(h)
        }
        fn bounding_extent(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> GeometryResult<f64> {
            self.inner.bounding_extent(h, dx, dy, dz)
        }
        fn write_step(&mut self, h: Handle, path: &std::path::Path) -> GeometryResult<()> {
            self.inner.write_step(h, path)
        }
        fn write_stl(
            &mut self,
            h: Handle,
            path: &std::path::Path,
            d: f64,
        ) -> GeometryResult<usize> {
            self.inner.write_stl(h, path, d)
        }
        fn arena_mark(&self) -> ArenaMark {
            self.inner.arena_mark()
        }
        fn arena_truncate(&mut self, mark: ArenaMark) -> GeometryResult<()> {
            self.inner.arena_truncate(mark)
        }
        fn arena_len(&self) -> Option<usize> {
            self.inner.arena_len()
        }
        fn lowering_memo(&mut self) -> Option<&mut LoweringMemo> {
            Some(&mut self.memo)
        }
        fn arena_mark_live(&self, mark: ArenaMark) -> bool {
            let s = &self.inner;
            mark.epoch <= u64::from(s.epoch)
                && mark.len <= s.nodes.len()
                && (mark.len == 0 || u64::from(s.gens[mark.len - 1]) <= mark.epoch)
        }
    }

    /// A one-box design, `x` mm long (distinct `x` = distinct designs).
    fn design(x: u32) -> Design {
        let r = crate::pipeline::compile(&format!(
            "fn main() {{ let a = box({x}mm, 10mm, 10mm); emit a; }}"
        ));
        assert!(r.accepted(), "{:?}", r.diagnostics);
        r.design.expect("an IR")
    }

    fn lower(b: &mut MemoStub, d: &Design) -> Handle {
        lower_with_placements_with_warnings(d, b)
            .expect("the stub lowers a box")
            .handle
    }

    #[test]
    fn explicit_root_placements_reuse_only_the_live_matching_deliverable() {
        let compiled = crate::pipeline::compile(
            "fn main() { emit box(10mm, 10mm, 10mm); emit box(20mm, 10mm, 10mm); }",
        );
        assert!(compiled.accepted(), "{:?}", compiled.diagnostics);
        let design = compiled.design.unwrap();
        let first = compiled.emits[0].shape.unwrap();
        let second = compiled.emits[1].shape.unwrap();
        let mut backend = MemoStub::new(LoweringMemo::new(true));
        let before = backend.arena_mark();
        let first_build = lower_shape_to_memoized(&design, &mut backend, first).unwrap();
        let second_build = lower_shape_to_memoized(&design, &mut backend, second).unwrap();
        assert_eq!(
            measure_deliverable(&design, &mut backend, first).unwrap(),
            first_build.placements
        );
        assert_eq!(
            measure_deliverable(&design, &mut backend, second).unwrap(),
            second_build.placements
        );
        assert_eq!(backend.boxes, 2);

        backend.arena_truncate(before).unwrap();
        let rebuilt = measure_deliverable(&design, &mut backend, first).unwrap();
        assert_ne!(rebuilt, first_build.placements);
        assert_eq!(backend.boxes, 3);
    }

    #[test]
    fn imported_deliverable_is_built_again_for_placement_measurements() {
        let span = Span::new(0, 0);
        let mut design = Design::default();
        let asset = design.add_imported_asset(crate::ir::ImportedAsset {
            path: concat!(
                env!("CARGO_MANIFEST_DIR"),
                "/../../examples/vendor/cube.step"
            )
            .into(),
            format: crate::ir::AssetFormat::Step,
            content_hash: None,
            root: None,
            span,
        });
        let root = design.add_shape(
            crate::ir::ShapeKind::ImportedSolid { asset },
            span,
            Vec::new(),
        );
        let mut backend = MemoStub::new(LoweringMemo::new(true));
        let before = lower_shape_to_memoized(&design, &mut backend, root).unwrap();
        let after = measure_deliverable(&design, &mut backend, root).unwrap();
        assert_ne!(before.placements, after);
        assert!(backend.memo.is_empty());
    }

    // Value: protects=a file replaced between the making of the keys and the import puts nothing into the geometry cache: the new file's geometry under the old content's key would be served to every later build of the old file; fails_when=the import's hash is not compared, or the parts built on such an import are still stored; why_new=imports used to have no key; seam=Lowerer::note_import; no_claim=the hash the OCCT backend returns is that of the bytes it built from
    #[test]
    fn a_file_replaced_before_it_is_imported_is_kept_nowhere() {
        let dir = std::env::temp_dir().join(format!("datum_replaced_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("part.step");
        std::fs::write(&path, b"the old file").unwrap();
        let span = Span::new(0, 0);
        let mut design = Design::default();
        let asset = design.add_imported_asset(crate::ir::ImportedAsset {
            path: path.display().to_string(),
            format: crate::ir::AssetFormat::Step,
            content_hash: None,
            root: None,
            span,
        });
        let part = design.add_shape(ShapeKind::ImportedSolid { asset }, span, Vec::new());
        let mm = |value| crate::ir::Quantity::new(value, crate::units::Dimension::Length);
        let tool = design.add_shape(
            ShapeKind::Box {
                dx: mm(1.0),
                dy: mm(1.0),
                dz: mm(1.0),
            },
            span,
            Vec::new(),
        );
        let root = design.add_shape(ShapeKind::Cut, span, vec![part, tool]);
        let stored = |read: &[u8]| {
            let mut b = MemoStub::new(LoweringMemo::new(false));
            b.stored = Some(Vec::new());
            b.read = Some(fnv1a_hex(read));
            lower_shape_to(&design, &mut b, root).unwrap();
            b.stored.unwrap()
        };
        let whole = stored(b"the old file");
        assert_eq!(whole.len(), 3, "the import, the tool and the cut");
        assert_eq!(stored(b"the new file"), whole[1..2], "the tool alone");
        std::fs::remove_file(&path).unwrap();
        std::fs::remove_dir(&dir).unwrap();
    }

    // Value: protects=an identical design lowered again on one backend is served from the
    // memo (same handle, nothing built); fails_when=the memo stops being consulted or stored;
    // why_new=no test covered a hit; seam=none; no_claim=the OCCT backend's own arena marks
    #[test]
    fn a_design_lowered_again_is_a_hit() {
        let d = design(10);
        let mut b = MemoStub::new(LoweringMemo::new(true));
        let first = lower(&mut b, &d);
        let (boxes, len) = (b.boxes, b.arena_len());
        assert_eq!(boxes, 1);
        assert_eq!(lower(&mut b, &d), first, "the same lowering");
        assert_eq!(
            (b.boxes, b.arena_len()),
            (boxes, len),
            "nothing built again"
        );
        assert_eq!(b.memo.len(), 1);
        // A different design is not confused with it.
        assert_ne!(lower(&mut b, &design(11)), first);
        assert_eq!(b.boxes, 2);
    }

    // Value: protects=a design whose shapes an arena truncate released is lowered afresh,
    // never served stale handles; fails_when=the memo ignores `arena_mark_live`;
    // why_new=no test truncated under a memoized lowering; seam=none; no_claim=-
    #[test]
    fn a_truncate_below_the_lowering_makes_its_entry_stale() {
        let d = design(10);
        let mut b = MemoStub::new(LoweringMemo::new(true));
        let before = b.arena_mark();
        let first = lower(&mut b, &d);
        // Shapes made AFTER the lowering are released: its own are intact, still a hit.
        let after = b.arena_mark();
        b.box3(1.0, 1.0, 1.0).expect("a scratch box");
        b.arena_truncate(after).expect("truncate the scratch box");
        assert_eq!(lower(&mut b, &d), first, "still a hit");
        assert_eq!(b.boxes, 2, "only the scratch box was built");
        // The lowering's own shapes are released: the stale entry is never served.
        assert!(b.inner.node(first).is_some(), "live until the truncate");
        b.arena_truncate(before).expect("truncate the lowering");
        let again = lower(&mut b, &d);
        assert_ne!(again, first, "a fresh lowering, not the released handle");
        assert_eq!(b.boxes, 3, "built again");
        // Staleness through the stub's slot / generation check (its `volume` always errs):
        // the fresh lowering reuses the old slots under a new generation.
        assert!(b.inner.node(first).is_none(), "the old handle is stale");
        assert!(b.inner.node(again).is_some(), "the fresh handle is live");
        // The fresh lowering is stored in its place.
        assert_eq!(lower(&mut b, &d), again);
        assert_eq!(b.memo.len(), 1);
    }

    // Value: protects=the memo keeps at most CAPACITY designs and evicts the oldest stored;
    // fails_when=the capacity bound or the eviction order changes; why_new=no test filled the
    // memo; seam=none; no_claim=-
    #[test]
    fn the_oldest_design_is_evicted_at_capacity() {
        let mut b = MemoStub::new(LoweringMemo::new(true));
        let designs: Vec<Design> = (0..=LoweringMemo::CAPACITY as u32)
            .map(|i| design(10 + i))
            .collect();
        let handles: Vec<Handle> = designs.iter().map(|d| lower(&mut b, d)).collect();
        assert_eq!(b.memo.len(), LoweringMemo::CAPACITY);
        let built = b.boxes;
        // The newest ones are still there …
        for (d, h) in designs.iter().zip(&handles).skip(1) {
            assert_eq!(lower(&mut b, d), *h);
        }
        assert_eq!(b.boxes, built);
        // … the first one was evicted: lowered again.
        assert_ne!(lower(&mut b, &designs[0]), handles[0]);
        assert_eq!(b.boxes, built + 1);
        assert_eq!(b.memo.len(), LoweringMemo::CAPACITY);
    }

    // Value: protects=`DATUM_LOWERING_MEMO=off` lowers every time and keeps nothing (the
    // switch the gates compare against); fails_when=the off switch is ignored or misparsed;
    // why_new=the memo could not be switched off; seam=none; no_claim=that the CLI reads the
    // variable (cli_lowering_memo)
    #[test]
    fn the_memo_switched_off_lowers_every_time() {
        for off in ["off", "OFF", "0", "false", "no", " No "] {
            assert!(!LoweringMemo::from_env_value(Some(off)).enabled(), "{off}");
        }
        for on in [None, Some(""), Some("on"), Some("1"), Some("yes")] {
            assert!(LoweringMemo::from_env_value(on).enabled(), "{on:?}");
        }
        let d = design(10);
        let mut b = MemoStub::new(LoweringMemo::from_env_value(Some("off")));
        let first = lower(&mut b, &d);
        let second = lower(&mut b, &d);
        assert_ne!(first, second);
        assert_eq!(b.boxes, 2, "built twice");
        assert!(b.memo.is_empty());
    }
}

/// A successful lowering together with its NON-FATAL warnings.
#[derive(Clone, Debug)]
pub struct Lowered {
    /// The lowered root's backend handle.
    pub handle: Handle,
    /// The placed handle of each top-level assembly member (see [`Placements`]).
    pub placements: Placements,
    /// Non-fatal diagnostics raised while lowering (`W0491` — a `cut_opt` whose tool
    /// removed nothing; `W0771` — a screwed part an assembly view could not turn), in
    /// lowering order. The geometry is valid; callers print these.
    pub warnings: Vec<Diagnostic>,
    /// On an assembly view ([`crate::mechanism::check_view`] / `retention_view`): the
    /// screwed parts left at their modeled angle (each one's `W0771` is in `warnings`).
    /// Every analysis of the view reads them — a verdict that rests on one is
    /// INDETERMINATE, never a pass. Empty off a view.
    pub untraced: Vec<crate::mechanism::UntracedTurn>,
}

/// [`lower_with_placements`], also returning the lowering's non-fatal warnings (the
/// discharge engine reports them, so `datum verify` never hides a no-op `cut_opt`).
pub fn lower_with_placements_with_warnings(
    design: &Design,
    backend: &mut impl GeometryBackend,
) -> Result<Lowered, Vec<Diagnostic>> {
    lower_with_memo(
        design,
        backend,
        None,
        |backend| match crate::history::assembly_root(design) {
            Some(root) => match lowered_from_memo(design, backend, Some(root)) {
                Some(lowered) => Ok(lowered),
                None => lower_root(design, backend, root),
            },
            None => lower_purchased_deliverable(design, backend),
        },
    )
}

fn lowered_from_memo(
    design: &Design,
    backend: &mut impl GeometryBackend,
    root: Option<ShapeId>,
) -> Option<Lowered> {
    // The same design lowered on this backend before, its shapes all still there: the
    // same lowering (deterministic), not built again.
    let (mark, lowered, by) = backend.lowering_memo()?.find(design, root)?;
    if !backend.arena_mark_live(mark) {
        return None;
    }
    origin::same_shapes(design, backend, by);
    Some(lowered)
}

fn lower_with_memo<B: GeometryBackend>(
    design: &Design,
    backend: &mut B,
    root: Option<ShapeId>,
    fresh: impl FnOnce(&mut B) -> Result<Lowered, Vec<Diagnostic>>,
) -> Result<Lowered, Vec<Diagnostic>> {
    if let Some(lowered) = lowered_from_memo(design, backend, root) {
        return Ok(lowered);
    }
    let lowered = fresh(backend)?;
    let mark = backend.arena_mark();
    if let Some(memo) = backend.lowering_memo() {
        memo.store(design, root, mark, &lowered);
    }
    Ok(lowered)
}

/// The inferred deliverable for a design without a made-part root.
fn lower_purchased_deliverable(
    design: &Design,
    backend: &mut impl GeometryBackend,
) -> Result<Lowered, Vec<Diagnostic>> {
    // No made-part b-rep graph to build. If the design is a PURE purchased
    // part (a standalone `cap_screw(...)` / `ball_bearing(...)` with no made
    // solid), its simplified ENVELOPE is a real, lowerable, exportable solid
    // — the collision geometry the envelope exists to provide. Fall back to
    // lowering the LAST recorded standard part's envelope so `build -o` on a
    // pure norm part exports that envelope rather than failing with a
    // confusing "no geometry" error on a part the system can in fact lower.
    // (A purchased part carries no shape-referencing obligations, so the
    // empty placement map is correct: there is no made-part member to
    // measure.)
    if let Some(part) = design.standard_parts.last() {
        return lower_standard_part(part, backend)
            .map(|handle| Lowered {
                handle,
                placements: Vec::new(),
                warnings: Vec::new(),
                untraced: Vec::new(),
            })
            .map_err(|e| vec![e.into_diagnostic(part.span)]);
    }
    Err(vec![Diagnostic::error(
        "no geometry to build: the design produced no solid shape",
        Span::new(0, 0),
    )
    .with_code("E0400")])
}

/// Lower a SPECIFIC deliverable shape — the one an `emit <expr>;` declared — to a
/// backend handle and its [`Placements`]. This is what `build -o` exports: the
/// EMITTED shape, never the design's last unconsumed shape, so a trailing extra
/// shape after the `emit` cannot change the exported artifact (BUG D2). The
/// caller passes the [`crate::eval::EmittedDeliverable::shape`] it recorded; an
/// out-of-range id is a localized error, never a panic.
pub fn lower_shape_to(
    design: &Design,
    backend: &mut impl GeometryBackend,
    root: ShapeId,
) -> Result<(Handle, Placements), Vec<Diagnostic>> {
    lower_shape_to_with_warnings(design, backend, root).map(|l| (l.handle, l.placements))
}

/// [`lower_shape_to`], also returning the lowering's non-fatal warnings — what
/// `build -o` / `draw` use so a no-op `cut_opt` (W0491) is reported, not silent.
pub fn lower_shape_to_with_warnings(
    design: &Design,
    backend: &mut impl GeometryBackend,
    root: ShapeId,
) -> Result<Lowered, Vec<Diagnostic>> {
    if root.0 >= design.shapes.len() {
        return Err(vec![Diagnostic::error(
            "internal: the emitted deliverable references a shape that was never built",
            Span::new(0, 0),
        )
        .with_code("E0402")]);
    }
    lower_root(design, backend, root)
}

/// Lower an explicit deliverable and retain its placements for subsequent checks
/// on the same backend. The caller must only use the resulting handles for reads.
pub fn lower_shape_to_memoized(
    design: &Design,
    backend: &mut impl GeometryBackend,
    root: ShapeId,
) -> Result<Lowered, Vec<Diagnostic>> {
    // Imported geometry must re-read and verify its external files at each lowering.
    if !design.imported_assets.is_empty() {
        return lower_shape_to_with_warnings(design, backend, root);
    }
    lower_with_memo(design, backend, Some(root), |backend| {
        lower_shape_to_with_warnings(design, backend, root)
    })
}

/// Read an explicit deliverable's placements, reusing its memoized lowering if live.
/// A miss builds the deliverable without adding a memo entry.
pub fn measure_deliverable(
    design: &Design,
    backend: &mut impl GeometryBackend,
    root: ShapeId,
) -> Result<Placements, Vec<Diagnostic>> {
    if let Some(lowered) = lowered_from_memo(design, backend, Some(root)) {
        return Ok(lowered.placements);
    }
    lower_shape_to(design, backend, root).map(|(_, placed)| placed)
}

/// Lower a given `root` shape (and its dependency graph) to a backend handle,
/// recording each placed member. Shared by [`lower_with_placements`] (the inferred
/// assembly root, used by the discharge engine) and [`lower_shape_to`] (the
/// explicit emitted deliverable, used by `build -o`).
fn lower_root(
    design: &Design,
    backend: &mut impl GeometryBackend,
    root: ShapeId,
) -> Result<Lowered, Vec<Diagnostic>> {
    let mut lowerer = Lowerer::new(design, backend);
    lowerer.root = Some(root);
    match lowerer.lower_shape(root) {
        Ok(Some(h)) => {
            // The root itself is a placed member (covers a single-part design,
            // where the root is the deliverable part rather than a union). Record
            // it last so an explicit union-member placement (recorded first) wins
            // a lookup, but a single-part root is still resolvable.
            if placement_of(&lowerer.placements, root).is_none() {
                lowerer.placements.push((root, h));
            }
            // Make the auto-emitted Pillar-5 fit obligations MEASURABLE: place each
            // operand they reference (the derived pocket/bevel and the foreign part) at a
            // handle the discharge engine can measure. This is the load-bearing step that
            // turns the fit into a real COMPILER GATE — see `place_fit_obligation_operands`.
            lowerer.place_fit_obligation_operands();
            let mut placements = std::mem::take(&mut lowerer.placements);
            let mut warnings = std::mem::take(&mut lowerer.warnings);
            for part in centres::parts_to_measure(design, root) {
                let Some(placed) = placement_of(&placements, part) else {
                    continue;
                };
                // (A centre is a solid of its own. Counting the pieces takes much longer.)
                let mark = lowerer.backend.arena_mark();
                let solids = lowerer.backend.solids_of(placed).map(|s| s.len());
                let _ = lowerer.backend.arena_truncate(mark);
                if solids.is_ok_and(|n| n < 2) {
                    continue;
                }
                let pieces = lowerer.backend.connected_pieces(placed).ok();
                if pieces.is_some_and(|n| n < 2) {
                    continue;
                }
                // In its own frame, where its letters can be found.
                if let Ok(Some(own)) = lowerer.lower_shape(part) {
                    let backend = &mut *lowerer.backend;
                    warnings.extend(centres::warnings(backend, design, part, own, pieces));
                }
            }
            // The assembly CHECK VIEW: every screwed part is checked as its turn
            // envelope (its final angle is not controlled); the retention view: as its
            // turn core. One it cannot turn stays at its modeled angle (W0771), and every
            // analysis of the view reads that it did (`Lowered::untraced`).
            let mut untraced = Vec::new();
            let mut handle = h;
            if design.check_view {
                let before = placements.clone();
                untraced =
                    crate::mechanism::substitute_turn_envelopes(design, backend, &mut placements);
                warnings.extend(untraced.iter().map(|u| u.warning(design)));
                // The unions that hold a turned part — the root among them — are rebuilt
                // from it, so `clearance(machine, x)` reads the envelope too.
                recompose_placed_unions(design, backend, &before, &mut placements);
                if let Some(r) = placement_of(&placements, root) {
                    handle = r;
                }
            }
            Ok(Lowered {
                handle,
                placements,
                warnings,
                untraced,
            })
        }
        Ok(None) => Err(vec![Diagnostic::error(
            "the design's root shape is a construction datum, not a solid",
            design
                .shapes
                .get(root.0)
                .map(|s| s.span)
                .unwrap_or(Span::new(0, 0)),
        )
        .with_code("E0401")]),
        Err(d) => Err(vec![d]),
    }
}

/// After [`crate::mechanism::substitute_turn_envelopes`] replaced the SCREWED members'
/// entries of an assembly view (`before` = the entries it started from, same order): every
/// other placed shape BUILT FROM a replaced one still holds the real part at its modeled
/// angle — the deliverable root's compound, a nested union of members. Each such `union`
/// is rebuilt as the compound of its members' current handles (the lowering's own
/// structure: member `i` is child `i`); any other such entry (a `fuse` of members, a union
/// whose member cannot be resolved) is DROPPED, so nothing reads the part at one angle on
/// a view that claims every angle (an obligation on it cannot resolve its operand:
/// INDETERMINATE, never a pass). The entries are in bottom-up order (a union's members are
/// recorded while it is lowered, before it is), so one forward pass rebuilds nested unions
/// before the unions that hold them.
pub(crate) fn recompose_placed_unions(
    design: &Design,
    backend: &mut impl GeometryBackend,
    before: &[(ShapeId, Handle)],
    placements: &mut Placements,
) {
    let mut changed: std::collections::BTreeSet<ShapeId> = before
        .iter()
        .zip(placements.iter())
        .filter(|(b, a)| b.1 != a.1)
        .map(|(_, a)| a.0)
        .collect();
    if changed.is_empty() {
        return;
    }
    let mut dropped: std::collections::BTreeSet<ShapeId> = std::collections::BTreeSet::new();
    for k in 0..placements.len() {
        let id = placements[k].0;
        if changed.contains(&id) {
            continue;
        }
        let Some(shape) = design.shapes.get(id.0) else {
            continue;
        };
        if !shape.inputs.iter().any(|i| changed.contains(i)) {
            continue;
        }
        changed.insert(id);
        let rebuilt = if matches!(shape.kind, crate::ir::ShapeKind::Union) {
            let members: Option<Vec<Handle>> = shape
                .inputs
                .iter()
                .map(|i| {
                    if dropped.contains(i) {
                        None
                    } else {
                        placement_of(placements, *i)
                    }
                })
                .collect();
            match members {
                Some(hs) if hs.len() == 1 => Some(hs[0]),
                Some(hs) if !hs.is_empty() => backend.compound(&hs).ok(),
                _ => None,
            }
        } else {
            None
        };
        match rebuilt {
            Some(h) => {
                for slot in placements.iter_mut().filter(|(s, _)| *s == id) {
                    slot.1 = h;
                }
            }
            None => {
                dropped.insert(id);
            }
        }
    }
    placements.retain(|(s, _)| !dropped.contains(s));
}

// ---------------------------------------------------------------------------
// Standard-part ENVELOPE lowering
// ---------------------------------------------------------------------------
//
// A norm-referenced [`StandardPart`] carries a simplified collision/accessibility
// [`Envelope`] — NOT a fabrication model. Lowering it produces a coarse outer
// solid the same [`GeometryBackend`] builds the made parts with, so a later
// assembly / collision check (M4) can reason about a purchased part's space claim
// without ever modeling a thread or a rolling element:
//
//  - [`Envelope::Cylinder`]        -> one [`GeometryBackend::cylinder`] (a hex
//                                     nut's conservative across-corners cylinder).
//  - [`Envelope::StackedCylinders`]-> the segments stacked along `+Z` and fused
//                                     into one stepped solid (a cap screw's shank
//                                     + head).
//  - [`Envelope::AnnularRing`]     -> `cut(outer cylinder, bore cylinder)` over
//                                     the width (a ball bearing's ring).
//
// Every parameter is finiteness-checked at this boundary (a non-finite value can
// FAULT a real kernel), and every primitive is a diameter (not a radius) in mm,
// matching the rest of the IR. Errors are returned as [`GeometryError`]; the
// caller attaches a span. Explicitly NOT manufacturable geometry.

/// Lower a standard part's simplified [`Envelope`] to a single backend
/// [`Handle`] — a coarse collision solid, NOT a fabrication model. Convenience
/// wrapper over [`lower_envelope`] that reads the part's envelope.
pub fn lower_standard_part(
    part: &StandardPart,
    backend: &mut impl GeometryBackend,
) -> GeometryResult<Handle> {
    lower_envelope(&part.envelope, backend)
}

/// Lower a simplified [`Envelope`] to a single backend [`Handle`].
///
/// Returns a [`GeometryError`] (never a panic) on a non-finite dimension, an
/// empty stack, or a kernel failure. All dimensions are mm; diameters are
/// diameters.
pub fn lower_envelope(
    envelope: &Envelope,
    backend: &mut impl GeometryBackend,
) -> GeometryResult<Handle> {
    match envelope {
        Envelope::Cylinder { diameter, height } => {
            positive_geom(diameter.value, "envelope cylinder diameter")?;
            positive_geom(height.value, "envelope cylinder height")?;
            backend.cylinder(diameter.value, height.value)
        }
        Envelope::StackedCylinders { segments } => lower_stacked(segments, backend),
        Envelope::AnnularRing {
            outer_diameter,
            bore,
            width,
        } => {
            positive_geom(outer_diameter.value, "envelope ring outer diameter")?;
            positive_geom(bore.value, "envelope ring bore")?;
            positive_geom(width.value, "envelope ring width")?;
            if bore.value >= outer_diameter.value {
                return Err(GeometryError::new(format!(
                    "annular-ring envelope: bore ({}) must be smaller than outer diameter ({})",
                    crate::ir::format_value(bore.value),
                    crate::ir::format_value(outer_diameter.value)
                )));
            }
            // Outer cylinder over the width, with the coaxial bore removed. The
            // bore cutter is the full width (the ring is a through-tube); the
            // backend's cut handles the coincident end faces.
            let outer = backend.cylinder(outer_diameter.value, width.value)?;
            let inner = backend.cylinder(bore.value, width.value)?;
            backend.cut(outer, inner)
        }
    }
}

/// Lower a stack of coaxial cylinders (a stepped solid) along `+Z`, fusing the
/// segments in order from the base up. Each segment is a cylinder translated to
/// sit on top of the running stack height. Used by a cap screw's shank + head
/// envelope. An empty stack is a [`GeometryError`] (never a panic).
fn lower_stacked(
    segments: &[(crate::ir::Quantity, crate::ir::Quantity)],
    backend: &mut impl GeometryBackend,
) -> GeometryResult<Handle> {
    let mut iter = segments.iter();
    let first = iter
        .next()
        .ok_or_else(|| GeometryError::new("stacked-cylinder envelope has no segments to build"))?;
    positive_geom(first.0.value, "envelope stack segment diameter")?;
    positive_geom(first.1.value, "envelope stack segment height")?;
    let mut acc = backend.cylinder(first.0.value, first.1.value)?;
    // The base of the next segment sits at the top of all prior segments.
    let mut z = first.1.value;
    for (diameter, height) in iter {
        positive_geom(diameter.value, "envelope stack segment diameter")?;
        positive_geom(height.value, "envelope stack segment height")?;
        // `z` is a running sum of positive heights; it is finite and >= 0. Only a
        // non-finite slip needs catching here (a zero offset for the first stacked
        // segment is legitimate), so keep the lighter finiteness guard.
        finite_geom(z, "envelope stack segment offset")?;
        let seg = backend.cylinder(diameter.value, height.value)?;
        let placed = backend.translate(seg, 0.0, 0.0, z)?;
        acc = backend.fuse(acc, placed)?;
        z += height.value;
    }
    Ok(acc)
}

/// Reject a non-finite envelope dimension at the lowering boundary, mirroring
/// [`finite_param`] but returning a [`GeometryError`] (the envelope path does not
/// own a source span — the caller attaches one).
fn finite_geom(value: f64, what: &str) -> GeometryResult<()> {
    if value.is_finite() {
        Ok(())
    } else {
        Err(GeometryError::new(format!(
            "non-finite {what} ({value}); cannot build envelope geometry"
        )))
    }
}

/// Reject a non-finite OR non-positive (`<= 0`) envelope DIMENSION at the lowering
/// boundary. Every envelope extent — a diameter, a height, a width — must be a
/// strictly positive length for a real solid; a zero or negative value is a
/// degenerate solid the OCCT shim independently rejects (`shim.cpp`: "positive and
/// finite"). Enforcing it here makes the dependency-free [`StubBackend`] agree with
/// the OCCT backend at the kernel-agnostic boundary, so a degenerate
/// [`Envelope`]/[`StandardPart`] handed to the PUBLIC [`lower_envelope`] /
/// [`lower_standard_part`] API is a clean `Err` on EITHER backend rather than a
/// "successful" degenerate node on the stub (the asymmetry flagged in review).
///
/// This is unreachable from a `.datum` program (every [`StandardPart`] dimension
/// comes from a positive value in the cited [`crate::norms`] tables), but
/// `lower_envelope`/`lower_standard_part` are public, so the guard is the
/// boundary's contract for a direct Rust caller, not just defense-in-depth.
fn positive_geom(value: f64, what: &str) -> GeometryResult<()> {
    finite_geom(value, what)?;
    if value > 0.0 {
        Ok(())
    } else {
        Err(GeometryError::new(format!(
            "non-positive {what} ({}); an envelope dimension must be > 0",
            crate::ir::format_value(value)
        )))
    }
}

/// One overlapping pair of solids found by [`GeometryBackend::interference_within`] or
/// [`GeometryBackend::volume_overlaps`]. Only the latter measures `error`, `within` and `of`; the
/// former leaves them at 0, and the box without bounds.
#[derive(Clone, Debug, PartialEq)]
pub struct SolidOverlap {
    /// The common's volume (mm³).
    pub volume: f64,
    /// How far that volume may be off (mm³).
    pub error: f64,
    /// The common's centre of mass (mm).
    pub at: [f64; 3],
    /// A box that holds the common: its least and its greatest corner (mm).
    pub within: [[f64; 3]; 2],
    /// The volumes of the two solids by themselves (mm³).
    pub of: [f64; 2],
    /// Why what they share could not be measured: `volume`, off by `error`, is then all that it
    /// can be, from nothing to the whole of the smaller one.
    pub unknown: Option<String>,
    /// The first solid's compound path (child indices from the measured shape).
    pub a: Vec<u32>,
    /// The second solid's compound path.
    pub b: Vec<u32>,
}

/// P4: the shortest build the persistent geometry cache stores — reading a shape back
/// costs about a millisecond per hundred kilobytes, so cheaper shapes are simply rebuilt.
pub const GEOM_CACHE_MIN_BUILD: std::time::Duration = std::time::Duration::from_millis(40);

/// Whether every shape of `design` stays where it was built: no connectors, connections,
/// assemblies, joints, rides or FEM cases — so a shape's placed geometry is its own
/// geometry, lowered anywhere.
pub fn design_is_unplaced(design: &Design) -> bool {
    design.connectors.is_empty()
        && design.connections.is_empty()
        && design.parts.is_empty()
        && design.joints.is_empty()
        && design.rides.is_empty()
        && design.fem_cases.is_empty()
}

/// Content keys for measurements of shapes lowered in their modeling frames.
/// Fuses can share a key only when all their operands retain their original pose.
/// Placed unions are excluded because they can pick a graph scoped to the root.
pub fn part_measurement_digests(design: &Design) -> Vec<Option<memo::GeomDigest>> {
    if design.check_view {
        return Vec::new();
    }
    if design_is_unplaced(design) {
        return memo::shape_digests(design);
    }
    let fuse_members: std::collections::BTreeSet<_> = crate::history::assembly_root(design)
        .into_iter()
        .flat_map(|root| crate::assembly::leaf_members(design, root))
        .collect();
    let fuse_poses = std::cell::OnceCell::new();
    memo::content_digests(design, None, &|shape| {
        if matches!(shape.kind, ShapeKind::Union) {
            return false;
        }
        if !shape.inputs.iter().any(|id| fuse_members.contains(id)) {
            return true;
        }
        let poses = fuse_poses.get_or_init(|| MemberTransforms::new(design, None, false));
        shape
            .inputs
            .iter()
            .all(|&id| poses.get(id) == crate::assembly::Transform::IDENTITY)
    })
}

/// P4: whether a `fuse` / `union` may be served by the persistent geometry cache.
/// Lowering one places each member by the design-wide connector solve and RECORDS its
/// placement, which the discharge (obligation operands) and the assembly analyses read; a
/// compound read back from the cache records none. So only one in a design without
/// connectors, assemblies, joints, rides or FEM cases (every member stays where it was
/// built) whose members no obligation measures.
fn cacheable_compound(design: &Design, compound: &crate::ir::Shape) -> bool {
    design_is_unplaced(design)
        && !design.obligations.iter().any(|o| {
            o.predicate
                .as_ref()
                .is_some_and(|p| compound.inputs.iter().any(|&i| i == p.a || i == p.b))
        })
}

/// The connector graph a union is placed by. A separate emitted union uses its
/// own graph, while a union lowered inside a single part uses the design's graph.
fn union_assembly_graph(design: &Design, root: Option<ShapeId>) -> crate::assembly::AssemblyGraph {
    match scoped_union_root(design, root) {
        Some(root) => crate::assembly::build_graph_for(design, root),
        None => crate::assembly::build_graph(design),
    }
}

fn scoped_union_root(design: &Design, root: Option<ShapeId>) -> Option<ShapeId> {
    root.filter(|&root| {
        matches!(
            design.shapes.get(root.0).map(|shape| &shape.kind),
            Some(crate::ir::ShapeKind::Union)
        ) && Some(root) != crate::history::assembly_root(design)
    })
}

/// The SOLVED placement the lowering applies to each member (`inputs`, in order) of the
/// `union` / `fuse` shape `id` when it builds the deliverable `root` — the identity for a
/// member the solver does not place, exactly as `lower_union` / `lower_fuse` place them.
/// Empty for any other kind (the parametric export reads it: a member placed by a
/// connector is no plain body of its part).
pub fn member_transforms(
    design: &Design,
    root: ShapeId,
    id: ShapeId,
) -> Vec<crate::assembly::Transform> {
    let Some(shape) = design.shapes.get(id.0) else {
        return Vec::new();
    };
    if !matches!(shape.kind, ShapeKind::Union | ShapeKind::Fuse) {
        return Vec::new();
    }
    let transforms =
        MemberTransforms::new(design, Some(root), matches!(shape.kind, ShapeKind::Union));
    shape.inputs.iter().map(|&id| transforms.get(id)).collect()
}

/// Member placements for one assembly graph. A union can be scoped to its deliverable,
/// while a fuse always uses the design's graph. Nested operations share these poses.
#[derive(Clone, Default)]
pub struct MemberTransforms(std::collections::BTreeMap<ShapeId, crate::assembly::Transform>);

impl MemberTransforms {
    pub fn new(design: &Design, root: Option<ShapeId>, union: bool) -> Self {
        let graph = if union {
            union_assembly_graph(design, root)
        } else {
            crate::assembly::build_graph(design)
        };
        let solved = crate::assembly::solve(design, &graph);
        Self::from_solve(&graph, &solved)
    }

    /// Where the lowering of the deliverable `root` puts the members of its unions, or what it
    /// fails with when it cannot place them.
    pub(crate) fn of_unions(design: &Design, root: Option<ShapeId>) -> Result<Self, Diagnostic> {
        let graph = union_assembly_graph(design, root);
        // A gear train the closed-form solver cannot place (3+ meshing gears — the
        // IR carries no mesh bearing angle) is REJECTED here rather than built with
        // wrong, collinearly-stacked geometry. A single gear pair is never flagged.
        let train_diags = crate::assembly::gear_train_diagnostics(design, &graph);
        if let Some(first) = train_diags.into_iter().next() {
            return Err(first);
        }
        let solved = crate::assembly::solve(design, &graph);
        // A located mate that cannot be derived (E0364) or a redundant located
        // connector whose frames do not line up (E0365) is rejected rather than built
        // with a silently-wrong pose.
        if let Some(first) = crate::assembly::frame_diagnostics(design, &graph, &solved)
            .into_iter()
            .next()
        {
            return Err(first);
        }
        Ok(Self::from_solve(&graph, &solved))
    }

    fn from_solve(
        graph: &crate::assembly::AssemblyGraph,
        solved: &crate::assembly::SolveResult,
    ) -> Self {
        let mut by_shape = std::collections::BTreeMap::new();
        for part in &graph.parts {
            by_shape.entry(part.shape).or_insert_with(|| {
                solved
                    .placement(part.index)
                    .unwrap_or(crate::assembly::Transform::IDENTITY)
            });
        }
        Self(by_shape)
    }

    pub fn get(&self, id: ShapeId) -> crate::assembly::Transform {
        self.0
            .get(&id)
            .copied()
            .unwrap_or(crate::assembly::Transform::IDENTITY)
    }
}

/// The walker that lowers one shape (and, recursively, its inputs).
struct Lowerer<'a, B: GeometryBackend> {
    design: &'a Design,
    backend: &'a mut B,
    cache: Vec<Option<Handle>>,
    /// The placed handle of each top-level union member, recorded as the union is
    /// lowered (see [`Placements`]). Empty for a design with no union root.
    placements: Placements,
    /// NON-FATAL diagnostics raised while lowering (e.g. a `cut_opt` whose tool removed
    /// nothing, W0491), in lowering order. Surfaced by the `*_with_warnings` entry points.
    warnings: Vec<Diagnostic>,
    /// P2: this lowering's structural memo plan ([`memo`]) — `None` when the backend
    /// does not memoize (or its memo is switched off), and then every shape is built.
    memo: Option<std::sync::Arc<memo::MemoPlan>>,
    /// P4: the content digest of every shape the backend's persistent geometry cache may
    /// serve ([`memo::content_digests`]) — `None` when the backend has no cache switched on.
    digests: Option<std::sync::Arc<Vec<Option<memo::GeomDigest>>>>,
    /// Persistent result keys for booleans whose compound operands must still be walked.
    boolean_digests: Option<std::sync::Arc<Vec<Option<memo::GeomDigest>>>>,
    /// The contents of the imported files the digests were made from ([`asset`]).
    assets: std::sync::Arc<asset::AssetContents>,
    /// Shapes this walk built from an imported file that is not (or not alone) what their
    /// digests name: the import itself and everything on top of it. Their digests are wrong for
    /// them, so they are never stored ([`Self::note_import`]).
    unpinned: std::collections::BTreeSet<ShapeId>,
    /// The deliverable this lowering builds ([`lower_root`]'s `root`): its assembly is
    /// PLACED by its own connector graph ([`union_assembly_graph`]) — an emitted
    /// deliverable that is not the design's last-built shape is still solved, never
    /// drawn / exported with its members unplaced (W7 bug 3).
    root: Option<ShapeId>,
    union_poses: Option<MemberTransforms>,
    union_uses_fuse_graph: bool,
    fuse_poses: Option<MemberTransforms>,
    /// Only assembly leaves can receive a transform when a fuse places its operands.
    fuse_members: Option<std::collections::BTreeSet<ShapeId>>,
    /// Roots whose geometry includes a compound with a connector-transformed member.
    transformed_compounds: std::collections::BTreeSet<ShapeId>,
    /// Whether this walker may hand independent sub-trees to worker backends
    /// ([`parallel`]): the top-level walker of a lowering, never a worker's own.
    may_fork: bool,
    /// The sub-trees worker backends are lowering for this walker right now ([`parallel`]).
    jobs: Option<parallel::Jobs>,
}

impl<'a, B: GeometryBackend> Lowerer<'a, B> {
    /// A fresh walker over `design`, planning the backend geometry memo (P2) when the
    /// backend has one switched on.
    fn new(design: &'a Design, backend: &'a mut B) -> Self {
        let memo = backend
            .geom_memo()
            .filter(|m| m.enabled())
            .map(|m| std::sync::Arc::new(m.plan(design)));
        let assets = if backend.geom_cache_enabled() {
            asset::AssetContents::of(design)
        } else {
            asset::AssetContents::default()
        };
        let digests = backend.geom_cache_enabled().then(|| {
            memo::content_digests(design, Some(&assets), &|c| cacheable_compound(design, c))
        });
        let boolean_digests = digests
            .as_ref()
            .filter(|digests| {
                design.shapes.iter().any(|s| {
                    matches!(s.kind, ShapeKind::Fuse | ShapeKind::Union)
                        && digests.get(s.id.0).is_some_and(Option::is_none)
                })
            })
            .map(|_| std::sync::Arc::new(memo::boolean_result_digests(design, Some(&assets))));
        Lowerer {
            design,
            backend,
            // `cache[i]` is the lowered handle for shape `ShapeId(i)`, once built.
            cache: vec![None; design.shapes.len()],
            placements: Vec::new(),
            warnings: Vec::new(),
            memo,
            digests: digests.map(std::sync::Arc::new),
            boolean_digests,
            assets: std::sync::Arc::new(assets),
            unpinned: std::collections::BTreeSet::new(),
            root: None,
            union_poses: None,
            union_uses_fuse_graph: false,
            fuse_poses: None,
            fuse_members: None,
            transformed_compounds: std::collections::BTreeSet::new(),
            may_fork: true,
            jobs: None,
        }
    }
}

impl<B: GeometryBackend> Lowerer<'_, B> {
    /// Lower one IR shape to a backend handle. Returns `Ok(None)` for a pure
    /// construction datum (an axis), which has no geometry. Memoized twice over: a shape
    /// referenced by several parents is built once (the per-`ShapeId` cache), and a
    /// shape STRUCTURALLY identical to one built before is served as a private copy of
    /// it by the backend geometry memo (P2, [`memo`]) instead of being rebuilt. Only the
    /// kernel work is shared: the IR shape keeps its own id, membership and placement.
    ///
    /// However the shape came about, its handle is marked as the result of `id` here, which is
    /// all [`face_origins`] needs to name the node of every face later ([`origin`]).
    fn lower_shape(&mut self, id: ShapeId) -> Result<Option<Handle>, Diagnostic> {
        if let Some(Some(h)) = self.cache.get(id.0) {
            return Ok(Some(*h));
        }
        let lowered = self.lower_shape_anew(id)?;
        if let Some(h) = lowered {
            origin::mark(self.design, self.backend, id, h);
        }
        Ok(lowered)
    }

    /// [`lower_shape`](Self::lower_shape) for a shape this walk has not lowered yet.
    fn lower_shape_anew(&mut self, id: ShapeId) -> Result<Option<Handle>, Diagnostic> {
        // A sub-tree a worker backend lowered for this walk ([`parallel`]): adopted here,
        // where the walk would have lowered it.
        if self.jobs.is_some() {
            if let Some(h) = self.adopt_job(id) {
                return Ok(Some(h));
            }
        }
        let sid = self.memo.as_ref().and_then(|plan| plan.struct_of(id));
        if let Some(h) = sid.and_then(|sid| self.memo_instance(sid)) {
            if let Some(slot) = self.cache.get_mut(id.0) {
                *slot = Some(h);
            }
            return Ok(Some(h));
        }
        // P4: the persistent geometry cache — a hit is read back instead of building the
        // whole subtree (the inputs are built later only if something else needs them).
        let digest = self
            .digests
            .as_ref()
            .and_then(|d| d.get(id.0).copied().flatten());
        if let Some(key) = digest {
            if let Some(h) = self.backend.geom_cache_load(&key) {
                // A union records its members' placements (the assembly analyses read
                // them); one read back records the same ones from its compound's children.
                // A compound that does not match is built instead.
                if self.record_cached_union(id, h) {
                    if let Some(slot) = self.cache.get_mut(id.0) {
                        *slot = Some(h);
                    }
                    if let Some(sid) = sid {
                        self.memo_keep(sid, id, h);
                    }
                    return Ok(Some(h));
                }
            }
        }
        let side_effects = (self.warnings.len(), self.placements.len());
        let started = digest.map(|_| std::time::Instant::now());
        let built = self.build_shape(id)?;
        if let Some(shape) = self.design.shapes.get(id.0) {
            if self.contains_transformed_compound(shape) {
                self.transformed_compounds.insert(id);
            }
            if shape.inputs.iter().any(|i| self.unpinned.contains(i)) {
                self.unpinned.insert(id);
            }
        }
        if let (Some(sid), Some(h)) = (sid, built) {
            // Belt and braces: an eligible kind's only product is its handle. A build that
            // recorded a warning or a placement could not be replayed by a copy, so it is
            // never kept (and therefore never served).
            if (self.warnings.len(), self.placements.len()) == side_effects {
                self.memo_keep(sid, id, h);
            }
        }
        if let (Some(key), Some(h), Some(t0)) = (digest, built, started) {
            // Only a build worth reading back is stored, and only one that raised no
            // warning (a hit could not replay it) and whose imported files were the ones its
            // digest names. The placements a cacheable subtree records belong to its `fuse` /
            // `union` members, which nothing reads ([`cacheable_compound`]).
            if self.warnings.len() == side_effects.0
                && !self.unpinned.contains(&id)
                && !self.kept_by_its_import(id)
                && t0.elapsed() >= self.backend.geom_cache_min_build()
            {
                origin::settle(self.design, self.backend, id, h);
                self.backend.geom_cache_store(&key, h);
            }
        }
        Ok(built)
    }

    /// Whether the import `id` reads one product of a STEP file: the backend stores it itself,
    /// under this very digest ([`memo::step_product_digest`]) and with the file's other
    /// products.
    fn kept_by_its_import(&self, id: ShapeId) -> bool {
        match self.design.shapes.get(id.0).map(|s| &s.kind) {
            Some(ShapeKind::ImportedSolid { asset }) => {
                self.design.asset_products.contains_key(asset)
            }
            _ => false,
        }
    }

    /// The import `id` of `asset` has just been built from bytes whose hash is `hash`. When its
    /// digest was made from other bytes (the file was replaced in between), or the backend found
    /// it no function of these bytes alone (a product of a STEP file that names further files),
    /// nothing built on it may be stored.
    fn note_import(&mut self, id: ShapeId, asset: crate::ir::AssetId, hash: &str) {
        let Some(key) = self
            .digests
            .as_ref()
            .and_then(|d| d.get(id.0).copied().flatten())
        else {
            return;
        };
        let same = self.assets.get(asset).is_some_and(|a| a.hash == hash);
        if !same || (self.kept_by_its_import(id) && !self.backend.geom_cache_contains(&key)) {
            self.unpinned.insert(id);
        }
    }

    fn contains_transformed_compound(&self, shape: &crate::ir::Shape) -> bool {
        !self.transformed_compounds.is_empty()
            && shape
                .inputs
                .iter()
                .any(|id| self.transformed_compounds.contains(id))
    }

    /// Reuse a boolean result only after its operands have been lowered, so every
    /// recorded placement remains available to the proof and export paths. Never one whose
    /// operands are not what its digest names (a transformed compound, a replaced import).
    fn memoized_boolean_result(
        &mut self,
        shape: &crate::ir::Shape,
        build: impl FnOnce(&mut B) -> Result<Handle, Diagnostic>,
    ) -> Result<Handle, Diagnostic> {
        if self.transformed_compounds.contains(&shape.id)
            || self.contains_transformed_compound(shape)
            || shape.inputs.iter().any(|i| self.unpinned.contains(i))
        {
            return build(self.backend);
        }
        let sid = self
            .memo
            .as_ref()
            .and_then(|p| p.placed_result_of(shape.id));
        if let Some(h) = sid.and_then(|sid| self.memo_instance(sid)) {
            return Ok(h);
        }
        let digest = self
            .boolean_digests
            .as_ref()
            .and_then(|d| d.get(shape.id.0).copied().flatten())
            .filter(|_| {
                self.digests
                    .as_ref()
                    .and_then(|d| d.get(shape.id.0).copied().flatten())
                    .is_none()
            });
        if let Some(key) = digest {
            if let Some(h) = self.backend.geom_cache_load(&key) {
                if let Some(sid) = sid {
                    self.memo_keep(sid, shape.id, h);
                }
                return Ok(h);
            }
        }
        let started = digest.map(|_| std::time::Instant::now());
        let h = build(self.backend)?;
        if let Some(sid) = sid {
            self.memo_keep(sid, shape.id, h);
        }
        if let (Some(key), Some(started)) = (digest, started) {
            if started.elapsed() >= self.backend.geom_cache_min_build() {
                origin::settle(self.design, self.backend, shape.id, h);
                self.backend.geom_cache_store(&key, h);
            }
        }
        Ok(h)
    }

    /// P4: for a `union` served by the geometry cache as `h`, record the placements its
    /// lowering would have recorded — each member's handle (here: the compound's child), in
    /// the same order (a nested union's members before the member itself) — and cache the
    /// member handles. `true` for any other kind (nothing to record), `false` (nothing
    /// recorded) when the compound does not match the union's members.
    fn record_cached_union(&mut self, id: ShapeId, h: Handle) -> bool {
        let mut recorded: Placements = Vec::new();
        if !self.cached_union_placements(id, h, &mut recorded, 0) {
            return false;
        }
        // The union's table explains its members' faces, so it is marked before they are.
        origin::mark(self.design, self.backend, id, h);
        for &(member, child) in &recorded {
            if let Some(slot @ None) = self.cache.get_mut(member.0) {
                *slot = Some(child);
                origin::mark(self.design, self.backend, member, child);
            }
        }
        self.placements.extend(recorded);
        true
    }

    fn cached_union_placements(
        &mut self,
        id: ShapeId,
        h: Handle,
        out: &mut Placements,
        depth: usize,
    ) -> bool {
        let Some(shape) = self.design.shapes.get(id.0) else {
            return false;
        };
        if !matches!(shape.kind, ShapeKind::Union) {
            return true;
        }
        if depth > 256 {
            return false;
        }
        let inputs = shape.inputs.clone();
        let Ok(children) = self.backend.compound_children(h) else {
            return false;
        };
        if children.len() != inputs.len() {
            return false;
        }
        for (input, child) in inputs.into_iter().zip(children) {
            if !self.cached_union_placements(input, child, out, depth + 1) {
                return false;
            }
            out.push((input, child));
        }
        true
    }

    /// P2: a fresh private copy of the kept shape of structure `sid`, or `None` (build it)
    /// when none is kept or the backend refuses — a refusal forgets the entry, so the
    /// shape is rebuilt; never an error, the memo only ever saves work.
    fn memo_instance(&mut self, sid: memo::StructId) -> Option<Handle> {
        let slot = self.backend.geom_memo()?.kept(sid)?;
        let result = self.backend.memo_instance(slot);
        let memo = self.backend.geom_memo()?;
        match result {
            Ok(h) => {
                memo.note_hit();
                Some(h)
            }
            Err(_) => {
                memo.note_fallback(Some(sid));
                None
            }
        }
    }

    /// P2: right after the FIRST build of a structure the design holds more than once,
    /// keep a pristine copy of it (before any consumer sees the shape) for the later
    /// instances, with the origins of its faces. A refusal is counted and ignored (the
    /// instances are then built).
    fn memo_keep(&mut self, sid: memo::StructId, id: ShapeId, h: Handle) {
        if !self.memo.as_ref().is_some_and(|plan| plan.shared(sid)) {
            return;
        }
        match self.backend.geom_memo() {
            Some(memo) if memo.kept(sid).is_none() && memo.has_room() => {}
            _ => return,
        }
        origin::settle(self.design, self.backend, id, h);
        let result = self.backend.memo_keep(h);
        if let Some(memo) = self.backend.geom_memo() {
            match result {
                Ok(slot) => memo.record_kept(sid, slot),
                Err(_) => memo.note_fallback(None),
            }
        }
    }

    /// Build one IR shape (and, recursively, its inputs) with the kernel — the uncached
    /// half of [`lower_shape`](Self::lower_shape), which owns the memo layers.
    fn build_shape(&mut self, id: ShapeId) -> Result<Option<Handle>, Diagnostic> {
        let shape = self.design.shapes.get(id.0).ok_or_else(|| {
            Diagnostic::error(
                format!("internal error: dangling shape id {}", id.0),
                Span::new(0, 0),
            )
            .with_code("E0402")
        })?;
        let span = shape.span;
        check_dimensions(&shape.kind, span)?;

        let handle = match &shape.kind {
            ShapeKind::Axis => {
                // A datum, not geometry: nothing to build.
                return Ok(None);
            }
            ShapeKind::Cylinder { diameter, height } => self
                .backend
                .cylinder(diameter.value, height.value)
                .map_err(|e| e.into_diagnostic(span))?,
            ShapeKind::Cone {
                base_diameter,
                top_diameter,
                height,
            } => self
                .backend
                .cone(base_diameter.value, top_diameter.value, height.value)
                .map_err(|e| e.into_diagnostic(span))?,
            ShapeKind::Box { dx, dy, dz } => self
                .backend
                .box3(dx.value, dy.value, dz.value)
                .map_err(|e| e.into_diagnostic(span))?,
            ShapeKind::Revolve {
                width,
                height,
                angle,
            } => self
                .backend
                .revolve(width.value, height.value, angle.value)
                .map_err(|e| e.into_diagnostic(span))?,
            ShapeKind::Gear {
                module,
                teeth,
                pressure_angle,
                width,
                helix_angle,
            } => {
                let z = teeth.value.round() as u32;
                let profile = crate::gear::involute_profile(module.value, z, pressure_angle.value);
                let r = crate::gear::gear_radii(module.value, z, pressure_angle.value);
                let twist = crate::gear::helix_twist(width.value, helix_angle.value, r.pitch);
                self.backend
                    .gear_prism(&profile, width.value, twist)
                    .map_err(|e| e.into_diagnostic(span))?
            }
            // W3: `sphere(d)` and the general `revolve(profile, angle, axis_offset)` —
            // validation + kernel-failure -> E-code mapping live in `crate::modeling`.
            ShapeKind::SurfacePatch { net } => {
                let cols = net.first().map_or(0, Vec::len);
                if !(2..=MAX_PATCH_SIDE).contains(&cols)
                    || !(2..=MAX_PATCH_SIDE).contains(&net.len())
                    || net.iter().any(|r| r.len() != cols)
                {
                    return Err(Diagnostic::error("invalid surface_patch control net", span)
                        .with_code("E0512"));
                }
                let points: Vec<_> = net.iter().flatten().map(|p| p.map(|q| q.value)).collect();
                self.backend.surface_patch(cols, &points).map_err(|e| {
                    Diagnostic::error(
                        format!("could not build surface_patch: {}", e.message),
                        span,
                    )
                    .with_code("E0512")
                })?
            }
            ShapeKind::Sphere { diameter } => {
                crate::modeling::build_sphere(&mut *self.backend, diameter.value, span)?
            }
            ShapeKind::RevolveProfile {
                profile,
                angle,
                axis_offset,
            } => {
                crate::modeling::check_revolve(angle.value, axis_offset.value, span)?;
                let face = self.profile_face(*profile, span, "the revolve profile face")?;
                crate::modeling::build_revolve_profile(
                    &mut *self.backend,
                    face,
                    angle.value,
                    axis_offset.value,
                    span,
                )?
            }
            ShapeKind::BoreHole { bore } => self.lower_bore_hole(shape, bore.value, span)?,
            ShapeKind::Fillet { radius } => self.lower_fillet(shape, radius.value, span)?,
            ShapeKind::Chamfer { distance } => self.lower_chamfer(shape, distance.value, span)?,
            ShapeKind::FilletIn { radius } => {
                self.lower_round_in(shape, RoundKind::Fillet, radius.value, span)?
            }
            ShapeKind::ChamferIn { distance } => {
                self.lower_round_in(shape, RoundKind::Chamfer, distance.value, span)?
            }
            ShapeKind::Translate { dx, dy, dz } => {
                self.lower_translate(shape, dx.value, dy.value, dz.value, span)?
            }
            ShapeKind::Rotate { ax, ay, az, angle } => {
                self.lower_rotate(shape, ax.value, ay.value, az.value, angle.value, span)?
            }
            ShapeKind::Mirror { nx, ny, nz } => {
                self.lower_mirror(shape, nx.value, ny.value, nz.value, span)?
            }
            ShapeKind::SweptVolume {
                direction,
                travel,
                clearance,
            } => {
                let clearance = clearance.map_or(0.0, |c| c.value);
                self.lower_swept_volume(shape, *direction, travel.value, clearance, span)?
            }
            ShapeKind::Extrude { profile, height } => {
                self.lower_extrude(shape, *profile, height.value, span)?
            }
            ShapeKind::Shell { open, thickness } => {
                self.lower_shell(shape, open, thickness.value, span)?
            }
            ShapeKind::FilletEdges { edges, radius } => {
                self.lower_fillet_edges(shape, edges, radius.value, span)?
            }
            ShapeKind::ChamferEdges { edges, distance } => {
                self.lower_chamfer_edges(shape, edges, distance.value, span)?
            }
            ShapeKind::Sweep { profile, path } => self.lower_sweep(*profile, *path, span)?,
            ShapeKind::Stitch => {
                if !(2..=MAX_STITCH_PATCHES).contains(&shape.inputs.len()) {
                    return Err(
                        Diagnostic::error("stitch needs 2 to 256 patches", span).with_code("E0513")
                    );
                }
                let mut faces = Vec::with_capacity(shape.inputs.len());
                for &id in &shape.inputs {
                    faces.push(self.lower_shape(id)?.ok_or_else(|| {
                        Diagnostic::error("a stitch input is not a surface", span)
                            .with_code("E0513")
                    })?);
                }
                self.backend.stitch(&faces).map_err(|e| {
                    Diagnostic::error(
                        format!(
                            "could not stitch the patches into one closed solid: {}",
                            e.message
                        ),
                        span,
                    )
                    .with_code("E0513")
                })?
            }
            ShapeKind::TrimSurface { bounds } => {
                let error = |message: &str| Diagnostic::error(message, span).with_code("E0515");
                let bounds = bounds.map(|q| q.value);
                if !valid_trim(bounds) {
                    return Err(error(
                        "trim_surface requires 0 <= min < max <= 1 on each axis",
                    ));
                }
                let [patch] = shape.inputs.as_slice() else {
                    return Err(error("trim_surface needs one surface"));
                };
                let face = self
                    .lower_shape(*patch)?
                    .ok_or_else(|| error("missing surface geometry"))?;
                self.backend
                    .trim_surface(face, bounds)
                    .map_err(|e| error(&e.message))?
            }
            ShapeKind::Thicken { distance } => {
                let [patch] = shape.inputs.as_slice() else {
                    return Err(
                        Diagnostic::error("thicken needs one surface", span).with_code("E0514")
                    );
                };
                let face = self.lower_shape(*patch)?.ok_or_else(|| {
                    Diagnostic::error("the thicken input is not a surface", span).with_code("E0514")
                })?;
                self.backend.thicken(face, distance.value).map_err(|e| {
                    Diagnostic::error(
                        format!("could not thicken the patch into a solid: {}", e.message),
                        span,
                    )
                    .with_code("E0514")
                })?
            }
            ShapeKind::SweepSections { profiles, path } => {
                if !(2..=MAX_PROFILE_SECTIONS).contains(&profiles.len()) {
                    return Err(
                        Diagnostic::error("a varying sweep needs 2 to 256 sections", span)
                            .with_code("E0442"),
                    );
                }
                let faces: Vec<_> = profiles
                    .iter()
                    .map(|p| self.profile_face(*p, span, "a sweep section"))
                    .collect::<Result<_, _>>()?;
                let spine = self.design.paths.get(path.0).ok_or_else(|| {
                    Diagnostic::error("a varying sweep has a missing path", span).with_code("E0440")
                })?;
                if let crate::ir::Path::Points { points, up, closed } = spine {
                    if profiles.len() != points.len() {
                        return Err(Diagnostic::error(
                            "a varying sweep needs one profile per path point",
                            span,
                        )
                        .with_code("E0442"));
                    }
                    let spec = crate::modeling::point_path_spec(points, *closed, up);
                    crate::modeling::check_point_path("sweep_sections", &spec, span)?;
                    self.backend
                        .sweep_sections(&faces, &spec)
                        .map_err(|e| crate::modeling::point_path_kernel_error(e, span))?
                } else {
                    let spec = path_wire(spine, span)?;
                    self.backend
                        .analytic_sweep_sections(&faces, &spec.kind)
                        .map_err(|e| {
                            Diagnostic::error(
                                format!(
                                    "could not sweep the sections along the path: {}",
                                    e.message
                                ),
                                span,
                            )
                            .with_code("E0443")
                        })?
                }
            }
            ShapeKind::PlacedLoft { sections } => self.lower_placed_loft(sections, span)?,
            ShapeKind::Loft { profiles, height } => {
                self.lower_loft(shape, profiles, height.value, span)?
            }
            ShapeKind::Union => self.lower_union(shape, span)?,
            ShapeKind::Fuse => self.lower_fuse(shape, span)?,
            ShapeKind::Cut => self.lower_cut(shape, span)?,
            ShapeKind::CutOpt => self.lower_cut_opt(shape, span)?,
            ShapeKind::Intersect => self.lower_intersect(shape, span)?,
            ShapeKind::LinearPattern { count, spacing } => {
                self.lower_linear_pattern(shape, count.value, spacing.value, span)?
            }
            ShapeKind::CircularPattern { count, radius } => {
                self.lower_circular_pattern(shape, count.value, radius.value, span)?
            }
            ShapeKind::ImportedSolid { asset } => {
                let (h, hash) = self.lower_imported_solid(*asset, span)?;
                self.note_import(id, *asset, &hash);
                h
            }
            ShapeKind::ImportedAssembly { asset } => {
                let (h, hash) = self.lower_imported_assembly(*asset, span)?;
                self.note_import(id, *asset, &hash);
                h
            }
            ShapeKind::PocketToFit { mate, fit } => {
                self.lower_pocket_to_fit(shape, *mate, fit.clone(), span)?
            }
            ShapeKind::InsertionBevel {
                mouth,
                mate,
                clearance,
                lead_in,
                fit,
            } => self.lower_insertion_bevel(
                shape,
                mouth,
                *mate,
                clearance.value,
                lead_in.value,
                fit.clone(),
                span,
            )?,
            ShapeKind::InsertionChannel {
                entry,
                clearance,
                mate,
                depth,
                through,
            } => self.lower_insertion_channel(
                shape,
                entry,
                clearance.clone(),
                *mate,
                depth.value,
                *through,
                span,
            )?,
            ShapeKind::Opaque => {
                return Err(Diagnostic::error(
                    "cannot build geometry for an opaque shape (no kernel lowering defined)",
                    span,
                )
                .with_code("E0403"));
            }
        };

        if let Some(slot) = self.cache.get_mut(id.0) {
            *slot = Some(handle);
        }
        Ok(Some(handle))
    }

    /// Lower a `bore_hole(blank, bore, axis)` to `cut(blank, cutter)`, where the
    /// cutter is a coaxial cylinder of the bore diameter, slightly taller than the
    /// blank so it punches cleanly through both end faces (a through-bore => a
    /// tube). The blank is `inputs[0]`; the axis (`inputs[1]`) is a datum and is
    /// not built.
    fn lower_bore_hole(
        &mut self,
        shape: &crate::ir::Shape,
        bore: f64,
        span: Span,
    ) -> Result<Handle, Diagnostic> {
        let blank_id = *shape.inputs.first().ok_or_else(|| {
            Diagnostic::error("bore_hole has no blank to drill into", span).with_code("E0404")
        })?;
        let blank = self.lower_shape(blank_id)?.ok_or_else(|| {
            Diagnostic::error(
                "bore_hole's blank is a construction datum, not a solid",
                span,
            )
            .with_code("E0405")
        })?;
        // The cutter must span the blank's full `+Z` extent on the bore axis to punch
        // through. Read that exact interval from the IR (transform-aware: it FOLLOWS a
        // pure-`+Z` move and a `+Z` rotation, both of which the bore commutes with);
        // add a margin on each end so the boolean produces clean through-faces rather
        // than a coincident-face sliver. A blank with no IR-knowable on-axis extent (an
        // imported B-rep, a union, an XY move off the bore axis, or a rotation off `+Z`)
        // is E0465 — never a silent shallow / mispositioned pocket.
        let (z0, z1) =
            crate::history::shape_z_interval(self.design, blank_id).ok_or_else(|| {
                Diagnostic::error(
                    "bore_hole cannot determine the blank's +Z extent on the bore axis: the blank \
                 is not a cylinder/box/gear-derived solid on the +Z axis at the origin. A +Z \
                 move is fine and a rotation about +Z is fine, but an XY move (off the bore \
                 axis), a rotation off +Z, a union, or an imported B-rep has no IR-knowable \
                 through-extent — bore a single heightable blank, or bore BEFORE you union/import.",
                    span,
                )
                .with_code("E0465")
            })?;
        let span_z = z1 - z0;
        let margin = 1.0_f64.max(span_z * 0.1);
        let cutter_height = span_z + 2.0 * margin;
        finite_param(cutter_height, "bore cutter height", span)?;
        let cutter = self
            .backend
            .cylinder(bore, cutter_height)
            .map_err(|e| e.into_diagnostic(span))?;
        // Place the cutter to span [z0 - margin, z1 + margin] — follows a +Z-moved blank.
        let cutter = self
            .backend
            .translate(cutter, 0.0, 0.0, z0 - margin)
            .map_err(|e| e.into_diagnostic(span))?;
        self.backend
            .construct(BooleanOp::Cut, &[blank, cutter])
            .map_err(|e| e.into_diagnostic(span))
    }

    /// Lower a `fillet(solid, radius)` to a [`GeometryBackend::fillet`] that rounds
    /// ALL edges of the base solid (`inputs[0]`) with the uniform `radius`. The base
    /// solid is built first; the fillet is applied to that single handle.
    ///
    /// Positivity is enforced HERE, at the kernel boundary, mirroring the box
    /// (E0422) and gear (E0404) positivity guards (`radius` is a runtime value, so
    /// this is the same lowering-time guard those use, not a static type-check):
    ///  - a non-positive (or non-finite) `radius` => E0429 (a degenerate round).
    ///
    /// A radius too large for the smallest edge makes the kernel fillet fail to
    /// converge; the backend reports that as an `Err`, which becomes E0430 here — a
    /// clean, localized diagnostic, never a crash.
    fn lower_fillet(
        &mut self,
        shape: &crate::ir::Shape,
        radius: f64,
        span: Span,
    ) -> Result<Handle, Diagnostic> {
        finite_param(radius, "fillet radius", span)?;
        // A non-positive radius rounds nothing (or inverts): degenerate. Reject it
        // before the kernel, like the box positivity guard (E0422) does.
        if radius <= 0.0 {
            return Err(
                Diagnostic::error("a fillet's radius must be positive", span).with_code("E0429"),
            );
        }
        // The base solid is inputs[0]; build it, then round all its edges.
        let base_id = *shape.inputs.first().ok_or_else(|| {
            Diagnostic::error("fillet has no base solid to round", span).with_code("E0429")
        })?;
        let base = self.lower_shape(base_id)?.ok_or_else(|| {
            Diagnostic::error("fillet's base is a construction datum, not a solid", span)
                .with_code("E0407")
        })?;
        // A radius too large for the smallest edge makes the kernel fillet fail; map
        // that backend failure to E0430 (a localized, fix-able diagnostic) rather
        // than letting it surface as a raw kernel message — never a crash.
        self.backend.fillet(base, radius).map_err(|e| {
            let span = e.span.unwrap_or(span);
            Diagnostic::error(
                format!(
                    "could not fillet all edges at radius {radius}mm — the radius is likely too \
                     large for the smallest edge (kernel: {})",
                    e.message
                ),
                span,
            )
            .with_code("E0430")
        })
    }

    /// Lower a [`ShapeKind::ImportedSolid`] (Pillar 5) to a real B-rep by READING the
    /// asset file — the ONLY place the file is touched (never the fuel-limited
    /// evaluator: the no-I/O-in-eval rule §4.1). The asset descriptor (path + format)
    /// lives in [`Design::imported_assets`]; the recorded path was already
    /// sandbox-validated (E0389) at module load.
    ///
    /// Dispatches by format to [`GeometryBackend::import_step`] /
    /// [`GeometryBackend::import_stl`], each of which gates on the kernel reader's
    /// done-flag and a non-null solid. Every failure is a localized, fix-able E-code,
    /// never a panic or half/null shape:
    ///  - a MISSING / UNREADABLE file => E0445;
    ///  - an asset that, RE-CANONICALIZED at this build-time read, resolves OUTSIDE the
    ///    project root (a symlink swapped in after the load-time E0389 check — a TOCTOU
    ///    escape), or whose canonicalization fails => E0458 (refused before any read);
    ///  - a present-but-MALFORMED file, or a reader that yields NO solid => E0446;
    ///  - an asset whose content hash could NOT be computed (an I/O error after the
    ///    read, or an empty hash) => E0457 (a determinism guard, never a silent skip).
    ///
    /// (An UNSUPPORTED extension is E0447, already caught in the evaluator before any
    /// read — a pure path-string check — so a malformed-format asset never reaches a
    /// kernel reader.)
    ///
    /// Returns the solid with the hash of the bytes it was built from.
    fn lower_imported_solid(
        &mut self,
        asset: crate::ir::AssetId,
        span: Span,
    ) -> Result<(Handle, String), Diagnostic> {
        // Resolve the descriptor + run the build-time read gate (E0402/E0445/E0458) shared
        // with `lower_imported_assembly`.
        let (path, format, desc_path) = self.asset_read_path(asset, span)?;
        // Read the B-rep via the format-appropriate backend reader. A present file
        // that the reader rejects (malformed STEP / empty STL / no solid) is E0446.
        // A `#product` selector reads only that STEP product (E0498 when none has the
        // name).
        if let Some(product) = self.design.asset_products.get(&asset) {
            // The design's other products of the same file: the backend may read them from
            // this import's one transfer of it (`import_step_product_among`).
            let this = self.design.imported_assets.get(asset.0).map(|a| &a.path);
            let others: Vec<String> = self
                .design
                .asset_products
                .iter()
                .filter(|&(a, p)| {
                    *a != asset
                        && p != product
                        && self.design.imported_assets.get(a.0).map(|d| &d.path) == this
                })
                .map(|(_, p)| p.clone())
                .collect::<std::collections::BTreeSet<_>>()
                .into_iter()
                .collect();
            let (handle, hash) = self
                .backend
                .import_step_product_among(&path, product, &others)
                .map_err(|e| {
                    let span = e.span.unwrap_or(span);
                    let missing = e.message.contains("no product named");
                    Diagnostic::error(
                        if missing {
                            format!(
                                "imported geometry `{desc_path}` has no product named `{product}` \
                                 (kernel: {})",
                                e.message
                            )
                        } else {
                            format!(
                                "could not read imported geometry `{desc_path}#{product}`: the \
                                 file is malformed or the product holds no solid (kernel: {})",
                                e.message
                            )
                        },
                        span,
                    )
                    .with_code(if missing { "E0498" } else { "E0446" })
                })?;
            if hash.is_empty() {
                return Err(hash_guard_diag(&desc_path, span));
            }
            return Ok((handle, hash));
        }
        let result = match format {
            crate::ir::AssetFormat::Step => self.backend.import_step(&path),
            crate::ir::AssetFormat::Stl => self.backend.import_stl(&path),
        };
        let (handle, hash) = result.map_err(|e| {
            let span = e.span.unwrap_or(span);
            Diagnostic::error(
                format!(
                    "could not read imported geometry `{}`: the file is malformed or contains no \
                     solid (kernel: {})",
                    desc_path, e.message
                ),
                span,
            )
            .with_code("E0446")
        })?;
        // The content hash is the per-build DETERMINISM GUARD (§4.2): a hash that cannot be
        // taken is a hard E0457, never a silent skip, and one that differs from what the
        // content digests were made from keeps the build out of the geometry cache
        // (`note_import`). It is not stored back on the IR node: a persisted build
        // fingerprint that rejects a stale build is future work (the Approach-C manifest, §6
        // Phase 4).
        if hash.is_empty() {
            return Err(hash_guard_diag(&desc_path, span));
        }
        Ok((handle, hash))
    }

    /// The build-time asset-read GATE shared by `lower_imported_solid` and
    /// `lower_imported_assembly` (assembly-motion inference M0): resolve the descriptor
    /// (E0402 on a dangling id), confirm the file EXISTS at build time (E0445), and
    /// RE-VALIDATE its now-existing real path against the load-time project root (E0458,
    /// the TOCTOU guard) BEFORE any read. Returns the read path, the asset format, and the
    /// descriptor's recorded path string (for diagnostics). Every failure is a localized
    /// diagnostic, never a panic.
    fn asset_read_path(
        &self,
        asset: crate::ir::AssetId,
        span: Span,
    ) -> Result<(std::path::PathBuf, crate::ir::AssetFormat, String), Diagnostic> {
        let desc = self.design.imported_assets.get(asset.0).ok_or_else(|| {
            Diagnostic::error(
                format!("internal error: dangling imported-asset id {}", asset.0),
                span,
            )
            .with_code("E0402")
        })?;
        let path = std::path::Path::new(&desc.path);
        // A missing/unreadable file is E0445 — caught BEFORE the kernel reader, so a
        // resolved-but-absent asset is a clean, localized diagnostic (the design's
        // build-time guard), distinct from a malformed-but-present file (E0446).
        if !path.is_file() {
            return Err(Diagnostic::error(
                format!(
                    "cannot read imported geometry `{}`: the asset file is missing or unreadable \
                     at build time",
                    desc.path
                ),
                span,
            )
            .with_code("E0445"));
        }
        // SECURITY (E0458, TOCTOU guard): the asset path was sandbox-validated (E0389)
        // at module-LOAD time, but the file is only READ at BUILD time (the
        // no-I/O-in-eval rule), so the filesystem may have changed in between. A
        // missing in-tree intermediate directory present at check time can be replaced
        // by a SYMLINK pointing OUTSIDE the project root before the build — the
        // load-time check, which accepted the then-absent asset, cannot see that. The
        // file now EXISTS, so `std::fs::canonicalize` resolves EVERY symlink in EVERY
        // component to its real on-disk target; we re-bound that real target against
        // the project root captured at load time and REFUSE to read anything that
        // escapes. A canonicalize failure (a race that removed the file) is the E-code,
        // never a panic. With no recorded root (a hand-built descriptor that never
        // passed the rooted loader) there is nothing to bound, so the check is skipped.
        if let Some(root) = &desc.root {
            let real = std::fs::canonicalize(path).map_err(|e| {
                Diagnostic::error(
                    format!(
                        "cannot resolve imported geometry `{}` at build time: {} — refusing to read",
                        desc.path, e
                    ),
                    span,
                )
                .with_code("E0458")
            })?;
            if crate::module::asset_escapes_root(std::path::Path::new(root), &real) {
                return Err(Diagnostic::error(
                    format!(
                        "imported geometry `{}` resolves outside the project root at build time \
                         (possible symlink swap) — refusing to read",
                        desc.path
                    ),
                    span,
                )
                .with_code("E0458"));
            }
        }
        Ok((path.to_path_buf(), desc.format, desc.path.clone()))
    }

    /// Lower a [`crate::ir::ShapeKind::ImportedAssembly`] (assembly-motion inference M0):
    /// EXPLODE a foreign MULTI-BODY STEP into its N DISTINCT, NON-FUSED solids and group
    /// them into a COMPOUND — the inverse of the compound export. This is the ONLY place
    /// the asset file is touched (never the fuel-limited evaluator: the no-I/O-in-eval
    /// rule). Reuses the SAME build-time read gate as [`Self::lower_imported_solid`]
    /// (E0402/E0445/E0458), then:
    ///  - a STEP asset is exploded by [`GeometryBackend::import_assembly`] into canonically
    ///    ordered member handles (sorted by centroid, then volume — never `TopExp` order);
    ///  - an STL asset is a facet mesh with NO separable analytic solids => E0448 (there is
    ///    nothing to explode into distinct members);
    ///  - a STEP that reads but yields no separable solid => E0448; a symmetric-twin pair
    ///    that cannot be canonically ordered => E0466 (both surfaced by the backend);
    ///  - an un-hashable asset => E0457 (the determinism guard).
    ///
    /// The members are grouped with [`GeometryBackend::compound`] — a NON-fused grouping,
    /// exactly as `union`/`assembly` lower, so the inter-part clearance gap survives. NEVER
    /// a boolean fuse (that would weld the parts into one body). A lone member (N == 1) is
    /// returned directly (a compound of one is that one), matching `lower_union`.
    ///
    /// Returns the group with the hash of the bytes it was built from.
    fn lower_imported_assembly(
        &mut self,
        asset: crate::ir::AssetId,
        span: Span,
    ) -> Result<(Handle, String), Diagnostic> {
        let (handles, hash) = self.explode_assembly_members(asset, span)?;
        // A lone member is itself the deliverable (a compound of one is that one).
        if handles.len() == 1 {
            return Ok((handles[0], hash));
        }
        // Group the N distinct members into a COMPOUND — a non-fused grouping (the
        // clearance gap survives), exactly as `lower_union` does. NEVER a boolean fuse.
        let group = self
            .backend
            .compound(&handles)
            .map_err(|e| e.into_diagnostic(span))?;
        Ok((group, hash))
    }

    /// Explode a [`crate::ir::ShapeKind::ImportedAssembly`] into its N DISTINCT, NON-FUSED
    /// member handles in the backend's STABLE CANONICAL order (centroid, then volume) —
    /// the shared core of [`Self::lower_imported_assembly`] (which then compounds them) and
    /// the assembly-motion INFERENCE (which needs the separate members, not the compound).
    ///
    /// Reuses the SAME build-time read gate as [`Self::lower_imported_solid`]
    /// (E0402/E0445/E0458), routes an STL to E0448 (a mesh has no separable solids), and
    /// enforces the E0457 hash / non-empty guards. NEVER compounds or fuses — the caller
    /// decides how to group the members. The hash of the file's bytes comes with them.
    fn explode_assembly_members(
        &mut self,
        asset: crate::ir::AssetId,
        span: Span,
    ) -> Result<(Vec<Handle>, String), Diagnostic> {
        let (path, format, desc_path) = self.asset_read_path(asset, span)?;
        // Only a STEP carries separable analytic solids. An STL is a triangle mesh — a
        // single facet shell with no `TopAbs_SOLID` to name — so it has no distinct
        // members to explode (E0448, the same "no clean analytic feature" class the mate
        // resolver uses for a mesh).
        if format == crate::ir::AssetFormat::Stl {
            return Err(Diagnostic::error(
                format!(
                    "cannot explode imported assembly `{}`: an STL mesh has no separable analytic \
                     solids to split into distinct assembly members (supply a multi-body STEP)",
                    desc_path
                ),
                span,
            )
            .with_code("E0448"));
        }
        let (handles, hash) = self.backend.import_assembly(&path).map_err(|e| {
            let span = e.span.unwrap_or(span);
            // The backend tags a no-separable-solid explode with E0448 and an
            // un-orderable symmetric-twin pair with E0466; a plain malformed read has no
            // code and falls back to E0446 (the read-failure class).
            let code = e.code.clone().unwrap_or_else(|| "E0446".to_string());
            Diagnostic::error(
                format!(
                    "could not explode imported assembly `{}` into distinct members (kernel: {})",
                    desc_path, e.message
                ),
                span,
            )
            .with_code(code)
        })?;
        // The per-build DETERMINISM GUARD (§4.2), identical to `lower_imported_solid`.
        if hash.is_empty() {
            return Err(hash_guard_diag(&desc_path, span));
        }
        // Defensive: the backend throws E0448 on an empty explode, but never trust a hollow
        // Ok — an empty member set has nothing to build.
        if handles.is_empty() {
            return Err(Diagnostic::error(
                format!(
                    "imported assembly `{}` exploded to no members — nothing to build",
                    desc_path
                ),
                span,
            )
            .with_code("E0448"));
        }
        Ok((handles, hash))
    }

    /// Lower a `chamfer(solid, distance)` to a [`GeometryBackend::chamfer`] that
    /// bevels ALL edges of the base solid (`inputs[0]`) with the uniform setback
    /// `distance`. The base solid is built first; the chamfer is applied to that
    /// single handle.
    ///
    /// Positivity is enforced HERE, at the kernel boundary, mirroring the fillet
    /// (E0429) positivity guard (`distance` is a runtime value, so this is the same
    /// lowering-time guard, not a static type-check):
    ///  - a non-positive (or non-finite) `distance` => E0432 (a degenerate bevel).
    ///
    /// A distance too large for the smallest edge makes the kernel chamfer fail to
    /// converge; the backend reports that as an `Err`, which becomes E0433 here — a
    /// clean, localized diagnostic, never a crash.
    fn lower_chamfer(
        &mut self,
        shape: &crate::ir::Shape,
        distance: f64,
        span: Span,
    ) -> Result<Handle, Diagnostic> {
        finite_param(distance, "chamfer distance", span)?;
        // A non-positive distance bevels nothing (or inverts): degenerate. Reject it
        // before the kernel, like the fillet positivity guard (E0429) does.
        if distance <= 0.0 {
            return Err(
                Diagnostic::error("a chamfer's distance must be positive", span).with_code("E0432"),
            );
        }
        // The base solid is inputs[0]; build it, then bevel all its edges.
        let base_id = *shape.inputs.first().ok_or_else(|| {
            Diagnostic::error("chamfer has no base solid to bevel", span).with_code("E0432")
        })?;
        let base = self.lower_shape(base_id)?.ok_or_else(|| {
            Diagnostic::error("chamfer's base is a construction datum, not a solid", span)
                .with_code("E0407")
        })?;
        // A distance too large for the smallest edge makes the kernel chamfer fail;
        // map that backend failure to E0433 (a localized, fix-able diagnostic) rather
        // than letting it surface as a raw kernel message — never a crash.
        self.backend.chamfer(base, distance).map_err(|e| {
            let span = e.span.unwrap_or(span);
            Diagnostic::error(
                format!(
                    "could not chamfer all edges at distance {distance}mm — the distance is likely \
                     too large for the smallest edge (kernel: {})",
                    e.message
                ),
                span,
            )
            .with_code("E0433")
        })
    }

    /// Lower a `fillet_in(solid, radius, region)` / `chamfer_in(solid, distance, region)`
    /// ([`ShapeKind::FilletIn`] / [`ShapeKind::ChamferIn`]) to the backend's
    /// REGION-SELECTED [`GeometryBackend::fillet_in`] / [`GeometryBackend::chamfer_in`].
    /// The base solid is `inputs[0]`, the selecting region `inputs[1]`; both are built
    /// first, then the backend rounds/bevels exactly the edges of the base lying entirely
    /// inside-or-on the region (the geometric containment rule documented on the trait).
    ///
    /// Every failure is a localized E-code (the all-edges `fillet`/`chamfer` family):
    ///  - a non-finite size => E0408; a non-positive one => E0429 (fillet) / E0432
    ///    (chamfer), rejected before the kernel;
    ///  - a region that selects NO edge => E0483 (the backend tags its `Err` with the
    ///    code), never a silent no-op;
    ///  - a kernel round/bevel failure => E0430 (fillet) / E0433 (chamfer), naming the
    ///    size and (via the kernel message) the selected edge count.
    fn lower_round_in(
        &mut self,
        shape: &crate::ir::Shape,
        kind: RoundKind,
        size: f64,
        span: Span,
    ) -> Result<Handle, Diagnostic> {
        let (op, what, size_code, fail_code) = match kind {
            RoundKind::Fillet => ("fillet_in", "radius", "E0429", "E0430"),
            RoundKind::Chamfer => ("chamfer_in", "distance", "E0432", "E0433"),
        };
        finite_param(size, &format!("{op} {what}"), span)?;
        if size <= 0.0 {
            return Err(
                Diagnostic::error(format!("{op}'s {what} must be positive"), span)
                    .with_code(size_code),
            );
        }
        let base_id = *shape.inputs.first().ok_or_else(|| {
            Diagnostic::error(format!("{op} has no base solid"), span).with_code(size_code)
        })?;
        let region_id = *shape.inputs.get(1).ok_or_else(|| {
            Diagnostic::error(format!("{op} has no region solid"), span).with_code("E0483")
        })?;
        let base = self.lower_shape(base_id)?.ok_or_else(|| {
            Diagnostic::error(
                format!("{op}'s base is a construction datum, not a solid"),
                span,
            )
            .with_code("E0407")
        })?;
        let region = self.lower_shape(region_id)?.ok_or_else(|| {
            Diagnostic::error(
                format!("{op}'s region is a construction datum, not a solid"),
                span,
            )
            .with_code("E0407")
        })?;
        let result = match kind {
            RoundKind::Fillet => self.backend.fillet_in(base, region, size),
            RoundKind::Chamfer => self.backend.chamfer_in(base, region, size),
        };
        result.map_err(|e| {
            let span = e.span.unwrap_or(span);
            // The backend writes the COMPLETE E0483 explanation — an empty selection (the
            // containment rule + the sharp edges poking out of the region), a tangent-chain
            // escape (where the chain leaves the region), kernel-declined seeds (which
            // edges) — so only the op is added here; never re-worded by guessing the case.
            if e.code.as_deref() == Some("E0483") {
                return Diagnostic::error(format!("{op}: {}", e.message), span).with_code("E0483");
            }
            let verb = match kind {
                RoundKind::Fillet => "fillet",
                RoundKind::Chamfer => "chamfer",
            };
            Diagnostic::error(
                format!(
                    "could not {verb} the region-selected edges at {what} {size}mm — the {what} is \
                     likely too large for the shortest selected edge or its adjacent faces \
                     (kernel: {})",
                    e.message
                ),
                span,
            )
            .with_code(fail_code)
        })
    }

    /// Lower a `move(solid, dx, dy, dz)` ([`ShapeKind::Translate`]) to a
    /// [`GeometryBackend::translate`] — a rigid `gp_Trsf` translation of the base
    /// solid (`inputs[0]`) by `(dx, dy, dz)` mm. A pure rigid motion: volume and
    /// shape are preserved, only the position changes.
    ///
    /// A non-finite delta is rejected HERE, at the kernel boundary, with E0408 (via
    /// [`finite_param`]), mirroring the box (E0422) finiteness guard. The `(0,0,0)`
    /// translation is a VALID identity — there is no positivity guard (unlike
    /// fillet/box): a zero or negative delta is a legitimate move. A backend
    /// translation failure (it should not fail for a finite delta) surfaces as a
    /// localized E0408, never a panic.
    fn lower_translate(
        &mut self,
        shape: &crate::ir::Shape,
        dx: f64,
        dy: f64,
        dz: f64,
        span: Span,
    ) -> Result<Handle, Diagnostic> {
        finite_param(dx, "move dx", span)?;
        finite_param(dy, "move dy", span)?;
        finite_param(dz, "move dz", span)?;
        // The base solid is inputs[0]; build it, then translate it.
        let base_id = *shape.inputs.first().ok_or_else(|| {
            Diagnostic::error("move has no base solid to translate", span).with_code("E0408")
        })?;
        let base = self.lower_shape(base_id)?.ok_or_else(|| {
            Diagnostic::error("move's base is a construction datum, not a solid", span)
                .with_code("E0407")
        })?;
        self.backend
            .translate(base, dx, dy, dz)
            .map_err(|e| e.into_diagnostic(span))
    }

    /// Lower a `rotate(solid, ax, ay, az, angle)` ([`ShapeKind::Rotate`]) to a
    /// [`GeometryBackend::rotate`] — a rigid `gp_Trsf` rotation of the base solid
    /// (`inputs[0]`) about the axis direction `(ax, ay, az)` through the global
    /// origin by `angle` radians. A pure rigid motion: volume and shape are
    /// preserved.
    ///
    /// Degeneracy is enforced HERE, at the kernel boundary, mirroring the box (E0422)
    /// positivity guard:
    ///  - a non-finite component/angle => E0408 (via [`finite_param`]);
    ///  - a ZERO axis direction `(0, 0, 0)` has no rotation axis => E0464 (a
    ///    localized, fix-able diagnostic, enforced in datum-core so EVERY backend —
    ///    the OCCT kernel and the stub — rejects it identically, not just the kernel).
    ///
    /// The `angle == 0` rotation is a VALID identity. A backend rotation failure
    /// surfaces as a localized E0408, never a panic.
    fn lower_rotate(
        &mut self,
        shape: &crate::ir::Shape,
        ax: f64,
        ay: f64,
        az: f64,
        angle: f64,
        span: Span,
    ) -> Result<Handle, Diagnostic> {
        finite_param(ax, "rotate axis x", span)?;
        finite_param(ay, "rotate axis y", span)?;
        finite_param(az, "rotate axis z", span)?;
        finite_param(angle, "rotate angle", span)?;
        // A zero direction vector names no rotation axis: the rotation is undefined.
        // Reject it before the kernel (the OCCT backend would also error, but a
        // datum-core guard makes the diagnostic uniform across backends — the stub
        // does NOT validate), like the box positivity guard (E0422) does. Tolerance,
        // not exact float `== 0`, so a vanishingly-short direction is caught too.
        if ax * ax + ay * ay + az * az <= f64::EPSILON {
            return Err(Diagnostic::error(
                "a rotate's axis direction (ax, ay, az) must be non-zero — \
                 (0, 0, 0) names no rotation axis",
                span,
            )
            .with_code("E0464"));
        }
        // The base solid is inputs[0]; build it, then rotate it. (E0408, not E0464:
        // E0464 is reserved for the zero-axis case above. A missing base is the
        // generic "cannot build geometry" guard, like lower_translate / fillet use —
        // unreachable in practice since typeck requires a Solid first argument.)
        let base_id = *shape.inputs.first().ok_or_else(|| {
            Diagnostic::error("rotate has no base solid to rotate", span).with_code("E0408")
        })?;
        let base = self.lower_shape(base_id)?.ok_or_else(|| {
            Diagnostic::error("rotate's base is a construction datum, not a solid", span)
                .with_code("E0407")
        })?;
        self.backend
            .rotate(base, ax, ay, az, angle)
            .map_err(|e| e.into_diagnostic(span))
    }

    /// Lower a `swept_volume(solid, dx, dy, dz, travel[, clearance])`
    /// ([`ShapeKind::SweptVolume`]) to a [`GeometryBackend::swept_volume`]. A direction of no
    /// length, a travel that is not positive or a negative clearance is E0966 — checked HERE so the diagnostic is uniform across backends; a
    /// sweep the kernel cannot build is E0967.
    fn lower_swept_volume(
        &mut self,
        shape: &crate::ir::Shape,
        direction: [f64; 3],
        travel: f64,
        clearance: f64,
        span: Span,
    ) -> Result<Handle, Diagnostic> {
        for (x, name) in direction.into_iter().zip(["x", "y", "z"]) {
            finite_param(x, &format!("swept_volume direction {name}"), span)?;
        }
        finite_param(travel, "swept_volume travel", span)?;
        finite_param(clearance, "swept_volume clearance", span)?;
        let length2: f64 = direction.iter().map(|x| x * x).sum();
        if length2 <= f64::EPSILON || !length2.is_finite() || travel <= 0.0 {
            return Err(Diagnostic::error(
                "a swept_volume needs a direction (dx, dy, dz) other than (0, 0, 0) and a \
                 travel greater than 0mm",
                span,
            )
            .with_code("E0966"));
        }
        if clearance < 0.0 {
            return Err(Diagnostic::error(
                "a swept_volume's clearance must not be negative (leave it out for none)",
                span,
            )
            .with_code("E0966"));
        }
        let base_id = *shape.inputs.first().ok_or_else(|| {
            Diagnostic::error("swept_volume has no solid to move", span).with_code("E0408")
        })?;
        let base = self.lower_shape(base_id)?.ok_or_else(|| {
            Diagnostic::error(
                "swept_volume's part is a construction datum, not a solid",
                span,
            )
            .with_code("E0407")
        })?;
        self.backend
            .swept_volume(base, direction, travel, clearance)
            .map_err(|e| Diagnostic::error(e.message, span).with_code("E0967"))
    }

    /// Lower a `mirror(solid, nx, ny, nz)` ([`ShapeKind::Mirror`]) to a
    /// [`GeometryBackend::mirror`]: the base solid (`inputs[0]`) reflected across the
    /// plane through its local origin with normal `(nx, ny, nz)`. A non-finite
    /// component is E0408; a zero (or vanishingly short) normal names no plane and is
    /// E0489 — checked HERE so the diagnostic is uniform across backends.
    fn lower_mirror(
        &mut self,
        shape: &crate::ir::Shape,
        nx: f64,
        ny: f64,
        nz: f64,
        span: Span,
    ) -> Result<Handle, Diagnostic> {
        finite_param(nx, "mirror normal x", span)?;
        finite_param(ny, "mirror normal y", span)?;
        finite_param(nz, "mirror normal z", span)?;
        if nx * nx + ny * ny + nz * nz <= f64::EPSILON {
            return Err(Diagnostic::error(
                "a mirror's plane normal (nx, ny, nz) must be non-zero — (0, 0, 0) names no \
                 mirror plane (e.g. mirror(s, 1, 0, 0) reflects x → −x)",
                span,
            )
            .with_code("E0489"));
        }
        let base_id = *shape.inputs.first().ok_or_else(|| {
            Diagnostic::error("mirror has no base solid to reflect", span).with_code("E0408")
        })?;
        let base = self.lower_shape(base_id)?.ok_or_else(|| {
            Diagnostic::error("mirror's base is a construction datum, not a solid", span)
                .with_code("E0407")
        })?;
        self.backend
            .mirror(base, nx, ny, nz)
            .map_err(|e| e.into_diagnostic(span))
    }

    /// Build the planar section FACE of profile `pid`: walk its (linear) op chain —
    /// `offset_profile`/`fillet_profile` nodes — ITERATIVELY down to the primitive base
    /// (bounded by the arena size, so a malformed cycle cannot loop), build the
    /// primitive face — a `circle_profile` as its EXACT [`circle_outline`], a
    /// `rounded_rect_profile` as its EXACT [`rounded_rect_outline`] and a builder outline
    /// with its exact arcs ([`GeometryBackend::profile_outline`]), every other (polygonal)
    /// primitive from its DETERMINISTIC `datum-core` polygon ([`profile_polygon`]) — then
    /// apply the ops innermost-first.
    ///
    /// Errors: a degenerate primitive E0439 / invalid polygon E0486 (from
    /// [`profile_polygon`]); the primitive face's kernel build E0443 (`what` names the
    /// consumer, e.g. "the extrude profile face"); an offset that collapses/splits or
    /// fails E0487; a fillet that does not fit or fails E0488 ([`fillet_corners`]
    /// decides the corners and the exact fit for corner-addressable bases).
    fn profile_face(
        &mut self,
        pid: ProfileId,
        span: Span,
        what: &str,
    ) -> Result<Handle, Diagnostic> {
        let design = self.design;
        let dangling = |id: ProfileId| {
            Diagnostic::error(
                format!("internal error: dangling profile id {}", id.0),
                span,
            )
            .with_code("E0439")
        };
        let mut ops: Vec<ProfileId> = Vec::new();
        let mut cur = pid;
        let mut guard = design.profiles.len() + 1;
        let base = loop {
            if guard == 0 {
                return Err(Diagnostic::error(
                    "internal error: a profile operation chain is cyclic",
                    span,
                )
                .with_code("E0439"));
            }
            guard -= 1;
            match design.profiles.get(cur.0).ok_or_else(|| dangling(cur))? {
                Profile::Offset { base, .. } | Profile::Fillet { base, .. } => {
                    ops.push(cur);
                    cur = *base;
                }
                prim => break prim,
            }
        };
        let built = match base {
            Profile::Outline { vertices } => {
                // A builder outline: its EXACT arcs go to the kernel (validated and wound
                // CCW here, on its deterministic polygon).
                let outline = outline_ccw(&outline_points(vertices)).map_err(|m| {
                    Diagnostic::error(
                        format!("internal error: invalid builder outline: {m}"),
                        span,
                    )
                    .with_code("E0439")
                })?;
                self.backend.profile_outline(&outline)
            }
            Profile::Ellipse { w, h } => {
                let (rx, ry) = ellipse_radii(w.value, h.value, span)?;
                self.backend.profile_ellipse(rx, ry)
            }
            Profile::Spline { .. } => {
                let points = profile_polygon(base, span)?;
                self.backend.profile_spline(&points)
            }
            // A circle is the EXACT circle: two true half-circle edges, no polygon.
            Profile::Circle { d } => {
                let r = circle_radius(d.value, span)?;
                self.backend.profile_outline(&circle_outline((0.0, 0.0), r))
            }
            // A rounded rectangle is EXACT: four lines and four true quarter arcs.
            Profile::RoundedRect { w, h, r } => {
                let (w, h, r) = rounded_rect_dims(w.value, h.value, r.value, span)?;
                self.backend.profile_outline(&rounded_rect_outline(w, h, r))
            }
            _ => {
                let polygon = profile_polygon(base, span)?;
                self.backend.profile(&polygon)
            }
        };
        let mut face = built.map_err(|e| {
            let span = e.span.unwrap_or(span);
            Diagnostic::error(
                format!("could not build {what} (kernel: {})", e.message),
                span,
            )
            .with_code("E0443")
        })?;
        for &op in ops.iter().rev() {
            match design.profiles.get(op.0).ok_or_else(|| dangling(op))? {
                Profile::Offset { distance, .. } => {
                    finite_param(distance.value, "offset_profile distance", span)?;
                    // A zero offset is the identity (the kernel would reject it).
                    if distance.value == 0.0 {
                        continue;
                    }
                    face = self
                        .backend
                        .offset_profile(face, distance.value)
                        .map_err(|e| {
                            Diagnostic::error(
                                format!(
                                    "offset_profile by {}mm failed: {} (an inward offset deeper \
                                 than the outline's narrowest half-width collapses or splits it)",
                                    distance.value, e.message
                                ),
                                e.span.unwrap_or(span),
                            )
                            .with_code("E0487")
                        })?;
                }
                Profile::Fillet { base, radii } => {
                    let corners = fillet_corners(design, *base, radii, span)?;
                    let uniform = match radii {
                        crate::ir::FilletRadii::Uniform(r) => r.value,
                        crate::ir::FilletRadii::PerCorner(_) => 0.0,
                    };
                    let list = corners.unwrap_or_default();
                    face = self
                        .backend
                        .fillet_profile(face, uniform, &list)
                        .map_err(|e| {
                            Diagnostic::error(
                                format!("fillet_profile failed: {}", e.message),
                                e.span.unwrap_or(span),
                            )
                            .with_code("E0488")
                        })?;
                }
                _ => return Err(dangling(op)),
            }
        }
        Ok(face)
    }

    /// Lower an `extrude(profile, height, axis)` to the profile's section face
    /// (`profile_face`: a circle / rounded rectangle / builder outline exact, a
    /// polygonal primitive its deterministic polygon) followed
    /// by a [`GeometryBackend::extrude`] (a prism `height` along `+Z`). The axis is
    /// `inputs[0]`, a pure datum (not built); the prism is raised along `+Z`, the
    /// convention every builder shares.
    ///
    /// Degeneracy is enforced HERE, at the kernel boundary, mirroring the box (E0422)
    /// positivity guard (the dimensions are runtime values):
    ///  - a degenerate profile dimension / a `< 3`-sided regular profile => E0439
    ///    (raised inside [`profile_polygon`]),
    ///  - a non-positive (or non-finite) `height` => E0441,
    ///  - a kernel build failure (the prism could not be formed) => E0443.
    fn lower_extrude(
        &mut self,
        // The axis is `inputs[0]`, a pure datum (not built); the prism is always
        // raised along `+Z` (the shared builder convention), so the shape's inputs
        // are not consulted here — the profile + height fully determine the solid.
        _shape: &crate::ir::Shape,
        profile_id: ProfileId,
        height: f64,
        span: Span,
    ) -> Result<Handle, Diagnostic> {
        finite_param(height, "extrude height", span)?;
        // A non-positive height extrudes nothing (a zero-volume prism). Reject it
        // before the kernel, like the box positivity guard (E0422) does.
        if height <= 0.0 {
            return Err(
                Diagnostic::error("an extrude's height must be positive", span).with_code("E0441"),
            );
        }
        // A text is a group of solids, one or more for each letter.
        if let Some(Profile::Text(text)) = self.design.profiles.get(profile_id.0) {
            return crate::text::extrude(self.backend, text, height, span);
        }
        // Build the planar section face (the primitive + any offset/fillet ops — see
        // `profile_face`), then prism it. A kernel failure
        // surfaces as a localized E-code, never a raw kernel message or a crash.
        let face = self.profile_face(profile_id, span, "the extrude profile face")?;
        self.backend.extrude(face, height).map_err(|e| {
            let span = e.span.unwrap_or(span);
            Diagnostic::error(
                format!(
                    "could not extrude the profile to a solid (kernel: {})",
                    e.message
                ),
                span,
            )
            .with_code("E0443")
        })
    }

    /// Lower a `sweep(profile, path)` to the profile's section face (`profile_face`)
    /// followed by a
    /// [`GeometryBackend::sweep`] (drag the face along the path's deterministic
    /// polyline). Both the profile face (§3) and the path wire (§3) are computed
    /// HERE, in `datum-core`, so the same source yields the same swept solid across
    /// OCCT versions.
    ///
    /// Degeneracy is enforced HERE, at the kernel boundary:
    ///  - a degenerate profile dimension / a `< 3`-sided regular profile => E0439
    ///    (raised inside [`profile_polygon`]),
    ///  - a degenerate path (arc radius ≤ 0 / angle outside (0, 2π]; helix non-positive
    ///    radius/pitch/turns) => E0440 (raised inside [`path_wire`]),
    ///  - a kernel build failure (a self-intersecting sweep) => E0443.
    fn lower_sweep(
        &mut self,
        profile_id: ProfileId,
        path_id: crate::ir::PathId,
        span: Span,
    ) -> Result<Handle, Diagnostic> {
        // The DETERMINISM-CRITICAL path discretization (the §3 contract) is done here,
        // in datum-core. A degenerate path is E0440.
        let spec = {
            // Copy the `&'a Design` out so `path` does not borrow `self` (the point-path
            // branch below needs `&mut self` for the profile face).
            let design = self.design;
            let path = design.paths.get(path_id.0).ok_or_else(|| {
                Diagnostic::error(
                    format!("internal error: dangling path id {}", path_id.0),
                    span,
                )
                .with_code("E0440")
            })?;
            // A W3 POINT path is swept upright along its authored spine by the
            // backend's `sweep_point_path` (validation E0494, kernel failures
            // E0495/E0496/E0443 — see `crate::modeling`).
            // A `sub_path`: the stretch of its base point path's own spine between two arc
            // lengths, mapped to spine parameters by the kernel-exact route.
            // A segment path, or a stretch of one: its own exact pieces.
            let (whole, stretch) = match path {
                crate::ir::Path::Sub { base, from, to } => {
                    (design.paths.get(base.0), Some((from.value, to.value)))
                }
                _ => (Some(path), None),
            };
            if let Some(crate::ir::Path::Segments {
                start,
                heading,
                segments,
            }) = whole
            {
                let spine = crate::segment_path::SegmentPath::new(start, heading, segments)
                    .map_err(|e| {
                        Diagnostic::error(format!("segment_path {e}"), span).with_code("E0528")
                    })?;
                let (from, to) = stretch.unwrap_or((0.0, spine.length()));
                let face = self.profile_face(profile_id, span, "the sweep profile face")?;
                return self
                    .backend
                    .sweep_segment_path(face, &spine.sweep_spec(from, to))
                    .map_err(|e| crate::modeling::point_path_kernel_error(e, span));
            }
            if let crate::ir::Path::Sub { base, from, to } = path {
                let Some(crate::ir::Path::Points { points, closed, up }) = design.paths.get(base.0)
                else {
                    return Err(Diagnostic::error(
                        "internal error: a sub_path whose base is not a point or segment path",
                        span,
                    )
                    .with_code("E0440"));
                };
                let spec = crate::modeling::point_path_spec(points, *closed, up);
                crate::modeling::check_point_path("sub_path", &spec, span)?;
                let route = crate::route::Route::from_point_path(&spec).map_err(|e| {
                    Diagnostic::error(
                        format!("cannot sweep the profile along the sub_path: {e}"),
                        span,
                    )
                    .with_code("E0521")
                })?;
                let (u0, u1) = (route.param_at_arc(from.value), route.param_at_arc(to.value));
                let face = self.profile_face(profile_id, span, "the sweep profile face")?;
                return self
                    .backend
                    .sweep_point_path_range(face, &spec, u0, u1)
                    .map_err(|e| crate::modeling::point_path_kernel_error(e, span));
            }
            if let crate::ir::Path::Points { points, closed, up } = path {
                let builder = if *closed {
                    "closed_point_path"
                } else {
                    "point_path"
                };
                let spec = crate::modeling::point_path_spec(points, *closed, up);
                crate::modeling::check_point_path(builder, &spec, span)?;
                let face = self.profile_face(profile_id, span, "the sweep profile face")?;
                return crate::modeling::build_point_path_sweep(
                    &mut *self.backend,
                    face,
                    &spec,
                    span,
                );
            }
            path_wire(path, span)?
        };
        // Build the planar section face, then sweep it along the path. A kernel failure
        // on either step (a self-touching section, a self-intersecting sweep) surfaces
        // as E0443 — a localized, fix-able diagnostic, never a raw kernel message.
        let face = self.profile_face(profile_id, span, "the sweep profile face")?;
        self.backend.sweep(face, &spec).map_err(|e| {
            let span = e.span.unwrap_or(span);
            Diagnostic::error(
                format!(
                    "could not sweep the profile along the path (kernel: {})",
                    e.message
                ),
                span,
            )
            .with_code("E0443")
        })
    }

    /// Lower a `loft(profiles, height, axis)` to one section face per profile
    /// (`profile_face`, raised to its even height along `+Z` via a translate)
    /// followed by a
    /// [`GeometryBackend::loft`] over the placed faces. The axis is `inputs[0]`, a
    /// pure datum (not built); the sections rise along `+Z`, the shared builder
    /// convention. Every profile polygon (§3) is computed HERE, in `datum-core`, so
    /// the same source yields the same lofted solid across OCCT versions.
    ///
    /// Degeneracy is enforced HERE, at the kernel boundary:
    ///  - fewer than 2 profiles, OR more than [`MAX_PROFILE_SECTIONS`] (the runaway
    ///    guard, since lowering is NOT fuel-limited) => E0442,
    ///  - a non-positive (or non-finite) `height` => E0441,
    ///  - a degenerate profile dimension / a `< 3`-sided regular profile => E0439
    ///    (raised inside [`profile_polygon`]),
    ///  - a kernel build failure (incompatible/non-coplanar sections) => E0443.
    fn lower_loft(
        &mut self,
        // The axis is `inputs[0]`, a pure datum (not built); the sections are always
        // raised along `+Z` (the shared builder convention), so the shape's inputs are
        // not consulted — the profiles + height fully determine the solid.
        _shape: &crate::ir::Shape,
        profiles: &[ProfileId],
        height: f64,
        span: Span,
    ) -> Result<Handle, Diagnostic> {
        // A loft needs ≥ 2 sections to blend; and the list is an UNTRUSTED input that
        // drives a (non-fuel-limited) lowering loop, so it is bounded by the runaway
        // MAX_PROFILE_SECTIONS cap (the analogue of MAX_PATTERN_COPIES / E0431).
        if profiles.len() < 2 {
            return Err(Diagnostic::error(
                format!(
                    "a loft needs at least 2 profiles to blend between (got {})",
                    profiles.len()
                ),
                span,
            )
            .with_code("E0442"));
        }
        if profiles.len() > MAX_PROFILE_SECTIONS {
            return Err(Diagnostic::error(
                format!(
                    "a loft's section count ({}) exceeds the maximum of {MAX_PROFILE_SECTIONS}",
                    profiles.len()
                ),
                span,
            )
            .with_code("E0442"));
        }
        finite_param(height, "loft height", span)?;
        if height <= 0.0 {
            return Err(
                Diagnostic::error("a loft's height must be positive", span).with_code("E0441")
            );
        }
        // Build each section face (`profile_face`: the primitive + any offset/fillet
        // ops) and place it at its even height along `+Z`: section
        // `k` of `n` sits at `k/(n-1) · height`, so the first is at `Z = 0` and the
        // last at `Z = height`. A kernel failure on any step surfaces as E0443.
        let n = profiles.len();
        let mut sections = Vec::with_capacity(n);
        for (k, &pid) in profiles.iter().enumerate() {
            let face = self.profile_face(pid, span, "a loft section face")?;
            let z = height * (k as f64) / ((n - 1) as f64);
            let placed = self.backend.translate(face, 0.0, 0.0, z).map_err(|e| {
                let span = e.span.unwrap_or(span);
                Diagnostic::error(
                    format!("could not place a loft section (kernel: {})", e.message),
                    span,
                )
                .with_code("E0443")
            })?;
            sections.push(placed);
        }
        self.backend.loft(&sections).map_err(|e| {
            let span = e.span.unwrap_or(span);
            Diagnostic::error(
                format!(
                    "could not loft the sections into a solid (kernel: {})",
                    e.message
                ),
                span,
            )
            .with_code("E0443")
        })
    }

    fn lower_placed_loft(
        &mut self,
        sections: &[crate::ir::LoftSection],
        span: Span,
    ) -> Result<Handle, Diagnostic> {
        if !(2..=MAX_PROFILE_SECTIONS).contains(&sections.len()) {
            return Err(Diagnostic::error(
                format!("a loft needs 2 to {MAX_PROFILE_SECTIONS} sections"),
                span,
            )
            .with_code("E0442"));
        }
        let mut faces = Vec::with_capacity(sections.len());
        for (i, section) in sections.iter().enumerate() {
            let placement_error = |e: GeometryError| {
                Diagnostic::error(
                    format!(
                        "could not place loft section {} (kernel: {})",
                        i + 1,
                        e.message
                    ),
                    span,
                )
                .with_code("E0443")
            };
            let mut face = self.profile_face(section.profile, span, "a loft section face")?;
            for ([x, y, z], angle) in [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]]
                .into_iter()
                .zip(section.rotation)
            {
                finite_param(angle.value, "section rotation", span)?;
                if angle.value != 0. {
                    face = self
                        .backend
                        .rotate(face, x, y, z, angle.value)
                        .map_err(placement_error)?;
                }
            }
            let [x, y, z] = section.origin.map(|q| q.value);
            for v in [x, y, z] {
                finite_param(v, "section origin", span)?;
            }
            faces.push(
                self.backend
                    .translate(face, x, y, z)
                    .map_err(placement_error)?,
            );
        }
        self.backend.loft_placed(&faces).map_err(|e| {
            Diagnostic::error(
                format!(
                    "could not loft the placed sections into a solid (kernel: {})",
                    e.message
                ),
                span,
            )
            .with_code("E0443")
        })
    }

    /// Lower a `shell(solid, open_faces, thickness)` to a [`GeometryBackend::shell`]
    /// that HOLLOWS the base solid (`inputs[0]`) to the uniform wall `thickness`,
    /// removing the resolved open faces so the cavity opens (a cup, a tray).
    ///
    /// THE §3 DETERMINISM CONTRACT lives here, in `datum-core`, not the backend:
    /// each open `SubShapeRef` tag is resolved to concrete face keys by
    /// [`resolve_box_face_tag`] — a canonical, ε-tie-broken GEOMETRIC rule over the
    /// box's planar faces (computed from its IR extents), NEVER kernel/`TopExp`
    /// order. The backend receives the resolved keys and only matches them to its own
    /// faces, so the SAME SOURCE names the SAME faces across OCCT versions.
    ///
    /// Degenerate inputs are localized E-codes (mirroring the box E0422 guard):
    ///  - a tag that resolves to ZERO faces (e.g. `.face_top` of a non-box) => E0434,
    ///  - a non-positive thickness, or one ≥ the smallest half-extent => E0437,
    ///  - an EMPTY open-face set, or one that covers ALL the solid's faces => E0438,
    ///  - a kernel failure (the wall could not be offset) => E0437 (mapped, never a
    ///    raw kernel message or a crash).
    fn lower_shell(
        &mut self,
        shape: &crate::ir::Shape,
        open: &[SubShapeRef],
        thickness: f64,
        span: Span,
    ) -> Result<Handle, Diagnostic> {
        finite_param(thickness, "shell thickness", span)?;
        if thickness <= 0.0 {
            return Err(
                Diagnostic::error("a shell's wall thickness must be positive", span)
                    .with_code("E0437"),
            );
        }
        // The base solid is inputs[0]. Read its box extents from the IR for the §3
        // resolution rule AND the half-extent thickness bound. Phase 1 specifies the
        // reference scheme on a PRIMITIVE box (§7); a non-box base has no face-tag
        // catalog, so any tag resolves to zero faces (E0434 below).
        let base_id = *shape.inputs.first().ok_or_else(|| {
            Diagnostic::error("shell has no base solid to hollow", span).with_code("E0438")
        })?;
        // E0449 (Pillar 5 §2.1): `shell` HOLLOWS a solid in place against its named
        // faces — an edit of the base's construction history. A bought (`import_geometry`)
        // part has no such history, so shelling it is illegal regardless of the tag
        // (even the universal `all`): reject with the clear "cannot edit a bought part"
        // diagnostic, never the generic zero-match E0434. (The author derives a tray by
        // shelling a `box` and then booleans the imported part against it.)
        if self.is_imported_solid(base_id) {
            let tag = open.first().map(|r| r.tag.as_str()).unwrap_or("all");
            return Err(imported_in_place_edit_error(tag, false, span));
        }
        let extents = self.box_extents(base_id);

        // A thickness at least the smallest HALF-extent would consume the whole wall
        // (no interior left to hollow) — reject it before the kernel (E0437), the
        // selective analogue of the box positivity guard. (Only checkable when the
        // base extents are known; a non-box base fails the zero-match E0434 first.)
        if let Some((dx, dy, dz)) = extents {
            let smallest_half = dx.min(dy).min(dz) / 2.0;
            if thickness >= smallest_half {
                return Err(Diagnostic::error(
                    format!(
                        "a shell's wall thickness ({thickness}mm) must be less than half the \
                         solid's smallest extent ({:.3}mm) — a thicker wall would consume the \
                         whole solid",
                        smallest_half
                    ),
                    span,
                )
                .with_code("E0437"));
            }
        }

        // Resolve EVERY open tag to its concrete face keys via the §3 canonical rule.
        // A zero-match tag is E0434 (never a silent empty set). Deduplicate by the
        // canonical (rounded) key so `[b.face_top, b.face_all]` cannot double-count a
        // face, and so the all-faces check (E0438) is exact.
        let mut resolved: Vec<FaceKey> = Vec::new();
        let mut seen: Vec<(i64, i64, i64)> = Vec::new();
        for r in open {
            if r.kind != SubShapeKind::Face {
                return Err(Diagnostic::error(
                    format!("shell expects FACE references, got an edge tag `{}`", r.tag),
                    span,
                )
                .with_code("E0434"));
            }
            let keys = resolve_box_face_tag(extents, &r.tag);
            if keys.is_empty() {
                return Err(Diagnostic::error(
                    format!(
                        "`.face_{}` names no faces on this solid (the face-tag scheme is defined \
                         for a `box` primitive: top/bottom/xmin/xmax/ymin/ymax/all)",
                        r.tag
                    ),
                    span,
                )
                .with_code("E0434"));
            }
            for k in keys {
                let canon = canonical_point(k.point);
                if !seen.contains(&canon) {
                    seen.push(canon);
                    resolved.push(k);
                }
            }
        }

        // An empty open set hollows nothing (E0438) — a defensive guard; the type
        // checker rejects a zero-length list arg shape, but a future caller must not
        // be able to record a no-op shell.
        if resolved.is_empty() {
            return Err(Diagnostic::error(
                "a shell must leave at least one face open (an empty open-face set hollows nothing)",
                span,
            )
            .with_code("E0438"));
        }
        // Opening ALL of a box's six faces leaves no wall to hollow against (E0438).
        if extents.is_some() && resolved.len() >= 6 {
            return Err(Diagnostic::error(
                "a shell cannot leave ALL faces open (there would be no closed wall to hollow)",
                span,
            )
            .with_code("E0438"));
        }

        // Build the base solid, then hollow it. The backend matches the resolved keys
        // to its kernel faces (an order-independent nearest-centroid lookup) and runs
        // MakeThickSolid; a kernel failure surfaces as E0437 (a localized, fix-able
        // diagnostic), never a raw message or a crash.
        let base = self.lower_shape(base_id)?.ok_or_else(|| {
            Diagnostic::error("shell's base is a construction datum, not a solid", span)
                .with_code("E0438")
        })?;
        self.backend.shell(base, &resolved, thickness).map_err(|e| {
            let span = e.span.unwrap_or(span);
            Diagnostic::error(
                format!(
                    "could not shell the solid to a {thickness}mm wall — the thickness is likely \
                     too large for the wall (kernel: {})",
                    e.message
                ),
                span,
            )
            .with_code("E0437")
        })
    }

    /// Read the `(dx, dy, dz)` extents of a `box` base (or `None` for a non-box).
    /// Phase 1's face-tag catalog (§5) is defined for the `box` primitive; the §3
    /// resolution rule needs the extents to place each face's centroid + normal.
    fn box_extents(&self, id: ShapeId) -> Option<(f64, f64, f64)> {
        match &self.design.shapes.get(id.0)?.kind {
            ShapeKind::Box { dx, dy, dz } => Some((dx.value, dy.value, dz.value)),
            _ => None,
        }
    }

    /// Whether `id` names a FOREIGN [`ShapeKind::ImportedSolid`] (a bought part
    /// brought in by `import_geometry`, Pillar 5). The imported solid is an IMMUTABLE
    /// leaf: it carries NO construction history, so it exposes only the universal
    /// `all` tag (and, from Phase 3, the `mate_*` tags) — never a named box face/edge
    /// tag (`top`/`xmin`/`vertical`/…) it never built. A tagged in-place editor
    /// (`shell` / selective `fillet_edges`/`chamfer_edges`) over such a base is the
    /// E0449 illegal-edit case (Pillar 5 §2.1, §4.6): we reject it with a CLEAR
    /// "you cannot edit a bought part's construction history" diagnostic, NEVER the
    /// generic zero-match E0434 (which would read as "wrong tag" rather than "wrong
    /// operand"). The all-edges `fillet`/`chamfer` and the booleans stay legal — they
    /// produce a NEW derived solid and never name the foreign part's history.
    fn is_imported_solid(&self, id: ShapeId) -> bool {
        // Imported-solid identity is invariant under rigid motion: a `move`d /
        // `rotate`d bought part is still that bought part. Peel to the leaf first.
        let id = crate::history::strip_rigid_transforms(self.design, id);
        matches!(
            self.design.shapes.get(id.0).map(|s| &s.kind),
            Some(ShapeKind::ImportedSolid { .. })
        )
    }

    /// The on-disk [`crate::ir::AssetFormat`] of `id` IFF it is an
    /// [`ShapeKind::ImportedSolid`] leaf (Pillar 5) — used by `lower_insertion_channel`
    /// to reject an STL insert (E0463: a triangle mesh cannot be reliably offset/swept).
    /// Returns `None` for any non-imported shape (a made solid carries no asset format).
    fn imported_solid_format(&self, id: ShapeId) -> Option<crate::ir::AssetFormat> {
        // The on-disk format is invariant under rigid motion (a `move`d / `rotate`d
        // STL is still an STL): peel to the leaf so the E0463 STL guard is never
        // silently bypassed by a transform wrapper.
        let id = crate::history::strip_rigid_transforms(self.design, id);
        match self.design.shapes.get(id.0).map(|s| &s.kind) {
            Some(ShapeKind::ImportedSolid { asset }) => {
                self.design.imported_assets.get(asset.0).map(|a| a.format)
            }
            _ => None,
        }
    }

    /// Resolve an edge [`SubShapeRef`] to its concrete [`EdgeKey`]s via the §3
    /// canonical rule (owned by `datum-core`, never the backend, never `TopExp`
    /// order). Shared by `fillet_edges` and `chamfer_edges`. Reads the base solid's
    /// box extents from the IR and applies [`resolve_box_edge_tag`] (which dispatches
    /// the derived `between:…` tag to [`resolve_box_edge_between`]). A zero-match tag
    /// is E0434 (never a silent empty set); an ambiguous/empty `edge_between` is E0444
    /// (the two faces share zero or more than one edge). `op` names the caller for the
    /// diagnostic ("fillet"/"chamfer").
    fn resolve_selected_edges(
        &self,
        base_id: ShapeId,
        edges: &SubShapeRef,
        span: Span,
    ) -> Result<Vec<EdgeKey>, Diagnostic> {
        // E0449 (Pillar 5 §2.1): a bought part has no construction history, so a NAMED
        // edge tag (`top`/`vertical`/`between:…`/…) over an imported base is an illegal
        // in-place edit — never a generic zero-match. The universal `all` is the only
        // legal tag on an imported solid and is routed to the all-edges path by the
        // callers BEFORE this point, so any tag reaching here over an imported base is
        // illegal. (Guarded on `!= "all"` defensively in case of a direct caller.)
        if self.is_imported_solid(base_id) && edges.tag != "all" {
            return Err(imported_in_place_edit_error(&edges.tag, true, span));
        }
        let extents = self.box_extents(base_id);
        // A derived `edge_between(faceA, faceB)` reference (Approach C) gets its own
        // ambiguity diagnostic (E0444): the two faces must share EXACTLY one edge.
        if let Some(rest) = edges.tag.strip_prefix("between:") {
            let (a, b) = rest.split_once(',').unwrap_or((rest, ""));
            return match resolve_box_edge_between(extents, a, b) {
                Some(keys) => Ok(keys),
                None => Err(Diagnostic::error(
                    format!(
                        "`edge_between(.face_{a}, .face_{b})` does not name exactly one edge — the \
                         two faces share zero or more than one edge (the edge-between scheme is \
                         defined for two ADJACENT faces of a `box`: e.g. top + xmin)"
                    ),
                    span,
                )
                .with_code("E0444")),
            };
        }
        let keys = resolve_box_edge_tag(extents, &edges.tag);
        if keys.is_empty() {
            return Err(Diagnostic::error(
                format!(
                    "`.edge_{}` names no edges on this solid (the edge-tag scheme is defined for a \
                     `box` primitive: top/bottom/vertical/all)",
                    edges.tag
                ),
                span,
            )
            .with_code("E0434"));
        }
        Ok(keys)
    }

    /// Lower a `fillet_edges(edges, radius)` to a [`GeometryBackend::fillet_edges`]
    /// that rounds ONLY the resolved edges of the base solid (`inputs[0]`) with the
    /// uniform `radius` — the SELECTIVE fillet (Pillar 2 Phase 2). The base solid is
    /// built first; the §3 edge resolution runs in `datum-core` (the determinism
    /// contract), and the backend receives the resolved keys, adding only those edges
    /// to the SAME `BRepFilletAPI_MakeFillet` the all-edges builder uses.
    ///
    /// Degenerate inputs are localized E-codes (mirroring the all-edges E0429 guard):
    ///  - a tag that resolves to ZERO edges => E0434 (an `edge_between` ambiguity is
    ///    E0444), raised inside [`Lowerer::resolve_selected_edges`];
    ///  - a non-positive (or non-finite) `radius` => E0435 (a degenerate round);
    ///  - a radius too large for the smallest SELECTED edge (the kernel fillet fails)
    ///    => E0436 (mapped from the backend `Err`, never a raw kernel message).
    fn lower_fillet_edges(
        &mut self,
        shape: &crate::ir::Shape,
        edges: &SubShapeRef,
        radius: f64,
        span: Span,
    ) -> Result<Handle, Diagnostic> {
        finite_param(radius, "fillet radius", span)?;
        if radius <= 0.0 {
            return Err(
                Diagnostic::error("a fillet's radius must be positive", span).with_code("E0435"),
            );
        }
        let base_id = *shape.inputs.first().ok_or_else(|| {
            Diagnostic::error("fillet_edges has no base solid to round", span).with_code("E0435")
        })?;
        // The universal `edge_all` is the ONE legal tag on an imported solid (Pillar 5
        // §2.1): rounding the whole foreign body needs no construction history, so it
        // is the all-edges `fillet` and lowers to the all-edges `backend.fillet`. (A
        // NAMED tag over an imported base is E0449, raised in `resolve_selected_edges`.)
        if self.is_imported_solid(base_id) && edges.tag == "all" {
            let base = self.lower_shape(base_id)?.ok_or_else(|| {
                Diagnostic::error(
                    "fillet_edges's base is a construction datum, not a solid",
                    span,
                )
                .with_code("E0407")
            })?;
            return self.backend.fillet(base, radius).map_err(|e| {
                let span = e.span.unwrap_or(span);
                Diagnostic::error(
                    format!(
                        "could not fillet all edges of the imported solid at radius {radius}mm — \
                         the radius is likely too large for its smallest edge (kernel: {})",
                        e.message
                    ),
                    span,
                )
                .with_code("E0436")
            });
        }
        // The §3 determinism contract: resolve the edge tag to canonical keys HERE.
        let keys = self.resolve_selected_edges(base_id, edges, span)?;
        let base = self.lower_shape(base_id)?.ok_or_else(|| {
            Diagnostic::error(
                "fillet_edges's base is a construction datum, not a solid",
                span,
            )
            .with_code("E0407")
        })?;
        self.backend.fillet_edges(base, &keys, radius).map_err(|e| {
            let span = e.span.unwrap_or(span);
            Diagnostic::error(
                format!(
                    "could not fillet the selected edges at radius {radius}mm — the radius is \
                     likely too large for the smallest selected edge (kernel: {})",
                    e.message
                ),
                span,
            )
            .with_code("E0436")
        })
    }

    /// Lower a `chamfer_edges(edges, distance)` to a [`GeometryBackend::chamfer_edges`]
    /// that bevels ONLY the resolved edges of the base solid (`inputs[0]`) with the
    /// uniform setback `distance` — the SELECTIVE chamfer. Same §3 resolution and
    /// E-code discipline as [`Lowerer::lower_fillet_edges`]: E0434 (zero-match tag) /
    /// E0444 (`edge_between` ambiguity), E0435 (non-positive distance), E0436
    /// (distance too large for the smallest selected edge).
    fn lower_chamfer_edges(
        &mut self,
        shape: &crate::ir::Shape,
        edges: &SubShapeRef,
        distance: f64,
        span: Span,
    ) -> Result<Handle, Diagnostic> {
        finite_param(distance, "chamfer distance", span)?;
        if distance <= 0.0 {
            return Err(
                Diagnostic::error("a chamfer's distance must be positive", span).with_code("E0435"),
            );
        }
        let base_id = *shape.inputs.first().ok_or_else(|| {
            Diagnostic::error("chamfer_edges has no base solid to bevel", span).with_code("E0435")
        })?;
        // `edge_all` is the ONE legal tag on an imported solid (Pillar 5 §2.1):
        // bevelling the whole foreign body is the all-edges `chamfer` and lowers to the
        // all-edges `backend.chamfer`. A NAMED tag is E0449 (in `resolve_selected_edges`).
        if self.is_imported_solid(base_id) && edges.tag == "all" {
            let base = self.lower_shape(base_id)?.ok_or_else(|| {
                Diagnostic::error(
                    "chamfer_edges's base is a construction datum, not a solid",
                    span,
                )
                .with_code("E0407")
            })?;
            return self.backend.chamfer(base, distance).map_err(|e| {
                let span = e.span.unwrap_or(span);
                Diagnostic::error(
                    format!(
                        "could not chamfer all edges of the imported solid at distance \
                         {distance}mm — the distance is likely too large for its smallest edge \
                         (kernel: {})",
                        e.message
                    ),
                    span,
                )
                .with_code("E0436")
            });
        }
        let keys = self.resolve_selected_edges(base_id, edges, span)?;
        let base = self.lower_shape(base_id)?.ok_or_else(|| {
            Diagnostic::error(
                "chamfer_edges's base is a construction datum, not a solid",
                span,
            )
            .with_code("E0407")
        })?;
        self.backend
            .chamfer_edges(base, &keys, distance)
            .map_err(|e| {
                let span = e.span.unwrap_or(span);
                Diagnostic::error(
                    format!(
                    "could not chamfer the selected edges at distance {distance}mm — the distance \
                     is likely too large for the smallest selected edge (kernel: {})",
                    e.message
                ),
                    span,
                )
                .with_code("E0436")
            })
    }

    /// The box extents of the solid `id` REACHED THROUGH an in-place editor chain
    /// (a `shell`/`fillet_edges`/`chamfer_edges`/`bore_hole` of a `box`), plus the top-Z
    /// of that box. A pocket/bevel is derived against a TRAY — a `shell(box(...))` — so we
    /// walk `inputs[0]` until the underlying `box` is found and read its extents. Returns
    /// `None` if the chain does not bottom out in a `box` (then the caller falls back to a
    /// conservative pocket, never a wrong one).
    fn base_box_extents(&self, id: ShapeId) -> Option<(f64, f64, f64)> {
        let mut cur = id;
        // Bounded walk (the IR is acyclic; cap defensively at the shape count).
        for _ in 0..=self.design.shapes.len() {
            let s = self.design.shapes.get(cur.0)?;
            match &s.kind {
                ShapeKind::Box { dx, dy, dz } => return Some((dx.value, dy.value, dz.value)),
                ShapeKind::Shell { .. }
                | ShapeKind::Fillet { .. }
                | ShapeKind::Chamfer { .. }
                | ShapeKind::FilletIn { .. }
                | ShapeKind::ChamferIn { .. }
                | ShapeKind::FilletEdges { .. }
                | ShapeKind::ChamferEdges { .. }
                | ShapeKind::BoreHole { .. }
                | ShapeKind::PocketToFit { .. }
                | ShapeKind::InsertionBevel { .. } => {
                    cur = *s.inputs.first()?;
                }
                _ => return None,
            }
        }
        None
    }

    /// Measure the dominant MATE feature of the imported solid `imported_id` (Pillar 5
    /// Phase 3) by READING it (the only place the asset is touched) and resolving the
    /// feature with the backend's deterministic §3 rule. Returns the
    /// [`MateMeasurement`] (chiefly the measured characteristic Ø) the pocket/bevel are
    /// sized to. Every failure is a localized E-code:
    ///  - the input must be an [`ShapeKind::ImportedSolid`] (a `.mate_*` is only defined
    ///    on a foreign part) — else E0450;
    ///  - a zero-match feature => E0450; an ambiguous one => E0451; an STL mate => E0448
    ///    (the backend tags its `Err` with the code; the message is surfaced here).
    fn measure_mate_feature(
        &mut self,
        imported_id: ShapeId,
        mate: crate::ir::MateKind,
        span: Span,
    ) -> Result<MateMeasurement, Diagnostic> {
        if !self.is_imported_solid(imported_id) {
            return Err(Diagnostic::error(
                format!(
                    "`.{}` names a mate feature, which is only defined on an imported (foreign) \
                     solid — this operand was not produced by `import_geometry`",
                    mate.tag()
                ),
                span,
            )
            .with_code("E0450"));
        }
        let handle = self.lower_shape(imported_id)?.ok_or_else(|| {
            Diagnostic::error(
                "the mate operand is a construction datum, not a solid",
                span,
            )
            .with_code("E0450")
        })?;
        self.backend.measure_mate(handle, mate.code()).map_err(|e| {
            // The backend tags zero/ambiguous/STL with E0450/E0451/E0448; default to
            // E0450 (no resolvable feature) when it supplied none.
            let code = e.code.clone().unwrap_or_else(|| "E0450".to_string());
            let span = e.span.unwrap_or(span);
            Diagnostic::error(
                format!(
                    "could not resolve the `.{}` mate feature on the imported solid: {}",
                    mate.tag(),
                    e.message
                ),
                span,
            )
            .with_code(code)
        })
    }

    /// Derive the pocket NOMINAL diameter (mm) from a part's MEASURED mate Ø and an ISO
    /// `fit` class (Pillar 5 §3.2), reusing [`crate::fit::classify_pair`]. The pocket is
    /// the datum HOLE (`H7`, the basic-hole system); the author's `fit` names the SHAFT
    /// the foreign plug is treated as (the mate is the shaft entering our pocket). The
    /// fit's interference band (µm, `interference = shaft − hole`) is centred and
    /// SUBTRACTED from the mate Ø, so a clearance shaft (`g6`, negative interference)
    /// yields a pocket LARGER than the plug (a running gap) and an interference shaft
    /// (`p6`/`s6`) yields a SMALLER one (a press). A fit symbol that is not a valid
    /// hole/shaft mate against `H7` (e.g. a second hole `H7`, which has no defined
    /// interference) is E0452 — exactly [`crate::fit::FitClassKind::Invalid`].
    fn pocket_nominal_diameter(
        &self,
        mate_diameter: f64,
        fit: &crate::ir::FitSymbol,
        span: Span,
    ) -> Result<f64, Diagnostic> {
        // The pocket is the basic-hole datum `H7`; the author's symbol is the SHAFT. A
        // second HOLE symbol (e.g. `H7`) has no defined interference against `H7` — the
        // E0452 invalid-fit case (the builder analogue of the connect-time E0408).
        let hole = crate::ir::FitSymbol::new("H7");
        let result = crate::fit::classify_pair(&hole, fit).map_err(|e| {
            Diagnostic::error(
                format!(
                    "invalid fit class `{}` for a pocket fit: {} (a pocket is the `H7` datum \
                     hole; name a SHAFT class such as `g6` (clearance) or `p6` (press))",
                    fit.as_str(),
                    e.message
                ),
                span,
            )
            .with_code("E0452")
        })?;
        // Centre of the interference band, in mm (µm / 1000). Positive = shaft larger
        // than hole (a press); negative = a gap. Pocket Ø = mate Ø − band centre, so a
        // clearance shaft (band centre < 0) opens the pocket up.
        let band_centre_mm = (result.min + result.max) / 2.0 / 1000.0;
        Ok(mate_diameter - band_centre_mm)
    }

    /// Place the operands of the auto-emitted Pillar-5 fit obligations so the discharge
    /// engine can MEASURE the fit against the real foreign B-rep — the load-bearing step
    /// that makes the fit a COMPILER GATE rather than a hope (§3.4).
    ///
    /// For each obligation whose POCKET operand (`pred.a`) is a `pocket_to_fit` /
    /// `insertion_bevel` node, we:
    ///  - record the pocket/bevel at its built (cached) handle, and
    ///  - record the FOREIGN part (`pred.b`) at a COAXIALLY-PLACED copy seated inside the
    ///    pocket: the imported solid (built on the Z axis at the origin) translated to the
    ///    pocket centre and sunk so it inserts from the mouth. THEN
    ///    `interference(pocket, part)` measures whether the part overlaps the pocket walls
    ///    (a correctly-sized pocket clears the seated part → ~0, a too-tight one overlaps
    ///    → a positive volume that HARD-FAILS), and `clearance(pocket, part)` the gap.
    ///
    /// A part already given a connector-derived placement keeps it (the lookup finds the
    /// first match; this only fills sub-shapes with no placement). Deterministic:
    /// obligations are a `Vec`, walked in source order; the translate is a pure function
    /// of the pocket geometry.
    fn place_fit_obligation_operands(&mut self) {
        // Collect the (pocket_node, imported_node) pairs to place first, so we do not hold
        // a borrow of `self.design.obligations` across the `&mut self` placement calls.
        let mut pairs: Vec<(ShapeId, ShapeId)> = Vec::new();
        for ob in &self.design.obligations {
            if let Some(pred) = &ob.predicate {
                let is_fit_pocket = matches!(
                    self.design.shapes.get(pred.a.0).map(|s| &s.kind),
                    Some(ShapeKind::PocketToFit { .. } | ShapeKind::InsertionBevel { .. })
                );
                if is_fit_pocket {
                    pairs.push((pred.a, pred.b));
                }
            }
        }
        for (pocket_id, imported_id) in pairs {
            // Record the pocket/bevel at its built handle: it is the design root or a
            // sub-shape. A sub-shape of a root that the geometry cache read back whole was not
            // walked, so it is lowered here (one that fails leaves the obligation
            // INDETERMINATE).
            if placement_of(&self.placements, pocket_id).is_none() {
                let walked = matches!(self.cache.get(pocket_id.0), Some(Some(_)));
                if walked || self.root.is_some_and(|root| self.is_below(root, pocket_id)) {
                    if let Ok(Some(ph)) = self.lower_shape(pocket_id) {
                        self.placements.push((pocket_id, ph));
                    }
                }
            }
            // Record the foreign part COAXIALLY seated in the pocket. Find the pocket the
            // bevel sits on (a bevel's `inputs[0]` is the pocket), re-derive its geometry,
            // and translate the imported handle there. A failure to derive (a non-pocket,
            // or a measurement error already surfaced at build) falls back to the origin
            // handle so the obligation is still measured, never silently dropped.
            if placement_of(&self.placements, imported_id).is_none() {
                let placed = self.seat_imported_in_pocket(pocket_id, imported_id);
                if let Some(handle) = placed {
                    self.placements.push((imported_id, handle));
                } else if let Some(Some(ih)) = self.cache.get(imported_id.0) {
                    self.placements.push((imported_id, *ih));
                }
            }
        }
    }

    /// Whether shape `id` is `root` or in its sub-tree.
    fn is_below(&self, root: ShapeId, id: ShapeId) -> bool {
        let mut seen = std::collections::BTreeSet::new();
        let mut stack = vec![root];
        while let Some(at) = stack.pop() {
            if at == id {
                return true;
            }
            if seen.insert(at) {
                if let Some(shape) = self.design.shapes.get(at.0) {
                    stack.extend(shape.inputs.iter().copied());
                }
            }
        }
        false
    }

    /// Build a COAXIALLY-SEATED copy of the imported part inside the `pocket_id`
    /// pocket/bevel (Pillar 5 §3.4): the foreign solid (built on the Z axis at the origin)
    /// translated to the pocket centre `(cx, cy)` and sunk so its top is flush with the
    /// pocket mouth (`top_z`). Returns the placed [`Handle`], or `None` if the pocket
    /// geometry cannot be derived (the caller then measures the part at the origin). Pure
    /// in the pocket geometry, so the placement is deterministic.
    fn seat_imported_in_pocket(
        &mut self,
        pocket_id: ShapeId,
        imported_id: ShapeId,
    ) -> Option<Handle> {
        let span = self
            .design
            .shapes
            .get(pocket_id.0)
            .map(|s| s.span)
            .unwrap_or(Span::new(0, 0));
        // A bevel sits on a pocket (its `inputs[0]`); resolve to the underlying pocket
        // node so we read the same derived geometry the pocket cut used.
        let pocket_node = match self.design.shapes.get(pocket_id.0).map(|s| &s.kind) {
            Some(ShapeKind::PocketToFit { .. }) => pocket_id,
            Some(ShapeKind::InsertionBevel { .. }) => {
                *self.design.shapes.get(pocket_id.0)?.inputs.first()?
            }
            _ => return None,
        };
        let mate = match self.design.shapes.get(pocket_node.0).map(|s| &s.kind) {
            Some(ShapeKind::PocketToFit { mate, .. }) => *mate,
            _ => return None,
        };
        let geom = self.derive_pocket_geometry(pocket_node, span).ok()??;
        // The part's axial extent — the measured mate engagement depth (a cylinder's
        // height) — so we can seat its TOP flush with the pocket mouth.
        let part_height = self
            .measure_mate_feature(imported_id, mate, span)
            .ok()
            .map(|m| m.depth)
            .unwrap_or(0.0);
        let imported = self.cache.get(imported_id.0).copied().flatten()?;
        // Seat the part coaxially: translate to the pocket centre `(cx, cy)` and sink it
        // so its top (`z = part_height` for a part built from z=0 on +Z) is flush with the
        // pocket mouth (`top_z`). A planar/unknown part (depth 0) seats its origin there.
        self.backend
            .translate(imported, geom.cx, geom.cy, geom.top_z - part_height)
            .ok()
    }

    /// Re-derive a `pocket_to_fit` node's geometry — its DERIVED diameter, the centre
    /// `(cx, cy)` of the pocket on its base footprint, the top-Z the pocket sinks from,
    /// and the engagement depth — by MEASURING the imported mate again (the same
    /// deterministic measurement `lower_pocket_to_fit` did) and reading the base box
    /// extents. Shared by [`Lowerer::lower_pocket_to_fit`] and
    /// [`Lowerer::pocket_mouth_keys`] so the cutter and the bevel-mouth agree exactly.
    /// Returns `None` if `id` is not a `pocket_to_fit` node.
    fn derive_pocket_geometry(
        &mut self,
        id: ShapeId,
        span: Span,
    ) -> Result<Option<PocketGeometry>, Diagnostic> {
        let (mate, fit, base_id, imported_id) = {
            let shape = match self.design.shapes.get(id.0) {
                Some(s) => s,
                None => return Ok(None),
            };
            let (mate, fit) = match &shape.kind {
                ShapeKind::PocketToFit { mate, fit } => (*mate, fit.clone()),
                _ => return Ok(None),
            };
            let base_id = *shape.inputs.first().ok_or_else(|| {
                Diagnostic::error("pocket_to_fit has no base solid", span).with_code("E0456")
            })?;
            let imported_id = *shape.inputs.get(1).ok_or_else(|| {
                Diagnostic::error("pocket_to_fit has no imported part", span).with_code("E0450")
            })?;
            (mate, fit, base_id, imported_id)
        };
        let mate_m = self.measure_mate_feature(imported_id, mate, span)?;
        let diameter = self.pocket_nominal_diameter(mate_m.diameter, &fit, span)?;
        let (cx, cy, top_z, depth) = match self.base_box_extents(base_id) {
            Some((dx, dy, dz)) => (dx / 2.0, dy / 2.0, dz, dz),
            None => (0.0, 0.0, 1000.0, 1000.0),
        };
        Ok(Some(PocketGeometry {
            diameter,
            cx,
            cy,
            top_z,
            depth,
        }))
    }

    /// Synthesize the [`EdgeKey`]s of a `pocket_to_fit` node's CIRCULAR MOUTH rim — the
    /// edge where the cylindrical pocket cut meets the top face — DETERMINISTICALLY from
    /// the pocket's known geometry (Pillar 5 Phase 3). The mouth circle's representative
    /// point is its centre `(cx, cy, top_z)` (OCCT's `CentreOfMass` of a full circle is
    /// its centre, which the backend matches nearest), and its length is the rim
    /// circumference `π·Ø`. Returns `None` when `id` is not a pocket_to_fit node (the
    /// caller then falls back to the §3 box-edge tag resolution).
    fn pocket_mouth_keys(
        &mut self,
        id: ShapeId,
        span: Span,
    ) -> Result<Option<Vec<EdgeKey>>, Diagnostic> {
        let Some(geom) = self.derive_pocket_geometry(id, span)? else {
            return Ok(None);
        };
        let circumference = std::f64::consts::PI * geom.diameter;
        Ok(Some(vec![EdgeKey {
            point: (geom.cx, geom.cy, geom.top_z),
            length: circumference,
        }]))
    }

    /// Lower a `pocket_to_fit(base, mate, fit)` (Pillar 5 Phase 3) to the EXISTING `cut`
    /// the way `bore_hole` does — a coaxial cylindrical pocket whose diameter is DERIVED
    /// at build time from the imported part's MEASURED mate Ø + the fit band (the author
    /// never types the foreign size). SAME-IR: no new kernel op.
    ///
    /// Degenerate / impossible inputs are localized E-codes:
    ///  - a zero/ambiguous mate (E0450/E0451) or STL mate (E0448) from the measurement;
    ///  - an invalid fit class (E0452);
    ///  - a pocket the measured Ø + fit band would push PAST the base wall (no material
    ///    left to pocket into) => E0456.
    fn lower_pocket_to_fit(
        &mut self,
        shape: &crate::ir::Shape,
        mate: crate::ir::MateKind,
        fit: crate::ir::FitSymbol,
        span: Span,
    ) -> Result<Handle, Diagnostic> {
        let base_id = *shape.inputs.first().ok_or_else(|| {
            Diagnostic::error("pocket_to_fit has no base solid to pocket", span).with_code("E0456")
        })?;
        let imported_id = *shape.inputs.get(1).ok_or_else(|| {
            Diagnostic::error("pocket_to_fit has no imported part to fit", span).with_code("E0450")
        })?;
        // (1) MEASURE the mate Ø off the foreign part (reads the asset; §3 resolution).
        let mate_m = self.measure_mate_feature(imported_id, mate, span)?;
        // (2) Size the pocket nominal Ø from the measured mate Ø + the fit band.
        let pocket_d = self.pocket_nominal_diameter(mate_m.diameter, &fit, span)?;
        finite_param(pocket_d, "derived pocket diameter", span)?;
        if pocket_d <= 0.0 {
            return Err(Diagnostic::error(
                format!(
                    "the derived pocket diameter ({pocket_d:.3}mm) is non-positive — the fit band \
                     is larger than the measured mate diameter ({:.3}mm)",
                    mate_m.diameter
                ),
                span,
            )
            .with_code("E0456"));
        }
        // (3) E0456: the pocket must FIT inside the base wall. When the base bottoms out
        // in a `box` (a tray), the pocket Ø must be smaller than the box footprint (so
        // material remains around it); a pocket as wide as the wall leaves nothing.
        if let Some((dx, dy, _dz)) = self.base_box_extents(base_id) {
            let smallest_footprint = dx.min(dy);
            if pocket_d >= smallest_footprint {
                return Err(Diagnostic::error(
                    format!(
                        "the pocket diameter ({pocket_d:.3}mm) is at least the base's smallest \
                         footprint ({smallest_footprint:.3}mm) — there is no wall left around the \
                         pocket"
                    ),
                    span,
                )
                .with_code("E0456"));
            }
        }
        // (4) Build the base, then CUT the coaxial pocket — the same cutter geometry a
        // `bore_hole` uses, sized to the derived Ø. The pocket is centred on the base's
        // footprint and sunk from the top; a margin on each end gives clean faces.
        let base = self.lower_shape(base_id)?.ok_or_else(|| {
            Diagnostic::error(
                "pocket_to_fit's base is a construction datum, not a solid",
                span,
            )
            .with_code("E0407")
        })?;
        let (cx, cy, top_z, depth) = match self.base_box_extents(base_id) {
            Some((dx, dy, dz)) => (dx / 2.0, dy / 2.0, dz, dz),
            // No box extents: pocket on the axis from a generous height (the cutter is
            // taller than any plausible wall), centred on the origin.
            None => (0.0, 0.0, 1000.0, 1000.0),
        };
        let margin = 1.0_f64.max(depth * 0.1);
        let cutter_height = depth + 2.0 * margin;
        finite_param(cutter_height, "pocket cutter height", span)?;
        let cutter = self
            .backend
            .cylinder(pocket_d, cutter_height)
            .map_err(|e| e.into_diagnostic(span))?;
        // Sink the cutter so it punches from above the top face down through the wall.
        let cutter = self
            .backend
            .translate(cutter, cx, cy, top_z + margin - cutter_height)
            .map_err(|e| e.into_diagnostic(span))?;
        let parts = [base, cutter];
        self.backend.construct(BooleanOp::Cut, &parts).map_err(|e| {
            let span = e.span.unwrap_or(span);
            Diagnostic::error(
                format!("could not cut the fitted pocket (kernel: {})", e.message),
                span,
            )
            .with_code("E0456")
        })
    }

    /// Lower an `insertion_bevel(pocket, mouth, mate, clearance, lead_in, fit)` (Pillar 5
    /// Phase 3, the headline feature) to the EXISTING `chamfer_edges` node on the
    /// pocket-mouth edges, with the chamfer SETBACK DERIVED from the clearance + lead-in
    /// geometry and the measured mate Ø (never an authored raw setback). SAME-IR: it is
    /// "a chamfer whose distance is computed from the fit", reusing the E0436 guard.
    ///
    /// Degenerate inputs are localized E-codes:
    ///  - a lead-in non-positive, OR ≥ the engagement depth (the bevel would consume the
    ///    whole wall) => E0453;
    ///  - a clearance non-positive, OR so large the lead-in cannot form a valid ramp =>
    ///    E0454;
    ///  - the derived setback too large for the mouth edge (the kernel chamfer fails) =>
    ///    E0455;
    ///  - a zero/ambiguous/STL mate (E0450/E0451/E0448); an invalid fit (E0452).
    #[allow(clippy::too_many_arguments)]
    fn lower_insertion_bevel(
        &mut self,
        shape: &crate::ir::Shape,
        mouth: &SubShapeRef,
        mate: crate::ir::MateKind,
        clearance: f64,
        lead_in: f64,
        fit: crate::ir::FitSymbol,
        span: Span,
    ) -> Result<Handle, Diagnostic> {
        finite_param(clearance, "insertion-bevel clearance", span)?;
        finite_param(lead_in, "insertion-bevel lead-in", span)?;
        let pocket_id = *shape.inputs.first().ok_or_else(|| {
            Diagnostic::error("insertion_bevel has no pocket to bevel", span).with_code("E0453")
        })?;
        let imported_id = *shape.inputs.get(1).ok_or_else(|| {
            Diagnostic::error("insertion_bevel has no imported part to fit", span)
                .with_code("E0450")
        })?;
        // E0454: clearance must be positive (a non-positive clearance opens no ramp).
        if clearance <= 0.0 {
            return Err(
                Diagnostic::error("an insertion bevel's clearance must be positive", span)
                    .with_code("E0454"),
            );
        }
        // E0453: the lead-in must be positive.
        if lead_in <= 0.0 {
            return Err(Diagnostic::error(
                "an insertion bevel's lead-in distance must be positive",
                span,
            )
            .with_code("E0453"));
        }
        // MEASURE the mate (validates fit operand too) — the bevel is sized against the
        // real foreign part, and the measurement bounds the lead-in against the depth.
        let mate_m = self.measure_mate_feature(imported_id, mate, span)?;
        // Validate the fit class even though the setback is geometry-derived: a pocket
        // fit must be a valid hole/shaft pair (E0452), consistent with pocket_to_fit.
        let _ = self.pocket_nominal_diameter(mate_m.diameter, &fit, span)?;
        // E0453: the lead-in may not exceed the part's engagement depth (the bevel would
        // run past where the part seats). Only bounded when the depth is known (> 0).
        if mate_m.depth > 0.0 && lead_in >= mate_m.depth {
            return Err(Diagnostic::error(
                format!(
                    "the lead-in ({lead_in}mm) is at least the part's engagement depth \
                     ({:.3}mm) — the bevel would consume the whole insertion",
                    mate_m.depth
                ),
                span,
            )
            .with_code("E0453"));
        }
        // E0454: the clearance must be small enough that a ramp can form over the lead-in
        // — a clearance wider than the lead-in is a step, not a lead-in chamfer.
        if clearance >= lead_in {
            return Err(Diagnostic::error(
                format!(
                    "the clearance ({clearance}mm) is at least the lead-in ({lead_in}mm) — too \
                     large to form a ramp (the bevel would be steeper than 45°)"
                ),
                span,
            )
            .with_code("E0454"));
        }
        // DERIVE the chamfer setback from the lead-in + clearance geometry (§3.3): the
        // ramp rises over the `lead_in` axial distance and opens the mouth by the radial
        // `clearance`, so the symmetric setback that produces that ramp is bounded by the
        // lead-in (axial) and includes the clearance opening. A robust, monotone choice
        // is `setback = lead_in − clearance` (a wider clearance shortens the ramp), which
        // is positive (clearance < lead_in, checked above) and ≤ lead_in.
        let setback = lead_in - clearance;
        finite_param(setback, "derived bevel setback", span)?;
        if setback <= 0.0 {
            // Defensive: the clearance/lead-in guards above already ensure this is > 0.
            return Err(Diagnostic::error(
                "the derived insertion-bevel setback is non-positive",
                span,
            )
            .with_code("E0455"));
        }
        // Resolve the mouth edges to bevel. When the base is a `pocket_to_fit` (the
        // canonical case — a CIRCULAR pocket-mouth rim, which is NOT a box edge the §3
        // tag catalog knows), the mouth is the circular edge where the cut meets the top
        // face: synthesize its [`EdgeKey`] DETERMINISTICALLY from the pocket's known
        // geometry (its centre, top-Z, and derived Ø → the rim circumference), so the
        // author's `pocket.edge_top` / `pocket.edge_pocket_mouth` names the rim regardless
        // of the kernel's edge order. Otherwise (a box-derived pocket-mouth) fall back to
        // the §3 box-edge tag resolution.
        let keys = match self.pocket_mouth_keys(pocket_id, span)? {
            Some(mouth_keys) => mouth_keys,
            None => self.resolve_selected_edges(pocket_id, mouth, span)?,
        };
        let base = self.lower_shape(pocket_id)?.ok_or_else(|| {
            Diagnostic::error(
                "insertion_bevel's pocket is a construction datum, not a solid",
                span,
            )
            .with_code("E0407")
        })?;
        self.backend
            .chamfer_edges(base, &keys, setback)
            .map_err(|e| {
                let span = e.span.unwrap_or(span);
                Diagnostic::error(
                    format!(
                    "could not form the insertion bevel — the derived setback ({setback:.3}mm) is \
                     likely too large for the pocket-mouth edge (kernel: {})",
                    e.message
                ),
                    span,
                )
                .with_code("E0455")
            })
    }

    /// Lower an `insertion_channel(base, insert, entry, depth, clearance)` (and its
    /// `_fit` / `_through` siblings) — the M1 headline — to the EXISTING `cut` of a
    /// SWEPT, outward-OFFSET copy of the SEATED insert. SAME-IR: no new kernel op, just
    /// `offset_shape` (the radial clearance) → `prism_solid` (the sweep along the axis)
    /// → `cut`. The channel lets the foreign `insert` slide along the `entry` face's
    /// outward normal to its seated `depth`, clearing any of `base`'s overhangs in the
    /// path.
    ///
    /// Algorithm:
    ///  1. Lower the base; REJECT an STL insert (E0463 — a mesh cannot be reliably
    ///     offset/swept).
    ///  2. DERIVE the insertion axis `d` (unit outward normal) + the entry-face centre
    ///     from `base`'s box extents (v1: axis-aligned BOX faces only — a non-box base
    ///     is E0461, an unknown tag is E0460).
    ///  3. SEAT the insert: rotate its authored `+Z` onto `d` ([`crate::insertion::align_z_to`]),
    ///     then translate its origin to the entry-face centre sunk inward (`−d`) by
    ///     `depth`. (The insert is ASSUMED authored with its insertion axis along `+Z`
    ///     through its origin, the same coaxial-on-`+Z` assumption `seat_imported_in_pocket`
    ///     makes — see the caveat in the feature docs.)
    ///  4. CLEARANCE: grow the seated insert outward by the radial clearance — an explicit
    ///     `Length`, or the `Fit` band's radial gap (an interference/transition fit has
    ///     none → E0463). A kernel offset failure is E0459.
    ///  5. SWEEP + CUT: prism the offset insert along `d` by a generous `L` (the base's
    ///     extent along `d` + a margin, so it fully exits the body), then cut it from the
    ///     base. A kernel sweep/cut failure is E0459.
    ///  6. FAR-WALL: unless `through`, a seat deeper than the body along `d` is E0462.
    #[allow(clippy::too_many_arguments)]
    fn lower_insertion_channel(
        &mut self,
        shape: &crate::ir::Shape,
        entry: &SubShapeRef,
        clearance: crate::ir::ChannelClearance,
        mate: crate::ir::MateKind,
        depth: f64,
        through: bool,
        span: Span,
    ) -> Result<Handle, Diagnostic> {
        // The lowering needs only the carved body; the build-time channel check
        // (`crate::channel`) reuses the SAME shared `channel_build` to recover the
        // seated insert, the insertion axis, and the retraction, so the verified
        // geometry is byte-for-byte the geometry the lowering produced (no duplicated
        // seat/axis derivation that could drift out of sync).
        Ok(self
            .channel_build(shape, entry, clearance, mate, depth, through, span)?
            .carved)
    }

    /// The SHARED seat/axis/cutter derivation behind both [`Self::lower_insertion_channel`]
    /// (which takes only [`ChannelBuild::carved`]) and the build-time channel insertion
    /// check ([`crate::channel`], which needs all four fields to VERIFY the carved body
    /// against the real built geometry). Producing the seated insert, the insertion axis,
    /// and the carved body from ONE helper means the check measures exactly what the
    /// lowering carved — there is no second, drift-prone copy of the lowering.
    #[allow(clippy::too_many_arguments)]
    fn channel_build(
        &mut self,
        shape: &crate::ir::Shape,
        entry: &SubShapeRef,
        clearance: crate::ir::ChannelClearance,
        mate: crate::ir::MateKind,
        depth: f64,
        through: bool,
        span: Span,
    ) -> Result<ChannelBuild, Diagnostic> {
        finite_param(depth, "insertion-channel depth", span)?;
        if depth <= 0.0 {
            return Err(Diagnostic::error(
                "an insertion channel's seat depth must be positive",
                span,
            )
            .with_code("E0454"));
        }
        let base_id = *shape.inputs.first().ok_or_else(|| {
            Diagnostic::error("insertion_channel has no base solid to carve", span)
                .with_code("E0459")
        })?;
        let insert_id = *shape.inputs.get(1).ok_or_else(|| {
            Diagnostic::error(
                "insertion_channel has no insert to clear a channel for",
                span,
            )
            .with_code("E0459")
        })?;

        // The entry face must belong to the BASE. `entry.shape` is the solid the tag was
        // taken from; a tag lifted off a DIFFERENT solid (e.g. `blockB.face_top` passed as
        // the entry of `blockA`) would carve `blockA` from a foreign tag — a wrong-location
        // channel that still self-consistently verifies. Reject the mismatch.
        if entry.shape != base_id {
            return Err(Diagnostic::error(
                "insertion_channel's entry face must be a face of the base solid (the entry \
                 tag names a different shape)",
                span,
            )
            .with_code("E0460"));
        }

        // (1) REJECT an STL insert — a triangle mesh has no reliable analytic offset/sweep.
        if self.imported_solid_format(insert_id) == Some(crate::ir::AssetFormat::Stl) {
            return Err(Diagnostic::error(
                "insertion_channel needs an analytic (STEP) insert — an STL mesh cannot be \
                 reliably offset/swept; supply a STEP solid",
                span,
            )
            .with_code("E0463"));
        }

        // (2) DERIVE the insertion axis + entry-face centre from the base's box extents.
        let (dx, dy, dz) = self.base_box_extents(base_id).ok_or_else(|| {
            Diagnostic::error(
                "insertion_channel's entry face must be an axis-aligned face of a box base \
                 (angled/non-box entry faces are not yet supported)",
                span,
            )
            .with_code("E0461")
        })?;
        // The box is built with one corner at the origin, spanning [0,dx]×[0,dy]×[0,dz].
        // Map the entry tag → (unit outward normal `d`, entry-face centre, base extent
        // along `d`). `base_box_extents` strips the `.face_` prefix already, so the tag
        // is the bare `top`/`bottom`/`xmax`/… name.
        let (d, center, base_extent_along_d) = match entry.tag.as_str() {
            "top" => ([0.0, 0.0, 1.0], [dx / 2.0, dy / 2.0, dz], dz),
            "bottom" => ([0.0, 0.0, -1.0], [dx / 2.0, dy / 2.0, 0.0], dz),
            "xmax" => ([1.0, 0.0, 0.0], [dx, dy / 2.0, dz / 2.0], dx),
            "xmin" => ([-1.0, 0.0, 0.0], [0.0, dy / 2.0, dz / 2.0], dx),
            "ymax" => ([0.0, 1.0, 0.0], [dx / 2.0, dy, dz / 2.0], dy),
            "ymin" => ([0.0, -1.0, 0.0], [dx / 2.0, 0.0, dz / 2.0], dy),
            other => {
                return Err(Diagnostic::error(
                    format!(
                        "insertion_channel entry face `{other}` is not a face of the base \
                         (use base.face_top / face_xmax / ...)"
                    ),
                    span,
                )
                .with_code("E0460"));
            }
        };

        // (6, early) FAR-WALL breach: a seat deeper than the body along `d` punches
        // through the far wall. Reject it unless this is an intentional through-channel.
        if !through && depth >= base_extent_along_d {
            return Err(Diagnostic::error(
                format!(
                    "the insertion channel breaches the far wall of the base (seat depth \
                     {depth:.3}mm vs body {base_extent_along_d:.3}mm along the entry normal) — \
                     reduce the depth, or use insertion_channel_through for an intentional \
                     open-bottom channel"
                ),
                span,
            )
            .with_code("E0462"));
        }

        // (4, derive) CLEARANCE distance (mm), radial — before building geometry so a
        // bad fit fails fast. An explicit Length is used as-is; a Fit class's clearance
        // band is converted to a radial gap (an interference/transition fit has none).
        let clearance_dist = match &clearance {
            crate::ir::ChannelClearance::Length(q) => q.value,
            crate::ir::ChannelClearance::Fit(fit) => {
                // Measure the insert's Outer mate Ø, then read the fit band: the radial
                // gap is (mateØ − pocket_nominal_diameter(mateØ, fit)) / 2 when positive.
                // `pocket_nominal_diameter` SUBTRACTS the (signed) band centre from the
                // mate Ø, so a clearance shaft (g6/f7) yields a pocket LARGER than the
                // mate → a positive radial gap; an interference/transition fit yields a
                // pocket ≤ the mate → a non-positive gap, which has no channel clearance.
                let mate_m = self.measure_mate_feature(insert_id, mate, span)?;
                let pocket_d = self.pocket_nominal_diameter(mate_m.diameter, fit, span)?;
                let radial_gap = (pocket_d - mate_m.diameter) / 2.0;
                if radial_gap <= 0.0 {
                    return Err(Diagnostic::error(
                        format!(
                            "an interference/transition fit (`{}`) has no positive clearance for \
                             a channel — use a clearance shaft class (g6/f7) or a direct \
                             clearance length",
                            fit.as_str()
                        ),
                        span,
                    )
                    .with_code("E0463"));
                }
                radial_gap
            }
        };
        finite_param(clearance_dist, "insertion-channel clearance", span)?;
        if clearance_dist <= 0.0 {
            return Err(Diagnostic::error(
                format!(
                    "the insertion-channel clearance ({clearance_dist:.3}mm) must be positive — a \
                     non-positive clearance carves no running gap"
                ),
                span,
            )
            .with_code("E0459"));
        }

        // (3) SEAT the insert: lower it, rotate its authored `+Z` onto `d`, then place
        // its origin on the entry-face centre sunk inward by `depth`.
        let insert = self.lower_shape(insert_id)?.ok_or_else(|| {
            Diagnostic::error(
                "insertion_channel's insert is a construction datum, not a solid",
                span,
            )
            .with_code("E0407")
        })?;
        let (ax, ay, az, ang) = crate::insertion::align_z_to(d);
        let seated = if ang.abs() <= 1.0e-12 {
            insert
        } else {
            self.backend.rotate(insert, ax, ay, az, ang).map_err(|e| {
                let span = e.span.unwrap_or(span);
                Diagnostic::error(
                    format!(
                        "could not rotate the insert onto the entry-face normal for the \
                         insertion channel (kernel: {})",
                        e.message
                    ),
                    span,
                )
                .with_code("E0459")
            })?
        };
        // Sink inward (−d) by `depth` from the entry-face centre.
        let (tx, ty, tz) = (
            center[0] - d[0] * depth,
            center[1] - d[1] * depth,
            center[2] - d[2] * depth,
        );
        finite_param(tx, "insertion-channel seat x", span)?;
        finite_param(ty, "insertion-channel seat y", span)?;
        finite_param(tz, "insertion-channel seat z", span)?;
        let seated = self.backend.translate(seated, tx, ty, tz).map_err(|e| {
            let span = e.span.unwrap_or(span);
            Diagnostic::error(
                format!(
                    "could not seat the insert for the insertion channel (kernel: {})",
                    e.message
                ),
                span,
            )
            .with_code("E0459")
        })?;

        // (4) CUTTER: the EXACT SWEPT SILHOUETTE of the seated insert along the entry
        // normal `d`, grown by the radial `clearance_dist` and prismed by a generous
        // length. `swept_outline` projects the insert's shadow onto the plane ⊥ `d`
        // (EXACT hidden-line removal — a CYLINDER yields a ROUND channel, the spool its
        // exact square, NEVER a bounding box), grows it outward by the clearance (a 2D
        // offset on the projection plane — do NOT also bbox-expand), and sweeps it from
        // the insert's DEEP end by `length`. It is ONE projection + ONE prism: it does
        // NOT fuse a per-step copy chain (O(copies) booleans on a complex imported B-rep,
        // pathologically slow), yet it tightly CONTAINS the insert at every point of its
        // straight-line travel, so the build-time check still verifies a clean path.
        //
        // `length` spans the insert's full axial extent along `d` plus the base's extent
        // along `d` plus a generous margin: the cutter starts at the insert's deep end and
        // over-runs past the entry into empty space (which cuts nothing), so it covers the
        // whole channel without ever breaching the far wall. The insert's axial extent is
        // MEASURED on the seated insert; a degenerate/un-measurable extent (the no-kernel
        // stub) falls back to the base extent + margin, still generous.
        let margin = 1.0_f64.max(depth * 0.1);
        let insert_axial = self
            .backend
            .bounding_extent(seated, d[0], d[1], d[2])
            .unwrap_or(0.0);
        let insert_axial = if insert_axial.is_finite() && insert_axial > 0.0 {
            insert_axial
        } else {
            0.0
        };
        let length = base_extent_along_d + insert_axial + 2.0 * margin;
        finite_param(length, "insertion-channel sweep length", span)?;
        let cutter = self
            .backend
            .swept_outline(seated, d[0], d[1], d[2], length, clearance_dist)
            .map_err(|e| {
                let espan = e.span.unwrap_or(span);
                Diagnostic::error(
                    format!(
                        "could not project the insertion-channel cutter silhouette \
                         (kernel: {})",
                        e.message
                    ),
                    espan,
                )
                .with_code("E0459")
            })?;
        let base = self.lower_shape(base_id)?.ok_or_else(|| {
            Diagnostic::error(
                "insertion_channel's base is a construction datum, not a solid",
                span,
            )
            .with_code("E0407")
        })?;
        let parts = [base, cutter];
        let carved = self
            .backend
            .construct(BooleanOp::Cut, &parts)
            .map_err(|e| {
                let span = e.span.unwrap_or(span);
                Diagnostic::error(
                    format!(
                        "could not carve the insertion channel (kernel: {})",
                        e.message
                    ),
                    span,
                )
                .with_code("E0459")
            })?;

        // The RETRACTION for the build-time check's straight-line path sweep: how far
        // back along `d` the seated insert begins FULLY CLEAR of the carved body, so the
        // sweep covers the whole approach down to the seat. The insert's own axial extent
        // along `d` lifts its trailing face clear of the entry face; adding the seat
        // `depth` (how far it sinks below that face) clears the carved channel's full
        // depth. Measured on the BARE seated insert (not the clearance-grown `offset`),
        // since the check sweeps the seated insert itself. A degenerate/un-measurable
        // extent (e.g. the no-kernel stub, or a real OCCT failure) falls back to a
        // GENEROUS retraction (the base extent along the axis + depth) rather than a
        // too-short one: an over-long sweep only ever checks MORE of the approach, never a
        // false pass from a sweep that stopped short. (On the stub every measurement is
        // indeterminate regardless, so the check never reports a silent pass either way.)
        let insert_extent = self
            .backend
            .bounding_extent(seated, d[0], d[1], d[2])
            .ok()
            .filter(|e| e.is_finite() && *e > 0.0);
        let retraction = match insert_extent {
            Some(e) => e + depth,
            None => base_extent_along_d + depth,
        };

        Ok(ChannelBuild {
            carved,
            seated_insert: seated,
            axis: d,
            retraction,
        })
    }

    /// Lower a `union(a, b, ...)` to a [`GeometryBackend::compound`] of its placed
    /// members, applying the CONNECTOR-DERIVED SOLVED transforms (Milestone 4).
    ///
    /// `union` GROUPS its members without WELDING them — the compound keeps each
    /// member a SEPARABLE solid (many bodies, exported as many `MANIFOLD_SOLID_BREP`s),
    /// which is what a multi-body deliverable needs (e.g. the inter-part clearance gap
    /// assembly-motion inference reads survives). To weld overlapping solids into ONE
    /// cuttable body use `fuse` (the explicit boolean weld), not `union`.
    ///
    /// This REPLACES the old `+X` placement heuristic: instead of guessing a
    /// running offset, we build the kernel-agnostic assembly graph
    /// ([`crate::assembly::build_graph`]) and SOLVE it
    /// ([`crate::assembly::solve`]) — every member's frame is DERIVED from the
    /// connector graph by propagation from the ground member (identity frame). The
    /// gear-mesh center distance, the bolted plate stack, etc. all come out of the
    /// solver, so a gear pair still exports its two gears at the derived center
    /// distance (`module*(z1+z2)/2`), now THROUGH the solver rather than a special
    /// case here.
    ///
    /// The union's members are exactly the solver's sub-parts in the same order
    /// (member `i` ⇔ `shape.inputs[i]`), so the solved transform for member `i`
    /// places `shape.inputs[i]`. Every closed-form transform the solver produces is
    /// a pure translation in the current surface (parts share the `+Z` axis / `Z=0`
    /// plane), so we apply it with [`GeometryBackend::translate`]; a non-identity
    /// rotation is asserted absent at this boundary (the trait has no `rotate`, and
    /// no surface construct yields one yet). A member the solver could not position
    /// (disconnected) is placed at identity here so the export still produces a
    /// solid — the loose-part check is what flags it.
    fn lower_union(&mut self, shape: &crate::ir::Shape, span: Span) -> Result<Handle, Diagnostic> {
        if shape.inputs.is_empty() {
            return Err(
                Diagnostic::error("union has no members to combine", span).with_code("E0406")
            );
        }

        // Build + solve the assembly graph ONCE.
        if self.union_poses.is_none() {
            self.union_poses = Some(MemberTransforms::of_unions(self.design, self.root)?);
            self.union_uses_fuse_graph = scoped_union_root(self.design, self.root).is_none();
        }
        let poses: Vec<_> = shape
            .inputs
            .iter()
            .map(|&id| {
                self.union_poses
                    .as_ref()
                    .map_or(crate::assembly::Transform::IDENTITY, |p| p.get(id))
            })
            .collect();
        if poses
            .iter()
            .any(|tf| *tf != crate::assembly::Transform::IDENTITY)
        {
            self.transformed_compounds.insert(shape.id);
        }
        // The members' independent sub-trees may be lowered on worker backends meanwhile
        // ([`parallel`]); the walk below adopts each where it reaches it.
        let placed = self.with_jobs(shape.id, |this| {
            let mut placed: Vec<Handle> = Vec::with_capacity(shape.inputs.len());
            for (&input, tf) in shape.inputs.iter().zip(poses) {
                let member = this.lower_shape(input)?.ok_or_else(|| {
                    Diagnostic::error("union member is a construction datum, not a solid", span)
                        .with_code("E0407")
                })?;
                // The solved transform for this member (identity if unsolved).
                let placed_member = this.apply_transform(member, &tf, span)?;
                placed.push(placed_member);
                // Record the member's PLACED handle against the IR shape it was built
                // from, so the discharge engine / collision check can measure it in
                // assembly position.
                this.placements.push((input, placed_member));
            }
            Ok(placed)
        })?;
        if placed.len() == 1 {
            // A single-member union is just that member.
            return Ok(placed[0]);
        }
        // A COMPOUND (not a boolean fuse) of the placed members: the members stay
        // SEPARABLE (many bodies, many exported solids), which multi-body
        // deliverables need. To weld overlapping solids into ONE cuttable body, use
        // `fuse` (which folds with `GeometryBackend::fuse`), not `union`.
        self.backend
            .compound(&placed)
            .map_err(|e| e.into_diagnostic(span))
    }

    /// Lower a `cut(base, tool)` to a [`GeometryBackend::cut`] (a `BRepAlgoAPI_Cut`
    /// in the OCCT backend): the general boolean DIFFERENCE `base − tool`. A
    /// SINGLE-BODY op (like [`lower_bore_hole`](Self::lower_bore_hole)), NOT an
    /// assembly composer like [`lower_union`](Self::lower_union) — it lowers both
    /// operands (which may be `move`d/`rotate`d, unlike `bore_hole`'s coaxial-`+Z`
    /// cutter) and removes one from the other.
    ///
    /// Both operands are guaranteed `Solid` by type-check (`cut: (Solid, Solid) ->
    /// Solid`), so a `None` (datum) operand here is an internal error, never user
    /// input. The base is `inputs[0]`, the tool `inputs[1]`.
    ///
    /// No-silent-failures guard ([`cut_effect`], only meaningful with a real kernel):
    ///  - tool ⊇ base (the cut removes ALL material, leaving a null/empty body)
    ///    => E0467, a HARD error rather than a silent empty solid.
    ///  - tool misses base, or the kernel silently no-ops on an operand (the cut removes
    ///    NOTHING, leaving the base unchanged) => E0468, a HARD error rather than a
    ///    silently-wrong result. So is a cut that cannot be judged.
    fn lower_cut(&mut self, shape: &crate::ir::Shape, span: Span) -> Result<Handle, Diagnostic> {
        let base_id = *shape.inputs.first().ok_or_else(|| {
            Diagnostic::error("cut has no base solid to remove material from", span)
                .with_code("E0467")
        })?;
        let tool_id = *shape.inputs.get(1).ok_or_else(|| {
            Diagnostic::error("cut has no tool solid to remove", span).with_code("E0467")
        })?;
        // Both operands are Solid (type-check guarantees it); a datum here would be
        // an internal error, not user input — surface it as one rather than panic.
        let base = self.lower_shape(base_id)?.ok_or_else(|| {
            Diagnostic::error(
                "internal error: cut's base is a construction datum, not a solid",
                span,
            )
            .with_code("E0402")
        })?;
        let tool = self.lower_shape(tool_id)?.ok_or_else(|| {
            Diagnostic::error(
                "internal error: cut's tool is a construction datum, not a solid",
                span,
            )
            .with_code("E0402")
        })?;

        self.memoized_boolean_result(shape, |backend| {
            let result = backend
                .construct(BooleanOp::Cut, &[base, tool])
                .map_err(|e| e.into_diagnostic(span))?;
            match cut_effect(backend, base, tool, result) {
                CutEffect::Removed => Ok(result),
                effect => Err(cut_refused("cut", effect, span)),
            }
        })
    }

    /// Lower a `cut_opt(base, tool)` ([`ShapeKind::CutOpt`]): the OPTIONAL cut. Exactly
    /// [`lower_cut`](Self::lower_cut) — same backend `cut`, same E0467 when the tool
    /// swallows the base, same E0468 when the kernel no-op'd on a tool that overlaps it — and
    /// the same decision ([`cut_effect`]), except when the tool genuinely MISSES the base: the
    /// BASE is returned unchanged and W0491 is recorded (a non-fatal warning — the author
    /// asked for "cut if it reaches").
    ///
    /// Only a real kernel measures volumes; on the stub every measurement is an `Err`,
    /// so the cut node is returned as-is.
    fn lower_cut_opt(
        &mut self,
        shape: &crate::ir::Shape,
        span: Span,
    ) -> Result<Handle, Diagnostic> {
        let operand = |i: usize| {
            shape.inputs.get(i).copied().ok_or_else(|| {
                Diagnostic::error("cut_opt needs a base and a tool solid", span).with_code("E0467")
            })
        };
        let (base_id, tool_id) = (operand(0)?, operand(1)?);
        let base = self.lower_shape(base_id)?.ok_or_else(|| {
            Diagnostic::error(
                "internal error: cut_opt's base is a construction datum, not a solid",
                span,
            )
            .with_code("E0402")
        })?;
        let tool = self.lower_shape(tool_id)?.ok_or_else(|| {
            Diagnostic::error(
                "internal error: cut_opt's tool is a construction datum, not a solid",
                span,
            )
            .with_code("E0402")
        })?;
        let result = self
            .backend
            .construct(BooleanOp::Cut, &[base, tool])
            .map_err(|e| e.into_diagnostic(span))?;
        match cut_effect(self.backend, base, tool, result) {
            CutEffect::Removed => Ok(result),
            CutEffect::Missed => {
                self.warnings.push(
                    Diagnostic::warning(
                        "cut_opt removed no material: the tool does not reach the base, so the \
                         base is used unchanged (this is cut_opt's optional behaviour; use `cut` \
                         to make a miss an error)",
                        span,
                    )
                    .with_code("W0491"),
                );
                Ok(base)
            }
            effect => Err(cut_refused("cut_opt", effect, span)),
        }
    }

    /// Lower an `intersect(a, b)` ([`ShapeKind::Intersect`]) to a
    /// [`GeometryBackend::intersect`] (a `BRepAlgoAPI_Common`): only the material inside
    /// both operands (`inputs[0]`, `inputs[1]`).
    ///
    /// No-silent-failures guard (only with a real kernel — the stub's `volume` is an
    /// `Err`, so it is skipped there): a result below `1e-6` mm³ means the operands do
    /// not overlap (or merely touch) — the hard error E0490, never a silent empty
    /// solid.
    fn lower_intersect(
        &mut self,
        shape: &crate::ir::Shape,
        span: Span,
    ) -> Result<Handle, Diagnostic> {
        let operand = |i: usize| {
            shape.inputs.get(i).copied().ok_or_else(|| {
                Diagnostic::error("intersect needs two solids", span).with_code("E0490")
            })
        };
        let (a_id, b_id) = (operand(0)?, operand(1)?);
        let a = self.lower_shape(a_id)?.ok_or_else(|| {
            Diagnostic::error(
                "internal error: intersect's first operand is a construction datum, not a solid",
                span,
            )
            .with_code("E0402")
        })?;
        let b = self.lower_shape(b_id)?.ok_or_else(|| {
            Diagnostic::error(
                "internal error: intersect's second operand is a construction datum, not a solid",
                span,
            )
            .with_code("E0402")
        })?;
        self.memoized_boolean_result(shape, |backend| {
            let result = backend
                .construct(BooleanOp::Intersect, &[a, b])
                .map_err(|e| e.into_diagnostic(span))?;
            if backend
                .volume_bounds(result)
                .is_some_and(|(low, _)| low > EMPTY_VOLUME)
            {
                return Ok(result);
            }
            if let Ok(v) = backend.volume(result) {
                if v <= EMPTY_VOLUME {
                    return Err(Diagnostic::error(
                    "intersect is empty: the two solids do not overlap (they are disjoint or only \
                     touch), so no material is inside both. Move them so they overlap.",
                    span,
                )
                .with_code("E0490"));
                }
            }
            Ok(result)
        })
    }

    /// Lower a `fuse(a, b, ...)` to ONE welded solid: the boolean UNION of its input
    /// solids FOLDED with [`GeometryBackend::fuse`] (`acc = fuse(acc, next)`). `fuse`
    /// is the EXPLICIT variadic weld builtin — it requires 2+ operands and folds them
    /// into a single connected body (one solid) — where
    /// [`lower_union`](Self::lower_union) composes a connector-derived assembly. Members
    /// are placed by the SAME solved connector transforms `union` uses, so a fuse of
    /// connector-placed geometry still seats correctly.
    ///
    /// A degenerate fuse is rejected HERE, at the kernel boundary, mirroring the cut
    /// (E0468) degeneracy guard:
    ///  - fewer than two real solids to fuse => E0480 (a weld needs two bodies),
    ///  - a boolean result that measures empty (the fold collapsed to nothing) => E0480.
    fn lower_fuse(&mut self, shape: &crate::ir::Shape, span: Span) -> Result<Handle, Diagnostic> {
        let transforms = self.fuse_transforms(&shape.inputs);
        let poses: Vec<_> = shape
            .inputs
            .iter()
            .map(|&id| transforms.map_or(crate::assembly::Transform::IDENTITY, |p| p.get(id)))
            .collect();
        if poses
            .iter()
            .any(|tf| *tf != crate::assembly::Transform::IDENTITY)
        {
            self.transformed_compounds.insert(shape.id);
        }
        let mut placed: Vec<Handle> = Vec::with_capacity(shape.inputs.len());
        for (&input, tf) in shape.inputs.iter().zip(poses) {
            let member = self.lower_shape(input)?.ok_or_else(|| {
                Diagnostic::error("fuse member is a construction datum, not a solid", span)
                    .with_code("E0407")
            })?;
            let placed_member = self.apply_transform(member, &tf, span)?;
            placed.push(placed_member);
            self.placements.push((input, placed_member));
        }
        if placed.len() < 2 {
            return Err(Diagnostic::error(
                "fuse needs at least two solids to weld into one body — a fuse of a \
                 single solid is meaningless. Pass 2+ overlapping solids, or use the \
                 solid directly.",
                span,
            )
            .with_code("E0480"));
        }
        // One welded body: a single n-ary boolean union (the stub folds binary fuses).
        self.memoized_boolean_result(shape, |backend| {
            let acc = backend
                .construct(BooleanOp::Fuse, &placed)
                .map_err(|e| e.into_diagnostic(span))?;
            if backend.volume_bounds(acc).is_some_and(|(low, _)| low > 0.0) {
                return Ok(acc);
            }
            // A fuse that measures empty collapsed to nothing — a degenerate weld. On the
            // OCCT-free stub `volume` is unmeasurable (`Err`), so the guard is skipped.
            if let Ok(vol) = backend.volume(acc) {
                if vol <= 0.0 {
                    return Err(Diagnostic::error(
                        "fuse produced an empty solid — the boolean union collapsed to \
                     nothing. Check the operands are non-degenerate solids.",
                        span,
                    )
                    .with_code("E0480"));
                }
            }
            Ok(acc)
        })
    }

    fn fuse_transforms(&mut self, inputs: &[ShapeId]) -> Option<&MemberTransforms> {
        if self.union_uses_fuse_graph {
            return self.union_poses.as_ref();
        }
        let members = self.fuse_members.get_or_insert_with(|| {
            crate::history::assembly_root(self.design)
                .into_iter()
                .flat_map(|root| crate::assembly::leaf_members(self.design, root))
                .collect()
        });
        if !inputs.iter().any(|id| members.contains(id)) {
            return None;
        }
        Some(
            self.fuse_poses
                .get_or_insert_with(|| MemberTransforms::new(self.design, None, false)),
        )
    }

    /// Lower a `linear_pattern(solid, count, spacing, axis)` to a
    /// [`GeometryBackend::compound`] of `count` copies of the base solid, copy `k`
    /// translated by `k*spacing` along the pattern axis (`+Z`, the datum
    /// convention). PURE REUSE of [`GeometryBackend::translate`] +
    /// [`GeometryBackend::compound`] — exactly the ops `union` lowers to. The base
    /// solid is built ONCE; each copy reuses that single handle (translated), so the
    /// kernel never re-derives the geometry.
    ///
    /// Positivity is enforced HERE, at the kernel boundary, mirroring the box
    /// (E0422) and gear (E0404) positivity guards (`count`/`spacing` are runtime
    /// values, so this is the same lowering-time guard those use, not a static
    /// type-check):
    ///  - `count < 1` (or non-finite) => E0423 (a pattern needs at least one copy),
    ///  - `count > MAX_PATTERN_COPIES` => E0431 (the runaway guard; fuel does not
    ///    reach lowering, so this bounds the copy count BEFORE the loop),
    ///  - non-positive `spacing` => E0424 (copies would coincide or invert).
    ///
    /// A `count` of exactly 1 is the base solid placed at the origin (no translate,
    /// no compound) — the degenerate-but-valid single-copy pattern, matching how a
    /// single-member `union` returns its lone member.
    fn lower_linear_pattern(
        &mut self,
        shape: &crate::ir::Shape,
        count: f64,
        spacing: f64,
        span: Span,
    ) -> Result<Handle, Diagnostic> {
        // Validate + cap the copy count BEFORE any allocation or loop (E0423 / E0431).
        let n = pattern_count(count, "linear_pattern", "E0423", span)?;
        finite_param(spacing, "linear_pattern spacing", span)?;
        // Non-positive spacing would stack every copy on top of the first (or march
        // backwards), collapsing the pattern. Reject it before the kernel.
        if spacing <= 0.0 {
            return Err(
                Diagnostic::error("a linear_pattern's spacing must be positive", span)
                    .with_code("E0424"),
            );
        }

        // The base solid is inputs[0]; the axis (inputs[1]) is a construction datum
        // and is not built — the pattern marches along it (`+Z`, the datum
        // convention shared with cylinder/bore_hole/gear).
        let base_id = *shape.inputs.first().ok_or_else(|| {
            Diagnostic::error("linear_pattern has no base solid to repeat", span).with_code("E0423")
        })?;
        let base = self.lower_shape(base_id)?.ok_or_else(|| {
            Diagnostic::error(
                "linear_pattern's base is a construction datum, not a solid",
                span,
            )
            .with_code("E0407")
        })?;

        // A single copy is just the base solid (no translate, no compound) — the
        // same shortcut a single-member union takes.
        if n == 1 {
            return Ok(base);
        }

        let mut placed: Vec<Handle> = Vec::with_capacity(n as usize);
        for k in 0..n {
            if k == 0 {
                placed.push(base);
            } else {
                // The per-copy offset is defined ONCE in `crate::placement` so the
                // dimensioning walk (`crate::dimension`) and this kernel lowering
                // place copy `k` identically — a pure extraction, same value.
                let [_, _, dz] = crate::placement::linear_pattern_offset(k as i64, spacing);
                finite_param(dz, "linear_pattern offset", span)?;
                let copy = self
                    .backend
                    .translate(base, 0.0, 0.0, dz)
                    .map_err(|e| e.into_diagnostic(span))?;
                placed.push(copy);
            }
        }
        self.backend
            .compound(&placed)
            .map_err(|e| e.into_diagnostic(span))
    }

    /// Lower a `circular_pattern(solid, count, radius, axis)` (a bolt circle) to a
    /// [`GeometryBackend::compound`] of `count` copies of the base solid arranged
    /// evenly around a full circle of `radius` centred on the pattern axis (`+Z`,
    /// the datum convention). Each copy is first translated OUT by `radius` along
    /// `+X`, then rotated about the global Z axis by `k * 2π/count` (k = 0..count-1)
    /// so the copies land on the circle at an even angular step. PURE REUSE of
    /// [`GeometryBackend::translate`] + [`GeometryBackend::rotate_z`] +
    /// [`GeometryBackend::compound`] — exactly the ops the assembly placement and
    /// `union` lower to. The base solid is built ONCE; every copy reuses that single
    /// handle (translated, then rotated), so the kernel never re-derives geometry.
    ///
    /// Positivity is enforced HERE, at the kernel boundary, mirroring the
    /// linear_pattern (E0423 / E0424), box (E0422) and gear (E0404) positivity
    /// guards (`count`/`radius` are runtime values, so this is the same
    /// lowering-time guard those use, not a static type-check):
    ///  - `count < 1` (or non-finite) => E0425 (a pattern needs at least one copy),
    ///  - `count > MAX_PATTERN_COPIES` => E0431 (the runaway guard; fuel does not
    ///    reach lowering, so this bounds the copy count BEFORE the loop),
    ///  - non-positive `radius` => E0426 (the bolt circle would collapse to a point).
    ///
    /// A `count` of exactly 1 is a single copy placed on the circle (translated out
    /// by `radius`, the angle-0 position) — the degenerate-but-valid single-copy
    /// pattern, with no `rotate_z` and no `compound`, matching how a single-member
    /// `union`/`linear_pattern` returns its lone placement.
    fn lower_circular_pattern(
        &mut self,
        shape: &crate::ir::Shape,
        count: f64,
        radius: f64,
        span: Span,
    ) -> Result<Handle, Diagnostic> {
        // Validate + cap the copy count BEFORE any allocation or loop (E0425 / E0431).
        let n = pattern_count(count, "circular_pattern", "E0425", span)?;
        finite_param(radius, "circular_pattern radius", span)?;
        // Non-positive radius would collapse every copy onto the axis (the centre),
        // stacking them on top of each other. Reject it before the kernel.
        if radius <= 0.0 {
            return Err(
                Diagnostic::error("a circular_pattern's radius must be positive", span)
                    .with_code("E0426"),
            );
        }

        // The base solid is inputs[0]; the axis (inputs[1]) is a construction datum
        // and is not built — the pattern revolves about it (`+Z`, the datum
        // convention shared with cylinder/bore_hole/gear/linear_pattern).
        let base_id = *shape.inputs.first().ok_or_else(|| {
            Diagnostic::error("circular_pattern has no base solid to repeat", span)
                .with_code("E0425")
        })?;
        let base = self.lower_shape(base_id)?.ok_or_else(|| {
            Diagnostic::error(
                "circular_pattern's base is a construction datum, not a solid",
                span,
            )
            .with_code("E0407")
        })?;

        // Every copy sits on the circle: translate the base OUT by `radius` along +X
        // once; that radial-arm handle is the angle-0 copy and the thing each later
        // copy rotates. Built once, reused for all copies.
        // The radial arm `(radius, 0, 0)` is defined ONCE in `crate::placement`
        // (shared with the dimensioning walk) — a pure extraction, same value.
        let [arm_x, arm_y, arm_z] = crate::placement::circular_pattern_arm(radius);
        let arm = self
            .backend
            .translate(base, arm_x, arm_y, arm_z)
            .map_err(|e| e.into_diagnostic(span))?;

        // A single copy is just that radial placement (no rotate, no compound) — the
        // same shortcut a single-member union / linear_pattern takes.
        if n == 1 {
            return Ok(arm);
        }

        let mut placed: Vec<Handle> = Vec::with_capacity(n as usize);
        for k in 0..n {
            if k == 0 {
                placed.push(arm);
            } else {
                // The per-copy angle `k * 2π/count` is defined ONCE in
                // `crate::placement` (shared with the dimensioning walk) — a pure
                // extraction, same value.
                let theta = crate::placement::circular_pattern_angle(k as i64, n as i64);
                finite_param(theta, "circular_pattern angle", span)?;
                let copy = self
                    .backend
                    .rotate_z(arm, theta)
                    .map_err(|e| e.into_diagnostic(span))?;
                placed.push(copy);
            }
        }
        self.backend
            .compound(&placed)
            .map_err(|e| e.into_diagnostic(span))
    }

    /// Apply a SOLVED [`crate::assembly::Transform`] to a placed handle. Every
    /// transform the solver produces in the current surface is a pure translation,
    /// applied with [`GeometryBackend::translate`]; an identity transform is a
    /// no-op (so a ground member stays its own un-translated handle, matching the
    /// single-part / first-member expectations). A non-finite coordinate is
    /// rejected at this boundary BEFORE it reaches the kernel (a NaN/Inf can FAULT
    /// OCCT). A non-identity rotation is not representable through the current
    /// backend trait; the solver never emits one, but if one ever appears we reject
    /// it as an explicit unsupported-placement diagnostic rather than silently
    /// dropping the rotation.
    fn apply_transform(
        &mut self,
        handle: Handle,
        tf: &crate::assembly::Transform,
        span: Span,
    ) -> Result<Handle, Diagnostic> {
        if !tf.is_finite() {
            return Err(Diagnostic::error(
                "non-finite assembly placement transform; cannot build geometry",
                span,
            )
            .with_code("E0409"));
        }
        // Apply the rotation first (about the part's own axis = the origin), then the
        // translation: p' = rot·p + trans. The solver only ever emits a rotation
        // about Z (the gear-mesh phase that seats a tooth into the mate's gap); a
        // general 3D rotation is not representable through the backend and is rejected.
        // A pure Z-rotation (gear phase, legacy bayonet) keeps its exact historical
        // `rotate_z` path; a GENERAL 3D rotation (a located-interface mate on a tilted
        // face) goes through the general-axis `rotate` as an axis-angle pair. Only a
        // non-rigid (non-orthonormal) matrix is rejected.
        let handle = match z_rotation_angle(&tf.rot) {
            Some(theta) if theta.abs() > 1e-12 => self
                .backend
                .rotate_z(handle, theta)
                .map_err(|e| e.into_diagnostic(span))?,
            Some(_) => handle, // identity rotation: no-op
            None => match tf.axis_angle() {
                Some((_, angle)) if angle.abs() <= 1e-12 => handle,
                Some(([ax, ay, az], angle)) => self
                    .backend
                    .rotate(handle, ax, ay, az, angle)
                    .map_err(|e| e.into_diagnostic(span))?,
                None => {
                    return Err(Diagnostic::error(
                        "assembly placement is not a rigid rotation (non-orthonormal matrix); \
                         cannot build geometry",
                        span,
                    )
                    .with_code("E0410"));
                }
            },
        };
        let [dx, dy, dz] = tf.trans;
        if dx == 0.0 && dy == 0.0 && dz == 0.0 {
            return Ok(handle);
        }
        finite_param(dx, "assembly placement offset", span)?;
        finite_param(dy, "assembly placement offset", span)?;
        finite_param(dz, "assembly placement offset", span)?;
        self.backend
            .translate(handle, dx, dy, dz)
            .map_err(|e| e.into_diagnostic(span))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::eval::evaluate;
    use crate::lexer::lex;
    use crate::parser::parse;

    /// A resolved sub-shape key as a comparable `(centroid, normal)` tuple — the shape
    /// the determinism tests compare so a swapped centroid OR normal fails. A named
    /// alias keeps the nested-tuple signatures clippy-`type_complexity`-clean.
    type ResolvedFaceSeq = Vec<((f64, f64, f64), (f64, f64, f64))>;

    /// Parse + evaluate `src`, asserting a clean front end, and return the IR.
    fn design_of(src: &str) -> Design {
        let lexed = lex(src);
        assert!(lexed.errors.is_empty(), "lex errors: {:?}", lexed.errors);
        let parsed = parse(lexed.tokens, src.len());
        assert!(
            parsed.errors.is_empty(),
            "parse errors: {:?}",
            parsed.errors
        );
        let result = evaluate(&parsed.program);
        assert!(
            !result.has_errors(),
            "eval errors: {:?}",
            result.diagnostics
        );
        result.design
    }

    #[test]
    fn local_boolean_features_do_not_trigger_an_assembly_solve() {
        let design = design_of(include_str!("../../../examples/printed_leaf_stem.datum"));
        let graph = crate::assembly::build_graph(&design);
        let local = design
            .shapes
            .iter()
            .find(|s| {
                s.kind == ShapeKind::Fuse
                    && s.inputs
                        .iter()
                        .all(|id| graph.parts.iter().all(|p| p.shape != *id))
            })
            .unwrap();
        let mut backend = StubBackend::new();
        let mut lowerer = Lowerer::new(&design, &mut backend);
        assert!(lowerer.fuse_transforms(&local.inputs).is_none());
        assert!(lowerer.fuse_poses.is_none());

        let members: Vec<_> = graph.parts.iter().map(|p| p.shape).collect();
        let placed = lowerer.fuse_transforms(&members).unwrap();
        assert!(members
            .iter()
            .any(|&id| placed.get(id) != crate::assembly::Transform::IDENTITY));
    }

    const GEAR_PAIR: &str = r#"
        struct Bore     { d: Length, fit: FitClass }
        struct GearMesh { module: Length, pa: Angle, teeth: Count }

        fn main() {
            process fdm;
            emit gear_pair(module: 2.0mm, z1: 17, z2: 31, pa: 20deg);
        }

        fn gear(module: Length, teeth: Count, pa: Angle, bore: Length) -> Solid {
            let pitch_d: Length = module * teeth;
            let axis: Axis = datum_z();
            let blank = cylinder(pitch_d, 6.0mm, axis);
            let body  = bore_hole(blank, bore, axis);
            provide(body.inner, Bore { d: bore, fit: H7 });
            provide(body.axis,  GearMesh { module: module, pa: pa, teeth: teeth });
            return body;
        }

        fn gear_pair(module: Length, z1: Count, z2: Count, pa: Angle) -> Solid {
            let g1 = gear(module, z1, pa, 8.0mm);
            let g2 = gear(module, z2, pa, 8.0mm);
            connect(mesh(g1), mesh(g2));
            return union(g1, g2);
        }
    "#;

    const BUSHING: &str = r#"
        fn main() { emit bushing(); }
        fn bushing() -> Solid {
            let axis: Axis = datum_z();
            let blank = cylinder(12.0mm, 10.0mm, axis);
            let body  = bore_hole(blank, 6.0mm, axis);
            return body;
        }
    "#;

    // ---- StubBackend smoke tests -----------------------------------------

    #[test]
    fn stub_records_calls_in_order() {
        let mut b = StubBackend::new();
        let c = b.cylinder(10.0, 5.0).unwrap();
        let cut = b.cut(c, c).unwrap();
        assert_eq!(b.nodes().len(), 2);
        assert!(matches!(
            b.node(c),
            Some(StubNode::Cylinder { diameter, height })
                if *diameter == 10.0 && *height == 5.0
        ));
        assert!(matches!(b.node(cut), Some(StubNode::Cut { .. })));
    }

    #[test]
    fn stub_rotate_pushes_a_general_rotation_node() {
        // The general-axis `rotate` records a `StubNode::Rotate` carrying the axis
        // direction and angle verbatim — the stub is a faithful op recorder, not a
        // geometry engine. A bad handle is a clean Err, never a panic.
        let mut b = StubBackend::new();
        let c = b.cylinder(10.0, 5.0).unwrap();
        let r = b
            .rotate(c, 1.0, 0.0, 0.0, std::f64::consts::FRAC_PI_2)
            .unwrap();
        assert!(matches!(
            b.node(r),
            Some(StubNode::Rotate { inner, ax, ay, az, angle })
                if *inner == c
                    && *ax == 1.0
                    && *ay == 0.0
                    && *az == 0.0
                    && (*angle - std::f64::consts::FRAC_PI_2).abs() < 1e-12
        ));
        assert!(
            b.rotate(Handle(99), 0.0, 0.0, 1.0, 1.0).is_err(),
            "an out-of-range handle is an Err, not a panic"
        );
    }

    #[test]
    fn stub_measurements_are_unmeasurable_not_silent_values() {
        // The stub cannot measure real geometry: distance/common_volume must be
        // Err (so the discharge engine yields Indeterminate), never a fabricated
        // pass/fail number.
        let mut b = StubBackend::new();
        let c = b.cylinder(10.0, 5.0).unwrap();
        let d = b.cylinder(10.0, 5.0).unwrap();
        assert!(b.distance(c, d).is_err());
        assert!(b.common_volume(c, d).is_err());
        // measure_bbox has no StubBackend override: it inherits the trait default Err,
        // so the stub surfaces an indeterminate box, never a fabricated one.
        assert!(b.measure_bbox(c).is_err());
        // Bad handles are still errors, not panics.
        assert!(b.distance(c, Handle(99)).is_err());
        assert!(b.common_volume(Handle(99), c).is_err());
    }

    fn stub_fem_case(b: &mut StubBackend) -> FemCase {
        let part = b.box3(100.0, 10.0, 10.0).unwrap();
        let root = b.box3(1.0, 20.0, 20.0).unwrap();
        let tip = b.box3(1.0, 20.0, 20.0).unwrap();
        FemCase {
            name: "cantilever".into(),
            part,
            fixtures: vec![FemFixture {
                name: "root".into(),
                region: root,
            }],
            forces: vec![FemForce {
                name: "tip".into(),
                region: tip,
                force: [0.0, 0.0, -100.0],
            }],
            material: FemMaterial {
                name: "PLA".into(),
                youngs_modulus: 3500.0,
                poisson_ratio: 0.35,
                tensile_strength_xy: 50.0,
                tensile_strength_z: 30.0,
            },
            print: FemPrint::solid(),
            mesh: FemMeshSpec::default(),
            limits: FemLimits::default(),
            vtu: None,
        }
    }

    #[test]
    fn stub_structural_is_indeterminate_never_a_number() {
        let mut b = StubBackend::new();
        let case = stub_fem_case(&mut b);
        let nodes = b.nodes().len();
        match b
            .structural(&case)
            .expect("the stub answers, it does not fail")
        {
            FemOutcome::Indeterminate(i) => match *i {
                FemIndeterminate::NoKernel { ref detail } => {
                    assert!(detail.contains("OCCT"), "{detail}");
                    assert!(i.to_string().contains("FEM needs the OCCT backend"));
                }
                other => panic!("expected NoKernel, got {other:?}"),
            },
            other => panic!("expected Indeterminate, got {other:?}"),
        }
        assert_eq!(b.nodes().len(), nodes, "a query pushes no node");
    }

    #[test]
    fn stub_structural_still_reports_a_defective_case() {
        let mut b = StubBackend::new();
        let mut case = stub_fem_case(&mut b);
        case.fixtures.clear();
        assert_eq!(
            b.structural(&case).unwrap(),
            FemOutcome::Invalid(FemInvalid::NoFixture)
        );
        let mut case = stub_fem_case(&mut b);
        case.forces[0].force = [0.0; 3];
        assert_eq!(
            b.structural(&case).unwrap(),
            FemOutcome::Invalid(FemInvalid::NoLoad)
        );
        // A bad handle is a clean error, never a panic.
        let mut case = stub_fem_case(&mut b);
        case.forces[0].region = Handle(999);
        assert!(b.structural(&case).is_err());
    }

    /// A backend that does not implement `structural` inherits the default:
    /// INDETERMINATE (no kernel) for a valid case, never a panic.
    #[test]
    fn default_structural_is_indeterminate() {
        struct NoFem(StubBackend);
        impl GeometryBackend for NoFem {
            fn cylinder(&mut self, d: f64, h: f64) -> GeometryResult<Handle> {
                self.0.cylinder(d, h)
            }
            fn cone(&mut self, d0: f64, d1: f64, h: f64) -> GeometryResult<Handle> {
                self.0.cone(d0, d1, h)
            }
            fn box3(&mut self, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
                self.0.box3(dx, dy, dz)
            }
            fn cut(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
                self.0.cut(a, b)
            }
            fn fuse(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
                self.0.fuse(a, b)
            }
            fn translate(&mut self, h: Handle, x: f64, y: f64, z: f64) -> GeometryResult<Handle> {
                self.0.translate(h, x, y, z)
            }
            fn compound(&mut self, parts: &[Handle]) -> GeometryResult<Handle> {
                self.0.compound(parts)
            }
            fn distance(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
                self.0.distance(a, b)
            }
            fn common_volume(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
                self.0.common_volume(a, b)
            }
            fn volume(&mut self, h: Handle) -> GeometryResult<f64> {
                self.0.volume(h)
            }
            fn bounding_extent(
                &mut self,
                h: Handle,
                dx: f64,
                dy: f64,
                dz: f64,
            ) -> GeometryResult<f64> {
                self.0.bounding_extent(h, dx, dy, dz)
            }
            fn write_step(&mut self, h: Handle, path: &std::path::Path) -> GeometryResult<()> {
                self.0.write_step(h, path)
            }
            fn write_stl(
                &mut self,
                h: Handle,
                path: &std::path::Path,
                d: f64,
            ) -> GeometryResult<usize> {
                self.0.write_stl(h, path, d)
            }
        }
        let mut b = NoFem(StubBackend::new());
        let case = stub_fem_case(&mut b.0);
        assert!(matches!(
            b.structural(&case).unwrap(),
            FemOutcome::Indeterminate(ref i) if matches!(**i, FemIndeterminate::NoKernel { .. })
        ));
        let mut bad = case.clone();
        bad.fixtures.clear();
        assert_eq!(
            b.structural(&bad).unwrap(),
            FemOutcome::Invalid(FemInvalid::NoFixture)
        );
    }

    #[test]
    fn stub_rejects_out_of_range_handle() {
        let mut b = StubBackend::new();
        // No nodes yet: any handle is out of range.
        assert!(b.cut(Handle(0), Handle(1)).is_err());
        assert!(b.compound(&[]).is_err());
    }

    #[test]
    fn stub_exporters_write_valid_placeholder_files() {
        let mut b = StubBackend::new();
        let c = b.cylinder(10.0, 5.0).unwrap();
        let dir = std::env::temp_dir();
        let step = dir.join("datum_stub_test.step");
        let stl = dir.join("datum_stub_test.stl");
        b.write_step(c, &step).unwrap();
        let tris = b.write_stl(c, &stl, 0.1).unwrap();
        let step_text = std::fs::read_to_string(&step).unwrap();
        let stl_text = std::fs::read_to_string(&stl).unwrap();
        assert!(step_text.contains("ISO-10303-21"));
        assert!(stl_text.starts_with("solid"));
        assert_eq!(tris, 1);
        let _ = std::fs::remove_file(&step);
        let _ = std::fs::remove_file(&stl);
    }

    // ---- Lowering: bushing (cut of two cylinders) ------------------------

    #[test]
    fn lowering_bushing_is_a_cut_of_two_cylinders() {
        let design = design_of(BUSHING);
        let mut b = StubBackend::new();
        let root = lower(&design, &mut b).expect("bushing lowers");

        // The root must be a cut.
        let Some(StubNode::Cut { a, b: cutter }) = b.node(root) else {
            panic!("bushing root should be a cut, got {:?}", b.node(root));
        };
        // The blank (minuend) is the outer cylinder, diameter 12mm.
        assert!(matches!(
            b.node(*a),
            Some(StubNode::Cylinder { diameter, .. }) if *diameter == 12.0
        ));
        // The cutter is a translated bore cylinder of diameter 6mm.
        let Some(StubNode::Translate { inner, .. }) = b.node(*cutter) else {
            panic!("cutter should be translated, got {:?}", b.node(*cutter));
        };
        assert!(matches!(
            b.node(*inner),
            Some(StubNode::Cylinder { diameter, .. }) if *diameter == 6.0
        ));
    }

    #[test]
    fn lowering_a_spur_gear_is_a_zero_twist_gear_prism() {
        let src = r#"
            fn main() { process fdm; emit g(); }
            fn g() -> Solid {
                let axis: Axis = datum_z();
                return bore_hole(spur_gear(2.0mm, 17, 20deg, 6.0mm), 8.0mm, axis);
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let root = lower(&design, &mut b).expect("spur gear lowers");
        // A bored gear lowers to cut(gear_prism, translated bore cylinder).
        let Some(StubNode::Cut { a, .. }) = b.node(root) else {
            panic!("bored gear root should be a cut, got {:?}", b.node(root));
        };
        assert!(
            matches!(
                b.node(*a),
                Some(StubNode::GearPrism { twist, height, points })
                    if *twist == 0.0 && *height == 6.0 && *points > 17
            ),
            "the gear blank is a zero-twist gear prism with many profile points, got {:?}",
            b.node(*a)
        );
    }

    #[test]
    fn lowering_a_helical_gear_has_a_positive_twist() {
        let src = r#"
            fn main() { process fdm; emit g(); }
            fn g() -> Solid {
                let axis: Axis = datum_z();
                return bore_hole(helical_gear(2.0mm, 17, 20deg, 10.0mm, 20deg), 8.0mm, axis);
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let root = lower(&design, &mut b).expect("helical gear lowers");
        let Some(StubNode::Cut { a, .. }) = b.node(root) else {
            panic!("bored gear root should be a cut, got {:?}", b.node(root));
        };
        assert!(
            matches!(b.node(*a), Some(StubNode::GearPrism { twist, .. }) if *twist > 0.0),
            "the helical gear blank has a positive twist, got {:?}",
            b.node(*a)
        );
    }

    // ---- Lowering: revolve (a rectangular section spun about +Z) ----------

    #[test]
    fn lowering_a_revolve_is_one_revolve_node_with_its_params() {
        // revolve(20mm, 6mm, 360deg, axis) lowers to a single backend revolve call
        // carrying the section width/height and the sweep angle (in radians). The
        // axis input is a datum and is NOT built — exactly one backend node.
        let src = r#"
            fn main() { process fdm; emit disc(); }
            fn disc() -> Solid {
                let axis: Axis = datum_z();
                return revolve(20.0mm, 6.0mm, 360deg, axis);
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let root = lower(&design, &mut b).expect("revolve lowers");
        let Some(StubNode::Revolve {
            width,
            height,
            angle,
        }) = b.node(root)
        else {
            panic!(
                "a revolve should lower to a Revolve node, got {:?}",
                b.node(root)
            );
        };
        assert_eq!(*width, 20.0, "section width passes through");
        assert_eq!(*height, 6.0, "section height passes through");
        assert!(
            (*angle - std::f64::consts::TAU).abs() < 1e-9,
            "360deg is a full turn (2π rad), got {angle}"
        );
        // The axis datum builds nothing: exactly one backend node, the revolve.
        assert_eq!(
            b.nodes().len(),
            1,
            "only the revolve is built (the axis is a datum)"
        );
    }

    #[test]
    fn lowering_a_zero_height_revolve_is_e0427() {
        // A zero-area section is degenerate. Rejected at the kernel boundary with
        // E0427, mirroring the box (E0422) positivity guard.
        let src = r#"
            fn main() { process fdm; emit disc(); }
            fn disc() -> Solid {
                let axis: Axis = datum_z();
                return revolve(20.0mm, 0.0mm, 360deg, axis);
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let err = lower(&design, &mut b).expect_err("a zero-height revolve must be rejected");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0427")),
            "got: {err:?}"
        );
    }

    #[test]
    fn lowering_an_out_of_range_revolve_angle_is_e0428() {
        // An angle beyond a full turn (here 540deg) would self-overlap the section.
        // Rejected with E0428 at the kernel boundary.
        let src = r#"
            fn main() { process fdm; emit disc(); }
            fn disc() -> Solid {
                let axis: Axis = datum_z();
                return revolve(20.0mm, 6.0mm, 540deg, axis);
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let err = lower(&design, &mut b).expect_err("an over-2π revolve must be rejected");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0428")),
            "got: {err:?}"
        );
    }

    // ---- Lowering: linear_pattern (compound of translated copies) --------

    #[test]
    fn lowering_a_linear_pattern_is_a_compound_of_translated_copies() {
        // linear_pattern(peg, 3, 10mm, axis) builds the peg ONCE and groups three
        // copies (the base + two translates) into a compound — pure reuse of the
        // translate + compound backend ops, like union. Copy k sits at k*10mm on Z.
        let src = r#"
            fn main() { process fdm; emit row(); }
            fn row() -> Solid {
                let axis: Axis = datum_z();
                let peg = cylinder(6.0mm, 4.0mm, axis);
                return linear_pattern(peg, 3, 10.0mm, axis);
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let root = lower(&design, &mut b).expect("linear pattern lowers");

        let Some(StubNode::Compound { parts }) = b.node(root) else {
            panic!(
                "a 3-copy pattern root should be a compound, got {:?}",
                b.node(root)
            );
        };
        assert_eq!(parts.len(), 3, "three copies in the compound");
        // Copy 0 is the un-translated base cylinder (diameter 6mm).
        assert!(matches!(
            b.node(parts[0]),
            Some(StubNode::Cylinder { diameter, height }) if *diameter == 6.0 && *height == 4.0
        ));
        // Copies 1 and 2 are translates of that SAME base handle, at 10mm and 20mm.
        let base = parts[0];
        for (k, &p) in parts.iter().enumerate().skip(1) {
            let Some(StubNode::Translate { inner, dx, dy, dz }) = b.node(p) else {
                panic!("copy {k} should be a translate, got {:?}", b.node(p));
            };
            assert_eq!(*inner, base, "every copy reuses the single base handle");
            assert_eq!((*dx, *dy), (0.0, 0.0), "the pattern marches along +Z only");
            assert_eq!(*dz, (k as f64) * 10.0, "copy {k} sits at k*spacing on Z");
        }
    }

    #[test]
    fn lowering_a_single_copy_pattern_is_just_the_base_solid() {
        // count == 1 is the degenerate-but-valid single-copy pattern: no translate,
        // no compound — the base solid itself (mirroring a single-member union).
        let src = r#"
            fn main() { process fdm; emit row(); }
            fn row() -> Solid {
                let axis: Axis = datum_z();
                let peg = cylinder(6.0mm, 4.0mm, axis);
                return linear_pattern(peg, 1, 10.0mm, axis);
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let root = lower(&design, &mut b).expect("single-copy pattern lowers");
        assert!(
            matches!(b.node(root), Some(StubNode::Cylinder { diameter, .. }) if *diameter == 6.0),
            "a 1-copy pattern is just the base cylinder, got {:?}",
            b.node(root)
        );
    }

    #[test]
    fn lowering_a_zero_count_pattern_is_e0423() {
        // count < 1 is degenerate (no copies). Rejected at the kernel boundary with
        // E0423, mirroring the box (E0422) / gear (E0404) positivity guards.
        let src = r#"
            fn main() { process fdm; emit row(); }
            fn row() -> Solid {
                let axis: Axis = datum_z();
                let peg = cylinder(6.0mm, 4.0mm, axis);
                return linear_pattern(peg, 0, 10.0mm, axis);
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let err = lower(&design, &mut b).expect_err("a zero-count pattern must be rejected");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0423")),
            "got: {err:?}"
        );
    }

    #[test]
    fn lowering_a_nonpositive_spacing_pattern_is_e0424() {
        // Non-positive spacing collapses every copy onto the first. Rejected with
        // E0424 at the kernel boundary.
        let src = r#"
            fn main() { process fdm; emit row(); }
            fn row() -> Solid {
                let axis: Axis = datum_z();
                let peg = cylinder(6.0mm, 4.0mm, axis);
                return linear_pattern(peg, 4, 0.0mm, axis);
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let err = lower(&design, &mut b).expect_err("a zero-spacing pattern must be rejected");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0424")),
            "got: {err:?}"
        );
    }

    #[test]
    fn lowering_a_huge_count_linear_pattern_is_e0431_not_a_hang() {
        // The fuel limiter bounds EVALUATION steps, not lowering: a pattern node costs
        // ~1 fuel to evaluate and store, but `lower()` is not fuel-limited. A count far
        // beyond MAX_PATTERN_COPIES must be rejected at the kernel boundary with E0431
        // BEFORE any with_capacity/loop — turning the untrusted-AI runaway into a clean
        // localized error instead of an unbounded allocation + b-rep build loop.
        let src = format!(
            r#"
            fn main() {{ process fdm; emit row(); }}
            fn row() -> Solid {{
                let axis: Axis = datum_z();
                let peg = cylinder(6.0mm, 4.0mm, axis);
                return linear_pattern(peg, {}, 10.0mm, axis);
            }}
        "#,
            super::MAX_PATTERN_COPIES + 1
        );
        let design = design_of(&src);
        let mut b = StubBackend::new();
        let err = lower(&design, &mut b).expect_err("an over-large pattern count must be rejected");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0431")),
            "got: {err:?}"
        );
    }

    #[test]
    fn lowering_a_max_count_linear_pattern_is_accepted() {
        // The cap is INCLUSIVE: exactly MAX_PATTERN_COPIES copies must still lower
        // (the boundary is `> MAX`, not `>= MAX`), so the guard rejects only genuine
        // runaways, never a legitimate-if-large pattern.
        let src = format!(
            r#"
            fn main() {{ process fdm; emit row(); }}
            fn row() -> Solid {{
                let axis: Axis = datum_z();
                let peg = cylinder(6.0mm, 4.0mm, axis);
                return linear_pattern(peg, {}, 10.0mm, axis);
            }}
        "#,
            super::MAX_PATTERN_COPIES
        );
        let design = design_of(&src);
        let mut b = StubBackend::new();
        let root = lower(&design, &mut b).expect("a max-count pattern lowers");
        let Some(StubNode::Compound { parts }) = b.node(root) else {
            panic!("a max-count pattern is a compound, got {:?}", b.node(root));
        };
        assert_eq!(parts.len(), super::MAX_PATTERN_COPIES as usize);
    }

    // ---- Lowering: circular_pattern (bolt circle of revolved copies) -----

    #[test]
    fn lowering_a_circular_pattern_is_a_compound_of_rotated_radial_copies() {
        // circular_pattern(boss, 4, 25mm, axis) builds the boss ONCE, swings it out
        // onto a 25mm radius (one translate), then groups four copies (the radial arm
        // + three rotate_z'd copies of it) into a compound — pure reuse of the
        // translate + rotate_z + compound backend ops. Copy k sits at angle k*2π/4.
        let src = r#"
            fn main() { process fdm; emit bolts(); }
            fn bolts() -> Solid {
                let axis: Axis = datum_z();
                let boss = cylinder(6.0mm, 4.0mm, axis);
                return circular_pattern(boss, 4, 25.0mm, axis);
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let root = lower(&design, &mut b).expect("circular pattern lowers");

        let Some(StubNode::Compound { parts }) = b.node(root) else {
            panic!(
                "a 4-copy pattern root should be a compound, got {:?}",
                b.node(root)
            );
        };
        assert_eq!(parts.len(), 4, "four copies in the compound");
        // Copy 0 is the radial arm: the base translated OUT by 25mm along +X.
        let Some(StubNode::Translate {
            inner: arm_base,
            dx,
            dy,
            dz,
        }) = b.node(parts[0])
        else {
            panic!(
                "copy 0 should be the radial-arm translate, got {:?}",
                b.node(parts[0])
            );
        };
        assert_eq!(
            (*dx, *dy, *dz),
            (25.0, 0.0, 0.0),
            "radial arm sits at +X radius"
        );
        // That arm wraps the base cylinder (diameter 6mm).
        assert!(matches!(
            b.node(*arm_base),
            Some(StubNode::Cylinder { diameter, height }) if *diameter == 6.0 && *height == 4.0
        ));
        let arm = parts[0];
        let step = std::f64::consts::TAU / 4.0;
        // Copies 1..3 are rotate_z of that SAME radial arm handle, at k*2π/4.
        for (k, &p) in parts.iter().enumerate().skip(1) {
            let Some(StubNode::RotateZ { inner, angle }) = b.node(p) else {
                panic!("copy {k} should be a rotate_z, got {:?}", b.node(p));
            };
            assert_eq!(
                *inner, arm,
                "every copy reuses the single radial-arm handle"
            );
            assert!(
                (*angle - (k as f64) * step).abs() < 1e-12,
                "copy {k} sits at the even angular step k*2π/count"
            );
        }
    }

    #[test]
    fn lowering_a_single_copy_circular_pattern_is_just_the_radial_arm() {
        // count == 1 is the degenerate-but-valid single-copy pattern: one copy placed
        // on the circle (the base translated out by radius), no rotate, no compound —
        // mirroring a single-member union / linear_pattern.
        let src = r#"
            fn main() { process fdm; emit bolts(); }
            fn bolts() -> Solid {
                let axis: Axis = datum_z();
                let boss = cylinder(6.0mm, 4.0mm, axis);
                return circular_pattern(boss, 1, 25.0mm, axis);
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let root = lower(&design, &mut b).expect("single-copy pattern lowers");
        let Some(StubNode::Translate { dx, dy, dz, .. }) = b.node(root) else {
            panic!(
                "a 1-copy bolt circle is just the radial arm, got {:?}",
                b.node(root)
            );
        };
        assert_eq!(
            (*dx, *dy, *dz),
            (25.0, 0.0, 0.0),
            "the lone copy sits on the circle"
        );
    }

    #[test]
    fn lowering_a_zero_count_circular_pattern_is_e0425() {
        // count < 1 is degenerate (no copies). Rejected at the kernel boundary with
        // E0425, mirroring the linear_pattern (E0423) / box (E0422) positivity guards.
        let src = r#"
            fn main() { process fdm; emit bolts(); }
            fn bolts() -> Solid {
                let axis: Axis = datum_z();
                let boss = cylinder(6.0mm, 4.0mm, axis);
                return circular_pattern(boss, 0, 25.0mm, axis);
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let err = lower(&design, &mut b).expect_err("a zero-count pattern must be rejected");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0425")),
            "got: {err:?}"
        );
    }

    #[test]
    fn lowering_a_nonpositive_radius_circular_pattern_is_e0426() {
        // Non-positive radius collapses every copy onto the axis (the centre).
        // Rejected with E0426 at the kernel boundary.
        let src = r#"
            fn main() { process fdm; emit bolts(); }
            fn bolts() -> Solid {
                let axis: Axis = datum_z();
                let boss = cylinder(6.0mm, 4.0mm, axis);
                return circular_pattern(boss, 6, 0.0mm, axis);
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let err = lower(&design, &mut b).expect_err("a zero-radius pattern must be rejected");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0426")),
            "got: {err:?}"
        );
    }

    #[test]
    fn lowering_a_huge_count_circular_pattern_is_e0431_not_a_hang() {
        // Same fuel-below-the-boundary runaway as the linear case: a count far beyond
        // MAX_PATTERN_COPIES must be rejected with E0431 at the kernel boundary BEFORE
        // any with_capacity/loop, never an unbounded rotate_z/compound build.
        let src = format!(
            r#"
            fn main() {{ process fdm; emit bolts(); }}
            fn bolts() -> Solid {{
                let axis: Axis = datum_z();
                let boss = cylinder(6.0mm, 4.0mm, axis);
                return circular_pattern(boss, {}, 25.0mm, axis);
            }}
        "#,
            super::MAX_PATTERN_COPIES + 1
        );
        let design = design_of(&src);
        let mut b = StubBackend::new();
        let err = lower(&design, &mut b).expect_err("an over-large pattern count must be rejected");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0431")),
            "got: {err:?}"
        );
    }

    // ---- Lowering: fillet (round all edges of a solid) -------------------

    #[test]
    fn lowering_a_fillet_is_a_fillet_node_over_the_base_solid() {
        // fillet(box, 4mm) builds the box ONCE and wraps it in a single fillet node
        // at the given radius — pure reuse of the backend `fillet` op, like the way
        // bore_hole wraps its blank.
        let src = r#"
            fn main() { process fdm; emit b(); }
            fn b() -> Solid {
                let block = box(50.0mm, 30.0mm, 20.0mm);
                return fillet(block, 4.0mm);
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let root = lower(&design, &mut b).expect("fillet lowers");

        let Some(StubNode::Fillet { inner, radius }) = b.node(root) else {
            panic!(
                "a fillet root should be a fillet node, got {:?}",
                b.node(root)
            );
        };
        assert_eq!(*radius, 4.0, "the fillet records its uniform radius");
        // The wrapped node is the base box (50 x 30 x 20).
        assert!(matches!(
            b.node(*inner),
            Some(StubNode::Box { dx, dy, dz }) if *dx == 50.0 && *dy == 30.0 && *dz == 20.0
        ));
    }

    #[test]
    fn lowering_a_nonpositive_fillet_radius_is_e0429() {
        // A zero/negative radius rounds nothing (or inverts): degenerate. Rejected at
        // the kernel boundary with E0429, mirroring the box (E0422) positivity guard.
        let src = r#"
            fn main() { process fdm; emit b(); }
            fn b() -> Solid {
                let block = box(50.0mm, 30.0mm, 20.0mm);
                return fillet(block, 0.0mm);
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let err = lower(&design, &mut b).expect_err("a zero-radius fillet must be rejected");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0429")),
            "got: {err:?}"
        );
    }

    // ---- Lowering: shell (hollow a solid, open faces) --------------------

    #[test]
    fn lowering_a_shell_is_a_shell_node_over_the_base_solid() {
        // shell(box, b.face_top, 2mm) builds the box ONCE and wraps it in a single
        // shell node — pure reuse of the backend `shell` op, like fillet/bore_hole.
        // The resolved open-face count is exactly 1 (the single +Z face).
        let src = r#"
            fn main() { process fdm; emit b(); }
            fn b() -> Solid {
                let block = box(50.0mm, 30.0mm, 20.0mm);
                return shell(block, block.face_top, 2.0mm);
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let root = lower(&design, &mut b).expect("shell lowers");

        let Some(StubNode::Shell {
            inner,
            open_faces,
            thickness,
        }) = b.node(root)
        else {
            panic!(
                "a shell root should be a shell node, got {:?}",
                b.node(root)
            );
        };
        assert_eq!(*thickness, 2.0, "the shell records its wall thickness");
        assert_eq!(*open_faces, 1, "`.face_top` resolves to exactly one face");
        assert!(matches!(
            b.node(*inner),
            Some(StubNode::Box { dx, dy, dz }) if *dx == 50.0 && *dy == 30.0 && *dz == 20.0
        ));
    }

    #[test]
    fn lowering_a_shell_with_a_list_of_open_faces_resolves_each() {
        // The list form `[b.face_top, b.face_xmin]` opens two faces — the resolved key
        // count is 2 (a tray). The single form is sugar for a 1-element list.
        let src = r#"
            fn main() { process fdm; emit b(); }
            fn b() -> Solid {
                let block = box(50.0mm, 30.0mm, 20.0mm);
                return shell(block, [block.face_top, block.face_xmin], 1.5mm);
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let root = lower(&design, &mut b).expect("list-form shell lowers");
        let Some(StubNode::Shell { open_faces, .. }) = b.node(root) else {
            panic!("expected a shell node, got {:?}", b.node(root));
        };
        assert_eq!(*open_faces, 2, "two distinct faces resolve to two keys");
    }

    #[test]
    fn lowering_a_face_tag_on_a_non_box_is_e0434() {
        // The face-tag catalog is defined for the `box` primitive (§5/§7 Phase 1). A
        // `.face_top` on a cylinder names no face under the rule → E0434, never a
        // silent empty open set.
        let src = r#"
            fn main() { process fdm; emit b(); }
            fn b() -> Solid {
                let cyl = cylinder(34.0mm, 20.0mm, datum_z());
                return shell(cyl, cyl.face_top, 2.0mm);
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let err = lower(&design, &mut b).expect_err("a zero-match face tag must be rejected");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0434")),
            "expected E0434, got: {err:?}"
        );
    }

    #[test]
    fn lowering_a_nonpositive_shell_thickness_is_e0437() {
        // A zero/negative thickness hollows nothing (or inverts): degenerate. Rejected
        // at the kernel boundary with E0437, mirroring the box (E0422) guard.
        let src = r#"
            fn main() { process fdm; emit b(); }
            fn b() -> Solid {
                let block = box(50.0mm, 30.0mm, 20.0mm);
                return shell(block, block.face_top, 0.0mm);
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let err = lower(&design, &mut b).expect_err("a zero-thickness shell must be rejected");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0437")),
            "expected E0437, got: {err:?}"
        );
    }

    #[test]
    fn lowering_a_too_thick_shell_wall_is_e0437() {
        // A thickness ≥ half the smallest extent (here 20mm/2 = 10mm) would consume the
        // whole wall — rejected with E0437 before the kernel.
        let src = r#"
            fn main() { process fdm; emit b(); }
            fn b() -> Solid {
                let block = box(50.0mm, 30.0mm, 20.0mm);
                return shell(block, block.face_top, 12.0mm);
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let err = lower(&design, &mut b).expect_err("a too-thick wall must be rejected");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0437")),
            "expected E0437, got: {err:?}"
        );
    }

    #[test]
    fn lowering_a_shell_opening_all_faces_is_e0438() {
        // Opening the universal `all` set (every face) leaves no closed wall to hollow
        // against — E0438, never a silent degenerate shell.
        let src = r#"
            fn main() { process fdm; emit b(); }
            fn b() -> Solid {
                let block = box(50.0mm, 30.0mm, 20.0mm);
                return shell(block, block.face_all, 2.0mm);
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let err = lower(&design, &mut b).expect_err("opening all faces must be rejected");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0438")),
            "expected E0438, got: {err:?}"
        );
    }

    #[test]
    fn box_face_tag_resolution_is_canonical_and_total() {
        // The §3 rule resolves the box catalog to the expected centroids/normals, and
        // an unknown tag resolves to the EMPTY set (the caller turns that into E0434).
        let ext = Some((50.0, 30.0, 20.0));
        let top = resolve_box_face_tag(ext, "top");
        assert_eq!(top.len(), 1);
        assert_eq!(top[0].point, (25.0, 15.0, 20.0));
        assert_eq!(top[0].normal, (0.0, 0.0, 1.0));

        let bottom = resolve_box_face_tag(ext, "bottom");
        assert_eq!(bottom[0].point, (25.0, 15.0, 0.0));
        assert_eq!(bottom[0].normal, (0.0, 0.0, -1.0));

        let all = resolve_box_face_tag(ext, "all");
        assert_eq!(all.len(), 6, "`all` names every face");
        // The §3 canonical tie-break orders by (z, y, x): the -Z bottom (z=0) sorts
        // first, the +Z top (z=20) sorts last.
        assert_eq!(
            all.first().unwrap().point.2,
            0.0,
            "bottom (z=0) sorts first"
        );
        assert_eq!(all.last().unwrap().point.2, 20.0, "top (z=20) sorts last");

        // Unknown tag / non-box base => empty (a zero-match, E0434 upstream).
        assert!(resolve_box_face_tag(ext, "nope").is_empty());
        assert!(resolve_box_face_tag(None, "top").is_empty());
    }

    #[test]
    fn shell_face_tag_resolution_is_deterministic_across_build_orders() {
        // DESIGN RISK #2 (the determinism contract): the SAME logical box reached by
        // two GENUINELY DIFFERENT arithmetic paths to the same extents must resolve
        // `.face_top` (and the universal `all`) to the BIT-IDENTICAL canonical key
        // sequence — the resolution depends only on the IR extents + the tag, never the
        // kernel's face order. The two "build orders" below compute the same
        // (50, 30, 20) extents two different ways (a direct triple vs. a sum/product
        // reduction), so any order-dependence in the rule would surface as a mismatch.
        let order_a = Some((50.0, 30.0, 20.0));
        // Same extents reached differently: 50 = 30 + 20, 30 = 6 * 5, 20 = 100 / 5.
        let order_b = Some((30.0 + 20.0, 6.0 * 5.0, 100.0 / 5.0));
        assert_eq!(order_a, order_b, "the two build orders are the same box");

        // `.face_top` resolves to the IDENTICAL key (centroid AND normal) both ways.
        let top_a = resolve_box_face_tag(order_a, "top");
        let top_b = resolve_box_face_tag(order_b, "top");
        assert_eq!(
            top_a.len(),
            top_b.len(),
            "same resolved face count both ways"
        );
        for (a, b) in top_a.iter().zip(top_b.iter()) {
            assert_eq!(a.point, b.point, "the resolved centroid is bit-identical");
            assert_eq!(a.normal, b.normal, "the resolved normal is bit-identical");
        }

        // And the universal `all` set is in the SAME canonical order both ways — the §3
        // tie-break, not kernel iteration order, owns the full (centroid, normal)
        // SEQUENCE. We compare the WHOLE FaceKey, not just the centroid, so a swapped
        // normal would also fail.
        let all_a = resolve_box_face_tag(order_a, "all");
        let all_b = resolve_box_face_tag(order_b, "all");
        let seq = |ks: &[FaceKey]| -> ResolvedFaceSeq {
            ks.iter().map(|k| (k.point, k.normal)).collect()
        };
        assert_eq!(
            seq(&all_a),
            seq(&all_b),
            "the canonical face-key SEQUENCE is identical across build orders"
        );
    }

    #[test]
    fn shell_face_tag_resolution_matches_through_the_full_lowering() {
        // Build the SAME 50x30x20 cup two different ways — once with the block bound
        // by `let`, once with the same block flowed through a helper fn — and assert
        // the lowered shell records the SAME resolved open-face count, end to end. The
        // reference scheme is stable under how the box reaches `shell`, not just in the
        // rule in isolation (design risk #2, through the lowerer).
        let via_let = r#"
            fn main() { process fdm; emit b(); }
            fn b() -> Solid {
                let block = box(50.0mm, 30.0mm, 20.0mm);
                return shell(block, block.face_top, 2.0mm);
            }
        "#;
        let via_helper = r#"
            fn main() { process fdm; emit b(); }
            fn mk() -> Solid { return box(50.0mm, 30.0mm, 20.0mm); }
            fn b() -> Solid {
                let block = mk();
                return shell(block, block.face_top, 2.0mm);
            }
        "#;
        // Lower each source, assert the shell records the SAME open-face COUNT, AND —
        // to pin design risk #2 directly at the datum-core boundary — recover each
        // design's box extents and resolve `.face_top` through the SAME canonical rule
        // the lowerer uses, then compare the full resolved FaceKey SEQUENCE (centroid +
        // normal), not merely the count.
        let resolve_of = |src: &str| -> (usize, ResolvedFaceSeq) {
            let design = design_of(src);
            let mut b = StubBackend::new();
            let root = lower(&design, &mut b).expect("shell lowers");
            let open_faces = match b.node(root) {
                Some(StubNode::Shell { open_faces, .. }) => *open_faces,
                other => panic!("expected a shell, got {other:?}"),
            };
            // Recover the box extents from the IR and resolve the open-face tag through
            // the canonical §3 rule — the exact selection the lowerer performed.
            let extents = design.shapes.iter().find_map(|s| match &s.kind {
                ShapeKind::Box { dx, dy, dz } => Some((dx.value, dy.value, dz.value)),
                _ => None,
            });
            let keys: ResolvedFaceSeq = resolve_box_face_tag(extents, "top")
                .iter()
                .map(|k| (k.point, k.normal))
                .collect();
            (open_faces, keys)
        };
        let (count_let, keys_let) = resolve_of(via_let);
        let (count_helper, keys_helper) = resolve_of(via_helper);
        assert_eq!(
            count_let, count_helper,
            "the same cup built two ways resolves the same open-face set"
        );
        assert_eq!(
            keys_let, keys_helper,
            "the resolved open-face KEY SEQUENCE is identical across build methods"
        );
        assert_eq!(count_let, 1, "the cup opens exactly one face");
        assert_eq!(
            keys_let.len(),
            1,
            "the resolved key set is exactly one face"
        );
    }

    // ---- Edge tags + selective fillet/chamfer (Pillar 2 Phase 2) ---------

    #[test]
    fn box_edge_tag_resolution_is_canonical_and_total() {
        // The §3 EDGE rule resolves the box edge catalog (§5) to the expected
        // midpoints, and an unknown tag / non-box base resolves to the EMPTY set (the
        // caller turns that into E0434).
        let ext = Some((50.0, 30.0, 20.0));
        let top = resolve_box_edge_tag(ext, "top");
        assert_eq!(top.len(), 4, "`top` names the 4 top-rim edges");
        assert!(top.iter().all(|e| e.point.2 == 20.0), "all at z=dz");

        let bottom = resolve_box_edge_tag(ext, "bottom");
        assert_eq!(bottom.len(), 4, "`bottom` names the 4 bottom-rim edges");
        assert!(bottom.iter().all(|e| e.point.2 == 0.0), "all at z=0");

        let vertical = resolve_box_edge_tag(ext, "vertical");
        assert_eq!(vertical.len(), 4, "`vertical` names the 4 uprights");
        assert!(
            vertical.iter().all(|e| e.length == 20.0),
            "each upright is dz=20mm long"
        );

        let all = resolve_box_edge_tag(ext, "all");
        assert_eq!(all.len(), 12, "`all` names every edge of the box");
        // The §3 canonical tie-break orders by (z, y, x, length): the bottom rim
        // (z=0) sorts first, the top rim (z=dz) sorts last.
        assert_eq!(all.first().unwrap().point.2, 0.0, "bottom edge sorts first");
        assert_eq!(all.last().unwrap().point.2, 20.0, "top edge sorts last");

        // Unknown tag / non-box base => empty (a zero-match, E0434 upstream).
        assert!(resolve_box_edge_tag(ext, "nope").is_empty());
        assert!(resolve_box_edge_tag(None, "top").is_empty());
    }

    #[test]
    fn edge_between_names_exactly_one_edge_for_adjacent_faces() {
        // Approach C: the edge shared by two ADJACENT faces is unique. top + xmin share
        // the single top-rim edge at x=0; the resolution is deterministic.
        let ext = Some((50.0, 30.0, 20.0));
        let e = resolve_box_edge_between(ext, "top", "xmin")
            .expect("top + xmin share exactly one edge");
        assert_eq!(e.len(), 1, "adjacent faces share exactly one edge");
        assert_eq!(e[0].point, (0.0, 15.0, 20.0), "the +Z, x=0 rim edge");
    }

    #[test]
    fn edge_between_opposite_faces_share_zero_edges() {
        // top + bottom are OPPOSITE faces — they share NO edge. The resolver returns
        // None (the caller maps that to E0444, never a silent empty pick).
        let ext = Some((50.0, 30.0, 20.0));
        assert!(
            resolve_box_edge_between(ext, "top", "bottom").is_none(),
            "opposite faces share no edge → None (E0444 upstream)"
        );
    }

    #[test]
    fn box_edge_tag_resolution_is_deterministic_across_resolutions() {
        // DESIGN RISK #2 (the determinism contract) for EDGES: resolving the same tag
        // twice yields a bit-identical key SEQUENCE — the §3 tie-break, not kernel
        // order, owns it. `all` is the strongest check (all 12 edges, canonically
        // ordered).
        let ext = Some((50.0, 30.0, 20.0));
        let a = resolve_box_edge_tag(ext, "all");
        let b = resolve_box_edge_tag(ext, "all");
        let keys_a: Vec<((f64, f64, f64), f64)> = a.iter().map(|e| (e.point, e.length)).collect();
        let keys_b: Vec<((f64, f64, f64), f64)> = b.iter().map(|e| (e.point, e.length)).collect();
        assert_eq!(
            keys_a, keys_b,
            "the canonical edge-key SEQUENCE is identical across resolutions"
        );
        // And the edge_between of the same two faces is stable.
        let one = resolve_box_edge_between(ext, "top", "ymax");
        let two = resolve_box_edge_between(ext, "top", "ymax");
        assert_eq!(one, two, "edge_between is deterministic");
    }

    #[test]
    fn lowering_a_selective_fillet_records_the_resolved_edge_count() {
        // fillet_edges(b.edge_vertical, 4mm) builds the box ONCE and wraps it in a
        // single FilletEdges node recording the 4 RESOLVED vertical edges (the §3 rule
        // selected them) — a SUBSET of the 12, proving selectivity at the IR level.
        let src = r#"
            fn main() { process fdm; emit b(); }
            fn b() -> Solid {
                let block = box(50.0mm, 30.0mm, 20.0mm);
                return fillet_edges(block.edge_vertical, 4.0mm);
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let root = lower(&design, &mut b).expect("selective fillet lowers");
        let Some(StubNode::FilletEdges {
            inner,
            edges,
            radius,
        }) = b.node(root)
        else {
            panic!("expected a fillet_edges node, got {:?}", b.node(root));
        };
        assert_eq!(*radius, 4.0, "the selective fillet records its radius");
        assert_eq!(
            *edges, 4,
            "only the 4 vertical edges were resolved (a subset of 12)"
        );
        assert!(matches!(
            b.node(*inner),
            Some(StubNode::Box { dx, dy, dz }) if *dx == 50.0 && *dy == 30.0 && *dz == 20.0
        ));
    }

    #[test]
    fn fillet_in_lowers_to_one_region_selected_node_over_a_cut_and_its_region() {
        // `fillet_in(cut(...), r, region)` is ONE IR node with inputs [base, region],
        // lowering to ONE backend `fillet_in` whose base is the built `cut` and whose
        // region is the built (moved) region box — the selection itself is the kernel's.
        let src = r#"
            fn main() { process fdm; emit tub(); }
            fn tub() -> Solid {
                let slotted = cut(box(40.0mm, 30.0mm, 20.0mm),
                                  move(box(20.0mm, 6.0mm, 16.0mm), 10.0mm, 12.0mm, 5.0mm));
                let mouth = move(box(24.0mm, 10.0mm, 4.0mm), 8.0mm, 10.0mm, 18.0mm);
                return fillet_in(slotted, 1.5mm, mouth);
            }
        "#;
        let design = design_of(src);
        let node = design
            .shapes
            .iter()
            .find(|s| matches!(s.kind, ShapeKind::FilletIn { .. }))
            .expect("a FilletIn IR node");
        assert_eq!(node.inputs.len(), 2, "inputs are [base, region]");
        let mut b = StubBackend::new();
        let root = lower(&design, &mut b).expect("fillet_in lowers");
        let Some(StubNode::FilletIn {
            inner,
            region,
            radius,
        }) = b.node(root)
        else {
            panic!("expected a fillet_in node, got {:?}", b.node(root));
        };
        assert_eq!(*radius, 1.5);
        assert!(
            matches!(b.node(*inner), Some(StubNode::Cut { .. })),
            "base is the cut"
        );
        assert!(
            matches!(b.node(*region), Some(StubNode::Translate { dz, .. }) if *dz == 18.0),
            "region is the moved box"
        );
    }

    #[test]
    fn chamfer_in_lowers_to_a_region_selected_chamfer_node() {
        let src = r#"
            fn main() { process fdm; emit p(); }
            fn p() -> Solid {
                return chamfer_in(box(10.0mm, 10.0mm, 10.0mm), 0.5mm, box(20.0mm, 20.0mm, 20.0mm));
            }
        "#;
        let mut b = StubBackend::new();
        let root = lower(&design_of(src), &mut b).expect("chamfer_in lowers");
        assert!(
            matches!(b.node(root), Some(StubNode::ChamferIn { distance, .. }) if *distance == 0.5),
            "got {:?}",
            b.node(root)
        );
    }

    #[test]
    fn nonpositive_fillet_in_and_chamfer_in_sizes_reuse_e0429_and_e0432() {
        for (call, code) in [
            (
                "fillet_in(box(10.0mm, 10.0mm, 10.0mm), 0.0mm, box(20.0mm, 20.0mm, 20.0mm))",
                "E0429",
            ),
            (
                "fillet_in(box(10.0mm, 10.0mm, 10.0mm), -1.0mm, box(20.0mm, 20.0mm, 20.0mm))",
                "E0429",
            ),
            (
                "chamfer_in(box(10.0mm, 10.0mm, 10.0mm), 0.0mm, box(20.0mm, 20.0mm, 20.0mm))",
                "E0432",
            ),
        ] {
            let src = format!(
                "fn main() {{ process fdm; emit p(); }}\nfn p() -> Solid {{ return {call}; }}"
            );
            let mut b = StubBackend::new();
            let err = lower(&design_of(&src), &mut b).expect_err("a degenerate size is rejected");
            assert!(
                err.iter().any(|d| d.code.as_deref() == Some(code)),
                "{call}: expected {code}, got {err:?}"
            );
        }
    }

    #[test]
    fn a_backend_e0483_is_surfaced_as_the_region_selects_no_edges_diagnostic() {
        // The empty-selection guard is the kernel's (the stub cannot classify); the
        // lowerer must turn a backend `Err` coded E0483 into the localized E0483, and any
        // other backend failure into the E0430 fillet-failure family.
        struct Refuses(StubBackend, Option<&'static str>);
        impl GeometryBackend for Refuses {
            fn cylinder(&mut self, d: f64, h: f64) -> GeometryResult<Handle> {
                self.0.cylinder(d, h)
            }
            fn cone(&mut self, a: f64, b: f64, h: f64) -> GeometryResult<Handle> {
                self.0.cone(a, b, h)
            }
            fn box3(&mut self, x: f64, y: f64, z: f64) -> GeometryResult<Handle> {
                self.0.box3(x, y, z)
            }
            fn cut(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
                self.0.cut(a, b)
            }
            fn fuse(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
                self.0.fuse(a, b)
            }
            fn translate(&mut self, h: Handle, x: f64, y: f64, z: f64) -> GeometryResult<Handle> {
                self.0.translate(h, x, y, z)
            }
            fn compound(&mut self, p: &[Handle]) -> GeometryResult<Handle> {
                self.0.compound(p)
            }
            fn distance(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
                self.0.distance(a, b)
            }
            fn common_volume(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
                self.0.common_volume(a, b)
            }
            fn volume(&mut self, h: Handle) -> GeometryResult<f64> {
                self.0.volume(h)
            }
            fn bounding_extent(
                &mut self,
                h: Handle,
                x: f64,
                y: f64,
                z: f64,
            ) -> GeometryResult<f64> {
                self.0.bounding_extent(h, x, y, z)
            }
            fn write_step(&mut self, h: Handle, p: &std::path::Path) -> GeometryResult<()> {
                self.0.write_step(h, p)
            }
            fn write_stl(
                &mut self,
                h: Handle,
                p: &std::path::Path,
                d: f64,
            ) -> GeometryResult<usize> {
                self.0.write_stl(h, p, d)
            }
            // The backend owns the message text: a coded E0483 carries its complete
            // explanation; an uncoded kernel failure names the selected-edge count.
            fn fillet_in(&mut self, _h: Handle, _r: Handle, _s: f64) -> GeometryResult<Handle> {
                Err(match self.1 {
                    Some(code) => GeometryError::new(
                        "the region selects no edges of the solid — an edge is selected only if \
                         it lies ENTIRELY inside-or-on the region",
                    )
                    .with_code(code),
                    None => GeometryError::new("fillet_in on 4 selected edge(s): did not converge"),
                })
            }
        }
        let src = r#"
            fn main() { process fdm; emit p(); }
            fn p() -> Solid {
                return fillet_in(box(10.0mm, 10.0mm, 10.0mm), 1.0mm, box(20.0mm, 20.0mm, 20.0mm));
            }
        "#;
        let design = design_of(src);
        let err = lower(&design, &mut Refuses(StubBackend::new(), Some("E0483")))
            .expect_err("an empty selection fails");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0483")
                && d.message
                    .starts_with("fillet_in: the region selects no edges")),
            "the backend's E0483 text is passed through, prefixed with the op: {err:?}"
        );
        let err = lower(&design, &mut Refuses(StubBackend::new(), None))
            .expect_err("a kernel failure fails");
        let d = err
            .iter()
            .find(|d| d.code.as_deref() == Some("E0430"))
            .expect("E0430");
        assert!(
            d.message.contains("radius 1mm") && d.message.contains("4 selected edge"),
            "{d:?}"
        );
    }

    #[test]
    fn lowering_an_edge_between_fillet_records_one_edge() {
        // fillet_edges(edge_between(b.face_top, b.face_xmin), 3mm) resolves to EXACTLY
        // one edge (Approach C) — proving the edge_between operator names a single edge.
        let src = r#"
            fn main() { process fdm; emit b(); }
            fn b() -> Solid {
                let block = box(50.0mm, 30.0mm, 20.0mm);
                let e = edge_between(block.face_top, block.face_xmin);
                return fillet_edges(e, 3.0mm);
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let root = lower(&design, &mut b).expect("edge_between fillet lowers");
        let Some(StubNode::FilletEdges { edges, .. }) = b.node(root) else {
            panic!("expected a fillet_edges node, got {:?}", b.node(root));
        };
        assert_eq!(*edges, 1, "edge_between(top, xmin) names exactly one edge");
    }

    #[test]
    fn lowering_an_unknown_edge_tag_is_e0434() {
        // `.edge_diagonal` is not in the box catalog → a zero-match tag → E0434, never a
        // silent empty edge set.
        let src = r#"
            fn main() { process fdm; emit b(); }
            fn b() -> Solid {
                let block = box(50.0mm, 30.0mm, 20.0mm);
                return fillet_edges(block.edge_diagonal, 3.0mm);
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let err = lower(&design, &mut b).expect_err("an unknown edge tag must be rejected");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0434")),
            "expected E0434, got: {err:?}"
        );
    }

    #[test]
    fn lowering_a_nonpositive_selective_fillet_radius_is_e0435() {
        // A zero/negative radius rounds nothing (or inverts): degenerate. Rejected at
        // the kernel boundary with E0435 (the selective analogue of E0429).
        let src = r#"
            fn main() { process fdm; emit b(); }
            fn b() -> Solid {
                let block = box(50.0mm, 30.0mm, 20.0mm);
                return fillet_edges(block.edge_vertical, 0.0mm);
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let err =
            lower(&design, &mut b).expect_err("a zero-radius selective fillet must be rejected");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0435")),
            "expected E0435, got: {err:?}"
        );
    }

    #[test]
    fn lowering_a_nonpositive_selective_chamfer_distance_is_e0435() {
        // A zero/negative distance bevels nothing: degenerate. E0435, mirroring the
        // selective fillet guard.
        let src = r#"
            fn main() { process fdm; emit b(); }
            fn b() -> Solid {
                let block = box(50.0mm, 30.0mm, 20.0mm);
                return chamfer_edges(block.edge_top, -1.0mm);
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let err = lower(&design, &mut b)
            .expect_err("a negative-distance selective chamfer must be rejected");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0435")),
            "expected E0435, got: {err:?}"
        );
    }

    #[test]
    fn lowering_an_ambiguous_edge_between_is_e0444() {
        // top + bottom are OPPOSITE faces — they share no edge. edge_between is then
        // ambiguous/empty → E0444 at lowering, never a silent empty pick.
        let src = r#"
            fn main() { process fdm; emit b(); }
            fn b() -> Solid {
                let block = box(50.0mm, 30.0mm, 20.0mm);
                let e = edge_between(block.face_top, block.face_bottom);
                return fillet_edges(e, 3.0mm);
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let err = lower(&design, &mut b).expect_err("an ambiguous edge_between must be rejected");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0444")),
            "expected E0444, got: {err:?}"
        );
    }

    #[test]
    fn selective_fillet_resolves_fewer_edges_than_all_edges_fillet() {
        // SELECTIVITY at the IR level: a `vertical` selective fillet resolves 4 edges;
        // the universal `all` tag resolves all 12. Fewer edges rounded → less material
        // removed (the volume relationship is asserted end-to-end in the OCCT tests).
        let selective = r#"
            fn main() { process fdm; emit b(); }
            fn b() -> Solid {
                let block = box(50.0mm, 30.0mm, 20.0mm);
                return fillet_edges(block.edge_vertical, 3.0mm);
            }
        "#;
        let all_edges = r#"
            fn main() { process fdm; emit b(); }
            fn b() -> Solid {
                let block = box(50.0mm, 30.0mm, 20.0mm);
                return fillet_edges(block.edge_all, 3.0mm);
            }
        "#;
        let count = |src: &str| -> usize {
            let design = design_of(src);
            let mut b = StubBackend::new();
            let root = lower(&design, &mut b).expect("lowers");
            match b.node(root) {
                Some(StubNode::FilletEdges { edges, .. }) => *edges,
                other => panic!("expected fillet_edges, got {other:?}"),
            }
        };
        assert_eq!(count(selective), 4);
        assert_eq!(count(all_edges), 12);
        assert!(
            count(selective) < count(all_edges),
            "a selective fillet rounds FEWER edges than the all-edges fillet"
        );
    }

    // ---- Lowering: chamfer (bevel all edges of a solid) ------------------

    #[test]
    fn lowering_a_chamfer_is_a_chamfer_node_over_the_base_solid() {
        // chamfer(box, 4mm) builds the box ONCE and wraps it in a single chamfer node
        // at the given distance — pure reuse of the backend `chamfer` op, like the way
        // fillet wraps its base.
        let src = r#"
            fn main() { process fdm; emit b(); }
            fn b() -> Solid {
                let block = box(50.0mm, 30.0mm, 20.0mm);
                return chamfer(block, 4.0mm);
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let root = lower(&design, &mut b).expect("chamfer lowers");

        let Some(StubNode::Chamfer { inner, distance }) = b.node(root) else {
            panic!(
                "a chamfer root should be a chamfer node, got {:?}",
                b.node(root)
            );
        };
        assert_eq!(*distance, 4.0, "the chamfer records its uniform distance");
        // The wrapped node is the base box (50 x 30 x 20).
        assert!(matches!(
            b.node(*inner),
            Some(StubNode::Box { dx, dy, dz }) if *dx == 50.0 && *dy == 30.0 && *dz == 20.0
        ));
    }

    #[test]
    fn lowering_a_nonpositive_chamfer_distance_is_e0432() {
        // A zero/negative distance bevels nothing (or inverts): degenerate. Rejected
        // at the kernel boundary with E0432, mirroring the fillet (E0429) guard.
        let src = r#"
            fn main() { process fdm; emit b(); }
            fn b() -> Solid {
                let block = box(50.0mm, 30.0mm, 20.0mm);
                return chamfer(block, 0.0mm);
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let err = lower(&design, &mut b).expect_err("a zero-distance chamfer must be rejected");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0432")),
            "got: {err:?}"
        );
    }

    // ---- Lowering: extrude (a profile dragged along an axis) -------------

    #[test]
    fn lowering_an_extrude_is_a_profile_then_an_extrude_node() {
        // extrude(rect_profile(40,20), 25mm, datum_z()) discretizes the profile to a
        // planar face (a `profile` node) then prisms it 25mm along +Z (an `extrude`
        // node wrapping that face) — the two backend ops the design specifies.
        let src = r#"
            fn main() { process fdm; emit b(); }
            fn b() -> Solid {
                let sect = rect_profile(40.0mm, 20.0mm);
                return extrude(sect, 25.0mm, datum_z());
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let root = lower(&design, &mut b).expect("extrude lowers");

        let Some(StubNode::Extrude { profile, height }) = b.node(root) else {
            panic!(
                "an extrude root should be an extrude node, got {:?}",
                b.node(root)
            );
        };
        assert_eq!(*height, 25.0, "the extrude records its height");
        // The wrapped node is the profile face (a rectangle => 4 polygon vertices).
        assert!(matches!(
            b.node(*profile),
            Some(StubNode::Profile { points }) if *points == 4
        ));
    }

    #[test]
    fn lowering_a_hex_profile_discretizes_to_six_vertices() {
        // A regular_profile(6, …) lowers to a 6-vertex polygon face (one vertex per
        // side) — the deterministic discretization owned by datum-core.
        let src = r#"
            fn main() { process fdm; emit b(); }
            fn b() -> Solid {
                return extrude(regular_profile(6, 12.0mm), 25.0mm, datum_z());
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let root = lower(&design, &mut b).expect("hex extrude lowers");
        let Some(StubNode::Extrude { profile, .. }) = b.node(root) else {
            panic!("expected an extrude node");
        };
        assert!(matches!(
            b.node(*profile),
            Some(StubNode::Profile { points }) if *points == 6
        ));
    }

    #[test]
    fn lowering_a_nonpositive_extrude_height_is_e0441() {
        // A zero/negative height extrudes nothing: degenerate. Rejected at the kernel
        // boundary with E0441, mirroring the box (E0422) positivity guard.
        let src = r#"
            fn main() { process fdm; emit b(); }
            fn b() -> Solid {
                return extrude(rect_profile(40.0mm, 20.0mm), 0.0mm, datum_z());
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let err = lower(&design, &mut b).expect_err("a zero-height extrude must be rejected");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0441")),
            "got: {err:?}"
        );
    }

    #[test]
    fn lowering_a_degenerate_rect_profile_is_e0439() {
        // A zero-width profile has no area: degenerate. The discretization rejects it
        // with E0439 (mirroring the box E0422 positivity guard).
        let src = r#"
            fn main() { process fdm; emit b(); }
            fn b() -> Solid {
                return extrude(rect_profile(0.0mm, 20.0mm), 25.0mm, datum_z());
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let err = lower(&design, &mut b).expect_err("a degenerate profile must be rejected");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0439")),
            "got: {err:?}"
        );
    }

    #[test]
    fn lowering_a_two_sided_regular_profile_is_e0439() {
        // A polygon needs at least 3 sides; `regular_profile(2, …)` is rejected with
        // E0439 (a polygon is a triangle or more).
        let src = r#"
            fn main() { process fdm; emit b(); }
            fn b() -> Solid {
                return extrude(regular_profile(2, 12.0mm), 25.0mm, datum_z());
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let err = lower(&design, &mut b).expect_err("a 2-sided regular profile must be rejected");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0439")),
            "got: {err:?}"
        );
    }

    /// A builder outline's polygon keeps every vertex, samples each arc ON its circle at
    /// the fixed count, and a clockwise outline winds counter-clockwise with each arc
    /// keeping its through point (reversing twice is the identity).
    #[test]
    fn a_builder_outline_discretizes_on_its_circles_and_winds_ccw() {
        let pt = |x: f64, y: f64, t: Option<(f64, f64)>| OutlinePoint {
            at: (x, y),
            arc_through: t,
        };
        // A rounded slot (CCW): two half circles of r 2 about (±5, 0).
        let slot = [
            pt(-5.0, -2.0, None),
            pt(5.0, -2.0, Some((7.0, 0.0))),
            pt(5.0, 2.0, None),
            pt(-5.0, 2.0, Some((-7.0, 0.0))),
        ];
        let poly = outline_polygon(&slot).expect("polygon");
        // Half a turn is half the full-turn count: 32 segments per arc.
        let half = PROFILE_ARC_SEGMENTS as usize / 2;
        assert_eq!(poly.len(), 4 + 2 * (half - 1));
        for &(x, y) in &poly {
            let c = if x > 5.0 + 1e-12 {
                (5.0, 0.0)
            } else if x < -5.0 - 1e-12 {
                (-5.0, 0.0)
            } else {
                continue;
            };
            assert!(((x - c.0).hypot(y - c.1) - 2.0).abs() < 1e-12, "({x}, {y})");
        }
        assert_eq!(outline_ccw(&slot).expect("ccw"), slot.to_vec());
        // The same slot drawn clockwise: rewound, each arc still the same half circle.
        let cw = [
            pt(-5.0, -2.0, Some((-7.0, 0.0))),
            pt(-5.0, 2.0, None),
            pt(5.0, 2.0, Some((7.0, 0.0))),
            pt(5.0, -2.0, None),
        ];
        let back = outline_ccw(&cw).expect("rewound");
        assert_eq!(
            back,
            vec![
                pt(5.0, -2.0, Some((7.0, 0.0))),
                pt(5.0, 2.0, None),
                pt(-5.0, 2.0, Some((-7.0, 0.0))),
                pt(-5.0, -2.0, None),
            ]
        );
        let area2 = |p: &[(f64, f64)]| {
            (0..p.len())
                .map(|i| p[i].0 * p[(i + 1) % p.len()].1 - p[(i + 1) % p.len()].0 * p[i].1)
                .sum::<f64>()
        };
        let want = 2.0 * (4.0 * 5.0 * 2.0 + std::f64::consts::PI * 4.0);
        let got = area2(&outline_polygon(&back).unwrap());
        assert!(
            got > 0.0 && (got - want).abs() < 0.01 * want,
            "{got} {want}"
        );
        // A degenerate arc (collinear points) is an Err, never a panic.
        assert!(outline_polygon(&[pt(0.0, 0.0, Some((1.0, 0.0))), pt(2.0, 0.0, None)]).is_err());
        // The default backend face is the deterministic polygon (the stub's node count).
        let mut b = StubBackend::new();
        let h = b.profile_outline(&slot).expect("stub face");
        assert!(matches!(b.node(h), Some(StubNode::Profile { points }) if *points == poly.len()));
    }

    #[test]
    fn profile_polygon_is_deterministic_across_evaluations() {
        // DETERMINISM (design risk #2): the same source must discretize the same
        // profile to the SAME polygon, vertex-for-vertex, every time — the §3 contract.
        // Build the same hex profile twice and assert the polygons are byte-identical.
        let hex = Profile::Regular {
            n: crate::ir::Quantity::count(6.0),
            across_flats: crate::ir::Quantity::mm(12.0),
        };
        let a = profile_polygon(&hex, Span::new(0, 0)).expect("poly a");
        let b = profile_polygon(&hex, Span::new(0, 0)).expect("poly b");
        assert_eq!(a, b, "the same profile must discretize identically");
        assert_eq!(a.len(), 6, "a hexagon has 6 vertices");

        // Two ways to name the SAME circle (a fresh build each time) discretize to the
        // SAME polygon — the resolution does not depend on construction order. A
        // circle's polygon is only the approximation of its exact outline (two half
        // arcs, `circle_outline`), sampled ON the circle at the fixed count.
        let circ = Profile::Circle {
            d: crate::ir::Quantity::mm(20.0),
        };
        let c1 = profile_polygon(&circ, Span::new(0, 0)).expect("circle 1");
        let c2 = profile_polygon(&circ, Span::new(0, 0)).expect("circle 2");
        assert_eq!(c1, c2);
        assert_eq!(
            c1,
            outline_polygon(&circle_outline((0.0, 0.0), 10.0)).unwrap()
        );
        assert_eq!(c1.len(), PROFILE_ARC_SEGMENTS as usize);
        assert!(c1.iter().all(|&(x, y)| (x.hypot(y) - 10.0).abs() < 1e-12));
        // A degenerate circle is E0439 (non-finite: E0408), never a panic.
        for d in [0.0, -2.0] {
            let bad = Profile::Circle {
                d: crate::ir::Quantity::mm(d),
            };
            let e = profile_polygon(&bad, Span::new(0, 0)).expect_err("degenerate");
            assert_eq!(e.code.as_deref(), Some("E0439"), "{}", e.message);
        }
    }

    #[test]
    fn a_rounded_rect_is_four_exact_quarter_arcs_and_its_straight_sides() {
        use crate::ir::Quantity;
        let sp = Span::new(0, 0);
        let rr = |w: f64, h: f64, r: f64| Profile::RoundedRect {
            w: Quantity::mm(w),
            h: Quantity::mm(h),
            r: Quantity::mm(r),
        };
        // On the boundary of the rounded rectangle: inside the box, and on the corner
        // circle wherever it is past the straight sides.
        let on_boundary = |(x, y): (f64, f64), w: f64, h: f64, r: f64| {
            let (a, b) = (w / 2.0 - r, h / 2.0 - r);
            let (dx, dy) = ((x.abs() - a).max(0.0), (y.abs() - b).max(0.0));
            if dx > 0.0 && dy > 0.0 {
                (dx.hypot(dy) - r).abs() < 1e-9
            } else {
                (x.abs() - w / 2.0).abs() < 1e-9 || (y.abs() - h / 2.0).abs() < 1e-9
            }
        };
        // (w, h, r, outline vertices): 4 arcs + 4 sides; a stadium drops the two sides
        // its arcs meet across; 2r == w == h is a circle of four quarter arcs.
        // A side within the kernel's confusion distance (1e-7 mm) is dropped too: OCCT
        // refuses two vertices that close (E0443 on a valid profile); a longer one is kept.
        for (w, h, r, n) in [
            (40.0, 20.0, 9.0, 8),
            (40.0, 20.0, 10.0, 6),
            (20.0, 40.0, 10.0, 6),
            (20.0, 20.0, 10.0, 4),
            (20.0 + 5e-8, 40.0, 10.0, 6),
            (20.0 + 1e-6, 40.0, 10.0, 8),
        ] {
            let outline = rounded_rect_outline(w, h, r);
            assert_eq!(outline.len(), n, "{w}x{h} r{r}");
            assert_eq!(
                outline.iter().filter(|v| v.arc_through.is_some()).count(),
                4
            );
            for v in &outline {
                assert!(on_boundary(v.at, w, h, r), "{:?}", v.at);
                if let Some(t) = v.arc_through {
                    assert!(on_boundary(t, w, h, r), "{t:?}");
                }
            }
            // Its polygon is the outline's deterministic approximation, CCW, on the
            // boundary, the same on every call.
            let p = profile_polygon(&rr(w, h, r), sp).expect("polygon");
            assert_eq!(p, outline_polygon(&outline).unwrap());
            assert_eq!(p, profile_polygon(&rr(w, h, r), sp).unwrap());
            assert!(p.iter().all(|&q| on_boundary(q, w, h, r)));
            assert!(outline_ccw(&outline).is_ok());
        }
        // A degenerate or overlapping rounded rect is E0439, never a panic.
        for (w, h, r) in [(0.0, 10.0, 1.0), (10.0, 10.0, 0.0), (10.0, 10.0, 5.01)] {
            let e = profile_polygon(&rr(w, h, r), sp).expect_err("degenerate");
            assert_eq!(e.code.as_deref(), Some("E0439"), "{}", e.message);
        }
    }

    // ---- Lowering: sweep (a profile dragged along a path) ----------------

    #[test]
    fn lowering_a_sweep_is_a_profile_then_a_sweep_node() {
        // sweep(circle_profile(10), arc_path(30mm, 90deg)) discretizes the section to a
        // planar face (a `profile` node) then sweeps it along the arc polyline (a
        // `sweep` node wrapping that face) — the two backend ops the design specifies.
        let src = r#"
            fn main() { process fdm; emit b(); }
            fn b() -> Solid {
                let sect = circle_profile(10.0mm);
                let path = arc_path(30.0mm, 90deg);
                return sweep(sect, path);
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let root = lower(&design, &mut b).expect("sweep lowers");

        let Some(StubNode::Sweep { inner, path_points }) = b.node(root) else {
            panic!(
                "a sweep root should be a sweep node, got {:?}",
                b.node(root)
            );
        };
        // The wrapped node is the circle section face: its EXACT outline, which the stub
        // (no arcs) records as the outline's deterministic polygon.
        let circle = outline_polygon(&circle_outline((0.0, 0.0), 5.0)).unwrap();
        assert!(matches!(
            b.node(*inner),
            Some(StubNode::Profile { points }) if *points == circle.len()
        ));
        // The arc spine has at least two points (a 90° arc => one quarter-turn worth).
        assert!(*path_points >= 2, "the path has at least two points");
    }

    #[test]
    fn lowering_a_helix_sweep_builds_a_coarse_spring() {
        // A helix_path sweep lowers to a profile + sweep with a many-point spine (one
        // per path segment over the turns) — a coarse spring. It must lower cleanly.
        let src = r#"
            fn main() { process fdm; emit b(); }
            fn b() -> Solid {
                return sweep(circle_profile(3.0mm), helix_path(20.0mm, 8.0mm, 3));
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let root = lower(&design, &mut b).expect("helix sweep lowers");
        let Some(StubNode::Sweep { path_points, .. }) = b.node(root) else {
            panic!("expected a sweep node");
        };
        // 3 turns × 64 segments/turn => ~192 spine points: a genuine coarse helix.
        assert!(
            *path_points > 100,
            "a 3-turn helix should have many spine points, got {path_points}"
        );
    }

    #[test]
    fn lowering_a_degenerate_arc_path_is_e0440() {
        // arc_path with a zero radius (or an angle outside (0, 2π]) sweeps nothing:
        // degenerate. Rejected at the kernel boundary with E0440, mirroring revolve.
        let zero_radius = r#"
            fn main() { process fdm; emit b(); }
            fn b() -> Solid { return sweep(circle_profile(5.0mm), arc_path(0.0mm, 90deg)); }
        "#;
        let design = design_of(zero_radius);
        let mut b = StubBackend::new();
        let err = lower(&design, &mut b).expect_err("a zero-radius arc must be rejected");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0440")),
            "got: {err:?}"
        );

        // An angle beyond a full turn (> 2π) would self-overlap: also E0440.
        let big_angle = r#"
            fn main() { process fdm; emit b(); }
            fn b() -> Solid { return sweep(circle_profile(5.0mm), arc_path(30.0mm, 7.0rad)); }
        "#;
        let design = design_of(big_angle);
        let mut b = StubBackend::new();
        let err = lower(&design, &mut b).expect_err("a >2π arc angle must be rejected");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0440")),
            "got: {err:?}"
        );
    }

    #[test]
    fn lowering_a_degenerate_helix_path_is_e0440() {
        // helix_path with a non-positive pitch (or turns) sweeps nothing: E0440.
        let src = r#"
            fn main() { process fdm; emit b(); }
            fn b() -> Solid { return sweep(circle_profile(3.0mm), helix_path(20.0mm, 0.0mm, 3)); }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let err = lower(&design, &mut b).expect_err("a zero-pitch helix must be rejected");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0440")),
            "got: {err:?}"
        );
    }

    #[test]
    fn lowering_a_huge_helix_turns_is_e0440_not_a_hang() {
        // RUNAWAY GUARD (invariant 2): `turns` is an untrusted input that drives the
        // (non-fuel-limited) path discretization loop. A gigantic turns count must be a
        // clean E0440 (the MAX_PATH_SEGMENTS cap), NEVER a hang / OOM.
        let src = r#"
            fn main() { process fdm; emit b(); }
            fn b() -> Solid { return sweep(circle_profile(1.0mm), helix_path(10.0mm, 2.0mm, 1000000000)); }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let err = lower(&design, &mut b).expect_err("a runaway helix must be capped");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0440")),
            "got: {err:?}"
        );
    }

    #[test]
    fn path_wire_is_deterministic_across_evaluations() {
        // DETERMINISM (design risk #2): the same source must discretize the same path
        // to the SAME polyline, point-for-point, every time — the §3 contract. Build the
        // same arc and helix twice and assert the polylines are byte-identical.
        let arc = crate::ir::Path::Arc {
            radius: crate::ir::Quantity::mm(30.0),
            angle: crate::ir::Quantity::new(
                std::f64::consts::FRAC_PI_2,
                crate::units::Dimension::Angle,
            ),
        };
        let a1 = path_wire(&arc, Span::new(0, 0)).expect("arc 1");
        let a2 = path_wire(&arc, Span::new(0, 0)).expect("arc 2");
        assert_eq!(a1, a2, "the same arc path must discretize identically");
        assert!(a1.points.len() >= 2, "an arc has at least two points");
        // The first point is at the origin (where the profile section sits).
        assert_eq!(
            a1.points[0],
            (0.0, 0.0, 0.0),
            "the path starts at the origin"
        );

        let helix = crate::ir::Path::Helix {
            radius: crate::ir::Quantity::mm(20.0),
            pitch: crate::ir::Quantity::mm(8.0),
            turns: crate::ir::Quantity::count(3.0),
        };
        let h1 = path_wire(&helix, Span::new(0, 0)).expect("helix 1");
        let h2 = path_wire(&helix, Span::new(0, 0)).expect("helix 2");
        assert_eq!(h1, h2, "the same helix path must discretize identically");
        assert_eq!(
            h1.points[0],
            (0.0, 0.0, 0.0),
            "the helix starts at the origin"
        );
    }

    // ---- Lowering: loft (a list of profiles blended along an axis) -------

    #[test]
    fn lowering_a_loft_is_placed_profiles_then_a_loft_node() {
        // loft([rect, circle], 30mm, datum_z()) builds one profile face per section,
        // places each at its even height (a translate), then blends them (a `loft` node).
        let src = r#"
            fn main() { process fdm; emit b(); }
            fn b() -> Solid {
                return loft([rect_profile(40.0mm, 20.0mm), circle_profile(15.0mm)], 30.0mm, datum_z());
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let root = lower(&design, &mut b).expect("loft lowers");

        let Some(StubNode::Loft { sections }) = b.node(root) else {
            panic!("a loft root should be a loft node, got {:?}", b.node(root));
        };
        assert_eq!(sections.len(), 2, "two sections");
        // Each section is a placed (translated) profile face. The first is at Z=0, the
        // last at Z=30mm.
        let Some(StubNode::Translate {
            inner: f0, dz: z0, ..
        }) = b.node(sections[0])
        else {
            panic!("section 0 should be a placed face");
        };
        let Some(StubNode::Translate { dz: z1, .. }) = b.node(sections[1]) else {
            panic!("section 1 should be a placed face");
        };
        assert_eq!(*z0, 0.0, "the first section sits at Z=0");
        assert_eq!(*z1, 30.0, "the last section sits at Z=height");
        // The first wrapped face is the rectangle (4 vertices).
        assert!(matches!(
            b.node(*f0),
            Some(StubNode::Profile { points }) if *points == 4
        ));
    }

    #[test]
    fn lowering_a_one_profile_loft_is_e0442() {
        // A loft needs at least 2 profiles to blend between. One is degenerate: E0442.
        let src = r#"
            fn main() { process fdm; emit b(); }
            fn b() -> Solid {
                return loft([rect_profile(40.0mm, 20.0mm)], 30.0mm, datum_z());
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let err = lower(&design, &mut b).expect_err("a 1-profile loft must be rejected");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0442")),
            "got: {err:?}"
        );
    }

    #[test]
    fn lowering_a_runaway_loft_profile_list_is_e0442_not_a_hang() {
        // RUNAWAY GUARD (invariant 2): the profile list is an untrusted input that
        // drives the (non-fuel-limited) lowering loop. A list far over
        // MAX_PROFILE_SECTIONS must be a clean E0442, NEVER a hang. Build a list of
        // (MAX_PROFILE_SECTIONS + 1) profiles directly on the design and lower it.
        let mut design = Design::default();
        let mut profiles = Vec::new();
        for _ in 0..(MAX_PROFILE_SECTIONS + 1) {
            profiles.push(design.add_profile(Profile::Circle {
                d: crate::ir::Quantity::mm(10.0),
            }));
        }
        let axis = design.add_shape(ShapeKind::Axis, Span::new(0, 0), Vec::new());
        let root = design.add_shape(
            ShapeKind::Loft {
                profiles,
                height: crate::ir::Quantity::mm(30.0),
            },
            Span::new(0, 0),
            vec![axis],
        );
        // Lower the loft root directly (it is the emitted deliverable).
        let mut b = StubBackend::new();
        let err = lower_shape_to(&design, &mut b, root).expect_err("a runaway loft must be capped");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0442")),
            "got: {err:?}"
        );
    }

    #[test]
    fn lowering_a_nonpositive_loft_height_is_e0441() {
        // A zero/negative height lofts nothing: degenerate. Rejected with E0441.
        let src = r#"
            fn main() { process fdm; emit b(); }
            fn b() -> Solid {
                return loft([rect_profile(40.0mm, 20.0mm), circle_profile(15.0mm)], 0.0mm, datum_z());
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let err = lower(&design, &mut b).expect_err("a zero-height loft must be rejected");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0441")),
            "got: {err:?}"
        );
    }

    // ---- Lowering: gear_pair (placement at center distance) --------------

    #[test]
    fn lowering_gear_pair_is_a_compound_of_two_placed_gears() {
        let design = design_of(GEAR_PAIR);
        let mut b = StubBackend::new();
        let root = lower(&design, &mut b).expect("gear_pair lowers");

        // The assembly root COMPOUNDS its two placed members (union lowers to a
        // compound of SEPARABLE members — never a boolean fuse; `fuse` is the
        // explicit weld). `a` is the first member at identity, `second` the second
        // placed at the center distance.
        let parts = match b.node(root) {
            Some(StubNode::Compound { parts }) => parts.clone(),
            other => panic!("gear_pair root should be a compound, got {other:?}"),
        };
        assert_eq!(
            parts.len(),
            2,
            "gear pair compound has two members, got {parts:?}"
        );
        let (a, second) = (parts[0], parts[1]);

        // First member at identity: a cut (the bored blank), not translated.
        assert!(
            matches!(b.node(a), Some(StubNode::Cut { .. })),
            "first gear at identity should be a cut, got {:?}",
            b.node(a)
        );

        // Second member translated along +X by the center distance.
        let Some(StubNode::Translate { inner, dx, dy, dz }) = b.node(second) else {
            panic!("second gear should be translated, got {:?}", b.node(second));
        };
        // module 2mm, z1 17 -> d1 34mm; z2 31 -> d2 62mm => center distance 48mm.
        assert!(
            (*dx - 48.0).abs() < 1e-9,
            "center distance should be 48mm, got {dx}"
        );
        assert_eq!(*dy, 0.0);
        assert_eq!(*dz, 0.0);
        // The translated member is itself a cut (the second bored blank).
        assert!(matches!(b.node(*inner), Some(StubNode::Cut { .. })));
    }

    #[test]
    fn lowering_gear_pair_calls_backend_ops_in_expected_order() {
        // The full call sequence lowering issues, in order. Each gear:
        //   cylinder(blank), cylinder(cutter), translate(cutter), cut.
        // Then the pair: translate(gear2), compound (union lowers to a compound of
        // separable members, not a boolean fuse).
        let design = design_of(GEAR_PAIR);
        let mut b = StubBackend::new();
        lower(&design, &mut b).expect("gear_pair lowers");

        let kinds: Vec<&str> = b
            .nodes()
            .iter()
            .map(|n| match n {
                StubNode::Cylinder { .. } => "cylinder",
                StubNode::Cone { .. } => "cone",
                StubNode::Box { .. } => "box",
                StubNode::Revolve { .. } => "revolve",
                StubNode::SurfacePatch { .. } => "surface_patch",
                StubNode::TrimSurface { .. } => "trim_surface",
                StubNode::Sphere { .. } => "sphere",
                StubNode::RevolveProfile { .. } => "revolve_profile",
                StubNode::PointPathSweep { .. } => "sweep_point_path",
                StubNode::SegmentPathSweep { .. } => "sweep_segment_path",
                StubNode::SweepSections { .. } => "sweep_sections",
                StubNode::Cut { .. } => "cut",
                StubNode::Fuse { .. } => "fuse",
                StubNode::Intersect { .. } => "intersect",
                StubNode::Mirror { .. } => "mirror",
                StubNode::Translate { .. } => "translate",
                StubNode::Compound { .. } => "compound",
                StubNode::GearPrism { .. } => "gear",
                StubNode::RotateZ { .. } => "rotate_z",
                StubNode::Rotate { .. } => "rotate",
                StubNode::Fillet { .. } => "fillet",
                StubNode::Chamfer { .. } => "chamfer",
                StubNode::Profile { .. } => "profile",
                StubNode::OffsetProfile { .. } => "offset_profile",
                StubNode::FilletProfile { .. } => "fillet_profile",
                StubNode::Extrude { .. } => "extrude",
                StubNode::PrismSolid { .. } => "prism_solid",
                StubNode::SweptOutline { .. } => "swept_outline",
                StubNode::SweptVolume { .. } => "swept_volume",
                StubNode::OffsetSolid { .. } => "offset_shape",
                StubNode::Shell { .. } => "shell",
                StubNode::FilletEdges { .. } => "fillet_edges",
                StubNode::ChamferEdges { .. } => "chamfer_edges",
                StubNode::FilletIn { .. } => "fillet_in",
                StubNode::ChamferIn { .. } => "chamfer_in",
                StubNode::Sweep { .. } => "sweep",
                StubNode::Loft { .. } => "loft",
                StubNode::Stitch { .. } => "stitch",
                StubNode::Thicken { .. } => "thicken",
                StubNode::Imported { .. } => "imported",
                StubNode::MemoInstance { .. } => "memo_instance",
            })
            .collect();
        assert_eq!(
            kinds,
            vec![
                // gear 1
                "cylinder",
                "cylinder",
                "translate",
                "cut",
                // gear 2
                "cylinder",
                "cylinder",
                "translate",
                "cut",
                // place gear 2, then assemble (a compound of separable members, not a boolean fuse)
                "translate",
                "compound",
            ],
            "unexpected backend op order"
        );
    }

    #[test]
    fn lowering_through_stub_exports_a_file() {
        // End-to-end: lower gear_pair, then export via the stub. The file must
        // exist and be non-empty (structural, not byte-identity — per the
        // determinism caveat).
        let design = design_of(GEAR_PAIR);
        let mut b = StubBackend::new();
        let root = lower(&design, &mut b).expect("gear_pair lowers");
        let dir = std::env::temp_dir();
        let stl = dir.join("datum_gear_pair_lower.stl");
        let tris = b.write_stl(root, &stl, 0.1).expect("stub exports");
        let meta = std::fs::metadata(&stl).expect("file exists");
        assert!(meta.len() > 0, "exported file is non-empty");
        assert!(tris > 0, "triangle count is positive");
        let _ = std::fs::remove_file(&stl);
    }

    // ---- Standard-part ENVELOPE lowering ---------------------------------

    use crate::ir::{Envelope, Quantity};

    #[test]
    fn cylinder_envelope_lowers_to_one_cylinder() {
        // A hex nut's conservative across-corners cylinder envelope.
        let env = Envelope::Cylinder {
            diameter: Quantity::mm(15.011),
            height: Quantity::mm(6.8),
        };
        let mut b = StubBackend::new();
        let h = lower_envelope(&env, &mut b).expect("cylinder envelope lowers");
        assert!(matches!(
            b.node(h),
            Some(StubNode::Cylinder { diameter, height })
                if (*diameter - 15.011).abs() < 1e-9 && (*height - 6.8).abs() < 1e-9
        ));
        // Exactly one backend call: a single cylinder.
        assert_eq!(b.nodes().len(), 1);
    }

    #[test]
    fn stacked_envelope_lowers_to_fused_translated_cylinders() {
        // A cap screw envelope: shank (8 x 20) then head (13 x 8) stacked on top.
        let env = Envelope::StackedCylinders {
            segments: vec![
                (Quantity::mm(8.0), Quantity::mm(20.0)),
                (Quantity::mm(13.0), Quantity::mm(8.0)),
            ],
        };
        let mut b = StubBackend::new();
        let root = lower_envelope(&env, &mut b).expect("stacked envelope lowers");
        // The root is a fuse of the shank and the placed head.
        let Some(StubNode::Fuse { a, b: head }) = b.node(root) else {
            panic!(
                "stacked envelope root should be a fuse, got {:?}",
                b.node(root)
            );
        };
        // The first segment (shank) is at identity: a cylinder, diameter 8.
        assert!(matches!(
            b.node(*a),
            Some(StubNode::Cylinder { diameter, height }) if *diameter == 8.0 && *height == 20.0
        ));
        // The head is translated up by the shank length (20mm) along +Z.
        let Some(StubNode::Translate { inner, dx, dy, dz }) = b.node(*head) else {
            panic!("head should be translated, got {:?}", b.node(*head));
        };
        assert_eq!(
            (*dx, *dy, *dz),
            (0.0, 0.0, 20.0),
            "head sits on top of the shank"
        );
        assert!(matches!(
            b.node(*inner),
            Some(StubNode::Cylinder { diameter, height }) if *diameter == 13.0 && *height == 8.0
        ));
    }

    #[test]
    fn annular_ring_envelope_lowers_to_a_cut_of_two_cylinders() {
        // A 608 bearing envelope: OD 22, bore 8, width 7.
        let env = Envelope::AnnularRing {
            outer_diameter: Quantity::mm(22.0),
            bore: Quantity::mm(8.0),
            width: Quantity::mm(7.0),
        };
        let mut b = StubBackend::new();
        let root = lower_envelope(&env, &mut b).expect("annular ring lowers");
        let Some(StubNode::Cut { a: outer, b: inner }) = b.node(root) else {
            panic!("ring envelope root should be a cut, got {:?}", b.node(root));
        };
        assert!(matches!(
            b.node(*outer),
            Some(StubNode::Cylinder { diameter, height }) if *diameter == 22.0 && *height == 7.0
        ));
        assert!(matches!(
            b.node(*inner),
            Some(StubNode::Cylinder { diameter, height }) if *diameter == 8.0 && *height == 7.0
        ));
    }

    #[test]
    fn lower_standard_part_envelope_exports_through_the_stub() {
        // End-to-end: build a cap screw envelope and export it via the stub. The
        // file exists, is non-empty, and the triangle count is reported.
        let screw = crate::standard::cap_screw("M8x20", Span::new(0, 0)).expect("M8x20 builds");
        let mut b = StubBackend::new();
        let h = lower_standard_part(&screw, &mut b).expect("envelope lowers");
        let dir = std::env::temp_dir();
        let stl = dir.join("datum_envelope_cap_screw.stl");
        let tris = b.write_stl(h, &stl, 0.1).expect("stub exports");
        assert!(std::fs::metadata(&stl).expect("file exists").len() > 0);
        assert!(tris > 0);
        let _ = std::fs::remove_file(&stl);
    }

    #[test]
    fn pure_standard_part_design_lowers_its_envelope_through_lower() {
        // A design with NO made-part shapes but a recorded standard part exports
        // that part's ENVELOPE via the normal `lower` path (the reachability fix):
        // a standalone `cap_screw(...)` is no longer a CLI export dead-end.
        let screw = crate::standard::cap_screw("M8x20", Span::new(0, 0)).expect("M8x20 builds");
        let mut design = Design::default();
        design.add_standard_part(screw);
        assert!(design.shapes.is_empty(), "no made-part b-rep graph");

        let mut b = StubBackend::new();
        let root = lower(&design, &mut b).expect("pure purchased part lowers its envelope");
        // The cap-screw envelope is a stacked solid (shank + head) -> a fuse root.
        assert!(
            matches!(b.node(root), Some(StubNode::Fuse { .. })),
            "cap-screw envelope root should be a fuse, got {:?}",
            b.node(root)
        );
        // And it exports through the stub.
        let dir = std::env::temp_dir();
        let stl = dir.join("datum_pure_norm_part.stl");
        let tris = b
            .write_stl(root, &stl, 0.1)
            .expect("stub exports the envelope");
        assert!(std::fs::metadata(&stl).expect("file exists").len() > 0);
        assert!(tris > 0);
        let _ = std::fs::remove_file(&stl);
    }

    #[test]
    fn empty_design_with_no_shapes_and_no_parts_is_a_clean_error() {
        // The fallback only triggers when a standard part exists; a truly empty
        // design is still the localized "no geometry to build" error (E0400), not a
        // panic.
        let design = Design::default();
        let mut b = StubBackend::new();
        let err = lower(&design, &mut b).expect_err("empty design has no geometry");
        assert!(err.iter().any(|d| d.code.as_deref() == Some("E0400")));
    }

    #[test]
    fn degenerate_envelopes_are_errors_not_panics() {
        let mut b = StubBackend::new();
        // An empty stack has nothing to build.
        assert!(lower_envelope(&Envelope::StackedCylinders { segments: vec![] }, &mut b).is_err());
        // A ring whose bore is not smaller than its OD is rejected.
        assert!(lower_envelope(
            &Envelope::AnnularRing {
                outer_diameter: Quantity::mm(10.0),
                bore: Quantity::mm(10.0),
                width: Quantity::mm(5.0),
            },
            &mut b
        )
        .is_err());
        // A non-finite dimension is rejected at the boundary.
        assert!(lower_envelope(
            &Envelope::Cylinder {
                diameter: Quantity::mm(f64::INFINITY),
                height: Quantity::mm(5.0),
            },
            &mut b
        )
        .is_err());
        // A zero or negative-but-finite dimension is ALSO rejected at the boundary,
        // so the StubBackend agrees with the OCCT shim's "positive and finite"
        // contract (a degenerate solid is an Err on either backend, not a
        // "successful" degenerate stub node).
        assert!(lower_envelope(
            &Envelope::Cylinder {
                diameter: Quantity::mm(0.0),
                height: Quantity::mm(5.0),
            },
            &mut b
        )
        .is_err());
        assert!(lower_envelope(
            &Envelope::AnnularRing {
                outer_diameter: Quantity::mm(22.0),
                bore: Quantity::mm(8.0),
                width: Quantity::mm(-7.0),
            },
            &mut b
        )
        .is_err());
        assert!(lower_envelope(
            &Envelope::StackedCylinders {
                segments: vec![(Quantity::mm(8.0), Quantity::mm(0.0))],
            },
            &mut b
        )
        .is_err());
    }

    // ---- M11 drawings: projection primitives (Segment2D / quantize / canonicalize) ----

    #[test]
    fn quantize_normalizes_signed_zero_and_rounds_to_1e4() {
        // -0.0 must normalize to a plain 0.0 (so total_cmp / format never split them).
        assert_eq!(quantize(-0.0), 0.0);
        assert!(quantize(-0.0).is_sign_positive());
        // Sub-1e-4 noise above an integer rounds back to the clean value.
        assert_eq!(quantize(7.000_000_01), 7.0);
        // Just-under noise rounds up to the clean value too.
        assert_eq!(quantize(6.999_999_9), 7.0);
        // Idempotent: quantizing an already-quantized value is a no-op.
        let q = quantize(12.345_6);
        assert_eq!(quantize(q), q);
    }

    #[test]
    fn canonicalize_segments_is_deterministic_and_dedups_reversed_duplicates() {
        // An UNSORTED list with a reversed-endpoint duplicate and a true duplicate.
        let raw = vec![
            Segment2D {
                a: (10.0, 0.0),
                b: (0.0, 0.0),
                kind: EdgeKind::Visible,
            }, // reversed of next
            Segment2D {
                a: (0.0, 0.0),
                b: (10.0, 0.0),
                kind: EdgeKind::Visible,
            },
            Segment2D {
                a: (0.0, 0.0),
                b: (0.0, 5.0),
                kind: EdgeKind::Visible,
            },
            Segment2D {
                a: (0.0, 0.0),
                b: (10.0, 0.0),
                kind: EdgeKind::Visible,
            }, // exact duplicate
            Segment2D {
                a: (-0.0, 0.0),
                b: (0.0, 5.0),
                kind: EdgeKind::Visible,
            }, // -0.0 ≡ 0.0 after quantize
        ];
        let out = canonicalize_segments(raw);
        // Two distinct canonical segments survive: the horizontal and the vertical.
        assert_eq!(
            out,
            vec![
                Segment2D {
                    a: (0.0, 0.0),
                    b: (0.0, 5.0),
                    kind: EdgeKind::Visible
                },
                Segment2D {
                    a: (0.0, 0.0),
                    b: (10.0, 0.0),
                    kind: EdgeKind::Visible
                },
            ],
        );

        // Determinism: a different INPUT order yields the SAME canonical Vec.
        let reshuffled = vec![
            Segment2D {
                a: (0.0, 5.0),
                b: (0.0, 0.0),
                kind: EdgeKind::Visible,
            },
            Segment2D {
                a: (10.0, 0.0),
                b: (0.0, 0.0),
                kind: EdgeKind::Visible,
            },
            Segment2D {
                a: (0.0, 0.0),
                b: (10.0, 0.0),
                kind: EdgeKind::Visible,
            },
        ];
        assert_eq!(canonicalize_segments(reshuffled), out);
    }

    #[test]
    fn canonicalize_segments_keeps_distinct_points_beyond_the_quantum() {
        // Two points that differ by MORE than 1e-4 stay separate (the quantum does not
        // collapse genuinely distinct geometry).
        let out = canonicalize_segments(vec![
            Segment2D {
                a: (0.0, 0.0),
                b: (1.0, 0.0),
                kind: EdgeKind::Visible,
            },
            Segment2D {
                a: (0.0, 0.0),
                b: (1.000_2, 0.0),
                kind: EdgeKind::Visible,
            },
        ]);
        assert_eq!(out.len(), 2, "points differing by > 1e-4 must not collapse");
    }

    #[test]
    fn canonicalize_segments_visible_wins_over_hidden_duplicate() {
        // The SAME geometry fed as BOTH a Visible and a Hidden edge (a feature that is
        // visible in one HLR set and occluded in another) must collapse to a SINGLE
        // Visible segment — visible wins, so it never also draws dashed. Input order is
        // varied to prove the dedup is order-independent (Hidden first, then Visible).
        let out = canonicalize_segments(vec![
            Segment2D {
                a: (0.0, 0.0),
                b: (10.0, 0.0),
                kind: EdgeKind::Hidden,
            },
            Segment2D {
                a: (0.0, 0.0),
                b: (10.0, 0.0),
                kind: EdgeKind::Visible,
            },
        ]);
        assert_eq!(
            out,
            vec![Segment2D {
                a: (0.0, 0.0),
                b: (10.0, 0.0),
                kind: EdgeKind::Visible
            }],
            "equal geometry collapses to one Visible segment",
        );

        // A genuinely-hidden-only edge stays Hidden (no Visible twin to win over it).
        let only_hidden = canonicalize_segments(vec![Segment2D {
            a: (0.0, 0.0),
            b: (0.0, 5.0),
            kind: EdgeKind::Hidden,
        }]);
        assert_eq!(
            only_hidden,
            vec![Segment2D {
                a: (0.0, 0.0),
                b: (0.0, 5.0),
                kind: EdgeKind::Hidden
            }],
            "a hidden-only edge stays Hidden",
        );
    }

    #[test]
    fn stub_project_hlr_returns_the_coded_unmeasurable_error() {
        let mut b = StubBackend::new();
        let h = b.cylinder(10.0, 5.0).expect("cylinder builds");
        let err = b
            .project_hlr(h, 0.0, -1.0, 0.0, 0.0, 0.0, 1.0)
            .expect_err("the stub has no kernel to project");
        assert_eq!(err.code.as_deref(), Some("E0414"));
        assert!(err.message.contains("project_hlr"));
    }

    #[test]
    fn stub_render_shaded_returns_the_coded_unrenderable_error() {
        // The stub has no real kernel, so render_shaded is a coded Err (E0416 — the next
        // free stub-measurement code after project_hlr's E0414 / the removed E0415), never
        // a fabricated raster.
        let mut b = StubBackend::new();
        let h = b.cylinder(10.0, 5.0).expect("cylinder builds");
        let err = b
            .render_shaded(h, 1.0, 1.0, 1.0, 0.0, 0.0, 1.0, 64, 48)
            .expect_err("the stub has no kernel to render");
        assert_eq!(err.code.as_deref(), Some("E0416"));
        assert!(err.message.contains("render_shaded"));
    }

    // ---- polygon_profile / offset_profile / fillet_profile (FIX-1) ----------------

    fn sq(side: f64) -> Vec<(f64, f64)> {
        vec![(0.0, 0.0), (side, 0.0), (side, side), (0.0, side)]
    }

    #[test]
    fn polygon_points_accepts_simple_outlines_and_normalizes_to_ccw() {
        // A CCW square is returned unchanged.
        assert_eq!(polygon_points(&sq(10.0)).unwrap(), sq(10.0));
        // A CW square is reversed KEEPING point 0 first.
        let cw = vec![(0.0, 0.0), (0.0, 10.0), (10.0, 10.0), (10.0, 0.0)];
        assert_eq!(
            polygon_points(&cw).unwrap(),
            vec![(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)]
        );
        // A concave L-shape and a collinear mid-edge point are both legal.
        let l = vec![
            (0.0, 0.0),
            (20.0, 0.0),
            (20.0, 5.0),
            (5.0, 5.0),
            (5.0, 20.0),
            (0.0, 20.0),
        ];
        assert!(polygon_points(&l).is_ok());
        let mid = vec![
            (0.0, 0.0),
            (5.0, 0.0),
            (10.0, 0.0),
            (10.0, 10.0),
            (0.0, 10.0),
        ];
        assert!(polygon_points(&mid).is_ok());
        // Determinism: the same outline validates to the identical vertex list.
        assert_eq!(polygon_points(&l).unwrap(), polygon_points(&l).unwrap());
    }

    #[test]
    fn polygon_points_rejects_every_degenerate_outline_with_a_named_reason() {
        let cases: Vec<(Vec<(f64, f64)>, &str)> = vec![
            (vec![(0.0, 0.0), (1.0, 0.0)], "at least 3"),
            (
                vec![(0.0, 0.0), (1.0, 0.0), (1.0, 0.0), (0.0, 1.0)],
                "coincide",
            ),
            (
                vec![(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 0.0)],
                "repeats the first",
            ),
            (vec![(0.0, 0.0), (5.0, 0.0), (10.0, 0.0)], "zero area"),
            // A bow-tie: edges 0–1 and 2–3 cross.
            // (asymmetric: a symmetric bow-tie has zero SIGNED area).
            (
                vec![(0.0, 0.0), (10.0, 10.0), (10.0, 0.0), (0.0, 5.0)],
                "cross or touch",
            ),
            // A pinch: vertex 4 touches edge 0–1 at its midpoint.
            (
                vec![
                    (0.0, 0.0),
                    (10.0, 0.0),
                    (10.0, 10.0),
                    (6.0, 10.0),
                    (5.0, 0.0),
                    (4.0, 10.0),
                    (0.0, 10.0),
                ],
                "cross or touch",
            ),
            // A fold-back spike: 1 -> 2 -> back along the same line.
            (
                vec![
                    (0.0, 0.0),
                    (10.0, 0.0),
                    (15.0, 0.0),
                    (12.0, 0.0),
                    (10.0, 10.0),
                    (0.0, 10.0),
                ],
                "fold back",
            ),
        ];
        for (pts, why) in cases {
            let e = polygon_points(&pts).expect_err(&format!("{pts:?} must be rejected"));
            assert!(e.contains(why), "{pts:?}: expected `{why}` in `{e}`");
        }
        let too_many: Vec<(f64, f64)> = (0..=MAX_POLYGON_POINTS)
            .map(|i| {
                let t = std::f64::consts::TAU * i as f64 / (MAX_POLYGON_POINTS + 1) as f64;
                (t.cos(), t.sin())
            })
            .collect();
        assert!(polygon_points(&too_many).unwrap_err().contains("maximum"));
    }

    fn profile_design(points: &[(f64, f64)]) -> (Design, ProfileId) {
        let mut d = Design::default();
        let pts = points
            .iter()
            .map(|&(x, y)| (Quantity::mm(x), Quantity::mm(y)))
            .collect();
        let id = d.add_profile(Profile::Polygon { points: pts });
        (d, id)
    }

    #[test]
    fn fillet_corners_computes_the_exact_fit_on_corner_addressable_bases() {
        use crate::ir::FilletRadii;
        let sp = Span::new(0, 0);
        // A 10mm square: a 90° corner needs a setback t = r. r = 5 fits exactly
        // (5 + 5 = 10, the stadium/circle limit); r = 5.01 does not.
        let (d, sqid) = profile_design(&sq(10.0));
        let c = fillet_corners(&d, sqid, &FilletRadii::Uniform(Quantity::mm(2.0)), sp)
            .unwrap()
            .expect("a polygon base is corner-addressable");
        assert_eq!(c.len(), 4);
        assert!(fillet_corners(&d, sqid, &FilletRadii::Uniform(Quantity::mm(5.0)), sp).is_ok());
        let e =
            fillet_corners(&d, sqid, &FilletRadii::Uniform(Quantity::mm(5.01)), sp).unwrap_err();
        assert_eq!(e.code.as_deref(), Some("E0488"));
        assert!(e.message.contains("does not fit"), "{}", e.message);
        // Per-corner: only corner 2 rounded; 0mm keeps the others sharp.
        let per = FilletRadii::PerCorner(vec![
            Quantity::mm(0.0),
            Quantity::mm(0.0),
            Quantity::mm(3.0),
            Quantity::mm(0.0),
        ]);
        let c = fillet_corners(&d, sqid, &per, sp).unwrap().unwrap();
        assert_eq!(c, vec![(10.0, 10.0, 3.0)]);
        // A 60° triangle corner needs t = r / tan(30°) = r·√3.
        let tri = vec![(0.0, 0.0), (10.0, 0.0), (5.0, 10.0 * 3f64.sqrt() / 2.0)];
        let (dt, tid) = profile_design(&tri);
        let lim = 5.0 / 3f64.sqrt(); // 2·t = 10 at the limit
        assert!(fillet_corners(
            &dt,
            tid,
            &FilletRadii::Uniform(Quantity::mm(lim * 0.999)),
            sp
        )
        .is_ok());
        assert!(fillet_corners(
            &dt,
            tid,
            &FilletRadii::Uniform(Quantity::mm(lim * 1.01)),
            sp
        )
        .is_err());
    }

    #[test]
    fn fillet_corners_rejects_every_bad_radius_spec_as_e0488() {
        use crate::ir::FilletRadii;
        let sp = Span::new(0, 0);
        let (mut d, sqid) = profile_design(&sq(10.0));
        let circle = d.add_profile(Profile::Circle {
            d: Quantity::mm(10.0),
        });
        let off = d.add_profile(Profile::Offset {
            base: sqid,
            distance: Quantity::mm(1.0),
        });
        let mm = |v: f64| Quantity::mm(v);
        let cases: Vec<(ProfileId, FilletRadii, &str)> = vec![
            (sqid, FilletRadii::Uniform(mm(0.0)), "positive"),
            (sqid, FilletRadii::Uniform(mm(-1.0)), "positive"),
            (
                sqid,
                FilletRadii::PerCorner(vec![mm(1.0), mm(-1.0), mm(0.0), mm(0.0)]),
                "negative",
            ),
            (
                sqid,
                FilletRadii::PerCorner(vec![mm(0.0); 4]),
                "nothing to round",
            ),
            (sqid, FilletRadii::PerCorner(vec![mm(1.0); 3]), "3 radii"),
            (circle, FilletRadii::Uniform(mm(1.0)), "already round"),
            (
                off,
                FilletRadii::PerCorner(vec![mm(1.0); 4]),
                "corner-addressable",
            ),
        ];
        for (base, radii, why) in cases {
            let e = fillet_corners(&d, base, &radii, sp).expect_err(why);
            assert_eq!(e.code.as_deref(), Some("E0488"), "{why}: {}", e.message);
            assert!(
                e.message.contains(why),
                "expected `{why}` in `{}`",
                e.message
            );
        }
        // An offset base with ONE radius is kernel-decided (Ok(None)).
        assert_eq!(
            fillet_corners(&d, off, &FilletRadii::Uniform(mm(1.0)), sp).unwrap(),
            None
        );
        // A collinear mid-edge vertex: skipped by a uniform radius, rejected per-corner.
        let (dm, mid) = profile_design(&[
            (0.0, 0.0),
            (5.0, 0.0),
            (10.0, 0.0),
            (10.0, 10.0),
            (0.0, 10.0),
        ]);
        let c = fillet_corners(&dm, mid, &FilletRadii::Uniform(mm(1.0)), sp)
            .unwrap()
            .unwrap();
        assert_eq!(c.len(), 4, "the straight-through vertex is not a corner");
        let e = fillet_corners(
            &dm,
            mid,
            &FilletRadii::PerCorner(vec![mm(0.0), mm(1.0), mm(0.0), mm(0.0), mm(0.0)]),
            sp,
        )
        .unwrap_err();
        assert!(e.message.contains("collinear"), "{}", e.message);
    }

    #[test]
    fn fillet_corners_sees_an_offset_of_a_round_base_as_already_round() {
        // REGRESSION: `fillet_profile(offset_profile(circle_profile(d), -1mm), 0.5mm)` was
        // a vague kernel E0488 ("no sharp corner to round") once the circle became exact;
        // the chain walk names it like a fillet of the circle itself.
        use crate::ir::FilletRadii;
        let sp = Span::new(0, 0);
        let mm = |v: f64| Quantity::mm(v);
        let mut d = Design::default();
        let circle = d.add_profile(Profile::Circle { d: mm(10.0) });
        let inner = d.add_profile(Profile::Offset {
            base: circle,
            distance: mm(-1.0),
        });
        let twice = d.add_profile(Profile::Offset {
            base: inner,
            distance: mm(3.0),
        });
        let rr = d.add_profile(Profile::RoundedRect {
            w: mm(40.0),
            h: mm(20.0),
            r: mm(3.0),
        });
        let rr_in = d.add_profile(Profile::Offset {
            base: rr,
            distance: mm(-2.0),
        });
        let rr_out = d.add_profile(Profile::Offset {
            base: rr,
            distance: mm(1.0),
        });
        // An inward offset past the corner radius leaves SHARP corners — the kernel
        // finds them (Ok(None)); an outward offset afterwards rounds them again.
        let rr_sharp = d.add_profile(Profile::Offset {
            base: rr,
            distance: mm(-4.0),
        });
        let rr_regrown = d.add_profile(Profile::Offset {
            base: rr_sharp,
            distance: mm(0.5),
        });
        let rr_flat = d.add_profile(Profile::Offset {
            base: rr,
            distance: mm(-3.0),
        });
        let uniform = FilletRadii::Uniform(mm(0.5));
        for (base, what) in [
            (inner, "circle"),
            (twice, "circle"),
            (rr_in, "rounded_rect_profile"),
            (rr_out, "rounded_rect_profile"),
            (rr_regrown, "rounded_rect_profile"),
        ] {
            let e = fillet_corners(&d, base, &uniform, sp).expect_err(what);
            assert_eq!(e.code.as_deref(), Some("E0488"), "{}", e.message);
            assert!(
                e.message.contains("already round") && e.message.contains(what),
                "{}",
                e.message
            );
            // Per-corner radii on such a base: still "already round" (the better repair).
            let per = FilletRadii::PerCorner(vec![mm(0.5); 4]);
            let e = fillet_corners(&d, base, &per, sp).expect_err(what);
            assert!(e.message.contains("already round"), "{}", e.message);
        }
        for base in [rr_sharp, rr_flat] {
            assert_eq!(fillet_corners(&d, base, &uniform, sp).unwrap(), None);
        }
        // An inward offset that COLLAPSES the profile is no "already round": the kernel's
        // E0487 for that offset surfaces at lowering (a circle of radius 5 offset −6, a
        // 40×20 rounded rect offset −10; a later outward offset does not resurrect it).
        let gone = d.add_profile(Profile::Offset {
            base: circle,
            distance: mm(-6.0),
        });
        let gone_regrown = d.add_profile(Profile::Offset {
            base: gone,
            distance: mm(8.0),
        });
        let at_zero = d.add_profile(Profile::Offset {
            base: circle,
            distance: mm(-5.0),
        });
        let rr_gone = d.add_profile(Profile::Offset {
            base: rr,
            distance: mm(-10.0),
        });
        let rr_gone_regrown = d.add_profile(Profile::Offset {
            base: rr_gone,
            distance: mm(12.0),
        });
        for base in [gone, gone_regrown, at_zero, rr_gone, rr_gone_regrown] {
            assert_eq!(fillet_corners(&d, base, &uniform, sp).unwrap(), None);
        }
        // A fillet anywhere in the chain leaves the decision to the kernel.
        let sq = d.add_profile(Profile::Rect {
            w: mm(10.0),
            h: mm(10.0),
        });
        let f = d.add_profile(Profile::Fillet {
            base: sq,
            radii: FilletRadii::Uniform(mm(1.0)),
        });
        let fo = d.add_profile(Profile::Offset {
            base: f,
            distance: mm(-0.5),
        });
        assert_eq!(fillet_corners(&d, fo, &uniform, sp).unwrap(), None);
    }

    #[test]
    fn lowering_a_profile_chain_applies_the_ops_innermost_first() {
        // extrude(fillet_profile(offset_profile(polygon), 2mm), 1mm): the primitive face,
        // then the offset, then the (kernel-decided, uniform) fillet, then the prism.
        let src = r#"
            fn main() { process fdm; emit b(); }
            fn b() -> Solid {
                let outline = polygon_profile([(0.0mm, 0.0mm), (20.0mm, 0.0mm), (10.0mm, 15.0mm)]);
                let grown = offset_profile(outline, 2.0mm);
                return extrude(fillet_profile(grown, 1.0mm), 5.0mm, datum_z());
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let root = lower(&design, &mut b).expect("profile chain lowers");
        assert_eq!(
            b.nodes().to_vec(),
            vec![
                StubNode::Profile { points: 3 },
                StubNode::OffsetProfile {
                    inner: Handle(0),
                    distance: 2.0
                },
                StubNode::FilletProfile {
                    inner: Handle(1),
                    radius: 1.0,
                    corners: 0
                },
                StubNode::Extrude {
                    profile: Handle(2),
                    height: 5.0
                },
            ]
        );
        assert_eq!(root, Handle(3));

        // A fillet DIRECTLY on a polygon passes the explicit corner list; a zero
        // offset is the identity (no backend node).
        let src = r#"
            fn main() { process fdm; emit b(); }
            fn b() -> Solid {
                let p = fillet_profile(rect_profile(20.0mm, 10.0mm), [1.0mm, 0.0mm, 2.0mm, 0.0mm]);
                return extrude(offset_profile(p, 0.0mm), 5.0mm, datum_z());
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        lower(&design, &mut b).expect("per-corner fillet lowers");
        assert_eq!(
            b.nodes().to_vec(),
            vec![
                StubNode::Profile { points: 4 },
                StubNode::FilletProfile {
                    inner: Handle(0),
                    radius: 0.0,
                    corners: 2
                },
                StubNode::Extrude {
                    profile: Handle(1),
                    height: 5.0
                },
            ]
        );
    }

    #[test]
    fn lowering_a_primitive_profile_is_unchanged_by_the_op_chain_walker() {
        // REGRESSION: a plain primitive section is still exactly ONE profile node (a
        // circle its exact outline, the stub's record the outline's polygon).
        let circle = outline_polygon(&circle_outline((0.0, 0.0), 5.0)).unwrap();
        for (expr, points) in [
            ("rect_profile(20.0mm, 10.0mm)", 4usize),
            ("regular_profile(6, 12.0mm)", 6),
            ("circle_profile(10.0mm)", circle.len()),
        ] {
            let src = format!(
                "fn main() {{ process fdm; emit b(); }}\n\
                 fn b() -> Solid {{ return extrude({expr}, 4.0mm, datum_z()); }}"
            );
            let design = design_of(&src);
            let mut b = StubBackend::new();
            lower(&design, &mut b).expect("primitive extrude lowers");
            assert_eq!(
                b.nodes().to_vec(),
                vec![
                    StubNode::Profile { points },
                    StubNode::Extrude {
                        profile: Handle(0),
                        height: 4.0
                    },
                ],
                "{expr}"
            );
        }
    }

    // ---- mirror / intersect ----------------------------------------------------

    #[test]
    fn lowering_mirror_and_intersect_emits_one_node_each() {
        let src = r#"
            fn main() { process fdm; emit b(); }
            fn b() -> Solid {
                let left = move(box(10.0mm, 4.0mm, 2.0mm), 5.0mm, 0.0mm, 0.0mm);
                let right = mirror(left, 1.0, 0.0, 0.0);
                return intersect(right, box(20.0mm, 20.0mm, 20.0mm));
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let root = lower(&design, &mut b).expect("mirror + intersect lower");
        let Some(StubNode::Intersect { a, .. }) = b.node(root) else {
            panic!("root must be an intersect, got {:?}", b.node(root));
        };
        assert!(matches!(
            b.node(*a),
            Some(StubNode::Mirror { nx, ny, nz, .. }) if *nx == 1.0 && *ny == 0.0 && *nz == 0.0
        ));
    }

    #[test]
    fn a_zero_mirror_normal_is_e0489() {
        let src = r#"
            fn main() { process fdm; emit b(); }
            fn b() -> Solid { return mirror(box(1.0mm, 1.0mm, 1.0mm), 0.0, 0.0, 0.0); }
        "#;
        let design = design_of(src);
        let err = lower(&design, &mut StubBackend::new()).expect_err("zero normal");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0489")),
            "{err:?}"
        );
    }

    // ---- cut_opt ---------------------------------------------------------------

    /// A stub that MEASURES what it is told to: the volume of the base (and the tool) and of
    /// the cut, what they may be off by, and the tool's overlap with each. `Err` is a kernel
    /// that cannot measure it.
    struct ScriptedCut {
        inner: StubBackend,
        base: f64,
        result: Result<f64, &'static str>,
        off: f64,
        overlap: Result<f64, &'static str>,
        kept: Result<f64, &'static str>,
        /// How many overlaps were measured: a boolean each.
        overlaps: usize,
    }
    impl ScriptedCut {
        /// A cut that took nothing off a base of 1000 mm³ which the tool overlaps by `overlap`.
        fn noop(overlap: f64) -> Self {
            Self::new(1000.0, Ok(1000.0), Ok(overlap), Ok(overlap))
        }
        fn new(
            base: f64,
            result: Result<f64, &'static str>,
            overlap: Result<f64, &'static str>,
            kept: Result<f64, &'static str>,
        ) -> Self {
            ScriptedCut {
                inner: StubBackend::new(),
                base,
                result,
                off: 0.0,
                overlap,
                kept,
                overlaps: 0,
            }
        }
        fn is_cut(&self, h: Handle) -> bool {
            matches!(self.inner.node(h), Some(StubNode::Cut { .. }))
        }
    }
    impl GeometryBackend for ScriptedCut {
        fn cylinder(&mut self, d: f64, h: f64) -> GeometryResult<Handle> {
            self.inner.cylinder(d, h)
        }
        fn cone(&mut self, a: f64, b: f64, h: f64) -> GeometryResult<Handle> {
            self.inner.cone(a, b, h)
        }
        fn box3(&mut self, x: f64, y: f64, z: f64) -> GeometryResult<Handle> {
            self.inner.box3(x, y, z)
        }
        fn cut(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
            self.inner.cut(a, b)
        }
        fn fuse(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
            self.inner.fuse(a, b)
        }
        fn translate(&mut self, h: Handle, x: f64, y: f64, z: f64) -> GeometryResult<Handle> {
            self.inner.translate(h, x, y, z)
        }
        fn compound(&mut self, p: &[Handle]) -> GeometryResult<Handle> {
            self.inner.compound(p)
        }
        fn distance(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
            self.inner.distance(a, b)
        }
        fn common_volume(&mut self, a: Handle, _b: Handle) -> GeometryResult<f64> {
            self.overlaps += 1;
            if self.is_cut(a) {
                self.kept
            } else {
                self.overlap
            }
            .map_err(GeometryError::new)
        }
        fn volume(&mut self, h: Handle) -> GeometryResult<f64> {
            if self.is_cut(h) {
                self.result
            } else {
                Ok(self.base)
            }
            .map_err(GeometryError::new)
        }
        fn volume_error(&mut self, _h: Handle) -> GeometryResult<f64> {
            Ok(self.off)
        }
        fn bounding_extent(&mut self, h: Handle, x: f64, y: f64, z: f64) -> GeometryResult<f64> {
            self.inner.bounding_extent(h, x, y, z)
        }
        fn write_step(&mut self, h: Handle, p: &std::path::Path) -> GeometryResult<()> {
            self.inner.write_step(h, p)
        }
        fn write_stl(&mut self, h: Handle, p: &std::path::Path, d: f64) -> GeometryResult<usize> {
            self.inner.write_stl(h, p, d)
        }
    }

    // Value: protects=the one decision of every cut: a clear difference of the volumes costs no
    // boolean, a doubtful one is settled by what the tool overlaps, and a difference the
    // volumes are too coarse to know is not read, the tool's overlap with the RESULT is;
    // fails_when=a small hole in a large base is taken for nothing, round-off for a hole, a
    // cut that cannot be judged passes, or an ordinary cut pays for a measurement;
    // why_new=`cut` compared the difference with a millionth of the base and refused a Ø10 mm
    // hole in a 1 m block; seam=ScriptedCut; no_claim=what OCCT measures (datum-occt's tests)
    #[test]
    fn a_cut_is_judged_by_the_overlap_when_the_volumes_cannot_say() {
        use CutEffect::*;
        let unknown = |why: &str| Unknown(why.to_string());
        // Volume of the base and the result, the tool's overlap with the base and the result.
        let of = ScriptedCut::new;
        let off = |off: f64, b: ScriptedCut| ScriptedCut { off, ..b };
        for (name, mut b, want, overlaps) in [
            ("clear", of(1e3, Ok(900.0), Err("x"), Err("x")), Removed, 0),
            (
                "swallowed",
                of(1e3, Ok(0.0), Err("x"), Err("x")),
                Everything,
                0,
            ),
            ("missed", of(1e3, Ok(1e3), Ok(0.0), Err("x")), Missed, 1),
            ("ignored", of(1e3, Ok(1e3), Ok(8.0), Err("x")), Ignored, 1),
            ("grown", of(1e3, Ok(1010.0), Ok(8.0), Err("x")), Ignored, 1),
            (
                "1 m",
                of(1e9, Ok(1e9 - 785.0), Ok(785.0), Err("x")),
                Removed,
                1,
            ),
            (
                "1 m, ignored",
                of(1e9, Ok(1e9), Ok(785.0), Err("x")),
                Ignored,
                1,
            ),
            // 1 km: 785 mm³ are lost in the volumes' round-off, whichever way that falls.
            (
                "1 km",
                of(1e18, Ok(1e18 + 1e5), Ok(785.0), Ok(0.0)),
                Removed,
                2,
            ),
            (
                "1 km, ignored",
                of(1e18, Ok(1e18 - 1e5), Ok(785.0), Ok(785.0)),
                Ignored,
                2,
            ),
            // The integration may be off by more than the round-off, or by nobody knows what.
            (
                "coarse",
                off(9.0, of(1e6, Ok(1e6 - 0.5), Ok(0.5), Ok(0.5))),
                Ignored,
                2,
            ),
            (
                "no error",
                off(f64::INFINITY, of(1e6, Ok(1e6), Ok(0.5), Ok(0.0))),
                Removed,
                2,
            ),
            (
                "no volume",
                of(1e3, Err("broken"), Ok(8.0), Ok(0.0)),
                unknown("the volume of the result could not be measured (broken)"),
                0,
            ),
            (
                "no overlap",
                of(1e3, Ok(1e3), Err("broken"), Ok(0.0)),
                unknown("the overlap of the tool and the base could not be measured (broken)"),
                1,
            ),
            (
                "no overlap with the result",
                of(1e18, Ok(1e18), Ok(785.0), Err("broken")),
                unknown("the overlap of the tool and the result could not be measured (broken)"),
                2,
            ),
        ] {
            let solid = b.box3(1.0, 1.0, 1.0).expect("base");
            let tool = b.box3(1.0, 1.0, 1.0).expect("tool");
            let cut = b.cut(solid, tool).expect("cut");
            assert_eq!(cut_effect(&mut b, solid, tool, cut), want, "{name}");
            assert_eq!(b.overlaps, overlaps, "{name}");
        }
        // Without a kernel there is nothing to judge.
        let mut b = StubBackend::new();
        let solid = b.box3(1.0, 1.0, 1.0).expect("base");
        let cut = b.cut(solid, solid).expect("cut");
        assert_eq!(cut_effect(&mut b, solid, solid, cut), Removed);
    }

    // Value: protects=a `cut` that removed nothing, or that cannot be judged, is the hard E0468,
    // and its message names the cause; `cut_opt` differs in the miss alone; fails_when=a miss is
    // blamed on a compound operand, a failed measurement passes, or one of the two builders
    // decides by itself; why_new=`cut` had one message for every cause; seam=ScriptedCut;
    // no_claim=-
    #[test]
    fn a_cut_that_removed_nothing_is_e0468_with_its_cause() {
        let judge = |src: &str, mut b: ScriptedCut| lower(&design_of(src), &mut b);
        let cut_src = CUT_OPT_SRC.replace("cut_opt(", "cut(");
        for (src, name) in [(cut_src.as_str(), "cut"), (CUT_OPT_SRC, "cut_opt")] {
            for (backend, cause) in [
                (ScriptedCut::noop(0.0), "the tool does not reach the base"),
                (
                    ScriptedCut::noop(8.0),
                    "although the tool overlaps the base",
                ),
                (
                    ScriptedCut::new(1e3, Ok(1e3), Err("kernel broke"), Ok(0.0)),
                    "cannot be told: the overlap of the tool and the base could not be measured \
                     (kernel broke)",
                ),
            ] {
                let result = judge(src, backend);
                if name == "cut_opt" && cause.contains("does not reach") {
                    result.expect("a miss is cut_opt's to allow");
                    continue;
                }
                let errors = result.expect_err(cause);
                assert_eq!(errors.len(), 1, "{errors:?}");
                assert_eq!(errors[0].code.as_deref(), Some("E0468"), "{errors:?}");
                let message = &errors[0].message;
                assert!(
                    message.starts_with(&format!("{name} removed no ")),
                    "{message}"
                );
                assert!(message.contains(cause), "{message}");
            }
        }
    }

    const CUT_OPT_SRC: &str = r#"
        fn main() { process fdm; emit b(); }
        fn b() -> Solid {
            return cut_opt(box(10.0mm, 10.0mm, 10.0mm), box(1.0mm, 1.0mm, 1.0mm));
        }
    "#;

    #[test]
    fn cut_opt_that_misses_returns_the_base_handle_and_warns_w0491() {
        let design = design_of(CUT_OPT_SRC);
        let root = ShapeId(design.shapes.len() - 1);
        let mut b = ScriptedCut::noop(0.0);
        let lowered = lower_shape_to_with_warnings(&design, &mut b, root).expect("a miss is fine");
        // The BASE (the first box, handle 0) is the result — not the no-op cut node.
        assert_eq!(lowered.handle, Handle(0));
        assert_eq!(lowered.warnings.len(), 1);
        assert_eq!(lowered.warnings[0].code.as_deref(), Some("W0491"));
        assert_eq!(lowered.warnings[0].severity, crate::diag::Severity::Warning);
        // The plain entry point still succeeds (warnings are additive, not errors).
        let mut b = ScriptedCut::noop(0.0);
        assert!(lower(&design, &mut b).is_ok());
    }

    #[test]
    fn cut_opt_that_overlaps_yet_removes_nothing_stays_a_hard_e0468() {
        // The tool reaches the base (overlap 8 mm³) but the "cut" removed nothing: the
        // kernel no-op'd (a compound operand) — silently wrong geometry, not an
        // optional miss, so it must stay the loud E0468.
        let design = design_of(CUT_OPT_SRC);
        let mut b = ScriptedCut::noop(8.0);
        let err = lower(&design, &mut b).expect_err("a kernel no-op is an error");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0468")),
            "{err:?}"
        );
    }

    #[test]
    fn cut_opt_on_the_stub_is_a_plain_cut_node() {
        let design = design_of(CUT_OPT_SRC);
        let mut b = StubBackend::new();
        let root = lower(&design, &mut b).expect("cut_opt lowers on the stub");
        assert!(matches!(b.node(root), Some(StubNode::Cut { .. })));
    }

    // Value: protects=the measurement-batch contract every backend shares (the serial default
    // the OCCT batch must equal): one answer per job in job order, each exactly
    // `measure_job_serial`'s (errors included), and a chain cut after the first answer its stop
    // holds for; fails_when=`measure_jobs` reorders or drops answers, or the default
    // `measure_chains` runs past its stop or stops early; why_new=the batch API is new;
    // seam=none; no_claim=concurrency (the OCCT backend's own test).
    #[test]
    fn measurement_batches_answer_in_order_and_stop_where_told() {
        let mut b = StubBackend::new();
        let cube = b.box3(1.0, 2.0, 3.0).expect("box");
        let gone = Handle(9_999);
        let jobs = [
            MeasureJob::Volume(cube),
            MeasureJob::CommonVolume(cube, gone),
            MeasureJob::CylindricalSpans {
                member: cube,
                nominal_radius: 1.0,
                bore: true,
            },
            MeasureJob::PlanarBearing {
                coil: cube,
                seat: gone,
                center: [0.0; 3],
                coil_outward: [0.0, 0.0, 1.0],
                seat_inward: [0.0, 0.0, 1.0],
                tolerance: 0.025,
            },
            MeasureJob::Volume(gone),
        ];
        let batch = measure_jobs(&mut b, &jobs);
        let serial: Vec<_> = jobs.iter().map(|j| measure_job_serial(&mut b, j)).collect();
        assert_eq!(format!("{batch:?}"), format!("{serial:?}"));
        assert!(measure_jobs(&mut b, &[]).is_empty());

        let chain = vec![
            MeasureJob::Volume(cube),
            MeasureJob::Volume(gone),
            MeasureJob::Volume(cube),
        ];
        let stops_on_gone = |a: &MeasureAnswer| match a {
            MeasureAnswer::Value(Err(e)) => !e.message.contains("unmeasurable"),
            _ => false,
        };
        let answers = b.measure_chains(&[chain.clone(), chain[..1].to_vec()], &stops_on_gone);
        assert_eq!(answers.iter().map(Vec::len).collect::<Vec<_>>(), [2, 1]);
        let answers = b.measure_chains(&[chain], &|_| true);
        assert_eq!(answers.iter().map(Vec::len).collect::<Vec<_>>(), [1]);
    }
}
