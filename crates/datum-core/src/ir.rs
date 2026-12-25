//! The normalized intermediate representation: the design graph.
//!
//! The fuel-limited evaluator ([`crate::eval`]) lowers a fully-evaluated design
//! into this IR — a deterministic graph of parts, features, provided
//! interfaces, recorded connections, and deferred obligations. The static-check
//! phase ([`crate::check`]) then runs over the IR (and the evaluated values) to
//! perform signature unification, fit-class arithmetic, and obligation
//! reporting.
//!
//! Determinism requirement: NO `HashMap` anywhere in the IR or in any output
//! path. We use `Vec` (insertion-ordered) and `BTreeMap` (key-ordered)
//! exclusively, so serialization and diagnostics are reproducible.
//!
//! These types are FROZEN; the evaluator constructs them, the checker reads
//! them.

pub use crate::shapes::{Shapes, ShapesId};
use crate::span::Span;
use crate::units::Dimension;
// Re-export Quantity through the IR so downstream modules (e.g. geom_stub) can
// name it as `ir::Quantity` — values in the design graph are Quantities.
pub use crate::units::Quantity;
use std::collections::BTreeMap;

/// A stable index into the IR's node arenas. Newtyped so different node kinds
/// can't be confused. Indices are assigned in deterministic evaluation order.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct ShapeId(pub usize);

/// One node of the construction tree, produced by a geometry builder (`cylinder`,
/// `bore_hole`, `union`): what to build from which inputs, plus the symbolic
/// construction-history names it exposes (`.inner`, `.axis`). It holds no geometry; the
/// lowering ([`crate::geom`]) builds that from the tree, and [`crate::geom::face_origins`]
/// leads from a face of the built shape back to the node that made it.
#[derive(Clone, Debug, PartialEq)]
pub struct Shape {
    pub id: ShapeId,
    /// Which builder produced this shape (for diagnostics / lowering later).
    pub kind: ShapeKind,
    /// The source span of the builder call that produced this shape: the same for every
    /// shape a helper or a loop builds there ([`Design::build_chain`] tells them apart).
    pub span: Span,
    /// Construction-history child shapes this shape was built from (e.g. a
    /// `bore_hole` references the blank it was drilled into).
    pub inputs: Vec<ShapeId>,
}

impl Shape {
    /// The shapes that this one is, as they are: those of a `union` next to each other, the one that a `move`,
    /// `rotate`, `mirror` or pattern puts somewhere else or copies. None where it is a body of its own.
    pub fn grouped(&self) -> &[ShapeId] {
        match self.kind {
            ShapeKind::Union => &self.inputs,
            ShapeKind::Translate { .. }
            | ShapeKind::Rotate { .. }
            | ShapeKind::Mirror { .. }
            | ShapeKind::LinearPattern { .. }
            | ShapeKind::CircularPattern { .. } => self.inputs.get(..1).unwrap_or_default(),
            _ => &[],
        }
    }
}

/// A stable index into [`Design::profiles`] — the profile arena (Pillar 2).
/// Newtyped (like [`ShapeId`]) so a profile handle can't be confused with a
/// shape handle. Indices are assigned in deterministic evaluation order.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct ProfileId(pub usize);

/// A 2D section produced by a profile-builder builtin (`rect_profile`,
/// `circle_profile`, `regular_profile`, `rounded_rect_profile`, `polygon_profile`)
/// or a profile OPERATION over another profile (`offset_profile`, `fillet_profile`).
/// It is INHERENTLY CLOSED and lives in its own local `Z = 0` section plane — "closed"
/// is guaranteed by construction (the author can never get it wrong), the same trick
/// `revolve`'s hard-coded rectangular section already uses.
///
/// The authored coordinates of polygon, spline and line/arc profiles
/// are SECTION-LOCAL outline points (a 2D sketch drawn in the profile's own plane,
/// placed later by `extrude`/`sweep`/`loft` along a datum), never a part's position
/// in space, so the absolute-coordinate ban on PART PLACEMENT (LANGUAGE §0) holds.
///
/// Determinism: the primitive builders discretize to a concrete closed polygon in
/// [`crate::geom`] (owned by `datum-core`), NOT the backend, so the same source yields
/// the same polygon across OCCT versions. `Offset`/`Fillet` are applied by the kernel
/// as EXACT lines + arcs (no discretization, the same stance as the 3D `fillet`/`cut`);
/// every VALIDATION that decides whether a profile is legal (polygon validity, a
/// fillet radius that fits its corners) is a pure `datum-core` function, so the error
/// surface is kernel-independent.
#[derive(Clone, Debug, PartialEq)]
pub enum Profile {
    /// `rect_profile(w, h)` — a `w` x `h` rectangle centred on the local origin.
    Rect { w: Quantity, h: Quantity },
    /// `circle_profile(d)` — a circle of DIAMETER `d`, centred on the origin.
    Circle { d: Quantity },
    /// Exact ellipse centred at the origin, full diameters along local X and Y.
    Ellipse { w: Quantity, h: Quantity },
    /// Closed interpolating spline through section-local landmarks in boundary order.
    Spline { points: Vec<(Quantity, Quantity)> },
    /// `regular_profile(n, across_flats)` — a regular `n`-gon (`n >= 3`) sized by
    /// its across-flats distance (the inscribed-circle DIAMETER), centred on the
    /// origin. A hex bar / nut profile.
    Regular { n: Quantity, across_flats: Quantity },
    /// `rounded_rect_profile(w, h, r)` — a `w` x `h` rectangle with corner radius
    /// `r`, centred on the origin (a slot / rounded plate section).
    RoundedRect {
        w: Quantity,
        h: Quantity,
        r: Quantity,
    },
    /// `polygon_profile([(x, y), …])` — an arbitrary simple polygon through the
    /// authored section-local `(x, y)` points, in AUTHORED order (either winding; the
    /// lowerer normalizes to CCW). Validated (≥ 3 and ≤ `MAX_POLYGON_POINTS` points, no
    /// zero-length edge, non-zero area, no self-intersection) by
    /// [`crate::geom::polygon_points`] at evaluation AND at lowering (E0486).
    Polygon { points: Vec<(Quantity, Quantity)> },
    /// `offset_profile(base, distance)` — `base` grown OUTWARD by `distance` (inward
    /// when negative) with ROUND joins at convex corners (`GeomAbs_Arc`). An inward
    /// offset that collapses or splits the outline is E0487 at lowering.
    Offset { base: ProfileId, distance: Quantity },
    /// `fillet_profile(base, radius | [radius, …])` — `base`'s sharp corners rounded
    /// with exact tangent arcs. A radius that does not fit is E0488.
    Fillet { base: ProfileId, radii: FilletRadii },
    /// `outline_profile`, `sector_profile` and the joint builders share one closed loop
    /// of straight segments and exact circular arcs. The first vertex is omitted at
    /// the end and the lowerer normalizes the winding. The kernel builds each arc
    /// as a circle edge, so a revolved or extruded arc can produce a toroidal,
    /// spherical or cylindrical face.
    Outline { vertices: Vec<OutlineVertex> },
    /// `text_profile(…)`: the letters of a text, several filled areas with holes. Only `extrude`
    /// takes it; every other consumer needs one closed outline.
    Text(Box<crate::text::TextProfile>),
}

/// One vertex of a [`Profile::Outline`] and the edge that LEAVES it (to the next vertex,
/// the last one's to the first).
#[derive(Clone, Debug, PartialEq)]
pub struct OutlineVertex {
    /// The vertex `(x, y)` (section-local mm).
    pub at: (Quantity, Quantity),
    /// The edge to the next vertex: `None` a straight segment, `Some(p)` the circular arc
    /// from this vertex through `p` to the next one.
    pub arc_through: Option<(Quantity, Quantity)>,
}

/// The radius spec of a [`Profile::Fillet`].
#[derive(Clone, Debug, PartialEq)]
pub enum FilletRadii {
    /// One radius for EVERY sharp corner (collinear vertices are skipped).
    Uniform(Quantity),
    /// One radius PER CORNER of a corner-addressable base (`polygon_profile` in
    /// authored point order, `rect_profile` CCW from the lower-left corner,
    /// `regular_profile` CCW from the `+Y` vertex); `0mm` keeps that corner sharp.
    PerCorner(Vec<Quantity>),
}

/// A stable index into [`Design::paths`] — the path arena (Pillar 2 Phase 3).
/// Newtyped (like [`ProfileId`]) so a path handle can't be confused with a profile
/// or shape handle. Indices are assigned in deterministic evaluation order.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct PathId(pub usize);

/// A sweep PATH produced by a path-builder builtin (`arc_path`, `helix_path`,
/// `segment_path`, `point_path`, `closed_point_path`) (Pillar 2 Phase 3, W3). Like
/// [`Profile`], it is OPAQUE and produced only by builtins. `arc_path`/`helix_path`/
/// `segment_path` carry only dimensioned builder parameters; a point path carries FEATURE-LOCAL spine points (a
/// curve drawn in the part's own modeling frame, like a `polygon_profile`'s outline or
/// a `cut` tool's `move`) — never a part's position in an assembly, so the
/// absolute-coordinate ban on PART PLACEMENT (LANGUAGE §0) holds. A
/// `sweep(profile, path)` drags a 2D [`Profile`] section along the path.
///
/// The DETERMINISM-CRITICAL discretization (turning an arc/helix into a concrete wire
/// of `(x, y, z)` points for the kernel) lives in [`crate::geom`] (owned by
/// `datum-core`), NOT the backend, so the same source yields the same path across
/// OCCT versions; a point path hands the kernel exactly its authored points.
#[derive(Clone, Debug, PartialEq)]
pub enum Path {
    /// `arc_path(radius, angle)` — a circular arc of the given `radius` swept
    /// through `angle`, lying in a plane that starts tangent to `+Z` at the origin
    /// (so the section rises and curves over — an elbow / bend). A degenerate
    /// `radius <= 0`, or an `angle` outside `(0, 2π]`, is E0440 at lowering.
    Arc { radius: Quantity, angle: Quantity },
    /// `helix_path(radius, pitch, turns)` — a helix of the given `radius`, axial
    /// rise `pitch` per turn, for `turns` revolutions (a spring / thread). A
    /// non-positive `radius`/`pitch`/`turns` is E0440 at lowering.
    Helix {
        radius: Quantity,
        pitch: Quantity,
        turns: Quantity,
    },
    /// `point_path(points, up)` / `closed_point_path(points, up)` (W3) — a smooth
    /// spine INTERPOLATING the authored `(x, y, z)` points (open, or a `closed` loop
    /// whose last point joins the first; the first point is not repeated), with an `up`
    /// control that keeps a swept profile upright (never a Frenet frame). Like a
    /// `polygon_profile`'s outline, the points are FEATURE-LOCAL coordinates in the
    /// part's own modeling frame (like a `cut` tool's `move`), never a part's position
    /// in an assembly. Validated by [`crate::geom::validate_point_path`] at evaluation
    /// (E0494) and again at lowering; swept by
    /// [`crate::geom::GeometryBackend::sweep_point_path`] (a kernel frame / fold /
    /// self-intersection failure is E0495 / E0496).
    Points {
        /// The ordered spine points `(x, y, z)` (Lengths).
        points: Vec<(Quantity, Quantity, Quantity)>,
        /// Whether the spine closes into a loop.
        closed: bool,
        /// The `up` control.
        up: PointPathUp,
    },
    /// `segment_path(start, heading, segments)` — an open upright path of lines, level turns
    /// and vertical bends joined tangentially, as authored. Its spine is EXACT
    /// ([`crate::segment_path::SegmentPath`]): straight edges and circular arcs, and a cubic
    /// spline through points of the true clothoid for each transition. `up` is `+Z`. Checked
    /// at evaluation (`E0528`); swept by
    /// [`crate::geom::GeometryBackend::sweep_segment_path`].
    Segments {
        /// The start `(x, y, z)` (Lengths), feature-local like a point path's points.
        start: (Quantity, Quantity, Quantity),
        /// The start direction in the XY plane, from `+X` toward `+Y` (an Angle).
        heading: Quantity,
        /// The segments, in order.
        segments: Vec<PathSegment>,
    },
    /// `sub_path(path, from, to)` — the stretch of a POINT or SEGMENT path's spine (`base`,
    /// always a [`Path::Points`] or a [`Path::Segments`]) between the arc lengths `from` and
    /// `to` (Lengths along the base, `from < to`; on a closed base `from` in `[0, L)` and `to`
    /// up to one lap past it). The SAME curve and `up` field as the base — not a re-fitted
    /// spline — so a sweep along it is exactly the base sweep's stretch and its frames are the
    /// base's ([`crate::path_frame::Rail`]); its own arc length starts at `0` at `from`. Swept
    /// by [`crate::geom::GeometryBackend::sweep_point_path_range`] (a segment path's by
    /// [`crate::geom::GeometryBackend::sweep_segment_path`]).
    Sub {
        /// The path it is a stretch of.
        base: PathId,
        /// The start, as an arc length along `base`.
        from: Quantity,
        /// The end, as an arc length along `base`.
        to: Quantity,
    },
}

/// One segment of a [`Path::Segments`].
#[derive(Clone, Debug, PartialEq)]
pub struct PathSegment {
    /// A line's length along the slope, a curve's radius (Lengths, positive).
    pub size: Quantity,
    /// What it is.
    pub shape: SegmentShape,
}

/// The shape of a [`PathSegment`].
#[derive(Clone, Debug, PartialEq)]
pub enum SegmentShape {
    /// `path_line(length)`.
    Line,
    /// `path_turn(radius, angle[, transition])`: the heading changes on level ground, to the
    /// left for a positive angle.
    Turn {
        /// The signed change of the heading (an Angle, nonzero).
        angle: Quantity,
        /// The length of the clothoid at either end (a Length, `0`: a plain arc).
        transition: Quantity,
    },
    /// `path_bend(radius, angle[, transition])`: the grade changes in the vertical plane of
    /// the heading, upward for a positive angle.
    Bend {
        /// The signed change of the grade (an Angle, nonzero).
        angle: Quantity,
        /// The length of the clothoid at either end (a Length, `0`: a plain arc).
        transition: Quantity,
    },
}

/// The `up` control of a [`Path::Points`]: which way a swept profile's local `+Y`
/// points along the spine. Directions are unit-less ratios (like `rotate`'s axis) and
/// need not be unit length.
#[derive(Clone, Debug, PartialEq)]
pub enum PointPathUp {
    /// One direction for the whole path.
    Fixed((Quantity, Quantity, Quantity)),
    /// One direction PER POINT (same count and order as the points), blended smoothly
    /// between them — for a path that turns vertical (a tower) or banks.
    PerPoint(Vec<(Quantity, Quantity, Quantity)>),
}

/// A stable index into [`Design::imported_assets`] — the imported-asset arena
/// (Pillar 5). Newtyped (like [`ProfileId`]/[`PathId`]) so an asset handle can't be
/// confused with a profile/path/shape handle. Indices are assigned in deterministic
/// evaluation order.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct AssetId(pub usize);

/// The on-disk format of an imported asset, derived from its file extension at
/// lower time (`.step`/`.stp` -> [`AssetFormat::Step`], `.stl` -> [`AssetFormat::Stl`];
/// any other extension is E0447). STEP is a true B-rep (measurable, boolean-able,
/// with nameable analytic mate features); STL is a triangle mesh (measurable +
/// boolean-able only). The `Solid` TYPE is the same for both; the capability
/// difference is enforced at lowering with an E-code (Pillar 5 §2.2), never the type.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum AssetFormat {
    /// An ISO-10303-21 STEP file (`.step` / `.stp`).
    Step,
    /// An STL triangle mesh (`.stl`).
    Stl,
}

impl AssetFormat {
    /// Classify an asset path by its (case-insensitive) file extension:
    /// `.step`/`.stp` -> [`AssetFormat::Step`], `.stl` -> [`AssetFormat::Stl`], any
    /// other (or none) -> `None` (an unsupported format -> E0447). This is a PURE
    /// string operation (NO file I/O), so it is safe to call in the evaluator.
    pub fn from_path(path: &str) -> Option<AssetFormat> {
        let ext = path.rsplit('.').next().unwrap_or("");
        // The extension must follow a `.` actually in the last segment: a path with
        // no dot (`rsplit` yields the whole string) must not match.
        if !path.contains('.') {
            return None;
        }
        match ext.to_ascii_lowercase().as_str() {
            "step" | "stp" => Some(AssetFormat::Step),
            "stl" => Some(AssetFormat::Stl),
            _ => None,
        }
    }
}

/// Which MATING FEATURE of a foreign imported solid a `.mate_*` tag names (Pillar 5
/// Phase 3). A tiny, finite catalog resolved by a DETERMINISTIC geometric rule in
/// `datum-core` / the backend (the §3 canonical ε-tie-broken resolution, never OCCT
/// iteration order). Each names the dominant analytic feature of the bought part the
/// packaging mates to; the characteristic dimension is MEASURED off it at build time
/// (the author never types the foreign part's size). A tag that resolves to ZERO
/// features is E0450; an AMBIGUOUS one (two equally-dominant features) is E0451; an
/// STL mesh, which has no clean analytic feature, is E0448.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum MateKind {
    /// `.mate_outer` — the dominant OUTER mating envelope (the largest analytic
    /// cylindrical outer face): a boss/plug that enters our pocket. Its measured
    /// diameter sizes `pocket_to_fit`.
    Outer,
    /// `.mate_bore` — the dominant INNER cylindrical face (a hole the part exposes):
    /// a bore our boss plugs into.
    Bore,
    /// `.mate_face` — the planar SEATING face (the flat the part rests on): the datum
    /// the lead-in measures from.
    Face,
}

impl MateKind {
    /// Parse a bare `.mate_*` tag suffix (`outer`/`bore`/`face`) into a [`MateKind`].
    /// Returns `None` for any other suffix (an unknown mate tag — caught at lowering).
    pub fn from_tag(tag: &str) -> Option<MateKind> {
        match tag {
            "mate_outer" | "outer" => Some(MateKind::Outer),
            "mate_bore" | "bore" => Some(MateKind::Bore),
            "mate_face" | "face" => Some(MateKind::Face),
            _ => None,
        }
    }

    /// The author-facing tag name (`mate_outer`/`mate_bore`/`mate_face`), for
    /// diagnostics.
    pub fn tag(self) -> &'static str {
        match self {
            MateKind::Outer => "mate_outer",
            MateKind::Bore => "mate_bore",
            MateKind::Face => "mate_face",
        }
    }

    /// A stable small integer the backend `measure_mate` method dispatches on (0 =
    /// outer, 1 = bore, 2 = face), so the kernel resolution rule selects the right
    /// dominant feature without re-parsing the tag string across the FFI.
    pub fn code(self) -> u8 {
        match self {
            MateKind::Outer => 0,
            MateKind::Bore => 1,
            MateKind::Face => 2,
        }
    }
}

/// A deterministic descriptor of an external B-rep asset referenced by
/// `import_geometry` (Pillar 5). Lives in the [`Design::imported_assets`] `Vec`
/// arena (insertion-ordered, never a `HashMap`), indexed by [`AssetId`] — exactly
/// like [`Design::profiles`] / [`Design::paths`].
///
/// The evaluator records the (sandbox-validated) `path` and stops — it does NO I/O
/// (the no-I/O-in-eval rule). The file is read only at LOWER time, where the backend
/// computes a content hash of the file bytes as a per-build DETERMINISM GUARD: a hash
/// that cannot be taken is the hard error `E0457`, so a build never silently proceeds
/// on un-pinned bytes (the determinism / content-addressing rule §4.2). A persisted
/// cross-run build-fingerprint that records the hash to reject a stale build is future
/// work (the Approach-C manifest, §6 Phase 4); today the bytes are re-read and
/// re-hashed every build, so `content_hash` on this descriptor stays `None`.
#[derive(Clone, Debug, PartialEq)]
pub struct ImportedAsset {
    /// The asset path. After module loading this is the sandbox-validated canonical
    /// (absolute) path the lowerer reads; before loading it is the raw written path.
    /// Either way the evaluator never reads it — only the lowerer does.
    pub path: String,
    /// The asset format, from the file extension (validated at lower time; an
    /// unsupported extension is E0447).
    pub format: AssetFormat,
    /// A deterministic content hash (FNV-1a over the file bytes) of the asset. The
    /// evaluator never reads the file, so this is always `None` on the descriptor; the
    /// hash is (re)computed at LOWER time as a per-build determinism guard (E0457 if it
    /// cannot be taken) and consumed there, not stored back. A persisted build-
    /// fingerprint that records it across runs is future work (§6 Phase 4). The field
    /// is retained as the descriptor slot that future layer will populate.
    pub content_hash: Option<String>,
    /// The PROJECT ROOT (canonical, absolute) the asset must stay inside, captured at
    /// module-load time. The lowerer RE-VALIDATES the now-existing asset path against
    /// this boundary RIGHT BEFORE reading it (E0458, the TOCTOU guard): the load-time
    /// sandbox check (E0389) cannot prevent a missing in-tree intermediate directory
    /// from being swapped for an out-of-tree symlink between check and build, since the
    /// file is only READ at build time (the no-I/O-in-eval rule). `None` only for a
    /// path that never passed through the rooted loader (e.g. a hand-built descriptor
    /// in a test) — then the build-time re-check is skipped, exactly as before.
    pub root: Option<String>,
    /// The `import_geometry` item's span, for localized build-time E-codes
    /// (E0445/E0446/E0447/E0457/E0458).
    pub span: Span,
}

/// Whether a [`SubShapeRef`] names a set of EDGES or a set of FACES of a solid.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum SubShapeKind {
    /// A set of edges (Pillar 2 Phase 2: selective fillet/chamfer).
    Edge,
    /// A set of faces (Pillar 2 Phase 1: `shell`'s open faces).
    Face,
}

/// A deterministic, re-eval-stable reference to a SUBSET of a solid's edges or
/// faces, named by a construction TAG (never a kernel index). Resolved to concrete
/// kernel sub-shapes at lowering by a canonical, ε-tie-broken geometric rule owned
/// by `datum-core` (§3 determinism contract), so the SAME SOURCE names the SAME
/// sub-shapes across OCCT versions and re-evaluations.
///
/// This is the sibling of [`FaceRef`] (the symbolic construction-history NAME
/// `body.inner`): a `FaceRef` names one author-declared interface face, while a
/// `SubShapeRef` names a TAG-defined SET of kernel-generated faces/edges (e.g.
/// `box`'s `top` = the single `+Z` planar face). The tag is symbolic and
/// author-facing; the resolution is geometric, ours, and canonically ordered.
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct SubShapeRef {
    /// The base shape the sub-shapes belong to.
    pub shape: ShapeId,
    /// Whether the tag names edges or faces.
    pub kind: SubShapeKind,
    /// The symbolic construction tag — author-facing, NEVER a kernel index. For a
    /// FACE this is `top`/`bottom`/`xmin`/`xmax`/`ymin`/`ymax`/`all`; for an EDGE it
    /// is `top`/`bottom`/`vertical`/`all` (the box edge catalog, §5), OR the
    /// derived `between:<faceA>,<faceB>` form synthesized by `edge_between(...)`
    /// (Approach C: the edge shared by two tagged faces). The resolver in
    /// [`crate::geom`] interprets it; the author never writes `between:…` by hand.
    pub tag: String,
}

/// One placed profile of a loft. Rotate the section in X/Y/Z order before translation.
#[derive(Clone, Debug, PartialEq)]
pub struct LoftSection {
    pub profile: ProfileId,
    pub origin: [Quantity; 3],
    pub rotation: [Quantity; 3],
}

/// Which symbolic builder produced a [`Shape`].
#[derive(Clone, Debug, PartialEq)]
pub enum ShapeKind {
    /// Rectangular control net, ordered by row (v) then column (u).
    SurfacePatch { net: Vec<Vec<[Quantity; 3]>> },
    /// A datum axis (`datum_z()`) — a named construction-history node, not
    /// geometry. Carries no dimensions.
    Axis,
    /// `cylinder(diameter, height, axis)`.
    Cylinder {
        diameter: Quantity,
        height: Quantity,
    },
    /// `cone(base_diameter, top_diameter, height, axis)` — an ANALYTIC right
    /// circular cone/frustum about the pattern axis (`inputs[0]`, the `+Z`
    /// datum): `base_diameter` at the base (`Z = 0`), `top_diameter` at the top
    /// (`Z = height`). Lowers to [`crate::geom::GeometryBackend::cone`]
    /// (`BRepPrimAPI_MakeCone`), so the taper is a TRUE smooth surface — the lean
    /// analog of [`ShapeKind::Cylinder`] for a countersink (base = shank Ø, top =
    /// head Ø). One diameter may be `0` (a point-tipped cone) but not both, and
    /// the diameters must differ (equal diameters is a cylinder); a degenerate
    /// case is rejected at lowering (E0469), mirroring the cylinder finite-check
    /// and the box (E0422) positivity guard.
    Cone {
        base_diameter: Quantity,
        top_diameter: Quantity,
        height: Quantity,
    },
    /// Rectangular UV subdomain relative to the input surface's current domain.
    TrimSurface { bounds: [Quantity; 4] },
    /// `box(x, y, z)` — an axis-aligned rectangular solid with one corner at the
    /// origin, extents along `+X`/`+Y`/`+Z`. Lowers to [`crate::geom::GeometryBackend::box3`].
    Box {
        dx: Quantity,
        dy: Quantity,
        dz: Quantity,
    },
    /// `revolve(width, height, angle, axis)` — a `width` x `height` rectangular
    /// section revolved about the pattern axis (`inputs[0]`, the `+Z` datum) by
    /// `angle`. The section sits in the X-Z half-plane with its inner edge on the
    /// axis, so a full `2π` revolution is a solid disc/cylinder of radius `width`
    /// and height `height` (volume `π·width²·height`); a partial angle is a wedge.
    /// Builds shafts/discs/cones with no sketch grammar. Lowers to
    /// [`crate::geom::GeometryBackend::revolve`]. A non-positive `width`/`height`
    /// (E0427) or an `angle` outside `(0, 2π]` (E0428) is degenerate and rejected at
    /// lowering, mirroring the box (E0422) positivity guard.
    Revolve {
        width: Quantity,
        height: Quantity,
        angle: Quantity,
    },
    /// `sphere(diameter)` — a solid SPHERE of the given `diameter`, centred on the
    /// shape's ORIGIN (unlike `cylinder`, whose base sits on `Z = 0`, a sphere has no
    /// base). A primitive with NO inputs. Lowers to
    /// [`crate::geom::GeometryBackend::sphere`] (`BRepPrimAPI_MakeSphere`; volume
    /// `π·d³/6`). A non-positive / non-finite diameter is E0492 (the evaluator rejects
    /// it at the call; lowering re-guards it).
    Sphere { diameter: Quantity },
    /// `revolve(profile, angle[, axis_offset])` — the GENERAL revolve (W3): spin the 2D
    /// [`Profile`] (by `profile`, an index into [`Design::profiles`]) about the line
    /// parallel to its local `+Y` axis at `x = -axis_offset` (so the profile's origin
    /// sits `axis_offset` from the axis; `0mm` = the profile's own `+Y` axis) by
    /// `angle`. A primitive with NO inputs. Lowers to
    /// [`crate::geom::GeometryBackend::profile`] then
    /// [`crate::geom::GeometryBackend::revolve_profile`] with the axis
    /// `ProfileAxis { point: (-axis_offset, 0), dir: (0, 1) }`; the result is re-seated
    /// with the revolve axis on the global `+Z` (profile `x + axis_offset` → radius,
    /// profile `y` → `Z`), exactly like the rectangular [`ShapeKind::Revolve`]. An
    /// `angle` outside `(0, 2π]` is E0428 (evaluator + lowering); a profile reaching
    /// both sides of its axis is E0493 (lowering, the kernel decides).
    RevolveProfile {
        profile: ProfileId,
        angle: Quantity,
        axis_offset: Quantity,
    },
    /// `bore_hole(blank, bore_diameter, axis)`.
    BoreHole { bore: Quantity },
    /// `fillet(solid, radius)` — round ALL edges of the base solid (`inputs[0]`)
    /// with a uniform `radius`. Lowers to [`crate::geom::GeometryBackend::fillet`]
    /// (an `BRepFilletAPI_MakeFillet` over every edge in the OCCT backend). A
    /// non-positive `radius` is degenerate (E0429); a radius too large for the
    /// smallest edge makes the kernel fillet fail, surfaced as E0430 — mirroring
    /// the box (E0422) positivity guard. The result is always SMALLER in volume
    /// than the raw solid (material is removed at the rounded edges).
    Fillet { radius: Quantity },
    /// `chamfer(solid, distance)` — bevel ALL edges of the base solid (`inputs[0]`)
    /// with a uniform setback `distance`. Lowers to
    /// [`crate::geom::GeometryBackend::chamfer`] (a `BRepFilletAPI_MakeChamfer` over
    /// every edge in the OCCT backend). A non-positive `distance` is degenerate
    /// (E0432); a distance too large for the smallest edge makes the kernel chamfer
    /// fail, surfaced as E0433 — mirroring the fillet (E0429/E0430) guards. The
    /// result is always SMALLER in volume than the raw solid (material is removed at
    /// the bevelled edges).
    Chamfer { distance: Quantity },
    /// `fillet_in(solid, radius, region)` — round ONLY the edges of the base solid
    /// (`inputs[0]`) that lie ENTIRELY inside-or-on the `region` solid (`inputs[1]`),
    /// with a uniform `radius`. Unlike [`FilletEdges`](ShapeKind::FilletEdges) (a
    /// construction TAG on a primitive `box`), the selection is GEOMETRIC, so it works
    /// on any solid — after `cut`/`fuse`, on an import, through a `move`. Lowers to
    /// [`crate::geom::GeometryBackend::fillet_in`]; the containment rule (sharp manifold
    /// edges lying entirely IN/ON one region solid — sampled + exact boundary crossings) lives in
    /// the backend. A non-positive `radius` is E0429, a region selecting no edge is
    /// E0483, and a kernel fillet failure is E0430 — the all-edges `fillet` family.
    FilletIn { radius: Quantity },
    /// `chamfer_in(solid, distance, region)` — bevel ONLY the edges of the base solid
    /// (`inputs[0]`) lying entirely inside-or-on the `region` solid (`inputs[1]`), with a
    /// uniform setback `distance`. The chamfer analogue of
    /// [`FilletIn`](ShapeKind::FilletIn), lowering to
    /// [`crate::geom::GeometryBackend::chamfer_in`]. A non-positive `distance` is E0432,
    /// a region selecting no edge is E0483, and a kernel chamfer failure is E0433.
    ChamferIn { distance: Quantity },
    /// `move(solid, dx, dy, dz)` — rigidly TRANSLATE the base solid (`inputs[0]`)
    /// by `(dx, dy, dz)` mm in its own construction frame. Lowers to
    /// [`crate::geom::GeometryBackend::translate`] (a `gp_Trsf` translation in the
    /// OCCT backend). A pure rigid motion: it preserves the solid's volume and
    /// shape exactly, only repositioning it — used to NORMALIZE the frame of an
    /// `import_geometry` B-rep (whose origin/orientation is the vendor's, not ours)
    /// before booleans or connectors. The `(0, 0, 0)` translation is a valid
    /// identity; a non-finite delta is rejected at lowering (E0408), mirroring the
    /// box (E0422) finiteness guard. This transforms a Solid's GEOMETRY — it does
    /// NOT position a `Part` in an assembly (that stays connector-derived).
    Translate {
        dx: Quantity,
        dy: Quantity,
        dz: Quantity,
    },
    /// `rotate(solid, ax, ay, az, angle)` — rigidly ROTATE the base solid
    /// (`inputs[0]`) about the axis direction `(ax, ay, az)` passing through the
    /// global origin by `angle`. Lowers to [`crate::geom::GeometryBackend::rotate`]
    /// (a `gp_Trsf` rotation in the OCCT backend). The direction `(ax, ay, az)` is a
    /// unitless ratio and need not be unit length (the backend normalizes it), but
    /// it MUST be non-zero — a zero direction has no rotation axis and is rejected at
    /// lowering (E0464), mirroring the box (E0422) positivity guard; a non-finite
    /// component/angle is E0408. A pure rigid motion: it preserves the solid's
    /// volume and shape exactly. The `angle == 0` rotation is a valid identity.
    /// Compose `move`/`rotate` to rotate about any point (move to origin, rotate,
    /// move back). Used to RE-ORIENT an `import_geometry` B-rep into a canonical
    /// frame. Like [`Translate`](ShapeKind::Translate), this transforms a Solid's
    /// GEOMETRY, not a `Part`'s assembly placement.
    Rotate {
        ax: Quantity,
        ay: Quantity,
        az: Quantity,
        angle: Quantity,
    },
    /// `mirror(solid, nx, ny, nz)` — REFLECT the base solid (`inputs[0]`) across the
    /// plane through its local origin with normal `(nx, ny, nz)` (Dimensionless,
    /// normalized at lowering, like [`Rotate`](ShapeKind::Rotate)'s axis). Builds the
    /// opposite-hand copy of a part (a left/right bracket pair). A zero normal is
    /// rejected at lowering (E0489); a non-finite component is E0408. Volume- and
    /// shape-preserving (an improper rigid motion). Like `move`/`rotate`, this
    /// transforms a Solid's GEOMETRY, not a `Part`'s assembly placement.
    Mirror {
        nx: Quantity,
        ny: Quantity,
        nz: Quantity,
    },
    /// `extrude(profile, height, axis)` — drag a 2D [`Profile`] (by `profile`, an
    /// index into [`Design::profiles`]) straight along the `axis` (`inputs[0]`, the
    /// `+Z` datum) for `height`, producing a prism. The degenerate ("straight")
    /// sweep: no path type is needed — the path is the existing `Axis`, exactly as
    /// `gear_prism` extrudes its tooth profile. Lowers to
    /// [`crate::geom::GeometryBackend::profile`] (a planar face from the profile's
    /// discretized polygon) then [`crate::geom::GeometryBackend::extrude`] (a
    /// `BRepPrimAPI_MakePrism` along `+Z`). A degenerate profile dimension (E0439),
    /// a regular profile with `< 3` sides (E0439), a non-positive `height` (E0441),
    /// or a kernel build failure (E0443) is rejected at lowering, mirroring the box
    /// (E0422) positivity guard.
    Extrude {
        profile: ProfileId,
        height: Quantity,
    },
    /// `shell(solid, open_faces, thickness)` — HOLLOW the base solid (`inputs[0]`)
    /// to a uniform wall `thickness`, removing the faces named by `open` so the
    /// cavity opens to the outside (an open-top cup, a tray). Lowers to
    /// [`crate::geom::GeometryBackend::shell`] (a `BRepOffsetAPI_MakeThickSolid`
    /// with the open faces removed in the OCCT backend). Each [`SubShapeRef`] in
    /// `open` names a TAG-defined set of faces (`box`'s `top`/`xmin`/…); the
    /// canonical §3 resolution to concrete kernel faces is done at lowering, in
    /// `datum-core`, never the backend. A tag that resolves to ZERO faces is E0434;
    /// a non-positive thickness (or one ≥ the smallest half-extent) is E0437; an
    /// empty open-face set, or one covering ALL faces, is E0438. The result has
    /// STRICTLY LESS volume than the raw solid (the interior is hollowed out).
    Shell {
        open: Vec<SubShapeRef>,
        thickness: Quantity,
    },
    /// `fillet_edges(edges, radius)` — round ONLY the edges named by `edges` on the
    /// base solid (`inputs[0]`) with a uniform `radius` (Pillar 2 Phase 2: SELECTIVE
    /// fillet). Lowers to [`crate::geom::GeometryBackend::fillet_edges`] (the SAME
    /// `BRepFilletAPI_MakeFillet` the all-edges `fillet` uses, but adding ONLY the
    /// resolved keyed edges — the smallest possible kernel delta). The `edges`
    /// [`SubShapeRef`] names a TAG-defined set of edges (`box`'s `top`/`vertical`/…,
    /// or an `edge_between(...)`); the canonical §3 resolution to concrete kernel
    /// edges is done at lowering, in `datum-core`, never the backend. A tag that
    /// resolves to ZERO edges is E0434; a non-positive `radius` is E0435; a radius too
    /// large for the smallest SELECTED edge makes the kernel fillet fail, surfaced as
    /// E0436. The result is SMALLER in volume than the raw solid (material is removed
    /// at the rounded edges), but LARGER than the all-edges fillet (fewer edges
    /// rounded removes less material). M10's `fillet(s, r)` is sugar for
    /// `fillet_edges(s.edge_all, r)`.
    FilletEdges {
        edges: SubShapeRef,
        radius: Quantity,
    },
    /// `chamfer_edges(edges, distance)` — bevel ONLY the edges named by `edges` on the
    /// base solid (`inputs[0]`) with a uniform setback `distance` (Pillar 2 Phase 2:
    /// SELECTIVE chamfer). Lowers to [`crate::geom::GeometryBackend::chamfer_edges`]
    /// (the SAME `BRepFilletAPI_MakeChamfer` the all-edges `chamfer` uses, but adding
    /// ONLY the resolved keyed edges). The `edges` [`SubShapeRef`] names a TAG-defined
    /// set of edges; the canonical §3 resolution is done at lowering. A tag that
    /// resolves to ZERO edges is E0434; a non-positive `distance` is E0435; a distance
    /// too large for the smallest SELECTED edge is E0436. M10's `chamfer(s, d)` is
    /// sugar for `chamfer_edges(s.edge_all, d)`.
    ChamferEdges {
        edges: SubShapeRef,
        distance: Quantity,
    },
    /// `sweep(profile, path)` — drag a 2D [`Profile`] (by `profile`, an index into
    /// [`Design::profiles`]) along a [`Path`] (by `path`, an index into
    /// [`Design::paths`]), producing a swept solid (a pipe/elbow/spring) (Pillar 2
    /// Phase 3). A primitive: it has NO solid inputs (it only PRODUCES a solid),
    /// like `box`/`extrude`. Lowers to [`crate::geom::GeometryBackend::profile`] (a
    /// planar face from the profile's discretized polygon) then
    /// [`crate::geom::GeometryBackend::sweep`] (a `BRepOffsetAPI_MakePipeShell` over
    /// the path wire datum-core builds from the arc/helix params). A degenerate
    /// profile (E0439), a degenerate path (E0440), or a kernel build failure — a
    /// self-intersecting sweep — (E0443) is rejected at lowering, mirroring the box
    /// (E0422) positivity guard.
    Sweep { profile: ProfileId, path: PathId },
    /// A guided sweep with profiles at each authored point or at equally spaced angles.
    SweepSections {
        profiles: Vec<ProfileId>,
        path: PathId,
    },
    /// `loft(profiles, height, axis)` — blend between 2+ 2D [`Profile`] sections
    /// (by `profiles`, indices into [`Design::profiles`]) placed evenly along the
    /// `axis` (`inputs[0]`, the `+Z` datum) over `height`, producing a smoothly
    /// transitioning solid (a rect→circle horn) (Pillar 2 Phase 3). Lowers to one
    /// [`crate::geom::GeometryBackend::profile`] per section then
    /// [`crate::geom::GeometryBackend::loft`] (a `BRepOffsetAPI_ThruSections` over
    /// the placed section faces). `loft` needs ≥ 2 profiles and ≤
    /// [`crate::geom::MAX_PROFILE_SECTIONS`] (the runaway guard, since lowering is
    /// NOT fuel-limited — analogue of `MAX_PATTERN_COPIES`); fewer/more is E0442. A
    /// degenerate profile (E0439), a non-positive `height` (E0441), or a kernel
    /// build failure — non-coplanar/incompatible sections — (E0443) is rejected at
    /// lowering, mirroring the box (E0422) positivity guard.
    Loft {
        profiles: Vec<ProfileId>,
        height: Quantity,
    },
    /// Sew all input surface patches into one closed solid.
    Stitch,
    /// Offset input surface along its oriented normal and close the perimeter.
    Thicken { distance: Quantity },
    /// A through-sections solid in independently placed section planes.
    PlacedLoft { sections: Vec<LoftSection> },
    /// An involute gear blank: `spur_gear(module, teeth, pa, width)` or
    /// `helical_gear(module, teeth, pa, width, helix)`. The backend extrudes the
    /// involute tooth profile (straight, or twisted for a non-zero helix angle).
    /// The pitch diameter is `module * teeth` (what `center_distance` reads).
    Gear {
        module: Quantity,
        teeth: Quantity,
        pressure_angle: Quantity,
        width: Quantity,
        /// The helix angle (zero for a spur gear).
        helix_angle: Quantity,
    },
    /// `union(a, b, ...)`.
    Union,
    /// `cut(base, tool)` — general boolean DIFFERENCE `base − tool`: the solid
    /// `base` (`inputs[0]`) with the solid `tool` (`inputs[1]`) removed. A
    /// SINGLE-BODY op (like [`BoreHole`](ShapeKind::BoreHole)), NOT an assembly
    /// composer like [`Union`](ShapeKind::Union): it lowers both operands and calls
    /// [`crate::geom::GeometryBackend::cut`] (a `BRepAlgoAPI_Cut` in the OCCT
    /// backend), returning one solid. Unlike `bore_hole` it has NO coaxial `+Z`
    /// cutter-sizing restriction — a `move`d/`rotate`d `tool` works, which is what
    /// enables off-center holes, slots, and recesses. The result has LESS-OR-EQUAL
    /// volume than `base` (material is only removed). When the `tool` fully contains
    /// the `base` the difference is null/empty material, rejected at lowering
    /// (E0467); a `tool` that misses the `base` (or a kernel that hands the base back)
    /// removes nothing and is the hard error E0468.
    Cut,
    /// `cut_opt(base, tool)` — the OPTIONAL difference `base − tool` (`inputs[0]`,
    /// `inputs[1]`): lowers exactly like [`Cut`](ShapeKind::Cut), except that a tool
    /// which genuinely MISSES the base (zero common volume) yields the base unchanged
    /// plus the warning W0491 instead of the hard E0468. A tool that overlaps the
    /// base yet removes nothing (a kernel no-op) is still E0468; one that swallows
    /// the base is still E0467.
    CutOpt,
    /// `intersect(a, b)` — the boolean INTERSECTION (common volume) of the solids
    /// `a` (`inputs[0]`) and `b` (`inputs[1]`): only the material inside BOTH. Lowers
    /// to [`crate::geom::GeometryBackend::intersect`] (a `BRepAlgoAPI_Common` in the
    /// OCCT backend). An empty result (the operands do not overlap) is the hard error
    /// E0490 — never a silent empty solid.
    Intersect,
    /// `fuse(a, b, ...)` — the boolean UNION of its input solids (`inputs`) WELDED
    /// into ONE connected solid. `fuse` is the EXPLICIT variadic weld builtin: it
    /// requires 2+ operands and FOLDS them with the boolean
    /// [`crate::geom::GeometryBackend::fuse`] primitive into a single welded body
    /// (one solid), where [`ShapeKind::Union`] composes a connector-derived assembly.
    /// A degenerate fuse (fewer than two real solids, or a null boolean result) is
    /// rejected at lowering (E0480), mirroring the cut (E0468) degeneracy guard.
    Fuse,
    /// `linear_pattern(solid, count, spacing, axis)` — a COMPOUND of `count`
    /// copies of the base solid (`inputs[0]`), copy `k` translated by `k*spacing`
    /// along the pattern axis (`inputs[1]`, the `+Z` datum). Lowers to the
    /// `translate` and `compound` backend ops (a compound, NOT a boolean fuse —
    /// like `union`, which also compounds its members; the copies are non-overlapping
    /// when `spacing` exceeds the footprint, and a compound is robust even when they
    /// touch). A `cut` takes a pattern of separate copies; copies that overlap each
    /// other have to be welded with `fuse` first (E0417). `count` is a `Count`; `spacing`
    /// is a `Length`. A non-positive `count`/`spacing` is degenerate and rejected
    /// at lowering (E0423 / E0424), mirroring the box and gear positivity guards.
    LinearPattern { count: Quantity, spacing: Quantity },
    /// `circular_pattern(solid, count, radius, axis)` — a bolt circle: a COMPOUND
    /// of `count` copies of the base solid (`inputs[0]`) arranged evenly around a
    /// full circle of `radius` centred on the pattern axis (`inputs[1]`, the `+Z`
    /// datum). Copy `k` is translated out by `radius` along `+X`, then rotated by
    /// `k * 2π/count` about the global Z axis. Lowers to the same `rotate_z` +
    /// `translate` + `compound` backend ops the assembly placement and `union` use
    /// (a compound, never a boolean fuse — robust even when copies touch). `count`
    /// is a `Count`; `radius` is a `Length`. A non-positive `count`/`radius` is
    /// degenerate and rejected at lowering (E0425 / E0426), mirroring the
    /// linear_pattern (E0423 / E0424) and box (E0422) positivity guards.
    CircularPattern { count: Quantity, radius: Quantity },
    /// A FOREIGN, already-manufactured B-rep brought in by `import_geometry`
    /// (Pillar 5). An IMMUTABLE LEAF `Solid` — it has NO solid inputs (like
    /// [`ShapeKind::Box`]/[`ShapeKind::Cylinder`]): measurable, boolean-able,
    /// connectable, but never edited in place. The `asset` indexes a deterministic
    /// descriptor ([`ImportedAsset`]: path + format + content hash) in
    /// [`Design::imported_assets`]. The file is read at LOWER time (not in the
    /// fuel-limited evaluator) via [`crate::geom::GeometryBackend::import_step`] /
    /// [`crate::geom::GeometryBackend::import_stl`]; a missing/unreadable file is
    /// E0445, a malformed/empty read is E0446, an unsupported extension is E0447,
    /// and an un-hashable asset is E0457 — each a localized diagnostic, never a panic.
    ImportedSolid { asset: AssetId },
    /// A FOREIGN, already-assembled MULTI-BODY B-rep brought in by `import_assembly`
    /// (assembly-motion inference M0). An IMMUTABLE, OPAQUE LEAF (no solid inputs, like
    /// [`ShapeKind::ImportedSolid`]) whose member COUNT is UNKNOWN in the fuel-limited
    /// evaluator — the evaluator does no I/O, so the arity is not known until the kernel
    /// opens the file at LOWER time. The `asset` indexes the same [`ImportedAsset`]
    /// descriptor arena as [`ShapeKind::ImportedSolid`]. At lower time the asset's STEP is
    /// exploded into its N distinct `TopAbs_SOLID`s (canonically sorted by centroid, then
    /// volume) via [`crate::geom::GeometryBackend::import_assembly`] and grouped into a
    /// COMPOUND (a non-fused grouping — the inter-part clearance gap must survive; NEVER a
    /// boolean `fuse`/weld). A missing/unreadable file is E0445, a malformed read E0446, a
    /// STEP with no separable solids (or an STL mesh) E0448, an un-orderable symmetric-twin
    /// pair E0466, an un-hashable asset E0457, a TOCTOU escape E0458 — each localized,
    /// never a panic.
    ImportedAssembly { asset: AssetId },
    /// `pocket_to_fit(base, mate, fit)` — size a pocket in the `base` solid to accept
    /// a foreign part's measured MATE feature with the `fit`'s clearance band (Pillar 5
    /// Phase 3). SAME-IR: it has NO new kernel op — it lowers to the EXISTING
    /// `cut` (a coaxial cylindrical cutter) the way `bore_hole` does, but its diameter
    /// is DERIVED at build time from the imported part's MEASURED mate Ø (via
    /// [`crate::fit`]) rather than authored. `inputs[0]` is the base solid (the wall to
    /// pocket); `inputs[1]` is the foreign [`ShapeKind::ImportedSolid`] whose `mate`
    /// feature is measured. An invalid fit class (e.g. `H7/H7`) is E0452; a pocket the
    /// measured Ø + fit band would push past the base wall is E0456; a zero/ambiguous
    /// mate is E0450/E0451; an STL mate is E0448.
    PocketToFit {
        /// The mate feature of the imported solid (`inputs[1]`) the pocket is sized to.
        mate: MateKind,
        /// The ISO fit class (hole/shaft pair) governing the pocket's clearance band.
        fit: FitSymbol,
    },
    /// `insertion_bevel(pocket, mouth, mate, clearance, lead_in, fit)` — a lead-in
    /// chamfer on the `mouth` edges of a `pocket`, sized so the foreign part self-guides
    /// in with a known clearance (Pillar 5 Phase 3, the headline feature). SAME-IR: it
    /// lowers to the EXISTING `chamfer_edges` node — a `BRepFilletAPI_MakeChamfer` over
    /// the resolved mouth edges — with the setback DERIVED from the clearance + lead-in
    /// geometry and the measured mate Ø (not an authored raw setback). `inputs[0]` is
    /// the pocket solid (whose `mouth` edges are bevelled); `inputs[1]` is the foreign
    /// [`ShapeKind::ImportedSolid`] whose `mate` is measured. A non-positive/too-deep
    /// lead-in is E0453; a non-positive/too-large clearance is E0454; a derived setback
    /// too large for the mouth edge is E0455.
    InsertionBevel {
        /// The pocket-mouth edges to bevel (a §3 edge tag on the pocket, `inputs[0]`).
        mouth: SubShapeRef,
        /// The mate feature of the imported solid (`inputs[1]`) the bevel is sized to.
        mate: MateKind,
        /// The minimum running clearance the bevel mouth opens to (a `Length`).
        clearance: Quantity,
        /// The axial lead-in distance the ramp spans (a `Length`).
        lead_in: Quantity,
        /// The ISO fit class governing the body of the pocket the bevel guides into.
        fit: FitSymbol,
    },
    /// `insertion_channel(base, insert, entry_face, depth, clearance)` (and its
    /// `_fit` / `_through` siblings) — carve a straight SWEPT clearance channel in a
    /// `base` solid so a foreign `insert` can slide along the `entry` face's outward
    /// normal to its seated `depth`, clearing any of `base`'s overhangs/undercuts in
    /// the path (the M1 headline feature). SAME-IR: it has NO new kernel op — it lowers
    /// to the EXISTING `cut` of a swept ([`crate::geom::GeometryBackend::prism_solid`])
    /// outward-offset ([`crate::geom::GeometryBackend::offset_shape`]) copy of the
    /// SEATED insert, never a parallel pipeline. `inputs[0]` is the base solid (the
    /// body the channel is carved into); `inputs[1]` is the foreign insert whose seated
    /// sweep defines the cutter. The insertion axis is the `entry` face's OUTWARD
    /// normal, derived at lowering from `base`'s box extents (v1: axis-aligned box
    /// faces only — a non-box/angled entry face is E0461, an unknown tag is E0460). An
    /// STL insert (no reliable offset/sweep) is E0463; a kernel offset/sweep/cut
    /// failure is E0459; a channel that breaches the far wall without `through` is E0462.
    InsertionChannel {
        /// Entry face tag on `base` (`inputs[0]`); its outward normal is the insertion
        /// axis (`face_top`/`face_bottom`/`face_xmax`/`face_xmin`/`face_ymax`/`face_ymin`).
        entry: SubShapeRef,
        /// How the radial clearance around the insert is set.
        clearance: ChannelClearance,
        /// The mate feature measured on the insert for a [`ChannelClearance::Fit`] band
        /// (Outer by default; unused for [`ChannelClearance::Length`]).
        mate: MateKind,
        /// Seated depth (mm) the insert sinks below the entry face.
        depth: Quantity,
        /// Whether the channel may breach the far wall (an intentional through-channel,
        /// from `insertion_channel_through`). When `false`, a breach is E0462.
        through: bool,
    },
    /// A generic / opaque stub (fallback for builders added later).
    Opaque,
}

/// How an [`ShapeKind::InsertionChannel`]'s radial clearance around the insert is set.
/// Either an explicit clearance `Length` (the swept insert is grown outward by exactly
/// that many mm), or an ISO `Fit` class whose clearance band — measured against the
/// insert's `Outer` mate Ø — is converted to a radial gap (an interference/transition
/// fit, which has no positive clearance for a channel, is E0463).
#[derive(Clone, Debug, PartialEq)]
pub enum ChannelClearance {
    /// An explicit radial clearance distance (mm) the swept insert is offset outward by.
    Length(Quantity),
    /// An ISO fit class (`g6`/`f7`/…) whose clearance band sizes the radial gap.
    Fit(FitSymbol),
}

/// A typed interface signature registered on a feature via `provide(...)`.
///
/// Two interfaces are paired by `connect(a, b)`; the checker unifies their
/// signatures (mechanism 1) and consults the fit table (mechanism 2) as
/// appropriate.
#[derive(Clone, Debug, PartialEq)]
pub struct Interface {
    /// The construction-history name the interface is attached to
    /// (e.g. `body.inner`, `body.axis`).
    pub face: FaceRef,
    /// The signature payload.
    pub signature: Signature,
    /// The source span of the `provide(...)` call.
    pub span: Span,
    /// The interface's MATE FRAME, when `provide(face, sig, locator)` named a
    /// locator solid: the locator's construction frame (see
    /// [`crate::history::construction_frame`]), expressed in the coordinates of the
    /// shape the interface is provided on (`face.shape`). `None` for the classic
    /// two-argument `provide` (an UN-located interface placed by the legacy `+Z`
    /// closed forms).
    pub frame: Option<MateFrame>,
    /// The locator solid the frame was read from (`None` when un-located). Kept so
    /// the deliverable-root inference treats a marker solid as CONSUMED (a locator
    /// built last must never become the design's root).
    pub locator: Option<ShapeId>,
}

/// A rigid MATE FRAME (Located interfaces): an origin plus a right-handed
/// orthonormal rotation, in millimetres, in some shape's construction coordinates.
/// The frame's `+Z` is the mating axis. Two located interfaces joined by a
/// connector are placed so their frames COINCIDE: on the receiving part `+Z` points
/// out of its material toward the mate, on the mating part `+Z` points into its own
/// body from its contact face.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MateFrame {
    /// Row-major 3×3 rotation (`rot[r][c]`); column 2 is the frame's `+Z` axis.
    pub rot: [[f64; 3]; 3],
    /// The frame origin (mm).
    pub origin: [f64; 3],
}

/// A reference to a symbolic named face/axis, e.g. `body.inner`. In M0 this is a
/// construction-history name resolved pre-kernel, NOT an OCCT face index.
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct FaceRef {
    /// The base shape the face belongs to.
    pub shape: ShapeId,
    /// The symbolic face name (`inner`, `axis`, ...).
    pub name: String,
}

/// The signature payload of a provided interface. Modeled after the struct
/// literal that was provided, but normalized into the kinds the checker knows
/// how to unify. Unknown/other struct interfaces are kept generically so the
/// checker can still compare them field-by-field.
#[derive(Clone, Debug, PartialEq)]
pub enum Signature {
    /// A `Bore { d, fit }` — a hole that mates with a shaft (press-fit).
    Bore { d: Quantity, fit: FitSymbol },
    /// A `Shaft { d, fit }` — a shaft that mates with a bore (press-fit).
    Shaft { d: Quantity, fit: FitSymbol },
    /// A `GearMesh { module, pa, teeth }` — unifies on equal module AND
    /// pressure angle.
    GearMesh {
        module: Quantity,
        pa: Quantity,
        teeth: Quantity,
    },
    /// A generic struct interface: the struct name plus its evaluated fields,
    /// for interfaces the checker has no special unification rule for.
    Generic {
        struct_name: String,
        fields: BTreeMap<String, Quantity>,
    },
}

impl Signature {
    /// The struct name this signature corresponds to, for diagnostics.
    pub fn struct_name(&self) -> &str {
        match self {
            Signature::Bore { .. } => "Bore",
            Signature::Shaft { .. } => "Shaft",
            Signature::GearMesh { .. } => "GearMesh",
            Signature::Generic { struct_name, .. } => struct_name,
        }
    }

    /// The nominal mating diameter, if this signature carries one (a `Bore` or
    /// `Shaft`). Used to check press-fit diameter compatibility (mechanism 1).
    pub fn nominal_diameter(&self) -> Option<Quantity> {
        match self {
            Signature::Bore { d, .. } | Signature::Shaft { d, .. } => Some(*d),
            _ => None,
        }
    }

    /// The fit-class symbol this signature carries, if any (a `Bore` or
    /// `Shaft`). Used to drive fit-class arithmetic (mechanism 2).
    pub fn fit_symbol(&self) -> Option<&FitSymbol> {
        match self {
            Signature::Bore { fit, .. } | Signature::Shaft { fit, .. } => Some(fit),
            _ => None,
        }
    }

    /// A short, deterministic human description for diagnostics, e.g.
    /// `GearMesh{module=2mm, pa=20deg}` or `Bore{d=8mm, fit=H7}`.
    pub fn describe(&self) -> String {
        match self {
            Signature::Bore { d, fit } => {
                format!("Bore{{d={}, fit={}}}", format_quantity(d), fit.as_str())
            }
            Signature::Shaft { d, fit } => {
                format!("Shaft{{d={}, fit={}}}", format_quantity(d), fit.as_str())
            }
            Signature::GearMesh { module, pa, teeth } => format!(
                "GearMesh{{module={}, pa={}, teeth={}}}",
                format_quantity(module),
                format_quantity(pa),
                format_quantity(teeth)
            ),
            Signature::Generic {
                struct_name,
                fields,
            } => {
                let parts: Vec<String> = fields
                    .iter()
                    .map(|(k, v)| format!("{}={}", k, format_quantity(v)))
                    .collect();
                format!("{}{{{}}}", struct_name, parts.join(", "))
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Standard (norm-referenced, purchased) parts
// ---------------------------------------------------------------------------
//
// A BUYABLE norm part (an ISO 4762 cap screw, an ISO 4032 hex nut, a deep-groove
// ball bearing) is fundamentally different from a MADE part: it carries no
// fabrication process — you buy it by its norm designation. So it needs only
//
//   (a) a set of MOUNTING INTERFACES describing what it PROVIDES and what it
//       REQUIRES of the mating (made) part — the complement/negative geometry,
//       e.g. a clearance hole, a shaft seat, a housing bore; and
//   (b) a SIMPLIFIED ENVELOPE — enough geometry for later collision and
//       tool-accessibility checks, NOT a manufacturable model (no real thread,
//       no rolling elements).
//
// This is the DURABLE semantic model. The data behind it (norm dimension tables,
// parsed designations) lives in [`crate::norms`]; the simplified-envelope lowering
// to a [`crate::geom::GeometryBackend`] is built on top of [`Envelope`]. The model
// is shaped to fit the emerging Part/connector picture: a standard fastener is a
// CONNECTOR between parts, so its mounting interfaces are first-class, while its
// own solid is only an envelope. (Scope note: we deliberately keep this in Rust,
// not in `.datum` source, so it survives the planned language-surface "v2".)

/// Which standard part this is — the norm KIND. The designation string and the
/// parsed dimensions live on the [`StandardPart`]; this names the family so the
/// envelope lowering and the mounting-interface synthesis know what to build.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StandardPartKind {
    /// An ISO 4762 hexagon socket head cap screw.
    CapScrew,
    /// ISO 7089 plain washer.
    PlainWasher,
    /// An ISO 4032 hexagon (regular) nut.
    HexNut,
    /// A deep-groove ball bearing (ISO 15 / DIN 625).
    BallBearing,
}

impl StandardPartKind {
    /// A short, stable, human-readable name for diagnostics / reports.
    pub fn name(self) -> &'static str {
        match self {
            StandardPartKind::CapScrew => "cap screw",
            StandardPartKind::HexNut => "hex nut",
            StandardPartKind::PlainWasher => "plain washer",
            StandardPartKind::BallBearing => "ball bearing",
        }
    }

    /// The citable norm family this kind belongs to, for the part's provenance.
    pub fn norm_reference(self) -> &'static str {
        match self {
            StandardPartKind::CapScrew => "ISO 4762",
            StandardPartKind::HexNut => "ISO 4032",
            StandardPartKind::PlainWasher => "ISO 7089",
            StandardPartKind::BallBearing => "ISO 15 / DIN 625",
        }
    }
}

/// How a part is produced. The marker that distinguishes a PURCHASED norm part
/// (no fabrication) from a MADE part (which has a fabrication process). A
/// standard part is always [`Process::Purchased`]; the rest of the system reads
/// this to know it has no fabrication obligations — only mounting ones.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Process {
    /// The part is BOUGHT by its norm designation — it has no fabrication
    /// process. (The norm family, e.g. `"ISO 4762"`, is carried for provenance.)
    Purchased { norm: String },
    /// The part is MADE by a named fabrication process (e.g. `"fdm"`, `"cnc"`).
    /// Reserved for made parts; standard parts never use this. (Made parts in M0
    /// are not yet represented as a `Process`, but the variant exists so the
    /// purchased/made distinction is total and forward-compatible.)
    Fabricated { target: String },
}

impl Process {
    /// Whether this is a purchased (no-fabrication) process. The headline
    /// property of a standard part.
    pub fn is_purchased(&self) -> bool {
        matches!(self, Process::Purchased { .. })
    }
}

/// The role a mounting interface plays: does the standard part PROVIDE this
/// feature, or does it REQUIRE the mate to provide it?
///
/// A cap screw PROVIDES a clamp/threaded-shank and REQUIRES the made part to
/// provide a clearance hole (+ counterbore for the head). A ball bearing PROVIDES
/// rotation and REQUIRES a shaft seat of diameter `d` and a housing bore of
/// diameter `D` over its width `B`. Pairing a `Requires` with a mating `Provides`
/// is what a later assembly check (M4) verifies.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MountingRole {
    /// The standard part PROVIDES this feature to the assembly.
    Provides,
    /// The standard part REQUIRES the mating part to provide this feature (the
    /// complement / negative geometry the made part must carry).
    Requires,
}

impl MountingRole {
    /// A short, stable name for diagnostics / reports.
    pub fn name(self) -> &'static str {
        match self {
            MountingRole::Provides => "provides",
            MountingRole::Requires => "requires",
        }
    }
}

/// One mounting interface on a standard part: a [`MountingRole`] plus the typed
/// [`Signature`] describing the mating feature, plus a short human label.
///
/// We REUSE the existing [`Signature`] machinery deliberately: a bearing's
/// required shaft seat is a `Shaft`/`Bore`-style diameter+fit, and a screw's
/// required clearance hole is naturally a `Bore`; richer feature shapes fall back
/// to [`Signature::Generic`]. This keeps mounting interfaces unifiable by the
/// same `connect`/check machinery a later milestone will extend, rather than
/// inventing a parallel type system.
#[derive(Clone, Debug, PartialEq)]
pub struct MountingInterface {
    /// Whether the part provides or requires this feature.
    pub role: MountingRole,
    /// A short, stable label naming the feature (e.g. `"clearance_hole"`,
    /// `"shaft_seat"`, `"housing_bore"`, `"clamp"`). Stable strings so reports
    /// and a future `.datum` surface can name them.
    pub label: String,
    /// The typed signature of the mating feature, reusing the [`Signature`]
    /// vocabulary (`Bore`/`Shaft`/`Generic`).
    pub signature: Signature,
}

impl MountingInterface {
    /// A mounting interface the part PROVIDES.
    pub fn provides(label: impl Into<String>, signature: Signature) -> Self {
        MountingInterface {
            role: MountingRole::Provides,
            label: label.into(),
            signature,
        }
    }

    /// A mounting interface the part REQUIRES of the mate.
    pub fn requires(label: impl Into<String>, signature: Signature) -> Self {
        MountingInterface {
            role: MountingRole::Requires,
            label: label.into(),
            signature,
        }
    }
}

/// A simplified collision/accessibility ENVELOPE for a standard part — NOT a
/// fabrication model.
///
/// Explicitly a coarse outer solid: a cap screw is a head cylinder + a shank
/// cylinder; a hex nut is a short cylinder of the across-corners diameter (a
/// conservative envelope around the true hex prism); a ball bearing is an annular
/// ring (outer cylinder minus bore cylinder) over its width. The
/// [`crate::geom::GeometryBackend`] lowering turns these primitives into handles;
/// this IR type is the kernel-agnostic description it lowers from.
///
/// All dimensions are [`Quantity`] lengths (mm), matching the rest of the IR.
#[derive(Clone, Debug, PartialEq)]
pub enum Envelope {
    /// A right circular cylinder (`diameter` × `height`).
    Cylinder {
        diameter: Quantity,
        height: Quantity,
    },
    /// A stack of coaxial cylinders along `+Z`, in order from the base up. Each
    /// `(diameter, height)` is one segment; the segments are fused into one
    /// stepped solid. A cap screw is `[(shank_d, length), (head_d, head_h)]`.
    StackedCylinders { segments: Vec<(Quantity, Quantity)> },
    /// An annular ring: an outer cylinder (`outer_diameter` × `width`) with a
    /// coaxial `bore` cylinder removed. A ball bearing's simplified envelope.
    AnnularRing {
        outer_diameter: Quantity,
        bore: Quantity,
        width: Quantity,
    },
}

/// A norm-referenced, PURCHASED standard part.
///
/// It is referenced by its norm `designation` (a parseable string, e.g. `"M8x20"`
/// or `"608"`), carries the `kind` (which norm family), a [`Process::Purchased`]
/// marker (no fabrication), the parsed nominal `dimensions` (key → mm
/// [`Quantity`], so reports and a future surface can read them deterministically),
/// its `mounting` interfaces (provides/requires), and a simplified [`Envelope`].
///
/// This is the frozen durable model. A standard-part BUILDER (a later stage)
/// constructs one of these from [`crate::norms`] data; the static checker / a
/// future assembly pass reads its `mounting` interfaces; the geometry backend
/// lowers its `envelope`.
#[derive(Clone, Debug, PartialEq)]
pub struct StandardPart {
    /// The norm designation as referenced (e.g. `"M8x20"`, `"608"`).
    pub designation: String,
    /// Which norm family / part kind this is.
    pub kind: StandardPartKind,
    /// How the part is produced: always [`Process::Purchased`] for a standard
    /// part (no fabrication — the marker that it is bought, not made).
    pub process: Process,
    /// The parsed nominal dimensions, keyed by a stable field name (e.g.
    /// `"nominal"`, `"length"`, `"bore"`, `"outer_diameter"`, `"width"`),
    /// key-ordered for determinism. These come from the cited norm tables.
    pub dimensions: BTreeMap<String, Quantity>,
    /// The mounting interfaces: what the part PROVIDES and what it REQUIRES of the
    /// mate, in a stable order.
    pub mounting: Vec<MountingInterface>,
    /// The simplified collision/accessibility envelope (NOT a fabrication model).
    pub envelope: Envelope,
    /// The source span of the builder call that instantiated this part (for
    /// diagnostics), when one is available.
    pub span: Span,
}

impl StandardPart {
    /// Whether this part is purchased (has no fabrication process). Always `true`
    /// for a standard part; provided as the explicit, readable predicate the
    /// rest of the system checks.
    pub fn is_purchased(&self) -> bool {
        self.process.is_purchased()
    }

    /// The mounting interfaces the part REQUIRES of its mate (the complement
    /// features a made part must provide), in declared order.
    pub fn requirements(&self) -> impl Iterator<Item = &MountingInterface> {
        self.mounting
            .iter()
            .filter(|m| m.role == MountingRole::Requires)
    }

    /// The mounting interfaces the part PROVIDES to the assembly, in declared
    /// order.
    pub fn provisions(&self) -> impl Iterator<Item = &MountingInterface> {
        self.mounting
            .iter()
            .filter(|m| m.role == MountingRole::Provides)
    }
}

/// A fit-class symbol (`H7`, `g6`, `p6`, `s6`, ...). The hole/shaft letter case
/// is significant in ISO notation (uppercase = hole, lowercase = shaft).
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct FitSymbol(pub String);

impl FitSymbol {
    pub fn new(s: impl Into<String>) -> Self {
        FitSymbol(s.into())
    }
    pub fn as_str(&self) -> &str {
        &self.0
    }
}

/// A recorded `connect(a, b)` pairing of two provided interfaces. The checker
/// resolves and validates each connection.
#[derive(Clone, Debug, PartialEq)]
pub struct Connection {
    /// The two interface argument expressions, resolved to the interfaces they
    /// designate (by index into [`Design::interfaces`]).
    pub lhs: usize,
    pub rhs: usize,
    /// The source span of the `connect(...)` call (for localized errors).
    pub span: Span,
}

// ---------------------------------------------------------------------------
// Milestone 4: the Part hierarchy + the Connector model (positioning)
// ---------------------------------------------------------------------------
//
// The durable assembly model. A design is a tree of PARTs joined by CONNECTORs.
// Positions are NEVER stated as absolute coordinates — they are DERIVED FROM
// CONNECTORS by propagation from a ground/root part (the positioning solver, a
// later M4 stage). These IR types are what that solver, the no-loose-parts (DOF)
// check, the assembly-collision check, and the assembly-instruction generator all
// read; the lowering applies the SOLVED transforms (replacing the +X placeholder
// in [`crate::geom`]). They are kernel-agnostic: nothing here needs OCCT.
//
// ## Degree-of-freedom (DOF) bookkeeping — an engineering APPROXIMATION
//
// We track the six rigid-body DOF of one part relative to another: three
// translations and three rotations, expressed in the CONNECTOR'S LOCAL FRAME,
// whose `+Z` is the connector's principal axis (a coaxial/bolt axis, a face
// normal, a gear axis). A [`Connector`] REMOVES a [`DofSet`] of those six. This is
// the standard per-mate DOF tally used by assembly CAD — NOT rigorous screw
// theory (it does not compose twist/wrench systems, and two connectors removing
// overlapping DOF are summed by set-union, not by rank). It is deliberately a
// localized, explainable approximation, and the no-loose-parts check says so.

/// One rigid-body degree of freedom, named in the connector's LOCAL frame
/// (`+Z` = the connector's principal axis). Three translations + three rotations.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Dof {
    /// Translation along local `X` (perpendicular to a coaxial/bolt/gear axis).
    Tx,
    /// Translation along local `Y` (perpendicular to the axis).
    Ty,
    /// Translation along local `Z` (the axis itself: axial slide / normal offset).
    Tz,
    /// Rotation about local `X` (a tilt that knocks the axis off-parallel).
    Rx,
    /// Rotation about local `Y` (a tilt that knocks the axis off-parallel).
    Ry,
    /// Rotation about local `Z` (SPIN about the axis — a gear's intentional
    /// freedom, a bearing inner race's intentional freedom).
    Rz,
}

impl Dof {
    /// All six rigid-body DOF, in a fixed, deterministic order.
    pub const ALL: [Dof; 6] = [Dof::Tx, Dof::Ty, Dof::Tz, Dof::Rx, Dof::Ry, Dof::Rz];

    /// A short, stable name for diagnostics / reports.
    pub fn name(self) -> &'static str {
        match self {
            Dof::Tx => "Tx",
            Dof::Ty => "Ty",
            Dof::Tz => "Tz",
            Dof::Rx => "Rx",
            Dof::Ry => "Ry",
            Dof::Rz => "Rz",
        }
    }
}

/// A set of rigid-body [`Dof`]s, stored as a 6-bit mask (one bit per DOF, in
/// [`Dof::ALL`] order). Small, `Copy`, deterministic — a `Vec`/`HashSet` would be
/// overkill and non-`Copy`. Used for the DOF a connector REMOVES, the DOF declared
/// INTENTIONALLY free, and (in the no-loose-parts check) the DOF still free on a
/// part after aggregating its connectors.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct DofSet {
    /// Bit `i` (for `Dof::ALL[i]`) set ⇔ that DOF is in the set.
    bits: u8,
}

impl DofSet {
    /// The empty set (no DOF) — the default.
    pub const EMPTY: DofSet = DofSet { bits: 0 };

    /// All six DOF — a fully-constrained removal (or a fully-free residual).
    pub const ALL: DofSet = DofSet { bits: 0b0011_1111 };

    /// The bit position of a [`Dof`] in the mask (its index in [`Dof::ALL`]).
    fn bit(dof: Dof) -> u8 {
        match dof {
            Dof::Tx => 0,
            Dof::Ty => 1,
            Dof::Tz => 2,
            Dof::Rx => 3,
            Dof::Ry => 4,
            Dof::Rz => 5,
        }
    }

    /// Build a [`DofSet`] from a slice of DOF. Deterministic; duplicates collapse.
    pub fn from_slice(dofs: &[Dof]) -> DofSet {
        let mut s = DofSet::EMPTY;
        for &d in dofs {
            s.bits |= 1 << DofSet::bit(d);
        }
        s
    }

    /// Whether `dof` is in the set.
    pub fn contains(self, dof: Dof) -> bool {
        self.bits & (1 << DofSet::bit(dof)) != 0
    }

    /// Add `dof` to the set (builder style).
    pub fn with(mut self, dof: Dof) -> DofSet {
        self.bits |= 1 << DofSet::bit(dof);
        self
    }

    /// The set union (DOF in `self` OR in `other`) — how the per-connector removed
    /// sets aggregate onto a part (the approximation: set-union, not rank).
    pub fn union(self, other: DofSet) -> DofSet {
        DofSet {
            bits: self.bits | other.bits,
        }
    }

    /// The set difference `self − other` (DOF in `self` but not `other`). The
    /// no-loose-parts check computes a part's residual free DOF as
    /// `ALL − removed − intended_free`.
    pub fn difference(self, other: DofSet) -> DofSet {
        DofSet {
            bits: self.bits & !other.bits,
        }
    }

    /// The number of DOF in the set (its cardinality, `0..=6`).
    pub fn count(self) -> u32 {
        self.bits.count_ones()
    }

    /// Whether the set is empty.
    pub fn is_empty(self) -> bool {
        self.bits == 0
    }

    /// The DOF in this set, in [`Dof::ALL`] order (deterministic). For reports.
    pub fn iter(self) -> impl Iterator<Item = Dof> {
        Dof::ALL.into_iter().filter(move |&d| self.contains(d))
    }

    /// A short, deterministic human rendering, e.g. `{Tx, Ty, Rx, Ry}` or `{}`.
    pub fn describe(self) -> String {
        let names: Vec<&str> = self.iter().map(Dof::name).collect();
        format!("{{{}}}", names.join(", "))
    }
}

/// Which kind of CONNECTOR joins two parts, and (with [`ConnectorKind::removed_dof`])
/// how many rigid-body DOF it removes. Each kind imposes a closed-form geometric
/// constraint the positioning solver applies (no general numeric solver):
///
///  - [`ConnectorKind::Coaxial`] — align the two axes (shaft-in-bore / pin).
///  - [`ConnectorKind::FaceMate`] — make the two planar faces coincident.
///  - [`ConnectorKind::Bolted`] — coaxial clearance holes + flush faces, fastened
///    by a norm screw (a [`StandardPart`] index).
///  - [`ConnectorKind::GearMesh`] — fixed center distance + parallel axes (the
///    existing `connect(mesh, mesh)`); the meshed gear is MEANT to spin.
///  - [`ConnectorKind::Bayonet`] — a coaxial seat locked by a twist through
///    `lock_angle` (the `bayonet(a, b, angle)` connector); fully constrained.
///
/// (`Eq` is not derived: [`ConnectorKind::Bayonet`] carries an `f64` lock angle,
/// which is only `PartialEq` — `ConnectorKind` is never used as a set/map key.)
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ConnectorKind {
    /// A shaft-in-bore / pin: align `b`'s axis onto `a`'s axis. Removes 4 DOF
    /// (2 perpendicular translation + 2 tilt); leaves axial slide + spin.
    Coaxial,
    /// A planar face-to-face contact: make the two faces coincident. Removes 3 DOF
    /// (normal translation + 2 tilt); leaves 2 in-plane translation + spin.
    FaceMate,
    /// Coaxial clearance holes + flush faces, fastened by a norm screw (a
    /// [`StandardPart`] index into [`Design::standard_parts`]). Removes 5 DOF
    /// (coaxial 2T + flush 1T + 2 tilt); leaves spin about the bolt axis (a 2nd
    /// bolt / anti-rotation feature removes that residual spin).
    Bolted { fastener: usize },
    /// A cap screw bearing on an ISO plain washer on its head side.
    BoltedWithWasher { fastener: usize, washer: usize },
    /// A gear mesh: fixed center distance `module*(z1+z2)/2`, parallel axes. The
    /// relative placement is fully pinned EXCEPT the gear's intentional spin, so
    /// it removes 5 DOF and declares the remaining spin (`Rz`) as an intentional
    /// freedom (see [`Connector::default_intended_free`]).
    GearMesh,
    /// A BAYONET joint: a coaxial seat that is LOCKED by a twist through
    /// `lock_angle` radians about the connector axis (the `bayonet(a, b, angle)`
    /// connector). The seating removes the same 5 DOF as [`ConnectorKind::Bolted`]
    /// (`Tx Ty Tz Rx Ry` — a locked bayonet resists axial withdrawal) AND the
    /// twist LOCKS the residual spin `Rz`, so a single bayonet fully constrains the
    /// mated part (removes all 6 DOF; see [`ConnectorKind::removed_dof`]). The
    /// `lock_angle` is validated to `(0, 2π]` where the connector is built.
    Bayonet {
        /// The locking twist about the connector axis, in radians (`(0, 2π]`).
        lock_angle: f64,
    },
    /// An ADHESIVE BOND (`glue(a, b)`): the two located mating faces are made
    /// coincident and bonded, so the joint removes all 6 DOF. The adhesive is a
    /// consumable (reported by the BOM's consumables line, not a counted part).
    Glued,
    /// A FORM-FIT NEST (`nest(pocket, part)`): the part sits in a pocket whose floor
    /// and walls locate it — removing the in-plane translations, all three rotations
    /// and the INTO-pocket direction. The OUT-of-pocket direction (the mate frame's
    /// `+Z`) is NOT held by the nest itself: the no-loose-parts check must PROVE it
    /// blocked by another constrained member ([`crate::retention`]), else the part
    /// is loose (`E0366`).
    Nested,
    /// A PANEL MOUNT (`panel_mount(hole, part)`): a purchased part seated through a
    /// panel hole on its flange and clamped by its OWN panel nut from behind. The
    /// flange + nut clamp the panel (all translations and tilts); the spin about the
    /// part's own axis is held by the nut preload and does not move an
    /// axisymmetric (or keyed) body — so the joint removes all 6 DOF.
    PanelMount,
    /// A RETAINED BALL JOINT (`joint(socket, ball)` over a `ball_joint(...)`'s two
    /// features; `joint` indexes [`Design::joints`]). The ball is held in its socket:
    /// the joint removes the three translations and leaves the three rotations
    /// INTENTIONALLY free (tilt + twist within the operating range) — legitimate only
    /// because [`crate::joint`] PROVES the joint assembleable, retained and free.
    Ball {
        /// Index into [`Design::joints`].
        joint: usize,
    },
    /// A RETAINED HINGE (`joint(barrel, pin)` over a `hinge_joint(...)`'s features).
    /// Removes everything but the rotation about the hinge axis — the joint frame's
    /// `+X` (`Rx`), which is INTENTIONALLY free within the proven range.
    Hinge {
        /// Index into [`Design::joints`].
        joint: usize,
    },
    /// A RIGID SNAP PEG (`joint(socket, peg, lock)` over a `peg_joint(...)`'s features,
    /// W5c): a locked snap ball whose key fins sit in key slots — every translation AND
    /// rotation is held, so it removes all six DOF (proven by [`crate::joint`]).
    Peg {
        /// Index into [`Design::joints`].
        joint: usize,
    },
    /// The LOCK COLLAR of a `snap_locked` ball joint / a peg (W5c): interface `a` is the
    /// joint's placed socket, `b` the placed collar, their frames coincident (the collar
    /// LOCKED). The collar is keyed by the socket's pawls (no spin) and held between its
    /// stop ledges and its detent, so it removes all six DOF.
    Lock {
        /// Index into [`Design::joints`].
        joint: usize,
    },
    /// A RIDE (`ride(track, path, links, phase [, tensioner])`, W6b): link `link` of
    /// ride `ride` (index into [`Design::rides`]) rides the ride's closed track path —
    /// interface `a` is on the track, `b` on the link. The link's pose is SOLVED with the
    /// whole chain (joint centres on the path, one pitch apart, the loop closed by the
    /// tensioner; see [`crate::ride`]), so the connector fixes all six DOF of the link
    /// at the build phase: the travel along the track is the MECHANISM's single
    /// intended freedom (the phase), checked by `datum simulate --motion`.
    Ride {
        /// Index into [`Design::rides`].
        ride: usize,
        /// The link's position in the ride's chain order.
        link: usize,
    },
    /// A PRINTED SCREW in a PRINTED THREAD (`screw(hole, thread)`): interface `a` is the
    /// placed `printed_thread_hole` cutter on the receiving part, `b` the placed
    /// `printed_thread` on the screwed part; their builder frames coincide (the seated
    /// pose, the same helix phase). Tightened, the thread holds by preload: all six DOF.
    /// `screw` indexes [`Design::screws`].
    Screw {
        /// Index into [`Design::screws`].
        screw: usize,
    },
    /// Integral printed web with one bounded angular coordinate.
    Flexure { joint: usize },
    /// A HUB TURNING ON A PIN (`pivot(axle, hub [, lo, hi [, at]])`): the hub's part
    /// turns about the axle frame's `+Z`; everything else is held. The turn is a JOINT
    /// COORDINATE (index into [`Design::mech_joints`]).
    Pivot {
        /// Index into [`Design::mech_joints`].
        joint: usize,
    },
    /// A ROUND SLIDE (`slide(guide, carriage, lo, hi [, at])`): the carriage moves along
    /// the guide frame's `+Z` (the travel is a joint coordinate) and may spin about it
    /// (a round guide in a bore holds no spin — other connectors must).
    Slide {
        /// Index into [`Design::mech_joints`].
        joint: usize,
    },
    /// A KEYED RAIL (`rail(guide, carriage, lo, hi [, at])`): a slide whose profile also
    /// holds the spin (a dovetail, a groove) — only the travel along `+Z` is free.
    Rail {
        /// Index into [`Design::mech_joints`].
        joint: usize,
    },
    /// A KEYED CARRIAGE ALONG A PATH (`rail_along(track, carriage, path, lo, hi [, at])`):
    /// interface `a` is the path frame at the carriage's home arc length on the track
    /// (synthesized), `b` the carriage's; only the travel along the path is free — at
    /// coordinate `u` the carriage's frame is the path frame at `s_h + u`
    /// ([`crate::path_rail`]). In the connector's local frame that is the travel `Tz`.
    PathRail {
        /// Index into [`Design::mech_joints`].
        joint: usize,
    },
    /// SET DOWN, held by gravity (`rest(support, part)`): the part's face lies on the
    /// support face (its `+Z` up): no sinking in, no tilting; it may slide in the plane
    /// and turn about the normal (its in-plane coordinates) unless other connectors
    /// hold it.
    Rest {
        /// Index into [`Design::mech_joints`].
        joint: usize,
    },
    /// REFERENCE geometry fixed to a part (`attach(a, b)`): `b`'s part is environment or
    /// space-claim geometry (`reference(…)` — a plug's room, a placeholder) that moves
    /// with `a`'s part. Rigid; never a mounting step, never in the BOM.
    Attach,
    /// A DOVETAIL (`joint(socket, tail)` over a `dovetail_joint(...)`'s two placed
    /// features; `dovetail` indexes [`Design::dovetails`]). Interface `a` is the socket
    /// cutter on the receiving half, `b` the tail on the other; their builder frames
    /// coincide (the tail seated on the socket's stop ledge). The flanks hold the pull
    /// apart and the slide across (`Tx`, `Ty`), the long contact both tilts and the spin
    /// (`Rx Ry Rz`), the ledge the push further in (`−Z`); the slide back OUT along `+Z`
    /// is free — another connector (a screw, a bolt) must hold it, else the DOF check
    /// leaves the tail half pending a lift-out proof like a nest's ([`crate::retention`]).
    Dovetail {
        /// Index into [`Design::dovetails`].
        dovetail: usize,
    },
}

impl ConnectorKind {
    /// A short, stable name for diagnostics / assembly instructions.
    pub fn name(self) -> &'static str {
        match self {
            ConnectorKind::Coaxial => "coaxial",
            ConnectorKind::FaceMate => "face-mate",
            ConnectorKind::Bolted { .. } | ConnectorKind::BoltedWithWasher { .. } => "bolted",
            ConnectorKind::GearMesh => "gear-mesh",
            ConnectorKind::Bayonet { .. } => "bayonet",
            ConnectorKind::Glued => "adhesive bond",
            ConnectorKind::Nested => "form-fit nest",
            ConnectorKind::PanelMount => "panel mount",
            ConnectorKind::Ball { .. } => "ball joint",
            ConnectorKind::Hinge { .. } => "hinge",
            ConnectorKind::Peg { .. } => "snap peg",
            ConnectorKind::Lock { .. } => "joint lock",
            ConnectorKind::Ride { .. } => "ride",
            ConnectorKind::Screw { .. } => "printed screw",
            ConnectorKind::Pivot { .. } => "pivot",
            ConnectorKind::Flexure { .. } => "flexure_joint",
            ConnectorKind::Slide { .. } => "slide",
            ConnectorKind::Rail { .. } => "rail",
            ConnectorKind::PathRail { .. } => "rail_along",
            ConnectorKind::Rest { .. } => "rest",
            ConnectorKind::Attach => "attached reference",
            ConnectorKind::Dovetail { .. } => "dovetail",
        }
    }

    /// The MECHANISM joint this connector realizes (index into [`Design::mech_joints`]):
    /// a `pivot`, `slide`, `rail` or `rest`, each with its own joint coordinates.
    pub fn mech_joint(self) -> Option<usize> {
        match self {
            ConnectorKind::Pivot { joint }
            | ConnectorKind::Flexure { joint }
            | ConnectorKind::Slide { joint }
            | ConnectorKind::Rail { joint }
            | ConnectorKind::PathRail { joint }
            | ConnectorKind::Rest { joint } => Some(joint),
            _ => None,
        }
    }

    /// The printed-screw record this connector realizes (index into [`Design::screws`]).
    pub fn screw(self) -> Option<usize> {
        match self {
            ConnectorKind::Screw { screw } => Some(screw),
            _ => None,
        }
    }

    /// The ride this connector places a link of (`(ride, link)`), if it is one.
    pub fn ride(self) -> Option<(usize, usize)> {
        match self {
            ConnectorKind::Ride { ride, link } => Some((ride, link)),
            _ => None,
        }
    }

    /// The retained joint this connector realizes (index into [`Design::joints`]).
    pub fn joint(self) -> Option<usize> {
        match self {
            ConnectorKind::Ball { joint }
            | ConnectorKind::Hinge { joint }
            | ConnectorKind::Peg { joint } => Some(joint),
            _ => None,
        }
    }

    /// The retained joint whose LOCK collar this connector places (W5c).
    pub fn lock(self) -> Option<usize> {
        match self {
            ConnectorKind::Lock { joint } => Some(joint),
            _ => None,
        }
    }

    /// The set of rigid-body DOF this kind REMOVES, in the connector's local frame
    /// (`+Z` = the connector's principal axis). This is the per-mate DOF tally the
    /// no-loose-parts check aggregates — an engineering approximation, not screw
    /// theory (see the module DOF note).
    ///
    /// | kind      | removes                 | leaves                       |
    /// |-----------|-------------------------|------------------------------|
    /// | coaxial   | Tx Ty Rx Ry             | Tz (slide), Rz (spin)        |
    /// | face-mate | Tz Rx Ry                | Tx Ty (in-plane), Rz (spin)  |
    /// | bolted    | Tx Ty Tz Rx Ry          | Rz (spin about the bolt)     |
    /// | gear-mesh | Tx Ty Tz Rx Ry          | Rz (spin — INTENTIONAL)      |
    /// | bayonet   | Tx Ty Tz Rx Ry Rz       | — (fully locked by the twist)|
    /// | glued     | Tx Ty Tz Rx Ry Rz       | — (bonded)                   |
    /// | nested    | Tx Ty Rx Ry Rz          | Tz OUT of the pocket — must be PROVEN retained |
    /// | panel     | Tx Ty Tz Rx Ry Rz       | — (flange + panel nut clamp) |
    /// | ball      | Tx Ty Tz                | Rx Ry Rz — INTENTIONAL (proven retained) |
    /// | hinge     | Tx Ty Tz Ry Rz          | Rx — INTENTIONAL (proven retained)   |
    /// | screw     | Tx Ty Tz Rx Ry Rz       | — (tightened thread)         |
    /// | pivot     | Tx Ty Tz Rx Ry          | Rz — the turn (axial hold PROVEN)    |
    /// | slide     | Tx Ty Rx Ry             | Tz — the travel; Rz spin (held by others) |
    /// | rail      | Tx Ty Rx Ry Rz          | Tz — the travel              |
    /// | rest      | Tz Rx Ry                | Tx Ty Rz — set down, in-plane |
    /// | dovetail  | Tx Ty Rx Ry Rz          | Tz OUT along the slide — another connector must hold it |
    pub fn removed_dof(self) -> DofSet {
        match self {
            ConnectorKind::Coaxial => DofSet::from_slice(&[Dof::Tx, Dof::Ty, Dof::Rx, Dof::Ry]),
            ConnectorKind::FaceMate => DofSet::from_slice(&[Dof::Tz, Dof::Rx, Dof::Ry]),
            ConnectorKind::Bolted { .. }
            | ConnectorKind::BoltedWithWasher { .. }
            | ConnectorKind::GearMesh => {
                DofSet::from_slice(&[Dof::Tx, Dof::Ty, Dof::Tz, Dof::Rx, Dof::Ry])
            }
            // A bayonet seats like a bolt (Tx Ty Tz Rx Ry) AND its twist LOCKS the
            // residual spin Rz — so it removes all 6 DOF (fully constrained). Unlike
            // a single bolt (which leaves Rz free and is flagged loose), one locked
            // bayonet is enough to fully locate the mated part.
            ConnectorKind::Bayonet { .. } => {
                DofSet::from_slice(&[Dof::Tx, Dof::Ty, Dof::Tz, Dof::Rx, Dof::Ry, Dof::Rz])
            }
            // A bond and a clamped panel mount hold the part in every direction; a ride
            // poses its link completely (the chain's travel is the mechanism's phase); a
            // snap peg and a joint's lock collar are held in every direction (W5c).
            ConnectorKind::Glued
            | ConnectorKind::PanelMount
            | ConnectorKind::Ride { .. }
            | ConnectorKind::Peg { .. }
            | ConnectorKind::Lock { .. } => DofSet::ALL,
            // A nest locates the part (in-plane, tilt, spin, and pressing INTO the
            // pocket) but does NOT hold it against lifting OUT: Tz stays free here
            // and the retention proof decides it.
            ConnectorKind::Nested => {
                DofSet::from_slice(&[Dof::Tx, Dof::Ty, Dof::Rx, Dof::Ry, Dof::Rz])
            }
            // A retained ball holds the ball centre: the three translations.
            ConnectorKind::Ball { .. } => DofSet::from_slice(&[Dof::Tx, Dof::Ty, Dof::Tz]),
            // A retained hinge holds everything but the turn about its axis (+X).
            ConnectorKind::Hinge { .. } => {
                DofSet::from_slice(&[Dof::Tx, Dof::Ty, Dof::Tz, Dof::Ry, Dof::Rz])
            }
            // A tightened printed thread holds the screwed part completely; an attached
            // reference moves with its part.
            ConnectorKind::Screw { .. } | ConnectorKind::Attach => DofSet::ALL,
            // A pivot holds the hub on its axis (the axial hold is a retention claim the
            // geometry must prove, `crate::retention`); the turn about +Z is free.
            ConnectorKind::Pivot { .. } | ConnectorKind::Flexure { .. } => {
                DofSet::from_slice(&[Dof::Tx, Dof::Ty, Dof::Tz, Dof::Rx, Dof::Ry])
            }
            // A round slide holds the carriage on the axis; travel and spin stay free.
            ConnectorKind::Slide { .. } => {
                DofSet::from_slice(&[Dof::Tx, Dof::Ty, Dof::Rx, Dof::Ry])
            }
            // A keyed rail also holds the spin; a rail along a path the same, in the path
            // frame at its pose (its travel is the path's tangent there).
            ConnectorKind::Rail { .. } | ConnectorKind::PathRail { .. } => {
                DofSet::from_slice(&[Dof::Tx, Dof::Ty, Dof::Rx, Dof::Ry, Dof::Rz])
            }
            // A rest holds the part ON its support: no sinking, no tilt.
            ConnectorKind::Rest { .. } => DofSet::from_slice(&[Dof::Tz, Dof::Rx, Dof::Ry]),
            // A dovetail holds everything but the slide back out along its axis (+Z):
            // that is another connector's job, or a lift-out claim (like a nest's).
            ConnectorKind::Dovetail { .. } => {
                DofSet::from_slice(&[Dof::Tx, Dof::Ty, Dof::Rx, Dof::Ry, Dof::Rz])
            }
        }
    }
}

/// A CONNECTOR joins two parts by relating their MOUNTING INTERFACES / datums and
/// imposes a geometric constraint that removes degrees of freedom. It is the
/// positioning primitive: the solver derives one part's frame from the other's
/// through the connector, and the no-loose-parts check tallies the DOF it removes.
///
/// The two joined interfaces are named by their index into [`Design::interfaces`]
/// — the SAME interface arena `provide(...)`/`connect(...)` already populate — so a
/// connector reuses the existing mounting-interface machinery rather than inventing
/// a parallel one. (A [`Connection`] still records the same pairing for the static
/// signature/fit checks of M0/M2; a [`Connector`] is its POSITIONING counterpart,
/// classified by kind.)
#[derive(Clone, Debug, PartialEq)]
pub struct Connector {
    /// The kind of connector (and the closed-form constraint it imposes).
    pub kind: ConnectorKind,
    /// The first joined interface, by index into [`Design::interfaces`].
    pub a: usize,
    /// The second joined interface, by index into [`Design::interfaces`].
    pub b: usize,
    /// The DOF (in the connector's local frame) that the user has declared
    /// INTENTIONALLY free — DOF the part is MEANT to retain (e.g. a meshed gear's
    /// spin, a bearing inner race's spin). The no-loose-parts check subtracts these
    /// from a part's residual free DOF so an intentional freedom is never flagged
    /// "loose". Defaults per kind (see [`Connector::default_intended_free`]).
    pub intended_free: DofSet,
    /// An EXPLICIT center-distance override (mm) for a gear mesh, set by an optional
    /// 3rd argument to `connect(...)`. `None` uses the nominal meshing distance
    /// `m·(z1+z2)/2`. A non-nominal value places the gears apart (positive clearance)
    /// or closer (interference) — used to exercise the clearance/interference/collision
    /// checks with REAL toothed gears (which, at the nominal distance, simply mesh).
    pub cd_override: Option<f64>,
    /// The part's own PANEL NUT for a `panel_mount(hole, part, nut)` (the optional 3rd
    /// argument); `None` for every other connector and for a 2-argument panel mount.
    /// The nut is not an assembly member: it is placed coaxially under the panel
    /// (like a bolted fastener's envelope), exported as its own named solid,
    /// collision-checked against the members, and kept out of the insertion sweep.
    pub panel_nut: Option<PanelNut>,
    /// The source span of the call that created this connector (`connect`/`bolt`).
    pub span: Span,
}

/// What a panel nut is made of (see [`PanelNut`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum NutRef {
    /// A purchased norm nut (`hex_nut(M…)`), by index into [`Design::standard_parts`];
    /// lowered as its simplified envelope.
    Standard(usize),
    /// A custom nut solid (modelled coaxial with its local `+Z`), by its [`ShapeId`].
    Solid(ShapeId),
}

/// The panel nut of a `panel_mount(hole, part, nut)`: what it is, and the PANEL
/// THICKNESS it clamps (mm, from the `t: Length` field of the hole's — else the
/// part's — interface signature). The nut sits coaxially on the panel's far side:
/// its top (local max `Z`) on the plane `−panel_t` of the hole's mate frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PanelNut {
    pub nut: NutRef,
    pub panel_t: f64,
}

impl Connector {
    /// The DOF a connector kind leaves INTENTIONALLY free BY DEFAULT. Only a gear
    /// mesh defaults to an intentional freedom (its spin `Rz`): a meshed gear is
    /// MEANT to rotate, so a correctly-meshed gear is never flagged loose for its
    /// spin. Every other kind defaults to no intentional freedom (its residual,
    /// if any, IS a looseness to flag) — a rotating shaft/bearing seat declares its
    /// spin explicitly.
    pub fn default_intended_free(kind: ConnectorKind) -> DofSet {
        match kind {
            ConnectorKind::GearMesh => DofSet::from_slice(&[Dof::Rz]),
            // A retained joint's rotations are its PURPOSE — free on purpose, and only
            // because the joint proofs show the parts cannot come apart.
            ConnectorKind::Ball { .. } => DofSet::from_slice(&[Dof::Rx, Dof::Ry, Dof::Rz]),
            ConnectorKind::Hinge { .. } => DofSet::from_slice(&[Dof::Rx]),
            // A mechanism joint's coordinates are its purpose: the pivot's turn, the
            // travel of a slide / rail (NOT a round slide's spin), a rest's in-plane
            // freedom (set down — reported as such, not loose).
            ConnectorKind::Pivot { .. } | ConnectorKind::Flexure { .. } => {
                DofSet::from_slice(&[Dof::Rz])
            }
            ConnectorKind::Slide { .. }
            | ConnectorKind::Rail { .. }
            | ConnectorKind::PathRail { .. } => DofSet::from_slice(&[Dof::Tz]),
            ConnectorKind::Rest { .. } => DofSet::from_slice(&[Dof::Tx, Dof::Ty, Dof::Rz]),
            // A bayonet's spin is LOCKED by the twist, not an intended freedom — so,
            // like every non-gear kind, it declares nothing intentionally free.
            ConnectorKind::Coaxial
            | ConnectorKind::FaceMate
            | ConnectorKind::Bolted { .. }
            | ConnectorKind::BoltedWithWasher { .. }
            | ConnectorKind::Bayonet { .. }
            | ConnectorKind::Glued
            | ConnectorKind::Nested
            | ConnectorKind::PanelMount
            | ConnectorKind::Ride { .. }
            | ConnectorKind::Peg { .. }
            | ConnectorKind::Lock { .. }
            | ConnectorKind::Screw { .. }
            | ConnectorKind::Attach
            | ConnectorKind::Dovetail { .. } => DofSet::EMPTY,
        }
    }

    /// Construct a connector of `kind` joining interfaces `a` and `b`, with the
    /// per-kind default intentional freedom.
    pub fn new(kind: ConnectorKind, a: usize, b: usize, span: Span) -> Connector {
        Connector {
            kind,
            a,
            b,
            intended_free: Connector::default_intended_free(kind),
            cd_override: None,
            panel_nut: None,
            span,
        }
    }

    /// Attach a panel mount's own nut (builder style).
    pub fn with_panel_nut(mut self, nut: Option<PanelNut>) -> Connector {
        self.panel_nut = nut;
        self
    }

    /// Set an explicit gear-mesh center-distance override (builder style).
    pub fn with_cd_override(mut self, cd: Option<f64>) -> Connector {
        self.cd_override = cd;
        self
    }

    /// Classify the POSITIONING connector kind implied by the two joined interface
    /// SIGNATURES — so the generalized `connect(...)` (M0's signature-pairing
    /// operator) ALSO yields a positioning connector with no new syntax:
    ///
    ///  - two `GearMesh` signatures        → [`ConnectorKind::GearMesh`];
    ///  - a `Bore`/`Shaft` press-fit pair  → [`ConnectorKind::Coaxial`] (a shaft in
    ///    a bore is coaxial — the canonical shaft-in-bore mate);
    ///  - anything else (two generic faces) → [`ConnectorKind::FaceMate`] (a planar
    ///    contact is the conservative default for an un-typed face pairing).
    ///
    /// A [`ConnectorKind::Bolted`] connector is NOT derivable from signatures alone
    /// — it consumes a norm screw — so it is created by the dedicated `bolt(...)`
    /// hook, never by this classifier.
    pub fn classify(a_sig: &Signature, b_sig: &Signature) -> ConnectorKind {
        match (a_sig, b_sig) {
            (Signature::GearMesh { .. }, Signature::GearMesh { .. }) => ConnectorKind::GearMesh,
            // A press-fit (Bore↔Shaft, or two seats carrying a fit symbol) is a
            // coaxial shaft-in-bore mate.
            (l, r) if l.fit_symbol().is_some() && r.fit_symbol().is_some() => {
                ConnectorKind::Coaxial
            }
            // A bare bore/shaft (one side carries a fit) is still coaxial.
            (l, r) if l.fit_symbol().is_some() || r.fit_symbol().is_some() => {
                ConnectorKind::Coaxial
            }
            // Otherwise a planar face contact.
            _ => ConnectorKind::FaceMate,
        }
    }

    /// The DOF this connector removes (delegates to its [`ConnectorKind`]).
    pub fn removed_dof(&self) -> DofSet {
        self.kind.removed_dof()
    }

    /// The washer underneath the head of a cap screw, when requested.
    pub fn washer(&self) -> Option<usize> {
        match self.kind {
            ConnectorKind::BoltedWithWasher { washer, .. } => Some(washer),
            _ => None,
        }
    }

    /// Nominal axial stack added beneath this fastener's head.
    pub fn washer_thickness(&self, design: &Design) -> f64 {
        self.washer()
            .and_then(|idx| design.standard_parts.get(idx))
            .and_then(|p| p.dimensions.get("thickness"))
            .map_or(0.0, |q| q.value)
    }

    /// The fastener (standard-part index) this connector uses, if it is a
    /// [`ConnectorKind::Bolted`]; `None` otherwise.
    pub fn fastener(&self) -> Option<usize> {
        match self.kind {
            ConnectorKind::Bolted { fastener }
            | ConnectorKind::BoltedWithWasher { fastener, .. } => Some(fastener),
            _ => None,
        }
    }
}

/// Which side of a printed thread a [`ThreadFeature`] is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ThreadKind {
    /// `printed_thread(d, p, length)` — the external thread of a screw.
    Screw,
    /// `printed_thread_hole(d, p, depth)` — the cutter of a threaded hole.
    Hole,
}

/// A printed metric thread feature as its builder made it: along `+Z` from its entry at
/// `z = 0` (the screw's thread start / the hole's entry face) to `length` (the screw's
/// thread length / the hole's depth). Placed with `move` / `rotate`, the builder frame is
/// carried with it; `screw(hole, thread)` makes the two placed frames coincide.
#[derive(Clone, PartialEq)]
pub struct ThreadFeature {
    pub kind: ThreadKind,
    /// Nominal (ISO) diameter, mm.
    pub d: f64,
    /// Pitch, mm.
    pub pitch: f64,
    /// Thread length (screw) or hole depth (hole), mm.
    pub length: f64,
    /// The flank-gap change against the tested thread, mm (the optional 4th argument; 0 =
    /// the tested thread, positive looser): `printed_thread::radii_with`. Rendered by
    /// `Debug` only when non-zero (the golden IR dumps are unchanged).
    pub clearance: f64,
    /// What the clearance is measured against (`printed_thread::Basis`): datum's tested
    /// thread (every existing call), or the ISO 68-1 basic thread (`printed_thread_iso`, a
    /// printer calibrated on the ISO basis). Rendered by `Debug` only when ISO.
    pub basis: crate::printed_thread::Basis,
    /// The builder's result (the unplaced feature).
    pub shape: ShapeId,
    /// The call site.
    pub span: Span,
}

impl std::fmt::Debug for ThreadFeature {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let mut d = f.debug_struct("ThreadFeature");
        d.field("kind", &self.kind)
            .field("d", &self.d)
            .field("pitch", &self.pitch)
            .field("length", &self.length);
        if self.clearance != 0.0 {
            d.field("clearance", &self.clearance);
        }
        if self.basis != crate::printed_thread::Basis::Pretuned {
            d.field("basis", &self.basis);
        }
        d.field("shape", &self.shape)
            .field("span", &self.span)
            .finish()
    }
}

/// Which part of a `screw` TURNS (its final angle is not controlled, so the assembly views
/// turn it: its turn envelope / core): `screw(hole, thread, turning(…))`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ScrewTurning {
    /// The thread's part (a screw turned into a hole) — also the undeclared default.
    Thread,
    /// The hole's part (a nut turned onto a fixed stud): `turning(hole)`.
    Hole,
    /// Either may turn: both are turned (`turning(hole, thread)`).
    Both,
}

impl ScrewTurning {
    /// Whether the thread's part turns.
    pub fn thread(self) -> bool {
        self != ScrewTurning::Hole
    }

    /// Whether the hole's part turns.
    pub fn hole(self) -> bool {
        self != ScrewTurning::Thread
    }
}

/// One `screw(hole, thread)` connection: the two traced thread features and the engaged
/// length the kernel-free proof computed.
#[derive(Clone, Debug, PartialEq)]
pub struct ScrewSpec {
    /// Index of the hole feature in [`Design::threads`].
    pub hole: usize,
    /// Index of the screw-thread feature in [`Design::threads`].
    pub thread: usize,
    /// The placed hole cutter (the operand).
    pub hole_shape: ShapeId,
    /// The placed screw thread (the operand).
    pub thread_shape: ShapeId,
    /// Engaged thread length `min(length, depth)`, mm.
    pub engaged: f64,
    /// The part(s) that turn as DECLARED (`turning(…)`); `None`: not declared — the
    /// thread's part turns ([`ScrewSpec::turns`]).
    pub turning: Option<ScrewTurning>,
    pub span: Span,
}

impl ScrewSpec {
    /// The part(s) that turn: as declared, else the thread's.
    pub fn turns(&self) -> ScrewTurning {
        self.turning.unwrap_or(ScrewTurning::Thread)
    }
}

/// The kind of a [`MechJoint`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MechKind {
    Pivot,
    Flexure {
        site: crate::spring::SpringSiteId,
    },
    Slide,
    Rail,
    /// `rail_along`: index into [`Design::path_rails`].
    PathRail {
        rail: usize,
    },
    Rest,
}

impl MechKind {
    pub fn is_angular(self) -> bool {
        matches!(self, Self::Pivot | Self::Flexure { .. })
    }

    /// The source form (`pivot`, `slide`, …).
    pub fn form(self) -> &'static str {
        match self {
            MechKind::Pivot => "pivot",
            MechKind::Flexure { .. } => "flexure_joint",
            MechKind::Slide => "slide",
            MechKind::Rail => "rail",
            MechKind::PathRail { .. } => "rail_along",
            MechKind::Rest => "rest",
        }
    }
}

/// A MECHANISM joint (`pivot` / `slide` / `rail` / `rest`): its declared range and its
/// pose. Coordinate `0` is the MODELED pose (the two mate frames coincide). A pivot's
/// coordinate is the hub's turn about the axle's `+Z` (radians); a slide's / rail's the
/// carriage's travel along the guide's `+Z` (mm); a rest has three in-plane coordinates
/// and no range.
#[derive(Clone, Debug, PartialEq)]
pub struct MechJoint {
    pub kind: MechKind,
    /// The declared range `(lo, hi)` (radians for a pivot, mm otherwise); `None` = free
    /// (a pivot without a range turns freely; a rest is never ranged).
    pub range: Option<(f64, f64)>,
    /// The pose (`at`): the coordinate this build is placed at — a DRIVER of the
    /// mechanism. `None` = solved in a loop, else the modeled pose `0` (or `lo` when `0`
    /// lies outside the range — rejected, `E0773`).
    pub at: Option<f64>,
    /// Bore and pin diameters read from the two locators, when both trace to cylinders
    /// (mm): `(outer member, inner member)` = (hub / carriage bore, axle / guide).
    pub fit: Option<(f64, f64)>,
    pub span: Span,
}

/// A stable index into [`Design::parts`]. Newtyped so it cannot be confused with a
/// [`ShapeId`] (a geometry node) or any other index. Assigned in deterministic
/// evaluation order.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct PartId(pub usize);

/// What a [`Part`] is made of. A part is EITHER a single solid (a `Solid` cast to a
/// part), a purchased norm part, OR a hierarchy of sub-parts joined by connectors.
#[derive(Clone, Debug, PartialEq)]
pub enum PartKind {
    /// A leaf MADE part: a single solid b-rep, by its [`ShapeId`]. (A `Solid` is
    /// castable to a `Part` — this is that cast.)
    Solid(ShapeId),
    /// A leaf PURCHASED part: a norm-referenced [`StandardPart`], by its index into
    /// [`Design::standard_parts`]. It carries an envelope (collision) + mounting
    /// interfaces, not a fabrication model — so a fastener/bearing is a first-class
    /// part in the connector graph.
    Standard(usize),
    /// An ASSEMBLY: sub-parts (by [`PartId`]) joined by connectors (by index into
    /// [`Design::connectors`]). The positioning solver propagates frames from the
    /// ground sub-part outward through these connectors.
    Assembly {
        /// The sub-parts of this assembly, in deterministic (insertion) order.
        children: Vec<PartId>,
        /// The connectors joining the sub-parts, by index into
        /// [`Design::connectors`].
        connectors: Vec<usize>,
    },
}

/// A PART: either a single solid (castable from `Solid`), a purchased norm part, or
/// a hierarchy of sub-parts joined by [`Connector`]s. Positions are DERIVED from
/// the connector graph (never stated absolutely); one part is the ground/root and
/// every other is placed relative through connectors (the positioning solver, a
/// later M4 stage). A part may carry an optional fabrication [`Process`] override;
/// `None` means the default process (full main()-default wiring is a v2 concern).
#[derive(Clone, Debug, PartialEq)]
pub struct Part {
    /// This part's stable id (its index into [`Design::parts`]).
    pub id: PartId,
    /// What the part is made of (a leaf solid / norm part, or an assembly).
    pub kind: PartKind,
    /// The fabrication process override for this part, or `None` for the default.
    /// A [`PartKind::Standard`] part is inherently purchased; for a made part this
    /// is an optional per-part override (`null = default process`).
    pub process: Option<Process>,
    /// The source span of the construct that produced this part (for diagnostics).
    pub span: Span,
}

impl Part {
    /// Whether this part is a leaf (a single solid or a purchased norm part) rather
    /// than an assembly of sub-parts.
    pub fn is_leaf(&self) -> bool {
        !matches!(self.kind, PartKind::Assembly { .. })
    }

    /// The sub-parts of this part, if it is an assembly (else empty).
    pub fn children(&self) -> &[PartId] {
        match &self.kind {
            PartKind::Assembly { children, .. } => children,
            _ => &[],
        }
    }

    /// The connectors joining this part's sub-parts, if it is an assembly (else
    /// empty). Indices into [`Design::connectors`].
    pub fn connectors(&self) -> &[usize] {
        match &self.kind {
            PartKind::Assembly { connectors, .. } => connectors,
            _ => &[],
        }
    }
}

/// A statically-evaluated `require(pred)` recorded by the evaluator. The
/// predicate is a compile-time constant; the checker rejects the design (with a
/// localized error) if `holds` is `false`.
#[derive(Clone, Debug, PartialEq)]
pub struct Requirement {
    /// Whether the predicate evaluated to `true`.
    pub holds: bool,
    /// A human-readable rendering of the predicate (e.g. "teeth >= 8").
    pub description: String,
    /// The source span of the predicate expression (for localized rejection).
    pub span: Span,
}

/// A statically-discharged `ensure(pred)` recorded by the evaluator. Both sides
/// were compile-time-known dimensioned values, so the predicate was checked with
/// `approx_eq` (never exact float `==`). The checker reports a localized failure
/// if `holds` is `false`.
#[derive(Clone, Debug, PartialEq)]
pub struct Ensure {
    /// Whether the predicate held (tolerance-band equality / comparison).
    pub holds: bool,
    /// A human-readable rendering of the predicate.
    pub description: String,
    /// The source span of the predicate expression.
    pub span: Span,
}

/// A deferred obligation recorded by `obligation(pred, target)`. In M0 these are
/// GENERATED but NOT discharged (no geometry). Milestone 2 (the discharge engine,
/// [`crate::discharge`]) builds the geometry, MEASURES it, and reports pass/fail.
/// The compiler reports how many are deferred to post-build.
#[derive(Clone, Debug, PartialEq)]
pub struct Obligation {
    /// A human-readable description of the predicate
    /// (e.g. "clearance(g1, g2) >= 0.2mm").
    pub description: String,
    /// The named target this obligation is checked against (e.g. "fdm").
    pub target: String,
    /// A structured, machine-dischargeable form of the predicate, when the
    /// evaluator could recognize it (a `clearance`/`interference` comparison over
    /// two parts). `None` for a predicate the evaluator could not normalize — the
    /// M2 discharge engine then reports it as *indeterminate* (an unsupported
    /// predicate kind), never a silent pass.
    pub predicate: Option<ObligationPredicate>,
    /// The source span of the `obligation(...)` call.
    pub span: Span,
}

/// A normalized, machine-dischargeable obligation predicate.
///
/// The evaluator recognizes obligation predicates of the shape
/// `metric(a, b) <op> threshold` where `metric` is a geometric measurement
/// (`clearance` or `interference`) over two parts, `<op>` is a comparison, and
/// `threshold` is a compile-time-known dimensioned value. Anything else is left
/// `None` on the [`Obligation`] (an unsupported predicate => indeterminate).
///
/// The two parts are named by their [`ShapeId`]s, resolved at `obligation(...)`
/// time, so the discharge engine can build and measure exactly the referenced
/// geometry.
#[derive(Clone, PartialEq)]
pub struct ObligationPredicate {
    /// Which measurement discharges this predicate.
    pub metric: Metric,
    /// The first referenced part.
    pub a: ShapeId,
    /// The second referenced part.
    pub b: ShapeId,
    /// The comparison operator relating the measured value to the threshold.
    pub op: CompareOp,
    /// The threshold the measurement is compared against (a compile-time-known
    /// dimensioned value, e.g. `0.2mm`).
    pub threshold: Quantity,
    /// The source span of the predicate expression (for a localized caret).
    pub span: Span,
    /// A FEM COMPARISON: the threshold is `scale ×` ANOTHER FEM measurement
    /// (`max_deflection(split, c) <= 1.2 * max_deflection(whole, d)`), measured at
    /// discharge; `threshold` then holds `scale` (dimensionless). `None` for a
    /// constant threshold.
    pub reference: Option<FemReference>,
}

// (By hand: `reference` is shown only when set, so every dump of a design without a
// FEM comparison is unchanged.)
impl std::fmt::Debug for ObligationPredicate {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let mut d = f.debug_struct("ObligationPredicate");
        d.field("metric", &self.metric)
            .field("a", &self.a)
            .field("b", &self.b)
            .field("op", &self.op)
            .field("threshold", &self.threshold)
            .field("span", &self.span);
        if let Some(r) = &self.reference {
            d.field("reference", r);
        }
        d.finish()
    }
}

/// The other side of a FEM comparison ([`ObligationPredicate::reference`]): the same
/// metric of another part / load case, scaled.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FemReference {
    /// The reference measurement (`MaxDeflection(case)`).
    pub metric: Metric,
    /// The reference part (the case's own part).
    pub part: ShapeId,
    /// The factor, `> 0`.
    pub scale: f64,
}

/// A geometric measurement an obligation can be discharged by. Each maps to one
/// [`crate::geom::GeometryBackend`] measurement primitive.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Metric {
    /// `clearance(a, b)` — the minimal surface-to-surface distance (mm) between
    /// two solids; `0` when they touch or overlap. Measured by
    /// [`crate::geom::GeometryBackend::distance`].
    Clearance,
    /// `interference(a, b)` — the volume (mm³) of the boolean intersection of two
    /// solids; `0` when they do not interpenetrate. Measured by
    /// [`crate::geom::GeometryBackend::common_volume`].
    Interference,
    /// `interference(x)` — the total volume (mm³) that the distinct SOLIDS of `x`
    /// share with one another, pair by pair (a touching contact is no overlap):
    /// `interference(machine) <= 0.0` proves no two parts of an assembled layout
    /// interpenetrate. Measured by
    /// [`crate::geom::GeometryBackend::interference_within`]; a single-shape predicate
    /// (`a` and `b` are both `x`). A failing report names the overlapping pairs.
    InterferenceWithin,
    /// `safety_factor(part, case)` (W4b) — the governing FEM safety factor
    /// (dimensionless) of `part` under the load case, measured by
    /// [`crate::geom::GeometryBackend::structural`]. A SINGLE-PART predicate: the
    /// predicate's `a` and `b` are both the part.
    SafetyFactor(FemCaseId),
    /// `max_deflection(part, case)` (W4b) — the largest FEM displacement magnitude (mm)
    /// of `part` under the load case. A single-part predicate like
    /// [`Metric::SafetyFactor`].
    MaxDeflection(FemCaseId),
    /// `joint_gap(assembly, case)` — the largest OPENING (mm) of faces that touch in
    /// the design, over every interface of an ASSEMBLY load case (contact model; a tied
    /// interface never opens). Single-part like [`Metric::SafetyFactor`].
    JointGap(FemCaseId),
    /// `volume(part)` (B14) — the exact kernel volume (mm³) of the part: the sum over its
    /// leaf members ([`crate::geom::GeometryBackend::volume`], each lowered on its own), less
    /// what the solids of ONE part share, which counts once
    /// ([`crate::geom::GeometryBackend::volume_overlaps`]). The members of a `union` are one
    /// part, those of an `assembly` are parts of their own. A range where that is not known
    /// exactly (LANGUAGE.md §8.2). A single-part predicate: `a` and `b` are both the part.
    Volume,
    /// `mass(part)` (B14) — Σ density × volume (t) over the part's leaf members, each with
    /// its RESOLVED material (none is `E0709`), what they share counted once as in
    /// [`Metric::Volume`] (by the lightest and the heaviest material there). The SOLID mass:
    /// an upper bound for an FDM part printed with sparse infill. Single-part.
    Mass,
    /// `weight(part)` (B14) — the mass times standard gravity
    /// ([`crate::units::STANDARD_GRAVITY`]), in N. Single-part, like [`Metric::Volume`].
    Weight,
    /// `spring_force(site)` — axial load magnitude at each applicable emitted pose.
    /// The predicate's `a` and `b` identify the seats' provided shapes.
    SpringForce(crate::spring::SpringSiteId),
    /// Measured magnitude of a torsional element’s elastic moment.
    SpringTorque(crate::spring::SpringSiteId),
    /// Compressive normal reaction of an emitted stop.
    StopReaction(crate::spring_statics::StopSiteId),
    /// Signed force holding an axial driver, identified by its two interface IDs.
    DriveForce(usize, usize),
    /// Signed torque holding a pivot driver, identified by its two interface IDs.
    DriveTorque(usize, usize),
}

impl Metric {
    /// The source name of this metric, for diagnostics.
    pub fn name(self) -> &'static str {
        match self {
            Metric::Clearance => "clearance",
            Metric::Interference | Metric::InterferenceWithin => "interference",
            Metric::SafetyFactor(_) => "safety factor",
            Metric::MaxDeflection(_) => "max deflection",
            Metric::JointGap(_) => "joint gap",
            Metric::Volume => "volume",
            Metric::Mass => "mass",
            Metric::Weight => "weight",
            Metric::SpringForce(_) => "spring force",
            Metric::SpringTorque(_) => "spring torque",
            Metric::StopReaction(_) => "stop reaction",
            Metric::DriveForce(..) => "drive force",
            Metric::DriveTorque(..) => "drive torque",
        }
    }

    /// Whether this is a PHYSICAL-PROPERTY metric (`volume` / `mass` / `weight`, B14):
    /// a single-part measurement of each leaf member lowered on its own.
    pub fn is_physical(self) -> bool {
        matches!(self, Metric::Volume | Metric::Mass | Metric::Weight)
    }

    /// The canonical unit of this metric's measured value (mm for a distance,
    /// mm³ for a volume, nothing for a safety factor), for human-readable reports.
    pub fn unit(self) -> &'static str {
        match self {
            Metric::Clearance | Metric::MaxDeflection(_) | Metric::JointGap(_) => "mm",
            Metric::Interference | Metric::InterferenceWithin | Metric::Volume => "mm³",
            Metric::SafetyFactor(_) => "",
            Metric::Mass => "t",
            Metric::Weight
            | Metric::SpringForce(_)
            | Metric::StopReaction(_)
            | Metric::DriveForce(..) => "N",
            Metric::DriveTorque(..) | Metric::SpringTorque(_) => "N·mm",
        }
    }

    /// The FEM load case a structural metric is measured under (`None` for the
    /// geometric metrics) — what makes an obligation a FEM obligation (decision D5:
    /// discharged only by `datum simulate` and `--fem`).
    pub fn fem_case(self) -> Option<FemCaseId> {
        match self {
            Metric::SafetyFactor(c) | Metric::MaxDeflection(c) | Metric::JointGap(c) => Some(c),
            Metric::Clearance
            | Metric::Interference
            | Metric::InterferenceWithin
            | Metric::Volume
            | Metric::Mass
            | Metric::Weight
            | Metric::SpringForce(_)
            | Metric::SpringTorque(_)
            | Metric::StopReaction(_)
            | Metric::DriveForce(..)
            | Metric::DriveTorque(..) => None,
        }
    }
}

/// A RIDE (W6b): `ride(track, path, links, phase [, tensioner])` — a CLOSED chain of
/// links riding a closed point path. Plain data recorded by the evaluator; the
/// assembly walk ([`crate::ride`], [`crate::assembly::solve`]) solves the poses.
#[derive(Clone, Debug, PartialEq)]
pub struct RideSpec {
    /// The solid whose MODELLING frame the path's points are in: the track (or a
    /// feature of it — a channel cutter, a rail), inside one assembly member.
    pub track: ShapeId,
    /// The route: a CLOSED point path (index into [`Design::paths`]) — the line the
    /// links' JOINT CENTRES ride on.
    pub path: PathId,
    /// The links in chain order (the direction of travel: increasing arc length).
    pub links: Vec<ShapeId>,
    /// The build phase (mm): the arc length along the path, from its first point, of
    /// link 0's REAR joint centre (the joint it shares with the last link).
    pub phase: f64,
    /// The tensioner that closes the loop (`None` = the loop must close on the bare
    /// path at every phase).
    pub tensioner: Option<RideTensioner>,
    /// The WHEELS the chain turns (sprockets, idler rollers): each rotates about its axis
    /// with the chain passing it (`wheel(part, center, axis, pitch_radius)`).
    pub wheels: Vec<RideWheel>,
    /// How the open chain gets INTO the track before its closing snap
    /// ([`crate::ride_assembly`]): laid in from above (the default), dropped in along a
    /// declared direction, or threaded along the path from an entry.
    pub assembly: RideAssembly,
    /// The track-side interface (index into [`Design::interfaces`]).
    pub track_interface: usize,
    /// The `ride(...)` call.
    pub span: Span,
}

/// How a ride's open chain gets into its track (W6b, [`crate::ride_assembly`]). Before
/// that the chain is snapped together open one joint at a time; after it, one closing
/// snap at the tensioner's slack end.
#[derive(Clone, Debug, PartialEq)]
pub enum RideAssembly {
    /// The default: every link lowered into the track along its own `up` (a track open
    /// on its upper side).
    LayIn,
    /// `drop_in(direction)`: every link lowered along ONE declared direction (track frame;
    /// unit-less, normalized here) — a track open on that side.
    DropIn {
        /// The direction the links move IN along (track frame, unit).
        direction: [f64; 3],
        /// The `drop_in(...)` call.
        span: Span,
    },
    /// `thread_from(entry [, direction])`: an ENCLOSED channel — each link is put in at
    /// the entry station (arc length along the path, like the phase) along `direction`
    /// (track frame; `None` = the link's own `up`) and the open chain is pulled along the
    /// path, head first, until the head is back at the entry.
    Thread {
        /// The entry station (mm of arc length from the path's first point).
        entry: f64,
        /// The direction a link enters along at the entry (track frame, unit), if declared.
        direction: Option<[f64; 3]>,
        /// The `thread_from(...)` call.
        span: Span,
    },
}

/// A ride's TENSIONER (`tensioner(points, direction, lo, hi [, idler])`, W6b): the
/// listed path points slide rigidly by `t · direction` for a travel `t ∈ [lo, hi]` (mm);
/// the solve picks the `t` that closes the loop. The optional `idler` part is moved by
/// the same `t · direction` (in the track's frame).
#[derive(Clone, Debug, PartialEq)]
pub struct RideTensioner {
    /// The indices of the path points that move (0-based, in path order, distinct).
    pub points: Vec<usize>,
    /// The slide direction in the track's frame (unit-less; normalized by the solve).
    pub direction: [f64; 3],
    /// The travel range `(lo, hi)` (mm, `lo ≤ hi`).
    pub travel: (f64, f64),
    /// The part (or a feature of a member) the tensioner moves, if modelled.
    pub idler: Option<ShapeId>,
    /// The `tensioner(...)` call.
    pub span: Span,
}

/// A ride's WHEEL (`wheel(part, center, axis, pitch_radius)`, W6b): a part the chain turns
/// as it passes — a sprocket or an idler roller. It rotates about the axis through `center`
/// (both in the ride's track frame, like the path) by one TOOTH ANGLE
/// `2·asin(pitch / (2·pitch_radius))` per pitch of chain passing its pitch circle (see
/// [`crate::ride`]). A wheel that is the tensioner's idler also slides with it.
#[derive(Clone, Debug, PartialEq)]
pub struct RideWheel {
    /// The part that turns (a member, or a feature of one: the member turns).
    pub part: ShapeId,
    /// A point on the axis (mm, track frame) — the pitch circle's centre.
    pub center: [f64; 3],
    /// The axis direction (track frame; unit-less, normalized by the solve).
    pub axis: [f64; 3],
    /// The pitch radius (mm): where the chain's joint centres sit on the wheel.
    pub pitch_radius: f64,
    /// The `wheel(...)` call.
    pub span: Span,
}

/// A FEM load case, by index into [`Design::fem_cases`] (W4b).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct FemCaseId(pub usize);

/// One FEM LOAD CASE recorded by `load_case(part, fixtures, forces [, mesh_size])`
/// (W4b, T8). Plain data in canonical units (mm, N): the backend contract
/// ([`crate::geom::FemCase`]) is built from it at discharge time together with the
/// part's resolved material and print settings. Every region and the part are in the
/// part's OWN (unplaced) modeling frame — the frame its function built it in — whose
/// `+Z` is the build direction. An ASSEMBLY case ([`FemLoadCase::assembly`]) is in
/// the assembly's frame (its ground member's own frame) instead.
#[derive(Clone, PartialEq)]
pub struct FemLoadCase {
    /// The case name: the first `let` binding the case value (`let bend =
    /// load_case(...)` → `bend`), else `case-<n>` (its 1-based index).
    pub name: String,
    /// The analysed part (ONE solid).
    pub part: ShapeId,
    /// How the source named the part (the `load_case` argument's identifier, else
    /// `part-<id>`) — the report's fallback when the part is not an emitted
    /// deliverable or a named assembly member.
    pub part_label: String,
    /// The fixtures, in source order (at least one — `E0801`).
    pub fixtures: Vec<FemRegionRef>,
    /// The forces, in source order (at least one nonzero — `E0802`).
    pub forces: Vec<FemForceRef>,
    /// The base mesh size, mm (`None` = automatic, see
    /// [`crate::geom::FemMeshSpec::size`]).
    pub mesh_size: Option<f64>,
    /// The `load_case(...)` call.
    pub span: Span,
    /// `Some` when [`FemLoadCase::part`] is an ASSEMBLY: its members are meshed
    /// separately and joined by the interface model (LANGUAGE.md §9.2, assemblies).
    pub assembly: Option<FemAssemblyOptions>,
}

// (By hand: `assembly` is shown only when set, so every dump of a design without an
// assembly load case is unchanged.)
impl std::fmt::Debug for FemLoadCase {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let mut d = f.debug_struct("FemLoadCase");
        d.field("name", &self.name)
            .field("part", &self.part)
            .field("part_label", &self.part_label)
            .field("fixtures", &self.fixtures)
            .field("forces", &self.forces)
            .field("mesh_size", &self.mesh_size)
            .field("span", &self.span);
        if let Some(a) = &self.assembly {
            d.field("assembly", a);
        }
        d.finish()
    }
}

/// How an assembly load case joins its members (the optional `contact(…)` / `tied()`
/// argument of `load_case`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum FemInterface {
    /// Surface-to-surface contact; `friction` `None` = the default
    /// (`datum_fem::assembly::DEFAULT_FRICTION`).
    Contact {
        /// The Coulomb friction coefficient, `>= 0`.
        friction: Option<f64>,
    },
    /// Every interface tied: the stiffness upper bound.
    Tied,
}

/// The assembly part of a [`FemLoadCase`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FemAssemblyOptions {
    /// Contact (default) or tied.
    pub interface: FemInterface,
}

/// A fixture of a [`FemLoadCase`]: the part's surface inside `region` is clamped.
#[derive(Clone, Debug, PartialEq)]
pub struct FemRegionRef {
    /// The region's binding name (`fixture(root)` → `root`), else `fixture-<k>`;
    /// unique within the case (a repeat gets `-2`, `-3`, …, fixtures first).
    pub name: String,
    /// The region solid.
    pub region: ShapeId,
    /// The `fixture(...)` call.
    pub span: Span,
}

/// A force of a [`FemLoadCase`]: `force` (N, total, part frame) spread over the
/// part's surface inside `region`.
#[derive(Clone, Debug, PartialEq)]
pub struct FemForceRef {
    /// The region's binding name (`force(tip, …)` → `tip`), else `force-<k>`; unique
    /// within the case like [`FemRegionRef::name`].
    pub name: String,
    /// The region solid.
    pub region: ShapeId,
    /// The total force vector, N.
    pub force: [f64; 3],
    /// The `force(...)` call.
    pub span: Span,
}

/// A comparison operator in a dischargeable obligation predicate. A subset of the
/// AST's binary operators (only the relational ones an obligation can use).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CompareOp {
    /// `>=`
    Ge,
    /// `>`
    Gt,
    /// `<=`
    Le,
    /// `<`
    Lt,
    /// `==` (compared with a tolerance band, never exact float).
    Eq,
}

impl CompareOp {
    /// The source symbol for this operator.
    pub fn symbol(self) -> &'static str {
        match self {
            CompareOp::Ge => ">=",
            CompareOp::Gt => ">",
            CompareOp::Le => "<=",
            CompareOp::Lt => "<",
            CompareOp::Eq => "==",
        }
    }
}

/// Provenance of a single dimensional value: which tunable `datum configure`
/// argument(s), if any, produced it. Populated ONLY on the configure path (the
/// evaluator's `prov_active` flag); empty / absent on every ordinary compile. A
/// consumer that ignores it (assembly, discharge, optimize, geom, the backend)
/// behaves byte-identically whether or not it is present — the same-IR invariant.
#[derive(Clone, Debug, PartialEq)]
pub enum Provenance {
    /// The value is EXACTLY one tunable arg, unmodified — its dimension is
    /// editable in place; `param` is the top-level fn parameter name.
    Direct { param: String },
    /// The value is COMPUTED from one-or-more tunable args (labeled, but read-only
    /// on the plan — tune the underlying args). `reads` is sorted-unique.
    Derived { reads: Vec<String> },
    /// No tunable-arg dependency (a literal/constant/untracked value).
    None,
}

/// One `(shape, dim_index) -> provenance` entry, recorded as a parallel sidecar on
/// [`Design::dim_provenance`]. `dim_index` follows the fixed per-`ShapeKind`
/// dimensional ordering of [`crate::dimension`] (Box 0/1/2 = dx/dy/dz,
/// Cylinder 0/1 = diameter/height, Cone 0/1/2, Revolve 0/1/2, Translate 0/1/2,
/// LinearPattern 0/1 = count/spacing, CircularPattern 0/1 = count/radius).
#[derive(Clone, Debug, PartialEq)]
pub struct DimProvenance {
    pub shape: ShapeId,
    pub dim_index: usize,
    pub provenance: Provenance,
}

/// The fully-normalized design graph for one compilation. Produced by the
/// evaluator; consumed by the checker. Everything is insertion-ordered or
/// key-ordered for determinism.
///
/// `Debug` is implemented by hand (below) because the golden IR snapshots freeze its text:
/// a field added since is rendered only when a design uses it, and the presentation tables
/// and the build chains ([`Design::build_chain`], which every design with a helper or a loop
/// fills) are never rendered. A new field MUST be added there too (the exhaustive
/// destructure makes forgetting it a compile error).
#[derive(Clone, Default, PartialEq)]
pub struct Design {
    /// All symbolic shapes, indexed by `ShapeId.0`.
    pub shapes: Shapes,
    /// All 2D profiles produced by profile-builder builtins (Pillar 2), indexed by
    /// `ProfileId.0`. Insertion-ordered, deterministic (`Vec`, never a `HashMap`),
    /// mirroring `shapes` / `connectors` / `standard_parts`. An `extrude`/`sweep`/
    /// `loft` node references a profile by its [`ProfileId`].
    pub profiles: Vec<Profile>,
    /// All sweep paths produced by path-builder builtins (Pillar 2 Phase 3),
    /// indexed by `PathId.0`. Insertion-ordered, deterministic (`Vec`, never a
    /// `HashMap`), mirroring `profiles`. A `sweep` node references a path by its
    /// [`PathId`].
    pub paths: Vec<Path>,
    /// All external B-rep assets referenced by `import_geometry` (Pillar 5), indexed
    /// by `AssetId.0`. Insertion-ordered, deterministic (`Vec`, never a `HashMap`),
    /// mirroring `profiles`/`paths`. An [`ShapeKind::ImportedSolid`] node references
    /// an asset by its [`AssetId`].
    pub imported_assets: Vec<ImportedAsset>,
    /// All provided interfaces, in `provide(...)` order.
    pub interfaces: Vec<Interface>,
    /// All recorded `connect(...)` pairings, in source order. These drive the
    /// static signature/fit checks (M0/M2).
    pub connections: Vec<Connection>,
    /// All POSITIONING connectors, in source order (Milestone 4). Each is the
    /// positioning counterpart of a `connect(...)`/`bolt(...)`, classified by kind;
    /// the positioning solver, the no-loose-parts (DOF) check, the assembly
    /// collision check, and the assembly-instruction generator all read these.
    pub connectors: Vec<Connector>,
    /// All PARTs in the design, in source order (Milestone 4). A leaf solid / norm
    /// part, or an assembly of sub-parts joined by [`Design::connectors`].
    pub parts: Vec<Part>,
    /// All statically-evaluated `require(...)` predicates, in source order. The
    /// checker rejects the design if any does not hold.
    pub requirements: Vec<Requirement>,
    /// All statically-discharged `ensure(...)` predicates, in source order. The
    /// checker reports a localized failure for any that does not hold.
    pub ensures: Vec<Ensure>,
    /// All deferred obligations, in source order.
    pub obligations: Vec<Obligation>,
    /// All instantiated norm-referenced STANDARD (purchased) parts, in source
    /// order. These carry mounting interfaces + a simplified envelope, NOT
    /// fabrication geometry (see [`StandardPart`]).
    pub standard_parts: Vec<StandardPart>,
    /// Declared process targets, by name (e.g. "fdm" -> its parameters).
    pub targets: BTreeMap<String, TargetInfo>,
    /// Arg -> dimension provenance for `datum configure --render`'s plans, pushed in
    /// evaluation order (deterministic; never a `HashMap`). EMPTY on every
    /// ordinary compile; populated only when the evaluator runs in configure mode.
    /// No other pass reads this — adding it must not change any existing behavior.
    pub dim_provenance: Vec<DimProvenance>,
    /// Human names of assembly members, recorded from the SOURCE binding each
    /// `assembly(a, b, …)` argument was written as (`a`, a callee name for
    /// `assembly(plate(), …)`), prefixed by the outer binding for a nested
    /// sub-assembly (`br/a`). Keyed by the member's [`ShapeId`], in evaluation
    /// order (a `Vec`, never a `HashMap`; a later assembly that re-names a shape
    /// overwrites in place). Read by instructions + the assembled STEP export.
    pub member_names: Vec<(ShapeId, String)>,
    /// MANUFACTURING (W2): the build's default process + its declared settings block
    /// (`process fdm { … };`) and every part's `part.process = …` / `part.material = …`
    /// assignment, keyed by the part's geometry. Resolve a part with
    /// [`Design::part_manufacturing`].
    pub manufacturing: Manufacturing,
    /// Emitted members whose manufacturing changed later in `main`.
    pub emitted_manufacturing: BTreeMap<ShapeId, ObservedManufacturing>,
    /// RETAINED JOINTS (W5): every `ball_joint(...)` / `hinge_joint(...)` spec, in
    /// evaluation order. A [`ConnectorKind::Ball`] / [`ConnectorKind::Hinge`]
    /// connector indexes into it. See [`crate::joint`].
    pub joints: Vec<crate::joint::JointSpec>,
    /// FEM LOAD CASES (W4b), in `load_case(...)` evaluation order, indexed by
    /// [`FemCaseId`]. Run by `datum simulate` and the `--fem` discharge.
    pub fem_cases: Vec<FemLoadCase>,
    /// RIDES (W6b): every `ride(...)`, in evaluation order. A
    /// [`ConnectorKind::Ride`] connector indexes into it. See [`crate::ride`].
    pub rides: Vec<RideSpec>,
    /// Relaxed spring specifications, indexed by [`crate::spring::SpringId`].
    pub springs: Vec<crate::spring::SpringSpec>,
    /// Physical force elements, indexed by [`crate::spring::SpringSiteId`].
    /// The indices remain stable in a [`Design::scoped_to`] copy.
    pub spring_sites: Vec<crate::spring::SpringSite>,
    /// Relaxed leaf builders, keyed by their feature shape before placement.
    pub printed_leaves: BTreeMap<ShapeId, crate::spring::printed::Leaf>,
    /// Printed spring applications explicitly requesting a linear FEM check.
    pub fem_springs: Vec<crate::spring::SpringSiteId>,
    /// Unilateral contacts with stable site IDs across scoped copies.
    pub spring_stops: Vec<crate::spring_statics::SpringStop>,
    /// Dead wrenches in each applicable deliverable's ground axes.
    pub applied_loads: Vec<crate::spring_statics::AppliedLoad>,
    /// The deliverable this design's single-root analyses are SCOPED to
    /// ([`Design::scoped_to`]): the root [`crate::assembly::build_graph`], the inferred
    /// lowering ([`crate::geom::lower_with_placements`]) and the insertion order read.
    /// `None` — every compiled design — is the inferred root, the last unconsumed shape.
    /// A design with several `emit`s analyses an EARLIER deliverable (its joints, B4)
    /// through a copy scoped to that deliverable's shape. Not rendered by `Debug` while
    /// `None`.
    pub scope_root: Option<ShapeId>,
    /// The SOURCE names of each `union(...)`'s members, keyed by the union's
    /// [`ShapeId`], one entry per source ARGUMENT in order (see [`UnionArgName`]): the
    /// names of the named, grouped STEP a union deliverable exports as
    /// ([`crate::step_names`]) and of the solids an `interference(x)` obligation reports.
    /// Presentation metadata only — never read by the lowering — and therefore not
    /// rendered by `Debug` (the golden IR dumps are unchanged).
    pub union_names: BTreeMap<ShapeId, Vec<UnionArgName>>,
    /// The PRODUCT an `import_geometry` asset selects (`"field.stp#spielfeld_asm v8"`):
    /// the lowering reads only the STEP product / sub-assembly of that name, at its place
    /// in the file. Keyed by the asset; absent = the whole file.
    pub asset_products: BTreeMap<AssetId, String>,

    /// Every PRINTED THREAD feature built (`printed_thread` / `printed_thread_hole`), in
    /// build order, so `screw(hole, thread)` can trace a placed feature to its builder.
    /// Rendered only when non-empty.
    pub threads: Vec<ThreadFeature>,
    /// Every `screw(hole, thread)` connection (index of [`ConnectorKind::Screw`]).
    /// Rendered only when non-empty.
    pub screws: Vec<ScrewSpec>,
    /// Every mechanism joint (`pivot` / `slide` / `rail` / `rest`): its range and pose.
    /// Rendered only when non-empty.
    pub mech_joints: Vec<MechJoint>,
    /// Every `rail_along(...)` (index of [`MechKind::PathRail`]): its path, track and home
    /// arc length. Rendered only when non-empty.
    pub path_rails: Vec<crate::path_rail::PathRailSpec>,
    /// Every `rack_drive(rack, pinion)`: a pinion's pivot driven by a `rail_along`'s
    /// travel. Rendered only when non-empty.
    pub rack_drives: Vec<crate::path_rail::RackDrive>,
    /// Every `dovetail_joint(...)` built, in evaluation order (index of
    /// [`ConnectorKind::Dovetail`]; see [`crate::dovetail`]). Rendered only when non-empty.
    pub dovetails: Vec<crate::dovetail::DovetailSpec>,
    /// Set only on the assembly CHECK VIEW ([`crate::mechanism::check_view`]): printed
    /// threads are conservative cylinders and screwed parts their turn envelopes. Never
    /// set by the compiler; not rendered.
    pub check_view: bool,
    /// On a check view: the SUBSET flavour (the retention proofs) — threads thinner, holes
    /// wider, screwed parts their turn CORES — instead of the superset one.
    pub view_subset: bool,
    /// Shapes marked `reference(…)`: ENVIRONMENT geometry (a field, a fixture), assembled
    /// and checked but never exported as a print part. Rendered only when non-empty.
    pub references: Vec<ShapeId>,
    /// The names of the elements an `assembly(...)` spread brings in (`brett 3`): a
    /// presentation table (the mechanism designs' instructions, reports and STEP names read
    /// it); not rendered.
    pub spread_names: Vec<(ShapeId, String)>,
    /// The PARAMETRIC record (parametric export, Phase 1): which expression over the part
    /// function's parameters the run's numbers are, and the decisions they made. `None`
    /// on every ordinary compile; set only by [`crate::param::compile_parametric`]. No
    /// other pass reads it — adding it changes no behavior. Rendered only when `Some`.
    pub param: Option<crate::param::ParamRecord>,
    /// PART NAMES (`part.name = "3-BS-A-2001_Kopf";`, LANGUAGE.md §7.5), keyed by the
    /// named shape (a leaf part's geometry, or an `assembly(...)` compound). Copies of a
    /// part (another call of its builder, a rigid move of it) are looked up through
    /// [`Design::part_name`]. Rendered only when non-empty.
    pub part_names: BTreeMap<ShapeId, PartName>,
    /// Names of separately fabricated printed coil specifications.
    pub coil_names: BTreeMap<crate::spring::SpringId, PartName>,
    /// The `Text` fields of a [`Signature::Generic`] interface, by its index into
    /// [`Design::interfaces`] and by name. Rendered only when non-empty.
    pub interface_texts: BTreeMap<usize, BTreeMap<String, String>>,
    /// The calls and loop passes each shape was built in ([`Design::build_chain`]), filled by
    /// [`Design::add_shape`]. Never rendered.
    pub(crate) build_chains: crate::build_chain::BuildChains,
}

/// One named shape's NAME and every place in the source that wrote it (LANGUAGE.md §7.5).
#[derive(Clone, Debug, PartialEq)]
pub struct PartName {
    /// The name exactly as written (the literal without its quotes).
    pub name: String,
    /// Every assignment that wrote it, in evaluation order, each once (by literal span).
    pub sites: Vec<NameSite>,
}

/// One `x.name = "…";` that named a shape.
#[derive(Clone, Debug, PartialEq)]
pub struct NameSite {
    /// The string literal's span (diagnostics point here).
    pub literal: Span,
    /// The span of the whole statement (the enclosing function is found from it).
    pub stmt: Span,
    /// The binding the name was assigned on (`teil` in `teil.name = …`).
    pub binding: String,
}

/// The source name of one `union(...)` argument: the binding it was written as (`kopf`
/// for `union(kopf, …)`), the callee for a call of a user function (`head` for
/// `union(lib::head(0), …)`, seen through `move` / `rotate` / `mirror`; a builtin names
/// nothing), and for a spread `..xs` / `..[f(i) for …]` the
/// list's name (`xs` / `f`) — its `count` elements are then `xs 1`, `xs 2`, … `None` when
/// the argument names nothing.
#[derive(Clone, Debug, PartialEq)]
pub struct UnionArgName {
    pub stem: Option<String>,
    /// How many union members this argument produced (1, or a spread's length).
    pub count: usize,
    /// Whether the argument was a spread (its members are numbered).
    pub spread: bool,
}

impl Design {
    /// The source name of every member of union `id`, in input order (`None` = unnamed),
    /// or `None` when `id` is not a union with recorded names.
    pub fn union_member_names(&self, id: ShapeId) -> Option<Vec<Option<String>>> {
        let args = self.union_names.get(&id)?;
        let mut out = Vec::new();
        for a in args {
            if a.spread {
                for i in 0..a.count {
                    out.push(a.stem.as_ref().map(|s| format!("{s} {}", i + 1)));
                }
            } else {
                for _ in 0..a.count {
                    out.push(a.stem.clone());
                }
            }
        }
        Some(out)
    }

    /// The NAME of part (or assembly) `id` (`part.name = "…";`, LANGUAGE.md §7.5): its
    /// own, else that of the shape it is a rigid copy of (`move` / `rotate` / `mirror`
    /// of a named part); `None` when unnamed.
    pub fn part_name(&self, id: ShapeId) -> Option<&str> {
        if let Some(n) = self.part_names.get(&id) {
            return Some(n.name.as_str());
        }
        self.part_name_entry(id).map(|n| n.name.as_str())
    }

    /// The [`PartName`] [`Design::part_name`] reads: `id`'s own, else the nearest one down
    /// its chain of rigid moves (`move` / `rotate`; a mirror is another part).
    pub fn part_name_entry(&self, id: ShapeId) -> Option<&PartName> {
        if self.part_names.is_empty() {
            return None;
        }
        let mut cur = id;
        for _ in 0..=self.shapes.len() {
            if let Some(n) = self.part_names.get(&cur) {
                return Some(n);
            }
            let s = self.shapes.get(cur.0)?;
            match &s.kind {
                ShapeKind::Translate { .. } | ShapeKind::Rotate { .. } => {
                    cur = *s.inputs.first()?
                }
                _ => return None,
            }
        }
        None
    }

    /// The fit pocket (or its bevel) and the foreign part that it is made for, if these two are that, in either
    /// order. The lowering seats that part in it, wherever else the design has it.
    pub fn fit_pair(&self, a: ShapeId, b: ShapeId) -> Option<(ShapeId, ShapeId)> {
        let is_pair = |(pocket, part): &(ShapeId, ShapeId)| {
            let shape = self.shapes.get(pocket.0);
            shape.is_some_and(|s| {
                let fit = matches!(
                    s.kind,
                    ShapeKind::PocketToFit { .. } | ShapeKind::InsertionBevel { .. }
                );
                fit && s.inputs.get(1) == Some(part)
            })
        };
        [(a, b), (b, a)].into_iter().find(is_pair)
    }

    /// Whether the shape is marked `reference(…)`, also where it is moved, mirrored or copied after that, or is a
    /// group of nothing else. With `imports` an imported solid counts as well, moved or turned (its mirror image
    /// is another part).
    fn is_nothing_but_references(&self, id: ShapeId, imports: bool) -> bool {
        if self.references.is_empty() && self.imported_assets.is_empty() {
            return false;
        }
        let mut open = vec![(id, imports)];
        let mut seen = std::collections::BTreeSet::new();
        while let Some((id, imports)) = open.pop() {
            if self.references.contains(&id) || !seen.insert((id, imports)) {
                continue;
            }
            let Some(shape) = self.shapes.get(id.0) else {
                return false;
            };
            let rigid = match shape.kind {
                ShapeKind::ImportedSolid { .. } if imports => continue,
                _ if shape.grouped().is_empty() => return false,
                ShapeKind::Union | ShapeKind::Translate { .. } | ShapeKind::Rotate { .. } => true,
                _ => false,
            };
            open.extend(shape.grouped().iter().map(|&of| (of, imports && rigid)));
        }
        true
    }

    /// Whether member shape `id` is ENVIRONMENT geometry — marked `reference(…)` or an
    /// imported solid (moved / rotated), or a group of such alone: assembled and checked, never a print part.
    pub fn is_reference(&self, id: ShapeId) -> bool {
        self.is_nothing_but_references(id, true)
    }

    /// Whether member shape `id` stands where the assembly is put together and is not mounted
    /// itself: marked `reference(…)`, or an imported solid in a design that gets mounting
    /// instructions ([`crate::mounting::applies`]), or a group of such alone. In any other design an import (a
    /// bought bearing glued in) is a part like the others.
    pub fn is_environment(&self, id: ShapeId) -> bool {
        self.is_nothing_but_references(id, crate::mounting::applies(self))
    }

    /// A copy of this design whose single-root analyses (the assembly graph, the
    /// inferred lowering, the insertion order) are about the deliverable `root` — an
    /// `emit`'s shape — instead of the last unconsumed shape. The IR is otherwise
    /// identical.
    pub fn scoped_to(&self, root: ShapeId) -> Design {
        Design {
            scope_root: Some(root),
            ..self.clone()
        }
    }
}

impl std::fmt::Debug for Design {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        // Exhaustive on purpose: a new `Design` field fails to compile here until it
        // is rendered too.
        let Design {
            shapes,
            profiles,
            paths,
            imported_assets,
            interfaces,
            connections,
            connectors,
            parts,
            requirements,
            ensures,
            obligations,
            standard_parts,
            targets,
            dim_provenance,
            member_names,
            manufacturing,
            emitted_manufacturing,
            joints,
            fem_cases,
            rides,
            springs,
            spring_sites,
            printed_leaves,
            fem_springs,
            spring_stops,
            applied_loads,
            scope_root,
            // Presentation metadata (STEP product names), never read by the lowering:
            // not rendered, so the golden IR dumps stay byte-identical.
            union_names: _,
            asset_products,
            threads,
            screws,
            mech_joints,
            path_rails,
            rack_drives,
            dovetails,
            check_view: _,
            view_subset: _,
            references,
            spread_names: _,
            param,
            part_names,
            coil_names,
            interface_texts,
            // Every design with a helper or a loop has chains, so "omitted while empty" would
            // still change nearly every golden dump.
            build_chains: _,
        } = self;
        let mut d = f.debug_struct("Design");
        d.field("shapes", shapes)
            .field("profiles", profiles)
            .field("paths", paths)
            .field("imported_assets", imported_assets)
            .field("interfaces", interfaces)
            .field("connections", connections)
            .field("connectors", connectors)
            .field("parts", parts)
            .field("requirements", requirements)
            .field("ensures", ensures)
            .field("obligations", obligations)
            .field("standard_parts", standard_parts)
            .field("targets", targets)
            .field("dim_provenance", dim_provenance)
            .field("member_names", member_names);
        // Omitted while it records nothing beyond the pre-W2 surface (`process fdm;`,
        // `part.process = cnc_mill;`), so the golden IR dump of every design that does
        // not use settings blocks or materials stays byte-identical (D9).
        if manufacturing.uses_settings_or_materials() {
            d.field("manufacturing", manufacturing);
        }
        if !emitted_manufacturing.is_empty() {
            d.field("emitted_manufacturing", emitted_manufacturing);
        }
        // Omitted while empty: only a design that selects a STEP product renders it.
        if !asset_products.is_empty() {
            d.field("asset_products", asset_products);
        }
        // Omitted while empty, so every joint-free design's IR dump is unchanged.
        if !joints.is_empty() {
            d.field("joints", joints);
        }
        // Omitted while empty (W4b), so every design without a load case keeps its
        // golden IR dump byte-identical (D9).
        if !fem_cases.is_empty() {
            d.field("fem_cases", fem_cases);
        }
        // Omitted while empty (W6b): every ride-free design's IR dump is unchanged.
        if !rides.is_empty() {
            d.field("rides", rides);
        }
        if !springs.is_empty() {
            d.field("springs", springs);
        }
        if !spring_sites.is_empty() {
            d.field("spring_sites", spring_sites);
        }
        if !printed_leaves.is_empty() {
            d.field("printed_leaves", printed_leaves);
        }
        if !fem_springs.is_empty() {
            d.field("fem_springs", fem_springs);
        }
        if !spring_stops.is_empty() {
            d.field("spring_stops", spring_stops);
        }
        if !applied_loads.is_empty() {
            d.field("applied_loads", applied_loads);
        }
        // Omitted while empty: only a design with printed threads / mechanism
        // connectors renders them, so every other IR dump is unchanged (D9).
        if !threads.is_empty() {
            d.field("threads", threads);
        }
        if !screws.is_empty() {
            d.field("screws", screws);
        }
        if !mech_joints.is_empty() {
            d.field("mech_joints", mech_joints);
        }
        if !path_rails.is_empty() {
            d.field("path_rails", path_rails);
        }
        if !rack_drives.is_empty() {
            d.field("rack_drives", rack_drives);
        }
        if !dovetails.is_empty() {
            d.field("dovetails", dovetails);
        }
        if !references.is_empty() {
            d.field("references", references);
        }
        // Never set by the compiler (only on an analysis copy, `Design::scoped_to`).
        if let Some(root) = scope_root {
            d.field("scope_root", root);
        }
        // Only a parametric compile sets it, so every ordinary IR dump is unchanged.
        if let Some(param) = param {
            d.field("param", param);
        }
        // Only a design that names a part renders it (LANGUAGE.md §7.5).
        if !part_names.is_empty() {
            d.field("part_names", part_names);
        }
        if !coil_names.is_empty() {
            d.field("coil_names", coil_names);
        }
        // Only a design with a text in an interface renders them.
        if !interface_texts.is_empty() {
            d.field("interface_texts", interface_texts);
        }
        d.finish()
    }
}

/// The MANUFACTURING record of a design (W2, decision D8): what the source said about
/// how parts are made. Resolution against the built-in defaults happens on read
/// ([`Design::part_manufacturing`]), so the record holds exactly what was written.
///
/// `Debug` is implemented by hand only so that [`Self::printers`] is omitted while empty
/// (every design that names no printer renders exactly as before).
#[derive(Clone, Default, PartialEq)]
pub struct Manufacturing {
    /// The build's default process ident (`process fdm;` in `fn main`), or `None`.
    pub default_process: Option<String>,
    /// The settings block of that statement (`process fdm { infill: 0.2 };`),
    /// validated, canonical units (`name -> value`); empty when none was written.
    pub default_settings: BTreeMap<String, Quantity>,
    /// Every part's assignments, keyed by the part's geometry [`ShapeId`] — the value
    /// assigned to (`part.process = …` / `part.material = …`): a leaf solid, or the
    /// placed compound of an `assembly(...)` (whose settings/material its members
    /// inherit). Two names bound to the same geometry are the same part.
    pub parts: BTreeMap<ShapeId, PartSpec>,
    /// The placed compounds built by `assembly(...)` — containers whose assignments
    /// their members always inherit. A `union(...)` compound groups geometry: the part
    /// list flattens it to its members, so it passes on what it assigns itself or
    /// inherits from an enclosing container (W3a review) — but a bare preview
    /// `union(a, b)` (no assignments, in no container) passes nothing and so never
    /// hides an assembly's material from `a` (W2 review).
    pub assemblies: std::collections::BTreeSet<ShapeId>,
    /// The PRINTERS the source names (`fdm { printer: neu }`, LANGUAGE.md §11.4), in the
    /// order first named: an `fdm` settings map holds its printer as the setting `printer`
    /// = the index into this list (a `Count`).
    pub printers: Vec<String>,
}

impl std::fmt::Debug for Manufacturing {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let Manufacturing {
            default_process,
            default_settings,
            parts,
            assemblies,
            printers,
        } = self;
        let mut d = f.debug_struct("Manufacturing");
        d.field("default_process", default_process)
            .field("default_settings", default_settings)
            .field("parts", parts)
            .field("assemblies", assemblies);
        if !printers.is_empty() {
            d.field("printers", printers);
        }
        d.finish()
    }
}

/// The setting of an `fdm` settings map that holds its PRINTER (an index into
/// [`Manufacturing::printers`]).
pub const PRINTER_SETTING: &str = "printer";

impl Manufacturing {
    /// A process field after layering local overrides on the design block and catalog.
    pub fn setting(
        &self,
        process: crate::process::BuiltinProcess,
        spec: &crate::process::SettingSpec,
        overrides: Option<&BTreeMap<String, Quantity>>,
    ) -> Quantity {
        overrides
            .and_then(|m| m.get(spec.name))
            .or_else(|| {
                self.default_settings
                    .get(spec.name)
                    .filter(|_| self.default_process.as_deref() == Some(process.ident()))
            })
            .copied()
            .unwrap_or_else(|| spec.default_quantity())
    }

    /// Whether anything here came from the W2 syntax (a settings block or a
    /// material) or names a print orientation (W7) — the condition for [`Design`]'s
    /// `Debug` to render this record.
    pub fn uses_settings_or_materials(&self) -> bool {
        !self.default_settings.is_empty()
            || self
                .parts
                .values()
                .any(|p| !p.settings.is_empty() || p.material.is_some() || p.print_up.is_some())
    }
}

/// One part's manufacturing assignments, exactly as written (unset = inherit).
///
/// `Debug` is implemented by hand only so that [`Self::print_up`] is omitted while
/// unset (every design before W7 renders exactly as `#[derive(Debug)]` did).
#[derive(Clone, Default, PartialEq)]
pub struct PartSpec {
    /// `part.process = <ident>` / `= <ident> { … }`: the part's own process ident.
    pub process: Option<String>,
    /// The settings that assignment wrote (validated, canonical units); empty = the
    /// part inherits the enclosing / declared settings for its process.
    pub settings: BTreeMap<String, Quantity>,
    /// `part.material = <ident>`: the material ident (`"petg"`).
    pub material: Option<String>,
    /// The span of the `.material` assignment (for diagnostics).
    pub material_span: Option<Span>,
    /// `part.print_up = (x, y, z)` (W7 B7): the PRINT ORIENTATION — the direction, in
    /// the part's own modeling frame, that points UP (away from the bed) when it is
    /// printed, i.e. its build direction. A unit vector (the written direction,
    /// normalized). `None` = inherit (the default is the part's `+Z`).
    pub print_up: Option<[f64; 3]>,
}

impl std::fmt::Debug for PartSpec {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let PartSpec {
            process,
            settings,
            material,
            material_span,
            print_up,
        } = self;
        let mut d = f.debug_struct("PartSpec");
        d.field("process", process)
            .field("settings", settings)
            .field("material", material)
            .field("material_span", material_span);
        if let Some(up) = print_up {
            d.field("print_up", up);
        }
        d.finish()
    }
}

/// A part's RESOLVED manufacturing — what FEM, joint sizing and reports read.
///
/// `Debug` is implemented by hand only so that [`Self::print_up`] is omitted while it
/// is the default `+Z` (every design before W7 renders exactly as before).
#[derive(Clone, Copy, PartialEq)]
pub struct PartManufacturing {
    /// The effective process: the part's own, else the nearest enclosing
    /// assembly's, else the build default; `None` when nothing names one.
    pub process: Option<crate::process::BuiltinProcess>,
    /// The fully resolved FDM settings when [`Self::process`] is FDM (built-in
    /// defaults ← the declared `process fdm { … }` block ← enclosing then own
    /// `fdm { … }` overrides); `None` for any other process.
    pub fdm: Option<crate::process::FdmSettings>,
    /// Full cut width for laser-cut plates, including inherited settings.
    pub laser_kerf: Option<Quantity>,
    /// The part's material: its own, else the nearest enclosing assembly's; `None`
    /// when unset.
    pub material: Option<&'static crate::material::Material>,
    /// The PRINT ORIENTATION (W7 B7): the unit direction, in the part's own modeling
    /// frame, that points up when printed — the BUILD direction (the layers are the
    /// planes normal to it). Its own `part.print_up`, else the nearest enclosing
    /// assembly's, else the part's `+Z` ([`crate::process::BUILD_AXIS`]). The FEM print
    /// model, the joints' across-layer strain and the exported STL all read it.
    pub print_up: [f64; 3],
    /// The PRINTER of an FDM part (LANGUAGE.md §11.4) — an index into
    /// [`Manufacturing::printers`]: the `printer:` of its resolved `fdm` settings; `None`
    /// when they name none (the calibration's default printer prints it).
    pub printer: Option<usize>,
}

/// Manufacturing at one point in evaluation, including the source of its material.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ObservedManufacturing {
    pub manufacturing: PartManufacturing,
    pub material_span: Option<Span>,
}

impl ObservedManufacturing {
    fn from_context(m: &Manufacturing, c: &MfgContext) -> Self {
        Self {
            manufacturing: resolve_context(m, c),
            material_span: c.material_span,
        }
    }
}

impl std::fmt::Debug for PartManufacturing {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let PartManufacturing {
            process,
            fdm,
            laser_kerf,
            material,
            print_up,
            printer,
        } = self;
        let mut d = f.debug_struct("PartManufacturing");
        d.field("process", process)
            .field("fdm", fdm)
            .field("material", material);
        if let Some(kerf) = laser_kerf {
            d.field("laser_kerf", kerf);
        }
        if *print_up != crate::process::BUILD_AXIS {
            d.field("print_up", print_up);
        }
        if let Some(p) = printer {
            d.field("printer", p);
        }
        d.finish()
    }
}

/// The manufacturing a node of the assembly hierarchy carries down to its members:
/// its own assignments layered over everything inherited from the assemblies around
/// it (unresolved — the build default and the built-in settings apply at the end, in
/// [`resolve_context`]).
#[derive(Clone, Debug, Default)]
struct MfgContext {
    /// The innermost assigned process ident.
    process: Option<String>,
    /// The settings assigned with [`Self::process`], layered outermost-first (inner
    /// wins), keyed by that process ident. Only the process IN FORCE keeps its layers:
    /// a nearer assignment of another process drops the outer ones (W3a review: stale
    /// layers of overridden processes made equal contexts compare unequal).
    settings: BTreeMap<String, BTreeMap<String, Quantity>>,
    /// The innermost assigned material ident.
    material: Option<String>,
    /// The span of the assignment that gave [`Self::material`] (diagnostics only — not
    /// part of [`Self::equivalent`]).
    material_span: Option<Span>,
    /// The innermost assigned print orientation (W7 B7).
    print_up: Option<[f64; 3]>,
    /// Diagnostics only (not part of [`Self::equivalent`]): the assembly whose own
    /// assignment gave [`Self::process`] / the innermost settings / [`Self::material`]
    /// (`None` for the part's own assignment, or when unset) …
    process_src: Option<ShapeId>,
    settings_src: Option<ShapeId>,
    material_src: Option<ShapeId>,
    print_up_src: Option<ShapeId>,
    /// … and the outermost assembly this context came down from.
    origin: Option<ShapeId>,
}

impl MfgContext {
    /// Whether two contexts carry the same assignments (spans aside).
    fn equivalent(&self, other: &MfgContext) -> bool {
        self.process == other.process
            && self.settings == other.settings
            && self.material == other.material
            && self.print_up == other.print_up
    }

    /// This context with `spec` (a node's own assignments) layered on top; `src` is the
    /// node when it is an assembly (`None` for a member part's own assignments).
    fn with(&self, spec: Option<&PartSpec>, src: Option<ShapeId>) -> MfgContext {
        let Some(spec) = spec else {
            return self.clone();
        };
        let mut c = self.clone();
        if let Some(p) = &spec.process {
            if c.process.as_deref() != Some(p.as_str()) {
                // Another process: the settings layered for the outer one do not apply.
                c.settings.retain(|k, _| k == p);
                c.settings_src = None;
            }
            c.process = Some(p.clone());
            c.process_src = src;
            let layer = c.settings.entry(p.clone()).or_default();
            for (k, v) in &spec.settings {
                layer.insert(k.clone(), *v);
            }
            if !spec.settings.is_empty() {
                c.settings_src = src;
            }
        }
        if let Some(m) = &spec.material {
            c.material = Some(m.clone());
            c.material_span = spec.material_span;
            c.material_src = src;
        }
        if let Some(up) = spec.print_up {
            c.print_up = Some(up);
            c.print_up_src = src;
        }
        c
    }

    /// The assembly to name for the `E0707` between `self` and `other`, which resolve
    /// to `mine` / `theirs`: the source of the first differing field (process, then
    /// material, then settings), else the assembly the context came down from.
    fn blame(
        &self,
        other: &MfgContext,
        mine: &PartManufacturing,
        theirs: &PartManufacturing,
    ) -> (Option<ShapeId>, Option<ShapeId>) {
        let (a, b) = if mine.process != theirs.process {
            (self.process_src, other.process_src)
        } else if mine.material.map(|m| m.ident) != theirs.material.map(|m| m.ident) {
            (self.material_src, other.material_src)
        } else if mine.print_up != theirs.print_up {
            (self.print_up_src, other.print_up_src)
        } else {
            (self.settings_src, other.settings_src)
        };
        let (a, b) = (a.or(self.origin), b.or(other.origin));
        if a == b {
            (self.origin, other.origin)
        } else {
            (a, b)
        }
    }

    /// A short `[process, material]` description for a conflict diagnostic.
    fn describe(&self, m: &Manufacturing) -> String {
        let process = self
            .process
            .as_deref()
            .or(m.default_process.as_deref())
            .unwrap_or("no process");
        let settings = self
            .process
            .as_ref()
            .and_then(|p| self.settings.get(p))
            .filter(|s| !s.is_empty())
            .map(|s| {
                let fields: Vec<String> = s
                    .iter()
                    .map(|(k, v)| match m.printers.get(v.value as usize) {
                        Some(id) if k == PRINTER_SETTING => format!("{k}: {id}"),
                        _ => format!("{k}: {}", format_quantity(v)),
                    })
                    .collect();
                format!(" {{ {} }}", fields.join(", "))
            })
            .unwrap_or_default();
        let material = self.material.as_deref().unwrap_or("no material");
        // (Only a set print orientation is named: every pre-W7 message is unchanged.)
        let up = self
            .print_up
            .map(|u| format!(", printed up {}", crate::process::describe_up(u)))
            .unwrap_or_default();
        format!("{process}{settings}, {material}{up}")
    }
}

/// Resolve a context against the design's defaults (see [`Design::part_manufacturing`]).
fn resolve_context(m: &Manufacturing, c: &MfgContext) -> PartManufacturing {
    use crate::process::{BuiltinProcess, FdmSettings};
    let ident = c.process.as_deref().or(m.default_process.as_deref());
    let process = ident.and_then(BuiltinProcess::from_ident);
    let mut printer = None;
    let fdm = match (process, ident) {
        (Some(BuiltinProcess::Fdm), Some(ident)) => {
            let mut s = FdmSettings::defaults();
            if m.default_process.as_deref() == Some(ident) {
                s.apply(&m.default_settings);
                printer = m.default_settings.get(PRINTER_SETTING).copied();
            }
            if let Some(layer) = c.settings.get(ident) {
                s.apply(layer);
                printer = layer.get(PRINTER_SETTING).copied().or(printer);
            }
            Some(s)
        }
        _ => None,
    };
    // A printer is a validated index (a whole Count), so the cast is exact.
    let printer = printer.map(|q| q.value as usize);
    let material = c
        .material
        .as_deref()
        .and_then(crate::material::material_by_ident);
    let laser_kerf = process
        .filter(|p| *p == BuiltinProcess::LaserCut)
        .map(|p| m.setting(p, &crate::process::LASER_KERF, c.settings.get(p.ident())));
    PartManufacturing {
        process,
        laser_kerf,
        fdm,
        material,
        print_up: c.print_up.unwrap_or(crate::process::BUILD_AXIS),
        printer,
    }
}

/// A part (or sub-assembly) that two assemblies make DIFFERENTLY — the evaluator's
/// `E0707`. Found by [`ManufacturingResolver::conflicts`].
#[derive(Clone, Debug, PartialEq)]
pub struct ManufacturingConflict {
    /// The member reached through both assemblies (a leaf part, or a sub-assembly's
    /// compound).
    pub part: ShapeId,
    /// The assembly (compound shape) that makes it the first way: the one whose own
    /// assignment differs, else the outermost assembly that resolution came down from.
    pub first: ShapeId,
    /// The assembly that makes it the differing way (chosen the same way).
    pub second: ShapeId,
    /// `[process, material]` through `first`.
    pub first_makes: String,
    /// `[process, material]` through `second`.
    pub second_makes: String,
}

/// More distinct contexts than this reaching one CONTAINER is reported as a conflict at
/// once (no realistic design gets near it; it bounds the per-node work).
const MAX_CONTEXTS_PER_NODE: usize = 8;

/// Every part's RESOLVED manufacturing, computed in ONE linear pass over the design
/// (W2 review: per-part re-walks were quadratic outside the fuel budget).
///
/// Walks the shapes from the highest id down (a compound is always built after its
/// members, so every parent is visited before its children). A CONTAINER — an
/// assembly, or a union that assigns or inherits something (see below) — keeps every
/// DISTINCT [`MfgContext`] that reaches it (its own assignments layered on), to hand
/// all of them on to its members; a member PART compares what those contexts RESOLVE
/// to. Two that resolve differently are a [`ManufacturingConflict`]
/// (W3a review: comparing whole contexts at a sub-assembly reported a conflict even
/// where every part's own assignments won); the part then continues with the first
/// context, so one clash is reported once.
pub struct ManufacturingResolver<'d> {
    design: &'d Design,
    /// Per shape id: the contexts in force there (its own assignments included) — every
    /// distinct one for a container, the first for a part; never empty.
    ctx: Vec<Vec<std::rc::Rc<MfgContext>>>,
    conflicts: Vec<ManufacturingConflict>,
}

impl<'d> ManufacturingResolver<'d> {
    fn new(design: &'d Design, scope: Option<&[bool]>) -> Self {
        use std::rc::Rc;
        let m = &design.manufacturing;
        let n = design.shapes.len();
        // The CONTAINERS: every `assembly(...)` compound, and every `union(...)` compound —
        // the part list ([`crate::assembly::leaf_members`]) flattens a union to its
        // members, so their resolution must reach through it too (W3a review: parts of
        // a union inside an assembly inherited nothing).
        let is_container = |i: usize| {
            m.assemblies.contains(&ShapeId(i)) || matches!(design.shapes[i].kind, ShapeKind::Union)
        };
        // The containers listing each shape as a member (ascending ids). They are
        // visited in ascending order, so a repeated member (`assembly(a, a)`) can only
        // repeat the LAST parent pushed — an O(1) de-duplication (W3a review: `contains`
        // made a part reused in n assemblies O(n²)).
        let mut parents: Vec<Vec<ShapeId>> = vec![Vec::new(); n];
        for (ai, shape) in design.shapes.iter().enumerate() {
            if scope.is_some_and(|included| !included[ai]) || !is_container(ai) {
                continue;
            }
            let a = ShapeId(ai);
            for input in &shape.inputs {
                if input.0 < ai {
                    if let Some(ps) = parents.get_mut(input.0) {
                        if ps.last() != Some(&a) {
                            ps.push(a);
                        }
                    }
                }
            }
        }
        let root = Rc::new(MfgContext::default());
        let mut ctx: Vec<Vec<Rc<MfgContext>>> = vec![vec![root.clone()]; n];
        // Whether a container hands its contexts on: an assembly always; a union only
        // when it carries assignments of its own or sits in a container that hands
        // something on — a bare preview `union(a, b)` groups geometry only and must
        // not mask an assembly's assignments to `a` (W2 review).
        let mut passes = vec![false; n];
        let mut conflicts = Vec::new();
        for i in (0..n).rev() {
            let id = ShapeId(i);
            let spec = m.parts.get(&id);
            let is_assembly = m.assemblies.contains(&id);
            let container = is_container(i);
            let src = container.then_some(id);
            // (Parents have higher ids: `passes[i]` is never read while visiting `i`.)
            let reached = parents[i].iter().any(|p| passes[p.0]);
            passes[i] = is_assembly || (container && (reached || spec.is_some()));
            if !reached {
                // Nothing reaches it: only its own assignments (a container is the
                // origin of what it hands down).
                if spec.is_some() || is_assembly {
                    let mut c = root.with(spec, src);
                    c.origin = src;
                    ctx[i] = vec![Rc::new(c)];
                }
                continue;
            }
            // Every parent was resolved already (higher id): every context it hands on,
            // with this node's own assignments layered on top.
            let arriving = parents[i]
                .iter()
                .filter(|p| passes[p.0])
                .flat_map(|p| ctx[p.0].iter())
                .map(|c| match spec {
                    Some(_) => Rc::new(c.with(spec, src)),
                    None => c.clone(),
                });
            if container {
                // Keep every distinct context for the members (whole-context equality).
                let mut found: Vec<Rc<MfgContext>> = Vec::new();
                for mine in arriving {
                    if found.iter().any(|c| c.equivalent(&mine)) {
                        continue;
                    }
                    if found.len() == MAX_CONTEXTS_PER_NODE {
                        // Too many ways to make one sub-assembly: report it at once.
                        let first = &found[0];
                        conflicts.push(ManufacturingConflict {
                            part: id,
                            first: first.origin.unwrap_or(id),
                            second: mine.origin.unwrap_or(id),
                            first_makes: first.describe(m),
                            second_makes: mine.describe(m),
                        });
                        break;
                    }
                    found.push(mine);
                }
                ctx[i] = found;
                continue;
            }
            // A part: compare what the contexts RESOLVE to.
            let mut first: Option<(Rc<MfgContext>, PartManufacturing)> = None;
            for mine in arriving {
                let resolved = resolve_context(m, &mine);
                let Some((c0, r0)) = &first else {
                    first = Some((mine, resolved));
                    continue;
                };
                if *r0 != resolved {
                    let (a, b) = c0.blame(&mine, r0, &resolved);
                    conflicts.push(ManufacturingConflict {
                        part: id,
                        first: a.unwrap_or(id),
                        second: b.unwrap_or(id),
                        first_makes: c0.describe(m),
                        second_makes: mine.describe(m),
                    });
                    break;
                }
            }
            if let Some((c0, _)) = first {
                ctx[i] = vec![c0];
            }
        }
        // One clash reached by several parts (the members of one sub-assembly) is
        // reported once, at the lowest part.
        conflicts.sort_by_key(|c| c.part);
        let mut seen = std::collections::BTreeSet::new();
        conflicts.retain(|c| {
            seen.insert((
                c.first,
                c.second,
                c.first_makes.clone(),
                c.second_makes.clone(),
            ))
        });
        ManufacturingResolver {
            design,
            ctx,
            conflicts,
        }
    }

    /// The resolved manufacturing of the part whose geometry is `part` (see
    /// [`Design::part_manufacturing`]). An unknown id resolves like an unassigned,
    /// unassembled part.
    pub fn part(&self, part: ShapeId) -> PartManufacturing {
        self.observation(part).manufacturing
    }

    pub(crate) fn observation(&self, part: ShapeId) -> ObservedManufacturing {
        if let Some(&captured) = self.design.emitted_manufacturing.get(&part) {
            return captured;
        }
        let m = &self.design.manufacturing;
        match self.ctx.get(part.0).and_then(|cs| cs.first()) {
            Some(c) => ObservedManufacturing::from_context(m, c),
            None => ObservedManufacturing::from_context(m, &MfgContext::default()),
        }
    }

    /// The `(ident, span)` of the material assignment that gives `part` its material,
    /// if any: the innermost of its own and its enclosing assemblies' (through the
    /// first assembly it resolves through).
    pub fn material_source(&self, part: ShapeId) -> Option<(&str, Option<Span>)> {
        let seen = self.observation(part);
        Some((seen.manufacturing.material?.ident, seen.material_span))
    }

    /// Every part / sub-assembly two assemblies make differently, by part id.
    pub fn conflicts(&self) -> &[ManufacturingConflict] {
        &self.conflicts
    }
}

impl Design {
    /// The RESOLVED manufacturing of the part whose geometry is `part` (a leaf
    /// member / single-part deliverable [`ShapeId`], as per-part export and the
    /// connector graph enumerate them; an assembly's compound works too).
    ///
    /// Inheritance walks OUTWARD through the `assembly(...)` compounds that contain
    /// `part` ([`Manufacturing::assemblies`]) and the `union(...)` compounds that assign
    /// or inherit something (a bare preview union passes nothing on). The
    /// process is the innermost assigned one, else the build default. FDM settings
    /// layer: built-in defaults ← the declared block (if the default process is FDM)
    /// ← every enclosing-then-own FDM assignment's settings, outermost first — only
    /// those below the nearest assignment of another process count. The
    /// material is the innermost assigned one. A part reached through several
    /// assemblies that make it DIFFERENTLY is a conflict
    /// ([`ManufacturingResolver::conflicts`], the evaluator's `E0707`); this returns
    /// the resolution through its lowest-id assembly. Pure and deterministic.
    ///
    /// Builds a [`ManufacturingResolver`] (linear in the design) per call — resolve
    /// MANY parts through one [`Design::manufacturing_resolver`] instead.
    pub fn part_manufacturing(&self, part: ShapeId) -> PartManufacturing {
        self.manufacturing_resolver().part(part)
    }

    /// The design-level manufacturing (no part): the build default process and its
    /// declared settings block — what a builder reads at evaluation time (e.g. the
    /// running clearance an auto-fit joint is sized with).
    pub fn default_manufacturing(&self) -> PartManufacturing {
        resolve_context(&self.manufacturing, &MfgContext::default())
    }

    /// Resolve every part's manufacturing in ONE linear pass over the design (see
    /// [`ManufacturingResolver`]).
    pub fn manufacturing_resolver(&self) -> ManufacturingResolver<'_> {
        ManufacturingResolver::new(self, None)
    }

    /// Manufacturing inherited along the member paths inside this emitted compound.
    /// Other assemblies can contain the same leaf with different settings.
    pub(crate) fn emitted_assembly_resolver(&self, root: ShapeId) -> ManufacturingResolver<'_> {
        let mut included = vec![false; self.shapes.len()];
        let mut pending = vec![root];
        while let Some(id) = pending.pop() {
            if std::mem::replace(&mut included[id.0], true) {
                continue;
            }
            if matches!(self.shapes[id.0].kind, ShapeKind::Union) {
                pending.extend(self.shapes[id.0].inputs.iter().copied());
            }
        }
        ManufacturingResolver::new(self, Some(&included))
    }

    /// The assignments and build default of a leaf emitted on its own.
    pub(crate) fn emitted_leaf_manufacturing(&self, part: ShapeId) -> ObservedManufacturing {
        let m = &self.manufacturing;
        let c = MfgContext::default().with(m.parts.get(&part), None);
        ObservedManufacturing::from_context(m, &c)
    }

    /// Allocate a new shape, returning its id. Deterministic: ids are assigned
    /// sequentially in evaluation order. During evaluation the running calls and loop passes
    /// become its [`Design::build_chain`].
    pub fn add_shape(&mut self, kind: ShapeKind, span: Span, inputs: Vec<ShapeId>) -> ShapeId {
        let id = ShapeId(self.shapes.len());
        self.build_chains.record(id);
        self.shapes.push(Shape {
            id,
            kind,
            span,
            inputs,
        });
        id
    }

    /// Record a 2D [`Profile`], returning its [`ProfileId`] into
    /// [`Design::profiles`]. Deterministic: ids are assigned in evaluation order.
    pub fn add_profile(&mut self, profile: Profile) -> ProfileId {
        let id = ProfileId(self.profiles.len());
        self.profiles.push(profile);
        id
    }

    /// Record a sweep [`Path`], returning its [`PathId`] into [`Design::paths`]
    /// (Pillar 2 Phase 3). Deterministic: ids are assigned in evaluation order.
    pub fn add_path(&mut self, path: Path) -> PathId {
        let id = PathId(self.paths.len());
        self.paths.push(path);
        id
    }

    /// Record an imported asset descriptor, returning its [`AssetId`] into
    /// [`Design::imported_assets`] (Pillar 5). Deterministic: ids are assigned in
    /// evaluation order.
    pub fn add_imported_asset(&mut self, asset: ImportedAsset) -> AssetId {
        let id = AssetId(self.imported_assets.len());
        self.imported_assets.push(asset);
        id
    }

    /// Record an instantiated standard (purchased) part, returning its index into
    /// [`Design::standard_parts`]. Deterministic: indices are assigned in source
    /// order.
    pub fn add_standard_part(&mut self, part: StandardPart) -> usize {
        let idx = self.standard_parts.len();
        self.standard_parts.push(part);
        idx
    }

    /// Record a POSITIONING connector, returning its index into
    /// [`Design::connectors`]. Deterministic: indices are assigned in source order.
    pub fn add_connector(&mut self, connector: Connector) -> usize {
        let idx = self.connectors.len();
        self.connectors.push(connector);
        idx
    }

    /// Allocate a new [`Part`] of `kind` (with an optional `process` override),
    /// returning its [`PartId`]. Deterministic: ids are assigned in evaluation
    /// order. The `id` field of the stored part equals the returned id.
    pub fn add_part(&mut self, kind: PartKind, process: Option<Process>, span: Span) -> PartId {
        let id = PartId(self.parts.len());
        self.parts.push(Part {
            id,
            kind,
            process,
            span,
        });
        id
    }
}

/// Evaluated parameters of a declared process target.
#[derive(Clone, Debug, PartialEq)]
pub struct TargetInfo {
    /// The target kind name (e.g. "FDM").
    pub kind: String,
    /// Evaluated field values (e.g. "min_wall" -> 1.2mm), key-ordered.
    pub fields: BTreeMap<String, Quantity>,
    /// The source span of the `target` declaration.
    pub span: Span,
}

/// A small helper for the checker: format a dimensioned quantity back into a
/// human-readable, unit-suffixed string for diagnostics
/// (e.g. `Quantity::mm(2.0)` -> "2mm"). Deterministic, locale-independent.
pub fn format_quantity(q: &Quantity) -> String {
    match q.dim {
        Dimension::Length => format!("{}mm", trim_float(q.value)),
        // Angles are stored in radians; render degrees for readability.
        Dimension::Angle => format!("{}deg", trim_float(q.value * 180.0 / std::f64::consts::PI)),
        // A bare count and a pure ratio both render as a unit-less number.
        Dimension::Count | Dimension::Dimensionless => trim_float(q.value),
        // Any other dimension renders in its canonical unit: glued like a source
        // literal when that unit IS a literal suffix (`20N`, `30MPa`), else after a
        // space (`6 mm²`, `2 N·mm/rad`, `0.5 1/mm`) so the number stays unambiguous.
        other => {
            let unit = other.canonical_unit();
            if crate::units::unit_suffix(&unit).is_some() {
                format!("{}{}", trim_float(q.value), unit)
            } else {
                format!("{} {}", trim_float(q.value), unit)
            }
        }
    }
}

/// Render a bare f64 without a trailing ".0" when it is integral, deterministically.
/// Public wrapper over [`trim_float`] for callers (e.g. the discharge engine) that
/// format raw measured magnitudes which carry their unit separately.
pub fn format_value(v: f64) -> String {
    trim_float(v)
}

/// Render an f64 without a trailing ".0" when it is integral, deterministically.
/// The single source of truth shared by [`format_quantity`] and the evaluator's
/// diagnostic descriptions ([`crate::eval`]).
///
/// The integer rendering is used only below 2^53 (where every whole `f64` is an exact
/// `i64`); a larger magnitude falls through to `f64`'s own `Display`, which is exact
/// and never saturates (`v as i64` would clamp `1e22` to `i64::MAX`).
pub(crate) fn trim_float(v: f64) -> String {
    const EXACT_INT_LIMIT: f64 = 9_007_199_254_740_992.0; // 2^53
    if v.fract() == 0.0 && v.is_finite() && v.abs() < EXACT_INT_LIMIT {
        format!("{}", v as i64)
    } else {
        format!("{}", v)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn span() -> Span {
        Span::new(0, 0)
    }

    #[test]
    fn trim_float_never_saturates_a_huge_whole_number() {
        // W1 review: `v as i64` saturated, so `1e11N * 1e11mm` printed i64::MAX.
        assert_eq!(trim_float(3.0), "3");
        assert_eq!(trim_float(-42.0), "-42");
        assert_eq!(trim_float(2.5), "2.5");
        assert_eq!(trim_float(9_007_199_254_740_991.0), "9007199254740991");
        assert_eq!(trim_float(1e22), "10000000000000000000000");
        assert_eq!(trim_float(-1e22), "-10000000000000000000000");
        let torque = Quantity::new(1e22, Dimension::Torque);
        assert_eq!(format_quantity(&torque), "10000000000000000000000 N·mm");
        assert!(!format_quantity(&torque).contains("9223372036854775807"));
    }

    /// Build an M8x20 ISO 4762 cap screw [`StandardPart`] via the REAL factory
    /// ([`crate::standard::cap_screw`]). The durable-model conformance assertions
    /// below run against actual builder output (the "one model, one builder"
    /// invariant), not a hand-rolled twin — so a divergence between the factory and
    /// the model's intended population is caught here, not only in `standard.rs`.
    fn m8x20_cap_screw() -> StandardPart {
        crate::standard::cap_screw("M8x20", span()).expect("M8x20 builds")
    }

    /// Build a 608 deep-groove ball bearing [`StandardPart`] via the REAL factory
    /// ([`crate::standard::ball_bearing`]), for the same reason as
    /// [`m8x20_cap_screw`].
    fn bearing_608() -> StandardPart {
        crate::standard::ball_bearing("608", span()).expect("608 builds")
    }

    #[test]
    fn standard_part_is_purchased_with_no_fabrication_process() {
        // The headline distinction: a standard part is BOUGHT — it has no
        // fabrication process, only a purchased marker citing its norm.
        let screw = m8x20_cap_screw();
        assert!(screw.is_purchased());
        assert!(screw.process.is_purchased());
        assert!(
            matches!(&screw.process, Process::Purchased { norm } if norm == "ISO 4762"),
            "cap screw should be purchased per ISO 4762, got {:?}",
            screw.process
        );
        // It is explicitly NOT fabricated.
        assert!(!matches!(screw.process, Process::Fabricated { .. }));
    }

    #[test]
    fn cap_screw_requires_a_clearance_hole() {
        // The mounting requirements must be exposed: the made part has to provide
        // a clearance hole at the nominal diameter.
        let screw = m8x20_cap_screw();
        let reqs: Vec<&MountingInterface> = screw.requirements().collect();
        assert_eq!(
            reqs.len(),
            1,
            "a cap screw requires exactly the clearance hole"
        );
        let hole = reqs[0];
        assert_eq!(hole.role, MountingRole::Requires);
        assert_eq!(hole.label, "clearance_hole");
        match &hole.signature {
            Signature::Bore { d, .. } => assert_eq!(d.value, 8.0, "M8 clearance hole at d8"),
            other => panic!("clearance hole should be a Bore, got {:?}", other),
        }
        // And it PROVIDES a clamp.
        let provs: Vec<&MountingInterface> = screw.provisions().collect();
        assert_eq!(provs.len(), 1);
        assert_eq!(provs[0].label, "clamp");
    }

    #[test]
    fn cap_screw_envelope_is_a_two_segment_stack_not_a_thread() {
        // The envelope is a coarse shank+head stack — explicitly NOT a thread.
        let screw = m8x20_cap_screw();
        let Envelope::StackedCylinders { segments } = &screw.envelope else {
            panic!(
                "cap screw envelope should be stacked cylinders, got {:?}",
                screw.envelope
            );
        };
        assert_eq!(segments.len(), 2, "shank + head");
        // Shank: nominal diameter 8mm, length 20mm.
        assert_eq!(segments[0].0.value, 8.0);
        assert_eq!(segments[0].1.value, 20.0);
        // Head: head diameter 13mm, head height 8mm.
        assert_eq!(segments[1].0.value, 13.0);
        assert_eq!(segments[1].1.value, 8.0);
    }

    #[test]
    fn ball_bearing_requires_shaft_seat_and_housing_bore() {
        // A bearing's two mounting requirements: a shaft seat (d) and a housing
        // bore (D).
        let bearing = bearing_608();
        assert!(bearing.is_purchased());
        let reqs: Vec<&MountingInterface> = bearing.requirements().collect();
        assert_eq!(reqs.len(), 2, "shaft seat + housing bore");

        let seat = reqs
            .iter()
            .find(|m| m.label == "shaft_seat")
            .expect("a shaft seat");
        match &seat.signature {
            Signature::Shaft { d, .. } => assert_eq!(d.value, 8.0, "608 bore = 8mm shaft seat"),
            other => panic!("shaft seat should be a Shaft, got {:?}", other),
        }
        let housing = reqs
            .iter()
            .find(|m| m.label == "housing_bore")
            .expect("a housing bore");
        match &housing.signature {
            Signature::Bore { d, .. } => assert_eq!(d.value, 22.0, "608 OD = 22mm housing bore"),
            other => panic!("housing bore should be a Bore, got {:?}", other),
        }
    }

    #[test]
    fn ball_bearing_envelope_is_an_annular_ring() {
        // 608 = 8 x 22 x 7: an annular ring, NOT rolling elements.
        let bearing = bearing_608();
        let Envelope::AnnularRing {
            outer_diameter,
            bore,
            width,
        } = &bearing.envelope
        else {
            panic!(
                "bearing envelope should be an annular ring, got {:?}",
                bearing.envelope
            );
        };
        assert_eq!(outer_diameter.value, 22.0);
        assert_eq!(bore.value, 8.0);
        assert_eq!(width.value, 7.0);
    }

    #[test]
    fn standard_parts_record_into_the_design_in_order() {
        // The Design accumulates standard parts deterministically.
        let mut d = Design::default();
        let i0 = d.add_standard_part(m8x20_cap_screw());
        let i1 = d.add_standard_part(bearing_608());
        assert_eq!(i0, 0);
        assert_eq!(i1, 1);
        assert_eq!(d.standard_parts.len(), 2);
        assert_eq!(d.standard_parts[0].kind, StandardPartKind::CapScrew);
        assert_eq!(d.standard_parts[1].kind, StandardPartKind::BallBearing);
        // A default design has no standard parts (back-compat with M0/M1/M2 IR).
        assert!(Design::default().standard_parts.is_empty());
    }

    // -- Milestone 4: DofSet algebra ---------------------------------------

    #[test]
    fn dofset_is_a_set_with_union_difference_and_count() {
        let a = DofSet::from_slice(&[Dof::Tx, Dof::Ty]);
        let b = DofSet::from_slice(&[Dof::Ty, Dof::Rz]);
        // Membership.
        assert!(a.contains(Dof::Tx));
        assert!(!a.contains(Dof::Rz));
        // Count + emptiness.
        assert_eq!(a.count(), 2);
        assert!(DofSet::EMPTY.is_empty());
        assert_eq!(DofSet::ALL.count(), 6, "all six rigid-body DOF");
        // Union (set OR) and difference (set minus) — the operations the
        // no-loose-parts check uses to aggregate/subtract DOF.
        assert_eq!(a.union(b), DofSet::from_slice(&[Dof::Tx, Dof::Ty, Dof::Rz]));
        assert_eq!(a.difference(b), DofSet::from_slice(&[Dof::Tx]));
        // Duplicates collapse; order does not matter.
        assert_eq!(
            DofSet::from_slice(&[Dof::Tx, Dof::Tx]),
            DofSet::from_slice(&[Dof::Tx])
        );
    }

    #[test]
    fn dofset_iterates_and_describes_in_canonical_order() {
        // iter() yields DOF in Dof::ALL order regardless of insertion order, so a
        // report is deterministic.
        let s = DofSet::from_slice(&[Dof::Rz, Dof::Tx, Dof::Ry]);
        let order: Vec<Dof> = s.iter().collect();
        assert_eq!(order, vec![Dof::Tx, Dof::Ry, Dof::Rz]);
        assert_eq!(s.describe(), "{Tx, Ry, Rz}");
        assert_eq!(DofSet::EMPTY.describe(), "{}");
    }

    // -- Milestone 4: connector kinds + removed DOF ------------------------

    #[test]
    fn each_connector_kind_removes_its_documented_dof_set() {
        // The per-mate DOF tally (engineering approximation): coaxial removes 4,
        // face-mate 3, bolted/gear-mesh 5.
        assert_eq!(
            ConnectorKind::Coaxial.removed_dof(),
            DofSet::from_slice(&[Dof::Tx, Dof::Ty, Dof::Rx, Dof::Ry])
        );
        assert_eq!(ConnectorKind::Coaxial.removed_dof().count(), 4);

        assert_eq!(
            ConnectorKind::FaceMate.removed_dof(),
            DofSet::from_slice(&[Dof::Tz, Dof::Rx, Dof::Ry])
        );
        assert_eq!(ConnectorKind::FaceMate.removed_dof().count(), 3);

        let bolted = ConnectorKind::Bolted { fastener: 0 };
        assert_eq!(
            bolted.removed_dof(),
            DofSet::from_slice(&[Dof::Tx, Dof::Ty, Dof::Tz, Dof::Rx, Dof::Ry])
        );
        assert_eq!(bolted.removed_dof().count(), 5);
        // Bolted leaves exactly spin (Rz) about the bolt axis.
        assert!(!bolted.removed_dof().contains(Dof::Rz));

        assert_eq!(ConnectorKind::GearMesh.removed_dof().count(), 5);
    }

    #[test]
    fn connector_reports_its_removed_dof_and_fastener() {
        // A connector reports its removed-DOF set (the model invariant the
        // no-loose-parts check relies on) and, for bolted, its fastener index.
        let coax = Connector::new(ConnectorKind::Coaxial, 0, 1, span());
        assert_eq!(coax.removed_dof().count(), 4);
        assert_eq!(coax.fastener(), None);

        let bolted = Connector::new(ConnectorKind::Bolted { fastener: 7 }, 2, 3, span());
        assert_eq!(bolted.removed_dof().count(), 5);
        assert_eq!(bolted.fastener(), Some(7));
        assert_eq!(bolted.a, 2);
        assert_eq!(bolted.b, 3);
    }

    #[test]
    fn gear_mesh_declares_intentional_spin_others_do_not() {
        // A meshed gear is MEANT to spin: GearMesh defaults to an intentional Rz.
        let mesh = Connector::new(ConnectorKind::GearMesh, 0, 1, span());
        assert!(mesh.intended_free.contains(Dof::Rz));
        assert_eq!(mesh.intended_free.count(), 1);
        // The residual free DOF after a single gear mesh is exactly the intentional
        // spin — so a correctly-meshed gear is NOT loose.
        let residual = DofSet::ALL
            .difference(mesh.removed_dof())
            .difference(mesh.intended_free);
        assert!(
            residual.is_empty(),
            "a meshed gear has no UN-declared free DOF, got {}",
            residual.describe()
        );

        // The other kinds default to no intentional freedom.
        for k in [
            ConnectorKind::Coaxial,
            ConnectorKind::FaceMate,
            ConnectorKind::Bolted { fastener: 0 },
        ] {
            assert!(
                Connector::default_intended_free(k).is_empty(),
                "{} should default to no intentional freedom",
                k.name()
            );
        }
    }

    #[test]
    fn classify_maps_signatures_to_positioning_connector_kinds() {
        let gear = Signature::GearMesh {
            module: Quantity::mm(2.0),
            pa: Quantity::new(20.0_f64.to_radians(), Dimension::Angle),
            teeth: Quantity::count(17.0),
        };
        let bore = Signature::Bore {
            d: Quantity::mm(8.0),
            fit: FitSymbol::new("H7"),
        };
        let shaft = Signature::Shaft {
            d: Quantity::mm(8.0),
            fit: FitSymbol::new("g6"),
        };
        let generic = Signature::Generic {
            struct_name: "Face".to_string(),
            fields: BTreeMap::new(),
        };
        // Two gear meshes => GearMesh.
        assert_eq!(Connector::classify(&gear, &gear), ConnectorKind::GearMesh);
        // A press-fit bore/shaft (each carries a fit) => Coaxial.
        assert_eq!(Connector::classify(&bore, &shaft), ConnectorKind::Coaxial);
        assert_eq!(Connector::classify(&bore, &bore), ConnectorKind::Coaxial);
        // A bare un-typed face pair => FaceMate (the conservative default).
        assert_eq!(
            Connector::classify(&generic, &generic),
            ConnectorKind::FaceMate
        );
        // classify never yields Bolted (that needs a fastener, via bolt()).
        assert!(!matches!(
            Connector::classify(&gear, &gear),
            ConnectorKind::Bolted { .. }
        ));
    }

    // -- Milestone 4: Part hierarchy ---------------------------------------

    #[test]
    fn parts_record_into_the_design_with_ids_and_kinds() {
        let mut d = Design::default();
        // A leaf solid part (a Solid cast to a Part).
        let shape = d.add_shape(ShapeKind::Union, span(), vec![]);
        let leaf = d.add_part(PartKind::Solid(shape), None, span());
        // A purchased norm part.
        let sp = d.add_standard_part(m8x20_cap_screw());
        let norm = d.add_part(PartKind::Standard(sp), None, span());
        // An assembly of the two, joined by one connector.
        let conn = d.add_connector(Connector::new(
            ConnectorKind::Bolted { fastener: sp },
            0,
            0,
            span(),
        ));
        let asm = d.add_part(
            PartKind::Assembly {
                children: vec![leaf, norm],
                connectors: vec![conn],
            },
            None,
            span(),
        );

        assert_eq!(leaf, PartId(0));
        assert_eq!(norm, PartId(1));
        assert_eq!(asm, PartId(2));
        assert_eq!(d.parts.len(), 3);
        // The stored part's id field equals the returned id (the invariant
        // add_part upholds).
        assert_eq!(d.parts[asm.0].id, asm);

        // Leaf vs assembly helpers.
        assert!(d.parts[leaf.0].is_leaf());
        assert!(d.parts[norm.0].is_leaf());
        assert!(!d.parts[asm.0].is_leaf());
        assert_eq!(d.parts[asm.0].children(), &[leaf, norm]);
        assert_eq!(d.parts[asm.0].connectors(), &[conn]);
        // A leaf has no children / connectors.
        assert!(d.parts[leaf.0].children().is_empty());

        // A default design has no parts / connectors (back-compat with the
        // M0/M1/M2/M3 IR).
        let def = Design::default();
        assert!(def.parts.is_empty());
        assert!(def.connectors.is_empty());
    }

    #[test]
    fn a_part_may_carry_a_process_override_null_is_default() {
        let mut d = Design::default();
        let shape = d.add_shape(ShapeKind::Union, span(), vec![]);
        // null process => the default process.
        let default_proc = d.add_part(PartKind::Solid(shape), None, span());
        assert!(d.parts[default_proc.0].process.is_none());
        // An explicit per-part fabrication override.
        let s2 = d.add_shape(ShapeKind::Union, span(), vec![]);
        let overridden = d.add_part(
            PartKind::Solid(s2),
            Some(Process::Fabricated {
                target: "cnc".to_string(),
            }),
            span(),
        );
        assert!(matches!(
            d.parts[overridden.0].process,
            Some(Process::Fabricated { .. })
        ));
    }
}
