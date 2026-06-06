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
//!  - `union` -> [`GeometryBackend::compound`] of its placed inputs (a compound
//!    assembly exports validly even when the solids are merely tangent — the two
//!    gear blanks at their mesh center distance touch but do not overlap, so a
//!    boolean `fuse` there is fragile; a compound is correct and robust).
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
use crate::ir::{Bevel, Design, Envelope, ShapeId, ShapeKind, StandardPart};
use crate::span::Span;

/// An opaque handle to a shape owned by a [`GeometryBackend`]. It is an index
/// into a backend-private arena; it is only meaningful to the backend that
/// produced it. Newtyped so it cannot be confused with a [`ShapeId`] (an IR
/// node) or any other index.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Handle(pub usize);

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

    /// A solid axis-aligned box of the given extents (mm) with one corner at the
    /// origin. (Not used by the M1 examples, but part of the frozen surface so
    /// later builders have a primitive to lower to.)
    fn box3(&mut self, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle>;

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

    /// Extrude a 2D [`crate::sketch::Sketch`] `profile` (in its local `XY` plane)
    /// by `height` mm along `+Z`. A non-zero `twist` (radians, total over the
    /// height) produces a twisted prism (a lofted, progressively-rotated sweep);
    /// zero twist is a straight prism. The real backends build EXACT edges (arcs
    /// and splines stay curves); the default errors so a mock backend need not
    /// implement it.
    fn extrude(
        &mut self,
        _profile: &crate::sketch::Sketch,
        _height: f64,
        _twist: f64,
    ) -> GeometryResult<Handle> {
        Err(GeometryError::new(
            "this backend does not build extrusions (extrude unimplemented)",
        ))
    }

    /// Revolve a 2D [`crate::sketch::Sketch`] `profile` about the `+Z` axis by
    /// `angle` radians. The profile is interpreted as `(radius = u, height = v)`
    /// in the `XZ` plane (every `u >= 0`); `angle = 2π` is a full solid of
    /// revolution. The default errors so a mock backend need not implement it.
    fn revolve(
        &mut self,
        _profile: &crate::sketch::Sketch,
        _angle: f64,
    ) -> GeometryResult<Handle> {
        Err(GeometryError::new(
            "this backend does not build revolutions (revolve unimplemented)",
        ))
    }

    /// Loft (skin) a solid through 2D sketch `sections`, each placed at its given
    /// `z` height in the `XY` plane, in order. At least two sections. The default
    /// errors so a mock backend need not implement it.
    fn loft(&mut self, _sections: &[(crate::sketch::Sketch, f64)]) -> GeometryResult<Handle> {
        Err(GeometryError::new(
            "this backend does not build lofts (loft unimplemented)",
        ))
    }

    /// Boolean difference `a − b`: the solid `a` with the solid `b` removed.
    fn cut(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle>;

    /// Boolean union `a ∪ b`: the solids fused into one.
    fn fuse(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle>;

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

    /// A compound assembly of `parts` — a single shape grouping several solids
    /// without a boolean merge. Exports validly even when the parts are merely
    /// tangent (touching, not overlapping), which a boolean `fuse` is not robust
    /// against.
    fn compound(&mut self, parts: &[Handle]) -> GeometryResult<Handle>;

    /// The minimal distance (mm) between solids `a` and `b`. `0.0` when the two
    /// solids touch or overlap. This is the measurement that discharges a
    /// `clearance(a, b) >= threshold` obligation.
    ///
    /// A backend that cannot measure (e.g. the dependency-free stub) returns an
    /// `Err`, which the M2 discharge engine maps to an *indeterminate* result —
    /// never a silent pass.
    fn distance(&mut self, a: Handle, b: Handle) -> GeometryResult<f64>;

    /// The volume (mm³) of the boolean intersection (common part) of solids `a`
    /// and `b`. `0.0` (or a value within a small epsilon of it) when the two
    /// solids do not interpenetrate. A positive value means they interfere. This
    /// is the measurement that discharges a `no_interference` /
    /// `interference(a, b) <= 0` obligation.
    ///
    /// A backend that cannot measure returns an `Err`, which the discharge engine
    /// maps to an *indeterminate* result — never a silent pass.
    fn common_volume(&mut self, a: Handle, b: Handle) -> GeometryResult<f64>;

    /// The volume (mm³) of a single solid `h`. This is the measurement the
    /// Milestone-5 optimizer turns into a MASS objective (`mass = volume *
    /// density`), so it can search a design param for the lightest / least-material
    /// feasible value.
    ///
    /// The OCCT backend measures it with `BRepGProp::VolumeProperties` +
    /// `GProp_GProps::Mass` (a finiteness-guarded, exception-safe shim call, like
    /// [`GeometryBackend::common_volume`]). A backend that cannot measure (the
    /// dependency-free [`StubBackend`]) returns an `Err`, which the optimizer must
    /// treat as the mass being UNAVAILABLE / indeterminate — never a fabricated
    /// number. The returned value is guaranteed finite and non-negative.
    fn volume(&mut self, h: Handle) -> GeometryResult<f64>;

    /// Export shape `h` to a STEP file at `path` (an ISO-10303-21 part file).
    fn write_step(&mut self, h: Handle, path: &std::path::Path) -> GeometryResult<()>;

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
    Cylinder { diameter: f64, height: f64 },
    /// `box3(dx, dy, dz)`.
    Box { dx: f64, dy: f64, dz: f64 },
    /// `cut(a, b)`.
    Cut { a: Handle, b: Handle },
    /// `fuse(a, b)`.
    Fuse { a: Handle, b: Handle },
    /// `translate(h, dx, dy, dz)`.
    Translate {
        inner: Handle,
        dx: f64,
        dy: f64,
        dz: f64,
    },
    /// `rotate_z(h, angle)`.
    RotateZ { inner: Handle, angle: f64 },
    /// `compound(parts)`.
    Compound { parts: Vec<Handle> },
    /// `gear_prism(profile, height, twist)` — an extruded gear (the stub records
    /// the point count + height + twist, not the geometry).
    GearPrism {
        points: usize,
        height: f64,
        twist: f64,
    },
    /// `extrude(profile, height, twist)` — the stub records the tessellated profile
    /// point count + height + twist, not the geometry.
    Extrude {
        points: usize,
        height: f64,
        twist: f64,
    },
    /// `revolve(profile, angle)` — records the profile point count + sweep angle.
    Revolve { points: usize, angle: f64 },
    /// `loft(sections)` — records the number of sections.
    Loft { sections: usize },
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
    /// The recorded construction nodes, indexed by `Handle.0`. Insertion-ordered
    /// (deterministic), never a `HashMap`.
    nodes: Vec<StubNode>,
}

impl StubBackend {
    /// A fresh, empty stub backend.
    pub fn new() -> Self {
        StubBackend { nodes: Vec::new() }
    }

    /// The recorded construction nodes, in creation order. For tests/inspection.
    pub fn nodes(&self) -> &[StubNode] {
        &self.nodes
    }

    /// The node a handle refers to, if it is in range.
    pub fn node(&self, h: Handle) -> Option<&StubNode> {
        self.nodes.get(h.0)
    }

    /// Push a node and return its handle.
    fn push(&mut self, node: StubNode) -> Handle {
        let h = Handle(self.nodes.len());
        self.nodes.push(node);
        h
    }

    /// Validate that a handle is in range, or return a backend error (never a
    /// panic / out-of-bounds).
    fn require(&self, h: Handle) -> GeometryResult<()> {
        if h.0 < self.nodes.len() {
            Ok(())
        } else {
            Err(GeometryError::new(format!(
                "stub backend: handle {} is out of range",
                h.0
            )))
        }
    }
}

impl GeometryBackend for StubBackend {
    fn cylinder(&mut self, diameter: f64, height: f64) -> GeometryResult<Handle> {
        Ok(self.push(StubNode::Cylinder { diameter, height }))
    }

    fn box3(&mut self, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
        Ok(self.push(StubNode::Box { dx, dy, dz }))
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

    fn extrude(
        &mut self,
        profile: &crate::sketch::Sketch,
        height: f64,
        twist: f64,
    ) -> GeometryResult<Handle> {
        let points = profile.tessellate().len();
        if points < 3 {
            return Err(GeometryError::new(
                "stub backend: extrude() needs a profile with at least 3 points",
            ));
        }
        Ok(self.push(StubNode::Extrude {
            points,
            height,
            twist,
        }))
    }

    fn revolve(
        &mut self,
        profile: &crate::sketch::Sketch,
        angle: f64,
    ) -> GeometryResult<Handle> {
        let points = profile.tessellate().len();
        if points < 3 {
            return Err(GeometryError::new(
                "stub backend: revolve() needs a profile with at least 3 points",
            ));
        }
        Ok(self.push(StubNode::Revolve { points, angle }))
    }

    fn loft(&mut self, sections: &[(crate::sketch::Sketch, f64)]) -> GeometryResult<Handle> {
        if sections.len() < 2 {
            return Err(GeometryError::new(
                "stub backend: loft() needs at least 2 sections",
            ));
        }
        Ok(self.push(StubNode::Loft {
            sections: sections.len(),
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
        Err(GeometryError::new(
            "stub backend: volume() is unmeasurable without a real kernel (built without OCCT)",
        )
        .with_code("E0412"))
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
    std::fs::write(path, bytes).map_err(|e| {
        GeometryError::new(format!("cannot write `{}`: {}", path.display(), e))
    })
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
///  - [`ShapeKind::Union`] -> [`GeometryBackend::compound`] of its placed inputs.
///    Each member is placed by the CONNECTOR-DERIVED solve
///    ([`crate::assembly::build_graph`] + [`crate::assembly::solve`]) — the
///    authoritative positioner — not a local heuristic: a gear-mesh union sits its
///    mated gear at the derived `center_distance = module*(z1+z2)/2`, a bolted/face
///    mate stacks the part flush along the shared axis, all read from the IR. A
///    compound (not a boolean fuse) is used because tangent solids fuse fragilely
///    but compound cleanly.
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

/// Lower a SPECIFIC root shape (rather than the heuristic [`assembly_root`]).
///
/// `build -o` exports the FIRST emitted deliverable's shape (the documented default
/// deliverable), which [`crate::eval::EmittedDeliverable::shape`] records. When there
/// are multiple emits or a trailing un-consumed shape, the `assembly_root` heuristic
/// (last un-consumed shape) can pick the WRONG artifact; pinning the export to the
/// recorded emit shape fixes that. Falls back to [`lower`] when the caller has no
/// recorded shape (e.g. a pure purchased part). Returns the root [`Handle`] or
/// localized diagnostics — never a panic; an out-of-range id is E0401.
pub fn lower_root(
    design: &Design,
    root: ShapeId,
    backend: &mut impl GeometryBackend,
) -> Result<Handle, Vec<Diagnostic>> {
    if design.shapes.get(root.0).is_none() {
        return Err(vec![Diagnostic::error(
            "the emitted deliverable refers to a shape that is not in the built design",
            Span::new(0, 0),
        )
        .with_code("E0401")]);
    }
    let mut lowerer = Lowerer {
        design,
        backend,
        cache: vec![None; design.shapes.len()],
        placements: Vec::new(),
    };
    match lowerer.lower_shape(root) {
        Ok(Some(h)) => Ok(h),
        Ok(None) => Err(vec![Diagnostic::error(
            "the emitted deliverable's shape is a construction datum, not a solid",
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
pub fn lower_with_placements(
    design: &Design,
    backend: &mut impl GeometryBackend,
) -> Result<(Handle, Placements), Vec<Diagnostic>> {
    let root = match assembly_root(design) {
        Some(r) => r,
        None => {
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
                    .map(|h| (h, Vec::new()))
                    .map_err(|e| vec![e.into_diagnostic(part.span)]);
            }
            return Err(vec![Diagnostic::error(
                "no geometry to build: the design produced no solid shape",
                Span::new(0, 0),
            )
            .with_code("E0400")]);
        }
    };
    let mut lowerer = Lowerer {
        design,
        backend,
        // `cache[i]` is the lowered handle for shape `ShapeId(i)`, once built.
        cache: vec![None; design.shapes.len()],
        placements: Vec::new(),
    };
    match lowerer.lower_shape(root) {
        Ok(Some(h)) => {
            // The root itself is a placed member (covers a single-part design,
            // where the root is the deliverable part rather than a union). Record
            // it last so an explicit union-member placement (recorded first) wins
            // a lookup, but a single-part root is still resolvable.
            let mut placements = lowerer.placements;
            if placement_of(&placements, root).is_none() {
                placements.push((root, h));
            }
            Ok((h, placements))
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

/// Find the assembly root: the LAST shape that is not consumed as an input by any
/// other shape. The evaluator builds shapes in dependency order and appends the
/// assembly entry-point's result last, so the final un-consumed shape is the
/// deliverable. Returns `None` if the design has no shapes.
fn assembly_root(design: &Design) -> Option<ShapeId> {
    if design.shapes.is_empty() {
        return None;
    }
    // Mark every shape that appears as someone's input.
    let mut consumed = vec![false; design.shapes.len()];
    for s in &design.shapes {
        for input in &s.inputs {
            if let Some(slot) = consumed.get_mut(input.0) {
                *slot = true;
            }
        }
    }
    // Prefer the LAST un-consumed *solid* shape (skip bare axes, which are datums) so
    // a trailing un-consumed datum (e.g. a stray `datum_z()` after the deliverable)
    // does not become the root and make lower()/discharge fail with "root is a datum"
    // despite a valid solid. If every un-consumed shape IS an axis, fall back to the
    // last un-consumed shape so the caller can still report a precise "root is a
    // datum" error (a genuinely axis-only design).
    let mut last_solid: Option<ShapeId> = None;
    let mut last_any: Option<ShapeId> = None;
    for (i, s) in design.shapes.iter().enumerate() {
        if consumed[i] {
            continue;
        }
        last_any = Some(s.id);
        if !matches!(s.kind, ShapeKind::Axis) {
            last_solid = Some(s.id);
        }
    }
    last_solid.or(last_any)
}

// ---------------------------------------------------------------------------
// Symbolic axis-aligned bounding box (kernel-agnostic)
// ---------------------------------------------------------------------------

/// An axis-aligned bounding box in millimetres, `[min, max]` per axis (`[x, y, z]`).
/// Computed SYMBOLICALLY from the IR (no kernel) so the packaging pocket lowers on
/// BOTH the dependency-free [`StubBackend`] and the OCCT backend with no new FFI.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Aabb {
    /// The minimum corner `[x, y, z]` (mm).
    pub min: [f64; 3],
    /// The maximum corner `[x, y, z]` (mm).
    pub max: [f64; 3],
}

impl Aabb {
    /// The extent (size) along each axis, `[dx, dy, dz]`.
    pub fn extents(&self) -> [f64; 3] {
        [
            self.max[0] - self.min[0],
            self.max[1] - self.min[1],
            self.max[2] - self.min[2],
        ]
    }

    /// Whether every coordinate is finite and the box is non-degenerate (positive
    /// extent on every axis).
    pub fn is_valid(&self) -> bool {
        let finite = self.min.iter().chain(self.max.iter()).all(|v| v.is_finite());
        let positive = self
            .extents()
            .iter()
            .all(|&e| e.is_finite() && e > 0.0);
        finite && positive
    }

    /// The union (smallest enclosing box) of two boxes.
    fn union(self, other: Aabb) -> Aabb {
        Aabb {
            min: [
                self.min[0].min(other.min[0]),
                self.min[1].min(other.min[1]),
                self.min[2].min(other.min[2]),
            ],
            max: [
                self.max[0].max(other.max[0]),
                self.max[1].max(other.max[1]),
                self.max[2].max(other.max[2]),
            ],
        }
    }

    /// Translate the box by `(dx, dy, dz)`.
    fn translated(self, dx: f64, dy: f64, dz: f64) -> Aabb {
        Aabb {
            min: [self.min[0] + dx, self.min[1] + dy, self.min[2] + dz],
            max: [self.max[0] + dx, self.max[1] + dy, self.max[2] + dz],
        }
    }
}

/// Compute the SYMBOLIC axis-aligned bounding box of an IR shape, kernel-agnostic.
///
/// This reads the parametric IR directly rather than building geometry, so a
/// packaging [`ShapeKind::Pocket`] can be sized without an OCCT `Bnd_Box` (no new
/// C++). Per shape:
///
///  - **cylinder**: `x, y ∈ [−d/2, d/2]`, `z ∈ [0, h]` (built on `+Z`, base at 0).
///  - **gear**: `x, y ∈ [−tip, tip]`, `z ∈ [0, width]` (`tip = module·(teeth+2)/2`).
///  - **extrude**: the profile's XY bounds, `z ∈ [0, height]`. A twisted extrude
///    grows radially, so its XY box is the profile's circumradius (a conservative,
///    valid superset).
///  - **revolve**: `x, y ∈ [−max_u, max_u]` (sweep about `+Z`), `z` = the profile's
///    v-range (for a partial sweep this is still a valid superset).
///  - **loft**: the union of each section's XY bounds at its z (a valid superset of
///    the skinned solid).
///  - **bore_hole**: the blank's box (drilling never grows the envelope).
///  - **union**: the union of its members' boxes, placed by the connector solver
///    (mirroring [`Lowerer::lower_union`]) so the box matches the exported assembly.
///  - **pocket**: the block it produces (cavity grown by the wall) — so a pocket of
///    a pocket is still bounded; rarely needed but kept total.
///  - **axis / opaque**: no box (`None`).
///
/// Returns `None` for a shape with no derivable box (an axis, an opaque stub, a
/// dangling id, or a degenerate/non-finite parameter). Visited-guarded so a future
/// cyclic IR producer cannot stack-overflow.
pub fn shape_aabb(design: &Design, shape: ShapeId) -> Option<Aabb> {
    let mut visited = vec![false; design.shapes.len()];
    shape_aabb_inner(design, shape, &mut visited)
}

fn shape_aabb_inner(design: &Design, shape: ShapeId, visited: &mut [bool]) -> Option<Aabb> {
    let s = design.shapes.get(shape.0)?;
    if visited.get(shape.0).copied().unwrap_or(true) {
        return None;
    }
    if let Some(slot) = visited.get_mut(shape.0) {
        *slot = true;
    }
    let aabb = match &s.kind {
        ShapeKind::Cylinder { diameter, height } => {
            let r = diameter.value / 2.0;
            Aabb {
                min: [-r, -r, 0.0],
                max: [r, r, height.value],
            }
        }
        ShapeKind::Gear {
            module,
            teeth,
            width,
            ..
        } => {
            // The tip radius bounds the gear in XY: addendum = pitch + module =
            // module·teeth/2 + module = module·(teeth + 2)/2.
            let tip = module.value * (teeth.value + 2.0) / 2.0;
            Aabb {
                min: [-tip, -tip, 0.0],
                max: [tip, tip, width.value],
            }
        }
        ShapeKind::Extrude {
            profile,
            height,
            twist,
        } => {
            let (lo, hi) = profile.bounds();
            // A twisted prism rotates the section about the origin as it rises, so a
            // tight XY box is the profile's CIRCUMRADIUS (its farthest point from the
            // origin) — a conservative, valid superset.
            if twist.value.abs() > 1e-12 {
                let rad = profile
                    .tessellate()
                    .iter()
                    .map(|p| (p.x * p.x + p.y * p.y).sqrt())
                    .fold(0.0_f64, f64::max);
                Aabb {
                    min: [-rad, -rad, 0.0],
                    max: [rad, rad, height.value],
                }
            } else {
                Aabb {
                    min: [lo.x, lo.y, 0.0],
                    max: [hi.x, hi.y, height.value],
                }
            }
        }
        ShapeKind::Revolve { profile, .. } => {
            // u (local-x) is the radius from +Z; the swept solid spans [−max_u, max_u]
            // in X and Y (a valid superset for a partial sweep). v -> Z.
            let (lo, hi) = profile.bounds();
            let max_u = hi.x.abs().max(lo.x.abs());
            Aabb {
                min: [-max_u, -max_u, lo.y],
                max: [max_u, max_u, hi.y],
            }
        }
        ShapeKind::Loft { sections } => {
            let mut acc: Option<Aabb> = None;
            for (profile, z) in sections {
                let (lo, hi) = profile.bounds();
                let box_at = Aabb {
                    min: [lo.x, lo.y, z.value],
                    max: [hi.x, hi.y, z.value],
                };
                acc = Some(match acc {
                    Some(a) => a.union(box_at),
                    None => box_at,
                });
            }
            acc?
        }
        ShapeKind::BoreHole { .. } => {
            let blank = *s.inputs.first()?;
            shape_aabb_inner(design, blank, visited)?
        }
        ShapeKind::Union => {
            // Place each member by the connector-derived solve (as lower_union does),
            // then union the placed member boxes, so the box matches the exported
            // assembly. If the solver cannot place a member, fall back to its
            // un-placed box (a conservative, still-valid superset).
            let graph = crate::assembly::build_graph(design);
            let solved = crate::assembly::solve(design, &graph);
            let mut acc: Option<Aabb> = None;
            for &input in &s.inputs {
                let Some(mut member) = shape_aabb_inner(design, input, visited) else {
                    continue;
                };
                if let Some(tf) = graph
                    .parts
                    .iter()
                    .find(|p| p.shape == input)
                    .and_then(|p| solved.placement(p.index))
                {
                    if tf.is_finite() {
                        let [dx, dy, dz] = tf.trans;
                        member = member.translated(dx, dy, dz);
                    }
                }
                acc = Some(match acc {
                    Some(a) => a.union(member),
                    None => member,
                });
            }
            acc?
        }
        ShapeKind::Pocket { clearance, bevel } => {
            // A pocket of a pocket: bound it by the block it produces (the cavity
            // grown by the wall). Reuse the same sizing the lowering uses.
            let part = *s.inputs.first()?;
            let inner = shape_aabb_inner(design, part, visited)?;
            let (block, _cavity) = pocket_boxes(&inner, clearance.value, bevel.as_ref())?;
            block
        }
        ShapeKind::Axis | ShapeKind::Opaque => return None,
    };
    if aabb.is_valid() {
        Some(aabb)
    } else {
        None
    }
}

/// Derive a pocket's `(block, cavity)` boxes from the part's AABB and the clearance.
///
/// The cavity = the part's box grown by `clearance` on every side. The block = the
/// cavity grown by a wall thickness `wall = max(2mm, clearance·2)` on every side.
/// Both share the same min corner is NOT required — the cavity is centred inside
/// the block. Returns `None` on a non-finite/degenerate result. The `bevel`
/// argument is accepted for symmetry with the lowering but does not change the box
/// sizes (the lead-in only flares the existing opening).
fn pocket_boxes(part: &Aabb, clearance: f64, _bevel: Option<&Bevel>) -> Option<(Aabb, Aabb)> {
    if !clearance.is_finite() || clearance < 0.0 {
        return None;
    }
    let cavity = Aabb {
        min: [
            part.min[0] - clearance,
            part.min[1] - clearance,
            part.min[2] - clearance,
        ],
        max: [
            part.max[0] + clearance,
            part.max[1] + clearance,
            part.max[2] + clearance,
        ],
    };
    let wall = (2.0_f64).max(clearance * 2.0);
    let block = Aabb {
        min: [
            cavity.min[0] - wall,
            cavity.min[1] - wall,
            cavity.min[2] - wall,
        ],
        max: [
            cavity.max[0] + wall,
            cavity.max[1] + wall,
            cavity.max[2] + wall,
        ],
    };
    if cavity.is_valid() && block.is_valid() {
        Some((block, cavity))
    } else {
        None
    }
}

/// Build a CCW rectangle [`crate::sketch::Sketch::Path`] from `(x0, y0)` (the lower-left
/// corner) to `(x1, y1)` (the upper-right corner) in the XY plane. Used to build the
/// two rectangle profiles of a pocket's frustum lead-in. Returns a localized
/// diagnostic if the corners are non-finite or the rectangle is degenerate.
fn rect_sketch(
    x0: f64,
    y0: f64,
    x1: f64,
    y1: f64,
    span: Span,
) -> Result<crate::sketch::Sketch, Diagnostic> {
    use crate::sketch::{PathSeg, Point2, Sketch};
    for v in [x0, y0, x1, y1] {
        finite_param(v, "bevel rectangle corner", span)?;
    }
    if !(x1 > x0 && y1 > y0) {
        return Err(Diagnostic::error(
            "a bevel rectangle is degenerate (non-positive width or height)",
            span,
        )
        .with_code("E0408"));
    }
    // CCW: lower-left -> lower-right -> upper-right -> upper-left (auto-closes).
    let sketch = Sketch::path(
        Point2::new(x0, y0),
        vec![
            PathSeg::Line(Point2::new(x1, y0)),
            PathSeg::Line(Point2::new(x1, y1)),
            PathSeg::Line(Point2::new(x0, y1)),
        ],
    );
    if let Err(e) = sketch.validate() {
        return Err(
            Diagnostic::error(format!("invalid bevel rectangle: {e}"), span).with_code("E0408"),
        );
    }
    Ok(sketch)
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
    let first = iter.next().ok_or_else(|| {
        GeometryError::new("stacked-cylinder envelope has no segments to build")
    })?;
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

/// The walker that lowers one shape (and, recursively, its inputs).
struct Lowerer<'a, B: GeometryBackend> {
    design: &'a Design,
    backend: &'a mut B,
    cache: Vec<Option<Handle>>,
    /// The placed handle of each top-level union member, recorded as the union is
    /// lowered (see [`Placements`]). Empty for a design with no union root.
    placements: Placements,
}

impl<B: GeometryBackend> Lowerer<'_, B> {
    /// Lower one IR shape to a backend handle. Returns `Ok(None)` for a pure
    /// construction datum (an axis), which has no geometry. Memoized: a shape
    /// referenced by several parents is built once.
    fn lower_shape(&mut self, id: ShapeId) -> Result<Option<Handle>, Diagnostic> {
        if let Some(Some(h)) = self.cache.get(id.0) {
            return Ok(Some(*h));
        }
        let shape = self.design.shapes.get(id.0).ok_or_else(|| {
            Diagnostic::error(
                format!("internal error: dangling shape id {}", id.0),
                Span::new(0, 0),
            )
            .with_code("E0402")
        })?;
        let span = shape.span;

        let handle = match &shape.kind {
            ShapeKind::Axis => {
                // A datum, not geometry: nothing to build.
                return Ok(None);
            }
            ShapeKind::Cylinder { diameter, height } => {
                finite_param(diameter.value, "cylinder diameter", span)?;
                finite_param(height.value, "cylinder height", span)?;
                self.backend
                    .cylinder(diameter.value, height.value)
                    .map_err(|e| e.into_diagnostic(span))?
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
                    return Err(Diagnostic::error("a gear needs at least one tooth", span)
                        .with_code("E0404"));
                }
                // Positivity: a non-positive module/width (or an out-of-range pressure
                // angle) would build a degenerate/inverted profile and silently poison
                // pitch_diameter / center_distance. Reject it, like cylinder/box do.
                if module.value <= 0.0 || width.value <= 0.0 {
                    return Err(Diagnostic::error(
                        "a gear's module and width must be positive",
                        span,
                    )
                    .with_code("E0404"));
                }
                // Pressure angle in (0°, 85°): at 0 the base = pitch (no involute), near
                // 90° the base → 0 and the flank degenerates.
                if pressure_angle.value <= 0.0 || pressure_angle.value >= 85.0_f64.to_radians() {
                    return Err(Diagnostic::error(
                        "a gear's pressure angle must be between 0° and 85°",
                        span,
                    )
                    .with_code("E0404"));
                }
                // Cap the helix angle: twist = width·tan(β)/r grows without bound as
                // β → 90°, and a steep helix makes the lofted sweep explosive. 45° is
                // already beyond any practical helical gear.
                if helix_angle.value.abs() > 45.0_f64.to_radians() {
                    return Err(Diagnostic::error(
                        "a gear's helix angle must be at most 45° (a steeper helix makes \
                         the tooth sweep impractical and the loft prohibitively large)",
                        span,
                    )
                    .with_code("E0421"));
                }
                let z = teeth.value.round() as u32;
                let profile =
                    crate::gear::involute_profile(module.value, z, pressure_angle.value);
                let r = crate::gear::gear_radii(module.value, z, pressure_angle.value);
                let twist = crate::gear::helix_twist(width.value, helix_angle.value, r.pitch);
                self.backend
                    .gear_prism(&profile, width.value, twist)
                    .map_err(|e| e.into_diagnostic(span))?
            }
            ShapeKind::BoreHole { bore } => self.lower_bore_hole(shape, bore.value, span)?,
            ShapeKind::Union => self.lower_union(shape, span)?,
            ShapeKind::Extrude {
                profile,
                height,
                twist,
            } => {
                finite_param(height.value, "extrude height", span)?;
                finite_param(twist.value, "extrude twist", span)?;
                if height.value <= 0.0 {
                    return Err(Diagnostic::error(
                        "an extrusion height must be positive",
                        span,
                    )
                    .with_code("E0430"));
                }
                if let Err(e) = profile.validate() {
                    return Err(Diagnostic::error(
                        format!("invalid extrude profile: {e}"),
                        span,
                    )
                    .with_code("E0431"));
                }
                self.backend
                    .extrude(profile, height.value, twist.value)
                    .map_err(|e| e.into_diagnostic(span))?
            }
            ShapeKind::Revolve { profile, angle } => {
                finite_param(angle.value, "revolve angle", span)?;
                let full = 2.0 * std::f64::consts::PI;
                if angle.value <= 0.0 || angle.value > full + 1e-9 {
                    return Err(Diagnostic::error(
                        "a revolve angle must be in (0°, 360°]",
                        span,
                    )
                    .with_code("E0432"));
                }
                if let Err(e) = profile.validate() {
                    return Err(Diagnostic::error(
                        format!("invalid revolve profile: {e}"),
                        span,
                    )
                    .with_code("E0431"));
                }
                // u is the radius from the +Z axis. A PARTIAL revolve (angle < 360°)
                // of an axis-touching profile makes a degenerate zero-radius edge, so
                // the profile must be strictly off-axis (min_u > 0). A FULL revolve
                // (>= 360°) may touch the axis (a sphere), so min_u >= 0 suffices.
                let is_full = angle.value >= full - 1e-9;
                let min_u = profile.min_u();
                if is_full {
                    if min_u < -1e-9 {
                        return Err(Diagnostic::error(
                            "a revolved profile must lie at radius >= 0 (u is the radius from \
                             the +Z axis; no point may have a negative local-x); shift the \
                             profile off the axis",
                            span,
                        )
                        .with_code("E0433"));
                    }
                } else if min_u <= 1e-6 {
                    return Err(Diagnostic::error(
                        "a partial revolve needs a profile strictly off the axis (u is the \
                         radius from the +Z axis; a partial sweep of an axis-touching profile \
                         makes a degenerate zero-radius edge); shift the profile off the axis \
                         or sweep a full 360°",
                        span,
                    )
                    .with_code("E0433"));
                }
                self.backend
                    .revolve(profile, angle.value)
                    .map_err(|e| e.into_diagnostic(span))?
            }
            ShapeKind::Loft { sections } => {
                if sections.len() < 2 {
                    return Err(Diagnostic::error(
                        "a loft needs at least 2 sections",
                        span,
                    )
                    .with_code("E0434"));
                }
                let mut secs = Vec::with_capacity(sections.len());
                for (idx, (profile, z)) in sections.iter().enumerate() {
                    finite_param(z.value, "loft section height", span)?;
                    if let Err(e) = profile.validate() {
                        return Err(Diagnostic::error(
                            format!("invalid loft section profile: {e}"),
                            span,
                        )
                        .with_code("E0431"));
                    }
                    // Loft skins in ARRAY ORDER (not sorted): each section's z must be
                    // strictly above the previous one. Finite-safe compare (both z are
                    // already finite-checked above), via total_cmp — never
                    // partial_cmp().unwrap() nor a negated partial-order operator.
                    if let Some((_, prev_z)) = secs.last() {
                        let prev_z: f64 = *prev_z;
                        if z.value.total_cmp(&prev_z) != std::cmp::Ordering::Greater {
                            return Err(Diagnostic::error(
                                format!(
                                    "loft sections must have strictly increasing z; section #{} \
                                     at {} is not above section #{} at {}",
                                    idx,
                                    crate::ir::format_value(z.value),
                                    idx - 1,
                                    crate::ir::format_value(prev_z)
                                ),
                                span,
                            )
                            .with_code("E0437"));
                        }
                    }
                    secs.push((profile.clone(), z.value));
                }
                self.backend
                    .loft(&secs)
                    .map_err(|e| e.into_diagnostic(span))?
            }
            ShapeKind::Pocket { clearance, bevel } => {
                self.lower_pocket(shape, clearance.value, bevel.as_ref(), span)?
            }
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
        // Validate the bore against the blank's outer diameter BEFORE cutting. A bore
        // <= 0 is degenerate; a bore >= the blank's OD cuts a same-or-larger-diameter
        // cutter, erasing the solid into an empty/degenerate body that would still
        // cross the FFI and be mis-read by the classifier as a valid axisymmetric
        // turnable part. Read the blank's OD via the symbolic pitch diameter (a clean
        // cylindrical OD), falling back to the symbolic bounding-box XY extent (the
        // larger of the X/Y spans) for a non-pitch blank. When no OD can be read we
        // skip the upper-bound check (we still reject a non-positive bore) rather than
        // refuse a buildable bore on an unreadable blank.
        if bore <= 0.0 {
            return Err(Diagnostic::error(
                format!(
                    "bore diameter {} must be positive and smaller than the blank's outer \
                     diameter",
                    crate::ir::format_value(bore)
                ),
                span,
            )
            .with_code("E0541"));
        }
        let blank_outer_diameter = crate::geom_stub::pitch_diameter(self.design, blank_id)
            .map(|q| q.value)
            .or_else(|| {
                shape_aabb(self.design, blank_id).and_then(|a| {
                    let ext = a.extents();
                    let xy = ext[0].max(ext[1]);
                    if xy.is_finite() && xy > 0.0 {
                        Some(xy)
                    } else {
                        None
                    }
                })
            });
        if let Some(od) = blank_outer_diameter {
            if bore >= od {
                return Err(Diagnostic::error(
                    format!(
                        "bore diameter {} must be positive and smaller than the blank's outer \
                         diameter {}",
                        crate::ir::format_value(bore),
                        crate::ir::format_value(od)
                    ),
                    span,
                )
                .with_code("E0541"));
            }
        }
        // The cutter must be at least as tall as the blank to punch through. Read
        // the blank's height from the IR; add a margin on each end so the boolean
        // produces clean through-faces rather than a coincident-face sliver.
        //
        // `blank_height` reads a few primitive heights directly (cylinder / gear /
        // extrude / pocket / a drilled blank). For ANY OTHER blank (e.g. a revolve,
        // a loft, a union) it returns `None`. Silently substituting `0.0` there made
        // a ~2mm cutter — a SHALLOW POCKET, not a through-bore (E0540 root cause). So
        // we fall back to the blank's symbolic bounding-box Z-extent (kernel-agnostic,
        // reads the IR; `shape_aabb` covers cylinder/extrude/revolve/bore_hole/gear/
        // union/loft/pocket). Only when even THAT is unavailable — a truly unknown
        // blank envelope — do we refuse, with a localized E0540, rather than drill a
        // silently-wrong shallow hole.
        let blank_height = match self.blank_height(blank_id) {
            Some(h) => h,
            None => match shape_aabb(self.design, blank_id).map(|a| a.extents()[2]) {
                Some(z) if z.is_finite() && z > 0.0 => z,
                _ => {
                    return Err(Diagnostic::error(
                        "cannot determine the blank's height to size a through-bore cutter \
                         (the blank has no readable height and no derivable bounding-box \
                         Z-extent); refusing to drill a silently-shallow hole",
                        span,
                    )
                    .with_code("E0540"))
                }
            },
        };
        let margin = 1.0_f64.max(blank_height * 0.1);
        let cutter_height = blank_height + 2.0 * margin;
        finite_param(bore, "bore diameter", span)?;
        finite_param(cutter_height, "bore cutter height", span)?;
        let cutter = self
            .backend
            .cylinder(bore, cutter_height)
            .map_err(|e| e.into_diagnostic(span))?;
        // Lower the cutter so it overlaps the blank below `Z = 0` too.
        let cutter = self
            .backend
            .translate(cutter, 0.0, 0.0, -margin)
            .map_err(|e| e.into_diagnostic(span))?;
        self.backend
            .cut(blank, cutter)
            .map_err(|e| e.into_diagnostic(span))
    }

    /// Lower a `union(a, b, ...)` to a [`GeometryBackend::compound`] of its placed
    /// members, applying the CONNECTOR-DERIVED SOLVED transforms (Milestone 4).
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
    fn lower_union(
        &mut self,
        shape: &crate::ir::Shape,
        span: Span,
    ) -> Result<Handle, Diagnostic> {
        if shape.inputs.is_empty() {
            return Err(
                Diagnostic::error("union has no members to combine", span).with_code("E0406"),
            );
        }

        // Build + solve the assembly graph ONCE. The graph's members are the union
        // inputs in order, so member index == position in `shape.inputs`.
        let graph = crate::assembly::build_graph(self.design);
        // A gear train the closed-form solver cannot place (3+ meshing gears — the
        // IR carries no mesh bearing angle) is REJECTED here rather than built with
        // wrong, collinearly-stacked geometry. A single gear pair is never flagged.
        let train_diags = crate::assembly::gear_train_diagnostics(self.design, &graph);
        if let Some(first) = train_diags.into_iter().next() {
            return Err(first);
        }
        let solved = crate::assembly::solve(self.design, &graph);

        let mut placed: Vec<Handle> = Vec::with_capacity(shape.inputs.len());
        for &input in &shape.inputs {
            let member = self.lower_shape(input)?.ok_or_else(|| {
                Diagnostic::error(
                    "union member is a construction datum, not a solid",
                    span,
                )
                .with_code("E0407")
            })?;
            // The solved transform for this member (identity if unsolved).
            let tf = self
                .member_transform(&graph, &solved, input)
                .unwrap_or(crate::assembly::Transform::IDENTITY);
            let placed_member = self.apply_transform(member, &tf, span)?;
            placed.push(placed_member);
            // Record the member's PLACED handle against the IR shape it was built
            // from, so the discharge engine / collision check can measure it in
            // assembly position.
            self.placements.push((input, placed_member));
        }
        if placed.len() == 1 {
            // A single-member union is just that member.
            return Ok(placed[0]);
        }
        self.backend
            .compound(&placed)
            .map_err(|e| e.into_diagnostic(span))
    }

    /// Lower a `pocket(part, clearance, [bevel])` / `packaging(...)` to a PACKAGING
    /// CAVITY: an enclosing block with the part's (clearance-grown) bounding box cut
    /// out, plus an optional truncated-pyramid (frustum) lead-in cut at the opening.
    ///
    /// Built from EXISTING backend ops only — `box3` + `translate` + `cut` (and, for
    /// the bevel, `loft` + `cut`) — so it lowers on both the dependency-free
    /// [`StubBackend`] and the OCCT backend with NO new shim method. The cavity is
    /// the NEGATIVE of the part's BOUNDING BOX (the LOCKED AABB+clearance
    /// approximation — a true Minkowski offset of an arbitrary b-rep is out of
    /// scope).
    ///
    /// The part (`inputs[0]`) is lowered to a real handle first (so on OCCT it is a
    /// genuine solid in the arena, on the stub a recorded node); its AABB is then
    /// read SYMBOLICALLY from the IR. Every dimension is finite-guarded before it
    /// reaches the kernel; an unreadable AABP is a clean E0513 (never a panic).
    fn lower_pocket(
        &mut self,
        shape: &crate::ir::Shape,
        clearance: f64,
        bevel: Option<&Bevel>,
        span: Span,
    ) -> Result<Handle, Diagnostic> {
        let part_id = *shape.inputs.first().ok_or_else(|| {
            Diagnostic::error("pocket has no part to size the cavity for", span)
                .with_code("E0513")
        })?;
        // Lower the part so it is a real solid in the backend arena (OCCT: a genuine
        // b-rep; stub: a recorded node). The pocket geometry does not subtract it
        // (the cavity is its bounding box), but lowering it keeps the construction
        // history real and surfaces any error in the part itself.
        let _part = self.lower_shape(part_id)?.ok_or_else(|| {
            Diagnostic::error(
                "pocket's part is a construction datum, not a solid",
                span,
            )
            .with_code("E0510")
        })?;

        finite_param(clearance, "pocket clearance", span)?;
        if clearance < 0.0 {
            return Err(
                Diagnostic::error("a pocket clearance must be >= 0", span).with_code("E0512"),
            );
        }

        // Read the part's bounding box symbolically (kernel-agnostic).
        let part_aabb = shape_aabb(self.design, part_id).ok_or_else(|| {
            Diagnostic::error(
                "cannot compute the part's bounding box, so the packaging cavity cannot be \
                 sized (the part has no derivable axis-aligned extent)",
                span,
            )
            .with_code("E0513")
        })?;

        let (block, cavity) = pocket_boxes(&part_aabb, clearance, bevel).ok_or_else(|| {
            Diagnostic::error(
                "the packaging cavity / block has a non-finite or degenerate dimension",
                span,
            )
            .with_code("E0408")
        })?;

        // Build the block and the cavity as axis-aligned boxes (box3 places one
        // corner at the origin), each translated to its min corner. Finite-guard
        // every extent + offset before it reaches the kernel.
        let block_h = self.boxed(&block, "pocket block", span)?;
        let cavity_h = self.boxed(&cavity, "pocket cavity", span)?;
        let mut result = self
            .backend
            .cut(block_h, cavity_h)
            .map_err(|e| e.into_diagnostic(span))?;

        // The optional insertion lead-in: a frustum cut at the opening (+Z face of
        // the cavity), flaring the mouth wider toward the top so the part guides in.
        if let Some(bevel) = bevel {
            result = self.cut_bevel(result, &cavity, bevel, span)?;
        }
        Ok(result)
    }

    /// Build an axis-aligned box from an [`Aabb`], placed at its min corner. `box3`
    /// makes a box with one corner at the origin; we translate it to `aabb.min`.
    /// Every extent + offset is finite-guarded before it reaches the kernel.
    fn boxed(&mut self, aabb: &Aabb, what: &str, span: Span) -> Result<Handle, Diagnostic> {
        let [dx, dy, dz] = aabb.extents();
        finite_param(dx, what, span)?;
        finite_param(dy, what, span)?;
        finite_param(dz, what, span)?;
        if dx <= 0.0 || dy <= 0.0 || dz <= 0.0 {
            return Err(Diagnostic::error(
                format!("{what} has a non-positive extent"),
                span,
            )
            .with_code("E0408"));
        }
        let h = self
            .backend
            .box3(dx, dy, dz)
            .map_err(|e| e.into_diagnostic(span))?;
        let [mx, my, mz] = aabb.min;
        if mx == 0.0 && my == 0.0 && mz == 0.0 {
            return Ok(h);
        }
        finite_param(mx, what, span)?;
        finite_param(my, what, span)?;
        finite_param(mz, what, span)?;
        self.backend
            .translate(h, mx, my, mz)
            .map_err(|e| e.into_diagnostic(span))
    }

    /// Cut the insertion lead-in (a truncated-pyramid / frustum) from a pocket
    /// `result`, validating the bevel against the `cavity`.
    ///
    /// The frustum sits at the cavity OPENING (its `+Z` face): its bottom rectangle
    /// equals the cavity cross-section (so it meets the cavity walls cleanly) and its
    /// top rectangle is grown by `lead = depth·tan(angle)` on each side, over a
    /// height of `depth`. Cutting it widens the mouth toward the top — the lead-in.
    /// Built from two rectangle [`crate::sketch::Sketch`]es + [`GeometryBackend::loft`]
    /// + a [`GeometryBackend::cut`] (DRY: the M9b loft op), NOT a kernel chamfer.
    fn cut_bevel(
        &mut self,
        result: Handle,
        cavity: &Aabb,
        bevel: &Bevel,
        span: Span,
    ) -> Result<Handle, Diagnostic> {
        let angle = bevel.angle.value;
        let depth = bevel.depth.value;
        finite_param(angle, "bevel angle", span)?;
        finite_param(depth, "bevel depth", span)?;
        // 0 < angle < 90°.
        let half_pi = std::f64::consts::FRAC_PI_2;
        if angle <= 0.0 || angle >= half_pi {
            return Err(Diagnostic::error(
                "a bevel angle must be strictly between 0° and 90°",
                span,
            )
            .with_code("E0511"));
        }
        // depth < cavity depth (the z-extent), so the lead-in does not consume the
        // whole cavity.
        let cavity_depth = cavity.max[2] - cavity.min[2];
        if !(depth > 0.0 && depth < cavity_depth) {
            return Err(Diagnostic::error(
                format!(
                    "a bevel depth ({}) must be positive and less than the cavity depth ({})",
                    crate::ir::format_value(depth),
                    crate::ir::format_value(cavity_depth)
                ),
                span,
            )
            .with_code("E0512"));
        }
        let lead = depth * angle.tan();
        finite_param(lead, "bevel lead-in", span)?;

        // The frustum spans the TOP `depth` of the cavity: bottom at z1 = top − depth,
        // top at z0 = the cavity opening. Bottom rect = the cavity cross-section; top
        // rect = grown by `lead` on each side.
        let z_top = cavity.max[2];
        let z_bottom = z_top - depth;
        let (cx0, cx1) = (cavity.min[0], cavity.max[0]);
        let (cy0, cy1) = (cavity.min[1], cavity.max[1]);

        let bottom = rect_sketch(cx0, cy0, cx1, cy1, span)?;
        let top = rect_sketch(cx0 - lead, cy0 - lead, cx1 + lead, cy1 + lead, span)?;
        // Loft skins in increasing-z array order (the loft op asserts this).
        let frustum = self
            .backend
            .loft(&[(bottom, z_bottom), (top, z_top)])
            .map_err(|e| e.into_diagnostic(span))?;
        self.backend
            .cut(result, frustum)
            .map_err(|e| e.into_diagnostic(span))
    }

    /// The solved transform for the union member built from `input`, by matching
    /// it to its sub-part in the assembly graph. `None` if the member has no
    /// sub-part / no solved position.
    fn member_transform(
        &self,
        graph: &crate::assembly::AssemblyGraph,
        solved: &crate::assembly::SolveResult,
        input: ShapeId,
    ) -> Option<crate::assembly::Transform> {
        let member = graph.parts.iter().find(|p| p.shape == input)?;
        solved.placement(member.index)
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
        let handle = match z_rotation_angle(&tf.rot) {
            Some(theta) if theta.abs() > 1e-12 => self
                .backend
                .rotate_z(handle, theta)
                .map_err(|e| e.into_diagnostic(span))?,
            Some(_) => handle, // identity rotation: no-op
            None => {
                return Err(Diagnostic::error(
                    "assembly placement requires a general 3D rotation, which the geometry \
                     backend cannot yet apply (only a Z-rotation phase + translations are supported)",
                    span,
                )
                .with_code("E0410"));
            }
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

    /// The blank height of a shape, read from the IR. A cylinder reports its own
    /// height; a bore_hole reports the height of the blank it was drilled into.
    /// Returns `None` for a shape with no readable height. Used by `lower_bore_hole`
    /// to size the through-cutter.
    fn blank_height(&self, id: ShapeId) -> Option<f64> {
        let shape = self.design.shapes.get(id.0)?;
        match &shape.kind {
            ShapeKind::Cylinder { height, .. } => Some(height.value),
            ShapeKind::Gear { width, .. } => Some(width.value),
            ShapeKind::Extrude { height, .. } => Some(height.value),
            ShapeKind::BoreHole { .. } => {
                let blank = shape.inputs.first()?;
                self.blank_height(*blank)
            }
            // A pocket is a block with a cavity; its axial height is the block's
            // z-extent, read from the symbolic bounding box.
            ShapeKind::Pocket { .. } => shape_aabb(self.design, id).map(|a| a.extents()[2]),
            // Every remaining ShapeKind has no DIRECTLY-readable height here (a
            // revolve/loft/union fall back to the symbolic bounding box in
            // `lower_bore_hole`; an axis/opaque has none). Spelled out EXPLICITLY (no
            // `_` wildcard) so adding a ShapeKind forces a decision here, never a
            // silent `None`.
            ShapeKind::Revolve { .. }
            | ShapeKind::Loft { .. }
            | ShapeKind::Union
            | ShapeKind::Axis
            | ShapeKind::Opaque => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::eval::evaluate;
    use crate::lexer::lex;
    use crate::parser::parse;

    /// Parse + evaluate `src`, asserting a clean front end, and return the IR.
    fn design_of(src: &str) -> Design {
        let lexed = lex(src);
        assert!(lexed.errors.is_empty(), "lex errors: {:?}", lexed.errors);
        let parsed = parse(lexed.tokens, src.len());
        assert!(parsed.errors.is_empty(), "parse errors: {:?}", parsed.errors);
        let result = evaluate(&parsed.program);
        assert!(
            !result.has_errors(),
            "eval errors: {:?}",
            result.diagnostics
        );
        result.design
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
    fn stub_measurements_are_unmeasurable_not_silent_values() {
        // The stub cannot measure real geometry: distance/common_volume must be
        // Err (so the discharge engine yields Indeterminate), never a fabricated
        // pass/fail number.
        let mut b = StubBackend::new();
        let c = b.cylinder(10.0, 5.0).unwrap();
        let d = b.cylinder(10.0, 5.0).unwrap();
        assert!(b.distance(c, d).is_err());
        assert!(b.common_volume(c, d).is_err());
        // Bad handles are still errors, not panics.
        assert!(b.distance(c, Handle(99)).is_err());
        assert!(b.common_volume(Handle(99), c).is_err());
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

    // ---- Lowering: bore_hole cutter-height fallback (E0540) ---------------

    /// Extract the bore CUTTER's cylinder height from a lowered `bore_hole` root —
    /// the cut's second operand is a `Translate` wrapping the cutter `Cylinder`.
    fn bore_cutter_height(b: &StubBackend, root: Handle) -> f64 {
        let Some(StubNode::Cut { b: cutter, .. }) = b.node(root) else {
            panic!("bore_hole root should be a cut, got {:?}", b.node(root));
        };
        let Some(StubNode::Translate { inner, .. }) = b.node(*cutter) else {
            panic!("the cutter should be translated, got {:?}", b.node(*cutter));
        };
        match b.node(*inner) {
            Some(StubNode::Cylinder { height, .. }) => *height,
            other => panic!("the cutter should be a cylinder, got {other:?}"),
        }
    }

    #[test]
    fn bore_hole_through_an_extruded_blank_spans_the_full_height() {
        // A non-circular EXTRUDE blank (a square section) drilled through: the
        // cutter must span the blank's full 8mm height plus a margin on each end —
        // NOT the old silent 2mm pocket. blank_height reads Extrude::height directly.
        let src = r#"
            fn main() { process fdm; emit p(); }
            fn p() -> Solid {
                let axis: Axis = datum_z();
                let s = sketch(start(0.0mm, 0.0mm), line(10.0mm, 0.0mm),
                               line(10.0mm, 10.0mm), line(0.0mm, 10.0mm));
                return bore_hole(extrude(s, 8.0mm), 4.0mm, axis);
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let root = lower(&design, &mut b).expect("bored extrude lowers");
        let h = bore_cutter_height(&b, root);
        // 8mm blank + 2*margin (margin = max(1, 0.8) = 1mm) = 10mm, far above 2mm.
        assert!(
            h >= 8.0,
            "the cutter must span the blank's full 8mm height (a through-bore), got {h}mm"
        );
    }

    #[test]
    fn bore_hole_through_a_revolve_blank_uses_the_bbox_fallback() {
        // A REVOLVE blank has no `blank_height` arm (it hits the explicit
        // `Revolve | Loft | Union | Axis | Opaque => None` terminal arm), so this
        // exercises the NEW shape_aabb Z-extent fallback. The revolved profile spans
        // v ∈ [0, 8], so the solid is ~8mm tall; the cutter must span that, not 2mm.
        let src = r#"
            fn main() { process fdm; emit p(); }
            fn p() -> Solid {
                let axis: Axis = datum_z();
                let s = sketch(start(5.0mm, 0.0mm), line(15.0mm, 0.0mm),
                               line(15.0mm, 8.0mm), line(5.0mm, 8.0mm));
                return bore_hole(revolve(s, 360.0deg), 4.0mm, axis);
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let root = lower(&design, &mut b).expect("bored revolve lowers");
        let h = bore_cutter_height(&b, root);
        assert!(
            h >= 8.0,
            "the cutter must span the revolve blank's ~8mm bbox Z-extent (a through-bore, \
             via the shape_aabb fallback), got {h}mm"
        );
    }

    // ---- FIX 4 — a trailing un-consumed datum does not become the root ---

    #[test]
    fn a_trailing_unconsumed_datum_does_not_shadow_the_solid_root() {
        // `let axis=datum_z(); let c=cylinder(...); datum_z(); return c;` — the
        // trailing un-consumed datum_z must NOT become the assembly root (which would
        // make lower() fail "root is a datum") — assembly_root prefers the last
        // un-consumed SOLID (the cylinder).
        let src = r#"
            fn main() { process fdm; emit p(); }
            fn p() -> Solid {
                let axis: Axis = datum_z();
                let c = cylinder(20.0mm, 10.0mm, axis);
                datum_z();
                return c;
            }
        "#;
        let design = design_of(src);
        // The root the lowerer picks is the cylinder, not the trailing axis.
        let root = assembly_root(&design).expect("a root");
        assert!(
            matches!(
                design.shapes.get(root.0).map(|s| &s.kind),
                Some(ShapeKind::Cylinder { .. })
            ),
            "assembly_root must prefer the solid cylinder, got {:?}",
            design.shapes.get(root.0).map(|s| &s.kind)
        );
        // And lower() succeeds (no "root is a datum" error).
        let mut b = StubBackend::new();
        lower(&design, &mut b).expect("lower() must succeed picking the cylinder");
    }

    // ---- FIX 5 — bore_hole rejects a non-positive / blank-or-larger bore --

    #[test]
    fn bore_hole_at_the_blank_diameter_is_rejected_e0541() {
        // bore_hole(cylinder(20mm, 10mm), 20mm) — a same-diameter cutter would erase
        // the solid into a degenerate/empty body. It must be a clean E0541, not an
        // erased solid crossing the FFI.
        let src = r#"
            fn main() { process fdm; emit p(); }
            fn p() -> Solid {
                let axis: Axis = datum_z();
                return bore_hole(cylinder(20.0mm, 10.0mm, axis), 20.0mm, axis);
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        let err = lower(&design, &mut b).expect_err("a blank-diameter bore is rejected");
        assert!(
            err.iter().any(|d| d.code.as_deref() == Some("E0541")),
            "expected E0541, got {:?}",
            err.iter().map(|d| d.code.clone()).collect::<Vec<_>>()
        );
    }

    #[test]
    fn a_normal_smaller_bore_still_works() {
        // bore_hole(cylinder(20mm, 10mm), 8mm) — a normal through-bore still lowers.
        let src = r#"
            fn main() { process fdm; emit p(); }
            fn p() -> Solid {
                let axis: Axis = datum_z();
                return bore_hole(cylinder(20.0mm, 10.0mm, axis), 8.0mm, axis);
            }
        "#;
        let design = design_of(src);
        let mut b = StubBackend::new();
        lower(&design, &mut b).expect("a normal smaller bore must lower");
    }

    // ---- Lowering: gear_pair (placement at center distance) --------------

    #[test]
    fn lowering_gear_pair_is_a_compound_of_two_placed_gears() {
        let design = design_of(GEAR_PAIR);
        let mut b = StubBackend::new();
        let root = lower(&design, &mut b).expect("gear_pair lowers");

        // The assembly root is a compound of two members.
        let Some(StubNode::Compound { parts }) = b.node(root) else {
            panic!("gear_pair root should be a compound, got {:?}", b.node(root));
        };
        assert_eq!(parts.len(), 2, "two gear blanks");

        // First member at identity: a cut (the bored blank), not translated.
        assert!(
            matches!(b.node(parts[0]), Some(StubNode::Cut { .. })),
            "first gear at identity should be a cut, got {:?}",
            b.node(parts[0])
        );

        // Second member translated along +X by the center distance.
        let Some(StubNode::Translate { inner, dx, dy, dz }) = b.node(parts[1]) else {
            panic!(
                "second gear should be translated, got {:?}",
                b.node(parts[1])
            );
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
        // Then the pair: translate(gear2), compound.
        let design = design_of(GEAR_PAIR);
        let mut b = StubBackend::new();
        lower(&design, &mut b).expect("gear_pair lowers");

        let kinds: Vec<&str> = b
            .nodes()
            .iter()
            .map(|n| match n {
                StubNode::Cylinder { .. } => "cylinder",
                StubNode::Box { .. } => "box",
                StubNode::Cut { .. } => "cut",
                StubNode::Fuse { .. } => "fuse",
                StubNode::Translate { .. } => "translate",
                StubNode::Compound { .. } => "compound",
                StubNode::GearPrism { .. } => "gear",
                StubNode::RotateZ { .. } => "rotate_z",
                StubNode::Extrude { .. } => "extrude",
                StubNode::Revolve { .. } => "revolve",
                StubNode::Loft { .. } => "loft",
            })
            .collect();
        assert_eq!(
            kinds,
            vec![
                // gear 1
                "cylinder", "cylinder", "translate", "cut",
                // gear 2
                "cylinder", "cylinder", "translate", "cut",
                // place gear 2, then assemble
                "translate", "compound",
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
            panic!("stacked envelope root should be a fuse, got {:?}", b.node(root));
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
        assert_eq!((*dx, *dy, *dz), (0.0, 0.0, 20.0), "head sits on top of the shank");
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
        let tris = b.write_stl(root, &stl, 0.1).expect("stub exports the envelope");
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
        assert!(lower_envelope(
            &Envelope::StackedCylinders { segments: vec![] },
            &mut b
        )
        .is_err());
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

    // -- M9 2D sketch surface lowering -------------------------------------------

    /// Lower `src` to a [`StubBackend`], returning it for node inspection.
    fn lower_stub(src: &str) -> StubBackend {
        let design = design_of(src);
        let mut b = StubBackend::new();
        lower(&design, &mut b).expect("design lowers");
        b
    }

    /// Lower `src` expecting a lowering error, returning its diagnostics.
    fn lower_err(src: &str) -> Vec<Diagnostic> {
        let design = design_of(src);
        let mut b = StubBackend::new();
        lower(&design, &mut b).expect_err("lowering should fail")
    }

    #[test]
    fn extrude_circle_lowers_to_a_stub_extrude_with_the_circle_point_count() {
        let b = lower_stub(
            r#"
            fn main() { emit part(); }
            fn part() -> Solid { return extrude(circle(20.0mm), 12.0mm); }
        "#,
        );
        // The CIRCLE tessellates to a fixed point count; the stub records it.
        let circle_pts = crate::sketch::Sketch::circle(20.0).tessellate().len();
        let found = b.nodes().iter().find_map(|n| match n {
            StubNode::Extrude {
                points,
                height,
                twist,
            } => Some((*points, *height, *twist)),
            _ => None,
        });
        let (points, height, twist) = found.expect("an Extrude node was recorded");
        assert_eq!(points, circle_pts, "records the circle's tessellated points");
        assert_eq!(height, 12.0);
        assert_eq!(twist, 0.0);
    }

    #[test]
    fn extrude_circle_is_exactly_a_cylinder_height() {
        // The DX bridge sentence: extrude(circle(20mm), 12mm) is a 12mm-tall solid.
        let b = lower_stub(
            r#"
            fn main() { emit part(); }
            fn part() -> Solid { return extrude(circle(20.0mm), 12.0mm); }
        "#,
        );
        assert!(b
            .nodes()
            .iter()
            .any(|n| matches!(n, StubNode::Extrude { height, .. } if *height == 12.0)));
    }

    #[test]
    fn revolve_full_angle_axis_touching_is_ok() {
        // A profile that touches the axis at u==0, revolved a FULL 360° (a sphere-
        // like turned body), lowers cleanly.
        let b = lower_stub(
            r#"
            fn main() { emit part(); }
            fn part() -> Solid {
                let p = sketch(start(0.0mm, 0.0mm), line(10.0mm, 0.0mm),
                               line(10.0mm, 10.0mm), line(0.0mm, 10.0mm));
                return revolve(p, 360.0deg);
            }
        "#,
        );
        assert!(b.nodes().iter().any(|n| matches!(n, StubNode::Revolve { .. })));
    }

    #[test]
    fn revolve_partial_angle_axis_touching_is_rejected_e0433() {
        // The SAME axis-touching profile with a PARTIAL sweep is a degenerate
        // zero-radius edge: E0433.
        let diags = lower_err(
            r#"
            fn main() { emit part(); }
            fn part() -> Solid {
                let p = sketch(start(0.0mm, 0.0mm), line(10.0mm, 0.0mm),
                               line(10.0mm, 10.0mm), line(0.0mm, 10.0mm));
                return revolve(p, 90.0deg);
            }
        "#,
        );
        assert!(
            diags.iter().any(|d| d.code.as_deref() == Some("E0433")),
            "expected E0433, got: {:?}",
            diags.iter().map(|d| &d.code).collect::<Vec<_>>()
        );
    }

    #[test]
    fn revolve_partial_angle_off_axis_is_ok() {
        // An off-axis profile (an annular sweep) with a partial angle is fine.
        let b = lower_stub(
            r#"
            fn main() { emit part(); }
            fn part() -> Solid {
                let p = sketch(start(5.0mm, 0.0mm), line(15.0mm, 0.0mm),
                               line(15.0mm, 10.0mm), line(5.0mm, 10.0mm));
                return revolve(p, 90.0deg);
            }
        "#,
        );
        assert!(b.nodes().iter().any(|n| matches!(n, StubNode::Revolve { .. })));
    }

    #[test]
    fn loft_equal_z_is_rejected_e0437() {
        let diags = lower_err(
            r#"
            fn main() { emit part(); }
            fn part() -> Solid {
                return loft(section(circle(20.0mm), 0.0mm),
                            section(circle(12.0mm), 0.0mm));
            }
        "#,
        );
        assert!(
            diags.iter().any(|d| d.code.as_deref() == Some("E0437")),
            "expected E0437, got: {:?}",
            diags.iter().map(|d| &d.code).collect::<Vec<_>>()
        );
    }

    #[test]
    fn loft_decreasing_z_is_rejected_e0437() {
        let diags = lower_err(
            r#"
            fn main() { emit part(); }
            fn part() -> Solid {
                return loft(section(circle(20.0mm), 30.0mm),
                            section(circle(12.0mm), 0.0mm));
            }
        "#,
        );
        assert!(
            diags.iter().any(|d| d.code.as_deref() == Some("E0437")),
            "expected E0437, got: {:?}",
            diags.iter().map(|d| &d.code).collect::<Vec<_>>()
        );
    }

    #[test]
    fn loft_increasing_z_lowers_to_a_stub_loft() {
        let b = lower_stub(
            r#"
            fn main() { emit part(); }
            fn part() -> Solid {
                return loft(section(circle(20.0mm), 0.0mm),
                            section(circle(12.0mm), 30.0mm));
            }
        "#,
        );
        assert!(b
            .nodes()
            .iter()
            .any(|n| matches!(n, StubNode::Loft { sections } if *sections == 2)));
    }

    #[test]
    fn extrude_with_a_twist_lowers_to_a_twisted_stub_extrude() {
        // A within-cap twist coerces to radians and is recorded on the stub node.
        let b = lower_stub(
            r#"
            fn main() { emit part(); }
            fn part() -> Solid { return extrude(circle(20.0mm), 12.0mm, 30.0deg); }
        "#,
        );
        assert!(b.nodes().iter().any(|n| matches!(
            n,
            StubNode::Extrude { twist, .. } if (*twist - 30.0_f64.to_radians()).abs() < 1e-9
        )));
    }

    // ---- M12: symbolic AABB ----------------------------------------------

    #[test]
    fn shape_aabb_of_a_cylinder_is_symmetric_in_xy_and_zero_based_in_z() {
        // cylinder(10mm, 20mm) -> x,y in [-5,5], z in [0,20].
        let design = design_of(
            r#"
            fn main() { emit part(); }
            fn part() -> Solid {
                let axis: Axis = datum_z();
                return cylinder(10.0mm, 20.0mm, axis);
            }
        "#,
        );
        let root = assembly_root(&design).expect("a root");
        let bb = shape_aabb(&design, root).expect("a cylinder has an AABB");
        assert!((bb.min[0] + 5.0).abs() < 1e-9 && (bb.max[0] - 5.0).abs() < 1e-9);
        assert!((bb.min[1] + 5.0).abs() < 1e-9 && (bb.max[1] - 5.0).abs() < 1e-9);
        assert!(bb.min[2].abs() < 1e-9 && (bb.max[2] - 20.0).abs() < 1e-9);
        assert_eq!(bb.extents(), [10.0, 10.0, 20.0]);
    }

    #[test]
    fn shape_aabb_of_an_extrude_uses_the_profile_bounds_and_height() {
        // A rectangular extrude: a 30x20 box profile, 12mm tall.
        let design = design_of(
            r#"
            fn main() { emit part(); }
            fn part() -> Solid {
                return extrude(
                    sketch(start(0.0mm, 0.0mm), line(30.0mm, 0.0mm),
                           line(30.0mm, 20.0mm), line(0.0mm, 20.0mm)),
                    12.0mm);
            }
        "#,
        );
        let root = assembly_root(&design).expect("a root");
        let bb = shape_aabb(&design, root).expect("an extrude has an AABB");
        // Profile bounds [0,30] x [0,20]; z in [0,12].
        assert!((bb.min[0]).abs() < 1e-6 && (bb.max[0] - 30.0).abs() < 1e-6);
        assert!((bb.min[1]).abs() < 1e-6 && (bb.max[1] - 20.0).abs() < 1e-6);
        assert!((bb.max[2] - 12.0).abs() < 1e-9);
    }

    #[test]
    fn shape_aabb_of_an_axis_is_none() {
        let design = design_of(
            r#"
            fn main() { emit part(); }
            fn part() -> Solid {
                let axis: Axis = datum_z();
                return cylinder(10.0mm, 20.0mm, axis);
            }
        "#,
        );
        // The first shape is the axis datum (id 0); it has no AABB.
        assert!(shape_aabb(&design, ShapeId(0)).is_none());
    }

    // ---- M12: pocket lowering --------------------------------------------

    /// Lower a one-part design through a `pocket`/`packaging` builtin in a function.
    const POCKET_SRC: &str = r#"
        fn main() { process fdm; emit pkg(); }
        fn pkg() -> Solid {
            let axis: Axis = datum_z();
            let part = cylinder(10.0mm, 20.0mm, axis);
            return pocket(part, 0.3mm);
        }
    "#;

    #[test]
    fn pocket_lowers_to_box_box_cut_over_the_part() {
        let design = design_of(POCKET_SRC);
        let mut b = StubBackend::new();
        let root = lower(&design, &mut b).expect("pocket lowers");
        let nodes = b.nodes();
        // The part cylinder, two boxes (block + cavity), and a cut.
        assert!(
            nodes
                .iter()
                .any(|n| matches!(n, StubNode::Cylinder { diameter, .. } if *diameter == 10.0)),
            "the part cylinder is lowered"
        );
        let boxes = nodes
            .iter()
            .filter(|n| matches!(n, StubNode::Box { .. }))
            .count();
        assert_eq!(boxes, 2, "block + cavity boxes, got {boxes}");
        // The root is a cut (block - cavity), with NO loft (no bevel).
        assert!(
            matches!(b.node(root), Some(StubNode::Cut { .. })),
            "the pocket root is a cut, got {:?}",
            b.node(root)
        );
        assert!(
            !nodes.iter().any(|n| matches!(n, StubNode::Loft { .. })),
            "a plain pocket has no loft (no bevel)"
        );
    }

    #[test]
    fn pocket_cavity_box_strictly_contains_the_part_plus_clearance() {
        // The cavity box extents = part extents + 2*clearance; the block is larger.
        let design = design_of(POCKET_SRC);
        let mut b = StubBackend::new();
        lower(&design, &mut b).unwrap();
        // Collect the two box extents.
        let mut extents: Vec<[f64; 3]> = b
            .nodes()
            .iter()
            .filter_map(|n| match n {
                StubNode::Box { dx, dy, dz } => Some([*dx, *dy, *dz]),
                _ => None,
            })
            .collect();
        // Sort by volume so [cavity, block].
        extents.sort_by(|a, c| {
            (a[0] * a[1] * a[2])
                .total_cmp(&(c[0] * c[1] * c[2]))
        });
        let cavity = extents[0];
        let block = extents[1];
        // Part is 10x10x20; cavity = +2*0.3 each axis = 10.6 x 10.6 x 20.6.
        assert!((cavity[0] - 10.6).abs() < 1e-9, "cavity dx {}", cavity[0]);
        assert!((cavity[2] - 20.6).abs() < 1e-9, "cavity dz {}", cavity[2]);
        // The block strictly contains the cavity on every axis.
        assert!(block[0] > cavity[0] && block[1] > cavity[1] && block[2] > cavity[2]);
    }

    #[test]
    fn pocket_with_a_bevel_adds_a_loft_and_a_second_cut() {
        let b = lower_stub(
            r#"
            fn main() { process fdm; emit pkg(); }
            fn pkg() -> Solid {
                let axis: Axis = datum_z();
                let part = cylinder(10.0mm, 20.0mm, axis);
                return pocket(part, 0.3mm, 3.0mm, 30.0deg);
            }
        "#,
        );
        let nodes = b.nodes();
        assert!(
            nodes.iter().any(|n| matches!(n, StubNode::Loft { sections } if *sections == 2)),
            "a beveled pocket lofts the frustum (2 rectangle sections)"
        );
        let cuts = nodes
            .iter()
            .filter(|n| matches!(n, StubNode::Cut { .. }))
            .count();
        assert_eq!(cuts, 2, "block-cavity cut + frustum cut, got {cuts}");
    }

    #[test]
    fn packaging_with_defaults_lowers_to_a_beveled_pocket() {
        // `packaging(part)` uses the default clearance/bevel and always bevels.
        let b = lower_stub(
            r#"
            fn main() { process fdm; emit pkg(); }
            fn pkg() -> Solid {
                let axis: Axis = datum_z();
                let part = cylinder(10.0mm, 20.0mm, axis);
                return packaging(part);
            }
        "#,
        );
        assert!(
            b.nodes().iter().any(|n| matches!(n, StubNode::Loft { .. })),
            "packaging always builds a lead-in bevel"
        );
    }

    #[test]
    fn pocket_bevel_angle_zero_is_rejected_e0511() {
        let diags = lower_err(
            r#"
            fn main() { emit pkg(); }
            fn pkg() -> Solid {
                let axis: Axis = datum_z();
                let part = cylinder(10.0mm, 20.0mm, axis);
                return pocket(part, 0.3mm, 3.0mm, 0.0deg);
            }
        "#,
        );
        assert!(
            diags.iter().any(|d| d.code.as_deref() == Some("E0511")),
            "expected E0511, got: {:?}",
            diags.iter().map(|d| &d.code).collect::<Vec<_>>()
        );
    }

    #[test]
    fn pocket_bevel_angle_ninety_is_rejected_e0511() {
        let diags = lower_err(
            r#"
            fn main() { emit pkg(); }
            fn pkg() -> Solid {
                let axis: Axis = datum_z();
                let part = cylinder(10.0mm, 20.0mm, axis);
                return pocket(part, 0.3mm, 3.0mm, 90.0deg);
            }
        "#,
        );
        assert!(
            diags.iter().any(|d| d.code.as_deref() == Some("E0511")),
            "expected E0511, got: {:?}",
            diags.iter().map(|d| &d.code).collect::<Vec<_>>()
        );
    }

    #[test]
    fn pocket_bevel_depth_exceeding_cavity_depth_is_rejected_e0512() {
        // Part height 5mm => cavity depth = 5 + 2*0.3 = 5.6mm; a 10mm bevel is too deep.
        let diags = lower_err(
            r#"
            fn main() { emit pkg(); }
            fn pkg() -> Solid {
                let axis: Axis = datum_z();
                let part = cylinder(10.0mm, 5.0mm, axis);
                return pocket(part, 0.3mm, 10.0mm, 30.0deg);
            }
        "#,
        );
        assert!(
            diags.iter().any(|d| d.code.as_deref() == Some("E0512")),
            "expected E0512, got: {:?}",
            diags.iter().map(|d| &d.code).collect::<Vec<_>>()
        );
    }
}
