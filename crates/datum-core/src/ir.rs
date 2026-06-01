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

/// A symbolic stub shape produced by a geometry builder (`cylinder`,
/// `bore_hole`, `union`). In M0 there is NO real geometry — a shape is a node in
/// the build graph plus the symbolic construction-history names it exposes
/// (`.inner`, `.axis`). The kernel is not involved.
#[derive(Clone, Debug, PartialEq)]
pub struct Shape {
    pub id: ShapeId,
    /// Which builder produced this shape (for diagnostics / lowering later).
    pub kind: ShapeKind,
    /// The source span of the builder call that produced this shape.
    pub span: Span,
    /// Construction-history child shapes this shape was built from (e.g. a
    /// `bore_hole` references the blank it was drilled into).
    pub inputs: Vec<ShapeId>,
}

/// Which symbolic builder produced a [`Shape`].
#[derive(Clone, Debug, PartialEq)]
pub enum ShapeKind {
    /// A datum axis (`datum_z()`) — a named construction-history node, not
    /// geometry. Carries no dimensions.
    Axis,
    /// `cylinder(diameter, height, axis)`.
    Cylinder {
        diameter: Quantity,
        height: Quantity,
    },
    /// `bore_hole(blank, bore_diameter, axis)`.
    BoreHole { bore: Quantity },
    /// `union(a, b, ...)`.
    Union,
    /// A generic / opaque stub (fallback for builders added later).
    Opaque,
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
            StandardPartKind::BallBearing => "ball bearing",
        }
    }

    /// The citable norm family this kind belongs to, for the part's provenance.
    pub fn norm_reference(self) -> &'static str {
        match self {
            StandardPartKind::CapScrew => "ISO 4762",
            StandardPartKind::HexNut => "ISO 4032",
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
    Cylinder { diameter: Quantity, height: Quantity },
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
#[derive(Clone, Debug, PartialEq)]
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
}

impl Metric {
    /// The source name of this metric, for diagnostics.
    pub fn name(self) -> &'static str {
        match self {
            Metric::Clearance => "clearance",
            Metric::Interference => "interference",
        }
    }

    /// The canonical unit of this metric's measured value (mm for a distance,
    /// mm³ for a volume), for human-readable reports.
    pub fn unit(self) -> &'static str {
        match self {
            Metric::Clearance => "mm",
            Metric::Interference => "mm³",
        }
    }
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

/// The fully-normalized design graph for one compilation. Produced by the
/// evaluator; consumed by the checker. Everything is insertion-ordered or
/// key-ordered for determinism.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Design {
    /// All symbolic shapes, indexed by `ShapeId.0`.
    pub shapes: Vec<Shape>,
    /// All provided interfaces, in `provide(...)` order.
    pub interfaces: Vec<Interface>,
    /// All recorded `connect(...)` pairings, in source order.
    pub connections: Vec<Connection>,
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
}

impl Design {
    /// Allocate a new shape, returning its id. Deterministic: ids are assigned
    /// sequentially in evaluation order.
    pub fn add_shape(&mut self, kind: ShapeKind, span: Span, inputs: Vec<ShapeId>) -> ShapeId {
        let id = ShapeId(self.shapes.len());
        self.shapes.push(Shape {
            id,
            kind,
            span,
            inputs,
        });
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
pub(crate) fn trim_float(v: f64) -> String {
    if v.fract() == 0.0 && v.is_finite() {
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
        assert_eq!(reqs.len(), 1, "a cap screw requires exactly the clearance hole");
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
            panic!("cap screw envelope should be stacked cylinders, got {:?}", screw.envelope);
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

        let seat = reqs.iter().find(|m| m.label == "shaft_seat").expect("a shaft seat");
        match &seat.signature {
            Signature::Shaft { d, .. } => assert_eq!(d.value, 8.0, "608 bore = 8mm shaft seat"),
            other => panic!("shaft seat should be a Shaft, got {:?}", other),
        }
        let housing = reqs.iter().find(|m| m.label == "housing_bore").expect("a housing bore");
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
            panic!("bearing envelope should be an annular ring, got {:?}", bearing.envelope);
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
}
