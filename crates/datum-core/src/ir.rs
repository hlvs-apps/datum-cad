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
