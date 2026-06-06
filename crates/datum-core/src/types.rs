//! The type lattice for datum cad's static type checker.
//!
//! A [`Type`] describes the static category of an expression. It spans both the
//! dimensioned scalar types (Length/Angle/Count, which mirror [`Dimension`])
//! and the structural/geometry types (Solid, Axis, struct interfaces, etc.).
//!
//! These definitions are FROZEN; [`crate::typeck`] produces and consumes them.

use crate::units::Dimension;

/// A static type.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Type {
    /// A dimensioned scalar: `Length`, `Angle`, or `Count`.
    Scalar(Dimension),
    /// A boolean (the result of a comparison; argument to require/ensure).
    Bool,
    /// An opaque solid shape (the result of geometry builders / fn returns).
    Solid,
    /// A PART (LANGUAGE v2): a single solid or a hierarchy of sub-parts joined by
    /// connectors, carrying an optional per-part fabrication process. A `Solid`
    /// auto-casts to a `Part` where a `Part` is expected (see [`Type::assignable_to`]).
    Part,
    /// A datum axis (`datum_z()`).
    Axis,
    /// A symbolic named face / construction-history reference, the result of
    /// field access on a solid (`body.inner`, `body.axis`). These are resolved
    /// pre-kernel; in M0 they have no geometry. `provide(...)` registers an
    /// interface on a `Face`, and `connect(...)` / `mesh(...)` operate over them.
    Face,
    /// A fit class symbol (`H7`, `g6`). Distinct from a struct.
    FitClass,
    /// A named struct / interface signature (e.g. `Bore`, `GearMesh`), carrying
    /// its declared name.
    Struct(String),
    /// A process target (e.g. `fdm`).
    Target,
    /// An ORDERED multi-step process plan (the result of `route(turning, cnc_mill)`,
    /// Milestone 11). Assignable to a part's `process` field, like a `Target`.
    /// Self-assignable only (plus `Error`); NOT user-namable as an annotation.
    ProcessPlan,
    /// A norm-referenced, PURCHASED standard part (the result of a standard-part
    /// builder: `cap_screw`, `hex_nut`, `ball_bearing`). Distinct from `Solid`: a
    /// standard part is bought (it carries mounting interfaces + an envelope, not
    /// a fabrication model), so it is NOT interchangeable with a made solid.
    StandardPart,
    /// A 2D sketch profile (the result of `sketch(...)` / `circle(d)`). It is NOT
    /// a `Solid`: `extrude` / `revolve` / `loft` are the only bridge from a
    /// `Sketch` to a `Solid`.
    Sketch,
    /// A 2D sketch profile placed at a z-height (the result of `section(profile,
    /// z)`), consumed only by `loft(...)`.
    Section,
    /// A transient sketch path segment (the result of `start`/`line`/`arc`/
    /// `spline`), consumed only by `sketch(...)`. This is internal plumbing: it is
    /// NOT user-namable (no `from_builtin_name` entry) and is never stored in a
    /// `let`; it exists only so typeck can reject `extrude(line(...), h)`.
    Segment,
    /// The unit/void type: a statement or a fn with no return value.
    Unit,
    /// A type-error placeholder, used to suppress cascading errors after a
    /// diagnostic has already been emitted. Never surfaces to the user.
    Error,
}

impl Type {
    /// Convenience constructor for the scalar types.
    pub fn length() -> Type {
        Type::Scalar(Dimension::Length)
    }
    pub fn angle() -> Type {
        Type::Scalar(Dimension::Angle)
    }
    pub fn count() -> Type {
        Type::Scalar(Dimension::Count)
    }
    pub fn dimensionless() -> Type {
        Type::Scalar(Dimension::Dimensionless)
    }

    /// If this type is a scalar, return its dimension.
    pub fn as_dimension(&self) -> Option<Dimension> {
        match self {
            Type::Scalar(d) => Some(*d),
            _ => None,
        }
    }

    /// Map a type-annotation name (as written in source) to a [`Type`].
    /// Unknown names yield `None`, letting the checker report an unknown-type
    /// error with the right span. Struct names are resolved by the checker
    /// against declared structs, so they are NOT handled here.
    pub fn from_builtin_name(name: &str) -> Option<Type> {
        match name {
            "Length" => Some(Type::length()),
            "Angle" => Some(Type::angle()),
            "Count" => Some(Type::count()),
            "Dimensionless" => Some(Type::dimensionless()),
            "Bool" => Some(Type::Bool),
            "Solid" => Some(Type::Solid),
            "Part" => Some(Type::Part),
            "Axis" => Some(Type::Axis),
            "FitClass" => Some(Type::FitClass),
            // A norm-referenced purchased part (the result of a standard-part
            // builder). Usable as a `let`/return annotation.
            "StandardPart" => Some(Type::StandardPart),
            // 2D sketch surface. `Sketch` and `Section` are user-namable;
            // `Segment` is internal plumbing and is deliberately NOT mapped here.
            "Sketch" => Some(Type::Sketch),
            "Section" => Some(Type::Section),
            _ => None,
        }
    }

    /// Whether a value of type `self` may be used where `expected` is required
    /// (assignment / annotation / argument position).
    ///
    /// Rules:
    /// - `Error` is compatible with everything (it suppresses cascades after a
    ///   diagnostic already fired).
    /// - Identical types are compatible.
    /// - The two scalar-like dimensions (`Count` and `Dimensionless`) are
    ///   mutually compatible: a bare ratio and a bare count are both unit-less,
    ///   so a `Count`-annotated slot accepts a `Dimensionless` value and vice
    ///   versa. Genuinely dimensioned scalars (`Length`, `Angle`) must match
    ///   exactly — this is what rejects assigning an `Angle` to a `Length`.
    pub fn assignable_to(&self, expected: &Type) -> bool {
        if matches!(self, Type::Error) || matches!(expected, Type::Error) {
            return true;
        }
        if self == expected {
            return true;
        }
        match (self, expected) {
            (Type::Scalar(a), Type::Scalar(b)) => a.is_scalar_like() && b.is_scalar_like(),
            // v2: a `Solid` auto-casts to a `Part` where a `Part` is expected
            // (`-> Part { return some_solid; }`, `emit some_solid;`). A
            // `StandardPart` (a purchased norm part) is also a `Part`.
            (Type::Solid, Type::Part) => true,
            (Type::StandardPart, Type::Part) => true,
            _ => false,
        }
    }

    /// A human-readable rendering for diagnostics.
    pub fn display(&self) -> String {
        match self {
            Type::Scalar(d) => d.type_name().to_string(),
            Type::Bool => "Bool".to_string(),
            Type::Solid => "Solid".to_string(),
            Type::Part => "Part".to_string(),
            Type::Axis => "Axis".to_string(),
            Type::Face => "Face".to_string(),
            Type::FitClass => "FitClass".to_string(),
            Type::Struct(name) => name.clone(),
            Type::Target => "Target".to_string(),
            Type::ProcessPlan => "ProcessPlan".to_string(),
            Type::StandardPart => "StandardPart".to_string(),
            Type::Sketch => "Sketch".to_string(),
            Type::Section => "Section".to_string(),
            Type::Segment => "Segment".to_string(),
            Type::Unit => "()".to_string(),
            Type::Error => "<error>".to_string(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn builtin_names_resolve() {
        assert_eq!(Type::from_builtin_name("Length"), Some(Type::length()));
        assert_eq!(Type::from_builtin_name("Angle"), Some(Type::angle()));
        assert_eq!(Type::from_builtin_name("Count"), Some(Type::count()));
        assert_eq!(Type::from_builtin_name("Solid"), Some(Type::Solid));
        assert_eq!(Type::from_builtin_name("Axis"), Some(Type::Axis));
        // A user struct name is not a builtin — the checker resolves it instead.
        assert_eq!(Type::from_builtin_name("Bore"), None);
    }

    #[test]
    fn dimensioned_scalars_are_not_interchangeable() {
        assert!(Type::length().assignable_to(&Type::length()));
        assert!(!Type::length().assignable_to(&Type::angle()));
        assert!(!Type::angle().assignable_to(&Type::length()));
    }

    #[test]
    fn scalar_like_dimensions_are_interchangeable() {
        // Count and Dimensionless are both unit-less.
        assert!(Type::count().assignable_to(&Type::dimensionless()));
        assert!(Type::dimensionless().assignable_to(&Type::count()));
    }

    #[test]
    fn error_type_suppresses_cascades() {
        assert!(Type::Error.assignable_to(&Type::length()));
        assert!(Type::Solid.assignable_to(&Type::Error));
    }

    #[test]
    fn sketch_and_solid_are_not_interchangeable() {
        // A Sketch is NOT a Solid and vice-versa — extrude/revolve/loft are the
        // only bridge.
        assert!(!Type::Sketch.assignable_to(&Type::Solid));
        assert!(!Type::Solid.assignable_to(&Type::Sketch));
        assert!(!Type::Sketch.assignable_to(&Type::Part));
        // Each new type is assignable only to itself (+ Error).
        assert!(Type::Sketch.assignable_to(&Type::Sketch));
        assert!(Type::Section.assignable_to(&Type::Section));
        assert!(Type::Segment.assignable_to(&Type::Segment));
        assert!(!Type::Sketch.assignable_to(&Type::Section));
        assert!(!Type::Section.assignable_to(&Type::Sketch));
        assert!(!Type::Segment.assignable_to(&Type::Sketch));
        // Sketch/Section are user-namable; Segment is internal plumbing.
        assert_eq!(Type::from_builtin_name("Sketch"), Some(Type::Sketch));
        assert_eq!(Type::from_builtin_name("Section"), Some(Type::Section));
        assert_eq!(Type::from_builtin_name("Segment"), None);
    }
}
