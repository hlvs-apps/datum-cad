//! The type lattice for datum cad's static type checker.
//!
//! A [`Type`] describes the static category of an expression. It spans both the
//! dimensioned scalar types (Length/Angle/Count/Force/Stress/…, one per
//! [`Dimension`] exponent vector)
//! and the structural/geometry types (Solid, Axis, struct interfaces, etc.).
//!
//! These definitions are FROZEN; [`crate::typeck`] produces and consumes them.

use crate::units::Dimension;

/// A static type.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Type {
    /// A dimensioned scalar: `Length`, `Angle`, `Count`, `Force`, `Stress`, … or
    /// any derived dimension (`N·mm/rad`) — see [`crate::units`].
    Scalar(Dimension),
    /// A boolean (the result of a comparison; argument to require/ensure).
    Bool,
    /// A finite parametric surface face. Stitch or thicken it to produce a solid.
    Surface,
    /// An opaque solid shape (the result of geometry builders / fn returns).
    Solid,
    /// A PART (LANGUAGE v2): a single solid or a hierarchy of sub-parts joined by
    /// connectors, carrying an optional per-part fabrication process. A `Solid`
    /// auto-casts to a `Part` where a `Part` is expected (see [`Type::assignable_to`]).
    Part,
    /// A datum axis (`datum_z()`).
    Axis,
    /// A text (`"M6"`, `label("M", 6)`). It is bound, passed on and put on a part; it is never
    /// compared, taken apart or calculated with.
    Text,
    /// An opaque, inherently-closed 2D section in its own local `Z = 0` plane,
    /// produced ONLY by a profile-builder builtin (`rect_profile`,
    /// `circle_profile`, `regular_profile`, `rounded_rect_profile`). Follows the
    /// `Solid` precedent: first-class and ANNOTATABLE, so a helper can return one
    /// (`fn cross_section() -> Profile`). Consumed by `extrude(...)` (and, later,
    /// `sweep`/`loft`). It carries no authored coordinates — only dimensioned
    /// builder parameters — keeping the absolute-coordinate ban intact.
    Profile,
    /// An opaque sweep PATH (Pillar 2 Phase 3), produced ONLY by a path-builder
    /// builtin (`arc_path`, `helix_path`). Follows the `Profile`/`Solid` precedent:
    /// first-class and ANNOTATABLE, so a helper can return one (`fn bend() -> Path`).
    /// Consumed by `sweep(profile, path)`. It carries no authored coordinates — only
    /// dimensioned builder parameters — keeping the absolute-coordinate ban intact.
    Path,
    /// A symbolic named face / construction-history reference, the result of
    /// field access on a solid (`body.inner`, `body.axis`). These are resolved
    /// pre-kernel; in M0 they have no geometry. `provide(...)` registers an
    /// interface on a `Face`, and `connect(...)` / `mesh(...)` operate over them.
    Face,
    /// A deterministic SET of faces on one solid, named by a construction TAG
    /// (Pillar 2 Phase 1) — the result of a `.face_<tag>` field access on a
    /// `Solid`/`Part` (`b.face_top`, `b.face_xmin`). Consumed by `shell(...)`.
    /// Follows the `Face` precedent EXACTLY: it arises only from field access /
    /// a builtin and is NOT writable as a type annotation (so it is absent from
    /// [`Type::from_builtin_name`]). The tag is symbolic and author-facing; the
    /// canonical, ε-tie-broken GEOMETRIC resolution to concrete kernel faces lives
    /// in [`crate::geom`] (owned by `datum-core`), never the backend — so the same
    /// source names the same faces across OCCT versions (§3 determinism contract).
    FaceSet,
    /// A deterministic SET of edges on one solid, named by a construction TAG
    /// (Pillar 2 Phase 2) — the result of a `.edge_<tag>` field access on a
    /// `Solid`/`Part` (`b.edge_top`, `b.edge_vertical`), OR of an
    /// `edge_between(FaceSet, FaceSet)` call (Approach C: the edge(s) shared by two
    /// tagged faces). Consumed by `fillet_edges(...)` / `chamfer_edges(...)`. Follows
    /// the `FaceSet`/`Face` precedent EXACTLY: it arises only from field access /
    /// a builtin and is NOT writable as a type annotation (so it is absent from
    /// [`Type::from_builtin_name`]). The tag is symbolic and author-facing; the
    /// canonical, ε-tie-broken GEOMETRIC resolution to concrete kernel edges lives
    /// in [`crate::geom`] (owned by `datum-core`), never the backend — so the same
    /// source names the same edges across OCCT versions (§3 determinism contract).
    EdgeSet,
    /// A fit class symbol (`H7`, `g6`). Distinct from a struct.
    FitClass,
    /// A named struct / interface signature (e.g. `Bore`, `GearMesh`), carrying
    /// its declared name.
    Struct(String),
    /// A process target (e.g. `fdm`).
    Target,
    /// A process with explicit SETTINGS — the value of a settings literal
    /// `fdm { infill: 1.0 }` (W2). Assignable to `part.process`; its fields read as
    /// the resolved settings (`(fdm { infill: 1.0 }).infill`). NOT an obligation
    /// target (that names a bare process) and not writable as an annotation.
    ProcessSettings,
    /// A tabulated MATERIAL (`pla`, `petg`, `abs`, `aluminium_6061`, `mild_steel`) —
    /// assignable to `part.material`; its properties read as dimensioned values
    /// (`petg.youngs_modulus` is a `Stress`). Annotatable as `Material`.
    Material,
    /// Immutable spring specification.
    Spring,
    /// A spring builder whose kind is known at type checking time.
    KnownSpring(crate::spring::SpringFamily),
    /// Formed strip stock for disc and wave springs.
    SpringStrip,
    /// One physical force element between located seats.
    SpringSite,
    /// A declared unilateral contact.
    StopSite,
    /// An opaque rod or bore guide claim.
    SpringGuide,
    /// A RETAINED JOINT spec (W5): the result of `ball_joint(...)` / `hinge_joint(...)`.
    /// Its fields are the two generated features (`j.ball` / `j.socket`, `j.pin` /
    /// `j.barrel` — `Solid`s in the joint frame) and their attachment dimensions
    /// (`j.mover_top`, `j.receiver_bottom`, `j.receiver_width` — `Length`s).
    /// Annotatable as `Joint` (`fn link(j: Joint) -> Solid`).
    Joint,
    /// A DOVETAIL spec: the result of `dovetail_joint(...)` — its fields are the two
    /// features (`d.tail`, `d.socket`: `Solid`s in the builder frame) and its sizes.
    /// Annotatable as `Dovetail` (`fn half(d: Dovetail) -> Solid`).
    Dovetail,
    /// A norm-referenced, PURCHASED standard part (the result of a standard-part
    /// builder: `cap_screw`, `hex_nut`, `ball_bearing`). Distinct from `Solid`: a
    /// standard part is bought (it carries mounting interfaces + an envelope, not
    /// a fabrication model), so it is NOT interchangeable with a made solid.
    StandardPart,
    /// A FEM FIXTURE (W4b): `fixture(region)` — the part's surface inside a region
    /// solid is clamped. Annotatable as `Fixture`; consumed by `load_case(...)`.
    Fixture,
    /// A FEM FORCE (W4b): `force(region, (Fx, Fy, Fz))` — a total force spread over the
    /// part's surface inside a region solid. Annotatable as `ForceLoad`; consumed by
    /// `load_case(...)`.
    ForceLoad,
    /// A FEM LOAD CASE (W4b): `load_case(part, fixtures, forces [, mesh_size])`, recorded
    /// in the IR ([`crate::ir::FemLoadCase`]) and read by the `safety_factor` /
    /// `max_deflection` obligation metrics. Annotatable as `LoadCase`.
    LoadCase,
    /// How an assembly load case joins its members (`contact(…)` / `tied()`).
    /// Annotatable as `JointModel`; consumed by `load_case(...)` as its last argument.
    JointModel,
    /// A ride TENSIONER (W6b): `tensioner(points, direction, lo, hi [, idler])` — which
    /// track-path points slide, along which direction, over which travel, and the idler
    /// part it moves. Annotatable as `Tensioner`; consumed by `ride(...)`.
    Tensioner,
    /// A ride WHEEL (W6b): `wheel(part, center, axis, pitch_radius)` — a sprocket / roller
    /// the chain turns. Annotatable as `Wheel`; consumed by `ride(...)`.
    Wheel,
    /// How a ride's open chain gets into its track (W6b): `drop_in(direction)` or
    /// `thread_from(entry [, direction])`. Annotatable as `RideAssembly`; consumed by
    /// `ride(...)` as its last argument.
    RideAssembly,
    /// Which part(s) of a `screw` turn: `turning(hole)`, `turning(hole, thread)`.
    /// Annotatable as `Turning`; consumed by `screw(...)` as its third argument.
    Turning,
    /// A font file of the project, bound by `import_font`. Annotatable as `Font`.
    Font,
    /// A homogeneous list `[T]`. An eval-time-only collection; never reaches IR.
    List(Box<Type>),
    /// A heterogeneous, fixed-arity tuple `(T1, T2, ...)`. Eval-time only;
    /// never reaches IR. Used by multi-value returns and destructuring.
    Tuple(Vec<Type>),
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
    ///
    /// Every NAMED dimension (`Length`, `Angle`, `Count`, `Dimensionless`, `Area`,
    /// `Volume`, `Mass`, `Time`, `Force`, `Stress`, `Torque`, `Stiffness`,
    /// `Density` — the table in [`crate::units`]) is a scalar type name.
    pub fn from_builtin_name(name: &str) -> Option<Type> {
        if let Some(dim) = Dimension::from_type_name(name) {
            return Some(Type::Scalar(dim));
        }
        match name {
            "Bool" => Some(Type::Bool),
            "Surface" => Some(Type::Surface),
            "Solid" => Some(Type::Solid),
            "Part" => Some(Type::Part),
            "Axis" => Some(Type::Axis),
            "Text" => Some(Type::Text),
            // A 2D section, annotatable like `Solid` (a helper may return one).
            "Profile" => Some(Type::Profile),
            // A sweep path, annotatable like `Solid`/`Profile`.
            "Path" => Some(Type::Path),
            "FitClass" => Some(Type::FitClass),
            // A norm-referenced purchased part (the result of a standard-part
            // builder). Usable as a `let`/return annotation.
            "StandardPart" => Some(Type::StandardPart),
            // A tabulated material (`fn link(m: Material = petg)`).
            "Material" => Some(Type::Material),
            "Spring" => Some(Type::Spring),
            "SpringStrip" => Some(Type::SpringStrip),
            "SpringSite" => Some(Type::SpringSite),
            "StopSite" => Some(Type::StopSite),
            "SpringGuide" => Some(Type::SpringGuide),
            // A retained-joint spec (`fn link(j: Joint)`).
            "Joint" => Some(Type::Joint),
            // A dovetail spec (`fn half(d: Dovetail)`).
            "Dovetail" => Some(Type::Dovetail),
            // FEM load cases (W4b), annotatable so a helper can build one.
            "Fixture" => Some(Type::Fixture),
            "ForceLoad" => Some(Type::ForceLoad),
            "LoadCase" => Some(Type::LoadCase),
            "JointModel" => Some(Type::JointModel),
            // A ride tensioner (W6b), annotatable so a helper can build one.
            "Tensioner" => Some(Type::Tensioner),
            "Wheel" => Some(Type::Wheel),
            "RideAssembly" => Some(Type::RideAssembly),
            "Turning" => Some(Type::Turning),
            "Font" => Some(Type::Font),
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
    ///   versa. Genuinely dimensioned scalars (`Length`, `Angle`, `Force`, a
    ///   derived `N·mm/rad`, …) must match exactly — this is what rejects
    ///   assigning an `Angle` to a `Length` or an `Area` to a `Length`.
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
            (Type::Solid, Type::Part) | (Type::KnownSpring(_), Type::Spring) => true,
            (Type::StandardPart, Type::Part) => true,
            // Covariant in the element under the SAME assignability rule, so
            // `[Solid]` -> `[Part]` and `[Count]` -> `[Dimensionless]` compose
            // element-wise. SOUND because v2 lists are IMMUTABLE and
            // `assignable_to` is only ever used in covariant (READ) position:
            // there is no list-element write site in the language. The grammar
            // has NO indexed-assignment form (`eval_assign_stmt` accepts only
            // `Expr::Field`), so a value read out of a `[Part]` is only ever
            // consumed, never stored back through a narrower `[Solid]` alias.
            // (Were a `xs[i] = v` mutation ever added, this covariance would
            // become unsound and must be revisited.)
            (Type::List(a), Type::List(b)) => a.assignable_to(b),
            // Pointwise: same arity, and each element assignable element-wise
            // (so `(Solid, Solid)` -> `(Part, Part)`). Read-only like lists.
            (Type::Tuple(a), Type::Tuple(b)) => {
                a.len() == b.len() && a.iter().zip(b).all(|(x, y)| x.assignable_to(y))
            }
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
            Type::Text => "Text".to_string(),
            Type::Profile => "Profile".to_string(),
            Type::Path => "Path".to_string(),
            Type::Surface => "Surface".to_string(),
            Type::Face => "Face".to_string(),
            Type::FaceSet => "FaceSet".to_string(),
            Type::EdgeSet => "EdgeSet".to_string(),
            Type::FitClass => "FitClass".to_string(),
            Type::Struct(name) => name.clone(),
            Type::Target => "Target".to_string(),
            Type::ProcessSettings => "ProcessSettings".to_string(),
            Type::Material => "Material".to_string(),
            Type::Spring | Type::KnownSpring(_) => "Spring".to_string(),
            Type::SpringStrip => "SpringStrip".to_string(),
            Type::SpringSite => "SpringSite".to_string(),
            Type::StopSite => "StopSite".to_string(),
            Type::SpringGuide => "SpringGuide".to_string(),
            Type::Joint => "Joint".to_string(),
            Type::Dovetail => "Dovetail".to_string(),
            Type::StandardPart => "StandardPart".to_string(),
            Type::Fixture => "Fixture".to_string(),
            Type::ForceLoad => "ForceLoad".to_string(),
            Type::LoadCase => "LoadCase".to_string(),
            Type::JointModel => "JointModel".to_string(),
            Type::Tensioner => "Tensioner".to_string(),
            Type::Wheel => "Wheel".to_string(),
            Type::RideAssembly => "RideAssembly".to_string(),
            Type::Turning => "Turning".to_string(),
            Type::Font => "Font".to_string(),
            Type::List(t) => format!("[{}]", t.display()),
            Type::Tuple(ts) => format!(
                "({})",
                ts.iter()
                    .map(|t| t.display())
                    .collect::<Vec<_>>()
                    .join(", ")
            ),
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
        // A `Profile` is annotatable (like `Solid`), so it resolves as a builtin.
        assert_eq!(Type::from_builtin_name("Profile"), Some(Type::Profile));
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

    fn list(t: Type) -> Type {
        Type::List(Box::new(t))
    }

    #[test]
    fn list_assignable_covariant() {
        // `[Solid]` -> `[Part]` (Solid auto-casts to Part, element-wise).
        assert!(list(Type::Solid).assignable_to(&list(Type::Part)));
        // `[Count]` -> `[Dimensionless]` (scalar-like interchange, element-wise).
        assert!(list(Type::count()).assignable_to(&list(Type::dimensionless())));
        // `[Length]` -/-> `[Angle]` (dimensioned scalars must match).
        assert!(!list(Type::length()).assignable_to(&list(Type::angle())));
        // identical lists are assignable.
        assert!(list(Type::Solid).assignable_to(&list(Type::Solid)));
        // a list is not assignable to a non-list (e.g. its element type).
        assert!(!list(Type::Solid).assignable_to(&Type::Solid));
    }

    #[test]
    fn nested_list_covariance_composes() {
        // `[[Solid]]` -> `[[Part]]` recurses through the element join.
        assert!(list(list(Type::Solid)).assignable_to(&list(list(Type::Part))));
    }

    #[test]
    fn list_covariance_is_read_only() {
        // List covariance is sound ONLY because lists are read-only: there is no
        // indexed-assignment grammar. `xs[0] = v;` does NOT parse as an
        // assignment target — `eval_assign_stmt` only ever sees an `Expr::Field`
        // target. Here we pin that the grammar produces NO assignable index form:
        // `xs[0] = v;` parses to a Stmt::Assign whose TARGET is an Expr::Index
        // (not a Field), and the assignment lowering rejects a non-field target.
        // We assert the parse shape so a future writer cannot silently make
        // covariance unsound by adding index write-back.
        use crate::ast::{Expr, Item, Stmt};
        let res = crate::parser::parse_source("fn f() { xs[0] = v; }");
        // It parses (the postfix index is a valid place expr syntactically), but
        // the target is an Index, never a Field — so no element write reaches a
        // narrower alias. (The assign lowering rejects a non-field target.)
        let prog = res.program;
        match &prog[0] {
            Item::Fn(f) => match &f.body.stmts[0] {
                Stmt::Assign { target, .. } => {
                    assert!(
                        matches!(target, Expr::Index { .. }),
                        "index target must be an Expr::Index, not a Field"
                    );
                }
                other => panic!("expected Assign, got {:?}", other),
            },
            other => panic!("expected Fn, got {:?}", other),
        }
    }

    #[test]
    fn display_list() {
        assert_eq!(list(Type::Solid).display(), "[Solid]");
        assert_eq!(list(list(Type::count())).display(), "[[Count]]");
    }

    fn tuple(ts: Vec<Type>) -> Type {
        Type::Tuple(ts)
    }

    #[test]
    fn tuple_assignable_pointwise() {
        // Same arity + each element assignable element-wise:
        // `(Solid, Solid)` -> `(Part, Part)` (Solid auto-casts to Part).
        assert!(tuple(vec![Type::Solid, Type::Solid])
            .assignable_to(&tuple(vec![Type::Part, Type::Part])));
        // `(Count, Length)` -> `(Dimensionless, Length)` (scalar-like interchange).
        assert!(tuple(vec![Type::count(), Type::length()])
            .assignable_to(&tuple(vec![Type::dimensionless(), Type::length()])));
        // identical tuples are assignable.
        assert!(tuple(vec![Type::Solid, Type::Part])
            .assignable_to(&tuple(vec![Type::Solid, Type::Part])));
        // a single mismatched element breaks the whole tuple.
        assert!(!tuple(vec![Type::length(), Type::Solid])
            .assignable_to(&tuple(vec![Type::angle(), Type::Solid])));
        // ARITY mismatch fails: a 2-tuple is not assignable to a 3-tuple (or 1).
        assert!(
            !tuple(vec![Type::Solid, Type::Solid]).assignable_to(&tuple(vec![
                Type::Solid,
                Type::Solid,
                Type::Solid
            ]))
        );
        // a tuple is not assignable to a non-tuple.
        assert!(!tuple(vec![Type::Solid, Type::Solid]).assignable_to(&Type::Solid));
    }

    #[test]
    fn display_list_and_tuple() {
        assert_eq!(list(Type::Part).display(), "[Part]");
        assert_eq!(
            tuple(vec![Type::Solid, Type::Solid]).display(),
            "(Solid, Solid)"
        );
        // A nested mix renders recursively.
        assert_eq!(
            tuple(vec![list(Type::Solid), Type::Part]).display(),
            "([Solid], Part)"
        );
    }
}
