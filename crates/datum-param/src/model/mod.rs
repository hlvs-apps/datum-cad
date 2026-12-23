//! The NEUTRAL parametric model: what a datum design is as a parametric CAD document,
//! independent of any target program.
//!
//! - **Parameters** ([`Parameter`]): the part function's arguments, each with its
//!   dimension, default, a derived parameter's EXPRESSION, the structural flag and the
//!   valid range the guards give.
//! - **Expressions**: every number of the model is an [`ExprId`] of the model's own
//!   [`ExprArena`] (datum's hash-consed expression graph, Phase 1) — a constant, a
//!   parameter, or an expression over the parameters. The arena's recorded values are the
//!   DEFAULT point.
//! - **Components** ([`Component`]): one per distinct part, built in the part's OWN
//!   modeling frame (the frame `datum export` writes the part's STEP in). Each holds an
//!   ordered feature list ([`Feature`]) — sketches, extrudes, revolves, sweeps, lofts,
//!   primitives, fillets / chamfers / shells, combines, moves, mirrors, patterns, holes
//!   and frozen bodies — and, for a sub-assembly, child [`Occurrence`]s.
//! - **Occurrences** ([`Occurrence`]): a component placed by a rigid [`Placement`]
//!   (datum's solved pose) under its member name; identical copies of a part are ONE
//!   component with several occurrences.
//! - **Connectors** ([`Connector`]): datum's connectors as data (kind, the two occurrences,
//!   their mate frames).
//! - **Joints** ([`Joint`]): what places each occurrence relative to another — a kind, two
//!   mate frames and the motion at the pose, as expressions — so every occurrence's pose is
//!   computable at any parameter point ([`EvaluatedModel::poses`]).
//! - **References** ([`EdgeKey`], [`FaceKey`]): geometric keys (a point plus a direction /
//!   normal, as expressions) that a recomputing target can re-select by.
//!
//! The model is plain data: [`ModelBuilder`] builds one, [`ParamModel::validate`] checks
//! it, [`ParamModel::evaluate`] computes every number at a parameter point. The contract
//! (frames, sign conventions, body-slot semantics): `docs/targets/MODEL.md`.

mod build;
mod eval;
mod loops;
mod prune;
mod validate;

pub use build::{BuildError, BuilderMark, ModelBuilder};
pub use eval::{
    axis_unit, frame_transform, joint_motion, turn_within, EvalIssue, EvaluatedFeature,
    EvaluatedModel, GuardStatus,
};
pub(crate) use loops::{area_issues, sketch_areas, sketch_loops, Loop};
pub use validate::{ModelError, MAX_OCCURRENCES};

pub use datum_core::param::{CmpOp, Cond, ExprArena, ExprId, Func, Node};
pub use datum_core::text::TextProfile;
pub use datum_core::units::{Dimension, Quantity};

/// A model-space three-vector of expressions (a point in mm, or a direction whose
/// components are dimensionless).
pub type V3 = [ExprId; 3];

/// A point of a sketch plane, in the plane's `(u, v)` coordinates (mm expressions).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct P2 {
    pub u: ExprId,
    pub v: ExprId,
}

/// The whole parametric document. `Debug` (which an export's identity hashes) leaves
/// [`Self::threads`] out while it is [`ThreadMode::None`]: a design without printed threads
/// keeps the identity it had before the field.
#[derive(Clone, PartialEq)]
pub struct ParamModel {
    /// The design's name (the part function, or the emitted deliverable).
    pub name: String,
    /// Every expression of the model. Its recorded values are the DEFAULT point.
    pub arena: ExprArena,
    /// The parameters, in declaration order (a derived parameter reads only earlier ones).
    pub params: Vec<Parameter>,
    /// Conditions the parameters must satisfy for the model to describe the design
    /// (datum's guards: `require`s, branch decisions, range bounds).
    pub guards: Vec<ModelGuard>,
    /// The component definitions, indexed by [`ComponentId`].
    pub components: Vec<Component>,
    /// The top level's occurrences (the root assembly), in member order.
    pub occurrences: Vec<Occurrence>,
    /// The connectors between occurrences, in source order.
    pub connectors: Vec<Connector>,
    /// The joints that place the occurrences (`docs/targets/JOINTS.md`), each `base` placed
    /// before its `placed`. An occurrence no joint places sits at its placement (the
    /// ground, a sub-assembly).
    pub joints: Vec<Joint>,
    /// The joints that CLOSE a loop (`docs/targets/JOINTS.md` §1): a connector whose two
    /// occurrences the [`Self::joints`] tree already places. They place nothing — at the
    /// model's pose each holds by construction (its motion read off the solved poses) — but
    /// a target that solves loops (Fusion) keeps the loop closed when its mechanism moves.
    pub loop_joints: Vec<Joint>,
    /// The MOTION checks (`docs/targets/JOINTS.md` §6): datum's own solve of the design at
    /// other values of a parameter that drives a mechanism joint, which a target reproduces
    /// by moving the driving joints' values alone (its solver closing the loops).
    pub motions: Vec<MotionCheck>,
    /// Numbers that DEPEND on parameters but are no expression (datum's frozen numbers,
    /// `W0901`): the model holds them as constants at the default point; every target
    /// states them as fixed at export.
    pub fixed: Vec<FixedNumber>,
    /// How the design's printed threads are exported (LANGUAGE.md §11.4).
    pub threads: ThreadMode,
}

impl std::fmt::Debug for ParamModel {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let ParamModel {
            name,
            arena,
            params,
            guards,
            components,
            occurrences,
            connectors,
            joints,
            loop_joints,
            motions,
            fixed,
            threads,
        } = self;
        let mut d = f.debug_struct("ParamModel");
        d.field("name", name)
            .field("arena", arena)
            .field("params", params)
            .field("guards", guards)
            .field("components", components)
            .field("occurrences", occurrences)
            .field("connectors", connectors)
            .field("joints", joints)
            .field("loop_joints", loop_joints)
            .field("motions", motions)
            .field("fixed", fixed);
        if *threads != ThreadMode::None {
            d.field("threads", threads);
        }
        d.finish()
    }
}

/// How a model carries the design's printed threads ([`ParamModel::threads`]).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ThreadMode {
    /// The design has no printed thread.
    #[default]
    None,
    /// The target's own ISO threads ([`FeatureKind::Thread`]) on the plain cylinders / bores.
    Iso,
    /// The printed geometry, as datum builds it (`--printed-threads`).
    Printed,
}

/// A number held constant although it depends on parameters (see [`ParamModel::fixed`]).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FixedNumber {
    /// Where it sits (`component/feature:path`, or datum's IR slot name).
    pub site: String,
    /// The parameters it depends on but does not follow.
    pub depends_on: Vec<String>,
    /// Why (`computed by hypot`, `a joint's sized dimension`, …).
    pub note: String,
}

/// One parameter.
#[derive(Clone, Debug, PartialEq)]
pub struct Parameter {
    /// datum's parameter name (a target may have to rename it; it keeps this as a note).
    pub name: String,
    /// Its declared dimension.
    pub dim: Dimension,
    /// Its value at the default point.
    pub default: Quantity,
    /// Free (a leaf of the arena) or derived (an expression over earlier parameters).
    pub role: ParamRole,
    /// Whether changing it changes HOW MUCH geometry there is (a loop bound, an index):
    /// a target cannot follow a change of it without a re-export.
    pub structural: bool,
    /// The valid range the guards give, where known.
    pub range: ParamRange,
    /// datum's own note on it (`computed in fn main: …`); empty when none.
    pub comment: String,
    /// The author's DESCRIPTION — the parameter's `///` doc comment in the source
    /// (LANGUAGE.md §1.1), verbatim: what it changes, in the author's words. Every target
    /// shows it with the parameter (Fusion: the user parameter's comment, FUSION.md §3.4).
    pub description: Option<String>,
    /// Of a parameter flattened from a struct argument / module context (`c.tb`): the
    /// description of that struct parameter / context.
    pub group: Option<String>,
    /// Where datum's source declares it (a missing description is reported there, `W0960`).
    pub declared_at: Option<datum_core::span::Span>,
}

/// How a parameter gets its value.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ParamRole {
    /// Set directly: `leaf` is its `Node::Param` in the arena.
    Free { leaf: ExprId },
    /// Computed: `expr` reads only free parameters (a target may name the earlier
    /// derived ones inside it).
    Derived { expr: ExprId },
}

/// One end of a [`ParamRange`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bound {
    pub value: Quantity,
    /// Whether the bound itself is allowed.
    pub inclusive: bool,
}

/// The constant bounds the guards put on one parameter.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ParamRange {
    pub min: Option<Bound>,
    pub max: Option<Bound>,
}

/// One condition on the parameters: `cond` must evaluate to `outcome`.
#[derive(Clone, Debug, PartialEq)]
pub struct ModelGuard {
    pub cond: Cond,
    pub outcome: bool,
    /// Whether it fixes a structure (a loop bound, an index).
    pub structural: bool,
    /// Where it comes from (e.g. `require(hole_d < d)`).
    pub note: String,
    /// The deciding expression in the datum source (`None`: a hand-built model).
    pub span: Option<datum_core::span::Span>,
}

/// An index into [`ParamModel::components`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct ComponentId(pub usize);

/// An index into a component's body slots ([`Component::bodies`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct BodyId(pub usize);

/// An index into a component's features ([`Component::features`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct FeatureId(pub usize);

/// What a component is.
#[derive(Clone, Debug, PartialEq)]
pub enum ComponentRole {
    /// A fabricated part (or a sub-assembly of them).
    Made,
    /// A fabricated sheet component with its export-time manufacturing settings.
    LaserCut {
        kerf_mm: f64,
        sheet_normal: [f64; 3],
    },
    /// A purchased standard part (a fastener, a bearing): never fabricated. Its features
    /// are its simplified envelope (usually one [`FeatureKind::Frozen`] body), or none —
    /// then a target only marks it.
    Purchased { designation: String },
    /// An installed spring, with an exact frozen operating shape and pose.
    DeformedElement { depends_on: Vec<String> },
    /// Environment geometry (`reference(…)`, an imported part): placed, not fabricated.
    Reference,
}

/// One component definition: a distinct part in its own modeling frame, or a
/// sub-assembly (child occurrences, no own features).
#[derive(Clone, Debug, PartialEq)]
pub struct Component {
    pub name: String,
    pub role: ComponentRole,
    /// The body SLOTS, by [`BodyId`]: names of the bodies the features create and modify.
    /// A slot holds one body, or several after a body pattern.
    pub bodies: Vec<String>,
    /// The timeline, in order.
    pub features: Vec<Feature>,
    /// Child occurrences (a sub-assembly), placed in this component's frame.
    pub occurrences: Vec<Occurrence>,
    /// What datum's own kernel built for this part, in its own modeling frame (`None`: a
    /// sub-assembly, a hand-built model, or a backend that cannot measure): a target checks
    /// its build against it ([`PartExpect`]).
    pub expect: Option<PartExpect>,
}

/// datum's exact build of one part, measured on its B-rep in the part's own modeling
/// frame (mm, mm², mm³): what a target's build of the component must reproduce. The
/// Fusion scripts compare their bodies with it after the recompute (docs/targets/FUSION.md
/// §12) and fail naming the part when they differ. `Debug` leaves [`Self::threads`] out
/// while it is 0 (an export's identity of a part without threads is unchanged).
#[derive(Clone, PartialEq)]
pub struct PartExpect {
    /// The number of solids.
    pub solids: usize,
    /// The total volume.
    pub volume: f64,
    /// The total face area.
    pub area: f64,
    /// The tight axis-aligned bounding box: minimum corner.
    pub min: [f64; 3],
    /// The tight axis-aligned bounding box: maximum corner.
    pub max: [f64; 3],
    /// The total absolute TURNING of the surface (mm): `∫ |κ₁ + κ₂| dA` over the faces
    /// plus `Σ ℓ · |θ|` over the sharp edges (`θ` the angle between the two faces'
    /// normals) — measured on a mesh of datum's build ([`mesh_turning`]). It bounds how
    /// much the area changes when the surface moves by a small distance (Steiner:
    /// `|ΔA| ≤ ε · turning`, [`PartExpect::tolerances`]). `0`: not measured (a hand-built
    /// model; the area bound is then the floor alone).
    pub turning: f64,
    /// How many [`FeatureKind::Thread`] the component carries: the check measures its bodies
    /// with them NOT modeled (datum's build is the plain cylinder / bore) and checks each
    /// one's ISO designation and class. `0`: none (the check row is unchanged).
    pub threads: usize,
}

/// The SURFACE TOLERANCE of a target's build against datum's (mm): every point of the
/// target's surface within this distance of datum's surface counts as the same part.
/// `1e-4 mm` (0.1 µm) is far below anything that can be fabricated, and above the ~1e-5 mm a
/// target's own booleans on helical faces come out off (docs/targets/FUSION.md §12).
pub const SURFACE_TOL_MM: f64 = 1e-4;

impl std::fmt::Debug for PartExpect {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let PartExpect {
            solids,
            volume,
            area,
            min,
            max,
            turning,
            threads,
        } = self;
        let mut d = f.debug_struct("PartExpect");
        d.field("solids", solids)
            .field("volume", volume)
            .field("area", area)
            .field("min", min)
            .field("max", max)
            .field("turning", turning);
        if *threads != 0 {
            d.field("threads", threads);
        }
        d.finish()
    }
}

impl PartExpect {
    /// The volume and area bounds `(|ΔV| mm³, |ΔA| mm²)` a build whose surface lies within
    /// `eps` (mm) of datum's satisfies — first order in `eps` (docs/targets/FUSION.md §12):
    ///
    /// - VOLUME: the two solids differ only inside the shell of thickness `eps` round
    ///   datum's surface, whose volume is `eps · A` to first order: `|ΔV| ≤ eps · A`.
    /// - AREA: a surface moved along its normal by `h(p)`, `|h| ≤ eps`, changes its area by
    ///   `∫ 2H h dA` (`H` the mean curvature) plus, at a sharp edge, `ℓ · θ · h` (Steiner's
    ///   formula for an offset body: `dA/dε = ∫ 2H dA + Σ ℓ θ`), so `|ΔA| ≤ eps · turning`.
    ///
    /// Each gets a tiny floor for the round-off of the measurement itself (1e-9 relative,
    /// 1e-6 absolute).
    pub fn tolerances(&self, eps: f64) -> (f64, f64) {
        let floor = |v: f64| 1e-6 + 1e-9 * v.abs();
        (
            eps * self.area.abs() + floor(self.volume),
            eps * self.turning.abs() + floor(self.area),
        )
    }
}

/// The total absolute turning of a closed triangle mesh (mm, see [`PartExpect::turning`]):
/// `Σ ℓ · θ` over its edges, `θ` the angle between the normals of the two triangles that
/// share the edge (the polyhedral form of `∫ |2H| dA` plus the sharp edges; exact for a
/// polyhedron, and it converges to the smooth value as the mesh is refined — a cylinder of
/// length `L` gives `2πL` at any resolution). Vertices are welded by position (to 1e-6 mm:
/// a kernel mesh repeats a face boundary's points in each face); an edge not shared by
/// exactly two triangles (a mesh seam, a degenerate triangle) adds nothing.
pub fn mesh_turning(positions: &[[f64; 3]], tris: &[[u32; 3]]) -> f64 {
    use std::collections::BTreeMap;
    let key = |p: &[f64; 3]| p.map(|v| (v * 1e6).round() as i64);
    let mut ids: BTreeMap<[i64; 3], u32> = BTreeMap::new();
    let mut welded: Vec<u32> = Vec::with_capacity(positions.len());
    let mut points: Vec<[f64; 3]> = Vec::new();
    for p in positions {
        let n = ids.len() as u32;
        let id = *ids.entry(key(p)).or_insert(n);
        if id == n {
            points.push(*p);
        }
        welded.push(id);
    }
    let sub = |a: [f64; 3], b: [f64; 3]| [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    let cross = |a: [f64; 3], b: [f64; 3]| {
        [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ]
    };
    let norm = |a: [f64; 3]| (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
    let mut normals: Vec<Option<[f64; 3]>> = Vec::with_capacity(tris.len());
    let mut edges: BTreeMap<(u32, u32), Vec<usize>> = BTreeMap::new();
    for (t, tri) in tris.iter().enumerate() {
        let v = tri.map(|i| welded.get(i as usize).copied().unwrap_or(0));
        let pt = |i: u32| points.get(i as usize).copied().unwrap_or([0.0; 3]);
        let n = cross(sub(pt(v[1]), pt(v[0])), sub(pt(v[2]), pt(v[0])));
        let l = norm(n);
        normals.push(
            (l > 1e-18 && v[0] != v[1] && v[1] != v[2] && v[0] != v[2]).then(|| n.map(|c| c / l)),
        );
        for k in 0..3 {
            let (a, b) = (v[k], v[(k + 1) % 3]);
            if a != b {
                edges.entry((a.min(b), a.max(b))).or_default().push(t);
            }
        }
    }
    let mut total = 0.0;
    for ((a, b), ts) in &edges {
        let [t0, t1] = ts.as_slice() else { continue };
        let (Some(n0), Some(n1)) = (normals[*t0], normals[*t1]) else {
            continue;
        };
        let c = (n0[0] * n1[0] + n0[1] * n1[1] + n0[2] * n1[2]).clamp(-1.0, 1.0);
        let len = norm(sub(points[*a as usize], points[*b as usize]));
        total += len * c.acos();
    }
    total
}

/// One timeline feature.
#[derive(Clone, Debug, PartialEq)]
pub struct Feature {
    /// Unique within its component.
    pub name: String,
    pub kind: FeatureKind,
}

/// The coordinate planes through the origin. Each has a right-handed `(u, v)` frame:
/// `XY`: u = +X, v = +Y (normal +Z); `XZ`: u = +X, v = +Z (normal −Y); `YZ`: u = +Y,
/// v = +Z (normal +X).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum BasePlane {
    XY,
    XZ,
    YZ,
}

/// The coordinate axes through the origin.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Axis {
    X,
    Y,
    Z,
}

/// The plane a sketch lies on, with its `(u, v)` frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SketchPlane {
    /// A coordinate plane.
    Base(BasePlane),
    /// A coordinate plane moved `distance` along its normal (frame translated with it).
    Offset { base: BasePlane, distance: ExprId },
    /// A coordinate plane turned by `angle` about a coordinate `axis` lying in it
    /// (right-handed; the frame turns with it).
    Angled {
        base: BasePlane,
        axis: Axis,
        angle: ExprId,
    },
    /// The plane normal to the path of sketch `path` at its START, origin at the start
    /// point. Its in-plane axes are not defined: only a circle centred on `(0, 0)` may lie
    /// on it (a pipe section).
    PathStart { path: FeatureId },
}

/// One piece of an outline or chain: a line or a three-point arc to `to`.
#[derive(Clone, Debug, PartialEq)]
pub enum Segment {
    Line {
        to: P2,
    },
    /// The arc from the previous point through `mid` to `to`. `radius` is the arc's
    /// radius as an expression when the source knows it (a target may dimension it);
    /// else a target pins the three points.
    Arc {
        mid: P2,
        to: P2,
        radius: Option<ExprId>,
    },
}

/// One curve of a sketch.
#[derive(Clone, Debug, PartialEq)]
pub enum Curve {
    /// A full circle (closed).
    Circle { center: P2, diameter: ExprId },
    /// A closed ellipse with full diameters along the sketch's u and v axes.
    Ellipse {
        center: P2,
        width: ExprId,
        height: ExprId,
    },
    /// An axis-aligned rectangle (closed): `corner` and the corner + (`width`, `height`).
    Rect {
        corner: P2,
        width: ExprId,
        height: ExprId,
    },
    /// A closed polyline through `vertices` (at least 3).
    Polygon { vertices: Vec<P2> },
    /// A closed chain of lines and arcs from `start`; the last segment ends at `start`.
    Outline { start: P2, segments: Vec<Segment> },
    /// An OPEN chain (a sweep path) from `start`.
    Chain { start: P2, segments: Vec<Segment> },
    /// An open smooth spline through model-space points (a free 3D sweep path); the
    /// sketch plane is irrelevant for it.
    Spline { points: Vec<V3> },
    /// An open right-handed HELIX in model space, datum's `helix_path` frame: about the
    /// axis parallel to `+Z` through `(-radius, 0, 0)`, from the origin (where it heads
    /// `+Y`), rising `pitch` per turn for `turns` turns. The sketch plane is irrelevant for
    /// it. A sweep along it carries its profile as the helix's AXIAL section: the profile
    /// lies on the `XZ` plane (`u` radially outward, `v` along the axis), and every
    /// section is that profile turned and raised by the screw motion (Pappus).
    Helix {
        radius: ExprId,
        pitch: ExprId,
        turns: ExprId,
    },
}

impl Curve {
    /// Whether the curve is closed (a profile loop) rather than a path.
    pub fn is_closed(&self) -> bool {
        !matches!(
            self,
            Curve::Chain { .. } | Curve::Spline { .. } | Curve::Helix { .. }
        )
    }
}

/// A sketch: curves on a plane. A PROFILE sketch holds only closed curves, in one or more
/// filled AREAS: each area is its outer boundary followed by the holes in it, and areas are
/// clear of each other or lie in a hole of one another. A PATH sketch holds exactly one open
/// curve. A sketch of LETTERS is a profile sketch without curves of its own. `Debug` (which an
/// export's identity hashes) leaves [`Self::area_starts`] and [`Self::letters`] out while they are
/// empty: a sketch without them keeps the identity it had before the fields.
#[derive(Clone, PartialEq)]
pub struct Sketch {
    pub plane: SketchPlane,
    pub curves: Vec<Curve>,
    /// Where in [`Self::curves`] each area after the first starts, ascending (its outer
    /// boundary). Empty: one area.
    pub area_starts: Vec<usize>,
    /// Letters of a text instead of curves: every distinct shape once and where it stands, as
    /// datum's own text has them. Lines and exact arcs, in numbers no parameter moves; every area
    /// of every letter is one of the sketch's.
    pub letters: Option<Box<TextProfile>>,
}

impl std::fmt::Debug for Sketch {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let Sketch {
            plane,
            curves,
            area_starts,
            letters,
        } = self;
        let mut d = f.debug_struct("Sketch");
        d.field("plane", plane).field("curves", curves);
        if !area_starts.is_empty() {
            d.field("area_starts", area_starts);
        }
        if let Some(letters) = letters {
            d.field("letters", letters);
        }
        d.finish()
    }
}

impl Sketch {
    /// A sketch of one area (its outer boundary, then its holes), or of one path.
    pub fn new(plane: SketchPlane, curves: Vec<Curve>) -> Sketch {
        Sketch {
            plane,
            curves,
            area_starts: Vec::new(),
            letters: None,
        }
    }

    /// A profile sketch of the letters of `text`.
    pub fn of_letters(plane: SketchPlane, text: TextProfile) -> Sketch {
        Sketch {
            letters: Some(Box::new(text)),
            ..Sketch::new(plane, Vec::new())
        }
    }

    /// A profile sketch of several filled areas, each its outer boundary and its holes.
    pub fn of_areas(plane: SketchPlane, areas: Vec<Vec<Curve>>) -> Sketch {
        let mut out = Sketch::new(plane, Vec::new());
        for (k, area) in areas.into_iter().enumerate() {
            if k > 0 {
                out.area_starts.push(out.curves.len());
            }
            out.curves.extend(area);
        }
        out
    }

    /// `per_curve` (one item per curve of the sketch) grouped by area.
    pub(crate) fn by_area<'a, T>(&self, per_curve: &'a [T]) -> Vec<&'a [T]> {
        let mut out = Vec::with_capacity(self.area_starts.len() + 1);
        let mut rest = per_curve;
        let mut at = 0;
        for &start in &self.area_starts {
            let (area, more) = rest.split_at(start.saturating_sub(at).min(rest.len()));
            out.push(area);
            rest = more;
            at = start;
        }
        out.push(rest);
        out
    }
}

/// Where a body-making feature puts its result.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BodyOp {
    /// A new body in this (so far empty) slot.
    New(BodyId),
    /// Fused onto the slot's body.
    Join(BodyId),
    /// Subtracted from the slot's body.
    Cut(BodyId),
    /// Intersected with the slot's body.
    Intersect(BodyId),
}

impl BodyOp {
    pub fn body(self) -> BodyId {
        match self {
            BodyOp::New(b) | BodyOp::Join(b) | BodyOp::Cut(b) | BodyOp::Intersect(b) => b,
        }
    }
}

/// Which way an extrude goes from its sketch plane.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ExtentDirection {
    /// Along the plane's normal (`u × v`).
    Positive,
    /// Against it.
    Negative,
}

/// A primitive solid in its datum frame. A target decides how to build it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Primitive {
    /// One corner at the origin, the box in `+X +Y +Z`.
    Box { x: ExprId, y: ExprId, z: ExprId },
    /// Base disc on XY centred on the origin, axis `+Z`.
    Cylinder { diameter: ExprId, height: ExprId },
    /// Base disc on XY centred on the origin, axis `+Z`; `top_diameter` may be 0.
    Cone {
        base_diameter: ExprId,
        top_diameter: ExprId,
        height: ExprId,
    },
    /// Centred on the origin.
    Sphere { diameter: ExprId },
}

/// A geometric EDGE key: an edge passing through `point` whose tangent there is parallel
/// to `direction` (mm / dimensionless expressions, the body's frame).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EdgeKey {
    pub point: V3,
    pub direction: V3,
}

/// A geometric FACE key: the face through `point` whose OUTWARD normal there is `normal`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FaceKey {
    pub point: V3,
    pub normal: V3,
}

/// The edges a fillet / chamfer rounds.
#[derive(Clone, Debug, PartialEq)]
pub enum EdgeSelection {
    /// Every edge of the body.
    All,
    /// The edges the keys pick (each key exactly one edge).
    Keys(Vec<EdgeKey>),
}

/// How a combine merges its tools into its target.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CombineOp {
    Join,
    Cut,
    Intersect,
}

/// A rigid motion of bodies.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Motion {
    /// By the vector `offset` (mm).
    Translate { offset: V3 },
    /// About the axis through the origin along `axis` (dimensionless), right-handed.
    Rotate { axis: V3, angle: ExprId },
}

/// What a pattern repeats.
#[derive(Clone, Debug, PartialEq)]
pub enum PatternOf {
    /// The body slot's bodies: the slot then holds the original and every copy.
    Bodies(BodyId),
    /// Earlier features (e.g. a cut or a hole), re-applied at every copy position.
    Features(Vec<FeatureId>),
}

/// Where a pattern's copies go. Copy `k` (`k = 0 … count − 1`; copy 0 is the original).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PatternLayout {
    /// Translated `k · spacing` along the `+direction` axis.
    Linear {
        direction: Axis,
        count: ExprId,
        spacing: ExprId,
    },
    /// Turned `k · angle / count` about `axis` (right-handed): `angle` is the total
    /// sweep — a full turn spaces the copies evenly.
    Circular {
        axis: Axis,
        count: ExprId,
        angle: ExprId,
    },
}

/// How deep a hole goes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HoleExtent {
    Blind(ExprId),
    /// Through everything along the hole's direction.
    Through,
}

/// The hole's entry shape.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HoleKind {
    Simple,
    Counterbore { diameter: ExprId, depth: ExprId },
    Countersink { diameter: ExprId, angle: ExprId },
}

/// A drilled hole: its axis starts at `at` on `plane` and runs AGAINST the plane's
/// normal (into the material under a plane facing out of it).
#[derive(Clone, Debug, PartialEq)]
pub struct Hole {
    pub body: BodyId,
    pub plane: SketchPlane,
    pub at: P2,
    pub diameter: ExprId,
    pub extent: HoleExtent,
    pub kind: HoleKind,
    /// The drill-point angle of a blind hole's bottom; `None` is a FLAT bottom.
    pub tip_angle: Option<ExprId>,
}

/// Frozen geometry: a stable id and the exact B-rep datum built
/// (`GeometryBackend::describe_brep`, in the component's frame, mm). A target needs the
/// B-rep to build the body; without it the feature is reported unsupported.
#[derive(Clone, Debug, PartialEq)]
pub struct FrozenRef {
    /// What the geometry is (the IR shape it froze, a file, …) — a stable id.
    pub id: String,
    /// The exact B-rep description (boxed: it is large).
    pub brep: Option<Box<datum_core::geom::BrepDesc>>,
}

/// Geometry that cannot be parametric: built as an exact, fixed body.
#[derive(Clone, Debug, PartialEq)]
pub struct Frozen {
    pub body: BodyId,
    pub geometry: FrozenRef,
    /// The parameters this geometry depends on but does NOT follow (a change of them
    /// needs a re-export).
    pub ignores: Vec<String>,
    /// Why the geometry has no parametric form (empty: not stated) — `datum export
    /// --explain-frozen` prints it.
    pub reason: String,
}

/// What a feature does.
#[derive(Clone, Debug, PartialEq)]
pub enum FeatureKind {
    Sketch(Sketch),
    /// An exact clamped, open-uniform tensor-product sheet. Rows are V, columns U.
    /// Each rectangular UV window is relative to the preceding window, inner first.
    SurfacePatch {
        body: BodyId,
        net: Vec<Vec<V3>>,
        trims: Vec<[ExprId; 4]>,
        /// Parameters a fixed base-feature sheet must hold at their export values.
        /// Includes dependencies of slots that perturbation found untrackable.
        fixed_drivers: Vec<String>,
        /// The exact topology and spline boundaries for targets that materialize the
        /// sheet in a base feature. Evaluated at this export's default parameter point.
        default_sheet: Box<datum_core::geom::BrepDesc>,
    },
    Extrude {
        profile: FeatureId,
        distance: ExprId,
        direction: ExtentDirection,
        op: BodyOp,
    },
    /// About a coordinate `axis` lying in the profile's plane, by `angle` (right-handed).
    Revolve {
        profile: FeatureId,
        axis: Axis,
        angle: ExprId,
        op: BodyOp,
    },
    Sweep {
        profile: FeatureId,
        path: FeatureId,
        op: BodyOp,
    },
    /// Through two or more profile sketches, in order.
    Loft {
        sections: Vec<FeatureId>,
        op: BodyOp,
    },
    Primitive {
        shape: Primitive,
        body: BodyId,
    },
    Fillet {
        body: BodyId,
        edges: EdgeSelection,
        radius: ExprId,
    },
    Chamfer {
        body: BodyId,
        edges: EdgeSelection,
        distance: ExprId,
    },
    /// Sew all input sheets into a single closed solid.
    Stitch {
        sheets: Vec<BodyId>,
        body: BodyId,
    },
    /// Consume the sheet and create one solid with the signed offset from its face.
    Thicken {
        sheet: BodyId,
        thickness: ExprId,
        body: BodyId,
    },
    /// Hollow the body to `thickness` (inwards), removing the `open` faces.
    Shell {
        body: BodyId,
        open: Vec<FaceKey>,
        thickness: ExprId,
    },
    /// Merge the tool slots into the target; the tools are consumed unless `keep_tools`.
    Combine {
        target: BodyId,
        tools: Vec<BodyId>,
        op: CombineOp,
        keep_tools: bool,
    },
    Move {
        bodies: Vec<BodyId>,
        motion: Motion,
    },
    /// Replace the slot's body by its reflection across the plane through the origin with
    /// normal `normal` (the source is not kept).
    Mirror {
        body: BodyId,
        normal: V3,
    },
    Pattern {
        of: PatternOf,
        layout: PatternLayout,
    },
    Hole(Hole),
    /// A target-native ISO metric thread on a cylindrical face (datum's printed thread
    /// exported as the ISO 68-1 thread, LANGUAGE.md §11.4).
    Thread(Thread),
    Frozen(Frozen),
}

/// A printed thread exported as the target's own ISO METRIC THREAD (LANGUAGE.md §11.4):
/// datum lowers the thread as the plain cylinder (a screw, on the nominal diameter) or bore
/// (a hole, on the ISO minor diameter `D1`) it is cut into, and this feature — always after
/// every body feature of its component — puts the target's thread (ISO metric profile,
/// designation `M<d>x<p>`, class `6g` / `6H`, modeled, the face's full length) on the
/// cylindrical face of [`Thread::radius`] on its axis. Every number is fixed at export.
#[derive(Clone, Debug, PartialEq)]
pub struct Thread {
    /// A hole's thread (`printed_thread_hole`), else a screw's.
    pub internal: bool,
    /// Nominal diameter (mm).
    pub d: f64,
    /// Pitch (mm).
    pub pitch: f64,
    /// The thread's length (a screw) or depth (a hole) from its entry along the axis (mm).
    pub length: f64,
    /// The thread's entry point (the builder's `z = 0`) in the component's modeling frame
    /// (mm).
    pub origin: [f64; 3],
    /// The thread's axis (the builder's `+Z`, unit) in the component's modeling frame.
    pub axis: [f64; 3],
    /// The radius of the cylindrical face it lies on (mm): `d / 2`, or `D1 / 2` for a hole.
    pub radius: f64,
}

impl Thread {
    /// The target's designation: `M6x1`, `M8x1.25`.
    pub fn designation(&self) -> String {
        let f = |v: f64| {
            let t = format!("{v:.4}");
            t.trim_end_matches('0').trim_end_matches('.').to_string()
        };
        format!("M{}x{}", f(self.d), f(self.pitch))
    }

    /// The tolerance class: `6H` (internal) / `6g` (external) — ISO 965's medium fit.
    pub fn class(&self) -> &'static str {
        if self.internal {
            "6H"
        } else {
            "6g"
        }
    }
}

/// The construct classes a target reports its support for.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Construct {
    SurfacePatch,
    Parameter,
    Sketch,
    Extrude,
    Revolve,
    Sweep,
    Loft,
    Primitive,
    Fillet,
    Chamfer,
    Stitch,
    Thicken,
    Shell,
    Combine,
    Move,
    Mirror,
    Pattern,
    Hole,
    Thread,
    Frozen,
    Component,
    Occurrence,
    SubAssembly,
    Purchased,
    Connector,
    Joint,
}

impl Construct {
    /// Every construct, in declaration order.
    pub const ALL: [Construct; 26] = [
        Construct::SurfacePatch,
        Construct::Parameter,
        Construct::Sketch,
        Construct::Extrude,
        Construct::Revolve,
        Construct::Sweep,
        Construct::Loft,
        Construct::Primitive,
        Construct::Fillet,
        Construct::Chamfer,
        Construct::Stitch,
        Construct::Thicken,
        Construct::Shell,
        Construct::Combine,
        Construct::Move,
        Construct::Mirror,
        Construct::Pattern,
        Construct::Hole,
        Construct::Thread,
        Construct::Frozen,
        Construct::Component,
        Construct::Occurrence,
        Construct::SubAssembly,
        Construct::Purchased,
        Construct::Connector,
        Construct::Joint,
    ];

    /// Its lower-case name (`extrude`, …).
    pub fn name(self) -> &'static str {
        match self {
            Construct::SurfacePatch => "surface patch",
            Construct::Parameter => "parameter",
            Construct::Sketch => "sketch",
            Construct::Extrude => "extrude",
            Construct::Revolve => "revolve",
            Construct::Sweep => "sweep",
            Construct::Loft => "loft",
            Construct::Primitive => "primitive",
            Construct::Fillet => "fillet",
            Construct::Chamfer => "chamfer",
            Construct::Stitch => "stitch",
            Construct::Thicken => "thicken",
            Construct::Shell => "shell",
            Construct::Combine => "combine",
            Construct::Move => "move",
            Construct::Mirror => "mirror",
            Construct::Pattern => "pattern",
            Construct::Hole => "hole",
            Construct::Thread => "thread",
            Construct::Frozen => "frozen",
            Construct::Component => "component",
            Construct::Occurrence => "occurrence",
            Construct::SubAssembly => "sub-assembly",
            Construct::Purchased => "purchased",
            Construct::Connector => "connector",
            Construct::Joint => "joint",
        }
    }
}

impl FeatureKind {
    /// The construct class of this feature.
    pub fn construct(&self) -> Construct {
        match self {
            FeatureKind::Sketch(_) => Construct::Sketch,
            FeatureKind::Extrude { .. } => Construct::Extrude,
            FeatureKind::Revolve { .. } => Construct::Revolve,
            FeatureKind::Sweep { .. } => Construct::Sweep,
            FeatureKind::Loft { .. } => Construct::Loft,
            FeatureKind::Primitive { .. } => Construct::Primitive,
            FeatureKind::Fillet { .. } => Construct::Fillet,
            FeatureKind::Chamfer { .. } => Construct::Chamfer,
            FeatureKind::Stitch { .. } => Construct::Stitch,
            FeatureKind::Thicken { .. } => Construct::Thicken,
            FeatureKind::Shell { .. } => Construct::Shell,
            FeatureKind::Combine { .. } => Construct::Combine,
            FeatureKind::Move { .. } => Construct::Move,
            FeatureKind::Mirror { .. } => Construct::Mirror,
            FeatureKind::Pattern { .. } => Construct::Pattern,
            FeatureKind::Hole(_) => Construct::Hole,
            FeatureKind::Thread(_) => Construct::Thread,
            FeatureKind::SurfacePatch { .. } => Construct::SurfacePatch,
            FeatureKind::Frozen(_) => Construct::Frozen,
        }
    }
}

/// The rotation part of a [`Placement`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Rotation {
    Identity,
    /// About the axis through the origin along `axis` (dimensionless), right-handed.
    AxisAngle {
        axis: V3,
        angle: ExprId,
    },
    /// The images of the component's `+X`, `+Y`, `+Z` (orthonormal, right-handed): the
    /// form a solved pose comes in.
    Basis {
        x: V3,
        y: V3,
        z: V3,
    },
}

/// A rigid placement: rotate, then translate.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Placement {
    pub rotation: Rotation,
    pub translation: V3,
}

/// A component placed in its parent (the root, or a sub-assembly component).
#[derive(Clone, Debug, PartialEq)]
pub struct Occurrence {
    /// The member name segment (datum's `assembly(a, b, …)` binding); the full member
    /// name is the `/`-joined path from the root (`br/a`).
    pub name: String,
    pub component: ComponentId,
    pub placement: Placement,
}

/// An occurrence by its path of indices from the root (`[0, 1]` = the second child
/// occurrence of the root's first occurrence's component).
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct OccPath(pub Vec<usize>);

/// A mate frame in an occurrence's component frame: an origin and two axes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MateFrame {
    pub origin: V3,
    /// The mate axis (datum's frame `+Z`).
    pub z: V3,
    /// The reference direction (datum's frame `+X`).
    pub x: V3,
}

/// A degree of freedom in a connector's frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Dof {
    Tx,
    Ty,
    Tz,
    Rx,
    Ry,
    Rz,
}

/// A datum connector between two occurrences, kept as data (the connector that PLACES an
/// occurrence is also a [`Joint`]; one that closes a loop is data only).
#[derive(Clone, Debug, PartialEq)]
pub struct Connector {
    /// datum's connector kind (`bolted`, `glued`, `coaxial`, `hinge`, …).
    pub kind: String,
    pub a: OccPath,
    pub b: OccPath,
    pub frame_a: MateFrame,
    pub frame_b: MateFrame,
    /// The degrees of freedom the connector leaves free (in its frame).
    pub free: Vec<Dof>,
    /// A note (the fastener, the joint's spec …).
    pub note: String,
}

/// How a [`Joint`] lets its placed occurrence move relative to its base — datum's INTENDED
/// freedoms of the connector (never a residual looseness). The axis / normal is one of the
/// two mate frames' common axes.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum JointKind {
    /// No motion: the twist (`angle`, `offset` about / along `+Z`) is fixed.
    Rigid,
    /// Turns about `axis`.
    Revolute { axis: Axis },
    /// Travels along `axis`.
    Slider { axis: Axis },
    /// Turns about and travels along `axis`.
    Cylindrical { axis: Axis },
    /// Slides in the plane normal to `normal` and turns about it.
    Planar { normal: Axis },
    /// Turns freely about the frame origin.
    Ball,
}

impl JointKind {
    /// The axis the joint's `angle` turns about and its `offset` travels along.
    pub fn axis(self) -> Axis {
        match self {
            JointKind::Revolute { axis }
            | JointKind::Slider { axis }
            | JointKind::Cylindrical { axis } => axis,
            JointKind::Planar { normal } => normal,
            JointKind::Rigid | JointKind::Ball => Axis::Z,
        }
    }

    /// Its lower-case name (`rigid`, `revolute`, …).
    pub fn name(self) -> &'static str {
        match self {
            JointKind::Rigid => "rigid",
            JointKind::Revolute { .. } => "revolute",
            JointKind::Slider { .. } => "slider",
            JointKind::Cylindrical { .. } => "cylindrical",
            JointKind::Planar { .. } => "planar",
            JointKind::Ball => "ball",
        }
    }

    /// What its [`JointLimits`] bound: the turn (`Angle`) of a revolute joint, the travel
    /// (`Length`) of a slider; `None` — no limits — for every other kind.
    pub fn limited(self) -> Option<ValueKind> {
        match self {
            JointKind::Revolute { .. } => Some(ValueKind::Angle),
            JointKind::Slider { .. } => Some(ValueKind::Length),
            _ => None,
        }
    }
}

/// The range of a joint's free coordinate (rad for a turn, mm for a travel), in the joint's
/// own orientation (base → placed).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct JointLimits {
    pub lo: ExprId,
    pub hi: ExprId,
}

/// A JOINT: the connector (or the hardware mount) that places occurrence `placed` relative
/// to occurrence `base`. The pose it gives (`docs/targets/JOINTS.md`):
///
/// `pose(placed) = pose(base) ∘ F_base ∘ K ∘ F_placed⁻¹`, `K = T(offset · a) · R(a, angle)`
///
/// with `F` the mate frames ([`MateFrame`], each in its occurrence's component frame) and
/// `a` the kind's axis. `angle` / `offset` are the joint's coordinates at the model's pose (a
/// free coordinate's value, or a rigid joint's fixed twist). The model's joints are listed
/// so that every `base` is placed before (the ground first): datum's solve order.
#[derive(Clone, Debug, PartialEq)]
pub struct Joint {
    /// Unique within the model.
    pub name: String,
    pub kind: JointKind,
    /// The occurrence it is placed against (already placed).
    pub base: OccPath,
    /// The occurrence it places.
    pub placed: OccPath,
    pub frame_base: MateFrame,
    pub frame_placed: MateFrame,
    /// The turn about the axis (`Angle`) at the model's pose.
    pub angle: ExprId,
    /// The travel along the axis (`Length`) at the model's pose.
    pub offset: ExprId,
    /// The free coordinate's range (only for a [`JointKind::limited`] kind).
    pub limits: Option<JointLimits>,
    /// The connector it maps (index into [`ParamModel::connectors`]); `None` for a fastener
    /// or a panel nut mounted on its member.
    pub connector: Option<usize>,
    /// What it is (`bolted plate a → b`, the fastener …).
    pub note: String,
    /// Where each frame (`[base, placed]`) sits on its part's GEOMETRY, picked on datum's
    /// own build at export (`lower::anchor`): a target puts the joint origin there, so its
    /// own topological naming carries it when a parameter changes. `None`: no face or edge
    /// matches the frame (the target places it by the frame's numbers).
    pub anchors: [Option<Anchor>; 2],
    /// What each frame (`[base, placed]`) is in datum's source: the name of the face its
    /// interface is provided on (`provide(body.auflage, …)` → `auflage`), with the
    /// interface's index among the located interfaces of that face when there are several
    /// (`auflage_3`); a printed screw's `hole#` / `thread#` (numbered within the part by the
    /// target: its face name counts screws design-wide); a fastener's / panel nut's own frame
    /// the connector's kind. A target
    /// names the joint origin of the frame after it (`datum:auflage_3`, docs/targets/JOINTS.md
    /// §5). Empty: not known (the target falls back to the joint's name).
    pub labels: [String; 2],
}

/// One motion check ([`ParamModel::motions`]): parameter `param` moved to `value`, the
/// driving joints' motion values that reach it, and datum's solved pose of every occurrence
/// there.
#[derive(Clone, Debug, PartialEq)]
pub struct MotionCheck {
    pub param: String,
    pub value: Quantity,
    /// `(joint name, motion value)`: a placing joint whose coordinate datum's driver sets
    /// (a `slide` / `pivot` / `rail` with its `at`), moved by this much from the exported
    /// pose (mm for a travel, rad for a turn).
    pub drives: Vec<(String, f64)>,
    /// datum's solved pose of each occurrence there.
    pub poses: Vec<(OccPath, datum_core::assembly::Transform)>,
}

/// A B-rep entity of a part that a joint frame sits on (in the part's own modeling frame,
/// at the export values): the frame's origin lies on it and its `+Z` is along its normal
/// (`docs/targets/JOINTS.md` §5).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Anchor {
    pub kind: AnchorKind,
    /// A circle's centre, or the frame's origin (a point of the plane).
    pub point: [f64; 3],
    /// The circle's normal (its edge's orientation) or the face's OUTWARD normal (unit).
    pub normal: [f64; 3],
}

/// What an [`Anchor`] is.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum AnchorKind {
    /// A circular edge (a hole's rim, a shoulder's end) of this radius (mm); the frame's
    /// origin is on its axis, at `along` mm along the frame's `+Z` from its centre.
    Circle { radius: f64, along: f64 },
    /// A planar face (a contact face) through the frame's origin.
    Plane,
}

/// An occurrence's pose in the root's frame at an evaluated point ([`EvaluatedModel::poses`]).
#[derive(Clone, Debug, PartialEq)]
pub struct EvaluatedPose {
    pub path: OccPath,
    /// The `/`-joined member name.
    pub name: String,
    /// Row-major rotation + translation (mm): the root's coordinates of the component's.
    pub pose: datum_core::assembly::Transform,
    /// Whether a joint placed it (else its placement chain did).
    pub jointed: bool,
}

impl ParamModel {
    /// The value of `id` at the default point (the arena's recorded value).
    pub fn default_value(&self, id: ExprId) -> Option<Quantity> {
        self.arena.value(id)
    }

    /// The parameter `name`, if any.
    pub fn param(&self, name: &str) -> Option<&Parameter> {
        self.params.iter().find(|p| p.name == name)
    }

    /// The component `id`, if any.
    pub fn component(&self, id: ComponentId) -> Option<&Component> {
        self.components.get(id.0)
    }

    /// The occurrence at `path`, if any.
    pub fn occurrence(&self, path: &OccPath) -> Option<&Occurrence> {
        let mut list = &self.occurrences;
        let mut found = None;
        for &i in &path.0 {
            let occ = list.get(i)?;
            found = Some(occ);
            list = &self.components.get(occ.component.0)?.occurrences;
        }
        found
    }

    /// The constant default point: every FREE parameter's default, by name.
    pub fn default_point(&self) -> std::collections::BTreeMap<String, Quantity> {
        self.params
            .iter()
            .filter(|p| matches!(p.role, ParamRole::Free { .. }))
            .map(|p| (p.name.clone(), p.default))
            .collect()
    }
}

/// What dimension an expression slot of the model must have.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ValueKind {
    Length,
    Angle,
    /// A count or a dimensionless number (a direction component).
    Scalar,
}

impl ValueKind {
    /// Whether a value of dimension `dim` may fill the slot.
    pub fn accepts(self, dim: Dimension) -> bool {
        match self {
            ValueKind::Length => dim == Dimension::Length,
            ValueKind::Angle => dim == Dimension::Angle,
            ValueKind::Scalar => dim.is_scalar_like(),
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            ValueKind::Length => "Length",
            ValueKind::Angle => "Angle",
            ValueKind::Scalar => "dimensionless number",
        }
    }
}

/// A walk over every expression of a feature, with the site's path and slot — the ONE
/// enumeration evaluation, validation and the writers share.
pub(crate) struct Walk<'f> {
    path: Vec<String>,
    f: &'f mut dyn FnMut(&str, ExprId, ValueKind),
}

impl<'f> Walk<'f> {
    pub(crate) fn new(f: &'f mut dyn FnMut(&str, ExprId, ValueKind)) -> Self {
        Walk {
            path: Vec::new(),
            f,
        }
    }

    fn at(&mut self, name: &str, id: ExprId, slot: ValueKind) {
        self.path.push(name.to_string());
        let p = self.path.join(".");
        self.path.pop();
        (self.f)(&p, id, slot);
    }

    fn scope(&mut self, name: String, body: impl FnOnce(&mut Self)) {
        self.path.push(name);
        body(self);
        self.path.pop();
    }

    fn p2(&mut self, name: &str, p: P2) {
        self.scope(name.to_string(), |w| {
            w.at("u", p.u, ValueKind::Length);
            w.at("v", p.v, ValueKind::Length);
        });
    }

    fn v3(&mut self, name: &str, v: V3, slot: ValueKind) {
        self.scope(name.to_string(), |w| {
            for (c, id) in ["x", "y", "z"].iter().zip(v) {
                w.at(c, id, slot);
            }
        });
    }

    fn plane(&mut self, plane: &SketchPlane) {
        match plane {
            SketchPlane::Base(_) | SketchPlane::PathStart { .. } => {}
            SketchPlane::Offset { distance, .. } => {
                self.at("plane.offset", *distance, ValueKind::Length)
            }
            SketchPlane::Angled { angle, .. } => self.at("plane.angle", *angle, ValueKind::Angle),
        }
    }

    fn segments(&mut self, segs: &[Segment]) {
        for (i, s) in segs.iter().enumerate() {
            self.scope(format!("segments[{i}]"), |w| match s {
                Segment::Line { to } => w.p2("to", *to),
                Segment::Arc { mid, to, radius } => {
                    w.p2("mid", *mid);
                    w.p2("to", *to);
                    if let Some(r) = radius {
                        w.at("radius", *r, ValueKind::Length);
                    }
                }
            });
        }
    }

    fn curve(&mut self, c: &Curve) {
        match c {
            Curve::Circle { center, diameter } => {
                self.p2("center", *center);
                self.at("diameter", *diameter, ValueKind::Length);
            }
            Curve::Ellipse {
                center,
                width,
                height,
            } => {
                self.p2("center", *center);
                self.at("width", *width, ValueKind::Length);
                self.at("height", *height, ValueKind::Length);
            }
            Curve::Rect {
                corner,
                width,
                height,
            } => {
                self.p2("corner", *corner);
                self.at("width", *width, ValueKind::Length);
                self.at("height", *height, ValueKind::Length);
            }
            Curve::Polygon { vertices } => {
                for (i, v) in vertices.iter().enumerate() {
                    self.p2(&format!("vertices[{i}]"), *v);
                }
            }
            Curve::Outline { start, segments } | Curve::Chain { start, segments } => {
                self.p2("start", *start);
                self.segments(segments);
            }
            Curve::Spline { points } => {
                for (i, p) in points.iter().enumerate() {
                    self.v3(&format!("points[{i}]"), *p, ValueKind::Length);
                }
            }
            Curve::Helix {
                radius,
                pitch,
                turns,
            } => {
                self.at("radius", *radius, ValueKind::Length);
                self.at("pitch", *pitch, ValueKind::Length);
                self.at("turns", *turns, ValueKind::Scalar);
            }
        }
    }

    fn edges(&mut self, e: &EdgeSelection) {
        if let EdgeSelection::Keys(keys) = e {
            for (i, k) in keys.iter().enumerate() {
                self.scope(format!("edges[{i}]"), |w| {
                    w.v3("point", k.point, ValueKind::Length);
                    w.v3("direction", k.direction, ValueKind::Scalar);
                });
            }
        }
    }

    pub(crate) fn feature(&mut self, kind: &FeatureKind) {
        match kind {
            FeatureKind::Sketch(s) => {
                self.plane(&s.plane);
                for (i, c) in s.curves.iter().enumerate() {
                    self.scope(format!("curves[{i}]"), |w| w.curve(c));
                }
            }
            FeatureKind::Extrude { distance, .. } => {
                self.at("distance", *distance, ValueKind::Length)
            }
            FeatureKind::Revolve { angle, .. } => self.at("angle", *angle, ValueKind::Angle),
            FeatureKind::Sweep { .. } | FeatureKind::Loft { .. } | FeatureKind::Stitch { .. } => {}
            FeatureKind::Primitive { shape, .. } => match shape {
                Primitive::Box { x, y, z } => {
                    self.at("x", *x, ValueKind::Length);
                    self.at("y", *y, ValueKind::Length);
                    self.at("z", *z, ValueKind::Length);
                }
                Primitive::Cylinder { diameter, height } => {
                    self.at("diameter", *diameter, ValueKind::Length);
                    self.at("height", *height, ValueKind::Length);
                }
                Primitive::Cone {
                    base_diameter,
                    top_diameter,
                    height,
                } => {
                    self.at("base_diameter", *base_diameter, ValueKind::Length);
                    self.at("top_diameter", *top_diameter, ValueKind::Length);
                    self.at("height", *height, ValueKind::Length);
                }
                Primitive::Sphere { diameter } => self.at("diameter", *diameter, ValueKind::Length),
            },
            FeatureKind::Fillet { edges, radius, .. } => {
                self.edges(edges);
                self.at("radius", *radius, ValueKind::Length);
            }
            FeatureKind::Chamfer {
                edges, distance, ..
            } => {
                self.edges(edges);
                self.at("distance", *distance, ValueKind::Length);
            }
            FeatureKind::Thicken { thickness, .. } => {
                self.at("thickness", *thickness, ValueKind::Length)
            }
            FeatureKind::Shell {
                open, thickness, ..
            } => {
                for (i, k) in open.iter().enumerate() {
                    self.scope(format!("open[{i}]"), |w| {
                        w.v3("point", k.point, ValueKind::Length);
                        w.v3("normal", k.normal, ValueKind::Scalar);
                    });
                }
                self.at("thickness", *thickness, ValueKind::Length);
            }
            FeatureKind::Combine { .. } => {}
            FeatureKind::Move { motion, .. } => match motion {
                Motion::Translate { offset } => self.v3("offset", *offset, ValueKind::Length),
                Motion::Rotate { axis, angle } => {
                    self.v3("axis", *axis, ValueKind::Scalar);
                    self.at("angle", *angle, ValueKind::Angle);
                }
            },
            FeatureKind::Mirror { normal, .. } => self.v3("normal", *normal, ValueKind::Scalar),
            FeatureKind::Pattern { layout, .. } => match layout {
                PatternLayout::Linear { count, spacing, .. } => {
                    self.at("count", *count, ValueKind::Scalar);
                    self.at("spacing", *spacing, ValueKind::Length);
                }
                PatternLayout::Circular { count, angle, .. } => {
                    self.at("count", *count, ValueKind::Scalar);
                    self.at("angle", *angle, ValueKind::Angle);
                }
            },
            // A thread's numbers are fixed at export (no expression).
            FeatureKind::Thread(_) => {}
            FeatureKind::Hole(h) => {
                self.plane(&h.plane);
                self.p2("at", h.at);
                self.at("diameter", h.diameter, ValueKind::Length);
                if let HoleExtent::Blind(d) = h.extent {
                    self.at("depth", d, ValueKind::Length);
                }
                match h.kind {
                    HoleKind::Simple => {}
                    HoleKind::Counterbore { diameter, depth } => {
                        self.at("counterbore.diameter", diameter, ValueKind::Length);
                        self.at("counterbore.depth", depth, ValueKind::Length);
                    }
                    HoleKind::Countersink { diameter, angle } => {
                        self.at("countersink.diameter", diameter, ValueKind::Length);
                        self.at("countersink.angle", angle, ValueKind::Angle);
                    }
                }
                if let Some(t) = h.tip_angle {
                    self.at("tip_angle", t, ValueKind::Angle);
                }
            }
            FeatureKind::SurfacePatch { net, trims, .. } => {
                for (v, row) in net.iter().enumerate() {
                    for (u, point) in row.iter().enumerate() {
                        self.v3(&format!("pole[{v}][{u}]"), *point, ValueKind::Length);
                    }
                }
                for (i, bounds) in trims.iter().enumerate() {
                    for (j, bound) in bounds.iter().enumerate() {
                        self.at(&format!("trim[{i}][{j}]"), *bound, ValueKind::Scalar);
                    }
                }
            }
            FeatureKind::Frozen(_) => {}
        }
    }

    pub(crate) fn placement(&mut self, p: &Placement) {
        match p.rotation {
            Rotation::Identity => {}
            Rotation::AxisAngle { axis, angle } => {
                self.v3("rotation.axis", axis, ValueKind::Scalar);
                self.at("rotation.angle", angle, ValueKind::Angle);
            }
            Rotation::Basis { x, y, z } => {
                self.v3("rotation.x", x, ValueKind::Scalar);
                self.v3("rotation.y", y, ValueKind::Scalar);
                self.v3("rotation.z", z, ValueKind::Scalar);
            }
        }
        self.v3("translation", p.translation, ValueKind::Length);
    }

    pub(crate) fn mate(&mut self, name: &str, m: &MateFrame) {
        self.scope(name.to_string(), |w| {
            w.v3("origin", m.origin, ValueKind::Length);
            w.v3("z", m.z, ValueKind::Scalar);
            w.v3("x", m.x, ValueKind::Scalar);
        });
    }
}

/// Every expression of `kind`, with its site path and slot, in a fixed order.
pub fn feature_exprs(kind: &FeatureKind) -> Vec<(String, ExprId, ValueKind)> {
    let mut out = Vec::new();
    let mut f = |p: &str, id: ExprId, s: ValueKind| out.push((p.to_string(), id, s));
    Walk::new(&mut f).feature(kind);
    out
}

/// Every expression of a placement (`rotation.*`, `translation.*`).
pub fn placement_exprs(p: &Placement) -> Vec<(String, ExprId, ValueKind)> {
    let mut out = Vec::new();
    let mut f = |path: &str, id: ExprId, s: ValueKind| out.push((path.to_string(), id, s));
    Walk::new(&mut f).placement(p);
    out
}

/// Every expression of a joint: its two frames, its motion and its limits.
pub fn joint_exprs(j: &Joint) -> Vec<(String, ExprId, ValueKind)> {
    let mut out = Vec::new();
    let mut f = |path: &str, id: ExprId, s: ValueKind| out.push((path.to_string(), id, s));
    let mut w = Walk::new(&mut f);
    w.mate("frame_base", &j.frame_base);
    w.mate("frame_placed", &j.frame_placed);
    w.at("angle", j.angle, ValueKind::Angle);
    w.at("offset", j.offset, ValueKind::Length);
    if let Some(l) = j.limits {
        let kind = j.kind.limited().unwrap_or(ValueKind::Scalar);
        w.at("limits.lo", l.lo, kind);
        w.at("limits.hi", l.hi, kind);
    }
    out
}

/// Every expression of a connector's two mate frames.
pub fn connector_exprs(c: &Connector) -> Vec<(String, ExprId, ValueKind)> {
    let mut out = Vec::new();
    let mut f = |path: &str, id: ExprId, s: ValueKind| out.push((path.to_string(), id, s));
    let mut w = Walk::new(&mut f);
    w.mate("frame_a", &c.frame_a);
    w.mate("frame_b", &c.frame_b);
    out
}

/// Depth-first over every occurrence of the model (root first), with its path and the
/// `/`-joined member name. Bounded by `max` entries (a cyclic model is rejected by
/// [`ParamModel::validate`]; the bound keeps an unvalidated one total).
pub fn walk_occurrences(model: &ParamModel, max: usize) -> Vec<(OccPath, String, &Occurrence)> {
    walk_occurrences_from(model, &model.occurrences, max)
}

/// [`walk_occurrences`] starting from the occurrence list `top` (a component's children,
/// when that component is built alone).
pub fn walk_occurrences_from<'m>(
    model: &'m ParamModel,
    top: &'m [Occurrence],
    max: usize,
) -> Vec<(OccPath, String, &'m Occurrence)> {
    let mut out = Vec::new();
    let mut stack: Vec<(Vec<usize>, String, &Occurrence)> = top
        .iter()
        .enumerate()
        .rev()
        .map(|(i, o)| (vec![i], o.name.clone(), o))
        .collect();
    while let Some((path, name, occ)) = stack.pop() {
        if out.len() >= max {
            break;
        }
        if let Some(c) = model.components.get(occ.component.0) {
            for (i, child) in c.occurrences.iter().enumerate().rev() {
                let mut p = path.clone();
                p.push(i);
                stack.push((p, format!("{name}/{}", child.name), child));
            }
        }
        out.push((OccPath(path), name, occ));
    }
    out
}

#[cfg(test)]
mod tests;
