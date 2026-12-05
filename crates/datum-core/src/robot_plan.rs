//! The SYMBOLIC robot-assembly plan builder.
//!
//! Given a compiled [`Design`], its synthesized [`AssemblyGraph`], and the
//! connector-derived [`SolveResult`], this module produces a [`Manifest`]: a
//! deterministic, serializable description of HOW A ROBOT ASSEMBLES THE DESIGN —
//! one [`PartPlan`] per sub-part, in solved order, carrying a start pose, a seat
//! pose, a measured grasp, and a start→seat motion path. It is PURE symbolic
//! planning: NO rendering, NO I/O (that is the CLI's job); the one geometry
//! measurement it needs — the own-frame grasp bounding box — is supplied by the
//! caller (the OCCT-backed CLI) or, in [`build_manifest`], measured via the
//! [`GeometryBackend`] the rest of the compiler already uses.
//!
//! ## The start pose (a `+Z` standoff above the seat)
//!
//! `start_pose` is the seat lifted `+Z` by [`START_STANDOFF_MM`] with identity
//! rotation — where the part is held just above its seat, ready to insert straight
//! down. The pose and the grasp compose the robot task:
//!
//! ```text
//!   start_pose ∘ grip   → the WORLD grab   (where the gripper closes, in world space)
//!   start_pose → seat   → the ASSEMBLY path (standoff down to the solved seat)
//! ```
//!
//! The [`Grip`] is expressed in the part's OWN frame, so `start_pose ∘ grip` maps it
//! into world space; the motion [`path`](PartPlan::path) carries the part from its
//! `start_pose` down onto its solved `seat`.
//!
//! ## Grasp (rule a)
//!
//! The grasp is MEASURED on the part's OWN-FRAME axis-aligned bounding box (NOT the
//! assembled placement): the jaws close across the SMALLEST AABB extent that is at
//! most [`DEFAULT_JAW_MAX_MM`], the approach is a perpendicular axis preferring `+Z`
//! (top-down). A part whose smallest extent exceeds the jaw span is UNGRASPABLE — a
//! LOUD localized error (`E0600`), never a silently-fabricated bad grip.
//!
//! ## Determinism & finiteness
//!
//! Iteration is `Vec`/`VecDeque` only (never a `HashMap`); parts appear in the
//! deterministic solved member order (ground first). EVERY float in the manifest is
//! `is_finite()`-checked BEFORE serialization (`E0601`) — this is a real gate, NOT a
//! reliance on `ir::format_value` (a formatter, which prints `NaN`).

use std::collections::VecDeque;

use serde::Serialize;

use crate::assembly::{AssemblyGraph, SolveResult, Transform};
use crate::diag::Diagnostic;
use crate::geom::{lower_shape_to, BBox, GeometryBackend};
use crate::ir::{ConnectorKind, Design};
use crate::span::Span;

/// The default maximum jaw opening (mm). A part whose smallest AABB extent exceeds
/// this cannot be grasped across any axis and is [`ungraspable`](fn@build_manifest).
pub const DEFAULT_JAW_MAX_MM: f64 = 80.0;

/// How far (mm) above its solved seat a part starts — the `+Z` standoff of the
/// [`PartPlan::start_pose`]. The single [`MotionStep::Insert`] then travels this same
/// distance back down (`−Z`) to land the part exactly on the seat. Public so the
/// assembly-motion INFERENCE (`robot-plan --infer`) can build a canonical `+Z` insert
/// step that MATCHES the declared path's standoff (same `plan.json` shape).
pub const START_STANDOFF_MM: f64 = 25.0;

/// Grab depth below the part's top face for a top-down pick — the grip sits this far
/// under the highest point (clamped to half-height for short parts), so the jaws grab
/// the uppermost accessible feature (a grab head) rather than a buried centre.
const GRIP_TOP_DEPTH_MM: f64 = 6.0;

/// A rigid pose: a translation (mm) plus a row-major 3×3 rotation matrix. The
/// serialized carrier for a part's `start_pose` and its solved `seat`.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Pose {
    /// Translation (mm).
    pub translation: [f64; 3],
    /// Row-major 3×3 rotation matrix.
    pub rotation: [[f64; 3]; 3],
}

/// A gripper grasp, expressed in the part's OWN frame (rule a). `position` is the
/// AABB center, `approach` is a unit axis the gripper comes in along (perpendicular
/// to the jaw-closing axis, preferring `+Z`), and `jaw_width_mm` is the extent the
/// jaws close across (the smallest AABB extent).
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Grip {
    /// The grasp point (AABB center), in the part's own frame (mm).
    pub position: [f64; 3],
    /// A unit approach axis, perpendicular to the jaw-closing axis (prefers `+Z`).
    pub approach: [f64; 3],
    /// The unit axis the jaws CLOSE along (the smallest-extent AABB axis, in the part's
    /// own frame). Perpendicular to [`approach`](Grip::approach); the drawing overlay
    /// draws the jaw-close span along it, and a robot orients its jaws to it.
    pub close_axis: [f64; 3],
    /// The jaw opening (mm) — the smallest AABB extent the jaws close across.
    pub jaw_width_mm: f64,
}

/// One step of a part's start→seat motion path. Serialized as an internally-tagged
/// enum (`{"type": "Insert", ...}`).
#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(tag = "type")]
pub enum MotionStep {
    /// Seat the part: translate `distance_mm` along `axis` (`-Z`) from the
    /// [`start_pose`](PartPlan::start_pose) standoff so the part lands exactly on the
    /// seat.
    Insert {
        /// The unit insertion direction (`-Z`).
        axis: [f64; 3],
        /// The seating travel (mm) — equal to the start-pose `+Z` standoff.
        distance_mm: f64,
    },
    /// Lock a bayonet: twist `angle_deg` about `axis` through `center`.
    Twist {
        /// The unit twist axis (`+Z`).
        axis: [f64; 3],
        /// A point on the twist axis, at the seat depth.
        center: [f64; 3],
        /// The locking angle (degrees) — the bayonet `lock_angle`.
        angle_deg: f64,
    },
}

/// One entry in the whole-assembly BUILD SEQUENCE (`datum robot-plan` step images). Each
/// [`MotionStep`] of each mated (non-ground) part, in solved order, becomes one step: the
/// robot applies `motion` to `part`, and the CLI renders the WHOLE assembly at the resulting
/// configuration to [`image`](AssemblyStep::image). A reader replays the build by viewing
/// `start_image` then each step image in `index` order. Carries no floats — nothing to gate.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct AssemblyStep {
    /// The 1-based step number in the build sequence (the final step is the locked assembly).
    pub index: usize,
    /// The name of the part this step moves (a [`PartPlan::name`], e.g. `part-1`).
    pub part: String,
    /// The motion kind applied this step: `"insert"` (seat along −Z) or `"twist"` (bayonet lock).
    pub motion: String,
    /// A short human-readable description of what this step does.
    pub description: String,
    /// The image filename the CLI renders for the assembly AFTER this step (e.g.
    /// `step-01-part-1-insert.png`).
    pub image: String,
}

/// The plan for ONE sub-part: its stable name, the image the CLI renders for it, its
/// `start_pose` (a `+Z` standoff above the seat), its solved `seat`, the measured
/// `grip`(s), and the start→seat motion `path`.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct PartPlan {
    /// A stable part name (e.g. `part-0`), deterministic in solved member order.
    pub name: String,
    /// The image filename the CLI renders for this part (e.g. `part-0.png`).
    pub image: String,
    /// The "how to grab" image filename (e.g. `grab-part-0.png`): the own-frame shaded part
    /// with a two-jaw parallel gripper drawn straddling the measured grasp, in a distinct
    /// color. The CLI renders this alongside [`image`](PartPlan::image).
    pub grab_image: String,
    /// The start pose: the seat translated `+Z` by [`START_STANDOFF_MM`], identity
    /// rotation — where the part is held just above its seat before the insert.
    pub start_pose: Pose,
    /// The solved seat pose (the part's connector-derived placement).
    pub seat: Pose,
    /// The measured grasp(s), in the part's own frame.
    pub grip: Vec<Grip>,
    /// The start→seat motion path (Insert, and — for a bayonet — Twist).
    pub path: Vec<MotionStep>,
}

/// The whole assembly plan: the unit conventions, the deterministic part order, and
/// one [`PartPlan`] per sub-part. All-`f64` fields are finiteness-checked before this
/// value is ever serialized.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Manifest {
    /// The length unit of every coordinate (`mm`).
    pub units_length: String,
    /// The angle unit of every twist (`deg`).
    pub units_angle: String,
    /// The part names in deterministic solved order.
    pub order: Vec<String>,
    /// One plan per sub-part, in the same order as [`Manifest::order`].
    pub parts: Vec<PartPlan>,
    /// The image filename of the assembly at its START configuration (ground seated, every
    /// mated part held at its `start_pose` standoff). The CLI renders this to `start.png`.
    pub start_image: String,
    /// The whole-assembly BUILD SEQUENCE: one [`AssemblyStep`] per motion of each mated part,
    /// in solved order (the last step is the fully-locked assembly). Deterministic (`Vec`).
    pub steps: Vec<AssemblyStep>,
}

/// Build the robot-assembly [`Manifest`], measuring each part's OWN-FRAME grasp
/// TIGHT bounding box with `backend` via [`GeometryBackend::measure_bbox_tight`] (the
/// grip point and jaw width are reported measurements of the part; the conservative
/// box can sit millimetres above a curved top and put the jaws in the air).
///
/// Each member's own-frame geometry is lowered ([`lower_shape_to`]) at its CAD frame
/// (NOT its assembled placement) and its AABB measured; the grasp is derived from
/// that box. A member whose geometry cannot be built or measured yields a localized
/// `E0602` (never a silent bad grasp). See [`build_manifest_with`] for the pure core.
pub fn build_manifest(
    design: &Design,
    graph: &AssemblyGraph,
    solve: &SolveResult,
    backend: &mut impl GeometryBackend,
) -> Result<Manifest, Diagnostic> {
    build_manifest_with(design, graph, solve, DEFAULT_JAW_MAX_MM, |member| {
        let part = graph.parts[member];
        let span = shape_span(design, member, graph);
        // Own frame: lower THIS member's shape subtree (not the placed union), so the
        // grasp is measured on the part as fed, not as assembled.
        let (handle, _placements) = lower_shape_to(design, backend, part.shape).map_err(|ds| {
            ds.into_iter().next().unwrap_or_else(|| {
                Diagnostic::error("grasp geometry could not be lowered for this part", span)
                    .with_code("E0602")
            })
        })?;
        backend.measure_bbox_tight(handle).map_err(|e| {
            let mut d = e.into_diagnostic(span);
            if d.code.is_none() {
                d = d.with_code("E0602");
            }
            d
        })
    })
}

/// The pure core of [`build_manifest`]: build the [`Manifest`] with a caller-supplied
/// own-frame grasp-box measurement `own_frame_bbox(member) -> BBox`.
///
/// This is kernel-agnostic and total: it drives the grasp derivation, pose assembly,
/// and motion planning, then runs the finiteness gate over the whole manifest before
/// returning it. Every failure (a disconnected part, an ungraspable part, a
/// non-finite coordinate) is a localized [`Diagnostic`], never a panic.
pub fn build_manifest_with<F>(
    design: &Design,
    graph: &AssemblyGraph,
    solve: &SolveResult,
    jaw_max_mm: f64,
    own_frame_bbox: F,
) -> Result<Manifest, Diagnostic>
where
    F: FnMut(usize) -> Result<BBox, Diagnostic>,
{
    // The DEFAULT motion supplier is the connector-derived path (`motion_path`): the declared
    // assembly path is unchanged. `build_manifest_with_paths` is the seam the INFERENCE (M4)
    // uses to inject a geometry-derived path instead.
    build_manifest_with_paths(
        design,
        graph,
        solve,
        jaw_max_mm,
        own_frame_bbox,
        |_member, parent, seat| motion_path(design, graph, parent, seat),
    )
}

/// The pure core of [`build_manifest_with`] with BOTH injections: the own-frame grasp box
/// (`own_frame_bbox`) AND the start→seat motion path (`path_for`).
///
/// `path_for(member, parent_edge, seat)` supplies member `member`'s [`MotionStep`] list. The
/// DECLARED assembly path passes the connector-derived [`motion_path`] (via
/// [`build_manifest_with`]); the assembly-motion INFERENCE (`robot-plan --infer`) passes a
/// closure that returns the GEOMETRY-derived path (a single `[Insert]` for a slip pair, an
/// `[Insert, Twist(θ)]` for a bayonet), ignoring the (absent) connector `parent_edge`. Both
/// feed the SAME finiteness gate, build-sequence expansion, and serialization — so `plan.json`
/// and the step images come out identically shaped whether the motion was declared or inferred.
///
/// Deterministic and total; every failure is a localized [`Diagnostic`], never a panic.
/// The start-pose ROTATION: a part is inserted at its PRE-TWIST (unlocked) orientation and the
/// path's `Twist` step(s) then rotate it onto the seat — so a bayonet is not driven straight into
/// its locked pocket, and the round trip `start_pose --Insert--> --Twist(θ)--> seat` holds. Returns
/// `Rot(−Σθ) ∘ seat.rot` about the twist axis (`+Z` in the world/canonical manifest frame). No
/// `Twist` ⇒ the identity (a pure slip/insert is unchanged from the prior behaviour). For the
/// DECLARED bayonet, whose `seat.rot` IS the lock twist, `Rot(−θ) ∘ Rot(θ) = I` — unchanged; for an
/// IMPORTED part, whose seat is the mounted (identity) geometry, it is the `Rot(−θ)` pre-rotation.
fn start_rotation(path: &[MotionStep], seat: &Transform) -> [[f64; 3]; 3] {
    let total: f64 = path
        .iter()
        .map(|s| match s {
            MotionStep::Twist { angle_deg, .. } => angle_deg.to_radians(),
            MotionStep::Insert { .. } => 0.0,
        })
        .sum();
    if total == 0.0 {
        return Transform::IDENTITY.rot;
    }
    // Rot(−total) about +Z, then compose with the seat rotation.
    let (s, c) = (-total).sin_cos();
    let neg = Transform {
        rot: [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]],
        trans: [0.0, 0.0, 0.0],
    };
    neg.compose(seat).rot
}

pub fn build_manifest_with_paths<F, P>(
    design: &Design,
    graph: &AssemblyGraph,
    solve: &SolveResult,
    jaw_max_mm: f64,
    mut own_frame_bbox: F,
    mut path_for: P,
) -> Result<Manifest, Diagnostic>
where
    F: FnMut(usize) -> Result<BBox, Diagnostic>,
    P: FnMut(usize, Option<usize>, &Transform) -> Vec<MotionStep>,
{
    let n = graph.parts.len();
    // The planned motions are straight −Z inserts (+ a bayonet twist). A LOCATED
    // (frame-mated) connector seats its part along its own mate axis, which this
    // planner does not model yet — refuse loudly rather than emit a wrong path.
    if let Some(c) = design
        .connectors
        .iter()
        .find(|c| crate::assembly::connector_is_located(design, c))
    {
        return Err(Diagnostic::error(
            "robot-plan does not yet plan LOCATED (frame-mated) connectors: their parts seat \
             along their own mate axis, not the planner's straight −Z insert; use \
             `datum assembly` for the order and the assembled STEP",
            c.span,
        )
        .with_code("E0367"));
    }
    // The BFS parent edge of each member (mirrors `assembly::solve`), so a part's
    // connector to its already-placed parent classifies its motion (bayonet ⇒ twist).
    let parents = parent_edges(graph);

    let mut parts: Vec<PartPlan> = Vec::with_capacity(n);
    for (i, &parent) in parents.iter().enumerate() {
        let part = graph.parts[i];
        let span = shape_span(design, i, graph);

        // (c) seat = the solved transform for this part.
        let seat_tf = solve.placement(i).ok_or_else(|| {
            Diagnostic::error(
                format!(
                    "part #{} has no solved placement (disconnected from the assembly); \
                     cannot plan its motion",
                    part.index
                ),
                span,
            )
            .with_code("E0603")
        })?;
        let seat = Pose {
            translation: seat_tf.trans,
            rotation: seat_tf.rot,
        };

        // (d) motion path start → seat — from the injected supplier (connector-derived for
        // the declared path, geometry-inferred for `--infer`). Computed BEFORE the start pose
        // so the standoff and the Insert travel are one proven value (they are a round trip).
        let path = path_for(i, parent, &seat_tf);

        // (b) start pose: the seat lifted `+Z` (the reverse insertion axis) by the part's
        // PROVEN standoff — the travel of its Insert step, so the start pose is exactly the
        // retracted pose the motion was cleared over. The declared path's Insert is
        // `START_STANDOFF_MM`, so its start pose is unchanged; the INFERRED path's Insert is
        // the geometry-measured full-clear distance, so a deep assembly starts fully retracted
        // (not buried 25 mm inside the static). Identity rotation (held square above the seat).
        let standoff = start_standoff(&path);
        let start_pose = Pose {
            translation: [
                seat_tf.trans[0],
                seat_tf.trans[1],
                seat_tf.trans[2] + standoff,
            ],
            // The part is INSERTED at its PRE-TWIST (unlocked) orientation and the path's Twist then
            // rotates it onto the seat, so a bayonet is not driven straight into its locked pocket.
            // `Rot(−Σθ) ∘ seat.rot`: the identity for a slip/insert and for the DECLARED bayonet
            // (seat.rot IS the lock twist ⇒ Rot(−θ)∘Rot(θ)=I — unchanged), and `Rot(−θ)` for an
            // IMPORTED part whose seat is the mounted (identity) geometry.
            rotation: start_rotation(&path, &seat_tf),
        };

        // (a) grasp measured on the OWN-FRAME box.
        let bbox = own_frame_bbox(i)?;
        let grip = compute_grip(&bbox, jaw_max_mm, part.index, span)?;

        let name = format!("part-{}", part.index);
        let image = format!("{name}.png");
        let grab_image = format!("grab-{name}.png");
        let plan = PartPlan {
            name,
            image,
            grab_image,
            start_pose,
            seat,
            grip: vec![grip],
            path,
        };
        // (e) FINITE GATE per part, localized to the part's span — before any
        // serialization. NOT `format_value` (which prints "NaN").
        finite_gate(&plan, span)?;
        parts.push(plan);
    }

    let order = parts.iter().map(|p| p.name.clone()).collect();
    let steps = build_steps(&parts);
    Ok(Manifest {
        units_length: "mm".to_string(),
        units_angle: "deg".to_string(),
        order,
        parts,
        start_image: "start.png".to_string(),
        steps,
    })
}

/// The whole-assembly BUILD SEQUENCE (rule C): walk the solved parts in order, and for EVERY
/// mated (non-ground) part expand each of its [`MotionStep`]s into an [`AssemblyStep`]. The
/// ground part (`parts[0]`, member 0) just sits at its seat — it contributes no step. Steps are
/// numbered 1-based in the order they are applied; the last is the fully-locked assembly.
/// Deterministic (`Vec` iteration, solved order), never a `HashMap`.
fn build_steps(parts: &[PartPlan]) -> Vec<AssemblyStep> {
    let mut steps: Vec<AssemblyStep> = Vec::new();
    // The ground (first) part is seated from the start and does not animate; every LATER part
    // is mated in via its motion path.
    for plan in parts.iter().skip(1) {
        for step in &plan.path {
            let (motion, description) = match step {
                MotionStep::Insert { distance_mm, .. } => (
                    "insert",
                    format!(
                        "seat `{}` along −Z by {distance_mm} mm onto its bore",
                        plan.name
                    ),
                ),
                MotionStep::Twist { angle_deg, .. } => (
                    "twist",
                    format!(
                        "twist `{}` {angle_deg}° about +Z to lock the bayonet",
                        plan.name
                    ),
                ),
            };
            let index = steps.len() + 1;
            let image = format!("step-{index:02}-{}-{motion}.png", plan.name);
            steps.push(AssemblyStep {
                index,
                part: plan.name.clone(),
                motion: motion.to_string(),
                description,
                image,
            });
        }
    }
    steps
}

/// The source span of member `i`'s shape (for localized errors); a fallback span if
/// the id is somehow dangling.
fn shape_span(design: &Design, i: usize, graph: &AssemblyGraph) -> Span {
    graph
        .parts
        .get(i)
        .and_then(|p| design.shapes.get(p.shape.0))
        .map(|s| s.span)
        .unwrap_or_else(|| Span::new(0, 0))
}

/// Derive the grasp (rule a) from an OWN-FRAME bounding box.
///
/// The jaws close across the SMALLEST AABB extent; if that smallest extent exceeds
/// `jaw_max_mm` the part is UNGRASPABLE (`E0600`). The `>` test (not `!(<=)`) leaves a
/// non-finite extent to the finiteness gate rather than mis-reporting it as
/// ungraspable.
fn compute_grip(
    bbox: &BBox,
    jaw_max_mm: f64,
    index: usize,
    span: Span,
) -> Result<Grip, Diagnostic> {
    let extents = [
        bbox.max[0] - bbox.min[0],
        bbox.max[1] - bbox.min[1],
        bbox.max[2] - bbox.min[2],
    ];
    // Smallest extent, first axis wins a tie (deterministic). `<` is false for a NaN,
    // so a NaN extent never becomes the min via this path — it falls to the gate.
    let mut axis = 0usize;
    for k in 1..3 {
        if extents[k] < extents[axis] {
            axis = k;
        }
    }
    let jaw = extents[axis];
    if jaw > jaw_max_mm {
        return Err(Diagnostic::error(
            format!(
                "part #{index} is UNGRASPABLE: its smallest bounding-box extent is {jaw} mm, \
                 wider than the {jaw_max_mm} mm jaw span — no axis can be grasped"
            ),
            span,
        )
        .with_code("E0600"));
    }

    // Grip near the TOP of the part, not its vertical centre. A top-down robot pick
    // grabs the uppermost accessible feature (e.g. a plug's grab head); the part's
    // centre is frequently buried in a fixture/socket the jaws cannot reach. Bias the
    // grip Z up by a shallow grab depth, clamped to half-height so a short/flat part
    // still grips at its centre (X/Y stay at the footprint centre).
    let grip_z = bbox.max[2] - GRIP_TOP_DEPTH_MM.min((bbox.max[2] - bbox.min[2]) * 0.5);
    let position = [
        (bbox.min[0] + bbox.max[0]) * 0.5,
        (bbox.min[1] + bbox.max[1]) * 0.5,
        grip_z,
    ];
    Ok(Grip {
        position,
        approach: perpendicular_prefer_z(axis),
        close_axis: axis_unit(axis),
        jaw_width_mm: jaw,
    })
}

/// The `+`-unit vector along canonical axis `axis` (`0`=X, `1`=Y, `2`=Z) — the jaw-close
/// direction the smallest-extent axis names. Total (any other index falls back to `+X`,
/// unreachable given the three-axis caller).
fn axis_unit(axis: usize) -> [f64; 3] {
    let mut a = [0.0; 3];
    if axis < 3 {
        a[axis] = 1.0;
    } else {
        a[0] = 1.0;
    }
    a
}

/// A unit approach axis perpendicular to the jaw-closing axis `axis`, preferring
/// `+Z` (top-down), then `+Y`, then `+X` — the first that is not `axis` itself.
fn perpendicular_prefer_z(axis: usize) -> [f64; 3] {
    // Candidate order Z, Y, X; the first different from the closing axis is
    // perpendicular to it (the axes are orthonormal).
    for &cand in &[2usize, 1, 0] {
        if cand != axis {
            let mut a = [0.0; 3];
            a[cand] = 1.0;
            return a;
        }
    }
    // Unreachable (three candidates, one excluded), but keep it total.
    [0.0, 0.0, 1.0]
}

/// The `+Z` standoff (mm) a part's start pose sits above its seat: the travel of the FIRST
/// [`MotionStep::Insert`] in its motion `path` — the retraction that Insert reverses — so the
/// start pose is exactly the retracted pose the motion was proved clear over. This keeps the
/// standoff and the Insert travel a single value (a round trip): the declared path leads with
/// an `Insert { distance_mm: START_STANDOFF_MM }`, so its standoff is unchanged; the inferred
/// path leads with the geometry-measured full-clear distance, so its start pose is the proven
/// collision-free pose. Falls back to [`START_STANDOFF_MM`] for a path with no Insert (a
/// defensive default; every real motion path leads with one).
fn start_standoff(path: &[MotionStep]) -> f64 {
    path.iter()
        .find_map(|s| match s {
            MotionStep::Insert { distance_mm, .. } => Some(*distance_mm),
            _ => None,
        })
        .unwrap_or(START_STANDOFF_MM)
}

/// The start→seat motion path (rule d): Insert (−Z from the start-pose standoff down to
/// the seat) → and, IF the part's connector to its already-placed parent is a bayonet, a
/// Twist locking through the `lock_angle`.
fn motion_path(
    design: &Design,
    graph: &AssemblyGraph,
    parent_edge: Option<usize>,
    seat: &Transform,
) -> Vec<MotionStep> {
    let z = [0.0, 0.0, 1.0];
    let seat_depth = seat.trans[2];
    // Insert seats the part from its `start_pose`: the part is held `START_STANDOFF_MM`
    // above the seat (+Z), so Insert travels that same distance back down (−Z) to land
    // exactly on the seat. This is the standoff round-trip, NOT the seat's absolute Z
    // (which is 0 whenever the connector seats parts at the shared origin datum — the
    // common case, since positions derive from connectors).
    let mut steps = vec![MotionStep::Insert {
        axis: [0.0, 0.0, -1.0],
        distance_mm: START_STANDOFF_MM,
    }];
    // A bayonet parent adds the locking twist about the insertion axis at the seat.
    if let Some(ConnectorKind::Bayonet { lock_angle }) = parent_edge
        .and_then(|ei| graph.edges.get(ei))
        .and_then(|e| design.connectors.get(e.connector))
        .map(|c| c.kind)
    {
        steps.push(MotionStep::Twist {
            axis: z,
            center: [0.0, 0.0, seat_depth],
            angle_deg: lock_angle.to_degrees(),
        });
    }
    steps
}

/// The BFS parent EDGE of each member, propagating from ground (member `0`) exactly
/// as [`crate::assembly::solve`] does — the first connector edge to reach a member is
/// its parent. `parent[0]` (ground) and any disconnected member are `None`.
/// Deterministic (`Vec`/`VecDeque`, connector source order), never a `HashMap`.
fn parent_edges(graph: &AssemblyGraph) -> Vec<Option<usize>> {
    let n = graph.parts.len();
    let mut parent = vec![None; n];
    if n == 0 {
        return parent;
    }
    let mut adj: Vec<Vec<(usize, usize)>> = vec![Vec::new(); n];
    for (ei, e) in graph.edges.iter().enumerate() {
        if e.a < n && e.b < n {
            adj[e.a].push((e.b, ei));
            adj[e.b].push((e.a, ei));
        }
    }
    let mut visited = vec![false; n];
    visited[0] = true;
    let mut queue = VecDeque::new();
    queue.push_back(0usize);
    let mut edge_used = vec![false; graph.edges.len()];
    while let Some(cur) = queue.pop_front() {
        for &(other, ei) in &adj[cur] {
            if edge_used[ei] {
                continue;
            }
            edge_used[ei] = true;
            if visited[other] {
                continue;
            }
            visited[other] = true;
            parent[other] = Some(ei);
            queue.push_back(other);
        }
    }
    parent
}

/// The FINITE GATE (rule e): reject any non-finite `f64` anywhere in a [`PartPlan`]
/// BEFORE serialization, with a localized `E0601`. This is an EXPLICIT `is_finite()`
/// walk — NOT `ir::format_value`, which is a formatter and would print `NaN`.
fn finite_gate(plan: &PartPlan, span: Span) -> Result<(), Diagnostic> {
    let mut ok = true;
    let mut check = |v: f64| ok &= v.is_finite();

    for pose in [&plan.start_pose, &plan.seat] {
        for &t in &pose.translation {
            check(t);
        }
        for row in &pose.rotation {
            for &r in row {
                check(r);
            }
        }
    }
    for g in &plan.grip {
        for &p in &g.position {
            check(p);
        }
        for &a in &g.approach {
            check(a);
        }
        for &a in &g.close_axis {
            check(a);
        }
        check(g.jaw_width_mm);
    }
    for step in &plan.path {
        match step {
            MotionStep::Insert { axis, distance_mm } => {
                for &a in axis {
                    check(a);
                }
                check(*distance_mm);
            }
            MotionStep::Twist {
                axis,
                center,
                angle_deg,
            } => {
                for &a in axis {
                    check(a);
                }
                for &c in center {
                    check(c);
                }
                check(*angle_deg);
            }
        }
    }

    if ok {
        Ok(())
    } else {
        Err(Diagnostic::error(
            format!(
                "robot plan for `{}` contains a non-finite value (NaN/∞); \
                 refusing to emit a corrupt manifest",
                plan.name
            ),
            span,
        )
        .with_code("E0601"))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pipeline::compile;

    fn insert() -> MotionStep {
        MotionStep::Insert {
            axis: [0.0, 0.0, -1.0],
            distance_mm: 50.0,
        }
    }
    fn twist(angle_deg: f64) -> MotionStep {
        MotionStep::Twist {
            axis: [0.0, 0.0, 1.0],
            center: [0.0, 0.0, 0.0],
            angle_deg,
        }
    }
    fn rot_z_mat(deg: f64) -> [[f64; 3]; 3] {
        let (s, c) = deg.to_radians().sin_cos();
        [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
    }
    fn assert_rot_eq(a: [[f64; 3]; 3], b: [[f64; 3]; 3]) {
        for i in 0..3 {
            for j in 0..3 {
                assert!(
                    (a[i][j] - b[i][j]).abs() < 1e-9,
                    "rot[{i}][{j}]: {} vs {}",
                    a[i][j],
                    b[i][j]
                );
            }
        }
    }

    #[test]
    fn start_rotation_pre_rotates_by_negative_twist_for_an_imported_seat() {
        // An IMPORTED part's seat is the mounted (identity) geometry; a +80° lock twist ⇒ the part
        // must START pre-rotated by −80° (slot-aligned), so the insert is not driven into the
        // locked pocket. Regression for a user's self-modeled bayonet whose plan inserted-then-
        // twisted the lug straight into the roof.
        let path = vec![insert(), twist(80.0)];
        let start = start_rotation(&path, &Transform::IDENTITY);
        assert_rot_eq(start, rot_z_mat(-80.0));
        // The round trip holds: applying the +80° twist to the start lands on the seat (identity).
        let seat = Transform {
            rot: rot_z_mat(80.0),
            trans: [0.0; 3],
        }
        .compose(&Transform {
            rot: start,
            trans: [0.0; 3],
        });
        assert_rot_eq(seat.rot, Transform::IDENTITY.rot);
    }

    #[test]
    fn start_rotation_is_identity_for_the_declared_bayonet_no_regression() {
        // The DECLARED bayonet's seat rotation IS the lock twist Rz(θ); Rot(−θ)∘Rz(θ)=I, so the
        // start pose stays identity — the shipped declared plan is byte-identical.
        let seat = Transform {
            rot: rot_z_mat(30.0),
            trans: [0.0; 3],
        };
        let path = vec![insert(), twist(30.0)];
        assert_rot_eq(start_rotation(&path, &seat), Transform::IDENTITY.rot);
    }

    #[test]
    fn start_rotation_is_identity_for_a_pure_slip() {
        // No Twist ⇒ inserted at the seat orientation with no pre-rotation (unchanged behaviour).
        assert_rot_eq(
            start_rotation(&[insert()], &Transform::IDENTITY),
            Transform::IDENTITY.rot,
        );
    }

    /// Compile `src` (asserting a clean front end) and return its IR design.
    fn design_of(src: &str) -> Design {
        let result = compile(src);
        assert!(
            result.accepted(),
            "front end rejected the program: {:?}",
            result.diagnostics
        );
        result.design.expect("a compiled program yields an IR")
    }

    /// A two-part bayonet: a socket (ground) and a plug locked by a 30° bayonet.
    const BAYONET: &str = r#"
        struct Bore { d: Length, fit: FitClass }
        fn main() {
            process cnc_mill;
            emit joined();
        }
        fn plate() -> Solid {
            let axis: Axis = datum_z();
            let blank = cylinder(24.0mm, 6.0mm, axis);
            let body  = bore_hole(blank, 8.0mm, axis);
            provide(body.inner, Bore { d: 8.0mm, fit: H12 });
            return body;
        }
        fn joined() -> Solid {
            let a = plate();
            let b = plate();
            bayonet(a.inner, b.inner, 30deg);
            return union(a, b);
        }
    "#;

    /// A graspable unit box: 10×20×40 mm, so the smallest extent (X = 10) is well
    /// under the jaw span.
    fn small_box() -> BBox {
        BBox {
            min: [0.0, 0.0, 0.0],
            max: [10.0, 20.0, 40.0],
        }
    }

    fn solved(src: &str) -> (Design, AssemblyGraph, SolveResult) {
        let d = design_of(src);
        let g = crate::assembly::build_graph(&d);
        let s = crate::assembly::solve(&d, &g);
        (d, g, s)
    }

    #[test]
    fn bayonet_plug_path_is_insert_twist_socket_is_insert() {
        let (d, g, s) = solved(BAYONET);
        let m = build_manifest_with(&d, &g, &s, DEFAULT_JAW_MAX_MM, |_| Ok(small_box()))
            .expect("a graspable two-part bayonet plans cleanly");
        assert_eq!(m.parts.len(), 2, "two sub-parts");

        // Socket = ground (member 0): a single Insert, no twist.
        let socket = &m.parts[0];
        assert_eq!(socket.path.len(), 1, "socket path is a single Insert");
        assert!(matches!(socket.path[0], MotionStep::Insert { .. }));
        // The start pose lifts the seat by the standoff along +Z (identity rotation).
        assert_eq!(
            socket.start_pose.translation,
            [
                socket.seat.translation[0],
                socket.seat.translation[1],
                socket.seat.translation[2] + START_STANDOFF_MM,
            ],
            "start pose is the seat lifted +Z by the standoff"
        );
        assert_eq!(
            socket.start_pose.rotation,
            Transform::IDENTITY.rot,
            "start pose has identity rotation"
        );

        // Plug = member 1, joined by the bayonet: Insert + Twist.
        let plug = &m.parts[1];
        assert_eq!(plug.path.len(), 2, "plug path is Insert+Twist");
        // Insert travels the +Z standoff back down (−Z) to seat — it must NOT be the
        // seat's absolute Z (which is 0 when the connector seats parts at the shared
        // origin). Regression guard.
        match &plug.path[0] {
            MotionStep::Insert {
                distance_mm: down,
                axis,
            } => {
                assert!(
                    (down - START_STANDOFF_MM).abs() < 1e-9,
                    "insert travels the start standoff back to seat: down={down}"
                );
                assert_eq!(*axis, [0.0, 0.0, -1.0], "insert seats along −Z");
            }
            other => panic!("plug path must start with Insert, got {other:?}"),
        }
        match plug.path[1] {
            MotionStep::Twist {
                angle_deg, axis, ..
            } => {
                assert!(
                    (angle_deg - 30.0).abs() < 1e-9,
                    "twist locks through the 30° lock angle, got {angle_deg}"
                );
                assert_eq!(axis, [0.0, 0.0, 1.0], "twist about +Z");
            }
            ref other => panic!("expected a Twist, got {other:?}"),
        }
    }

    #[test]
    fn an_inferred_insert_distance_beyond_the_standoff_sets_the_start_pose_too() {
        // FIX 1: when the injected (geometry-inferred) motion path's Insert travel is the PROVEN
        // full-clear distance — larger than START_STANDOFF_MM — the emitted Insert carries THAT
        // distance AND the start pose is lifted by it (the proven retracted, collision-free pose),
        // not a fixed 25 mm one still buried in the static.
        let (d, g, s) = solved(BAYONET);
        let clear = START_STANDOFF_MM + 55.0; // a deep assembly needing 80 mm to clear
        assert!(clear > START_STANDOFF_MM);
        let m = build_manifest_with_paths(
            &d,
            &g,
            &s,
            DEFAULT_JAW_MAX_MM,
            |_| Ok(small_box()),
            // Inject the inferred paths: the ground keeps the standard standoff; the moving part
            // gets a single Insert at the geometry-proven clear distance.
            move |member, _parent, _seat| {
                let distance_mm = if member == 0 {
                    START_STANDOFF_MM
                } else {
                    clear
                };
                vec![MotionStep::Insert {
                    axis: [0.0, 0.0, -1.0],
                    distance_mm,
                }]
            },
        )
        .expect("a graspable pair plans cleanly");

        let moving = &m.parts[1];
        // (a) the emitted Insert carries the PROVEN distance, not the fixed 25 mm.
        match &moving.path[0] {
            MotionStep::Insert { distance_mm, .. } => {
                assert!(
                    (distance_mm - clear).abs() < 1e-9,
                    "Insert emits the proven clear distance, got {distance_mm}"
                );
                assert!(
                    (*distance_mm - START_STANDOFF_MM).abs() > 1.0,
                    "and it is NOT the fixed {START_STANDOFF_MM} mm standoff"
                );
            }
            other => panic!("expected an Insert, got {other:?}"),
        }
        // (b) the start pose is lifted along +Z (the reverse insertion axis) by that SAME proven
        // distance — the actual retracted pose, clear of the static (not seat + 25).
        assert!(
            (moving.start_pose.translation[2] - (moving.seat.translation[2] + clear)).abs() < 1e-9,
            "start pose sits at seat + the proven clear distance: start_z={}, seat_z={}",
            moving.start_pose.translation[2],
            moving.seat.translation[2]
        );
        // The ground (member 0) keeps the declared standoff (it is placed, not swept in).
        let ground = &m.parts[0];
        assert!(
            (ground.start_pose.translation[2] - (ground.seat.translation[2] + START_STANDOFF_MM))
                .abs()
                < 1e-9,
            "the ground keeps the standard standoff"
        );
    }

    #[test]
    fn grip_closes_across_the_smallest_extent_and_approaches_from_z() {
        let (d, g, s) = solved(BAYONET);
        let m = build_manifest_with(&d, &g, &s, DEFAULT_JAW_MAX_MM, |_| Ok(small_box()))
            .expect("graspable");
        let grip = &m.parts[0].grip[0];
        // Smallest extent of 10×20×40 is X = 10.
        assert!(
            (grip.jaw_width_mm - 10.0).abs() < 1e-9,
            "jaws close across the smallest extent (10mm), got {}",
            grip.jaw_width_mm
        );
        // Closing axis is X, so the approach prefers +Z (top-down) — perpendicular.
        assert_eq!(grip.approach, [0.0, 0.0, 1.0]);
        // The jaw-close axis is the smallest-extent axis (X) — perpendicular to approach.
        assert_eq!(grip.close_axis, [1.0, 0.0, 0.0]);
        // Grasp point: centred in X/Y, biased toward the TOP in Z (a top-down pick
        // grabs the uppermost feature). Box is 10×20×40, so Z = 40 − 6 grab depth = 34.
        assert_eq!(grip.position, [5.0, 10.0, 34.0]);
    }

    #[test]
    fn a_z_thin_part_is_grasped_top_down_across_z_and_approaches_from_y() {
        // Smallest extent is Z; the perpendicular approach cannot be +Z, so it prefers +Y.
        let (d, g, s) = solved(BAYONET);
        let flat = BBox {
            min: [0.0, 0.0, 0.0],
            max: [40.0, 30.0, 5.0],
        };
        let m =
            build_manifest_with(&d, &g, &s, DEFAULT_JAW_MAX_MM, |_| Ok(flat)).expect("graspable");
        let grip = &m.parts[0].grip[0];
        assert!((grip.jaw_width_mm - 5.0).abs() < 1e-9);
        assert_eq!(grip.approach, [0.0, 1.0, 0.0], "Z-closing ⇒ approach +Y");
    }

    #[test]
    fn an_oversized_part_is_a_loud_ungraspable_error() {
        let (d, g, s) = solved(BAYONET);
        // Every extent exceeds the 80mm jaw span → ungraspable.
        let huge = BBox {
            min: [0.0, 0.0, 0.0],
            max: [100.0, 120.0, 140.0],
        };
        let err = build_manifest_with(&d, &g, &s, DEFAULT_JAW_MAX_MM, |_| Ok(huge))
            .expect_err("an oversized part cannot be grasped");
        assert_eq!(err.code.as_deref(), Some("E0600"));
    }

    #[test]
    fn manifest_serializes_to_json() {
        let (d, g, s) = solved(BAYONET);
        let m = build_manifest_with(&d, &g, &s, DEFAULT_JAW_MAX_MM, |_| Ok(small_box()))
            .expect("graspable");
        let json = serde_json::to_string_pretty(&m).expect("the manifest serializes");
        assert!(json.contains("\"units_length\""));
        assert!(json.contains("\"mm\""));
        // The tagged motion step surfaces its type discriminant.
        assert!(json.contains("\"type\": \"Twist\""), "json was: {json}");
        assert!(json.contains("\"angle_deg\""));
    }

    #[test]
    fn a_non_finite_measure_is_a_localized_error_not_a_serde_panic() {
        let (d, g, s) = solved(BAYONET);
        // A measurement that produced a NaN extent: the finite gate must catch it
        // BEFORE serialization, as a localized E0601 — never a serde panic on NaN.
        let nan_box = BBox {
            min: [0.0, 0.0, 0.0],
            max: [f64::NAN, 20.0, 40.0],
        };
        let err = build_manifest_with(&d, &g, &s, DEFAULT_JAW_MAX_MM, |_| Ok(nan_box))
            .expect_err("a non-finite measure is rejected");
        assert_eq!(err.code.as_deref(), Some("E0601"));
    }

    #[test]
    fn a_measurement_failure_is_a_localized_error() {
        let (d, g, s) = solved(BAYONET);
        let err = build_manifest_with(&d, &g, &s, DEFAULT_JAW_MAX_MM, |_| {
            Err(Diagnostic::error("backend could not measure", Span::new(0, 0)).with_code("E0602"))
        })
        .expect_err("a measurement failure propagates");
        assert_eq!(err.code.as_deref(), Some("E0602"));
    }

    #[test]
    fn build_sequence_skips_ground_and_ends_on_the_twist() {
        let (d, g, s) = solved(BAYONET);
        let m = build_manifest_with(&d, &g, &s, DEFAULT_JAW_MAX_MM, |_| Ok(small_box()))
            .expect("graspable");
        // The ground part (part-0) is seated from the start and contributes no step; only the
        // plug (part-1) animates: Insert then Twist ⇒ exactly two steps, twist last.
        assert_eq!(m.steps.len(), 2, "two build steps for the two-part bayonet");
        assert_eq!(m.start_image, "start.png");
        assert_eq!(m.steps[0].index, 1);
        assert_eq!(m.steps[0].part, "part-1");
        assert_eq!(m.steps[0].motion, "insert");
        assert_eq!(m.steps[0].image, "step-01-part-1-insert.png");
        assert_eq!(m.steps[1].index, 2);
        assert_eq!(
            m.steps[1].motion, "twist",
            "the sequence ends on the locking twist"
        );
        assert_eq!(m.steps[1].image, "step-02-part-1-twist.png");
    }

    #[test]
    fn each_part_carries_a_grab_image_named_after_it() {
        let (d, g, s) = solved(BAYONET);
        let m = build_manifest_with(&d, &g, &s, DEFAULT_JAW_MAX_MM, |_| Ok(small_box()))
            .expect("graspable");
        // Every part gets a distinct `grab-<part>.png` (the two-jaw "how to grab" sheet),
        // separate from its plain `part-N.png`.
        assert_eq!(m.parts[0].grab_image, "grab-part-0.png");
        assert_eq!(m.parts[1].grab_image, "grab-part-1.png");
        assert_ne!(m.parts[0].grab_image, m.parts[0].image);
        // It serializes into plan.json.
        let json = serde_json::to_string_pretty(&m).expect("serializes");
        assert!(json.contains("\"grab_image\""), "json was: {json}");
    }

    #[test]
    fn plans_are_deterministic() {
        let (d, g, s) = solved(BAYONET);
        let a = build_manifest_with(&d, &g, &s, DEFAULT_JAW_MAX_MM, |_| Ok(small_box())).unwrap();
        let b = build_manifest_with(&d, &g, &s, DEFAULT_JAW_MAX_MM, |_| Ok(small_box())).unwrap();
        assert_eq!(a, b, "the same design plans identically");
        assert_eq!(a.order, vec!["part-0".to_string(), "part-1".to_string()]);
    }
}
