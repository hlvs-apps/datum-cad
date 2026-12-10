//! Kernel-free quasi-static equilibrium for one emitted assembly.
//!
//! The mechanism walk supplies placements and loop/driver residuals. Compression
//! springs contribute elastic energy, dead loads contribute virtual work, and
//! unilateral stops contribute only a compressive normal reaction. A settled
//! contact is provisional until the kernel checks its bearing and interference.

use std::cell::Cell;
use std::collections::BTreeMap;

use crate::assembly::{self, AssemblyGraph, SolveResult, Transform};
use crate::diag::{Diagnostic, Label};
use crate::ir::{ConnectorKind, Design, MechKind, Metric, ShapeId};
use crate::mechanism::{self, CoordOverride, PoseSolution, StaticsConstraint, StaticsWalk};
use crate::span::Span;
use crate::spring::{AxialGap, Owner, PartFrame, SpringBindings, SpringEnd, SpringKind};

mod finished;
mod numeric;
pub(crate) use finished::{location as proof_location, stop_diagnostic};
pub use finished::{FinishedStatics, StaticsProof, VerifiedStop};
use numeric::{add_scaled, dot, inf_norm, Basis, Linearization};

const GAP_TOL: f64 = 1e-6;
const EQUILIBRIUM_TOL: f64 = 1e-6;
const RANK_TOL: f64 = 1e-7;
const FD: f64 = 1e-4; // mm, or rad scaled by the 1 mm reference arm
const HESSIAN_FD: f64 = 1e-3;
const MAX_CONTINUATION: usize = 32;
const MAX_NEWTON: usize = 64;
const MAX_BACKTRACKS: i32 = 8;
// Bound dense workspace and the number of differentiation passes before solving.
const MAX_COORDINATES: usize = 256;
const MAX_CONSTRAINTS: usize = 2048;
const MAX_SAMPLE_WORK: usize = 80_000_000;

/// Profiling counters (`DATUM_ASSEMBLY_PROFILE=1` prints them): settles, their samples and
/// time. Counters only — never read by a decision.
pub mod stats {
    use std::sync::atomic::{AtomicU64, Ordering::Relaxed};
    pub static SETTLES: AtomicU64 = AtomicU64::new(0);
    pub static SETTLE_MICROS: AtomicU64 = AtomicU64::new(0);
    pub static SAMPLES: AtomicU64 = AtomicU64::new(0);
    pub static COORDS: AtomicU64 = AtomicU64::new(0);
    pub static VIRTUALS: AtomicU64 = AtomicU64::new(0);
    pub static CONSTRAINTS: AtomicU64 = AtomicU64::new(0);
    /// One line: the counters so far.
    pub fn summary() -> String {
        format!(
            "{} settles ({:.1} s), {} samples; last model {} coords + {} virtual, {} constraints",
            SETTLES.load(Relaxed),
            SETTLE_MICROS.load(Relaxed) as f64 * 1e-6,
            SAMPLES.load(Relaxed),
            COORDS.load(Relaxed),
            VIRTUALS.load(Relaxed),
            CONSTRAINTS.load(Relaxed),
        )
    }
}

/// Stable index into [`Design::spring_stops`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct StopSiteId(pub usize);

/// A unilateral normal using the support's local +Z axis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SpringStop {
    pub support: PartFrame,
    pub hit: PartFrame,
    pub span: Span,
}

/// A dead wrench at a located point, expressed in the emit's ground axes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AppliedLoad {
    pub site: PartFrame,
    pub force: [f64; 3],
    pub couple: [f64; 3],
    pub span: Span,
}

/// An effort at one settled pose. Values are N or N·mm, according to the row.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Effort {
    /// A unique scalar in the local balance equations.
    Unique(f64),
    /// The geometry can settle with a non-unique allocation of the reactions.
    Indeterminate,
}

impl Effort {
    /// Numeric value, where the balance determines it independently of other reactions.
    pub fn value(self) -> Option<f64> {
        match self {
            Self::Unique(v) => Some(v),
            Self::Indeterminate => None,
        }
    }
}

/// A conservative reaction interval at the reported pose, conditional on its
/// physical bearing. `None` for the upper end denotes no certified finite bound.
/// These bounds do not certify bearing, retention, or any interval of motion.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ReactionBounds {
    pub lower: f64,
    pub upper: Option<f64>,
}

/// Stop contact kinematics and normal reaction, in source order.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StopState {
    pub site: StopSiteId,
    /// Support member followed by hit member.
    pub members: [usize; 2],
    /// World locator frames, ordered support then hit.
    pub frames: [Transform; 2],
    /// Signed normal gap in mm.
    pub gap: f64,
    /// Within the solver contact tolerance. Requires a finished bearing check.
    pub active: bool,
    pub reaction: Effort,
    pub bounds: ReactionBounds,
}

/// Driver holding effort in the joint's declared positive direction.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DriverEffort {
    pub joint: usize,
    pub component: usize,
    /// True for a pivot, whose effort is a torque in N·mm.
    pub rotational: bool,
    pub effort: Effort,
}

/// Numerical stability disposition of a successful solve.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stability {
    /// The equilibrium is an isolated strict constrained minimum, or fully prescribed.
    StrictMinimum,
    /// These neutral modes retained the modeled coordinates. Their influence on
    /// bearing, clearance and motion remains unswept.
    DecoupledNeutral { modes: usize },
}

/// Max residuals at the reported pose, using a 1 mm arm for rotational entries.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Residuals {
    pub closure: f64,
    pub penetration: f64,
    /// Maximum complementarity residual in N·mm for the solved allocation.
    pub complementarity: f64,
    pub force_balance: f64,
    pub balance_tolerance: f64,
}

/// Equilibrium for a single deliverable and one set of exact driver coordinates.
#[derive(Clone, Debug, PartialEq)]
pub struct Equilibrium {
    pub pose: PoseSolution,
    /// Placement in the original assembly graph's member order.
    pub solved: SolveResult,
    pub stops: Vec<StopState>,
    pub drivers: Vec<DriverEffort>,
    pub stability: Stability,
    /// The dimension of the critical tangent space at the settled pose: the directions the
    /// closures, drivers and loaded stops leave free. Equal to the neutral modes'
    /// count (`0` for a strict minimum with none) when no free direction is resolved by
    /// the springs: the pose is then fixed by its loops and drivers alone.
    pub critical: usize,
    /// The members a neutral mode moves (ascending): where they stand is the modeled
    /// coordinate kept, not a consequence of the loops, drivers or springs.
    pub neutral_members: Vec<usize>,
    pub residuals: Residuals,
    loaded_flexure_drives: Vec<usize>,
}

impl Equilibrium {
    /// Whether every direction the constraints leave free is a decoupled neutral mode (kept
    /// at its modeled coordinate): no spring, stop or load decides where any part is — the
    /// settled pose is the kinematic pose of the loops and drivers.
    pub fn kinematic(&self) -> bool {
        match self.stability {
            Stability::StrictMinimum => self.critical == 0,
            Stability::DecoupledNeutral { modes } => self.critical == modes,
        }
    }

    /// The contacting stop IDs. An active stop can carry zero or unknown reaction.
    pub fn active_set(&self) -> impl Iterator<Item = StopSiteId> + '_ {
        self.stops.iter().filter(|s| s.active).map(|s| s.site)
    }
}

/// Whether any root can need statics. Fully prescribed Phase 1 mechanisms
/// without Phase 2 declarations keep their geometric pose and legacy checks.
pub fn requested(design: &Design) -> bool {
    !design.spring_stops.is_empty()
        || !design.applied_loads.is_empty()
        || (design
            .spring_sites
            .iter()
            .any(|site| is_elastic(design, site))
            && design.mech_joints.iter().any(|j| j.at.is_none()))
        || design.obligations.iter().any(|o| {
            o.predicate
                .as_ref()
                .and_then(|p| drive_metric(p.metric))
                .is_some()
        })
}

fn drive_metric(metric: Metric) -> Option<(usize, usize, bool)> {
    match metric {
        Metric::DriveForce(a, b) => Some((a, b, false)),
        Metric::DriveTorque(a, b) => Some((a, b, true)),
        _ => None,
    }
}

/// Resolve a signed effort metric in an emitted graph. Reversing the selector's
/// operands still selects the same joint and its declared positive direction.
/// `Ok(None)` means this root lacks at least one endpoint.
pub fn drive_joint(
    design: &Design,
    graph: &AssemblyGraph,
    metric: Metric,
    span: Span,
) -> Result<Option<usize>, Diagnostic> {
    let Some((a, b, rotational)) = drive_metric(metric) else {
        return Ok(None);
    };
    resolve_drive(
        design,
        graph,
        &SpringBindings::new(design, graph),
        a,
        b,
        rotational,
        span,
    )
}

fn resolve_drive(
    design: &Design,
    graph: &AssemblyGraph,
    bindings: &SpringBindings<'_>,
    a: usize,
    b: usize,
    rotational: bool,
    span: Span,
) -> Result<Option<usize>, Diagnostic> {
    let frames = [a, b].map(|interface| PartFrame { interface, span });
    let owners = frames.map(|frame| bindings.owner(frame));
    if owners.contains(&Owner::Missing) {
        return Ok(None);
    }
    let diagnostic = |message, code| at_frames(design, span, &frames, message, code);
    let [Owner::Member(ma), Owner::Member(mb)] = owners else {
        return Err(diagnostic(
            "the drive sides must have unambiguous owners",
            "E0841",
        ));
    };
    let mut joints = graph.edges.iter().filter_map(|edge| {
        let c = design.connectors.get(edge.connector)?;
        if (c.a, c.b, edge.a, edge.b) == (a, b, ma, mb)
            || (c.a, c.b, edge.a, edge.b) == (b, a, mb, ma)
        {
            c.kind.mech_joint()
        } else {
            None
        }
    });
    let Some(j) = joints.next() else {
        return Err(diagnostic(
            "the drive metric must name the two interfaces of a driven joint",
            "E0841",
        ));
    };
    if joints.next().is_some() {
        return Err(diagnostic(
            "the drive metric selects more than one joint",
            "E0841",
        ));
    }
    let Some(spec) = design.mech_joints.get(j) else {
        return Err(diagnostic(
            "the drive metric cannot resolve its joint",
            "E0841",
        ));
    };
    if spec.kind == MechKind::Rest || spec.at.is_none() {
        return Err(diagnostic(
            "the drive metric requires a rail, slide or pivot with an explicit at",
            "E0841",
        ));
    }
    if spec.kind.is_angular() != rotational {
        return Err(diagnostic(
            "use drive_torque for a pivot and drive_force for a rail or slide",
            "E0846",
        ));
    }
    Ok(Some(j))
}

fn at_frames(
    design: &Design,
    span: Span,
    frames: &[PartFrame],
    message: impl Into<String>,
    code: &str,
) -> Diagnostic {
    let mut out = if code.starts_with('W') {
        Diagnostic::warning(message, span)
    } else {
        Diagnostic::error(message, span)
    }
    .with_code(code);
    for f in frames {
        out = out.with_label(Label::new(f.span, "site operand"));
        if let Some(i) = design.interfaces.get(f.interface) {
            out = out.with_label(Label::new(i.span, "located site provided here"));
            if let Some(s) = i.locator.and_then(|id| design.shapes.get(id.0)) {
                out = out.with_label(Label::new(s.span, "site locator"));
            }
            if let Some(s) = design.shapes.get(i.face.shape.0) {
                out = out.with_label(Label::new(s.span, "site host"));
            }
        }
    }
    out
}

/// Source-ordered, kernel-free check of scope and equilibrium.
#[derive(Default)]
pub(crate) struct CheckedRoots {
    pub poses: BTreeMap<ShapeId, Option<SolveResult>>,
    pub diagnostics: Vec<Diagnostic>,
}

pub(crate) fn check_roots(design: &Design, roots: &[ShapeId]) -> CheckedRoots {
    let mut checked = CheckedRoots::default();
    if !requested(design) {
        return checked;
    }
    let mut stops = vec![false; design.spring_stops.len()];
    let mut loads = vec![false; design.applied_loads.len()];
    let mut drives: Vec<_> = design
        .obligations
        .iter()
        .filter_map(|o| {
            let p = o.predicate.as_ref()?;
            Some((drive_metric(p.metric)?, p.span, false))
        })
        .collect();
    for &root in roots {
        let graph = assembly::build_graph_for(design, root);
        let bindings = SpringBindings::new(design, &graph);
        let has_owner = |f| bindings.owner(f) != Owner::Missing;
        for (found, stop) in stops.iter_mut().zip(&design.spring_stops) {
            *found |= has_owner(stop.support) && has_owner(stop.hit);
        }
        for (found, load) in loads.iter_mut().zip(&design.applied_loads) {
            *found |= has_owner(load.site);
        }
        for ((a, b, _), span, found) in &mut drives {
            *found |= [*a, *b].into_iter().all(|interface| {
                has_owner(PartFrame {
                    interface,
                    span: *span,
                })
            });
        }
        match solve_root(design, &graph, &bindings, &[], None, true) {
            Ok(Some(result)) => {
                for joint in result.loaded_flexure_drives {
                    if let Some(j) = design.mech_joints.get(joint) {
                        let d = Diagnostic::warning(
                            "`at` on this loaded living hinge models an external hold that must carry the reported drive torque",
                            j.span,
                        )
                        .with_code("W0834");
                        if !checked.diagnostics.contains(&d) {
                            checked.diagnostics.push(d);
                        }
                    }
                }
                checked.poses.insert(root, Some(result.solved));
            }
            Ok(None) => {}
            Err(d) => {
                checked.poses.insert(root, None);
                if !checked.diagnostics.contains(&d) {
                    checked.diagnostics.push(d);
                }
            }
        }
    }
    for (found, stop) in stops.into_iter().zip(&design.spring_stops) {
        if !found {
            checked.diagnostics.push(at_frames(
                design,
                stop.span,
                &[stop.support, stop.hit],
                "no emitted deliverable contains both stop sites",
                "E0841",
            ));
        }
    }
    for (found, load) in loads.into_iter().zip(&design.applied_loads) {
        if !found {
            checked.diagnostics.push(at_frames(
                design,
                load.span,
                &[load.site],
                "no emitted deliverable contains the load site",
                "E0841",
            ));
        }
    }
    for ((a, b, _), span, found) in drives {
        if !found {
            checked.diagnostics.push(at_frames(
                design,
                span,
                &[a, b].map(|interface| PartFrame { interface, span }),
                "no emitted deliverable contains both drive interfaces",
                "E0841",
            ));
        }
    }
    checked
}

/// Settle one emitted graph, with optional sweep overrides. `Ok(None)` means
/// there is no applicable statics problem. `Err` is a localized model or solve
/// failure. A successful result provides engineering estimates and conditional
/// point reaction bounds. Consumers must verify every active stop's finished
/// bearing and establish branch bounds separately for continuous motion.
pub fn solve(
    design: &Design,
    graph: &AssemblyGraph,
    overrides: &[CoordOverride],
) -> Result<Option<Equilibrium>, Diagnostic> {
    if !requested(design) {
        return Ok(None);
    }
    solve_root(
        design,
        graph,
        &SpringBindings::new(design, graph),
        overrides,
        None,
        true,
    )
}

#[derive(Clone, Copy)]
struct Site {
    member: usize,
    local: Transform,
}

impl Site {
    fn new(
        design: &Design,
        graph: &AssemblyGraph,
        member: usize,
        frame: PartFrame,
    ) -> Option<Self> {
        let local = assembly::interface_member_frame(
            design,
            frame.interface,
            graph.parts.get(member)?.shape,
        )
        .ok()??;
        Some(Self { member, local })
    }

    fn offset(mut self, z: f64) -> Self {
        self.local = self.local.compose(&Transform::translation(0.0, 0.0, z));
        self
    }

    fn world(self, placements: &[Option<Transform>]) -> Option<Transform> {
        Some(
            placements
                .get(self.member)
                .copied()
                .flatten()?
                .compose(&self.local),
        )
    }
}

#[derive(Clone)]
struct Stop {
    id: StopSiteId,
    spec: SpringStop,
    sites: [Site; 2],
}

#[derive(Clone)]
struct Load {
    spec: AppliedLoad,
    site: Site,
}

#[derive(Clone)]
struct Elastic {
    sites: [Site; 2],
    kind: SpringKind,
    leaf_material: Option<&'static crate::material::Material>,
    last_leaf_force: Cell<Option<(f64, f64)>>,
    pivot: Option<(usize, f64)>,
}

fn is_elastic(design: &Design, site: &crate::spring::SpringSite) -> bool {
    design
        .springs
        .get(site.spring.0)
        .is_some_and(|s| !matches!(s.kind, SpringKind::Ring(_)))
}

impl Elastic {
    /// Signed force along increasing gap, or moment along increasing wind.
    fn effort(&self, deformation: f64) -> f64 {
        match self.kind {
            SpringKind::Compression(s) => s.force(deformation).max(0.0),
            SpringKind::Extension(s) => {
                if deformation < s.free_length() {
                    0.0
                } else {
                    -(s.initial_tension() + s.rate() * (deformation - s.free_length()))
                }
            }
            SpringKind::Strip(s) => s.force(deformation).max(0.0),
            SpringKind::Torsion(s) => -s.angular_rate() * deformation.max(0.0),
            SpringKind::Flexure(s) => -s.rate() * deformation,
            SpringKind::Ring(_) => 0.0,
            SpringKind::PrintedCoil(s) => s.force(deformation).max(0.0),
            SpringKind::Leaf(s) => {
                // Perturbing coordinates elsewhere in a large loop frequently
                // leaves this gap identical. Reuse the exact elastica solution.
                if let Some((_, force)) = self
                    .last_leaf_force
                    .get()
                    .filter(|(gap, _)| *gap == deformation)
                {
                    return force;
                }
                let force = self
                    .leaf_material
                    .map_or(0.0, |material| s.force(material, deformation));
                self.last_leaf_force.set(Some((deformation, force)));
                force
            }
        }
    }

    fn deformation(
        &self,
        placements: &[Option<Transform>],
        coordinates: &[Vec<f64>],
    ) -> Option<AxialGap> {
        let [a, b] = frame_pair(self.sites, placements)?;
        if let Some((joint, wind)) = self.pivot {
            let reference = *coordinates.get(joint)?.first()?;
            let relative = a.inverse().compose(&b);
            let principal = relative.rot[1][0].atan2(relative.rot[0][0]);
            let turn = std::f64::consts::TAU;
            let q = principal + ((reference - principal) / turn).round() * turn;
            Some(AxialGap {
                length: wind + q,
                lateral: 0.0,
                tilt: 0.0,
            })
        } else {
            let mut gap = AxialGap::between(a, b);
            if let SpringKind::Leaf(leaf) = self.kind {
                let b_up = b.z_axis();
                let along = dot(&a.z_axis(), &b_up);
                if along <= 1e-9 {
                    return None;
                }
                let point = a.apply([leaf.length, 0.0, 0.0]);
                gap.length = dot(&sub(b.trans, point), &b_up) / along;
            }
            Some(gap)
        }
    }
}

fn solve_root(
    design: &Design,
    graph: &AssemblyGraph,
    bindings: &SpringBindings<'_>,
    overrides: &[CoordOverride],
    finished: Option<&FinishedStatics>,
    include_loads: bool,
) -> Result<Option<Equilibrium>, Diagnostic> {
    let mut stops = Vec::new();
    let mut loads = Vec::new();
    let mut source = None;
    for (i, &spec) in design.spring_stops.iter().enumerate() {
        let frames = [spec.support, spec.hit];
        let owners = frames.map(|f| bindings.owner(f));
        if owners.contains(&Owner::Missing) {
            continue;
        }
        let [Owner::Member(a), Owner::Member(b)] = owners else {
            return Err(at_frames(
                design,
                spec.span,
                &frames,
                "a stop site has multiple owning members",
                "E0841",
            ));
        };
        let [Some(a), Some(b)] = [
            Site::new(design, graph, a, spec.support),
            Site::new(design, graph, b, spec.hit),
        ] else {
            return Err(at_frames(
                design,
                spec.span,
                &frames,
                "both stop locators need resolvable frames",
                "E0841",
            ));
        };
        if a.member == b.member {
            return Err(at_frames(
                design,
                spec.span,
                &frames,
                "a stop must span distinct members",
                "E0841",
            ));
        }
        source.get_or_insert((spec.span, frames.to_vec()));
        let [offset_a, offset_b] = finished
            .and_then(|m| m.stop_offsets(StopSiteId(i)))
            .unwrap_or_default();
        stops.push(Stop {
            id: StopSiteId(i),
            spec,
            sites: [a.offset(offset_a), b.offset(offset_b)],
        });
    }
    for &spec in design.applied_loads.iter().filter(|_| include_loads) {
        let site = match bindings.owner(spec.site) {
            Owner::Missing => continue,
            Owner::Member(m) => Site::new(design, graph, m, spec.site),
            Owner::Ambiguous => None,
        };
        let Some(site) = site else {
            return Err(at_frames(
                design,
                spec.span,
                &[spec.site],
                "the load requires an unambiguous located member",
                "E0841",
            ));
        };
        source.get_or_insert((spec.span, vec![spec.site]));
        loads.push(Load { spec, site });
    }
    for obligation in &design.obligations {
        let Some(p) = obligation.predicate.as_ref() else {
            continue;
        };
        let Some((a, b, rotational)) = drive_metric(p.metric) else {
            continue;
        };
        if resolve_drive(design, graph, bindings, a, b, rotational, p.span)?.is_some() {
            source.get_or_insert((
                p.span,
                [a, b]
                    .map(|interface| PartFrame {
                        interface,
                        span: p.span,
                    })
                    .to_vec(),
            ));
        }
    }
    let passive = graph.edges.iter().any(|edge| {
        design
            .connectors
            .get(edge.connector)
            .and_then(|c| c.kind.mech_joint())
            .and_then(|j| design.mech_joints.get(j))
            .is_some_and(|j| j.at.is_none())
    });
    if source.is_none()
        && (!passive
            || !design
                .spring_sites
                .iter()
                .any(|site| is_elastic(design, site)))
    {
        return Ok(None);
    }
    let mut springs = Vec::new();
    for (i, s) in design.spring_sites.iter().enumerate() {
        let Some(m) = bindings.resolve(s)? else {
            continue;
        };
        let SpringEnd::Located(a) = s.a;
        let [Some(fa), Some(fb)] = [
            Site::new(design, graph, m.a, a),
            Site::new(design, graph, m.b, s.b),
        ] else {
            return Err(s.diagnostic(design, "elastic seats need resolvable frames", "E0831"));
        };
        let Some(spec) = design.springs.get(s.spring.0) else {
            return Err(s.diagnostic(design, "spring specification is missing", "E0831"));
        };
        if matches!(spec.kind, SpringKind::Ring(_)) {
            continue;
        }
        source.get_or_insert((s.span, vec![a, s.b]));
        let pivot = match s.mount {
            crate::spring::SpringMount::Pivot { wind_at_zero, .. } => {
                Some((bindings.pivot(s)?, wind_at_zero))
            }
            crate::spring::SpringMount::Flexure { joint } => Some((joint, 0.0)),
            _ => None,
        };
        let [a, b] = finished
            .and_then(|m| m.spring_offsets(crate::spring::SpringSiteId(i)))
            .unwrap_or_default();
        let leaf_material = if let SpringKind::Leaf(_) = spec.kind {
            let Some(material) = bindings
                .member_shape(m.a)
                .and_then(|host| design.part_manufacturing(host).material)
            else {
                return Err(s.diagnostic(
                    design,
                    "printed leaf host needs an FDM filament",
                    "E0848",
                ));
            };
            Some(material)
        } else {
            None
        };
        springs.push(Elastic {
            last_leaf_force: Cell::new(None),
            sites: [fa.offset(a), fb.offset(b)],
            kind: spec.kind,
            leaf_material,
            pivot,
        });
    }
    let Some((span, frames)) = source else {
        return Ok(None);
    };
    let walk = StaticsWalk::new(design, graph, overrides, span)?;
    let observed = observed_coordinates(&walk, graph.parts.len(), &springs, &stops, &loads);
    #[cfg(test)]
    let observed = {
        tests::UNOBSERVED.with(|u| u.set(observed.iter().filter(|o| !**o).count()));
        if tests::OBSERVE_ALL.with(Cell::get) {
            vec![true; observed.len()]
        } else {
            observed
        }
    };
    let model = Model {
        design,
        graph,
        walk: &walk,
        observed: &observed,
        springs,
        stops,
        loads,
        span,
        frames,
        sample_budget: Cell::new(MAX_SAMPLE_WORK),
    };
    let t0 = std::time::Instant::now();
    let result = model.settle(overrides);
    {
        use std::sync::atomic::Ordering::Relaxed;
        stats::SETTLES.fetch_add(1, Relaxed);
        stats::SETTLE_MICROS.fetch_add(t0.elapsed().as_micros() as u64, Relaxed);
        stats::COORDS.store(model.walk.coordinates.len() as u64, Relaxed);
        stats::VIRTUALS.store(model.walk.virtual_count as u64, Relaxed);
    }
    if result.is_err() && model.sample_budget.get() == 0 {
        return Err(model.error("statics exhausted its bounded sampling budget", "E0842"));
    }
    result.map(Some)
}

/// Per statics coordinate (joint coordinates, then virtual ones): whether a sample's
/// measured numbers — its constraint rows, spring deformations, stop frames and gaps, load
/// frames — can depend on it. The members of every spring, stop and load site are watched
/// ([`mechanism::StaticsWalk::observes`]); a pivot spring's wind also reads its joint's
/// coordinate itself. An unobserved coordinate (a part set down on a `rest` that nothing
/// else touches, say) moves only members no measured number reads.
fn observed_coordinates(
    walk: &StaticsWalk,
    parts: usize,
    springs: &[Elastic],
    stops: &[Stop],
    loads: &[Load],
) -> Vec<bool> {
    let mut watched = vec![false; parts];
    let members = springs
        .iter()
        .flat_map(|s| s.sites)
        .chain(stops.iter().flat_map(|s| s.sites))
        .chain(loads.iter().map(|l| l.site))
        .map(|site| site.member);
    for m in members {
        if let Some(w) = watched.get_mut(m) {
            *w = true;
        }
    }
    let pivots: Vec<usize> = springs
        .iter()
        .filter_map(|s| s.pivot.map(|(j, _)| j))
        .collect();
    (0..walk.coordinates.len() + walk.virtual_count)
        .map(|i| {
            walk.observes(i, &watched)
                || walk
                    .coordinates
                    .get(i)
                    .is_some_and(|(joint, _)| pivots.contains(joint))
        })
        .collect()
}

/// One statics problem. Cheap to copy (the walk is shared): a parallel step runs each of
/// its independent probes on its own copy ([`Model::parallel`]).
#[derive(Clone)]
struct Model<'a> {
    design: &'a Design,
    graph: &'a AssemblyGraph,
    walk: &'a StaticsWalk,
    /// [`observed_coordinates`] of this model.
    observed: &'a [bool],
    springs: Vec<Elastic>,
    stops: Vec<Stop>,
    loads: Vec<Load>,
    span: Span,
    frames: Vec<PartFrame>,
    sample_budget: Cell<usize>,
}

#[derive(Clone)]
struct Sample {
    constraints: Vec<(StaticsConstraint, f64)>,
    lengths: Vec<AxialGap>,
    stops: Vec<[Transform; 2]>,
    gaps: Vec<f64>,
    loads: Vec<Transform>,
    /// The member placements it was measured at, and where its constraint rows are: what
    /// a one-coordinate move from it ([`Model::sample_moved`]) starts from.
    placements: Vec<Option<Transform>>,
    layout: mechanism::ConstraintLayout,
}

fn frame_pair(sites: [Site; 2], placements: &[Option<Transform>]) -> Option<[Transform; 2]> {
    let [a, b] = sites;
    Some([a.world(placements)?, b.world(placements)?])
}

impl Model<'_> {
    fn error(&self, message: impl Into<String>, code: &str) -> Diagnostic {
        at_frames(self.design, self.span, &self.frames, message, code)
    }

    /// The steps `f(item)` of a loop that stops at its first `failed` result, run in
    /// parallel, each on its own copy of the model holding the whole remaining sampling
    /// budget. Returned and charged is exactly what the loop run one step after another
    /// would have produced: the results up to and including the first failed one, their
    /// samples charged in order. A step the remaining budget could not have paid for ends
    /// the list before it with the budget exhausted (sequentially it would have run out
    /// there): fewer results than items means that step failed. Deterministic, whatever
    /// the scheduling.
    fn parallel<T: Send, R: Send>(
        &self,
        items: Vec<T>,
        f: impl Fn(&Model<'_>, T) -> R + Sync,
        failed: impl Fn(&R) -> bool,
    ) -> Vec<R> {
        use rayon::prelude::*;
        let left = self.sample_budget.get();
        let tasks: Vec<(Model<'_>, T)> = items.into_iter().map(|t| (self.clone(), t)).collect();
        let done: Vec<(R, usize)> = tasks
            .into_par_iter()
            .map(|(model, item)| {
                let r = f(&model, item);
                (r, left - model.sample_budget.get())
            })
            .collect();
        let mut out = Vec::with_capacity(done.len());
        let mut rest = left;
        for (r, used) in done {
            let Some(after) = rest.checked_sub(used) else {
                self.sample_budget.set(0);
                return out;
            };
            rest = after;
            let stop = failed(&r);
            out.push(r);
            if stop {
                break;
            }
        }
        self.sample_budget.set(rest);
        out
    }

    /// [`Self::parallel`] over steps whose result is a function of `key(item)` alone: each
    /// distinct key's step runs once (on the first item with that key) and every item gets
    /// its representative's result and sample charge — exactly what running it would have
    /// given, the same computation from the same budget. Deterministic as `parallel`.
    fn parallel_by_key<T: Send, K: Ord, R: Send + Clone + PartialEq + std::fmt::Debug>(
        &self,
        items: Vec<T>,
        key: impl Fn(&T) -> K,
        f: impl Fn(&Model<'_>, T) -> R + Sync,
        failed: impl Fn(&R) -> bool,
    ) -> Vec<R> {
        use rayon::prelude::*;
        let mut first: BTreeMap<K, usize> = BTreeMap::new();
        let mut representative = Vec::with_capacity(items.len());
        let mut unique = Vec::new();
        #[cfg(debug_assertions)]
        let mut repeated = Vec::new();
        for item in items {
            let next = unique.len();
            let k = *first.entry(key(&item)).or_insert(next);
            if k == next {
                unique.push(item);
            } else {
                #[cfg(debug_assertions)]
                repeated.push((k, item));
            }
            representative.push(k);
        }
        let left = self.sample_budget.get();
        let tasks: Vec<(Model<'_>, T)> = unique.into_iter().map(|t| (self.clone(), t)).collect();
        let done: Vec<(R, usize)> = tasks
            .into_par_iter()
            .map(|(model, item)| {
                let r = f(&model, item);
                (r, left - model.sample_budget.get())
            })
            .collect();
        // Debug builds run every repeated step too and check it against its representative.
        #[cfg(debug_assertions)]
        for (k, item) in repeated {
            let model = self.clone();
            let r = f(&model, item);
            let used = left - model.sample_budget.get();
            debug_assert!(
                done.get(k) == Some(&(r, used)),
                "a statics step differs from the one with its key"
            );
        }
        let mut out = Vec::with_capacity(representative.len());
        let mut rest = left;
        for k in representative {
            let Some((r, used)) = done.get(k) else {
                break;
            };
            let Some(after) = rest.checked_sub(*used) else {
                self.sample_budget.set(0);
                return out;
            };
            rest = after;
            let stop = failed(r);
            out.push(r.clone());
            if stop {
                break;
            }
        }
        self.sample_budget.set(rest);
        out
    }

    fn sample(&self, base: &[Vec<f64>], x: &[f64]) -> Option<Sample> {
        self.charge(base.len())?;
        let q = self.expand(base, x);
        let virtual_q = x.get(self.walk.coordinates.len()..).unwrap_or_default();
        let placements = self.walk.placements(self.design, &q, virtual_q);
        let (constraints, layout) = self
            .walk
            .constraints_with_layout(&q, &placements, virtual_q);
        self.measure(&q, constraints, placements, layout)
    }

    /// The sample at `x`, which differs from `from`'s coordinates in entry `index` alone
    /// (`q` / `x` the moved coordinates, expanded and not): only what that coordinate can
    /// move is computed again ([`mechanism::StaticsWalk::delta`]) — the same numbers as
    /// [`Self::sample`] at `x`, at the same charge to the sampling budget.
    fn sample_moved(
        &self,
        from: &Sample,
        q: &[Vec<f64>],
        x: &[f64],
        index: usize,
    ) -> Option<Sample> {
        self.charge(q.len())?;
        let virtual_q = x.get(self.walk.coordinates.len()..).unwrap_or_default();
        let (placements, constraints) = self.walk.delta(
            self.design,
            q,
            virtual_q,
            index,
            (&from.placements, &from.constraints, &from.layout),
        );
        self.measure(q, constraints, placements, from.layout.clone())
    }

    /// Charge one sample over `joints` joint rows to the bounded sampling budget (`None`:
    /// exhausted).
    fn charge(&self, joints: usize) -> Option<()> {
        let cost = self
            .graph
            .parts
            .len()
            .saturating_add(self.graph.edges.len())
            .saturating_add(joints)
            .saturating_add(self.stops.len())
            .saturating_add(self.springs.len())
            .saturating_add(self.loads.len())
            .max(1);
        let Some(remaining) = self.sample_budget.get().checked_sub(cost) else {
            self.sample_budget.set(0);
            return None;
        };
        self.sample_budget.set(remaining);
        stats::SAMPLES.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        Some(())
    }

    /// Charge `count` samples over `joints` joint rows, one after another as they would be
    /// taken (`None`: the budget ran out on one of them).
    fn charge_many(&self, count: usize, joints: usize) -> Option<()> {
        for _ in 0..count {
            self.charge(joints)?;
        }
        Some(())
    }

    /// Whether a sample at `x` measures exactly what one at `at` does: the two agree, bit
    /// for bit, in every observed coordinate ([`observed_coordinates`]). Every number of a
    /// [`Sample`] but its placements is then the same, bit for bit.
    fn measures_as(&self, x: &[f64], at: &[f64]) -> bool {
        x.len() == at.len()
            && x.len() == self.observed.len()
            && self
                .observed
                .iter()
                .zip(x.iter().zip(at))
                .all(|(&observed, (a, b))| !observed || a.to_bits() == b.to_bits())
    }

    /// The sample at `x` (from `base`), or `at`'s own sample (taken at `at.0` from the same
    /// `base`) when [`Self::measures_as`] says it measures the same numbers: charged to the
    /// sampling budget either way. Only for a sample whose placements are not read (they
    /// are `at`'s), never as the start of [`Self::sample_moved`].
    fn sample_near<'s>(
        &self,
        base: &[Vec<f64>],
        x: &[f64],
        (at, sample): (&[f64], &'s Sample),
    ) -> Option<std::borrow::Cow<'s, Sample>> {
        if self.measures_as(x, at) {
            self.charge(base.len())?;
            // Debug builds check the reuse against the sample it stands for.
            #[cfg(debug_assertions)]
            {
                let budget = self.sample_budget.get();
                self.sample_budget.set(usize::MAX);
                let full = self.sample(base, x);
                self.sample_budget.set(budget);
                debug_assert!(
                    full.is_some_and(|full| same_measure(&full, sample)),
                    "a statics sample reused across unobserved coordinates differs"
                );
            }
            return Some(std::borrow::Cow::Borrowed(sample));
        }
        self.sample(base, x).map(std::borrow::Cow::Owned)
    }

    /// The springs, stops and loads at `placements` (all of them: there are few), and the
    /// whole sample when every value is finite.
    fn measure(
        &self,
        q: &[Vec<f64>],
        constraints: Vec<(StaticsConstraint, f64)>,
        placements: Vec<Option<Transform>>,
        layout: mechanism::ConstraintLayout,
    ) -> Option<Sample> {
        let lengths = self
            .springs
            .iter()
            .map(|s| s.deformation(&placements, q))
            .collect::<Option<Vec<_>>>()?;
        let stops = self
            .stops
            .iter()
            .map(|s| frame_pair(s.sites, &placements))
            .collect::<Option<Vec<_>>>()?;
        let gaps: Vec<_> = stops
            .iter()
            .map(|&[a, b]| AxialGap::between(a, b).length)
            .collect();
        let loads = self
            .loads
            .iter()
            .map(|l| l.site.world(&placements))
            .collect::<Option<Vec<_>>>()?;
        if !constraints
            .iter()
            .map(|(_, v)| *v)
            .chain(lengths.iter().map(|g| g.length))
            .chain(gaps.iter().copied())
            .chain(loads.iter().flat_map(|f| f.trans))
            .all(f64::is_finite)
        {
            return None;
        }
        Some(Sample {
            constraints,
            lengths,
            stops,
            gaps,
            loads,
            placements,
            layout,
        })
    }

    fn expand(&self, base: &[Vec<f64>], x: &[f64]) -> Vec<Vec<f64>> {
        let mut q = base.to_vec();
        for (&(j, c), &v) in self.walk.coordinates.iter().zip(x) {
            if let Some(slot) = q.get_mut(j).and_then(|row| row.get_mut(c)) {
                *slot = v;
            }
        }
        q
    }

    fn difference(&self, base: &[Vec<f64>], x: &[f64], sample: &Sample) -> Option<Linearization> {
        let mut out = Linearization::new(
            x.len(),
            sample.constraints.len(),
            sample.gaps.len(),
            self.loads.len(),
        );
        // Each law supplies the negative derivative of its stored energy.
        // Project that effort onto the coordinates by virtual work.
        let force = self
            .springs
            .iter()
            .zip(&sample.lengths)
            .map(|(s, g)| s.effort(g.length))
            .collect::<Vec<_>>();
        // A coordinate no measured number observes ([`observed_coordinates`]) leaves both
        // of its samples measuring exactly what `sample` does, so every entry of its column
        // computes to the +0 it starts at: `(p - p) / 2h` for a row or a gap, `+0 + ±0` for
        // the work (its terms are `±0` products of finite numbers), a cross product of a
        // frame axis with itself for a load's turn. Such a column is only charged — when the
        // numbers it multiplies are finite, as those identities need.
        let skip_unobserved = force.iter().all(|f| f.is_finite())
            && self.loads.iter().zip(&sample.loads).all(|(load, frame)| {
                load.spec
                    .force
                    .iter()
                    .chain(&load.spec.couple)
                    .chain(frame.rot.iter().flatten())
                    .all(|v| v.is_finite())
            });
        let mut perturbed = x.to_vec();
        let mut q = self.expand(base, x);
        for (j, &v) in x.iter().enumerate() {
            if v + FD == v || v - FD == v {
                return None;
            }
            if skip_unobserved && !self.observed.get(j).copied().unwrap_or(true) {
                self.charge(q.len())?;
                self.charge(q.len())?;
                // Debug builds check that both samples measure what `sample` does.
                #[cfg(debug_assertions)]
                for value in [v + FD, v - FD] {
                    let budget = self.sample_budget.get();
                    self.sample_budget.set(usize::MAX);
                    perturbed[j] = value;
                    let full = self.sample(base, &perturbed);
                    perturbed[j] = v;
                    self.sample_budget.set(budget);
                    debug_assert!(
                        full.is_some_and(|full| same_measure(&full, sample)),
                        "an unobserved statics coordinate {j} changes a measured number"
                    );
                }
                continue;
            }
            // Each column moves one coordinate from `sample` (taken at `x`).
            // (`expand` skips a coordinate without a slot; so does this.)
            let mut moved = |value: f64| {
                *perturbed.get_mut(j)? = value;
                let slot = |q: &mut Vec<Vec<f64>>, value| {
                    if let Some(&(joint, c)) = self.walk.coordinates.get(j) {
                        if let Some(slot) = q.get_mut(joint).and_then(|row| row.get_mut(c)) {
                            *slot = value;
                        }
                    }
                };
                slot(&mut q, value);
                let out = self.sample_moved(sample, &q, &perturbed, j);
                // Debug builds check every incremental column against a full sample.
                #[cfg(debug_assertions)]
                {
                    let budget = self.sample_budget.get();
                    let full = self.sample(base, &perturbed);
                    self.sample_budget.set(budget);
                    let same = match (&out, &full) {
                        (Some(a), Some(b)) => {
                            a.constraints.len() == b.constraints.len()
                                && a.constraints
                                    .iter()
                                    .zip(&b.constraints)
                                    .all(|(x, y)| x.0 == y.0 && x.1.to_bits() == y.1.to_bits())
                                && a.placements == b.placements
                                && a.gaps
                                    .iter()
                                    .zip(&b.gaps)
                                    .all(|(x, y)| x.to_bits() == y.to_bits())
                                && a.lengths
                                    .iter()
                                    .zip(&b.lengths)
                                    .all(|(x, y)| x.length.to_bits() == y.length.to_bits())
                                && a.loads == b.loads
                                && a.stops == b.stops
                        }
                        (None, None) => true,
                        _ => false,
                    };
                    debug_assert!(same, "incremental statics sample differs at coordinate {j}");
                }
                *perturbed.get_mut(j)? = v;
                slot(&mut q, v);
                out
            };
            let plus = moved(v + FD)?;
            let minus = moved(v - FD)?;
            let derivative = |a, b| (a - b) / (2.0 * FD);
            for ((p, m), row) in plus
                .constraints
                .iter()
                .zip(&minus.constraints)
                .zip(&mut out.equality)
            {
                *row.get_mut(j)? = derivative(p.1, m.1);
            }
            for ((&p, &m), row) in plus.gaps.iter().zip(&minus.gaps).zip(&mut out.stops) {
                *row.get_mut(j)? = derivative(p, m);
            }
            let (work, largest) = self.directional_work(&force, &plus, &minus);
            for ((p, m), angular) in plus.loads.iter().zip(&minus.loads).zip(&mut out.angular) {
                *angular.get_mut(j)? = angular_derivative(*p, *m);
            }
            *out.gradient.get_mut(j)? = work;
            out.force_scale = out.force_scale.max(largest);
        }
        out.is_finite().then_some(out)
    }

    fn directional_work(&self, force: &[f64], plus: &Sample, minus: &Sample) -> (f64, f64) {
        let spring_work = plus
            .lengths
            .iter()
            .zip(&minus.lengths)
            .zip(force)
            .map(|((p, m), f)| -f * (p.length - m.length) / (2.0 * FD));
        let load_work =
            plus.loads
                .iter()
                .zip(&minus.loads)
                .zip(&self.loads)
                .map(|((p, m), load)| {
                    let translation = sub(p.trans, m.trans).map(|v| v / (2.0 * FD));
                    -dot(&translation, &load.spec.force)
                        - dot(&angular_derivative(*p, *m), &load.spec.couple)
                });
        spring_work
            .chain(load_work)
            .fold((0.0, 0.0_f64), |(sum, max), work| {
                (sum + work, max.max(work.abs()))
            })
    }
}

/// Whether two samples measure the same numbers, bit for bit (their placements aside).
#[cfg(any(test, debug_assertions))]
fn same_measure(a: &Sample, b: &Sample) -> bool {
    let bits = |t: &Transform| {
        t.rot
            .iter()
            .flatten()
            .chain(&t.trans)
            .map(|v| v.to_bits())
            .collect::<Vec<_>>()
    };
    a.constraints.len() == b.constraints.len()
        && a.constraints
            .iter()
            .zip(&b.constraints)
            .all(|(x, y)| x.0 == y.0 && x.1.to_bits() == y.1.to_bits())
        && a.gaps.len() == b.gaps.len()
        && a.gaps
            .iter()
            .zip(&b.gaps)
            .all(|(x, y)| x.to_bits() == y.to_bits())
        && a.lengths.len() == b.lengths.len()
        && a.lengths.iter().zip(&b.lengths).all(|(x, y)| {
            [x.length, x.lateral, x.tilt]
                .iter()
                .zip([y.length, y.lateral, y.tilt])
                .all(|(u, v)| u.to_bits() == v.to_bits())
        })
        && a.stops.len() == b.stops.len()
        && a.stops
            .iter()
            .zip(&b.stops)
            .all(|(x, y)| x.iter().zip(y).all(|(u, v)| bits(u) == bits(v)))
        && a.loads.len() == b.loads.len()
        && a.loads
            .iter()
            .zip(&b.loads)
            .all(|(u, v)| bits(u) == bits(v))
}

fn sub([a, b, c]: [f64; 3], [x, y, z]: [f64; 3]) -> [f64; 3] {
    [a - x, b - y, c - z]
}

fn cross([a, b, c]: [f64; 3], [x, y, z]: [f64; 3]) -> [f64; 3] {
    [b * z - c * y, c * x - a * z, a * y - b * x]
}

fn angular_derivative(plus: Transform, minus: Transform) -> [f64; 3] {
    let mut out = [0.0; 3];
    for axis in [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]] {
        let w = cross(minus.apply_dir(axis), plus.apply_dir(axis));
        for (v, w) in out.iter_mut().zip(w) {
            *v += w / (4.0 * FD);
        }
    }
    out
}

struct System<'a> {
    rows: Vec<&'a [f64]>,
    constraints: Vec<f64>,
    inequality: Vec<usize>,
    basis: std::borrow::Cow<'a, Basis>,
    multipliers: Vec<f64>,
    balance: Vec<f64>,
    scale: f64,
}

impl<'a> System<'a> {
    fn new(
        sample: &Sample,
        diff: &'a Linearization,
        active: &[bool],
        gradient: &[f64],
        include_unmodeled: bool,
    ) -> Option<Self> {
        let mut rows = Vec::new();
        let mut constraints = Vec::new();
        // The rows before the first one left out are the equality rows'.
        let mut common = None;
        for (k, ((kind, value), row)) in sample.constraints.iter().zip(&diff.equality).enumerate() {
            if include_unmodeled || !matches!(kind, StaticsConstraint::UnmodeledReaction { .. }) {
                rows.push(row.as_slice());
                constraints.push(*value);
            } else {
                common.get_or_insert(k);
            }
        }
        let common = common.unwrap_or(rows.len());
        let mut inequality = Vec::new();
        for (i, ((gap, row), active)) in sample.gaps.iter().zip(&diff.stops).zip(active).enumerate()
        {
            if *active {
                inequality.push(i);
                rows.push(row.as_slice());
                constraints.push(*gap);
            }
        }
        let basis = diff.basis_of(&rows, common);
        let (multipliers, balance) = basis.multipliers(&rows, gradient)?;
        let scale = rows
            .iter()
            .zip(&multipliers)
            .map(|(r, l)| inf_norm(r) * l.abs())
            .fold(1.0_f64.max(diff.force_scale), f64::max);
        if !scale.is_finite() || balance.iter().any(|v| !v.is_finite()) {
            return None;
        }
        Some(Self {
            rows,
            constraints,
            inequality,
            basis,
            multipliers,
            balance,
            scale,
        })
    }

    fn eq_count(&self) -> usize {
        self.rows.len() - self.inequality.len()
    }

    fn stops(&self) -> impl Iterator<Item = (usize, f64)> + '_ {
        self.inequality
            .iter()
            .copied()
            .zip(self.multipliers.iter().copied().skip(self.eq_count()))
    }

    fn merit(&self, scale: f64) -> f64 {
        inf_norm(&self.constraints).max(inf_norm(&self.balance) / scale)
    }

    fn converged(&self, tolerance: f64) -> bool {
        inf_norm(&self.constraints) <= tolerance
            && inf_norm(&self.balance) <= tolerance * self.scale
    }
}

struct Ramp<'a> {
    base: &'a [Vec<f64>],
    seed: &'a [f64],
    fraction: f64,
}

impl Ramp<'_> {
    fn gradient(&self, diff: &Linearization, x: &[f64]) -> Vec<f64> {
        diff.gradient
            .iter()
            .zip(x)
            .zip(self.seed)
            .map(|((&g, x), seed)| self.fraction * g + (1.0 - self.fraction) * (x - seed))
            .collect()
    }
}

impl Model<'_> {
    fn settle(&self, overrides: &[CoordOverride]) -> Result<Equilibrium, Diagnostic> {
        let fail = |why| self.error(why, "E0842");
        let coordinate_count = self.walk.coordinates.len() + self.walk.virtual_count;
        if coordinate_count > MAX_COORDINATES {
            return Err(fail("statics exceeds the bounded dense coordinate budget"));
        }
        let input_pose = mechanism::full_coords(self.design, &[]);
        let initial = self.sample(&input_pose, &[]).ok_or_else(|| {
            self.error(
                "a statics site is disconnected or its frame cannot be placed",
                "E0841",
            )
        })?;
        stats::CONSTRAINTS.store(
            initial.constraints.len() as u64,
            std::sync::atomic::Ordering::Relaxed,
        );
        if initial.constraints.len() + self.walk.virtual_count + self.stops.len() > MAX_CONSTRAINTS
        {
            return Err(fail("statics exceeds the bounded dense constraint budget"));
        }
        let mut pose = mechanism::solve_geometric_pose(self.design, self.graph, overrides);
        if !pose.converged {
            return Err(self.error(
                format!(
                    "the geometric loop does not close (residual {:.3e})",
                    pose.residual
                ),
                "E0842",
            ));
        }
        let base = pose.coords.clone();
        let mut seed: Vec<_> = self
            .walk
            .coordinates
            .iter()
            .map(|&(j, c)| {
                base.get(j)
                    .and_then(|row| row.get(c))
                    .copied()
                    .unwrap_or(0.0)
            })
            .collect();
        seed.resize(coordinate_count, 0.0);
        let mut x = seed.clone();
        for &(j, _, at) in &self.walk.drivers {
            if self
                .design
                .mech_joints
                .get(j)
                .and_then(|joint| joint.range)
                .is_some_and(|(lo, hi)| !(lo..=hi).contains(&at))
            {
                return Err(fail("a prescribed driver is outside its coordinate range"));
            }
        }
        let mut active = vec![false; self.stops.len()];
        let sample = self
            .sample(&base, &x)
            .ok_or_else(|| fail("the closed seed pose could not be evaluated"))?;
        let seed_diff = self
            .difference(&base, &x, &sample)
            .ok_or_else(|| fail("the closed seed derivatives could not be evaluated"))?;
        let seed_x = x.clone();
        self.check_couples(&seed_diff, &sample)?;
        let equality_rank = seed_diff.equality_basis().rank();

        // Start from the closed modeled pose, then transfer its numerical
        // anchoring energy to the physical loads. Retry a failed increment at
        // half size, always from the last successful continuation point.
        // If the seed already balances the physical loads without activating
        // a stop, its pose stays constant throughout the load ramp. The
        // anchor gradient there is zero, and its stiffness adds a positive
        // term to the full-load stiffness checked by finish().
        let seed_in_range = self
            .outside_range(&assembly::walk_with(self.design, self.graph, &base).0)
            .is_none();
        let seed_balanced = sample.gaps.iter().all(|gap| *gap >= -1e-8)
            && System::new(&sample, &seed_diff, &active, &seed_diff.gradient, true).is_some_and(
                |system| {
                    // A closed equilibrium outside the allowed travel gets a
                    // range diagnostic at its actual pose. Clamping before
                    // testing balance would break closure and hide that cause.
                    system.converged(if seed_in_range { 1e-8 } else { GAP_TOL })
                },
            );
        if !seed_balanced {
            self.clamp_ranges(&mut x, false);
        }
        let mut fraction: f64 = if seed_balanced { 1.0 } else { 0.0 };
        let mut step = 0.25_f64;
        let mut range_blocker = None;
        for _ in 0..MAX_CONTINUATION {
            if fraction == 1.0 {
                break;
            }
            let next = (fraction + step).min(1.0);
            let ramp = Ramp {
                base: &base,
                seed: &seed,
                fraction: next,
            };
            let mut trial = x.clone();
            let mut contacts = active.clone();
            if self.newton(&ramp, &mut trial, &mut contacts).is_none() {
                step /= 2.0;
                continue;
            }
            if let Some(d) = self.flexure_range_limit(&trial) {
                range_blocker = Some((next, d));
                step /= 2.0;
                continue;
            }
            let coordinates = self.expand(&base, &trial);
            let placed = assembly::walk_with(self.design, self.graph, &coordinates).0;
            if self.outside_range(&placed).is_some() {
                step /= 2.0;
                continue;
            }
            x = trial;
            active = contacts;
            fraction = next;
            if range_blocker
                .as_ref()
                .is_some_and(|(blocked, _)| fraction >= *blocked)
            {
                range_blocker = None;
            }
            let sample = self
                .sample(&base, &x)
                .ok_or_else(|| fail("the continuation pose could not be evaluated"))?;
            let diff = self
                .difference(&base, &x, &sample)
                .ok_or_else(|| fail("the continuation derivatives could not be evaluated"))?;
            if diff.equality_basis().rank() != equality_rank {
                return Err(self.error(
                    "the loop or driver Jacobian changes rank along the settled branch",
                    "E0843",
                ));
            }
            if fraction == 1.0 {
                break;
            }
            let gradient = ramp.gradient(&diff, &x);
            let system = System::new(&sample, &diff, &active, &gradient, true)
                .ok_or_else(|| fail("the continuation force balance could not be evaluated"))?;
            let tangent = critical_tangent(&diff, &system);
            if !tangent.is_empty() {
                let reduced = self
                    .reduced_hessian(&ramp, (&x, &sample), &system, &tangent)
                    .ok_or_else(|| fail("the continuation stiffness could not be evaluated"))?;
                if numeric::semidefinite_null(&reduced).is_none_or(|modes| !modes.is_empty()) {
                    return Err(self.error(
                        "the continuation encounters an unstable or bifurcating branch",
                        "E0843",
                    ));
                }
            }
            step = (step * 2.0).min(0.25);
        }
        if fraction < 1.0 {
            if let Some((_, d)) = range_blocker {
                return Err(d);
            }
            return Err(self.error(format!(
                "bounded equilibrium continuation stopped at {:.4}% load after {MAX_CONTINUATION} steps",
                100.0 * fraction,
            ), "E0842"));
        }

        // A driver is assigned exactly. Virtual motions only test the seated
        // reactions and cannot change the exported pose.
        for (&(j, c), value) in self.walk.coordinates.iter().zip(&mut x) {
            if let Some((_, _, at)) = self
                .walk
                .drivers
                .iter()
                .find(|&&(dj, dc, _)| (dj, dc) == (j, c))
            {
                *value = *at;
            }
        }
        for value in x.iter_mut().skip(self.walk.coordinates.len()) {
            *value = 0.0;
        }
        let ramp = Ramp {
            base: &base,
            seed: &seed,
            fraction: 1.0,
        };
        // A seed that balances already is the settled pose: its evaluation is reused.
        let seed_at = (seed_x.len() == x.len()
            && seed_x
                .iter()
                .zip(&x)
                .all(|(a, b)| a.to_bits() == b.to_bits()))
        .then_some((&sample, &seed_diff));
        let report = self.finish(&ramp, &x, &active, seed_at)?;
        let coords = self.expand(&base, &x);
        let solved = assembly::walk_with(self.design, self.graph, &coords).0;
        if !self.walk.closes(&solved.placements) {
            return Err(fail(
                "the settled pose fails the geometric loop closure tolerances",
            ));
        }
        let same_frames = self
            .walk
            .placements(self.design, &coords, &[])
            .iter()
            .zip(&solved.placements)
            .all(|(a, b)| match (a, b) {
                (Some(a), Some(b)) => {
                    inf_norm(&sub(a.trans, b.trans)) <= GAP_TOL
                        && a.rot
                            .iter()
                            .zip(b.rot)
                            .all(|(x, y)| inf_norm(&sub(*x, y)) <= GAP_TOL)
                }
                (None, None) => true,
                _ => false,
            });
        if !same_frames {
            return Err(self.error(
                "the statics walk disagrees with assembly placement",
                "E0841",
            ));
        }
        if let Some(d) = self.outside_range(&solved) {
            return Err(Diagnostic::error(
                format!(
                    "no equilibrium within the coordinate range; it supplies no reaction: {}",
                    d.message
                ),
                d.span,
            )
            .with_code("E0842"));
        }
        pose.coords = coords;
        pose.residual = report.residuals.closure;
        Ok(Equilibrium {
            pose,
            solved,
            stops: report.stops,
            drivers: report.drivers,
            stability: report.stability,
            critical: report.critical,
            neutral_members: report.neutral_members,
            residuals: report.residuals,
            loaded_flexure_drives: report.loaded_flexure_drives,
        })
    }

    fn outside_range(&self, solved: &SolveResult) -> Option<Diagnostic> {
        mechanism::range_diagnostics(self.design, self.graph, solved)
            .into_iter()
            .find(|d| d.code.as_deref() == Some("E0777"))
    }

    fn flexure_range_limit(&self, x: &[f64]) -> Option<Diagnostic> {
        self.walk.coordinates.iter().zip(x).find_map(|(&(joint, component), &q)| {
            let j = self.design.mech_joints.get(joint)?;
            let (lo, hi) = j.range?;
            (component == 0
                && matches!(j.kind, MechKind::Flexure { .. })
                && (q < lo - 1e-7 || q > hi + 1e-7))
                .then(|| Diagnostic::error(
                    format!(
                        "the living-hinge equilibrium reaches its range limit as load increases ({:.6}° is outside {:.6}° .. {:.6}°). The range supplies no reaction",
                        q.to_degrees(), lo.to_degrees(), hi.to_degrees()
                    ),
                    j.span,
                ).with_code("E0777"))
        })
    }

    fn clamp_ranges(&self, x: &mut [f64], probe_flexures: bool) {
        for (&(joint, component), v) in self.walk.coordinates.iter().zip(x) {
            if component != 0 {
                continue;
            }
            let Some(spec) = self.design.mech_joints.get(joint) else {
                continue;
            };
            let Some((mut lo, mut hi)) = spec.range else {
                continue;
            };
            if probe_flexures
                && matches!(spec.kind, MechKind::Flexure { .. })
                && !self
                    .walk
                    .drivers
                    .iter()
                    .any(|&(j, c, _)| (j, c) == (joint, component))
            {
                // Probe beyond the declared range to distinguish a converged
                // out-of-range equilibrium from a failed solve. Keep the
                // trial angles well inside the unwrapped frame convention.
                hi = 2.0 * crate::spring::flexure::ANGLE_LIMIT;
                lo = -hi;
            }
            *v = v.max(lo).min(hi);
        }
    }

    fn newton(&self, ramp: &Ramp<'_>, x: &mut Vec<f64>, active: &mut [bool]) -> Option<()> {
        let mut damping = 1e-8_f64;
        for _ in 0..MAX_NEWTON {
            let sample = self.sample(ramp.base, x)?;
            let diff = self.difference(ramp.base, x, &sample)?;
            let gradient = ramp.gradient(&diff, x);
            let system = System::new(&sample, &diff, active, &gradient, true)?;
            if let Some(new_contact) = most_violated(&sample.gaps, active) {
                *active.get_mut(new_contact)? = true;
                continue;
            }
            let tolerance = 1e-8;
            // Do not release a contact until its gap equation is satisfied.
            if inf_norm(&system.constraints) <= GAP_TOL {
                let negative = system
                    .stops()
                    .filter(|(_, l)| *l < -tolerance * system.scale)
                    .min_by(|a, b| a.1.total_cmp(&b.1).then(a.0.cmp(&b.0)));
                if let Some((stop, _)) = negative {
                    *active.get_mut(stop)? = false;
                    continue;
                }
            }
            if system.converged(tolerance) {
                return Some(());
            }
            let free = system.basis.null(x.len());
            let mut step = system
                .basis
                .correction(&system.rows, &system.constraints, x.len())?;
            if !free.is_empty() {
                let mut reduced =
                    self.reduced_hessian(ramp, (x.as_slice(), &sample), &system, &free)?;
                let scale = reduced.iter().map(|r| inf_norm(r)).fold(1.0_f64, f64::max);
                let shifted_gradient =
                    self.hessian_product(ramp, (x.as_slice(), &sample), &system, &free, &step)?;
                let rhs: Vec<_> = free
                    .iter()
                    .zip(shifted_gradient)
                    .map(|(axis, shift)| -dot(axis, &system.balance) - shift)
                    .collect();
                for (i, row) in reduced.iter_mut().enumerate() {
                    *row.get_mut(i)? += damping * scale;
                }
                let flat = reduced.into_iter().flatten().collect::<Vec<_>>();
                let Some(delta) = mechanism::solve_dense(&flat, &rhs, free.len()) else {
                    damping *= 10.0;
                    continue;
                };
                for (axis, d) in free.iter().zip(delta) {
                    add_scaled(&mut step, axis, d);
                }
            }
            let previous = system.merit(system.scale);
            let accepted = (0..=MAX_BACKTRACKS).find_map(|k| {
                let mut trial = x.clone();
                add_scaled(&mut trial, &step, 0.5_f64.powi(k));
                self.clamp_ranges(&mut trial, true);
                let next = self.sample(ramp.base, &trial)?;
                let df = self.difference(ramp.base, &trial, &next)?;
                let gradient = ramp.gradient(&df, &trial);
                let mut contacts = active.to_vec();
                // A step clipped at a range endpoint can also arrive at a
                // physical stop. Its gap, rather than the range, adds the row.
                let predicted = sample
                    .gaps
                    .iter()
                    .zip(&diff.stops)
                    .zip(&next.gaps)
                    .map(|((&g, row), &next)| {
                        if next <= 1e-8 {
                            next.min(g + dot(row, &step))
                        } else {
                            next
                        }
                    })
                    .collect::<Vec<_>>();
                if let Some(i) = most_violated(&predicted, active) {
                    *contacts.get_mut(i)? = true;
                }
                let merit =
                    System::new(&next, &df, &contacts, &gradient, true)?.merit(system.scale);
                (merit < previous).then_some((trial, contacts))
            });
            if let Some((trial, contacts)) = accepted {
                *x = trial;
                active.copy_from_slice(&contacts);
                damping = (damping / 10.0).max(1e-8);
            } else if damping < 1e8 {
                damping *= 10.0;
            } else {
                // A finite-difference noise floor may prevent the tighter
                // iteration target. Acceptance still requires the physical residuals.
                return system.converged(EQUILIBRIUM_TOL).then_some(());
            }
        }
        None
    }

    /// Differentiate the Lagrangian gradient along one direction. Closed
    /// loops can leave only a few free modes among many coordinates. `at` is the sample at
    /// `x`: a probe that measures what it does reuses it ([`Self::sample_near`]).
    fn hessian_product(
        &self,
        ramp: &Ramp<'_>,
        (x, at): (&[f64], &Sample),
        system: &System<'_>,
        axes: &[Vec<f64>],
        direction: &[f64],
    ) -> Option<Vec<f64>> {
        let length = dot(direction, direction).sqrt();
        if length == 0.0 {
            return Some(vec![0.0; axes.len()]);
        }
        let projected_gradient = |q: &[f64]| -> Option<Vec<f64>> {
            let sample = self.sample_near(ramp.base, q, (x, at))?;
            let force: Vec<_> = self
                .springs
                .iter()
                .zip(&sample.lengths)
                .map(|(s, g)| s.effort(g.length))
                .collect();
            let displacement: Vec<_> = q
                .iter()
                .zip(ramp.seed)
                .map(|(value, seed)| value - seed)
                .collect();
            axes.iter()
                .map(|axis| {
                    let mut probe = q.to_vec();
                    add_scaled(&mut probe, axis, FD);
                    let plus = self.sample_near(ramp.base, &probe, (q, &sample))?;
                    probe.copy_from_slice(q);
                    add_scaled(&mut probe, axis, -FD);
                    let minus = self.sample_near(ramp.base, &probe, (q, &sample))?;
                    let equality = plus
                        .constraints
                        .iter()
                        .zip(&minus.constraints)
                        .map(|(p, m)| p.1 - m.1);
                    let stops = system
                        .inequality
                        .iter()
                        .map(|&i| plus.gaps[i] - minus.gaps[i]);
                    let reaction = equality
                        .chain(stops)
                        .zip(&system.multipliers)
                        .map(|(d, multiplier)| d * multiplier / (2.0 * FD))
                        .sum::<f64>();
                    let (work, _) = self.directional_work(&force, &plus, &minus);
                    Some(
                        ramp.fraction * work + (1.0 - ramp.fraction) * dot(&displacement, axis)
                            - reaction,
                    )
                })
                .collect()
        };
        let mut trial = x.to_vec();
        let step = HESSIAN_FD / length;
        add_scaled(&mut trial, direction, step);
        let plus = projected_gradient(&trial)?;
        trial.copy_from_slice(x);
        add_scaled(&mut trial, direction, -step);
        let minus = projected_gradient(&trial)?;
        Some(
            plus.into_iter()
                .zip(minus)
                .map(|(p, m)| (p - m) / (2.0 * step))
                .collect(),
        )
    }

    /// `at` is the sample at `x` (see [`Self::hessian_product`]).
    fn reduced_hessian(
        &self,
        ramp: &Ramp<'_>,
        (x, at): (&[f64], &Sample),
        system: &System<'_>,
        axes: &[Vec<f64>],
    ) -> Option<Vec<Vec<f64>>> {
        let columns = self.parallel(
            axes.iter().collect(),
            |model, axis| model.hessian_product(ramp, (x, at), system, axes, axis),
            Option::is_none,
        );
        if columns.len() < axes.len() {
            return None;
        }
        let mut out = columns.into_iter().collect::<Option<Vec<Vec<f64>>>>()?;
        numeric::symmetrize(&mut out);
        out.iter().flatten().all(|v| v.is_finite()).then_some(out)
    }

    fn check_couples(&self, diff: &Linearization, sample: &Sample) -> Result<(), Diagnostic> {
        if self.loads.iter().all(|load| load.spec.couple == [0.0; 3]) {
            return Ok(());
        }
        // Release drivers for this test: even a prescribed rotation can have a
        // holding torque. Geometric closure may limit a spatial tree to one axis.
        let rows: Vec<_> = sample
            .constraints
            .iter()
            .zip(&diff.equality)
            .filter(|((kind, _), _)| !matches!(kind, StaticsConstraint::Driver { .. }))
            .map(|(_, r)| r.as_slice())
            .collect();
        let common = sample
            .constraints
            .iter()
            .position(|(kind, _)| matches!(kind, StaticsConstraint::Driver { .. }))
            .unwrap_or(rows.len());
        let free = diff.basis_of(&rows, common).null(diff.gradient.len());
        for (load, angular) in self.loads.iter().zip(&diff.angular) {
            if load.spec.couple == [0.0; 3] {
                continue;
            }
            let mut directions = free
                .iter()
                .map(|axis| {
                    let mut turn = [0.0; 3];
                    for (w, &v) in angular.iter().zip(axis) {
                        add_scaled(&mut turn, w, v);
                    }
                    turn
                })
                .filter(|w| dot(w, w) > RANK_TOL * RANK_TOL);
            if let Some(axis) = directions.next() {
                if directions.any(|other| {
                    dot(&cross(axis, other), &cross(axis, other))
                        > RANK_TOL * RANK_TOL * dot(&axis, &axis) * dot(&other, &other)
                }) {
                    return Err(at_frames(
                        self.design,
                        load.spec.span,
                        &[load.spec.site],
                        "a dead couple must act on a single coaxial rotation",
                        "E0841",
                    ));
                }
            }
        }
        Ok(())
    }
}

fn most_violated(gaps: &[f64], active: &[bool]) -> Option<usize> {
    gaps.iter()
        .zip(active)
        .enumerate()
        .filter(|(_, (g, a))| !**a && **g < -1e-8)
        .min_by(|(i, (a, _)), (j, (b, _))| a.total_cmp(b).then(i.cmp(j)))
        .map(|(i, _)| i)
}

fn critical_tangent(diff: &Linearization, system: &System<'_>) -> Vec<Vec<f64>> {
    let strong_rows: Vec<_> = diff
        .equality
        .iter()
        .map(Vec::as_slice)
        .chain(
            system
                .stops()
                .filter(|(_, l)| *l > EQUILIBRIUM_TOL * system.scale)
                .filter_map(|(i, _)| diff.stops.get(i).map(Vec::as_slice)),
        )
        .collect();
    diff.basis_of(&strong_rows, diff.equality.len())
        .null(diff.gradient.len())
}

struct Report {
    stops: Vec<StopState>,
    drivers: Vec<DriverEffort>,
    stability: Stability,
    critical: usize,
    neutral_members: Vec<usize>,
    residuals: Residuals,
    loaded_flexure_drives: Vec<usize>,
}

impl Model<'_> {
    /// `seed`: the sample and difference already taken at exactly `x` (from `ramp.base`),
    /// whose couples were checked — the same numbers this evaluation would produce, so only
    /// charged again.
    fn finish(
        &self,
        ramp: &Ramp<'_>,
        x: &[f64],
        active: &[bool],
        seed: Option<(&Sample, &Linearization)>,
    ) -> Result<Report, Diagnostic> {
        let fail = |why| self.error(why, "E0842");
        let evaluated;
        let (sample, diff) = match seed {
            Some(at) => {
                self.charge(ramp.base.len())
                    .ok_or_else(|| fail("the settled pose could not be evaluated"))?;
                self.charge_many(2 * x.len(), ramp.base.len())
                    .ok_or_else(|| fail("the settled derivatives could not be evaluated"))?;
                // Debug builds check the reuse against the evaluation it stands for.
                #[cfg(debug_assertions)]
                {
                    let budget = self.sample_budget.get();
                    self.sample_budget.set(usize::MAX);
                    let s = self.sample(ramp.base, x);
                    let d = s.as_ref().and_then(|s| self.difference(ramp.base, x, s));
                    self.sample_budget.set(budget);
                    debug_assert!(
                        s.is_some_and(|s| same_measure(&s, at.0))
                            && d.is_some_and(|d| d.same_bits(at.1)),
                        "the settled pose's reused evaluation differs"
                    );
                }
                at
            }
            None => {
                let sample = self
                    .sample(ramp.base, x)
                    .ok_or_else(|| fail("the settled pose could not be evaluated"))?;
                let diff = self
                    .difference(ramp.base, x, &sample)
                    .ok_or_else(|| fail("the settled derivatives could not be evaluated"))?;
                self.check_couples(&diff, &sample)?;
                evaluated = (sample, diff);
                (&evaluated.0, &evaluated.1)
            }
        };

        // Include all touching contacts for identifiability, even if the
        // working set found a valid equilibrium with a subset carrying force.
        let touching: Vec<_> = sample.gaps.iter().map(|g| g.abs() <= GAP_TOL).collect();
        let working: Vec<_> = touching
            .iter()
            .zip(active)
            .map(|(&touch, &active)| touch && active)
            .collect();
        let system = System::new(sample, diff, &working, &diff.gradient, true)
            .ok_or_else(|| fail("the settled force balance could not be evaluated"))?;
        let all = System::new(sample, diff, &touching, &diff.gradient, true)
            .ok_or_else(|| fail("the settled contact rank could not be evaluated"))?;
        let tolerance = EQUILIBRIUM_TOL * system.scale;
        let closure = sample
            .constraints
            .iter()
            .fold(0.0_f64, |m, (_, v)| m.max(v.abs()));
        let penetration = sample.gaps.iter().fold(0.0_f64, |m, g| m.max(-g));
        let residuals = Residuals {
            closure,
            penetration,
            complementarity: system
                .stops()
                .filter_map(|(i, l)| sample.gaps.get(i).map(|g| (g * l).abs()))
                .fold(0.0_f64, f64::max),
            force_balance: inf_norm(&system.balance),
            balance_tolerance: tolerance,
        };
        if closure > GAP_TOL
            || penetration > GAP_TOL
            || residuals.force_balance > tolerance
            || system.stops().any(|(i, l)| {
                l < -tolerance
                    || sample
                        .gaps
                        .get(i)
                        .is_some_and(|g| (g * l).abs() > GAP_TOL * l.abs().max(1.0))
            })
        {
            return Err(self.error(format!(
                "equilibrium residuals exceed tolerance (closure {closure:.3e}, penetration {penetration:.3e} mm, projected balance {:.3e} with limit {tolerance:.3e})",
                residuals.force_balance,
            ), "E0842"));
        }

        self.check_seated_reactions(sample, diff, &working, &system)?;

        let (stability, critical, neutral_members) =
            self.stability(ramp, x, sample, diff, &system)?;
        let mut stops = Vec::new();
        for (i, (((s, &frames), &gap), &active)) in self
            .stops
            .iter()
            .zip(&sample.stops)
            .zip(&sample.gaps)
            .zip(&touching)
            .enumerate()
        {
            let [a, b] = frames;
            let tilt = AxialGap::between(a, b).tilt;
            if active && tilt > 0.1_f64.to_radians() {
                return Err(at_frames(self.design, s.spec.span, &[s.spec.support, s.spec.hit],
                    format!("active stop normals differ by {:.6}° at gap {gap:.6} mm; require agreement within 0.1°", tilt.to_degrees()), "E0841"));
            }
            let reported = system
                .stops()
                .find_map(|(k, l)| (k == i).then_some(l.max(0.0)))
                .unwrap_or(0.0);
            let row = all
                .inequality
                .iter()
                .position(|&k| k == i)
                .map(|p| p + all.eq_count());
            let unique = row.is_some_and(|r| all.basis.unique(&all.rows, r));
            let bounds = if active {
                self.axial_bounds(ramp, x, sample, &touching, i, unique)
                    .unwrap_or(ReactionBounds {
                        lower: 0.0,
                        upper: None,
                    })
            } else {
                ReactionBounds {
                    lower: 0.0,
                    upper: Some(0.0),
                }
            };
            let reaction = if !active || unique {
                Effort::Unique(reported)
            } else {
                Effort::Indeterminate
            };
            stops.push(StopState {
                site: s.id,
                members: s.sites.map(|s| s.member),
                frames,
                gap,
                active,
                reaction,
                bounds,
            });
        }
        let drivers = sample
            .constraints
            .iter()
            .enumerate()
            .filter_map(|(i, (kind, _))| {
                let StaticsConstraint::Driver { joint, component } = *kind else {
                    return None;
                };
                let rotational = self.design.mech_joints.get(joint)?.kind.is_angular();
                let effort = if all.basis.unique(&all.rows, i) {
                    Effort::Unique(*system.multipliers.get(i)?)
                } else {
                    Effort::Indeterminate
                };
                Some(DriverEffort {
                    joint,
                    component,
                    rotational,
                    effort,
                })
            })
            .collect();

        let loaded_flexure_drives = self
            .walk
            .coordinates
            .iter()
            .enumerate()
            .filter_map(|(i, &(joint, component))| {
                let spec = self.design.mech_joints.get(joint)?;
                (component == 0
                    && spec.at.is_some()
                    && matches!(spec.kind, MechKind::Flexure { .. })
                    && self.loads.iter().zip(&diff.angular).any(|(load, turns)| {
                        (load.spec.force != [0.0; 3] || load.spec.couple != [0.0; 3])
                            && turns.get(i).is_some_and(|turn| inf_norm(turn) > RANK_TOL)
                    }))
                .then_some(joint)
            })
            .collect();
        Ok(Report {
            stops,
            drivers,
            stability,
            critical,
            neutral_members,
            residuals,
            loaded_flexure_drives,
        })
    }

    fn check_seated_reactions(
        &self,
        sample: &Sample,
        diff: &Linearization,
        working: &[bool],
        system: &System<'_>,
    ) -> Result<(), Diagnostic> {
        if !sample.constraints.iter().any(|(kind, _)| {
            matches!(
                kind,
                StaticsConstraint::NestLift { .. } | StaticsConstraint::UnmodeledReaction { .. }
            )
        }) {
            return Ok(());
        }
        // A seated solve is admissible only if the required reactions can be
        // carried without the omitted contact loads and without any nest pulling.
        let supported = System::new(sample, diff, working, &diff.gradient, false)
            .ok_or_else(|| self.error("could not isolate the seated contact reactions", "E0841"))?;
        // A large force elsewhere in the graph cannot justify an unsupported
        // moment or tensile contact reaction on this member.
        let tolerance = EQUILIBRIUM_TOL;
        if inf_norm(&supported.balance) > tolerance
            || supported.stops().any(|(_, l)| l < -tolerance)
        {
            let connector =
                sample
                    .constraints
                    .iter()
                    .zip(&system.multipliers)
                    .find_map(|((kind, _), l)| match kind {
                        StaticsConstraint::UnmodeledReaction { connector }
                            if l.abs() > tolerance =>
                        {
                            self.design.connectors.get(*connector)
                        }
                        _ => None,
                    });
            let message = match connector.map(|c| c.kind) {
                Some(ConnectorKind::Rest { .. }) =>
                    "a legacy rest would carry a normal reaction or tipping moment. Use a rail or pivot and spring_stop for this load path",
                Some(ConnectorKind::Nested) =>
                    "a form-fit nest would need to resist spin through unverified contact",
                Some(ConnectorKind::Slide { .. }) =>
                    "a round slide would need to resist spin about its guide",
                Some(ConnectorKind::Dovetail { .. }) =>
                    "a dovetail would need to carry load along its free withdrawal direction",
                Some(ConnectorKind::Bolted { .. } | ConnectorKind::BoltedWithWasher { .. }) =>
                    "a bolted joint would need to resist free motion about its axis",
                _ => "the seated equilibrium needs an unsupported connector reaction",
            };
            return Err(
                Diagnostic::error(message, connector.map_or(self.span, |c| c.span))
                    .with_code("E0841")
                    .with_label(Label::new(self.span, "statics declared here")),
            );
        }
        let supported_rows = sample
            .constraints
            .iter()
            .filter(|(kind, _)| !matches!(kind, StaticsConstraint::UnmodeledReaction { .. }));
        for ((kind, _), &reaction) in supported_rows.zip(&supported.multipliers) {
            if let StaticsConstraint::NestLift { connector } = *kind {
                if reaction < -tolerance {
                    let span = self
                        .design
                        .connectors
                        .get(connector)
                        .map_or(self.span, |c| c.span);
                    return Err(Diagnostic::error(
                        "could not balance the seated form-fit nest without tension along its lift direction",
                        span,
                    ).with_code("E0841").with_label(Label::new(self.span, "statics declared here")));
                }
            }
        }
        Ok(())
    }

    fn stability(
        &self,
        ramp: &Ramp<'_>,
        x: &[f64],
        base_sample: &Sample,
        diff: &Linearization,
        system: &System<'_>,
    ) -> Result<(Stability, usize, Vec<usize>), Diagnostic> {
        let ambiguous = |why| self.error(why, "E0843");
        // Positive reaction gives positive first variation for a separating
        // direction. The remaining critical space needs positive curvature.
        // Include weak contacts only for the unilateral feasibility tests.
        let tangent = critical_tangent(diff, system);
        if tangent.is_empty() {
            return Ok((Stability::StrictMinimum, 0, Vec::new()));
        }
        self.check_branch_rank(ramp, (x, base_sample, diff), &tangent, system)?;
        let reduced = self
            .reduced_hessian(ramp, (x, base_sample), system, &tangent)
            .ok_or_else(|| {
                ambiguous("could not determine the second variation at the settled pose")
            })?;
        let null = numeric::semidefinite_null(&reduced).ok_or_else(|| {
            ambiguous(
                "the settled pose has negative second variation in its critical tangent space",
            )
        })?;
        let mut modes = Vec::new();
        for v in null {
            let mut direction = vec![0.0; x.len()];
            for (axis, d) in tangent.iter().zip(v) {
                add_scaled(&mut direction, axis, d);
            }
            modes.push(direction);
        }

        // Test neutral modes individually and in combination. A geometric
        // null direction that couples to a spring at higher order is also
        // ambiguous. We keep neutral coordinates only in directions whose
        // local spring, stop, and load observations are invariant.
        let displacement: Vec<_> = x.iter().zip(ramp.seed).map(|(x, seed)| x - seed).collect();
        // The checks in order (each mode's drift, the mode, then its sums and differences
        // with every later mode), run in parallel and judged up to the first failure.
        enum Neutral<'m> {
            Drift(&'m [f64]),
            Mode(std::borrow::Cow<'m, [f64]>),
        }
        let mut checks = Vec::new();
        for (i, mode) in modes.iter().enumerate() {
            checks.push(Neutral::Drift(mode));
            checks.push(Neutral::Mode(std::borrow::Cow::Borrowed(mode)));
            for other in modes.iter().skip(i + 1) {
                let mut combination = mode.clone();
                add_scaled(&mut combination, other, 1.0);
                checks.push(Neutral::Mode(std::borrow::Cow::Owned(combination.clone())));
                add_scaled(&mut combination, other, -2.0);
                checks.push(Neutral::Mode(std::borrow::Cow::Owned(combination)));
            }
        }
        let count = checks.len();
        let results = self.parallel(
            checks,
            |model, check| match check {
                Neutral::Drift(mode) => (dot(&displacement, mode).abs() > GAP_TOL)
                    .then(|| {
                        model.error(
                            "a neutral mode drifted from its modeled coordinate",
                            "E0843",
                        )
                    })
                    .map_or(Ok(()), Err),
                Neutral::Mode(direction) => model.check_neutral(ramp, x, base_sample, &direction),
            },
            Result::is_err,
        );
        if let Some(Err(d)) = results.iter().find(|r| r.is_err()) {
            return Err(d.clone());
        }
        if results.len() < count {
            // The budget ran out in a neutral check: it cannot be shown invariant.
            return Err(self.error("a neutral direction changes a spring, stop, load, or closure; prescribe the driver or add a restoring load path", "E0843"));
        }
        if modes.is_empty() {
            Ok((Stability::StrictMinimum, tangent.len(), Vec::new()))
        } else {
            let mut moved: Vec<usize> = modes
                .iter()
                .flat_map(|mode| {
                    mode.iter()
                        .enumerate()
                        .filter(|(_, v)| v.abs() > RANK_TOL)
                        .flat_map(|(i, _)| self.walk.moved_by(i))
                })
                .collect();
            moved.sort_unstable();
            moved.dedup();
            Ok((
                Stability::DecoupledNeutral { modes: modes.len() },
                tangent.len(),
                moved,
            ))
        }
    }

    /// `at`: the sample and difference at `x`.
    fn check_branch_rank(
        &self,
        ramp: &Ramp<'_>,
        (x, at_sample, at_diff): (&[f64], &Sample, &Linearization),
        tangent: &[Vec<f64>],
        system: &System<'_>,
    ) -> Result<(), Diagnostic> {
        let rank_error = || {
            self.error(
                "could not resolve a constant-rank constraint branch near the settled pose",
                "E0843",
            )
        };
        let probe_rank = |model: &Model<'_>, trial: &mut [f64]| -> Option<usize> {
            // Differentiate only the equilibrium's current equality rows and
            // positively loaded contacts. A stop transition is not a loop rank change.
            for iteration in 0..4 {
                // A start that measures what `x` does, with every coordinate passing the
                // difference's step test, has `x`'s sample and difference: a column is a
                // function of the measured numbers alone ([`Self::measures_as`]).
                let evaluated;
                let (s, d) = if iteration == 0
                    && model.measures_as(trial, x)
                    && trial.iter().all(|&v| v + FD != v && v - FD != v)
                {
                    model.charge(ramp.base.len())?;
                    model.charge_many(2 * trial.len(), ramp.base.len())?;
                    // Debug builds check the reuse against the evaluation it stands for.
                    #[cfg(debug_assertions)]
                    {
                        let budget = model.sample_budget.get();
                        model.sample_budget.set(usize::MAX);
                        let s = model.sample(ramp.base, trial);
                        let d = s
                            .as_ref()
                            .and_then(|s| model.difference(ramp.base, trial, s));
                        model.sample_budget.set(budget);
                        debug_assert!(
                            s.is_some_and(|s| same_measure(&s, at_sample))
                                && d.is_some_and(|d| d.same_bits(at_diff)),
                            "a branch probe's reused evaluation differs"
                        );
                    }
                    (at_sample, at_diff)
                } else {
                    let s = model.sample(ramp.base, trial)?;
                    let d = model.difference(ramp.base, trial, &s)?;
                    evaluated = (s, d);
                    (&evaluated.0, &evaluated.1)
                };
                let rows = d
                    .equality
                    .iter()
                    .map(Vec::as_slice)
                    .chain(
                        system
                            .stops()
                            .filter(|(_, l)| *l > EQUILIBRIUM_TOL * system.scale)
                            .filter_map(|(i, _)| d.stops.get(i).map(Vec::as_slice)),
                    )
                    .collect::<Vec<_>>();
                let residuals = s
                    .constraints
                    .iter()
                    .map(|(_, v)| *v)
                    .chain(
                        system
                            .stops()
                            .filter(|(_, l)| *l > EQUILIBRIUM_TOL * system.scale)
                            .filter_map(|(i, _)| s.gaps.get(i).copied()),
                    )
                    .collect::<Vec<_>>();
                let basis = d.basis_of(&rows, d.equality.len());
                if inf_norm(&residuals) <= 1e-10 {
                    return Some(basis.rank());
                }
                let correction = basis.correction(&rows, &residuals, trial.len())?;
                add_scaled(trial, &correction, 1.0);
            }
            None
        };
        let expected = x.len() - tangent.len();
        let probes: Vec<Vec<f64>> = tangent
            .iter()
            .flat_map(|axis| {
                [-0.01, 0.01].map(|step| {
                    let mut trial = x.to_vec();
                    add_scaled(&mut trial, axis, step);
                    trial
                })
            })
            .collect();
        let count = probes.len();
        // A probe is a function of its start's observed coordinates (its samples measure
        // nothing else: [`Self::measures_as`]) as long as every unobserved one passes the
        // difference's step test — a correction moves an unobserved coordinate by `+0` at
        // most (its Jacobian column is zero, so is every basis axis there), or makes it NaN
        // with the observed ones. Probes along directions only unobserved coordinates take
        // (a part set down on a `rest`, turned or slid) are the same computation: run once.
        let ranks = self.parallel_by_key(
            probes,
            |trial| {
                let unobserved_ok = trial.len() == self.observed.len()
                    && trial
                        .iter()
                        .zip(self.observed)
                        .all(|(&v, &observed)| observed || (v + FD != v && v - FD != v));
                let key: Vec<u64> = trial
                    .iter()
                    .enumerate()
                    .filter(|&(i, _)| !unobserved_ok || self.observed.get(i) == Some(&true))
                    .map(|(_, v)| v.to_bits())
                    .collect();
                (unobserved_ok, key)
            },
            |model, mut trial| probe_rank(model, &mut trial),
            |rank| *rank != Some(expected),
        );
        if ranks.len() < count || ranks.iter().any(|r| *r != Some(expected)) {
            return Err(rank_error());
        }
        Ok(())
    }

    fn check_neutral(
        &self,
        ramp: &Ramp<'_>,
        x: &[f64],
        base: &Sample,
        mode: &[f64],
    ) -> Result<(), Diagnostic> {
        let ambiguous = || {
            self.error("a neutral direction changes a spring, stop, load, or closure; prescribe the driver or add a restoring load path", "E0843")
        };
        for step in [-0.1, -0.01, 0.01, 0.1] {
            let mut q = x.to_vec();
            add_scaled(&mut q, mode, step);
            let trial = self
                .sample_near(ramp.base, &q, (x, base))
                .ok_or_else(ambiguous)?;
            let changed_scalar =
                |a: f64, b: f64| (a - b).abs() > 1e-8 * (a.abs().max(b.abs()).max(1.0));
            let closure_changed = base
                .constraints
                .iter()
                .zip(&trial.constraints)
                .any(|((_, v), (_, w))| changed_scalar(*v, *w));
            let gaps_changed = base
                .gaps
                .iter()
                .zip(&trial.gaps)
                .any(|(&g, &h)| changed_scalar(g, h));
            let springs_changed = base.lengths.iter().zip(&trial.lengths).any(|(g, h)| {
                changed_scalar(g.length, h.length)
                    || changed_scalar(g.lateral, h.lateral)
                    || changed_scalar(g.tilt, h.tilt)
            });
            let work_changed =
                base.loads
                    .iter()
                    .zip(&trial.loads)
                    .zip(&self.loads)
                    .any(|((a, b), l)| {
                        let motion = sub(b.trans, a.trans);
                        let turn = angular_derivative(*b, *a).map(|v| 2.0 * FD * v);
                        dot(&motion, &l.spec.force).abs() > 1e-8
                            || dot(&turn, &l.spec.couple).abs() > 1e-8
                    });
            if closure_changed || gaps_changed || springs_changed || work_changed {
                return Err(ambiguous());
            }
        }
        Ok(())
    }

    /// The one-coordinate prismatic case is affine in the placements and
    /// stop gaps. The spring law is monotone and piecewise linear. Bound the
    /// scalar balance over the contact residual's positional uncertainty.
    fn axial_bounds(
        &self,
        ramp: &Ramp<'_>,
        x: &[f64],
        sample: &Sample,
        touching: &[bool],
        i: usize,
        unique: bool,
    ) -> Option<ReactionBounds> {
        let [(joint, 0)] = self.walk.coordinates.as_slice() else {
            return None;
        };
        let q = x.first()?;
        if sample.constraints.len() != self.walk.virtual_count
            || !self
                .design
                .mech_joints
                .get(*joint)
                .is_some_and(|j| matches!(j.kind, MechKind::Rail | MechKind::Slide))
        {
            return None;
        }
        let sample_at = |travel| {
            let mut probe = vec![0.0; x.len()];
            *probe.first_mut()? = travel;
            self.sample(ramp.base, &probe)
        };
        let a = sample_at(0.0)?;
        let b = sample_at(1.0)?;
        let slopes: Vec<_> = a.gaps.iter().zip(&b.gaps).map(|(p, q)| q - p).collect();
        let slope = *slopes.get(i)?;
        // A near-zero projection or a cancellation between opposed contacts
        // cannot establish a finite upper bound for a redundant reaction.
        if slope.abs() < 0.1
            || slopes
                .iter()
                .zip(touching)
                .any(|(&other, &active)| active && other * slope <= 0.0)
        {
            return None;
        }
        let scale = a
            .stops
            .iter()
            .chain(&b.stops)
            .flatten()
            .map(|f| inf_norm(&f.trans))
            .chain(a.lengths.iter().chain(&b.lengths).map(|g| g.length.abs()))
            .chain(a.loads.iter().chain(&b.loads).map(|f| inf_norm(&f.trans)))
            .fold(1.0_f64, f64::max);
        let roundoff = 128.0 * f64::EPSILON * scale;
        if roundoff >= 1e-7 {
            return None;
        }
        let dq = (GAP_TOL + sample.gaps.get(i)?.abs() + roundoff) / (slope.abs() - roundoff);
        let a_lo = sample_at(q - dq)?;
        let a_hi = sample_at(q + dq)?;
        let mut lower = 0.0;
        let mut upper = 0.0;
        for ((((at0, at1), lo), hi), s) in a
            .lengths
            .iter()
            .zip(&b.lengths)
            .zip(&a_lo.lengths)
            .zip(&a_hi.lengths)
            .zip(&self.springs)
        {
            let dlen = (at1.length - at0.length) / slope;
            // The analytic certification currently assumes a compression coil
            // and its affine axial force along the entire uncertainty interval.
            let SpringKind::Compression(coil) = s.kind else {
                return None;
            };
            let f_lo = coil.force(lo.length).max(0.0);
            let f_hi = coil.force(hi.length).max(0.0);
            let (lt, ht) = (-dlen * f_lo, -dlen * f_hi);
            let error =
                roundoff * (coil.rate() + f_lo.max(f_hi)) * (2.0 + dlen.abs()) / slope.abs();
            lower += lt.min(ht) - error;
            upper += lt.max(ht) + error;
        }
        for ((at0, at1), l) in a.loads.iter().zip(&b.loads).zip(&self.loads) {
            let term = -dot(&sub(at1.trans, at0.trans), &l.spec.force) / slope;
            let error = roundoff * (term.abs() + l.spec.force.iter().map(|f| f.abs()).sum::<f64>())
                / slope.abs();
            lower += term - error;
            upper += term + error;
        }
        let upper = upper.max(0.0);
        let lower = if unique { lower.max(0.0) } else { 0.0 };
        (lower.is_finite() && upper.is_finite()).then_some(ReactionBounds {
            lower,
            upper: Some(upper),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::assembly::build_graph_for;

    thread_local! {
        /// Settle with every coordinate observed — none of the shortcuts an unobserved one
        /// allows — as the reference those shortcuts must reproduce bit for bit.
        pub(super) static OBSERVE_ALL: Cell<bool> = const { Cell::new(false) };
        /// How many coordinates the last model built on this thread left unobserved.
        pub(super) static UNOBSERVED: Cell<usize> = const { Cell::new(0) };
    }

    const PLUNGER: &str = include_str!("../tests/fixtures/spring_statics_plunger.datum");

    /// The plunger with a block set down on its base: the rest's three coordinates (its
    /// slide and turn on the base) move a part no spring, stop, load or loop reads.
    fn plunger_with_resting_block() -> (Design, AssemblyGraph) {
        let source = PLUNGER.replace(
            "return assembly(base, moving, cap);",
            "let shelf = move(box(1mm, 1mm, 1mm), 2mm, 2mm, 4mm);
             let block = box(4mm, 4mm, 3mm);
             rest(provide(base.shelf, Seat { d: 1mm }, shelf), provide(block.foot, Seat { d: 1mm }, block));
             return assembly(base, moving, cap, block);",
        );
        let report = crate::pipeline::compile(&source);
        assert!(!report.has_errors(), "{:?}", report.diagnostics);
        let design = report.design.unwrap();
        let graph = build_graph_for(&design, report.emits[0].shape.unwrap());
        (design, graph)
    }

    /// The settle's every number, `-0` included.
    fn bits(result: &Result<Option<Equilibrium>, Diagnostic>) -> String {
        format!("{result:?}")
    }

    #[test]
    fn unobserved_coordinates_settle_bit_for_bit_as_observed_ones() {
        let (design, graph) = plunger_with_resting_block();
        let rail = design
            .mech_joints
            .iter()
            .position(|j| j.kind == MechKind::Rail)
            .unwrap();
        for overrides in [vec![], vec![(rail, 0, 2.5)], vec![(rail, 0, 6.0)]] {
            let fast = solve(&design, &graph, &overrides);
            assert_eq!(UNOBSERVED.with(Cell::get), 3);
            OBSERVE_ALL.with(|o| o.set(true));
            let reference = solve(&design, &graph, &overrides);
            OBSERVE_ALL.with(|o| o.set(false));
            assert_eq!(bits(&fast), bits(&reference));
            let settled = fast.unwrap().unwrap();
            assert!(matches!(
                settled.stability,
                Stability::DecoupledNeutral { modes } if modes >= 3
            ));
        }
    }
}
