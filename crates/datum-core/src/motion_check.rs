//! The MOTION CHECK: a mechanism is swept over every declared range, and no two parts may
//! collide anywhere along it, nor may a joint leave its range.
//!
//! ## What is swept
//!
//! Every RANGED joint coordinate (a `slide` / `rail`, a `pivot` with `lo, hi`) is a
//! motion the design declares. Each is swept over its range with the loop solver
//! ([`crate::mechanism::solve_pose`]) placing every other part at every sample. A ranged
//! joint that moves WITH an earlier one (the second and third slide of a yoke on three
//! legs) is covered by that sweep and not swept again. The other ranged joints stay at
//! their pose. Several INDEPENDENT motions are each swept with the others at their pose;
//! their combinations are not (the report says so). A FREE (unranged) pivot is never swept
//! on its own: one a sweep turns (driven through a loop) is checked with that sweep; one no
//! sweep turns is listed ([`MotionReport::unswept_free`], a note each).
//! A `panel_mount(hole, part, nut)`'s NUT is swept with its panel: the panel's body is the
//! panel with its nuts (a nut that cannot be placed leaves the panel's pairs INDETERMINATE).
//!
//! ## Samples
//!
//! The samples start evenly spaced and are refined until no part moves more than
//! [`MOTION_STEP_MM`] between two neighbours (measured on the corners of its box), at most
//! [`MAX_SAMPLES`] of them. Along a PATH they start at most 45° of its turning apart
//! ([`initial_samples`]): a path that turns further can bring the carriage back to where it was
//! (whole laps of a loop, an open path that traces one circle again and again), and samples a
//! lap apart would see nothing move (a range that turns too often for that within the cap is
//! INDETERMINATE, never a pass). At every sample every ranged joint is checked against its range
//! (`E0777`). A long motion can reach the cap with steps still above [`MOTION_STEP_MM`]: such
//! an interval is COARSE for a pair one of whose members moves more than the step across it.
//!
//! ## Pairs
//!
//! Only pairs whose relative pose CHANGES are checked (two parts screwed together never
//! are). A pair whose boxes never come near over the whole sweep is proven clear without
//! the kernel.
//!
//! For the rest, the larger body is held still in its own frame and the smaller one is
//! placed at every sample. With collision meshes ([`crate::collide`]) every pair's samples are
//! judged on the meshes, all pairs in parallel (the separation is the meshes' distance, a
//! contact within the band reads `0`), and only a sample the meshes leave undecided — or a
//! collision, to report its measured volume — goes to the kernel. Without meshes the larger
//! body is clipped to the space the smaller one sweeps through it (so a threaded yoke is cut
//! down to one fork) and every sample is measured by the kernel. Each sample gives a FINITE
//! lower bound on the separation (the boxes' gap when they are apart, the meshes' distance
//! — capped —, the kernel's) and a proven bound on the common volume (`0` when apart).
//!
//! What a body does BETWEEN two samples is bounded from a measured pose inside the interval,
//! never from its two end poses alone (a linkage can reverse between them and come back, or
//! carry a body round a circle without turning it): every interval's midpoint is solved, and
//! the travel across the interval is the path through it stretched by its excess over the
//! ends' screw motion ([`interval_travel`]) — or, where the midpoint does not lie on one
//! motion with the ends, unknown (the interval is halved). Along a PATH no three poses bound it:
//! a ripple in step with the samples shows them all at one phase. A pair that moves past each
//! other as the path runs (the parts rigid with a `rail_along`'s track and those with its
//! carriage, the pinions a `rack_drive` rolls) is bounded by the path itself: its length and all it
//! turns through on the interval ([`along`]). What a loop or a spring ties to a path has only
//! the poses, and is INDETERMINATE where the path bends to and fro between two samples of the
//! sweep. An interval is CERTIFIED clear
//! when its two ends' bounds together exceed that travel, or when no pose in it can gain more
//! common volume than the allowance leaves (a pose within `δ` of one sharing `v` mm³ shares
//! at most `v + 2·δ·A`, `A` the moving body's surface within `δ` of the other: a pair parting
//! from a contact, the interval halved towards it). An interval neither covers is HALVED for
//! that pair (a new pose solved and measured) — at most [`SUBDIVISION_DEPTH`] times,
//! [`SUBDIVISION_BUDGET`] new samples a pair. An interval whose two ends both TOUCH (a
//! carriage riding its guide, a shoulder resting on its support) is not halved — finer
//! samples touch as well — but SPLIT at the plane the two rest on each other in
//! ([`split_contacts`]): clear when the moving body is certified clear of the still one's part
//! above the plane, and its own part below the plane of the still one (a narrow stop on the
//! guide is above it, and found):
//!
//! - **PASS (certified):** every interval certified, so no contact can hide in between.
//! - **FAIL:** a sample — or a new one between two — overlaps (`E0779`, naming both parts
//!   and the driver value).
//! - **INDETERMINATE:** a sample could not be measured, an interval is left uncertified at
//!   the subdivision's bound (a coarse sweep at its sample cap, a motion the samples do not
//!   resolve, a clearance below the travel) or a contact is not proven to stay one between
//!   two samples — or a member of a moving pair could not be built, boxed or placed at its
//!   build pose (the stub backend boxes nothing): its pairs are never dropped, each moving
//!   one reads INDETERMINATE, naming the member. Never a pass on the samples alone.
//!
//! ## Settled motion
//!
//! With spring statics every sample is a settled equilibrium (the model caches each settle:
//! the samples, their midpoints, the spring and statics checks ask for the same driver values).
//! A settled branch has no certified travel bound in general — a stop can engage, a free
//! coordinate the springs decide can run off between samples — and its moving pairs are
//! left INDETERMINATE. Unless it is the KINEMATIC branch at every sample and midpoint: no
//! `spring_stop`, and every direction its constraints leave free a decoupled neutral mode
//! ([`crate::spring_statics::Equilibrium::kinematic`]). Every other coordinate is then fixed
//! by the loops and the driver, and the sweep certifies it as it certifies any loop.
//!
//! Generic over [`GeometryBackend`]; deterministic (`Vec`s, fixed orders).

use crate::assembly::{AssemblyGraph, Transform};
use crate::discharge::Status;
use crate::geom::{
    lower_with_placements_with_warnings, placement_of, BBox, GeometryBackend, Handle,
};
use crate::ir::{Design, MechKind};

/// The largest displacement (mm) of any part between two neighbouring samples.
pub const MOTION_STEP_MM: f64 = 0.25;
/// The most samples one sweep may take (a bound, never a hang).
pub const MAX_SAMPLES: usize = 400;
/// Overlap above this (mm³) at a sample is a collision.
pub const MOTION_ALLOWANCE_MM3: f64 = 1.0e-2;

mod along;
mod springs;
mod statics;
#[cfg(test)]
pub(crate) use along::tests::{a_run_is_bounded, MACHINE};
pub(crate) use along::Side;
use along::{PathSweep, PathTravel};
pub use springs::SpringRange;
pub use statics::StaticsRange;

/// One pair's verdict over one sweep.
#[derive(Clone, Debug, PartialEq)]
pub struct PairMotion {
    pub a: usize,
    pub b: usize,
    pub status: Status,
    /// Whether the clearance is certified between the samples (not only at them).
    pub certified: bool,
    /// The smallest separation seen (mm), when measured.
    pub min_separation: Option<f64>,
    /// The driver value of the first collision.
    pub at: Option<f64>,
    pub detail: String,
}

/// One swept motion.
#[derive(Clone, Debug, PartialEq)]
pub struct Sweep {
    /// The driving joint (index into [`Design::mech_joints`]).
    pub joint: usize,
    pub lo: f64,
    pub hi: f64,
    /// The joints that moved with it (solved), including itself.
    pub moved_with: Vec<usize>,
    pub samples: usize,
    pub pairs: Vec<PairMotion>,
    /// `(joint, driver value, its coordinate)` for a ranged joint pushed out of range.
    pub out_of_range: Vec<(usize, f64, f64)>,
    /// The samples at which the loops did not close (driver values).
    pub unsolved: Vec<f64>,
    /// Bounds for each applicable spring, in stable site order.
    pub springs: Vec<SpringRange>,
    pub statics: Vec<StaticsRange>,
    /// Localized spring failures and unmeasured intervals for this driver.
    pub spring_diagnostics: Vec<crate::diag::Diagnostic>,
}

impl Sweep {
    pub fn status(&self) -> Status {
        let mut st = Status::Pass;
        if !self.out_of_range.is_empty() || !self.unsolved.is_empty() {
            return Status::Fail;
        }
        for p in &self.pairs {
            match p.status {
                Status::Fail => return Status::Fail,
                Status::Indeterminate => st = Status::Indeterminate,
                Status::Pass => {}
            }
        }
        crate::joint::worst(st, crate::spring_pose::status(&self.spring_diagnostics))
    }
}

/// The whole motion check.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MotionReport {
    pub sweeps: Vec<Sweep>,
    /// Several independent motions: each was swept with the others at their pose.
    pub independent: usize,
    /// Free (unranged) pivots that NO sweep turns — their angle is the same at every
    /// sample of every sweep (a pivot a loop drives with the swept joint, a link pivot
    /// of a swept yoke, is not one): their turn is not checked. Joint indices, ascending.
    pub unswept_free: Vec<usize>,
    /// A failure that prevented the check (geometry could not be built).
    pub error: Option<String>,
    /// Spring checks that could not be assigned to a ranged driver.
    pub spring_diagnostics: Vec<crate::diag::Diagnostic>,
    pub statics: crate::spring_statics::StaticsProof,
}

impl MotionReport {
    pub fn status(&self) -> Status {
        if self.error.is_some() {
            return Status::Indeterminate;
        }
        let mut st = crate::joint::worst(
            self.statics.status(),
            crate::spring_pose::status(&self.spring_diagnostics),
        );
        for s in &self.sweeps {
            match s.status() {
                Status::Fail => return Status::Fail,
                Status::Indeterminate => st = Status::Indeterminate,
                Status::Pass => {}
            }
        }
        st
    }
}

/// The placements of every member at the driver overrides (`None` when a loop does not
/// close there).
fn placements_at(
    design: &Design,
    graph: &AssemblyGraph,
    overrides: &[crate::mechanism::CoordOverride],
) -> (Option<Vec<Option<Transform>>>, crate::assembly::SolveResult) {
    let sol = crate::mechanism::solve_pose(design, graph, overrides);
    let (solved, _) = crate::assembly::walk_with(design, graph, &sol.coords);
    let ok = sol.converged;
    (ok.then(|| solved.placements.clone()), solved)
}

/// The most the frame of a PATH may turn (rad) between two starting samples of a sweep along it
/// ([`initial_samples`]): an eighth of a whole turn.
const SAMPLE_TURN: f64 = std::f64::consts::FRAC_PI_4;

/// The samples a sweep of joint `j` over `[lo, hi]` (in either order) starts from: 17 evenly
/// spaced — and along a path (a `rail_along`) as many more, spread by its turning, as it takes
/// for its frame to TURN THROUGH at most [`SAMPLE_TURN`] between two ([`Rail::turning`]: every
/// bend and bank on the way, whether or not the frame comes back).
///
/// A path can bring its carriage back to where it was: whole laps of a loop, an open path that
/// traces one circle again and again. Samples one such stretch apart would see nothing move,
/// would never be refined and every pair would be skipped as never moving. To come back it must
/// turn: over a stretch that turns less than `SAMPLE_TURN` the tangent stays within that angle
/// of its start, so the frame gets at least `cos` of it of the way along (0.7 of the coordinate's
/// travel) — two such samples always show the motion between them. Every other joint moves
/// evenly with its coordinate (a pivot's range is at most one turn: 16 samples a turn).
///
/// With the why when that needs more than [`MAX_SAMPLES`] samples: the samples are then
/// [`MAX_SAMPLES`] even ones and the sweep cannot be certified on them (the caller leaves it
/// INDETERMINATE, never a pass).
///
/// [`Rail::turning`]: crate::path_frame::Rail::turning
fn initial_samples(design: &Design, j: usize, (lo, hi): (f64, f64)) -> (Vec<f64>, Option<String>) {
    let even = |intervals: usize| -> Vec<f64> {
        (0..=intervals)
            .map(|i| lo + (hi - lo) * i as f64 / intervals as f64)
            .collect()
    };
    let start = even(16);
    let spec = match design.mech_joints.get(j).map(|m| m.kind) {
        Some(MechKind::PathRail { rail }) => design.path_rails.get(rail),
        _ => None,
    };
    let Some(spec) = spec else {
        return (start, None);
    };
    let turning = |a: f64, b: f64| {
        spec.frames
            .0
            .turning(spec.shown(a), spec.shown(b))
            .unwrap_or(f64::INFINITY)
    };
    // How many pieces each starting interval is cut into.
    let pieces: Vec<f64> = start
        .windows(2)
        .map(|w| (turning(w[0], w[1]) / SAMPLE_TURN - 1e-9).ceil().max(1.0))
        .collect();
    let need = pieces.iter().sum::<f64>();
    if !need.is_finite() || need >= MAX_SAMPLES as f64 {
        return (
            even(MAX_SAMPLES - 1),
            Some(format!(
                "the path from s = {:.4}mm to {:.4}mm turns through {:.2} whole turns: samples at \
                 most {:.0}° of its turning apart would take more than {MAX_SAMPLES}, and a path \
                 that turns further can come back to one pose between two samples, so the motion \
                 between the samples is not resolved; left indeterminate, not reported clear",
                spec.shown(lo),
                spec.shown(hi),
                turning(lo, hi) / std::f64::consts::TAU,
                SAMPLE_TURN.to_degrees(),
            )),
        );
    }
    let mut out = vec![lo];
    for (w, n) in start.windows(2).zip(&pieces) {
        let whole = turning(w[0], w[1]);
        for k in 1..*n as usize {
            // Where the frame has turned through `k / n` of the interval's turning.
            let want = whole * k as f64 / n;
            let (mut a, mut b) = (w[0], w[1]);
            for _ in 0..60 {
                let m = 0.5 * (a + b);
                if turning(w[0], m) < want {
                    a = m;
                } else {
                    b = m;
                }
            }
            out.push(b);
        }
        out.push(w[1]);
    }
    (out, None)
}

/// A sweep whose samples cannot resolve its motion (`why`: [`initial_samples`]', or what
/// [`PathSweep::unresolved`] found): every passing pair it is `open` for is left INDETERMINATE, and
/// so is the driving joint's own pair when that leaves the whole sweep passing (samples that see
/// one pose may see nothing move). Only where the assembly HOLDS the joint: in another one (the
/// joint of a second emitted assembly) driving it moves nothing.
fn undersampled_sweep(
    design: &Design,
    graph: &AssemblyGraph,
    sweep: &mut Sweep,
    why: &str,
    open: &dyn Fn(usize, usize) -> bool,
) {
    let Some(edge) = graph.edges.iter().find(|e| {
        design
            .connectors
            .get(e.connector)
            .and_then(|c| c.kind.mech_joint())
            == Some(sweep.joint)
    }) else {
        return;
    };
    for p in &mut sweep.pairs {
        if p.status == Status::Pass && open(p.a, p.b) {
            p.status = Status::Indeterminate;
            p.certified = false;
            p.detail = format!("clear at every pose measured; but {why}");
        }
    }
    if sweep.pairs.iter().any(|p| p.status != Status::Pass) {
        return;
    }
    sweep.pairs.push(PairMotion {
        a: edge.a.min(edge.b),
        b: edge.a.max(edge.b),
        status: Status::Indeterminate,
        certified: false,
        min_separation: None,
        at: None,
        detail: why.to_string(),
    });
}

/// The world box of a member's local box `lb` placed at `tf ∘ base⁻¹` (`base` the
/// placement the handle was built at).
pub(crate) fn moved_box(lb: &BBox, m: &Transform) -> BBox {
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for &x in &[lb.min[0], lb.max[0]] {
        for &y in &[lb.min[1], lb.max[1]] {
            for &z in &[lb.min[2], lb.max[2]] {
                let p = m.apply([x, y, z]);
                for k in 0..3 {
                    lo[k] = lo[k].min(p[k]);
                    hi[k] = hi[k].max(p[k]);
                }
            }
        }
    }
    BBox { min: lo, max: hi }
}

/// The largest distance a corner of `b` moves between transforms `m0` and `m1`.
fn corner_travel(b: &BBox, m0: &Transform, m1: &Transform) -> f64 {
    let mut d: f64 = 0.0;
    for &x in &[b.min[0], b.max[0]] {
        for &y in &[b.min[1], b.max[1]] {
            for &z in &[b.min[2], b.max[2]] {
                let p = m0.apply([x, y, z]);
                let q = m1.apply([x, y, z]);
                d = d.max(
                    ((p[0] - q[0]).powi(2) + (p[1] - q[1]).powi(2) + (p[2] - q[2]).powi(2)).sqrt(),
                );
            }
        }
    }
    d
}

fn boxes_apart(a: &BBox, b: &BBox, margin: f64) -> bool {
    (0..3).any(|k| a.min[k] - b.max[k] > margin || b.min[k] - a.max[k] > margin)
}

fn union_box(a: &BBox, b: &BBox) -> BBox {
    BBox {
        min: std::array::from_fn(|k| a.min[k].min(b.min[k])),
        max: std::array::from_fn(|k| a.max[k].max(b.max[k])),
    }
}

/// The verdict of driving one joint over a stretch of its coordinate with only some members
/// present ([`travel_clearance`]).
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct TravelClearance {
    /// Pass: every moving pair of present members certified clear; Fail: a pair collides;
    /// Indeterminate: some pair is not certified.
    pub status: Status,
    /// The first pair that is not clear, if any.
    pub worst: Option<PairMotion>,
    /// Every measured pair (its `at`: the driver value of its first collision, shown).
    pub pairs: Vec<PairMotion>,
    /// The samples taken.
    pub samples: usize,
}

/// How the poses of a run along a joint are found and read ([`travel_clearance`],
/// [`crate::insertion::threading::run_clear`]).
#[derive(Clone, Copy)]
pub(crate) enum RunView<'a> {
    /// The whole mechanism moves, posed by the solver — which moves whichever side of the joint
    /// hangs on the other (the ground and the walk decide). The run is about the two sides'
    /// RELATIVE motion, so it is seen from one of them: this member stands where it does in the
    /// solved pose and everything moves past it.
    Mechanism(usize),
    /// Some parts are out already: no connector of theirs moves anything, and one part leaves
    /// the others, which stand still.
    Leaving(&'a Leaving<'a>),
}

/// The run of one part, with what goes with it, along its `rail_along`'s path past everything
/// else still in ([`crate::insertion::threading`]).
pub(crate) struct Leaving<'a> {
    /// Every member at its place in the solved pose, where its geometry is built.
    pub(crate) base: &'a [Option<Transform>],
    /// ... and where it stands before the run (parts may have been moved aside).
    pub(crate) now: &'a [Option<Transform>],
    /// The placements with the joint at coordinate `u`; `None` where the path has no frame.
    #[allow(clippy::type_complexity)]
    pub(crate) pose: &'a (dyn Fn(f64) -> Option<Vec<Option<Transform>>> + Sync),
    /// The two mate frames of the `rail_along`, its track's and its carriage's, before the run.
    pub(crate) frames: (Transform, Transform),
    /// How each member moves on the run.
    pub(crate) sides: &'a [Side],
    /// The point (world, where `now` has it) a member turns about on the run, if it does.
    pub(crate) turning: &'a [Option<[f64; 3]>],
    /// The bolts, washers and nuts that are in, each on a member it moves with.
    pub(crate) hardware: &'a [Fastener],
}

/// A piece of hardware that rides on the member `owner`, at the solved pose.
pub(crate) struct Fastener {
    pub(crate) name: String,
    pub(crate) owner: usize,
    pub(crate) handle: Handle,
}

impl RunView<'_> {
    /// The placements of the solved pose, where the parts' geometry is built.
    pub(crate) fn base(&self, design: &Design, graph: &AssemblyGraph) -> BasePose {
        match self {
            RunView::Mechanism(_) => {
                let sol = crate::mechanism::solve_pose(design, graph, &[]);
                let (base, _) = crate::assembly::walk_with(design, graph, &sol.coords);
                BasePose {
                    placements: base.placements,
                    coords: sol.coords,
                }
            }
            RunView::Leaving(run) => BasePose {
                placements: run.base.to_vec(),
                coords: Vec::new(),
            },
        }
    }

    /// The placements with joint `j` at coordinate `u`, `base` the solved pose's; `None` where the
    /// mechanism does not close or a member the run is seen from is not placed.
    pub(crate) fn pose(
        &self,
        design: &Design,
        graph: &AssemblyGraph,
        base: &[Option<Transform>],
        (j, u): (usize, f64),
    ) -> Option<Vec<Option<Transform>>> {
        match self {
            RunView::Mechanism(still) => {
                seen_from(*still, base, placements_at(design, graph, &[(j, 0, u)]).0?)
            }
            RunView::Leaving(run) => (run.pose)(u),
        }
    }

    /// The hardware that rides along ([`Leaving::hardware`]).
    pub(crate) fn hardware(&self) -> &[Fastener] {
        match self {
            RunView::Mechanism(_) => &[],
            RunView::Leaving(run) => run.hardware,
        }
    }

    /// The point of its own frame member `k` turns about on the run ([`Leaving::turning`]).
    pub(crate) fn turns_about(&self, k: usize) -> Option<[f64; 3]> {
        match self {
            RunView::Mechanism(_) => None,
            RunView::Leaving(run) => {
                let about = run.turning.get(k).copied().flatten()?;
                Some(run.now.get(k).copied().flatten()?.inverse().apply(about))
            }
        }
    }
}

/// The solved pose of a run ([`RunView::base`]).
pub(crate) struct BasePose {
    pub(crate) placements: Vec<Option<Transform>>,
    /// The joints' coordinates there, where the solver posed it.
    coords: Vec<Vec<f64>>,
}

/// The placements `p` of a pose seen from the member `still` (`base` the solved pose's):
/// `P_s(base) · P_s⁻¹ · P_m`. As they are when `still` has not moved; `None` when it is not placed.
pub(crate) fn seen_from(
    still: usize,
    base: &[Option<Transform>],
    mut p: Vec<Option<Transform>>,
) -> Option<Vec<Option<Transform>>> {
    let home = base.get(still).copied().flatten()?;
    let now = p.get(still).copied().flatten()?;
    if now != home {
        let back = home.compose(&now.inverse());
        for (m, t) in p.iter_mut().enumerate() {
            *t = if m == still {
                Some(home)
            } else {
                t.map(|t| back.compose(&t))
            };
        }
    }
    Some(p)
}

/// Drive joint `j` from coordinate `u0` to `u1` (the other joints at their pose) and
/// certify every pair of `present` members whose relative pose changes, exactly as the
/// motion check certifies a sweep ([`check_pairs`]: samples refined until no present part
/// moves more than [`MOTION_STEP_MM`] between two, every interval certified from its
/// midpoint, contacts split at their plane). What the insertion search uses to thread a
/// `rail_along` carriage in along its path from an end (a coordinate past the range, past
/// the path's end even, where the frame runs straight on), or its track over it. The poses are
/// read as `view` sees them; its hardware is swept as bodies of its own, a collision of one
/// reported as its owner's.
#[allow(clippy::too_many_arguments)]
pub(crate) fn travel_clearance(
    design: &Design,
    graph: &AssemblyGraph,
    backend: &mut impl GeometryBackend,
    j: usize,
    (u0, u1): (f64, f64),
    view: RunView,
    present: &[bool],
    include: &dyn Fn(usize, usize) -> bool,
) -> TravelClearance {
    let indeterminate = |why: String| TravelClearance {
        status: Status::Indeterminate,
        worst: Some(PairMotion {
            a: 0,
            b: 0,
            status: Status::Indeterminate,
            certified: false,
            min_separation: None,
            at: None,
            detail: why,
        }),
        pairs: Vec::new(),
        samples: 0,
    };
    // The members, then the hardware, each piece where its owner is.
    let hardware = view.hardware();
    let owner = |k: usize| {
        k.checked_sub(graph.parts.len())
            .and_then(|i| hardware.get(i))
            .map_or(k, |h| h.owner)
    };
    let n = graph.parts.len() + hardware.len();
    let with_hardware = |mut p: Vec<Option<Transform>>| {
        let own: Vec<_> = (p.len()..n).map(|k| p.get(owner(k)).copied()?).collect();
        p.extend(own);
        p
    };
    let on = |k: usize| present.get(owner(k)).copied().unwrap_or(false);
    let (lowered, untraced) = match lower_with_placements_with_warnings(design, backend) {
        Ok(l) => (l.placements, l.untraced),
        Err(d) => {
            return indeterminate(
                d.first()
                    .map(|d| format!("geometry could not be built: {}", d.message))
                    .unwrap_or_else(|| "geometry could not be built".into()),
            )
        }
    };
    let handles: Vec<Option<Handle>> = graph
        .parts
        .iter()
        .map(|p| placement_of(&lowered, p.shape))
        .chain(hardware.iter().map(|h| Some(h.handle)))
        .collect();
    let base = view.base(design, graph);
    let base_pl = with_hardware(base.placements);
    let world_boxes: Vec<Option<BBox>> = handles
        .iter()
        .enumerate()
        .map(|(m, h)| {
            h.filter(|_| on(m))
                .and_then(|h| backend.measure_bbox(h).ok())
        })
        .collect();
    let local_boxes: Vec<Option<BBox>> = (0..n)
        .map(|m| match (world_boxes[m], base_pl[m]) {
            (Some(b), Some(p)) => Some(moved_box(&b, &p.inverse())),
            _ => None,
        })
        .collect();
    // A pose the mechanism does not close in is `None`.
    let at = |v: f64| {
        view.pose(design, graph, &base_pl, (j, v))
            .map(with_hardware)
    };
    // What the path says of the motion between the samples.
    let path = match view {
        RunView::Leaving(run) => match along::path_rail(design, j) {
            Some(rail) => {
                let aside = |m: usize| {
                    let (now, home) = (run.now.get(owner(m))?.as_ref()?, base_pl.get(m)?.as_ref()?);
                    Some(now.compose(&home.inverse()))
                };
                let boxes: Vec<Option<BBox>> = world_boxes
                    .iter()
                    .enumerate()
                    .map(|(m, b)| Some(moved_box(b.as_ref()?, &aside(m)?)))
                    .collect();
                let sides: Vec<Side> = (0..n)
                    .map(|k| run.sides.get(owner(k)).copied().unwrap_or(Side::Loose))
                    .collect();
                PathSweep::of_run(design, rail, run.frames, &boxes, &sides)
            }
            None => return indeterminate("the joint is no `rail_along`".into()),
        },
        RunView::Mechanism(_) => {
            let held = |k: usize| {
                let m = &design.mech_joints[k];
                m.at.is_some() && m.kind != MechKind::Rest
            };
            PathSweep::of_mechanism(
                design,
                graph,
                (&base_pl, &world_boxes),
                &base.coords,
                j,
                &held,
                crate::spring_statics::requested(design),
            )
        }
    };
    let (mut qs, undersampled) = initial_samples(design, j, (u0, u1));
    if let Some(why) = undersampled {
        return indeterminate(why);
    }
    let mut poses: Vec<Option<Vec<Option<Transform>>>> = {
        use rayon::prelude::*;
        qs.par_iter().map(|&v| at(v)).collect()
    };
    let travel = |a: &Option<Vec<Option<Transform>>>, b: &Option<Vec<Option<Transform>>>| -> f64 {
        let (Some(a), Some(b)) = (a, b) else {
            return 0.0;
        };
        let mut d: f64 = 0.0;
        for m in (0..n).filter(|&m| on(m)) {
            if let (Some(lb), Some(ta), Some(tb)) = (local_boxes[m], a[m], b[m]) {
                d = d.max(corner_travel(&lb, &ta, &tb));
            }
        }
        d
    };
    refine(&mut qs, &mut poses, &at, &|[u0, u1], a, b| {
        let seen = travel(a, b);
        seen + path.unseen(u0, u1, seen)
    });
    if let Some(k) = poses.iter().position(Option::is_none) {
        return indeterminate(format!(
            "the mechanism could not be posed at driver {:.4}",
            crate::mechanism::shown_value(design, j, qs[k])
        ));
    }
    // (A pair whose motion the path does not bound is read off the poses alone.)
    let include = |a: usize, b: usize| on(a) && on(b) && include(owner(a), owner(b));
    let by_poses = (0..n).any(|a| (a + 1..n).any(|b| include(a, b) && !path.bounds(a, b)));
    if by_poses {
        let seen: Vec<_> = poses.iter().map(Option::as_ref).collect();
        if let Some(why) = path.unresolved(&qs, &seen, &local_boxes) {
            return indeterminate(why);
        }
    }
    let pls: Vec<&Vec<Option<Transform>>> = poses.iter().flatten().collect();
    let mut solved_at: std::collections::BTreeMap<u64, Option<Vec<Option<Transform>>>> =
        std::collections::BTreeMap::new();
    {
        use rayon::prelude::*;
        let mids: Vec<(f64, Option<Vec<Option<Transform>>>)> = qs
            .par_windows(2)
            .map(|w| {
                let q = 0.5 * (w[0] + w[1]);
                (q, at(q))
            })
            .collect();
        solved_at.extend(mids.into_iter().map(|(q, p)| (q.to_bits(), p)));
    }
    let mut pose_at = |q: f64| {
        solved_at
            .entry(q.to_bits())
            .or_insert_with(|| at(q))
            .clone()
    };
    let nuts = PanelNuts {
        trouble: vec![None; n],
        carried: vec![false; n],
    };
    let mut names = crate::assembly::member_display_names(design, graph);
    names.extend(hardware.iter().map(|h| h.name.clone()));
    let mut pairs = check_pairs(
        backend,
        &handles,
        &world_boxes,
        &local_boxes,
        &base_pl,
        &pls,
        &qs,
        &names,
        &nuts,
        &untraced,
        &mut pose_at,
        &path,
        crate::mechanism::shown_value(design, j, 0.0),
        &include,
    );
    for p in &mut pairs {
        (p.a, p.b) = (owner(p.a), owner(p.b));
    }
    let status = pairs
        .iter()
        .fold(Status::Pass, |st, p| crate::joint::worst(st, p.status));
    let worst = pairs
        .iter()
        .find(|p| p.status == Status::Fail)
        .or_else(|| pairs.iter().find(|p| p.status != Status::Pass))
        .cloned();
    TravelClearance {
        status,
        worst,
        pairs,
        samples: qs.len(),
    }
}

/// Run the motion check on `design` (the assembly CHECK VIEW) — see the module docs.
pub fn check_motion(
    design: &Design,
    graph: &AssemblyGraph,
    backend: &mut impl GeometryBackend,
) -> MotionReport {
    check_motion_in_view(design, design, graph, backend)
}

/// Use the check view for legacy rigid pairs and finished members for the
/// spring bearing and guide geometry.
pub fn check_motion_in_view(
    design: &Design,
    actual: &Design,
    graph: &AssemblyGraph,
    backend: &mut impl GeometryBackend,
) -> MotionReport {
    check_motion_on_lanes::<crate::geom::StubBackend>(design, actual, graph, backend, None)
}

/// The stack of the motion check's side lane (virtual memory, committed only as touched):
/// it lowers the design, which recurses over the design's shape tree as on the compile
/// thread.
const SIDE_LANE_STACK_BYTES: usize = 256 * 1024 * 1024;

/// [`check_motion_in_view`] with its SPRING HALF on a side lane of its own when `side` is
/// given (`side` makes that lane's kernel backend, on the lane's thread).
///
/// A sweep has two halves. The RIGID half — the samples, their midpoints and every moving
/// pair — runs on `backend`, on this thread. The SPRING half — the spring scene, and for
/// every sweep its spring checks and its statics bounds — reads nothing of the rigid half
/// but the finished statics model and each sweep's samples (and the pure poses between
/// them), and the rigid half reads nothing of it until the sweeps are merged at the end
/// (the scene's bounded motion and the settled branch decide which passing pairs keep their
/// pass). So with a side lane the spring half runs beside the rigid one: started once this
/// thread has lowered the views (a cold run's side lane then reads them back from the
/// geometry cache instead of building them again), it lowers the spring view on its own
/// backend, builds the scene while this thread measures the finished statics, and takes
/// each sweep's samples as this thread solves them — this thread meanwhile measures the
/// sweep's pairs, and goes on to the next sweep.
///
/// The report is the same either way, number for number: without a side lane every step
/// runs on `backend` in the order of [`check_motion_in_view`]'s reference sequence; with
/// one, each half is a deterministic function of its inputs — the spring half's poses are
/// solved by the same pure solves (the model's settles are shared), and what a fresh backend
/// lowers, measures and memoizes is exactly what a backend shared with the rigid half would —
/// and the halves are merged in sweep order. Only the profile lines (and the wall time)
/// differ. A side lane that cannot be started leaves its half to this thread; a panic on it
/// is raised here.
pub fn check_motion_on_lanes<S: GeometryBackend>(
    design: &Design,
    actual: &Design,
    graph: &AssemblyGraph,
    backend: &mut impl GeometryBackend,
    side: Option<&(dyn Fn() -> S + Sync)>,
) -> MotionReport {
    let t_fn = crate::profile::Stamp::now();
    let mut report = MotionReport::default();
    let wants_statics = crate::spring_statics::requested(actual);
    if graph.parts.is_empty()
        || (!wants_statics
            && (graph.parts.len() < 2
                || (design.mech_joints.is_empty() && design.spring_sites.is_empty())))
    {
        return report;
    }
    let n = graph.parts.len();
    // The ranged joints, in joint order (rests and free pivots have no range).
    let mut scoped = Vec::new();
    if !actual.spring_sites.is_empty() || wants_statics {
        scoped.resize(design.mech_joints.len(), false);
        for j in graph
            .edges
            .iter()
            .filter_map(|e| design.connectors.get(e.connector)?.kind.mech_joint())
        {
            if let Some(present) = scoped.get_mut(j) {
                *present = true;
            }
        }
    }
    let in_scope = |j| scoped.is_empty() || scoped.get(j).copied().unwrap_or(false);
    let mut ranged: Vec<usize> = (0..design.mech_joints.len())
        .filter(|&j| {
            in_scope(j)
                && design.mech_joints[j].range.is_some()
                && design.mech_joints[j].kind != MechKind::Rest
        })
        .collect();
    report.unswept_free = (0..design.mech_joints.len())
        .filter(|&j| {
            in_scope(j)
                && design.mech_joints[j].kind == MechKind::Pivot
                && design.mech_joints[j].range.is_none()
        })
        .collect();
    // The build pose (the handles are lowered there).
    let base_sol = crate::mechanism::solve_pose(design, graph, &[]);
    let (base_solved, _) = crate::assembly::walk_with(design, graph, &base_sol.coords);
    let base_values = crate::mechanism::joint_values(design, graph, &base_solved);
    if crate::ride_assembly::profiling() {
        eprintln!(
            "[assembly-profile]   motion: the build pose: {}",
            t_fn.report()
        );
    }
    // A screwed part the view could not turn (W0771) stands at its modeled angle: none of
    // its moving pairs passes on it (folded in at the end).
    let (lowered, untraced) = match lower_with_placements_with_warnings(design, backend) {
        Ok(l) => (l.placements, l.untraced),
        Err(d) => {
            report.error = Some(
                d.first()
                    .map(|d| format!("geometry could not be built: {}", d.message))
                    .unwrap_or_else(|| "geometry could not be built".into()),
            );
            return report;
        }
    };
    let mut handles: Vec<Option<Handle>> = graph
        .parts
        .iter()
        .map(|p| placement_of(&lowered, p.shape))
        .collect();
    if crate::ride_assembly::profiling() {
        eprintln!(
            "[assembly-profile]   motion: the check view lowered: {}",
            t_fn.report()
        );
    }
    let spring_handles = if actual.spring_sites.is_empty() && !wants_statics {
        Vec::new()
    } else if design.check_view && !std::ptr::eq(design, actual) {
        let lowered = lower_with_placements_with_warnings(actual, backend).ok();
        graph
            .parts
            .iter()
            .map(|p| {
                lowered
                    .as_ref()
                    .and_then(|l| placement_of(&l.placements, p.shape))
            })
            .collect()
    } else {
        handles.clone()
    };
    note_motion("the geometry", t_fn);
    // The finished statics model, once measured: read by the side lane's sweeps as well.
    let finished_cell: std::sync::OnceLock<Option<FinishedStatics>> = std::sync::OnceLock::new();
    let base_solved = &base_solved;
    std::thread::scope(|scope| {
        // The spring half's lane: only where there are springs (a scene to build) and a
        // motion to sweep beside it.
        let lane = side
            .filter(|_| !actual.spring_sites.is_empty() && !ranged.is_empty())
            .and_then(|make| {
                let (plans, inbox) = std::sync::mpsc::channel::<SweepPlan>();
                let lane = SideLane {
                    design,
                    actual,
                    graph,
                    base: base_solved,
                    ranged: ranged.clone(),
                    finished: &finished_cell,
                    answers: backend.geom_memo().map(|memo| memo.answers()),
                };
                std::thread::Builder::new()
                    .name("datum-motion-springs".into())
                    .stack_size(SIDE_LANE_STACK_BYTES)
                    .spawn_scoped(scope, move || {
                        // On a rayon pool of its own: the half's parallel batches are never
                        // queued behind the rigid half's (rayon's workers take a job injected
                        // from outside their pool only once no worker has stealable work).
                        let run = move || lane.run(inbox, &mut make());
                        match rayon::ThreadPoolBuilder::new()
                            .num_threads(rayon::current_num_threads())
                            .stack_size(SIDE_LANE_STACK_BYTES)
                            .thread_name(|i| format!("datum-motion-springs-{i}"))
                            .build()
                        {
                            Ok(pool) => pool.install(run),
                            Err(_) => run(),
                        }
                    })
                    .ok()
                    .map(|joined| (plans, joined))
            });
        let t_sub = crate::profile::Stamp::now();
        let finished = if wants_statics {
            let (finished, proof) = crate::spring_statics::FinishedStatics::measure(
                actual,
                graph,
                base_solved,
                &spring_handles,
                backend,
            );
            report.statics = proof;
            if report.statics.status() != Status::Pass {
                return report;
            }
            finished
        } else {
            None
        };
        let finished: Option<&FinishedStatics> = finished_cell.get_or_init(|| finished).as_ref();
        if finished.is_some() {
            // A passive range limits an equilibrium coordinate. It is not a driver
            // and must never be imposed during a sweep.
            ranged.retain(|&j| {
                design
                    .mech_joints
                    .get(j)
                    .is_some_and(|j| j.at.is_some() || matches!(j.kind, MechKind::Flexure { .. }))
            });
            if ranged.is_empty()
                && report
                    .statics
                    .equilibrium
                    .as_ref()
                    .is_some_and(|e| e.stability != crate::spring_statics::Stability::StrictMinimum)
            {
                report
                    .spring_diagnostics
                    .push(crate::spring_statics::proof_location(
                        actual,
                        graph,
                        "a neutral statics mode has no certified motion bound",
                        "W0830",
                    ));
            }
        }
        if !actual.printed_leaves.is_empty() {
            let poses = crate::spring_pose::resolve_finished_poses(
                actual,
                graph,
                base_solved,
                &spring_handles,
                backend,
            );
            match crate::spring_pose::printed::leaf_views(
                actual,
                &base_solved.placements,
                &poses.general,
                &spring_handles,
                backend,
            ) {
                Ok(views) => {
                    for view in views {
                        if let Some(h) = handles.get_mut(view.member) {
                            *h = Some(view.rigid);
                        }
                    }
                }
                Err(d) => {
                    report.spring_diagnostics.push(d);
                    return report;
                }
            }
        }
        // A `panel_mount(hole, part, nut)`'s NUT is no member, but it moves with its panel:
        // the panel's body for the sweep is the panel with its nuts, placed at the build pose
        // as the collision check places them — so every moving pair of the panel measures its
        // nuts too. A nut that cannot be placed leaves its panel unmeasured (its moving pairs
        // INDETERMINATE), never swept without it.
        let names = crate::assembly::member_display_names(design, graph);
        let mut nuts = PanelNuts {
            trouble: vec![None; n],
            carried: vec![false; n],
        };
        for site in crate::assembly_export::panel_nut_sites(design, graph) {
            let p = site.panel;
            let Some(Some(panel)) = handles.get(p).copied() else {
                continue; // the panel itself is unresolved: its pairs are unmeasured anyway
            };
            match crate::assembly_export::place_panel_nut(
                design,
                graph,
                base_solved,
                &site,
                backend,
            )
            .and_then(|nut| backend.compound(&[panel, nut]).map_err(|e| e.message))
            {
                Ok(c) => {
                    handles[p] = Some(c);
                    nuts.carried[p] = true;
                }
                Err(why) => nuts.trouble[p] = Some(why),
            }
        }
        // Each member's box at the build pose, and the same box in its own frame.
        let world_boxes: Vec<Option<BBox>> = handles
            .iter()
            .map(|h| h.and_then(|h| backend.measure_bbox(h).ok()))
            .collect();
        note_motion("finished statics + boxes", t_sub);
        let base_pl: Vec<Option<Transform>> = base_solved.placements.clone();
        // Without a side lane the spring scene is built here, on this backend.
        let inline_scene = if lane.is_none() {
            let t_sub = crate::profile::Stamp::now();
            let scene = springs::Scene::new(actual, graph, base_solved, &spring_handles, backend);
            note_motion("the spring scene", t_sub);
            scene
        } else {
            None
        };
        let local_boxes: Vec<Option<BBox>> = (0..n)
            .map(|m| match (world_boxes[m], base_pl[m]) {
                (Some(b), Some(p)) => Some(moved_box(&b, &p.inverse())),
                _ => None,
            })
            .collect();
        let inline_side = SpringSide {
            actual,
            graph,
            base: base_solved,
            members: &spring_handles,
            scene: inline_scene.as_ref(),
            finished,
        };
        // Each settled sample has its own dense solve budget. Bound the total
        // number of driver slices as well when a design exposes many drivers.
        const MAX_SETTLED_SWEEPS: usize = 8;
        let mut covered: Vec<usize> = Vec::new();
        // The free pivots some sweep turns (their angle differs from the build pose's at a
        // sample): moved with a swept joint, so their turn is checked with it.
        let mut free_turned = vec![false; design.mech_joints.len()];
        let turned = |a: f64, b: f64| {
            let d = (a - b).rem_euclid(std::f64::consts::TAU);
            d.min(std::f64::consts::TAU - d) > 1e-6
        };
        // Every sweep's rigid half in sweep order, with its spring half (`None`: on the side
        // lane, merged at the end).
        let mut sweeps: Vec<(Sweep, Option<SpringSweep>)> = Vec::new();
        for &j in &ranged {
            if covered.contains(&j) {
                continue;
            }
            // A parallel guide swept through the same coordinate by the loop
            // solver is already covered. Charge only independent settled sweeps.
            if finished.is_some() && sweeps.len() >= MAX_SETTLED_SWEEPS {
                report.spring_diagnostics.push(
                    crate::diag::Diagnostic::warning(
                        format!(
                            "settled motion exceeds the {MAX_SETTLED_SWEEPS}-driver sweep budget"
                        ),
                        design.mech_joints[j].span,
                    )
                    .with_code("W0830"),
                );
                break;
            }
            let (lo, hi) = design.mech_joints[j].range.unwrap_or((0.0, 0.0));
            // Which ranged joints move with this one: probe it at the sweep's 17 starting
            // samples with the others free — a joint that comes back to where it was at the far
            // end (a slider-crank's slide over a symmetric crank range, a pivot turned a full
            // turn) still moves with it in between. A pivot's turn is compared modulo a full
            // turn.
            let poses_at = |overrides: &[crate::mechanism::CoordOverride]| {
                settled_pose(design, actual, graph, base_solved, finished, overrides)
            };
            let t_sub = crate::profile::Stamp::now();
            // (Along a path as many more as its turning asks for: whole laps are one pose.)
            let (mut qs, undersampled) = initial_samples(design, j, (lo, hi));
            // Where the path bends to and fro between two samples, what moves with it is looked
            // for there too.
            let between = along::path_rail(design, j)
                .filter(|_| ranged.len() > 1)
                .map(|rail| along::off_phase(rail, &qs))
                .unwrap_or_default();
            let initial_poses: Vec<_> = {
                use rayon::prelude::*;
                qs.par_iter().map(|&v| poses_at(&[(j, 0, v)])).collect()
            };
            let probes: Vec<_> = initial_poses
                .iter()
                .map(|(_, solved)| crate::mechanism::joint_values(design, graph, solved))
                .chain(between.iter().map(|&v| {
                    let (_, solved) = poses_at(&[(j, 0, v)]);
                    crate::mechanism::joint_values(design, graph, &solved)
                }))
                .collect();
            let moved_with: Vec<usize> = ranged
                .iter()
                .copied()
                .filter(|&k| {
                    k == j || {
                        let at: Vec<f64> = probes
                            .iter()
                            .filter_map(|p| {
                                p.get(k).cloned().flatten().and_then(|v| v.first().copied())
                            })
                            .collect();
                        let pivot = design.mech_joints[k].kind.is_angular();
                        at.iter().any(|&b| {
                            at.first().is_some_and(|&a| {
                                if pivot {
                                    turned(a, b)
                                } else {
                                    (a - b).abs() > 1e-6
                                }
                            })
                        })
                    }
                })
                .collect();
            covered.extend(moved_with.iter().copied());
            // The other ranged joints stay at their pose.
            let mut fixed: Vec<crate::mechanism::CoordOverride> = Vec::new();
            for &k in &ranged {
                if finished.is_some() || moved_with.contains(&k) {
                    continue;
                }
                if let Some(v) = base_values
                    .get(k)
                    .cloned()
                    .flatten()
                    .and_then(|v| v.first().copied())
                {
                    fixed.push((k, 0, v));
                }
            }
            let at = |v: f64| {
                let mut o = fixed.clone();
                o.push((j, 0, v));
                poses_at(&o)
            };
            // Samples: 17 even, refined until no part moves more than the step (widest first).
            let mut poses = if fixed.is_empty() {
                initial_poses
            } else {
                use rayon::prelude::*;
                qs.par_iter().map(|&q| at(q)).collect()
            };
            let travel =
                |a: &Option<Vec<Option<Transform>>>, b: &Option<Vec<Option<Transform>>>| -> f64 {
                    let (Some(a), Some(b)) = (a, b) else {
                        return 0.0;
                    };
                    let mut d: f64 = 0.0;
                    // A member without a box does not refine the samples: none of its moving
                    // pairs is measured (each reads INDETERMINATE in `check_pairs`), so no
                    // verdict rests on its sampling.
                    for m in 0..n {
                        if let (Some(lb), Some(ta), Some(tb)) = (local_boxes[m], a[m], b[m]) {
                            d = d.max(corner_travel(&lb, &ta, &tb));
                        }
                    }
                    d
                };
            // What the paths say of the motion between the samples.
            let held = |k: usize| {
                let m = &design.mech_joints[k];
                (m.at.is_some() && m.kind != MechKind::Rest)
                    || fixed.iter().any(|&(f, _, _)| f == k)
            };
            let mut path = PathSweep::of_mechanism(
                design,
                graph,
                (&base_pl, &world_boxes),
                &base_solved.coords,
                j,
                &held,
                finished.is_some(),
            );
            refine(&mut qs, &mut poses, &at, &|[u0, u1], a, b| {
                let seen = travel(&a.0, &b.0);
                seen + path.unseen(u0, u1, seen)
            });
            // A loop's parts and a spring's seats are bounded by the poses alone.
            let sprung = !actual.spring_sites.is_empty() || finished.is_some();
            let hidden = (sprung || path.loose)
                .then(|| {
                    let seen: Vec<_> = poses.iter().map(|(p, _)| p.as_ref()).collect();
                    path.unresolved(&qs, &seen, &local_boxes)
                })
                .flatten();
            path.open = hidden.is_some();
            note_motion(&format!("joint {j}: samples ({} poses)", qs.len()), t_sub);
            let t_sub = crate::profile::Stamp::now();
            let mut sweep = Sweep {
                joint: j,
                lo,
                hi,
                moved_with: moved_with.clone(),
                samples: qs.len(),
                pairs: Vec::new(),
                out_of_range: Vec::new(),
                unsolved: Vec::new(),
                springs: Vec::new(),
                statics: Vec::new(),
                spring_diagnostics: Vec::new(),
            };
            // Loops that did not close, joints out of range, free pivots this sweep turns.
            let values: Vec<Option<Vec<Option<Vec<f64>>>>> = poses
                .iter()
                .map(|(pl, solved)| {
                    pl.as_ref()
                        .map(|_| crate::mechanism::joint_values(design, graph, solved))
                })
                .collect();
            let turns = continuous_turns(design, j, &qs, &values, &base_values);
            for (s, (q, v)) in qs.iter().zip(values).enumerate() {
                let Some(v) = v else {
                    sweep.unsolved.push(*q);
                    continue;
                };
                for (k, v) in v.into_iter().enumerate() {
                    if let (Some(v), Some(b)) = (&v, base_values.get(k).cloned().flatten()) {
                        if report.unswept_free.contains(&k) && turned(v[0], b[0]) {
                            free_turned[k] = true;
                        }
                    }
                    let (Some(v), Some((lo_k, hi_k))) = (v, design.mech_joints[k].range) else {
                        continue;
                    };
                    // A pivot's turn as it runs along the sweep (not wrapped into ±180°).
                    let x = turns
                        .get(s)
                        .and_then(|t| t.get(k).copied().flatten())
                        .unwrap_or(v[0]);
                    if (x < lo_k - 1e-6 || x > hi_k + 1e-6)
                        && !sweep.out_of_range.iter().any(|(kk, _, _)| *kk == k)
                    {
                        sweep.out_of_range.push((k, *q, x));
                    }
                }
            }
            let mut plan = SweepPlan {
                joint: j,
                lo,
                hi,
                fixed: fixed.clone(),
                drivers: ranged.clone(),
                first_unsolved: sweep.unsolved.first().copied(),
                qs: qs.clone(),
                poses: Vec::new(),
                known: std::collections::BTreeMap::new(),
                answers: if lane.is_some() {
                    backend.geom_memo().map(|memo| memo.answers())
                } else {
                    None
                },
            };
            // A living hinge's sweep is certified whole by its spring half.
            if crate::spring::flexure::sweep::site_for_joint(actual, j).is_some() {
                let springs = match &lane {
                    Some((plans, _)) => {
                        // A lane that is gone panicked: raised when it is joined, below.
                        let _ = plans.send(plan);
                        None
                    }
                    None => Some(inline_side.sweep(&plan, &mut |_| None, backend)),
                };
                sweeps.push((sweep, springs));
                continue;
            }
            let pls: Vec<&Vec<Option<Transform>>> =
                poses.iter().filter_map(|(p, _)| p.as_ref()).collect();
            let qv: Vec<f64> = qs
                .iter()
                .zip(poses.iter())
                .filter(|(_, (p, _))| p.is_some())
                .map(|(q, _)| *q)
                .collect();
            // Share every subdivided placement between rigid pairs and springs.
            let mut solved_at: std::collections::BTreeMap<u64, Option<Vec<Option<Transform>>>> =
                std::collections::BTreeMap::new();
            if pls.len() >= 2 {
                // Every interval's midpoint is posed by every pair that is not apart over the
                // whole sweep ([`interval_travel`]): solved up front, in parallel (each a pure
                // solve of its driver value).
                {
                    use rayon::prelude::*;
                    let mids: Vec<(f64, Option<Vec<Option<Transform>>>)> = qv
                        .par_windows(2)
                        .map(|w| {
                            let q = 0.5 * (w[0] + w[1]);
                            (q, at(q).0)
                        })
                        .collect();
                    solved_at.extend(mids.into_iter().map(|(q, p)| (q.to_bits(), p)));
                }
            }
            // The side lane takes the samples and the solved midpoints now; without one the
            // spring half runs here once the pairs are measured.
            let inline_plan = match &lane {
                Some((plans, _)) => {
                    plan.poses = poses.clone();
                    plan.known = solved_at.clone();
                    let _ = plans.send(plan);
                    None
                }
                None => Some(plan),
            };
            let mut pose_at = |q: f64| {
                solved_at
                    .entry(q.to_bits())
                    .or_insert_with(|| at(q).0)
                    .clone()
            };
            note_motion(&format!("joint {j}: midpoints"), t_sub);
            let t_sub = crate::profile::Stamp::now();
            if pls.len() >= 2 {
                sweep.pairs = check_pairs(
                    backend,
                    &handles,
                    &world_boxes,
                    &local_boxes,
                    &base_pl,
                    &pls,
                    &qv,
                    &names,
                    &nuts,
                    &untraced,
                    &mut pose_at,
                    &path,
                    crate::mechanism::shown_value(design, j, 0.0),
                    &|_, _| true,
                );
            }
            // Samples too far apart along a path to resolve its turns: no pair passes on them,
            // and the joint's own pair is never left out as unmoving.
            if let Some(why) = &undersampled {
                undersampled_sweep(design, graph, &mut sweep, why, &|_, _| true);
            }
            if let Some(why) = &hidden {
                let open = |a: usize, b: usize| sprung || !path.bounds(a, b);
                undersampled_sweep(design, graph, &mut sweep, why, &open);
            }
            note_motion(&format!("joint {j}: pairs"), t_sub);
            let springs = inline_plan.map(|mut plan| {
                plan.poses = poses;
                inline_side.sweep(&plan, &mut pose_at, backend)
            });
            sweeps.push((sweep, springs));
        }
        // The side lane's halves, in sweep order (it took every plan sent, in order); and
        // the retention its scene measured, for this thread's retention proofs to reuse.
        let mut unswept = inline_scene
            .as_ref()
            .filter(|_| finished.is_none())
            .map(|scene| scene.unswept(&ranged));
        let mut from_lane = Vec::new().into_iter();
        if let Some((plans, joined)) = lane {
            drop(plans);
            match joined.join() {
                Ok(done) => {
                    from_lane = done.sweeps.into_iter();
                    unswept = done.unswept;
                    if let Some(memo) = done.retention {
                        crate::retention::adopt_thread_memo(memo);
                    }
                }
                Err(panic) => std::panic::resume_unwind(panic),
            }
        }
        for (mut sweep, springs) in sweeps {
            let kind = design.mech_joints[sweep.joint].kind;
            match springs.or_else(|| from_lane.next()) {
                Some(springs) => springs.merge_into(&mut sweep, kind),
                // Never happens (the lane answers every plan): unmeasured, never a pass.
                None => {
                    report.error = Some("the spring checks of a sweep did not run".into());
                }
            }
            report.sweeps.push(sweep);
        }
        // Without settled statics the scene's springs no sweep drives are reported.
        if let Some(unswept) = unswept {
            report.spring_diagnostics = unswept;
        }
        // Only the free pivots no sweep turned stay unchecked.
        report.unswept_free.retain(|&k| !free_turned[k]);
        report.independent = report.sweeps.len();
        for p in report.sweeps.iter_mut().flat_map(|s| s.pairs.iter_mut()) {
            if p.status != Status::Pass {
                continue;
            }
            if let Some(note) = crate::mechanism::untraced_note(&untraced, &[p.a, p.b]) {
                p.status = Status::Indeterminate;
                p.certified = false;
                p.detail = format!(
                    "{}; but {note}: not proven clear at every angle, left indeterminate",
                    p.detail
                );
            }
        }
        if crate::ride_assembly::profiling() {
            use std::sync::atomic::Ordering;
            eprintln!(
                "[assembly-profile] motion: {}; {} motion kernel probes, {:.1} s; {} window clips",
                crate::collide::stats::summary(),
                KERNEL_PROBES.load(Ordering::Relaxed),
                KERNEL_PROBE_MICROS.load(Ordering::Relaxed) as f64 * 1e-6,
                WINDOW_CLIPS.load(Ordering::Relaxed)
            );
        }
        report
    })
}

/// A motion-check profile line (`DATUM_ASSEMBLY_PROFILE=1`): `label`, the time since `t0`
/// and the statics counters.
fn note_motion(label: &str, t0: crate::profile::Stamp) {
    if crate::ride_assembly::profiling() {
        eprintln!(
            "[assembly-profile]   motion: {label}: {}; statics {}",
            t0.report(),
            crate::spring_statics::stats::summary()
        );
    }
}

use crate::spring_statics::FinishedStatics;

/// A sample of a sweep: every member's placement (`None`: the loops did not close) and the
/// solve.
type SweepSample = (Option<Vec<Option<Transform>>>, crate::assembly::SolveResult);

/// The pose at the driver `overrides`: settled on the finished statics model when there is
/// one (`None` placements where it does not settle), else solved by the loops. A pure function
/// of its arguments (the model keeps every settle).
fn settled_pose(
    design: &Design,
    actual: &Design,
    graph: &AssemblyGraph,
    base: &crate::assembly::SolveResult,
    finished: Option<&FinishedStatics>,
    overrides: &[crate::mechanism::CoordOverride],
) -> SweepSample {
    if let Some(model) = finished {
        let result = model.settle(actual, graph, overrides);
        if let Ok(Some(settled)) = result {
            return (Some(settled.solved.placements.clone()), settled.solved);
        }
        return (None, base.clone());
    }
    placements_at(design, graph, overrides)
}

/// What a sweep's spring half reads of its rigid half: the driver and its range, the other
/// drivers' fixed values, the drivers, the samples (and the first that did not solve) and the
/// poses already solved between them.
#[derive(Clone)]
struct SweepPlan {
    joint: usize,
    lo: f64,
    hi: f64,
    /// The other ranged joints at their pose (the sweep's poses are solved with them).
    fixed: Vec<crate::mechanism::CoordOverride>,
    /// The ranged joints (the statics bounds' drivers).
    drivers: Vec<usize>,
    first_unsolved: Option<f64>,
    qs: Vec<f64>,
    /// The samples' poses (empty for a living hinge, whose half reads none).
    poses: Vec<SweepSample>,
    /// Placements already solved, by driver-value bits (the midpoints).
    known: std::collections::BTreeMap<u64, Option<Vec<Option<Transform>>>>,
    /// The rigid half's content-keyed kernel answers so far (the finished statics' spring
    /// fits): adopted by a side lane's backend, which then need not measure them again
    /// ([`crate::geom::memo::GeomMemo::adopt_answers`]; `None` without a side lane).
    answers: Option<crate::geom::memo::MemoAnswers>,
}

impl SweepPlan {
    /// Which joints this sweep prescribes at ONE value at every pose it solves, the samples
    /// and every pose between them: every joint but the driver that is no `rest` and has an
    /// `at` (both pose solvers fix such a joint: `mechanism::solve_geometric_pose` and the
    /// settled statics' walk, `mechanism::StaticsWalk`, take its `at` as a driver), and
    /// every joint the sweep overrides at its pose ([`Self::fixed`]). Indexed by joint.
    fn held(&self, design: &Design) -> Vec<bool> {
        design
            .mech_joints
            .iter()
            .enumerate()
            .map(|(k, joint)| {
                k != self.joint
                    && joint.kind != MechKind::Rest
                    && (joint.at.is_some() || self.fixed.iter().any(|&(f, _, _)| f == k))
            })
            .collect()
    }
}

/// A sweep's spring half, as [`SpringSweep::merge_into`] folds it into the sweep.
#[derive(Default)]
struct SpringSweep {
    /// Samples the living hinge's certification probed (added to the sweep's).
    probes: usize,
    /// A living hinge's certified pairs (they replace the sweep's).
    pairs: Option<Vec<PairMotion>>,
    springs: Vec<SpringRange>,
    statics: Vec<StaticsRange>,
    spring_diagnostics: Vec<crate::diag::Diagnostic>,
    /// The scene's bounded motion of the driver.
    motion: Option<springs::BoundedMotion>,
    /// The settled relative travel has no certified bound: a passing pair keeps its pass
    /// only where the bounded motion translates both its members.
    unbounded: bool,
}

impl SpringSweep {
    fn merge_into(self, sweep: &mut Sweep, kind: MechKind) {
        sweep.samples += self.probes;
        if let Some(pairs) = self.pairs {
            sweep.pairs = pairs;
        }
        if self.unbounded {
            for pair in &mut sweep.pairs {
                if pair.status == Status::Pass
                    && !self
                        .motion
                        .as_ref()
                        .is_some_and(|motion| motion.translates_pair(kind, pair.a, pair.b))
                {
                    pair.status = Status::Indeterminate;
                    pair.certified = false;
                    pair.detail = "settled relative travel has no certified bound".into();
                }
            }
        }
        sweep.springs = self.springs;
        sweep.statics = self.statics;
        sweep.spring_diagnostics = self.spring_diagnostics;
    }
}

/// What a sweep's spring half runs on: the deliverable's design (`actual`), its graph and
/// build pose, the spring view's members on the half's backend, the scene and the finished
/// statics model.
struct SpringSide<'s, 'a> {
    actual: &'a Design,
    graph: &'a AssemblyGraph,
    base: &'a crate::assembly::SolveResult,
    members: &'s [Option<Handle>],
    scene: Option<&'s springs::Scene<'s>>,
    finished: Option<&'s FinishedStatics>,
}

impl SpringSide<'_, '_> {
    /// The statics context of a sweep of `drivers` on this half's members.
    fn context<'c>(
        &'c self,
        model: &'c FinishedStatics,
        drivers: &'c [usize],
        affine_translation: bool,
    ) -> statics::SweepContext<'c> {
        statics::SweepContext {
            design: self.actual,
            graph: self.graph,
            model,
            base: self.base,
            members: self.members,
            drivers,
            affine_translation,
        }
    }

    /// The spring half of `plan`'s sweep: a living hinge certified whole, else the scene's
    /// spring checks over the samples (`pose_at` solving any pose between them) and the
    /// statics bounds — the steps and the order of the reference sequence.
    fn sweep(
        &self,
        plan: &SweepPlan,
        pose_at: &mut dyn FnMut(f64) -> Option<Vec<Option<Transform>>>,
        backend: &mut impl GeometryBackend,
    ) -> SpringSweep {
        let (actual, graph, j) = (self.actual, self.graph, plan.joint);
        let (lo, hi) = (plan.lo, plan.hi);
        let kind = actual.mech_joints[j].kind;
        let mut out = SpringSweep::default();
        let held = plan.held(actual);
        let spring_motion = self.scene.and_then(|scene| scene.bounded_motion(j, &held));
        let affine_translation = self.finished.is_some()
            && spring_motion
                .as_ref()
                .is_some_and(|motion| motion.translates_loads(kind, actual, graph));
        let context = |model| self.context(model, &plan.drivers, affine_translation);
        if let Some(site) = crate::spring::flexure::sweep::site_for_joint(actual, j) {
            match crate::spring::flexure::sweep::certify(
                actual,
                graph,
                self.base,
                self.members,
                site,
                [lo, hi],
                backend,
            ) {
                Ok(proof) => {
                    let [min, max] = proof.effort;
                    out.probes = proof.probes;
                    out.pairs = Some(
                        proof
                            .pairs
                            .into_iter()
                            .map(|(a, b)| PairMotion {
                                a,
                                b,
                                status: Status::Pass,
                                certified: true,
                                min_separation: None,
                                at: None,
                                detail:
                                    "clear between living-hinge poses within the curved travel bound"
                                        .into(),
                            })
                            .collect(),
                    );
                    out.springs.push(SpringRange {
                        site: proof.site,
                        length: [lo, hi],
                        force: [min, max],
                        force_at: [[lo; 2], [hi; 2]],
                        corrected_stress: proof.strain,
                        min_bind_margin: crate::spring::flexure::ANGLE_LIMIT
                            - lo.abs().max(hi.abs()),
                        certified: true,
                    });
                }
                Err(diagnostic) => out.spring_diagnostics.push(diagnostic),
            }
            if let Some(model) = self.finished {
                if actual.obligations.iter().any(|o| {
                    o.predicate.as_ref().is_some_and(|p| {
                        matches!(
                            p.metric,
                            crate::ir::Metric::DriveTorque(..) | crate::ir::Metric::StopReaction(_)
                        )
                    })
                }) {
                    let (bounds, diagnostics) =
                        context(model).check(j, &plan.qs, plan.first_unsolved, false, backend);
                    out.statics = bounds;
                    out.spring_diagnostics.extend(diagnostics);
                }
            }
            return out;
        }
        let t_sub = crate::profile::Stamp::now();
        // A settled branch that is the kinematic one at every sample and midpoint (no
        // spring, stop or load decides where any part is) moves like a loop the solver
        // closes: the samples' travel bounds hold for it as they do for any loop — for every
        // member a neutral mode does not move (`determined`).
        let determined: Option<Vec<bool>> = self.finished.and_then(|model| {
            (lo != hi)
                .then(|| context(model).kinematic_branch(j, &plan.qs))
                .flatten()
        });
        if let Some(scene) = self.scene {
            (out.springs, out.spring_diagnostics) = scene.check_sweep(
                j,
                spring_motion.as_ref(),
                (&plan.qs, &plan.poses),
                determined.as_deref(),
                pose_at,
                backend,
            );
        }
        note_motion(&format!("joint {j}: springs"), t_sub);
        let t_sub = crate::profile::Stamp::now();
        if let Some(model) = self.finished {
            let context = context(model);
            let kinematic = determined.is_some();
            if lo != hi && !context.affine_rail(j) && !kinematic {
                out.unbounded = true;
                // Printed intervals bound both seats kinematically and enclose
                // the full travel of every other body, including passive ones.
                // Their clearance and force proof is independent of whether
                // the reactions in the rest of the mechanism have a bound.
                for range in &mut out.springs {
                    let printed = actual
                        .spring_sites
                        .get(range.site.0)
                        .and_then(|site| actual.springs.get(site.spring.0))
                        .is_some_and(|s| {
                            matches!(
                                s.kind,
                                crate::spring::SpringKind::Leaf(_)
                                    | crate::spring::SpringKind::PrintedCoil(_)
                            )
                        });
                    if !printed && !affine_translation {
                        range.certified = false;
                    }
                }
            }
            let (bounds, diagnostics) =
                context.check(j, &plan.qs, plan.first_unsolved, kinematic, backend);
            out.statics = bounds;
            out.spring_diagnostics.extend(diagnostics);
        }
        note_motion(&format!("joint {j}: statics bounds"), t_sub);
        out.motion = spring_motion;
        out
    }
}

/// Let `backend`'s geometry memo adopt `answers` (another backend's content-keyed kernel
/// answers, [`crate::geom::memo::GeomMemo::adopt_answers`]).
fn adopt_answers(
    backend: &mut impl GeometryBackend,
    answers: Option<&crate::geom::memo::MemoAnswers>,
) {
    if let (Some(answers), Some(memo)) = (answers, backend.geom_memo()) {
        memo.adopt_answers(answers);
    }
}

/// The motion check's side lane: the spring half of every sweep, on a backend of its own.
struct SideLane<'a> {
    design: &'a Design,
    actual: &'a Design,
    graph: &'a AssemblyGraph,
    base: &'a crate::assembly::SolveResult,
    /// The ranged joints before the finished statics retire any (the scene's unswept
    /// springs are read against them when nothing settles).
    ranged: Vec<usize>,
    finished: &'a std::sync::OnceLock<Option<FinishedStatics>>,
    /// The rigid half's content-keyed kernel answers when the lane started (adopted before
    /// it lowers anything).
    answers: Option<crate::geom::memo::MemoAnswers>,
}

/// What the side lane hands back: every plan's spring half in plan order, the scene's
/// unswept springs (when nothing settled) and the retention its scene measured.
struct SideOutcome {
    sweeps: Vec<SpringSweep>,
    unswept: Option<Vec<crate::diag::Diagnostic>>,
    retention: Option<crate::retention::ThreadMemo>,
}

impl SideLane<'_> {
    /// Lower the spring view on `backend` (its members are those the rigid half's spring
    /// handles are), build the scene, then the spring half of every plan as it arrives, until
    /// the rigid half drops its sender.
    fn run<S: GeometryBackend>(
        self,
        plans: std::sync::mpsc::Receiver<SweepPlan>,
        backend: &mut S,
    ) -> SideOutcome {
        let t_lane = crate::profile::Stamp::now();
        adopt_answers(backend, self.answers.as_ref());
        let view = if self.design.check_view && !std::ptr::eq(self.design, self.actual) {
            self.actual
        } else {
            self.design
        };
        let lowered = lower_with_placements_with_warnings(view, backend).ok();
        let members: Vec<Option<Handle>> = self
            .graph
            .parts
            .iter()
            .map(|p| {
                lowered
                    .as_ref()
                    .and_then(|l| placement_of(&l.placements, p.shape))
            })
            .collect();
        note_motion("side lane: the spring view lowered", t_lane);
        let t_sub = crate::profile::Stamp::now();
        let scene = springs::Scene::new(self.actual, self.graph, self.base, &members, backend);
        note_motion("the spring scene", t_sub);
        let mut sweeps = Vec::new();
        for mut plan in plans {
            adopt_answers(backend, plan.answers.as_ref());
            let finished = self.finished.get().and_then(Option::as_ref);
            let side = SpringSide {
                actual: self.actual,
                graph: self.graph,
                base: self.base,
                members: &members,
                scene: scene.as_ref(),
                finished,
            };
            let mut known = std::mem::take(&mut plan.known);
            let mut pose_at = |q: f64| {
                known
                    .entry(q.to_bits())
                    .or_insert_with(|| {
                        let mut o = plan.fixed.clone();
                        o.push((plan.joint, 0, q));
                        settled_pose(
                            self.design,
                            self.actual,
                            self.graph,
                            self.base,
                            finished,
                            &o,
                        )
                        .0
                    })
                    .clone()
            };
            sweeps.push(side.sweep(&plan, &mut pose_at, backend));
        }
        // The rigid half has measured the finished statics (or stopped before it): the scene's
        // unswept springs count only when nothing settles.
        let unswept = scene
            .as_ref()
            .filter(|_| self.finished.get().is_some_and(Option::is_none))
            .map(|scene| scene.unswept(&self.ranged));
        note_motion("side lane: done", t_lane);
        SideOutcome {
            sweeps,
            unswept,
            retention: crate::retention::take_thread_memo(),
        }
    }
}

/// Profiling counters (`DATUM_ASSEMBLY_PROFILE=1` prints them): the motion sweep's kernel
/// probes the kernel answered ([`kernel_probes`]), the wall time of their batches, and the
/// clips cut for the windows of long sweeps ([`KernelSide::windows`]).
/// Counters only — never read by a decision.
static KERNEL_PROBES: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
static KERNEL_PROBE_MICROS: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
static WINDOW_CLIPS: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

/// Refine a sweep's samples `qs` (with their `poses`, `pose_at` solving a new one) until no
/// interval's `travel` (of its two driver values and their poses) exceeds [`MOTION_STEP_MM`] or there are [`MAX_SAMPLES`] of them,
/// halving the WIDEST interval first (the first of those within a part in 10⁹ of it): a
/// sweep that reaches the cap spends its samples where the parts move furthest, never
/// from the start of the range on. Below the cap the order changes nothing (each interval
/// is halved until it is fine).
///
/// The poses are solved ahead in parallel: every interval still above the step will be
/// halved (or the cap reached), so each round solves all their midpoints at once and the
/// loop above takes them in its own order — the samples are exactly the sequential ones.
fn refine<P: Send>(
    qs: &mut Vec<f64>,
    poses: &mut Vec<P>,
    pose_at: &(dyn Fn(f64) -> P + Sync),
    travel: &dyn Fn([f64; 2], &P, &P) -> f64,
) {
    use rayon::prelude::*;
    let mut ahead: std::collections::BTreeMap<u64, P> = std::collections::BTreeMap::new();
    let mut travels: Vec<f64> = poses
        .windows(2)
        .zip(qs.windows(2))
        .map(|(p, q)| travel([q[0], q[1]], &p[0], &p[1]))
        .collect();
    while qs.len() < MAX_SAMPLES {
        let widest = travels.iter().copied().fold(0.0, f64::max);
        if widest <= MOTION_STEP_MM {
            break;
        }
        let Some(k) = travels.iter().position(|&t| t >= widest * (1.0 - 1e-9)) else {
            break;
        };
        let mid = 0.5 * (qs[k] + qs[k + 1]);
        if !ahead.contains_key(&mid.to_bits()) {
            // This one first, then the others, at most as many as the cap still admits.
            let others = travels
                .iter()
                .enumerate()
                .filter(|&(i, &t)| i != k && t > MOTION_STEP_MM)
                .map(|(i, _)| 0.5 * (qs[i] + qs[i + 1]))
                .filter(|m| !ahead.contains_key(&m.to_bits()));
            let wanted: Vec<f64> = std::iter::once(mid)
                .chain(others)
                .take(MAX_SAMPLES - qs.len())
                .collect();
            let solved: Vec<(f64, P)> = wanted.into_par_iter().map(|m| (m, pose_at(m))).collect();
            ahead.extend(solved.into_iter().map(|(m, p)| (m.to_bits(), p)));
        }
        let Some(p) = ahead.remove(&mid.to_bits()) else {
            break;
        };
        let (a, b) = (
            travel([qs[k], mid], &poses[k], &p),
            travel([mid, qs[k + 1]], &p, &poses[k + 1]),
        );
        qs.insert(k + 1, mid);
        poses.insert(k + 1, p);
        travels.splice(k..=k, [a, b]);
    }
}

/// Every PIVOT's turn at each sample, CONTINUOUS along the sweep: the frames read a turn
/// back wrapped into (−180°, 180°], which a range past half a turn (`0°..270°`) would read
/// as out of range. The `driver`, when a pivot, is unwrapped to its driver value; every
/// other pivot starts from its build-pose turn — taken inside its range nearest its declared
/// pose (else nearest the range's middle, as the build-pose check `E0777` reads it) — at the
/// solved sample nearest the driver's build-pose value, then runs outward sample by sample,
/// each the turn nearest the last. `None`: not a pivot, or no turn at that sample.
fn continuous_turns(
    design: &Design,
    driver: usize,
    qs: &[f64],
    values: &[Option<Vec<Option<Vec<f64>>>>],
    base_values: &[Option<Vec<f64>>],
) -> Vec<Vec<Option<f64>>> {
    let tau = std::f64::consts::TAU;
    let wrap = |a: f64| a - tau * (a / tau).round();
    let nj = design.mech_joints.len();
    let pivot = |k: usize| {
        design
            .mech_joints
            .get(k)
            .is_some_and(|m| m.kind == MechKind::Pivot)
    };
    let raw = |s: usize, k: usize| {
        values
            .get(s)
            .and_then(|v| v.as_ref())
            .and_then(|v| v.get(k).cloned().flatten())
            .and_then(|v| v.first().copied())
    };
    let first = |v: Option<Vec<f64>>| v.and_then(|v| v.first().copied());
    // A build-pose turn `b` of pivot `k`: inside its range nearest its declared pose, else
    // nearest the range's middle.
    let in_range = |k: usize, b: f64| -> f64 {
        let Some((lo, hi)) = design.mech_joints[k].range else {
            return b;
        };
        let pose = first(Some(crate::mechanism::pose_value(design, k))).unwrap_or(0.0);
        (-2..=2)
            .map(|n| b + tau * f64::from(n))
            .filter(|x| *x >= lo - 1e-9 && *x <= hi + 1e-9)
            .min_by(|a, c| (a - pose).abs().total_cmp(&(c - pose).abs()))
            .unwrap_or_else(|| {
                let mid = 0.5 * (lo + hi);
                mid + wrap(b - mid)
            })
    };
    let mut out = vec![vec![None; nj]; qs.len()];
    let q0 = first(base_values.get(driver).cloned().flatten()).map(|b| {
        if pivot(driver) {
            in_range(driver, b)
        } else {
            b
        }
    });
    let anchor = (0..qs.len())
        .filter(|&s| values.get(s).is_some_and(Option::is_some))
        .min_by(|&a, &b| match q0 {
            Some(q0) => (qs[a] - q0).abs().total_cmp(&(qs[b] - q0).abs()),
            None => a.cmp(&b),
        });
    for k in (0..nj).filter(|&k| pivot(k)) {
        if k == driver {
            for (s, row) in out.iter_mut().enumerate() {
                row[k] = raw(s, k).map(|x| qs[s] + wrap(x - qs[s]));
            }
            continue;
        }
        let Some(a) = anchor else { continue };
        let Some(xa) = raw(a, k) else { continue };
        let start = match first(base_values.get(k).cloned().flatten()) {
            Some(b) => {
                let r = in_range(k, b);
                r + wrap(xa - r)
            }
            None => in_range(k, xa),
        };
        out[a][k] = Some(start);
        for dir in [1isize, -1] {
            let mut prev = start;
            let mut s = a as isize + dir;
            while s >= 0 && (s as usize) < qs.len() {
                if let Some(x) = raw(s as usize, k) {
                    prev += wrap(x - prev);
                    out[s as usize][k] = Some(prev);
                }
                s += dir;
            }
        }
    }
    out
}

/// The relative motion of `j` seen from `i`'s build pose at sample placements `p`:
/// `M = P_i(b)·P_i(k)⁻¹·P_j(k)·P_j(b)⁻¹` (applied to `j`'s build-pose handle).
fn relative(
    base: &[Option<Transform>],
    p: &[Option<Transform>],
    i: usize,
    j: usize,
) -> Option<Transform> {
    Some(
        base[i]?
            .compose(&p[i]?.inverse())
            .compose(&p[j]?)
            .compose(&base[j]?.inverse()),
    )
}

#[allow(clippy::too_many_arguments)]
fn check_pairs(
    backend: &mut impl GeometryBackend,
    handles: &[Option<Handle>],
    world_boxes: &[Option<BBox>],
    local_boxes: &[Option<BBox>],
    base: &[Option<Transform>],
    poses: &[&Vec<Option<Transform>>],
    qs: &[f64],
    names: &[String],
    nuts: &PanelNuts,
    untraced: &[crate::mechanism::UntracedTurn],
    pose_at: &mut dyn FnMut(f64) -> Option<Vec<Option<Transform>>>,
    path: &PathSweep,
    shown: f64,
    include: &dyn Fn(usize, usize) -> bool,
) -> Vec<PairMotion> {
    let n = handles.len();
    let mut out = Vec::new();
    let mut tasks: Vec<PairTask> = Vec::new();
    // Every interval's midpoint pose (solved once, shared by every pair): what a body does
    // between two samples is bounded only from a measured pose inside the interval
    // ([`interval_travel`]).
    let mids: Vec<Option<Vec<Option<Transform>>>> = qs
        .windows(2)
        .map(|w| pose_at(0.5 * (w[0] + w[1])))
        .collect();
    // The stretches of the path the sweep drives between the samples.
    let spans: Vec<_> = qs.windows(2).map(|w| path.span(w[0], w[1])).collect();
    // Each pair's slot in `out`: a task (resolved below, in pair order) or a verdict fixed
    // here (a member that could not be measured).
    let mut slots: Vec<Result<usize, PairMotion>> = Vec::new();
    let name = |m: usize| {
        names
            .get(m)
            .cloned()
            .unwrap_or_else(|| format!("part #{m}"))
    };
    // Why a member cannot be measured (no built geometry, no trusted box, no build pose),
    // or `None`. Its pairs are never dropped: a moving one is INDETERMINATE, never a pass.
    let unmeasured = |m: usize| -> Option<String> {
        if let Some(why) = nuts.trouble.get(m).cloned().flatten() {
            Some(format!(
                "carries a panel nut that could not be placed ({why})"
            ))
        } else if handles[m].is_none() {
            Some("could not be resolved to built geometry".into())
        } else if world_boxes[m].is_none() {
            Some("could not be measured (no bounding box)".into())
        } else if base[m].is_none() {
            Some("has no build pose".into())
        } else {
            None
        }
    };
    let indeterminate = |i: usize, j: usize, detail: String| PairMotion {
        a: i,
        b: j,
        status: Status::Indeterminate,
        certified: false,
        min_separation: None,
        at: None,
        detail,
    };
    for i in 0..n {
        for j in (i + 1)..n {
            if !include(i, j) {
                continue;
            }
            // The relative motion over the samples; skip a pair that never moves. Without
            // the moving member's box its corners are a unit box's (any rigid motion other
            // than the identity moves some corner of it).
            let rel: Vec<Option<Transform>> =
                poses.iter().map(|p| relative(base, p, i, j)).collect();
            let probe = world_boxes[j].unwrap_or(BBox {
                min: [-1.0; 3],
                max: [1.0; 3],
            });
            let moves = rel.windows(2).any(|w| match (w[0], w[1]) {
                (Some(a), Some(b)) => corner_travel(&probe, &a, &b) > 1e-6,
                _ => true,
            }) || rel
                .first()
                .copied()
                .flatten()
                .is_some_and(|r| corner_travel(&probe, &r, &Transform::IDENTITY) > 1e-6)
                || path.may_move(i, j)
                || spans.iter().any(|w| {
                    path.between(j, i, w.as_ref())
                        .is_some_and(|t| t.travel > 1e-6)
                });
            if !moves {
                continue;
            }
            if let Some(why) = unmeasured(i)
                .map(|w| (i, w))
                .or_else(|| unmeasured(j).map(|w| (j, w)))
            {
                slots.push(Err(indeterminate(
                    i,
                    j,
                    format!(
                        "`{}` {}: this moving pair is not measured; left indeterminate, not reported clear",
                        name(why.0),
                        why.1
                    ),
                )));
                continue;
            }
            let (Some(hi), Some(hj), Some(bi), Some(bj)) =
                (handles[i], handles[j], world_boxes[i], world_boxes[j])
            else {
                slots.push(Err(indeterminate(
                    i,
                    j,
                    "a member could not be measured: this moving pair is not measured; left indeterminate, not reported clear".into(),
                )));
                continue;
            };
            // Hold the larger one still (clipped), move the smaller one.
            let vol = |b: &BBox| {
                (0..3)
                    .map(|k| (b.max[k] - b.min[k]).max(0.0))
                    .product::<f64>()
            };
            let (s, m, sbox, mbox, inv) = if vol(&bi) >= vol(&bj) {
                (hi, hj, bi, bj, false)
            } else {
                (hj, hi, bj, bi, true)
            };
            let rel_m: Vec<Option<Transform>> = rel
                .iter()
                .map(|r| r.map(|r| if inv { r.inverse() } else { r }))
                .collect();
            // The moving body's swept box (relative to the still one).
            let mut swept: Option<BBox> = None;
            for r in rel_m.iter().flatten() {
                let b = moved_box(&mbox, r);
                swept = Some(match swept {
                    Some(s) => union_box(&s, &b),
                    None => b,
                });
            }
            let Some(swept) = swept else {
                slots.push(Err(indeterminate(
                    i,
                    j,
                    "no relative pose at any sample: this moving pair is not measured; left indeterminate, not reported clear".into(),
                )));
                continue;
            };
            // Between two samples the moving body stays within half its travel bound across
            // them of one of their two poses ([`Across`]: none where the midpoint
            // shows the samples do not resolve the motion — the pair is then never proven
            // apart on the samples' box).
            let (mover, still) = if inv { (i, j) } else { (j, i) };
            let slack = rel_m
                .windows(2)
                .zip(&mids)
                .zip(&spans)
                .map(|((w, mid), span)| {
                    let rm = mid.as_ref().and_then(|p| relative(base, p, i, j)).map(|r| {
                        if inv {
                            r.inverse()
                        } else {
                            r
                        }
                    });
                    match (w[0], rm, w[1]) {
                        (Some(a), Some(m), Some(b)) => {
                            let along = path.between(mover, still, span.as_ref());
                            Across::of(&mbox, (&a, &m, &b), along)
                                .travel
                                .map_or(f64::INFINITY, |t| 0.5 * t)
                        }
                        (Some(_), None, Some(_)) => f64::INFINITY,
                        // An end without a pose: unmeasured, never certified.
                        _ => 0.0,
                    }
                })
                .fold(0.0, f64::max);
            if boxes_apart(&swept, &sbox, 0.1 + slack) {
                // Provably apart over the whole sweep — but a screwed part the view could
                // not turn (W0771) is boxed at its modeled angle only: at another angle it
                // may reach the mover, so its pair is listed undecided, never dropped.
                if let Some(note) = crate::mechanism::untraced_note(untraced, &[i, j]) {
                    slots.push(Err(indeterminate(
                        i,
                        j,
                        format!(
                            "apart over the whole sweep at the modeled angle; but {note}: not proven \
                             clear at every angle, left indeterminate"
                        ),
                    )));
                }
                continue;
            }
            slots.push(Ok(tasks.len()));
            tasks.push(PairTask {
                i,
                j,
                s,
                m,
                sbox,
                mbox,
                swept,
                rel: rel_m,
                inv,
                slack,
            });
        }
    }
    // The collision meshes (the backend: in pair order), then every pair's samples judged
    // on them IN PARALLEL (pure queries), then each pair resolved in pair order — the
    // kernel measures only the samples the meshes leave to it, and the intervals the
    // samples cannot certify are subdivided ([`certify`]). Deterministic: the verdicts are
    // collected by pair index, the subdivision runs in pair order.
    let meshes: Vec<Option<PairMeshes>> = tasks
        .iter()
        .map(|t| {
            if !crate::collide::enabled() {
                return None;
            }
            pair_meshes(backend, t)
        })
        .collect();
    let judged: Vec<Option<Vec<MeshSample>>> = {
        use rayon::prelude::*;
        tasks
            .par_iter()
            .zip(meshes.par_iter())
            .map(|(t, m)| m.as_ref().map(|m| mesh_samples(t, m)))
            .collect()
    };
    let ctx = PairContext {
        qs,
        poses,
        local_boxes,
        base,
        names,
        carried: &nuts.carried,
        path,
        shown,
    };
    let mut resolved: Vec<Option<PairMotion>> = Vec::with_capacity(tasks.len());
    let mut touching: Vec<(usize, PairMotion, Vec<[Pt; 3]>)> = Vec::new();
    for (k, ((t, j), m)) in tasks.iter().zip(judged).zip(&meshes).enumerate() {
        let t_pair = std::time::Instant::now();
        let probes0 = KERNEL_PROBES.load(std::sync::atomic::Ordering::Relaxed);
        let micros0 = KERNEL_PROBE_MICROS.load(std::sync::atomic::Ordering::Relaxed);
        let r = resolve_pair(backend, t, m.as_ref(), j, &ctx, pose_at);
        if t_pair.elapsed().as_secs_f64() > 1.0 {
            crate::ride_assembly::note(
                &format!(
                    "    motion pair #{} / #{} ({}; meshes {}; {} kernel probes, {:.1} s)",
                    t.i,
                    t.j,
                    match &r {
                        Resolved::Done(p) => format!("{:?}", p.status),
                        Resolved::Contacts(..) => "contacts".into(),
                    },
                    match m {
                        None => "none",
                        Some(m) if m.within.is_some() => "solids only",
                        Some(_) => "both",
                    },
                    KERNEL_PROBES.load(std::sync::atomic::Ordering::Relaxed) - probes0,
                    (KERNEL_PROBE_MICROS.load(std::sync::atomic::Ordering::Relaxed) - micros0)
                        as f64
                        * 1e-6
                ),
                t_pair,
            );
        }
        match r {
            Resolved::Done(p) => resolved.push(Some(p)),
            Resolved::Contacts(p, contacts) => {
                resolved.push(None);
                touching.push((k, p, contacts));
            }
        }
    }
    // The pairs that touch between some samples: their contacts split, in pair order, the
    // still bodies' clips shared (released together at the end).
    if !touching.is_empty() {
        let mark = backend.arena_mark();
        let mut clips = ClipCache::new();
        for (k, p, contacts) in touching {
            let t_pair = std::time::Instant::now();
            // (A solids-only still mesh stands for the clip alone: split as without meshes.)
            let whole = meshes[k]
                .as_ref()
                .filter(|m| m.within.is_none())
                .map(|m| (m.moving.clone(), m.still.clone()));
            let split = split_contacts(
                backend,
                &tasks[k],
                whole.as_ref(),
                p,
                &contacts,
                &ctx,
                pose_at,
                &mut clips,
            );
            if t_pair.elapsed().as_secs_f64() > 1.0 {
                crate::ride_assembly::note(
                    &format!(
                        "    motion contact split #{} / #{} ({:?})",
                        tasks[k].i, tasks[k].j, split.status
                    ),
                    t_pair,
                );
            }
            resolved[k] = Some(split);
        }
        let _ = backend.arena_truncate(mark);
    }
    // In pair order.
    for slot in slots {
        match slot {
            Ok(k) => out.extend(resolved.get_mut(k).and_then(Option::take)),
            Err(p) => out.push(p),
        }
    }
    out
}

/// The most samples one pair's subdivision adds to a sweep ([`certify`]; a bound, never a
/// hang).
pub const SUBDIVISION_BUDGET: usize = 20_000;
/// The most times one sweep interval is halved for one pair ([`certify`]).
pub const SUBDIVISION_DEPTH: usize = 16;

/// How much further (relative) than across the whole interval the two halves of an interval
/// may carry a body before its samples no longer RESOLVE the motion between them
/// ([`interval_travel`]).
const RESOLVED: f64 = 0.25;

/// The thinnest slab (mm, each side of a contact's plane) a contact split ([`split_contacts`])
/// cuts the bodies at: the kernel's confusion tolerance (a cut closer to a face than that is
/// not a cut).
const SPLIT_EPS_MIN_MM: f64 = 1e-7;

/// The leftover travel (mm) from which the growth certificate ([`grows_within`]) asks for the
/// contact's area — above it, halving the interval is cheaper (at the subdivision's bound it
/// is always asked).
const GROWTH_ASK_MM: f64 = 0.01;

/// What one sample tells of a pair.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Probe {
    /// Apart by at least `bound` mm (finite: the boxes' gap, the meshes' distance — the cap
    /// when farther —, the kernel's separation; `0` for a contact). `seen`: the separation the
    /// report quotes as the nearest (`None` for a box gap: only measured separations are).
    /// `overlap`: a PROVEN bound (mm³) on the two bodies' common volume at this pose — `0`
    /// when apart, the kernel's common volume (or the meshes' proven bound) for a contact.
    Clear {
        bound: f64,
        seen: Option<f64>,
        overlap: f64,
    },
    /// An overlap above the allowance (mm³): a collision.
    Collide(f64),
    /// Could not be measured.
    Unmeasured,
}

impl Probe {
    /// Apart by at least `bound` mm (`seen`: the separation quoted as the nearest).
    fn apart(bound: f64, seen: Option<f64>) -> Probe {
        Probe::Clear {
            bound,
            seen,
            overlap: 0.0,
        }
    }

    /// In contact, the common volume at most `overlap` mm³.
    fn contact(overlap: f64) -> Probe {
        Probe::Clear {
            bound: 0.0,
            seen: Some(0.0),
            overlap: overlap.max(0.0),
        }
    }
}

/// One sample of a pair: the driver value, the moving body's relative pose, the world
/// placements of the pair's two members (`[i, j]`) and what the sample tells.
#[derive(Clone, Copy, Debug)]
struct Pt {
    q: f64,
    rel: Option<Transform>,
    world: [Option<Transform>; 2],
    probe: Probe,
}

/// Why [`certify`] left an interval uncertified.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Gap {
    /// A member still moves more than [`MOTION_STEP_MM`] across it (the sweep reached its
    /// sample cap and the pair's subdivision its bound).
    Coarse,
    /// Its midpoint still does not lie on one motion with its ends (a reversal or a turn the
    /// samples do not resolve, or the loops do not close there).
    Unresolved,
    /// Its ends' clearance still does not cover the travel between them, and no growth bound
    /// keeps the overlap between them within the allowance.
    Close,
}

/// How a pair's intervals came out of [`certify`].
#[derive(Clone, Debug, Default)]
struct Certification {
    /// A collision found at a subdivision sample: `(driver, overlap mm³)`.
    collision: Option<(f64, f64)>,
    /// The first subdivision sample that could not be measured (its driver value).
    unmeasured: Option<f64>,
    /// The first interval left uncertified (its ends' driver values) and why.
    uncertified: Option<(f64, f64, Gap)>,
    /// The fine, resolved intervals whose two ends both TOUCH, `[a, midpoint, b]` (the
    /// midpoint posed, not measured): finer samples touch as well, so they are not halved —
    /// only a split of the contact ([`split_contacts`]) certifies them.
    contacts: Vec<[Pt; 3]>,
    /// The nearest separation measured at a subdivision sample.
    nearest: Option<f64>,
    /// The subdivision samples taken.
    added: usize,
}

/// The samples [`certify`] asks for between two of a pair's.
trait Sampler {
    /// The pair's poses at driver values `qs` (each solved once per sweep), not measured.
    fn pose(&mut self, qs: &[f64]) -> Vec<Pt>;
    /// Measure posed samples (each `probe` filled in, in order).
    fn measure(&mut self, pts: &mut [Pt]);
    /// A bound (mm²) on the area of the moving body's REAL surface within `reach` mm of the
    /// still one at sample `p` ([`grows_within`]); `None` when unknown.
    fn near_area(&mut self, p: &Pt, reach: f64) -> Option<f64>;
    /// How the moving body moves past the still one between samples `a` and `b` by the PATH the
    /// sweep drives, where that bounds it ([`PathSweep::between`]).
    fn along(&self, _a: &Pt, _b: &Pt) -> Option<PathTravel> {
        None
    }
    /// A deforming-body proof supplies its own enclosure and may not use the
    /// rigid overlap-growth test. `None` selects the original rigid proof.
    fn bounded_interval(&mut self, _a: &Pt, _m: &Pt, _b: &Pt) -> Option<bool> {
        None
    }
}

/// A bound on how far any point of a body with box `b` (in its own frame) travels from pose
/// `m0` to pose `m1` along ONE screw motion: the largest corner displacement (the straight
/// chord) stretched to the ARC of the screw motion between the two poses — a point turning by
/// `θ` about an axis (and sliding along it) travels at most `(θ/2) / sin(θ/2)` times its
/// chord. Exact for a slide (`θ = 0`: the chord) and a pivot; the largest point travel is at a
/// corner. Between two samples the mechanism need not move along one screw motion:
/// [`interval_travel`] bounds an interval from its midpoint too.
fn travel_bound(b: &BBox, m0: &Transform, m1: &Transform) -> f64 {
    let r = m1.compose(&m0.inverse()).rot;
    let sin = 0.5
        * ((r[2][1] - r[1][2]).powi(2) + (r[0][2] - r[2][0]).powi(2) + (r[1][0] - r[0][1]).powi(2))
            .sqrt();
    let cos = 0.5 * (r[0][0] + r[1][1] + r[2][2] - 1.0);
    let half = 0.5 * sin.atan2(cos);
    let stretch = if half > 1e-12 { half / half.sin() } else { 1.0 };
    corner_travel(b, m0, m1) * stretch
}

/// A bound on how far any point of a body with box `b` (in its own frame) travels across an
/// interval whose ends place it at `a` and `z` and whose MEASURED midpoint places it at `m` —
/// never the ends' chord alone: a linkage can reverse between two samples and come back (the
/// chord 0), or carry a body round a circle without turning it (the chord shorter than the
/// arc). The halves' [`travel_bound`]s are the path through the midpoint; the bound is that
/// path stretched by its excess over the whole interval's, `2·halves − whole` (the whole for
/// one screw motion — a slide or a turn, whose halves add up to it — and above the arc of a
/// circle up to a half turn). `None` when the halves exceed the whole by more than
/// [`RESOLVED`]: the samples do not RESOLVE the motion there, so the interval is halved and
/// never certified on its ends.
fn interval_travel(b: &BBox, a: &Transform, m: &Transform, z: &Transform) -> Option<f64> {
    let whole = travel_bound(b, a, z);
    let halves = travel_bound(b, a, m) + travel_bound(b, m, z);
    (halves <= (1.0 + RESOLVED) * whole + 1e-9).then(|| whole.max(2.0 * halves - whole))
}

/// The most (mm) two poses of a pair that TOUCHES may leave unseen of the path between them
/// ([`PathTravel::hidden`]) for its contact to be split there ([`split_contacts`] reads the
/// contact's plane at the samples).
const HIDDEN_MM: f64 = 1e-6;

/// What is known of a body's motion across an interval whose midpoint is posed: the travel that
/// certifies it, and whether a contact may be split on its poses.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Across {
    /// No point of it travels further (mm); `None`: no bound.
    travel: Option<f64>,
    /// Whether the three poses show how it moves between them.
    resolved: bool,
}

impl Across {
    /// The body with box `b` (in its own frame) placed at `a`, `m` and `z`: the bound the poses
    /// give ([`interval_travel`]), and where the pair moves along a path (`along`) the path's own
    /// — the longer of the two, and the path's alone where the poses give none.
    fn of(
        b: &BBox,
        (a, m, z): (&Transform, &Transform, &Transform),
        along: Option<PathTravel>,
    ) -> Across {
        let posed = interval_travel(b, a, m, z);
        match along {
            None => Across {
                travel: posed,
                resolved: posed.is_some(),
            },
            Some(path) => Across {
                travel: Some(posed.map_or(path.travel, |t| t.max(path.travel))),
                resolved: posed.is_some() && path.hidden <= HIDDEN_MM,
            },
        }
    }
}

/// The distance between two boxes (`0` when they meet): a lower bound on the distance of
/// any two solids inside them.
fn box_gap(a: &BBox, b: &BBox) -> f64 {
    (0..3)
        .map(|k| {
            (a.min[k] - b.max[k])
                .max(b.min[k] - a.max[k])
                .max(0.0)
                .powi(2)
        })
        .sum::<f64>()
        .sqrt()
}

/// The GROWTH certificate of an interval `a`–`b` whose ends' clearances `x`, `y` do not cover
/// its travel bound `t`: a pose closer to `b`'s than `y` is clear, so every other one lies
/// within `t − y` of `a`'s — where the bodies shared at most `va` mm³ — and a body moved no
/// farther than `δ` gains at most `2·δ·A` mm³ of common volume, `A` the area of its surface
/// within `δ` of the other (twice the slab `δ·A`: the curvature and the edges of a tube that
/// thin). Certified when that stays within `lim` from either end. The area is asked for only
/// once `δ` is below [`GROWTH_ASK_MM`] or at the subdivision's bound (`last`).
#[allow(clippy::too_many_arguments)]
fn grows_within(
    sampler: &mut dyn Sampler,
    a: &Pt,
    b: &Pt,
    x: f64,
    y: f64,
    va: f64,
    vb: f64,
    t: f64,
    lim: f64,
    last: bool,
) -> bool {
    for (p, v, other) in [(a, va, y), (b, vb, x)] {
        let delta = (t - other).max(0.0);
        if v.is_nan() || v > lim {
            continue;
        }
        if delta <= 0.0 {
            return true;
        }
        if !last && delta > GROWTH_ASK_MM {
            continue;
        }
        if let Some(area) = sampler.near_area(p, delta) {
            if area.is_finite() && v + 2.0 * delta * area <= lim {
                return true;
            }
        }
    }
    false
}

/// Certify a pair between its samples `pts` (each measured, none colliding). Every interval's
/// midpoint is POSED (solved, not measured) first: the travel across the interval is bounded
/// from it ([`interval_travel`]), never from the ends' chord alone, and from the path the pair
/// moves along ([`Sampler::along`]). An interval is CERTIFIED
/// clear when its two ends' separation bounds together exceed that travel, or when the
/// overlap no pose in it can gain keeps within `allowance` ([`grows_within`]: a pair parting
/// from a contact). An interval left is HALVED — its midpoint measured — while it is coarse (a
/// member moves more than the step across it), unresolved, or has an end apart, at most
/// [`SUBDIVISION_DEPTH`] times and `budget` samples for the pair. Every interval of one depth
/// is halved at once: `sampler` measures the new samples in the order given. A collision at a
/// new sample ends it (the first in interval order). A fine, resolved interval whose two ends
/// both touch is not halved (finer samples touch as well): it is listed in
/// [`Certification::contacts`]. Anything else left is [`Certification::uncertified`] — never
/// a pass. Deterministic.
fn certify(
    pts: &[Pt],
    mbox: &BBox,
    lb: [Option<BBox>; 2],
    budget: usize,
    allowance: f64,
    sampler: &mut dyn Sampler,
) -> Certification {
    let mut out = Certification::default();
    // Whether a member's path across `a`–`b` (through the midpoint when it is placed) is
    // longer than the step.
    let coarse = |a: &Pt, m: &Pt, b: &Pt| {
        (0..2).any(|s| match (lb[s], a.world[s], b.world[s]) {
            (Some(l), Some(x), Some(y)) => {
                let path = match m.world[s] {
                    Some(w) => corner_travel(&l, &x, &w) + corner_travel(&l, &w, &y),
                    None => corner_travel(&l, &x, &y),
                };
                path > MOTION_STEP_MM
            }
            _ => false,
        })
    };
    let lim = allowance - crate::discharge::NEAR_BOUNDARY_EPSILON;
    let mut open: Vec<(Pt, Pt)> = pts.windows(2).map(|w| (w[0], w[1])).collect();
    for depth in 0..=SUBDIVISION_DEPTH {
        // The intervals of this depth with both ends measured.
        let mut todo: Vec<(Pt, Pt)> = Vec::with_capacity(open.len());
        for (a, b) in open.drain(..) {
            match (a.rel, b.rel, a.probe, b.probe) {
                (Some(_), Some(_), Probe::Clear { .. }, Probe::Clear { .. }) => todo.push((a, b)),
                // An end without a measurement (never kept): nothing certifies it.
                _ => {
                    out.unmeasured.get_or_insert(a.q);
                }
            }
        }
        if todo.is_empty() {
            break;
        }
        let qs: Vec<f64> = todo.iter().map(|(a, b)| 0.5 * (a.q + b.q)).collect();
        let mids = sampler.pose(&qs);
        let last = depth == SUBDIVISION_DEPTH;
        let mut halve: Vec<(Pt, Pt, Pt)> = Vec::new();
        for ((a, b), m) in todo.into_iter().zip(mids) {
            if let Some(proven) = sampler.bounded_interval(&a, &m, &b) {
                if !proven {
                    if !last && out.added + halve.len() < budget {
                        halve.push((a, m, b));
                    } else {
                        out.uncertified.get_or_insert((a.q, b.q, Gap::Unresolved));
                    }
                }
                continue;
            }
            let (
                Some(ra),
                Some(rb),
                Probe::Clear {
                    bound: x,
                    overlap: va,
                    ..
                },
                Probe::Clear {
                    bound: y,
                    overlap: vb,
                    ..
                },
            ) = (a.rel, b.rel, a.probe, b.probe)
            else {
                continue;
            };
            let across = m.rel.map_or(
                Across {
                    travel: None,
                    resolved: false,
                },
                |rm| Across::of(mbox, (&ra, &rm, &rb), sampler.along(&a, &b)),
            );
            let is_coarse = coarse(&a, &m, &b);
            if let Some(t) = across.travel {
                if x + y > t {
                    continue;
                }
                if grows_within(
                    sampler,
                    &a,
                    &b,
                    x,
                    y,
                    va,
                    vb,
                    t,
                    lim,
                    last || out.added + halve.len() >= budget,
                ) {
                    continue;
                }
            }
            if across.resolved && !is_coarse && x <= 0.0 && y <= 0.0 {
                out.contacts.push([a, m, b]);
            } else if !last && out.added + halve.len() < budget {
                halve.push((a, m, b));
            } else {
                let gap = if is_coarse {
                    Gap::Coarse
                } else if !across.resolved {
                    Gap::Unresolved
                } else {
                    Gap::Close
                };
                out.uncertified.get_or_insert((a.q, b.q, gap));
            }
        }
        if halve.is_empty() {
            break;
        }
        let mut ms: Vec<Pt> = halve.iter().map(|h| h.1).collect();
        sampler.measure(&mut ms);
        out.added += ms.len();
        for ((a, _, b), m) in halve.into_iter().zip(ms) {
            match m.probe {
                Probe::Collide(v) => {
                    out.collision = Some((m.q, v));
                    return out;
                }
                Probe::Unmeasured => {
                    out.unmeasured.get_or_insert(m.q);
                    continue;
                }
                Probe::Clear { seen, .. } => {
                    if let Some(s) = seen.filter(|s| s.is_finite()) {
                        out.nearest = Some(out.nearest.map_or(s, |n: f64| n.min(s)));
                    }
                }
            }
            open.push((a, m));
            open.push((m, b));
        }
    }
    out
}

/// What [`resolve_pair`] reads besides the pair: the sweep's driver values, every member's
/// world placements at each of them, the members' boxes in their own frames, their build
/// placements and display names.
struct PairContext<'a> {
    qs: &'a [f64],
    poses: &'a [&'a Vec<Option<Transform>>],
    local_boxes: &'a [Option<BBox>],
    base: &'a [Option<Transform>],
    names: &'a [String],
    /// Whether a member is swept with its panel nuts ([`PanelNuts::carried`]).
    carried: &'a [bool],
    /// What the sweep's paths say of the motion between two driver values.
    path: &'a PathSweep<'a>,
    /// Added to a driver value where a detail shows it: a `rail_along`'s home arc length
    /// (its coordinate is the travel from there; the reports show the arc length `s`).
    shown: f64,
}

/// The panel nuts the sweep carries with their panels (see [`check_motion`]), per member.
struct PanelNuts {
    /// Why a panel's nut could not be placed (its moving pairs are then unmeasured).
    trouble: Vec<Option<String>>,
    /// Whether the member's swept body includes its panel nuts.
    carried: Vec<bool>,
}

/// The pair's probe at the moving body's relative pose `r` when it needs no kernel: the
/// boxes' gap when they are apart, else the meshes' verdict when there are meshes and they
/// decide it (pure: runs in parallel). `None`: the kernel measures it ([`kernel_probes`]).
fn quick_probe(t: &PairTask, mesh: Option<&PairMeshes>, r: &Transform) -> Option<Probe> {
    let mb = moved_box(&t.mbox, r);
    if boxes_apart(&mb, &t.sbox, 0.1) {
        return Some(Probe::apart(box_gap(&mb, &t.sbox), None));
    }
    let m = mesh?;
    match m.within {
        None => mesh_probe(&m.moving.moved(r), &m.still),
        // A solids-only still mesh: only inside the clip box, read as the clip is read.
        Some(col) => {
            let reach = clip_reach(&mb, &col);
            if reach > 0.0 {
                mesh_probe(&m.moving.moved(r), &m.still).map(|p| capped(p, reach))
            } else {
                None
            }
        }
    }
}

/// The meshes' verdict on two placed bodies as a probe, `None` when they leave it to the
/// kernel (an undecided pose, or a proven collision whose volume the kernel reports).
fn mesh_probe(
    moving: &crate::collide::MeshInstance,
    still: &crate::collide::MeshInstance,
) -> Option<Probe> {
    use crate::collide::Verdict;
    match crate::collide::judge_overlap(moving, still, MOTION_ALLOWANCE_MM3, MOTION_DISTANCE_CAP_MM)
    {
        (Verdict::Apart(d), _) => Some(Probe::apart(d, Some(d))),
        (Verdict::Touch, v) => Some(Probe::contact(v)),
        (Verdict::Collide | Verdict::Unsure, _) => None,
    }
}

/// ONE kernel probe by the serial calls — the reference [`kernel_probes`] reads exactly as:
/// `moving` placed at `r`, its separation from `still` when that is positive (above
/// [`PROBE_APART_MM`]), else their common volume ([`volume_probe`]), the placed copy released
/// again.
#[cfg(test)]
fn kernel_probe_untimed(
    backend: &mut impl GeometryBackend,
    moving: Handle,
    still: Handle,
    r: &Transform,
) -> Probe {
    let mark = backend.arena_mark();
    let out = match crate::mechanism::place(backend, moving, r) {
        Err(_) => Probe::Unmeasured,
        Ok(placed) => match backend
            .separation(placed, still)
            .ok()
            .filter(|d| d.is_finite())
        {
            Some(d) if d > PROBE_APART_MM => Probe::apart(d, Some(d)),
            _ => match backend.common_volume(placed, still) {
                Ok(v) => volume_probe(v),
                Err(_) => Probe::Unmeasured,
            },
        },
    };
    let _ = backend.arena_truncate(mark);
    out
}

/// The separation above which a kernel probe reads two bodies as apart without measuring
/// their common volume ([`kernel_probes`]).
const PROBE_APART_MM: f64 = 1e-6;

/// The kernel's measurements of many INDEPENDENT probes at once (`jobs`: moving body, still
/// body, the moving one's relative pose), in order: each the moving body placed at its pose,
/// its separation from the still one when positive, else their common volume (a collision
/// above the allowance, else a contact). The backend answers the batch
/// ([`GeometryBackend::pair_queries_until`]) exactly as the serial calls would, whatever it
/// runs concurrently. A pose that is no proper rotation is unmeasured without a query (as
/// [`crate::mechanism::place`] refuses it). `until_collision`: the caller reads the probes
/// in order only up to the first collision — every probe up to it is `Some`, a probe after
/// it may be `None` (not measured); otherwise every probe is `Some`.
fn kernel_probes(
    backend: &mut impl GeometryBackend,
    jobs: &[(Handle, Handle, Transform)],
    until_collision: bool,
) -> Vec<Option<Probe>> {
    use crate::geom::{PairMeasure, PairQuery, Placement};
    if jobs.is_empty() {
        return Vec::new();
    }
    let started = std::time::Instant::now();
    let queries: Vec<Option<PairQuery>> = jobs
        .iter()
        .map(|&(moving, still, r)| {
            r.axis_angle().map(|(axis, angle)| PairQuery {
                a: moving,
                a_at: Some(Placement {
                    axis,
                    angle,
                    trans: r.trans,
                }),
                b: still,
                b_at: None,
                measure: PairMeasure::SeparationThenCommon {
                    apart_above: PROBE_APART_MM,
                },
            })
        })
        .collect();
    let asked: Vec<PairQuery> = queries.iter().flatten().copied().collect();
    let stop = |a: &crate::geom::PairAnswer| {
        until_collision && matches!(answer_probe(a), Probe::Collide(_))
    };
    let answers = backend.pair_queries_until(&asked, &stop);
    // The queries the kernel actually answered (a pose that is no proper rotation never
    // reaches it; a probe after the first collision may not either).
    let measured = answers.iter().filter(|a| a.is_some()).count() as u64;
    let mut answers = answers.into_iter();
    let probes: Vec<Option<Probe>> = queries
        .iter()
        .map(|q| match q {
            None => Some(Probe::Unmeasured),
            Some(_) => answers.next().flatten().map(|a| answer_probe(&a)),
        })
        .collect();
    use std::sync::atomic::Ordering;
    KERNEL_PROBES.fetch_add(measured, Ordering::Relaxed);
    KERNEL_PROBE_MICROS.fetch_add(started.elapsed().as_micros() as u64, Ordering::Relaxed);
    probes
}

/// A kernel probe's answer read as the serial calls are read: apart by the
/// separation when that is a finite value above [`PROBE_APART_MM`], else the common volume
/// ([`volume_probe`]); unmeasured when the moving body could not be placed or the common
/// volume could not be measured.
fn answer_probe(a: &crate::geom::PairAnswer) -> Probe {
    match (&a.first, &a.then) {
        (Ok(d), _) if d.is_finite() && *d > PROBE_APART_MM => Probe::apart(*d, Some(*d)),
        (_, Some(Ok(v))) => volume_probe(*v),
        _ => Probe::Unmeasured,
    }
}

/// A kernel common volume `v` (mm³) read as a probe, decided as the retention proof decides a
/// block: a value that is no measurement (not finite, or negative beyond round-off) or that
/// lies within [`crate::discharge::NEAR_BOUNDARY_EPSILON`] of the allowance (a knife-edge the
/// kernel's float noise could flip) is UNMEASURED — never a contact; above the allowance a
/// collision; else a contact (bound 0, overlapping by `v`).
fn volume_probe(v: f64) -> Probe {
    let eps = crate::discharge::NEAR_BOUNDARY_EPSILON;
    if !v.is_finite() || v < -eps || (v - MOTION_ALLOWANCE_MM3).abs() <= eps {
        Probe::Unmeasured
    } else if v > MOTION_ALLOWANCE_MM3 {
        Probe::Collide(v)
    } else {
        Probe::contact(v)
    }
}

/// The still body `s` clipped to the box `col`, and whether nothing of it is left there;
/// `None` when the kernel could not cut it (the whole body is measured then).
fn clip_still(backend: &mut impl GeometryBackend, s: Handle, col: &BBox) -> Option<(Handle, bool)> {
    let c = backend
        .box3(
            col.max[0] - col.min[0],
            col.max[1] - col.min[1],
            col.max[2] - col.min[2],
        )
        .and_then(|bx| backend.translate(bx, col.min[0], col.min[1], col.min[2]))
        .and_then(|bx| backend.intersect(s, bx))
        .ok()?;
    let empty = crate::geom::holds_nothing(backend, c);
    Some((c, empty))
}

/// The kernel probes of `t`'s moving body at the relative poses `rs` against its still body,
/// in order ([`kernel_probes`]: all at once) — each against the `clip` of it (the clipped
/// solid and the box it was clipped to) when the moving body's box lies inside that box at
/// that pose, else against the whole still body. A separation from the clip proves only
/// what the clip holds: still material outside the box is at least the gap from the moving
/// body's box to the clip box's nearest face (`reach`) away, so the bound is capped at
/// `reach` and a farther separation is no measured nearest one. (Any overlap lies inside
/// the moving body's box, so inside the clip: the common volume is the whole body's.)
/// `until_collision`: as [`kernel_probes`].
fn still_probes(
    backend: &mut impl GeometryBackend,
    t: &PairTask,
    clip: Option<(Handle, BBox)>,
    rs: &[Transform],
    until_collision: bool,
) -> Vec<Option<Probe>> {
    let mut caps: Vec<Option<f64>> = Vec::with_capacity(rs.len());
    let jobs: Vec<(Handle, Handle, Transform)> = rs
        .iter()
        .map(|r| {
            if let Some((c, col)) = clip {
                let reach = clip_reach(&moved_box(&t.mbox, r), &col);
                if reach > 0.0 {
                    caps.push(Some(reach));
                    return (t.m, c, *r);
                }
            }
            caps.push(None);
            (t.m, t.s, *r)
        })
        .collect();
    kernel_probes(backend, &jobs, until_collision)
        .into_iter()
        .zip(caps)
        .map(|(p, cap)| {
            p.map(|p| match cap {
                Some(reach) => capped(p, reach),
                None => p,
            })
        })
        .collect()
}

/// How far the box `mb` lies inside the box `col` (the least gap from one of its faces to
/// the facing face of `col`; not positive when it is not inside).
fn clip_reach(mb: &BBox, col: &BBox) -> f64 {
    (0..3)
        .map(|k| (mb.min[k] - col.min[k]).min(col.max[k] - mb.max[k]))
        .fold(f64::INFINITY, f64::min)
}

/// A probe of a CLIP read for the whole body ([`still_probes`]): material outside the clip
/// box is at least `reach` away, so a separation is capped at `reach` and a farther one is no
/// measured nearest.
fn capped(p: Probe, reach: f64) -> Probe {
    match p {
        Probe::Clear {
            bound,
            seen,
            overlap,
        } => Probe::Clear {
            bound: bound.min(reach),
            seen: seen.filter(|&s| s <= reach),
            overlap,
        },
        p => p,
    }
}

/// The margin (mm) by which a still body's non-solid geometry must lie outside a pair's clip
/// box for the mesh of its solids to stand for that clip ([`PairMeshes`]): far above any
/// B-rep tolerance (the boxes already include those) the clip's boolean could join it by.
const LOOSE_MARGIN_MM: f64 = 0.1;

/// The most (mm) of a pair's slack between samples its clip box covers ([`clip_box`]).
const CLIP_SLACK_MM: f64 = 10.0;

/// The box pair `t`'s kernel probes clip its still body to — the moving body's swept box
/// grown by 1 mm plus its slack between samples (at most [`CLIP_SLACK_MM`]) — and whether that clip is
/// cut at all (the still body's box more than twice its volume).
fn clip_box(t: &PairTask) -> (BBox, bool) {
    let m = 1.0 + t.slack.min(CLIP_SLACK_MM);
    let col = BBox {
        min: std::array::from_fn(|k| t.swept.min[k] - m),
        max: std::array::from_fn(|k| t.swept.max[k] + m),
    };
    let vol = |b: &BBox| {
        (0..3)
            .map(|k| (b.max[k] - b.min[k]).max(0.0))
            .product::<f64>()
    };
    let worth = vol(&t.sbox) > 2.0 * vol(&col);
    (col, worth)
}

/// Pair `t`'s collision meshes ([`PairMeshes`]): the moving body's and the still body's own,
/// else — a still body with non-solid geometry has no mesh of its own — where its kernel
/// probes measure its clip, the mesh of its SOLIDS, provided all of its non-solid geometry
/// lies provably outside the clip box; else none (the kernel measures every sample the boxes
/// leave).
fn pair_meshes(backend: &mut impl GeometryBackend, t: &PairTask) -> Option<PairMeshes> {
    let moving = backend.collision_mesh(t.m)?;
    if let Some(still) = backend.collision_mesh(t.s) {
        return Some(PairMeshes {
            moving,
            still,
            within: None,
        });
    }
    let (col, worth) = clip_box(t);
    if !worth {
        return None;
    }
    let solids = backend.solids_collision_mesh(t.s)?;
    boxes_apart(&solids.loose, &col, LOOSE_MARGIN_MM).then_some(PairMeshes {
        moving,
        still: solids.mesh,
        within: Some(col),
    })
}

/// A moving pair's collision meshes ([`check_pairs`]): the moving body's and the still
/// body's.
///
/// `within: Some(col)`: the still body holds NON-SOLID geometry (free shells, loose faces,
/// free edges), so it has no mesh of its own, and `still` is the mesh of its SOLIDS alone
/// ([`crate::collide::SolidsMesh`]), all of whose non-solid geometry lies provably (its
/// proven box, [`LOOSE_MARGIN_MM`] apart) outside `col`, the box the pair's kernel probes
/// clip it to ([`clip_box`]). Without meshes such a pair's probes measure that CLIP wherever
/// the moving body's box lies inside `col` ([`still_probes`]); a boolean keeps no face, edge
/// or vertex that does not meet the box, so the clip holds the still body's solids inside
/// `col` and nothing else — the solids the mesh is of — and the moving body lies inside `col`
/// too. So exactly there (and only there: elsewhere the kernel measures the whole body, its
/// non-solid geometry included) the mesh judges such a pose as it judges any meshed pair,
/// its separation capped at the reach as the clip's is ([`capped`]). The rest of the pair
/// runs as without meshes: the clip cut up front (the pair measured without meshes when it
/// cannot be cut, passed when nothing is left of it), the growth certificate on the kernel's
/// surface area, a contact split without meshes ([`resolve_pair`]). And as the non-solid
/// geometry's box lies wholly on one side of `col`, no closed free shell can surround any
/// part of it either.
#[derive(Clone)]
struct PairMeshes {
    moving: crate::collide::MeshInstance,
    still: crate::collide::MeshInstance,
    within: Option<BBox>,
}

/// The kernel side of a pair's probes: the still body clipped to the space the moving one
/// sweeps through it ([`still_probes`]) — cut up front without meshes, else once a sample the
/// meshes leave undecided needs the kernel (most pairs never do).
struct KernelSide {
    clip: Option<(Handle, BBox)>,
    /// The clip is still to be cut (at the first kernel probe).
    pending: bool,
    col: BBox,
    /// A LONG sweep (its swept box too large to clip the still body to, `clip_box`): the
    /// still body clipped per WINDOW of consecutive samples instead ([`sweep_windows`]),
    /// each cut at its first kernel probe; a pose whose moving box lies inside a window's
    /// box is probed against that window's clip.
    windows: Vec<Window>,
}

/// One window of a long sweep's kernel side ([`KernelSide::windows`]).
struct Window {
    col: BBox,
    /// `None`: not cut yet; `Some(None)`: could not be cut (the whole body is measured);
    /// `Some(Some((clip, empty)))`.
    clip: Option<Option<(Handle, bool)>>,
}

/// The windows of a long sweep ([`KernelSide::windows`]): consecutive samples of `t` grouped
/// while their moving boxes stay within twice the moving body's own extent (plus the margin
/// `m` all round), each window's box their union grown by `m`. Empty when that does not
/// make the windows small against the still body.
fn sweep_windows(t: &PairTask, m: f64) -> Vec<Window> {
    let extent = |b: &BBox| (0..3).map(|k| b.max[k] - b.min[k]).fold(0.0, f64::max);
    let limit = 2.0 * extent(&t.mbox) + 2.0 * m;
    let vol = |b: &BBox| {
        (0..3)
            .map(|k| (b.max[k] - b.min[k]).max(0.0))
            .product::<f64>()
    };
    let grow = |b: BBox| BBox {
        min: b.min.map(|v| v - m),
        max: b.max.map(|v| v + m),
    };
    let mut out: Vec<Window> = Vec::new();
    let mut cur: Option<BBox> = None;
    for r in t.rel.iter().flatten() {
        let b = moved_box(&t.mbox, r);
        cur = Some(match cur {
            Some(u) if extent(&union_box(&u, &b)) <= limit => union_box(&u, &b),
            Some(u) => {
                out.push(Window {
                    col: grow(u),
                    clip: None,
                });
                b
            }
            None => b,
        });
    }
    if let Some(u) = cur {
        out.push(Window {
            col: grow(u),
            clip: None,
        });
    }
    if out.len() < 2 || out.iter().any(|w| 2.0 * vol(&w.col) >= vol(&t.sbox)) {
        return Vec::new();
    }
    out
}

impl KernelSide {
    /// The kernel probes at the relative poses `rs` ([`still_probes`]), the clip cut first
    /// when it is still to be cut and there is one to measure.
    fn probes<B: GeometryBackend>(
        &mut self,
        backend: &mut B,
        t: &PairTask,
        rs: &[Transform],
        until_collision: bool,
    ) -> Vec<Option<Probe>> {
        if rs.is_empty() {
            return Vec::new();
        }
        if std::mem::take(&mut self.pending) {
            // (An empty clip: the meshes judged the rest; the whole body is measured.)
            if let Some((c, false)) = clip_still(backend, t.s, &self.col) {
                self.clip = Some((c, self.col));
            }
        }
        if self.windows.is_empty() {
            return still_probes(backend, t, self.clip, rs, until_collision);
        }
        // A long sweep: each pose against the clip of the window its moving box lies inside
        // (cut once); a window with nothing of the still body in it leaves the pose apart by
        // its reach; a pose inside no window against the whole body.
        let mut out: Vec<Option<Probe>> = vec![None; rs.len()];
        type Group = (Option<(Handle, BBox)>, Vec<usize>);
        let mut groups: Vec<Group> = Vec::new();
        for (i, r) in rs.iter().enumerate() {
            let mb = moved_box(&t.mbox, r);
            let w = self
                .windows
                .iter()
                .position(|w| clip_reach(&mb, &w.col) > 0.0);
            let clip = match w {
                None => None,
                Some(w) => {
                    let win = &mut self.windows[w];
                    let col = win.col;
                    match *win.clip.get_or_insert_with(|| {
                        WINDOW_CLIPS.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                        clip_still(backend, t.s, &col)
                    }) {
                        Some((_, true)) => {
                            let reach = clip_reach(&mb, &col);
                            out[i] = Some(Probe::apart(reach, None));
                            continue;
                        }
                        Some((c, false)) => Some((c, col)),
                        None => None,
                    }
                }
            };
            match groups.iter_mut().find(|(c, _)| *c == clip) {
                Some((_, v)) => v.push(i),
                None => groups.push((clip, vec![i])),
            }
        }
        for (clip, idx) in groups {
            let poses: Vec<Transform> = idx.iter().map(|&i| rs[i]).collect();
            // (Read in order by the caller: a group stops at its own first collision only
            // when the caller reads that far, so each group is measured in full.)
            for (i, p) in idx
                .into_iter()
                .zip(still_probes(backend, t, clip, &poses, false))
            {
                out[i] = p;
            }
        }
        let _ = until_collision;
        out
    }
}

/// The samples at driver values `qs` of pair `t`: its relative pose and its members' world
/// placements (each driver value solved once per sweep, `pose_at`), not measured.
fn pose_pts(
    t: &PairTask,
    ctx: &PairContext<'_>,
    pose_at: &mut dyn FnMut(f64) -> Option<Vec<Option<Transform>>>,
    qs: &[f64],
) -> Vec<Pt> {
    qs.iter()
        .map(|&q| {
            let at = pose_at(q);
            let (rel, world) = match &at {
                Some(p) => (
                    relative(ctx.base, p, t.i, t.j).map(|r| if t.inv { r.inverse() } else { r }),
                    [p.get(t.i).copied().flatten(), p.get(t.j).copied().flatten()],
                ),
                None => (None, [None, None]),
            };
            Pt {
                q,
                rel,
                world,
                probe: Probe::Unmeasured,
            }
        })
        .collect()
}

/// The [`Sampler`] of one moving pair: the new samples judged on the meshes in parallel,
/// then the kernel for what they leave undecided, in order.
struct PairSampler<'a, B: GeometryBackend> {
    backend: &'a mut B,
    t: &'a PairTask,
    mesh: Option<&'a PairMeshes>,
    ctx: &'a PairContext<'a>,
    pose_at: &'a mut dyn FnMut(f64) -> Option<Vec<Option<Transform>>>,
    kernel: &'a mut KernelSide,
    /// The kernel's surface area of the moving body (asked once, without meshes).
    area: Option<Option<f64>>,
}

impl<B: GeometryBackend> Sampler for PairSampler<'_, B> {
    fn pose(&mut self, qs: &[f64]) -> Vec<Pt> {
        pose_pts(self.t, self.ctx, self.pose_at, qs)
    }

    fn along(&self, a: &Pt, b: &Pt) -> Option<PathTravel> {
        self.t.along(self.ctx.path, a, b)
    }

    fn measure(&mut self, pts: &mut [Pt]) {
        let (t, mesh) = (self.t, self.mesh);
        let quick: Vec<Option<Probe>> = {
            use rayon::prelude::*;
            pts.par_iter()
                .map(|p| p.rel.as_ref().and_then(|r| quick_probe(t, mesh, r)))
                .collect()
        };
        // The samples the meshes leave undecided: measured by the kernel all at once.
        let asked: Vec<Transform> = pts
            .iter()
            .zip(&quick)
            .filter_map(|(p, q)| if q.is_none() { p.rel } else { None })
            .collect();
        let mut measured = self
            .kernel
            .probes(self.backend, t, &asked, false)
            .into_iter();
        for (p, quick) in pts.iter_mut().zip(quick) {
            if p.rel.is_some() {
                p.probe =
                    quick.unwrap_or_else(|| measured.next().flatten().unwrap_or(Probe::Unmeasured));
            }
        }
    }

    fn near_area(&mut self, p: &Pt, reach: f64) -> Option<f64> {
        let r = p.rel?;
        // (A solids-only still mesh stands for the clip alone: the area as without meshes.)
        if let Some(m) = self.mesh.filter(|m| m.within.is_none()) {
            return crate::collide::near_area(&m.moving.moved(&r), &m.still, reach);
        }
        if self.area.is_none() {
            self.area = Some(
                self.backend
                    .surface_area(self.t.m)
                    .ok()
                    .filter(|a| a.is_finite() && *a >= 0.0),
            );
        }
        self.area.flatten()
    }
}

/// How [`resolve_pair`] left a pair: decided, or certified but for the intervals whose two
/// ends both touch ([`split_contacts`] decides those).
#[derive(Debug)]
enum Resolved {
    Done(PairMotion),
    Contacts(PairMotion, Vec<[Pt; 3]>),
}

/// One moving pair's verdict over the sweep: every sample measured (on the meshes when
/// there are some — `judged` — else by the kernel against the still body clipped to the
/// space the moving one sweeps), the first collision a FAIL, an unmeasured sample
/// INDETERMINATE, else the intervals [`certify`]d, subdividing with `pose_at`.
fn resolve_pair<B: GeometryBackend>(
    backend: &mut B,
    t: &PairTask,
    mesh: Option<&PairMeshes>,
    judged: Option<Vec<MeshSample>>,
    ctx: &PairContext<'_>,
    pose_at: &mut dyn FnMut(f64) -> Option<Vec<Option<Transform>>>,
) -> Resolved {
    let mark = backend.arena_mark();
    let result = PairMotion {
        a: t.i,
        b: t.j,
        status: Status::Pass,
        certified: true,
        min_separation: None,
        at: None,
        detail: String::new(),
    };
    // The kernel probes measure the still body clipped to the swept box (+1 mm, + the
    // moving body's slack between samples, at most 10 mm), capped at its margin
    // ([`still_probes`]). Without meshes the clip is cut here; with meshes only once a sample
    // the meshes leave undecided needs the kernel (most pairs never do). A mesh of the still
    // body's solids alone stands for that clip only ([`PairMeshes`]): the pair runs as
    // without meshes, the clip cut here — measured without meshes when it cannot be.
    let (col, worth) = clip_box(t);
    let solids_only = mesh.is_some_and(|m| m.within.is_some());
    let (mut mesh, mut judged) = (mesh, judged);
    let mut kernel = KernelSide {
        clip: None,
        pending: worth && judged.is_some() && !solids_only,
        col,
        windows: if worth || solids_only {
            Vec::new()
        } else {
            sweep_windows(t, 1.0 + t.slack.min(CLIP_SLACK_MM))
        },
    };
    if worth && (judged.is_none() || solids_only) {
        match clip_still(backend, t.s, &col) {
            Some((c, empty)) => {
                if !empty {
                    kernel.clip = Some((c, col));
                } else if t.slack <= CLIP_SLACK_MM {
                    let _ = backend.arena_truncate(mark);
                    return Resolved::Done(result); // nothing of the still body where the other one moves
                }
                // (Empty, but between two samples the other one may leave the box: the whole
                // body is measured.)
            }
            None => {
                (mesh, judged) = (None, None);
            }
        }
    }
    let mut pts: Vec<Pt> = Vec::with_capacity(t.rel.len());
    let mut unmeasured = false;
    // What the boxes and the meshes decide; the samples they leave to the kernel are measured
    // all at once ([`KernelSide::probes`]) — read in sample order below, the first collision
    // ending the pair as before (no sample after it is read).
    let decided: Vec<Option<Probe>> = t
        .rel
        .iter()
        .enumerate()
        .map(
            |(k, r)| match (r, judged.as_ref().and_then(|j| j.get(k).copied())) {
                (None, _) | (_, Some(MeshSample::Missing)) => Some(Probe::Unmeasured),
                (Some(_), Some(MeshSample::BoxApart(g))) => Some(Probe::apart(g, None)),
                (Some(_), Some(MeshSample::Apart(d))) => Some(Probe::apart(d, Some(d))),
                (Some(_), Some(MeshSample::Capped(reach))) => Some(Probe::apart(reach, None)),
                (Some(_), Some(MeshSample::Touch(v))) => Some(Probe::contact(v)),
                (Some(_), Some(MeshSample::Kernel)) => None,
                (Some(r), None) => quick_probe(t, None, r),
            },
        )
        .collect();
    let asked: Vec<Transform> = t
        .rel
        .iter()
        .zip(&decided)
        .filter_map(|(r, d)| if d.is_none() { *r } else { None })
        .collect();
    let mut measured = kernel.probes(backend, t, &asked, true).into_iter();
    for (k, (r, decided)) in t.rel.iter().zip(decided).enumerate() {
        // (A sample the kernel left unmeasured lies past a collision: never read.)
        let probe =
            decided.unwrap_or_else(|| measured.next().flatten().unwrap_or(Probe::Unmeasured));
        if let Probe::Collide(v) = probe {
            let _ = backend.arena_truncate(mark);
            return Resolved::Done(collided(result, t, ctx, ctx.qs[k], v));
        }
        unmeasured |= probe == Probe::Unmeasured;
        let world = |m: usize| ctx.poses.get(k).and_then(|p| p.get(m).copied().flatten());
        pts.push(Pt {
            q: ctx.qs[k],
            rel: *r,
            world: [world(t.i), world(t.j)],
            probe,
        });
    }
    let seen: Option<f64> = pts
        .iter()
        .filter_map(|p| match p.probe {
            Probe::Clear { seen: Some(s), .. } if s.is_finite() => Some(s),
            _ => None,
        })
        .fold(None, |m: Option<f64>, d| Some(m.map_or(d, |m| m.min(d))));
    let mut result = result;
    if unmeasured {
        let _ = backend.arena_truncate(mark);
        result.status = Status::Indeterminate;
        result.certified = false;
        result.min_separation = seen;
        result.detail = "some samples could not be measured; not reported clear".into();
        return Resolved::Done(result);
    }
    let lb = [
        ctx.local_boxes.get(t.i).copied().flatten(),
        ctx.local_boxes.get(t.j).copied().flatten(),
    ];
    let c = {
        let mut sampler = PairSampler {
            backend: &mut *backend,
            t,
            mesh,
            ctx,
            pose_at,
            kernel: &mut kernel,
            area: None,
        };
        certify(
            &pts,
            &t.mbox,
            lb,
            SUBDIVISION_BUDGET,
            MOTION_ALLOWANCE_MM3,
            &mut sampler,
        )
    };
    let _ = backend.arena_truncate(mark);
    if let Some((q, v)) = c.collision {
        return Resolved::Done(collided(result, t, ctx, q, v));
    }
    result.min_separation = match (seen, c.nearest) {
        (Some(a), Some(b)) => Some(a.min(b)),
        (a, b) => a.or(b),
    };
    if let Some(q) = c.unmeasured {
        result.status = Status::Indeterminate;
        result.certified = false;
        result.detail = format!(
            "the sample at driver {:.4} (between two samples, to certify the interval) could not be measured; not reported clear",
            q + ctx.shown
        );
        return Resolved::Done(result);
    }
    if let Some((a, b, gap)) = c.uncertified {
        result.status = Status::Indeterminate;
        result.certified = false;
        let why = match gap {
            Gap::Coarse => format!(
                "the sweep reached its {MAX_SAMPLES}-sample cap and the pair's subdivision ({SUBDIVISION_BUDGET} samples, {SUBDIVISION_DEPTH} halvings) still leaves a step there above {MOTION_STEP_MM}mm"
            ),
            Gap::Unresolved => format!(
                "the samples do not resolve the motion there (the pose halfway between does not lie on one motion with them) after {SUBDIVISION_DEPTH} halvings"
            ),
            Gap::Close => format!(
                "their clearance does not cover the travel between them after {SUBDIVISION_DEPTH} halvings"
            ),
        };
        result.detail = format!(
            "not certified clear between the samples at driver {:.4} and {:.4}: {why}, so a contact between them is not ruled out; left indeterminate, not reported clear",
            a + ctx.shown,
            b + ctx.shown
        );
        return Resolved::Done(result);
    }
    result.detail = certified_detail(result.min_separation, false);
    if c.contacts.is_empty() {
        Resolved::Done(result)
    } else {
        Resolved::Contacts(result, c.contacts)
    }
}

/// The detail of a pair certified clear (`split`: across a flush contact, on both sides of
/// its plane).
fn certified_detail(nearest: Option<f64>, split: bool) -> String {
    let how = if split {
        "certified; touching flush between samples, clear on both sides of the contact's plane"
    } else {
        "certified"
    };
    match nearest {
        Some(d) if d >= MOTION_DISTANCE_CAP_MM => format!(
            "clear over the whole motion ({how}; nearest beyond {MOTION_DISTANCE_CAP_MM:.3}mm)"
        ),
        Some(d) => format!("clear over the whole motion ({how}; nearest {d:.3}mm)"),
        None => format!("clear over the whole motion ({how})"),
    }
}

/// `result` turned into the pair's collision at driver `q` (`v` mm³ of overlap).
fn collided(
    mut result: PairMotion,
    t: &PairTask,
    ctx: &PairContext<'_>,
    q: f64,
    v: f64,
) -> PairMotion {
    let name = |m: usize| ctx.names.get(m).cloned().unwrap_or_default();
    result.status = Status::Fail;
    result.certified = false;
    result.at = Some(q + ctx.shown);
    let with_nut: String = [t.i, t.j]
        .iter()
        .filter(|&&m| ctx.carried.get(m).copied().unwrap_or(false))
        .map(|&m| format!("; `{}` with its panel nut", name(m)))
        .collect();
    result.detail = format!(
        "`{}` and `{}` collide at driver {:.4} ({v:.4}mm³ overlap{with_nut})",
        name(t.i),
        name(t.j),
        q + ctx.shown
    );
    result
}

/// A body of a contact split ([`split_contacts`]): a kernel clip of one of the pair's bodies,
/// its collision mesh (when it has one), or nothing (the clip is empty).
#[derive(Clone)]
struct ClipBody {
    handle: Handle,
    mesh: Option<crate::collide::MeshInstance>,
}

/// The still bodies' clips of the contact splits, shared by every pair on the same plane:
/// `(still body, plane n·x ≥ c)` → the clip (`None`: nothing of it there) or why it could not
/// be cut.
type ClipCache = std::collections::BTreeMap<(usize, [i64; 4]), Result<Option<ClipBody>, String>>;

/// The half-space `n · x ≥ c` (`n` unit) as a solid box covering all of `around` on its side.
pub(crate) fn half_space(
    backend: &mut impl GeometryBackend,
    n: [f64; 3],
    c: f64,
    around: &BBox,
) -> crate::geom::GeometryResult<Handle> {
    let centre: [f64; 3] = std::array::from_fn(|k| 0.5 * (around.min[k] + around.max[k]));
    let diag = (0..3)
        .map(|k| (around.max[k] - around.min[k]).powi(2))
        .sum::<f64>()
        .sqrt();
    let off = n[0] * centre[0] + n[1] * centre[1] + n[2] * centre[2] - c;
    let l = 4.0 * (diag + 1.0) + 2.0 * off.abs();
    // A frame (u, v, n): u along the axis farthest from n.
    let k = (0..3)
        .min_by(|&a, &b| n[a].abs().total_cmp(&n[b].abs()))
        .unwrap_or(0);
    let mut e = [0.0; 3];
    e[k] = 1.0;
    let cross = |a: [f64; 3], b: [f64; 3]| {
        [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ]
    };
    let u = cross(e, n);
    let un = (u[0] * u[0] + u[1] * u[1] + u[2] * u[2]).sqrt();
    let u = [u[0] / un, u[1] / un, u[2] / un];
    let v = cross(n, u);
    let p0: [f64; 3] = std::array::from_fn(|k| centre[k] - off * n[k]);
    let frame = Transform {
        rot: [[u[0], v[0], n[0]], [u[1], v[1], n[1]], [u[2], v[2], n[2]]],
        trans: p0,
    };
    let bx = backend.box3(l, l, l)?;
    let bx = backend.translate(bx, -0.5 * l, -0.5 * l, 0.0)?;
    crate::mechanism::place(backend, bx, &frame)
}

/// Body `h` (its box `around`) clipped to the half-space `n · x ≥ c`, with its collision
/// mesh; `None` when nothing of it is there, `Err` when the kernel could not cut or measure it.
fn clip_body(
    backend: &mut impl GeometryBackend,
    h: Handle,
    around: &BBox,
    n: [f64; 3],
    c: f64,
) -> Result<Option<ClipBody>, String> {
    let hs = half_space(backend, n, c, around).map_err(|e| e.message)?;
    let cut = backend.intersect(h, hs).map_err(|e| e.message)?;
    let v = backend.volume(cut).map_err(|e| e.message)?;
    if !v.is_finite() {
        return Err("its clip's volume is no measurement".into());
    }
    if v <= 1e-12 {
        return if backend.has_open_surface(cut).map_err(|e| e.message)? {
            Err("its clip holds an open surface, which has no volume".into())
        } else {
            Ok(None)
        };
    }
    let mesh = if crate::collide::enabled() {
        backend.collision_mesh(cut)
    } else {
        None
    };
    Ok(Some(ClipBody { handle: cut, mesh }))
}

/// How far (mm) the plane `n · x = const` of the still body's frame moves for the moving body
/// between poses `r0` and `r`, at its box's corners `b` (in its own frame): the largest normal
/// displacement of a corner (`0` for a motion within the plane — a slide or a turn on it).
fn plane_drift(b: &BBox, n: [f64; 3], r0: &Transform, r: &Transform) -> f64 {
    let mut d: f64 = 0.0;
    for &x in &[b.min[0], b.max[0]] {
        for &y in &[b.min[1], b.max[1]] {
            for &z in &[b.min[2], b.max[2]] {
                let (p, q) = (r0.apply([x, y, z]), r.apply([x, y, z]));
                d = d.max(
                    (n[0] * (q[0] - p[0]) + n[1] * (q[1] - p[1]) + n[2] * (q[2] - p[2])).abs(),
                );
            }
        }
    }
    d
}

/// The [`Sampler`] of one side of a contact split: the moving body (or its part below the
/// contact's plane) against the still body (or its part above it), on their meshes when both
/// have one, else (or when they leave it undecided) by the kernel. For the moving body's part
/// a sample whose plane drifts more than `drift.2` from the clip's pose is no pose of the split
/// (its `rel` dropped: unmeasured, never certified).
struct SplitSampler<'a, B: GeometryBackend> {
    backend: &'a mut B,
    t: &'a PairTask,
    ctx: &'a PairContext<'a>,
    pose_at: &'a mut dyn FnMut(f64) -> Option<Vec<Option<Transform>>>,
    moving: (Handle, Option<crate::collide::MeshInstance>),
    still: (Handle, Option<crate::collide::MeshInstance>),
    drift: &'a [([f64; 3], Transform, f64)],
}

impl<B: GeometryBackend> SplitSampler<'_, B> {
    fn keep(&self, mut p: Pt) -> Pt {
        if let Some(r) = p.rel {
            if self
                .drift
                .iter()
                .any(|(n, r0, lim)| plane_drift(&self.t.mbox, *n, r0, &r) > *lim)
            {
                p.rel = None;
            }
        }
        p
    }
}

impl<B: GeometryBackend> Sampler for SplitSampler<'_, B> {
    fn pose(&mut self, qs: &[f64]) -> Vec<Pt> {
        pose_pts(self.t, self.ctx, self.pose_at, qs)
            .into_iter()
            .map(|p| self.keep(p))
            .collect()
    }

    fn along(&self, a: &Pt, b: &Pt) -> Option<PathTravel> {
        self.t.along(self.ctx.path, a, b)
    }

    fn measure(&mut self, pts: &mut [Pt]) {
        let quick: Vec<Option<Probe>> = match (&self.moving.1, &self.still.1) {
            (Some(mm), Some(sm)) => {
                use rayon::prelude::*;
                pts.par_iter()
                    .map(|p| p.rel.as_ref().and_then(|r| mesh_probe(&mm.moved(r), sm)))
                    .collect()
            }
            _ => vec![None; pts.len()],
        };
        // The samples the meshes leave undecided: measured by the kernel all at once.
        let jobs: Vec<(Handle, Handle, Transform)> = pts
            .iter()
            .zip(&quick)
            .filter_map(|(p, q)| match (p.rel, q) {
                (Some(r), None) => Some((self.moving.0, self.still.0, r)),
                _ => None,
            })
            .collect();
        let mut measured = kernel_probes(self.backend, &jobs, false).into_iter();
        for (p, quick) in pts.iter_mut().zip(quick) {
            p.probe = match (p.rel, quick) {
                (None, _) => Probe::Unmeasured,
                (Some(_), Some(q)) => q,
                (Some(_), None) => measured.next().flatten().unwrap_or(Probe::Unmeasured),
            };
        }
    }

    fn near_area(&mut self, p: &Pt, reach: f64) -> Option<f64> {
        let r = p.rel?;
        match (&self.moving.1, &self.still.1) {
            (Some(mm), Some(sm)) => crate::collide::near_area(&mm.moved(&r), sm, reach),
            _ => None,
        }
    }
}

/// Certify the intervals [`resolve_pair`] left because both their ends TOUCH — a carriage on
/// its guide, a screw's shoulder resting on its support — by SPLITTING the contact: at the
/// plane `n · x = c` the two bodies touch flush in (found on the meshes at the first such
/// sample, `n` out of the still body), every common point of the two lies either in the
/// still body's part above the plane (`S⁺`: above `c + ε`), or in the moving body's part
/// below it (`M⁻`: below `c − ε`, clipped in its own frame at that sample's pose), or in the
/// slab between — and the slab holds at most `2.5·ε·A` mm³ of the moving body (`A` its box's
/// projection on the plane, `ε` chosen so that this is a sixth of the allowance) while the
/// plane stays put for it within `ε/4` (checked at every sample used). So the pair is clear
/// between two touching samples when the moving body is certified clear of `S⁺`, and `M⁻` of
/// the still body ([`certify`], within half the allowance left each) — the contact itself is
/// in neither: a narrow stop on the guide is in `S⁺` and is found. A side whose two parts
/// still touch (a key on its tunnel's floor that also meets the tunnel's wall) is split the
/// same way again, at its own flush plane and within its share of the allowance, every plane
/// the moving part was clipped at staying put — at most [`SPLIT_DEPTH`] planes deep, never at
/// a plane split at before. Which plane is split at ([`crate::collide::contact_plane`]: one
/// the moving body lies flush in first) only chooses the certificate tried. Anything
/// else is INDETERMINATE (never a pass); a collision of either part is the pair's. The still
/// bodies' clips are shared (`clips`).
#[allow(clippy::too_many_arguments)]
fn split_contacts<B: GeometryBackend>(
    backend: &mut B,
    t: &PairTask,
    mesh: Option<&(crate::collide::MeshInstance, crate::collide::MeshInstance)>,
    mut result: PairMotion,
    contacts: &[[Pt; 3]],
    ctx: &PairContext<'_>,
    pose_at: &mut dyn FnMut(f64) -> Option<Vec<Option<Transform>>>,
    clips: &mut ClipCache,
) -> PairMotion {
    let Some([first, _, _]) = contacts.first().copied() else {
        return result;
    };
    let fail = |result: &mut PairMotion, a: f64, b: f64, why: &str| {
        result.status = Status::Indeterminate;
        result.certified = false;
        result.detail = format!(
            "they touch from driver {:.4} to {:.4} and the contact is not proven to stay one between the samples ({why}); left indeterminate, not reported clear",
            a + ctx.shown,
            b + ctx.shown
        );
    };
    // The touching stretch of the sweep.
    let a0 = contacts
        .iter()
        .map(|c| c[0].q)
        .fold(f64::INFINITY, f64::min);
    let b0 = contacts
        .iter()
        .map(|c| c[2].q)
        .fold(f64::NEG_INFINITY, f64::max);
    // The plane is found on the meshes — also with the mesh judge switched off: which plane
    // the bodies are split at decides nothing (the split holds at any plane); the two sides
    // are then measured by the kernel.
    let plane_meshes = match mesh {
        Some(m) => Some(m.clone()),
        None => backend.collision_mesh(t.m).zip(backend.collision_mesh(t.s)),
    };
    let (Some((mi, si)), Some(r0)) = (plane_meshes, first.rel) else {
        fail(
            &mut result,
            a0,
            b0,
            "no collision meshes to find the contact's plane",
        );
        return result;
    };
    let Some((n, c)) = crate::collide::contact_plane(&mi.moved(&r0), &si, &[]) else {
        fail(&mut result, a0, b0, "they touch in no flush plane");
        return result;
    };
    let judged = mesh.is_some();
    let bodies = (
        SplitBody {
            handle: t.m,
            mesh: Some(mi),
            whole: true,
        },
        SplitBody {
            handle: t.s,
            mesh: Some(si),
            whole: true,
        },
    );
    let mut split = Split {
        backend,
        t,
        ctx,
        pose_at,
        clips,
        judged,
    };
    match split.runs(
        bodies,
        &[],
        &[],
        contacts,
        (r0, n, c),
        MOTION_ALLOWANCE_MM3,
        0,
    ) {
        Ok(()) => {
            result.detail = certified_detail(result.min_separation, true);
            result
        }
        Err(SplitEnd::Collided(q, v)) => collided(result, t, ctx, q, v),
        Err(SplitEnd::Open(a, b, why)) => {
            fail(&mut result, a, b, &why);
            result
        }
    }
}

/// How many times a contact split ([`split_contacts`]) may split a side that still touches
/// again, at that side's own contact (a key on its tunnel's floor that also meets the
/// tunnel's wall: two planes).
const SPLIT_DEPTH: usize = 3;

/// One body of a contact split: its handle (the pair's body or a clip of it, in that body's
/// own frame), the mesh its contact planes are found on, and whether it is the pair's whole
/// body (whose mesh judges its samples only when the pair is judged on meshes at all).
#[derive(Clone)]
struct SplitBody {
    handle: Handle,
    mesh: Option<crate::collide::MeshInstance>,
    whole: bool,
}

/// How a contact split ended when it did not certify: a collision `(driver, mm³)`, or the
/// stretch `(a, b)` left open and why.
enum SplitEnd {
    Collided(f64, f64),
    Open(f64, f64, String),
}

/// The state of one pair's contact split.
struct Split<'s, 'c, B: GeometryBackend> {
    backend: &'s mut B,
    t: &'s PairTask,
    ctx: &'s PairContext<'c>,
    pose_at: &'s mut dyn FnMut(f64) -> Option<Vec<Option<Transform>>>,
    clips: &'s mut ClipCache,
    judged: bool,
}

impl<B: GeometryBackend> Split<'_, '_, B> {
    /// The slab of a contact split for a moving body too wide for its box bound: the
    /// thickest `ε` (from `10⁻⁴` mm down to [`SPLIT_EPS_MIN_MM`]) whose slab — the body's
    /// material within `1.25·ε` of its plane `nm · p = cm`, measured by the kernel — holds at
    /// most a sixth of `allowance`, with that volume; `None` when none does or it cannot be
    /// measured.
    fn measured_slab(
        &mut self,
        body: Handle,
        nm: [f64; 3],
        cm: f64,
        allowance: f64,
    ) -> Option<(f64, f64)> {
        let around = self.t.mbox;
        let mut eps = 1e-4_f64;
        while eps >= SPLIT_EPS_MIN_MM {
            let w = 1.25 * eps;
            let b = &mut *self.backend;
            let above = half_space(b, nm, cm - w, &around).ok()?;
            let below = half_space(b, nm.map(|v| -v), -(cm + w), &around).ok()?;
            let part = b.intersect(body, above).ok()?;
            let part = b.intersect(part, below).ok()?;
            let v = b.volume(part).ok()?;
            if !v.is_finite() {
                return None;
            }
            if v <= allowance / 6.0 {
                // (A sheet in it has no volume to weigh.)
                if b.has_open_surface(part).ok()? {
                    return None;
                }
                return Some((eps, v.max(0.0)));
            }
            eps *= 0.1;
        }
        None
    }

    /// Certify the touching intervals `contacts` of `moving` against `still` by splitting them
    /// at their flush plane `n · x = c` (found at relative pose `r0`) within `allowance` mm³,
    /// every plane the moving part was clipped at so far staying put (`drift`). A side that
    /// still touches is split again at its own plane, [`SPLIT_DEPTH`] levels deep — never at
    /// one of the planes split at before (`cut`, the world planes of the enclosing splits).
    #[allow(clippy::too_many_arguments)]
    fn runs(
        &mut self,
        (moving, still): (SplitBody, SplitBody),
        drift: &[([f64; 3], Transform, f64)],
        cut: &[([f64; 3], f64)],
        contacts: &[[Pt; 3]],
        (r0, n, c): (Transform, [f64; 3], f64),
        allowance: f64,
        depth: usize,
    ) -> Result<(), SplitEnd> {
        let t = self.t;
        let a0 = contacts
            .iter()
            .map(|c| c[0].q)
            .fold(f64::INFINITY, f64::min);
        let b0 = contacts
            .iter()
            .map(|c| c[2].q)
            .fold(f64::NEG_INFINITY, f64::max);
        let open = |a: f64, b: f64, why: &str| Err(SplitEnd::Open(a, b, why.to_string()));
        // The planes split at so far, this one with them: a deeper split skips them all.
        let mut cut_here = cut.to_vec();
        cut_here.push((n, c));
        // The plane in the moving body's frame at `r0`: `nm · p = cm`.
        let rt = r0.rot;
        let nm: [f64; 3] =
            std::array::from_fn(|k| rt[0][k] * n[0] + rt[1][k] * n[1] + rt[2][k] * n[2]);
        let cm = c - (n[0] * r0.trans[0] + n[1] * r0.trans[1] + n[2] * r0.trans[2]);
        let size: [f64; 3] = std::array::from_fn(|k| (t.mbox.max[k] - t.mbox.min[k]).max(0.0));
        let area = 1.1
            * (nm[0].abs() * size[1] * size[2]
                + nm[1].abs() * size[0] * size[2]
                + nm[2].abs() * size[0] * size[1]);
        // The slab's share: `2.5·ε·A` by the moving body's box, `ε` a sixth of the allowance.
        // A body too wide for that has its slab MEASURED instead: its material within
        // `1.25·ε` of the plane (in its own frame — the plane stays put within `ε/4` for it).
        let analytic = (allowance / (15.0 * area.max(1e-9))).min(1e-3);
        let (eps, slab) = if analytic >= SPLIT_EPS_MIN_MM {
            (analytic, 2.5 * analytic * area)
        } else {
            match self.measured_slab(moving.handle, nm, cm, allowance) {
                Some(found) => found,
                None => {
                    return open(a0, b0, "the moving body is too wide for the slab at the contact's plane to stay within the allowance");
                }
            }
        };
        let part_allowance = 0.5 * (allowance - slab);
        if crate::ride_assembly::profiling() {
            eprintln!(
                "[assembly-profile]       split #{} / #{} depth {depth}: plane n {:?} c {c:.4} (driver {a0:.4}..{b0:.4}), ε {eps:.1e}, slab {slab:.2e} of {allowance:.2e} mm³",
                t.i,
                t.j,
                n.map(|v| (v * 1e4).round() / 1e4)
            );
        }
        let key = (
            still.handle.0,
            [n[0], n[1], n[2], c + eps].map(|v| (v * 1e9).round() as i64),
        );
        let upper = match self.clips.get(&key) {
            Some(u) => u.clone(),
            None => {
                let u = clip_body(self.backend, still.handle, &t.sbox, n, c + eps);
                self.clips.insert(key, u.clone());
                u
            }
        };
        let upper = match upper {
            Ok(u) => u,
            Err(why) => {
                return open(
                    a0,
                    b0,
                    &format!("the still body could not be cut at the plane: {why}"),
                );
            }
        };
        let lower = match clip_body(
            self.backend,
            moving.handle,
            &t.mbox,
            nm.map(|v| -v),
            -(cm - eps),
        ) {
            Ok(l) => l,
            Err(why) => {
                return open(
                    a0,
                    b0,
                    &format!("the moving body could not be cut at the plane: {why}"),
                );
            }
        };
        let lb = [
            self.ctx.local_boxes.get(t.i).copied().flatten(),
            self.ctx.local_boxes.get(t.j).copied().flatten(),
        ];
        // The touching intervals in runs of consecutive ones (each sample of a run measured
        // once a side).
        let mut runs: Vec<Vec<Pt>> = Vec::new();
        for [a, _, b] in contacts {
            match runs.last_mut() {
                Some(run) if run.last().is_some_and(|p| p.q == a.q) => run.push(*b),
                _ => runs.push(vec![*a, *b]),
            }
        }
        let judged = self.judged;
        let measuring = |b: &SplitBody| {
            if b.whole && !judged {
                None
            } else {
                b.mesh.clone()
            }
        };
        for run in &runs {
            // The moving body vs the still one above the plane; the moving one below it vs
            // the still one.
            for side in 0..2 {
                let part = if side == 0 { &upper } else { &lower };
                let Some(part) = part.clone() else { continue };
                let clipped = SplitBody {
                    handle: part.handle,
                    mesh: part.mesh,
                    whole: false,
                };
                let (sub_moving, sub_still, sub_drift) = if side == 0 {
                    (moving.clone(), clipped, drift.to_vec())
                } else {
                    let mut d = drift.to_vec();
                    d.push((n, r0, 0.25 * eps));
                    (clipped, still.clone(), d)
                };
                let mut sampler = SplitSampler {
                    backend: &mut *self.backend,
                    t,
                    ctx: self.ctx,
                    pose_at: &mut *self.pose_at,
                    moving: (sub_moving.handle, measuring(&sub_moving)),
                    still: (sub_still.handle, measuring(&sub_still)),
                    drift: &sub_drift,
                };
                let mut pts: Vec<Pt> = run
                    .iter()
                    .map(|p| {
                        sampler.keep(Pt {
                            probe: Probe::Unmeasured,
                            ..*p
                        })
                    })
                    .collect();
                sampler.measure(&mut pts);
                if let Some(p) = pts.iter().find(|p| matches!(p.probe, Probe::Collide(_))) {
                    let Probe::Collide(v) = p.probe else {
                        unreachable!()
                    };
                    return Err(SplitEnd::Collided(p.q, v));
                }
                let cert = certify(
                    &pts,
                    &t.mbox,
                    lb,
                    SUBDIVISION_BUDGET,
                    part_allowance,
                    &mut sampler,
                );
                if let Some((q, v)) = cert.collision {
                    return Err(SplitEnd::Collided(q, v));
                }
                let (first, last) = (run[0].q, run[run.len() - 1].q);
                if let Some(q) = pts
                    .iter()
                    .find(|p| p.probe == Probe::Unmeasured)
                    .map(|p| p.q)
                    .or(cert.unmeasured)
                {
                    return open(first, last, &format!(
                        "a side of its plane could not be measured at driver {:.4}, or the plane does not stay put there",
                        q + self.ctx.shown
                    ));
                }
                if let Some((qa, qb, _)) = cert.uncertified {
                    return open(
                        first,
                        last,
                        &format!(
                        "a side of its plane is not certified clear between driver {:.4} and {:.4}",
                        qa + self.ctx.shown,
                        qb + self.ctx.shown
                    ),
                    );
                }
                if let Some([qa, _, qb]) = cert.contacts.first() {
                    // They touch on that side too: split it again at its own plane.
                    // A plane split at before is no progress: a clip's own cut face, a hair
                    // from the face it was cut off at, reads as a contact there.
                    let again = (depth + 1 < SPLIT_DEPTH)
                        .then(|| {
                            let r = qa.rel?;
                            let plane = crate::collide::contact_plane(
                                &sub_moving.mesh.as_ref()?.moved(&r),
                                sub_still.mesh.as_ref()?,
                                &cut_here,
                            )?;
                            Some((r, plane))
                        })
                        .flatten();
                    let Some((r, (n2, c2))) = again else {
                        return open(
                            first,
                            last,
                            &format!(
                            "they touch on a side of its plane too, between driver {:.4} and {:.4}",
                            qa.q + self.ctx.shown,
                            qb.q + self.ctx.shown
                        ),
                        );
                    };
                    self.runs(
                        (sub_moving, sub_still),
                        &sub_drift,
                        &cut_here,
                        &cert.contacts,
                        (r, n2, c2),
                        part_allowance,
                        depth + 1,
                    )?;
                }
            }
        }
        Ok(())
    }
}

/// One moving pair of a sweep: the still body `s` (the larger), the moving body `m`, their
/// boxes, the moving body's swept box and its relative pose at each sample.
struct PairTask {
    i: usize,
    j: usize,
    s: Handle,
    m: Handle,
    sbox: BBox,
    mbox: BBox,
    swept: BBox,
    rel: Vec<Option<Transform>>,
    /// Whether `m` is `i` (the relative poses are inverted).
    inv: bool,
    /// How far (mm) the moving body may leave its samples' swept box between two samples
    /// (half the largest travel across one, [`Across`]; infinite where the samples do not
    /// resolve the motion): added to the margins that prove the pair apart over the whole
    /// sweep and clip the still body.
    slack: f64,
}

impl PairTask {
    /// How the moving body moves past the still one between samples `a` and `b` by the sweep's
    /// paths ([`PathSweep::between`]).
    fn along(&self, path: &PathSweep, a: &Pt, b: &Pt) -> Option<PathTravel> {
        let (mover, still) = if self.inv {
            (self.i, self.j)
        } else {
            (self.j, self.i)
        };
        path.between(mover, still, path.span(a.q, b.q).as_ref())
    }
}

/// One sample of a pair judged on the meshes.
#[derive(Clone, Copy, Debug)]
enum MeshSample {
    /// No relative pose at this sample (the loops did not close).
    Missing,
    /// The boxes are apart, this far (mm).
    BoxApart(f64),
    /// The meshes are this far apart (mm; the cap when farther).
    Apart(f64),
    /// A solids-only still mesh ([`PairMeshes`]) farther than the clip's reach: apart by at
    /// least that reach (mm), no measured nearest ([`capped`]).
    Capped(f64),
    /// A contact within the band, the common volume at most this (mm³, proven).
    Touch(f64),
    /// A proven collision or an undecided sample: the kernel measures it.
    Kernel,
}

/// The mesh verdict of every sample of `t` (pure: runs in parallel over the pairs).
fn mesh_samples(t: &PairTask, m: &PairMeshes) -> Vec<MeshSample> {
    use crate::collide::Verdict;
    t.rel
        .iter()
        .map(|r| {
            let Some(r) = r else {
                return MeshSample::Missing;
            };
            let mb = moved_box(&t.mbox, r);
            if boxes_apart(&mb, &t.sbox, 0.1) {
                return MeshSample::BoxApart(box_gap(&mb, &t.sbox));
            }
            // A solids-only still mesh: only inside the clip box, read as the clip is read
            // ([`quick_probe`]).
            let reach = match m.within {
                None => None,
                Some(col) => match clip_reach(&mb, &col) {
                    reach if reach > 0.0 => Some(reach),
                    _ => return MeshSample::Kernel,
                },
            };
            match crate::collide::judge_overlap(
                &m.moving.moved(r),
                &m.still,
                MOTION_ALLOWANCE_MM3,
                MOTION_DISTANCE_CAP_MM,
            ) {
                (Verdict::Apart(d), _) => match reach {
                    None => MeshSample::Apart(d),
                    Some(reach) if d <= reach => MeshSample::Apart(d),
                    Some(reach) => MeshSample::Capped(reach),
                },
                (Verdict::Touch, v) => MeshSample::Touch(v),
                (Verdict::Collide | Verdict::Unsure, _) => MeshSample::Kernel,
            }
        })
        .collect()
}

/// The largest separation (mm) a mesh query of the motion check measures: far above the
/// sampling step ([`MOTION_STEP_MM`]), so it still certifies every interval between two
/// samples; a farther pair is reported as "beyond" it.
pub const MOTION_DISTANCE_CAP_MM: f64 = 2.0;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::assembly::build_graph;
    use crate::geom::StubBackend;

    /// A parallelogram four-bar on a base, its first crank ranged −30°..60°.
    const FOURBAR: &str = r#"
struct Pin { d: Length }
fn crank() -> (Solid, Solid, Solid) {
    let bore = move(cylinder(6.4mm, 5mm, datum_z()), 0mm, 0mm, -0.5mm);
    let pin = move(rotate(cylinder(6mm, 4mm, datum_z()), 0, 0, 1, -90deg), 30mm, 0mm, 4mm);
    let bar = cut(move(box(40mm, 10mm, 4mm), -5mm, -5mm, 0mm), bore);
    return (fuse(bar, pin), bore, pin);
}
fn main() {
    process fdm;
    let pin1 = rotate(cylinder(6mm, 9mm, datum_z()), 0, 0, 1, 90deg);
    let pin2 = move(rotate(cylinder(6mm, 9mm, datum_z()), 0, 0, 1, 90deg), 40mm, 0mm, 0mm);
    let base = fuse(move(box(60mm, 20mm, 3mm), -10mm, -10mm, -3mm), pin1, pin2);
    let (k1, b1, p1) = crank();
    let (k2, b2, p2) = crank();
    let c1 = move(cylinder(6.4mm, 5mm, datum_z()), 0mm, 0mm, -0.5mm);
    let c2 = move(cylinder(6.4mm, 5mm, datum_z()), 40mm, 0mm, -0.5mm);
    let koppel = cut(cut(move(box(50mm, 10mm, 4mm), -5mm, -5mm, 0mm), c1), c2);
    pivot(provide(base.pin1, Pin { d: 6mm }, pin1), provide(k1.bore, Pin { d: 6.4mm }, b1), -30deg, 60deg);
    pivot(provide(base.pin2, Pin { d: 6mm }, pin2), provide(k2.bore, Pin { d: 6.4mm }, b2));
    pivot(provide(k1.pin, Pin { d: 6mm }, p1), provide(koppel.b1, Pin { d: 6.4mm }, c1));
    pivot(provide(k2.pin, Pin { d: 6mm }, p2), provide(koppel.b2, Pin { d: 6.4mm }, c2));
    let linkage = assembly(base, k1, k2, koppel);
    emit linkage;
}
"#;

    fn design_of(src: &str) -> Design {
        let r = crate::pipeline::compile(src);
        let errors: Vec<String> = r
            .diagnostics
            .iter()
            .filter(|d| d.severity == crate::diag::Severity::Error)
            .map(|d| format!("{:?} {}", d.code, d.message))
            .collect();
        assert!(errors.is_empty(), "the design must compile: {errors:?}");
        r.design.expect("a design")
    }

    // Value: protects=a moving pair whose member cannot be boxed is never dropped from the sweep; fails_when=check_pairs skips members without a handle or a box, so the sweep reads PASS with no pair measured; why_new=no test ran the motion check without a kernel; seam=none; no_claim=does not check the OCCT verdicts
    #[test]
    fn unmeasured_members_make_the_sweep_indeterminate_not_a_pass() {
        let design = crate::mechanism::check_view(&design_of(FOURBAR));
        let graph = build_graph(&design);
        // The stub builds handles but boxes nothing: no member can be measured.
        let report = check_motion(&design, &graph, &mut StubBackend::new());
        assert!(report.error.is_none(), "{:?}", report.error);
        assert_eq!(report.sweeps.len(), 1);
        let sweep = &report.sweeps[0];
        // Every pair whose relative pose changes: base/k1, base/k2, base/koppel,
        // k1/k2, k1/koppel, k2/koppel (the coupler translates, the cranks turn).
        assert_eq!(sweep.pairs.len(), 6, "{:#?}", sweep.pairs);
        for p in &sweep.pairs {
            assert_eq!(p.status, Status::Indeterminate, "{p:?}");
            assert!(p.detail.contains("could not be measured"), "{p:?}");
            assert!(p.a < p.b);
        }
        assert_eq!(sweep.status(), Status::Indeterminate);
        assert_eq!(report.status(), Status::Indeterminate);
    }

    /// Which measurement [`Unmeasurable`] refuses.
    #[derive(Clone, Copy)]
    enum Refuse {
        /// `locate`: a member cannot be placed at a sample.
        Place,
        /// `separation` and `common_volume`: a placed sample cannot be measured.
        Measure,
    }

    /// The stub with a box for every solid (one big box around the whole four-bar, so every
    /// moving pair goes to the kernel at every sample), refusing one sample measurement.
    struct Unmeasurable(StubBackend, Refuse);
    impl GeometryBackend for Unmeasurable {
        fn cylinder(&mut self, d: f64, h: f64) -> crate::geom::GeometryResult<Handle> {
            self.0.cylinder(d, h)
        }
        fn cone(&mut self, base: f64, top: f64, h: f64) -> crate::geom::GeometryResult<Handle> {
            self.0.cone(base, top, h)
        }
        fn box3(&mut self, dx: f64, dy: f64, dz: f64) -> crate::geom::GeometryResult<Handle> {
            self.0.box3(dx, dy, dz)
        }
        fn cut(&mut self, a: Handle, b: Handle) -> crate::geom::GeometryResult<Handle> {
            self.0.cut(a, b)
        }
        fn fuse(&mut self, a: Handle, b: Handle) -> crate::geom::GeometryResult<Handle> {
            self.0.fuse(a, b)
        }
        fn translate(
            &mut self,
            h: Handle,
            dx: f64,
            dy: f64,
            dz: f64,
        ) -> crate::geom::GeometryResult<Handle> {
            self.0.translate(h, dx, dy, dz)
        }
        fn rotate(
            &mut self,
            h: Handle,
            ax: f64,
            ay: f64,
            az: f64,
            angle: f64,
        ) -> crate::geom::GeometryResult<Handle> {
            self.0.rotate(h, ax, ay, az, angle)
        }
        fn rotate_z(&mut self, h: Handle, angle: f64) -> crate::geom::GeometryResult<Handle> {
            self.0.rotate_z(h, angle)
        }
        fn locate(
            &mut self,
            h: Handle,
            axis: [f64; 3],
            angle: f64,
            trans: [f64; 3],
        ) -> crate::geom::GeometryResult<Handle> {
            match self.1 {
                Refuse::Place => Err(crate::geom::GeometryError::new(
                    "scripted: the solid cannot be located",
                )),
                Refuse::Measure => self.0.locate(h, axis, angle, trans),
            }
        }
        fn compound(&mut self, parts: &[Handle]) -> crate::geom::GeometryResult<Handle> {
            self.0.compound(parts)
        }
        fn measure_bbox(&mut self, _h: Handle) -> crate::geom::GeometryResult<BBox> {
            Ok(BBox {
                min: [-60.0; 3],
                max: [60.0; 3],
            })
        }
        fn distance(&mut self, _a: Handle, _b: Handle) -> crate::geom::GeometryResult<f64> {
            Err(crate::geom::GeometryError::new("scripted: no distance"))
        }
        fn separation(&mut self, _a: Handle, _b: Handle) -> crate::geom::GeometryResult<f64> {
            Err(crate::geom::GeometryError::new("scripted: no separation"))
        }
        fn common_volume(&mut self, _a: Handle, _b: Handle) -> crate::geom::GeometryResult<f64> {
            Err(crate::geom::GeometryError::new(
                "scripted: no common volume",
            ))
        }
        fn volume(&mut self, h: Handle) -> crate::geom::GeometryResult<f64> {
            self.0.volume(h)
        }
        fn bounding_extent(
            &mut self,
            h: Handle,
            dx: f64,
            dy: f64,
            dz: f64,
        ) -> crate::geom::GeometryResult<f64> {
            self.0.bounding_extent(h, dx, dy, dz)
        }
        fn write_step(
            &mut self,
            h: Handle,
            p: &std::path::Path,
        ) -> crate::geom::GeometryResult<()> {
            self.0.write_step(h, p)
        }
        fn write_stl(
            &mut self,
            h: Handle,
            p: &std::path::Path,
            d: f64,
        ) -> crate::geom::GeometryResult<usize> {
            self.0.write_stl(h, p, d)
        }
    }

    // Value: protects=a sample of a moving pair that cannot be placed or measured (locate /
    // separation / common_volume Err) makes the pair and the sweep INDETERMINATE; fails_when=
    // sweep_one drops an unmeasured sample or reads the failed boolean as a contact (0 mm, a
    // pass), so the sweep passes with samples never measured; why_new=only members with no box
    // (fixed before any sample) were tested; seam=none; no_claim=the mesh path
    // (resolve_mesh_samples) and the OCCT verdicts
    #[test]
    fn a_sample_that_cannot_be_measured_makes_the_pair_indeterminate() {
        let design = crate::mechanism::check_view(&design_of(FOURBAR));
        let graph = build_graph(&design);
        for refuse in [Refuse::Place, Refuse::Measure] {
            let report = check_motion(
                &design,
                &graph,
                &mut Unmeasurable(StubBackend::new(), refuse),
            );
            assert!(report.error.is_none(), "{:?}", report.error);
            assert_eq!(report.sweeps.len(), 1);
            let sweep = &report.sweeps[0];
            // Every member boxed: the same six moving pairs as without boxes, now each
            // swept sample by sample.
            assert_eq!(sweep.pairs.len(), 6, "{:#?}", sweep.pairs);
            for p in &sweep.pairs {
                assert_eq!(p.status, Status::Indeterminate, "{p:?}");
                assert_eq!(
                    p.detail, "some samples could not be measured; not reported clear",
                    "{p:?}"
                );
                assert!(!p.certified, "{p:?}");
            }
            assert!(
                sweep.out_of_range.is_empty() && sweep.unsolved.is_empty(),
                "{sweep:?}"
            );
            assert_eq!(sweep.status(), Status::Indeterminate);
            assert_eq!(report.status(), Status::Indeterminate);
        }
    }

    /// A sample of a body moved by `t`: its pose relative to the still body and its own world
    /// placement (the still body stays at the origin).
    fn moved(q: f64, t: Transform, probe: Probe) -> Pt {
        Pt {
            q,
            rel: Some(t),
            world: [Some(Transform::IDENTITY), Some(t)],
            probe,
        }
    }

    /// A sample of a body translated `q` mm along x.
    fn slid(q: f64, probe: Probe) -> Pt {
        moved(q, Transform::translation(q, 0.0, 0.0), probe)
    }

    fn clear(bound: f64) -> Probe {
        Probe::apart(bound, None)
    }

    /// A scripted [`Sampler`]: the body at driver `q` is `pose(q)` (with its probe there); it
    /// reports `area` as the contact's area and records the driver values it measured.
    struct Scripted<F: FnMut(f64) -> Pt> {
        pose: F,
        area: Option<f64>,
        measured: Vec<f64>,
    }

    impl<F: FnMut(f64) -> Pt> Sampler for Scripted<F> {
        fn pose(&mut self, qs: &[f64]) -> Vec<Pt> {
            qs.iter()
                .map(|&q| Pt {
                    probe: Probe::Unmeasured,
                    ..(self.pose)(q)
                })
                .collect()
        }
        fn measure(&mut self, pts: &mut [Pt]) {
            for p in pts.iter_mut() {
                self.measured.push(p.q);
                p.probe = (self.pose)(p.q).probe;
            }
        }
        fn near_area(&mut self, _p: &Pt, _reach: f64) -> Option<f64> {
            self.area
        }
    }

    fn scripted<F: FnMut(f64) -> Pt>(pose: F) -> Scripted<F> {
        Scripted {
            pose,
            area: None,
            measured: Vec::new(),
        }
    }

    /// A 10 µm tab (x `q`..`q` + 0.01) moving along x past a 10 µm stop at x 0.125..0.135:
    /// apart by the gap between them, overlapping on a 3 × 3 mm face while they cross.
    fn tab_past_stop(q: f64) -> Probe {
        let (lo, hi) = (q, q + 0.01);
        let gap = (0.125 - hi).max(lo - 0.135);
        if gap > 0.0 {
            clear(gap)
        } else {
            Probe::Collide(9.0 * (hi.min(0.135) - lo.max(0.125)))
        }
    }

    const TAB: BBox = BBox {
        min: [0.0, 0.0, 0.0],
        max: [0.01, 3.0, 3.0],
    };

    // Value: protects=an interval whose two ends are apart but do not cover the travel between them is halved, and a collision inside it is found; fails_when=a box-apart sample counts as infinitely far (or such an interval is left a sampled pass), so a thin tab passing a thin stop between two samples 0.25 mm apart is certified clear; why_new=no test drove the interval certification with a crossing between two apart samples; seam=none; no_claim=does not pin the OCCT or mesh measurements
    #[test]
    fn a_thin_tab_passing_a_stop_between_two_samples_is_found() {
        // 0.25 mm apart: the tab 0.115 mm short of the stop, then 0.115 mm past it.
        let pts = [
            slid(0.0, tab_past_stop(0.0)),
            slid(0.25, tab_past_stop(0.25)),
        ];
        for p in &pts {
            assert!(
                matches!(p.probe, Probe::Clear { bound, .. } if (bound - 0.115).abs() < 1e-12),
                "{p:?}"
            );
        }
        let mut s = scripted(|q| slid(q, tab_past_stop(q)));
        let c = certify(
            &pts,
            &TAB,
            [Some(TAB), Some(TAB)],
            SUBDIVISION_BUDGET,
            MOTION_ALLOWANCE_MM3,
            &mut s,
        );
        let (q, v) = c.collision.expect("the crossing is found");
        assert!(
            (q - 0.125).abs() < 1e-12 && v > MOTION_ALLOWANCE_MM3,
            "{c:?}"
        );
        assert_eq!(s.measured, vec![0.125], "one halving finds it");
    }

    // Value: protects=an interval of a capped sweep a pair cannot certify is never a pass; a sliding contact (both ends touching) is never passed by the samples alone — it is listed for the contact split without extra samples; a pair parting from a contact is certified only by the growth bound of its contact's area, never on the samples alone; fails_when=certify reads a coarse uncertified interval, or a fine interval with a touching end, as a sampled pass (a narrow stop between two samples of a carriage riding its guide passes), or keeps halving a sliding contact; why_new=the touching intervals were a sampled pass; seam=split_contacts certifies the listed contacts; no_claim=does not pin the subdivision order beyond these cases
    #[test]
    fn a_touching_interval_is_never_passed_on_its_samples() {
        // A carriage riding on its guide (separation 0 at every sample), 4 mm per interval.
        let contact = [
            slid(0.0, Probe::contact(0.0)),
            slid(4.0, Probe::contact(0.0)),
            slid(8.0, Probe::contact(0.0)),
        ];
        // No subdivision budget: both coarse intervals stay uncertified.
        let mut s = scripted(|q| slid(q, Probe::contact(0.0)));
        let c = certify(
            &contact,
            &TAB,
            [Some(TAB), Some(TAB)],
            0,
            MOTION_ALLOWANCE_MM3,
            &mut s,
        );
        assert_eq!(c.uncertified, Some((0.0, 4.0, Gap::Coarse)), "{c:?}");
        assert!(s.measured.is_empty() && c.contacts.is_empty());
        // With the budget the coarse intervals are halved until the step is fine (16 parts
        // of 0.25 mm each): each is then a contact for the split, never a pass by itself.
        let mut s = scripted(|q| slid(q, Probe::contact(0.0)));
        let c = certify(
            &contact,
            &TAB,
            [Some(TAB), Some(TAB)],
            SUBDIVISION_BUDGET,
            MOTION_ALLOWANCE_MM3,
            &mut s,
        );
        assert_eq!(
            (c.uncertified, c.collision, c.contacts.len()),
            (None, None, 32),
            "{c:?}"
        );
        assert_eq!(
            s.measured.len(),
            2 * 15,
            "each 4 mm interval halved down to 0.25 mm steps"
        );
        assert!(c
            .contacts
            .iter()
            .all(|[a, m, b]| (m.q - 0.5 * (a.q + b.q)).abs() < 1e-12 && b.q - a.q <= 0.25 + 1e-12));
        // A narrow stop between two touching samples 0.2 mm apart: the interval is listed,
        // not halved — and not passed.
        let narrow = |q: f64| {
            slid(
                q,
                if (q - 0.1).abs() < 0.01 {
                    Probe::Collide(1.0)
                } else {
                    Probe::contact(0.0)
                },
            )
        };
        let mut s = scripted(narrow);
        let c = certify(
            &[narrow(0.0), narrow(0.2)],
            &TAB,
            [Some(TAB), Some(TAB)],
            SUBDIVISION_BUDGET,
            MOTION_ALLOWANCE_MM3,
            &mut s,
        );
        assert_eq!(
            (c.uncertified, c.collision, c.contacts.len(), c.added),
            (None, None, 1, 0),
            "{c:?}"
        );
        // Parting from a contact at 0.9 mm per mm of travel: halved towards the contact until
        // the gain a pose there can make over a 10 mm² contact is within the allowance.
        let parting = |q: f64| {
            slid(
                q,
                if q == 0.0 {
                    Probe::contact(0.0)
                } else {
                    clear(0.9 * q)
                },
            )
        };
        let mut s = scripted(parting);
        s.area = Some(10.0);
        let c = certify(
            &[parting(0.0), parting(0.2)],
            &TAB,
            [Some(TAB), Some(TAB)],
            SUBDIVISION_BUDGET,
            MOTION_ALLOWANCE_MM3,
            &mut s,
        );
        assert_eq!((c.uncertified, c.contacts.len()), (None, 0), "{c:?}");
        // 2·(0.1·h)·10 mm² within 0.0099 mm³: h = 0.2 / 2⁶.
        assert_eq!(s.measured.len(), 6, "{:?}", s.measured);
        // Without the contact's area it is never certified.
        let mut s = scripted(parting);
        let c = certify(
            &[parting(0.0), parting(0.2)],
            &TAB,
            [Some(TAB), Some(TAB)],
            SUBDIVISION_BUDGET,
            MOTION_ALLOWANCE_MM3,
            &mut s,
        );
        let (a, b, gap) = c.uncertified.expect("not certified");
        assert_eq!((a, gap), (0.0, Gap::Close), "{c:?}");
        assert!((b - 0.2 / 65536.0).abs() < 1e-15, "{b}");
        // Both ends apart, the travel not covered: halved until certified.
        let near = [slid(0.0, clear(0.1)), slid(0.25, clear(0.1))];
        let mut s = scripted(|q| slid(q, clear(0.1)));
        let c = certify(
            &near,
            &TAB,
            [Some(TAB), Some(TAB)],
            SUBDIVISION_BUDGET,
            MOTION_ALLOWANCE_MM3,
            &mut s,
        );
        assert_eq!(
            (c.uncertified, c.contacts.len(), c.added),
            (None, 0, 1),
            "{c:?}"
        );
    }

    // Value: protects=a body that leaves and comes back between two samples (a slider reversing at a linkage's dead point) is never certified on the chord between its two end poses; fails_when=the interval's travel is the screw motion between its end poses only — the same pose at both ends reads 0 travel, so the ends' 0.05 mm clearances certify the interval while the slider runs 0.1 mm out into a stop and back; why_new=every interval test moved along one screw motion; seam=none; no_claim=does not prove a motion that reverses twice within half an interval
    #[test]
    fn a_reversal_between_two_samples_is_not_certified_on_its_ends() {
        // Out 0.1 mm along x and back over the interval; a stop 0.05 mm out.
        let out_and_back = |q: f64| {
            let x = 0.1 * (std::f64::consts::PI * q).sin();
            let probe = if x < 0.05 {
                clear(0.05 - x)
            } else {
                Probe::Collide(1.0)
            };
            moved(q, Transform::translation(x, 0.0, 0.0), probe)
        };
        let ends = [out_and_back(0.0), out_and_back(1.0)];
        assert!(
            travel_bound(&TAB, &ends[0].rel.unwrap(), &ends[1].rel.unwrap()) < 1e-12,
            "the same pose at both ends"
        );
        let mut s = scripted(out_and_back);
        let c = certify(
            &ends,
            &TAB,
            [Some(TAB), Some(TAB)],
            SUBDIVISION_BUDGET,
            MOTION_ALLOWANCE_MM3,
            &mut s,
        );
        assert_eq!(c.collision.map(|c| c.0), Some(0.5), "{c:?}");
    }

    // Value: protects=a body carried round a circle without turning (a coupler's circular translation) is bounded by its arc, not by the chord between its end poses; fails_when=the interval's travel is the chord (no turn: stretch 1), so ends 1.14 mm clear of a stop on the circle's top certify a half circle of chord 2 mm while the body passes through the stop; why_new=every interval test moved along one screw motion; seam=none; no_claim=does not prove a path that wiggles within half an interval
    #[test]
    fn a_circular_translation_is_bounded_by_its_arc() {
        let point = BBox {
            min: [0.0; 3],
            max: [1e-3; 3],
        };
        // A half circle of radius 1 mm about the origin; a stop over its top, |x| ≤ 0.3, y ≥ 0.9.
        let round = |q: f64| {
            let (x, y) = (
                (std::f64::consts::PI * q).cos(),
                (std::f64::consts::PI * q).sin(),
            );
            let (dx, dy) = ((x.abs() - 0.3).max(0.0), (0.9 - y).max(0.0));
            let probe = if dx > 0.0 || dy > 0.0 {
                clear((dx * dx + dy * dy).sqrt())
            } else {
                Probe::Collide(1.0)
            };
            moved(q, Transform::translation(x, y, 0.0), probe)
        };
        let ends = [round(0.0), round(1.0)];
        let (Probe::Clear { bound: x, .. }, Probe::Clear { bound: y, .. }) =
            (ends[0].probe, ends[1].probe)
        else {
            panic!("the ends are clear")
        };
        let chord = travel_bound(&point, &ends[0].rel.unwrap(), &ends[1].rel.unwrap());
        assert!(
            x + y > chord && x + y < std::f64::consts::PI,
            "{x} + {y} vs chord {chord}"
        );
        let mut s = scripted(round);
        let c = certify(
            &ends,
            &point,
            [Some(point), Some(point)],
            SUBDIVISION_BUDGET,
            MOTION_ALLOWANCE_MM3,
            &mut s,
        );
        assert_eq!(c.collision.map(|c| c.0), Some(0.5), "{c:?}");
        // A quarter circle is resolved by its midpoint: its bound covers the arc.
        let (a, m, z) = (
            round(0.0).rel.unwrap(),
            round(0.25).rel.unwrap(),
            round(0.5).rel.unwrap(),
        );
        let t = interval_travel(&point, &a, &m, &z).expect("resolved");
        assert!(t >= std::f64::consts::FRAC_PI_2, "{t}");
    }

    // Value: protects=a turning body's travel bound is never below the chord its corners take, a pure translation keeps the chord exactly, and the interval's bound through its midpoint keeps both exact; fails_when=the interval certification measures a turning body's travel by its corner chords only, or the midpoint bound inflates one screw motion; why_new=the bound is new; seam=none; no_claim=does not bound a solver path that is not resolved by its samples
    #[test]
    fn the_travel_bound_covers_a_turn_and_keeps_a_slide_exact() {
        let b = BBox {
            min: [10.0, -1.0, -1.0],
            max: [30.0, 1.0, 1.0],
        };
        let slide = Transform::translation(0.0, 0.0, 0.25);
        assert_eq!(
            travel_bound(&b, &Transform::IDENTITY, &slide),
            corner_travel(&b, &Transform::IDENTITY, &slide)
        );
        let half_slide = Transform::translation(0.0, 0.0, 0.125);
        let t = interval_travel(&b, &Transform::IDENTITY, &half_slide, &slide).expect("resolved");
        assert!((t - 0.25).abs() < 1e-12, "{t}");
        // A quarter turn about z: the far corner (30, ±1) travels its arc, π/2 · 30.02 mm.
        let turn = Transform {
            rot: [[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]],
            trans: [0.0; 3],
        };
        let arc = std::f64::consts::FRAC_PI_2 * (30.0f64.powi(2) + 1.0).sqrt();
        let bound = travel_bound(&b, &Transform::IDENTITY, &turn);
        assert!(
            bound >= arc - 1e-9 && bound > corner_travel(&b, &Transform::IDENTITY, &turn),
            "{bound} vs arc {arc}"
        );
        let eighth = Transform::rotation(0.0, 0.0, 1.0, std::f64::consts::FRAC_PI_4).unwrap();
        let t = interval_travel(&b, &Transform::IDENTITY, &eighth, &turn).expect("resolved");
        assert!((t - bound).abs() < 1e-9, "{t} vs {bound}");
        // Out and back to the same pose: not resolved.
        assert_eq!(
            interval_travel(&b, &Transform::IDENTITY, &half_slide, &Transform::IDENTITY),
            None
        );
    }

    /// A link `a` turning 0°..`HI` on the base's pin, and a second link `b` glued on top of it
    /// turning on the same pin (its pivot closes the loop: its turn is read back from its
    /// frames), ranged 0°..`HI` too.
    const TWO_LINKS: &str = r#"
struct Pin { d: Length }
struct Cap { d: Length }
fn main() {
    process fdm;
    let pin = cylinder(6mm, 12mm, datum_z());
    let base = fuse(move(box(60mm, 60mm, 3mm), -30mm, -30mm, -3mm), pin);
    let upper = move(cylinder(6mm, 4mm, datum_z()), 0mm, 0mm, 4mm);
    let ba = cylinder(6.4mm, 4mm, datum_z());
    let a = cut(move(box(30mm, 10mm, 4mm), -5mm, -5mm, 0mm), ba);
    let bb = move(cylinder(6.4mm, 4mm, datum_z()), 0mm, 0mm, 4mm);
    let b = cut(move(box(30mm, 10mm, 4mm), -5mm, -5mm, 4mm), bb);
    let g = move(cylinder(4mm, 0.2mm, datum_z()), 20mm, 0mm, 4mm);
    pivot(provide(base.pin, Pin { d: 6mm }, pin), provide(a.bore, Pin { d: 6.4mm }, ba), 0deg, HI);
    pivot(provide(base.upper, Pin { d: 6mm }, upper), provide(b.bore, Pin { d: 6.4mm }, bb), 0deg, HI);
    glue(provide(a.top, Cap { d: 4mm }, g), provide(b.bottom, Cap { d: 4mm }, g));
    let m = assembly(base, a, b);
    emit m;
}
"#;

    // Value: protects=a pivot ranged past half a turn is compared with its range by its continuous angle along the sweep, the driven one and a dependent one alike; fails_when=the sweep compares the frames' atan2 angle in (−180°, 180°] with the range directly, so a measured 200° reads −160° and is a false E0777 "leaves its range"; why_new=no test swept a pivot past 180°; seam=none; no_claim=does not check the pair verdicts (the stub boxes nothing)
    #[test]
    fn a_pivot_swept_past_half_a_turn_stays_in_its_range() {
        for hi in ["180deg", "270deg"] {
            let design = crate::mechanism::check_view(&design_of(&TWO_LINKS.replace("HI", hi)));
            let graph = build_graph(&design);
            let report = check_motion(&design, &graph, &mut StubBackend::new());
            assert!(report.error.is_none(), "{:?}", report.error);
            assert_eq!(report.sweeps.len(), 1, "{hi}: {:#?}", report.sweeps);
            let sweep = &report.sweeps[0];
            assert_eq!(
                sweep.moved_with,
                vec![0, 1],
                "{hi}: the glued link turns with the driven one"
            );
            assert!(sweep.unsolved.is_empty(), "{hi}: {sweep:?}");
            assert!(
                sweep.out_of_range.is_empty(),
                "{hi}: {:?}",
                sweep.out_of_range
            );
        }
        // Past the stop it is still out of range: the driven link ranged 0°..270°, the glued
        // one only 0°..200°.
        let src = TWO_LINKS
            .replacen("0deg, HI);", "0deg, 270deg);", 1)
            .replace("HI", "200deg");
        let design = crate::mechanism::check_view(&design_of(&src));
        let graph = build_graph(&design);
        let report = check_motion(&design, &graph, &mut StubBackend::new());
        let sweep = &report.sweeps[0];
        let (k, q, v) = *sweep
            .out_of_range
            .first()
            .expect("the glued link passes its 200° stop");
        assert_eq!(k, 1, "{:?}", sweep.out_of_range);
        assert!(
            q > 200f64.to_radians() && (v - q).abs() < 1e-6,
            "{:?}",
            sweep.out_of_range
        );
    }

    // Value: protects=a joint that is back where it started at the far end of the driver's range still moves with the driver; fails_when=moved_with compares a coupled joint only at the two range ends, so the glued link of a full-turn sweep (0° = 360°) is pinned at its pose, its loop cannot close and every sample reads "the loops do not close" (a false FAIL); why_new=no test had a coupled joint at the same value at both range ends; seam=none; no_claim=does not check the pair verdicts (the stub boxes nothing)
    #[test]
    fn a_joint_back_at_its_start_at_the_range_end_still_moves_with_the_driver() {
        let design = crate::mechanism::check_view(&design_of(&TWO_LINKS.replace("HI", "360deg")));
        let graph = build_graph(&design);
        let report = check_motion(&design, &graph, &mut StubBackend::new());
        assert!(report.error.is_none(), "{:?}", report.error);
        assert_eq!(report.sweeps.len(), 1, "{:#?}", report.sweeps);
        let sweep = &report.sweeps[0];
        assert_eq!(sweep.moved_with, vec![0, 1]);
        assert!(sweep.unsolved.is_empty(), "{:?}", sweep.unsolved);
        assert!(sweep.out_of_range.is_empty(), "{:?}", sweep.out_of_range);
    }

    // Value: protects=a sweep that reaches its sample cap spends the samples where the parts move furthest; fails_when=the refinement halves the intervals from the start of the range on, so the cap leaves the fastest end of the motion at the coarser step; why_new=no test read where a capped refinement puts its samples; seam=none; no_claim=does not pin the samples of a sweep below the cap (those are the same in any order)
    #[test]
    fn a_capped_refinement_halves_the_widest_interval_first() {
        // A slide whose travel grows with the cube of the driver: 1000 mm over 0..1.
        let x = |q: f64| 1000.0 * q.powi(3);
        let mut qs: Vec<f64> = (0..=16).map(|i| i as f64 / 16.0).collect();
        let mut poses: Vec<f64> = qs.iter().map(|&q| x(q)).collect();
        refine(&mut qs, &mut poses, &x, &|_, a, b| (b - a).abs());
        assert_eq!(qs.len(), MAX_SAMPLES);
        assert!(qs.windows(2).all(|w| w[0] < w[1]), "{qs:?}");
        let widest = poses.windows(2).map(|w| w[1] - w[0]).fold(0.0, f64::max);
        // Halving from the start of the range on leaves the last 1/256 of it unsplit
        // (11.7 mm); widest first equalizes the steps far below that.
        let last = 1000.0 * (1.0 - (255.0f64 / 256.0).powi(3));
        assert!(
            widest < 0.5 * last,
            "widest step {widest} mm (the last 1/256: {last} mm)"
        );
        // Below the cap the samples are each interval halved until fine, in any order.
        let mut qs: Vec<f64> = (0..=16).map(|i| i as f64 / 16.0).collect();
        let mut poses: Vec<f64> = qs.clone();
        refine(&mut qs, &mut poses, &|q| q, &|_, a, b| (b - a).abs() * 10.0);
        assert_eq!(qs.len(), 65, "1/16 of 10 mm halved twice: 0.625 → 0.156 mm");
    }

    /// A pin on a path (`PATH`), its range `RANGE` (`lo, hi, at`).
    const ON_A_PATH: &str = r#"
struct Seat { d: Length }
fn turn(i: Count) -> (Length, Length, Length) {
    return (60mm * cos(i * 3.75deg), 60mm * sin(i * 3.75deg), 0mm);
}
fn main() {
    process fdm;
    let ring = closed_point_path([turn(i) for i in 0..96], (0, 0, 1));
    let lap = path_length(ring);
    let path = PATH;
    let track = box(10mm, 10mm, 10mm);
    let pin = on_path(cylinder(4mm, 1mm, datum_z()), path, 0.25 * lap);
    let frame = on_path(cylinder(0.5mm, 0.5mm, datum_z()), path, 0.25 * lap);
    rail_along(track, provide(pin.rail, Seat { d: 4mm }, frame), path, RANGE);
    let demo = assembly(track, pin);
    emit demo;
}
"#;

    // Value: protects=two neighbouring starting samples of a sweep along a path always show the
    // motion between them: the frame gets at least cos 45 deg of the coordinate's travel along,
    // whatever makes the path come back to where it was; fails_when=they are spread by the range
    // alone or by whole laps of a CLOSED path only (an open path tracing one circle again and
    // again puts them on one pose), a straight path or one lap takes more than the 17 it always
    // took, or a range that turns too often for the cap is not said to be unresolved;
    // why_new=the spacing asked whether the path is closed; seam=initial_samples;
    // no_claim=what the sweep then measures
    #[test]
    fn the_starting_samples_along_a_path_never_land_on_one_pose() {
        const OPEN: &str = "point_path([turn(i) for i in 0..5953], (0, 0, 1))";
        const LINE: &str =
            "point_path([(0mm, 0mm, 0mm), (50mm, 0mm, 0mm), (400mm, 0mm, 0mm)], (0, 0, 1))";
        for (path, range, count) in [
            // 16 laps of an open path that traces the circle 62 times (128 eighths of a turn).
            (OPEN, "1.25 * lap, 17.25 * lap, 1.25 * lap", Some(129)),
            // ... a stretch inside one lap, and too many laps for the cap.
            (OPEN, "1.25 * lap, 2.0 * lap, 1.25 * lap", Some(17)),
            (OPEN, "1.25 * lap, 61.25 * lap, 1.25 * lap", None),
            ("ring", "0mm, lap, 0mm", Some(17)),
            ("ring", "0mm, 16.0 * lap, 0mm", Some(129)),
            ("ring", "0mm, 100000000000000000000mm, 0mm", None),
            (LINE, "0mm, 400mm, 0mm", Some(17)),
        ] {
            let d = design_of(&ON_A_PATH.replace("PATH", path).replace("RANGE", range));
            let (lo, hi) = d.mech_joints[0].range.expect("a range");
            for (a, b) in [(lo, hi), (hi, lo)] {
                let (qs, why) = initial_samples(&d, 0, (a, b));
                assert!(qs.len() <= MAX_SAMPLES);
                let Some(count) = count else {
                    let why = why.expect("not resolved");
                    assert!(why.contains("the motion between the samples is not resolved"));
                    continue;
                };
                assert!(why.is_none(), "{range}: {why:?}");
                assert_eq!(qs.len(), count, "{range}");
                assert!((qs[0] - a).abs() < 1e-9 && (qs[count - 1] - b).abs() < 1e-9);
                let rail = &d.path_rails[0];
                for w in qs.windows(2) {
                    let (p, q) = (rail.motion(w[0]).trans, rail.motion(w[1]).trans);
                    let chord = (0..3).map(|k| (p[k] - q[k]).powi(2)).sum::<f64>().sqrt();
                    assert!((w[1] - w[0]) * (b - a) > 0.0);
                    assert!(
                        chord >= 0.7 * (w[1] - w[0]).abs(),
                        "{range}: {} .. {} moves only {chord}",
                        w[0],
                        w[1]
                    );
                }
            }
        }
    }

    // Value: protects=only the free pivots no sweep turns are listed as unchecked; fails_when=unswept_free lists every unranged pivot, including the loop's pivots the swept crank drives; why_new=no test read unswept_free; seam=none; no_claim=does not check the CLI note text
    #[test]
    fn only_free_pivots_no_sweep_turns_are_unswept() {
        // The four-bar plus a flag turning freely on a third pin of the base, outside the
        // loop: the sweep of pivot #0 turns pivots #1, #2 and #3, never the flag's #4.
        let src = FOURBAR
            .replace(
                "let base = fuse(move(box(60mm, 20mm, 3mm), -10mm, -10mm, -3mm), pin1, pin2);",
                "let pin3 = move(cylinder(6mm, 9mm, datum_z()), 20mm, -30mm, 0mm);\n    \
                 let base = fuse(move(box(60mm, 50mm, 3mm), -10mm, -40mm, -3mm), pin1, pin2, pin3);\n    \
                 let fbore = move(cylinder(6.4mm, 5mm, datum_z()), 0mm, 0mm, -0.5mm);\n    \
                 let flag = cut(move(box(20mm, 8mm, 4mm), -4mm, -4mm, 0mm), fbore);",
            )
            .replace(
                "    let linkage = assembly(base, k1, k2, koppel);",
                "    pivot(provide(base.pin3, Pin { d: 6mm }, pin3), provide(flag.bore, Pin { d: 6.4mm }, fbore));\n    \
                 let linkage = assembly(base, k1, k2, koppel, flag);",
            );
        let design = crate::mechanism::check_view(&design_of(&src));
        let graph = build_graph(&design);
        let report = check_motion(&design, &graph, &mut StubBackend::new());
        assert_eq!(report.sweeps.len(), 1);
        assert_eq!(report.sweeps[0].moved_with, vec![0]);
        assert_eq!(report.unswept_free, vec![4]);
        // Without it, every free pivot is turned by the sweep.
        let design = crate::mechanism::check_view(&design_of(FOURBAR));
        let graph = build_graph(&design);
        let report = check_motion(&design, &graph, &mut StubBackend::new());
        assert!(report.unswept_free.is_empty(), "{:?}", report.unswept_free);
    }

    /// The stub with a scripted kernel separation: `clip_sep` from the `clip` handle,
    /// `whole_sep` from any other; the bodies each probe measured against, in order.
    struct ScriptedSeparation {
        inner: StubBackend,
        clip: Option<Handle>,
        clip_sep: f64,
        whole_sep: f64,
        probed: Vec<Handle>,
    }

    impl GeometryBackend for ScriptedSeparation {
        fn cylinder(&mut self, d: f64, h: f64) -> crate::geom::GeometryResult<Handle> {
            self.inner.cylinder(d, h)
        }
        fn cone(&mut self, base: f64, top: f64, h: f64) -> crate::geom::GeometryResult<Handle> {
            self.inner.cone(base, top, h)
        }
        fn box3(&mut self, dx: f64, dy: f64, dz: f64) -> crate::geom::GeometryResult<Handle> {
            self.inner.box3(dx, dy, dz)
        }
        fn cut(&mut self, a: Handle, b: Handle) -> crate::geom::GeometryResult<Handle> {
            self.inner.cut(a, b)
        }
        fn fuse(&mut self, a: Handle, b: Handle) -> crate::geom::GeometryResult<Handle> {
            self.inner.fuse(a, b)
        }
        fn translate(
            &mut self,
            h: Handle,
            dx: f64,
            dy: f64,
            dz: f64,
        ) -> crate::geom::GeometryResult<Handle> {
            self.inner.translate(h, dx, dy, dz)
        }
        fn locate(
            &mut self,
            h: Handle,
            axis: [f64; 3],
            angle: f64,
            trans: [f64; 3],
        ) -> crate::geom::GeometryResult<Handle> {
            self.inner.locate(h, axis, angle, trans)
        }
        fn compound(&mut self, parts: &[Handle]) -> crate::geom::GeometryResult<Handle> {
            self.inner.compound(parts)
        }
        fn distance(&mut self, a: Handle, b: Handle) -> crate::geom::GeometryResult<f64> {
            self.inner.distance(a, b)
        }
        fn separation(&mut self, _a: Handle, b: Handle) -> crate::geom::GeometryResult<f64> {
            self.probed.push(b);
            Ok(if Some(b) == self.clip {
                self.clip_sep
            } else {
                self.whole_sep
            })
        }
        /// A clip of the still body: a fresh solid, from now on THE clip.
        fn intersect(&mut self, _a: Handle, _b: Handle) -> crate::geom::GeometryResult<Handle> {
            let c = self.inner.box3(3.0, 3.0, 3.0)?;
            self.clip = Some(c);
            Ok(c)
        }
        fn common_volume(&mut self, a: Handle, b: Handle) -> crate::geom::GeometryResult<f64> {
            self.inner.common_volume(a, b)
        }
        fn volume(&mut self, h: Handle) -> crate::geom::GeometryResult<f64> {
            self.inner.volume(h)
        }
        fn bounding_extent(
            &mut self,
            h: Handle,
            dx: f64,
            dy: f64,
            dz: f64,
        ) -> crate::geom::GeometryResult<f64> {
            self.inner.bounding_extent(h, dx, dy, dz)
        }
        fn write_step(
            &mut self,
            h: Handle,
            p: &std::path::Path,
        ) -> crate::geom::GeometryResult<()> {
            self.inner.write_step(h, p)
        }
        fn write_stl(
            &mut self,
            h: Handle,
            p: &std::path::Path,
            d: f64,
        ) -> crate::geom::GeometryResult<usize> {
            self.inner.write_stl(h, p, d)
        }
    }

    // Value: protects=a kernel probe against the CLIPPED still body is a lower bound on the
    // separation from the WHOLE body only up to the clip margin (material outside the clip box
    // can be as near as the gap from the moving box to the box's face): its bound is capped
    // there, a farther distance is no measured nearest, and a pose that leaves the clip box is
    // probed against the whole body; fails_when=the clipped distance is taken as the bound (4 mm
    // where the whole body may be 1 mm away: intervals certified clear on an overstated
    // clearance); why_new=no test separated the clip's distance from the body's; seam=none;
    // no_claim=the OCCT clip itself (a boolean of the still body with the box)
    #[test]
    fn a_clipped_probe_is_capped_at_the_clip_margin() {
        let mut b = ScriptedSeparation {
            inner: StubBackend::new(),
            clip: None,
            clip_sep: 4.0,
            whole_sep: 1.5,
            probed: Vec::new(),
        };
        let s = b.box3(100.0, 100.0, 100.0).expect("still");
        let m = b.box3(1.0, 1.0, 1.0).expect("moving");
        let c = b.box3(3.0, 3.0, 3.0).expect("clip");
        b.clip = Some(c);
        let unit = BBox {
            min: [0.0; 3],
            max: [1.0; 3],
        };
        let t = PairTask {
            i: 0,
            j: 1,
            s,
            m,
            sbox: BBox {
                min: [-50.0; 3],
                max: [50.0; 3],
            },
            mbox: unit,
            swept: unit,
            rel: Vec::new(),
            inv: false,
            slack: 0.0,
        };
        // Clipped to the swept box + 1 mm.
        let col = BBox {
            min: [-1.0; 3],
            max: [2.0; 3],
        };
        let clip = Some((c, col));
        let at = |x: f64| Transform::translation(x, 0.0, 0.0);
        // 1 mm inside the clip box on every side: capped at 1 mm, not the clip's 4 mm.
        assert_eq!(
            still_probes(&mut b, &t, clip, &[at(0.0)], false),
            vec![Some(Probe::apart(1.0, None))]
        );
        // Half a millimetre from its +x face: capped at that.
        assert_eq!(
            still_probes(&mut b, &t, clip, &[at(0.5)], false),
            vec![Some(Probe::apart(0.5, None))]
        );
        // A separation within the margin is the measured one.
        b.clip_sep = 0.3;
        assert_eq!(
            still_probes(&mut b, &t, clip, &[at(0.0)], false),
            vec![Some(Probe::apart(0.3, Some(0.3)))]
        );
        assert_eq!(b.probed, vec![c, c, c]);
        // A pose outside the clip box: the whole still body is measured.
        assert_eq!(
            still_probes(&mut b, &t, clip, &[at(5.0)], false),
            vec![Some(Probe::apart(1.5, Some(1.5)))]
        );
        assert_eq!(b.probed.last(), Some(&s));
        // No clip: the whole body.
        assert_eq!(
            still_probes(&mut b, &t, None, &[at(0.0)], false),
            vec![Some(Probe::apart(1.5, Some(1.5)))]
        );
        // The poses at once: each capped by its own margin, in order.
        assert_eq!(
            still_probes(&mut b, &t, clip, &[at(0.5), at(5.0), at(0.0)], false),
            vec![
                Some(Probe::apart(0.3, Some(0.3))),
                Some(Probe::apart(1.5, Some(1.5))),
                Some(Probe::apart(0.3, Some(0.3))),
            ]
        );
        b.clip_sep = 4.0;
        assert_eq!(
            still_probes(&mut b, &t, clip, &[at(0.0), at(0.5), at(5.0)], true),
            vec![
                Some(Probe::apart(1.0, None)),
                Some(Probe::apart(0.5, None)),
                Some(Probe::apart(1.5, Some(1.5))),
            ]
        );
    }

    // Value: protects=with collision meshes, the samples the meshes leave to the kernel are
    // measured against the still body CLIPPED to the moving body's swept box (as without
    // meshes), cut only when such a sample exists; fails_when=the mesh path probes the whole
    // still body (every probe pays the full board: 2993 probes / 110 s on the formwork
    // assembly) or cuts a clip for pairs the meshes decide alone; why_new=the mesh path's
    // kernel body was never observed; seam=none; no_claim=the OCCT timings
    #[test]
    fn the_mesh_paths_kernel_probes_measure_the_clipped_still_body() {
        let run = |judged: MeshSample| {
            let mut b = ScriptedSeparation {
                inner: StubBackend::new(),
                clip: None,
                clip_sep: 0.3,
                whole_sep: 1.5,
                probed: Vec::new(),
            };
            let s = b.box3(100.0, 100.0, 100.0).expect("still");
            let m = b.box3(1.0, 1.0, 1.0).expect("moving");
            let unit = BBox {
                min: [0.0; 3],
                max: [1.0; 3],
            };
            let t = PairTask {
                i: 0,
                j: 1,
                s,
                m,
                sbox: BBox {
                    min: [-50.0; 3],
                    max: [50.0; 3],
                },
                mbox: unit,
                swept: unit,
                rel: vec![Some(Transform::IDENTITY)],
                inv: false,
                slack: 0.0,
            };
            let pose = vec![Some(Transform::IDENTITY), Some(Transform::IDENTITY)];
            let names = ["a".to_string(), "b".to_string()];
            let ctx = PairContext {
                qs: &[0.0],
                poses: &[&pose],
                local_boxes: &[None, None],
                base: &[Some(Transform::IDENTITY), Some(Transform::IDENTITY)],
                names: &names,
                carried: &[false, false],
                path: &PathSweep::default(),
                shown: 0.0,
            };
            let p = match resolve_pair(&mut b, &t, None, Some(vec![judged]), &ctx, &mut |_| None) {
                Resolved::Done(p) | Resolved::Contacts(p, _) => p,
            };
            (p, b.probed, b.clip, s)
        };
        // A sample the meshes leave undecided: measured against the clip (0.3 mm there).
        let (p, probed, clip, s) = run(MeshSample::Kernel);
        let clip = clip.expect("the clip was cut");
        assert_ne!(clip, s);
        assert_eq!(probed, vec![clip], "{p:?}");
        assert_eq!(p.min_separation, Some(0.3), "{p:?}");
        // The meshes decide every sample: no clip is cut, the kernel never runs.
        let (p, probed, clip, _) = run(MeshSample::Apart(1.0));
        assert!(clip.is_none() && probed.is_empty(), "{p:?}");
        assert_eq!(p.min_separation, Some(1.0));
    }

    /// The collision mesh of the box `lo..hi` (12 outward triangles, exact: deviation 0).
    fn box_mesh(lo: [f64; 3], hi: [f64; 3]) -> crate::collide::MeshInstance {
        let p: Vec<[f64; 3]> = (0..8)
            .map(|i| {
                [
                    if i & 1 == 0 { lo[0] } else { hi[0] },
                    if i & 2 == 0 { lo[1] } else { hi[1] },
                    if i & 4 == 0 { lo[2] } else { hi[2] },
                ]
            })
            .collect();
        let tris = [
            [0, 2, 3],
            [0, 3, 1],
            [4, 5, 7],
            [4, 7, 6],
            [0, 1, 5],
            [0, 5, 4],
            [2, 6, 7],
            [2, 7, 3],
            [0, 4, 6],
            [0, 6, 2],
            [1, 3, 7],
            [1, 7, 5],
        ];
        crate::collide::MeshInstance {
            mesh: std::sync::Arc::new(
                crate::collide::CollisionMesh::new(&p, &tris, 0.0).expect("a closed box"),
            ),
            pose: Transform::IDENTITY,
        }
    }

    /// A still body with NON-SOLID geometry: no mesh of its own, a mesh of its solids (the
    /// slab `-50..50 × -50..50 × -10..0`; its whole box up to 40 mm over it) with the
    /// scripted box `loose` of the rest, and a
    /// scripted kernel — the separation `clip_sep` from a clip of it, `whole_sep` from it
    /// whole (every probe recorded); its clip fails (`clip_fails`) or is empty (`empty`).
    struct LooseStill {
        inner: StubBackend,
        still: Handle,
        moving: Handle,
        loose: BBox,
        clip: Option<Handle>,
        clip_fails: bool,
        empty: bool,
        clip_sep: f64,
        whole_sep: f64,
        probed: Vec<Handle>,
    }

    impl LooseStill {
        fn new(loose: BBox) -> LooseStill {
            let mut inner = StubBackend::new();
            let still = inner.box3(100.0, 100.0, 10.0).expect("still");
            let moving = inner.box3(1.0, 1.0, 1.0).expect("moving");
            LooseStill {
                inner,
                still,
                moving,
                loose,
                clip: None,
                clip_fails: false,
                empty: false,
                clip_sep: 0.4,
                whole_sep: 1.5,
                probed: Vec::new(),
            }
        }

        /// The pair: the unit cube moving over the slab at the relative poses `rel` (its
        /// swept box the unit cube's: the clip box `-1..2` each way).
        fn task(&self, rel: Vec<Option<Transform>>) -> PairTask {
            let unit = BBox {
                min: [0.0; 3],
                max: [1.0; 3],
            };
            PairTask {
                i: 0,
                j: 1,
                s: self.still,
                m: self.moving,
                // The whole body's box: the slab and its non-solid geometry far over it.
                sbox: BBox {
                    min: [-50.0, -50.0, -10.0],
                    max: [50.0, 50.0, 40.0],
                },
                mbox: unit,
                swept: unit,
                rel,
                inv: false,
                slack: 0.0,
            }
        }
    }

    impl GeometryBackend for LooseStill {
        fn cylinder(&mut self, d: f64, h: f64) -> crate::geom::GeometryResult<Handle> {
            self.inner.cylinder(d, h)
        }
        fn cone(&mut self, base: f64, top: f64, h: f64) -> crate::geom::GeometryResult<Handle> {
            self.inner.cone(base, top, h)
        }
        fn box3(&mut self, dx: f64, dy: f64, dz: f64) -> crate::geom::GeometryResult<Handle> {
            self.inner.box3(dx, dy, dz)
        }
        fn cut(&mut self, a: Handle, b: Handle) -> crate::geom::GeometryResult<Handle> {
            self.inner.cut(a, b)
        }
        fn fuse(&mut self, a: Handle, b: Handle) -> crate::geom::GeometryResult<Handle> {
            self.inner.fuse(a, b)
        }
        fn translate(
            &mut self,
            h: Handle,
            dx: f64,
            dy: f64,
            dz: f64,
        ) -> crate::geom::GeometryResult<Handle> {
            self.inner.translate(h, dx, dy, dz)
        }
        fn locate(
            &mut self,
            h: Handle,
            axis: [f64; 3],
            angle: f64,
            trans: [f64; 3],
        ) -> crate::geom::GeometryResult<Handle> {
            self.inner.locate(h, axis, angle, trans)
        }
        fn compound(&mut self, parts: &[Handle]) -> crate::geom::GeometryResult<Handle> {
            self.inner.compound(parts)
        }
        fn distance(&mut self, a: Handle, b: Handle) -> crate::geom::GeometryResult<f64> {
            self.inner.distance(a, b)
        }
        fn separation(&mut self, _a: Handle, b: Handle) -> crate::geom::GeometryResult<f64> {
            self.probed.push(b);
            Ok(if Some(b) == self.clip {
                self.clip_sep
            } else {
                self.whole_sep
            })
        }
        fn intersect(&mut self, _a: Handle, _b: Handle) -> crate::geom::GeometryResult<Handle> {
            if self.clip_fails {
                return Err(crate::geom::GeometryError::new("the clip failed"));
            }
            let c = self.inner.box3(3.0, 3.0, 3.0)?;
            self.clip = Some(c);
            Ok(c)
        }
        fn common_volume(&mut self, a: Handle, b: Handle) -> crate::geom::GeometryResult<f64> {
            self.inner.common_volume(a, b)
        }
        fn volume(&mut self, h: Handle) -> crate::geom::GeometryResult<f64> {
            if self.empty && Some(h) == self.clip {
                return Ok(0.0);
            }
            self.inner.volume(h)
        }
        fn bounding_extent(
            &mut self,
            h: Handle,
            dx: f64,
            dy: f64,
            dz: f64,
        ) -> crate::geom::GeometryResult<f64> {
            self.inner.bounding_extent(h, dx, dy, dz)
        }
        fn collision_mesh(&mut self, h: Handle) -> Option<crate::collide::MeshInstance> {
            (h == self.moving).then(|| box_mesh([0.0; 3], [1.0; 3]))
        }
        fn solids_collision_mesh(&mut self, h: Handle) -> Option<crate::collide::SolidsMesh> {
            (h == self.still).then(|| crate::collide::SolidsMesh {
                mesh: box_mesh([-50.0, -50.0, -10.0], [50.0, 50.0, 0.0]),
                loose: self.loose,
            })
        }
        fn write_step(
            &mut self,
            h: Handle,
            p: &std::path::Path,
        ) -> crate::geom::GeometryResult<()> {
            self.inner.write_step(h, p)
        }
        fn write_stl(
            &mut self,
            h: Handle,
            p: &std::path::Path,
            d: f64,
        ) -> crate::geom::GeometryResult<usize> {
            self.inner.write_stl(h, p, d)
        }
    }

    fn bbox(min: [f64; 3], max: [f64; 3]) -> BBox {
        BBox { min, max }
    }

    // Value: protects=a still body with non-solid geometry is judged on the mesh of its SOLIDS only where its clip holds nothing else — every bit of that geometry (open sheets and closed free shells alike, one box round all of it) provably outside the clip box, and only for the poses inside the clip box, its separation capped at the reach as the clip's is; fails_when=the solids' mesh is used while a sheet or a closed shell reaches into (or surrounds) the clip box — a pose the kernel cannot measure (INDETERMINATE) or measures as a collision with the shell passed on the meshes —, or for a pose outside the clip box (where the kernel measures the whole body, its sheets included), or a separation farther than the reach is quoted as measured; why_new=the elevator reference (#220) is an open surface model whose every motion sample went to the kernel; seam=pair_meshes → mesh_samples / quick_probe; no_claim=the shim's proven box (a_part_with_loose_geometry_has_a_solids_mesh_and_a_proven_box_of_the_rest).
    #[test]
    fn a_solids_only_mesh_judges_only_inside_the_clip_box_its_loose_geometry_stays_out_of() {
        let far = bbox([30.0; 3], [40.0; 3]);
        let mut b = LooseStill::new(far);
        let at = |z: f64| Some(Transform::translation(0.0, 0.0, z));
        let t = b.task(vec![at(0.5), at(0.8), at(1.5), None]);
        let (col, worth) = clip_box(&t);
        assert!(worth);
        assert_eq!((col.min, col.max), ([-1.0; 3], [2.0; 3]));
        let m = pair_meshes(&mut b, &t).expect("the solids' mesh stands for the clip");
        assert_eq!(
            m.within.map(|c| (c.min, c.max)),
            Some(([-1.0; 3], [2.0; 3]))
        );
        // Inside the clip box and nearer than its reach: the meshes' distance (0.5 mm, the
        // reach is 0.5 mm too); 0.8 mm over the slab only 0.2 mm inside the box: capped at that,
        // no measured nearest; 1.5 mm over it the cube leaves the box: the kernel's.
        let judged = mesh_samples(&t, &m);
        assert!(
            matches!(
                judged.as_slice(),
                [
                    MeshSample::Apart(a),
                    MeshSample::Capped(c),
                    MeshSample::Kernel,
                    MeshSample::Missing
                ] if (*a - 0.5).abs() < 1e-12 && (*c - 0.2).abs() < 1e-12
            ),
            "{judged:?}"
        );
        // The same reading pose by pose (the subdivision's samples).
        let probe = |r: &Option<Transform>| r.as_ref().and_then(|r| quick_probe(&t, Some(&m), r));
        assert_eq!(probe(&t.rel[0]), Some(Probe::apart(0.5, Some(0.5))));
        assert_eq!(probe(&t.rel[1]), Some(Probe::apart(2.0 - 1.8, None)));
        assert_eq!(probe(&t.rel[2]), None);
        // Any of the non-solid geometry reaching the clip box (a sheet across it; a closed
        // shell round it; within the margin of it): no mesh, every sample the kernel's.
        for loose in [
            bbox([0.0, 0.0, 1.0], [5.0, 5.0, 1.0]),
            bbox([-20.0; 3], [20.0; 3]),
            bbox([2.05, -1.0, -1.0], [3.0, 2.0, 2.0]),
        ] {
            let mut b = LooseStill::new(loose);
            let t = b.task(vec![at(0.5)]);
            assert!(pair_meshes(&mut b, &t).is_none(), "{loose:?}");
        }
        // Beyond the margin it stands again.
        let mut b = LooseStill::new(bbox([2.11, -1.0, -1.0], [3.0, 2.0, 2.0]));
        let t = b.task(vec![at(0.5)]);
        assert!(pair_meshes(&mut b, &t).is_some());
        // A still body no clip is cut of (its box not twice the clip box): no mesh.
        let mut b = LooseStill::new(far);
        let mut t = b.task(vec![at(0.5)]);
        t.sbox = bbox([-1.0; 3], [2.0, 2.0, 4.0]);
        assert!(pair_meshes(&mut b, &t).is_none());
    }

    // Value: protects=a pair judged on a solids-only still mesh runs otherwise exactly as without meshes: its clip cut up front, the whole pair measured by the kernel on the WHOLE body when the clip cannot be cut (as without meshes, never on the meshes), passed when nothing of the still body is left in the clip the cube stays in, the samples the meshes leave measured against the clip; fails_when=an empty clip passes a pair whose moving body may leave it between two samples, a failed clip leaves the meshes judging the samples (the kernel would have measured the whole body, sheets and all: INDETERMINATE becomes PASS), or an empty clip is judged on the meshes instead of passed as without them; why_new=no pair had a mesh standing for its clip alone; seam=resolve_pair; no_claim=the kernel's clip (OCCT).
    #[test]
    fn a_solids_only_pair_runs_as_without_meshes_but_for_the_samples_inside_its_clip() {
        // The cube 0.5 mm over the slab at driver 0, rising 1 mm per unit of the driver.
        let place = |q: f64| {
            vec![
                Some(Transform::IDENTITY),
                Some(Transform::translation(0.0, 0.0, 0.5 + q)),
            ]
        };
        let (p0, p1) = (place(0.0), place(1.0));
        let names = ["a".to_string(), "b".to_string()];
        let ctx = PairContext {
            qs: &[0.0, 1.0],
            poses: &[&p0, &p1],
            local_boxes: &[None, None],
            base: &[Some(Transform::IDENTITY), Some(Transform::IDENTITY)],
            names: &names,
            carried: &[false, false],
            path: &PathSweep::default(),
            shown: 0.0,
        };
        let far = bbox([30.0; 3], [40.0; 3]);
        // `meshed`: on the solids' mesh, else as without meshes.
        let run = |meshed: bool, slack: f64, configure: &dyn Fn(&mut LooseStill)| {
            let mut b = LooseStill::new(far);
            configure(&mut b);
            // 0.5 mm over the slab (inside the clip box), then 1.5 mm (out of it: the
            // kernel's, the whole body), the midpoint 1 mm (on its face: the whole body).
            let at = |z: f64| Some(Transform::translation(0.0, 0.0, z));
            let mut t = b.task(vec![at(0.5), at(1.5)]);
            t.slack = slack;
            let m = meshed.then(|| pair_meshes(&mut b, &t).expect("the solids' mesh"));
            let judged = m.as_ref().map(|m| mesh_samples(&t, m));
            let mut pose_at = |q: f64| Some(place(q));
            let p = match resolve_pair(&mut b, &t, m.as_ref(), judged, &ctx, &mut pose_at) {
                Resolved::Done(p) | Resolved::Contacts(p, _) => p,
            };
            (p, b.probed, b.clip)
        };
        let fmt = |p: &PairMotion| format!("{p:?}");
        // The clip is cut up front; the meshes decide the sample inside it, the kernel the
        // others — against the whole body, exactly as without meshes; without meshes the
        // sample inside is measured against the clip.
        let (p, probed, clip) = run(true, 0.0, &|_| {});
        let clip = clip.expect("the clip was cut");
        let (q, probed_old, _) = run(false, 0.0, &|_| {});
        assert!(
            !probed.is_empty() && !probed.contains(&clip),
            "{p:?} {probed:?}"
        );
        assert!(probed_old.contains(&clip), "{q:?} {probed_old:?}");
        let outside: Vec<Handle> = probed_old.iter().copied().filter(|h| *h != clip).collect();
        assert_eq!(probed, outside);
        assert_eq!(
            (p.status, p.certified),
            (q.status, q.certified),
            "{p:?} {q:?}"
        );
        assert_eq!(p.status, Status::Pass, "{p:?}");
        // The clip cannot be cut: exactly the pair without meshes (the whole body for every
        // sample), never the meshes.
        let fails = |b: &mut LooseStill| b.clip_fails = true;
        let (p, probed, clip) = run(true, 0.0, &fails);
        let (q, probed_old, _) = run(false, 0.0, &fails);
        assert!(clip.is_none());
        assert_eq!(fmt(&p), fmt(&q));
        assert_eq!(probed, probed_old);
        assert!(probed.len() >= 2, "{probed:?}");
        // Nothing of the still body in the clip: passed, as without meshes, nothing probed.
        let empty = |b: &mut LooseStill| b.empty = true;
        let (p, probed, _) = run(true, 0.0, &empty);
        let (q, probed_old, _) = run(false, 0.0, &empty);
        assert_eq!(fmt(&p), fmt(&q));
        assert!(probed.is_empty() && probed_old.is_empty());
        assert_eq!(p.status, Status::Pass);
        // But not where the cube may leave the clip box between two samples (its slack further
        // than the box's margin reaches): it is measured, by the kernel against the whole body.
        let (p, _, _) = run(true, 25.0, &empty);
        assert_eq!(p.min_separation, Some(0.5), "{p:?}");
        let (p, probed, clip) = run(false, 25.0, &empty);
        assert!(!probed.is_empty(), "{p:?}");
        assert!(probed.iter().all(|h| Some(*h) != clip), "{p:?} {probed:?}");
    }

    /// The stub with a kernel that finds every pair in contact (separation 0) and reports
    /// the scripted common volume `v`.
    struct ScriptedVolume {
        inner: StubBackend,
        v: f64,
    }

    impl GeometryBackend for ScriptedVolume {
        fn cylinder(&mut self, d: f64, h: f64) -> crate::geom::GeometryResult<Handle> {
            self.inner.cylinder(d, h)
        }
        fn cone(&mut self, base: f64, top: f64, h: f64) -> crate::geom::GeometryResult<Handle> {
            self.inner.cone(base, top, h)
        }
        fn box3(&mut self, dx: f64, dy: f64, dz: f64) -> crate::geom::GeometryResult<Handle> {
            self.inner.box3(dx, dy, dz)
        }
        fn cut(&mut self, a: Handle, b: Handle) -> crate::geom::GeometryResult<Handle> {
            self.inner.cut(a, b)
        }
        fn fuse(&mut self, a: Handle, b: Handle) -> crate::geom::GeometryResult<Handle> {
            self.inner.fuse(a, b)
        }
        fn translate(
            &mut self,
            h: Handle,
            dx: f64,
            dy: f64,
            dz: f64,
        ) -> crate::geom::GeometryResult<Handle> {
            self.inner.translate(h, dx, dy, dz)
        }
        fn locate(
            &mut self,
            h: Handle,
            axis: [f64; 3],
            angle: f64,
            trans: [f64; 3],
        ) -> crate::geom::GeometryResult<Handle> {
            self.inner.locate(h, axis, angle, trans)
        }
        fn compound(&mut self, parts: &[Handle]) -> crate::geom::GeometryResult<Handle> {
            self.inner.compound(parts)
        }
        fn distance(&mut self, _a: Handle, _b: Handle) -> crate::geom::GeometryResult<f64> {
            Ok(0.0)
        }
        fn separation(&mut self, _a: Handle, _b: Handle) -> crate::geom::GeometryResult<f64> {
            Ok(0.0)
        }
        fn common_volume(&mut self, _a: Handle, _b: Handle) -> crate::geom::GeometryResult<f64> {
            Ok(self.v)
        }
        fn volume(&mut self, h: Handle) -> crate::geom::GeometryResult<f64> {
            self.inner.volume(h)
        }
        fn bounding_extent(
            &mut self,
            h: Handle,
            dx: f64,
            dy: f64,
            dz: f64,
        ) -> crate::geom::GeometryResult<f64> {
            self.inner.bounding_extent(h, dx, dy, dz)
        }
        fn write_step(
            &mut self,
            h: Handle,
            p: &std::path::Path,
        ) -> crate::geom::GeometryResult<()> {
            self.inner.write_step(h, p)
        }
        fn write_stl(
            &mut self,
            h: Handle,
            p: &std::path::Path,
            d: f64,
        ) -> crate::geom::GeometryResult<usize> {
            self.inner.write_stl(h, p, d)
        }
    }

    // Value: protects=a kernel common volume that is no measurement (NaN, infinite, negative
    // beyond round-off) or that lies within the near-boundary band of the allowance is
    // UNMEASURED (the pair INDETERMINATE), as retention's decide_block reads it; fails_when=
    // kernel_probe compares `v > allowance` only, so a NaN or a negative volume — and a value a
    // hair under the allowance — reads as a contact and the sample passes; why_new=no test fed
    // the probe a volume that is no measurement; seam=none; no_claim=what OCCT returns
    #[test]
    fn a_volume_that_is_no_measurement_or_on_the_allowance_is_unmeasured() {
        let eps = crate::discharge::NEAR_BOUNDARY_EPSILON;
        let contact = Probe::contact(0.0);
        for (v, want) in [
            (f64::NAN, Probe::Unmeasured),
            (f64::INFINITY, Probe::Unmeasured),
            (-1.0, Probe::Unmeasured),
            (-2.0 * eps, Probe::Unmeasured),
            (MOTION_ALLOWANCE_MM3, Probe::Unmeasured),
            (MOTION_ALLOWANCE_MM3 - 0.5 * eps, Probe::Unmeasured),
            (MOTION_ALLOWANCE_MM3 + 0.5 * eps, Probe::Unmeasured),
            (
                MOTION_ALLOWANCE_MM3 + 2.0 * eps,
                Probe::Collide(MOTION_ALLOWANCE_MM3 + 2.0 * eps),
            ),
            (1.0, Probe::Collide(1.0)),
            (0.0, contact),
            (-1e-12, contact),
            (
                MOTION_ALLOWANCE_MM3 - 2.0 * eps,
                Probe::contact(MOTION_ALLOWANCE_MM3 - 2.0 * eps),
            ),
        ] {
            let mut b = ScriptedVolume {
                inner: StubBackend::new(),
                v,
            };
            let s = b.box3(10.0, 10.0, 10.0).expect("still");
            let m = b.box3(1.0, 1.0, 1.0).expect("moving");
            assert_eq!(
                kernel_probe_untimed(&mut b, m, s, &Transform::IDENTITY),
                want,
                "common volume {v}"
            );
            assert_eq!(
                kernel_probes(&mut b, &[(m, s, Transform::IDENTITY)], false),
                vec![Some(want)],
                "common volume {v}, batched"
            );
        }
    }

    /// The stub with a kernel scripted by the moving body's placed x offset ([`script`]):
    /// every placement is a fresh handle remembering its x. `reversed`: a batch is answered
    /// back to front (the answers still in input order) — a backend whose workers finish in
    /// another order than the queries were asked.
    struct PoseScripted {
        inner: StubBackend,
        placed: std::collections::BTreeMap<usize, f64>,
        reversed: bool,
    }

    /// A scripted kernel's (separation, common volume).
    type ScriptedKernel = (
        crate::geom::GeometryResult<f64>,
        crate::geom::GeometryResult<f64>,
    );

    /// The scripted kernel at offset `x`.
    fn script(x: f64) -> ScriptedKernel {
        let no = |m: &str| Err(crate::geom::GeometryError::new(m));
        match x as i64 {
            0 => (Ok(2.0), no("never asked")),
            1 => (Ok(0.0), Ok(0.0)),
            2 => (Ok(0.0), Ok(5.0)),
            3 => (no("no separation"), Ok(0.004)),
            4 => (Ok(f64::NAN), Ok(f64::NAN)),
            5 => (Ok(5e-7), Ok(0.0)),
            6 => (Ok(f64::INFINITY), no("no common volume")),
            _ => (Ok(0.25), Ok(0.0)),
        }
    }

    impl GeometryBackend for PoseScripted {
        fn cylinder(&mut self, d: f64, h: f64) -> crate::geom::GeometryResult<Handle> {
            self.inner.cylinder(d, h)
        }
        fn cone(&mut self, base: f64, top: f64, h: f64) -> crate::geom::GeometryResult<Handle> {
            self.inner.cone(base, top, h)
        }
        fn box3(&mut self, dx: f64, dy: f64, dz: f64) -> crate::geom::GeometryResult<Handle> {
            self.inner.box3(dx, dy, dz)
        }
        fn cut(&mut self, a: Handle, b: Handle) -> crate::geom::GeometryResult<Handle> {
            self.inner.cut(a, b)
        }
        fn fuse(&mut self, a: Handle, b: Handle) -> crate::geom::GeometryResult<Handle> {
            self.inner.fuse(a, b)
        }
        fn translate(
            &mut self,
            h: Handle,
            dx: f64,
            dy: f64,
            dz: f64,
        ) -> crate::geom::GeometryResult<Handle> {
            self.inner.translate(h, dx, dy, dz)
        }
        fn locate(
            &mut self,
            _h: Handle,
            _axis: [f64; 3],
            _angle: f64,
            trans: [f64; 3],
        ) -> crate::geom::GeometryResult<Handle> {
            let h = self.inner.box3(1.0, 1.0, 1.0)?;
            self.placed.insert(h.0, trans[0]);
            Ok(h)
        }
        fn compound(&mut self, parts: &[Handle]) -> crate::geom::GeometryResult<Handle> {
            self.inner.compound(parts)
        }
        fn distance(&mut self, a: Handle, b: Handle) -> crate::geom::GeometryResult<f64> {
            self.separation(a, b)
        }
        fn separation(&mut self, a: Handle, _b: Handle) -> crate::geom::GeometryResult<f64> {
            script(self.placed.get(&a.0).copied().unwrap_or(-1.0)).0
        }
        fn common_volume(&mut self, a: Handle, _b: Handle) -> crate::geom::GeometryResult<f64> {
            script(self.placed.get(&a.0).copied().unwrap_or(-1.0)).1
        }
        fn pair_queries_until(
            &mut self,
            queries: &[crate::geom::PairQuery],
            stop: &(dyn Fn(&crate::geom::PairAnswer) -> bool + Sync),
        ) -> Vec<Option<crate::geom::PairAnswer>> {
            if !self.reversed {
                // The default: one by one, stopping at the first `stop`.
                let mut out = Vec::new();
                let mut stopped = false;
                for q in queries {
                    if stopped {
                        out.push(None);
                        continue;
                    }
                    let a = crate::geom::pair_query_serial(self, q);
                    stopped = stop(&a);
                    out.push(Some(a));
                }
                return out;
            }
            let mut out: Vec<Option<crate::geom::PairAnswer>> = vec![None; queries.len()];
            for (i, q) in queries.iter().enumerate().rev() {
                out[i] = Some(crate::geom::pair_query_serial(self, q));
            }
            out
        }
        fn volume(&mut self, h: Handle) -> crate::geom::GeometryResult<f64> {
            self.inner.volume(h)
        }
        fn bounding_extent(
            &mut self,
            h: Handle,
            dx: f64,
            dy: f64,
            dz: f64,
        ) -> crate::geom::GeometryResult<f64> {
            self.inner.bounding_extent(h, dx, dy, dz)
        }
        fn write_step(
            &mut self,
            h: Handle,
            p: &std::path::Path,
        ) -> crate::geom::GeometryResult<()> {
            self.inner.write_step(h, p)
        }
        fn write_stl(
            &mut self,
            h: Handle,
            p: &std::path::Path,
            d: f64,
        ) -> crate::geom::GeometryResult<usize> {
            self.inner.write_stl(h, p, d)
        }
    }

    // Value: protects=a batch of kernel probes reads exactly as the probes one by one (apart,
    // contact, collision, a separation that fails or is no proof, a volume that is no
    // measurement, a pose that is no rigid motion), in order, also when the backend answers
    // the batch in another order, and when read until the first collision every probe up to it
    // is measured; fails_when=an answer is mapped to another sample, the batch reads a
    // separation or a volume differently from the serial calls, or a probe before the first
    // collision is left unmeasured (a collision found later than the serial loop finds it);
    // why_new=the batched dispatch is new; seam=GeometryBackend::pair_queries_until;
    // no_claim=the OCCT backend's concurrency (datum-occt tests/pair_batch.rs)
    #[test]
    fn a_batch_of_kernel_probes_reads_as_the_probes_one_by_one() {
        for reversed in [false, true] {
            let mut b = PoseScripted {
                inner: StubBackend::new(),
                placed: std::collections::BTreeMap::new(),
                reversed,
            };
            let s = b.box3(10.0, 10.0, 10.0).expect("still");
            let m = b.box3(1.0, 1.0, 1.0).expect("moving");
            let mut jobs: Vec<(Handle, Handle, Transform)> = (0..8)
                .map(|x| (m, s, Transform::translation(f64::from(x), 0.0, 0.0)))
                .collect();
            // A pose that is no proper rotation: unmeasured, never placed.
            let skewed = Transform {
                rot: [[2.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
                trans: [7.0, 0.0, 0.0],
            };
            jobs.insert(1, (m, s, skewed));
            let one: Vec<Probe> = jobs
                .iter()
                .map(|(m, s, r)| kernel_probe_untimed(&mut b, *m, *s, r))
                .collect();
            assert_eq!(
                one,
                vec![
                    Probe::apart(2.0, Some(2.0)),
                    Probe::Unmeasured,
                    Probe::contact(0.0),
                    Probe::Collide(5.0),
                    Probe::contact(0.004),
                    Probe::Unmeasured,
                    Probe::contact(0.0),
                    Probe::Unmeasured,
                    Probe::apart(0.25, Some(0.25)),
                ]
            );
            let all = kernel_probes(&mut b, &jobs, false);
            assert_eq!(all, one.iter().map(|p| Some(*p)).collect::<Vec<_>>());
            let until = kernel_probes(&mut b, &jobs, true);
            for (i, p) in until.iter().enumerate() {
                match p {
                    Some(p) => assert_eq!(*p, one[i], "probe {i} (reversed {reversed})"),
                    None => assert!(i > 3, "probe {i} before the collision unmeasured"),
                }
            }
            // The one-by-one default stops at the collision.
            assert_eq!(until[4..].iter().all(Option::is_none), !reversed);
        }
    }
}
