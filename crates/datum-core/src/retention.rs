//! NEST RETENTION — proving a form-fit part cannot fall out (or turn) with real
//! geometry.
//!
//! A `nest(pocket, part)` locates a part (in-plane translation, tilt) but does NOT
//! hold it against lifting OUT of its pocket, nor — for a round pocket — against
//! spinning about its axis. The kernel-free DOF check ([`crate::assembly::loose_parts`])
//! therefore leaves such a part [`LooseReason::PendingRetention`] with explicit
//! [`RetentionClaim`]s. This module discharges them against the SOLVED geometry:
//!
//!  - **Lift.** The part is swept from just off its seat (`ε = 0.05 mm`) out along
//!    the claim axis until it is clear of the whole assembly (its bounding-box
//!    projection), in steps no larger than half its own extent along the axis
//!    (≤ 2 mm). Every OTHER member whose placed solid it hits (common volume beyond
//!    the press-fit allowance) is a BLOCKER. The claim holds iff some blocker is
//!    itself constrained (see below).
//!  - **Spin.** The part is turned ±10° about the claim axis through the frame
//!    origin. The claim holds if the part is AXISYMMETRIC about that axis (its turned
//!    copy overlaps itself in full volume — a round coil in a round pocket: turning it
//!    changes nothing), or if turning it GROWS its overlap with some constrained
//!    member in both directions (a square board form-locked by its pocket).
//!
//! **Which blockers count (no false pass).**
//!  - never the nest partner (the pocket's own body): retention must come from
//!    something closed OVER the part, not the pocket that is open toward the lift;
//!  - never a member that already overlaps the seated part beyond
//!    [`MOTION_CLEARANCE_ALLOWANCE`] (a modeled interference would otherwise read as
//!    "blocked" all along the sweep);
//!  - only a member that is the GROUND or still reaches ground through the connector
//!    graph with the claimant REMOVED (a cover bolted only to the part itself moves
//!    with it), and is itself constrained — not loose, or a pending part proven
//!    retained in an earlier round of the deterministic fixpoint.
//!
//! **A track on its carriage.** A `rail_along`'s track that travels over a carriage holding without
//! it ([`travel`]) hangs on that carriage alone: the stop and the capture hold the two together,
//! so the track is retained only where the carriage's rigid body is (else INDETERMINATE).
//!
//! **An unproven blocker.** A blocker whose own claim is INDETERMINATE (a carriage whose stop
//! is not proven to hold it, a part that hangs on one) counts as no blocker, but the claim it
//! alone would hold is INDETERMINATE with it, not a FAIL: the fixpoint is run a second time with
//! every unproven measurement decided in the parts' favour, and only what no member of THAT set
//! blocks is loose. Two parts that only block each other are in neither set.
//!
//! **Lattice.** Every measurement is decided on [`Status`]; any unmeasured sample
//! (the dependency-free stub has no kernel, a near-boundary value, a failed
//! transform) taints the claim INDETERMINATE — never a pass. A claim with no
//! blocker that qualifies or may (above) and no taint is a confident FAIL → the part is loose
//! (`E0366`).
//! Sampling under-estimates the swept volume, so a missed thin blocker can only
//! report a part loose that is in fact retained — the safe direction.
//!
//! Determinism: members are scanned in member order, samples in a fixed order, the
//! fixpoint in member order; everything is a `Vec`.

use crate::assembly::{
    reach_avoiding, AssemblyGraph, ClaimKind, LoosePart, LooseReason, LooseReport, RetentionClaim,
    SolveResult,
};
use crate::assembly_collision::PRESS_FIT_ALLOWANCE;
use crate::diag::Diagnostic;
use crate::discharge::{Status, NEAR_BOUNDARY_EPSILON};
use crate::geom::{
    lower_with_placements_with_warnings, placement_of, BBox, GeometryBackend, Handle,
};
use crate::insertion::MOTION_CLEARANCE_ALLOWANCE;
use crate::ir::Design;
use crate::span::Span;

mod follow;
mod groove;
mod travel;

/// The lift-off before the first sample (mm): moves the part off its pocket floor so
/// the seat contact itself is never read as a block.
const LIFT_EPSILON_MM: f64 = 0.05;
/// The largest sweep step (mm).
const MAX_STEP_MM: f64 = 2.0;
/// The smallest sweep step (mm) — a floor so a razor-thin part cannot explode the
/// sample count.
const MIN_STEP_MM: f64 = 0.25;
/// The sample ceiling per lift claim (the step grows past it — still the safe
/// direction: fewer samples can only miss a blocker, reporting loose).
const MAX_SAMPLES: usize = 2000;
/// The spin probe angle (radians, 10°): large enough that a square board in a
/// clearance pocket jams, small enough to stay a local probe.
const SPIN_PROBE_RAD: f64 = 10.0 * std::f64::consts::PI / 180.0;
/// The extra travel beyond the assembly's extent along the lift axis (mm).
const CLEAR_MARGIN_MM: f64 = 1.0;

/// The verdict on one retention claim.
#[derive(Clone, Debug, PartialEq)]
pub struct ClaimResult {
    /// The member the claim is about.
    pub member: usize,
    /// The claim itself.
    pub claim: RetentionClaim,
    /// Pass (retained), Fail (free — loose), Indeterminate (unmeasured).
    pub status: Status,
    /// The members found in the way (lift) / form-locking it (spin), in member
    /// order — whether or not they qualified.
    pub blockers: Vec<usize>,
    /// A human detail line.
    pub detail: String,
}

/// Every claim's verdict, in loose-report order.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct RetentionReport {
    /// One result per claim.
    pub results: Vec<ClaimResult>,
    /// Every `rest`'s contact proof, in edge order ([`rest_contact`]).
    pub rests: Vec<RestContact>,
    /// The screwed parts the retention view could not reduce to their turn core
    /// (`W0771`): never counted as a stop, and a claim they make or would hold is not
    /// proven (INDETERMINATE).
    pub untraced: Vec<crate::mechanism::UntracedTurn>,
}

/// How close (mm) a part only set down on a `rest` must come to its support: the contact
/// tolerance of the collision meshes.
pub const REST_CONTACT_MM: f64 = crate::collide::CONTACT_TOLERANCE_MM;

/// Whether a `rest` really sets its part DOWN on its support: a rest holds the part by its
/// weight only, and the locators' frames say nothing about where the solids are (a locator
/// drawn above the support's face leaves the part floating). The solved bodies must touch.
#[derive(Clone, Debug, PartialEq)]
pub struct RestContact {
    /// The `rest` connector.
    pub connector: usize,
    /// The support's member.
    pub support: usize,
    /// The member set down on it.
    pub member: usize,
    /// That member's shape (for its loose entry).
    pub shape: crate::ir::ShapeId,
    /// Pass (it touches), Fail (a measured gap), Indeterminate (not measured).
    pub status: Status,
    /// The measured separation (mm).
    pub gap: Option<f64>,
    /// A human detail line.
    pub detail: String,
}

/// The raw measurement of one claim before the constrained-blocker fixpoint.
#[derive(Clone)]
struct Probe {
    member: usize,
    claim: RetentionClaim,
    /// Spin only: the part is axisymmetric about the axis (the claim holds outright).
    symmetric: bool,
    /// Members confidently in the way / form-locking.
    hits: Vec<usize>,
    /// Some measurement could not be made.
    tainted: bool,
    /// Why the claim is not proven although something is in the way (it is then tainted):
    /// the detail line of its INDETERMINATE verdict.
    unproven: Option<String>,
    /// A run-off claim's own detail when it holds (the stop, where, the capture), or why it
    /// holds outright (a closed path; its track's side names the carriage as what holds it).
    held: Option<String>,
}

/// PROVE (or disprove) every [`LooseReason::PendingRetention`] claim in `loose`
/// against the solved geometry. Generic over any [`GeometryBackend`]; with the
/// stub every claim is `Indeterminate` (never a silent pass). See the module docs.
pub fn prove_retention(
    design: &Design,
    graph: &AssemblyGraph,
    _solved: &SolveResult,
    loose: &LooseReport,
    backend: &mut impl GeometryBackend,
) -> RetentionReport {
    let pending: Vec<&LoosePart> = loose
        .loose
        .iter()
        .filter(|l| l.reason == LooseReason::PendingRetention)
        .collect();
    // Every `rest` (support member, member set down): its contact is proven whether or not
    // a claim is pending.
    let rest_edges: Vec<(usize, usize, usize)> = graph
        .edges
        .iter()
        .filter(|e| {
            design
                .connectors
                .get(e.connector)
                .is_some_and(|c| matches!(c.kind, crate::ir::ConnectorKind::Rest { .. }))
        })
        .map(|e| {
            // The part is the second operand; a ground part sets its support down instead.
            let (support, member) = if e.b == 0 { (e.b, e.a) } else { (e.a, e.b) };
            (e.connector, support, member)
        })
        .collect();
    if pending.is_empty() && rest_edges.is_empty() {
        return RetentionReport::default();
    }
    let shape_of = |m: usize| {
        graph
            .parts
            .get(m)
            .map(|p| p.shape)
            .unwrap_or(crate::ir::ShapeId(0))
    };
    let indeterminate_all = |why: &str| RetentionReport {
        results: pending
            .iter()
            .flat_map(|l| {
                l.claims.iter().map(move |c| ClaimResult {
                    member: l.member,
                    claim: *c,
                    status: Status::Indeterminate,
                    blockers: Vec::new(),
                    detail: why.to_string(),
                })
            })
            .collect(),
        rests: rest_edges
            .iter()
            .map(|&(connector, support, member)| RestContact {
                connector,
                support,
                member,
                shape: shape_of(member),
                status: Status::Indeterminate,
                gap: None,
                detail: why.to_string(),
            })
            .collect(),
        untraced: Vec::new(),
    };
    let claims: Vec<(usize, RetentionClaim)> = pending
        .iter()
        .flat_map(|l| l.claims.iter().map(move |c| (l.member, *c)))
        .collect();
    let Measured {
        rests,
        untraced,
        probes,
    } = match measure_memoized(design, graph, _solved, &rest_edges, &claims, backend) {
        Ok(m) => m,
        Err(why) => return indeterminate_all(&why),
    };
    if pending.is_empty() {
        return RetentionReport {
            results: Vec::new(),
            rests,
            untraced,
        };
    }
    let n = graph.parts.len();

    // RIGID CLUSTERS: parts screwed / glued / attached together move as one body. A hub
    // or carriage (an `Axial` claim) moves with its own cluster and is captured only by its
    // joint partner's cluster (the fork that holds the pin, the legs and the head that
    // hold a slide) — never by a part that merely moves with the mechanism.
    let cluster = rigid_clusters(design, graph);

    // The constrained base set: ground + every member not flagged at all — but never a
    // part set down on a `rest` it is not shown to touch.
    // Such a part (a hinged lid on a pivot plus a floating rest) stays out of the set for
    // good: its slide-off claims holding does not show where it is, so it holds nothing.
    let flagged: Vec<usize> = loose.loose.iter().map(|l| l.member).collect();
    let mut retained: Vec<bool> = (0..n).map(|m| m == 0 || !flagged.contains(&m)).collect();
    // A part fixed to an unrested one is not shown where it stands either — unless that
    // body is fixed to ground, which is.
    let mut unrested = vec![false; n];
    let mut floating = vec![false; n];
    for r in rests.iter().filter(|r| r.status != Status::Pass) {
        let Some(&c) = cluster.get(r.member) else {
            continue;
        };
        let grounded = cluster.first() == Some(&c);
        for m in 0..n {
            if m == r.member || (!grounded && cluster.get(m) == Some(&c)) {
                retained[m] = false;
                unrested[m] = true;
                floating[m] |= r.status == Status::Fail;
            }
        }
    }

    // Ground reachability with each claimant removed (a blocker must not depend on it).
    let reach_without: Vec<Vec<bool>> = (0..n).map(|m| reach_avoiding(graph, m)).collect();
    // A `rail_along`'s TRACK hangs on its carriage alone (its claim is made there only then): the
    // first member of the carriage's rigid body that is not held, which leaves the track unheld
    // with it, stopped and captured on that carriage or not.
    let unheld_carriage = |probe: &Probe, held: &[bool]| -> Option<usize> {
        let track = probe.claim.kind == ClaimKind::Travel
            && graph
                .edges
                .iter()
                .any(|e| e.connector == probe.claim.connector && e.a == probe.member);
        let body = *cluster.get(probe.claim.partner).filter(|_| track)?;
        // (A body fixed to ground holds whatever else its parts still owe.)
        if cluster.first() == Some(&body) {
            return None;
        }
        (0..n).find(|&m| cluster[m] == body && !held.get(m).copied().unwrap_or(false))
    };
    let qualifies_at_its_angle = |probe: &Probe, b: usize, retained: &[bool]| {
        // An axial (travel) claim's hits are its partner's cluster by construction.
        if matches!(probe.claim.kind, ClaimKind::Axial | ClaimKind::Travel) {
            return b != probe.member && unheld_carriage(probe, retained).is_none();
        }
        b != probe.member
            && retained.get(b).copied().unwrap_or(false)
            && reach_without[probe.member].get(b).copied().unwrap_or(false)
    };
    // A screwed part the view could not turn (W0771) is at its modeled angle only: it
    // stops nothing, and nothing is proven to stop it (at another angle it may pass).
    let untraced_member = |m: usize| untraced.iter().any(|u| u.member == m);
    // A part whose rest contact is not proven is not shown where it stands: it stops
    // nothing, and the fixpoint never admits it. An axial claim is the exception: it asks
    // whether a hub leaves its partner's pin, which holds wherever that partner stands.
    let unrested_member = |m: usize| unrested.get(m).copied().unwrap_or(false);
    let unrested_stop = |probe: &Probe, b: usize| {
        !matches!(probe.claim.kind, ClaimKind::Axial | ClaimKind::Travel) && unrested_member(b)
    };
    let qualifies = |probe: &Probe, b: usize, retained: &[bool]| {
        !untraced_member(b)
            && !untraced_member(probe.member)
            && !unrested_stop(probe, b)
            && qualifies_at_its_angle(probe, b, retained)
    };
    // Deterministic fixpoint: at most n rounds, each admitting newly-retained members.
    let pending_members: Vec<usize> = pending
        .iter()
        .map(|l| l.member)
        .filter(|&m| !unrested_member(m))
        .collect();
    retention_fixpoint(&pending_members, &probes, &mut retained, qualifies);

    // The members that MAY be constrained: the same set again with everything left unproven
    // decided in the parts' favour (a measurement that could not be made, a screwed part the
    // view could not turn, a rest contact not measured). What is not in it is loose however
    // those come out; a part in the way that is in it, but not proven retained, holds nothing —
    // and does not leave what it blocks free either: that claim is undecided with it.
    let mut possible: Vec<bool> = (0..n)
        .map(|m| (m == 0 || !flagged.contains(&m)) && !floating[m])
        .collect();
    let in_favour: Vec<Probe> = probes
        .iter()
        .map(|p| Probe {
            symmetric: p.symmetric || p.tainted,
            ..p.clone()
        })
        .collect();
    let open_members: Vec<usize> = pending
        .iter()
        .map(|l| l.member)
        .filter(|&m| !floating[m])
        .collect();
    let may_hold = |probe: &Probe, b: usize, possible: &[bool]| {
        (matches!(probe.claim.kind, ClaimKind::Axial | ClaimKind::Travel) || !floating[b])
            && qualifies_at_its_angle(probe, b, possible)
    };
    retention_fixpoint(&open_members, &in_favour, &mut possible, may_hold);

    let results = probes
        .iter()
        .map(|p| {
            let holding: Vec<usize> = p
                .hits
                .iter()
                .copied()
                .filter(|&b| qualifies(p, b, &retained))
                .collect();
            // A part in the way that is not proven retained, but not loose either.
            let unproven_stop = p.hits.iter().copied().find(|&b| may_hold(p, b, &possible));
            let (status, detail) = if let (true, Some(why)) = (p.symmetric, &p.held) {
                (Status::Pass, why.clone())
            } else if p.symmetric {
                (
                    Status::Pass,
                    "axisymmetric about the nest axis — turning it changes nothing".to_string(),
                )
            } else if let (Some(_), Some(why)) = (holding.first(), &p.held) {
                (Status::Pass, why.clone())
            } else if let Some(&b) = holding.first() {
                let what = match p.claim.kind {
                    ClaimKind::Lift => "retained by",
                    ClaimKind::Axial | ClaimKind::Travel => "stopped by",
                    ClaimKind::Spin => "form-locked against spin by",
                };
                (Status::Pass, format!("{what} part #{b}"))
            } else if let (Some(why), Some(c)) = (&p.held, unheld_carriage(p, &retained)) {
                // (Never a failure of the track's own: what is wrong is the carriage's to say.)
                (
                    Status::Indeterminate,
                    format!(
                        "{why}; but it hangs on that carriage, and part #{c} there is not proven held \
                         itself; not reported retained"
                    ),
                )
            } else if let Some(note) = p
                .hits
                .iter()
                .find(|&&b| qualifies_at_its_angle(p, b, &retained))
                .and_then(|&b| crate::mechanism::untraced_note(&untraced, &[p.member, b]))
            {
                (
                    Status::Indeterminate,
                    format!("{note}, so it proves no stop at every angle; not reported retained"),
                )
            } else if let Some(&b) = p
                .hits
                .iter()
                .filter(|&&b| b != p.member && unrested_stop(p, b))
                .min_by_key(|&&b| floating.get(b).copied().unwrap_or(false))
            {
                // Floating (E0786): it is not there, so it holds nothing. Unmeasured (W0786):
                // it may rest as modeled, so the claim is undecided, never a failure. A probe
                // that could not measure every sample may have missed a real stop, and another
                // part in the way may be retained: undecided.
                let floats = floating.get(b).copied().unwrap_or(false);
                let status = if floats && !p.tainted && unproven_stop.is_none() {
                    Status::Fail
                } else {
                    Status::Indeterminate
                };
                (
                    status,
                    format!(
                        "part #{b} is in the way, but its `rest` contact is not proven, so it is \
                         not shown where it stands and holds nothing"
                    ),
                )
            } else if let (true, Some(why)) = (p.tainted, &p.unproven) {
                (Status::Indeterminate, why.clone())
            } else if p.tainted {
                (
                    Status::Indeterminate,
                    "could not be confidently measured (no kernel, a near-boundary overlap, or \
                     an unbuildable probe); not reported retained"
                        .to_string(),
                )
            } else if let Some(b) = unproven_stop {
                (
                    Status::Indeterminate,
                    format!(
                        "part #{b} is in the way, but its own retention is not proven, so it is not \
                         shown to hold this one; not reported retained"
                    ),
                )
            } else {
                let why = match p.claim.kind {
                    ClaimKind::Lift if p.hits.is_empty() => {
                        "nothing blocks it from lifting out".to_string()
                    }
                    ClaimKind::Lift => format!(
                        "only parts {} are in the way, and none of them is constrained \
                         independently of it",
                        list(&p.hits)
                    ),
                    ClaimKind::Spin => "it is free to spin in its nest (not axisymmetric, and \
                                         nothing constrained form-locks it)"
                        .to_string(),
                    ClaimKind::Axial if p.hits.is_empty() => {
                        "nothing stops it from sliding off its pin / guide this way".to_string()
                    }
                    ClaimKind::Axial => format!(
                        "only parts {} are in the way, and none of them is held independently \
                         of it",
                        list(&p.hits)
                    ),
                    ClaimKind::Travel => p.unproven.clone().unwrap_or_else(|| {
                        "nothing stops it from running off the end of its path this way".into()
                    }),
                };
                (Status::Fail, why)
            };
            ClaimResult {
                member: p.member,
                claim: p.claim,
                status,
                blockers: p.hits.clone(),
                detail,
            }
        })
        .collect();
    RetentionReport {
        results,
        rests,
        untraced,
    }
}

/// What [`prove_retention`] measures on the geometry: every `rest`'s contact, the screwed
/// parts the view could not turn, and each claim's probe (in claim order).
#[derive(Clone)]
struct Measured {
    rests: Vec<RestContact>,
    untraced: Vec<crate::mechanism::UntracedTurn>,
    probes: Vec<Probe>,
}

/// The last retention view measured on this thread: its design, graph and solve, the
/// backend type, and what was measured (`rests` / `untraced` in full, the probes of the
/// claims asked so far).
struct Memo {
    backend: &'static str,
    design: Design,
    graph: AssemblyGraph,
    solved: SolveResult,
    rests: Vec<RestContact>,
    untraced: Vec<crate::mechanism::UntracedTurn>,
    probes: Vec<Probe>,
}

thread_local! {
    static MEMO: std::cell::RefCell<Option<Memo>> = const { std::cell::RefCell::new(None) };
}

/// A thread's retention memo, handed to another thread ([`take_thread_memo`] /
/// [`adopt_thread_memo`]): the motion check's side lane measures the spring scene's
/// retention, and the thread that runs the assembly's own retention proofs reuses it. The
/// memo holds what was measured of a view, its graph and solve on a backend type — plain
/// values, the same whichever thread or backend instance measured them.
pub(crate) struct ThreadMemo(Memo);

/// This thread's retention memo, taken out (`None` when it has none).
pub(crate) fn take_thread_memo() -> Option<ThreadMemo> {
    MEMO.with(|memo| memo.borrow_mut().take()).map(ThreadMemo)
}

/// Make `memo` this thread's retention memo (in place of its own): the last retention view
/// measured for this thread, as if measured here.
pub(crate) fn adopt_thread_memo(memo: ThreadMemo) {
    MEMO.with(|slot| *slot.borrow_mut() = Some(memo.0));
}

/// [`measure`], memoized: a check run proves retention on the same retention view more
/// than once (the spring scene of the motion check, then the assembly's own proof, which
/// differ only in which claims are pending). Every measurement is a function of the view,
/// its graph and solve, the backend and the claim alone — never of the other claims or of
/// which parts are flagged — so a claim measured before is reused, and only the new ones
/// are measured. Results are exactly those of measuring again.
fn measure_memoized<B: GeometryBackend>(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    rest_edges: &[(usize, usize, usize)],
    claims: &[(usize, RetentionClaim)],
    backend: &mut B,
) -> Result<Measured, String> {
    let kind = std::any::type_name::<B>();
    let hit = MEMO.with(|memo| {
        let memo = memo.borrow();
        let m = memo.as_ref()?;
        if m.backend != kind || m.graph != *graph || m.solved != *solved || m.design != *design {
            return None;
        }
        let probes = claims
            .iter()
            .map(|(member, claim)| {
                m.probes
                    .iter()
                    .find(|p| p.member == *member && p.claim == *claim)
                    .cloned()
            })
            .collect::<Option<Vec<_>>>()?;
        Some(Measured {
            rests: m.rests.clone(),
            untraced: m.untraced.clone(),
            probes,
        })
    });
    if let Some(hit) = hit {
        if crate::ride_assembly::profiling() {
            eprintln!(
                "[assembly-profile]   retention: {} claims reused",
                claims.len()
            );
        }
        return Ok(hit);
    }
    if crate::ride_assembly::profiling() {
        MEMO.with(|memo| {
            if let Some(m) = memo.borrow().as_ref() {
                eprintln!(
                    "[assembly-profile]   retention: measured again (same backend {}, graph {}, solve {}, design {})",
                    m.backend == kind,
                    m.graph == *graph,
                    m.solved == *solved,
                    m.design == *design
                );
            }
        });
    }
    let measured = measure(design, graph, solved, rest_edges, claims, backend)?;
    MEMO.with(|memo| {
        let mut memo = memo.borrow_mut();
        let same = memo.as_ref().is_some_and(|m| {
            m.backend == kind && m.graph == *graph && m.solved == *solved && m.design == *design
        });
        if !same {
            *memo = Some(Memo {
                backend: kind,
                design: design.clone(),
                graph: graph.clone(),
                solved: solved.clone(),
                rests: measured.rests.clone(),
                untraced: measured.untraced.clone(),
                probes: Vec::new(),
            });
        }
        if let Some(m) = memo.as_mut() {
            for p in &measured.probes {
                if !m
                    .probes
                    .iter()
                    .any(|q| q.member == p.member && q.claim == p.claim)
                {
                    m.probes.push(p.clone());
                }
            }
        }
    });
    Ok(measured)
}

/// Lower the view and measure every rest contact and every claim's probe (`Err`: the
/// geometry could not be built, the reason).
fn measure<B: GeometryBackend>(
    design: &Design,
    graph: &AssemblyGraph,
    _solved: &SolveResult,
    rest_edges: &[(usize, usize, usize)],
    claims: &[(usize, RetentionClaim)],
    backend: &mut B,
) -> Result<Measured, String> {
    let n = graph.parts.len();
    let shape_of = |m: usize| {
        graph
            .parts
            .get(m)
            .map(|p| p.shape)
            .unwrap_or(crate::ir::ShapeId(0))
    };
    // A screwed part the view could not reduce to its turn core (W0771) stands at its
    // modeled angle: never a stop, and no claim of its own passes.
    let (mut placements, untraced) = match lower_with_placements_with_warnings(design, backend) {
        Ok(l) => (l.placements, l.untraced),
        Err(d) => {
            return Err(d
                .first()
                .map(|d| format!("geometry could not be built: {}", d.message))
                .unwrap_or_else(|| "geometry could not be built".into()));
        }
    };
    if !design.printed_leaves.is_empty() {
        crate::spring_pose::printed::apply_working_members(
            design,
            graph,
            _solved,
            &mut placements,
            false,
            backend,
        )
        .map_err(|d| d.message)?;
    }
    let handles: Vec<Option<Handle>> = graph
        .parts
        .iter()
        .map(|p| placement_of(&placements, p.shape))
        .collect();
    let bboxes: Vec<Option<BBox>> = handles
        .iter()
        .map(|h| h.and_then(|h| backend.measure_bbox(h).ok()))
        .collect();
    let mut rests: Vec<RestContact> = rest_edges
        .iter()
        .map(|&(connector, support, member)| {
            rest_contact(
                design,
                graph,
                backend,
                &handles,
                &untraced,
                connector,
                support,
                member,
                shape_of(member),
            )
        })
        .collect();
    confirm_rest_gaps(design, graph, backend, &mut rests);
    let cluster = rigid_clusters(design, graph);
    let mut shared = AxialShared::default();
    let mut travel_shared = travel::TravelShared::default();
    let t_claims = std::time::Instant::now();
    let mut probes: Vec<Probe> = Vec::new();
    for &(member, ref claim) in claims {
        let t_claim = std::time::Instant::now();
        let probe = match claim.kind {
            ClaimKind::Lift => probe_lift(backend, &handles, &bboxes, member, claim),
            ClaimKind::Axial => {
                let own: Vec<usize> = (0..n).filter(|&m| cluster[m] == cluster[member]).collect();
                let theirs: Vec<usize> = (0..n)
                    .filter(|&m| {
                        cluster[m] == cluster[claim.partner] && cluster[m] != cluster[member]
                    })
                    .collect();
                // Only a stop BEFORE the hub / carriage leaves its pin / guide holds it.
                let limit = axial_limit(
                    design,
                    graph,
                    _solved,
                    backend,
                    &mut shared,
                    &handles,
                    &bboxes,
                    member,
                    claim,
                    &untraced,
                );
                if crate::ride_assembly::profiling() {
                    eprintln!(
                        "[assembly-profile]   retention axial #{member} on #{}: limit {limit:?}, own {} theirs {}",
                        claim.partner,
                        own.len(),
                        theirs.len()
                    );
                }
                probe_axial(
                    backend,
                    &mut shared,
                    &handles,
                    &bboxes,
                    (member, claim),
                    (&own, &theirs),
                    limit,
                    &untraced,
                )
            }
            ClaimKind::Spin => probe_spin(backend, &handles, member, claim),
            ClaimKind::Travel => {
                let theirs: Vec<usize> = (0..n)
                    .filter(|&m| {
                        cluster[m] == cluster[claim.partner] && cluster[m] != cluster[member]
                    })
                    .collect();
                let own: Vec<usize> = (0..n).filter(|&m| cluster[m] == cluster[member]).collect();
                travel::probe_travel(
                    design,
                    graph,
                    _solved,
                    backend,
                    (&handles, &bboxes),
                    (member, claim),
                    (&own, &theirs),
                    &mut travel_shared,
                    &untraced,
                )
            }
        };
        if t_claim.elapsed().as_secs_f64() > 1.0 {
            use std::sync::atomic::Ordering::Relaxed;
            crate::ride_assembly::note(
                &format!(
                    "  retention claim part #{member} {:?} (partner #{}, axis {:?}): hits {:?}, tainted {}; sweep kernel {} booleans {:.1} s, {} clear windows {:.1} s for {} samples, at rest {} booleans {:.1} s so far",
                    claim.kind,
                    claim.partner,
                    claim.axis,
                    probe.hits,
                    probe.tainted,
                    SWEEP_KERNEL.load(Relaxed),
                    SWEEP_KERNEL_MICROS.load(Relaxed) as f64 * 1e-6,
                    SWEEP_WINDOWS.load(Relaxed),
                    SWEEP_WINDOW_MICROS.load(Relaxed) as f64 * 1e-6,
                    SWEEP_WINDOW_SAMPLES.load(Relaxed),
                    REST_KERNEL.load(Relaxed),
                    REST_KERNEL_MICROS.load(Relaxed) as f64 * 1e-6
                ),
                t_claim,
            );
        }
        probes.push(probe);
    }
    if crate::ride_assembly::profiling() {
        use std::sync::atomic::Ordering::Relaxed;
        eprintln!(
            "[assembly-profile]   retention: {} claims measured: {:.3} s; so far sweep kernel {} booleans {:.1} s, {} clear windows {:.1} s for {} samples, at rest {} booleans {:.1} s",
            claims.len(),
            t_claims.elapsed().as_secs_f64(),
            SWEEP_KERNEL.load(Relaxed),
            SWEEP_KERNEL_MICROS.load(Relaxed) as f64 * 1e-6,
            SWEEP_WINDOWS.load(Relaxed),
            SWEEP_WINDOW_MICROS.load(Relaxed) as f64 * 1e-6,
            SWEEP_WINDOW_SAMPLES.load(Relaxed),
            REST_KERNEL.load(Relaxed),
            REST_KERNEL_MICROS.load(Relaxed) as f64 * 1e-6
        );
    }
    Ok(Measured {
        rests,
        untraced,
        probes,
    })
}

/// The deterministic constrained-blocker fixpoint: at most `retained.len()` rounds, in
/// member order, each admitting a pending member whose every probe holds (symmetric,
/// or blocked by a qualifying member). A member with NO probes proves nothing and is
/// never admitted — a vacuous `all()` would otherwise let it certify others as their
/// blocker while itself staying pending forever.
fn retention_fixpoint(
    pending: &[usize],
    probes: &[Probe],
    retained: &mut [bool],
    qualifies: impl Fn(&Probe, usize, &[bool]) -> bool,
) {
    for _ in 0..retained.len() {
        let mut changed = false;
        for &m in pending {
            if retained.get(m).copied().unwrap_or(true) {
                continue;
            }
            let mut mine = probes.iter().filter(|p| p.member == m).peekable();
            let all_hold = mine.peek().is_some()
                && mine.all(|p| p.symmetric || p.hits.iter().any(|&b| qualifies(p, b, retained)));
            if all_hold {
                retained[m] = true;
                changed = true;
            }
        }
        if !changed {
            break;
        }
    }
}

/// Fold a [`RetentionReport`] into the loose report: a member whose every claim
/// PASSED is removed (it is constrained); a member with a FAILED claim becomes
/// [`LooseReason::Unretained`] (a nest's lift / spin) or [`LooseReason::SlidesOff`] (a
/// pivot's / slide's / rail's slide-off), by its first failed claim; anything else stays
/// pending (indeterminate).
pub fn apply_retention(loose: &mut LooseReport, report: &RetentionReport) {
    loose.loose.retain_mut(|lp| {
        if lp.reason != LooseReason::PendingRetention {
            return true;
        }
        let mine: Vec<&ClaimResult> = report
            .results
            .iter()
            .filter(|r| r.member == lp.member)
            .collect();
        if mine.is_empty() {
            return true;
        }
        if let Some(fail) = mine.iter().find(|r| r.status == Status::Fail) {
            lp.reason = if matches!(fail.claim.kind, ClaimKind::Axial | ClaimKind::Travel) {
                LooseReason::SlidesOff
            } else {
                LooseReason::Unretained
            };
            lp.detail = Some(fail.detail.clone());
            return true;
        }
        // Every claim passed: constrained, drop it; else it stays pending.
        !mine.iter().all(|r| r.status == Status::Pass)
    });
    // A part set down on a `rest` it does not touch is loose (nothing holds it where it is
    // drawn); one whose contact was not measured is not proven constrained (pending).
    for r in report.rests.iter().filter(|r| r.status != Status::Pass) {
        let detail = format!(
            "it is not shown to be set down on its `rest` support (part #{}): {}",
            r.support, r.detail
        );
        match loose.loose.iter_mut().find(|l| l.member == r.member) {
            Some(lp) => {
                if r.status == Status::Fail && lp.reason == LooseReason::PendingRetention {
                    lp.reason = LooseReason::ResidualFreedom;
                    lp.detail = Some(detail);
                }
            }
            None => loose.loose.push(LoosePart {
                member: r.member,
                shape: r.shape,
                reason: if r.status == Status::Fail {
                    LooseReason::ResidualFreedom
                } else {
                    LooseReason::PendingRetention
                },
                residual: crate::ir::DofSet::EMPTY,
                detail: Some(detail),
                claims: Vec::new(),
            }),
        }
    }
    loose.loose.sort_by_key(|l| l.member);
}

/// One `E0366` per FAILED claim, at its connector, naming the free motion in world
/// terms: a `nest`'s lift / spin claim says the part is not retained in its nest; a
/// pivot's / slide's / rail's slide-off claim says the part can slide off its pin / guide
/// along the axis and names that connector and its partner. Then one `E0786` per `rest` its
/// part is measured not to touch, one `W0786` per `rest` whose contact was not measured, and
/// one `W0771` per screwed part the retention view could not reduce to its turn core.
pub fn retention_diagnostics(design: &Design, report: &RetentionReport) -> Vec<Diagnostic> {
    let rest_span = |c: usize| {
        design
            .connectors
            .get(c)
            .map(|c| c.span)
            .unwrap_or(Span::new(0, 0))
    };
    let rests = report
        .rests
        .iter()
        .filter(|r| r.status != Status::Pass)
        .map(|r| {
            if r.status == Status::Fail {
                Diagnostic::error(
                    format!(
                    "this `rest` does not set part #{} down on part #{}: {}. A part only set down \
                     must touch what it rests on (within {}mm). Put the support's locator on the \
                     support's face (its +Z out of it) and the part's on the face it stands on",
                    r.member,
                    r.support,
                    r.detail,
                    crate::ir::format_value(REST_CONTACT_MM)
                ),
                    rest_span(r.connector),
                )
                .with_code("E0786")
            } else {
                Diagnostic::warning(
                    format!(
                        "the contact of this `rest` (part #{} on part #{}) is not proven: {}",
                        r.member, r.support, r.detail
                    ),
                    rest_span(r.connector),
                )
                .with_code("W0786")
            }
        });
    let claims: Vec<Diagnostic> = report
        .results
        .iter()
        .filter(|r| r.status == Status::Fail)
        .map(|r| {
            let conn = design.connectors.get(r.claim.connector);
            let span = conn.map(|c| c.span).unwrap_or(Span::new(0, 0));
            let [x, y, z] = r.claim.axis;
            let message = match r.claim.kind {
                ClaimKind::Axial => format!(
                    "part #{} can slide off its pin / guide: its `{}` with part #{} leaves it \
                     free to slide along ({x:.3}, {y:.3}, {z:.3}) — {}. Stop it on that side: a \
                     head, shoulder or collar on the pin / guide, or a member held independently \
                     of it (a cap fixed to the frame)",
                    r.member,
                    conn.map(|c| c.kind.name()).unwrap_or("joint"),
                    r.claim.partner,
                    r.detail
                ),
                ClaimKind::Travel => format!(
                    "part #{} can run off the end of its path: its `rail_along` with part #{} \
                     leaves it free to travel on along ({x:.3}, {y:.3}, {z:.3}) — {}. Stop it on \
                     that side before the carriage's frame leaves the path: an end wall or a stop \
                     on the track (mounted after the two are threaded together), or keep the path \
                     closed",
                    r.member, r.claim.partner, r.detail
                ),
                ClaimKind::Lift if crate::assembly::claim_is_dovetail(design, &r.claim) => format!(
                    "part #{} is not held in its dovetail: it slides back out along \
                     ({x:.3}, {y:.3}, {z:.3}) — {}. A dovetail holds everything but that slide: \
                     screw or bolt the two halves together (`screw(…)` / `bolt(…)`), or close \
                     something constrained over it",
                    r.member, r.detail
                ),
                ClaimKind::Lift | ClaimKind::Spin => {
                    let motion = if r.claim.kind == ClaimKind::Lift {
                        format!("lifting out along ({x:.3}, {y:.3}, {z:.3})")
                    } else {
                        format!("spinning about ({x:.3}, {y:.3}, {z:.3})")
                    };
                    format!(
                        "part #{} is not retained in its nest: it is free against {motion} — {}. \
                         Close something constrained over it (a bolted cover), or bond it with \
                         `glue(...)`",
                        r.member, r.detail
                    )
                }
            };
            Diagnostic::error(message, span).with_code("E0366")
        })
        .collect();
    let turns = report.untraced.iter().map(|u| u.warning(design));
    claims.into_iter().chain(rests).chain(turns).collect()
}

/// Whether member `m` is its REAL geometry in `design`: always outside an assembly view; on
/// one ([`crate::mechanism::retention_view`] / `check_view`) only when it is no screwed part
/// and holds no printed thread (the views thin / widen exactly those).
fn exact_in_view(design: &Design, graph: &AssemblyGraph, m: usize) -> bool {
    if !design.check_view {
        return true;
    }
    if crate::mechanism::screwed_members(design, graph)
        .iter()
        .any(|&(member, _, _)| member == m)
    {
        return false;
    }
    let Some(part) = graph.parts.get(m) else {
        return false;
    };
    let mut seen = vec![false; design.shapes.len()];
    let mut stack = vec![part.shape];
    while let Some(id) = stack.pop() {
        let Some(slot) = seen.get_mut(id.0) else {
            return false;
        };
        if *slot {
            continue;
        }
        *slot = true;
        if design.threads.iter().any(|t| t.shape == id) {
            return false;
        }
        if let Some(s) = design.shapes.get(id.0) {
            stack.extend(s.inputs.iter().copied());
        }
    }
    true
}

/// The contact proof of one `rest` ([`RestContact`]): the kernel SEPARATION of the solved
/// support and part. Within [`REST_CONTACT_MM`] it touches (on a subset view the real parts
/// are closer still) — unless one of them is a screwed part the view could not turn
/// (`W0771`, `untraced`): it is measured at its modeled angle only, and at another angle it
/// may float, so that contact is indeterminate. A larger gap is a FAIL when both are their
/// real geometry, else indeterminate (the view may have thinned what touches); unmeasured is
/// indeterminate.
#[allow(clippy::too_many_arguments)]
fn rest_contact(
    design: &Design,
    graph: &AssemblyGraph,
    backend: &mut impl GeometryBackend,
    handles: &[Option<Handle>],
    untraced: &[crate::mechanism::UntracedTurn],
    connector: usize,
    support: usize,
    member: usize,
    shape: crate::ir::ShapeId,
) -> RestContact {
    let mut out = RestContact {
        connector,
        support,
        member,
        shape,
        status: Status::Indeterminate,
        gap: None,
        detail: String::new(),
    };
    let (Some(a), Some(b)) = (
        handles.get(support).copied().flatten(),
        handles.get(member).copied().flatten(),
    ) else {
        out.detail = "a part could not be built, so the contact was not measured".into();
        return out;
    };
    let gap = match backend.separation(a, b) {
        Ok(g) if g.is_finite() => g.max(0.0),
        Ok(_) => {
            out.detail = "the separation measured is not finite".into();
            return out;
        }
        Err(e) => {
            out.detail = format!("the separation could not be measured: {}", e.message);
            return out;
        }
    };
    out.gap = Some(gap);
    let shown = crate::ir::format_value(round4(gap));
    let at_its_angle = crate::mechanism::untraced_note(untraced, &[support, member]);
    if let (true, Some(note)) = (gap <= REST_CONTACT_MM, &at_its_angle) {
        out.detail =
            format!("a {shown}mm gap, but {note}, so it is not shown to touch at every angle");
    } else if gap <= REST_CONTACT_MM {
        out.status = Status::Pass;
        out.detail = format!("it touches its support (gap {shown}mm)");
    } else if exact_in_view(design, graph, support) && exact_in_view(design, graph, member) {
        out.status = Status::Fail;
        out.detail = format!("it floats {shown}mm away from its support (measured separation)");
    } else {
        out.detail = format!(
            "a {shown}mm gap on the check geometry, which thins printed threads and screwed parts \
             — the real parts may touch"
        );
    }
    out
}

/// A gap measured on the SUBSET view (the retention view thins printed threads and screwed
/// parts) proves nothing about the real parts: measure those rests again on the SUPERSET
/// check view ([`crate::mechanism::check_view`] — threads at their major cylinders, screwed
/// parts as their turn envelopes); a gap there is a real gap at least as large (FAIL). Built
/// only when such a rest exists; otherwise the rest stays indeterminate.
fn confirm_rest_gaps(
    design: &Design,
    graph: &AssemblyGraph,
    backend: &mut impl GeometryBackend,
    rests: &mut [RestContact],
) {
    let unsure = |r: &RestContact| {
        r.status == Status::Indeterminate && r.gap.is_some_and(|g| g > REST_CONTACT_MM)
    };
    if !design.view_subset || !rests.iter().any(unsure) {
        return;
    }
    let sup = crate::mechanism::check_view(design);
    let Ok(lowered) = lower_with_placements_with_warnings(&sup, backend) else {
        return;
    };
    let placements = lowered.placements;
    let handle = |m: usize| {
        graph
            .parts
            .get(m)
            .and_then(|p| placement_of(&placements, p.shape))
    };
    for r in rests.iter_mut().filter(|r| unsure(r)) {
        // A screwed part the view could not grow to its turn envelope (W0771) is no
        // superset there: its gap proves nothing about the real one.
        if crate::mechanism::untraced_note(&lowered.untraced, &[r.support, r.member]).is_some() {
            continue;
        }
        let (Some(a), Some(b)) = (handle(r.support), handle(r.member)) else {
            continue;
        };
        if let Ok(g) = backend.separation(a, b) {
            if g.is_finite() && g > REST_CONTACT_MM {
                r.status = Status::Fail;
                r.gap = Some(g);
                r.detail = format!(
                    "it floats {}mm away from its support (measured separation on geometry that \
                     only grows printed threads and screwed parts: the real gap is no smaller)",
                    crate::ir::format_value(round4(g))
                );
            }
        }
    }
}

/// `v` rounded to 4 decimals (display only).
fn round4(v: f64) -> f64 {
    (v * 1e4).round() / 1e4
}

/// The members joined by RIGID connectors (a printed screw, a bond, an attached reference,
/// a bolt, a panel mount, a locked bayonet / peg / collar) as cluster ids (the smallest
/// member of each cluster). Deterministic union-find in member order.
pub fn rigid_clusters(design: &Design, graph: &AssemblyGraph) -> Vec<usize> {
    rigid_clusters_where(design, graph, |_| true)
}

pub(crate) fn rigid_clusters_present(
    design: &Design,
    graph: &AssemblyGraph,
    present: &[bool],
) -> Vec<usize> {
    rigid_clusters_where(design, graph, |e| present[e.a] && present[e.b])
}

pub(crate) fn rigid_clusters_where(
    design: &Design,
    graph: &AssemblyGraph,
    edge_is_present: impl Fn(&crate::assembly::AssemblyEdge) -> bool,
) -> Vec<usize> {
    connector_clusters_where(design, graph, edge_is_present, |c| is_rigid(c.kind))
}

/// Whether a connector of this kind is rigid ([`rigid_clusters`]).
pub(crate) fn is_rigid(kind: crate::ir::ConnectorKind) -> bool {
    use crate::ir::ConnectorKind as K;
    matches!(
        kind,
        K::Screw { .. }
            | K::Glued
            | K::Attach
            | K::Bolted { .. }
            | K::BoltedWithWasher { .. }
            | K::PanelMount
            | K::Bayonet { .. }
            | K::Peg { .. }
            | K::Lock { .. }
    )
}

/// Conservative six-DOF paths for transferring preload between members.
pub(crate) fn bilateral_clusters(design: &Design, graph: &AssemblyGraph) -> Vec<usize> {
    use crate::ir::DofSet;
    connector_clusters(design, graph, |c| {
        c.removed_dof() == DofSet::ALL
            && c.intended_free == DofSet::EMPTY
            && c.kind.ride().is_none()
    })
}

fn connector_clusters(
    design: &Design,
    graph: &AssemblyGraph,
    includes: impl Fn(&crate::ir::Connector) -> bool,
) -> Vec<usize> {
    connector_clusters_where(design, graph, |_| true, includes)
}

fn connector_clusters_where(
    design: &Design,
    graph: &AssemblyGraph,
    edge_is_present: impl Fn(&crate::assembly::AssemblyEdge) -> bool,
    includes: impl Fn(&crate::ir::Connector) -> bool,
) -> Vec<usize> {
    let n = graph.parts.len();
    let mut parent: Vec<usize> = (0..n).collect();
    fn find(p: &mut [usize], mut x: usize) -> usize {
        while p[x] != x {
            p[x] = p[p[x]];
            x = p[x];
        }
        x
    }
    for e in graph.edges.iter().filter(|e| edge_is_present(e)) {
        let rigid = design.connectors.get(e.connector).is_some_and(&includes);
        if rigid && e.a < n && e.b < n {
            let (ra, rb) = (find(&mut parent, e.a), find(&mut parent, e.b));
            let (lo, hi) = (ra.min(rb), ra.max(rb));
            parent[hi] = lo;
        }
    }
    (0..n).map(|m| find(&mut parent, m)).collect()
}

/// How far an axial claimant may slide before it leaves its pin / guide ([`axial_limit`]).
#[derive(Clone, Debug, PartialEq)]
enum AxialLimit {
    /// Proven by the finished geometry (mm): a stop within it holds the part, nothing within
    /// it lets the part slide off.
    Proven(f64),
    /// A LOWER bound proven by a groove capture ([`groove_engagement`], mm): a stop within
    /// `proven` holds the part, but the part may stay held farther (the capture is certified
    /// in measured sections only). It slides off only when nothing is in the way until it is
    /// `clear` of its guide (mm: the two members' boxes apart along the axis; `None`: a box
    /// unknown — never a slide-off); a stop between the two is unproven.
    Held { proven: f64, clear: Option<f64> },
    /// Only DECLARED by the locators (mm): the finished guide cannot be measured (`why`), so a
    /// stop within it proves nothing, while nothing within it still lets the part slide off.
    Declared { travel: f64, why: String },
    /// Unknown: nothing is proven either way.
    Unknown,
}

/// How far (mm) the axial claimant `member` may slide along the claim axis before it leaves
/// its pin / guide. The DECLARED length is `crate::mechanism::disengage_travel` at the solved
/// coordinate (the locators' engaged spans); `disengage_travel` measures the hub / carriage
/// (the connector's second operand) moving: a claimant on the PIN / GUIDE side moving along
/// the axis is the hub / carriage moving against it.
///
/// The locators only say where the joint is, not how long the real pin or guide is — a 20 mm
/// locator on a guide a later cut shortened to 5 mm would let a stop the carriage never
/// reaches on it (it is off the guide before) count. So the limit is bounded by the FINISHED
/// pin / guide and bore ([`rod_engagement`]: a pivot's pin in its hub, a slide's or a rail's
/// guide inside the carriage's bore; for a rail also [`groove_engagement`]: its carriage's
/// tenon in a groove of the guide — a lower bound, [`AxialLimit::Held`], when it is shorter
/// than the declared length). A pivot whose engagement cannot be measured has no limit
/// (its claims stay unproven); a slide or rail whose guide cannot be measured (a groove
/// open to its tenon, a tenon its section shows no capture of) keeps its declared length
/// only to show that nothing is in the way ([`AxialLimit::Declared`]).
#[allow(clippy::too_many_arguments)]
fn axial_limit(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    backend: &mut impl GeometryBackend,
    shared: &mut AxialShared,
    handles: &[Option<Handle>],
    bboxes: &[Option<BBox>],
    member: usize,
    claim: &RetentionClaim,
    untraced: &[crate::mechanism::UntracedTurn],
) -> AxialLimit {
    let Some(conn) = design.connectors.get(claim.connector) else {
        return AxialLimit::Unknown;
    };
    let (Some(j), Some(e)) = (
        conn.kind.mech_joint(),
        graph.edges.iter().find(|e| e.connector == claim.connector),
    ) else {
        return AxialLimit::Unknown;
    };
    let Some(wa) = crate::assembly::world_interface_frame(design, graph, solved, conn.a, e.a)
    else {
        return AxialLimit::Unknown;
    };
    let z = wa.z_axis();
    let along = z[0] * claim.axis[0] + z[1] * claim.axis[1] + z[2] * claim.axis[2];
    let dir = if member == e.a && member != e.b {
        -along
    } else {
        along
    };
    let q = crate::mechanism::joint_values(design, graph, solved)
        .get(j)
        .cloned()
        .flatten()
        .and_then(|v| v.first().copied())
        .unwrap_or(0.0);
    let declared = crate::mechanism::disengage_travel(design, claim.connector, q, dir);
    let rail = matches!(conn.kind, crate::ir::ConnectorKind::Rail { .. });
    // The engagement, and whether it is a groove capture's lower bound.
    let measured = *shared.engagement.entry(claim.connector).or_insert_with(|| {
        rod_engagement(
            design,
            graph,
            solved,
            backend,
            handles,
            bboxes,
            claim.connector,
            untraced,
        )
        .map(|r| (r, false))
        .or_else(|| {
            rail.then(|| {
                groove_engagement(
                    design,
                    graph,
                    solved,
                    backend,
                    handles,
                    bboxes,
                    claim.connector,
                )
            })
            .flatten()
            .map(|r| (r, true))
        })
    });
    match (measured, declared) {
        (Some(((against, along_pin), groove)), _) => {
            let real = if dir > 0.0 { along_pin } else { against };
            match declared {
                Some(d) if d <= real => AxialLimit::Proven(d),
                _ if groove => {
                    // The claimant's member of the connector and the other one.
                    let other = if member == e.a { e.b } else { e.a };
                    let clear = match (
                        bboxes.get(member).copied().flatten(),
                        bboxes.get(other).copied().flatten(),
                    ) {
                        (Some(m), Some(o)) => {
                            let gap = project(&o, claim.axis).1 - project(&m, claim.axis).0;
                            Some(gap.max(real) + CLEAR_MARGIN_MM).filter(|c| c.is_finite())
                        }
                        _ => None,
                    };
                    AxialLimit::Held {
                        proven: real,
                        clear,
                    }
                }
                _ => AxialLimit::Proven(real),
            }
        }
        (None, _) if matches!(conn.kind, crate::ir::ConnectorKind::Pivot { .. }) => {
            AxialLimit::Unknown
        }
        (None, Some(travel)) => AxialLimit::Declared {
            travel,
            why: if rail {
                "the finished geometry does not show the `rail`'s guide inside its carriage's bore \
                 nor its carriage's tenon held in a groove of its guide (rays along the axis on \
                 the interfaces' diameters; rays across it from points of the carriage)"
                    .to_string()
            } else {
                "the finished geometry does not show the `slide`'s guide inside its carriage's \
                 bore (rays along the axis find no guide material within the guide's diameter, \
                 or no carriage material all around just outside its own)"
                    .to_string()
            },
        },
        (None, None) => AxialLimit::Unknown,
    }
}

/// How far outside a hub's / carriage's bore radius (mm) [`rod_engagement`] samples its
/// material.
const BORE_RING_MM: f64 = 0.3;
/// Rays per ring of [`rod_engagement`].
const RING_RAYS: usize = 8;

/// Finished slide or rail engagement in both directions, for axial mounting: the guide in
/// the carriage's bore ([`rod_engagement`]), else — a `rail` only, whose carriage cannot
/// turn — its tenon captured in a groove ([`groove_engagement`]).
pub(crate) fn finished_guide_engagement(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    backend: &mut impl GeometryBackend,
    (handles, bounds): (&[Option<Handle>], &[Option<BBox>]),
    connector: usize,
) -> Option<(f64, f64)> {
    rod_engagement(
        design,
        graph,
        solved,
        backend,
        handles,
        bounds,
        connector,
        &[],
    )
    .or_else(|| groove_engagement(design, graph, solved, backend, handles, bounds, connector))
}

/// The ENGAGEMENT of mechanism connector `ci`'s hub / carriage (its second operand) on its
/// pin / guide (its first) in the FINISHED (solved) geometry — a pivot's pin in its hub, a
/// slide's round guide in its carriage's bore, a rail's guide inside its carriage's keyed
/// bore: how far (mm) the hub may move `(against, along)` the pin frame's `+Z`, relative to
/// the pin, before it is off the pin. Read with exact rays parallel to the axis over the whole
/// assembly:
///
/// - the PIN: every stretch of the pin member's material within the pin's radius of the axis
///   (a ray on the axis and two rings of rays inside the pin) — material there sits inside
///   the hub's bore, so it keeps the hub from leaving sideways;
/// - the BORE: every stretch where the hub member has material ALL AROUND the axis just
///   outside its bore (a ring of rays at the bore radius + [`BORE_RING_MM`], intersected);
/// - the hub is engaged while some stretch of its bore overlaps some stretch of the pin;
///   the engagement is the one connected range of relative positions around the solved pose
///   (a gap in the pin — a pin that ends below a roof, a guide a later cut shortened — is
///   where the hub escapes).
///
/// The radii are the interfaces' diameters (their signatures' `d`, else their locator
/// cylinders). `None` when it cannot be measured (no kernel rays, a diameter or a box
/// unknown, no pin or bore found on the axis — a groove around a rail's carriage has no
/// material on the axis —, or the hub not on the pin at the solved pose). Every ray misses
/// material between the samples, and each member is read solid by solid ([`material_hits`]: the
/// faces of solids that touch do not pair up, and void would count as pin), so the engagement
/// is under-read — a stop beyond it is not counted (the safe direction). (Only a ray that exactly
/// touches two edges of ONE solid would still take the void between them for material.)
#[allow(clippy::too_many_arguments)]
fn rod_engagement(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    backend: &mut impl GeometryBackend,
    handles: &[Option<Handle>],
    bboxes: &[Option<BBox>],
    ci: usize,
    untraced: &[crate::mechanism::UntracedTurn],
) -> Option<(f64, f64)> {
    let conn = design.connectors.get(ci)?;
    let e = graph.edges.iter().find(|e| e.connector == ci)?;
    let wa = crate::assembly::world_interface_frame(design, graph, solved, conn.a, e.a)?;
    let r_pin = crate::mechanism::interface_diameter(design, conn.a)? / 2.0;
    let r_bore = crate::mechanism::interface_diameter(design, conn.b)? / 2.0;
    let (pin, hub) = (
        handles.get(e.a).copied().flatten()?,
        handles.get(e.b).copied().flatten()?,
    );
    // Both boxes known: the rays start outside every solid.
    bboxes.get(e.a).copied().flatten()?;
    bboxes.get(e.b).copied().flatten()?;
    let (z, x, y, o) = (
        wa.z_axis(),
        wa.apply_dir([1.0, 0.0, 0.0]),
        wa.apply_dir([0.0, 1.0, 0.0]),
        wa.trans,
    );
    let oz = o[0] * z[0] + o[1] * z[1] + o[2] * z[2];
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for b in bboxes.iter().flatten() {
        let (a, c) = project(b, z);
        lo = lo.min(a);
        hi = hi.max(c);
    }
    // Axial positions are measured from the pin frame's origin.
    let u0 = lo - oz - 1.0;
    let len = hi - lo + 2.0;
    if !(u0.is_finite() && len.is_finite() && len > 0.0 && r_pin > 0.0 && r_bore > 0.0) {
        return None;
    }
    let ray_at = |rad: f64, k: usize| -> [f64; 6] {
        let (s, c) = (std::f64::consts::TAU * k as f64 / RING_RAYS as f64).sin_cos();
        let p: [f64; 3] =
            std::array::from_fn(|i| o[i] + x[i] * rad * c + y[i] * rad * s + z[i] * u0);
        [p[0], p[1], p[2], z[0], z[1], z[2]]
    };
    let rp = r_pin.min(r_bore);
    let mut pin_rays = vec![ray_at(0.0, 0)];
    for f in [0.45, 0.9] {
        pin_rays.extend((0..RING_RAYS).map(|k| ray_at(f * rp, k)));
    }
    let hub_rays: Vec<[f64; 6]> = (0..RING_RAYS)
        .map(|k| ray_at(r_bore + BORE_RING_MM, k))
        .collect();
    // Each ray's stretches in the material of a member (axial positions); `None` when its crossings
    // do not pair up (every ray starts outside: it grazed an edge) — that ray is not used.
    type Stretches = Vec<Option<Vec<(f64, f64)>>>;
    let mut spent = 0;
    let mut stretches = |h: Handle, rays: &[[f64; 6]]| -> Option<Stretches> {
        let paired = |t: Vec<f64>| {
            let ends = t.as_chunks::<2>();
            let spans = ends.0.iter().map(|p| (u0 + p[0], u0 + p[1])).collect();
            ends.1.is_empty().then_some(spans)
        };
        let hits = material_hits(backend, h, rays, &mut spent)?;
        Some(hits.into_iter().map(|t| paired(t?)).collect())
    };
    let mut pin_set: Vec<(f64, f64)> = Vec::new();
    pin_set.extend(stretches(pin, &pin_rays)?.into_iter().flatten().flatten());
    // A pinion can carry the pivot locator while its motor's shaft is a separate
    // reference, attached to it. Only a direct attachment to the pin side counts.
    // As for the wheel itself, only measured material within the pin diameter can
    // extend engagement, never the attachment locator.
    if matches!(conn.kind, crate::ir::ConnectorKind::Pivot { .. }) {
        for edge in &graph.edges {
            if edge.a != e.a
                || !matches!(
                    design.connectors.get(edge.connector)?.kind,
                    crate::ir::ConnectorKind::Attach
                )
                || untraced.iter().any(|u| u.member == edge.b)
            {
                continue;
            }
            bboxes.get(edge.b).copied().flatten()?;
            let shaft = handles.get(edge.b).copied().flatten()?;
            pin_set.extend(stretches(shaft, &pin_rays)?.into_iter().flatten().flatten());
        }
    }
    let pin_set = merge_spans(pin_set);
    let mut ring: Option<Vec<(f64, f64)>> = None;
    for s in stretches(hub, &hub_rays)?.into_iter().flatten() {
        let s = merge_spans(s);
        ring = Some(match ring {
            None => s,
            Some(r) => intersect_spans(&r, &s),
        });
    }
    let ring = ring?;
    // Relative positions `t` of the hub (along +Z) at which a bore stretch overlaps a pin one.
    let mut engaged = Vec::new();
    for &(a, b) in &pin_set {
        for &(p, q) in &ring {
            if b - p > a - q {
                engaged.push((a - q, b - p));
            }
        }
    }
    let &(t0, t1) = merge_spans(engaged)
        .iter()
        .find(|&&(t0, t1)| t0 < 0.0 && t1 > 0.0)?;
    Some((-t0, t1))
}

/// Radial rays per section of [`groove_engagement`] (from a candidate centre, and from the
/// rail's axis to find the candidates).
const GROOVE_RAYS: usize = 64;
/// How far past a boundary crossing (mm, along the ray) [`groove_engagement`] takes its
/// points: a wall point that far INTO the guide, a spoke ending that far short of the
/// carriage's boundary (the accepted geometry tolerance).
const GROOVE_MARGIN_MM: f64 = 1e-3;
/// How far inside the carriage (mm, at most) a candidate centre lies from the boundary
/// crossing it was found at.
const GROOVE_CENTRE_DEPTH_MM: f64 = 0.05;
/// Candidate centres [`groove_engagement`] tries per connector at most.
const GROOVE_CANDIDATES: usize = 48;
/// Candidate centres measured per batch of kernel queries (the first that proves a
/// capture ends the search).
const GROOVE_BATCH: usize = 8;
/// The section stations, as fractions of the axial overlap of the guide's and the
/// carriage's boxes, in the order they are tried.
const GROOVE_STATIONS: [f64; 7] = [0.5, 0.25, 0.75, 0.125, 0.375, 0.625, 0.875];

/// The ENGAGEMENT of rail connector `ci`'s carriage in a GROOVE of its guide in the FINISHED
/// (solved) geometry — the carriage's tenon captured in the guide's section (a T-slot, a
/// dovetail, a keyhole groove with a neck narrower than its round tenon): how far (mm) the
/// carriage may move `(against, along)` the rail frame's `+Z` before it can leave the
/// groove sideways. A `rail` only (any other connector: `None`): the capture is proven
/// against sideways TRANSLATION, and only a rail's carriage is kept from turning. Measured, never declared: the interfaces' diameters and the rail
/// frame's place across the axis are not used (a frame on the carriage's own axis, mm away
/// from its tenon, is fine).
///
/// - SECTION: in a plane normal to the axis, at a station inside the axial overlap of the
///   two members' boxes ([`GROOVE_STATIONS`]), a centre `P` in the carriage and outside the
///   guide (classified by the kernel): the rail's axis point, then points just inside the
///   carriage where [`GROOVE_RAYS`] radial rays from the axis leave the carriage toward the
///   guide (those with clearance first), at most [`GROOVE_CANDIDATES`] per connector. From
///   `P`, [`GROOVE_RAYS`] exact radial rays give the carriage's SPOKES (its material from
///   `P` out to the first crossing) and the guide's WALL points (just past its first
///   crossing), each [`GROOVE_MARGIN_MM`] inside the material; a ray whose crossings do not
///   pair up gives no wall and an empty spoke.
/// - CAPTURE: [`groove::capture`] — a closed chain of translations at which some carriage
///   point overlaps some wall point, winding around the pose: every sideways path of the
///   carriage collides. A neck is crossed only by two carriage points as far apart as the
///   neck's two wall points; a groove open wider than its tenon never closes.
/// - LENGTH: exact rays along the axis through every point of the certificate (its wall
///   points; the carriage spoke segments it uses, sampled at most [`groove::SAMPLE_MM`]
///   apart): the guide's stretch around the station where all its wall points are
///   material, and the carriage's points must be material around the station too. The
///   carriage is captured while its CERTIFIED section — the station's, the only one whose
///   spokes are known to be continuous material — still faces that stretch of walls: the
///   one range of relative positions around the solved pose (one certificate — its chain
///   holds at every position in that range, so no sideways path exists before the range
///   ends; the carriage's other sections, known only at the sampled points, are never
///   credited, and two certificates' ranges are never joined, a carriage could change
///   chains on the way). Every station and candidate within the budget is measured; each
///   direction takes the farthest bound any one certificate proves.
///
/// `None` when it cannot be measured (no kernel rays or classifier, a box unknown, no
/// certificate at any station within the candidate budget). Every point it relies on is
/// exact material: the carriage's spokes in the station's section, the guide's wall
/// points along the axis.
fn groove_engagement(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    backend: &mut impl GeometryBackend,
    handles: &[Option<Handle>],
    bboxes: &[Option<BBox>],
    ci: usize,
) -> Option<(f64, f64)> {
    let t0 = std::time::Instant::now();
    let mut tried = 0;
    let r = groove_search(
        design,
        graph,
        solved,
        backend,
        (handles, bboxes),
        ci,
        &mut tried,
    );
    if crate::ride_assembly::profiling() {
        eprintln!(
            "[assembly-profile]   retention groove of connector {ci}: {r:?} after {tried} centre(s), {:.3} s",
            t0.elapsed().as_secs_f64()
        );
    }
    r
}

/// [`groove_engagement`]'s search; `tried` counts the candidate centres measured. The
/// budget [`GROOVE_CANDIDATES`] is shared out among the stations by candidate rank (round
/// robin: every station's first candidates before any station's later ones), every
/// candidate within it is measured, and each direction takes the largest bound among the
/// certificates found: each certificate alone proves its range, and a move in one
/// direction only needs one chain holding along its own path (the two directions' bounds
/// may come from different certificates; one direction's range is never joined from two).
/// A kernel failure ends the search with what was proven before it.
fn groove_search(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    backend: &mut impl GeometryBackend,
    (handles, bboxes): (&[Option<Handle>], &[Option<BBox>]),
    ci: usize,
    tried: &mut usize,
) -> Option<(f64, f64)> {
    let conn = design.connectors.get(ci)?;
    // The certificate holds against in-plane TRANSLATION only: a keyed `rail` has no spin,
    // a `slide` (a pivot) turns freely — a flat tenon turned a quarter turn may leave
    // through the neck it spans unturned.
    if !matches!(conn.kind, crate::ir::ConnectorKind::Rail { .. }) {
        return None;
    }
    let e = graph.edges.iter().find(|e| e.connector == ci)?;
    let wa = crate::assembly::world_interface_frame(design, graph, solved, conn.a, e.a)?;
    let (guide, carriage) = (
        handles.get(e.a).copied().flatten()?,
        handles.get(e.b).copied().flatten()?,
    );
    let gb = bboxes.get(e.a).copied().flatten()?;
    let cb = bboxes.get(e.b).copied().flatten()?;
    let (z, x, y, o) = (
        wa.z_axis(),
        wa.apply_dir([1.0, 0.0, 0.0]),
        wa.apply_dir([0.0, 1.0, 0.0]),
        wa.trans,
    );
    let oz = o[0] * z[0] + o[1] * z[1] + o[2] * z[2];
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for b in bboxes.iter().flatten() {
        let (a, c) = project(b, z);
        lo = lo.min(a);
        hi = hi.max(c);
    }
    // Axial positions are measured from the frame's origin; the axial rays start at `u0`,
    // outside every solid.
    let u0 = lo - oz - 1.0;
    let len = hi - lo + 2.0;
    let ((g0, g1), (c0, c1)) = (project(&gb, z), project(&cb, z));
    let (s0, s1) = (g0.max(c0) - oz, g1.min(c1) - oz);
    if !(u0.is_finite() && len.is_finite() && len > 0.0 && s1 > s0) {
        return None;
    }
    // The world point at axial position `u`, `(a, b)` across the axis.
    let at = |u: f64, p: [f64; 2]| -> [f64; 3] {
        std::array::from_fn(|i| o[i] + z[i] * u + x[i] * p[0] + y[i] * p[1])
    };
    let dirs: Vec<[f64; 2]> = (0..GROOVE_RAYS)
        .map(|k| {
            let (s, c) = (std::f64::consts::TAU * k as f64 / GROOVE_RAYS as f64).sin_cos();
            [c, s]
        })
        .collect();
    let fan = |u: f64, p: [f64; 2]| -> Vec<[f64; 6]> {
        let q = at(u, p);
        dirs.iter()
            .map(|d| {
                let v: [f64; 3] = std::array::from_fn(|i| x[i] * d[0] + y[i] * d[1]);
                [q[0], q[1], q[2], v[0], v[1], v[2]]
            })
            .collect()
    };
    // Every station's candidates first, then the budget shared out among them.
    let mut stations: Vec<(f64, Vec<[f64; 2]>)> = Vec::with_capacity(GROOVE_STATIONS.len());
    for f in GROOVE_STATIONS {
        let u = s0 + f * (s1 - s0);
        // Candidate centres: the axis point, then just inside the carriage where a ray from
        // the axis leaves it with the guide next (with clearance first, then in contact).
        let seeds = fan(u, [0.0, 0.0]);
        let (Ok(carriage_hits), Ok(guide_hits)) = (
            backend.ray_hits(carriage, &seeds),
            backend.ray_hits(guide, &seeds),
        ) else {
            break;
        };
        if carriage_hits.len() != GROOVE_RAYS || guide_hits.len() != GROOVE_RAYS {
            break;
        }
        let (mut clear, mut touching) = (vec![[0.0, 0.0]], Vec::new());
        for k in 0..GROOVE_RAYS {
            let c = crossings(&carriage_hits[k]);
            let g = crossings(&guide_hits[k]);
            let starts_inside = c.len() % 2 == 1;
            let mut bounds = if starts_inside { vec![0.0] } else { Vec::new() };
            bounds.extend(c.iter().copied());
            for iv in bounds.as_chunks::<2>().0 {
                let (a, b) = (iv[0], iv[1]);
                let Some(&next) = g.iter().find(|&&t| t >= b - 1e-9) else {
                    continue;
                };
                let p = scale2(dirs[k], b - GROOVE_CENTRE_DEPTH_MM.min(0.5 * (b - a)));
                if next - b > 1e-6 {
                    clear.push(p);
                } else {
                    touching.push(p);
                }
            }
        }
        let mut cands: Vec<[f64; 2]> = Vec::new();
        for p in clear.into_iter().chain(touching) {
            if !cands
                .iter()
                .any(|c| (c[0] - p[0]).hypot(c[1] - p[1]) < GROOVE_CENTRE_DEPTH_MM)
            {
                cands.push(p);
            }
        }
        stations.push((u, cands));
    }
    // The budget by candidate rank, round robin over the stations (each station's best
    // candidates first, then the next rank): one station with many candidates never uses
    // up the others' share.
    let mut share = vec![0usize; stations.len()];
    let mut budget = GROOVE_CANDIDATES;
    for rank in 0.. {
        let mut any = false;
        for (n, (_, cands)) in stations.iter().enumerate() {
            if budget > 0 && cands.len() > rank {
                share[n] += 1;
                budget -= 1;
                any = true;
            }
        }
        if !any {
            break;
        }
    }
    let mut best: Option<(f64, f64)> = None;
    'stations: for ((u, cands), take) in stations.iter().zip(share) {
        let u = *u;
        for chunk in cands[..take].chunks(GROOVE_BATCH) {
            *tried += chunk.len();
            let Some(found) = groove_try(
                backend,
                (guide, carriage),
                chunk,
                u,
                u0,
                &at,
                &fan,
                &dirs,
                z,
            ) else {
                break 'stations;
            };
            for (against, along) in found {
                best = Some(match best {
                    None => (against, along),
                    Some((a, b)) => (a.max(against), b.max(along)),
                });
            }
        }
    }
    best
}

/// Measures [`groove_engagement`]'s candidate centres `cands` at axial position `u` (one
/// batch of kernel queries per body) and returns the engagement of every one that proves
/// a capture (in candidate order); `None` when the kernel cannot answer.
#[allow(clippy::too_many_arguments)]
fn groove_try(
    backend: &mut impl GeometryBackend,
    (guide, carriage): (Handle, Handle),
    cands: &[[f64; 2]],
    u: f64,
    u0: f64,
    at: &impl Fn(f64, [f64; 2]) -> [f64; 3],
    fan: &impl Fn(f64, [f64; 2]) -> Vec<[f64; 6]>,
    dirs: &[[f64; 2]],
    z: [f64; 3],
) -> Option<Vec<(f64, f64)>> {
    // The centres in the carriage and outside the guide.
    let pts: Vec<[f64; 3]> = cands.iter().map(|&p| at(u, p)).collect();
    let in_carriage = backend.classify_points(carriage, &pts, 1e-4).ok()?;
    let in_guide = backend.classify_points(guide, &pts, 1e-4).ok()?;
    let cands: Vec<[f64; 2]> = cands
        .iter()
        .zip(in_carriage.iter().zip(&in_guide))
        .filter(|(_, (c, g))| {
            **c == crate::geom::PointClass::Inside && **g == crate::geom::PointClass::Outside
        })
        .map(|(p, _)| *p)
        .collect();
    if cands.is_empty() {
        return Some(Vec::new());
    }
    let rays: Vec<[f64; 6]> = cands.iter().flat_map(|&p| fan(u, p)).collect();
    let guide_hits = backend.ray_hits(guide, &rays).ok()?;
    let carriage_hits = backend.ray_hits(carriage, &rays).ok()?;
    if guide_hits.len() != rays.len() || carriage_hits.len() != rays.len() {
        return None;
    }
    let mut found = Vec::new();
    for (n, &p) in cands.iter().enumerate() {
        let rows = n * GROOVE_RAYS..(n + 1) * GROOVE_RAYS;
        let mut walls = Vec::new();
        let mut spokes = Vec::with_capacity(GROOVE_RAYS);
        for (k, (gh, ch)) in guide_hits[rows.clone()]
            .iter()
            .zip(&carriage_hits[rows])
            .enumerate()
        {
            let g = crossings(gh);
            if g.len().is_multiple_of(2) && g.len() >= 2 && g[1] - g[0] > 2.0 * GROOVE_MARGIN_MM {
                walls.push(scale2(dirs[k], g[0] + GROOVE_MARGIN_MM));
            }
            let c = crossings(ch);
            let l = if c.len() % 2 == 1 {
                (c[0] - GROOVE_MARGIN_MM).max(0.0)
            } else {
                0.0
            };
            spokes.push((dirs[k], l));
        }
        let Some(cert) = groove::capture(&spokes, &walls) else {
            continue;
        };
        if let Some(r) = groove_length(backend, (guide, carriage), &cert, p, u, u0, at, z) {
            found.push(r);
        }
    }
    Some(found)
}

/// The engagement `(against, along)` of a plane capture certificate `cert` (centre `p` at
/// axial position `u`): exact rays along the axis through its guide points and its carriage
/// points, the stretch `(ga, gb)` around `u` where every guide point is material (and every
/// carriage point must be material around `u`: the section is not on a face of the
/// carriage), and the relative positions `t` at which the certified section `u + t` still
/// lies in `(ga, gb)`. Only section `u`'s spokes are continuous material (exact radial
/// rays); the carriage's other sections are known at the sampled points only — a relief
/// between two samples could break a spoke there — so they are never credited.
#[allow(clippy::too_many_arguments)]
fn groove_length(
    backend: &mut impl GeometryBackend,
    (guide, carriage): (Handle, Handle),
    cert: &groove::Capture,
    p: [f64; 2],
    u: f64,
    u0: f64,
    at: &impl Fn(f64, [f64; 2]) -> [f64; 3],
    z: [f64; 3],
) -> Option<(f64, f64)> {
    let axial = |pts: &[[f64; 2]]| -> Vec<[f64; 6]> {
        pts.iter()
            .map(|q| {
                let s = at(u0, [p[0] + q[0], p[1] + q[1]]);
                [s[0], s[1], s[2], z[0], z[1], z[2]]
            })
            .collect()
    };
    // The stretch around `u` where every ray of `hits` is inside (a ray whose crossings
    // do not pair up, or that cannot be read, has none).
    let around = |hits: Vec<Option<Vec<f64>>>| -> Option<(f64, f64)> {
        let mut common: Option<Vec<(f64, f64)>> = None;
        for h in hits {
            let t = h?;
            if t.len() % 2 == 1 {
                return None;
            }
            let s = merge_spans(t.chunks(2).map(|q| (u0 + q[0], u0 + q[1])).collect());
            common = Some(match common {
                None => s,
                Some(c) => intersect_spans(&c, &s),
            });
        }
        common?.into_iter().find(|&(a, b)| a < u && u < b)
    };
    let gr = axial(&cert.guide);
    let cr = axial(&cert.carriage);
    // (Solid by solid: where solids of one part overlap or meet, their faces along a ray do not
    // pair up.)
    let mut spent = 0;
    let (ga, gb) = around(material_hits(backend, guide, &gr, &mut spent)?)?;
    around(material_hits(backend, carriage, &cr, &mut spent)?)?;
    // The carriage moved by `t` along +Z keeps its certified section `u + t` facing wall
    // points that are material for u + t ∈ (ga, gb): the chain holds there and nowhere it
    // is not proven.
    Some((u - ga, gb - u))
}

/// A ray's crossings (`t ≥ 0`, finite), sorted, a crossing reported once per face merged.
fn crossings(hits: &[f64]) -> Vec<f64> {
    let mut t: Vec<f64> = hits
        .iter()
        .copied()
        .filter(|t| t.is_finite() && *t >= 0.0)
        .collect();
    t.sort_by(f64::total_cmp);
    t.dedup_by(|b, a| (*b - *a).abs() <= 1e-7);
    t
}

/// Where each of `rays` enters and leaves the MATERIAL of `h` (as [`crossings`]; an odd number:
/// it starts inside); a ray that cannot be read is `None`, all of it when the kernel cannot
/// answer. `spent` counts the kernel's rays.
///
/// A body of several solids (a moved `union`, a STEP file's) is asked solid by solid and their
/// stretches joined: solids that overlap or share a face make the faces along a ray no guide to
/// what is inside. What a fan of rays from one point reads of ONE of them is not taken from each
/// ray alone ([`read_fan`]).
fn material_hits(
    backend: &mut impl GeometryBackend,
    h: Handle,
    rays: &[[f64; 6]],
    spent: &mut usize,
) -> Option<Vec<Option<Vec<f64>>>> {
    let mark = backend.arena_mark();
    let solids = backend.solids_of(h).unwrap_or_else(|_| vec![h]);
    *spent += rays.len() * solids.len().max(1);
    let bodies = if solids.len() < 2 { vec![h] } else { solids };
    let each: Option<Vec<Vec<Vec<f64>>>> = bodies
        .iter()
        .map(|&s| {
            let hits = backend.ray_hits(s, rays).ok()?;
            (hits.len() == rays.len()).then(|| hits.iter().map(|h| crossings(h)).collect())
        })
        .collect();
    let out = each.and_then(|mut each| {
        if let [_] = each[..] {
            return Some(each.remove(0).into_iter().map(Some).collect());
        }
        // What the fans leave open is asked at each solid: is the middle of the stretch in it?
        let fans: Vec<std::ops::Range<usize>> = rays
            .chunk_by(|a, b| a[..3] == b[..3])
            .scan(0, |from, fan| {
                let of = *from..*from + fan.len();
                *from = of.end;
                Some(of)
            })
            .collect();
        let part = |of: &std::ops::Range<usize>| -> Vec<&[Vec<f64>]> {
            each.iter().map(|hits| &hits[of.clone()]).collect()
        };
        let mut real = std::collections::BTreeSet::new();
        for (s, &body) in bodies.iter().enumerate() {
            let mut asked = Vec::new();
            for of in &fans {
                let open = alone(part(of)[s]);
                asked.extend(open.into_iter().map(|(k, half)| (of.start + k, half)));
            }
            if asked.is_empty() {
                continue;
            }
            let across: Vec<[f64; 6]> = asked.iter().map(|&(n, t)| across(&rays[n], t)).collect();
            *spent += across.len();
            let hits = backend.ray_hits(body, &across).ok()?;
            for ((n, half), h) in asked.into_iter().zip(hits) {
                if crossings(&h).len() % 2 == 1 {
                    real.insert((s, n, half.to_bits()));
                }
            }
        }
        let read = |of: &std::ops::Range<usize>| {
            read_fan(&part(of), &|s, k, half| {
                real.contains(&(s, of.start + k, half.to_bits()))
            })
        };
        Some(fans.iter().flat_map(read).collect())
    });
    let _ = backend.arena_truncate(mark);
    out
}

/// A ray from the point `t` along `ray`, square to it.
fn across(ray: &[f64; 6], t: f64) -> [f64; 6] {
    let d = [ray[3], ray[4], ray[5]];
    let least = (0..3).fold(0, |m, i| if d[i].abs() < d[m].abs() { i } else { m });
    let (i, j) = ((least + 1) % 3, (least + 2) % 3);
    let mut side = [0.0; 3];
    (side[i], side[j]) = (-d[j], d[i]);
    let at = |i: usize| ray[i] + t * d[i];
    [at(0), at(1), at(2), side[0], side[1], side[2]]
}

/// The fewest rays from one point, all round it in order, that are read as a fan.
const FAN_RAYS: usize = 8;

/// The crossings of each ray of a fan with several solids together, from the fan's crossings with
/// each of them; `None` for a ray that cannot be read.
///
/// A ray that only touches a corner of a solid crosses it once: taken alone it starts inside, and
/// all the void up to the corner is material. One that touches two corners has crossed the void
/// between them. So a ray is held against the others:
/// - whether it starts inside a solid, 7 of 8 of the fan say; where they do not agree (the point
///   lies on the solid's face: one side of the fan is in it) its two neighbours do. A ray that says
///   otherwise is not read.
/// - a stretch further out counts only where a neighbour is in the solid too, halfway along it, or
///   where `real(solid, ray, halfway)` says so (asked for those [`alone`] names).
fn read_fan(
    each: &[&[Vec<f64>]],
    real: &dyn Fn(usize, usize, f64) -> bool,
) -> Vec<Option<Vec<f64>>> {
    let n = each.first().map_or(0, |hits| hits.len());
    let odd = |hits: &[Vec<f64>], k: usize| hits[k].len() % 2 == 1;
    let starts: Vec<Option<bool>> = each.iter().map(|hits| starts_inside(hits)).collect();
    let read = |k: usize| {
        let mut all = Vec::new();
        for (s, (hits, start)) in each.iter().zip(&starts).enumerate() {
            let inside = odd(hits, k);
            let mut spans = spans_of(&hits[k]);
            if n >= FAN_RAYS {
                let agreed = match start {
                    Some(start) => *start == inside,
                    None => beside(k, n).iter().all(|&b| odd(hits, b) == inside),
                };
                if !agreed {
                    return None;
                }
                spans.retain(|&span| shared(hits, k, span) || real(s, k, halfway(span)));
            }
            all.extend(spans);
        }
        Some(joined(all))
    };
    (0..n).map(read).collect()
}

/// The rays either side of ray `k` of `n` all round a point.
fn beside(k: usize, n: usize) -> [usize; 2] {
    [(k + n - 1) % n, (k + 1) % n]
}

fn halfway((a, b): (f64, f64)) -> f64 {
    0.5 * (a + b)
}

/// Whether ray `k`'s stretch `span` in a solid starts with the ray, or a ray beside it is in the
/// solid too halfway along it.
fn shared(hits: &[Vec<f64>], k: usize, span: (f64, f64)) -> bool {
    let half = halfway(span);
    let holds = |s: &(f64, f64)| s.0 < half && half < s.1;
    let next = beside(k, hits.len());
    span.0 == 0.0 || next.iter().any(|&b| spans_of(&hits[b]).iter().any(holds))
}

/// The stretches of a fan in one solid that no ray beside theirs shares: the ray, halfway along it.
/// (A corner touched twice, or a rod thinner than the rays are apart.)
fn alone(hits: &[Vec<f64>]) -> Vec<(usize, f64)> {
    if hits.len() < FAN_RAYS {
        return Vec::new();
    }
    let of = |k: usize| spans_of(&hits[k]).into_iter().map(move |s| (k, s));
    (0..hits.len())
        .flat_map(of)
        .filter(|&(k, s)| !shared(hits, k, s))
        .map(|(k, s)| (k, halfway(s)))
        .collect()
}

/// Whether the point a fan of rays starts from lies inside a solid, from the crossings of each with
/// it: at least 7/8 of them must agree.
fn starts_inside(fan: &[Vec<f64>]) -> Option<bool> {
    let odd = fan.iter().filter(|h| h.len() % 2 == 1).count();
    if 8 * odd >= 7 * fan.len() {
        Some(true)
    } else if 8 * odd <= fan.len() {
        Some(false)
    } else {
        None
    }
}

/// A ray's stretches in a solid, from its crossings with it (an odd number: it starts inside).
fn spans_of(crossings: &[f64]) -> Vec<(f64, f64)> {
    let start = (crossings.len() % 2 == 1).then_some(0.0);
    let ends: Vec<f64> = start.into_iter().chain(crossings.iter().copied()).collect();
    ends.as_chunks::<2>()
        .0
        .iter()
        .map(|s| (s[0], s[1]))
        .collect()
}

/// The crossings of a ray with the material of all its stretches (one from 0: it starts inside).
fn joined(spans: Vec<(f64, f64)>) -> Vec<f64> {
    let spans = merge_spans(spans);
    let inside = spans.first().is_some_and(|s| s.0 == 0.0);
    let ends = spans.into_iter().flat_map(|(a, b)| [a, b]);
    ends.skip(usize::from(inside)).collect()
}

fn scale2(d: [f64; 2], s: f64) -> [f64; 2] {
    [d[0] * s, d[1] * s]
}

/// Intervals sorted and merged where they overlap or touch (within 1e-6 mm).
fn merge_spans(mut v: Vec<(f64, f64)>) -> Vec<(f64, f64)> {
    v.retain(|(a, b)| a.is_finite() && b.is_finite() && b > a);
    v.sort_by(|p, q| p.0.total_cmp(&q.0).then(p.1.total_cmp(&q.1)));
    let mut out: Vec<(f64, f64)> = Vec::with_capacity(v.len());
    for (a, b) in v {
        match out.last_mut() {
            Some(last) if a <= last.1 + 1e-6 => last.1 = last.1.max(b),
            _ => out.push((a, b)),
        }
    }
    out
}

/// The intersection of two merged interval lists.
fn intersect_spans(a: &[(f64, f64)], b: &[(f64, f64)]) -> Vec<(f64, f64)> {
    let mut out = Vec::new();
    for &(a0, a1) in a {
        for &(b0, b1) in b {
            let (lo, hi) = (a0.max(b0), a1.min(b1));
            if hi > lo {
                out.push((lo, hi));
            }
        }
    }
    merge_spans(out)
}

/// What the axial probes of one [`prove_retention`] share. Every member of a rigid cluster
/// slides as the SAME body — one compound of its members, built (and so collision-meshed)
/// once, however many of its pins / carriages prove claims (a frame of 33 parts carrying
/// 32 pins, each with two slide-off claims, is one compound, not 64) — and a (moving body,
/// candidate) pair's overlap at rest is measured once. Pure reuse: the same shapes and
/// the same measurements as building each probe's own (booleans leave their operands
/// untouched).
#[derive(Default)]
struct AxialShared {
    /// A cluster's members' handles → its compound (`Err`: it could not be built).
    compounds: std::collections::BTreeMap<Vec<Handle>, Result<Handle, ()>>,
    /// (moving body, candidate) → their common volume at rest (`Err`: not measured).
    rest: std::collections::BTreeMap<(Handle, Handle), Result<f64, ()>>,
    /// Mechanism connector → its finished engagement ([`rod_engagement`], else a rail's
    /// [`groove_engagement`]: `true`, a lower bound), measured once for both of its claims.
    engagement: std::collections::BTreeMap<usize, Option<Engagement>>,
    /// Every [`axial_sweep`] so far, by its moving and partner members, direction and limit
    /// (bit patterns): a carriage on several parallel guides (a yoke on three legs) makes
    /// one claim per guide, and each sweeps the same cluster the same way.
    sweeps: std::collections::BTreeMap<AxialSweepKey, (Vec<usize>, bool)>,
}

/// A finished engagement `(against, along)` and whether it is a groove capture's lower bound.
type Engagement = ((f64, f64), bool);

type AxialSweepKey = (Vec<usize>, Vec<usize>, [u64; 3], Option<u64>);

/// An AXIAL claim: the claimant's whole rigid cluster (`own`) slides along the claim axis
/// and the first member of the partner's cluster (`theirs`) it runs into WITHIN the proven
/// engagement ([`AxialLimit::Proven`]: before it leaves its pin / guide) stops it; nothing
/// within it is a FAIL. Within an engagement only DECLARED by the locators
/// ([`AxialLimit::Declared`]: the finished guide cannot be measured) a stop proves nothing
/// (INDETERMINATE, with the reason) and nothing in the way is a FAIL as before. Within a
/// groove capture's LOWER bound ([`AxialLimit::Held`]) a stop holds it, and with nothing in
/// the way the sweep goes on until the part is clear of its guide: a stop there is
/// INDETERMINATE (the part may still be held when it meets it), nothing at all a FAIL. An
/// unknown limit sweeps nothing: the claim is then not proven (tainted), never passed.
///
/// The moving body leaves out every OTHER screwed part of the cluster the view could not turn
/// (`W0771`, `untraced`): it stands at its modeled angle, so its material proves no stop at
/// every angle (a stop of the rest of the cluster is one of the real body at any angle). When
/// only the cluster WITH those parts runs into something, the claim is not proven
/// (INDETERMINATE, naming them). The claimant itself always moves (its own verdict is never
/// passed when it is untraced — `prove_retention`'s `qualifies`).
#[allow(clippy::too_many_arguments)]
fn probe_axial(
    backend: &mut impl GeometryBackend,
    shared: &mut AxialShared,
    handles: &[Option<Handle>],
    bboxes: &[Option<BBox>],
    (member, claim): (usize, &RetentionClaim),
    (own, theirs): (&[usize], &[usize]),
    limit: AxialLimit,
    untraced: &[crate::mechanism::UntracedTurn],
) -> Probe {
    let mut probe = Probe {
        member,
        claim: *claim,
        symmetric: false,
        hits: Vec::new(),
        tainted: false,
        unproven: None,
        held: None,
    };
    // A groove's lower bound: how far the part is clear of its guide (`Some(None)`: unknown).
    let held = match limit {
        AxialLimit::Held { clear, .. } => Some(clear),
        _ => None,
    };
    let (limit, declared_only) = match &limit {
        AxialLimit::Proven(l) | AxialLimit::Held { proven: l, .. } => (Some(*l), None),
        AxialLimit::Declared { travel, why } => (Some(*travel), Some(why.as_str())),
        AxialLimit::Unknown => (None, None),
    };
    let untraced_rider = |m: usize| m != member && untraced.iter().any(|u| u.member == m);
    let traced: Vec<usize> = own
        .iter()
        .copied()
        .filter(|&m| !untraced_rider(m))
        .collect();
    let (hits, tainted) = axial_sweep(
        backend, shared, handles, bboxes, &traced, theirs, claim.axis, limit,
    );
    probe.hits = hits;
    probe.tainted = tainted;
    if let (Some(&b), Some(why)) = (probe.hits.first(), declared_only) {
        probe.hits.clear();
        probe.tainted = true;
        probe.unproven = Some(format!(
            "it runs into part #{b} within the engaged length its locators declare, but {why}, so \
             that stop is not proven to be met before it leaves its guide; not reported retained"
        ));
        return probe;
    }
    // A groove's lower bound: the part slides off only if nothing is in the way until it is
    // clear of its guide (the whole cluster, riders too); a stop beyond the bound is not
    // proven to be met while it is held.
    if let (true, Some(clear)) = (probe.hits.is_empty(), held) {
        let (beyond, tainted) = axial_sweep(
            backend, shared, handles, bboxes, own, theirs, claim.axis, clear,
        );
        if let Some(&b) = beyond.first() {
            probe.tainted = true;
            probe.unproven = Some(format!(
                "it runs into part #{b} beyond the length its tenon is proven held in a groove of \
                 its guide (the capture is certified in measured sections only), so that stop is \
                 not proven to be met before it leaves its guide; not reported retained"
            ));
            return probe;
        }
        probe.tainted |= tainted;
    }
    if probe.hits.is_empty() && traced.len() < own.len() && limit.is_some() {
        let riders: Vec<usize> = own.iter().copied().filter(|&m| untraced_rider(m)).collect();
        let (with_riders, tainted) = axial_sweep(
            backend, shared, handles, bboxes, own, theirs, claim.axis, limit,
        );
        match (
            with_riders.first(),
            crate::mechanism::untraced_note(untraced, &riders),
        ) {
            (Some(&b), Some(note)) => {
                probe.tainted = true;
                probe.unproven = Some(format!(
                    "only a part moving with it runs into part #{b}: {note}, so it proves no stop \
                     at every angle; not reported retained"
                ));
            }
            _ => probe.tainted |= tainted,
        }
    }
    probe
}

/// The sweep of [`probe_axial`]: the compound of the `moving` members slides along the unit
/// `d` up to `limit` mm (an unknown limit sweeps nothing: tainted); returns the first member of
/// `theirs` it runs into (a part of it already overlapping the body at rest is no stop) and
/// whether a sample or a body could not be measured.
#[allow(clippy::too_many_arguments)]
fn axial_sweep(
    backend: &mut impl GeometryBackend,
    shared: &mut AxialShared,
    handles: &[Option<Handle>],
    bboxes: &[Option<BBox>],
    moving: &[usize],
    theirs: &[usize],
    d: [f64; 3],
    limit: Option<f64>,
) -> (Vec<usize>, bool) {
    let key: AxialSweepKey = (
        moving.to_vec(),
        theirs.to_vec(),
        d.map(f64::to_bits),
        limit.map(f64::to_bits),
    );
    if let Some(done) = shared.sweeps.get(&key) {
        return done.clone();
    }
    let done = axial_sweep_once(backend, shared, handles, bboxes, moving, theirs, d, limit);
    shared.sweeps.insert(key, done.clone());
    done
}

/// [`axial_sweep`], measured.
#[allow(clippy::too_many_arguments)]
fn axial_sweep_once(
    backend: &mut impl GeometryBackend,
    shared: &mut AxialShared,
    handles: &[Option<Handle>],
    bboxes: &[Option<BBox>],
    moving: &[usize],
    theirs: &[usize],
    d: [f64; 3],
    limit: Option<f64>,
) -> (Vec<usize>, bool) {
    let mut tainted = false;
    let mut parts = Vec::new();
    let mut pieces = Vec::new();
    let mut bb: Option<BBox> = None;
    for &m in moving {
        match (
            handles.get(m).copied().flatten(),
            bboxes.get(m).copied().flatten(),
        ) {
            (Some(h), Some(b)) => {
                parts.push(h);
                pieces.push((h, b));
                bb = Some(match bb {
                    Some(x) => BBox {
                        min: std::array::from_fn(|k| x.min[k].min(b.min[k])),
                        max: std::array::from_fn(|k| x.max[k].max(b.max[k])),
                    },
                    None => b,
                });
            }
            _ => tainted = true,
        }
    }
    let (Some(bb), false) = (bb, parts.is_empty()) else {
        return (Vec::new(), true);
    };
    let h = if parts.len() == 1 {
        parts[0]
    } else {
        let built = *shared
            .compounds
            .entry(parts.clone())
            .or_insert_with(|| backend.compound(&parts).map_err(|_| ()));
        match built {
            Ok(h) => h,
            Err(()) => return (Vec::new(), true),
        }
    };
    let (lo, hi) = project(&bb, d);
    let mut far = hi;
    for &m in theirs {
        if let Some(b) = bboxes.get(m).copied().flatten() {
            far = far.max(project(&b, d).1);
        }
    }
    let Some(limit) = limit else {
        return (Vec::new(), true);
    };
    let travel = (far - lo + CLEAR_MARGIN_MM).min(limit);
    // Fine steps: a stop within the engaged length is the whole question.
    let step = (travel / 8.0).clamp(0.02, 0.5);
    if !(travel.is_finite() && step.is_finite() && step > 0.0) {
        return (Vec::new(), true);
    }
    let pieces = if parts.len() > 1 { pieces } else { Vec::new() };
    let sweep = Sweep {
        h,
        pieces: &pieces,
        d,
        start: LIFT_EPSILON_MM,
        travel,
        step,
    };
    let mut candidates: Vec<(usize, Handle, BBox)> = Vec::new();
    let mut windows: Vec<ClearWindow> = Vec::new();
    for &c in theirs {
        let (Some(ch), Some(cb)) = (
            handles.get(c).copied().flatten(),
            bboxes.get(c).copied().flatten(),
        ) else {
            tainted = true;
            continue;
        };
        let mut window = ClearWindow::default();
        // A part of the partner that already overlaps the cluster at rest is not a stop.
        if boxes_overlap(&bb, &cb) {
            let at_rest = match shared.rest.get(&(h, ch)) {
                Some(&v) => v,
                None => {
                    let v = rest_overlap(backend, &sweep, (ch, &cb), &mut window);
                    shared.rest.insert((h, ch), v);
                    v
                }
            };
            match at_rest {
                Ok(v) if v.is_finite() && v <= MOTION_CLEARANCE_ALLOWANCE => {}
                Ok(v) if v.is_finite() => continue,
                _ => {
                    tainted = true;
                    continue;
                }
            }
        }
        candidates.push((c, ch, cb));
        windows.push(window);
    }
    let (hits, swept_tainted) = mesh_lift_sweep(backend, &sweep, &bb, &candidates, windows, true);
    (hits, tainted || swept_tainted)
}

/// Sweep the member out along a lift claim and collect every member it hits.
fn probe_lift(
    backend: &mut impl GeometryBackend,
    handles: &[Option<Handle>],
    bboxes: &[Option<BBox>],
    member: usize,
    claim: &RetentionClaim,
) -> Probe {
    let mut probe = Probe {
        member,
        claim: *claim,
        symmetric: false,
        hits: Vec::new(),
        tainted: false,
        unproven: None,
        held: None,
    };
    let (Some(h), Some(bb)) = (
        handles.get(member).copied().flatten(),
        bboxes.get(member).copied().flatten(),
    ) else {
        probe.tainted = true;
        return probe;
    };
    let d = claim.axis;
    let (lo, hi) = project(&bb, d);
    // How far to travel: until the part's trailing face clears the far side of every
    // member's projection.
    let mut far = hi;
    for b in bboxes.iter() {
        match b {
            Some(b) => far = far.max(project(b, d).1),
            None => probe.tainted = true,
        }
    }
    let travel = far - lo + CLEAR_MARGIN_MM;
    let extent = (hi - lo).max(0.0);
    let mut step = (extent / 2.0).clamp(MIN_STEP_MM, MAX_STEP_MM);
    if travel / step > MAX_SAMPLES as f64 {
        step = travel / MAX_SAMPLES as f64;
    }
    if !(travel.is_finite() && step.is_finite() && step > 0.0) {
        probe.tainted = true;
        return probe;
    }
    let sweep = Sweep {
        h,
        pieces: &[],
        d,
        start: LIFT_EPSILON_MM,
        travel,
        step,
    };
    // Candidates: every other member except the nest partner, minus any that already
    // overlaps the seated part (an interference would read as a block everywhere).
    let mut cands: Vec<(usize, Handle, BBox)> = Vec::new();
    let mut windows: Vec<ClearWindow> = Vec::new();
    for (c, (ch, cb)) in handles.iter().zip(bboxes.iter()).enumerate() {
        // A nest's own pocket never retains (it is open toward the lift); a pin's part
        // may stop its hub (a shoulder screw's head does).
        if c == member || (c == claim.partner && claim.kind != ClaimKind::Axial) {
            continue;
        }
        let (Some(ch), Some(cb)) = (*ch, *cb) else {
            probe.tainted = true;
            continue;
        };
        let mut window = ClearWindow::default();
        if boxes_overlap(&bb, &cb) {
            match rest_overlap(backend, &sweep, (ch, &cb), &mut window) {
                Ok(v) if v.is_finite() && v <= MOTION_CLEARANCE_ALLOWANCE => {}
                Ok(v) if v.is_finite() => continue, // pre-existing overlap: never a blocker
                _ => {
                    probe.tainted = true;
                    continue;
                }
            }
        }
        cands.push((c, ch, cb));
        windows.push(window);
    }
    let (hits, tainted) = mesh_lift_sweep(backend, &sweep, &bb, &cands, windows, false);
    probe.hits = hits;
    probe.tainted |= tainted;
    probe.hits.sort_unstable();
    probe
}

/// THE LIFT ENGINE shared by the nest retention proof and the retained-joint kernel
/// cross-check ([`crate::joint`], A6): translate `h` (bounding box `bb`) along the unit
/// `axis` from `start` to `travel` mm in `step` mm increments and record every candidate
/// `(index, handle, box)` it confidently overlaps ([`decide_block`]; a box prefilter
/// skips the boolean). A hit candidate is not re-tested. `first_hit` stops at the first
/// block. Returns `(hits in hit order, tainted)` — tainted when some sample could not be
/// measured (never read as clear). Deterministic.
#[allow(clippy::too_many_arguments)]
pub(crate) fn lift_sweep(
    backend: &mut impl GeometryBackend,
    h: Handle,
    bb: &BBox,
    axis: [f64; 3],
    candidates: &[(usize, Handle, BBox)],
    start: f64,
    travel: f64,
    step: f64,
    first_hit: bool,
) -> (Vec<usize>, bool) {
    let d = axis;
    let mut hits = Vec::new();
    let mut tainted = false;
    let mut remaining: Vec<(usize, Handle, BBox)> = candidates.to_vec();
    if !(step.is_finite() && step > 0.0 && travel.is_finite()) {
        return (hits, true);
    }
    let mut offset = start;
    while offset <= travel + 1e-9 && !remaining.is_empty() {
        let shift = [d[0] * offset, d[1] * offset, d[2] * offset];
        let moved_bb = BBox {
            min: [
                bb.min[0] + shift[0],
                bb.min[1] + shift[1],
                bb.min[2] + shift[2],
            ],
            max: [
                bb.max[0] + shift[0],
                bb.max[1] + shift[1],
                bb.max[2] + shift[2],
            ],
        };
        let touching: Vec<(usize, Handle)> = remaining
            .iter()
            .filter(|(_, _, cb)| boxes_overlap(&moved_bb, cb))
            .map(|(c, ch, _)| (*c, *ch))
            .collect();
        if !touching.is_empty() {
            match backend.translate(h, shift[0], shift[1], shift[2]) {
                Ok(moved) => {
                    for (c, ch) in touching {
                        match backend.common_volume(moved, ch).map(decide_block) {
                            Ok(Status::Fail) => {
                                hits.push(c);
                                remaining.retain(|x| x.0 != c);
                                if first_hit {
                                    return (hits, tainted);
                                }
                            }
                            Ok(Status::Pass) => {}
                            _ => tainted = true,
                        }
                    }
                }
                Err(_) => tainted = true,
            }
        }
        offset += step;
    }
    (hits, tainted)
}

/// Profiling counters (`DATUM_ASSEMBLY_PROFILE=1`): the kernel booleans of the mesh
/// sweeps and their time, the separations of their clear windows ([`ClearWindow`]), their
/// time and the samples the windows decided, and the kernel booleans of the at-rest overlap
/// test ([`rest_overlap`]) and their time. Counters only — never read by a decision.
static SWEEP_KERNEL: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
static SWEEP_KERNEL_MICROS: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
static SWEEP_WINDOWS: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
static SWEEP_WINDOW_MICROS: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
static SWEEP_WINDOW_SAMPLES: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
static REST_KERNEL: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
static REST_KERNEL_MICROS: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

/// How far (mm) inside its measured separation a [`ClearWindow`] ends: far above the
/// kernel's distance accuracy, so every offset it clears is a positive distance from the
/// candidate.
const CLEAR_WINDOW_MARGIN_MM: f64 = 1.0e-3;

/// The stretch of a sweep PROVEN clear of one candidate the meshes cannot judge (it has no
/// collision mesh), so that its samples need no kernel boolean each.
///
/// The moving members that can reach the candidate anywhere in the sweep or at rest (`body`:
/// every one whose box, swept from rest to one step past the last sample, meets the
/// candidate's) are measured at the offset `s0` that needs it: their SEPARATION `g` from the
/// candidate (0 for touching, overlapping or nested bodies, so a positive one proves them
/// apart). A translation by `t` moves every point by `|t|`, so at any offset `s` with
/// `|s − s0| ≤ g − m` ([`CLEAR_WINDOW_MARGIN_MM`]) they are still at least `m` apart — and the
/// members a sample would measure (those whose moved box meets the candidate's) are among
/// them. They share no volume with it: the sample is clear, which is what its common volume
/// (0, below the press-fit allowance) decides. A separation of 0 or one that cannot be measured
/// proves nothing; the samples are measured by the kernel as before (the next separation is
/// tried 2, then 4, 8, … samples later, so bodies in contact pay a few probes, not one per
/// sample).
#[derive(Clone, Default)]
struct ClearWindow {
    /// The offsets proven clear, `[lo, hi]`.
    clear: Option<[f64; 2]>,
    /// The members that can reach the candidate, as one shape at offset 0 (`Err`: none, or it
    /// could not be built).
    body: Option<Result<Handle, ()>>,
    /// The first sample at which a new separation may be tried, and the samples to wait
    /// after the next one that proves nothing.
    next: usize,
    backoff: usize,
}

/// One translation sweep of a moving body: the body `h` (with its `pieces` and their boxes
/// when it is a compound of several members), the unit direction `d`, and its samples from
/// `start` to `travel` mm every `step` mm.
#[derive(Clone, Copy)]
struct Sweep<'a> {
    h: Handle,
    pieces: &'a [(Handle, BBox)],
    d: [f64; 3],
    start: f64,
    travel: f64,
    step: f64,
}

impl ClearWindow {
    /// Whether the sample `sample` at `offset` is proven clear of the candidate `(ch, cb)` —
    /// by the window so far, or by a new separation measured there.
    fn clears(
        &mut self,
        backend: &mut impl GeometryBackend,
        sweep: &Sweep,
        cand: (Handle, &BBox),
        sample: usize,
        offset: f64,
    ) -> bool {
        if let Some([lo, hi]) = self.clear {
            if lo <= offset && offset <= hi {
                SWEEP_WINDOW_SAMPLES.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                return true;
            }
        }
        if sample < self.next {
            return false;
        }
        if self.measure(backend, sweep, cand, offset) {
            SWEEP_WINDOW_SAMPLES.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            return true;
        }
        self.proved_nothing(sample);
        false
    }

    /// A separation at sample `sample` proved nothing: wait twice as long as last time.
    fn proved_nothing(&mut self, sample: usize) {
        self.backoff = (2 * self.backoff).max(2);
        self.next = sample + self.backoff;
    }

    /// Measure the separation of the reaching members at `offset` from the candidate: on a
    /// positive one the window becomes the offsets it proves clear (`offset` among them).
    fn measure(
        &mut self,
        backend: &mut impl GeometryBackend,
        sweep: &Sweep,
        (ch, cb): (Handle, &BBox),
        offset: f64,
    ) -> bool {
        let d = sweep.d;
        let body = *self.body.get_or_insert_with(|| {
            if sweep.pieces.is_empty() {
                return Ok(sweep.h);
            }
            // Every member whose box meets the candidate's at rest or at some sample: its box
            // swept from rest to one step past the last sample.
            let a = sweep.start.min(sweep.travel).min(0.0);
            let b = sweep.start.max(sweep.travel).max(0.0) + sweep.step;
            let reach: Vec<Handle> = sweep
                .pieces
                .iter()
                .filter(|(_, pb)| {
                    let swept = BBox {
                        min: std::array::from_fn(|i| {
                            (pb.min[i] + a * d[i]).min(pb.min[i] + b * d[i])
                        }),
                        max: std::array::from_fn(|i| {
                            (pb.max[i] + a * d[i]).max(pb.max[i] + b * d[i])
                        }),
                    };
                    boxes_overlap(&swept, cb)
                })
                .map(|(p, _)| *p)
                .collect();
            match reach.len() {
                0 => Err(()),
                n if n == sweep.pieces.len() => Ok(sweep.h),
                _ => backend.compound(&reach).map_err(|_| ()),
            }
        });
        let t = std::time::Instant::now();
        let shift = [d[0] * offset, d[1] * offset, d[2] * offset];
        let gap = body
            .ok()
            .and_then(|b| backend.locate(b, [0.0; 3], 0.0, shift).ok())
            .and_then(|moved| backend.separation(moved, ch).ok());
        SWEEP_WINDOWS.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        SWEEP_WINDOW_MICROS.fetch_add(
            t.elapsed().as_micros() as u64,
            std::sync::atomic::Ordering::Relaxed,
        );
        match gap {
            Some(g) if g.is_finite() && g > CLEAR_WINDOW_MARGIN_MM => {
                let r = g - CLEAR_WINDOW_MARGIN_MM;
                self.clear = Some([offset - r, offset + r]);
                true
            }
            _ => false,
        }
    }
}

/// The members of `pieces` whose box, moved by `shift`, meets the candidate's box `cb`.
fn pieces_near(pieces: &[(Handle, BBox)], shift: [f64; 3], cb: &BBox) -> Vec<Handle> {
    pieces
        .iter()
        .filter(|(_, b)| {
            let moved = BBox {
                min: std::array::from_fn(|i| b.min[i] + shift[i]),
                max: std::array::from_fn(|i| b.max[i] + shift[i]),
            };
            boxes_overlap(&moved, cb)
        })
        .map(|(p, _)| *p)
        .collect()
}

/// The common volume of the moving body AT REST and the candidate `(ch, cb)` — the test that
/// leaves out a candidate already overlapping it (an interference would read as a block all
/// along the sweep). When the sweep judges on the collision meshes (the body has one), a pair
/// proven apart shares nothing: meshes apart beyond both deviations, or — for a candidate
/// without a mesh — a positive separation, which also opens the candidate's first clear window
/// (`window`, reused by the sweep). Both are the 0 a boolean of two disjoint solids measures;
/// any other pair is the kernel's boolean, as before.
fn rest_overlap(
    backend: &mut impl GeometryBackend,
    sweep: &Sweep,
    (ch, cb): (Handle, &BBox),
    window: &mut ClearWindow,
) -> Result<f64, ()> {
    if !sweep.pieces.is_empty() && pieces_near(sweep.pieces, [0.0; 3], cb).is_empty() {
        // No member's box meets the candidate's: the kernel's own box test skips every solid
        // pair, and its common volume is 0.
        return Ok(0.0);
    }
    if crate::collide::enabled() {
        if let Some(mesh) = backend.collision_mesh(sweep.h) {
            match backend.collision_mesh(ch) {
                Some(cm) => {
                    let v =
                        crate::collide::judge_verdict(&mesh, &cm, MOTION_CLEARANCE_ALLOWANCE, 1.0);
                    if matches!(v, crate::collide::Verdict::Apart(_)) {
                        return Ok(0.0);
                    }
                }
                None => {
                    if window.measure(backend, sweep, (ch, cb), 0.0) {
                        return Ok(0.0);
                    }
                    window.proved_nothing(0);
                }
            }
        }
    }
    let t = std::time::Instant::now();
    let v = backend.common_volume(sweep.h, ch).map_err(|_| ());
    REST_KERNEL.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    REST_KERNEL_MICROS.fetch_add(
        t.elapsed().as_micros() as u64,
        std::sync::atomic::Ordering::Relaxed,
    );
    v
}

/// [`lift_sweep`] for the retention proof, judged on the COLLISION MESHES
/// ([`crate::collide`]) first: the same offsets, candidates and hit order; a pose whose
/// meshes are apart or only in contact is clear, a proven overlap above the press-fit
/// allowance is a block, and an undecided one is measured by the kernel as before. Without
/// meshes (or with [`crate::collide::MESH_ENV`] off) it is exactly [`lift_sweep`].
///
/// The sweep's `pieces`: when the moving body is a compound of several members, each of them
/// with its box — a sample the meshes leave to the kernel then measures only the members
/// whose moved box meets the candidate's (every other solid pair is out of the kernel's own box
/// test and adds nothing, so the volume is the same), instead of moving the whole compound.
///
/// A candidate is meshed when a sample first meets its box (one the sweep never reaches is
/// never meshed — a candidate's mesh is the same whenever it is asked for). A candidate WITHOUT
/// a mesh is cleared over whole stretches of the sweep by one separation each (its
/// [`ClearWindow`] in `windows`, one per candidate, perhaps opened at rest by [`rest_overlap`])
/// before any sample of it is measured by a boolean.
fn mesh_lift_sweep(
    backend: &mut impl GeometryBackend,
    sweep: &Sweep,
    bb: &BBox,
    candidates: &[(usize, Handle, BBox)],
    mut windows: Vec<ClearWindow>,
    first_hit: bool,
) -> (Vec<usize>, bool) {
    use crate::collide::Verdict;
    let Sweep {
        h,
        pieces,
        d,
        start,
        travel,
        step,
    } = *sweep;
    let mesh = if crate::collide::enabled() {
        backend.collision_mesh(h)
    } else {
        None
    };
    let Some(mesh) = mesh else {
        return lift_sweep(
            backend, h, bb, d, candidates, start, travel, step, first_hit,
        );
    };
    let mut meshes: Vec<Option<Option<crate::collide::MeshInstance>>> =
        vec![None; candidates.len()];
    windows.resize_with(candidates.len(), ClearWindow::default);
    let mut hits = Vec::new();
    let mut tainted = false;
    let mut remaining: Vec<usize> = (0..candidates.len()).collect();
    if !(step.is_finite() && step > 0.0 && travel.is_finite()) {
        return (hits, true);
    }
    let mut offset = start;
    let mut sample = 0usize;
    while offset <= travel + 1e-9 && !remaining.is_empty() {
        let shift = [d[0] * offset, d[1] * offset, d[2] * offset];
        let moved_bb = BBox {
            min: [
                bb.min[0] + shift[0],
                bb.min[1] + shift[1],
                bb.min[2] + shift[2],
            ],
            max: [
                bb.max[0] + shift[0],
                bb.max[1] + shift[1],
                bb.max[2] + shift[2],
            ],
        };
        let touching: Vec<usize> = remaining
            .iter()
            .copied()
            .filter(|&k| boxes_overlap(&moved_bb, &candidates[k].2))
            .collect();
        let moved_mesh = mesh.moved(&crate::assembly::Transform::translation(
            shift[0], shift[1], shift[2],
        ));
        let mut kernel_moved: Option<Result<Handle, ()>> = None;
        for k in touching {
            let (c, ch, cb) = candidates[k];
            let near = pieces_near(pieces, shift, &cb);
            if !pieces.is_empty() && near.is_empty() {
                // No member reaches the candidate: nothing in common, clear (each member's
                // mesh lies inside its box, so the meshes are apart too) — neither judged nor
                // meshed.
                continue;
            }
            let verdict = meshes[k]
                .get_or_insert_with(|| backend.collision_mesh(ch))
                .as_ref()
                .map(|cm| crate::collide::judge_verdict(&moved_mesh, cm, PRESS_FIT_ALLOWANCE, 1.0));
            let status = match verdict {
                Some(Verdict::Apart(_) | Verdict::Touch) => Status::Pass,
                Some(Verdict::Collide) => Status::Fail,
                Some(Verdict::Unsure) | None => {
                    // Meshes that overlap deeper than their contact band are no separation:
                    // only a candidate the meshes cannot judge at all is windowed.
                    if verdict.is_none()
                        && windows[k].clears(backend, sweep, (ch, &cb), sample, offset)
                    {
                        continue;
                    }
                    let moved = if pieces.is_empty() || near.len() == pieces.len() {
                        *kernel_moved.get_or_insert_with(|| {
                            backend.locate(h, [0.0; 3], 0.0, shift).map_err(|_| ())
                        })
                    } else {
                        backend
                            .compound(&near)
                            .and_then(|part| backend.locate(part, [0.0; 3], 0.0, shift))
                            .map_err(|_| ())
                    };
                    match moved {
                        Ok(m) => {
                            let t = std::time::Instant::now();
                            let r = backend.common_volume(m, ch).map(decide_block);
                            if crate::ride_assembly::profiling() && t.elapsed().as_secs_f64() > 0.3
                            {
                                eprintln!(
                                    "[assembly-profile]     sweep boolean vs #{c} at {offset:.2} mm ({} of {} pieces): {:?} {:.2} s",
                                    near.len(),
                                    pieces.len(),
                                    r.as_ref().ok(),
                                    t.elapsed().as_secs_f64()
                                );
                            }
                            SWEEP_KERNEL.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                            SWEEP_KERNEL_MICROS.fetch_add(
                                t.elapsed().as_micros() as u64,
                                std::sync::atomic::Ordering::Relaxed,
                            );
                            match r {
                                Ok(st) => st,
                                Err(_) => Status::Indeterminate,
                            }
                        }
                        Err(()) => Status::Indeterminate,
                    }
                }
            };
            match status {
                Status::Fail => {
                    hits.push(c);
                    remaining.retain(|&x| x != k);
                    if first_hit {
                        return (hits, tainted);
                    }
                }
                Status::Pass => {}
                Status::Indeterminate => tainted = true,
            }
        }
        offset += step;
        sample += 1;
    }
    (hits, tainted)
}

/// Turn the member ±10° about a spin claim's axis: axisymmetric, or form-locked.
fn probe_spin(
    backend: &mut impl GeometryBackend,
    handles: &[Option<Handle>],
    member: usize,
    claim: &RetentionClaim,
) -> Probe {
    let mut probe = Probe {
        member,
        claim: *claim,
        symmetric: false,
        hits: Vec::new(),
        tainted: false,
        unproven: None,
        held: None,
    };
    let Some(h) = handles.get(member).copied().flatten() else {
        probe.tainted = true;
        return probe;
    };
    let turned: Vec<Handle> = [SPIN_PROBE_RAD, -SPIN_PROBE_RAD]
        .iter()
        .filter_map(
            |&a| match turn_about(backend, h, claim.point, claim.axis, a) {
                Ok(t) => Some(t),
                Err(()) => {
                    probe.tainted = true;
                    None
                }
            },
        )
        .collect();
    if turned.len() != 2 {
        probe.tainted = true;
        return probe;
    }
    // Axisymmetric: each turned copy still fills the part's own volume. (Between the two bounds of
    // that volume it is not decided.)
    match crate::discharge::body_volume(backend, h) {
        Ok((low, high)) if high.is_finite() && high > 0.0 => {
            let fills = |common: f64, v: f64| common >= v * (1.0 - 1e-6) - 1e-6;
            let (mut symmetric, mut undecided) = (true, false);
            for &t in &turned {
                match backend.common_volume(h, t) {
                    Ok(c) if c.is_finite() => {
                        undecided |= !fills(c, high) && fills(c, low);
                        symmetric &= fills(c, low);
                    }
                    _ => {
                        probe.tainted = true;
                        symmetric = false;
                    }
                }
            }
            if symmetric && undecided {
                probe.tainted = true;
                symmetric = false;
            }
            if symmetric {
                probe.symmetric = true;
                return probe;
            }
        }
        _ => probe.tainted = true,
    }
    // Form-locked: turning either way GROWS the overlap with another member.
    for (c, ch) in handles.iter().enumerate() {
        if c == member {
            continue;
        }
        let Some(ch) = *ch else {
            probe.tainted = true;
            continue;
        };
        let base = match backend.common_volume(h, ch) {
            Ok(v) if v.is_finite() => v,
            _ => {
                probe.tainted = true;
                continue;
            }
        };
        let mut locks = true;
        for &t in &turned {
            match backend.common_volume(t, ch) {
                Ok(v) if v.is_finite() => {
                    if decide_block(v - base) != Status::Fail {
                        locks = false;
                    }
                }
                _ => {
                    probe.tainted = true;
                    locks = false;
                }
            }
        }
        if locks {
            probe.hits.push(c);
        }
    }
    probe
}

/// `h` rotated by `angle` about the line through `point` along `axis`.
fn turn_about(
    backend: &mut impl GeometryBackend,
    h: Handle,
    point: [f64; 3],
    axis: [f64; 3],
    angle: f64,
) -> Result<Handle, ()> {
    let a = backend
        .translate(h, -point[0], -point[1], -point[2])
        .map_err(|_| ())?;
    let b = backend
        .rotate(a, axis[0], axis[1], axis[2], angle)
        .map_err(|_| ())?;
    backend
        .translate(b, point[0], point[1], point[2])
        .map_err(|_| ())
}

/// An overlap that physically BLOCKS: beyond the press-fit allowance (tangent /
/// boolean fuzz is not a block); a near-boundary value is indeterminate.
fn decide_block(v: f64) -> Status {
    if !v.is_finite() {
        return Status::Indeterminate;
    }
    if (v - PRESS_FIT_ALLOWANCE).abs() <= NEAR_BOUNDARY_EPSILON {
        Status::Indeterminate
    } else if v > PRESS_FIT_ALLOWANCE {
        Status::Fail
    } else {
        Status::Pass
    }
}

/// The `[min, max]` of a box's 8 corners projected onto the unit direction `d`.
fn project(b: &BBox, d: [f64; 3]) -> (f64, f64) {
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    for &x in &[b.min[0], b.max[0]] {
        for &y in &[b.min[1], b.max[1]] {
            for &z in &[b.min[2], b.max[2]] {
                let p = x * d[0] + y * d[1] + z * d[2];
                lo = lo.min(p);
                hi = hi.max(p);
            }
        }
    }
    (lo, hi)
}

/// Whether two axis-aligned boxes intersect (touching counts, 1 µm slack).
fn boxes_overlap(a: &BBox, b: &BBox) -> bool {
    (0..3).all(|k| a.min[k] <= b.max[k] + 1e-3 && b.min[k] <= a.max[k] + 1e-3)
}

fn list(members: &[usize]) -> String {
    members
        .iter()
        .map(|m| format!("#{m}"))
        .collect::<Vec<_>>()
        .join(", ")
}

/// Explain an otherwise unretained member whose declared stop provides no
/// verified restoring normal. Axial retention is always measured separately.
pub fn preload_diagnostics(
    design: &Design,
    graph: &AssemblyGraph,
    loose: &LooseReport,
    retention: &RetentionReport,
    proof: &crate::spring_statics::StaticsProof,
) -> Vec<Diagnostic> {
    let clusters = rigid_clusters(design, graph);
    proof.stops.iter().filter_map(|s| {
        let [support, hit] = s.state.members.map(|m| clusters.get(m));
        if s.preload_held || support != clusters.first() || hit == support || s.bearing != Status::Pass {
            return None;
        }
        let member = loose.loose.iter().find(|l| {
            clusters.get(l.member) == hit
                && matches!(l.reason, LooseReason::ResidualFreedom | LooseReason::Unretained | LooseReason::SlidesOff)
        })?;
        if member.reason == LooseReason::SlidesOff && !retention.results.iter().any(|r| {
            r.member == member.member
                && r.status == Status::Fail
                && r.claim.kind == ClaimKind::Axial
                && r.claim.axis.into_iter().zip(s.state.frames[0].z_axis())
                    .map(|(axis, normal)| axis * normal).sum::<f64>() < -1e-6
        }) {
            return None;
        }
        let spec = design.spring_stops.get(s.state.site.0)?;
        if s.state.active && s.state.bounds.upper != Some(0.0) {
            // A missing lower bound is not a disproof of positive preload.
            return None;
        }
        Some(crate::spring_statics::stop_diagnostic(
            design, spec,
            format!(
                "part #{} lacks independent retention and stop #{} supplies no restoring preload (finished gap {:.6} mm)",
                member.member, s.state.site.0, s.state.gap,
            ),
            "E0844",
        ))
    }).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::assembly::{build_graph, loose_parts, solve};
    use crate::geom::StubBackend;
    use crate::pipeline::compile;

    const NESTED: &str = r#"
        struct Seat { d: Length }
        fn main() { emit tray_and_disc(); }
        fn tray_and_disc() -> Part {
            let axis: Axis = datum_z();
            let pocket = move(cylinder(20.0mm, 10.0mm, axis), 25.0mm, 20.0mm, 7.0mm);
            let tray = cut(box(50.0mm, 40.0mm, 10.0mm), pocket);
            provide(tray.pocket, Seat { d: 20.0mm }, pocket);
            let disc = cylinder(19.0mm, 2.0mm, axis);
            provide(disc.seat, Seat { d: 20.0mm }, disc);
            nest(tray.pocket, disc.seat);
            return assembly(tray, disc);
        }
    "#;

    #[test]
    fn without_a_kernel_every_claim_is_indeterminate_never_retained() {
        let r = compile(NESTED);
        assert!(r.accepted(), "{:?}", r.diagnostics);
        let d = r.design.unwrap();
        let g = build_graph(&d);
        let s = solve(&d, &g);
        let mut loose = loose_parts(&d, &g, &s);
        let report = prove_retention(&d, &g, &s, &loose, &mut StubBackend::new());
        assert_eq!(report.results.len(), 2, "lift + spin");
        assert!(report
            .results
            .iter()
            .all(|r| r.status == Status::Indeterminate));
        apply_retention(&mut loose, &report);
        assert!(
            loose.has_loose(),
            "still loose (pending) — never a silent pass"
        );
        assert!(!loose.has_definite_loose());
        assert!(retention_diagnostics(&d, &report).is_empty());
    }

    // Value: protects=a retention memo measured on one thread (the motion check's side lane)
    // moves whole to another thread, which reuses it as its own, and the proof there reads
    // the same as one measured afresh; fails_when=the hand-over loses or alters the memo,
    // leaves it behind on the lane, or an adopted memo changes a verdict; why_new=the side
    // lane builds the spring scene off the thread that runs the retention proofs;
    // seam=take_thread_memo / adopt_thread_memo; no_claim=the kernel's verdicts themselves
    #[test]
    fn a_retention_memo_handed_to_another_thread_is_reused_there_unchanged() {
        let r = compile(NESTED);
        let d = r.design.unwrap();
        let g = build_graph(&d);
        let s = solve(&d, &g);
        let loose = loose_parts(&d, &g, &s);
        let (fresh, memo) = std::thread::scope(|scope| {
            scope
                .spawn(|| {
                    let report = prove_retention(&d, &g, &s, &loose, &mut StubBackend::new());
                    let memo = take_thread_memo();
                    assert!(take_thread_memo().is_none(), "taken out whole");
                    (report, memo)
                })
                .join()
                .unwrap()
        });
        let memo = memo.expect("the proof memoizes its measurements");
        let probes = memo.0.probes.len();
        assert_eq!(probes, 2, "lift + spin");
        std::thread::scope(|scope| {
            scope.spawn(|| {
                assert!(take_thread_memo().is_none(), "a fresh thread has none");
                adopt_thread_memo(memo);
                MEMO.with(|m| {
                    let m = m.borrow();
                    let m = m.as_ref().expect("adopted");
                    assert_eq!(m.probes.len(), probes);
                    assert!(m.design == d && m.graph == g && m.solved == s);
                });
                let reused = prove_retention(&d, &g, &s, &loose, &mut StubBackend::new());
                assert_eq!(reused, fresh);
            });
        });
    }

    #[test]
    fn reachability_avoiding_a_member_cuts_dependents() {
        let r = compile(NESTED);
        let d = r.design.unwrap();
        let g = build_graph(&d);
        assert_eq!(reach_avoiding(&g, 1), vec![true, false]);
        assert_eq!(reach_avoiding(&g, 0), vec![true, false]);
    }

    #[test]
    fn a_pending_member_with_no_probes_is_never_retained_nor_a_blocker() {
        // Member 1 is pending with NO probes; member 2's only blocker is member 1. A
        // vacuous `all()` would admit #1, which would then certify #2.
        let claim = RetentionClaim {
            connector: 0,
            kind: ClaimKind::Lift,
            axis: [0.0, 0.0, 1.0],
            point: [0.0, 0.0, 0.0],
            partner: 0,
        };
        let probes = vec![Probe {
            member: 2,
            claim,
            symmetric: false,
            hits: vec![1],
            tainted: false,
            unproven: None,
            held: None,
        }];
        let mut retained = vec![true, false, false];
        retention_fixpoint(&[1, 2], &probes, &mut retained, |p, b, r| {
            b != p.member && r[b]
        });
        assert_eq!(retained, vec![true, false, false]);
        // With a real (holding) probe for #1, both are admitted in member order.
        let mut probes = probes;
        probes.push(Probe {
            member: 1,
            claim,
            symmetric: true,
            hits: Vec::new(),
            tainted: false,
            unproven: None,
            held: None,
        });
        let mut retained = vec![true, false, false];
        retention_fixpoint(&[1, 2], &probes, &mut retained, |p, b, r| {
            b != p.member && r[b]
        });
        assert_eq!(retained, vec![true, true, true]);
    }

    // Value: protects=a claim is a FAIL only when no resolution of what is unproven could hold
    // it: held by a part whose own claim is unproven it is INDETERMINATE, along a chain of such
    // parts too, and never retained; fails_when=an unproven blocker counts as none (E0366 on a
    // part that may well be held), or as one (retained by nothing proven), or two parts that
    // only block each other vouch for one another; why_new=the fixpoint knew retained and not
    // retained only; seam=the thread's retention memo (scripted probes); no_claim=what the
    // kernel measures (datum-occt's path_rail_fixes)
    #[test]
    fn a_blocker_that_is_not_proven_retained_leaves_what_it_blocks_undecided() {
        let discs: String = (1..=8)
            .map(|k| {
                format!(
                    "let p{k} = move(cylinder(8.0mm, 10.0mm, datum_z()), {x}mm, 20.0mm, 7.0mm);\n\
                     let d{k} = cylinder(7.0mm, 2.0mm, datum_z());\n\
                     nest(provide(tray.s{k}, Seat {{ d: 8.0mm }}, p{k}), \
                     provide(d{k}.seat, Seat {{ d: 8.0mm }}, d{k}));\n",
                    x = 10 * k,
                )
            })
            .collect();
        let d = compile(&format!(
            "struct Seat {{ d: Length }}\nfn main() {{\nlet tray = box(100.0mm, 40.0mm, 10.0mm);\n\
             {discs}let demo = assembly(tray, d1, d2, d3, d4, d5, d6, d7, d8);\nemit demo;\n}}"
        ))
        .design
        .expect("the design compiles");
        let g = build_graph(&d);
        let s = solve(&d, &g);
        let mut loose = loose_parts(&d, &g, &s);
        // Each disc's lift: the parts in the way, and whether a sample was unmeasured.
        let lifts: [(&[usize], bool); 8] = [
            (&[], true),   // #1: undecided itself
            (&[1], false), // #2: held by #1 alone
            (&[2], false), // #3: held by #2 alone
            (&[5], false), // #4 and #5 only hold each other
            (&[4], false),
            (&[], false),     // #6: nothing holds it
            (&[6], false),    // #7: held by #6 alone, which is loose
            (&[6, 3], false), // #8: ... or by #3
        ];
        let probes: Vec<Probe> = loose
            .loose
            .iter()
            .flat_map(|l| l.claims.iter().map(move |c| (l.member, *c)))
            .map(|(member, claim)| {
                let (hits, tainted) = lifts[member - 1];
                let lift = claim.kind == ClaimKind::Lift;
                Probe {
                    member,
                    claim,
                    symmetric: !lift,
                    hits: if lift { hits.to_vec() } else { Vec::new() },
                    tainted: lift && tainted,
                    unproven: None,
                    held: None,
                }
            })
            .collect();
        assert_eq!(probes.len(), 16, "lift + spin each");
        adopt_thread_memo(ThreadMemo(Memo {
            backend: std::any::type_name::<StubBackend>(),
            design: d.clone(),
            graph: g.clone(),
            solved: s.clone(),
            rests: Vec::new(),
            untraced: Vec::new(),
            probes,
        }));
        let report = prove_retention(&d, &g, &s, &loose, &mut StubBackend::new());
        let lift = |m: usize| {
            report
                .results
                .iter()
                .find(|r| r.member == m && r.claim.kind == ClaimKind::Lift)
                .expect("a lift claim")
        };
        let undecided = [1, 2, 3, 8];
        for m in 1..=8 {
            let want = if undecided.contains(&m) {
                Status::Indeterminate
            } else {
                Status::Fail
            };
            assert_eq!(lift(m).status, want, "#{m}: {}", lift(m).detail);
        }
        for (m, by) in [(2, 1), (3, 2), (8, 3)] {
            let detail = &lift(m).detail;
            assert!(
                detail.starts_with(&format!(
                    "part #{by} is in the way, but its own retention is not proven"
                )),
                "#{m}: {detail}"
            );
        }
        // Folded in: the undecided ones stay pending, only the others are loose.
        apply_retention(&mut loose, &report);
        let pending: Vec<usize> = loose
            .loose
            .iter()
            .filter(|l| l.reason == LooseReason::PendingRetention)
            .map(|l| l.member)
            .collect();
        assert_eq!(pending, undecided);
        assert_eq!(retention_diagnostics(&d, &report).len(), 4);
    }

    /// A lever whose pin turns in a bore of the base (connector 0 is the pivot).
    const PINNED: &str = r#"
        struct Axle { d: Length }
        fn main() {
            process fdm;
            let bore = move(cylinder(7.8mm, 10mm, datum_z()), 10mm, 15mm, 0mm);
            let base = cut(box(40mm, 30mm, 10mm), bore);
            let pin = move(cylinder(7mm, 16mm, datum_z()), 0mm, 0mm, -16mm);
            let axle = fuse(move(cylinder(7mm, 0.2mm, datum_z()), 0mm, 0mm, -10mm), pin);
            let lever = fuse(move(box(25mm, 10mm, 4mm), -5mm, -5mm, 0mm), pin);
            pivot(provide(lever.pin, Axle { d: 7mm }, axle), provide(base.bore, Axle { d: 7.8mm }, bore));
            let demo = assembly(base, lever);
            emit demo;
        }
    "#;

    /// A failed claim of `kind` on member 1 against member 0 through connector 0.
    fn failed(kind: ClaimKind, detail: &str) -> RetentionReport {
        RetentionReport {
            results: vec![ClaimResult {
                member: 1,
                claim: RetentionClaim {
                    connector: 0,
                    kind,
                    axis: [0.0, 0.0, 1.0],
                    point: [0.0, 0.0, 0.0],
                    partner: 0,
                },
                status: Status::Fail,
                blockers: Vec::new(),
                detail: detail.into(),
            }],
            rests: Vec::new(),
            untraced: Vec::new(),
        }
    }

    // Value: protects=an E0366 says WHICH retention failed: a nest's lift says "not retained in
    // its nest", a pin's / guide's slide-off says the part can slide off its pin / guide and names
    // the connector, its partner and the axis (the loose line likewise); fails_when=every failed
    // claim reads "not retained in its nest" (a pivoted lever has no nest); why_new=pin-side
    // slide-off claims made E0366 fire on designs without any nest; seam=none; no_claim=which
    // claims fail (the CLI tests prove that on the kernel)
    #[test]
    fn an_e0366_names_a_slide_off_apart_from_a_nest() {
        let r = compile(PINNED);
        assert!(r.accepted(), "{:?}", r.diagnostics);
        let d = r.design.unwrap();
        let slide = failed(
            ClaimKind::Axial,
            "nothing stops it from sliding off its pin / guide this way",
        );
        let msg = &retention_diagnostics(&d, &slide)[0].message;
        assert!(
            msg.starts_with(
                "part #1 can slide off its pin / guide: its `pivot` with part #0 leaves it free to \
                 slide along (0.000, 0.000, 1.000) — nothing stops it from sliding off its pin / \
                 guide this way. Stop it on that side"
            ),
            "{msg}"
        );
        assert!(!msg.contains("nest"), "{msg}");
        let mut loose = LooseReport {
            loose: vec![LoosePart {
                member: 1,
                shape: crate::ir::ShapeId(0),
                reason: LooseReason::PendingRetention,
                residual: crate::ir::DofSet::EMPTY,
                detail: None,
                claims: vec![slide.results[0].claim],
            }],
        };
        apply_retention(&mut loose, &slide);
        assert_eq!(loose.loose[0].reason, LooseReason::SlidesOff);
        assert_eq!(
            loose.loose[0].reason.label(),
            "free to slide off its pin / guide"
        );

        let r = compile(NESTED);
        let d = r.design.unwrap();
        let lift = failed(ClaimKind::Lift, "nothing blocks it from lifting out");
        assert_eq!(
            retention_diagnostics(&d, &lift)[0].message,
            "part #1 is not retained in its nest: it is free against lifting out along (0.000, \
             0.000, 1.000) — nothing blocks it from lifting out. Close something constrained over \
             it (a bolted cover), or bond it with `glue(...)`"
        );
        loose.loose[0].reason = LooseReason::PendingRetention;
        apply_retention(&mut loose, &lift);
        assert_eq!(loose.loose[0].reason, LooseReason::Unretained);
    }

    // Value: protects=a ray through overlapping, touching or nested solids of one body reads their
    // material once, whatever faces they share; fails_when=the crossings of all of them are
    // counted together (two rings with one inner face read as material inside the ring);
    // why_new=review of issue #43; seam=none; no_claim=the straight `rail`'s groove
    #[test]
    fn a_ray_through_several_solids_reads_their_material_once() {
        for (each, want) in [
            // (Apart, overlapping, sharing the first face, touching, nested.)
            (
                vec![vec![1.0, 2.0], vec![3.0, 4.0]],
                vec![1.0, 2.0, 3.0, 4.0],
            ),
            (vec![vec![1.0, 3.0], vec![2.0, 4.0]], vec![1.0, 4.0]),
            (vec![vec![1.0, 2.0], vec![1.0, 3.0]], vec![1.0, 3.0]),
            (vec![vec![1.0, 2.0], vec![2.0, 3.0]], vec![1.0, 3.0]),
            (vec![vec![1.0, 9.0], vec![2.0, 3.0]], vec![1.0, 9.0]),
            // (Starting inside one, both, none that it meets.)
            (vec![vec![2.0], vec![1.0, 3.0]], vec![3.0]),
            (vec![vec![2.0, 5.0, 6.0], vec![4.0]], vec![4.0, 5.0, 6.0]),
            (vec![vec![], vec![]], vec![]),
        ] {
            let spans = each.iter().flat_map(|c| spans_of(c)).collect();
            assert_eq!(joined(spans), want, "{each:?}");
        }
    }

    // Value: protects=what a ray reads of one solid of several is held against the rays beside it:
    // a touched corner is no start inside, two are no material between them, and a point on the
    // face two halves share is inside both; fails_when=a single ray decides (the void up to a
    // grazed corner reads as a tenon's material, and one thinner than its neck passes), or a point
    // on a seam reads nothing (a tenon in two halves is never captured); why_new=reviews of issue
    // #43; seam=none; no_claim=a body of one solid
    #[test]
    fn a_ray_is_held_against_the_rays_beside_it() {
        let fan = |f: &dyn Fn(usize) -> Vec<f64>| -> Vec<Vec<f64>> { (0..64).map(f).collect() };
        let pin = fan(&|_| vec![2.0]);
        // A plate above (rays 8 to 24), its corners just on rays 8 and 24: touched once.
        let plate = |edge: Vec<f64>| {
            fan(&|k| match k {
                8 | 24 => edge.clone(),
                9..=23 => vec![5.0, 8.0],
                _ => vec![],
            })
        };
        let none = |_: usize, _: usize, _: f64| false;
        let grazed = read_fan(&[&pin, &plate(vec![7.0])], &none);
        assert_eq!((&grazed[8], &grazed[24]), (&None, &None));
        assert_eq!(grazed[9], Some(vec![2.0, 5.0, 8.0]));
        assert_eq!(grazed[40], Some(vec![2.0]));
        // Touched twice, at 1.5 in the pin and at 7: nothing between.
        let corners = plate(vec![1.5, 7.0]);
        let twice = read_fan(&[&pin, &corners], &none);
        assert_eq!(twice[8], Some(vec![2.0]));
        assert_eq!(alone(&corners), [(8, 4.25), (24, 4.25)]);
        // A neck that carries on where the pin ends does count.
        let neck = fan(&|k| {
            if (12..=20).contains(&k) {
                vec![1.0, 6.0]
            } else {
                vec![]
            }
        });
        let on = read_fan(&[&pin, &neck], &none);
        assert_eq!((&on[16], &on[40]), (&Some(vec![6.0]), &Some(vec![2.0])));
        // Two halves, the point on the face they share: every ray but those along it.
        let half = |side: usize| fan(&|k| vec![2.0; usize::from(k / 32 == side)]);
        let both = read_fan(&[&half(0), &half(1)], &none);
        let whole = both.iter().filter(|r| **r == Some(vec![2.0])).count();
        assert_eq!(whole, 60);
        assert!(both.iter().flatten().all(|r| *r == vec![2.0]));
        // A rod only one ray meets counts once it is asked for.
        let rod = fan(&|k| if k == 5 { vec![7.0, 7.4] } else { vec![] });
        for (real, want) in [(true, vec![2.0, 7.0, 7.4]), (false, vec![2.0])] {
            let read = read_fan(&[&pin, &rod], &|s, k, half| {
                assert_eq!((s, k), (1, 5));
                assert!((half - 7.2).abs() < 1e-12);
                real
            });
            assert_eq!(read[5], Some(want));
        }
        let ray = [1.0, 2.0, 3.0, 0.6, 0.0, 0.8];
        let side = across(&ray, 5.0);
        assert_eq!(side[..3], [4.0, 2.0, 7.0]);
        let along = |v: &[f64]| (0..3).map(|i| v[i] * ray[i + 3]).sum::<f64>();
        assert!(along(&side[3..]).abs() < 1e-12 && side[3..].iter().any(|v| v.abs() > 0.5));
        // One ray alone is read as it is.
        assert_eq!(
            read_fan(&[&[vec![3.0]], &[vec![5.0, 6.0]]], &none),
            [Some(vec![3.0, 5.0, 6.0])]
        );
        assert_eq!(
            starts_inside(&fan(&|k| vec![1.0; 1 + usize::from(k >= 55)])),
            None
        );
        assert_eq!(
            starts_inside(&fan(&|k| vec![1.0; 1 + usize::from(k >= 56)])),
            Some(true)
        );
        assert_eq!(
            starts_inside(&fan(&|k| vec![1.0; 1 + usize::from(k >= 8)])),
            Some(false)
        );
    }

    #[test]
    fn projection_and_box_overlap_are_exact() {
        let b = BBox {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 2.0, 3.0],
        };
        assert_eq!(project(&b, [0.0, 0.0, 1.0]), (0.0, 3.0));
        assert_eq!(project(&b, [0.0, -1.0, 0.0]), (-2.0, 0.0));
        let far = BBox {
            min: [5.0, 0.0, 0.0],
            max: [6.0, 1.0, 1.0],
        };
        assert!(!boxes_overlap(&b, &far));
        assert!(boxes_overlap(&b, &b));
    }
}
