//! The engine entry points and the mesh-convergence gate.
//!
//! [`Engine::analyze`] solves the problem at the mesh size `h` and again at
//! `h × refinement` and compares the maximum von Mises stress, the maximum
//! interlayer equivalent stress (`√(max(σn,0)² + 3τ²)` on the layer plane,
//! see [`crate::solve`]) and the maximum deflection.
//!
//! ## The one-sided (conservative) gate
//!
//! This is approximate FEM by the user's decision (D1: "approximately …
//! with assumptions like 20 % infill"), so the gate accepts a result that is
//! provably on the safe side and only refuses a number that could be on the
//! unsafe side. Per quantity, with `δ` the signed change from the base to the
//! refined mesh and `t` its tolerance:
//!
//! | change | verdict | reported value |
//! |---|---|---|
//! | `|δ| ≤ t` | settled | the larger of the two |
//! | `δ < −t` (shrinks under refinement) | accepted: **mesh-limited upper bound** | the larger (= base-mesh) value |
//! | `δ > t` (grows under refinement) | **NON-CONVERGED** (INDETERMINATE) | none |
//!
//! * A **growing** stress (outside the edge zones, below) is the signature of
//!   a singularity (a point-like load, a corner the edge detection does not
//!   take for sharp) or an unresolved concentration: it has no finite answer,
//!   so no number is ever reported; [`NonConvergence::location`] names the
//!   spot to fillet.
//! * A **shrinking** stress or deflection means the base mesh was too coarse
//!   and erred on the safe side — typically the print-shell zone model, which
//!   converges from above ([`crate::PrintModel::resolving_mesh_size`]). The
//!   larger (base-mesh) value is an upper bound of the refined one, so it is
//!   reported, flagged [`Bound::MeshLimitedUpperBound`] for display (`datum
//!   simulate` prints it); refining the mesh tightens it.
//! * A growing deflection means the mesh is too coarse for the part's
//!   stiffness (or a point-like load): NON-CONVERGED.
//!
//! The reported values are therefore the envelope (maximum) of both meshes
//! for every quantity, never a value on the unsafe side; the safety factor is
//! computed from the envelope stresses ([`Reported::safety_factor`]).
//!
//! Stress changes are measured as changes of *utilization* (stress /
//! strength: von Mises / XY strength, interlayer equivalent / Z strength),
//! relative to the larger governing utilization of the two meshes. When a
//! stress governs this is its own relative change; a stress far below its
//! share of the strength (e.g. interlayer noise of 1 MPa next to a clamp in
//! a part loaded in-plane at 10 MPa) cannot trip the gate on noise. In an
//! assembly the same holds across members: each member's changes are relative
//! to at least the assembly's governing utilization (over all members), so a
//! lightly loaded member cannot make the case NOT CONVERGED on a stress far
//! below the one that decides `safety_factor(assembly, case)`. The
//! deflection change is relative to the larger of the two deflections.
//!
//! ## Singular edges: peaks that keep rising never govern
//!
//! The gate judges the stresses OUTSIDE the edge zones (fixture / joint rims
//! and sharp re-entrant edges within one base mesh size, see
//! [`crate::solve`]). Each EDGE's zone is then judged on its own — per edge
//! group (a fixture's rim, one side of a joint face, one corner), never per
//! kind: a singular clamp edge decides nothing about a stress next to another
//! fixture or corner — with the same signed utilization change `δ` of its peak
//! (relative to the larger of its two levels) and the same stress tolerance
//! `t`. The two meshes' groups of one edge are matched by where their edges lie
//! ([`crate::solve::EdgeZone::trace`]): each group votes for the group of the
//! same kind on the other level that most of its trace points lie nearest to
//! (within twice the larger of the base mesh size and the zone width), and two
//! groups are judged together only on a MUTUAL best match — each the other's
//! most-voted group, most of each one's trace within that larger size of the
//! other's. A group without such a match cannot be compared: its peak counts (a
//! stress is never discarded unless it is shown to grow). So a group found on one
//! mesh only (a rim island, another edge a mesh size or two away), a parallel rim
//! whose votes cross over to its neighbour's partner, or a further piece of an edge
//! found in pieces is never judged with another edge's peaks: its own peak counts,
//! and a settled real stress next to it keeps its own verdict.
//!
//! * `δ ≤ t` (settled or shrinking): a FINITE stress that merely lies next to
//!   the edge — a short cantilever's root bending stress at its clamp
//!   (12.45 → 12.55 MPa, +0.8 %, on the 20 mm benchmark beam at h = 4 mm). It
//!   counts like any stress: its envelope enters the reported maxima and the
//!   safety factor ([`Reported::governing_edge`] says when it governs).
//!   Dropping it would under-report the root stress by the stress gradient
//!   over the zone (9.41 MPa instead of 12, −22 %, on that beam).
//! * `δ > t` (grows under refinement): a SINGULARITY of the model — an
//!   idealized clamp or tie edge, an unfilleted re-entrant corner (FE peaks
//!   there grow like `h^-0.46` at 270°, ~+26 % for the 0.6 step). Its peak is
//!   a mesh artefact with no finite limit, so it never governs the safety
//!   factor — the usual engineering practice of evaluating stresses away from
//!   singularities. In its place the zone contributes its HOT-SPOT stress
//!   ([`crate::solve::hot_spot`], as in the IIW structural hot-spot method):
//!   the field one to three zone widths outside its own edges, linearly
//!   extrapolated back to the edge. That keeps the nominal gradient toward the
//!   edge — a clamped cantilever's root bending stress, which merely dropping
//!   the zone would under-report by the gradient over one mesh size (−13 % on
//!   the 20 mm benchmark beam at h = 2 mm) — and drops only the singular rise. The peak
//!   never vanishes either: when the safety factor it implies (the lower of
//!   both levels) is below the governing one it is listed in
//!   [`Reported::edge_peaks`] with its location, stress and growth (a warning
//!   upstream).
//!
//! The stresses just outside a singular zone are still judged by the gate, so
//! a singularity whose influence reaches past one base mesh size still makes
//! the case NON-CONVERGED — never a number.

use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use fieldcraft_model::progress::{self, Progress};

use crate::cache::ResultCache;
use crate::case::{FacetClassifier, NoClassifier};
use crate::error::FemError;
use crate::geom::Vec3;
use crate::material::{Material, Zone};
use crate::mesh::{CurvatureRefinement, LocalSize};
use crate::solve::{
    cmp_point, solve_level, EdgeZone, Extremum, FixtureExclusion, LayerPeak, Level, Limits,
    Problem, SafetyFactor, SingularEdge, Solution, StressDirection,
};
use crate::tools::Toolchain;

/// Default refinement factor: the second solve uses `0.6 × h` (about 4.6×
/// the elements). Large enough that a singular peak (growing like
/// `h^-0.46` at a 270° re-entrant edge) moves by ~25 %, small enough to
/// keep the cost of the gate bounded.
pub const DEFAULT_REFINEMENT: f64 = 0.6;

/// Default stress tolerance of the convergence gate: 10 % (of the governing
/// utilization) between `h` and the refined size. A smooth field on
/// second-order tetrahedra changes by a few percent at this refinement step;
/// a re-entrant-corner singularity grows by ~20–25 %.
pub const DEFAULT_STRESS_TOLERANCE: f64 = 0.10;

/// Default deflection tolerance: 5 % relative change of the maximum
/// deflection (a global quantity that converges much faster than stress).
pub const DEFAULT_DEFLECTION_TOLERANCE: f64 = 0.05;

/// Mesh-convergence gate settings.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ConvergencePolicy {
    /// Refined size factor, `0 < refinement < 1` ([`DEFAULT_REFINEMENT`]).
    pub refinement: f64,
    /// Stress tolerance `t` for von Mises and layer-normal stress
    /// ([`DEFAULT_STRESS_TOLERANCE`]).
    pub stress_tolerance: f64,
    /// Deflection tolerance `t` ([`DEFAULT_DEFLECTION_TOLERANCE`]).
    pub deflection_tolerance: f64,
}

impl Default for ConvergencePolicy {
    fn default() -> ConvergencePolicy {
        ConvergencePolicy {
            refinement: DEFAULT_REFINEMENT,
            stress_tolerance: DEFAULT_STRESS_TOLERANCE,
            deflection_tolerance: DEFAULT_DEFLECTION_TOLERANCE,
        }
    }
}

/// How the analysis is discretized and bounded.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Settings {
    /// Base (coarse) mesh size h, mm.
    pub mesh_size: f64,
    /// Local refinement boxes at the base level (e.g. around a small load
    /// region); the refined level scales each box's size by
    /// [`ConvergencePolicy::refinement`] like h. Part of the cache key.
    pub local_sizes: Vec<LocalSize>,
    /// Curvature-based local refinement of small fillets / holes / rounds
    /// (default on; [`CurvatureRefinement::at`] scales it per level like h).
    /// Part of the cache key.
    pub curvature: CurvatureRefinement,
    /// Element cap and deadline per mesh or solve.
    pub limits: Limits,
    /// The convergence gate.
    pub convergence: ConvergencePolicy,
    /// Fixture exclusion zone (resolved once from the base size, so both
    /// levels evaluate the same region).
    pub exclusion: FixtureExclusion,
}

impl Settings {
    /// Defaults for a given base mesh size h (mm).
    pub fn with_mesh_size(mesh_size: f64) -> Settings {
        Settings {
            mesh_size,
            local_sizes: Vec::new(),
            curvature: CurvatureRefinement::default(),
            limits: Limits::default(),
            convergence: ConvergencePolicy::default(),
            exclusion: FixtureExclusion::MeshSize,
        }
    }
}

/// The quantity a convergence check is about.
#[derive(
    Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize,
)]
pub enum Quantity {
    /// Maximum von Mises (material) stress.
    MaxVonMises,
    /// Maximum interlayer equivalent stress.
    MaxInterlayer,
    /// Maximum deflection.
    MaxDeflection,
    /// An assembly's largest joint opening ([`crate::assembly`]).
    JointGap,
}

/// Why an analysis did not converge: a quantity GREW beyond its tolerance
/// under refinement (see the module docs).
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct NonConvergence {
    /// Which quantity grew (checked in the order max von Mises, max
    /// interlayer, max deflection; the first failure is reported). A
    /// stress: a singularity or unresolved concentration — fillet the corner
    /// or spread the load at `location`. Deflection: the mesh is too coarse
    /// (or the load is point-like).
    pub quantity: Quantity,
    /// Its value at the base size (MPa or mm).
    pub coarse: f64,
    /// Its value at the refined size (MPa or mm).
    pub refined: f64,
    /// The signed change `δ` (> `tolerance`), normalized as in the module docs.
    pub relative_change: f64,
    /// The tolerance it exceeded.
    pub tolerance: f64,
    /// Where it occurs on the refined mesh, mm.
    pub location: Vec3,
}

/// How exact a reported value is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Bound {
    /// Every quantity settled within its tolerance.
    Settled,
    /// At least one quantity shrank beyond its tolerance under refinement:
    /// the reported value is the base-mesh value, an upper bound (safe side)
    /// limited by the mesh. The flags say which.
    MeshLimitedUpperBound {
        /// Max von Mises is a mesh-limited upper bound.
        von_mises: bool,
        /// Max interlayer stress is a mesh-limited upper bound.
        interlayer: bool,
        /// Max deflection is a mesh-limited upper bound.
        deflection: bool,
    },
}

/// Signed changes from the base to the refined mesh, normalized as in the
/// module docs (positive = grew).
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Changes {
    /// Von Mises change (relative to the governing utilization).
    pub von_mises: f64,
    /// Interlayer change (relative to the governing utilization).
    pub interlayer: f64,
    /// Deflection change (relative to the larger deflection).
    pub deflection: f64,
}

/// A SINGULAR edge zone's peak (it grew under refinement): the safety factor it
/// would imply. Reported, never governing (see the module docs). One per singular
/// edge (edge group).
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct EdgePeak {
    /// The kind of edge.
    pub edge: SingularEdge,
    /// The lower of the two levels' lowest safety factors in the edge's zone, with
    /// its stress, strength, mode, location and zone.
    pub safety_factor: SafetyFactor,
    /// The signed utilization change of the zone's peak from the base to the
    /// refined mesh (relative to the larger; `> tolerance`: it grew).
    pub growth: f64,
}

/// Where a governing value next to an edge came from.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct GoverningEdge {
    /// The kind of edge.
    pub edge: SingularEdge,
    /// `false`: the zone's own (settled) peak; `true`: the zone is singular and
    /// this is its hot-spot stress ([`crate::solve::hot_spot`]).
    pub hot_spot: bool,
}

/// The measured values of a gated analysis: the envelope (maximum) of the
/// base and refined solves for every quantity — stresses outside the singular
/// edge zones (deflection over the whole part).
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Reported {
    /// Max von Mises material stress, MPa, with the location of the level it
    /// came from: outside the zones, settled zones' peaks, singular zones'
    /// hot-spot stresses — never a singular peak.
    pub max_von_mises: Extremum,
    /// Max interlayer equivalent stress, with its layer-plane normal / shear
    /// (the same sources).
    pub max_interlayer: LayerPeak,
    /// Max layer-normal stress outside the edge zones, MPa (informational;
    /// `≤ 0`: no tension across the layers).
    pub max_layer_normal: Extremum,
    /// Max layer-plane shear stress outside the edge zones, MPa (informational).
    pub max_layer_shear: Extremum,
    /// Safety factor from those envelope stresses:
    /// `min(S_xy / max_von_mises, S_z / max_interlayer)`, with the governing
    /// mode (xy / layer-normal / layer-shear).
    pub safety_factor: SafetyFactor,
    /// The governing value comes from an edge zone (print it): a settled zone's
    /// own peak, or a singular zone's hot-spot stress. `None`: from outside
    /// every zone.
    pub governing_edge: Option<GoverningEdge>,
    /// Max deflection, mm.
    pub max_deflection: Extremum,
    /// Settled, or a mesh-limited upper bound (print it).
    pub bound: Bound,
    /// The measured changes.
    pub changes: Changes,
    /// The singular edge zones (one per singular edge) whose peak implies a LOWER
    /// safety factor than [`Reported::safety_factor`], sorted by kind, then by
    /// location: they do not govern but must be shown (empty: none).
    pub edge_peaks: Vec<EdgePeak>,
}

/// Outcome of the convergence gate.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Convergence {
    /// The gate passed (settled or a mesh-limited upper bound): the reported
    /// values are measurements.
    Converged(Box<Reported>),
    /// NON-CONVERGED: a quantity grew; no number is a measurement (INDETERMINATE).
    NonConverged(NonConvergence),
}

/// A convergence-gated analysis.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Analysis {
    /// The load case name.
    pub case: String,
    /// Gate outcome (and, when it passed, the reported values).
    pub convergence: Convergence,
    /// Solve at the base size h (fields for probing / VTU).
    pub coarse: Solution,
    /// Solve at `h × refinement` (fields for probing / VTU).
    pub refined: Solution,
    /// gmsh version used.
    pub gmsh_version: String,
    /// Native solver identity.
    pub solver_version: String,
    /// Linear solves and factorization work actually performed, for timing reports.
    pub solver_work: String,
    /// Wall-clock time of the whole analysis (both levels) when it was computed.
    pub elapsed: Duration,
    /// `true` when this value was loaded from the result cache (then
    /// `elapsed` is the original computation's time). A cached analysis
    /// carries every reported number but its [`Solution::field`]s are empty
    /// unless the engine caches fields ([`Engine::cache_fields`]; then the
    /// refined level's fields are kept).
    pub from_cache: bool,
    /// Why this freshly computed analysis could NOT be stored in the result
    /// cache (unwritable directory, over the size cap, …). Storing is best
    /// effort: a failed write never discards a finished result.
    pub cache_warning: Option<String>,
}

impl Analysis {
    /// The measured (envelope) values, or why there are none.
    pub fn result(&self) -> Result<&Reported, &NonConvergence> {
        match &self.convergence {
            Convergence::Converged(r) => Ok(r.as_ref()),
            Convergence::NonConverged(nc) => Err(nc),
        }
    }

    /// `true` when the gate passed (settled or upper bound).
    pub fn is_converged(&self) -> bool {
        matches!(self.convergence, Convergence::Converged(_))
    }

    /// `true` when the gate passed with a mesh-limited upper bound.
    pub fn is_upper_bound(&self) -> bool {
        match &self.convergence {
            Convergence::Converged(r) => matches!(r.bound, Bound::MeshLimitedUpperBound { .. }),
            Convergence::NonConverged(_) => false,
        }
    }
}

/// Signed change `(refined − coarse) / scale`; non-finite inputs or a NaN
/// give `+∞` (refused).
fn signed_change(coarse: f64, refined: f64, scale: f64) -> f64 {
    if coarse == refined {
        return 0.0;
    }
    if !coarse.is_finite() || !refined.is_finite() || !scale.is_finite() {
        return f64::INFINITY;
    }
    (refined - coarse) / scale.max(f64::MIN_POSITIVE)
}

/// The larger of two extrema (ties → the second).
fn envelope(a: Extremum, b: Extremum) -> Extremum {
    if a.value > b.value {
        a
    } else {
        b
    }
}

/// One edge's zone (one edge group, or the groups matched with it) judged over
/// both levels (see the module docs).
struct ZoneVerdict<'a> {
    edge: SingularEdge,
    levels: Vec<&'a EdgeZone>,
    growth: f64,
    singular: bool,
}

/// How far apart the two levels' traces of one edge may lie and still vote for each
/// other: twice the larger of the base mesh size and the zone width (a rim selected by
/// facet centroids moves by up to a mesh size between the levels; a trace keeps one
/// point per half zone width). A matched pair also needs most of each trace within
/// half of it ([`match_zones`]).
fn match_reach(coarse: &Solution, refined: &Solution) -> f64 {
    2.0 * coarse
        .mesh_size
        .max(refined.mesh_size)
        .max(coarse.exclusion_distance)
        .max(refined.exclusion_distance)
}

/// The edges of one kind: the two levels' zones `coarse` / `refined` paired into the
/// edges they belong to, each as (coarse indices, refined indices) — one zone of each
/// level, or one zone alone — ordered by the coarse index, then the refined one.
///
/// Every zone votes for the zone on the other level that most of its trace points lie
/// nearest to (within `reach`; ties: the lower index). Two zones are one edge only on a
/// MUTUAL best match — each the other's most-voted zone — when, besides, most of each
/// one's trace points lie within `reach / 2` (about the zone width) of the other's
/// trace. Any other zone stays alone (unmatched: its own peak counts, the conservative
/// side): a zone found on one level only (a rim island, another edge one to two mesh
/// sizes away) or a parallel rim whose votes cross over to its neighbour's partner is
/// never judged with another edge's zones, so its peak can never make a settled real
/// stress there look singular. A zone with no trace point within `reach` of the other
/// level's stays alone too.
fn match_zones(
    coarse: &[&EdgeZone],
    refined: &[&EdgeZone],
    reach: f64,
) -> Vec<(Vec<usize>, Vec<usize>)> {
    let best_c = best_partners(coarse, refined, reach);
    let best_r = best_partners(refined, coarse, reach);
    let mut paired_r = vec![false; refined.len()];
    let mut edges: Vec<(Vec<usize>, Vec<usize>)> = Vec::with_capacity(coarse.len());
    for (i, best) in best_c.iter().enumerate() {
        let partner = best.and_then(|(k, close)| {
            let back = best_r.get(k).copied().flatten();
            (close && back == Some((i, true))).then_some(k)
        });
        match partner {
            Some(k) => {
                paired_r[k] = true;
                edges.push((vec![i], vec![k]));
            }
            None => edges.push((vec![i], Vec::new())),
        }
    }
    for (k, paired) in paired_r.iter().enumerate() {
        if !paired {
            edges.push((Vec::new(), vec![k]));
        }
    }
    edges
}

/// For each zone of `from`: the zone of `to` that most of its trace points lie nearest
/// to (within `reach`; the most votes, ties: the lower index), and whether most of its
/// trace points lie within `reach / 2` of that zone's trace; `None` when no trace point
/// has a `to` zone within `reach`.
fn best_partners(from: &[&EdgeZone], to: &[&EdgeZone], reach: f64) -> Vec<Option<(usize, bool)>> {
    use rstar::primitives::GeomWithData;
    use rstar::RTree;
    let points: Vec<GeomWithData<Vec3, usize>> = to
        .iter()
        .enumerate()
        .flat_map(|(k, z)| z.trace.iter().map(move |&p| GeomWithData::new(p, k)))
        .collect();
    let tree = RTree::bulk_load(points);
    let reach2 = reach * reach;
    let near2 = 0.25 * reach2;
    from.iter()
        .map(|z| {
            let mut votes = vec![0usize; to.len()];
            let mut near = vec![0usize; to.len()];
            let mut near_here: Vec<usize> = Vec::new();
            for &p in &z.trace {
                near_here.clear();
                let mut nearest: Option<(f64, usize)> = None;
                for q in tree.locate_within_distance(p, reach2) {
                    let g = q.geom();
                    let d2 = (0..3).map(|a| (g[a] - p[a]).powi(2)).sum::<f64>();
                    if d2 <= near2 {
                        near_here.push(q.data);
                    }
                    if nearest.is_none_or(|(b2, bk)| d2 < b2 || (d2 == b2 && q.data < bk)) {
                        nearest = Some((d2, q.data));
                    }
                }
                if let Some(v) = nearest.and_then(|(_, k)| votes.get_mut(k)) {
                    *v += 1;
                }
                near_here.sort_unstable();
                near_here.dedup();
                for &k in &near_here {
                    if let Some(n) = near.get_mut(k) {
                        *n += 1;
                    }
                }
            }
            // The most votes; ties: the lower index.
            let (k, _) = votes
                .iter()
                .enumerate()
                .filter(|(_, &v)| v > 0)
                .reduce(|a, b| if b.1 > a.1 { b } else { a })?;
            Some((k, 2 * near[k] > z.trace.len()))
        })
        .collect()
}

/// Judge every edge's zone present on either level (see the module docs): its peak
/// utilization's signed change from the base to the refined mesh (relative to the
/// larger), and singular when that exceeds `tolerance`. A zone without a match on
/// the other level cannot be compared: it counts (the safe side). Sorted by kind,
/// then by location.
fn zone_verdicts<'a>(
    coarse: &'a Solution,
    refined: &'a Solution,
    tolerance: f64,
) -> Vec<ZoneVerdict<'a>> {
    let mut kinds: Vec<SingularEdge> = coarse
        .edge_zones
        .iter()
        .chain(&refined.edge_zones)
        .map(|z| z.edge)
        .collect();
    kinds.sort_unstable();
    kinds.dedup();
    let utilization = |z: &EdgeZone| {
        let sf = z.safety_factor.value;
        if sf == f64::INFINITY {
            0.0
        } else {
            1.0 / sf
        }
    };
    // The largest utilization of a set of zones (a NaN never hides: it wins).
    let peak = |zones: &[&EdgeZone]| {
        zones.iter().map(|z| utilization(z)).fold(0.0, |a: f64, u| {
            if a.is_nan() || u.is_nan() {
                f64::NAN
            } else {
                a.max(u)
            }
        })
    };
    let reach = match_reach(coarse, refined);
    let mut verdicts: Vec<ZoneVerdict<'a>> = Vec::new();
    for edge in kinds {
        let of = |s: &'a Solution| -> Vec<&'a EdgeZone> {
            s.edge_zones.iter().filter(|z| z.edge == edge).collect()
        };
        let (cz, rz) = (of(coarse), of(refined));
        let first = verdicts.len();
        for (ci, ri) in match_zones(&cz, &rz, reach) {
            let c: Vec<&EdgeZone> = ci.iter().filter_map(|&i| cz.get(i).copied()).collect();
            let r: Vec<&EdgeZone> = ri.iter().filter_map(|&j| rz.get(j).copied()).collect();
            let growth = if c.is_empty() || r.is_empty() {
                0.0
            } else {
                let (uc, ur) = (peak(&c), peak(&r));
                signed_change(uc, ur, uc.max(ur))
            };
            verdicts.push(ZoneVerdict {
                edge,
                levels: c.into_iter().chain(r).collect(),
                growth,
                // Grows beyond the tolerance (a NaN / non-finite change is +∞).
                singular: growth.is_nan() || growth > tolerance,
            });
        }
        // This kind's edges by location: the lowest first trace point of their zones
        // (stable: equal keys keep the matching order).
        let key = |v: &ZoneVerdict<'a>| {
            v.levels
                .iter()
                .filter_map(|z| z.trace.first())
                .min_by(|a, b| cmp_point(Some(a), Some(b)))
        };
        verdicts[first..].sort_by(|a, b| cmp_point(key(a), key(b)));
    }
    verdicts
}

/// Apply the one-sided gate to two solves of the same problem
/// (`material` supplies the strengths for utilization and the envelope
/// safety factor).
pub fn convergence(
    coarse: &Solution,
    refined: &Solution,
    policy: &ConvergencePolicy,
    material: &Material,
) -> Convergence {
    convergence_scaled(coarse, refined, policy, material, 0.0)
}

/// The utilization the gate normalizes a part's stress changes by: the larger
/// of its von Mises and interlayer utilizations (outside the edge zones) on
/// both levels.
pub(crate) fn governing_utilization(
    coarse: &Solution,
    refined: &Solution,
    material: &Material,
) -> f64 {
    let (s_xy, s_z) = (material.tensile_strength_xy, material.tensile_strength_z);
    [coarse, refined]
        .iter()
        .map(|s| (s.max_von_mises.value / s_xy).max(s.max_interlayer.value / s_z))
        .fold(0.0, f64::max)
}

/// [`convergence`] with the stress changes normalized by at least `floor` (an
/// assembly's governing utilization over all its members, see
/// [`crate::assembly`]: a member stressed far below the governing one cannot
/// trip the gate on noise, as within one part).
pub(crate) fn convergence_scaled(
    coarse: &Solution,
    refined: &Solution,
    policy: &ConvergencePolicy,
    material: &Material,
    floor: f64,
) -> Convergence {
    let (s_xy, s_z) = (material.tensile_strength_xy, material.tensile_strength_z);
    let u_vm = |s: &Solution| s.max_von_mises.value / s_xy;
    let u_il = |s: &Solution| s.max_interlayer.value / s_z;
    let governing = governing_utilization(coarse, refined, material).max(floor);
    let changes = Changes {
        von_mises: signed_change(u_vm(coarse), u_vm(refined), governing),
        interlayer: signed_change(u_il(coarse), u_il(refined), governing),
        deflection: signed_change(
            coarse.max_deflection.value,
            refined.max_deflection.value,
            coarse
                .max_deflection
                .value
                .max(refined.max_deflection.value),
        ),
    };
    let checks = [
        (
            Quantity::MaxVonMises,
            changes.von_mises,
            policy.stress_tolerance,
            (coarse.max_von_mises.value, refined.max_von_mises.value),
            refined.max_von_mises.location,
        ),
        (
            Quantity::MaxInterlayer,
            changes.interlayer,
            policy.stress_tolerance,
            (coarse.max_interlayer.value, refined.max_interlayer.value),
            refined.max_interlayer.location,
        ),
        (
            Quantity::MaxDeflection,
            changes.deflection,
            policy.deflection_tolerance,
            (coarse.max_deflection.value, refined.max_deflection.value),
            refined.max_deflection.location,
        ),
    ];
    for (quantity, change, tolerance, (c, r), location) in checks {
        // Grows beyond the tolerance (or NaN: `change <= tolerance` is false).
        let within = change <= tolerance;
        if !within {
            return Convergence::NonConverged(NonConvergence {
                quantity,
                coarse: c,
                refined: r,
                relative_change: change,
                tolerance,
                location,
            });
        }
    }
    let shrunk = |change: f64, tolerance: f64| change < -tolerance;
    let (lim_vm, lim_il, lim_d) = (
        shrunk(changes.von_mises, policy.stress_tolerance),
        shrunk(changes.interlayer, policy.stress_tolerance),
        shrunk(changes.deflection, policy.deflection_tolerance),
    );
    let bound = if lim_vm || lim_il || lim_d {
        Bound::MeshLimitedUpperBound {
            von_mises: lim_vm,
            interlayer: lim_il,
            deflection: lim_d,
        }
    } else {
        Bound::Settled
    };
    // The envelope outside every zone, then every NON-singular zone's (a settled
    // stress next to an edge counts like any stress), remembering where it came from.
    let mut vm = (envelope(coarse.max_von_mises, refined.max_von_mises), None);
    let mut il = if coarse.max_interlayer.value > refined.max_interlayer.value {
        (coarse.max_interlayer, None)
    } else {
        (refined.max_interlayer, None)
    };
    let verdicts = zone_verdicts(coarse, refined, policy.stress_tolerance);
    for v in &verdicts {
        let at = Some(GoverningEdge {
            edge: v.edge,
            hot_spot: v.singular,
        });
        for z in &v.levels {
            // A settled zone counts with its own peak; a singular one with its
            // hot-spot stress (the outside field extrapolated to the edge).
            let (zvm, zil) = if v.singular {
                (z.hot_spot_von_mises, z.hot_spot_interlayer)
            } else {
                (Some(z.max_von_mises), Some(z.max_interlayer))
            };
            if let Some(e) = zvm.filter(|e| e.value > vm.0.value) {
                vm = (e, at);
            }
            if let Some(p) = zil.filter(|p| p.value > il.0.value) {
                il = (p, at);
            }
        }
    }
    let ((max_von_mises, vm_edge), (max_interlayer, il_edge)) = (vm, il);
    let safety_factor = envelope_safety_factor(&max_von_mises, &max_interlayer, s_xy, s_z);
    let governing_edge = match safety_factor.direction {
        StressDirection::InPlane => vm_edge,
        _ => il_edge,
    };
    // The singular zones whose peak would imply a lower safety factor: listed.
    let edge_peaks = verdicts
        .iter()
        .filter(|v| v.singular)
        .filter_map(|v| {
            let lowest = v.levels.iter().map(|z| z.safety_factor).reduce(|a, b| {
                if b.value <= a.value {
                    b
                } else {
                    a
                }
            })?;
            // A NaN never hides: it is listed.
            (lowest.value.is_nan() || lowest.value < safety_factor.value).then_some(EdgePeak {
                edge: v.edge,
                safety_factor: lowest,
                growth: v.growth,
            })
        })
        .collect();
    Convergence::Converged(Box::new(Reported {
        max_von_mises,
        max_interlayer,
        max_layer_normal: envelope(coarse.max_layer_normal, refined.max_layer_normal),
        max_layer_shear: envelope(coarse.max_layer_shear, refined.max_layer_shear),
        governing_edge,
        edge_peaks,
        safety_factor,
        max_deflection: envelope(coarse.max_deflection, refined.max_deflection),
        bound,
        changes,
    }))
}

/// `min(S_xy / σ_vm, S_z / σ_il)` from envelope stresses. Strengths are not
/// zone-scaled (strain equivalence, see [`crate::material`]), so this equals
/// the per-node minimum.
fn envelope_safety_factor(vm: &Extremum, il: &LayerPeak, s_xy: f64, s_z: f64) -> SafetyFactor {
    let sf_vm = if vm.value > 0.0 {
        s_xy / vm.value
    } else {
        f64::INFINITY
    };
    let sf_il = if il.value > 0.0 {
        s_z / il.value
    } else {
        f64::INFINITY
    };
    if sf_il < sf_vm {
        SafetyFactor {
            value: sf_il,
            location: il.location,
            zone: il.zone,
            direction: il.mode(),
            stress: il.value,
            strength: s_z,
        }
    } else {
        SafetyFactor {
            value: sf_vm,
            location: vm.location,
            zone: vm.zone.unwrap_or(Zone::Shell),
            direction: StressDirection::InPlane,
            stress: vm.value,
            strength: s_xy,
        }
    }
}

/// Validate analysis settings (the convergence policy, the curvature refinement, the
/// mesh options at the base level, the exclusion distance).
pub(crate) fn check_settings(settings: &Settings) -> Result<(), FemError> {
    check_policy(&settings.convergence)?;
    settings.curvature.check()?;
    crate::mesh::check_options(&crate::mesh::MeshOptions {
        size: settings.mesh_size,
        local: settings.local_sizes.clone(),
        curvature: settings.curvature.at(settings.mesh_size, 1.0),
        element_cap: settings.limits.element_cap,
        timeout: settings.limits.timeout,
    })?;
    if let FixtureExclusion::Distance(d) = settings.exclusion {
        if !(d.is_finite() && d >= 0.0) {
            return Err(FemError::invalid(format!(
                "fixture exclusion distance must be ≥ 0 mm, got {d}"
            )));
        }
    }
    Ok(())
}

fn check_policy(p: &ConvergencePolicy) -> Result<(), FemError> {
    if !(p.refinement.is_finite() && p.refinement > 0.0 && p.refinement < 1.0) {
        return Err(FemError::invalid(format!(
            "convergence refinement must be in (0, 1), got {}",
            p.refinement
        )));
    }
    for (name, t) in [
        ("stress", p.stress_tolerance),
        ("deflection", p.deflection_tolerance),
    ] {
        if !(t.is_finite() && t > 0.0) {
            return Err(FemError::invalid(format!(
                "{name} tolerance must be > 0, got {t}"
            )));
        }
    }
    Ok(())
}

/// Runs analyses: owns the toolchain, the scratch-directory policy and the
/// optional result cache.
#[derive(Debug, Clone)]
pub struct Engine {
    pub(crate) tools: Toolchain,
    pub(crate) work_root: Option<PathBuf>,
    pub(crate) keep_work_dirs: bool,
    pub(crate) cache: Option<ResultCache>,
    pub(crate) cache_fields: bool,
}

impl Engine {
    /// An engine using `tools`, scratch directories under the system temp
    /// dir (removed afterwards), and no cache.
    pub fn new(tools: Toolchain) -> Engine {
        Engine {
            tools,
            work_root: None,
            keep_work_dirs: false,
            cache: None,
            cache_fields: false,
        }
    }

    /// Put scratch directories (one per analysis, `datum-fem-*`) under `dir`.
    pub fn with_work_root(mut self, dir: impl Into<PathBuf>) -> Engine {
        self.work_root = Some(dir.into());
        self
    }

    /// Keep scratch directories (Gmsh inputs, outputs and logs) for
    /// debugging instead of deleting them.
    pub fn keep_work_dirs(mut self, keep: bool) -> Engine {
        self.keep_work_dirs = keep;
        self
    }

    /// Look results up in / store them to `cache`.
    pub fn with_cache(mut self, cache: ResultCache) -> Engine {
        self.cache = Some(cache);
        self
    }

    /// Need the refined level's nodal fields (e.g. for a VTU export) even on a
    /// cache hit: entries are then stored with them, and a compact entry
    /// (numbers only — the default) counts as a miss. Off by default: compact
    /// entries are small.
    pub fn cache_fields(mut self, keep: bool) -> Engine {
        self.cache_fields = keep;
        self
    }

    /// The toolchain in use.
    pub fn tools(&self) -> &Toolchain {
        &self.tools
    }

    pub(crate) fn scratch(&self) -> Result<Scratch, FemError> {
        let root = self.work_root.clone().unwrap_or_else(std::env::temp_dir);
        std::fs::create_dir_all(&root)
            .map_err(|e| FemError::io(format!("create {}", root.display()), e))?;
        let dir = tempfile::Builder::new()
            .prefix("datum-fem-")
            .tempdir_in(&root)
            .map_err(|e| FemError::io(format!("create a scratch dir in {}", root.display()), e))?;
        Ok(Scratch {
            dir: Some(dir),
            keep: self.keep_work_dirs,
        })
    }

    /// Solve once at mesh size `h` (no convergence gate; the default
    /// [`CurvatureRefinement`] at `h`). The numbers of a single solve are NOT
    /// a measurement on their own: use [`Engine::analyze`] for obligations.
    /// Useful for diagnostics and VTU output at a chosen size.
    pub fn solve(
        &self,
        problem: &Problem<'_>,
        h: f64,
        exclusion: FixtureExclusion,
        limits: &Limits,
    ) -> Result<Solution, FemError> {
        self.solve_with(problem, h, exclusion, limits, &mut NoClassifier)
    }

    /// [`Engine::solve`] with a [`FacetClassifier`] answering the case's
    /// [`crate::FacetSelector::External`] selectors.
    pub fn solve_with(
        &self,
        problem: &Problem<'_>,
        h: f64,
        exclusion: FixtureExclusion,
        limits: &Limits,
        classifier: &mut dyn FacetClassifier,
    ) -> Result<Solution, FemError> {
        let scratch = self.scratch()?;
        let level = Level {
            h,
            local: Vec::new(),
            curvature: CurvatureRefinement::default().at(h, 1.0),
            work_dir: scratch.path().join("solve"),
        };
        solve_level(
            problem,
            h,
            || level.mesh(&self.tools, problem.geometry, limits),
            exclusion.distance(h),
            limits.timeout,
            classifier,
        )
    }

    /// Solve at `settings.mesh_size` and at the refined size and apply the
    /// convergence gate. With a cache configured, an identical earlier
    /// request returns the stored analysis (`from_cache = true`, identical
    /// numbers).
    ///
    /// Errors: every [`FemError`] variant; a non-converged analysis is NOT an
    /// error (it is `Ok` with [`Convergence::NonConverged`]). A case with a
    /// [`crate::FacetSelector::External`] selector needs
    /// [`Engine::analyze_with`] ([`FemError::SelectorFailed`] here).
    pub fn analyze(
        &self,
        problem: &Problem<'_>,
        settings: &Settings,
    ) -> Result<Analysis, FemError> {
        self.analyze_with(problem, settings, &mut NoClassifier)
    }

    /// [`Engine::analyze`] with a [`FacetClassifier`] answering the case's
    /// [`crate::FacetSelector::External`] selectors (called once per such
    /// selector and mesh level; not called on a cache hit — the selector
    /// keys are part of the cache key).
    pub fn analyze_with(
        &self,
        problem: &Problem<'_>,
        settings: &Settings,
        classifier: &mut dyn FacetClassifier,
    ) -> Result<Analysis, FemError> {
        check_settings(settings)?;
        let key = self
            .cache
            .as_ref()
            .map(|_| crate::cache::cache_key(problem, settings, &self.tools));
        if let (Some(cache), Some(key)) = (&self.cache, &key) {
            if let Some(hit) = cache.load(key) {
                if !self.cache_fields || hit.refined.has_field() {
                    return Ok(hit);
                }
            }
        }
        let before = datum_cudss::usage();
        let start = Instant::now();
        let scratch = self.scratch()?;
        let h = settings.mesh_size;
        let excl = settings.exclusion.distance(h);
        let limits = &settings.limits;
        let level = |name: &str, factor: f64| {
            let h = h * factor;
            Level {
                h,
                local: settings
                    .local_sizes
                    .iter()
                    .map(|l| LocalSize {
                        size: l.size * factor,
                        ..*l
                    })
                    .collect(),
                curvature: settings.curvature.at(h, factor),
                work_dir: scratch.path().join(name),
            }
        };
        let r = settings.convergence.refinement;
        let (base, fine) = (level("h0", 1.0), level("h1", r));
        // Gmsh uses one thread, so the refined mesh is made while the base level is solved.
        let (coarse, fine_mesh) = meanwhile(
            || fine.mesh(&self.tools, problem.geometry, limits),
            || {
                solve_level(
                    problem,
                    h,
                    || base.mesh(&self.tools, problem.geometry, limits),
                    excl,
                    limits.timeout,
                    classifier,
                )
            },
        )?;
        let refined = solve_level(
            problem,
            h * r,
            || fine_mesh,
            excl,
            limits.timeout,
            classifier,
        )?;
        let convergence = convergence(&coarse, &refined, &settings.convergence, problem.material);
        let work = datum_cudss::usage().since(before);
        let mut analysis = Analysis {
            case: problem.case.name.clone(),
            convergence,
            coarse,
            refined,
            gmsh_version: self.tools.gmsh.version.clone(),
            solver_version: self.tools.solver_version.clone(),
            solver_work: crate::tools::describe_work(work),
            elapsed: start.elapsed(),
            from_cache: false,
            cache_warning: None,
        };
        // Best effort: a cache that cannot be written never costs the result.
        if work.fallbacks > 0 {
            analysis.solver_version.push_str(" (CPU fallback)");
            return Ok(analysis);
        }
        if let (Some(cache), Some(key)) = (&self.cache, &key) {
            if let Err(e) = cache.store(key, &analysis, self.cache_fields) {
                analysis.cache_warning = Some(e.to_string());
            }
        }
        Ok(analysis)
    }
}

/// Run `ahead` on a thread of its own during `first`: the result of `first` and whatever
/// `ahead` came to. When `first` fails, `ahead` is cancelled and its error returned at once.
fn meanwhile<A: Send, B>(
    ahead: impl FnOnce() -> A + Send,
    first: impl FnOnce() -> Result<B, FemError>,
) -> Result<(B, A), FemError> {
    let stop = Progress::new();
    std::thread::scope(|scope| {
        let token = stop.clone();
        let ahead = std::thread::Builder::new()
            .name("fem-mesh".into())
            .spawn_scoped(scope, move || progress::scoped(Some(token), ahead))
            .map_err(|e| FemError::io("start the thread of the refined mesh", e))?;
        let first = first().inspect_err(|_| stop.cancel())?;
        let ahead = ahead
            .join()
            .unwrap_or_else(|panic| std::panic::resume_unwind(panic));
        Ok((first, ahead))
    })
}

/// A scratch directory that is deleted on drop unless `keep`.
pub(crate) struct Scratch {
    dir: Option<tempfile::TempDir>,
    keep: bool,
}

impl Scratch {
    pub(crate) fn path(&self) -> &Path {
        match &self.dir {
            Some(d) => d.path(),
            None => Path::new("."),
        }
    }
}

impl Drop for Scratch {
    fn drop(&mut self) {
        if self.keep {
            if let Some(d) = self.dir.take() {
                let _ = d.keep();
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh::TetMesh;
    use crate::solve::{Field, Timings};

    const S_XY: f64 = 50.0;
    const S_Z: f64 = 30.0;

    fn material() -> Material {
        Material {
            name: "test".into(),
            youngs_modulus: 3500.0,
            poisson_ratio: 0.35,
            tensile_strength_xy: S_XY,
            tensile_strength_z: S_Z,
        }
    }

    fn ext(value: f64, x: f64) -> Extremum {
        Extremum {
            value,
            location: [x, 0.0, 0.0],
            zone: Some(Zone::Shell),
        }
    }

    /// An interlayer peak of pure layer-normal tension `value`.
    fn layer(value: f64, x: f64) -> LayerPeak {
        LayerPeak {
            value,
            normal: value,
            shear: 0.0,
            location: [x, 0.0, 0.0],
            zone: Zone::Shell,
        }
    }

    /// A solution with only the headline values set; `x` tags locations.
    fn sol(vm: f64, il: f64, defl: f64, x: f64) -> Solution {
        let zero = Duration::ZERO;
        Solution {
            mesh_size: 1.0,
            nodes: 0,
            elements: 0,
            shell_elements: 0,
            infill_elements: 0,
            mixed_elements: 0,
            exclusion_distance: 0.0,
            excluded_nodes: 0,
            max_von_mises: ext(vm, x),
            max_interlayer: layer(il, x),
            max_layer_normal: ext(il, x),
            max_layer_shear: ext(0.0, x),
            safety_factor: envelope_safety_factor(&ext(vm, x), &layer(il, x), S_XY, S_Z),
            edge_zones: Vec::new(),
            max_deflection: Extremum {
                value: defl,
                location: [x, 1.0, 0.0],
                zone: None,
            },
            fixtures: Vec::new(),
            forces: Vec::new(),
            timings: Timings {
                mesh: zero,
                setup: zero,
                solve: zero,
                post: zero,
            },
            field: Field {
                mesh: TetMesh {
                    nodes: Vec::new(),
                    elements: Vec::new(),
                },
                shell_level: Vec::new(),
                zones: Vec::new(),
                displacement: Vec::new(),
                stress: Vec::new(),
                von_mises: Vec::new(),
                layer_normal: Vec::new(),
                layer_shear: Vec::new(),
                interlayer: Vec::new(),
                safety_factor: Vec::new(),
                excluded: Vec::new(),
            },
        }
    }

    fn gate(c: &Solution, r: &Solution) -> Convergence {
        convergence(c, r, &ConvergencePolicy::default(), &material())
    }

    // Value: protects=a defect found on the base level is reported at once, not after the
    // refined mesh that is made meanwhile, and leaves no Gmsh process behind; fails_when=the
    // refined mesh is not cancelled (the error waits for it) or its own failure hides the
    // base level's; no_claim=the time saved when both levels succeed.
    #[cfg(unix)]
    #[test]
    fn a_failing_base_level_stops_the_refined_mesh() {
        use crate::process::run_bounded;
        use crate::Stage;
        let dir = tempfile::tempdir().unwrap();
        let sleep = || {
            let mut cmd = std::process::Command::new("sleep");
            cmd.arg("60");
            run_bounded(
                cmd,
                dir.path(),
                "sleep",
                Stage::Mesh,
                Duration::from_secs(90),
            )
            .map_err(FemError::from)
        };
        let start = Instant::now();
        let failed: Result<((), _), _> =
            meanwhile(sleep, || Err(FemError::invalid("the base level")));
        assert_eq!(failed.unwrap_err(), FemError::invalid("the base level"));
        assert!(start.elapsed() < Duration::from_secs(30));

        let (first, ahead) = meanwhile(|| 7, || Ok("base")).unwrap();
        assert_eq!((first, ahead), ("base", 7));
    }

    #[test]
    fn settled_reports_the_larger_value() {
        let Convergence::Converged(rep) =
            gate(&sol(10.0, 1.0, 1.0, 0.0), &sol(10.5, 1.0, 1.02, 1.0))
        else {
            panic!("expected converged");
        };
        assert_eq!(rep.bound, Bound::Settled);
        assert_eq!(rep.max_von_mises.value, 10.5);
        assert_eq!(rep.max_von_mises.location[0], 1.0);
        assert_eq!(rep.max_deflection.value, 1.02);
        assert_eq!(rep.safety_factor.value, S_XY / 10.5);
        assert!(rep.edge_peaks.is_empty() && rep.governing_edge.is_none());
        assert!(rep.changes.von_mises > 0.0 && rep.changes.von_mises < 0.1);
    }

    #[test]
    fn shrinking_stress_is_a_mesh_limited_upper_bound() {
        // −20 %: the coarse (larger) value is reported and flagged.
        let Convergence::Converged(rep) = gate(&sol(10.0, 1.0, 1.0, 0.0), &sol(8.0, 1.0, 1.0, 1.0))
        else {
            panic!("a shrinking stress is accepted conservatively");
        };
        assert_eq!(
            rep.bound,
            Bound::MeshLimitedUpperBound {
                von_mises: true,
                interlayer: false,
                deflection: false
            }
        );
        assert_eq!(rep.max_von_mises.value, 10.0);
        assert_eq!(rep.max_von_mises.location[0], 0.0);
        // The safety factor comes from the envelope (unsafe side never reported).
        assert_eq!(rep.safety_factor.value, S_XY / 10.0);
        assert_eq!(rep.safety_factor.direction, StressDirection::InPlane);
    }

    #[test]
    fn growing_stress_is_non_converged() {
        // +20 % (normalized by the larger utilization: 2/12 = 16.7 %).
        let Convergence::NonConverged(nc) =
            gate(&sol(10.0, 1.0, 1.0, 0.0), &sol(12.0, 1.0, 1.0, 7.0))
        else {
            panic!("a growing stress must be refused");
        };
        assert_eq!(nc.quantity, Quantity::MaxVonMises);
        assert_eq!((nc.coarse, nc.refined), (10.0, 12.0));
        assert!(nc.relative_change > nc.tolerance);
        assert_eq!(nc.location[0], 7.0);
    }

    #[test]
    fn interlayer_noise_far_below_the_governing_stress_is_ignored() {
        // von Mises utilization 20/50 = 0.4; interlayer 0.2 → 1.0 MPa is a
        // utilization change of 0.027 / 0.4 = 6.7 %.
        let Convergence::Converged(rep) =
            gate(&sol(20.0, 0.2, 1.0, 0.0), &sol(20.0, 1.0, 1.0, 1.0))
        else {
            panic!("noise must not refuse");
        };
        assert_eq!(rep.bound, Bound::Settled);
        assert_eq!(rep.max_interlayer.value, 1.0);
    }

    #[test]
    fn governing_interlayer_growth_is_non_converged() {
        // Interlayer governs (13/30 > 12/50) and grows 30 %.
        let Convergence::NonConverged(nc) =
            gate(&sol(12.0, 10.0, 1.0, 0.0), &sol(12.0, 13.0, 1.0, 1.0))
        else {
            panic!("a growing governing interlayer stress must be refused");
        };
        assert_eq!(nc.quantity, Quantity::MaxInterlayer);
    }

    #[test]
    fn interlayer_governs_the_envelope_safety_factor() {
        let Convergence::Converged(rep) =
            gate(&sol(12.0, 12.0, 1.0, 0.0), &sol(12.0, 11.5, 1.0, 1.0))
        else {
            panic!("expected converged");
        };
        assert_eq!(rep.safety_factor.direction, StressDirection::LayerNormal);
        assert_eq!(rep.safety_factor.value, S_Z / 12.0);
        assert_eq!(rep.safety_factor.strength, S_Z);
        assert_eq!(rep.safety_factor.location[0], 0.0);
        // A shear-dominated interlayer peak reports the shear mode.
        let mut c = sol(12.0, 12.0, 1.0, 0.0);
        c.max_interlayer = LayerPeak {
            value: 12.0,
            normal: 0.0,
            shear: 12.0 / 3f64.sqrt(),
            location: [0.0; 3],
            zone: Zone::Shell,
        };
        let Convergence::Converged(rep) = gate(&c, &sol(12.0, 11.5, 1.0, 1.0)) else {
            panic!("expected converged");
        };
        assert_eq!(rep.safety_factor.direction, StressDirection::LayerShear);
    }

    /// Points every 0.5 mm along a 4 mm edge parallel to z from `at`.
    fn edge_at(at: Vec3) -> Vec<Vec3> {
        (0..=8)
            .map(|k| [at[0], at[1], at[2] + 0.5 * f64::from(k)])
            .collect()
    }

    /// An edge zone of `kind` whose peak is pure von Mises `stress` at `x`, its edge
    /// through `(x, 0, 0)` along z.
    fn zone(kind: SingularEdge, stress: f64, x: f64) -> EdgeZone {
        EdgeZone {
            edge: kind,
            trace: edge_at([x, 0.0, 0.0]),
            nodes: 10,
            max_von_mises: ext(stress, x),
            max_interlayer: layer(0.5, x),
            safety_factor: SafetyFactor {
                value: S_XY / stress,
                location: [x, 0.0, 0.0],
                zone: Zone::Shell,
                direction: StressDirection::InPlane,
                stress,
                strength: S_XY,
            },
            hot_spot_von_mises: None,
            hot_spot_interlayer: None,
        }
    }

    /// [`zone`] with a hot-spot von Mises stress `hot` (at `x + 1`).
    fn zone_hot(kind: SingularEdge, stress: f64, x: f64, hot: f64) -> EdgeZone {
        EdgeZone {
            hot_spot_von_mises: Some(ext(hot, x + 1.0)),
            hot_spot_interlayer: Some(layer(0.5, x + 1.0)),
            ..zone(kind, stress, x)
        }
    }

    #[test]
    fn a_growing_edge_peak_is_listed_not_the_safety_factor() {
        // Away from the edges the part peaks at 10 → 10.2 MPa (settled); a tie rim
        // reads 13 MPa on the base mesh and 16 MPa on the refined one: +18.75 % of
        // its utilization, beyond the 10 % tolerance — singular. Its hot-spot
        // stress (the outside field extrapolated to the edge) is 9.8 / 9.9 MPa. The
        // safety factor is the one away from the peak, S/10.2; the peak is listed
        // with the LOWER of the two levels' implied safety factors (the refined
        // 16 MPa), its location, kind and growth.
        let mut c = sol(10.0, 1.0, 1.0, 0.0);
        c.edge_zones = vec![zone_hot(SingularEdge::JointRim, 13.0, -1.0, 9.8)];
        let mut r = sol(10.2, 1.0, 1.0, 1.0);
        r.edge_zones = vec![zone_hot(SingularEdge::JointRim, 16.0, -2.0, 9.9)];
        let Convergence::Converged(rep) = gate(&c, &r) else {
            panic!("expected converged");
        };
        assert_eq!(rep.bound, Bound::Settled);
        assert_eq!(rep.max_von_mises.value, 10.2);
        assert_eq!(rep.safety_factor.value, S_XY / 10.2);
        assert_eq!(rep.governing_edge, None);
        let [peak] = rep.edge_peaks.as_slice() else {
            panic!("one edge peak: {:?}", rep.edge_peaks);
        };
        assert_eq!(peak.edge, SingularEdge::JointRim);
        assert_eq!(peak.safety_factor.value, S_XY / 16.0);
        assert_eq!(peak.safety_factor.location[0], -2.0);
        assert!((peak.growth - 3.0 / 16.0).abs() < 1e-12, "{}", peak.growth);
        // A growing zone that stays below the governing stress is no edge peak.
        let mut c2 = sol(10.0, 1.0, 1.0, 0.0);
        c2.edge_zones = vec![zone(SingularEdge::ReentrantCorner, 4.0, -1.0)];
        let mut r2 = sol(10.2, 1.0, 1.0, 1.0);
        r2.edge_zones = vec![zone(SingularEdge::ReentrantCorner, 6.0, -1.0)];
        let Convergence::Converged(rep) = gate(&c2, &r2) else {
            panic!("expected converged");
        };
        assert_eq!(rep.max_von_mises.value, 10.2);
        assert!(rep.edge_peaks.is_empty());
    }

    #[test]
    fn a_singular_zones_hot_spot_stress_counts() {
        // A clamped cantilever's root at a fine mesh: the rim zone's peak grows
        // 12.6 → 15.9 MPa (singular), the stress one mesh size away is 10.4 MPa,
        // and the field extrapolated back to the edge (the hot spot) is 11.9 MPa:
        // the root bending stress governs (flagged as a hot spot), the singular
        // 15.9 MPa is listed.
        let mut c = sol(10.3, 1.0, 1.0, 2.0);
        c.edge_zones = vec![zone_hot(SingularEdge::FixtureRim, 12.6, 0.0, 11.8)];
        let mut r = sol(10.4, 1.0, 1.0, 2.0);
        r.edge_zones = vec![zone_hot(SingularEdge::FixtureRim, 15.9, 0.0, 11.9)];
        let Convergence::Converged(rep) = gate(&c, &r) else {
            panic!("expected converged");
        };
        assert_eq!(rep.max_von_mises.value, 11.9);
        assert_eq!(rep.safety_factor.value, S_XY / 11.9);
        assert_eq!(
            rep.governing_edge,
            Some(GoverningEdge {
                edge: SingularEdge::FixtureRim,
                hot_spot: true
            })
        );
        assert_eq!(rep.edge_peaks.len(), 1);
        assert_eq!(rep.edge_peaks[0].safety_factor.value, S_XY / 15.9);
    }

    #[test]
    fn a_settled_edge_zone_counts_in_the_safety_factor() {
        // A cantilever's root: the clamp rim's zone reads 12.45 → 12.55 MPa (+0.8 %,
        // settled), the stress one mesh size away 9.4 MPa. The rim's value is the
        // root bending stress, not a singularity: it governs, flagged.
        let mut c = sol(9.4, 1.0, 1.0, 5.0);
        c.edge_zones = vec![zone(SingularEdge::FixtureRim, 12.45, 0.0)];
        let mut r = sol(9.41, 1.0, 1.0, 5.0);
        r.edge_zones = vec![zone(SingularEdge::FixtureRim, 12.55, 0.1)];
        let Convergence::Converged(rep) = gate(&c, &r) else {
            panic!("expected converged");
        };
        assert_eq!(rep.max_von_mises.value, 12.55);
        assert_eq!(rep.max_von_mises.location[0], 0.1);
        assert_eq!(rep.safety_factor.value, S_XY / 12.55);
        assert_eq!(
            rep.governing_edge,
            Some(GoverningEdge {
                edge: SingularEdge::FixtureRim,
                hot_spot: false
            })
        );
        assert!(rep.edge_peaks.is_empty());
        // A zone on one level only cannot be compared: it counts (safe side).
        let mut c3 = sol(9.4, 1.0, 1.0, 5.0);
        c3.edge_zones = vec![zone(SingularEdge::ReentrantCorner, 20.0, 3.0)];
        let Convergence::Converged(rep) = gate(&c3, &sol(9.41, 1.0, 1.0, 5.0)) else {
            panic!("expected converged");
        };
        assert_eq!(rep.safety_factor.value, S_XY / 20.0);
        assert_eq!(
            rep.governing_edge,
            Some(GoverningEdge {
                edge: SingularEdge::ReentrantCorner,
                hot_spot: false
            })
        );
    }

    #[test]
    fn each_kind_of_edge_is_judged_on_its_own() {
        // A settled clamp-rim stress (12 MPa) and a growing re-entrant corner (14 →
        // 20 MPa) on one part: the corner is singular (listed), the rim counts.
        let mut c = sol(8.0, 1.0, 1.0, 5.0);
        c.edge_zones = vec![
            zone(SingularEdge::FixtureRim, 12.0, 0.0),
            zone(SingularEdge::ReentrantCorner, 14.0, 9.0),
        ];
        let mut r = sol(8.1, 1.0, 1.0, 5.0);
        r.edge_zones = vec![
            zone(SingularEdge::FixtureRim, 12.1, 0.0),
            zone(SingularEdge::ReentrantCorner, 20.0, 9.0),
        ];
        let Convergence::Converged(rep) = gate(&c, &r) else {
            panic!("expected converged");
        };
        assert_eq!(rep.safety_factor.value, S_XY / 12.1);
        assert_eq!(
            rep.governing_edge,
            Some(GoverningEdge {
                edge: SingularEdge::FixtureRim,
                hot_spot: false
            })
        );
        assert_eq!(rep.edge_peaks.len(), 1);
        assert_eq!(rep.edge_peaks[0].edge, SingularEdge::ReentrantCorner);
        assert_eq!(rep.edge_peaks[0].safety_factor.value, S_XY / 20.0);
    }

    #[test]
    fn two_corners_of_a_kind_are_judged_each_on_its_own() {
        // Review finding (a): two sharp re-entrant corners 50 mm apart on one part.
        // Corner A carries a real stress that SETTLES (40 → 40.4 MPa); corner B's peak
        // GROWS (5 → 70 MPa: singular). A's peak counts — SF 50 / 40.4 = 1.24, not
        // the hot spot's 2.4 — and B's is the one listed edge peak.
        let mut c = sol(10.0, 1.0, 1.0, 25.0);
        c.edge_zones = vec![
            zone_hot(SingularEdge::ReentrantCorner, 40.0, 0.0, 20.0),
            zone_hot(SingularEdge::ReentrantCorner, 5.0, 50.0, 8.0),
        ];
        let mut r = sol(10.1, 1.0, 1.0, 25.0);
        r.edge_zones = vec![
            zone_hot(SingularEdge::ReentrantCorner, 40.4, 0.0, 20.5),
            zone_hot(SingularEdge::ReentrantCorner, 70.0, 50.0, 8.2),
        ];
        let Convergence::Converged(rep) = gate(&c, &r) else {
            panic!("expected converged");
        };
        assert_eq!(rep.max_von_mises.value, 40.4);
        assert_eq!(rep.safety_factor.value, S_XY / 40.4);
        assert_eq!(
            rep.governing_edge,
            Some(GoverningEdge {
                edge: SingularEdge::ReentrantCorner,
                hot_spot: false
            })
        );
        let [peak] = rep.edge_peaks.as_slice() else {
            panic!("corner B's peak alone is listed: {:?}", rep.edge_peaks);
        };
        assert_eq!(peak.safety_factor.value, S_XY / 70.0);
        assert_eq!(peak.safety_factor.location[0], 50.0);
        assert!((peak.growth - 65.0 / 70.0).abs() < 1e-12, "{}", peak.growth);
        // The order of the zones on a level changes nothing.
        c.edge_zones.reverse();
        let Convergence::Converged(again) = gate(&c, &r) else {
            panic!("expected converged");
        };
        assert_eq!(again, rep);
    }

    #[test]
    fn a_singular_clamp_edge_never_replaces_a_settled_stress_at_another_fixture() {
        // Review finding (b): two fixtures 60 mm apart. Fixture A's clamp edge grows
        // 18 → 24 MPa (singular; its hot spot 10 MPa); next to fixture B a real 20 MPa
        // settles (20 → 20.1). B's 20.1 MPa counts — not a 12 MPa hot spot — and A's
        // singular peak is listed (it implies 50 / 24 = 2.08 < 50 / 20.1).
        let mut c = sol(8.0, 1.0, 1.0, 30.0);
        c.edge_zones = vec![
            zone_hot(SingularEdge::FixtureRim, 18.0, 0.0, 10.0),
            zone_hot(SingularEdge::FixtureRim, 20.0, 60.0, 12.0),
        ];
        let mut r = sol(8.1, 1.0, 1.0, 30.0);
        r.edge_zones = vec![
            zone_hot(SingularEdge::FixtureRim, 24.0, 0.0, 10.2),
            zone_hot(SingularEdge::FixtureRim, 20.1, 60.0, 12.1),
        ];
        let Convergence::Converged(rep) = gate(&c, &r) else {
            panic!("expected converged");
        };
        assert_eq!(rep.safety_factor.value, S_XY / 20.1);
        assert_eq!(rep.safety_factor.location[0], 60.0);
        assert_eq!(
            rep.governing_edge,
            Some(GoverningEdge {
                edge: SingularEdge::FixtureRim,
                hot_spot: false
            })
        );
        let [peak] = rep.edge_peaks.as_slice() else {
            panic!("fixture A's peak alone is listed: {:?}", rep.edge_peaks);
        };
        assert_eq!(peak.safety_factor.value, S_XY / 24.0);
        assert_eq!(peak.safety_factor.location[0], 0.0);
    }

    #[test]
    fn an_edge_found_in_pieces_matches_one_piece_and_an_unmatched_zone_counts() {
        // One corner edge found in two pieces on the base mesh (z 0–4 and 4.5–8.5) and
        // whole on the refined one. The whole edge and the first piece are each other's
        // best match (a vote tie goes to the lower index): one edge, its peak grows
        // 12 → 20 MPa (singular), listed once, the hot spot standing in. The second
        // piece is not the whole edge's best match: it stays unmatched and its own
        // 11 MPa counts (the conservative side) — it governs.
        let piece = |stress: f64, z0: f64| EdgeZone {
            trace: edge_at([0.0, 0.0, z0]),
            ..zone_hot(SingularEdge::ReentrantCorner, stress, 0.0, 9.0)
        };
        let whole = EdgeZone {
            trace: (0..=17).map(|k| [0.0, 0.0, 0.5 * f64::from(k)]).collect(),
            ..zone_hot(SingularEdge::ReentrantCorner, 20.0, 0.0, 9.1)
        };
        let mut c = sol(8.0, 1.0, 1.0, 30.0);
        c.edge_zones = vec![piece(12.0, 0.0), piece(11.0, 4.5)];
        let mut r = sol(8.1, 1.0, 1.0, 30.0);
        r.edge_zones = vec![whole.clone()];
        let Convergence::Converged(rep) = gate(&c, &r) else {
            panic!("expected converged");
        };
        assert_eq!(rep.max_von_mises.value, 11.0);
        assert_eq!(
            rep.governing_edge,
            Some(GoverningEdge {
                edge: SingularEdge::ReentrantCorner,
                hot_spot: false
            })
        );
        let [peak] = rep.edge_peaks.as_slice() else {
            panic!("one edge, one peak: {:?}", rep.edge_peaks);
        };
        assert_eq!(peak.safety_factor.value, S_XY / 20.0);
        assert!((peak.growth - 8.0 / 20.0).abs() < 1e-12, "{}", peak.growth);
        // A zone on the refined level only (its edge 30 mm away) has nothing to be
        // compared with: its 15 MPa counts, whatever the other edge does.
        let mut r2 = r.clone();
        r2.edge_zones
            .push(zone(SingularEdge::ReentrantCorner, 15.0, 30.0));
        let Convergence::Converged(rep) = gate(&c, &r2) else {
            panic!("expected converged");
        };
        assert_eq!(rep.safety_factor.value, S_XY / 15.0);
        assert_eq!(rep.safety_factor.location[0], 30.0);
        assert_eq!(rep.edge_peaks.len(), 1);
        // Zones without a trace are never matched: both peaks count (the safe side).
        let mut c3 = c.clone();
        c3.edge_zones = vec![EdgeZone {
            trace: Vec::new(),
            ..piece(12.0, 0.0)
        }];
        let mut r3 = r.clone();
        r3.edge_zones = vec![EdgeZone {
            trace: Vec::new(),
            ..whole
        }];
        let Convergence::Converged(rep) = gate(&c3, &r3) else {
            panic!("expected converged");
        };
        assert_eq!(rep.safety_factor.value, S_XY / 20.0);
        assert!(rep.edge_peaks.is_empty());
    }

    // Value: protects=a settled real peak at an edge is never judged with another
    // edge's zone; fails_when=every zone is unioned with the zone it votes for, so a
    // zone found on the refined mesh only 1.5 h from a settled corner joins the corner's
    // group, the group's peak "grows" 40 -> 70 MPa and the corner's settled 40.4 MPa is
    // replaced by its 20.5 MPa hot spot (SF 2.44 instead of at most 1.24); why_new=fix
    // review of the per-edge zones; seam=match_zones <-> zone_verdicts; no_claim=the
    // solver's zone values (they are set here).
    #[test]
    fn a_zone_on_one_level_only_never_makes_a_settled_corner_singular() {
        // Corner A: 40 -> 40.4 MPa (settled). Zone X on the refined mesh only, 1.5 h
        // (h = 1 mm) from A, at 70 MPa.
        let mut c = sol(10.0, 1.0, 1.0, 25.0);
        c.edge_zones = vec![zone_hot(SingularEdge::ReentrantCorner, 40.0, 0.0, 20.0)];
        let mut r = sol(10.1, 1.0, 1.0, 25.0);
        r.edge_zones = vec![
            zone_hot(SingularEdge::ReentrantCorner, 40.4, 0.0, 20.5),
            zone_hot(SingularEdge::ReentrantCorner, 70.0, 1.5, 8.2),
        ];
        // A's two levels are one edge, judged settled: its own peaks count.
        let verdicts = zone_verdicts(&c, &r, ConvergencePolicy::default().stress_tolerance);
        assert_eq!(verdicts.len(), 2, "A and X are separate edges");
        let a = verdicts
            .iter()
            .find(|v| v.levels.len() == 2)
            .expect("A matched across the levels");
        assert!(!a.singular, "A settles: growth {}", a.growth);
        let a_peaks: Vec<f64> = a.levels.iter().map(|z| z.max_von_mises.value).collect();
        assert_eq!(a_peaks, [40.0, 40.4]);
        let x = verdicts
            .iter()
            .find(|v| v.levels.len() == 1)
            .expect("X alone");
        assert_eq!(x.levels[0].max_von_mises.value, 70.0);
        assert!(!x.singular, "an unmatched zone cannot be compared");
        let Convergence::Converged(rep) = gate(&c, &r) else {
            panic!("expected converged");
        };
        // No hot spot stands in anywhere: A's settled 40.4 MPa counts, and X's own 70 MPa
        // (unmatched: the conservative side) is the larger.
        assert_eq!(rep.max_von_mises.value, 70.0);
        assert_eq!(rep.safety_factor.value, S_XY / 70.0);
        assert!(rep.safety_factor.value <= S_XY / 40.4);
        assert_eq!(
            rep.governing_edge,
            Some(GoverningEdge {
                edge: SingularEdge::ReentrantCorner,
                hot_spot: false
            })
        );
        assert!(rep.edge_peaks.is_empty(), "{:?}", rep.edge_peaks);
    }

    // Value: protects=two parallel rims are each judged on their own; fails_when=the
    // nearest-trace votes cross (rim B's base-mesh zone lies nearer to A's refined zone
    // than to its own) and every vote is a union, so A and B become one group that grows
    // 40 -> 70 MPa and A's settled peak is replaced by its hot spot; why_new=fix review of
    // the per-edge zones; seam=match_zones; no_claim=the solver's zone values.
    #[test]
    fn parallel_rims_whose_votes_cross_keep_their_own_verdicts() {
        // Rim A at x = 0 on both levels (40 -> 40.4 MPa, settled); rim B at x = 1.5 mm on
        // the base mesh and 3.2 mm on the refined one (5 -> 70 MPa). B's base zone votes
        // for A's refined zone (1.5 < 1.7 mm), B's refined zone for B's base zone.
        let rims = |a: f64, b: f64, xb: f64, hot_a: f64, hot_b: f64| {
            vec![
                zone_hot(SingularEdge::JointRim, a, 0.0, hot_a),
                zone_hot(SingularEdge::JointRim, b, xb, hot_b),
            ]
        };
        let mut c = sol(10.0, 1.0, 1.0, 25.0);
        c.edge_zones = rims(40.0, 5.0, 1.5, 20.0, 4.0);
        let mut r = sol(10.1, 1.0, 1.0, 25.0);
        r.edge_zones = rims(40.4, 70.0, 3.2, 20.5, 8.2);
        let cz: Vec<&EdgeZone> = c.edge_zones.iter().collect();
        let rz: Vec<&EdgeZone> = r.edge_zones.iter().collect();
        // Only A is a mutual match; B's two zones stay alone.
        assert_eq!(
            match_zones(&cz, &rz, match_reach(&c, &r)),
            vec![(vec![0], vec![0]), (vec![1], vec![]), (vec![], vec![1])]
        );
        let Convergence::Converged(rep) = gate(&c, &r) else {
            panic!("expected converged");
        };
        // A's settled peak counts (no hot spot stands in for it); B's zones, unmatched,
        // count their own peaks, the refined 70 MPa the larger.
        assert_eq!(rep.max_von_mises.value, 70.0);
        assert_eq!(rep.safety_factor.value, S_XY / 70.0);
        assert!(rep.safety_factor.value <= S_XY / 40.4);
        assert_eq!(
            rep.governing_edge,
            Some(GoverningEdge {
                edge: SingularEdge::JointRim,
                hot_spot: false
            })
        );
        assert!(rep.edge_peaks.is_empty(), "{:?}", rep.edge_peaks);
        let a = zone_verdicts(&c, &r, ConvergencePolicy::default().stress_tolerance)
            .into_iter()
            .find(|v| v.levels.len() == 2)
            .expect("A matched across the levels");
        assert!(!a.singular && a.levels[0].max_von_mises.value == 40.0);
        // The order of the zones on a level changes nothing.
        c.edge_zones.reverse();
        r.edge_zones.reverse();
        let Convergence::Converged(again) = gate(&c, &r) else {
            panic!("expected converged");
        };
        assert_eq!(again, rep);
    }

    // Value: protects=two zones found each on one level only are not one edge just
    // because each is the other's only candidate; fails_when=a mutual best match alone
    // unions them, the refined-only 70 MPa reads as a singular growth from the base-only
    // 5 MPa and is replaced by its hot spot; why_new=fix review of the per-edge zones;
    // seam=match_zones (the closeness requirement); no_claim=the solver's zone values.
    #[test]
    fn single_level_zones_of_different_edges_are_not_one_edge() {
        // A base-only zone at x = 0 (5 MPa) and a refined-only one 1.5 h away (70 MPa):
        // within the 2 h reach of each other, but neither within h of the other.
        let mut c = sol(10.0, 1.0, 1.0, 25.0);
        c.edge_zones = vec![zone_hot(SingularEdge::FixtureRim, 5.0, 0.0, 4.0)];
        let mut r = sol(10.1, 1.0, 1.0, 25.0);
        r.edge_zones = vec![zone_hot(SingularEdge::FixtureRim, 70.0, 1.5, 8.2)];
        let cz: Vec<&EdgeZone> = c.edge_zones.iter().collect();
        let rz: Vec<&EdgeZone> = r.edge_zones.iter().collect();
        assert_eq!(
            match_zones(&cz, &rz, match_reach(&c, &r)),
            vec![(vec![0], vec![]), (vec![], vec![0])]
        );
        let Convergence::Converged(rep) = gate(&c, &r) else {
            panic!("expected converged");
        };
        assert_eq!(rep.safety_factor.value, S_XY / 70.0);
        assert!(rep.edge_peaks.is_empty());
        // The same two zones within h (0.5 mm apart) are one edge: it grows, singular.
        r.edge_zones = vec![zone_hot(SingularEdge::FixtureRim, 70.0, 0.5, 8.2)];
        let Convergence::Converged(rep) = gate(&c, &r) else {
            panic!("expected converged");
        };
        assert_eq!(rep.max_von_mises.value, 10.1);
        assert_eq!(rep.edge_peaks.len(), 1);
    }

    /// One body solved by hand at mesh size `h` (edge zones `d` wide): one Tet10
    /// element per probe, its ten nodes at the probe's point, under the uniform
    /// uniaxial stress `σxx` given (MPa); the candidate singular edges `edges`.
    fn probe_body(
        h: f64,
        d: f64,
        edges: &[(SingularEdge, Vec<[Vec3; 2]>)],
        probes: &[(Vec3, f64)],
    ) -> Solution {
        use crate::material::{PrintModel, SHELL_SAMPLES};
        use crate::solve::{classify_edge_zone, post_process, PostInput};
        let mut nodes = Vec::new();
        let mut elements = Vec::new();
        let mut ip_stress = Vec::new();
        for (k, &(p, s)) in probes.iter().enumerate() {
            let first = u32::try_from(10 * k).unwrap();
            nodes.extend([p; 10]);
            elements.push(std::array::from_fn(|i| first + i as u32));
            ip_stress.push([[s, 0.0, 0.0, 0.0, 0.0, 0.0]; 4]);
        }
        let edges = classify_edge_zone(&nodes, edges, d, 0.0);
        let n = nodes.len();
        post_process(
            PostInput {
                mesh: TetMesh { nodes, elements },
                levels: vec![SHELL_SAMPLES as u8; probes.len()],
                ip_stress,
                displacement: vec![[0.0; 3]; n],
                edges,
                exclusion_distance: d,
                h,
                fixtures: Vec::new(),
                forces: Vec::new(),
            },
            &material(),
            &PrintModel::solid(),
            [0.0, 0.0, 1.0],
            Instant::now(),
            (Duration::ZERO, Duration::ZERO, Duration::ZERO),
        )
        .unwrap()
    }

    #[test]
    fn a_settled_corner_counts_next_to_a_singular_one_through_the_solve() {
        // Review finding (a) end to end: two corner edges along z, A at x = 0 and B at
        // x = 50, zones 2 mm wide. A's zone settles at 40 → 40.4 MPa with 20 MPa in its
        // bands (a steep but finite concentration); B's zone grows 5 → 70 MPa with 8 /
        // 7 MPa in its bands. Judged as one zone per KIND the two read 40 → 70 MPa —
        // "singular" — and the 40 MPa was replaced by a 20 MPa hot spot (SF 2.5
        // instead of 1.24).
        let edge = |x: f64| [[x, 0.0, 0.0], [x, 0.0, 10.0]];
        let edges = [(SingularEdge::ReentrantCorner, vec![edge(0.0), edge(50.0)])];
        let body = |h: f64, far: f64, a: f64, b: f64| {
            probe_body(
                h,
                2.0,
                &edges,
                &[
                    ([25.0, 20.0, 5.0], far),
                    ([0.0, 1.0, 5.0], a),
                    ([0.0, 3.0, 5.0], 20.0),
                    ([0.0, 5.0, 5.0], 20.0),
                    ([50.0, 1.0, 5.0], b),
                    ([50.0, 3.0, 5.0], 8.0),
                    ([50.0, 5.0, 5.0], 7.0),
                ],
            )
        };
        let (c, r) = (body(2.0, 10.0, 40.0, 5.0), body(1.2, 10.1, 40.4, 70.0));
        // One zone per corner, each with the hot spot of its OWN bands, at its own edge.
        for s in [&c, &r] {
            let [za, zb] = s.edge_zones.as_slice() else {
                panic!("one zone per corner: {:?}", s.edge_zones);
            };
            assert_eq!(
                (za.edge, zb.edge),
                (SingularEdge::ReentrantCorner, SingularEdge::ReentrantCorner)
            );
            assert_eq!((za.nodes, zb.nodes), (10, 10));
            assert_eq!(za.max_von_mises.location[0], 0.0);
            assert_eq!(zb.max_von_mises.location[0], 50.0);
            let (ha, hb) = (
                za.hot_spot_von_mises.unwrap(),
                zb.hot_spot_von_mises.unwrap(),
            );
            assert!((ha.value - 20.0).abs() < 1e-9, "{ha:?}");
            assert_eq!(ha.location, [0.0, 0.0, 5.0]);
            // 8 at 3 mm, 7 at 5 mm: 8 + 1 · 3 / 2.
            assert!((hb.value - 9.5).abs() < 1e-9, "{hb:?}");
            assert_eq!(hb.location, [50.0, 0.0, 5.0]);
        }
        let Convergence::Converged(rep) = gate(&c, &r) else {
            panic!("expected converged");
        };
        assert!((rep.max_von_mises.value - 40.4).abs() < 1e-9, "{rep:?}");
        assert_eq!(rep.max_von_mises.location, [0.0, 1.0, 5.0]);
        assert!((rep.safety_factor.value - S_XY / 40.4).abs() < 1e-9);
        assert_eq!(
            rep.governing_edge,
            Some(GoverningEdge {
                edge: SingularEdge::ReentrantCorner,
                hot_spot: false
            })
        );
        let [peak] = rep.edge_peaks.as_slice() else {
            panic!("corner B's peak alone is listed: {:?}", rep.edge_peaks);
        };
        assert_eq!(peak.safety_factor.location, [50.0, 1.0, 5.0]);
        assert!((peak.safety_factor.value - S_XY / 70.0).abs() < 1e-9);
    }

    #[test]
    fn a_settled_stress_at_one_fixture_counts_next_to_a_singular_clamp_through_the_solve() {
        // Review finding (b) end to end: two fixture rims (closed squares round two
        // clamp faces 60 mm apart in the plane z = 0). Fixture A's clamp edge grows
        // 18 → 24 MPa (10 / 9 MPa in its bands); next to fixture B a real 20 MPa
        // settles (12 / 11 MPa in its bands). B's 20 MPa counts; A's peak is listed
        // and its hot spot comes from A's bands alone.
        let square = |x0: f64| {
            let p = [[x0, 0.0], [x0 + 10.0, 0.0], [x0 + 10.0, 10.0], [x0, 10.0]];
            (0..4)
                .map(|i| {
                    let (a, b) = (p[i], p[(i + 1) % 4]);
                    [[a[0], a[1], 0.0], [b[0], b[1], 0.0]]
                })
                .collect::<Vec<_>>()
        };
        let rims: Vec<[Vec3; 2]> = square(0.0).into_iter().chain(square(60.0)).collect();
        let edges = [(SingularEdge::FixtureRim, rims)];
        let body = |h: f64, far: f64, a: f64, b: f64| {
            probe_body(
                h,
                2.0,
                &edges,
                &[
                    ([35.0, 5.0, 30.0], far),
                    ([5.0, -1.0, 0.5], a),
                    ([5.0, -3.0, 0.0], 10.0),
                    ([5.0, -5.0, 0.0], 9.0),
                    ([65.0, -1.0, 0.5], b),
                    ([65.0, -3.0, 0.0], 12.0),
                    ([65.0, -5.0, 0.0], 11.0),
                ],
            )
        };
        let (c, r) = (body(2.0, 8.0, 18.0, 20.0), body(1.2, 8.1, 24.0, 20.0));
        for s in [&c, &r] {
            let [za, zb] = s.edge_zones.as_slice() else {
                panic!("one zone per fixture: {:?}", s.edge_zones);
            };
            assert_eq!(za.max_von_mises.location[0], 5.0);
            assert_eq!(zb.max_von_mises.location[0], 65.0);
            let ha = za.hot_spot_von_mises.unwrap();
            assert!((ha.value - 11.5).abs() < 1e-9, "{ha:?}");
            assert_eq!(ha.location, [5.0, 0.0, 0.0]);
        }
        let Convergence::Converged(rep) = gate(&c, &r) else {
            panic!("expected converged");
        };
        assert!((rep.max_von_mises.value - 20.0).abs() < 1e-9, "{rep:?}");
        assert_eq!(rep.max_von_mises.location, [65.0, -1.0, 0.5]);
        assert_eq!(
            rep.governing_edge,
            Some(GoverningEdge {
                edge: SingularEdge::FixtureRim,
                hot_spot: false
            })
        );
        let [peak] = rep.edge_peaks.as_slice() else {
            panic!("fixture A's peak alone is listed: {:?}", rep.edge_peaks);
        };
        assert_eq!(peak.safety_factor.location, [5.0, -1.0, 0.5]);
    }

    #[test]
    fn deflection_rules() {
        // Grows 1.0 → 1.1 (9.1 % > 5 %): mesh too coarse, refused.
        let Convergence::NonConverged(nc) =
            gate(&sol(10.0, 1.0, 1.0, 0.0), &sol(10.0, 1.0, 1.1, 1.0))
        else {
            panic!("a growing deflection must be refused");
        };
        assert_eq!(nc.quantity, Quantity::MaxDeflection);
        // Shrinks 1.0 → 0.9: the larger is reported as an upper bound.
        let Convergence::Converged(rep) =
            gate(&sol(10.0, 1.0, 1.0, 0.0), &sol(10.0, 1.0, 0.9, 1.0))
        else {
            panic!("a shrinking deflection is accepted conservatively");
        };
        assert_eq!(rep.max_deflection.value, 1.0);
        assert_eq!(
            rep.bound,
            Bound::MeshLimitedUpperBound {
                von_mises: false,
                interlayer: false,
                deflection: true
            }
        );
    }

    #[test]
    fn non_finite_values_are_refused() {
        assert!(matches!(
            gate(&sol(10.0, 1.0, 1.0, 0.0), &sol(f64::NAN, 1.0, 1.0, 1.0)),
            Convergence::NonConverged(_)
        ));
        assert!(matches!(
            gate(
                &sol(10.0, 1.0, 1.0, 0.0),
                &sol(10.0, 1.0, f64::INFINITY, 1.0)
            ),
            Convergence::NonConverged(_)
        ));
        assert_eq!(signed_change(1.0, 1.0, 0.0), 0.0);
        assert!((signed_change(1.0, 1.25, 1.25) - 0.2).abs() < 1e-12);
        assert!((signed_change(1.25, 1.0, 1.25) + 0.2).abs() < 1e-12);
    }
}
