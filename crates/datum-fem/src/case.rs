//! Load cases: fixtures and forces on boundary facets picked by selectors,
//! resolved against a mesh into fixed nodes and consistent nodal loads.
//!
//! Resolution enforces the no-false-PASS rules (A8): a region that selects
//! zero facets, a case without a fixture, a case without a nonzero force, a
//! force swallowed by a fixture, and a mesh piece without a fixture are all
//! typed errors, never a solved near-zero stress field.

use std::fmt;
use std::sync::Arc;

use crate::error::{FemError, RegionKind};
use crate::geom::{norm, Vec3};
use crate::mesh::{BoundaryFacet, TetMesh};

/// Largest fraction of a force region's load that may sit on fixed nodes
/// (5 %). Above it the region overlaps a fixture so much that the load
/// would largely flow straight into the support:
/// [`FemError::LoadAbsorbedByFixture`].
pub const MAX_FIXTURE_SHARE: f64 = 0.05;

/// What a facet predicate sees of one boundary facet.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FacetGeometry {
    /// Corner positions, counter-clockwise seen from outside, mm.
    pub corners: [Vec3; 3],
    /// Centroid, mm.
    pub centroid: Vec3,
    /// Outward unit normal.
    pub normal: Vec3,
    /// Area, mm².
    pub area: f64,
}

/// A caller predicate over boundary facets (e.g. OCCT point-in-solid
/// classification of the facet centroid against a region solid).
pub type FacetPredicate = Arc<dyn Fn(&FacetGeometry) -> bool + Send + Sync>;

/// Selects the facets of [`FacetSelector::External`] regions in one batch
/// call per selector and mesh level.
///
/// This is how an integrator plugs in a selection that cannot live in a
/// `'static + Send + Sync` closure — e.g. the OCCT backend's point-in-solid
/// classifier, which needs `&mut` access to the kernel context for the
/// duration of an analysis. Pass it to [`crate::Engine::analyze_with`] /
/// [`crate::Engine::solve_with`].
pub trait FacetClassifier {
    /// For every boundary facet in `facets` (in order), whether the region
    /// named by `key` selects it. Must return exactly `facets.len()` flags and
    /// be deterministic. An `Err` carries a one-line reason and becomes
    /// [`FemError::SelectorFailed`] (the analysis could not be measured).
    fn classify(&mut self, key: &str, facets: &[FacetGeometry]) -> Result<Vec<bool>, String>;
}

/// The classifier used when none is supplied ([`crate::Engine::analyze`]):
/// every [`FacetSelector::External`] selector fails with
/// [`FemError::SelectorFailed`] — never an empty (false-PASS) selection.
#[derive(Debug, Clone, Copy, Default)]
pub struct NoClassifier;

impl FacetClassifier for NoClassifier {
    fn classify(&mut self, key: &str, _facets: &[FacetGeometry]) -> Result<Vec<bool>, String> {
        Err(format!(
            "no facet classifier was supplied for the external selector `{key}` \
             (use Engine::analyze_with)"
        ))
    }
}

/// Picks the boundary facets a fixture or force acts on.
#[derive(Clone)]
pub enum FacetSelector {
    /// Facets whose centroid lies in the axis-aligned box `[min, max]`
    /// (inclusive on every side), mm.
    Box {
        /// Lower corner, mm.
        min: Vec3,
        /// Upper corner, mm.
        max: Vec3,
    },
    /// Facets for which `test` returns `true`.
    Predicate {
        /// Stable identity of the predicate for the result cache (e.g. a hash
        /// of the region solid's STEP bytes). It must change whenever the
        /// predicate's answers could change, or a cached result goes stale.
        /// Also used in messages.
        key: String,
        /// The predicate.
        test: FacetPredicate,
    },
    /// Facets the analysis's [`FacetClassifier`] selects for `key` (one batch
    /// call per selector and mesh level, all boundary facets at once).
    External {
        /// Stable identity of the region AND of the classification rule, for
        /// the result cache (e.g. a hash of the region solid's STEP bytes plus
        /// the tolerance): it must change whenever the classifier's answers
        /// could change, or a cached result goes stale. Also what the
        /// classifier is asked about, and used in messages.
        key: String,
    },
}

impl FacetSelector {
    /// A [`FacetSelector::Box`].
    pub fn in_box(min: Vec3, max: Vec3) -> FacetSelector {
        FacetSelector::Box { min, max }
    }

    /// A [`FacetSelector::Predicate`].
    pub fn predicate(
        key: impl Into<String>,
        test: impl Fn(&FacetGeometry) -> bool + Send + Sync + 'static,
    ) -> FacetSelector {
        FacetSelector::Predicate {
            key: key.into(),
            test: Arc::new(test),
        }
    }

    /// An [`FacetSelector::External`] selector for `key`.
    pub fn external(key: impl Into<String>) -> FacetSelector {
        FacetSelector::External { key: key.into() }
    }

    /// Indices of the facets this selector picks (ascending). `name` / `kind`
    /// label a classifier failure.
    fn select(
        &self,
        geo: &[FacetGeometry],
        classifier: &mut dyn FacetClassifier,
        name: &str,
        kind: RegionKind,
    ) -> Result<Vec<usize>, FemError> {
        let in_box = |f: &FacetGeometry, min: &Vec3, max: &Vec3| {
            (0..3).all(|k| f.centroid[k] >= min[k] && f.centroid[k] <= max[k])
        };
        match self {
            FacetSelector::Box { min, max } => Ok((0..geo.len())
                .filter(|&i| in_box(&geo[i], min, max))
                .collect()),
            FacetSelector::Predicate { test, .. } => {
                Ok((0..geo.len()).filter(|&i| test(&geo[i])).collect())
            }
            FacetSelector::External { key } => {
                let failed = |detail: String| FemError::SelectorFailed {
                    kind,
                    name: name.to_string(),
                    detail,
                };
                let mask = classifier.classify(key, geo).map_err(failed)?;
                if mask.len() != geo.len() {
                    return Err(failed(format!(
                        "the classifier returned {} flags for {} facets",
                        mask.len(),
                        geo.len()
                    )));
                }
                Ok(mask
                    .iter()
                    .enumerate()
                    .filter_map(|(i, &m)| m.then_some(i))
                    .collect())
            }
        }
    }

    pub(crate) fn key_material(&self) -> SelectorKey {
        match self {
            FacetSelector::Box { min, max } => SelectorKey::Box {
                min: min.map(f64::to_bits),
                max: max.map(f64::to_bits),
            },
            FacetSelector::Predicate { key, .. } => SelectorKey::Predicate(key.clone()),
            FacetSelector::External { key } => SelectorKey::External(key.clone()),
        }
    }
}

impl fmt::Debug for FacetSelector {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            FacetSelector::Box { min, max } => f
                .debug_struct("Box")
                .field("min", min)
                .field("max", max)
                .finish(),
            FacetSelector::Predicate { key, .. } => f
                .debug_struct("Predicate")
                .field("key", key)
                .finish_non_exhaustive(),
            FacetSelector::External { key } => {
                f.debug_struct("External").field("key", key).finish()
            }
        }
    }
}

/// Cache-key form of a selector (exact float bits).
#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub(crate) enum SelectorKey {
    Box { min: [u64; 3], max: [u64; 3] },
    Predicate(String),
    External(String),
}

/// All degrees of freedom of the selected facets' nodes are fixed.
#[derive(Debug, Clone)]
pub struct Fixture {
    /// Name used in errors and reports.
    pub name: String,
    /// Which facets.
    pub selector: FacetSelector,
}

/// A total force, distributed over the selected facets as a uniform traction
/// (area-weighted), applied as consistent nodal loads.
#[derive(Debug, Clone)]
pub struct ForceLoad {
    /// Name used in errors and reports.
    pub name: String,
    /// Which facets.
    pub selector: FacetSelector,
    /// Total force vector, N (part frame).
    pub force: Vec3,
}

/// A static load case.
#[derive(Debug, Clone, Default)]
pub struct LoadCase {
    /// Name used in reports.
    pub name: String,
    /// At least one fixture is required.
    pub fixtures: Vec<Fixture>,
    /// At least one force with a nonzero vector is required.
    pub forces: Vec<ForceLoad>,
}

impl LoadCase {
    /// An empty case named `name`; add regions with [`LoadCase::fix`] and
    /// [`LoadCase::force`].
    pub fn new(name: impl Into<String>) -> LoadCase {
        LoadCase {
            name: name.into(),
            fixtures: Vec::new(),
            forces: Vec::new(),
        }
    }

    /// Add a fixture.
    pub fn fix(mut self, name: impl Into<String>, selector: FacetSelector) -> LoadCase {
        self.fixtures.push(Fixture {
            name: name.into(),
            selector,
        });
        self
    }

    /// Add a force (total vector in N).
    pub fn force(
        mut self,
        name: impl Into<String>,
        selector: FacetSelector,
        force: Vec3,
    ) -> LoadCase {
        self.forces.push(ForceLoad {
            name: name.into(),
            selector,
            force,
        });
        self
    }
}

/// How a fixture resolved on the mesh.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct FixtureReport {
    /// The fixture's name.
    pub name: String,
    /// Selected boundary facets.
    pub facets: usize,
    /// Fixed nodes (corner + mid-edge).
    pub nodes: usize,
    /// Selected area, mm².
    pub area: f64,
}

/// How a force resolved on the mesh.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ForceReport {
    /// The force's name.
    pub name: String,
    /// Selected boundary facets.
    pub facets: usize,
    /// Selected area, mm².
    pub area: f64,
    /// The requested total force, N.
    pub requested: Vec3,
    /// The force applied to the structure, N: always the full `requested`
    /// force (up to rounding), spread over the free nodes.
    pub applied: Vec3,
    /// Fraction of the region's consistent load that sat on fixed nodes and
    /// was redistributed to the free ones (`≤ MAX_FIXTURE_SHARE`).
    pub fixture_share: f64,
}

/// A load case resolved against one mesh.
#[derive(Debug, Clone)]
pub(crate) struct ResolvedCase {
    /// Per node: fixed in all DOF.
    pub fixed: Vec<bool>,
    /// Indices (into the boundary-facet list) of fixture facets.
    pub fixture_facets: Vec<usize>,
    /// Nonzero nodal loads on free nodes, ascending node index, N.
    pub nodal_forces: Vec<(u32, Vec3)>,
    pub fixtures: Vec<FixtureReport>,
    pub forces: Vec<ForceReport>,
    /// Per region (the fixtures in case order, then the forces): its selected facets
    /// (indices into the boundary-facet list) — an assembly's per-member coverage.
    pub selections: Vec<Vec<usize>>,
}

pub(crate) fn facet_geometry(mesh: &TetMesh, f: &BoundaryFacet) -> FacetGeometry {
    let p = |i: u32| mesh.nodes[i as usize];
    FacetGeometry {
        corners: [p(f.nodes[0]), p(f.nodes[1]), p(f.nodes[2])],
        centroid: f.centroid,
        normal: f.normal,
        area: f.area,
    }
}

fn check_vec(name: &str, v: Vec3) -> Result<(), FemError> {
    if v.iter().all(|c| c.is_finite()) {
        Ok(())
    } else {
        Err(FemError::invalid(format!(
            "force `{name}` has a non-finite component {v:?}"
        )))
    }
}

/// Validate the parts of a case that need no mesh.
pub(crate) fn precheck(case: &LoadCase) -> Result<(), FemError> {
    if case.fixtures.is_empty() {
        return Err(FemError::NoFixture);
    }
    for f in &case.forces {
        check_vec(&f.name, f.force)?;
    }
    if !case.forces.iter().any(|f| norm(f.force) > 0.0) {
        return Err(FemError::NoLoad);
    }
    if let Some(f) = case
        .fixtures
        .iter()
        .find(|f| matches!(&f.selector, FacetSelector::Box { min, max } if !box_ok(min, max)))
    {
        return Err(FemError::invalid(format!(
            "fixture `{}` has a malformed box",
            f.name
        )));
    }
    if let Some(f) = case
        .forces
        .iter()
        .find(|f| matches!(&f.selector, FacetSelector::Box { min, max } if !box_ok(min, max)))
    {
        return Err(FemError::invalid(format!(
            "force `{}` has a malformed box",
            f.name
        )));
    }
    Ok(())
}

fn box_ok(min: &Vec3, max: &Vec3) -> bool {
    (0..3).all(|k| min[k].is_finite() && max[k].is_finite() && min[k] <= max[k])
}

/// Resolve `case` on `mesh` (with its boundary facets); `classifier`
/// answers the [`FacetSelector::External`] selectors.
pub(crate) fn resolve(
    case: &LoadCase,
    mesh: &TetMesh,
    facets: &[BoundaryFacet],
    classifier: &mut dyn FacetClassifier,
) -> Result<ResolvedCase, FemError> {
    resolve_with(case, mesh, facets, classifier, true)
}

/// [`resolve`]; `piece_fixtures = false` skips the "every connected mesh piece needs a
/// fixture" rule — an ASSEMBLY's bodies are separate mesh pieces joined by interfaces
/// (contact, ties, fasteners), which its own check groups first ([`crate::assembly`]).
pub(crate) fn resolve_with(
    case: &LoadCase,
    mesh: &TetMesh,
    facets: &[BoundaryFacet],
    classifier: &mut dyn FacetClassifier,
    piece_fixtures: bool,
) -> Result<ResolvedCase, FemError> {
    precheck(case)?;
    let geo: Vec<FacetGeometry> = facets.iter().map(|f| facet_geometry(mesh, f)).collect();

    let mut fixed = vec![false; mesh.nodes.len()];
    let mut fixture_facets = Vec::new();
    let mut fixtures = Vec::new();
    let mut selections = Vec::with_capacity(case.fixtures.len() + case.forces.len());
    for fx in &case.fixtures {
        let sel = fx
            .selector
            .select(&geo, classifier, &fx.name, RegionKind::Fixture)?;
        if sel.is_empty() {
            return Err(FemError::EmptySelection {
                kind: RegionKind::Fixture,
                name: fx.name.clone(),
            });
        }
        let mut nodes: Vec<u32> = sel.iter().flat_map(|&i| facets[i].nodes).collect();
        nodes.sort_unstable();
        nodes.dedup();
        for &n in &nodes {
            fixed[n as usize] = true;
        }
        fixtures.push(FixtureReport {
            name: fx.name.clone(),
            facets: sel.len(),
            nodes: nodes.len(),
            area: sel.iter().map(|&i| facets[i].area).sum(),
        });
        fixture_facets.extend(sel.iter().copied());
        selections.push(sel);
    }
    fixture_facets.sort_unstable();
    fixture_facets.dedup();

    // Every connected mesh piece needs a fixture (rigid-body modes). Nodes no
    // element uses (label usize::MAX) are no piece.
    let (labels, n_comp) = if piece_fixtures {
        mesh.node_components()
    } else {
        (Vec::new(), 0)
    };
    let mut comp_fixed = vec![false; n_comp];
    for (n, &is_fixed) in fixed.iter().enumerate() {
        if is_fixed && labels.get(n).is_some_and(|&l| l != usize::MAX) {
            comp_fixed[labels[n]] = true;
        }
    }
    if let Some(c) = comp_fixed.iter().position(|&f| !f) {
        let first = labels.iter().position(|&l| l == c).unwrap_or(0);
        let elements = mesh
            .elements
            .iter()
            .filter(|el| labels[el[0] as usize] == c)
            .count();
        return Err(FemError::Unconstrained {
            component: c,
            elements,
            location: mesh.nodes[first],
        });
    }

    let mut loads = vec![[0.0f64; 3]; mesh.nodes.len()];
    let mut forces = Vec::new();
    for fl in &case.forces {
        let sel = fl
            .selector
            .select(&geo, classifier, &fl.name, RegionKind::Force)?;
        if sel.is_empty() {
            return Err(FemError::EmptySelection {
                kind: RegionKind::Force,
                name: fl.name.clone(),
            });
        }
        let area: f64 = sel.iter().map(|&i| facets[i].area).sum();
        if area.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater) {
            return Err(FemError::invalid(format!(
                "force region `{}` has zero area",
                fl.name
            )));
        }
        // Uniform traction over the region. For a straight-sided quadratic
        // triangle the consistent nodal loads of a uniform traction are 0 at
        // the corners and t·a/3 at each mid-edge node (∫N_i dA). Shares that
        // would land on fixed nodes never load the structure: if they exceed
        // MAX_FIXTURE_SHARE of the region it is an error; otherwise the full
        // requested force is spread over the free mid-edge nodes.
        let free_weight: f64 = sel
            .iter()
            .map(|&i| {
                let f = &facets[i];
                f.nodes[3..6]
                    .iter()
                    .filter(|&&n| !fixed[n as usize])
                    .count() as f64
                    * f.area
                    / 3.0
            })
            .sum();
        let free_fraction = free_weight / area;
        if norm(fl.force) > 0.0 && free_fraction < 1.0 - MAX_FIXTURE_SHARE {
            return Err(FemError::LoadAbsorbedByFixture {
                name: fl.name.clone(),
                applied_fraction: free_fraction,
            });
        }
        let t = [
            fl.force[0] / free_weight,
            fl.force[1] / free_weight,
            fl.force[2] / free_weight,
        ];
        let mut applied = [0.0; 3];
        for &i in &sel {
            let f = &facets[i];
            let share = f.area / 3.0;
            for &n in &f.nodes[3..6] {
                if !fixed[n as usize] {
                    for k in 0..3 {
                        loads[n as usize][k] += t[k] * share;
                        applied[k] += t[k] * share;
                    }
                }
            }
        }
        forces.push(ForceReport {
            name: fl.name.clone(),
            facets: sel.len(),
            area,
            requested: fl.force,
            applied,
            fixture_share: 1.0 - free_fraction,
        });
        selections.push(sel);
    }
    let nodal_forces = loads
        .into_iter()
        .enumerate()
        .filter(|(_, f)| f.iter().any(|c| *c != 0.0))
        .map(|(n, f)| (n as u32, f))
        .collect();
    Ok(ResolvedCase {
        fixed,
        fixture_facets,
        nodal_forces,
        fixtures,
        forces,
        selections,
    })
}
