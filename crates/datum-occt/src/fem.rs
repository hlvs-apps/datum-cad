//! [`GeometryBackend::structural`] for the OCCT backend (wave W4b, T8): the kernel
//! half of datum's FEM.
//!
//! ```text
//! FemCase ─ precheck ─ regions usable? ─ tools (discovered once per backend)
//!   → part → STEP bytes (the byte-deterministic part writer)
//!   → each region → STEP bytes → SHA-256 → selector key (cache identity)
//!   → datum-fem Problem (FacetSelector::External per region)
//!   → Engine::analyze_with(RegionClassifier) ─ gmsh h, gmsh h·r, ccx, convergence gate
//!        RegionClassifier: every boundary-facet CENTROID of a mesh level classified
//!        against the region solid in ONE classify_points batch; IN or ON ⇒ selected
//!   → FemOutcome (Measured / Indeterminate / Invalid) + optional VTU
//! ```
//!
//! ## Region rule
//!
//! A boundary facet (surface triangle of the tetrahedral mesh) belongs to a fixture or
//! force region iff its centroid classifies INSIDE or ON the region solid
//! ([`GeometryBackend::classify_points`], the `fillet_in` `BRepClass3d` classifier) at
//! [`FEM_REGION_TOLERANCE`]. ON counts as inside, so a region solid whose face is flush
//! with the part face it should load selects that face. Selecting nothing is
//! [`FemInvalid::EmptyRegion`] (A8), never a zero load.
//!
//! ## Tools, cache, scratch
//!
//! gmsh / ccx are looked up ONCE per backend (`DATUM_GMSH` / `DATUM_CCX` / `PATH`,
//! version-probed) and the answer — found or not — is kept until
//! [`OcctBackend::set_fem_config`]. Results are cached by content (part and region
//! STEP bytes, case, material, print model, settings, tool versions, datum-fem source
//! hash) in [`FemConfig::cache_dir`]: by default `DATUM_FEM_CACHE` when set (`off`
//! disables it), else the user cache directory (`$XDG_CACHE_HOME/datum/fem` or
//! `~/.cache/datum/fem`) — never the source tree. Scratch files (STEP, mesh, solver
//! decks) live in a fresh temporary directory, removed afterwards.

use std::collections::BTreeMap;
use std::ffi::OsString;
use std::path::{Path, PathBuf};

use datum_core::geom::{
    FemBound, FemCase, FemChanges, FemExtremum, FemFixtureReport, FemForceReport, FemIndeterminate,
    FemInvalid, FemLayerPeak, FemLevel, FemOutcome, FemQuantity, FemRegionKind, FemReport, FemRun,
    FemSafetyFactor, FemStage, FemStressMode, FemTimings, FemTool, FemVtu, FemZone,
    GeometryBackend, GeometryError, GeometryResult, Handle, PointClass,
};
use datum_fem::{
    Analysis, Bound, Convergence, ConvergencePolicy, Engine, Extremum, FacetClassifier,
    FacetGeometry, FacetSelector, FemError, FixtureExclusion, Geometry, LayerPeak, Limits,
    LoadCase, Material, PrintModel, Problem, Quantity, RegionKind, ResultCache, SafetyFactor,
    Settings, Solution, Stage, StressDirection, ToolKind, Toolchain, Zone,
    DEFAULT_DEFLECTION_TOLERANCE, DEFAULT_STRESS_TOLERANCE, INSTALL_HINT,
};
use sha2::{Digest, Sha256};

use crate::OcctBackend;

/// The IN/ON tolerance (mm) of the region classification of facet centroids. Small
/// against any load region, large against the STEP round trip and gmsh's node
/// placement on a flat face (a centroid on a region's flush face is ON, so selected).
pub const FEM_REGION_TOLERANCE: f64 = 1e-3;

/// Tetrahedra per `h³` of solid volume assumed when the automatic mesh size is
/// raised to keep the REFINED mesh within half the element cap (gmsh 4.12 measured
/// about 5.1 for boxes; 6 keeps the estimate on the high side).
pub const AUTO_TETS_PER_CUBIC_SIZE: f64 = 6.0;

/// The identity of the region rule in every region's cache key (bump when the rule
/// or the classifier changes meaning).
const REGION_RULE: &str = "occt-classify-facet-centroid-in-or-on-v1";

/// Where the FEM pipeline looks for tools and keeps its cache and scratch files.
#[derive(Clone, Debug, PartialEq, Eq, Default)]
pub struct FemConfig {
    /// Variables layered OVER the process environment for the tool lookup
    /// (`DATUM_GMSH`, `DATUM_CCX`, `PATH`). Lets a caller (or a test) pin or break a
    /// tool without touching the process environment.
    pub tool_env: BTreeMap<String, OsString>,
    /// The result-cache directory; `None` disables the cache.
    pub cache_dir: Option<PathBuf>,
    /// The scratch root (one fresh `datum-fem-*` directory per analysis); `None` =
    /// the system temporary directory.
    pub work_root: Option<PathBuf>,
    /// Keep the scratch directories (gmsh / ccx inputs and logs) for debugging.
    pub keep_work_dirs: bool,
}

impl FemConfig {
    /// The default configuration from the process environment: the cache in
    /// `DATUM_FEM_CACHE` when set (`off` / empty disables it), else the user cache
    /// directory (`$XDG_CACHE_HOME/datum/fem`, `~/.cache/datum/fem`; none when neither
    /// variable is set); scratch in the system temporary directory.
    pub fn from_env() -> FemConfig {
        let cache_dir = match std::env::var_os("DATUM_FEM_CACHE") {
            Some(v) if v.is_empty() || v == "off" => None,
            Some(v) => Some(PathBuf::from(v)),
            None => ResultCache::default_dir(),
        };
        FemConfig {
            tool_env: BTreeMap::new(),
            cache_dir,
            work_root: None,
            keep_work_dirs: false,
        }
    }

    /// Builder: set one tool-lookup variable (e.g. `DATUM_GMSH`).
    pub fn with_tool_env(mut self, var: &str, value: impl Into<OsString>) -> FemConfig {
        self.tool_env.insert(var.to_string(), value.into());
        self
    }

    /// Builder: the result-cache directory (`None` disables the cache).
    pub fn with_cache_dir(mut self, dir: Option<PathBuf>) -> FemConfig {
        self.cache_dir = dir;
        self
    }

    /// Builder: the scratch root.
    pub fn with_work_root(mut self, dir: impl Into<PathBuf>) -> FemConfig {
        self.work_root = Some(dir.into());
        self
    }
}

/// Per-backend FEM state: the configuration and the once-per-backend tool lookup.
#[derive(Debug, Default)]
pub(crate) struct FemState {
    config: Option<FemConfig>,
    tools: Option<Result<Toolchain, FemError>>,
}

impl FemState {
    pub(crate) fn config(&mut self) -> &FemConfig {
        self.config.get_or_insert_with(FemConfig::from_env)
    }

    pub(crate) fn set_config(&mut self, config: FemConfig) {
        self.config = Some(config);
        self.tools = None;
    }

    /// The toolchain, discovered on first use and remembered (found or not).
    fn tools(&mut self) -> Result<Toolchain, FemError> {
        let env = self.config().tool_env.clone();
        self.tools
            .get_or_insert_with(|| {
                Toolchain::discover_with(|name| {
                    env.get(name).cloned().or_else(|| std::env::var_os(name))
                })
            })
            .clone()
    }
}

impl OcctBackend {
    /// Replace the FEM configuration (tool lookup overrides, cache, scratch); the
    /// remembered tool lookup is discarded, so the next analysis looks the tools up
    /// again.
    pub fn set_fem_config(&mut self, config: FemConfig) {
        self.fem.set_config(config);
    }

    /// The FEM configuration in use ([`FemConfig::from_env`] until set).
    pub fn fem_config(&mut self) -> FemConfig {
        self.fem.config().clone()
    }

    /// The total face area (mm²) of shape `h` — exact (`BRepGProp`), no meshing.
    pub fn surface_area(&mut self, h: Handle) -> GeometryResult<f64> {
        self.ctx
            .pin_mut()
            .surface_area(h.0)
            .map_err(|e| GeometryError::new(e.what()))
    }
}

/// The automatic base mesh size for `part` (see [`datum_core::geom::FemMeshSpec`]):
/// `V / A`, raised so the refined mesh (`× refinement`) stays within half the element
/// cap, rounded to 3 significant digits (deterministic).
pub fn auto_mesh_size(
    backend: &mut OcctBackend,
    part: Handle,
    refinement: f64,
    element_cap: u64,
) -> GeometryResult<f64> {
    let volume = backend.volume(part)?;
    let area = backend.surface_area(part)?;
    if !(volume > 0.0 && area > 0.0) {
        return Err(GeometryError::new(format!(
            "structural: cannot size the mesh of a part without volume / area \
             (V = {volume} mm^3, A = {area} mm^2)"
        )));
    }
    let wall = volume / area;
    let budget = element_cap as f64 * 0.5 * refinement.powi(3);
    let floor = (AUTO_TETS_PER_CUBIC_SIZE * volume / budget.max(1.0)).cbrt();
    Ok(round_sig(wall.max(floor), 3))
}

/// `x` rounded to `digits` significant digits (`x > 0`, finite).
fn round_sig(x: f64, digits: i32) -> f64 {
    if !(x.is_finite() && x > 0.0) {
        return x;
    }
    let scale = 10f64.powi(digits - 1 - x.log10().floor() as i32);
    (x * scale).round() / scale
}

/// The region selectors' classifier: one `classify_points` batch per selector and
/// mesh level over every boundary-facet centroid; IN or ON ⇒ selected.
struct RegionClassifier<'a> {
    backend: &'a mut OcctBackend,
    /// `(selector key, region handle)`, in case order.
    regions: &'a [(String, Handle)],
}

impl FacetClassifier for RegionClassifier<'_> {
    fn classify(&mut self, key: &str, facets: &[FacetGeometry]) -> Result<Vec<bool>, String> {
        let region = self
            .regions
            .iter()
            .find(|(k, _)| k == key)
            .map(|(_, h)| *h)
            .ok_or_else(|| format!("unknown region key `{key}`"))?;
        let centroids: Vec<[f64; 3]> = facets.iter().map(|f| f.centroid).collect();
        let classes = self
            .backend
            .classify_points(region, &centroids, FEM_REGION_TOLERANCE)
            .map_err(|e| e.message)?;
        Ok(classes
            .into_iter()
            .map(|c| c != PointClass::Outside)
            .collect())
    }
}

/// A fresh scratch directory under the configured root.
fn scratch(config: &FemConfig) -> GeometryResult<tempfile::TempDir> {
    let root = config.work_root.clone().unwrap_or_else(std::env::temp_dir);
    std::fs::create_dir_all(&root).map_err(|e| {
        GeometryError::new(format!(
            "structural: cannot create the scratch root {}: {e}",
            root.display()
        ))
    })?;
    tempfile::Builder::new()
        .prefix("datum-fem-step-")
        .tempdir_in(&root)
        .map_err(|e| {
            GeometryError::new(format!(
                "structural: cannot create a scratch directory in {}: {e}",
                root.display()
            ))
        })
}

/// `h` as STEP bytes, written under a FIXED file name (the part writer names the
/// header and product after the file, so the bytes depend only on the shape).
fn step_bytes(
    backend: &mut OcctBackend,
    h: Handle,
    dir: &Path,
    name: &str,
) -> GeometryResult<Vec<u8>> {
    let path = dir.join(name);
    backend.write_step(h, &path).map_err(|e| {
        GeometryError::new(format!("structural: STEP export failed: {}", e.message))
    })?;
    let bytes = std::fs::read(&path).map_err(|e| {
        GeometryError::new(format!(
            "structural: cannot read back {}: {e}",
            path.display()
        ))
    })?;
    let _ = std::fs::remove_file(&path);
    Ok(bytes)
}

fn hex(bytes: &[u8]) -> String {
    bytes.iter().map(|b| format!("{b:02x}")).collect()
}

/// Run `case` on the OCCT backend (the body of [`GeometryBackend::structural`]).
pub(crate) fn structural(backend: &mut OcctBackend, case: &FemCase) -> GeometryResult<FemOutcome> {
    if let Err(invalid) = case.precheck() {
        return Ok(FemOutcome::Invalid(invalid));
    }

    // The part: a stale handle is a backend failure; a shape without volume is a
    // defective case (there is nothing to mesh).
    let part_volume = backend.volume(case.part)?;
    if part_volume <= 0.0 {
        return Ok(FemOutcome::Invalid(FemInvalid::InvalidInput {
            what: "the part has no volume (it is not a solid): FEM needs one closed solid"
                .to_string(),
        }));
    }

    // Every region must be a usable solid (open / inverted / a face ⇒ a defective case,
    // reported before any tool runs). `volume` first, so a stale handle stays an Err.
    let regions: Vec<(FemRegionKind, &str, Handle)> = case
        .fixtures
        .iter()
        .map(|f| (FemRegionKind::Fixture, f.name.as_str(), f.region))
        .chain(
            case.forces
                .iter()
                .map(|f| (FemRegionKind::Force, f.name.as_str(), f.region)),
        )
        .collect();
    for &(kind, name, region) in &regions {
        backend.volume(region)?;
        if let Err(e) = backend.classify_points(region, &[[0.0; 3]], FEM_REGION_TOLERANCE) {
            return Ok(FemOutcome::Invalid(FemInvalid::BadRegion {
                kind,
                name: name.to_string(),
                detail: e.message,
            }));
        }
    }

    let tools = match backend.fem.tools() {
        Ok(t) => t,
        Err(e) => return Ok(map_error(e)),
    };
    let config = backend.fem.config().clone();

    // Geometry identities: the part's and every region's STEP bytes.
    let dir = scratch(&config)?;
    let part_step = step_bytes(backend, case.part, dir.path(), "part.step")?;
    let mut keys: Vec<(String, Handle)> = Vec::new();
    for &(_, _, region) in &regions {
        if keys.iter().any(|(_, h)| *h == region) {
            continue;
        }
        let bytes = step_bytes(backend, region, dir.path(), "region.step")?;
        let key = format!(
            "{REGION_RULE};tol={FEM_REGION_TOLERANCE:e};sha256={}",
            hex(&Sha256::digest(&bytes))
        );
        keys.push((key, region));
    }
    drop(dir);
    let key_of = |h: Handle| {
        keys.iter()
            .find(|(_, r)| *r == h)
            .map(|(k, _)| k.clone())
            .unwrap_or_default()
    };

    let mut load = LoadCase::new(case.name.clone());
    for f in &case.fixtures {
        load = load.fix(f.name.clone(), FacetSelector::external(key_of(f.region)));
    }
    for f in &case.forces {
        load = load.force(
            f.name.clone(),
            FacetSelector::external(key_of(f.region)),
            f.force,
        );
    }
    let material = Material {
        name: case.material.name.clone(),
        youngs_modulus: case.material.youngs_modulus,
        poisson_ratio: case.material.poisson_ratio,
        tensile_strength_xy: case.material.tensile_strength_xy,
        tensile_strength_z: case.material.tensile_strength_z,
    };
    let print = PrintModel {
        perimeters: case.print.perimeters,
        line_width: case.print.line_width,
        infill: case.print.infill,
        infill_exponent: case.print.infill_exponent,
        build_axis: case.print.build_axis,
    };
    let (mesh_size, auto) = match case.mesh.size {
        Some(h) => (h, false),
        None => (
            auto_mesh_size(
                backend,
                case.part,
                case.mesh.refinement,
                case.limits.element_cap,
            )?,
            true,
        ),
    };
    let settings = Settings {
        mesh_size,
        limits: Limits {
            element_cap: case.limits.element_cap,
            timeout: case.limits.timeout,
        },
        convergence: ConvergencePolicy {
            refinement: case.mesh.refinement,
            stress_tolerance: DEFAULT_STRESS_TOLERANCE,
            deflection_tolerance: DEFAULT_DEFLECTION_TOLERANCE,
        },
        exclusion: FixtureExclusion::MeshSize,
    };
    let geometry = Geometry::Step(part_step);
    let problem = Problem {
        geometry: &geometry,
        case: &load,
        material: &material,
        print: &print,
    };

    let mut engine = Engine::new(tools).keep_work_dirs(config.keep_work_dirs);
    if let Some(root) = &config.work_root {
        engine = engine.with_work_root(root.clone());
    }
    // A cache directory that cannot be created is skipped (the analysis still runs):
    // a read-only home must not turn every FEM check INDETERMINATE.
    if let Some(dir) = &config.cache_dir {
        if std::fs::create_dir_all(dir).is_ok() {
            engine = engine.with_cache(ResultCache::new(dir.clone()));
        }
    }
    let mut classifier = RegionClassifier {
        backend,
        regions: &keys,
    };
    let analysis = match engine.analyze_with(&problem, &settings, &mut classifier) {
        Ok(a) => a,
        Err(e) => return Ok(map_error(e)),
    };

    let vtu = case.vtu.as_ref().map(|path| write_vtu(&analysis, path));
    let run = run_of(&analysis, auto, vtu);
    Ok(match &analysis.convergence {
        Convergence::Converged(r) => FemOutcome::Measured(Box::new(FemReport {
            case: analysis.case.clone(),
            max_von_mises: extremum(&r.max_von_mises),
            max_interlayer: layer_peak(&r.max_interlayer),
            max_layer_normal: extremum(&r.max_layer_normal),
            max_layer_shear: extremum(&r.max_layer_shear),
            safety_factor: safety_factor(&r.safety_factor),
            max_deflection: extremum(&r.max_deflection),
            bound: match r.bound {
                Bound::Settled => FemBound::Settled,
                Bound::MeshLimitedUpperBound {
                    von_mises,
                    interlayer,
                    deflection,
                } => FemBound::MeshLimitedUpperBound {
                    von_mises,
                    interlayer,
                    deflection,
                },
            },
            changes: FemChanges {
                von_mises: r.changes.von_mises,
                interlayer: r.changes.interlayer,
                deflection: r.changes.deflection,
            },
            fixture_rim_governs: r.fixture_rim_governs,
            run,
        })),
        Convergence::NonConverged(nc) => {
            FemOutcome::Indeterminate(Box::new(FemIndeterminate::NonConverged {
                quantity: match nc.quantity {
                    Quantity::MaxVonMises => FemQuantity::MaxVonMises,
                    Quantity::MaxInterlayer => FemQuantity::MaxInterlayer,
                    Quantity::MaxDeflection => FemQuantity::MaxDeflection,
                },
                coarse: nc.coarse,
                refined: nc.refined,
                relative_change: nc.relative_change,
                tolerance: nc.tolerance,
                location: nc.location,
                run: Box::new(run),
            }))
        }
    })
}

/// Write the refined level's fields to `path` (parent directories created).
fn write_vtu(analysis: &Analysis, path: &Path) -> FemVtu {
    let mut error = None;
    if let Some(parent) = path.parent().filter(|p| !p.as_os_str().is_empty()) {
        if let Err(e) = std::fs::create_dir_all(parent) {
            error = Some(format!("cannot create {}: {e}", parent.display()));
        }
    }
    if error.is_none() {
        if let Err(e) = datum_fem::write_vtu(&analysis.refined, path) {
            error = Some(e.to_string());
        }
    }
    FemVtu {
        path: path.to_path_buf(),
        error,
    }
}

fn zone(z: Zone) -> FemZone {
    match z {
        Zone::Shell => FemZone::Shell,
        Zone::Infill => FemZone::Infill,
    }
}

fn mode(d: StressDirection) -> FemStressMode {
    match d {
        StressDirection::InPlane => FemStressMode::InPlane,
        StressDirection::LayerNormal => FemStressMode::LayerNormal,
        StressDirection::LayerShear => FemStressMode::LayerShear,
    }
}

fn extremum(e: &Extremum) -> FemExtremum {
    FemExtremum {
        value: e.value,
        location: e.location,
        zone: e.zone.map(zone),
    }
}

fn layer_peak(p: &LayerPeak) -> FemLayerPeak {
    FemLayerPeak {
        value: p.value,
        normal: p.normal,
        shear: p.shear,
        location: p.location,
        zone: zone(p.zone),
        mode: mode(p.mode()),
    }
}

fn safety_factor(s: &SafetyFactor) -> FemSafetyFactor {
    FemSafetyFactor {
        value: s.value,
        location: s.location,
        zone: zone(s.zone),
        mode: mode(s.direction),
        stress: s.stress,
        strength: s.strength,
        at_fixture_rim: s.at_fixture_rim,
    }
}

fn level(s: &Solution) -> FemLevel {
    FemLevel {
        mesh_size: s.mesh_size,
        nodes: s.nodes,
        elements: s.elements,
        shell_elements: s.shell_elements,
        infill_elements: s.infill_elements,
        mixed_elements: s.mixed_elements,
        excluded_nodes: s.excluded_nodes,
        timings: FemTimings {
            mesh: s.timings.mesh,
            setup: s.timings.setup,
            solve: s.timings.solve,
            post: s.timings.post,
        },
    }
}

fn run_of(a: &Analysis, auto_mesh_size: bool, vtu: Option<FemVtu>) -> FemRun {
    FemRun {
        coarse: level(&a.coarse),
        refined: level(&a.refined),
        auto_mesh_size,
        exclusion_distance: a.refined.exclusion_distance,
        fixtures: a
            .refined
            .fixtures
            .iter()
            .map(|f| FemFixtureReport {
                name: f.name.clone(),
                facets: f.facets,
                nodes: f.nodes,
                area: f.area,
            })
            .collect(),
        forces: a
            .refined
            .forces
            .iter()
            .map(|f| FemForceReport {
                name: f.name.clone(),
                facets: f.facets,
                area: f.area,
                requested: f.requested,
                applied: f.applied,
                fixture_share: f.fixture_share,
            })
            .collect(),
        gmsh_version: a.gmsh_version.clone(),
        ccx_version: a.ccx_version.clone(),
        elapsed: a.elapsed,
        from_cache: a.from_cache,
        vtu,
    }
}

fn region_kind(k: RegionKind) -> FemRegionKind {
    match k {
        RegionKind::Fixture => FemRegionKind::Fixture,
        RegionKind::Force => FemRegionKind::Force,
    }
}

fn tool(t: ToolKind) -> FemTool {
    match t {
        ToolKind::Gmsh => FemTool::Gmsh,
        ToolKind::Ccx => FemTool::Ccx,
    }
}

/// Map every `datum-fem` failure to the outcome lattice: "could not measure" ⇒
/// INDETERMINATE, a defect of the supplied case ⇒ INVALID (exhaustive: a new
/// `FemError` variant must be classified here).
pub(crate) fn map_error(e: FemError) -> FemOutcome {
    let message = e.to_string();
    let indeterminate = |i: FemIndeterminate| FemOutcome::Indeterminate(Box::new(i));
    match e {
        FemError::ToolNotFound {
            tool: t,
            searched,
            hint,
        } => indeterminate(FemIndeterminate::ToolMissing {
            tool: tool(t),
            searched,
            hint: hint.to_string(),
        }),
        FemError::ToolUnusable {
            tool: t,
            path,
            detail,
        } => indeterminate(FemIndeterminate::ToolUnusable {
            tool: tool(t),
            path,
            detail,
            hint: INSTALL_HINT.to_string(),
        }),
        FemError::Timeout { stage, limit } => indeterminate(FemIndeterminate::Timeout {
            stage: match stage {
                Stage::VersionProbe => FemStage::VersionProbe,
                Stage::Mesh => FemStage::Mesh,
                Stage::Solve => FemStage::Solve,
            },
            limit,
        }),
        FemError::ElementCapExceeded {
            count,
            cap,
            estimated,
        } => indeterminate(FemIndeterminate::ElementCap {
            count,
            cap,
            estimated,
        }),
        FemError::MeshFailed { detail } => indeterminate(FemIndeterminate::MeshFailed { detail }),
        FemError::SolverFailed { detail } => {
            indeterminate(FemIndeterminate::SolverFailed { detail })
        }
        FemError::Parse { .. }
        | FemError::Io { .. }
        | FemError::Cache { .. }
        | FemError::Export { .. }
        | FemError::SelectorFailed { .. } => {
            indeterminate(FemIndeterminate::Failed { detail: message })
        }
        FemError::InvalidInput { what } => FemOutcome::Invalid(FemInvalid::InvalidInput { what }),
        FemError::EmptySelection { kind, name } => FemOutcome::Invalid(FemInvalid::EmptyRegion {
            kind: region_kind(kind),
            name,
        }),
        FemError::NoFixture => FemOutcome::Invalid(FemInvalid::NoFixture),
        FemError::NoLoad => FemOutcome::Invalid(FemInvalid::NoLoad),
        FemError::LoadAbsorbedByFixture {
            name,
            applied_fraction,
        } => FemOutcome::Invalid(FemInvalid::LoadAbsorbedByFixture {
            name,
            applied_fraction,
        }),
        FemError::Unconstrained {
            component,
            elements,
            location,
        } => FemOutcome::Invalid(FemInvalid::Unconstrained {
            component,
            elements,
            location,
        }),
        FemError::ExclusionCoversModel { distance } => {
            FemOutcome::Invalid(FemInvalid::ExclusionCoversModel { distance })
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn core_defaults_mirror_datum_fem() {
        use datum_core::geom::fem::*;
        assert_eq!(FEM_DEFAULT_REFINEMENT, datum_fem::DEFAULT_REFINEMENT);
        assert_eq!(FEM_DEFAULT_ELEMENT_CAP, datum_fem::DEFAULT_ELEMENT_CAP);
        assert_eq!(FEM_DEFAULT_TIMEOUT, datum_fem::DEFAULT_TIMEOUT);
        assert_eq!(
            FEM_DEFAULT_INFILL_EXPONENT,
            datum_fem::DEFAULT_INFILL_STIFFNESS_EXPONENT
        );
    }

    #[test]
    fn round_sig_is_three_significant_digits() {
        assert_eq!(round_sig(2.380952, 3), 2.38);
        assert_eq!(round_sig(0.0123456, 3), 0.0123);
        assert_eq!(round_sig(1234.5, 3), 1230.0);
    }

    #[test]
    fn every_fem_error_maps_to_the_lattice() {
        let ind = |e: FemError| matches!(map_error(e), FemOutcome::Indeterminate(_));
        let inv = |e: FemError| matches!(map_error(e), FemOutcome::Invalid(_));
        assert!(ind(FemError::ToolNotFound {
            tool: ToolKind::Gmsh,
            searched: "PATH".into(),
            hint: INSTALL_HINT,
        }));
        assert!(ind(FemError::Timeout {
            stage: Stage::Solve,
            limit: std::time::Duration::from_secs(1),
        }));
        assert!(ind(FemError::SelectorFailed {
            kind: RegionKind::Force,
            name: "tip".into(),
            detail: "x".into(),
        }));
        assert!(inv(FemError::NoFixture));
        assert!(inv(FemError::EmptySelection {
            kind: RegionKind::Fixture,
            name: "root".into(),
        }));
        assert!(inv(FemError::InvalidInput { what: "x".into() }));
        // The datum-fem split and ours agree.
        for e in [
            FemError::MeshFailed { detail: "x".into() },
            FemError::NoLoad,
            FemError::ExclusionCoversModel { distance: 1.0 },
            FemError::Cache { detail: "x".into() },
        ] {
            assert_eq!(e.is_indeterminate(), ind(e.clone()), "{e:?}");
        }
    }
}
