use std::path::Path;

use crate::assembly::{build_graph, solve, Transform};
use crate::diag::Diagnostic;
use crate::geom::{
    lower_with_placements, placement_of, FemCase, FemFixture, FemForce, FemLeafGauge, FemOutcome,
    FemVtu, GeometryBackend, GeometryError, GeometryResult, Handle,
};
use crate::ir::{Design, PartManufacturing, ShapeId};
use crate::mechanism::place;
use crate::process::BuiltinProcess;
use crate::spring::{SpringBindings, SpringSiteId};
use crate::spring_pose::{general::Body, printed::leaf_views, resolve_finished_poses, GeneralPose};

use super::{fem_material, fem_print};

/// A measured printed-spring cross-check, scoped to a single assembly view.
#[derive(Clone, Debug, PartialEq)]
pub struct SpringFemReport {
    pub site: SpringSiteId,
    pub analytical_displacement: f64,
    pub displacement: f64,
    pub strain_screen: f64,
    /// When present, the strain screen is the measured nominal leaf root
    /// strain and this is its analytical comparison.
    pub analytical_root_strain: Option<f64>,
    pub safety_factor: f64,
}

/// One requested spring's cross-check with the field export it produced.
#[derive(Clone, Debug, PartialEq)]
pub struct SpringFemCheck {
    pub result: Result<SpringFemReport, Diagnostic>,
    /// The VTU export requested with an output directory, once the solver ran:
    /// the written path, or the localized `E0811` that says why it was not
    /// written (the analysis itself still stands).
    pub vtu: Option<Result<std::path::PathBuf, Diagnostic>>,
    /// `result` is the finished-geometry checks' finding (its own code and
    /// severity) that stopped the FEM before it ran. The spring checks report the same finding, so a
    /// command that runs them as well need not print it a second time.
    pub geometry_finding: bool,
}

impl From<Result<SpringFemReport, Diagnostic>> for SpringFemCheck {
    fn from(result: Result<SpringFemReport, Diagnostic>) -> Self {
        Self {
            result,
            vtu: None,
            geometry_finding: false,
        }
    }
}

/// Why the shared finished-assembly precheck stopped before any FEM ran.
enum Blocked {
    /// The check could not be measured: reissued as `W0833` for every site.
    Unmeasured(String),
    /// The finished-geometry checks' own finding: it keeps its code and
    /// severity, so an error stays an error.
    Found(Diagnostic),
}

/// Run requested linear checks with the normal solid/region FEM pipeline.
/// An incomplete operating interval or an unavailable solution is unresolved.
pub fn check_springs(
    design: &Design,
    roots: &[ShapeId],
    run: bool,
    dir: Option<&Path>,
    backend: &mut impl GeometryBackend,
) -> Vec<SpringFemCheck> {
    if design.fem_springs.is_empty() {
        return Vec::new();
    }
    let mut seen = std::collections::BTreeSet::new();
    let roots = if roots.is_empty() {
        vec![design
            .scope_root
            .or_else(|| crate::history::assembly_root(design))]
    } else {
        roots
            .iter()
            .copied()
            .filter(|r| seen.insert(*r))
            .map(Some)
            .collect()
    };
    let mut out = Vec::new();
    for (view, root) in roots.into_iter().enumerate() {
        let scoped = crate::joint::scoped_design(design, root);
        let graph = build_graph(&scoped);
        let bindings = SpringBindings::new(&scoped, &graph);
        let requested: Vec<_> = scoped
            .fem_springs
            .iter()
            .copied()
            .filter(|id| {
                scoped
                    .spring_sites
                    .get(id.0)
                    .is_some_and(|s| matches!(bindings.resolve(s), Ok(Some(_))))
            })
            .collect();
        if requested.is_empty() {
            continue;
        }
        let failure = |id: SpringSiteId, message: &str| {
            let site = scoped.spring_sites.get(id.0);
            site.map_or_else(
                || Diagnostic::warning(message, crate::span::Span::new(0, 0)).with_code("W0833"),
                |s| s.diagnostic(&scoped, message, "W0833"),
            )
        };
        if !run {
            out.extend(requested.into_iter().map(|id| {
                SpringFemCheck::from(Err(failure(
                    id,
                    "requested printed spring FEM was not run (use --fem or datum simulate)",
                )))
            }));
            continue;
        }
        let mark = backend.arena_mark();
        let outcomes = (|| -> Result<_, Blocked> {
            let (_, placements) = lower_with_placements(&scoped, backend).map_err(|d| {
                Blocked::Unmeasured(d.first().map_or_else(
                    || "could not build the finished assembly".into(),
                    |d| d.message.clone(),
                ))
            })?;
            let members: Vec<_> = graph
                .parts
                .iter()
                .map(|p| placement_of(&placements, p.shape))
                .collect();
            let solved = solve(&scoped, &graph);
            let poses = resolve_finished_poses(&scoped, &graph, &solved, &members, backend);
            leaf_views(
                &scoped,
                &solved.placements,
                &poses.general,
                &members,
                backend,
            )
            .map_err(Blocked::Found)?;
            let motion = crate::motion_check::check_motion(&scoped, &graph, backend);
            if motion.status() != crate::discharge::Status::Pass {
                return Err(Blocked::Unmeasured(
                    "could not bound the operating load for printed spring FEM".into(),
                ));
            }
            Ok(requested
                .iter()
                .map(|&id| {
                    let Some(p) = poses.general.iter().find(|p| p.site == id) else {
                        return SpringFemCheck::from(Err(failure(
                            id,
                            "finished printed spring pose is unavailable for FEM",
                        )));
                    };
                    if let Err(d) = p
                        .lower_world(&scoped, backend)
                        .and_then(|body| p.bearing(&scoped, body, &members, backend))
                    {
                        return SpringFemCheck::from(Err(failure(id, &d.message)));
                    }
                    let length = motion
                        .sweeps
                        .iter()
                        .flat_map(|s| &s.springs)
                        .filter(|s| s.certified && s.site == id)
                        .map(|s| s.length[0])
                        .fold(p.length, f64::min);
                    let name = format!("spring-{}-pose-{}", id.0 + 1, view + 1);
                    let path = dir.map(|d| d.join(format!("{name}.vtu")));
                    let mut vtu = None;
                    let result =
                        run_case(&scoped, p, length, &members, name, path, &mut vtu, backend);
                    SpringFemCheck {
                        result,
                        vtu: vtu.map(|v| vtu_outcome(&scoped, id, v)),
                        geometry_finding: false,
                    }
                })
                .collect::<Vec<_>>())
        })();
        let mut checks: Vec<SpringFemCheck> = match outcomes {
            Ok(checks) => checks,
            Err(Blocked::Unmeasured(why)) => requested
                .iter()
                .map(|&id| SpringFemCheck::from(Err(failure(id, &why))))
                .collect(),
            Err(Blocked::Found(d)) => {
                // The finding names the site it is about; every other requested
                // site could not be checked because of it.
                let owner = requested.iter().position(|id| {
                    scoped
                        .spring_sites
                        .get(id.0)
                        .is_some_and(|s| s.span == d.span)
                });
                let blocked = format!("printed spring FEM was not run: {}", d.message);
                let finding = |d: Diagnostic| SpringFemCheck {
                    geometry_finding: true,
                    ..SpringFemCheck::from(Err(d))
                };
                let mut checks: Vec<SpringFemCheck> = requested
                    .iter()
                    .enumerate()
                    .map(|(i, &id)| {
                        if Some(i) == owner {
                            finding(d.clone())
                        } else {
                            SpringFemCheck::from(Err(failure(id, &blocked)))
                        }
                    })
                    .collect();
                if owner.is_none() {
                    checks.insert(0, finding(d));
                }
                checks
            }
        };
        // A failed arena reset leaves no measured result trustworthy. It
        // replaces a site's result instead of adding a second entry for it.
        if let Err(e) = backend.arena_truncate(mark) {
            for check in &mut checks {
                if let Ok(report) = &check.result {
                    check.result = Err(failure(report.site, &e.message));
                }
            }
        }
        out.extend(checks);
    }
    out
}

/// The outcome of a requested spring VTU export, localized at the spring.
fn vtu_outcome(
    design: &Design,
    id: SpringSiteId,
    vtu: FemVtu,
) -> Result<std::path::PathBuf, Diagnostic> {
    let Some(why) = vtu.error else {
        return Ok(vtu.path);
    };
    let message = format!(
        "VTU for spring #{} not written to {}: {why} (the analysis still stands)",
        id.0,
        vtu.path.display()
    );
    Err(design.spring_sites.get(id.0).map_or_else(
        || Diagnostic::error(message.clone(), crate::span::Span::new(0, 0)).with_code("E0811"),
        |s| s.diagnostic(design, message.clone(), "E0811"),
    ))
}

/// Run one site's cross-check. `written` receives the VTU export outcome as
/// soon as the solver produced one, whatever the verdict.
#[allow(clippy::too_many_arguments)]
fn run_case(
    design: &Design,
    p: &GeneralPose,
    length: f64,
    members: &[Option<Handle>],
    name: String,
    vtu: Option<std::path::PathBuf>,
    written: &mut Option<FemVtu>,
    backend: &mut impl GeometryBackend,
) -> Result<SpringFemReport, Diagnostic> {
    let unresolved = |why: String| p.diagnostic(design, why, "W0833");
    let geom = |e: GeometryError| unresolved(e.message);
    let span = design
        .spring_sites
        .get(p.site.0)
        .map(|s| s.span)
        .unwrap_or(crate::span::Span::new(0, 0));
    let (part, fixture, load, force, expected, limit, mfg, leaf_gauge) = match p.body {
        Body::Leaf(leaf) => {
            let delta = leaf.leaf.travel(length);
            if leaf.leaf.stem > 0.0 {
                return Err(unresolved(
                    "a leaf with a stem is outside the linear FEM cross-check".into(),
                ));
            }
            if delta > 0.05 * leaf.leaf.length {
                return Err(unresolved("leaf motion is outside the linear FEM cross-check (deflection > 5% of the span)".into()));
            }
            let host = members
                .get(p.members.a)
                .copied()
                .flatten()
                .ok_or_else(|| unresolved("relaxed integral leaf host is missing".into()))?;
            let part = place(backend, host, &p.frame.inverse()).map_err(geom)?;
            let bbox = backend.measure_bbox_tight(part).map_err(geom)?;
            let root = [
                bbox.min.map(|v| v - 0.01),
                [
                    -leaf.leaf.overlap / 2.0,
                    bbox.max[1] + 0.01,
                    bbox.max[2] + 0.01,
                ],
            ];
            // Even a supported overlap can expose side or end faces. Leave a
            // margin around the overlap so its faces and edges stay unclamped.
            let margin = 0.01;
            let y = leaf.leaf.width / 2.0 + margin;
            let z = leaf.leaf.thickness / 2.0 + margin;
            let exclude = region_box(
                backend,
                [[-leaf.leaf.overlap - margin, -y, -z], [margin, y, z]],
            )
            .map_err(geom)?;
            let fixture = region_box(backend, root).map_err(geom)?;
            let fixture = backend.cut(fixture, exclude).map_err(geom)?;
            let r = leaf.leaf.nose;
            let gauge = FemLeafGauge {
                length: leaf.leaf.length,
                width: leaf.leaf.width,
                thickness: leaf.leaf.thickness,
                nose_radius: r,
            };
            let load = [
                [leaf.leaf.length - r, -r, r - gauge.cap_height()],
                [leaf.leaf.length + r, r, r + 0.01],
            ];
            let limit = leaf.check(length).map_err(|(_, why)| unresolved(why))?.1;
            (
                part,
                fixture,
                region_box(backend, load).map_err(geom)?,
                leaf.leaf.rate(leaf.material) * delta,
                delta,
                limit,
                PartManufacturing {
                    process: Some(BuiltinProcess::Fdm),
                    material: Some(leaf.material),
                    fdm: Some(leaf.fdm),
                    laser_kerf: None,
                    print_up: leaf.up,
                    printer: None,
                },
                Some((gauge, leaf.leaf.strain(delta))),
            )
        }
        Body::PrintedCoil(mount) => {
            let c = mount.coil;
            let delta = c.free - length;
            if delta > (0.1 * c.free).min(0.05 * c.diameter) {
                return Err(unresolved("coil compression is outside the linear FEM cross-check (10% of free length or 5% of diameter)".into()));
            }
            let mut scratch = Design::default();
            let shape = c.geometry(&mut scratch, c.free, span);
            let (part, _) = crate::geom::lower_shape_to(&scratch, backend, shape).map_err(|d| {
                unresolved(d.first().map_or_else(
                    || "could not build relaxed coil".into(),
                    |d| d.message.clone(),
                ))
            })?;
            let reach = (c.diameter + c.width) / 2.0 + 0.1;
            let t = c.thickness * 0.25;
            let root = [[-reach, -reach, -0.01], [reach, reach, t]];
            let load = [[-reach, -reach, c.free - t], [reach, reach, c.free + 0.01]];
            let limit = c
                .limits(mount.fdm, length)
                .map_err(|(_, why)| unresolved(why))?
                .1;
            (
                part,
                region_box(backend, root).map_err(geom)?,
                region_box(backend, load).map_err(geom)?,
                c.force(length),
                delta,
                limit,
                PartManufacturing {
                    process: Some(BuiltinProcess::Fdm),
                    material: Some(c.material),
                    fdm: Some(mount.fdm),
                    laser_kerf: None,
                    print_up: c.print_up,
                    printer: None,
                },
                None,
            )
        }
        Body::Flexure { .. } => {
            return Err(unresolved(
                "living-hinge FEM needs a validated 3D load and fixture model".into(),
            ));
        }
        _ => {
            return Err(unresolved(
                "FEM spring cross-check requires a printed application".into(),
            ))
        }
    };
    let material = fem_material(&mfg)
        .ok_or_else(|| unresolved("printed spring FEM has no material data".into()))?;
    let e = material.youngs_modulus;
    let case = FemCase {
        name,
        part,
        material,
        print: fem_print(&mfg),
        fixtures: vec![FemFixture {
            name: "fixed root or seat".into(),
            region: fixture,
        }],
        forces: vec![FemForce {
            name: "working crown or seat".into(),
            region: load,
            force: [0.0, 0.0, -force],
        }],
        mesh: Default::default(),
        limits: Default::default(),
        vtu,
    };
    if let Some((gauge, analytic_strain)) = leaf_gauge {
        let run = backend.structural_leaf(&case, gauge).map_err(geom)?;
        *written = run.vtu;
        let [coarse, refined] = run.levels.map_err(geom)?;
        let strain = coarse.root_strain.max(refined.root_strain);
        let displacement = coarse.deflection.max(refined.deflection);
        let safety_factor = coarse
            .observed_safety_factor
            .min(refined.observed_safety_factor);
        if !settled([coarse.root_strain, refined.root_strain], 0.10)
            || !settled([coarse.deflection, refined.deflection], 0.05)
        {
            return Err(unresolved(format!("printed leaf FEM did not settle on both meshes (root strain {:.6} / {:.6}, deflection {:.6} / {:.6} mm)", coarse.root_strain, refined.root_strain, coarse.deflection, refined.deflection)));
        }
        if ![coarse, refined].iter().all(|level| {
            agrees(level.root_strain, analytic_strain) && agrees(level.deflection, expected)
        }) {
            return Err(unresolved(format!("printed leaf FEM does not corroborate the model (root strain FEM {strain:.6}, analytic {analytic_strain:.6}; deflection FEM {displacement:.6} mm, analytic {expected:.6} mm)")));
        }
        if strain > limit {
            return Err(p.diagnostic(design, format!("printed leaf nominal root strain {strain:.6} exceeds the repeated limit {limit:.6}"), "E0835"));
        }
        if !safety_factor.is_finite() || safety_factor < 1.0 {
            return Err(unresolved(format!("printed leaf whole-body stress exceeds the material screen on a mesh (observed safety factor {safety_factor:.6})")));
        }
        return Ok(SpringFemReport {
            site: p.site,
            analytical_displacement: expected,
            displacement,
            strain_screen: strain,
            analytical_root_strain: Some(analytic_strain),
            safety_factor,
        });
    }
    let result = backend.structural(&case).map_err(geom)?;
    *written = result.vtu().cloned();
    let report = match result {
        FemOutcome::Measured(r) => r,
        FemOutcome::Invalid(why) => {
            return Err(unresolved(format!(
                "printed spring FEM region could not be resolved: {why:?}"
            )))
        }
        FemOutcome::Indeterminate(why) => {
            return Err(unresolved(format!(
                "printed spring FEM is unresolved: {why:?}"
            )))
        }
    };
    let displacement = report.max_deflection.value;
    // The general solver already measures both meshes. It reports their
    // maximum and the signed change normalized by that maximum.
    let smaller = displacement * (1.0 - report.changes.deflection.abs());
    if !settled([smaller, displacement], 0.05) {
        return Err(unresolved(format!(
            "printed coil FEM displacement did not settle on both meshes ({smaller:.6} / {displacement:.6} mm)"
        )));
    }
    if ![smaller, displacement]
        .into_iter()
        .all(|measured| agrees(measured, expected))
    {
        return Err(unresolved(format!(
            "printed coil FEM does not corroborate the model (deflection FEM {smaller:.6} / {displacement:.6} mm, analytic {expected:.6} mm, tolerance 20%)"
        )));
    }
    let strain = report.max_von_mises.value.max(report.max_interlayer.value) / e;
    if !(strain.is_finite() && strain > 0.0 && report.safety_factor.value.is_finite()) {
        return Err(unresolved(
            "printed spring FEM returned no finite loaded response".into(),
        ));
    }
    if strain > limit || report.safety_factor.value < 1.0 {
        return Err(p.diagnostic(design, format!("printed spring FEM strain screen {strain:.6} exceeds the repeated limit {limit:.6}, or the material bond limit fails"), "E0835"));
    }
    Ok(SpringFemReport {
        site: p.site,
        analytical_displacement: expected,
        displacement,
        strain_screen: strain,
        analytical_root_strain: None,
        safety_factor: report.safety_factor.value,
    })
}

fn region_box(
    backend: &mut impl GeometryBackend,
    [lo, hi]: [[f64; 3]; 2],
) -> GeometryResult<Handle> {
    let [dx, dy, dz] = std::array::from_fn(|i| hi[i] - lo[i]);
    let region = backend.box3(dx, dy, dz)?;
    place(
        backend,
        region,
        &Transform::translation(lo[0], lo[1], lo[2]),
    )
}

fn settled([a, b]: [f64; 2], tolerance: f64) -> bool {
    [a, b].into_iter().all(|v| v.is_finite() && v > 0.0) && (a - b).abs() <= tolerance * a.max(b)
}

fn agrees(measured: f64, analytic: f64) -> bool {
    (measured - analytic).abs() <= 0.20 * analytic
}
