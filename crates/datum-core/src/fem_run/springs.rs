use std::path::Path;

use crate::assembly::{build_graph, solve, Transform};
use crate::diag::Diagnostic;
use crate::geom::{
    lower_with_placements, placement_of, FemCase, FemFixture, FemForce, FemOutcome,
    GeometryBackend, GeometryError, Handle,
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
    pub safety_factor: f64,
}

/// Run requested linear checks with the normal solid/region FEM pipeline.
/// An incomplete operating interval or an unavailable solution is unresolved.
pub fn check_springs(
    design: &Design,
    roots: &[ShapeId],
    run: bool,
    dir: Option<&Path>,
    backend: &mut impl GeometryBackend,
) -> Vec<Result<SpringFemReport, Diagnostic>> {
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
                Err(failure(
                    id,
                    "requested printed spring FEM was not run (use --fem or datum simulate)",
                ))
            }));
            continue;
        }
        let mark = backend.arena_mark();
        let outcomes = (|| -> Result<_, String> {
            let (_, placements) = lower_with_placements(&scoped, backend).map_err(|d| {
                d.first().map_or_else(
                    || "could not build the finished assembly".into(),
                    |d| d.message.clone(),
                )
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
            .map_err(|d| d.message)?;
            let motion = crate::motion_check::check_motion(&scoped, &graph, backend);
            if motion.status() != crate::discharge::Status::Pass {
                return Err("could not bound the operating load for printed spring FEM".into());
            }
            Ok(requested
                .iter()
                .map(|&id| {
                    let Some(p) = poses.general.iter().find(|p| p.site == id) else {
                        return Err(failure(
                            id,
                            "finished printed spring pose is unavailable for FEM",
                        ));
                    };
                    p.lower_world(&scoped, backend)
                        .and_then(|body| p.bearing(&scoped, body, &members, backend))
                        .map_err(|d| failure(id, &d.message))?;
                    let length = motion
                        .sweeps
                        .iter()
                        .flat_map(|s| &s.springs)
                        .filter(|s| s.certified && s.site == id)
                        .map(|s| s.length[0])
                        .fold(p.length, f64::min);
                    let name = format!("spring-{}-pose-{}", id.0 + 1, view + 1);
                    let path = dir.map(|d| d.join(format!("{name}.vtu")));
                    run_case(&scoped, p, length, &members, name, path, backend)
                })
                .collect::<Vec<_>>())
        })();
        if let Err(e) = backend.arena_truncate(mark) {
            out.extend(requested.iter().map(|&id| Err(failure(id, &e.message))));
        }
        match outcomes {
            Ok(outcomes) => out.extend(outcomes),
            Err(why) => out.extend(requested.into_iter().map(|id| Err(failure(id, &why)))),
        }
    }
    out
}

fn run_case(
    design: &Design,
    p: &GeneralPose,
    length: f64,
    members: &[Option<Handle>],
    name: String,
    vtu: Option<std::path::PathBuf>,
    backend: &mut impl GeometryBackend,
) -> Result<SpringFemReport, Diagnostic> {
    let unresolved = |why: String| p.diagnostic(design, why, "W0833");
    let geom = |e: GeometryError| unresolved(e.message);
    let span = design
        .spring_sites
        .get(p.site.0)
        .map(|s| s.span)
        .unwrap_or(crate::span::Span::new(0, 0));
    let (part, region_bounds, force, expected, limit, mfg) = match p.body {
        Body::Leaf(leaf) => {
            let delta = leaf.leaf.nose - length;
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
            let r = leaf.leaf.nose;
            let load = [
                [leaf.leaf.length - r, -r, r * 0.65],
                [leaf.leaf.length + r, r, r + 0.01],
            ];
            let limit = leaf.check(length).map_err(|(_, why)| unresolved(why))?.1;
            (
                part,
                [root, load],
                leaf.leaf.rate(leaf.material) * delta,
                delta,
                limit,
                PartManufacturing {
                    process: Some(BuiltinProcess::Fdm),
                    material: Some(leaf.material),
                    fdm: Some(leaf.fdm),
                    print_up: leaf.up,
                },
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
                [root, load],
                c.force(length),
                delta,
                limit,
                PartManufacturing {
                    process: Some(BuiltinProcess::Fdm),
                    material: Some(c.material),
                    fdm: Some(mount.fdm),
                    print_up: c.print_up,
                },
            )
        }
        _ => {
            return Err(unresolved(
                "FEM spring cross-check requires a printed application".into(),
            ))
        }
    };
    let mut regions = Vec::new();
    for [lo, hi] in region_bounds {
        let [dx, dy, dz] = std::array::from_fn(|i| hi[i] - lo[i]);
        let region = backend.box3(dx, dy, dz).map_err(geom)?;
        regions.push(
            place(
                backend,
                region,
                &Transform {
                    trans: lo,
                    ..Transform::IDENTITY
                },
            )
            .map_err(geom)?,
        );
    }
    let [fixture, load] = regions.as_slice() else {
        return Err(unresolved(
            "could not resolve both printed spring FEM regions".into(),
        ));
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
            region: *fixture,
        }],
        forces: vec![FemForce {
            name: "working crown or seat".into(),
            region: *load,
            force: [0.0, 0.0, -force],
        }],
        mesh: Default::default(),
        limits: Default::default(),
        vtu,
    };
    let result = backend.structural(&case).map_err(geom)?;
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
    let strain = report.max_von_mises.value.max(report.max_interlayer.value) / e;
    if !(displacement.is_finite() && displacement > 0.0 && strain.is_finite() && strain > 0.0) {
        return Err(unresolved(
            "printed spring FEM returned no finite loaded response".into(),
        ));
    }
    if strain > limit || report.safety_factor.value < 1.0 {
        return Err(p.diagnostic(design, format!("printed spring FEM strain screen {strain:.6} exceeds the repeated limit {limit:.6}, or the material bond limit fails"), "E0835"));
    }
    if !(0.5 * expected..=2.0 * expected).contains(&displacement) {
        return Err(unresolved(format!("FEM displacement {displacement:.6} mm does not corroborate the analytic {expected:.6} mm within a factor of two")));
    }
    Ok(SpringFemReport {
        site: p.site,
        analytical_displacement: expected,
        displacement,
        strain_screen: strain,
        safety_factor: report.safety_factor.value,
    })
}
