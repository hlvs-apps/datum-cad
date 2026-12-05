//! Geometry checks shared by verification and the CAD export entry points.
use datum_core::assembly::build_graph_for;
use datum_core::assembly_export::panel_nut_sites;
#[cfg(feature = "occt")]
use datum_core::diag::render_all_mapped;
use datum_core::diag::SourceMap;
use datum_core::ir::{Design, NutRef, ShapeId};
use std::collections::BTreeMap;
use std::process::ExitCode;

pub fn verify(design: &Design, roots: &[ShapeId], source: &SourceMap) -> Result<(), ExitCode> {
    let manufacturing = &design.manufacturing;
    if manufacturing.default_process.as_deref() != Some("laser_cut")
        && !design
            .emitted_manufacturing
            .values()
            .any(|p| p.manufacturing.laser_kerf.is_some())
        && !manufacturing
            .parts
            .values()
            .any(|p| p.process.as_deref() == Some("laser_cut"))
    {
        return Ok(());
    }

    let resolver = design.manufacturing_resolver();
    let mut plates = BTreeMap::new();
    for &root in roots {
        let graph = build_graph_for(design, root);
        let nuts = panel_nut_sites(design, &graph)
            .into_iter()
            .filter_map(|s| match s.nut.nut {
                NutRef::Solid(shape) => Some(shape),
                NutRef::Standard(_) => None,
            });
        for shape in graph.parts.iter().map(|p| p.shape).chain(nuts) {
            let m = resolver.part(shape);
            if let Some(kerf) = m.laser_kerf.filter(|_| !design.is_reference(shape)) {
                plates.insert(shape, (m.print_up, kerf.value));
            }
        }
    }
    if plates.is_empty() {
        return Ok(());
    }
    #[cfg(not(feature = "occt"))]
    {
        let _ = source;
        eprintln!("laser plate verification requires OCCT");
        Err(ExitCode::from(crate::EXIT_INDETERMINATE))
    }
    #[cfg(feature = "occt")]
    {
        let count = plates.len();
        let mut backend = datum_occt::OcctBackend::new();
        for (shape, (up, kerf)) in plates {
            let result = datum_core::geom::lower_shape_to(design, &mut backend, shape).and_then(
                |(handle, _)| {
                    profile(&mut backend, handle, up, kerf).map_err(|e| {
                        vec![e
                            .with_code("E0512")
                            .into_diagnostic(design.shapes[shape.0].span)]
                    })
                },
            );
            if let Err(diags) = result {
                eprint!("{}", render_all_mapped(&diags, source));
                return Err(ExitCode::FAILURE);
            }
        }
        println!(
            "laser cutting: verified {count} plate(s) for through cutting at the declared kerf"
        );
        Ok(())
    }
}

#[cfg(feature = "occt")]
pub fn profile(
    backend: &mut impl datum_core::geom::GeometryBackend,
    handle: datum_core::geom::Handle,
    up: [f64; 3],
    kerf_mm: f64,
) -> datum_core::geom::GeometryResult<datum_core::laser::CutProfile> {
    let oriented = match datum_core::process::print_rotation(up) {
        Some(([x, y, z], angle)) => backend.rotate(handle, x, y, z, angle)?,
        None => handle,
    };
    backend.laser_profile(oriented, kerf_mm)
}

/// Write one checked profile atomically. The directory exporter stages its two
/// formats together with the other deliverables instead.
#[cfg(feature = "occt")]
pub fn write_single(
    design: &Design,
    emitted: Option<ShapeId>,
    backend: &mut impl datum_core::geom::GeometryBackend,
    handle: datum_core::geom::Handle,
    output: &std::path::Path,
    extension: &str,
) -> Result<String, Vec<datum_core::Diagnostic>> {
    use std::io::Write;
    let plate = emitted
        .filter(|&root| {
            !design.is_reference(root) && datum_core::assembly::leaf_members(design, root) == [root]
        })
        .and_then(|root| {
            let m = design.part_manufacturing(root);
            m.laser_kerf.map(|k| (m.print_up, k.value))
        });
    let span = emitted
        .map(|s| design.shapes[s.0].span)
        .unwrap_or(datum_core::Span::new(0, 0));
    let (up, kerf) = plate.ok_or_else(|| {
        vec![datum_core::Diagnostic::error(
            "a cutter file requires one laser_cut plate; use datum export for assemblies",
            span,
        )
        .with_code("E0512")]
    })?;
    let profile = profile(backend, handle, up, kerf)
        .map_err(|e| vec![e.with_code("E0512").into_diagnostic(span)])?;
    let content = if extension == "svg" {
        profile.svg()
    } else {
        profile.dxf()
    };
    let io_error = |e: std::io::Error| {
        vec![datum_core::Diagnostic::error(
            format!("could not write {}: {e}", output.display()),
            span,
        )
        .with_code("E0510")]
    };
    let mut staged =
        tempfile::NamedTempFile::new_in(output.parent().unwrap_or(std::path::Path::new(".")))
            .map_err(io_error)?;
    staged.write_all(content.as_bytes()).map_err(io_error)?;
    staged.persist(output).map_err(|e| io_error(e.error))?;
    Ok(format!(
        "OK: wrote {} (laser cut, {} mm stock)",
        output.display(),
        datum_core::ir::format_value(profile.thickness_mm)
    ))
}
