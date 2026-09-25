//! Opt-in real-scan benchmark and printable insertion fixture.
//! Run under scripts/with-memory-limit.sh, or Docker's equivalent 20 GB cap.
use datum_core::geom::{GeometryBackend, TriMesh};
use datum_occt::OcctBackend;
use manifold_csg::{Manifold, MeshGL64};
use std::{path::PathBuf, time::Instant};

fn manifold(mesh: TriMesh) -> Result<Manifold, Box<dyn std::error::Error>> {
    let points: Vec<f64> = mesh.positions.into_iter().flatten().collect();
    let indices: Vec<u64> = mesh.tris.into_iter().flatten().map(u64::from).collect();
    Ok(Manifold::from_meshgl64(
        &MeshGL64::new(&points, 3, &indices)?.merge(),
    )?)
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.len() != 2 && args.len() != 5 && args.len() != 7 {
        return Err(
            "usage: camera_sweep INPUT.step OUTPUT_DIR [DX DY DZ [CLEARANCE_MM TOLERANCE_MM]]"
                .into(),
        );
    }
    let input = PathBuf::from(&args[0]);
    let output = PathBuf::from(&args[1]);
    let direction = if args.len() >= 5 {
        [args[2].parse::<f64>()?, args[3].parse()?, args[4].parse()?]
    } else {
        [0., 0., 1.]
    };
    let clearance = if args.len() == 7 {
        args[5].parse::<f64>()?
    } else {
        0.3
    };
    let tolerance = if args.len() == 7 {
        args[6].parse::<f64>()?
    } else {
        0.1
    };
    let norm = direction[0].hypot(direction[1]).hypot(direction[2]);
    if !norm.is_finite()
        || norm <= 0.
        || !clearance.is_finite()
        || clearance < 0.
        || !tolerance.is_finite()
        || tolerance < 0.00001
    {
        return Err("invalid direction, clearance, or tolerance".into());
    }
    let direction = direction.map(|x| x / norm);
    std::fs::create_dir_all(&output)?;
    let now = Instant::now();
    let mut b = OcctBackend::new();
    let (raw, hash) = b.import_step(&input)?;
    eprintln!("Imported camera in {:.2}s", now.elapsed().as_secs_f64());
    // Print with a flat base: rotate the chosen original withdrawal direction to
    // +Z. The camera and fixture use the same rigid frame; no scaling is applied.
    let (ax, ay, az, angle) = datum_core::insertion::align_z_to(direction);
    let raw = if angle.abs() > 1e-12 {
        b.rotate(raw, ax, ay, az, -angle)?
    } else {
        raw
    };
    let bounds = b.measure_bbox(raw)?;
    let size = std::array::from_fn::<_, 3, _>(|i| bounds.max[i] - bounds.min[i]);
    let wall = 4.;
    let floor = wall + clearance + tolerance;
    let insert = b.translate(
        raw,
        wall - bounds.min[0],
        wall - bounds.min[1],
        floor - bounds.min[2],
    )?;
    let height = floor + size[2] * 0.6;
    let travel = height + 10.;
    let base = b.box3(size[0] + 2. * wall, size[1] + 2. * wall, height)?;
    // Keep a normal DSL recipe beside the print, including a local asset copy
    // so import_geometry's project-root sandbox remains intact.
    let aligned = if angle.abs() > 1e-12 {
        format!(
            "rotate(camera_asset, {ax:.16}, {ay:.16}, {az:.16}, {:.16}rad)",
            -angle
        )
    } else {
        "camera_asset".to_owned()
    };
    let recipe = format!(
        "// Original withdrawal direction: {direction:?}\n\
         import_geometry camera_asset \"camera_source.step\";\n\
         fn main() {{\n    process fdm;\n\
             let camera = move({aligned}, {:.12}mm, {:.12}mm, {:.12}mm);\n\
             let cutter = swept_volume(camera, 0, 0, 1, {travel:.12}mm, {clearance:.12}mm, {tolerance:.12}mm);\n\
             emit cut(box({:.12}mm, {:.12}mm, {height:.12}mm), cutter);\n}}\n",
        wall-bounds.min[0],wall-bounds.min[1],floor-bounds.min[2],size[0]+2.*wall,size[1]+2.*wall
    );
    let asset_copy = output.join("camera_source.step");
    if !asset_copy.exists() || std::fs::canonicalize(&asset_copy)? != std::fs::canonicalize(&input)?
    {
        std::fs::copy(&input, asset_copy)?;
    }
    std::fs::write(output.join("design.datum"), recipe)?;
    eprintln!("Camera dimensions {size:?}mm; body height {height:.3}mm; travel {travel:.3}mm");
    let cutter = b.swept_volume(insert, [0., 0., 1.], travel, clearance, tolerance)?;
    eprintln!(
        "Certified sweep completed at {:.2}s",
        now.elapsed().as_secs_f64()
    );
    let fixture = b.cut(base, cutter)?;
    let fixture_mesh = manifold(b.triangulate(fixture, tolerance / 8.)?)?;
    let scan_mesh = manifold(b.triangulate(insert, tolerance / 8.)?)?;
    let cutter_mesh = manifold(b.triangulate(cutter, tolerance / 8.)?)?;
    // Independent sampled regression checks supplement the continuous Minkowski
    // construction. They are reported as samples, never as a continuous proof.
    let mut maximum_overlap: f64 = 0.;
    let mut maximum_outside: f64 = 0.;
    for step in 0..=16 {
        let pose = scan_mesh.translate(0., 0., travel * f64::from(step) / 16.);
        let overlap = pose.intersection(&fixture_mesh);
        overlap.status()?;
        let outside = pose.difference(&cutter_mesh);
        outside.status()?;
        maximum_overlap = maximum_overlap.max(overlap.volume().abs());
        maximum_outside = maximum_outside.max(outside.volume().abs());
    }
    if maximum_overlap > 1e-6 || maximum_outside > 1e-6 {
        return Err(format!(
            "pose regression failed: overlap={maximum_overlap}mm3 outside={maximum_outside}mm3"
        )
        .into());
    }
    let fixture_path = output.join("camera_fixture.stl");
    let count = b.write_stl(fixture, &fixture_path, tolerance / 8.)?;
    let step_started = Instant::now();
    b.write_step(fixture, &output.join("camera_fixture.step"))?;
    let step_seconds = step_started.elapsed().as_secs_f64();
    eprintln!("STEP export including native materialization: {step_seconds:.3}s");
    b.write_stl(cutter, &output.join("camera_envelope.stl"), tolerance / 8.)?;
    b.write_stl(insert, &output.join("camera_seated.stl"), tolerance / 8.)?;
    let elapsed = now.elapsed().as_secs_f64();
    let report=format!("input_hash={hash}\nwithdrawal_direction={direction:?}\nclearance_mm={clearance}\ntolerance_mm={tolerance}\ntravel_mm={travel}\nfixture_size_mm={:?}\ntriangles={count}\nsampled_poses=17\nmaximum_sampled_overlap_mm3={maximum_overlap}\nmaximum_sampled_outside_mm3={maximum_outside}\nelapsed_seconds={elapsed:.3}\n",[size[0]+2.*wall,size[1]+2.*wall,height]);
    let report = format!("{report}step_export_seconds={step_seconds:.3}\n");
    std::fs::write(output.join("report.txt"), &report)?;
    eprintln!("{report}Wrote {}", fixture_path.display());
    Ok(())
}
