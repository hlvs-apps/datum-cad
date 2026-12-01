use datum_core::assembly::Transform;
use datum_core::geom::{lower_shape_to, GeometryBackend, Handle};
use datum_core::ir::Design;
use datum_core::span::Span;
use datum_core::spring::seal::{Gland, Ring, SealError};
use datum_occt::OcctBackend;

fn groove(kernel: &mut OcctBackend, wall_d: f64, width: f64, bottom: f64, top: f64) -> Handle {
    let outer_d = wall_d + 2.0 * width;
    let blank = kernel.cylinder(outer_d + 6.0, top + 2.0).unwrap();
    let blank = kernel.translate(blank, 0.0, 0.0, -2.0).unwrap();
    let trench = kernel.cylinder(outer_d, top - bottom + 1.0).unwrap();
    let core = kernel.cylinder(wall_d, top - bottom + 1.0).unwrap();
    let trench = kernel.cut(trench, core).unwrap();
    let trench = kernel.translate(trench, 0.0, 0.0, bottom).unwrap();
    kernel.cut(blank, trench).unwrap()
}

fn lid(kernel: &mut OcctBackend, top: f64) -> Handle {
    let lid = kernel.cylinder(33.0, 2.0).unwrap();
    kernel.translate(lid, 0.0, 0.0, top).unwrap()
}

fn near(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-8, "{a} vs {b}");
}

#[test]
fn finished_gland_lowers_one_valid_posed_ring_and_describes_closure() {
    let mut kernel = OcctBackend::new();
    let ring = Ring::new(20.0, 2.0).unwrap();
    let gland = Gland::new(20.5, 3.1, 0.2).unwrap();
    let floor = groove(&mut kernel, 20.49, 3.09, 0.01, 1.56);
    let lid = lid(&mut kernel, 1.56);
    let frames = [Transform::IDENTITY, Transform::translation(0.0, 0.0, 1.54)];
    let arena_len = kernel.arena_len();
    let measured = gland.measure(&mut kernel, frames, [floor, lid]).unwrap();
    assert_eq!(kernel.arena_len(), arena_len);
    near(measured.gland().inner_wall_d(), 20.49);
    near(measured.gland().width(), 3.09);
    near(measured.frame().trans[2], 0.01);
    near(measured.height(), 1.55);

    let fit = measured.proof(ring).unwrap();
    assert!(fit.violations().next().is_none());
    let mut scratch = Design::default();
    let span = Span::new(0, 0);
    let shape = fit.nominal().pose_geometry(&mut scratch, span).unwrap();
    let (body, _) = lower_shape_to(&scratch, &mut kernel, shape).unwrap();
    assert!(kernel.valid_single_solid(body).unwrap());
    assert!((kernel.volume(body).unwrap() - ring.volume()).abs() < 0.01 * ring.volume());
    let placed = fit
        .nominal()
        .build(&mut kernel, measured.frame(), span)
        .unwrap();
    for seat in [floor, lid] {
        assert!(kernel.common_volume(placed, seat).unwrap() < 1e-6);
    }

    let path = measured.mounting_path(ring).unwrap();
    assert_eq!(path.approach(), [0.0, 0.0, -1.0]);
    near(path.entry_height, measured.height());
    near(path.stretch, fit.stretch.value);
    let round = path.round_section();
    near(round.width(), round.height());
    near(path.lid_stroke(), round.height() - measured.height());
    let half = path
        .section_at(round.height() - path.lid_stroke() / 2.0)
        .unwrap();
    assert!(half.width() > round.width() && half.width() < fit.nominal().width());
    assert_eq!(path.section_at(measured.height()).unwrap(), fit.nominal());
}

#[test]
fn cavity_intrusion_and_missing_wall_are_distinct_finished_failures() {
    let mut kernel = OcctBackend::new();
    let spec = Gland::new(20.5, 3.1, 0.0).unwrap();
    let floor = groove(&mut kernel, 20.5, 3.1, 0.0, 1.55);
    let lid = lid(&mut kernel, 1.55);
    let frames = [Transform::IDENTITY, Transform::translation(0.0, 0.0, 1.55)];
    // The chip is outside the nominal ring but uses the required spill space.
    let chip = kernel.cylinder(0.15, 0.2).unwrap();
    let chip = kernel.translate(chip, 13.0, 0.0, 0.8).unwrap();
    let blocked_lid = kernel.compound(&[lid, chip]).unwrap();
    let obstruction = spec
        .measure(&mut kernel, frames, [floor, blocked_lid])
        .unwrap_err();
    assert!(
        matches!(obstruction, SealError::Intrusion { member: "lid", .. }),
        "{obstruction:?}"
    );
    assert_eq!(obstruction.code(), "E0839");

    let short = groove(&mut kernel, 20.5, 3.1, 0.0, 1.54);
    let missing = spec.measure(&mut kernel, frames, [short, lid]).unwrap_err();
    assert!(matches!(missing, SealError::Surface(_)), "{missing:?}");
    assert_eq!(missing.code(), "E0838");
}
