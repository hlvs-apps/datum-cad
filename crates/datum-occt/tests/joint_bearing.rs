//! W7a — the BEARING REGIONS of `joint_tension(part, a, b, T)` against the real kernel: on
//! every link kind (a cup link's two sockets, a ball link's two balls) each derived region
//! touches the part's surface (never a load on nothing, A8), on the RIGHT side — a socket's
//! far wall below the seat rim, a ball's near side below the equator — and over the exact
//! area the derivation promises (the contact sphere's 45° cap, lower half, plus the seat
//! band). The FEM run itself is the W7 gate (`datum-cli/tests/cli_w7_gate.rs`).

use datum_core::geom::lower_shape_to;
use datum_core::ir::Design;
use datum_core::pipeline::compile;
use datum_occt::OcctBackend;

const SRC: &str = r#"
fn main() {
    process fdm { infill: 1.0 };
    let j = ball_joint(14mm, 10deg, 80deg, snap, pla, 0.5N, 80N);
    let zc = 6mm + j.receiver_bottom;
    let cr = move(j.socket, 0mm, 0mm, zc);
    let cf = move(j.socket, 26mm, 0mm, zc);
    let cup = fuse(fuse(move(box(40mm, 12mm, 6mm), -7mm, -6mm, 0mm), cr), cf);
    cup.material = pla;
    let br = move(j.ball, 0mm, 0mm, 0mm);
    let bf = move(j.ball, 26mm, 0mm, 0mm);
    let hanger = fuse(fuse(move(box(40mm, 14mm, 8mm), -7mm, -7mm, j.mover_top), br), bf);
    hanger.material = pla;
    let pull = joint_tension(cup, cr, cf, 40N);
    let hang = joint_tension(hanger, br, bf, 40N);
    emit cup;
    emit hanger;
}
"#;

fn design() -> Design {
    let r = compile(SRC);
    assert!(
        r.accepted(),
        "{:#?}",
        r.diagnostics
            .iter()
            .filter(|d| d.code.as_deref().is_some_and(|c| c.starts_with('E')))
            .collect::<Vec<_>>()
    );
    r.design.expect("design")
}

/// `(area, bbox)` of the part's surface inside region `region` of case `case`
/// (`fixture` = the held joint's region, else the pulled joint's).
fn overlap(
    d: &Design,
    b: &mut OcctBackend,
    case: usize,
    fixture: bool,
) -> (f64, datum_core::geom::BBox) {
    let lc = &d.fem_cases[case];
    let region = if fixture {
        lc.fixtures[0].region
    } else {
        lc.forces[0].region
    };
    let (part, _) = lower_shape_to(d, b, lc.part).expect("part lowers");
    let (reg, _) = lower_shape_to(d, b, region).expect("region lowers");
    let (area, bbox) = b.region_overlap(part, reg).expect("overlap");
    (area, bbox.expect("a non-empty overlap has a box"))
}

#[test]
fn every_bearing_region_touches_its_link_on_the_pressed_side() {
    let d = design();
    let spec = &d.joints[0];
    let rcav = spec.dims.cavity_d / 2.0;
    let rball = spec.dims.d / 2.0;
    let band = 0.5 * spec.sizing.running_clearance.value;
    let zc = 6.0 + spec.dims.receiver_bottom;
    let cos45 = std::f64::consts::FRAC_1_SQRT_2;
    // The promised area: the lower half of a 45° cap on the contact sphere, plus the strip
    // the seat band adds above the rim (arc length of the cap's rim at the equator × band).
    let cap = |r: f64| std::f64::consts::PI * r * r * (1.0 - cos45);
    let strip = |r: f64| 2.0 * r * std::f64::consts::FRAC_PI_4 * band;
    let mut b = OcctBackend::new();
    let tol = 1e-3;

    // Cup link: held at the rear socket's REAR wall, pulled at the front socket's FRONT wall.
    let (a, bx) = overlap(&d, &mut b, 0, true);
    assert!(a > 0.0, "the held socket's patch is empty");
    assert!(bx.max[0] <= -rcav * cos45 + tol, "rear wall only: {bx:?}");
    assert!(
        bx.max[2] <= zc + band + tol,
        "on the seat, below the rim: {bx:?}"
    );
    assert!(
        (a - cap(rcav)).abs() <= strip(rcav) + 0.05 * cap(rcav),
        "area {a} vs the {} mm² half-cap",
        cap(rcav)
    );
    let (a, bx) = overlap(&d, &mut b, 0, false);
    assert!(a > 0.0, "the pulled socket's patch is empty");
    assert!(
        bx.min[0] >= 26.0 + rcav * cos45 - tol,
        "front wall only: {bx:?}"
    );
    assert!(bx.max[2] <= zc + band + tol, "{bx:?}");

    // Ball link: held at the rear ball's FRONT side, pulled at the front ball's REAR side.
    let (a, bx) = overlap(&d, &mut b, 1, true);
    assert!(a > 0.0);
    assert!(
        bx.min[0] >= rball * cos45 - tol,
        "the rear ball's near side: {bx:?}"
    );
    assert!(bx.max[0] <= rball + band + tol, "{bx:?}");
    assert!(
        bx.max[2] <= band + tol,
        "below the seat rim (the equator): {bx:?}"
    );
    assert!(
        (a - cap(rball)).abs() <= strip(rball) + 0.05 * cap(rball),
        "area {a} vs the {} mm² half-cap",
        cap(rball)
    );
    let (a, bx) = overlap(&d, &mut b, 1, false);
    assert!(a > 0.0);
    assert!(
        bx.max[0] <= 26.0 - rball * cos45 + tol,
        "the front ball's near side: {bx:?}"
    );
    assert!(bx.min[0] >= 26.0 - rball - band - tol, "{bx:?}");
}
