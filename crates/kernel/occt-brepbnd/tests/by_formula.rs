// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Tight boxes whose sides are known by formula, on two bodies whose boxes OCCT gets wrong (oracle/brepbnd.cpp).
use occt_bnd::BndBox;
use occt_brepbnd::add_optimal;
use occt_testkit::golden;

fn tight_box(name: &str) -> [f64; 6] {
    let c = golden("brepbnd_few").into_iter().find(|c| c["name"] == name).unwrap();
    let s = occt_topo::brep_tools::read(c["brep"].as_str().unwrap()).unwrap().shape;
    let mut b = BndBox::new();
    add_optimal(&s, &mut b, false, false).unwrap();
    let (x0, y0, z0, x1, y1, z1) = b.get().unwrap();
    [x0, y0, z0, x1, y1, z1]
}
fn assert_box(name: &str, want: [f64; 6]) {
    let found = tight_box(name);
    for k in 0..6 {
        let outward = if k < 3 { want[k] - found[k] } else { found[k] - want[k] };
        assert!((-1e-7..2e-6).contains(&outward), "{name}: {found:?} for {want:?}");
    }
}

/// A ball of radius 5 round (0, 2.9762, 5) inside a cylinder of radius 4.75 round (-3, 1.5) that ends at z = 5. The
/// surface of the ball goes up to z = 10, the body to the end of the cylinder.
#[test]
fn a_ball_that_a_cylinder_cuts_off() {
    assert_box("ball in a cylinder", [-5., 2.9762 - 5., 0., -3. + 4.75, 1.5 + 4.75, 5.]);
}

/// Straight lines between the circles of radius 10 at z = -1 and z = 1, turned by 1.2 against each other, make a
/// hyperboloid; its offset by 3 bulges out farthest in the middle, between its edges.
#[test]
fn the_offset_of_straight_lines_is_not_straight() {
    let waist = 10. * 0.6f64.cos();
    let slope = (10. * 0.6f64.sin()).powi(2);
    let (mut radius, mut height) = (0.0f64, 0.0f64);
    for i in 0..=20000 {
        let z = f64::from(i) / 20000.;
        let r = (waist * waist + slope * z * z).sqrt();
        let normal = (r * r + slope * slope * z * z).sqrt();
        radius = radius.max(r + 3. * r / normal);
        height = height.max((z - 3. * slope * z / normal).abs());
    }
    assert!((radius - (waist + 3.)).abs() < 1e-12);
    assert_box("offset of a twisted sleeve", [-radius, -radius, -height, radius, radius, height]);
}
