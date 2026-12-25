// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The union of two helical gears took 8 GB, all of it grids of samples that OCCT keeps for every face.

use occt_extrema2::ext_ps::ExtPS;
use occt_extrema2::gen_ext_ps::{ExtAlgo, ExtFlag};
use occt_geom::{BSplineSurface, GeomAdaptorSurface, HSurface, Surface};
use occt_brepadaptor::SurfaceAdaptor;
use occt_gp::Pnt;

/// A wavy sheet with uneven knots: they decide how many samples there are.
fn sheet() -> SurfaceAdaptor {
    let (nu, nv) = (9, 6);
    let poles: Vec<Pnt> = (0..nu * nv)
        .map(|k| (k / nv, k % nv))
        .map(|(i, j)| Pnt::new(3.0 * i as f64, 4.0 * j as f64, ((i * 5 + j * 3) % 7) as f64))
        .collect();
    let (u, v) = ([0.0, 0.1, 0.4, 0.5, 0.8, 0.95, 1.0], [0.0, 0.3, 0.35, 1.0]);
    let s = BSplineSurface::new(&poles, nv, &u, &v, &[4, 1, 1, 1, 1, 1, 4], &[4, 1, 1, 4], 3, 3, false, false).unwrap();
    let s: HSurface = std::sync::Arc::new(Surface::from(s));
    SurfaceAdaptor::Geom(GeomAdaptorSurface::with_bounds(&s, 0.0, 1.0, 0.0, 1.0, 0.0, 0.0).unwrap())
}

#[test]
fn a_projector_that_gave_its_grid_back_answers_the_same() {
    let sheet = sheet();
    let mut e = ExtPS::empty(&sheet);
    e.set_algo(ExtAlgo::Grad);
    e.set_flag(ExtFlag::Min);
    e.initialize(&sheet, 0.0, 1.0, 0.0, 1.0, 1e-9, 1e-9).unwrap();
    let mut ask = |e: &mut ExtPS, p: Pnt| {
        e.perform(&p).unwrap();
        (1..=e.nb_ext().unwrap()).map(|i| (e.square_distance(i).unwrap().to_bits(), e.point(i).unwrap().parameter())).collect::<Vec<_>>()
    };
    for p in [Pnt::new(4.0, 5.0, 9.0), Pnt::new(20.0, 11.0, -3.0), Pnt::new(11.0, 9.0, 2.0)] {
        let first = ask(&mut e, p);
        assert!(!first.is_empty());
        let size = e.size();
        assert!(size > 0);
        e.forget();
        assert_eq!(e.size(), 0);
        assert_eq!(ask(&mut e, p), first);
        assert_eq!(e.size(), size, "as many samples as before");
    }
}
