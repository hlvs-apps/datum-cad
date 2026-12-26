// Written for datum, not from Open CASCADE Technology: see NOTICE.
//! The boxes of faces that lie beside a surface or a line of poles, against many points of them.

use std::sync::Arc;

use occt_bnd::{brep_bnd_lib, BndBox};
use occt_brepbnd::{add_snug, add_tight};
use occt_brepbuilder::MakeFace;
use occt_geom::{BSplineCurve, BezierSurface, Curve, GeomSurface, HSurface, OffsetCurve, OffsetSurface, Surface, SurfaceOfRevolution};
use occt_gp::{Ax1, Dir, Pnt};

/// The sides of the box of the points at a grid on a part of `s`, below and above.
fn truth(s: &HSurface, [u0, u1, v0, v1]: [f64; 4]) -> [f64; 6] {
    const N: usize = 600;
    let mut sides = [f64::INFINITY; 6];
    for i in 0..=N {
        for j in 0..=N {
            let at = |a: f64, b: f64, i: usize| a + (b - a) * i as f64 / N as f64;
            let p = s.value(at(u0, u1, i), at(v0, v1, j)).unwrap();
            for (side, x) in sides.iter_mut().zip([p.x(), p.y(), p.z(), -p.x(), -p.y(), -p.z()]) {
                *side = side.min(x);
            }
        }
    }
    sides
}

/// Both boxes of that part hold it, and are larger by no more than they say.
fn assert_close(name: &str, s: Surface, part: [f64; 4]) {
    let s: HSurface = Arc::new(s);
    let [u0, u1, v0, v1] = part;
    let face = MakeFace::before_same_parameter(&s, u0, u1, v0, v1, 1e-7).unwrap();
    let face = face.face_result().unwrap().clone();
    let truth = truth(&s, part);
    let mut plain = BndBox::new();
    brep_bnd_lib::add(face.as_shape(), &mut plain, false).unwrap();
    let (x0, y0, z0, x1, y1, z1) = plain.get().unwrap();
    let size = (x1 - x0).max(y1 - y0).max(z1 - z0);
    // (The tight one may take the places that a search found, to 1e-7.)
    for (kind, add, room, inside) in [("tight", add_tight as fn(_, &mut _) -> _, 5e-5, 1e-6), ("snug", add_snug, 2e-4, 1e-9)] {
        let mut b = BndBox::new();
        add(face.as_shape(), &mut b).unwrap();
        let (x0, y0, z0, x1, y1, z1) = b.get().unwrap();
        for (side, (found, true_side)) in [x0, y0, z0, -x1, -y1, -z1].into_iter().zip(truth).enumerate() {
            let out = true_side - found;
            // (Between the points of the grid the face may go a little farther, up to 1e-5 of its size.)
            assert!((-inside..(room + 1e-5) * size).contains(&out), "{name}, {kind} box, side {side}: {out} outside of the face, whose plain box is {size} long");
        }
    }
}

/// A closed outline beside the z axis, in the plane y = 0.
fn outline() -> Arc<Curve> {
    let poles = [(24.0, 0.0), (21.0, 7.0), (13.0, 8.0), (7.0, 4.0), (7.5, -4.0), (14.0, -9.0), (20.0, -6.0)];
    let poles: Vec<Pnt> = poles.iter().map(|(x, z)| Pnt::new(*x, 0.0, *z)).collect();
    let knots = (0..=7).map(f64::from).collect();
    Arc::new(Curve::BSpline(BSplineCurve::new(poles, knots, vec![1; 8], 3, true).unwrap()))
}

fn slanted() -> Ax1 {
    Ax1::new(Pnt::new(0.0, 0.0, -30.0), Dir::new(0.2, -0.3, 1.0).unwrap())
}

#[test]
fn a_line_beside_a_spline_turned_about_an_axis() {
    for by in [-1.5, 0.8, 3.0] {
        let line = OffsetCurve::new(outline(), by, Dir::new(0.0, 1.0, 0.0).unwrap(), false).unwrap();
        let line = Arc::new(Curve::Offset(line));
        for part in [[0.0, 6.0, 0.0, 7.0], [0.4, 2.2, 1.3, 4.1], [3.0, 3.2, 5.0, 5.4]] {
            let s = SurfaceOfRevolution::new(line.clone(), &slanted());
            assert_close(&format!("{by} beside, {part:?}"), Surface::Revolution(s), part);
        }
    }
}

#[test]
fn a_surface_beside_a_turned_spline() {
    for by in [-1.5, 0.8] {
        for part in [[0.4, 2.2, 1.3, 4.1], [4.0, 5.9, 0.0, 6.5]] {
            let basis = Arc::new(Surface::Revolution(SurfaceOfRevolution::new(outline(), &slanted())));
            let s = OffsetSurface::new(basis, by, false).unwrap();
            assert_close(&format!("{by} beside, {part:?}"), Surface::Offset(s), part);
        }
    }
}

#[test]
fn a_surface_beside_a_patch() {
    let heights = [[0.0, 3.0, 0.0], [2.0, 8.0, 2.0], [0.0, 3.0, 0.0]];
    // Turned about a slanted axis, so that no side of the box lies along the patch.
    let axis = Ax1::new(Pnt::new(1.0, 2.0, 3.0), Dir::new(2.7, 0.7, 0.5).unwrap());
    let poles = heights.iter().enumerate().flat_map(|(i, row)| {
        row.iter().enumerate().map(move |(j, z)| Pnt::new(10.0 * i as f64, 10.0 * j as f64, *z).rotated(&axis, 0.88))
    });
    let patch = Arc::new(Surface::Bezier(BezierSurface::new(&poles.collect::<Vec<_>>(), 3).unwrap()));
    for by in [2.0, -2.0, 0.1] {
        for part in [[0.0, 1.0, 0.0, 1.0], [0.3, 0.8, 0.1, 0.5]] {
            let s = OffsetSurface::new(patch.clone(), by, false).unwrap();
            assert_close(&format!("{by} beside, {part:?}"), Surface::Offset(s), part);
        }
    }
}
