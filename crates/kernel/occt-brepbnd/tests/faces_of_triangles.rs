// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Faces that have triangles and no surface, as OCCT makes them from an STL file: they count in the mass, in the axes of
//! inertia and in the boxes, wherever the body stands and however it is turned.
use occt_bnd::{BndBox, BndObb};
use occt_brepbnd::{add, add_obb, add_optimal, add_snug, add_tight};
use occt_gp::{Ax1, Dir, Pnt, Trsf, Vec3, XYZ};
use occt_gprop::{surface_properties, volume_properties, GProps};
use occt_topo::poly::{HTriangulation, Triangulation};
use occt_topo::{Builder, Location, Shape};

/// The corners of a slab with a slanting top, and its twelve triangles seen from outside.
fn slab() -> (Vec<XYZ>, Vec<[usize; 3]>) {
    let corner = |i: usize| {
        let (x, y, up) = (12. * (i & 1) as f64, 5. * (i >> 1 & 1) as f64, (i >> 2) as f64);
        XYZ::new(x, y, up * (2. + 0.1 * x))
    };
    let sides = [[0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]];
    ((0..8).map(corner).collect(), sides.iter().flat_map(|[a, b, c, d]| [[*a, *b, *c], [*a, *c, *d]]).collect())
}

/// The slab as a closed shell with one face for every triangle.
fn shell() -> Shape {
    let (corners, triangles) = slab();
    let mut s = Builder.make_shell();
    for t in triangles {
        let mesh = Triangulation::from_nodes(t.iter().map(|i| Pnt(corners[*i])).collect(), vec![[1, 2, 3]]);
        let f = Builder.make_face_triangulation(Some(HTriangulation::new(mesh)));
        Builder.add(&mut s, &f).unwrap();
    }
    s.into_shape()
}

/// The volume of a body between triangles, its centre and the integrals of x x, x y .. about it, from the pyramids over
/// the triangles: over one with the corners a, b, c and the origin, x y is V / 20 (sum of the corners' x y + sum x sum y).
fn by_formula(corners: &[XYZ], triangles: &[[usize; 3]]) -> (f64, XYZ, [[f64; 3]; 3]) {
    let (mut volume, mut first, mut second) = (0., XYZ::new(0., 0., 0.), [[0.; 3]; 3]);
    let list = |p: XYZ| [p.x, p.y, p.z];
    for t in triangles {
        let [a, b, c] = t.map(|i| corners[i]);
        let v = a.dot(b.crossed(c)) / 6.;
        volume += v;
        first += (a + b + c).multiplied(v / 4.);
        let sum = list(a + b + c);
        for (i, row) in second.iter_mut().enumerate() {
            for (j, cell) in row.iter_mut().enumerate() {
                *cell += v / 20. * ([a, b, c].iter().map(|p| list(*p)[i] * list(*p)[j]).sum::<f64>() + sum[i] * sum[j]);
            }
        }
    }
    let center = first.divided(volume);
    for (i, row) in second.iter_mut().enumerate() {
        for (j, cell) in row.iter_mut().enumerate() {
            *cell -= volume * list(center)[i] * list(center)[j];
        }
    }
    (volume, center, second)
}

fn places() -> Vec<(&'static str, Trsf)> {
    let mut turned = Trsf::default();
    turned.set_rotation(&Ax1::new(Pnt::new(3., -1., 2.), Dir::new(0.4, 0.7, -0.6).unwrap()), 1.1);
    let mut moved = Trsf::default();
    moved.set_translation(&Vec3::new(30., -20., 7.));
    moved.multiply(&turned);
    let mut mirrored = Trsf::default();
    mirrored.set_mirror(&Pnt::new(1., 2., 3.));
    mirrored.multiply(&turned);
    let mut scaled = Trsf::default();
    scaled.set_scale(&Pnt::new(1., 2., 3.), 2.5).unwrap();
    vec![("as it is", Trsf::default()), ("turned", moved), ("mirrored", mirrored), ("scaled", scaled)]
}

fn near(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-9 * (1. + b.abs())
}

#[test]
fn the_mass_of_faces_without_a_surface_is_that_of_their_triangles() {
    let (corners, triangles) = slab();
    for (name, t) in places() {
        let s = shell().moved(&Location::new(&t));
        let there: Vec<XYZ> = corners.iter().map(|p| Pnt(*p).transformed(&t).xyz()).collect();
        let (volume, center, second) = by_formula(&there, &triangles);
        let area: f64 = triangles.iter().map(|t| (there[t[1]] - there[t[0]]).crossed(there[t[2]] - there[t[0]]).modulus() / 2.).sum();
        assert!(near(surface_properties(&s, false).unwrap().mass(), area), "{name}: area");
        let check = |g: GProps, sign: f64, what: &str| {
            assert!(near(g.mass(), sign * volume), "{name}{what}: volume {} for {}", g.mass(), sign * volume);
            assert!((g.centre_of_mass().xyz() - center).modulus() < 1e-9, "{name}{what}: centre");
            let inertia = g.matrix_of_inertia().m;
            let trace = second[0][0] + second[1][1] + second[2][2];
            for i in 0..3 {
                for j in 0..3 {
                    let right = sign * (if i == j { trace } else { 0. } - second[i][j]);
                    assert!((inertia[i][j] - right).abs() < 1e-9 * trace.abs(), "{name}{what}: inertia {i} {j}");
                }
            }
        };
        check(volume_properties(&s, false, false).unwrap(), 1., "");
        check(volume_properties(&s.reversed(), false, false).unwrap(), -1., ", turned inside out");
    }
}

#[test]
fn a_box_holds_faces_that_have_only_triangles() {
    let (corners, _) = slab();
    for (name, t) in places() {
        let s = shell().moved(&Location::new(&t));
        for use_triangulation in [false, true] {
            let mut upright = BndBox::new();
            add_optimal(&s, &mut upright, use_triangulation, false).unwrap();
            let mut turned = BndObb::new();
            add_obb(&s, &mut turned, use_triangulation, true, false).unwrap();
            for p in corners.iter().map(|p| Pnt(*p).transformed(&t)) {
                assert!(!upright.is_out_pnt(&p), "{name}, {use_triangulation}: the upright box leaves out {p:?}");
                assert!(!turned.is_out_pnt(&p), "{name}, {use_triangulation}: the turned box leaves out {p:?}");
            }
        }
        // The boxes for datum come from other bounds: they hold the triangles too, and are no larger than the plain one.
        let mut plain = BndBox::new();
        add(&s, &mut plain, false).unwrap();
        for (kind, add) in [("tight", add_tight as fn(_, &mut _) -> _), ("snug", add_snug)] {
            let mut b = BndBox::new();
            add(&s, &mut b).unwrap();
            for p in corners.iter().map(|p| Pnt(*p).transformed(&t)) {
                assert!(!b.is_out_pnt(&p), "{name}: the {kind} box leaves out {p:?}");
            }
            let size = |b: &BndBox| b.corner_max().unwrap().distance(&b.corner_min().unwrap());
            assert!(size(&b) < size(&plain) + 1e-6, "{name}: the {kind} box is larger than the plain one");
        }
    }
}
