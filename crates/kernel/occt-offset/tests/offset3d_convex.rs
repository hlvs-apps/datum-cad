// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Offsets of convex bodies between random planes against Steiner's formula, which needs no kernel: with round joins the
//! volume is V + A d + (sum of length * outer angle of the edges) d^2 / 2 + 4/3 pi d^3, the area its derivative. V, A
//! and the edges come from polygons cut here, not from the kernel.

use std::f64::consts::PI;

use occt_bop::Cut;
use occt_brepbuilder2::modifier::Transform;
use occt_check::analyzer::Analyzer;
use occt_gp::{Ax2, Ax3, Dir, Pnt, Trsf};
use occt_gprop::{surface_properties, volume_properties};
use occt_offset::{JoinType, MakeOffset, OffsetMode};
use occt_prim::api::MakeBox;
use occt_topo::Shape;

struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    fn real(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * (self.next() >> 11) as f64 / (1u64 << 53) as f64
    }
}

type V = [f64; 3];
fn dot(a: V, b: V) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: V, b: V) -> V {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
fn plus(a: V, b: V, k: f64) -> V {
    [a[0] + k * b[0], a[1] + k * b[1], a[2] + k * b[2]]
}
fn unit(a: V) -> V {
    let l = dot(a, a).sqrt();
    [a[0] / l, a[1] / l, a[2] / l]
}

/// The body {x: n x <= d for all planes}: its volume, its area, the sum over the edges of length * outer angle, and the
/// least outer angle. Nothing when an edge is so short that the kernel may take it for none.
fn measure(planes: &[(V, f64)]) -> Option<[f64; 4]> {
    let (mut volume, mut area, mut bend, mut least) = (0., 0., 0., PI);
    for (i, &(n, d)) in planes.iter().enumerate() {
        let x = unit(cross(n, if n[0].abs() < 0.7 { [1., 0., 0.] } else { [0., 1., 0.] }));
        let y = cross(n, x);
        let at = |u: f64, v: f64| plus(plus([n[0] * d, n[1] * d, n[2] * d], x, u), y, v);
        // Each corner with the plane that made the side after it.
        let mut p: Vec<(V, usize)> = vec![(at(-1e3, -1e3), i), (at(1e3, -1e3), i), (at(1e3, 1e3), i), (at(-1e3, 1e3), i)];
        for (j, &(m, e)) in planes.iter().enumerate() {
            if j == i {
                continue;
            }
            let mut q = Vec::new();
            for k in 0..p.len() {
                let ((a, side), (b, _)) = (p[k], p[(k + 1) % p.len()]);
                let (u, w) = (dot(m, a) - e, dot(m, b) - e);
                let between = plus(a, plus(b, a, -1.), u / (u - w));
                if u <= 0. {
                    q.push((a, side));
                    if w > 0. {
                        q.push((between, j));
                    }
                } else if w < 0. {
                    q.push((between, side));
                }
            }
            p = q;
        }
        if p.is_empty() {
            continue;
        }
        let mut s = [0.; 3];
        for k in 0..p.len() {
            let ((a, side), (b, _)) = (p[k], p[(k + 1) % p.len()]);
            s = plus(s, cross(a, b), 0.5);
            let l = dot(plus(b, a, -1.), plus(b, a, -1.)).sqrt();
            if l < 0.05 || side == i {
                return None;
            }
            // Each edge is met from both of its faces.
            let angle = dot(n, planes[side].0).clamp(-1., 1.).acos();
            bend += 0.5 * l * angle;
            least = f64::min(least, angle);
        }
        let a = dot(s, n);
        area += a;
        volume += a * d / 3.;
    }
    Some([volume, area, bend, least])
}

/// The same body made by the kernel: a large box less one for each plane.
fn body(planes: &[(V, f64)]) -> Shape {
    let mut s: Shape = MakeBox::from_corners(&Pnt::new(-60., -60., -60.), &Pnt::new(60., 60., 60.)).solid().unwrap().into();
    for &(n, d) in planes {
        let far: Shape = MakeBox::from_corners(&Pnt::new(-200., -200., 0.), &Pnt::new(200., 200., 200.)).solid().unwrap().into();
        let dir = Dir::new(n[0], n[1], n[2]).unwrap();
        let mut t = Trsf::new();
        t.set_transformation(&Ax3::from_pnt_dir(Pnt::new(n[0] * d, n[1] * d, n[2] * d), dir), &Ax3::default());
        let far = Transform::new(&far, &t, true).unwrap().shape().unwrap().clone();
        s = Cut::new(s, far).shape().clone();
    }
    s
}

/// The body at another place, turned, mirrored, and larger or smaller by `k`.
fn placed(s: &Shape, r: &mut Rng, k: f64) -> Shape {
    let mut t = Trsf::new();
    match r.next() % 3 {
        0 => {}
        1 => {
            let d = Dir::new(r.real(-1., 1.), r.real(-1., 1.), 1.).unwrap();
            t.set_rotation(&occt_gp::Ax1::new(Pnt::new(1., 2., 3.), d), r.real(-3., 3.));
        }
        _ => t.set_mirror_ax2(&Ax2::from_pnt_dir(Pnt::new(3., 0., 1.), Dir::new(1., r.real(-1., 1.), 0.3).unwrap())),
    }
    let mut z = Trsf::new();
    z.set_scale(&Pnt::new(0., 0., 0.), k).unwrap();
    t.pre_multiply(&z);
    Transform::new(s, &t, r.next() % 2 == 0).unwrap().shape().unwrap().clone()
}

/// Offsets the bodies with these numbers, those with an edge that BRepOffset takes for a tangent one or the others. What
/// is wrong, and how many are right.
fn wrong_ones(cases: impl Iterator<Item = u64>, shallow: bool) -> (Vec<String>, usize) {
    let (mut right, mut wrong) = (0, Vec::new());
    for case in cases {
        let mut r = Rng(9000 + case);
        let mut planes: Vec<(V, f64)> = Vec::new();
        if r.next() % 2 == 0 {
            for axis in 0..3 {
                for sign in [-1., 1.] {
                    let mut n = [0.; 3];
                    n[axis] = sign;
                    planes.push((n, (2. * r.real(4., 9.)).round() / 2.));
                }
            }
        } else {
            for sign in [[1., 1., 1.], [-1., -1., 1.], [-1., 1., -1.], [1., -1., -1.]] {
                planes.push((unit([sign[0] + r.real(-0.2, 0.2), sign[1] + r.real(-0.2, 0.2), sign[2]]), r.real(4., 7.)));
            }
        }
        for _ in 0..r.next() % 5 {
            planes.push((unit([r.real(-1., 1.), r.real(-1., 1.), r.real(-1., 1.)]), r.real(5., 9.)));
        }
        let Some([v, a, m, least]) = measure(&planes) else { continue };
        let k = [1., 1., 1., 0.1, 30.][(r.next() % 5) as usize];
        let s = placed(&body(&planes), &mut r, k);
        for d in [r.real(0.05, 0.5), r.real(0.5, 3.), r.real(3., 12.)] {
            let tol = 1e-3 * f64::min(k, 1.);
            // MakeOffsetShape: up to this angle faces are tangent, and nothing goes between them.
            if (least < 4. * f64::min(tol / (d * k / 2. + 1e-7), 1.).asin()) != shallow {
                continue;
            }
            let mut o = MakeOffset::new();
            o.initialize(&s, d * k, tol, OffsetMode::Skin, false, false, JoinType::Arc, false, false);
            let what = format!("{case} with {} planes, scale {k}, offset {}", planes.len(), d * k);
            if let Err(e) = o.make_offset_shape() {
                wrong.push(format!("{what}: {e}"));
                continue;
            }
            if !o.is_done() || o.shape().is_null() {
                wrong.push(format!("{what}: no shape, {:?}", o.error()));
                continue;
            }
            let should = [
                (v + a * d + m * d * d / 2. + 4. / 3. * PI * d * d * d) * k * k * k,
                (a + m * d + 4. * PI * d * d) * k * k,
            ];
            let volume = volume_properties(o.shape(), false, false).unwrap().mass();
            let area = surface_properties(o.shape(), false).unwrap().mass();
            let valid = Analyzer::new(o.shape(), true).unwrap().is_valid_shape().unwrap_or(false);
            if (volume / should[0] - 1.).abs() > 1e-6 || (area / should[1] - 1.).abs() > 1e-6 || !valid {
                wrong.push(format!("{what}: volume {volume} right {}, area {area} right {}, valid {valid}", should[0], should[1]));
            } else {
                right += 1;
            }
        }
    }
    println!("{right} right, {} wrong", wrong.len());
    (wrong, right)
}

/// `OFFSET_CASES`: how many bodies.
#[test]
fn convex_bodies_grow_as_steiner_says() {
    let cases = std::env::var("OFFSET_CASES").ok().and_then(|x| x.parse().ok()).unwrap_or(60);
    let (wrong, right) = wrong_ones(0..cases, false);
    assert!(wrong.is_empty() && right > 0, "{wrong:#?}");
}

/// The angle up to which faces count as tangent is 4 asin(2 tolerance / offset): 8 degrees for an offset of 0.06 and the
/// tolerance 1e-3. The body comes back done, with a gap or without a shape, as in OCCT.
#[test]
#[ignore = "fault: a small offset over a blunt edge leaves a gap, as in OCCT"]
fn blunt_edges_grow_as_steiner_says() {
    let (wrong, right) = wrong_ones([139, 216, 352].into_iter(), true);
    assert!(wrong.is_empty() && right > 0, "{wrong:#?}");
}
