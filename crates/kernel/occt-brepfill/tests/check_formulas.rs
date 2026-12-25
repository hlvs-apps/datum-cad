// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Sweeps and lofts whose volume and whose inside a formula tells: random sizes, no answer of a kernel.

use std::f64::consts::PI;
use std::sync::Arc;

use occt_brepbuilder::make_edge::MakeEdge;
use occt_brepbuilder2::brep_lib::curves::build_curve3d;
use occt_brepbuilder2::find_surface::make_face_wire;
use occt_brepbuilder2::make_wire::MakeWire;
use occt_brepfill::api::{MakePipe, MakePipeShell, ThruSections};
use occt_brepfill::TransitionMode;
use occt_classify::brep_class3d::SolidClassifier;
use occt_geom::geom2d::{Curve2d, HCurve2d, Line2d};
use occt_geom::{Circle, Curve, CylindricalSurface, Ellipse, HCurve, HSurface, Shape as Cont, Surface};
use occt_gp::{Ax2, Ax3, Dir, Dir2d, Pnt, Pnt2d, Vec3};
use occt_gprop::brep_gprop::volume_properties_eps;
use occt_topo::top_abs::{Orientation, State};
use occt_topo::top_exp;
use occt_topo::topods::{Edge, Shape, Wire};

/// splitmix64, as in the oracle programs.
struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    fn u(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * ((self.next() >> 11) as f64 / (1u64 << 53) as f64)
    }
    fn below(&mut self, n: u64) -> u64 {
        self.next() % n
    }
}

/// A place in space: the profile's x and y axis and its origin.
#[derive(Clone, Copy)]
struct Seat {
    o: Vec3,
    x: Vec3,
    y: Vec3,
}

impl Seat {
    fn at(&self, x: f64, y: f64) -> Pnt {
        Pnt::from_xyz((self.o + self.x * x + self.y * y).xyz())
    }
    fn ax(&self) -> Ax2 {
        Ax2::new(self.at(0., 0.), Dir::from_vec(self.x.crossed(&self.y)).unwrap(), Dir::from_vec(self.x).unwrap()).unwrap()
    }
}

const FLAT: Seat = Seat { o: Vec3::new(0., 0., 0.), x: Vec3::new(1., 0., 0.), y: Vec3::new(0., 1., 0.) };

#[derive(Clone, Debug)]
enum Profile {
    Polygon(Vec<(f64, f64)>),
    /// Half axes and the centre.
    Ellipse(f64, f64, f64, f64),
}

impl Profile {
    /// About the origin, or beside it.
    fn random(r: &mut Rng, k: f64, centred: bool) -> Profile {
        let (cx, cy) = if centred { (0., 0.) } else { (r.u(-0.5, 0.5) * k, r.u(-0.5, 0.5) * k) };
        match r.below(4) {
            0 => {
                let a = r.u(0.4, 1.) * k;
                Profile::Ellipse(a, a, cx, cy)
            }
            1 => {
                let a = r.u(0.6, 1.) * k;
                Profile::Ellipse(a, a * r.u(0.4, 0.9), cx, cy)
            }
            _ => {
                let n = 3 + r.below(7) as usize;
                let p: Vec<(f64, f64)> = (0..n)
                    .map(|i| {
                        let (a, q) = (2. * PI * i as f64 / n as f64, k * r.u(0.4, 1.));
                        (cx + q * a.cos(), cy + q * a.sin())
                    })
                    .collect();
                let (_, x, y) = Profile::Polygon(p.clone()).area();
                Profile::Polygon(if centred { p.iter().map(|q| (q.0 - x, q.1 - y)).collect() } else { p })
            }
        }
    }
    fn scaled(&self, k: f64) -> Profile {
        match self {
            Profile::Polygon(p) => Profile::Polygon(p.iter().map(|q| (k * q.0, k * q.1)).collect()),
            Profile::Ellipse(a, b, x, y) => Profile::Ellipse(a * k, b * k, x * k, y * k),
        }
    }
    /// The area and its centre.
    fn area(&self) -> (f64, f64, f64) {
        match self {
            Profile::Ellipse(a, b, x, y) => (PI * a * b, *x, *y),
            Profile::Polygon(p) => {
                let (mut s, mut x, mut y) = (0., 0., 0.);
                for (i, a) in p.iter().enumerate() {
                    let b = p[(i + 1) % p.len()];
                    let c = a.0 * b.1 - b.0 * a.1;
                    s += c / 2.;
                    x += (a.0 + b.0) * c / 6.;
                    y += (a.1 + b.1) * c / 6.;
                }
                (s, x / s, y / s)
            }
        }
    }
    /// How far inside a point lies, about: positive inside. `None` close to the border.
    fn holds(&self, x: f64, y: f64, margin: f64) -> Option<bool> {
        match self {
            Profile::Ellipse(a, b, cx, cy) => {
                let q = ((x - cx) / a).hypot((y - cy) / b);
                (((q - 1.) * a.min(*b)).abs() > margin).then_some(q < 1.)
            }
            Profile::Polygon(p) => {
                let (mut inside, mut near) = (false, f64::MAX);
                for (i, a) in p.iter().enumerate() {
                    let b = p[(i + 1) % p.len()];
                    if (a.1 > y) != (b.1 > y) && x < (b.0 - a.0) * (y - a.1) / (b.1 - a.1) + a.0 {
                        inside = !inside;
                    }
                    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
                    let t = (((x - a.0) * dx + (y - a.1) * dy) / (dx * dx + dy * dy)).clamp(0., 1.);
                    near = near.min((x - a.0 - t * dx).hypot(y - a.1 - t * dy));
                }
                (near > margin).then_some(inside)
            }
        }
    }
    fn wire(&self, s: &Seat) -> Wire {
        match self {
            Profile::Polygon(p) => polygon(&p.iter().map(|q| s.at(q.0, q.1)).collect::<Vec<_>>(), true),
            Profile::Ellipse(a, b, x, y) => {
                let ax = Seat { o: s.o + s.x * *x + s.y * *y, ..*s }.ax();
                let c = if a == b { Curve::Circle(Circle::new(ax, *a).unwrap()) } else { Curve::Ellipse(Ellipse::new(ax, *a, *b).unwrap()) };
                wire(&[edge_of(c, None)])
            }
        }
    }
}

fn wire(e: &[Edge]) -> Wire {
    MakeWire::from_edges(e).unwrap().wire().unwrap().clone()
}

fn edge_of(c: Curve, range: Option<(f64, f64)>) -> Edge {
    let h: HCurve = Arc::new(c);
    let m = match range {
        Some((a, b)) => MakeEdge::curve_params(&h, a, b),
        None => MakeEdge::curve(&h),
    };
    m.unwrap().edge().unwrap().clone()
}

fn line(a: &Pnt, b: &Pnt) -> Edge {
    MakeEdge::from_points(a, b).unwrap().edge().unwrap().clone()
}

/// The corners stay shared: each edge begins with the vertex the one before ends with.
fn polygon(p: &[Pnt], close: bool) -> Wire {
    let mut w = MakeWire::new();
    for i in 0..p.len() - usize::from(!close) {
        w.add_edge(&line(&p[i], &p[(i + 1) % p.len()])).unwrap();
    }
    w.wire().unwrap().clone()
}

struct Verdict {
    cases: usize,
    points: usize,
    bad: Vec<String>,
}

impl Verdict {
    fn new() -> Self {
        Verdict { cases: 0, points: 0, bad: Vec::new() }
    }
    /// The volume, and points the formula calls inside or outside.
    fn judge(&mut self, name: &str, s: &Shape, volume: f64, tol: f64, points: &[(Pnt, bool)]) {
        self.cases += 1;
        let got = volume_properties_eps(s, 1e-7, false, false).unwrap().0.mass();
        if !((got.abs() - volume).abs() <= tol * volume) {
            self.bad.push(format!("{name}: volume {got}, right is {volume}"));
        }
        let mut c = SolidClassifier::new(s).unwrap();
        for (p, inside) in points {
            self.points += 1;
            c.perform(p, 1e-7).unwrap();
            // A solid that is inside out holds what lies outside of it.
            if (c.state() == State::In) != (*inside == (got > 0.)) {
                self.bad.push(format!("{name}: {:?} is {:?}, right is inside: {inside}", (p.x(), p.y(), p.z()), c.state()));
            }
        }
    }
    fn end(self, what: &str) {
        println!("{what}: {} bodies, {} points, {} wrong", self.cases, self.points, self.bad.len());
        self.bad.iter().take(20).for_each(|b| println!("  {b}"));
        assert!(self.bad.is_empty());
    }
}

/// Points about the profile at places along a path: `place` turns the way along it (0 to 1) and x, y into a point.
fn points_along(r: &mut Rng, p: &Profile, k: f64, margin: f64, place: impl Fn(f64, f64, f64) -> Pnt) -> Vec<(Pnt, bool)> {
    (0..8)
        .filter_map(|_| {
            let (x, y) = (r.u(-1.3, 1.3) * k, r.u(-1.3, 1.3) * k);
            Some((place(r.u(0.02, 0.98), x, y), p.holds(x, y, margin)?))
        })
        .collect()
}

/// Along an arc in a Frenet frame, as datum's `arc_path`. Pappus: the area times the way of its centre.
#[test]
fn along_arcs() {
    let (mut r, mut v) = (Rng(1), Verdict::new());
    for i in 0..120 {
        let k = r.u(0.5, 5.);
        let (radius, angle) = (k * r.u(1.8, 20.), r.u(0.05, 6.2));
        let p = Profile::random(&mut r, k, i % 2 == 0);
        let c = Circle::new(Ax2::new(Pnt::new(radius, 0., 0.), Dir::new(0., 1., 0.).unwrap(), Dir::new(-1., 0., 0.).unwrap()).unwrap(), radius).unwrap();
        let spine = wire(&[edge_of(Curve::Circle(c), Some((0., angle)))]);
        let mut mk = MakePipeShell::new(&spine);
        mk.set_mode_frenet(true).unwrap();
        mk.add(p.wire(&FLAT).as_shape(), false, false).unwrap();
        mk.build().unwrap();
        assert!(mk.make_solid().unwrap(), "{i}");
        let (a, cx, _) = p.area();
        let points = points_along(&mut r, &p, k, 0.02 * k, |f, x, y| {
            let (s, c) = (f * angle).sin_cos();
            Pnt::new(radius - (radius - x) * c, y, (radius - x) * s)
        });
        v.judge(&format!("{i} {p:?} radius {radius} angle {angle}"), mk.shape(), a * angle * (radius - cx), 1e-6, &points);
    }
    v.end("arcs");
}

/// Half turns of a helix with a fixed binormal and a section at both ends, as datum's `helix_path`.
#[test]
fn along_helices() {
    let (mut r, mut v) = (Rng(2), Verdict::new());
    for i in 0..60 {
        let k = r.u(0.3, 2.);
        let (radius, pitch) = (k * r.u(1.6, 12.), k * r.u(2.8, 6.));
        let p = Profile::random(&mut r, k, i % 2 == 0);
        let grow = if i % 3 == 0 { 1. } else { r.u(0.6, 1.4) };
        let (from, span) = (r.u(0., 5.) * PI, r.u(0.2, 1.) * PI);
        let axis = Ax3::new(Pnt::new(-radius, 0., 0.), Dir::new(0., 0., 1.).unwrap(), Dir::new(1., 0., 0.).unwrap()).unwrap();
        let cyl: HSurface = Arc::new(Surface::Cylinder(CylindricalSurface::new(axis, radius).unwrap()));
        let l: HCurve2d = Arc::new(Curve2d::Line(Line2d::from_pnt_dir(Pnt2d::new(0., 0.), Dir2d::new(2. * PI, pitch).unwrap())));
        let per = (2. * PI).hypot(pitch) / (2. * PI);
        let e = MakeEdge::pcurve_params(&l, &cyl, from * per, (from + span) * per).unwrap().edge().unwrap().clone();
        assert!(build_curve3d(&e, 1e-6, Cont::C1, 14, 30).unwrap());
        let seat = |t: f64| {
            let (s, c) = t.sin_cos();
            Seat { o: Vec3::new(radius * (c - 1.), radius * s, pitch * t / (2. * PI)), x: Vec3::new(c, s, 0.), y: Vec3::new(0., 0., 1.) }
        };
        let mut mk = MakePipeShell::new(&wire(std::slice::from_ref(&e)));
        mk.set_mode_binormal(&Dir::new(0., 0., 1.).unwrap()).unwrap();
        mk.add_at(p.wire(&seat(from)).as_shape(), &top_exp::first_vertex(&e, true), false, false).unwrap();
        mk.add_at(p.scaled(grow).wire(&seat(from + span)).as_shape(), &top_exp::last_vertex(&e, true), false, false).unwrap();
        mk.build().unwrap();
        assert!(mk.make_solid().unwrap(), "{i}");
        // The section at the way f is the profile times 1 + (grow - 1) f.
        let (a, cx, _) = p.area();
        let g = grow - 1.;
        let volume = a * span * (radius * (1. + g + g * g / 3.) + cx * (1. + 1.5 * g + g * g + g * g * g / 4.));
        let points: Vec<_> = (0..8)
            .filter_map(|_| {
                let f = r.u(0.03, 0.97);
                let (x, y) = (r.u(-1.3, 1.3) * k, r.u(-1.3, 1.3) * k);
                let q = p.scaled(1. + g * f);
                (radius + x > 0.2 * k && y.abs() < pitch / 2.).then_some(())?;
                Some((seat(from + span * f).at(x, y), q.holds(x, y, 0.02 * k)?))
            })
            .collect();
        v.judge(&format!("{i} {p:?} radius {radius} pitch {pitch} grow {grow} from {from} span {span}"), mk.shape(), volume, 5e-5, &points);
    }
    v.end("helices");
}

/// Straight pieces and quarter turns that touch each other: the area times the length of the path through its centre.
#[test]
fn along_bent_tubes() {
    let (mut r, mut v) = (Rng(3), Verdict::new());
    for i in 0..80 {
        let k = r.u(0.3, 3.);
        let p = Profile::random(&mut r, k, true);
        let mut edges = Vec::new();
        let mut s = Seat { o: Vec3::new(r.u(-9., 9.), r.u(-9., 9.), 0.), x: Vec3::new(1., 0., 0.), y: Vec3::new(0., 1., 0.) };
        let start = s;
        let mut length = 0.;
        let mut pieces: Vec<(f64, Box<dyn Fn(f64) -> Seat>)> = Vec::new();
        for _ in 0..1 + r.below(4) {
            let (l, radius, angle) = (k * r.u(1., 8.), k * r.u(1.7, 8.), r.u(0.2, 2.5));
            let from = s;
            let t = from.x.crossed(&from.y);
            edges.push(line(&from.at(0., 0.), &Pnt::from_xyz((from.o + t * l).xyz())));
            pieces.push((l, Box::new(move |f| Seat { o: from.o + t * (l * f), ..from })));
            // Round an axis in the plane of the section.
            let turn = r.u(0., 2. * PI);
            let side = from.x * turn.cos() + from.y * turn.sin();
            let foot = from.o + t * l;
            let centre = foot + side * radius;
            let n = t.crossed(&side);
            let bent = move |a: f64| {
                let (sin, cos) = a.sin_cos();
                let new_t = t * cos + side * sin;
                let new_side = side * cos - t * sin;
                let across = |w: Vec3| new_side * w.dot(&side) + n * w.dot(&n);
                let _ = new_t;
                Seat { o: centre - new_side * radius, x: across(from.x), y: across(from.y) }
            };
            let ax = Ax2::new(Pnt::from_xyz(centre.xyz()), Dir::from_vec(side.crossed(&t) * -1.).unwrap(), Dir::from_vec(side * -1.).unwrap()).unwrap();
            edges.push(edge_of(Curve::Circle(Circle::new(ax, radius).unwrap()), Some((0., angle))));
            pieces.push((radius * angle, Box::new(move |f| bent(angle * f))));
            length += l + radius * angle;
            s = bent(angle);
        }
        let spine = wire(&edges);
        let whole = if i % 2 == 0 {
            let face = make_face_wire(&p.wire(&start), true).unwrap().1.unwrap();
            MakePipe::new(&spine, face.as_shape()).unwrap().shape().clone()
        } else {
            let mut mk = MakePipeShell::new(&spine);
            mk.add(p.wire(&start).as_shape(), false, false).unwrap();
            mk.build().unwrap();
            assert!(mk.make_solid().unwrap(), "{i}");
            mk.shape().clone()
        };
        // Only points inside: the pieces may cross each other.
        let mut points = Vec::new();
        for _ in 0..8 {
            let (x, y) = (r.u(-1., 1.) * k, r.u(-1., 1.) * k);
            let (_, at) = &pieces[r.below(pieces.len() as u64) as usize];
            if p.holds(x, y, 0.02 * k) == Some(true) {
                points.push((at(r.u(0.05, 0.95)).at(x, y), true));
            }
        }
        if edges.len() > 2 {
            points.clear();
        }
        v.judge(&format!("{i} {p:?}"), &whole, p.area().0 * length, 1e-5, &points);
    }
    v.end("tubes");
}

/// Straight pieces with mitred corners in one plane: the area times the length of the path.
#[test]
fn along_mitred_frames() {
    let (mut r, mut v) = (Rng(4), Verdict::new());
    for i in 0..80 {
        let k = r.u(0.3, 3.);
        let p = Profile::random(&mut r, k, true);
        let closed = i % 4 == 0;
        let corners: Vec<Pnt> = if closed {
            let (w, h) = (k * r.u(5., 20.), k * r.u(5., 20.));
            [(0., 0.), (0., h), (w, h), (w, 0.)].map(|q| Pnt::new(q.0, 0., q.1)).to_vec()
        } else {
            let mut a: f64 = 0.;
            let mut q = vec![Pnt::new(0., 0., 0.)];
            for j in 0..2 + r.below(4) {
                let l = k * r.u(6., 15.);
                let b = *q.last().unwrap();
                q.push(Pnt::new(b.x() + l * a.sin(), 0., b.z() + l * a.cos()));
                a += if j % 2 == 0 { r.u(0.1, 1.8) } else { -r.u(0.1, 1.8) };
            }
            q
        };
        let mut length: f64 = corners.windows(2).map(|w| w[0].distance(&w[1])).sum();
        if closed {
            length += corners[3].distance(&corners[0]);
        }
        let mut mk = MakePipeShell::new(&polygon(&corners, closed));
        mk.set_transition_mode(TransitionMode::Right);
        // In the middle of the first piece of a frame there would be no corner to start from.
        mk.add(p.wire(&FLAT).as_shape(), false, false).unwrap();
        mk.build().unwrap();
        if !mk.is_done() || !mk.make_solid().unwrap() {
            v.cases += 1;
            v.bad.push(format!("{i} {p:?} closed {closed}: no solid, {:?}", mk.get_status()));
            continue;
        }
        v.judge(&format!("{i} {p:?} closed {closed} corners {}", corners.len()), mk.shape(), p.area().0 * length, 1e-5, &[]);
    }
    v.end("mitred frames");
}

/// Ruled walls between polygons with as many corners: Simpson's rule is exact, for the walls are linear in z.
#[test]
fn ruled_lofts_of_polygons() {
    let (mut r, mut v) = (Rng(5), Verdict::new());
    for i in 0..100 {
        let n = 3 + r.below(20) as usize;
        let k = r.u(1., 20.);
        let twist = if i % 2 == 0 { 0. } else { r.u(-0.9, 0.9) / n as f64 * PI };
        let mut z = 0.;
        let sections: Vec<(f64, Vec<(f64, f64)>)> = (0..2 + r.below(6))
            .map(|j| {
                let p = (0..n)
                    .map(|c| {
                        let (a, q) = (2. * PI * c as f64 / n as f64 + twist * j as f64, k * r.u(0.7, 1.));
                        (q * a.cos(), q * a.sin())
                    })
                    .collect();
                let at = (z, p);
                z += k * r.u(0.1, 2.);
                at
            })
            .collect();
        let area = |p: &Vec<(f64, f64)>| Profile::Polygon(p.clone()).area().0;
        let mix = |a: &Vec<(f64, f64)>, b: &Vec<(f64, f64)>, f: f64| -> Vec<(f64, f64)> {
            a.iter().zip(b).map(|(p, q)| (p.0 + (q.0 - p.0) * f, p.1 + (q.1 - p.1) * f)).collect()
        };
        let volume: f64 = sections
            .windows(2)
            .map(|w| (w[1].0 - w[0].0) / 6. * (area(&w[0].1) + 4. * area(&mix(&w[0].1, &w[1].1, 0.5)) + area(&w[1].1)))
            .sum();
        let mut mk = ThruSections::new(true, true, 1e-6);
        for (z, p) in &sections {
            mk.add_wire(&Profile::Polygon(p.clone()).wire(&Seat { o: Vec3::new(0., 0., *z), ..FLAT }));
        }
        mk.build().unwrap();
        let mut points = Vec::new();
        for _ in 0..8 {
            let j = r.below(sections.len() as u64 - 1) as usize;
            let f = r.u(0.03, 0.97);
            let (x, y) = (r.u(-1., 1.) * k, r.u(-1., 1.) * k);
            if let Some(inside) = Profile::Polygon(mix(&sections[j].1, &sections[j + 1].1, f)).holds(x, y, 0.01 * k) {
                points.push((Pnt::new(x, y, sections[j].0 + f * (sections[j + 1].0 - sections[j].0)), inside));
            }
        }
        v.judge(&format!("{i} corners {n} sections {} twist {twist}", sections.len()), mk.shape(), volume, 1e-7, &points);
    }
    v.end("ruled lofts");
}

/// A smooth loft through sections that grow evenly is a cone's piece, whatever the distances and the smoothing.
#[test]
fn smooth_lofts_of_growing_sections() {
    let (mut r, mut v) = (Rng(6), Verdict::new());
    for i in 0..100 {
        let k = r.u(1., 10.);
        let p = Profile::random(&mut r, k, i % 2 == 0);
        let height = k * r.u(0.5, 6.);
        let end = r.u(0.3, 1.7);
        let mut at: Vec<f64> = (0..r.below(6)).map(|_| r.u(0.05, 0.95)).chain([0., 1.]).collect();
        at.sort_by(f64::total_cmp);
        at.dedup_by(|a, b| (*a - *b).abs() < 0.02);
        let mut mk = ThruSections::new(true, false, 1e-6);
        if i % 3 == 0 {
            mk.set_max_degree(3);
            mk.check_compatibility(false);
        }
        mk.set_smoothing(i % 7 == 6 && i % 3 != 0);
        for f in &at {
            mk.add_wire(&p.scaled(1. + (end - 1.) * f).wire(&Seat { o: Vec3::new(0., 0., height * f), ..FLAT }));
        }
        mk.build().unwrap();
        let volume = p.area().0 * height * (1. + end + end * end) / 3.;
        let points: Vec<_> = (0..8)
            .filter_map(|_| {
                let f = r.u(0.03, 0.97);
                let (x, y) = (r.u(-1.5, 1.5) * k, r.u(-1.5, 1.5) * k);
                Some((Pnt::new(x, y, f * height), p.scaled(1. + (end - 1.) * f).holds(x, y, 0.02 * k)?))
            })
            .collect();
        v.judge(&format!("{i} {p:?} height {height} end {end} at {at:?}"), mk.shape(), volume, 1e-5, &points);
    }
    v.end("smooth lofts");
}

/// A closed line about the z axis that starts turned by `angle` (degrees): an ellipse of the half axes `a` and `b`.
fn turned_ellipse(z: f64, angle: f64, a: f64, b: f64) -> Wire {
    let (sin, cos) = angle.to_radians().sin_cos();
    let seat = Seat { o: Vec3::new(0., 0., z), x: Vec3::new(cos, sin, 0.), y: Vec3::new(-sin, cos, 0.) };
    let line: HCurve = Arc::new(Curve::Ellipse(Ellipse::new(seat.ax(), a, b).unwrap()));
    MakeWire::from_edges(&[MakeEdge::curve(&line).unwrap().edge().unwrap().clone()]).unwrap().wire().unwrap().clone()
}

/// Circles that start at other angles. Up to 36 degrees (a tenth of the circle) their starts belong together and the wall is
/// twisted: every level is a circle whose radius the law of cosines tells. Beyond that each start gets a corner of its own.
#[test]
fn lofts_of_turned_circles() {
    let (mut r, mut v) = (Rng(8), Verdict::new());
    for i in 0..120 {
        let (p, q, height) = (r.u(1., 10.), r.u(1., 10.), r.u(1., 20.));
        let (from, by) = (r.u(-180., 180.), r.u(-60., 60.));
        if (by.abs() - 36.).abs() < 1. {
            continue;
        }
        let cos = if by.abs() < 36. { by.to_radians().cos() } else { 1. };
        let mut mk = ThruSections::new(true, i % 2 == 0, 1e-6);
        mk.add_wire(&turned_ellipse(0., from, p, p));
        mk.add_wire(&turned_ellipse(height, from + by, q, q));
        mk.build().unwrap();
        let points: Vec<_> = (0..6)
            .filter_map(|_| {
                let (x, y, f) = (r.u(-1., 1.) * p.max(q), r.u(-1., 1.) * p.max(q), r.u(0.03, 0.97));
                let radius = ((1. - f) * (1. - f) * p * p + f * f * q * q + 2. * f * (1. - f) * p * q * cos).sqrt();
                let beside = x.hypot(y) - radius;
                (beside.abs() > 0.02 * radius).then(|| (Pnt::new(x, y, f * height), beside < 0.))
            })
            .collect();
        let volume = PI * height / 3. * (p * p + q * q + p * q * cos);
        v.judge(&format!("{i} circles {p} {q} height {height} turned by {by}"), mk.shape(), volume, 1e-5, &points);
    }
    v.end("lofts of turned circles");
}

/// The corners of several ellipses that start at other angles stay in their order. In OCCT each of these is valid, and from
/// some height on inside out. The volumes are integrals of the splines made outside of the kernel; the level lines of these
/// bodies cross nowhere.
#[test]
fn lofts_of_turned_ellipses() {
    let mut v = Verdict::new();
    let first = [(0., -20.3034, 0.7801, 0.4352), (0.9305, 20.2602, 0.825, 0.6323), (5.1551, -11.3844, 1.3379, 0.9684), (8.5469, 1.713, 1.0079, 0.6134)];
    let second = [(0., -11.6739, 6.7026, 5.5197), (22.7574, 23.1204, 5.3573, 2.883), (46.877, 7.7178, 5.2252, 4.6035), (70.9965, -12.4539, 8.5288, 4.4322)];
    let third = [(0., 18.3113, 4.0173, 2.9217), (8.1368, 23.4026, 4.1262, 3.0804), (15.9051, 1.7658, 2.955, 1.319), (22.3518, -13.1618, 3.9547, 1.7252)];
    for (sections, volume) in [(first, 25.594514980), (second, 5382.859904246), (third, 647.614330221)] {
        let mut mk = ThruSections::new(true, false, 1e-6);
        for (z, angle, a, b) in sections {
            mk.add_wire(&turned_ellipse(z, angle, a, b));
        }
        mk.build().unwrap();
        v.judge(&format!("ellipses {sections:?}"), mk.shape(), volume, 1e-8, &[]);
    }
    v.end("lofts of turned ellipses");
}

/// The order of the wire, its direction and the place it starts from do not change a loft.
#[test]
fn lofts_of_turned_wires() {
    let (mut r, mut v) = (Rng(7), Verdict::new());
    for i in 0..60 {
        let n = 3 + r.below(6) as usize;
        let k = r.u(1., 10.);
        let p: Vec<(f64, f64)> = (0..n).map(|c| (2. * PI * c as f64 / n as f64, k * r.u(0.8, 1.))).map(|(a, q)| (q * a.cos(), q * a.sin())).collect();
        let area = Profile::Polygon(p.clone()).area().0;
        let mut mk = ThruSections::new(true, i % 2 == 0, 1e-6);
        let m = 2 + r.below(3);
        for j in 0..m {
            let mut q = p.clone();
            q.rotate_left(r.below(n as u64) as usize);
            if r.below(2) == 0 {
                q.reverse();
            }
            let w = Profile::Polygon(q).wire(&Seat { o: Vec3::new(0., 0., k * j as f64), ..FLAT });
            mk.add_wire(&if r.below(3) == 0 { w.oriented(Orientation::Reversed) } else { w });
        }
        mk.build().unwrap();
        v.judge(&format!("{i} corners {n} sections {m}"), mk.shape(), area * k * (m - 1) as f64, 1e-6, &[]);
    }
    v.end("turned wires");
}
