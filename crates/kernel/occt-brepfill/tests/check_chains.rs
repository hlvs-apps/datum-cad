// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Whole sweeps as datum builds them: many pieces with a section at both ends, their skins sewn together and closed.
//! What is right comes from calculus: the area times the way of its centre, and points inside and outside.
#![allow(clippy::type_complexity)]

use std::f64::consts::PI;
use std::sync::Arc;

use occt_approx::interpolate::GeomApiInterpolate;
use occt_brepbuilder::make_edge::MakeEdge;
use occt_brepbuilder::make_solid::MakeSolid;
use occt_brepbuilder2::brep_lib::curves::build_curve3d;
use occt_brepbuilder2::find_surface::make_face_wire;
use occt_brepbuilder2::make_wire::MakeWire;
use occt_brepfill::api::{MakePipeShell, ThruSections};
use occt_brepfill::TypeOfContact;
use occt_check::analyzer::Analyzer;
use occt_classify::brep_class3d::SolidClassifier;
use occt_geom::geom2d::{Curve2d, HCurve2d, Line2d};
use occt_geom::{BSplineCurve, Circle, Curve, CylindricalSurface, GeomCurve, HCurve, HSurface, Shape as Cont, Surface};
use occt_gp::{Ax2, Ax3, Dir, Dir2d, Pnt, Pnt2d, Vec3};
use occt_gprop::brep_gprop::{surface_properties, volume_properties_eps};
use occt_sewing::Sewing;
use occt_topo::top_abs::{ShapeEnum, State};
use occt_topo::top_exp::{self, Explorer};
use occt_topo::topods::{self, Edge, Shape, Wire};

type Outcome<T> = Result<T, Box<dyn std::error::Error>>;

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

/// Where a section stands: its x and y axis and its origin.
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
}

fn line(a: &Pnt, b: &Pnt) -> Edge {
    MakeEdge::from_points(a, b).unwrap().edge().unwrap().clone()
}

/// An outline of lines and arcs round corners.
#[derive(Clone, Debug)]
struct Outline {
    corners: Vec<(f64, f64)>,
    /// The radius of the round corners, or 0. The corners are those of a rectangle then.
    round: f64,
}

impl Outline {
    fn random(r: &mut Rng, k: f64) -> Outline {
        if r.below(3) == 0 {
            let (w, h) = (k * r.u(0.5, 0.9), k * r.u(0.3, 0.7));
            return Outline { corners: vec![(w, -h), (w, h), (-w, h), (-w, -h)], round: h.min(w) * r.u(0.1, 0.9) };
        }
        let n = 3 + r.below(9) as usize;
        let p: Vec<_> = (0..n).map(|i| (2. * PI * i as f64 / n as f64, k * r.u(0.5, 1.))).map(|(a, q)| (q * a.cos(), q * a.sin())).collect();
        let (_, x, y) = area(&p);
        Outline { corners: p.iter().map(|q| (q.0 - x, q.1 - y)).collect(), round: 0. }
    }
    fn area(&self) -> f64 {
        area(&self.corners).0 - (4. - PI) * self.round * self.round
    }
    fn scaled(&self, f: f64) -> Outline {
        Outline { corners: self.corners.iter().map(|p| (p.0 * f, p.1 * f)).collect(), round: self.round * f }
    }
    fn holds(&self, x: f64, y: f64, margin: f64) -> Option<bool> {
        if self.round > 0. {
            let (w, h) = self.corners[1];
            let (dx, dy) = (x.abs() - w + self.round, y.abs() - h + self.round);
            let d = dx.max(0.).hypot(dy.max(0.)) + dx.max(dy).min(0.) - self.round;
            return (d.abs() > margin).then_some(d < 0.);
        }
        let (mut inside, mut near) = (false, f64::MAX);
        for (i, a) in self.corners.iter().enumerate() {
            let b = self.corners[(i + 1) % self.corners.len()];
            if (a.1 > y) != (b.1 > y) && x < (b.0 - a.0) * (y - a.1) / (b.1 - a.1) + a.0 {
                inside = !inside;
            }
            let (dx, dy) = (b.0 - a.0, b.1 - a.1);
            let t = (((x - a.0) * dx + (y - a.1) * dy) / (dx * dx + dy * dy)).clamp(0., 1.);
            near = near.min((x - a.0 - t * dx).hypot(y - a.1 - t * dy));
        }
        (near > margin).then_some(inside)
    }
    fn wire(&self, s: &Seat) -> Wire {
        let mut w = MakeWire::new();
        let p = &self.corners;
        let r = self.round;
        for i in 0..p.len() {
            let (a, b) = (p[i], p[(i + 1) % p.len()]);
            let l = (b.0 - a.0).hypot(b.1 - a.1);
            let d = ((b.0 - a.0) / l, (b.1 - a.1) / l);
            w.add_edge(&line(&s.at(a.0 + r * d.0, a.1 + r * d.1), &s.at(b.0 - r * d.0, b.1 - r * d.1))).unwrap();
            if r > 0. {
                let c = s.at(b.0 - r * d.0 - r * d.1, b.1 - r * d.1 + r * d.0);
                let x = s.x * d.1 - s.y * d.0;
                let ax = Ax2::new(c, Dir::from_vec(s.x.crossed(&s.y)).unwrap(), Dir::from_vec(x).unwrap()).unwrap();
                let arc: HCurve = Arc::new(Curve::Circle(Circle::new(ax, r).unwrap()));
                w.add_edge(MakeEdge::curve_params(&arc, 0., PI / 2.).unwrap().edge().unwrap()).unwrap();
            }
        }
        w.wire().unwrap().clone()
    }
}

fn area(p: &[(f64, f64)]) -> (f64, f64, f64) {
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

fn wire_of(e: &Edge) -> Wire {
    MakeWire::from_edges(std::slice::from_ref(e)).unwrap().wire().unwrap().clone()
}

/// datum's `sew_stretches`: the skins and the caps make one solid.
fn sewn(skins: &[Shape], caps: &[Wire]) -> Outcome<Shape> {
    let mut sew = Sewing::new(1e-6, true, true, true, false);
    for s in skins {
        let mut x = Explorer::new(s, ShapeEnum::Face, ShapeEnum::Shape);
        while x.more() {
            sew.add(x.current())?;
            x.next();
        }
    }
    for c in caps {
        sew.add(make_face_wire(c, true)?.1.ok_or("no cap")?.as_shape())?;
    }
    sew.perform()?;
    if sew.nb_free_edges() != 0 {
        return Err(format!("{} free edges", sew.nb_free_edges()).into());
    }
    let mut x = Explorer::new(sew.sewed_shape(), ShapeEnum::Shell, ShapeEnum::Shape);
    let mut shells = Vec::new();
    while x.more() {
        shells.push(topods::shell(x.current())?);
        x.next();
    }
    if shells.len() != 1 {
        return Err(format!("{} shells", shells.len()).into());
    }
    Ok(MakeSolid::from_shells(&shells)?.shape().clone())
}

/// The sweeps are made with a tolerance of 1e-4.
const FIT: f64 = 5e-5;

struct Verdict {
    cases: usize,
    points: usize,
    bad: Vec<String>,
}

impl Verdict {
    fn new() -> Self {
        Verdict { cases: 0, points: 0, bad: Vec::new() }
    }
    /// The walls may lie `fit` away from the right ones. The volume, and points inside and outside.
    fn judge(&mut self, name: &str, s: Outcome<Shape>, volume: f64, fit: f64, points: &[(Pnt, bool)]) {
        self.cases += 1;
        let s = match s {
            Ok(s) => s,
            Err(e) => return self.bad.push(format!("{name}: {e}")),
        };
        if !Analyzer::new(&s, true).and_then(|a| a.is_valid(&s)).unwrap_or(false) {
            self.bad.push(format!("{name}: not valid"));
        }
        let got = volume_properties_eps(&s, 1e-7, false, false).unwrap().0.mass();
        let skin = surface_properties(&s, false).unwrap().mass();
        if !((got.abs() - volume).abs() <= fit * skin + 1e-7 * volume) {
            self.bad.push(format!("{name}: volume {got}, right is {volume}"));
        }
        let mut c = SolidClassifier::new(&s).unwrap();
        for (p, inside) in points {
            self.points += 1;
            c.perform(p, 1e-7).unwrap();
            if (c.state() == State::In) != (*inside == (got > 0.)) {
                self.bad.push(format!("{name}: {:?} is {:?}, right is inside: {inside}", (p.x(), p.y(), p.z()), c.state()));
            }
        }
    }
    fn end(self, what: &str) {
        println!("{what}: {} bodies, {} points, {} wrong", self.cases, self.points, self.bad.len());
        self.bad.iter().take(30).for_each(|b| println!("  {b}"));
        assert!(self.bad.is_empty());
    }
}

/// `OcctCtx::helix_sweep`: threads and springs of many turns, in half turns.
#[test]
fn threads_and_springs() {
    let (mut r, mut v) = (Rng(11), Verdict::new());
    for i in 0..30 {
        let k = r.u(0.2, 2.);
        let (radius, pitch, turns) = (k * r.u(1.5, 15.), k * r.u(2.2, 5.), if i % 3 == 0 { r.u(0.1, 1.) } else { r.u(1., 9.) });
        let p = Outline::random(&mut r, k);
        let axis = Ax3::new(Pnt::new(-radius, 0., 0.), Dir::DZ, Dir::DX).unwrap();
        let cyl: HSurface = Arc::new(Surface::Cylinder(CylindricalSurface::new(axis, radius).unwrap()));
        let l: HCurve2d = Arc::new(Curve2d::Line(Line2d::from_pnt_dir(Pnt2d::new(0., 0.), Dir2d::new(2. * PI, pitch).unwrap())));
        let per = (2. * PI).hypot(pitch);
        let n = ((turns * 2. - 1e-9).ceil() as usize).max(1);
        let seat = |f: f64| {
            let t = 2. * PI * turns * f;
            let (s, c) = t.sin_cos();
            Seat { o: Vec3::new(radius * (c - 1.), radius * s, pitch * turns * f), x: Vec3::new(c, s, 0.), y: Vec3::new(0., 0., 1.) }
        };
        let build = || -> Outcome<Shape> {
            let sections: Vec<Wire> = (0..=n).map(|j| p.wire(&seat(j as f64 / n as f64))).collect();
            let mut skins = Vec::new();
            for j in 0..n {
                let at = |j: usize| turns * per * j as f64 / n as f64;
                let e = MakeEdge::pcurve_params(&l, &cyl, at(j), at(j + 1))?.edge()?.clone();
                build_curve3d(&e, 1e-6, Cont::C1, 14, 30)?;
                let mut mk = MakePipeShell::new(&wire_of(&e));
                mk.set_mode_binormal(&Dir::DZ)?;
                mk.add_at(sections[j].as_shape(), &top_exp::first_vertex(&e, true), false, false)?;
                mk.add_at(sections[j + 1].as_shape(), &top_exp::last_vertex(&e, true), false, false)?;
                mk.build()?;
                if !mk.is_done() {
                    return Err("not done".into());
                }
                skins.push(mk.shape().clone());
            }
            sewn(&skins, &[sections[0].clone(), sections[n].clone()])
        };
        let points: Vec<_> = (0..12)
            .filter_map(|_| {
                let (x, y) = (r.u(-1.05, 1.05) * k, r.u(-1.05, 1.05) * k);
                Some((seat(r.u(0.02, 0.98)).at(x, y), p.holds(x, y, 0.02 * k)?))
            })
            .collect();
        v.judge(&format!("{i} {p:?} radius {radius} pitch {pitch} turns {turns}"), build(), p.area() * 2. * PI * radius * turns, FIT, &points);
    }
    v.end("threads and springs");
}

/// The curve, its first and second derivative.
fn d2(c: &BSplineCurve, u: f64) -> (Vec3, Vec3, Vec3) {
    let d = c.d2(u).unwrap();
    (Vec3::from_xyz(d.p.xyz()), d.d1, d.d2)
}

fn unit(v: Vec3) -> Vec3 {
    v * (1. / v.magnitude())
}

/// `OcctCtx::sweep_point_path`: a rail or a loop through points, upright, in pieces with an auxiliary spine.
#[test]
fn rails_and_loops() {
    let (mut r, mut v) = (Rng(12), Verdict::new());
    for i in 0..40 {
        let closed = i % 3 == 2;
        let k = r.u(0.3, 3.);
        let p = Outline::random(&mut r, k);
        let n = if closed { 5 + r.below(9) as usize } else { 3 + r.below(16) as usize };
        let mut pts: Vec<Pnt> = (0..n)
            .map(|j| {
                if closed {
                    let a = 2. * PI * j as f64 / n as f64;
                    let q = k * n as f64 * r.u(1.5, 1.8);
                    Pnt::new(q * a.cos(), q * a.sin(), k * r.u(-2., 2.))
                } else {
                    Pnt::new(9. * k * j as f64, k * r.u(-3., 3.), k * (0.8 * j as f64 + r.u(-1., 1.)))
                }
            })
            .collect();
        let mut u = vec![0.];
        for j in 1..n + usize::from(closed) {
            u.push(u[j - 1] + pts[j - 1].distance(&pts[j % n]));
        }
        let through = |p: &[Pnt], u: &[f64]| -> BSplineCurve {
            let mut g = GeomApiInterpolate::with_parameters(p, u, closed, 1e-9).unwrap();
            g.perform().unwrap();
            g.curve().unwrap()
        };
        let c = through(&pts, &u);
        let (u0, u1) = (c.first_parameter(), c.last_parameter());
        let spans = c.nb_knots() as usize - 1;
        let ns = (spans * 32).max(512);
        let tilt = if i % 2 == 0 { 0. } else { 0.4 };
        let up = |u: f64| unit(Vec3::new(tilt * (u / (40. * k)).sin(), tilt * (u / (30. * k)).cos(), 1.));
        let up = |t: f64| if closed { unit(Vec3::new(tilt * (2. * PI * (t - u0) / (u1 - u0)).sin(), 0., 1.)) } else { up(t) };
        let seat = |t: f64| {
            let (o, a, _) = d2(&c, t);
            let along = unit(a);
            let w = up(t);
            let y = unit(w - along * w.dot(&along));
            Seat { o, x: y.crossed(&along), y }
        };
        let (mut length, mut bend) = (0., 0f64);
        for j in 0..=ns {
            let (_, a, b) = d2(&c, u0 + (u1 - u0) * j as f64 / ns as f64);
            bend = bend.max(a.crossed(&b).magnitude() / a.magnitude().powi(3));
        }
        // Simpson's rule on every span: the derivative is smooth there.
        let knots = c.knots().to_vec();
        for w in knots.windows(2) {
            let h = (w[1] - w[0]) / 64.;
            let f = |j: usize| d2(&c, w[0] + h * j as f64).1.magnitude();
            length += (0..32).map(|j| h / 3. * (f(2 * j) + 4. * f(2 * j + 1) + f(2 * j + 2))).sum::<f64>();
        }
        if bend * 1.2 * k > 0.9 {
            continue; // it would fold
        }
        let lift = (0.05 / bend).clamp(1e-3, 1.);
        let ng = (spans * 8).max(64);
        let gu: Vec<f64> = (0..=ng).map(|j| if j == ng { u1 } else { u0 + (u1 - u0) * j as f64 / ng as f64 }).collect();
        let gp: Vec<Pnt> = gu[..ng + usize::from(!closed)].iter().map(|t| seat(*t).at(0., lift)).collect();
        let guide = through(&gp, &gu);
        let pieces = if closed { 4 + r.below(4) as usize } else { 1 + r.below(6) as usize };
        let margin = 4. * (u1 - u0) / ns as f64;
        let build = || -> Outcome<Shape> {
            let spine: HCurve = Arc::new(Curve::BSpline(c.clone()));
            let guide: HCurve = Arc::new(Curve::BSpline(guide.clone()));
            let mut skins = Vec::new();
            let at = |j: usize| u0 + (u1 - u0) * j as f64 / pieces as f64;
            for j in 0..pieces {
                let (a, b) = (at(j), at(j + 1));
                let (mut ga, mut gb) = (a - margin, b + margin);
                if !closed {
                    (ga, gb) = (ga.max(u0), gb.min(u1));
                }
                let e = MakeEdge::curve_params(&spine, a, b)?.edge()?.clone();
                let g = MakeEdge::curve_params(&guide, ga, gb)?.edge()?.clone();
                let mut mk = MakePipeShell::new(&wire_of(&e));
                mk.set_mode_auxiliary_spine(&wire_of(&g), false, TypeOfContact::NoContact)?;
                let inner = 1 + knots.iter().filter(|q| **q > a && **q < b).count() as i32;
                mk.set_max_segments((4 * inner).max(30));
                mk.add_at(p.wire(&seat(a)).as_shape(), &top_exp::first_vertex(&e, true), false, false)?;
                let end = if closed && j + 1 == pieces { u0 } else { b };
                mk.add_at(p.wire(&seat(end)).as_shape(), &top_exp::last_vertex(&e, true), false, false)?;
                mk.build()?;
                if !mk.is_done() {
                    return Err("not done".into());
                }
                skins.push(mk.shape().clone());
            }
            let caps = if closed { vec![] } else { vec![p.wire(&seat(u0)), p.wire(&seat(u1))] };
            sewn(&skins, &caps)
        };
        let points: Vec<_> = (0..12)
            .filter_map(|_| {
                let (x, y) = (r.u(-1.05, 1.05) * k, r.u(-1.05, 1.05) * k);
                Some((seat(r.u(u0 + 0.02 * (u1 - u0), u1 - 0.02 * (u1 - u0))).at(x, y), p.holds(x, y, 0.02 * k)?))
            })
            .collect();
        pts.truncate(4);
        v.judge(&format!("{i} closed {closed} points {n} pieces {pieces} {p:?} from {pts:?}"), build(), p.area() * length, FIT, &points);
    }
    v.end("rails and loops");
}

/// `OcctCtx::analytic_sweep_sections`: arcs and whole rings with stations of changing size.
#[test]
fn rings_with_stations() {
    let (mut r, mut v) = (Rng(13), Verdict::new());
    for i in 0..40 {
        let closed = i % 2 == 0;
        let k = r.u(0.3, 3.);
        let radius = k * r.u(1.6, 12.);
        let angle = if closed { 2. * PI } else { r.u(0.2, 6.1) };
        let p = Outline::random(&mut r, k);
        let spans = (2 + r.below(5) as usize).max((angle / PI).ceil() as usize);
        let mut grow: Vec<f64> = (0..=spans).map(|_| r.u(0.6, 1.)).collect();
        if closed {
            grow[spans] = grow[0];
        }
        let ax = Ax2::new(Pnt::new(radius, 0., 0.), Dir::DY, Dir::new(-1., 0., 0.).unwrap()).unwrap();
        let circle: HCurve = Arc::new(Curve::Circle(Circle::new(ax, radius).unwrap()));
        let seat = |t: f64| {
            let (s, c) = t.sin_cos();
            Seat { o: Vec3::new(radius * (1. - c), 0., radius * s), x: Vec3::new(c, 0., -s), y: Vec3::new(0., 1., 0.) }
        };
        let at = |j: usize| angle * j as f64 / spans as f64;
        let build = || -> Outcome<Shape> {
            let sections: Vec<Wire> = (0..=spans).map(|j| p.scaled(grow[j]).wire(&seat(if closed && j == spans { 0. } else { at(j) }))).collect();
            let mut skins = Vec::new();
            for j in 0..spans {
                let edges = (((at(j + 1) - at(j)) / (PI / 2.) - 1e-10).ceil() as usize).max(1);
                let mut w = MakeWire::new();
                for q in 0..edges {
                    let t = |q: usize| at(j) + (at(j + 1) - at(j)) * q as f64 / edges as f64;
                    w.add_edge(MakeEdge::curve_params(&circle, t(q), t(q + 1))?.edge()?)?;
                }
                let spine = w.wire()?.clone();
                let (first, last) = top_exp::wire_vertices(&spine);
                let mut mk = MakePipeShell::new(&spine);
                mk.set_mode_frenet(true)?;
                mk.add_at(sections[j].as_shape(), &first, false, false)?;
                mk.add_at(sections[j + 1].as_shape(), &last, false, false)?;
                mk.build()?;
                if !mk.is_done() {
                    return Err("not done".into());
                }
                skins.push(mk.shape().clone());
            }
            let caps = if closed { vec![] } else { vec![sections[0].clone(), sections[spans].clone()] };
            sewn(&skins, &caps)
        };
        // Between two stations the section grows evenly.
        let volume = grow.windows(2).map(|g| (g[0] * g[0] + g[0] * g[1] + g[1] * g[1]) / 3.).sum::<f64>() * p.area() * radius * angle / spans as f64;
        let points: Vec<_> = (0..12)
            .filter_map(|_| {
                let (j, f) = (r.below(spans as u64) as usize, r.u(0.02, 0.98));
                let (x, y) = (r.u(-1.05, 1.05) * k, r.u(-1.05, 1.05) * k);
                let q = p.scaled(grow[j] + (grow[j + 1] - grow[j]) * f);
                Some((seat(at(j) + (at(j + 1) - at(j)) * f).at(x, y), q.holds(x, y, 0.02 * k)?))
            })
            .collect();
        // The centre of a section that grows moves nowhere, so the way of the centre is the circle.
        v.judge(&format!("{i} {p:?} radius {radius} angle {angle} sizes {grow:?}"), build(), volume, FIT, &points);
    }
    v.end("rings");
}

/// Gears with a twist: ruled walls between turned copies. Each corner goes to its own image.
fn gears(check: bool) {
    let (mut r, mut v) = (Rng(14), Verdict::new());
    for i in 0..15 {
        let teeth = 5 + r.below(20) as usize;
        let k = r.u(3., 30.);
        let h = k * r.u(0.05, 0.12);
        let step = 2. * PI / teeth as f64;
        let mut p = Vec::new();
        for t in 0..teeth {
            for (a, q) in [(0.05, k - h), (0.2, k), (0.27, k + h), (0.45, k + h), (0.52, k), (0.67, k - h)] {
                let a = step * (t as f64 + a);
                p.push((q * a.cos(), q * a.sin()));
            }
        }
        let height = k * r.u(0.3, 3.);
        let twist = r.u(0.05, 5.) * if r.below(2) == 0 { 1. } else { -1. };
        let n = ((twist.abs() / 0.12).ceil() as usize).clamp(2, 64);
        let turned = |f: f64, z: f64| {
            let (s, c) = f.sin_cos();
            Seat { o: Vec3::new(0., 0., z), x: Vec3::new(c, s, 0.), y: Vec3::new(-s, c, 0.) }
        };
        let g = Outline { corners: p.clone(), round: 0. };
        let mut mk = ThruSections::new(true, true, 1e-6);
        mk.check_compatibility(check);
        for j in 0..=n {
            let f = j as f64 / n as f64;
            mk.add_wire(&g.wire(&turned(twist * f, height * f)));
        }
        mk.build().unwrap();
        // Half way between two sections each corner lies in the middle of a chord.
        let area = g.area();
        let mid = area * (twist / n as f64 / 2.).cos().powi(2);
        let points: Vec<_> = (0..12)
            .filter_map(|_| {
                let (j, f) = (r.below(n as u64) as f64, r.u(0.02, 0.98));
                let (x, y) = (r.u(-1.1, 1.1) * k, r.u(-1.1, 1.1) * k);
                let (s, c) = (twist / n as f64).sin_cos();
                let q: Vec<_> = p.iter().map(|q| (q.0 + f * (c * q.0 - s * q.1 - q.0), q.1 + f * (s * q.0 + c * q.1 - q.1))).collect();
                let inside = Outline { corners: q, round: 0. }.holds(x, y, 0.01 * k)?;
                Some((turned(twist * j / n as f64, height * (j + f) / n as f64).at(x, y), inside))
            })
            .collect();
        v.judge(&format!("{i} teeth {teeth} k {k} twist {twist} sections {n}"), Ok(mk.shape().clone()), height / 6. * (2. * area + 4. * mid), 0., &points);
    }
    v.end("gears");
}

#[test]
fn twisted_gears() {
    gears(false);
}

/// `OcctCtx::gear_prism` leaves the check of the sections on. `BRepFill_CompatibleWires` then starts each section at the
/// corner nearest to where the one before starts, in OCCT as here: a turn of more than a third of a tooth from one section
/// to the next joins each corner to the image of its neighbour, and the teeth are 1 % too large.
#[test]
#[ignore = "fault: OCCT and the port join the wrong corners of twisted gears when the compatibility of the sections is looked at"]
fn twisted_gears_as_datum_calls_it() {
    gears(true);
}
