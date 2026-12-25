// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Drawings against an answer without a kernel: the bodies are made of boxes, cylinders, cones, balls and rings, and
//! what lies before a point is worked out from their equations. A seen line has nothing before it, a hidden one has,
//! and where the bodies end, or one ends before another, there is a seen line.

use occt_brepadaptor::BRepAdaptorCurve;
use occt_geom::Circle;
use occt_gp::{Ax2, Circ, Dir, Pnt, XYZ};
use occt_hlr::hlralgo::Projector;
use occt_hlr::hlrbrep::{compound_of_edges, Algo, TypeOfResultingEdge as Kind};
use occt_testkit::{f, fa, fs};
use occt_prim::api::{MakeBox, MakeOneAxis};
use occt_topo::{Builder, Edge, Explorer, Shape, ShapeEnum};
use serde_json::Value;
use std::f64::consts::PI;
use std::sync::Arc;

type V3 = [f64; 3];
fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: V3, b: V3) -> V3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
fn at(p: V3, d: V3, t: f64) -> V3 {
    [p[0] + d[0] * t, p[1] + d[1] * t, p[2] + d[2] * t]
}

struct Part {
    op: i32,
    kind: i32,
    size: V3,
    origin: V3,
    axes: [V3; 3],
}

impl Part {
    fn new(v: &Value) -> Part {
        let v = fs(v);
        let (z, x) = ([v[8], v[9], v[10]], [v[11], v[12], v[13]]);
        Part { op: v[0] as i32, kind: v[1] as i32, size: [v[2], v[3], v[4]], origin: [v[5], v[6], v[7]], axes: [x, cross(z, x), z] }
    }
    fn local(&self, p: V3, vector: bool) -> V3 {
        let q = if vector { p } else { at(p, self.origin, -1.0) };
        self.axes.map(|a| dot(a, q))
    }
    /// Below 0 inside.
    fn value(&self, q: V3) -> f64 {
        let [a, b, c] = self.size;
        let r = q[0].hypot(q[1]);
        let slab = |x: f64, l: f64| (-x).max(x - l);
        match self.kind {
            0 => slab(q[0], a).max(slab(q[1], b)).max(slab(q[2], c)),
            1 => (r - a).max(slab(q[2], b)),
            2 => (r - (a + (c - a) * q[2] / b)).max(slab(q[2], b)),
            3 => r.hypot(q[2]) - a,
            _ => (r - a).hypot(q[2]) - b,
        }
    }
    /// The places at which the line p + t d may cross the surface.
    fn crossings(&self, p: V3, d: V3, out: &mut Vec<f64>) {
        let (p, d) = (self.local(p, false), self.local(d, true));
        let [a, b, c] = self.size;
        let mut plane = |axis: usize, l: f64| {
            if d[axis].abs() > 1e-14 {
                out.extend([-p[axis] / d[axis], (l - p[axis]) / d[axis]]);
            }
        };
        match self.kind {
            0 => (0..3).for_each(|k| plane(k, self.size[k])),
            1 | 2 => plane(2, b),
            _ => {}
        }
        let mut quadratic = |qa: f64, qb: f64, qc: f64| {
            let disc = qb * qb - qa * qc;
            if qa.abs() > 1e-14 && disc >= 0.0 {
                out.extend([(-qb - disc.sqrt()) / qa, (-qb + disc.sqrt()) / qa]);
            } else if qa.abs() <= 1e-14 && qb.abs() > 1e-14 {
                out.push(-qc / (2.0 * qb));
            }
        };
        match self.kind {
            1 | 2 => {
                let k = if self.kind == 1 { 0.0 } else { (c - a) / b };
                let (r, dr) = (a + k * p[2], k * d[2]);
                quadratic(d[0] * d[0] + d[1] * d[1] - dr * dr, p[0] * d[0] + p[1] * d[1] - r * dr, p[0] * p[0] + p[1] * p[1] - r * r);
            }
            3 => quadratic(dot(d, d), dot(p, d), dot(p, p) - a * a),
            4 => {
                let (mid, reach) = (-dot(p, d), a + b + 1.0);
                const N: usize = 3000;
                let t = |i: usize| mid + reach * (2.0 * i as f64 / N as f64 - 1.0);
                for i in 0..N {
                    let (mut lo, mut hi) = (t(i), t(i + 1));
                    let inside = self.value(at(p, d, lo)) < 0.0;
                    if inside != (self.value(at(p, d, hi)) < 0.0) {
                        for _ in 0..50 {
                            let m = 0.5 * (lo + hi);
                            if (self.value(at(p, d, m)) < 0.0) == inside { lo = m } else { hi = m }
                        }
                        out.push(lo);
                    }
                }
            }
            _ => {}
        }
    }
}

struct Body(Vec<Part>);
impl Body {
    fn holds(&self, p: V3) -> bool {
        self.0.iter().fold(false, |inside, part| {
            let t = part.value(part.local(p, false)) < 0.0;
            match part.op {
                0 => inside || t,
                1 => inside && !t,
                _ => inside && t,
            }
        })
    }
}

/// The stretches of the line p + t d that lie in one of the bodies.
fn inside(bodies: &[Body], p: V3, d: V3) -> Vec<(f64, f64)> {
    let mut t = Vec::new();
    bodies.iter().flat_map(|b| &b.0).for_each(|part| part.crossings(p, d, &mut t));
    t.sort_by(f64::total_cmp);
    let mut out: Vec<(f64, f64)> = Vec::new();
    for w in t.windows(2).filter(|w| w[1] - w[0] > 1e-9) {
        if bodies.iter().any(|b| b.holds(at(p, d, 0.5 * (w[0] + w[1])))) {
            match out.last_mut() {
                Some(l) if w[0] - l.1 <= 1e-9 => l.1 = w[1],
                _ => out.push((w[0], w[1])),
            }
        }
    }
    out
}

fn edges(s: &Shape) -> Vec<BRepAdaptorCurve> {
    Explorer::find(s, ShapeEnum::Edge).map(Edge::from_shape_unchecked).filter_map(|e| BRepAdaptorCurve::new(&e).ok()).collect()
}

#[derive(Default)]
struct Count {
    points: usize,
    wrong_seen: usize,
    wrong_hidden: usize,
    borders: usize,
    missing: usize,
    notes: Vec<String>,
}

fn check(c: &Value, n: &mut Count) -> Result<(), String> {
    let e = |e: occt_hlr::Error| e.to_string();
    let id = c["id"].as_str().unwrap();
    let shapes: Vec<Shape> = c["bodies"].as_array().unwrap().iter().map(|t| occt_shapediff::read_text(t.as_str().unwrap()).unwrap()).collect();
    let bodies: Vec<Body> = c["recipes"].as_array().unwrap().iter().map(|b| Body(b.as_array().unwrap().iter().map(Part::new).collect())).collect();
    let (z, x): (V3, V3) = (fa(&c["n"]), fa(&c["x"]));
    let y = cross(z, x);
    let dir = |v: V3| Dir::from_xyz_unchecked(XYZ::new(v[0], v[1], v[2]));
    let mut a = Algo::new();
    shapes.iter().for_each(|s| a.add(s, 0));
    a.set_projector(Projector::from_ax2(&Ax2::new(Pnt::new(0.0, 0.0, 0.0), dir(z), dir(x)).unwrap()));
    a.update().map_err(e)?;
    a.hide().map_err(e)?;
    let (mut wrong, mut lines) = ([0, 0], Vec::new());
    for kind in [Kind::OutLine, Kind::Sharp] {
        for visible in [true, false] {
            let Some(s) = compound_of_edges(&mut a, None, kind, visible, true).map_err(e)? else { continue };
            for c in edges(&s) {
                let (u1, u2) = (c.first_parameter(), c.last_parameter());
                let p = |u: f64| c.d0(u).map(|p| [p.x(), p.y(), p.z()]).unwrap_or([f64::NAN; 3]);
                if visible {
                    let l: Vec<[f64; 2]> = (0..=200).map(|i| p(u1 + (u2 - u1) * i as f64 / 200.0)).map(|p| [dot(p, x), dot(p, y)]).collect();
                    lines.push(l);
                }
                let l = (0..20).map(|i| at(p(u1 + (u2 - u1) * (i + 1) as f64 / 20.0), p(u1 + (u2 - u1) * i as f64 / 20.0), -1.0)).map(|d| dot(d, d).sqrt()).sum::<f64>();
                if l < 0.05 {
                    continue;
                }
                for k in [0.2, 0.45, 0.7, 0.9] {
                    let p = p(u1 + (u2 - u1) * k);
                    // What lies before the point, beyond the thickness of the tolerances.
                    let before: f64 = inside(&bodies, p, z).iter().map(|(a, b)| (b - a.max(1e-4)).max(0.0)).sum();
                    // Beside the point too: a line that only grazes a body is neither.
                    let near: Vec<f64> = (0..8)
                        .map(|i| (i as f64 * std::f64::consts::FRAC_PI_4).sin_cos())
                        .map(|(s, c)| at(at(p, x, 2e-3 * c), y, 2e-3 * s))
                        .map(|p| inside(&bodies, p, z).iter().map(|(a, b)| (b - a.max(1e-2)).max(0.0)).sum())
                        .collect();
                    let bad = if visible { before > 0.05 && near.iter().all(|l| *l > 0.05) } else { before < 1e-6 && near.iter().all(|l| *l < 1e-6) };
                    if bad {
                        wrong[!visible as usize] += 1;
                        if std::env::var_os("HLR_TRUTH_ALL").is_some() {
                            println!("{id}: {kind:?} visible {visible}, {:?} of length {l:.3} at {k} is {p:.4?}, {before:.4} before it", c.get_type());
                        }
                    }
                    n.points += 1;
                }
            }
        }
    }
    // Along lines over the drawing: where the first surface ends there has to be a seen line.
    let mut seed = id.bytes().fold(7u64, |h, b| h.wrapping_mul(31).wrapping_add(b as u64));
    let mut random = || {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        (seed >> 33) as f64 / (1u64 << 31) as f64
    };
    let depth = |q: [f64; 2]| {
        let p = at(at([0.0; 3], x, q[0]), y, q[1]);
        inside(&bodies, p, z).last().map_or(f64::NEG_INFINITY, |l| l.1)
    };
    let mut missing = Vec::new();
    for i in 0..6 {
        let o = bodies[i % bodies.len()].0[0].origin;
        let mut near = |a: V3| dot(o, a) + random() * 24.0 - 12.0;
        let (p, q) = ([near(x), near(y)], [near(x), near(y)]);
        let on = |t: f64| [p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t];
        const N: usize = 150;
        let d: Vec<f64> = (0..=N).map(|i| depth(on(i as f64 / N as f64))).collect();
        for i in 0..N {
            let jump = |a: f64, b: f64| a != b && !((a - b).abs() < 0.3);
            if !jump(d[i], d[i + 1]) {
                continue;
            }
            let (mut lo, mut hi, mut dl, mut dh) = (i as f64 / N as f64, (i + 1) as f64 / N as f64, d[i], d[i + 1]);
            for _ in 0..30 {
                let m = 0.5 * (lo + hi);
                let dm = depth(on(m));
                if jump(dl, dm) { (hi, dh) = (m, dm) } else { (lo, dl) = (m, dm) }
            }
            if !jump(dl, dh) {
                continue;
            }
            n.borders += 1;
            let b = on(lo);
            let far = lines.iter().flat_map(|l| l.windows(2)).map(|w| {
                let (v, r) = ([w[1][0] - w[0][0], w[1][1] - w[0][1]], [b[0] - w[0][0], b[1] - w[0][1]]);
                let t = ((v[0] * r[0] + v[1] * r[1]) / (v[0] * v[0] + v[1] * v[1]).max(1e-30)).clamp(0.0, 1.0);
                (r[0] - t * v[0]).hypot(r[1] - t * v[1])
            }).fold(f64::INFINITY, f64::min);
            if !(far < 0.02) {
                missing.push(format!("({:.3} {:.3}) depth {dl:.3} and {dh:.3}, next line {far:.3}", b[0], b[1]));
            }
        }
    }
    n.wrong_seen += wrong[0];
    n.wrong_hidden += wrong[1];
    n.missing += missing.len();
    if wrong != [0, 0] || !missing.is_empty() {
        n.notes.push(format!("{id}: {} points drawn as seen are hidden, {} as hidden are seen, no line at {}", wrong[0], wrong[1], missing.join(", ")));
    }
    Ok(())
}

/// Drawings that are wrong at some points here and in OCCT, which gets 27 more of these wrong.
const STILL_WRONG: [u32; 3] = [128, 222, 291];

/// Here the body is broken: the union of a cylinder and a box that touch in one line is a box turned inside out.
const NO_BODY: u32 = 86;

fn drawings(golden: &str, which: impl Fn(u32) -> bool) {
    let p = std::env::var("HLR_TRUTH").map(Into::into).unwrap_or_else(|_| occt_testkit::golden_path(golden));
    let text = std::fs::read_to_string(&p).unwrap_or_else(|e| panic!("{}: {e}", p.display()));
    let cases: Vec<Value> = text.lines().map(|l| l.trim_end_matches(',')).filter(|l| l.starts_with("{\"id\"")).map(|l| serde_json::from_str(l).unwrap()).collect();
    let number = |c: &Value| c["id"].as_str().and_then(|i| i.rsplit('-').next()).and_then(|n| n.parse().ok()).unwrap();
    let plain = |c: &&Value| !c["persp"].as_bool().unwrap() && f(&c["iso"]) == 0.0 && c.get("throws").is_none();
    let cases: Vec<&Value> = cases.iter().filter(plain).filter(|c| which(number(c))).collect();
    let next = std::sync::atomic::AtomicUsize::new(0);
    let all = std::sync::Mutex::new(Count::default());
    std::thread::scope(|s| {
        for _ in 0..8 {
            s.spawn(|| {
                while let Some(c) = cases.get(next.fetch_add(1, std::sync::atomic::Ordering::Relaxed)) {
                    let mut n = Count::default();
                    if let Err(e) = check(c, &mut n) {
                        n.notes.push(format!("{}: {e}", c["id"]));
                    }
                    let mut all = all.lock().unwrap();
                    all.points += n.points;
                    all.wrong_seen += n.wrong_seen;
                    all.wrong_hidden += n.wrong_hidden;
                    all.borders += n.borders;
                    all.missing += n.missing;
                    all.notes.append(&mut n.notes);
                }
            });
        }
    });
    let n = all.into_inner().unwrap();
    println!(
        "{} drawings, {} points on lines: {} seen are hidden, {} hidden are seen; {} borders, {} without a line",
        cases.len(), n.points, n.wrong_seen, n.wrong_hidden, n.borders, n.missing
    );
    n.notes.iter().for_each(|w| println!("WRONG {}", w.chars().take(400).collect::<String>()));
    assert!(n.notes.is_empty(), "{} of {} drawings are wrong", n.notes.len(), cases.len());
}

/// Seven that OCCT gets wrong: a seam that is an outline (156, 190, 193), a ball that hides nothing (39), and closed
/// curves behind a face that are drawn as seen (91, 134, 277).
#[test]
fn drawings_that_occt_gets_wrong_and_the_port_does_not() {
    drawings("hlr_known_few", |_| true);
}

/// The seam of a ball is seen in one half from above and from below, and hidden in the other.
#[test]
fn the_seam_of_a_ball_from_above_and_below() {
    let ball = MakeOneAxis::sphere(5.0).solid().unwrap().into_shape();
    for view in [Dir::DZ, Dir::DZ.reversed()] {
        let mut a = Algo::new();
        a.add(&ball, 0);
        a.set_projector(Projector::from_ax2(&Ax2::from_pnt_dir(Pnt::new(0.0, 0.0, 0.0), view)));
        a.update().unwrap();
        a.hide().unwrap();
        for visible in [true, false] {
            let s = compound_of_edges(&mut a, None, Kind::RgNLine, visible, true).unwrap().unwrap();
            let l: Vec<_> = edges(&s).iter().map(|c| (c.d0(0.5 * (c.first_parameter() + c.last_parameter())).unwrap(), c.last_parameter() - c.first_parameter())).collect();
            assert!(l.iter().all(|(p, _)| (p.z() * view.z() > 0.0) == visible), "{view:?} {visible}: {l:?}");
            assert!((l.iter().map(|(_, angle)| angle).sum::<f64>() - PI / 2.0).abs() < 1e-6, "{view:?} {visible}: {l:?}");
        }
    }
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn seen_and_hidden_by_the_equations_of_the_bodies() {
    drawings("hlr_known", |n| !STILL_WRONG.contains(&n) && n != NO_BODY);
}

#[test]
#[ignore = "fault of OCCT too: some lines on narrow, sharply bent faces have the wrong state; needs OCCT_GOLDENS"]
fn drawings_that_occt_gets_wrong_too() {
    drawings("hlr_known", |n| STILL_WRONG.contains(&n));
}

/// The lengths of the seen and of the hidden sharp lines of one body among others.
fn lengths(a: &mut Algo, of: &Shape) -> [f64; 2] {
    [true, false].map(|visible| {
        let s = compound_of_edges(a, Some(of), Kind::Sharp, visible, false).unwrap();
        let length = |c: BRepAdaptorCurve| c.d0(c.first_parameter()).unwrap().distance(&c.d0(c.last_parameter()).unwrap());
        s.map_or(0.0, |s| edges(&s).into_iter().map(length).sum())
    })
}

fn block(x: f64, y: f64, z: f64, d: V3) -> Shape {
    MakeBox::from_pnt(&Pnt::new(x, y, z), d[0], d[1], d[2]).solid().unwrap().into_shape()
}

/// A small box over one side of a plate, seen from above, at all distances from the plate: 4 of the 10 of that side are
/// hidden, on the upper and on the lower face.
#[test]
fn a_box_over_a_plate_hides_a_part_of_its_side() {
    for z in [2.0, 2.5, 5.0, 100.0] {
        let (plate, small) = (block(0.0, 0.0, 0.0, [10.0, 10.0, 2.0]), block(3.0, -1.0, z, [4.0, 4.0, 2.0]));
        for bodies in [[&plate, &small], [&small, &plate]] {
            let mut a = Algo::new();
            bodies.iter().for_each(|b| a.add(b, 0));
            a.set_projector(Projector::from_ax2(&Ax2::from_pnt_dir(Pnt::new(0.0, 0.0, 0.0), Dir::DZ)));
            a.update().unwrap();
            a.hide().unwrap();
            let [seen, _] = lengths(&mut a, &plate);
            assert!((seen - 36.0).abs() < 1e-6, "the plate shows {seen} of its border with a box {z} over it, not 36");
            let [seen, _] = lengths(&mut a, &small);
            assert!((seen - 16.0).abs() < 1e-6, "the box shows {seen} of its border, not 16");
        }
    }
}

/// A ring about the axis Z, its view, and its lines.
struct RingView {
    big: f64,
    small: f64,
    to_eye: V3,
    axes: [V3; 2],
    algo: Algo,
}
impl RingView {
    /// Seen from the front, turned about its axis and from above by the two angles.
    fn new(big: f64, small: f64, turn: f64, lean: f64) -> RingView {
        let to_eye = [turn.sin() * lean.cos(), -turn.cos() * lean.cos(), lean.sin()];
        let right = [turn.cos(), turn.sin(), 0.0];
        let mut algo = Algo::new();
        algo.add(&MakeOneAxis::torus(big, small).solid().unwrap().into_shape(), 0);
        let dir = |v: V3| Dir::new(v[0], v[1], v[2]).unwrap();
        algo.set_projector(Projector::from_ax2(&Ax2::new(Pnt::new(0.0, 0.0, 0.0), dir(to_eye), dir(right)).unwrap()));
        algo.update().unwrap();
        algo.hide().unwrap();
        RingView { big, small, to_eye, axes: [right, cross(to_eye, right)], algo }
    }
    /// The seen lines of these kinds, in 100 pieces each.
    fn seen(&mut self, kinds: &[Kind]) -> Vec<Vec<V3>> {
        let lines: Vec<Shape> = kinds.iter().filter_map(|k| compound_of_edges(&mut self.algo, None, *k, true, true).unwrap()).collect();
        let points = |c: BRepAdaptorCurve| {
            let (first, last) = (c.first_parameter(), c.last_parameter());
            (0..=100).map(|i| c.d0(first + (last - first) * i as f64 / 100.0).unwrap()).map(|p| [p.x(), p.y(), p.z()]).collect()
        };
        lines.iter().flat_map(edges).map(points).collect()
    }
    fn page(&self, p: V3) -> [f64; 2] {
        self.axes.map(|a| dot(a, p))
    }
    /// Does the sight from `p` go deeper into the ring than `skin`?
    fn covered(&self, p: V3, skin: f64) -> bool {
        let mut t = 0.02 * self.small;
        while t < 2.2 * (self.big + self.small) {
            let q = at(p, self.to_eye, t);
            let d = (q[0].hypot(q[1]) - self.big).hypot(q[2]) - self.small + skin;
            if d < 0.0 {
                return true;
            }
            t += d.max(2e-3 * self.small);
        }
        false
    }
    /// How long the lines are that are covered on all sides.
    fn covered_length(&self, lines: &[Vec<V3>]) -> f64 {
        let covered = |p: V3| {
            let beside = |i: i32| {
                let (s, c) = (i as f64 * std::f64::consts::FRAC_PI_4).sin_cos();
                at(at(p, self.axes[0], 0.02 * self.small * c), self.axes[1], 0.02 * self.small * s)
            };
            self.covered(p, 0.03 * self.small) && (0..8).all(|i| self.covered(beside(i), 0.03 * self.small))
        };
        let pieces = lines.iter().flat_map(|l| l.windows(3).step_by(2)).filter(|w| covered(w[1]));
        pieces.map(|w| at(w[2], w[0], -1.0)).map(|d| dot(d, d).sqrt()).sum()
    }
    /// How far a place on the page is from the next of the lines.
    fn beside(&self, q: [f64; 2], lines: &[Vec<V3>]) -> f64 {
        let ends = lines.iter().flat_map(|l| l.windows(2)).map(|w| [self.page(w[0]), self.page(w[1])]);
        ends.map(|[a, b]| {
            let (v, r) = ([b[0] - a[0], b[1] - a[1]], [q[0] - a[0], q[1] - a[1]]);
            let t = ((v[0] * r[0] + v[1] * r[1]) / (v[0] * v[0] + v[1] * v[1]).max(1e-300)).clamp(0.0, 1.0);
            (r[0] - t * v[0]).hypot(r[1] - t * v[1])
        })
        .fold(f64::INFINITY, f64::min)
    }
}

/// A whole ring seen exactly from the side shows two half circles and a line above and below, from the front too, where
/// the outline runs along its seam.
#[test]
fn a_ring_from_the_side() {
    for (big, small) in [(5.0, 2.0), (3.5, 2.483), (3.0, 1.0), (10.0, 1.0), (2.0, 1.5), (4.5, 1.0)] {
        for side in 0..4 {
            let mut v = RingView::new(big, small, side as f64 * PI / 2.0, 0.0);
            let at = format!("ring {big} {small} from side {side}");
            // The outline along the seam is an edge of the body, so it is among the sharp lines.
            let lines = v.seen(&[Kind::OutLine, Kind::Sharp]);
            for q in lines.iter().flatten().map(|p| v.page(*p)) {
                let far = (q[0].abs() - big).max(0.0).hypot(q[1]) - small;
                assert!(far.abs() < 2e-3 * big, "{at}: a line at {q:?}, {far} off the border");
            }
            for i in 0..200 {
                let (s, c) = (i as f64 * PI / 100.0).sin_cos();
                for q in [[c.signum() * big + small * c, small * s], [big * c, small * s.signum()]] {
                    let far = v.beside(q, &lines);
                    assert!(far < 2e-3 * big, "{at}: no line at {q:?}, the next is {far} away");
                }
            }
        }
    }
}

/// Of a whole ring seen from the front, a hair turned about its axis and a hair from above, no line is drawn as seen that
/// has the ring before it, no outline is missing, and of the greatest circle, the seam, only the front half is seen. OCCT
/// draws half of such rings wrong.
#[test]
fn a_ring_seen_a_little_askew() {
    let mut wrong = Vec::new();
    let mut check = |big: f64, small: f64, turn: f64, lean: f64| {
        let mut v = RingView::new(big, small, turn, lean);
        let at = format!("ring {big} {small} turned by {turn:e}, from {lean:e} above");
        let lines = v.seen(&[Kind::OutLine, Kind::Sharp]);
        let covered = v.covered_length(&lines);
        if covered > 0.05 * small {
            wrong.push(format!("{at}: {covered:.2} of the lines drawn as seen are hidden"));
        }
        let seams = v.seen(&[Kind::RgNLine]);
        let back = v.covered_length(&seams);
        if back > 0.05 * small {
            wrong.push(format!("{at}: {back:.2} of the seams drawn as seen are hidden"));
        }
        // The normal is square to the sight on the outline, which is a border of the drawing where nothing is before a
        // place just outside.
        let missing = (0..200).filter(|i| {
            let (s, c) = ((*i as f64 + 0.5) * PI / 50.0).sin_cos();
            let across = c * v.to_eye[0] + s * v.to_eye[1];
            let t = (-across).atan2(v.to_eye[2]) + if *i < 100 { 0.0 } else { PI };
            let n = [t.cos() * c, t.cos() * s, t.sin()];
            let p = crate::at([big * c, big * s, 0.0], n, small);
            !v.covered(crate::at(p, n, 0.01 * small), 0.0) && v.beside(v.page(p), &lines) > 0.04 * small
        });
        let missing = missing.count();
        if missing > 0 {
            wrong.push(format!("{at}: no line at {missing} places of the outline"));
        }
    };
    // OCCT draws these four right.
    for (big, small, turn, lean) in [(3.5, 1.25, 0.0, 1e-6), (3.5, 1.25, -1e-7, 1e-3), (3.5, 1.25, -1e-3, 4e-3), (10.0, 1.0, -1e-3, 2e-3)] {
        check(big, small, turn, lean);
    }
    // And of a ring that just closes in the middle all seams but one half.
    check(2.0, 2.0, 0.0, 0.0);
    let angles = [0.0, 1e-9, -1e-7, 1e-5, -3e-4, 2e-3, -3e-2];
    for (i, turn) in angles.iter().enumerate() {
        for (k, lean) in angles.iter().enumerate() {
            let (big, small) = [(3.5, 1.25), (5.0, 2.0), (4.4, 3.9), (10.0, 1.0)][(i + k) % 4];
            check(big, small, turn + (i * k % 4) as f64 * PI / 2.0, *lean);
        }
    }
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}

/// The outline of a ball is a circle, also when the eye is so near that it crosses no edge of the ball.
#[test]
fn a_ball_with_the_eye_near() {
    let r = 5.0;
    let ball = MakeOneAxis::sphere(r).solid().unwrap().into_shape();
    for (view, d) in [((-1.0, 0.0, 0.0), 40.0), ((-1.0, 0.0, 0.01), 40.0), ((-1.0, 1e-4, 1e-4), 200.0), ((0.0, 1.0, 0.0), 20.0), ((1.0, 2.0, 3.0), 50.0)] {
        let mut a = Algo::new();
        a.add(&ball, 0);
        let view = Dir::new(view.0, view.1, view.2).unwrap();
        a.set_projector(Projector::from_ax2_perspective(&Ax2::from_pnt_dir(Pnt::new(0.0, 0.0, 0.0), view), d));
        a.update().unwrap();
        a.hide().unwrap();
        let lines = [Kind::OutLine, Kind::Sharp].map(|k| compound_of_edges(&mut a, None, k, true, true).unwrap());
        // From an eye at the distance d a ball shows the circle whose plane is r * r / d before its middle.
        let height = r * r / d;
        let mut length = 0.0;
        for c in lines.iter().flatten().flat_map(edges) {
            let p = |i: i32| c.d0(c.first_parameter() + (c.last_parameter() - c.first_parameter()) * i as f64 / 1000.0).unwrap();
            for i in 0..1000 {
                let q = p(i);
                let h = q.x() * view.x() + q.y() * view.y() + q.z() * view.z();
                let far = (q.distance(&Pnt::new(0.0, 0.0, 0.0)) - r).hypot(h - height);
                assert!(far < 1e-6, "eye {d} away at {view:?}: {q:?} is {far} from the outline");
                length += q.distance(&p(i + 1));
            }
        }
        let want = 2.0 * PI * (r * r - height * height).sqrt();
        assert!((length - want).abs() < 1e-3, "eye {d} away at {view:?}: {length}, not {want}");
    }
}

/// Two bodies that are the same and in the same place show what one of them shows. In OCCT each hides the other.
#[test]
fn a_body_twice() {
    let ring = MakeOneAxis::torus(5.0, 2.0).solid().unwrap().into_shape();
    let view = Projector::from_ax2(&Ax2::from_pnt_dir(Pnt::new(0.0, 0.0, 0.0), Dir::new(0.3, -0.8, 0.4).unwrap()));
    let outline = |n: usize| -> Vec<Pnt> {
        let mut a = Algo::new();
        (0..n).for_each(|_| a.add(&occt_topo::brep_tools::read(&occt_topo::brep_tools::write(&ring)).unwrap().shape, 0));
        a.set_projector(view.clone());
        a.update().unwrap();
        a.hide().unwrap();
        let s = compound_of_edges(&mut a, None, Kind::OutLine, true, true).unwrap().unwrap();
        let at = |c: &BRepAdaptorCurve, i: i32| c.d0(c.first_parameter() + (c.last_parameter() - c.first_parameter()) * i as f64 / 500.0).unwrap();
        edges(&s).iter().flat_map(|c| (0..=500).map(|i| at(c, i)).collect::<Vec<_>>()).collect()
    };
    let (once, twice) = (outline(1), outline(2));
    assert!(once.len() > 1000);
    for (from, to, what) in [(&once, &twice, "is lost"), (&twice, &once, "is new")] {
        for p in from {
            let far = to.iter().map(|q| p.distance(q)).fold(f64::INFINITY, f64::min);
            assert!(far < 0.1, "the outline at {p:?} {what} with two bodies, the next is {far} away");
        }
    }
}

/// A circle of radius 1 without vertices, beside, below and half below a box, seen from above.
#[test]
fn a_circle_without_vertices() {
    let small = block(0.0, 0.0, 0.0, [3.0, 3.0, 3.0]);
    let all = 2.0 * PI;
    for (x, z, part, hidden) in [
        (8.0, -1.0, all, 0.0),
        (1.5, 5.0, all, 0.0),
        (1.5, -1.0, all, all),
        (3.0, -1.0, all, PI),
        (0.0, -1.0, all, PI),
        // Arcs.
        (3.0, -1.0, 2.0, 2.0 - PI / 2.0),
        (0.0, -1.0, 4.0, PI / 2.0),
    ] {
        let circle = Circ::new(Ax2::from_pnt_dir(Pnt::new(x, 1.5, z), Dir::DZ), 1.0).unwrap();
        let bare = Builder.make_edge(Some(Arc::new(Circle::from_circ(&circle).into())), 1e-7);
        Builder.range(&bare, 0.0, part, false).unwrap();
        let bare = bare.into_shape();
        for first in [true, false] {
            let mut a = Algo::new();
            a.add(if first { &bare } else { &small }, 0);
            a.add(if first { &small } else { &bare }, 0);
            a.set_projector(Projector::from_ax2(&Ax2::from_pnt_dir(Pnt::new(0.0, 0.0, 0.0), Dir::DZ)));
            a.update().unwrap();
            a.hide().unwrap();
            let round = |visible| -> f64 {
                let s = compound_of_edges(&mut a, Some(&bare), Kind::Sharp, visible, false).unwrap();
                s.map_or(0.0, |s| edges(&s).iter().map(|c| c.last_parameter() - c.first_parameter()).sum())
            };
            let got = [true, false].map(round);
            assert!((got[0] - (part - hidden)).abs() < 1e-6 && (got[1] - hidden).abs() < 1e-6, "at {x} {z}: {got:?}");
        }
    }
}

/// The eye is 100 over the corner of a box 10 high, so one edge of the box is a point: the upper face is seen, larger
/// by 100 / 90.
#[test]
fn a_box_with_the_eye_over_its_corner() {
    let s = block(0.0, 0.0, 0.0, [10.0, 10.0, 10.0]);
    let mut a = Algo::new();
    a.add(&s, 0);
    a.set_projector(Projector::from_ax2_perspective(&Ax2::from_pnt_dir(Pnt::new(0.0, 0.0, 0.0), Dir::DZ), 100.0));
    a.update().unwrap();
    a.hide().unwrap();
    let [seen, _] = lengths(&mut a, &s);
    assert!((seen - 400.0 / 9.0).abs() < 1e-6, "{seen}");
}
