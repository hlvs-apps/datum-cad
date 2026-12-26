// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! What the checks and the boxes have to say, by formula and without a kernel: which balls, boxes and cylinders meet,
//! which flat faces are sound, how far turned bodies reach.
use occt_bnd::{BndBox, BndObb};
use occt_bop::{ArgumentAnalyzer, CheckStatus, Common};
use occt_brepbnd::{add, add_obb, add_optimal};
use occt_brepbuilder::{MakeEdge, MakeFace, MakeWire};
use occt_check::Analyzer;
use occt_geom::{BSplineSurface, BezierCurve, Curve, HCurve, HSurface, Line, Plane};
use occt_gp::{Ax2, Ax3, Dir, Pnt, Trsf, Vec3};
use occt_gprop::volume_properties_eps;
use occt_prim::api::{MakeBox, MakeOneAxis};
use occt_prim::prism::MakePrism;
use occt_topo::brep::tool;
use occt_topo::{topods, Builder, Edge, Explorer, Location, Orientation, Shape, ShapeEnum, Vertex};
use std::sync::Arc;

struct Rng(u64);
impl Rng {
    fn unit(&mut self) -> f64 {
        self.0 = self.0.wrapping_add(0x9E3779B97F4A7C15);
        let z = (self.0 ^ (self.0 >> 30)).wrapping_mul(0xBF58476D1CE4E5B9);
        let z = (z ^ (z >> 27)).wrapping_mul(0x94D049BB133111EB);
        ((z ^ (z >> 31)) >> 11) as f64 / 9007199254740992.0
    }
    fn within(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * self.unit()
    }
    fn upto(&mut self, n: usize) -> usize {
        (self.unit() * n as f64) as usize
    }
    fn dir(&mut self) -> Dir {
        loop {
            let v = [self.within(-1., 1.), self.within(-1., 1.), self.within(-1., 1.)];
            let l = v.iter().map(|x| x * x).sum::<f64>();
            if (0.05..1.0).contains(&l) {
                return Dir::new(v[0], v[1], v[2]).unwrap();
            }
        }
    }
    fn axes(&mut self, at: V) -> Ax2 {
        let (z, x) = (self.dir(), self.dir());
        Ax2::new(Pnt::new(at[0], at[1], at[2]), z, x).unwrap()
    }
}

type V = [f64; 3];
fn dot(a: V, b: V) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: V, b: V) -> V {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
fn minus(a: V, b: V) -> V {
    std::array::from_fn(|k| a[k] - b[k])
}
fn length(a: V) -> f64 {
    dot(a, a).sqrt()
}
fn of(d: &Dir) -> V {
    [d.x(), d.y(), d.z()]
}

/// A body whose distance from others is known.
enum Body {
    Ball { at: V, r: f64 },
    /// The corner of `axes`, the directions of the sides and their lengths.
    Block { corner: V, sides: [V; 3], size: V },
    /// The middle of the lower end.
    Rod { foot: V, dir: V, r: f64, h: f64 },
}

impl Body {
    fn random(rng: &mut Rng, near: f64) -> (Body, Shape) {
        let at: V = std::array::from_fn(|_| rng.within(-near, near));
        let axes = rng.axes(at);
        match rng.upto(3) {
            0 => {
                let r = rng.within(0.5, 3.);
                (Body::Ball { at, r }, MakeOneAxis::sphere_axes(axes, r).solid().unwrap().as_shape().clone())
            }
            1 => {
                let size: V = std::array::from_fn(|_| rng.within(0.5, 5.));
                let sides = [of(&axes.x_direction()), of(&axes.y_direction()), of(&axes.direction())];
                (Body::Block { corner: at, sides, size }, MakeBox::from_axes(axes, size[0], size[1], size[2]).solid().unwrap().as_shape().clone())
            }
            _ => {
                let (r, h) = (rng.within(0.5, 2.5), rng.within(0.5, 5.));
                (Body::Rod { foot: at, dir: of(&axes.direction()), r, h }, MakeOneAxis::cylinder_axes(axes, r, h).solid().unwrap().as_shape().clone())
            }
        }
    }
    /// The distance of a point; 0 inside.
    fn distance(&self, p: V) -> f64 {
        match self {
            Body::Ball { at, r } => (length(minus(p, *at)) - r).max(0.),
            Body::Block { corner, sides, size } => {
                let d = minus(p, *corner);
                length(std::array::from_fn(|k| {
                    let x = dot(d, sides[k]);
                    (-x).max(x - size[k]).max(0.)
                }))
            }
            Body::Rod { foot, dir, r, h } => {
                let d = minus(p, *foot);
                let z = dot(d, *dir);
                let rho = (dot(d, d) - z * z).max(0.).sqrt();
                (rho - r).max(0.).hypot((-z).max(z - h).max(0.))
            }
        }
    }
    /// How far two bodies are apart, or a negative number, how deep they lie in each other; none where no formula says.
    fn gap(&self, other: &Body) -> Option<f64> {
        match (self, other) {
            (Body::Ball { at, r }, b) | (b, Body::Ball { at, r }) => Some(match b {
                Body::Ball { at: at2, r: r2 } => length(minus(*at, *at2)) - r - r2,
                _ => b.distance(*at) - r,
            }),
            (Body::Block { corner: c1, sides: s1, size: z1 }, Body::Block { corner: c2, sides: s2, size: z2 }) => {
                let spans = |c: &V, s: &[V; 3], z: &V, a: V| {
                    let (mut lo, mut hi) = (dot(*c, a), dot(*c, a));
                    for k in 0..3 {
                        let x = dot(s[k], a) * z[k];
                        lo += x.min(0.);
                        hi += x.max(0.);
                    }
                    (lo, hi)
                };
                let mut axes: Vec<V> = s1.iter().chain(s2).copied().collect();
                axes.extend(s1.iter().flat_map(|a| s2.iter().map(|b| cross(*a, *b))));
                axes.iter()
                    .filter(|a| length(**a) > 1e-6)
                    .map(|a| {
                        let a: V = std::array::from_fn(|k| a[k] / length(*a));
                        let ((l1, h1), (l2, h2)) = (spans(c1, s1, z1, a), spans(c2, s2, z2, a));
                        (l1 - h2).max(l2 - h1)
                    })
                    .reduce(f64::max)
            }
            _ => None,
        }
    }
}

fn placement(rng: &mut Rng) -> Location {
    let mut t = Trsf::default();
    t.set_rotation(&occt_gp::Ax1::new(Pnt::new(1., 2., 3.), rng.dir()), rng.within(0., 6.));
    let mut m = Trsf::default();
    m.set_translation(&Vec3::new(rng.within(-90., 90.), rng.within(-90., 90.), rng.within(-90., 90.)));
    Location::new(&m.multiplied(&t))
}

/// The self check finds two solids of one compound that lie in each other, and no two that are apart.
#[test]
fn bodies_in_each_other_are_found() {
    let mut rng = Rng(11);
    let (mut apart, mut together, mut wrong) = (0, 0, Vec::new());
    for case in 0..700 {
        let ((a, sa), (b, sb)) = (Body::random(&mut rng, 0.1), Body::random(&mut rng, 4.));
        let Some(gap) = a.gap(&b).filter(|g| g.abs() > 1e-3) else { continue };
        let c = Builder.make_compound();
        Builder.add(c.as_shape(), &sa).unwrap();
        Builder.add(c.as_shape(), &sb).unwrap();
        let s = if case % 3 == 0 { c.as_shape().moved(&placement(&mut rng)) } else { c.as_shape().clone() };
        let mut check = ArgumentAnalyzer::new();
        check.set_shape1(s);
        check.self_inter_mode = true;
        check.perform();
        let found = check.has_faulty();
        let aborted = check.check_result().iter().any(|r| r.status != CheckStatus::SelfIntersect);
        if found != (gap < 0.) || aborted {
            wrong.push((case, gap, found, aborted));
        }
        if gap < 0. {
            together += 1;
        } else {
            apart += 1;
        }
    }
    eprintln!("{apart} pairs apart, {together} in each other, wrong (case, gap, found, aborted): {wrong:?}");
    assert!(apart > 100 && together > 100);
    assert!(wrong.is_empty());
}

/// How far a disc reaches along each axis of the world.
fn disc(at: V, normal: V, r: f64) -> [V; 2] {
    let reach: V = std::array::from_fn(|k| r * (1. - normal[k] * normal[k]).max(0.).sqrt());
    [minus(at, reach), std::array::from_fn(|k| at[k] + reach[k])]
}
fn both(a: [V; 2], b: [V; 2]) -> [V; 2] {
    [std::array::from_fn(|k| a[0][k].min(b[0][k])), std::array::from_fn(|k| a[1][k].max(b[1][k]))]
}

/// Tight boxes of turned bodies reach as far as the formula says; the others hold them.
#[test]
fn boxes_reach_as_far_as_the_bodies() {
    let mut rng = Rng(12);
    let mut wrong = Vec::new();
    for case in 0..500 {
        let size = 10f64.powi(rng.upto(7) as i32 - 3);
        let at: V = std::array::from_fn(|_| rng.within(-50., 50.) * size);
        let axes = rng.axes(at);
        let d = of(&axes.direction());
        let far = |h: f64| -> V { std::array::from_fn(|k| at[k] + h * d[k]) };
        let mut n = |a: f64, b: f64| rng.within(a, b) * size;
        let (shape, want) = match case % 5 {
            0 => {
                let (r, h) = (n(0.5, 5.), n(0.1, 9.));
                (MakeOneAxis::cylinder_axes(axes, r, h), both(disc(at, d, r), disc(far(h), d, r)))
            }
            1 => {
                let (r1, r2, h) = (n(0.5, 5.), n(0., 5.), n(0.1, 9.));
                (MakeOneAxis::cone_axes(axes, r1, r2, h).unwrap(), both(disc(at, d, r1), disc(far(h), d, r2)))
            }
            2 => {
                let r = n(0.5, 5.);
                (MakeOneAxis::sphere_axes(axes, r), [minus(at, [r; 3]), minus(at, [-r; 3])])
            }
            3 => {
                let r2 = n(0.5, 2.);
                let r1 = r2 + n(0.1, 5.);
                let [lo, hi] = disc(at, d, r1);
                (MakeOneAxis::torus_axes(axes, r1, r2), [minus(lo, [r2; 3]), minus(hi, [-r2; 3])])
            }
            _ => {
                let (r, h, w) = (n(0.5, 5.), n(0.1, 9.), std::f64::consts::PI);
                // Half a rod: the half discs reach as far as the whole ones where they look to that side.
                let y = of(&axes.y_direction());
                let half = |c: V| -> [V; 2] {
                    let x = of(&axes.x_direction());
                    let reach = |k: usize, sign: f64| {
                        let u = (sign * y[k]).atan2(sign * x[k]);
                        if (0.0..=w).contains(&u) { r * x[k].hypot(y[k]) } else { r * x[k].abs() }
                    };
                    [std::array::from_fn(|k| c[k] - reach(k, -1.)), std::array::from_fn(|k| c[k] + reach(k, 1.))]
                };
                (MakeOneAxis::cylinder_axes_angle(axes, r, h, w).unwrap(), both(half(at), half(far(h))))
            }
        };
        let mut shape = shape;
        let s = shape.solid().unwrap().as_shape().clone();
        // The larger of the kernel's own precision and the last digits of the numbers.
        let slack = 1.5e-7 + 1e-7 * size;
        let (mut tight, mut held) = (BndBox::new(), BndBox::new());
        add_optimal(&s, &mut tight, false, false).unwrap();
        add(&s, &mut held, false).unwrap();
        for (what, b, least, most) in [("tight", tight, -1e-9 * size.max(1.), slack + 1e-4 * size), ("add", held, -1e-9 * size.max(1.), f64::MAX)] {
            let (x0, y0, z0, x1, y1, z1) = b.get().unwrap();
            for (k, (lo, hi)) in [(x0, x1), (y0, y1), (z0, z1)].into_iter().enumerate() {
                for beyond in [want[0][k] - lo, hi - want[1][k]] {
                    if !(least..most).contains(&beyond) {
                        wrong.push(format!("case {case} ({}), size {size}, {what}, axis {k}: {beyond:e}", case % 5));
                    }
                }
            }
        }
        for optimal in [false, true] {
            let mut o = BndObb::new();
            add_obb(&s, &mut o, false, optimal, true).unwrap();
            let (c, dirs, half) = (o.center(), o.directions(), o.half_sizes());
            for (p, r) in [(at, 0.), (far(0.), 0.)] {
                let q = [p[0] - c.x, p[1] - c.y, p[2] - c.z];
                for (k, w) in dirs.iter().enumerate() {
                    if case % 5 != 4 && dot(q, [w.x, w.y, w.z]).abs() + r > half[k] + slack {
                        wrong.push(format!("case {case}: the turned box ({optimal}) leaves out the middle"));
                    }
                }
            }
        }
    }
    eprintln!("{} wrong", wrong.len());
    wrong.iter().take(40).for_each(|w| eprintln!("  {w}"));
    assert!(wrong.is_empty());
}

type P2 = [f64; 2];
fn turn(a: P2, b: P2, c: P2) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}
fn apart(p: P2, a: P2, b: P2) -> f64 {
    let (d, q) = ([b[0] - a[0], b[1] - a[1]], [p[0] - a[0], p[1] - a[1]]);
    let t = ((d[0] * q[0] + d[1] * q[1]) / (d[0] * d[0] + d[1] * d[1])).clamp(0., 1.);
    (q[0] - t * d[0]).hypot(q[1] - t * d[1])
}
fn sides(l: &[P2]) -> impl Iterator<Item = (P2, P2)> + '_ {
    (0..l.len()).map(|i| (l[i], l[(i + 1) % l.len()]))
}
/// Whether two segments cross, and how near they come.
fn meet((a, b): (P2, P2), (c, d): (P2, P2)) -> (bool, f64) {
    let crossed = (turn(a, b, c) > 0.) != (turn(a, b, d) > 0.) && (turn(c, d, a) > 0.) != (turn(c, d, b) > 0.);
    (crossed, apart(a, c, d).min(apart(b, c, d)).min(apart(c, a, b)).min(apart(d, a, b)))
}
fn area(l: &[P2]) -> f64 {
    sides(l).map(|(a, b)| a[0] * b[1] - a[1] * b[0]).sum::<f64>() / 2.
}
fn holds(l: &[P2], p: P2) -> bool {
    sides(l).filter(|(a, b)| (a[1] > p[1]) != (b[1] > p[1]) && p[0] < (b[0] - a[0]) * (p[1] - a[1]) / (b[1] - a[1]) + a[0]).count() % 2 == 1
}

fn flat_face(loops: &[Vec<P2>], at: &Location) -> Shape {
    let b = Builder;
    let plane: HSurface = Arc::new(Plane::new(Ax3::default()).into());
    let f = b.make_face(Some(plane), 1e-7);
    for l in loops {
        let p = |q: P2| Pnt::new(q[0], q[1], 0.);
        let v: Vec<Vertex> = l.iter().map(|q| b.make_vertex(&p(*q), 1e-7)).collect();
        let w = b.make_wire();
        for (i, (p1, p2)) in sides(l).enumerate() {
            let d = [p2[0] - p1[0], p2[1] - p1[1]];
            let c: HCurve = Arc::new(Line::from_pnt_dir(p(p1), Dir::new(d[0], d[1], 0.).unwrap()).into());
            let e = b.make_edge(Some(c), 1e-7);
            b.add(e.as_shape(), &v[i].as_shape().oriented(Orientation::Forward)).unwrap();
            b.add(e.as_shape(), &v[(i + 1) % l.len()].as_shape().oriented(Orientation::Reversed)).unwrap();
            b.range(&e, 0., d[0].hypot(d[1]), false).unwrap();
            b.add(w.as_shape(), e.as_shape()).unwrap();
        }
        w.as_shape().set_closed(true);
        b.add(f.as_shape(), w.as_shape()).unwrap();
    }
    f.as_shape().moved(at)
}

/// A flat face is valid when its outline does not cross itself and goes round it to the left, and every hole goes the
/// other way, inside the outline and outside the other holes.
#[test]
fn flat_faces_are_valid_when_they_are_sound() {
    let mut rng = Rng(13);
    let (mut sound, mut broken, mut wrong) = (0, 0, Vec::new());
    for case in 0..3000 {
        let wild = rng.within(0., 0.8);
        let mut around = |c: P2, r: f64, n: usize| -> Vec<P2> {
            (0..n)
                .map(|i| {
                    let w = std::f64::consts::TAU * (i as f64 + wild * rng.within(-1., 1.)) / n as f64;
                    let q = r * (1. + 0.7 * wild * rng.within(-1., 1.));
                    [c[0] + q * w.cos(), c[1] + q * w.sin()]
                })
                .collect()
        };
        let mut loops = vec![around([0., 0.], 10., 3 + case % 6)];
        for k in 0..case % 4 {
            let mut hole = around([4.5 * (k as f64) - 4., 3. * (k as f64) - 3.], 1. + (case % 5) as f64 * 0.6, 3 + (case + k) % 5);
            hole.reverse();
            loops.push(hole);
        }
        if case % 11 == 0 {
            let k = case % loops.len();
            loops[k].reverse();
        }
        let mut near = f64::MAX;
        let mut crossed = false;
        for (i, a) in loops.iter().enumerate() {
            for (j, b) in loops.iter().enumerate().skip(i) {
                for (m, s) in sides(a).enumerate() {
                    for (n, t) in sides(b).enumerate() {
                        let steps = if i == j { (m + a.len() - n) % a.len() } else { 9 };
                        if steps == 0 || (i == j && (steps == 1 || steps == a.len() - 1)) {
                            continue;
                        }
                        let (c, d) = meet(s, t);
                        crossed |= c;
                        near = near.min(d);
                    }
                }
            }
        }
        let inside = |l: &[P2], h: &[P2]| h.iter().all(|p| holds(l, *p));
        let holes = &loops[1..];
        let is_sound = !crossed
            && area(&loops[0]) > 0.
            && holes.iter().all(|h| area(h) < 0. && inside(&loops[0], h))
            && holes.iter().enumerate().all(|(i, h)| holes.iter().enumerate().all(|(j, o)| i == j || !inside(o, h)));
        let too_thin = loops.iter().flat_map(|l| (0..l.len()).map(move |i| turn(l[i], l[(i + 1) % l.len()], l[(i + 2) % l.len()]).abs())).fold(f64::MAX, f64::min);
        if near < 1e-3 || too_thin < 1e-2 {
            continue; // too near to tell
        }
        let at = if case % 3 == 0 { placement(&mut rng) } else { Location::default() };
        let f = flat_face(&loops, &at);
        let valid = Analyzer::new(&f, true).and_then(|a| a.is_valid_shape());
        if valid != Ok(is_sound) {
            wrong.push(format!("case {case}: sound {is_sound}, crossed {crossed}, near {near:.3}, port {valid:?}"));
        }
        if is_sound {
            sound += 1;
        } else {
            broken += 1;
        }
    }
    eprintln!("{sound} sound, {broken} broken, {} wrong", wrong.len());
    wrong.iter().take(20).for_each(|w| eprintln!("  {w}"));
    assert!(sound > 300 && broken > 300 && wrong.is_empty());
}

/// The tight box of a dome, a ball cut off at a latitude, that leans a little: it reaches the whole radius wherever a
/// side of the box looks at the dome, and the edge of the dome elsewhere.
#[test]
fn boxes_of_domes_that_lean() {
    let mut rng = Rng(14);
    let (mut worst, mut wrong) = (0f64, 0);
    for case in 0..600 {
        let r = rng.within(1., 10.);
        let from = rng.within(-1.2, 1.2);
        let lean = [1e-3, 0.02, 0.1, 0.4, 3.][case % 5] * rng.unit();
        let round = rng.within(0., 6.3);
        let d: V = [lean.sin() * round.cos(), lean.sin() * round.sin(), lean.cos()];
        let axes = Ax2::new(Pnt::new(0., 0., 0.), Dir::new(d[0], d[1], d[2]).unwrap(), rng.dir()).unwrap();
        let s = MakeOneAxis::sphere_axes_lat(axes, r, from, std::f64::consts::FRAC_PI_2, None).unwrap().solid().unwrap().as_shape().clone();
        let mut b = BndBox::new();
        add_optimal(&s, &mut b, false, false).unwrap();
        let (x0, y0, z0, x1, y1, z1) = b.get().unwrap();
        for (k, sides) in [[-x0, x1], [-y0, y1], [-z0, z1]].into_iter().enumerate() {
            for (side, sign) in sides.into_iter().zip([-1., 1.]) {
                let c = sign * d[k];
                let want = if c >= from.sin() { r } else { r * (from.sin() * c + from.cos() * (1. - c * c).max(0.).sqrt()) };
                let off = side - want;
                if !(-1e-6..2e-3).contains(&off) {
                    wrong += 1;
                    if wrong < 20 {
                        eprintln!("  case {case}: radius {r:.3} from {from:.3} leans by {lean:.4}, side {sign}{k}: {off:e}");
                    }
                }
                worst = worst.min(off);
            }
        }
    }
    eprintln!("{wrong} sides wrong, the worst lacks {:e}", -worst);
    assert_eq!(wrong, 0);
}

fn first_edge(s: &Shape) -> Edge {
    Edge::from_shape_unchecked(Explorer::find(s, ShapeEnum::Edge).current().clone())
}
fn is_faulty(s: &Shape) -> bool {
    let mut a = ArgumentAnalyzer::new();
    a.set_shape1(s.clone());
    a.self_inter_mode = true;
    a.perform();
    a.has_faulty()
}
fn a_box() -> Shape {
    MakeBox::new(4., 5., 6.).solid().unwrap().as_shape().clone()
}

/// A box with an edge that ends before it begins, or with a corner that has no place on its edge, cannot be an argument.
/// OCCT ends with an exception and says BOPAlgo_OperationAborted.
#[test]
fn a_box_with_a_broken_edge_is_no_argument() {
    assert!(!is_faulty(&a_box()));
    let turned = a_box();
    let e = first_edge(&turned);
    let (first, last) = tool::range(&e);
    Builder.range(&e, last, first, false).unwrap();
    let loose = a_box();
    let e = first_edge(&loose);
    let mut e = Edge::from_shape_unchecked(e.as_shape().located(Location::default()));
    e.set_orientation(Orientation::Forward);
    let v = Explorer::find(e.as_shape(), ShapeEnum::Vertex).current().clone();
    e.as_shape().set_free(true);
    e.as_shape().set_locked(false);
    Builder.remove(e.as_shape(), &v).unwrap();
    Builder.add(e.as_shape(), &v.oriented(Orientation::Internal)).unwrap();
    let valid = |s: &Shape| Analyzer::new(s, true).and_then(|a| a.is_valid_shape());
    assert_eq!((valid(&turned), valid(&loose)), (Ok(false), Ok(false)));
    assert_eq!((is_faulty(&turned), is_faulty(&loose)), (true, true));
}

/// The sheet above an outline of cubic Bezier curves, whose poles follow one after another: three for each curve.
fn drawn_up(poles: &[P2]) -> Shape {
    let p: Vec<Pnt> = poles.iter().map(|q| Pnt::new(q[0], q[1], 0.)).collect();
    let mut w = MakeWire::new();
    for c in p.windows(4).step_by(3) {
        let curve: HCurve = Arc::new(BezierCurve::new(c.to_vec()).unwrap().into());
        w.add_edge(MakeEdge::curve(&curve).unwrap().edge().unwrap()).unwrap();
    }
    MakePrism::new(&w.wire().unwrap().clone().into(), &Vec3::new(0., 0., 3.), false, true).unwrap().shape
}

/// Sheets above Bezier curves, as letters have them. A cubic whose ends are near and whose arms cross has a loop; an oval
/// and an arch have none. OCCT gives up on each of them (ProjLib::MakePCurveOfType).
#[test]
fn drawn_up_bezier_curves_cross_themselves_when_they_have_a_loop() {
    let k = 0.55;
    let oval = [
        [2., 0.], [2., k * 3.], [k * 2., 3.], [0., 3.], [-k * 2., 3.], [-2., k * 3.], [-2., 0.],
        [-2., -k * 3.], [-k * 2., -3.], [0., -3.], [k * 2., -3.], [2., -k * 3.], [2., 0.],
    ];
    assert!(!is_faulty(&drawn_up(&oval)));
    assert!(!is_faulty(&drawn_up(&[[0., 0.], [1., 2.], [2., 2.], [3., 0.]])));
    assert!(is_faulty(&drawn_up(&[[0., 0.], [4., 3.], [-3., 3.], [1., 0.]])));
}

/// No shape at all: nothing is found, no box is made, nothing panics.
#[test]
fn no_shape_is_no_crash() {
    let none = Shape::default();
    assert!(Analyzer::new(&none, true).is_err());
    assert!(!is_faulty(&none));
    let (mut a, mut b, mut o) = (BndBox::new(), BndBox::new(), BndObb::new());
    let _ = (add(&none, &mut a, true), add_optimal(&none, &mut b, true, true), add_obb(&none, &mut o, true, true, true));
    assert!(a.is_void() && b.is_void() && o.is_void());
}

/// A rod with a rim that has no curve in space, only those on its faces, as a damaged file gives it: not valid, no
/// argument, and no crash. OCCT reads a null handle there (IntTools_EdgeEdge.cxx, ResolutionCoeff).
#[test]
#[ignore = "fault: the self check and the booleans panic on an edge without a 3D curve (occt-inttools edge_edge.rs, resolution_coeff)"]
fn an_edge_without_a_curve_in_space_is_no_crash() {
    let rod = || MakeOneAxis::cylinder(3., 5.).solid().unwrap().as_shape().clone();
    let broken = rod();
    let mut edges = Explorer::find(&broken, ShapeEnum::Edge);
    let mut rims = 0;
    while edges.more() {
        let e = Edge::from_shape_unchecked(edges.current().clone());
        if matches!(tool::curve(&e).0.as_deref(), Some(occt_geom::Curve::Circle(_))) {
            Builder.update_edge_curve(&e, None, &Location::default(), 0.).unwrap();
            rims += 1;
        }
        edges.next();
    }
    assert!(rims > 0);
    assert_eq!(Analyzer::new(&broken, true).and_then(|a| a.is_valid_shape()), Ok(false));
    let ends = |f: &dyn Fn()| std::panic::catch_unwind(std::panic::AssertUnwindSafe(f)).is_ok();
    assert!(ends(&|| assert!(is_faulty(&broken))), "the self check");
    assert!(ends(&|| drop(occt_bop::Fuse::new(broken.clone(), MakeBox::new(4., 4., 4.).solid().unwrap().as_shape().clone()))), "a boolean");
}

/// A flat sheet of many poles with one pole pulled up, as the relief of a scan or a letter gives it: the tight box
/// reaches that pole, wherever it lies. The sheet is linear between its poles. `add_optimal` misses 23 of these hills, as
/// OCCT does: they are smaller than a cell of its grid.
#[test]
fn tight_boxes_hold_a_narrow_hill() {
    let mut rng = Rng(15);
    let mut wrong = Vec::new();
    for case in 0..60 {
        let (nu, nv) = (20 + rng.upto(130), 20 + rng.upto(130));
        let (i, j, high) = (1 + rng.upto(nu - 2), 1 + rng.upto(nv - 2), rng.within(0.5, 3.));
        let pole = |k: usize| {
            let (a, b) = (k / nv, k % nv);
            Pnt::new(a as f64, b as f64, if (a, b) == (i, j) { high } else { 0. })
        };
        let poles: Vec<Pnt> = (0..nu * nv).map(pole).collect();
        let knots = |n: usize| -> Vec<f64> { (0..n).map(|k| k as f64).collect() };
        let mults = |n: usize| -> Vec<i32> { (0..n).map(|k| if k == 0 || k == n - 1 { 2 } else { 1 }).collect() };
        let s = BSplineSurface::new(&poles, nv, &knots(nu), &knots(nv), &mults(nu), &mults(nv), 1, 1, false, false).unwrap();
        let f = MakeFace::surface(&(Arc::new(s.into()) as HSurface), 1e-7).unwrap().face_result().unwrap().as_shape().clone();
        for (name, add) in [("tight", occt_brepbnd::add_tight as fn(&Shape, &mut BndBox) -> _), ("snug", occt_brepbnd::add_snug)] {
            let mut b = BndBox::new();
            add(&f, &mut b).unwrap();
            let (low, top) = (b.get().unwrap().2, b.get().unwrap().5);
            if low > 1e-9 || low < -0.05 || top < high || top > high + 0.05 {
                wrong.push(format!("case {case}: {nu} by {nv} poles, the {name} box goes from {low:.3} to {top:.3}, not 0 to {high:.3}"));
            }
        }
    }
    eprintln!("{} of 120 wrong", wrong.len());
    wrong.iter().take(20).for_each(|w| eprintln!("  {w}"));
    assert!(wrong.is_empty());
}

/// Two pipes of one size through each other cross in two ellipses, which cross each other in turn. The edges of what they
/// share are pieces of those (and of the seams), not splines beside them.
#[test]
fn crossed_pipes_share_a_body_with_ellipses_for_edges() {
    let pipe = |way: Dir| {
        let axes = Ax2::from_pnt_dir(Pnt::new(-10.0 * way.x(), -10.0 * way.y(), -10.0 * way.z()), way);
        MakeOneAxis::cylinder_axes(axes, 3.0, 20.0).solid().unwrap().into_shape()
    };
    for degrees in [90.0_f64, 70.0, 50.0] {
        let (s, c) = degrees.to_radians().sin_cos();
        let shared = Common::new(pipe(Dir::DZ), pipe(Dir::new(s, 0.0, c).unwrap())).shape().clone();
        let volume = volume_properties_eps(&shared, 1e-9, false, false).unwrap().0.mass();
        let right = 16.0 / 3.0 * 27.0 / s;
        assert!((volume - right).abs() < 1e-6 * right, "{degrees}: {volume} instead of {right}");
        for e in Explorer::new(&shared, ShapeEnum::Edge, ShapeEnum::Shape) {
            let curve = tool::curve(&topods::edge(&e).unwrap()).0;
            assert!(matches!(curve.as_deref(), Some(Curve::Ellipse(_) | Curve::Line(_))), "{degrees}: an edge is neither an ellipse nor a seam");
        }
    }
}

/// Two bodies in one, an edge of which goes to another corner. Faces 13 and 21 cross there, in a line that the grown ends
/// of the edge cover. The self check made a point of that line, as a boolean does, and said that all is well.
#[test]
fn a_crossing_that_wide_corners_cover_is_told() {
    let s = occt_topo::brep_tools::read(include_str!("../../goldens/bop_crossing_at_a_moved_corner.brep")).unwrap().shape;
    let mut m = occt_topo::IndexedMapOfShape::new();
    occt_topo::top_exp::map_shapes_all(&s, &mut m, true, true);
    for mut check in [ArgumentAnalyzer::as_occt(), ArgumentAnalyzer::new()] {
        check.set_shape1(s.clone());
        check.self_inter_mode = true;
        check.perform();
        assert!(check.failure().is_none(), "{:?}", check.failure());
        let told: Vec<Vec<usize>> = check.check_result().iter().map(|r| r.faulty[0].iter().map(|x| m.find_index(x)).collect()).collect();
        assert!(told.iter().any(|t| t.contains(&13) && t.contains(&21)), "{told:?}");
    }
}
