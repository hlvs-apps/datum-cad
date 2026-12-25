// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Rounded outlines of lines and arcs against plane geometry worked out here, without a kernel: whether a radius fits,
//! where the fillet lies, and the area and the outline that are left.

use occt_brepbuilder::make_edge::MakeEdge;
use occt_brepbuilder::make_face::{plane, MakeFace};
use occt_brepbuilder::make_wire::MakeWire;
use occt_brepbuilder2::make_edge::MakeEdgeP;
use occt_check::Analyzer;
use occt_fillet2d::{ConstructionError as Status, MakeFillet2d};
use occt_gp::{elslib, Ax2, Ax3, Circ, Dir, Pln, Pnt};
use occt_topo::brep::tool;
use occt_topo::top_exp;
use occt_topo::topods::{self, Edge, Face, Vertex};
use occt_topo::{IndexedMapOfShape, ShapeEnum};
use std::f64::consts::PI;

type P = (f64, f64);
fn sub(a: P, b: P) -> P {
    (a.0 - b.0, a.1 - b.1)
}
fn add(a: P, b: P, k: f64) -> P {
    (a.0 + k * b.0, a.1 + k * b.1)
}
fn dot(a: P, b: P) -> f64 {
    a.0 * b.0 + a.1 * b.1
}
fn cross(a: P, b: P) -> f64 {
    a.0 * b.1 - a.1 * b.0
}
fn len(a: P) -> f64 {
    a.0.hypot(a.1)
}
fn left(a: P) -> P {
    (-a.1, a.0)
}

/// splitmix64
struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    fn uniform(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * ((self.next() >> 11) as f64 / 9007199254740992.0)
    }
    fn pick(&mut self, n: u64) -> u64 {
        self.next() % n
    }
}

/// A piece of the outline from `a` to `b`; an arc has a centre, a radius and runs against the clock or with it.
#[derive(Clone, Copy, Debug)]
struct Piece {
    a: P,
    b: P,
    arc: Option<(P, f64, bool)>,
}
impl Piece {
    fn line(a: P, b: P) -> Piece {
        Piece { a, b, arc: None }
    }
    /// The arc over the point off the middle of the chord by `h` times its length.
    fn bulged(a: P, b: P, h: f64) -> Piece {
        let t = sub(b, a);
        let l = len(t);
        let s = h * l;
        // The centre lies on the bisector; the arc bulges to the left for h > 0 and so runs with the clock.
        let r = (l * l / 4.0 + s * s) / (2.0 * s.abs());
        let m = add(a, t, 0.5);
        let n = left((t.0 / l, t.1 / l));
        let c = add(m, n, s - s.signum() * r);
        Piece {
            a,
            b,
            arc: Some((c, r, h < 0.0)),
        }
    }
    fn tangent(&self, p: P) -> P {
        match self.arc {
            None => {
                let t = sub(self.b, self.a);
                (t.0 / len(t), t.1 / len(t))
            }
            Some((c, r, ccw)) => {
                let n = left(sub(p, c));
                let k = if ccw { 1.0 / r } else { -1.0 / r };
                (k * n.0, k * n.1)
            }
        }
    }
    /// How far along the piece a point on its curve lies: 0 at the start, 1 at the end; outside, less or more.
    fn place(&self, p: P) -> f64 {
        match self.arc {
            None => dot(sub(p, self.a), sub(self.b, self.a)) / dot(sub(self.b, self.a), sub(self.b, self.a)),
            Some((c, _, ccw)) => {
                let angle = |q: P| {
                    let (u, v) = (sub(self.a, c), sub(q, c));
                    let t = cross(u, v).atan2(dot(u, v)) * if ccw { 1.0 } else { -1.0 };
                    if t < -1e-9 {
                        t + 2.0 * PI
                    } else {
                        t
                    }
                };
                angle(p) / angle(self.b)
            }
        }
    }
    /// The half of x dy - y dx along the piece.
    fn area(&self) -> f64 {
        let chord = cross(self.a, self.b) / 2.0;
        match self.arc {
            None => chord,
            Some((c, r, ccw)) => {
                let (u, v) = (sub(self.a, c), sub(self.b, c));
                let mut t = cross(u, v).atan2(dot(u, v));
                if ccw && t < 0.0 {
                    t += 2.0 * PI;
                }
                if !ccw && t > 0.0 {
                    t -= 2.0 * PI;
                }
                chord + 0.5 * r * r * (t - t.sin())
            }
        }
    }
}

/// The fillet of radius `r` between two pieces that meet in a corner: the pieces and it. `None`: it does not fit.
fn fillet(p: Piece, q: Piece, r: f64) -> Option<(Piece, Piece, Piece)> {
    let v = p.b;
    let side = cross(p.tangent(v), q.tangent(v)).signum();
    // The centre lies `r` off both pieces on the side the outline turns to.
    let shifted = |x: &Piece| match x.arc {
        None => (add(x.a, left(x.tangent(x.a)), side * r), x.tangent(x.a), 0.0),
        Some((c, big, ccw)) => (c, (0.0, 0.0), if ccw == (side > 0.0) { big - r } else { big + r }),
    };
    let ((a, t, ra), (b, s, rb)) = (shifted(&p), shifted(&q));
    if ra < 0.0 || rb < 0.0 {
        return None;
    }
    let line_circle = |a: P, t: P, c: P, r: f64| -> Vec<P> {
        let u = dot(sub(c, a), t);
        let h = r * r - (dot(sub(c, a), sub(c, a)) - u * u);
        if h < 0.0 {
            return Vec::new();
        }
        vec![add(a, t, u - h.sqrt()), add(a, t, u + h.sqrt())]
    };
    let centres = match (p.arc.is_some(), q.arc.is_some()) {
        (false, false) => vec![add(a, t, cross(sub(b, a), s) / cross(t, s))],
        (false, true) => line_circle(a, t, b, rb),
        (true, false) => line_circle(b, s, a, ra),
        (true, true) => {
            let d = sub(b, a);
            let l = len(d);
            let u = (l * l + ra * ra - rb * rb) / (2.0 * l);
            let h = ra * ra - u * u;
            if h < 0.0 {
                return None;
            }
            let (e, m) = ((d.0 / l, d.1 / l), h.sqrt());
            vec![add(add(a, e, u), left(e), m), add(add(a, e, u), left(e), -m)]
        }
    };
    let touch = |x: &Piece, c: P| match x.arc {
        None => add(c, left(x.tangent(x.a)), -side * r),
        Some((o, big, _)) => add(o, sub(c, o), big / len(sub(c, o))),
    };
    centres
        .into_iter()
        .map(|c| (c, touch(&p, c), touch(&q, c)))
        .filter(|(_, x, y)| (0.0..1.0).contains(&p.place(*x)) && q.place(*y) > 0.0 && q.place(*y) <= 1.0)
        .min_by(|m, n| len(sub(m.1, v)).total_cmp(&len(sub(n.1, v))))
        .map(|(c, x, y)| {
            (
                Piece { b: x, ..p },
                Piece {
                    a: x,
                    b: y,
                    arc: Some((c, r, side > 0.0)),
                },
                Piece { a: y, ..q },
            )
        })
}

fn edge(p: &Piece, pl: &Pln) -> Edge {
    let at = |q: P| elslib::value_pln(q.0, q.1, pl);
    match p.arc {
        None => MakeEdge::from_points(&at(p.a), &at(p.b))
            .unwrap()
            .edge()
            .unwrap()
            .clone(),
        Some((c, r, ccw)) => {
            let z = pl.axis().direction();
            let z = if ccw == pl.position().direct() {
                *z
            } else {
                z.reversed()
            };
            let circ = Circ::new(Ax2::from_pnt_dir(at(c), z), r).unwrap();
            MakeEdgeP::curve_points(&MakeEdge::circle(&circ), &at(p.a), &at(p.b))
                .unwrap()
                .edge()
                .unwrap()
                .clone()
        }
    }
}
fn face(outline: &[Piece], pl: &Pln) -> Face {
    let wire = MakeWire::from_edges(&outline.iter().map(|p| edge(p, pl)).collect::<Vec<_>>()).unwrap();
    MakeFace::surface_wire(&plane(pl), wire.wire().unwrap(), true)
        .unwrap()
        .face_result()
        .unwrap()
        .clone()
}
fn vertex_at(f: &Face, p: &Pnt) -> Vertex {
    let mut m = IndexedMapOfShape::new();
    top_exp::map_shapes(f, ShapeEnum::Vertex, &mut m);
    m.iter()
        .map(|v| topods::vertex(v).unwrap())
        .find(|v| tool::pnt(v).distance(p) < 1e-6)
        .unwrap()
}

/// A star of 3 to 8 corners with lines and arcs, against the clock, of a size from 1e-2 to 1e3.
fn outline(r: &mut Rng) -> (Vec<Piece>, f64) {
    let size = [1.0, 1.0, 1.0, 1e-2, 30.0, 1e3][r.pick(6) as usize];
    let n = 3 + r.pick(6) as usize;
    let turn = r.uniform(0.0, 6.0);
    let p: Vec<P> = (0..n)
        .map(|i| {
            let u = turn + (i as f64 + r.uniform(-0.3, 0.3)) * 2.0 * PI / n as f64;
            let q = size * r.uniform(3.0, 9.0);
            (q * u.cos(), q * u.sin())
        })
        .collect();
    let pieces = (0..n)
        .map(|i| {
            let (a, b) = (p[i], p[(i + 1) % n]);
            let h = r.uniform(0.03, 0.25) * if r.pick(2) == 0 { 1.0 } else { -1.0 };
            if r.pick(5) < 3 {
                Piece::line(a, b)
            } else {
                Piece::bulged(a, b, h)
            }
        })
        .collect();
    (pieces, size)
}
fn plane_of(r: &mut Rng, size: f64) -> Pln {
    if r.pick(2) == 0 {
        return Pln::default();
    }
    let z = Dir::new(r.uniform(-1.0, 1.0), r.uniform(-1.0, 1.0), r.uniform(-1.0, 1.0)).unwrap();
    let mut far = || size * r.uniform(-9.0, 9.0);
    let ax = Ax2::from_pnt_dir(Pnt::new(far(), far(), far()), z);
    Pln::new(Ax3::from_ax2(&ax))
}

#[test]
fn every_corner_rounded() {
    let mut r = Rng(20261225);
    let (mut corners, mut fitting, mut hairs, mut faces, mut bad) = (0, 0, 0, 0, Vec::new());
    for case in 0..1500 {
        let (first, size) = outline(&mut r);
        let pl = plane_of(&mut r, size);
        let f = face(&first, &pl);
        let mut m = MakeFillet2d::new(&f).unwrap();
        // Pieces and fillets as they follow each other.
        let mut now: Vec<Piece> = first.clone();
        let mut at = 0;
        for i in 0..first.len() {
            let radius = size * [r.uniform(0.01, 0.5), r.uniform(0.1, 3.0), r.uniform(1.0, 8.0)][r.pick(3) as usize];
            let v = vertex_at(&f, &elslib::value_pln(first[i].b.0, first[i].b.1, &pl));
            let next = (at + 1) % now.len();
            let want = fillet(now[at], now[next], radius);
            m.add_fillet(&v, radius).unwrap();
            corners += 1;
            let done = m.status() == Status::IsDone;
            // OCCT finds no fillet, or one of a hair, where it would pass the corner within the tolerance of 1e-7.
            let turn = {
                let (t, s) = (now[at].tangent(now[at].b), now[next].tangent(now[next].a));
                cross(t, s).atan2(dot(t, s)).abs()
            };
            if done != want.is_some() && radius * (1.0 / (turn / 2.0).cos() - 1.0) < 1.01e-7 {
                hairs += 1;
                break;
            }
            if done != want.is_some() {
                bad.push(format!(
                    "{case} corner {i} radius {radius}: {:?}, by hand {want:?}",
                    m.status()
                ));
                break;
            }
            if let Some((p, q, s)) = want {
                fitting += 1;
                now[at] = p;
                now[next] = s;
                now.insert(at + 1, q);
                if next == 0 {
                    // The fillet of the last corner stands before the first piece.
                    let q = now.remove(at + 1);
                    now.push(q);
                }
                at += 1;
            }
            at += 1;
            if at >= now.len() {
                break;
            }
        }
        if !m.fillet_edges().is_empty() {
            faces += 1;
            let now_face = m.result();
            let want: f64 = now.iter().map(Piece::area).sum();
            let got = occt_gprop::surface_properties(&now_face, false).unwrap().mass();
            if (got.abs() - want.abs()).abs() > 1e-9 * size * size * 100.0 {
                bad.push(format!("{case}: area {got}, by hand {want}"));
            }
            if !Analyzer::new(&now_face, true).unwrap().is_valid(&now_face).unwrap() {
                // Arcs of one outline can cross each other; the hand-made outline then crosses itself, too.
                let own = face(&now, &pl);
                if Analyzer::new(&own, true).unwrap().is_valid(&own).unwrap() {
                    bad.push(format!("{case}: BRepCheck finds a fault"));
                }
            }
        }
    }
    eprintln!(
        "{corners} corners, {fitting} fillets, {hairs} all but smooth corners refused, {faces} faces, {} differ",
        bad.len()
    );
    assert!(bad.is_empty(), "{}\n{}", bad.len(), bad[..bad.len().min(30)].join("\n"));
}
