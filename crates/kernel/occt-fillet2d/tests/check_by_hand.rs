// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Polygons of up to 60 corners, with spikes and corners that point inward, against triangles and sectors worked out
//! here: which radius fits, the area that is left after fillets and chamfers, and that it comes back when they are
//! changed or taken away.

use occt_brepbuilder::make_edge::MakeEdge;
use occt_brepbuilder::make_face::{plane, MakeFace};
use occt_brepbuilder::make_wire::MakeWire;
use occt_check::Analyzer;
use occt_fillet2d::{find_connected_edges, ConstructionError as Status, MakeFillet2d};
use occt_gp::{Pln, Pnt};
use occt_topo::brep::tool;
use occt_topo::top_exp;
use occt_topo::topods::{self, Edge, Face, Vertex};
use occt_topo::{IndexedMapOfShape, ShapeEnum};
use std::f64::consts::PI;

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
    fn pick(&mut self, n: u64) -> usize {
        (self.next() % n) as usize
    }
}

type P = (f64, f64);
fn cross(a: P, b: P) -> f64 {
    a.0 * b.1 - a.1 * b.0
}
fn sub(a: P, b: P) -> P {
    (a.0 - b.0, a.1 - b.1)
}

struct Polygon {
    p: Vec<P>,
    face: Face,
    vertices: Vec<Vertex>,
}
impl Polygon {
    /// A star about the origin, against the clock.
    fn star(r: &mut Rng) -> Polygon {
        let n = 3 + r.pick(58);
        let (low, turn) = (r.uniform(0.2, 0.95), r.uniform(0.0, 6.0));
        let p: Vec<P> = (0..n)
            .map(|i| {
                let u = turn + (i as f64 + r.uniform(-0.4, 0.4)) * 2.0 * PI / n as f64;
                let q = 20.0 * r.uniform(low, 1.0);
                (q * u.cos(), q * u.sin())
            })
            .collect();
        Polygon::of(p)
    }
    fn of(p: Vec<P>) -> Polygon {
        let n = p.len();
        let at = |p: P| Pnt::new(p.0, p.1, 0.0);
        let edges: Vec<Edge> = (0..n)
            .map(|i| {
                MakeEdge::from_points(&at(p[i]), &at(p[(i + 1) % n]))
                    .unwrap()
                    .edge()
                    .unwrap()
                    .clone()
            })
            .collect();
        let wire = MakeWire::from_edges(&edges).unwrap();
        let face = MakeFace::surface_wire(&plane(&Pln::default()), wire.wire().unwrap(), true)
            .unwrap()
            .face_result()
            .unwrap()
            .clone();
        let mut m = IndexedMapOfShape::new();
        top_exp::map_shapes(&face, ShapeEnum::Vertex, &mut m);
        let vertices = p
            .iter()
            .map(|q| {
                m.iter()
                    .map(|v| topods::vertex(v).unwrap())
                    .find(|v| tool::pnt(v).distance(&at(*q)) < 1e-9)
                    .unwrap()
            })
            .collect();
        Polygon { p, face, vertices }
    }
    fn area(&self) -> f64 {
        let n = self.p.len();
        (0..n)
            .map(|i| cross(self.p[i], self.p[(i + 1) % n]))
            .sum::<f64>()
            / 2.0
    }
    fn length(&self, i: usize) -> f64 {
        let t = sub(self.p[(i + 1) % self.p.len()], self.p[i]);
        t.0.hypot(t.1)
    }
    /// The angle between the edges at corner `i`, below 180 degrees, and 1 when it points outward, -1 inward.
    fn corner(&self, i: usize) -> (f64, f64) {
        let n = self.p.len();
        let (a, b) = (
            sub(self.p[(i + n - 1) % n], self.p[i]),
            sub(self.p[(i + 1) % n], self.p[i]),
        );
        let c = cross(b, a);
        (c.abs().atan2(a.0 * b.0 + a.1 * b.1), c.signum())
    }
}
fn area_of(m: &mut MakeFillet2d) -> f64 {
    occt_gprop::surface_properties(m.shape().unwrap(), false)
        .unwrap()
        .mass()
}
/// The edges at the corner; the first one ends there.
fn edges_at(f: &Face, v: &Vertex) -> (Edge, Edge) {
    let (_, a, b) = find_connected_edges(f, v);
    if top_exp::last_vertex(&a, true).is_same(v) {
        (a, b)
    } else {
        (b, a)
    }
}

#[test]
fn fillets_by_hand() {
    let mut r = Rng(77);
    let (mut fillets, mut refused, mut invalid, mut bad) = (0, 0, 0, Vec::new());
    for case in 0..250 {
        let poly = Polygon::star(&mut r);
        let n = poly.p.len();
        let mut left: Vec<f64> = (0..n).map(|i| poly.length(i)).collect();
        let shortest = left.iter().copied().fold(f64::MAX, f64::min);
        let mut area = poly.area();
        let mut m = MakeFillet2d::new(&poly.face).unwrap();
        let mut order: Vec<usize> = (0..n).collect();
        for i in (1..n).rev() {
            order.swap(i, r.pick(i as u64 + 1));
        }
        for i in order {
            let radius = shortest * r.uniform(0.01, 2.0);
            let (angle, out) = poly.corner(i);
            let t = radius / (angle / 2.0).tan();
            let before = (i + n - 1) % n;
            let room = left[before].min(left[i]) - t;
            // Too near to call, or a corner that is all but smooth.
            if room.abs() < 1e-6 || radius * (1.0 / (angle / 2.0).sin() - 1.0) < 1e-6 {
                continue;
            }
            m.add_fillet(&poly.vertices[i], radius).unwrap();
            let want = if room > 0.0 {
                Status::IsDone
            } else {
                Status::ComputationError
            };
            if m.status() != want {
                bad.push(format!(
                    "{case} corner {i} of {n}, {angle} {out}, radius {radius}, room {room}: {:?}",
                    m.status()
                ));
                break;
            }
            if room > 0.0 {
                fillets += 1;
                left[before] -= t;
                left[i] -= t;
                area -= out * radius * radius * (1.0 / (angle / 2.0).tan() - (PI - angle) / 2.0);
            } else {
                refused += 1;
            }
        }
        if m.fillet_edges().is_empty() {
            continue;
        }
        let face = m.result();
        let got = occt_gprop::surface_properties(&face, false).unwrap().mass();
        if (got - area).abs() > 1e-9 * poly.area() {
            bad.push(format!("{case}: area {got}, by hand {area}"));
        }
        // The fillets of a spike can reach over the edges opposite.
        invalid += !Analyzer::new(&face, true).unwrap().is_valid(&face).unwrap() as usize;
    }
    eprintln!("{fillets} fillets, {refused} refused, {invalid} faces whose outline crosses itself, {} differ", bad.len());
    assert!(
        bad.is_empty(),
        "{}\n{}",
        bad.len(),
        bad[..bad.len().min(30)].join("\n")
    );
}

#[test]
fn chamfers_by_hand() {
    let mut r = Rng(78);
    let (mut chamfers, mut bad) = (0, Vec::new());
    for case in 0..250 {
        let poly = Polygon::star(&mut r);
        let n = poly.p.len();
        let full = poly.area();
        // What each corner takes away.
        let mut cut = vec![0.0; n];
        let mut made: Vec<Option<Edge>> = vec![None; n];
        let mut m = MakeFillet2d::new(&poly.face).unwrap();
        for _ in 0..12 {
            let i = r.pick(n as u64);
            let (angle, out) = poly.corner(i);
            let (la, lb) = (0.45 * poly.length((i + n - 1) % n), 0.45 * poly.length(i));
            let (d1, d2) = (r.uniform(0.05, 1.0) * la, r.uniform(0.05, 1.0) * lb);
            // At this angle to the first edge the line from d1 meets the second edge at d2.
            let slope = (d2 * angle.sin()).atan2(d1 - d2 * angle.cos());
            let by_angle = r.pick(2) == 0;
            let (e1, e2) = edges_at(&poly.face, &poly.vertices[i]);
            // With another chamfer beside it, see modified_beside_another_chamfer.
            let alone = made[(i + n - 1) % n].is_none() && made[(i + 1) % n].is_none();
            let new = match made[i].take() {
                Some(old) if alone && r.pick(2) == 0 => {
                    if by_angle {
                        m.modify_chamfer_angle(&old, &e1, d1, slope)
                    } else {
                        m.modify_chamfer(&old, &e1, &e2, d1, d2)
                    }
                }
                before => {
                    if let Some(old) = before {
                        let v = m.remove_chamfer(&old).unwrap();
                        if !v.is_same(&poly.vertices[i]) {
                            bad.push(format!("{case}: another corner comes back"));
                        }
                        cut[i] = 0.0;
                        if r.pick(2) == 0 {
                            continue;
                        }
                    }
                    let (a, b) = edges_at(&m.result(), &poly.vertices[i]);
                    if by_angle {
                        m.add_chamfer_angle(&a, &poly.vertices[i], d1, slope)
                    } else {
                        m.add_chamfer(&a, &b, d1, d2)
                    }
                }
            };
            chamfers += 1;
            match new {
                Ok(e) if m.status() == Status::IsDone => {
                    cut[i] = out * 0.5 * d1 * d2 * angle.sin();
                    made[i] = Some(e);
                }
                other => {
                    bad.push(format!(
                        "{case} corner {i} of {n}, {angle} {out}, {d1} {d2} {slope} {by_angle}: {:?} {:?}",
                        m.status(),
                        other.err().map(|e| e.to_string())
                    ));
                    break;
                }
            }
            m.build();
            let (got, want) = (area_of(&mut m), full - cut.iter().sum::<f64>());
            if (got - want).abs() > 1e-9 * full {
                bad.push(format!(
                    "{case} corner {i} of {n} by angle {by_angle}: area {got}, by hand {want}"
                ));
                break;
            }
        }
    }
    eprintln!("{chamfers} chamfers, {} differ", bad.len());
    assert!(
        bad.is_empty(),
        "{}\n{}",
        bad.len(),
        bad[..bad.len().min(30)].join("\n")
    );
}

/// A plate of 40 x 30 with a square hole of 6 and a triangular one: every corner of all three is rounded or cut and
/// some of them brought back. The face stays valid, with three wires. (OCCT puts all edges into one wire.)
#[test]
fn a_plate_with_holes_keeps_its_wires() {
    let outer = Polygon::of(vec![(0.0, 0.0), (40.0, 0.0), (40.0, 30.0), (0.0, 30.0)]);
    let square = Polygon::of(vec![(5.0, 5.0), (11.0, 5.0), (11.0, 11.0), (5.0, 11.0)]);
    let triangle = Polygon::of(vec![(20.0, 10.0), (32.0, 10.0), (20.0, 19.0)]);
    let outline = |p: &Polygon| topods::wire(topods::Iterator::of(&p.face).value()).unwrap();
    let mut plate = MakeFace::surface_wire(&plane(&Pln::default()), &outline(&outer), true).unwrap();
    for hole in [&square, &triangle] {
        plate.add(&topods::wire(&outline(hole).reversed()).unwrap()).unwrap();
    }
    let plate = plate.face_result().unwrap().clone();

    let mut m = MakeFillet2d::new(&plate).unwrap();
    let mut area = 40.0 * 30.0 - 6.0 * 6.0 - 12.0 * 9.0 / 2.0;
    let check = |m: &MakeFillet2d, area: f64, edges: usize| {
        assert_eq!(m.status(), Status::IsDone);
        let face = m.result();
        assert!(Analyzer::new(&face, true).unwrap().is_valid(&face).unwrap());
        let got = occt_gprop::surface_properties(&face, false).unwrap().mass();
        assert!((got - area).abs() < 1e-9 * area, "area {got}, by hand {area}");
        let count = |kind| occt_topo::Explorer::find(&face, kind).count();
        assert_eq!((count(ShapeEnum::Wire), count(ShapeEnum::Edge)), (3, edges));
    };
    let mut edges = 11;
    for (shape, radius, side) in [(&outer, 3.0, 1.0), (&square, 1.0, -1.0), (&triangle, 0.5, -1.0)] {
        for i in 0..shape.p.len() {
            let half = shape.corner(i).0 / 2.0;
            // The holes gain what an outline loses.
            let lost = side * radius * radius * (1.0 / half.tan() - (PI / 2.0 - half));
            let fillet = m.add_fillet(&shape.vertices[i], radius).unwrap();
            check(&m, area - lost, edges + 1);
            if i == 1 {
                assert!(m.remove_fillet(&fillet).unwrap().is_same(&shape.vertices[i]));
                check(&m, area, edges);
                let (a, b) = edges_at(&m.result(), &shape.vertices[i]);
                m.add_chamfer(&a, &b, radius, radius).unwrap();
                area -= side * radius * radius * (2.0 * half).sin() / 2.0;
            } else {
                area -= lost;
            }
            edges += 1;
            check(&m, area, edges);
        }
    }
}

/// ModifyChamfer on a square with another corner cut. OCCT takes the edges it is given for those of the first face,
/// looks for them after the old chamfer is gone, and does not find an edge whose other end is cut: the two distances
/// change places.
#[test]
#[ignore = "fault of OCCT, kept: ModifyChamfer beside another chamfer gives each edge the other one's distance"]
fn modified_beside_another_chamfer() {
    let square = Polygon::of(vec![(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)]);
    let mut m = MakeFillet2d::new(&square.face).unwrap();
    let (a, b) = edges_at(&square.face, &square.vertices[1]);
    m.add_chamfer(&a, &b, 1.0, 1.0).unwrap();
    // The first edge comes down to the corner at the origin, the second one is the lower one.
    let (left, _) = edges_at(&square.face, &square.vertices[0]);
    let (a, b) = edges_at(&m.result(), &square.vertices[0]);
    let mut chamfer = m.add_chamfer(&a, &b, 3.0, 2.0).unwrap();
    let (_, below) = edges_at(&square.face, &square.vertices[0]);
    for by_angle in [false, true] {
        chamfer = if by_angle {
            m.modify_chamfer_angle(&chamfer, &below, 2.0, 1.5f64.atan())
                .unwrap()
        } else {
            m.modify_chamfer(&chamfer, &left, &below, 3.0, 2.0).unwrap()
        };
        let (p, q) = top_exp::vertices(&chamfer, false);
        let (p, q) = (tool::pnt(&p), tool::pnt(&q));
        assert!(
            (p.x() + q.x() - 2.0).abs() < 1e-9 && (p.y() + q.y() - 3.0).abs() < 1e-9,
            "{p:?} {q:?}"
        );
    }
}
