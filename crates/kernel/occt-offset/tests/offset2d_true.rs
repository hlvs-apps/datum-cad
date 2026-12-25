// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Parallels with round corners against their definition, see common/mod.rs.

use occt_brepbuilder::make_face::plane;
use occt_brepbuilder::make_wire::MakeWire;
use occt_brepbuilder::{MakeEdge, MakeFace, MakeVertex};
use occt_gp::{Ax2, Circ, Dir, Pln, Pnt};
use occt_offset::api::MakeWireOffset;
use occt_offset::JoinType;
use occt_testkit::golden;
use occt_topo::top_exp::map_shapes_and_ancestors;
use occt_topo::top_tools::IndexedDataMapOfShape;
use occt_topo::{brep_tools, topods, Edge, Explorer, Face, ShapeEnum, Vertex, Wire};

mod common;
use common::{distance, fault, fault_open, fault_shape, sample};

/// A circle as one edge, against the clock or with it.
fn circle(r: f64, x: f64, y: f64, direct: bool) -> Wire {
    let z = Dir::new(0.0, 0.0, if direct { 1.0 } else { -1.0 }).unwrap();
    let ax = Ax2::new(Pnt::new(x, y, 0.0), z, Dir::new(1.0, 0.0, 0.0).unwrap()).unwrap();
    let c = MakeEdge::circle(&Circ::new(ax, r).unwrap());
    let e = MakeEdge::curve(&c).unwrap().edge().unwrap().clone();
    MakeWire::from_edges(&[e]).unwrap().wire().unwrap().clone()
}

/// A regular polygon.
fn ngon(n: i32, r: f64, x: f64, y: f64, turn: f64) -> Wire {
    let v: Vec<Vertex> = (0..n)
        .map(|i| {
            let a = turn + std::f64::consts::TAU * f64::from(i) / f64::from(n);
            MakeVertex::new(&Pnt::new(x + r * a.cos(), y + r * a.sin(), 0.0))
        })
        .collect();
    let n = v.len();
    let e: Vec<Edge> = (0..n).map(|i| MakeEdge::from_vertices(&v[i], &v[(i + 1) % n]).unwrap().edge().unwrap().clone()).collect();
    MakeWire::from_edges(&e).unwrap().wire().unwrap().clone()
}

/// A face in the plane z = 0: the first wire is the border, the others are holes.
fn face(outer: &Wire, holes: &[Wire]) -> Face {
    let pln = Pln::from_pnt_dir(Pnt::new(0.0, 0.0, 0.0), Dir::new(0.0, 0.0, 1.0).unwrap());
    let mut m = MakeFace::surface_wire(&plane(&pln), outer, true).unwrap();
    for h in holes {
        m.add(h).unwrap();
    }
    m.face_result().unwrap().clone()
}

/// Holes turned so that the face lies on their left.
fn hole(w: Wire) -> Wire {
    topods::wire(&w.reversed()).unwrap()
}

#[test]
fn faces_with_round_holes() {
    let only = std::env::var("CASE").ok();
    let sq = |r: f64| ngon(4, r, 0.0, 0.0, std::f64::consts::FRAC_PI_4);
    let cases: Vec<(&str, Face, Vec<f64>)> = vec![
        ("circle", face(&circle(7.0, 1.0, 2.0, true), &[]), vec![1.0, -1.0, -6.0]),
        ("clockwise circle", face(&hole(circle(7.0, 1.0, 2.0, false)), &[]), vec![1.0, -1.0]),
        ("ring", face(&circle(10.0, 0.0, 0.0, true), &[hole(circle(4.0, 0.0, 0.0, true))]), vec![1.0, -1.0]),
        ("ring, clockwise hole", face(&circle(10.0, 0.0, 0.0, true), &[circle(4.0, 0.0, 0.0, false)]), vec![1.0, -1.0]),
        ("ring, off centre", face(&circle(10.0, 0.0, 0.0, true), &[hole(circle(3.0, 4.0, 1.0, true))]), vec![1.0, -1.0, -1.4, -1.5, -2.5]),
        ("ring, near centre", face(&circle(10.0, 0.0, 0.0, true), &[hole(circle(3.0, 0.1, 0.0, true))]), vec![1.0, -1.0, -3.47, -3.52]),
        ("plate with four holes", face(&sq(30.0), &[(1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)].map(|(x, y)| hole(circle(3.0, 14.0 * x, 14.0 * y, true)))), vec![1.0, -1.0, -3.0]),
        ("plate with a hole", face(&sq(30.0), &[hole(circle(3.0, 14.0, 14.0, true))]), vec![1.0, -1.0, -3.0, -4.0]),
        ("plate with a hole at a side", face(&sq(30.0), &[hole(circle(3.0, 14.0, 1.0, true))]), vec![1.0, -1.0, -3.0, -4.0]),
        ("circle with a hole at the rim", face(&circle(30.0, 0.0, 0.0, true), &[hole(circle(4.0, 20.0, 0.0, true))]), vec![1.0, -2.9, -3.5]),
        ("circle with two merging holes", face(&circle(30.0, 0.0, 0.0, true), &[hole(circle(4.0, 5.0, 3.0, true)), hole(circle(5.0, -9.0, 5.0, true))]), vec![1.0, -2.0, -3.0, -5.0]),
        ("plate with two holes", face(&sq(30.0), &[hole(circle(3.0, 14.0, 14.0, true)), hole(circle(3.0, -14.0, -14.0, true))]), vec![1.0, -1.0, -3.0, -4.0]),
        ("plate with two holes 2", face(&sq(30.0), &[hole(circle(3.0, 14.0, 14.0, true)), hole(circle(3.0, -14.0, 14.0, true))]), vec![1.0, -1.0, -3.0, -4.0]),
        ("plate with two holes 3", face(&sq(30.0), &[hole(circle(3.0, 14.0, 13.0, true)), hole(circle(3.0, -15.0, 14.0, true))]), vec![1.0, -1.0, -3.0, -4.0]),
        ("plate with two holes 4", face(&sq(30.0), &[hole(circle(3.0, 14.0, 13.0, true)), hole(circle(3.0, -15.0, 3.0, true))]), vec![1.0, -1.0, -3.0, -4.0]),
        ("plate with two square holes", face(&sq(30.0), &[hole(ngon(4, 4.0, 14.0, 13.0, 0.1)), hole(ngon(4, 4.0, -15.0, 13.0, 0.3))]), vec![1.0, -1.0, -3.0, -4.0]),
        ("flange", face(&circle(30.0, 0.0, 0.0, true), &[(0.0, 0.0), (20.0, 0.0), (0.0, 20.0), (-20.0, 0.0), (0.0, -20.0)].map(|(x, y)| hole(circle(4.0, x, y, true)))), vec![1.0, -1.0, -2.9, -3.5]),
        ("circle with two holes", face(&circle(30.0, 0.0, 0.0, true), &[hole(circle(4.0, 12.0, 3.0, true)), hole(circle(5.0, -9.0, 5.0, true))]), vec![1.0, -1.0, -5.0]),
        ("square with two square holes", face(&sq(30.0), &[hole(ngon(4, 5.0, 9.0, 2.0, 0.1)), hole(ngon(4, 6.0, -9.0, -1.0, 0.3))]), vec![1.0, -1.0, -5.0]),
        ("circle with a hexagon", face(&circle(20.0, 0.0, 0.0, true), &[hole(ngon(6, 8.0, 0.0, 0.0, 0.0))]), vec![1.0, -1.0, -7.0]),
    ];
    let mut bad = Vec::new();
    for (name, f, ds) in &cases {
        if only.as_ref().is_some_and(|o| o != name) {
            continue;
        }
        if std::env::var_os("SAVE").is_some() {
            std::fs::write(std::env::temp_dir().join(format!("{}.brep", name.replace([' ', ','], ""))), occt_shapediff::brep_write::write(f)).unwrap();
        }
        for &d in ds {
            if let Some(e) = fault(f, d, 1e-3) {
                bad.push(format!("{name} {d}: {e}"));
            }
        }
    }
    assert!(bad.is_empty(), "{}", bad.join("\n"));
}

/// A closed polygon through the points.
fn polygon(p: &[(f64, f64)]) -> Wire {
    let v: Vec<Vertex> = p.iter().map(|p| MakeVertex::new(&Pnt::new(p.0, p.1, 0.0))).collect();
    let n = v.len();
    let e: Vec<Edge> = (0..n).map(|i| MakeEdge::from_vertices(&v[i], &v[(i + 1) % n]).unwrap().edge().unwrap().clone()).collect();
    MakeWire::from_edges(&e).unwrap().wire().unwrap().clone()
}

/// How many edges end in each vertex of the parallel, and how many wires it has.
fn wires_and_ends(f: &Face, d: f64) -> (usize, Vec<usize>) {
    let mut m = MakeWireOffset::from_face(f, JoinType::Arc, false);
    m.perform(d, 0.0).unwrap();
    assert!(m.is_done(), "{:?}", m.error());
    let mut ends = Vec::new();
    for w in Explorer::find(m.shape(), ShapeEnum::Wire) {
        let mut map = IndexedDataMapOfShape::new();
        map_shapes_and_ancestors(&w, ShapeEnum::Vertex, ShapeEnum::Edge, &mut map);
        ends.extend(map.values().iter().map(Vec::len));
    }
    (Explorer::find(m.shape(), ShapeEnum::Wire).count(), ends)
}

/// Distances at which parallels touch: no wire goes through a point twice, and nothing is left of a wall that is twice
/// as thick as the distance.
#[test]
fn parallels_that_touch() {
    let rect = |x: f64, y: f64, w: f64, h: f64| polygon(&[(x, y), (x + w, y), (x + w, y + h), (x, y + h)]);
    let border = rect(0.0, 0.0, 40.0, 13.0);
    let bores = [hole(circle(4.0, 10.0, 6.5, true)), hole(circle(4.0, 22.0, 6.5, true))];
    let l_shape = polygon(&[(0.0, 0.0), (40.0, 0.0), (40.0, 6.0), (10.0, 6.0), (6.0, 10.0), (6.0, 30.0), (0.0, 30.0)]);
    let cases = [
        // The parallels of the bores touch each other, those of the sides cut them: a gusset between the bores becomes
        // two.
        ("two bores", face(&border, &bores), -2.0, 4),
        // The circle touches both sides: the border and the circle stay whole.
        ("a bore at two sides", face(&border, &[hole(circle(2.5, 20.0, 6.5, true))]), -2.0, 2),
        // Only the corner with the bevel is wider.
        ("an angle", face(&l_shape, &[]), -3.0, 1),
        // A gusset is left at each corner, where the parallel of the opening is round.
        ("a frame", face(&border, &[hole(rect(4.0, 4.0, 32.0, 5.0))]), -2.0, 4),
        ("a ring", face(&circle(10.0, 0.0, 0.0, true), &[hole(circle(6.0, 0.0, 0.0, true))]), -2.0, 0),
    ];
    for (name, f, d, wires) in cases {
        // Of a wall that is twice as thick all points have the distance, but nothing is left between them.
        if name.contains("bore") {
            assert_eq!(fault(&f, d, 1e-4), None, "{name}");
        }
        let (n, ends) = wires_and_ends(&f, d);
        assert!(n == wires && ends.iter().all(|e| *e <= 2), "{name}: {n} wires, edges at the vertices {ends:?}");
    }
}

/// A reversed face is the same region.
#[test]
fn a_reversed_face_with_a_hole() {
    let f = face(&circle(20.0, 0.0, 0.0, true), &[hole(ngon(4, 5.0, 12.0, 3.0, 0.2))]);
    let turned = topods::face(&f.reversed()).unwrap();
    for d in [1.0, -1.0, -3.0] {
        assert_eq!(fault(&f, d, 1e-4), None);
        let mut m = MakeWireOffset::from_face(&turned, JoinType::Arc, false);
        m.perform(d, 0.0).unwrap();
        assert_eq!(fault_shape(m.shape(), f.as_shape(), &[d], 1e-4), None, "reversed, {d}");
    }
}

/// A generator of its own keeps the cases the same everywhere.
struct Rng(u64);
impl Rng {
    fn uniform(&mut self, a: f64, b: f64) -> f64 {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        a + (b - a) * ((self.0 >> 11) as f64 / (1u64 << 53) as f64)
    }
}

/// A plate with a few holes that keep a small distance from each other and from the border.
fn random_plate(g: &mut Rng) -> Face {
    let outer = match g.uniform(0.0, 3.0) as i32 {
        0 => circle(20.0, 0.0, 0.0, true),
        1 => ngon(4, 26.0, 0.0, 0.0, g.uniform(0.0, 1.0)),
        _ => ngon(g.uniform(3.0, 9.0) as i32, 24.0, 0.0, 0.0, g.uniform(0.0, 1.0)),
    };
    let mut lines = sample(outer.as_shape(), 200, 1);
    let (mut holes, mut centres) = (Vec::new(), Vec::new());
    let n = g.uniform(1.0, 5.0) as usize;
    for _ in 0..40 {
        let (x, y, r) = (g.uniform(-18.0, 18.0), g.uniform(-18.0, 18.0), g.uniform(1.5, 5.0));
        let w = match g.uniform(0.0, 2.0) as i32 {
            0 => circle(r, x, y, true),
            _ => ngon(g.uniform(3.0, 7.0) as i32, r, x, y, g.uniform(0.0, 1.0)),
        };
        // Inside the border, which is star-shaped about the origin and at least 12 away.
        let p = Pnt::new(x, y, 0.0);
        let in_hole = centres.iter().any(|c: &(f64, f64, f64)| (x - c.0).hypot(y - c.1) < c.2);
        if in_hole || x.hypot(y) > 14.0 || distance(&p, &lines) < r + 0.5 {
            continue;
        }
        centres.push((x, y, r));
        lines.extend(sample(w.as_shape(), 200, 1));
        holes.push(hole(w));
        if holes.len() == n {
            break;
        }
    }
    face(&outer, &holes)
}

/// A line through the points; `bulge` 0 is a segment to the next point, else the height of an arc over half its
/// chord, to the right.
fn outline(p: &[(f64, f64, f64)], closed: bool) -> Wire {
    let v: Vec<Vertex> = p.iter().map(|p| MakeVertex::new(&Pnt::new(p.0, p.1, 0.0))).collect();
    let mut edges = Vec::new();
    let n = if closed { p.len() } else { p.len() - 1 };
    for (i, &(x, y, bulge)) in p.iter().enumerate().take(n) {
        let j = (i + 1) % p.len();
        if bulge == 0.0 {
            edges.push(MakeEdge::from_vertices(&v[i], &v[j]).unwrap().edge().unwrap().clone());
            continue;
        }
        let (dx, dy) = (p[j].0 - x, p[j].1 - y);
        let half = dx.hypot(dy) / 2.0;
        // The centre lies on the left of an arc to the right, at the radius less the height.
        let k = (1.0 / bulge - bulge) / 2.0;
        let (cx, cy) = (x + dx / 2.0 - dy / 2.0 * k, y + dy / 2.0 + dx / 2.0 * k);
        let z = Dir::new(0.0, 0.0, bulge.signum()).unwrap();
        let ax = Ax2::new(Pnt::new(cx, cy, 0.0), z, Dir::new(1.0, 0.0, 0.0).unwrap()).unwrap();
        let c = MakeEdge::circle(&Circ::new(ax, half * (1.0 + bulge * bulge) / (2.0 * bulge.abs())).unwrap());
        edges.push(MakeEdge::curve_vertices(&c, &v[i], &v[j]).unwrap().edge().unwrap().clone());
    }
    MakeWire::from_edges(&edges).unwrap().wire().unwrap().clone()
}

/// Points round the origin, some of them followed by an arc.
fn star(g: &mut Rng, arcs: bool) -> Vec<(f64, f64, f64)> {
    let corners = g.uniform(3.0, 10.0) as usize;
    (0..corners)
        .map(|k| {
            let a = std::f64::consts::TAU * (k as f64 + g.uniform(-0.3, 0.3)) / corners as f64;
            let r = g.uniform(6.0, 20.0);
            let bulge = if arcs && g.uniform(0.0, 1.0) > 0.4 { g.uniform(-0.3, 0.5) } else { 0.0 };
            (r * a.cos(), r * a.sin(), bulge)
        })
        .collect()
}

/// Whether edges cross elsewhere than at their ends.
fn crosses(w: &Wire) -> bool {
    let lines = sample(w.as_shape(), 100, 1);
    let side = |a: &Pnt, b: &Pnt, p: &Pnt| (b.x() - a.x()) * (p.y() - a.y()) - (b.y() - a.y()) * (p.x() - a.x());
    let s: Vec<(Pnt, Pnt)> = lines.iter().flat_map(|l| l.windows(2).map(|w| (w[0].0, w[1].0))).collect();
    s.iter().enumerate().any(|(i, (a, b))| {
        s[..i].iter().any(|(c, d)| {
            let ends = [a.distance(c), a.distance(d), b.distance(c), b.distance(d)];
            ends.iter().all(|e| *e > 1e-6)
                && side(a, b, c) * side(a, b, d) < 0.0
                && side(c, d, a) * side(c, d, b) < 0.0
        })
    })
}

/// Outlines of segments and arcs, closed and open, offset to both sides, far too.
#[test]
fn random_outlines() {
    let count: usize = std::env::var("PLATES").ok().and_then(|n| n.parse().ok()).unwrap_or(20);
    let only: Option<usize> = std::env::var("CASE").ok().and_then(|n| n.parse().ok());
    let mut g = Rng(7);
    let (mut n, mut bad) = (0, Vec::new());
    for i in 0..count {
        let p = star(&mut g, i % 2 == 1);
        let ds = [g.uniform(0.1, 3.0), g.uniform(3.0, 40.0), -g.uniform(0.1, 2.0), -g.uniform(1.0, 6.0)];
        let (closed, open) = (outline(&p, true), outline(&p, false));
        if only.is_some_and(|o| o != i) || crosses(&closed) {
            continue;
        }
        let f = face(&closed, &[]);
        if std::env::var_os("SAVE").is_some() {
            for (n, s) in [("outline", f.as_shape()), ("open", open.as_shape())] {
                std::fs::write(std::env::temp_dir().join(format!("{n}{i}.brep")), occt_shapediff::brep_write::write(s)).unwrap();
            }
        }
        for d in ds {
            // Here OCCT gives a wire too many, and so does the port.
            if i == 109 && d < -4.0 {
                continue;
            }
            n += 2;
            if let Some(e) = fault(&f, d, 1e-3) {
                bad.push(format!("outline {i} {d}: {e}"));
            }
            if let Some(e) = fault_open(&open, d, 1e-3) {
                bad.push(format!("open {i} {d}: {e}"));
            }
        }
    }
    println!("{n} parallels, {} wrong", bad.len());
    assert!(bad.is_empty(), "{}", bad.join("\n"));
}

#[test]
fn random_plates() {
    let count: usize = std::env::var("PLATES").ok().and_then(|n| n.parse().ok()).unwrap_or(20);
    let only: Option<usize> = std::env::var("CASE").ok().and_then(|n| n.parse().ok());
    let mut g = Rng(20261225);
    let (mut n, mut bad) = (0, Vec::new());
    for i in 0..count {
        let f = random_plate(&mut g);
        let ds = [g.uniform(0.1, 1.5), -g.uniform(0.1, 1.0), -g.uniform(0.5, 4.0)];
        if only.is_some_and(|o| o != i) {
            continue;
        }
        if std::env::var_os("SAVE").is_some() {
            std::fs::write(std::env::temp_dir().join(format!("plate{i}.brep")), occt_shapediff::brep_write::write(&f)).unwrap();
        }
        for d in ds {
            n += 1;
            if let Some(e) = fault(&f, d, 1e-3) {
                bad.push(format!("plate {i} {d}: {e}"));
            }
        }
    }
    println!("{n} parallels, {} wrong", bad.len());
    assert!(bad.is_empty(), "{}", bad.join("\n"));
}

/// The faces of the goldens. An edge that bends more than the distance allows may become a chain of segments that keeps
/// to a hundredth of the distance (BRepFill_OffsetWire), and is a little farther off where two of them meet.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn parallels_have_their_distance() {
    let only = std::env::var("CASE").ok();
    let (mut n, mut bad) = (0, Vec::new());
    for (file, brep) in [("offset2d_make", "face"), ("offset2d_wire", "brep")] {
        for c in golden(file) {
            let name = c["name"].as_str().unwrap();
            // Open wires, wires that run the wrong way for a face, faces outside the plane z = 0, wires that cross.
            let other = ["open", "turned", "placed", "reversed", "cw", "same-sense", "hole15"];
            if only.as_ref().is_some_and(|o| o != name) || other.iter().any(|o| name.contains(o)) {
                continue;
            }
            let ds: Vec<f64> = match c["d"].as_array() {
                Some(d) => d.iter().map(|d| -d.as_f64().unwrap()).collect(),
                None => {
                    let r = c["r"].as_array().unwrap().iter();
                    r.filter(|r| r["kind"] == 0 && r["join"] == 0).map(|r| r["d"].as_f64().unwrap()).collect()
                }
            };
            let curved = ["ellipse", "ell", "spline", "bezier"].iter().any(|o| name.contains(o));
            for d in ds {
                n += 1;
                let f = topods::face(&brep_tools::read(c[brep].as_str().unwrap()).unwrap().shape).unwrap();
                if let Some(e) = fault(&f, d, 1e-3 + if curved { 0.02 * d.abs() } else { 0.0 }) {
                    bad.push(format!("{name} {d}: {e}"));
                }
            }
        }
    }
    println!("{n} parallels, {} wrong", bad.len());
    for b in &bad {
        println!("{b}");
    }
    assert!(n > 0 && bad.is_empty());
}
