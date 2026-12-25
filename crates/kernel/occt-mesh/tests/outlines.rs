// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Plane faces inside of random outlines with straight sides that do not cross, some of them with holes. The triangles
//! cover the face once: they have its area, there are as many as Euler's formula says, and all turn the same way.

use occt_brepbuilder::{make_face, MakeFace, MakePolygon};
use occt_gp::{Ax3, Pln, Pnt};
use occt_mesh::{IncrementalMesh, Parameters};
use occt_topo::{brep::tool as bt, Face};

struct Random(u64);

impl Random {
    fn uniform(&mut self, from: f64, to: f64) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        from + (to - from) * ((self.0 >> 11) as f64 / (1u64 << 53) as f64)
    }
}

/// Corners round a centre, each at an angle of its own and at any distance: long thin spikes beside each other.
fn star(r: &mut Random) -> Vec<Pnt> {
    let n = r.uniform(5.0, 150.0) as usize;
    let least = r.uniform(0.05, 0.9);
    let power = r.uniform(0.5, 3.0);
    let step = 2.0 * std::f64::consts::PI / n as f64;
    let turn = r.uniform(0.0, step);
    (0..n)
        .map(|i| {
            let angle = turn + step * (i as f64 + r.uniform(-0.45, 0.45));
            let radius = 2.0 * (least + (1.0 - least) * r.uniform(0.0, 1.0).powf(power));
            Pnt::new(radius * angle.cos(), radius * angle.sin(), 0.0)
        })
        .collect()
}

/// Teeth beside each other that all lean to one side: long rows of sides close to each other.
fn comb(r: &mut Random) -> Vec<Pnt> {
    let teeth = r.uniform(2.0, 40.0) as usize;
    let lean = r.uniform(-3.0, 3.0);
    let mut points = Vec::new();
    for i in 0..teeth {
        let x = i as f64;
        for at in [0.0, 0.5] {
            let y = if at == 0.0 { r.uniform(3.0, 9.0) } else { r.uniform(0.2, 2.5) };
            points.push(Pnt::new(x + at + r.uniform(0.0, 0.4) + lean * y, y, 0.0));
        }
    }
    points.push(Pnt::new(teeth as f64 - 1.0, 0.0, 0.0));
    points.push(Pnt::new(0.0, 0.0, 0.0));
    points.reverse();
    points
}

fn area(points: &[Pnt]) -> f64 {
    let next = points.iter().cycle().skip(1);
    points.iter().zip(next).map(|(a, b)| (a.x() * b.y() - b.x() * a.y()) / 2.0).sum()
}

/// A plate with a star in each of its fields, each a hole. The outline is the first row.
fn plate(r: &mut Random) -> Vec<Vec<Pnt>> {
    let (nx, ny) = (r.uniform(1.0, 5.0).floor(), r.uniform(1.0, 5.0).floor());
    let corner = |x, y| Pnt::new(x, y, 0.0);
    let mut rows = vec![vec![corner(0.0, 0.0), corner(4.01 * nx, 0.0), corner(4.01 * nx, 4.01 * ny), corner(0.0, 4.01 * ny)]];
    for k in 0..(nx * ny) as usize {
        let (x, y) = (k % nx as usize, k / nx as usize);
        let hole = star(r).into_iter().map(|p| corner(p.x() + 2.005 + 4.01 * x as f64, p.y() + 2.005 + 4.01 * y as f64));
        rows.push(hole.rev().collect());
    }
    rows
}

fn face(rows: &[Vec<Pnt>]) -> Face {
    let mut wires = rows.iter().map(|points| MakePolygon::from_points(points, true).unwrap().wire().unwrap().clone());
    let plane = make_face::plane(&Pln::new(Ax3::default()));
    let mut f = MakeFace::surface_wire(&plane, &wires.next().unwrap(), true).unwrap();
    wires.for_each(|w| f.add(&w).unwrap());
    f.face_result().unwrap().clone()
}

/// What is wrong with the mesh of the face.
fn fault(rows: &[Vec<Pnt>]) -> Option<String> {
    let f = face(rows);
    let mesh = IncrementalMesh::perform(&f, Parameters { deflection: 0.01, in_parallel: false, ..Parameters::default() }).unwrap();
    let Some(t) = bt::triangulation(&f).0 else { return Some("no triangles".into()) };
    let t = t.read();
    let double = |[a, b, c]: [usize; 3]| {
        let [a, b, c] = [a, b, c].map(|n| t.nodes[n - 1]);
        (b.x() - a.x()) * (c.y() - a.y()) - (c.x() - a.x()) * (b.y() - a.y())
    };
    let areas: Vec<f64> = t.triangles.iter().map(|&t| double(t) / 2.0).collect();
    let corners: usize = rows.iter().map(Vec::len).sum();
    let (sum, right) = (areas.iter().sum::<f64>().abs(), rows.iter().map(|points| area(points)).sum::<f64>().abs());
    let turned = areas.iter().filter(|&&a| a > 0.0).count();
    let is_right = mesh.status_flags() == 0
        && areas.len() == corners + 2 * (rows.len() - 1) - 2
        && (sum - right).abs() < 1e-9 * right
        && (turned == 0 || turned == areas.len());
    (!is_right).then(|| {
        let (status, n, holes) = (mesh.status_flags(), areas.len(), rows.len() - 1);
        format!("{corners} corners, {holes} holes: status {status}, {n} triangles, {turned} turned, area {sum} for {right}")
    })
}

/// OUTLINES is the number of them, AS_OCCT leaves out what DEPARTURES.md lists: then half of them are wrong.
#[test]
fn triangles_cover_an_outline_once() {
    if std::env::var_os("AS_OCCT").is_some() {
        occt_mesh::AS_OCCT.store(true, std::sync::atomic::Ordering::Relaxed);
    }
    let n: usize = std::env::var("OUTLINES").ok().and_then(|n| n.parse().ok()).unwrap_or(300);
    let mut r = Random(20261225);
    let mut bad = Vec::new();
    for i in 0..n {
        let (kind, rows) = match i % 3 {
            0 => ("star", vec![star(&mut r)]),
            1 => ("comb", vec![comb(&mut r)]),
            _ => ("plate", plate(&mut r)),
        };
        if let Some(f) = fault(&rows) {
            bad.push(format!("{kind} {i}, {f}"));
        }
    }
    assert!(bad.is_empty(), "{} of {n} are wrong:\n{}", bad.len(), bad.join("\n"));
}
