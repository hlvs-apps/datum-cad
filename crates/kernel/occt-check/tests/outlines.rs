// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Flat faces inside random closed splines: valid when the outline does not cross itself, which is found out by
//! comparing every two chords of a fine polygon, and invalid when it does. As OCCT, the check misses some loops: the
//! coarse polygon it starts from takes them for a strip where the curve runs along itself, and BRepCheck_Wire does not
//! look at those.
use occt_check::{Analyzer, Status};
use occt_geom::geom2d::{BSplineCurve2d, GeomCurve2d, HCurve2d};
use occt_geom::{BSplineCurve, HCurve, HSurface, Plane};
use occt_gp::{Ax3, Pnt, Pnt2d};
use occt_topo::{Builder, Location, Orientation, Shape};
use std::sync::Arc;

struct Rng(u64);
impl Rng {
    fn unit(&mut self) -> f64 {
        self.0 = self.0.wrapping_add(0x9E3779B97F4A7C15);
        let z = (self.0 ^ (self.0 >> 30)).wrapping_mul(0xBF58476D1CE4E5B9);
        let z = (z ^ (z >> 27)).wrapping_mul(0x94D049BB133111EB);
        ((z ^ (z >> 31)) >> 11) as f64 / 9007199254740992.0
    }
    fn around(&mut self, r: f64) -> f64 {
        r * (2.0 * self.unit() - 1.0)
    }
}

fn cross(a: &Pnt2d, b: &Pnt2d, c: &Pnt2d) -> f64 {
    (b.x() - a.x()) * (c.y() - a.y()) - (b.y() - a.y()) * (c.x() - a.x())
}

/// Whether the closed polygon crosses itself, and how far apart its strands are at least where they do not follow
/// each other.
fn crosses(p: &[Pnt2d]) -> (bool, f64) {
    let n = p.len();
    let at = |i: usize| &p[i % n];
    let mut near = f64::MAX;
    for i in 0..n {
        for j in i + 2..n {
            if (i, j) == (0, n - 1) {
                continue;
            }
            let (a, b, c, d) = (at(i), at(i + 1), at(j), at(j + 1));
            if (cross(a, b, c) > 0.0) != (cross(a, b, d) > 0.0) && (cross(c, d, a) > 0.0) != (cross(c, d, b) > 0.0) {
                return (true, 0.0);
            }
            if (j - i).min(n - (j - i)) > 40 {
                near = near.min(a.distance(c));
            }
        }
    }
    (false, near)
}

fn face(poles: &[Pnt2d]) -> (Shape, HCurve2d) {
    let spans = poles.len() - 3;
    let knots: Vec<f64> = (0..=spans).map(|k| k as f64).collect();
    let mults: Vec<i32> = (0..=spans).map(|k| if k == 0 || k == spans { 4 } else { 1 }).collect();
    let flat: Vec<Pnt> = poles.iter().map(|p| Pnt::new(p.x(), p.y(), 0.0)).collect();
    let c3: HCurve = Arc::new(BSplineCurve::new(flat, knots.clone(), mults.clone(), 3, false).unwrap().into());
    let c2: HCurve2d = Arc::new(BSplineCurve2d::new(poles.to_vec(), knots, mults, 3, false).unwrap().into());
    let plane: HSurface = Arc::new(Plane::new(Ax3::default()).into());
    let b = Builder;
    let v = b.make_vertex(&Pnt::new(poles[0].x(), poles[0].y(), 0.0), 1e-7);
    let e = b.make_edge(Some(c3), 1e-7);
    b.add(e.as_shape(), &v.as_shape().oriented(Orientation::Forward)).unwrap();
    b.add(e.as_shape(), &v.as_shape().oriented(Orientation::Reversed)).unwrap();
    b.update_edge_pcurve(&e, Some(c2.clone()), Some(&plane), &Location::default(), 1e-7).unwrap();
    b.range(&e, 0.0, spans as f64, false).unwrap();
    let w = b.make_wire();
    let area: f64 = poles.windows(2).map(|p| p[0].x() * p[1].y() - p[1].x() * p[0].y()).sum();
    let way = if area > 0.0 { Orientation::Forward } else { Orientation::Reversed };
    b.add(w.as_shape(), &e.as_shape().oriented(way)).unwrap();
    w.as_shape().set_closed(true);
    let f = b.make_face(Some(plane), 1e-7);
    b.add(f.as_shape(), w.as_shape()).unwrap();
    (f.as_shape().clone(), c2)
}

#[test]
fn an_outline_is_valid_when_it_does_not_cross_itself() {
    let mut rng = Rng(5);
    let (mut good, mut bad, mut missed) = (0, 0, Vec::new());
    for case in 0..600 {
        let n = 6 + case % 7;
        let wild = case as f64 / 600.0;
        let mut poles: Vec<Pnt2d> = (0..n)
            .map(|i| {
                let w = std::f64::consts::TAU * i as f64 / n as f64 + rng.around(wild);
                let r = 5.0 + rng.around(4.0 * wild);
                Pnt2d::new(r * w.cos(), r * w.sin())
            })
            .collect();
        poles.push(poles[0]);
        let (f, c) = face(&poles);
        let end = (poles.len() - 3) as f64;
        let polygon: Vec<Pnt2d> = (0..1200).map(|i| c.d0(end * i as f64 / 1200.0).unwrap()).collect();
        let (crossed, near) = crosses(&polygon);
        if !crossed && near < 0.02 {
            continue; // the polygon cannot tell
        }
        let a = Analyzer::new(&f, true).unwrap();
        let valid = a.is_valid_shape().unwrap();
        if valid && crossed {
            missed.push(case);
            continue;
        }
        assert_eq!(valid, !crossed, "outline {case}: crosses itself {crossed}, strands {near} apart");
        if crossed {
            bad += 1;
            let wire = a.result_at(2).unwrap().base();
            assert!(wire.contexts().any(|(_, l)| l.contains(&Status::SelfIntersectingWire)), "outline {case}");
        } else {
            good += 1;
        }
    }
    eprintln!("{good} outlines valid, {bad} crossed, {missed:?} crossed and called valid");
    assert!(good > 500 && bad > 60);
    assert_eq!(missed, [321, 400, 417, 436, 460, 498, 526], "OCCT calls these valid");
}
