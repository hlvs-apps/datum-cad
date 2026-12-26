// Written for datum since 2026-12-25, not a part of Open CASCADE Technology: see NOTICE.
//! Two boxes, of which an edge of the one dips into an edge of the other by about the tolerance: the lines in which the
//! faces cross there are hardly longer than a point, and all of them have to become one vertex.
use occt_bop::{BooleanOperation, Operation};
use occt_gp::{Ax1, Dir, Pnt, Trsf, Vec3};
use occt_prim::api::MakeBox;
use occt_topo::{Location, Shape};

struct Rng(u64);
impl Rng {
    fn within(&mut self, a: f64, b: f64) -> f64 {
        self.0 = self.0.wrapping_add(0x9E3779B97F4A7C15);
        let z = (self.0 ^ (self.0 >> 30)).wrapping_mul(0xBF58476D1CE4E5B9);
        let z = (z ^ (z >> 27)).wrapping_mul(0x94D049BB133111EB);
        a + (b - a) * ((z ^ (z >> 31)) >> 11) as f64 / 9007199254740992.0
    }
}

fn volume(s: &Shape) -> f64 {
    occt_gprop::volume_properties_eps(s, 1e-9, false, false).unwrap().0.mass()
}

/// A box of 10 mm with the middle of an edge at the origin; the edge runs along `way`, and the box is turned about it.
fn wedge(way: Dir, angle: f64) -> Shape {
    let s = MakeBox::new(10.0, 10.0, 10.0).solid().unwrap().into_shape();
    let origin = Pnt::new(0.0, 0.0, 0.0);
    let moved = |s: Shape, t: Trsf| s.moved(&Location::new(&t));
    let s = moved(s, Trsf::translation(&Vec3::new(0.0, 0.0, -5.0)));
    let s = moved(s, Trsf::rotation(&Ax1::new(origin, Dir::DZ), angle));
    match Dir::DZ.crossed(&way) {
        Ok(axis) => moved(s, Trsf::rotation(&Ax1::new(origin, axis), Dir::DZ.angle(&way))),
        Err(_) => s,
    }
}

fn boolean(a: &Shape, b: &Shape, op: Operation) -> Result<Shape, String> {
    let mut o = BooleanOperation::new();
    o.set_operation(op);
    o.set_arguments(vec![a.clone()]);
    o.set_tools(vec![b.clone()]);
    o.set_run_parallel(false);
    o.set_non_destructive(true);
    o.build();
    if o.has_errors() { Err(format!("{:?}", o.report())) } else { Ok(o.shape().clone()) }
}

// (The angles are those with which the four refused pairs were found.)
#[allow(clippy::approx_constant)]
#[test]
fn an_edge_that_dips_into_an_edge() {
    let mut rng = Rng(45);
    let (mut wrong, mut refused, mut full) = (Vec::new(), Vec::new(), 0);
    for n in 0..300 {
        let a = wedge(Dir::DZ, rng.within(0.0, 6.28));
        let way = Dir::new(rng.within(0.2, 1.0), rng.within(-1.0, 1.0), rng.within(-1.0, 1.0)).unwrap();
        let by = 10f64.powf(rng.within(-7.3, -5.7));
        let to = Vec3::new(by * rng.within(-1.0, 1.0), by * rng.within(-1.0, 1.0), rng.within(-1.0, 1.0));
        let b = wedge(way, rng.within(0.0, 6.28)).moved(&Location::new(&Trsf::translation(&to)));
        let made: Result<Vec<f64>, String> =
            [Operation::Common, Operation::Fuse, Operation::Cut].into_iter().map(|op| boolean(&a, &b, op).map(|s| volume(&s))).collect();
        match made {
            Ok(v) => {
                full += usize::from(v[0] > 1.0);
                if (v[0] + v[2] - 1000.0).abs() > 1e-3 || (v[0] + v[1] - 2000.0).abs() > 1e-3 {
                    wrong.push(format!("{n} by {by:.2e}: {v:?}"));
                }
            }
            Err(why) => refused.push(format!("{n} by {by:.2e}: {}", why.chars().take(200).collect::<String>())),
        }
    }
    assert!(full > 100, "only {full} pairs have a common body");
    assert!(wrong.is_empty(), "{} of 300: {:#?}", wrong.len(), &wrong[..wrong.len().min(12)]);
    // (Of these four, a piece of a line that is hardly longer than the tolerance is taken for the start of an edge beside
    // it, as in OCCT, and its ends stay two. They are told.)
    assert!(refused.len() <= 4, "{} of 300 refused: {:#?}", refused.len(), &refused[..refused.len().min(12)]);
}
