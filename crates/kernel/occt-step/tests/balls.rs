// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Balls whose borders pass their poles: which points are inside after writing and reading is known from the formulas of the
//! bodies, not from OCCT, which reads many of these as the other part of the ball.

use occt_bop::{BooleanOperation, Operation};
use occt_classify::brep_class3d::SolidClassifier;
use occt_gp::{Ax1, Dir, Pnt, Trsf, Vec3};
use occt_prim::api::{MakeBox, MakeOneAxis};
use occt_step::for_datum::{import_step, write_step};
use occt_topo::top_exp::Explorer;
use occt_topo::{Location, Shape, ShapeEnum, State};

struct Rng(u64);

impl Rng {
    /// Between 0 and 1.
    fn next(&mut self) -> f64 {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        (self.0 >> 33) as f64 / (1u64 << 31) as f64
    }

    fn between(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * self.next()
    }

    fn one_of(&mut self, all: &[f64]) -> f64 {
        all[(self.next() * all.len() as f64) as usize]
    }
}

/// A box with a corner at `at` that is turned about the z axis, or a cylinder that stands on `at`.
enum Tool {
    Box { at: [f64; 3], size: [f64; 3], angle: f64 },
    Cylinder { at: [f64; 3], radius: f64, height: f64 },
}

impl Tool {
    /// Many walls go through the axis, and many cylinders touch it.
    fn random(g: &mut Rng, ball: f64) -> Self {
        if g.next() < 0.5 {
            let size = [0; 3].map(|_| g.between(3., 3. * ball));
            let mut wall = |a: f64| g.between(-ball, ball) * g.one_of(&[0., 0., 1.]) - a * g.one_of(&[0., 1.]);
            let (x, y) = (wall(size[0]), wall(size[1]));
            let at = [x, y, g.one_of(&[-size[2] / 2., -1.5 * ball, 0.])];
            return Tool::Box { at, size, angle: g.one_of(&[0., 0.5, 1.]) * g.between(0., 6.) };
        }
        let (radius, height) = (g.between(0.2, 0.8) * ball, g.between(1.2, 3.) * ball);
        let free = g.between(-ball, ball);
        let at = [g.one_of(&[0., radius, free]), g.one_of(&[0., radius, -radius]), g.one_of(&[0., -height / 2.])];
        Tool::Cylinder { at, radius, height }
    }

    fn shape(&self) -> Shape {
        let moved = |s: &Shape, at: &[f64; 3]| s.moved(&Location::new(&Trsf::translation(&Vec3::new(at[0], at[1], at[2]))));
        match self {
            Tool::Box { at, size, angle } => {
                let axis = Ax1::new(Pnt::new(0., 0., 0.), Dir::new(0., 0., 1.).unwrap());
                let body = MakeBox::new(size[0], size[1], size[2]).solid().unwrap().into_shape();
                moved(&body, at).moved(&Location::new(&Trsf::rotation(&axis, *angle)))
            }
            Tool::Cylinder { at, radius, height } => {
                moved(MakeOneAxis::cylinder(*radius, *height).solid().unwrap().as_shape(), at)
            }
        }
    }

    /// How deep a point is inside; below zero it is outside.
    fn depth(&self, [x, y, z]: [f64; 3]) -> f64 {
        match self {
            Tool::Box { at, size, angle } => {
                let p = [x * angle.cos() + y * angle.sin(), y * angle.cos() - x * angle.sin(), z];
                (0..3).map(|i| (p[i] - at[i]).min(at[i] + size[i] - p[i])).fold(f64::MAX, f64::min)
            }
            Tool::Cylinder { at, radius, height } => {
                (radius - (x - at[0]).hypot(y - at[1])).min(z - at[2]).min(at[2] + height - z)
            }
        }
    }
}

fn solids(s: &Shape) -> Vec<Shape> {
    let mut all = Explorer::new(s, ShapeEnum::Solid, ShapeEnum::Shape);
    std::iter::from_fn(|| {
        let next = all.more().then(|| all.current().clone());
        all.next();
        next
    })
    .collect()
}

/// The points that a body has on the wrong side.
fn wrong(s: &Shape, points: &[([f64; 3], bool)]) -> usize {
    let mut all: Vec<_> = solids(s).iter().map(|s| SolidClassifier::new(s).unwrap()).collect();
    let mut inside = |[x, y, z]: [f64; 3]| {
        all.iter_mut().any(|c| {
            c.perform(&Pnt::new(x, y, z), 1e-7).unwrap();
            c.state() == State::In
        })
    };
    points.iter().filter(|(p, right)| inside(*p) != *right).count()
}

#[test]
fn balls_with_a_border_at_the_pole() {
    let (mut g, mut bodies) = (Rng(1), 0);
    for case in 0..36 {
        let ball = g.between(4., 12.);
        let tool = Tool::random(&mut g, ball);
        let operation = [Operation::Cut, Operation::Common, Operation::Fuse][case % 3];
        let mut o = BooleanOperation::new();
        o.set_operation(operation);
        o.set_arguments(vec![MakeOneAxis::sphere(ball).solid().unwrap().into_shape()]);
        o.set_tools(vec![tool.shape()]);
        o.build();
        let depth = |p: [f64; 3]| {
            let (a, b) = (ball - p[0].hypot(p[1]).hypot(p[2]), tool.depth(p));
            match operation {
                Operation::Cut => a.min(-b),
                Operation::Common => a.min(b),
                _ => a.max(b),
            }
        };
        let points: Vec<_> = (0..60)
            .map(|_| [0; 3].map(|_| g.between(-1.3 * ball, 1.3 * ball)))
            .filter(|p| depth(*p).abs() > 0.02)
            .map(|p| (p, depth(p) > 0.))
            .collect();
        // What the boolean operation has wrong says nothing about reading.
        if o.has_errors() || solids(o.shape()).is_empty() || wrong(o.shape(), &points) > 0 {
            continue;
        }
        bodies += 1;
        let text = write_step(o.shape(), "ball.stp").unwrap();
        let back = import_step("ball.stp", text, &mut |s, _| Ok(s.clone())).unwrap();
        assert_eq!(wrong(&back, &points), 0, "case {case}");
    }
    assert!(bodies > 30, "{bodies}");
}
