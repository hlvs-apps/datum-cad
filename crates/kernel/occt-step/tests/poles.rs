// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Faces whose borders pass a pole, where a turned surface meets its axis: which points are inside after writing and reading
//! is known from the formulas of the bodies, not from OCCT, which reads many of these as the other part of the surface.

use occt_bop::{BooleanOperation, Operation};
use occt_brepbuilder2::modifier::nurbs_convert::gtransform;
use occt_classify::brep_class3d::SolidClassifier;
use occt_geom::{Circle, Curve};
use occt_gp::{Ax1, Ax2, Dir, GTrsf, Pnt, Trsf, Vec3};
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

/// A body about the z axis that reaches from it to `size`, more or less.
#[derive(Clone, Copy, Debug)]
enum Turned {
    Ball,
    /// A ball that is twice as wide along y as it is high. Its surface is a spline.
    Egg,
    /// With its tip at the top or, if turned round, at the bottom.
    Cone { up: bool },
    /// A circle, `away` from the axis, turned about it. Its surface goes on behind the axis.
    Lens { away: f64 },
}

impl Turned {
    fn shape(self, size: f64) -> Shape {
        let mut made = match self {
            Turned::Ball => MakeOneAxis::sphere(size),
            Turned::Egg => {
                let mut wider = GTrsf::new();
                wider.set_value(2, 2, 2.).unwrap();
                return gtransform(&Turned::Ball.shape(0.5 * size), &wider).unwrap();
            }
            Turned::Cone { up } => {
                let (low, high) = if up { (size, 0.) } else { (0., size) };
                let cone = MakeOneAxis::cone(low, high, 2. * size).unwrap().solid().unwrap().into_shape();
                return cone.moved(&Location::new(&Trsf::translation(&Vec3::new(0., 0., -size))));
            }
            Turned::Lens { away } => {
                let (side, x) = (Dir::new(0., -1., 0.).unwrap(), Dir::new(1., 0., 0.).unwrap());
                let circle = Circle::new(Ax2::new(Pnt::new(away * size, 0., 0.), side, x).unwrap(), size).unwrap();
                let at_axis = (-away).acos();
                MakeOneAxis::revolution(None, Curve::Circle(circle).into(), Some((-at_axis, at_axis)), None).unwrap()
            }
        };
        made.solid().unwrap().into_shape()
    }

    fn depth(self, size: f64, [x, y, z]: [f64; 3]) -> f64 {
        let r = x.hypot(y);
        match self {
            Turned::Ball => size - r.hypot(z),
            // At least so deep.
            Turned::Egg => 0.5 * size - x.hypot(0.5 * y).hypot(z),
            Turned::Cone { up } => {
                let to_tip = if up { size - z } else { size + z };
                (0.5 * to_tip - r).min(2. * size - to_tip)
            }
            Turned::Lens { away } => size - (r - away * size).hypot(z),
        }
    }
}

fn read_again(kind: Turned, nb: usize) {
    let (mut g, mut bodies) = (Rng(1), 0);
    for case in 0..nb {
        let size = g.between(4., 12.);
        let tool = Tool::random(&mut g, size);
        let operation = [Operation::Cut, Operation::Common, Operation::Fuse][case % 3];
        let mut o = BooleanOperation::new();
        o.set_operation(operation);
        o.set_arguments(vec![kind.shape(size)]);
        o.set_tools(vec![tool.shape()]);
        o.build();
        // One body stays whole.
        let whole = kind.shape(size);
        let body = if case == 0 { &whole } else { o.shape() };
        let depth = |p: [f64; 3]| {
            let (a, b) = (kind.depth(size, p), tool.depth(p));
            match operation {
                _ if case == 0 => a,
                Operation::Cut => a.min(-b),
                Operation::Common => a.min(b),
                _ => a.max(b),
            }
        };
        let points: Vec<_> = (0..40)
            .map(|_| [0; 3].map(|_| g.between(-1.3 * size, 1.3 * size)))
            .filter(|p| depth(*p).abs() > 0.02)
            .map(|p| (p, depth(p) > 0.))
            .collect();
        // What the boolean operation has wrong says nothing about reading.
        if o.has_errors() || solids(body).is_empty() || wrong(body, &points) > 0 {
            continue;
        }
        bodies += 1;
        let text = write_step(body, "body.stp").unwrap();
        let back = import_step("body.stp", text, &mut |s, _| Ok(s.clone())).unwrap();
        assert_eq!(wrong(&back, &points), 0, "{kind:?} {case}");
    }
    assert!(3 * bodies > 2 * nb, "{bodies}");
}

#[test]
fn balls() {
    read_again(Turned::Ball, 34);
}

#[test]
fn eggs() {
    read_again(Turned::Egg, 34);
}

#[test]
fn cones() {
    read_again(Turned::Cone { up: true }, 12);
    read_again(Turned::Cone { up: false }, 12);
}

#[test]
fn lenses() {
    read_again(Turned::Lens { away: 0.4 }, 12);
    read_again(Turned::Lens { away: -0.4 }, 12);
    read_again(Turned::Lens { away: 0. }, 3);
}

/// A STEP file of a ball of radius 5 that arcs divide into two faces, as programs write it that know no seam and no edges
/// without length: only corners, circles and which way round they go. Nothing says that a pole is on the border.
struct Divided {
    data: String,
    edges: Vec<usize>,
}

const RADIUS: f64 = 5.;

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

fn unit(a: [f64; 3]) -> [f64; 3] {
    let l = a.iter().map(|x| x * x).sum::<f64>().sqrt();
    a.map(|x| x / l)
}

impl Divided {
    fn add(&mut self, entity: String) -> usize {
        let n = 100 + self.data.matches(';').count();
        self.data += &format!("#{n}={entity};\n");
        n
    }

    fn point(&mut self, p: [f64; 3]) -> usize {
        self.add(format!("CARTESIAN_POINT('',({:?},{:?},{:?}))", p[0], p[1], p[2]))
    }

    fn vertex(&mut self, p: [f64; 3]) -> usize {
        let p = self.point(p);
        self.add(format!("VERTEX_POINT('',#{p})"))
    }

    /// A circle about `axis` that begins on the side of `x`.
    fn circle(&mut self, centre: [f64; 3], axis: [f64; 3], x: [f64; 3], radius: f64) -> usize {
        let centre = self.point(centre);
        let [axis, x] = [axis, x].map(|d| self.add(format!("DIRECTION('',({:?},{:?},{:?}))", d[0], d[1], d[2])));
        let place = self.add(format!("AXIS2_PLACEMENT_3D('',#{centre},#{axis},#{x})"));
        self.add(format!("CIRCLE('',#{place},{radius:?})"))
    }

    fn edge(&mut self, from: usize, to: usize, circle: usize) {
        let edge = self.add(format!("EDGE_CURVE('',#{from},#{to},#{circle},.T.)"));
        self.edges.push(edge);
    }

    /// Along arcs of great circles from corner to corner. Between opposite ones the arc goes through the point in `over`.
    fn polygon(corners: &[[f64; 3]], over: &[[f64; 3]]) -> Self {
        let mut d = Self { data: String::new(), edges: Vec::new() };
        let vertices: Vec<usize> = corners.iter().map(|c| d.vertex(c.map(|x| RADIUS * x))).collect();
        for (i, &a) in corners.iter().enumerate() {
            let next = (i + 1) % corners.len();
            let b = corners[next];
            let is_opposite = a.iter().zip(b).all(|(a, b)| (a + b).abs() < 1e-12);
            let circle = d.circle([0.; 3], unit(cross(a, if is_opposite { over[i] } else { b })), a, RADIUS);
            d.edge(vertices[i], vertices[next], circle);
        }
        d
    }

    /// Along the circle where a plane cuts the ball. It begins on the side of `start`.
    fn plane(axis: [f64; 3], height: f64, start: [f64; 3]) -> Self {
        let mut d = Self { data: String::new(), edges: Vec::new() };
        let up: f64 = axis.iter().zip(start).map(|(a, s)| a * s).sum();
        let x = unit([0, 1, 2].map(|i| start[i] - up * axis[i]));
        let radius = (RADIUS * RADIUS - height * height).sqrt();
        let vertex = d.vertex([0, 1, 2].map(|i| height * axis[i] + radius * x[i]));
        let circle = d.circle(axis.map(|a| height * a), axis, x, radius);
        d.edge(vertex, vertex, circle);
        d
    }

    fn step(mut self) -> Vec<u8> {
        let edges = self.edges.clone();
        let mut face = |list: Vec<usize>, along: &str| {
            let list: Vec<String> = list.iter().map(|e| self.add(format!("ORIENTED_EDGE('',*,*,#{e},{along})"))).map(|e| format!("#{e}")).collect();
            let outline = self.add(format!("EDGE_LOOP('',({}))", list.join(",")));
            let bound = self.add(format!("FACE_BOUND('',#{outline},.T.)"));
            self.add(format!("ADVANCED_FACE('',(#{bound}),#8,.T.)"))
        };
        let (one, other) = (face(edges.clone(), ".T."), face(edges.into_iter().rev().collect(), ".F."));
        let shell = self.add(format!("CLOSED_SHELL('',(#{one},#{other}))"));
        let solid = self.add(format!("MANIFOLD_SOLID_BREP('',#{shell})"));
        let shape = self.add(format!("ADVANCED_BREP_SHAPE_REPRESENTATION('',(#7,#{solid}),#3)"));
        let begin = "ISO-10303-21;HEADER;FILE_DESCRIPTION((''),'2;1');FILE_NAME('','',(''),(''),'','','');\
            FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));ENDSEC;DATA;#1=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.));\
            #2=(NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.));#3=(GEOMETRIC_REPRESENTATION_CONTEXT(3) \
            GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2)) REPRESENTATION_CONTEXT('',''));#4=CARTESIAN_POINT('',(0.,0.,0.));\
            #5=DIRECTION('',(0.,0.,1.));#6=DIRECTION('',(1.,0.,0.));#7=AXIS2_PLACEMENT_3D('',#4,#5,#6);\
            #8=SPHERICAL_SURFACE('',#7,5.);#16=APPLICATION_CONTEXT('');#17=PRODUCT_CONTEXT('',#16,'mechanical');\
            #18=PRODUCT('p','p','',(#17));#19=PRODUCT_DEFINITION_FORMATION('','',#18);\
            #20=PRODUCT_DEFINITION_CONTEXT('part definition',#16,'design');#30=PRODUCT_DEFINITION_SHAPE('','',#31);\
            #31=PRODUCT_DEFINITION('','',#19,#20);";
        let data = self.data;
        format!("{begin}#32=SHAPE_DEFINITION_REPRESENTATION(#30,#{shape});{data}ENDSEC;END-ISO-10303-21;").into_bytes()
    }
}

/// Both faces together are the ball again. OCCT reads as nothing a ball that is divided from a pole to two corners, or along a
/// circle through a pole.
#[test]
fn balls_without_seams() {
    let on_ball = |u: f64, v: f64| [v.cos() * u.cos(), v.cos() * u.sin(), v.sin()];
    let (north, south) = ([0., 0., 1.], [0., 0., -1.]);
    let mut g = Rng(1);
    for case in 0..12 {
        // On the seam of the surface, too.
        let u = g.one_of(&[0., 1., 1.]) * g.between(0., 6.);
        let end = u + g.between(0.3, 3.);
        let v = [0; 3].map(|_| g.between(-1., 1.));
        let pole = [north, south][case % 2];
        let tilt = g.between(0.2, 1.3);
        let (axis, height) = (unit([tilt.sin() * u.cos(), tilt.sin() * u.sin(), tilt.cos()]), RADIUS * tilt.cos());
        let free = g.between(-4.5, 4.5);
        let all = [
            ("a corner at a pole", Divided::polygon(&[pole, on_ball(u, v[0]), on_ball(end, v[0])], &[])),
            ("four corners", Divided::polygon(&[pole, on_ball(u, v[0]), on_ball(u + 0.7, v[1]), on_ball(u + 1.4, v[2])], &[])),
            ("from pole to pole", Divided::polygon(&[north, south], &[on_ball(u, 0.), on_ball(end, 0.)])),
            ("round a pole", Divided::polygon(&[0., 2., 4.].map(|k| on_ball(u + k, 0.6 + 0.4 * v[0])), &[])),
            ("beside the poles", Divided::polygon(&[on_ball(u, v[0]), on_ball(u + 0.8, v[0] - 0.3), on_ball(u + 0.4, v[0] + 0.5)], &[])),
            ("a circle that begins at a pole", Divided::plane(axis, height, north)),
            ("a circle through a pole", Divided::plane(axis, height, [0.1, -0.2, -1.])),
            ("a circle", Divided::plane(axis, free, [1., 2., 3.])),
        ];
        for (name, divided) in all {
            let text = divided.step();
            let ball = import_step("ball.stp", text, &mut |s, _| Ok(s.clone())).unwrap();
            let volume = occt_gprop::volume_properties(&ball, false, false).unwrap().mass();
            // The outlines on the surface are splines through points of the circles.
            let right = 4. / 3. * std::f64::consts::PI * RADIUS.powi(3);
            assert!((volume / right - 1.).abs() < 1e-3, "{name}, {case}: {volume} for {right}");
            assert!(occt_check::Analyzer::new(&ball, true).unwrap().is_valid(&ball).unwrap(), "{name}, {case}");
        }
    }
}
