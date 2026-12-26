//! The nearest place of two bodies against formulas: how far a point is from a ball, a cylinder, a cone, a ring or a
//! block has one, and no kernel is asked for it.

use std::f64::consts::{PI, TAU};
use std::time::Instant;

use occt_brepextrema::nearest::{crossing, nearest, within, within_counted, Body, Crossing, Place};
use occt_gp::{Ax1, Dir, Pnt, Trsf, Vec3};
use occt_prim::api::{MakeBox, MakeOneAxis};
use occt_topo::{Location, Shape};

type V = [f64; 3];

#[derive(Clone, Copy, Debug)]
enum Kind {
    Ball(f64),
    /// Radius, height.
    Cylinder(f64, f64),
    /// The radius below and above, height.
    Cone(f64, f64, f64),
    /// Of the ring, and of its tube.
    Ring(f64, f64),
    /// Its sides.
    Block(V),
}

/// A solid that stands on the plane z = 0 (a block with a corner at the origin, a ball and a ring about it), then moved.
#[derive(Clone, Debug)]
struct Solid {
    kind: Kind,
    place: Trsf,
}

fn length(v: V) -> f64 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}
fn far(p: V, q: V) -> f64 {
    length([p[0] - q[0], p[1] - q[1], p[2] - q[2]])
}
fn at(t: &Trsf, p: V) -> V {
    let [mut x, mut y, mut z] = p;
    t.transforms_coords(&mut x, &mut y, &mut z);
    [x, y, z]
}
fn place(axis: V, angle: f64, by: V) -> Trsf {
    let mut turn = Trsf::default();
    turn.set_rotation(&Ax1::new(Pnt::new(0.0, 0.0, 0.0), Dir::new(axis[0], axis[1], axis[2]).unwrap()), angle);
    Trsf::translation(&Vec3::new(by[0], by[1], by[2])).multiplied(&turn)
}

/// From the point (x, y) to the segment between p and q.
fn to_segment(x: f64, y: f64, p: [f64; 2], q: [f64; 2]) -> f64 {
    let d = [q[0] - p[0], q[1] - p[1]];
    let t = (((x - p[0]) * d[0] + (y - p[1]) * d[1]) / (d[0] * d[0] + d[1] * d[1])).clamp(0.0, 1.0);
    (x - p[0] - t * d[0]).hypot(y - p[1] - t * d[1])
}

impl Solid {
    fn still(kind: Kind) -> Solid {
        Solid { kind, place: Trsf::default() }
    }
    fn shape(&self) -> Shape {
        let s = match self.kind {
            Kind::Ball(r) => MakeOneAxis::sphere(r).solid().unwrap(),
            Kind::Cylinder(r, h) => MakeOneAxis::cylinder(r, h).solid().unwrap(),
            Kind::Cone(r0, r1, h) => MakeOneAxis::cone(r0, r1, h).unwrap().solid().unwrap(),
            Kind::Ring(r, tube) => MakeOneAxis::torus(r, tube).solid().unwrap(),
            Kind::Block([x, y, z]) => MakeBox::new(x, y, z).solid().unwrap(),
        };
        s.into_shape().moved(&Location::new(&self.place))
    }
    /// The distance of `p` from its surface, and whether it is inside.
    fn from(&self, p: V) -> (f64, bool) {
        let [x, y, z] = at(&self.place.inverted().unwrap(), p);
        let r = x.hypot(y);
        let turned = |corners: &[[f64; 2]], inside: bool| {
            (corners.windows(2).map(|w| to_segment(r, z, w[0], w[1])).fold(f64::INFINITY, f64::min), inside)
        };
        match self.kind {
            Kind::Ball(radius) => ((r.hypot(z) - radius).abs(), r.hypot(z) < radius),
            Kind::Cylinder(c, h) => turned(&[[0.0, 0.0], [c, 0.0], [c, h], [0.0, h]], r < c && z > 0.0 && z < h),
            Kind::Cone(c0, c1, h) => {
                let wall = c0 + (c1 - c0) * z / h;
                let outline = [[0.0, 0.0], [c0, 0.0], [c1, h], [0.0, h]];
                turned(&outline[..if c1 > 0.0 { 4 } else { 3 }], r < wall && z > 0.0 && z < h)
            }
            Kind::Ring(c, tube) => {
                let d = (r - c).hypot(z);
                ((d - tube).abs(), d < tube)
            }
            Kind::Block(side) => {
                let out = [0, 1, 2].map(|i| (-[x, y, z][i]).max([x, y, z][i] - side[i]));
                let deep = out[0].max(out[1]).max(out[2]);
                if deep < 0.0 { (-deep, true) } else { (length(out.map(|d| d.max(0.0))), false) }
            }
        }
    }
    /// Points of its surface, close to each other.
    fn points(&self, fine: usize) -> Vec<V> {
        let mut all = Vec::new();
        let step = |k: usize| k as f64 / fine as f64;
        let disc = |r: f64, z: f64, a: f64| [r * a.cos(), r * a.sin(), z];
        for i in 0..=fine {
            for j in 0..=fine {
                let (s, a) = (step(i), step(j) * TAU);
                match self.kind {
                    Kind::Ball(r) => all.push(disc(r * (PI * s).sin(), r * (PI * s).cos(), a)),
                    Kind::Ring(r, tube) => all.push(disc(r + tube * (TAU * s).cos(), tube * (TAU * s).sin(), a)),
                    Kind::Cylinder(r, h) => all.extend([disc(r, h * s, a), disc(r * s, 0.0, a), disc(r * s, h, a)]),
                    Kind::Cone(r0, r1, h) => {
                        all.extend([disc(r0 + (r1 - r0) * s, h * s, a), disc(r0 * s, 0.0, a), disc(r1 * s, h, a)])
                    }
                    Kind::Block([x, y, z]) => {
                        let (s, t) = (step(i), step(j));
                        for e in [0.0, 1.0] {
                            all.extend([[x * e, y * s, z * t], [x * s, y * e, z * t], [x * s, y * t, z * e]]);
                        }
                    }
                }
            }
        }
        all.iter().map(|p| at(&self.place, *p)).collect()
    }
}

/// The same numbers in every run.
struct Random(u64);

impl Random {
    fn next(&mut self) -> f64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        ((z ^ (z >> 31)) >> 11) as f64 / (1u64 << 53) as f64
    }
    fn within(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * self.next()
    }
    fn direction(&mut self) -> V {
        let (z, f) = (self.within(-1.0, 1.0), self.within(0.0, TAU));
        let r = (1.0 - z * z).sqrt();
        [r * f.cos(), r * f.sin(), z]
    }
    fn kind(&mut self) -> Kind {
        match self.within(0.0, 5.0) as usize {
            0 => Kind::Ball(self.within(0.5, 9.0)),
            1 => Kind::Cylinder(self.within(0.5, 8.0), self.within(1.0, 12.0)),
            2 => Kind::Cone(self.within(1.0, 8.0), [0.0, self.within(0.5, 6.0)][usize::from(self.next() < 0.7)], self.within(1.0, 12.0)),
            3 => {
                let r = self.within(2.0, 10.0);
                Kind::Ring(r, r * self.within(0.1, 0.8))
            }
            _ => Kind::Block([self.within(1.0, 9.0), self.within(1.0, 9.0), self.within(1.0, 9.0)]),
        }
    }
    fn solid(&mut self, spread: f64) -> Solid {
        let (kind, axis, angle) = (self.kind(), self.direction(), self.within(0.0, TAU));
        let by = [self.within(-spread, spread), self.within(-spread, spread), self.within(-spread, spread)];
        Solid { kind, place: place(axis, angle, by) }
    }
}

fn measured(a: &Solid, b: &Solid) -> Place {
    let (x, y) = (Body::new(&a.shape()).unwrap(), Body::new(&b.shape()).unwrap());
    nearest(&x, &y, &Trsf::default()).unwrap().expect("a place")
}

fn point(p: Pnt) -> V {
    [p.x(), p.y(), p.z()]
}

/// The place lies on both, and no point of the one is nearer to the other.
fn check(name: &str, a: &Solid, b: &Solid) -> f64 {
    let found = measured(a, b);
    let d = found.distance;
    let [p, q] = found.points.map(point);
    assert!((far(p, q) - d).abs() < 1e-9, "{name}: {d}, but the points are {} apart", far(p, q));
    for (solid, p) in [(a, p), (b, q)] {
        assert!(solid.from(p).0 < 1e-7, "{name}: {p:?} is {} off {solid:?}", solid.from(p).0);
    }
    for (from, to) in [(a, b), (b, a)] {
        for p in from.points(60) {
            let (near, inside) = to.from(p);
            assert!(near >= d - 1.1e-4, "{name}: {d}, but {p:?} is {near} from the other\n{a:?}\n{b:?}");
            // (Two solids of one piece: with a point of the surface inside and one outside they cross.)
            assert!(!inside || d < 1e-9 || from.points(60).iter().all(|p| to.from(*p).1), "{name}: they cross, not {d}\n{a:?}\n{b:?}");
        }
    }
    d
}

/// From rim to rim it is 9.011, and to the flank of the cone 8.925.
#[test]
fn a_post_above_a_cone() {
    let cone = Solid::still(Kind::Cone(6.75, 1.0, 8.0));
    let post = Solid { kind: Kind::Cylinder(4.0, 7.0), place: place([0.0, 0.0, 1.0], 0.0, [8.5, 9.8, 12.2]) };
    let (x, z) = (8.5f64.hypot(9.8) - 4.0 - 6.75, 12.2);
    let right = (x * 8.0 + z * 5.75) / 5.75f64.hypot(8.0);
    assert!((check("a post above a cone", &cone, &post) - right).abs() < 1e-9);
}

#[test]
fn a_ball_beside_anything() {
    let mut r = Random(3);
    for k in 0..400 {
        let body = r.solid(3.0);
        let radius = r.within(0.3, 8.0);
        let way = r.direction();
        let from = r.within(9.0, 40.0);
        let middle = way.map(|c| c * from);
        let (off, inside) = body.from(middle);
        if inside || off < radius {
            continue;
        }
        let ball = Solid { kind: Kind::Ball(radius), place: place(r.direction(), r.within(0.0, TAU), middle) };
        let said = measured(&body, &ball).distance;
        assert!((said - (off - radius)).abs() < 1e-9, "{k}: {said}, not {}\n{body:?}\n{ball:?}", off - radius);
    }
}

#[test]
fn any_two() {
    let mut r = Random(5);
    let (mut apart, mut cross) = (0, 0);
    for k in 0..400 {
        let (a, b) = (r.solid(4.0), r.solid(14.0));
        let d = check(&k.to_string(), &a, &b);
        *(if d > 1e-9 { &mut apart } else { &mut cross }) += 1;
    }
    assert!(apart > 60 && cross > 60, "{apart} apart, {cross} cross");
}

/// Bodies that are as near all along: a pin in its hole, a ball in a ball, rings on one axis.
#[test]
fn as_near_all_along() {
    let up = |z: f64| place([0.0, 0.0, 1.0], 0.0, [0.0, 0.0, z]);
    for play in [1e-3, 2.0, 0.1, 1e-5] {
        for (outer, inner, right) in [
            (Solid::still(Kind::Cylinder(5.0 + play, 20.0)), Solid { kind: Kind::Cylinder(5.0, 14.0), place: up(3.0) }, play),
            (Solid::still(Kind::Ball(5.0 + play)), Solid { kind: Kind::Ball(5.0), place: place([1.0, 2.0, 0.5], 1.0, [0.0; 3]) }, play),
            (Solid::still(Kind::Ring(9.0, 2.0 + play)), Solid { kind: Kind::Ring(9.0, 2.0), place: up(0.0) }, play),
            (Solid::still(Kind::Ring(9.0, 2.0)), Solid { kind: Kind::Ring(9.0, 2.0), place: up(4.0 + play) }, play),
        ] {
            let start = Instant::now();
            let said = measured(&outer, &inner).distance;
            let slow = start.elapsed().as_secs_f64();
            println!("{play} {:?}: {said} in {slow} s", outer.kind);
            assert!((said - right.min(3.0)).abs() < 1e-7 + 1e-6 * play, "{said}, not {right}\n{outer:?}\n{inner:?}");
            assert!(slow < 2.0, "{slow} s\n{outer:?}\n{inner:?}");
        }
    }
}

#[test]
fn within_reach_or_not() {
    let mut r = Random(9);
    for k in 0..300 {
        let (a, b) = (r.solid(4.0), r.solid(14.0));
        let d = measured(&a, &b).distance;
        if d < 1e-9 {
            continue;
        }
        let (x, y) = (Body::new(&a.shape()).unwrap(), Body::new(&b.shape()).unwrap());
        for (reach, want) in [(d * 0.999 - 1e-9, false), (d + 1e-12, true), (d * 1.001 + 1e-9, true), (0.5 * d - 1e-12, false)] {
            let said = within(&x, &y, &Trsf::default(), reach).unwrap();
            assert_eq!(said.is_some(), want, "{k}: {d} apart, asked for {reach}\n{a:?}\n{b:?}");
            assert!(said.is_none_or(|p| p.distance <= reach));
        }
    }
}

/// A plate in a hole that is hardly larger, with their faces in one plane: the edge of the hole lies in the plane of the plate,
/// 0.02 mm beside it all round.
#[test]
fn a_plate_in_its_hole() {
    let up = occt_gp::Ax2::from_pnt_dir(Pnt::new(0.0, 0.0, -2.0), Dir::DZ);
    let hole = MakeOneAxis::cylinder_axes(up, 150.02, 24.0).solid().unwrap().into_shape();
    let block = MakeOneAxis::cylinder(170.0, 20.0).solid().unwrap().into_shape();
    let mut op = occt_bop::BooleanOperation::with_multi(vec![block], vec![hole], occt_bop::Operation::Cut);
    op.build();
    let block = Body::new(op.shape()).unwrap();
    let plate = Body::new(MakeOneAxis::cylinder(150.0, 20.0).solid().unwrap().as_shape()).unwrap();
    assert!((nearest(&plate, &block, &Trsf::default()).unwrap().unwrap().distance - 0.02).abs() < 1e-9);
    for (reach, want) in [(1e-6, false), (0.008, false), (0.022, true)] {
        assert_eq!(within(&plate, &block, &Trsf::default(), reach).unwrap().is_some(), want, "{reach}");
    }
}

/// A cone in one of the same slope, moved aside and along: the play of the walls is known by formula, and it is told at once.
#[test]
fn a_cone_in_its_seat() {
    for (play, by) in [(0.2, 0.0), (0.2, 0.1), (3.0, 0.7), (0.02, 0.005)] {
        // (The wall leans by 3 in 20: over the way between the walls the radius grows by 1 / cos.)
        let cos = 20.0 / 409.0f64.sqrt();
        let outer = Solid::still(Kind::Cone(10.0 + play / cos, 7.0 + play / cos, 20.0)).shape();
        let inner = Solid { kind: Kind::Cone(10.0 - 0.6, 7.0 + 0.6, 12.0), place: place([0.0, 0.0, 1.0], 0.3, [by, 0.0, 4.0]) }.shape();
        let (x, y) = (Body::new(&outer).unwrap(), Body::new(&inner).unwrap());
        let start = Instant::now();
        let d = nearest(&x, &y, &Trsf::default()).unwrap().unwrap().distance;
        let right = (play - by * cos).min(4.0);
        assert!((d - right).abs() < 1e-9, "{d}, not {right}");
        assert!(within(&x, &y, &Trsf::default(), 0.99 * right).unwrap().is_none());
        assert!(start.elapsed().as_secs_f64() < 1.0, "{:?}", start.elapsed());
    }
}

/// A ball in its socket, a ring in its groove, a cone in its seat, out of the middle by half of the play: as near all along but
/// for that.
#[test]
fn out_of_the_middle() {
    for (what, play, outer, inner) in [
        ("ball", 0.02, Kind::Ball(30.02), Kind::Ball(30.0)),
        ("ball", 0.2, Kind::Ball(6.2), Kind::Ball(6.0)),
        ("ring", 0.02, Kind::Ring(15.0, 2.02), Kind::Ring(15.0, 2.0)),
        ("pin", 0.02, Kind::Cylinder(50.02, 80.0), Kind::Cylinder(50.0, 60.0)),
    ] {
        let by = if what == "ring" { [0.0, 0.0, 0.5 * play] } else { [0.5 * play, 0.0, if what == "pin" { 10.0 } else { 0.0 }] };
        let (x, y) = (Solid::still(outer).shape(), Solid { kind: inner, place: place([0.0, 0.0, 1.0], 0.4, by) }.shape());
        let (x, y) = (Body::new(&x).unwrap(), Body::new(&y).unwrap());
        let start = Instant::now();
        let d = nearest(&x, &y, &Trsf::default()).unwrap().unwrap().distance;
        assert!((d - 0.5 * play).abs() < 1e-6, "{what}: {d}");
        let middle = Instant::now();
        assert!(within(&x, &y, &Trsf::default(), 0.4 * play).unwrap().is_none(), "{what}");
        println!("{what} {play}: nearest {:?}, within {:?}", middle - start, middle.elapsed());
        assert!(start.elapsed().as_secs_f64() < 5.0, "{what}: {:?}", start.elapsed());
    }
}

/// Whether a point is in a solid, also one near its wall or in a corner of its box.
#[test]
fn a_point_in_a_solid() {
    let mut r = Random(41);
    let (mut inside, mut told) = (0, 0);
    for k in 0..300 {
        let a = r.solid(4.0);
        let body = Body::new(&a.shape()).unwrap();
        let on = a.points(12);
        for i in 0..40 {
            let p = on[(r.next() * on.len() as f64) as usize];
            let off = if i % 2 == 0 { 3.0 } else { 1e-3 };
            let p = [0, 1, 2].map(|j| p[j] + r.within(-off, off));
            let (near, right) = a.from(p);
            if near < 1e-6 {
                continue;
            }
            let Some(said) = body.holds(p).unwrap() else { continue };
            assert_eq!(said, right, "{k}: {p:?}, {near} from\n{a:?}");
            inside += usize::from(right);
            told += 1;
        }
    }
    assert!(told > 11_900 && inside > 2000, "{told} told, {inside} inside");
}

/// Two that nearly touch, anywhere on them, are told from two that do. (Of long pieces that lie nearly in one plane the
/// search once never saw the end.)
#[test]
fn a_thousandth_apart() {
    let mut r = Random(33);
    let mut told = 0;
    for k in 0..400 {
        let (a, b) = (r.solid(4.0), r.solid(14.0));
        let far = measured(&a, &b);
        let gap = [1e-3, 2e-4][k % 2];
        if far.distance < 2.0 * gap {
            continue;
        }
        let [p, q] = far.points.map(point);
        let way = [0, 1, 2].map(|i| (p[i] - q[i]) * (1.0 - gap / far.distance));
        let near = Solid { place: Trsf::translation(&Vec3::new(way[0], way[1], way[2])).multiplied(&b.place), ..b };
        let d = measured(&a, &near).distance;
        assert!(d <= gap * (1.0 + 1e-6), "{k}: {d}");
        if d < 0.1 * gap {
            continue;
        }
        let (x, y) = (Body::new(&a.shape()).unwrap(), Body::new(&near.shape()).unwrap());
        let mut pairs = 0;
        for (part, want) in [(0.5, false), (0.95, false), (1.05, true)] {
            let (said, count) = within_counted(&x, &y, &Trsf::default(), part * d).unwrap();
            pairs += count;
            assert_eq!(said.is_some(), want, "{k}: {d} apart, asked for {part} of it\n{a:?}\n{near:?}");
        }
        // (The most any of these takes is 0.8 million.)
        assert!(pairs < 2_000_000, "{k}: {pairs} pairs of pieces\n{a:?}\n{near:?}");
        told += 1;
    }
    assert!(told > 200, "{told}");
}

/// Two solids that cross have a place where they do, with material of both around it; two that touch or are apart have none.
#[test]
fn a_crossing_or_none() {
    let mut r = Random(21);
    let (mut deep, mut none) = (0, 0);
    for k in 0..300 {
        let (a, b) = (r.solid(4.0), r.solid(12.0));
        let (x, y) = (Body::new(&a.shape()).unwrap(), Body::new(&b.shape()).unwrap());
        let found = crossing(&x, &y, &Trsf::default(), &|_, _| false).unwrap();
        let in_both = a.points(40).iter().filter(|p| b.from(**p).1 && b.from(**p).0 > 0.05).count() > 0;
        let out = a.points(40).iter().any(|p| !b.from(*p).1);
        if let Crossing::At(place) = found {
            let p = point(place.points[0]);
            assert!(a.from(p).0 < 1e-7 && b.from(p).0 < 1e-7, "{k}: {p:?}\n{a:?}\n{b:?}");
            // Around it some point is in both.
            let near = |i: usize| [0, 1, 2].map(|j| p[j] + 2e-3 * ((i / [1, 7, 49][j] % 7) as f64 - 3.0) / 3.0);
            assert!((0..343).any(|i| a.from(near(i)).1 && b.from(near(i)).1), "{k}: nothing in both\n{a:?}\n{b:?}");
        } else {
            none += 1;
            assert!(!(in_both && out), "{k}: they cross\n{a:?}\n{b:?}");
        }
        deep += usize::from(in_both);
    }
    assert!(deep > 50 && none > 100, "{deep} deep, {none} without");
    let up = |z: f64| place([0.0, 0.0, 1.0], 0.3, [1.0, 0.5, z]);
    for (a, b) in [
        (Solid::still(Kind::Block([9.0, 9.0, 3.0])), Solid { kind: Kind::Block([4.0, 5.0, 6.0]), place: up(3.0) }),
        (Solid::still(Kind::Block([9.0, 9.0, 3.0])), Solid { kind: Kind::Cylinder(2.0, 5.0), place: up(3.0 - 1e-9) }),
        (Solid::still(Kind::Block([20.0, 20.0, 3.0])), Solid { kind: Kind::Cylinder(5.0, 12.0), place: place([1.0, 0.0, 0.0], -PI / 2.0, [9.0, 2.0, 8.0 - 1e-9]) }),
        (Solid::still(Kind::Cylinder(4.0, 9.0)), Solid::still(Kind::Cylinder(4.0, 9.0))),
        // As near all along, or on a line or a circle: that is told, not given up.
        (Solid::still(Kind::Cylinder(4.0, 9.0)), Solid { kind: Kind::Cylinder(4.0, 19.0), place: place([0.0, 0.0, 1.0], 1.3, [0.0, 0.0, -5.0]) }),
        (Solid::still(Kind::Cylinder(4.0, 9.0)), Solid { kind: Kind::Cylinder(3.0, 12.0), place: place([0.0, 0.0, 1.0], 0.0, [7.0, 0.0, -1.0]) }),
    ] {
        let (x, y) = (Body::new(&a.shape()).unwrap(), Body::new(&b.shape()).unwrap());
        let found = crossing(&x, &y, &Trsf::default(), &|_, _| false).unwrap();
        assert!(matches!(found, Crossing::Nowhere), "{found:?} {a:?}\n{b:?}");
    }
}

/// A prism along Z from `z` to `z + h` over this polygon.
fn prism(corners: &[[f64; 2]], z: f64, h: f64) -> Shape {
    use occt_brepbuilder::{MakeFace, MakePolygon};
    let corners: Vec<Pnt> = corners.iter().map(|[x, y]| Pnt::new(*x, *y, z)).collect();
    let plane = std::sync::Arc::new(occt_geom::Surface::Plane(occt_geom::Plane::from_pnt_dir(corners[0], Dir::DZ)));
    let outline = MakePolygon::from_points(&corners, true).unwrap();
    let face = MakeFace::surface_wire(&plane, outline.wire().unwrap(), true).unwrap();
    occt_prim::prism::MakePrism::new(face.face_result().unwrap().as_shape(), &Vec3::new(0.0, 0.0, h), false, true).unwrap().shape
}

/// Two bars of many flat faces, one through the other: they cross, however many pairs of faces there are.
#[test]
fn bars_of_many_faces() {
    let round: Vec<[f64; 2]> = (0..600).map(|k| (k as f64 * TAU / 600.0).sin_cos()).map(|(s, c)| [5.0 * c, 5.0 * s]).collect();
    let bar = Body::new(&prism(&round, -30.0, 60.0)).unwrap();
    for (off, near) in [(0.0, 0.0), (9.99, 0.0), (10.5, 0.5)] {
        let lying = place([1.0, 0.01, 0.0], PI / 3.0, [off, 0.0, 0.0]);
        let gap = nearest(&bar, &bar, &lying).unwrap().unwrap().distance;
        assert!((gap - near).abs() < 1e-3, "{gap}, not {near}");
        assert_eq!(within(&bar, &bar, &lying, 1e-7).unwrap().is_some(), near == 0.0, "{off}");
        assert_eq!(crossing(&bar, &bar, &lying, &|_, _| false).unwrap().place().is_some(), near == 0.0, "{off}");
    }
}

/// A post in the inner corner of an angle touches it along an edge, which goes through the plane of its top at a corner of it.
#[test]
fn an_edge_in_a_corner_goes_through_nothing() {
    let corners = [[0.0, 0.0], [9.0, 0.0], [9.0, 4.0], [4.0, 4.0], [4.0, 9.0], [0.0, 9.0]];
    let angle = Body::new(&prism(&corners, 0.0, 3.0)).unwrap();
    for (at, crosses) in [([4.0, 4.0], false), ([3.99, 4.0], true)] {
        let post = Solid { kind: Kind::Block([3.0, 3.0, 6.0]), place: place([0.0, 0.0, 1.0], 0.0, [at[0], at[1], -1.0]) };
        let found = crossing(&angle, &Body::new(&post.shape()).unwrap(), &Trsf::default(), &|_, _| false).unwrap();
        assert_eq!(found.place().is_some(), crosses, "{at:?}: {found:?}");
    }
}

/// How long both searches take, and how often the ported one is wrong. `cargo test --release -- --ignored --nocapture`
#[test]
#[ignore = "measures the time"]
fn beside_the_ported_search() {
    use occt_brepextrema::DistShapeShape;
    use occt_extrema2::gen_ext_ps::{ExtAlgo, ExtFlag};
    let mut r = Random(5);
    let (mut own, mut ported, mut bodies, mut wrong) = (0.0, 0.0, 0.0, 0);
    let time = || {
        let s = std::fs::read_to_string("/proc/thread-self/schedstat").unwrap();
        s.split(' ').next().unwrap().parse::<f64>().unwrap() * 1e-9
    };
    for _ in 0..400 {
        let (a, b) = (r.solid(4.0).shape(), r.solid(14.0).shape());
        let (a, b) = (a.moved(&Location::default()), b.moved(&Location::default()));
        let start = time();
        let (x, y) = (Body::new(&a).unwrap(), Body::new(&b).unwrap());
        let made = time();
        let d = nearest(&x, &y, &Trsf::default()).unwrap().unwrap().distance;
        let middle = time();
        let old = DistShapeShape::new(&a, &b, ExtFlag::MinMax, ExtAlgo::Grad, 1).unwrap().value().unwrap();
        ported += time() - middle;
        own += middle - made;
        bodies += made - start;
        wrong += usize::from((d - old).abs() > 1e-6 && old != 0.0);
    }
    println!("400 pairs: {own:.3} s and {bodies:.3} s for the bodies; the ported one {ported:.3} s, {wrong} times wrong");
}
