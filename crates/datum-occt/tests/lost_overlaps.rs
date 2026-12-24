//! What two solids share is never lost, and never invented.
//!
//! OpenCascade intersects two solids face by face. Where two faces cross in a ring within both, it can
//! lose the line and say nothing: two rings one above the other shared nothing, and a fused ball and
//! post kept all of both. Here solids made of balls, cylinders, cones, rings and boxes are placed so
//! that they overlap, a little or nearly wholly, or miss each other by a known gap. Whether a point
//! lies in one of them has a formula, and a sum over that formula says what two of them share. No
//! kernel is asked for it.

use std::f64::consts::TAU;

use datum_core::geom::{GeometryBackend, Handle, ProfileAxis};
use datum_occt::OcctBackend;

type V = [f64; 3];

/// A solid about the origin: its axis is Z, and a cylinder and a cone stand half below it.
#[derive(Clone, Copy, Debug)]
enum Kind {
    Ball {
        r: f64,
    },
    Cylinder {
        r: f64,
        h: f64,
    },
    /// The radius at the bottom and at the top.
    Cone {
        r0: f64,
        r1: f64,
        h: f64,
    },
    Ring {
        r: f64,
        tube: f64,
    },
    /// Half the lengths of its sides.
    Block {
        half: V,
    },
}

/// A solid where it stands: turned by `angle` (rad) about `axis`, then moved.
#[derive(Clone, Copy, Debug)]
struct Body {
    kind: Kind,
    axis: V,
    angle: f64,
    at: V,
}

fn still(kind: Kind) -> Body {
    Body {
        kind,
        axis: [0.0, 0.0, 1.0],
        angle: 0.0,
        at: [0.0; 3],
    }
}

fn unit(v: V) -> V {
    let n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    v.map(|x| x / n)
}

/// `p` turned by `angle` (rad) about `axis` through the origin.
fn turned(p: V, axis: V, angle: f64) -> V {
    let k = unit(axis);
    let (s, c) = angle.sin_cos();
    let along = (k[0] * p[0] + k[1] * p[1] + k[2] * p[2]) * (1.0 - c);
    let x = [
        k[1] * p[2] - k[2] * p[1],
        k[2] * p[0] - k[0] * p[2],
        k[0] * p[1] - k[1] * p[0],
    ];
    [0, 1, 2].map(|i| p[i] * c + x[i] * s + k[i] * along)
}

impl Body {
    /// `p` in the body's own frame.
    fn own(&self, p: V) -> V {
        turned([0, 1, 2].map(|i| p[i] - self.at[i]), self.axis, -self.angle)
    }

    /// A point deep in its material.
    fn heart(&self) -> V {
        let own = match self.kind {
            Kind::Ring { r, .. } => [r, 0.0, 0.0],
            _ => [0.0; 3],
        };
        let p = turned(own, self.axis, self.angle);
        [0, 1, 2].map(|i| p[i] + self.at[i])
    }

    /// The distance of `p` from the surface, less than 0 inside.
    fn distance(&self, p: V) -> f64 {
        let [x, y, z] = self.own(p);
        let out = x.hypot(y);
        // Two overlapping half planes: a corner outside is a distance of its own.
        let both = |a: f64, b: f64| a.max(b).min(0.0) + a.max(0.0).hypot(b.max(0.0));
        match self.kind {
            Kind::Ball { r } => out.hypot(z) - r,
            Kind::Cylinder { r, h } => both(out - r, z.abs() - h / 2.0),
            Kind::Ring { r, tube } => (out - r).hypot(z) - tube,
            Kind::Block { half } => {
                let q = [x.abs() - half[0], y.abs() - half[1], z.abs() - half[2]];
                q[0].max(q[1]).max(q[2]).min(0.0)
                    + q[0].max(0.0).hypot(q[1].max(0.0)).hypot(q[2].max(0.0))
            }
            Kind::Cone { r0, r1, h } => {
                // The nearest point of the outline: of an end, or of the slope.
                let half = h / 2.0;
                let end = if z < 0.0 { r0 } else { r1 };
                let (ax, ay) = (out - out.min(end), z.abs() - half);
                let (sx, sy) = (r1 - r0, h);
                let t = (((out - r0) * sx + (z + half) * sy) / (sx * sx + sy * sy)).clamp(0.0, 1.0);
                let (bx, by) = (out - r0 - t * sx, z + half - t * sy);
                let inside = bx < 0.0 && ay < 0.0;
                (ax * ax + ay * ay).min(bx * bx + by * by).sqrt() * if inside { -1.0 } else { 1.0 }
            }
        }
    }

    /// No point of it is farther from where it stands.
    fn reach(&self) -> f64 {
        match self.kind {
            Kind::Ball { r } => r,
            Kind::Cylinder { r, h } => r.hypot(h / 2.0),
            Kind::Cone { r0, r1, h } => r0.max(r1).hypot(h / 2.0),
            Kind::Ring { r, tube } => r + tube,
            Kind::Block { half } => half[0].hypot(half[1]).hypot(half[2]),
        }
    }

    fn volume(&self) -> f64 {
        use std::f64::consts::PI;
        match self.kind {
            Kind::Ball { r } => 4.0 / 3.0 * PI * r.powi(3),
            Kind::Cylinder { r, h } => PI * r * r * h,
            Kind::Cone { r0, r1, h } => PI * h / 3.0 * (r0 * r0 + r0 * r1 + r1 * r1),
            Kind::Ring { r, tube } => 2.0 * PI * PI * r * tube * tube,
            Kind::Block { half } => 8.0 * half[0] * half[1] * half[2],
        }
    }

    fn build(&self, b: &mut OcctBackend) -> Handle {
        let h = match self.kind {
            Kind::Ball { r } => b.sphere(2.0 * r).expect("ball"),
            Kind::Cylinder { r, h } => {
                let c = b.cylinder(2.0 * r, h).expect("cylinder");
                b.translate(c, 0.0, 0.0, -h / 2.0).expect("moved")
            }
            Kind::Cone { r0, r1, h } => {
                let c = b.cone(2.0 * r0, 2.0 * r1, h).expect("cone");
                b.translate(c, 0.0, 0.0, -h / 2.0).expect("moved")
            }
            Kind::Ring { r, tube } => {
                let circle = datum_core::geom::circle_outline((r, 0.0), tube).to_vec();
                let face = b.profile_outline(&circle).expect("circle");
                b.revolve_profile(face, ProfileAxis::Y, TAU).expect("ring")
            }
            Kind::Block { half: [x, y, z] } => {
                let c = b.box3(2.0 * x, 2.0 * y, 2.0 * z).expect("block");
                b.translate(c, -x, -y, -z).expect("moved")
            }
        };
        b.locate(h, self.axis, self.angle, self.at).expect("placed")
    }
}

/// The volume `x` and `y` share, and how far it may be off: cubes that lie in both or miss one are told
/// by the distance of their middle, and of one that is cut the part below both surfaces is taken.
fn shared(x: &Body, y: &Body) -> (f64, f64) {
    let small = if x.reach() < y.reach() { x } else { y };
    let deep = |p: V| x.distance(p).max(y.distance(p));
    // First the box of what they share, coarsely, so that the cubes are as small as that asks.
    let (mut at, mut half) = (small.at, small.reach());
    let corner =
        |c: V, h: f64, k: usize| [0, 1, 2].map(|i| c[i] + if k >> i & 1 == 1 { h } else { -h });
    for _ in 0..6 {
        let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
        let mut open = vec![(at, half)];
        while let Some((c, h)) = open.pop() {
            let (d, far) = (deep(c), h * 3f64.sqrt());
            if d >= far {
                continue;
            }
            if h <= half / 12.0 || d <= -far {
                for i in 0..3 {
                    lo[i] = lo[i].min(c[i] - h);
                    hi[i] = hi[i].max(c[i] + h);
                }
                continue;
            }
            open.extend((0..8).map(|k| (corner(c, h / 2.0, k), h / 2.0)));
        }
        if lo[0] > hi[0] {
            return (0.0, 0.0);
        }
        let wide = (0..3).map(|i| hi[i] - lo[i]).fold(0.0, f64::max) / 2.0;
        if wide > 0.7 * half {
            break;
        }
        at = [0, 1, 2].map(|i| (lo[i] + hi[i]) / 2.0);
        half = wide;
    }
    let (mut volume, mut off) = (0.0, 0.0);
    let mut open = vec![(at, half)];
    while let Some((c, h)) = open.pop() {
        let (d, far, cube) = (deep(c), h * 3f64.sqrt(), (2.0 * h).powi(3));
        if d >= far {
            continue;
        }
        if d <= -far {
            volume += cube;
        } else if h <= half / 40.0 {
            // Both surfaces are flat over so small a cube.
            let e = 1e-6;
            let slope = |b: &Body| {
                [0, 1, 2].map(|i| {
                    let (mut p, mut q) = (c, c);
                    p[i] += e;
                    q[i] -= e;
                    (b.distance(p) - b.distance(q)) / (2.0 * e)
                })
            };
            let planes = [(x.distance(c), slope(x)), (y.distance(c), slope(y))];
            let step = |k: usize| h * (k as f64 - 1.0) * 2.0 / 3.0;
            let inside = (0..27)
                .filter(|k| {
                    let q = [step(k % 3), step(k / 3 % 3), step(k / 9)];
                    planes
                        .iter()
                        .all(|(d, g)| d + g[0] * q[0] + g[1] * q[1] + g[2] * q[2] < 0.0)
                })
                .count();
            volume += cube * inside as f64 / 27.0;
            off += cube * 0.01;
        } else {
            open.extend((0..8).map(|k| (corner(c, h / 2.0, k), h / 2.0)));
        }
    }
    (volume, off)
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
}

fn backend() -> OcctBackend {
    let mut b = OcctBackend::new();
    b.set_geom_cache_dir(None);
    b
}

/// Every question about `x` and `y`, which overlap, has the answer that the sum gives.
fn check_overlap(name: &str, x: &Body, y: &Body) {
    let mut b = backend();
    let (want, off) = shared(x, y);
    assert!(want > 0.0, "{name}: they do not overlap");
    let near = off + 0.02 * want + 1e-4;
    let (p, q) = (x.build(&mut b), y.build(&mut b));
    let common = b.common_volume(p, q).expect(name);
    assert!(
        (common - want).abs() <= near,
        "{name}: they share {common}, and it is {want} (give or take {near})\n{x:?}\n{y:?}"
    );
    assert!(b.distance(p, q).expect(name) < 1e-9, "{name}\n{x:?}\n{y:?}");
    assert!(
        b.separation(p, q).expect(name) < 1e-9,
        "{name}\n{x:?}\n{y:?}"
    );
    assert!(
        !b.separation_exceeds(p, q, 1e-6).expect(name),
        "{name}: apart\n{x:?}\n{y:?}"
    );
    let (vx, vy) = (x.volume(), y.volume());
    for (made, volume) in [
        (b.fuse(p, q), vx + vy - want),
        (b.cut(p, q), vx - want),
        (b.intersect(p, q), want),
    ] {
        let h = made.expect(name);
        let got = b.volume(h).expect(name);
        assert!(
            (got - volume).abs() <= near,
            "{name}: a boolean holds {got}, not {volume} (give or take {near})\n{x:?}\n{y:?}"
        );
    }
}

// Value: protects=two rings that overlap are never apart, whatever is asked: the volume they share, the
// solids that their booleans make, the distance; fails_when=the kernel's lost lines are believed: of 50
// such pairs it gets 44 wrong, most as "nothing shared", and says so of none; why_new=no other test asks
// `common_volume` or a boolean about faces that cross in rings within both; seam=LineSearch, common_of,
// boolean_of; no_claim=rings in every place
#[test]
fn rings_that_overlap_share_what_they_share() {
    let mut r = Random(1);
    for k in 0..8 {
        let tube = r.within(0.8, 3.0);
        let ring = Kind::Ring {
            r: r.within(tube + 1.0, 15.0),
            tube,
        };
        let up = Body {
            kind: ring,
            axis: r.direction(),
            angle: r.within(-0.06, 0.06),
            at: [
                r.within(-0.2, 0.2),
                r.within(-0.2, 0.2),
                2.0 * tube * r.within(0.5, 0.98),
            ],
        };
        check_overlap(&format!("rings {k}"), &still(ring), &up);
    }
    // Two that dip into each other by 0.02 mm only.
    let ring = |r: f64, tube: f64| still(Kind::Ring { r, tube });
    let low = Body {
        at: [1.1444, -0.3969, -3.9082],
        ..ring(11.296, 2.3416)
    };
    check_overlap("a thin lens", &ring(13.587, 1.733), &low);
}

// Value: protects=a `fuse` of many solids of which every two lose a line: all of them are found; fails_when=
// the lines are drawn for a few of the solids at a time, so that the kernel is asked too often and the
// fuse is refused (E0417); why_new=the other tests give a boolean two solids; seam=LineSearch::draw;
// no_claim=how often the kernel is asked
#[test]
fn a_fuse_of_many_rings_loses_none_of_their_lines() {
    let ring = Kind::Ring { r: 8.0, tube: 3.0 };
    let up = Body {
        kind: ring,
        axis: [1.0, 0.0, 0.0],
        angle: 1f64.to_radians(),
        at: [0.0, 0.0, 4.0],
    };
    let (both, _) = shared(&still(ring), &up);
    let mut b = backend();
    let mut rings = Vec::new();
    const TWOS: usize = 18;
    for k in 0..TWOS {
        for mut body in [still(ring), up] {
            body.at[0] += 30.0 * k as f64;
            rings.push(body.build(&mut b));
        }
    }
    let fused = b.fuse_many(&rings).expect("fused");
    let (got, want) = (
        b.volume(fused).expect("volume"),
        TWOS as f64 * (still(ring).volume() + up.volume() - both),
    );
    assert!((got - want).abs() < 0.002 * want, "{got}, not {want}");
}

// Value: protects=the same for solids nearly in one place and for thin lenses, which touch a face far
// from its edges; fails_when=a line is lost, or one drawn to find it stays or tears the solid, or the
// kernel is believed that two balls are apart which cross;
// why_new=the rings above cross in long lines; seam=LineSearch, Crosser; no_claim=lenses thinner than
// 0.002 mm
#[test]
fn round_solids_that_overlap_share_what_they_share() {
    let ball = |r: f64, at: V| Body {
        at,
        ..still(Kind::Ball { r })
    };
    let cone = Kind::Cone {
        r0: 5.82,
        r1: 5.015,
        h: 19.97,
    };
    let turned = |kind, axis, angle, at| Body {
        kind,
        axis,
        angle,
        at,
    };
    for (name, x, y) in [
        // Of a random search: lenses 0.02 mm thick.
        (
            "a ball against a cone",
            turned(
                Kind::Cone {
                    r0: 5.819630054631149,
                    r1: 5.015039619562719,
                    h: 19.96994739730515,
                },
                [
                    0.1822009803630594,
                    -0.01089549834086744,
                    0.17463975085715047,
                ],
                2.0 * 0.9675665601348552f64.acos(),
                [0.0; 3],
            ),
            turned(
                Kind::Ball {
                    r: 10.683183356743937,
                },
                [
                    -0.08626594891037855,
                    0.5140179401781887,
                    -0.057781175482474675,
                ],
                2.0 * 0.851472300778732f64.acos(),
                [5.887858545052144, -14.842927813815535, -2.883898687992507],
            ),
        ),
        (
            "a cone against a ball",
            turned(
                Kind::Ball {
                    r: 7.302103420949989,
                },
                [
                    0.007808487097387376,
                    0.19263388341363616,
                    0.29277425217374425,
                ],
                2.0 * 0.9365438867209247f64.acos(),
                [0.0; 3],
            ),
            turned(
                Kind::Cone {
                    r0: 7.400127174954532,
                    r1: 6.819750398302491,
                    h: 12.833315747567086,
                },
                [0.46292444044531844, 0.3843835167705939, 0.2272405896664717],
                2.0 * 0.7657101206602231f64.acos(),
                [1.8553216720802648, -11.023793226453623, -10.416747297852297],
            ),
        ),
        ("balls", ball(10.0, [0.0; 3]), ball(6.0, [9.0, 9.0, 7.0])),
        (
            "a thin lens",
            ball(10.0, [0.0; 3]),
            ball(8.0, [12.0, 11.0, 7.52]),
        ),
        // The kernel calls these two 0.06 mm apart.
        (
            "balls that cross in a ring",
            ball(2.8443050921848987, [0.0; 3]),
            ball(
                10.077942248085922,
                [-5.0174636498585485, 3.5217400899900215, -10.91920707889023],
            ),
        ),
        (
            "cones nearly in one place",
            still(cone),
            turned(cone, [1.0, 0.4, 0.0], 0.02, [0.03, -0.05, 0.2]),
        ),
        (
            "a ball in a ring",
            ball(8.0, [0.0; 3]),
            Body {
                at: [0.03, -0.02, 6.0],
                ..still(Kind::Ring { r: 6.3, tube: 1.0 })
            },
        ),
        (
            "a ring on a pin",
            still(Kind::Cylinder { r: 5.0, h: 14.0 }),
            turned(
                Kind::Ring { r: 5.9, tube: 1.0 },
                [1.0, 0.2, 0.0],
                0.03,
                [0.02, 0.0, 0.5],
            ),
        ),
    ] {
        check_overlap(name, &x, &y);
    }
}

// Value: protects=bodies with a small gap between them stay apart, and the gap is the one there is;
// fails_when=the search takes the bulge of a face for the face, or a crossing beside a face for one on
// it (a pin 0.2 mm from a wall read a clearance of 0), or the kernel's nearest places are believed where
// they are not the nearest; why_new=what keeps overlaps from being lost could invent some;
// seam=Crosser; no_claim=gaps below 0.01 mm
#[test]
fn a_known_gap_is_kept() {
    let mut r = Random(7);
    for k in 0..60 {
        let gap = [0.01, 0.05, 0.2, 0.5][k % 4];
        let (a, b, c) = (r.within(1.5, 8.0), r.within(3.0, 10.0), r.within(2.0, 12.0));
        let kind = match k % 5 {
            0 => Kind::Ball { r: a },
            1 => Kind::Cylinder { r: a, h: c },
            2 => Kind::Cone {
                r0: a,
                r1: a + 1.5,
                h: c,
            },
            3 => Kind::Ring {
                r: a + 1.0,
                tube: a / 3.0,
            },
            _ => Kind::Block { half: [a, b, c] },
        };
        let body = Body {
            kind,
            axis: r.direction(),
            angle: r.within(0.0, 6.0),
            at: [r.within(-3.0, 3.0), 1.0, 2.0],
        };
        // A ball whose middle has the distance radius + gap from the body: found along a line.
        let (from, way, radius) = (body.heart(), r.direction(), r.within(1.0, 9.0));
        let on = |t: f64| [0, 1, 2].map(|i| from[i] + t * way[i]);
        let (mut near, mut far) = (0.0, 2.0 * body.reach() + radius + 2.0);
        for _ in 0..60 {
            let middle = 0.5 * (near + far);
            if body.distance(on(middle)) < radius + gap {
                near = middle;
            } else {
                far = middle;
            }
        }
        let ball = Body {
            at: on(far),
            ..still(Kind::Ball { r: radius })
        };
        let mut b = backend();
        let (p, q) = (body.build(&mut b), ball.build(&mut b));
        let said = b.separation(p, q).expect("separation");
        assert!(
            (said - gap).abs() < 2e-3,
            "{k}: {said}, and it is {gap}\n{body:?}\n{ball:?}"
        );
        assert!(
            b.separation_exceeds(p, q, 1e-6).expect("apart"),
            "{k}: {body:?}\n{ball:?}"
        );
        assert_eq!(
            b.common_volume(p, q).expect("common"),
            0.0,
            "{k}: {body:?}\n{ball:?}"
        );
    }
}

// Value: protects=the gap between two balls is the one there is, whichever way they are turned;
// fails_when=the kernel's nearest places are believed: it settles for 0.031 mm where the gap is 0.01, and
// `clearance(a, b) >= 0.03mm` passes; why_new=sixteen of 4000 random pairs of balls read so;
// seam=Crosser::nearer; no_claim=nearest places at an edge
#[test]
fn the_nearest_places_of_two_balls_are_found() {
    let (r0, r1) = (5.069977258758969, 7.3607832561929);
    let at = [4.053997958688305, -5.638570292770375, -10.322022504313896];
    let x = Body {
        axis: [-0.1792668759485175, 0.2854789546699001, 0.9414696774874058],
        angle: -2.929822214529349,
        ..still(Kind::Ball { r: r0 })
    };
    let y = Body {
        axis: [0.859592406597266, -0.10128464583544368, 0.5008416067364108],
        angle: 1.514732282119177,
        at,
        kind: Kind::Ball { r: r1 },
    };
    let gap = at.map(|c| c * c).iter().sum::<f64>().sqrt() - r0 - r1;
    let mut b = backend();
    let (p, q) = (x.build(&mut b), y.build(&mut b));
    for said in [b.distance(p, q), b.separation(p, q)] {
        let said = said.expect("told");
        assert!((said - gap).abs() < 1e-3, "{said}, and it is {gap}");
    }
}

/// The wavy plate `spline_profile` and `extrude` make: its walls lie on ONE closed curve.
fn wave(b: &mut OcctBackend) -> Handle {
    let outline = [
        (0.0, 0.0),
        (8.0, 3.0),
        (16.0, -2.0),
        (24.0, 4.0),
        (12.0, 12.0),
    ];
    let face = b.profile_spline(&outline).expect("outline");
    b.extrude(face, 6.0).expect("plate")
}

// Value: protects=what a plate with spline walls shares with a block that it lies askew on: the kernel says
// nothing, or a part, or too much; fails_when=a line is lost, or a piece of a face, and the rest is
// believed; why_new=the kernel loses a wall it drew itself where the walls lie on one closed curve, which
// no body above has; seam=LineSearch::torn, the measurement that stands in for a boolean; no_claim=how
// such a plate is cut
#[test]
fn a_plate_with_spline_walls_shares_what_it_shares() {
    let mut b = backend();
    let plate = wave(&mut b);
    let block = b.box3(10.0, 10.0, 10.0).expect("block");
    let mut met = 0;
    for k in 0..12 {
        let t = f64::from(k);
        let askew = b
            .locate(plate, [0.3, 1.0, 0.2], 0.15 * t, [1.5 * t - 8.0, 0.5, 1.0])
            .expect("placed");
        // Measured on the triangles of the faces, without a boolean.
        let (seen, off) = b.overlap(askew, block).expect("seen");
        for (p, q) in [(askew, block), (block, askew)] {
            let common = b.common_volume(p, q).expect("common");
            assert!(
                (common - seen).abs() <= off + 1e-3,
                "{k}: they share {common}, and it is {seen} (give or take {off})"
            );
        }
        met += usize::from(seen > 1.0);
    }
    assert!(met > 8, "{met} poses meet");
}

// Value: protects=the solids that `fuse`, `cut` and `intersect` make of a hollow ball and a post through
// its wall; fails_when=the line on the inner ball is lost: the fuse holds all of both, 1243.55 mm³, and
// `volume(f) >= 1200` passes; why_new=issue #66; seam=boolean_of; no_claim=none
#[test]
fn a_hollow_ball_and_a_post_are_one_solid() {
    let ball = |r: f64| still(Kind::Ball { r });
    let post = Body {
        at: [5.0, 0.2, 0.0],
        ..still(Kind::Cylinder { r: 5.0, h: 10.0 })
    };
    let mut b = backend();
    let (outer, inner) = (ball(5.0).build(&mut b), ball(2.5).build(&mut b));
    let hollow = b.cut(outer, inner).expect("hollow");
    let stands = post.build(&mut b);
    let (with, _) = shared(&ball(5.0), &post);
    let (without, _) = shared(&ball(2.5), &post);
    let both = with - without;
    let (vh, vp) = (ball(5.0).volume() - ball(2.5).volume(), post.volume());
    for (made, want) in [
        (b.fuse(hollow, stands), vh + vp - both),
        (b.fuse(stands, hollow), vh + vp - both),
        (b.cut(hollow, stands), vh - both),
        (b.cut(stands, hollow), vp - both),
        (b.intersect(hollow, stands), both),
    ] {
        let h = made.expect("made");
        let got = b.volume(h).expect("volume");
        assert!((got - want).abs() < 0.5, "{got}, not {want}");
        assert!(b.brep_check_valid(h).expect("checked"), "{want}: not valid");
    }
    let whole = b.fuse(hollow, stands).expect("fused");
    assert!(b.valid_single_solid(whole).expect("checked"), "one solid");
    let common = b.common_volume(hollow, stands).expect("common");
    assert!((common - both).abs() < 0.5, "{common}, not {both}");
}
