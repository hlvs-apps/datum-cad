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
    /// A ring of an elliptic section, `wide` across its axis and `high` along it (half of each).
    Oval {
        r: f64,
        wide: f64,
        high: f64,
    },
    /// A cylinder whose two edges are rounded.
    Pin {
        r: f64,
        h: f64,
        round: f64,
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
            Kind::Ring { r, .. } | Kind::Oval { r, .. } => [r, 0.0, 0.0],
            _ => [0.0; 3],
        };
        let p = turned(own, self.axis, self.angle);
        [0, 1, 2].map(|i| p[i] + self.at[i])
    }

    /// The distance of `p` from the surface, less than 0 inside. (Of an elliptic section no more than it.)
    fn distance(&self, p: V) -> f64 {
        let [x, y, z] = self.own(p);
        let out = x.hypot(y);
        // Two overlapping half planes: a corner outside is a distance of its own.
        let both = |a: f64, b: f64| a.max(b).min(0.0) + a.max(0.0).hypot(b.max(0.0));
        match self.kind {
            Kind::Ball { r } => out.hypot(z) - r,
            Kind::Cylinder { r, h } => both(out - r, z.abs() - h / 2.0),
            Kind::Ring { r, tube } => (out - r).hypot(z) - tube,
            Kind::Oval { r, wide, high } => {
                (((out - r) / wide).hypot(z / high) - 1.0) * wide.min(high)
            }
            Kind::Pin { r, h, round } => both(out - r + round, z.abs() - h / 2.0 + round) - round,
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
            Kind::Oval { r, wide, high } => (r + wide).hypot(high),
            Kind::Pin { r, h, .. } => r.hypot(h / 2.0),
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
            Kind::Oval { r, wide, high } => 2.0 * PI * PI * r * wide * high,
            Kind::Pin { r, h, round } => {
                // Discs between the two rounds, and a quarter circle turned about the axis at either.
                let c = r - round;
                let turned =
                    c * c * round + PI / 2.0 * c * round * round + 2.0 / 3.0 * round.powi(3);
                PI * (r * r * (h - 2.0 * round) + 2.0 * turned)
            }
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
            Kind::Oval { r, wide, high } => {
                let face = b.profile_ellipse(wide, high).expect("ellipse");
                let face = b.translate(face, r, 0.0, 0.0).expect("moved");
                b.revolve_profile(face, ProfileAxis::Y, TAU).expect("ring")
            }
            Kind::Pin { r, h, round } => {
                let c = b.cylinder(2.0 * r, h).expect("cylinder");
                let c = b.fillet(c, round).expect("rounded");
                b.translate(c, 0.0, 0.0, -h / 2.0).expect("moved")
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
/// by the distance of their middle, and of one that is cut the part below both surfaces is taken. (The
/// cubes stand askew: along a flat face every one would be off by the same part.)
fn shared(x: &Body, y: &Body) -> (f64, f64) {
    const ASKEW: (V, f64) = ([0.31, 0.52, 0.79], 0.9);
    let small = if x.reach() < y.reach() { x } else { y };
    let from = |b: &Body, p: V| b.distance(turned(p, ASKEW.0, ASKEW.1));
    let deep = |p: V| from(x, p).max(from(y, p));
    // First the box of what they share, coarsely, so that the cubes are as small as that asks.
    let (mut at, mut half) = (turned(small.at, ASKEW.0, -ASKEW.1), small.reach());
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
                    (from(b, p) - from(b, q)) / (2.0 * e)
                })
            };
            let planes = [(from(x, c), slope(x)), (from(y, c), slope(y))];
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
    // Two that dip into each other by 0.02 mm only. (Whether the kernel can be made to cut so thin a lens
    // is chance; it is never lost.)
    let ring = |r: f64, tube: f64| still(Kind::Ring { r, tube });
    let low = Body {
        at: [1.1444, -0.3969, -3.9082],
        ..ring(11.296, 2.3416)
    };
    check_honest("a thin lens", &ring(13.587, 1.733), &low);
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

/// A body turned by `degrees` about `axis`, then moved.
fn placed(kind: Kind, axis: V, degrees: f64, at: V) -> Body {
    Body {
        kind,
        axis,
        angle: degrees.to_radians(),
        at,
    }
}

// Value: protects=a ring or a rounded pin that stands askew and dips into something: what they share, the
// solids their booleans make; fails_when=the kernel's box of a face is believed, which ends up to 8 % of a
// ring's thickness too soon, and a third of the round of a pin rounded by more than half its radius: the
// pair is skipped, a piece is taken to lie outside, and `interference <= 0` passes on 16 mm³;
// why_new=issue #66; the bodies above stand within their boxes; seam=add_box, Filler, FillIn3DParts;
// no_claim=none
#[test]
fn a_body_that_stands_askew_is_not_skipped_for_its_box() {
    let (x, y) = ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0]);
    let pin = Kind::Pin {
        r: 10.0,
        h: 30.0,
        round: 6.0,
    };
    let ring = |r: f64, tube: f64| Kind::Ring { r, tube };
    let block = |half: V, at: V| Body {
        at,
        ..still(Kind::Block { half })
    };
    let pocket = Kind::Cylinder { r: 4.0, h: 6.0 };
    let half = 7.5 * std::f64::consts::SQRT_2;
    for (name, a, b) in [
        (
            "a rounded pin against a plate",
            placed(pin, y, 45.0, [half, 0.0, half]),
            block([20.0, 20.0, 5.0], [17.0, 0.0, 30.0]),
        ),
        (
            "a pocket in a ring",
            placed(ring(10.0, 5.0), x, 70.0, [0.0; 3]),
            placed(pocket, x, 0.0, [-0.6, 3.4, 17.3]),
        ),
        // (Here the kernel's distance fails outright.)
        (
            "a slender ring through a thick one",
            still(ring(8.0, 0.5)),
            placed(ring(5.0, 3.0), x, 30.0, [0.0; 3]),
        ),
        (
            "a ring on a ring, 0.04 mm deep",
            placed(
                ring(7.657, 2.609),
                [0.283348999, -1.133801651, 0.677139457],
                82.504,
                [0.0; 3],
            ),
            placed(ring(9.904, 4.159), x, 0.1, [-7.558953, 5.182029, 13.903049]),
        ),
    ] {
        check_overlap(name, &a, &b);
        check_overlap(name, &b, &a);
    }
    // One corner of the pocket's round lies in a third body: nothing else may hide that.
    let mut b = backend();
    let part = placed(ring(10.0, 5.0), x, 70.0, [0.0; 3]).build(&mut b);
    let chip = placed(pocket, x, 0.0, [-0.6, 3.4, 17.3]).build(&mut b);
    let slot = block([2.0, 20.0, 20.0], [10.0, 0.0, 0.0]).build(&mut b);
    let both = b.compound(&[chip, slot]).expect("tools");
    let left = b.cut(part, both).expect("cut");
    assert_eq!(b.common_volume(left, chip).expect("common"), 0.0);
}

/// Every answer about `x` and `y`, which overlap, is right, or it is an error: never another number.
fn check_honest(name: &str, x: &Body, y: &Body) {
    let mut b = backend();
    let (want, off) = shared(x, y);
    assert!(want > 0.0, "{name}: they do not overlap");
    let near = off + 0.02 * want + 1e-4;
    let (p, q) = (x.build(&mut b), y.build(&mut b));
    match b.common_volume(p, q) {
        Ok(common) => assert!(
            (common - want).abs() <= near,
            "{name}: they share {common}, and it is {want}"
        ),
        Err(e) => {
            let [low, high] = e.between.unwrap_or([0.0, f64::INFINITY]);
            assert!(
                low - near <= want && want <= high + near && (e.between.is_none() || low > 0.0),
                "{name}: they share {low} to {high}, and it is {want}"
            );
        }
    }
    let (vx, vy) = (x.volume(), y.volume());
    for (made, volume) in [
        (b.fuse(p, q), vx + vy - want),
        (b.cut(p, q), vx - want),
        (b.cut(q, p), vy - want),
        (b.intersect(p, q), want),
    ] {
        match made {
            Ok(h) => {
                let got = b.volume(h).expect(name);
                assert!(
                    (got - volume).abs() <= near,
                    "{name}: a boolean holds {got}, not {volume}"
                );
            }
            Err(e) => assert_eq!(e.code.as_deref(), Some("E0417"), "{name}: {e}"),
        }
    }
}

// Value: protects=pairs the kernel does not get right even with edges drawn into them: what they share is
// told or refused, a wrong solid never leaves, and no attempt runs on for ever; fails_when=the places where
// two faces cross are looked for again on the faces with edges in them, which cannot be read, and an empty
// common passes (105.6 mm³ read as 0), a fuse returns its first body alone, or a cut hangs on a piece whose
// curves run to 1e25; why_new=rings of an elliptic section turn into surfaces the pairs above do not have;
// seam=LineSearch::fault, checked_common, astray; no_claim=how many of them the kernel can be helped with
#[test]
fn what_the_kernel_cannot_do_is_an_error() {
    let x = [1.0, 0.0, 0.0];
    let oval = |r: f64, wide: f64, high: f64| Kind::Oval { r, wide, high };
    for (name, a, b) in [
        (
            "an empty common",
            still(oval(6.0, 2.5, 2.5)),
            placed(oval(5.5, 2.0, 3.0), x, 0.0, [-3.0, -2.0, -3.0]),
        ),
        (
            "a slender ring",
            still(oval(5.0, 0.5, 3.5)),
            placed(Kind::Ring { r: 4.0, tube: 1.5 }, x, 5.0, [0.0; 3]),
        ),
        (
            "a fuse that lost a body",
            still(oval(5.5, 1.5, 4.0)),
            placed(Kind::Ring { r: 6.0, tube: 1.0 }, x, 60.0, [2.0, -0.5, 1.0]),
        ),
        (
            "a cut that hangs",
            still(oval(6.5, 4.5, 1.5)),
            placed(oval(4.0, 3.0, 2.0), x, 1.0, [0.0, 0.0, 0.5]),
        ),
        (
            "rings through each other",
            still(oval(3.5, 1.0, 2.5)),
            placed(
                Kind::Ring { r: 3.0, tube: 0.5 },
                [1.0, 1.0, 0.0],
                10.0,
                [0.0, 0.0, -1.0],
            ),
        ),
    ] {
        check_honest(name, &a, &b);
    }
}

// Value: protects=a small ball or cone on a large ring is built; fails_when=a line that the kernel drew a
// few hundredths of a millimetre beside the true one counts as lost, and a sound design is E0417;
// why_new=the check for lost lines refused these three; seam=Crossing::room; no_claim=how exact the line is
#[test]
fn a_line_that_is_a_little_off_is_not_a_lost_one() {
    let ring = |r: f64, tube: f64| still(Kind::Ring { r, tube });
    let ball = |r: f64, at: V| Body {
        at,
        ..still(Kind::Ball { r })
    };
    let mut b = backend();
    for (big, small) in [
        (ring(89.0, 55.0), ball(2.0, [144.0, 0.0, 3.0])),
        (ring(102.0, 51.0), ball(2.0, [153.0, 0.0, 5.0])),
    ] {
        let (both, _) = shared(&big, &small);
        let (p, q) = (big.build(&mut b), small.build(&mut b));
        let fused = b.fuse(p, q).expect("fused");
        let (got, want) = (
            b.volume(fused).expect("volume"),
            big.volume() + small.volume() - both,
        );
        assert!((got - want).abs() < 0.2, "{got}, not {want}");
    }
}

// Value: protects=what is not looked at is not taken for sound: with the search for crossings cut short,
// overlaps are still told and wrong solids still refused; fails_when=a boolean or a common is believed
// although the search gave up; why_new=no design is known to exhaust it; seam=LineSearch::complete,
// require_told, checked_common; no_claim=when it gives up
#[test]
fn a_search_that_gave_up_is_no_proof() {
    struct Limit;
    impl Drop for Limit {
        fn drop(&mut self) {
            datum_occt::limit_crossing_looks(0);
        }
    }
    let _whole = Limit;
    datum_occt::limit_crossing_looks(1);
    let ring = Kind::Ring { r: 8.0, tube: 3.0 };
    let up = placed(ring, [1.0, 0.0, 0.0], 1.0, [0.0, 0.0, 4.0]);
    check_honest("rings", &still(ring), &up);
    // Two that the kernel gets right stay right, also among three.
    let ball = |r: f64, at: V| Body {
        at,
        ..still(Kind::Ball { r })
    };
    let bodies = [
        ball(5.0, [0.0; 3]),
        ball(4.0, [6.0, 1.0, 0.0]),
        ball(3.0, [40.0, 0.0, 0.0]),
    ];
    let (both, _) = shared(&bodies[0], &bodies[1]);
    let mut b = backend();
    let parts = bodies.map(|x| x.build(&mut b));
    let fused = b.fuse_many(&parts).expect("fused");
    let want = bodies.iter().map(Body::volume).sum::<f64>() - both;
    let got = b.volume(fused).expect("volume");
    assert!((got - want).abs() < 0.5, "{got}, not {want}");
}

// Value: protects=a plane that cuts a twisted wall in two separate lines is seen to cut both; fails_when=the
// normals of a patch are taken from neighbouring poles alone: one flat-looking patch then counts as crossed
// once; why_new=the pairs above are round; seam=Sheet::cone_about, cross; no_claim=what a boolean makes of it
#[test]
fn a_twisted_wall_is_crossed_twice() {
    let mut b = backend();
    for (twist, beside) in [(0.5f64, 0.05), (0.5, -0.05), (-0.8, 0.02), (1.0, 0.1)] {
        let corner = |k: usize, turn: f64, z: f64| {
            let a = turn + TAU * (k as f64 + 0.5) / 4.0;
            [5.0 * a.cos(), 5.0 * a.sin(), z]
        };
        let mut square = |turn: f64, z: f64| {
            let at: Vec<(f64, f64)> = (0..4)
                .map(|k| {
                    let p = corner(k, turn, z);
                    (p[0], p[1])
                })
                .collect();
            let face = b.profile(&at).expect("square");
            b.translate(face, 0.0, 0.0, z).expect("moved")
        };
        let ends = [square(0.0, 0.0), square(twist, 6.0)];
        let tower = b.loft(&ends).expect("tower");
        // The wall between corners 0 and 1: P(u, v) = m + (u - 1/2) p + (v - 1/2) q + (u - 1/2)(v - 1/2) t.
        let c = [
            corner(0, 0.0, 0.0),
            corner(1, 0.0, 0.0),
            corner(0, twist, 6.0),
            corner(1, twist, 6.0),
        ];
        let mix = |w: [f64; 4]| [0, 1, 2].map(|i| (0..4).map(|k| w[k] * c[k][i]).sum::<f64>());
        let middle = mix([0.25; 4]);
        let (p, q, t) = (
            mix([-0.5, 0.5, -0.5, 0.5]),
            mix([-0.5, -0.5, 0.5, 0.5]),
            mix([1.0, -1.0, -1.0, 1.0]),
        );
        let cross = |a: V, b: V| {
            [
                a[1] * b[2] - a[2] * b[1],
                a[2] * b[0] - a[0] * b[2],
                a[0] * b[1] - a[1] * b[0],
            ]
        };
        let dot = |a: V, b: V| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        // A plane along the wall at a place beside its middle, moved off it a little, meets it in a
        // hyperbola about that place.
        const AT: [f64; 2] = [0.12, 0.08];
        let place =
            [0, 1, 2].map(|i| middle[i] + AT[0] * p[i] + AT[1] * q[i] + AT[0] * AT[1] * t[i]);
        let along = [
            [0, 1, 2].map(|i| p[i] + AT[1] * t[i]),
            [0, 1, 2].map(|i| q[i] + AT[0] * t[i]),
        ];
        let n = unit(cross(along[0], along[1]));
        let (z, turn) = ([0.0, 0.0, 1.0], n[2].clamp(-1.0, 1.0).acos());
        let half = [2.0, 2.0, 1.0];
        let slab = Body {
            kind: Kind::Block { half },
            axis: cross(z, n),
            angle: turn,
            at: [0, 1, 2].map(|i| place[i] + n[i] * (beside + half[2])),
        };
        let slab = slab.build(&mut b);
        let mut sides = [0; 2];
        for at in b.face_crossings(tower, slab).expect("looked") {
            let from = [0, 1, 2].map(|i| at[i] - place[i]);
            // Where on the wall, seen from there: the two lines lie in opposite quarters. (Other places are
            // on the other sides of the slab, or on other walls.)
            let whole = dot(cross(along[0], along[1]), n);
            let (u, v) = (
                dot(cross(from, along[1]), n) / whole,
                dot(cross(along[0], from), n) / whole,
            );
            if (dot(from, n) - beside).abs() < 1e-6 && u.abs() < 0.6 && v.abs() < 0.6 {
                sides[usize::from(u > 0.0)] += 1;
            }
        }
        assert!(
            sides.iter().all(|&n| n > 0),
            "twist {twist}, {beside} beside: {sides:?}"
        );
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

/// Two balls `gap` apart whose nearest places the kernel does not find.
fn misjudged_balls(gap: f64) -> (Body, Body) {
    let (r0, r1) = (5.069977258758969, 7.3607832561929);
    let way = unit([4.053997958688305, -5.638570292770375, -10.322022504313896]);
    let x = Body {
        axis: [-0.1792668759485175, 0.2854789546699001, 0.9414696774874058],
        angle: -2.929822214529349,
        ..still(Kind::Ball { r: r0 })
    };
    let y = Body {
        axis: [0.859592406597266, -0.10128464583544368, 0.5008416067364108],
        angle: 1.514732282119177,
        at: way.map(|c| c * (r0 + r1 + gap)),
        kind: Kind::Ball { r: r1 },
    };
    (x, y)
}

// Value: protects=the gap between two balls is the one there is, whichever way they are turned;
// fails_when=the kernel's nearest places are believed: it settles for 0.031 mm where the gap is 0.01, and
// `clearance(a, b) >= 0.03mm` passes; why_new=sixteen of 4000 random pairs of balls read so;
// seam=Crosser::nearer; no_claim=nearest places at an edge
#[test]
fn the_nearest_places_of_two_balls_are_found() {
    let gap = 0.01;
    let (x, y) = misjudged_balls(gap);
    let mut b = backend();
    let (p, q) = (x.build(&mut b), y.build(&mut b));
    for said in [b.distance(p, q), b.separation(p, q)] {
        let said = said.expect("told");
        assert!((said - gap).abs() < 1e-3, "{said}, and it is {gap}");
    }
}

// Value: protects=whether two balls are further apart than some gap below 0.001 mm; fails_when=such a gap is
// not told from nothing, or the kernel's nearest places are believed: two balls 0.0005 mm apart counted as
// further apart than 0.0006 mm; why_new=the gaps above are larger; seam=Crosser::may_be_within;
// no_claim=gaps below 0.0001 mm
#[test]
fn a_gap_of_half_a_thousandth_is_told_from_both_sides() {
    let mut r = Random(77);
    for k in 0..40 {
        let gap = [5e-4, 2e-4][k % 2];
        let (r0, r1, way) = (r.within(2.0, 9.0), r.within(2.0, 9.0), r.direction());
        let mut ball = |r1: f64, at: V| Body {
            kind: Kind::Ball { r: r1 },
            axis: r.direction(),
            angle: r.within(0.0, 6.0),
            at,
        };
        let (x, y) = if k < 2 {
            misjudged_balls(gap)
        } else {
            let x = ball(r0, [0.0; 3]);
            (x, ball(r1, way.map(|c| c * (r0 + r1 + gap))))
        };
        let mut b = backend();
        let (p, q) = (x.build(&mut b), y.build(&mut b));
        for (than, want) in [(0.8 * gap, true), (1.2 * gap, false)] {
            assert_eq!(
                b.separation_exceeds(p, q, than).expect("told"),
                want,
                "{k}: {gap} apart, asked for {than}\n{x:?}\n{y:?}"
            );
        }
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
            // (Where no boolean of the two is right, the two values it lies between.)
            let [low, high] = match b.common_volume(p, q) {
                Ok(common) => [common; 2],
                Err(e) => e.between.expect("common"),
            };
            assert!(
                low <= seen + off + 1e-3 && high >= seen - off - 1e-3,
                "{k}: they share {low} to {high}, and it is {seen} (give or take {off})"
            );
            assert!(high - low <= 0.02 * seen + 0.02, "{k}: {low} to {high}");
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
