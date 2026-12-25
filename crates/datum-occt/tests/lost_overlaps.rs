//! What two solids share is never lost, and never invented.
//!
//! OpenCascade intersects two solids face by face. Where two faces cross in a ring within both, it can
//! lose the line and say nothing: two rings one above the other shared nothing, and a fused ball and
//! post kept all of both. Here solids made of balls, cylinders, cones, rings and boxes are placed so
//! that they overlap, a little or nearly wholly, or miss each other by a known gap. Whether a point
//! lies in one of them has a formula, and a sum over that formula says what two of them share. No
//! kernel is asked for it.

mod common;

use std::f64::consts::TAU;

use common::splines::{drop, Spline};
use common::tessellated::read;
use datum_core::geom::{
    circle_outline, BooleanOp, GeometryBackend, Handle, OutlinePoint, PathSpec, PathSpecKind,
    ProfileAxis,
};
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
    /// The half of a ring where y > 0.
    HalfRing {
        r: f64,
        tube: f64,
    },
    /// A bar of an elliptic section (half its width and depth).
    Bar {
        wide: f64,
        deep: f64,
        h: f64,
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
            Kind::HalfRing { r, .. } => [0.0, r, 0.0],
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
            Kind::HalfRing { r, tube } => ((out - r).hypot(z) - tube).max(-y),
            Kind::Bar { wide, deep, h } => {
                (((x / wide).hypot(y / deep) - 1.0) * wide.min(deep)).max(z.abs() - h / 2.0)
            }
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
            Kind::Ring { r, tube } | Kind::HalfRing { r, tube } => r + tube,
            Kind::Bar { wide, deep, h } => wide.max(deep).hypot(h / 2.0),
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
            Kind::HalfRing { r, tube } => PI * PI * r * tube * tube,
            Kind::Oval { r, wide, high } => 2.0 * PI * PI * r * wide * high,
            Kind::Bar { wide, deep, h } => PI * wide * deep * h,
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
            Kind::HalfRing { r, tube } => {
                let circle = datum_core::geom::circle_outline((r, 0.0), tube).to_vec();
                let face = b.profile_outline(&circle).expect("circle");
                b.revolve_profile(face, ProfileAxis::Y, TAU / 2.0)
                    .expect("arc")
            }
            Kind::Bar { wide, deep, h } => {
                let face = b.profile_ellipse(wide, deep).expect("ellipse");
                let bar = b.extrude(face, h).expect("bar");
                b.translate(bar, 0.0, 0.0, -h / 2.0).expect("moved")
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

/// What `x` and `y` share is never told to be nothing.
fn check_not_nothing(name: &str, x: &Body, y: &Body) {
    let mut b = backend();
    let (want, _) = shared(x, y);
    assert!(want > 0.0, "{name}: they do not overlap");
    let (p, q) = (x.build(&mut b), y.build(&mut b));
    match b.common_volume(p, q) {
        Ok(common) => assert!(
            common > 0.5 * want,
            "{name}: they share {common}, and it is {want}"
        ),
        Err(e) => assert!(
            e.between.is_none_or(|[_, high]| high > 0.5 * want),
            "{name}: they share no more than {:?}, and it is {want}",
            e.between
        ),
    }
}

// Value: protects=a thin lens between two round solids is not told to be nothing, and no wrong solid is made
// of the two; fails_when=a result is believed in which the kernel laid an edge onto the far side of a ring
// and raised its tolerance to 12 mm: its volume read 0 where it could not be known, and the common of the
// two pins 0.029 mm³, 134 times too much; why_new=the lines are all there, so nothing else shows it;
// seam=require_ends, open_edges, checked_common; no_claim=whether the kernel can make these solids
#[test]
fn a_result_whose_faces_do_not_meet_their_edges_is_wrong() {
    let ring = |r: f64, tube: f64| still(Kind::Ring { r, tube });
    let ball = |r: f64, axis: V, degrees: f64, at: V| placed(Kind::Ball { r }, axis, degrees, at);
    let pin = |r: f64, h: f64, round: f64| Kind::Pin { r, h, round };
    let pairs = [
        (
            "a ball on a ring, 0.023 mm deep",
            ring(7.85, 1.38),
            ball(
                11.3,
                [0.581614192547, -0.057053196209, -0.811461560292],
                175.925279744203,
                [19.810822477, -1.070245736, -4.054066794],
            ),
        ),
        (
            "a ball on a ring, 0.0095 mm deep",
            ring(4.5, 3.24),
            ball(
                9.49,
                [0.433190508, -0.935495408, -1.286924068],
                124.465572582,
                [15.952715460, -0.639574806, -5.509373369],
            ),
        ),
        (
            "two pins, 0.005 mm deep",
            Body {
                at: [0.0, 0.0, 6.49],
                ..still(pin(6.25, 12.98, 3.1))
            },
            {
                // (Turned about its foot.)
                let (axis, degrees) = (
                    [0.935031638307, 0.136966221473, -0.327041418693],
                    113.469469283096,
                );
                let middle = turned([0.0, 0.0, 7.285], axis, f64::to_radians(degrees));
                let foot = [16.438186595, 7.557377713, 13.688827218];
                let at = [0, 1, 2].map(|i| foot[i] + middle[i]);
                placed(pin(7.88, 14.57, 6.1), axis, degrees, at)
            },
        ),
    ];
    for (name, x, y) in &pairs {
        check_not_nothing(name, x, y);
        check_honest(name, x, y);
        // And the volume of the two together counts it once.
        let mut b = backend();
        let (want, off) = shared(x, y);
        let (p, q) = (x.build(&mut b), y.build(&mut b));
        let both = b.compound(&[p, q]).expect(name);
        let twice: Vec<_> = b.volume_overlaps(both).expect(name);
        let (got, error) = twice
            .iter()
            .fold((0.0, 0.0), |(v, e), o| (v + o.volume, e + o.error));
        assert!(
            twice.iter().all(|o| o.unknown.is_none()) && (got - want).abs() <= error + off + 1e-4,
            "{name}: {got} +- {error} counts twice, and it is {want}\n{twice:?}"
        );
    }
}

// Value: protects=two bodies in one place, or a hair apart, share their volume, and no boolean of them holds
// it twice or not at all; fails_when=a common is believed to be empty because no two faces cross: `no
// collision` for two bars that share 424 mm³, and a fuse of both; why_new=the pairs above cross;
// seam=require_points; no_claim=whether the kernel can make these solids
#[test]
fn two_bodies_in_one_place_share_their_volume() {
    let bar = |wide: f64, deep: f64, h: f64| Kind::Bar { wide, deep, h };
    let ring = |r: f64, tube: f64| Kind::Ring { r, tube };
    let pin = |r: f64, h: f64, round: f64| Kind::Pin { r, h, round };
    let kinds = [
        (bar(3.0, 4.5, 10.0), [0.0; 3]),
        (bar(2.0, 5.0, 7.0), [4e-4, -3e-4, 2e-4]),
        (Kind::Cylinder { r: 3.35, h: 18.3 }, [3e-7, -6e-7, -7e-7]),
        (pin(4.0, 11.0, 1.0), [8e-4, 6e-4, -1e-4]),
        (pin(5.25, 11.0, 0.5), [0.0, 9e-4, 0.0]),
        (ring(6.0, 1.5), [5e-4, 0.0, -6e-4]),
        (Kind::Ball { r: 4.0 }, [1e-6, 0.0, 0.0]),
        (
            Kind::Cone {
                r0: 5.0,
                r1: 2.0,
                h: 6.0,
            },
            [0.0, 1e-4, 1e-4],
        ),
    ];
    for (k, (kind, at)) in kinds.into_iter().enumerate() {
        let (x, y) = (still(kind), Body { at, ..still(kind) });
        check_not_nothing(&format!("{k}"), &x, &y);
        check_honest(&format!("{k}"), &x, &y);
    }
}

// Value: protects=two half rings, one a little tilted, whose walls cross 0.07 mm beside an edge of their own;
// fails_when=what is not told there is taken for right: 22.9 mm³ were left of a cut that leaves 4.0, and
// 254 mm³ shared where it is 292; why_new=the lines above are clear of all edges; seam=beside_edges,
// require_told; no_claim=whether the kernel can make these solids
#[test]
fn a_line_beside_an_edge_is_told_by_the_volume() {
    let arc = Kind::HalfRing { r: 7.5, tube: 2.0 };
    let tilted = placed(
        arc,
        [-0.2522999352775576, 0.7168144236054669, -0.6500167880678949],
        0.5729577951308232,
        [-0.0009752106052614447, 0.00019949376811686256, 0.0000957419],
    );
    check_honest("half rings", &still(arc), &tilted);
}

// Value: protects=the measurement that wrong booleans are held against sees a lens 0.02 mm thick, on whatever
// side of a body it is; fails_when=it looks along a wall: 0 mm³, give or take 1e-12, of a lens of 0.006;
// why_new=the overlaps above are thicker; seam=LineSearch::facing, Overlap; no_claim=how closely
#[test]
fn a_thin_lens_is_measured_without_a_boolean() {
    let ring = |r: f64, tube: f64| still(Kind::Ring { r, tube });
    let ball = |r: f64, axis: V, degrees: f64, at: V| placed(Kind::Ball { r }, axis, degrees, at);
    let pin = Kind::Pin {
        r: 7.05,
        h: 18.65,
        round: 2.3,
    };
    for (body, other) in [
        (
            ring(8.38, 5.4),
            ball(
                9.58,
                [-0.197629502233, -0.107695275046, -0.974343013307],
                176.492723899487,
                [22.196367446, -1.076886075, -5.651960981],
            ),
        ),
        (
            ring(8.04, 5.03),
            ball(
                8.81,
                [-0.701583336263, -0.705370344218, -0.101160762037],
                136.625726997995,
                [20.517125020, 0.879554386, -5.913352041],
            ),
        ),
        (
            ring(6.5, 5.0),
            ball(
                9.5,
                [-0.047201218890, -0.998884774219, 0.001119271900],
                149.734255423689,
                [19.940496389, -0.859569468, -5.336362134],
            ),
        ),
        (
            still(pin),
            ball(
                8.09,
                [0.136641399250, 0.724284564192, -0.675826159662],
                140.068042542311,
                [-12.922614558, -5.219984199, 21.143343547 - 18.65 / 2.0],
            ),
        ),
    ] {
        let (want, off) = shared(&body, &other);
        let mut b = backend();
        let (p, q) = (body.build(&mut b), other.build(&mut b));
        let (got, error) = b.overlap(p, q).expect("measured");
        assert!(
            (got - want).abs() <= error + off + 0.02 * want,
            "{got} +- {error}, and it is {want} +- {off}\n{body:?}\n{other:?}"
        );
        assert!(error < 0.6 * want, "{got} +- {error} says nothing");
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
    // They share so little (0.00023 mm³) that the measurement is no surer of it than of nothing.
    let small = still(Kind::Ring {
        r: 8.78,
        tube: 5.22,
    });
    let oval = placed(
        Kind::Oval {
            r: 11.05,
            wide: 4.12,
            high: 2.85,
        },
        [0.001220708688, -0.782440639377, 0.622723980366],
        179.116335958243,
        [29.162962953, -0.315638919, 0.0],
    );
    check_not_nothing("a ring on an oval one", &small, &oval);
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
// (It asks the search that the C++ side has beside its kernel, for every line. What the Rust kernel makes of twisted walls
// is in `boolean_operands.rs`.)
#[cfg(not(feature = "rust-kernel"))]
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

// Value: protects=a flat face that lies exactly where two patches of a round one meet is seen to cross it;
// fails_when=pieces that only touch each other's end count as apart: each of the two leaves the face to the
// other, and the boolean of a ring cut at its middle was vouched for unseen; why_new=the bodies of the other
// tests meet beside such a border; seam=cross; no_claim=none
// (It asks the search that the C++ side has beside its kernel. The Rust kernel has none: that the volume of the two is right is
// asked by the other tests.)
#[cfg(not(feature = "rust-kernel"))]
#[test]
fn a_face_on_the_border_of_two_patches_crosses_them() {
    let mut b = backend();
    let ring = Kind::Ring { r: 10.0, tube: 3.0 };
    let half = [20.0, 20.0, 20.0];
    for (kind, size) in [
        (ring, 13.0),
        (Kind::Ball { r: 7.0 }, 7.0),
        (
            Kind::Oval {
                r: 10.0,
                wide: 3.0,
                high: 2.0,
            },
            13.0,
        ),
    ] {
        // A block that ends at z = 0, and one that ends at x = 0.
        for (axis, angle, at) in [
            ([0.0, 0.0, 1.0], 0.0, [0.0, 0.0, 20.0]),
            ([0.0, 1.0, 0.0], 0.25 * TAU, [20.0, 0.0, 0.0]),
        ] {
            let kind_of_block = Kind::Block { half };
            let (round, block) = (
                still(kind),
                Body {
                    kind: kind_of_block,
                    axis,
                    angle,
                    at,
                },
            );
            let (round, block) = (round.build(&mut b), block.build(&mut b));
            let places = b.face_crossings(round, block).expect("looked");
            let c = if at[2] > 0.0 { 2 } else { 0 };
            assert!(!places.is_empty(), "{kind:?} at {at:?}");
            assert!(places
                .iter()
                .all(|p| p[c].abs() < 1e-6 && p[(c + 1) % 3].abs() < size + 1e-6));
        }
    }
}

// Value: protects=the distance of a body whose edges are offset curves is told, and by the own search too;
// fails_when=such an edge cannot be read: it stood everywhere, and every distance to the body was
// INDETERMINATE; why_new=no other test asks the search for such edges; seam=bezier_spans; no_claim=none
#[test]
fn the_distance_of_an_offset_wall_is_told() {
    let mut b = backend();
    // An ellipse grown by 0.4 mm in a pocket of the same shape grown by 1.1 mm: 0.7 mm apart all round.
    let ellipse = b.profile_ellipse(18.0, 12.0).expect("ellipse");
    let lip = b.offset_profile(ellipse, 0.4).expect("offset");
    let lip = b.extrude(lip, 4.0).expect("lip");
    let hole = b.offset_profile(ellipse, 1.1).expect("offset");
    let hole = b.extrude(hole, 10.0).expect("tool");
    let hole = b.translate(hole, 0.0, 0.0, -3.0).expect("placed");
    let frame = Kind::Block {
        half: [30.0, 25.0, 3.0],
    };
    let frame = still(frame).build(&mut b);
    let frame = b.cut(frame, hole).expect("frame");
    for (x, y) in [(lip, frame), (frame, lip)] {
        let gap = b.separation(x, y).expect("told");
        assert!((gap - 0.7).abs() < 2e-3, "{gap}");
        assert!(b.separation_exceeds(x, y, 0.69).expect("told"));
        assert!(!b.separation_exceeds(x, y, 0.71).expect("told"));
        assert_eq!(b.common_volume(x, y).expect("told"), 0.0);
        let own = b.nearer_than(x, y, 1.0).expect("looked");
        assert!(own.is_some_and(|own| (own - 0.7).abs() < 2e-3), "{own:?}");
    }
    // And one that is far away does not spoil what a fuse of the two holds.
    let far = Body {
        at: [60.0, 0.0, 2.0],
        ..still(Kind::Ball { r: 3.0 })
    }
    .build(&mut b);
    let both = b.fuse(lip, far).expect("both");
    let want = b.volume(lip).expect("lip") + b.volume(far).expect("ball");
    assert!((b.volume(both).expect("volume") - want).abs() < 1e-3);
}

// Value: protects=the distance of a wall round a drop, one patch that closes on itself, is told on its round
// side and at the corner where it begins and ends; fails_when=a seam counts as smooth whatever its corner
// (the search says 4 mm where it is 2), or the patch, which has no mean normal, is cut along the one it is
// given: the search never ended, and the distance was INDETERMINATE; why_new=every other wall is cut at its
// knots; seam=Crosser::Faces::smooth, blind; no_claim=none
#[test]
fn a_wall_that_closes_on_itself_is_measured_all_round() {
    let mut b = backend();
    // From the corner at (0, 0) round by (15, 0) and back.
    let poles = [[0.0, 0.0], [20.0, -14.0], [20.0, 14.0], [0.0, 0.0]];
    let outline = Spline {
        poles: poles.map(|[x, y]| [x, y, 1.0]).to_vec(),
        inner: Vec::new(),
    };
    let drop = read(&mut b, &drop(&outline, 10.0));
    for (x, gap) in [(-3.0, 2.0), (20.0, 4.0)] {
        let pin = Body {
            kind: Kind::Cylinder { r: 1.0, h: 30.0 },
            axis: [1.0, 0.0, 0.0],
            angle: 0.25 * TAU,
            at: [x, 0.0, 5.0],
        };
        let pin = pin.build(&mut b);
        assert!((b.separation(drop, pin).expect("told") - gap).abs() < 1e-6);
        let own = b.nearer_than(drop, pin, 2.0 * gap).expect("looked");
        assert!(own.is_some_and(|own| (own - gap).abs() < 2e-3), "{own:?}");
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

/// The distance of `x` and `y` is `gap` (mm), whoever asks.
fn check_gap(name: &str, b: &mut OcctBackend, p: Handle, q: Handle, gap: f64) {
    for said in [b.distance(p, q), b.separation(p, q)] {
        let said = said.expect(name);
        assert!((said - gap).abs() < 1e-3, "{name}: {said}, and it is {gap}");
    }
    for (than, want) in [(gap - 2e-3, true), (gap + 2e-3, false)] {
        assert_eq!(
            b.separation_exceeds(p, q, than).expect(name),
            want,
            "{name}: {gap} apart, asked for {than}"
        );
    }
}

// Value: protects=the gap where one body is nearest at an edge, the rim of a pin beside a cone, a barrel or
// another round body; fails_when=the kernel's nearest places are believed there: it goes from rim to rim and
// misses the flank (9.01 mm for 8.93), or settles 0.16 mm too far, and `clearance(a, b) >= 9mm` passes;
// why_new=the nearest places of the balls above lie within their faces; seam=edge_comes_near; no_claim=none
#[test]
fn the_nearest_places_on_an_edge_are_found() {
    let mut b = backend();
    let cone = still(Kind::Cone {
        r0: 6.75,
        r1: 1.0,
        h: 8.0,
    });
    let post = Body {
        at: [8.5, 9.8, 11.7],
        ..still(Kind::Cylinder { r: 4.0, h: 7.0 })
    };
    // From the flank, a line in the plane of both axes, to the lower rim.
    let (x, z) = (8.5f64.hypot(9.8) - 4.0 - 6.75, 11.7 - 3.5 + 4.0);
    let gap = (x * 8.0 + z * 5.75) / 5.75f64.hypot(8.0);
    let (p, q) = (cone.build(&mut b), post.build(&mut b));
    check_gap("a post above a cone", &mut b, p, q, gap);

    // A barrel, and a bar of an elliptic section askew beside it.
    let (r0, r1, h) = (3.192676303772093, 5.635971521231353, 4.537761405815369);
    let point = |x: f64, y: f64, arc_through| OutlinePoint {
        at: (x, y),
        arc_through,
    };
    let outline = [
        point(r0, 0.0, None),
        point(r1, 0.0, Some((r1 + 1.0, h / 2.0))),
        point(r1, h, None),
        point(r0, h, Some((r0 - 1.0, h / 2.0))),
    ];
    let face = b.profile_outline(&outline).expect("outline");
    let barrel = b
        .revolve_profile(face, ProfileAxis::Y, TAU)
        .expect("barrel");
    let bar = placed(
        Kind::Bar {
            wide: 7.028391324956613 / 2.0,
            deep: 7.1033274455988025 / 2.0,
            h: 4.739798070477381,
        },
        [-0.4704920988502297, 0.10604460647454446, 0.8760089761852698],
        83.80703523769123,
        [5.806620084879963, -13.92925094792515, -2.1644169311352286],
    )
    .build(&mut b);
    // (Two points of the formulas are 5.59885 mm apart: on the bulge and on the rim.)
    check_gap("a bar beside a barrel", &mut b, barrel, bar, 5.59885);

    // Pins somewhere beside a round body: nearer than the nearest of many points of their rims to it never.
    let mut r = Random(11);
    for k in 0..40 {
        let kind = match k % 4 {
            0 => Kind::Cone {
                r0: r.within(4.0, 8.0),
                r1: r.within(0.5, 3.0),
                h: r.within(3.0, 10.0),
            },
            1 => Kind::Ring {
                r: r.within(5.0, 9.0),
                tube: r.within(1.0, 4.0),
            },
            2 => Kind::Cylinder {
                r: r.within(2.0, 8.0),
                h: r.within(3.0, 12.0),
            },
            _ => Kind::Ball {
                r: r.within(2.0, 8.0),
            },
        };
        let body = placed(kind, r.direction(), r.within(0.0, 180.0), [0.0; 3]);
        let (radius, h) = (r.within(1.0, 6.0), r.within(2.0, 10.0));
        let way = r.direction();
        let far = body.reach() + radius.hypot(h / 2.0) + r.within(0.2, 6.0);
        let pin = placed(
            Kind::Cylinder { r: radius, h },
            r.direction(),
            r.within(0.0, 180.0),
            way.map(|c| c * far),
        );
        let on_rim = |f: f64, end: f64| {
            let own = [radius * f.cos(), radius * f.sin(), end * h / 2.0];
            let p = turned(own, pin.axis, pin.angle);
            body.distance([0, 1, 2].map(|i| p[i] + pin.at[i]))
        };
        let mut near = f64::INFINITY;
        for end in [-1.0, 1.0] {
            let step = TAU / 720.0;
            let best = (0..720)
                .map(|i| f64::from(i) * step)
                .min_by(|f, g| on_rim(*f, end).total_cmp(&on_rim(*g, end)))
                .expect("a rim");
            for i in -200..=200 {
                near = near.min(on_rim(best + step * f64::from(i) / 200.0, end));
            }
        }
        let (p, q) = (body.build(&mut b), pin.build(&mut b));
        let said = b.separation(p, q).expect("told");
        assert!(
            said <= near + 1e-4,
            "{k}: {said}, and a rim comes within {near}\n{body:?}\n{pin:?}"
        );
        assert!(
            !b.separation_exceeds(p, q, near + 1e-3).expect("told"),
            "{k}: further apart than {near}\n{body:?}\n{pin:?}"
        );
    }
}

/// A coil spring of `turns` turns along Z, its middle line `radius` from the axis and 5 mm higher a turn.
fn coil(b: &mut OcctBackend, radius: f64, wire: f64, turns: f64) -> Handle {
    let steps = (24.0 * turns) as u32;
    let points = (0..=steps)
        .map(|i| {
            let f = TAU * turns * f64::from(i) / f64::from(steps);
            (radius * (f.cos() - 1.0), radius * f.sin(), 5.0 / TAU * f)
        })
        .collect();
    let circle = datum_core::geom::circle_outline((0.0, 0.0), wire).to_vec();
    let face = b.profile_outline(&circle).expect("circle");
    let kind = PathSpecKind::Helix {
        radius,
        pitch: 5.0,
        turns,
    };
    let spring = b.sweep(face, &PathSpec { kind, points }).expect("coil");
    b.translate(spring, radius, 0.0, 0.0).expect("moved")
}

// Value: protects=how long the gap between two nested springs takes to tell, which are as near all along;
// fails_when=pieces are told apart along a few fixed axes, or cut where that does not help: four times the
// looks, and seven times the time of the kernel; why_new=no other test counts them; seam=hulls_apart,
// come_near; no_claim=seconds
#[test]
fn the_gap_of_nested_springs_takes_few_looks() {
    struct Limit;
    impl Drop for Limit {
        fn drop(&mut self) {
            datum_occt::limit_crossing_looks(0);
        }
    }
    let _whole = Limit;
    let mut b = backend();
    let (outer, inner) = (coil(&mut b, 10.0, 1.0, 3.0), coil(&mut b, 6.0, 0.7, 3.0));
    datum_occt::limit_crossing_looks(80_000);
    let gap = b.separation(outer, inner).expect("told in time");
    assert!((gap - 2.3).abs() < 2e-3, "{gap}");
}

// Value: protects=the box of a turned body is as large as the body, so that two that stand clear of each other
// are not measured against each other; fails_when=it is that of the corners of the box of its outline: 40 %
// of the outline too wide, and two vases 6 mm apart took 30 s; why_new=that a box holds its body does not
// show it; seam=tight_face_box; no_claim=none
#[test]
fn the_box_of_a_turned_body_is_no_larger_than_it_is() {
    let mut r = Random(3);
    for k in 0..20 {
        let (radius, wide, high) = (r.within(6.0, 20.0), r.within(1.0, 5.0), r.within(1.0, 8.0));
        let oval = Kind::Oval {
            r: radius,
            wide,
            high,
        };
        let (axis, degrees) = (r.direction(), r.within(0.0, 180.0));
        let body = placed(oval, axis, degrees, [1.0, -2.0, 3.0]);
        let mut b = backend();
        let h = body.build(&mut b);
        let seen = b.measure_bbox(h).expect("box");
        for c in 0..3 {
            // How far a ring reaches along a direction that leans by this much out of its axis.
            let mut way = [0.0; 3];
            way[c] = 1.0;
            let up = turned(way, body.axis, -body.angle)[2];
            let flat = (1.0 - up * up).sqrt();
            let reach = radius * flat + (wide * flat).hypot(high * up);
            for (got, want) in [
                (-seen.min[c], reach - body.at[c]),
                (seen.max[c], reach + body.at[c]),
            ] {
                assert!(
                    got > want - 1e-6 && got < want + 0.001 * body.reach(),
                    "{k}: it reaches {want}, and the box {got}\n{body:?}"
                );
            }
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

// Value: protects=the gap of parts that fit into each other with the same play everywhere is told: a disc in a
// ring, a ball in its socket, a ring in its groove, in any pose, in the middle or a little beside it; fails_when=
// the search for the nearest places cuts such faces up until its looks are used up (a disc of 300 mm with
// 0.02 mm of play, 400 balls in their sockets: INDETERMINATE for a right design); why_new=the known gaps of the
// other pairs are at one place; seam=Carrier::apart, limit_crossing_looks; no_claim=walls that are no plane,
// cylinder, cone, ball or ring
#[test]
fn a_play_that_is_the_same_everywhere_is_told() {
    struct Limit;
    impl Drop for Limit {
        fn drop(&mut self) {
            datum_occt::limit_crossing_looks(0);
        }
    }
    let _whole = Limit;
    datum_occt::limit_crossing_looks(60_000);
    let mut r = Random(11);
    let ring = |b: &mut OcctBackend, radius: f64, tube: f64| {
        let outline = circle_outline((radius, 0.0), tube).to_vec();
        let face = b.profile_outline(&outline).expect("circle");
        b.revolve_profile(face, ProfileAxis::Y, TAU).expect("ring")
    };
    for (what, play) in [0, 1, 2]
        .into_iter()
        .flat_map(|what| [0.02, 0.2].map(|play| (what, play)))
    {
        let mut b = backend();
        // What fits, what is taken out for it, and the block that is taken from.
        let [part, room, block] = match what {
            0 => {
                let room = b.cylinder(300.0 + 2.0 * play, 24.0).unwrap();
                [
                    b.cylinder(300.0, 20.0).unwrap(),
                    b.translate(room, 0.0, 0.0, -2.0).unwrap(),
                    b.cylinder(340.0, 20.0).unwrap(),
                ]
            }
            1 => {
                let block = b.box3(100.0, 100.0, 50.0).unwrap();
                [
                    b.sphere(60.0).unwrap(),
                    b.sphere(60.0 + 2.0 * play).unwrap(),
                    b.translate(block, -50.0, -50.0, -50.0).unwrap(),
                ]
            }
            _ => {
                let block = b.cylinder(100.0, 10.0).unwrap();
                [
                    ring(&mut b, 30.0, 4.0),
                    ring(&mut b, 30.0, 4.0 + play),
                    b.translate(block, 0.0, 0.0, -10.0).unwrap(),
                ]
            }
        };
        let block = b
            .construct(BooleanOp::Cut, &[block, room])
            .expect("the room");
        for beside in [0.0, 0.5 * play] {
            // (The ring goes deeper into its groove: again it is as near all round.)
            let way = if what == 2 {
                [0.0, 0.0, -beside]
            } else {
                [beside, 0.0, 0.0]
            };
            let (axis, turn) = (r.direction(), r.within(0.0, TAU));
            let at = [0; 3].map(|_| r.within(-200.0, 200.0));
            let moved = b.translate(part, way[0], way[1], way[2]).unwrap();
            let [x, y] = [moved, block].map(|h| b.locate(h, axis, turn, at).expect("placed"));
            let is = b.separation(x, y);
            let told = format!("{what}, play {play}, {beside} beside: {is:?}");
            assert!(
                is.is_ok_and(|is| (is - play + beside).abs() < 1e-5),
                "{told}"
            );
            assert_eq!(b.separation_exceeds(x, y, 0.4 * play), Ok(true), "{told}");
            assert_eq!(b.separation_exceeds(x, y, 1.1 * play), Ok(false), "{told}");
        }
    }
}
