//! `GeometryBackend::ray_hits` reports EVERY crossing of a ray with a free-form face, however many
//! spans the face has and however narrow the opening the ray passes (issue #53), and what a proof
//! made of it: the length a straight `rail`'s tenon is held in its groove.
use std::f64::consts::PI;
use std::io::Read;
use std::path::Path;

use datum_core::assembly::{build_graph, loose_parts, solve, ClaimKind};
use datum_core::discharge::Status::{self, Fail, Indeterminate, Pass};
use datum_core::geom::{
    lower, BSplineCurve3, BSplineSurface, BrepCoedge, BrepCurve, BrepDesc, BrepEdge, BrepFace,
    BrepFrame, BrepLoop, BrepShell, BrepSolid, BrepSurface, BrepVertex, GeometryBackend, Handle,
    PointClass,
};
use datum_core::ir::Design;
use datum_core::pipeline::{compile, compile_path};
use datum_core::retention::prove_retention;
use datum_occt::OcctBackend;

/// The length of every wall here, mm.
const LEN: f64 = 100.0;

/// The outline of a wall: `y` over `x` from 0 to [`LEN`], one cubic B-spline with evenly spaced
/// simple knots. Its poles lie at the Greville abscissae, so `x` is the parameter.
struct Outline {
    knots: Vec<f64>,
    x: Vec<f64>,
    y: Vec<f64>,
}

impl Outline {
    /// From `y0` on straight with the slope `slope`, the poles between `opening` moved by `rise`.
    fn new(spans: usize, y0: f64, slope: f64, rise: f64, opening: std::ops::Range<f64>) -> Outline {
        let knots: Vec<f64> = (0..=spans).map(|i| LEN * i as f64 / spans as f64).collect();
        let x: Vec<f64> = (0..spans + 3)
            .map(|i| (1..=3).map(|k| flat(&knots, i + k)).sum::<f64>() / 3.0)
            .collect();
        let bump = |x: &f64| if opening.contains(x) { rise } else { 0.0 };
        let y = x.iter().map(|x| y0 + slope * x + bump(x)).collect();
        Outline { knots, x, y }
    }

    /// Its `y` at `x`, by de Boor's algorithm.
    fn at(&self, x: f64) -> f64 {
        let spans = self.knots.len() - 1;
        let k = ((x / LEN * spans as f64).floor().max(0.0) as usize).min(spans - 1) + 3;
        let mut d: [f64; 4] = std::array::from_fn(|j| self.y[k - 3 + j]);
        for r in 1..=3 {
            for j in (r..=3).rev() {
                let (a, b) = (
                    flat(&self.knots, k - 3 + j),
                    flat(&self.knots, k + 1 + j - r),
                );
                let t = (x - a) / (b - a);
                d[j] = (1.0 - t) * d[j - 1] + t * d[j];
            }
        }
        d[3]
    }

    fn mults(&self) -> Vec<u32> {
        let last = self.knots.len() - 1;
        let mult = |i| if i == 0 || i == last { 4 } else { 1 };
        (0..=last).map(mult).collect()
    }
}

/// Knot `i` of the clamped cubic with these distinct knots.
fn flat(knots: &[f64], i: usize) -> f64 {
    knots[i.saturating_sub(3).min(knots.len() - 1)]
}

/// The solid between the outline and `y = y1`, from `z0` to `z1`: a prism whose wall along the
/// outline is ONE face.
fn jaw(outline: &Outline, y1: f64, z0: f64, z1: f64) -> BrepDesc {
    let (first, last) = (outline.y[0], *outline.y.last().unwrap());
    let corners = [[0.0, first], [LEN, last], [LEN, y1], [0.0, y1]];
    let mut d = BrepDesc::default();
    for z in [z0, z1] {
        d.vertices.extend(corners.map(|[x, y]| BrepVertex {
            point: [x, y, z],
            tolerance: 1e-7,
        }));
    }
    let mut edge = |start: usize, end: usize, curve: Option<BrepCurve>| {
        let (a, b) = (d.vertices[start].point, d.vertices[end].point);
        let to: [f64; 3] = std::array::from_fn(|i| b[i] - a[i]);
        let len = to.iter().map(|v| v * v).sum::<f64>().sqrt();
        d.edges.push(BrepEdge {
            range: [0.0, if curve.is_some() { LEN } else { len }],
            curve: curve.or(Some(BrepCurve::Line {
                origin: a,
                dir: to.map(|v| v / len),
            })),
            start,
            end,
            tolerance: 1e-7,
        });
    };
    // 0 .. 4 round the bottom, 4 .. 8 round the top, 8 .. 12 upright.
    for (z, from) in [(z0, 0), (z1, 4)] {
        let wall = BSplineCurve3 {
            degree: 3,
            poles: outline
                .x
                .iter()
                .zip(&outline.y)
                .map(|(x, y)| [*x, *y, z])
                .collect(),
            weights: None,
            knots: outline.knots.clone(),
            mults: outline.mults(),
            periodic: false,
        };
        edge(from, from + 1, Some(BrepCurve::BSpline(wall)));
        for i in 1..4 {
            edge(from + i, from + (i + 1) % 4, None);
        }
    }
    for i in 0..4 {
        edge(i, i + 4, None);
    }
    let plane = |origin: [f64; 3], x: [f64; 3], y: [f64; 3]| BrepSurface::Plane {
        frame: BrepFrame {
            origin,
            x,
            y,
            z: std::array::from_fn(|i| {
                let (j, k) = ((i + 1) % 3, (i + 2) % 3);
                x[j] * y[k] - x[k] * y[j]
            }),
        },
    };
    let mut face = |surface, edges: Vec<(usize, bool)>| {
        let use_of = |(edge, reversed)| BrepCoedge {
            edge,
            reversed,
            pcurve: None,
        };
        d.faces.push(BrepFace {
            surface,
            reversed: false,
            loops: vec![BrepLoop {
                coedges: edges.into_iter().map(use_of).collect(),
            }],
            tolerance: 1e-7,
        });
    };
    let (ex, ey, ez) = ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]);
    face(
        plane([0.0, 0.0, z0], ey, ex),
        (0..4).rev().map(|i| (i, true)).collect(),
    );
    face(
        plane([0.0, 0.0, z1], ex, ey),
        (4..8).map(|i| (i, false)).collect(),
    );
    for i in 0..4 {
        let ([ax, ay], [bx, by]) = (corners[i], corners[(i + 1) % 4]);
        let side = (bx - ax).hypot(by - ay);
        let surface = if i == 0 {
            let wall = outline.x.iter().zip(&outline.y);
            BrepSurface::BSpline(BSplineSurface {
                u_degree: 3,
                v_degree: 1,
                nu: outline.x.len(),
                nv: 2,
                poles: wall
                    .flat_map(|(x, y)| [[*x, *y, z0], [*x, *y, z1]])
                    .collect(),
                weights: None,
                u_knots: outline.knots.clone(),
                u_mults: outline.mults(),
                v_knots: vec![0.0, z1 - z0],
                v_mults: vec![2, 2],
                u_periodic: false,
                v_periodic: false,
            })
        } else {
            plane([ax, ay, z0], [(bx - ax) / side, (by - ay) / side, 0.0], ez)
        };
        face(
            surface,
            vec![
                (i, false),
                (8 + (i + 1) % 4, false),
                (4 + i, true),
                (8 + i, true),
            ],
        );
    }
    d.shells.push(BrepShell {
        faces: (0..6).collect(),
        closed: true,
    });
    d.solids.push(BrepSolid { shells: vec![0] });
    d
}

fn built(b: &mut OcctBackend, desc: &BrepDesc) -> Handle {
    let h = b.brep_rebuild(desc).unwrap();
    assert!(b.brep_check_valid(h).unwrap());
    h
}

/// Whether a point lies in the material.
type Inside<'a> = &'a dyn Fn([f64; 3]) -> bool;

/// Where the ray enters and leaves what `inside` says is material: looked at every 0.01 mm up to
/// `far`, each change halved down.
fn truth(ray: &[f64; 6], far: f64, inside: Inside) -> Vec<f64> {
    let at = |t: f64| inside(std::array::from_fn(|i| ray[i] + t * ray[i + 3]));
    let steps = (far / 0.01) as usize;
    let mut before = at(0.0);
    let mut out = Vec::new();
    for k in 1..=steps {
        let (mut a, mut b) = (0.01 * (k - 1) as f64, 0.01 * k as f64);
        let now = at(b);
        if now != before {
            while b - a > 1e-10 {
                let m = 0.5 * (a + b);
                if at(m) == before {
                    a = m;
                } else {
                    b = m;
                }
            }
            out.push(a);
            before = now;
        }
    }
    out
}

fn same(a: &[f64], b: &[f64], within: f64) -> bool {
    a.len() == b.len() && a.iter().zip(b).all(|(a, b)| (a - b).abs() <= within)
}

/// A ray from `from` in the direction `(cos, sin)` of `angle` in the plane of the outline.
fn along([x, y]: [f64; 2], z: f64, angle: f64) -> [f64; 6] {
    [x, y, z, angle.cos(), angle.sin(), 0.0]
}

#[test]
fn a_ray_along_a_long_spline_wall_crosses_every_opening() {
    // Value: protects=a ray reports every face it crosses, on a wall of any number of spans, at
    // both ends of an opening however narrow; fails_when=crossings are looked for on a mesh laid
    // over the whole face (a 1.5 mm opening in a 100 mm wall is left but never entered, or neither);
    // why_new=issue #53; seam=none; no_claim=openings narrower than 0.01 mm along the ray, which
    // the sampled truth does not see either
    let mut b = OcctBackend::new();
    let (mut rays_cast, mut openings) = (0, 0);
    for spans in [1, 25, 100, 200, 400] {
        for opening in [50.3..50.9, 60.4..61.6, 60.8..62.0, 71.1..74.1] {
            let outline = Outline::new(spans, 1.7, -0.001, 0.6, opening.clone());
            let h = built(&mut b, &jaw(&outline, 7.0, 6.0, 8.0));
            let inside = |[x, y, z]: [f64; 3]| {
                (0.0..=LEN).contains(&x) && (6.0..=8.0).contains(&z) && y > outline.at(x) && y < 7.0
            };
            let mut rays = Vec::new();
            for y in [
                1.601, 1.65, 1.701, 1.75, 1.8, 1.9, 2.0, 2.1, 2.2, 2.25, 2.3, 4.0,
            ] {
                rays.extend([-0.002, 0.0, 0.003].map(|a| along([-10.0, y], 7.3, a)));
                rays.push(along([110.0, y], 6.4, PI + 0.001));
            }
            // From the opening's side, square to the wall and slanted.
            for x in [10.0, 50.6, 61.0, 61.5, 72.0, 99.0] {
                rays.extend([0.5 * PI, 0.4 * PI, 0.9 * PI].map(|a| along([x, -1.0], 6.7, a)));
            }
            let hits = b.ray_hits(h, &rays).unwrap();
            for (ray, got) in rays.iter().zip(hits) {
                let want = truth(ray, 125.0, &inside);
                assert!(
                    same(&got, &want, 1e-6),
                    "{spans} spans, opening {opening:?}, ray {ray:?}: {got:?}, really {want:?}"
                );
                openings += usize::from(want.len() == 4);
            }
            rays_cast += rays.len();
        }
    }
    assert!(
        openings > 300,
        "{openings} of {rays_cast} rays pass an opening"
    );
}

#[test]
fn a_face_on_a_part_of_a_long_wall_is_crossed_where_it_is() {
    // Value: protects=a face that covers a few spans of a surface, whose other spans the ray caster
    // leaves out, shows the same crossings as the surface has there, up to the face's own ends;
    // fails_when=the spans are cut short (a crossing near an end is lost) or keep other parameters
    // (all are); why_new=the whole surface was unpacked for every small face on it, half a gigabyte
    // for one of 1000 x 1000 poles (review of the fix of issue #53); seam=none; no_claim=the memory
    let mut b = OcctBackend::new();
    let outline = Outline::new(400, 1.7, -0.001, 0.6, 60.4..61.6);
    let wall = built(&mut b, &jaw(&outline, 7.0, 6.0, 8.0));
    for (x0, x1) in [(60.0, 62.0), (60.95, 61.05), (0.0, 0.3), (99.8, 100.0)] {
        let slab = b.box3(x1 - x0, 20.0, 20.0).unwrap();
        let slab = b.translate(slab, x0, -5.0, 0.0).unwrap();
        let slice = b.intersect(wall, slab).unwrap();
        for step in 0..=40 {
            let x = x0 + 1e-4 + (x1 - x0 - 2e-4) * f64::from(step) / 40.0;
            let got = &b
                .ray_hits(slice, &[along([x, -3.0], 7.0, PI / 2.0)])
                .unwrap()[0];
            let really = [outline.at(x) + 3.0, 10.0];
            assert!(
                same(got, &really, 1e-6),
                "x = {x}: {got:?}, really {really:?}"
            );
        }
        for x in [x0 - 1e-3, x1 + 1e-3] {
            let got = &b
                .ray_hits(slice, &[along([x, -3.0], 7.0, PI / 2.0)])
                .unwrap()[0];
            assert!(got.is_empty(), "beside the slice at x = {x}: {got:?}");
        }
    }
}

#[test]
fn points_beside_an_opening_are_told_inside_from_outside() {
    // Value: protects=whether a point lies in the material is right beside an opening in a long
    // spline wall (`datum inspect --ray` reads the stretches between two crossings with it);
    // fails_when=the kernel's own classifier is believed, which looks for the nearest face with the
    // crossings of issue #53 (void in the opening is material, the wall behind it is void);
    // why_new=issue #53; seam=none; no_claim=points within 1e-4 mm of the wall
    let mut b = OcctBackend::new();
    let (mut asked, mut void) = (0, 0);
    for spans in [100, 200, 400] {
        for opening in [55.0..56.2, 61.4..63.8, 72.3..73.5] {
            let outline = Outline::new(spans, 1.7, -0.001, 0.6, opening.clone());
            let h = built(&mut b, &jaw(&outline, 7.0, 6.0, 8.0));
            let mut points = Vec::new();
            for i in 0..60 {
                let x = opening.start - 1.5 + 0.1 * f64::from(i);
                for y in [1.57, 1.65, 1.8, 2.0, 2.15, 2.4, 4.7] {
                    points.push([x, y, 6.313]);
                }
            }
            points.retain(|[x, y, _]| (y - outline.at(*x)).abs() > 1e-4);
            let classes = b.classify_points(h, &points, 1e-6).unwrap();
            for (p, class) in points.iter().zip(classes) {
                let want = if p[1] > outline.at(p[0]) {
                    PointClass::Inside
                } else {
                    PointClass::Outside
                };
                assert_eq!(class, want, "{spans} spans, opening {opening:?}, {p:?}");
                void += usize::from(want == PointClass::Outside && p[1] > 1.7);
            }
            asked += points.len();
        }
    }
    assert!(void > 100, "{void} of {asked} points lie in an opening");
}

#[test]
fn a_notch_beside_an_edge_on_the_wall_is_seen() {
    // Value: protects=an edge that lies ON a spline wall of the region and passes a notch in it is not in the
    // region; fails_when=where no ray tells anything along the wall, the middle of the edge speaks for all of
    // it; why_new=the edges below cross their openings, none runs along a wall; seam=add_crossings;
    // no_claim=notches narrower than the tolerance of a region
    let mut b = OcctBackend::new();
    let outline = Outline::new(100, 1.7, -0.001, 0.6, 61.4..63.8);
    let wall = built(&mut b, &jaw(&outline, 7.0, 6.0, 8.0));
    let slot = b.box3(10.0, 0.78, 0.01).unwrap();
    let slot = b.translate(slot, 20.0, 1.0, 6.955).unwrap();
    let region = b.cut(wall, slot).unwrap();
    // Two of its upright edges pass the notch, the one on the wall and the one 0.0003 mm behind it.
    let bar = b.box3(0.3, 0.5, 1.0).unwrap();
    let bar = b.translate(bar, 25.0, outline.at(25.0), 6.5).unwrap();
    assert_eq!(b.edges_in_region(bar, wall).unwrap(), 12);
    assert_eq!(b.edges_in_region(bar, region).unwrap(), 10);
}

#[test]
fn a_ball_in_an_opening_is_clear_of_the_walls() {
    // Value: protects=a small body in a narrow opening of a spline wall is not inside the material, and has
    // the gap to the wall that it has; fails_when=the kernel's classifier alone says on which side of the
    // wall it is: it steps over the opening, and the clearance reads 0; why_new=issue #63: `separation`
    // still asked the kernel; seam=holds_inside, SolidSide; no_claim=how far the wall is
    let mut b = OcctBackend::new();
    let outline = Outline::new(100, 1.7, -0.001, 0.6, 61.4..63.8);
    let wall = built(&mut b, &jaw(&outline, 7.0, 6.0, 8.0));
    let ball = b.sphere(0.04).unwrap();
    for x in [62.5, 62.7] {
        let at = [x, 2.15, 6.9];
        let near = (0..=100_000)
            .map(|i| outline.at(LEN * f64::from(i) / 1e5))
            .zip(0..=100_000)
            .map(|(y, i)| (LEN * f64::from(i) / 1e5 - at[0]).hypot(y - at[1]))
            .fold(f64::INFINITY, f64::min)
            - 0.02;
        let here = b.translate(ball, at[0], at[1], at[2]).unwrap();
        let said = b.separation(here, wall).unwrap();
        assert!(
            (said - near).abs() < 1e-3,
            "x = {x}: {said}, and it is {near}"
        );
        assert!(b.separation_exceeds(here, wall, 1e-6).unwrap(), "x = {x}");
        assert!(b.common_volume(here, wall).unwrap() < 1e-9, "x = {x}");
    }
}

#[test]
fn an_edge_across_an_opening_is_not_in_the_region() {
    // Value: protects=the edges `fillet_in` and `chamfer_in` round, and the faces a load acts on, lie in
    // the region over their whole length; fails_when=where an edge leaves the region is asked of the
    // kernel, which steps over an opening of 2.4 mm in a wall of 100 mm: the edge across it is picked,
    // and both faces beside it; why_new=issue #63: these asked the kernel after `ray_hits` no longer
    // did; seam=RegionSolid; no_claim=none
    let mut b = OcctBackend::new();
    let bar = b.box3(80.0, 0.3, 0.3).unwrap();
    let mut left_out = 0;
    for opening in [55.0..56.2, 61.4..63.8] {
        let outline = Outline::new(100, 1.7, -0.001, 0.6, opening.clone());
        let region = built(&mut b, &jaw(&outline, 7.0, 6.0, 8.0));
        let crest = (1000..=9000)
            .map(|i| outline.at(LEN * f64::from(i) / 1e4))
            .fold(0.0, f64::max);
        for y in [1.75, 1.9, 2.05, 2.4] {
            // Its two lower and its two upper edges along the wall; the samples lie beside the opening.
            let at = b.translate(bar, 10.0, y, 6.5).unwrap();
            let (lower, upper) = (crest < y, crest < y + 0.3);
            let edges = 8 + 2 * (usize::from(lower) + usize::from(upper));
            let faces = 2 + 3 * usize::from(lower && upper) + usize::from(upper);
            let what = format!("opening {opening:?} up to {crest}, y = {y}");
            assert_eq!(b.edges_in_region(at, region).unwrap(), edges, "{what}");
            let found = b.faces_in_region(at, region).unwrap().len();
            assert_eq!(found, faces, "{what}");
            left_out += 12 - edges;
        }
    }
    assert!(left_out >= 12, "{left_out} edges cross an opening");
}

#[test]
fn a_ray_in_a_spline_wall_or_touching_it_is_read_as_one_beside_it() {
    // Value: protects=where a ray runs in a free-form face or touches it, its crossings still pair
    // up and are those of a ray right beside it; fails_when=what the search cannot tell apart is
    // reported as found, left out, or refused; why_new=issue #53 (an answer that cannot be trusted
    // is an error); seam=none; no_claim=which side is taken
    let mut b = OcctBackend::new();
    for spans in [25, 100, 400] {
        let outline = Outline::new(spans, 1.7, 0.0, 0.6, 58.0..63.0);
        let h = built(&mut b, &jaw(&outline, 7.0, 6.0, 8.0));
        let inside = |[x, y, z]: [f64; 3]| {
            (0.0..=LEN).contains(&x) && (6.0..=8.0).contains(&z) && y > outline.at(x) && y < 7.0
        };
        let crest = (0..=100_000)
            .map(|i| outline.at(LEN * i as f64 / 1e5))
            .fold(0.0, f64::max);
        for (what, y) in [("in the wall", 1.7), ("touching the opening's end", crest)] {
            let got = &b.ray_hits(h, &[along([-10.0, y], 7.0, 0.0)]).unwrap()[0];
            let beside =
                [-1e-4, 1e-4].map(|d| truth(&along([-10.0, y + d], 7.0, 0.0), 125.0, &inside));
            assert_ne!(beside[0].len(), beside[1].len(), "{what}: {beside:?}");
            assert!(
                beside.iter().any(|want| same(got, want, 0.5)),
                "{spans} spans, {what}: {got:?}, beside it {beside:?}"
            );
        }
    }
}

fn part(b: &mut OcctBackend, body: &str) -> Handle {
    let src =
        format!("fn main() {{ process fdm; emit part(); }}\nfn part() -> Solid {{ {body} }}\n");
    let compiled = compile(&src);
    let design = compiled
        .design
        .unwrap_or_else(|| panic!("{:?}", compiled.diagnostics));
    lower(&design, b).unwrap()
}

/// The one shape of a packed STEP file.
fn fixture(b: &mut OcctBackend, gz: &[u8]) -> Handle {
    let mut text = Vec::new();
    flate2::read::GzDecoder::new(gz)
        .read_to_end(&mut text)
        .unwrap();
    let dir = tempfile::tempdir().unwrap();
    let file = dir.path().join("part.step");
    std::fs::write(&file, text).unwrap();
    b.import_step(&file).unwrap().0
}

/// `n` rays through a box round the origin, `size` mm from its middle to its sides, from outside.
fn scattered(n: usize, size: [f64; 3]) -> Vec<[f64; 6]> {
    let mut state = 7u64;
    let mut next = || {
        state = state
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        ((state ^ (state >> 31)) >> 11) as f64 / (1u64 << 52) as f64 - 1.0
    };
    let mut ray = || {
        let through = size.map(|s| s * next());
        let d = [next(), next(), next()];
        let len = d.iter().map(|v| v * v).sum::<f64>().sqrt();
        let d = d.map(|v| v / len);
        let o: [f64; 3] = std::array::from_fn(|i| through[i] - 40.0 * d[i]);
        [o[0], o[1], o[2], d[0], d[1], d[2]]
    };
    (0..n).map(|_| ray()).collect()
}

#[test]
fn faces_swept_from_a_conic_are_crossed_where_they_are() {
    // Value: protects=a crossing found on the rational form of an extruded or revolved face is
    // placed in that face's own parameters, so it counts exactly where the face is; fails_when=the
    // two parametrizations are mixed up (half of a part-turn ring's crossings vanish);
    // why_new=issue #53; seam=none; no_claim=none
    let mut b = OcctBackend::new();
    let bar = part(
        &mut b,
        "return extrude(ellipse_profile(16mm, 6mm), 8mm, datum_z());",
    );
    let ring = part(
        &mut b,
        "return revolve(ellipse_profile(6mm, 3mm), 200deg, 12mm);",
    );
    let oval = |x: f64, y: f64, a: f64, b: f64| (x / a).powi(2) + (y / b).powi(2) < 1.0;
    let in_bar = |[x, y, z]: [f64; 3]| oval(x, y, 8.0, 3.0) && (0.0..8.0).contains(&z);
    let in_ring = |[x, y, z]: [f64; 3]| {
        oval(x.hypot(y) - 12.0, z, 3.0, 1.5)
            && y.atan2(x).rem_euclid(2.0 * PI) < 200f64.to_radians()
    };
    let cases: [(&str, Handle, [f64; 3], Inside); 2] = [
        ("bar", bar, [8.0, 3.0, 8.0], &in_bar),
        ("ring", ring, [15.0, 15.0, 1.5], &in_ring),
    ];
    for (what, h, size, inside) in cases {
        let rays = scattered(200, size);
        let mut crossed = 0;
        for (ray, got) in rays.iter().zip(b.ray_hits(h, &rays).unwrap()) {
            let want = truth(ray, 80.0, inside);
            assert!(
                same(&got, &want, 1e-6),
                "{what}, {ray:?}: {got:?}, really {want:?}"
            );
            crossed += want.len();
        }
        assert!(crossed > 100, "{what}: {crossed}");
    }
}

#[test]
fn an_offset_face_shows_its_openings_too() {
    // Value: protects=a face that is no spline itself, the offset side of a thickened patch, is
    // read completely as well; fails_when=only spline faces are searched span by span, or the
    // offset is read coarser than 1e-6 mm; why_new=issue #53; seam=none; no_claim=none
    // (64 poles over 100 mm: the patch is the outline, turned up into z.)
    let outline = Outline::new(61, 0.0, 0.0, 1.5, 60.0..62.0);
    let row = |y: i32| {
        let wall = outline.x.iter().zip(&outline.y);
        let poles: Vec<_> = wall
            .map(|(x, z)| format!("({x}mm, {y}mm, {z}mm)"))
            .collect();
        format!("[{}]", poles.join(", "))
    };
    let mut b = OcctBackend::new();
    let h = part(
        &mut b,
        &format!(
            "return thicken(surface_patch([{}, {}]), 2mm);",
            row(0),
            row(10)
        ),
    );
    // Both sides as chains of points 1e-3 mm apart: the patch, and 2 mm along its normal.
    let mut sides = [Vec::new(), Vec::new()];
    for i in 0..=100_000 {
        let x = LEN * i as f64 / 1e5;
        let (a, c) = ((x - 1e-4).max(0.0), (x + 1e-4).min(LEN));
        let slope = (outline.at(c) - outline.at(a)) / (c - a);
        let (z, len) = (outline.at(x), slope.hypot(1.0));
        sides[0].push([x, z]);
        sides[1].push([x - 2.0 * slope / len, z + 2.0 / len]);
    }
    let across = |side: &[[f64; 2]], z: f64| -> Vec<f64> {
        let cut = |w: &[[f64; 2]]| {
            let ([ax, az], [bx, bz]) = (w[0], w[1]);
            ((az < z) != (bz < z)).then(|| ax + (bx - ax) * (z - az) / (bz - az))
        };
        side.windows(2).filter_map(cut).collect()
    };
    let mut crossed = 0;
    for z in [
        0.003, 0.2, 0.5, 0.9, 1.1, 1.9, 2.004, 2.2, 2.5, 2.9, 3.1, 3.4,
    ] {
        let mut want: Vec<f64> = sides.iter().flat_map(|s| across(s, z)).collect();
        // (Between the two sides, the walls at the ends of the plate.)
        if (0.0..2.0).contains(&z) {
            want.extend([0.0, LEN]);
        }
        want.sort_by(f64::total_cmp);
        let ray = [-10.0, 5.0, z, 1.0, 0.0, 0.0];
        let got: Vec<f64> = b.ray_hits(h, &[ray]).unwrap()[0]
            .iter()
            .map(|t| t - 10.0)
            .collect();
        assert!(same(&got, &want, 1e-5), "z = {z}: {got:?}, really {want:?}");
        crossed += want.len();
    }
    assert!(crossed >= 24, "{crossed}");
}

#[test]
fn an_offset_dome_is_crossed_up_to_its_tip() {
    // Value: protects=a body with an offset face over a dome answers every ray, also the one along
    // its axis, through the tip; fails_when=the polynomials that follow the offset are asked for its
    // slopes at the tip, where there are none (every ray at the body is an error), or the hole of
    // 5e-6 mm the offset leaves at the tip lets a ray out unseen; why_new=a refusal and a silent miss
    // of the first fix of issue #53; seam=none; no_claim=rays that graze the tip
    //
    // The fixture, written by OCCT: the half ellipsoid x² + y² = 6² (1 - (z / 8)²), z >= 0, as a
    // spline revolved round z, `BRepOffsetAPI_MakeOffsetShape` 0.2 mm outward. The spline is 1e-5
    // off the level at the tip, which the offset turns into the hole.
    let mut b = OcctBackend::new();
    let h = fixture(&mut b, include_bytes!("fixtures/offset_dome.step.gz"));

    // Along the axis and beside it, both ways: in at the flat bottom, out at the dome.
    for r in [0.0, 1e-7, 1e-6, 2.5e-6, 5e-6, 1e-5, 1e-4, 1e-3] {
        for a in [0.0, 1.0, 2.5, 4.0] {
            let (x, y) = (r * f64::cos(a), r * f64::sin(a));
            let up = &b.ray_hits(h, &[[x, y, -10.0, 0.0, 0.0, 1.0]]).unwrap()[0];
            assert!(same(up, &[9.8, 18.2], 1e-5), "up at {r}, {a}: {up:?}");
            let down = &b.ray_hits(h, &[[x, y, 10.0, 0.0, 0.0, -1.0]]).unwrap()[0];
            assert!(same(down, &[1.8, 10.2], 1e-5), "down at {r}, {a}: {down:?}");
        }
    }
    // Square to the axis, 1 mm beside it: where the ellipse, 0.2 mm out along its normal, is.
    for step in 1..60 {
        let turn = 0.025 * f64::from(step);
        let normal = [8.0 * turn.cos(), 6.0 * turn.sin()];
        let out = 0.2 / normal[0].hypot(normal[1]);
        let radius = 6.0 * turn.cos() + out * normal[0];
        let z = 8.0 * turn.sin() + out * normal[1];
        if radius > 1.0 {
            let half = (radius * radius - 1.0).sqrt();
            let got = &b.ray_hits(h, &[[-20.0, 1.0, z, 1.0, 0.0, 0.0]]).unwrap()[0];
            assert!(
                same(got, &[20.0 - half, 20.0 + half], 1e-3),
                "at z = {z}: {got:?}, really {half} either side"
            );
        }
    }
}

#[test]
fn a_face_across_the_seam_of_a_closed_surface_is_crossed_where_it_is() {
    // Value: protects=a face whose surface closes on itself and is followed by polynomials (an
    // offset ellipse revolved part of a turn, or extruded and cut) shows every crossing and tells
    // inside from outside, wherever it lies on the surface; fails_when=the polynomials keep the
    // parameters of the turn OCCT moves the face's range to: every crossing is dropped without a
    // word (10 of 14 rays at the half ring, which `datum inspect --ray` called a miss);
    // why_new=a regression of the first fix of issue #53, found by its last review; seam=none;
    // no_claim=rays that graze the ring's ends
    // The ellipse 16 x 10 mm, 2 mm out: how far from its middle it is `up` mm above its long axis.
    let half_width = |up: f64| {
        let at = |turn: f64| {
            let (x, y) = (5.0 * turn.cos(), 8.0 * turn.sin()); // its normal
            let out = 2.0 / x.hypot(y);
            (8.0 * turn.cos() + out * x, 5.0 * turn.sin() + out * y)
        };
        let (mut low, mut high) = (0.0, PI / 2.0);
        for _ in 0..60 {
            let mid = 0.5 * (low + high);
            *(if at(mid).1 < up { &mut low } else { &mut high }) = mid;
        }
        at(low).0
    };
    let mut b = OcctBackend::new();
    // Turned round an axis 30 mm away. (Not looked at from z = 0: there two faces share an edge.)
    let up = 1.5;
    let (near, far) = (30.0 - half_width(up), 30.0 + half_width(up));
    for turn in [90.0, 180.0, 270.0] {
        let ring = part(
            &mut b,
            &format!(
                "return revolve(offset_profile(ellipse_profile(16mm, 10mm), 2mm), {turn}deg, 30mm);"
            ),
        );
        let mut met = 0;
        for step in 0..72 {
            let a = f64::to_radians(5.0 * f64::from(step) + 2.5);
            let ray = [0.0, 0.0, up, a.cos(), a.sin(), 0.0];
            let got = &b.ray_hits(ring, &[ray]).unwrap()[0];
            let there = !got.is_empty();
            met += i32::from(there);
            if there {
                assert!(same(got, &[near, far], 1e-5), "{turn} deg at {a}: {got:?}");
            }
            let at = |r: f64| [r * a.cos(), r * a.sin(), up];
            let points = [at(near + 0.5), at(far - 0.5), at(near - 0.5), at(far + 0.5)];
            let classes = b.classify_points(ring, &points, 1e-6).unwrap();
            let within = if there {
                PointClass::Inside
            } else {
                PointClass::Outside
            };
            assert_eq!(
                classes,
                [within, within, PointClass::Outside, PointClass::Outside],
                "{turn} deg at {a}"
            );
        }
        assert_eq!(f64::from(met), turn / 5.0, "{turn} deg: the rays that meet");
    }
    // The same outline extruded, one half kept: each half's wall lies elsewhere on the closed face.
    for (corner, sign) in [("0mm", 1.0), ("-20mm", -1.0)] {
        let half = part(
            &mut b,
            &format!(
                "let bar = extrude(offset_profile(ellipse_profile(16mm, 10mm), 2mm), 10mm, datum_z());
                 return intersect(bar, move(box(20mm, 40mm, 10mm), {corner}, -20mm, 0mm));"
            ),
        );
        for y in [-6.0, -3.0, -0.5, 0.5, 3.0, 6.0_f64] {
            let out = &b.ray_hits(half, &[[sign, y, 5.0, sign, 0.0, 0.0]]).unwrap()[0];
            let really = half_width(y.abs()) - 1.0;
            assert!(
                same(out, &[really], 1e-5),
                "side {sign}, y = {y}: {out:?}, really {really}"
            );
        }
    }
}

#[test]
fn a_turned_or_drawn_closed_outline_is_crossed_on_every_arc() {
    // Value: protects=every face made from an arc of a closed curve shows its crossings, whichever
    // turn of the curve its parameters lie in; fails_when=a crossing found in one turn of a closed
    // surface is looked for on the face in that turn only (a face drawn from the arc across the
    // curve's start then shows none, without a word); why_new=a regression of the third fix of issue
    // #53, found by casting rays through known points of some 30000 faces; seam=none;
    // no_claim=rays through the edges between the arcs
    let mut b = OcctBackend::new();
    let outline = "spline_profile([(6mm, 0mm), (4mm, 4mm), (0mm, 5mm), (-5mm, 3mm), (-6mm, -1mm), (-1mm, -5mm), (4mm, -4mm)])";
    let ring = part(&mut b, &format!("return revolve({outline}, 120deg, 20mm);"));
    let bar = part(
        &mut b,
        &format!("return extrude({outline}, 30mm, datum_z());"),
    );
    // Where the outline is cut at one height, seen from the bar; the ring has it 20 mm further out.
    let mut cuts = 0;
    for step in 0..=36 {
        let up = -4.6 + 0.25 * f64::from(step) + 0.013;
        let cut = b
            .ray_hits(bar, &[[-20.0, up, 15.0, 1.0, 0.0, 0.0]])
            .unwrap()[0]
            .clone();
        assert_eq!(cut.len() % 2, 0, "the bar at {up}: {cut:?}");
        cuts += cut.len();
        for degrees in [3.0_f64, 47.0, 88.0, 117.0] {
            let (s, c) = degrees.to_radians().sin_cos();
            let got = &b.ray_hits(ring, &[[0.0, 0.0, up, c, s, 0.0]]).unwrap()[0];
            assert!(
                same(got, &cut, 1e-6),
                "at {up}, {degrees} deg: {got:?}, really {cut:?}"
            );
        }
    }
    assert!(cuts >= 70, "{cuts} crossings of the bar");
}

#[test]
fn half_a_turned_body_with_an_offset_face_answers_every_ray() {
    // Value: protects=a body with an offset face over a surface that closes on itself, the face
    // starting at the seam, answers every ray; fails_when=the face's range, a little widened, is
    // trimmed from before the seam, which OCCT refuses for an offset surface: every ray at the body
    // is an error; why_new=a refusal of the first fix of issue #53, found by its last review;
    // seam=none; no_claim=rays that graze the flat side
    //
    // The fixture, written by OCCT: a spline from r = 10 to 13 mm turned about z, offset 0.3 mm,
    // closed by two flats, the half y >= 0 kept. Turned, so at one height every point of the wall
    // is as far from the axis.
    let mut b = OcctBackend::new();
    let h = fixture(
        &mut b,
        include_bytes!("fixtures/half_offset_turning.step.gz"),
    );
    for z in [4.0, 7.0, 9.0, 12.0, 15.0] {
        let radius = {
            let out = &b.ray_hits(h, &[[0.0, 1.0, z, 0.0, 1.0, 0.0]]).unwrap()[0];
            assert_eq!(out.len(), 1, "z = {z}: {out:?}");
            1.0 + out[0]
        };
        assert!((9.0..14.0).contains(&radius), "z = {z}: r = {radius}");
        for y in [0.5, 3.0, 6.0, 9.0] {
            let half = (radius * radius - y * y).sqrt();
            let got = &b.ray_hits(h, &[[-20.0, y, z, 1.0, 0.0, 0.0]]).unwrap()[0];
            assert!(
                same(got, &[20.0 - half, 20.0 + half], 1e-4),
                "z = {z}, y = {y}: {got:?}, really {half} either side"
            );
        }
        let missed = &b.ray_hits(h, &[[-20.0, -1.0, z, 1.0, 0.0, 0.0]]).unwrap()[0];
        assert!(missed.is_empty(), "z = {z}: {missed:?}");
    }
}

#[test]
fn a_joined_offset_face_past_its_inner_trim_is_crossed_where_it_is() {
    // Value: protects=an offset face whose surface carries a trim inside (OCCT leaves one when it
    // joins the faces at a seam, and STEP keeps it) shows every crossing, also past that trim;
    // fails_when=the face's range is cut back to the inner trim: from inside the wall is not seen at
    // all, from outside the crossings are odd in number; why_new=found by the second review of the
    // fix of issue #53, silent; seam=none; no_claim=rays along the flat side
    //
    // The fixture, written by OCCT: a spline round r = 20 to 23 mm turned about z, offset 0.5 mm,
    // the half x >= 0 kept, its faces joined. Turned, so at one height the wall is as far from the
    // axis everywhere.
    let mut b = OcctBackend::new();
    let h = fixture(
        &mut b,
        include_bytes!("fixtures/joined_offset_turning.step.gz"),
    );
    for (z, wall) in [
        (10.0, Some(21.502_423)),
        (4.0, None),
        (13.0, None),
        (17.0, None),
    ] {
        let mut radius = wall;
        for step in -17..=17 {
            let a = f64::to_radians(5.0 * f64::from(step) + 0.7);
            let (c, s) = (a.cos(), a.sin());
            let out = &b.ray_hits(h, &[[c, s, z, c, s, 0.0]]).unwrap()[0];
            assert_eq!(out.len(), 1, "z = {z}, {a}: {out:?}");
            let r = *radius.get_or_insert(1.0 + out[0]);
            assert!(
                (1.0 + out[0] - r).abs() < 1e-5,
                "z = {z}, {a}: {out:?}, really {r}"
            );
            let back = &b
                .ray_hits(h, &[[40.0 * c, 40.0 * s, z, -c, -s, 0.0]])
                .unwrap()[0];
            assert!(
                same(back, &[40.0 - r, 40.0], 1e-5),
                "z = {z}, {a}: {back:?}"
            );
            let at = |r: f64| [r * c, r * s, z];
            let classes = b
                .classify_points(h, &[at(r - 0.5), at(r + 0.5)], 1e-6)
                .unwrap();
            assert_eq!(
                classes,
                [PointClass::Inside, PointClass::Outside],
                "z = {z}, {a}"
            );
        }
    }
}

/// A straight groove from x = 0 to 100 mm: a channel 8 mm wide under two jaws ([`jaw`], an imported
/// STEP file and its mirror image) that leave a neck of 3.4 mm, a block at its end. The tenon at
/// x = 20 mm: a head 4 mm wide and 1 mm long under a 2.8 mm neck, on a plate that runs over the
/// jaws. `fuse(` is how the base is put together.
const RAIL: &str = r#"
import_geometry jaw "jaw.step";
struct Seat { d: Length }
fn base() -> Solid {
    let half = move(jaw, 0mm, 7mm, 0mm);
    let channel = cut(box(100mm, 14mm, 6mm), move(box(102mm, 8mm, 5mm), -1mm, 3mm, 2mm));
    let block = move(box(5mm, 14mm, 16mm), 100mm, 0mm, 0mm);
    return fuse(channel, half, move(mirror(jaw, 0, 1, 0), 0mm, 7mm, 0mm), block);
}
fn tenon() -> Solid {
    return fuse(move(box(1mm, 4mm, 3mm), 20mm, 5mm, 2.5mm), move(box(1mm, 2.8mm, 4mm), 20mm, 5.6mm, 5mm),
                move(box(10mm, 14mm, 4mm), 15.5mm, 0mm, 8.5mm));
}
fn main() {
    process fdm;
    let base = base();
    let tenon = tenon();
    let guide = fuse(cylinder(1mm, 0.2mm, datum_z()), move(cylinder(1mm, 100mm, datum_z()), 0mm, 0mm, -20mm));
    let along = move(rotate(guide, 0, 1, 0, 90deg), 20mm, 7mm, 15mm);
    let key = move(rotate(cylinder(1mm, 10mm, datum_z()), 0, 1, 0, 90deg), 20mm, 7mm, 15mm);
    rail(provide(base.slot, Seat { d: 1mm }, along), provide(tenon.key, Seat { d: 1mm }, key), 0mm, 5mm);
    let demo = assembly(base, tenon);
    emit demo;
}
"#;

/// `src` with the jaw of `outline` beside it, in a folder of its own: what was proven of a design
/// is used again for the same design, and the same file name is the same design.
fn design(dir: &Path, outline: &Outline, src: &str) -> Design {
    let mut b = OcctBackend::new();
    let dir = &dir.join(format!("{}", std::fs::read_dir(dir).unwrap().count()));
    std::fs::create_dir(dir).unwrap();
    let h = built(&mut b, &jaw(outline, 7.0, 6.0, 8.0));
    b.write_step(h, &dir.join("jaw.step")).unwrap();
    std::fs::write(dir.join("rail.datum"), src).unwrap();
    let compiled = compile_path(&dir.join("rail.datum"));
    assert!(compiled.accepted(), "{:?}", compiled.diagnostics);
    compiled.design.unwrap()
}

/// The verdicts on the tenon sliding off its rail: towards the block, and away from it.
fn slides_off(design: &Design) -> [(Status, String); 2] {
    let graph = build_graph(design);
    let solved = solve(design, &graph);
    let loose = loose_parts(design, &graph, &solved);
    let report = prove_retention(design, &graph, &solved, &loose, &mut OcctBackend::new());
    let mut ends: Vec<_> = report
        .results
        .into_iter()
        .filter(|r| r.claim.kind == ClaimKind::Axial)
        .collect();
    ends.sort_by(|a, b| b.claim.axis[0].total_cmp(&a.claim.axis[0]));
    let ends: Vec<_> = ends.into_iter().map(|r| (r.status, r.detail)).collect();
    ends.try_into().expect("a claim in either direction")
}

#[test]
fn a_rail_is_not_held_past_an_opening_in_its_neck() {
    // Value: protects=a stop counts only where the tenon is still in its groove when it meets it:
    // the length of the groove ends at an opening the tenon can leave through; fails_when=the rays
    // along the groove's walls pass the opening unseen (RETAINED by the block 28 mm behind it);
    // why_new=issue #53, a false pass; seam=none; no_claim=what lies behind the opening
    // (The neck narrows by 0.2 mm on its way, so that all walls the tenon is held by at its place
    // run inside the jaws, not beside them, when they come to the opening.)
    let dir = tempfile::tempdir().unwrap();
    let neck = |rise, opening| Outline::new(100, 1.7, -0.002, rise, opening);
    let [(ahead, why), (back, _)] = slides_off(&design(dir.path(), &neck(0.0, 0.0..0.0), RAIL));
    assert_eq!((ahead, back), (Pass, Fail), "a whole groove: {why}");

    let open = neck(0.6, 51.45..53.85);
    let [(ahead, why), (back, _)] = slides_off(&design(dir.path(), &open, RAIL));
    assert_eq!((ahead, back), (Indeterminate, Fail), "{why}");
    assert!(
        why.contains("beyond the length its tenon is proven held"),
        "{why}"
    );

    // It does leave there: 32 mm on it lifts out, where it stands it does not.
    let mut b = OcctBackend::new();
    let mut body = |name: &str| {
        let main = RAIL.find("fn main()").unwrap();
        let src = format!(
            "{}fn main() {{ process fdm; emit {name}(); }}",
            &RAIL[..main]
        );
        lower(&design(dir.path(), &open, &src), &mut b).unwrap()
    };
    let (base, tenon) = (body("base"), body("tenon"));
    let mut most_shared = |x: f64| {
        let lifts = (0..=16).map(|k| 0.25 * k as f64);
        let shared = lifts.map(|z| {
            let moved = b.translate(tenon, x, 0.0, z).unwrap();
            b.common_volume(base, moved).unwrap()
        });
        shared.fold(0.0, f64::max)
    };
    assert_eq!(most_shared(32.0), 0.0);
    assert!(most_shared(0.0) > 0.1);
}

#[test]
fn a_rail_in_a_guide_of_several_solids_is_held_by_their_material() {
    // Value: protects=the length of a straight groove is read from the material of a guide of
    // several solids (a moved `union`, a STEP file's), as a `rail_along`'s is; fails_when=the faces
    // of all its solids are counted together along a ray (where two of them meet they do not pair
    // up, and a sound groove reads as none); why_new=issue #53; seam=none; no_claim=none
    let dir = tempfile::tempdir().unwrap();
    let whole = Outline::new(100, 1.7, 0.0, 0.0, 0.0..0.0);
    for (what, block) in [
        ("they meet", "move(box(5mm, 14mm, 16mm), 100mm, 0mm, 0mm)"),
        ("they overlap", "move(box(45mm, 14mm, 1.9mm), 60mm, 0mm, 0mm), move(box(5mm, 14mm, 16mm), 100mm, 0mm, 0mm)"),
    ] {
        let src = RAIL
            .replace("return fuse(channel,", "return move(union(channel,")
            .replace("0mm, 7mm, 0mm), block);", "0mm, 7mm, 0mm), block), 0mm, 0mm, 0mm);")
            .replace("move(box(5mm, 14mm, 16mm), 100mm, 0mm, 0mm);", &format!("move(union({block}), 0mm, 0mm, 0mm);"));
        assert!(src.contains("union(channel") && src.contains("block), 0mm"), "{src}");
        let [(ahead, why), (back, _)] = slides_off(&design(dir.path(), &whole, &src));
        assert_eq!((ahead, back), (Pass, Fail), "{what}: {why}");
    }
}
