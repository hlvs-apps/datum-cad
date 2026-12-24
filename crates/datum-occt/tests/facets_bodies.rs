//! What stands in a tessellated STEP file is a body of the design afterwards, or an error that names
//! it (`src/facets.cpp`, `src/nested.cpp`).

mod common;

use common::tessellated::{read, step, stl, Triangles};
use common::Numbers;
use datum_core::geom::GeometryBackend;
use datum_occt::OcctBackend;

fn pick(r: &mut Numbers, n: usize) -> usize {
    ((r.next() + 1.0) / 2.0 * n as f64) as usize % n
}

/// A block, turned about its middle and then all of space.
#[derive(Clone, Copy, Debug)]
struct Block {
    lo: [f64; 3],
    hi: [f64; 3],
    axes: [[f64; 3]; 3],
}

const UPRIGHT: [[f64; 3]; 3] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [0, 1, 2].map(|k| a[(k + 1) % 3] * b[(k + 2) % 3] - a[(k + 2) % 3] * b[(k + 1) % 3])
}

fn some_axes(r: &mut Numbers) -> [[f64; 3]; 3] {
    let unit = |v: [f64; 3]| v.map(|x| x / dot(v, v).sqrt());
    let x = unit([r.next() + 2.0, r.next(), r.next()]);
    let y = unit(cross(x, [r.next(), r.next(), 2.0]));
    [x, y, cross(x, y)]
}

impl Block {
    /// Where the point of the upright block is.
    fn at(&self, p: [f64; 3]) -> [f64; 3] {
        [0, 1, 2].map(|k| (0..3).map(|axis| p[axis] * self.axes[axis][k]).sum())
    }

    fn volume(&self) -> f64 {
        (0..3).map(|k| self.hi[k] - self.lo[k]).product()
    }

    /// Its walls cut into triangles in any way, in any order, all in one face.
    fn mesh(&self, r: &mut Numbers) -> Triangles {
        let parts = [(); 3].map(|()| 1 + pick(r, 3));
        let mut out = Triangles::default();
        let mut triangles = Vec::new();
        let mut corner = |n: [usize; 3]| {
            let p = [0, 1, 2]
                .map(|k| self.lo[k] + (self.hi[k] - self.lo[k]) * n[k] as f64 / parts[k] as f64);
            out.corners.push(self.at(p));
            out.corners.len() as u32 - 1
        };
        for axis in 0..3 {
            let (u, v) = ((axis + 1) % 3, (axis + 2) % 3);
            for (side, i, j) in (0..2)
                .flat_map(|s| (0..parts[u]).map(move |i| (s, i)))
                .flat_map(|(s, i)| (0..parts[v]).map(move |j| (s, i, j)))
            {
                let mut four = [(0, 0), (1, 0), (1, 1), (0, 1)].map(|(di, dj)| {
                    let mut n = [side * parts[axis]; 3];
                    (n[u], n[v]) = (i + di, j + dj);
                    corner(n)
                });
                if side == 0 {
                    four.reverse();
                }
                four.rotate_left(pick(r, 4));
                let [a, b, c, d] = four;
                triangles.extend([[a, b, c], [a, c, d]]);
            }
        }
        for k in (1..triangles.len()).rev() {
            triangles.swap(k, pick(r, k + 1));
            triangles[k].rotate_left(pick(r, 3));
        }
        out.faces = vec![triangles];
        out
    }
}

/// How one block stands to another.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Stand {
    Apart,
    Inside,
    Around,
    Crossing,
}

/// Exactly, and by how much (mm) it is so at least.
fn stand(a: &Block, b: &Block) -> (Stand, f64) {
    let corners = |x: &Block| -> Vec<[f64; 3]> {
        (0..8)
            .map(|k| x.at([0, 1, 2].map(|axis| [x.lo, x.hi][k >> axis & 1][axis])))
            .collect()
    };
    let (ca, cb) = (corners(a), corners(b));
    // How far the least and the greatest of `points` along `axis` lie from the origin.
    let span = |points: &[[f64; 3]], axis: [f64; 3]| {
        let along = points.iter().map(|&p| dot(p, axis));
        along.fold((f64::MAX, f64::MIN), |(l, h), x| (l.min(x), h.max(x)))
    };
    let mut axes = [a.axes, b.axes].concat();
    for (x, y) in (0..9).map(|k| (a.axes[k / 3], b.axes[k % 3])) {
        let n = cross(x, y);
        let length = dot(n, n).sqrt();
        if length > 1e-3 {
            axes.push(n.map(|c| c / length));
        }
    }
    let gap = |&axis: &[f64; 3]| {
        let (x, y) = (span(&ca, axis), span(&cb, axis));
        (y.0 - x.1).max(x.0 - y.1)
    };
    let apart = axes.iter().map(gap).fold(f64::MIN, f64::max);
    // How far the walls of `outer` are from the points, at least.
    let room = |outer: &Block, points: &[[f64; 3]]| {
        let of = |k: usize| {
            let (l, h) = span(points, outer.axes[k]);
            (l - outer.lo[k]).min(outer.hi[k] - h)
        };
        (0..3).map(of).fold(f64::MAX, f64::min)
    };
    let (in_b, in_a) = (room(b, &ca), room(a, &cb));
    let sure = [apart, in_b, in_a].map(f64::abs).into_iter();
    let sure = sure.fold(f64::MAX, f64::min);
    let is = if apart > -1e-9 {
        Stand::Apart
    } else if in_b > -1e-9 {
        Stand::Inside
    } else if in_a > -1e-9 {
        Stand::Around
    } else {
        Stand::Crossing
    };
    (is, sure)
}

/// Two blocks: on a grid (`true`), so that they touch in every way, or anywhere. Often one is in the
/// other.
fn two_blocks(r: &mut Numbers) -> (Block, Block, bool) {
    let all = if pick(r, 2) == 0 {
        UPRIGHT
    } else {
        some_axes(r)
    };
    let nested = pick(r, 2) == 0;
    if pick(r, 3) > 0 {
        let mut some = |lo: usize, hi: usize| {
            let from = lo + pick(r, hi - lo);
            (from, from + 1 + pick(r, hi - from))
        };
        let (mut x, mut y) = ([(0, 0); 3], [(0, 0); 3]);
        for k in 0..3 {
            x[k] = some(0, 5);
            y[k] = if nested {
                some(x[k].0, x[k].1)
            } else {
                some(0, 5)
            };
        }
        let on_grid = |of: [(usize, usize); 3]| Block {
            lo: of.map(|k| 2.0 * k.0 as f64),
            hi: of.map(|k| 2.0 * k.1 as f64),
            axes: all,
        };
        return (on_grid(x), on_grid(y), true);
    }
    let mut some = |axes: [[f64; 3]; 3], size: f64, away: f64| {
        let middle = r.three(away);
        let half = [(); 3].map(|()| size * (1.5 + r.next()));
        Block {
            lo: [0, 1, 2].map(|k| middle[k] - half[k]),
            hi: [0, 1, 2].map(|k| middle[k] + half[k]),
            axes,
        }
    };
    let x = some(all, 4.0, 1.0);
    let away = if nested { 1.0 } else { 9.0 };
    let y = some(UPRIGHT, if nested { 0.6 } else { 3.0 }, away);
    (x, y, false)
}

// Value: protects=two closed surfaces in one body are two bodies, or a body with a hollow, only where one is wholly inside or outside the other, whatever triangle comes first and whichever way round they face; fails_when=one corner decides for the whole surface: a hollow that crosses the wall took 8 mm^3 off instead of 4, in one order of the triangles and not in another; why_new=that was a number, and so was what an STL of the two shares with something; seam=none; no_claim=a surface that crosses itself.
#[test]
fn surfaces_that_cross_are_no_solid() {
    let mut r = Numbers(4);
    let mut b = OcctBackend::new();
    let mut seen = [0; 4];
    for case in 0..CASES {
        let (mut x, mut y, grid) = two_blocks(&mut r);
        if pick(&mut r, 2) == 0 {
            std::mem::swap(&mut x, &mut y);
        }
        let (is, sure) = stand(&x, &y);
        if (!grid && sure < 0.01) || (x.lo, x.hi) == (y.lo, y.hi) {
            continue;
        }
        seen[is as usize] += 1;
        let (mut x_out, mut y_out) = (pick(&mut r, 2) == 0, pick(&mut r, 2) == 0);
        let meant = |b: &Block, out: bool| if out { b.volume() } else { -b.volume() };
        let (vx, vy) = (meant(&x, x_out), meant(&y, y_out));
        let what = format!("case {case}: {is:?} {x_out} {y_out}, {x:?} {y:?}");
        // The file may have all of it the wrong way round.
        let turned = vx + vy < 0.0;
        if turned {
            (x_out, y_out) = (!x_out, !y_out);
        }
        // (There is no wall between a hollow and what it touches.)
        let touch = grid && (0..3).any(|k| x.lo[k] == y.lo[k] || x.hi[k] == y.hi[k]);
        let solids = match (is, x_out, y_out) {
            _ if (vx + vy).abs() < 1e-9 || (touch && x_out != y_out) => 0,
            (Stand::Crossing, ..) | (_, false, false) => 0,
            (_, true, true) => 2,
            (Stand::Around, true, false) | (Stand::Inside, false, true) => 1,
            _ => 0,
        };
        for order in 0..3 {
            let mut one = |b: &Block, v: f64| {
                let mesh = b.mesh(&mut r);
                if v > 0.0 {
                    mesh
                } else {
                    mesh.turned()
                }
            };
            let (mx, my) = (one(&x, vx), one(&y, vy));
            // (An edge of both has four triangles: then it takes luck to tell the surfaces apart.)
            let shared = {
                let near = |p: [f64; 3], q: [f64; 3]| (0..3).all(|k| (p[k] - q[k]).abs() < 1e-6);
                let same = |p: &&[f64; 3]| my.corners.iter().any(|&q| near(**p, q));
                let mut same: Vec<_> = mx.corners.iter().filter(same).collect();
                same.sort_by(|p, q| p.partial_cmp(q).expect("numbers"));
                same.dedup();
                same.len() >= 2
            };
            let mut body = if order % 2 == 0 {
                mx.and(&my)
            } else {
                my.and(&mx)
            };
            if order == 2 {
                body.faces = vec![body.faces.concat()];
            }
            let text = step(&[("body", "TESSELLATED_SOLID", &body)]);
            let h = read(&mut b, &text);
            let s = b.survey(h).expect("survey");
            if shared && s.solids == 0 {
                continue;
            }
            if !shared {
                assert_eq!(s.solids, solids, "{what}, order {order}: {s:?}");
            }
            if s.solids > 0 {
                let off = (s.volume - (vx + vy).abs()).abs();
                assert!(off < 1e-4, "{what}, order {order}: {s:?}");
            }
            if order == 2 || shared {
                continue;
            }
            // An STL is never taken for a solid with a hollow, nor for two that cross or lie in one
            // another. (Two that are apart are two, whichever way round they face.)
            let probe = b.box3(0.1, 0.1, 0.1).expect("probe");
            let middle = x.at([0, 1, 2].map(|k| (x.lo[k] + x.hi[k]) / 2.0));
            let probe = b
                .translate(probe, middle[0], middle[1], middle[2])
                .expect("place it");
            let mesh = read(&mut b, &stl(&body));
            for (of, body, loose) in [("STEP", h, s.solids == 0), ("STL", mesh, true)] {
                let common = b.common_volume(body, probe);
                assert_eq!(
                    common.is_ok(),
                    !loose || is == Stand::Apart,
                    "{what}, order {order}, {of}: {common:?}"
                );
            }
        }
    }
    assert!(seen.iter().all(|&n| n >= CASES / 10), "{seen:?}");
}

const CASES: usize = 80;

/// A plate of `n` by `n` square holes, each wall of it in squares of two triangles.
fn sieve(n: usize) -> Triangles {
    let wide = 2 * n + 1;
    let solid = |i: usize, j: usize| i < wide && j < wide && !(i % 2 == 1 && j % 2 == 1);
    let mut out = Triangles::default();
    let mut square = |corners: [[usize; 3]; 4]| {
        let first = out.corners.len() as u32;
        out.corners.extend(corners.map(|c| c.map(|x| x as f64)));
        let two = [[0, 1, 2], [0, 2, 3]];
        out.faces.push(two.map(|t| t.map(|i| i + first)).to_vec());
    };
    for (i, j) in (0..wide * wide).map(|k| (k / wide, k % wide)) {
        if !solid(i, j) {
            continue;
        }
        let (x, y) = (i + 1, j + 1);
        square([[i, j, 2], [x, j, 2], [x, y, 2], [i, y, 2]]);
        square([[i, j, 0], [i, y, 0], [x, y, 0], [x, j, 0]]);
        if i == 0 || !solid(i - 1, j) {
            square([[i, j, 0], [i, j, 2], [i, y, 2], [i, y, 0]]);
        }
        if !solid(x, j) {
            square([[x, j, 0], [x, y, 0], [x, y, 2], [x, j, 2]]);
        }
        if j == 0 || !solid(i, j - 1) {
            square([[i, j, 0], [x, j, 0], [x, j, 2], [i, j, 2]]);
        }
        if !solid(i, y) {
            square([[i, y, 0], [i, y, 2], [x, y, 2], [x, y, 0]]);
        }
    }
    out
}

/// A ball of 4 `n`² triangles.
fn ball(n: usize) -> Triangles {
    let mut out = Triangles::default();
    let step = std::f64::consts::PI / n as f64;
    for (i, j) in (0..=n).flat_map(|i| (0..2 * n).map(move |j| (i, j))) {
        let (down, round) = (step * i as f64, step * j as f64);
        let r = 10.0 * down.sin();
        out.corners
            .push([r * round.cos(), r * round.sin(), 10.0 * down.cos()]);
    }
    for (i, j) in (0..n).flat_map(|i| (0..2 * n).map(move |j| (i, j))) {
        let at = |i: usize, j: usize| (i * 2 * n + j % (2 * n)) as u32;
        let four = [at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)];
        let two = [[0, 1, 2], [0, 2, 3]].map(|t| t.map(|k: usize| four[k]));
        // (At a pole one of them is a line.)
        let flat = [i + 1 == n, i == 0];
        let two = two.into_iter().zip(flat);
        out.faces.push(two.filter(|x| !x.1).map(|x| x.0).collect());
    }
    out
}

/// The seconds that `work` takes this thread, whatever else the machine does (where that is told).
fn seconds<T>(work: impl FnOnce() -> T) -> (f64, T) {
    let on_cpu = || -> Option<f64> {
        let told = std::fs::read_to_string("/proc/thread-self/schedstat").ok()?;
        Some(told.split(' ').next()?.parse::<f64>().ok()? * 1e-9)
    };
    let (start, before) = (std::time::Instant::now(), on_cpu());
    let out = work();
    let took = match (before, on_cpu()) {
        (Some(before), Some(after)) => after - before,
        _ => start.elapsed().as_secs_f64(),
    };
    (took, out)
}

// Value: protects=a flat wall with many holes is one face with all of them, and takes about as long to read as another body of as many triangles; fails_when=each edge of it is compared with every other (1600 holes took 22 s), or an outline is lost; why_new=no test had more than a few holes; seam=none; no_claim=how long the kernel takes for its part.
#[test]
fn a_wall_with_many_holes_is_read_in_time() {
    const HOLES: usize = 32;
    let mut b = OcctBackend::new();
    let plate = sieve(HOLES);
    let text = step(&[("sieve", "TESSELLATED_SOLID", &plate)]);
    let (took, h) = seconds(|| read(&mut b, &text));
    assert_eq!(b.solids_of(h).expect("solids").len(), 1);
    let faces = b.face_count(h).expect("faces");
    assert_eq!(faces, 6 + 4 * HOLES * HOLES);
    let volume = b.volume(h).expect("volume");
    assert!((volume - plate.volume()).abs() < 1e-6, "{volume} mm³");
    // As many triangles without a wall of many.
    let ball = ball((plate.faces.len() as f64 / 2.0).sqrt() as usize);
    let text = step(&[("ball", "TESSELLATED_SOLID", &ball)]);
    let (usual, h) = seconds(|| read(&mut b, &text));
    assert_eq!(b.solids_of(h).expect("solids").len(), 1);
    println!("{took:.1} s, and {usual:.1} s");
    assert!(took < 5.0 * usual, "{took} s, not {usual} s");
}

// Value: protects=a file whose coordinates are no places is an error; fails_when=a number that does not fit is made a whole one, which may be any; why_new=1e16 was; seam=none; no_claim=what the kernel does with bodies that have surfaces.
#[test]
fn coordinates_that_are_no_place_are_an_error() {
    let mut b = OcctBackend::new();
    let dir = tempfile::tempdir().expect("a directory");
    let file = dir.path().join("far.step");
    let block = Triangles::cuboid([0.0; 3], [10.0; 3]);
    for far in ["1.E16", "-1.E16", "1.E300", "1.E400", "INF", "NAN", "nan"] {
        let text = step(&[("far", "TESSELLATED_SOLID", &block)]);
        let text = text.replacen("10.0000000", far, 1);
        assert!(text.contains(far));
        std::fs::write(&file, text).expect("write");
        let e = b.import_step(&file).map(|x| x.0);
        assert!(e.is_err(), "{far}: {e:?}");
    }
}
