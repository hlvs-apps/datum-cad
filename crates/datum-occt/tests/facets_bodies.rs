//! What stands in a tessellated STEP file is a body of the design afterwards, or an error that names
//! it (`src/facets.cpp`, `src/nested.cpp`, `src/step_solids.cpp`).

mod common;

use common::tessellated::{read, step, stl, Triangles};
use common::{seconds, Numbers};
use datum_core::discharge::body_volume;
use datum_core::geom::{GeometryBackend, GeometryError, GeometryResult, Handle};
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

// Value: protects=two closed surfaces in one body are two bodies, or a body with a hollow, only where one is wholly inside or outside the other, whatever triangle comes first and whichever way round they face; fails_when=one corner decides for the whole surface: a hollow that crosses the wall took 8 mm^3 off instead of 4, in one order of the triangles and not in another; why_new=that was a number, and so was what an STL of the two shares with something; seam=none; no_claim=a surface that crosses itself (below).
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
            } else {
                assert_eq!(s.volume, 0.0, "{what}, order {order}: {s:?}");
                assert!(!s.open.is_empty(), "{what}, order {order}: {s:?}");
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
            for (of, body, told) in [("STEP", h, s.solids > 0), ("STL", mesh, is == Stand::Apart)] {
                let common = b.common_volume(body, probe);
                assert_eq!(
                    common.is_ok(),
                    told,
                    "{what}, order {order}, {of}: {common:?}"
                );
            }
        }
    }
    assert!(seen.iter().all(|&n| n >= CASES / 10), "{seen:?}");
}

const CASES: usize = 80;

/// Two points over and under a closed line on a grid, joined to all of it: one closed surface, and whether it
/// runs through itself. It does where the line goes round a square of the grid twice, or once more the
/// other way round than the rest. None where the line comes to one point twice, or goes round nothing.
fn tents(r: &mut Numbers) -> Option<(Triangles, bool)> {
    const GRID: usize = 5;
    let turns: Vec<[usize; 2]> = (0..2 + pick(r, 3))
        .map(|_| [pick(r, GRID), pick(r, GRID)])
        .collect();
    let mut line: Vec<[usize; 2]> = Vec::new();
    // How often it goes round each square: once more or less for each piece of it on the right of there.
    let mut round = [[0i32; GRID]; GRID];
    for (k, from) in turns.iter().enumerate() {
        let to = turns[(k + 1) % turns.len()];
        if from[0] == to[0] || from[1] == to[1] {
            return None;
        }
        let corner = [to[0], from[1]];
        for (from, to) in [(*from, corner), (corner, to)] {
            line.push(from);
            let axis = usize::from(from[0] == to[0]);
            // (Now and then a corner in a straight piece too.)
            let [low, high] = [from[axis].min(to[axis]), from[axis].max(to[axis])];
            if high - low > 1 && pick(r, 3) == 0 {
                let mut between = from;
                between[axis] = low + 1 + pick(r, high - low - 1);
                line.push(between);
            }
            if axis == 1 {
                for left in round.iter_mut().take(from[0]) {
                    for square in &mut left[low..high] {
                        *square += if to[1] > from[1] { 1 } else { -1 };
                    }
                }
            }
        }
    }
    if (1..line.len()).any(|k| line[..k].contains(&line[k])) {
        return None;
    }
    let squares: Vec<i32> = round.concat();
    let volume: i32 = squares.iter().sum();
    if volume == 0 {
        return None;
    }
    let twice = squares.iter().any(|n| ![0, volume.signum()].contains(n));
    let all = if pick(r, 2) == 0 {
        UPRIGHT
    } else {
        some_axes(r)
    };
    let mut out = Triangles::default();
    let mut corner = |p: [f64; 3]| {
        out.corners
            .push([0, 1, 2].map(|k| (0..3).map(|axis| p[axis] * all[axis][k]).sum()));
    };
    for p in &line {
        corner([p[0] as f64, p[1] as f64, 0.0]);
    }
    for up in [4.0, -4.0] {
        corner([2.0 + 3.0 * r.next(), 2.0 + 3.0 * r.next(), up + r.next()]);
    }
    let n = line.len() as u32;
    let sides = (0..n).map(|k| (k, (k + 1) % n));
    out.faces = vec![sides
        .flat_map(|(i, j)| [[i, j, n], [j, i, n + 1]])
        .collect()];
    Some((out, twice))
}

/// A block of which one corner in a wall is drawn anywhere, and whether that runs through another wall.
fn drawn_in(r: &mut Numbers) -> Option<(Triangles, bool)> {
    let axes = some_axes(r);
    let block = Block {
        lo: [0.0; 3],
        hi: [10.0; 3],
        axes,
    };
    let mut body = block.mesh(r);
    // Its corners stand there once for each triangle.
    let at = body.corners.iter().position(|&p| {
        let of = axes.map(|axis| dot(p, axis));
        let on = |x: f64| x < 1e-6 || x > 10.0 - 1e-6;
        of.iter().filter(|&&x| on(x)).count() == 1
    })?;
    let was = body.corners[at];
    let wall = axes.map(|axis| dot(was, axis)).map(|x| {
        if x < 1e-6 {
            -1.0
        } else if x > 10.0 - 1e-6 {
            1.0
        } else {
            0.0
        }
    });
    let to = r.three(12.0).map(|x| x + 5.0);
    // How far out of the block it is, and how far from being on a wall.
    let out = [0, 1, 2].map(|k| (to[k] - 5.0).abs() - 5.0);
    let over = (0..3).any(|k| wall[k] * (to[k] - 5.0) > 5.0);
    if out.iter().any(|x| x.abs() < 0.05) {
        return None;
    }
    for p in &mut body.corners {
        if (0..3).all(|k| (p[k] - was[k]).abs() < 1e-6) {
            *p = block.at(to);
        }
    }
    let inside = out.iter().all(|&x| x < 0.0);
    Some((body, !inside && !over))
}

// Value: protects=a body whose one closed surface runs through itself is no solid, and nothing that lies in it is told, from a STEP file and from an STL; fails_when=every edge of it has two triangles and that is enough: a cube whose top is drawn in below its bottom had 600 mm³, and shared 2.5 mm³ with a block that it holds 5.5 mm³ of; why_new=only two surfaces were held against each other; seam=none; no_claim=what reaches no further than 1e-4 mm through the surface.
#[test]
fn a_surface_that_runs_through_itself_is_no_solid() {
    let mut r = Numbers(9);
    let mut b = OcctBackend::new();
    let mut top = Triangles::cuboid([0.0; 3], [10.0; 3]);
    top.faces.remove(1);
    top.corners.push([5.0, 5.0, -2.0]);
    let four = [[4, 5, 8], [5, 7, 8], [7, 6, 8], [6, 4, 8]];
    top.faces.push(four.to_vec());
    let mut bodies = vec![(top, true)];
    let mut seen = [0; 4];
    while bodies.len() < 160 {
        let k = bodies.len() % 2;
        let Some((body, twice)) = [tents, drawn_in][k](&mut r) else {
            continue;
        };
        if seen[2 * k + usize::from(twice)] < 40 {
            seen[2 * k + usize::from(twice)] += 1;
            bodies.push((body, twice));
        }
        if seen == [40; 4] {
            break;
        }
    }
    let dir = tempfile::tempdir().expect("a directory");
    let file = dir.path().join("body.step");
    for (case, (body, twice)) in bodies.iter().enumerate() {
        let what = format!("case {case}: {twice}, {body:?}");
        let text = step(&[("body", "TESSELLATED_SOLID", body)]);
        let [solid, mesh] = [&text, &stl(body)].map(|text| read(&mut b, text));
        for h in [solid, mesh] {
            let s = b.survey(h).expect("survey");
            assert_eq!(s.solids, usize::from(!twice && h == solid), "{what}: {s:?}");
            assert_eq!(s.open.is_empty(), !twice, "{what}: {s:?}");
            let should = if *twice { 0.0 } else { body.volume().abs() };
            assert!((s.volume - should).abs() < 1e-4, "{what}: {s:?}");
            // (Of a mesh that faces inwards none is told either.)
            let volume = body_volume(&mut b, h);
            let told = !twice && (h == solid || body.volume() > 0.0);
            assert_eq!(volume.is_ok(), told, "{what}: {volume:?}");
            // Around a corner of it.
            let probe = b.box3(0.5, 0.5, 0.5).expect("probe");
            let [x, y, z] = body.corners[0].map(|x| x - 0.2);
            let probe = b.translate(probe, x, y, z).expect("place it");
            let common = b.common_volume(h, probe);
            assert_eq!(common.is_ok(), !twice, "{what}: {common:?}");
        }
        std::fs::write(&file, text).expect("write");
        let named = b.import_step_product(&file, "body").map(drop);
        assert_eq!(named.is_ok(), !twice, "{what}: {named:?}");
        if let Err(e) = named {
            let why = "`body` is no solid: one of its surfaces runs through itself";
            assert!(e.message.contains(why), "{what}: {e:?}");
        }
    }
    assert!(seen.iter().all(|&n| n >= 20), "{seen:?}");
}

/// What a file may hold.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Kind {
    Good,
    Open,
    Crossing,
    /// A sheet, a front and a back.
    Flat,
    Tiny,
}

fn body(kind: Kind, at: [f64; 3], r: &mut Numbers) -> Triangles {
    let to = |size: f64| at.map(|x| x + size);
    let whole = Triangles::cuboid(at, to(10.0));
    match kind {
        Kind::Good => whole,
        Kind::Open => {
            let mut open = whole;
            open.faces.remove(pick(r, 6));
            open
        }
        Kind::Crossing => {
            let hollow = Triangles::cuboid(to(9.0), to(11.0)).turned();
            whole.and(&hollow)
        }
        Kind::Flat => {
            let mut sheet = whole;
            let front = sheet.faces.swap_remove(pick(r, 6));
            let back = front.iter().map(|&[a, b, c]| [a, c, b]).collect();
            sheet.faces = vec![front, back];
            sheet
        }
        Kind::Tiny => Triangles::cuboid(at, to(4e-7)),
    }
}

// Value: protects=every body of a file is there after the import, in whichever way it is read, or is named: a solid that is none any more in an error, a surface beside the solids of an assembly in what was left out; fails_when=a body the file calls a solid is a surface afterwards, or nothing, and is passed over by who looks for solids, or a leftover surface stops a supplier's assembly; why_new=`import_assembly` left an open box out of the machine, and a label with a front and a back was gone from the file; seam=none; no_claim=bodies with surfaces.
#[test]
fn no_body_of_a_file_is_left_out_without_a_word() {
    let mut r = Numbers(11);
    let mut b = OcctBackend::new();
    let dir = tempfile::tempdir().expect("a directory");
    let file = dir.path().join("bodies.step");
    let kinds = [
        Kind::Good,
        Kind::Good,
        Kind::Open,
        Kind::Crossing,
        Kind::Flat,
        Kind::Tiny,
    ];
    for case in 0..FILES {
        // (With all kinds in it, nearly every file would be an error.)
        let of = 2 + pick(&mut r, kinds.len() - 1);
        let names = ["plate", "lid", "gasket", "label"];
        let n = 1 + pick(&mut r, names.len());
        let bodies: Vec<_> = (0..n)
            .map(|k| {
                let kind = kinds[pick(&mut r, of)];
                let called =
                    ["TESSELLATED_SOLID", "TESSELLATED_SHELL"][usize::from(pick(&mut r, 4) == 0)];
                (
                    kind,
                    called,
                    body(kind, [20.0 * k as f64, 0.0, 0.0], &mut r),
                )
            })
            .collect();
        let whole: Vec<_> = (bodies.iter().zip(names))
            .map(|((_, called, body), name)| (name, *called, body))
            .collect();
        std::fs::write(&file, step(&whole)).expect("write");
        let what = format!(
            "case {case}: {:?}",
            bodies.iter().map(|x| (x.0, x.1)).collect::<Vec<_>>()
        );
        let solid = |k: usize| bodies[k].0 == Kind::Good && bodies[k].1 == "TESSELLATED_SOLID";
        let any_tiny = bodies.iter().any(|x| x.0 == Kind::Tiny);
        let refused = |e: Result<_, GeometryError>| e.err().map(|e: GeometryError| e.message);

        // The whole file, and what `datum inspect` lists.
        let all = b.import_step(&file).map(|x| x.0);
        let listed = b.import_step_bodies(&file);
        if any_tiny {
            for e in [refused(all.map(drop)), refused(listed.map(drop))] {
                let e = e.unwrap_or_else(|| panic!("{what}: a body is gone"));
                let tiny = |k: usize| bodies[k].0 == Kind::Tiny;
                let named = (0..n).any(|k| tiny(k) && e.contains(&format!("`{}`", names[k])));
                assert!(named, "{what}: {e}");
            }
        } else {
            let h = all.expect(&what);
            let s = b.survey(h).expect("survey");
            assert_eq!(s.solids, (0..n).filter(|&k| solid(k)).count(), "{what}");
            let bounds = b.measure_bbox_tight(h).expect("box");
            let [low, high] = [bodies[0].2.corners[0][0], bodies[n - 1].2.corners[7][0]];
            assert!(
                bounds.min[0] < low + 10.1 && bounds.max[0] > high - 10.1,
                "{what}"
            );
            let listed = listed.expect(&what);
            let said: Vec<_> = listed.iter().map(|(_, name)| name.as_str()).collect();
            assert_eq!(said, names[..n], "{what}");
            for (k, (one, _)) in listed.iter().enumerate() {
                // Each is where it was.
                let probe = b.box3(1.0, 10.0, 10.0).expect("probe");
                let probe = b.translate(probe, 20.0 * k as f64 + 15.0, 0.0, 0.0);
                let gap = b
                    .distance(*one, probe.expect("place it"))
                    .expect("distance");
                assert!((0.0..15.01).contains(&gap), "{what}, {k}: {gap}");
            }
        }

        // The members of an assembly are all of its solids, and what else it has is named.
        let mut left_out = Vec::new();
        let members = b.import_members(&file, &mut left_out).map(|x| x.0.len());
        let (solids, rest): (Vec<_>, Vec<_>) = (0..n).partition(|&k| solid(k));
        let is_surface =
            |&k: &usize| bodies[k].1 == "TESSELLATED_SHELL" && bodies[k].0 != Kind::Tiny;
        if !solids.is_empty() && rest.iter().all(is_surface) {
            assert_eq!(members.expect(&what), solids.len(), "{what}");
            let named: Vec<_> = rest.iter().map(|&k| format!("`{}`", names[k])).collect();
            assert_eq!(left_out, named, "{what}");
        } else {
            let e = members.map(drop).expect_err(&what);
            let of_it = (rest.iter()).any(|&k| e.message.contains(&format!("`{}`", names[k])));
            // (Of nothing but surfaces it says that there is no solid.)
            let none = bodies.iter().all(|x| x.1 == "TESSELLATED_SHELL");
            assert!(of_it || none, "{what}: {e:?}");
            assert_eq!(e.code.as_deref(), Some("E0448"), "{what}: {e:?}");
        }

        // One body by its name.
        for k in 0..n {
            let one = b.import_step_product(&file, names[k]).map(|x| x.0);
            if solid(k) {
                let volume = b.volume(one.expect(&what)).expect("volume");
                assert!((volume - 1000.0).abs() < 1e-6, "{what}, {k}: {volume}");
            } else {
                let e = one.map(drop).expect_err(&what).message;
                let named = e.contains(&format!("`{}`", names[k]));
                assert!(named || bodies[k].0 == Kind::Tiny, "{what}, {k}: {e}");
            }
        }
    }
}

const FILES: usize = 60;

fn near(b: &mut OcctBackend, h: Handle, at: [f64; 3]) -> [GeometryResult<f64>; 3] {
    let other = b.box3(2.0, 2.0, 2.0).expect("other");
    let other = b.translate(other, at[0], at[1], at[2]).expect("place it");
    [
        b.distance(h, other),
        b.separation(h, other),
        b.common_volume(h, other),
    ]
}

// Value: protects=a label, a gasket or a membrane, triangles with a front and a back and nothing between them, is where the file has it, as a body of its own, beside others in one product, or as a part of a solid; fails_when=triangles back to back are taken away; why_new=nothing was left of it, and `clearance` to something that touched it was the distance to the next body; seam=none; no_claim=how thick it is.
#[test]
fn a_sheet_with_a_front_and_a_back_stays() {
    let mut b = OcctBackend::new();
    let mut r = Numbers(3);
    let dir = tempfile::tempdir().expect("a directory");
    let file = dir.path().join("label.step");
    let sheet = body(Kind::Flat, [0.0; 3], &mut r);
    let beside = Triangles::cuboid([0.0, 0.0, 20.0], [10.0, 10.0, 30.0]);
    let of = sheet.faces[0][0].map(|i| sheet.corners[i as usize]);
    let middle = [0, 1, 2].map(|k| (of[0][k] + of[1][k] + of[2][k]) / 3.0 - 1.0);
    let (solid, shell) = ("TESSELLATED_SOLID", "TESSELLATED_SHELL");
    for (label, kind) in [
        ("label", solid),
        ("label", shell),
        ("box", solid),
        ("box", shell),
    ] {
        let what = format!("{label}, {kind}");
        let text = step(&[(label, kind, &sheet), ("box", solid, &beside)]);
        std::fs::write(&file, text).expect("write");
        let whole = b.import_step(&file).expect("import").0;
        let listed = b.import_step_bodies(&file).expect("list");
        assert_eq!(listed.len(), 2, "{what}");
        let mut seen = vec![whole];
        let by_name = b.import_step_product(&file, "box").map(|x| x.0);
        if (label, kind) == ("box", solid) {
            let e = by_name.map(drop).expect_err(&what);
            assert!(e.message.contains("`box`"), "{what}: {e:?}");
        } else {
            let by_name = by_name.expect(&what);
            assert_eq!(b.survey(by_name).expect("survey").solids, 1, "{what}");
            if label == "box" {
                seen.push(by_name);
            }
        }
        for h in seen {
            let s = b.survey(h).expect("survey");
            assert_eq!(s.solids, 1, "{what}");
            assert!((s.area - 700.0).abs() < 1e-6, "{what}: {s:?}");
            let [distance, separation, common] = near(&mut b, h, middle);
            assert_eq!(distance.expect("distance"), 0.0, "{what}");
            assert_eq!(separation.unwrap_or(0.0), 0.0, "{what}");
            assert!(common.is_err(), "{what}: {common:?}");
        }
    }
    // A part of one body with the box, away from it and on its side.
    for x in [15.0, 10.0] {
        let mut flag = Triangles::cuboid([x, 0.0, 0.0], [x + 10.0, 10.0, 10.0]);
        flag.faces.drain(1..);
        let flag = flag.clone().and(&flag.turned());
        let block = Triangles::cuboid([0.0; 3], [10.0; 3]);
        let h = read(&mut b, &step(&[("flag", solid, &block.and(&flag))]));
        let s = b.survey(h).expect("survey");
        assert!((s.area - 700.0).abs() < 1e-6, "{x}: {s:?}");
        let [distance, _, common] = near(&mut b, h, [x + 6.0, 4.0, -1.0]);
        assert_eq!(distance.expect("distance"), 0.0, "{x}");
        assert!(common.is_err(), "{x}: {common:?}");
    }
}

// Value: protects=what the file calls a solid and is none has no volume, whoever measures it, and is as far from another body as it is; fails_when=the triangles that are left of it close, as those of a box that is drawn with a front and a back do, and they are taken for the surface of a body; why_new=such a box had 1000 mm³ and passed `volume(x) >= 900`; seam=none; no_claim=how thick it is.
#[test]
fn what_is_no_solid_has_no_volume() {
    let mut b = OcctBackend::new();
    let block = Triangles::cuboid([0.0; 3], [10.0; 3]);
    let small = |lo: f64, hi: f64| Triangles::cuboid([lo; 3], [hi; 3]);
    let aside = Triangles::cuboid([20.0, 0.0, 0.0], [24.0, 4.0, 4.0]);
    let sheet = block.clone().and(&block.clone().turned());
    let mut one_face = sheet.clone();
    one_face.faces = vec![one_face.faces.concat()];
    let (solid, shell) = ("TESSELLATED_SOLID", "TESSELLATED_SHELL");
    for (name, kind, body, area) in [
        ("a front and a back", solid, sheet.clone(), 600.0),
        ("in one face", solid, one_face, 600.0),
        ("called a surface", shell, sheet, 600.0),
        // (These too would be closed.)
        (
            "a hollow on the wall",
            solid,
            block.clone().and(&small(0.0, 4.0).turned()),
            696.0,
        ),
        (
            "a hollow through it",
            solid,
            block.clone().and(&small(8.0, 12.0).turned()),
            696.0,
        ),
        (
            "one the wrong way round beside it",
            solid,
            aside.turned().and(&block),
            696.0,
        ),
    ] {
        let alone = read(&mut b, &step(&[("body", kind, &body)]));
        let moved = b.locate(alone, [1.0, 2.0, 3.0], 0.7, [5.0, 0.0, 0.0]);
        let beside = b.box3(2.0, 2.0, 2.0).expect("beside");
        let beside = b.translate(beside, -20.0, 0.0, 0.0).expect("place it");
        let group = b.compound(&[beside, alone]).expect("a group");
        for (h, more) in [(alone, 0.0), (moved.expect("moved"), 0.0), (group, 24.0)] {
            let s = b.survey(h).expect("survey");
            assert_eq!(s.solids, usize::from(more > 0.0), "{name}: {s:?}");
            assert!((s.volume - more / 3.0).abs() < 1e-9, "{name}: {s:?}");
            assert!((s.area - area - more).abs() < 1e-6, "{name}: {s:?}");
            assert_eq!(s.open.loose_faces, s.faces - 6 * s.solids, "{name}: {s:?}");
            assert_eq!(b.has_open_surface(h), Ok(true), "{name}");
            let volume = body_volume(&mut b, h);
            assert!(volume.is_err(), "{name}: {volume:?}");
        }
        // On a wall, and beside it.
        for (at, gap) in [([4.0, 4.0, 9.0], 0.0), ([4.0, 4.0, 13.0], 3.0)] {
            let [distance, separation, common] = near(&mut b, alone, at);
            assert_eq!(distance.map(|d| (d - gap).abs() < 1e-9), Ok(true), "{name}");
            assert_eq!(common.is_err(), gap == 0.0, "{name}: {common:?}");
            assert!((separation.unwrap_or(gap) - gap).abs() < 1e-9, "{name}");
        }
        // In it: a gap to the wall, but whether it is free there nobody knows.
        let [_, separation, common] = near(&mut b, alone, [5.0; 3]);
        assert!(common.is_err(), "{name}: {common:?}");
        assert!(!separation.is_ok_and(|gap| gap > 0.0), "{name}");
    }
}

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

/// A bar with three flutes that turns as it rises, its walls cut at the heights `up`.
fn fluted(up: &[f64]) -> Triangles {
    const WALLS: usize = 6;
    let mut out = Triangles::default();
    for (&z, k) in up.iter().flat_map(|z| (0..WALLS).map(move |k| (z, k))) {
        let round = std::f64::consts::TAU * k as f64 / WALLS as f64 + 0.05 * z;
        let r = [8.0, 10.0][k % 2];
        out.corners.push([r * round.cos(), r * round.sin(), z]);
    }
    let ends = [up[0], up[up.len() - 1]].map(|z| {
        out.corners.push([0.0, 0.0, z]);
        out.corners.len() as u32 - 1
    });
    let at = |i: usize, k: usize| (i * WALLS + k % WALLS) as u32;
    let top = up.len() - 1;
    for k in 0..WALLS {
        out.faces.push(vec![[ends[0], at(0, k + 1), at(0, k)]]);
        out.faces.push(vec![[ends[1], at(top, k), at(top, k + 1)]]);
        let wall = (0..top).flat_map(|i| {
            let four = [at(i, k), at(i, k + 1), at(i + 1, k + 1), at(i + 1, k)];
            [[0, 1, 2], [0, 2, 3]].map(|t| t.map(|c: usize| four[c]))
        });
        out.faces.push(wall.collect());
    }
    out
}

// Value: protects=a wall cut into triangles thinner than 1e-4 mm, as the flank of a helical gear is, takes about as long to read as another body of as many triangles; fails_when=the places around each two that lie near one another are asked how often the surface goes round them, though nothing crosses (a gear of 87,000 triangles took 19 s, not 4 s); why_new=no test had such triangles; seam=none; no_claim=how long the kernel takes for its part.
#[test]
fn a_wall_of_slivers_is_read_in_time() {
    let mut b = OcctBackend::new();
    let up = |i: usize| (i / 10) as f64 * 0.05 + (i % 10) as f64 * 1e-5;
    let bar = fluted(&(0..=800).map(up).collect::<Vec<_>>());
    let triangles: usize = bar.faces.iter().map(Vec::len).sum();
    let ball = ball((triangles as f64 / 4.0).sqrt() as usize);
    let [took, usual] = [bar, ball].map(|body| {
        let text = step(&[("body", "TESSELLATED_SOLID", &body)]);
        let (took, h) = seconds(|| read(&mut b, &text));
        assert_eq!(b.solids_of(h).expect("solids").len(), 1);
        let volume = b.volume(h).expect("volume");
        assert!((volume - body.volume()).abs() < 1e-4, "{volume} mm³");
        took
    });
    println!("{took:.1} s, and {usual:.1} s");
    assert!(took < 5.0 * usual, "{took} s, not {usual} s");
}

// Value: protects=whether a large mesh runs through itself is told for that mesh, each time it is asked; fails_when=what came out for one is taken for another with as many triangles, which differs in one corner; why_new=what came out is kept, and no test asked about two such bodies in turn; seam=none; no_claim=small meshes, for which nothing is kept.
#[test]
fn what_is_kept_of_one_mesh_is_not_told_of_another() {
    let mut b = OcctBackend::new();
    let bar = fluted(&(0..=100).map(|i| i as f64 * 0.1).collect::<Vec<_>>());
    // The middle of its top is drawn in below its bottom.
    let mut drawn = bar.clone();
    drawn.corners.last_mut().expect("a corner")[2] = -1.0;
    for _ in 0..2 {
        for (body, twice) in [(&bar, false), (&drawn, true)] {
            let h = read(&mut b, &stl(body));
            let s = b.survey(h).expect("survey");
            assert_eq!(s.open.is_empty(), !twice, "{s:?}");
            assert_eq!(body_volume(&mut b, h).is_ok(), !twice);
        }
    }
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
