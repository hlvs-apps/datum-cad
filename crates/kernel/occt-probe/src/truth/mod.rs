// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The right answers, without a line of the kernel: a body is solids with a formula, joined by union, intersection and
//! difference. Its volume is the lengths inside, added up over a grid of parallel lines.

mod near;
mod solid;
mod space;

use crate::shape_text::Node;
pub use near::overlap;
use solid::{Form, Solid};
pub use space::{add, cross, dot, norm, scale, sub, V3};
use space::{frame, unit, Place, Random};

enum Tree {
    Leaf(Solid),
    Union(Vec<Tree>),
    Common(Vec<Tree>),
    /// The first without all others.
    Cut(Vec<Tree>),
}
use Tree::*;

pub struct Body(Tree);

/// A number and how far off it may be.
#[derive(Clone, Copy, Debug, Default)]
pub struct Number {
    pub value: f64,
    pub error: f64,
}

impl Body {
    /// An error means that the shape has no formula.
    pub fn new(n: &Node) -> Result<Body, String> {
        Ok(Body(build(n, Place::HOME)?))
    }

    /// The signed distance to the surface: exact for one solid, otherwise never more than the real one.
    pub fn distance(&self, p: V3) -> f64 {
        fn go(t: &Tree, p: V3) -> f64 {
            match t {
                Leaf(s) => s.distance(p),
                Union(k) => k.iter().map(|t| go(t, p)).fold(f64::INFINITY, f64::min),
                Common(k) => k.iter().map(|t| go(t, p)).fold(f64::NEG_INFINITY, f64::max),
                Cut(k) => k[1..].iter().fold(go(&k[0], p), |v, t| v.max(-go(t, p))),
            }
        }
        go(&self.0, p)
    }

    pub fn holds(&self, p: V3) -> bool {
        fn go(t: &Tree, p: V3) -> bool {
            match t {
                Leaf(s) => s.holds(p),
                Union(k) => k.iter().any(|t| go(t, p)),
                Common(k) => k.iter().all(|t| go(t, p)),
                Cut(k) => go(&k[0], p) && !k[1..].iter().any(|t| go(t, p)),
            }
        }
        go(&self.0, p)
    }

    /// A ball around the body: its middle and its radius.
    pub fn around(&self) -> (V3, f64) {
        fn go(t: &Tree) -> (V3, f64) {
            match t {
                Leaf(s) => s.around(),
                Cut(k) => go(&k[0]),
                Common(k) => k[1..].iter().map(go).fold(go(&k[0]), |a, b| if b.1 < a.1 { b } else { a }),
                Union(k) => k[1..].iter().map(go).fold(go(&k[0]), |(c, r), (d, s)| {
                    let apart = norm(sub(d, c));
                    if apart + s <= r {
                        (c, r)
                    } else if apart + r <= s {
                        (d, s)
                    } else {
                        let both = (apart + r + s) / 2.0;
                        (add(c, scale(sub(d, c), (both - r) / apart)), both)
                    }
                }),
            }
        }
        go(&self.0)
    }

    /// How much of the line o + t d (d of length 1) lies inside; `piece` gets every piece.
    fn length(&self, o: V3, d: V3, t: &mut Vec<f64>, mut piece: impl FnMut(f64, f64)) -> f64 {
        fn go(tree: &Tree, o: V3, d: V3, t: &mut Vec<f64>) {
            match tree {
                Leaf(s) => s.crossings(o, d, t),
                Union(k) | Common(k) | Cut(k) => k.iter().for_each(|k| go(k, o, d, t)),
            }
        }
        t.clear();
        go(&self.0, o, d, t);
        t.sort_by(f64::total_cmp);
        let mut sum = 0.0;
        for w in t.windows(2) {
            if w[1] - w[0] > 1e-14 && self.holds(add(o, scale(d, 0.5 * (w[0] + w[1])))) {
                sum += w[1] - w[0];
                piece(w[0], w[1]);
            }
        }
        sum
    }

    /// The volume, from n x n lines in the direction `d` through the rectangle `x` by `y` of the plane at `o`.
    fn volume_along(&self, d: V3, o: V3, x: (f64, f64), y: (f64, f64), n: usize) -> f64 {
        let (u, v) = frame(d);
        let (dx, dy) = ((x.1 - x.0) / n as f64, (y.1 - y.0) / n as f64);
        let mut rows: Vec<(f64, f64)> = (0..n).map(|i| (y.0 + (i as f64 + 0.5) * dy, 0.0)).collect();
        let cores = std::thread::available_parallelism().map_or(1, |c| c.get());
        std::thread::scope(|threads| {
            for rows in rows.chunks_mut(n.div_ceil(cores)) {
                threads.spawn(move || {
                    let mut t = vec![];
                    for (y, sum) in rows {
                        for j in 0..n {
                            let from = add(add(o, scale(v, *y)), scale(u, x.0 + (j as f64 + 0.5) * dx));
                            *sum += self.length(from, d, &mut t, |_, _| ());
                        }
                    }
                });
            }
        });
        rows.iter().map(|r| r.1).sum::<f64>() * dx * dy
    }

    /// The volume from three directions; the error is the farthest of the three from their middle.
    pub fn volume(&self, lines: usize) -> Number {
        const DIRECTIONS: [V3; 3] = [[0.5377, 0.2411, 0.8079], [-0.3123, 0.7717, 0.5541], [0.8313, -0.4021, 0.3837]];
        let (c, r) = self.around();
        let side = (-1.0001 * r, 1.0001 * r);
        let v: [f64; 3] = std::array::from_fn(|i| self.volume_along(unit(DIRECTIONS[i]), c, side, side, lines + 37 * i));
        let value = v.iter().sum::<f64>() / 3.0;
        Number { value, error: v.iter().fold(0.0, |e, x| e.max((x - value).abs())) }
    }

    /// Least x, y, z and greatest x, y, z, from n x n lines along each axis: never too large.
    pub fn extent(&self, n: usize) -> [f64; 6] {
        let (c, r) = self.around();
        let mut out = [0.0; 6];
        let mut t = vec![];
        for k in 0..3 {
            let axis = |i: usize| std::array::from_fn(|j| if j == i % 3 { 1.0 } else { 0.0 });
            let (d, u, v): (V3, V3, V3) = (axis(k), axis(k + 1), axis(k + 2));
            let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
            let at = |i: usize| r * (2.0 * (i as f64 + 0.5) / n as f64 - 1.0);
            for i in 0..n {
                for j in 0..n {
                    let from = add(add(c, scale(u, at(i))), scale(v, at(j)));
                    self.length(from, d, &mut t, |a, b| {
                        lo = lo.min(a);
                        hi = hi.max(b);
                    });
                }
            }
            (out[k], out[k + 3]) = (c[k] + lo, c[k] + hi);
        }
        out
    }

    /// How many separate pieces the body has, by a grid of n x n x n points. A thin edge falls into specks between the
    /// points: what has less than a thousandth of all points is left out.
    pub fn pieces(&self, n: usize) -> usize {
        let (c, r) = self.around();
        let at = |i: usize| r * (2.0 * (i as f64 + 0.5) / n as f64 - 1.0);
        let mut left: Vec<bool> =
            (0..n * n * n).map(|i| self.holds([c[0] + at(i / (n * n)), c[1] + at(i / n % n), c[2] + at(i % n)])).collect();
        let all = left.iter().filter(|&&inside| inside).count();
        let (mut pieces, mut reached) = (0, vec![]);
        for start in 0..left.len() {
            if !std::mem::take(&mut left[start]) {
                continue;
            }
            let mut size = 0;
            reached.push(start);
            while let Some(i) = reached.pop() {
                size += 1;
                for (step, place) in [(n * n, i / (n * n)), (n, i / n % n), (1, i % n)] {
                    for next in [(place > 0).then(|| i - step), (place + 1 < n).then(|| i + step)].into_iter().flatten() {
                        if std::mem::take(&mut left[next]) {
                            reached.push(next);
                        }
                    }
                }
            }
            pieces += usize::from(size * 1000 >= all);
        }
        pieces
    }

    /// Up to `count` points near the body, none within 0.02 mm of its surface, each with whether it is inside.
    pub fn test_points(&self, count: usize) -> Vec<(V3, bool)> {
        let (c, r) = self.around();
        let mut random = Random(7);
        let mut points = vec![];
        for _ in 0..20_000 {
            if points.len() == count {
                break;
            }
            let p: V3 = std::array::from_fn(|i| c[i] + r * (2.0 * random.next() - 1.0));
            let v = self.distance(p);
            if v.abs() >= 0.02 && v <= 1.0 {
                points.push((p, self.holds(p)));
            }
        }
        points
    }
}

fn build(n: &Node, at: Place) -> Result<Tree, String> {
    let leaf = |form| Ok(Leaf(Solid { form, place: at }));
    let kids = || -> Result<Vec<Tree>, String> {
        n.child(0)?;
        n.kid.iter().map(|k| build(k, at)).collect()
    };
    match n.op.as_str() {
        "sphere" => leaf(Form::Ball { r: n.x(0)? }),
        "cyl" => leaf(Form::Cylinder { r: n.x(0)?, h: n.x(1)? }),
        "rcyl" => leaf(Form::RoundedCylinder { r: n.x(0)?, h: n.x(1)?, edge: n.x(2)? }),
        "cone" => leaf(Form::Cone { bottom: n.x(0)?, top: n.x(1)?, h: n.x(2)? }),
        "box" => leaf(Form::Block { size: [n.x(0)?, n.x(1)?, n.x(2)?] }),
        "torus" | "ring" => leaf(Form::Ring { r: n.x(0)?, across: n.x(1)?, along: n.x(1)?, degrees: 360.0 }),
        "ering" => {
            leaf(Form::Ring { r: n.x(0)?, across: n.x(1)?, along: n.x(2)?, degrees: n.x(3).unwrap_or(360.0) })
        }
        "ellext" => leaf(Form::EllipticBar { a: n.x(0)?, b: n.x(1)?, h: n.x(2)? }),
        "ngon" => leaf(Form::Prism { sides: n.x(0)? as usize, inner: n.x(1)?, h: n.x(2)? }),
        "half" => leaf(Form::Half),
        "move" => build(n.child(0)?, at.after(&Place::moved([n.x(0)?, n.x(1)?, n.x(2)?]))),
        "rot" => build(n.child(0)?, at.after(&Place::turned([n.x(0)?, n.x(1)?, n.x(2)?], n.x(3)?))),
        "mirrorx" => build(n.child(0)?, at.after(&Place::mirror_x())),
        "nurbs" | "step" | "unify" => build(n.child(0)?, at),
        "fuse" | "union" => Ok(Union(kids()?)),
        "common" => Ok(Common(kids()?)),
        "cut" => Ok(Cut(kids()?)),
        other => Err(format!("no formula for {other}")),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::shape_text::parse;
    use std::f64::consts::PI;

    fn body(s: &str) -> Body {
        Body::new(&parse(s).unwrap()).unwrap()
    }

    /// The volume that two balls share, their middles `d` apart.
    pub fn lens(a: f64, b: f64, d: f64) -> f64 {
        PI * (a + b - d).powi(2) * (d * d + 2.0 * d * b - 3.0 * b * b + 2.0 * d * a + 6.0 * b * a - 3.0 * a * a) / (12.0 * d)
    }

    #[test]
    fn the_volume_from_lines_is_that_of_the_formula() {
        for (shape, right) in [
            ("(sphere 3)", 36.0 * PI),
            ("(box 2 3 4)", 24.0),
            ("(cyl 3 7)", 63.0 * PI),
            // The core, and what the rounded rims leave of the rest.
            ("(rcyl 6 13 3)", 36.0 * PI * 7.0 + 2.0 * PI * (27.0 + 13.5 * PI + 18.0)),
            ("(rot 1 2 3 40 (cone 4 1 6))", 42.0 * PI),
            ("(torus 8 3)", 144.0 * PI * PI),
            ("(ering 2 2 2)", 16.0 * PI * PI),
            ("(ering 20 5 3 120)", 200.0 * PI * PI),
            ("(ellext 5 3 7)", 105.0 * PI),
            ("(ngon 6 5 4)", 200.0 * 3f64.sqrt()),
            ("(common (move 0 0 -5 (cyl 2 10)) (move 0 5 0 (rot 1 0 0 90 (cyl 2 10))))", 128.0 / 3.0),
            ("(common (sphere 5) (move 7 0 0 (sphere 4)))", lens(5.0, 4.0, 7.0)),
            ("(cut (sphere 5) (move 7 0 0 (sphere 4)))", 500.0 / 3.0 * PI - lens(5.0, 4.0, 7.0)),
            ("(cut (mirrorx (box 4 5 6)) (move -3 1 -1 (box 1 1 9)))", 114.0),
            ("(union (box 1 2 3) (move 9 0 0 (sphere 1)))", 6.0 + 4.0 / 3.0 * PI),
        ] {
            let v = body(shape).volume(300);
            assert!((v.value - right).abs() < 2e-4 * right && v.error < 1e-3 * right, "{shape}: {v:?} for {right}");
        }
    }

    #[test]
    fn the_pieces_of_a_bar_that_is_cut_through() {
        let bar = "(cut (box 9 1 1) (move 4 -1 -1 (box 1 3 3)))";
        assert_eq!(body("(sphere 3)").pieces(50), 1);
        assert_eq!(body(bar).pieces(100), 2);
        assert_eq!(body(&format!("(cut {bar} (move 7 -1 -1 (box 1 3 3)))")).pieces(100), 3);
    }

    #[test]
    fn the_extent_of_a_turned_bar() {
        let e = body("(move 1 2 3 (rot 0 0 1 90 (box 4 5 6)))").extent(100);
        for (x, right) in e.iter().zip([-4.0, 2.0, 3.0, 1.0, 6.0, 9.0]) {
            assert!((x - right).abs() < 1e-9, "{e:?}");
        }
    }

    #[test]
    fn test_points_are_on_both_sides_and_off_the_surface() {
        let b = body("(cut (box 10 10 10) (move 5 5 -1 (cyl 2 12)))");
        let p = b.test_points(300);
        assert_eq!(p.len(), 300);
        assert!(p.iter().filter(|p| p.1).count() > 50 && p.iter().filter(|p| !p.1).count() > 50);
        assert!(p.iter().all(|(p, _)| b.distance(*p).abs() >= 0.02));
    }

    #[test]
    fn a_shape_without_a_formula_is_an_error() {
        for s in ["(fillet 1 (box 1 2 3))", "(cut)", "(sphere)", "(union (box 1 2 3) (shell 1 (box 1 1 1)))"] {
            assert!(Body::new(&parse(s).unwrap()).is_err(), "{s}");
        }
    }
}
