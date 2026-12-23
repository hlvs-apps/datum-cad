//! A STEP file may hold nothing but triangles. Such a body is moved, turned, mirrored, repeated and
//! assembled like any other: its triangles are where the matrix puts them.

use datum_core::geom::{lower, GeometryBackend, Handle};
use datum_core::pipeline::compile_path;
use datum_occt::OcctBackend;
use std::path::Path;

/// A 10 x 20 x 30 box of six TRIANGULATED_FACEs, with a corner in the origin.
const BOX: &str = concat!(
    env!("CARGO_MANIFEST_DIR"),
    "/tests/fixtures/triangles_only_box.step"
);
const SIZE: [f64; 3] = [10.0, 20.0, 30.0];

/// Where a point goes: a matrix with a translation, row by row.
#[derive(Clone, Copy)]
struct Matrix([[f64; 4]; 3]);

impl Matrix {
    const NONE: Matrix = Matrix([
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
    ]);

    fn at(&self, p: [f64; 3]) -> [f64; 3] {
        self.0
            .map(|r| r[0] * p[0] + r[1] * p[1] + r[2] * p[2] + r[3])
    }

    /// `self`, and then `next`.
    fn then(self, next: Matrix) -> Matrix {
        let column = |k: usize| [self.0[0][k], self.0[1][k], self.0[2][k]];
        let mut out = Matrix::NONE;
        for (row, r) in out.0.iter_mut().zip(next.0) {
            for (k, value) in row.iter_mut().enumerate() {
                let c = column(k);
                *value = r[0] * c[0] + r[1] * c[1] + r[2] * c[2] + if k == 3 { r[3] } else { 0.0 };
            }
        }
        out
    }

    fn moved(by: [f64; 3]) -> Matrix {
        let mut m = Matrix::NONE;
        for (row, by) in m.0.iter_mut().zip(by) {
            row[3] = by;
        }
        m
    }

    /// Turned by `angle` about `axis` through the origin.
    fn turned(axis: [f64; 3], angle: f64) -> Matrix {
        let [x, y, z] = unit(axis);
        let (s, c) = angle.sin_cos();
        let d = 1.0 - c;
        Matrix([
            [c + x * x * d, x * y * d - z * s, x * z * d + y * s, 0.0],
            [y * x * d + z * s, c + y * y * d, y * z * d - x * s, 0.0],
            [z * x * d - y * s, z * y * d + x * s, c + z * z * d, 0.0],
        ])
    }

    /// Mirrored at the plane through the origin with this normal.
    fn mirrored(normal: [f64; 3]) -> Matrix {
        let n = unit(normal);
        let mut m = Matrix::NONE;
        for (i, row) in m.0.iter_mut().enumerate() {
            for (value, k) in row.iter_mut().zip(n) {
                *value -= 2.0 * n[i] * k;
            }
        }
        m
    }
}

fn unit(v: [f64; 3]) -> [f64; 3] {
    let length = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    v.map(|c| c / length)
}

/// Numbers from -1 to 1 that are the same on every run.
struct Numbers(u64);

impl Numbers {
    fn next(&mut self) -> f64 {
        self.0 = (self.0.wrapping_mul(6364136223846793005)).wrapping_add(1442695040888963407);
        (self.0 >> 33) as f64 / (1u64 << 30) as f64 - 1.0
    }

    fn three(&mut self, size: f64) -> [f64; 3] {
        [(); 3].map(|()| self.next() * size)
    }
}

fn import(b: &mut OcctBackend) -> Handle {
    b.import_step(Path::new(BOX)).expect("import").0
}

fn near(what: &str, is: [f64; 3], should_be: [f64; 3]) {
    let off = (0..3).map(|k| (is[k] - should_be[k]).abs());
    let off = off.fold(0.0, f64::max);
    assert!(off < 1e-6, "{what}: {is:?}, not {should_be:?}");
}

/// Whether `h` is the box where each of `places` puts it, the copies apart from one another.
fn is_at(b: &mut OcctBackend, h: Handle, places: &[Matrix], what: &str) {
    let corners: Vec<[f64; 3]> = (places.iter())
        .flat_map(|m| {
            let corner = |i: usize| [0, 1, 2].map(|k| SIZE[k] * ((i >> k) & 1) as f64);
            (0..8).map(move |i| m.at(corner(i)))
        })
        .collect();
    let bound = |pick: fn(f64, f64) -> f64| {
        [0, 1, 2].map(|k| corners.iter().map(|c| c[k]).reduce(pick).expect("a corner"))
    };
    let s = b.survey(h).expect("survey");
    near(&format!("{what}: box min"), s.bbox_min, bound(f64::min));
    near(&format!("{what}: box max"), s.bbox_max, bound(f64::max));
    let n = places.len() as f64;
    let middles: Vec<[f64; 3]> = places.iter().map(|m| m.at(SIZE.map(|s| s / 2.0))).collect();
    let middle = [0, 1, 2].map(|k| middles.iter().map(|m| m[k]).sum::<f64>() / n);
    near(&format!("{what}: middle"), s.centroid, middle);
    let volume = b.volume(h).expect("volume");
    assert!(
        (volume - 6000.0 * n).abs() < 1e-5 * n,
        "{what}: volume {volume}"
    );
    assert!(
        (s.area - 2200.0 * n).abs() < 1e-6 * n,
        "{what}: area {}",
        s.area
    );
}

// Value: protects=a body of triangles is where a chain of moves, turns, mirrors and placements puts it, and the body it was made from stays where it was; fails_when=one of them leaves the triangles behind or moves those of the other copies too; why_new=`move` and `rotate` returned such a body unmoved; seam=none; no_claim=booleans on such bodies.
#[test]
fn a_chain_of_moves_puts_the_triangles_where_the_matrix_says() {
    let mut r = Numbers(70);
    let mut b = OcctBackend::new();
    let whole = import(&mut b);
    let mut known = vec![(whole, Matrix::NONE)];
    for step in 0..160 {
        // From any body that was made before, so that several come from the same one.
        let pick = ((r.next() + 1.0) / 2.0 * known.len() as f64) as usize;
        let (from, m) = known[pick.min(known.len() - 1)];
        let (h, next) = match step % 4 {
            0 => {
                let by = r.three(300.0);
                (b.translate(from, by[0], by[1], by[2]), Matrix::moved(by))
            }
            1 => {
                let (axis, angle) = (r.three(1.0), r.next() * 7.0);
                let turned = b.rotate(from, axis[0], axis[1], axis[2], angle);
                (turned, Matrix::turned(axis, angle))
            }
            2 => {
                let n = r.three(1.0);
                (b.mirror(from, n[0], n[1], n[2]), Matrix::mirrored(n))
            }
            _ => {
                let (axis, angle, by) = (r.three(1.0), r.next() * 7.0, r.three(300.0));
                let placed = Matrix::turned(axis, angle).then(Matrix::moved(by));
                (b.locate(from, axis, angle, by), placed)
            }
        };
        known.push((
            h.unwrap_or_else(|e| panic!("step {step}: {e:?}")),
            m.then(next),
        ));
    }
    for (i, &(h, m)) in known.iter().enumerate() {
        is_at(&mut b, h, &[m], &format!("body {i}"));
    }
    // Several at once, some of them made from others.
    let (handles, places): (Vec<Handle>, Vec<Matrix>) = (known.iter().step_by(20).copied()).unzip();
    let all = b.compound(&handles).expect("compound");
    is_at(&mut b, all, &places, "together");
}

/// The solid of the design `body`, which has the box as `tess`.
fn built(b: &mut OcctBackend, body: &str) -> Handle {
    let dir = tempfile::tempdir().expect("a directory");
    std::fs::copy(BOX, dir.path().join("box.step")).expect("copy the box");
    let file = dir.path().join("design.datum");
    let source = format!(
        "import_geometry tess \"box.step\";\nfn main() {{ process cnc_mill; emit d(); }}\n{body}\n"
    );
    std::fs::write(&file, source).expect("write the design");
    let result = compile_path(&file);
    let design = result.design.as_ref();
    let design = design.unwrap_or_else(|| panic!("{body}: {:?}", result.diagnostics));
    assert!(result.accepted(), "{body}: {:?}", result.diagnostics);
    lower(design, b).unwrap_or_else(|e| panic!("{body}: {e:?}"))
}

// Value: protects=everything the language has to put a body somewhere works on triangles too; fails_when=a pattern, a union or a mirrored copy leaves its copies in one place; why_new=they are all built from the same two moves, which did nothing; seam=none; no_claim=other ways to change a body.
#[test]
fn the_language_moves_triangles_too() {
    use std::f64::consts::PI;
    let x = [1.0, 0.0, 0.0];
    let z = [0.0, 0.0, 1.0];
    let by = |x: f64, y: f64, z: f64| Matrix::moved([x, y, z]);
    let circle = |k: f64| by(100.0, 0.0, 0.0).then(Matrix::turned(z, k * PI / 2.0));
    let cases: [(&str, Vec<Matrix>); 7] = [
        (
            "fn d() -> Solid { return move(tess, 500mm, 0mm, 0mm); }",
            vec![by(500.0, 0.0, 0.0)],
        ),
        (
            "fn d() -> Solid { return rotate(tess, 1, 0, 0, 90deg); }",
            vec![Matrix::turned(x, PI / 2.0)],
        ),
        (
            "fn d() -> Solid { return mirror(move(tess, 5mm, 0mm, 0mm), 1, 0, 0); }",
            vec![by(5.0, 0.0, 0.0).then(Matrix::mirrored(x))],
        ),
        (
            "fn d() -> Solid { return linear_pattern(tess, 3, 40mm, datum_z()); }",
            (0..3).map(|k| by(0.0, 0.0, 40.0 * k as f64)).collect(),
        ),
        (
            "fn d() -> Solid { return circular_pattern(tess, 4, 100mm, datum_z()); }",
            (0..4).map(|k| circle(k as f64)).collect(),
        ),
        (
            "fn d() -> Solid { return union(tess, move(tess, 20mm, 0mm, 0mm), move(rotate(tess, 0, 0, 1, 90deg), 0mm, 60mm, 0mm)); }",
            vec![
                Matrix::NONE,
                by(20.0, 0.0, 0.0),
                Matrix::turned(z, PI / 2.0).then(by(0.0, 60.0, 0.0)),
            ],
        ),
        (
            "fn part() -> Solid { return rotate(tess, 0, 0, 1, 180deg); }\nfn d() -> Solid { return union(move(part(), 30mm, 0mm, 0mm), move(part(), -30mm, 0mm, 0mm)); }",
            [30.0, -30.0]
                .map(|dx| Matrix::turned(z, PI).then(by(dx, 0.0, 0.0)))
                .to_vec(),
        ),
    ];
    for (body, places) in cases {
        let mut b = OcctBackend::new();
        let h = built(&mut b, body);
        is_at(&mut b, h, &places, body);
    }
}
