//! What stands in a tessellated STEP file is a body of the design afterwards, or an error that names
//! it (`src/facets.cpp`).

mod common;

use common::tessellated::{read, step, Triangles};
use datum_core::geom::GeometryBackend;
use datum_occt::OcctBackend;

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
