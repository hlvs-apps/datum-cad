// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Whether the common, the union and the difference of two bodies are what lines through both bodies say.

use crate::{say, shapes, Outcome};
use occt_bop::Operation;
use occt_classify::inter::Inter;
use occt_geom::{Curve, GeomAdaptorCurve, HCurve, Line};
use occt_gp::{Ax1, Dir, Lin, Pnt, Trsf, Vec3};
use occt_topo::{Location, Shape};

/// Numbers from 0 to 1 that look like chance and are the same on every run.
struct Chance(u64);

impl Chance {
    fn next(&mut self) -> f64 {
        self.0 = self.0.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1_442_695_040_888_963_407);
        ((self.0 >> 33) as f64) / (1u64 << 31) as f64
    }

    fn way(&mut self) -> Outcome<Dir> {
        loop {
            let v = [0; 3].map(|_| 2.0 * self.next() - 1.0);
            let far = v.iter().map(|x| x * x).sum::<f64>();
            if far > 0.01 && far < 1.0 {
                return Ok(Dir::new(v[0], v[1], v[2])?);
            }
        }
    }

    fn turn(&mut self, about: Pnt) -> Outcome<Trsf> {
        let axis = Ax1::new(about, self.way()?);
        Ok(Trsf::rotation(&axis, std::f64::consts::TAU * self.next()))
    }
}

fn bounds(s: &Shape) -> Outcome<[[f64; 2]; 3]> {
    let mut b = occt_bnd::BndBox::new();
    occt_brepbnd::add_optimal(s, &mut b, false, false)?;
    let (x0, y0, z0, x1, y1, z1) = b.get().map_err(|_| "a shape without a box")?;
    Ok([[x0, x1], [y0, y1], [z0, z1]])
}

fn middle(b: &[[f64; 2]; 3]) -> [f64; 3] {
    b.map(|r| 0.5 * (r[0] + r[1]))
}

fn volume(s: &Shape) -> Outcome<f64> {
    Ok(occt_gprop::brep_gprop::volume_properties_eps(s, 1e-7, false, false)?.0.mass())
}

/// Where a line is inside a body. None if it touches the body somewhere, so that this cannot be told.
fn inside(met: &mut Option<Inter>, line: &Lin) -> Outcome<Option<Vec<[f64; 2]>>> {
    let Some(met) = met else { return Ok(Some(vec![])) };
    let curve = HCurve::new(Curve::Line(Line::new(*line.position())));
    met.init(&GeomAdaptorCurve::new(&curve)?)?;
    let mut hits = vec![];
    while met.more() {
        hits.push(met.point()?.w);
        met.next()?;
    }
    hits.sort_by(f64::total_cmp);
    hits.dedup_by(|a, b| (*a - *b).abs() < 1e-7);
    Ok((hits.len() % 2 == 0).then(|| hits.chunks(2).map(|c| [c[0], c[1]]).collect()))
}

/// How much of the line is on other sides of `result` than of what `keep` makes of the two.
fn astray(a: &[[f64; 2]], b: &[[f64; 2]], result: &[[f64; 2]], keep: fn(bool, bool) -> bool) -> f64 {
    let mut at: Vec<f64> = [a, b, result].iter().flat_map(|x| x.iter().flatten().copied()).collect();
    at.sort_by(f64::total_cmp);
    let is_in = |x: &[[f64; 2]], t: f64| x.iter().any(|r| t > r[0] && t < r[1]);
    let parts = at.windows(2).map(|w| {
        let t = 0.5 * (w[0] + w[1]);
        if keep(is_in(a, t), is_in(b, t)) == is_in(result, t) { 0.0 } else { w[1] - w[0] }
    });
    // (Shorter ones are the tolerance of the borders.)
    parts.filter(|x| *x > 1e-5).sum()
}

/// A shape, a STEP file, or `file#2`: the second part of one.
fn one_of(name: &str) -> Outcome<Shape> {
    let (file, number) = name.rsplit_once('#').map_or((name, None), |(f, n)| (f, n.parse::<usize>().ok()));
    let s = if file.ends_with(".step") { crate::commands::read_step(file)? } else { crate::ds::operand(file)? };
    match number {
        None => Ok(s),
        Some(n) => {
            let mut parts = occt_topo::topods::Iterator::new(&s, true, true).collect::<Vec<_>>();
            if n == 0 || parts.is_empty() {
                return Err("no such part".into());
            }
            let k = (n - 1) % parts.len();
            Ok(parts.swap_remove(k))
        }
    }
}

/// `agree <a> <b> <lines each way> <seed> [as]`: both are turned to a crooked place. Without `as` the second is put
/// somewhere near the first.
pub fn run(a: &str, b: &str, n: usize, seed: u64, as_they_are: bool) -> Outcome<()> {
    let mut chance = Chance(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ 0x1234_5678);
    let (mut a, mut b) = (one_of(a)?, one_of(b)?);
    if !as_they_are {
        let boxes = [bounds(&a)?, bounds(&b)?];
        let mid = middle(&boxes[1]);
        b = b.moved(&Location::new(&chance.turn(Pnt::new(mid[0], mid[1], mid[2]))?));
        let to: Vec<f64> = (0..3).map(|i| {
            let [low, high] = boxes[0][i];
            low + (high - low) * chance.next() - mid[i]
        }).collect();
        b = b.moved(&Location::new(&Trsf::translation(&Vec3::new(to[0], to[1], to[2]))));
    }
    let all = chance.turn(Pnt::new(0.0, 0.0, 0.0))?;
    (a, b) = (a.moved(&Location::new(&all)), b.moved(&Location::new(&all)));
    let (va, vb) = (volume(&a)?, volume(&b)?);
    say!("operands {va:.6} {vb:.6}");
    let kinds: [(&str, Operation, fn(bool, bool) -> bool); 3] = [
        ("common", Operation::Common, |a, b| a && b),
        ("fuse", Operation::Fuse, |a, b| a || b),
        ("cut", Operation::Cut, |a, b| a && !b),
    ];
    let mut results = vec![];
    for (name, op, _) in &kinds {
        match shapes::boolean(*op, vec![a.clone(), b.clone()]) {
            Ok(s) => {
                let has_faces = occt_topo::Explorer::find(&s, occt_topo::ShapeEnum::Face).more();
                let valid = occt_check::Analyzer::new(&s, true).and_then(|a| a.is_valid_shape())?;
                results.push((if has_faces { volume(&s)? } else { 0.0 }, has_faces.then_some(s)));
                say!("volume_{name} {:.6} {valid}", results[results.len() - 1].0);
            }
            Err(e) => {
                say!("refused {name} {e}");
                return Ok(());
            }
        }
    }
    let (c, f, d) = (results[0].0, results[1].0, results[2].0);
    say!("sums {:.6} {:.6}", c + d - va, f + c - va - vb);
    // Lines through what both boxes have in common.
    let boxes = [bounds(&a)?, bounds(&b)?];
    let room: Vec<[f64; 2]> = (0..3).map(|i| [boxes[0][i][0].max(boxes[1][i][0]), boxes[0][i][1].min(boxes[1][i][1])]).collect();
    if room.iter().any(|r| r[1] <= r[0]) {
        say!("lines 0 0 0 0.0");
        return Ok(());
    }
    let start = Lin::from_pnt_dir(Pnt::new(0.0, 0.0, 0.0), Dir::new(0.0, 0.0, 1.0)?);
    let see = |s: &Shape| Inter::with_line(s, &start, 1e-7).map(Some);
    let mut met = [see(&a)?, see(&b)?];
    let mut made = vec![];
    for (_, s) in &results {
        made.push(match s { Some(s) => see(s)?, None => None });
    }
    let (mut told, mut unknown, mut wrong, mut off, mut first) = (0, 0, 0, 0.0f64, String::new());
    for _ in 0..n * n {
        let at: Vec<f64> = room.iter().map(|r| r[0] + (r[1] - r[0]) * chance.next()).collect();
        let line = Lin::from_pnt_dir(Pnt::new(at[0], at[1], at[2]), chance.way()?);
        let (Some(ia), Some(ib)) = (inside(&mut met[0], &line)?, inside(&mut met[1], &line)?) else {
            unknown += 1;
            continue;
        };
        let mut worst = (0.0, "");
        let mut is_told = true;
        for (k, (name, _, keep)) in kinds.iter().enumerate() {
            match inside(&mut made[k], &line)? {
                Some(r) => {
                    let x = astray(&ia, &ib, &r, *keep);
                    if x > worst.0 { worst = (x, name); }
                }
                None => is_told = false,
            }
        }
        if !is_told { unknown += 1 } else { told += 1 }
        if worst.0 > 1e-3 {
            wrong += 1;
            off += worst.0;
            if first.is_empty() {
                let d = line.direction();
                first = format!("{} by {:.5} on {:?} {:?}", worst.1, worst.0, at, [d.x(), d.y(), d.z()]);
            }
        }
    }
    say!("lines {told} {unknown} {wrong} {off:.5} {first}");
    Ok(())
}
