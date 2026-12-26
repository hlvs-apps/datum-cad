// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Offsets, thick solids, simple offsets, drafts and middle paths of bodies that are broken, and with arguments that make
//! no sense: there may be any result or error, but no panic.

mod offset3d;

use std::panic::{catch_unwind, AssertUnwindSafe};

use occt_gp::{Ax3, Dir, Pln, Pnt};
use occt_offset::{DraftAngle, JoinType, MakeOffset, MakeOffsetShape, MakeThickSolid, MiddlePath, OffsetMode};
use occt_testkit::golden;
use occt_topo::topods::Iterator as TIterator;
use occt_topo::{topods, Builder, Orientation, Shape, ShapeEnum};
use offset3d::{map, read};

struct Rng(u64);
impl Rng {
    fn next(&mut self, n: usize) -> usize {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        ((z ^ (z >> 31)) % n.max(1) as u64) as usize
    }
    fn of(&mut self, l: &[f64]) -> f64 {
        l[self.next(l.len())]
    }
}

/// The parts put into an empty shape of the same kind.
fn of_parts(like: &Shape, parts: &[Shape]) -> Shape {
    let s = like.empty_copied();
    s.set_free(true);
    for p in parts {
        let _ = Builder.add(&s, p);
    }
    s
}

/// A copy with something wrong: parts left out, twice or turned, at some depth.
fn broken(s: &Shape, r: &mut Rng) -> Shape {
    let mut parts: Vec<Shape> = TIterator::of(s).collect();
    if parts.is_empty() {
        return s.clone();
    }
    let k = r.next(parts.len());
    if s.shape_type() != ShapeEnum::Edge && r.next(4) != 0 {
        parts[k] = broken(&parts[k], r);
        return of_parts(s, &parts);
    }
    match r.next(5) {
        0 => {
            parts.remove(k);
        }
        1 => parts[k].reverse(),
        2 => parts.push(parts[k].clone()),
        3 => parts[k].set_orientation(if r.next(2) == 0 { Orientation::Internal } else { Orientation::External }),
        _ => parts.clear(),
    }
    of_parts(s, &parts)
}

fn some_face(l: &[Shape], r: &mut Rng) -> Option<topods::Face> {
    l.get(r.next(l.len())).and_then(|f| topods::face(f).ok())
}

const SIZES: &[f64] = &[1.0, -1.0, 0.3, -0.3, 0.3, -0.3, 2.0, -2.0, 0.0, 1e-9, -1e-7, 1e-4, 25.0, -25.0, 1e6, -1e5];
const NO_SIZES: &[f64] = &[1.0, -1.0, 1e100, f64::NAN, f64::INFINITY, -f64::INFINITY];

/// One call by chance on the body `s`; `t` is another body whose faces do not belong to it.
fn call(s: &Shape, t: &Shape, sizes: &[f64], r: &mut Rng) -> String {
    let faces = |x: &Shape| map(x, ShapeEnum::Face).iter().cloned().collect::<Vec<Shape>>();
    let (own, other) = (faces(s), faces(t));
    let join = [JoinType::Arc, JoinType::Tangent, JoinType::Intersection][r.next(3)];
    let o = r.of(sizes);
    let tol = r.of(&[1e-3, 1e-3, 1e-3, 1e-7, 1.0, 0.0]);
    let (inter, thick, remove) = (r.next(2) == 0, r.next(3) == 0, r.next(2) == 0);
    let place = |f: &topods::Face| own.iter().position(|x| x.is_same(f)).map_or(0, |i| i + 1);
    let pick = |r: &mut Rng| {
        let from = if r.next(8) == 0 { &other } else { &own };
        some_face(from, r)
    };
    let what = format!("o {o} tol {tol} {join:?} i {inter} t {thick} r {remove}");
    let say = std::env::var_os("OFFSET_SAY").is_some();
    let tell = |x: String| {
        if say {
            eprintln!("  {x}");
        }
    };
    match r.next(9) {
        0..=4 => {
            let mut m = MakeOffset::new();
            m.initialize(s, o, tol, OffsetMode::Skin, inter, false, join, thick, remove);
            let n = r.next(3);
            for _ in 0..n {
                if let Some(f) = pick(r) {
                    tell(format!("closing {}", place(&f)));
                    m.add_face(&f);
                }
            }
            for _ in 0..r.next(3) {
                let own = r.of(sizes);
                if let Some(f) = pick(r) {
                    tell(format!("face {} {own}", place(&f)));
                    m.set_offset_on_face(&f, own);
                }
            }
            tell(format!("MakeOffset {what} c {n}"));
            let e = if n == 0 { m.make_offset_shape() } else { m.make_thick_solid() };
            for x in map(s, ShapeEnum::Edge).iter().chain(own.iter()).chain(other.iter()) {
                let _ = m.generated(x);
                let _ = m.modified(x);
                let _ = m.is_deleted(x);
            }
            format!("MakeOffset {what} c {n}: {:?}", e.map(|()| m.error() as i32))
        }
        5 => {
            let mut m = MakeThickSolid::new();
            let e = m.make_thick_solid_by_simple(s, o);
            format!("BySimple {what}: {:?}", e.map(|()| m.is_done()))
        }
        6 => {
            let mut m = MakeOffsetShape::new();
            let e = m.perform_by_simple(s, o);
            format!("OffsetBySimple {what}: {:?}", e.map(|()| m.is_done()))
        }
        7 => {
            let mut m = DraftAngle::new(s);
            let z = r.of(&[0.0, 1.0, 1e9, f64::NAN]);
            let d = Dir::new(r.of(&[0.0, 1.0, 1e-9]), r.of(&[0.0, 0.2]), 1.0).unwrap();
            let pl = Pln::new(Ax3::from_pnt_dir(Pnt::new(0.0, 0.0, z), Dir::new(0.0, r.of(&[0.0, 0.1]), 1.0).unwrap()));
            let angle = r.of(&[0.1, -0.1, 0.0, 1.5, 3.2, 1e-5, f64::NAN]);
            let mut e = Ok(());
            for _ in 0..1 + r.next(3) {
                let flag = r.next(2) == 0;
                if let Some(f) = pick(r) {
                    e = m.add(&f, &d, angle, &pl, flag);
                    if r.next(3) == 0 {
                        let _ = m.remove(&f);
                    }
                }
            }
            let e = e.and_then(|()| m.build());
            format!("DraftAngle {what}: {:?}", e.map(|()| m.is_done()))
        }
        _ => {
            let (Some(a), Some(b)) = (pick(r), pick(r)) else { return String::new() };
            let m = MiddlePath::new(s, &a, &b).and_then(|mut m| m.build().map(|()| m.is_done()));
            format!("MiddlePath: {m:?}")
        }
    }
}

/// The text of a body in which some of the numbers are others.
fn damaged(text: &str, r: &mut Rng) -> String {
    let mut lines: Vec<String> = text.lines().map(str::to_string).collect();
    let head = lines.iter().position(|l| l.starts_with("Curve2ds")).unwrap_or(0);
    for _ in 0..1 + r.next(3) {
        for _ in 0..50 {
            let k = head + 1 + r.next(lines.len() - head - 1);
            let mut words: Vec<String> = lines[k].split(' ').map(str::to_string).collect();
            let w = r.next(words.len());
            // Mostly numbers with a point: whole ones are places, kinds and lengths of lists.
            let Ok(x) = words[w].parse::<f64>() else { continue };
            if !words[w].contains('.') && r.next(12) != 0 {
                continue;
            }
            let other = [0.0, -x, 1.01 * x, x + 1e-3, x + 1.0, 1e10, 1e-8, 1e100][r.next(8)];
            words[w] = if words[w].contains('.') { format!("{other:?}") } else { format!("{}", r.next(9)) };
            lines[k] = words.join(" ");
            break;
        }
    }
    lines.join("\n") + "\n"
}

/// Bodies whose curves, surfaces, ranges and points do not fit together. `OFFSET_GOLDEN`, `OFFSET_ONLY`, `OFFSET_CASES`
/// and `OFFSET_FROM` as in `run`.
fn run_damaged(cases: usize) {
    let number = |v: &str| std::env::var(v).ok().and_then(|x| x.parse::<usize>().ok());
    let bodies = golden(&std::env::var("OFFSET_GOLDEN").unwrap_or_else(|_| "offset3d_make_small".into()));
    let first = number("OFFSET_FROM").unwrap_or(0);
    let (from, to) = number("OFFSET_ONLY").map_or((first, first + number("OFFSET_CASES").unwrap_or(cases)), |k| (k, k + 1));
    let (mut panics, mut unread) = (Vec::new(), 0);
    for k in from..to {
        let mut r = Rng(k as u64 * 104_729 + 7);
        let text = damaged(bodies[r.next(bodies.len())]["in"].as_str().unwrap(), &mut r);
        if number("OFFSET_ONLY").is_some() {
            if let Some(d) = std::env::var_os("OCCT_DUMP") {
                std::fs::write(std::path::Path::new(&d).join(format!("damaged_{k}.brep")), &text).unwrap();
            }
        }
        let t = read(&bodies[r.next(bodies.len())]["in"]);
        let start = std::time::Instant::now();
        let of_text = catch_unwind(AssertUnwindSafe(|| occt_topo::brep_tools::read(&text).map(|x| x.shape)));
        let s = match of_text {
            Ok(Ok(s)) => s,
            Ok(Err(_)) => {
                unread += 1;
                continue;
            }
            Err(_) => {
                panics.push(format!("{k}: read"));
                continue;
            }
        };
        if std::env::var_os("OFFSET_SAY").is_some() {
            eprintln!("case {k}");
        }
        // Some of them take OCCT and the port many minutes: those are left alone after a while.
        let (tell, told) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let e = catch_unwind(AssertUnwindSafe(|| call(&s, &t, &[1.0, -1.0, 0.3, -0.3, 2.0, -2.0, 0.0], &mut r)));
            tell.send(e.is_ok())
        });
        match told.recv_timeout(std::time::Duration::from_secs(20)) {
            Ok(true) => {}
            Ok(false) => panics.push(k.to_string()),
            Err(_) => println!("{k}: still at it after {} s", start.elapsed().as_secs()),
        }
    }
    println!("{unread} of {} not read", to - from);
    assert!(panics.is_empty(), "{} of {} panic: {panics:?}", panics.len(), to - from);
}

/// `OFFSET_ONLY` takes one case by its number; `OFFSET_CASES` how many there are, `OFFSET_FROM` the first one.
fn run(cases: usize, sizes: &[f64]) {
    let number = |v: &str| std::env::var(v).ok().and_then(|x| x.parse::<usize>().ok());
    let bodies = golden(&std::env::var("OFFSET_GOLDEN").unwrap_or_else(|_| "offset3d_make_small".into()));
    let first = number("OFFSET_FROM").unwrap_or(0);
    let (from, to) = number("OFFSET_ONLY").map_or((first, first + number("OFFSET_CASES").unwrap_or(cases)), |k| (k, k + 1));
    let mut panics = Vec::new();
    for k in from..to {
        let mut r = Rng(k as u64 * 7919 + 1);
        // Read anew for each case: a call leaves its marks on the edges of the body.
        let mut s = read(&bodies[r.next(bodies.len())]["in"]);
        let t = read(&bodies[r.next(bodies.len())]["in"]);
        for _ in 0..r.next(4) {
            s = broken(&s, &mut r);
        }
        if std::env::var_os("OFFSET_SAY").is_some() {
            eprintln!("case {k}");
            if to == from + 1 {
                eprintln!("{}", occt_topo::brep_tools::write(&s));
            }
        }
        let start = std::time::Instant::now();
        let e = catch_unwind(AssertUnwindSafe(|| call(&s, &t, sizes, &mut r)));
        if start.elapsed().as_secs() > 10 {
            println!("case {k}: {:.0} s: {e:?}", start.elapsed().as_secs_f64());
        }
        match e {
            Ok(e) if to == from + 1 => println!("{e}"),
            Ok(_) => {}
            Err(_) => panics.push(k),
        }
    }
    assert!(panics.is_empty(), "{} of {} cases panic: {panics:?}", panics.len(), to - from);
}

#[test]
fn some_broken_bodies() {
    run(1000, SIZES);
}

#[test]
#[ignore = "takes minutes"]
fn broken_bodies() {
    run(20000, SIZES);
}

#[test]
fn damaged_bodies() {
    run_damaged(300);
}

/// Offsets that are no numbers, or beyond all sizes.
#[test]
fn offsets_that_are_no_sizes() {
    run(500, NO_SIZES);
}
