// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Drawings of any bodies against a fine mesh of them: a line drawn as seen has to have a free sight on one side of it
//! at least, a line drawn as hidden has to have something before it, and where the bodies end there is a seen line. The
//! lengths that are wrong, and not under a line that is rightly seen, are measured in the port's drawing and in OCCT's,
//! which is what the port draws with `set_as_occt` (hlr_check.rs compares that). The bodies and views come from
//! oracle/hlr_check.cpp, here its family seams; `HLR_MESH_TRUTH=<files, with : between>` takes others.

use occt_brepadaptor::BRepAdaptorCurve;
use occt_gp::{Ax2, Ax3, Dir, Pnt, Trsf, XYZ};
use occt_hlr::hlralgo::Projector;
use occt_hlr::hlrbrep::{compound_of_edges, Algo, TypeOfResultingEdge as Kind};
use occt_mesh::IncrementalMesh;
use occt_testkit::{f, fa};
use occt_topo::brep::tool as brep_tool;
use occt_topo::{Edge, Explorer, Face, Shape, ShapeEnum};
use serde_json::Value;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Mutex;

type V3 = [f64; 3];
fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: V3, b: V3) -> V3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

/// The view: a point of space on the page, and its height towards the eye, as a number that is linear on the page.
struct View {
    at: V3,
    axes: [V3; 3],
    scale: f64,
    focus: Option<f64>,
}
impl View {
    fn new(c: &Value) -> View {
        let (n, x): (V3, V3) = (fa(&c["n"]), fa(&c["x"]));
        let focus = c["persp"].as_bool().unwrap().then(|| f(&c["focus"]));
        View { at: fa(&c["at"]), axes: [x, cross(n, x), n], scale: f(&c["scale"]), focus }
    }
    fn page(&self, p: V3) -> V3 {
        let [x, y, z] = self.axes.map(|a| dot(a, sub(p, self.at)) * self.scale);
        match self.focus {
            None => [x, y, z],
            // The height is raised by a given amount at the page, as if there were no perspective.
            Some(d) => [x * d / (d - z), y * d / (d - z), d * d / (d - z)],
        }
    }
    fn projector(&self) -> Projector {
        let dir = |v: V3| Dir::from_xyz_unchecked(XYZ::new(v[0], v[1], v[2]));
        let ax = Ax2::new(Pnt::new(self.at[0], self.at[1], self.at[2]), dir(self.axes[2]), dir(self.axes[0])).unwrap();
        if self.scale != 1.0 {
            let (mut t, mut k) = (Trsf::new(), Trsf::new());
            t.set_transformation_to(&Ax3::from_ax2(&ax));
            k.set_scale(&Pnt::new(0.0, 0.0, 0.0), self.scale).unwrap();
            k.multiply(&t);
            return Projector::from_trsf(k, self.focus.is_some(), self.focus.unwrap_or(0.0));
        }
        match self.focus {
            Some(d) => Projector::from_ax2_perspective(&ax, d),
            None => Projector::from_ax2(&ax),
        }
    }
}

/// The triangles of the bodies on the page, in a grid.
struct Mesh {
    tri: Vec<[V3; 3]>,
    min: [f64; 2],
    step: [f64; 2],
    cells: Vec<Vec<u32>>,
    size: f64,
}
const N: usize = 160;

impl Mesh {
    fn new(bodies: &[Shape], view: &View) -> Option<Mesh> {
        let mut corners: Vec<V3> = Vec::new();
        for s in bodies {
            for e in Explorer::find(s, ShapeEnum::Edge).map(Edge::from_shape_unchecked).filter(|e| !brep_tool::degenerated(e)) {
                let Ok(c) = BRepAdaptorCurve::new(&e) else { continue };
                let (a, b) = (c.first_parameter(), c.last_parameter());
                corners.extend((0..=8).filter_map(|i| c.d0(a + (b - a) * i as f64 / 8.0).ok()).map(|p| [p.x(), p.y(), p.z()]));
            }
        }
        let far = |k: usize| corners.iter().map(|p| p[k]).fold(f64::NEG_INFINITY, f64::max) - corners.iter().map(|p| p[k]).fold(f64::INFINITY, f64::min);
        let size = far(0).max(far(1)).max(far(2));
        if !size.is_finite() || size <= 0.0 {
            return None;
        }
        let mut tri = Vec::new();
        for s in bodies {
            // A copy: the drawing is made of the body as it came.
            let s = occt_topo::brep_tools::read(&occt_topo::brep_tools::write(s)).ok()?.shape;
            if !IncrementalMesh::new(&s, size * 5e-4, false, 0.15).is_done() {
                return None;
            }
            for f in Explorer::find(&s, ShapeEnum::Face).map(Face::from_shape_unchecked) {
                let (t, loc) = brep_tool::triangulation(&f);
                let t = t?;
                let t = t.read();
                let at = |i: usize| t.node(i).map(|p| p.transformed(loc.transformation())).map(|p| view.page([p.x(), p.y(), p.z()]));
                for i in 1..=t.nb_triangles() {
                    let [a, b, c] = t.triangle(i)?;
                    tri.push([at(a)?, at(b)?, at(c)?]);
                }
            }
        }
        if tri.is_empty() {
            return None;
        }
        let all = || tri.iter().flatten();
        let min = [0, 1].map(|k| all().map(|p| p[k]).fold(f64::INFINITY, f64::min));
        let max = [0, 1].map(|k| all().map(|p| p[k]).fold(f64::NEG_INFINITY, f64::max));
        let step = [0, 1].map(|k| ((max[k] - min[k]) / N as f64).max(1e-12 * size));
        let mut m = Mesh { tri, min, step, cells: vec![Vec::new(); N * N], size: size * view.scale };
        for i in 0..m.tri.len() {
            let t = m.tri[i];
            let of = |k: usize| {
                let (a, b) = (t.iter().map(|p| p[k]).fold(f64::INFINITY, f64::min), t.iter().map(|p| p[k]).fold(f64::NEG_INFINITY, f64::max));
                (m.cell(a, k), m.cell(b, k))
            };
            let ((x1, x2), (y1, y2)) = (of(0), of(1));
            for y in y1..=y2 {
                for x in x1..=x2 {
                    m.cells[y * N + x].push(i as u32);
                }
            }
        }
        Some(m)
    }
    fn cell(&self, x: f64, k: usize) -> usize {
        (((x - self.min[k]) / self.step[k]) as i64).clamp(0, N as i64 - 1) as usize
    }
    /// The height of the topmost point of the bodies at a place of the page.
    fn top(&self, q: [f64; 2]) -> f64 {
        let mut top = f64::NEG_INFINITY;
        for &i in &self.cells[self.cell(q[1], 1) * N + self.cell(q[0], 0)] {
            let [a, b, c] = self.tri[i as usize];
            let d = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
            if d.abs() < 1e-14 * self.size * self.size {
                continue;
            }
            let v = ((q[0] - a[0]) * (c[1] - a[1]) - (q[1] - a[1]) * (c[0] - a[0])) / d;
            let w = ((b[0] - a[0]) * (q[1] - a[1]) - (b[1] - a[1]) * (q[0] - a[0])) / d;
            if v >= -1e-9 && w >= -1e-9 && v + w <= 1.0 + 1e-9 {
                top = top.max(a[2] + v * (b[2] - a[2]) + w * (c[2] - a[2]));
            }
        }
        top
    }
}

#[derive(Default, Clone, Debug)]
struct Wrong {
    /// Length drawn as seen that is hidden, and drawn as hidden that is seen, and places where the bodies end without a
    /// line; the longest pieces.
    seen: f64,
    hidden: f64,
    missing: usize,
    notes: Vec<String>,
}
impl Wrong {
    fn sum(&self) -> f64 {
        self.seen + self.hidden
    }
}

/// The lines of one drawing, in space: seen and hidden, with the name of their kind.
type Lines = [Vec<(&'static str, Shape)>; 2];

/// How far `q` is from the segment.
fn beside_segment(a: [f64; 2], b: [f64; 2], q: [f64; 2]) -> f64 {
    let (v, r) = ([b[0] - a[0], b[1] - a[1]], [q[0] - a[0], q[1] - a[1]]);
    let t = ((v[0] * r[0] + v[1] * r[1]) / (v[0] * v[0] + v[1] * v[1]).max(1e-300)).clamp(0.0, 1.0);
    (r[0] - t * v[0]).hypot(r[1] - t * v[1])
}

fn judge(m: &Mesh, view: &View, lines: &Lines) -> Wrong {
    let mut w = Wrong::default();
    let (beside, deep) = (3.0e-3 * m.size, 1.5e-2 * m.size);
    const K: usize = 48;
    // Every line as a row of points; of the odd ones it is known whether they are right.
    struct Row {
        name: &'static str,
        hidden: bool,
        p: Vec<V3>,
        wrong: Vec<bool>,
    }
    let mut rows = Vec::new();
    for (hidden, list) in lines.iter().enumerate() {
        for (name, s) in list {
            for e in Explorer::find(s, ShapeEnum::Edge).map(Edge::from_shape_unchecked) {
                let Ok(c) = BRepAdaptorCurve::new(&e) else { continue };
                let (a, b) = (c.first_parameter(), c.last_parameter());
                let p: Vec<V3> = (0..=K).filter_map(|i| c.d0(a + (b - a) * i as f64 / K as f64).ok()).map(|p| view.page([p.x(), p.y(), p.z()])).collect();
                if p.len() <= K {
                    continue;
                }
                let is_wrong = |i: usize| {
                    let tops: Vec<f64> = (0..8)
                        .map(|k| (k as f64 * std::f64::consts::FRAC_PI_4 + 0.2).sin_cos())
                        .map(|(s, c)| [p[i][0] + beside * c, p[i][1] + beside * s])
                        .chain([[p[i][0], p[i][1]]])
                        .map(|q| m.top(q) - p[i][2])
                        .collect();
                    if hidden == 0 { tops.iter().all(|t| *t > deep) } else { tops.iter().all(|t| *t < 0.3 * deep) }
                };
                let wrong = (0..=K).map(|i| i % 2 == 1 && is_wrong(i)).collect();
                rows.push(Row { name, hidden: hidden == 1, p, wrong });
            }
        }
    }
    let border: Vec<Vec<[f64; 2]>> = rows.iter().filter(|r| !r.hidden).map(|r| r.p.iter().map(|p| [p[0], p[1]]).collect()).collect();
    // A wrong piece under a line that is rightly drawn as seen does not show: lines may lie on each other on the page.
    let good: Vec<[[f64; 2]; 2]> = rows
        .iter()
        .filter(|r| !r.hidden)
        .flat_map(|r| (1..K).step_by(2).filter(|i| !r.wrong[*i]).flat_map(|i| [[r.p[i - 1], r.p[i]], [r.p[i], r.p[i + 1]]]))
        .map(|s| s.map(|p| [p[0], p[1]]))
        .collect();
    let covered = |q: V3| good.iter().any(|[a, b]| beside_segment(*a, *b, [q[0], q[1]]) < 0.5 * beside);
    for r in &rows {
        let long = |i: usize| (r.p[i + 1][0] - r.p[i][0]).hypot(r.p[i + 1][1] - r.p[i][1]);
        let mut bad = 0.0;
        let mut at = None;
        for i in (1..K).step_by(2).filter(|i| r.wrong[*i]) {
            if !covered(r.p[i]) {
                bad += long(i) + long(i - 1);
                at.get_or_insert(r.p[i]);
            }
        }
        if r.hidden { w.hidden += bad } else { w.seen += bad }
        if bad > 0.01 * m.size {
            w.notes.push(format!("{} {}, length {bad:.3} is not, at {:.3?}", r.name, if r.hidden { "hidden" } else { "seen" }, at.unwrap()));
        }
    }
    // Along lines over the page: where the topmost surface ends there is a seen line.
    let mut seed = 0x9e3779b97f4a7c15u64;
    let mut random = || {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        (seed >> 33) as f64 / (1u64 << 31) as f64
    };
    let span = [0, 1].map(|k| m.step[k] * N as f64);
    for _ in 0..24 {
        let mut place = || [m.min[0] + span[0] * random(), m.min[1] + span[1] * random()];
        let (p, q) = (place(), place());
        let on = |t: f64| [p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t];
        let jump = |a: f64, b: f64| a != b && !((a - b).abs() < 0.05 * m.size);
        const S: usize = 200;
        let d: Vec<f64> = (0..=S).map(|i| m.top(on(i as f64 / S as f64))).collect();
        for i in 0..S {
            if !jump(d[i], d[i + 1]) {
                continue;
            }
            let (mut lo, mut hi, mut dl, mut dh) = (i as f64 / S as f64, (i + 1) as f64 / S as f64, d[i], d[i + 1]);
            for _ in 0..30 {
                let mid = 0.5 * (lo + hi);
                let dm = m.top(on(mid));
                if jump(dl, dm) { (hi, dh) = (mid, dm) } else { (lo, dl) = (mid, dm) }
            }
            if !jump(dl, dh) {
                continue;
            }
            let b = on(lo);
            let far = border.iter().flat_map(|l| l.windows(2)).map(|w| beside_segment(w[0], w[1], b)).fold(f64::INFINITY, f64::min);
            if !(far < 1e-2 * m.size) {
                w.missing += 1;
                if w.missing <= 2 {
                    w.notes.push(format!("no line at ({:.3} {:.3}), the next is {far:.3} away", b[0], b[1]));
                }
            }
        }
    }
    w
}

const KINDS: [(Kind, &str); 4] = [(Kind::OutLine, "outline"), (Kind::Rg1Line, "smooth"), (Kind::RgNLine, "seam"), (Kind::Sharp, "sharp")];

struct Judged {
    id: String,
    port: Result<Wrong, String>,
    occt: Option<Wrong>,
    size: f64,
}

fn look(c: &Value) -> Option<Judged> {
    let bodies: Vec<Shape> = c["bodies"].as_array().unwrap().iter().map(|t| occt_shapediff::read_text(t.as_str().unwrap()).expect("a shape")).collect();
    let view = View::new(c);
    let m = Mesh::new(&bodies, &view)?;
    let draw = |as_occt: bool| -> Result<Lines, String> {
        let e = |e: occt_hlr::Error| e.to_string();
        let mut a = Algo::new();
        a.set_as_occt(as_occt);
        bodies.iter().for_each(|b| a.add(b, f(&c["iso"]) as i32));
        a.set_projector(view.projector());
        a.update().map_err(e)?;
        a.hide().map_err(e)?;
        if let Some(e) = a.failures().first() {
            println!("{}: passed over: {e}", c["id"]);
        }
        let mut out: Lines = Default::default();
        for (kind, name) in KINDS {
            for (k, visible) in [true, false].into_iter().enumerate() {
                out[k].extend(compound_of_edges(&mut a, None, kind, visible, true).map_err(e)?.map(|s| (name, s)));
            }
        }
        Ok(out)
    };
    let [port, occt] = [false, true].map(|as_occt| {
        let drawn = catch_unwind(AssertUnwindSafe(|| draw(as_occt))).unwrap_or_else(|_| Err("PANIC".into()));
        drawn.map(|l| judge(&m, &view, &l))
    });
    Some(Judged { id: c["id"].as_str().unwrap().into(), port, occt: occt.ok(), size: m.size })
}

fn cases(names: &[&str]) -> Vec<Value> {
    let files = match std::env::var("HLR_MESH_TRUTH") {
        Ok(files) => files.split(':').map(Into::into).collect(),
        Err(_) => names.iter().map(|n| occt_testkit::golden_path(n)).collect::<Vec<_>>(),
    };
    let text: String = files.iter().map(|p| std::fs::read_to_string(p).unwrap_or_else(|e| panic!("{}: {e}", p.display()))).collect();
    text.lines().map(|l| l.trim_end_matches(',')).filter(|l| l.starts_with("{\"id\"")).map(|l| serde_json::from_str(l).expect("a case")).collect()
}

fn run(cases: &[Value]) -> Vec<Judged> {
    let next = AtomicUsize::new(0);
    let all = Mutex::new(Vec::new());
    std::thread::scope(|s| {
        for _ in 0..6 {
            let b = std::thread::Builder::new().stack_size(64 << 20);
            let work = || {
                while let Some(c) = cases.get(next.fetch_add(1, Ordering::Relaxed)) {
                    let start = std::time::Instant::now();
                    match catch_unwind(AssertUnwindSafe(|| look(c))) {
                        Ok(Some(r)) => all.lock().unwrap().push(r),
                        Ok(None) => println!("{}: no mesh", c["id"]),
                        Err(_) => println!("{}: the check panics", c["id"]),
                    }
                    if start.elapsed().as_secs() > 60 {
                        println!("{}: took {} s", c["id"], start.elapsed().as_secs());
                    }
                }
            };
            b.spawn_scoped(s, work).unwrap();
        }
    });
    let mut all = all.into_inner().unwrap();
    all.sort_by(|a, b| a.id.cmp(&b.id));
    all
}

/// Prints what is wrong in both drawings of all cases, and fails when the port's has more wrong than OCCT's.
fn compare(names: &[&str], left_out: &[&str]) {
    let cases: Vec<Value> = cases(names).into_iter().filter(|c| !left_out.iter().any(|id| c["id"] == *id)).collect();
    let all = run(&cases);
    let mut worse = 0;
    let (mut port, mut occt) = ((0.0, 0), (0.0, 0));
    for r in &all {
        let p = match &r.port {
            Ok(p) => p,
            Err(e) => {
                println!("{}: ERROR {e}", r.id);
                worse += r.occt.is_some() as usize;
                continue;
            }
        };
        port = (port.0 + p.sum() / r.size, port.1 + p.missing);
        let small = 0.01 * r.size;
        let Some(o) = &r.occt else {
            if p.sum() > small || p.missing > 0 {
                println!("{}: size {:.3}, wrong {:.3}, {} borders without a line: {}", r.id, r.size, p.sum(), p.missing, p.notes.join("; "));
            }
            continue;
        };
        occt = (occt.0 + o.sum() / r.size, occt.1 + o.missing);
        let bad = p.sum() > o.sum() + small || p.missing > o.missing;
        worse += bad as usize;
        if bad || p.sum() > small || o.sum() > small || p.missing + o.missing > 0 {
            let what = if bad { "WORSE" } else if p.sum() + small < o.sum() || p.missing < o.missing { "better" } else { "same" };
            println!("{what} {}: size {:.3}, wrong {:.3} OCCT {:.3}, missing {} OCCT {}", r.id, r.size, p.sum(), o.sum(), p.missing, o.missing);
            p.notes.iter().take(4).for_each(|n| println!("    here {n}"));
            o.notes.iter().take(4).for_each(|n| println!("    OCCT {n}"));
        }
    }
    println!("{} drawings: wrong length over size {:.4} and {} borders missing, OCCT {:.4} and {}; {worse} worse", all.len(), port.0, port.1, occt.0, occt.1);
    assert_eq!(worse, 0);
}

#[test]
fn no_worse_than_occt() {
    compare(&["hlr_mesh_truth"], &[]);
}

/// Without two bodies that hide nothing by their own faces: the faces of a solid that is inner itself (odd-42), and of one
/// with some faces turned round (odd-77).
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn no_worse_than_occt_on_many_bodies() {
    let names = ["hlr_check", "hlr_check_designs", "hlr_check_faulty", "hlr_check_parallels", "hlr_known"];
    compare(&names, &["odd-42", "odd-77"]);
}
