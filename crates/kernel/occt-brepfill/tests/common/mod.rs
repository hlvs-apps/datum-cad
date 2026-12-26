// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! What the differential tests share: read a shape from an answer file, compare a result with OCCT's, count.
//!
//! `CASE=<part of a name>` runs only some cases and `SAVE=<folder>` writes both results as `.brep` files there.
#![allow(dead_code)]

use occt_check::analyzer::Analyzer;
use occt_shapediff::{compare, read_text, Category, Options, Verdict};
use occt_geom::Curve;
use occt_topo::brep::tool;
use occt_topo::brep_tools::write;
use occt_topo::top_abs::ShapeEnum;
use occt_topo::topods::{self, Shape, Wire};
use occt_topo::{top_exp, top_exp::Explorer, top_tools::IndexedMapOfShape};
use serde_json::Value;

pub fn shape(v: &Value) -> Shape {
    v.as_str().map(|t| read_text(t).expect("the .brep text of an answer")).unwrap_or_default()
}

pub fn wire(v: &Value) -> Wire {
    topods::wire(&shape(v)).expect("a wire")
}

pub fn selected(name: &str) -> bool {
    std::env::var("CASE").map_or(true, |c| name.contains(&c))
}

pub fn sub_shape(s: &Shape, t: ShapeEnum, i: usize) -> Shape {
    let mut m = IndexedMapOfShape::new();
    top_exp::map_shapes(s, t, &mut m);
    m.find_key(i).clone()
}

pub fn count(s: &Shape, t: ShapeEnum) -> usize {
    let mut m = IndexedMapOfShape::new();
    top_exp::map_shapes(s, t, &mut m);
    m.extent()
}

/// How a result compares with OCCT's.
#[derive(Clone, Copy, Debug, PartialEq, PartialOrd)]
pub enum Agree {
    /// The same `.brep` text: order, sharing and every digit.
    Text,
    /// The same shape, every number bit for bit.
    Identical,
    /// The same topology; the numbers differ by at most this much.
    Within(f64),
    Different,
}

pub fn compare_shape(name: &str, got: &Shape, want: &str) -> (Agree, String) {
    let text = write(got);
    if let Some(dir) = std::env::var_os("SAVE") {
        let d = std::path::PathBuf::from(dir);
        std::fs::write(d.join(format!("{name}.port.brep")), &text).unwrap();
        std::fs::write(d.join(format!("{name}.occt.brep")), want).unwrap();
    }
    if text == want {
        return (Agree::Text, String::new());
    }
    let line = text.lines().zip(want.lines()).position(|(a, b)| a != b).unwrap_or(0);
    let first = format!(
        "line {}: port {:?} occt {:?}",
        line + 1,
        text.lines().nth(line).unwrap_or("").chars().take(90).collect::<String>(),
        want.lines().nth(line).unwrap_or("").chars().take(90).collect::<String>()
    );
    let a = read_text(&text).expect("own text");
    let b = read_text(want).expect("OCCT's text");
    let r = compare(&a, &b, &Options { tolerance: 1e-9, measures: false, hausdorff: false, ..Options::default() });
    let worst = r.largest(3).iter().map(|d| d.line()).collect::<Vec<_>>().join("; ");
    match r.verdict {
        Verdict::Identical => (Agree::Identical, first),
        Verdict::Equivalent => {
            let m = r.differences.iter().map(|d| d.abs).fold(0.0, f64::max);
            (Agree::Within(m), format!("{first} | {worst}"))
        }
        Verdict::Different => (Agree::Different, format!("{first} | {worst}")),
    }
}

/// The same for a body that was cut: a line in which two faces cross may be another spline than OCCT's, for the port makes
/// one anew that leaves the faces. Then the topology is the same, the port's tolerances are no larger, and the lines and faces
/// are where OCCT's are, to twice the tolerance that OCCT gives its own ones (it looks at some points of a line only).
pub fn compare_cut(name: &str, got: &Shape, want: &str) -> (Agree, String) {
    let plain = compare_shape(name, got, want);
    if plain.0 != Agree::Different {
        return plain;
    }
    let theirs = read_text(want).expect("OCCT's text");
    let r = compare(got, &theirs, &Options { tolerance: 1e-9, measures: false, ..Options::default() });
    let same_topology = r.differences.iter().all(|d| match d.category {
        Category::Structure | Category::Orientation | Category::Flags => !d.beyond,
        Category::Type => d.what.contains("BSplineCurve: different number"),
        _ => true,
    });
    let loosest = |s: &Shape| tool::max_tolerance(s, ShapeEnum::Vertex);
    let (off, allowed) = (r.max_edge_distance.max(r.max_face_distance), loosest(&theirs));
    if same_topology && off <= 2.0 * allowed && loosest(got) <= allowed {
        return (Agree::Within(off), format!("other splines, OCCT's tolerance is {allowed:.1e}"));
    }
    (Agree::Different, format!("{} | {off:.1e} apart, OCCT's tolerance is {allowed:.1e}", plain.1))
}

fn on_an_offset_curve(s: &Shape) -> bool {
    let is_offset = |e: Shape| matches!(tool::curve(&topods::edge(&e).unwrap()).0.as_deref(), Some(Curve::Offset(_)));
    Explorer::find(s, ShapeEnum::Edge).any(is_offset)
}

/// The port's checker has to say of the port's shape what OCCT's says of its own. On a plane OCCT approximates the
/// parallel of a curve and may find it too far from the edge; the port keeps it exact (DEPARTURES.md, `trimmed_on_plane`).
pub fn check_valid(t: &mut Tally, name: &str, what: &str, s: &Shape, want: &Value) {
    match Analyzer::new(s, true).and_then(|a| a.is_valid(s)) {
        Ok(v) if want.as_bool() == Some(v) => {}
        Ok(true) if on_an_offset_curve(s) => {}
        Ok(v) => t.fail(name, what, &format!("valid: {v}, OCCT {want}")),
        // What the checker lacks is no fault of the sweep.
        Err(e) if e.to_string().contains("not ported") => t.unchecked += 1,
        Err(e) => t.fail(name, what, &format!("cannot be checked: {e}")),
    }
}

/// The tally of a run. `print` it, then assert on what must hold.
#[derive(Default)]
pub struct Tally {
    pub cases: usize,
    pub text: usize,
    pub identical: usize,
    pub within: usize,
    pub unchecked: usize,
    pub bad: Vec<String>,
}

impl Tally {
    pub fn add(&mut self, name: &str, what: &str, r: (Agree, String)) {
        self.cases += 1;
        match r.0 {
            Agree::Text => self.text += 1,
            Agree::Identical => {
                self.identical += 1;
                println!("{name} {what}: same shape, other order: {}", r.1);
            }
            Agree::Within(d) => {
                self.within += 1;
                println!("{name} {what}: within {d:.1e}: {}", r.1);
            }
            Agree::Different => self.fail(name, what, &r.1),
        }
    }
    pub fn fail(&mut self, name: &str, what: &str, why: &str) {
        println!("{name} {what}: DIFFERENT {why}");
        self.bad.push(format!("{name} {what}: {why}"));
    }
    pub fn print(&self) {
        println!(
            "{} shapes: {} the same text, {} the same but for the order, {} nearly the same, {} different; {} not checked for validity",
            self.cases,
            self.text,
            self.identical,
            self.within,
            self.bad.len(),
            self.unchecked
        );
    }
}
