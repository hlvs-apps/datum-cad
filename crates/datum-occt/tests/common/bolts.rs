//! Shared by the tests of a bolt in its hole: designs of two parts written as text, one of them a STEP or an STL
//! where a test asks for that.

use super::scratch;
use datum_core::assembly::{build_graph, solve};
use datum_core::geom::GeometryBackend;
use datum_core::insertion::{solve_order, InsertionOrder};
use datum_core::ir::Design;
use datum_core::pipeline::{compile, compile_path};
use datum_occt::OcctBackend;
use std::path::Path;

pub struct Random(pub u64);

impl Random {
    pub fn below(&mut self, n: u64) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) % n
    }
    pub fn of<T: Copy>(&mut self, from: &[T]) -> T {
        from[self.below(from.len() as u64) as usize]
    }
    /// From `a` to `b` in halves of a millimetre.
    pub fn halves(&mut self, a: f64, b: f64) -> f64 {
        a + 0.5 * self.below((2.0 * (b - a)) as u64 + 1) as f64
    }
}

pub const SHAPES: &str = "fn bar(d: Length, from: Length, to: Length) -> Solid {
    return move(cylinder(d, to - from, datum_z()), 0mm, 0mm, from);
}
fn plate(w: Length, from: Length, to: Length) -> Solid {
    return move(box(w, w, to - from), -w / 2, -w / 2, from);
}
";

/// The source `body` is the middle of.
pub fn source(body: &str) -> String {
    format!(
        "struct Hole {{ d: Length }}
fn main() {{ process fdm; emit it(); }}
{SHAPES}fn it() -> Part {{
    let at = bar(3mm, 0mm, 1mm);
{body}
}}
"
    )
}

pub fn design(body: &str) -> Design {
    let source = source(body);
    let r = compile(&source);
    assert!(r.accepted(), "{:?}\n{source}", r.diagnostics);
    r.design.expect("an IR")
}

pub fn ordered(body: &str) -> InsertionOrder {
    order_of(&design(body))
}

fn order_of(d: &Design) -> InsertionOrder {
    let g = build_graph(d);
    solve_order(d, &g, &solve(d, &g), &mut OcctBackend::new())
}

/// The solid `made`, written to `dir` as `name.stl`, and the import that brings it back as `its_name`.
pub fn as_stl(dir: &Path, name: &str, made: &str) -> String {
    as_file(dir, name, made, "stl")
}

/// [`as_stl`], or with a `step`.
pub fn as_file(dir: &Path, name: &str, made: &str, kind: &str) -> String {
    let alone = format!("fn main() {{ process fdm; emit {made}; }}\n{SHAPES}");
    let mut b = OcctBackend::new();
    let alone = compile(&alone).design.expect("a part");
    let h = datum_core::geom::lower(&alone, &mut b).unwrap();
    let path = dir.join(format!("{name}.{kind}"));
    if kind == "stl" {
        b.write_stl(h, &path, 0.01).unwrap();
    } else {
        b.write_step(h, &path).unwrap();
    }
    format!("import_geometry its_{name} \"{name}.{kind}\";\n")
}

/// The order of `body` after the `imports`, whose files are in `dir`.
pub fn ordered_in(dir: &Path, imports: &str, body: &str) -> InsertionOrder {
    let path = dir.join("design.datum");
    std::fs::write(&path, format!("{imports}{}", source(body))).unwrap();
    let r = compile_path(&path);
    assert!(r.accepted(), "{:?}\n{body}", r.diagnostics);
    order_of(&r.design.expect("an IR"))
}

/// The order of `body`, in which `base` and `lid` are solids or what stands for them after an import: each of
/// `parts` (its name and what it is) that `kinds` names a file for is written and read back.
pub fn ordered_as(
    stem: &str,
    parts: [(&str, &str); 2],
    kinds: [Option<&str>; 2],
    body: &str,
) -> InsertionOrder {
    let dir = scratch(stem);
    let mut imports = String::new();
    let mut lets = String::new();
    for ((name, made), kind) in parts.into_iter().zip(kinds) {
        let is = match kind {
            Some(kind) => {
                imports += &as_file(&dir, name, made, kind);
                format!("rotate(its_{name}, 0, 0, 1, 0deg)")
            }
            None => made.to_string(),
        };
        lets += &format!("    let {name} = {is};\n");
    }
    let order = ordered_in(&dir, &imports, &format!("{lets}{body}"));
    let _ = std::fs::remove_dir_all(&dir);
    order
}
