// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Differential testing against OCCT 8.0.2: load a golden written by an `oracle/` program and compare floats.
//!
//! A golden is `{"oracle": name, "occt": "8.0.2", "cases": [...]}`; doubles are printed with `%.17g`, so parsing
//! one gives back the exact bits OCCT computed. Non-finite values are the strings `"inf"`, `"-inf"`, `"nan"`.

use serde_json::Value;
use std::path::PathBuf;

/// The folder of the kernel's workspace.
pub fn root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("..")
}

/// Where the numbers of a golden lie. The small ones are in the repository (`goldens/`); the folder named by
/// `OCCT_GOLDENS` holds all of them. A test that needs one of the others is `#[ignore]`d.
pub fn golden_path(name: &str) -> PathBuf {
    let own = root().join("goldens").join(format!("{name}.json"));
    match std::env::var_os("OCCT_GOLDENS") {
        Some(all) if !own.exists() => PathBuf::from(all).join(format!("{name}.json")),
        _ => own,
    }
}

/// The cases of `goldens/<name>.json`. Panics with how to make it when it is missing.
pub fn golden(name: &str) -> Vec<Value> {
    let p = golden_path(name);
    let text = std::fs::read_to_string(&p).unwrap_or_else(|e| {
        panic!("{}: {e}. Make it: oracle/make_goldens.py <folder of OCCT> <folder of the answers> {name}", p.display())
    });
    let mut v: Value = serde_json::from_str(&text).expect("golden JSON");
    drop(text);
    match v["cases"].take() {
        Value::Array(cases) => cases,
        _ => panic!("{}: no cases", p.display()),
    }
}

/// A double from a golden value.
pub fn f(v: &Value) -> f64 {
    match v {
        Value::Number(n) => n.as_f64().unwrap(),
        Value::String(s) if s == "inf" => f64::INFINITY,
        Value::String(s) if s == "-inf" => f64::NEG_INFINITY,
        Value::String(s) if s == "nan" => f64::NAN,
        _ => panic!("not a number: {v}"),
    }
}

/// A list of doubles.
pub fn fs(v: &Value) -> Vec<f64> {
    v.as_array().expect("array").iter().map(f).collect()
}

/// A fixed-size array of doubles.
pub fn fa<const N: usize>(v: &Value) -> [f64; N] {
    let x = fs(v);
    x.try_into().unwrap_or_else(|x: Vec<f64>| panic!("expected {N} numbers, got {}", x.len()))
}

/// Distance in units in the last place: 0 means bit-identical (+0 and -0 count as equal; NaN equals NaN).
pub fn ulps(a: f64, b: f64) -> u64 {
    if a == b || (a.is_nan() && b.is_nan()) {
        return 0;
    }
    if a.is_nan() || b.is_nan() || a.is_infinite() || b.is_infinite() {
        return u64::MAX;
    }
    let key = |x: f64| {
        let i = x.to_bits() as i64;
        if i < 0 { i64::MIN - i } else { i }
    };
    key(a).abs_diff(key(b))
}

/// Whether a shape written by `BRepTools::Write` has a face on a ring: a line that begins with 5 among its surfaces.
pub fn has_ring(brep: &str) -> bool {
    let surfaces = brep.split("\nSurfaces ").nth(1).and_then(|s| s.split("\nTriangulations").next());
    surfaces.is_some_and(|s| s.lines().any(|l| l.starts_with("5 ")))
}

/// The box of a patch of a ring: OCCT's may be too small (DEPARTURES.md). Where the port's reaches farther, it gets
/// OCCT's number, so that only the rest is compared. `sides` are the places of the least and the greatest x, y and z.
pub fn let_ring_box_reach_farther(port: &mut [f64], occt: &[f64], sides: [(usize, usize); 3]) {
    for (least, greatest) in sides {
        port[least] = port[least].max(occt[least]);
        port[greatest] = port[greatest].min(occt[greatest]);
    }
}

/// Tracks the worst disagreement over a run of comparisons, so a test can report it and assert a budget. With
/// `OCCT_DIFFS` set, every number that differs is printed.
#[derive(Default, Debug)]
pub struct Agreement {
    pub compared: u64,
    pub exact: u64,
    pub max_ulps: u64,
    pub max_abs: f64,
    pub worst: String,
}

impl Agreement {
    pub fn check(&mut self, what: impl Fn() -> String, rust: f64, occt: f64) {
        self.compared += 1;
        let u = ulps(rust, occt);
        if u == 0 {
            self.exact += 1;
        }
        let abs = (rust - occt).abs();
        if u > 0 && std::env::var_os("OCCT_DIFFS").is_some() {
            eprintln!("{}: rust {rust:?} occt {occt:?}", what());
        }
        if u > self.max_ulps {
            self.max_ulps = u;
            self.max_abs = abs;
            self.worst = format!("{}: rust {rust:e} occt {occt:e}", what());
        }
    }
    pub fn check_all(&mut self, what: &str, rust: &[f64], occt: &[f64]) {
        assert_eq!(rust.len(), occt.len(), "{what}: length");
        for (i, (r, o)) in rust.iter().zip(occt).enumerate() {
            self.check(|| format!("{what}[{i}]"), *r, *o);
        }
    }
    /// Prints the summary (visible with --nocapture) and fails when the worst case is over `max_ulps`.
    pub fn assert_within(&self, name: &str, max_ulps: u64) {
        eprintln!(
            "{name}: {} compared, {} bit-identical ({:.2}%), worst {} ulps ({:e} abs) {}",
            self.compared,
            self.exact,
            100.0 * self.exact as f64 / self.compared.max(1) as f64,
            self.max_ulps,
            self.max_abs,
            self.worst
        );
        assert!(self.compared > 0, "{name}: nothing compared");
        assert!(self.max_ulps <= max_ulps, "{name}: worst {} ulps > {max_ulps}: {}", self.max_ulps, self.worst);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn ulps_counts_representable_steps() {
        assert_eq!(ulps(1.0, 1.0), 0);
        assert_eq!(ulps(0.0, -0.0), 0);
        assert_eq!(ulps(1.0, f64::from_bits(1.0f64.to_bits() + 1)), 1);
        assert_eq!(ulps(-1e-300, 1e-300), 2 * 1e-300f64.to_bits());
    }
}
