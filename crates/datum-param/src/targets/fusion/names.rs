//! Fusion user-parameter NAMES (FUSION.md §3.3).
//!
//! Fusion rejects a parameter named like a unit, a unit symbol, a function, a constant
//! or a keyword (`param name is not valid`): datum's `r`, `pl`, `cd`, `m`, `s`, `T`, …
//! The writer renames those statically (`r` → `r_`, unique against every other name),
//! and the script still retries `name_`, `name__` at run time — the unit table is
//! Fusion's, so the static list cannot be complete. Expressions never spell a Fusion
//! name: they name the DATUM parameter (`{r}`), resolved by the script's `N()` lookup.

use std::collections::{BTreeMap, BTreeSet};

/// Names Fusion rejected in the spike (`01-parameters.ts`), plus every function and
/// keyword of its expression language.
#[rustfmt::skip]
const RESERVED: &[&str] = &[
    // Unit names and symbols.
    "c", "f", "g", "l", "m", "r", "s", "A", "C", "F", "H", "J", "K", "N", "R", "S", "T", "V", "W",
    "pl", "cd", "in", "ft", "yd", "mi", "mil", "nm", "mm", "cm", "km", "dm", "rad", "deg", "grad",
    "min", "hr", "kg", "Pa", "psi", "bar", "atm", "kN", "MPa", "GPa", "ml", "gal", "pt", "qt",
    "dl", "um", "lb", "lbf", "oz", "ul", "ac", "ha", "micron",
    // Functions and constants.
    "cos", "sin", "tan", "asin", "acos", "atan", "sqrt", "abs", "floor", "ceil", "round", "exp",
    "ln", "log", "pow", "sign", "max", "min", "PI", "E", "if",
    // Keywords.
    "and", "or", "not",
];

/// Whether `name` is a Fusion-acceptable identifier shape (ASCII letters, digits, `_`,
/// not starting with a digit) — non-ASCII names are accepted by Fusion but kept out of
/// generated scripts.
fn identifier(name: &str) -> bool {
    let mut chars = name.chars();
    matches!(chars.next(), Some(c) if c.is_ascii_alphabetic() || c == '_')
        && chars.all(|c| c.is_ascii_alphanumeric() || c == '_')
}

/// The Fusion name of every datum parameter, in order: the datum name when Fusion
/// accepts it, else the name made an identifier (`_` for any other character, a leading
/// `p_` before a digit) and suffixed with `_` until it is neither reserved nor taken.
pub(crate) fn fusion_names<'a>(
    datum: impl IntoIterator<Item = &'a str>,
) -> BTreeMap<String, String> {
    let names: Vec<&str> = datum.into_iter().collect();
    let mut taken: BTreeSet<String> = BTreeSet::new();
    // Names that need no change keep them; they are claimed first.
    let clean = |n: &str| identifier(n) && !RESERVED.contains(&n);
    for n in &names {
        if clean(n) {
            taken.insert(n.to_string());
        }
    }
    let mut out = BTreeMap::new();
    for n in names {
        if clean(n) {
            out.insert(n.to_string(), n.to_string());
            continue;
        }
        let mut base: String = n
            .chars()
            .map(|c| {
                if c.is_ascii_alphanumeric() || c == '_' {
                    c
                } else {
                    '_'
                }
            })
            .collect();
        if !base.starts_with(|c: char| c.is_ascii_alphabetic() || c == '_') {
            base.insert_str(0, "p_");
        }
        // A flattened struct field (`c.tb`, a module context's field) reads as
        // `c_tb` when that is free.
        if n.contains('.') && clean(&base) && !taken.contains(&base) {
            taken.insert(base.clone());
            out.insert(n.to_string(), base);
            continue;
        }
        let mut cand = format!("{base}_");
        while RESERVED.contains(&cand.as_str()) || taken.contains(&cand) {
            cand.push('_');
        }
        taken.insert(cand.clone());
        out.insert(n.to_string(), cand);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reserved_and_odd_names_are_renamed_uniquely() {
        let m = fusion_names(["w", "r", "r_", "pl", "hole_d", "2x", "PI"]);
        assert_eq!(m["w"], "w");
        assert_eq!(m["hole_d"], "hole_d");
        assert_eq!(m["r_"], "r_");
        // `r_` is taken by the datum parameter of that name.
        assert_eq!(m["r"], "r__");
        assert_eq!(m["pl"], "pl_");
        assert_eq!(m["2x"], "p_2x_");
        assert_eq!(m["PI"], "PI_");
        // a struct field: the dot an underscore, unless taken
        let m = fusion_names(["c.tb", "c.ty", "c_ty"]);
        assert_eq!(m["c.tb"], "c_tb");
        assert_eq!(m["c.ty"], "c_ty_");
    }
}
