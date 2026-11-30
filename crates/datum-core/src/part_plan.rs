//! The per-part NAMING and DISTINCT-PRINT rules every per-part export shares: `datum
//! export`'s files (`datum-cli`'s `part_export`) and the parametric export's components
//! (`datum-param`'s assembly lowering) — one copy, so the two never drift apart.
//!
//! - **File stems** ([`file_stems`]): a part name with every character outside
//!   `[A-Za-z0-9_-]` replaced by `_` (`br/a` → `br_a`), capped at [`MAX_STEM`] bytes, a
//!   Windows device name (`con`, `nul`, `com1`, …) suffixed with `_`, then de-duplicated
//!   CASE-INSENSITIVELY (collision-free on every file system) in order by appending `-2`,
//!   `-3`, … — deterministic.
//! - **Distinct prints** ([`PrintKeys`]): two parts are ONE print when their geometry has the
//!   same content digest ([`crate::geom::memo::shape_digests`]) AND their whole RESOLVED
//!   manufacturing is equal — the `print_up` that decides the STL's frame, the process and
//!   its settings, the material. A part without a digest is a print of its own.
//! - **Print names** ([`base_name`]): the one file (or component) all copies share is named
//!   by the first copy's member name without its group path and copy number (`hebel/hebel
//!   12` → `hebel`).

use std::collections::BTreeSet;

use crate::geom::memo::GeomDigest;
use crate::ir::{Design, ManufacturingResolver, PartManufacturing, ShapeId};

/// The longest file stem (bytes, ASCII after sanitizing) — far below every file system's
/// name limit even with a `-<n>` de-duplication suffix and the extension.
pub const MAX_STEM: usize = 96;

/// What makes two parts ONE print: their geometry's content digest and their whole
/// RESOLVED manufacturing — the `print_up` that decides the STL's frame, the process and
/// its settings, the material — so parts made or printed differently are separate prints.
pub type PrintKey = (GeomDigest, PartManufacturing);

/// The [`PrintKey`] of every shape of one design: its content digests (computed once) and
/// its manufacturing resolver.
pub struct PrintKeys<'d> {
    digests: Vec<Option<GeomDigest>>,
    resolver: ManufacturingResolver<'d>,
}

impl<'d> PrintKeys<'d> {
    /// The keys of `design`'s shapes.
    pub fn new(design: &'d Design) -> Self {
        PrintKeys {
            digests: crate::geom::memo::shape_digests(design),
            resolver: design.manufacturing_resolver(),
        }
    }

    /// The print key of part `shape`; `None` when its geometry has no content digest (it is
    /// then a print of its own — never merged with another part).
    pub fn key(&self, shape: ShapeId) -> Option<PrintKey> {
        self.digests
            .get(shape.0)
            .copied()
            .flatten()
            .map(|d| (d, self.resolver.part(shape)))
    }

    /// The design's manufacturing resolver (a part's `print_up`, process, material).
    pub fn resolver(&self) -> &ManufacturingResolver<'d> {
        &self.resolver
    }
}

/// A member's display name without its copy number and group path: `hebel/hebel 12` →
/// `hebel` (the name of the one file all copies share).
pub fn base_name(name: &str) -> String {
    let leaf = name.rsplit('/').next().unwrap_or(name);
    let trimmed = match leaf.rsplit_once(' ') {
        Some((head, tail)) if !head.is_empty() && tail.chars().all(|c| c.is_ascii_digit()) => head,
        _ => leaf,
    };
    trimmed.to_string()
}

/// Collision-free, file-system-safe stems for `names`, in order (see the module docs).
pub fn file_stems(names: &[String]) -> Vec<String> {
    let mut used: BTreeSet<String> = BTreeSet::new();
    let mut out = Vec::with_capacity(names.len());
    for name in names {
        let base = sanitize(name);
        let mut stem = base.clone();
        let mut k = 2;
        while used.contains(&stem.to_ascii_lowercase()) {
            stem = format!("{base}-{k}");
            k += 1;
        }
        used.insert(stem.to_ascii_lowercase());
        out.push(stem);
    }
    out
}

/// One name as a portable file stem: `[A-Za-z0-9_-]` only, at most [`MAX_STEM`] bytes,
/// never empty, never a Windows device name.
pub fn sanitize(name: &str) -> String {
    let mut s: String = name
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '_' || c == '-' {
                c
            } else {
                '_'
            }
        })
        .take(MAX_STEM)
        .collect();
    if s.is_empty() {
        s.push_str("part");
    }
    const DEVICES: [&str; 22] = [
        "con", "prn", "aux", "nul", "com1", "com2", "com3", "com4", "com5", "com6", "com7", "com8",
        "com9", "lpt1", "lpt2", "lpt3", "lpt4", "lpt5", "lpt6", "lpt7", "lpt8", "lpt9",
    ];
    if DEVICES.contains(&s.to_ascii_lowercase().as_str()) {
        s.push('_');
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;

    fn names(v: &[&str]) -> Vec<String> {
        v.iter().map(|s| s.to_string()).collect()
    }

    #[test]
    fn stems_are_sanitized_and_portable() {
        assert_eq!(
            file_stems(&names(&[
                "base",
                "br/a",
                "lid cover",
                "x.y",
                "Ünï",
                "",
                "con"
            ])),
            ["base", "br_a", "lid_cover", "x_y", "_n_", "part", "con_"]
        );
        let long = "a".repeat(300);
        assert_eq!(file_stems(&[long])[0].len(), MAX_STEM);
    }

    #[test]
    fn collisions_resolve_deterministically_and_case_insensitively() {
        // Exact duplicates, a sanitized clash (`br/a` vs `br_a`), a case clash (`Link` vs
        // `link`) and a suffix that would itself clash (`plate-2` already taken).
        let input = names(&[
            "plate", "plate", "plate-2", "br/a", "br_a", "Link", "link", "LINK",
        ]);
        let stems = file_stems(&input);
        assert_eq!(
            stems,
            [
                "plate",
                "plate-2",
                "plate-2-2",
                "br_a",
                "br_a-2",
                "Link",
                "link-2",
                "LINK-3"
            ]
        );
        // Collision-free on a case-insensitive file system.
        let lower: BTreeSet<String> = stems.iter().map(|s| s.to_ascii_lowercase()).collect();
        assert_eq!(lower.len(), stems.len());
        // Stable: the same input always yields the same stems.
        assert_eq!(file_stems(&input), stems);
    }

    #[test]
    fn a_print_is_named_without_its_group_path_and_copy_number() {
        assert_eq!(base_name("hebel/hebel 12"), "hebel");
        assert_eq!(base_name("br/a"), "a");
        assert_eq!(base_name("plate"), "plate");
        assert_eq!(base_name("lid 2b"), "lid 2b");
        assert_eq!(base_name(" 3"), " 3");
    }

    #[test]
    fn identical_parts_share_a_print_key_and_different_ones_do_not() {
        let r = crate::pipeline::compile(
            r#"
            fn rig() -> Part {
                let a = box(10mm, 10mm, 4mm);
                let b = box(10mm, 10mm, 4mm);
                let c = box(10mm, 10mm, 5mm);
                let d = box(10mm, 10mm, 4mm);
                d.process = cnc_mill;
                return assembly(a, b, c, d);
            }
            fn main() { process fdm; emit rig(); }
        "#,
        );
        assert!(r.accepted(), "{:?}", r.diagnostics);
        let design = r.design.expect("ir");
        let root = r.emits[0].shape.expect("a shape");
        let members = crate::assembly::leaf_members(&design, root);
        let keys = PrintKeys::new(&design);
        let k: Vec<Option<PrintKey>> = members.iter().map(|m| keys.key(*m)).collect();
        assert!(k.iter().all(Option::is_some));
        assert_eq!(k[0], k[1], "identical geometry made the same way");
        assert_ne!(k[0], k[2], "other geometry");
        assert_ne!(k[0], k[3], "made another way");
    }
}
