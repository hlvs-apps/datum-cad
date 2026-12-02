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

/// A distinct pair of member occurrences joined into one relaxed print.
/// The frames map each root to its own member's modeling frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HingePrint {
    pub site: crate::spring::SpringSiteId,
    pub members: crate::spring::SpringMembers,
    pub shapes: [ShapeId; 2],
    pub frames: [crate::assembly::Transform; 2],
    pub hinge: crate::spring::flexure::Hinge,
}

pub fn hinge_prints(design: &Design, graph: &crate::assembly::AssemblyGraph) -> Vec<HingePrint> {
    use crate::spring::{SpringBindings, SpringEnd, SpringKind, SpringMount, SpringSiteId};
    if !design
        .spring_sites
        .iter()
        .any(|s| matches!(s.mount, SpringMount::Flexure { .. }))
    {
        return Vec::new();
    }
    let bindings = SpringBindings::new(design, graph);
    design
        .spring_sites
        .iter()
        .enumerate()
        .filter_map(|(i, site)| {
            let SpringKind::Flexure(hinge) = design.springs.get(site.spring.0)?.kind else {
                return None;
            };
            let members = bindings.resolve(site).ok()??;
            let shapes = [
                bindings.member_shape(members.a)?,
                bindings.member_shape(members.b)?,
            ];
            let SpringEnd::Located(a) = site.a;
            let [fa, fb] = [a, site.b].map(|root| root.interface);
            let frame = |iface, shape| {
                crate::assembly::interface_member_frame(design, iface, shape)
                    .ok()
                    .flatten()
            };
            Some(HingePrint {
                site: SpringSiteId(i),
                members,
                shapes,
                frames: [frame(fa, shapes[0])?, frame(fb, shapes[1])?],
                hinge,
            })
        })
        .collect()
}

/// One file per identical relaxed group, with the largest count in an emitted pose.
pub fn distinct_hinge_prints(
    design: &Design,
    roots: impl IntoIterator<Item = ShapeId>,
) -> Vec<(HingePrint, ShapeId, usize)> {
    if !design
        .spring_sites
        .iter()
        .any(|s| matches!(s.mount, crate::spring::SpringMount::Flexure { .. }))
    {
        return Vec::new();
    }
    let keys = PrintKeys::new(design);
    let same = |a: &HingePrint, b: &HingePrint| {
        a.site == b.site
            || (a.hinge == b.hinge
                && a.frames == b.frames
                && a.shapes
                    .iter()
                    .zip(b.shapes)
                    .all(|(&x, y)| x == y || keys.key(x).is_some_and(|k| Some(k) == keys.key(y))))
    };
    let mut prints = Vec::<(HingePrint, ShapeId, usize)>::new();
    for root in roots {
        let graph = crate::assembly::build_graph_for(design, root);
        let mut here = Vec::<(HingePrint, usize)>::new();
        for group in hinge_prints(design, &graph) {
            if let Some((_, count)) = here.iter_mut().find(|(p, _)| same(p, &group)) {
                *count += 1;
            } else {
                here.push((group, 1));
            }
        }
        for (group, count) in here {
            if let Some((_, _, existing)) = prints.iter_mut().find(|(p, ..)| same(p, &group)) {
                *existing = (*existing).max(count);
            } else {
                prints.push((group, root, count));
            }
        }
    }
    prints
}

impl HingePrint {
    /// Lower the two finished halves and the straight web in A's modeling frame.
    pub fn lower_relaxed(
        self,
        design: &Design,
        backend: &mut impl crate::geom::GeometryBackend,
    ) -> Result<crate::geom::Lowered, Vec<crate::diag::Diagnostic>> {
        use crate::geom::{lower_shape_to, lower_shape_to_with_warnings};
        use crate::mechanism::place;
        let site = design.spring_sites.get(self.site.0).ok_or_else(|| {
            vec![crate::diag::Diagnostic::error(
                "living-hinge site is missing",
                crate::span::Span::new(0, 0),
            )
            .with_code("E0831")]
        })?;
        let fail = |why: String, code| vec![site.diagnostic(design, why, code)];
        let measure = |e: crate::geom::GeometryError| fail(e.message, "W0831");
        let [a, b] = self.shapes;
        let mut a = lower_shape_to_with_warnings(design, backend, a)?;
        let b = lower_shape_to_with_warnings(design, backend, b)?;
        let [fa, fb] = self.frames;
        let target = fa.compose(&self.hinge.motion(0.0));
        let b_handle = place(backend, b.handle, &target.compose(&fb.inverse())).map_err(measure)?;
        let mut scratch = Design::default();
        let web_id = self.hinge.geometry(&mut scratch, 0.0, site.span);
        let (web, _) = lower_shape_to(&scratch, backend, web_id)?;
        let web = place(backend, web, &fa).map_err(measure)?;
        let halves = [a.handle, b_handle];
        self.hinge
            .prove_roots(site, design, [fa, target], web, halves, backend)
            .map_err(|d| vec![d])?;
        for (u, v) in [(halves[0], halves[1]), (halves[0], web), (halves[1], web)] {
            if backend.common_volume(u, v).map_err(measure)?
                > crate::assembly_collision::SPRING_OVERLAP_EPS
            {
                return Err(fail(
                    "living-hinge halves and web interfere in the relaxed print".into(),
                    "E0839",
                ));
            }
        }
        let extended = self.hinge.relaxed_with_overlap(&mut scratch, site.span);
        let (extended, _) = lower_shape_to(&scratch, backend, extended)?;
        let extended = place(backend, extended, &fa).map_err(measure)?;
        let print = backend
            .fuse_many(&[halves[0], extended, halves[1]])
            .map_err(measure)?;
        if !backend.valid_single_solid(print).map_err(measure)? {
            return Err(fail(
                "the relaxed living hinge and its halves must fuse into one solid".into(),
                "E0740",
            ));
        }
        a.handle = print;
        a.warnings.extend(b.warnings);
        Ok(a)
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
