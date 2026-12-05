//! The BILL OF MATERIALS (BOM) — the *buildability* pillar.
//!
//! Group standard parts and mounted spring specifications into orderable line
//! items. The stable columnar table is independent of working spring poses.
//!
//! Two parts are *identical* (one line item) when they share a `(kind, norm,
//! designation)` key — e.g. six `ISO 4762 M8x20` cap screws are ONE line with
//! quantity 6. The norm reference comes from the part's [`Process::Purchased`]
//! marker (the part's provenance), so the BOM cites exactly what the IR recorded.
//!
//! Determinism is a hard invariant: the grouping uses a [`BTreeMap`] keyed on the
//! sort key (never a `HashMap`), so two runs of the same design produce a
//! byte-identical table. The order is `(designation, norm, kind-name)` — designation
//! first because that is what a buyer scans, with the norm + kind name as stable
//! tie-breakers so two different kinds that happen to share a designation never
//! collapse or reorder nondeterministically.
//!
//! This is PURE [`crate`] (no OCCT, no I/O): a standard part is a norm reference, not
//! a fabrication model, so the BOM needs no geometry kernel.

use crate::ir::{Design, Process, StandardPart};
use crate::material::WireMaterialId;
use crate::spring::{Compression, SpringKind};
use std::collections::BTreeMap;
use std::fmt::Write as _;

/// The deterministic sort/grouping key for a BOM line item: `(designation, norm,
/// kind-name)`. Two standard parts collapse into one counted line iff their keys are
/// equal. Designation leads because it is the human-facing order; the norm and the
/// kind name follow as stable, total tie-breakers.
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
struct LineKey {
    designation: String,
    norm: String,
    kind_name: &'static str,
}

/// One BOM line item: a counted group of identical purchasable standard parts.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BomLine {
    /// How many identical parts this line represents (>= 1).
    pub qty: usize,
    /// The cited norm reference (the part's purchased provenance, e.g. `ISO 4762`).
    pub norm: String,
    /// The norm designation as referenced (e.g. `M8x20`, `608`).
    pub designation: String,
    /// The norm KIND / family name (e.g. `cap screw`, `ball bearing`).
    pub kind: &'static str,
}

/// A complete BILL OF MATERIALS: the deterministically-ordered, counted line items
/// of a design's purchasable standard parts. Build one with [`Bom::of`]; render it
/// to a stable columnar table with [`Bom::render`].
#[derive(Clone, Debug, PartialEq, Eq, Default)]
pub struct Bom {
    /// The line items, in deterministic `(designation, norm, kind-name)` order.
    pub lines: Vec<BomLine>,
    /// How many `glue(a, b)` ADHESIVE BONDS the design declares. Adhesive is a
    /// CONSUMABLE (bought by the tube, not counted per part), so it is reported as a
    /// trailing `consumables:` note — never a line item, never in the part total.
    /// `0` (the common case) renders nothing extra, so a glue-free BOM is unchanged.
    pub adhesive_joints: usize,
}

impl Bom {
    /// Group the standard parts and mounted springs of a checked design into
    /// counted line items, sorted deterministically.
    pub fn of(design: &Design) -> Bom {
        Self::of_roots(design, crate::history::assembly_root(design))
    }

    /// Count the living-hinge prints shared by the supplied emitted poses.
    pub fn of_roots(design: &Design, roots: impl IntoIterator<Item = crate::ir::ShapeId>) -> Bom {
        let roots: Vec<_> = roots.into_iter().collect();
        Self::with_print_plan(design, &roots, || {
            let roots: Vec<_> = roots.iter().map(|&root| ("assembly", Some(root))).collect();
            crate::part_plan::plan_named_parts(design, &roots)
        })
    }

    /// Use the same fabrication plan and file stems as the per-part export.
    pub fn of_emits(design: &Design, emits: &[crate::eval::EmittedDeliverable]) -> Bom {
        let roots: Vec<_> = emits.iter().filter_map(|e| e.shape).collect();
        Self::with_print_plan(design, &roots, || {
            crate::part_plan::plan_parts(design, emits)
        })
    }

    fn with_print_plan(
        design: &Design,
        roots: &[crate::ir::ShapeId],
        plan: impl FnOnce() -> crate::part_plan::PartPlan,
    ) -> Bom {
        // The fabrication plan, computed at most once and only when needed.
        let mut make_plan = Some(plan);
        let mut planned: Option<crate::part_plan::PartPlan> = None;
        // Group into counted lines with a BTreeMap (NEVER a HashMap) so the order is
        // a deterministic function of the key — same source ⇒ same BOM, byte for byte.
        let mut groups: BTreeMap<LineKey, usize> = BTreeMap::new();
        // Each installation consumes its hardware, even when several bolts refer
        // to the same let-bound catalog part. A loose purchased item counts once.
        let mut installed = vec![0usize; design.standard_parts.len()];
        for connector in &design.connectors {
            for index in connector.fastener().into_iter().chain(connector.washer()) {
                if let Some(qty) = installed.get_mut(index) {
                    *qty += 1;
                }
            }
        }
        for (index, part) in design.standard_parts.iter().enumerate() {
            let key = line_key(part);
            *groups.entry(key).or_insert(0) += installed[index].max(1);
        }
        // Each site in a checked design belongs to at least one emitted assembly.
        // A site ID is the same physical application in every view of that assembly.
        // Another POSE of an emitted machine (the fabrication plan's `same_machine`:
        // its own sites, but the same prints) buys no springs again; a site counts
        // unless every emitted root holding it is such a repeated pose.
        let has_hinge = design
            .spring_sites
            .iter()
            .any(|s| matches!(s.mount, crate::spring::SpringMount::Flexure { .. }));
        let bought: Vec<(usize, LineKey)> = design
            .spring_sites
            .iter()
            .enumerate()
            .filter(|(_, site)| !matches!(site.mount, crate::spring::SpringMount::Flexure { .. }))
            .filter_map(|(i, site)| {
                let spec = design.springs.get(site.spring.0)?;
                Some((i, spring_line_key(spec.kind)?))
            })
            .collect();
        if !bought.is_empty() && roots.len() > 1 && planned.is_none() {
            planned = make_plan.take().map(|make| make());
        }
        // The purchased springs each emitted root holds (sorted line keys; an
        // unresolvable site counts as held, never lost).
        let held_keys = |root: crate::ir::ShapeId| -> Vec<LineKey> {
            let graph = crate::assembly::build_graph_for(design, root);
            let bindings = crate::spring::SpringBindings::new(design, &graph);
            let mut keys: Vec<LineKey> = bought
                .iter()
                .filter(|(i, _)| {
                    design
                        .spring_sites
                        .get(*i)
                        .is_some_and(|site| !matches!(bindings.resolve(site), Ok(None)))
                })
                .map(|(_, key)| key.clone())
                .collect();
            keys.sort();
            keys
        };
        // A repeated pose by its prints is the same machine only when it also buys the
        // same springs as the machine it repeats; otherwise its springs are counted.
        let repeated: Vec<crate::ir::ShapeId> = match &planned {
            Some(p) if !bought.is_empty() => p
                .repeated_poses
                .iter()
                .filter(|&&(pose, first)| held_keys(pose) == held_keys(first))
                .map(|&(pose, _)| pose)
                .collect(),
            _ => Vec::new(),
        };
        // Per bought site: whether a root that is not a repeated pose holds it (or no
        // emitted root does, which counts it rather than lose it).
        let mut counted = vec![repeated.is_empty(); design.spring_sites.len()];
        if !repeated.is_empty() {
            let mut held = vec![false; design.spring_sites.len()];
            for &root in roots {
                let graph = crate::assembly::build_graph_for(design, root);
                let bindings = crate::spring::SpringBindings::new(design, &graph);
                let fresh = !repeated.contains(&root);
                for (i, _) in &bought {
                    let Some(site) = design.spring_sites.get(*i) else {
                        continue;
                    };
                    // An unresolvable site (`Err`) is held: never lose a spring.
                    if !matches!(bindings.resolve(site), Ok(None)) {
                        held[*i] = true;
                        counted[*i] |= fresh;
                    }
                }
            }
            for (i, _) in &bought {
                counted[*i] |= !held[*i];
            }
        }
        for (i, key) in bought {
            if counted[i] {
                *groups.entry(key).or_insert(0) += 1;
            }
        }

        if has_hinge {
            if planned.is_none() {
                planned = make_plan.take().map(|make| make());
            }
            for part in planned.iter().flat_map(|p| &p.parts) {
                let Some(print) = part.hinge else {
                    continue;
                };
                let s = print.hinge;
                let key = LineKey {
                    norm: "FDM".into(),
                    kind_name: "living hinge print",
                    designation: format!(
                        "{} — {} one-piece hinged assembly, {} × {} × {} mm web",
                        part.stem, s.material.ident, s.length, s.width, s.thickness
                    ),
                };
                *groups.entry(key).or_insert(0) += part.count;
            }
        }

        let lines = groups
            .into_iter()
            .map(|(key, qty)| BomLine {
                qty,
                norm: key.norm,
                designation: key.designation,
                kind: key.kind_name,
            })
            .collect();

        let adhesive_joints = design
            .connectors
            .iter()
            .filter(|c| c.kind == crate::ir::ConnectorKind::Glued)
            .count();
        Bom {
            lines,
            adhesive_joints,
        }
    }

    /// The trailing consumables note (adhesive), or `""` when there is none.
    fn consumables_line(&self) -> String {
        match self.adhesive_joints {
            0 => String::new(),
            n => format!(
                "consumables: adhesive for {n} bonded joint{} (`glue`; not a counted part)\n",
                if n == 1 { "" } else { "s" }
            ),
        }
    }

    /// The number of distinct line items (counted groups).
    pub fn line_items(&self) -> usize {
        self.lines.len()
    }

    /// The total quantity across every line item (the part count).
    pub fn total_qty(&self) -> usize {
        self.lines.iter().map(|l| l.qty).sum()
    }

    /// Whether the design has no purchasable standard parts (an empty BOM).
    pub fn is_empty(&self) -> bool {
        self.lines.is_empty()
    }

    /// Render the BOM as a stable columnar text table, terminated by a newline.
    ///
    /// The table is `Qty | Norm | Designation | Kind`, column-aligned to the widest
    /// cell in each column (header included), followed by a total line. An EMPTY BOM
    /// renders the single line `Bill of materials: (empty — no purchasable standard
    /// parts)`. The output is a pure function of the BOM, so it is byte-identical
    /// across runs of the same design.
    pub fn render(&self) -> String {
        if self.is_empty() {
            return format!(
                "Bill of materials: (empty — no purchasable standard parts)\n{}",
                self.consumables_line()
            );
        }

        // Column headers; the table widths fit the header AND every cell.
        const H_QTY: &str = "Qty";
        const H_NORM: &str = "Norm";
        const H_DESIG: &str = "Designation";
        const H_KIND: &str = "Kind";

        let mut qty_w = H_QTY.len();
        let mut norm_w = H_NORM.len();
        let mut desig_w = H_DESIG.len();
        let mut kind_w = H_KIND.len();
        for l in &self.lines {
            qty_w = qty_w.max(l.qty.to_string().len());
            norm_w = norm_w.max(l.norm.chars().count());
            desig_w = desig_w.max(l.designation.chars().count());
            kind_w = kind_w.max(l.kind.chars().count());
        }

        let mut out = String::new();
        // Header + a rule under it.
        let _ = writeln!(
            out,
            "{:>qty_w$}  {:<norm_w$}  {:<desig_w$}  {}",
            H_QTY, H_NORM, H_DESIG, H_KIND,
        );
        let _ = writeln!(
            out,
            "{}  {}  {}  {}",
            "-".repeat(qty_w),
            "-".repeat(norm_w),
            "-".repeat(desig_w),
            "-".repeat(kind_w),
        );
        for l in &self.lines {
            let _ = writeln!(
                out,
                "{:>qty_w$}  {:<norm_w$}  {:<desig_w$}  {}",
                l.qty, l.norm, l.designation, l.kind,
            );
        }

        // Totals: distinct line items + total quantity, both deterministic.
        let items = self.line_items();
        let total = self.total_qty();
        let item_plural = if items == 1 { "" } else { "s" };
        let part_plural = if total == 1 { "" } else { "s" };
        let _ = writeln!(
            out,
            "total: {items} line item{item_plural}, {total} part{part_plural}",
        );
        out.push_str(&self.consumables_line());

        out
    }
}

/// The grouping/sort key of a standard part: its norm (purchased provenance, falling
/// back to the kind's canonical norm reference if — defensively — the process were
/// not purchased), its designation, and its kind name.
fn line_key(part: &StandardPart) -> LineKey {
    LineKey {
        designation: part.designation.clone(),
        norm: norm_reference(part),
        kind_name: part.kind.name(),
    }
}

fn wire_stock(material: WireMaterialId) -> &'static str {
    match material {
        WireMaterialId::Dh => "EN 10270-1 DH",
        WireMaterialId::Ns14310 => "EN 10270-3 1.4310 NS",
    }
}

fn spring_line_key(kind: SpringKind) -> Option<LineKey> {
    use crate::spring::strip::StripSpring;
    let (norm, kind_name, designation) = match kind {
        SpringKind::Compression(coil) => return Some(compression_line_key(coil)),
        SpringKind::Leaf(_) | SpringKind::Flexure(_) => return None,
        SpringKind::PrintedCoil(s) => (
            "FDM",
            "printed coil",
            format!(
                "{} Ø{} × {} × {} × {} mm, {} active, up {:?}",
                s.material.ident, s.diameter, s.width, s.thickness, s.free, s.turns, s.print_up
            ),
        ),
        SpringKind::Extension(s) => {
            let wire = s.wire();
            ("EN 13906-2", "extension spring", format!(
                "{}, wire Ø{} mm, mean Ø{} mm, free bearing gap {} mm, {} body turns, full machine hooks, bend radius {} mm, initial tension {} N",
                wire_stock(wire.material), wire.d, wire.mean_d, s.free_length(), s.body_turns(), s.bend_radius(), s.initial_tension()))
        }
        SpringKind::Torsion(s) => {
            let wire = s.wire();
            let [a, b] = s.leg_lengths();
            (
                "EN 13906-3",
                "torsion spring",
                format!(
                    "{}, wire Ø{} mm, mean Ø{} mm, {} turns, right-hand, tangential legs {a} × {b} mm, free leg angle {:.3}° A→B",
                    wire_stock(wire.material),
                    wire.d,
                    wire.mean_d,
                    s.active_coils(),
                    s.free_leg_angle().to_degrees()
                ),
            )
        }
        SpringKind::Strip(s) => {
            let stock = s.stock();
            let dims = format!("OD {} mm, ID {} mm, thickness {} mm, free height {} mm, E {} MPa, ν {}, Rp0.2 {} MPa",
                s.outer_d(), s.inner_d(), s.solid_length(), s.free_length(), stock.youngs_modulus(), stock.poisson_ratio(), stock.proof_stress());
            match s {
                StripSpring::Disc(d) => (
                    "EN 16984",
                    "disc spring",
                    format!("{dims}, cone height {} mm", d.cone_height()),
                ),
                StripSpring::Wave(w) => (
                    "—",
                    "wave spring",
                    format!(
                        "{dims}, single turn, {} waves, end gap {:.6}°",
                        w.waves(),
                        w.gap().to_degrees()
                    ),
                ),
            }
        }
        SpringKind::Ring(s) => (
            "—",
            "O-ring",
            format!("ID × cord {} × {} mm", s.inner_d(), s.cord()),
        ),
    };
    Some(LineKey {
        norm: norm.into(),
        kind_name,
        designation,
    })
}

fn compression_line_key(coil: Compression) -> LineKey {
    let wire = coil.wire();
    let stock = wire_stock(wire.material);
    let length = coil.min_length();
    let load = coil.force(length);
    // The material and coil-bind limits are properties of the orderable spring.
    // Guide and buckling checks depend on where it is mounted.
    let rated = load * (coil.operating_stress_limit() / coil.corrected_stress(length)).min(1.0);
    LineKey {
        designation: format!(
            "{stock}, wire Ø{} mm, mean Ø{} mm, free OD {} mm, free L {} mm, {} active turns, right-hand, closed and ground, {:.3} N/mm, axial rating {:.3} N",
            wire.d, wire.mean_d, coil.outer_d(), coil.free_length(), coil.active_coils(), coil.rate(), rated,
        ),
        norm: "EN 13906-1".into(),
        kind_name: "compression spring",
    }
}

/// The cited norm reference for a part: the `norm` recorded on its
/// [`Process::Purchased`] marker (the durable provenance). A standard part is ALWAYS
/// purchased, but we fall back to the kind's canonical
/// [`crate::ir::StandardPartKind::norm_reference`] rather than panic if that invariant
/// were ever broken — no silent failure, and never an `unwrap` on a production path.
fn norm_reference(part: &StandardPart) -> String {
    match &part.process {
        Process::Purchased { norm } => norm.clone(),
        Process::Fabricated { .. } => part.kind.norm_reference().to_string(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ir::Design;

    /// Build an `M8x20` cap-screw [`StandardPart`] via the REAL factory, so the test
    /// exercises the same provenance (`Process::Purchased`) the evaluator records.
    fn cap_screw(desig: &str) -> StandardPart {
        crate::standard::cap_screw(desig, crate::span::Span::new(0, 0))
            .unwrap_or_else(|e| panic!("{desig} should build: {e:?}"))
    }

    /// Build a `608` ball bearing via the REAL factory.
    fn bearing(desig: &str) -> StandardPart {
        crate::standard::ball_bearing(desig, crate::span::Span::new(0, 0))
            .unwrap_or_else(|e| panic!("{desig} should build: {e:?}"))
    }

    fn design_with(parts: Vec<StandardPart>) -> Design {
        let mut d = Design::default();
        for p in parts {
            d.add_standard_part(p);
        }
        d
    }

    #[test]
    fn groups_identical_parts_into_counted_sorted_line_items() {
        // Four screws of TWO designations: 3 × M8x20 + 1 × M8x16, recorded in a
        // deliberately interleaved order. The BOM must collapse them to TWO line
        // items with counts 3 and 1, sorted by designation (M8x16 before M8x20).
        let design = design_with(vec![
            cap_screw("M8x20"),
            cap_screw("M8x16"),
            cap_screw("M8x20"),
            cap_screw("M8x20"),
        ]);
        let bom = Bom::of(&design);

        assert_eq!(
            bom.line_items(),
            2,
            "two distinct designations ⇒ two line items"
        );
        assert_eq!(bom.total_qty(), 4, "four screws total");

        // Sorted by designation: M8x16 (qty 1) comes before M8x20 (qty 3).
        assert_eq!(bom.lines[0].designation, "M8x16");
        assert_eq!(bom.lines[0].qty, 1);
        assert_eq!(bom.lines[0].norm, "ISO 4762");
        assert_eq!(bom.lines[0].kind, "cap screw");

        assert_eq!(bom.lines[1].designation, "M8x20");
        assert_eq!(bom.lines[1].qty, 3);
        assert_eq!(bom.lines[1].norm, "ISO 4762");
    }

    #[test]
    fn empty_design_yields_an_empty_bom_not_an_error() {
        let bom = Bom::of(&Design::default());
        assert!(bom.is_empty());
        assert_eq!(bom.line_items(), 0);
        assert_eq!(bom.total_qty(), 0);
        assert_eq!(
            bom.render(),
            "Bill of materials: (empty — no purchasable standard parts)\n"
        );
    }

    #[test]
    fn mixed_kinds_share_one_table_sorted_deterministically() {
        // A cap screw and a ball bearing: distinct kinds, distinct designations.
        // Sorted by designation, `608` (a bearing) precedes `M8x20` (a screw).
        let design = design_with(vec![cap_screw("M8x20"), bearing("608"), bearing("608")]);
        let bom = Bom::of(&design);
        assert_eq!(bom.line_items(), 2);
        assert_eq!(bom.total_qty(), 3);
        assert_eq!(bom.lines[0].designation, "608");
        assert_eq!(bom.lines[0].kind, "ball bearing");
        assert_eq!(bom.lines[0].norm, "ISO 15 / DIN 625");
        assert_eq!(bom.lines[0].qty, 2);
        assert_eq!(bom.lines[1].designation, "M8x20");
        assert_eq!(bom.lines[1].kind, "cap screw");
    }

    #[test]
    fn render_is_byte_identical_across_runs() {
        // Determinism: the SAME parts render byte-for-byte the same BOM regardless of
        // INSERTION ORDER. The second run reverses the input vec, so a byte-identical
        // result proves the BTreeMap sort — not insertion order — fixes the output.
        let parts = || {
            vec![
                cap_screw("M8x20"),
                bearing("608"),
                cap_screw("M8x16"),
                cap_screw("M8x20"),
            ]
        };
        let a = Bom::of(&design_with(parts())).render();
        // Feed the second run the SAME parts in REVERSED order: if the table were
        // insertion-order dependent this would diverge; the BTreeMap makes it identical.
        let mut reversed = parts();
        reversed.reverse();
        let b = Bom::of(&design_with(reversed)).render();
        assert_eq!(
            a, b,
            "the BOM render must be byte-identical across runs regardless of input order"
        );

        // And it actually contains the expected, aligned content + totals.
        assert!(a.contains("Qty"));
        assert!(a.contains("ISO 4762"));
        assert!(a.contains("M8x20"));
        assert!(a.contains("cap screw"));
        assert!(a.contains("total: 3 line items, 4 parts"));
    }

    #[test]
    fn table_columns_are_aligned_and_headed() {
        let design = design_with(vec![cap_screw("M8x20"), cap_screw("M8x20")]);
        let table = Bom::of(&design).render();
        let lines: Vec<&str> = table.lines().collect();
        // Header, rule, one data line, totals.
        assert_eq!(
            lines.len(),
            4,
            "header + rule + 1 data row + totals, got:\n{table}"
        );
        assert!(lines[0].starts_with("Qty"));
        assert!(lines[1].chars().all(|c| c == '-' || c == ' '));
        assert!(lines[2].contains('2') && lines[2].contains("M8x20"));
        assert_eq!(lines[3], "total: 1 line item, 2 parts");
    }

    #[test]
    fn adhesive_bonds_are_a_consumables_note_not_a_line_item() {
        let mut design = design_with(vec![cap_screw("M8x20")]);
        let glued = crate::ir::Connector::new(
            crate::ir::ConnectorKind::Glued,
            0,
            1,
            crate::span::Span::new(0, 0),
        );
        design.connectors.push(glued.clone());
        design.connectors.push(glued);
        let bom = Bom::of(&design);
        assert_eq!(bom.adhesive_joints, 2);
        assert_eq!(bom.total_qty(), 1, "adhesive is never a counted part");
        let table = bom.render();
        assert!(
            table.ends_with(
                "total: 1 line item, 1 part\nconsumables: adhesive for 2 bonded joints (`glue`; not a counted part)\n"
            ),
            "{table}"
        );
        // A glue-free BOM renders exactly as before (no consumables line).
        let plain = Bom::of(&design_with(vec![cap_screw("M8x20")])).render();
        assert!(!plain.contains("consumables"));
    }
}
