//! The built-in PROCESS table (LANGUAGE v2).
//!
//! v2 replaces v1's top-level `target NAME = PROCESS { ... };` declarations with
//! a small, fixed set of BUILT-IN process idents — `fdm`, `sla`, `cnc_mill`,
//! `turning`, `casting` — whose manufacturing parameters (minimum wall, draft
//! angle, tool radius, ...) live HERE, in Rust, rather than in `.datum` source.
//!
//! These idents are what `process <ident>;` (the build default, set in `fn main`)
//! and `part.process = <ident>;` (a per-part override) name, and what the second
//! argument of `obligation(pred, <ident>)` resolves to. To keep the rest of the
//! compiler unchanged, each built-in process lowers to exactly the same IR a v1
//! `target` produced: a [`crate::ir::TargetInfo`] recorded into
//! [`crate::ir::Design::targets`] under the process's name, with its parameters as
//! key-ordered [`Quantity`] fields. So `obligation(clearance(...) >= 0.2mm, fdm)`
//! still records an [`crate::ir::Obligation`] whose `target` is the string
//! `"fdm"`, and the M2 discharge engine reads it exactly as before.
//!
//! The table is FROZEN data: deterministic, locale-independent, no global state.

use std::collections::BTreeMap;

use crate::ir::TargetInfo;
use crate::span::Span;
use crate::units::{Dimension, Quantity};

/// One built-in fabrication process, named by its source ident.
///
/// Each variant carries (in the table below) its manufacturing parameters — the
/// data a v1 `target { ... }` block used to spell out. The set is deliberately
/// small and fixed; richer process catalogs are a post-v2 concern.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum BuiltinProcess {
    /// Fused-deposition modelling (filament 3-D printing).
    Fdm,
    /// Stereolithography (resin 3-D printing).
    Sla,
    /// CNC milling (subtractive, prismatic).
    CncMill,
    /// CNC turning (subtractive, rotational).
    Turning,
    /// Casting (net-shape, draft + minimum wall driven).
    Casting,
}

impl BuiltinProcess {
    /// All built-in processes, in a fixed, deterministic order. Used to seed
    /// [`crate::ir::Design::targets`] so every process is a resolvable obligation
    /// target regardless of whether the program names it.
    pub const ALL: [BuiltinProcess; 5] = [
        BuiltinProcess::Fdm,
        BuiltinProcess::Sla,
        BuiltinProcess::CncMill,
        BuiltinProcess::Turning,
        BuiltinProcess::Casting,
    ];

    /// Resolve a source ident (`"fdm"`, `"cnc_mill"`, ...) to a built-in process,
    /// or `None` if the name is not a process ident.
    pub fn from_ident(name: &str) -> Option<BuiltinProcess> {
        Some(match name {
            "fdm" => BuiltinProcess::Fdm,
            "sla" => BuiltinProcess::Sla,
            "cnc_mill" => BuiltinProcess::CncMill,
            "turning" => BuiltinProcess::Turning,
            "casting" => BuiltinProcess::Casting,
            _ => return None,
        })
    }

    /// The source ident naming this process (the string used in `process fdm;`,
    /// `part.process = cnc_mill;`, and an obligation target). Stable.
    pub fn ident(self) -> &'static str {
        match self {
            BuiltinProcess::Fdm => "fdm",
            BuiltinProcess::Sla => "sla",
            BuiltinProcess::CncMill => "cnc_mill",
            BuiltinProcess::Turning => "turning",
            BuiltinProcess::Casting => "casting",
        }
    }

    /// The process KIND name recorded into the lowered [`TargetInfo::kind`] (the
    /// uppercase family name v1 wrote after `target NAME =`). Diagnostics / reports
    /// read this.
    pub fn kind_name(self) -> &'static str {
        match self {
            BuiltinProcess::Fdm => "FDM",
            BuiltinProcess::Sla => "SLA",
            BuiltinProcess::CncMill => "CNC_MILL",
            BuiltinProcess::Turning => "TURNING",
            BuiltinProcess::Casting => "CASTING",
        }
    }

    /// This process's manufacturing parameters, as key-ordered dimensioned values
    /// — the data a v1 `target { ... }` block used to carry. Deterministic
    /// (`BTreeMap`). Lengths are mm; angles are radians (built from degrees).
    pub fn params(self) -> BTreeMap<String, Quantity> {
        let deg = |d: f64| Quantity::new(d.to_radians(), Dimension::Angle);
        let mut m = BTreeMap::new();
        match self {
            BuiltinProcess::Fdm => {
                m.insert("min_wall".to_string(), Quantity::mm(1.2));
                m.insert("max_overhang".to_string(), deg(45.0));
            }
            BuiltinProcess::Sla => {
                m.insert("min_wall".to_string(), Quantity::mm(0.6));
                m.insert("max_overhang".to_string(), deg(30.0));
            }
            BuiltinProcess::CncMill => {
                m.insert("min_wall".to_string(), Quantity::mm(0.8));
                m.insert("tool_radius".to_string(), Quantity::mm(1.0));
            }
            BuiltinProcess::Turning => {
                m.insert("min_wall".to_string(), Quantity::mm(0.8));
                m.insert("tool_radius".to_string(), Quantity::mm(0.4));
            }
            BuiltinProcess::Casting => {
                m.insert("min_wall".to_string(), Quantity::mm(3.0));
                m.insert("draft".to_string(), deg(2.0));
            }
        }
        m
    }

    /// This process's MINIMUM-WALL design-for-manufacture threshold, as a
    /// [`Quantity`] in mm — the thinnest wall the process can reliably produce.
    /// Reads the single source of truth, [`BuiltinProcess::params`], so the DFM
    /// checker ([`crate::dfm`]) and the obligation engine see the SAME number.
    /// Every built-in process declares a `min_wall`, so this never returns `None`
    /// for a real process; the `Option` is defensive against a future process
    /// that omits it (the DFM rule then simply does not fire — no false positive).
    pub fn min_wall(self) -> Option<Quantity> {
        self.params().get("min_wall").copied()
    }

    /// Lower this built-in process to the SAME IR a v1 `target` produced: a
    /// [`TargetInfo`] named by its [`BuiltinProcess::kind_name`] with its
    /// [`BuiltinProcess::params`] as fields. The `span` is a synthetic zero span
    /// (the process is built-in, not declared in source).
    pub fn target_info(self) -> TargetInfo {
        TargetInfo {
            kind: self.kind_name().to_string(),
            fields: self.params(),
            span: Span::new(0, 0),
        }
    }
}

/// Whether `name` is a built-in process ident.
pub fn is_process(name: &str) -> bool {
    BuiltinProcess::from_ident(name).is_some()
}

/// Seed a fresh `target` table with every built-in process, keyed by its ident.
/// The evaluator calls this once so every process is a resolvable obligation
/// target (`obligation(pred, fdm)`) and so `design.targets` mirrors the v1 IR
/// shape — whether or not the program's `main` selects that process as default.
pub fn seed_targets() -> BTreeMap<String, TargetInfo> {
    let mut t = BTreeMap::new();
    for p in BuiltinProcess::ALL {
        t.insert(p.ident().to_string(), p.target_info());
    }
    t
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_ident_round_trips() {
        for p in BuiltinProcess::ALL {
            assert_eq!(BuiltinProcess::from_ident(p.ident()), Some(p));
            assert!(is_process(p.ident()));
        }
        assert!(BuiltinProcess::from_ident("not_a_process").is_none());
        assert!(!is_process("module"));
    }

    #[test]
    fn seed_targets_has_every_process() {
        let t = seed_targets();
        assert_eq!(t.len(), BuiltinProcess::ALL.len());
        for p in BuiltinProcess::ALL {
            let info = t.get(p.ident()).expect("process seeded");
            assert_eq!(info.kind, p.kind_name());
            assert!(!info.fields.is_empty(), "{} has params", p.ident());
        }
    }

    #[test]
    fn every_process_declares_a_min_wall_dfm_threshold() {
        // The DFM min-wall rule reads `min_wall` from the same params table the
        // obligation engine does. Every built-in process must declare one (a
        // Length), so the rule has a threshold to measure against.
        let expected = [
            (BuiltinProcess::Fdm, 1.2),
            (BuiltinProcess::Sla, 0.6),
            (BuiltinProcess::CncMill, 0.8),
            (BuiltinProcess::Turning, 0.8),
            (BuiltinProcess::Casting, 3.0),
        ];
        for (p, mm) in expected {
            let w = p.min_wall().expect("every process declares min_wall");
            assert_eq!(w.dim, Dimension::Length);
            assert!(
                crate::units::approx_eq(w.value, mm, 1e-12),
                "{} min_wall should be {mm}mm",
                p.ident()
            );
        }
    }

    #[test]
    fn fdm_params_match_the_v1_target() {
        // The v1 reference wrote `target fdm = FDM { min_wall: 1.2mm, max_overhang: 45deg };`.
        let info = BuiltinProcess::Fdm.target_info();
        assert_eq!(info.kind, "FDM");
        assert_eq!(info.fields.get("min_wall"), Some(&Quantity::mm(1.2)));
        let overhang = info.fields.get("max_overhang").expect("max_overhang");
        assert_eq!(overhang.dim, Dimension::Angle);
        assert!(crate::units::approx_eq(
            overhang.value,
            45.0_f64.to_radians(),
            1e-12
        ));
    }
}
