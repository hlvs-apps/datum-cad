//! The built-in PROCESS table (LANGUAGE v2).
//!
//! v2 replaces v1's top-level `target NAME = PROCESS { ... };` declarations with
//! a small, fixed set of BUILT-IN process idents — `fdm`, `sla`, `cnc_mill`,
//! `turning`, `casting`, `laser_cut` — whose manufacturing parameters (minimum wall, draft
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
//!
//! ## Process SETTINGS (W2, decision D8)
//!
//! A process may also carry tunable SETTINGS: `process fdm { infill: 0.2,
//! perimeters: 3, running_clearance: 0.3mm };` in `fn main` declares the design's
//! settings block, and `part.process = fdm { infill: 1.0 };` overrides fields per part.
//! Unset fields inherit the declared block, which inherits the built-in defaults
//! below. FDM and laser cutting have settings
//! ([`BuiltinProcess::settings`]); a settings block on any other process is `E0700`.
//!
//! The settings are deliberately NOT part of [`BuiltinProcess::params`] /
//! [`crate::ir::TargetInfo`] (the obligation-target table stays exactly as it was);
//! they are recorded in [`crate::ir::Design::manufacturing`] and resolved per part by
//! [`crate::ir::Design::part_manufacturing`] into an [`FdmSettings`].
//!
//! ### FDM defaults and their sources
//!
//! | setting | type | default | valid | source |
//! |---|---|---|---|---|
//! | `running_clearance` | Length | 0.3 mm | ≥ 0 | [estimated] per-side gap for separately printed parts that slide/rotate; the reviewed plan's value (R6), ≥ the ~0.2 mm printer accuracy below plus margin. Calibrate with a clearance coupon. |
//! | `print_in_place_clearance` | Length | 0.4 mm | ≥ 0 | [estimated] per-side gap between parts printed already assembled (adjacent extrusions must not fuse); larger than `running_clearance`. |
//! | `xy_tolerance` | Length | 0.2 mm | ≥ 0 | ± in-plane dimensional deviation: "an Original Prusa will be accurate to at least 0.2 mm" (Prusa Knowledge Base, *Modeling with 3D printing in mind*). |
//! | `z_tolerance` | Length | 0.1 mm | ≥ 0 | [estimated] ± vertical deviation: half of the default 0.2 mm layer (a feature edge snaps to the nearest layer boundary). |
//! | `line_width` | Length | 0.45 mm | > 0 | PrusaSlicer 2.6.0 `PrusaResearch.ini` `[print:*common*]` `extrusion_width = 0.45` (0.4 mm nozzle). |
//! | `layer_height` | Length | 0.2 mm | > 0 | PrusaSlicer 2.6.0 `[print:*0.20mm*]` `layer_height = 0.2`. |
//! | `perimeters` | Count | 2 | whole ≥ 1 | PrusaSlicer 2.6.0 `[print:*common*]` `perimeters = 2`. |
//! | `top_layers` | Count | 5 | whole ≥ 0 | PrusaSlicer 2.6.0 `[print:*0.20mm*]` `top_solid_layers = 5`. |
//! | `bottom_layers` | Count | 4 | whole ≥ 0 | PrusaSlicer 2.6.0 `[print:*0.20mm*]` `bottom_solid_layers = 4`. |
//! | `infill` | ratio | 0.2 | 0 < x ≤ 1 | PrusaSlicer 2.6.0 `[print:*common*]` `fill_density = 20%`. |
//! | `infill_stiffness_exponent` | ratio | 2.0 | > 0 | `k` in `E·infill^k`: Gibson & Ashby, *Cellular Solids* (2nd ed., CUP 1997, ch. 5), bending-dominated `E*/E_s ≈ (ρ*/ρ_s)²` — the conservative (more compliant) choice; the same default as `datum_fem::DEFAULT_INFILL_STIFFNESS_EXPONENT`. |
//!
//! The build direction is part-local **+Z** ([`BUILD_AXIS`]): a part is printed in its
//! own modeling frame, layers stacked along +Z.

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
    /// Through-cutting flat sheet stock.
    LaserCut,
}

impl BuiltinProcess {
    /// All built-in processes, in a fixed, deterministic order. Used to seed
    /// [`crate::ir::Design::targets`] so every process is a resolvable obligation
    /// target regardless of whether the program names it.
    pub const ALL: [BuiltinProcess; 6] = [
        BuiltinProcess::Fdm,
        BuiltinProcess::Sla,
        BuiltinProcess::CncMill,
        BuiltinProcess::Turning,
        BuiltinProcess::Casting,
        BuiltinProcess::LaserCut,
    ];

    /// Resolve a source ident (`"fdm"`, `"cnc_mill"`, ...) to a built-in process,
    /// or `None` if the name is not a process ident.
    pub fn from_ident(name: &str) -> Option<BuiltinProcess> {
        Some(match name {
            "fdm" => BuiltinProcess::Fdm,
            "sla" => BuiltinProcess::Sla,
            "cnc_mill" => BuiltinProcess::CncMill,
            "turning" => BuiltinProcess::Turning,
            "laser_cut" => BuiltinProcess::LaserCut,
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
            BuiltinProcess::LaserCut => "laser_cut",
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
            BuiltinProcess::LaserCut => "LASER_CUT",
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
            BuiltinProcess::LaserCut => {} // Sheet stock has no process-wide minimum wall.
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
    /// Laser cutting has no process-wide minimum wall and returns `None`.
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

impl BuiltinProcess {
    /// The tunable SETTINGS this process accepts (`process fdm { … }`), in
    /// documentation order. FDM and laser cutting have settings; every other
    /// process returns an empty slice (a settings block on it is `E0700`).
    pub fn settings(self) -> &'static [SettingSpec] {
        match self {
            BuiltinProcess::Fdm => &FDM_SETTINGS,
            BuiltinProcess::LaserCut => std::slice::from_ref(&LASER_KERF),
            _ => &[],
        }
    }

    /// The setting `name` of this process, if it has one.
    pub fn setting(self, name: &str) -> Option<&'static SettingSpec> {
        self.settings().iter().find(|s| s.name == name)
    }
}

/// The DEFAULT build (layer-stacking) direction of an FDM part, in the part's OWN
/// modeling frame: part-local **+Z**. A part's `print_up` (W7 B7,
/// [`crate::ir::PartManufacturing::print_up`]) overrides it.
/// (`datum_fem::PrintModel::build_axis`.)
pub const BUILD_AXIS: [f64; 3] = [0.0, 0.0, 1.0];

/// A print orientation in reports: `(0, 0, -1)`.
pub fn describe_up(up: [f64; 3]) -> String {
    let c: Vec<String> = up
        .iter()
        .map(|v| crate::ir::format_value(if v.abs() < 1e-12 { 0.0 } else { *v }))
        .collect();
    format!("({})", c.join(", "))
}

/// The rotation that puts a part into its PRINT ORIENTATION: the smallest rotation
/// (about the part's origin) taking the part-local direction `up` to `+Z`, as
/// `(axis, angle)` — `None` when `up` already is `+Z` (nothing to do). An `up` of
/// `-Z` turns half a turn about `+X`. `up` must be a unit vector.
pub fn print_rotation(up: [f64; 3]) -> Option<([f64; 3], f64)> {
    let [x, y, z] = up;
    // axis = up × Z = (y, -x, 0); |axis| = sin θ, cos θ = z.
    let axis = [y, -x, 0.0];
    let s = (axis[0] * axis[0] + axis[1] * axis[1]).sqrt();
    let angle = s.atan2(z);
    if angle.abs() < 1e-12 {
        return None;
    }
    if s < 1e-12 {
        // Antiparallel: any axis normal to Z; +X is the deterministic choice.
        return Some(([1.0, 0.0, 0.0], std::f64::consts::PI));
    }
    Some(([axis[0] / s, axis[1] / s, 0.0], angle))
}

/// Normalize a written print orientation: `None` for a zero, non-finite or
/// too-small direction (the `E0710` cases).
pub fn normalize_up(v: [f64; 3]) -> Option<[f64; 3]> {
    if v.iter().any(|c| !c.is_finite()) {
        return None;
    }
    let n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if !(n.is_finite() && n > 1e-9) {
        return None;
    }
    Some([v[0] / n, v[1] / n, v[2] / n])
}

/// How a process setting is typed and range-checked.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SettingKind {
    /// A `Length` in `[0, MAX_SETTING_LENGTH]` (clearances, tolerances).
    NonNegativeLength,
    /// A `Length` in `(0, MAX_SETTING_LENGTH]` (line width, layer height).
    PositiveLength,
    /// A whole `Count` `>= min` (perimeters `>= 1`, top/bottom layers `>= 0`).
    WholeCount {
        /// The smallest allowed value.
        min: u32,
    },
    /// A unit-less ratio in `(0, 1]` (infill).
    UnitInterval,
    /// A unit-less exponent in `[1, 4]` (the infill stiffness exponent `k` of
    /// `E · infill^k`: 1 = stretch-dominated, 2 = bending-dominated (Gibson & Ashby);
    /// beyond 4 no lattice is that compliant).
    StiffnessExponent,
}

/// The largest plausible FDM clearance / tolerance / line width / layer height (mm):
/// a value past it is a unit or typing slip (`5` meaning 0.5), never a real printer
/// setting (W2 review: no upper bound let `layer_height: 5mm` through).
pub const MAX_SETTING_LENGTH: f64 = 5.0;

impl SettingKind {
    /// The type a value of this kind must have, for diagnostics.
    pub fn type_name(self) -> &'static str {
        match self {
            SettingKind::NonNegativeLength | SettingKind::PositiveLength => "Length",
            SettingKind::WholeCount { .. } => "Count",
            SettingKind::UnitInterval | SettingKind::StiffnessExponent => "a unit-less ratio",
        }
    }

    /// Whether a value of dimension `dim` has the right TYPE for this kind (the
    /// range is [`SettingKind::check`]'s job). Counts and ratios accept either
    /// scalar-like dimension (`3`, `0.2`, `4mm / 2mm`).
    pub fn accepts(self, dim: Dimension) -> bool {
        match self {
            SettingKind::NonNegativeLength | SettingKind::PositiveLength => {
                dim == Dimension::Length
            }
            SettingKind::WholeCount { .. }
            | SettingKind::UnitInterval
            | SettingKind::StiffnessExponent => dim.is_scalar_like(),
        }
    }

    /// Type- and range-check a value, returning it in its CANONICAL dimension
    /// (`Length`; `Count` for counts; `Dimensionless` for ratios).
    pub fn check(self, q: Quantity) -> Result<Quantity, SettingError> {
        if !self.accepts(q.dim) {
            return Err(SettingError::WrongType {
                expected: self.type_name(),
                found: q.dim,
            });
        }
        let v = q.value;
        let range = |ok: bool, rule: &'static str| -> Result<(), SettingError> {
            if ok && v.is_finite() {
                Ok(())
            } else {
                Err(SettingError::OutOfRange { rule })
            }
        };
        match self {
            SettingKind::NonNegativeLength => {
                range(
                    (0.0..=MAX_SETTING_LENGTH).contains(&v),
                    "must be in [0mm, 5mm]",
                )?;
                Ok(Quantity::mm(v))
            }
            SettingKind::PositiveLength => {
                range(v > 0.0 && v <= MAX_SETTING_LENGTH, "must be in (0mm, 5mm]")?;
                Ok(Quantity::mm(v))
            }
            SettingKind::WholeCount { min } => {
                let rule = if min == 0 {
                    "must be a whole number >= 0"
                } else {
                    "must be a whole number >= 1"
                };
                range(v.fract() == 0.0 && v >= f64::from(min) && v <= 1.0e6, rule)?;
                Ok(Quantity::count(v))
            }
            SettingKind::UnitInterval => {
                range(v > 0.0 && v <= 1.0, "must be in (0, 1] (1 = solid)")?;
                Ok(Quantity::ratio(v))
            }
            SettingKind::StiffnessExponent => {
                range((1.0..=4.0).contains(&v), "must be in [1, 4]")?;
                Ok(Quantity::ratio(v))
            }
        }
    }
}

/// Why a setting value was rejected.
#[derive(Clone, Debug, PartialEq)]
pub enum SettingError {
    /// The value has the wrong dimension (`E0701`).
    WrongType {
        /// The expected type, for the message.
        expected: &'static str,
        /// The value's dimension.
        found: Dimension,
    },
    /// The value is outside the setting's range (`E0702`).
    OutOfRange {
        /// The violated rule, for the message (`must be in (0, 1]`).
        rule: &'static str,
    },
}

/// One tunable process setting: its source name, kind and built-in default (in
/// the kind's canonical unit: mm, a count, or a ratio).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SettingSpec {
    /// The field name written in a settings block (`infill`).
    pub name: &'static str,
    /// Its type and valid range.
    pub kind: SettingKind,
    /// The built-in default (mm for a Length, the bare number otherwise).
    pub default: f64,
}

impl SettingSpec {
    /// The default as a canonical [`Quantity`].
    pub fn default_quantity(&self) -> Quantity {
        match self.kind {
            SettingKind::NonNegativeLength | SettingKind::PositiveLength => {
                Quantity::mm(self.default)
            }
            SettingKind::WholeCount { .. } => Quantity::count(self.default),
            SettingKind::UnitInterval | SettingKind::StiffnessExponent => {
                Quantity::ratio(self.default)
            }
        }
    }
}

/// Full measured cut width in mm. Zero exports nominal paths for CAM compensation.
pub const LASER_KERF: SettingSpec = SettingSpec {
    name: "kerf",
    kind: SettingKind::NonNegativeLength,
    default: 0.0,
};

/// The FDM settings, in documentation order (see the module docs for every
/// default's source). [`FdmSettings`] holds one resolved value per entry.
pub const FDM_SETTINGS: [SettingSpec; 11] = [
    SettingSpec {
        name: "running_clearance",
        kind: SettingKind::NonNegativeLength,
        default: 0.3,
    },
    SettingSpec {
        name: "print_in_place_clearance",
        kind: SettingKind::NonNegativeLength,
        default: 0.4,
    },
    SettingSpec {
        name: "xy_tolerance",
        kind: SettingKind::NonNegativeLength,
        default: 0.2,
    },
    SettingSpec {
        name: "z_tolerance",
        kind: SettingKind::NonNegativeLength,
        default: 0.1,
    },
    SettingSpec {
        name: "line_width",
        kind: SettingKind::PositiveLength,
        default: 0.45,
    },
    SettingSpec {
        name: "layer_height",
        kind: SettingKind::PositiveLength,
        default: 0.2,
    },
    SettingSpec {
        name: "perimeters",
        kind: SettingKind::WholeCount { min: 1 },
        default: 2.0,
    },
    SettingSpec {
        name: "top_layers",
        kind: SettingKind::WholeCount { min: 0 },
        default: 5.0,
    },
    SettingSpec {
        name: "bottom_layers",
        kind: SettingKind::WholeCount { min: 0 },
        default: 4.0,
    },
    SettingSpec {
        name: "infill",
        kind: SettingKind::UnitInterval,
        default: 0.2,
    },
    SettingSpec {
        name: "infill_stiffness_exponent",
        kind: SettingKind::StiffnessExponent,
        default: 2.0,
    },
];

/// The FULLY RESOLVED settings of an FDM part (built-in defaults ← the design's
/// `process fdm { … }` block ← enclosing/own `part.process = fdm { … }`), as typed
/// [`Quantity`]s in canonical units: Lengths in mm, counts as `Count`, ratios as
/// `Dimensionless`. Read it with [`crate::ir::Design::part_manufacturing`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FdmSettings {
    /// Per-side gap for separately printed parts that slide/rotate (Length).
    pub running_clearance: Quantity,
    /// Per-side gap between parts printed already assembled (Length).
    pub print_in_place_clearance: Quantity,
    /// ± in-plane (XY) dimensional deviation (Length).
    pub xy_tolerance: Quantity,
    /// ± vertical (Z) dimensional deviation (Length).
    pub z_tolerance: Quantity,
    /// Extrusion line width (Length).
    pub line_width: Quantity,
    /// Layer height (Length).
    pub layer_height: Quantity,
    /// Perimeter (wall) lines (whole Count ≥ 1).
    pub perimeters: Quantity,
    /// Solid top layers (whole Count ≥ 0).
    pub top_layers: Quantity,
    /// Solid bottom layers (whole Count ≥ 0).
    pub bottom_layers: Quantity,
    /// Infill density, `(0, 1]` (Dimensionless; 1 = solid).
    pub infill: Quantity,
    /// `k` in the infill stiffness `E · infill^k` (Dimensionless, in `[1, 4]`).
    pub infill_stiffness_exponent: Quantity,
}

/// The plain-number print inputs of the FEM zone model — field for field
/// `datum_fem::PrintModel` (mm; `build_axis` = part-local +Z), so the FEM
/// integration is a straight mapping without `datum-core` depending on `datum-fem`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FemPrintInputs {
    /// Perimeter lines (`PrintModel::perimeters`).
    pub perimeters: u32,
    /// Line width, mm (`PrintModel::line_width`).
    pub line_width: f64,
    /// Infill density 0..=1 (`PrintModel::infill`).
    pub infill: f64,
    /// Infill stiffness exponent (`PrintModel::infill_exponent`).
    pub infill_exponent: f64,
    /// Build direction in the part frame (`PrintModel::build_axis`).
    pub build_axis: [f64; 3],
}

impl Default for FdmSettings {
    fn default() -> Self {
        FdmSettings::defaults()
    }
}

impl FdmSettings {
    /// The built-in FDM defaults ([`FDM_SETTINGS`]).
    pub fn defaults() -> FdmSettings {
        let mut s = FdmSettings {
            running_clearance: Quantity::mm(0.0),
            print_in_place_clearance: Quantity::mm(0.0),
            xy_tolerance: Quantity::mm(0.0),
            z_tolerance: Quantity::mm(0.0),
            line_width: Quantity::mm(0.0),
            layer_height: Quantity::mm(0.0),
            perimeters: Quantity::count(0.0),
            top_layers: Quantity::count(0.0),
            bottom_layers: Quantity::count(0.0),
            infill: Quantity::ratio(0.0),
            infill_stiffness_exponent: Quantity::ratio(0.0),
        };
        for spec in &FDM_SETTINGS {
            s.set(spec.name, spec.default_quantity());
        }
        s
    }

    /// Why these RESOLVED settings cannot be printed together, if they cannot: a layer
    /// thicker than the extrusion line is wide (`layer_height > line_width`) does not
    /// bond (`E0702`). Each field alone is range-checked by [`SettingKind::check`];
    /// this is the cross-field rule, checked on the layered resolution.
    pub fn consistency_error(&self) -> Option<String> {
        if self.layer_height.value > self.line_width.value {
            return Some(format!(
                "`layer_height` ({}) must not exceed `line_width` ({}): a layer thicker \
                 than the extrusion line is wide does not bond",
                crate::ir::format_quantity(&self.layer_height),
                crate::ir::format_quantity(&self.line_width)
            ));
        }
        None
    }

    /// Apply already-VALIDATED overrides (`name -> canonical value`, as recorded in
    /// the IR) on top of `self`. An unknown name is ignored (it cannot reach the IR:
    /// the front end rejects it with `E0700`).
    pub fn apply(&mut self, overrides: &BTreeMap<String, Quantity>) {
        for (name, q) in overrides {
            self.set(name, *q);
        }
    }

    /// The setting `name` (`None` for an unknown name).
    pub fn get(&self, name: &str) -> Option<Quantity> {
        Some(match name {
            "running_clearance" => self.running_clearance,
            "print_in_place_clearance" => self.print_in_place_clearance,
            "xy_tolerance" => self.xy_tolerance,
            "z_tolerance" => self.z_tolerance,
            "line_width" => self.line_width,
            "layer_height" => self.layer_height,
            "perimeters" => self.perimeters,
            "top_layers" => self.top_layers,
            "bottom_layers" => self.bottom_layers,
            "infill" => self.infill,
            "infill_stiffness_exponent" => self.infill_stiffness_exponent,
            _ => return None,
        })
    }

    /// Set the setting `name`; `false` for an unknown name (nothing changes).
    fn set(&mut self, name: &str, q: Quantity) -> bool {
        let slot = match name {
            "running_clearance" => &mut self.running_clearance,
            "print_in_place_clearance" => &mut self.print_in_place_clearance,
            "xy_tolerance" => &mut self.xy_tolerance,
            "z_tolerance" => &mut self.z_tolerance,
            "line_width" => &mut self.line_width,
            "layer_height" => &mut self.layer_height,
            "perimeters" => &mut self.perimeters,
            "top_layers" => &mut self.top_layers,
            "bottom_layers" => &mut self.bottom_layers,
            "infill" => &mut self.infill,
            "infill_stiffness_exponent" => &mut self.infill_stiffness_exponent,
            _ => return false,
        };
        *slot = q;
        true
    }

    /// The SHELL depth of the two-zone print model: `perimeters × line_width`
    /// (Length, mm) — material within it of the boundary is solid wall.
    pub fn shell_depth(&self) -> Quantity {
        Quantity::mm(self.perimeters.value * self.line_width.value)
    }

    /// The plain-number inputs of `datum_fem::PrintModel` (see [`FemPrintInputs`]).
    pub fn fem_print_inputs(&self) -> FemPrintInputs {
        FemPrintInputs {
            // A validated whole count in 1..=1e6, so the cast is exact.
            perimeters: self.perimeters.value as u32,
            line_width: self.line_width.value,
            infill: self.infill.value,
            infill_exponent: self.infill_stiffness_exponent.value,
            build_axis: BUILD_AXIS,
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
            assert_eq!(info.fields, p.params());
        }
    }

    #[test]
    fn min_wall_thresholds_match_the_process_catalog() {
        // The DFM min-wall rule reads `min_wall` from the same params table the
        // obligation engine does. Sheet cutting verifies its profile on the built solid.
        assert!(BuiltinProcess::LaserCut.min_wall().is_none());
        let expected = [
            (BuiltinProcess::Fdm, 1.2),
            (BuiltinProcess::Sla, 0.6),
            (BuiltinProcess::CncMill, 0.8),
            (BuiltinProcess::Turning, 0.8),
            (BuiltinProcess::Casting, 3.0),
        ];
        for (p, mm) in expected {
            let w = p.min_wall().expect("process declares min_wall");
            assert_eq!(w.dim, Dimension::Length);
            assert!(
                crate::units::approx_eq(w.value, mm, 1e-12),
                "{} min_wall should be {mm}mm",
                p.ident()
            );
        }
    }

    #[test]
    fn supported_process_settings_and_defaults() {
        assert_eq!(BuiltinProcess::Fdm.settings().len(), FDM_SETTINGS.len());
        for p in BuiltinProcess::ALL {
            if !matches!(p, BuiltinProcess::Fdm | BuiltinProcess::LaserCut) {
                assert!(p.settings().is_empty(), "{} has no settings", p.ident());
            }
        }
        let d = FdmSettings::defaults();
        for spec in &FDM_SETTINGS {
            let q = d.get(spec.name).expect("every spec is a field");
            assert_eq!(spec.kind.check(q), Ok(q), "{} default is valid", spec.name);
        }
        assert_eq!(d.running_clearance, Quantity::mm(0.3));
        assert_eq!(d.line_width, Quantity::mm(0.45));
        assert_eq!(d.perimeters, Quantity::count(2.0));
        assert_eq!(d.infill, Quantity::ratio(0.2));
        assert_eq!(d.infill_stiffness_exponent, Quantity::ratio(2.0));
        assert!(crate::units::approx_eq(d.shell_depth().value, 0.9, 1e-12));
        let fem = d.fem_print_inputs();
        assert_eq!(fem.perimeters, 2);
        assert_eq!(fem.build_axis, [0.0, 0.0, 1.0]);
    }

    #[test]
    fn settings_are_type_and_range_checked() {
        let infill = BuiltinProcess::Fdm.setting("infill").unwrap().kind;
        assert_eq!(infill.check(Quantity::count(1.0)), Ok(Quantity::ratio(1.0)));
        assert!(matches!(
            infill.check(Quantity::count(2.0)),
            Err(SettingError::OutOfRange { .. })
        ));
        assert!(matches!(
            infill.check(Quantity::count(0.0)),
            Err(SettingError::OutOfRange { .. })
        ));
        assert!(matches!(
            infill.check(Quantity::mm(0.2)),
            Err(SettingError::WrongType { .. })
        ));
        let per = BuiltinProcess::Fdm.setting("perimeters").unwrap().kind;
        assert!(per.check(Quantity::count(0.0)).is_err());
        assert!(per.check(Quantity::count(2.5)).is_err());
        assert_eq!(per.check(Quantity::ratio(3.0)), Ok(Quantity::count(3.0)));
        let top = BuiltinProcess::Fdm.setting("top_layers").unwrap().kind;
        assert_eq!(top.check(Quantity::count(0.0)), Ok(Quantity::count(0.0)));
        let clr = BuiltinProcess::Fdm
            .setting("running_clearance")
            .unwrap()
            .kind;
        assert!(clr.check(Quantity::mm(-0.1)).is_err());
        assert_eq!(clr.check(Quantity::mm(0.0)), Ok(Quantity::mm(0.0)));
        assert!(matches!(
            clr.check(Quantity::count(0.3)),
            Err(SettingError::WrongType { .. })
        ));
        let lw = BuiltinProcess::Fdm.setting("line_width").unwrap().kind;
        assert!(lw.check(Quantity::mm(0.0)).is_err());
        assert!(BuiltinProcess::Fdm.setting("infil").is_none());
    }

    #[test]
    fn overrides_layer_on_the_defaults() {
        let mut s = FdmSettings::defaults();
        let mut o = BTreeMap::new();
        o.insert("infill".to_string(), Quantity::ratio(1.0));
        o.insert("perimeters".to_string(), Quantity::count(4.0));
        s.apply(&o);
        assert_eq!(s.infill, Quantity::ratio(1.0));
        assert_eq!(s.perimeters, Quantity::count(4.0));
        assert_eq!(
            s.line_width,
            Quantity::mm(0.45),
            "unset fields keep the default"
        );
        assert!(crate::units::approx_eq(s.shell_depth().value, 1.8, 1e-12));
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

    /// Rotate `v` by `(axis, angle)` (Rodrigues).
    fn rotate(v: [f64; 3], (k, a): ([f64; 3], f64)) -> [f64; 3] {
        let (c, s) = (a.cos(), a.sin());
        let kv = k[0] * v[0] + k[1] * v[1] + k[2] * v[2];
        let kxv = [
            k[1] * v[2] - k[2] * v[1],
            k[2] * v[0] - k[0] * v[2],
            k[0] * v[1] - k[1] * v[0],
        ];
        [0, 1, 2].map(|i| v[i] * c + kxv[i] * s + k[i] * kv * (1.0 - c))
    }

    #[test]
    fn the_print_rotation_brings_the_print_up_direction_to_plus_z() {
        // W7 B7: identity for +Z, half a turn about +X for -Z, the smallest turn else.
        assert_eq!(print_rotation(BUILD_AXIS), None);
        assert_eq!(
            print_rotation([0.0, 0.0, -1.0]),
            Some(([1.0, 0.0, 0.0], std::f64::consts::PI))
        );
        for up in [
            [1.0, 0.0, 0.0],
            [0.0, -1.0, 0.0],
            [0.0, 0.0, -1.0],
            normalize_up([1.0, 2.0, -3.0]).unwrap(),
            normalize_up([1e-7, 0.0, -1.0]).unwrap(),
        ] {
            let r = print_rotation(up).expect("not +Z");
            let z = rotate(up, r);
            assert!(
                (z[0]).abs() < 1e-9 && (z[1]).abs() < 1e-9 && (z[2] - 1.0).abs() < 1e-9,
                "{up:?} → {z:?}"
            );
        }
        // Printed on its side about +X: the part's +X is up, so its +Z turns to -X.
        let side = print_rotation([1.0, 0.0, 0.0]).unwrap();
        let z = rotate([0.0, 0.0, 1.0], side);
        assert!(
            (z[0] + 1.0).abs() < 1e-9 && z[1].abs() < 1e-9 && z[2].abs() < 1e-9,
            "{z:?}"
        );
    }

    #[test]
    fn a_print_up_direction_is_normalized_and_a_degenerate_one_refused() {
        assert_eq!(normalize_up([0.0, 0.0, -2.0]), Some([0.0, 0.0, -1.0]));
        assert_eq!(normalize_up([0.0, 0.0, 0.0]), None);
        assert_eq!(normalize_up([f64::NAN, 0.0, 1.0]), None);
        assert_eq!(normalize_up([f64::INFINITY, 0.0, 1.0]), None);
        assert_eq!(describe_up([0.0, -0.0, -1.0]), "(0, 0, -1)");
    }
}
