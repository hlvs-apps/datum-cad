//! Norm (ISO/DIN) data tables for standard, purchasable parts.
//!
//! This module is the DURABLE, SOURCE-CITED data layer behind datum cad's
//! standard-part model (the [`crate::ir`] `StandardPart`). A buyable norm part —
//! an ISO 4762 cap screw, an ISO 4032 hex nut, a deep-groove ball bearing — is
//! referenced by its **norm designation** (a parseable string) and carries only
//! the dimensions needed to (a) describe how it MOUNTS to a mating part and (b)
//! build a simplified collision ENVELOPE. It carries NO fabrication geometry: it
//! is purchased, not made.
//!
//! ## Scope & honesty bar (deliberate)
//!
//! A CAD tool MUST NOT ship wrong norm dimensions. So this is a small,
//! HIGH-CONFIDENCE subset: every value below is cross-checked against the cited
//! standard, and where a value is uncertain we encode FEWER entries rather than
//! guess. The tables are intentionally narrow (the common M3..M12 metric range
//! and a handful of bearing series); widening them is a data-only change that a
//! later milestone can make against the same cited sources.
//!
//! ## Forward-compatibility note
//!
//! A language-surface "v2" redesign is coming after later milestones. The
//! DURABLE semantic model — these data tables plus the [`crate::ir`] standard-part
//! representation they feed — lives here in Rust precisely so it survives that
//! rewrite. We deliberately do NOT express this catalog in `.datum` source yet
//! (the current language has no loops/arrays and the syntax is about to change);
//! the catalog is Rust data, and only a minimal set of language builders will
//! instantiate from it.
//!
//! Determinism: every lookup is a `match`/linear scan over static slices — no
//! `HashMap`, no global mutable state — so results are reproducible.

use crate::units::Quantity;

// ===========================================================================
// Parseable norm designations
// ===========================================================================

/// A parsed metric-thread designation, e.g. `M8` or `M8x20`.
///
/// `nominal` is the nominal thread diameter in millimetres (the `8` of `M8`);
/// `length`, when present, is the screw length in millimetres (the `20` of
/// `M8x20`). A bare `M8` (a nut, or a size without a length) carries `None`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MetricThread {
    /// Nominal thread diameter in mm (e.g. `8.0` for `M8`).
    pub nominal: f64,
    /// Optional length in mm (e.g. `20.0` for `M8x20`); `None` for a bare size.
    pub length: Option<f64>,
}

impl MetricThread {
    /// The canonical size designation without a length (e.g. `M8`), used to key
    /// the dimension tables.
    pub fn size_designation(&self) -> String {
        format!("M{}", crate::ir::format_value(self.nominal))
    }
}

/// Parse a metric-thread designation like `M8`, `M8x20`, or `M8X20`.
///
/// Accepts a leading `M`, an integer nominal diameter, and an optional
/// `x<length>` (case-insensitive `x`). Returns `None` (never a panic) for any
/// string that does not fit this shape — a malformed designation is a clean
/// "unknown designation" at the call site, not an error here.
///
/// Only INTEGER nominal sizes and lengths are accepted: the modeled catalog
/// (M3..M12, standard lengths) is entirely integer-valued, so a fractional token
/// is rejected rather than silently truncated.
pub fn parse_metric_thread(designation: &str) -> Option<MetricThread> {
    let s = designation.trim();
    let rest = s.strip_prefix('M').or_else(|| s.strip_prefix('m'))?;
    // Split on the optional `x`/`X` length separator.
    let (nominal_str, length_str) = match rest.find(['x', 'X']) {
        Some(i) => (&rest[..i], Some(&rest[i + 1..])),
        None => (rest, None),
    };
    let nominal: u32 = nominal_str.parse().ok()?;
    if nominal == 0 {
        return None;
    }
    let length = match length_str {
        Some(l) => {
            let v: u32 = l.parse().ok()?;
            if v == 0 {
                return None;
            }
            Some(v as f64)
        }
        None => None,
    };
    Some(MetricThread {
        nominal: nominal as f64,
        length,
    })
}

// ===========================================================================
// ISO 261 / ISO 724 — metric coarse thread pitch
// ===========================================================================

/// (nominal diameter mm, coarse pitch mm) for ISO general-purpose metric screw
/// threads, coarse series.
///
/// Source: ISO 261 (general plan) / ISO 724 (basic dimensions), coarse pitch.
/// These are the universally-tabulated coarse pitches; verified subset M3..M12.
const COARSE_PITCH: &[(u32, f64)] = &[
    (3, 0.5),
    (4, 0.7),
    (5, 0.8),
    (6, 1.0),
    (8, 1.25),
    (10, 1.5),
    (12, 1.75),
];

/// The ISO coarse-thread pitch (mm) for a nominal metric diameter (mm), or
/// `None` if the size is outside the modeled M3..M12 subset.
///
/// Example: `coarse_pitch_mm(8.0)` is `Some(1.25)` (M8 coarse pitch).
pub fn coarse_pitch_mm(nominal_mm: f64) -> Option<f64> {
    let n = round_nominal(nominal_mm)?;
    COARSE_PITCH
        .iter()
        .find(|(d, _)| *d == n)
        .map(|(_, p)| *p)
}

// ===========================================================================
// ISO 4762 — hexagon socket head cap screws
// ===========================================================================

/// The dimensions of an ISO 4762 hexagon socket head cap screw, per nominal
/// size. All lengths in millimetres.
///
/// Source: ISO 4762 (socket head cap screws). `head_diameter` is the head
/// diameter `dk` (max); `head_height` is the head height `k` (max), which for
/// this series equals the nominal thread diameter; `key_size` is the across-flats
/// hexagon-socket key size `s` (nominal).
#[derive(Clone, Debug, PartialEq)]
pub struct CapScrew {
    /// Nominal thread diameter in mm (e.g. `8.0` for an M8 screw).
    pub nominal: f64,
    /// Coarse thread pitch in mm (from ISO 261/724).
    pub pitch: f64,
    /// Head (cap) diameter `dk` in mm.
    pub head_diameter: f64,
    /// Head height `k` in mm.
    pub head_height: f64,
    /// Hexagon socket (Allen key) across-flats size `s` in mm.
    pub key_size: f64,
    /// Standard nominal lengths available for this size, in mm (ascending).
    pub standard_lengths: &'static [f64],
}

/// One row of the ISO 4762 dimension table.
struct CapScrewRow {
    nominal: u32,
    head_diameter: f64,
    head_height: f64,
    key_size: f64,
    standard_lengths: &'static [f64],
}

/// ISO 4762 socket-head cap screw dimensions, verified subset M3..M12.
///
/// Source: ISO 4762. `head_height` (k) equals the nominal diameter for this
/// series and so is derived, not stored. `standard_lengths` lists the common
/// preferred lengths from the R-series length range for each size (a
/// conservative, widely-stocked subset — not the full length range).
const CAP_SCREWS: &[CapScrewRow] = &[
    CapScrewRow {
        nominal: 3,
        head_diameter: 5.5,
        head_height: 3.0,
        key_size: 2.5,
        standard_lengths: &[6.0, 8.0, 10.0, 12.0, 16.0, 20.0, 25.0, 30.0],
    },
    CapScrewRow {
        nominal: 4,
        head_diameter: 7.0,
        head_height: 4.0,
        key_size: 3.0,
        standard_lengths: &[6.0, 8.0, 10.0, 12.0, 16.0, 20.0, 25.0, 30.0, 35.0, 40.0],
    },
    CapScrewRow {
        nominal: 5,
        head_diameter: 8.5,
        head_height: 5.0,
        key_size: 4.0,
        standard_lengths: &[8.0, 10.0, 12.0, 16.0, 20.0, 25.0, 30.0, 35.0, 40.0, 50.0],
    },
    CapScrewRow {
        nominal: 6,
        head_diameter: 10.0,
        head_height: 6.0,
        key_size: 5.0,
        standard_lengths: &[
            10.0, 12.0, 16.0, 20.0, 25.0, 30.0, 35.0, 40.0, 50.0, 60.0,
        ],
    },
    CapScrewRow {
        nominal: 8,
        head_diameter: 13.0,
        head_height: 8.0,
        key_size: 6.0,
        standard_lengths: &[
            12.0, 16.0, 20.0, 25.0, 30.0, 35.0, 40.0, 50.0, 60.0, 70.0, 80.0,
        ],
    },
    CapScrewRow {
        nominal: 10,
        head_diameter: 16.0,
        head_height: 10.0,
        key_size: 8.0,
        standard_lengths: &[
            16.0, 20.0, 25.0, 30.0, 35.0, 40.0, 50.0, 60.0, 70.0, 80.0, 100.0,
        ],
    },
    CapScrewRow {
        nominal: 12,
        head_diameter: 18.0,
        head_height: 12.0,
        key_size: 10.0,
        standard_lengths: &[
            20.0, 25.0, 30.0, 35.0, 40.0, 50.0, 60.0, 70.0, 80.0, 100.0, 120.0,
        ],
    },
];

/// Look up the ISO 4762 cap-screw dimensions for a nominal metric size (mm), or
/// `None` if the size is outside the modeled subset.
///
/// The returned [`CapScrew`] carries no length — it describes the SIZE. A
/// concrete screw also carries a length (validated separately via
/// [`is_standard_cap_screw_length`]). The coarse pitch is filled in from the
/// thread table.
pub fn cap_screw(nominal_mm: f64) -> Option<CapScrew> {
    let n = round_nominal(nominal_mm)?;
    let row = CAP_SCREWS.iter().find(|r| r.nominal == n)?;
    // Pitch comes from the same cited thread table; a size in the cap-screw
    // table is always in the pitch table, but stay total.
    let pitch = coarse_pitch_mm(row.nominal as f64)?;
    Some(CapScrew {
        nominal: row.nominal as f64,
        pitch,
        head_diameter: row.head_diameter,
        head_height: row.head_height,
        key_size: row.key_size,
        standard_lengths: row.standard_lengths,
    })
}

/// Whether `length_mm` is a listed standard length for the cap screw of the
/// given nominal size. A non-standard length is not in the catalog (the caller
/// reports it rather than fabricating a part that cannot be bought).
pub fn is_standard_cap_screw_length(nominal_mm: f64, length_mm: f64) -> bool {
    match cap_screw(nominal_mm) {
        Some(cs) => cs
            .standard_lengths
            .iter()
            .any(|l| (l - length_mm).abs() < LENGTH_EPS),
        None => false,
    }
}

// ===========================================================================
// ISO 4032 — hexagon regular nuts
// ===========================================================================

/// The dimensions of an ISO 4032 hexagon (regular) nut, per nominal size. All
/// lengths in millimetres.
///
/// Source: ISO 4032 (style 1 hexagon nuts). `width_across_flats` is `s` (max);
/// `thickness` is the nut height `m` (max). The across-corners width `e`
/// (≈ `s` / cos 30° = `s` × 1.1547) is derived for a conservative cylindrical
/// envelope; it is not stored.
#[derive(Clone, Debug, PartialEq)]
pub struct HexNut {
    /// Nominal thread diameter in mm (e.g. `8.0` for an M8 nut).
    pub nominal: f64,
    /// Coarse thread pitch in mm (from ISO 261/724).
    pub pitch: f64,
    /// Width across flats `s` in mm (the wrench size).
    pub width_across_flats: f64,
    /// Nut thickness / height `m` in mm.
    pub thickness: f64,
}

impl HexNut {
    /// The across-CORNERS width `e` in mm (≈ `s` / cos 30°). Used as the diameter
    /// of a conservative cylindrical collision envelope when a true hex prism is
    /// not modeled. Derived, never stored.
    pub fn width_across_corners(&self) -> f64 {
        self.width_across_flats * ACROSS_CORNERS_FACTOR
    }
}

/// One row of the ISO 4032 dimension table: (nominal, across-flats `s`,
/// thickness `m`), in mm.
///
/// The `m` (thickness, max) values follow the CURRENT ISO 4032 (style-1 hexagon
/// nuts, m max — ISO 4032:2012). REGRESSION GUARD: the superseded ISO 4032:1986
/// revision tabulated slightly different thickness values, and many web tables and
/// legacy CAD libraries still circulate those stale numbers. The M5 (`m = 4.7`) and
/// M6 (`m = 5.2`) rows are the most likely to be "corrected" to a wrong legacy
/// value by a future edit consulting a stale source — they are RIGHT as written
/// here; do NOT change them to the 1986 numbers. (`iso4032_thickness_full_table`
/// pins every thickness so such a regression fails CI.)
const HEX_NUTS: &[(u32, f64, f64)] = &[
    // Source: ISO 4032. (s max, m max), verified subset M3..M12.
    (3, 5.5, 2.4),
    (4, 7.0, 3.2),
    (5, 8.0, 4.7),
    (6, 10.0, 5.2),
    (8, 13.0, 6.8),
    (10, 16.0, 8.4),
    (12, 18.0, 10.8),
];

/// Look up the ISO 4032 hex-nut dimensions for a nominal metric size (mm), or
/// `None` if the size is outside the modeled subset. The coarse pitch is filled
/// in from the thread table.
pub fn hex_nut(nominal_mm: f64) -> Option<HexNut> {
    let n = round_nominal(nominal_mm)?;
    let (nominal, s, m) = HEX_NUTS.iter().copied().find(|(d, _, _)| *d == n)?;
    let pitch = coarse_pitch_mm(nominal as f64)?;
    Some(HexNut {
        nominal: nominal as f64,
        pitch,
        width_across_flats: s,
        thickness: m,
    })
}

// ===========================================================================
// ISO 15 / DIN 625 — deep-groove ball bearings
// ===========================================================================

/// The boundary dimensions of a deep-groove ball bearing (single row). All in
/// millimetres.
///
/// Source: ISO 15 / DIN 625-1 boundary dimensions for the 6xx/62xx/63xx series.
/// `bore` is the bore `d`, `outer_diameter` is `D`, `width` is `B`. These three
/// boundary dimensions are exactly what mounting needs: a shaft seat of diameter
/// `d` and a housing bore of diameter `D` over a width `B`.
#[derive(Clone, Debug, PartialEq)]
pub struct BallBearing {
    /// The catalog designation (e.g. `608`, `6200`).
    pub designation: &'static str,
    /// Bore diameter `d` (the shaft seat) in mm.
    pub bore: f64,
    /// Outer diameter `D` (the housing bore) in mm.
    pub outer_diameter: f64,
    /// Width `B` in mm.
    pub width: f64,
}

/// Deep-groove ball bearing boundary dimensions (d × D × B), verified subset.
///
/// Source: ISO 15 / DIN 625-1. Only the high-confidence, widely-tabulated
/// entries the spec calls out are encoded; the series is far larger and a later
/// milestone can extend this data against the same source.
const BALL_BEARINGS: &[BallBearing] = &[
    BallBearing {
        designation: "623",
        bore: 3.0,
        outer_diameter: 10.0,
        width: 4.0,
    },
    BallBearing {
        designation: "625",
        bore: 5.0,
        outer_diameter: 16.0,
        width: 5.0,
    },
    BallBearing {
        designation: "608",
        bore: 8.0,
        outer_diameter: 22.0,
        width: 7.0,
    },
    BallBearing {
        designation: "6000",
        bore: 10.0,
        outer_diameter: 26.0,
        width: 8.0,
    },
    BallBearing {
        designation: "6200",
        bore: 10.0,
        outer_diameter: 30.0,
        width: 9.0,
    },
    BallBearing {
        designation: "6201",
        bore: 12.0,
        outer_diameter: 32.0,
        width: 10.0,
    },
];

/// Look up a deep-groove ball bearing by its catalog designation (e.g. `"608"`),
/// or `None` if it is not in the modeled subset. Matching is exact on the
/// trimmed designation string.
pub fn ball_bearing(designation: &str) -> Option<BallBearing> {
    let d = designation.trim();
    BALL_BEARINGS.iter().find(|b| b.designation == d).cloned()
}

// ===========================================================================
// Shared constants & helpers
// ===========================================================================

/// Tolerance (mm) for matching a screw length against the standard-length list.
/// The catalog is integer-valued, so this only absorbs float representation
/// noise — never a real size difference.
const LENGTH_EPS: f64 = 1e-6;

/// Across-corners / across-flats ratio for a regular hexagon: `1 / cos(30°)`.
/// Used to derive a hex nut's across-corners width for a conservative
/// cylindrical envelope. (`1 / cos(30°) = 2 / sqrt(3) ≈ 1.1547`.)
pub const ACROSS_CORNERS_FACTOR: f64 = 1.154_700_538_379_251_5;

/// Round a nominal-size magnitude (mm) to the nearest integer key, rejecting a
/// non-finite or far-from-integer value (so `8.0` keys `M8` but `8.4` does not
/// silently snap to `M8`). The modeled metric sizes are all integers.
fn round_nominal(nominal_mm: f64) -> Option<u32> {
    if !nominal_mm.is_finite() || nominal_mm <= 0.0 {
        return None;
    }
    let rounded = nominal_mm.round();
    if (rounded - nominal_mm).abs() > 1e-6 {
        return None;
    }
    if rounded > u32::MAX as f64 {
        return None;
    }
    Some(rounded as u32)
}

/// Convenience: a [`Quantity`] in millimetres. Re-exported helper so the IR /
/// builder code that turns these table values into dimensioned interface fields
/// reads naturally.
pub fn mm(value: f64) -> Quantity {
    Quantity::mm(value)
}

#[cfg(test)]
mod tests {
    use super::*;

    // -- designation parsing ------------------------------------------------

    #[test]
    fn parses_bare_metric_size() {
        let t = parse_metric_thread("M8").expect("M8 parses");
        assert_eq!(t.nominal, 8.0);
        assert_eq!(t.length, None);
        assert_eq!(t.size_designation(), "M8");
    }

    #[test]
    fn parses_metric_size_with_length() {
        let t = parse_metric_thread("M8x20").expect("M8x20 parses");
        assert_eq!(t.nominal, 8.0);
        assert_eq!(t.length, Some(20.0));
        // The size designation drops the length.
        assert_eq!(t.size_designation(), "M8");
        // Upper-case separator also works.
        let t2 = parse_metric_thread("M10X40").expect("M10X40 parses");
        assert_eq!(t2.nominal, 10.0);
        assert_eq!(t2.length, Some(40.0));
    }

    #[test]
    fn rejects_malformed_designations_without_panic() {
        assert!(parse_metric_thread("").is_none());
        assert!(parse_metric_thread("8").is_none()); // no M
        assert!(parse_metric_thread("Mx20").is_none()); // no nominal
        assert!(parse_metric_thread("M0").is_none()); // zero nominal
        assert!(parse_metric_thread("M8x0").is_none()); // zero length
        assert!(parse_metric_thread("M8x").is_none()); // empty length
        assert!(parse_metric_thread("M8.5").is_none()); // fractional rejected
        assert!(parse_metric_thread("Mfoo").is_none());
    }

    // -- thread pitch (ISO 261/724) -----------------------------------------

    #[test]
    fn coarse_pitches_match_the_standard() {
        // The spec's cited values, cross-checked.
        assert_eq!(coarse_pitch_mm(3.0), Some(0.5));
        assert_eq!(coarse_pitch_mm(4.0), Some(0.7));
        assert_eq!(coarse_pitch_mm(5.0), Some(0.8));
        assert_eq!(coarse_pitch_mm(6.0), Some(1.0));
        assert_eq!(coarse_pitch_mm(8.0), Some(1.25)); // the cross-check value
        assert_eq!(coarse_pitch_mm(10.0), Some(1.5));
        assert_eq!(coarse_pitch_mm(12.0), Some(1.75));
    }

    #[test]
    fn unknown_thread_size_returns_none() {
        assert_eq!(coarse_pitch_mm(7.0), None);
        assert_eq!(coarse_pitch_mm(0.0), None);
        assert_eq!(coarse_pitch_mm(f64::NAN), None);
        // A near-but-not-integer size does not snap to a table entry.
        assert_eq!(coarse_pitch_mm(8.4), None);
    }

    // -- ISO 4762 cap screws ------------------------------------------------

    #[test]
    fn iso4762_m8_dimensions_cross_check() {
        // The explicit cross-check the spec requires: M8 head 13 / H 8 / key 6.
        let cs = cap_screw(8.0).expect("M8 cap screw is in the table");
        assert_eq!(cs.nominal, 8.0);
        assert_eq!(cs.head_diameter, 13.0);
        assert_eq!(cs.head_height, 8.0);
        assert_eq!(cs.key_size, 6.0);
        assert_eq!(cs.pitch, 1.25);
        assert!(cs.standard_lengths.contains(&20.0));
    }

    #[test]
    fn iso4762_full_table_matches_cited_targets() {
        let expect = [
            (3.0, 5.5, 3.0, 2.5),
            (4.0, 7.0, 4.0, 3.0),
            (5.0, 8.5, 5.0, 4.0),
            (6.0, 10.0, 6.0, 5.0),
            (8.0, 13.0, 8.0, 6.0),
            (10.0, 16.0, 10.0, 8.0),
            (12.0, 18.0, 12.0, 10.0),
        ];
        for (nom, hd, hh, key) in expect {
            let cs = cap_screw(nom).expect("size in table");
            assert_eq!(cs.head_diameter, hd, "head dia for M{nom}");
            assert_eq!(cs.head_height, hh, "head height for M{nom}");
            assert_eq!(cs.key_size, key, "key size for M{nom}");
            // Head height equals nominal for this series.
            assert_eq!(cs.head_height, nom, "k == d for ISO 4762 M{nom}");
        }
    }

    #[test]
    fn cap_screw_lengths_are_all_preferred_values() {
        // Every encoded standard length must be a member of the ISO 4762 preferred
        // (Renard-derived) length series — so an accidental NON-standard length
        // (e.g. 22 or 23) inserted by a future edit fails CI rather than silently
        // shipping a part that cannot be bought. The set below is the preferred
        // metric screw-length progression; the encoded tables are a stocked subset
        // of it.
        const PREFERRED: &[f64] = &[
            6.0, 8.0, 10.0, 12.0, 16.0, 20.0, 25.0, 30.0, 35.0, 40.0, 45.0, 50.0, 55.0, 60.0,
            65.0, 70.0, 80.0, 90.0, 100.0, 110.0, 120.0, 130.0, 140.0, 150.0, 160.0, 180.0, 200.0,
        ];
        for size in [3u32, 4, 5, 6, 8, 10, 12] {
            let cs = cap_screw(size as f64).expect("size in table");
            for &len in cs.standard_lengths {
                assert!(
                    PREFERRED.iter().any(|p| (p - len).abs() < LENGTH_EPS),
                    "M{size} length {len} is not a preferred ISO 4762 length"
                );
            }
            // The list is strictly ascending (no duplicates, sorted) — a cheap
            // structural sanity check on the encoded data.
            assert!(
                cs.standard_lengths.windows(2).all(|w| w[0] < w[1]),
                "M{size} lengths must be strictly ascending"
            );
        }
    }

    #[test]
    fn cap_screw_standard_length_check() {
        assert!(is_standard_cap_screw_length(8.0, 20.0));
        assert!(!is_standard_cap_screw_length(8.0, 23.0));
        // An unknown size has no standard lengths.
        assert!(!is_standard_cap_screw_length(7.0, 20.0));
    }

    #[test]
    fn unknown_cap_screw_size_returns_none() {
        assert!(cap_screw(7.0).is_none());
        assert!(cap_screw(0.0).is_none());
    }

    // -- ISO 4032 hex nuts --------------------------------------------------

    #[test]
    fn iso4032_widths_across_flats_match_cited_targets() {
        let expect = [
            (3.0, 5.5),
            (4.0, 7.0),
            (5.0, 8.0),
            (6.0, 10.0),
            (8.0, 13.0),
            (10.0, 16.0),
            (12.0, 18.0),
        ];
        for (nom, s) in expect {
            let n = hex_nut(nom).expect("size in table");
            assert_eq!(n.width_across_flats, s, "AF for M{nom}");
        }
    }

    #[test]
    fn iso4032_thickness_full_table() {
        // Pin EVERY thickness `m` (max) against the current ISO 4032, so a future
        // edit that regresses a row (especially M5/M6) to a stale 1986-revision
        // value fails CI. (Previously only M8 thickness was asserted.)
        let expect = [
            (3.0, 2.4),
            (4.0, 3.2),
            (5.0, 4.7),
            (6.0, 5.2),
            (8.0, 6.8),
            (10.0, 8.4),
            (12.0, 10.8),
        ];
        for (nom, m) in expect {
            let n = hex_nut(nom).expect("size in table");
            assert_eq!(n.thickness, m, "thickness m for M{nom}");
        }
    }

    #[test]
    fn iso4032_m8_thickness_and_corners() {
        let n = hex_nut(8.0).expect("M8 nut");
        assert_eq!(n.width_across_flats, 13.0);
        assert_eq!(n.thickness, 6.8);
        assert_eq!(n.pitch, 1.25);
        // Across-corners is larger than across-flats by the hex factor.
        let e = n.width_across_corners();
        assert!(e > 13.0);
        assert!((e - 13.0 * ACROSS_CORNERS_FACTOR).abs() < 1e-9);
        // ~15.011mm for s=13.
        assert!((e - 15.011).abs() < 0.01, "across-corners ~15.01, got {e}");
    }

    #[test]
    fn unknown_nut_size_returns_none() {
        assert!(hex_nut(7.0).is_none());
    }

    // -- deep-groove ball bearings (ISO 15 / DIN 625) -----------------------

    #[test]
    fn bearing_608_cross_check() {
        // The explicit cross-check the spec requires: 608 = 8 x 22 x 7.
        let b = ball_bearing("608").expect("608 is in the table");
        assert_eq!(b.bore, 8.0);
        assert_eq!(b.outer_diameter, 22.0);
        assert_eq!(b.width, 7.0);
    }

    #[test]
    fn bearing_table_matches_cited_targets() {
        let expect = [
            ("623", 3.0, 10.0, 4.0),
            ("625", 5.0, 16.0, 5.0),
            ("608", 8.0, 22.0, 7.0),
            ("6000", 10.0, 26.0, 8.0),
            ("6200", 10.0, 30.0, 9.0),
            ("6201", 12.0, 32.0, 10.0),
        ];
        for (desig, d, od, w) in expect {
            let b = ball_bearing(desig).expect("designation in table");
            assert_eq!(b.bore, d, "bore for {desig}");
            assert_eq!(b.outer_diameter, od, "OD for {desig}");
            assert_eq!(b.width, w, "width for {desig}");
        }
    }

    #[test]
    fn unknown_bearing_returns_none_and_trims() {
        assert!(ball_bearing("99999").is_none());
        // Surrounding whitespace is trimmed.
        assert!(ball_bearing("  608  ").is_some());
    }
}
