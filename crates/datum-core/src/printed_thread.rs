//! Printed (FDM) metric threads: `printed_thread(d, pitch, length)` builds the SCREW,
//! `printed_thread_hole(d, pitch, depth)` the solid that CUTS the matching threaded hole.
//!
//! ## Where the clearances come from
//!
//! They are measured on printable thread sets known to work (from a bachelor thesis: M5 x 0.8,
//! M6 x 1, M8 x 1.25, M10 x 1.5, M12 x 1.75). Every body there is the ISO 68-1 basic EXTERNAL
//! profile (60 deg flanks, crest flat `P/8` on `d`, root rounded with `R = H/6` down to
//! `d3 = d - 1.22687 P`, `H = 0.866 P`) scaled RADIALLY about the axis (axial positions
//! unchanged):
//!
//! - the **hole cutter** by a factor that falls with the size: 1.100 at M5, 1.083 at M6,
//!   1.075 at M10 and 1.070 at M12 — exactly those tested cutters (deviation below
//!   0.001 mm) — linear in `d` in between, 1.07 above M12. Below M5 nothing was tested:
//!   E0499. The tested M8 cutter (1.060) is tighter than both its neighbours and is not
//!   used: a factor that rises again from M8 to M10 is no rule, so M8 interpolates between
//!   M6 and M10 (1.079, a looser hole than the tested one).
//! - the **screw**: only M6 has a printed screw, ISO x 0.9 (major 5.4 mm). From M8 on the
//!   sets pair the cutter with the plain ISO screw (scale 1): a thinner screw is not needed
//!   there. Below M6 a printed screw is not printable (an M5 at 0.9 has no engagement left):
//!   E0499 — use a bought screw in a `printed_thread_hole`.
//!
//! The cutter scales the WHOLE radius, so the hole's minor bore grows with the size and falls
//! with the pitch: at a fine pitch it opens past the screw crest and the threads never touch.
//! Both builders therefore demand a radial [`engagement`] (screw crest minus the hole's minor
//! bore) of at least [`MIN_ENGAGEMENT`] = 0.1 mm — the tested M6 x 1 set has 0.115 mm —, else
//! E0499 suggesting only pitches that engage. Each judges the screw it may meet: the printed
//! screw its own crest; the hole a bought ISO screw (crest `d / 2`), so a hole the thinner
//! printed M6 / M7 screw would not engage (M7 x 1, M6 x 0.75) still passes alone, and
//! `screw(hole, thread)` judges the printed pair again ([`validate_pair`]). A hole shallower
//! than its own entry chamfer is E0499 too.
//!
//! Flank gap (the smallest distance between screw and hole in the axial section, the screw
//! centred; measured with `datum inspect --thread`): 0.24 mm for the printed M6 screw (the
//! tested set: 0.24), 0.10 mm for an ISO screw in the M5 / M6 holes, 0.13 mm at M8 (its
//! tested, tighter cutter: 0.10), 0.16 mm at M10, 0.18 mm at M12 and 0.24 mm at M16. Both
//! builders are for FDM only: a thread in a part not made by `fdm` gets E0499.
//!
//! ## A clearance against the tested set (printer tests)
//!
//! The tested values come from one printer. An optional fourth argument, the CLEARANCE
//! (`printed_thread(d, p, length, c)` / `printed_thread_hole(d, p, depth, c)`, default 0 mm =
//! the tested thread, byte-identical), changes the flank gap: this piece's flanks move `c`
//! along their normal away from the partner (positive looser, negative tighter). The whole
//! profile is shifted RADIALLY by [`radial_shift`] (the screw inward, the hole outward; about
//! `2 c`, so the diameters change by about `4 c`), as a tolerance position of ISO 965 shifts
//! a thread — the groove's shape and the helix phase stay. A screw and a hole with
//! clearances `a` and `b` have a flank gap about `a + b` wider than the tested pair. The
//! radial shift moves the crest and the minor bore too, so the engagement rule judges the
//! shifted radii: a looser printed M6 screw (crest 0.115 mm past the tested hole's bore)
//! soon stops engaging (E0499 names the largest clearance that does). `|c|` is at most a
//! quarter of the pitch.
//!
//! ## The ISO basis
//!
//! A clearance is measured against a BASIS ([`Basis`]). The default, [`Basis::Pretuned`], is
//! the tested thread above. [`Basis::Iso`] is the plain ISO 68-1 thread at scale 1: the screw
//! the basic external profile (crest `d`, root rounded down to `d3`), the hole cut by the
//! basic profile (root `D = d`, the crest FLAT on the minor diameter `D1 = d - 1.08253 P`,
//! where the flank meets the screw's root arc) — so a screw and a hole of clearance 0 have no
//! flank gap at all, and a clearance `c` moves the flanks `c` along their normal exactly as
//! above (`radial_shift`, here `2 c`). `printed_thread_iso` / `printed_thread_hole_iso` build
//! it with an explicit clearance (a coupon of an ISO-basis printer); a printer calibrated on
//! the ISO basis (`basis = "iso"` in `datum-printer.toml`) builds every plain call so. The
//! same basic thread with clearance 0 is what a STEP / Fusion export writes by default
//! ([`iso_export_view`]): those files may be machined, and a printer's fit belongs to the
//! printer, not to the part. Both bases build the same sequence of IR nodes for a kind, so the
//! export view rewrites a thread in place.
//!
//! ## Geometry
//!
//! Both solids are a cylinder on the major diameter minus a helical GROOVE swept along an
//! exact helix (`helix_path`): the groove's axial section is the root arc between its
//! two tangent points, the two flanks and a straight cap outside the cylinder. Its axial
//! width (`7P/8`) stays below one pitch, so every turn is clear of the next, and the
//! crest flat `P/8` is the cylinder left between two turns. Built that way the screw and
//! its hole cutter share one helix phase: a screw placed at the cutter's origin sits
//! centred in the threaded hole, as in the tested pairs.
//!
//! - screw: along `+Z` from `z = 0` to `length`, the end at `length` chamfered 45 deg down
//!   to the root (the thread fades in, so the screw finds the hole).
//! - hole cutter: along `+Z` from its entry at `z = 0` to `depth` (a flat bottom), with a
//!   45 deg entry chamfer from the hole's major diameter down to its minor bore (it never
//!   widens the hole, so a screw shoulder still bears on the face around it), and the
//!   thread continued one pitch outside the entry so it cuts a face at `z = 0` cleanly.
//!   Cut it from a part (`cut(part, move(rotate(printed_thread_hole(…), …), …))`); for a
//!   through hole give a depth past the far face.
//!
//! Everything is built from existing IR nodes (cylinder, cone, polygon profile, helix
//! path, sweep, cut, fuse, intersect), so lowering, the memo and the geometry cache treat
//! a printed thread like any hand-written one. Right-hand threads only.

use crate::geom_stub;
use crate::ir::{Design, ShapeId};
use crate::span::Span;
use crate::units::Quantity;

/// `H / P`: the height of the fundamental 60 deg triangle per unit pitch.
const H_PER_P: f64 = 0.866_025_403_784_438_6;
/// How far the groove's straight cap reaches past the major radius (per unit pitch).
const CAP_PER_P: f64 = 0.25;
/// How far the flank runs on past the major radius before the cap (per unit pitch).
const OVERSHOOT_PER_P: f64 = 0.05;
/// Most helix turns one thread may sweep (a runaway guard; 2000 turns of M6 is 2 m).
pub const MAX_TURNS: f64 = 2000.0;

/// The two printed-thread builders.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// `printed_thread`: the screw.
    Screw,
    /// `printed_thread_hole`: the solid that cuts the threaded hole.
    Hole,
}

impl Kind {
    /// The builtin's source name.
    pub fn builtin(self) -> &'static str {
        match self {
            Kind::Screw => "printed_thread",
            Kind::Hole => "printed_thread_hole",
        }
    }
}

/// What a printed thread's clearance is measured against (see the module docs).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Basis {
    /// datum's tested thread: the ISO profile scaled radially ([`hole_scale`] /
    /// [`screw_scale`]) — every existing call and calibration.
    #[default]
    Pretuned,
    /// The ISO 68-1 basic thread at scale 1: zero flank gap at clearance 0.
    Iso,
}

impl Basis {
    /// Its word in `datum-printer.toml`, a coupon's ladder lines and the CLI: `pretuned` /
    /// `iso`.
    pub fn word(self) -> &'static str {
        match self {
            Basis::Pretuned => "pretuned",
            Basis::Iso => "iso",
        }
    }

    /// The basis a word names (`pretuned` / `iso`).
    pub fn parse(word: &str) -> Option<Basis> {
        match word {
            "pretuned" => Some(Basis::Pretuned),
            "iso" => Some(Basis::Iso),
            _ => None,
        }
    }

    /// How messages name the thread a clearance 0 builds: `datum's tested thread` / `the ISO
    /// 68-1 basic thread`.
    pub fn reference(self) -> &'static str {
        match self {
            Basis::Pretuned => "datum's tested thread",
            Basis::Iso => "the ISO 68-1 basic thread",
        }
    }

    /// The builtin of piece `kind` on this basis: `printed_thread` / `printed_thread_iso` / …
    pub fn builtin(self, kind: Kind) -> &'static str {
        match (self, kind) {
            (Basis::Pretuned, k) => k.builtin(),
            (Basis::Iso, Kind::Screw) => "printed_thread_iso",
            (Basis::Iso, Kind::Hole) => "printed_thread_hole_iso",
        }
    }
}

/// The hole-cutter rule's support points: (nominal diameter mm, radial scale of the ISO
/// profile), each a tested cutter, the factor strictly falling with the size. The tested M8
/// cutter (1.060, below M10's 1.075) is deliberately not one: M8 interpolates.
pub const HOLE_SCALE_POINTS: [(f64, f64); 4] =
    [(5.0, 1.100), (6.0, 1.083), (10.0, 1.075), (12.0, 1.070)];
/// Smallest nominal diameter with a tested hole cutter (mm).
pub const MIN_HOLE: f64 = 5.0;
/// Smallest nominal diameter a screw can be printed at (mm).
pub const MIN_SCREW: f64 = 6.0;
/// From this nominal diameter (mm) on, the printed screw is the plain ISO profile.
pub const ISO_SCREW_FROM: f64 = 8.0;

/// The radial scale of the hole cutter for nominal diameter `d` (mm): linear between two
/// [`HOLE_SCALE_POINTS`], 1.07 above M12. `d` must be at least [`MIN_HOLE`].
pub fn hole_scale(d: f64) -> f64 {
    let t = &HOLE_SCALE_POINTS;
    if d <= t[0].0 {
        return t[0].1;
    }
    for w in t.windows(2) {
        let ((d0, k0), (d1, k1)) = (w[0], w[1]);
        if d <= d1 {
            return k0 + (k1 - k0) * (d - d0) / (d1 - d0);
        }
    }
    t[t.len() - 1].1
}

/// The radial scale of the printed screw for nominal diameter `d` (mm): 0.9 (the tested M6
/// printed screw) below [`ISO_SCREW_FROM`], the plain ISO profile from there on. `d` must be
/// at least [`MIN_SCREW`].
pub fn screw_scale(d: f64) -> f64 {
    if d < ISO_SCREW_FROM {
        0.9
    } else {
        1.0
    }
}

/// The radii of one printed thread (mm), already scaled for its kind.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Radii {
    /// Radial scale applied to the ISO profile ([`screw_scale`] / [`hole_scale`]).
    pub scale: f64,
    /// Major radius (the crest flat of the screw / the root of the threaded hole).
    pub major: f64,
    /// Where the straight flank meets the root arc (`d1 / 2` of ISO 68-1, scaled).
    pub tangent: f64,
    /// Bottom of the root arc (`d3 / 2`, scaled): the groove's deepest point — for a hole
    /// cutter the hole's minor bore.
    pub bottom: f64,
    /// The groove bottom is FLAT at [`Self::tangent`] (= [`Self::bottom`]) instead of the
    /// root arc: the ISO hole, whose crest is flat on `D1` ([`Basis::Iso`]).
    pub flat: bool,
}

/// The radial scale of `kind` at nominal diameter `d` (mm) on `basis`: [`screw_scale`] /
/// [`hole_scale`] (pretuned), 1 (ISO).
fn scale(kind: Kind, basis: Basis, d: f64) -> f64 {
    match (basis, kind) {
        (Basis::Iso, _) => 1.0,
        (Basis::Pretuned, Kind::Screw) => screw_scale(d),
        (Basis::Pretuned, Kind::Hole) => hole_scale(d),
    }
}

/// The radii of `kind` for nominal diameter `d` and pitch `p` (mm): the tested thread.
pub fn radii(kind: Kind, d: f64, p: f64) -> Radii {
    radii_of(kind, Basis::Pretuned, d, p)
}

/// The radii of `kind` on `basis` for nominal diameter `d` and pitch `p` (mm), clearance 0.
/// The ISO hole's groove bottom is flat on `D1 / 2` ([`Radii::flat`]).
pub fn radii_of(kind: Kind, basis: Basis, d: f64, p: f64) -> Radii {
    let k = scale(kind, basis, d);
    let h = H_PER_P * p;
    let tangent = k * (d / 2.0 - 5.0 * h / 8.0);
    let flat = basis == Basis::Iso && kind == Kind::Hole;
    Radii {
        scale: k,
        major: k * d / 2.0,
        tangent,
        bottom: if flat {
            tangent
        } else {
            k * (d / 2.0 - 17.0 * h / 24.0)
        },
        flat,
    }
}

/// Largest |clearance| a printed thread takes, per unit pitch.
pub const MAX_CLEARANCE_PER_P: f64 = 0.25;

/// The RADIAL shift (mm, outward positive) of a `kind` profile at nominal diameter `d` whose
/// flanks move `clearance` mm along their normal away from the partner: the screw inward,
/// the hole outward. The radially scaled flank rises `tan 30° / scale` axially per unit
/// radius, so a radial shift `s` moves it `s · sin α` along its normal (`tan α` that rise):
/// the shift is `clearance / sin α` (2 × clearance for the plain ISO flank). Exactly `0.0`
/// for a zero clearance.
pub fn radial_shift(kind: Kind, d: f64, clearance: f64) -> f64 {
    radial_shift_of(kind, Basis::Pretuned, d, clearance)
}

/// [`radial_shift`] of a `kind` profile on `basis` (`2 · clearance` on the ISO basis).
pub fn radial_shift_of(kind: Kind, basis: Basis, d: f64, clearance: f64) -> f64 {
    if clearance == 0.0 {
        return 0.0;
    }
    let rise = (30f64).to_radians().tan() / scale(kind, basis, d);
    let shift = clearance * (1.0 + rise * rise).sqrt() / rise;
    match kind {
        Kind::Screw => -shift,
        Kind::Hole => shift,
    }
}

/// The radii of `kind` for nominal diameter `d`, pitch `p` and `clearance` (mm): [`radii`]
/// shifted by [`radial_shift`] (the groove's shape unchanged). A zero clearance is [`radii`]
/// bit for bit.
pub fn radii_with(kind: Kind, d: f64, p: f64, clearance: f64) -> Radii {
    radii_with_of(kind, Basis::Pretuned, d, p, clearance)
}

/// [`radii_with`] on `basis`.
pub fn radii_with_of(kind: Kind, basis: Basis, d: f64, p: f64, clearance: f64) -> Radii {
    let r = radii_of(kind, basis, d, p);
    if clearance == 0.0 {
        return r;
    }
    let s = radial_shift_of(kind, basis, d, clearance);
    Radii {
        major: r.major + s,
        tangent: r.tangent + s,
        bottom: r.bottom + s,
        ..r
    }
}

/// The radii of a recorded thread feature (its kind, basis, size and clearance).
pub fn feature_radii(t: &crate::ir::ThreadFeature) -> Radii {
    radii_with_of(feature_kind(t), t.basis, t.d, t.pitch, t.clearance)
}

/// The builder kind of a recorded thread feature.
pub fn feature_kind(t: &crate::ir::ThreadFeature) -> Kind {
    match t.kind {
        crate::ir::ThreadKind::Screw => Kind::Screw,
        crate::ir::ThreadKind::Hole => Kind::Hole,
    }
}

/// The least radial ENGAGEMENT (mm) a screw must have in a printed hole: its crest reaching at
/// least this far past the hole's minor bore.
pub const MIN_ENGAGEMENT: f64 = 0.1;

/// ISO 261 coarse pitches (nominal diameter mm, pitch mm) from M5 — the printable range —
/// to M64: the pitch the E0499 engagement message suggests.
const ISO_COARSE: [(f64, f64); 24] = [
    (5.0, 0.8),
    (6.0, 1.0),
    (7.0, 1.0),
    (8.0, 1.25),
    (10.0, 1.5),
    (12.0, 1.75),
    (14.0, 2.0),
    (16.0, 2.0),
    (18.0, 2.5),
    (20.0, 2.5),
    (22.0, 2.5),
    (24.0, 3.0),
    (27.0, 3.0),
    (30.0, 3.5),
    (33.0, 3.5),
    (36.0, 4.0),
    (39.0, 4.0),
    (42.0, 4.5),
    (45.0, 4.5),
    (48.0, 5.0),
    (52.0, 5.0),
    (56.0, 5.5),
    (60.0, 5.5),
    (64.0, 6.0),
];

/// The ISO 261 coarse pitch of nominal diameter `d` (mm), if `d` is one of [`ISO_COARSE`].
fn iso_coarse_pitch(d: f64) -> Option<f64> {
    ISO_COARSE
        .iter()
        .find(|(n, _)| (n - d).abs() < 1e-6)
        .map(|&(_, p)| p)
}

/// The screw that goes into a printed hole.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mate {
    /// The printed screw (`printed_thread`, ISO x [`screw_scale`]), from [`MIN_SCREW`] on.
    Printed,
    /// A bought ISO screw (crest on `d / 2`) in a `printed_thread_hole`.
    Bought,
}

impl Mate {
    /// The radius (mm) of this screw's crest at nominal diameter `d`.
    pub fn crest(self, d: f64) -> f64 {
        match self {
            Mate::Printed => screw_scale(d) * d / 2.0,
            Mate::Bought => d / 2.0,
        }
    }
}

/// The radial ENGAGEMENT (mm) of screw `mate` in a printed `d` x `p` hole: its crest
/// ([`Mate::crest`]) minus the hole's minor bore (`radii(Kind::Hole, d, p).bottom`). The hole
/// cutter scales the WHOLE radius, so at a fine pitch the bore grows past the crest
/// (negative: the threads never touch).
pub fn engagement(mate: Mate, d: f64, p: f64) -> f64 {
    mate.crest(d) - radii(Kind::Hole, d, p).bottom
}

/// [`engagement`] with clearances: a printed screw's crest shifted by its `screw_c`, the
/// hole's minor bore by its `hole_c` ([`radial_shift`]; a bought screw has none). Zero
/// clearances are [`engagement`] bit for bit.
pub fn engagement_with(mate: Mate, d: f64, p: f64, screw_c: f64, hole_c: f64) -> f64 {
    engagement_of(
        mate,
        d,
        p,
        (Basis::Pretuned, screw_c),
        (Basis::Pretuned, hole_c),
    )
}

/// [`engagement_with`] of pieces on their own bases: `screw` / `hole` are each piece's
/// (basis, clearance) — a bought screw ignores `screw`. Pretuned pieces give
/// [`engagement_with`] bit for bit.
pub fn engagement_of(mate: Mate, d: f64, p: f64, screw: (Basis, f64), hole: (Basis, f64)) -> f64 {
    let crest = match mate {
        Mate::Printed => radii_with_of(Kind::Screw, screw.0, d, p, screw.1).major,
        Mate::Bought => mate.crest(d),
    };
    crest - radii_with_of(Kind::Hole, hole.0, d, p, hole.1).bottom
}

/// The finest pitch (mm) at which `mate` engages a printed `d` hole by [`MIN_ENGAGEMENT`]:
/// [`engagement`] is linear in the pitch (the hole's bore falls by `scale * 17/24 * H` per
/// unit pitch).
fn min_engaging_pitch(mate: Mate, d: f64) -> f64 {
    let k = hole_scale(d);
    (MIN_ENGAGEMENT - mate.crest(d) + k * d / 2.0) / (k * 17.0 * H_PER_P / 24.0)
}

/// The pitch the E0499 engagement message suggests for `mate` at nominal diameter `d`, and
/// whether it is the ISO coarse pitch: the ISO coarse pitch when it engages, else the finest
/// pitch that does (rounded UP to 0.01 mm). `None` when nothing up to a quarter of the
/// diameter engages. Whatever it returns engages `mate` by at least [`MIN_ENGAGEMENT`].
pub fn engaging_pitch(mate: Mate, d: f64) -> Option<(f64, bool)> {
    let engages = |p: f64| p <= d / 4.0 && engagement(mate, d, p) >= MIN_ENGAGEMENT;
    if let Some(c) = iso_coarse_pitch(d).filter(|&c| engages(c)) {
        return Some((c, true));
    }
    let p = (min_engaging_pitch(mate, d) * 100.0).ceil() / 100.0;
    // the rounding can land exactly on the limit: one step more is past it
    [p, ((p + 0.01) * 100.0).round() / 100.0]
        .into_iter()
        .find(|&p| engages(p))
        .map(|p| (p, false))
}

/// `Err` (the E0499 message, opened by `what`) when screw `mate` (basis and clearance
/// `screw`) engages a printed `d` x `p` hole (basis and clearance `hole`) by less than
/// [`MIN_ENGAGEMENT`]. The message names the engagement and suggests only pitches that
/// engage — for the printed screw also a bought ISO coarse screw where one does; when only the
/// clearances keep the threads apart, the clearance that still engages.
fn check_engagement(
    mate: Mate,
    d: f64,
    p: f64,
    screw: (Basis, f64),
    hole: (Basis, f64),
    what: &str,
) -> Result<(), String> {
    let (screw_c, hole_c) = (screw.1, hole.1);
    let e = engagement_of(mate, d, p, screw, hole);
    if e >= MIN_ENGAGEMENT {
        return Ok(());
    }
    let crest = 2.0
        * match mate {
            Mate::Printed => radii_with_of(Kind::Screw, screw.0, d, p, screw_c).major,
            Mate::Bought => mate.crest(d),
        };
    let bore = 2.0 * radii_with_of(Kind::Hole, hole.0, d, p, hole_c).bottom;
    let e0 = engagement_of(mate, d, p, (screw.0, 0.0), (hole.0, 0.0));
    let pretuned = screw.0 == Basis::Pretuned && hole.0 == Basis::Pretuned;
    if e0 >= MIN_ENGAGEMENT {
        // The thread of clearance 0 engages: the clearance alone opened it. The engagement
        // falls linearly with each clearance (by its radial shift).
        let per_screw = match mate {
            Mate::Printed => -radial_shift_of(Kind::Screw, screw.0, d, 1.0),
            Mate::Bought => 0.0,
        };
        let per_hole = radial_shift_of(Kind::Hole, hole.0, d, 1.0);
        let room = e0 - MIN_ENGAGEMENT;
        let fix = match (screw_c != 0.0, hole_c != 0.0) {
            (true, false) => format!(
                "give the screw a clearance of at most {:.3} mm",
                (room / per_screw * 1000.0).floor() / 1000.0
            ),
            (false, true) => format!(
                "give the hole a clearance of at most {:.3} mm",
                (room / per_hole * 1000.0).floor() / 1000.0
            ),
            _ => format!(
                "make the pair tighter: each 0.01 mm less screw clearance gives {:.3} mm more \
                 engagement, each 0.01 mm less hole clearance {:.3} mm",
                0.01 * per_screw,
                0.01 * per_hole
            ),
        };
        let zero = if pretuned {
            "the tested clearances"
        } else {
            "clearance 0"
        };
        return Err(format!(
            "{what} does not engage: its crest (Ø{crest:.3} mm) reaches {e:.3} mm past the \
             hole's minor bore (Ø{bore:.3} mm), at least {MIN_ENGAGEMENT} mm is needed (a \
             positive clearance shifts the profile radially: the crest and the minor bore move \
             apart); with {zero} it engages by {e0:.3} mm: {fix}"
        ));
    }
    if hole.0 == Basis::Iso {
        // The ISO hole's crest is flat on D1: the engagement is `5/8 H` (a screw on the
        // pretuned basis less) — only a very fine pitch falls short.
        let finest = (MIN_ENGAGEMENT - (crest / 2.0 - d / 2.0)) / (5.0 * H_PER_P / 8.0);
        return Err(format!(
            "{what} does not engage: its crest (Ø{crest:.3} mm) reaches {e:.3} mm past the \
             hole's minor bore (Ø{bore:.3} mm), at least {MIN_ENGAGEMENT} mm is needed; use a \
             pitch of at least {} mm",
            (finest * 100.0).ceil() / 100.0
        ));
    }
    let fix = match engaging_pitch(mate, d) {
        Some((c, true)) => format!(
            "use the ISO coarse pitch, M{d} x {c} (engagement {:.3} mm)",
            engagement(mate, d, c)
        ),
        Some((q, false)) => format!(
            "use a pitch of at least {q} mm (engagement {:.3} mm; the ISO coarse pitch of this \
             size does not engage)",
            engagement(mate, d, q)
        ),
        None => {
            "no pitch up to a quarter of the diameter engages: use another diameter".to_string()
        }
    };
    // The printed M6 / M7 screw is thinner than a bought one: a bought ISO coarse screw in
    // the same printed hole may engage where the printed screw does not.
    let bought = match (mate, engaging_pitch(Mate::Bought, d)) {
        (Mate::Printed, Some((c, true)))
            if Mate::Bought.crest(d) > radii_of(Kind::Screw, screw.0, d, p).major =>
        {
            format!(
                "; or put a bought M{d} x {c} screw into a `printed_thread_hole({d}mm, {c}mm, …)` \
             (engagement {:.3} mm)",
                engagement(Mate::Bought, d, c)
            )
        }
        _ => String::new(),
    };
    Err(format!(
        "{what} does not engage: its crest (Ø{:.3} mm) reaches {e:.3} mm past the hole's minor \
         bore (Ø{:.3} mm), at least {MIN_ENGAGEMENT} mm is needed (the hole cutter scales the \
         whole radius, so a fine pitch opens its bore past the crest); {fix}{bought}",
        crest, bore
    ))
}

/// Check a PRINTED `d` x `p` screw in a PRINTED `d` x `p` hole (mm), the pair `screw(hole,
/// thread)` joins: the printed crest must engage the hole by [`MIN_ENGAGEMENT`]. `Err` carries
/// the E0499 message, which names both.
pub fn validate_pair(d: f64, p: f64) -> Result<(), String> {
    validate_pair_with(d, p, 0.0, 0.0)
}

/// [`validate_pair`] for a screw and a hole with clearances `screw_c` / `hole_c` (mm): each
/// was judged alone against the tested partner, so a looser hole can still leave a printed
/// screw without engagement here.
pub fn validate_pair_with(d: f64, p: f64, screw_c: f64, hole_c: f64) -> Result<(), String> {
    validate_pair_of(d, p, (Basis::Pretuned, screw_c), (Basis::Pretuned, hole_c))
}

/// [`validate_pair_with`] of pieces on their own bases (`screw` / `hole`: basis, clearance).
pub fn validate_pair_of(
    d: f64,
    p: f64,
    screw: (Basis, f64),
    hole: (Basis, f64),
) -> Result<(), String> {
    check_engagement(
        Mate::Printed,
        d,
        p,
        screw,
        hole,
        &format!(
            "`screw`: the printed M{d} x {p} screw (`{}`{}) in the printed M{d} x {p} \
             hole (`{}`{})",
            screw.0.builtin(Kind::Screw),
            clearance_note(screw.1),
            hole.0.builtin(Kind::Hole),
            clearance_note(hole.1)
        ),
    )
}

/// `", clearance … mm"` for a non-zero clearance, else nothing (the messages of the tested
/// thread stay as they were).
fn clearance_note(c: f64) -> String {
    if c == 0.0 {
        String::new()
    } else {
        format!(", clearance {c} mm")
    }
}

/// `" (clearance … mm)"` for a non-zero clearance, else nothing.
fn with_clearance(c: f64) -> String {
    if c == 0.0 {
        String::new()
    } else {
        format!(" (clearance {c} mm)")
    }
}

/// Check the three arguments (mm) of the tested thread. `Err` carries the E0499 message.
pub fn validate(kind: Kind, d: f64, p: f64, len: f64) -> Result<(), String> {
    validate_with(kind, d, p, len, 0.0)
}

/// Check the arguments (mm) of a thread with `clearance` (0 = the tested thread: exactly
/// [`validate`]). `Err` carries the E0499 message.
pub fn validate_with(kind: Kind, d: f64, p: f64, len: f64, clearance: f64) -> Result<(), String> {
    validate_of(kind, Basis::Pretuned, d, p, len, clearance)
}

/// [`validate_with`] on `basis`: the same rules (sizes, pitch, `|c| ≤ P/4`, engagement with
/// the partner of clearance 0 on the same basis, the chamfers).
pub fn validate_of(
    kind: Kind,
    basis: Basis,
    d: f64,
    p: f64,
    len: f64,
    clearance: f64,
) -> Result<(), String> {
    let name = basis.builtin(kind);
    let what = match kind {
        Kind::Screw => "length",
        Kind::Hole => "depth",
    };
    if !(d.is_finite() && p.is_finite() && len.is_finite() && clearance.is_finite()) {
        return Err(format!("`{name}` needs finite dimensions"));
    }
    if d <= 0.0 || p <= 0.0 || len <= 0.0 {
        return Err(format!(
            "`{name}` needs a positive diameter, pitch and {what} (got {d} mm, {p} mm, {len} mm)"
        ));
    }
    match kind {
        Kind::Screw if d < MIN_SCREW => {
            return Err(format!(
                "`{name}`: a {d} mm screw is too small to print (the smallest printable \
                 screw is M6); use a bought screw in a `printed_thread_hole`"
            ))
        }
        Kind::Hole if d < MIN_HOLE => {
            return Err(format!(
                "`{name}`: no tested printed thread below M5 (got {d} mm)"
            ))
        }
        _ => {}
    }
    if p > d / 4.0 {
        return Err(format!(
            "`{name}`: a pitch of {p} mm is too coarse for a {d} mm thread (at most a quarter \
             of the diameter; ISO coarse M6 is 1 mm, M12 1.75 mm)"
        ));
    }
    if clearance.abs() > MAX_CLEARANCE_PER_P * p {
        let against = match basis {
            Basis::Pretuned => "the tested thread (0.24 mm for the printed M6 pair)",
            Basis::Iso => "the ISO 68-1 basic thread (no flank gap)",
        };
        return Err(format!(
            "`{name}`: a clearance of {clearance} mm is more than a quarter of the {p} mm pitch \
             (at most ±{} mm): the clearance changes the flank gap against {against}, by a \
             few hundredths of a millimetre",
            MAX_CLEARANCE_PER_P * p
        ));
    }
    // The hole cutter scales the WHOLE radius, so a fine pitch opens the hole's minor bore
    // past the screw crest. A printed screw must engage its printed hole; a hole alone may
    // take a bought ISO screw (crest `d / 2`, wider than the printed M6 / M7 screw), so it
    // must engage THAT. A printed pair is judged again where `screw(hole, thread)` joins it.
    match kind {
        Kind::Screw => check_engagement(
            Mate::Printed,
            d,
            p,
            (basis, clearance),
            (basis, 0.0),
            &format!(
                "`{name}`: a printed M{d} x {p} screw{} in its printed hole",
                with_clearance(clearance)
            ),
        )?,
        Kind::Hole => check_engagement(
            Mate::Bought,
            d,
            p,
            (basis, 0.0),
            (basis, clearance),
            &format!(
                "`{name}`: a bought ISO M{d} x {p} screw in this printed hole{}",
                with_clearance(clearance)
            ),
        )?,
    }
    // The clearance shifts all radii alike: the chamfers below keep their depth.
    let r = radii_of(kind, basis, d, p);
    // The hole's 45 deg entry chamfer runs from its major radius at the entry down to its
    // minor bore `r.major - r.bottom` deep: a shallower hole would be cut deeper than asked.
    let chamfer = r.major - r.bottom;
    if kind == Kind::Hole && len < chamfer {
        return Err(format!(
            "`{name}`: a depth of {len} mm is shallower than the {chamfer:.3} mm its \
             45 deg entry chamfer reaches for a {d} x {p} thread (the chamfer would cut deeper \
             than asked); give a depth of at least {} mm",
            (chamfer * 1000.0).ceil() / 1000.0
        ));
    }
    if kind == Kind::Screw && len < (r.major - r.bottom) + 0.1 * p + 1.0 {
        return Err(format!(
            "`{name}`: a length of {len} mm is too short for a {d} x {p} thread (its \
             45 deg tip chamfer alone takes {:.2} mm; give at least {:.2} mm)",
            r.major - r.bottom + 0.1 * p + 0.5,
            r.major - r.bottom + 0.1 * p + 1.0
        ));
    }
    if (len / p) + 4.0 > MAX_TURNS {
        return Err(format!(
            "`{name}`: {len} mm at {p} mm pitch is more than {MAX_TURNS} turns"
        ));
    }
    Ok(())
}

/// Segments the root arc is drawn with (a 120 deg arc in 4 chords deviates by at most
/// `0.005 P` from the true circle).
const ARC_SEGMENTS: usize = 4;

/// The groove's closed axial section in helix-local coordinates (`x` = radius minus the
/// groove bottom radius, `y` along the axis, the groove centred on `y = 0`): the root arc
/// (radius `H/6`, scaled radially with the profile) from one tangent point through the
/// bottom to the other, the flank up to the major radius, a straight cap `CAP_PER_P * p`
/// outside it, and back down the other flank.
pub fn groove_outline(r: &Radii, p: f64) -> Vec<(f64, f64)> {
    let rad = H_PER_P * p / 6.0;
    let xm = r.major - r.bottom;
    let xc = xm + CAP_PER_P * p;
    let ym = 7.0 * p / 16.0;
    let mut pts = Vec::with_capacity(ARC_SEGMENTS + 5);
    if r.flat {
        // the ISO hole: a flat bottom on D1 between the two tangent points
        for deg in [240.0f64, 120.0] {
            pts.push((0.0, rad * deg.to_radians().sin()));
        }
    } else {
        // the arc: centre (rad, 0) before the radial scale, from -120 deg through 180 deg
        // (the bottom) to +120 deg, i.e. from (rad/2, -p/8) to (rad/2, +p/8)
        for i in 0..=ARC_SEGMENTS {
            let phi = (240.0 - 120.0 * i as f64 / ARC_SEGMENTS as f64).to_radians();
            pts.push((r.scale * rad * (1.0 + phi.cos()), rad * phi.sin()));
        }
    }
    // The flank runs `OVERSHOOT_PER_P * p` past the major radius before the cap, so it
    // CROSSES the cylinder it is cut from (an edge lying exactly on the cylinder makes the
    // boolean degenerate). The radial scale flattens the flank: dy/dx = tan 30 / scale.
    let xo = xm + OVERSHOOT_PER_P * p;
    let yo = ym + OVERSHOOT_PER_P * p * (30f64).to_radians().tan() / r.scale;
    pts.push((xo, yo)); // flank
    pts.push((xc, yo)); // cap
    pts.push((xc, -yo));
    pts.push((xo, -yo)); // and the other flank back to the first tangent point
    pts
}

fn mm(v: f64) -> Quantity {
    Quantity::mm(v)
}

/// The swept groove (axis on `Z`), its centre at angle 0 on `z = z0`, `turns` turns.
fn groove(design: &mut Design, r: &Radii, p: f64, z0: f64, turns: f64, span: Span) -> ShapeId {
    let points = groove_outline(r, p)
        .into_iter()
        .map(|(x, y)| (mm(x), mm(y)))
        .collect();
    let profile = geom_stub::polygon_profile(design, points);
    let path = geom_stub::helix_path(design, mm(r.bottom), mm(p), Quantity::count(turns));
    let swept = geom_stub::sweep(design, profile, path, span);
    geom_stub::translate_shape(design, swept, mm(r.bottom), mm(0.0), mm(z0), span)
}

/// A cylinder of diameter `dia` along `+Z` from `z0`, `h` long.
fn cyl(design: &mut Design, dia: f64, h: f64, z0: f64, span: Span) -> ShapeId {
    let axis = geom_stub::datum_z(design, span);
    let c = geom_stub::cylinder(design, mm(dia), mm(h), axis, span);
    geom_stub::translate_shape(design, c, mm(0.0), mm(0.0), mm(z0), span)
}

/// A cone along `+Z` from `z0`: `base` diameter at `z0`, `top` at `z0 + h`.
fn cone(design: &mut Design, base: f64, top: f64, h: f64, z0: f64, span: Span) -> ShapeId {
    let axis = geom_stub::datum_z(design, span);
    let c = geom_stub::cone(design, mm(base), mm(top), mm(h), axis, span);
    geom_stub::translate_shape(design, c, mm(0.0), mm(0.0), mm(z0), span)
}

/// Record the IR of a printed thread. `d`, `p`, `len` and `clearance` in mm, already
/// [`validate_with`]ed. A zero clearance records exactly the tested thread.
pub fn build(
    design: &mut Design,
    kind: Kind,
    d: f64,
    p: f64,
    len: f64,
    clearance: f64,
    span: Span,
) -> ShapeId {
    build_of(design, kind, Basis::Pretuned, d, p, len, clearance, span)
}

/// [`build`] on `basis` ([`validate_of`]ed). Both bases record the same sequence of IR nodes
/// for one kind — only their numbers differ — so [`iso_export_view`] can rewrite a thread in
/// place.
#[allow(clippy::too_many_arguments)]
pub fn build_of(
    design: &mut Design,
    kind: Kind,
    basis: Basis,
    d: f64,
    p: f64,
    len: f64,
    clearance: f64,
    span: Span,
) -> ShapeId {
    let r = radii_with_of(kind, basis, d, p, clearance);
    match kind {
        Kind::Screw => {
            // The groove starts one pitch below z = 0 (phase reference: its centre at angle
            // 0 on z = -p) and runs a pitch past the tip.
            let turns = (len / p).ceil() + 3.0;
            let rod = cyl(design, 2.0 * r.major, len, 0.0, span);
            let g = groove(design, &r, p, -p, turns, span);
            let threaded = geom_stub::cut(design, rod, g, span);
            // 45 deg tip chamfer from 0.5 mm outside the crest down to a tip face just
            // inside the groove bottom (ending ON it would touch the root edge).
            let wide = 2.0 * r.major + 1.0;
            let r_tip = r.bottom - 0.1 * p;
            let h = r.major + 0.5 - r_tip;
            let z_cone = len - h;
            let body = cyl(design, wide, z_cone + 1.01, -1.0, span);
            let tip = cone(design, wide, 2.0 * r_tip, h, z_cone, span);
            let env = geom_stub::fuse(design, &[body, tip], span);
            geom_stub::intersect(design, threaded, env, span)
        }
        Kind::Hole => {
            // Same phase as the screw: groove centres at angle 0 on z = -2p, -p, 0, …
            let turns = (len / p).ceil() + 4.0;
            let rod = cyl(design, 2.0 * r.major, len + p, -p, span);
            let g = groove(design, &r, p, -2.0 * p, turns, span);
            let threaded = geom_stub::cut(design, rod, g, span);
            // 45 deg entry chamfer: the hole's major radius at z = 0, down to the groove
            // bottom radius (the hole's minor bore), and opening on above the entry. It
            // never widens the hole past its own major diameter, so a screw shoulder can
            // still bear on the face around it.
            let r_cs = r.major;
            let h = p + (r_cs - r.bottom);
            let csk = cone(design, 2.0 * (r_cs + p), 2.0 * r.bottom - 0.02, h, -p, span);
            geom_stub::fuse(design, &[threaded, csk], span)
        }
    }
}

/// The ISO EXPORT VIEW of a design ([`iso_export_view`]): the design with every printed thread
/// rebuilt as the ISO 68-1 basic thread of clearance 0, and the threads that changed.
pub struct IsoView {
    /// The view: the same shapes, ids and everything else; only the rewritten threads' own
    /// nodes, profiles and paths hold other numbers.
    pub design: Design,
    /// The root of every thread whose geometry changed (its [`crate::ir::ThreadFeature::shape`]).
    pub rewritten: std::collections::BTreeSet<ShapeId>,
}

impl IsoView {
    /// Whether the construction of `root` holds a rewritten thread: its geometry in the view
    /// differs from the printed one.
    pub fn changes(&self, root: ShapeId) -> bool {
        reaches(&self.design, root, &self.rewritten)
    }
}

/// Whether `root`'s construction (its inputs and sub-shape references, transitively) holds
/// one of `targets`. Iterative, each shape visited once.
pub fn reaches(
    design: &Design,
    root: ShapeId,
    targets: &std::collections::BTreeSet<ShapeId>,
) -> bool {
    if targets.is_empty() {
        return false;
    }
    let mut seen = vec![false; design.shapes.len()];
    let mut stack = vec![root];
    while let Some(id) = stack.pop() {
        if targets.contains(&id) {
            return true;
        }
        let Some(slot) = seen.get_mut(id.0) else {
            continue;
        };
        if std::mem::replace(slot, true) {
            continue;
        }
        if let Some(s) = design.shapes.get(id.0) {
            stack.extend(s.inputs.iter().copied());
            stack.extend(crate::geom::parallel::sub_shape_targets(&s.kind));
        }
    }
    false
}

/// The EXPORT VIEW of `design` for CAD exchange files (a STEP, LANGUAGE.md §11.4): every
/// printed thread as the ISO 68-1 basic thread of clearance 0 ([`Basis::Iso`]) — no pretuned
/// scaling, no printer clearance, because those belong to one printer while a STEP may be
/// machined. Each thread is rebuilt IN PLACE: [`build_of`] records the same node sequence on
/// both bases, so the thread's nodes, its groove profile and helix path are overwritten with
/// the ISO numbers and every id — of the thread and of everything placing it — stays. A thread
/// already built as that geometry (a pretuned M8+ screw of clearance 0) is left as it is.
/// `Ok(None)`: nothing changes (no thread, or every one already ISO). `Err`: a thread whose
/// recorded construction is not its builder's (never expected — the caller refuses to write).
pub fn iso_export_view(design: &Design) -> Result<Option<IsoView>, String> {
    let changed: Vec<&crate::ir::ThreadFeature> = design
        .threads
        .iter()
        .filter(|t| feature_radii(t) != radii_of(feature_kind(t), Basis::Iso, t.d, t.pitch))
        .collect();
    if changed.is_empty() {
        return Ok(None);
    }
    let mut view = design.clone();
    let mut rewritten = std::collections::BTreeSet::new();
    for t in changed {
        if rewritten.contains(&t.shape) {
            continue;
        }
        rewrite_in_place(&mut view, t)?;
        rewritten.insert(t.shape);
    }
    Ok(Some(IsoView {
        design: view,
        rewritten,
    }))
}

/// Overwrite thread `t`'s construction in `view` with the ISO basic thread of clearance 0
/// (see [`iso_export_view`]).
fn rewrite_in_place(view: &mut Design, t: &crate::ir::ThreadFeature) -> Result<(), String> {
    use crate::ir::ShapeKind as K;
    let what = || {
        format!(
            "the printed M{} x {} {} at shape #{} is not its builder's construction",
            t.d,
            t.pitch,
            match t.kind {
                crate::ir::ThreadKind::Screw => "screw",
                crate::ir::ThreadKind::Hole => "hole",
            },
            t.shape.0
        )
    };
    let mut scratch = Design::default();
    let root = build_of(
        &mut scratch,
        feature_kind(t),
        Basis::Iso,
        t.d,
        t.pitch,
        t.length,
        0.0,
        t.span,
    );
    let n = scratch.shapes.len();
    if root.0 + 1 != n || t.shape.0 + 1 < n {
        return Err(what());
    }
    let base = t.shape.0 + 1 - n;
    // The profile / path offsets, from the (one) sweep of the construction.
    let mut offsets: Option<(usize, usize)> = None;
    for (i, new) in scratch.shapes.iter().enumerate() {
        let old = view.shapes.get(base + i).ok_or_else(what)?;
        if std::mem::discriminant(&old.kind) != std::mem::discriminant(&new.kind)
            || old.inputs.len() != new.inputs.len()
            || old
                .inputs
                .iter()
                .zip(&new.inputs)
                .any(|(a, b)| a.0 != b.0 + base)
        {
            return Err(what());
        }
        if let (
            K::Sweep {
                profile: po,
                path: qo,
            },
            K::Sweep {
                profile: pn,
                path: qn,
            },
        ) = (&old.kind, &new.kind)
        {
            let off = (
                po.0.checked_sub(pn.0).ok_or_else(what)?,
                qo.0.checked_sub(qn.0).ok_or_else(what)?,
            );
            if offsets.is_some_and(|o| o != off) {
                return Err(what());
            }
            offsets = Some(off);
        }
    }
    let (po, qo) = offsets.ok_or_else(what)?;
    for (k, profile) in scratch.profiles.into_iter().enumerate() {
        let slot = view.profiles.get_mut(po + k).ok_or_else(what)?;
        if std::mem::discriminant(slot) != std::mem::discriminant(&profile) {
            return Err(what());
        }
        *slot = profile;
    }
    for (k, path) in scratch.paths.into_iter().enumerate() {
        let slot = view.paths.get_mut(qo + k).ok_or_else(what)?;
        if std::mem::discriminant(slot) != std::mem::discriminant(&path) {
            return Err(what());
        }
        *slot = path;
    }
    for (i, new) in scratch.shapes.into_iter().enumerate() {
        let kind = match &new.kind {
            K::Sweep { profile, path } => K::Sweep {
                profile: crate::ir::ProfileId(profile.0 + po),
                path: crate::ir::PathId(path.0 + qo),
            },
            other => other.clone(),
        };
        view.shapes[base + i].kind = kind;
    }
    Ok(())
}

/// The PLAIN view of a design for a target that models threads itself (Fusion's
/// `ThreadFeature`, LANGUAGE.md §11.4): every printed thread as the plain solid its ISO thread
/// is cut into — the screw a cylinder on the nominal diameter `d` from `z = 0` to its length,
/// the hole cutter a cylinder on the ISO minor diameter `D1` from one pitch outside the entry
/// to its depth (the bore) — rewritten in place like [`crate::mechanism::check_view`]. The
/// shapes' ids are unchanged.
pub fn plain_view(design: &Design) -> Design {
    let mut d = design.clone();
    let q = Quantity::mm;
    for t in &design.threads {
        let r = radii_of(feature_kind(t), Basis::Iso, t.d, t.pitch);
        match t.kind {
            crate::ir::ThreadKind::Screw => {
                if let Some(s) = d.shapes.get_mut(t.shape.0) {
                    s.kind = crate::ir::ShapeKind::Cylinder {
                        diameter: q(2.0 * r.major),
                        height: q(t.length),
                    };
                    s.inputs.clear();
                }
            }
            crate::ir::ThreadKind::Hole => {
                let Some(child) = d
                    .shapes
                    .get(t.shape.0)
                    .and_then(|s| s.inputs.first().copied())
                else {
                    continue;
                };
                if let Some(c) = d.shapes.get_mut(child.0) {
                    c.kind = crate::ir::ShapeKind::Cylinder {
                        diameter: q(2.0 * r.bottom),
                        height: q(t.length + t.pitch),
                    };
                    c.inputs.clear();
                }
                if let Some(s) = d.shapes.get_mut(t.shape.0) {
                    s.kind = crate::ir::ShapeKind::Translate {
                        dx: q(0.0),
                        dy: q(0.0),
                        dz: q(-t.pitch),
                    };
                    s.inputs = vec![child];
                }
            }
        }
    }
    d
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_hole_scale_reproduces_the_tested_cutters() {
        // measured hole majors: M5 5.500, M6 6.498, M10 10.750, M12 12.840
        for (d, major) in [(5.0, 5.5), (6.0, 6.498), (10.0, 10.75), (12.0, 12.84)] {
            assert!((hole_scale(d) * d - major).abs() < 1e-9, "M{d}");
        }
        // M8 interpolates between M6 and M10 (looser than its tested 1.060 cutter), above M12 7 %
        assert!((hole_scale(8.0) - (1.083 + 1.075) / 2.0).abs() < 1e-12);
        assert!(hole_scale(8.0) > 1.060);
        assert!((hole_scale(20.0) - 1.07).abs() < 1e-12);
    }

    #[test]
    fn the_hole_scale_never_rises_with_the_size() {
        for w in HOLE_SCALE_POINTS.windows(2) {
            assert!(w[1].0 > w[0].0 && w[1].1 < w[0].1, "{w:?}");
        }
        let mut last = hole_scale(MIN_HOLE);
        for i in 1..=400 {
            let k = hole_scale(MIN_HOLE + 0.05 * f64::from(i));
            assert!(
                k <= last,
                "M{}: {k} > {last}",
                MIN_HOLE + 0.05 * f64::from(i)
            );
            last = k;
        }
    }

    #[test]
    fn the_screw_is_the_tested_m6_screw_then_iso() {
        // the tested M6 printed screw is ISO x 0.9: major 5.4, d3 0.9 x 4.7731
        let r = radii(Kind::Screw, 6.0, 1.0);
        assert!((2.0 * r.major - 5.4).abs() < 1e-9, "{r:?}");
        assert!((2.0 * r.bottom - 0.9 * 4.7731).abs() < 1e-4, "{r:?}");
        assert!((2.0 * r.tangent - 0.9 * 4.9175).abs() < 1e-4, "{r:?}");
        // from M8 on the plain ISO screw: M12 d3 = 9.8530
        let r = radii(Kind::Screw, 12.0, 1.75);
        assert!((r.scale - 1.0).abs() < 1e-12);
        assert!((2.0 * r.bottom - 9.8530).abs() < 1e-4, "{r:?}");
        // every screw stays inside its hole
        for d in [6.0, 7.0, 8.0, 10.0, 12.0, 16.0] {
            assert!(screw_scale(d) < hole_scale(d), "M{d}");
        }
    }

    #[test]
    fn the_root_arc_is_tangent_to_the_flanks() {
        // Unscaled, the arc through the two tangent points and the bottom has radius H/6 and
        // its centre on the groove axis, the tangent points p/8 off the groove centre, and
        // the flank rises at 30 deg to the radial. Each body is that profile scaled radially.
        let p = 1.0;
        for kind in [Kind::Screw, Kind::Hole] {
            let r = radii(kind, 6.0, p);
            let o = groove_outline(&r, p);
            let rad = (p * H_PER_P) / 6.0;
            for &(x, y) in &o[..=ARC_SEGMENTS] {
                let xu = x / r.scale;
                assert!(
                    (((xu - rad).powi(2) + y * y).sqrt() - rad).abs() < 1e-9,
                    "{kind:?} {x} {y}"
                );
            }
            assert!(o[ARC_SEGMENTS / 2].0.abs() < 1e-12);
            let (xt, yt) = o[ARC_SEGMENTS];
            assert!((yt - p / 8.0).abs() < 1e-9);
            assert!((xt - (r.tangent - r.bottom)).abs() < 1e-9);
            let (xm, ym) = o[ARC_SEGMENTS + 1];
            let slope = (ym - yt) / (xm - xt);
            let want = (30f64).to_radians().tan() / r.scale;
            assert!((slope - want).abs() < 1e-9, "{kind:?} {slope}");
        }
    }

    #[test]
    fn the_groove_is_narrower_than_one_pitch() {
        for (d, p) in [(5.0, 0.8), (6.0, 1.0), (12.0, 1.75), (20.0, 2.5)] {
            for kind in [Kind::Screw, Kind::Hole] {
                let o = groove_outline(&radii(kind, d, p), p);
                let ymax = o.iter().map(|(_, y)| y.abs()).fold(0.0, f64::max);
                assert!(2.0 * ymax < p, "{d} x {p}: {ymax}");
            }
        }
    }

    #[test]
    fn degenerate_threads_are_refused() {
        assert!(validate(Kind::Screw, 6.0, 1.0, 10.0).is_ok());
        assert!(validate(Kind::Hole, 6.0, 1.0, 5.0).is_ok());
        assert!(validate(Kind::Screw, 6.0, 0.0, 10.0).is_err());
        assert!(validate(Kind::Screw, 6.0, 2.0, 10.0).is_err()); // too coarse
        assert!(validate(Kind::Screw, 6.0, 1.0, 1.0).is_err()); // shorter than its chamfer
        assert!(validate(Kind::Hole, 6.0, 1.0, 1e6).is_err()); // runaway
        assert!(validate(Kind::Screw, 5.0, 0.8, 10.0).is_err()); // M5 screw: not printable
        assert!(validate(Kind::Hole, 5.0, 0.8, 10.0).is_ok()); // … its hole is
        assert!(validate(Kind::Hole, 4.0, 0.7, 10.0).is_err()); // untested below M5
    }

    // Value: protects=each builder judges the screw it may meet — a printed screw its own 0.9
    // crest, a hole alone a bought ISO screw (crest d/2) — so the ISO coarse M7 hole and an
    // M6 x 0.75 hole pass while their printed screws are E0499; fails_when=the hole is judged
    // with the printed screw's crest (M7 x 1 / M6 x 0.75 holes refused) or the screw with the
    // bought crest (a printed M7 x 1 that engages 0.030 mm accepted); why_new=the old table
    // judged both builders with one crest; seam=none; no_claim=that 0.1 mm holds a load (the
    // tested sets are the evidence).
    #[test]
    fn each_builder_judges_the_screw_it_may_meet() {
        // (d, pitch, printed-screw engagement, bought-screw engagement) mm: crest minus the
        // hole's minor bore; a builder passes when ITS screw engages by 0.1 mm
        for (d, p, printed, bought) in [
            (5.0, 0.8, f64::NAN, 0.290), // a bought ISO M5 screw in the tested M5 hole
            (6.0, 1.0, 0.115, 0.415),    // the tested printed M6 set
            (6.0, 0.75, -0.051, 0.249),  // a bought M6 x 0.75 fine screw in a printed hole
            (6.0, 0.5, -0.217, 0.083),   // too fine for either
            (7.0, 1.0, 0.030, 0.380),    // ISO coarse M7: the bought screw engages, the 0.9 one not
            (8.0, 1.0, 0.346, 0.346),    // from M8 the printed screw is the ISO one
            (8.0, 1.25, 0.511, 0.511),
            (10.0, 1.5, 0.614, 0.614),
            (12.0, 1.75, 0.729, 0.729),
            (16.0, 1.0, 0.096, 0.096),
            (20.0, 1.0, -0.044, -0.044),
            (30.0, 1.5, -0.065, -0.065),
        ] {
            for (kind, mate, want) in [
                (Kind::Screw, Mate::Printed, printed),
                (Kind::Hole, Mate::Bought, bought),
            ] {
                if kind == Kind::Screw && d < MIN_SCREW {
                    continue;
                }
                let e = engagement(mate, d, p);
                assert!((e - want).abs() < 5e-4, "{mate:?} M{d} x {p}: {e}");
                let r = validate(kind, d, p, 20.0);
                assert_eq!(
                    r.is_ok(),
                    want >= MIN_ENGAGEMENT,
                    "{kind:?} M{d} x {p}: {r:?}"
                );
                if let Err(msg) = r {
                    assert!(
                        msg.contains("does not engage") && msg.contains(&format!("{e:.3}")),
                        "{msg}"
                    );
                }
            }
        }
        // the message suggests the ISO coarse pitch when it engages, else the finest one that
        // does, and for the thin printed screw also a bought screw in the printed hole
        let msg = validate(Kind::Screw, 6.0, 0.75, 20.0).unwrap_err();
        assert!(
            msg.contains("ISO coarse pitch, M6 x 1 (engagement 0.115 mm)"),
            "{msg}"
        );
        assert!(
            msg.contains("bought M6 x 1 screw") && msg.contains("(engagement 0.415 mm)"),
            "{msg}"
        );
        let msg = validate(Kind::Hole, 6.0, 0.5, 20.0).unwrap_err();
        assert!(msg.contains("bought ISO M6 x 0.5 screw"), "{msg}");
        assert!(
            msg.contains("ISO coarse pitch, M6 x 1 (engagement 0.415 mm)"),
            "{msg}"
        );
        let msg = validate(Kind::Hole, 30.0, 1.5, 20.0).unwrap_err();
        assert!(
            msg.contains("M30 x 3.5") && !msg.contains("; or put"),
            "{msg}"
        );
        let msg = validate(Kind::Screw, 7.0, 1.0, 20.0).unwrap_err();
        assert!(
            msg.contains("at least 1.11 mm (engagement 0.103 mm"),
            "{msg}"
        );
        assert!(
            msg.contains("bought M7 x 1 screw") && msg.contains("(engagement 0.380 mm)"),
            "{msg}"
        );
        assert!(validate(Kind::Screw, 7.0, 1.11, 20.0).is_ok());
        // every ISO coarse pitch engages a bought screw; the printed one (from M6) all but M7
        for &(d, c) in &ISO_COARSE {
            assert!(
                engagement(Mate::Bought, d, c) >= MIN_ENGAGEMENT,
                "M{d} x {c}"
            );
            if d >= MIN_SCREW {
                let printed = engagement(Mate::Printed, d, c) >= MIN_ENGAGEMENT;
                assert_eq!(printed, d != 7.0, "M{d} x {c}");
            }
            assert_eq!(crate::norms::coarse_pitch_mm(d).unwrap_or(c), c, "M{d}");
        }
    }

    // Value: protects=every pitch an E0499 engagement message suggests engages the screw it
    // is suggested for (within a quarter of the diameter); fails_when=the suggestion is the
    // ISO coarse pitch regardless (M7 x 1 for the printed screw) or the finest pitch rounded
    // down; why_new=the old message suggested a printed-screw pitch for a hole; seam=none;
    // no_claim=that the suggested pitch is sold (only the ISO coarse one is).
    #[test]
    fn every_suggested_pitch_engages() {
        for i in 0..=120 {
            let d = MIN_HOLE + 0.5 * f64::from(i);
            for mate in [Mate::Printed, Mate::Bought] {
                if mate == Mate::Printed && d < MIN_SCREW {
                    continue;
                }
                let Some((p, coarse)) = engaging_pitch(mate, d) else {
                    panic!("{mate:?} M{d}: nothing engages");
                };
                assert!(p <= d / 4.0, "{mate:?} M{d}: {p}");
                assert!(
                    engagement(mate, d, p) >= MIN_ENGAGEMENT,
                    "{mate:?} M{d} x {p}"
                );
                assert_eq!(
                    coarse,
                    iso_coarse_pitch(d) == Some(p),
                    "{mate:?} M{d} x {p}"
                );
                if !coarse {
                    // the finest such pitch to 0.01 mm
                    assert!(
                        engagement(mate, d, p - 0.01) < MIN_ENGAGEMENT,
                        "{mate:?} M{d} x {p}"
                    );
                }
            }
        }
    }

    // Value: protects=the pair `screw(hole, thread)` joins is judged with the PRINTED crest,
    // naming both features; fails_when=the pair is judged like a lone hole (bought crest), so
    // a printed M7 x 1 screw in its printed hole would pass; why_new=the hole alone now takes
    // the bought crest; seam=none; no_claim=reachable from source while the screw keeps its
    // own check (defence in depth).
    #[test]
    fn a_printed_pair_is_judged_with_the_printed_crest() {
        assert!(validate(Kind::Hole, 7.0, 1.0, 20.0).is_ok());
        let msg = validate_pair(7.0, 1.0).unwrap_err();
        assert!(
            msg.starts_with("`screw`:")
                && msg.contains("`printed_thread`")
                && msg.contains("`printed_thread_hole`")
                && msg.contains("does not engage")
                && msg.contains("0.030")
                && msg.contains("at least 1.11 mm"),
            "{msg}"
        );
        for (d, p) in [(6.0, 1.0), (7.0, 1.11), (8.0, 1.25), (12.0, 1.75)] {
            assert!(validate_pair(d, p).is_ok(), "M{d} x {p}");
        }
    }

    // Value: protects=a printed hole shallower than its own entry chamfer is E0499 (the cone
    // would cut past the flat bottom); fails_when=validate lets any positive depth through;
    // why_new=no test bounded the hole depth from below; seam=none; no_claim=the screw side.
    #[test]
    fn a_hole_shallower_than_its_entry_chamfer_is_refused() {
        let r = radii(Kind::Hole, 6.0, 1.0);
        assert!((r.major - r.bottom - 0.664).abs() < 5e-4, "{r:?}");
        assert!(validate(Kind::Hole, 6.0, 1.0, 0.6).is_err());
        assert!(validate(Kind::Hole, 6.0, 1.0, 0.665).is_ok());
        let msg = validate(Kind::Hole, 6.0, 1.0, 0.5).unwrap_err();
        assert!(
            msg.contains("entry chamfer") && msg.contains("at least 0.665 mm"),
            "{msg}"
        );
        // a short screw is still judged by its own tip-chamfer rule only
        assert!(validate(Kind::Screw, 6.0, 1.0, 0.6).is_err());
    }

    const SIZES: [(f64, f64); 6] = [
        (5.0, 0.8),
        (6.0, 1.0),
        (8.0, 1.25),
        (10.0, 1.5),
        (12.0, 1.75),
        (16.0, 2.0),
    ];

    // Value: protects=every existing design builds the same thread bit for bit when the 4th
    // argument is absent or 0 mm (radii, engagement and validation of the tested thread);
    // fails_when=a zero clearance adds a rounding (e.g. `x + 0.0 * f` with a NaN factor, a
    // re-derived scale) or changes a message; why_new=the clearance argument is new;
    // seam=none; no_claim=the IR records (eval) — the golden snapshots pin those.
    #[test]
    fn a_zero_clearance_is_the_tested_thread() {
        for (d, p) in SIZES {
            for kind in [Kind::Screw, Kind::Hole] {
                assert_eq!(radial_shift(kind, d, 0.0).to_bits(), 0.0f64.to_bits());
                assert_eq!(
                    radii_with(kind, d, p, 0.0),
                    radii(kind, d, p),
                    "M{d} {kind:?}"
                );
                for len in [0.6, 6.0, 20.0] {
                    assert_eq!(
                        validate_with(kind, d, p, len, 0.0),
                        validate(kind, d, p, len),
                        "M{d} {kind:?} {len}"
                    );
                }
            }
            for mate in [Mate::Printed, Mate::Bought] {
                assert_eq!(
                    engagement_with(mate, d, p, 0.0, 0.0).to_bits(),
                    engagement(mate, d, p).to_bits(),
                    "M{d} {mate:?}"
                );
            }
            assert_eq!(validate_pair_with(d, p, 0.0, 0.0), validate_pair(d, p));
        }
        // a fine pitch keeps its old message (no clearance wording)
        let msg = validate_with(Kind::Screw, 6.0, 0.75, 20.0, 0.0).unwrap_err();
        assert!(!msg.contains("clearance"), "{msg}");
    }

    // Value: protects=the clearance's meaning: each piece's FLANK (the outline the groove is
    // swept with) moves exactly `c` along its normal, away from the partner (screw thinner,
    // hole wider for c > 0), the groove's shape unchanged; fails_when=the shift is applied
    // as `2 c` regardless of the radial scale (the M6 screw's flank would move 0.54 c), with
    // the wrong sign, or only to the major radius; why_new=the clearance argument is new;
    // seam=none; no_claim=the measured flank gap of a built pair (`datum inspect --thread`).
    #[test]
    fn a_clearance_moves_the_flank_by_its_value_along_its_normal() {
        for (d, p) in SIZES {
            for kind in [Kind::Screw, Kind::Hole] {
                let r0 = radii(kind, d, p);
                let o0 = groove_outline(&r0, p);
                // the flank in absolute (radius, axial) coordinates: from the tangent point on
                let (xa, ya) = o0[ARC_SEGMENTS];
                let (xb, yb) = o0[ARC_SEGMENTS + 1];
                let (a, b) = ((xa + r0.bottom, ya), (xb + r0.bottom, yb));
                let len = ((b.0 - a.0).powi(2) + (b.1 - a.1).powi(2)).sqrt();
                // unit normal pointing into the groove (toward smaller radius / the axis side
                // of the flank): for the screw the groove is empty space, for the hole
                // cutter the groove is the hole's ridge
                let n = (-(b.1 - a.1) / len, (b.0 - a.0) / len);
                for c in [-0.1, -0.05, 0.02, 0.05, 0.1] {
                    let r = radii_with(kind, d, p, c);
                    assert_eq!(r.scale, r0.scale);
                    let o = groove_outline(&r, p);
                    assert!(
                        o.iter()
                            .zip(&o0)
                            .all(|(a, b)| (a.0 - b.0).abs() < 1e-12 && (a.1 - b.1).abs() < 1e-12),
                        "M{d} {kind:?} {c}: the groove's shape changed"
                    );
                    let s = r.bottom - r0.bottom;
                    assert!(
                        (r.major - r0.major - s).abs() < 1e-12
                            && (r.tangent - r0.tangent - s).abs() < 1e-12,
                        "{r:?}"
                    );
                    // the shifted flank's distance from the tested one, signed along n
                    let q = (o[ARC_SEGMENTS].0 + r.bottom, o[ARC_SEGMENTS].1);
                    let dist = (q.0 - a.0) * n.0 + (q.1 - a.1) * n.1;
                    assert!(
                        (dist.abs() - c.abs()).abs() < 1e-12,
                        "M{d} {kind:?} {c}: the flank moved {dist}"
                    );
                    // looser: the screw shrinks, the hole grows
                    let grows = r.major > r0.major;
                    assert_eq!(
                        grows,
                        (kind == Kind::Hole) == (c > 0.0),
                        "M{d} {kind:?} {c}"
                    );
                }
            }
        }
        // about 2 c radially: the plain ISO flank exactly, the radially scaled ones near it
        assert!((radial_shift(Kind::Screw, 8.0, 0.1) + 0.2).abs() < 1e-12);
        assert!((radial_shift(Kind::Screw, 6.0, 0.1) + 0.18520).abs() < 1e-5);
        assert!((radial_shift(Kind::Hole, 6.0, 0.1) - 0.21257).abs() < 1e-5);
    }

    // Value: protects=a clearance is bounded (a quarter pitch) and judged by the engagement
    // rule on the SHIFTED radii — alone against the tested partner, in `screw()` with both —
    // and the message names the largest clearance that still engages; fails_when=the rule
    // keeps judging the tested radii (a looser M6 screw with no engagement accepted), the
    // pair check ignores the hole's clearance, or the bound is missing (a 1 mm typo builds);
    // why_new=the clearance argument is new; seam=none; no_claim=that 0.1 mm holds a load.
    #[test]
    fn a_clearance_is_bounded_and_judged_by_the_engagement_rule() {
        // the bound
        for (kind, c, ok) in [
            (Kind::Hole, 0.26, false),
            (Kind::Hole, -0.26, false),
            (Kind::Screw, -0.25, true),
            (Kind::Hole, -0.25, true),
        ] {
            let r = validate_with(kind, 6.0, 1.0, 10.0, c);
            assert_eq!(r.is_ok(), ok, "{kind:?} {c}: {r:?}");
            if !ok {
                assert!(r.unwrap_err().contains("a quarter of the 1 mm pitch"));
            }
        }
        assert!(validate_with(Kind::Screw, 6.0, 1.0, 10.0, f64::NAN).is_err());
        // the printed M6 screw engages the tested hole by 0.115 mm: it can hardly be looser
        assert!(validate_with(Kind::Screw, 6.0, 1.0, 10.0, 0.008).is_ok());
        let msg = validate_with(Kind::Screw, 6.0, 1.0, 10.0, 0.05).unwrap_err();
        assert!(
            msg.contains("screw (clearance 0.05 mm) in its printed hole does not engage")
                && msg.contains("engages by 0.115 mm")
                && msg.contains("a clearance of at most 0.008 mm"),
            "{msg}"
        );
        // a hole alone is judged with a bought screw (0.415 mm at M6)
        assert!(validate_with(Kind::Hole, 6.0, 1.0, 10.0, 0.1).is_ok());
        let msg = validate_with(Kind::Hole, 6.0, 1.0, 10.0, 0.15).unwrap_err();
        assert!(msg.contains("a clearance of at most 0.148 mm"), "{msg}");
        assert!(validate_with(Kind::Hole, 6.0, 1.0, 10.0, 0.148).is_ok());
        // tighter always engages more
        for (d, p) in SIZES.into_iter().skip(1) {
            for c in [-0.05, -0.1] {
                assert!(
                    validate_with(Kind::Screw, d, p, 20.0, c).is_ok(),
                    "M{d} {c}"
                );
                assert!(validate_with(Kind::Hole, d, p, 20.0, c).is_ok(), "M{d} {c}");
                assert!(validate_pair_with(d, p, c, c).is_ok(), "M{d} {c}");
            }
        }
        // the pair: a looser hole leaves the tested printed screw without engagement
        let e = engagement_with(Mate::Printed, 6.0, 1.0, 0.0, 0.05);
        assert!((e - (0.1153 - 0.1063)).abs() < 2e-4, "{e}");
        let msg = validate_pair_with(6.0, 1.0, 0.0, 0.05).unwrap_err();
        assert!(
            msg.contains("hole (`printed_thread_hole`, clearance 0.05 mm)")
                && msg.contains("give the hole a clearance of at most 0.007 mm"),
            "{msg}"
        );
        // … a tighter screw makes up for it
        assert!(validate_pair_with(6.0, 1.0, -0.05, 0.05).is_ok());
        let msg = validate_pair_with(6.0, 1.0, -0.1, 0.1).unwrap_err();
        assert!(msg.contains("make the pair tighter"), "{msg}");
    }

    // Value: protects=the ISO basis is the plain ISO 68-1 thread: the screw at scale 1 (crest
    // d, root d3), the hole flat on D1 = d - 1.0825 P, and a pair of clearance 0 shares its
    // flank lines exactly (zero flank gap), a clearance moving each flank c along its normal
    // (2 c radially); fails_when=the ISO hole keeps the pretuned scale or its root arc, or the
    // shift uses the pretuned scale; why_new=the ISO basis is new; seam=none; no_claim=the
    // measured gap of a kernel-built pair (`datum inspect --thread`, the CLI test).
    #[test]
    fn the_iso_basis_is_the_basic_thread_with_no_flank_gap() {
        for (d, p) in SIZES {
            let h = H_PER_P * p;
            let s = radii_of(Kind::Screw, Basis::Iso, d, p);
            let n = radii_of(Kind::Hole, Basis::Iso, d, p);
            assert_eq!((s.scale, n.scale), (1.0, 1.0));
            assert!((s.major - d / 2.0).abs() < 1e-12 && (n.major - d / 2.0).abs() < 1e-12);
            assert!(
                (2.0 * s.bottom - (d - 1.226_869 * p)).abs() < 1e-5,
                "M{d}: {s:?}"
            );
            assert!(!s.flat && n.flat);
            assert!(
                (2.0 * n.bottom - (d - 1.082_532 * p)).abs() < 1e-5,
                "M{d}: {n:?}"
            );
            assert_eq!(n.bottom, n.tangent);
            assert!((n.tangent - (d / 2.0 - 5.0 * h / 8.0)).abs() < 1e-12);
            // both flanks: from the tangent point (r = D1/2, y = p/8) at 30° to the radial
            let flank = |r: &Radii| {
                let o = groove_outline(r, p);
                let k = if r.flat { 1 } else { ARC_SEGMENTS };
                let (a, b) = (o[k], o[k + 1]);
                ((a.0 + r.bottom, a.1), (b.1 - a.1) / (b.0 - a.0))
            };
            let ((rs, ys), ks) = flank(&s);
            let ((rn, yn), kn) = flank(&n);
            assert!((rs - rn).abs() < 1e-12 && (ys - yn).abs() < 1e-12, "M{d}");
            assert!((ks - kn).abs() < 1e-12 && (ks - (30f64).to_radians().tan()).abs() < 1e-12);
            // the flat bottom of the hole runs between the two tangent points
            let o = groove_outline(&n, p);
            assert_eq!((o[0].0, o[1].0), (0.0, 0.0));
            assert!((o[0].1 + p / 8.0).abs() < 1e-12 && (o[1].1 - p / 8.0).abs() < 1e-12);
            // a clearance: 2 c radially, each piece away from the other
            assert!((radial_shift_of(Kind::Screw, Basis::Iso, d, 0.05) + 0.1).abs() < 1e-12);
            assert!((radial_shift_of(Kind::Hole, Basis::Iso, d, 0.05) - 0.1).abs() < 1e-12);
            // the engagement of the pair is 5/8 H, the pretuned pair's is less
            let e = engagement_of(Mate::Printed, d, p, (Basis::Iso, 0.0), (Basis::Iso, 0.0));
            assert!((e - 5.0 * h / 8.0).abs() < 1e-12, "M{d}: {e}");
        }
        // the pretuned thread is unchanged by the new code path
        assert_eq!(
            radii_of(Kind::Hole, Basis::Pretuned, 6.0, 1.0),
            radii(Kind::Hole, 6.0, 1.0)
        );
    }

    // Value: protects=the ISO basis keeps the builders' rules (sizes, |c| <= P/4, engagement)
    // with its own wording, and accepts the values a printer measured on it; fails_when=an ISO
    // clearance is judged against the pretuned radii or the bound is dropped; why_new=new;
    // seam=none; no_claim=what clearance a printer needs.
    #[test]
    fn the_iso_basis_keeps_the_builders_rules() {
        assert!(validate_of(Kind::Screw, Basis::Iso, 6.0, 1.0, 10.0, 0.0).is_ok());
        assert!(validate_of(Kind::Hole, Basis::Iso, 6.0, 1.0, 10.0, 0.15).is_ok());
        let e = validate_of(Kind::Screw, Basis::Iso, 6.0, 1.0, 10.0, 0.26).unwrap_err();
        assert!(
            e.starts_with("`printed_thread_iso`") && e.contains("ISO 68-1 basic thread"),
            "{e}"
        );
        assert!(validate_of(Kind::Screw, Basis::Iso, 5.0, 0.8, 10.0, 0.0).is_err());
        // a very loose ISO pair stops engaging, the message names the clearance that does
        let e = validate_pair_of(6.0, 1.0, (Basis::Iso, 0.25), (Basis::Iso, 0.25)).unwrap_err();
        assert!(
            e.contains("printed_thread_iso") && e.contains("with clearance 0"),
            "{e}"
        );
        assert!(validate_pair_of(6.0, 1.0, (Basis::Iso, 0.1), (Basis::Iso, 0.1)).is_ok());
    }

    /// A design holding the one thread `build_of` records.
    fn one_thread(kind: Kind, basis: Basis, d: f64, p: f64, len: f64, c: f64) -> Design {
        let mut design = Design::default();
        // something before it, so its ids do not start at 0
        geom_stub::datum_z(&mut design, Span::new(0, 0));
        let id = build_of(&mut design, kind, basis, d, p, len, c, Span::new(0, 0));
        design.threads.push(crate::ir::ThreadFeature {
            kind: match kind {
                Kind::Screw => crate::ir::ThreadKind::Screw,
                Kind::Hole => crate::ir::ThreadKind::Hole,
            },
            d,
            pitch: p,
            length: len,
            clearance: c,
            basis,
            shape: id,
            span: Span::new(0, 0),
        });
        design
    }

    // Value: protects=the STEP export view rewrites a printed thread IN PLACE into exactly the
    // IR the ISO thread of clearance 0 builds (every id kept), leaves a thread that already is
    // that geometry alone, and the plain view is the cylinder / D1 bore; fails_when=the two
    // bases record different node sequences, the profile / path offsets are wrong, or a
    // pretuned M8 screw is rewritten (its STEP would change); why_new=the ISO export is new;
    // seam=the CLI's STEP writers; no_claim=the kernel's build of it (the CLI test).
    #[test]
    fn the_export_view_rewrites_a_thread_into_the_iso_one() {
        for kind in [Kind::Screw, Kind::Hole] {
            for (d, p, c) in [(6.0, 1.0, -0.1), (12.0, 1.75, 0.05), (8.0, 1.25, 0.0)] {
                let printed = one_thread(kind, Basis::Pretuned, d, p, 12.0, c);
                let iso = one_thread(kind, Basis::Iso, d, p, 12.0, 0.0);
                let view = iso_export_view(&printed).expect("a builder's thread");
                if kind == Kind::Screw && d >= ISO_SCREW_FROM && c == 0.0 {
                    assert!(view.is_none(), "the pretuned M{d} screw is the ISO one");
                    continue;
                }
                let view = view.expect("rewritten");
                assert_eq!(view.design.shapes, iso.shapes, "{kind:?} M{d}");
                assert_eq!(view.design.profiles, iso.profiles, "{kind:?} M{d}");
                assert_eq!(view.design.paths, iso.paths, "{kind:?} M{d}");
                assert!(view.changes(printed.threads[0].shape));
                assert!(!view.changes(ShapeId(0)));
            }
            // the plain view: the root is the cylinder (screw) / the translated D1 bore (hole)
            let printed = one_thread(kind, Basis::Pretuned, 6.0, 1.0, 10.0, 0.0);
            let plain = plain_view(&printed);
            let root = &plain.shapes[printed.threads[0].shape.0];
            match (kind, &root.kind) {
                (Kind::Screw, crate::ir::ShapeKind::Cylinder { diameter, height }) => {
                    assert_eq!((diameter.value, height.value), (6.0, 10.0));
                }
                (Kind::Hole, crate::ir::ShapeKind::Translate { dz, .. }) => {
                    assert_eq!(dz.value, -1.0);
                    let crate::ir::ShapeKind::Cylinder { diameter, height } =
                        plain.shapes[root.inputs[0].0].kind
                    else {
                        panic!("{:?}", plain.shapes[root.inputs[0].0]);
                    };
                    assert!((diameter.value - (6.0 - 1.082_532)).abs() < 1e-5);
                    assert_eq!(height.value, 11.0);
                }
                other => panic!("{other:?}"),
            }
        }
        // a construction that is not the builder's is refused, never written half-ISO
        let mut broken = one_thread(Kind::Screw, Basis::Pretuned, 6.0, 1.0, 10.0, 0.0);
        broken.shapes[broken.threads[0].shape.0].inputs.clear();
        assert!(iso_export_view(&broken).is_err());
    }
}
