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
    /// Bottom of the root arc (`d3 / 2`, scaled): the groove's deepest point.
    pub bottom: f64,
}

/// The radial scale of `kind` at nominal diameter `d` (mm): [`screw_scale`] / [`hole_scale`].
fn scale(kind: Kind, d: f64) -> f64 {
    match kind {
        Kind::Screw => screw_scale(d),
        Kind::Hole => hole_scale(d),
    }
}

/// The radii of `kind` for nominal diameter `d` and pitch `p` (mm): the tested thread.
pub fn radii(kind: Kind, d: f64, p: f64) -> Radii {
    let k = scale(kind, d);
    let h = H_PER_P * p;
    Radii {
        scale: k,
        major: k * d / 2.0,
        tangent: k * (d / 2.0 - 5.0 * h / 8.0),
        bottom: k * (d / 2.0 - 17.0 * h / 24.0),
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
    if clearance == 0.0 {
        return 0.0;
    }
    let rise = (30f64).to_radians().tan() / scale(kind, d);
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
    let r = radii(kind, d, p);
    if clearance == 0.0 {
        return r;
    }
    let s = radial_shift(kind, d, clearance);
    Radii {
        major: r.major + s,
        tangent: r.tangent + s,
        bottom: r.bottom + s,
        ..r
    }
}

/// The radii of a recorded thread feature (its kind, size and clearance).
pub fn feature_radii(t: &crate::ir::ThreadFeature) -> Radii {
    let kind = match t.kind {
        crate::ir::ThreadKind::Screw => Kind::Screw,
        crate::ir::ThreadKind::Hole => Kind::Hole,
    };
    radii_with(kind, t.d, t.pitch, t.clearance)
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
    let crest = match mate {
        Mate::Printed => mate.crest(d) + radial_shift(Kind::Screw, d, screw_c),
        Mate::Bought => mate.crest(d),
    };
    crest - radii_with(Kind::Hole, d, p, hole_c).bottom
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

/// `Err` (the E0499 message, opened by `what`) when screw `mate` (clearance `screw_c`) engages
/// a printed `d` x `p` hole (clearance `hole_c`) by less than [`MIN_ENGAGEMENT`]. The message
/// names the engagement and suggests only pitches that engage — for the printed screw also a
/// bought ISO coarse screw where one does; when only the clearances keep the threads apart,
/// the clearance that still engages.
fn check_engagement(
    mate: Mate,
    d: f64,
    p: f64,
    screw_c: f64,
    hole_c: f64,
    what: &str,
) -> Result<(), String> {
    let e = engagement_with(mate, d, p, screw_c, hole_c);
    if e >= MIN_ENGAGEMENT {
        return Ok(());
    }
    let crest = 2.0
        * match mate {
            Mate::Printed => mate.crest(d) + radial_shift(Kind::Screw, d, screw_c),
            Mate::Bought => mate.crest(d),
        };
    let bore = 2.0 * radii_with(Kind::Hole, d, p, hole_c).bottom;
    let e0 = engagement(mate, d, p);
    if e0 >= MIN_ENGAGEMENT {
        // The tested thread engages: the clearance alone opened it. The engagement falls
        // linearly with each clearance (by its radial shift).
        let per_screw = match mate {
            Mate::Printed => -radial_shift(Kind::Screw, d, 1.0),
            Mate::Bought => 0.0,
        };
        let per_hole = radial_shift(Kind::Hole, d, 1.0);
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
        return Err(format!(
            "{what} does not engage: its crest (Ø{crest:.3} mm) reaches {e:.3} mm past the \
             hole's minor bore (Ø{bore:.3} mm), at least {MIN_ENGAGEMENT} mm is needed (a \
             positive clearance shifts the profile radially: the crest and the minor bore move \
             apart); with the tested clearances it engages by {e0:.3} mm: {fix}"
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
        (Mate::Printed, Some((c, true))) if Mate::Bought.crest(d) > mate.crest(d) => format!(
            "; or put a bought M{d} x {c} screw into a `printed_thread_hole({d}mm, {c}mm, …)` \
             (engagement {:.3} mm)",
            engagement(Mate::Bought, d, c)
        ),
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
    check_engagement(
        Mate::Printed,
        d,
        p,
        screw_c,
        hole_c,
        &format!(
            "`screw`: the printed M{d} x {p} screw (`printed_thread`{}) in the printed M{d} x {p} \
             hole (`printed_thread_hole`{})",
            clearance_note(screw_c),
            clearance_note(hole_c)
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
    let name = kind.builtin();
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
                "`printed_thread`: a {d} mm screw is too small to print (the smallest printable \
                 screw is M6); use a bought screw in a `printed_thread_hole`"
            ))
        }
        Kind::Hole if d < MIN_HOLE => {
            return Err(format!(
                "`printed_thread_hole`: no tested printed thread below M5 (got {d} mm)"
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
        return Err(format!(
            "`{name}`: a clearance of {clearance} mm is more than a quarter of the {p} mm pitch \
             (at most ±{} mm): the clearance changes the flank gap against the tested thread \
             (0.24 mm for the printed M6 pair), by a few hundredths of a millimetre",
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
            clearance,
            0.0,
            &format!(
                "`printed_thread`: a printed M{d} x {p} screw{} in its printed hole",
                with_clearance(clearance)
            ),
        )?,
        Kind::Hole => check_engagement(
            Mate::Bought,
            d,
            p,
            0.0,
            clearance,
            &format!(
                "`printed_thread_hole`: a bought ISO M{d} x {p} screw in this printed hole{}",
                with_clearance(clearance)
            ),
        )?,
    }
    // The clearance shifts all radii alike: the chamfers below keep their depth.
    let r = radii(kind, d, p);
    // The hole's 45 deg entry chamfer runs from its major radius at the entry down to its
    // minor bore `r.major - r.bottom` deep: a shallower hole would be cut deeper than asked.
    let chamfer = r.major - r.bottom;
    if kind == Kind::Hole && len < chamfer {
        return Err(format!(
            "`printed_thread_hole`: a depth of {len} mm is shallower than the {chamfer:.3} mm its \
             45 deg entry chamfer reaches for a {d} x {p} thread (the chamfer would cut deeper \
             than asked); give a depth of at least {} mm",
            (chamfer * 1000.0).ceil() / 1000.0
        ));
    }
    if kind == Kind::Screw && len < (r.major - r.bottom) + 0.1 * p + 1.0 {
        return Err(format!(
            "`printed_thread`: a length of {len} mm is too short for a {d} x {p} thread (its \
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
    // the arc: centre (rad, 0) before the radial scale, from -120 deg through 180 deg
    // (the bottom) to +120 deg, i.e. from (rad/2, -p/8) to (rad/2, +p/8)
    for i in 0..=ARC_SEGMENTS {
        let phi = (240.0 - 120.0 * i as f64 / ARC_SEGMENTS as f64).to_radians();
        pts.push((r.scale * rad * (1.0 + phi.cos()), rad * phi.sin()));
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
    let r = radii_with(kind, d, p, clearance);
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
}
