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
//! E0499 with the ISO coarse pitch. A hole shallower than its own entry chamfer is E0499 too.
//!
//! Flank gap (the smallest distance between screw and hole in the axial section, the screw
//! centred; measured with `datum inspect --thread`): 0.24 mm for the printed M6 screw (the
//! tested set: 0.24), 0.10 mm for an ISO screw in the M5 / M6 holes, 0.13 mm at M8 (its
//! tested, tighter cutter: 0.10), 0.16 mm at M10, 0.18 mm at M12 and 0.24 mm at M16. Both
//! builders are for FDM only: a design whose process is not `fdm` gets E0499.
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

/// The radii of `kind` for nominal diameter `d` and pitch `p` (mm).
pub fn radii(kind: Kind, d: f64, p: f64) -> Radii {
    let k = match kind {
        Kind::Screw => screw_scale(d),
        Kind::Hole => hole_scale(d),
    };
    let h = H_PER_P * p;
    Radii {
        scale: k,
        major: k * d / 2.0,
        tangent: k * (d / 2.0 - 5.0 * h / 8.0),
        bottom: k * (d / 2.0 - 17.0 * h / 24.0),
    }
}

/// The least radial ENGAGEMENT (mm) a printed pair must have: the screw crest reaching at
/// least this far past the printed hole's minor bore.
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

/// The radius (mm) of the screw crest that goes into a printed `d` thread: the printed
/// screw ([`screw_scale`]) from [`MIN_SCREW`] on, below it a bought ISO screw (`d / 2`).
pub fn screw_crest(d: f64) -> f64 {
    if d >= MIN_SCREW {
        screw_scale(d) * d / 2.0
    } else {
        d / 2.0
    }
}

/// The radial ENGAGEMENT (mm) of a printed `d` x `p` pair: the screw crest ([`screw_crest`])
/// minus the printed hole's minor bore (`radii(Kind::Hole, d, p).bottom`). The hole cutter
/// scales the WHOLE radius, so at a fine pitch the bore grows past the crest (negative: the
/// threads never touch).
pub fn engagement(d: f64, p: f64) -> f64 {
    screw_crest(d) - radii(Kind::Hole, d, p).bottom
}

/// The finest pitch (mm) with [`MIN_ENGAGEMENT`] at nominal diameter `d`: [`engagement`] is
/// linear in the pitch (the hole's bore falls by `scale * 17/24 * H` per unit pitch).
fn min_engaging_pitch(d: f64) -> f64 {
    let k = hole_scale(d);
    (MIN_ENGAGEMENT - screw_crest(d) + k * d / 2.0) / (k * 17.0 * H_PER_P / 24.0)
}

/// Check the three arguments (mm). `Err` carries the E0499 message.
pub fn validate(kind: Kind, d: f64, p: f64, len: f64) -> Result<(), String> {
    let name = kind.builtin();
    let what = match kind {
        Kind::Screw => "length",
        Kind::Hole => "depth",
    };
    if !(d.is_finite() && p.is_finite() && len.is_finite()) {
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
    // The hole cutter scales the WHOLE radius, so a fine pitch opens the hole's minor bore
    // past the screw crest: both builders refuse a pair whose threads would not engage (the
    // same `d` x `p` is what `screw(hole, thread)` pairs, E0771).
    let e = engagement(d, p);
    if e < MIN_ENGAGEMENT {
        let up = |v: f64, k: f64| (v * k).ceil() / k;
        let fix = match iso_coarse_pitch(d) {
            Some(c) if c <= d / 4.0 && engagement(d, c) >= MIN_ENGAGEMENT => format!(
                "use the ISO coarse pitch, M{d} x {c} (engagement {:.3} mm)",
                engagement(d, c)
            ),
            _ if min_engaging_pitch(d) <= d / 4.0 => format!(
                "use a pitch of at least {} mm (the ISO coarse pitch of this size does not \
                 engage either)",
                up(min_engaging_pitch(d), 100.0)
            ),
            _ => "no pitch up to a quarter of the diameter engages: use another diameter"
                .to_string(),
        };
        let screw = if d >= MIN_SCREW { "printed screw's" } else { "bought ISO screw's" };
        return Err(format!(
            "`{name}`: a printed M{d} x {p} pair does not engage: the {screw} crest (Ø{:.3} mm) \
             reaches {e:.3} mm past the hole's minor bore (Ø{:.3} mm), at least \
             {MIN_ENGAGEMENT} mm is needed (the hole cutter scales the whole radius, so a fine \
             pitch opens its bore past the crest); {fix}",
            2.0 * screw_crest(d),
            2.0 * radii(Kind::Hole, d, p).bottom
        ));
    }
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

/// Record the IR of a printed thread. `d`, `p`, `len` in mm, already [`validate`]d.
pub fn build(design: &mut Design, kind: Kind, d: f64, p: f64, len: f64, span: Span) -> ShapeId {
    let r = radii(kind, d, p);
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

    // Value: protects=a printed pair whose hole bore opens past the screw crest (fine pitch)
    // is E0499, the tested sets still pass; fails_when=validate checks only too-coarse
    // pitches (M6 x 0.75 passed); why_new=no test bounded the fine side; seam=none;
    // no_claim=that 0.1 mm holds a load (the tested sets are the evidence).
    #[test]
    fn a_pair_whose_threads_do_not_engage_is_refused() {
        // (d, pitch, radial engagement mm, passes): crest minus the hole's minor bore
        for (d, p, want, ok) in [
            (5.0, 0.8, 0.290, true), // a bought ISO M5 screw in the tested M5 hole
            (6.0, 1.0, 0.115, true), // the tested printed M6 set
            (8.0, 1.0, 0.346, true),
            (8.0, 1.25, 0.511, true),
            (10.0, 1.5, 0.614, true),
            (12.0, 1.75, 0.729, true),
            (6.0, 0.75, -0.051, false),
            (7.0, 1.0, 0.030, false), // the 0.9 screw: M7 coarse does not engage
            (16.0, 1.0, 0.096, false),
            (20.0, 1.0, -0.044, false),
            (30.0, 1.5, -0.065, false),
        ] {
            let e = engagement(d, p);
            assert!((e - want).abs() < 5e-4, "M{d} x {p}: {e}");
            for kind in [Kind::Screw, Kind::Hole] {
                if kind == Kind::Screw && d < MIN_SCREW {
                    continue;
                }
                let r = validate(kind, d, p, 20.0);
                assert_eq!(r.is_ok(), ok, "{kind:?} M{d} x {p}: {r:?}");
                if let Err(msg) = r {
                    assert!(msg.contains("does not engage") && msg.contains(&format!("{e:.3}")), "{msg}");
                }
            }
        }
        // the message suggests the ISO coarse pitch when it engages, else the finest one that does
        let msg = validate(Kind::Screw, 6.0, 0.75, 20.0).unwrap_err();
        assert!(msg.contains("ISO coarse pitch, M6 x 1 (engagement 0.115 mm)"), "{msg}");
        let msg = validate(Kind::Hole, 30.0, 1.5, 20.0).unwrap_err();
        assert!(msg.contains("M30 x 3.5"), "{msg}");
        let msg = validate(Kind::Screw, 7.0, 1.0, 20.0).unwrap_err();
        assert!(msg.contains("at least 1.11 mm"), "{msg}");
        assert!(validate(Kind::Screw, 7.0, 1.11, 20.0).is_ok());
        // every ISO coarse pitch this table suggests engages, except M7 (said so above)
        for &(d, c) in &ISO_COARSE {
            assert_eq!(engagement(d, c) >= MIN_ENGAGEMENT, d != 7.0, "M{d} x {c}");
            assert_eq!(crate::norms::coarse_pitch_mm(d).unwrap_or(c), c, "M{d}");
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
        assert!(msg.contains("entry chamfer") && msg.contains("at least 0.665 mm"), "{msg}");
        // a short screw is still judged by its own tip-chamfer rule only
        assert!(validate(Kind::Screw, 6.0, 1.0, 0.6).is_err());
    }
}
