//! Build-time INSERTION-CHANNEL verification — the "verified, not hoped" teeth.
//!
//! `insertion_channel` carves a clearance channel into a base = `cut(base,
//! sweep(offset(seated_insert)))` (see [`crate::geom`]'s `channel_build`). BY
//! CONSTRUCTION the carved body clears the swept insert. But construction is not proof:
//! a kernel offset/copy-fusion quirk, a degenerate sweep, or a mis-seated insert can all
//! leave the REAL built body fouling the insert. So — exactly like the M12 pocket fit
//! obligations and the M4 assembly checks — this module VERIFIES the carved channel
//! against the geometry the lowering actually produced, rather than trusting the recipe.
//!
//! ## What is verified, per channel node
//!
//! For every [`crate::ir::ShapeKind::InsertionChannel`] node, [`check_channels`]
//! rebuilds its [`crate::geom::ChannelBuild`] (the carved body, the seated insert, the
//! insertion axis `d`, and the retraction) via [`crate::geom::build_channel`] — the SAME
//! `channel_build` derivation the lowering uses, so the verified geometry is exactly the
//! geometry carved (no second, drift-prone copy of the seat/axis math). Then two
//! measurements decide a [`Status`]:
//!
//!  - PATH — [`crate::insertion::straight_path_is_clear`] sweeps the seated insert along
//!    the entry-face normal from the retracted start down to the seat against the carved
//!    body. The insert must NOT foul the carved channel anywhere on its approach (a
//!    too-tight or mis-swept channel is caught here). The sweep is the same bounded-step
//!    primitive the insertion-order check uses, so a non-prismatic foul between two
//!    coarse samples is not stepped over.
//!  - SEAT — [`crate::geom::GeometryBackend::common_volume`] of the carved body and the
//!    seated insert in their final poses must be ~0 (≤ the
//!    [`crate::assembly_collision::PRESS_FIT_ALLOWANCE`], the same press-fit fuzz the
//!    other checks tolerate, within the [`crate::discharge::NEAR_BOUNDARY_EPSILON`]
//!    determinism band). A confident overlap means the carved channel still occupies the
//!    insert's seat (a mis-seated insert / a failed cut) — a FAIL.
//!
//! ## The Pass / Fail / Indeterminate lattice (no false "fits")
//!
//! Combined on the [`Status`] lattice, the conservative direction is the SAFE one:
//!
//!  - FAIL — the path OR the seat is a confident `Fail` (a real foul; the channel does
//!    not clear the insert);
//!  - INDETERMINATE — no confident foul, but the path OR the seat could not be confidently
//!    measured (a near-boundary value, or a BACKEND ERROR — the dependency-free
//!    [`crate::geom::StubBackend`] has no kernel, so the carve cannot even be built). An
//!    unmeasured carve is NEVER a silent pass;
//!  - PASS — the path is clear AND the seat is ~0, both confidently.
//!
//! With no OCCT every channel is Indeterminate (the build fails / the measurements error),
//! never a silent Pass — `datum-core` proves the logic with no kernel, and the real-kernel
//! channel tests live in `datum-occt`.
//!
//! ## An insert is a CARVING REFERENCE, not an assembled part
//!
//! The insert an `insertion_channel` carves a clearance for is a CARVING REFERENCE — the
//! body the channel must clear — NOT a member of the connector/assembly graph. It is
//! therefore (correctly) NOT subject to the no-loose-parts (DOF) check or the
//! insertion-order check, which reason about assembled members joined by connectors.
//! RETAINING the insert in the finished channel (a snap/retention feature) is a separate,
//! future tool per the design; this check only proves the carved channel CLEARS the
//! insert, not that anything holds it there. No packaged-classification code is needed.
//!
//! ## Determinism
//!
//! Channels are checked in source / [`crate::ir::ShapeId`] order (a `Vec` scan over
//! [`crate::ir::Design::shapes`], never a `HashMap`), and each channel's verdict is a
//! pure function of the (bounded, fixed-order) sweep — so the report is reproducible.

use crate::assembly_collision::PRESS_FIT_ALLOWANCE;
use crate::discharge::{Status, NEAR_BOUNDARY_EPSILON};
use crate::geom::{build_channel, GeometryBackend};
use crate::ir::{Design, ShapeId, ShapeKind};
use crate::span::Span;

/// One channel's verification result.
#[derive(Clone, Debug, PartialEq)]
pub struct ChannelCheck {
    /// The [`ShapeId`] of the `insertion_channel` node (source order).
    pub shape: ShapeId,
    /// The source span of the channel node (for a localized caret).
    pub span: Span,
    /// The entry-face tag the insertion direction was derived from (e.g. `top`, `xmax`).
    pub entry_tag: String,
    /// The derived UNIT insertion–withdrawal axis (the entry face's outward normal),
    /// `None` when the channel's geometry could not even be built (no kernel / a bad
    /// carve), so there is no axis to report.
    pub axis: Option<[f64; 3]>,
    /// The measured carved-body/seated-insert seat overlap (mm³), when a measurement was
    /// obtained. `None` for a build/backend error.
    pub seat_overlap: Option<f64>,
    /// The path-clearance verdict (the swept insert vs the carved body).
    pub path: Status,
    /// The combined lattice verdict for this channel.
    pub status: Status,
    /// A human-readable detail line explaining the verdict (so an author reads WHY a
    /// channel failed without rendering).
    pub detail: String,
}

/// The full insertion-channel verification report, in source / [`ShapeId`] order.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ChannelReport {
    /// Per-channel results, in deterministic source order.
    pub channels: Vec<ChannelCheck>,
}

impl ChannelReport {
    /// Whether any channel is a confident FAIL (the channel does not clear its insert).
    /// The CLI exits nonzero (hard fail) iff this holds — an indeterminate channel is a
    /// soft fail, like the other assembly checks.
    pub fn has_blocked(&self) -> bool {
        self.channels.iter().any(|c| c.status == Status::Fail)
    }

    /// How many channels were confidently verified (Pass).
    pub fn verified(&self) -> usize {
        self.count(Status::Pass)
    }

    /// How many channels confidently failed (the channel fouls / mis-seats its insert).
    pub fn blocked(&self) -> usize {
        self.count(Status::Fail)
    }

    /// How many channels could not be confidently decided (no kernel / a near-boundary
    /// measurement) — a soft fail, never a silent pass.
    pub fn indeterminate(&self) -> usize {
        self.count(Status::Indeterminate)
    }

    fn count(&self, status: Status) -> usize {
        self.channels.iter().filter(|c| c.status == status).count()
    }
}

/// VERIFY every `insertion_channel` node in `design`: that the carved channel CLEARS its
/// insert (a straight-line path sweep along the entry normal) and does not still occupy
/// the insert's seat (the seat overlap is ~0).
///
/// Each channel is rebuilt with [`build_channel`] (the SAME derivation the lowering uses),
/// then decided on the [`Status`] lattice: a confident path/seat `Fail` is a FAIL; an
/// unmeasured path/seat is INDETERMINATE (never a silent pass); only a confidently-clear
/// path AND a ~0 seat is a PASS. Generic over any [`GeometryBackend`]; with the
/// dependency-free [`crate::geom::StubBackend`] the carve cannot be built / measured, so
/// every channel is Indeterminate. Deterministic (channels in source / [`ShapeId`] order).
pub fn check_channels(design: &Design, backend: &mut impl GeometryBackend) -> ChannelReport {
    let mut channels = Vec::new();
    for (i, shape) in design.shapes.iter().enumerate() {
        let ShapeKind::InsertionChannel { entry, .. } = &shape.kind else {
            continue;
        };
        let id = ShapeId(i);
        channels.push(check_one(design, backend, id, shape.span, &entry.tag));
    }
    ChannelReport { channels }
}

/// Verify ONE channel node: rebuild its [`crate::geom::ChannelBuild`], sweep the seated
/// insert against the carved body (path clearance), and measure the seat overlap.
fn check_one(
    design: &Design,
    backend: &mut impl GeometryBackend,
    shape: ShapeId,
    span: Span,
    entry_tag_in: &str,
) -> ChannelCheck {
    let entry_tag = entry_tag_in.to_string();

    // Rebuild the carved body + seated insert + axis + retraction with the SAME
    // derivation the lowering uses. If the geometry cannot be built (no kernel, or a
    // genuine kernel failure), the channel is INDETERMINATE — never a silent pass on an
    // un-built carve.
    let build = match build_channel(design, backend, shape) {
        Ok(b) => b,
        Err(diag) => {
            return ChannelCheck {
                shape,
                span,
                entry_tag,
                axis: None,
                seat_overlap: None,
                path: Status::Indeterminate,
                status: Status::Indeterminate,
                detail: format!(
                    "insertion channel at `{}` could not be built to verify (kernel/build: {}); \
                     left indeterminate, not silently passed",
                    entry_tag_in, diag.message
                ),
            };
        }
    };

    // PATH: sweep the seated insert along the entry normal from the retracted start down
    // to the seat against the carved body. The carved channel must clear the insert
    // everywhere on the approach.
    let path = crate::insertion::straight_path_is_clear(
        backend,
        build.seated_insert,
        &[build.carved],
        build.axis,
        build.retraction,
    );

    // SEAT: the carved body must not still occupy the insert's seat — the
    // carved/seated-insert common volume must be ~0 (within the press-fit fuzz the other
    // checks tolerate). A confident overlap means the cut failed to remove the seat (a
    // mis-seated insert / a bad carve): a FAIL. A backend error / near-boundary value is
    // INDETERMINATE (never a silent pass).
    let (seat_overlap, seat_status) = match backend.common_volume(build.carved, build.seated_insert)
    {
        Ok(v) => (Some(v), decide_seat(v)),
        Err(_) => (None, Status::Indeterminate),
    };

    // COMBINE on the lattice: a confident FAIL on either axis dominates; else an
    // INDETERMINATE on either; else PASS.
    let status = combine(path, seat_status);
    let detail = detail_line(
        entry_tag_in,
        build.axis,
        status,
        path,
        seat_status,
        seat_overlap,
    );

    ChannelCheck {
        shape,
        span,
        entry_tag,
        axis: Some(build.axis),
        seat_overlap,
        path,
        status,
        detail,
    }
}

/// Decide a [`Status`] for the measured carved/seated-insert SEAT overlap against the
/// press-fit allowance, honoring the near-boundary determinism band — the SAME discipline
/// the assembly-collision / accessibility / insertion-order checks use. The carved
/// channel should leave the seat ~empty, so a measured overlap:
///
///  - `<= allowance − eps`          => PASS (the seat is clear; only boolean fuzz);
///  - within `eps` of the allowance => INDETERMINATE (knife-edge, may flip on a kernel);
///  - `> allowance + eps`           => FAIL (the carved body still occupies the seat).
///
/// A non-finite measurement is always INDETERMINATE.
fn decide_seat(measured: f64) -> Status {
    if !measured.is_finite() {
        return Status::Indeterminate;
    }
    let eps = NEAR_BOUNDARY_EPSILON;
    if (measured - PRESS_FIT_ALLOWANCE).abs() <= eps {
        return Status::Indeterminate;
    }
    if measured <= PRESS_FIT_ALLOWANCE {
        Status::Pass
    } else {
        Status::Fail
    }
}

/// Combine the path and seat sub-verdicts on the [`Status`] lattice: a confident `Fail`
/// on EITHER axis is a `Fail`; else an `Indeterminate` on either is `Indeterminate`;
/// else (both `Pass`) `Pass`. The conservative direction (never a false pass) is the
/// safe one.
fn combine(path: Status, seat: Status) -> Status {
    if path == Status::Fail || seat == Status::Fail {
        Status::Fail
    } else if path == Status::Indeterminate || seat == Status::Indeterminate {
        Status::Indeterminate
    } else {
        Status::Pass
    }
}

/// A human-readable detail line naming the channel's entry face, derived insertion
/// direction, measured seat overlap, and path verdict — so an author reads WHY a channel
/// failed without rendering it.
fn detail_line(
    entry_tag: &str,
    axis: [f64; 3],
    status: Status,
    path: Status,
    seat: Status,
    seat_overlap: Option<f64>,
) -> String {
    let dir = format!(
        "({}, {}, {})",
        crate::ir::format_value(round6(axis[0])),
        crate::ir::format_value(round6(axis[1])),
        crate::ir::format_value(round6(axis[2]))
    );
    let seat_str = match seat_overlap {
        Some(v) => format!("{}mm³", crate::ir::format_value(round6(v))),
        None => "unmeasured".to_string(),
    };
    let verb = match status {
        Status::Pass => "clears the insert",
        Status::Fail => "does NOT clear the insert",
        Status::Indeterminate => "could not be confidently verified",
    };
    format!(
        "insertion channel at face `{entry_tag}` (insertion direction {dir}) {verb}: \
         path {path}, seat overlap {seat_str} ({seat})",
        path = path.tag(),
        seat = seat.tag(),
    )
}

/// Round to 6 significant figures for display (never for the verdict). Mirrors the
/// other checks' display rounding.
fn round6(v: f64) -> f64 {
    if v == 0.0 || !v.is_finite() {
        return v;
    }
    let d = 5 - v.abs().log10().floor() as i32;
    let factor = 10f64.powi(d);
    (v * factor).round() / factor
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::{GeometryBackend, GeometryResult, Handle, StubBackend};
    use crate::ir::{
        AssetFormat, ChannelClearance, ImportedAsset, MateKind, ShapeKind, SubShapeKind,
        SubShapeRef,
    };
    use crate::units::Quantity;

    /// Build a hand-built IR design — a `box(40, 40, 20)` base + an imported STEP cube
    /// insert + an `insertion_channel` carved on `entry_tag` (depth 8mm, explicit
    /// clearance 0.2mm) — mirroring the datum-occt channel harness. The asset path need
    /// not resolve for the STUB tests: the no-kernel backend fails the carve before the
    /// file is ever read. The real-kernel Pass/Fail tests (which DO read a real STEP)
    /// live in datum-occt.
    fn channel_design(entry_tag: &str) -> Design {
        let sp = Span::new(0, 0);
        let mut design = Design::default();
        let base = crate::geom_stub::box3(
            &mut design,
            Quantity::mm(40.0),
            Quantity::mm(40.0),
            Quantity::mm(20.0),
            sp,
        );
        let asset = design.add_imported_asset(ImportedAsset {
            path: "vendor/cube.step".to_string(),
            format: AssetFormat::Step,
            content_hash: None,
            root: None,
            span: sp,
        });
        let insert = design.add_shape(ShapeKind::ImportedSolid { asset }, sp, Vec::new());
        let entry = SubShapeRef {
            shape: base,
            kind: SubShapeKind::Face,
            tag: entry_tag.to_string(),
        };
        crate::geom_stub::insertion_channel(
            &mut design,
            base,
            insert,
            entry,
            ChannelClearance::Length(Quantity::mm(0.2)),
            MateKind::Outer,
            Quantity::mm(8.0),
            false,
            sp,
        );
        design
    }

    #[test]
    fn stub_backend_makes_every_channel_indeterminate_not_a_silent_pass() {
        // No kernel => the carve cannot be built / measured => every channel is
        // Indeterminate, NEVER a silent pass. This is the no-OCCT path datum-core must
        // support; the real-kernel Pass/Fail tests live in datum-occt.
        let d = channel_design("top");
        let mut b = StubBackend::new();
        let report = check_channels(&d, &mut b);
        assert_eq!(report.channels.len(), 1, "one channel node in the design");
        assert_eq!(
            report.channels[0].status,
            Status::Indeterminate,
            "no kernel => indeterminate: {}",
            report.channels[0].detail
        );
        assert_ne!(report.channels[0].status, Status::Pass);
        assert!(
            !report.has_blocked(),
            "indeterminate is a soft, not hard, fail"
        );
        assert_eq!(report.indeterminate(), 1);
        assert_eq!(report.verified(), 0);
    }

    #[test]
    fn a_design_with_no_channels_has_an_empty_report() {
        let sp = Span::new(0, 0);
        let mut design = Design::default();
        crate::geom_stub::box3(
            &mut design,
            Quantity::mm(10.0),
            Quantity::mm(10.0),
            Quantity::mm(10.0),
            sp,
        );
        let mut b = StubBackend::new();
        let report = check_channels(&design, &mut b);
        assert!(report.channels.is_empty(), "no insertion_channel nodes");
        assert!(!report.has_blocked());
    }

    #[test]
    fn report_is_deterministic_on_the_stub() {
        // Two runs produce an identical report (verdict + entry tag), even with no kernel.
        let d = channel_design("top");
        let mut b1 = StubBackend::new();
        let mut b2 = StubBackend::new();
        let r1 = check_channels(&d, &mut b1);
        let r2 = check_channels(&d, &mut b2);
        assert_eq!(r1, r2, "channel verification must be reproducible");
        assert_eq!(r1.channels[0].entry_tag, "top");
    }

    // ---- the COMBINE lattice (pure, no kernel) ----------------------------

    #[test]
    fn combine_is_conservative_fail_dominates_then_indeterminate() {
        use Status::*;
        // A confident FAIL on either axis dominates.
        assert_eq!(combine(Fail, Pass), Fail);
        assert_eq!(combine(Pass, Fail), Fail);
        assert_eq!(combine(Fail, Indeterminate), Fail);
        assert_eq!(combine(Indeterminate, Fail), Fail);
        // Else an Indeterminate on either taints the result (never a false pass).
        assert_eq!(combine(Indeterminate, Pass), Indeterminate);
        assert_eq!(combine(Pass, Indeterminate), Indeterminate);
        // Only both-clear is a PASS.
        assert_eq!(combine(Pass, Pass), Pass);
    }

    #[test]
    fn seat_decision_honors_the_press_fit_allowance_and_band() {
        use Status::*;
        // A clean-empty seat (0 overlap) is a confident PASS.
        assert_eq!(decide_seat(0.0), Pass);
        // A small fuzz at/under the allowance is still a PASS.
        assert_eq!(decide_seat(PRESS_FIT_ALLOWANCE - 1.0), Pass);
        // Right at the allowance is within the determinism band => INDETERMINATE.
        assert_eq!(decide_seat(PRESS_FIT_ALLOWANCE), Indeterminate);
        // A real overlap above the allowance is a FAIL (the carve left the seat occupied).
        assert_eq!(decide_seat(PRESS_FIT_ALLOWANCE + 10.0), Fail);
        // A non-finite measurement is never confident.
        assert_eq!(decide_seat(f64::NAN), Indeterminate);
    }

    /// A backend that scripts BOTH the build path (via the stub) AND `common_volume`, so
    /// the combine/seat DECISION logic can be exercised without OCCT. The stub's kernel
    /// ops (box/import/offset/sweep/cut) still error, so `build_channel` fails before the
    /// scripted `common_volume` is ever consulted — this fake is here to document that
    /// the seat measurement is downstream of a successful build, which only OCCT provides.
    /// The real Pass/Fail seat tests therefore live in datum-occt; this just guards the
    /// pure lattice helpers above.
    struct FakeBackend {
        inner: StubBackend,
        common_volume: f64,
    }
    impl FakeBackend {
        #[allow(dead_code)]
        fn with_common_volume(v: f64) -> Self {
            FakeBackend {
                inner: StubBackend::new(),
                common_volume: v,
            }
        }
    }
    impl GeometryBackend for FakeBackend {
        fn cylinder(&mut self, d: f64, h: f64) -> GeometryResult<Handle> {
            self.inner.cylinder(d, h)
        }
        fn cone(&mut self, base: f64, top: f64, h: f64) -> GeometryResult<Handle> {
            self.inner.cone(base, top, h)
        }
        fn box3(&mut self, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
            self.inner.box3(dx, dy, dz)
        }
        fn cut(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
            self.inner.cut(a, b)
        }
        fn fuse(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
            self.inner.fuse(a, b)
        }
        fn translate(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
            self.inner.translate(h, dx, dy, dz)
        }
        fn compound(&mut self, parts: &[Handle]) -> GeometryResult<Handle> {
            self.inner.compound(parts)
        }
        fn distance(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
            self.inner.distance(a, b)
        }
        fn common_volume(&mut self, _a: Handle, _b: Handle) -> GeometryResult<f64> {
            Ok(self.common_volume)
        }
        fn volume(&mut self, h: Handle) -> GeometryResult<f64> {
            self.inner.volume(h)
        }
        fn bounding_extent(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> GeometryResult<f64> {
            self.inner.bounding_extent(h, dx, dy, dz)
        }
        fn write_step(&mut self, h: Handle, p: &std::path::Path) -> GeometryResult<()> {
            self.inner.write_step(h, p)
        }
        fn write_stl(&mut self, h: Handle, p: &std::path::Path, d: f64) -> GeometryResult<usize> {
            self.inner.write_stl(h, p, d)
        }
    }

    #[test]
    fn fake_backend_compiles_for_documentation() {
        // The FakeBackend exists to document that the seat measurement is downstream of a
        // real-kernel build; instantiate it so the type is exercised. With the stub the
        // build still fails, so the channel is Indeterminate (never a silent pass).
        let d = channel_design("top");
        let mut b = FakeBackend::with_common_volume(0.0);
        let report = check_channels(&d, &mut b);
        assert_eq!(report.channels[0].status, Status::Indeterminate);
    }
}
