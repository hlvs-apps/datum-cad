//! W3 modeling vocabulary — the pieces shared by the evaluator and the lowerer for
//! `sphere(d)`, the general `revolve(profile, angle[, axis_offset])` and the point-path
//! sweep `sweep(profile, point_path(points, up))`.
//!
//! The GEOMETRY-FREE validation lives in [`crate::geom`] ([`validate_revolve_profile`],
//! [`validate_point_path`], the single source of truth both backends run). This module
//! turns those defects — and the kernel-only failures the backends report as messages —
//! into LOCALIZED E-codes with the source span of the call:
//!
//! | code | condition |
//! |---|---|
//! | `E0492` | `sphere`: a non-positive diameter (or a kernel sphere failure) |
//! | `E0428` | `revolve(profile, …)`: an angle outside `(0, 2π]` (the rectangular revolve's code) |
//! | `E0493` | `revolve(profile, …)`: the profile reaches BOTH sides of its revolve axis |
//! | `E0494` | `point_path` / `closed_point_path`: a degenerate point list or `up` ([`PointPathDefect`]) |
//! | `E0495` | point-path sweep: the path runs along `up` / the per-point `up` turns too fast |
//! | `E0496` | point-path sweep: the sweep folds on itself, self-intersects, or the spine has a cusp |
//! | `E0443` | any other kernel failure building the solid (the profile-builder family's code) |
//!
//! The evaluator runs the geometry-free checks at the CALL (so `datum check` reports
//! them); the lowerer re-runs them (defence in depth — the IR may be built by other
//! means) and maps the backend's error messages, which are part of the
//! [`GeometryBackend`] contract (see [`GeometryBackend::sweep_point_path`] /
//! [`GeometryBackend::revolve_profile`]).

use crate::diag::Diagnostic;
use crate::geom::{
    validate_point_path, validate_revolve_profile, GeometryBackend, GeometryError, Handle, PathUp,
    PointPathDefect, PointPathSpec, ProfileAxis, RevolveDefect,
};
use crate::ir::{PointPathUp, Quantity};
use crate::span::Span;

/// The revolve axis of `revolve(profile, angle, axis_offset)`: the line parallel to the
/// profile's local `+Y` through `x = -axis_offset`, so the profile's origin sits
/// `axis_offset` from the axis (`0` = [`ProfileAxis::Y`], the profile's own `+Y` axis).
pub fn revolve_axis(axis_offset: f64) -> ProfileAxis {
    ProfileAxis {
        // `0.0 - x` (not `-x`) so a zero offset is `+0.0`, bit-identical to
        // `ProfileAxis::Y`.
        point: (0.0 - axis_offset, ProfileAxis::Y.point.1),
        dir: ProfileAxis::Y.dir,
    }
}

/// The E-code diagnostic for a geometry-free [`RevolveDefect`] of the general revolve:
/// an angle outside `(0, 2π]` is `E0428` (the same rule and fix as the rectangular
/// `revolve`); a non-finite axis offset is `E0493` (the axis itself is unusable).
pub fn revolve_defect(defect: RevolveDefect, span: Span) -> Diagnostic {
    let code = match defect {
        RevolveDefect::AngleOutOfRange { .. } => "E0428",
        RevolveDefect::NonFiniteAxis | RevolveDefect::ZeroAxis => "E0493",
    };
    Diagnostic::error(format!("invalid revolve: {defect}"), span).with_code(code)
}

/// Validate the geometry-free half of `revolve(profile, angle, axis_offset)`
/// (see [`revolve_defect`] for the codes).
pub fn check_revolve(angle: f64, axis_offset: f64, span: Span) -> Result<(), Diagnostic> {
    validate_revolve_profile(revolve_axis(axis_offset), angle).map_err(|d| revolve_defect(d, span))
}

/// Validate a sphere diameter: finite and positive, else `E0492`.
pub fn check_sphere(diameter: f64, span: Span) -> Result<(), Diagnostic> {
    if diameter.is_finite() && diameter > 0.0 {
        Ok(())
    } else {
        Err(Diagnostic::error(
            format!(
                "a sphere's diameter must be positive (got {})",
                crate::ir::format_value(diameter)
            ),
            span,
        )
        .with_code("E0492"))
    }
}

/// The `E0494` diagnostic for a degenerate point path (`builder` is the builtin name,
/// `point_path` or `closed_point_path`).
pub fn point_path_defect(builder: &str, defect: PointPathDefect, span: Span) -> Diagnostic {
    let hint = match defect {
        PointPathDefect::TooFewPoints { .. } => {
            "give at least 2 points (a `closed_point_path` needs 3)"
        }
        PointPathDefect::TooManyPoints { .. } => "sample the path more coarsely",
        PointPathDefect::NonFinitePoint { .. } => "every coordinate must be a finite Length",
        PointPathDefect::DuplicatePoint { .. } => {
            "remove the repeated point (a closed loop does NOT repeat its first point at \
             the end)"
        }
        PointPathDefect::CollinearLoop => {
            "a closed loop must enclose an area: move a point off the line"
        }
        PointPathDefect::DegenerateUp { .. } => {
            "`up` must be a non-zero direction like `(0, 0, 1)`"
        }
        PointPathDefect::UpCountMismatch { .. } => {
            "give exactly one `up` direction per point, in the same order"
        }
        PointPathDefect::UpTurnTooSharp { .. } => {
            "consecutive `up` directions must be at most 90° apart — add intermediate \
             points that turn `up` gradually"
        }
    };
    Diagnostic::error(format!("invalid {builder}: {defect} — {hint}"), span).with_code("E0494")
}

/// The geometry-free [`PointPathSpec`] of a [`crate::ir::Path::Points`]'s fields (plain
/// `f64` mm / unit-less components, in authored order).
pub fn point_path_spec(
    points: &[(Quantity, Quantity, Quantity)],
    closed: bool,
    up: &PointPathUp,
) -> PointPathSpec {
    let v = |(x, y, z): &(Quantity, Quantity, Quantity)| (x.value, y.value, z.value);
    PointPathSpec {
        points: points.iter().map(v).collect(),
        closed,
        up: match up {
            PointPathUp::Fixed(u) => PathUp::Fixed(v(u)),
            PointPathUp::PerPoint(us) => PathUp::PerPoint(us.iter().map(v).collect()),
        },
    }
}

/// Validate a point path (`E0494` on a [`PointPathDefect`]).
pub fn check_point_path(builder: &str, spec: &PointPathSpec, span: Span) -> Result<(), Diagnostic> {
    validate_point_path(spec).map_err(|d| point_path_defect(builder, d, span))
}

/// Build `sphere(diameter)` on `backend` (`E0492` for a bad diameter or a kernel
/// failure).
pub fn build_sphere<B: GeometryBackend + ?Sized>(
    backend: &mut B,
    diameter: f64,
    span: Span,
) -> Result<Handle, Diagnostic> {
    check_sphere(diameter, span)?;
    backend.sphere(diameter).map_err(|e| {
        let span = e.span.unwrap_or(span);
        Diagnostic::error(
            format!("could not build the sphere (kernel: {})", e.message),
            span,
        )
        .with_code("E0492")
    })
}

/// Revolve the already-built profile `face` (see [`revolve_axis`]); the angle/axis were
/// validated by [`check_revolve`]. A profile crossing its axis is `E0493`, any other
/// kernel failure `E0443`.
pub fn build_revolve_profile<B: GeometryBackend + ?Sized>(
    backend: &mut B,
    face: Handle,
    angle: f64,
    axis_offset: f64,
    span: Span,
) -> Result<Handle, Diagnostic> {
    backend
        .revolve_profile(face, revolve_axis(axis_offset), angle)
        .map_err(|e| revolve_kernel_error(e, span))
}

/// Map a backend `revolve_profile` failure to its E-code (see [`build_revolve_profile`]).
pub fn revolve_kernel_error(e: GeometryError, span: Span) -> Diagnostic {
    let span = e.span.unwrap_or(span);
    if e.message.contains("crosses the revolve axis") {
        Diagnostic::error(
            format!(
                "cannot revolve the profile: {} — keep the whole profile on one side of \
                 the axis (draw it at x >= 0, or pass a larger axis_offset)",
                strip_op(&e.message, "revolve_profile")
            ),
            span,
        )
        .with_code("E0493")
    } else {
        Diagnostic::error(
            format!(
                "could not revolve the profile to a solid (kernel: {})",
                e.message
            ),
            span,
        )
        .with_code("E0443")
    }
}

/// Sweep the already-built profile `face` along a VALIDATED point path. Kernel failures
/// map per [`point_path_kernel_error`].
pub fn build_point_path_sweep<B: GeometryBackend + ?Sized>(
    backend: &mut B,
    face: Handle,
    spec: &PointPathSpec,
    span: Span,
) -> Result<Handle, Diagnostic> {
    backend
        .sweep_point_path(face, spec)
        .map_err(|e| point_path_kernel_error(e, span))
}

/// Which kernel failure of a point-path sweep a backend message names — the phrases of
/// the [`GeometryBackend::sweep_point_path`] error contract.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PointPathFailure {
    /// The frame degenerates: the path runs (within 1°) along the `up` in force, or a
    /// per-point `up` blend collapses — `E0495`.
    Frame,
    /// The sweep folds on itself (a bend tighter than the profile), two stretches of it
    /// touch, or the spine doubles back on itself (a cusp) — `E0496`.
    SelfIntersection,
    /// Anything else (a spine fit / kernel failure) — `E0443`.
    Other,
}

/// Classify a backend `sweep_point_path` error message (see [`PointPathFailure`]).
pub fn classify_point_path_failure(message: &str) -> PointPathFailure {
    const FRAME: [&str; 2] = ["runs parallel to `up`", "`up` directions turn too fast"];
    const SELF: [&str; 4] = [
        "folds on itself",
        "intersects itself",
        "has a cusp",
        "section envelope reaches the bend",
    ];
    if FRAME.iter().any(|p| message.contains(p)) {
        PointPathFailure::Frame
    } else if SELF.iter().any(|p| message.contains(p)) {
        PointPathFailure::SelfIntersection
    } else {
        PointPathFailure::Other
    }
}

/// Map a backend `sweep_point_path` or `sweep_segment_path` failure to its localized E-code
/// with a fix hint.
pub fn point_path_kernel_error(e: GeometryError, span: Span) -> Diagnostic {
    let span = e.span.unwrap_or(span);
    let (op, path) = if e.message.contains("sweep_segment_path") {
        ("sweep_segment_path", "segment path")
    } else {
        ("sweep_point_path", "point path")
    };
    let what = strip_op(&e.message, op);
    match classify_point_path_failure(&e.message) {
        PointPathFailure::Frame => Diagnostic::error(
            format!(
                "cannot sweep the profile along the {path}: {what} — give `up` one \
                 direction PER POINT that turns with the path (e.g. tilting from \
                 `(0, 0, 1)` toward the climb direction where the path goes vertical), so \
                 the path never runs along `up`"
            ),
            span,
        )
        .with_code("E0495"),
        PointPathFailure::SelfIntersection => Diagnostic::error(
            format!(
                "cannot sweep the profile along the {path}: {what} — widen the bend \
                 (a larger radius / more gradual points), shrink the profile, or route the \
                 path's stretches farther apart"
            ),
            span,
        )
        .with_code("E0496"),
        PointPathFailure::Other => Diagnostic::error(
            format!(
                "could not sweep the profile along the {path} (kernel: {})",
                e.message
            ),
            span,
        )
        .with_code("E0443"),
    }
}

/// `"<op>: <text>"` / `"OCCT <op>: <text>"` / `"stub backend: <op>: <text>"` → `<text>`
/// (the backend's op prefix adds nothing to a datum-level message).
fn strip_op<'m>(message: &'m str, op: &str) -> &'m str {
    let tag = format!("{op}: ");
    match message.find(&tag) {
        Some(i) => &message[i + tag.len()..],
        None => message,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sp() -> Span {
        Span::new(3, 9)
    }

    #[test]
    fn a_zero_offset_axis_is_exactly_the_profile_y_axis() {
        assert_eq!(revolve_axis(0.0), ProfileAxis::Y);
        let a = revolve_axis(20.0);
        assert_eq!(a.point, (-20.0, 0.0));
        assert_eq!(a.dir, (0.0, 1.0));
    }

    #[test]
    fn revolve_angle_defects_are_e0428_and_axis_defects_e0493() {
        let d = check_revolve(0.0, 0.0, sp()).unwrap_err();
        assert_eq!(d.code.as_deref(), Some("E0428"));
        assert_eq!(d.span, sp());
        let d = check_revolve(7.0, 0.0, sp()).unwrap_err();
        assert_eq!(d.code.as_deref(), Some("E0428"));
        let d = check_revolve(1.0, f64::NAN, sp()).unwrap_err();
        assert_eq!(d.code.as_deref(), Some("E0493"));
        assert!(check_revolve(std::f64::consts::TAU, 5.0, sp()).is_ok());
    }

    #[test]
    fn sphere_diameters_must_be_positive() {
        for d in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            assert_eq!(
                check_sphere(d, sp()).unwrap_err().code.as_deref(),
                Some("E0492"),
                "{d}"
            );
        }
        assert!(check_sphere(0.5, sp()).is_ok());
    }

    #[test]
    fn every_point_path_defect_is_e0494_with_a_hint() {
        let spec = |points: Vec<(f64, f64, f64)>, closed: bool, up: PathUp| PointPathSpec {
            points,
            closed,
            up,
        };
        let z = PathUp::Fixed((0.0, 0.0, 1.0));
        let cases = [
            spec(vec![(0.0, 0.0, 0.0)], false, z.clone()),
            spec(vec![(0.0, 0.0, 0.0), (0.0, 0.0, 0.0)], false, z.clone()),
            spec(
                vec![(0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (2.0, 0.0, 0.0)],
                true,
                z.clone(),
            ),
            spec(
                vec![(0.0, 0.0, 0.0), (1.0, 0.0, 0.0)],
                false,
                PathUp::Fixed((0.0, 0.0, 0.0)),
            ),
            spec(
                vec![(0.0, 0.0, 0.0), (1.0, 0.0, 0.0)],
                false,
                PathUp::PerPoint(vec![(0.0, 0.0, 1.0)]),
            ),
            spec(
                vec![(0.0, 0.0, 0.0), (1.0, 0.0, 0.0)],
                false,
                PathUp::PerPoint(vec![(0.0, 0.0, 1.0), (0.0, 0.0, -1.0)]),
            ),
        ];
        for c in &cases {
            let d = check_point_path("point_path", c, sp()).unwrap_err();
            assert_eq!(d.code.as_deref(), Some("E0494"), "{c:?}");
            assert!(
                d.message.starts_with("invalid point_path: "),
                "{}",
                d.message
            );
            assert!(d.message.contains(" — "), "a fix hint: {}", d.message);
        }
    }

    #[test]
    fn point_path_kernel_messages_map_to_their_codes() {
        let cases = [
            (
                "sweep_point_path: the path runs parallel to `up` near (70, 0, 40)",
                "E0495",
            ),
            (
                "sweep_point_path: the `up` directions turn too fast near (1, 2, 3)",
                "E0495",
            ),
            (
                "sweep_point_path: the sweep folds on itself near (5, 0, 0): …",
                "E0496",
            ),
            (
                "sweep_point_path: the swept solid intersects itself near (0, 0, 0): …",
                "E0496",
            ),
            (
                "sweep_point_path: the spine has a cusp (zero tangent) near (0, 0, 0)",
                "E0496",
            ),
            (
                "sweep_point_path: could not fit a smooth spine through the points",
                "E0443",
            ),
            ("OCCT sweep_point_path: BRep_API: command not done", "E0443"),
        ];
        for (m, code) in cases {
            let d = point_path_kernel_error(GeometryError::new(m), sp());
            assert_eq!(d.code.as_deref(), Some(code), "{m}");
            assert_eq!(d.span, sp());
            if code != "E0443" {
                assert!(!d.message.contains("sweep_point_path:"), "{}", d.message);
            }
        }
    }

    #[test]
    fn a_profile_crossing_its_axis_is_e0493_and_other_failures_e0443() {
        let d = revolve_kernel_error(
            GeometryError::new(
                "revolve_profile: the profile crosses the revolve axis (it reaches 5 mm on \
                 one side and 5 mm on the other); a revolved profile must lie on one side \
                 of its axis",
            ),
            sp(),
        );
        assert_eq!(d.code.as_deref(), Some("E0493"));
        assert!(d
            .message
            .starts_with("cannot revolve the profile: the profile crosses"));
        let d = revolve_kernel_error(
            GeometryError::new("OCCT revolve_profile: the revolution failed"),
            sp(),
        );
        assert_eq!(d.code.as_deref(), Some("E0443"));
    }

    #[test]
    fn a_stub_sphere_records_and_a_bad_one_is_e0492() {
        let mut b = crate::geom::StubBackend::new();
        assert!(build_sphere(&mut b, 10.0, sp()).is_ok());
        let d = build_sphere(&mut b, 0.0, sp()).unwrap_err();
        assert_eq!(d.code.as_deref(), Some("E0492"));
    }
}
