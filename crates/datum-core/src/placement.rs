//! Rigid affine transforms for placing local feature geometry into world space.
//!
//! This is a tiny, pure helper used by two consumers that must never drift apart:
//!
//! 1. [`crate::dimension`] — walks the construction tree accumulating a world
//!    [`Xform`] so a feature's intrinsic dimensions (a box's `dx`, a cylinder's
//!    diameter, a pattern's spacing) can be anchored at the right world location.
//! 2. The kernel's pattern lowering ([`crate::geom`]) — the per-copy offsets and
//!    angles a `linear_pattern` / `circular_pattern` produces are defined ONCE
//!    here ([`linear_pattern_offset`], [`circular_pattern_angle`],
//!    [`circular_pattern_arm`]) so the dimensioning walk and the geometry build
//!    place each copy identically.
//!
//! It is OCCT-free (std + nothing else) and deterministic: no iteration order, no
//! floating-point reduction that depends on container order. Every operation is a
//! closed-form `3x3` matrix multiply.

/// A rigid affine transform: a `3x3` rotation matrix `r` (row-major) plus a
/// translation `t`. Applying it to a point `p` yields `r * p + t`.
///
/// "Rigid" by construction here — every constructor composes rotations and
/// translations, never a scale/shear — so it preserves lengths and angles, which
/// is exactly what a dimension anchor needs.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Xform {
    /// Row-major rotation: `r[row][col]`.
    pub r: [[f64; 3]; 3],
    /// Translation applied AFTER the rotation.
    pub t: [f64; 3],
}

impl Xform {
    /// The identity transform: `r` = the identity matrix, `t` = the origin.
    pub fn identity() -> Self {
        Xform {
            r: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            t: [0.0, 0.0, 0.0],
        }
    }

    /// Apply the transform to a point: `R * p + t`.
    pub fn apply(&self, p: [f64; 3]) -> [f64; 3] {
        [
            self.r[0][0] * p[0] + self.r[0][1] * p[1] + self.r[0][2] * p[2] + self.t[0],
            self.r[1][0] * p[0] + self.r[1][1] * p[1] + self.r[1][2] * p[2] + self.t[1],
            self.r[2][0] * p[0] + self.r[2][1] * p[1] + self.r[2][2] * p[2] + self.t[2],
        ]
    }

    /// Compose this transform with `inner`, returning `self ∘ inner` — i.e. the
    /// transform that first applies `inner`, then `self`:
    /// `(self ∘ inner)(p) = self(inner(p))`.
    pub fn compose(&self, inner: &Xform) -> Self {
        let mut r = [[0.0; 3]; 3];
        for (i, row) in r.iter_mut().enumerate() {
            for (j, cell) in row.iter_mut().enumerate() {
                *cell = self.r[i][0] * inner.r[0][j]
                    + self.r[i][1] * inner.r[1][j]
                    + self.r[i][2] * inner.r[2][j];
            }
        }
        // t = R_self * t_inner + t_self.
        let t = [
            self.r[0][0] * inner.t[0]
                + self.r[0][1] * inner.t[1]
                + self.r[0][2] * inner.t[2]
                + self.t[0],
            self.r[1][0] * inner.t[0]
                + self.r[1][1] * inner.t[1]
                + self.r[1][2] * inner.t[2]
                + self.t[1],
            self.r[2][0] * inner.t[0]
                + self.r[2][1] * inner.t[1]
                + self.r[2][2] * inner.t[2]
                + self.t[2],
        ];
        Xform { r, t }
    }

    /// A pure translation `Xform`: identity rotation, `t = [dx, dy, dz]`. Composing
    /// it on the RIGHT of a frame (`frame.compose(&translation(..))`) reproduces the
    /// kernel's `lower_translate` — a translate applied in the base's LOCAL frame
    /// (`frame ∘ T`), which is what a dimension anchor must follow.
    pub fn translation(dx: f64, dy: f64, dz: f64) -> Self {
        Xform {
            r: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            t: [dx, dy, dz],
        }
    }

    /// A pure axis-angle rotation `Xform` (zero translation) about the direction
    /// `(ax, ay, az)` through the origin. The direction need not be unit length — it
    /// is normalized. A zero-length direction has no rotation axis and yields the
    /// identity (the geometry kernel rejects that case at lowering with E0464; the
    /// dimensioning walk simply does not move the anchor rather than producing NaNs).
    ///
    /// Composed on the RIGHT of a frame (`frame.compose(&rotation(..))`) it
    /// reproduces the kernel's `lower_rotate` — a rotation about the axis through the
    /// base's LOCAL origin (`frame ∘ R`).
    pub fn rotation(ax: f64, ay: f64, az: f64, angle: f64) -> Self {
        rotation_matrix(ax, ay, az, angle)
    }

    /// A pure plane REFLECTION `Xform` (zero translation) across the plane through
    /// the origin with normal `(nx, ny, nz)` — the Householder matrix `I − 2·n·nᵀ` for
    /// the normalized `n`. A zero-length normal has no plane and yields the identity
    /// (the kernel rejects it at lowering with E0489; the dimensioning walk just does
    /// not move the anchor rather than producing NaNs).
    ///
    /// Composed on the RIGHT of a frame it reproduces the kernel's `lower_mirror` — a
    /// reflection across the plane through the base's LOCAL origin (`frame ∘ M`).
    pub fn mirror(nx: f64, ny: f64, nz: f64) -> Self {
        let len = (nx * nx + ny * ny + nz * nz).sqrt();
        if len <= 0.0 || !len.is_finite() {
            return Xform::identity();
        }
        let n = [nx / len, ny / len, nz / len];
        let mut r = [[0.0; 3]; 3];
        for (i, row) in r.iter_mut().enumerate() {
            for (j, cell) in row.iter_mut().enumerate() {
                *cell = if i == j { 1.0 } else { 0.0 } - 2.0 * n[i] * n[j];
            }
        }
        Xform {
            r,
            t: [0.0, 0.0, 0.0],
        }
    }
}

/// Build a pure-rotation [`Xform`] (zero translation) for an axis-angle rotation
/// about `(ax, ay, az)` through the origin, via Rodrigues' formula. A degenerate
/// (zero-length) axis yields the identity (no rotation) rather than NaNs.
fn rotation_matrix(ax: f64, ay: f64, az: f64, angle: f64) -> Xform {
    let len = (ax * ax + ay * ay + az * az).sqrt();
    if len <= 0.0 || !len.is_finite() || !angle.is_finite() {
        return Xform::identity();
    }
    let (x, y, z) = (ax / len, ay / len, az / len);
    let (s, c) = (angle.sin(), angle.cos());
    let t = 1.0 - c;
    // Rodrigues' rotation matrix for unit axis (x, y, z), row-major.
    let r = [
        [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
        [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
        [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
    ];
    Xform {
        r,
        t: [0.0, 0.0, 0.0],
    }
}

// ---------------------------------------------------------------------------
// Canonical pattern placement — the single source of truth shared with geom.rs.
// ---------------------------------------------------------------------------

/// The world translation a `linear_pattern` applies to its copy `k`: `(0, 0,
/// k*spacing)` — copies march along the pattern axis (`+Z`, the datum
/// convention). Copy `0` is the un-shifted base (`k = 0` gives the zero vector).
pub fn linear_pattern_offset(k: i64, spacing: f64) -> [f64; 3] {
    [0.0, 0.0, (k as f64) * spacing]
}

/// The rotation angle (radians, about world `+Z`) a `circular_pattern` applies to
/// its copy `k` of `count` total: `k * 2π/count`. Copy `0` is the un-rotated arm.
/// A non-positive `count` has no well-defined step and yields `0` (the caller
/// guards `count >= 1` before any copy is placed).
pub fn circular_pattern_angle(k: i64, count: i64) -> f64 {
    if count <= 0 {
        return 0.0;
    }
    (k as f64) * std::f64::consts::TAU / (count as f64)
}

/// The radial "arm" translation a `circular_pattern` applies to EVERY copy before
/// rotating it: `(radius, 0, 0)` — the base is pushed out to the circle along `+X`
/// (the angle-0 position), then each copy rotates about `+Z` by
/// [`circular_pattern_angle`].
pub fn circular_pattern_arm(radius: f64) -> [f64; 3] {
    [radius, 0.0, 0.0]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: [f64; 3], b: [f64; 3]) -> bool {
        (a[0] - b[0]).abs() < 1e-9 && (a[1] - b[1]).abs() < 1e-9 && (a[2] - b[2]).abs() < 1e-9
    }

    #[test]
    fn identity_is_a_no_op() {
        let id = Xform::identity();
        assert!(close(id.apply([3.0, -4.0, 5.0]), [3.0, -4.0, 5.0]));
    }

    #[test]
    fn mirror_is_the_householder_reflection() {
        // Across the YZ plane (normal +X): x flips, y/z stay.
        let m = Xform::mirror(1.0, 0.0, 0.0);
        assert!(close(m.apply([3.0, -4.0, 5.0]), [-3.0, -4.0, 5.0]));
        // A non-unit diagonal normal (1, 1, 0) swaps and negates x/y: (2, 0, 7) -> (0, -2, 7).
        let d = Xform::mirror(2.0, 2.0, 0.0);
        assert!(close(d.apply([2.0, 0.0, 7.0]), [0.0, -2.0, 7.0]));
        // An involution: reflecting twice is the identity.
        let twice = d.compose(&d);
        assert!(close(twice.apply([1.5, -2.5, 3.5]), [1.5, -2.5, 3.5]));
        // A zero normal degrades to the identity (never NaN).
        assert!(close(
            Xform::mirror(0.0, 0.0, 0.0).apply([1.0, 2.0, 3.0]),
            [1.0, 2.0, 3.0]
        ));
    }

    #[test]
    fn translate_then_apply() {
        let x = Xform::translation(7.0, 0.0, 2.0);
        assert!(close(x.apply([1.0, 1.0, 1.0]), [8.0, 1.0, 3.0]));
        // A point at the origin lands exactly on the translation.
        assert!(close(x.apply([0.0, 0.0, 0.0]), [7.0, 0.0, 2.0]));
    }

    #[test]
    fn rotate_z_quarter_turn() {
        // +90° about +Z sends +X -> +Y.
        let x = Xform::rotation(0.0, 0.0, 1.0, std::f64::consts::FRAC_PI_2);
        assert!(close(x.apply([1.0, 0.0, 0.0]), [0.0, 1.0, 0.0]));
        // +Y -> -X.
        assert!(close(x.apply([0.0, 1.0, 0.0]), [-1.0, 0.0, 0.0]));
        // +Z is unchanged by a Z-rotation.
        assert!(close(x.apply([0.0, 0.0, 1.0]), [0.0, 0.0, 1.0]));
    }

    #[test]
    fn rotate_then_translate_order() {
        // Rotate +90° about +Z, THEN translate +X by 5 (translate applied in WORLD,
        // i.e. AFTER the rotation): T ∘ R. A point at +X (1,0,0) rotates to (0,1,0),
        // then translates to (5,1,0).
        let x = Xform::translation(5.0, 0.0, 0.0).compose(&Xform::rotation(
            0.0,
            0.0,
            1.0,
            std::f64::consts::FRAC_PI_2,
        ));
        assert!(close(x.apply([1.0, 0.0, 0.0]), [5.0, 1.0, 0.0]));
    }

    #[test]
    fn translate_then_rotate_order() {
        // Translate +X by 1, THEN rotate +90° about +Z (rotation applied AFTER the
        // translate): R ∘ T. The origin (0,0,0) first moves to (1,0,0), then rotates
        // to (0,1,0).
        let x = Xform::rotation(0.0, 0.0, 1.0, std::f64::consts::FRAC_PI_2)
            .compose(&Xform::translation(1.0, 0.0, 0.0));
        assert!(close(x.apply([0.0, 0.0, 0.0]), [0.0, 1.0, 0.0]));
    }

    #[test]
    fn compose_is_outer_then_inner() {
        let inner = Xform::translation(1.0, 0.0, 0.0);
        let outer = Xform::rotation(0.0, 0.0, 1.0, std::f64::consts::FRAC_PI_2);
        // (outer ∘ inner)(0,0,0) = outer(inner(0,0,0)) = outer(1,0,0) = (0,1,0).
        let c = outer.compose(&inner);
        assert!(close(c.apply([0.0, 0.0, 0.0]), [0.0, 1.0, 0.0]));
    }

    #[test]
    fn general_rotate_about_x() {
        // +90° about +X sends +Y -> +Z.
        let x = Xform::rotation(1.0, 0.0, 0.0, std::f64::consts::FRAC_PI_2);
        assert!(close(x.apply([0.0, 1.0, 0.0]), [0.0, 0.0, 1.0]));
    }

    #[test]
    fn general_rotate_normalizes_axis() {
        // A non-unit +Z axis (0,0,3) rotates identically to the unit one.
        let a = Xform::rotation(0.0, 0.0, 3.0, std::f64::consts::FRAC_PI_2);
        let b = Xform::rotation(0.0, 0.0, 1.0, std::f64::consts::FRAC_PI_2);
        assert!(close(a.apply([1.0, 0.0, 0.0]), b.apply([1.0, 0.0, 0.0])));
    }

    #[test]
    fn zero_axis_is_identity() {
        let x = Xform::rotation(0.0, 0.0, 0.0, 1.0);
        assert_eq!(x, Xform::identity());
    }

    #[test]
    fn linear_offset_helper() {
        assert_eq!(linear_pattern_offset(0, 5.0), [0.0, 0.0, 0.0]);
        assert_eq!(linear_pattern_offset(3, 5.0), [0.0, 0.0, 15.0]);
    }

    #[test]
    fn circular_angle_helper() {
        assert_eq!(circular_pattern_angle(0, 4), 0.0);
        assert!((circular_pattern_angle(1, 4) - std::f64::consts::FRAC_PI_2).abs() < 1e-12);
        assert!((circular_pattern_angle(4, 4) - std::f64::consts::TAU).abs() < 1e-12);
        // A degenerate count never panics — it yields a zero step.
        assert_eq!(circular_pattern_angle(2, 0), 0.0);
    }

    #[test]
    fn circular_arm_helper() {
        assert_eq!(circular_pattern_arm(12.0), [12.0, 0.0, 0.0]);
    }
}
