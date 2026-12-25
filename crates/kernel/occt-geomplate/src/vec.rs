// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Vector operations as OCCT's libraries do them: they are built without the checks for null vectors, so such a vector
//! gives NaN and the algorithm goes on with comparisons that are all false.

use occt_gp::Vec3;

/// gp_Vec::Angle, NaN for a null vector.
pub(crate) fn angle(a: &Vec3, b: &Vec3) -> f64 {
    a.angle(b).unwrap_or(f64::NAN)
}

/// gp_Vec::IsOpposite.
pub(crate) fn is_opposite(a: &Vec3, b: &Vec3, ang_tol: f64) -> bool {
    std::f64::consts::PI - angle(a, b) <= ang_tol
}

/// gp_Vec::IsEqual.
pub(crate) fn is_equal(a: &Vec3, b: &Vec3, lin_tol: f64, ang_tol: f64) -> bool {
    a.is_equal(b, lin_tol, ang_tol).unwrap_or(false)
}

/// gp_Vec::Normalized.
pub(crate) fn unit(v: &Vec3) -> Vec3 {
    let d = v.magnitude();
    Vec3::new(v.x() / d, v.y() / d, v.z() / d)
}

/// The angle between two normals, whichever way they point.
pub(crate) fn acute_angle(a: &Vec3, b: &Vec3) -> f64 {
    let angle = angle(a, b);
    if angle > std::f64::consts::FRAC_PI_2 {
        std::f64::consts::PI - angle
    } else {
        angle
    }
}
