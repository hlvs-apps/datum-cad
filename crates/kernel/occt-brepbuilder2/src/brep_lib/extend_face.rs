// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepLib::ExtendFace.

use occt_approx2::geomlib::extend_surf_by_length;
use occt_brepadaptor::BRepAdaptorSurface;
use occt_geom::{GeomSurface, Surface, SurfaceType};
use occt_gp::{cmax, cmin, precision};
use occt_topo::brep::tool as bt;
use occt_topo::{Face, Orientation};

use super::make_face_bounds;
use crate::error::{Error, Result};

/// The face of the border lines of a face, which are moved out by `ext_val` on the sides that are asked for:
/// `[u_min, u_max, v_min, v_max]`. The borders of an analytical surface stay within its period.
pub fn extend_face(f: &Face, ext_val: f64, ext: [bool; 4]) -> Result<Face> {
    let [ext_u_min, ext_u_max, ext_v_min, ext_v_max] = ext;
    let bas = BRepAdaptorSurface::new(f, true)?;
    let (mut u_min, mut u_max) = (bas.first_u_parameter(), bas.last_u_parameter());
    let (mut v_min, mut v_max) = (bas.first_v_parameter(), bas.last_v_parameter());
    let tol = bt::tolerance_face(f);
    let analytical = matches!(
        bas.get_type(),
        SurfaceType::Plane | SurfaceType::Sphere | SurfaceType::Cylinder | SurfaceType::Torus | SurfaceType::Cone
    );
    let surface = if analytical {
        let surf = bas.geom_surface_transformed()?.ok_or(Error::NullObject("BRepLib::ExtendFace"))?.clone();
        let (su_min, su_max, sv_min, sv_max) = surf.bounds();
        let (u_periodic, v_periodic) = (bas.is_u_periodic(), bas.is_v_periodic());
        let u_period = if u_periodic { bas.u_period()? } else { 0.0 };
        let v_period = if v_periodic { bas.v_period()? } else { 0.0 };
        // The bounds of the face in the first period.
        let first_period = |min: &mut f64, max: &mut f64, s_min: f64, period: f64| {
            let delta = *max - *min;
            *min = cmax(s_min, *min + period * ((s_min - *min) / period).ceil());
            *max = *min + delta;
        };
        if u_periodic {
            first_period(&mut u_min, &mut u_max, su_min, u_period);
        }
        if v_periodic {
            first_period(&mut v_min, &mut v_max, sv_min, v_period);
        }
        let u_res = if ext_u_min || ext_u_max { bas.u_resolution(ext_val) } else { 0.0 };
        let v_res = if ext_v_min || ext_v_max { bas.v_resolution(ext_val) } else { 0.0 };
        if ext_u_min {
            u_min = cmax(su_min, u_min - u_res);
        }
        if ext_u_max {
            u_max = cmin(if u_periodic { u_min + u_period } else { su_max }, u_max + u_res);
        }
        if ext_v_min {
            v_min = cmax(sv_min, v_min - v_res);
        }
        if ext_v_max {
            v_max = cmin(if v_periodic { v_min + v_period } else { sv_max }, v_max + v_res);
        }
        // A surface that becomes closed has its own bounds.
        if u_periodic && (u_max - u_min - u_period).abs() < precision::p_confusion() {
            (u_min, u_max) = (su_min, su_max);
        }
        if v_periodic && (v_max - v_min - v_period).abs() < precision::p_confusion() {
            (v_min, v_max) = (sv_min, sv_max);
        }
        surf
    } else {
        let surf = bt::surface_transformed(f)?;
        // The kinds of Geom_BoundedSurface.
        let Some(mut sb) =
            surf.filter(|s| matches!(s.as_ref(), Surface::BSpline(_) | Surface::Bezier(_) | Surface::RectangularTrimmed(_)))
        else {
            return Ok(f.clone());
        };
        let (su_min, su_max, _, sv_max) = sb.bounds();
        let (u_open, v_open) = (!sb.is_u_closed(), !sb.is_v_closed());
        // The first bound in v depends on the last one, as in OCCT.
        let done = [
            ext_u_min && u_open && !precision::is_infinite(su_min),
            ext_u_max && u_open && !precision::is_infinite(su_max),
            ext_v_min && v_open && !precision::is_infinite(sv_max),
            ext_v_max && v_open && !precision::is_infinite(sv_max),
        ];
        for (k, (in_u, after)) in [(true, false), (true, true), (false, false), (false, true)].into_iter().enumerate() {
            if done[k] {
                extend_surf_by_length(&mut sb, ext_val, 1, in_u, after)?;
            }
        }
        let (su_min, su_max, sv_min, sv_max) = sb.bounds();
        for (k, (own, new)) in [(&mut u_min, su_min), (&mut u_max, su_max), (&mut v_min, sv_min), (&mut v_max, sv_max)]
            .into_iter()
            .enumerate()
        {
            if done[k] {
                *own = new;
            }
        }
        sb
    };
    let mut extended = make_face_bounds(&surface, u_min, u_max, v_min, v_max, tol)?.face_result()?.clone();
    if f.orientation() == Orientation::Reversed {
        extended.reverse();
    }
    Ok(extended)
}
