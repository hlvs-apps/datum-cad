// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Private helpers ported from lower OCCT layers that are not yet exposed by
//! finished crates (recorded as follow-ups in `docs/occt-inttools.md`):
//! - `gce_make_circ_3p`: `gce_MakeCirc.cxx` (`gce_MakeCirc(P1, P2, P3)`)
//! - `cmin` / `cmax` matching C++ `std::min` / `std::max` NaN semantics.

use occt_extrema2::ext_elc::ExtElC;
use occt_gp::{gp, Ax1, Ax2, Circ, Dir, Lin, Pnt, Vec3, XYZ};

#[inline]
pub(crate) fn cmin(a: f64, b: f64) -> f64 {
    if b < a { b } else { a }
}

#[inline]
pub(crate) fn cmax(a: f64, b: f64) -> f64 {
    if a < b { b } else { a }
}

#[inline]
pub(crate) fn dir_nc(x: f64, y: f64, z: f64) -> Dir {
    Dir::from_xyz_unchecked(XYZ::new(x, y, z))
}

/// Port of `gce_MakeCirc(P1, P2, P3)` from `gce_MakeCirc.cxx`.
/// Returns `Ok(circ)` on `gce_Done`, or `Err(status)` where status is:
/// - 1: `gce_ConfusedPoints`
/// - 2: `gce_ColinearPoints`
/// - 3: `gce_IntersectionError`
pub(crate) fn gce_make_circ_3p(p1: &Pnt, p2: &Pnt, p3: &Pnt) -> std::result::Result<Circ, i32> {
    let a_resolution = gp::resolution();
    let dist1 = p1.distance(p2);
    let dist2 = p1.distance(p3);
    let dist3 = p2.distance(p3);
    if dist1 < a_resolution && dist2 < a_resolution && dist3 < a_resolution {
        let ax2 = Ax2::new(*p1, dir_nc(1.0, 0.0, 0.0), dir_nc(0.0, 0.0, 1.0))
            .unwrap_or_else(|_| Ax2::default());
        return Circ::new(ax2, 0.0).map_err(|_| 3);
    }
    if dist1 < a_resolution || dist2 < a_resolution {
        return Err(1); // gce_ConfusedPoints
    }
    let (x1, y1, z1) = p1.coord();
    let (x2, y2, z2) = p2.coord();
    let (x3, y3, z3) = p3.coord();
    let mut dir1 = Dir::new(x2 - x1, y2 - y1, z2 - z1).map_err(|_| 2)?;
    let vdir2 = Vec3::new(x3 - x2, y3 - y2, z3 - z2);
    let an_ax1 = Ax1::new(*p1, dir1);
    let a_l12 = Lin::new(an_ax1);
    if a_l12.distance(p3) < a_resolution {
        return Err(2); // gce_ColinearPoints
    }
    let vdir1 = Vec3::from_dir(&dir1);
    let vdir3 = vdir1.crossed(&vdir2);
    if vdir3.square_magnitude() < a_resolution {
        return Err(2); // gce_ColinearPoints
    }
    let dir3 = Dir::from_vec(vdir3).map_err(|_| 2)?;
    let d1 = dir1.crossed(&dir3).map_err(|_| 3)?;
    let l1 = Lin::new(Ax1::new(Pnt::from_xyz((p1.xyz() + p2.xyz()).divided(2.0)), d1));
    let d2 = vdir2.crossed(&Vec3::from_dir(&dir3));
    let d2 = Dir::from_vec(d2).map_err(|_| 3)?;
    let l2 = Lin::new(Ax1::new(Pnt::from_xyz((p3.xyz() + p2.xyz()).divided(2.0)), d2));

    let distmin = ExtElC::lin_lin(&l1, &l2);
    if !distmin.done || distmin.parallel || distmin.pts.is_empty() {
        return Err(3); // gce_IntersectionError
    }
    let mut the_dist = f64::MAX;
    let mut p_int = Pnt::default();
    for (i, (pon1, pon2)) in distmin.pts.iter().enumerate() {
        if distmin.sq[i] < the_dist {
            the_dist = distmin.sq[i];
            p_int = Pnt::from_xyz((pon1.value().xyz() + pon2.value().xyz()).divided(2.0));
        }
    }
    let d_1 = p1.distance(&p_int);
    let d_2 = p2.distance(&p_int);
    let d_3 = p3.distance(&p_int);
    let (px, py, pz) = p_int.coord();
    if d_1 < a_resolution {
        let ax2 = Ax2::new(p_int, dir_nc(1.0, 0.0, 0.0), dir_nc(0.0, 0.0, 1.0))
            .unwrap_or_else(|_| Ax2::default());
        return Circ::new(ax2, 0.0).map_err(|_| 3);
    }
    dir1 = Dir::new(x1 - px, y1 - py, z1 - pz).map_err(|_| 3)?;
    let ax2 = Ax2::new(p_int, dir3, dir1).map_err(|_| 3)?;
    Circ::new(ax2, (d_1 + d_2 + d_3) / 3.0).map_err(|_| 3)
}
