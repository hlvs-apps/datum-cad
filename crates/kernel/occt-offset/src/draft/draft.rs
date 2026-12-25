// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `Draft.{hxx,cxx}`: the draft angle of a face.

use occt_geom::Surface;
use occt_gp::{elslib, precision, Dir, Vec3};
use occt_topo::brep::tool as bt;
use occt_topo::{Face, Orientation};

use crate::error::{Error, Result};

/// `Draft::Angle`: the draft angle of the face in the direction `d`. The face must lie on a plane, or on a cylinder or
/// a
/// cone whose axis has that direction.
pub fn angle(f: &Face, d: &Dir) -> Result<f64> {
    const NAME: &str = "Draft::Angle";
    let (surface, lo) = bt::surface(f);
    let mut s = surface.ok_or(Error::NullObject(NAME))?;
    if let Surface::RectangularTrimmed(t) = s.as_ref() {
        s = t.basis_surface().clone();
    }
    let s = s.transformed(lo.transformation())?;
    let along_axis = |axis: &Dir| {
        if d.dot(axis).abs() <= 1.0 - precision::angular() {
            return Err(Error::Domain(NAME));
        }
        Ok(())
    };
    match &s {
        Surface::Plane(p) => {
            let ax3 = p.position();
            let mut normale = Vec3::from_dir(ax3.direction());
            if !ax3.direct() {
                normale.reverse();
            }
            if f.orientation() == Orientation::Reversed {
                normale.reverse();
            }
            Ok(normale.dot(&Vec3::from_dir(d)).asin())
        }
        Surface::Cylinder(cy) => {
            along_axis(cy.position().direction())?;
            Ok(0.0)
        }
        Surface::Cone(co) => {
            along_axis(co.position().direction())?;
            let (umin, umax, vmin, vmax) = occt_bnd::brep_bnd_lib::uv_bounds(f)?;
            let co = co.cone()?;
            let (_, mut d1u, d1v) = elslib::d1_cone(umin + umax / 2.0, vmin + vmax / 2.0, &co);
            d1u.cross(&d1v);
            d1u.normalize()?;
            if f.orientation() == Orientation::Reversed {
                d1u.reverse();
            }
            Ok(d1u.dot(&Vec3::from_dir(d)).asin())
        }
        _ => Err(Error::Domain(NAME)),
    }
}
