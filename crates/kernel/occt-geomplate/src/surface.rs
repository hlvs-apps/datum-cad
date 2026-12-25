// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GeomPlate_Surface: an initial surface plus the deformation that a plate gives it.
//!
//! OCCT derives it from Geom_Surface. Only its values and derivatives are of use there: iso curves are null, a
//! transformation does nothing, and D3 raises an exception. So it is no kind of `occt_geom::Surface` here.

use crate::error::{Error, Result};
use crate::plate::Plate;
use occt_geom::{GeomSurface, HSurface, SurfD1, SurfD2};
use occt_gp::{Pnt, Vec3, XY};

/// GeomPlate_Surface.
#[derive(Clone, Debug)]
pub struct PlateSurface {
    surfinter: Plate,
    surfinit: HSurface,
    /// Umin, Umax, Vmin, Vmax
    bounds: [f64; 4],
}

impl PlateSurface {
    /// GeomPlate_Surface(Surfinit, Surfinter).
    pub fn new(surfinit: HSurface, surfinter: Plate) -> PlateSurface {
        PlateSurface { surfinter, surfinit, bounds: [0.0; 4] }
    }

    pub fn d0(&self, u: f64, v: f64) -> Result<Pnt> {
        let s = self.surfinit.d0(u, v)?;
        Ok(Pnt(self.surfinter.evaluate(XY::new(u, v)) + s.xyz()))
    }

    pub fn d1(&self, u: f64, v: f64) -> Result<SurfD1> {
        let s = self.surfinit.d1(u, v)?;
        let [p, du, dv] = self.surfinter.evaluate_derivatives(XY::new(u, v), [(0, 0), (1, 0), (0, 1)]);
        Ok(SurfD1 { p: Pnt(p + s.p.xyz()), d1u: Vec3(s.d1u.xyz() + du), d1v: Vec3(s.d1v.xyz() + dv) })
    }

    pub fn d2(&self, u: f64, v: f64) -> Result<SurfD2> {
        let s = self.surfinit.d2(u, v)?;
        let orders = [(0, 0), (1, 0), (0, 1), (2, 0), (0, 2), (1, 1)];
        let [p, du, dv, duu, dvv, duv] = self.surfinter.evaluate_derivatives(XY::new(u, v), orders);
        Ok(SurfD2 {
            p: Pnt(p + s.p.xyz()),
            d1u: Vec3(s.d1u.xyz() + du),
            d1v: Vec3(s.d1v.xyz() + dv),
            d2u: Vec3(s.d2u.xyz() + duu),
            d2v: Vec3(s.d2v.xyz() + dvv),
            d2uv: Vec3(s.d2uv.xyz() + duv),
        })
    }

    /// CallSurfinit().
    pub fn surfinit(&self) -> &HSurface {
        &self.surfinit
    }

    pub fn plate(&self) -> &Plate {
        &self.surfinter
    }

    /// SetBounds(Umin, Umax, Vmin, Vmax).
    pub fn set_bounds(&mut self, umin: f64, umax: f64, vmin: f64, vmax: f64) -> Result<()> {
        if umin > umax || vmin > vmax {
            return Err(Error::Failure("Bounds haven't the good sense"));
        }
        if umin == umax || vmin == vmax {
            return Err(Error::Failure("Bounds are equal"));
        }
        self.bounds = [umin, umax, vmin, vmax];
        Ok(())
    }

    /// Bounds(U1, U2, V1, V2).
    pub fn bounds(&self) -> (f64, f64, f64, f64) {
        let [u1, u2, v1, v2] = self.bounds;
        (u1, u2, v1, v2)
    }

    /// RealBounds(U1, U2, V1, V2): the box of the constraints.
    pub fn real_bounds(&self) -> Result<(f64, f64, f64, f64)> {
        self.surfinter.uv_box()
    }

    /// Constraints(Seq): the places of the constraints on the value.
    pub fn constraints(&self) -> Vec<XY> {
        self.surfinter.uv_constraints()
    }
}
