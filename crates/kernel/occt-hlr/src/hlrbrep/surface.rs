// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of `HLRBRep_Surface` with `HLRBRep_SurfaceTool`, and of `HLRBRep_SLProps` as far as the hiding asks for it.

use super::curve::HlrCurve;
use crate::hlralgo::Projector;
use crate::{Error, Result};
use occt_brepadaptor::{BRepAdaptorSurface, SurfaceAdaptor};
use occt_brepbuilder2::brep_lib::regularity::cslib_normal;
use occt_geom::{CurveType, SurfaceType};
use occt_gp::{Dir, Pln, Pnt, Vec3};
use occt_gprop::p_equation::PEquation;
use occt_topo::Face;
use std::sync::Arc;

/// HLRBRep_Surface
#[derive(Clone)]
pub struct HlrSurface {
    face: Face,
    surf: SurfaceAdaptor,
    typ: SurfaceType,
    proj: Arc<Projector>,
}

impl HlrSurface {
    /// Surface(F)
    pub fn new(f: &Face) -> Result<Self> {
        let surf = BRepAdaptorSurface::new(f, true)?.to_surface();
        let typ = match surf.get_type()? {
            t @ (SurfaceType::Plane
            | SurfaceType::Cylinder
            | SurfaceType::Cone
            | SurfaceType::Sphere
            | SurfaceType::Torus
            | SurfaceType::BSplineSurface) => t,
            SurfaceType::BezierSurface if surf.u_degree()? == 1 && surf.v_degree()? == 1 => SurfaceType::Plane,
            SurfaceType::BezierSurface => SurfaceType::BezierSurface,
            _ => SurfaceType::OtherSurface,
        };
        Ok(HlrSurface { face: f.clone(), surf, typ, proj: Arc::new(Projector::default()) })
    }
    pub fn set_projector(&mut self, p: &Arc<Projector>) {
        self.proj = p.clone();
    }
    pub fn face(&self) -> &Face {
        &self.face
    }
    pub fn surface(&self) -> &SurfaceAdaptor {
        &self.surf
    }
    pub fn get_type(&self) -> SurfaceType {
        self.typ
    }

    /// SideRowsOfPoles(tol, nbuPoles, nbvPoles, Pnt): does a surface with these poles (row-major) show as a line?
    fn side_rows_of_poles(&self, tol: f64, nbu: usize, nbv: usize, poles: &[Pnt]) -> Result<bool> {
        let t = self.proj.transformation();
        let p: Vec<Pnt> = poles.iter().map(|p| p.transformed(t)).collect();
        let same = |a: &Pnt, b: &Pnt| (a.x() - b.x()).abs() < tol && (a.y() - b.y()).abs() < tol;
        if (0..nbu).all(|iu| (1..nbv).all(|iv| same(&p[iu * nbv + iv], &p[iu * nbv]))) {
            return Ok(true);
        }
        if (0..nbv).all(|iv| (1..nbu).all(|iu| same(&p[iu * nbv + iv], &p[iv]))) {
            return Ok(true);
        }
        let plane = PEquation::new(&p, tol).and_then(|e| e.plane()).map_err(|_| Error::NotDone("GProp_PEquation"))?;
        Ok(plane.is_some_and(|pl| pl.axis().direction().z().abs() < 0.0001))
    }

    /// IsSide(tolF, toler): is the surface seen from the side, as a line?
    pub fn is_side(&self, tol_f: f64, toler: f64) -> Result<bool> {
        let t = self.proj.transformation();
        let persp = self.proj.perspective();
        match self.typ {
            SurfaceType::Plane => {
                let pl = self.plane()?;
                let pt = pl.axis().location().transformed(t);
                let mut d = Vec3::from_dir(pl.axis().direction());
                d.transform(t);
                let r = if persp {
                    d.z() * self.proj.focus()? - (d.x() * pt.x() + d.y() * pt.y() + d.z() * pt.z())
                } else {
                    d.z()
                };
                Ok(r.abs() < toler)
            }
            SurfaceType::Cylinder if !persp => {
                let mut d = Vec3::from_dir(self.surf.cylinder()?.axis().direction());
                d.transform(t);
                Ok((d.x() * d.x() + d.y() * d.y()).sqrt() < toler)
            }
            SurfaceType::Cone if persp => {
                let pt = self.surf.cone()?.apex().transformed(t);
                Ok(pt.distance(&Pnt::new(0.0, 0.0, self.proj.focus()?)) <= 0.001)
            }
            SurfaceType::BezierSurface if !persp => {
                let b = self.surf.bezier()?;
                self.side_rows_of_poles(tol_f, b.nb_u_poles() as usize, b.nb_v_poles() as usize, b.poles())
            }
            SurfaceType::BSplineSurface if !persp => {
                let b = self.surf.bspline()?;
                self.side_rows_of_poles(tol_f, b.nb_u_poles() as usize, b.nb_v_poles() as usize, b.poles())
            }
            _ => Ok(false),
        }
    }

    /// IsAbove(back, A, tol): does the whole curve lie on the seen side of a plane?
    pub fn is_above(&self, back: bool, a: &HlrCurve, tol: f64) -> Result<bool> {
        const NB_PNT: i32 = 30;
        if self.typ != SurfaceType::Plane {
            return Ok(false);
        }
        let (ca, cb, cc, cd) = self.plane()?.coefficients();
        let below = |u: f64| -> Result<bool> {
            let p = a.value_3d(u)?;
            let mut dd = ca * p.x() + cb * p.y() + cc * p.z() + cd;
            if back {
                dd = -dd;
            }
            Ok(dd < -tol)
        };
        let u1 = a.parameter_3d(a.first_parameter_2d());
        let u2 = a.parameter_3d(a.last_parameter_2d());
        if below(u1)? {
            return Ok(false);
        }
        if a.get_type() != CurveType::Line {
            let mut u = u1;
            let step = (u2 - u1) / (NB_PNT + 1) as f64;
            for _ in 1..=NB_PNT {
                u += step;
                if below(u)? {
                    return Ok(false);
                }
            }
        }
        Ok(!below(u2)?)
    }

    /// Plane()
    pub fn plane(&self) -> Result<Pln> {
        if self.surf.get_type()? == SurfaceType::BezierSurface {
            let d = self.surf.d1(0.5, 0.5)?;
            return Ok(Pln::from_pnt_dir(d.p, Dir::from_vec(d.d1u.crossed(&d.d1v))?));
        }
        Ok(self.surf.plane()?)
    }

    /// The normal at (U, V) as HLRBRep_SLProps(2, Epsilon(1.)) gives it; None where it is not defined.
    pub fn normal(&self, u: f64, v: f64) -> Result<Option<Dir>> {
        let d = self.surf.d2(u, v)?;
        cslib_normal(&d.d1u, &d.d1v, occt_math::epsilon(1.0)).map_err(|_| Error::DomainError("CSLib::Normal"))
    }
}
