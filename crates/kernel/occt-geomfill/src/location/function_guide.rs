// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomFill_FunctionGuide`: `G(w) - S(theta, v) = 0`, where `G` is the guide and `S` the surface that the section
//! makes when it turns about the path's tangent.

use std::sync::Arc;

use occt_brepadaptor::CurveAdaptor;
use occt_geom::{Curve, GeomCurve, GeomSurface, HCurve, SurfaceOfRevolution, TrimmedCurve};
use occt_gp::precision::confusion;
use occt_gp::{Ax1, Ax3, Dir, Pnt, Trsf, Vec3, XYZ};
use occt_math::function::{FunctionSet, FunctionSetWithDerivatives};
use occt_math::{Matrix, Vector};

use crate::location::guide::{fixed_frame, section_at};
use crate::section::SectionLaw;
use crate::{Error, Result};

pub struct FunctionGuide<'a> {
    the_guide: &'a CurveAdaptor,
    the_law: &'a mut dyn SectionLaw,
    the_const: Option<Curve>,
    first: f64,
    last: f64,
    the_u_on_s: f64,
    the_curve: Option<HCurve>,
    the_surface: Option<SurfaceOfRevolution>,
    centre: XYZ,
    dir: XYZ,
}

impl<'a> FunctionGuide<'a> {
    pub fn new(s: &'a mut dyn SectionLaw, c: &'a CurveAdaptor, param: f64) -> Result<Self> {
        let (constant, err) = s.is_constant();
        let the_const = if constant && err <= confusion() { Some(s.constant_section()?) } else { None };
        let (first, last) = the_const.as_ref().map_or((0.0, 0.0), |c| (c.first_parameter(), c.last_parameter()));
        Ok(Self {
            the_guide: c,
            the_law: s,
            the_const,
            first,
            last,
            the_u_on_s: param,
            the_curve: None,
            the_surface: None,
            centre: XYZ::default(),
            dir: XYZ::default(),
        })
    }

    /// Builds the surface of revolution about the axis `(c, d)`; `dx` is the section's x direction.
    pub fn set_param(&mut self, c: &Pnt, d: XYZ, dx: XYZ) -> Result<()> {
        self.centre = c.xyz();
        self.dir = d;
        let axis = Dir::from_xyz(d)?;
        let mut transfo = Trsf::default();
        transfo.set_transformation(&Ax3::new(*c, axis, Dir::from_xyz(dx)?)?, &fixed_frame()?);
        let mut curve = match &self.the_const {
            Some(k) => Curve::Trimmed(TrimmedCurve::with_defaults(k.clone(), self.first, self.last)?),
            None => section_at(self.the_law, self.the_u_on_s)?,
        };
        curve.transform(&transfo)?;
        let h: HCurve = Arc::new(curve);
        self.the_surface = Some(SurfaceOfRevolution::new(h.clone(), &Ax1::new(*c, axis)));
        self.the_curve = Some(h);
        Ok(())
    }

    /// The derivative by the path's parameter; as in OCCT only right for a constant section.
    pub fn deriv_t(&self, x: &Vector, d_centre: XYZ, d_dir: XYZ, f: &mut Vector) -> Result<bool> {
        let ds = self.ds_dt(x[2], x[3], d_centre, d_dir)?;
        let p = self.the_curve.as_ref().ok_or(Error::NullObject("GeomFill_FunctionGuide"))?.value(x[1])?;
        f[1] = p.x() - ds.x();
        f[2] = p.y() - ds.y();
        f[3] = p.z() - ds.z();
        Ok(true)
    }

    fn ds_dt(&self, u: f64, v: f64, dc: XYZ, d_dir: XYZ) -> Result<Vec3> {
        let mut q = self.the_curve.as_ref().ok_or(Error::NullObject("GeomFill_FunctionGuide"))?.value(v)?.xyz();
        let mut dq = XYZ::default();
        q.subtract(self.centre);
        dq.subtract(dc);
        let cross = (d_dir.crossed(q) + self.dir.crossed(dq)).multiplied(u.sin());
        let cos_u = u.cos();
        let dot = self.dir.multiplied(d_dir.dot(q) + self.dir.dot(dq)) + d_dir.multiplied(self.dir.dot(q)) + cross;
        dq.multiply(cos_u);
        dq += dot;
        dq += dc;
        Ok(Vec3::from_xyz(dq))
    }
}

impl FunctionSet for FunctionGuide<'_> {
    fn nb_variables(&self) -> i32 {
        3
    }
    fn nb_equations(&self) -> i32 {
        3
    }
    fn value(&mut self, x: &Vector, f: &mut Vector) -> bool {
        let Some(s) = &self.the_surface else { return false };
        let (Ok(p), Ok(p1)) = (self.the_guide.d0(x[1]), s.d0(x[2], x[3])) else { return false };
        f[1] = p.x() - p1.x();
        f[2] = p.y() - p1.y();
        f[3] = p.z() - p1.z();
        true
    }
}

impl FunctionSetWithDerivatives for FunctionGuide<'_> {
    fn derivatives(&mut self, x: &Vector, d: &mut Matrix) -> bool {
        let mut f = Vector::new(1, 3);
        self.values(x, &mut f, d)
    }
    fn values(&mut self, x: &Vector, f: &mut Vector, d: &mut Matrix) -> bool {
        let Some(s) = &self.the_surface else { return false };
        let (Ok(g), Ok(r)) = (self.the_guide.d1(x[1]), s.d1(x[2], x[3])) else { return false };
        let of = |p: XYZ| [p.x(), p.y(), p.z()];
        let (p, p1, dp, du, dv) = (of(g.p.xyz()), of(r.p.xyz()), of(g.d1.xyz()), of(r.d1u.xyz()), of(r.d1v.xyz()));
        for i in 0..3 {
            f[i as i32 + 1] = p[i] - p1[i];
            d[(i as i32 + 1, 1)] = dp[i];
            d[(i as i32 + 1, 2)] = -du[i];
            d[(i as i32 + 1, 3)] = -dv[i];
        }
        true
    }
}
