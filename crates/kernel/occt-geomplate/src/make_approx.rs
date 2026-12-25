// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GeomPlate_MakeApprox: a plate surface as a B-spline surface, with GeomPlate_PlateG0Criterion and
//! GeomPlate_PlateG1Criterion.

use crate::error::{Error, Result};
use crate::surface::PlateSurface;
use crate::vec::acute_angle;
use occt_approx2::adv_approx::DichoCutting;
use occt_approx2::advapp2var::{
    ApproxAFunc2Var, Context, Criterion, CriterionRepartition, CriterionType, EvalRequest, EvaluatorFunc2Var, IsoType, Patch, Tolerances,
};
use occt_approx2::Result as ApproxResult;
use occt_bspl::plib::eval_poly2var;
use occt_geom::{BSplineSurface, Shape};
use occt_gp::{Vec3, XY, XYZ};

/// GeomPlate_MakeApprox_Eval.
struct Eval<'a>(&'a PlateSurface);

impl EvaluatorFunc2Var for Eval<'_> {
    fn evaluate(&self, r: &EvalRequest, result: &mut [f64]) -> ApproxResult<i32> {
        if r.dimension != 3 {
            return Ok(1);
        }
        let on_u = r.favor_iso == 1;
        let ([c0, c1], [p0, p1]) = if on_u { (r.u_start_end, r.v_start_end) } else { (r.v_start_end, r.u_start_end) };
        let outside = r.const_param < c0 || r.const_param > c1 || r.parameters.iter().any(|p| *p < p0 || *p > p1);
        result.fill(0.);
        for (out, &par) in result.chunks_exact_mut(3).zip(r.parameters) {
            let (u, v) = if on_u { (r.const_param, par) } else { (par, r.const_param) };
            let failed = |_| occt_approx2::Error::Failure("GeomPlate_Surface");
            let x = match (r.u_order, r.v_order) {
                (0, 0) => self.0.d0(u, v).map_err(failed)?.xyz(),
                (1, 0) => self.0.d1(u, v).map_err(failed)?.d1u.xyz(),
                (0, 1) => self.0.d1(u, v).map_err(failed)?.d1v.xyz(),
                (2, 0) => self.0.d2(u, v).map_err(failed)?.d2u.xyz(),
                (1, 1) => self.0.d2(u, v).map_err(failed)?.d2uv.xyz(),
                (0, 2) => self.0.d2(u, v).map_err(failed)?.d2v.xyz(),
                // OCCT leaves derivatives of a higher order at 0.
                _ => continue,
            };
            out.copy_from_slice(&x.to_array());
        }
        Ok(if outside { 2 } else { 0 })
    }
}

/// The polynomial patch of the approximation, dense, and its box.
struct PatchPoly {
    coeffs: Vec<f64>,
    degree: (i32, i32),
    u: [f64; 2],
    v: [f64; 2],
}

impl PatchPoly {
    fn new(p: &Patch, c: &Context) -> ApproxResult<PatchPoly> {
        let equation = p.coefficients(1, c)?;
        let (nu, nv) = (p.nb_coeff_in_u(), p.nb_coeff_in_v());
        let coeffs = (0..nu).flat_map(|k1| &equation[3 * c.v_limit() * k1..][..3 * nv]).copied().collect();
        Ok(PatchPoly { coeffs, degree: (nu as i32 - 1, nv as i32 - 1), u: p.u_range(), v: p.v_range() })
    }

    /// The place of a point of the plane on (-1, 1), when it lies inside the patch.
    fn local(&self, p: &XY) -> Option<(f64, f64)> {
        let ([u0, u1], [v0, v1]) = (self.u, self.v);
        if !(u0 < p.x() && p.x() < u1 && v0 < p.y() && p.y() < v1) {
            return None;
        }
        Some(((2. * p.x() - u0 - u1) / (u1 - u0), (2. * p.y() - v0 - v1) / (v1 - v0)))
    }

    fn derivative(&self, (up, vp): (f64, f64), du: i32, dv: i32) -> XYZ {
        let mut digit = [0.0; 3];
        eval_poly2var(up, vp, du, dv, self.degree.0, self.degree.1, 3, &self.coeffs, &mut digit);
        XYZ::new(digit[0], digit[1], digit[2])
    }
}

/// GeomPlate_PlateG0Criterion: the distance of the approximation from given points.
#[derive(Clone, Debug)]
pub struct PlateG0Criterion {
    data: Vec<XY>,
    xyz: Vec<XYZ>,
    max_value: f64,
    kind: CriterionType,
    repartition: CriterionRepartition,
}

impl PlateG0Criterion {
    /// GeomPlate_PlateG0Criterion(Data, G0Data, Maximum): absolute and with a regular grid, as OCCT's defaults.
    pub fn new(data: Vec<XY>, g0_data: Vec<XYZ>, maximum: f64) -> Self {
        Self::with_type(data, g0_data, maximum, CriterionType::Absolute, CriterionRepartition::Regular)
    }
    pub fn with_type(data: Vec<XY>, g0_data: Vec<XYZ>, maximum: f64, kind: CriterionType, repartition: CriterionRepartition) -> Self {
        PlateG0Criterion { data, xyz: g0_data, max_value: maximum, kind, repartition }
    }
}

impl Criterion for PlateG0Criterion {
    fn value(&self, p: &mut Patch, c: &Context) -> ApproxResult<()> {
        let poly = PatchPoly::new(p, c)?;
        let mut dist = 0.;
        for (p2d, xyz) in self.data.iter().zip(&self.xyz) {
            let Some(place) = poly.local(p2d) else { continue };
            let d = poly.derivative(place, 0, 0).subtracted(*xyz);
            let dist_tmp = d.x() * d.x() + d.y() * d.y() + d.z() * d.z();
            if dist_tmp > dist {
                dist = dist_tmp;
            }
        }
        p.set_crit_value(f64::sqrt(dist));
        Ok(())
    }
    fn is_satisfied(&self, p: &Patch) -> bool {
        p.crit_value() < self.max_value
    }
    fn max_value(&self) -> f64 {
        self.max_value
    }
    fn kind(&self) -> CriterionType {
        self.kind
    }
    fn repartition(&self) -> CriterionRepartition {
        self.repartition
    }
}

/// GeomPlate_PlateG1Criterion: the angle between the approximation and given normals.
#[derive(Clone, Debug)]
pub struct PlateG1Criterion(PlateG0Criterion);

impl PlateG1Criterion {
    /// GeomPlate_PlateG1Criterion(Data, G1Data, Maximum), absolute and with a regular grid.
    pub fn new(data: Vec<XY>, g1_data: Vec<XYZ>, maximum: f64) -> Self {
        PlateG1Criterion(PlateG0Criterion::new(data, g1_data, maximum))
    }
    pub fn with_type(data: Vec<XY>, g1_data: Vec<XYZ>, maximum: f64, kind: CriterionType, repartition: CriterionRepartition) -> Self {
        PlateG1Criterion(PlateG0Criterion::with_type(data, g1_data, maximum, kind, repartition))
    }
}

impl Criterion for PlateG1Criterion {
    fn value(&self, p: &mut Patch, c: &Context) -> ApproxResult<()> {
        let poly = PatchPoly::new(p, c)?;
        let mut ang = 0.;
        for (p2d, normal) in self.0.data.iter().zip(&self.0.xyz) {
            let Some(place) = poly.local(p2d) else { continue };
            let v1s = Vec3(poly.derivative(place, 1, 0));
            let v2s = Vec3(poly.derivative(place, 0, 1));
            let a = acute_angle(&v1s.crossed(&v2s), &Vec3(*normal));
            if a > ang {
                ang = a;
            }
        }
        p.set_crit_value(ang);
        Ok(())
    }
    fn is_satisfied(&self, p: &Patch) -> bool {
        self.0.is_satisfied(p)
    }
    fn max_value(&self) -> f64 {
        self.0.max_value
    }
    fn kind(&self) -> CriterionType {
        self.0.kind
    }
    fn repartition(&self) -> CriterionRepartition {
        self.0.repartition
    }
}

/// GeomPlate_MakeApprox.
#[derive(Clone, Debug)]
pub struct MakeApprox {
    surface: BSplineSurface,
    app_error: f64,
    crit_error: f64,
}

impl MakeApprox {
    /// GeomPlate_MakeApprox(SurfPlate, PlateCrit, Tol3d, Nbmax, dgmax, Continuity, EnlargeCoeff). OCCT's defaults are C1 and
    /// 1.1.
    pub fn with_criterion(plate: &PlateSurface, crit: &dyn Criterion, tol3d: f64, nb_max: usize, dg_max: usize, continuity: Shape, enlarge_coeff: f64) -> Result<Self> {
        Self::perform(plate, Some(crit), 0, tol3d, nb_max, dg_max, continuity, enlarge_coeff)
    }

    /// GeomPlate_MakeApprox(SurfPlate, Tol3d, Nbmax, dgmax, dmax, CritOrder, Continuity, EnlargeCoeff). `crit_order` -1 is
    /// without a criterion, 0 looks at the distances from the constraints, 1 at the normals there. OCCT's defaults are 0, C1
    /// and 1.1.
    #[allow(clippy::too_many_arguments)]
    pub fn new(plate: &PlateSurface, tol3d: f64, nb_max: usize, dg_max: usize, dmax: f64, crit_order: i32, continuity: Shape, enlarge_coeff: f64) -> Result<Self> {
        let mut seq2d = vec![];
        let mut seq3d = vec![];
        if crit_order >= 0 {
            seq2d = plate.constraints();
            for p in &seq2d {
                seq3d.push(if crit_order == 0 {
                    plate.d0(p.x(), p.y())?.xyz()
                } else {
                    let d = plate.d1(p.x(), p.y())?;
                    d.d1u.crossed(&d.d1v).xyz()
                });
            }
        }
        let mut seuil = tol3d;
        if (0..=1).contains(&crit_order) && tol3d < 10. * dmax {
            seuil = 10. * dmax;
        }
        match crit_order {
            -1 => Self::perform(plate, None, 1, tol3d, nb_max, dg_max, continuity, enlarge_coeff),
            0 => Self::perform(plate, Some(&PlateG0Criterion::new(seq2d, seq3d, seuil)), 0, tol3d, nb_max, dg_max, continuity, enlarge_coeff),
            1 => Self::perform(plate, Some(&PlateG1Criterion::new(seq2d, seq3d, seuil)), 0, tol3d, nb_max, dg_max, continuity, enlarge_coeff),
            // OCCT computes nothing and gives back a null surface.
            _ => Err(Error::Construction("GeomPlate_MakeApprox: CritOrder")),
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn perform(
        plate: &PlateSurface,
        crit: Option<&dyn Criterion>,
        prec: i32,
        tol3d: f64,
        nb_max: usize,
        dg_max: usize,
        continuity: Shape,
        enlarge_coeff: f64,
    ) -> Result<Self> {
        let (u0, u1, v0, v1) = plate.real_bounds()?;
        let app = ApproxAFunc2Var::new(
            &Tolerances { nb_sub_spaces: [0, 0, 1], inside: [&[], &[], &[tol3d]], on_front: [&[], &[], &[[tol3d; 4]]] },
            [enlarge_coeff * u0, enlarge_coeff * v0],
            [enlarge_coeff * u1, enlarge_coeff * v1],
            IsoType::IsoV,
            [continuity, continuity],
            prec,
            [dg_max, dg_max],
            nb_max,
            &Eval(plate),
            crit,
            &DichoCutting,
            &DichoCutting,
        )?;
        Ok(MakeApprox {
            surface: app.surface(1)?.clone(),
            app_error: app.max_error(3, 1)?,
            crit_error: if crit.is_some() { app.crit_error(3, 1)? } else { 0. },
        })
    }

    /// Surface().
    pub fn surface(&self) -> &BSplineSurface {
        &self.surface
    }
    /// ApproxError(): the largest distance from the plate.
    pub fn approx_error(&self) -> f64 {
        self.app_error
    }
    /// CriterionError(): the largest value of the criterion.
    pub fn criterion_error(&self) -> f64 {
        self.crit_error
    }
}
