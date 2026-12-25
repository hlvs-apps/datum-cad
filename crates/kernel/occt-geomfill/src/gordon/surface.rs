// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GeomFill_Gordon: a B-spline surface through two families of curves that cross each other.

use occt_approx::bspl_compute_line::ParametrizationType;
use occt_approx::points_to_bspline;
use occt_approx::points_to_bspline_surface::approximate;
use occt_convert::geom_convert::curve_to_bspline_curve;
use occt_convert::ParameterisationType;
use occt_extrema2::grid_eval::{curve_grid_geom, surface_grid_geom};
use occt_geom::{BSplineCurve, BSplineSurface, Curve, GeomAdaptorCurve, GeomCurve, GeomSurface, HCurve, HSurface, Surface};
use occt_gp::precision::{confusion, p_confusion};
use occt_gp::Pnt;
use std::sync::Arc;

use super::network_surface::{network_surface, Network, NetworkStatus};
use super::preparation::NetworkPreparation;
use super::{column_means, row_means, Grid};
use crate::{Error, Result};

/// GeomFill_Gordon::ResultStatus
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum GordonStatus {
    #[default]
    NotStarted,
    Done,
    InvalidInput,
    ConversionFailed,
    IntersectionFailed,
    OrderingFailed,
    ReparametrizationFailed,
    CompatibilityFailed,
    CurveCompatibilityFailed,
    RationalReparametrizationFailed,
    SkinningFailed,
    ReferenceSurfaceFailed,
    KnotAlignmentFailed,
    RationalDegreeOverflow,
    RationalConstructionFailed,
    PeriodicityFailed,
    ApproximationFailed,
    ConstructionFailed,
}

impl From<NetworkStatus> for GordonStatus {
    fn from(s: NetworkStatus) -> Self {
        match s {
            NetworkStatus::Done => GordonStatus::Done,
            NetworkStatus::InvalidInput => GordonStatus::CompatibilityFailed,
            NetworkStatus::CurveCompatibilityFailed => GordonStatus::CurveCompatibilityFailed,
            NetworkStatus::SkinningFailed => GordonStatus::SkinningFailed,
            NetworkStatus::ReferenceSurfaceFailed => GordonStatus::ReferenceSurfaceFailed,
            NetworkStatus::KnotAlignmentFailed => GordonStatus::KnotAlignmentFailed,
            NetworkStatus::RationalDegreeOverflow => GordonStatus::RationalDegreeOverflow,
            NetworkStatus::RationalConstructionFailed => GordonStatus::RationalConstructionFailed,
            NetworkStatus::PeriodicityFailed => GordonStatus::PeriodicityFailed,
            NetworkStatus::NotStarted | NetworkStatus::ConstructionFailed => GordonStatus::ConstructionFailed,
        }
    }
}

/// GeomFill_Gordon::ApproximationMode
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ApproximationMode {
    /// A network that has no exact surface is a failure.
    #[default]
    ExactOnly,
    /// Then a surface through samples is tried.
    AllowApproximateFallback,
}

/// GeomFill_Gordon::BuildStage
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum BuildStage {
    #[default]
    NotStarted,
    InputConversion,
    ContactDiscovery,
    NetworkOrdering,
    Reparametrization,
    ExactConstruction,
    Validation,
    Approximation,
}

/// GeomFill_Gordon::BuildReport
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BuildReport {
    pub status: GordonStatus,
    pub failed_stage: BuildStage,
    pub is_approximate: bool,
    pub max_contact_gap: f64,
    pub max_reparametrization_deviation: f64,
    pub max_profile_deviation: f64,
    pub max_guide_deviation: f64,
    pub max_approximation_deviation: f64,
}

/// GeomFill_Gordon
#[derive(Clone, Debug)]
pub struct Gordon {
    profiles: Vec<BSplineCurve>,
    guides: Vec<BSplineCurve>,
    tolerance: f64,
    mode: ApproximationMode,
    report: BuildReport,
    surface: Option<BSplineSurface>,
}

type Failed = (GordonStatus, BuildStage);

impl Gordon {
    /// GeomFill_Gordon::Init: `profiles` run along U, `guides` along V.
    pub fn new(profiles: &[HCurve], guides: &[HCurve], tolerance: f64) -> Result<Self> {
        let convert = |curves: &[HCurve]| -> Result<Vec<BSplineCurve>> {
            curves.iter().map(|c| Ok(curve_to_bspline_curve(c, ParameterisationType::TgtThetaOver2)?)).collect()
        };
        // With too few curves perform() reports the input as invalid.
        let few = profiles.len() < 2 || guides.len() < 2;
        let (profiles, guides) = if few { (Vec::new(), Vec::new()) } else { (convert(profiles)?, convert(guides)?) };
        Ok(Gordon { profiles, guides, tolerance, mode: ApproximationMode::default(), report: BuildReport::default(), surface: None })
    }

    pub fn set_approximation_mode(&mut self, mode: ApproximationMode) {
        self.mode = mode;
    }

    pub fn is_done(&self) -> bool {
        self.report.status == GordonStatus::Done
    }

    pub fn report(&self) -> &BuildReport {
        &self.report
    }

    pub fn surface(&self) -> Result<&BSplineSurface> {
        self.surface.as_ref().filter(|_| self.is_done()).ok_or(Error::NotDone("GeomFill_Gordon::Surface"))
    }

    /// GeomFill_Gordon::Perform. How it ended is in [`Gordon::report`].
    pub fn perform(&mut self) -> Result<()> {
        self.report = BuildReport::default();
        self.surface = None;
        match self.build()? {
            Ok(surface) => {
                self.surface = Some(surface);
                self.report.status = GordonStatus::Done;
            }
            Err((status, stage)) => {
                self.report.status = status;
                self.report.failed_stage = stage;
            }
        }
        Ok(())
    }

    fn build(&mut self) -> Result<std::result::Result<BSplineSurface, Failed>> {
        if self.profiles.len() < 2 || self.guides.len() < 2 {
            return Ok(Err((GordonStatus::InvalidInput, BuildStage::InputConversion)));
        }
        let mut n = NetworkPreparation::new(self.profiles.clone(), self.guides.clone(), self.tolerance);
        if !n.convert_curves_to_unit_interval()? {
            return Ok(Err((GordonStatus::ConversionFailed, BuildStage::InputConversion)));
        }
        let Some(gap) = n.fill_intersection_parameters()? else {
            return Ok(Err((GordonStatus::IntersectionFailed, BuildStage::ContactDiscovery)));
        };
        self.report.max_contact_gap = gap;
        if !n.reorder_network()? {
            return Ok(Err((GordonStatus::OrderingFailed, BuildStage::NetworkOrdering)));
        }
        if n.normalize_intersection_parameters()?.is_none() {
            return Ok(Err((GordonStatus::CompatibilityFailed, BuildStage::NetworkOrdering)));
        }
        let allow = self.mode == ApproximationMode::AllowApproximateFallback;
        let Some(rebuild) = n.equalize_intersection_parameters(allow)? else {
            let rational = n.profiles.iter().chain(&n.guides).any(|c| c.is_rational());
            let status = if rational { GordonStatus::RationalReparametrizationFailed } else { GordonStatus::ReparametrizationFailed };
            return Ok(Err((status, BuildStage::Reparametrization)));
        };
        self.report.max_reparametrization_deviation = rebuild.max_deviation;
        let Some((u_closed, v_closed)) = n.normalize_intersection_parameters()? else {
            return Ok(Err((GordonStatus::CompatibilityFailed, BuildStage::Reparametrization)));
        };
        let guide_parameters = column_means(&n.profile_params);
        let profile_parameters = row_means(&n.guide_params);
        let network = Network {
            profiles: n.profiles.clone(),
            guides: n.guides.clone(),
            profile_parameters: profile_parameters.clone(),
            guide_parameters: guide_parameters.clone(),
            intersection_points: n.intersection_points()?,
            intersection_weights: n.intersection_weights()?,
            tolerance: self.tolerance,
            is_u_closed: u_closed || are_closed_curves(&n.profiles, self.tolerance)?,
            is_v_closed: v_closed,
        };
        let points = network.intersection_points.clone();
        match network_surface(network) {
            Ok(surface) => {
                self.report.max_profile_deviation = max_deviation(&surface, &n.profiles, &profile_parameters, true)?;
                self.report.max_guide_deviation = max_deviation(&surface, &n.guides, &guide_parameters, false)?;
                self.report.is_approximate = rebuild.approximated;
                if rebuild.approximated {
                    self.report.max_approximation_deviation = self.report.max_profile_deviation.max(self.report.max_guide_deviation);
                }
                Ok(Ok(surface))
            }
            Err(status) => {
                let status = GordonStatus::from(status);
                if !allow || !can_approximate_after(status) {
                    return Ok(Err((status, BuildStage::ExactConstruction)));
                }
                let Ok(surface) = approximate_network(&n.profiles, &n.guides, &points, self.tolerance) else {
                    return Ok(Err((GordonStatus::ApproximationFailed, BuildStage::Approximation)));
                };
                self.report.is_approximate = true;
                self.report.max_approximation_deviation =
                    max_deviation(&surface, &n.profiles, &profile_parameters, true)?.max(max_deviation(&surface, &n.guides, &guide_parameters, false)?);
                Ok(Ok(surface))
            }
        }
    }
}

/// Whether a surface through samples can still be made.
fn can_approximate_after(s: GordonStatus) -> bool {
    matches!(
        s,
        GordonStatus::CurveCompatibilityFailed
            | GordonStatus::SkinningFailed
            | GordonStatus::ReferenceSurfaceFailed
            | GordonStatus::KnotAlignmentFailed
            | GordonStatus::RationalDegreeOverflow
            | GordonStatus::RationalConstructionFailed
            | GordonStatus::ConstructionFailed
    )
}

fn are_closed_curves(curves: &[BSplineCurve], tolerance: f64) -> Result<bool> {
    let tolerance = tolerance.max(confusion());
    for c in curves {
        if c.d0(c.first_parameter())?.distance(&c.d0(c.last_parameter())?) > tolerance {
            return Ok(false);
        }
    }
    Ok(!curves.is_empty())
}

/// How many samples of a family of curves the approximate surface takes.
fn fallback_sample_count(curves: &[BSplineCurve]) -> usize {
    let most = curves.iter().map(|c| c.nb_poles() as usize).max().unwrap_or(0);
    most.max(curves.len()).max(2).max(BSplineCurve::max_degree() as usize / 2)
}

fn unit_parameters(n: usize) -> Vec<f64> {
    (0..n).map(|i| i as f64 / (n - 1) as f64).collect()
}

fn approximate_grid(points: &Grid<Pnt>, tolerance: f64) -> Result<BSplineSurface> {
    let rows: Vec<Vec<[f64; 3]>> = points.rows().iter().map(|r| r.iter().map(|p| [p.x(), p.y(), p.z()]).collect()).collect();
    Ok(approximate(
        &rows,
        ParametrizationType::IsoParametric,
        1,
        BSplineSurface::max_degree(),
        points_to_bspline::Shape::C1,
        tolerance.max(confusion()),
        false,
    )?)
}

fn sample(curves: &[BSplineCurve], parameters: &[f64]) -> Result<Grid<Pnt>> {
    let mut points = Vec::new();
    for c in curves {
        points.extend(curve_grid_geom(&Arc::new(Curve::BSpline(c.clone())), parameters)?);
    }
    Ok(Grid::from_rows(parameters.len(), points))
}

/// The sum of the three surfaces of the network, each of them near its samples.
fn approximate_network(profiles: &[BSplineCurve], guides: &[BSplineCurve], points: &Grid<Pnt>, tolerance: f64) -> Result<BSplineSurface> {
    let us = unit_parameters(fallback_sample_count(profiles));
    let vs = unit_parameters(fallback_sample_count(guides));
    let grids = [sample(profiles, &us)?.transposed(), sample(guides, &vs)?, points.clone()];
    let mut values = Vec::new();
    for g in &grids {
        let s: HSurface = Arc::new(Surface::BSpline(approximate_grid(g, tolerance)?));
        values.push(surface_grid_geom(&s, &us, &vs)?.pts);
    }
    let sum = values[0]
        .iter()
        .zip(&values[1])
        .zip(&values[2])
        .map(|((p, g), r)| Pnt::new(p.x() + g.x() - r.x(), p.y() + g.y() - r.y(), p.z() + g.z() - r.z()))
        .collect();
    approximate_grid(&Grid::from_rows(vs.len(), sum), tolerance)
}

/// The place of a parameter from 0 to 1 in a range of knots.
fn surface_parameter(knots: &[f64], unit: f64) -> f64 {
    match knots {
        [first, .., last] => first + unit * (last - first),
        _ => unit,
    }
}

/// The largest distance of the curves from their lines on the surface.
fn max_deviation(s: &BSplineSurface, curves: &[BSplineCurve], parameters: &[f64], are_profiles: bool) -> Result<f64> {
    let (along, across, degree) = if are_profiles { (s.u_knots(), s.v_knots(), s.u_degree()) } else { (s.v_knots(), s.u_knots(), s.v_degree()) };
    let mut max: f64 = 0.0;
    for (c, &fixed) in curves.iter().zip(parameters) {
        let h: HCurve = Arc::new(Curve::BSpline(c.clone()));
        let on_curve = GeomAdaptorCurve::new(&h)?;
        // OCCT maps the parameter of the line twice, here and at each sample.
        let fixed = surface_parameter(across, surface_parameter(across, fixed));
        let samples = c.degree() + degree;
        for k in c.knots().windows(2) {
            if k[1] - k[0] <= p_confusion() {
                continue;
            }
            for i in 0..=samples {
                let t = k[0] + i as f64 / samples as f64 * (k[1] - k[0]);
                let at = surface_parameter(along, t);
                let (u, v) = if are_profiles { (at, fixed) } else { (fixed, at) };
                max = max.max(on_curve.d0(t)?.distance(&s.d0(u, v)?));
            }
        }
    }
    Ok(max)
}
