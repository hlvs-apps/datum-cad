// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `StepToGeom`: points, curves and surfaces of a file as geometry. `None`: OCCT gives back a null handle.
//!
//! `Geom_CartesianPoint`, `Geom_Direction`, `Geom_VectorWithMagnitude` and the placements are the values of `occt_gp` they
//! hold. `MakeYprRotation` is left out: it belongs to the kinematics.

use std::borrow::Cow;
use std::f64::consts::PI;
use std::sync::Arc;

use crate::entities::step_geom as sg;
use crate::entities::{EntityClass, Grid, Handle, Logical, Ref};
use crate::error::{OrNull, Result, StepError};
use crate::step_data::{MemberClass, SelectMember, StepFactors, StepModel};
use occt_bspl::{bsplclib, epsilon};
use occt_brepbuilder2::brep_lib::make_face;
use occt_convert::ParameterisationType;
use occt_geom::geom2d::{
    BSplineCurve2d, Circle2d, Curve2d, Ellipse2d, GeomCurve2d, Hyperbola2d, Line2d, Parabola2d, TrimmedCurve2d,
};
use occt_geom::{
    BSplineCurve, BSplineSurface, Circle, ConicalSurface, Curve, CylindricalSurface, Ellipse, GeomCurve, GeomSurface, HCurve,
    Hyperbola, Line, OffsetCurve, OffsetSurface, Parabola, Plane, RectangularTrimmedSurface, Shape as Continuity,
    SphericalSurface, Surface, SurfaceOfLinearExtrusion, SurfaceOfRevolution, ToroidalSurface, TrimmedCurve,
};
use occt_gp::{
    gp, precision, Ax1, Ax2, Ax22d, Ax2d, Ax3, Dir, Dir2d, Lin, Pnt, Pnt2d, Trsf, Trsf2d, Vec2d, Vec3, XY, XYZ,
};
use occt_shapeanalysis::shape_analysis::ShapeAnalysisCurve;
use occt_topo::brep::tool as bt;
use occt_topo::{Face, ShapeEnum};

/// How many curves, or surfaces, may be made of one another. OCCT only sees one that is made of itself, and runs out of
/// stack when two are made of each other.
const DEEPEST: usize = 200;

/// The curve that a curve is made of.
fn basis_curve(model: &StepModel, c: Ref<sg::Curve>) -> Handle<sg::Curve> {
    if let Some(t) = model.get::<sg::TrimmedCurve>(c) {
        t.basis_curve
    } else if let Some(r) = model.get::<sg::CurveReplica>(c) {
        r.parent_curve
    } else if let Some(o) = model.get::<sg::OffsetCurve3d>(c) {
        o.basis_curve
    } else {
        model.get::<sg::SurfaceCurve>(c)?.curve3d
    }
}

fn basis_surface(model: &StepModel, s: Ref<sg::Surface>) -> Handle<sg::Surface> {
    if let Some(t) = model.get::<sg::RectangularTrimmedSurface>(s) {
        t.basis_surface
    } else if let Some(o) = model.get::<sg::OffsetSurface>(s) {
        o.basis_surface
    } else {
        model.get::<sg::SurfaceReplica>(s)?.parent_surface
    }
}

pub(crate) fn is_too_deep<T>(first: Ref<T>, next: impl Fn(Ref<T>) -> Handle<T>) -> bool {
    std::iter::successors(Some(first), |&c| next(c)).nth(DEEPEST).is_some()
}

/// What `catch (Standard_Failure const&)` does: no result. What is not ported does not hide behind it.
pub(crate) fn caught<T>(made: Result<Option<T>>) -> Result<Option<T>> {
    match made {
        Err(e) if !e.is_unported() => Ok(None),
        made => made,
    }
}

/// `StepToGeom::MakeAxis1Placement`.
pub fn make_axis1_placement(model: &StepModel, a: Ref<sg::Axis1Placement>, factors: &StepFactors) -> Result<Option<Ax1>> {
    let a = &model[a];
    let Some(p) = make_point(model, a.location, factors) else { return Ok(None) };
    Ok(Some(Ax1::new(p, make_dir(model, a.axis)?.unwrap_or(Dir::DZ))))
}

/// `StepToGeom::MakeAxis2Placement`.
pub fn make_axis2_placement(model: &StepModel, a: Ref<sg::Axis2Placement3d>, factors: &StepFactors) -> Result<Option<Ax2>> {
    let a = &model[a];
    let Some(p) = make_point(model, a.location, factors) else { return Ok(None) };
    let n = make_dir(model, a.axis)?.unwrap_or(Dir::DZ);
    let ax2 = match make_dir(model, a.ref_direction)? {
        Some(vx) if !n.is_parallel(&vx, precision::angular()) => Ax2::new(p, n, vx)?,
        _ => Ax2::from_pnt_dir(p, n),
    };
    axes_of_placement(&ax2)
}

/// What `Geom_Axis2Placement::Ax2` gives back: it computes the axes again.
fn axes_of_placement(a: &Ax2) -> Result<Option<Ax2>> {
    Ok(Some(Ax2::new(*a.location(), *a.direction(), *a.x_direction())?))
}

/// `StepToGeom::MakeAxis2Placement(StepGeom_SuParameters)`.
pub fn make_axis2_placement_su(model: &StepModel, p: Ref<sg::SuParameters>) -> Result<Option<Ax2>> {
    let sp = &model[p];
    let loc_x = sp.a * sp.gamma.cos() + sp.b * sp.gamma.sin() * sp.alpha.sin();
    let loc_y = sp.a * sp.gamma.sin() - sp.b * sp.gamma.cos() * sp.alpha.sin();
    let loc_z = sp.c + sp.b * sp.alpha.cos();
    let axis_x = sp.gamma.sin() * sp.alpha.sin();
    let axis_y = -sp.gamma.cos() * sp.alpha.sin();
    let axis_z = sp.alpha.cos();
    let dir_x = sp.gamma.cos() * sp.beta.cos() - sp.gamma.sin() * sp.alpha.cos() * sp.beta.sin();
    let dir_y = sp.gamma.sin() * sp.beta.cos() + sp.gamma.cos() * sp.alpha.cos() * sp.beta.sin();
    let dir_z = sp.alpha.sin() * sp.beta.sin();
    let axis = Dir::new(axis_x, axis_y, axis_z)?;
    axes_of_placement(&Ax2::new(Pnt::new(loc_x, loc_y, loc_z), axis, Dir::new(dir_x, dir_y, dir_z)?)?)
}

/// `StepToGeom::MakeAxisPlacement`.
pub fn make_axis_placement(model: &StepModel, a: Ref<sg::Axis2Placement2d>, factors: &StepFactors) -> Result<Option<Ax2d>> {
    let a = &model[a];
    let Some(p) = make_point2d(model, a.location, factors)? else { return Ok(None) };
    let vx = match a.ref_direction {
        Some(d) => make_direction2d(model, d)?,
        None => None,
    };
    let vx = match vx {
        Some(vx) => vx,
        None => Dir2d::new(1., 0.)?,
    };
    Ok(Some(Ax2d::new(p, vx)))
}

/// The knots 0, 1, 2 and so on, with the multiplicity of the first and the last one.
fn uniform_knots(nb: i32, ends: i32) -> Option<(Vec<i32>, Vec<f64>)> {
    if nb < 1 {
        return None;
    }
    let mut mults = vec![1; nb as usize];
    mults[0] = ends;
    mults[nb as usize - 1] = ends;
    Some((mults, (0..nb).map(f64::from).collect()))
}

/// What `StepGeom_BSplineCurveWithKnots` and the rational one hold, also for the curves that OCCT turns into them.
struct SplineData<'a> {
    base: &'a sg::BSplineCurve,
    mults: Cow<'a, [i32]>,
    knots: Cow<'a, [f64]>,
    /// The curve is rational.
    weights: Option<&'a [f64]>,
}

/// The data of a B-spline curve with knots. `None`: a curve of another class.
fn spline_data(model: &StepModel, c: Ref<sg::BSplineCurve>) -> Option<SplineData<'_>> {
    let base = &model[c];
    if let Some(b) = model.get::<sg::BSplineCurveWithKnotsAndRationalBSplineCurve>(c) {
        let (mults, knots) = (b.knot_multiplicities[..].into(), b.knots[..].into());
        return Some(SplineData { base, mults, knots, weights: Some(&b.weights_data) });
    }
    let b = model.get::<sg::BSplineCurveWithKnots>(c)?;
    Some(SplineData { base, mults: b.knot_multiplicities[..].into(), knots: b.knots[..].into(), weights: None })
}

/// The same for the curves whose knots follow from their class: Bezier, uniform and quasi-uniform ones.
fn implied_spline_data(model: &StepModel, c: Ref<sg::BSplineCurve>) -> Option<SplineData<'_>> {
    let base = &model[c];
    let degree = base.degree;
    if !(1..=bsplclib::max_degree()).contains(&degree) {
        return None;
    }
    let nb = i32::try_from(base.control_points_list.len()).ok()?;
    let (uniform, quasi) = (nb + degree + 1, nb - degree + 1);
    let ((mults, knots), weights) = if model.is_kind(c, sg::BezierCurve::CLASS) {
        (uniform_knots(2, degree + 1)?, None)
    } else if model.is_kind(c, sg::UniformCurve::CLASS) {
        (uniform_knots(uniform, 1)?, None)
    } else if model.is_kind(c, sg::QuasiUniformCurve::CLASS) {
        (uniform_knots(quasi, degree + 1)?, None)
    } else if let Some(r) = model.get::<sg::UniformCurveAndRationalBSplineCurve>(c) {
        (uniform_knots(uniform, 1)?, Some(&r.weights_data[..]))
    } else {
        let r = model.get::<sg::QuasiUniformCurveAndRationalBSplineCurve>(c)?;
        (uniform_knots(quasi, degree + 1)?, Some(&r.weights_data[..]))
    };
    Some(SplineData { base, mults: mults.into(), knots: knots.into(), weights })
}

/// `StepToGeom::MakeBoundedCurve`.
pub fn make_bounded_curve(model: &StepModel, c: Ref<sg::BoundedCurve>, factors: &StepFactors) -> Result<Option<Curve>> {
    if let Some(b) = model.cast::<sg::BSplineCurve>(c) {
        let data = spline_data(model, b).or_else(|| implied_spline_data(model, b));
        return Ok(make_spline(model, data, factors)?.map(Curve::BSpline));
    }
    if let Some(t) = model.cast(c) {
        return Ok(make_trimmed_curve(model, t, factors)?.map(Curve::Trimmed));
    }
    if let Some(p) = model.cast(c) {
        return Ok(make_polyline(model, p, factors)?.map(Curve::BSpline));
    }
    Ok(None)
}

/// `StepToGeom::MakeBoundedCurve2d`.
pub fn make_bounded_curve2d(model: &StepModel, c: Ref<sg::BoundedCurve>, factors: &StepFactors) -> Result<Option<Curve2d>> {
    let made = if let Some(b) = model.cast(c) {
        make_bspline_curve2d(model, b, factors)?
    } else if let Some(t) = model.cast(c) {
        make_trimmed_curve2d(model, t, factors)?
    } else if let Some(p) = model.cast(c) {
        make_polyline2d(model, p, factors)?
    } else {
        None
    };
    Ok(made.map(Curve2d::BSpline))
}

/// What differs between the two instances of `MakeBSplineCurveCommon`.
trait Spline: Sized {
    type Point;
    fn point(model: &StepModel, p: Handle<sg::CartesianPoint>, factors: &StepFactors) -> Result<Option<Self::Point>>;
    fn is_valid(p: &Self::Point) -> bool;
    /// Poles, weights, knots, multiplicities, degree, whether it is periodic.
    fn make(p: Vec<Self::Point>, w: Option<Vec<f64>>, k: Vec<f64>, m: Vec<i32>, deg: i32, per: bool) -> Result<Self>;
    fn close(&mut self);
}

impl Spline for BSplineCurve {
    type Point = Pnt;
    fn point(model: &StepModel, p: Handle<sg::CartesianPoint>, factors: &StepFactors) -> Result<Option<Pnt>> {
        Ok(make_point(model, p, factors))
    }
    fn is_valid(p: &Pnt) -> bool {
        is_valid_point(p)
    }
    fn make(p: Vec<Pnt>, w: Option<Vec<f64>>, k: Vec<f64>, m: Vec<i32>, deg: i32, per: bool) -> Result<Self> {
        Ok(match w {
            Some(w) => Self::new_rational(p, w, k, m, deg, per, true)?,
            None => Self::new(p, k, m, deg, per)?,
        })
    }
    fn close(&mut self) {
        if self.degree() > 1 && self.is_closed() {
            self.set_periodic();
        }
    }
}

impl Spline for BSplineCurve2d {
    type Point = Pnt2d;
    fn point(model: &StepModel, p: Handle<sg::CartesianPoint>, factors: &StepFactors) -> Result<Option<Pnt2d>> {
        make_point2d(model, p, factors)
    }
    fn is_valid(p: &Pnt2d) -> bool {
        is_valid_point2d(p)
    }
    fn make(p: Vec<Pnt2d>, w: Option<Vec<f64>>, k: Vec<f64>, m: Vec<i32>, deg: i32, per: bool) -> Result<Self> {
        Ok(match w {
            Some(w) => Self::new_rational(p, w, k, m, deg, per)?,
            None => Self::new(p, k, m, deg, per)?,
        })
    }
    fn close(&mut self) {
        if self.degree() > 1 && self.is_closed() {
            self.set_periodic();
        }
    }
}

/// `StepToGeom.cxx MakeBSplineCurveCommon`.
fn make_spline<S: Spline>(model: &StepModel, data: Option<SplineData>, factors: &StepFactors) -> Result<Option<S>> {
    let Some(SplineData { base, mults, knots, weights }) = data else { return Ok(None) };
    let (degree, points) = (base.degree, &base.control_points_list);
    let nb_poles = points.len();
    if mults.len() != knots.len() || !(1..=bsplclib::max_degree()).contains(&degree) || nb_poles <= degree as usize {
        return Ok(None);
    }
    if mults.is_empty() || mults[0] <= 0 || !is_valid_real(knots[0]) {
        return Ok(None);
    }

    // Knots that lie on one another become one. What goes beyond this multiplicity makes no difference any more.
    let max_mult = degree as usize + 1;
    let max_relevant = nb_poles + max_mult;
    let mut unique = vec![knots[0]];
    let mut merged = vec![(mults[0] as usize).min(max_relevant)];
    for i in 1..mults.len() {
        let (knot, last) = (knots[i], unique[unique.len() - 1]);
        if mults[i] <= 0 || !is_valid_real(knot) || knot < knots[i - 1] {
            return Ok(None);
        }
        let mult = mults[i] as usize;
        if knot - last > epsilon(last.abs()) {
            unique.push(knot);
            merged.push(mult.min(max_relevant));
        } else if let Some(m) = merged.last_mut() {
            *m = (*m + mult).min(max_relevant);
        }
    }

    let nb_knots = unique.len();
    if nb_knots <= 1 {
        return Ok(None);
    }
    // Poles that only belong to a multiplicity beyond the largest one at the ends are left out.
    let first_excess = merged[0].saturating_sub(max_mult);
    let last_excess = merged[nb_knots - 1].saturating_sub(max_mult);
    let mut sum = 0;
    let mut unique_mults = Vec::with_capacity(nb_knots);
    for &m in &merged {
        let m = m.min(max_mult);
        if m > max_relevant - sum {
            return Ok(None);
        }
        sum += m;
        unique_mults.push(m as i32);
    }
    if first_excess > nb_poles || last_excess > nb_poles - first_excess {
        return Ok(None);
    }
    let nb_unique_poles = nb_poles - first_excess - last_excess;
    if nb_unique_poles <= degree as usize || sum > nb_unique_poles + max_mult {
        return Ok(None);
    }

    let expected = nb_unique_poles as i32;
    let periodic = bsplclib::nb_poles(degree, false, &unique_mults) != expected;
    if periodic && bsplclib::nb_poles(degree, true, &unique_mults) != expected {
        return Ok(None);
    }
    if let Some(w) = weights {
        if w.len() != nb_poles || w.iter().any(|&w| !is_valid_real(w) || w <= gp::resolution()) {
            return Ok(None);
        }
    }
    let used = first_excess..nb_poles - last_excess;
    let mut poles = Vec::with_capacity(nb_unique_poles);
    for &p in &points[used.clone()] {
        match S::point(model, p, factors)? {
            Some(p) if S::is_valid(&p) => poles.push(p),
            _ => return Ok(None),
        }
    }
    let mut curve = S::make(poles, weights.map(|w| w[used].to_vec()), unique, unique_mults, degree, periodic)?;
    // Closed curves are made periodic.
    if base.closed_curve != Logical::False {
        curve.close();
    }
    Ok(Some(curve))
}

/// `StepToGeom::MakeBSplineCurve2d`.
pub fn make_bspline_curve2d(
    model: &StepModel,
    c: Ref<sg::BSplineCurve>,
    factors: &StepFactors,
) -> Result<Option<BSplineCurve2d>> {
    make_spline(model, spline_data(model, c), factors)
}

/// `StepToGeom::MakeCartesianPoint`.
pub fn make_cartesian_point(model: &StepModel, c: Ref<sg::CartesianPoint>, factors: &StepFactors) -> Result<Option<Pnt>> {
    Ok(make_point(model, Some(c), factors))
}

fn make_point(model: &StepModel, c: Handle<sg::CartesianPoint>, factors: &StepFactors) -> Option<Pnt> {
    let c = &model[c?].coordinates;
    let lf = factors.length_factor;
    (c.len() == 3).then(|| Pnt::new(c.xyz[0] * lf, c.xyz[1] * lf, c.xyz[2] * lf)).filter(is_valid_point)
}

/// `StepToGeom::MakeCartesianPoint2d`.
pub fn make_cartesian_point2d(model: &StepModel, c: Ref<sg::CartesianPoint>, _factors: &StepFactors) -> Result<Option<Pnt2d>> {
    let c = &model[c].coordinates;
    Ok((c.len() == 2).then(|| Pnt2d::new(c.xyz[0], c.xyz[1])).filter(is_valid_point2d))
}

fn make_point2d(model: &StepModel, c: Handle<sg::CartesianPoint>, factors: &StepFactors) -> Result<Option<Pnt2d>> {
    make_cartesian_point2d(model, c.or_null("a point")?, factors)
}

/// The axes of a conic in space. `None`: they are not three-dimensional, or cannot be made.
fn conic_axes(model: &StepModel, position: sg::Axis2Placement, factors: &StepFactors) -> Result<Option<Ax2>> {
    match model.cast(position) {
        Some(a) => make_axis2_placement(model, a, factors),
        None => Ok(None),
    }
}

/// The axes of a conic in the plane.
fn conic_axes2d(model: &StepModel, position: sg::Axis2Placement, factors: &StepFactors) -> Result<Option<Ax2d>> {
    match model.cast(position) {
        Some(a) => make_axis_placement(model, a, factors),
        None => Ok(None),
    }
}

/// `StepToGeom::MakeCircle`.
pub fn make_circle(model: &StepModel, c: Ref<sg::Circle>, factors: &StepFactors) -> Result<Option<Circle>> {
    let c = &model[c];
    let Some(a) = conic_axes(model, c.position, factors)? else { return Ok(None) };
    Ok(Some(Circle::new(a, valid(c.radius * factors.length_factor)?)?))
}

/// `StepToGeom::MakeCircle2d`.
pub fn make_circle2d(model: &StepModel, c: Ref<sg::Circle>, factors: &StepFactors) -> Result<Option<Circle2d>> {
    let c = &model[c];
    let Some(a) = conic_axes2d(model, c.position, factors)? else { return Ok(None) };
    Ok(Some(Circle2d::new(&a, valid(c.radius)?, true)?))
}

/// `StepToGeom::MakeConic`.
pub fn make_conic(model: &StepModel, c: Ref<sg::Conic>, factors: &StepFactors) -> Result<Option<Curve>> {
    Ok(if let Some(c) = model.cast(c) {
        make_circle(model, c, factors)?.map(Curve::Circle)
    } else if let Some(c) = model.cast(c) {
        make_ellipse(model, c, factors)?.map(Curve::Ellipse)
    } else if let Some(c) = model.cast(c) {
        make_hyperbola(model, c, factors)?.map(Curve::Hyperbola)
    } else if let Some(c) = model.cast(c) {
        make_parabola(model, c, factors)?.map(Curve::Parabola)
    } else {
        None
    })
}

/// `StepToGeom::MakeConic2d`.
pub fn make_conic2d(model: &StepModel, c: Ref<sg::Conic>, factors: &StepFactors) -> Result<Option<Curve2d>> {
    Ok(if let Some(c) = model.cast(c) {
        make_circle2d(model, c, factors)?.map(Curve2d::Circle)
    } else if let Some(c) = model.cast(c) {
        make_ellipse2d(model, c, factors)?.map(Curve2d::Ellipse)
    } else if let Some(c) = model.cast(c) {
        make_hyperbola2d(model, c, factors)?.map(Curve2d::Hyperbola)
    } else if let Some(c) = model.cast(c) {
        make_parabola2d(model, c, factors)?.map(Curve2d::Parabola)
    } else {
        None
    })
}

/// `StepToGeom::MakeCurve`.
pub fn make_curve(model: &StepModel, c: Ref<sg::Curve>, factors: &StepFactors) -> Result<Option<Curve>> {
    if is_too_deep(c, |c| basis_curve(model, c)) {
        return Ok(None);
    }
    if let Some(l) = model.cast(c) {
        return Ok(make_line(model, l, factors)?.map(Curve::Line));
    }
    if let Some(c) = model.cast(c) {
        return make_conic(model, c, factors);
    }
    if let Some(b) = model.cast(c) {
        return make_bounded_curve(model, b, factors);
    }
    let Some(basis) = basis_curve(model, c) else { return Ok(None) };
    if let Some(r) = model.get::<sg::CurveReplica>(c) {
        let Some(t) = model.cast(r.transformation) else { return Ok(None) };
        let Some(mut made) = make_curve(model, basis, factors)? else { return Ok(None) };
        let Some(t) = make_transformation3d(model, t, factors)? else { return Ok(None) };
        made.transform(&t)?;
        return Ok(Some(made));
    }
    let Some(made) = make_curve(model, basis, factors)? else { return Ok(None) };
    if let Some(o) = model.get::<sg::OffsetCurve3d>(c) {
        let Some(d) = make_direction(model, o.ref_direction.or_null("the direction of an offset")?)? else { return Ok(None) };
        // OCCT forgets the unit of length here.
        let distance = valid(o.distance * factors.length_factor)?;
        return Ok(Some(Curve::Offset(OffsetCurve::new(Arc::new(made), -distance, d, false)?)));
    }
    Ok(Some(made))
}

/// `StepToGeom::MakeCurve2d`.
pub fn make_curve2d(model: &StepModel, c: Ref<sg::Curve>, factors: &StepFactors) -> Result<Option<Curve2d>> {
    if is_too_deep(c, |c| basis_curve(model, c)) {
        return Ok(None);
    }
    if let Some(l) = model.cast(c) {
        return Ok(make_line2d(model, l, factors)?.map(Curve2d::Line));
    }
    if let Some(c) = model.cast(c) {
        return make_conic2d(model, c, factors);
    }
    if let Some(b) = model.cast(c) {
        return make_bounded_curve2d(model, b, factors);
    }
    let Some(r) = model.get::<sg::CurveReplica>(c) else { return Ok(None) };
    let (Some(t), Some(parent)) = (model.cast(r.transformation), r.parent_curve) else { return Ok(None) };
    let Some(mut made) = make_curve2d(model, parent, factors)? else { return Ok(None) };
    let Some(t) = make_transformation2d(model, t, factors)? else { return Ok(None) };
    made.transform(&t)?;
    Ok(Some(made))
}

/// `StepToGeom::MakeEllipse`.
pub fn make_ellipse(model: &StepModel, c: Ref<sg::Ellipse>, factors: &StepFactors) -> Result<Option<Ellipse>> {
    let c = &model[c];
    let Some(mut a) = conic_axes(model, c.position, factors)? else { return Ok(None) };
    let lf = factors.length_factor;
    let (major, minor) = (valid(c.semi_axis1 * lf)?, valid(c.semi_axis2 * lf)?);
    if major - minor >= 0. {
        return Ok(Some(Ellipse::new(a, major, minor)?));
    }
    let x = a.x_direction().crossed(a.direction())?;
    a.set_x_direction(&x)?;
    Ok(Some(Ellipse::new(a, minor, major)?))
}

/// `StepToGeom::MakeEllipse2d`.
pub fn make_ellipse2d(model: &StepModel, c: Ref<sg::Ellipse>, factors: &StepFactors) -> Result<Option<Ellipse2d>> {
    let c = &model[c];
    let Some(a) = conic_axes2d(model, c.position, factors)? else { return Ok(None) };
    let mut a = Ax22d::from_ax2d(&a, true);
    let (major, minor) = (valid(c.semi_axis1)?, valid(c.semi_axis2)?);
    if major - minor >= 0. {
        return Ok(Some(Ellipse2d::from_ax22d(a, major, minor)?));
    }
    let x = *a.x_direction();
    a.set_x_direction(&Dir2d::new(x.x(), -x.y())?);
    Ok(Some(Ellipse2d::from_ax22d(a, minor, major)?))
}

/// `StepToGeom::MakeHyperbola`.
pub fn make_hyperbola(model: &StepModel, c: Ref<sg::Hyperbola>, factors: &StepFactors) -> Result<Option<Hyperbola>> {
    let c = &model[c];
    let Some(a) = conic_axes(model, c.position, factors)? else { return Ok(None) };
    let lf = factors.length_factor;
    Ok(Some(Hyperbola::new(a, valid(c.semi_axis * lf)?, valid(c.semi_imag_axis * lf)?)?))
}

/// `StepToGeom::MakeHyperbola2d`.
pub fn make_hyperbola2d(model: &StepModel, c: Ref<sg::Hyperbola>, factors: &StepFactors) -> Result<Option<Hyperbola2d>> {
    let c = &model[c];
    let Some(a) = conic_axes2d(model, c.position, factors)? else { return Ok(None) };
    Ok(Some(Hyperbola2d::from_ax22d(Ax22d::from_ax2d(&a, true), valid(c.semi_axis)?, valid(c.semi_imag_axis)?)?))
}

/// `StepToGeom::MakeLine`.
pub fn make_line(model: &StepModel, c: Ref<sg::Line>, factors: &StepFactors) -> Result<Option<Line>> {
    let c = &model[c];
    let Some(p) = make_point(model, c.pnt, factors) else { return Ok(None) };
    let Some(d) = make_vector_with_magnitude(model, c.dir.or_null("the direction of a line")?, factors)? else {
        return Ok(None);
    };
    if d.square_magnitude() < precision::confusion() * precision::confusion() {
        return Ok(None);
    }
    Ok(Some(Line::from_pnt_dir(p, Dir::from_vec(d)?)))
}

/// `StepToGeom::MakeLine2d`.
pub fn make_line2d(model: &StepModel, c: Ref<sg::Line>, factors: &StepFactors) -> Result<Option<Line2d>> {
    let c = &model[c];
    let Some(p) = make_point2d(model, c.pnt, factors)? else { return Ok(None) };
    let Some(d) = make_vector_with_magnitude2d(model, c.dir.or_null("the direction of a line")?)? else { return Ok(None) };
    // OCCT divides by zero if the vector has no length.
    Ok(Dir2d::from_vec(&d).ok().map(|d| Line2d::from_pnt_dir(p, d)))
}

/// `StepToGeom::MakeParabola`.
pub fn make_parabola(model: &StepModel, c: Ref<sg::Parabola>, factors: &StepFactors) -> Result<Option<Parabola>> {
    let c = &model[c];
    let Some(a) = conic_axes(model, c.position, factors)? else { return Ok(None) };
    Ok(Some(Parabola::new(a, valid(c.focal_dist * factors.length_factor)?)?))
}

/// `StepToGeom::MakeParabola2d`.
pub fn make_parabola2d(model: &StepModel, c: Ref<sg::Parabola>, factors: &StepFactors) -> Result<Option<Parabola2d>> {
    let c = &model[c];
    let Some(a) = conic_axes2d(model, c.position, factors)? else { return Ok(None) };
    Ok(Some(Parabola2d::from_ax22d(Ax22d::from_ax2d(&a, true), valid(c.focal_dist)?)?))
}

/// The curve of degree 1 through points.
fn make_poly<S: Spline>(model: &StepModel, c: Ref<sg::Polyline>, factors: &StepFactors) -> Result<Option<S>> {
    let points = &model[c].points;
    if points.len() < 2 {
        return Ok(None);
    }
    let mut poles = Vec::with_capacity(points.len());
    for &p in points {
        let Some(p) = S::point(model, p, factors)? else { return Ok(None) };
        poles.push(p);
    }
    let Some((mults, knots)) = uniform_knots(points.len() as i32, 2) else { return Ok(None) };
    Ok(Some(S::make(poles, None, knots, mults, 1, false)?))
}

/// `StepToGeom::MakePolyline`.
pub fn make_polyline(model: &StepModel, c: Ref<sg::Polyline>, factors: &StepFactors) -> Result<Option<BSplineCurve>> {
    make_poly(model, c, factors)
}

/// `StepToGeom::MakePolyline2d`.
pub fn make_polyline2d(model: &StepModel, c: Ref<sg::Polyline>, factors: &StepFactors) -> Result<Option<BSplineCurve2d>> {
    make_poly(model, c, factors)
}

/// `StepToGeom::MakeDirection`.
pub fn make_direction(model: &StepModel, d: Ref<sg::Direction>) -> Result<Option<Dir>> {
    let c = &model[d].direction_ratios;
    let [x, y, z] = c.xyz;
    if c.len() < 3 || c.xyz.iter().any(|&v| precision::is_infinite(v)) {
        return Ok(None);
    }
    if XYZ::new(x, y, z).square_modulus() > gp::resolution() * gp::resolution() {
        // `Geom_Direction` divides by the length, and `gp_Dir` does so again.
        let d = (x * x + y * y + z * z).sqrt();
        return Ok(Some(Dir::new(x / d, y / d, z / d)?));
    }
    Ok(None)
}

fn make_dir(model: &StepModel, d: Handle<sg::Direction>) -> Result<Option<Dir>> {
    d.map_or(Ok(None), |d| make_direction(model, d))
}

/// `StepToGeom::MakeDirection2d`.
pub fn make_direction2d(model: &StepModel, d: Ref<sg::Direction>) -> Result<Option<Dir2d>> {
    let c = &model[d].direction_ratios;
    let [x, y, _] = c.xyz;
    let d = (x * x + y * y).sqrt();
    if c.len() >= 2 && d.is_finite() && XY::new(x, y).square_modulus() > gp::resolution() * gp::resolution() {
        return Ok(Some(Dir2d::new(x / d, y / d)?));
    }
    Ok(None)
}

/// What `StepGeom_BSplineSurfaceWithKnots` and the rational one hold, also for the surfaces that OCCT turns into them.
struct SplineSurfaceData<'a> {
    base: &'a sg::BSplineSurface,
    u_mults: Cow<'a, [i32]>,
    v_mults: Cow<'a, [i32]>,
    u_knots: Cow<'a, [f64]>,
    v_knots: Cow<'a, [f64]>,
    weights: Option<&'a Grid<f64>>,
}

/// The data of a B-spline surface with knots. `None`: a surface of another class.
fn spline_surface_data(model: &StepModel, s: Ref<sg::BSplineSurface>) -> Option<SplineSurfaceData<'_>> {
    let base = &model[s];
    if let Some(b) = model.get::<sg::BSplineSurfaceWithKnotsAndRationalBSplineSurface>(s) {
        return Some(SplineSurfaceData {
            base,
            u_mults: b.u_multiplicities[..].into(),
            v_mults: b.v_multiplicities[..].into(),
            u_knots: b.u_knots[..].into(),
            v_knots: b.v_knots[..].into(),
            weights: Some(&b.weights_data),
        });
    }
    let b = model.get::<sg::BSplineSurfaceWithKnots>(s)?;
    Some(SplineSurfaceData {
        base,
        u_mults: b.u_multiplicities[..].into(),
        v_mults: b.v_multiplicities[..].into(),
        u_knots: b.u_knots[..].into(),
        v_knots: b.v_knots[..].into(),
        weights: None,
    })
}

/// The same for the surfaces whose knots follow from their class: Bezier, uniform and quasi-uniform ones.
fn implied_spline_surface_data(model: &StepModel, s: Ref<sg::BSplineSurface>) -> Option<SplineSurfaceData<'_>> {
    let base = &model[s];
    let nb = |n: usize| i32::try_from(n).ok();
    let (nb_u, nb_v) = (nb(base.control_points_list.nb_rows())?, nb(base.control_points_list.nb_columns())?);
    let (du, dv) = (base.u_degree, base.v_degree);
    // (No surface has another degree. A table of knots as long as a degree of 1e9 would be gigabytes.)
    if !(1..=bsplclib::max_degree()).contains(&du) || !(1..=bsplclib::max_degree()).contains(&dv) {
        return None;
    }
    // `SetValue` on an array that the degree makes too short is no answer.
    if du.checked_add(nb_u)?.checked_add(1)? > i32::MAX / 2 || dv.checked_add(nb_v)?.checked_add(1)? > i32::MAX / 2 {
        return None;
    }
    let bezier = || Some((uniform_knots(2, du + 1)?, uniform_knots(2, dv + 1)?));
    let uniform = || Some((uniform_knots(nb_u + du + 1, 1)?, uniform_knots(nb_v + dv + 1, 1)?));
    let quasi = || Some((uniform_knots(nb_u.checked_sub(du)? + 1, du + 1)?, uniform_knots(nb_v.checked_sub(dv)? + 1, dv + 1)?));
    let (((u_mults, u_knots), (v_mults, v_knots)), weights) = if model.is_kind(s, sg::BezierSurface::CLASS) {
        (bezier()?, None)
    } else if model.is_kind(s, sg::UniformSurface::CLASS) {
        (uniform()?, None)
    } else if model.is_kind(s, sg::QuasiUniformSurface::CLASS) {
        (quasi()?, None)
    } else if let Some(r) = model.get::<sg::UniformSurfaceAndRationalBSplineSurface>(s) {
        (uniform()?, Some(&r.weights_data))
    } else {
        let r = model.get::<sg::QuasiUniformSurfaceAndRationalBSplineSurface>(s)?;
        (quasi()?, Some(&r.weights_data))
    };
    Some(SplineSurfaceData {
        base,
        u_mults: u_mults.into(),
        v_mults: v_mults.into(),
        u_knots: u_knots.into(),
        v_knots: v_knots.into(),
        weights,
    })
}

/// `StepToGeom::MakeBoundedSurface`.
pub fn make_bounded_surface(model: &StepModel, s: Ref<sg::BoundedSurface>, factors: &StepFactors) -> Result<Option<Surface>> {
    if let Some(b) = model.cast::<sg::BSplineSurface>(s) {
        let data = spline_surface_data(model, b).or_else(|| implied_spline_surface_data(model, b));
        return Ok(make_spline_surface(model, data, factors)?.map(Surface::BSpline));
    }
    if let Some(t) = model.cast(s) {
        return Ok(make_rectangular_trimmed_surface(model, t, factors)?.map(Surface::RectangularTrimmed));
    }
    Ok(None)
}

/// Knots that lie on one another become one, their multiplicities are added. There may be more knots than multiplicities.
fn unique_knots(knots: &[f64], mults: &[i32]) -> Result<(Vec<f64>, Vec<i32>)> {
    if mults.is_empty() || knots.len() < mults.len() {
        return Err(StepError::raised("NCollection_Array1::Value"));
    }
    let mut last = knots[0];
    let (mut unique, mut unique_mults) = (vec![knots[0]], vec![mults[0]]);
    for (&k, &m) in knots.iter().zip(mults).skip(1) {
        if k - last > epsilon(last.abs()) {
            unique.push(k);
            unique_mults.push(m);
            last = k;
        } else if let Some(u) = unique_mults.last_mut() {
            *u = u.saturating_add(m);
        }
    }
    if unique.len() < 2 {
        return Err(StepError::raised("a B-spline surface with a single knot"));
    }
    Ok((unique, unique_mults))
}

/// Whether knots look like those of a periodic direction with `nb_poles` poles.
fn should_be_periodic(mults: &[i32], nb_poles: usize, degree: i32) -> bool {
    let sum: i64 = mults.iter().map(|&m| i64::from(m)).sum();
    let (first, nb_poles) = (mults[0], nb_poles as i64);
    sum != nb_poles + i64::from(degree) + 1 && first == mults[mults.len() - 1] && sum - i64::from(first) == nb_poles
}

fn make_spline_surface(
    model: &StepModel,
    data: Option<SplineSurfaceData>,
    factors: &StepFactors,
) -> Result<Option<BSplineSurface>> {
    let Some(data) = data else { return Ok(None) };
    let (udeg, vdeg, points) = (data.base.u_degree, data.base.v_degree, &data.base.control_points_list);
    let (nb_u, nb_v) = (points.nb_rows(), points.nb_columns());
    let mut poles = Vec::with_capacity(nb_u * nb_v);
    for &p in points.iter() {
        let Some(p) = make_point(model, p, factors) else { return Ok(None) };
        poles.push(p);
    }
    let mut numbers = data.u_knots.iter().chain(&*data.v_knots).chain(data.weights.iter().flat_map(|w| w.iter()));
    if !numbers.all(|&x| is_valid_real(x)) {
        return Err(StepError::raised("a knot or a weight that is no number"));
    }
    let (uk, um) = unique_knots(&data.u_knots, &data.u_mults)?;
    let (vk, vm) = unique_knots(&data.v_knots, &data.v_mults)?;
    let uper = should_be_periodic(&um, nb_u, udeg);
    let vper = should_be_periodic(&vm, nb_v, vdeg);
    let Some(w) = data.weights else {
        return Ok(Some(BSplineSurface::new(&poles, nb_v, &uk, &vk, &um, &vm, udeg, vdeg, uper, vper)?));
    };
    if w.nb_rows() < nb_u || w.nb_columns() < nb_v {
        return Err(StepError::raised("NCollection_Array2::Value"));
    }
    let weights: Vec<f64> = w.rows().take(nb_u).flat_map(|r| &r[..nb_v]).copied().collect();
    Ok(Some(BSplineSurface::new_rational(&poles, &weights, nb_v, &uk, &vk, &um, &vm, udeg, vdeg, uper, vper)?))
}

/// The coordinate system of an elementary surface.
fn surface_axes(model: &StepModel, s: &sg::ElementarySurface, factors: &StepFactors) -> Result<Option<Ax3>> {
    let a = make_axis2_placement(model, s.position.or_null("the position of a surface")?, factors)?;
    Ok(a.map(|a| Ax3::from_ax2(&a)))
}

/// `StepToGeom::MakeConicalSurface`.
pub fn make_conical_surface(
    model: &StepModel,
    s: Ref<sg::ConicalSurface>,
    factors: &StepFactors,
) -> Result<Option<ConicalSurface>> {
    let s = &model[s];
    let Some(a) = surface_axes(model, s, factors)? else { return Ok(None) };
    let r = valid(s.radius * factors.length_factor)?;
    let angle = valid(s.semi_angle * factors.plane_angle_factor)?;
    // `std::max` gives back its first argument if the other one is not larger.
    let angle = if angle < precision::angular() { precision::angular() } else { angle };
    Ok(Some(ConicalSurface::new(a, angle, r)?))
}

/// `StepToGeom::MakeCylindricalSurface`.
pub fn make_cylindrical_surface(
    model: &StepModel,
    s: Ref<sg::CylindricalSurface>,
    factors: &StepFactors,
) -> Result<Option<CylindricalSurface>> {
    let s = &model[s];
    let Some(a) = surface_axes(model, s, factors)? else { return Ok(None) };
    Ok(Some(CylindricalSurface::new(a, valid(s.radius * factors.length_factor)?)?))
}

/// `StepToGeom::MakeElementarySurface`.
pub fn make_elementary_surface(
    model: &StepModel,
    s: Ref<sg::ElementarySurface>,
    factors: &StepFactors,
) -> Result<Option<Surface>> {
    Ok(if let Some(s) = model.cast(s) {
        make_plane(model, s, factors)?.map(Surface::Plane)
    } else if let Some(s) = model.cast(s) {
        make_cylindrical_surface(model, s, factors)?.map(Surface::Cylinder)
    } else if let Some(s) = model.cast(s) {
        make_conical_surface(model, s, factors)?.map(Surface::Cone)
    } else if let Some(s) = model.cast(s) {
        make_spherical_surface(model, s, factors)?.map(Surface::Sphere)
    } else if let Some(s) = model.cast(s) {
        make_toroidal_surface(model, s, factors)?.map(Surface::Torus)
    } else {
        None
    })
}

/// `StepToGeom::MakePlane`.
pub fn make_plane(model: &StepModel, s: Ref<sg::Plane>, factors: &StepFactors) -> Result<Option<Plane>> {
    Ok(surface_axes(model, &model[s], factors)?.map(Plane::new))
}

/// `StepToGeom::MakeRectangularTrimmedSurface`.
pub fn make_rectangular_trimmed_surface(
    model: &StepModel,
    s: Ref<sg::RectangularTrimmedSurface>,
    factors: &StepFactors,
) -> Result<Option<RectangularTrimmedSurface>> {
    let s = &model[s];
    let Some(basis) = s.basis_surface else { return Ok(None) };
    let Some(basis) = make_surface(model, basis, factors)? else { return Ok(None) };
    let (length, angle) = (factors.length_factor, factors.plane_angle_factor);
    let (u, v) = match &basis {
        Surface::Sphere(_) | Surface::Torus(_) => (angle, angle),
        Surface::Cylinder(_) => (angle, length),
        Surface::Revolution(_) => (angle, 1.),
        Surface::Cone(c) => (angle, length / c.semi_angle().cos()),
        Surface::Plane(_) => (length, length),
        _ => (1., 1.),
    };
    let (u1, u2, v1, v2) = (s.u1 * u, s.u2 * u, s.v1 * v, s.v2 * v);
    Ok(Some(RectangularTrimmedSurface::new(Arc::new(basis), u1, u2, v1, v2, s.usense, s.vsense)?))
}

/// `StepToGeom::MakeSphericalSurface`.
pub fn make_spherical_surface(
    model: &StepModel,
    s: Ref<sg::SphericalSurface>,
    factors: &StepFactors,
) -> Result<Option<SphericalSurface>> {
    let s = &model[s];
    let Some(a) = surface_axes(model, s, factors)? else { return Ok(None) };
    Ok(Some(SphericalSurface::new(a, valid(s.radius * factors.length_factor)?)?))
}

/// `StepToGeom::MakeSurface`. An exception of OCCT while the surface is made is no result.
pub fn make_surface(model: &StepModel, s: Ref<sg::Surface>, factors: &StepFactors) -> Result<Option<Surface>> {
    if is_too_deep(s, |s| basis_surface(model, s)) {
        return Ok(None);
    }
    caught(make_surface_of_class(model, s, factors))
}

fn make_surface_of_class(model: &StepModel, s: Ref<sg::Surface>, factors: &StepFactors) -> Result<Option<Surface>> {
    if let Some(b) = model.cast(s) {
        return make_bounded_surface(model, b, factors);
    }
    if let Some(e) = model.cast(s) {
        return make_elementary_surface(model, e, factors);
    }
    if let Some(s) = model.cast(s) {
        return make_swept_surface(model, s, factors);
    }
    let Some(basis) = basis_surface(model, s) else { return Ok(None) };
    if let Some(o) = model.get::<sg::OffsetSurface>(s) {
        let Some(basis) = make_surface(model, basis, factors)? else { return Ok(None) };
        let mut basis = Arc::new(basis);
        let offset = valid(o.distance * factors.length_factor)?;
        if basis.continuity() == Continuity::C0 {
            let face = make_face(&basis, precision::confusion())?;
            if face.is_done() {
                let made = occt_shapeprocess::shape_algo::c0_shape_to_c1_shape(face.face_result()?.as_shape(), offset.abs())?;
                if made.shape_type() == ShapeEnum::Face {
                    if let Some(s) = bt::surface_transformed(&Face::from_shape_unchecked(made))? {
                        basis = s;
                    }
                }
            }
        }
        if basis.continuity() != Continuity::C0 {
            return Ok(Some(Surface::Offset(OffsetSurface::new(basis, offset, false)?)));
        }
        return Ok(None);
    }
    let Some(r) = model.get::<sg::SurfaceReplica>(s) else { return Ok(None) };
    let Some(t) = r.transformation else { return Ok(None) };
    let Some(mut made) = make_surface(model, basis, factors)? else { return Ok(None) };
    let Some(t) = make_transformation3d(model, t, factors)? else { return Ok(None) };
    made.transform(&t)?;
    Ok(Some(made))
}

/// `StepToGeom::MakeSurfaceOfLinearExtrusion`.
pub fn make_surface_of_linear_extrusion(
    model: &StepModel,
    s: Ref<sg::SurfaceOfLinearExtrusion>,
    factors: &StepFactors,
) -> Result<Option<SurfaceOfLinearExtrusion>> {
    let s = &model[s];
    let Some(c) = s.swept_curve else { return Ok(None) };
    let Some(c) = make_curve(model, c, factors)? else { return Ok(None) };
    let Some(v) = make_vector_with_magnitude(model, s.extrusion_axis.or_null("the axis of an extrusion")?, factors)? else {
        return Ok(None);
    };
    let d = Dir::from_vec(v)?;
    if matches!(&c, Curve::Line(l) if l.lin().direction().is_parallel(&d, precision::angular())) {
        return Ok(None);
    }
    Ok(Some(SurfaceOfLinearExtrusion::new(c, d)))
}

/// `StepToGeom::MakeSurfaceOfRevolution`.
pub fn make_surface_of_revolution(
    model: &StepModel,
    s: Ref<sg::SurfaceOfRevolution>,
    factors: &StepFactors,
) -> Result<Option<SurfaceOfRevolution>> {
    let s = &model[s];
    let Some(c) = s.swept_curve else { return Ok(None) };
    let Some(mut c) = make_curve(model, c, factors)? else { return Ok(None) };
    let Some(a) = make_axis1_placement(model, s.axis_position.or_null("the axis of a revolution")?, factors)? else {
        return Ok(None);
    };
    // A circle or an ellipse that is turned about one of its diameters: only one half of it is swept, and it begins on the
    // axis.
    let conic = match &c {
        Curve::Circle(c) => Some((*c.location(), *c.axis().direction(), *c.x_axis().direction(), true)),
        Curve::Ellipse(c) => Some((*c.location(), *c.axis().direction(), *c.x_axis().direction(), false)),
        _ => None,
    };
    if let Some((center, normal, x_axis, is_circle)) = conic {
        let axis = *a.direction();
        if Lin::new(a).distance(&center) < precision::confusion()
            && axis.is_normal(&normal, precision::angular())
            && (axis.is_parallel(&x_axis, precision::angular()) || is_circle)
        {
            let position = Ax2::new(center, normal, axis.reversed())?;
            match &mut c {
                Curve::Circle(c) => c.set_position(position),
                Curve::Ellipse(c) => c.set_position(position),
                _ => {}
            }
            c = Curve::Trimmed(TrimmedCurve::new(Arc::new(c), 0., PI, true, true)?);
        }
    }
    Ok(Some(SurfaceOfRevolution::new(c, &a)))
}

/// `StepToGeom::MakeSweptSurface`.
pub fn make_swept_surface(model: &StepModel, s: Ref<sg::SweptSurface>, factors: &StepFactors) -> Result<Option<Surface>> {
    Ok(if let Some(s) = model.cast(s) {
        make_surface_of_linear_extrusion(model, s, factors)?.map(Surface::LinearExtrusion)
    } else if let Some(s) = model.cast(s) {
        make_surface_of_revolution(model, s, factors)?.map(Surface::Revolution)
    } else {
        None
    })
}

/// `StepToGeom::MakeToroidalSurface`.
pub fn make_toroidal_surface(
    model: &StepModel,
    s: Ref<sg::ToroidalSurface>,
    factors: &StepFactors,
) -> Result<Option<ToroidalSurface>> {
    let s = &model[s];
    let Some(a) = surface_axes(model, s, factors)? else { return Ok(None) };
    let lf = factors.length_factor;
    Ok(Some(ToroidalSurface::new(a, valid(s.major_radius * lf)?.abs(), valid(s.minor_radius * lf)?.abs())?))
}

/// `StepToGeom::MakeTransformation2d`.
pub fn make_transformation2d(
    model: &StepModel,
    t: Ref<sg::CartesianTransformationOperator2d>,
    factors: &StepFactors,
) -> Result<Option<Trsf2d>> {
    let t = &model[t];
    let Some(p) = make_point2d(model, t.local_origin, factors)? else { return Ok(None) };
    let d = match t.axis1 {
        Some(a) => make_direction2d(model, a)?,
        None => None,
    };
    let d = match d {
        Some(d) => d,
        None => Dir2d::new(1., 0.)?,
    };
    let mut made = Trsf2d::new();
    made.set_transformation_to(&Ax2d::new(p, d));
    Ok(Some(made.inverted()?))
}

/// `StepToGeom::MakeTransformation3d`.
pub fn make_transformation3d(
    model: &StepModel,
    t: Ref<sg::CartesianTransformationOperator3d>,
    factors: &StepFactors,
) -> Result<Option<Trsf>> {
    let t = &model[t];
    let Some(p) = make_point(model, t.local_origin, factors) else { return Ok(None) };
    let d1 = make_dir(model, t.axis1)?.unwrap_or(Dir::DX);
    let d2 = make_dir(model, t.axis2)?.unwrap_or(Dir::DY);
    let d3 = match make_dir(model, t.axis3)? {
        Some(d) => d,
        None => d1.crossed(&d2)?,
    };
    let mut made = Trsf::new();
    made.set_transformation_to(&Ax3::new(p, d3, d1)?);
    if let Some(scale) = t.scale {
        made.set_scale_factor(valid(scale)?)?;
    }
    Ok(Some(made.inverted()?))
}

/// What a trimmed curve is trimmed with.
#[derive(Clone, Copy, PartialEq)]
enum MasterRep {
    Unspecified,
    Cartesian,
    Parameter,
}

/// The parameter of a trimming select, if it holds one (`CaseMember`, `ParameterValue`).
fn trim_parameter(model: &StepModel, select: sg::TrimmingSelect) -> Option<f64> {
    model.member(select).filter(|m| MemberClass::Trimming.takes(m)).map(SelectMember::real)
}

/// `StepToGeom::MakeTrimmedCurve`.
pub fn make_trimmed_curve(model: &StepModel, c: Ref<sg::TrimmedCurve>, factors: &StepFactors) -> Result<Option<TrimmedCurve>> {
    let tc = &model[c];
    let Some(step_curve) = tc.basis_curve else { return Ok(None) };
    let Some(curve) = make_curve(model, step_curve, factors)? else { return Ok(None) };
    let curve = Arc::new(curve);
    let mut master_rep = match tc.master_representation {
        sg::TrimmingPreference::Cartesian => MasterRep::Cartesian,
        sg::TrimmingPreference::Parameter => MasterRep::Parameter,
        sg::TrimmingPreference::Unspecified => MasterRep::Unspecified,
    };
    let has_point = |trims: &[sg::TrimmingSelect]| trims.iter().any(|&t| model.cast::<sg::CartesianPoint>(t).is_some());
    let is_point = (master_rep == MasterRep::Unspecified
        || (master_rep == MasterRep::Parameter && tc.trim1.len() > 1 && tc.trim2.len() > 1))
        && has_point(&tc.trim1)
        && has_point(&tc.trim2);

    let (mut fact, mut shift) = (1., 0.);
    if let Some(l) = model.get::<sg::Line>(step_curve) {
        fact = model[l.dir.or_null("the direction of a line")?].magnitude * factors.length_factor;
    } else if model.is_kind(step_curve, sg::Circle::CLASS) || model.is_kind(step_curve, sg::Ellipse::CLASS) {
        fact = factors.plane_angle_factor;
        shift = ellipse_shift(model, step_curve);
        // Without a direction of X the angles say nothing. That does not hold for points.
        let position = model.get::<sg::Conic>(step_curve).map(|c| c.position).filter(|_| master_rep != MasterRep::Cartesian);
        if position.and_then(|p| model.get::<sg::Axis2Placement3d>(p)).is_some_and(|a| a.ref_direction.is_none()) {
            if is_point {
                master_rep = MasterRep::Cartesian;
            } else if tc.sense_agreement {
                return Ok(Some(TrimmedCurve::new(curve, 0., 2. * PI, true, true)?));
            } else {
                return Ok(Some(TrimmedCurve::new(curve, 2. * PI, 0., false, true)?));
            }
        }
    }

    let trim1 = extract_parameter(model, &curve, &tc.trim1, master_rep, fact, shift, factors)?;
    let trim2 = extract_parameter(model, &curve, &tc.trim2, master_rep, fact, shift, factors)?;
    let (Some(mut trim1), Some(mut trim2)) = (trim1, trim2) else { return Ok(None) };
    let (cf, cl) = (curve.first_parameter(), curve.last_parameter());
    if !curve.is_periodic() {
        for t in [&mut trim1, &mut trim2] {
            if *t < cf {
                *t = cf;
            } else if *t > cl {
                *t = cl;
            }
        }
    }
    if (trim1 - trim2).abs() < precision::p_confusion() {
        if curve.is_periodic() {
            (trim1, trim2) = occt_gp::elclib::adjust_periodic(cf, cl, precision::p_confusion(), trim1, trim2);
        } else if curve.is_closed() {
            if (trim1 - cf).abs() < precision::p_confusion() {
                trim2 += cl;
            } else {
                trim1 -= cl;
            }
        } else {
            return Ok(None);
        }
    }
    if tc.sense_agreement {
        Ok(Some(TrimmedCurve::new(curve, trim1, trim2, true, true)?))
    } else {
        Ok(Some(TrimmedCurve::new(curve, trim2, trim1, false, true)?))
    }
}

/// An ellipse whose first axis is the shorter one is turned by a right angle.
fn ellipse_shift(model: &StepModel, c: Ref<sg::Curve>) -> f64 {
    match model.get::<sg::Ellipse>(c) {
        Some(e) if e.semi_axis1 - e.semi_axis2 < 0. => 0.5 * PI,
        _ => 0.,
    }
}

/// `StepToGeom::MakeTrimmedCurve2d`. Trimming with points is not read, as in OCCT.
pub fn make_trimmed_curve2d(
    model: &StepModel,
    c: Ref<sg::TrimmedCurve>,
    factors: &StepFactors,
) -> Result<Option<BSplineCurve2d>> {
    let tc = &model[c];
    let Some(step_curve) = tc.basis_curve else { return Ok(None) };
    let basis = match make_curve2d(model, step_curve, factors)? {
        None => return Ok(None),
        Some(Curve2d::BSpline(b)) => return Ok(Some(b)),
        Some(c) => c,
    };
    let ([trim1], [trim2]) = (&tc.trim1[..], &tc.trim2[..]) else { return Ok(None) };
    let (Some(u1), Some(u2)) = (trim_parameter(model, *trim1), trim_parameter(model, *trim2)) else { return Ok(None) };
    let (mut fact, mut shift) = (1., 0.);
    if let Some(l) = model.get::<sg::Line>(step_curve) {
        fact = model[l.dir.or_null("the direction of a line")?].magnitude;
    } else if model.is_kind(step_curve, sg::Circle::CLASS) || model.is_kind(step_curve, sg::Ellipse::CLASS) {
        fact = factors.plane_angle_factor;
        shift = ellipse_shift(model, step_curve);
    }
    let (u1, u2) = (shift + u1 * fact, shift + u2 * fact);
    let trimmed = Curve2d::Trimmed(TrimmedCurve2d::new(Arc::new(basis), u1, u2, tc.sense_agreement, true)?);
    Ok(Some(occt_convert::geom2d_convert::curve_to_bspline_curve(&trimmed, ParameterisationType::TgtThetaOver2)?))
}

/// `StepToGeom::MakeVectorWithMagnitude`.
pub fn make_vector_with_magnitude(model: &StepModel, v: Ref<sg::Vector>, factors: &StepFactors) -> Result<Option<Vec3>> {
    let v = &model[v];
    let d = make_direction(model, v.orientation.or_null("the orientation of a vector")?)?;
    Ok(d.map(|d| Vec3::new(d.x(), d.y(), d.z()).multiplied(within_measure(v.magnitude)).multiplied(factors.length_factor)))
}

/// `StepToGeom::MakeVectorWithMagnitude2d`.
pub fn make_vector_with_magnitude2d(model: &StepModel, v: Ref<sg::Vector>) -> Result<Option<Vec2d>> {
    let v = &model[v];
    let d = make_direction2d(model, v.orientation.or_null("the orientation of a vector")?)?;
    let magnitude = within_measure(v.magnitude);
    Ok(d.map(|d| Vec2d::new(d.x() * magnitude, d.y() * magnitude)))
}

/// `StepToGeom.cxx isValidReal`.
fn is_valid_real(value: f64) -> bool {
    value.is_finite() && !precision::is_infinite(value)
}

/// Between numbers of this size and the next ones is more than a tenth of a millimetre, or of a turn. Beyond it no body has
/// points, and a period that is added to one does not change it: OCCT, which asks [`is_valid_real`] of B-spline curves only,
/// goes on for ever, crashes, or makes something of infinities.
const FARTHEST: f64 = 1e15;

fn is_near(value: f64) -> bool {
    value.abs() < FARTHEST
}

/// A length or an angle of the file, or an error if no body has one like it.
fn valid(value: f64) -> Result<f64> {
    if is_near(value) {
        Ok(value)
    } else {
        Err(StepError::raised(format!("{value} is beyond all measure")))
    }
}

/// The length of a vector. Only its direction counts, so one that is too large may be any other large one. OCCT makes a line
/// without a direction of it.
fn within_measure(magnitude: f64) -> f64 {
    magnitude.clamp(-FARTHEST, FARTHEST)
}

/// `StepToGeom.cxx isValidPoint(gp_Pnt)`, for any point.
pub(crate) fn is_valid_point(p: &Pnt) -> bool {
    is_near(p.x()) && is_near(p.y()) && is_near(p.z())
}

/// `StepToGeom.cxx isValidPoint(gp_Pnt2d)`, for any point.
fn is_valid_point2d(p: &Pnt2d) -> bool {
    is_near(p.x()) && is_near(p.y())
}

/// `StepToGeom.cxx ExtractParameter`: a parameter is preferred if the file does not say what counts.
fn extract_parameter(
    model: &StepModel,
    curve: &HCurve,
    trims: &[sg::TrimmingSelect],
    master_rep: MasterRep,
    factor: f64,
    shift: f64,
    factors: &StepFactors,
) -> Result<Option<f64>> {
    let of_point = |t: Ref<sg::CartesianPoint>| -> Result<Option<f64>> {
        let p = make_cartesian_point(model, t, factors)?.or_null("a point that trims a curve")?;
        Ok(Some(ShapeAnalysisCurve::new().project(curve, &p, precision::confusion(), true)?.2))
    };
    for &t in trims {
        match master_rep {
            MasterRep::Parameter => {
                if let Some(p) = trim_parameter(model, t) {
                    return Ok(Some(shift + factor * p));
                }
            }
            MasterRep::Cartesian => {
                if let Some(p) = model.cast(t) {
                    return of_point(p);
                }
            }
            MasterRep::Unspecified => {}
        }
    }
    if let Some(p) = trims.iter().find_map(|&t| trim_parameter(model, t)) {
        return Ok(Some(shift + factor * p));
    }
    trims.iter().find_map(|&t| model.cast(t)).map_or(Ok(None), of_point)
}
