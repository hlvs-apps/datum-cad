// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GeomFill_GordonUtilities: finds where the profiles and guides of a network meet, puts the curves in order and
//! gives all of them the same parameters at the crossings.

use occt_bspl::bsplclib;
use occt_extrema::proj_lib::project_on_plane::geomlib_tool_parameter;
use occt_extrema2::ext_cc::ExtremaCurveCurve;
use occt_geom::{BSplineCurve, Curve, GeomAdaptorCurve, GeomCurve, HCurve};
use occt_gp::gp::resolution;
use occt_gp::precision::{angular, approximation, confusion, p_confusion, p_intersection_t, parametric};
use occt_gp::{Pnt, Vec3};
use std::sync::Arc;

use super::{column_means, row_means, Grid};
use crate::{Error, Result};

const INTERPOLATION_DEGREE: usize = 3;

/// A point where a profile meets a guide.
#[derive(Clone, Copy, Debug, Default)]
struct Contact {
    profile_param: f64,
    guide_param: f64,
    gap: f64,
}

/// A curve with the adaptor that evaluates it.
#[derive(Clone, Debug)]
struct Evaluated {
    curve: HCurve,
    adaptor: GeomAdaptorCurve,
}

impl Evaluated {
    fn new(c: &BSplineCurve) -> Result<Self> {
        let curve: HCurve = Arc::new(Curve::BSpline(c.clone()));
        let adaptor = GeomAdaptorCurve::new(&curve)?;
        Ok(Evaluated { curve, adaptor })
    }

    fn all(curves: &[BSplineCurve]) -> Result<Vec<Self>> {
        curves.iter().map(Evaluated::new).collect()
    }

    fn point(&self, u: f64) -> Result<Pnt> {
        Ok(self.adaptor.d0(u)?)
    }

    fn bounds(&self) -> [f64; 2] {
        [self.adaptor.first_parameter(), self.adaptor.last_parameter()]
    }

    /// GeomLib_Tool::Parameter
    fn parameter(&self, p: &Pnt, tolerance: f64) -> Result<Option<f64>> {
        let (found, u) = geomlib_tool_parameter(&self.curve, p, tolerance)?;
        Ok(found.then_some(u))
    }
}

/// When two parameters of an interval count as one.
fn parameter_resolution(first: f64, last: f64) -> f64 {
    p_intersection_t((last - first).abs().max(1.0))
}

fn unit_resolution() -> f64 {
    parameter_resolution(0.0, 1.0)
}

fn within_unit(p: f64) -> f64 {
    0.0f64.max(1.0f64.min(p))
}

/// Sorts the parameters and drops those that are one with the parameter before.
fn compact_parameters(p: &mut Vec<f64>) {
    p.sort_by(f64::total_cmp);
    let tol = unit_resolution();
    p.dedup_by(|next, kept| (*next - *kept).abs() <= tol);
}

/// Halves the widest interval until there are enough parameters.
fn add_interval_midpoints(p: &mut Vec<f64>, min_size: usize) {
    compact_parameters(p);
    while p.len() < min_size && p.len() > 1 {
        occt_parallel::tick();
        let mut split = 0;
        let mut max_gap = -1.0;
        for i in 1..p.len() {
            let gap = p[i] - p[i - 1];
            if gap > max_gap {
                split = i;
                max_gap = gap;
            }
        }
        if max_gap <= unit_resolution() {
            return;
        }
        let before = p.len();
        p.push(within_unit(0.5 * (p[split - 1] + p[split])));
        compact_parameters(p);
        if p.len() == before {
            return;
        }
    }
}

/// Turns a periodic curve into one that is not.
fn expose_period(c: &mut BSplineCurve) -> bool {
    if !c.is_periodic() {
        return true;
    }
    let (first, last) = (c.first_parameter(), c.last_parameter());
    if last <= first + p_confusion() || c.segment(first, last, p_confusion()).is_err() {
        return false;
    }
    if c.is_periodic() {
        c.set_not_periodic();
    }
    !c.is_periodic()
}

/// Makes the curves not periodic, with the parameters 0 to 1.
fn make_unit_curves(curves: &mut [BSplineCurve]) -> Result<bool> {
    for c in curves {
        if !expose_period(c) {
            return Ok(false);
        }
        let mut knots = c.knots().to_vec();
        bsplclib::reparametrize(0.0, 1.0, &mut knots);
        c.set_knots(&knots)?;
    }
    Ok(true)
}

/// Adds a contact when the two points match and it is not there yet.
fn append_contact(p: &Evaluated, g: &Evaluated, profile_param: f64, guide_param: f64, tolerance: f64, contacts: &mut Vec<Contact>) -> Result<()> {
    let gap = p.point(profile_param)?.distance(&g.point(guide_param)?);
    if gap > tolerance {
        return Ok(());
    }
    let ([p0, p1], [g0, g1]) = (p.bounds(), g.bounds());
    let (profile_tol, guide_tol) = (parameter_resolution(p0, p1), parameter_resolution(g0, g1));
    if contacts.iter().any(|c| (c.profile_param - profile_param).abs() <= profile_tol && (c.guide_param - guide_param).abs() <= guide_tol) {
        return Ok(());
    }
    contacts.push(Contact { profile_param, guide_param, gap });
    Ok(())
}

/// Adds the contact at two near points of the curves, as the parameters of the point between them.
fn append_extrema_contact(p: &Evaluated, g: &Evaluated, on_profile: &Pnt, on_guide: &Pnt, tolerance: f64, contacts: &mut Vec<Contact>) -> Result<()> {
    if on_profile.distance(on_guide) > tolerance {
        return Ok(());
    }
    let shared = Pnt::new((on_profile.x() + on_guide.x()) * 0.5, (on_profile.y() + on_guide.y()) * 0.5, (on_profile.z() + on_guide.z()) * 0.5);
    let Some(profile_param) = p.parameter(&shared, tolerance)? else {
        return Ok(());
    };
    let Some(guide_param) = g.parameter(&shared, tolerance)? else {
        return Ok(());
    };
    append_contact(p, g, profile_param, guide_param, tolerance, contacts)
}

/// Adds the contacts at the ends of the curves; closed networks need them to be opened.
fn append_boundary_contacts(p: &Evaluated, g: &Evaluated, tolerance: f64, contacts: &mut Vec<Contact>) -> Result<()> {
    for profile_param in p.bounds() {
        if let Some(guide_param) = g.parameter(&p.point(profile_param)?, tolerance)? {
            append_contact(p, g, profile_param, guide_param, tolerance, contacts)?;
        }
    }
    for guide_param in g.bounds() {
        if let Some(profile_param) = p.parameter(&g.point(guide_param)?, tolerance)? {
            append_contact(p, g, profile_param, guide_param, tolerance, contacts)?;
        }
    }
    Ok(())
}

/// The contact of two straight segments. False when they are not both straight, or parallel.
fn append_linear_segment_contact(p: &Evaluated, g: &Evaluated, tolerance: f64, contacts: &mut Vec<Contact>) -> Result<bool> {
    let straight = |e: &Evaluated| matches!(&*e.curve, Curve::BSpline(b) if b.degree() == 1 && b.nb_poles() == 2);
    if !straight(p) || !straight(g) {
        return Ok(false);
    }
    let ([p0, p1], [g0, g1]) = (p.bounds(), g.bounds());
    if p1 <= p0 + p_confusion() || g1 <= g0 + p_confusion() {
        return Ok(true);
    }
    let (a0, a1, b0, b1) = (p.point(p0)?, p.point(p1)?, g.point(g0)?, g.point(g1)?);
    let u = Vec3::from_points(&a0, &a1);
    let v = Vec3::from_points(&b0, &b1);
    let w = Vec3::from_points(&b0, &a0);
    let (a, b, c, d, e) = (u.dot(&u), u.dot(&v), v.dot(&v), u.dot(&w), v.dot(&w));
    if a <= resolution() || c <= resolution() {
        return Ok(true);
    }
    let denominator = a * c - b * b;
    if denominator.abs() <= resolution() {
        return Ok(false);
    }
    let mut s = ((b * e - c * d) / denominator).clamp(0.0, 1.0);
    let mut t = (b * s + e) / c;
    if t < 0.0 {
        t = 0.0;
        s = (-d / a).clamp(0.0, 1.0);
    } else if t > 1.0 {
        t = 1.0;
        s = ((b - d) / a).clamp(0.0, 1.0);
    }
    append_contact(p, g, p0 + s * (p1 - p0), g0 + t * (g1 - g0), tolerance, contacts)?;
    Ok(true)
}

/// All contacts of a profile with a guide, the best first.
fn collect_contacts(p: &Evaluated, g: &Evaluated, tolerance: f64) -> Result<Vec<Contact>> {
    let mut contacts = Vec::new();
    if append_linear_segment_contact(p, g, tolerance, &mut contacts)? {
        return Ok(contacts);
    }
    let mut extrema = ExtremaCurveCurve::new(&p.curve, &g.curve)?;
    for i in 1..=extrema.nb_extrema() {
        let (a, b) = extrema.points(i)?;
        append_extrema_contact(p, g, &a, &b, tolerance, &mut contacts)?;
    }
    let (infinite, _, [a, b], _) = extrema.total()?;
    if !infinite {
        append_extrema_contact(p, g, &a, &b, tolerance, &mut contacts)?;
    }
    append_boundary_contacts(p, g, tolerance, &mut contacts)?;
    contacts.sort_by(|a, b| a.gap.total_cmp(&b.gap).then(a.profile_param.total_cmp(&b.profile_param)).then(a.guide_param.total_cmp(&b.guide_param)));
    Ok(contacts)
}

fn boundary_parameter_resolution(first: f64, last: f64, tolerance: f64) -> f64 {
    parametric(tolerance.max(approximation())) * (last - first).abs().max(1.0)
}

/// The end of the curve when the parameter is close to it.
fn snapped_parameter(e: &Evaluated, parameter: f64, tolerance: f64) -> f64 {
    let [first, last] = e.bounds();
    let tol = boundary_parameter_resolution(first, last, tolerance);
    if (parameter - first).abs() < tol {
        first
    } else if (parameter - last).abs() < tol {
        last
    } else {
        parameter
    }
}

/// The curves in the order of their mean parameters. Of two curves on a closed seam, one goes to each end.
fn ordered_curves(ranks: &[f64]) -> Vec<usize> {
    let mut order: Vec<usize> = (0..ranks.len()).collect();
    order.sort_by(|&a, &b| ranks[a].total_cmp(&ranks[b]));
    let tol = unit_resolution();
    let n = order.len();
    if n > 2 && (ranks[order[0]] - ranks[order[1]]).abs() <= tol {
        let second = order.remove(1);
        order.push(second);
    } else if n > 2 && (ranks[order[n - 1]] - ranks[order[n - 2]]).abs() <= tol {
        let last_but_one = order.remove(n - 2);
        order.insert(0, last_but_one);
    }
    order
}

/// Whether the parameters grow along every row of the profiles and every column of the guides.
fn is_monotone_layout(profile_params: &Grid<f64>, guide_params: &Grid<f64>) -> bool {
    let tol = unit_resolution();
    let grows = |a: f64, b: f64| b > a + tol;
    let (rows, columns) = profile_params.size();
    (0..rows).all(|r| (1..columns).all(|c| grows(profile_params[(r, c - 1)], profile_params[(r, c)])))
        && (0..columns).all(|c| (1..rows).all(|r| grows(guide_params[(r - 1, c)], guide_params[(r, c)])))
}

/// What is known of the crossing before, along one of the two curves.
#[derive(Clone, Copy)]
struct Along {
    forward: bool,
    target: f64,
    /// Parameter and target of the crossing before.
    previous: Option<(f64, f64)>,
    /// The parameter of the first crossing, at the last one of the curve.
    seam: Option<f64>,
}

fn oriented_parameter(e: &Evaluated, u: f64, forward: bool) -> f64 {
    let [first, last] = e.bounds();
    if forward {
        u
    } else {
        first + last - u
    }
}

/// How far the tangents at the two parameters differ, when the points there are one.
fn seam_tangent_mismatch(e: &Evaluated, first: f64, last: f64, forward: bool, tolerance: f64) -> Result<Option<f64>> {
    let Curve::BSpline(curve) = &*e.curve else {
        return Err(Error::Construction("GeomFill_Gordon: not a B-spline"));
    };
    let a = curve.d1(oriented_parameter(e, first, forward))?;
    let b = curve.d1(oriented_parameter(e, last, forward))?;
    if a.p.distance(&b.p) > tolerance.max(confusion()) {
        return Ok(None);
    }
    let (ta, tb) = if forward { (a.d1, b.d1) } else { (-a.d1, -b.d1) };
    let (ma, mb) = (ta.magnitude(), tb.magnitude());
    if ma <= resolution() || mb <= resolution() {
        return Ok(None);
    }
    Ok(Some(1.0 - (ta.dot(&tb) / (ma * mb)).clamp(-1.0, 1.0)))
}

/// Of the contacts of a pair, the one that goes best with the crossings before. The parameters of the answer are
/// those of the oriented curves.
fn choose_ordered_contact(contacts: &[Contact], profile: &Evaluated, guide: &Evaluated, p: Along, g: Along, tolerance: f64) -> Result<Option<Contact>> {
    let tol = unit_resolution();
    let mut best_mismatch = f64::MAX;
    let mut best = f64::MAX;
    let mut selected = None;
    for c in contacts {
        let profile_param = oriented_parameter(profile, c.profile_param, p.forward);
        let guide_param = oriented_parameter(guide, c.guide_param, g.forward);
        if p.previous.is_some_and(|(u, _)| profile_param <= u + tol) || g.previous.is_some_and(|(u, _)| guide_param <= u + tol) {
            continue;
        }
        let mut score = c.gap / tolerance.max(confusion()) + (profile_param - p.target).abs() + (guide_param - g.target).abs();
        for (param, along) in [(profile_param, p), (guide_param, g)] {
            if let Some((previous, previous_target)) = along.previous {
                score += ((param - previous) - (along.target - previous_target)).abs();
            }
        }
        let mut mismatch: Option<f64> = None;
        for (curve, param, along) in [(profile, profile_param, p), (guide, guide_param, g)] {
            if let Some(first) = along.seam {
                if let Some(m) = seam_tangent_mismatch(curve, first, param, along.forward, tolerance)? {
                    mismatch = Some(mismatch.unwrap_or(0.0) + m);
                }
            }
        }
        let better = match mismatch {
            Some(m) => m < best_mismatch - angular() || ((m - best_mismatch).abs() <= angular() && score < best),
            None => best_mismatch == f64::MAX && score < best,
        };
        if better {
            best_mismatch = mismatch.unwrap_or(f64::MAX);
            best = score;
            selected = Some(Contact { profile_param, guide_param, gap: c.gap });
        }
    }
    Ok(selected)
}

/// When every curve of a family meets the first and the last curve of the other family in one point, the two
/// parameters become the ends of the curve.
fn open_closed_boundary_candidates(
    profiles: &[Evaluated],
    guides: &[Evaluated],
    profile_params: &mut Grid<f64>,
    guide_params: &mut Grid<f64>,
    tolerance: f64,
) -> Result<()> {
    let tol = tolerance.max(confusion());
    let (last_profile, last_guide) = (profiles.len() - 1, guides.len() - 1);
    let one_point = |e: &Evaluated, a: f64, b: f64| Ok::<bool, Error>(e.point(a)?.distance(&e.point(b)?) <= tol);
    let mut repeated = true;
    for (i, p) in profiles.iter().enumerate() {
        repeated = repeated && one_point(p, profile_params[(i, 0)], profile_params[(i, last_guide)])?;
    }
    if repeated {
        open_profiles(profiles, profile_params);
    }
    let mut repeated = true;
    for (i, g) in guides.iter().enumerate() {
        repeated = repeated && one_point(g, guide_params[(0, i)], guide_params[(last_profile, i)])?;
    }
    if repeated {
        open_guides(guides, guide_params);
    }
    Ok(())
}

fn open_profiles(profiles: &[Evaluated], params: &mut Grid<f64>) {
    let last = params.size().1 - 1;
    for (i, p) in profiles.iter().enumerate() {
        [params[(i, 0)], params[(i, last)]] = p.bounds();
    }
}

fn open_guides(guides: &[Evaluated], params: &mut Grid<f64>) {
    let last = params.size().0 - 1;
    for (i, g) in guides.iter().enumerate() {
        [params[(0, i)], params[(last, i)]] = g.bounds();
    }
}

/// A growing map from the new parameters of a curve to its old ones, straight between the given pairs.
struct ScalarLaw {
    source: Vec<f64>,
    target: Vec<f64>,
}

impl ScalarLaw {
    fn new(pairs: &[(f64, f64)]) -> Option<Self> {
        let grows = pairs.windows(2).all(|w| w[1].0 > w[0].0 + p_confusion() && w[1].1 > w[0].1 + p_confusion());
        (pairs.len() >= 2 && grows).then(|| ScalarLaw { source: pairs.iter().map(|p| p.0).collect(), target: pairs.iter().map(|p| p.1).collect() })
    }

    fn value(&self, t: f64) -> f64 {
        let last = self.source.len() - 1;
        if t <= self.target[0] {
            return self.source[0];
        }
        if t >= self.target[last] {
            return self.source[last];
        }
        for i in 1..=last {
            if t <= self.target[i] {
                let (t0, t1) = (self.target[i - 1], self.target[i]);
                let weight = (t - t0) / (t1 - t0);
                return self.source[i - 1] + weight * (self.source[i] - self.source[i - 1]);
            }
        }
        self.source[last]
    }
}

/// The same curve with the parameters of the law: exact, with a knot of full multiplicity at each pair. None when
/// a weight is lost.
fn reparametrize_exactly(c: &BSplineCurve, law: &ScalarLaw) -> Result<Option<BSplineCurve>> {
    let degree = c.degree();
    let n = law.source.len();
    let mut knots = Vec::new();
    let mut mults = Vec::new();
    let mut next = 0;
    for (&knot, &mult) in c.knots().iter().zip(c.multiplicities()) {
        while next < n && law.source[next] < knot - p_confusion() {
            occt_parallel::tick();
            knots.push(law.target[next]);
            mults.push(degree);
            next += 1;
        }
        let mut target = law.target[n - 1];
        for i in 0..n - 1 {
            if knot <= law.source[i + 1] + p_confusion() {
                let (s0, s1, t0, t1) = (law.source[i], law.source[i + 1], law.target[i], law.target[i + 1]);
                target = t0 + (knot - s0) * (t1 - t0) / (s1 - s0);
                break;
            }
        }
        let mut mult = mult;
        if next < n && (law.source[next] - knot).abs() <= p_confusion() {
            if next > 0 && next < n - 1 {
                mult = mult.max(degree);
            }
            next += 1;
        }
        knots.push(target);
        mults.push(mult);
    }
    let source_flat = flat_knots(c.knots(), c.multiplicities());
    let target_flat = flat_knots(&knots, &mults);
    let mut function = |t: f64| Some(law.value(t));
    if !c.is_rational() {
        let poles: Vec<f64> = c.poles().iter().flat_map(|p| [p.x(), p.y(), p.z()]).collect();
        let new = bsplclib::function_reparameterise(&mut function, degree, &source_flat, 3, &poles, &target_flat, degree)?;
        let new = new.as_chunks::<3>().0.iter().map(|p| Pnt::new(p[0], p[1], p[2])).collect();
        return Ok(Some(BSplineCurve::new(new, knots, mults, degree, false)?));
    }
    let poles: Vec<f64> = c.poles().iter().zip(c.weights()).flat_map(|(p, w)| [p.x() * w, p.y() * w, p.z() * w, w]).collect();
    let new = bsplclib::function_reparameterise(&mut function, degree, &source_flat, 4, &poles, &target_flat, degree)?;
    let new = new.as_chunks::<4>().0;
    if new.iter().any(|p| p[3] <= resolution()) {
        return Ok(None);
    }
    let points = new.iter().map(|p| Pnt::new(p[0] / p[3], p[1] / p[3], p[2] / p[3])).collect();
    Ok(Some(BSplineCurve::new_rational(points, new.iter().map(|p| p[3]).collect(), knots, mults, degree, false, true)?))
}

fn flat_knots(knots: &[f64], mults: &[i32]) -> Vec<f64> {
    knots.iter().zip(mults).flat_map(|(&k, &m)| std::iter::repeat_n(k, m.max(0) as usize)).collect()
}

/// GeomLib_Interpolate: the curve of the given odd degree through the points, with zero derivatives from
/// (degree + 1) / 2 on at both ends.
fn geomlib_interpolate(degree: usize, points: &[Pnt], parameters: &[f64]) -> Result<Option<BSplineCurve>> {
    let nb = points.len();
    if nb < degree || nb < 2 || degree < 3 {
        return Ok(None);
    }
    let order = (degree + 1) / 2 * 2;
    let half = order / 2;
    let controls = nb + order - 2;
    let (first, last) = (parameters[0], parameters[nb - 1]);
    let mut mults = vec![1; nb];
    mults[0] = order as i32;
    mults[nb - 1] = order as i32;
    let flat = flat_knots(parameters, &mults);
    let mut contacts = vec![0; controls];
    let mut at = vec![first; controls];
    let mut poles = vec![Pnt::new(0.0, 0.0, 0.0); controls];
    for i in 0..half {
        contacts[i] = (half + i) as i32;
        contacts[controls - 1 - i] = (half + i) as i32;
        at[controls - 1 - i] = last;
    }
    for i in 1..nb - 1 {
        at[half + i - 1] = parameters[i];
        poles[half + i - 1] = points[i];
    }
    contacts[0] = 0;
    contacts[controls - 1] = 0;
    poles[0] = points[0];
    poles[controls - 1] = points[nb - 1];
    bsplclib::interpolate_poles::<Pnt, 3>(order as i32 - 1, &flat, &at, &contacts, &mut poles)?;
    Ok(Some(BSplineCurve::new(poles, parameters.to_vec(), mults, order as i32 - 1, false)?))
}

/// Whether and how far curves were replaced by near ones.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Rebuild {
    pub approximated: bool,
    pub max_deviation: f64,
}

/// Gives the curve the new parameters at the old ones. False when that fails.
fn rebuild_curve(c: &mut BSplineCurve, old: &[f64], new: &[f64], allow_approximate: bool, report: &mut Rebuild) -> Result<bool> {
    let (first, last) = (c.first_parameter(), c.last_parameter());
    let source_tol = parameter_resolution(first, last);
    let target_tol = unit_resolution();
    let mut pairs: Vec<(f64, f64)> = Vec::new();
    let mut push = |s: f64, t: f64| {
        if !pairs.last().is_some_and(|&(ls, lt)| (s - ls).abs() <= source_tol || (t - lt).abs() <= target_tol) {
            pairs.push((s, within_unit(t)));
        }
    };
    push(first, 0.0);
    for (&s, &t) in old.iter().zip(new) {
        if (s - first).abs() <= source_tol || (s - last).abs() <= source_tol || t.abs() <= target_tol || (t - 1.0).abs() <= target_tol {
            continue;
        }
        push(s, t);
    }
    push(last, 1.0);
    let Some(law) = ScalarLaw::new(&pairs) else {
        return Ok(false);
    };
    if let Some(exact) = reparametrize_exactly(c, &law)? {
        *c = exact;
        return Ok(true);
    }
    if c.is_rational() {
        if !allow_approximate {
            return Ok(false);
        }
        report.approximated = true;
    }

    // The curve through samples at the crossings and between them.
    let source = Evaluated::new(c)?;
    let mut samples = vec![0.0, 1.0];
    samples.extend(new.iter().map(|&t| within_unit(t)));
    compact_parameters(&mut samples);
    add_interval_midpoints(&mut samples, (INTERPOLATION_DEGREE + 1).max((c.nb_poles() as usize * 2).max(new.len() + 2)));
    let mut points: Vec<Pnt> = Vec::new();
    let mut parameters = Vec::new();
    for &t in &samples {
        let p = source.point(law.value(t))?;
        if points.last().is_some_and(|l| p.distance(l) <= confusion()) {
            continue;
        }
        points.push(p);
        parameters.push(t);
    }
    let Some(curve) = geomlib_interpolate(INTERPOLATION_DEGREE, &points, &parameters)? else {
        return Ok(false);
    };
    let rebuilt = Evaluated::new(&curve)?;
    for &t in &samples {
        report.max_deviation = report.max_deviation.max(source.point(law.value(t))?.distance(&rebuilt.point(t)?));
    }
    *c = curve;
    Ok(true)
}

/// GordonUtilities::NetworkPreparation. The tables have one row per profile and one column per guide.
pub(super) struct NetworkPreparation {
    pub profiles: Vec<BSplineCurve>,
    pub guides: Vec<BSplineCurve>,
    pub profile_params: Grid<f64>,
    pub guide_params: Grid<f64>,
    contacts: Vec<Vec<Contact>>,
    tolerance: f64,
}

impl NetworkPreparation {
    pub fn new(profiles: Vec<BSplineCurve>, guides: Vec<BSplineCurve>, tolerance: f64) -> Self {
        let params = Grid::new(profiles.len(), guides.len(), 0.0);
        NetworkPreparation { profiles, guides, profile_params: params.clone(), guide_params: params, contacts: Vec::new(), tolerance }
    }

    pub fn convert_curves_to_unit_interval(&mut self) -> Result<bool> {
        Ok(make_unit_curves(&mut self.profiles)? && make_unit_curves(&mut self.guides)?)
    }

    /// Finds the contacts of every profile with every guide: the largest gap of the best ones, or None when a
    /// pair does not meet.
    pub fn fill_intersection_parameters(&mut self) -> Result<Option<f64>> {
        let (profiles, guides) = (Evaluated::all(&self.profiles)?, Evaluated::all(&self.guides)?);
        self.contacts.clear();
        let mut max_gap: f64 = 0.0;
        for (i, p) in profiles.iter().enumerate() {
            for (j, g) in guides.iter().enumerate() {
                let found = collect_contacts(p, g, self.tolerance)?;
                let Some(best) = found.first() else {
                    return Ok(None);
                };
                self.profile_params[(i, j)] = best.profile_param;
                self.guide_params[(i, j)] = best.guide_param;
                max_gap = max_gap.max(best.gap);
                self.contacts.push(found);
            }
        }
        Ok(Some(max_gap))
    }

    /// Puts the curves in order and turns them, so that the parameters grow along the network. False when that is
    /// not possible.
    pub fn reorder_network(&mut self) -> Result<bool> {
        let (np, ng) = (self.profiles.len(), self.guides.len());
        if np < 2 || ng < 2 {
            return Ok(false);
        }
        let profile_order = ordered_curves(&row_means(&self.guide_params));
        let guide_order = ordered_curves(&column_means(&self.profile_params));
        let (first_profile, last_profile) = (profile_order[0], profile_order[np - 1]);
        let (first_guide, last_guide) = (guide_order[0], guide_order[ng - 1]);
        let profile_forward: Vec<bool> = profile_order.iter().map(|&i| self.profile_params[(i, first_guide)] <= self.profile_params[(i, last_guide)]).collect();
        let guide_forward: Vec<bool> = guide_order.iter().map(|&j| self.guide_params[(first_profile, j)] <= self.guide_params[(last_profile, j)]).collect();

        let (old_profiles, old_guides) = (Evaluated::all(&self.profiles)?, Evaluated::all(&self.guides)?);
        let mut profile_params = Grid::new(np, ng, 0.0);
        let mut guide_params = Grid::new(np, ng, 0.0);
        let target = |i: usize, n: usize| i as f64 / (n - 1) as f64;
        for (i, &from_profile) in profile_order.iter().enumerate() {
            for (j, &from_guide) in guide_order.iter().enumerate() {
                let along_profile = Along {
                    forward: profile_forward[i],
                    target: target(j, ng),
                    previous: (j > 0).then(|| (profile_params[(i, j - 1)], target(j - 1, ng))),
                    seam: (j + 1 == ng).then(|| profile_params[(i, 0)]),
                };
                let along_guide = Along {
                    forward: guide_forward[j],
                    target: target(i, np),
                    previous: (i > 0).then(|| (guide_params[(i - 1, j)], target(i - 1, np))),
                    seam: (i + 1 == np).then(|| guide_params[(0, j)]),
                };
                let contacts = &self.contacts[from_profile * ng + from_guide];
                let Some(c) =
                    choose_ordered_contact(contacts, &old_profiles[from_profile], &old_guides[from_guide], along_profile, along_guide, self.tolerance)?
                else {
                    return Ok(false);
                };
                profile_params[(i, j)] = c.profile_param;
                guide_params[(i, j)] = c.guide_param;
            }
        }
        let oriented = |curves: &[BSplineCurve], order: &[usize], forward: &[bool]| -> Vec<BSplineCurve> {
            let turn = |(&i, &forward): (&usize, &bool)| {
                let mut c = curves[i].clone();
                if !forward {
                    c.reverse();
                }
                c
            };
            order.iter().zip(forward).map(turn).collect()
        };
        let profiles = oriented(&self.profiles, &profile_order, &profile_forward);
        let guides = oriented(&self.guides, &guide_order, &guide_forward);
        open_closed_boundary_candidates(&Evaluated::all(&profiles)?, &Evaluated::all(&guides)?, &mut profile_params, &mut guide_params, self.tolerance)?;
        if !is_monotone_layout(&profile_params, &guide_params) {
            return Ok(false);
        }
        self.profiles = profiles;
        self.guides = guides;
        self.profile_params = profile_params;
        self.guide_params = guide_params;
        Ok(true)
    }

    /// Moves parameters near an end to the end, and checks that the curves meet: whether the network is closed
    /// along U and along V, or None when they do not meet.
    pub fn normalize_intersection_parameters(&mut self) -> Result<Option<(bool, bool)>> {
        let tol = self.tolerance.max(confusion());
        let (profiles, guides) = (Evaluated::all(&self.profiles)?, Evaluated::all(&self.guides)?);
        let (last_profile, last_guide) = (profiles.len() - 1, guides.len() - 1);
        for (i, p) in profiles.iter().enumerate() {
            for (j, g) in guides.iter().enumerate() {
                self.profile_params[(i, j)] = snapped_parameter(p, self.profile_params[(i, j)], self.tolerance);
                self.guide_params[(i, j)] = snapped_parameter(g, self.guide_params[(i, j)], self.tolerance);
            }
        }
        let mut u_gap: f64 = 0.0;
        let mut v_gap: f64 = 0.0;
        for (i, p) in profiles.iter().enumerate() {
            for (j, g) in guides.iter().enumerate() {
                let on_profile = p.point(self.profile_params[(i, j)])?;
                let on_guide = g.point(self.guide_params[(i, j)])?;
                if on_profile.distance(&on_guide) > tol {
                    return Ok(None);
                }
                if j == 0 || j == last_guide {
                    u_gap = u_gap.max(on_profile.distance(&p.point(self.profile_params[(i, last_guide - j)])?));
                }
                if i == 0 || i == last_profile {
                    v_gap = v_gap.max(on_guide.distance(&g.point(self.guide_params[(last_profile - i, j)])?));
                }
            }
        }
        let closed = (u_gap <= tol, v_gap <= tol);
        if closed.0 {
            open_profiles(&profiles, &mut self.profile_params);
        }
        if closed.1 {
            open_guides(&guides, &mut self.guide_params);
        }
        Ok(Some(closed))
    }

    /// Gives every profile the same parameters at the guides, and every guide the same at the profiles: the means
    /// of what they had. None when a curve cannot be rebuilt.
    pub fn equalize_intersection_parameters(&mut self, allow_approximate: bool) -> Result<Option<Rebuild>> {
        let mut report = Rebuild::default();
        let profile_targets = column_means(&self.profile_params);
        let guide_targets = row_means(&self.guide_params);
        let there = |old: &[f64], new: &[f64]| old.iter().zip(new).all(|(a, b)| (a - b).abs() <= p_confusion());
        for (i, c) in self.profiles.iter_mut().enumerate() {
            let old: Vec<f64> = (0..profile_targets.len()).map(|j| self.profile_params[(i, j)]).collect();
            if there(&old, &profile_targets) {
                continue;
            }
            if !rebuild_curve(c, &old, &profile_targets, allow_approximate, &mut report)? {
                return Ok(None);
            }
            for (j, &t) in profile_targets.iter().enumerate() {
                self.profile_params[(i, j)] = t;
            }
        }
        for (j, c) in self.guides.iter_mut().enumerate() {
            let old: Vec<f64> = (0..guide_targets.len()).map(|i| self.guide_params[(i, j)]).collect();
            if there(&old, &guide_targets) {
                continue;
            }
            if !rebuild_curve(c, &old, &guide_targets, allow_approximate, &mut report)? {
                return Ok(None);
            }
            for (i, &t) in guide_targets.iter().enumerate() {
                self.guide_params[(i, j)] = t;
            }
        }
        Ok(Some(report))
    }

    /// The points of the crossings, one row per guide.
    pub fn intersection_points(&self) -> Result<Grid<Pnt>> {
        let mut points = Vec::new();
        for (i, p) in Evaluated::all(&self.profiles)?.iter().enumerate() {
            for j in 0..self.guides.len() {
                points.push(p.point(self.profile_params[(i, j)])?);
            }
        }
        Ok(Grid::from_rows(self.guides.len(), points).transposed())
    }

    /// The weights of the profiles at the crossings, one row per guide.
    pub fn intersection_weights(&self) -> Result<Grid<f64>> {
        let mut weights = Vec::new();
        for (i, p) in self.profiles.iter().enumerate() {
            for j in 0..self.guides.len() {
                weights.push(curve_weight_at(p, self.profile_params[(i, j)])?);
            }
        }
        Ok(Grid::from_rows(self.guides.len(), weights).transposed())
    }
}

/// The denominator of the curve at a parameter.
fn curve_weight_at(c: &BSplineCurve, u: f64) -> Result<f64> {
    if !c.is_rational() {
        return Ok(1.0);
    }
    Ok(bsplclib::eval_point::<Pnt, 3>(u, c.is_periodic(), false, [c.degree(); 2], c.degree(), c.knot_sequence(), c.poles(), &c.weights())?.1)
}
