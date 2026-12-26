// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeUpgrade_SplitCurve3d and ShapeUpgrade_SplitCurve2d with their subclasses SplitCurve3dContinuity,
//! SplitCurve2dContinuity (here) and ConvertCurve3dToBezier, ConvertCurve2dToBezier (`convert_curve`).
//!
//! A tool cuts a curve at values. `compute` finds values of its own, `build` makes the pieces. The subclasses are the
//! values of `Split3d` and `Split2d`.

use std::sync::Arc;

use occt_geom::geom2d::{OffsetCurve2d, TrimmedCurve2d};
use occt_geom::{OffsetCurve, Shape as Continuity, TrimmedCurve};
use occt_shapeanalysis::prelude::*;
use occt_shapeanalysis::shape_analysis::ShapeAnalysisCurve;

use crate::{Error, Result};

/// The number of derivatives a criterion asks for (`myCont`).
pub(crate) fn order_of(criterion: Continuity) -> i32 {
    match criterion {
        Continuity::C0 => 0,
        Continuity::C2 => 2,
        Continuity::C3 => 3,
        Continuity::CN => 4,
        _ => 1,
    }
}

/// The criterion for the basis of an offset: one derivative more.
pub(crate) fn criterion_of_basis(criterion: Continuity) -> Continuity {
    match criterion {
        Continuity::C2 => Continuity::C3,
        Continuity::C3 | Continuity::CN => Continuity::CN,
        _ => Continuity::C2,
    }
}

/// SetSplitValues of the curves and of the surfaces: the values that lie inside, put between those that are there.
pub(crate) fn insert_values(into: &mut Vec<f64>, values: &[f64]) {
    if values.is_empty() || into.is_empty() {
        return;
    }
    let mut first = into[0];
    let (mut i, mut k) = (0, 1);
    while k < into.len() {
        occt_parallel::tick();
        let last = into[k];
        while i < values.len() {
            occt_parallel::tick();
            if first + P_CONFUSION >= values[i] {
                i += 1;
                continue;
            }
            if last - P_CONFUSION <= values[i] {
                break;
            }
            into.insert(k, values[i]);
            k += 1;
            i += 1;
        }
        first = last;
        k += 1;
    }
}

/// Knots put between the values that are there, except those that `before` finds at or before the value on their left and
/// those that `behind` finds at or behind the one on their right.
pub(crate) fn insert_knots(values: &mut Vec<f64>, knots: impl Iterator<Item = f64> + Clone, before: impl Fn(f64, f64) -> bool, behind: impl Fn(f64, f64) -> bool) {
    let mut first = values[0];
    let mut j = 1;
    while j < values.len() {
        occt_parallel::tick();
        let last = values[j];
        for knot in knots.clone() {
            if before(knot, first) {
                continue;
            }
            if behind(knot, last) {
                break;
            }
            values.insert(j, knot);
            j += 1;
        }
        first = last;
        j += 1;
    }
}

/// Values within Precision::PConfusion of a knot are set on it. `from` and `to` are the ends of the range of knots.
pub(crate) fn snap_to_knots(values: &mut [f64], knots: &[f64], from: i32, to: i32) {
    let mut j = from;
    for v in values {
        let value = *v;
        while j <= to {
            occt_parallel::tick();
            let knot = knots[j as usize - 1];
            if value > knot + P_CONFUSION {
                j += 1;
                continue;
            }
            if value < knot - P_CONFUSION {
                break;
            }
            *v = knot;
            j += 1;
        }
        if j == to {
            break;
        }
    }
}

/// The range of an edge kept inside the domain of its curve, and not empty.
fn range_in_domain(mut first: f64, mut last: f64, f: f64, l: f64) -> (f64, f64) {
    if (first - f).abs() < P_CONFUSION {
        first = f;
    }
    if (last - l).abs() < P_CONFUSION {
        last = l;
    }
    if first < f {
        first = f;
    }
    if last > l {
        last = l;
    }
    if last - first < P_CONFUSION {
        last = first + 2. * P_CONFUSION;
    }
    (first, last)
}

/// The class of a tool for curves in space.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Split3d {
    /// ShapeUpgrade_SplitCurve3d: cuts at the values it was given.
    Plain,
    /// ShapeUpgrade_SplitCurve3dContinuity: cuts a spline where it is less smooth than the criterion.
    Continuity { criterion: Continuity, tolerance: f64 },
    /// ShapeUpgrade_ConvertCurve3dToBezier: the pieces are Bezier curves.
    Bezier { line_mode: bool, circle_mode: bool, conic_mode: bool },
}

#[derive(Clone, Debug)]
pub struct SplitCurve3d {
    pub kind: Split3d,
    pub(crate) curve: Option<HCurve>,
    pub(crate) values: Vec<f64>,
    pub(crate) status: i32,
    pub(crate) result: Vec<HCurve>,
    /// The pieces of the Bezier conversion and their ends.
    pub(crate) segments: Vec<HCurve>,
    pub(crate) split_params: Vec<f64>,
}

impl SplitCurve3d {
    pub fn new(kind: Split3d) -> Self {
        SplitCurve3d { kind, curve: None, values: vec![], status: encode_status(Status::Ok), result: vec![], segments: vec![], split_params: vec![] }
    }

    pub fn init(&mut self, c: &HCurve, first: f64, last: f64) {
        self.curve = Some(c.clone());
        let mut range = (first, last);
        if !ShapeAnalysisCurve::is_periodic(c) {
            let basis = if let Curve::Trimmed(t) = &**c { t.basis_curve() } else { c };
            range = range_in_domain(first, last, basis.first_parameter(), basis.last_parameter());
        }
        self.status = encode_status(Status::Ok);
        self.values = vec![range.0, range.1];
    }

    pub fn set_split_values(&mut self, values: &[f64]) {
        insert_values(&mut self.values, values);
    }

    pub fn split_values(&self) -> &[f64] {
        &self.values
    }

    /// The curve; the search for its continuity may have taken knots out of it.
    pub fn curve(&self) -> Option<&HCurve> {
        self.curve.as_ref()
    }

    pub fn curves(&self) -> &[HCurve] {
        &self.result
    }

    pub fn segments(&self) -> &[HCurve] {
        &self.segments
    }

    pub fn split_params(&self) -> &[f64] {
        &self.split_params
    }

    pub fn status(&self, s: Status) -> bool {
        decode_status(self.status, s)
    }

    pub fn perform(&mut self, segment: bool) -> Result<()> {
        self.compute()?;
        self.build(segment)
    }

    pub(crate) fn loaded(&self) -> Result<(HCurve, f64, f64)> {
        match (&self.curve, &self.values[..]) {
            (Some(c), [first, .., last]) => Ok((c.clone(), *first, *last)),
            _ => Err(Error::InvalidInput("ShapeUpgrade_SplitCurve3d without a curve")),
        }
    }

    /// A tool of the same class for the basis of the curve, with the same values.
    pub(crate) fn for_basis(&self, kind: Split3d, basis: &HCurve, first: f64, last: f64) -> Self {
        let mut spc = SplitCurve3d::new(kind);
        spc.init(basis, first, last);
        spc.set_split_values(&self.values);
        spc
    }

    pub fn compute(&mut self) -> Result<()> {
        match self.kind {
            Split3d::Plain => self.status = encode_status(Status::Ok),
            Split3d::Continuity { criterion, tolerance } => self.compute_continuity(criterion, tolerance)?,
            Split3d::Bezier { line_mode, circle_mode, conic_mode } => self.compute_bezier(line_mode, circle_mode, conic_mode)?,
        }
        Ok(())
    }

    /// ShapeUpgrade_SplitCurve3dContinuity::Compute.
    fn compute_continuity(&mut self, criterion: Continuity, tolerance: f64) -> Result<()> {
        let (c, mut first, last) = self.loaded()?;
        if c.continuity() < criterion {
            self.status = encode_status(Status::Done2);
        }
        if self.values.len() > 2 {
            self.status = encode_status(Status::Done1);
        }
        let of_basis = match &*c {
            Curve::Trimmed(t) => Some((t.basis_curve(), criterion)),
            Curve::Offset(o) => Some((o.basis_curve(), criterion_of_basis(criterion))),
            _ => None,
        };
        if let Some((basis, criterion)) = of_basis {
            let mut spc = self.for_basis(Split3d::Continuity { criterion, tolerance }, basis, first, last);
            spc.compute()?;
            self.values = spc.values;
            self.status |= spc.status;
            return Ok(());
        }
        let Curve::BSpline(b) = &*c else { return Ok(()) };
        let mut b = b.clone();
        let (deg, order) = (b.degree(), order_of(criterion));
        if b.nb_knots() <= 2 {
            return Ok(());
        }
        let first_ind = b.first_u_knot_index() + 1;
        let mut last_ind = b.last_u_knot_index() - 1;
        let mut j = 1;
        while j < self.values.len() {
            occt_parallel::tick();
            let last = self.values[j];
            let mut iknot = first_ind;
            while iknot <= last_ind {
                occt_parallel::tick();
                // Past the last knot OCCT reads what lies behind the array.
                let Ok(knot) = b.knot(iknot) else { break };
                if knot <= first + P_CONFUSION {
                    iknot += 1;
                    continue;
                }
                if knot > last - P_CONFUSION {
                    break;
                }
                if deg - b.multiplicity(iknot)? < order {
                    let new_mult = (deg - order).max(0);
                    let mut corrected = b.remove_knot(iknot, new_mult, tolerance).unwrap_or(false);
                    if corrected && new_mult > 0 {
                        corrected = deg - b.multiplicity(iknot)? >= order;
                    }
                    if corrected {
                        self.status |= encode_status(Status::Done3);
                        if new_mult == 0 {
                            last_ind = b.last_u_knot_index() - 1;
                            iknot -= 1;
                        }
                    } else {
                        self.values.insert(j, b.knot(iknot)?);
                        j += 1;
                    }
                }
                iknot += 1;
            }
            first = last;
            j += 1;
        }
        self.curve = Some(Arc::new(Curve::BSpline(b)));
        if self.values.len() > 2 {
            self.status = encode_status(Status::Done1);
        }
        Ok(())
    }

    pub fn build(&mut self, segment: bool) -> Result<()> {
        if matches!(self.kind, Split3d::Bezier { .. }) {
            return self.build_bezier();
        }
        let (c, mut first, mut last) = self.loaded()?;
        if self.values.len() > 2 {
            self.status = encode_status(Status::Done1);
        }
        if let Curve::Trimmed(t) = &*c {
            let mut spc = self.for_basis(Split3d::Plain, t.basis_curve(), first, last);
            spc.build(segment)?;
            self.result = match &spc.result[..] {
                [one] => vec![trimmed(one, first, last)?],
                _ => spc.result,
            };
            self.status |= spc.status;
            return Ok(());
        }
        if let Curve::Offset(o) = &*c {
            let mut spc = self.for_basis(Split3d::Plain, o.basis_curve(), first, last);
            spc.build(segment)?;
            self.result = spc.result.iter().map(|c| offset(c, o.offset(), o.direction())).collect::<Result<_>>()?;
            self.status |= spc.status;
            return Ok(());
        }
        let (f, l) = (c.first_parameter(), c.last_parameter());
        if !ShapeAnalysisCurve::is_periodic(&c) {
            if (first - f).abs() < P_CONFUSION {
                first = f;
            }
            if (last - l).abs() < P_CONFUSION {
                last = l;
            }
            if first < f {
                first = f;
                self.values[0] = first;
            }
            if last > l {
                last = l;
                let n = self.values.len() - 1;
                self.values[n] = last;
            }
        }
        let is_poly = matches!(&*c, Curve::BSpline(_) | Curve::Bezier(_));
        if self.values.len() == 2 {
            if (f - first).abs() < P_CONFUSION && (l - last).abs() < P_CONFUSION {
                self.result = vec![c];
                return Ok(());
            }
            if !segment || !is_poly || !self.status(Status::Done2) {
                self.result = vec![trimmed(&c, first, last)?];
                return Ok(());
            }
        }
        if let Curve::BSpline(b) = &*c {
            snap_to_knots(&mut self.values, b.knots(), b.first_u_knot_index(), b.last_u_knot_index());
        }
        self.result = vec![];
        for w in self.values.clone().windows(2) {
            let piece = if segment && is_poly { self::segment(&c, w[0], w[1]) } else { None };
            if piece.is_some() {
                self.status |= encode_status(Status::Done3);
            }
            self.result.push(match piece {
                Some(p) => p,
                None if segment => trimmed(&c, w[0], w[1])?,
                // OCCT leaves an empty handle here.
                None => return Err(Error::InvalidInput("ShapeUpgrade_SplitCurve3d::Build without segments")),
            });
        }
        Ok(())
    }
}

/// new Geom_TrimmedCurve.
pub(crate) fn trimmed(c: &HCurve, first: f64, last: f64) -> Result<HCurve> {
    Ok(Arc::new(Curve::Trimmed(TrimmedCurve::new(c.clone(), first, last, true, true)?)))
}

fn offset(c: &HCurve, value: f64, dir: &occt_gp::Dir) -> Result<HCurve> {
    Ok(Arc::new(Curve::Offset(OffsetCurve::new(c.clone(), value, *dir, false)?)))
}

/// Segment of a copy of a B-spline or a Bezier curve; None where it throws.
fn segment(c: &HCurve, a: f64, b: f64) -> Option<HCurve> {
    let mut c = (**c).clone();
    match &mut c {
        Curve::BSpline(s) => s.segment(a, b, P_CONFUSION),
        Curve::Bezier(s) => s.segment(a, b),
        _ => return None,
    }
    .ok()?;
    Some(Arc::new(c))
}

/// The class of a tool for curves in the plane of the parameters.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Split2d {
    /// ShapeUpgrade_SplitCurve2d.
    Plain,
    /// ShapeUpgrade_SplitCurve2dContinuity.
    Continuity { criterion: Continuity, tolerance: f64 },
    /// ShapeUpgrade_ConvertCurve2dToBezier.
    Bezier,
}

#[derive(Clone, Debug)]
pub struct SplitCurve2d {
    pub kind: Split2d,
    pub(crate) curve: Option<HCurve2d>,
    pub(crate) values: Vec<f64>,
    pub(crate) status: i32,
    pub(crate) result: Vec<HCurve2d>,
    /// The pieces of the Bezier conversion and their ends.
    pub(crate) segments: Vec<HCurve2d>,
    pub(crate) split_params: Vec<f64>,
}

impl SplitCurve2d {
    pub fn new(kind: Split2d) -> Self {
        SplitCurve2d { kind, curve: None, values: vec![], status: encode_status(Status::Ok), result: vec![], segments: vec![], split_params: vec![] }
    }

    pub fn init(&mut self, c: &HCurve2d, first: f64, last: f64) {
        self.curve = Some(c.clone());
        let mut range = (first, last);
        if !ShapeAnalysisCurve::is_periodic_2d(c) {
            let basis = if let Curve2d::Trimmed(t) = &**c { t.basis_curve() } else { c };
            range = range_in_domain(first, last, basis.first_parameter(), basis.last_parameter());
        }
        self.status = encode_status(Status::Ok);
        self.values = vec![range.0, range.1];
    }

    pub fn set_split_values(&mut self, values: &[f64]) {
        insert_values(&mut self.values, values);
    }

    pub fn split_values(&self) -> &[f64] {
        &self.values
    }

    pub fn curves(&self) -> &[HCurve2d] {
        &self.result
    }

    pub fn status(&self, s: Status) -> bool {
        decode_status(self.status, s)
    }

    pub fn perform(&mut self, segment: bool) -> Result<()> {
        self.compute()?;
        self.build(segment)
    }

    pub(crate) fn loaded(&self) -> Result<(HCurve2d, f64, f64)> {
        match (&self.curve, &self.values[..]) {
            (Some(c), [first, .., last]) => Ok((c.clone(), *first, *last)),
            _ => Err(Error::InvalidInput("ShapeUpgrade_SplitCurve2d without a curve")),
        }
    }

    pub(crate) fn for_basis(&self, kind: Split2d, basis: &HCurve2d, first: f64, last: f64) -> Self {
        let mut spc = SplitCurve2d::new(kind);
        spc.init(basis, first, last);
        spc.set_split_values(&self.values);
        spc
    }

    pub fn compute(&mut self) -> Result<()> {
        match self.kind {
            Split2d::Plain => self.status = encode_status(Status::Ok),
            Split2d::Continuity { criterion, tolerance } => self.compute_continuity(criterion, tolerance)?,
            Split2d::Bezier => self.compute_bezier()?,
        }
        Ok(())
    }

    /// ShapeUpgrade_SplitCurve2dContinuity::Compute.
    fn compute_continuity(&mut self, criterion: Continuity, tolerance: f64) -> Result<()> {
        let (c, mut first, last) = self.loaded()?;
        if c.continuity() < criterion {
            self.status = encode_status(Status::Done2);
        }
        if self.values.len() > 2 {
            self.status = encode_status(Status::Done1);
        }
        let of_basis = match &*c {
            Curve2d::Trimmed(t) => Some((t.basis_curve(), criterion)),
            Curve2d::Offset(o) => Some((o.basis_curve(), criterion_of_basis(criterion))),
            _ => None,
        };
        if let Some((basis, criterion)) = of_basis {
            let mut spc = self.for_basis(Split2d::Continuity { criterion, tolerance }, basis, first, last);
            spc.compute()?;
            self.values = spc.values;
            self.status |= spc.status;
            return Ok(());
        }
        let Curve2d::BSpline(b) = &*c else { return Ok(()) };
        let mut b = b.clone();
        let (deg, order) = (b.degree(), order_of(criterion));
        if b.nb_knots() <= 2 {
            return Ok(());
        }
        let mut iknot = b.first_u_knot_index() + 1;
        let last_ind = b.last_u_knot_index() - 1;
        let mut j = 1;
        while j < self.values.len() {
            occt_parallel::tick();
            let last = self.values[j];
            while iknot <= last_ind {
                occt_parallel::tick();
                // Past the last knot OCCT reads what lies behind the array.
                let Ok(knot) = b.knot(iknot) else { break };
                if knot <= first + P_CONFUSION {
                    iknot += 1;
                    continue;
                }
                if knot >= last - P_CONFUSION {
                    break;
                }
                if deg - b.multiplicity(iknot)? < order {
                    let new_mult = (deg - order).max(0);
                    let mut corrected = b.remove_knot(iknot, new_mult, tolerance).unwrap_or(false);
                    if corrected && new_mult > 0 {
                        corrected = deg - b.multiplicity(iknot)? >= order;
                    }
                    if corrected {
                        self.status |= encode_status(Status::Done3);
                    } else {
                        self.values.insert(j, b.knot(iknot)?);
                        j += 1;
                    }
                }
                iknot += 1;
            }
            first = last;
            j += 1;
        }
        self.curve = Some(Arc::new(Curve2d::BSpline(b)));
        if self.values.len() > 2 {
            self.status = encode_status(Status::Done1);
        }
        Ok(())
    }

    pub fn build(&mut self, segment: bool) -> Result<()> {
        if self.kind == Split2d::Bezier {
            return self.build_bezier();
        }
        let (c, first, last) = self.loaded()?;
        if self.values.len() > 2 {
            self.status = encode_status(Status::Done1);
        }
        if let Curve2d::Trimmed(t) = &*c {
            let mut spc = self.for_basis(Split2d::Plain, t.basis_curve(), first, last);
            spc.build(segment)?;
            self.result = match &spc.result[..] {
                [one] => vec![trimmed2d(one, first, last)?],
                _ => spc.result,
            };
            self.status |= spc.status;
            return Ok(());
        }
        if let Curve2d::Offset(o) = &*c {
            let mut spc = self.for_basis(Split2d::Plain, o.basis_curve(), first, last);
            spc.build(segment)?;
            self.result = spc.result.iter().map(|c| offset2d(c, o.offset())).collect::<Result<_>>()?;
            self.status |= spc.status;
            return Ok(());
        }
        let is_poly = matches!(&*c, Curve2d::BSpline(_) | Curve2d::Bezier(_));
        if self.values.len() == 2 {
            if (c.first_parameter() - first).abs() < P_CONFUSION && (c.last_parameter() - last).abs() < P_CONFUSION {
                self.result = vec![c];
                return Ok(());
            }
            if !segment || !is_poly || !self.status(Status::Done2) {
                let piece = if is_poly { segment2d(&c, first, last) } else { None };
                self.result = vec![match piece {
                    Some(p) => p,
                    None => trimmed2d(&c, first, last)?,
                }];
                return Ok(());
            }
        }
        if let Curve2d::BSpline(b) = &*c {
            snap_to_knots(&mut self.values, b.knots(), b.first_u_knot_index(), b.last_u_knot_index());
        }
        self.result = vec![];
        for w in self.values.clone().windows(2) {
            let piece = if segment && is_poly { segment2d(&c, w[0], w[1]) } else { None };
            if piece.is_some() {
                self.status |= encode_status(Status::Done3);
            }
            self.result.push(match piece {
                Some(p) => p,
                None if segment => trimmed2d(&c, w[0], w[1])?,
                // OCCT leaves an empty handle here.
                None => return Err(Error::InvalidInput("ShapeUpgrade_SplitCurve2d::Build without segments")),
            });
        }
        Ok(())
    }
}

/// new Geom2d_TrimmedCurve.
pub(crate) fn trimmed2d(c: &HCurve2d, first: f64, last: f64) -> Result<HCurve2d> {
    Ok(Arc::new(Curve2d::Trimmed(TrimmedCurve2d::new(c.clone(), first, last, true, true)?)))
}

fn offset2d(c: &HCurve2d, value: f64) -> Result<HCurve2d> {
    Ok(Arc::new(Curve2d::Offset(OffsetCurve2d::new(c.clone(), value, false)?)))
}

fn segment2d(c: &HCurve2d, a: f64, b: f64) -> Option<HCurve2d> {
    let mut c = (**c).clone();
    match &mut c {
        Curve2d::BSpline(s) => s.segment(a, b, P_CONFUSION),
        Curve2d::Bezier(s) => s.segment(a, b),
        _ => return None,
    }
    .ok()?;
    Some(Arc::new(c))
}
