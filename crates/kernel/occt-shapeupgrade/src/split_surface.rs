// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeUpgrade_SplitSurface and its subclasses SplitSurfaceAngle, SplitSurfaceArea, SplitSurfaceContinuity (here) and
//! ConvertSurfaceToBezierBasis (`convert_surface`). The subclasses are the values of `SplitSurfaceKind`.

use std::sync::Arc;

use occt_approx2::iso_curve::iso_curve;
use occt_brepbuilder::MakeEdge;
use occt_geom::{
    GeomAdaptorSurface, OffsetSurface, RectangularTrimmedSurface, Shape as Continuity, SurfaceOfLinearExtrusion, SurfaceOfRevolution,
};
use occt_gprop::brep_gprop;
use occt_shapeanalysis::prelude::*;
use occt_shapeanalysis::shape_extend::{CompositeSurface, Parametrisation};

use crate::split_curve::{criterion_of_basis, insert_values, order_of, snap_to_knots, Split3d, SplitCurve3d};
use crate::{Error, Result};

/// The numbers of ShapeUpgrade_SplitSurfaceArea.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AreaSplit {
    pub nb_parts: i32,
    pub nb_u: i32,
    pub nb_v: i32,
    pub into_squares: bool,
}

impl Default for AreaSplit {
    fn default() -> Self {
        AreaSplit { nb_parts: 1, nb_u: -1, nb_v: -1, into_squares: false }
    }
}

/// The class of a tool that cuts a surface.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SplitSurfaceKind {
    /// ShapeUpgrade_SplitSurface: cuts at the values it was given.
    Plain,
    /// ShapeUpgrade_SplitSurfaceAngle: a surface round an axis is cut into sectors of at most this angle.
    Angle(f64),
    /// ShapeUpgrade_SplitSurfaceArea: a grid of a number of parts.
    Area(AreaSplit),
    /// ShapeUpgrade_SplitSurfaceContinuity: a spline is cut where it is less smooth than the criterion.
    Continuity { criterion: Continuity, tolerance: f64 },
    /// ShapeUpgrade_ConvertSurfaceToBezierBasis: the patches are Bezier surfaces, or rest on Bezier curves.
    Bezier { plane_mode: bool, revolution_mode: bool, extrusion_mode: bool, bspline_mode: bool },
}

#[derive(Clone, Debug)]
pub struct SplitSurface {
    pub kind: SplitSurfaceKind,
    pub(crate) surface: Option<HSurface>,
    pub(crate) u_values: Vec<f64>,
    pub(crate) v_values: Vec<f64>,
    pub(crate) status: i32,
    pub(crate) result: CompositeSurface,
    /// The patches of the Bezier conversion.
    pub(crate) segments: CompositeSurface,
    area: f64,
    u_size: f64,
    v_size: f64,
}

/// A face whose area is not to be had asks for billions of patches, for which OCCT finds no memory.
const MAX_PATCHES: f64 = 1e6;

pub(crate) fn rect(s: &HSurface, u1: f64, u2: f64, v1: f64, v2: f64) -> Result<HSurface> {
    Ok(Arc::new(Surface::RectangularTrimmed(RectangularTrimmedSurface::with_bounds(s.clone(), u1, u2, v1, v2)?)))
}

pub(crate) fn offset(s: &HSurface, value: f64) -> Result<HSurface> {
    Ok(Arc::new(Surface::Offset(OffsetSurface::new(s.clone(), value, false)?)))
}

/// The length of an iso line.
fn length(iso: Curve) -> Result<f64> {
    let e = MakeEdge::curve(&Arc::new(iso))?;
    Ok(brep_gprop::linear_properties(e.edge()?, false)?.mass())
}

impl SplitSurface {
    pub fn new(kind: SplitSurfaceKind) -> Self {
        SplitSurface {
            kind,
            surface: None,
            u_values: vec![],
            v_values: vec![],
            status: encode_status(Status::Ok),
            result: CompositeSurface::new(),
            segments: CompositeSurface::new(),
            area: 0.,
            u_size: 0.,
            v_size: 0.,
        }
    }

    /// Init with the bounds of the surface.
    pub fn init_whole(&mut self, s: &HSurface) {
        self.reset(s);
        let (u1, u2, v1, v2) = s.bounds();
        self.u_values = vec![u1, u2];
        self.v_values = vec![v1, v2];
    }

    fn reset(&mut self, s: &HSurface) {
        self.status = encode_status(Status::Ok);
        self.surface = Some(s.clone());
        self.result = CompositeSurface::new();
    }

    pub fn init(&mut self, s: &HSurface, (u_first, u_last): (f64, f64), (v_first, v_last): (f64, f64), area: f64) -> Result<()> {
        self.reset(s);
        self.area = area;
        let (mut u1, mut u2, mut v1, mut v2) = s.bounds();
        if s.is_u_periodic() && u_last - u_first <= u2 - u1 + P_CONFUSION {
            u1 = u_first;
            u2 = u1 + s.u_period()?;
        }
        if s.is_v_periodic() && v_last - v_first <= v2 - v1 + P_CONFUSION {
            v1 = v_first;
            v2 = v1 + s.v_period()?;
        }
        let inside = |a: f64, b: f64, first: f64, last: f64| {
            if first > b - P_CONFUSION || last < a - P_CONFUSION {
                (a, b)
            } else {
                (if a < first { first } else { a }, if last < b { last } else { b })
            }
        };
        let (mut uf, mut ul) = inside(u1, u2, u_first, u_last);
        let (mut vf, mut vl) = inside(v1, v2, v_first, v_last);
        if area != 0. {
            let t = rect(s, uf, ul, vf, vl)?;
            let (u_iso, v_iso) = (iso_curve(&t, true, (uf + ul) / 2.)?, iso_curve(&t, false, (vf + vl) / 2.)?);
            self.u_size = length(v_iso)?;
            self.v_size = length(u_iso)?;
        }
        if ul - uf < P_CONFUSION {
            uf -= P_CONFUSION / 2.;
            ul += P_CONFUSION / 2.;
        }
        if vl - vf < P_CONFUSION {
            vf -= P_CONFUSION / 2.;
            vl += P_CONFUSION / 2.;
        }
        self.u_values = vec![uf, ul];
        self.v_values = vec![vf, vl];
        Ok(())
    }

    pub fn set_u_split_values(&mut self, values: &[f64]) {
        insert_values(&mut self.u_values, values);
    }

    pub fn set_v_split_values(&mut self, values: &[f64]) {
        insert_values(&mut self.v_values, values);
    }

    pub fn u_split_values(&self) -> &[f64] {
        &self.u_values
    }

    pub fn v_split_values(&self) -> &[f64] {
        &self.v_values
    }

    pub fn status(&self, s: Status) -> bool {
        decode_status(self.status, s)
    }

    /// ResSurfaces.
    pub fn result(&self) -> &CompositeSurface {
        &self.result
    }

    pub fn segments(&self) -> &CompositeSurface {
        &self.segments
    }

    pub fn perform(&mut self, segment: bool) -> Result<()> {
        self.compute(segment)?;
        self.build(segment)
    }

    /// The surface and the bounds of the values.
    pub(crate) fn loaded(&self) -> Result<(HSurface, (f64, f64), (f64, f64))> {
        match (&self.surface, &self.u_values[..], &self.v_values[..]) {
            (Some(s), [uf, .., ul], [vf, .., vl]) => Ok((s.clone(), (*uf, *ul), (*vf, *vl))),
            _ => Err(Error::InvalidInput("ShapeUpgrade_SplitSurface without a surface")),
        }
    }

    /// A tool of the given class for the basis of the surface, with the same values.
    pub(crate) fn for_basis(&self, kind: SplitSurfaceKind, basis: &HSurface, u: (f64, f64), v: (f64, f64)) -> Result<Self> {
        let mut sps = SplitSurface::new(kind);
        sps.init(basis, u, v, 0.)?;
        sps.set_u_split_values(&self.u_values);
        sps.set_v_split_values(&self.v_values);
        Ok(sps)
    }

    /// Without segments the values reach over the whole surface.
    pub(crate) fn widen_to_bounds(&mut self) -> Result<()> {
        let (uf, ul, vf, vl) = self.loaded()?.0.bounds();
        for (values, a, b) in [(&mut self.u_values, uf, ul), (&mut self.v_values, vf, vl)] {
            let n = values.len() - 1;
            if !precision::is_infinite(a) {
                values[0] = a;
            }
            if !precision::is_infinite(b) {
                values[n] = b;
            }
        }
        Ok(())
    }

    pub(crate) fn add_done(&mut self, spc: &SplitCurve3d) {
        for s in [Status::Done1, Status::Done2, Status::Done3] {
            if spc.status(s) {
                self.status |= encode_status(s);
            }
        }
    }

    pub fn compute(&mut self, segment: bool) -> Result<()> {
        match self.kind {
            SplitSurfaceKind::Plain => self.status = encode_status(Status::Ok),
            SplitSurfaceKind::Angle(max) => self.compute_angle(max)?,
            SplitSurfaceKind::Area(parts) => self.compute_area(parts)?,
            SplitSurfaceKind::Continuity { criterion, tolerance } => self.compute_continuity(criterion, tolerance, segment)?,
            SplitSurfaceKind::Bezier { .. } => self.compute_bezier(segment)?,
        }
        Ok(())
    }

    fn compute_angle(&mut self, max_angle: f64) -> Result<()> {
        let (s, (first, last), _) = self.loaded()?;
        let (mut basis, mut range) = (&s, None);
        match &*s {
            Surface::RectangularTrimmed(r) => {
                let (u1, u2, _, _) = r.bounds();
                range = Some(u2 - u1);
                basis = r.basis_surface();
            }
            Surface::Offset(o) => basis = o.basis_surface(),
            _ => {}
        }
        if !matches!(&**basis, Surface::Revolution(_) | Surface::Cone(_) | Surface::Torus(_) | Surface::Cylinder(_) | Surface::Sphere(_)) {
            return Ok(());
        }
        let length = last - first;
        let nb = ((length - precision::angular()) / max_angle) as i32 + 1;
        if nb == 1 && !(length < max_angle && range.is_some_and(|r| r < max_angle)) {
            self.status = encode_status(Status::Done2);
        }
        let step = length / f64::from(nb);
        let mut angle = step + first;
        let mut values = vec![];
        for _ in 1..nb {
            values.push(angle);
            angle += step;
        }
        self.set_u_split_values(&values);
        Ok(())
    }

    fn compute_area(&mut self, mut p: AreaSplit) -> Result<()> {
        if p.nb_parts <= 1 {
            return Ok(());
        }
        let (s, ..) = self.loaded()?;
        let (u, v) = ((self.u_values[0], self.u_values[1]), (self.v_values[0], self.v_values[1]));
        let ads = GeomAdaptorSurface::with_bounds(&s, u.0, u.1, v.0, v.1, 0., 0.)?;
        let not_zero = |k: f64| if k == 0. { 1. } else { k };
        let u_size = (u.1 - u.0).abs() / not_zero(ads.u_resolution(1.));
        let v_size = (v.1 - v.0).abs() / not_zero(ads.v_resolution(1.));
        let mut ratio = u_size / v_size;
        // With equal sizes U is cut first, but the numbers of the squares are taken as if V were.
        let (along_v, u_first) = (ratio < 1., ratio > 1.);
        if ratio < 1. {
            ratio = 1. / ratio;
        }
        let fixed = p.nb_u > 0 && p.nb_v > 0;
        let nb = f64::from(p.nb_parts);
        let (nb_first, mut nb_second);
        if p.into_squares && p.nb_parts > 0 {
            if !fixed {
                let square = (self.area / nb).sqrt();
                p.nb_u = ((self.u_size / square) as i32).max(1);
                p.nb_v = ((self.v_size / square) as i32).max(1);
                self.kind = SplitSurfaceKind::Area(p);
            }
            (nb_first, nb_second) = if u_first { (p.nb_u, p.nb_v) } else { (p.nb_v, p.nb_u) };
        } else if ratio >= nb {
            (nb_first, nb_second) = (p.nb_parts, 0);
        } else {
            nb_first = (nb * ratio.ceil()).sqrt().ceil() as i32;
            nb_second = (nb / f64::from(nb_first)).ceil() as i32;
        }
        if nb_second == 1 && !fixed {
            nb_second += 1;
        }
        if nb_first == 0 {
            return Ok(());
        }
        if f64::from(nb_first) * f64::from(nb_second.max(1)) > MAX_PATCHES {
            return Err(Error::InvalidInput("ShapeUpgrade_SplitSurfaceArea::Compute: too many patches"));
        }
        let cut = |values: &mut Vec<f64>, n: i32| {
            let step = (values[1] - values[0]) / f64::from(n);
            let mut par = values[0];
            for i in 1..n {
                par += step;
                values.insert(i as usize, par);
            }
        };
        let (first, second) = if along_v { (&mut self.v_values, &mut self.u_values) } else { (&mut self.u_values, &mut self.v_values) };
        cut(first, nb_first);
        if nb_second != 0 {
            cut(second, nb_second);
        }
        Ok(())
    }

    fn compute_continuity(&mut self, criterion: Continuity, tolerance: f64, segment: bool) -> Result<()> {
        if !segment {
            self.widen_to_bounds()?;
        }
        let (s, u, v) = self.loaded()?;
        if s.continuity() < criterion {
            self.status = encode_status(Status::Done2);
        }
        let uncut = self.u_values.len() == 2 && self.v_values.len() == 2;
        if !uncut {
            self.status = encode_status(Status::Done1);
        }
        let smooth = |s: &Surface, c: Continuity| s.continuity() >= c && uncut;
        let kind = |criterion| SplitSurfaceKind::Continuity { criterion, tolerance };
        let max = |a: f64, b: f64| if a < b { b } else { a };
        let min = |a: f64, b: f64| if b < a { b } else { a };
        match &*s {
            Surface::Revolution(r) => {
                if !smooth(&s, criterion) {
                    let mut spc = SplitCurve3d::new(Split3d::Continuity { criterion, tolerance });
                    spc.init(r.basis_curve(), v.0, v.1);
                    spc.set_split_values(&self.v_values);
                    spc.compute()?;
                    self.v_values = spc.split_values().to_vec();
                    self.add_done(&spc);
                }
            }
            Surface::LinearExtrusion(e) => {
                if !smooth(&s, criterion) {
                    let mut spc = SplitCurve3d::new(Split3d::Continuity { criterion, tolerance });
                    spc.init(e.basis_curve(), u.0, u.1);
                    spc.set_split_values(&self.u_values);
                    spc.compute()?;
                    self.u_values = spc.split_values().to_vec();
                    self.add_done(&spc);
                    if let (true, Some(c)) = (spc.status(Status::Done3), spc.curve()) {
                        // OCCT puts the curve into the surface of the face itself; here the tool has a surface of its own.
                        let mut e = e.clone();
                        e.set_basis_curve(c.clone());
                        self.surface = Some(Arc::new(Surface::LinearExtrusion(e)));
                    }
                }
            }
            Surface::RectangularTrimmed(r) => {
                if !smooth(&s, criterion) {
                    let (u1, u2, v1, v2) = r.bounds();
                    let mut sps = self.for_basis(kind(criterion), r.basis_surface(), (max(u1, u.0), min(u2, u.1)), (max(v1, v.0), min(v2, v.1)))?;
                    sps.compute(true)?;
                    self.take_values(sps);
                }
            }
            Surface::Offset(o) => {
                let criterion = criterion_of_basis(criterion);
                if !smooth(o.basis_surface(), criterion) {
                    let mut sps = self.for_basis(kind(criterion), o.basis_surface(), u, v)?;
                    sps.compute(true)?;
                    self.take_values(sps);
                }
            }
            Surface::BSpline(b) if s.continuity() < criterion => {
                let mut b = b.clone();
                let order = order_of(criterion);
                self.cut_spline(&mut b, true, order, tolerance)?;
                self.cut_spline(&mut b, false, order, tolerance)?;
                if self.status(Status::Done3) {
                    self.surface = Some(Arc::new(Surface::BSpline(b)));
                }
                if self.u_values.len() > 2 || self.v_values.len() > 2 {
                    self.status |= encode_status(Status::Done1);
                }
            }
            _ => {}
        }
        Ok(())
    }

    fn take_values(&mut self, sps: SplitSurface) {
        self.u_values = sps.u_values;
        self.v_values = sps.v_values;
        self.status |= sps.status;
    }

    /// The knots of one direction that are less smooth than asked for go out within the tolerance, or cut the surface.
    fn cut_spline(&mut self, b: &mut occt_geom::BSplineSurface, in_u: bool, order: i32, tolerance: f64) -> Result<()> {
        let values = if in_u { &mut self.u_values } else { &mut self.v_values };
        let (deg, nb, mut iknot, mut last_ind) = if in_u {
            (b.u_degree(), b.nb_u_knots(), b.first_u_knot_index() + 1, b.last_u_knot_index() - 1)
        } else {
            (b.v_degree(), b.nb_v_knots(), b.first_v_knot_index() + 1, b.last_v_knot_index() - 1)
        };
        if nb <= 2 {
            return Ok(());
        }
        let mult = |b: &occt_geom::BSplineSurface, i| if in_u { b.u_multiplicity(i) } else { b.v_multiplicity(i) };
        let mut first = values[0];
        let mut j = 1;
        while j < values.len() {
            occt_parallel::tick();
            let last = values[j];
            while iknot <= last_ind {
                occt_parallel::tick();
                let knot = if in_u { b.u_knot(iknot)? } else { b.v_knot(iknot)? };
                if knot <= first + CONFUSION {
                    iknot += 1;
                    continue;
                }
                if knot >= last - CONFUSION {
                    break;
                }
                if deg - mult(b, iknot)? < order {
                    let new_mult = deg - order;
                    let mut corrected = new_mult >= 0 && if in_u { b.remove_u_knot(iknot, new_mult, tolerance)? } else { b.remove_v_knot(iknot, new_mult, tolerance)? };
                    if corrected && new_mult > 0 {
                        corrected = deg - mult(b, iknot)? >= order;
                    }
                    if corrected {
                        if new_mult == 0 {
                            iknot -= 1;
                            last_ind -= 1;
                        }
                        self.status |= encode_status(Status::Done3);
                    } else {
                        values.insert(j, knot);
                        j += 1;
                    }
                }
                iknot += 1;
            }
            first = last;
            j += 1;
        }
        Ok(())
    }

    /// The grid with the parameters of its patches, which begins at the first values.
    fn natural_grid(&mut self, patches: Vec<Vec<HSurface>>) {
        self.result.init_param(patches, Parametrisation::Natural);
        self.result.set_u_first_value(self.u_values[0]);
        self.result.set_v_first_value(self.v_values[0]);
    }

    pub fn build(&mut self, segment: bool) -> Result<()> {
        if matches!(self.kind, SplitSurfaceKind::Bezier { .. }) {
            return self.build_bezier();
        }
        let (s, (uf, ul), (vf, vl)) = self.loaded()?;
        if self.u_values.len() > 2 || self.v_values.len() > 2 {
            self.status = encode_status(Status::Done1);
        }
        match &*s {
            Surface::Revolution(r) => {
                let mut spc = SplitCurve3d::new(Split3d::Plain);
                spc.init(r.basis_curve(), vf, vl);
                spc.set_split_values(&self.v_values);
                spc.build(segment)?;
                let new: Vec<HSurface> = spc.curves().iter().map(|c| Arc::new(Surface::Revolution(SurfaceOfRevolution::new(c.clone(), &r.axis())))).collect();
                let mut grid = vec![];
                for w in self.u_values.windows(2) {
                    let mut row = vec![];
                    for s in &new {
                        let (u1, u2, v1, v2) = s.bounds();
                        let whole = self.u_values.len() == 2 && uf == u1 && ul == u2;
                        row.push(if whole { s.clone() } else { rect(s, w[0], w[1], v1, v2)? });
                    }
                    grid.push(row);
                }
                self.natural_grid(grid);
                self.add_done(&spc);
                return Ok(());
            }
            Surface::LinearExtrusion(e) => {
                let mut spc = SplitCurve3d::new(Split3d::Plain);
                spc.init(e.basis_curve(), uf, ul);
                spc.set_split_values(&self.u_values);
                spc.build(segment)?;
                let mut grid = vec![];
                for c in spc.curves() {
                    let s: HSurface = Arc::new(Surface::LinearExtrusion(SurfaceOfLinearExtrusion::new(c.clone(), *e.direction())));
                    let (u1, u2, v1, v2) = s.bounds();
                    let max = |a: f64, b: f64| if a < b { b } else { a };
                    let min = |a: f64, b: f64| if b < a { b } else { a };
                    grid.push(if self.v_values.len() > 2 {
                        self.v_values.windows(2).map(|w| rect(&s, u1, u2, w[0], w[1])).collect::<Result<Vec<_>>>()?
                    } else if vf == v1 && vl == v2 {
                        vec![s]
                    } else {
                        vec![rect(&s, max(u1, uf), min(ul, u2), max(vf, v1), min(vl, v2))?]
                    });
                }
                self.natural_grid(grid);
                self.add_done(&spc);
                return Ok(());
            }
            Surface::RectangularTrimmed(r) => {
                let mut sps = self.for_basis(SplitSurfaceKind::Plain, r.basis_surface(), (uf, ul), (vf, vl))?;
                sps.status = self.status;
                sps.build(segment)?;
                self.status |= sps.status;
                self.result = sps.result;
                return Ok(());
            }
            Surface::Offset(o) => {
                let mut sps = self.for_basis(SplitSurfaceKind::Plain, o.basis_surface(), (uf, ul), (vf, vl))?;
                sps.status = self.status;
                sps.build(segment)?;
                let grid = sps.result.patches().iter().map(|row| row.iter().map(|s| offset(s, o.offset())).collect()).collect::<Result<_>>()?;
                self.natural_grid(grid);
                self.status |= sps.status;
                return Ok(());
            }
            _ => {}
        }
        if self.u_values.len() == 2 && self.v_values.len() == 2 {
            let (u1, u2, v1, v2) = s.bounds();
            let near = |a: f64, b: f64| (a - b).abs() < P_CONFUSION;
            if near(u1, uf) && near(u2, ul) && near(v1, vf) && near(v2, vl) {
                self.natural_grid(vec![vec![s]]);
                return Ok(());
            }
            if !segment || !matches!(&*s, Surface::BSpline(_)) || !self.status(Status::Done2) {
                self.natural_grid(vec![vec![rect(&s, uf, ul, vf, vl)?]]);
                return Ok(());
            }
        }
        if let Surface::BSpline(b) = &*s {
            snap_to_knots(&mut self.u_values, b.u_knots(), b.first_u_knot_index(), b.last_u_knot_index());
            snap_to_knots(&mut self.v_values, b.v_knots(), b.first_v_knot_index(), b.last_v_knot_index());
        }
        let mut grid = vec![];
        for u in self.u_values.windows(2) {
            let mut row = vec![];
            for v in self.v_values.windows(2) {
                row.push(match self::segment(&s, u, v) {
                    Some(p) => {
                        self.status |= encode_status(Status::Done3);
                        p
                    }
                    None => rect(&s, u[0], u[1], v[0], v[1])?,
                });
            }
            grid.push(row);
        }
        self.result.init_joints(grid, &self.u_values, &self.v_values);
        Ok(())
    }
}

/// Segment of a copy of a B-spline or a Bezier surface; None for another surface and where it throws.
fn segment(s: &HSurface, u: &[f64], v: &[f64]) -> Option<HSurface> {
    let mut s = (**s).clone();
    match &mut s {
        Surface::BSpline(b) => b.segment(u[0], u[1], v[0], v[1], P_CONFUSION, P_CONFUSION),
        Surface::Bezier(b) => b.segment(u[0], u[1], v[0], v[1]),
        _ => return None,
    }
    .ok()?;
    Some(Arc::new(s))
}
