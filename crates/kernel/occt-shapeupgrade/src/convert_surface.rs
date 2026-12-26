// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeUpgrade_ConvertSurfaceToBezierBasis.

use std::sync::Arc;

use occt_convert::geom_convert::BSplineSurfaceToBezierSurface;
use occt_geom::{BezierSurface, OffsetCurve, RectangularTrimmedSurface, SurfaceOfRevolution};
use occt_gp::Trsf;
use occt_shapeanalysis::prelude::*;
use occt_shapeanalysis::shape_extend::CompositeSurface;

use crate::split_curve::{insert_knots, Split3d, SplitCurve3d};
use crate::split_surface::{offset, rect, SplitSurface, SplitSurfaceKind};
use crate::{Error, Result};

const CURVE: Split3d = Split3d::Bezier { line_mode: true, circle_mode: true, conic_mode: true };

/// Knots go between the values; what lies near a value is told by differences.
fn insert(values: &mut Vec<f64>, knots: &[f64]) {
    insert_knots(values, knots.iter().skip(1).copied(), |k, first| k - first <= P_CONFUSION, |k, last| last - k <= P_CONFUSION);
}

/// The joints without those that lie on the one before, and the patches between joints that differ.
fn filtered(joints: &[f64]) -> (Vec<f64>, Vec<i32>) {
    let mut kept = (vec![joints[0]], vec![]);
    for i in 1..joints.len() {
        if joints[i] - joints[i - 1] >= P_CONFUSION {
            kept.0.push(joints[i]);
            kept.1.push(i as i32);
        }
    }
    kept
}

impl SplitSurface {
    fn set_segments(&mut self, grid: Vec<Vec<HSurface>>, u: &[f64], v: &[f64]) {
        self.segments = CompositeSurface::from_grid_joints(grid, u, v).0;
    }

    pub(crate) fn compute_bezier(&mut self, segment: bool) -> Result<()> {
        let SplitSurfaceKind::Bezier { plane_mode, revolution_mode, extrusion_mode, bspline_mode } = self.kind else { return Ok(()) };
        if !segment {
            self.widen_to_bounds()?;
        }
        let (s, (uf, ul), (vf, vl)) = self.loaded()?;
        let (us, vs) = ([uf, ul], [vf, vl]);
        match &*s {
            Surface::RectangularTrimmed(_) | Surface::Offset(_) => {
                let basis = match &*s {
                    Surface::RectangularTrimmed(r) => r.basis_surface(),
                    Surface::Offset(o) => o.basis_surface(),
                    _ => &s,
                };
                // The modes of the tool for the basis are the ones of a new tool.
                let kind = SplitSurfaceKind::Bezier { plane_mode: true, revolution_mode: true, extrusion_mode: true, bspline_mode: true };
                let mut converter = self.for_basis(kind, basis, (uf, ul), (vf, vl))?;
                converter.compute(true)?;
                self.u_values = converter.u_values;
                self.v_values = converter.v_values;
                self.status |= converter.status;
                self.segments = converter.segments;
            }
            Surface::Plane(p) if plane_mode => {
                let poles = [p.value(uf, vf)?, p.value(uf, vl)?, p.value(ul, vf)?, p.value(ul, vl)?];
                self.set_segments(vec![vec![Arc::new(Surface::Bezier(BezierSurface::new(&poles, 2)?))]], &us, &vs);
                self.status = encode_status(Status::Done1);
            }
            Surface::Bezier(b) => {
                let whole = uf < P_CONFUSION && ul > 1. - P_CONFUSION && vf < P_CONFUSION && vl > 1. - P_CONFUSION;
                let mut patch = s.clone();
                if !whole {
                    let mut b = b.clone();
                    b.segment(uf, ul, vf, vl)?;
                    patch = Arc::new(Surface::Bezier(b));
                }
                self.status = encode_status(if whole { Status::Ok } else { Status::Done2 });
                self.set_segments(vec![vec![patch]], &us, &vs);
            }
            Surface::BSpline(b) if bspline_mode => {
                let converter = BSplineSurfaceToBezierSurface::new(b)?;
                let (u_knots, v_knots) = (converter.surface.u_knots(), converter.surface.v_knots());
                let ((uj, rows), (vj, cols)) = (filtered(u_knots), filtered(v_knots));
                let mut grid = vec![];
                for &i in &rows {
                    grid.push(cols.iter().map(|&j| Ok(Arc::new(Surface::Bezier(converter.patch(i, j)?)))).collect::<Result<Vec<_>>>()?);
                }
                self.set_segments(grid, &uj, &vj);
                insert(&mut self.u_values, u_knots);
                insert(&mut self.v_values, v_knots);
                self.status = encode_status(Status::Done1);
            }
            Surface::Revolution(r) if revolution_mode => {
                let mut basis = r.basis_curve();
                if let Curve::Trimmed(t) = &**basis {
                    basis = t.basis_curve();
                }
                let off = if let Curve::Offset(o) = &**basis { Some(o) } else { None };
                let mut converter = SplitCurve3d::new(CURVE);
                converter.init(off.map_or(basis, |o| o.basis_curve()), vf, vl);
                converter.perform(true)?;
                self.status = encode_status(if converter.status(Status::Done) { Status::Done1 } else { Status::Ok });
                let (umin, umax, _, _) = s.bounds();
                let mut row = vec![];
                for c in converter.curves() {
                    let c = match off {
                        Some(o) => Arc::new(Curve::Offset(OffsetCurve::new(c.clone(), o.offset(), *o.direction(), false)?)),
                        None => c.clone(),
                    };
                    let rev: HSurface = Arc::new(Surface::Revolution(SurfaceOfRevolution::new(c, &r.axis())));
                    row.push(if uf - umin < P_CONFUSION && umax - ul < P_CONFUSION {
                        rev
                    } else {
                        Arc::new(Surface::RectangularTrimmed(RectangularTrimmedSurface::new_one_direction(rev, uf, ul, true, true)?))
                    });
                }
                let joints = converter.split_params().get(..=row.len()).ok_or(Error::InvalidInput("ShapeUpgrade_ConvertSurfaceToBezierBasis: joints"))?;
                self.set_segments(vec![row], &us, joints);
                insert(&mut self.v_values, converter.split_values());
            }
            Surface::LinearExtrusion(e) if extrusion_mode => {
                let mut converter = SplitCurve3d::new(CURVE);
                converter.init(e.basis_curve(), uf, ul);
                converter.perform(true)?;
                let shift = |v: f64| -> Result<Trsf> {
                    let mut t = Trsf::default();
                    t.set_translation(&Vec3::from_points(&e.value(uf, 0.)?, &e.value(uf, v)?));
                    Ok(t)
                };
                let (shift_f, shift_l) = (shift(vf)?, shift(vl)?);
                let mut grid = vec![];
                for c in converter.curves() {
                    let Curve::Bezier(b) = &**c else { return Err(Error::InvalidInput("ShapeUpgrade_ConvertSurfaceToBezierBasis: no Bezier curve")) };
                    let poles: Vec<Pnt> = b.poles().iter().flat_map(|p| [p.transformed(&shift_f), p.transformed(&shift_l)]).collect();
                    grid.push(vec![Arc::new(Surface::Bezier(BezierSurface::new(&poles, 2)?))]);
                }
                let joints = converter.split_params().get(..=grid.len()).ok_or(Error::InvalidInput("ShapeUpgrade_ConvertSurfaceToBezierBasis: joints"))?;
                self.set_segments(grid, joints, &vs);
                // OCCT adds the first value where it means to take it off.
                insert_knots(&mut self.u_values, converter.split_values().iter().skip(1).copied(), |k, first| k + first <= P_CONFUSION, |k, last| last - k <= P_CONFUSION);
                self.status = encode_status(Status::Done1);
            }
            _ => {
                let (u1, u2, _, v2) = s.bounds();
                let whole = u1 - uf < P_CONFUSION && ul - u2 < P_CONFUSION && v2 - vf < P_CONFUSION && vl - v2 < P_CONFUSION;
                let patch = if whole { s.clone() } else { rect(&s, uf, ul, vf, vl)? };
                self.set_segments(vec![vec![patch]], &us, &vs);
                self.status = encode_status(Status::Ok);
            }
        }
        Ok(())
    }

    pub(crate) fn build_bezier(&mut self) -> Result<()> {
        let (s, ..) = self.loaded()?;
        let basis = if let Surface::RectangularTrimmed(r) = &*s { r.basis_surface() } else { &s };
        let value = if let Surface::Offset(o) = &**basis { Some(o.offset()) } else { None };
        let behind = Error::InvalidInput("ShapeUpgrade_ConvertSurfaceToBezierBasis::Build behind the last patch");
        let (us, vs) = (self.segments.u_joint_values(), self.segments.v_joint_values());
        let mut grid = vec![];
        let mut j1 = 1;
        for u in self.u_values.windows(2) {
            while j1 < us.len() && u[1] - us[j1] >= P_CONFUSION {
                occt_parallel::tick();
                j1 += 1;
            }
            let mut row = vec![];
            let mut j2 = 1;
            for v in self.v_values.windows(2) {
                while j2 < vs.len() && v[1] - vs[j2] >= P_CONFUSION {
                    occt_parallel::tick();
                    j2 += 1;
                }
                if j1 == us.len() || j2 == vs.len() {
                    return Err(behind);
                }
                let patch = self.segments.patch(j1, j2);
                let (u1, u2, v1, v2) = patch.bounds();
                let (u_first, v_first) = (us[j1 - 1], vs[j2 - 1]);
                let (u_fact, v_fact) = ((u2 - u1) / (us[j1] - u_first), (v2 - v1) / (vs[j2] - v_first));
                let at_u = |p: f64| u1 + (p - u_first) * u_fact;
                let at_v = |p: f64| v1 + (p - v_first) * v_fact;
                let res = get_segment(patch, (at_u(u[0]), at_u(u[1])), (at_v(v[0]), at_v(v[1])))?;
                row.push(if let Some(value) = value { offset(&res, value)? } else { res });
            }
            grid.push(row);
        }
        self.result = CompositeSurface::from_grid_joints(grid, &self.u_values, &self.v_values).0;
        Ok(())
    }
}

/// GetSegment: a part of a patch.
fn get_segment(s: &HSurface, (u1, u2): (f64, f64), (v1, v2): (f64, f64)) -> Result<HSurface> {
    if let Surface::Bezier(b) = &**s {
        if u1 < P_CONFUSION && u2 > 1. - P_CONFUSION && v1 < P_CONFUSION && v2 > 1. - P_CONFUSION {
            return Ok(s.clone());
        }
        let mut b = b.clone();
        b.segment(u1, u2, v1, v2)?;
        return Ok(Arc::new(Surface::Bezier(b)));
    }
    let basis = if let Surface::RectangularTrimmed(r) = &**s { r.basis_surface() } else { s };
    if let Surface::Revolution(r) = &**basis {
        let (umin, umax, _, _) = r.bounds();
        let mut r = r.clone();
        let part = |c: &Curve| -> Result<Option<HCurve>> {
            let Curve::Bezier(b) = c else { return Ok(None) };
            let mut b = b.clone();
            b.segment(v1, v2)?;
            Ok(Some(Arc::new(Curve::Bezier(b))))
        };
        let c = match &**r.basis_curve() {
            Curve::Offset(o) => match part(o.basis_curve())? {
                Some(b) => Some(Arc::new(Curve::Offset(OffsetCurve::new(b, o.offset(), *o.direction(), true)?))),
                None => None,
            },
            c => part(c)?,
        };
        if let Some(c) = c {
            r.set_basis_curve(c);
        }
        let r: HSurface = Arc::new(Surface::Revolution(r));
        if (u1 - umin).abs() < P_CONFUSION && (u2 - umax).abs() < P_CONFUSION {
            return Ok(r);
        }
        return Ok(Arc::new(Surface::RectangularTrimmed(RectangularTrimmedSurface::new_one_direction(r, u1, u2, true, true)?)));
    }
    let (umin, umax, vmin, vmax) = s.bounds();
    if u1 - umin < P_CONFUSION && umax - u2 < P_CONFUSION && v1 - vmin < P_CONFUSION && vmax - v2 < P_CONFUSION {
        return Ok(s.clone());
    }
    rect(s, u1, u2, v1, v2)
}
