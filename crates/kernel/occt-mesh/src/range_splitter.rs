// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The range splitters of BRepMesh (ModelingAlgorithms/TKMesh/BRepMesh): BRepMesh_DefaultRangeSplitter,
//! BRepMesh_CylinderRangeSplitter, BRepMesh_ConeRangeSplitter, BRepMesh_SphereRangeSplitter,
//! BRepMesh_UVParamRangeSplitter, BRepMesh_TorusRangeSplitter, BRepMesh_NURBSRangeSplitter,
//! BRepMesh_BoundaryParamsRangeSplitter, BRepMesh_ExtrusionRangeSplitter, BRepMesh_UndefinedRangeSplitter. Each knows
//! the range of a face in its parameters and makes the nodes inside of it.
//!
//! OCCT's classes derive from each other. Here `SplitterKind` tells which one it is.

use std::collections::HashSet;
use std::hash::BuildHasherDefault;
use std::sync::Arc;

use occt_approx2::iso_curve::iso_curve;
use occt_brepadaptor::BRepAdaptorSurface;
use occt_brepbuilder2::gcpnts::TangentialDeflection;
use occt_geom::{CurveType, GeomAdaptorCurve, HSurface, Shape as GeomAbsShape, SurfaceType};
use occt_gp::{gp, precision, Pnt, Pnt2d, Vec3};
use occt_topo::brep::tool as bt;

use crate::cells::CellHasher;
use crate::cslib::norm_estim;
use crate::data::{EdgeData, FaceData, Parameters};
use crate::error::{Error, Result};
use crate::geom_tool::square_deflection_of_segment;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SplitterKind {
    Default,
    Cylinder,
    Cone,
    Sphere,
    Torus,
    Nurbs,
    BoundaryParams,
    Extrusion,
    Undefined,
}

/// A set of numbers by their bits.
type RealSet = HashSet<u64, BuildHasherDefault<CellHasher>>;

/// The bits of a number, the same for both zeros.
fn bits(v: f64) -> u64 {
    (v + 0.0).to_bits()
}

/// NCollection_IndexedMap<double>: numbers, each once, in the order in which they came.
#[derive(Clone, Debug, Default)]
pub struct RealMap {
    values: Vec<f64>,
    seen: RealSet,
}

impl RealMap {
    pub fn add(&mut self, v: f64) -> bool {
        let is_new = self.seen.insert(bits(v));
        if is_new {
            self.values.push(v);
        }
        is_new
    }
    pub fn len(&self) -> usize {
        self.values.len()
    }
    pub fn is_empty(&self) -> bool {
        self.values.is_empty()
    }
    pub fn values(&self) -> &[f64] {
        &self.values
    }
}

/// Unified range splitter matching the C++ inheritance hierarchy.
#[derive(Clone)]
pub struct RangeSplitter {
    pub kind: SplitterKind,
    pub surface: BRepAdaptorSurface,
    pub face_deflection: f64,
    pub face_tolerance: f64,
    pub range_u: (f64, f64),
    pub range_v: (f64, f64),
    pub delta: (f64, f64),
    pub tolerance: (f64, f64),
    pub is_valid: bool,
    /// The surface goes on beyond its bounds for as far as the outline of the face does.
    pub is_extended: bool,
    // Cylinder-specific
    cyl_du: f64,
    // UVParamRangeSplitter-specific (Torus, NURBS, BoundaryParams, Extrusion, Undefined)
    pub u_params: RealMap,
    pub v_params: RealMap,
}

impl RangeSplitter {
    /// Reset
    pub fn new(kind: SplitterKind, face: &FaceData, params: &Parameters) -> Result<Self> {
        let surface = face.surface.as_ref().ok_or(Error::Failure("the face has no surface"))?.adaptor();
        let face_tol = bt::tolerance_face(&face.face);
        let mut s = RangeSplitter {
            kind,
            surface,
            face_deflection: face.deflection,
            face_tolerance: face_tol,
            range_u: (1.0e100, -1.0e100),
            range_v: (1.0e100, -1.0e100),
            delta: (1.0, 1.0),
            tolerance: (precision::confusion(), precision::confusion()),
            is_valid: true,
            is_extended: false,
            cyl_du: 0.0,
            u_params: RealMap::default(),
            v_params: RealMap::default(),
        };
        if kind == SplitterKind::Cylinder {
            s.cyl_du = TangentialDeflection::arc_angular_step(
                s.surface.cylinder()?.radius(),
                s.face_deflection,
                params.angle,
                params.min_size,
            );
        }
        Ok(s)
    }

    pub fn add_point(&mut self, p: &Pnt2d) {
        self.range_u.0 = p.x().min(self.range_u.0);
        self.range_u.1 = p.x().max(self.range_u.1);
        self.range_v.0 = p.y().min(self.range_v.0);
        self.range_v.1 = p.y().max(self.range_v.1);
        if matches!(self.kind, SplitterKind::Torus | SplitterKind::BoundaryParams) {
            self.u_params.add(p.x());
            self.v_params.add(p.y());
        }
    }

    /// AdjustRange
    pub fn adjust_range(&mut self) -> Result<()> {
        let noise = if self.is_extended { self.noise() } else { (f64::INFINITY, f64::INFINITY) };
        Self::update_range(
            self.surface.first_u_parameter(),
            self.surface.last_u_parameter(),
            self.surface.is_u_periodic(),
            noise.0,
            (&mut self.range_u.0, &mut self.range_u.1),
        );
        if self.range_u.1 < self.range_u.0 {
            self.is_valid = false;
            return self.check_bezier_range();
        }
        Self::update_range(
            self.surface.first_v_parameter(),
            self.surface.last_v_parameter(),
            self.surface.is_v_periodic(),
            noise.1,
            (&mut self.range_v.0, &mut self.range_v.1),
        );
        if self.range_v.1 < self.range_v.0 {
            self.is_valid = false;
            return self.check_bezier_range();
        }
        let len_u = self.compute_length_u()?;
        let len_v = self.compute_length_v()?;
        self.is_valid = len_u > precision::p_confusion() && len_v > precision::p_confusion();
        if self.is_valid {
            self.compute_tolerance();
            if self.kind == SplitterKind::Cylinder {
                let rv = self.range_v;
                self.delta.0 = self.cyl_du / len_v.max(rv.1 - rv.0);
                self.delta.1 = 1.0;
            } else {
                self.compute_delta(len_u, len_v);
            }
        }
        self.check_bezier_range()
    }
    /// BRepMesh_NURBSRangeSplitter::AdjustRange: a Bezier surface goes from 0 to 1.
    fn check_bezier_range(&mut self) -> Result<()> {
        let is_nurbs = matches!(
            self.kind,
            SplitterKind::Nurbs | SplitterKind::BoundaryParams | SplitterKind::Extrusion | SplitterKind::Undefined
        );
        if is_nurbs && self.surface.get_type() == SurfaceType::BezierSurface {
            self.is_valid =
                self.range_u.0 >= -0.5 && self.range_u.1 <= 1.5 && self.range_v.0 >= -0.5 && self.range_v.1 <= 1.5;
        }
        Ok(())
    }

    /// How far wires may go beyond the bounds of the surface by their tolerance.
    fn noise(&self) -> (f64, f64) {
        let tolerance = 2.0 * self.face_tolerance.max(self.face_deflection);
        (self.surface.u_resolution(tolerance), self.surface.v_resolution(tolerance))
    }
    /// Whether the wires go farther beyond the bounds of the surface than that, where it is not periodic.
    pub fn is_beyond_bounds(&self) -> bool {
        let s = &self.surface;
        let is_beyond = |first: f64, last: f64, noise: f64, range: (f64, f64)| first - range.0 > noise || range.1 - last > noise;
        let noise = self.noise();
        (!s.is_u_periodic() && is_beyond(s.first_u_parameter(), s.last_u_parameter(), noise.0, self.range_u))
            || (!s.is_v_periodic() && is_beyond(s.first_v_parameter(), s.last_v_parameter(), noise.1, self.range_v))
    }
    /// updateRange: the range of the wires inside the bounds of the surface, or no longer than its period. What goes beyond
    /// the bounds by more than `noise` stays.
    fn update_range(geom_first: f64, geom_last: f64, is_periodic: bool, noise: f64, (df, dl): (&mut f64, &mut f64)) {
        if *df < geom_first || *dl > geom_last {
            if is_periodic {
                if (*dl - *df) > (geom_last - geom_first) {
                    *dl = *df + (geom_last - geom_first);
                }
            } else if *df < geom_last && *dl > geom_first {
                if geom_first > *df && geom_first - *df <= noise {
                    *df = geom_first;
                }
                if geom_last < *dl && *dl - geom_last <= noise {
                    *dl = geom_last;
                }
            }
        }
    }

    fn compute_tolerance(&mut self) {
        let diff_u = self.range_u.1 - self.range_u.0;
        let diff_v = self.range_v.1 - self.range_v.0;
        let res_u = self.surface.u_resolution(self.face_tolerance) * 1.1;
        let res_v = self.surface.v_resolution(self.face_tolerance) * 1.1;
        let defl_uv: f64 = 1.0e-5;
        self.tolerance.0 = defl_uv.min(res_u).max(1.0e-7 * diff_u);
        self.tolerance.1 = defl_uv.min(res_v).max(1.0e-7 * diff_v);
    }

    fn compute_delta(&mut self, len_u: f64, len_v: f64) {
        let diff_u = self.range_u.1 - self.range_u.0;
        let diff_v = self.range_v.1 - self.range_v.0;
        self.delta.0 = diff_u / if len_u < self.tolerance.0 { 1.0 } else { len_u };
        self.delta.1 = diff_v / if len_v < self.tolerance.1 { 1.0 } else { len_v };
    }

    fn compute_length_u(&self) -> Result<f64> {
        let mut longu = 0.0;
        let du = 0.05 * (self.range_u.1 - self.range_u.0);
        let vave = 0.5 * (self.range_v.1 + self.range_v.0);
        let mut p11 = self.surface.d0(self.range_u.0, self.range_v.0)?;
        let mut p21 = self.surface.d0(self.range_u.0, vave)?;
        let mut p31 = self.surface.d0(self.range_u.0, self.range_v.1)?;
        let mut ucur = self.range_u.0 + du;
        for _ in 1..=20 {
            let p12 = self.surface.d0(ucur, self.range_v.0)?;
            let p22 = self.surface.d0(ucur, vave)?;
            let p32 = self.surface.d0(ucur, self.range_v.1)?;
            longu += p11.distance(&p12) + p21.distance(&p22) + p31.distance(&p32);
            p11 = p12;
            p21 = p22;
            p31 = p32;
            ucur += du;
        }
        Ok(longu / 3.0)
    }

    fn compute_length_v(&self) -> Result<f64> {
        let mut longv = 0.0;
        let dv = 0.05 * (self.range_v.1 - self.range_v.0);
        let uave = 0.5 * (self.range_u.1 + self.range_u.0);
        let mut p11 = self.surface.d0(self.range_u.0, self.range_v.0)?;
        let mut p21 = self.surface.d0(uave, self.range_v.0)?;
        let mut p31 = self.surface.d0(self.range_u.1, self.range_v.0)?;
        let mut vcur = self.range_v.0 + dv;
        for _ in 1..=20 {
            let p12 = self.surface.d0(self.range_u.0, vcur)?;
            let p22 = self.surface.d0(uave, vcur)?;
            let p32 = self.surface.d0(self.range_u.1, vcur)?;
            longv += p11.distance(&p12) + p21.distance(&p22) + p31.distance(&p32);
            p11 = p12;
            p21 = p22;
            p31 = p32;
            vcur += dv;
        }
        Ok(longv / 3.0)
    }

    pub fn scale(&self, p: &Pnt2d, to_face_basis: bool) -> Pnt2d {
        if to_face_basis {
            Pnt2d::new(
                (p.x() - self.range_u.0) / self.delta.0,
                (p.y() - self.range_v.0) / self.delta.1,
            )
        } else {
            Pnt2d::new(
                p.x() * self.delta.0 + self.range_u.0,
                p.y() * self.delta.1 + self.range_v.0,
            )
        }
    }

    /// Point
    pub fn point(&self, uv: &Pnt2d) -> Result<Pnt> {
        Ok(self.surface.d0(uv.x(), uv.y())?)
    }

    /// `BRepMesh_ConeRangeSplitter::GetSplitSteps`.
    pub fn cone_split_steps(&self, params: &Parameters) -> Result<((f64, f64), (i32, i32))> {
        let cone = self.surface.cone()?;
        let ref_r = cone.ref_radius();
        let s_ang = cone.semi_angle();
        let radius = (ref_r + self.range_v.0 * s_ang.sin())
            .abs()
            .max((ref_r + self.range_v.1 * s_ang.sin()).abs());
        let mut du = TangentialDeflection::arc_angular_step(
            radius,
            self.face_deflection,
            params.angle,
            params.min_size,
        );
        let diff_u = self.range_u.1 - self.range_u.0;
        let diff_v = self.range_v.1 - self.range_v.0;
        let scale = du * radius;
        let ratio = 1.0_f64.max((diff_v / scale).ln());
        let nb_u = (diff_u / du) as i32;
        let nb_v = (diff_v / scale / ratio) as i32;
        du = diff_u / (nb_u as f64 + 1.0);
        let dv = diff_v / nb_v.saturating_add(ratio as i32) as f64;
        Ok(((du, dv), (nb_u, nb_v)))
    }

    pub fn generate_surface_nodes(
        &mut self,
        face: &FaceData,
        face_idx: usize,
        edges: &[EdgeData],
        params: &Parameters,
    ) -> Result<Vec<Pnt2d>> {
        match self.kind {
            SplitterKind::Default => Ok(Vec::new()),
            SplitterKind::Cylinder => self.gen_cylinder_nodes(),
            SplitterKind::Cone => self.gen_cone_nodes(params),
            SplitterKind::Sphere => self.gen_sphere_nodes(params),
            SplitterKind::Torus => self.gen_torus_nodes(params),
            SplitterKind::Nurbs
            | SplitterKind::BoundaryParams
            | SplitterKind::Extrusion
            | SplitterKind::Undefined => self.gen_nurbs_nodes(face, face_idx, edges, params),
        }
    }

    fn gen_cylinder_nodes(&self) -> Result<Vec<Pnt2d>> {
        let radius = self.surface.cylinder()?.radius();
        let mut nb_u = 0i32;
        let nb_v = 0i32;
        let su = self.range_u.1 - self.range_u.0;
        let sv = self.range_v.1 - self.range_v.0;
        if su * radius > self.face_deflection {
            nb_u = (su / self.cyl_du) as i32;
        }
        let du = su / (nb_u as f64 + 1.0);
        let dv = sv / (nb_v as f64 + 1.0);
        let max_v = self.range_v.1 - dv * 0.5;
        let max_u = self.range_u.1 - du * 0.5;
        let lines_u = grid_lines(self.range_u.0 + du, du, max_u)?;
        let lines_v = grid_lines(self.range_v.0 + dv, dv, max_v)?;
        check_nodes(lines_u.len(), lines_v.len())?;
        Ok(lines_v.iter().flat_map(|&v| lines_u.iter().map(move |&u| Pnt2d::new(u, v))).collect())
    }

    fn gen_cone_nodes(&self, params: &Parameters) -> Result<Vec<Pnt2d>> {
        let ((du, dv), _) = self.cone_split_steps(params)?;
        let max_v = self.range_v.1 - dv * 0.5;
        let max_u = self.range_u.1 - du * 0.5;
        let lines_u = grid_lines(self.range_u.0 + du, du, max_u)?;
        let lines_v = grid_lines(self.range_v.0 + dv, dv, max_v)?;
        check_nodes(lines_u.len(), lines_v.len())?;
        Ok(lines_v.iter().flat_map(|&v| lines_u.iter().map(move |&u| Pnt2d::new(u, v))).collect())
    }

    fn gen_sphere_nodes(&self, params: &Parameters) -> Result<Vec<Pnt2d>> {
        let sph = self.surface.sphere()?;
        let step = 0.7
            * TangentialDeflection::arc_angular_step(
                sph.radius(),
                self.face_deflection,
                params.angle,
                params.min_size,
            );
        let compute_step = |range: (f64, f64), s: f64| -> (f64, f64) {
            let diff = range.1 - range.0;
            let step_out = diff / ((diff / s) as i32 as f64 + 1.0);
            (step_out, range.1 - precision::p_confusion())
        };
        let so_v = compute_step(self.range_v, step);
        let so_u = compute_step(self.range_u, step);
        // Every second row begins half a step later.
        let shifted = grid_lines(self.range_u.0 + so_u.0 * 0.5, so_u.0, so_u.1)?;
        let lines_u = grid_lines(self.range_u.0 + 0.0, so_u.0, so_u.1)?;
        let lines_v = grid_lines(self.range_v.0 + so_v.0, so_v.0, so_v.1)?;
        check_nodes(lines_u.len(), lines_v.len())?;
        let row = |(i, &v): (usize, &f64)| {
            let lines = if i % 2 == 0 { &shifted } else { &lines_u };
            lines.iter().map(move |&u| Pnt2d::new(u, v)).collect::<Vec<_>>()
        };
        Ok(lines_v.iter().enumerate().flat_map(row).collect())
    }

    fn gen_torus_nodes(&self, params: &Parameters) -> Result<Vec<Pnt2d>> {
        let tor = self.surface.torus()?;
        let r = tor.minor_radius();
        let big_r = tor.major_radius();
        let diff_u = self.range_u.1 - self.range_u.0;
        let diff_v = self.range_v.1 - self.range_v.0;

        let old_dv = TangentialDeflection::arc_angular_step(
            r,
            self.face_deflection,
            params.angle,
            params.min_size,
        );
        let mut dv = old_dv;
        let nb_v = ((diff_v / dv) as i32).max(2);
        dv = diff_v / (nb_v as f64 + 1.0);

        // Other than OCCT (DEPARTURES.md): the circles of this face along U are no larger than the largest
        // |R + r cos v| over its range. A narrow patch at the axis of a spindle torus (radii 323 m, patch 0.03 mm) got 16
        // million steps from R + r. A face with v = 0 in it has R + r and R as in OCCT.
        let two_pi = 2.0 * std::f64::consts::PI;
        let (c0, c1) = (self.range_v.0.cos(), self.range_v.1.cos());
        let mut cos_min = c0.min(c1);
        let mut cos_max = c0.max(c1);
        if two_pi * (self.range_v.0 / two_pi).ceil() <= self.range_v.1 {
            cos_max = 1.0;
        }
        if two_pi * ((self.range_v.0 - std::f64::consts::PI) / two_pi).ceil()
            + std::f64::consts::PI
            <= self.range_v.1
        {
            cos_min = -1.0;
        }
        let rho = if crate::as_occt() {
            f64::INFINITY
        } else {
            (big_r + r * cos_min).abs().max((big_r + r * cos_max).abs())
        };

        let ru = (big_r + r).min(rho);
        let mut du = if ru > 1.0e-16 {
            let mut du0 = TangentialDeflection::arc_angular_step(
                ru,
                self.face_deflection,
                params.angle,
                params.min_size,
            );
            let aa = (du0 * du0 + old_dv * old_dv).sqrt();
            if aa < gp::resolution() {
                return Ok(Vec::new());
            }
            du0 *= old_dv.min(du0) / aa;
            du0
        } else {
            dv
        };
        let mut nb_u = ((diff_u / du) as i32).max(2);
        nb_u = nb_u.max((nb_v as f64 * diff_u * big_r.min(rho) / (diff_v * r) / 5.0) as i32);
        du = diff_u / (nb_u as f64 + 1.0);

        check_nodes(nb_u as usize, nb_v as usize)?;
        let param_u = if big_r < r {
            (0..=nb_u).map(|i| self.range_u.0 + i as f64 * du).collect()
        } else {
            Self::fill_torus_params(&self.u_params, self.range_u, nb_u, 0.5)
        };
        let param_v = Self::fill_torus_params(&self.v_params, self.range_v, nb_v, 2.0 / 3.0);

        let new_u = (self.range_u.0 + du * 0.1, self.range_u.1 - du * 0.1);
        let new_v = (self.range_v.0 + dv * 0.1, self.range_v.1 - dv * 0.1);
        let mut nodes = Vec::new();
        for &pas_u in &param_u {
            if pas_u >= new_u.0 && pas_u < new_u.1 {
                for &pas_v in &param_v {
                    if pas_v >= new_v.0 && pas_v < new_v.1 {
                        nodes.push(Pnt2d::new(pas_u, pas_v));
                    }
                }
            }
        }
        Ok(nodes)
    }

    fn fill_torus_params(
        params: &RealMap,
        range: (f64, f64),
        steps_nb: i32,
        scale: f64,
    ) -> Vec<f64> {
        let mut arr = params.values().to_vec();
        let len = arr.len();
        if len == 0 {
            return Vec::new();
        }
        let diff = (range.1 - range.0).abs();
        let mut step = Self::calc_average_duv(&mut arr);
        step = step.max(diff / steps_nb as f64 / 2.0);
        let mut std_step = diff / len as f64;
        if step > std_step {
            std_step = step;
        }
        std_step *= scale;

        let mut out = Vec::new();
        for &pp in &arr {
            if out.iter().all(|&x: &f64| (x - pp).abs() > std_step) {
                out.push(pp);
            }
        }
        out
    }

    fn calc_average_duv(p: &mut [f64]) -> f64 {
        let len = p.len();
        let mut n = 0usize;
        let mut result = 0.0;
        for i in 0..len {
            for j in (i + 1)..len {
                if p[i] > p[j] {
                    p.swap(i, j);
                }
            }
            if i != 0 {
                let d = (p[i] - p[i - 1]).abs();
                if d > 1.0e-7 {
                    result += d;
                    n += 1;
                }
            }
        }
        if n > 0 { result / n as f64 } else { -1.0 }
    }

    /// getUndefinedIntervalNb: into how many parts a direction is cut where the surface has no intervals.
    fn undefined_interval_nb(&self, is_u: bool) -> Result<i32> {
        let surface = self.surface.surface();
        match self.kind {
            SplitterKind::Undefined => Ok(1),
            SplitterKind::Extrusion => {
                let curve = surface.basis_curve()?;
                let nb = curve.nb_intervals(CONTINUITY)?;
                if nb == 1 && matches!(curve.get_type(), CurveType::BezierCurve | CurveType::BSplineCurve) {
                    return Ok(curve.nb_poles()? - 1);
                }
                Ok(nb)
            }
            _ => Ok(if is_u { surface.nb_u_poles()? } else { surface.nb_v_poles()? } - 1),
        }
    }

    /// getUndefinedInterval
    fn intervals(&self, is_u: bool, range: (f64, f64)) -> Result<Vec<f64>> {
        let nb = if is_u { self.surface.nb_u_intervals(CONTINUITY)? } else { self.surface.nb_v_intervals(CONTINUITY)? };
        if nb == 1 {
            let nb = self.undefined_interval_nb(is_u)?;
            if nb > 1 {
                let diff = (range.1 - range.0) / nb as f64;
                return Ok((1..nb).map(|i| range.0 + i as f64 * diff).collect());
            }
        }
        Ok(if is_u { self.surface.u_intervals(CONTINUITY)? } else { self.surface.v_intervals(CONTINUITY)? })
    }

    /// initParameters: false where no interval begins in the range of the face.
    fn init_parameters(&mut self, face: &FaceData, face_idx: usize, edges: &[EdgeData]) -> Result<bool> {
        if self.kind == SplitterKind::BoundaryParams {
            return Ok(true);
        }
        let intervals_u = self.intervals(true, self.range_u)?;
        let intervals_v = self.intervals(false, self.range_v)?;
        let surface = self.surface.geom_surface().ok_or(Error::Failure("the face has no surface"))?;
        let is_split = to_split_intervals(surface, &intervals_u, &intervals_v);
        if !init_params_from_intervals(&intervals_u, self.range_u, is_split, &mut self.u_params)
            || !init_params_from_intervals(&intervals_v, self.range_v, is_split, &mut self.v_params)
        {
            return Ok(false);
        }
        // grabParamsOfEdges: of the edges inside.
        for &(e, _) in face.wires.iter().flat_map(|w| &w.edges) {
            for side in edges[e].pcurves.iter().filter(|p| p.face_idx == face_idx && p.is_internal()) {
                for p in &side.points {
                    self.u_params.add(p.x());
                    self.v_params.add(p.y());
                }
            }
        }
        Ok(true)
    }

    /// computeGrainAndFilterParameters
    fn grain_and_filter(&self, source: &RealMap, tol2d: f64, range_diff: f64, delta: f64, params: &Parameters) -> Vec<f64> {
        let mut min_diff = precision::p_confusion();
        if delta < 1.0 {
            min_diff /= delta;
        }
        let min_size2d = self.surface.u_resolution(params.min_size).max(self.surface.v_resolution(params.min_size));
        min_diff = min_size2d.max(min_diff);
        let diff_max_lim = 0.1 * range_diff;
        let diff_min_lim = (0.005 * range_diff).max(2.0 * tol2d);
        filter_parameters(source.values(), min_diff, min_size2d.max(diff_max_lim.min(diff_min_lim)))
    }

    /// BRepMesh_NURBSRangeSplitter::GenerateSurfaceNodes: a grid of the parameters where the surface changes, with more
    /// lines where it is curved and less where it is not.
    fn gen_nurbs_nodes(
        &mut self,
        face: &FaceData,
        face_idx: usize,
        edges: &[EdgeData],
        params: &Parameters,
    ) -> Result<Vec<Pnt2d>> {
        if !self.init_parameters(face, face_idx, edges)? {
            return Ok(Vec::new());
        }
        let surface = self.surface.geom_surface().ok_or(Error::Failure("the face has no surface"))?;
        let (range_u, range_v, deflection) = (self.range_u, self.range_v, self.face_deflection);
        let mut params_u =
            self.grain_and_filter(&self.u_params, self.surface.u_resolution(deflection), range_u.1 - range_u.0, self.delta.0, params);
        let mut params_v =
            self.grain_and_filter(&self.v_params, self.surface.v_resolution(deflection), range_v.1 - range_v.0, self.delta.1, params);
        // Check the lines in between.
        let (mut fixed_u, mut fixed_v) = (RealSet::default(), RealSet::default());
        let remove_u = AnalyticalFilter {
            surface,
            is_iso_u: false,
            sq_deflection: deflection * deflection,
            parameters: params,
            params_fixed: &mut fixed_v,
            control_params_fixed: &mut fixed_u,
        }
        .control_parameters_to_remove(&params_v, &mut params_u)?;
        let remove_v = AnalyticalFilter {
            surface,
            is_iso_u: true,
            sq_deflection: deflection * deflection,
            parameters: params,
            params_fixed: &mut fixed_u,
            control_params_fixed: &mut fixed_v,
        }
        .control_parameters_to_remove(&params_u, &mut params_v)?;
        let stays = |remove: &RealSet, fixed: &RealSet, t: f64| !remove.contains(&bits(t)) || fixed.contains(&bits(t));
        params_u.retain(|&t| stays(&remove_u, &fixed_u, t));
        params_v.retain(|&t| stays(&remove_v, &fixed_v, t));
        check_nodes(params_u.len(), params_v.len())?;
        Ok(params_u.iter().flat_map(|&u| params_v.iter().map(move |&v| Pnt2d::new(u, v))).collect())
    }
}

const CONTINUITY: GeomAbsShape = GeomAbsShape::CN;

/// Other than OCCT (DEPARTURES.md), which goes on until the memory is full: a grid has no more nodes than this. One damaged
/// number in the outline of a face makes it that large.
const MAX_NODES: usize = 10_000_000;

fn check_nodes(nb_u: usize, nb_v: usize) -> Result<()> {
    if nb_u.saturating_mul(nb_v) > MAX_NODES {
        return Err(Error::Failure("a face with more than ten million nodes"));
    }
    Ok(())
}

/// The numbers from `first` on by `step`, as far as they are less than `end`.
fn grid_lines(first: f64, step: f64, end: f64) -> Result<Vec<f64>> {
    let mut lines = Vec::new();
    let mut at = first;
    while at < end {
        occt_parallel::tick();
        lines.push(at);
        check_nodes(lines.len(), 1)?;
        at += step;
    }
    Ok(lines)
}

/// toSplitIntervals: whether the surface has no normal somewhere between its intervals.
fn to_split_intervals(surface: &HSurface, intervals_u: &[f64], intervals_v: &[f64]) -> bool {
    let finite = |v: &&f64| !precision::is_infinite(**v);
    intervals_u.iter().filter(finite).any(|&u| {
        intervals_v.iter().filter(finite).any(|&v| norm_estim(surface, &Pnt2d::new(u, v), precision::confusion()).0 != 0)
    })
}

/// initParamsFromIntervals: the bounds of the intervals, and with `is_split` their middles, that lie in the range.
fn init_params_from_intervals(intervals: &[f64], range: (f64, f64), is_split: bool, params: &mut RealMap) -> bool {
    let mut is_added = false;
    let mut add = |t: f64| {
        if !(t < range.0 || t > range.1) {
            params.add(t);
            is_added = true;
        }
    };
    for (i, &start) in intervals.iter().enumerate() {
        add(start);
        if let Some(&next) = intervals.get(i + 1).filter(|_| is_split) {
            add((start + next) / 2.0);
        }
    }
    is_added
}

/// filterParameters: none nearer to the one before than `min_dist`, and as few as go without steps over `filter_dist`.
fn filter_parameters(source: &[f64], min_dist: f64, filter_dist: f64) -> Vec<f64> {
    let mut params = source.to_vec();
    params.sort_by(f64::total_cmp);
    let mut len = 0;
    for i in 0..params.len() {
        if len == 0 || params[i] - params[len - 1] > min_dist {
            params[len] = params[i];
            len += 1;
        }
    }
    params.truncate(len);
    let (Some(&first), Some(&last)) = (params.first(), params.last()) else { return params };
    let mut result = vec![first];
    let mut last_added = first;
    let mut candidate = None;
    let mut i = 1;
    while i + 1 < params.len() {
        occt_parallel::tick();
        if params[i] - last_added > filter_dist {
            // The last one that was near enough, and then this one again.
            last_added = candidate.take().unwrap_or_else(|| {
                i += 1;
                params[i - 1]
            });
            result.push(last_added);
        } else {
            candidate = Some(params[i]);
            i += 1;
        }
    }
    result.push(last);
    result
}

/// Which lines along one direction (control parameters) the lines along the other one can do without.
struct AnalyticalFilter<'a> {
    surface: &'a HSurface,
    is_iso_u: bool,
    sq_deflection: f64,
    parameters: &'a Parameters,
    /// Those that must stay.
    params_fixed: &'a mut RealSet,
    control_params_fixed: &'a mut RealSet,
}

/// A point on a line, with the parameter and the first derivative there.
#[derive(Clone, Copy)]
struct Control {
    param: f64,
    point: Pnt,
    vec: Vec3,
}

impl AnalyticalFilter<'_> {
    /// GetControlParametersToRemove: adds control parameters where the lines are curved.
    fn control_parameters_to_remove(&mut self, params: &[f64], control_params: &mut Vec<f64>) -> Result<RealSet> {
        let mut to_remove = RealSet::default();
        let inner = if self.is_iso_u { 0..params.len() } else { 1..params.len().saturating_sub(1) };
        for &param in params.get(inner).unwrap_or(&[]) {
            let iso = iso_curve(self.surface, self.is_iso_u, param)?;
            let iso = GeomAdaptorCurve::new(&Arc::new(iso))?;
            let first = *control_params.first().ok_or(Error::OutOfRange("NCollection_Sequence::Value"))?;
            let mut prev = control(&iso, first)?;
            let mut i = 1;
            while i < control_params.len() {
                occt_parallel::tick();
                i += self.check_control_point(&iso, param, &mut prev, i, control_params, &mut to_remove)?;
            }
        }
        Ok(to_remove)
    }
    /// checkControlPointAndMoveOn: gives how many control parameters are done with.
    fn check_control_point(
        &mut self,
        iso: &GeomAdaptorCurve,
        param: f64,
        prev: &mut Control,
        index: usize,
        control_params: &mut Vec<f64>,
        to_remove: &mut RealSet,
    ) -> Result<usize> {
        let mut curr = control(iso, control_params[index])?;
        let mid_param = 0.5 * (prev.param + curr.param);
        let sq_dist = square_deflection_of_segment(&prev.point, &curr.point, &iso.d0(mid_param)?);
        let mut angle = 0.0;
        if prev.vec.square_magnitude() > precision::square_confusion() && curr.vec.square_magnitude() > precision::square_confusion() {
            angle = prev.vec.angle(&curr.vec)?;
        }
        let angle_interior = self.parameters.angle_interior;
        if (sq_dist > self.sq_deflection || angle > angle_interior)
            && sq_dist > self.parameters.min_size * self.parameters.min_size
        {
            control_params.insert(index, mid_param);
            // (Lines are looked at one by one: far fewer than there can be nodes.)
            check_nodes(control_params.len(), 100)?;
            return Ok(0);
        }
        // Three parameters have to stay, such that at least one is inside of the surface: a triangle must not leave one that
        // is much curved, like a spring.
        let mut move_steps = 1;
        if (sq_dist < self.sq_deflection || angle < angle_interior) && control_params.len() > 3 && index + 1 < control_params.len() {
            // checkParameterForDeflectionAndUpdateCache: does the next one do without this one?
            let next = control(iso, control_params[index + 1])?;
            let mid = iso.d0(0.5 * (prev.param + next.param))?;
            if square_deflection_of_segment(&prev.point, &next.point, &mid) < self.sq_deflection {
                if prev.vec.square_magnitude() < gp::resolution()
                    || next.vec.square_magnitude() < gp::resolution()
                    || prev.vec.angle(&next.vec)? < angle_interior
                {
                    to_remove.insert(bits(curr.param));
                    curr = next;
                    move_steps += 1;
                } else {
                    // A place of the surface that needs it.
                    self.params_fixed.insert(bits(param));
                    self.control_params_fixed.insert(bits(curr.param));
                }
            }
        }
        *prev = curr;
        Ok(move_steps)
    }
}

fn control(iso: &GeomAdaptorCurve, param: f64) -> Result<Control> {
    let d = iso.d1(param)?;
    Ok(Control { param, point: d.p, vec: d.d1 })
}
