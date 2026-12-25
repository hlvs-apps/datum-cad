// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepFill_LocationLaw` and its heirs: a `GeomFill_LocationLaw` for every edge of a path
//! (`BRepFill_Edge3DLaw`, `_EdgeOnSurfLaw`, `_DraftLaw`, `_ACRLaw`).

use std::sync::Arc;

use occt_brepadaptor::{BRepAdaptorSurface, Curve2dAdaptor, CurveAdaptor, CurveOnSurface};
use occt_brepbuilder2::gcpnts::abscissa::AbscissaPoint;
use occt_brepbuilder2::modifier::api::Transform;
use occt_geom::geom2d::{Curve2d, GeomCurve2d, TrimmedCurve2d};
use occt_geom::{Curve, Geom2dAdaptorCurve, GeomAdaptorCurve, GeomCurve, HCurve, TrimmedCurve};
use occt_geomfill::location::{CurveAndTrihedron, LocationDraft, LocationGuide, LocationLaw as GeomLocationLaw};
use occt_geomfill::trihedron::{Darboux, PipeError};
use occt_gp::{Ax1, Dir, Mat, Pnt, Pnt2d, Vec2d, Vec3, XY, XYZ};
use occt_topo::brep::tool;
use occt_topo::top_abs::{Orientation, ShapeEnum};
use occt_topo::top_exp::{self, Explorer};
use occt_topo::topods::{Builder, Edge, Shape, Vertex, Wire};

use crate::helpers::{point, trsf_from_mat_vec, vertex_tolerance, wire_edges};
use crate::{Error, Result};

/// The largest sum of absolute values in a row.
fn mat_norm(m: &Mat) -> f64 {
    m.m.iter().map(|r| r[0].abs() + r[1].abs() + r[2].abs()).fold(0.0, |a, b| if b > a { b } else { a })
}

/// The transformation `T` with `T * M2 = M1`.
fn to_g0(m1: &Mat, m2: &Mat) -> Mat {
    m2.inverted().multiplied(m1)
}

/// The curve of an edge as the path runs, and its range.
fn oriented_curve(e: &Edge) -> Result<GeomAdaptorCurve> {
    let (c, mut first, mut last) = tool::curve_transformed(e)?;
    let mut c: HCurve = c.ok_or(Error::NullObject("BRepFill_LocationLaw: an edge without a curve"))?;
    if e.orientation() == Orientation::Reversed {
        let mut cbis = TrimmedCurve::with_defaults(c, first, last)?;
        cbis.reverse();
        first = cbis.first_parameter();
        last = cbis.last_parameter();
        c = Arc::new(Curve::Trimmed(cbis));
    }
    Ok(GeomAdaptorCurve::with_bounds(&c, first, last)?)
}

/// Port of `BRepFill_LocationLaw`.
pub struct LocationLaw {
    my_path: Wire,
    my_tol: f64,
    my_laws: Vec<Box<dyn GeomLocationLaw>>,
    my_length: Vec<f64>,
    my_edges: Vec<Edge>,
    my_disc: Option<Vec<usize>>,
}

impl LocationLaw {
    fn init(path: &Wire) -> Result<Self> {
        let my_edges: Vec<Edge> = wire_edges(path)?.into_iter().filter(|e| !tool::degenerated(e)).collect();
        if my_edges.is_empty() {
            return Err(Error::Construction("BRepFill_LocationLaw: a path without edges"));
        }
        let mut my_length = vec![-1.0; my_edges.len() + 1];
        my_length[0] = 0.0;
        Ok(Self { my_path: path.clone(), my_tol: 1.0e-4, my_laws: Vec::new(), my_length, my_edges, my_disc: None })
    }

    /// `BRepFill_Edge3DLaw(Path, Law)`: a copy of `law` for every edge.
    pub fn edge_3d_law(path: &Wire, law: &dyn GeomLocationLaw) -> Result<Self> {
        let mut slf = Self::init(path)?;
        for e in &slf.my_edges {
            let mut l = law.copy_box()?;
            l.set_curve(&CurveAdaptor::Geom(oriented_curve(e)?))?;
            slf.my_laws.push(l);
        }
        Ok(slf)
    }

    /// `BRepFill_EdgeOnSurfLaw(Path, Surf)`: none when an edge has no 2D curve on a face of `surf`.
    pub fn edge_on_surf_law(path: &Wire, surf: &Shape) -> Result<Option<Self>> {
        let mut slf = Self::init(path)?;
        let law = CurveAndTrihedron::new(Box::new(Darboux::new()));
        for e in &slf.my_edges {
            let mut found = None;
            let mut exp = Explorer::new(surf, ShapeEnum::Face, ShapeEnum::Shape);
            while exp.more() && found.is_none() {
                let f = occt_topo::topods::face(exp.current())?;
                if let (Some(c), first, last, _) = tool::curve_on_surface(e, &f) {
                    found = Some((c, first, last, BRepAdaptorSurface::new(&f, true)?.to_surface()));
                }
                exp.next();
            }
            let Some((mut c, mut first, mut last, s)) = found else { return Ok(None) };
            if e.orientation() == Orientation::Reversed {
                let mut cbis = TrimmedCurve2d::new(c, first, last, true, true)?;
                cbis.reverse();
                first = cbis.first_parameter();
                last = cbis.last_parameter();
                c = Arc::new(Curve2d::Trimmed(cbis));
            }
            let ac2d = Curve2dAdaptor::Geom(Geom2dAdaptorCurve::with_bounds(&c, first, last)?);
            let mut l = law.copy_box()?;
            l.set_curve(&CurveOnSurface::new(ac2d, s)?.into())?;
            slf.my_laws.push(l);
        }
        Ok(Some(slf))
    }

    /// `BRepFill_DraftLaw(Path, Law)`.
    pub fn draft_law(path: &Wire, law: &LocationDraft) -> Result<Self> {
        Self::edge_3d_law(path, law)
    }

    /// `BRepFill_ACRLaw(Path, Law)`: every edge knows its share of the path's length, for the guide.
    pub fn acr_law(path: &Wire, law: &mut LocationGuide) -> Result<Self> {
        let mut slf = Self::init(path)?;
        let orig = crate::brep_fill::compute_acr(path)?;
        for (i, e) in slf.my_edges.iter().enumerate() {
            let t1 = if i == 0 { 0.0 } else { orig[i] };
            law.set_origine(t1, orig[i + 1]);
            let mut l = law.copy_box()?;
            l.set_curve(&CurveAdaptor::Geom(oriented_curve(e)?))?;
            slf.my_laws.push(l);
        }
        Ok(slf)
    }

    /// Port of `BRepFill_DraftLaw::CleanLaw`.
    pub fn clean_law(&mut self, tol_angular: f64) -> Result<()> {
        let (_first, mut last) = self.my_laws[0].get_domain();
        for ipath in 1..self.my_laws.len() {
            let Some((m1, _)) = self.my_laws[ipath - 1].d0(last)? else {
                continue;
            };
            let (first, next_last) = self.my_laws[ipath].get_domain();
            last = next_last;
            let Some((m2, _)) = self.my_laws[ipath].d0(first)? else {
                continue;
            };
            let n1 = Vec3(m1.column(1)?);
            let n2 = Vec3(m2.column(1)?);
            if n1.is_parallel(&n2, tol_angular)? {
                let trsf = to_g0(&m1, &m2);
                self.my_laws[ipath].set_trsf(&trsf);
            }
        }
        Ok(())
    }

    pub fn get_status(&self) -> PipeError {
        let mut status = PipeError::PipeOk;
        for law in &self.my_laws {
            if status != PipeError::PipeOk {
                break;
            }
            status = law.error_status();
        }
        status
    }

    /// Port of `BRepFill_LocationLaw::TransformInCompatibleLaw`.
    pub fn transform_in_compatible_law(&mut self, tol_angular: f64) -> Result<()> {
        let oz = XYZ::new(0.0, 0.0, 1.0);
        let (_first, mut last) = self.my_laws[0].get_domain();
        for ipath in 1..self.my_laws.len() {
            let Some((m1, _)) = self.my_laws[ipath - 1].d0(last)? else {
                continue;
            };
            let (first, next_last) = self.my_laws[ipath].get_domain();
            last = next_last;
            let Some((m2, _)) = self.my_laws[ipath].d0(first)? else {
                continue;
            };
            let t1 = Vec3(m1.column(3)?);
            let t2 = Vec3(m2.column(3)?);
            let n1 = Vec3(m1.column(1)?);
            let mut n2 = Vec3(m2.column(1)?);
            let trsf = if t1.is_parallel(&t2, tol_angular)? && !t1.is_opposite(&t2, tol_angular)? {
                to_g0(&m1, &m2)
            } else {
                let mut cross = t1;
                cross.cross(&t2);
                let alpha = t2.angle_with_ref(&t1, &cross)?;
                let axe = Ax1::new(Pnt::new(0.0, 0.0, 0.0), Dir::from_xyz(cross.xyz())?);
                n2.rotate(&axe, alpha);
                let angle = n2.angle_with_ref(&n1, &t1)?;
                let mut r = Mat::default();
                let _ = r.set_rotation(oz, angle);
                r
            };
            self.my_laws[ipath].set_trsf(&trsf);
        }
        Ok(())
    }

    /// Port of `BRepFill_LocationLaw::TransformInG0Law`.
    pub fn transform_in_g0_law(&mut self) -> Result<()> {
        let (_first, mut last) = self.my_laws[0].get_domain();
        for ipath in 1..self.my_laws.len() {
            let Some((m1, _)) = self.my_laws[ipath - 1].d0(last)? else {
                continue;
            };
            let (first, next_last) = self.my_laws[ipath].get_domain();
            last = next_last;
            let Some((m2, _)) = self.my_laws[ipath].d0(first)? else {
                continue;
            };
            let aux = to_g0(&m1, &m2);
            self.my_laws[ipath].set_trsf(&aux);
        }
        if self.my_path.closed() {
            let n = self.my_laws.len();
            let _ = self.my_laws[n - 1].d0(last)?;
            let (first, _) = self.my_laws[0].get_domain();
            let _ = self.my_laws[0].d0(first)?;
        }
        Ok(())
    }

    /// Port of `BRepFill_LocationLaw::DeleteTransform`.
    pub fn delete_transform(&mut self) {
        let mut id = Mat::default();
        id.set_identity();
        for law in &mut self.my_laws {
            law.set_trsf(&id);
        }
        self.my_disc = None;
    }

    /// Port of `BRepFill_LocationLaw::NbHoles`.
    pub fn nb_holes(&mut self, tol: f64) -> Result<usize> {
        if self.my_disc.is_none() {
            let mut seq = Vec::new();
            let n = self.my_laws.len();
            for ii in 2..=(n + 1) {
                if self.is_g1(ii - 1, tol, 1.0e-12)? == -1 {
                    seq.push(ii);
                }
            }
            if !seq.is_empty() {
                self.my_disc = Some(seq);
            }
        }
        Ok(self.my_disc.as_ref().map_or(0, Vec::len))
    }

    /// Port of `BRepFill_LocationLaw::Holes`.
    pub fn holes(&self) -> &[usize] {
        self.my_disc.as_deref().unwrap_or(&[])
    }

    pub fn nb_law(&self) -> usize {
        self.my_laws.len()
    }

    /// 1-based access matching OCCT `Law(Index)`.
    pub fn law(&self, index: usize) -> Result<&dyn GeomLocationLaw> {
        if index == 0 || index > self.my_laws.len() {
            return Err(Error::OutOfRange("BRepFill_LocationLaw::Law"));
        }
        Ok(self.my_laws[index - 1].as_ref())
    }

    /// 1-based mutable access.
    pub fn law_mut(&mut self, index: usize) -> Result<&mut Box<dyn GeomLocationLaw>> {
        if index == 0 || index > self.my_laws.len() {
            return Err(Error::OutOfRange("BRepFill_LocationLaw::Law"));
        }
        Ok(&mut self.my_laws[index - 1])
    }

    pub fn wire(&self) -> &Wire {
        &self.my_path
    }

    /// 1-based access matching OCCT `Edge(Index)`.
    pub fn edge(&self, index: usize) -> Result<&Edge> {
        if index == 0 || index > self.my_edges.len() {
            return Err(Error::OutOfRange("BRepFill_LocationLaw::Edge"));
        }
        Ok(&self.my_edges[index - 1])
    }

    /// 1-based access matching OCCT `Vertex(Index)` for `Index` in `[1, NbLaw()+1]`.
    pub fn vertex(&self, index: usize) -> Vertex {
        let n = self.my_edges.len();
        if index >= 1 && index <= n {
            let e = &self.my_edges[index - 1];
            if e.orientation() == Orientation::Reversed {
                top_exp::last_vertex(e, false)
            } else {
                top_exp::first_vertex(e, false)
            }
        } else if index == n + 1 && n > 0 {
            let e = &self.my_edges[n - 1];
            if e.orientation() == Orientation::Reversed {
                top_exp::first_vertex(e, false)
            } else {
                top_exp::last_vertex(e, false)
            }
        } else {
            Vertex::default()
        }
    }

    /// Port of `BRepFill_LocationLaw::PerformVertex`.
    pub fn perform_vertex(
        &mut self,
        index: usize,
        input: &Vertex,
        tol_min: f64,
        i_loc: i32,
    ) -> Result<Vertex> {
        let b = Builder;
        let n = self.my_laws.len();
        let mut is_bary = i_loc == 0;
        let mut m1 = Mat::default();
        let mut v1 = Vec3(XYZ::new(0.0, 0.0, 0.0));
        let mut m2 = Mat::default();
        let mut v2 = Vec3(XYZ::new(0.0, 0.0, 0.0));

        if index > 0 && index < n {
            if i_loc <= 0 {
                let (_, last) = self.my_laws[index - 1].get_domain();
                if let Some((mm, vv)) = self.my_laws[index - 1].d0(last)? {
                    m1 = mm;
                    v1 = vv;
                }
            }
            if i_loc >= 0 {
                let (first, _) = self.my_laws[index].get_domain();
                if let Some((mm, vv)) = self.my_laws[index].d0(first)? {
                    if i_loc == 0 {
                        m2 = mm;
                        v2 = vv;
                    } else {
                        m1 = mm;
                        v1 = vv;
                    }
                }
            }
        }

        if index == 0 || index == n {
            if !self.my_path.closed() || self.is_g1(index, tol_min, 1.0e-4)? != 1 {
                is_bary = false;
                if index == 0 {
                    let (first, _) = self.my_laws[0].get_domain();
                    if let Some((mm, vv)) = self.my_laws[0].d0(first)? {
                        m1 = mm;
                        v1 = vv;
                    }
                } else {
                    let (_, last) = self.my_laws[n - 1].get_domain();
                    if let Some((mm, vv)) = self.my_laws[n - 1].d0(last)? {
                        m1 = mm;
                        v1 = vv;
                    }
                }
            } else {
                if i_loc <= 0 {
                    let (_, last) = self.my_laws[n - 1].get_domain();
                    if let Some((mm, vv)) = self.my_laws[n - 1].d0(last)? {
                        m1 = mm;
                        v1 = vv;
                    }
                }
                if i_loc >= 0 {
                    let (first, _) = self.my_laws[0].get_domain();
                    if let Some((mm, vv)) = self.my_laws[0].d0(first)? {
                        if i_loc == 0 {
                            m2 = mm;
                            v2 = vv;
                        } else {
                            m1 = mm;
                            v1 = vv;
                        }
                    }
                }
            }
        }

        let p = point(input)?;
        if is_bary {
            let mut p1 = p.xyz();
            let mut p2 = p.xyz();
            p1.multiply_mat(&m1);
            p1 += v1.xyz();
            p2.multiply_mat(&m2);
            p2 += v2.xyz();
            let out_xyz = p1.multiplied(0.5) + p2.multiplied(0.5);
            p1.subtract(p2);
            let tol = p1.modulus() / 2.0 + tol_min;
            Ok(b.make_vertex(&Pnt(out_xyz), tol))
        } else {
            let mut out_xyz = p.xyz();
            out_xyz.multiply_mat(&m1);
            out_xyz += v1.xyz();
            Ok(b.make_vertex(&Pnt(out_xyz), tol_min))
        }
    }

    /// Port of `BRepFill_LocationLaw::CurvilinearBounds` (1-based `index`).
    pub fn curvilinear_bounds(&mut self, index: usize) -> Result<(f64, f64)> {
        if index == 0 || index > self.my_edges.len() {
            return Err(Error::OutOfRange("BRepFill_LocationLaw::CurvilinearBounds"));
        }
        let mut first = self.my_length[index - 1];
        let mut last = self.my_length[index];
        if last < 0.0 {
            let mut length = 0.0_f64;
            for ii in 0..self.my_edges.len() {
                let c = self.my_laws[ii]
                    .get_curve()
                    .ok_or(Error::NullObject("LocationLaw: null curve"))?;
                length += AbscissaPoint::length_all(c, Some(self.my_tol))?;
                self.my_length[ii + 1] = length;
            }
            first = self.my_length[index - 1];
            last = self.my_length[index];
        }
        Ok((first, last))
    }

    /// Port of `BRepFill_LocationLaw::IsClosed`.
    pub fn is_closed(&self) -> bool {
        if self.my_path.closed() {
            return true;
        }
        let (v1, v2) = top_exp::wire_vertices(&self.my_path);
        v1.is_same(v2.as_shape())
    }

    /// Port of `BRepFill_LocationLaw::IsG1`.
    pub fn is_g1(
        &mut self,
        index: usize,
        spatial_tolerance: f64,
        angular_tolerance: f64,
    ) -> Result<i32> {
        let eps_nul = 1.0e-12_f64;
        let n = self.my_laws.len();
        let mut bid1 = [Pnt2d::new(0.0, 0.0)];
        let mut bid2 = [Vec2d(XY::new(0.0, 0.0))];

        let (m1, v1, dm1, dv1, m2, v2, dm2, dv2, ok_d1, e) = if index > 0 && index < n {
            let (_, last) = self.my_laws[index - 1].get_domain();
            let d1_a = self.my_laws[index - 1]
                .d1(last, &mut bid1, &mut bid2)
                .ok()
                .flatten();
            let (m1, v1, mut dm1, mut dv1, mut ok) = if let Some((m, v, dm, dv)) = d1_a {
                (m, v, dm, dv, true)
            } else {
                let (m, v) = self.my_laws[index - 1]
                    .d0(last)?
                    .ok_or(Error::Failure("LocationLaw::IsG1 d0 failed"))?;
                (m, v, Mat::default(), Vec3(XYZ::new(0.0, 0.0, 0.0)), false)
            };
            let (first, _) = self.my_laws[index].get_domain();
            let (m2, v2, dm2, dv2) = if ok {
                if let Some((m, v, dm, dv)) = self.my_laws[index]
                    .d1(first, &mut bid1, &mut bid2)
                    .ok()
                    .flatten()
                {
                    (m, v, dm, dv)
                } else {
                    ok = false;
                    let (m, v) = self.my_laws[index]
                        .d0(first)?
                        .ok_or(Error::Failure("LocationLaw::IsG1 d0 failed"))?;
                    dm1 = Mat::default();
                    dv1 = Vec3(XYZ::new(0.0, 0.0, 0.0));
                    (m, v, Mat::default(), Vec3(XYZ::new(0.0, 0.0, 0.0)))
                }
            } else {
                let (m, v) = self.my_laws[index]
                    .d0(first)?
                    .ok_or(Error::Failure("LocationLaw::IsG1 d0 failed"))?;
                (m, v, Mat::default(), Vec3(XYZ::new(0.0, 0.0, 0.0)))
            };
            (m1, v1, dm1, dv1, m2, v2, dm2, dv2, ok, self.my_edges[index].clone())
        } else if index == 0 || index == n {
            if !self.my_path.closed() {
                return Ok(-1);
            }
            let (_, last) = self.my_laws[n - 1].get_domain();
            let d1_a = self.my_laws[n - 1]
                .d1(last, &mut bid1, &mut bid2)
                .ok()
                .flatten();
            let (m1, v1, dm1, dv1, ok) = if let Some((m, v, dm, dv)) = d1_a {
                (m, v, dm, dv, true)
            } else {
                let (m, v) = self.my_laws[n - 1]
                    .d0(last)?
                    .ok_or(Error::Failure("LocationLaw::IsG1 d0 failed"))?;
                (m, v, Mat::default(), Vec3(XYZ::new(0.0, 0.0, 0.0)), false)
            };
            let (first, _) = self.my_laws[0].get_domain();
            let (m2, v2, dm2, dv2) = if ok {
                if let Some((m, v, dm, dv)) = self.my_laws[0]
                    .d1(first, &mut bid1, &mut bid2)
                    .ok()
                    .flatten()
                {
                    (m, v, dm, dv)
                } else {
                    let (m, v) = self.my_laws[0]
                        .d0(first)?
                        .ok_or(Error::Failure("LocationLaw::IsG1 d0 failed"))?;
                    (m, v, Mat::default(), Vec3(XYZ::new(0.0, 0.0, 0.0)))
                }
            } else {
                let (m, v) = self.my_laws[0]
                    .d0(first)?
                    .ok_or(Error::Failure("LocationLaw::IsG1 d0 failed"))?;
                (m, v, Mat::default(), Vec3(XYZ::new(0.0, 0.0, 0.0)))
            };
            (m1, v1, dm1, dv1, m2, v2, dm2, dv2, ok, self.my_edges[0].clone())
        } else {
            return Err(Error::OutOfRange("BRepFill_LocationLaw::IsG1"));
        };

        let v = if e.orientation() == Orientation::Reversed {
            top_exp::last_vertex(&e, false)
        } else {
            top_exp::first_vertex(&e, false)
        };
        let tol_eps = spatial_tolerance + 2.0 * vertex_tolerance(&v)?;

        let mut is_g0 = true;
        let mut is_g1 = true;

        if v1.subtracted(&v2).magnitude() > tol_eps {
            is_g0 = false;
        }
        let mut dm_diff = m1;
        dm_diff.subtract(&m2);
        if mat_norm(&dm_diff) > spatial_tolerance {
            is_g0 = false;
        }
        if !is_g0 {
            return Ok(-1);
        }
        if !ok_d1 {
            return Ok(0);
        }

        if dv1.magnitude() > eps_nul
            && dv2.magnitude() > eps_nul
            && dv1.angle(&dv2)? > angular_tolerance
        {
            is_g1 = false;
        }

        let norm1 = mat_norm(&dm1);
        let norm2 = mat_norm(&dm2);
        if norm1 > eps_nul || norm2 > eps_nul {
            if norm1 > eps_nul && norm2 > eps_nul {
                let mut n1 = dm1;
                let mut n2 = dm2;
                n1.divide(norm1)?;
                n2.divide(norm2)?;
                n1.subtract(&n2);
                if mat_norm(&n1) > angular_tolerance {
                    is_g1 = false;
                }
            } else {
                is_g1 = false;
            }
        }

        Ok(if is_g1 { 1 } else { 0 })
    }

    /// Port of `BRepFill_LocationLaw::Parameter`.
    pub fn parameter(&mut self, abscissa: f64) -> Result<(usize, f64)> {
        let nb_e = self.my_edges.len();
        if self.my_length[nb_e] < 0.0 {
            self.curvilinear_bounds(nb_e)?;
        }
        let mut trouve = false;
        let mut iedge = 1usize;
        while iedge <= nb_e && !trouve {
            if self.my_length[iedge] >= abscissa {
                trouve = true;
            } else {
                iedge += 1;
            }
        }
        if trouve {
            let (f, l) = self.my_laws[iedge - 1].get_domain();
            let u = if abscissa == self.my_length[iedge] {
                l
            } else if abscissa == self.my_length[iedge - 1] {
                f
            } else {
                let c = self.my_laws[iedge - 1]
                    .get_curve()
                    .ok_or(Error::NullObject("LocationLaw: null curve"))?;
                let abs_c = AbscissaPoint::new_tol(
                    self.my_tol,
                    c,
                    abscissa - self.my_length[iedge - 1],
                    f,
                )?;
                abs_c.parameter()?
            };
            Ok((iedge, u))
        } else {
            Ok((0, 0.0))
        }
    }

    /// Port of `BRepFill_LocationLaw::D0(Abscissa, Section)`.
    pub fn d0_shape(&mut self, abscissa: f64, section: &Shape) -> Result<Shape> {
        let (ind, u) = self.parameter(abscissa)?;
        if ind != 0 {
            let Some((m, v)) = self.my_laws[ind - 1].d0(u)? else {
                return Ok(Shape::default());
            };
            let fila = trsf_from_mat_vec(&m, &v)?;
            let tr = Transform::new(section, &fila, true)?;
            Ok(tr.shape()?.clone())
        } else {
            Ok(Shape::default())
        }
    }

    /// Port of `BRepFill_LocationLaw::Abscissa(Index, Param)`.
    pub fn abscissa(&mut self, index: usize, param: f64) -> Result<f64> {
        let mut length = self.my_length[index - 1];
        if length < 0.0 {
            let (_, _) = self.curvilinear_bounds(index)?;
            length = self.my_length[index - 1];
        }
        let c = self.my_laws[index - 1]
            .get_curve()
            .ok_or(Error::NullObject("LocationLaw: null curve"))?;
        length += AbscissaPoint::length(c, c.first_parameter(), param, Some(self.my_tol))?;
        Ok(length)
    }
}
