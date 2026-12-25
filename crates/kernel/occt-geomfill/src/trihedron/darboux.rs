// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of `GeomFill_Darboux.cxx`.

use occt_brepadaptor::{Curve2dAdaptor, CurveAdaptor, SurfaceAdaptor};
use occt_geom::{CurveType, Shape};
use occt_gp::{Dir, Vec3};

use occt_geom::cslib::{dnnormal, dnnuv, normal_d1, normal_singular, NormalStatus, VecArray2};
use crate::trihedron::{d_deriv, f_deriv, TrihedronD0, TrihedronD1, TrihedronD2, TrihedronLaw};
use crate::{Error, Result};

const MAG_TOL: f64 = 1.0e-9;

fn normal_d0_surf(u: f64, v: f64, surf: &SurfaceAdaptor) -> Result<(Dir, usize, usize)> {
    let cont = surf.u_continuity()?.min(surf.v_continuity()?);
    let d1 = surf.d1(u, v)?;
    let (status, n) = normal_d1(&d1.d1u, &d1.d1v, MAG_TOL);
    if status == NormalStatus::Defined {
        return Ok((n.unwrap(), 0, 0));
    }
    if cont == Shape::C0 || cont == Shape::C1 {
        return Err(Error::Domain("GeomFill_Darboux: undefined normal"));
    }
    let max_order = 3usize;
    let mut der_nuv = VecArray2::new(max_order, max_order);
    let mut der_surf = VecArray2::new(max_order + 1, max_order + 1);
    for i in 1..=max_order + 1 {
        der_surf.set(i, 0, surf.dn(u, v, i as i32, 0)?);
    }
    for i in 0..=max_order + 1 {
        for j in 1..=max_order + 1 {
            der_surf.set(i, j, surf.dn(u, v, i as i32, j as i32)?);
        }
    }
    for i in 0..=max_order {
        for j in 0..=max_order {
            der_nuv.set(i, j, dnnuv(i, j, &der_surf, &der_surf));
        }
    }
    let (st, n, ou, ov) = normal_singular(
        max_order as i32,
        &der_nuv,
        MAG_TOL,
        u,
        v,
        surf.first_u_parameter(),
        surf.last_u_parameter(),
        surf.first_v_parameter(),
        surf.last_v_parameter(),
    );
    if st != NormalStatus::Defined {
        return Err(Error::Domain("GeomFill_Darboux: undefined singular normal"));
    }
    Ok((n.unwrap(), ou as usize, ov as usize))
}

fn normal_d1_surf(u: f64, v: f64, surf: &SurfaceAdaptor) -> Result<(Dir, Vec3, Vec3)> {
    let d2 = surf.d2(u, v)?;
    let (status, _) = normal_d1(&d2.d1u, &d2.d1v, MAG_TOL);
    let max_order = if status == NormalStatus::Defined { 0usize } else { 3usize };
    let mut der_nuv = VecArray2::new(max_order + 1, max_order + 1);
    let mut der_surf = VecArray2::new(max_order + 2, max_order + 2);
    der_surf.set(1, 0, d2.d1u);
    der_surf.set(0, 1, d2.d1v);
    der_surf.set(1, 1, d2.d2uv);
    der_surf.set(2, 0, d2.d2u);
    der_surf.set(0, 2, d2.d2v);
    for i in 0..=max_order + 1 {
        for j in i..=max_order + 2 {
            if i + j > 2 {
                der_surf.set(i, j, surf.dn(u, v, i as i32, j as i32)?);
                if i != j {
                    der_surf.set(j, i, surf.dn(u, v, j as i32, i as i32)?);
                }
            }
        }
    }
    for i in 0..=max_order + 1 {
        for j in 0..=max_order + 1 {
            der_nuv.set(i, j, dnnuv(i, j, &der_surf, &der_surf));
        }
    }
    let (st, n, ou, ov) = normal_singular(
        max_order as i32,
        &der_nuv,
        MAG_TOL,
        u,
        v,
        surf.first_u_parameter(),
        surf.last_u_parameter(),
        surf.first_v_parameter(),
        surf.last_v_parameter(),
    );
    if st != NormalStatus::Defined {
        return Err(Error::Domain("GeomFill_Darboux: undefined normal D1"));
    }
    let d1u = dnnormal(1, 0, &der_nuv, ou as usize, ov as usize);
    let d1v = dnnormal(0, 1, &der_nuv, ou as usize, ov as usize);
    Ok((n.unwrap(), d1u, d1v))
}

fn normal_d2_surf(
    u: f64,
    v: f64,
    surf: &SurfaceAdaptor,
) -> Result<(Dir, Vec3, Vec3, Vec3, Vec3, Vec3)> {
    let d3 = surf.d3(u, v)?;
    let (status, _) = normal_d1(&d3.d1u, &d3.d1v, MAG_TOL);
    let max_order = if status == NormalStatus::Defined { 0usize } else { 3usize };
    let mut der_nuv = VecArray2::new(max_order + 2, max_order + 2);
    let mut der_surf = VecArray2::new(max_order + 3, max_order + 3);
    der_surf.set(1, 0, d3.d1u);
    der_surf.set(0, 1, d3.d1v);
    der_surf.set(1, 1, d3.d2uv);
    der_surf.set(2, 0, d3.d2u);
    der_surf.set(0, 2, d3.d2v);
    der_surf.set(3, 0, d3.d3u);
    der_surf.set(2, 1, d3.d3uuv);
    der_surf.set(1, 2, d3.d3uvv);
    der_surf.set(0, 3, d3.d3v);
    for i in 0..=max_order + 2 {
        for j in i..=max_order + 3 {
            if i + j > 3 {
                der_surf.set(i, j, surf.dn(u, v, i as i32, j as i32)?);
                if i != j {
                    der_surf.set(j, i, surf.dn(u, v, j as i32, i as i32)?);
                }
            }
        }
    }
    for i in 0..=max_order + 2 {
        for j in 0..=max_order + 2 {
            der_nuv.set(i, j, dnnuv(i, j, &der_surf, &der_surf));
        }
    }
    let (st, n, ou, ov) = normal_singular(
        max_order as i32,
        &der_nuv,
        MAG_TOL,
        u,
        v,
        surf.first_u_parameter(),
        surf.last_u_parameter(),
        surf.first_v_parameter(),
        surf.last_v_parameter(),
    );
    if st != NormalStatus::Defined {
        return Err(Error::Domain("GeomFill_Darboux: undefined normal D2"));
    }
    let (ou, ov) = (ou as usize, ov as usize);
    Ok((
        n.unwrap(),
        dnnormal(1, 0, &der_nuv, ou, ov),
        dnnormal(0, 1, &der_nuv, ou, ov),
        dnnormal(2, 0, &der_nuv, ou, ov),
        dnnormal(0, 2, &der_nuv, ou, ov),
        dnnormal(1, 1, &der_nuv, ou, ov),
    ))
}

/// Port of `GeomFill_Darboux`: the path has to be a curve on a surface.
#[derive(Clone, Debug, Default)]
pub struct Darboux {
    my_curve: Option<CurveAdaptor>,
    my_trimmed: Option<CurveAdaptor>,
}

impl Darboux {
    pub fn new() -> Self {
        Self::default()
    }

    /// The path's 2D curve and its surface.
    fn parts(&self) -> Result<(&Curve2dAdaptor, &SurfaceAdaptor)> {
        match &self.my_trimmed {
            Some(CurveAdaptor::OnSurface(c)) => match (c.get_curve(), c.get_surface()) {
                (Some(c2), Some(s)) => Ok((c2, s)),
                _ => Err(Error::NullObject("GeomFill_Darboux")),
            },
            _ => Err(Error::Domain("GeomFill_Darboux: the path is no curve on a surface")),
        }
    }
}

impl TrihedronLaw for Darboux {
    fn set_curve(&mut self, c: &CurveAdaptor) -> Result<bool> {
        self.my_curve = Some(c.clone());
        self.my_trimmed = Some(c.clone());
        Ok(true)
    }

    fn copy_box(&self) -> Result<Box<dyn TrihedronLaw>> {
        let mut copy = Darboux::new();
        if let Some(c) = &self.my_curve {
            copy.set_curve(c)?;
        }
        Ok(Box::new(copy))
    }

    fn d0(&mut self, param: f64) -> Result<Option<TrihedronD0>> {
        let (curve2d, surface) = self.parts()?;
        let c = curve2d.d1(param)?;
        let (n_dir, _, _) = normal_d0_surf(c.p.x(), c.p.y(), surface)?;
        let binormal = Vec3::from_dir(&n_dir);
        let s = surface.d1(c.p.x(), c.p.y())?;
        let tangent = s.d1u.multiplied(c.d1.x()).added(&s.d1v.multiplied(c.d1.y())).normalized()?;
        let normal = binormal.crossed(&tangent);
        Ok(Some(TrihedronD0 { tangent, normal, binormal }))
    }

    fn d1(&mut self, param: f64) -> Result<Option<TrihedronD1>> {
        let (curve2d, surface) = self.parts()?;
        let c = curve2d.d2(param)?;
        let s = surface.d2(c.p.x(), c.p.y())?;
        let f = s.d1u.multiplied(c.d1.x()).added(&s.d1v.multiplied(c.d1.y()));
        let tangent = f.normalized()?;
        let df = s
            .d1u
            .multiplied(c.d2.x())
            .added(&s.d1v.multiplied(c.d2.y()))
            .added(&s.d2u.multiplied(c.d1.x()).multiplied(c.d1.x()))
            .added(&s.d2uv.multiplied(2.0).multiplied(c.d1.x()).multiplied(c.d1.y()))
            .added(&s.d2v.multiplied(c.d1.y()).multiplied(c.d1.y()));
        let dtangent = f_deriv(&f, &df);
        let (n_dir, d1u_n, d1v_n) = normal_d1_surf(c.p.x(), c.p.y(), surface)?;
        let binormal = Vec3::from_dir(&n_dir);
        let dbinormal = d1u_n.multiplied(c.d1.x()).added(&d1v_n.multiplied(c.d1.y()));
        let normal = binormal.crossed(&tangent);
        let dnormal = binormal.crossed(&dtangent).added(&dbinormal.crossed(&tangent));
        Ok(Some(TrihedronD1 { tangent, dtangent, normal, dnormal, binormal, dbinormal }))
    }

    fn d2(&mut self, param: f64) -> Result<Option<TrihedronD2>> {
        let (curve2d, surface) = self.parts()?;
        let c = curve2d.d3(param)?;
        let s = surface.d3(c.p.x(), c.p.y())?;
        let (dx, dy) = (c.d1.x(), c.d1.y());
        let (d2x, d2y) = (c.d2.x(), c.d2.y());
        let (d3x, d3y) = (c.d3.x(), c.d3.y());
        let f = s.d1u.multiplied(dx).added(&s.d1v.multiplied(dy));
        let tangent = f.normalized()?;
        let df = s
            .d1u
            .multiplied(d2x)
            .added(&s.d1v.multiplied(d2y))
            .added(&s.d2u.multiplied(dx).multiplied(dx))
            .added(&s.d2uv.multiplied(2.0).multiplied(dx).multiplied(dy))
            .added(&s.d2v.multiplied(dy).multiplied(dy));
        let d2f = s
            .d1u
            .multiplied(d3x)
            .added(&s.d1v.multiplied(d3y))
            .added(&s.d2u.multiplied(dx).added(&s.d2uv.multiplied(dy)).multiplied(d2x))
            .added(&s.d2uv.multiplied(dx).added(&s.d2v.multiplied(dy)).multiplied(d2y))
            .added(&s.d3u.multiplied(dx).added(&s.d3uuv.multiplied(dy)).multiplied(dx * dx))
            .added(&s.d3uvv.multiplied(dx).added(&s.d3v.multiplied(dy)).multiplied(dy * dy))
            .added(
                &s.d2u
                    .multiplied(dx * d2x)
                    .added(&s.d2v.multiplied(dy * d2y))
                    .added(&s.d3uuv.multiplied(dx).added(&s.d3uvv.multiplied(dy)).multiplied(dx * dy))
                    .added(&s.d2uv.multiplied(d2x * dy + dx * d2y))
                    .multiplied(2.0),
            );
        let dtangent = f_deriv(&f, &df);
        let d2tangent = d_deriv(&f, &df, &d2f);
        let (n_dir, d1u_n, d1v_n, d2u_n, d2v_n, d2uv_n) =
            normal_d2_surf(c.p.x(), c.p.y(), surface)?;
        let binormal = Vec3::from_dir(&n_dir);
        let dbinormal = d1u_n.multiplied(dx).added(&d1v_n.multiplied(dy));
        let d2binormal = d1u_n
            .multiplied(d2x)
            .added(&d1v_n.multiplied(d2y))
            .added(&d2u_n.multiplied(dx).multiplied(dx))
            .added(&d2uv_n.multiplied(2.0).multiplied(dx).multiplied(dy))
            .added(&d2v_n.multiplied(dy).multiplied(dy));
        let normal = binormal.crossed(&tangent);
        let dnormal = binormal.crossed(&dtangent).added(&dbinormal.crossed(&tangent));
        let d2normal = binormal
            .crossed(&d2tangent)
            .added(&dbinormal.crossed(&dtangent).multiplied(2.0))
            .added(&d2binormal.crossed(&tangent));
        Ok(Some(TrihedronD2 {
            tangent,
            dtangent,
            d2tangent,
            normal,
            dnormal,
            d2normal,
            binormal,
            dbinormal,
            d2binormal,
        }))
    }

    fn nb_intervals(&self, s: Shape) -> Result<i32> {
        Ok(self.my_curve.as_ref().ok_or(Error::NullObject("GeomFill_Darboux"))?.nb_intervals(s)?)
    }

    fn intervals(&self, t: &mut [f64], s: Shape) -> Result<()> {
        let iv = self.my_curve.as_ref().ok_or(Error::NullObject("GeomFill_Darboux"))?.intervals(s)?;
        t[..iv.len()].copy_from_slice(&iv);
        Ok(())
    }

    fn set_interval(&mut self, first: f64, last: f64) -> Result<()> {
        let c = self.my_curve.as_ref().ok_or(Error::NullObject("GeomFill_Darboux"))?;
        self.my_trimmed = Some(c.trim(first, last, 0.0)?);
        Ok(())
    }

    fn get_interval(&self) -> (f64, f64) {
        self.my_trimmed.as_ref().map_or((0.0, 0.0), |c| (c.first_parameter(), c.last_parameter()))
    }

    fn get_average_law(&mut self) -> Result<TrihedronD0> {
        const NUM: i32 = 20;
        let (first, last) = self.get_interval();
        let step = (last - first) / f64::from(NUM);
        let mut at = Vec3::new(0.0, 0.0, 0.0);
        let mut an = at;
        for i in 0..=NUM {
            let param = (first + f64::from(i) * step).min(last);
            if let Some(d) = self.d0(param)? {
                at += d.tangent;
                an += d.normal;
            }
        }
        at.divide(f64::from(NUM + 1));
        an.divide(f64::from(NUM + 1));
        let tangent = at.normalized()?;
        let binormal = tangent.crossed(&an).normalized()?;
        Ok(TrihedronD0 { tangent, normal: binormal.crossed(&tangent), binormal })
    }

    fn is_constant(&self) -> bool {
        self.my_curve.as_ref().is_some_and(|c| c.get_type() == CurveType::Line)
    }
}
