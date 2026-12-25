// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Plate_GtoCConstraint and Plate_FreeGtoCConstraint: a tangent plane (G1), a curvature (G2) or its change (G3) at a point
//! of the plate, as constraints on the derivatives.
//!
//! The constructors of OCCT repeat the same steps; here each step is one function.

use super::constraint::{LinearScalarConstraint, PinpointConstraint};
use crate::error::Result;
use occt_gp::{Ax1, Dir, Pnt, Trsf, XY, XYZ};
use occt_math::{Gauss, Matrix, Vector};

const NORMIN: f64 = 1.0e-10;
const COSMIN: f64 = 1.0e-2;

/// Plate_D1: the first derivatives.
#[derive(Clone, Copy, Debug)]
pub struct D1 {
    pub du: XYZ,
    pub dv: XYZ,
}

/// Plate_D2: the second derivatives.
#[derive(Clone, Copy, Debug)]
pub struct D2 {
    pub duu: XYZ,
    pub duv: XYZ,
    pub dvv: XYZ,
}

/// Plate_D3: the third derivatives.
#[derive(Clone, Copy, Debug)]
pub struct D3 {
    pub duuu: XYZ,
    pub duuv: XYZ,
    pub duvv: XYZ,
    pub dvvv: XYZ,
}

/// The unit normal, or None where the surface has none.
fn unit_normal(d1: &D1) -> Result<Option<XYZ>> {
    let mut n = d1.du.crossed(d1.dv);
    if n.modulus() < NORMIN {
        return Ok(None);
    }
    n.normalize()?;
    Ok(Some(n))
}

/// The change of parameters from the target surface T to the surface S that lies in its tangent plane.
struct Reparam {
    su: XYZ,
    sv: XYZ,
    gauss: Gauss,
    a: f64,
    b: f64,
    c: f64,
    d: f64,
}

impl Reparam {
    fn new(su: XYZ, sv: XYZ, d1t: &D1) -> Result<Option<Reparam>> {
        let mut mat = Matrix::new(0, 1, 0, 1);
        mat[(0, 0)] = su.dot(d1t.du);
        mat[(0, 1)] = su.dot(d1t.dv);
        mat[(1, 0)] = sv.dot(d1t.du);
        mat[(1, 1)] = sv.dot(d1t.dv);
        let gauss = Gauss::new(&mat, 1.0e-20)?;
        if !gauss.is_done() {
            return Ok(None);
        }
        let mut r = Reparam { su, sv, gauss, a: 0., b: 0., c: 0., d: 0. };
        (r.a, r.b) = r.solve(su.dot(su), su.dot(sv))?;
        (r.c, r.d) = r.solve(sv.dot(su), sv.dot(sv))?;
        Ok(Some(r))
    }

    fn solve(&self, v0: f64, v1: f64) -> Result<(f64, f64)> {
        let mut vec = Vector::new(0, 1);
        vec[0] = v0;
        vec[1] = v1;
        let mut sol = Vector::new(0, 1);
        self.gauss.solve(&vec, &mut sol)?;
        Ok((sol[0], sol[1]))
    }

    /// The second derivatives of the target in the parameters of S.
    fn second(&self, t: &D2) -> D2 {
        let Reparam { a, b, c, d, .. } = *self;
        D2 {
            duu: t.duu * (a * a) + t.duv * (2. * a * b) + t.dvv * (b * b),
            duv: t.duu * (a * c) + t.duv * (a * d + b * c) + t.dvv * (b * d),
            dvv: t.duu * (c * c) + t.duv * (2. * c * d) + t.dvv * (d * d),
        }
    }

    /// The third derivatives. `s2` are the second derivatives of the target from [`Reparam::second`], `got` those that the
    /// plate will have.
    fn third(&self, d2t: &D2, t: &D3, s2: &D2, got: &D2) -> Result<D3> {
        let Reparam { a, b, c, d, su, sv, .. } = *self;
        let coords = |x: XYZ| self.solve(x.dot(su), x.dot(sv));
        let (b0uu, b1uu) = coords(got.duu - s2.duu)?;
        let (b0uv, b1uv) = coords(got.duv - s2.duv)?;
        let (b0vv, b1vv) = coords(got.dvv - s2.dvv)?;
        let mut suuu = t.duuu * (a * a * a) + t.duuv * (3. * a * a * b) + t.duvv * (3. * a * b * b) + t.dvvv * (b * b * b);
        let mut suuv = t.duuu * (a * a * c)
            + t.duuv * (a * a * d + 2. * a * b * c)
            + t.duvv * (b * b * c + 2. * a * b * d)
            + t.dvvv * (b * b * d);
        let mut suvv = t.duuu * (a * c * c)
            + t.duuv * (b * c * c + 2. * a * c * d)
            + t.duvv * (a * d * d + 2. * b * c * d)
            + t.dvvv * (b * d * d);
        let mut svvv = t.duuu * (c * c * c) + t.duuv * (3. * c * c * d) + t.duvv * (3. * c * d * d) + t.dvvv * (d * d * d);
        let (a0u, a1u, a0v, a1v) = (a, b, c, d);
        suuu += d2t.duu * (3. * a0u * b0uu) + d2t.duv * (3. * (a0u * b1uu + a1u * b0uu)) + d2t.dvv * (3. * a1u * b1uu);
        suuv += d2t.duu * (2. * a0u * b0uv + a0v * b0uu)
            + d2t.duv * (2. * (a0u * b1uv + a1u * b0uv) + a0v * b1uu + a1v * b0uu)
            + d2t.dvv * (2. * a1u * b1uv + a1v * b1uu);
        suvv += d2t.duu * (a0u * b0vv + 2. * a0v * b0uv)
            + d2t.duv * (2. * (a0v * b1uv + a1v * b0uv) + a0u * b1vv + a1u * b0vv)
            + d2t.dvv * (2. * a1v * b1uv + a1u * b1vv);
        svvv += d2t.duu * (3. * a0v * b0vv) + d2t.duv * (3. * (a0v * b1vv + a1v * b0vv)) + d2t.dvv * (3. * a1v * b1vv);
        Ok(D3 { duuu: suuu, duuv: suuv, duvv: suvv, dvvv: svvv })
    }
}

/// The constraints that move S along `dir` until it has the normal `normale`, and its second derivatives there. `lift`
/// gives the movement along `dir` for a wanted change along the normal.
struct Along {
    dir: XYZ,
    normale: XYZ,
    invcos: f64,
}

impl Along {
    /// dir * -(normale * x) * invcos
    fn against(&self, x: XYZ) -> XYZ {
        self.dir * -(self.normale.dot(x)) * self.invcos
    }
    /// dir * (normale * x) * invcos
    fn towards(&self, x: XYZ) -> XYZ {
        self.dir * (self.normale.dot(x)) * self.invcos
    }
}

/// Plate_GtoCConstraint: pinpoint constraints on the derivatives. A constraint that has no solution is empty.
#[derive(Clone, Debug)]
pub struct GtoCConstraint {
    ppc: Vec<PinpointConstraint>,
    d1_surf_init: D1,
}

/// The derivatives of the initial surface S and of the target T.
pub type FromTo<T> = (T, T);

impl GtoCConstraint {
    /// G1: Plate_GtoCConstraint(point2d, D1S, D1T [, nP]). With `np` the movement lies in the plane across nP.
    pub fn g1(point2d: XY, d1: FromTo<D1>, np: Option<XYZ>) -> Result<Self> {
        Self::new(point2d, d1, None, None, np)
    }
    /// G1 and G2: Plate_GtoCConstraint(point2d, D1S, D1T, D2S, D2T [, nP]).
    pub fn g2(point2d: XY, d1: FromTo<D1>, d2: FromTo<D2>, np: Option<XYZ>) -> Result<Self> {
        Self::new(point2d, d1, Some(d2), None, np)
    }
    /// G1, G2 and G3: Plate_GtoCConstraint(point2d, D1S, D1T, D2S, D2T, D3S, D3T [, nP]). OCCT does not use nP here.
    pub fn g3(point2d: XY, d1: FromTo<D1>, d2: FromTo<D2>, d3: FromTo<D3>) -> Result<Self> {
        Self::new(point2d, d1, Some(d2), Some(d3), None)
    }

    fn new(p: XY, (d1s, d1t): FromTo<D1>, d2: Option<FromTo<D2>>, d3: Option<FromTo<D3>>, np: Option<XYZ>) -> Result<Self> {
        let mut res = GtoCConstraint { ppc: vec![], d1_surf_init: d1s };
        let Some(normale) = unit_normal(&d1t)? else { return Ok(res) };
        let Some(mut dir) = unit_normal(&d1s)? else { return Ok(res) };
        if let Some(np) = np {
            dir = dir - np * np.dot(dir);
            if dir.modulus() < NORMIN {
                return Ok(res);
            }
            dir.normalize()?;
        }
        let cos_normales = normale.dot(dir);
        if cos_normales.abs() < COSMIN {
            return Ok(res);
        }
        let along = Along { dir, normale, invcos: 1. / cos_normales };
        let (du, dv) = (along.against(d1s.du), along.against(d1s.dv));
        let mut add = |value: XYZ, iu: i32, iv: i32| res.ppc.push(PinpointConstraint::new(p, value, iu, iv));
        add(du, 1, 0);
        add(dv, 0, 1);
        let Some((d2s, d2t)) = d2 else { return Ok(res) };
        let Some(reparam) = Reparam::new(d1s.du + du, d1s.dv + dv, &d1t)? else { return Ok(res) };
        let s2 = reparam.second(&d2t);
        let duu = along.towards(s2.duu - d2s.duu);
        let duv = along.towards(s2.duv - d2s.duv);
        let dvv = along.towards(s2.dvv - d2s.dvv);
        add(duu, 2, 0);
        add(duv, 1, 1);
        add(dvv, 0, 2);
        let Some((d3s, d3t)) = d3 else { return Ok(res) };
        let got = D2 { duu: d2s.duu + duu, duv: d2s.duv + duv, dvv: d2s.dvv + dvv };
        let s3 = reparam.third(&d2t, &d3t, &s2, &got)?;
        add(along.towards(s3.duuu - d3s.duuu), 3, 0);
        add(along.towards(s3.duuv - d3s.duuv), 2, 1);
        add(along.towards(s3.duvv - d3s.duvv), 1, 2);
        add(along.towards(s3.dvvv - d3s.dvvv), 0, 3);
        Ok(res)
    }

    pub fn ppc(&self) -> &[PinpointConstraint] {
        &self.ppc
    }
    pub fn d1_surf_init(&self) -> &D1 {
        &self.d1_surf_init
    }
}

/// Plate_FreeGtoCConstraint: the same with conditions along the normal only, which leave the plate more room.
#[derive(Clone, Debug, Default)]
pub struct FreeGtoCConstraint {
    ppc: Vec<PinpointConstraint>,
    lsc: Vec<LinearScalarConstraint>,
}

impl FreeGtoCConstraint {
    /// G1: Plate_FreeGtoCConstraint(point2d, D1S, D1T, IncrementalLoad, orientation).
    pub fn g1(p: XY, (d1s, d1t): FromTo<D1>, incremental_load: f64, orientation: i32) -> Result<Self> {
        let mut res = Self::default();
        let Some(mut normale) = unit_normal(&d1t)? else { return Ok(res) };
        if incremental_load != 1. {
            let Some(n0) = unit_normal(&d1s)? else { return Ok(res) };
            let Some(rota) = Self::load_rotation(n0, normale, incremental_load, orientation)? else { return Ok(res) };
            rota.transforms(&mut normale);
        }
        res.first_order(p, &d1s, normale);
        Ok(res)
    }

    /// G1 and G2: Plate_FreeGtoCConstraint(point2d, D1S, D1T, D2S, D2T, IncrementalLoad, orientation).
    pub fn g2(p: XY, d1: FromTo<D1>, d2: FromTo<D2>, incremental_load: f64, orientation: i32) -> Result<Self> {
        Self::new(p, d1, d2, None, incremental_load, orientation)
    }

    /// G1, G2 and G3: Plate_FreeGtoCConstraint(point2d, D1S, D1T, D2S, D2T, D3S, D3T, IncrementalLoad, orientation).
    pub fn g3(p: XY, d1: FromTo<D1>, d2: FromTo<D2>, d3: FromTo<D3>, incremental_load: f64, orientation: i32) -> Result<Self> {
        Self::new(p, d1, d2, Some(d3), incremental_load, orientation)
    }

    /// The rotation from the target's normal back towards the normal of S, for a load between 0 and 1. None when the two
    /// are opposite. OCCT takes atan2(cosine, sine).
    fn load_rotation(n0: XYZ, normale: XYZ, incremental_load: f64, orientation: i32) -> Result<Option<Trsf>> {
        let mut n1 = normale;
        if orientation != 0 {
            n1.multiply(f64::from(orientation));
        }
        let mut c = n0.dot(n1);
        if orientation == 0 && c < 0. {
            c *= -1.;
            n1.multiply(-1.);
        }
        let s = n0.cross_magnitude(n1);
        if s < 1.0e-2 && c < 0. {
            return Ok(None);
        }
        let angle = f64::atan2(c, s);
        let mut d = n0.crossed(n1);
        d.normalize()?;
        let mut rota = Trsf::default();
        rota.set_rotation(&Ax1::new(Pnt::new(0., 0., 0.), Dir::from_xyz(d)?), angle * (incremental_load - 1.));
        Ok(Some(rota))
    }

    /// The first derivatives lie across `normale`.
    fn first_order(&mut self, p: XY, d1s: &D1, normale: XYZ) {
        let du = PinpointConstraint::new(p, d1s.du * (-1.), 1, 0);
        let dv = PinpointConstraint::new(p, d1s.dv * (-1.), 0, 1);
        self.lsc = vec![LinearScalarConstraint::single(du, normale), LinearScalarConstraint::single(dv, normale)];
    }

    fn new(
        p: XY,
        (d1s, d1t): FromTo<D1>,
        (d2s, d2t): FromTo<D2>,
        d3: Option<FromTo<D3>>,
        incremental_load: f64,
        orientation: i32,
    ) -> Result<Self> {
        let mut res = Self::default();
        let (mut d1t, mut d2t, mut d3) = (d1t, d2t, d3);
        let Some(mut normale) = unit_normal(&d1t)? else { return Ok(res) };
        let Some(normale_s) = unit_normal(&d1s)? else {
            if incremental_load == 1. {
                res.first_order(p, &d1s, normale);
            }
            return Ok(res);
        };
        if incremental_load != 1. {
            let Some(rota) = Self::load_rotation(normale_s, normale, incremental_load, orientation)? else { return Ok(res) };
            let turned = [&mut normale, &mut d1t.du, &mut d1t.dv, &mut d2t.duu, &mut d2t.duv, &mut d2t.dvv];
            turned.into_iter().for_each(|x| rota.transforms(x));
            if let Some((_, t)) = &mut d3 {
                [&mut t.duuu, &mut t.duuv, &mut t.duvv, &mut t.dvvv].into_iter().for_each(|x| rota.transforms(x));
            }
        }
        let cos_normales = normale.dot(normale_s);
        if cos_normales.abs() < COSMIN {
            res.first_order(p, &d1s, normale);
            return Ok(res);
        }
        let along = Along { dir: normale_s, normale, invcos: 1. / cos_normales };
        let (du, dv) = (along.against(d1s.du), along.against(d1s.dv));
        res.ppc.push(PinpointConstraint::new(p, du, 1, 0));
        res.ppc.push(PinpointConstraint::new(p, dv, 0, 1));
        let Some(reparam) = Reparam::new(d1s.du + du, d1s.dv + dv, &d1t)? else { return Ok(res) };
        let s2 = reparam.second(&d2t);
        // The highest order is free across the normal and takes only part of the load.
        let free = |x: XYZ, iu: i32, iv: i32| {
            let mut x = x;
            x.multiply(incremental_load);
            LinearScalarConstraint::single(PinpointConstraint::new(p, x, iu, iv), normale)
        };
        let Some((d3s, d3t)) = d3 else {
            res.lsc = vec![free(s2.duu - d2s.duu, 2, 0), free(s2.duv - d2s.duv, 1, 1), free(s2.dvv - d2s.dvv, 0, 2)];
            return Ok(res);
        };
        let duu = along.towards(s2.duu - d2s.duu);
        let duv = along.towards(s2.duv - d2s.duv);
        let dvv = along.towards(s2.dvv - d2s.dvv);
        res.ppc.push(PinpointConstraint::new(p, duu, 2, 0));
        res.ppc.push(PinpointConstraint::new(p, duv, 1, 1));
        res.ppc.push(PinpointConstraint::new(p, dvv, 0, 2));
        let got = D2 { duu: d2s.duu + duu, duv: d2s.duv + duv, dvv: d2s.dvv + dvv };
        let s3 = reparam.third(&d2t, &d3t, &s2, &got)?;
        res.lsc = vec![
            free(s3.duuu - d3s.duuu, 3, 0),
            free(s3.duuv - d3s.duuv, 2, 1),
            free(s3.duvv - d3s.duvv, 1, 2),
            free(s3.dvvv - d3s.dvvv, 0, 3),
        ];
        Ok(res)
    }

    pub fn ppc(&self) -> &[PinpointConstraint] {
        &self.ppc
    }
    pub fn lsc(&self) -> &[LinearScalarConstraint] {
        &self.lsc
    }
}
