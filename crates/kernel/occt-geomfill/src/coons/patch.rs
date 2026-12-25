// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomFill_CoonsAlgPatch`, the Coons patch between four borders, and `GeomFill_TgtOnCoons`, its cross derivative along
//! a border, laid into the tangent plane that the border asks for.

use std::cell::RefCell;

use occt_gp::{Pnt, Vec3, XYZ};

use super::Boundary;
use crate::law::{LawFunc, LawFunction, LawLinear};
use crate::Result;

/// `GeomFill_CoonsAlgPatch`. The borders 0 and 2 run along u, 1 and 3 along v.
#[derive(Clone, Debug)]
pub struct CoonsAlgPatch {
    bound: [Boundary; 4],
    a: [RefCell<LawFunc>; 2],
    c: [Pnt; 4],
}

fn middle(p: Pnt, q: Pnt) -> Pnt {
    Pnt::from_xyz((p.xyz() + q.xyz()).multiplied(0.5))
}

impl CoonsAlgPatch {
    pub fn new(bound: [Boundary; 4]) -> Result<Self> {
        let [b1, b2, b3, b4] = &bound;
        let (deb1, fin1) = b2.bounds()?;
        let (deb0, fin0) = b1.bounds()?;
        let c = [
            middle(b4.value(deb1)?, b1.value(deb0)?),
            middle(b1.value(fin0)?, b2.value(deb1)?),
            middle(b2.value(fin1)?, b3.value(fin0)?),
            middle(b3.value(deb0)?, b4.value(fin1)?),
        ];
        let line = |a, va, b, vb| RefCell::new(LawFunc::Linear(LawLinear::with_values(a, va, b, vb)));
        Ok(Self { a: [line(deb1, 1.0, fin1, 0.0), line(deb0, 0.0, fin0, 1.0)], c, bound })
    }

    pub fn set_func(&mut self, f1: LawFunc, f2: LawFunc) {
        self.a = [RefCell::new(f1), RefCell::new(f2)];
    }

    /// `Func(I)`: how the influence of the borders fades.
    pub fn func(&self, i: usize) -> LawFunc {
        self.a[i].borrow().clone()
    }

    pub fn bound(&self, i: usize) -> &Boundary {
        &self.bound[i]
    }

    pub fn bound_mut(&mut self, i: usize) -> &mut Boundary {
        &mut self.bound[i]
    }

    pub fn corner(&self, i: usize) -> Pnt {
        self.c[i]
    }

    fn blend(&self, f: [f64; 4], b: [XYZ; 4]) -> XYZ {
        let [a0, a1, a2, a3] = f;
        let mut cor = b[0].multiplied(a0);
        for i in 1..4 {
            cor += b[i].multiplied(f[i]);
        }
        for (c, k) in self.c.iter().zip([-a0 * a3, -a0 * a1, -a1 * a2, -a2 * a3]) {
            cor += c.xyz().multiplied(k);
        }
        cor
    }

    fn weights(&self, u: f64, v: f64, du: bool, dv: bool) -> Result<[f64; 4]> {
        let of = |k: usize, x: f64, derive: bool| -> Result<(f64, f64)> {
            let mut law = self.a[k].borrow_mut();
            if derive {
                let a = law.d1(x)?.1;
                Ok((a, -a))
            } else {
                let a = law.value(x)?;
                Ok((a, 1.0 - a))
            }
        };
        let (a0, a2) = of(0, v, dv)?;
        let (a1, a3) = of(1, u, du)?;
        Ok([a0, a1, a2, a3])
    }

    pub fn value(&self, u: f64, v: f64) -> Result<Pnt> {
        let b = &self.bound;
        let at = [b[0].value(u)?.xyz(), b[1].value(v)?.xyz(), b[2].value(u)?.xyz(), b[3].value(v)?.xyz()];
        Ok(Pnt::from_xyz(self.blend(self.weights(u, v, false, false)?, at)))
    }

    pub fn d1u(&self, u: f64, v: f64) -> Result<Vec3> {
        let b = &self.bound;
        let at = [b[0].d1(u)?.1.xyz(), b[1].value(v)?.xyz(), b[2].d1(u)?.1.xyz(), b[3].value(v)?.xyz()];
        Ok(Vec3::from_xyz(self.blend(self.weights(u, v, true, false)?, at)))
    }

    pub fn d1v(&self, u: f64, v: f64) -> Result<Vec3> {
        let b = &self.bound;
        let at = [b[0].value(u)?.xyz(), b[1].d1(v)?.1.xyz(), b[2].value(u)?.xyz(), b[3].d1(v)?.1.xyz()];
        Ok(Vec3::from_xyz(self.blend(self.weights(u, v, false, true)?, at)))
    }

    pub fn duv(&self, u: f64, v: f64) -> Result<Vec3> {
        let b = &self.bound;
        let at = [b[0].d1(u)?.1.xyz(), b[1].d1(v)?.1.xyz(), b[2].d1(u)?.1.xyz(), b[3].d1(v)?.1.xyz()];
        Ok(Vec3::from_xyz(self.blend(self.weights(u, v, true, true)?, at)))
    }
}

/// `GeomFill_TgtOnCoons`, the field of tangents along one border.
#[derive(Clone, Copy, Debug)]
pub struct TgtOnCoons<'a> {
    pub patch: &'a CoonsAlgPatch,
    pub ibound: usize,
}

impl TgtOnCoons<'_> {
    fn at(&self, w: f64) -> Result<(f64, f64)> {
        let k = self.patch;
        Ok(match self.ibound {
            0 => (w, k.bound(1).bounds()?.0),
            1 => (k.bound(0).bounds()?.1, w),
            2 => (w, k.bound(1).bounds()?.1),
            _ => (k.bound(0).bounds()?.0, w),
        })
    }

    fn across(&self, u: f64, v: f64) -> Result<Vec3> {
        if self.ibound % 2 == 0 {
            self.patch.d1v(u, v)
        } else {
            self.patch.d1u(u, v)
        }
    }

    pub fn value(&self, w: f64) -> Result<Vec3> {
        let (u, v) = self.at(w)?;
        let tgk = self.across(u, v)?;
        let n = self.patch.bound(self.ibound).norm(w)?;
        Ok(tgk.added(&n.multiplied(-tgk.dot(&n))))
    }

    /// `D1(W)`: the derivative, not quite the one of [`Self::value_d1`]: OCCT takes the tangent after its correction here.
    pub fn d1(&self, w: f64) -> Result<Vec3> {
        let (u, v) = self.at(w)?;
        let (tgsc, dtgsc) = (self.across(u, v)?, self.patch.duv(u, v)?);
        let (n, dn) = self.patch.bound(self.ibound).d1_norm(w)?;
        let scal = tgsc.dot(&n);
        let tgsc = tgsc.added(&n.multiplied(-scal));
        let scal2 = -dtgsc.dot(&n) - tgsc.dot(&dn);
        Ok(dtgsc.added(&n.multiplied(scal2).added(&dn.multiplied(-scal))))
    }

    /// `D1(W, T, DT)`.
    pub fn value_d1(&self, w: f64) -> Result<(Vec3, Vec3)> {
        let (u, v) = self.at(w)?;
        let (tgsc, dtgsc) = (self.across(u, v)?, self.patch.duv(u, v)?);
        let (n, dn) = self.patch.bound(self.ibound).d1_norm(w)?;
        let scal = tgsc.dot(&n);
        let scal2 = -dtgsc.dot(&n) - tgsc.dot(&dn);
        Ok((tgsc.added(&n.multiplied(-scal)), dtgsc.added(&n.multiplied(scal2).added(&dn.multiplied(-scal)))))
    }
}
