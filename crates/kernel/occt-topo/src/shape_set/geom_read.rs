// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The geometry of a `.brep` file, read from text or from bytes: GeomTools_CurveSet, GeomTools_Curve2dSet and
//! GeomTools_SurfaceSet (TKGeomBase/GeomTools), BinTools_CurveSet, BinTools_Curve2dSet and BinTools_SurfaceSet
//! (TKBRep/BinTools). Both formats hold the same numbers in the same order; a [`Source`] knows how one is written.

use occt_geom::geom2d::{self, Curve2d, HCurve2d};
use occt_geom::{self as geom, Curve, HCurve, HSurface, Surface};
use occt_gp::{Ax1, Ax2, Ax22d, Ax3, Dir, Dir2d, Pnt, Pnt2d};
use std::sync::Arc;

/// A C++ istream over a `.brep` file; its failbit is `failed`. The numbers of things that a file names may be anything:
/// nothing is reserved for them, and the first thing past the end of the file fails.
pub(crate) trait Source {
    fn failed(&self) -> bool;
    fn set_failed(&mut self);
    /// The number that names the kind of a curve or a surface.
    fn kind(&mut self) -> i32;
    fn degree(&mut self) -> i32;
    fn int(&mut self) -> i32;
    fn boolean(&mut self) -> bool;
    fn real(&mut self) -> f64;
    fn pnt(&mut self) -> Pnt {
        let (x, y, z) = (self.real(), self.real(), self.real());
        Pnt::new(x, y, z)
    }
    /// `IS >> gp_Dir`: SetCoord normalises. A null vector keeps the X direction it had.
    fn dir(&mut self) -> Dir {
        let (x, y, z) = (self.real(), self.real(), self.real());
        Dir::new(x, y, z).unwrap_or(Dir::new(1., 0., 0.).expect("a unit vector"))
    }
    fn pnt2d(&mut self) -> Pnt2d {
        let (x, y) = (self.real(), self.real());
        Pnt2d::new(x, y)
    }
    fn dir2d(&mut self) -> Dir2d {
        let (x, y) = (self.real(), self.real());
        Dir2d::new(x, y).unwrap_or(Dir2d::new(1., 0.).expect("a unit vector"))
    }
    /// `IS >> gp_Ax2`: only the main direction and the X direction count.
    fn ax2(&mut self) -> Option<Ax2> {
        let (p, n, vx, _vy) = (self.pnt(), self.dir(), self.dir(), self.dir());
        ax2_of(p, n, vx)
    }
    /// `IS >> gp_Ax3`: the Y direction tells which hand the frame has.
    fn ax3(&mut self) -> Option<Ax3> {
        let (p, n, vx, vy) = (self.pnt(), self.dir(), self.dir(), self.dir());
        ax3_of(p, n, vx, vy)
    }
    /// `IS >> gp_Ax22d`
    fn ax22d(&mut self) -> Ax22d {
        let (p, vx, vy) = (self.pnt2d(), self.dir2d(), self.dir2d());
        Ax22d::new(p, vx, vy)
    }
}

pub(crate) fn ax2_of(p: Pnt, n: Dir, vx: Dir) -> Option<Ax2> {
    Ax2::new(p, n, vx).ok()
}

pub(crate) fn ax3_of(p: Pnt, n: Dir, vx: Dir, vy: Dir) -> Option<Ax3> {
    let mut a = Ax3::new(p, n, vx).ok()?;
    if vy.dot_cross(&n, &vx) < 0.0 {
        a.y_reverse();
    }
    Some(a)
}

// ---- GeomTools_CurveSet::ReadCurve

pub(crate) fn read_curve<S: Source>(i: &mut S) -> Option<HCurve> {
    let ctype = i.kind();
    if i.failed() {
        return None;
    }
    let c: Option<Curve> = match ctype {
        1 => {
            let p = i.pnt();
            let d = i.dir();
            Some(geom::Line::from_pnt_dir(p, d).into())
        }
        2 => {
            let a = i.ax2();
            let r = i.real();
            a.and_then(|a| geom::Circle::new(a, r).ok()).map(Into::into)
        }
        3 => {
            let a = i.ax2();
            let (r1, r2) = (i.real(), i.real());
            a.and_then(|a| geom::Ellipse::new(a, r1, r2).ok()).map(Into::into)
        }
        4 => {
            let a = i.ax2();
            let f = i.real();
            a.and_then(|a| geom::Parabola::new(a, f).ok()).map(Into::into)
        }
        5 => {
            let a = i.ax2();
            let (r1, r2) = (i.real(), i.real());
            a.and_then(|a| geom::Hyperbola::new(a, r1, r2).ok()).map(Into::into)
        }
        6 => {
            let rational = i.boolean();
            let degree = i.degree();
            let n = degree.saturating_add(1).max(0) as usize;
            let (mut poles, mut weights) = (Vec::new(), Vec::new());
            for _ in 0..n {
                poles.push(i.pnt());
                if rational {
                    weights.push(i.real());
                }
                if i.failed() {
                    return None;
                }
            }
            if rational {
                geom::BezierCurve::new_rational(poles, weights).ok().map(Into::into)
            } else {
                geom::BezierCurve::new(poles).ok().map(Into::into)
            }
        }
        7 => {
            let rational = i.boolean();
            let periodic = i.boolean();
            let (degree, nbpoles, nbknots) = (i.degree(), i.int(), i.int());
            let (mut poles, mut weights) = (Vec::new(), Vec::new());
            for _ in 0..nbpoles.max(0) {
                poles.push(i.pnt());
                if rational {
                    weights.push(i.real());
                }
                if i.failed() {
                    return None;
                }
            }
            let (mut knots, mut mults) = (Vec::new(), Vec::new());
            for _ in 0..nbknots.max(0) {
                knots.push(i.real());
                mults.push(i.int());
                if i.failed() {
                    return None;
                }
            }
            if rational {
                geom::BSplineCurve::new_rational(poles, weights, knots, mults, degree, periodic, true).ok().map(Into::into)
            } else {
                geom::BSplineCurve::new(poles, knots, mults, degree, periodic).ok().map(Into::into)
            }
        }
        8 => {
            let (p1, p2) = (i.real(), i.real());
            let bc = read_curve(i);
            if i.failed() {
                return None;
            }
            bc.and_then(|bc| geom::TrimmedCurve::new(bc, p1, p2, true, false).ok()).map(Into::into)
        }
        9 => {
            let p = i.real();
            let d = i.dir();
            let bc = read_curve(i);
            if i.failed() {
                return None;
            }
            bc.and_then(|bc| geom::OffsetCurve::new(bc, p, d, false).ok()).map(Into::into)
        }
        _ => {
            i.set_failed();
            None
        }
    };
    if i.failed() {
        return None;
    }
    c.map(Arc::new)
}

// ---- GeomTools_Curve2dSet::ReadCurve2d

pub(crate) fn read_curve2d<S: Source>(i: &mut S) -> Option<HCurve2d> {
    let ctype = i.kind();
    if i.failed() {
        return None;
    }
    let c: Option<Curve2d> = match ctype {
        1 => {
            let p = i.pnt2d();
            let d = i.dir2d();
            Some(geom2d::Line2d::from_pnt_dir(p, d).into())
        }
        2 => {
            let a = i.ax22d();
            let r = i.real();
            geom2d::Circle2d::from_ax22d(a, r).ok().map(Into::into)
        }
        3 => {
            let a = i.ax22d();
            let (r1, r2) = (i.real(), i.real());
            geom2d::Ellipse2d::from_ax22d(a, r1, r2).ok().map(Into::into)
        }
        5 => {
            let a = i.ax22d();
            let (r1, r2) = (i.real(), i.real());
            geom2d::Hyperbola2d::from_ax22d(a, r1, r2).ok().map(Into::into)
        }
        8 => {
            let (p1, p2) = (i.real(), i.real());
            let bc = read_curve2d(i);
            if i.failed() {
                return None;
            }
            bc.and_then(|bc| geom2d::TrimmedCurve2d::new(bc, p1, p2, true, false).ok()).map(Into::into)
        }
        9 => {
            let p = i.real();
            let bc = read_curve2d(i);
            if i.failed() {
                return None;
            }
            bc.and_then(|bc| geom2d::OffsetCurve2d::new(bc, p, false).ok()).map(Into::into)
        }
        4 => {
            let a = i.ax22d();
            let f = i.real();
            geom2d::Parabola2d::from_ax22d(a, f).ok().map(Into::into)
        }
        6 => {
            let rational = i.boolean();
            let degree = i.degree();
            let n = degree.saturating_add(1).max(0) as usize;
            let (mut poles, mut weights) = (Vec::new(), Vec::new());
            for _ in 0..n {
                poles.push(i.pnt2d());
                if rational {
                    weights.push(i.real());
                }
                if i.failed() {
                    return None;
                }
            }
            if rational {
                geom2d::BezierCurve2d::new_rational(poles, &weights).ok().map(Into::into)
            } else {
                geom2d::BezierCurve2d::new(poles).ok().map(Into::into)
            }
        }
        7 => {
            let rational = i.boolean();
            let periodic = i.boolean();
            let (degree, nbpoles, nbknots) = (i.degree(), i.int(), i.int());
            let (mut poles, mut weights) = (Vec::new(), Vec::new());
            for _ in 0..nbpoles.max(0) {
                poles.push(i.pnt2d());
                if rational {
                    weights.push(i.real());
                }
                if i.failed() {
                    return None;
                }
            }
            let (mut knots, mut mults) = (Vec::new(), Vec::new());
            for _ in 0..nbknots.max(0) {
                knots.push(i.real());
                mults.push(i.int());
                if i.failed() {
                    return None;
                }
            }
            if rational {
                geom2d::BSplineCurve2d::new_rational(poles, weights, knots, mults, degree, periodic).ok().map(Into::into)
            } else {
                geom2d::BSplineCurve2d::new(poles, knots, mults, degree, periodic).ok().map(Into::into)
            }
        }
        _ => {
            i.set_failed();
            None
        }
    };
    if i.failed() {
        return None;
    }
    c.map(Arc::new)
}

// ---- GeomTools_SurfaceSet::ReadSurface

pub(crate) fn read_surface<S: Source>(i: &mut S) -> Option<HSurface> {
    let stype = i.kind();
    if i.failed() {
        return None;
    }
    let s: Option<Surface> = match stype {
        1 => i.ax3().map(|a| geom::Plane::new(a).into()),
        2 => {
            let a = i.ax3();
            let r = i.real();
            a.and_then(|a| geom::CylindricalSurface::new(a, r).ok()).map(Into::into)
        }
        3 => {
            let a = i.ax3();
            let (r, ang) = (i.real(), i.real());
            a.and_then(|a| geom::ConicalSurface::new(a, ang, r).ok()).map(Into::into)
        }
        4 => {
            let a = i.ax3();
            let r = i.real();
            a.and_then(|a| geom::SphericalSurface::new(a, r).ok()).map(Into::into)
        }
        5 => {
            let a = i.ax3();
            let (r1, r2) = (i.real(), i.real());
            a.and_then(|a| geom::ToroidalSurface::new(a, r1, r2).ok()).map(Into::into)
        }
        6 => {
            let d = i.dir();
            let c = read_curve(i);
            if i.failed() {
                return None;
            }
            c.map(|c| geom::SurfaceOfLinearExtrusion::new(c, d).into())
        }
        7 => {
            let p = i.pnt();
            let d = i.dir();
            let c = read_curve(i);
            if i.failed() {
                return None;
            }
            c.map(|c| geom::SurfaceOfRevolution::new(c, &Ax1::new(p, d)).into())
        }
        8 => {
            let (ur, vr) = (i.boolean(), i.boolean());
            let (ud, vd) = (i.degree(), i.degree());
            let (nu, nv) = (ud.saturating_add(1).max(0) as usize, vd.saturating_add(1).max(0) as usize);
            let (mut poles, mut weights) = (Vec::new(), Vec::new());
            for _ in 0..nu * nv {
                poles.push(i.pnt());
                if ur || vr {
                    weights.push(i.real());
                }
                if i.failed() {
                    return None;
                }
            }
            if ur || vr {
                geom::BezierSurface::new_rational(&poles, &weights, nv).ok().map(Into::into)
            } else {
                geom::BezierSurface::new(&poles, nv).ok().map(Into::into)
            }
        }
        9 => {
            let (ur, vr) = (i.boolean(), i.boolean());
            let (up, vp) = (i.boolean(), i.boolean());
            let (ud, vd) = (i.degree(), i.degree());
            let (nup, nvp) = (i.int().max(0) as usize, i.int().max(0) as usize);
            let (nuk, nvk) = (i.int().max(0) as usize, i.int().max(0) as usize);
            let (mut poles, mut weights) = (Vec::new(), Vec::new());
            for _ in 0..nup * nvp {
                poles.push(i.pnt());
                if ur || vr {
                    weights.push(i.real());
                }
                if i.failed() {
                    return None;
                }
            }
            let knots = |n: usize, i: &mut S| {
                let (mut k, mut m) = (Vec::new(), Vec::new());
                for _ in 0..n {
                    k.push(i.real());
                    m.push(i.int());
                    if i.failed() {
                        break;
                    }
                }
                (k, m)
            };
            let (uk, um) = knots(nuk, i);
            let (vk, vm) = knots(nvk, i);
            if i.failed() {
                return None;
            }
            if ur || vr {
                geom::BSplineSurface::new_rational(&poles, &weights, nvp, &uk, &vk, &um, &vm, ud, vd, up, vp)
                    .ok()
                    .map(Into::into)
            } else {
                geom::BSplineSurface::new(&poles, nvp, &uk, &vk, &um, &vm, ud, vd, up, vp).ok().map(Into::into)
            }
        }
        10 => {
            let (u1, u2, v1, v2) = (i.real(), i.real(), i.real(), i.real());
            let bs = read_surface(i);
            if i.failed() {
                return None;
            }
            bs.and_then(|bs| geom::RectangularTrimmedSurface::new(bs, u1, u2, v1, v2, true, true).ok()).map(Into::into)
        }
        11 => {
            let o = i.real();
            let bs = read_surface(i);
            if i.failed() {
                return None;
            }
            bs.and_then(|bs| geom::OffsetSurface::new(bs, o, true).ok()).map(Into::into)
        }
        _ => {
            i.set_failed();
            None
        }
    };
    if i.failed() {
        return None;
    }
    s.map(Arc::new)
}
