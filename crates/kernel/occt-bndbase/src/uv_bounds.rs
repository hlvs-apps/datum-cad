// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepTools::UVBounds and AddUVBounds (ModelingData/TKBRep/BRepTools/BRepTools.cxx).

use crate::error::{Error, Result};
use crate::geom_bnd_lib2d::curve2d_box;
use crate::BndBox2d;
use occt_geom::{Geom2dAdaptorCurve, GeomSurface, Surface};
use occt_gp::precision;
use occt_topo::brep::tool as bt;
use occt_topo::top_abs::{Orientation, ShapeEnum};
use occt_topo::top_exp::Explorer;
use occt_topo::topods::{Edge, Face};

/// BRepTools::AddUVBounds(F, E, B).
pub fn add_uv_bounds_edge(f: &Face, e: &Edge, b: &mut BndBox2d) -> Result<()> {
    let (c2d, t1, t2, _) = bt::curve_on_surface(e, f);
    let Some(c2d) = c2d else { return Ok(()) };
    let ga = Geom2dAdaptorCurve::new(&c2d)?;
    let boxc = curve2d_box(&ga, t1, t2, 0.)?;
    let (mut xmin, mut ymin, mut xmax, mut ymax) = (0.0, 0.0, 0.0, 0.0);
    if !boxc.is_void() {
        (xmin, ymin, xmax, ymax) = boxc.get()?;
    }
    let (s, _) = bt::surface(f);
    let mut s = s.ok_or(Error::Failure("BRepTools::AddUVBounds: face without surface"))?;
    let (umin, umax, vmin, vmax) = s.bounds();
    if let Surface::RectangularTrimmed(t) = &*s {
        let basis = t.basis_surface().clone();
        s = basis;
    }
    let is_bspline = matches!(&*s, Surface::BSpline(_));
    let tol2 = 100. * precision::confusion() * precision::confusion();
    let val = |u: f64, v: f64| s.d0(u, v);
    if !s.is_u_periodic() {
        let mut is_up = false;
        if is_bspline && (xmin < umin || xmax > umax) {
            is_up = true;
            if !s.is_u_closed() {
                let step = vmax - vmin;
                let mut v = vmin;
                while v <= vmax {
                    occt_parallel::tick();
                    if val(umin, v)?.square_distance(&val(umax, v)?) > tol2 {
                        is_up = false;
                        break;
                    }
                    v += step;
                }
            }
            if is_up {
                let v = (vmin + vmax) * 0.5;
                let mut us: Vec<(f64, f64)> = Vec::new();
                if xmin < umin {
                    let a = [xmin, (xmin + umin) * 0.5, umin];
                    us.extend(a.iter().map(|&x| (x, x + umax - umin)));
                }
                if xmax > umax {
                    let a = [umax, (xmax + umax) * 0.5, xmax];
                    us.extend(a.iter().map(|&x| (x, x - umax + umin)));
                }
                for (a, bb) in us {
                    if val(a, v)?.square_distance(&val(bb, v)?) > tol2 {
                        is_up = false;
                        break;
                    }
                }
            }
        }
        if !is_up {
            if xmin < umin && umin < xmax {
                xmin = umin;
            }
            if xmin < umax && umax < xmax {
                xmax = umax;
            }
        }
    }
    if !s.is_v_periodic() {
        let mut is_vp = false;
        if is_bspline && (ymin < vmin || ymax > vmax) {
            is_vp = true;
            if !s.is_v_closed() {
                let step = umax - umin;
                let mut u = umin;
                while u <= umax {
                    occt_parallel::tick();
                    if val(u, vmin)?.square_distance(&val(u, vmax)?) > tol2 {
                        is_vp = false;
                        break;
                    }
                    u += step;
                }
            }
            if is_vp {
                let u = (umin + umax) * 0.5;
                let mut vs: Vec<(f64, f64)> = Vec::new();
                if ymin < vmin {
                    let a = [ymin, (ymin + vmin) * 0.5, vmin];
                    vs.extend(a.iter().map(|&y| (y, y + vmax - vmin)));
                }
                if ymax > vmax {
                    let a = [vmax, (ymax + vmax) * 0.5, ymax];
                    vs.extend(a.iter().map(|&y| (y, y - vmax + vmin)));
                }
                for (a, bb) in vs {
                    if val(u, a)?.square_distance(&val(u, bb)?) > tol2 {
                        is_vp = false;
                        break;
                    }
                }
            }
        }
        if !is_vp {
            if ymin < vmin && vmin < ymax {
                ymin = vmin;
            }
            if ymin < vmax && vmax < ymax {
                ymax = vmax;
            }
        }
    }
    let mut bs = BndBox2d::new();
    bs.update(xmin, ymin, xmax, ymax);
    b.add(&bs);
    Ok(())
}

/// BRepTools::AddUVBounds(F, B).
pub fn add_uv_bounds(face: &Face, b: &mut BndBox2d) -> Result<()> {
    let mut f = face.clone();
    f.set_orientation(Orientation::Forward);
    let mut bx = BndBox2d::new();
    let mut ex = Explorer::find(f.as_shape(), ShapeEnum::Edge);
    while ex.more() {
        occt_parallel::tick();
        add_uv_bounds_edge(&f, &Edge::from_shape_unchecked(ex.current().clone()), &mut bx)?;
        ex.next();
    }
    if bx.is_void() {
        let (s, _) = bt::surface(&f);
        if let Some(s) = s {
            let (umin, umax, vmin, vmax) = s.bounds();
            bx.update(umin, vmin, umax, vmax);
        }
    }
    b.add(&bx);
    Ok(())
}

/// BRepTools::UVBounds(F): (UMin, UMax, VMin, VMax).
pub fn uv_bounds(face: &Face) -> Result<(f64, f64, f64, f64)> {
    let mut b = BndBox2d::new();
    add_uv_bounds(face, &mut b)?;
    if b.is_void() {
        return Ok((0., 0., 0., 0.));
    }
    let (umin, vmin, umax, vmax) = b.get()?;
    Ok((umin, umax, vmin, vmax))
}
