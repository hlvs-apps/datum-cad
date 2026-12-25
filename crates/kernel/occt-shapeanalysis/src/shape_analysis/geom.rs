// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeAnalysis_Geom: the plane nearest to points, and a matrix as a transformation.

use occt_gp::{Ax3, Dir, Mat, Pln, Trsf};
use occt_math::linalg::Jacobi;
use occt_math::Matrix;

use crate::prelude::*;
use crate::Result;

/// GProp_PEquation as far as NearestPlane needs it: barycentre, principal axes and how far the points spread along them.
struct PEquation {
    barycentre: Pnt,
    axes: [Vec3; 3],
    extents: [f64; 3],
}

impl PEquation {
    fn new(pnts: &[Pnt]) -> Result<Option<PEquation>> {
        // GProp_PGProps::AddPoint of each point.
        let mut dim = 0.0;
        let mut g = Pnt::new(0., 0., 0.);
        let mut m = [[0.0f64; 3]; 3];
        for p in pnts {
            let (x, y, z) = p.coord();
            let mp = [[y * y + z * z, -x * y, -x * z], [-x * y, x * x + z * z, -y * z], [-x * z, -y * z, x * x + y * y]];
            if dim == 0.0 {
                dim = 1.0;
                g = *p;
                m = mp;
            } else {
                let mass = dim + 1.0;
                g = Pnt::new((g.x() * dim + x) / mass, (g.y() * dim + y) / mass, (g.z() * dim + z) / mass);
                dim = mass;
                for i in 0..3 {
                    for j in 0..3 {
                        m[i][j] += mp[i][j];
                    }
                }
            }
        }
        // MatrixOfInertia: about the centre of mass.
        let origin = Pnt::new(0., 0., 0.);
        let h: Mat = occt_gprop::gprops::h_operator(&g, &origin, dim);
        let mut a = Matrix::new(1, 3, 1, 3);
        for i in 1..=3 {
            for j in 1..=3 {
                a[(i, j)] = m[i as usize - 1][j as usize - 1] - h.value(i, j)?;
            }
        }
        let jac = Jacobi::new(&a)?;
        if !jac.is_done() {
            return Ok(None);
        }
        // MathLin::Jacobi sorts the axes by falling eigenvalue.
        let mut order = [1, 2, 3];
        let v = jac.values()?;
        for i in 0..2 {
            let mut k = i;
            for j in i + 1..3 {
                if v[order[j]] > v[order[k]] {
                    k = j;
                }
            }
            order.swap(i, k);
        }
        let vecs = jac.vectors()?;
        let axes = order.map(|c| Vec3::new(vecs[(1, c)], vecs[(2, c)], vecs[(3, c)]));
        let mut extents = [0.0; 3];
        for (axis, extent) in axes.iter().zip(&mut extents) {
            let (mut max, mut min) = (precision::REAL_FIRST, precision::REAL_LAST);
            for p in pnts {
                let d = (p.x() - g.x()) * axis.x() + (p.y() - g.y()) * axis.y() + (p.z() - g.z()) * axis.z();
                if d > max {
                    max = d;
                }
                if d < min {
                    min = d;
                }
            }
            *extent = max - min;
        }
        Ok(Some(PEquation { barycentre: g, axes, extents }))
    }
}

/// NearestPlane: the plane and the largest distance of a point from it, when the points are flat enough.
pub fn nearest_plane(pnts: &[Pnt]) -> Result<Option<(Pln, f64)>> {
    let Some(eq) = PEquation::new(pnts)? else { return Ok(None) };
    let [d1, d2, d3] = eq.extents;
    let axis = if d1 < d2 {
        if d1 < d3 { 0 } else { 2 }
    } else if d2 < d3 {
        1
    } else {
        2
    };
    let small = eq.extents[axis];
    if eq.extents.iter().enumerate().any(|(i, &d)| i != axis && 2.0 * small > d) {
        return Ok(None);
    }
    let pln = Pln::from_pnt_dir(eq.barycentre, Dir::from_vec(eq.axes[axis])?);
    let mut max_dist = precision::REAL_FIRST;
    for p in pnts {
        let d = pln.distance(p);
        if max_dist < d {
            max_dist = d;
        }
    }
    Ok(Some((pln, max_dist)))
}

/// PositionTrsf: a 3 x 4 matrix as a transformation; `None` when it is more than a move with a scale.
pub fn position_trsf(coefs: &[[f64; 4]; 3], unit: f64, prec: f64) -> Result<Option<Trsf>> {
    let col = |j: usize| XYZ::new(coefs[0][j], coefs[1][j], coefs[2][j]);
    let (mut v1, mut v2, mut v3) = (col(0), col(1), col(2));
    let (m1, m2, m3) = (v1.modulus(), v2.modulus(), v3.modulus());
    if m1 < prec || m2 < prec || m3 < prec {
        return Ok(None);
    }
    let mm = (m1 + m2 + m3) / 3.;
    let pmm = prec * mm;
    if (m1 - mm).abs() > pmm || (m2 - mm).abs() > pmm || (m3 - mm).abs() > pmm {
        return Ok(None);
    }
    v1.divide(m1);
    v2.divide(m2);
    v3.divide(m3);
    if v1.dot(v2).abs() > prec || v2.dot(v3).abs() > prec || v3.dot(v1).abs() > prec {
        return Ok(None);
    }
    let mut trsf = Trsf::new();
    if v1.coord() != (1., 0., 0.) || v2.coord() != (0., 1., 0.) || v3.coord() != (0., 0., 1.) {
        let d1 = Dir::from_xyz(v1)?;
        let d2 = Dir::from_xyz(v2)?;
        let mut d3 = Dir::from_xyz(v3)?;
        let mut axes = Ax3::new(Pnt::new(0., 0., 0.), d3, d1)?;
        d3.cross(&d1)?;
        if d3.dot(&d2) < 0. {
            axes.y_reverse();
        }
        trsf.set_transformation_to(&axes);
    }
    if (mm - 1.).abs() > prec {
        trsf.set_scale(&Pnt::new(0., 0., 0.), mm)?;
    }
    let mut tp = Vec3::from_xyz(col(3));
    if unit != 1. {
        tp.multiply(unit);
    }
    if tp.coord() != (0., 0., 0.) {
        trsf.set_translation_part(&tp);
    }
    Ok(Some(trsf))
}
