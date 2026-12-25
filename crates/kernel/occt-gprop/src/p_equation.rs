// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of GProp_PEquation.hxx/.cxx with GProp_PGProps(Pnts): do points lie on a point, a line or a plane, or in a box?
//!
//! OCCT takes the axes from MathLin::Jacobi, here they come from math_Jacobi: the same rotations.

use crate::gprops::GProps;
use crate::Error;
use occt_gp::{Dir, Mat, Pln, Pnt, Vec3, XYZ};
use occt_math::{Jacobi, Matrix};

/// GProp_PEquation::Type with what goes with it.
#[derive(Clone, Copy, Debug)]
pub enum PEquation {
    None,
    Point(Pnt),
    /// The barycentre and the direction.
    Line(Pnt, Vec3),
    /// The barycentre and the normal.
    Plane(Pnt, Vec3),
    /// A corner and the three edges of the box.
    Space(Pnt, [Vec3; 3]),
}

impl PEquation {
    /// GProp_PEquation(Pnts, Tol)
    pub fn new(pnts: &[Pnt], tol: f64) -> Result<PEquation, Error> {
        let mut g = Pnt::new(0.0, 0.0, 0.0);
        let mut dim = 0.0;
        let mut inertia = Mat::default();
        for p in pnts {
            let (x, y, z) = (p.x(), p.y(), p.z());
            let mp = Mat::from_cols(
                XYZ::new(y * y + z * z, -x * y, -x * z),
                XYZ::new(-x * y, x * x + z * z, -y * z),
                XYZ::new(-x * z, -y * z, x * x + y * y),
            );
            if dim == 0.0 {
                dim = 1.0;
                g = *p;
                inertia = mp;
            } else {
                let new = dim + 1.0;
                g = Pnt::new((g.x() * dim + x) / new, (g.y() * dim + y) / new, (g.z() * dim + z) / new);
                dim = new;
                inertia = inertia.added(&mp);
            }
        }
        let props = GProps::from_parts(g, Pnt::new(0.0, 0.0, 0.0), dim, inertia);
        let g = props.centre_of_mass();
        let m = props.matrix_of_inertia();
        let mut a = Matrix::new(1, 3, 1, 3);
        for i in 1..=3 {
            for j in 1..=3 {
                a[(i, j)] = m.value(i, j).map_err(Error::Gp)?;
            }
        }
        let j = Jacobi::new(&a).ok();
        let Some(vecs) = j.as_ref().and_then(|j| j.vectors().ok()) else { return Ok(PEquation::None) };
        let axes = [1, 2, 3].map(|k| Vec3::new(vecs[(1, k)], vecs[(2, k)], vecs[(3, k)]));
        let mut min = [f64::MAX; 3];
        let mut max = [-f64::MAX; 3];
        for p in pnts {
            let (dx, dy, dz) = (p.x() - g.x(), p.y() - g.y(), p.z() - g.z());
            for k in 0..3 {
                let d = dx * axes[k].x() + dy * axes[k].y() + dz * axes[k].z();
                if d > max[k] {
                    max[k] = d;
                }
                if d < min[k] {
                    min[k] = d;
                }
            }
        }
        let extents = [0, 1, 2].map(|k| max[k] - min[k]);
        let flat = extents.map(|e| e.abs() <= tol);
        Ok(match flat {
            [true, true, true] => PEquation::Point(g),
            [true, true, false] => PEquation::Line(g, axes[2]),
            [true, false, true] => PEquation::Line(g, axes[1]),
            [false, true, true] => PEquation::Line(g, axes[0]),
            [true, false, false] => PEquation::Plane(g, axes[0]),
            [false, true, false] => PEquation::Plane(g, axes[1]),
            [false, false, true] => PEquation::Plane(g, axes[2]),
            [false, false, false] => {
                let mut c = g.xyz();
                for k in 0..3 {
                    c = c.added(axes[k].xyz().multiplied(min[k]));
                }
                PEquation::Space(Pnt::from_xyz(c), [0, 1, 2].map(|k| axes[k].multiplied(extents[k])))
            }
        })
    }

    /// Plane(), if the points lie on one.
    pub fn plane(&self) -> Result<Option<Pln>, Error> {
        Ok(match self {
            PEquation::Plane(g, v) => Some(Pln::from_pnt_dir(*g, Dir::from_vec(*v).map_err(Error::Gp)?)),
            _ => None,
        })
    }
}
