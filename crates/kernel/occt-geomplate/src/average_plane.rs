// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GeomPlate_BuildAveragePlane and GeomPlate_Aij: the plane that lies best between points, or that all given normals look
//! at from one side.

use crate::error::{Error, Result};
use crate::vec::{angle, is_opposite, unit};
use occt_geom::{Line, Plane};
use occt_geomfill::geomlib::axe_of_inertia;
use occt_gp::{elslib, precision, Ax1, Ax3, Dir, Pnt, Vec3, XYZ};
use occt_math::linalg::Jacobi;
use occt_math::Matrix;

/// GeomPlate_Aij: two normals, by their places from 1, and their cross product.
#[derive(Clone, Copy, Debug)]
pub struct Aij {
    ind1: usize,
    ind2: usize,
    vec: Vec3,
}

/// Which direction the plane looks (NOption).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NormalOption {
    /// 1: across the axes of inertia, or the mean normal of the bounds when that lies far from it.
    Inertia,
    /// 2: the mean normal of the bounds ("max flow").
    MaxFlow,
}

/// Which directions the plane's axes take (POption).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AxesOption {
    /// 1: any.
    Automatic,
    /// 2: the axes of inertia of the projected points.
    Inertia,
}

/// GeomPlate_BuildAveragePlane.
#[derive(Clone, Debug)]
pub struct BuildAveragePlane {
    pts: Vec<Pnt>,
    plane: Option<Plane>,
    line: Option<Line>,
    umax: f64,
    umin: f64,
    vmin: f64,
    vmax: f64,
    g: Pnt,
    ox: Vec3,
    oy: Vec3,
    tol: f64,
    nb_bound_points: usize,
}

const NULL_VEC: Vec3 = Vec3(XYZ::new(0., 0., 0.));

impl BuildAveragePlane {
    fn empty(pts: &[Pnt], nb_bound_points: usize, tol: f64) -> Self {
        BuildAveragePlane {
            pts: pts.to_vec(),
            plane: None,
            line: None,
            umax: 0.,
            umin: 0.,
            vmin: 0.,
            vmax: 0.,
            g: Pnt::new(0., 0., 0.),
            ox: NULL_VEC,
            oy: NULL_VEC,
            tol,
            nb_bound_points,
        }
    }

    /// GeomPlate_BuildAveragePlane(Pts, NbBoundPoints, Tol, POption, NOption). The first `nb_bound_points` points run
    /// round the bounds.
    pub fn from_points(pts: &[Pnt], nb_bound_points: usize, tol: f64, p_option: AxesOption, n_option: NormalOption) -> Result<Self> {
        let mut b = Self::empty(pts, nb_bound_points.min(pts.len()), tol);
        let oz = b.def_plan(n_option)?;
        if oz.square_magnitude() > 0. {
            let plane = if p_option == AxesOption::Automatic {
                let plane = Plane::from_pnt_dir(b.g, Dir::from_vec(oz)?);
                b.ox = Vec3(plane.pln().x_axis().direction().xyz());
                b.oy = Vec3(plane.pln().y_axis().direction().xyz());
                plane
            } else {
                b.base_plan(&oz)?;
                let n_dir = Dir::from_vec(b.ox.crossed(&b.oy))?;
                Plane::new(Ax3::new(b.g, n_dir, Dir::from_vec(b.ox)?)?)
            };
            let pln = plane.pln();
            b.plane = Some(plane);
            (b.umax, b.vmax) = elslib::parameters_pln(&pln, &b.g);
            (b.umin, b.vmin) = (b.umax, b.vmax);
            for i in 0..b.pts.len() {
                let (u, v) = elslib::parameters_pln(&pln, &b.pts[i]);
                b.widen(u, v);
            }
        }
        if b.is_line() {
            // Without a plane there is no direction either.
            b.line = Dir::from_vec(b.ox).ok().map(|dir| Line::from_pnt_dir(b.g, dir));
        }
        Ok(b)
    }

    fn widen(&mut self, u: f64, v: f64) {
        if self.umax < u {
            self.umax = u;
        }
        if self.umin > u {
            self.umin = u;
        }
        if self.vmax < v {
            self.vmax = v;
        }
        if self.vmin > v {
            self.vmin = v;
        }
    }

    /// GeomPlate_BuildAveragePlane(Normals, Pts): the plane whose normal makes the smallest angles with `normals`, through
    /// the middle of the points.
    pub fn from_normals(normals: &[Vec3], pts: &[Pnt]) -> Result<Self> {
        let best_vec = Self::best_normal(normals)?;
        let mut b = Self::empty(pts, 0, 0.);
        // The tolerance is the default of GeomLib::AxeOfInertia.
        let (axe, _) = axe_of_inertia(pts, 1.0e-7)?;
        let best_dir = Dir::from_vec(best_vec)?;
        let x_dir = best_dir.crossed(axe.x_direction())?.crossed(&best_dir)?;
        let plane = Plane::new(Ax3::new(*axe.location(), best_dir, x_dir)?);
        let pln = plane.pln();
        (b.umax, b.vmax) = elslib::parameters_pln(&pln, axe.location());
        (b.umin, b.vmin) = (b.umax, b.vmax);
        let normal = Vec3(pln.axis().direction().xyz());
        for i in 0..b.pts.len() {
            let to_point = Vec3::from_points(pln.location(), &b.pts[i]);
            let off = normal * to_point.dot(&normal);
            let (u, v) = elslib::parameters_pln(&pln, &b.pts[i].translated(&-off));
            b.widen(u, v);
        }
        b.ox = Vec3(pln.x_axis().direction().xyz());
        b.oy = Vec3(pln.y_axis().direction().xyz());
        b.plane = Some(plane);
        Ok(b)
    }

    /// The direction that makes the smallest largest angle with the normals. OCCT turns through 101 steps between each
    /// pair of them.
    fn best_normal(normals: &[Vec3]) -> Result<Vec3> {
        let nn = normals.len();
        match normals {
            [] => return Err(Error::OutOfRange("GeomPlate_BuildAveragePlane: no normals")),
            [one] => return Ok(*one),
            [first, second] => {
                let mut best = *first + *second;
                let sq_magn = best.square_magnitude();
                return Ok(if sq_magn < precision::square_confusion() {
                    unit(if first.square_magnitude() > second.square_magnitude() { first } else { second })
                } else {
                    best.divide(sq_magn.sqrt());
                    best
                });
            }
            _ => {}
        }
        let mut max_angle = 0.;
        for i in 0..nn - 1 {
            for j in i + 1..nn {
                let angle = angle(&normals[i], &normals[j]);
                if angle > max_angle {
                    max_angle = angle;
                }
            }
        }
        max_angle *= 1.2;
        max_angle /= 2.;
        const NINT: i32 = 50;
        let mut best: Option<Vec3> = None;
        let mut best_scal = f64::MIN;
        for i in 0..nn - 1 {
            for j in i + 1..nn {
                let step = max_angle / f64::from(NINT);
                let mut vec = normals[i] + normals[j];
                let sq_magn = vec.square_magnitude();
                if sq_magn < precision::square_confusion() {
                    continue;
                }
                vec.divide(sq_magn.sqrt());
                let cross1 = Dir::from_vec(normals[i].crossed(&normals[j]))?;
                let cross2 = Dir::from_vec(vec.crossed(&Vec3(cross1.xyz())))?;
                let axe = Ax1::new(Pnt::new(0., 0., 0.), cross2);
                let mut vec1 = vec.rotated(&axe, -max_angle);
                let (mut opt_scal, mut opt_vec) = (f64::MIN, NULL_VEC);
                for _ in 0..=2 * NINT {
                    vec1.rotate(&axe, step);
                    let mut min_scal = f64::MAX;
                    for normal in normals {
                        let scal = vec1.dot(normal);
                        if scal < min_scal {
                            min_scal = scal;
                        }
                    }
                    if min_scal > opt_scal {
                        opt_scal = min_scal;
                        opt_vec = vec1;
                    }
                }
                if opt_scal > best_scal {
                    best_scal = opt_scal;
                    best = Some(opt_vec);
                }
            }
        }
        best.ok_or(Error::OutOfRange("GeomPlate_BuildAveragePlane: no direction"))
    }

    /// Plane(): Standard_NoSuchObject when the points lie on a line.
    pub fn plane(&self) -> Result<&Plane> {
        match &self.plane {
            Some(p) if !self.is_line() => Ok(p),
            _ => Err(Error::NoSuchObject("GeomPlate_BuildAveragePlane::Plane()")),
        }
    }

    /// Line(): Standard_NoSuchObject when the points have a plane.
    pub fn line(&self) -> Result<&Line> {
        self.line.as_ref().ok_or(Error::NoSuchObject("GeomPlate_BuildAveragePlane::Line()"))
    }

    /// MinMaxBox: (Umin, Umax, Vmin, Vmax) of the points on the plane.
    pub fn min_max_box(&self) -> (f64, f64, f64, f64) {
        (self.umin, self.umax, self.vmin, self.vmax)
    }

    /// The sum of the triangles that the points of the bounds make with the first one.
    fn bound_normal(&self) -> Vec3 {
        let mut a = NULL_VEC;
        let first = self.pts.first().copied().unwrap_or_default();
        for i in 2..self.nb_bound_points {
            let b = Vec3::from_points(&first, &self.pts[i - 1]);
            let c = Vec3::from_points(&first, &self.pts[i]);
            a += b.crossed(&c);
        }
        a
    }

    /// DefPlan: the middle of the points and the direction of the plane.
    fn def_plan(&mut self, n_option: NormalOption) -> Result<Vec3> {
        let nb = self.pts.len() as f64;
        let mut gb = XYZ::new(0., 0., 0.);
        for p in &self.pts {
            gb += p.xyz();
        }
        self.g = Pnt::new(gb.x() / nb, gb.y() / nb, gb.z() / nb);
        if n_option == NormalOption::MaxFlow {
            return Ok(self.bound_normal());
        }
        let (axe, _) = axe_of_inertia(&self.pts, self.tol)?;
        self.ox = Vec3(axe.x_direction().xyz());
        self.oy = Vec3(axe.y_direction().xyz());
        let mut oz = Vec3(axe.direction().xyz());
        if self.nb_bound_points != 0 && self.pts.len() != self.nb_bound_points {
            let oz1 = self.bound_normal();
            if crate::vec::acute_angle(&oz, &oz1) > std::f64::consts::FRAC_PI_3 {
                oz = oz1;
            }
        }
        Ok(oz)
    }

    /// BasePlan: the axes of the plane from the inertia of the projected points.
    fn base_plan(&mut self, oz: &Vec3) -> Result<()> {
        let mut m = Matrix::with_value(1, 3, 1, 3, 0.);
        for p in &self.pts {
            let mut proj = Vec3::from_points(&self.g, p);
            let mut scal = proj.x() * oz.x() + proj.y() * oz.y() + proj.z() * oz.z();
            scal /= oz.x() * oz.x() + oz.y() * oz.y() + oz.z() * oz.z();
            proj = Vec3::new(proj.x() - scal * oz.x(), proj.y() - scal * oz.y(), proj.z() - scal * oz.z());
            m[(1, 1)] += proj.x() * proj.x();
            m[(2, 2)] += proj.y() * proj.y();
            m[(3, 3)] += proj.z() * proj.z();
            m[(1, 2)] += proj.x() * proj.y();
            m[(1, 3)] += proj.x() * proj.z();
            m[(2, 3)] += proj.y() * proj.z();
        }
        m[(2, 1)] = m[(1, 2)];
        m[(3, 1)] = m[(1, 3)];
        m[(3, 2)] = m[(2, 3)];
        let j = Jacobi::new(&m)?;
        let n = [j.value(1)?, j.value(2)?, j.value(3)?];
        // The eigenvalues in ascending order; the first of equal ones comes first.
        let least = |a: usize, b: usize| if n[b] < n[a] { b } else { a };
        let m1 = least(least(0, 1), 2);
        let (a, b) = ([1, 0, 0][m1], [2, 2, 1][m1]);
        let (m2, m3) = if least(a, b) == a { (a, b) } else { (b, a) };
        let vector = |k: usize| -> Result<Vec3> {
            let v = j.vector(k as i32 + 1)?;
            Ok(Vec3::new(v[1], v[2], v[3]))
        };
        self.ox = vector(m3)?;
        let small = |k: usize| n[k].abs() <= self.tol;
        self.oy = if (small(0) && small(1)) || (small(1) && small(2)) || (small(0) && small(2)) {
            oz.crossed(&self.ox)
        } else {
            vector(m2)?
        };
        Ok(())
    }

    pub fn is_plane(&self) -> bool {
        self.ox.crossed(&self.oy).square_magnitude() != 0.
    }
    pub fn is_line(&self) -> bool {
        self.ox.crossed(&self.oy).square_magnitude() == 0.
    }

    /// HalfSpace: whether there is a plane with all normals on one side of it, the new ones and those in `normals`. Then
    /// the new ones are added, and normals that lie between others become null vectors. `bset` holds the pairs whose cross
    /// products bound the cone of the normals.
    pub fn half_space(new_normals: &[Vec3], normals: &mut Vec<Vec3>, bset: &mut Vec<Aij>, lin_tol: f64, ang_tol: f64) -> bool {
        let mut trial = (normals.clone(), bset.clone());
        let fits = Self::add_normals(new_normals, &mut trial.0, &mut trial.1, lin_tol, ang_tol);
        // The very first normals stay even when they lie on a line, but there is none before them then.
        if fits {
            (*normals, *bset) = trial;
        }
        fits
    }

    fn add_normals(new_normals: &[Vec3], normals: &mut Vec<Vec3>, bset: &mut Vec<Aij>, lin_tol: f64, ang_tol: f64) -> bool {
        let square_tol = lin_tol * lin_tol;
        let mut start = 0;
        if normals.is_empty() {
            match new_normals {
                [] => return true,
                [one] => {
                    normals.push(*one);
                    return true;
                }
                [first, second, ..] => {
                    let cross = first.crossed(second);
                    if cross.square_magnitude() <= square_tol {
                        return false;
                    }
                    let cross = unit(&cross);
                    bset.push(Aij { ind1: 1, ind2: 2, vec: cross });
                    bset.push(Aij { ind1: 2, ind2: 1, vec: -cross });
                    normals.push(*first);
                    normals.push(*second);
                    start = 2;
                }
            }
        }
        for new_normal in &new_normals[start..] {
            let mut b1set: Vec<Aij> = vec![];
            let mut b2set: Vec<Aij> = bset.iter().filter(|b| b.vec.dot(new_normal) >= -lin_tol).copied().collect();
            let ii = normals.len() + 1;
            for j in 1..ii {
                if normals[j - 1].square_magnitude() == 0. {
                    continue;
                }
                let cross = new_normal.crossed(&normals[j - 1]);
                if cross.square_magnitude() <= square_tol {
                    return false;
                }
                let cross = unit(&cross);
                for cross in [cross, -cross] {
                    match Self::merge_pair(&mut b2set, normals, new_normal, ii, &cross, square_tol, ang_tol) {
                        Merge::New => b1set.push(Aij { ind1: ii, ind2: j, vec: cross }),
                        Merge::Known => {}
                        Merge::NoHalfSpace => return false,
                    }
                }
            }
            for b in b1set {
                if normals.iter().all(|n| n.square_magnitude() == 0. || !(b.vec.dot(n) < -lin_tol)) {
                    b2set.push(b);
                }
            }
            if b2set.is_empty() {
                return false;
            }
            *bset = b2set;
            normals.push(*new_normal);
            for (j, n) in normals.iter_mut().enumerate() {
                if n.square_magnitude() != 0. && !bset.iter().any(|b| b.ind1 == j + 1 || b.ind2 == j + 1) {
                    *n = NULL_VEC;
                }
            }
        }
        true
    }

    /// Looks for a pair with the same cross product and lets it reach to the new normal, whose place will be `ii`.
    fn merge_pair(b2set: &mut [Aij], normals: &[Vec3], new_normal: &Vec3, ii: usize, cross: &Vec3, square_tol: f64, ang_tol: f64) -> Merge {
        let Some(b) = b2set.iter_mut().find(|b| is_opposite(&b.vec, &-*cross, ang_tol)) else { return Merge::New };
        let (ind1, ind2) = (b.ind1, b.ind2);
        if ind1 == ii || ind2 == ii {
            return Merge::Known;
        }
        let (n1, n2) = (&normals[ind1 - 1], &normals[ind2 - 1]);
        let cross1 = n1.crossed(new_normal);
        let cross2 = n2.crossed(new_normal);
        if cross1.square_magnitude() <= square_tol || cross2.square_magnitude() <= square_tol {
            return Merge::NoHalfSpace;
        }
        if is_opposite(&cross1, &cross2, ang_tol) {
            if is_opposite(&cross1, &n1.crossed(n2), ang_tol) {
                return Merge::NoHalfSpace;
            }
        } else if angle(new_normal, n1) > angle(new_normal, n2) {
            b.ind2 = ind1;
            b.ind1 = ii;
        } else {
            b.ind1 = ii;
        }
        Merge::Known
    }
}

/// What the search for a pair of normals finds.
enum Merge {
    New,
    Known,
    NoHalfSpace,
}
