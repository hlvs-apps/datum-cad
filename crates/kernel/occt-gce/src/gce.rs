// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! gce: gce_MakeCirc.cxx, MakeCirc2d, MakeCone, MakeCylinder, MakeDir, MakeDir2d, MakeElips, MakeElips2d, MakeHypr,
//! MakeHypr2d, MakeLin, MakeLin2d, MakeMirror, MakeMirror2d, MakeParab, MakeParab2d, MakePln, MakeRotation,
//! MakeRotation2d, MakeScale, MakeScale2d, MakeTranslation and MakeTranslation2d.

use crate::error::{Error, Result};
use occt_extrema2::ext_elc::ExtElC;
use occt_gp::{
    elclib, precision, Ax1, Ax2, Ax22d, Ax2d, Ax3, Circ, Circ2d, Cone, Cylinder, Dir, Dir2d, Elips, Elips2d, Hypr,
    Hypr2d, Lin, Lin2d, Parab, Parab2d, Pln, Pnt, Pnt2d, Trsf, Trsf2d, Vec2d, Vec3, XY, XYZ,
};
use occt_intana::ana2d::AnaIntersection;
use std::f64::consts::PI;

/// gp::Resolution()
pub(crate) const RESOLUTION: f64 = precision::REAL_SMALL;

/// A direction across (a, b, c), the X direction of a circle around it.
fn circle_x(a: f64, b: f64, c: f64) -> Result<Dir> {
    let (aabs, babs, cabs) = (a.abs(), b.abs(), c.abs());
    Ok(if babs <= aabs && babs <= cabs {
        if aabs > cabs {
            Dir::new(-c, 0.0, a)
        } else {
            Dir::new(c, 0.0, -a)
        }
    } else if aabs <= babs && aabs <= cabs {
        if babs > cabs {
            Dir::new(0.0, -c, b)
        } else {
            Dir::new(0.0, c, -b)
        }
    } else if aabs > babs {
        Dir::new(-b, a, 0.0)
    } else {
        Dir::new(b, -a, 0.0)
    }?)
}

/// A direction across `d`, the X direction of a cone or cylinder around it.
fn cone_x(d: &Dir) -> Result<Dir> {
    let (x, y, z) = (d.x(), d.y(), d.z());
    Ok(if x.abs() > RESOLUTION {
        Dir::new(-y, x, 0.0)
    } else if y.abs() > RESOLUTION {
        Dir::new(0.0, -z, y)
    } else {
        Dir::new(z, 0.0, -x)
    }?)
}

fn positive(radius: f64) -> Result<f64> {
    if radius < 0.0 {
        Err(Error::NegativeRadius)
    } else {
        Ok(radius)
    }
}

/// The middle of the shortest connection of two lines.
pub(crate) fn nearest_middle(ext: &ExtElC) -> Result<Pnt> {
    if !ext.done || ext.parallel {
        return Err(Error::IntersectionError);
    }
    let (mut the_dist, mut found) = (f64::MAX, None);
    for (d, (p1, p2)) in ext.sq.iter().zip(&ext.pts) {
        if *d < the_dist {
            the_dist = *d;
            found = Some(Pnt::from_xyz((p1.value().xyz() + p2.value().xyz()).divided(2.0)));
        }
    }
    found.ok_or(Error::IntersectionError)
}

/// gce_MakeCirc
pub struct MakeCirc;

impl MakeCirc {
    /// Through three points, from the first over the second to the third.
    ///
    /// For three points that are the same OCCT makes a circle of radius 0 and leaves the status unwritten; here they
    /// are [`Error::ConfusedPoints`].
    pub fn pnt_pnt_pnt(p1: &Pnt, p2: &Pnt, p3: &Pnt) -> Result<Circ> {
        if p1.distance(p2) < RESOLUTION || p1.distance(p3) < RESOLUTION {
            return Err(Error::ConfusedPoints);
        }
        let dir1 = Dir::new(p2.x() - p1.x(), p2.y() - p1.y(), p2.z() - p1.z())?;
        let vdir2 = Vec3::new(p3.x() - p2.x(), p3.y() - p2.y(), p3.z() - p2.z());
        if Lin::from_pnt_dir(*p1, dir1).distance(p3) < RESOLUTION {
            return Err(Error::ColinearPoints);
        }
        let vdir3 = Vec3::from_dir(&dir1).crossed(&vdir2);
        if vdir3.square_magnitude() < RESOLUTION {
            return Err(Error::ColinearPoints);
        }
        // The circle's centre is where the lines cross that halve two sides.
        let dir3 = Dir::from_vec(vdir3)?;
        let half = |a: &Pnt, b: &Pnt| Pnt::from_xyz((a.xyz() + b.xyz()).divided(2.0));
        let l1 = Lin::from_pnt_dir(half(p1, p2), dir1.crossed(&dir3)?);
        let l2 = Lin::from_pnt_dir(half(p3, p2), Dir::from_vec(vdir2.crossed(&Vec3::from_dir(&dir3)))?);
        let center = nearest_middle(&ExtElC::lin_lin(&l1, &l2))?;
        let (dist1, dist2, dist3) = (p1.distance(&center), p2.distance(&center), p3.distance(&center));
        if dist1 < RESOLUTION {
            return Err(Error::ConfusedPoints);
        }
        let to_first = Dir::new(p1.x() - center.x(), p1.y() - center.y(), p1.z() - center.z())?;
        Ok(Circ::new(
            Ax2::new(center, dir3, to_first)?,
            (dist1 + dist2 + dist3) / 3.0,
        )?)
    }
    pub fn ax2(a2: &Ax2, radius: f64) -> Result<Circ> {
        Ok(Circ::new(*a2, positive(radius)?)?)
    }
    /// Parallel to the plane.
    pub fn pnt_pln(center: &Pnt, plane: &Pln, radius: f64) -> Result<Circ> {
        MakeCirc::pnt_dir(center, plane.position().direction(), radius)
    }
    /// Around the direction.
    pub fn pnt_dir(center: &Pnt, norm: &Dir, radius: f64) -> Result<Circ> {
        let radius = positive(radius)?;
        Ok(Circ::new(
            Ax2::new(*center, *norm, circle_x(norm.x(), norm.y(), norm.z())?)?,
            radius,
        )?)
    }
    /// Around the line from the centre to `ptaxis`.
    pub fn pnt_pnt(center: &Pnt, ptaxis: &Pnt, radius: f64) -> Result<Circ> {
        let radius = positive(radius)?;
        if center.distance(ptaxis) <= RESOLUTION {
            return Err(Error::NullAxis);
        }
        let (a, b, c) = (
            ptaxis.x() - center.x(),
            ptaxis.y() - center.y(),
            ptaxis.z() - center.z(),
        );
        Ok(Circ::new(
            Ax2::new(*center, MakeDir::pnt_pnt(center, ptaxis)?, circle_x(a, b, c)?)?,
            radius,
        )?)
    }
    pub fn ax1(axis: &Ax1, radius: f64) -> Result<Circ> {
        MakeCirc::pnt_dir(axis.location(), axis.direction(), radius)
    }
    /// The circle at a distance outside another one.
    pub fn circ_dist(circ: &Circ, dist: f64) -> Result<Circ> {
        Ok(Circ::new(*circ.position(), positive(circ.radius() + dist)?)?)
    }
    /// The circle around the same axis with the point's distance from it.
    pub fn circ_pnt(circ: &Circ, p: &Pnt) -> Result<Circ> {
        Ok(Circ::new(*circ.position(), Lin::new(*circ.axis()).distance(p))?)
    }
}

/// gce_MakeCirc2d
pub struct MakeCirc2d;

impl MakeCirc2d {
    /// Through three points, running from the first over the second to the third.
    pub fn pnt_pnt_pnt(p1: &Pnt2d, p2: &Pnt2d, p3: &Pnt2d) -> Result<Circ2d> {
        let (dist1, dist2, dist3) = (p1.distance(p2), p1.distance(p3), p2.distance(p3));
        if dist1 < RESOLUTION && dist2 < RESOLUTION && dist3 < RESOLUTION {
            return Ok(Circ2d::new(&Ax2d::new(*p1, Dir2d::DX), 0.0, true)?);
        }
        // The lines that halve two sides; where two points are the same, one goes through the first point.
        let across = |a: &Pnt2d, b: &Pnt2d| Dir2d::new(a.y() - b.y(), b.x() - a.x());
        let half = |a: &Pnt2d, b: &Pnt2d| Pnt2d::from_xy((a.xy() + b.xy()).divided(2.0));
        let mut l1 = Lin2d::default();
        let mut l2 = Lin2d::default();
        if dist1 > RESOLUTION {
            l1 = Lin2d::new(half(p1, p2), across(p1, p2)?);
        }
        if dist2 > RESOLUTION {
            l2 = Lin2d::new(half(p1, p3), across(p1, p3)?);
        }
        if dist2 <= RESOLUTION {
            l2 = Lin2d::new(*p1, across(p1, p2)?);
        } else if dist1 <= RESOLUTION {
            l1 = Lin2d::new(*p1, across(p1, p3)?);
        } else if dist3 <= RESOLUTION {
            l2 = Lin2d::new(*p1, across(p1, p2)?);
        }
        let intp = AnaIntersection::lin_lin(&l1, &l2);
        // OCCT leaves the status unwritten for lines that do not cross.
        if !intp.is_done() || intp.is_empty()? {
            return Err(Error::IntersectionError);
        }
        let center = *intp.point(1)?.value();
        let radius = (p1.distance(&center) + p2.distance(&center) + p3.distance(&center)) / 3.0;
        let d1 = Dir2d::new(p1.x() - center.x(), p1.y() - center.y())?;
        let d2 = Dir2d::new(center.x() - p3.x(), center.y() - p3.y())?;
        let mut circ = Circ2d::from_ax22d(&Ax22d::new(center, d1, d2), radius)?;
        let alpha = [p1, p2, p3].map(|p| elclib::parameter_circ2d(&circ, p));
        if alpha[0] > alpha[1] || alpha[1] > alpha[2] {
            circ.reverse();
        }
        Ok(circ)
    }
    pub fn ax2d(x_axis: &Ax2d, radius: f64, sense: bool) -> Result<Circ2d> {
        Ok(Circ2d::new(x_axis, positive(radius)?, sense)?)
    }
    pub fn ax22d(axis: &Ax22d, radius: f64) -> Result<Circ2d> {
        Ok(Circ2d::from_ax22d(axis, positive(radius)?)?)
    }
    pub fn pnt_radius(center: &Pnt2d, radius: f64, sense: bool) -> Result<Circ2d> {
        MakeCirc2d::ax2d(&Ax2d::new(*center, Dir2d::DX), radius, sense)
    }
    /// Around the centre through the point.
    pub fn pnt_pnt(center: &Pnt2d, point: &Pnt2d, sense: bool) -> Result<Circ2d> {
        Ok(Circ2d::new(
            &Ax2d::new(*center, Dir2d::DX),
            point.distance(center),
            sense,
        )?)
    }
    /// The circle around the same centre through the point.
    pub fn circ_pnt(circ: &Circ2d, point: &Pnt2d) -> Result<Circ2d> {
        Ok(Circ2d::from_ax22d(circ.axis(), point.distance(circ.location()))?)
    }
    /// The circle at a distance outside another one.
    pub fn circ_dist(circ: &Circ2d, dist: f64) -> Result<Circ2d> {
        Ok(Circ2d::from_ax22d(circ.axis(), (circ.radius() + dist).abs())?)
    }
}

/// gce_MakeCone
pub struct MakeCone;

impl MakeCone {
    pub fn ax2(a2: &Ax2, ang: f64, radius: f64) -> Result<Cone> {
        let radius = positive(radius)?;
        if ang <= RESOLUTION || PI / 2.0 - ang <= RESOLUTION {
            return Err(Error::BadAngle);
        }
        Ok(Cone::new(Ax3::from_ax2(a2), ang, radius)?)
    }
    /// Around the line through `p1` and `p2`, through `p3`, where its reference circle lies, and `p4`.
    pub fn pnt_pnt_pnt_pnt(p1: &Pnt, p2: &Pnt, p3: &Pnt, p4: &Pnt) -> Result<Cone> {
        if p1.distance(p2) < RESOLUTION || p3.distance(p4) < RESOLUTION {
            return Err(Error::ConfusedPoints);
        }
        let d1 = Dir::from_xyz(p2.xyz() - p1.xyz())?;
        let on_axis = |p: &Pnt| -> Result<Pnt> {
            let cos = d1.dot(&Dir::from_xyz(p.xyz() - p1.xyz())?);
            Ok(Pnt::from_xyz(p1.xyz() + cos * p1.distance(p) * d1.xyz()))
        };
        let pp4 = on_axis(p4)?;
        let pp3 = on_axis(p3)?;
        let (dist13, dist14) = (pp3.distance(p1), pp4.distance(p1));
        if (dist13 - dist14).abs() < RESOLUTION {
            return Err(Error::NullAngle);
        }
        let l1 = Lin::from_pnt_dir(*p1, d1);
        let dif_rad = l1.distance(p3) - l1.distance(p4);
        let mut angle = (dif_rad / (dist13 - dist14)).atan().abs();
        if (PI / 2.0 - angle).abs() < RESOLUTION || angle.abs() < RESOLUTION {
            return Err(Error::NullRadius);
        }
        let (r1, r2) = (pp3.distance(p3), pp4.distance(p4));
        let dd1 = Dir::from_xyz(pp4.xyz() - pp3.xyz())?;
        if r1 > r2 {
            angle *= -1.0;
        }
        Ok(Cone::new(
            Ax3::from_ax2(&Ax2::new(pp3, dd1, cone_x(&dd1)?)?),
            angle,
            r1,
        )?)
    }
    /// Around the axis through two points.
    pub fn ax1_pnt_pnt(axis: &Ax1, p1: &Pnt, p2: &Pnt) -> Result<Cone> {
        let p3 = *axis.location();
        MakeCone::pnt_pnt_pnt_pnt(&p3, &Pnt::from_xyz(p3.xyz() + axis.direction().xyz()), p1, p2)
    }
    /// Around the line through two points.
    pub fn lin_pnt_pnt(axis: &Lin, p1: &Pnt, p2: &Pnt) -> Result<Cone> {
        MakeCone::ax1_pnt_pnt(axis.position(), p1, p2)
    }
    /// The parallel of a cone through the point.
    pub fn cone_pnt(cone: &Cone, p: &Pnt) -> Result<Cone> {
        let vparam = (p.xyz() - cone.location().xyz()).dot(cone.axis().direction().xyz());
        let radius = Lin::new(*cone.axis()).distance(p);
        let tan = cone.semi_angle().tan();
        let cos = cone.semi_angle().cos();
        // The point can lie on either half of the cone.
        let candidates = [radius - vparam * tan, -radius - vparam * tan];
        let allowed: Vec<f64> = candidates
            .into_iter()
            .filter(|c| *c >= -RESOLUTION)
            .map(|c| if c < 0.0 { 0.0 } else { c })
            .collect();
        let dist = |c: f64| ((c - cone.ref_radius()) * cos).abs();
        let result = match allowed[..] {
            [] => return Err(Error::NegativeRadius),
            [a, b] if dist(a) > dist(b) => b,
            [a, ..] => a,
        };
        Ok(Cone::new(*cone.position(), cone.semi_angle(), result)?)
    }
    /// The cone at a distance outside another one.
    pub fn cone_dist(cone: &Cone, dist: f64) -> Result<Cone> {
        let cos = cone.semi_angle().cos();
        if cos.abs() <= RESOLUTION {
            return Err(Error::NullAngle);
        }
        Ok(Cone::new(
            *cone.position(),
            cone.semi_angle(),
            positive(cone.ref_radius() + dist / cos)?,
        )?)
    }
    /// With the radius `r1` at `p1` and `r2` at `p2`.
    pub fn pnt_pnt(p1: &Pnt, p2: &Pnt, r1: f64, r2: f64) -> Result<Cone> {
        let dist = p1.distance(p2);
        if dist < RESOLUTION {
            return Err(Error::NullAxis);
        }
        let (r1, r2) = (positive(r1)?, positive(r2)?);
        let mut angle = ((r1 - r2) / dist).atan().abs();
        if (PI / 2.0 - angle).abs() < RESOLUTION || angle.abs() < RESOLUTION {
            return Err(Error::NullAngle);
        }
        let d1 = Dir::from_xyz(p2.xyz() - p1.xyz())?;
        if r1 > r2 {
            angle *= -1.0;
        }
        Ok(Cone::new(Ax3::from_ax2(&Ax2::new(*p1, d1, cone_x(&d1)?)?), angle, r1)?)
    }
}

/// gce_MakeCylinder
pub struct MakeCylinder;

impl MakeCylinder {
    pub fn ax2(a2: &Ax2, radius: f64) -> Result<Cylinder> {
        Ok(Cylinder::new(Ax3::from_ax2(a2), positive(radius)?)?)
    }
    pub fn ax1(axis: &Ax1, radius: f64) -> Result<Cylinder> {
        let radius = positive(radius)?;
        let d = *axis.direction();
        MakeCylinder::ax2(&Ax2::new(*axis.location(), d, cone_x(&d)?)?, radius)
    }
    pub fn circ(circ: &Circ) -> Result<Cylinder> {
        MakeCylinder::ax2(circ.position(), circ.radius())
    }
    /// Around the line through `p1` and `p2`, through `p3`.
    pub fn pnt_pnt_pnt(p1: &Pnt, p2: &Pnt, p3: &Pnt) -> Result<Cylinder> {
        if p1.distance(p2) < RESOLUTION {
            return Err(Error::ConfusedPoints);
        }
        let d1 = Dir::from_xyz(p2.xyz() - p1.xyz())?;
        MakeCylinder::ax2(
            &Ax2::new(*p1, d1, cone_x(&d1)?)?,
            Lin::from_pnt_dir(*p1, d1).distance(p3),
        )
    }
    /// The cylinder at a distance outside another one.
    pub fn cylinder_dist(cyl: &Cylinder, dist: f64) -> Result<Cylinder> {
        let mut c = *cyl;
        c.set_radius(positive(cyl.radius() + dist)?)?;
        Ok(c)
    }
    /// The cylinder around the same axis through the point.
    pub fn cylinder_pnt(cyl: &Cylinder, p: &Pnt) -> Result<Cylinder> {
        let mut c = *cyl;
        c.set_radius(Lin::new(*cyl.axis()).distance(p))?;
        Ok(c)
    }
}

/// gce_MakeDir
pub struct MakeDir;

impl MakeDir {
    /// From the first point to the second.
    pub fn pnt_pnt(p1: &Pnt, p2: &Pnt) -> Result<Dir> {
        if p1.distance(p2) <= RESOLUTION {
            return Err(Error::ConfusedPoints);
        }
        Ok(Dir::from_xyz(p2.xyz() - p1.xyz())?)
    }
    /// gce_MakeDir(gp_XYZ) and gce_MakeDir(gp_Vec)
    pub fn xyz(coord: XYZ) -> Result<Dir> {
        if coord.modulus() <= RESOLUTION {
            return Err(Error::NullVector);
        }
        Ok(Dir::from_xyz(coord)?)
    }
    /// gce_MakeDir(Xv, Yv, Zv), which compares the square of the length.
    pub fn coordinates(x: f64, y: f64, z: f64) -> Result<Dir> {
        if x * x + y * y + z * z <= RESOLUTION {
            return Err(Error::NullVector);
        }
        Ok(Dir::new(x, y, z)?)
    }
}

/// gce_MakeDir2d
pub struct MakeDir2d;

impl MakeDir2d {
    /// From the first point to the second.
    pub fn pnt_pnt(p1: &Pnt2d, p2: &Pnt2d) -> Result<Dir2d> {
        if p1.distance(p2) <= RESOLUTION {
            return Err(Error::ConfusedPoints);
        }
        Ok(Dir2d::from_xy(p2.xy() - p1.xy())?)
    }
    /// gce_MakeDir2d(gp_XY) and gce_MakeDir2d(gp_Vec2d)
    pub fn xy(coord: XY) -> Result<Dir2d> {
        if coord.modulus() <= RESOLUTION {
            return Err(Error::NullVector);
        }
        Ok(Dir2d::from_xy(coord)?)
    }
    /// gce_MakeDir2d(Xv, Yv), which compares the square of the length.
    pub fn coordinates(x: f64, y: f64) -> Result<Dir2d> {
        if x * x + y * y <= RESOLUTION {
            return Err(Error::NullVector);
        }
        Ok(Dir2d::new(x, y)?)
    }
}

/// gce_MakeElips
pub struct MakeElips;

impl MakeElips {
    pub fn ax2(a2: &Ax2, major_radius: f64, minor_radius: f64) -> Result<Elips> {
        if major_radius < minor_radius {
            return Err(Error::InvertRadius);
        }
        Ok(Elips::new(*a2, major_radius, positive(minor_radius)?)?)
    }
    /// With the point `s1` at the end of its major axis; the distance of `s2` from that axis is the minor radius.
    pub fn pnt_pnt_pnt(s1: &Pnt, s2: &Pnt, center: &Pnt) -> Result<Elips> {
        let d1 = s1.distance(center);
        if d1 < RESOLUTION {
            return Err(Error::NullAxis);
        }
        let x_axis = Dir::from_xyz(s1.xyz() - center.xyz())?;
        let d2 = Lin::from_pnt_dir(*center, x_axis).distance(s2);
        let cross = x_axis.xyz().crossed(s2.xyz() - center.xyz());
        if d1 < d2 || d2 < RESOLUTION || cross.modulus() <= RESOLUTION {
            return Err(Error::InvertAxis);
        }
        Ok(Elips::new(Ax2::new(*center, Dir::from_xyz(cross)?, x_axis)?, d1, d2)?)
    }
}

/// gce_MakeElips2d
pub struct MakeElips2d;

impl MakeElips2d {
    /// With the point `s1` at the end of its major axis; the distance of `s2` from that axis is the minor radius.
    pub fn pnt_pnt_pnt(s1: &Pnt2d, s2: &Pnt2d, center: &Pnt2d) -> Result<Elips2d> {
        let d1 = s1.distance(center);
        let x_axis = Dir2d::from_xy(s1.xy() - center.xy())?;
        let y_axis = Dir2d::from_xy(s2.xy() - center.xy())?;
        let d2 = Lin2d::new(*center, x_axis).distance(s2);
        if d1 < d2 {
            Err(Error::InvertAxis)
        } else if d2 < RESOLUTION {
            Err(Error::NullAxis)
        } else {
            Ok(Elips2d::from_ax22d(&Ax22d::new(*center, x_axis, y_axis), d1, d2)?)
        }
    }
    fn checked(major_radius: f64, minor_radius: f64) -> Result<()> {
        positive(major_radius)?;
        if major_radius < minor_radius {
            return Err(Error::InvertRadius);
        }
        Ok(())
    }
    pub fn ax2d(major_axis: &Ax2d, major_radius: f64, minor_radius: f64, sense: bool) -> Result<Elips2d> {
        MakeElips2d::checked(major_radius, minor_radius)?;
        Ok(Elips2d::new(major_axis, major_radius, minor_radius, sense)?)
    }
    pub fn ax22d(a: &Ax22d, major_radius: f64, minor_radius: f64) -> Result<Elips2d> {
        MakeElips2d::checked(major_radius, minor_radius)?;
        Ok(Elips2d::from_ax22d(a, major_radius, minor_radius)?)
    }
}

/// gce_MakeHypr
pub struct MakeHypr;

impl MakeHypr {
    /// With its vertex at `s1`; the distance of `s2` from the axis through it is the minor radius.
    pub fn pnt_pnt_pnt(s1: &Pnt, s2: &Pnt, center: &Pnt) -> Result<Hypr> {
        let vec_s1 = s1.xyz() - center.xyz();
        let vec_s2 = s2.xyz() - center.xyz();
        let dist_s1 = vec_s1.modulus();
        if dist_s1 <= RESOLUTION || vec_s2.modulus() <= RESOLUTION || s1.distance(s2) <= RESOLUTION {
            return Err(Error::ConfusedPoints);
        }
        let x_axis = Dir::from_xyz(vec_s1)?;
        let minor_dist = Lin::from_pnt_dir(*center, x_axis).distance(s2);
        let cross = x_axis.xyz().crossed(vec_s2);
        if minor_dist <= RESOLUTION || cross.modulus() <= RESOLUTION {
            return Err(Error::ColinearPoints);
        }
        Ok(Hypr::new(
            Ax2::new(*center, Dir::from_xyz(cross)?, x_axis)?,
            dist_s1,
            minor_dist,
        )?)
    }
    pub fn ax2(a2: &Ax2, major_radius: f64, minor_radius: f64) -> Result<Hypr> {
        Ok(Hypr::new(*a2, positive(major_radius)?, positive(minor_radius)?)?)
    }
}

/// gce_MakeHypr2d
pub struct MakeHypr2d;

impl MakeHypr2d {
    /// With its vertex at `s1`; the distance of `s2` from the axis through it is the minor radius.
    pub fn pnt_pnt_pnt(s1: &Pnt2d, s2: &Pnt2d, center: &Pnt2d) -> Result<Hypr2d> {
        let vec_s1 = s1.xy() - center.xy();
        let vec_s2 = s2.xy() - center.xy();
        let dist_s1 = vec_s1.modulus();
        if dist_s1 <= RESOLUTION || vec_s2.modulus() <= RESOLUTION || s1.distance(s2) <= RESOLUTION {
            return Err(Error::ConfusedPoints);
        }
        let x_axis = Dir2d::from_xy(vec_s1)?;
        let axis = Ax22d::new(*center, x_axis, Dir2d::from_xy(vec_s2)?);
        let minor_dist = Lin2d::new(*center, x_axis).distance(s2);
        if minor_dist <= RESOLUTION {
            return Err(Error::ColinearPoints);
        }
        Ok(Hypr2d::from_ax22d(&axis, dist_s1, minor_dist)?)
    }
    pub fn ax2d(major_axis: &Ax2d, major_radius: f64, minor_radius: f64, sense: bool) -> Result<Hypr2d> {
        Ok(Hypr2d::new(
            major_axis,
            positive(major_radius)?,
            positive(minor_radius)?,
            sense,
        )?)
    }
    pub fn ax22d(a: &Ax22d, major_radius: f64, minor_radius: f64) -> Result<Hypr2d> {
        Ok(Hypr2d::from_ax22d(a, positive(major_radius)?, positive(minor_radius)?)?)
    }
}

/// gce_MakeLin. The constructors from an axis or a point and a direction are [`Lin::new`] and [`Lin::from_pnt_dir`].
pub struct MakeLin;

impl MakeLin {
    /// From the first point to the second.
    pub fn pnt_pnt(p1: &Pnt, p2: &Pnt) -> Result<Lin> {
        if p1.distance(p2) >= RESOLUTION {
            Ok(Lin::from_pnt_dir(*p1, Dir::from_xyz(p2.xyz() - p1.xyz())?))
        } else {
            Err(Error::ConfusedPoints)
        }
    }
    /// The parallel through the point.
    pub fn lin_pnt(lin: &Lin, p: &Pnt) -> Lin {
        Lin::from_pnt_dir(*p, *lin.direction())
    }
}

/// gce_MakeLin2d. The constructors from an axis or a point and a direction are [`Lin2d::from_ax2d`] and [`Lin2d::new`].
pub struct MakeLin2d;

impl MakeLin2d {
    /// a x + b y + c = 0
    pub fn coefficients(a: f64, b: f64, c: f64) -> Result<Lin2d> {
        if a * a + b * b <= RESOLUTION {
            return Err(Error::NullAxis);
        }
        Ok(Lin2d::from_coefficients(a, b, c)?)
    }
    /// From the first point to the second.
    pub fn pnt_pnt(p1: &Pnt2d, p2: &Pnt2d) -> Result<Lin2d> {
        if p1.distance(p2) >= RESOLUTION {
            Ok(Lin2d::new(*p1, Dir2d::from_xy(p2.xy() - p1.xy())?))
        } else {
            Err(Error::ConfusedPoints)
        }
    }
    /// The parallel through the point.
    pub fn lin_pnt(line: &Lin2d, point: &Pnt2d) -> Lin2d {
        Lin2d::new(*point, *line.direction())
    }
    /// The parallel at the distance on the left.
    pub fn lin_dist(line: &Lin2d, dist: f64) -> Lin2d {
        let d = line.direction();
        Lin2d::new(Pnt2d::from_xy(line.location().xy() + dist * XY::new(-d.y(), d.x())), *d)
    }
}

/// gce_MakeMirror and GC_MakeMirror
pub struct MakeMirror;

impl MakeMirror {
    pub fn pnt(point: &Pnt) -> Trsf {
        Trsf::mirror_pnt(point)
    }
    pub fn ax1(axis: &Ax1) -> Trsf {
        Trsf::mirror_ax1(axis)
    }
    pub fn lin(line: &Lin) -> Trsf {
        Trsf::mirror_ax1(line.position())
    }
    pub fn pnt_dir(point: &Pnt, direc: &Dir) -> Trsf {
        Trsf::mirror_ax1(&Ax1::new(*point, *direc))
    }
    /// At the plane of the X and Y directions.
    pub fn ax2(plane: &Ax2) -> Trsf {
        Trsf::mirror_ax2(plane)
    }
    pub fn pln(plane: &Pln) -> Result<Trsf> {
        Ok(Trsf::mirror_ax2(&plane.position().ax2()?))
    }
}

fn trsf2d(set: impl FnOnce(&mut Trsf2d)) -> Trsf2d {
    let mut t = Trsf2d::default();
    set(&mut t);
    t
}

/// gce_MakeMirror2d and GC_MakeMirror2d
pub struct MakeMirror2d;

impl MakeMirror2d {
    pub fn pnt(point: &Pnt2d) -> Trsf2d {
        trsf2d(|t| t.set_mirror(point))
    }
    pub fn ax2d(axis: &Ax2d) -> Trsf2d {
        trsf2d(|t| t.set_mirror_ax2d(axis))
    }
    pub fn lin(line: &Lin2d) -> Trsf2d {
        MakeMirror2d::ax2d(line.position())
    }
    pub fn pnt_dir(point: &Pnt2d, direc: &Dir2d) -> Trsf2d {
        MakeMirror2d::ax2d(&Ax2d::new(*point, *direc))
    }
}

/// gce_MakeParab
pub struct MakeParab;

impl MakeParab {
    pub fn ax2(a2: &Ax2, focal: f64) -> Result<Parab> {
        if focal < 0.0 {
            return Err(Error::NullFocusLength);
        }
        Ok(Parab::new(*a2, focal)?)
    }
    /// From the directrix and the focus.
    pub fn ax1_pnt(d: &Ax1, f: &Pnt) -> Result<Parab> {
        Ok(Parab::from_directrix_focus(d, f)?)
    }
}

/// gce_MakeParab2d
pub struct MakeParab2d;

impl MakeParab2d {
    fn checked(focal: f64) -> Result<()> {
        if focal < 0.0 {
            return Err(Error::NullFocusLength);
        }
        Ok(())
    }
    pub fn ax22d(a: &Ax22d, focal: f64) -> Result<Parab2d> {
        MakeParab2d::checked(focal)?;
        Ok(Parab2d::from_ax22d(a, focal)?)
    }
    pub fn ax2d(mirror_axis: &Ax2d, focal: f64, sense: bool) -> Result<Parab2d> {
        MakeParab2d::checked(focal)?;
        Ok(Parab2d::new(mirror_axis, focal, sense)?)
    }
    /// From the directrix and the focus.
    pub fn ax2d_pnt(d: &Ax2d, f: &Pnt2d, sense: bool) -> Parab2d {
        Parab2d::from_directrix_focus(d, f, sense)
    }
    /// With its vertex at `center` and its focus at `s`.
    pub fn pnt_pnt(s: &Pnt2d, center: &Pnt2d, sense: bool) -> Result<Parab2d> {
        if s.distance(center) >= RESOLUTION {
            let x_axis = Dir2d::from_xy(s.xy() - center.xy())?;
            Ok(Parab2d::new(&Ax2d::new(*center, x_axis), s.distance(center), sense)?)
        } else {
            Err(Error::NullAxis)
        }
    }
}

/// gce_MakePln
pub struct MakePln;

impl MakePln {
    pub fn ax2(a2: &Ax2) -> Pln {
        Pln::new(Ax3::from_ax2(a2))
    }
    /// Through the point, across the direction.
    pub fn pnt_dir(p: &Pnt, v: &Dir) -> Pln {
        Pln::from_pnt_dir(*p, *v)
    }
    pub fn ax1(axis: &Ax1) -> Pln {
        MakePln::pnt_dir(axis.location(), axis.direction())
    }
    /// Through the first point, across the line to the second.
    pub fn pnt_pnt(p1: &Pnt, p2: &Pnt) -> Result<Pln> {
        Ok(Pln::from_pnt_dir(*p1, MakeDir::pnt_pnt(p1, p2)?))
    }
    /// a x + b y + c z + d = 0
    pub fn coefficients(a: f64, b: f64, c: f64, d: f64) -> Result<Pln> {
        if a * a + b * b + c * c <= RESOLUTION {
            return Err(Error::BadEquation);
        }
        Ok(Pln::from_coefficients(a, b, c, d)?)
    }
    /// Through three points, with the X direction from the first to the second.
    pub fn pnt_pnt_pnt(p1: &Pnt, p2: &Pnt, p3: &Pnt) -> Result<Pln> {
        let v1 = p2.xyz() - p1.xyz();
        let v2 = p3.xyz() - p1.xyz();
        let norm = v1.crossed(v2);
        if norm.modulus() < RESOLUTION {
            return Err(Error::ColinearPoints);
        }
        Ok(Pln::new(Ax3::new(*p1, Dir::from_xyz(norm)?, Dir::from_xyz(v1)?)?))
    }
    /// The parallel at the distance along the normal.
    pub fn pln_dist(pl: &Pln, dist: f64) -> Result<Pln> {
        MakePln::pln_pnt(
            pl,
            &Pnt::from_xyz(pl.location().xyz() + dist * pl.axis().direction().xyz()),
        )
    }
    /// The parallel through the point.
    pub fn pln_pnt(pl: &Pln, point: &Pnt) -> Result<Pln> {
        Ok(Pln::new(Ax3::new(
            *point,
            *pl.axis().direction(),
            *pl.x_axis().direction(),
        )?))
    }
}

/// gce_MakeRotation and GC_MakeRotation, angles in radians
pub struct MakeRotation;

impl MakeRotation {
    pub fn lin(line: &Lin, angle: f64) -> Trsf {
        Trsf::rotation(line.position(), angle)
    }
    pub fn ax1(axis: &Ax1, angle: f64) -> Trsf {
        Trsf::rotation(axis, angle)
    }
    pub fn pnt_dir(point: &Pnt, direc: &Dir, angle: f64) -> Trsf {
        Trsf::rotation(&Ax1::new(*point, *direc), angle)
    }
}

/// gce_MakeRotation2d and GC_MakeRotation2d, the angle in radians
pub struct MakeRotation2d;

impl MakeRotation2d {
    pub fn pnt(point: &Pnt2d, angle: f64) -> Trsf2d {
        trsf2d(|t| t.set_rotation(point, angle))
    }
}

/// gce_MakeScale and GC_MakeScale
pub struct MakeScale;

impl MakeScale {
    pub fn pnt(point: &Pnt, scale: f64) -> Result<Trsf> {
        let mut t = Trsf::default();
        t.set_scale(point, scale)?;
        Ok(t)
    }
}

/// gce_MakeScale2d and GC_MakeScale2d
pub struct MakeScale2d;

impl MakeScale2d {
    pub fn pnt(point: &Pnt2d, scale: f64) -> Trsf2d {
        trsf2d(|t| t.set_scale(point, scale))
    }
}

/// gce_MakeTranslation and GC_MakeTranslation
pub struct MakeTranslation;

impl MakeTranslation {
    pub fn vec(vec: &Vec3) -> Trsf {
        Trsf::translation(vec)
    }
    pub fn pnt_pnt(point1: &Pnt, point2: &Pnt) -> Trsf {
        Trsf::translation(&Vec3::from_points(point1, point2))
    }
}

/// gce_MakeTranslation2d and GC_MakeTranslation2d
pub struct MakeTranslation2d;

impl MakeTranslation2d {
    pub fn vec(vec: &Vec2d) -> Trsf2d {
        trsf2d(|t| t.set_translation(vec))
    }
    pub fn pnt_pnt(point1: &Pnt2d, point2: &Pnt2d) -> Trsf2d {
        trsf2d(|t| t.set_translation(&Vec2d::from_points(point1, point2)))
    }
}
