//! The spine of a sweep: a spline through points, the direction that stays up along it, and the frame of the
//! section at each of its places.

use std::f64::consts::PI;

use occt_approx::GeomApiInterpolate;
use occt_brepadaptor::BRepAdaptorCurve;
use occt_geom::{BSplineCurve, CurveType, GeomCurve};
use occt_gp::{gp, Ax3, Dir, Pnt, Trsf, Vec3, XY};
use occt_parallel::work;
use occt_topo::brep::tool::degenerated;
use occt_topo::{Edge, Explorer, Face, Shape, ShapeEnum};

use crate::error::{fail, Answer};
use crate::primitives::finite;
use crate::profiles::section_face;
use crate::transforms::transformed;

/// Points of a path closer than this (mm) are one.
const SPACING: f64 = 1e-4;
/// The sine of the smallest angle (1 degree) between the path and the upward direction.
const UP_ANGLE: f64 = 0.017452406;
/// How many points stand for a curved edge of a profile.
const CURVE_POINTS: usize = 33;

/// A point in a message.
pub(super) fn at(p: &Pnt) -> String {
    format!("({:.3}, {:.3}, {:.3})", p.x(), p.y(), p.z())
}

/// One place of a spine: its parameter, the point with two derivatives, and the frame of the section there.
#[derive(Clone, Copy, Debug)]
pub(super) struct Station {
    pub u: f64,
    pub p: Pnt,
    pub d1: Vec3,
    pub d2: Vec3,
    /// Along the path, upwards across it, and to the right: the Z, Y and X of the profile.
    pub along: Dir,
    pub up: Dir,
    pub right: Dir,
}

impl Station {
    /// The place `u` of `curve`, with `up` as the upward direction there.
    pub fn upright(curve: &impl GeomCurve, u: f64, up: &Vec3) -> Answer<Station> {
        let here = curve.d2(u)?;
        if here.d1.magnitude() <= 1e-12 {
            fail!("the spine has a cusp (zero tangent) near {}", at(&here.p));
        }
        let along = Dir::from_vec(here.d1)?;
        if up.magnitude() <= 0.5 {
            fail!("the `up` directions turn too fast near {}", at(&here.p));
        }
        let up = up.divided(up.magnitude());
        let across = up - Vec3::from_dir(&along) * up.dot(&Vec3::from_dir(&along));
        if across.magnitude() < UP_ANGLE {
            fail!(
                "the path runs parallel to `up` near {}; give an `up` the path never runs along there",
                at(&here.p)
            );
        }
        let up = Dir::from_vec(across)?;
        Ok(Station {
            u,
            p: here.p,
            d1: here.d1,
            d2: here.d2,
            along,
            up,
            right: up.crossed(&along)?,
        })
    }

    pub fn moved(&self, by: &Trsf) -> Station {
        Station {
            u: self.u,
            p: self.p.transformed(by),
            d1: self.d1.transformed(by),
            d2: self.d2.transformed(by),
            along: self.along.transformed(by),
            up: self.up.transformed(by),
            right: self.right.transformed(by),
        }
    }

    /// The curvature of the path (1/mm), towards the centre of the bend, on the X and Y of the profile.
    pub fn bend(&self) -> XY {
        let speed = self.d1.square_magnitude();
        let bend = (self.d1.crossed(&self.d2).crossed(&self.d1)).divided(speed * speed);
        XY::new(
            bend.dot(&Vec3::from_dir(&self.right)),
            bend.dot(&Vec3::from_dir(&self.up)),
        )
    }
}

/// The profile of a sweep: a flat face at z = 0 with one outline.
pub(super) struct Profile {
    outline: Shape,
    /// Points on the outline, those farthest out in X and in Y among them. What is linear over the profile is
    /// largest at one of them: for a polygon exactly, for a circle or an ellipse along X and Y (every bend of
    /// a segment path), else but for the sag between two of them.
    points: Vec<XY>,
}

impl Profile {
    pub fn new(s: &Shape) -> Answer<Profile> {
        let face = section_face(s)?;
        let outlines: Vec<Shape> = Explorer::find(&face, ShapeEnum::Wire).collect();
        let [outline] = &outlines[..] else {
            fail!("the profile must be a single closed outline (no holes)");
        };
        Ok(Profile {
            outline: outline.clone(),
            points: outline_points(&face)?,
        })
    }

    /// The outline at a station.
    pub fn at(&self, s: &Station) -> Answer<Shape> {
        let mut seat = Trsf::default();
        let ground = Ax3::from_ax2(&gp::XOY);
        seat.set_displacement(&ground, &Ax3::new(s.p, s.along, s.right)?);
        transformed(&self.outline, &seat)
    }

    /// How far the profile reaches towards a bend, as a part of its radius. From 1 on the sweep folds.
    pub fn reach_into(&self, bend: XY) -> f64 {
        self.points.iter().map(|q| q.dot(bend)).fold(0.0, f64::max)
    }

    /// How far (mm) the profile reaches from its origin.
    pub fn reach(&self) -> f64 {
        self.points.iter().map(|q| q.modulus()).fold(0.0, f64::max)
    }

    /// An error when the profile folds at the station.
    pub fn require_no_fold(&self, s: &Station) -> Answer<()> {
        let bend = s.bend();
        let reach = self.reach_into(bend);
        if reach >= FOLDS {
            let radius = 1.0 / bend.modulus();
            fail!(
                "the sweep folds on itself near {}: the path bends at radius {} mm there but the profile reaches \
                 {} mm toward the bend",
                at(&s.p),
                four_digits(radius),
                four_digits(reach * radius)
            );
        }
        Ok(())
    }
}

/// From this reach into a bend on (a part of its radius) a sweep folds.
pub(super) const FOLDS: f64 = 1.0 - 1e-9;

/// `v` with four digits that count, as C's `%.4g` writes it.
fn four_digits(v: f64) -> String {
    let rounded = format!("{v:.3e}");
    let Some((digits, power)) = rounded.split_once('e') else {
        return rounded;
    };
    let whole = |s: &str| match s.contains('.') {
        true => s.trim_end_matches('0').trim_end_matches('.').to_string(),
        false => s.to_string(),
    };
    match power.parse::<i32>() {
        Ok(power @ -4..4) => whole(&format!("{v:.*}", (3 - power) as usize)),
        Ok(power) => format!(
            "{}e{}{:02}",
            whole(digits),
            if power < 0 { '-' } else { '+' },
            power.abs()
        ),
        Err(_) => rounded,
    }
}

fn outline_points(face: &Face) -> Answer<Vec<XY>> {
    let mut out = Vec::new();
    for edge in Explorer::find(face, ShapeEnum::Edge) {
        work::tick();
        let edge = Edge::from_shape_unchecked(edge);
        if degenerated(&edge) {
            continue;
        }
        let curve = BRepAdaptorCurve::new(&edge)?;
        let (from, to) = (curve.first_parameter(), curve.last_parameter());
        let mut add = |u: f64| -> Answer<()> {
            let p = curve.d0(u)?;
            out.push(XY::new(p.x(), p.y()));
            Ok(())
        };
        let kind = curve.get_type();
        let n = if kind == CurveType::Line {
            2
        } else {
            CURVE_POINTS
        };
        for k in 0..n {
            work::tick();
            add(from + (to - from) * k as f64 / (n - 1) as f64)?;
        }
        // These are centre + cos(u) major + sin(u) minor.
        let (major, minor) = match kind {
            CurveType::Circle => {
                let c = curve.circle()?;
                let axis = |d: &Dir| Vec3::from_dir(d) * c.radius();
                (axis(c.x_axis().direction()), axis(c.y_axis().direction()))
            }
            CurveType::Ellipse => {
                let e = curve.ellipse()?;
                (
                    Vec3::from_dir(e.x_axis().direction()) * e.major_radius(),
                    Vec3::from_dir(e.y_axis().direction()) * e.minor_radius(),
                )
            }
            _ => continue,
        };
        for u in [minor.x().atan2(major.x()), minor.y().atan2(major.y())] {
            for u in [u, u + PI] {
                let u = from + (u - from).rem_euclid(2.0 * PI);
                if u <= to {
                    add(u)?;
                }
            }
        }
    }
    if out.is_empty() {
        fail!("the profile has no boundary");
    }
    Ok(out)
}

/// The smooth (C2) cubic through `points` at `params`. A closed one has a parameter more, that of the first
/// point when it comes round again. `ends`: the derivatives at both ends, or else what the points give.
pub(super) fn spline_through(
    points: &[Pnt],
    params: &[f64],
    closed: bool,
    ends: Option<&[Vec3; 2]>,
) -> Answer<BSplineCurve> {
    let mut fit = GeomApiInterpolate::with_parameters(points, params, closed, 1e-9)?;
    if let Some([start, end]) = ends {
        fit.load_ends(start, end, false)?;
    }
    fit.perform()?;
    if !fit.is_done() {
        fail!("could not fit a smooth spine through the points");
    }
    Ok(fit.curve()?)
}

/// The points of a path, and their distance along the chords, which is their parameter on the spine. A loop
/// has one parameter more, at its end.
pub(super) struct PointPath {
    pub points: Vec<Pnt>,
    pub params: Vec<f64>,
    pub closed: bool,
}

impl PointPath {
    pub fn new(numbers: &[f64], closed: bool) -> Answer<PointPath> {
        let (points, []) = numbers.as_chunks::<3>() else {
            fail!("malformed point buffer");
        };
        match closed {
            true if points.len() < 3 => fail!("a closed path needs at least 3 points"),
            false if points.len() < 2 => fail!("an open path needs at least 2 points"),
            _ => {}
        }
        if let Some(i) = points.iter().position(|p| !finite(p)) {
            fail!("point {i} is not finite");
        }
        let points: Vec<Pnt> = points.iter().map(|&[x, y, z]| Pnt::new(x, y, z)).collect();
        let n = points.len();
        let mut params = vec![0.0];
        for i in 1..n + usize::from(closed) {
            work::tick();
            let step = points[i - 1].distance(&points[i % n]);
            if step < SPACING {
                fail!("points {} and {} coincide", i - 1, i % n);
            }
            params.push(params[i - 1] + step);
        }
        Ok(PointPath {
            points,
            params,
            closed,
        })
    }

    pub fn spine(&self) -> Answer<BSplineCurve> {
        spline_through(&self.points, &self.params, self.closed, None)
    }

    /// An error for a loop whose points lie on one line: it runs back along itself.
    pub fn require_no_line(&self) -> Answer<()> {
        let first = self.points[0];
        let from_first = |p: &Pnt| Vec3::from_points(&first, p);
        let farther = |a: Vec3, b: Vec3| if b.magnitude() > a.magnitude() { b } else { a };
        let axis = (self.points.iter().map(from_first)).fold(Vec3::default(), farther);
        let off = |p: &Pnt| from_first(p).crossed(&axis).magnitude() / axis.magnitude();
        if self.closed && !self.points.iter().any(|p| off(p) >= SPACING) {
            fail!("the points of a closed path are collinear");
        }
        Ok(())
    }

    /// How long a lap of the loop is.
    fn lap(&self) -> f64 {
        self.params[self.params.len() - 1] - self.params[0]
    }
}

/// The upward direction along a path: one everywhere, or one for each point. Between two points it follows the
/// cubic that has the slope from the point before to the one behind (Catmull-Rom).
pub(super) struct UpField<'a> {
    path: &'a PointPath,
    ups: Vec<Vec3>,
}

impl<'a> UpField<'a> {
    pub fn new(numbers: &[f64], path: &'a PointPath) -> Answer<UpField<'a>> {
        let n = path.points.len();
        let ups = match numbers.as_chunks::<3>() {
            (ups, []) if ups.len() == 1 || ups.len() == n => ups,
            _ => fail!("`up` needs one direction, or one per point"),
        };
        let mut units = Vec::with_capacity(ups.len());
        for &[x, y, z] in ups {
            work::tick();
            let up = Vec3::new(x, y, z);
            let length = up.magnitude();
            if !length.is_finite() || length <= 1e-12 {
                fail!("`up` must be a finite, non-zero direction");
            }
            units.push(up.divided(length));
        }
        for i in 1..units.len() + usize::from(path.closed && units.len() > 1) {
            work::tick();
            if units[i - 1].dot(&units[i % units.len()]) < 0.0 {
                fail!(
                    "the `up` directions at points {} and {} differ by more than 90 degrees",
                    i - 1,
                    i % units.len()
                );
            }
        }
        Ok(UpField { path, ups: units })
    }

    /// The parameter and the direction of point `i`. Before the first and behind the last point a loop goes on
    /// and an open path stays where it is.
    fn point(&self, i: isize) -> (f64, Vec3) {
        let n = self.ups.len() as isize;
        if self.path.closed {
            let (lap, k) = (i.div_euclid(n), i.rem_euclid(n) as usize);
            (
                self.path.params[k] + lap as f64 * self.path.lap(),
                self.ups[k],
            )
        } else {
            let k = i.clamp(0, n - 1) as usize;
            (self.path.params[k], self.ups[k])
        }
    }

    fn slope(&self, i: isize) -> Vec3 {
        let ((from, a), (to, b)) = (self.point(i - 1), self.point(i + 1));
        if to > from {
            (b - a).divided(to - from)
        } else {
            Vec3::default()
        }
    }

    /// The direction at `u`, not of length 1 between two points. In a loop `u` may go on into the next lap.
    pub fn at(&self, u: f64) -> Vec3 {
        if let [everywhere] = self.ups[..] {
            return everywhere;
        }
        let params = &self.path.params;
        let u = match params.last() {
            Some(end) if self.path.closed && u > *end => u - self.path.lap(),
            _ => u,
        };
        let i = params
            .partition_point(|p| *p <= u)
            .clamp(1, params.len() - 1) as isize
            - 1;
        let ((t0, a), (t1, b)) = (self.point(i), self.point(i + 1));
        let h = t1 - t0;
        let s = ((u - t0) / h).clamp(0.0, 1.0);
        let (s2, s3) = (s * s, s * s * s);
        a * (2.0 * s3 - 3.0 * s2 + 1.0)
            + self.slope(i) * (h * (s3 - 2.0 * s2 + s))
            + b * (-2.0 * s3 + 3.0 * s2)
            + self.slope(i + 1) * (h * (s3 - s2))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::context::{new_ctx, Digests};

    const DIGESTS: Digests = Digests {
        mesh_key: |_, _| false,
        face_key: |_| [0; 32],
    };

    #[test]
    fn four_digits_are_those_of_c() {
        let of_c = [
            (28.0, "28"),
            (30.000000000000004, "30"),
            (0.12344, "0.1234"),
            (0.000123456, "0.0001235"),
            (0.0000123456, "1.235e-05"),
            (99.996, "100"),
            (9999.6, "1e+04"),
            (1234567.0, "1.235e+06"),
            (1e100, "1e+100"),
        ];
        for (v, text) in of_c {
            work::tick();
            assert_eq!(four_digits(v), text);
        }
    }

    fn square_path(closed: bool) -> PointPath {
        let corners = [10., 0., 0., 0., 10., 0., -10., 0., 5., 0., -10., 0.];
        PointPath::new(&corners, closed).unwrap()
    }

    #[test]
    fn up_is_as_given_at_every_point_and_smooth_between_them() {
        let ups = [0., 0., 1., 0.5, 0., 1., 0., 0.8, 1., -0.3, 0., 1.];
        for closed in [false, true] {
            let path = square_path(closed);
            let up = UpField::new(&ups, &path).unwrap();
            let far = |a: Vec3, b: Vec3| (a - b).magnitude();
            for (k, u) in path.params.iter().enumerate() {
                work::tick();
                let [x, y, z] = ups.as_chunks::<3>().0[k % 4];
                let given = Vec3::new(x, y, z).normalized().unwrap();
                assert!(far(up.at(*u), given) < 1e-15, "point {k}");
                // The slope before and behind it.
                let h = 1e-6;
                if closed || (1..3).contains(&k) {
                    let lap = if k == 0 { path.lap() } else { 0.0 };
                    let before = up.at(u + lap) - up.at(u + lap - h);
                    let behind = up.at(u + h) - up.at(*u);
                    assert!(far(before, behind) < 1e-10, "point {k}");
                }
            }
        }
    }

    #[test]
    fn a_loop_goes_on_into_its_next_lap() {
        let path = square_path(true);
        let up =
            UpField::new(&[0., 0., 1., 0.5, 0., 1., 0., 0.8, 1., -0.3, 0., 1.], &path).unwrap();
        let apart = up.at(3.0 + path.lap()) - up.at(3.0);
        assert!(apart.magnitude() < 1e-14);
    }

    #[test]
    fn senseless_paths_and_directions_are_refused() {
        let why = |points: &[f64], closed, ups: &[f64]| {
            let path = PointPath::new(points, closed).and_then(|path| {
                path.require_no_line()?;
                UpField::new(ups, &path).map(drop)
            });
            format!("{:?}", path.err())
        };
        let up = [0., 0., 1.];
        assert!(why(&[0., 0., 0.], false, &up).contains("at least 2 points"));
        assert!(why(&[0., 0., 0., 1., 0., 0.], true, &up).contains("at least 3 points"));
        assert!(why(&[0., 0., 0., 1e-5, 0., 0.], false, &up).contains("points 0 and 1 coincide"));
        assert!(why(&[0., 0., 0., f64::NAN, 0., 0.], false, &up).contains("point 1 is not finite"));
        let line = [0., 0., 0., 1., 1., 1., 3., 3., 3.];
        assert!(why(&line, true, &up).contains("collinear"));
        assert_eq!(why(&line, false, &up), "None");
        assert!(why(&line, false, &[0.; 3]).contains("non-zero direction"));
        assert!(why(&line, false, &[1.; 6]).contains("one per point"));
        let turned = [0., 0., 1., 0., 0., 1., 0., 0., -1.];
        assert!(why(&line, false, &turned).contains("points 1 and 2 differ by more than 90"));
    }

    #[test]
    fn a_profile_reaches_into_a_bend_as_far_as_its_outline_goes() {
        let mut ctx = new_ctx(DIGESTS);
        let ellipse = ctx.pin_mut().profile_ellipse(5.0, 2.0).unwrap();
        let ellipse = Profile::new(ctx.at(ellipse).unwrap()).unwrap();
        for (bend, reach) in [((0.1, 0.0), 0.5), ((0.0, -0.1), 0.2), ((0.0, 0.0), 0.0)] {
            let into = ellipse.reach_into(XY::new(bend.0, bend.1));
            assert!((into - reach).abs() < 1e-15, "{bend:?}: {into}");
        }
        assert!((ellipse.reach() - 5.0).abs() < 1e-14);
    }

    #[test]
    fn the_bend_points_to_the_centre() {
        // Round the Z axis on a circle of 4 mm, seen from the place (4, 0): the centre is to the left.
        let here = Station {
            u: 0.0,
            p: Pnt::new(4.0, 0.0, 0.0),
            d1: Vec3::new(0.0, 12.0, 0.0),
            d2: Vec3::new(-36.0, 7.0, 0.0),
            along: gp::DY,
            up: gp::DZ,
            right: gp::DX,
        };
        let bend = here.bend();
        assert!((bend.x() + 0.25).abs() < 1e-15 && bend.y() == 0.0);
    }
}
