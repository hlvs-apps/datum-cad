//! The construction plane: where a point is when there is nothing under the pointer.
//!
//! The grid on it ends where pointing at it would be guessing: towards the horizon, and where
//! the plane is seen edge on. [`Plane::meet`] gives points just as far as the grid is drawn.

use datum_view_proto::NamedView;

use super::camera::View;
use super::math::*;

/// The sine of the angle between the line of sight and the plane below which nobody can tell
/// where on the plane they point, and that from which on the grid is drawn in full.
pub const FLAT: [f64; 2] = [0.05, 0.16];

/// The grid begins to fade this many times farther away than what is looked at, and ends there.
pub const FAR: [f64; 2] = [5.0, 14.0];

/// So many points at least between two lines.
const CLOSEST: f64 = 10.0;

/// A plane with a place and axes of its own. `u x v` points to its upper side.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Plane {
    pub origin: Vec3,
    pub u: Vec3,
    pub v: Vec3,
}

/// The planes one knows from standing in front of a drawing board: `x` to the right, `y` up.
const VIEWS: [(NamedView, [Vec3; 2]); 6] = [
    (NamedView::Top, [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]]),
    (NamedView::Front, [[1.0, 0.0, 0.0], [0.0, 0.0, 1.0]]),
    (NamedView::Right, [[0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]),
    (NamedView::Bottom, [[1.0, 0.0, 0.0], [0.0, -1.0, 0.0]]),
    (NamedView::Back, [[-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]]),
    (NamedView::Left, [[0.0, -1.0, 0.0], [0.0, 0.0, 1.0]]),
];

impl Plane {
    /// The plane of a standard view; `None` for the view from the corner, which has none.
    pub fn of_view(view: NamedView, origin: Vec3) -> Option<Plane> {
        let (_, [u, v]) = VIEWS.into_iter().find(|(name, _)| *name == view)?;
        Some(Plane { origin, u, v })
    }

    /// With this normal (a unit vector): the plane of a standard view if it is one, else one
    /// with a level `u`.
    pub fn facing(normal: Vec3, origin: Vec3) -> Plane {
        let same = VIEWS
            .into_iter()
            .map(|(_, [u, v])| Plane { origin, u, v })
            .find(|p| dot(p.normal(), normal) > 1.0 - 1e-12);
        same.unwrap_or_else(|| {
            let u = unit(cross([0.0, 0.0, 1.0], normal)).unwrap_or([1.0, 0.0, 0.0]);
            Plane {
                origin,
                u,
                v: cross(normal, u),
            }
        })
    }

    /// Which standard view has this plane facing the viewer best. `now` stays while it is
    /// nearly as good: a plane that changes at every move of the hand is no help.
    pub fn best(back: Vec3, now: NamedView) -> NamedView {
        let faces = |view: NamedView| {
            Plane::of_view(view, [0.0; 3]).map_or(f64::MIN, |p| dot(p.normal(), back))
        };
        let best = VIEWS
            .into_iter()
            .map(|(view, _)| view)
            .reduce(|a, b| if faces(b) > faces(a) { b } else { a })
            .unwrap_or(now);
        if faces(best) > faces(now) + 0.12 {
            best
        } else {
            now
        }
    }

    pub fn normal(&self) -> Vec3 {
        cross(self.u, self.v)
    }

    /// `u`, `v` and the normal.
    pub fn axes(&self) -> [Vec3; 3] {
        [self.u, self.v, self.normal()]
    }

    /// Whether its axes are X, Y and Z, in whatever order and sense.
    pub fn is_level(&self) -> bool {
        self.axes()
            .iter()
            .all(|a| a.iter().any(|c| c.abs() > 1.0 - 1e-9))
    }

    /// Which axis a direction runs along: X, Y or Z, on a slanted plane one of its own.
    pub fn axis_of(&self, dir: Vec3) -> Option<usize> {
        let axes = match self.is_level() {
            true => [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            false => self.axes(),
        };
        (axes.iter()).position(|a| dot(*a, dir).abs() > 1.0 - 1e-9)
    }

    /// In its own coordinates: along `u`, along `v`, above it.
    pub fn local(&self, p: Vec3) -> Vec3 {
        let d = sub(p, self.origin);
        self.axes().map(|a| dot(d, a))
    }

    pub fn point(&self, [x, y, z]: Vec3) -> Vec3 {
        let [u, v, n] = self.axes();
        along(along(along(self.origin, u, x), v, y), n, z)
    }

    /// The crossing of the grid nearest to a point of the plane.
    pub fn crossing(&self, p: Vec3, spacing: f64) -> Vec3 {
        let [x, y, z] = self.local(p);
        self.point([stepped(x, spacing), stepped(y, spacing), z])
    }

    /// Seen from the side as a line: no place on it can be pointed at.
    pub fn is_edge_on(&self, view: &View) -> bool {
        dot(self.normal(), view.back).abs() < FLAT[0]
    }

    /// What the pointer means on the plane. `None` where the grid is not drawn any more.
    pub fn meet(&self, view: &View, pos: [f64; 2], size: [f64; 2]) -> Option<Vec3> {
        let ray = view.ray(pos, size);
        let n = self.normal();
        let down = dot(ray.dir, n);
        if down.abs() < FLAT[0] {
            return None;
        }
        let t = dot(sub(self.origin, ray.origin), n) / down;
        let p = ray.at(t);
        let too_far = view.perspective && view.depth(p) > FAR[1] * view.distance();
        (t > ray.t_min && !too_far).then_some(p)
    }
}

/// The nearest whole number of steps.
pub fn stepped(x: f64, step: f64) -> f64 {
    // Steps of 0.1 are no binary fractions: as a quotient 0.3 comes out as 0.3.
    if step < 1.0 {
        let per = (1.0 / step).round();
        (x * per).round() / per
    } else {
        (x / step).round() * step
    }
}

/// The distance between two lines of the grid, mm: 0.1, 1, 10, 100, …, so that they stand clear
/// of each other where one looks.
pub fn spacing(view: &View, size: [f64; 2]) -> f64 {
    let mm = CLOSEST * view.height / size[1].max(1.0);
    let mut s = 0.1;
    while s < mm && s < 1e6 {
        s = if s < 1.0 { 1.0 } else { s * 10.0 };
    }
    s
}
