//! The orbit camera: a turntable with Z up, orthographic or perspective.
//!
//! The view is kept as its three axes plus the point looked at and the picture height, all
//! in `f64`. Screen positions are in points from the top left corner of the view.

use datum_view_proto::{Camera, NamedView, Pose};

use super::math::*;

/// Vertical opening angle of the perspective view. Narrow, so parts keep their proportions.
const FOV_DEG: f64 = 32.0;

/// Dragging over the whole height of the view turns it by this much.
const ORBIT_DEG_PER_POINT: f64 = 0.4;

/// So many times as fast as it is turned, a tilted model stands up.
const STAND_UP: f64 = 2.0;

/// Room left around a framed model.
pub const FIT_MARGIN: f64 = 1.14;

const MOVE_SECONDS: f64 = 0.32;

/// Where the camera stands and what it looks at.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct View {
    /// Unit, to the right of the picture.
    pub right: Vec3,
    /// Unit, up in the picture.
    pub up: Vec3,
    /// Unit, towards the viewer.
    pub back: Vec3,
    pub target: Vec3,
    /// Height of the picture at the target, mm.
    pub height: f64,
    pub perspective: bool,
}

/// So many points along the edges of the picture are under something else.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Covered {
    pub left: f32,
    pub right: f32,
    pub top: f32,
}

impl Covered {
    /// The free part of a picture of this `size`: its corner, and how wide and high it is.
    fn free(&self, size: [f64; 2]) -> ([f64; 2], [f64; 2]) {
        let [left, right, top] = [self.left, self.right, self.top].map(f64::from);
        let high = (size[1] - top).max(0.5 * size[1]);
        let wide = (size[0] - left - right).max(0.3 * size[0]);
        // Too much is covered: what is taken for free then lies between both sides all the same.
        let x = 0.5 * (size[0] + left - right - wide);
        ([x, size[1] - high], [wide, high])
    }

    /// The middle of that, where [`View::frame`] puts things.
    pub fn middle(&self, size: [f64; 2]) -> [f64; 2] {
        let (at, free) = self.free(size);
        [0, 1].map(|k| at[k] + 0.5 * free[k])
    }
}

/// `origin + t * dir` with `dir` a unit vector and `t >= t_min`.
#[derive(Clone, Copy, Debug)]
pub struct Ray {
    pub origin: Vec3,
    pub dir: Vec3,
    pub t_min: f64,
}

impl Ray {
    pub fn at(&self, t: f64) -> Vec3 {
        along(self.origin, self.dir, t)
    }

    /// The same line where everything stands like `pose`, with the same `t`.
    pub fn moved(&self, pose: &Pose) -> Ray {
        Ray {
            origin: pose.point(self.origin),
            dir: pose.direction(self.dir),
            t_min: self.t_min,
        }
    }
}

fn tan_half_fov() -> f64 {
    (0.5 * FOV_DEG).to_radians().tan()
}

/// Turn to the side and lift over the horizon, radians. At 0/0 the camera looks from -Y.
fn axes(yaw: f64, pitch: f64) -> (Vec3, Vec3, Vec3) {
    let (sy, cy) = yaw.sin_cos();
    let (sp, cp) = pitch.sin_cos();
    let right = [cy, sy, 0.0];
    let back = [cp * sy, -cp * cy, sp];
    (right, cross(back, right), back)
}

/// Yaw and pitch to look from direction `from` (need not be unit) with Z up.
fn angles_from(from: Vec3) -> (f64, f64) {
    let flat = from[0].hypot(from[1]);
    if flat < 1e-9 {
        // Straight from above or below: +X to the right.
        return (0.0, std::f64::consts::FRAC_PI_2.copysign(from[2]));
    }
    (from[0].atan2(-from[1]), from[2].atan2(flat))
}

/// Where a standard view looks from.
pub fn direction(view: NamedView) -> Vec3 {
    match view {
        NamedView::Iso => [1.0, -1.0, 1.0],
        NamedView::Front => [0.0, -1.0, 0.0],
        NamedView::Back => [0.0, 1.0, 0.0],
        NamedView::Left => [-1.0, 0.0, 0.0],
        NamedView::Right => [1.0, 0.0, 0.0],
        NamedView::Top => [0.0, 0.0, 1.0],
        NamedView::Bottom => [0.0, 0.0, -1.0],
    }
}

/// The standard view that looks from `from`, if one does.
pub fn side(from: Vec3) -> Option<NamedView> {
    use NamedView::*;
    let from = unit(from)?;
    [Top, Front, Right, Bottom, Back, Left]
        .into_iter()
        .find(|v| dot(direction(*v), from) > 1.0 - 1e-9)
}

impl Default for View {
    fn default() -> Self {
        let (right, up, back) = {
            let (y, p) = angles_from(direction(NamedView::Iso));
            axes(y, p)
        };
        View {
            right,
            up,
            back,
            target: [0.0; 3],
            height: 100.0,
            perspective: false,
        }
    }
}

impl View {
    /// The same picture size and target, looked at from `from` with Z up.
    pub fn looking_from(self, from: Vec3) -> View {
        let (yaw, pitch) = angles_from(from);
        let (right, up, back) = axes(yaw, pitch);
        View {
            right,
            up,
            back,
            ..self
        }
    }

    /// The same camera where everything stands like `pose`: what stood in front of it and was
    /// moved along is seen in the same place.
    pub fn moved(&self, pose: &Pose) -> View {
        View {
            right: pose.direction(self.right),
            up: pose.direction(self.up),
            back: pose.direction(self.back),
            target: pose.point(self.target),
            ..*self
        }
    }

    /// Eye to target. Also kept for the orthographic view, so switching the projection
    /// shows the same picture.
    pub fn distance(&self) -> f64 {
        self.height / (2.0 * tan_half_fov())
    }

    pub fn eye(&self) -> Vec3 {
        along(self.target, self.back, self.distance())
    }

    pub fn to_camera(self) -> Camera {
        Camera {
            eye: self.eye(),
            target: self.target,
            up: self.up,
            height: self.height,
            perspective: self.perspective,
        }
    }

    /// `None` when the camera has no direction or size. The opening angle is fixed, so the
    /// eye is moved along its line of sight until `height` is right.
    pub fn from_camera(c: &Camera) -> Option<View> {
        if !finite(c.eye) || !finite(c.target) || !finite(c.up) || !c.height.is_finite() {
            return None;
        }
        let back = unit(sub(c.eye, c.target))?;
        if c.height <= 0.0 {
            return None;
        }
        let (right, up) = match unit(cross(c.up, back)) {
            Some(right) => (right, cross(back, right)),
            // `up` along the line of sight says nothing.
            None => {
                let v = View::default().looking_from(back);
                (v.right, v.up)
            }
        };
        Some(View {
            right,
            up,
            back,
            target: c.target,
            height: c.height,
            perspective: c.perspective,
        })
    }

    /// Yaw and pitch, unless the view is rolled.
    fn angles(&self) -> Option<(f64, f64)> {
        (self.right[2].abs() < 1e-6 && self.up[2] > -1e-6).then(|| {
            (
                self.right[1].atan2(self.right[0]),
                self.back[2].atan2(self.up[2].max(0.0)),
            )
        })
    }

    /// Distance in front of the eye.
    pub fn depth(&self, p: Vec3) -> f64 {
        dot(sub(self.eye(), p), self.back)
    }

    /// How many mm one point of the screen covers at `p`.
    pub fn mm_per_point(&self, p: Vec3, size: [f64; 2]) -> f64 {
        let h = if self.perspective {
            2.0 * self.depth(p).max(0.0) * tan_half_fov()
        } else {
            self.height
        };
        h / size[1].max(1.0)
    }

    /// The line of sight through a screen position.
    pub fn ray(&self, pos: [f64; 2], size: [f64; 2]) -> Ray {
        let k = self.height / size[1].max(1.0);
        let x = (pos[0] - 0.5 * size[0]) * k;
        let y = (0.5 * size[1] - pos[1]) * k;
        let on_target = along(along(self.target, self.right, x), self.up, y);
        if self.perspective {
            let eye = self.eye();
            Ray {
                origin: eye,
                dir: unit(sub(on_target, eye)).unwrap_or(scale(self.back, -1.0)),
                t_min: 0.0,
            }
        } else {
            Ray {
                origin: on_target,
                dir: scale(self.back, -1.0),
                t_min: -1e30,
            }
        }
    }

    /// Where `p` is on the screen; `None` behind the eye.
    pub fn project(&self, p: Vec3, size: [f64; 2]) -> Option<[f64; 2]> {
        let k = self.mm_per_point(p, size);
        if k <= 1e-12 {
            return None;
        }
        // In perspective the target and p are seen from the same eye, so offsets from the
        // line of sight are what counts; the target lies on it.
        let d = sub(p, self.target);
        Some([
            0.5 * size[0] + dot(d, self.right) / k,
            0.5 * size[1] - dot(d, self.up) / k,
        ])
    }

    /// Turn the model under a drag, around `pivot`, which stays where it is on the screen. Z stays
    /// up, and it stops where one looks straight from above or below. A model that was left
    /// tilted, by [`View::tumble`] or by an agent's exact camera, stands up again on the way.
    pub fn orbit(&mut self, drag: [f64; 2], pivot: Vec3) {
        let k = ORBIT_DEG_PER_POINT.to_radians();
        let seen = self.seen(pivot);
        let (yaw, pitch, roll) = match self.angles() {
            Some((yaw, pitch)) => (yaw, pitch, 0.0),
            None => {
                let (yaw, pitch) = angles_from(self.back);
                let (right, up, _) = axes(yaw, pitch);
                let roll = dot(self.right, up).atan2(dot(self.right, right));
                (yaw, pitch, roll)
            }
        };
        // The model goes with the pointer also while it is tilted.
        let (s, c) = roll.sin_cos();
        let aside = drag[0] * c + drag[1] * s;
        let down = drag[1] * c - drag[0] * s;
        let top = std::f64::consts::FRAC_PI_2;
        let (right, up, back) = axes(yaw - aside * k, (pitch + down * k).clamp(-top, top));
        let less = STAND_UP * k * drag[0].hypot(drag[1]);
        let (s, c) = (roll.signum() * (roll.abs() - less).max(0.0)).sin_cos();
        self.right = add(scale(right, c), scale(up, s));
        self.up = add(scale(up, c), scale(right, -s));
        self.back = back;
        self.put(pivot, seen);
    }

    /// Turn the model as Rhino does, freely: a drag to the side turns it about the upright axis of
    /// the screen, one up or down about the level one, both through `pivot`. It can be tilted and
    /// turned upside down, and nothing stops it.
    pub fn tumble(&mut self, drag: [f64; 2], pivot: Vec3) {
        let axis = add(scale(self.right, -drag[1]), scale(self.up, -drag[0]));
        // Both at once are one turn about the line across the drag, so neither goes first.
        let Some(axis) = unit(axis) else {
            return;
        };
        let angle = ORBIT_DEG_PER_POINT.to_radians() * drag[0].hypot(drag[1]);
        let seen = self.seen(pivot);
        let turned = |v: Vec3| rotate(v, axis, angle);
        // Made square again each time, or a long drag would add up what is rounded off.
        let right = unit(turned(self.right)).unwrap_or(self.right);
        let up = unit(cross(turned(self.back), right)).unwrap_or(self.up);
        (self.right, self.up, self.back) = (right, up, cross(right, up));
        self.put(pivot, seen);
    }

    /// `p` from the target, along the axes of the view.
    fn seen(&self, p: Vec3) -> Vec3 {
        let d = sub(p, self.target);
        [self.right, self.up, self.back].map(|axis| dot(d, axis))
    }

    /// Move the target so that `p` is [`View::seen`] there.
    fn put(&mut self, p: Vec3, seen: Vec3) {
        self.target = along(
            along(along(p, self.right, -seen[0]), self.up, -seen[1]),
            self.back,
            -seen[2],
        );
    }

    /// The point at a position of the screen that is as deep in the picture as `p`.
    pub fn level_with(&self, p: Vec3, pos: [f64; 2], size: [f64; 2]) -> Vec3 {
        let ray = self.ray(pos, size);
        ray.at(dot(sub(p, ray.origin), self.back) / dot(ray.dir, self.back))
    }

    /// Move the model with a drag; `grabbed` stays under the pointer.
    pub fn pan(&mut self, drag: [f64; 2], grabbed: Vec3, size: [f64; 2]) {
        let k = self.mm_per_point(grabbed, size);
        self.target = along(
            along(self.target, self.right, -drag[0] * k),
            self.up,
            drag[1] * k,
        );
    }

    /// Make everything `factor` times larger (or smaller) around `anchor`, which stays
    /// where it is on the screen.
    pub fn zoom(&mut self, factor: f64, anchor: Vec3, limits: [f64; 2]) {
        if !factor.is_finite() || factor <= 0.0 {
            return;
        }
        let height = (self.height / factor).clamp(limits[0], limits[1]);
        let s = height / self.height;
        self.target = along(anchor, sub(self.target, anchor), s);
        self.height = height;
    }

    /// The picture got another height and its middle moved by `moved` points: keep everything
    /// at the target as large and where it was on the screen.
    pub fn stay_put(&mut self, from: [f64; 2], to: [f64; 2], moved: [f64; 2]) {
        let k = self.height / from[1].max(1.0);
        self.height = k * to[1].max(1.0);
        self.target = along(
            along(self.target, self.right, moved[0] * k),
            self.up,
            -moved[1] * k,
        );
    }

    /// Whether all of `points` are in the picture.
    pub fn holds(&self, points: &[Vec3], size: [f64; 2]) -> bool {
        points.iter().all(|p| {
            self.project(*p, size)
                .is_some_and(|s| (0..2).all(|k| s[k] >= -0.5 && s[k] <= size[k] + 0.5))
        })
    }

    /// Whether the two show much the same, seen from the same direction.
    pub fn is_about(&self, other: &View) -> bool {
        let d = sub(self.target, other.target);
        let aside = dot(d, self.right).hypot(dot(d, self.up));
        aside < 0.15 * other.height && (self.height / other.height - 1.0).abs() < 0.15
    }

    /// Center `points` in what of the picture is not `covered` and fill that with them. Returns
    /// the middle of them, `None` if there are none.
    pub fn frame(&mut self, points: &[Vec3], size: [f64; 2], covered: Covered) -> Option<Vec3> {
        let (_, [wide, free]) = covered.free(size);
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        let axes = [self.right, self.up, self.back];
        for p in points {
            for k in 0..3 {
                let x = dot(*p, axes[k]);
                lo[k] = lo[k].min(x);
                hi[k] = hi[k].max(x);
            }
        }
        if !lo.iter().chain(&hi).all(|x| x.is_finite()) {
            return None;
        }
        self.target = [0.0; 3];
        for k in 0..3 {
            self.target = along(self.target, axes[k], 0.5 * (lo[k] + hi[k]));
        }
        let middle = self.target;
        let aspect = wide.max(1.0) / free.max(1.0);
        let wanted = if self.perspective {
            // The distance at which each point is just inside the picture.
            let t = tan_half_fov();
            let distance = points.iter().fold(0.0_f64, |far, p| {
                let d = sub(*p, self.target);
                let side = (dot(d, self.up).abs() / t).max(dot(d, self.right).abs() / (t * aspect));
                far.max(dot(d, self.back) + side)
            });
            2.0 * distance * t
        } else {
            (hi[1] - lo[1]).max((hi[0] - lo[0]) / aspect)
        };
        // A single point or an edge seen end on still needs a size.
        let depth = hi[2] - lo[2];
        let height = (wanted * FIT_MARGIN).max(depth * 0.05).max(1e-3);
        let k = height / free.max(1.0);
        self.height = k * size[1].max(1.0);
        let at = covered.middle(size);
        self.target = along(self.target, self.up, (at[1] - 0.5 * size[1]) * k);
        self.target = along(self.target, self.right, (0.5 * size[0] - at[0]) * k);
        Some(middle)
    }

    /// Near and far distance from the eye that hold the sphere around `center`.
    fn depth_range(&self, center: Vec3, radius: f64) -> (f64, f64) {
        let d = self.depth(center);
        let r = radius.max(1e-6) * 1.001;
        let far = d + r;
        if self.perspective {
            let far = far.max(1e-3);
            ((d - r).max(far * 2e-4), far)
        } else {
            (d - r, far)
        }
    }

    /// Clip space from positions relative to `origin`, column by column, depth 0 to 1; with
    /// the near distance used. Relative positions keep `f32` exact when zoomed in far from
    /// the scene's origin.
    pub fn clip_matrix(
        &self,
        origin: Vec3,
        size: [f64; 2],
        center: Vec3,
        radius: f64,
    ) -> ([[f32; 4]; 4], f64) {
        let (near, far) = self.depth_range(center, radius);
        let aspect = size[0].max(1.0) / size[1].max(1.0);
        let o = sub(origin, self.eye());
        // x, y in mm at the target or as tangents; depth along the line of sight.
        let (sx, sy) = if self.perspective {
            let t = tan_half_fov();
            (1.0 / (t * aspect), 1.0 / t)
        } else {
            (2.0 / (self.height * aspect), 2.0 / self.height)
        };
        let row = |axis: Vec3, s: f64| [axis[0] * s, axis[1] * s, axis[2] * s, dot(axis, o) * s];
        let x = row(self.right, sx);
        let y = row(self.up, sy);
        let depth = row(self.back, -1.0);
        let (z, w) = if self.perspective {
            let k = far / (far - near);
            let mut z = depth.map(|d| d * k);
            z[3] -= near * k;
            (z, depth)
        } else {
            let k = 1.0 / (far - near);
            let mut z = depth.map(|d| d * k);
            z[3] -= near * k;
            (z, [0.0, 0.0, 0.0, 1.0])
        };
        let rows = [x, y, z, w];
        (
            std::array::from_fn(|c| std::array::from_fn(|r| rows[r][c] as f32)),
            near,
        )
    }

    /// `2 tan(fov / 2)`, the picture height per mm of depth; 0 for an orthographic view.
    pub fn spread(&self) -> f64 {
        if self.perspective {
            2.0 * tan_half_fov()
        } else {
            0.0
        }
    }

    /// Between two views, `t` from 0 to 1. Level views stay level on the way.
    fn between(a: &View, b: &View, t: f64) -> View {
        let (right, up, back) = match (a.angles(), b.angles()) {
            (Some((ya, pa)), Some((yb, pb))) => {
                let turn = std::f64::consts::TAU;
                let dy = (yb - ya + 0.5 * turn).rem_euclid(turn) - 0.5 * turn;
                axes(ya + dy * t, pa + (pb - pa) * t)
            }
            _ => {
                let (axis, angle) = rotation_between(a, b);
                let back = rotate(a.back, axis, angle * t);
                let right = rotate(a.right, axis, angle * t);
                (right, cross(back, right), back)
            }
        };
        View {
            right,
            up,
            back,
            target: lerp(a.target, b.target, t),
            height: a.height * (b.height / a.height).powf(t),
            perspective: b.perspective,
        }
    }
}

/// `v` turned about the unit vector `axis`.
fn rotate(v: Vec3, axis: Vec3, angle: f64) -> Vec3 {
    let (s, c) = angle.sin_cos();
    add(
        add(scale(v, c), scale(cross(axis, v), s)),
        scale(axis, dot(axis, v) * (1.0 - c)),
    )
}

/// The turn that takes the axes of `a` to those of `b`.
fn rotation_between(a: &View, b: &View) -> (Vec3, f64) {
    // R = sum of b_i a_i^T.
    let pairs = [(a.right, b.right), (a.up, b.up), (a.back, b.back)];
    let m = |r: usize, c: usize| pairs.iter().map(|(p, q)| q[r] * p[c]).sum::<f64>();
    let trace = m(0, 0) + m(1, 1) + m(2, 2);
    let angle = (0.5 * (trace - 1.0)).clamp(-1.0, 1.0).acos();
    let axis = [m(2, 1) - m(1, 2), m(0, 2) - m(2, 0), m(1, 0) - m(0, 1)];
    match unit(axis) {
        Some(axis) if angle < std::f64::consts::PI - 1e-6 => (axis, angle),
        // Half a turn: the axis is the direction both agree on.
        _ if angle > 1.0 => {
            let sum = pairs
                .iter()
                .map(|(p, q)| add(*p, *q))
                .max_by(|x, y| length(*x).total_cmp(&length(*y)))
                .unwrap_or(a.up);
            (unit(sum).unwrap_or(a.up), angle)
        }
        _ => (a.up, 0.0),
    }
}

/// An animated move of the camera.
#[derive(Clone, Copy, Debug)]
pub struct Motion {
    from: View,
    to: View,
    /// Set by the first step, so a move asked for long before the next frame still shows.
    start: Option<f64>,
}

impl Motion {
    pub fn new(from: View, to: View) -> Motion {
        Motion {
            from,
            to,
            start: None,
        }
    }

    pub fn goal(&self) -> View {
        self.to
    }

    /// The view at `now` (seconds) and whether it has arrived.
    pub fn step(&mut self, now: f64) -> (View, bool) {
        let start = *self.start.get_or_insert(now);
        let t = ((now - start) / MOVE_SECONDS).clamp(0.0, 1.0);
        if t >= 1.0 {
            return (self.to, true);
        }
        let eased = 1.0 - (1.0 - t).powi(3);
        (View::between(&self.from, &self.to, eased), false)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SIZE: [f64; 2] = [800.0, 600.0];

    fn near(a: Vec3, b: Vec3) -> bool {
        length(sub(a, b)) < 1e-9
    }

    fn views() -> Vec<View> {
        let mut out = Vec::new();
        for perspective in [false, true] {
            for from in [
                [1.0, -1.0, 1.0],
                [0.0, 0.0, 1.0],
                [0.0, 0.0, -1.0],
                [-0.3, 0.8, -0.2],
            ] {
                out.push(
                    View {
                        target: [10.0, -4.0, 7.0],
                        height: 55.0,
                        perspective,
                        ..Default::default()
                    }
                    .looking_from(from),
                );
            }
        }
        out
    }

    #[test]
    fn standard_views_have_the_drawing_conventions() {
        let check = |v, right, up| {
            let view = View::default().looking_from(direction(v));
            assert!(near(view.right, right), "{v:?} right {:?}", view.right);
            assert!(near(view.up, up), "{v:?} up {:?}", view.up);
        };
        check(NamedView::Front, [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]);
        check(NamedView::Back, [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]);
        check(NamedView::Right, [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]);
        check(NamedView::Left, [0.0, -1.0, 0.0], [0.0, 0.0, 1.0]);
        check(NamedView::Top, [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]);
        check(NamedView::Bottom, [1.0, 0.0, 0.0], [0.0, -1.0, 0.0]);
        let iso = View::default().looking_from(direction(NamedView::Iso));
        assert!(near(
            iso.back,
            scale([1.0, -1.0, 1.0], 1.0 / 3.0_f64.sqrt())
        ));
    }

    #[test]
    fn a_ray_passes_through_the_point_that_projects_to_its_pixel() {
        for v in views() {
            for p in [[12.0, -3.0, 5.0], [0.0, 0.0, 0.0], [20.0, 9.0, 11.0]] {
                let px = v.project(p, SIZE).unwrap();
                let ray = v.ray(px, SIZE);
                let t = dot(sub(p, ray.origin), ray.dir);
                assert!(length(sub(ray.at(t), p)) < 1e-7, "{v:?} {p:?}");
            }
        }
    }

    #[test]
    fn the_clip_matrix_agrees_with_project() {
        for v in views() {
            let origin = [9.0, 9.0, 9.0];
            let (m, _) = v.clip_matrix(origin, SIZE, [10.0, 0.0, 5.0], 40.0);
            for p in [[12.0, -3.0, 5.0], [20.0, 9.0, 11.0]] {
                let r = sub(p, origin);
                let c: [f64; 4] = std::array::from_fn(|i| {
                    (0..3).map(|k| f64::from(m[k][i]) * r[k]).sum::<f64>() + f64::from(m[3][i])
                });
                let px = v.project(p, SIZE).unwrap();
                assert!(((c[0] / c[3] + 1.0) * 400.0 - px[0]).abs() < 1e-2);
                assert!(((1.0 - c[1] / c[3]) * 300.0 - px[1]).abs() < 1e-2);
                assert!((0.0..=1.0).contains(&(c[2] / c[3])));
            }
        }
    }

    #[test]
    fn orbit_keeps_the_pivot_on_its_pixel_and_z_up() {
        for mut v in views() {
            let pivot = [14.0, -2.0, 9.0];
            let before = v.project(pivot, SIZE).unwrap();
            v.orbit([37.0, -21.0], pivot);
            v.orbit([-300.0, 900.0], pivot);
            let after = v.project(pivot, SIZE).unwrap();
            assert!((before[0] - after[0]).hypot(before[1] - after[1]) < 1e-6);
            assert!(v.right[2].abs() < 1e-12, "level");
            assert!(v.up[2] >= -1e-12, "never upside down");
            assert!(near(cross(v.right, v.up), v.back));
        }
    }

    #[test]
    fn dragging_down_shows_the_top_and_dragging_right_the_left_side() {
        for turn in [View::orbit, View::tumble] {
            let mut v = View::default().looking_from([0.0, -1.0, 0.0]);
            turn(&mut v, [0.0, 40.0], [0.0; 3]);
            assert!(v.back[2] > 0.1);
            let mut v = View::default().looking_from([0.0, -1.0, 0.0]);
            turn(&mut v, [40.0, 0.0], [0.0; 3]);
            assert!(v.back[0] < -0.1);
        }
    }

    /// Every drag turns about the axes of the screen as they are, whatever was turned before.
    #[test]
    fn tumbling_turns_about_the_axes_of_the_screen() {
        let (mut tilted, mut upside_down) = (false, false);
        for start in views() {
            let mut v = start;
            let pivot = [14.0, -2.0, 9.0];
            let at = v.project(pivot, SIZE).unwrap();
            let k = ORBIT_DEG_PER_POINT.to_radians();
            for i in 0..300 {
                let was = v;
                let by = 3.0 + f64::from(i % 7);
                let (c, s) = ((by * k).cos(), (by * k).sin());
                if i % 2 == 0 {
                    // To the right: what is in front goes there, and upright stays upright.
                    v.tumble([by, 0.0], pivot);
                    assert!(near(v.up, was.up));
                    assert!(near(v.back, add(scale(was.back, c), scale(was.right, -s))));
                } else {
                    // Down: more of the top is seen, and level stays level.
                    v.tumble([0.0, by], pivot);
                    assert!(near(v.right, was.right));
                    assert!(near(v.back, add(scale(was.back, c), scale(was.up, s))));
                }
                assert!(near(cross(v.right, v.up), v.back));
                let now = v.project(pivot, SIZE).unwrap();
                assert!((at[0] - now[0]).hypot(at[1] - now[1]) < 1e-6);
                tilted |= v.right[2].abs() > 0.3;
                upside_down |= v.up[2] < -0.5;
            }
        }
        assert!(tilted && upside_down);
    }

    #[test]
    fn tumbling_all_the_way_round_ends_where_it_began() {
        for v in views() {
            for drag in [[1.0, 0.0], [0.0, -1.0], [0.6, 0.8]] {
                let mut turned = v;
                for _ in 0..900 {
                    turned.tumble(drag, [14.0, -2.0, 9.0]);
                }
                // 900 points at 0.4 degrees.
                assert!(length(sub(turned.back, v.back)) < 1e-9, "{drag:?}");
                assert!(length(sub(turned.up, v.up)) < 1e-9);
                assert!(length(sub(turned.target, v.target)) < 1e-6);
            }
        }
    }

    /// The other way to turn keeps Z up. What the first one left tilted does not jump there.
    #[test]
    fn a_tilted_view_stands_up_while_it_is_turned() {
        let pivot = [14.0, -2.0, 9.0];
        for tilt in [[60.0, 0.0], [-200.0, 80.0], [30.0, 420.0]] {
            for perspective in [false, true] {
                let mut v = View {
                    perspective,
                    ..View::default()
                };
                v.tumble([0.0, 50.0], pivot);
                v.tumble(tilt, pivot);
                v.tumble([0.0, -90.0], pivot);
                assert!(v.right[2].abs() > 0.05, "{:?}", v.right);
                let at = v.project(pivot, SIZE).unwrap();
                for _ in 0..80 {
                    let was = v;
                    v.orbit([3.0, 0.5], pivot);
                    assert!(length(sub(v.right, was.right)) < 0.12);
                    assert!(length(sub(v.up, was.up)) < 0.12);
                    assert!(length(sub(v.back, was.back)) < 0.03);
                    assert!(near(cross(v.right, v.up), v.back));
                    let now = v.project(pivot, SIZE).unwrap();
                    assert!((at[0] - now[0]).hypot(at[1] - now[1]) < 1e-6);
                }
                assert!(v.right[2].abs() < 1e-9 && v.up[2] >= 0.0, "{:?}", v.up);
            }
        }
    }

    #[test]
    fn a_point_as_deep_as_another_is_at_its_place_on_the_screen() {
        for v in views() {
            let p = [12.0, -3.0, 5.0];
            let at = v.level_with(p, [200.0, 450.0], SIZE);
            let seen = v.project(at, SIZE).unwrap();
            assert!((seen[0] - 200.0).hypot(seen[1] - 450.0) < 1e-6);
            assert!((v.depth(at) - v.depth(p)).abs() < 1e-9);
        }
    }

    #[test]
    fn zoom_and_pan_keep_the_point_under_the_pointer() {
        for v in views() {
            let p = [14.0, -2.0, 9.0];
            let at = v.project(p, SIZE).unwrap();
            let mut z = v;
            z.zoom(3.0, p, [1e-3, 1e6]);
            let after = z.project(p, SIZE).unwrap();
            assert!((at[0] - after[0]).hypot(at[1] - after[1]) < 1e-6);
            assert!((z.height - v.height / 3.0).abs() < 1e-9);

            let mut m = v;
            m.pan([30.0, -12.0], p, SIZE);
            let after = m.project(p, SIZE).unwrap();
            assert!((after[0] - at[0] - 30.0).abs() < 1e-6);
            assert!((after[1] - at[1] + 12.0).abs() < 1e-6);
        }
    }

    #[test]
    fn zoom_stops_at_its_limits_without_moving_sideways() {
        let mut v = View::default();
        v.zoom(1e9, v.target, [1.0, 1000.0]);
        assert_eq!(v.height, 1.0);
        let before = v;
        v.zoom(2.0, [50.0, 0.0, 0.0], [1.0, 1000.0]);
        assert!(near(v.target, before.target));
    }

    #[test]
    fn framing_fills_the_picture_and_cuts_nothing_off() {
        let corners = Aabb {
            min: [-10.0, 0.0, 3.0],
            max: [90.0, 20.0, 45.0],
        }
        .corners();
        for mut v in views() {
            for size in [SIZE, [300.0, 900.0]] {
                let (top, left, right) = (90.0, 100.0, 40.0);
                let covered = Covered {
                    left: left as f32,
                    right: right as f32,
                    top: top as f32,
                };
                let middle = v.frame(&corners, size, covered).unwrap();
                let (seen, free) = (v.project(middle, size).unwrap(), covered.middle(size));
                assert!((seen[0] - free[0]).hypot(seen[1] - free[1]) < 1e-6);
                let mut used = 0.0_f64;
                for c in corners {
                    let p = v.project(c, size).unwrap();
                    // Nothing may be under the tools or a panel either.
                    let x = ((p[0] - left) / (size[0] - left - right) * 2.0 - 1.0).abs();
                    let y = ((p[1] - top) / (size[1] - top) * 2.0 - 1.0).abs();
                    assert!(x < 1.0 && y < 1.0, "{v:?} {p:?}");
                    used = used.max(x).max(y);
                }
                assert!(used > 0.8, "fills only {used}");
            }
        }
    }

    #[test]
    fn a_camera_survives_the_proto_type() {
        for v in views() {
            let back = View::from_camera(&v.to_camera()).unwrap();
            assert!(near(back.eye(), v.eye()) && near(back.right, v.right));
        }
        let mut broken = View::default().to_camera();
        broken.eye = broken.target;
        assert_eq!(View::from_camera(&broken), None);
        let mut broken = View::default().to_camera();
        broken.height = f64::NAN;
        assert_eq!(View::from_camera(&broken), None);
        // Looking straight down with Z as "up" still gives a picture.
        let mut steep = View::default().looking_from([0.0, 0.0, 1.0]).to_camera();
        steep.up = [0.0, 0.0, 1.0];
        assert!(View::from_camera(&steep).is_some());
    }

    #[test]
    fn a_move_ends_exactly_at_its_goal_and_takes_the_short_way() {
        // From just left of "back" to just right of it.
        let a = View::default().looking_from([-0.1, 1.0, 0.0]);
        let b = View {
            height: 10.0,
            ..View::default().looking_from([0.1, 1.0, 0.0])
        };
        let mut m = Motion::new(a, b);
        assert!(near(m.step(5.0).0.back, a.back));
        let (mid, done) = m.step(5.1);
        assert!(!done);
        assert!(mid.back[1] > 0.99, "went around the front: {:?}", mid.back);
        assert_eq!(m.step(9.0), (b, true));
    }

    #[test]
    fn a_rolled_view_moves_smoothly_to_a_level_one() {
        let mut c = View::default().looking_from([0.0, -1.0, 0.0]).to_camera();
        c.up = [1.0, 0.0, 0.0];
        let rolled = View::from_camera(&c).unwrap();
        let level = View::default();
        let mut last = rolled;
        for i in 0..=20 {
            let v = View::between(&rolled, &level, f64::from(i) / 20.0);
            assert!(near(cross(v.right, v.up), v.back));
            assert!(length(sub(v.back, last.back)) < 0.3);
            last = v;
        }
        assert!(near(last.back, level.back) && near(last.right, level.right));
    }
}
