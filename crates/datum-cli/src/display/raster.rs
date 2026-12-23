//! Which face every pixel of the user's 3D view shows, from the scene's own triangles: the
//! ones the viewer drew and the user clicked. So the same click lands on the same face here,
//! without the kernel and without a graphics device.
//!
//! A triangle is filled row by row between the places where its sides cross the row. Two
//! triangles that share a side compute the very same place, so no pixel between them is missed
//! or taken twice. The cut view counts on that: where a line of sight leaves the material below
//! the plane once more than it enters it, it started inside, and the pixel shows cut material.

use datum_view_proto::{Arrangement, Camera, NodeRole, Pose, Scene, SectionPlane};

use super::math::{cross, dot, norm, sub};
use super::paint::NOTHING;

/// The user's camera over a picture of `size` pixels.
#[derive(Clone)]
pub(super) struct View {
    right: [f64; 3],
    up: [f64; 3],
    /// Towards the user.
    back: [f64; 3],
    target: [f64; 3],
    /// From the target to the eye; `None` in a parallel view.
    distance: Option<f64>,
    /// Pixels per mm at the target.
    scale: f64,
    pub size: [usize; 2],
    /// Everything is moved by so much of a pixel.
    shift: [f64; 2],
}

impl View {
    /// The camera is one that looks somewhere: `serve::numbers` takes no other.
    pub fn new(c: &Camera, size: [usize; 2]) -> View {
        let unit = |v: [f64; 3]| v.map(|x| x / norm(v));
        let back = unit(sub(c.eye, c.target));
        let right = unit(cross(c.up, back));
        View {
            right,
            up: cross(back, right),
            back,
            target: c.target,
            distance: c.perspective.then(|| norm(sub(c.eye, c.target))),
            scale: size[1] as f64 / c.height,
            size,
            shift: [0.0; 2],
        }
    }

    /// Four more places in every pixel to look at, all in another quarter of its width and of
    /// its height: what is thinner than a pixel may lie between the middles of two.
    pub fn finer(&self) -> impl Iterator<Item = View> + '_ {
        const SHIFTS: [[f64; 2]; 4] = [
            [-0.375, 0.125],
            [-0.125, -0.375],
            [0.125, 0.375],
            [0.375, -0.125],
        ];
        SHIFTS.into_iter().map(|shift| View {
            shift,
            ..self.clone()
        })
    }

    /// To the right, up and towards the user from the target, mm.
    fn seen(&self, p: [f64; 3]) -> [f64; 3] {
        let d = sub(p, self.target);
        [dot(d, self.right), dot(d, self.up), dot(d, self.back)]
    }

    /// Where `seen` is in the picture, and 1 / its distance from the eye (1 in a parallel
    /// view): what changes evenly over the pixels of a flat face.
    fn on_picture(&self, [x, y, towards]: [f64; 3]) -> ([f64; 2], f64) {
        let (k, w) = match self.distance {
            Some(d) => (self.scale * d / (d - towards), 1.0 / (d - towards)),
            None => (self.scale, 1.0),
        };
        let [width, height] = self.size.map(|s| 0.5 * s as f64);
        let [right, down] = self.shift;
        ([width + x * k + right, height - y * k + down], w)
    }

    /// The pixel that shows `p`, as if nothing were in front of it; `None` outside the picture.
    pub fn pixel(&self, p: [f64; 3]) -> Option<[usize; 2]> {
        let seen = self.seen(p);
        if self.distance.is_some_and(|d| d - seen[2] <= self.near()) {
            return None;
        }
        let (at, _) = self.on_picture(seen);
        let inside = (0..2).all(|k| at[k] >= 0.0 && at[k] < self.size[k] as f64);
        inside.then(|| at.map(|x| x as usize))
    }

    /// What is nearer to the eye than this is not drawn, mm.
    fn near(&self) -> f64 {
        self.distance.map_or(0.0, |d| d * 1e-3)
    }
}

/// How a face is drawn.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(super) enum Draw {
    No,
    Yes,
    /// Where two faces lie on each other, this one shows.
    First,
}

/// What follows from a scene whatever it is looked at from.
pub(super) struct Model<'a> {
    pub scene: &'a Scene,
    /// Per node the body it belongs to: its part, or its topmost node when it is in no part.
    pub body: Vec<u32>,
    /// The triangles of every body, the largest body first: of two that overlap in a cut the
    /// smaller one (a pin in its block) shows, as in the viewer.
    triangles: Vec<(u32, Vec<u32>)>,
    /// Per node where it was moved to; empty when everything is in its place.
    poses: Vec<Option<Pose>>,
    /// What counts as ON the cut plane, as in the viewer, mm.
    on_plane: f64,
    /// Faces nearer to each other than this lie on each other: the mesh is rounded to `f32`.
    hair: f64,
}

/// A triangle's corner: in the picture, 1 / distance from the eye, towards the user, and over
/// the cut plane (both mm).
type Corner = ([f64; 2], f64, [f64; 2]);

impl<'a> Model<'a> {
    pub fn new(scene: &'a Scene) -> Self {
        let mut body: Vec<u32> = Vec::with_capacity(scene.nodes.len());
        for (n, i) in scene.nodes.iter().zip(0u32..) {
            let above = n.parent.and_then(|p| body.get(p as usize).copied());
            let own = n.role == NodeRole::Part;
            body.push(above.filter(|_| !own).unwrap_or(i));
        }
        let m = &scene.mesh;
        let mut all = Extent::NONE;
        let mut per_body: Vec<(Extent, Vec<u32>)> = vec![(Extent::NONE, Vec::new()); body.len()];
        for ((t, f), i) in m.triangles.iter().zip(&m.triangle_face).zip(0u32..) {
            let corners = t.map(|v| m.positions[v as usize].map(f64::from));
            if corners.iter().flatten().any(|x| !x.is_finite()) {
                continue;
            }
            let (extent, list) =
                &mut per_body[body[scene.faces[*f as usize].node as usize] as usize];
            list.push(i);
            for p in corners {
                extent.grow(p);
                all.grow(p);
            }
        }
        let mut triangles: Vec<(u32, f64, Vec<u32>)> = (0u32..)
            .zip(per_body)
            .filter(|(_, (_, list))| !list.is_empty())
            .map(|(i, (extent, list))| (i, extent.diagonal(), list))
            .collect();
        triangles.sort_by(|a, b| b.1.total_cmp(&a.1).then(a.0.cmp(&b.0)));
        Model {
            scene,
            body,
            triangles: triangles.into_iter().map(|(b, _, t)| (b, t)).collect(),
            poses: Vec::new(),
            on_plane: (all.diagonal() * 2e-6).max(1e-6),
            hair: (all.farthest() * 2e-7).max(1e-7),
        }
    }

    /// With its bodies where `arrangement` has them.
    pub fn standing(self, arrangement: &Arrangement) -> Self {
        let poses = match arrangement.displaces() {
            true => arrangement.by_node(self.scene),
            false => Vec::new(),
        };
        Model { poses, ..self }
    }

    /// Whether anything is away from its place.
    pub fn displaced(&self) -> bool {
        !self.poses.is_empty()
    }

    /// Where a point of `node` stands.
    pub fn place(&self, node: u32, p: [f64; 3]) -> [f64; 3] {
        match self.poses.get(node as usize) {
            Some(Some(pose)) => pose.point(p),
            _ => p,
        }
    }

    /// Per node how many pixels its body covers, whatever is before it.
    pub fn covers(&self, view: &View) -> Vec<usize> {
        let [width, height] = view.size;
        let mut covers = vec![0; self.body.len()];
        let mut last = vec![NOTHING; width * height];
        for (body, triangles) in &self.triangles {
            for t in triangles {
                let points = self.corners(*body, *t);
                clipped(view, points.map(|p| (view.seen(p), 0.0)), |triangle| {
                    fill(view, triangle, |x, y, _, _, _| {
                        let before = std::mem::replace(&mut last[y * width + x], *body);
                        covers[*body as usize] += usize::from(before != *body);
                    });
                });
            }
        }
        covers
    }

    /// The corners of a triangle of `body` where that stands.
    fn corners(&self, body: u32, triangle: u32) -> [[f64; 3]; 3] {
        let mesh = &self.scene.mesh;
        mesh.triangles[triangle as usize]
            .map(|v| self.place(body, mesh.positions[v as usize].map(f64::from)))
    }

    /// Per pixel the face it shows; a number past the faces is the cut surface of that body
    /// (a node), [`NOTHING`] the background. `draw` is by face. A body is cut open as a whole:
    /// leaving out its bore does not fill the bore.
    pub fn look(&self, view: &View, draw: &[Draw], cut: Option<&SectionPlane>) -> Vec<u32> {
        let scene = self.scene;
        let faces = scene.faces.len() as u32;
        let [width, height] = view.size;
        let mut shown = vec![NOTHING; width * height];
        let mut nearest = vec![f64::NEG_INFINITY; width * height];
        let cut = cut.and_then(|c| {
            let n = norm(c.normal);
            (n > 1e-12 && n.is_finite() && c.offset.is_finite())
                .then(|| (c.normal.map(|x| x / n), c.offset / n))
        });
        // From the other side one looks at the material, never at the cut.
        let open = cut.is_some_and(|(normal, offset)| match view.distance {
            Some(d) => {
                let eye: [f64; 3] = std::array::from_fn(|i| view.target[i] + view.back[i] * d);
                dot(normal, eye) > offset
            }
            None => dot(normal, view.back) > 1e-9,
        });
        // Where the material ends in the plane itself its own face shows, not the cut.
        let mut in_plane = vec![false; if open { shown.len() } else { 0 }];
        let mut capped = vec![NOTHING; in_plane.len()];
        // How often the line of sight leaves the body below the plane, less how often it enters.
        let mut leaves = vec![0i32; in_plane.len()];

        for (body, triangles) in &self.triangles {
            let face_of = |t: &u32| scene.mesh.triangle_face[*t as usize];
            if !triangles
                .iter()
                .any(|t| draw[face_of(t) as usize] != Draw::No)
            {
                continue;
            }
            let mut touched = [width, height, 0, 0];
            for t in triangles {
                let face = face_of(t);
                let how = draw[face as usize];
                if how == Draw::No && !open {
                    continue;
                }
                let points = self.corners(*body, *t);
                let over = |p| cut.map_or(-1.0, |(n, offset)| dot(n, p) - offset);
                // A face IN the plane stays when its material is below and goes when it was above.
                let lies = cut.is_some_and(|(n, _)| {
                    let out = cross(sub(points[1], points[0]), sub(points[2], points[0]));
                    dot(out, n) < -0.999 * norm(out)
                });
                let gone = if lies { -self.on_plane } else { self.on_plane };
                let corners = points.map(|p| (view.seen(p), over(p)));
                clipped(view, corners, |triangle| {
                    fill(view, triangle, |x, y, front, towards, over| {
                        let i = y * width + x;
                        if open && over < -self.on_plane {
                            leaves[i] += if front { -1 } else { 1 };
                            touched = [
                                touched[0].min(x),
                                touched[1].min(y),
                                touched[2].max(x + 1),
                                touched[3].max(y + 1),
                            ];
                        }
                        // Of faces in one place the one turned to the user shows, as in the
                        // viewer.
                        let first = if how == Draw::First { 4.0 } else { 0.0 };
                        let near = towards + self.hair * (first + if front { 2.0 } else { 0.0 });
                        if how != Draw::No && over <= gone && near > nearest[i] + self.hair {
                            nearest[i] = near;
                            shown[i] = face;
                            if open {
                                in_plane[i] = over > -self.on_plane;
                            }
                        }
                    });
                });
            }
            for y in touched[1]..touched[3] {
                for i in y * width + touched[0]..y * width + touched[2] {
                    if std::mem::take(&mut leaves[i]) > 0 {
                        capped[i] = faces + body;
                    }
                }
            }
        }
        for (i, cap) in capped.into_iter().enumerate() {
            if cap != NOTHING && !in_plane[i] {
                shown[i] = cap;
            }
        }
        shown
    }
}

/// Hand on what of a triangle lies in front of the eye, in the picture, as one or two triangles.
fn clipped(view: &View, corners: [([f64; 3], f64); 3], mut each: impl FnMut([Corner; 3])) {
    let place = |(seen, over): ([f64; 3], f64)| -> Corner {
        let (at, w) = view.on_picture(seen);
        (at, w, [seen[2], over])
    };
    let Some(distance) = view.distance else {
        return each(corners.map(place));
    };
    // How far in front of the near plane.
    let front = corners.map(|(seen, _)| distance - seen[2] - view.near());
    if front.iter().all(|f| *f > 0.0) {
        return each(corners.map(place));
    }
    let mut left: Vec<([f64; 3], f64)> = Vec::with_capacity(4);
    for i in 0..3 {
        let j = (i + 1) % 3;
        if front[i] > 0.0 {
            left.push(corners[i]);
        }
        if (front[i] > 0.0) != (front[j] > 0.0) {
            // Always from the corner that stays, so both triangles at a side get the same point.
            let (a, b) = if front[i] > 0.0 { (i, j) } else { (j, i) };
            let s = front[a] / (front[a] - front[b]);
            let mix = |p: f64, q: f64| p + (q - p) * s;
            let (p, q) = (corners[a], corners[b]);
            left.push((std::array::from_fn(|k| mix(p.0[k], q.0[k])), mix(p.1, q.1)));
        }
    }
    for k in 2..left.len() {
        each([left[0], left[k - 1], left[k]].map(place));
    }
}

/// Every pixel whose middle lies in the triangle: its column and row, whether the triangle's
/// outside faces the user, and there how far towards the user and over the cut plane it is.
fn fill(view: &View, t: [Corner; 3], mut each: impl FnMut(usize, usize, bool, f64, f64)) {
    let [a, b, c] = t.map(|t| t.0);
    let (u, v) = ([b[0] - a[0], b[1] - a[1]], [c[0] - a[0], c[1] - a[1]]);
    let area = u[0] * v[1] - v[0] * u[1];
    if area == 0.0 || !area.is_finite() {
        return;
    }
    // Rows count downwards, so what is counter-clockwise from outside is clockwise here.
    let front = area < 0.0;
    // A value per corner over the picture: at `a`, per column, per row, and its bounds, which a
    // sliver's slope would leave.
    let slope = |z: [f64; 3]| {
        let (p, q) = (z[1] - z[0], z[2] - z[0]);
        (
            [
                z[0],
                (p * v[1] - q * u[1]) / area,
                (q * u[0] - p * v[0]) / area,
            ],
            z.into_iter().fold(f64::INFINITY, f64::min),
            z.into_iter().fold(f64::NEG_INFINITY, f64::max),
        )
    };
    let w = slope(t.map(|t| t.1));
    let values = [0, 1].map(|k| slope(t.map(|t| t.2[k] * t.1)));
    let at = |s: &([f64; 3], f64, f64), x: f64, y: f64| {
        (s.0[0] + s.0[1] * x + s.0[2] * y).clamp(s.1, s.2)
    };

    // From the upper to the lower end, whichever triangle asks.
    let sides = [(a, b), (b, c), (c, a)].map(|(p, q)| {
        if (p[1], p[0]) <= (q[1], q[0]) {
            (p, q)
        } else {
            (q, p)
        }
    });
    let top = a[1].min(b[1]).min(c[1]);
    let bottom = a[1].max(b[1]).max(c[1]);
    // The first pixel whose middle is at or past `x`. A cast keeps to the range by itself.
    let first = |x: f64| (x - 0.5).ceil().max(0.0) as usize;
    for y in first(top)..first(bottom).min(view.size[1]) {
        let middle = y as f64 + 0.5;
        let (mut from, mut to) = (f64::INFINITY, f64::NEG_INFINITY);
        for (p, q) in sides
            .iter()
            .filter(|(p, q)| p[1] <= middle && middle < q[1])
        {
            let x = p[0] + (middle - p[1]) * (q[0] - p[0]) / (q[1] - p[1]);
            (from, to) = (from.min(x), to.max(x));
        }
        for x in first(from)..first(to).min(view.size[0]) {
            let (dx, dy) = (x as f64 + 0.5 - a[0], middle - a[1]);
            let w = at(&w, dx, dy);
            let [towards, over] = [0, 1].map(|k| at(&values[k], dx, dy) / w);
            each(x, y, front, towards, over);
        }
    }
}

#[derive(Clone)]
struct Extent([f64; 3], [f64; 3]);

impl Extent {
    const NONE: Extent = Extent([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);

    fn grow(&mut self, p: [f64; 3]) {
        for k in 0..3 {
            self.0[k] = self.0[k].min(p[k]);
            self.1[k] = self.1[k].max(p[k]);
        }
    }

    fn diagonal(&self) -> f64 {
        if self.0[0] > self.1[0] {
            return 0.0;
        }
        norm(sub(self.1, self.0))
    }

    /// From the origin, in the direction that reaches farthest.
    fn farthest(&self) -> f64 {
        (self.0.iter().chain(&self.1))
            .filter(|x| x.is_finite())
            .fold(0.0, |far: f64, x| far.max(x.abs()))
    }
}
