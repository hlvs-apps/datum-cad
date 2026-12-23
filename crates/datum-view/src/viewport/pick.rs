//! What is under the pointer, found on the CPU.
//!
//! A hit is always something the picture shows: never a hidden part, never material the
//! cut plane took away. On a filled cap the hit is the part that was cut: `point` lies on
//! the plane and `face` is the face of that part whose outline on the plane is nearest, so
//! pointing next to a bore in a cut plate gives the bore.

use super::camera::{Ray, View};
use super::math::*;
use super::model::{Model, Shown};
use super::section::Section;
use super::{Hit, Snap};

/// How near (in points) the pointer must be to a corner or edge to take it.
const CORNER_REACH: f64 = 9.0;
const EDGE_REACH: f64 = 6.0;
/// Tangent borders are rarely what one wants to measure, and fillets have two close ones.
const SMOOTH_REACH: f64 = 3.0;

/// Edges are drawn this far (in points) in front of their surfaces, and found the same way.
pub const EDGE_LIFT: f64 = 2.0;

pub struct Picker<'a> {
    pub model: &'a Model,
    pub shown: &'a Shown,
    pub section: Option<&'a Section>,
    pub view: &'a View,
    /// Of the view, in points.
    pub size: [f64; 2],
}

/// The surface under a ray.
#[derive(Clone, Copy, Debug)]
pub struct Surface {
    pub t: f64,
    pub face: u32,
    /// The triangle that was met; of a filled cap it says nothing.
    pub triangle: u32,
    /// A filled cap, not the face itself.
    pub cut: bool,
}

impl Picker<'_> {
    /// What is at a position of the view (points from its top left corner).
    pub fn pick(&self, pos: [f64; 2]) -> Option<Hit> {
        let ray = self.view.ray(pos, self.size);
        let surface = self.surface(&ray);
        let snapped = self.snap(&ray);
        let cut = surface.is_some_and(|s| s.cut);
        let (face, point) = match (&surface, &snapped) {
            (Some(s), _) => {
                let body = self.model.face_slot.get(s.face as usize);
                (s.face, self.shown.home(body, ray.at(s.t)))
            }
            // Just beside the silhouette: the edge still counts.
            (None, Some(s)) => {
                let edge = self.model.scene.edges.get(s.edge as usize)?;
                let face = edge
                    .faces
                    .iter()
                    .copied()
                    .find(|f| self.shown.faces.get(*f as usize) == Some(&true))?;
                (face, s.point)
            }
            (None, None) => return None,
        };
        Some(Hit {
            face,
            node: self.model.scene.faces.get(face as usize)?.node,
            point,
            snap: match snapped {
                Some(s) if s.corner => Snap::Corner(self.true_end(&s)),
                Some(s) => Snap::Edge(s.edge),
                None => Snap::Face(face),
            },
            cut,
        })
    }

    /// Where the curve of the edge ends: the line drawn for it has fewer digits.
    fn true_end(&self, s: &Snapped) -> Vec3 {
        let ends = self.model.scene.mesh.edge_ends.get(s.edge as usize);
        let far = |p: &Vec3| length(sub(*p, s.point));
        let ends = ends.into_iter().flatten().copied();
        ends.min_by(|a, b| far(a).total_cmp(&far(b)))
            .unwrap_or(s.point)
    }

    /// The first visible surface, caps included.
    pub fn surface(&self, ray: &Ray) -> Option<Surface> {
        let hit = self.first_face(ray, f64::INFINITY);
        let cap = self.section.and_then(|s| {
            let down = dot(ray.dir, s.cut.normal);
            // Caps face the removed side.
            if down >= -1e-9 {
                return None;
            }
            let t = -s.cut.height(ray.origin) / down;
            // A face lying in the plane shows instead of the cap.
            let covered = hit.is_some_and(|h| h.t <= t + 2.0 * s.cut.eps / -down);
            if t <= ray.t_min || covered {
                return None;
            }
            let (_, face) = s.at(ray.at(t))?;
            Some(Surface {
                t,
                face,
                triangle: 0,
                cut: true,
            })
        });
        cap.or(hit)
    }

    /// The first visible triangle before `reach`. Of faces in the same place the one
    /// turned to the viewer wins, then the lower index, so the answer never flickers.
    fn first_face(&self, ray: &Ray, mut reach: f64) -> Option<Surface> {
        let mut best = None;
        match &self.shown.apart {
            None => self.first_of(ray, None, &mut reach, &mut best),
            Some(apart) => {
                let mut met: Vec<(f64, u32)> = apart.along(ray, |_| 0.0).collect();
                // What is behind the first hit need not be looked at.
                met.sort_by(|a, b| a.0.total_cmp(&b.0));
                for (from, body) in met {
                    if from <= reach && self.is_shown(body) {
                        let ray = apart.ray_to(body, ray);
                        self.first_of(&ray, Some(body), &mut reach, &mut best);
                    }
                }
            }
        }
        best.map(|(t, _, face, triangle)| Surface {
            t,
            face,
            triangle,
            cut: false,
        })
    }

    fn is_shown(&self, body: u32) -> bool {
        self.shown.nodes[self.model.bodies[body as usize] as usize]
    }

    /// Look for a nearer triangle than `best`, of one body or of all of them.
    fn first_of(&self, ray: &Ray, body: Option<u32>, reach: &mut f64, best: &mut Option<Nearest>) {
        let same = self.model.size() * 1e-7;
        let shear = Shear::new(ray.dir);
        let triangles = &self.model.triangle_bvh;
        triangles.cast_in(body, ray, reach, |i, reach| {
            let face = self.model.triangle_face[i as usize];
            if !self.shown.faces[face as usize] {
                return;
            }
            let c = self.model.corners(i);
            let Some(t) = shear.hit(ray.origin, c) else {
                return;
            };
            if t < ray.t_min || t > *reach {
                return;
            }
            let normal = cross(sub(c[1], c[0]), sub(c[2], c[0]));
            if let Some(cut) = &self.shown.cut {
                if cut.removes(ray.at(t), unit(normal).unwrap_or([0.0; 3])) {
                    return;
                }
            }
            let away = dot(normal, ray.dir) > 0.0;
            let better = best.is_none_or(|(bt, baway, bface, _): Nearest| {
                if (t - bt).abs() > same {
                    t < bt
                } else {
                    (away, face) < (baway, bface)
                }
            });
            if better {
                *best = Some((t, away, face, i));
                *reach = reach.min(t + same);
            }
        });
    }

    /// How far (mm) around the ray a corner in the box would still be caught.
    fn radius(&self, view: &View, b: &Aabb) -> f64 {
        // The far end of the box, where a point covers the most mm.
        let far = along(b.center(), view.back, -length(b.half()));
        CORNER_REACH * view.mm_per_point(far, self.size)
    }

    fn snap(&self, ray: &Ray) -> Option<Snapped> {
        let mut found: Vec<Candidate> = Vec::new();
        match &self.shown.apart {
            None => self.catch(ray, self.view, None, &mut found),
            Some(apart) => {
                let near = apart.along(ray, |b| self.radius(self.view, b));
                for (_, body) in near.filter(|(_, body)| self.is_shown(*body)) {
                    let Some((pose, back)) = apart.bodies[body as usize].pose else {
                        self.catch(ray, self.view, Some(body), &mut found);
                        continue;
                    };
                    let from = found.len();
                    let view = self.view.moved(&back);
                    self.catch(&ray.moved(&back), &view, Some(body), &mut found);
                    (found[from..].iter_mut()).for_each(|c| c.seen = pose.point(c.seen));
                }
            }
        }
        // Corners first, then what is nearest to the pointer, then to the viewer.
        found.sort_by(|x, y| {
            (y.snapped.corner)
                .cmp(&x.snapped.corner)
                .then(x.points.total_cmp(&y.points))
                .then(x.t.total_cmp(&y.t))
                .then(x.snapped.edge.cmp(&y.snapped.edge))
        });
        // In a big scene thousands of edges lie hidden under the pointer.
        let mut hides = Hiding::default();
        found
            .iter()
            .find(|c| self.in_sight_past(c.seen, 0.0, &mut hides))
            .map(|c| c.snapped)
    }

    /// Everything on the edges that is near the ray, of one body or of all of them. `ray` and
    /// `view` as seen from where it is in the design.
    fn catch(&self, ray: &Ray, view: &View, body: Option<u32>, found: &mut Vec<Candidate>) {
        let per_point = |p: Vec3| view.mm_per_point(p, self.size);
        let mut look = |i: u32| {
            let piece = &self.model.pieces[i as usize];
            if !self.shown.edges[piece.edge as usize] {
                return;
            }
            let (mut a, mut b) = (wide(piece.a), wide(piece.b));
            let mut corner = piece.corner;
            if let Some(cut) = &self.shown.cut {
                let (ha, hb) = (cut.height(a), cut.height(b));
                match (ha > cut.eps, hb > cut.eps) {
                    (true, true) => return,
                    (true, false) => {
                        a = lerp(a, b, ha / (ha - hb));
                        corner[0] = false;
                    }
                    (false, true) => {
                        b = lerp(b, a, hb / (hb - ha));
                        corner[1] = false;
                    }
                    (false, false) => {}
                }
            }
            let mut consider = |p: Vec3, reach: f64, is_corner: bool| {
                let t = dot(sub(p, ray.origin), ray.dir);
                let mm = per_point(p);
                if t <= ray.t_min || mm <= 0.0 {
                    return;
                }
                let points = length(sub(p, ray.at(t))) / mm;
                if points <= reach {
                    found.push(Candidate {
                        snapped: Snapped {
                            point: p,
                            edge: piece.edge,
                            corner: is_corner,
                        },
                        seen: p,
                        points,
                        t,
                    });
                }
            };
            for (p, is_corner) in [(a, corner[0]), (b, corner[1])] {
                if is_corner {
                    consider(p, CORNER_REACH, true);
                }
            }
            let smooth = self.model.scene.edges[piece.edge as usize].smooth;
            let reach = if smooth { SMOOTH_REACH } else { EDGE_REACH };
            consider(nearest_on(a, b, ray), reach, false);
        };
        for bvh in &self.model.piece_bvhs {
            bvh.around_in(body, ray, |b| self.radius(view, b), &mut look);
        }
    }

    /// Whether nothing is drawn in front of a point of an edge. `slack` (mm): how far the point
    /// may lie beside what is drawn.
    pub fn in_sight(&self, p: Vec3, slack: f64) -> bool {
        self.in_sight_past(p, slack, &mut Hiding::default())
    }

    fn in_sight_past(&self, p: Vec3, slack: f64, hides: &mut Hiding) -> bool {
        let Some(at) = self.view.project(p, self.size) else {
            return false;
        };
        let ray = self.view.ray(at, self.size);
        let lift = EDGE_LIFT * self.view.mm_per_point(p, self.size) + slack;
        let t = dot(sub(p, ray.origin), ray.dir) - lift;
        if self.is_blocked(&ray, t, hides) {
            return false;
        }
        // A cap in front of it.
        let Some(s) = self.section else {
            return true;
        };
        let down = dot(ray.dir, s.cut.normal);
        if down >= -1e-9 {
            return true;
        }
        let plane = -s.cut.height(ray.origin) / down;
        plane <= ray.t_min || plane >= t || !s.covers(ray.at(plane))
    }

    /// How far away the first visible surface is, caps included; infinitely far without one.
    pub fn depth(&self, ray: &Ray) -> f64 {
        let hit = self.first_face(ray, f64::INFINITY).map(|s| s.t);
        let cap = self.section.and_then(|s| {
            let down = dot(ray.dir, s.cut.normal);
            let t = -s.cut.height(ray.origin) / down;
            let first = t > ray.t_min && hit.is_none_or(|h| t < h);
            (down < -1e-9 && first && s.covers(ray.at(t))).then_some(t)
        });
        cap.or(hit).unwrap_or(f64::INFINITY)
    }

    /// Whether any visible triangle is hit before `reach`.
    fn is_blocked(&self, ray: &Ray, reach: f64, hides: &mut Hiding) -> bool {
        let apart = self.shown.apart.as_ref();
        let to = |body: Option<u32>| match apart.zip(body) {
            Some((apart, body)) => apart.ray_to(body, ray),
            None => *ray,
        };
        let again = hides.0.iter().position(|(body, triangle)| {
            let ray = to(*body);
            self.blocks(&Shear::new(ray.dir), &ray, *triangle, reach)
        });
        if let Some(i) = again {
            hides.0[..=i].rotate_right(1);
            return true;
        }
        let by = |body: Option<u32>| Some((body, self.blocking(&to(body), body, reach)?));
        let found = match apart {
            None => by(None),
            Some(apart) => (apart.along(ray, |_| 0.0))
                .filter(|(from, body)| *from <= reach && self.is_shown(*body))
                .find_map(|(_, body)| by(Some(body))),
        };
        if let Some(found) = found {
            hides.0.truncate(Hiding::MOST - 1);
            hides.0.insert(0, found);
        }
        found.is_some()
    }

    /// Some visible triangle that is hit before `reach`, of one body or of all of them.
    fn blocking(&self, ray: &Ray, body: Option<u32>, mut reach: f64) -> Option<u32> {
        let shear = Shear::new(ray.dir);
        let mut found = None;
        let triangles = &self.model.triangle_bvh;
        triangles.cast_in(body, ray, &mut reach, |i, reach| {
            if found.is_none() && self.blocks(&shear, ray, i, *reach) {
                // One is enough: the search ends where nothing is near enough any more.
                found = Some(i);
                *reach = f64::NEG_INFINITY;
            }
        });
        found
    }

    fn blocks(&self, shear: &Shear, ray: &Ray, triangle: u32, reach: f64) -> bool {
        let face = self.model.triangle_face[triangle as usize];
        if !self.shown.faces[face as usize] {
            return false;
        }
        let c = self.model.corners(triangle);
        let hit = shear.hit(ray.origin, c);
        let Some(t) = hit.filter(|t| *t >= ray.t_min && *t <= reach) else {
            return false;
        };
        self.shown.cut.is_none_or(|cut| {
            let normal = cross(sub(c[1], c[0]), sub(c[2], c[0]));
            !cut.removes(ray.at(t), unit(normal).unwrap_or([0.0; 3]))
        })
    }
}

/// What was in front of the points looked at before, the last one first: of a displaced body its
/// number, and the triangle. Mostly that is in front of the next one too.
#[derive(Default)]
struct Hiding(Vec<(Option<u32>, u32)>);

impl Hiding {
    const MOST: usize = 8;
}

#[derive(Clone, Copy, Debug)]
struct Snapped {
    /// In the design.
    point: Vec3,
    edge: u32,
    corner: bool,
}

/// How far along the ray, whether it is turned away from the viewer, face and triangle.
type Nearest = (f64, bool, u32, u32);

struct Candidate {
    snapped: Snapped,
    /// Where the point is seen: with its body, which may stand somewhere else than in the design.
    seen: Vec3,
    /// From the pointer, on the screen.
    points: f64,
    t: f64,
}

/// The point of the segment `a b` that comes nearest to the ray's line.
pub fn nearest_on(a: Vec3, b: Vec3, ray: &Ray) -> Vec3 {
    // Seen along the ray, where it is a point against a segment.
    let flat = |v: Vec3| along(v, ray.dir, -dot(v, ray.dir));
    let d = flat(sub(b, a));
    let w = flat(sub(ray.origin, a));
    let len2 = dot(d, d);
    let t = if len2 > 1e-24 {
        (dot(w, d) / len2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    lerp(a, b, t)
}

/// Ray against triangle after Woop, Benthin and Wald ("Watertight Ray/Triangle
/// Intersection"): a ray through a shared edge or corner always hits one of the triangles
/// there, so no ray slips through a closed surface.
pub struct Shear {
    axes: [usize; 3],
    s: [f64; 3],
}

impl Shear {
    pub fn new(dir: Vec3) -> Shear {
        let mut z = 0;
        for k in 1..3 {
            if dir[k].abs() > dir[z].abs() {
                z = k;
            }
        }
        let (x, y) = ((z + 1) % 3, (z + 2) % 3);
        Shear {
            axes: [x, y, z],
            s: [dir[x] / dir[z], dir[y] / dir[z], 1.0 / dir[z]],
        }
    }

    pub fn hit(&self, origin: Vec3, corners: [Vec3; 3]) -> Option<f64> {
        let [x, y, z] = self.axes;
        let [a, b, c] = corners.map(|p| {
            let p = sub(p, origin);
            [
                p[x] - self.s[0] * p[z],
                p[y] - self.s[1] * p[z],
                self.s[2] * p[z],
            ]
        });
        let u = c[0] * b[1] - c[1] * b[0];
        let v = a[0] * c[1] - a[1] * c[0];
        let w = b[0] * a[1] - b[1] * a[0];
        if (u < 0.0 || v < 0.0 || w < 0.0) && (u > 0.0 || v > 0.0 || w > 0.0) {
            return None;
        }
        let det = u + v + w;
        // Seen exactly from the side; its neighbours are hit instead.
        if det == 0.0 {
            return None;
        }
        Some((u * a[2] + v * b[2] + w * c[2]) / det)
    }
}
