//! Where the cut plane goes through material, computed from the triangles.
//!
//! Each body is cut on its own: every triangle that crosses the plane gives one directed
//! piece of outline, with the material always on the same side of it. A point is inside
//! where the pieces wind around it. Nothing has to be joined into loops, so a small gap
//! between two faces' meshes costs a sliver and not the whole cap, and bodies that touch
//! or overlap cannot mix.
//!
//! Vertices ON the plane count as cut away. A part standing on the plane then gives no
//! outline, and a part reaching up to the plane gives one just below its own top face.
//!
//! So there a cap and a face are in the same place, and everywhere the face is what shows: at
//! depth 0 below a face nothing is cut open yet. The depth buffer cannot tell the two apart,
//! so [`Section::flush`] says where it is.

use std::collections::BTreeMap;
use std::ops::Range;

use super::math::*;
use super::model::{Cut, Model, Shown};

pub struct Section {
    pub cut: Cut,
    /// Spans the plane, `u x v = normal`.
    pub u: Vec3,
    pub v: Vec3,
    /// Largest first. They are drawn in this order, so of two bodies that overlap the
    /// smaller one (a pin in a block) shows.
    pub bodies: Vec<CutBody>,
    pub lines: Vec<CutLine>,
    /// The visible triangles that lie in the plane with their material below it. No cap is
    /// drawn there.
    pub flush: Vec<[Vec3; 3]>,
}

/// The outline of one body: `lines` of the section.
pub struct CutBody {
    /// A node of the scene: the part, or a root above no part.
    pub node: u32,
    pub lines: Range<usize>,
    /// Around the outline, in plane coordinates.
    pub min: [f64; 2],
    pub max: [f64; 2],
}

/// A piece of outline.
#[derive(Clone, Copy, Debug)]
pub struct CutLine {
    pub face: u32,
    /// In plane coordinates (along `u` and `v`).
    pub a: [f64; 2],
    pub b: [f64; 2],
}

impl Section {
    /// `None` without a cut plane.
    pub fn new(model: &Model, shown: &Shown) -> Option<Section> {
        let cut = shown.cut?;
        let (u, v) = plane_axes(cut.normal);
        // A body all of whose steps are hidden one by one is hidden too.
        let mut seen = vec![false; model.body_box.len()];
        for (f, body) in model.face_body.iter().enumerate() {
            if shown.faces[f] {
                if let Some(s) = seen.get_mut(*body as usize) {
                    *s = shown.nodes[*body as usize];
                }
            }
        }

        // Just below the plane; see the module text.
        let level = cut.offset - cut.eps;
        let mut crossing = Vec::new();
        model
            .triangle_bvh
            .crossing(cut.normal, level, |t| crossing.push(t));
        // By triangle, so the result does not depend on the search tree.
        crossing.sort_unstable();
        let mut by_body: BTreeMap<u32, Vec<CutLine>> = BTreeMap::new();
        for t in crossing {
            // The caps need the WHOLE body: hiding its bore does not fill the bore.
            let face = model.triangle_face[t as usize];
            let body = model.face_body[face as usize];
            if !seen.get(body as usize).copied().unwrap_or(false) {
                continue;
            }
            if let Some([a, b]) = cut_triangle(model.corners(t), cut.normal, level) {
                let flat = |p: Vec3| [dot(p, u), dot(p, v)];
                by_body.entry(body).or_default().push(CutLine {
                    face,
                    a: flat(a),
                    b: flat(b),
                });
            }
        }

        let mut flush = Vec::new();
        model.triangle_bvh.crossing(cut.normal, cut.offset, |t| {
            let corners = model.corners(t);
            let lies = corners.iter().all(|p| cut.height(*p).abs() <= cut.eps);
            if lies && shown.faces[model.triangle_face[t as usize] as usize] {
                let [a, b, c] = corners;
                if dot(cross(sub(b, a), sub(c, a)), cut.normal) > 0.0 {
                    flush.push(corners);
                }
            }
        });

        let mut order: Vec<(u32, Vec<CutLine>)> = by_body.into_iter().collect();
        let size = |node: u32| model.body_box[node as usize].diagonal();
        order.sort_by(|a, b| size(b.0).total_cmp(&size(a.0)).then(a.0.cmp(&b.0)));
        let mut bodies = Vec::with_capacity(order.len());
        let mut lines = Vec::new();
        for (node, mut l) in order {
            let mut min = [f64::INFINITY; 2];
            let mut max = [f64::NEG_INFINITY; 2];
            for p in l.iter().flat_map(|l| [l.a, l.b]) {
                for k in 0..2 {
                    min[k] = min[k].min(p[k]);
                    max[k] = max[k].max(p[k]);
                }
            }
            let from = lines.len();
            lines.append(&mut l);
            bodies.push(CutBody {
                node,
                lines: from..lines.len(),
                min,
                max,
            });
        }
        Some(Section {
            cut,
            u,
            v,
            bodies,
            lines,
            flush,
        })
    }

    /// Back from plane coordinates.
    pub fn point(&self, p: [f64; 2]) -> Vec3 {
        along(
            along(scale(self.cut.normal, self.cut.offset), self.u, p[0]),
            self.v,
            p[1],
        )
    }

    /// The body whose material the plane cuts at `q`, the one drawn there.
    fn body_at(&self, q: [f64; 2]) -> Option<&CutBody> {
        self.bodies.iter().rev().find(|b| {
            (0..2).all(|k| b.min[k] <= q[k] && q[k] <= b.max[k])
                && winding(&self.lines[b.lines.clone()], q) != 0
        })
    }

    fn flat(&self, p: Vec3) -> [f64; 2] {
        [dot(p, self.u), dot(p, self.v)]
    }

    /// Whether there is a cut surface at `p`.
    pub fn covers(&self, p: Vec3) -> bool {
        self.body_at(self.flat(p)).is_some()
    }

    /// The body whose material the plane cuts at `p`, and the face whose outline is nearest.
    pub fn at(&self, p: Vec3) -> Option<(&CutBody, u32)> {
        let q = self.flat(p);
        let body = self.body_at(q)?;
        let nearest = self.lines[body.lines.clone()]
            .iter()
            .min_by(|a, b| distance(a, q).total_cmp(&distance(b, q)))?;
        Some((body, nearest.face))
    }
}

/// The piece of the plane `normal . p = level` inside a triangle, directed by the
/// triangle's orientation.
fn cut_triangle(c: [Vec3; 3], normal: Vec3, level: f64) -> Option<[Vec3; 2]> {
    let h = c.map(|p| dot(normal, p) - level);
    let below = h.map(|h| h < 0.0);
    let mut ends = [None; 2];
    for i in 0..3 {
        let j = (i + 1) % 3;
        if below[i] == below[j] {
            continue;
        }
        // Always from the lower to the upper corner, so both triangles at an edge compute
        // the very same point.
        let (lo, hi) = if below[i] { (i, j) } else { (j, i) };
        let p = lerp(c[lo], c[hi], h[lo] / (h[lo] - h[hi]));
        ends[usize::from(below[j])] = Some(p);
    }
    Some([ends[0]?, ends[1]?])
}

/// How often the directed lines run around `q`.
fn winding(lines: &[CutLine], q: [f64; 2]) -> i32 {
    let mut n = 0;
    for l in lines {
        let (a, b) = (l.a, l.b);
        if (a[1] <= q[1]) == (b[1] <= q[1]) {
            continue;
        }
        let x = a[0] + (b[0] - a[0]) * (q[1] - a[1]) / (b[1] - a[1]);
        if x > q[0] {
            n += if b[1] > a[1] { 1 } else { -1 };
        }
    }
    n
}

fn distance(l: &CutLine, q: [f64; 2]) -> f64 {
    let d = [l.b[0] - l.a[0], l.b[1] - l.a[1]];
    let w = [q[0] - l.a[0], q[1] - l.a[1]];
    let len2 = d[0] * d[0] + d[1] * d[1];
    let t = if len2 > 0.0 {
        ((w[0] * d[0] + w[1] * d[1]) / len2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (w[0] - t * d[0]).hypot(w[1] - t * d[1])
}
