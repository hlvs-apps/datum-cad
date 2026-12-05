//! Project a slave node onto a quadratic master face. The four Tri6 subtriangles
//! locate the face footprint; Gauss–Newton then finds the point on the curved
//! surface used to interpolate all six nodal displacements. The lateral footprint
//! test keeps nodes beyond a thread end free even if its rim is nearby.
use super::*;

struct Face {
    nodes: [u32; 6],
    xyz: [Vec3; 6],
}

struct Patch {
    face: usize,
    vertex: [usize; 3],
    normal: Vec3,
    outward: [Vec3; 3],
    adjacent: [Option<usize>; 3],
}

pub(super) struct Surface {
    faces: Vec<Face>,
    patches: Vec<Patch>,
    centres: rstar::RTree<rstar::primitives::GeomWithData<Vec3, usize>>,
    tolerance: f64,
    edge_slop: f64,
}

const PATCHES: [[usize; 3]; 4] = [[0, 3, 5], [3, 1, 4], [5, 4, 2], [3, 4, 5]];
const UV: [[f64; 2]; 6] = [
    [0., 0.],
    [1., 0.],
    [0., 1.],
    [0.5, 0.],
    [0.5, 0.5],
    [0., 0.5],
];

impl Surface {
    pub fn new(model: &Model, indices: &[usize], tolerance: f64) -> Self {
        let faces: Vec<_> = indices
            .iter()
            .map(|&i| {
                let nodes = model.facets[i].nodes;
                Face {
                    nodes,
                    xyz: nodes.map(|n| model.mesh.nodes[n as usize]),
                }
            })
            .collect();
        let mut patches = Vec::<Patch>::new();
        let mut centres = Vec::new();
        let mut edges = BTreeMap::<(u32, u32), (usize, usize)>::new();
        let mut mean_altitude = 0.;
        for (f, face) in faces.iter().enumerate() {
            for vertex in PATCHES {
                let x = vertex.map(|v| face.xyz[v]);
                let verts = vertex.map(|v| face.nodes[v]);
                let cross = crate::geom::cross(sub(x[1], x[0]), sub(x[2], x[0]));
                let area2 = norm(cross);
                if area2 <= f64::MIN_POSITIVE {
                    continue;
                }
                let normal = scale(cross, 1. / area2);
                let mut adjacent = [None; 3];
                let mut outward = [[0.; 3]; 3];
                let pi = patches.len();
                for k in 0..3 {
                    let l = (k + 1) % 3;
                    let edge = sub(x[l], x[k]);
                    outward[k] = scale(crate::geom::cross(edge, normal), 1. / norm(edge));
                    let key = (verts[k].min(verts[l]), verts[k].max(verts[l]));
                    if let Some((other, side)) = edges.remove(&key) {
                        adjacent[k] = Some(other);
                        patches[other].adjacent[side] = Some(pi);
                    } else {
                        edges.insert(key, (pi, k));
                    }
                }
                mean_altitude += area2 / norm(sub(x[1], x[0]));
                centres.push(rstar::primitives::GeomWithData::new(
                    scale(add(add(x[0], x[1]), x[2]), 1. / 3.),
                    pi,
                ));
                patches.push(Patch {
                    face: f,
                    vertex,
                    normal,
                    outward,
                    adjacent,
                });
            }
        }
        let edge_slop = mean_altitude / patches.len().max(1) as f64 / 120.0;
        Self {
            faces,
            patches,
            centres: rstar::RTree::bulk_load(centres),
            tolerance,
            edge_slop,
        }
    }

    pub fn project(&self, x: Vec3) -> Option<([u32; 6], [f64; 6])> {
        // Follow the connected master sheet. At a sharp thread crest several
        // facets can have a valid orthogonal projection: a global minimum-distance
        // selection can jump to an unrelated flank at the end of engagement.
        let mut current = self.centres.nearest_neighbor(x)?.data;
        let mut visited = Vec::new();
        loop {
            let patch = &self.patches[current];
            let face = &self.faces[patch.face];
            let corners = patch.vertex.map(|i| face.xyz[i]);
            let over = (0..3)
                .map(|k| (dot(sub(x, corners[k]), patch.outward[k]), k))
                .filter(|(dist, _)| *dist > self.edge_slop)
                .max_by(|a, b| a.0.total_cmp(&b.0));
            if let Some((_, side)) = over {
                let next = patch.adjacent[side]?;
                if visited.last().copied() != Some(next) {
                    if visited.len() >= self.patches.len() || visited.contains(&next) {
                        return None;
                    }
                    visited.push(current);
                    current = next;
                    continue;
                }
                // In the wedge between two noncoplanar facets both projections
                // lead to their shared rim; interpolate on this side of that rim.
            }
            if dot(sub(x, corners[0]), patch.normal).abs() > self.tolerance {
                return None;
            }
            let (_, l) = crate::geom::closest_on_triangle(x, corners[0], corners[1], corners[2]);
            let uv = std::array::from_fn(|j| (0..3).map(|k| l[k] * UV[patch.vertex[k]][j]).sum());
            let (weights, _) = closest_quadratic(&face.xyz, x, uv);
            return Some((face.nodes, weights));
        }
    }
}

fn closest_quadratic(xyz: &[Vec3; 6], p: Vec3, mut uv: [f64; 2]) -> ([f64; 6], f64) {
    let sample = |[r, s]: [f64; 2]| {
        let l = 1. - r - s;
        let w = tri6_weights([l, r, s]);
        let du = [1. - 4. * l, 4. * r - 1., 0., 4. * (l - r), 4. * s, -4. * s];
        let dv = [1. - 4. * l, 0., 4. * s - 1., -4. * r, 4. * r, 4. * (l - s)];
        let vector = |a: [f64; 6]| {
            xyz.iter()
                .zip(a)
                .fold([0.; 3], |sum, (&x, k)| add(sum, scale(x, k)))
        };
        (w, sub(vector(w), p), vector(du), vector(dv))
    };
    for _ in 0..15 {
        let (_, diff, du, dv) = sample(uv);
        let (a, b, c) = (dot(du, du), dot(du, dv), dot(dv, dv));
        let det = a * c - b * b;
        if det <= 1e-14 * a * c {
            break;
        }
        let (e, f) = (-dot(du, diff), -dot(dv, diff));
        let step = [(c * e - b * f) / det, (a * f - b * e) / det];
        if step[0].abs().max(step[1].abs()) < 1e-10 {
            break;
        }
        let dist = dot(diff, diff);
        let mut factor = 1.0;
        let mut improved = false;
        for _ in 0..8 {
            let q = [uv[0] + factor * step[0], uv[1] + factor * step[1], 0.];
            let (on, _) =
                crate::geom::closest_on_triangle(q, [0., 0., 0.], [1., 0., 0.], [0., 1., 0.]);
            let trial = [on[0], on[1]];
            let (_, res, _, _) = sample(trial);
            if dot(res, res) < dist {
                uv = trial;
                improved = true;
                break;
            }
            factor *= 0.5;
        }
        if !improved {
            break;
        }
    }
    let (w, res, _, _) = sample(uv);
    (w, dot(res, res))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn curved_face_attachment_uses_its_quadratic_geometry() {
        // x=r, y=s, z=r²+s² is exactly representable by Tri6. A point above
        // its sloping interior must have the same interpolation as its normal foot.
        let xyz = UV.map(|[r, s]| [r, s, r * r + s * s]);
        let (r, s) = (0.23, 0.41);
        let x = [r, s, r * r + s * s];
        let normal = [-2.0 * r, -2.0 * s, 1.0];
        let p = add(x, scale(normal, 0.02 / norm(normal)));
        let (actual, _) = closest_quadratic(&xyz, p, [0.25, 0.45]);
        let expected = tri6_weights([1. - r - s, r, s]);
        for (a, e) in actual.into_iter().zip(expected) {
            assert!((a - e).abs() < 1e-8, "weight {a} expected {e}");
        }
    }
}
