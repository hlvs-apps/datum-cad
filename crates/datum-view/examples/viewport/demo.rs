//! A made-up scene: a shaft with a wheel in two bearing blocks on a base plate. Also the
//! builder for small scenes in the tests, so it is honest geometry: closed solids, outward
//! normals, one face per surface with its exact curves, smooth edges where surfaces run into each
//! other.

#![allow(dead_code)]

use datum_view_proto::*;

pub type V2 = [f64; 2];
pub type V3 = [f64; 3];

const CHORD: f64 = 0.03;

/// Where a body's own x, y, z point.
#[derive(Clone, Copy)]
pub struct Place {
    pub at: V3,
    pub x: V3,
    pub y: V3,
    pub z: V3,
}

impl Place {
    pub fn at(x: f64, y: f64, z: f64) -> Place {
        Place {
            at: [x, y, z],
            x: [1.0, 0.0, 0.0],
            y: [0.0, 1.0, 0.0],
            z: [0.0, 0.0, 1.0],
        }
    }

    /// The body's z along +X of the scene, its x along +Y.
    pub fn along_x(x: f64, y: f64, z: f64) -> Place {
        Place {
            at: [x, y, z],
            x: [0.0, 1.0, 0.0],
            y: [0.0, 0.0, 1.0],
            z: [1.0, 0.0, 0.0],
        }
    }

    fn dir(&self, v: V3) -> V3 {
        std::array::from_fn(|k| self.x[k] * v[0] + self.y[k] * v[1] + self.z[k] * v[2])
    }

    /// Where it is when everything there stands like `pose`.
    pub fn moved(&self, pose: &Pose) -> Place {
        Place {
            at: pose.point(self.at),
            x: pose.direction(self.x),
            y: pose.direction(self.y),
            z: pose.direction(self.z),
        }
    }

    fn point(&self, v: V3) -> V3 {
        let d = self.dir(v);
        std::array::from_fn(|k| self.at[k] + d[k])
    }
}

/// A piece of a closed outline, from where the last one ended.
#[derive(Clone, Copy)]
pub enum Seg {
    Line(V2),
    /// Around a center by an angle in degrees, counter-clockwise positive.
    Arc(V2, f64),
}

/// A closed outline: its start and pieces, counter-clockwise around material.
pub struct Outline {
    pub start: V2,
    pub segs: Vec<Seg>,
}

impl Outline {
    pub fn circle(c: V2, r: f64) -> Outline {
        Outline {
            start: [c[0] + r, c[1]],
            segs: vec![Seg::Arc(c, 360.0)],
        }
    }

    pub fn polygon(p: &[V2]) -> Outline {
        let mut segs: Vec<Seg> = p[1..].iter().map(|q| Seg::Line(*q)).collect();
        segs.push(Seg::Line(p[0]));
        Outline { start: p[0], segs }
    }

    pub fn rounded(w: f64, d: f64, r: f64) -> Outline {
        let (x, y) = (w / 2.0, d / 2.0);
        Outline {
            start: [-x + r, -y],
            segs: vec![
                Seg::Line([x - r, -y]),
                Seg::Arc([x - r, -y + r], 90.0),
                Seg::Line([x, y - r]),
                Seg::Arc([x - r, y - r], 90.0),
                Seg::Line([-x + r, y]),
                Seg::Arc([-x + r, y - r], 90.0),
                Seg::Line([-x, -y + r]),
                Seg::Arc([-x + r, -y + r], 90.0),
            ],
        }
    }

    /// Per piece its points (both ends) and the outward normal at each.
    fn pieces(&self) -> Vec<Vec<(V2, V2)>> {
        let mut at = self.start;
        self.segs
            .iter()
            .map(|s| match *s {
                Seg::Line(to) => {
                    let d = [to[0] - at[0], to[1] - at[1]];
                    let l = d[0].hypot(d[1]);
                    let n = [d[1] / l, -d[0] / l];
                    let piece = vec![(at, n), (to, n)];
                    at = to;
                    piece
                }
                Seg::Arc(c, deg) => {
                    let r = (at[0] - c[0]).hypot(at[1] - c[1]);
                    let a0 = (at[1] - c[1]).atan2(at[0] - c[0]);
                    let sign = deg.signum();
                    let n = steps(r, deg.abs());
                    let piece: Vec<(V2, V2)> = (0..=n)
                        .map(|i| {
                            let i = if deg.abs() >= 360.0 { i % n } else { i };
                            let a = a0 + (deg * i as f64 / n as f64).to_radians();
                            let u = [a.cos(), a.sin()];
                            (
                                [c[0] + r * u[0], c[1] + r * u[1]],
                                [u[0] * sign, u[1] * sign],
                            )
                        })
                        .collect();
                    at = piece[n].0;
                    piece
                }
            })
            .collect()
    }
}

fn steps(r: f64, deg: f64) -> usize {
    let per = 2.0 * (1.0 - (CHORD / r).min(0.5)).acos().to_degrees();
    ((deg / per).ceil() as usize).max(3)
}

#[derive(Default)]
pub struct Builder {
    pub scene: Scene,
}

impl Builder {
    pub fn node(&mut self, parent: Option<u32>, role: NodeRole, name: &str, kind: &str) -> u32 {
        let copy = parent.map(|p| {
            self.scene
                .nodes
                .iter()
                .filter(|n| n.parent == Some(p) && n.name == name)
                .count() as u32
        });
        self.scene.nodes.push(Node {
            parent,
            role,
            name: name.into(),
            kind: kind.into(),
            source: None,
            chain: vec![],
            copy: copy.filter(|c| *c > 0),
            bbox: None,
        });
        self.scene.nodes.len() as u32 - 1
    }

    /// A face from its own vertices (position, outward normal) and triangles, turned so
    /// they run counter-clockwise around the normals.
    pub fn face(
        &mut self,
        node: u32,
        surface: Surface,
        v: &[(V3, V3)],
        tris: &[[usize; 3]],
    ) -> u32 {
        let m = &mut self.scene.mesh;
        let id = self.scene.faces.len() as u32;
        let base = m.positions.len() as u32;
        let mut min = [f64::INFINITY; 3];
        let mut max = [f64::NEG_INFINITY; 3];
        for (p, n) in v {
            m.positions.push(p.map(|x| x as f32));
            m.normals.push(n.map(|x| x as f32));
            for k in 0..3 {
                min[k] = min[k].min(p[k]);
                max[k] = max[k].max(p[k]);
            }
        }
        let (mut area, mut centroid) = (0.0, [0.0; 3]);
        for t in tris {
            let [a, b, c] = t.map(|i| v[i].0);
            let n = cross(sub(b, a), sub(c, a));
            let dot: f64 = (0..3).map(|k| n[k] * v[t[0]].1[k]).sum();
            let len = (0..3).map(|k| n[k] * n[k]).sum::<f64>().sqrt();
            if len < 1e-12 {
                continue;
            }
            area += len / 2.0;
            for k in 0..3 {
                centroid[k] += len / 6.0 * (a[k] + b[k] + c[k]);
            }
            let t = t.map(|i| base + i as u32);
            m.triangles
                .push(if dot > 0.0 { t } else { [t[0], t[2], t[1]] });
            m.triangle_face.push(id);
        }
        self.scene.faces.push(Face {
            node,
            exact: true,
            surface,
            area,
            centroid: centroid.map(|x| x / area.max(1e-12)),
            bbox: BBox { min, max },
        });
        id
    }

    pub fn edge(&mut self, points: &[V3], faces: &[u32], smooth: bool) {
        let at = &mut self.scene.mesh.edge_points;
        let first = at.len() as u32;
        at.extend(points.iter().map(|p| p.map(|x| x as f32)));
        let length = points
            .windows(2)
            .map(|w| {
                (0..3)
                    .map(|k| (w[1][k] - w[0][k]).powi(2))
                    .sum::<f64>()
                    .sqrt()
            })
            .sum();
        let curve = if points.len() == 2 {
            Curve::Line {
                direction: std::array::from_fn(|k| (points[1][k] - points[0][k]) / length),
            }
        } else {
            Curve::Other { name: "arc".into() }
        };
        let ends = [points[0], points[points.len() - 1]];
        self.scene.mesh.edge_ends.push(ends);
        self.scene.edges.push(Edge {
            curve,
            length,
            points: first,
            count: points.len() as u32,
            faces: faces.to_vec(),
            smooth,
        });
    }

    /// The last edge is an arc by `deg` about this axis through `center`.
    fn round_edge(&mut self, center: V3, axis: V3, deg: f64) {
        let Some(e) = self.scene.edges.last_mut() else {
            return;
        };
        let from = self.scene.mesh.edge_ends.last().map_or(center, |e| e[0]);
        let radius = norm(sub(from, center));
        e.length = radius * deg.abs().to_radians();
        e.curve = Curve::Circle {
            center,
            axis: axis.map(|x| x * deg.signum()),
            radius,
            full: deg.abs() >= 360.0,
        };
    }

    /// A prism over `outer` from z0 to z1 with holes, each with the node that made it. The
    /// holes are given counter-clockwise like the outside.
    pub fn extrude(
        &mut self,
        node: u32,
        place: Place,
        outer: &Outline,
        holes: &[(u32, Outline)],
        z: [f64; 2],
    ) {
        let up = |p: V2, z: f64| place.point([p[0], p[1], z]);
        let mut rings: Vec<Vec<V2>> = Vec::new();
        // (edge points at the bottom, at the top, side face) per piece.
        let mut rims: Vec<(Vec<V3>, Vec<V3>, u32, Seg)> = Vec::new();
        let all =
            std::iter::once((node, outer, 1.0)).chain(holes.iter().map(|(n, o)| (*n, o, -1.0)));
        for (n, outline, out) in all {
            let pieces = outline.pieces();
            let mut ring = Vec::new();
            let first = self.scene.faces.len() as u32;
            for (piece, seg) in pieces.iter().zip(&outline.segs) {
                ring.extend(piece[..piece.len() - 1].iter().map(|p| p.0));
                let mut v = Vec::new();
                for (p, nn) in piece {
                    let nn = place.dir([nn[0] * out, nn[1] * out, 0.0]);
                    v.push((up(*p, z[0]), nn));
                    v.push((up(*p, z[1]), nn));
                }
                let tris: Vec<[usize; 3]> = (0..piece.len() - 1)
                    .flat_map(|i| {
                        [
                            [2 * i, 2 * i + 2, 2 * i + 1],
                            [2 * i + 1, 2 * i + 2, 2 * i + 3],
                        ]
                    })
                    .collect();
                let surface = match *seg {
                    Seg::Line(_) => Surface::Plane {
                        origin: v[0].0,
                        normal: v[0].1,
                    },
                    Seg::Arc(c, deg) => Surface::Cylinder {
                        origin: up(c, 0.0),
                        axis: place.z,
                        radius: (piece[0].0[0] - c[0]).hypot(piece[0].0[1] - c[1]),
                        internal: out * deg < 0.0,
                    },
                };
                let f = self.face(n, surface, &v, &tris);
                rims.push((
                    piece.iter().map(|p| up(p.0, z[0])).collect(),
                    piece.iter().map(|p| up(p.0, z[1])).collect(),
                    f,
                    *seg,
                ));
            }
            // Upright edges between the pieces.
            let count = pieces.len();
            for i in 0..count {
                if count == 1 {
                    break;
                }
                let j = (i + 1) % count;
                let (p, n0) = pieces[i][pieces[i].len() - 1];
                let n1 = pieces[j][0].1;
                let smooth = n0[0] * n1[0] + n0[1] * n1[1] > 0.999;
                self.edge(
                    &[up(p, z[0]), up(p, z[1])],
                    &[first + i as u32, first + j as u32],
                    smooth,
                );
            }
            rings.push(ring);
        }
        let (points, tris) = triangulate(&rings);
        for (k, level) in z.into_iter().enumerate() {
            let normal = place.dir([0.0, 0.0, if k == 0 { -1.0 } else { 1.0 }]);
            let v: Vec<(V3, V3)> = points.iter().map(|p| (up(*p, level), normal)).collect();
            let surface = Surface::Plane {
                origin: v[0].0,
                normal,
            };
            let f = self.face(node, surface, &v, &tris);
            for (bottom, top, side, seg) in &rims {
                self.edge(if k == 0 { bottom } else { top }, &[*side, f], false);
                if let Seg::Arc(c, deg) = *seg {
                    self.round_edge(up(c, level), place.z, deg);
                }
            }
        }
    }

    /// The solid swept by a closed profile in (radius, z), counter-clockwise, around the
    /// body's z. Pieces along the axis make no face.
    pub fn revolve(&mut self, node: u32, place: Place, profile: &Outline) {
        let pieces = profile.pieces();
        let biggest = pieces.iter().flatten().fold(0.0_f64, |r, p| r.max(p.0[0]));
        let around = steps(biggest, 360.0);
        let turn = |r: f64, z: f64, i: usize| {
            let a = std::f64::consts::TAU * (i % around) as f64 / around as f64;
            [r * a.cos(), r * a.sin(), z]
        };
        let mut made: Vec<Option<u32>> = Vec::new();
        for (piece, seg) in pieces.iter().zip(&profile.segs) {
            if piece.iter().all(|p| p.0[0] < 1e-9) {
                made.push(None);
                continue;
            }
            let row = piece.len();
            let v: Vec<(V3, V3)> = (0..=around)
                .flat_map(|i| {
                    piece.iter().map(move |(p, n)| {
                        (
                            place.point(turn(p[0], p[1], i)),
                            place.dir(turn(n[0], n[1], i)),
                        )
                    })
                })
                .collect();
            let mut tris = Vec::new();
            for i in 0..around {
                for j in 0..row - 1 {
                    let a = i * row + j;
                    tris.push([a, a + row, a + 1]);
                    tris.push([a + 1, a + row, a + row + 1]);
                }
            }
            let flat = row == 2 && piece[0].1[0].abs() < 1e-9;
            let surface = if flat {
                Surface::Plane {
                    origin: v[0].0,
                    normal: v[0].1,
                }
            } else {
                swept(&place, piece, *seg)
            };
            made.push(Some(self.face(node, surface, &v, &tris)));
        }
        for i in 0..pieces.len() {
            let j = (i + 1) % pieces.len();
            let (p, n0) = pieces[i][pieces[i].len() - 1];
            let n1 = pieces[j][0].1;
            if p[0] < 1e-9 {
                continue;
            }
            let faces: Vec<u32> = [made[i], made[j]].into_iter().flatten().collect();
            let ring: Vec<V3> = (0..=around)
                .map(|k| place.point(turn(p[0], p[1], k)))
                .collect();
            let smooth = n0[0] * n1[0] + n0[1] * n1[1] > 0.999;
            self.edge(&ring, &faces, smooth);
            self.round_edge(place.point([0.0, 0.0, p[1]]), place.z, 360.0);
        }
    }

    /// Fill in the boxes of the nodes.
    pub fn finish(mut self, title: &str) -> Scene {
        for i in (0..self.scene.nodes.len()).rev() {
            let own = self.scene.faces.iter().filter(|f| f.node as usize == i);
            let below = self
                .scene
                .nodes
                .iter()
                .filter(|n| n.parent == Some(i as u32))
                .filter_map(|n| n.bbox);
            let all = own.map(|f| f.bbox).chain(below).reduce(|a, b| BBox {
                min: std::array::from_fn(|k| a.min[k].min(b.min[k])),
                max: std::array::from_fn(|k| a.max[k].max(b.max[k])),
            });
            self.scene.nodes[i].bbox = all;
        }
        self.scene.generation = 1;
        self.scene.title = title.into();
        self.scene
    }

    /// A box as a part of its own.
    pub fn block(&mut self, name: &str, min: V3, max: V3) -> u32 {
        let part = self.node(None, NodeRole::Part, name, "box");
        self.block_in(part, min, max);
        part
    }

    pub fn block_in(&mut self, node: u32, min: V3, max: V3) {
        let outline = Outline::polygon(&[
            [min[0], min[1]],
            [max[0], min[1]],
            [max[0], max[1]],
            [min[0], max[1]],
        ]);
        self.extrude(
            node,
            Place::at(0.0, 0.0, 0.0),
            &outline,
            &[],
            [min[2], max[2]],
        );
    }
}

fn sub(a: V3, b: V3) -> V3 {
    std::array::from_fn(|k| a[k] - b[k])
}

fn cross(a: V3, b: V3) -> V3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn norm(a: V3) -> f64 {
    a.iter().map(|x| x * x).sum::<f64>().sqrt()
}

/// What a piece of a profile in (radius, z) sweeps around the body's z.
fn swept(place: &Place, piece: &[(V2, V2)], seg: Seg) -> Surface {
    let ([r0, z0], [r1, z1]) = (piece[0].0, piece[piece.len() - 1].0);
    let internal = piece[0].1[0] < 0.0;
    match seg {
        Seg::Line(_) if (r1 - r0).abs() < 1e-12 => Surface::Cylinder {
            origin: place.at,
            axis: place.z,
            radius: r0,
            internal,
        },
        Seg::Line(_) => Surface::Cone {
            origin: place.point([0.0, 0.0, z0]),
            axis: place.z,
            radius: r0,
            half_angle_deg: ((r1 - r0) / (z1 - z0)).atan().to_degrees(),
            internal,
        },
        Seg::Arc([r, z], _) => {
            let minor_radius = (r0 - r).hypot(z0 - z);
            let center = place.point([0.0, 0.0, z]);
            if r.abs() < 1e-12 {
                Surface::Sphere {
                    center,
                    radius: minor_radius,
                    internal,
                }
            } else {
                Surface::Torus {
                    center,
                    axis: place.z,
                    major_radius: r,
                    minor_radius,
                }
            }
        }
    }
}

/// Ear clipping; the rings after the first are holes, all counter-clockwise.
fn triangulate(rings: &[Vec<V2>]) -> (Vec<V2>, Vec<[usize; 3]>) {
    let points: Vec<V2> = rings.iter().flatten().copied().collect();
    let turn = |a: V2, b: V2, c: V2| (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
    let mut loop_: Vec<usize> = (0..rings[0].len()).collect();
    let mut start = rings[0].len();
    let mut holes: Vec<Vec<usize>> = Vec::new();
    for r in &rings[1..] {
        holes.push((start..start + r.len()).rev().collect());
        start += r.len();
    }
    // Join each hole to the outside, rightmost first, by its shortest free bridge.
    let right = |h: &Vec<usize>| h.iter().map(|i| points[*i][0]).fold(f64::MIN, f64::max);
    holes.sort_by(|a, b| right(b).total_cmp(&right(a)));
    for h in holes {
        let crosses = |p: V2, q: V2, l: &[usize]| {
            (0..l.len()).any(|i| {
                let (a, b) = (points[l[i]], points[l[(i + 1) % l.len()]]);
                turn(p, q, a) * turn(p, q, b) < -1e-12 && turn(a, b, p) * turn(a, b, q) < -1e-12
            })
        };
        let mut best = (f64::INFINITY, 0, 0);
        for (i, a) in loop_.iter().enumerate() {
            for (j, b) in h.iter().enumerate() {
                let (p, q) = (points[*a], points[*b]);
                let d = (p[0] - q[0]).hypot(p[1] - q[1]);
                if d < best.0 && !crosses(p, q, &loop_) && !crosses(p, q, &h) {
                    best = (d, i, j);
                }
            }
        }
        let (_, i, j) = best;
        let mut joined = loop_[..=i].to_vec();
        joined.extend(h[j..].iter().chain(&h[..=j]));
        joined.extend(&loop_[i..]);
        loop_ = joined;
    }
    let mut tris = Vec::new();
    while loop_.len() > 2 {
        let n = loop_.len();
        let ear = (0..n).find(|&i| {
            let [a, b, c] = [(i + n - 1) % n, i, (i + 1) % n].map(|k| points[loop_[k]]);
            turn(a, b, c) > 1e-12
                && !loop_.iter().any(|k| {
                    let p = points[*k];
                    p != a
                        && p != b
                        && p != c
                        && turn(a, b, p) >= 0.0
                        && turn(b, c, p) >= 0.0
                        && turn(c, a, p) >= 0.0
                })
        });
        let i = ear.unwrap_or(0);
        let t = [(i + n - 1) % n, i, (i + 1) % n].map(|k| loop_[k]);
        if ear.is_some() {
            tris.push(t);
        }
        loop_.remove(i);
    }
    (points, tris)
}

fn hexagon(across: f64) -> Outline {
    let r = across / 3.0_f64.sqrt();
    let p: Vec<V2> = (0..6)
        .map(|i| {
            let a = (60.0 * f64::from(i)).to_radians();
            [r * a.cos(), r * a.sin()]
        })
        .collect();
    Outline::polygon(&p)
}

/// A plate with a bore, a pin in it and a block beside the pin, each BUILT where the pose puts it:
/// what a view must show and find when it is given the poses instead.
pub fn stood(poses: [Pose; 3]) -> Scene {
    let mut b = Builder::default();
    let [plate, pin, block] =
        ["plate", "pin", "block"].map(|name| b.node(None, NodeRole::Part, name, "cut"));
    let bore = b.node(Some(plate), NodeRole::Feature, "bore", "bore_hole");
    let square = |w: f64| Outline::polygon(&[[-w, -w], [w, -w], [w, w], [-w, w]]);
    let place = |i: usize, x, y, z| Place::at(x, y, z).moved(&poses[i]);
    let hole = Outline::circle([0.0, 0.0], 5.0);
    let at = place(0, 0.0, 0.0, 0.0);
    b.extrude(plate, at, &square(20.0), &[(bore, hole)], [0.0, 8.0]);
    let round = Outline::circle([0.0, 0.0], 4.5);
    b.extrude(pin, place(1, 0.0, 0.0, -2.0), &round, &[], [0.0, 24.0]);
    b.extrude(
        block,
        place(2, 12.0, 6.0, 8.0),
        &square(5.0),
        &[],
        [0.0, 9.0],
    );
    b.finish("stood.datum")
}

/// The demo machine.
pub fn machine() -> Scene {
    let mut b = Builder::default();
    let top = b.node(None, NodeRole::Group, "shaft_stand", "assembly");

    let base = b.node(Some(top), NodeRole::Part, "base_plate", "cut");
    let plate = b.node(Some(base), NodeRole::Feature, "plate", "rounded_box");
    let window = b.node(Some(base), NodeRole::Feature, "window", "slot");
    let mut holes = vec![(
        window,
        Outline {
            start: [-14.0, -13.0],
            segs: vec![
                Seg::Line([14.0, -13.0]),
                Seg::Arc([14.0, 0.0], 180.0),
                Seg::Line([-14.0, 13.0]),
                Seg::Arc([-14.0, 0.0], 180.0),
            ],
        },
    )];
    let feet = [[-62.0, -38.0], [62.0, -38.0], [62.0, 38.0], [-62.0, 38.0]];
    let screws = [[-42.0, -27.0], [42.0, -27.0], [42.0, 27.0], [-42.0, 27.0]];
    for c in feet {
        let n = b.node(Some(base), NodeRole::Feature, "foot_hole", "bore_hole");
        holes.push((n, Outline::circle(c, 3.3)));
    }
    for c in screws {
        let n = b.node(Some(base), NodeRole::Feature, "thread_core", "bore_hole");
        holes.push((n, Outline::circle(c, 3.0)));
    }
    b.extrude(
        plate,
        Place::at(0.0, 0.0, 0.0),
        &Outline::rounded(150.0, 100.0, 12.0),
        &holes,
        [0.0, 12.0],
    );

    let axis = 52.0;
    for side in [-1.0, 1.0] {
        let part = b.node(Some(top), NodeRole::Part, "bearing_block", "cut");
        let body = b.node(Some(part), NodeRole::Feature, "body", "extrude");
        let seat = b.node(Some(part), NodeRole::Feature, "shaft_bore", "bore_hole");
        // Seen along X: feet left and right, a round head around the shaft.
        let (w, f, h) = (20.0, 35.0, 10.0);
        let c = axis - 12.0;
        let outline = Outline {
            start: [-f, 0.0],
            segs: vec![
                Seg::Line([f, 0.0]),
                Seg::Line([f, h]),
                Seg::Line([w + 4.0, h]),
                Seg::Arc([w + 4.0, h + 4.0], -90.0),
                Seg::Line([w, c]),
                Seg::Arc([0.0, c], 180.0),
                Seg::Line([-w, h + 4.0]),
                Seg::Arc([-w - 4.0, h + 4.0], -90.0),
                Seg::Line([-f, h]),
                Seg::Line([-f, 0.0]),
            ],
        };
        b.extrude(
            body,
            Place::along_x(side * 42.0, 0.0, 12.0),
            &outline,
            &[(seat, Outline::circle([0.0, c], 10.0))],
            [-9.0, 9.0],
        );
    }

    let shaft = b.node(Some(top), NodeRole::Part, "shaft", "revolve");
    b.revolve(
        shaft,
        Place::along_x(0.0, 0.0, axis),
        &Outline {
            start: [0.0, -72.0],
            segs: vec![
                Seg::Line([8.5, -72.0]),
                Seg::Line([10.0, -70.5]),
                Seg::Line([10.0, -33.0]),
                Seg::Line([13.0, -33.0]),
                Seg::Line([13.0, -15.0]),
                Seg::Arc([15.0, -15.0], -90.0),
                Seg::Line([15.0, 13.0]),
                Seg::Arc([15.0, 15.0], -90.0),
                Seg::Line([13.0, 33.0]),
                Seg::Line([10.0, 33.0]),
                Seg::Line([10.0, 70.5]),
                Seg::Line([8.5, 72.0]),
                Seg::Line([0.0, 72.0]),
                Seg::Line([0.0, -72.0]),
            ],
        },
    );

    let wheel = b.node(Some(top), NodeRole::Part, "wheel", "cut");
    let disc = b.node(Some(wheel), NodeRole::Feature, "disc", "cylinder");
    let hub = b.node(Some(wheel), NodeRole::Feature, "hub_bore", "bore_hole");
    let mut holes = vec![(hub, Outline::circle([0.0, 0.0], 15.0))];
    for i in 0..6 {
        let a = (60.0 * f64::from(i) + 30.0).to_radians();
        let n = b.node(Some(wheel), NodeRole::Feature, "lightening", "bore_hole");
        holes.push((n, Outline::circle([25.0 * a.cos(), 25.0 * a.sin()], 5.0)));
    }
    b.extrude(
        disc,
        Place::along_x(0.0, 0.0, axis),
        &Outline::circle([0.0, 0.0], 36.0),
        &holes,
        [-8.0, 8.0],
    );

    for [x, y] in screws {
        let part = b.node(Some(top), NodeRole::Part, "m6_screw", "screw");
        let head = b.node(Some(part), NodeRole::Feature, "head", "hexagon");
        let shank = b.node(Some(part), NodeRole::Feature, "shank", "cylinder");
        let s = y.signum();
        let y = s * 29.5;
        b.extrude(head, Place::at(x, y, 22.0), &hexagon(9.0), &[], [0.0, 4.0]);
        b.revolve(
            shank,
            Place::at(x, y, 22.0),
            &Outline::polygon(&[
                [0.0, -16.0],
                [2.4, -16.0],
                [2.9, -15.5],
                [2.9, 0.0],
                [0.0, 0.0],
            ]),
        );
    }
    b.finish("shaft_stand.datum")
}

/// The scene as it comes from a server, which cuts it into its parts: each a body with a name.
/// What belongs to a part must follow each other in every list.
pub fn in_bodies(mut scene: Scene) -> Scene {
    let part = |scene: &Scene, face: u32| scene.part_of(scene.faces[face as usize].node);
    let m = &scene.mesh;
    let mut bodies: Vec<Body> = Vec::new();
    for f in 0..scene.faces.len() as u32 {
        let node = part(&scene, f).expect("a face of a part");
        match bodies.last_mut().filter(|b| b.node == node) {
            Some(b) => b.faces.end = f + 1,
            None => {
                let end = |b: &Body| (b.edges.end, b.vertices.end, b.triangles.end, b.points.end);
                let (e, v, t, p) = bodies.last().map_or((0, 0, 0, 0), end);
                bodies.push(Body {
                    node,
                    faces: f..f + 1,
                    edges: e..e,
                    vertices: v..v,
                    triangles: t..t,
                    points: p..p,
                    ..Body::default()
                });
            }
        }
        let b = bodies.last_mut().unwrap();
        while b.triangles.end < m.triangles.len() as u32
            && m.triangle_face[b.triangles.end as usize] == f
        {
            let last = m.triangles[b.triangles.end as usize].iter().max();
            b.vertices.end = b.vertices.end.max(last.unwrap() + 1);
            b.triangles.end += 1;
        }
        while (scene.edges.get(b.edges.end as usize)).is_some_and(|e| e.faces[0] < b.faces.end) {
            b.points.end += scene.edges[b.edges.end as usize].count;
            b.edges.end += 1;
        }
    }
    scene.bodies = bodies;
    decode_scene(&encode_scene(&scene).unwrap()).unwrap()
}

/// A row-by-row field of machines with at least this many triangles.
pub fn field(triangles: usize) -> Scene {
    let one = machine();
    let copies = triangles.div_ceil(one.mesh.triangles.len());
    let side = (copies as f64).sqrt().ceil() as usize;
    let mut out = Scene {
        generation: 1,
        title: format!("{copies} machines"),
        ..Default::default()
    };
    for i in 0..copies {
        let shift = [(i % side) as f64 * 170.0, (i / side) as f64 * 120.0, 0.0];
        let moved = |p: &[f32; 3]| std::array::from_fn(|k| p[k] + shift[k] as f32);
        let exact = |p: &V3| -> V3 { std::array::from_fn(|k| p[k] + shift[k]) };
        let nodes = out.nodes.len() as u32;
        let faces = out.faces.len() as u32;
        let points = out.mesh.edge_points.len() as u32;
        let vertices = out.mesh.positions.len() as u32;
        out.nodes.extend(one.nodes.iter().cloned().map(|mut n| {
            n.parent = n.parent.map(|p| p + nodes);
            n
        }));
        out.faces.extend(one.faces.iter().cloned().map(|mut f| {
            f.node += nodes;
            f
        }));
        out.edges.extend(one.edges.iter().cloned().map(|mut e| {
            e.points += points;
            e.faces.iter_mut().for_each(|f| *f += faces);
            if let Curve::Circle { center, .. } = &mut e.curve {
                *center = exact(center);
            }
            e
        }));
        let m = &mut out.mesh;
        m.positions.extend(one.mesh.positions.iter().map(moved));
        m.normals.extend(&one.mesh.normals);
        m.edge_points.extend(one.mesh.edge_points.iter().map(moved));
        let ends = one.mesh.edge_ends.iter();
        m.edge_ends.extend(ends.map(|e| e.map(|p| exact(&p))));
        m.triangles
            .extend(one.mesh.triangles.iter().map(|t| t.map(|v| v + vertices)));
        m.triangle_face
            .extend(one.mesh.triangle_face.iter().map(|f| f + faces));
    }
    out
}
