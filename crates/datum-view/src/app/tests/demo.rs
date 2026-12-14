//! A small machine with everything the app has words for: an assembly, parts, steps inside
//! parts, a pattern in a loop, a copy, a bought part and a face of unknown origin.

use datum_view_proto::*;

#[derive(Default)]
pub struct Build {
    pub scene: Scene,
}

fn at(file: &str, line: u32, excerpt: &str) -> SourceRef {
    SourceRef {
        file: file.into(),
        line,
        column: 5,
        end_line: line,
        end_column: 40,
        excerpt: excerpt.into(),
    }
}

impl Build {
    pub fn node(&mut self, parent: Option<u32>, role: NodeRole, name: &str, kind: &str) -> u32 {
        self.scene.nodes.push(Node {
            parent,
            role,
            name: name.into(),
            kind: kind.into(),
            source: None,
            chain: vec![],
            copy: None,
            bbox: None,
        });
        self.scene.nodes.len() as u32 - 1
    }

    fn source(&mut self, node: u32, file: &str, line: u32, excerpt: &str) {
        self.scene.nodes[node as usize].source = Some(at(file, line, excerpt));
    }

    fn polyline(&mut self, curve: Curve, length: f64, pts: &[[f64; 3]], face: u32) {
        let m = &mut self.scene.mesh;
        self.scene.edges.push(Edge {
            curve,
            length,
            points: m.edge_points.len() as u32,
            count: pts.len() as u32,
            faces: vec![face],
            smooth: false,
        });
        m.edge_ends.push([pts[0], pts[pts.len() - 1]]);
        m.edge_points
            .extend(pts.iter().map(|p| p.map(|x| x as f32)));
    }

    pub fn face(
        &mut self,
        node: u32,
        surface: Surface,
        area: f64,
        quads: &[([[f64; 3]; 4], [f64; 3])],
    ) {
        let m = &mut self.scene.mesh;
        let face = self.scene.faces.len() as u32;
        let (mut min, mut max) = ([f64::MAX; 3], [f64::MIN; 3]);
        for (q, n) in quads {
            let first = m.positions.len() as u32;
            for p in q {
                for k in 0..3 {
                    min[k] = min[k].min(p[k]);
                    max[k] = max[k].max(p[k]);
                }
                m.positions.push(p.map(|x| x as f32));
                m.normals.push(n.map(|x| x as f32));
            }
            // Counter-clockwise seen from outside, whichever way the corners were given.
            use super::super::geo::{cross, dot, sub};
            let turned = dot(cross(sub(q[1], q[0]), sub(q[2], q[0])), *n) < 0.0;
            let [a, b] = if turned { [3, 1] } else { [1, 3] };
            m.triangles.push([first, first + a, first + 2]);
            m.triangles.push([first, first + 2, first + b]);
            m.triangle_face.extend([face, face]);
        }
        let bbox = BBox { min, max };
        self.scene.faces.push(Face {
            node,
            exact: true,
            surface,
            area,
            centroid: std::array::from_fn(|k| (min[k] + max[k]) / 2.0),
            bbox,
        });
        for n in self.scene.path(node) {
            let b = &mut self.scene.nodes[n as usize].bbox;
            let old = b.unwrap_or(bbox);
            *b = Some(BBox {
                min: std::array::from_fn(|k| old.min[k].min(min[k])),
                max: std::array::from_fn(|k| old.max[k].max(max[k])),
            });
        }
    }

    pub fn cuboid(&mut self, node: u32, a: [f64; 3], b: [f64; 3]) {
        for axis in 0..3 {
            for side in 0..2 {
                let (u, v) = ((axis + 1) % 3, (axis + 2) % 3);
                let corner = |cu: bool, cv: bool| {
                    let mut p = a;
                    p[axis] = if side == 1 { b[axis] } else { a[axis] };
                    p[u] = if cu { b[u] } else { a[u] };
                    p[v] = if cv { b[v] } else { a[v] };
                    p
                };
                let mut normal = [0.0; 3];
                normal[axis] = if side == 1 { 1.0 } else { -1.0 };
                let ring = [
                    corner(false, false),
                    corner(true, false),
                    corner(true, true),
                    corner(false, true),
                ];
                let area = (b[u] - a[u]) * (b[v] - a[v]);
                let face = self.scene.faces.len() as u32;
                self.face(
                    node,
                    Surface::Plane {
                        origin: ring[0],
                        normal,
                    },
                    area,
                    &[(ring, normal)],
                );
                for k in 0..4 {
                    let (p, q) = (ring[k], ring[(k + 1) % 4]);
                    let d: [f64; 3] = std::array::from_fn(|i| q[i] - p[i]);
                    let l = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
                    let direction = d.map(|x| x / l);
                    self.polyline(Curve::Line { direction }, l, &[p, q], face);
                }
            }
        }
    }

    /// A round wall along z; `internal`: a bore.
    pub fn round(&mut self, node: u32, c: [f64; 2], r: f64, z: [f64; 2], internal: bool) {
        const N: usize = 24;
        let on = |i: usize, z: f64| {
            let a = i as f64 / N as f64 * std::f64::consts::TAU;
            [c[0] + r * a.cos(), c[1] + r * a.sin(), z]
        };
        let quads: Vec<_> = (0..N)
            .map(|i| {
                let a = (i as f64 + 0.5) / N as f64 * std::f64::consts::TAU;
                let s = if internal { -1.0 } else { 1.0 };
                let n = [s * a.cos(), s * a.sin(), 0.0];
                (
                    [on(i, z[0]), on(i + 1, z[0]), on(i + 1, z[1]), on(i, z[1])],
                    n,
                )
            })
            .collect();
        let face = self.scene.faces.len() as u32;
        let axis = [0.0, 0.0, 1.0];
        self.face(
            node,
            Surface::Cylinder {
                origin: [c[0], c[1], 0.0],
                axis,
                radius: r,
                internal,
            },
            std::f64::consts::TAU * r * (z[1] - z[0]),
            &quads,
        );
        for z in z {
            let ring: Vec<_> = (0..=N).map(|i| on(i, z)).collect();
            let circle = Curve::Circle {
                center: [c[0], c[1], z],
                axis,
                radius: r,
                full: true,
            };
            self.polyline(circle, std::f64::consts::TAU * r, &ring, face);
        }
    }
}

/// The demo assembly: a head plate with four bores made in a loop, two legs, a screw.
pub fn scene(generation: u64) -> Scene {
    use NodeRole::*;
    let mut b = Build::default();
    let rig = b.node(None, Group, "kopf_assembly", "assembly");
    b.source(
        rig,
        "kopf_assembly.datum",
        12,
        "assembly { kopf, leg, leg }",
    );

    let kopf = b.node(Some(rig), Part, "2101_kopf", "cut");
    b.source(kopf, "kopf.datum", 31, "let body = cut(plate, bores);");
    let plate = b.node(Some(kopf), Feature, "plate", "box");
    b.source(
        plate,
        "kopf.datum",
        28,
        "let plate = box(120mm, 80mm, 12mm);",
    );
    b.cuboid(plate, [0.0, 0.0, 60.0], [120.0, 80.0, 72.0]);
    let union = b.node(Some(kopf), Feature, "bores", "union");
    b.source(
        union,
        "kopf.datum",
        40,
        "let bores = union(bore_row(n: 4));",
    );
    for i in 0..4 {
        let bore = b.node(Some(union), Feature, "bore_hole", "cylinder");
        b.source(
            bore,
            "kopf.datum",
            42,
            "cylinder(d: 6mm, h: 20mm).at(x: 15mm + i * 30mm)",
        );
        b.scene.nodes[bore as usize].chain = vec![
            ChainStep::Loop {
                var: "i".into(),
                pass: i,
                value: Some(i.to_string()),
                at: at("kopf.datum", 41, "for i in 0..n"),
            },
            ChainStep::Call {
                function: "bore_row".into(),
                at: at("kopf.datum", 88, "bore_row(n: 4)"),
            },
        ];
        b.round(
            bore,
            [15.0 + 30.0 * i as f64, 40.0],
            3.0,
            [60.0, 72.0],
            true,
        );
    }

    for k in 0..2 {
        let leg = b.node(Some(rig), Part, "2102_leg", "extrude");
        b.source(leg, "leg.datum", 9, "extrude(profile, 60mm)");
        b.scene.nodes[leg as usize].copy = Some(k);
        let x = 8.0 + 90.0 * f64::from(k);
        b.cuboid(leg, [x, 30.0, 0.0], [x + 14.0, 50.0, 60.0]);
    }

    let screw = b.node(Some(rig), Part, "M6x20_ISO4762", "");
    b.round(screw, [15.0, 40.0], 5.0, [72.0, 78.0], false);
    let last = b.scene.faces.len() - 1;
    b.scene.faces[last].exact = false;

    b.scene.generation = generation;
    b.scene.title = "kopf_assembly.datum".into();
    b.scene
}

/// An assembly of many parts, for the tree.
pub fn crowd(parts: usize, steps: usize) -> Scene {
    let mut b = Build::default();
    let rig = b.node(None, NodeRole::Group, "crowd", "assembly");
    for p in 0..parts {
        let part = b.node(Some(rig), NodeRole::Part, &format!("part_{p}"), "cut");
        for s in 0..steps {
            b.node(
                Some(part),
                NodeRole::Feature,
                &format!("step_{p}_{s}"),
                "box",
            );
        }
    }
    b.cuboid(1, [0.0; 3], [10.0; 3]);
    b.scene.generation = 1;
    b.scene
}

pub fn node(s: &Scene, name: &str, nth: usize) -> u32 {
    let mut found = (0..s.nodes.len() as u32).filter(|i| s.nodes[*i as usize].name == name);
    found
        .nth(nth)
        .unwrap_or_else(|| panic!("no node {name} {nth}"))
}

/// The last face at or below a node.
pub fn face_of(s: &Scene, node: u32) -> u32 {
    (0..s.faces.len() as u32)
        .rfind(|f| s.is_below(s.faces[*f as usize].node, node))
        .expect("a face")
}
