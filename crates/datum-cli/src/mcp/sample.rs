//! A small scene for the tests: a plate with two bores from a helper in a loop, and a lid.

use datum_view_proto::{
    BBox, Camera, ChainStep, ColorBy, Curve, Edge, Face, MessageRecord, MessageState, Node,
    NodeRole, PickContext, PickScope, PickedNode, Scene, SourceRef, Surface, ViewState,
    ViewerMessage,
};

use super::args::TargetArg;

pub fn word(w: &str) -> TargetArg {
    TargetArg::Named(w.to_string())
}

fn at(line: u32, column: u32, excerpt: &str) -> SourceRef {
    SourceRef {
        file: "plate.datum".into(),
        line,
        column,
        end_line: line,
        end_column: column + excerpt.len() as u32,
        excerpt: excerpt.into(),
    }
}

fn boxed(min: [f64; 3], max: [f64; 3]) -> Option<BBox> {
    Some(BBox { min, max })
}

pub fn scene() -> Scene {
    let node = |parent, role, name: &str, kind: &str, source, bbox| Node {
        parent,
        role,
        name: name.into(),
        kind: kind.into(),
        source,
        chain: Vec::new(),
        copy: None,
        bbox,
    };
    let bore = |pass: u64, x: f64| Node {
        chain: vec![
            ChainStep::Loop {
                var: "i".into(),
                pass,
                value: Some(pass.to_string()),
                at: at(87, 5, "for i in 0..2"),
            },
            ChainStep::Call {
                function: "bolt_hole".into(),
                at: at(88, 9, "bolt_hole(body, i)"),
            },
        ],
        ..node(
            Some(2),
            NodeRole::Feature,
            "bore_hole",
            "bore_hole",
            Some(at(42, 12, "bore_hole(body, 6mm, axis)")),
            boxed([x - 3.0, -3.0, 0.0], [x + 3.0, 3.0, 8.0]),
        )
    };
    let plate = boxed([-30.0, -30.0, 0.0], [30.0, 30.0, 8.0]);
    let wall = |node: u32, x: f64| Face {
        node,
        exact: true,
        surface: Surface::Cylinder {
            origin: [x, 0.0, 0.0],
            axis: [0.0, 0.0, 1.0],
            radius: 3.0,
            internal: true,
        },
        area: 48.0 * std::f64::consts::PI,
        centroid: [x, 0.0, 4.0],
        bbox: BBox {
            min: [x - 3.0, -3.0, 0.0],
            max: [x + 3.0, 3.0, 8.0],
        },
    };
    Scene {
        generation: 5,
        title: "plate.datum".into(),
        nodes: vec![
            node(None, NodeRole::Group, "tower", "assembly", None, plate),
            node(
                Some(0),
                NodeRole::Part,
                "plate",
                "part",
                Some(at(40, 5, "part(body)")),
                plate,
            ),
            node(
                Some(1),
                NodeRole::Feature,
                "plate",
                "block",
                Some(at(30, 16, "block(60mm, 60mm, 8mm)")),
                plate,
            ),
            bore(0, -20.0),
            bore(1, 20.0),
            node(Some(0), NodeRole::Part, "lid", "part", None, plate),
        ],
        faces: vec![wall(3, -20.0), wall(4, 20.0)],
        edges: vec![Edge {
            curve: Curve::Circle {
                center: [20.0, 0.0, 8.0],
                axis: [0.0, 0.0, 1.0],
                radius: 3.0,
                full: true,
            },
            length: 6.0 * std::f64::consts::PI,
            points: 0,
            count: 2,
            faces: vec![1],
            smooth: false,
        }],
        ..Scene::default()
    }
}

/// A click into the second bore.
pub fn pick() -> PickContext {
    let scene = scene();
    PickContext {
        generation: scene.generation,
        scope: PickScope::Feature,
        path: scene
            .path(4)
            .into_iter()
            .map(|i| {
                let n = &scene.nodes[i as usize];
                PickedNode {
                    role: n.role,
                    name: n.name.clone(),
                    kind: n.kind.clone(),
                    source: n.source.clone(),
                    chain: n.chain.clone(),
                    copy: n.copy,
                    bbox: n.bbox,
                }
            })
            .collect(),
        face: Some(scene.faces[1].clone()),
        point: Some([23.0, 0.0, 5.0]),
    }
}

#[allow(dead_code)]
pub fn message(id: u64, text: &str) -> MessageRecord {
    MessageRecord {
        id,
        message: ViewerMessage {
            client_id: format!("c{id}"),
            text: text.into(),
            picks: vec![pick()],
            view: ViewState {
                camera: Some(Camera {
                    eye: [100.0, -100.0, 80.0],
                    target: [0.0, 0.0, 4.0],
                    up: [0.0, 0.0, 1.0],
                    height: 90.0,
                    perspective: false,
                }),
                hidden: vec!["lid".into()],
                section: None,
                color_by: ColorBy::Part,
            },
        },
        state: MessageState::Queued,
        replies: Vec::new(),
        sent_at_generation: None,
    }
}
