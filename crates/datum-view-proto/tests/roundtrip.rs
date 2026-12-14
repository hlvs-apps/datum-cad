use datum_view_proto::*;

fn scene() -> Scene {
    let node = |parent, role, name: &str| Node {
        parent,
        role,
        name: name.into(),
        kind: "cut".into(),
        source: None,
        chain: vec![ChainStep::Loop {
            var: "i".into(),
            pass: 2,
            value: Some("2".into()),
            at: SourceRef::default(),
        }],
        copy: None,
        bbox: None,
    };
    Scene {
        generation: 7,
        title: "plate.datum".into(),
        nodes: vec![
            node(None, NodeRole::Part, "plate"),
            node(Some(0), NodeRole::Feature, "bore_hole"),
        ],
        faces: vec![Face {
            node: 1,
            exact: true,
            surface: Surface::Cylinder {
                origin: [0.1, 0.2, 0.3],
                axis: [0.0, 0.0, 1.0],
                radius: 3.0,
                internal: true,
            },
            area: 1.0 / 3.0,
            centroid: [0.0; 3],
            bbox: BBox {
                min: [0.0; 3],
                max: [1.0; 3],
            },
        }],
        edges: vec![Edge {
            curve: Curve::Line {
                direction: [1.0, 0.0, 0.0],
            },
            length: 1.0,
            points: 0,
            count: 2,
            faces: vec![0],
            smooth: false,
        }],
        mesh: Mesh {
            positions: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.5, 0.0]],
            normals: vec![[0.0, 0.0, 1.0]; 3],
            triangles: vec![[0, 1, 2]],
            triangle_face: vec![0],
            edge_points: vec![[0.0; 3], [1.0, 0.0, 0.0]],
        },
    }
}

#[test]
fn a_scene_survives_the_wire_and_encodes_the_same_twice() {
    let s = scene();
    let bytes = encode_scene(&s).unwrap();
    assert_eq!(bytes, encode_scene(&s).unwrap());
    assert_eq!(decode_scene(&bytes).unwrap(), s);
}

#[test]
fn another_version_is_named_not_misread() {
    let mut bytes = encode_scene(&scene()).unwrap();
    bytes[0] = PROTO_VERSION + 1;
    assert_eq!(
        decode_scene(&bytes),
        Err(ProtoError::Version {
            theirs: PROTO_VERSION + 1,
            ours: PROTO_VERSION
        })
    );
}

#[test]
fn a_cut_off_or_inconsistent_frame_is_an_error() {
    let bytes = encode_scene(&scene()).unwrap();
    for n in 0..bytes.len() {
        assert!(decode_scene(&bytes[..n]).is_err(), "{n} bytes");
    }
    let mut s = scene();
    s.mesh.triangle_face = vec![9];
    assert!(decode_scene(&encode_scene(&s).unwrap()).is_err());
    let mut s = scene();
    s.nodes[1].parent = Some(1);
    assert!(decode_scene(&encode_scene(&s).unwrap()).is_err());
}

#[test]
fn the_breadcrumb_runs_from_the_part_to_the_feature() {
    let s = scene();
    assert_eq!(s.path(1), vec![0, 1]);
    assert_eq!(s.part_of(1), Some(0));
    assert!(s.is_below(1, 0) && !s.is_below(0, 1));
    assert!(s.path(9).is_empty());
}

#[test]
fn session_messages_are_json_both_ways() {
    let msgs = vec![
        ServerMsg::Answer {
            request: 1,
            result: Err(QueryError::StaleRef {
                built: 3,
                current: 4,
            }),
        },
        ServerMsg::Answer {
            request: 2,
            result: Ok(Answer::Measure(Measurement {
                distance: Some(2.5),
                ..Default::default()
            })),
        },
        ServerMsg::Params { params: None },
        ServerMsg::Agent {
            link: AgentLink::Polling,
        },
        ServerMsg::Build(BuildStatus {
            generation: 5,
            state: BuildState::TimedOut { seconds: 300.0 },
            shown: Some(4),
            finished: Some(5),
        }),
    ];
    for m in msgs {
        let text = serde_json::to_string(&m).unwrap();
        assert_eq!(
            serde_json::from_str::<ServerMsg>(&text).unwrap(),
            m,
            "{text}"
        );
    }
    let c = ClientMsg::Query {
        request: 1,
        generation: 2,
        query: Query::Measure {
            a: Target::Face { face: 1 },
            b: Some(Target::Point {
                at: [1.0, 2.0, 3.0],
            }),
        },
    };
    let text = serde_json::to_string(&c).unwrap();
    assert_eq!(serde_json::from_str::<ClientMsg>(&text).unwrap(), c);
}
