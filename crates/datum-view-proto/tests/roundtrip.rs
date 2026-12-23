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
        assemblies: Vec::new(),
        mesh: Mesh {
            positions: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.5, 0.0]],
            normals: vec![[0.0, 0.0, 1.0]; 3],
            triangles: vec![[0, 1, 2]],
            triangle_face: vec![0],
            edge_points: vec![[0.0; 3], [1.0, 0.0, 0.0]],
            // More digits than the mesh has.
            edge_ends: vec![[[0.0, 1.0 / 3.0, -0.1], [1.0, 1.0 / 3.0, 1e4 + 1e-9]]],
        },
        bodies: vec![],
    }
}

#[test]
fn a_scene_survives_the_wire_and_encodes_the_same_twice() {
    let s = scene();
    let bytes = encode_scene(&s).unwrap();
    assert_eq!(bytes, encode_scene(&s).unwrap());
    let mut got = decode_scene(&bytes).unwrap();
    // Nobody had cut it, so it came as one body.
    let bodies = std::mem::take(&mut got.bodies);
    assert_eq!((bodies.len(), bodies[0].vertices.clone()), (1, 0..3));
    assert_eq!(got, s);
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
    type Break = fn(&mut Scene);
    let broken: [(&str, Break); 13] = [
        ("number of normals", |s| s.mesh.normals.truncate(2)),
        ("number of normals", |s| s.mesh.normals.push([0.0; 3])),
        ("number of triangle faces", |s| s.mesh.triangle_face.clear()),
        ("number of triangle faces", |s| {
            s.mesh.triangle_face.push(0);
        }),
        ("triangle's vertex", |s| s.mesh.triangles[0][2] = 3),
        ("triangle's face", |s| s.mesh.triangle_face[0] = 1),
        ("face's node", |s| s.faces[0].node = 2),
        ("node's parent", |s| s.nodes[1].parent = Some(1)),
        ("node's parent", |s| s.nodes[0].parent = Some(1)),
        ("edge's points", |s| s.edges[0].count = 3),
        // Added up in 32 bits, as the browser counts, this is 1.
        ("edge's points", |s| s.edges[0].points = u32::MAX),
        ("edge's face", |s| s.edges[0].faces.push(1)),
        ("number of edge ends", |s| s.mesh.edge_ends.clear()),
    ];
    for (what, break_it) in broken {
        let mut s = scene();
        break_it(&mut s);
        // Found where it is written, or by whoever reads it.
        match encode_scene(&s).and_then(|bytes| decode_scene(&bytes)) {
            Err(ProtoError::Decode(why)) => assert!(why.contains(what), "{what}: {why}"),
            other => panic!("{what}: {other:?}"),
        }
    }
}

#[test]
fn the_breadcrumb_runs_from_the_part_to_the_feature() {
    let s = scene();
    assert_eq!(s.path(1), vec![0, 1]);
    assert_eq!(s.part_of(1), Some(0));
    assert!(s.is_below(1, 0) && !s.is_below(0, 1));
    assert!(s.path(9).is_empty());
}

fn change() -> ParamChange {
    ParamChange {
        name: "lib::maschine_t.hub".into(),
        source: Some(SourceRef::default()),
        from: Some("40mm".into()),
        to: "45.5mm".into(),
        formula: Some("b + 10mm".into()),
    }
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
        ServerMsg::Params {
            params: Some(Params {
                of: ParamsOf::Design,
                rows: vec![ParamRow {
                    name: "c.tb".into(),
                    group: Some(("context c".into(), "tb".into())),
                    source: Some(SourceRef::default()),
                    doc: None,
                    dimension: "Length".into(),
                    unit: "mm".into(),
                    value: Some(4.0),
                    own: Some(0.1 + 0.2),
                    pin: Some("4mm".into()),
                    formula: None,
                    range: Some([0.0, 6.0]),
                    error: None,
                    since: 2,
                }],
                heard: 3,
            }),
        },
        ServerMsg::Agent {
            link: AgentLink::Polling,
        },
        ServerMsg::Build(BuildStatus {
            generation: 5,
            state: BuildState::TimedOut { seconds: 300.0 },
            shown: Some(4),
            finished: Some(5),
            tried: vec![change()],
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
    let plane = SectionPlane {
        normal: [0.0, 0.6, 0.8],
        offset: 1.0 / 3.0,
    };
    let point = |rule| {
        Query::Point(PointOn {
            on: Target::Edge { edge: 3 },
            rule,
            near: [0.1, 1.0 / 7.0, 1e4],
        })
    };
    let from = [1.0 / 3.0; 3];
    for query in [
        Query::Measure {
            a: Target::Face { face: 1 },
            b: Some(Target::Point {
                at: [1.0, 2.0, 3.0],
            }),
        },
        point(PointRule::Nearest),
        point(PointRule::Middle),
        point(PointRule::OnPlane { plane }),
        point(PointRule::Foot { from }),
        point(PointRule::FootOnPlane { from, plane }),
        point(PointRule::Crossing { edge: 9 }),
    ] {
        let c = ClientMsg::Query {
            request: 1,
            generation: 2,
            query,
        };
        let text = serde_json::to_string(&c).unwrap();
        assert_eq!(serde_json::from_str::<ClientMsg>(&text).unwrap(), c);
    }
    let set = |edited| ClientMsg::SetParams {
        pins: [("c.tb".to_string(), "4mm".to_string())].into(),
        live: true,
        edited,
    };
    for c in [
        set(None),
        set(Some([("c.tb".to_string(), 2)].into())),
        ClientMsg::Unusable {
            chunks: vec![ChunkId([171; 16])],
            again: true,
        },
    ] {
        let text = serde_json::to_string(&c).unwrap();
        assert_eq!(serde_json::from_str::<ClientMsg>(&text).unwrap(), c);
    }
}

/// The views of the clicks are drawn again on the other side, so no digit may be lost.
#[test]
fn a_message_arrives_with_every_view_and_measurement() {
    let view = |x: f64| ViewState {
        generation: 7,
        camera: Some(Camera {
            eye: [x, 0.1 + 0.2, 1.0 / 3.0],
            target: [0.0, -0.0, 1e-17],
            up: [0.0, 0.6, 0.8],
            height: 123.456789012345,
            perspective: true,
        }),
        size: [1013.3333129882813, 622.0],
        hidden: vec!["lid".into()],
        hidden_nodes: vec![4, 17],
        section: Some(SectionPlane {
            normal: [0.0, -1.0, 0.0],
            offset: -12.7,
        }),
        color_by: ColorBy::Feature,
        apart: None,
    };
    let pick = |x: f64, face_index| PickContext {
        generation: 7,
        scope: PickScope::Face,
        path: Vec::new(),
        face: None,
        point: Some([1.0 / 7.0, 0.0, 2.0]),
        node: 1,
        face_index,
        view: Some(view(x)),
    };
    let sent = ViewerMessage {
        client_id: "a".into(),
        text: "align this with that".into(),
        picks: vec![pick(0.1, Some(0)), pick(0.7, None)],
        parameters: vec![change()],
        measurements: vec![MeasureContext {
            generation: 6,
            kind: MeasureKind::Distance,
            shown: "12.346 mm".into(),
            value: 12.345_678_9,
            exact: true,
            ends: vec![
                MeasuredEnd {
                    name: "corner of plate".into(),
                    snap: Some(SnapKind::End),
                    at: Some([1.0 / 3.0, 0.0, 0.0]),
                    on: Some(pick(0.2, Some(3))),
                    plane: None,
                },
                MeasuredEnd {
                    name: "in free space".into(),
                    snap: Some(SnapKind::Grid),
                    at: Some([0.0, 10.0, 4.0]),
                    on: None,
                    plane: Some(FreePlane {
                        name: "Top".into(),
                        origin: [0.0; 3],
                        normal: [0.0, 0.0, 1.0],
                        height: 4.0,
                    }),
                },
            ],
            line: vec![[1.0 / 3.0, 0.0, 0.0], [0.0, 10.0, 4.0]],
            numbers: Measurement {
                delta: Some([0.1, 0.2, 0.3]),
                ..Default::default()
            },
            view: Some(view(0.4)),
        }],
        view: view(1e9),
    };
    assert_eq!(sent.builds().collect::<Vec<_>>(), [7, 7, 6]);
    let text = serde_json::to_string(&ClientMsg::Send(sent.clone())).unwrap();
    let got = serde_json::from_str::<ClientMsg>(&text).unwrap();
    assert_eq!(got, ClientMsg::Send(sent.clone()));
    let about_all = ViewerMessage {
        picks: Vec::new(),
        ..sent
    };
    assert_eq!(about_all.builds().collect::<Vec<_>>(), [7, 6]);
}

#[test]
fn a_page_can_take_a_question_back() {
    let cancel = ClientMsg::Cancel { request: 7 };
    let text = serde_json::to_string(&cancel).unwrap();
    assert_eq!(text, r#"{"type":"cancel","request":7}"#);
    assert_eq!(serde_json::from_str::<ClientMsg>(&text).unwrap(), cancel);
}
