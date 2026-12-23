//! Scenes in pieces: what the browser puts together from the frames it is sent.

use std::sync::Arc;

use datum_view_proto::*;

/// A flat triangle with a hole of `size` in its numbers, so that two sizes are two shapes.
fn shape(size: f64) -> Shape {
    let corner = |p: [f64; 3]| p.map(|x| x as f32);
    let ends = [[0.0; 3], [size, 0.0, 0.0]];
    Shape {
        faces: vec![FaceShape {
            surface: Surface::Plane {
                origin: [0.0; 3],
                normal: [0.0, 0.0, 1.0],
            },
            area: size * size / 2.0,
            centroid: [size / 3.0, size / 3.0, 0.0],
            bbox: BBox {
                min: [0.0; 3],
                max: [size, size, 0.0],
            },
        }],
        edges: vec![Edge {
            curve: Curve::Line {
                direction: [1.0, 0.0, 0.0],
            },
            length: size,
            points: 0,
            count: 2,
            faces: vec![0],
            smooth: false,
        }],
        mesh: Mesh {
            positions: [ends[0], ends[1], [0.0, size, 0.0]].map(corner).to_vec(),
            normals: vec![[0.0, 0.0, 1.0]; 3],
            triangles: vec![[0, 1, 2]],
            triangle_face: vec![0],
            edge_points: ends.map(corner).to_vec(),
            edge_ends: vec![ends],
        },
    }
}

fn at(x: f64) -> Placement {
    Placement {
        shift: [x, 0.0, 0.0],
        ..Placement::HERE
    }
}

/// Turned by an angle that has no quarter turns in it.
fn askew() -> Placement {
    Placement {
        turn: [[0.8, -0.6, 0.0], [0.6, 0.8, 0.0], [0.0, 0.0, 1.0]],
        shift: [1.0, 2.0, 3.0],
    }
}

/// A build, as the server has it: its frames, and the scene they are.
struct Sent {
    scene: Scene,
    word: Vec<u8>,
    chunks: Vec<(ChunkId, Vec<u8>)>,
}

fn build(generation: u64, parts: &[(&str, f64, Placement)]) -> Sent {
    let mut scene = Scene {
        generation,
        title: "parts.datum".into(),
        ..Scene::default()
    };
    let mut packed = std::collections::BTreeMap::new();
    for (i, (name, size, placement)) in parts.iter().enumerate() {
        scene.nodes.push(Node {
            parent: None,
            role: NodeRole::Part,
            name: name.to_string(),
            kind: "box".into(),
            source: None,
            chain: vec![],
            copy: None,
            bbox: None,
        });
        let chunk = shape(*size).pack().unwrap();
        let boxes = shape(*size)
            .faces
            .into_iter()
            .map(|f| placement.bbox(&f.bbox));
        let placed = Placed {
            chunk: chunk.id,
            node: i as u32,
            placement: *placement,
            faces: vec![FaceRun(i as u32, true, 1)],
            boxes: boxes.filter(|_| !placement.keeps_boxes()).collect(),
        };
        scene.add(shape(*size), &placed).unwrap();
        packed.insert(chunk.id, chunk.bytes);
    }
    let file = scene_file(&scene, &packed).unwrap();
    assert_eq!(decode_scene(&file).unwrap(), scene);
    let pieces = Pieces::of_file(&file).unwrap();
    let (_, bodies) = pieces.scene().unwrap();
    let word = SceneWord::Scene {
        generation,
        table: pieces.table,
    };
    let frame = |id: ChunkId| (id, Frame::Chunk(id, pieces.chunks[&id]).bytes().unwrap());
    Sent {
        word: Frame::Word(word).bytes().unwrap(),
        chunks: std::iter::once(pieces.table)
            .chain(bodies)
            .map(frame)
            .collect(),
        scene,
    }
}

fn complete(got: Option<Arrived>) -> Option<Arc<Scene>> {
    match got {
        Some(Arrived::Scene(scene)) => Some(scene),
        None => None,
        other => panic!("{other:?}"),
    }
}

/// Send what the page does not hold; the scene, and how many chunks went out.
fn send(page: &mut Assembler, sent: &Sent) -> (Arc<Scene>, usize) {
    let holds = page.holds();
    let mut got = complete(page.take(sent.word.clone()).unwrap());
    let missing = sent.chunks.iter().filter(|(id, _)| !holds.contains(id));
    let missing: Vec<_> = missing.collect();
    for (_, frame) in &missing {
        assert!(got.is_none(), "complete before all of it was here");
        got = complete(page.take(frame.clone()).unwrap());
    }
    (got.expect("not complete"), missing.len())
}

// Value: protects=the scene in the browser is the one the server has, whatever it was sent and what
// it had; fails_when=a body taken over from the scene before differs from one that is sent.
#[test]
fn what_changed_is_enough_and_gives_the_same_scene() {
    let first = build(
        1,
        &[
            ("a", 1.0, at(0.0)),
            ("b", 2.0, at(5.0)),
            ("c", 3.0, askew()),
        ],
    );
    let mut page = Assembler::default();
    let (shown, chunks) = send(&mut page, &first);
    assert_eq!((&*shown, chunks), (&first.scene, 4));

    // Another number for everything, one more part, `b` changed and `a` moved.
    let next = build(
        2,
        &[
            ("new", 3.0, at(1.0)),
            ("c", 3.0, askew()),
            ("a", 1.0, at(7.0)),
            ("b", 2.5, at(5.0)),
        ],
    );
    let (shown, chunks) = send(&mut page, &next);
    assert_eq!((&*shown, chunks), (&next.scene, 2), "a table and `b`");
    let mut empty = Assembler::default();
    assert_eq!(*send(&mut empty, &next).0, next.scene);

    // The same again, as another build: not even a table.
    let mut again = next.scene.clone();
    again.generation = 3;
    let word = SceneWord::Scene {
        generation: 3,
        table: next.chunks[0].0,
    };
    let word = Frame::Word(word).bytes().unwrap();
    assert_eq!(*complete(page.take(word.clone()).unwrap()).unwrap(), again);
    // Nobody shows the last one any more: it is made of what is held.
    drop(shown);
    assert_eq!(*complete(page.take(word).unwrap()).unwrap(), again);
}

// Value: protects=the same scene in whatever order its bodies come; fails_when=the assembler relies
// on the order of the frames, or takes a scene for complete that lacks a body.
#[test]
fn the_order_of_arrival_does_not_matter() {
    let sent = build(
        1,
        &[
            ("a", 1.0, at(0.0)),
            ("b", 2.0, at(5.0)),
            ("a2", 1.0, askew()),
        ],
    );
    let mut frames = vec![&sent.word];
    frames.extend(sent.chunks.iter().map(|(_, frame)| frame));
    assert_eq!(frames.len(), 4, "two parts of one shape are one chunk");
    // All 24 orders of the four.
    for order in 0..24 {
        let mut left = frames.clone();
        let mut page = Assembler::default();
        let mut got = None;
        for k in [order / 6, order / 2 % 3, order % 2, 0] {
            assert!(got.is_none());
            got = complete(page.take(left.remove(k).clone()).unwrap());
        }
        assert_eq!(*got.expect("not complete"), sent.scene, "order {order}");
    }
}

// Value: protects=the last good scene and the memory of the page; fails_when=a scene that was
// replaced or given up is still completed, or a chunk stays that the server took back.
#[test]
fn a_scene_that_is_replaced_or_given_up_never_arrives() {
    let mut page = Assembler::default();
    let (one, two) = (
        build(1, &[("a", 1.0, at(0.0)), ("b", 2.0, at(5.0))]),
        build(2, &[("a", 1.0, at(0.0)), ("b", 3.0, at(5.0))]),
    );
    assert!(page.take(one.word.clone()).unwrap().is_none());
    assert!(page.take(one.chunks[0].1.clone()).unwrap().is_none());
    // The next build is faster than the connection.
    let (shown, _) = send(&mut page, &two);
    assert_eq!(*shown, two.scene);
    for (_, late) in &one.chunks {
        assert!(page.take(late.clone()).unwrap().is_none());
    }
    // The connection is lost in the middle of one.
    let gone: Vec<ChunkId> = one.chunks.iter().map(|(id, _)| *id).collect();
    let forget = SceneWord::Forget {
        chunks: gone.clone(),
    };
    page.take(Frame::Word(forget).bytes().unwrap()).unwrap();
    assert!(gone.iter().all(|id| !page.holds().contains(id)));
    assert_eq!(page.holds().len(), 2, "the table and `b` of the second");
    assert!(page.take(one.word.clone()).unwrap().is_none());
    page.stop();
    for (_, late) in &one.chunks {
        assert!(page.take(late.clone()).unwrap().is_none());
    }
}

// Value: protects=the page from frames it was not made for; fails_when=one is taken for something
// else, or a scene with a wrong table is shown.
#[test]
fn frames_that_make_no_sense_are_refused() {
    let sent = build(1, &[("a", 1.0, at(0.0)), ("b", 2.0, askew())]);
    let mut other = sent.word.clone();
    other[0] = PROTO_VERSION + 1;
    let refused = Assembler::default().take(other);
    assert!(
        matches!(refused, Err(ProtoError::Version { .. })),
        "{refused:?}"
    );
    for bad in [
        vec![],
        vec![PROTO_VERSION],
        vec![PROTO_VERSION, 9],
        vec![PROTO_VERSION, 1, 0],
        vec![PROTO_VERSION, 2, b'{'],
    ] {
        let refused = Assembler::default().take(bad);
        assert!(matches!(refused, Err(ProtoError::Decode(_))), "{refused:?}");
    }

    type Break = fn(&mut Table);
    let broken: [(&str, Break); 7] = [
        ("node's parent", |t| t.nodes[0].parent = Some(1)),
        ("face's node", |t| t.bodies[0].node = 2),
        ("face's node", |t| t.bodies[0].faces[0].0 = 2),
        ("more or fewer faces", |t| t.bodies[0].faces[0].2 = 2),
        ("more or fewer faces", |t| t.bodies[0].faces.clear()),
        ("number of a body's boxes", |t| t.bodies[1].boxes.clear()),
        // Sizes are only a hint: this one is taken, and must not take all memory.
        ("", |t| t.sizes = [u32::MAX; 5]),
    ];
    let shown = |before: bool| {
        let mut page = Assembler::default();
        let scene = before.then(|| send(&mut page, &sent).0);
        (page, scene)
    };
    // To a page that has nothing yet, and to one that takes the bodies over from what it shows.
    for ((what, break_it), before) in broken.into_iter().flat_map(|b| [(b, false), (b, true)]) {
        let mut table = Table::of(&sent.scene);
        break_it(&mut table);
        let packed = Packed::new(&serde_json::to_vec(&table).unwrap()).unwrap();
        let word = SceneWord::Scene {
            generation: 2,
            table: packed.id,
        };
        let (mut page, _shown) = shown(before);
        // The boxes of a body that is taken over are those it has.
        let what = if before && what.contains("boxes") {
            ""
        } else {
            what
        };
        for (_, body) in &sent.chunks[1..] {
            page.take(body.clone()).unwrap();
        }
        page.take(Frame::Word(word).bytes().unwrap()).unwrap();
        let table = Frame::Chunk(packed.id, &packed.bytes).bytes().unwrap();
        match page.take(table) {
            Err(ProtoError::Decode(why)) => assert!(why.contains(what), "{what}: {why}"),
            got => assert!(
                what.is_empty() && complete(got.unwrap()).is_some(),
                "{what}"
            ),
        }
    }
}

// Value: protects=a body of the running build is told from a scene; fails_when=it ends the scene
// that is shown, or comes out as another body than the one sent.
#[test]
fn an_early_body_is_not_a_scene() {
    let mut page = Assembler::default();
    let packed = shape(4.0).pack().unwrap();
    let early = SceneWord::Early {
        generation: 7,
        body: Early {
            part: "lid".into(),
            chunk: packed.id,
            placement: askew(),
        },
    };
    let word = Frame::Word(early).bytes().unwrap();
    assert!(page.take(word.clone()).is_err(), "its chunk is not here");
    let chunk = Frame::Chunk(packed.id, &packed.bytes).bytes().unwrap();
    assert!(page.take(chunk).unwrap().is_none());
    match page.take(word).unwrap() {
        Some(Arrived::Early {
            generation: 7,
            body,
            shape: got,
        }) => {
            assert_eq!((&*body.part, body.placement), ("lid", askew()));
            assert_eq!(*got, shape(4.0));
        }
        other => panic!("{other:?}"),
    }
}
