//! What of a scene goes to which tab, and what goes before the build is done.

use super::tabs::{Browser, Got};
use super::*;
use datum_view_proto::{
    scene_file, Assembler, BBox, ChunkId, ClientMsg, Early, FaceRun, FaceShape, Packed, Placed,
    Placement, ServerMsg, Shape, Surface,
};

/// The parts of a machine: name, size, place along X.
type Parts<'a> = [(&'a str, f64, f64)];

/// A body that is a flat square of `size`.
fn square(size: f64) -> Shape {
    let s = size as f32;
    let mut shape = Shape::default();
    shape.faces.push(FaceShape {
        surface: Surface::Plane {
            origin: [0.0; 3],
            normal: [0.0, 0.0, 1.0],
        },
        area: size * size,
        centroid: [size / 2.0, size / 2.0, 0.0],
        bbox: BBox {
            min: [0.0; 3],
            max: [size, size, 0.0],
        },
    });
    let m = &mut shape.mesh;
    m.positions = vec![[0.0; 3], [s, 0.0, 0.0], [s, s, 0.0], [0.0, s, 0.0]];
    m.normals = vec![[0.0, 0.0, 1.0]; 4];
    m.triangles = vec![[0, 1, 2], [0, 2, 3]];
    m.triangle_face = vec![0; 2];
    shape
}

fn at(x: f64) -> Placement {
    Placement {
        shift: [x, 0.0, 0.0],
        ..Placement::HERE
    }
}

fn machine(parts: &Parts) -> Scene {
    let mut scene = scene("machine");
    scene.nodes[0].role = NodeRole::Group;
    for (i, (name, size, x)) in (1..).zip(parts) {
        scene.nodes.push(node(Some(0), NodeRole::Part, name, i));
        let placed = Placed {
            chunk: square(*size).pack().unwrap().id,
            node: i,
            placement: at(*x),
            faces: vec![FaceRun(i, true, 1)],
            boxes: vec![],
        };
        scene.add(square(*size), &placed).unwrap();
    }
    scene
}

impl Bench {
    /// What the next `good` build makes.
    fn machine(&self, parts: &Parts) -> Scene {
        let packed = parts
            .iter()
            .map(|(_, size, _)| square(*size).pack().unwrap());
        let chunks = packed.map(|p| (p.id, p.bytes)).collect();
        let scene = machine(parts);
        self.put("scene.bin", &scene_file(&scene, &chunks).unwrap());
        scene
    }

    /// What the build child does to say that a body is finished.
    fn finished(&self, (part, size, x): (&str, f64, f64)) -> String {
        let Packed { id, bytes } = square(size).pack().unwrap();
        let file = format!("{id}.chunk");
        self.put(&file, &bytes);
        let early = Early {
            part: part.into(),
            chunk: id,
            placement: at(x),
        };
        let line = serde_json::to_string(&early).unwrap();
        format!("cp \"$here/{file}\" \"$out/\"; echo '{line}'; ")
    }
}

fn of(size: f64) -> ChunkId {
    square(size).pack().unwrap().id
}

/// The scene as the tab must have it.
fn numbered(mut scene: Scene, generation: u64) -> Scene {
    scene.generation = generation;
    scene
}

async fn forgets(tab: &mut Browser) -> Vec<ChunkId> {
    loop {
        if let Got::Forget(chunks) = tab.next().await.expect("the server hung up") {
            return chunks;
        }
    }
}

// Value: protects=a change costs what it changes, on every connection; fails_when=a body goes out
// that the tab holds, one is missing, or a tab is taken for another one.
#[tokio::test]
async fn a_tab_gets_only_what_it_does_not_hold() {
    let bench = Bench::new().await;
    let first = bench.machine(&[("lid", 1.0, 0.0), ("box", 2.0, 5.0), ("foot", 3.0, 0.0)]);
    bench.show().await;
    let mut one = Browser::connect(&bench).await;
    assert_eq!(*one.until_scene().await, numbered(first, 1));
    assert_eq!(one.chunks.len(), 4, "a table and three bodies");
    assert_eq!(one.chunks[1..], [of(1.0), of(2.0), of(3.0)]);

    // `box` is another one, `foot` has moved, and both stand elsewhere in the lists.
    let second = [
        ("new", 1.0, 9.0),
        ("foot", 3.0, 1.0),
        ("box", 2.5, 5.0),
        ("lid", 1.0, 0.0),
    ];
    let scene = numbered(bench.machine(&second), 2);
    one.chunks.clear();
    bench.show().await;
    let shown = one.until_scene().await;
    assert_eq!(*shown, scene);
    assert_eq!((one.chunks.len(), one.chunks[1]), (2, of(2.5)));
    // The old table and the old `box`.
    let gone = forgets(&mut one).await;
    assert_eq!((gone.len(), gone.contains(&of(2.0))), (2, true));
    assert_eq!(one.scenes.holds().len(), 4);

    // Another tab has nothing yet, and gets all of it. From then on both get the same.
    let mut two = Browser::connect(&bench).await;
    assert_eq!(*two.until_scene().await, scene);
    assert_eq!(two.chunks.len(), 4);
    let third = numbered(bench.machine(&[("lid", 4.0, 0.0)]), 3);
    bench.show().await;
    for tab in [&mut one, &mut two] {
        tab.chunks.clear();
        assert_eq!(*tab.until_scene().await, third);
        assert_eq!((tab.chunks.len(), tab.chunks[1]), (2, of(4.0)));
        assert_eq!(forgets(tab).await.len(), 4);
        assert_eq!(tab.scenes.holds().len(), 2, "never more than the scene");
    }

    // Built again without a change: a few bytes, and it is build 4 all the same.
    (one.bytes, one.chunks) = (0, vec![]);
    bench.show().await;
    assert_eq!(*one.until_scene().await, numbered(third, 4));
    assert!(
        one.chunks.is_empty() && one.bytes < 200,
        "{} bytes",
        one.bytes
    );
}

// Value: protects=a lost connection over a VPN costs nothing again; fails_when=a tab that comes back
// is sent what it holds, or keeps what no scene needs any more.
#[tokio::test]
async fn a_tab_that_comes_back_says_what_it_holds() {
    let bench = Bench::new().await;
    bench.machine(&[("lid", 1.0, 0.0), ("box", 2.0, 5.0)]);
    bench.show().await;
    let mut tab = Browser::connect(&bench).await;
    let shown = tab.until_scene().await;
    let scenes = std::mem::take(&mut tab.scenes);
    drop(tab);

    // Nothing has changed meanwhile: it is the very scene it shows.
    let mut tab = Browser::back(&bench, scenes).await;
    assert!(std::sync::Arc::ptr_eq(&tab.until_scene().await, &shown));
    assert!(tab.chunks.is_empty());
    let scenes = std::mem::take(&mut tab.scenes);
    drop(tab);

    let next = numbered(bench.machine(&[("lid", 1.0, 0.0), ("box", 3.0, 5.0)]), 2);
    bench.show().await;
    let mut tab = Browser::back(&bench, scenes).await;
    assert_eq!(*tab.until_scene().await, next);
    assert_eq!((tab.chunks.len(), tab.chunks[1]), (2, of(3.0)));
    assert_eq!(forgets(&mut tab).await.len(), 2);

    // Another design: nothing of the old one is needed any more.
    std::fs::write(bench.path("other.datum"), DESIGN).unwrap();
    let other = Open {
        design: bench.path("other.datum"),
        panel: None,
    };
    bench.session.open(other).await.unwrap();
    assert_eq!(forgets(&mut tab).await.len(), 3);
    assert!(tab.scenes.holds().is_empty());
}

/// The early bodies up to the next scene or the word to forget something.
async fn earlies(tab: &mut Browser) -> (Vec<(u64, String)>, Got) {
    let mut all = Vec::new();
    loop {
        match tab.next().await.expect("the server hung up") {
            Got::Early(generation, body) => all.push((generation, body.part)),
            Got::Msg(_) => {}
            end => return (all, end),
        }
    }
}

// Value: protects=a changed part is on screen while the rest is still being built; fails_when=a
// finished body waits for the end, one that has not changed goes out too, or a body is sent twice.
#[tokio::test]
async fn a_finished_body_goes_out_while_the_build_runs() {
    let bench = Bench::new().await;
    bench.machine(&[("lid", 1.0, 0.0), ("box", 2.0, 5.0), ("foot", 3.0, 0.0)]);
    // Nothing is shown yet that it could take the place of.
    bench.build(&format!("{}good", bench.finished(("lid", 1.0, 0.0))));
    bench.show().await;
    assert!(!bench.read("calls").contains("--early"));
    let mut tab = Browser::connect(&bench).await;
    let old = tab.until_scene().await;

    let gate = bench.pause_point("gate");
    let done = [("lid", 1.0, 0.0), ("box", 2.5, 5.0), ("foot", 3.0, 7.0)];
    // In the order they are finished, and with lines nobody understands.
    let script = [
        bench.finished(done[0]),
        bench.finished(done[2]),
        "echo nonsense; echo '{\"part\":\"box\",\"chunk\":\"00000000000000000000000000000000\"}'; "
            .into(),
        bench.finished(done[1]),
        "meet gate; good".into(),
    ];
    bench.build(&script.concat());
    let scene = numbered(bench.machine(&done), 2);
    tab.chunks.clear();
    bench.session.reload().await.unwrap();
    let mut early = Vec::new();
    while early.len() < 2 {
        if let Some(Got::Early(generation, body)) = tab.next().await {
            early.push((generation, body.part));
        }
    }
    assert_eq!(early, [(2, "foot".into()), (2, "box".into())]);
    assert_eq!(tab.chunks, [of(2.5)], "`foot` has only moved");
    assert!(bench
        .read("calls")
        .lines()
        .last()
        .unwrap()
        .contains("--early"));
    // A tab that comes now sees the same: the last good scene and what is finished.
    let mut late = Browser::connect(&bench).await;
    assert_eq!(*late.until_scene().await, *old);
    for part in ["foot", "box"] {
        match late.next_early().await {
            (2, body) => assert_eq!(body.part, part),
            other => panic!("{other:?}"),
        }
    }

    gate.reached().await.release();
    for tab in [&mut tab, &mut late] {
        tab.chunks.clear();
        assert_eq!(
            *tab.until_scene().await,
            scene,
            "as if it had been sent at once"
        );
        assert_eq!(tab.chunks.len(), 1, "only the table was missing");
    }
}

// Value: protects=the last good scene, and memory; fails_when=what was sent of a build that failed or
// was replaced is kept in the tab, or stands in the way of the next scene.
#[tokio::test]
async fn a_build_that_ends_badly_leaves_nothing_behind() {
    let bench = Bench::new().await;
    let good = [("lid", 1.0, 0.0), ("box", 2.0, 5.0)];
    bench.machine(&good);
    bench.show().await;
    let mut tab = Browser::connect(&bench).await;
    tab.until_scene().await;
    let holds = tab.scenes.holds();

    let half = bench.finished(("lid", 7.0, 0.0));
    for end in ["exit 3", "echo '[]' > \"$out/diagnostics.json\"; exit 1"] {
        bench.build(&format!("{half}{end}"));
        // A child that dies at once may not have been heard.
        bench.state().await;
        assert_eq!(bench.session.scene().await.unwrap().generation, 1);
    }
    let gate = bench.pause_point("gate");
    bench.build(&format!("{half}meet gate; good"));
    bench.session.reload().await.unwrap();
    let running = loop {
        let (generation, body) = tab.next_early().await;
        assert_eq!(body.part, "lid");
        if generation == 4 {
            break generation;
        }
    };
    assert!(tab.scenes.holds().contains(&of(7.0)));
    let held = gate.reached().await;

    // Another build takes its place, and changes something else.
    bench.build("good");
    let next = numbered(
        bench.machine(&[("lid", 1.0, 0.0), ("box", 9.0, 5.0)]),
        running + 1,
    );
    bench.show().await;
    drop(held);
    let (early, end) = earlies(&mut tab).await;
    assert_eq!(early, []);
    match end {
        Got::Forget(gone) => {
            assert_eq!(gone, [of(7.0)]);
            assert_eq!(tab.scenes.holds(), holds, "as before that build");
            assert_eq!(*tab.until_scene().await, next);
        }
        // The next one was faster than the word.
        Got::Scene(scene) => assert_eq!(*scene, next),
        other => panic!("{other:?}"),
    }
    let holds = |tab: &Browser| tab.scenes.holds().len();
    while holds(&tab) != 3 {
        forgets(&mut tab).await;
    }
    assert!(!tab.scenes.holds().contains(&of(7.0)));
}

// Value: protects=every tab from a file that is not, or not yet, what it is called: the last good body
// stays until the scene has the new one; fails_when=what the build child wrote goes out unseen.
#[tokio::test]
async fn a_body_whose_file_is_not_whole_is_not_passed_on() {
    let bench = Bench::new().await;
    bench.machine(&[("lid", 1.0, 0.0), ("box", 2.0, 5.0), ("foot", 3.0, 0.0)]);
    bench.show().await;
    let mut tab = Browser::connect(&bench).await;
    tab.until_scene().await;
    let done = [("lid", 1.5, 0.0), ("box", 2.5, 5.0), ("foot", 3.5, 0.0)];
    let script = done.map(|body| bench.finished(body)).concat();
    // Nothing is in the first one, and in the second what belongs into the third.
    let [lid, other, foot] = done.map(|(_, size, _)| format!("{}.chunk", of(size)));
    bench.put(&lid, &[]);
    bench.put(&other, &std::fs::read(bench.path(&foot)).unwrap());
    let gate = bench.pause_point("gate");
    bench.build(&format!("{script}meet gate; good"));
    let scene = numbered(bench.machine(&done), 2);
    tab.chunks.clear();
    bench.session.reload().await.unwrap();
    assert_eq!(tab.next_early().await.1.part, "foot");
    assert_eq!(tab.chunks, [of(3.5)]);
    gate.reached().await.release();
    assert_eq!(*tab.until_scene().await, scene);
    assert_eq!(tab.chunks.len(), 4, "the table, and once each body");
}

// Value: protects=a tab that something went wrong in: what it dropped it gets again, the scene and the
// bodies of the running build, and nothing it still has; fails_when=the server goes on believing that
// it is there, or sends it unasked.
#[tokio::test]
async fn what_a_tab_cannot_use_is_sent_again_when_it_asks() {
    let bench = Bench::new().await;
    let scene = numbered(bench.machine(&[("lid", 1.0, 0.0), ("box", 2.0, 5.0)]), 1);
    bench.show().await;
    let mut tab = Browser::connect(&bench).await;
    tab.until_scene().await;
    let table = tab.chunks[0];
    let gate = bench.pause_point("gate");
    let early = bench.finished(("lid", 7.0, 0.0));
    bench.build(&format!("{early}meet gate; good"));
    bench.session.reload().await.unwrap();
    tab.next_early().await;

    let lost = |chunks: &[ChunkId], again| ClientMsg::Unusable {
        chunks: chunks.to_vec(),
        again,
    };
    tab.chunks.clear();
    // The page is as if it had never had them.
    tab.scenes = Assembler::default();
    tab.say(&lost(&[of(1.0)], false)).await;
    let all = [table, of(1.0), of(2.0), of(7.0)];
    tab.say(&lost(&all, true)).await;
    assert_eq!(*tab.until_scene().await, scene);
    assert_eq!(tab.next_early().await.1.part, "lid");
    assert_eq!(tab.chunks, all);

    // It is asked for nothing: the next scene has what is missing.
    tab.chunks.clear();
    tab.say(&lost(&[of(2.0)], false)).await;
    let next = numbered(bench.machine(&[("lid", 7.0, 0.0), ("box", 2.0, 5.0)]), 2);
    // Heard before the build ends.
    tab.say(&ClientMsg::Query {
        request: 1,
        generation: 1,
        query: measure(),
    })
    .await;
    let answer = |msg| matches!(msg, ServerMsg::Answer { .. }).then_some(());
    tab.until(answer).await;
    gate.reached().await.release();
    assert_eq!(*tab.until_scene().await, next);
    forgets(&mut tab).await;
    assert_eq!(tab.chunks[1..], [of(2.0)], "`lid` it has");
}

// Value: protects=the line to a tab: a body goes out once, early or with the scene; fails_when=the
// build is over for the early bodies a moment before its scene is there, and the tab is told to
// forget them in between. Several tabs on several threads, so that one looks at just that moment.
#[tokio::test(flavor = "multi_thread", worker_threads = 4)]
async fn an_early_body_is_not_sent_again_with_its_scene() {
    const BODIES: usize = 40;
    let bench = Bench::new().await;
    let names: Vec<String> = (0..BODIES).map(|i| format!("part {i}")).collect();
    let parts = |build: usize| -> Vec<(&str, f64, f64)> {
        let size = |i: usize| (build * BODIES + i + 1) as f64;
        let all = names.iter().enumerate();
        all.map(|(i, name)| (name.as_str(), size(i), 0.0)).collect()
    };
    bench.machine(&parts(0));
    bench.show().await;
    let mut tabs = Vec::new();
    for _ in 0..4 {
        let mut tab = Browser::connect(&bench).await;
        tab.until_scene().await;
        tabs.push(tab);
    }
    for build in 1..=15 {
        let parts = parts(build);
        let early: Vec<String> = parts.iter().map(|p| bench.finished(*p)).collect();
        bench.build(&format!("{}good", early.concat()));
        bench.machine(&parts);
        tabs.iter_mut().for_each(|tab| tab.chunks.clear());
        bench.session.reload().await.unwrap();
        for tab in &mut tabs {
            tab.until_scene().await;
            let mut once = tab.chunks.clone();
            once.sort();
            once.dedup();
            assert_eq!(once.len(), tab.chunks.len(), "build {build}");
        }
    }
}

/// Without a socket: a tab that takes one frame at a time while builds come and go is never
/// sent the rest of an older scene, and is told to forget what it got of it.
// Value: protects=a slow tab is not behind and does not fill up; fails_when=the rest of a replaced
// scene is still sent, or its chunks stay.
#[tokio::test]
async fn the_rest_of_a_replaced_scene_is_not_sent() {
    use crate::serve::outbox::{Frame, Outbox};
    use crate::serve::parcel::Parcel;
    let id = |n: u8| ChunkId([n; 16]);
    let frame = |n: u8| Some(Frame::Binary(vec![n].into()));
    let parcel = |word: u8, chunks: &[u8]| {
        let chunks = chunks.iter().map(|n| (id(*n), vec![*n].into()));
        std::sync::Arc::new(Parcel {
            word: vec![word].into(),
            chunks: chunks.collect(),
        })
    };
    let forgotten = |got: Option<Frame>| match got {
        Some(Frame::Binary(bytes)) => match datum_view_proto::Frame::read(&bytes) {
            Ok(datum_view_proto::Frame::Word(datum_view_proto::SceneWord::Forget { chunks })) => {
                chunks
            }
            other => panic!("{other:?}"),
        },
        other => panic!("{other:?}"),
    };

    let outbox = Outbox::new(vec![id(1), id(99)]);
    outbox.put(|w| w.scene = Some(parcel(100, &[1, 2, 3, 4])));
    assert_eq!(outbox.next().await, frame(100));
    assert_eq!(outbox.next().await, frame(2), "1 it holds");
    outbox.put(|w| w.scene = Some(parcel(101, &[1, 3, 5])));
    outbox.put(|w| w.closed = true);
    for expected in [101, 3, 5] {
        assert_eq!(outbox.next().await, frame(expected));
    }
    assert_eq!(forgotten(outbox.next().await), [id(2), id(99)]);
    assert_eq!(outbox.next().await, None);
}
