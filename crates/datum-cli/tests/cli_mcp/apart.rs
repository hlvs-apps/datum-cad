//! Parts that are apart: `layout` with `explode` and `step`, and what the agent gets when the user
//! writes from such a view.

use super::*;
use datum_view_proto::{
    Answer, Apart, ApartSpec, ApartWhy, Arrangement, Assembly, Explode, Group, Key, Mounting,
    Mountings, Moved, NoOrder, Node, Pose, QueryError, Standing, Step, Track, Units, Way,
};

/// The tower of the sample as an assembly: the plate (node 1) and the lid (node 5) on it.
fn tower() -> Scene {
    let way = |node, onto, out| Way {
        node,
        onto,
        out,
        ..Way::default()
    };
    Scene {
        assemblies: vec![Assembly {
            node: 0,
            ways: vec![way(1, None, None), way(5, Some(1), Some([0.0, 0.0, 1.0]))],
            ..Assembly::default()
        }],
        ..sample::scene()
    }
}

/// Its mounting: the plate, then the lid from above.
fn steps() -> Mounting {
    let key = |at, z| Key {
        at,
        pose: Pose::shifted([0.0, 0.0, z]),
    };
    Mounting {
        assembly: 0,
        ways: tower().assemblies[0].ways.clone(),
        steps: vec![
            Step {
                text: "Place `plate` (the base).".into(),
                brings: vec![1],
                ..Step::default()
            },
            Step {
                text: "Lower `lid` onto `plate`.".into(),
                brings: vec![5],
                tracks: vec![Track {
                    nodes: vec![5],
                    pivot: [0.0; 3],
                    keys: vec![key(0.0, 40.0), key(1.0, 0.0)],
                }],
                ..Step::default()
            },
        ],
        ..Mounting::default()
    }
}

/// The lid does not go in.
fn blocked() -> Mounting {
    Mounting {
        no_order: Some(NoOrder {
            why: "datum found no order".into(),
            stuck: vec![5],
        }),
        ..Mounting::default()
    }
}

/// An agent with this scene on screen; the tab has it.
async fn showing(scene: &Scene) -> (Agent, Tab) {
    let agent = Agent::new().await;
    agent.scene(scene);
    let (tab, _) = agent.open().await;
    (agent, tab)
}

impl Agent {
    /// What the next search for the mounting order finds.
    fn found(&self, result: Result<Mounting, QueryError>) {
        let result = result.map(|mounting| {
            let assemblies = vec![mounting];
            Answer::Mounting(Mountings {
                nodes: 6,
                assemblies,
            })
        });
        let reply = json!({"request": 1, "result": result, "missing": []});
        self.put("reply.json", format!("{reply}\n"));
        self.put(
            "mounting.sh",
            "read -r _; cat \"$here/reply.json\"; cat > /dev/null",
        );
    }

    /// The searches there were, by their processes.
    fn pids(&self) -> Vec<u32> {
        let pids = std::fs::read_to_string(self.dir.path().join("mounting.pids"));
        pids.map_or_else(
            |_| Vec::new(),
            |all| all.lines().map(|l| l.parse().unwrap()).collect(),
        )
    }

    fn searches(&self) -> usize {
        self.pids().len()
    }

    /// Ask for a step, and cancel the call once this many searches have begun.
    async fn gives_up_on_a_step(&self, searches: usize) {
        const SAID: &str = "cancelled by the client";
        let before = log(self.dir.path()).matches(SAID).count();
        let call = CallToolRequest::new(params("layout", json!({"step": 1})));
        let request = ClientRequest::CallToolRequest(call);
        let peer = self.service.peer();
        let asked = peer.send_cancellable_request(request, PeerRequestOptions::no_options());
        let asked = asked.await.unwrap();
        until(|| self.searches() == searches).await;
        asked.cancel(None).await.unwrap();
        until(|| log(self.dir.path()).matches(SAID).count() > before).await;
    }
}

async fn until(holds: impl Fn() -> bool) {
    soon(async {
        while !holds() {
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
    })
    .await;
}

fn alive(pid: u32) -> bool {
    Path::new(&format!("/proc/{pid}")).exists()
}

async fn ends(pid: u32) {
    until(|| !alive(pid)).await;
}

/// What the next layout with the parts apart asks for.
async fn next(tab: &mut Tab) -> ApartSpec {
    tab.until(|m| match m {
        ServerMsg::Layout(l) => l.apart,
        _ => None,
    })
    .await
}

#[tokio::test(flavor = "multi_thread")]
async fn the_agent_pulls_the_parts_apart_without_a_search() {
    let mut scene = tower();
    let (agent, mut tab) = showing(&scene).await;
    let (said, _) = agent
        .ok("layout", json!({"explode": 0.7, "view": "iso"}))
        .await;
    assert!(
        said.contains("camera moved; exploded by 70 % (part by part)"),
        "{said}"
    );
    let by = |amount, by| ApartSpec::Explode(Explode { amount, by });
    assert_eq!(next(&mut tab).await, by(0.7, Units::Parts));

    let groups = json!({"explode": 1, "explode_by": "groups"});
    let why = agent.refused("layout", groups.clone()).await;
    assert!(why.contains("the source makes no groups"), "{why}");
    scene.assemblies[0].groups = vec![Group {
        node: 0,
        bodies: vec![1, 5],
    }];
    agent.scene(&scene);
    // Like everything else in it this is kept over a build.
    agent.ok("show", json!({})).await;
    assert_eq!(next(&mut tab).await, by(0.7, Units::Parts));
    let (said, _) = agent.ok("layout", groups).await;
    assert!(said.contains("exploded by 100 % (groups first"), "{said}");
    assert_eq!(next(&mut tab).await, by(1.0, Units::Groups));

    // A layout without it puts everything back.
    agent.ok("layout", json!({"highlight": ["lid"]})).await;
    let back = |m| match m {
        ServerMsg::Layout(l) => Some(l.apart),
        _ => None,
    };
    assert_eq!(tab.until(back).await, None);
    assert_eq!(agent.searches(), 0);
    agent.close().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn the_agent_shows_a_step_and_hears_what_it_is() {
    let (agent, mut tab) = showing(&tower()).await;
    agent.found(Ok(steps()));
    let why = agent.refused("layout", json!({"step": 3})).await;
    assert!(
        why.contains("the mounting has 2 steps, so there is no `step` 3"),
        "{why}"
    );
    let (said, data) = agent
        .ok("layout", json!({"step": 2, "step_of": "tower"}))
        .await;
    assert!(
        said.contains("step 2 of 2 of the mounting: \"Lower `lid` onto `plate`.\""),
        "{said}"
    );
    assert_eq!(data["step"]["text"], "Lower `lid` onto `plate`.");
    // The one that was refused has not reached the user, and one search was enough.
    let step = |step| ApartSpec::Step { assembly: 0, step };
    assert_eq!(next(&mut tab).await, step(1));
    assert_eq!(agent.searches(), 1);

    let two = {
        let mut scene = tower();
        let mut other = scene.assemblies[0].clone();
        other.node = 2;
        scene.assemblies.push(other);
        scene
    };
    agent.scene(&two);
    agent.ok("show", json!({})).await;
    for (args, needed) in [
        (json!({"step": 1}), "2 assemblies"),
        (json!({"step": 1, "step_of": "towr"}), "Closest: tower"),
        (json!({"step": 1, "step_of": "lid"}), "no whole assembly"),
    ] {
        let why = agent.refused("layout", args).await;
        assert!(
            why.contains(needed) && why.contains("tower (node:0@2), plate (node:2@2)"),
            "{why}"
        );
    }
    // Two that one function has made: to take the first of them would be a guess.
    let mut twins = tower();
    let top = twins.nodes.len() as u32;
    for (like, parent) in [(0, None), (1, Some(top)), (5, Some(top))] {
        let node = twins.nodes[like].clone();
        twins.nodes.push(Node { parent, ..node });
    }
    let mut other = twins.assemblies[0].clone();
    other.node = top;
    for (way, node) in other.ways.iter_mut().zip([top + 1, top + 2]) {
        way.node = node;
        way.onto = way.onto.map(|_| top + 1);
    }
    twins.assemblies.push(other);
    agent.scene(&twins);
    agent.ok("show", json!({})).await;
    let why = agent
        .refused("layout", json!({"step": 1, "step_of": "tower"}))
        .await;
    assert!(
        why.contains("2 assemblies are called that") && why.contains("tower (node:6@3)"),
        "{why}"
    );
    assert_eq!(agent.searches(), 1);
    agent.close().await;
}

/// Clients have a limit of their own for a call, and a search may take longer than that.
#[tokio::test(flavor = "multi_thread")]
async fn a_search_outlives_the_call_that_asked_for_it() {
    let mut scene = tower();
    let (agent, _tab) = showing(&scene).await;
    let waits =
        |from: &str| format!("read -r _; until [ -e \"$here/go\" ]; do sleep 0.02; done; {from}");
    agent.found(Ok(steps()));
    agent.put("mounting.sh", waits("cat \"$here/reply.json\""));

    agent.gives_up_on_a_step(1).await;
    let [first] = agent.pids()[..] else {
        panic!("one search")
    };
    assert!(alive(first));
    agent.put("go", "");
    ends(first).await;
    // Nobody was there when it was found.
    let (said, _) = agent.ok("layout", json!({"step": 2})).await;
    assert!(said.contains("step 2 of 2 of the mounting"), "{said}");
    assert_eq!(agent.searches(), 1);

    // A newer build has no use for it, nor has the end.
    std::fs::remove_file(agent.dir.path().join("go")).unwrap();
    scene.nodes[5].name = "cover".into();
    agent.scene(&scene);
    for searches in [2, 3] {
        agent.ok("show", json!({})).await;
        agent.gives_up_on_a_step(searches).await;
        assert!(alive(agent.pids()[searches - 1]));
        if searches == 3 {
            ends(agent.pids()[1]).await;
        }
    }
    let last = agent.pids()[2];
    agent.close().await;
    ends(last).await;
}

/// The user needs the link now, not when the order is found.
#[tokio::test(flavor = "multi_thread")]
async fn open_does_not_wait_for_the_mounting_order() {
    let agent = Agent::new().await;
    agent.scene(&tower());
    let open = json!({"design": agent.design(), "layout": {"step": 2}});
    let (said, data) = agent.ok("open", open).await;
    assert!(
        said.contains("step 2 of the mounting, as soon as the viewer has worked out the order"),
        "{said}"
    );
    assert_eq!(agent.searches(), 0);
    let mut tab = Tab::connect(data["url"].as_str().unwrap()).await;
    let step = ApartSpec::Step {
        assembly: 0,
        step: 1,
    };
    assert_eq!(next(&mut tab).await, step);
    agent.close().await;
}

/// Before anything is built or searched, by `open` too.
#[tokio::test(flavor = "multi_thread")]
async fn values_that_make_no_sense_are_refused_at_once() {
    let agent = Agent::new().await;
    for (layout, needed) in [
        (json!({"explode": 1.5}), "from 0 (assembled) to 1"),
        (json!({"explode": -0.1}), "it cannot be -0.1"),
        (json!({"explode": "half"}), "invalid type"),
        (
            json!({"explode_by": "groups"}),
            "give that too, from 0 to 1",
        ),
        (json!({"explode": 1, "explode_by": "bolts"}), "`groups`"),
        (json!({"step": 0}), "counted from 1: there is no `step` 0"),
        (json!({"step": -3}), "counted from 1"),
        (json!({"step": 1.5}), "invalid type"),
        (json!({"step_of": "tower"}), "say"),
        (json!({"step": 1, "explode": 1}), "`explode` or `step`"),
        (json!({"step": 1, "section": "z=4"}), "`section` or `step`"),
        (
            json!({"explode": 1, "section": "z=4"}),
            "`section` or `explode`",
        ),
    ] {
        let open = json!({"design": agent.design(), "layout": layout});
        for (tool, args) in [("layout", layout), ("open", open)] {
            let why = agent.refused(tool, args).await;
            assert!(
                why.contains(needed) && !why.contains("Call open("),
                "{tool}: {why}"
            );
        }
    }
    // Assembled is no reason to leave the cut out.
    agent.scene(&tower());
    agent.open().await;
    agent
        .ok("layout", json!({"explode": 0, "section": "z=4"}))
        .await;
    // And of one part nothing comes off.
    agent.scene(&sample::scene());
    agent.ok("show", json!({})).await;
    for args in [json!({"explode": 1}), json!({"step": 1})] {
        let why = agent.refused("layout", args).await;
        assert!(why.contains("no assembly of more than one part"), "{why}");
    }
    agent.close().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn without_an_order_the_agent_hears_why() {
    let (agent, _tab) = showing(&tower()).await;
    for (result, needed) in [
        (
            Err(QueryError::SourceChanged),
            "Once show has built the new one, call layout again",
        ),
        (
            Err(QueryError::TimeLimit { seconds: 1800.0 }),
            "it took longer than 1800 s",
        ),
        (
            Err(QueryError::TimeLimit { seconds: 1800.0 }),
            "larger --build-timeout (the search may take 6 times that)",
        ),
        (
            Err(QueryError::Kernel {
                why: "it fell over".into(),
            }),
            "it fell over",
        ),
        (Ok(blocked()), "datum found no order. Stuck: lid."),
    ] {
        agent.found(result);
        let why = agent.refused("layout", json!({"step": 1})).await;
        assert!(
            why.starts_with("nothing was changed") && why.contains(needed),
            "{why}"
        );
    }
    agent.close().await;
}

// Value: protects=the agent is not sent to make a sound source mountable: what is said of the steps
// and of the parts that come apart is about the values the user tries, and says so first, in the
// data too; fails_when=layout answers without a word about them; why_new=seen in a review; seam=fake
// child, real server and reading of the source; no_claim=the order itself
#[tokio::test(flavor = "multi_thread")]
async fn a_layout_about_tried_values_says_so() {
    let agent = Agent::new().await;
    agent.put("plate.datum", MACHINE);
    agent.scene(&tower());
    let (mut tab, _) = agent.open().await;
    let step = json!({"step": 2});
    let all = [
        (step.clone(), "step 2 of 2"),
        (json!({"explode": 0.5}), "exploded by 50 %"),
    ];
    agent.found(Ok(steps()));
    tab.tries(&[("c.tb", "4mm")]).await;
    for (args, needed) in all.clone() {
        let (said, data) = agent.ok("layout", args).await;
        assert!(
            said.starts_with("TRIED VALUES: build 2") && said.contains(needed),
            "{said}"
        );
        assert_eq!(
            (&data["tried"][0]["to"], &data["build"]),
            (&json!("4mm"), &json!(2))
        );
        assert_eq!(
            (&data["stale"], &data["applied"]),
            (&json!(false), &json!(true))
        );
    }
    // Where nothing depends on the values nothing is said of them.
    let (said, data) = agent.ok("layout", json!({"highlight": ["lid"]})).await;
    assert!(
        said.starts_with("The user's view") && data["tried"].is_null(),
        "{said}"
    );

    // With other values nothing goes together any more, and then the same without any.
    agent.found(Ok(blocked()));
    tab.tries(&[("c.tb", "5mm")]).await;
    let refused = async |args: &Value| {
        let result = agent.call("layout", args.clone()).await;
        assert_eq!(result.is_error, Some(true));
        (text(&result), result.structured_content.unwrap())
    };
    let not_judged = "The source was not judged";
    let (said, data) = refused(&step).await;
    assert!(
        said.starts_with("TRIED VALUES: build 3") && said.contains(not_judged),
        "{said}"
    );
    assert!(said.contains("datum found no order. Stuck: lid."), "{said}");
    assert_eq!(
        (&data["tried"][0]["to"], &data["applied"]),
        (&json!("5mm"), &json!(false))
    );
    assert_eq!(tab.tries(&[]).await.generation, 4);
    let (said, data) = refused(&step).await;
    assert!(
        said.starts_with("nothing was changed") && !said.contains(not_judged),
        "{said}"
    );
    assert_eq!(data["tried"], json!([]));

    // Values that do not build leave the last good one, and nothing to fix.
    agent.found(Ok(steps()));
    tab.tries(&[("c.tb", "4mm")]).await;
    agent.build("echo '[]' > \"$out/diagnostics.json\"; exit 1");
    tab.tries_in_vain("c.tb", "9mm").await;
    for (args, needed) in all {
        let (said, data) = agent.ok("layout", args).await;
        for needed in [
            "nothing to fix in the source",
            "\nTRIED VALUES: build 5",
            needed,
        ] {
            assert!(said.contains(needed), "`{needed}` is missing in:\n{said}");
        }
        assert!(said.starts_with("TRIED VALUES FAIL: build 6"), "{said}");
        assert_eq!(data["tried_and_failed"][0]["to"], "9mm");
        assert_eq!(data["tried"][0]["to"], "4mm");
    }
    agent.close().await;
}

// Value: protects=an agent whose source was just rejected hears what to do from layout as from every
// other tool; fails_when=it is told to call show, which it has just done; why_new=seen in a review;
// seam=fake child; no_claim=when the search says that the source has changed (display/mounting.rs)
#[tokio::test(flavor = "multi_thread")]
async fn after_a_rejected_source_layout_says_what_every_tool_says() {
    let (agent, _tab) = showing(&tower()).await;
    agent.put("query.sh", "answer");
    agent.found(Err(QueryError::SourceChanged));
    agent.put("plate.datum", "fn main() { let }\n");
    agent.build("echo '[]' > \"$out/diagnostics.json\"; exit 1");
    agent.refused("show", json!({})).await;
    let (stale, first) = agent.stale().await;
    assert!(
        stale && first.ends_with("Fix the errors and call show."),
        "{first}"
    );
    let result = agent.call("layout", json!({"step": 1})).await;
    let said = text(&result);
    assert_eq!(result.is_error, Some(true));
    assert_eq!(said.lines().next(), Some(&*first));
    assert!(
        said.contains("the steps of that build cannot be worked out"),
        "{said}"
    );
    assert_eq!(result.structured_content.unwrap()["stale"], true);
    agent.close().await;
}

/// The wheel lifted off its shaft, and the user clicks on it up there.
#[tokio::test(flavor = "multi_thread")]
async fn a_message_from_an_exploded_view_says_so_and_has_its_picture() {
    let scene = Scene {
        generation: 1,
        ..demo::machine()
    };
    let (agent, mut tab) = showing(&scene).await;
    let node = |name: &str| {
        let mut all = (0u32..).zip(&scene.nodes);
        all.find(|(_, n)| n.name == name).unwrap().0
    };
    let up = [0.0, 0.0, 60.0];
    let on_wheel = [8.0, 0.0, 85.0];
    let there: [f64; 3] = std::array::from_fn(|k| on_wheel[k] + up[k]);
    let mut view = seen_from(&scene, [0.4, -1.0, 0.8], [1000.0, 800.0], false);
    // Room for it.
    let camera = view.camera.as_mut().unwrap();
    camera.height *= 2.0;
    view.apart = Some(Box::new(Apart {
        why: ApartWhy::Explode {
            explode: Explode {
                amount: 0.4,
                by: Units::Parts,
            },
            standing: Standing::NotProven,
        },
        arrangement: Arrangement {
            moved: vec![Moved {
                node: node("wheel"),
                pose: Pose::shifted(up),
            }],
            ..Arrangement::default()
        },
    }));
    let disc = (0u32..)
        .zip(&scene.faces)
        .find(|(_, f)| {
            let top = f.bbox.max[2] >= on_wheel[2] - 1e-6 && f.bbox.min[0] <= on_wheel[0];
            scene.nodes[f.node as usize].name == "disc" && top
        })
        .unwrap()
        .0;
    let pick = click_on(&scene, disc, on_wheel, &view);
    tab.send_from("a", "this one", vec![pick], view.clone())
        .await;
    let (said, data) = agent.ok("inbox", json!({"wait_seconds": 100})).await;
    for needed in [
        "clicked at: (8, 0, 85)",
        "the user's view then: exploded by 40 % (part by part), NOT PROVEN",
        "all positions here are those in the assembled design, not where the user saw them",
        "The user's view: seen from",
    ] {
        assert!(said.contains(needed), "`{needed}` is missing in:\n{said}");
    }
    let message = &data["messages"][0];
    let apart = json!({"explode": 0.4, "explode_by": "parts", "ways": "not_proven"});
    assert_eq!(message["view"]["apart"], apart);
    assert_eq!(message["picks"][0]["apart"], apart);
    assert_eq!(message["picks"][0]["clicked_at"], json!([8.0, 0.0, 85.0]));

    let args = json!({"message_id": 1, "others": true});
    let seen = pictures(&agent.call("user_view", args).await).remove(0);
    assert_eq!(seen.at_point(&view, there), "red", "{}", seen.said);
    // Where the wheel is when assembled there is now what was behind it.
    assert_ne!(seen.at_point(&view, on_wheel), "red");
    for needed in [
        "exploded by 40 % (part by part)",
        "The parts are drawn where the user saw them.",
    ] {
        assert!(seen.said.contains(needed), "{}", seen.said);
    }
    assert_eq!(agent.searches(), 0);
    agent.close().await;
}

#[tokio::test(flavor = "multi_thread")]
async fn a_message_from_a_step_says_which_and_shows_what_was_in() {
    let scene = Scene {
        generation: 1,
        ..demo::machine()
    };
    let (agent, mut tab) = showing(&scene).await;
    let node = |name: &str| {
        let mut all = (0u32..).zip(&scene.nodes);
        all.find(|(_, n)| n.name == name).unwrap().0
    };
    let (plate, wheel) = (node("base_plate"), node("wheel"));
    let view = ViewState {
        apart: Some(Box::new(Apart {
            why: ApartWhy::Step {
                assembly: 0,
                step: 1,
                of: 7,
                done: 0.25,
                text: "Put in 4 x ISO 4762 M4x12 and tighten.".into(),
            },
            arrangement: Arrangement {
                hidden: vec![wheel],
                marked: vec![plate],
                ..Arrangement::default()
            },
        })),
        ..seen_from(&scene, [0.4, -1.0, 0.8], [1000.0, 800.0], false)
    };
    tab.send_from("a", "is that so?", vec![], view).await;
    let (said, data) = agent.ok("inbox", json!({"wait_seconds": 100})).await;
    let needed = "showing step 2 of 7 of the mounting (25 % done): \"Put in 4 x ISO 4762 M4x12 \
                  and tighten.\", without the parts that come later";
    assert!(said.contains(needed), "{said}");
    let apart = &data["messages"][0]["view"]["apart"];
    assert_eq!((&apart["step"], &apart["of"]), (&json!(2), &json!(7)));
    assert_eq!(apart["step_of"], "node:0@1");

    let seen = pictures(&agent.call("user_view", json!({"message_id": 1})).await).remove(0);
    for needed in [
        "showing step 2 of 7",
        "The step is about what has a thick black outline: base_plate.",
    ] {
        assert!(seen.said.contains(needed), "{}", seen.said);
    }
    assert!(!seen.said.contains("  wheel  "), "{}", seen.said);
    // Everything stands in its place.
    assert!(!seen.said.contains("drawn where the user saw them"));
    agent.close().await;
}

/// The whole way with the real kernel: the build, the search in a process of its own, the answer.
#[cfg(feature = "occt")]
#[tokio::test(flavor = "multi_thread")]
async fn with_the_real_kernel_a_stuck_part_is_named() {
    let agent = Agent::with(false, false).await;
    let example = "../../examples/infer_bayonet_assembly.datum";
    let example = Path::new(env!("CARGO_MANIFEST_DIR")).join(example);
    agent.put("plate.datum", std::fs::read(example).unwrap());
    let (mut tab, _) = agent.open().await;
    let why = agent.refused("layout", json!({"step": 1})).await;
    assert!(
        why.contains("datum found no order") && why.contains("Stuck: plug."),
        "{why}"
    );
    agent.ok("layout", json!({"explode": 1})).await;
    assert!(matches!(next(&mut tab).await, ApartSpec::Explode(_)));
    let text = std::fs::read_to_string(agent.design()).unwrap();
    agent.put("plate.datum", text.replace("50.0mm", "52.0mm"));
    // What was found is about the model on screen, whatever becomes of the source.
    let why = agent.refused("layout", json!({"step": 1})).await;
    assert!(why.contains("Stuck: plug."), "{why}");
    agent.close().await;
}
