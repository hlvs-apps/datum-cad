//! How the scene is mounted: one search at a time, beside the measuring, for as long as somebody
//! wants to know.

use super::tabs::Browser;
use super::*;
use datum_view_proto::{
    Answer, ApartSpec, Assembly, ClientMsg, Explode, Mountings, QueryError, ServerMsg, Way,
};
use tokio::task::JoinHandle;

/// A session that shows a tower of a base and a lid.
async fn tower(change: impl FnOnce(&mut SessionConfig)) -> Bench {
    let bench = Bench::with(change).await;
    let way = |node, onto, out| Way {
        node,
        onto,
        out,
        ..Way::default()
    };
    let scene = Scene {
        nodes: vec![
            node(None, NodeRole::Group, "tower", 1),
            node(Some(0), NodeRole::Part, "base", 2),
            node(Some(0), NodeRole::Part, "lid", 3),
        ],
        assemblies: vec![Assembly {
            node: 0,
            ways: vec![way(1, None, None), way(2, Some(1), Some([0.0, 0.0, 1.0]))],
            ..Assembly::default()
        }],
        ..Scene::default()
    };
    bench.put("scene.bin", &encode_scene(&scene).unwrap());
    bench.show().await;
    bench
}

impl Bench {
    /// What the next search does.
    fn search(&self, script: &str) {
        self.put("mounting.sh", script.as_bytes());
    }

    fn ask(&self, query: Query) -> JoinHandle<Result<Answered, QueryError>> {
        tokio::spawn(self.session.query(Some(1), query))
    }

    /// The searches that were started, by their processes.
    fn searches(&self) -> Vec<i32> {
        let pids = std::fs::read_to_string(self.path("mounting.pids")).unwrap_or_default();
        pids.lines().map(|l| l.parse().unwrap()).collect()
    }

    /// Until the search has been stopped and nothing is left of it.
    async fn stopped(&self, search: i32) {
        soon(async {
            while alive(search) {
                tokio::time::sleep(Duration::from_millis(1)).await;
            }
        })
        .await;
    }
}

/// Why there is no order: the fake says that of every search.
fn why(mountings: &Mountings) -> &str {
    &mountings.of(0).unwrap().no_order.as_ref().unwrap().why
}

async fn answered(asked: JoinHandle<Result<Answered, QueryError>>) -> String {
    match soon(asked).await.unwrap().unwrap().answer {
        Answer::Mounting(m) => why(&m).to_string(),
        other => panic!("{other:?}"),
    }
}

/// A tab's question, and what came back for it.
fn mounting(request: u64) -> ClientMsg {
    ClientMsg::Query {
        request,
        generation: 1,
        query: Query::Mounting,
    }
}

fn answer(msg: ServerMsg) -> Option<(u64, String)> {
    match msg {
        ServerMsg::Answer { request, result } => Some(match result {
            Ok(Answer::Mounting(m)) => (request, why(&m).to_string()),
            other => panic!("{other:?}"),
        }),
        _ => None,
    }
}

#[tokio::test]
async fn show_starts_no_search_and_one_part_needs_none() {
    let bench = tower(|_| {}).await;
    bench.search("mounted first");
    bench
        .session
        .set_layout(LayoutRequest::default())
        .await
        .unwrap();
    bench.show().await;
    let _tab = Browser::connect(&bench).await;
    soon(bench.session.query(Some(2), measure())).await.unwrap();
    assert!(bench.searches().is_empty());

    bench.scene("one part", &Summary::default());
    bench.show().await;
    let asked = soon(bench.session.query(Some(3), Query::Mounting)).await;
    assert_eq!(asked.unwrap_err(), QueryError::OnePart);
    assert!(bench.searches().is_empty());
}

#[tokio::test]
async fn measuring_goes_on_while_the_order_is_searched() {
    let bench = tower(|_| {}).await;
    let gate = bench.pause_point("gate");
    bench.search("meet gate; mounted late");
    let searching = bench.ask(Query::Mounting);
    let held = gate.reached().await;
    for _ in 0..2 {
        soon(bench.ask(measure())).await.unwrap().unwrap();
    }
    held.release();
    assert_eq!(answered(searching).await, "late");
}

/// Two tabs have one search. The first one gives up and the search goes on for the other; a
/// third one gets what was found, and no process is kept for it.
#[tokio::test]
async fn all_tabs_share_one_search_and_its_answer() {
    let bench = tower(|_| {}).await;
    let gate = bench.pause_point("gate");
    bench.search("meet gate; mounted found; cat > /dev/null");
    let mut first = Browser::connect(&bench).await;
    first.say(&mounting(1)).await;
    let held = gate.reached().await;
    let mut second = Browser::connect(&bench).await;
    second.say(&mounting(8)).await;
    // Its frames are taken in order: with this one answered, the question before it is asked.
    second.say(&ClientMsg::SaveParams).await;
    second
        .until(|m| matches!(m, ServerMsg::Failed { .. }).then_some(()))
        .await;
    drop(first);
    soon(async {
        while bench.session.status().await.unwrap().viewers != 1 {
            tokio::task::yield_now().await;
        }
    })
    .await;
    let search = bench.searches()[0];
    assert!(alive(search));
    held.release();
    assert_eq!(second.until(answer).await, (8, "found".into()));

    bench.stopped(search).await;
    bench.search("mounted again");
    let mut third = Browser::connect(&bench).await;
    third.say(&mounting(1)).await;
    assert_eq!(third.until(answer).await, (1, "found".into()));
    assert_eq!(bench.searches(), [search]);
}

/// The card was closed, or the whole tab.
#[tokio::test]
async fn a_search_nobody_waits_for_is_stopped() {
    let bench = tower(|_| {}).await;
    let gate = bench.pause_point("gate");
    bench.search("meet gate; mounted never");
    let mut tab = Browser::connect(&bench).await;
    tab.say(&mounting(1)).await;
    let _first = gate.reached().await;
    // Of another question of this tab it does not take leave.
    tab.say(&ClientMsg::Cancel { request: 2 }).await;
    tab.say(&ClientMsg::Cancel { request: 1 }).await;
    bench.stopped(bench.searches()[0]).await;

    tab.say(&mounting(2)).await;
    let _second = gate.reached().await;
    drop(tab);
    bench.stopped(bench.searches()[1]).await;

    // Who asks then starts another one.
    bench.search("mounted found");
    assert_eq!(answered(bench.ask(Query::Mounting)).await, "found");
    assert_eq!(bench.searches().len(), 3);
}

#[tokio::test]
async fn a_search_over_the_limit_says_so_and_can_be_asked_again() {
    let bench = tower(|cfg| cfg.build_timeout = Duration::from_secs(2)).await;
    let _gate = bench.pause_point("gate");
    bench.search("meet gate");
    let asked = soon(bench.ask(Query::Mounting)).await.unwrap();
    // It has more time than a build.
    let limit = QueryError::TimeLimit { seconds: 12.0 };
    assert_eq!(asked.unwrap_err(), limit);
    assert!(!alive(bench.searches()[0]));
    bench.search("mounted found");
    assert_eq!(answered(bench.ask(Query::Mounting)).await, "found");
}

/// On a machine of 228 parts it takes longer than a build may.
#[test]
fn a_search_has_half_an_hour_and_a_measurement_as_long_as_a_build() {
    use crate::serve::query::Work;
    let build = DEFAULT_BUILD_TIMEOUT;
    assert_eq!(Work::Measure.limit(build), build);
    assert_eq!(Work::Mounting.limit(build), Duration::from_secs(30 * 60));
    // `--build-timeout` takes any number.
    assert_eq!(Work::Mounting.limit(Duration::MAX), Duration::MAX);
}

#[tokio::test]
async fn a_search_that_dies_says_why_and_the_model_stays() {
    let bench = tower(|_| {}).await;
    bench.search("read -r line; echo lost >&2; kill -SEGV $$");
    match soon(bench.ask(Query::Mounting)).await.unwrap() {
        Err(QueryError::Kernel { why }) => assert!(
            why.starts_with("the search for the mounting order died")
                && why.contains("SIGSEGV")
                && why.contains("lost"),
            "{why}"
        ),
        other => panic!("{other:?}"),
    }
    assert_eq!(bench.session.scene().await.unwrap().generation, 1);
    soon(bench.ask(measure())).await.unwrap().unwrap();
    bench.search("mounted found");
    assert_eq!(answered(bench.ask(Query::Mounting)).await, "found");
}

/// A refusal of the search itself (the source was edited) reaches whoever asked, and is not kept.
#[tokio::test]
async fn a_refusal_is_passed_on_and_not_kept() {
    let bench = tower(|_| {}).await;
    let refusal = crate::display::protocol::Reply {
        request: 1,
        result: Err(QueryError::SourceChanged),
        missing: Vec::new(),
    };
    bench.put("refusal.json", &serde_json::to_vec(&refusal).unwrap());
    bench.search("read -r _; cat \"$here/refusal.json\"; echo; cat > /dev/null");
    let asked = soon(bench.ask(Query::Mounting)).await.unwrap();
    assert_eq!(asked.unwrap_err(), QueryError::SourceChanged);
    bench.search("mounted found");
    assert_eq!(answered(bench.ask(Query::Mounting)).await, "found");
}

/// It is a step of the build that was searched, and the next one can come just after the answer.
#[tokio::test]
async fn a_step_of_a_replaced_build_is_not_shown() {
    let bench = tower(|_| {}).await;
    let step = || LayoutRequest {
        apart: Some(ApartRequest::Step { of: None, step: 0 }),
        ..LayoutRequest::default()
    };
    let set = |generation| bench.session.set_layout_of(generation, step());
    let hide = LayoutRequest {
        hide: vec!["lid".into()],
        ..LayoutRequest::default()
    };
    bench.session.set_layout(hide).await.unwrap();
    bench.show().await;
    assert_eq!(set(1).await.unwrap_err(), SessionError::Rebuilt);
    // What was there before stays, for a new tab too.
    let mut tab = Browser::connect(&bench).await;
    let layout = tab.until(|msg| match msg {
        ServerMsg::Layout(layout) => Some(layout),
        _ => None,
    });
    let layout = layout.await;
    assert_eq!((&layout.hidden[..], layout.apart), (&[2][..], None));
    let layout = set(2).await.unwrap().layout.unwrap();
    assert!(layout.apart.is_some() && layout.hidden.is_empty());
}

/// The rest of the layout is for every build, an explosion too, but a step is one of its own: a page
/// that is opened later must not show it either.
#[tokio::test]
async fn a_new_build_begins_without_the_step_of_the_old_one() {
    let bench = tower(|_| {}).await;
    let set = |generation, apart| {
        let request = LayoutRequest {
            hide: vec!["lid".into()],
            apart: Some(apart),
            ..LayoutRequest::default()
        };
        bench.session.set_layout_of(generation, request)
    };
    let new_page = || async {
        let mut tab = Browser::connect(&bench).await;
        let layout = tab.until(|msg| match msg {
            ServerMsg::Layout(layout) => Some(layout),
            _ => None,
        });
        let layout = layout.await;
        assert_eq!(layout.hidden, [2]);
        layout.apart
    };
    let step = ApartRequest::Step { of: None, step: 0 };
    set(1, step).await.unwrap();
    assert!(new_page().await.is_some());
    bench.show().await;
    assert_eq!(new_page().await, None);

    let explode = Explode::default();
    set(2, ApartRequest::Explode(explode)).await.unwrap();
    bench.show().await;
    assert_eq!(new_page().await, Some(ApartSpec::Explode(explode)));
}

/// The answer would be full of the numbers of a scene that is gone.
#[tokio::test]
async fn a_new_build_ends_the_search_of_the_old_one() {
    let bench = tower(|_| {}).await;
    let gate = bench.pause_point("gate");
    bench.search("meet gate; mounted old");
    let asked = bench.ask(Query::Mounting);
    let _held = gate.reached().await;
    bench.show().await;
    let stale = QueryError::StaleRef {
        built: 1,
        current: 2,
    };
    assert_eq!(soon(asked).await.unwrap().unwrap_err(), stale);
    bench.stopped(bench.searches()[0]).await;
}
