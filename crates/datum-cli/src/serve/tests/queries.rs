//! Exact questions: one query child per generation, replaced when it dies.

use super::*;
use datum_view_proto::{Answer, Found, QueryError};

/// The id of the child that answered (`answer` in the fake).
async fn ask(bench: &Bench, generation: Option<u64>) -> Result<i32, QueryError> {
    let answered = soon(bench.session.query(generation, measure())).await?;
    match answered.answer {
        Answer::Measure(m) => Ok(m.distance.unwrap() as i32),
        other => panic!("{other:?}"),
    }
}

#[tokio::test]
async fn one_child_answers_all_questions_of_a_generation() {
    let bench = Bench::new().await;
    assert_eq!(ask(&bench, None).await, Err(QueryError::NoScene));
    bench.show().await;
    let first = ask(&bench, Some(1)).await.unwrap();
    assert_eq!(ask(&bench, None).await, Ok(first));

    bench.show().await;
    let stale = QueryError::StaleRef {
        built: 1,
        current: 2,
    };
    assert_eq!(ask(&bench, Some(1)).await, Err(stale));
    assert_ne!(ask(&bench, Some(2)).await, Ok(first));
    assert!(!alive(first));
}

/// The child has the shapes loaded, so a question given up before its turn must not cost it.
#[tokio::test]
async fn a_question_given_up_while_it_waits_is_skipped() {
    let bench = Bench::new().await;
    bench.show().await;
    let gate = bench.pause_point("gate");
    bench.query("answer meet gate");
    let ask = || tokio::spawn(bench.session.query(Some(1), measure()));
    let child = |answered: Result<Answered, QueryError>| match answered.unwrap().answer {
        Answer::Measure(m) => m.distance,
        other => panic!("{other:?}"),
    };
    let (working, waiting) = (ask(), ask());
    let held = gate.reached().await;
    waiting.abort();
    assert!(soon(waiting).await.is_err());
    held.release();
    let first = child(soon(working).await.unwrap());
    let next = ask();
    gate.reached().await.release();
    assert_eq!(child(soon(next).await.unwrap()), first);
}

/// The child answers for build 0; a tab must hear which build it really is about.
#[tokio::test]
async fn a_looked_up_pick_names_the_build_on_screen() {
    let bench = Bench::new().await;
    bench.show().await;
    bench.show().await;
    let pick = message("a", 0).picks.remove(0);
    let reply = crate::display::protocol::Reply {
        request: 1,
        result: Ok(Answer::Lookup(Found {
            face: 0,
            distance: 0.0,
            pick,
        })),
        missing: Vec::new(),
    };
    bench.put("reply.json", &serde_json::to_vec(&reply).unwrap());
    bench.query("read -r line; cat \"$here/reply.json\"; echo; meet gate");
    let _gate = bench.pause_point("gate");
    let query = Query::Lookup { point: [0.0; 3] };
    match soon(bench.session.query(None, query)).await.unwrap().answer {
        Answer::Lookup(found) => assert_eq!(found.pick.generation, 2),
        other => panic!("{other:?}"),
    }
}

/// A question whose asker has gone (a cancelled call) must not hold up the next ones, neither
/// while the kernel works on it nor while it waits.
#[tokio::test]
async fn an_abandoned_question_does_not_hold_up_the_next() {
    let bench = Bench::new().await;
    bench.show().await;
    let gate = bench.pause_point("gate");
    bench.query("echo \"$$\" > \"$here/asked\"; answer meet gate");
    let working = tokio::spawn(bench.session.query(Some(1), measure()));
    let waiting = tokio::spawn(bench.session.query(Some(1), measure()));
    let held = gate.reached().await;
    let child: i32 = bench.read("asked").trim().parse().unwrap();
    bench.query("read -r line; echo \"$line\" >> \"$here/heard\"; \
                 echo '{\"request\":1,\"missing\":[],\"result\":{\"Ok\":{\"answer\":\"measure\",\"distance\":7}}}'; \
                 cat > /dev/null");
    working.abort();
    waiting.abort();
    // The first child is never let go, and still the next question is answered.
    assert_eq!(ask(&bench, Some(1)).await, Ok(7));
    assert!(!alive(child));
    assert_eq!(bench.read("heard").lines().count(), 1);
    drop(held);
}

#[tokio::test]
async fn a_child_that_dies_fails_one_question_and_is_replaced() {
    let bench = Bench::new().await;
    bench.show().await;
    bench.query("read -r line; echo lost >&2; kill -SEGV $$");
    match ask(&bench, Some(1)).await {
        Err(QueryError::Kernel { why }) => {
            assert!(why.contains("SIGSEGV") && why.contains("lost"), "{why}");
        }
        other => panic!("{other:?}"),
    }
    bench.query("answer");
    let idle = ask(&bench, Some(1)).await.unwrap();

    // Died between two questions: nobody notices.
    // SAFETY: a plain system call on a child of this test.
    unsafe { libc::kill(idle, libc::SIGKILL) };
    soon(async {
        while !ended(idle) {
            tokio::task::yield_now().await;
        }
    })
    .await;
    assert_ne!(ask(&bench, Some(1)).await.unwrap(), idle);
}

/// A zombie has ended; it stays one until the session looks at it.
fn ended(pid: i32) -> bool {
    match std::fs::read_to_string(format!("/proc/{pid}/stat")) {
        Ok(stat) => stat.contains(") Z "),
        Err(_) => !alive(pid),
    }
}

// Value: protects=whoever measures something else does not wait for a volume, which can take minutes, and
// one process measures the volumes of a build; fails_when=both kinds of question stand in one queue, or
// each volume loads the shapes anew; why_new=only the search for the order had a process of its own;
// seam=the fake child; no_claim=how long the kernel takes
#[tokio::test]
async fn measuring_goes_on_while_a_volume_is_measured() {
    let bench = Bench::new().await;
    bench.show().await;
    let gate = bench.pause_point("gate");
    bench.query(
        "long() { case \"$line\" in *volume*) meet gate ;; esac; }
         answer long",
    );
    let volume = |node| tokio::spawn(bench.session.query(Some(1), Query::Volume { node }));
    let child = |answered: Result<Answered, QueryError>| match answered.unwrap().answer {
        Answer::Measure(m) => m.distance.unwrap() as i32,
        other => panic!("{other:?}"),
    };
    let (first, second) = (volume(0), volume(1));
    let held = gate.reached().await;
    let measuring = ask(&bench, Some(1)).await.unwrap();
    assert_eq!(ask(&bench, Some(1)).await, Ok(measuring));
    held.release();
    let first = child(soon(first).await.unwrap());
    gate.reached().await.release();
    assert_eq!(child(soon(second).await.unwrap()), first);
    assert_ne!(first, measuring);
    // Both are gone with their build.
    bench.show().await;
    soon(async {
        while alive(first) || alive(measuring) {
            tokio::time::sleep(Duration::from_millis(1)).await;
        }
    })
    .await;
}

#[tokio::test]
async fn a_question_over_the_limit_is_given_up() {
    // The limit is the builds' own, so the build before must be in time.
    let bench = Bench::with(|cfg| cfg.build_timeout = Duration::from_secs(2)).await;
    bench.show().await;
    let _gate = bench.pause_point("gate");
    bench.query("meet gate");
    match ask(&bench, Some(1)).await {
        Err(QueryError::Kernel { why }) => assert!(why.contains("no answer within 2 s"), "{why}"),
        other => panic!("{other:?}"),
    }
    let volume = Query::Volume { node: 0 };
    let volume = soon(bench.session.query(Some(1), volume)).await;
    assert_eq!(volume.unwrap_err(), QueryError::TimeLimit { seconds: 2.0 });
}

/// The scene is replaced while one question is being worked on and another waits.
#[tokio::test]
async fn open_questions_learn_that_the_scene_is_gone() {
    let bench = Bench::new().await;
    bench.show().await;
    let gate = bench.pause_point("gate");
    bench.query("answer meet gate");
    let working = tokio::spawn(bench.session.query(Some(1), measure()));
    let waiting = tokio::spawn(bench.session.query(Some(1), measure()));
    let _held = gate.reached().await;
    bench.show().await;
    for question in [working, waiting] {
        let stale = QueryError::StaleRef {
            built: 1,
            current: 2,
        };
        assert_eq!(soon(question).await.unwrap().unwrap_err(), stale);
    }
}
