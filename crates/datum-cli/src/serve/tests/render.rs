//! Pictures for the agent.

use super::*;
use crate::display::protocol::{Legend, RenderSpec};
use datum_view_proto::{ColorBy, QueryError};

/// Draws the scene file itself, so a test sees which build's folder was read.
const DRAW: &str = "cp \"$out/scene.bin\" \"$png\"; cp \"$here/legend.json\" \"$legend\"";

fn spec() -> RenderSpec {
    RenderSpec {
        width: 320,
        height: 200,
        cameras: Vec::new(),
        color_by: ColorBy::Feature,
        section: None,
        hidden: vec![0],
    }
}

async fn bench(script: &str) -> (Bench, Legend) {
    let bench = Bench::new().await;
    let legend = Legend {
        color_by: ColorBy::Feature,
        background: "white".into(),
        views: Vec::new(),
        ambiguous: false,
        entries: Vec::new(),
        not_visible: vec!["plate".into()],
    };
    bench.put("legend.json", &serde_json::to_vec(&legend).unwrap());
    bench.put("render.sh", script.as_bytes());
    (bench, legend)
}

#[tokio::test]
async fn a_picture_comes_with_its_legend() {
    let (bench, legend) = bench(DRAW).await;
    let none = bench.session.render(spec()).await.unwrap_err();
    assert_eq!(none, QueryError::NoScene);
    bench.show().await;
    let picture = soon(bench.session.render(spec())).await.unwrap();
    assert_eq!((picture.generation, picture.stale), (1, false));
    assert_eq!(picture.legend, legend);
    let asked: RenderSpec = serde_json::from_str(&bench.read("spec.json")).unwrap();
    assert_eq!(asked, spec());

    bench.put("render.sh", b"echo no display >&2; exit 3");
    match soon(bench.session.render(spec())).await {
        Err(QueryError::Kernel { why }) => {
            assert!(why.contains("(exit code 3): no display"), "{why}");
        }
        other => panic!("{other:?}"),
    }
}

/// The folder of a replaced scene stays until the last picture of it is done.
#[tokio::test]
async fn a_picture_is_of_the_scene_it_was_asked_for() {
    let (bench, _) = bench(&format!("meet gate; {DRAW}")).await;
    bench.show().await;
    let gate = bench.pause_point("gate");
    let session = bench.session.clone();
    let render = tokio::spawn(async move { session.render(spec()).await });
    let held = gate.reached().await;
    bench.scene("second", &Summary::default());
    bench.show().await;
    held.release();
    let picture = soon(render).await.unwrap().unwrap();
    assert_eq!(picture.generation, 1);
    assert_eq!(
        datum_view_proto::decode_scene(&picture.png).unwrap().title,
        "first"
    );
}

/// A caller that gave up and the end of the session both stop the child.
#[tokio::test]
async fn a_picture_nobody_waits_for_is_not_drawn() {
    for shut_down in [false, true] {
        let (bench, _) = bench("meet gate").await;
        bench.show().await;
        let gate = bench.pause_point("gate");
        let session = bench.session.clone();
        let render = tokio::spawn(async move { session.render(spec()).await });
        let _held = gate.reached().await;
        let child: i32 = bench.read("render.pid").trim().parse().unwrap();
        if shut_down {
            soon(bench.session.shutdown()).await;
            assert!(!alive(child));
            assert!(soon(render).await.unwrap().is_err());
        } else {
            render.abort();
            soon(async {
                while alive(child) {
                    tokio::task::yield_now().await;
                }
            })
            .await;
        }
    }
}
