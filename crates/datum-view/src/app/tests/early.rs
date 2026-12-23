//! Bodies of the build that runs, before it is done.

use super::states::{crashed, rejected, running};
use super::*;

/// The demo design is shown, and the next build runs.
fn rebuilding() -> Rig {
    let mut rig = Rig::ready();
    rig.server.get().status(status(13, running(), Some(12)));
    rig.settle();
    rig
}

pub(super) fn status(generation: u64, state: BuildState, shown: Option<u64>) -> BuildStatus {
    BuildStatus {
        generation,
        state,
        shown,
        finished: Some(12),
        tried: vec![],
    }
}

/// A body of nothing but a face, told apart by its size.
pub(super) fn body(area: f64) -> Shape {
    Shape {
        faces: vec![FaceShape {
            surface: Surface::Other {
                name: "other".into(),
            },
            area,
            centroid: [0.0; 3],
            bbox: BBox {
                min: [0.0; 3],
                max: [1.0; 3],
            },
        }],
        ..Shape::default()
    }
}

/// The early bodies the view shows: their parts, and which node each takes the place of.
pub(super) fn shown(rig: &Rig) -> Vec<(String, Option<u32>)> {
    let seen = rig.view.get();
    let Some(early) = &seen.early else {
        return vec![];
    };
    let names = early.scene.nodes.iter().map(|n| n.name.clone());
    names.zip(early.instead_of.iter().copied()).collect()
}

/// Wait until all that has come may be shown.
pub(super) fn wait(rig: &mut Rig) {
    for _ in 0..4 {
        rig.settle();
    }
}

// Value: protects=what the user picks and says is about the last complete build; fails_when=an
// early body gets into the scene, moves the camera, or can be selected.
#[test]
fn an_early_body_takes_the_place_of_the_old_one_and_nothing_else_changes() {
    let mut rig = rebuilding();
    let seen = |rig: &Rig| {
        let view = rig.view.get();
        (view.views.len(), view.fits.len(), view.camera)
    };
    let (scene, before) = (rig.scene(), seen(&rig));
    rig.server.get().early("2101_kopf", &body(1.0));
    rig.server.get().early("spacer", &body(2.0));
    wait(&mut rig);
    let kopf = rig.node("2101_kopf", 0);
    let both = [("2101_kopf".into(), Some(kopf)), ("spacer".into(), None)];
    assert_eq!(shown(&rig), both);
    assert!(Arc::ptr_eq(&scene, &rig.scene()));
    assert_eq!(seen(&rig), before);
    rig.must_say("2 new parts here");

    rig.view.on_early(0, false);
    rig.h.step();
    rig.h.step();
    assert!(rig.selected().is_empty());
    rig.view.on_early(0, true);
    rig.settle();
    assert!(rig.selected().is_empty());
    rig.must_say("Not yet: “2101_kopf” is from the build that still runs");

    // The rest is there to be picked, as a thing of the build it is of.
    rig.hit("M6x20_ISO4762", 0, "");
    rig.type_message("longer");
    rig.click("Send");
    let server = rig.server.get();
    let sent = server.sent();
    assert_eq!(sent[0].picks[0].generation, 12);
    assert_eq!(sent[0].view.generation, 12);
}

// Value: protects=the last good scene, and one step from the old model to the new; fails_when=the
// early bodies of a build that failed or was replaced stay, or the old ones flash up between the
// end of a good build and its scene.
#[test]
fn early_bodies_go_with_their_build() {
    for (end, stays) in [
        (status(13, crashed(), Some(12)), false),
        (status(13, rejected(), Some(12)), false),
        (status(14, running(), Some(12)), false),
        // Done: its scene is on the way.
        (status(13, fakes::done(13).state, Some(13)), true),
        // And the next build has begun already.
        (status(14, running(), Some(13)), true),
    ] {
        let mut rig = rebuilding();
        let scene = rig.scene();
        rig.server.get().early("2101_kopf", &body(1.0));
        wait(&mut rig);
        assert_eq!(shown(&rig).len(), 1);
        rig.server.get().status(end.clone());
        wait(&mut rig);
        assert_eq!(shown(&rig).len(), usize::from(stays), "{end:?}");
        assert!(Arc::ptr_eq(&scene, &rig.scene()));
        if stays {
            rig.server.get().rebuilt(demo::scene(13));
            rig.settle();
            assert!(shown(&rig).is_empty());
            assert_eq!(rig.scene().generation, 13);
        }
        // One of a build nobody waits for any more is no news.
        rig.server.get().build.generation = 11;
        rig.server.get().early("2101_kopf", &body(1.0));
        wait(&mut rig);
        assert_eq!(shown(&rig).len(), 0);
    }
}

// Value: protects=the page while a machine of hundreds of bodies is built; fails_when=every body
// sends all of them to the graphics device again, or the last ones wait for ever.
#[test]
fn bodies_that_come_one_after_another_are_shown_together() {
    let mut rig = rebuilding();
    rig.server.get().early("a", &body(1.0));
    rig.h.step();
    rig.h.step();
    assert_eq!(shown(&rig).len(), 1, "the first at once");
    let first = rig.view.get().early.clone().unwrap().scene;
    rig.server.get().early("b", &body(2.0));
    rig.app_mut().early.as_mut().unwrap().put(
        Early {
            part: "a".into(),
            chunk: ChunkId::default(),
            placement: Placement::HERE,
        },
        body(1.0),
    );
    rig.h.step();
    let now = rig.app().now;
    let due = rig.app().early.as_ref().unwrap().due(now);
    if due.is_some() {
        let same = rig.view.get().early.clone().unwrap().scene;
        assert!(Arc::ptr_eq(&same, &first));
    }
    wait(&mut rig);
    let names: Vec<String> = shown(&rig).into_iter().map(|(name, _)| name).collect();
    assert_eq!(names, ["a", "b"], "each once, also when it is told again");
}

// Value: protects=the last good scene across a restart of the server; fails_when=bodies of the old
// server's build are taken for those of the new one's, which counts from the start again.
#[test]
fn early_bodies_do_not_outlive_their_server() {
    let mut rig = rebuilding();
    rig.server.get().early("2101_kopf", &body(1.0));
    wait(&mut rig);
    assert_eq!(shown(&rig).len(), 1);
    // The connection alone was lost: it is the same build, and it is told of again.
    rig.server.get().hang_up();
    wait(&mut rig);
    assert_eq!(shown(&rig).len(), 1);

    let mut other = FakeServer::with(demo::scene(12));
    other.session = 2;
    other.build = status(13, running(), Some(12));
    rig.server.get().restart(other);
    wait(&mut rig);
    rig.h.step();
    assert!(shown(&rig).is_empty());
}
