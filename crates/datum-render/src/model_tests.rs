//! What a model keeps of the one before it.

use std::sync::Arc;

use datum_view_proto::{NodeRole, Scene};

use super::camera::View;
use super::demo::{self, Builder};
use super::model::Model;

fn blocks(sizes: [f64; 3]) -> Arc<Scene> {
    let mut b = Builder::default();
    for (i, size) in (0u32..).zip(sizes) {
        let x = 30.0 * f64::from(i);
        b.block(&format!("block{i}"), [x, 0.0, 0.0], [x + size, 10.0, 10.0]);
    }
    Arc::new(demo::in_bodies(b.finish("blocks")))
}

/// All that the search trees of the model answer for some rays and planes.
fn answers(model: &Model) -> Vec<Vec<u32>> {
    let mut out = Vec::new();
    for i in 0..60 {
        let i = f64::from(i);
        let from = [(i * 0.7).sin(), (i * 1.3).cos(), (i * 0.4).sin() + 0.1];
        let view = View {
            target: model.bounds.center(),
            height: 90.0,
            ..View::default()
        }
        .looking_from(from);
        let ray = view.ray([200.0 + 3.0 * i, 200.0 - i], [400.0, 400.0]);
        // Which boxes are looked into is the tree's business; what is in them is not.
        let mut sets: [Vec<u32>; 4] = Default::default();
        model.cast(&ray, &mut f64::INFINITY.clone(), |t, _| sets[0].push(t));
        model.crossing(from, 3.0, |t| sets[1].push(t));
        model.pieces_around(&ray, |_, _| 2.0, |p| sets[2].push(p));
        model.centers_around(&ray, |_| 5.0, |c| sets[3].push(c));
        for mut set in sets {
            set.sort_unstable();
            out.push(set);
        }
    }
    out
}

// Value: protects=a click finds the same whatever the view showed before; fails_when=a tree is
// kept for a body that is another now, or its numbers are counted from the wrong place.
#[test]
fn a_body_keeps_its_trees_and_they_say_the_same_as_new_ones() {
    let first = Model::new(blocks([10.0, 12.0, 14.0]));
    assert!(!first.prepare(usize::MAX));
    let next = blocks([10.0, 9.0, 14.0]);
    let (kept, new) = (
        Model::after(next.clone(), Some(&first)),
        Model::new(next.clone()),
    );
    let kept_of = |k: usize| Arc::ptr_eq(&kept.runs[k].trees, &first.runs[k].trees);
    assert_eq!([0, 1, 2].map(kept_of), [true, false, true]);
    let all = answers(&kept);
    assert_eq!(all, answers(&new));
    assert!(all.iter().any(|set| !set.is_empty()));

    // The same bodies under other nodes: nothing that is drawn is new.
    let mut renamed = (*next).clone();
    renamed.nodes[2].role = NodeRole::Feature;
    renamed.nodes[2].parent = Some(1);
    let renamed = Arc::new(renamed);
    let mut model = kept;
    assert!(model.renamed(&renamed), "the same bodies");
    let fresh = Model::new(renamed.clone());
    assert_eq!(
        (&model.face_body, &model.node_body),
        (&fresh.face_body, &fresh.node_body)
    );
    assert_eq!(answers(&model), all);
    assert!(!model.renamed(&blocks([10.0, 12.0, 14.0])));
}

/// A scene that nobody cut into bodies has no names to know them by.
#[test]
fn bodies_without_a_name_are_never_taken_for_the_same() {
    let scene = |size| {
        let mut b = Builder::default();
        b.block("one", [0.0; 3], [size; 3]);
        Arc::new(b.finish("one"))
    };
    let mut model = Model::new(scene(10.0));
    model.prepare(usize::MAX);
    let next = Model::after(scene(20.0), Some(&model));
    assert!(!Arc::ptr_eq(&next.runs[0].trees, &model.runs[0].trees));
    assert!(!model.renamed(&scene(20.0)));
}
