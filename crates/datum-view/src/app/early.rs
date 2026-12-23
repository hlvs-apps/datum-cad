//! Bodies of the build that runs, shown before it is done in the place of the older ones.
//!
//! The scene stays the one of the last good build, and all that is picked, measured and sent is
//! about that one. So whatever becomes of the build, dropping what is in here puts the view back.

use std::collections::BTreeSet;
use std::sync::Arc;

use datum_view_proto::{
    BuildState, BuildStatus, Early, FaceRun, Node, NodeRole, Placed, Scene, Shape,
};

use crate::viewport::EarlyBodies;

/// Bodies come one by one, and each time all of them go to the graphics device again: not more
/// often than after so many seconds.
const PAUSE: f64 = 0.3;

pub struct EarlyParts {
    pub generation: u64,
    /// What the view shows.
    shown: EarlyBodies,
    /// The bodies' parts, also of those that wait.
    parts: BTreeSet<String>,
    waiting: Vec<(Early, Shape)>,
    next: f64,
}

impl EarlyParts {
    pub fn new(generation: u64) -> Self {
        EarlyParts {
            generation,
            shown: EarlyBodies::default(),
            parts: BTreeSet::new(),
            waiting: Vec::new(),
            next: f64::NEG_INFINITY,
        }
    }

    /// Whether `build` still runs, or its scene is on the way.
    pub fn belongs_to(&self, build: &BuildStatus) -> bool {
        let running = matches!(build.state, BuildState::Running { .. });
        running && build.generation == self.generation || build.shown == Some(self.generation)
    }

    /// After the connection came back the server tells of all of them again.
    pub fn put(&mut self, body: Early, shape: Shape) {
        if self.parts.insert(body.part.clone()) {
            self.waiting.push((body, shape));
        }
    }

    /// How many the view shows.
    pub fn count(&self) -> usize {
        self.shown.scene.nodes.len()
    }

    pub fn part(&self, node: u32) -> Option<&str> {
        let node = self.shown.scene.nodes.get(node as usize)?;
        Some(&node.name)
    }

    /// Seconds until the view should get what waits; `None` when nothing does.
    pub fn due(&self, now: f64) -> Option<f64> {
        (!self.waiting.is_empty()).then(|| (self.next - now).max(0.0))
    }

    /// All bodies so far, in the places of those of `scene`.
    pub fn take(&mut self, scene: &Scene, now: f64) -> EarlyBodies {
        self.next = now + PAUSE;
        let mut all = (*self.shown.scene).clone();
        for (body, shape) in self.waiting.drain(..) {
            let node = all.nodes.len() as u32;
            let boxes = shape.faces.iter().filter(|_| !body.placement.keeps_boxes());
            let placed = Placed {
                chunk: body.chunk,
                node,
                placement: body.placement,
                faces: vec![FaceRun(node, true, shape.faces.len() as u32)],
                boxes: boxes.map(|f| body.placement.bbox(&f.bbox)).collect(),
            };
            if all.add(shape, &placed).is_err() {
                // The scene has it too, and says what is wrong.
                continue;
            }
            let is_it = |n: &Node| n.role == NodeRole::Part && n.name == body.part;
            let old = scene.nodes.iter().position(is_it);
            self.shown.instead_of.push(old.map(|i| i as u32));
            all.nodes.push(Node {
                parent: None,
                role: NodeRole::Part,
                name: body.part,
                kind: String::new(),
                source: None,
                chain: Vec::new(),
                copy: None,
                bbox: None,
            });
        }
        self.shown.scene = Arc::new(all);
        self.shown.clone()
    }
}
