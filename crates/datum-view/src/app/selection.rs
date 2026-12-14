//! What is selected, and what of it goes along with a message.
//!
//! A click selects the deepest construction step under the pointer; Alt+click the single
//! face; Shift+click adds. The breadcrumb, Esc and the tree go up. Everything a message says
//! about a pick is copied out of the scene at the click, so a rebuild cannot change what
//! "this" means. What the 3D view showed then goes along, and stays when the pick goes up.

use datum_view_proto::{
    Node, NodeRole, PickContext, PickScope, PickedNode, Scene, Target, ViewState,
};

use crate::viewport::{Click, Hit, Marked};

#[derive(Clone, Debug, PartialEq)]
pub struct Pick {
    pub node: u32,
    pub face: Option<u32>,
    pub point: Option<[f64; 3]>,
    pub scope: PickScope,
    pub context: PickContext,
}

impl Pick {
    /// `node` itself, remembering the face and point a click met on the way to it. `view`: what
    /// the 3D view showed at that moment.
    pub fn node(
        scene: &Scene,
        node: u32,
        met: Option<(u32, [f64; 3])>,
        view: Option<ViewState>,
    ) -> Option<Pick> {
        let scope = match scene.nodes.get(node as usize)?.role {
            NodeRole::Feature => PickScope::Feature,
            NodeRole::Group | NodeRole::Part => PickScope::Part,
        };
        Some(Self::new(scene, node, met, scope, view))
    }

    /// What a measurement was taken from; the face of an edge stands for it.
    pub fn target(scene: &Scene, target: Target) -> Option<Pick> {
        let face = |face: u32, scope| {
            let f = scene.faces.get(face as usize)?;
            let met = Some((face, f.centroid));
            let mut pick = Self::new(scene, f.node, met, scope, None);
            // Nobody clicked there.
            (pick.point, pick.context.point) = (None, None);
            Some(pick)
        };
        match target {
            Target::Node { node } => Pick::node(scene, node, None, None),
            Target::Face { face: f } => face(f, PickScope::Face),
            Target::Edge { edge } => {
                let edge = scene.edges.get(edge as usize)?;
                face(*edge.faces.first()?, PickScope::Feature)
            }
            Target::Point { .. } => None,
        }
    }

    /// The single face that was hit.
    fn face(scene: &Scene, hit: &Hit, view: Option<ViewState>) -> Option<Pick> {
        scene.nodes.get(hit.node as usize)?;
        let met = Some((hit.face, hit.point));
        Some(Self::new(scene, hit.node, met, PickScope::Face, view))
    }

    fn new(
        scene: &Scene,
        node: u32,
        met: Option<(u32, [f64; 3])>,
        scope: PickScope,
        view: Option<ViewState>,
    ) -> Pick {
        let (face, point) = (met.map(|m| m.0), met.map(|m| m.1));
        Pick {
            node,
            face,
            point,
            scope,
            context: PickContext {
                generation: scene.generation,
                scope,
                path: scene
                    .path(node)
                    .into_iter()
                    .map(|i| picked(&scene.nodes[i as usize]))
                    .collect(),
                face: face.and_then(|f| scene.faces.get(f as usize).cloned()),
                point,
                node,
                face_index: face,
                view,
            },
        }
    }

    fn met(&self) -> Option<(u32, [f64; 3])> {
        self.face.zip(self.point)
    }

    /// One level up: from a face to the step that made it, from a step to what it is part of.
    fn up(&self, scene: &Scene) -> Option<Pick> {
        let node = match self.scope {
            PickScope::Face => self.node,
            _ => scene.nodes.get(self.node as usize)?.parent?,
        };
        Pick::node(scene, node, self.met(), self.context.view.clone())
    }

    pub fn marked(&self) -> Marked {
        match (self.scope, self.face) {
            (PickScope::Face, Some(f)) => Marked::Face(f),
            _ => Marked::Node(self.node),
        }
    }

    fn same(&self, other: &Pick) -> bool {
        self.marked() == other.marked()
    }
}

fn picked(n: &Node) -> PickedNode {
    PickedNode {
        role: n.role,
        name: n.name.clone(),
        kind: n.kind.clone(),
        source: n.source.clone(),
        chain: n.chain.clone(),
        copy: n.copy,
        bbox: n.bbox,
    }
}

/// The picks, first one first.
#[derive(Debug, Default)]
pub struct Selection {
    pub picks: Vec<Pick>,
}

impl Selection {
    /// A click in the 3D view, which showed `view`.
    pub fn click(&mut self, scene: &Scene, click: &Click, view: ViewState) {
        let Some(hit) = &click.hit else {
            // Missing the model while adding must not throw away what was picked.
            if !click.shift {
                self.picks.clear();
            }
            return;
        };
        let pick = if click.alt {
            Pick::face(scene, hit, Some(view))
        } else {
            Pick::node(scene, hit.node, Some((hit.face, hit.point)), Some(view))
        };
        if let Some(p) = pick {
            self.put(p, click.shift);
        }
    }

    /// Select `pick`, alone or as well. Adding what is already there takes it out.
    pub fn put(&mut self, pick: Pick, add: bool) {
        if !add {
            self.picks = vec![pick];
        } else if let Some(i) = self.picks.iter().position(|p| p.same(&pick)) {
            self.picks.remove(i);
        } else {
            self.picks.push(pick);
        }
    }

    /// Esc: the latest pick goes one level up; at the top it goes away.
    pub fn up(&mut self, scene: &Scene) {
        if let Some(last) = self.picks.pop() {
            self.picks.extend(last.up(scene));
        }
    }

    /// From the step to the one face of it that was clicked.
    pub fn only_face(&mut self, scene: &Scene) {
        if let Some(last) = self.picks.last_mut() {
            let met = last.met();
            if let Some(f) = met.and_then(|(f, _)| scene.faces.get(f as usize)) {
                let view = last.context.view.take();
                *last = Pick::new(scene, f.node, met, PickScope::Face, view);
            }
        }
    }

    /// The breadcrumb: the latest pick becomes `node`, one of those above it.
    pub fn up_to(&mut self, scene: &Scene, node: u32) {
        if let Some(last) = self.picks.last_mut() {
            let view = last.context.view.clone();
            if let Some(p) = Pick::node(scene, node, last.met(), view) {
                *last = p;
            }
        }
    }
}
