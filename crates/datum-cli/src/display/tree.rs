//! The construction trees the viewer shows, AS PLACED: one node per occurrence.
//!
//! The IR is a graph of builder calls. Read literally it makes a poor tree for people, so
//! two kinds of step share one node with the step below them:
//!
//! - what ONE builtin call is made of inside (`printed_thread(…)` is a sweep, a cylinder and
//!   a cut): the source has one call, so the tree has one node;
//! - a `move` / `rotate` and the builder written inside it: `move(cylinder(6mm, 9mm, z), …)`
//!   is one expression and reads as one cylinder. A move written elsewhere keeps its node,
//!   because its line is where the thing is placed.
//!
//! A bore that was cut away completely keeps its node, with no box.

use std::collections::{BTreeMap, BTreeSet};

use datum_core::build_chain::BuildStep;
use datum_core::geom::origin::FaceOrigin;
use datum_core::ir::{Design, ShapeId, ShapeKind};
use datum_core::Span;
use datum_view_proto::{BBox, Node, NodeRole, SourceRef};

use super::source::{Names, Places};

/// The most nodes a scene spells out. The IR is a graph: a solid reused under itself thirty
/// times would be a tree of 2^30 nodes. A part past the limit lists only the steps that have
/// faces.
const MAX_NODES: u64 = 50_000;

pub(crate) struct Tree<'a> {
    design: &'a Design,
    names: &'a Names,
    pub(crate) places: Places<'a>,
    pub(crate) nodes: Vec<Node>,
    /// The shape each node takes its kind from (the deepest of those that share it).
    heads: Vec<Option<ShapeId>>,
    /// Where a shape below a node went. Faces and the expansion find their node here.
    below: BTreeMap<(u32, ShapeId, Option<u32>), u32>,
    /// Nodes each shape expands to.
    sizes: Vec<u64>,
    part_names: BTreeSet<String>,
    /// The shapes whose chain was written out.
    #[cfg(test)]
    spelled: std::cell::RefCell<BTreeSet<ShapeId>>,
}

impl<'a> Tree<'a> {
    /// A tree that goes on after `nodes` and the `part_names` they use.
    pub(crate) fn new(
        design: &'a Design,
        names: &'a Names,
        places: Places<'a>,
        nodes: Vec<Node>,
        part_names: BTreeSet<String>,
    ) -> Self {
        Tree {
            design,
            names,
            places,
            heads: vec![None; nodes.len()],
            nodes,
            below: BTreeMap::new(),
            sizes: expanded_sizes(design),
            part_names,
            #[cfg(test)]
            spelled: Default::default(),
        }
    }

    /// The build chain of `shape`, written out. Only for a shape that gets a node: a small
    /// source can build thousands of shapes below thousands of steps each.
    fn chain(&self, shape: ShapeId) -> Vec<BuildStep> {
        #[cfg(test)]
        self.spelled.borrow_mut().insert(shape);
        self.design.build_chain(shape)
    }

    pub(crate) fn design(&self) -> &'a Design {
        self.design
    }

    pub(crate) fn into_nodes(self) -> (Vec<Node>, BTreeSet<String>) {
        (self.nodes, self.part_names)
    }

    /// A group or part named `name`, made unique: parts are hidden and coloured by name.
    pub(crate) fn add_part(
        &mut self,
        parent: Option<u32>,
        role: NodeRole,
        name: &str,
        kind: String,
        source: Option<SourceRef>,
    ) -> u32 {
        let mut unique = name.to_string();
        let mut k = 2;
        while !self.part_names.insert(unique.clone()) {
            unique = format!("{name}-{k}");
            k += 1;
        }
        self.push(Node {
            parent,
            role,
            name: unique,
            kind,
            source,
            chain: Vec::new(),
            copy: None,
            bbox: None,
        })
    }

    /// [`Tree::add_part`] for a body the source builds.
    pub(crate) fn add_shape_part(
        &mut self,
        parent: Option<u32>,
        shape: ShapeId,
        name: &str,
    ) -> u32 {
        let role = self.part_role(shape);
        let (kind, source) = self.kind_and_source(shape);
        let node = self.add_part(parent, role, name, kind, source);
        self.nodes[node as usize].chain = self.places.chain(&self.chain(shape));
        self.heads[node as usize] = Some(shape);
        node
    }

    /// The whole construction of `shape` below its node `top`.
    pub(crate) fn expand(&mut self, top: u32, shape: ShapeId) {
        let room = MAX_NODES.saturating_sub(self.nodes.len() as u64);
        if self.sizes.get(shape.0).is_none_or(|s| *s > room) {
            return;
        }
        let mut seen = BTreeSet::from([(top, shape)]);
        // Popped in source order, so the list reads like the tree from top to bottom.
        let mut todo = self.inputs(top, shape);
        while let Some((node, above, id, copy)) = todo.pop() {
            let at = self.child(node, above, id, copy);
            if seen.insert((at, id)) {
                todo.extend(self.inputs(at, id));
            }
        }
    }

    /// The operands of `shape` as (its node, itself, operand, copy), last first.
    fn inputs(&self, node: u32, shape: ShapeId) -> Vec<(u32, ShapeId, ShapeId, Option<u32>)> {
        let Some(s) = self.design.shapes.get(shape.0) else {
            return Vec::new();
        };
        let copies = copies(&s.kind);
        let mut out = Vec::new();
        for &input in &s.inputs {
            if !self.is_solid(input) {
                continue;
            }
            match copies {
                None => out.push((node, shape, input, None)),
                Some(n) => out.extend((0..n).map(|c| (node, shape, input, Some(c)))),
            }
        }
        out.reverse();
        out
    }

    /// The node a face of the body at `top` belongs to.
    pub(crate) fn face_node(&mut self, top: u32, origin: &FaceOrigin) -> u32 {
        let mut at = top;
        for step in origin.path.windows(2) {
            at = self.child(at, step[0].shape, step[1].shape, step[1].copy);
        }
        at
    }

    /// The node of `shape`, an operand of `above`, which stands at `node`.
    fn child(&mut self, node: u32, above: ShapeId, shape: ShapeId, copy: Option<u32>) -> u32 {
        let key = (node, shape, copy);
        if let Some(&known) = self.below.get(&key) {
            return known;
        }
        let at = if self.shares_node(above, shape) {
            if self.heads[node as usize] == Some(above) {
                self.heads[node as usize] = Some(shape);
                if self.is_move(above) {
                    let kind = self.kind_and_source(shape).0;
                    let node = &mut self.nodes[node as usize];
                    // Nothing named it: it is called what it is.
                    if node.name == node.kind && node.role == NodeRole::Feature {
                        node.name = kind.clone();
                    }
                    node.kind = kind;
                }
            }
            node
        } else {
            self.add_step(node, above, shape, copy)
        };
        self.below.insert(key, at);
        at
    }

    fn add_step(&mut self, parent: u32, above: ShapeId, shape: ShapeId, copy: Option<u32>) -> u32 {
        let (kind, source) = self.kind_and_source(shape);
        let chain = self.chain(shape);
        let name = self.name_in(shape, &chain);
        if self.nodes[parent as usize].role == NodeRole::Group {
            let name = self
                .member_name(above, shape)
                .or(name)
                .unwrap_or_else(|| kind.clone());
            let node = self.add_shape_part(Some(parent), shape, &name);
            self.nodes[node as usize].copy = copy;
            return node;
        }
        let chain = self.places.chain(&chain);
        let node = self.push(Node {
            parent: Some(parent),
            role: NodeRole::Feature,
            name: name.unwrap_or_else(|| kind.clone()),
            kind,
            source,
            chain,
            copy,
            bbox: None,
        });
        self.heads[node as usize] = Some(shape);
        node
    }

    fn push(&mut self, node: Node) -> u32 {
        self.nodes.push(node);
        self.heads.push(None);
        (self.nodes.len() - 1) as u32
    }

    /// Whether `shape` and the step `above` it are one call in the source.
    fn shares_node(&self, above: ShapeId, shape: ShapeId) -> bool {
        let (Some(a), Some(s)) = (
            self.design.shapes.get(above.0),
            self.design.shapes.get(shape.0),
        ) else {
            return false;
        };
        // The same text run twice (a helper, a loop) is two things: the chains tell.
        !s.span.is_empty()
            && (s.span == a.span || (self.is_move(above) && contains(a.span, s.span)))
            && self.design.same_build_chain(above, shape)
    }

    fn is_move(&self, shape: ShapeId) -> bool {
        self.design.shapes.get(shape.0).is_some_and(|s| {
            matches!(
                s.kind,
                ShapeKind::Translate { .. } | ShapeKind::Rotate { .. }
            )
        })
    }

    fn is_solid(&self, shape: ShapeId) -> bool {
        self.design
            .shapes
            .get(shape.0)
            .is_some_and(|s| !matches!(s.kind, ShapeKind::Axis))
    }

    /// A union's members are parts of their own, so the union is a group, moved or not.
    fn part_role(&self, shape: ShapeId) -> NodeRole {
        let mut at = shape;
        while let Some(s) = self.design.shapes.get(at.0) {
            match (&s.kind, s.inputs.first()) {
                (ShapeKind::Union, _) => return NodeRole::Group,
                (
                    ShapeKind::Translate { .. }
                    | ShapeKind::Rotate { .. }
                    | ShapeKind::Mirror { .. },
                    Some(&next),
                ) if next < at => at = next,
                _ => break,
            }
        }
        NodeRole::Part
    }

    fn kind_and_source(&mut self, shape: ShapeId) -> (String, Option<SourceRef>) {
        match self.design.shapes.get(shape.0) {
            Some(s) => (self.names.builder(s.span, &s.kind), self.places.at(s.span)),
            None => ("shape".to_string(), None),
        }
    }

    /// What `union(kopf, …)` calls its member `shape`.
    pub(crate) fn member_name(&self, union: ShapeId, shape: ShapeId) -> Option<String> {
        let inputs = &self.design.shapes.get(union.0)?.inputs;
        let at = inputs.iter().position(|i| *i == shape)?;
        self.design
            .union_member_names(union)?
            .get(at)
            .cloned()
            .flatten()
    }

    /// The name the source gives `shape`, if any.
    pub(crate) fn feature_name(&self, shape: ShapeId) -> Option<String> {
        self.name_in(shape, &self.chain(shape))
    }

    fn name_in(&self, shape: ShapeId, chain: &[BuildStep]) -> Option<String> {
        let s = self.design.shapes.get(shape.0)?;
        self.names.of_shape(s.span, chain)
    }
}

/// Every node's box, from the faces up: `own` is the box of each node's own faces.
pub(crate) fn add_boxes(nodes: &mut [Node], own: &BTreeMap<u32, BBox>) {
    for i in (0..nodes.len()).rev() {
        if let Some(&b) = own.get(&(i as u32)) {
            nodes[i].bbox = Some(nodes[i].bbox.map_or(b, |a| joined(a, b)));
        }
        // Parents come first, so by now `i` has the boxes of everything below it.
        if let (Some(b), Some(p)) = (nodes[i].bbox, nodes[i].parent) {
            let above = &mut nodes[p as usize].bbox;
            *above = Some(above.map_or(b, |a| joined(a, b)));
        }
    }
}

/// The smallest box around both.
pub(crate) fn joined(a: BBox, b: BBox) -> BBox {
    BBox {
        min: std::array::from_fn(|i| a.min[i].min(b.min[i])),
        max: std::array::from_fn(|i| a.max[i].max(b.max[i])),
    }
}

fn contains(outer: Span, inner: Span) -> bool {
    outer.start <= inner.start && inner.end <= outer.end
}

/// How often a step repeats its operand, when it does.
fn copies(kind: &ShapeKind) -> Option<u32> {
    match kind {
        ShapeKind::LinearPattern { count, .. } | ShapeKind::CircularPattern { count, .. } => {
            Some(count.value.max(0.0) as u32)
        }
        _ => None,
    }
}

/// How many nodes each shape expands to, itself included. A shape's operands have smaller
/// ids, so one pass in order is enough.
fn expanded_sizes(design: &Design) -> Vec<u64> {
    let mut sizes: Vec<u64> = Vec::with_capacity(design.shapes.len());
    for s in &design.shapes {
        let below = s.inputs.iter().fold(0u64, |sum, i| {
            sum.saturating_add(sizes.get(i.0).copied().unwrap_or(u64::MAX))
        });
        let times = u64::from(copies(&s.kind).unwrap_or(1));
        sizes.push(below.saturating_mul(times).saturating_add(1));
    }
    sizes
}

#[cfg(test)]
mod tests {
    use super::*;
    use datum_core::diag::SourceMap;
    use datum_view_proto::ChainStep;

    /// The finished tree of the first `emit`.
    fn with_tree<R>(source: &str, look: impl FnOnce(&Tree) -> R) -> R {
        let r = datum_core::pipeline::compile(source);
        assert!(r.accepted(), "{:?}", r.diagnostics);
        let design = r.design.expect("a design");
        let root = r.emits[0].shape.expect("a made part");
        let map = SourceMap::single("t.datum", source);
        let names = Names::of(&r.program);
        let places = Places::new(&map, std::path::Path::new("t.datum"));
        let mut tree = Tree::new(&design, &names, places, Vec::new(), BTreeSet::new());
        let top = tree.add_shape_part(None, root, &r.emits[0].name);
        tree.expand(top, root);
        look(&tree)
    }

    /// The tree of the first `emit`, one node a line: name, builder, copy, source line.
    fn outline(source: &str) -> String {
        with_tree(source, |tree| outline_of(&tree.nodes))
    }

    fn outline_of(nodes: &[Node]) -> String {
        let depth = |mut i: usize| {
            let mut d = 0;
            while let Some(p) = nodes[i].parent {
                assert!((p as usize) < i, "parents come first");
                i = p as usize;
                d += 1;
            }
            d
        };
        (nodes.iter().enumerate())
            .map(|(i, n)| {
                let copy = n.copy.map(|c| format!(" #{c}")).unwrap_or_default();
                let line = n.source.as_ref().map_or(0, |s| s.line);
                let pad = "  ".repeat(depth(i));
                format!("{pad}{} ({}){copy} :{line}\n", n.name, n.kind)
            })
            .collect()
    }

    #[test]
    fn a_plate_reads_as_its_author_wrote_it() {
        // The bore is moved where it is made, the slot somewhere else: one node and two.
        let got = outline(
            "fn main() { process fdm; emit plate(); }
            fn plate() -> Solid {
                let z = datum_z();
                let body = box(40mm, 20mm, 5mm);
                let bore = move(cylinder(6mm, 9mm, z), 10mm, 10mm, -2mm);
                let slot = box(4mm, 10mm, 9mm);
                let drilled = cut(body, bore);
                let slotted = cut(drilled, move(slot, 20mm, 5mm, -2mm));
                return cut(slotted, rotate(move(box(9mm, 9mm, 9mm), 0mm, 0mm, 2mm), 1, 0, 0, 45deg));
            }",
        );
        assert_eq!(
            got,
            "\
plate (cut) :9
  slotted (cut) :8
    drilled (cut) :7
      body (box) :4
      bore (cylinder) :5
    move (move) :8
      slot (box) :6
  box (box) :9
"
        );
    }

    #[test]
    fn every_copy_of_a_pattern_has_its_own_node() {
        let got = outline(
            "fn main() { process fdm; emit row(); }
            fn row() -> Solid {
                let z = datum_z();
                let peg = cylinder(6mm, 4mm, z);
                return linear_pattern(peg, 3, 10mm, z);
            }",
        );
        assert_eq!(
            got,
            "\
row (linear_pattern) :5
  peg (cylinder) #0 :4
  peg (cylinder) #1 :4
  peg (cylinder) #2 :4
"
        );
    }

    /// A small source can build thousands of shapes below thousands of steps each.
    #[test]
    fn only_a_shape_with_a_node_has_its_chain_written_out() {
        let source = "fn deep(k: Count) -> Solid {
                if k == 0 {
                    let unused = [box(1mm, 1mm, 1mm) for i in 0..50];
                    return move(cylinder(6mm, 9mm, datum_z()), 1mm, 0mm, 0mm);
                }
                for a in 0..1 { for b in 0..1 { return deep(k - 1); } }
                return box(1mm, 1mm, 1mm);
            }
            fn main() { process fdm; emit fuse(deep(20), box(3mm, 3mm, 3mm)); }";
        with_tree(source, |tree| {
            assert_eq!(
                outline_of(&tree.nodes),
                "\
fuse (fuse) :9
  deep (cylinder) :4
  box (box) :9
"
            );
            // 21 calls and 40 passes. Each would have its place and its excerpt, in every node.
            let chain = &tree.nodes[1].chain;
            assert_eq!(chain.len(), 33);
            let step = |i: usize| match &chain[i] {
                ChainStep::Call { function, at } => (function.as_str(), at.line),
                ChainStep::Loop { var, at, .. } => (var.as_str(), at.line),
            };
            assert_eq!(
                [step(0), step(1), step(2)],
                [("deep", 9), ("a", 6), ("b", 6)]
            );
            assert_eq!(step(16), ("… 29 more steps", 6));
            assert_eq!([step(31), step(32)], [("b", 6), ("deep", 6)]);
            let kinds: Vec<&ShapeKind> = (tree.spelled.borrow().iter())
                .map(|s| &tree.design.shapes[s.0].kind)
                .collect();
            assert!(
                matches!(
                    kinds[..],
                    [
                        ShapeKind::Translate { .. },
                        ShapeKind::Box { .. },
                        ShapeKind::Fuse
                    ]
                ),
                "{kinds:?}"
            );
        });
    }

    #[test]
    fn a_solid_reused_under_itself_does_not_explode() {
        let got = outline(
            "fn dbl(a: Solid, k: Count) -> Solid {
                if k == 0 { return a; }
                return dbl(fuse(a, move(a, 1mm, 0mm, 0mm)), k - 1);
            }
            fn main() { process fdm; emit dbl(box(1mm, 1mm, 1mm), 40); }",
        );
        // 2^40 nodes spelled out; the part alone, until faces ask for more.
        assert_eq!(got.lines().count(), 1, "{got}");
    }
}
