//! The NAMED product tree of a `union(...)` deliverable: what its STEP shows in a CAD
//! browser, and how an `interference(x)` obligation names the solids it reports.
//!
//! A union lowers to a compound of its members, in input order (`move` / `rotate` /
//! `mirror` keep that structure), so the lowered shape's compound tree mirrors the IR's
//! union tree. Each member is named by the source it was written as
//! ([`crate::ir::Design::union_names`]: `kopf` for `union(kopf, …)`, `head` for
//! `union(lib::head(0), …)`, `board_inst 3` for the third element of
//! `..[board_inst(i) for i in 0..16]`); an unnamed member is `<parent> <i>`. A member that
//! is itself a union is a GROUP (a sub-assembly in the STEP); anything else is a LEAF (one
//! product). The writer ([`crate::geom::GeometryBackend::write_step_named`]) checks the
//! tree against the shape and falls back to the plain export when they disagree.

use crate::ir::{Design, ShapeId, ShapeKind};

/// The deepest union nesting named; deeper unions become leaves (still exported whole).
const MAX_DEPTH: usize = 64;

/// One node of a deliverable's product tree. A node without children is a leaf.
#[derive(Clone, Debug, PartialEq)]
pub struct NamedNode {
    pub name: String,
    pub children: Vec<NamedNode>,
}

impl NamedNode {
    /// The tree in pre-order as parallel lists: each node's name and child count (0 =
    /// leaf). The form the kernel writer reads.
    pub fn preorder(&self) -> (Vec<String>, Vec<u32>) {
        let mut names = Vec::new();
        let mut counts = Vec::new();
        let mut stack = vec![self];
        while let Some(n) = stack.pop() {
            names.push(n.name.clone());
            counts.push(u32::try_from(n.children.len()).unwrap_or(u32::MAX));
            for c in n.children.iter().rev() {
                stack.push(c);
            }
        }
        (names, counts)
    }

    /// The name of the solid at compound path `path` (child indices from the root): the
    /// names of the groups it lies in and of its leaf, `/`-joined, without the root's.
    /// Indices below a leaf (the solids of one fused part) are ignored.
    pub fn path_name(&self, path: &[u32]) -> String {
        let mut node = self;
        let mut parts: Vec<&str> = Vec::new();
        for &i in path {
            let Some(child) = node.children.get(i as usize) else {
                break;
            };
            node = child;
            parts.push(&node.name);
        }
        if parts.is_empty() {
            self.name.clone()
        } else {
            parts.join("/")
        }
    }
}

/// The product tree of deliverable `root` named `root_name`, or `None` when `root` (seen
/// through `move` / `rotate` / `mirror`) is not a union — a single part keeps its plain,
/// one-product STEP.
pub fn named_tree(design: &Design, root: ShapeId, root_name: &str) -> Option<NamedNode> {
    let core = through_transforms(design, root);
    if !matches!(design.shapes.get(core.0)?.kind, ShapeKind::Union) {
        return None;
    }
    Some(node(design, root, root_name.to_string(), 0))
}

fn node(design: &Design, id: ShapeId, name: String, depth: usize) -> NamedNode {
    let core = through_transforms(design, id);
    let Some(shape) = design.shapes.get(core.0) else {
        return NamedNode {
            name,
            children: Vec::new(),
        };
    };
    if !matches!(shape.kind, ShapeKind::Union) || depth >= MAX_DEPTH {
        return NamedNode {
            name,
            children: Vec::new(),
        };
    }
    let names = design
        .union_member_names(core)
        .filter(|n| n.len() == shape.inputs.len())
        .unwrap_or_else(|| vec![None; shape.inputs.len()]);
    let children = shape
        .inputs
        .iter()
        .zip(names)
        .enumerate()
        .map(|(i, (&input, member))| {
            let member = member.unwrap_or_else(|| format!("{name} {}", i + 1));
            node(design, input, member, depth + 1)
        })
        .collect();
    NamedNode { name, children }
}

/// `id` seen through the rigid transforms that keep a compound's structure.
fn through_transforms(design: &Design, mut id: ShapeId) -> ShapeId {
    for _ in 0..design.shapes.len() {
        let Some(shape) = design.shapes.get(id.0) else {
            break;
        };
        if !matches!(
            shape.kind,
            ShapeKind::Translate { .. } | ShapeKind::Rotate { .. } | ShapeKind::Mirror { .. }
        ) {
            break;
        }
        let next = shape.inputs.iter().copied().find(|i| {
            !matches!(
                design.shapes.get(i.0).map(|s| &s.kind),
                Some(ShapeKind::Axis)
            )
        });
        match next {
            Some(n) => id = n,
            None => break,
        }
    }
    id
}

#[cfg(test)]
mod tests {
    use super::*;

    fn leaf(n: &str) -> NamedNode {
        NamedNode {
            name: n.to_string(),
            children: Vec::new(),
        }
    }

    #[test]
    fn preorder_and_path_names() {
        let t = NamedNode {
            name: "machine".into(),
            children: vec![
                leaf("kopf"),
                NamedNode {
                    name: "bretter".into(),
                    children: vec![leaf("brett 1"), leaf("brett 2")],
                },
            ],
        };
        let (names, counts) = t.preorder();
        assert_eq!(names, ["machine", "kopf", "bretter", "brett 1", "brett 2"]);
        assert_eq!(counts, [2, 0, 2, 0, 0]);
        assert_eq!(t.path_name(&[1, 1]), "bretter/brett 2");
        assert_eq!(t.path_name(&[0, 3]), "kopf");
        assert_eq!(t.path_name(&[]), "machine");
    }
}
