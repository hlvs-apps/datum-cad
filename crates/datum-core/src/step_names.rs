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

/// The most nodes a named tree holds. A union whose members would take it past this
/// becomes a leaf (still exported whole, its solids named by it). The IR is a DAG: a union
/// reused under itself (`a2 = union(a1, move(a1))`, thirty levels deep) EXPANDS to 2^30
/// nodes as a tree, so the expansion is bounded — memory and time stay linear in this bound
/// whatever the IR, never an out-of-memory.
pub const MAX_NODES: usize = 200_000;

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
        self.path_split(path).0
    }

    /// [`Self::path_name`], and the indices below the leaf that it ignores.
    pub fn path_split<'a>(&self, path: &'a [u32]) -> (String, &'a [u32]) {
        let mut node = self;
        let mut parts: Vec<&str> = Vec::new();
        for &i in path {
            let Some(child) = node.children.get(i as usize) else {
                break;
            };
            node = child;
            parts.push(&node.name);
        }
        let name = if parts.is_empty() {
            self.name.clone()
        } else {
            parts.join("/")
        };
        (name, &path[parts.len()..])
    }
}

/// The product tree of deliverable `root` named `root_name`, or `None` when `root` (seen
/// through `move` / `rotate` / `mirror`) is not a union — a single part keeps its plain,
/// one-product STEP. At most [`MAX_NODES`] nodes (and [`MAX_DEPTH`] levels): a union past
/// either bound is a leaf.
pub fn named_tree(design: &Design, root: ShapeId, root_name: &str) -> Option<NamedNode> {
    let core = through_transforms(design, root);
    if !matches!(design.shapes.get(core.0)?.kind, ShapeKind::Union) {
        return None;
    }
    let mut budget = MAX_NODES;
    Some(node(design, root, root_name.to_string(), 0, &mut budget))
}

/// The names of a FLAT compound of `root`'s leaf members — one child per
/// [`crate::assembly::leaf_members`]`(design, root)`, in that order — as a tree whose
/// child `i` is leaf `i`, named by the members it lies in (`bretter/brett 2`, the names
/// [`NamedNode::path_name`] gives the nested tree's solids) and, when that leaf is itself
/// a moved union, carrying its own members below it. What an operand built as the
/// compound of its members' solved solids is decoded with (`interference(x)`). The same
/// bounds as [`named_tree`]: past them a leaf has no members below it, and a name stops
/// at [`MAX_DEPTH`] groups.
pub fn flat_tree(design: &Design, root: ShapeId, root_name: &str) -> NamedNode {
    let mut budget = MAX_NODES;
    let mut seen = std::collections::BTreeSet::new();
    let mut children = Vec::new();
    // (shape, its path name, its own name, depth), pre-order like `leaf_members`.
    let mut stack: Vec<(ShapeId, String, String, usize)> =
        vec![(root, String::new(), root_name.to_string(), 0)];
    while let Some((id, path, own, depth)) = stack.pop() {
        if !seen.insert(id) {
            continue;
        }
        match design.shapes.get(id.0) {
            Some(shape) if matches!(shape.kind, ShapeKind::Union) => {
                let names = design
                    .union_member_names(id)
                    .filter(|n| n.len() == shape.inputs.len())
                    .unwrap_or_else(|| vec![None; shape.inputs.len()]);
                for (i, (&input, member)) in shape.inputs.iter().zip(names).enumerate().rev() {
                    let member = member.unwrap_or_else(|| format!("{own} {}", i + 1));
                    let child_path = if path.is_empty() {
                        member.clone()
                    } else if depth >= MAX_DEPTH {
                        path.clone()
                    } else {
                        format!("{path}/{member}")
                    };
                    stack.push((input, child_path, member, depth + 1));
                }
            }
            _ => {
                let name = if path.is_empty() { own } else { path };
                let leaf = node(design, id, name, depth, &mut budget);
                children.push(leaf);
            }
        }
    }
    NamedNode {
        name: root_name.to_string(),
        children,
    }
}

fn node(design: &Design, id: ShapeId, name: String, depth: usize, budget: &mut usize) -> NamedNode {
    let leaf = |name: String| NamedNode {
        name,
        children: Vec::new(),
    };
    let core = through_transforms(design, id);
    let Some(shape) = design.shapes.get(core.0) else {
        return leaf(name);
    };
    if !matches!(shape.kind, ShapeKind::Union) || depth >= MAX_DEPTH || *budget < shape.inputs.len()
    {
        return leaf(name);
    }
    // Paid BEFORE the members are named or expanded: the tree never holds more than
    // `MAX_NODES` nodes, and a reused union is expanded only while the budget lasts.
    *budget -= shape.inputs.len();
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
            node(design, input, member, depth + 1, budget)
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
        assert_eq!(t.path_split(&[0, 3]), ("kopf".to_string(), &[3][..]));
        assert_eq!(t.path_split(&[1, 1]).1, &[] as &[u32]);
        assert_eq!(t.path_name(&[]), "machine");
    }

    /// Nodes of a tree (iterative: the tree may be wide).
    fn count(t: &NamedNode) -> usize {
        let mut n = 0;
        let mut stack = vec![t];
        while let Some(x) = stack.pop() {
            n += 1;
            stack.extend(x.children.iter());
        }
        n
    }

    fn design_of(src: &str) -> (Design, ShapeId) {
        let r = crate::pipeline::compile(src);
        assert!(r.accepted(), "{:?}", r.diagnostics);
        let root = r
            .emits
            .first()
            .and_then(|e| e.shape)
            .expect("an emitted shape");
        (r.design.expect("a design"), root)
    }

    // Value: protects=the named product tree of a union deliverable is bounded, so `build -o
    // x.step`, `export` and an `interference(x)` report never run out of memory on a union
    // DAG that reuses itself; fails_when=`named_tree` expands the shared DAG `a(k+1) =
    // union(a(k), move(a(k)))` into a full tree (2^31 nodes thirty levels deep: an OOM);
    // why_new=only the nesting depth was bounded; seam=none; no_claim=does not pin which
    // unions keep their members once the bound is reached (the first in pre-order)
    #[test]
    fn a_self_reusing_union_dag_names_a_bounded_tree() {
        let (design, root) = design_of(
            "fn dbl(a: Solid, k: Count) -> Solid {
                if k == 0 { return a; }
                return dbl(union(a, move(a, 1mm, 0mm, 0mm)), k - 1);
            }
            fn main() { process fdm; emit dbl(box(1mm, 1mm, 1mm), 30); }",
        );
        let t = named_tree(&design, root, "x").expect("a union");
        assert!(count(&t) <= MAX_NODES + 1, "{} nodes", count(&t));
        // The first members keep their structure.
        assert_eq!(t.children.len(), 2);
        let f = flat_tree(&design, root, "x");
        assert_eq!(
            f.children.len(),
            crate::assembly::leaf_members(&design, root).len()
        );
        assert!(
            count(&f) <= MAX_NODES + 1 + f.children.len(),
            "{} nodes",
            count(&f)
        );
    }

    // Value: protects=an operand built as the FLAT compound of its leaf members is named
    // leaf by leaf with the members it lies in; fails_when=`interference(x)` decodes the
    // flat compound's paths with the nested `named_tree` (child 1 of the flat compound is
    // `brett 1`, not the group `bretter`; child 2 is past the root's two members); why_new=no
    // test named a nested union through its flat compound; seam=none; no_claim=none
    #[test]
    fn a_flat_compound_is_named_by_its_leaves() {
        let (design, root) = design_of(
            "fn main() {
                process fdm;
                let kopf = box(1mm, 1mm, 1mm);
                let brett = move(box(1mm, 1mm, 1mm), 2mm, 0mm, 0mm);
                let brett2 = move(box(1mm, 1mm, 1mm), 4mm, 0mm, 0mm);
                let bretter = union(brett, brett2);
                let machine = union(kopf, bretter);
                emit machine;
            }",
        );
        let f = flat_tree(&design, root, "");
        let names: Vec<&str> = f.children.iter().map(|c| c.name.as_str()).collect();
        assert_eq!(names, ["kopf", "bretter/brett", "bretter/brett2"]);
        assert_eq!(f.path_name(&[1]), "bretter/brett");
        assert_eq!(f.path_name(&[2, 0]), "bretter/brett2");
        // The nested tree reads the same flat paths wrong.
        let t = named_tree(&design, root, "").expect("a union");
        assert_eq!(t.path_name(&[1]), "bretter");
    }
}
