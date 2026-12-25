//! What of a design is not made: `reference(…)` geometry, and imports in a design with printed screws or
//! mechanism joints. The one answer for a `volume`, `mass` or `weight` obligation, for the mass that `optimize`
//! looks for and for what is printed.

use std::collections::BTreeSet;

use super::held::{copies, moves};
use crate::ir::{Design, ShapeId, ShapeKind};

/// The leaf members of the emitted `roots` that are `reference(…)` geometry (in a design with printed
/// screws or mechanism joints imports too) in all of them: they are not made.
pub(crate) fn not_made(design: &Design, roots: impl Iterator<Item = ShapeId>) -> BTreeSet<ShapeId> {
    if design.references.is_empty() && design.imported_assets.is_empty() {
        return Default::default();
    }
    crate::part_plan::reference_only(design, roots, |shape| is_not_made(design, shape))
}

/// Whether the shape is geometry that is not made, or nothing but a group of such.
fn is_not_made(design: &Design, id: ShapeId) -> bool {
    let mut open = vec![id];
    let mut seen = BTreeSet::new();
    while let Some(id) = open.pop() {
        if design.is_environment(id) || !seen.insert(id) {
            continue;
        }
        match design.shapes.get(id.0) {
            Some(shape) if is_group(&shape.kind) && !shape.inputs.is_empty() => {
                open.extend(&shape.inputs);
            }
            _ => return false,
        }
    }
    true
}

/// Whether the shape is others as they are: next to each other, moved or copied.
fn is_group(kind: &ShapeKind) -> bool {
    matches!(kind, ShapeKind::Union) || moves(kind) || copies(kind)
}

/// The design in which every group that the `parts` move, mirror or copy as a whole (`move(union(part,
/// field), …)`) is without its geometry that is not made, and the names of that. (Such a group is one member,
/// so [`not_made`] cannot name what is in it.) `None` where there is none.
pub fn groups_as_made(design: &Design, parts: &[ShapeId]) -> Option<(Design, BTreeSet<String>)> {
    if design.references.is_empty() && design.imported_assets.is_empty() {
        return None;
    }
    let mut made: Option<Design> = None;
    let mut names = BTreeSet::new();
    let mut open: Vec<(ShapeId, bool)> = parts.iter().map(|&part| (part, false)).collect();
    let mut seen = BTreeSet::new();
    while let Some((id, below)) = open.pop() {
        let Some(shape) = design.shapes.get(id.0).filter(|s| is_group(&s.kind)) else {
            continue;
        };
        if !seen.insert((id, below)) || is_not_made(design, id) {
            continue;
        }
        let is_union = matches!(shape.kind, ShapeKind::Union);
        let kept = |&input: &ShapeId| !is_not_made(design, input);
        if is_union && below && !shape.inputs.iter().all(kept) {
            let told = design.union_member_names(id).unwrap_or_default();
            for (i, _) in shape.inputs.iter().enumerate().filter(|(_, x)| !kept(x)) {
                let name = told.get(i).cloned().flatten();
                names.insert(name.unwrap_or_else(|| "reference".to_string()));
            }
            let made = made.get_or_insert_with(|| design.clone());
            if let Some(group) = made.shapes.get_mut(id.0) {
                group.inputs.retain(kept);
            }
        }
        open.extend(
            shape
                .inputs
                .iter()
                .map(|&input| (input, below || !is_union)),
        );
    }
    made.map(|made| (made, names))
}

/// The names of those of the `references` that the part `root` holds, copies of one part under one
/// name, and whether it holds nothing else.
pub(crate) fn references_in(
    design: &Design,
    root: ShapeId,
    references: &BTreeSet<ShapeId>,
) -> (BTreeSet<String>, bool) {
    let groups = groups_as_made(design, &[root]);
    let mut names = groups.map(|(_, names)| names).unwrap_or_default();
    if references.is_empty() {
        return (names, false);
    }
    let graph = crate::assembly::build_graph_for(design, root);
    let is_reference = |shape: ShapeId| references.contains(&shape);
    let told = crate::assembly::member_display_names(design, &graph);
    let inside = graph.parts.iter().zip(told);
    let inside = inside.filter(|(part, _)| is_reference(part.shape));
    names.extend(inside.map(|(_, name)| crate::part_plan::base_name(&name)));
    (
        names,
        graph.parts.iter().all(|part| is_reference(part.shape)),
    )
}
