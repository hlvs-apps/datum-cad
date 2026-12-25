//! What of a design is not made: `reference(…)` geometry, and imports in a design with printed screws or
//! mechanism joints. The one answer for a `volume`, `mass` or `weight` obligation, for the mass that `optimize`
//! looks for and for what is printed.

use std::collections::{BTreeMap, BTreeSet};

use crate::assembly::Transform;
use crate::geom::MemberTransforms;
use crate::geom_stub::{rotate_shape, translate_shape};
use crate::ir::{Design, Shape, ShapeId, ShapeKind};
use crate::span::Span;
use crate::units::Quantity;

/// The leaf members of the emitted `roots` that are `reference(…)` geometry (in a design with printed
/// screws or mechanism joints imports too) in all of them: they are not made.
pub(crate) fn not_made(design: &Design, roots: impl Iterator<Item = ShapeId>) -> BTreeSet<ShapeId> {
    if design.references.is_empty() && design.imported_assets.is_empty() {
        return Default::default();
    }
    crate::part_plan::reference_only(design, roots, |shape| design.is_environment(shape))
}

/// The design in which every group that the `parts` move, mirror or copy as a whole (`move(union(part,
/// field), …)`) is without its geometry that is not made, and the names of that. (Such a group is one member,
/// so `not_made` cannot name what is in it.) A body that something is made with stays what it was, also where it
/// is such a group: a hole for a field is made. `None` where there is none.
pub fn groups_as_made(design: &Design, parts: &[ShapeId]) -> Option<(Design, BTreeSet<String>)> {
    if design.references.is_empty() && design.imported_assets.is_empty() {
        return None;
    }
    // The unions that hold geometry that is not made, and what they hold else.
    let mut without: BTreeMap<ShapeId, Vec<ShapeId>> = BTreeMap::new();
    let mut names = BTreeSet::new();
    let mut open: Vec<(ShapeId, bool)> = parts.iter().map(|&part| (part, false)).collect();
    let mut seen = BTreeSet::new();
    while let Some((id, below)) = open.pop() {
        let Some(shape) = design.shapes.get(id.0) else {
            continue;
        };
        if !seen.insert((id, below)) || design.is_environment(id) {
            continue;
        }
        let is_union = matches!(shape.kind, ShapeKind::Union);
        if is_union && below {
            let told = design.union_member_names(id).unwrap_or_default();
            let mut made = Vec::new();
            for (i, &input) in shape.inputs.iter().enumerate() {
                if design.is_environment(input) {
                    let name = told.get(i).cloned().flatten();
                    names.insert(name.unwrap_or_else(|| "reference".to_string()));
                } else {
                    made.push(input);
                }
            }
            if made.len() < shape.inputs.len() {
                without.insert(id, made);
            }
        }
        let inputs = shape.grouped().iter();
        open.extend(inputs.map(|&input| (input, below || !is_union)));
    }
    if without.is_empty() {
        return None;
    }
    let mut made = design.clone();
    copy_operands(design, &mut made, |id| without.contains_key(&id));
    for (id, inputs) in without {
        if let Some(group) = made.shapes.get_mut(id.0) {
            group.inputs = inputs;
        }
    }
    Some((made, names))
}

/// Give every body of `made` that is made from a group which holds one that `changes` a copy of that group, as
/// the `design` has it.
fn copy_operands(design: &Design, made: &mut Design, changes: impl Fn(ShapeId) -> bool) {
    // (The inputs of a shape come before it.)
    let mut holds: BTreeSet<ShapeId> = BTreeSet::new();
    for shape in &design.shapes {
        if changes(shape.id) || shape.grouped().iter().any(|input| holds.contains(input)) {
            holds.insert(shape.id);
        }
    }
    let mut needed: BTreeSet<ShapeId> = BTreeSet::new();
    for shape in design.shapes.iter().rev() {
        if shape.grouped().is_empty() || needed.contains(&shape.id) {
            needed.extend(shape.inputs.iter().filter(|input| holds.contains(input)));
        }
    }
    if needed.is_empty() {
        return;
    }
    let connected = MemberTransforms::new(design, None, false);
    // (A copy that nobody uses is not the assembly.)
    made.scope_root = crate::history::assembly_root(design);
    // Each copy, and as a member of a `union` or `fuse`, where a connector may put the group somewhere else.
    let mut copies: BTreeMap<ShapeId, [ShapeId; 2]> = BTreeMap::new();
    let copied = |shape: &mut Shape, copies: &BTreeMap<ShapeId, [ShapeId; 2]>| {
        let member = matches!(shape.kind, ShapeKind::Union | ShapeKind::Fuse);
        for input in &mut shape.inputs {
            if let Some(copy) = copies.get(input) {
                *input = copy[usize::from(member)];
            }
        }
    };
    for &id in &needed {
        let Some(mut copy) = design.shapes.get(id.0).cloned() else {
            continue;
        };
        copied(&mut copy, &copies);
        let span = copy.span;
        let copy = made.add_shape(copy.kind, span, copy.inputs);
        copies.insert(id, [copy, placed(made, copy, connected.get(id), span)]);
    }
    for shape in made.shapes.iter_mut().take(design.shapes.len()) {
        if shape.grouped().is_empty() {
            copied(shape, &copies);
        }
    }
}

/// The `shape` at this place: turned about the origin, then moved.
fn placed(design: &mut Design, shape: ShapeId, at: Transform, span: Span) -> ShapeId {
    if at == Transform::IDENTITY {
        return shape;
    }
    // (What is no rotation the lowering refuses.)
    let ([x, y, z], angle) = at.axis_angle().unwrap_or(([0.0, 0.0, 1.0], f64::NAN));
    let [x, y, z] = [x, y, z].map(Quantity::ratio);
    let turned = rotate_shape(design, shape, x, y, z, Quantity::rad(angle), span);
    let [dx, dy, dz] = at.trans.map(Quantity::mm);
    translate_shape(design, turned, dx, dy, dz, span)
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

#[cfg(test)]
mod tests {
    use super::*;

    // Value: protects=the design without its reference geometry has the assembly of the design, so connectors put
    // everything in the same place; fails_when=a copy of a group that a connector moves is the last shape that nothing
    // uses, and counts as the assembly; why_new=the command line tests see it only where a `fuse` has a member of the
    // assembly in it; seam=copy_operands; no_claim=-
    #[test]
    fn the_design_as_made_has_the_same_assembly() {
        let source = "struct Seat { d: Length }
            fn main() {
                process fdm;
                let base = box(10mm, 10mm, 10mm);
                let field = reference(move(box(10mm, 10mm, 10mm), 0mm, 20mm, 0mm));
                let part = move(union(box(10mm, 10mm, 10mm), field), 0mm, 0mm, 40mm);
                let jig = cut(box(20mm, 40mm, 60mm), part);
                glue(provide(base.top, Seat { d: 1mm }, move(cylinder(1mm, 1mm, datum_z()), 5mm, 5mm, 10mm)),
                    provide(part.foot, Seat { d: 1mm }, move(cylinder(1mm, 1mm, datum_z()), 5mm, 5mm, 40mm)));
                emit assembly(base, part, jig);
            }";
        let result = crate::pipeline::compile(source);
        assert!(result.accepted(), "{:?}", result.diagnostics);
        let design = result.design.unwrap();
        let root = crate::history::assembly_root(&design);
        let (made, names) = groups_as_made(&design, &[root.unwrap()]).unwrap();
        assert_eq!(crate::history::assembly_root(&made), root);
        assert_eq!(names.into_iter().collect::<Vec<_>>(), ["field"]);
        // The hole is cut with all of the group, as it was built.
        let jig = made
            .shapes
            .iter()
            .find(|s| matches!(s.kind, ShapeKind::Cut));
        let tool = &made.shapes[jig.unwrap().inputs[1].0];
        assert_eq!(made.shapes[tool.inputs[0].0].inputs.len(), 2);
    }
}
