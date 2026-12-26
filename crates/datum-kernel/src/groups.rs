//! Booleans whose operands have several solids: a `union`, a pattern, a line of text.
//!
//! The kernel crosses the arguments of a boolean with each other, but not the solids within one argument.
//! Where two of those overlap, it loses one of them, or the cut. So a solid that may overlap another one of its
//! operand is an argument of its own: in the boolean itself where the outcome is one body (a fuse) or none (the
//! tools of a cut), else in a fuse of its operand that comes first. (All in one boolean, the outline of the one
//! solid would stay as a line in the bore through the other.)
//!
//! Solids that only touch are welded by a fuse. In a cut and a common they stay the bodies they are.

use std::collections::BTreeMap;

use occt_bndbase::BndBox;
use occt_bop::{BooleanOperation, BuilderAlgo, Operation};
use occt_parallel::work;
use occt_topo::{Explorer, IndexedMapOfShape, Shape, ShapeEnum};

use crate::booleans::{boolean_of_groups, compound_of};
use crate::bounds::wide_box;
use crate::error::{fail, Answer};
use crate::volumes::volume_of;

/// The result of a boolean, and what became of the faces of its operands.
pub(crate) struct Made {
    shape: Shape,
    /// The fuses of solids that overlap within one operand. No solid is in two of them.
    welds: Vec<BooleanOperation>,
    /// The boolean itself. `None`: the result is the first operand, as it is.
    boolean: Option<BooleanOperation>,
}

impl Made {
    pub(crate) fn shape(&self) -> &Shape {
        &self.shape
    }

    /// What `part`, a face of an operand, became, when it was changed.
    pub(crate) fn modified(&self, part: &Shape) -> Vec<Shape> {
        let Some(boolean) = &self.boolean else {
            return Vec::new();
        };
        let mut welds = self.welds.iter().map(|weld| weld.modified(part));
        let Some(welded) = welds.find(|made| !made.is_empty()) else {
            return boolean.modified(part).to_vec();
        };
        let mut all = Vec::new();
        for image in welded {
            work::tick();
            match boolean.modified(image) {
                [] => all.push(image.clone()),
                made => all.extend_from_slice(made),
            }
        }
        all
    }
}

/// How deep (mm) two boxes have to lie in each other for their solids to overlap. (A box is larger than its
/// solid by the tolerance, 1e-7 mm.)
const DEEP: f64 = 1e-6;

/// How two solids of one operand stand to each other, by their boxes.
#[derive(Clone, Copy, PartialEq, PartialOrd)]
enum Meet {
    Apart,
    Touch,
    /// They may overlap.
    Deep,
}

/// The solids of `operand`, and how close any two of them come. Nothing for an operand of one solid, or one
/// that has something beside its solids.
fn solids_of(operand: &Shape) -> Answer<(Vec<Shape>, Meet)> {
    let none = (Vec::new(), Meet::Apart);
    let group = matches!(
        operand.shape_type(),
        ShapeEnum::Compound | ShapeEnum::CompSolid
    );
    if !group || Explorer::new(operand, ShapeEnum::Vertex, ShapeEnum::Solid).more() {
        return Ok(none);
    }
    let solids: Vec<Shape> = Explorer::find(operand, ShapeEnum::Solid).collect();
    if solids.len() < 2 {
        return Ok(none);
    }
    let boxes = solids.iter().map(wide_box).collect::<Answer<Vec<_>>>()?;
    let meet = closest(&boxes)?;
    Ok((solids, meet))
}

/// How close any two of these boxes come.
fn closest(boxes: &[BndBox]) -> Answer<Meet> {
    let mut sides = Vec::with_capacity(boxes.len());
    for b in boxes {
        work::tick();
        let (x0, y0, z0, x1, y1, z1) = b.get()?;
        sides.push([(x0, x1), (y0, y1), (z0, z1)]);
    }
    // Along x, so that each is held against those alone that begin before it ends.
    sides.sort_by(|a, b| a[0].0.total_cmp(&b[0].0));
    let mut meet = Meet::Apart;
    for (i, a) in sides.iter().enumerate() {
        work::tick();
        for b in sides[i + 1..].iter().take_while(|b| b[0].0 <= a[0].1) {
            work::tick();
            let depths = a.iter().zip(b).map(|(a, b)| a.1.min(b.1) - a.0.max(b.0));
            let depth = depths.fold(f64::INFINITY, f64::min);
            if depth > DEEP {
                return Ok(Meet::Deep);
            }
            if depth >= 0.0 {
                meet = Meet::Touch;
            }
        }
    }
    Ok(meet)
}

/// Whether the volume of `s` may count material twice, by the boxes of its solids.
pub(crate) fn may_overlap_itself(s: &Shape) -> Answer<bool> {
    Ok(!s.is_null() && solids_of(s)?.1 == Meet::Deep)
}

/// The boolean of the first operand with the others, of which there is at least one.
pub(crate) fn boolean_of_solids(kind: Operation, first: &Shape, others: &[Shape]) -> Answer<Made> {
    let mut welds = Vec::new();
    let (objects, tools) = match kind {
        Operation::Fuse => (
            one_by_one(std::slice::from_ref(first), Meet::Touch)?,
            one_by_one(others, Meet::Touch)?,
        ),
        Operation::Cut => (
            vec![welded(first, &mut welds)?],
            one_by_one(others, Meet::Deep)?,
        ),
        _ => {
            // (What a solid shares with the far side lies within the box of it.)
            let there = boxes_of(others)?;
            let here = boxes_of(std::slice::from_ref(first))?;
            let others = others
                .iter()
                .map(|other| welded(&near(other, &here)?, &mut welds));
            let tools = others.collect::<Answer<Vec<_>>>()?;
            (vec![welded(&near(first, &there)?, &mut welds)?], tools)
        }
    };
    let boolean = boolean_of_groups(kind, objects.clone(), tools.clone())?;
    if kind == Operation::Cut && !welds.is_empty() && misses(&objects, &tools, &boolean)? {
        // As a base of one solid it stays as it is. (Welded it has less volume than its solids together, as
        // if something had been cut away.)
        return Ok(Made {
            shape: first.clone(),
            welds: Vec::new(),
            boolean: None,
        });
    }
    Ok(Made {
        shape: boolean.shape().clone(),
        welds,
        boolean: Some(boolean),
    })
}

/// The boxes of the solids of `operands`, or of an operand that is no group of them.
fn boxes_of(operands: &[Shape]) -> Answer<Vec<BndBox>> {
    let mut boxes = Vec::new();
    for operand in operands {
        work::tick();
        let (solids, _) = solids_of(operand)?;
        let parts = if solids.is_empty() {
            std::slice::from_ref(operand)
        } else {
            &solids
        };
        for part in parts {
            work::tick();
            boxes.push(wide_box(part)?);
        }
    }
    Ok(boxes)
}

/// `operand` without those of its solids that reach none of the boxes `there`, where some of its solids may overlap: to weld
/// them would be the dearest part of a common that they have no part in. All of it where none reaches one.
fn near(operand: &Shape, there: &[BndBox]) -> Answer<Shape> {
    let (solids, meet) = solids_of(operand)?;
    if meet != Meet::Deep {
        return Ok(operand.clone());
    }
    let mut kept = Vec::new();
    for solid in &solids {
        work::tick();
        let own = wide_box(solid)?;
        if there.iter().any(|b| !own.is_out(b)) {
            kept.push(solid.clone());
        }
    }
    if kept.is_empty() || kept.len() == solids.len() {
        return Ok(operand.clone());
    }
    compound_of(kept)
}

/// `operands`, those whose solids come this close to each other solid by solid.
fn one_by_one(operands: &[Shape], close: Meet) -> Answer<Vec<Shape>> {
    let mut all = Vec::with_capacity(operands.len());
    for operand in operands {
        work::tick();
        let (solids, meet) = solids_of(operand)?;
        if !solids.is_empty() && meet >= close {
            all.extend(solids);
        } else {
            all.push(operand.clone());
        }
    }
    Ok(all)
}

/// A cut that takes away no more than this part of its base may have missed it.
const LITTLE: f64 = 1e-6;

/// A volume (mm³) that is none.
const NOTHING: f64 = 1e-6;

/// Whether the tools of a cut do not reach its objects.
fn misses(objects: &[Shape], tools: &[Shape], cut: &BooleanOperation) -> Answer<bool> {
    let before = objects.iter().map(volume_of).sum::<Answer<f64>>()?;
    if before - volume_of(cut.shape())? > LITTLE * before {
        return Ok(false);
    }
    let shared = boolean_of_groups(Operation::Common, objects.to_vec(), tools.to_vec())?;
    Ok(volume_of(shared.shape())? <= NOTHING)
}

/// `operand` with one body in the place of each heap of its solids that overlap. The fuses go to `welds`.
fn welded(operand: &Shape, welds: &mut Vec<BooleanOperation>) -> Answer<Shape> {
    let (all, meet) = solids_of(operand)?;
    if meet != Meet::Deep {
        return Ok(operand.clone());
    }
    let mut solids = IndexedMapOfShape::new();
    for solid in &all {
        work::tick();
        solids.add(solid);
    }
    let heaps = heaps(solids.keys())?;
    if heaps.len() == all.len() {
        return Ok(operand.clone());
    }
    let mut bodies = Vec::with_capacity(heaps.len());
    for heap in heaps {
        work::tick();
        let mut heap = heap.into_iter().map(|i| solids.keys()[i].clone());
        match (heap.next(), heap.collect::<Vec<_>>()) {
            (Some(one), others) if others.is_empty() => bodies.push(one),
            (one, others) => {
                let weld = boolean_of_groups(Operation::Fuse, one.into_iter().collect(), others)?;
                bodies.extend(Explorer::find(weld.shape(), ShapeEnum::Solid));
                welds.push(weld);
            }
        }
    }
    compound_of(bodies)
}

/// The places of `solids`, those that overlap together. Two overlap when a cell of the space that all of them
/// divide lies in both.
fn heaps(solids: &[Shape]) -> Answer<Vec<Vec<usize>>> {
    if solids.len() < 2 {
        return Ok((0..solids.len()).map(|i| vec![i]).collect());
    }
    let mut fuse = BuilderAlgo::new();
    fuse.set_arguments(solids.to_vec());
    fuse.set_non_destructive(true);
    fuse.build();
    if !fuse.is_done() {
        fail!("the solids of an operand could not be told apart");
    }
    fn root(heap: &[usize], mut at: usize) -> usize {
        while heap[at] != at {
            work::tick();
            at = heap[at];
        }
        at
    }
    // The heap of a solid is the first one in it.
    let mut heap: Vec<usize> = (0..solids.len()).collect();
    let mut cells = IndexedMapOfShape::new();
    let mut owner: Vec<usize> = Vec::new();
    for (i, solid) in solids.iter().enumerate() {
        work::tick();
        let made = fuse.modified(solid);
        let kept = std::slice::from_ref(solid);
        for cell in if made.is_empty() { kept } else { made } {
            work::tick();
            let at = cells.add(cell) - 1;
            if at == owner.len() {
                owner.push(i);
            }
            let (a, b) = (root(&heap, i), root(&heap, owner[at]));
            heap[a.max(b)] = a.min(b);
        }
    }
    let mut heaps: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for i in 0..solids.len() {
        work::tick();
        heaps.entry(root(&heap, i)).or_default().push(i);
    }
    Ok(heaps.into_values().collect())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::history::faces_of;
    use occt_brepadaptor::BRepAdaptorSurface;
    use occt_gp::{Trsf, Vec3};
    use occt_prim::api::MakeBox;
    use occt_topo::Face;

    fn cube(at: [f64; 3], size: [f64; 3]) -> Shape {
        let solid = MakeBox::new(size[0], size[1], size[2]).solid().unwrap();
        let mut to = Trsf::default();
        to.set_translation(&Vec3::new(at[0], at[1], at[2]));
        crate::transforms::transformed(&solid.into_shape(), &to).unwrap()
    }

    /// The plane of a side of a box: its axis, and where it lies there.
    fn side(face: &Shape) -> (usize, f64) {
        let surface = BRepAdaptorSurface::new(&Face::from_shape_unchecked(face.clone()), true);
        let plane = surface.unwrap().plane().unwrap();
        let (n, p) = (*plane.axis().direction(), *plane.location());
        let along = [n.x(), n.y(), n.z()].map(f64::abs);
        let axis = along.iter().position(|a| *a > 0.5).unwrap();
        (axis, [p.x(), p.y(), p.z()][axis])
    }

    /// Two boxes that run through each other, and a bar through both: every face of what comes out is a part of
    /// a face of an operand, lies in the plane of that one, and is told to be of it.
    #[test]
    fn every_face_of_a_welded_result_is_known_by_the_face_it_was() {
        let boxes = [cube([0.0; 3], [20.0; 3]), cube([10.0, 5.0, 5.0], [20.0; 3])];
        let both = compound_of(boxes).unwrap();
        let bar = cube([5.0, 6.0, -1.0], [30.0, 7.0, 31.0]);
        for kind in [Operation::Cut, Operation::Common, Operation::Fuse] {
            let made = boolean_of_solids(kind, &both, std::slice::from_ref(&bar)).unwrap();
            let result = faces_of(made.shape());
            let mut known = vec![false; result.extent()];
            for operand in [&both, &bar] {
                for face in faces_of(operand).iter() {
                    work::tick();
                    let mut images = made.modified(face);
                    images.push(face.clone());
                    for image in images {
                        work::tick();
                        if let Some(at) = result.find_index(&image).checked_sub(1) {
                            assert_eq!(side(&image), side(face), "{kind:?}");
                            known[at] = true;
                        }
                    }
                }
            }
            assert!(known.iter().all(|k| *k), "{kind:?}: {known:?}");
        }
    }

    /// Boxes in a row, each running into the next, and a bar through the first two: the others are not welded.
    #[test]
    fn a_common_leaves_out_the_solids_that_the_other_side_does_not_reach() {
        let row = (0..4).map(|i| cube([15.0 * f64::from(i), 0.0, 0.0], [20.0; 3]));
        let row = compound_of(row).unwrap();
        let solids: Vec<Shape> = Explorer::find(&row, ShapeEnum::Solid).collect();
        let bar = cube([-1.0, 5.0, 5.0], [26.0, 10.0, 10.0]);
        for (one, other) in [(&row, &bar), (&bar, &row)] {
            let others = std::slice::from_ref(other);
            let made = boolean_of_solids(Operation::Common, one, others).unwrap();
            assert!((volume_of(made.shape()).unwrap() - 2500.0).abs() < 1e-9);
            assert_eq!(Explorer::find(made.shape(), ShapeEnum::Solid).count(), 1);
            let [weld] = &made.welds[..] else {
                panic!("{} welds", made.welds.len())
            };
            let is_welded = |s: &Shape| {
                weld.arguments()
                    .iter()
                    .chain(weld.tools())
                    .any(|a| a.is_same(s))
            };
            assert_eq!(
                solids.iter().map(is_welded).collect::<Vec<_>>(),
                [true, true, false, false]
            );
        }
        let far = cube([0.0, 0.0, 50.0], [10.0; 3]);
        let nothing = boolean_of_solids(Operation::Common, &row, &[far]).unwrap();
        assert!(!Explorer::find(nothing.shape(), ShapeEnum::Solid).more());
    }

    #[test]
    fn boxes_are_told_apart() {
        let row = |step: f64| {
            let boxes = (0..5).map(|i| cube([step * f64::from(i), 0.0, 0.0], [1.0; 3]));
            solids_of(&compound_of(boxes).unwrap()).unwrap().1
        };
        assert!(row(1.1) == Meet::Apart);
        assert!(row(1.0) == Meet::Touch);
        assert!(row(0.9) == Meet::Deep);
        // Above each other, given from the top down.
        let stack = (0..3).map(|i| cube([0.0, 0.0, 2.0 - f64::from(i)], [1.0, 1.0, 1.5]));
        assert!(may_overlap_itself(&compound_of(stack).unwrap()).unwrap());
        assert!(!may_overlap_itself(&cube([0.0; 3], [1.0; 3])).unwrap());
    }
}
