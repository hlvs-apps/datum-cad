// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeFix_FixSmallSolid: removes small solids, or gives them to the neighbour with which they share most.
//!
//! Where the C++ walks through a map in the order of addresses, the order here is that of insertion.

use occt_shapeanalysis::prelude::*;

use crate::{Error, Result};

#[derive(Clone)]
pub struct ShapeFixFixSmallSolid {
    pub messages: Option<HMessages>,
    fix_mode: i32,
    volume_threshold: f64,
    width_factor_threshold: f64,
}

impl Default for ShapeFixFixSmallSolid {
    fn default() -> Self {
        ShapeFixFixSmallSolid { messages: None, fix_mode: 0, volume_threshold: INFINITE, width_factor_threshold: INFINITE }
    }
}

type FaceShells = IndexedDataMapOfShape<Shape>;

fn is_valid_input(s: &Shape) -> bool {
    !s.is_null() && matches!(s.shape_type(), ShapeEnum::Compound | ShapeEnum::CompSolid | ShapeEnum::Solid)
}
fn shape_area(s: &Shape) -> Result<f64> {
    Ok(occt_gprop::surface_properties(s, false)?.mass())
}
fn shape_volume(s: &Shape) -> Result<f64> {
    Ok(occt_gprop::volume_properties(s, false, false)?.mass())
}

/// MapFacesToShells: the shell of each face that bounds only one of the solids.
fn map_faces_to_shells(solid: &Shape, map: &mut FaceShells) {
    for shell in TIter::new(solid, true, true).filter(|s| s.shape_type() == ShapeEnum::Shell) {
        for face in TIter::new(&shell, true, true).filter(|f| f.shape_type() == ShapeEnum::Face) {
            if map.contains(&face) {
                unbind(map, &face);
            } else {
                map.add(&face, shell.clone());
            }
        }
    }
}

/// FindMostSharedShell: the shell of a large solid that has the largest common area with the solid, the shell of the
/// solid there, and its other shells.
fn find_most_shared_shell(solid: &Shape, map: &FaceShells) -> Result<Option<(Shape, Shape, Vec<Shape>)>> {
    let mut areas: IndexedDataMapOfShape<f64> = IndexedDataMapOfShape::new();
    let mut max_area = 0.;
    let mut most_shared: Option<Shape> = None;
    let children: Vec<Shape> = TIter::new(solid, true, true).collect();
    let mut others: Vec<Shape> = Vec::new();
    for shell in children.iter().filter(|s| s.shape_type() == ShapeEnum::Shell) {
        others.push(shell.clone());
        for face in TIter::new(shell, true, true).filter(|f| f.shape_type() == ShapeEnum::Face) {
            let Some(outer) = map.seek(&face) else { continue };
            let i = areas.add(outer, 0.);
            let sum = areas.change_from_index(i);
            *sum += shape_area(&face)?;
            if max_area < *sum {
                max_area = *sum;
                most_shared = Some(outer.clone());
            }
        }
    }
    let Some(outer) = most_shared else { return Ok(None) };
    // The C++ keeps a pointer into its iterator, which stands at the last child of the solid by now.
    let own = children.last().cloned().ok_or(Error::NullObject("ShapeFix_FixSmallSolid: solid without shells"))?;
    let at = others
        .iter()
        .position(|s| s.is_same(&own))
        .ok_or(Error::NullObject("ShapeFix_FixSmallSolid: the last child of the solid is no shell"))?;
    others.remove(at);
    Ok(Some((outer, own, others)))
}

/// MergeShells: the shell without the common faces and with the other faces of the shells merged into it.
fn merge_shells(base: &Shape, to_merge: &[Shape], map: &FaceShells, new_faces: &mut FaceShells) -> Result<Option<Shape>> {
    let b = Builder;
    let new_shell = base.empty_copied();
    let mut remove = MapOfShape::new();
    let mut free = IndexedMapOfShape::new();
    for shell in to_merge {
        for face in TIter::new(shell, true, true) {
            if face.shape_type() != ShapeEnum::Face {
                b.add(&new_shell, &face)?;
                continue;
            }
            match map.seek(&face) {
                Some(outer) if outer.is_same(base) => {
                    remove.add(&face);
                }
                Some(_) => b.add(&new_shell, &face)?,
                None => {
                    if !free.remove_key(&face) {
                        free.add(&face);
                    }
                }
            }
        }
    }
    for face in free.iter() {
        b.add(&new_shell, face)?;
        bind(new_faces, face, new_shell.clone());
    }
    for face in TIter::new(base, true, true) {
        if !remove.contains(&face) {
            b.add(&new_shell, &face)?;
        }
    }
    Ok((new_shell.nb_children() != 0).then_some(new_shell))
}

impl ShapeFixFixSmallSolid {
    pub fn new() -> Self {
        Self::default()
    }
    /// SetFixMode: 0 looks at both thresholds, 1 at the width factor, 2 at the volume.
    pub fn set_fix_mode(&mut self, mode: i32) {
        self.fix_mode = if (0..=2).contains(&mode) { mode } else { 0 };
    }
    /// SetVolumeThreshold: a negative value sets it off.
    pub fn set_volume_threshold(&mut self, v: f64) {
        self.volume_threshold = if v >= 0. { v } else { INFINITE };
    }
    /// SetWidthFactorThreshold: a negative value sets it off.
    pub fn set_width_factor_threshold(&mut self, v: f64) {
        self.width_factor_threshold = if v >= 0. { v } else { INFINITE };
    }

    fn uses_width(&self) -> bool {
        self.fix_mode == 0 || self.fix_mode == 1
    }
    fn uses_volume(&self) -> bool {
        self.fix_mode == 0 || self.fix_mode == 2
    }
    fn is_thresholds_set(&self) -> bool {
        (self.uses_volume() && self.volume_threshold < INFINITE) || (self.uses_width() && self.width_factor_threshold < INFINITE)
    }
    fn is_small(&self, solid: &Shape) -> Result<bool> {
        let volume = shape_volume(solid)?;
        if self.uses_volume() && volume > self.volume_threshold {
            return Ok(false);
        }
        if self.uses_width() && self.width_factor_threshold < INFINITE && volume > self.width_factor_threshold * shape_area(solid)? * 0.5 {
            return Ok(false);
        }
        Ok(true)
    }

    fn warn(&self, s: &Shape, message: &'static str) {
        if let Some(m) = &self.messages {
            m.send(s, message);
        }
    }

    /// Remove: the shape without its small solids.
    pub fn remove(&self, shape: &Shape, context: &HReShape) -> Result<Shape> {
        if !self.is_thresholds_set() || !is_valid_input(shape) {
            return Ok(shape.clone());
        }
        for solid in Explorer::find(shape, ShapeEnum::Solid) {
            if self.is_small(&solid)? {
                context.remove(&solid);
                self.warn(&solid, "ShapeFix.FixSmallSolid.MSG0");
            }
        }
        Ok(context.apply(shape))
    }

    /// Merge: the shape with its small solids merged into those they share faces with.
    pub fn merge(&self, shape: &Shape, context: &HReShape) -> Result<Shape> {
        if !self.is_thresholds_set() || !is_valid_input(shape) {
            return Ok(shape.clone());
        }
        let mut small: Vec<Shape> = Vec::new();
        let mut face_shells = FaceShells::new();
        for solid in Explorer::find(shape, ShapeEnum::Solid) {
            if self.is_small(&solid)? {
                small.push(solid);
            } else {
                map_faces_to_shells(&solid, &mut face_shells);
            }
        }
        // In turns: what was merged is a neighbour for the next ones.
        while !small.is_empty() {
            occt_parallel::tick();
            let mut to_merge: IndexedDataMapOfShape<Vec<Shape>> = IndexedDataMapOfShape::new();
            let mut to_add: IndexedDataMapOfShape<Vec<Shape>> = IndexedDataMapOfShape::new();
            let mut left = Vec::new();
            for solid in small {
                match find_most_shared_shell(&solid, &face_shells)? {
                    Some((outer, own, others)) => {
                        bound_list(&mut to_merge, &outer).push(own);
                        if !others.is_empty() {
                            bound_list(&mut to_add, &outer).extend(others);
                        }
                        context.remove(&solid);
                        self.warn(&solid, "ShapeFix.FixSmallSolid.MSG1");
                    }
                    None => left.push(solid),
                }
            }
            small = left;
            if to_merge.is_empty() {
                break;
            }
            let mut new_faces = FaceShells::new();
            for (base, shells) in to_merge.iter() {
                let mut new_shell = merge_shells(base, shells, &face_shells, &mut new_faces)?;
                if let Some(others) = to_add.seek(base) {
                    let comp = Builder.make_compound();
                    for s in new_shell.iter().chain(others) {
                        Builder.add(&comp, s)?;
                    }
                    new_shell = Some(comp.as_shape().clone());
                }
                context.replace(base, &new_shell.unwrap_or_default());
            }
            face_shells = new_faces;
        }
        Ok(context.apply(shape))
    }
}
