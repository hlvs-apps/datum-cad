// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeUpgrade_RemoveLocations: moves the geometry instead of carrying locations.

use occt_shapeanalysis::prelude::*;

use crate::Result;

pub struct RemoveLocations {
    /// Shapes of this kind and below lose their locations; Shape stands for everything below a compound.
    level: ShapeEnum,
    shape: Shape,
    new_shapes: IndexedDataMapOfShape<Shape>,
}

impl Default for RemoveLocations {
    fn default() -> Self {
        RemoveLocations { level: ShapeEnum::Shape, shape: Shape::default(), new_shapes: IndexedDataMapOfShape::new() }
    }
}

fn moved_surface(f: &Face) -> Result<Option<Face>> {
    let (Some(_), l) = bt::surface(f) else { return Ok(None) };
    if l.is_identity() {
        return Ok(None);
    }
    Ok(Some(Builder.make_face(surface_of(f), bt::tolerance_face(f))))
}

/// The edge with its curve moved, unless `new` is there already, and with the curve on the face.
fn moved_edge(e: &Edge, new: Option<Edge>, f: &Face, new_face: &Face) -> Result<Edge> {
    let new = match new {
        Some(n) => n,
        None => {
            let mut n = Builder.make_edge_empty();
            let (c, first, last) = bt::curve_transformed(e)?;
            if c.is_some() {
                Builder.update_edge_curve(&n, c, &Location::default(), bt::tolerance_edge(e))?;
                Builder.range(&n, first, last, false)?;
            }
            n.set_orientation(e.orientation());
            if bt::degenerated(e) {
                Builder.degenerated(&n, true)?;
            }
            n
        }
    };
    if f.is_null() || matches!(surface_of(f).as_deref(), None | Some(Surface::Plane(_))) {
        return Ok(new);
    }
    let (c, mut first, mut last) = pcurve(e, f);
    let mut other = None;
    if !bt::is_closed_on_face(e, f) {
        Builder.update_edge_pcurve_face(&new, c.clone(), new_face, 0.)?;
    } else if !bt::is_closed_on_face(&new, new_face) {
        (other, first, last) = pcurve(&as_e(&e.as_shape().reversed()), f);
        let mut o = new.orientation();
        if f.orientation() == Orientation::Reversed {
            o = if o == Orientation::Forward { Orientation::Reversed } else { Orientation::Forward };
        }
        let (a, b) = if o == Orientation::Forward { (c.clone(), other.clone()) } else { (other.clone(), c.clone()) };
        Builder.update_edge_pcurves_face(&new, a, b, new_face, 0.)?;
    }
    if c.is_some() || other.is_some() {
        Builder.range_face(&new, new_face, first, last)?;
    }
    Ok(new)
}

impl RemoveLocations {
    pub fn new() -> Self {
        Self::default()
    }

    /// SetRemoveLevel: no deeper than the faces.
    pub fn set_remove_level(&mut self, level: ShapeEnum) {
        self.level = if level as i32 > ShapeEnum::Face as i32 { ShapeEnum::Face } else { level };
    }

    /// Remove: true when something changed.
    pub fn remove(&mut self, s: &Shape) -> Result<bool> {
        let (done, new) = self.new_shape(s, &Shape::default(), self.is_below(s.shape_type()))?;
        self.shape = new;
        Ok(done)
    }

    /// GetModifiedShapesMap: the shapes that were made anew, by what they were made of.
    pub fn modified_shapes(&self) -> &IndexedDataMapOfShape<Shape> {
        &self.new_shapes
    }

    pub fn result(&self) -> &Shape {
        &self.shape
    }

    /// ModifiedShape: the new shape for one that was in the input, or the shape itself.
    pub fn modified_shape(&self, init: &Shape) -> Shape {
        self.new_shapes.seek(init).unwrap_or(init).clone()
    }

    fn is_below(&self, t: ShapeEnum) -> bool {
        (t != ShapeEnum::Compound && self.level == ShapeEnum::Shape) || self.level as i32 <= t as i32
    }

    /// MakeNewShape: `ancestor` is the face round an edge, or a null shape.
    fn new_shape(&mut self, s: &Shape, ancestor: &Shape, remove: bool) -> Result<(bool, Shape)> {
        let kind = s.shape_type();
        let has_location = !s.location().is_identity();
        let mut shape = s.clone();
        if !remove && has_location {
            shape.set_location(Location::default());
        }
        let bound = self.new_shapes.seek(&shape).cloned();
        let is_bound = bound.is_some();
        let mut new = Shape::default();
        if let Some(b) = bound {
            new = b;
            new.set_orientation(s.orientation());
            if !remove && has_location {
                new.set_location(s.location().clone());
            }
            if kind != ShapeEnum::Edge {
                return Ok((true, new));
            }
        }
        let remove_here = remove || self.is_below(kind);
        let ancestor = if kind == ShapeEnum::Face { shape.clone() } else { ancestor.clone() };
        let mut rebuilt = false;
        if remove_here {
            match kind {
                ShapeEnum::Face => {
                    if let Some(f) = moved_surface(&as_f(&shape))? {
                        new = f.as_shape().clone();
                        self.new_shapes.add(&shape, new.clone());
                        rebuilt = true;
                    }
                }
                ShapeEnum::Edge => {
                    let f = if ancestor.is_null() { Face::default() } else { as_f(&ancestor) };
                    let new_face = self.new_shapes.seek(&f).map_or_else(|| f.clone(), as_f);
                    rebuilt = !is_bound;
                    new = moved_edge(&as_e(&shape), is_bound.then(|| as_e(&new)), &f, &new_face)?.as_shape().clone();
                }
                ShapeEnum::Vertex if !shape.location().is_identity() => {
                    let v = as_v(&shape);
                    new = Builder.make_vertex(&point_of(&v)?, tol_of(&v)?).as_shape().clone();
                    new.set_orientation(shape.orientation());
                    rebuilt = true;
                }
                _ => {}
            }
        }
        let mut done = rebuilt;
        if !is_bound {
            if !rebuilt {
                new = s.empty_copied();
                new.set_closed(s.closed());
            }
            let old = s.location().clone();
            if has_location {
                new.set_location(Location::default());
            }
            new.set_orientation(Orientation::Forward);
            for sub in TIter::new(&shape, false, remove_here) {
                let (d, n) = self.new_shape(&sub, &ancestor, remove_here)?;
                done |= d;
                Builder.add(&new, &n)?;
            }
            if done {
                new.set_orientation(s.orientation());
            } else {
                new = shape.clone();
            }
            bind(&mut self.new_shapes, &shape, new.clone());
            if !remove && has_location {
                new.set_location(old);
            }
        }
        Ok((done || is_bound, new))
    }
}
