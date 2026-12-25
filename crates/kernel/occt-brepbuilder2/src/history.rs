// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepTools_History (TKBRep/BRepTools/BRepTools_History.cxx): which vertices, edges, faces and solids of a body
//! were modified, removed, or generated something. Keyed by IsSame; iterates in the order of insertion.

use occt_topo::top_exp::map_shapes_all;
use occt_topo::{IndexedDataMapOfShape, IndexedMapOfShape, MapOfShape, Shape, ShapeEnum};

/// BRepTools_History::TRelationType.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum RelationType {
    Removed,
    Generated,
    Modified,
}

type Lists = IndexedDataMapOfShape<Vec<Shape>>;

#[derive(Clone, Default)]
pub struct History {
    generated: Lists,
    modified: Lists,
    removed: MapOfShape,
}

impl std::fmt::Debug for History {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "History({} modified, {} generated, {} removed)", self.nb_modified(), self.nb_generated(), self.nb_removed())
    }
}

fn bound<'a>(m: &'a mut Lists, k: &Shape) -> &'a mut Vec<Shape> {
    if !m.contains(k) {
        m.add(k, Vec::new());
    }
    let i = m.find_index(k);
    m.change_from_index(i)
}

/// NCollection_List::Remove(object): takes out the first one that is equal.
fn remove_first(l: &mut Vec<Shape>, s: &Shape) {
    if let Some(i) = l.iter().position(|x| x.is_equal(s)) {
        l.remove(i);
    }
}

fn unbind(m: &mut Lists, k: &Shape) {
    let i = m.find_index(k);
    if i > 0 {
        m.remove_from_index(i);
    }
}

impl History {
    pub fn new() -> Self {
        Self::default()
    }

    /// BRepTools_History(theArguments, theAlgo): what an algorithm says of every shape of its arguments: the modified ones,
    /// the generated ones and whether it is deleted.
    pub fn from_algorithm<'a>(arguments: &[Shape], said: impl Fn(&Shape) -> (&'a [Shape], &'a [Shape], bool)) -> Self {
        let mut all = IndexedMapOfShape::new();
        arguments.iter().filter(|s| !s.is_null()).for_each(|s| map_shapes_all(s, &mut all, true, true));
        let mut h = Self::new();
        for s in all.iter().filter(|s| Self::is_supported_type(s)) {
            let (modified, generated, deleted) = said(s);
            if deleted {
                h.remove(s);
            }
            modified.iter().for_each(|m| h.add_modified(s, m));
            generated.iter().for_each(|g| h.add_generated(s, g));
        }
        h
    }

    /// IsSupportedType: a vertex, an edge, a face or a solid.
    pub fn is_supported_type(shape: &Shape) -> bool {
        matches!(shape.shape_type(), ShapeEnum::Vertex | ShapeEnum::Edge | ShapeEnum::Face | ShapeEnum::Solid)
    }

    pub fn clear(&mut self) {
        self.modified.clear();
        self.generated.clear();
        self.removed.clear();
    }

    pub fn add_generated(&mut self, initial: &Shape, generated: &Shape) {
        if self.prepare_generated(initial, generated) {
            bound(&mut self.generated, initial).push(generated.clone());
        }
    }

    pub fn add_modified(&mut self, initial: &Shape, modified: &Shape) {
        if self.prepare_modified(initial, modified) {
            bound(&mut self.modified, initial).push(modified.clone());
        }
    }

    pub fn remove(&mut self, removed: &Shape) {
        if Self::is_supported_type(removed) {
            unbind(&mut self.modified, removed);
            self.removed.add(removed);
        }
    }

    pub fn replace_generated(&mut self, initial: &Shape, generated: &Shape) {
        if self.prepare_generated(initial, generated) {
            *bound(&mut self.generated, initial) = vec![generated.clone()];
        }
    }

    pub fn replace_modified(&mut self, initial: &Shape, modified: &Shape) {
        if self.prepare_modified(initial, modified) {
            *bound(&mut self.modified, initial) = vec![modified.clone()];
        }
    }

    pub fn generated(&self, initial: &Shape) -> &[Shape] {
        if !(initial.is_null() || Self::is_supported_type(initial)) {
            return &[];
        }
        self.generated.seek(initial).map_or(&[], Vec::as_slice)
    }

    pub fn modified(&self, initial: &Shape) -> &[Shape] {
        if !Self::is_supported_type(initial) {
            return &[];
        }
        self.modified.seek(initial).map_or(&[], Vec::as_slice)
    }

    pub fn is_removed(&self, initial: &Shape) -> bool {
        Self::is_supported_type(initial) && self.removed.contains(initial)
    }

    pub fn has_generated(&self) -> bool {
        !self.generated.is_empty()
    }

    pub fn has_modified(&self) -> bool {
        !self.modified.is_empty()
    }

    pub fn has_removed(&self) -> bool {
        !self.removed.is_empty()
    }

    pub fn nb_removed(&self) -> usize {
        self.removed.extent()
    }

    pub fn nb_modified(&self) -> usize {
        self.modified.extent()
    }

    pub fn nb_generated(&self) -> usize {
        self.generated.extent()
    }

    /// Merge: what the step after this one (`h23`) did, seen from the shapes this history starts from.
    pub fn merge(&mut self, h23: &History) {
        if !(h23.has_modified() || h23.has_generated() || h23.has_removed()) {
            return;
        }
        let mut r_propagated = MapOfShape::new();
        let mut mg_propagated = MapOfShape::new();
        for ai in 0..2 {
            let n = if ai == 0 { self.generated.extent() } else { self.modified.extent() };
            for i in 1..=n {
                let map = if ai == 0 { &mut self.generated } else { &mut self.modified };
                let s1 = map.find_key(i).clone();
                let l12 = map.change_from_index(i);
                let mut additions = [MapOfShape::new(), MapOfShape::new()];
                let mut kept = Vec::with_capacity(l12.len());
                for s2 in l12.drain(..) {
                    if h23.is_removed(&s2) {
                        r_propagated.add(&s2);
                        continue;
                    }
                    if let Some(g) = h23.generated.seek(&s2) {
                        g.iter().for_each(|s| {
                            additions[0].add(s);
                        });
                        mg_propagated.add(&s2);
                    }
                    if let Some(m) = h23.modified.seek(&s2) {
                        m.iter().for_each(|s| {
                            additions[ai].add(s);
                        });
                        mg_propagated.add(&s2);
                    } else {
                        kept.push(s2);
                    }
                }
                kept.extend(additions[ai].iter().cloned());
                *l12 = kept;
                if ai != 0 && !additions[0].is_empty() {
                    bound(&mut self.generated, &s1).extend(additions[0].iter().cloned());
                }
            }
        }
        for ai in 0..2 {
            let (from, to) = if ai == 0 { (&h23.generated, &mut self.generated) } else { (&h23.modified, &mut self.modified) };
            for (s2, l) in from.iter() {
                if !mg_propagated.contains(s2) {
                    bound(to, s2).extend(l.iter().cloned());
                    self.removed.remove(s2);
                }
            }
        }
        for ai in 0..2 {
            let map = if ai == 0 { &mut self.generated } else { &mut self.modified };
            let empty: Vec<Shape> = map.iter().filter(|(_, l)| l.is_empty()).map(|(s, _)| s.clone()).collect();
            for s1 in empty {
                self.removed.add(&s1);
                unbind(map, &s1);
            }
        }
        for s2 in h23.removed.iter() {
            if !r_propagated.contains(s2) && !self.modified.contains(s2) && !self.generated.contains(s2) {
                self.removed.add(s2);
            }
        }
    }

    fn prepare_generated(&mut self, initial: &Shape, generated: &Shape) -> bool {
        if !(initial.is_null() || Self::is_supported_type(initial)) {
            return false;
        }
        if let Some(l) = self.modified.change_seek(initial) {
            remove_first(l, generated);
        }
        true
    }

    fn prepare_modified(&mut self, initial: &Shape, modified: &Shape) -> bool {
        if !Self::is_supported_type(initial) {
            return false;
        }
        self.removed.remove(initial);
        if let Some(l) = self.generated.change_seek(initial) {
            remove_first(l, modified);
        }
        true
    }
}
