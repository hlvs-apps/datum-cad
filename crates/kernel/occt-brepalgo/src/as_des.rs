// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepAlgo_AsDes.{hxx,cxx}`: which shapes lie in which, in both directions.
//!
//! C++ shares an AsDes through a handle: the intersection writes into the one the offset algorithm reads. `HAsDes` is
//! that handle. All methods take `&self`; lists come back as copies, so no borrow outlives a call.

use std::cell::RefCell;
use std::collections::HashSet;
use std::rc::Rc;

use occt_bop::OrientedShapeKey;
use occt_topo::{DataMapOfShape, Shape};

use crate::error::{Error, Result};

/// occ::handle<BRepAlgo_AsDes>
pub type HAsDes = Rc<AsDes>;

/// `BRepAlgo_AsDes`: stores descendants and ascendants of shapes.
#[derive(Clone, Default)]
pub struct AsDes {
    up: RefCell<DataMapOfShape<Vec<Shape>>>,
    down: RefCell<DataMapOfShape<Vec<Shape>>>,
}

/// ReplaceInList
fn replace_in_list(old_s: &Shape, new_s: &Shape, l: &mut Vec<Shape>) {
    // The set tells orientations apart: NCollection_Map<TopoDS_Shape> with the default hasher.
    let mut ms: HashSet<OrientedShapeKey> = l.iter().cloned().map(OrientedShapeKey).collect();
    let mut i = 0;
    while i < l.len() {
        occt_parallel::tick();
        if l[i].is_same(old_s) {
            let new = new_s.oriented(l[i].orientation());
            if ms.insert(OrientedShapeKey(new.clone())) {
                l[i] = new;
                i += 1;
            } else {
                l.remove(i);
            }
        } else {
            i += 1;
        }
    }
}

/// RemoveInList
fn remove_in_list(s: &Shape, l: &mut Vec<Shape>) {
    if let Some(i) = l.iter().position(|x| x.is_same(s)) {
        l.remove(i);
    }
}

impl AsDes {
    /// A new handle (`new BRepAlgo_AsDes()`).
    pub fn new() -> HAsDes {
        Rc::new(Self::default())
    }

    pub fn clear(&self) {
        self.up.borrow_mut().clear();
        self.down.borrow_mut().clear();
    }

    /// Stores `ss` as a future subshape of `s`.
    pub fn add(&self, s: &Shape, ss: &Shape) {
        self.down.borrow_mut().bound_or_default(s).push(ss.clone());
        self.up.borrow_mut().bound_or_default(ss).push(s.clone());
    }

    /// Stores all of `ss` as future subshapes of `s`.
    pub fn add_list(&self, s: &Shape, ss: &[Shape]) {
        for x in ss {
            self.add(s, x);
        }
    }

    pub fn has_ascendant(&self, s: &Shape) -> bool {
        self.up.borrow().is_bound(s)
    }

    pub fn has_descendant(&self, s: &Shape) -> bool {
        self.down.borrow().is_bound(s)
    }

    /// The shapes that contain `s`, empty when there are none.
    pub fn ascendant(&self, s: &Shape) -> Vec<Shape> {
        self.up.borrow().seek(s).cloned().unwrap_or_default()
    }

    /// The future subshapes of `s`, empty when there are none.
    pub fn descendant(&self, s: &Shape) -> Vec<Shape> {
        self.down.borrow().seek(s).cloned().unwrap_or_default()
    }

    /// ChangeDescendant: C++ hands out the list to be changed in place. Here the caller takes it with `descendant`,
    /// changes it and gives it back. Nothing happens when `s` has no descendants.
    pub fn set_descendant(&self, s: &Shape, l: Vec<Shape>) {
        if let Some(old) = self.down.borrow_mut().change_seek(s) {
            *old = l;
        }
    }

    /// Replaces `old_s` by `new_s`. `old_s` disappears.
    pub fn replace(&self, old_s: &Shape, new_s: &Shape) {
        for i in 0..2 {
            let (map, other) = if i == 0 { (&self.up, &self.down) } else { (&self.down, &self.up) };
            let Some(mut ls_old) = map.borrow().seek(old_s).cloned() else {
                continue;
            };
            // BackReplace
            {
                let mut other = other.borrow_mut();
                for s in &ls_old {
                    if let Some(l) = other.change_seek(s) {
                        replace_in_list(old_s, new_s, l);
                    }
                }
            }
            let mut map = map.borrow_mut();
            let mut ms = HashSet::new();
            match map.change_seek(new_s) {
                None => {
                    ls_old.retain(|s| ms.insert(OrientedShapeKey(s.clone())));
                    map.bind(new_s, ls_old);
                }
                Some(ls_new) => {
                    ms.extend(ls_new.iter().cloned().map(OrientedShapeKey));
                    ls_new.extend(ls_old.into_iter().filter(|s| ms.insert(OrientedShapeKey(s.clone()))));
                }
            }
            map.unbind(old_s);
        }
    }

    /// Removes `ss`, which must have ascendants and no descendants.
    pub fn remove(&self, ss: &Shape) -> Result<()> {
        if self.down.borrow().is_bound(ss) {
            return Err(Error::Construction("BRepAlgo_AsDes::Remove"));
        }
        let Some(ascendants) = self.up.borrow().seek(ss).cloned() else {
            return Err(Error::Construction("BRepAlgo_AsDes::Remove"));
        };
        for s in &ascendants {
            remove_in_list(ss, self.down.borrow_mut().change_find(s)?);
        }
        self.up.borrow_mut().unbind(ss);
        Ok(())
    }

    /// Puts the common descendants of `s1` and `s2` into `lc`, which is emptied first. True when there are any.
    pub fn has_common_descendant(&self, s1: &Shape, s2: &Shape, lc: &mut Vec<Shape>) -> bool {
        lc.clear();
        if self.has_descendant(s1) && self.has_descendant(s2) {
            for ds1 in self.descendant(s1) {
                for ads1 in self.ascendant(&ds1) {
                    if ads1.is_same(s2) {
                        lc.push(ds1.clone());
                    }
                }
            }
        }
        !lc.is_empty()
    }
}
