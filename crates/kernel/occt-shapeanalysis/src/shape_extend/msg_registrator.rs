// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeExtend_MsgRegistrator: what the tools say about each shape. A message is the key of its text in OCCT's
//! resource files, as "FixAdvFace.FixOrientation.MSG5".

use std::cell::RefCell;
use std::rc::Rc;

use occt_topo::{IndexedDataMapOfShape, Shape};

/// Shared by all tools of a process, as a handle in C++.
#[derive(Clone, Default)]
pub struct HMessages(Rc<RefCell<IndexedDataMapOfShape<Vec<&'static str>>>>);

impl HMessages {
    pub fn new() -> Self {
        Self::default()
    }

    /// Send. A null shape is passed over.
    pub fn send(&self, s: &Shape, message: &'static str) {
        if s.is_null() {
            return;
        }
        let mut map = self.0.borrow_mut();
        let i = map.add(s, Vec::new());
        map.change_from_index(i).push(message);
    }

    /// The messages about a shape.
    pub fn of(&self, s: &Shape) -> Option<Vec<&'static str>> {
        self.0.borrow().seek(s).cloned()
    }

    pub fn is_empty(&self) -> bool {
        self.0.borrow().is_empty()
    }

    /// MapShape: all shapes with their messages.
    pub fn all(&self) -> Vec<(Shape, Vec<&'static str>)> {
        self.0.borrow().iter().map(|(s, m)| (s.clone(), m.clone())).collect()
    }
}
