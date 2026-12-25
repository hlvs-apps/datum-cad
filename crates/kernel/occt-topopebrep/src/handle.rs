// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `occ::handle<T>` to an object that several owners share and change.

use std::cell::RefCell;
use std::fmt;
use std::rc::Rc;

/// A shared object with a state that changes: `occ::handle<T>` for a `T` with setters.
///
/// Cloning the handle shares the object, as copying a C++ handle does. The object is read as a snapshot and changed
/// inside a closure, so no borrow of it ever leaves a call and nothing can be borrowed twice:
///
/// ```text
/// const X& x = h->Value();            let x = h.get().value().clone();
/// h->SetValue(x);                     h.change(|o| o.set_value(x));
/// h1 == h2                            Handle::is_same(&h1, &h2)
/// ```
///
/// A snapshot does not see changes made after `get`. Where the C++ keeps a reference into the object across a change,
/// call `get` again. A closure given to `change` works on a copy that is stored when it returns: compute what depends
/// on the same object before the call.
pub struct Handle<T>(Rc<RefCell<Rc<T>>>);

impl<T> Handle<T> {
    /// `new T(...)`.
    pub fn new(object: T) -> Self {
        Handle(Rc::new(RefCell::new(Rc::new(object))))
    }

    /// The object as it is now.
    pub fn get(&self) -> Rc<T> {
        Rc::clone(&self.0.borrow())
    }

    /// Puts another state in the place of the object, for all owners.
    pub fn set(&self, object: T) {
        let old = self.0.replace(Rc::new(object));
        drop(old);
    }

    /// `h1 == h2`: both refer to the same object.
    pub fn is_same(a: &Self, b: &Self) -> bool {
        Rc::ptr_eq(&a.0, &b.0)
    }

    /// A number that this object has and no other living one, to look it up by: `std::hash` of a C++ handle. The order
    /// of these numbers means nothing.
    pub fn id(&self) -> usize {
        Rc::as_ptr(&self.0) as usize
    }
}

impl<T: Clone> Handle<T> {
    /// Changes the object for all owners.
    pub fn change<R>(&self, f: impl FnOnce(&mut T) -> R) -> R {
        let mut state = self.get();
        let result = f(Rc::make_mut(&mut state));
        let old = self.0.replace(state);
        drop(old);
        result
    }
}

impl<T> Clone for Handle<T> {
    fn clone(&self) -> Self {
        Handle(Rc::clone(&self.0))
    }
}

impl<T: fmt::Debug> fmt::Debug for Handle<T> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        self.get().fmt(f)
    }
}

impl<T: Default> Default for Handle<T> {
    fn default() -> Self {
        Handle::new(T::default())
    }
}
