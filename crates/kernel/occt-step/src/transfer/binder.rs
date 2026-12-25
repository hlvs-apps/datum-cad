// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `Transfer_Binder` and the classes derived from it that STEP uses.

use crate::entities::{Any, Handle, Ref};
use crate::interface::Check;
use occt_topo::Shape;

/// `Transfer_StatusExec`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
pub enum StatusExec {
    #[default]
    Initial,
    Run,
    Done,
    Error,
    Loop,
}

/// One result: what the class of the binder says in C++.
#[derive(Clone)]
pub enum BinderResult {
    /// `TransferBRep_ShapeBinder`.
    Shape(Shape),
    /// `Transfer_SimpleBinderOfTransient`.
    Transient(Ref<Any>),
    /// `Transfer_TransientListBinder`.
    TransientList(Vec<Ref<Any>>),
}

/// The results of a transfer, and its messages. In C++ a binder has one result and a handle to the next binder
/// (`AddResult`, `NextResult`); here the results stand in a list. A binder without a result is a `Transfer_VoidBinder`.
///
/// Binders are shared in C++, here they are copied: what is found in a [`Process`](super::Process) is the one that counts.
#[derive(Clone, Default)]
pub struct Binder {
    pub results: Vec<BinderResult>,
    pub exec: StatusExec,
    pub check: Check,
    /// `SetAlreadyUsed`: somebody works with the result, so no other one may take its place.
    pub used: bool,
}

impl Binder {
    pub fn shape(shape: Shape) -> Self {
        Self { results: vec![BinderResult::Shape(shape)], exec: StatusExec::Done, ..Self::default() }
    }

    pub fn transient(entity: Ref<Any>) -> Self {
        Self { results: vec![BinderResult::Transient(entity)], exec: StatusExec::Done, ..Self::default() }
    }

    pub fn has_result(&self) -> bool {
        !self.results.is_empty()
    }

    /// `AddResult`: puts the results of `next` behind those that are there. A binder that had none becomes `next`.
    pub fn add_result(&mut self, next: Self) {
        if !self.has_result() {
            self.exec = next.exec;
        }
        self.results.extend(next.results);
        self.check.get_messages(&next.check);
    }

    /// `Merge`: takes over the messages and, if it is higher, the status.
    pub fn merge(&mut self, other: &Self) {
        self.exec = self.exec.max(other.exec);
        self.check.get_messages(&other.check);
    }

    /// `TransferBRep::ShapeResult`: the first shape.
    pub fn shape_result(&self) -> Option<&Shape> {
        self.results.iter().find_map(|r| if let BinderResult::Shape(s) = r { Some(s) } else { None })
    }

    /// The entity, if that is the first result (`FindTransient`).
    pub fn transient_result(&self) -> Handle<Any> {
        match self.results.first() {
            Some(BinderResult::Transient(r)) => Some(*r),
            _ => None,
        }
    }

    /// All entities among the results.
    pub fn transients(&self) -> impl Iterator<Item = Ref<Any>> + '_ {
        self.results
            .iter()
            .flat_map(|r| match r {
                BinderResult::Transient(r) => std::slice::from_ref(r),
                BinderResult::TransientList(l) => l,
                BinderResult::Shape(_) => &[],
            })
            .copied()
    }
}
