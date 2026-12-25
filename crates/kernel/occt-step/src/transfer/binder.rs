// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `Transfer_Binder` and the classes derived from it that STEP uses.

use crate::entities::{Any, Handle, Ref};
use crate::error::{Result, StepError};
use crate::interface::Check;
use occt_geom::HCurve;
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
    /// The same with a `Geom_Curve`: what a curve of the file became, so that all its edges share it.
    Curve(HCurve),
    /// `Transfer_TransientListBinder`.
    TransientList(Vec<Ref<Any>>),
}

/// Whether they stand for the same thing.
impl PartialEq for BinderResult {
    fn eq(&self, other: &Self) -> bool {
        match (self, other) {
            (Self::Shape(a), Self::Shape(b)) => a.is_equal(b),
            (Self::Transient(a), Self::Transient(b)) => a == b,
            (Self::Curve(a), Self::Curve(b)) => std::sync::Arc::ptr_eq(a, b),
            (Self::TransientList(a), Self::TransientList(b)) => a == b,
            _ => false,
        }
    }
}

/// The results of a transfer, and its messages. In C++ a binder has one result and a handle to the next binder
/// (`AddResult`, `NextResult`); here the results stand in a list. A binder without a result is a `Transfer_VoidBinder`.
/// One that got messages first and then results begins with such a binder in C++, and so it counts as one without a result
/// ([`Binder::void_first`]): what it stands for is transferred again, and the next result takes its place.
///
/// Binders are shared in C++, here they are copied: what is found in a [`Process`](super::Process) is the one that counts.
#[derive(Clone, Default)]
pub struct Binder {
    pub results: Vec<BinderResult>,
    pub exec: StatusExec,
    pub check: Check,
    /// `SetAlreadyUsed`: somebody works with the result, so no other one may take its place.
    pub used: bool,
    /// The first binder of the C++ has messages, but no result.
    pub void_first: bool,
}

impl Binder {
    pub fn shape(shape: Shape) -> Self {
        Self { results: vec![BinderResult::Shape(shape)], exec: StatusExec::Done, ..Self::default() }
    }

    pub fn transient(entity: Ref<Any>) -> Self {
        Self { results: vec![BinderResult::Transient(entity)], exec: StatusExec::Done, ..Self::default() }
    }

    pub fn curve(curve: HCurve) -> Self {
        Self { results: vec![BinderResult::Curve(curve)], exec: StatusExec::Done, ..Self::default() }
    }

    /// `HasResult`: whether the first binder has one.
    pub fn has_result(&self) -> bool {
        self.first().is_some()
    }

    fn first(&self) -> Option<&BinderResult> {
        self.results.first().filter(|_| !self.void_first)
    }

    /// `AddFail`.
    pub fn add_fail(&mut self, text: impl Into<String>) {
        self.exec = StatusExec::Error;
        self.check.add_fail(text);
    }

    /// The shape, if that is the first result (`Handle(TransferBRep_ShapeBinder)::DownCast(binder)->Result()`).
    pub fn own_shape(&self) -> Option<&Shape> {
        match self.first() {
            Some(BinderResult::Shape(s)) => Some(s),
            _ => None,
        }
    }

    /// `TransferBRep_ShapeBinder::SetResult`: puts another shape in the place of the first result.
    pub fn set_shape(&mut self, shape: Shape) -> Result<()> {
        if self.used {
            return Err(StepError::raised("Binder : SetResult, Result is Already Set and Used"));
        }
        self.exec = StatusExec::Done;
        match self.results.first_mut() {
            Some(first) => *first = BinderResult::Shape(shape),
            None => self.results.push(BinderResult::Shape(shape)),
        }
        Ok(())
    }

    /// `AddResult`: puts the results of `next` behind those that are there.
    pub fn add_result(&mut self, next: Self) {
        self.void_first |= self.results.is_empty();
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

    /// The curve, if that is the first result.
    pub fn curve_result(&self) -> Option<&HCurve> {
        match self.first() {
            Some(BinderResult::Curve(c)) => Some(c),
            _ => None,
        }
    }

    /// The entity, if that is the first result (`FindTransient`).
    pub fn transient_result(&self) -> Handle<Any> {
        match self.first() {
            Some(BinderResult::Transient(r)) => Some(*r),
            _ => None,
        }
    }

    /// The entities among the results that stand for themselves (`Transfer_SimpleBinderOfTransient`), not those of a list.
    pub fn transients(&self) -> impl Iterator<Item = Ref<Any>> + '_ {
        self.results.iter().filter_map(|r| if let BinderResult::Transient(r) = r { Some(*r) } else { None })
    }
}
